//! Phase 13.7–13.10 — 3D tool-assembly accessibility, Occupancy + machine-space swept checks.
//!
//! Reuses [`crate::cam::collision`] and [`crate::cam::path_check`]. Does **not** replace
//! Preflight, Occupancy authority, or invent missing holder geometry as Clear.
//!
//! Phase 13.8: RemainingMaterial in non-cutting volumes is a collision; swept capsules
//! cover motion between discrete samples (conservative — may false-positive, never Clear
//! an unchecked gap).
//!
//! Phase 13.9: unified obstacle model (stock envelope, table, fixtures, keep-outs,
//! machine envelope) against the full assembly in world coordinates.
//!
//! Phase 13.10: optional ExactKnown BREP narrow phase (DistShapeShape + classify);
//! AABB remains broad phase / fallback. Occupancy authority unchanged.

use crate::cam::collision::{CollisionKind, cylinder_hits_aabb};
use crate::cam::heightfield::HeightField;
use crate::cam::path_check::{PathCollisionReport, scan_toolpath_collisions};
use crate::cam::rest_machining::brep_collision::BrepCollisionResult;
#[cfg(test)]
use crate::cam::rest_machining::classify::RestReachability;
use crate::cam::rest_machining::collision_accel::{
    axes_orientation_compatible, begin_collision_profile, classify_cylinder_vs_brep_accel,
    collision_profile_active, conservative_swept_broad_aabb, conservative_swept_cylinder_params,
    end_collision_profile, envelope_endpoint_check, fixed_axis_precondition, legacy_narrow_phase,
    legacy_swept_sample_tips, may_skip_brep_narrow, prismatic_analytic_narrow, record_dispatch,
    record_narrow_executed, record_narrow_skip, resolve_cad_bounds_world, stamp_swept_profile,
    swept_lazy_subdivide, tight_swept_broad_phase, with_profile,
};
use crate::cam::rest_machining::obstacles::{
    CadObstacleGeometry, GeometryQuality, Obstacle, ObstacleKind, aabb_overlap,
    expand_envelope_for_stickout, point_outside_envelope,
};
use crate::cam::rest_machining::prismatic_analytic::{
    AnalyticKind, EnvelopeContainment, cylinder_aabb_analytic, envelope_endpoint_containment,
    machine_table_prismatic_eligible, narrow_dispatch_label,
};
use crate::cam::rest_material_compare::{RestMaterialComparison, StockDeviationClass};
use crate::cam::rest_volume3d::RestVolume3D;
use crate::cam::stock::StockBox;
use crate::cam::tool::CuttingToolSpec;
use crate::cam::tool_mesh::{flute_dims, holder_dims};
use crate::cam::toolpath::Toolpath;
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;
use std::time::Instant;

/// Collision outcome for tool-assembly checks (Phase 13.7/13.8).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CollisionStatus {
    Clear,
    CuttingContact,
    ShaftCollision,
    HolderCollision,
    ToolBodyCollision,
    WorkpieceCollision,
    Unknown,
}

impl CollisionStatus {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Clear => "kollisionsfrei",
            Self::CuttingContact => "zulässiger Schneidkontakt",
            Self::ShaftCollision => "Schaftkollision",
            Self::HolderCollision => "Halterkollision",
            Self::ToolBodyCollision => "Werkzeugkörper-Kollision",
            Self::WorkpieceCollision => "Werkstückkollision",
            Self::Unknown => "unbekannt (Daten unvollständig)",
        }
    }

    pub fn is_rejecting(self) -> bool {
        matches!(
            self,
            Self::ShaftCollision
                | Self::HolderCollision
                | Self::ToolBodyCollision
                | Self::WorkpieceCollision
        )
    }

    #[cfg(test)]
    pub fn allows_unrestricted_accept(self) -> bool {
        matches!(self, Self::Clear | Self::CuttingContact)
    }
}

/// Geometric accessibility for a concrete tool assembly + approach.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RestAccessStatus {
    Reachable,
    PartiallyReachable,
    BlockedByWorkpiece,
    BlockedByRestMaterial,
    ToolTooLarge,
    InsufficientFluteLength,
    ShaftCollision,
    HolderCollision,
    Unknown,
}

impl RestAccessStatus {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Reachable => "Reachable: mit Werkzeugbaugruppe erreichbar",
            Self::PartiallyReachable => "PartiallyReachable: nur teilweise erreichbar",
            Self::BlockedByWorkpiece => "BlockedByWorkpiece: Werkstückgeometrie blockiert",
            Self::BlockedByRestMaterial => "BlockedByRestMaterial: Restmaterial blockiert",
            Self::ToolTooLarge => "ToolTooLarge: Werkzeuggeometrie verhindert Zugang",
            Self::InsufficientFluteLength => "InsufficientFluteLength: Schneidenlänge unzureichend",
            Self::ShaftCollision => "ShaftCollision: Schaft kollidiert",
            Self::HolderCollision => "HolderCollision: Halter kollidiert",
            Self::Unknown => "Unknown: keine belastbare Aussage",
        }
    }

    #[cfg(test)]
    pub fn to_reachability(self) -> RestReachability {
        match self {
            Self::Reachable | Self::PartiallyReachable => RestReachability::Reachable,
            Self::BlockedByWorkpiece => RestReachability::BlockedByWorkpiece,
            Self::BlockedByRestMaterial => RestReachability::BlockedByRestMaterial,
            Self::ToolTooLarge => RestReachability::ToolTooLarge,
            Self::InsufficientFluteLength => RestReachability::DepthInaccessible,
            Self::ShaftCollision => RestReachability::ShaftCollision,
            Self::HolderCollision => RestReachability::HolderCollision,
            Self::Unknown => RestReachability::Unknown,
        }
    }
}

/// Named assembly region along the tool axis (tip → spindle).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ToolComponent {
    Cutting = 0,
    Neck = 1,
    Shaft = 2,
    Holder = 3,
    /// Spindle-side adapter (Phase 13.31 — non-cutting).
    ToolHolder = 4,
}

impl ToolComponent {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Cutting => "Schneide",
            Self::Neck => "Hals/Körper",
            Self::Shaft => "Schaft",
            Self::Holder => "Halter",
            Self::ToolHolder => "Werkzeugaufnahme",
        }
    }

    pub fn is_cutting(self) -> bool {
        matches!(self, Self::Cutting)
    }
}

/// Axial cylinder segment of the assembly (catalogue data only).
#[derive(Debug, Clone, Copy)]
pub struct AssemblySegment {
    pub component: ToolComponent,
    /// Axial start from tip along tool axis [mm].
    pub z0_mm: f64,
    /// Axial end from tip [mm] (exclusive of next).
    pub z1_mm: f64,
    pub radius_mm: f64,
    /// False → segment must not claim Clear.
    pub geometry_known: bool,
}

/// Unified axial description of the tool assembly (measured catalogue data only).
#[derive(Debug, Clone)]
pub struct ToolAssemblyProfile {
    pub diameter_mm: f64,
    pub flute_radius_mm: f64,
    pub flute_length_mm: f64,
    /// Non-cutting neck/body above flute. `None` if unknown.
    pub neck_radius_mm: Option<f64>,
    pub neck_length_mm: Option<f64>,
    /// Non-cutting shaft. `None` if unknown.
    pub shaft_radius_mm: Option<f64>,
    pub shaft_length_mm: Option<f64>,
    /// Holder cylinder from display/collision heuristics. `None` if not trustworthy.
    pub holder_radius_mm: Option<f64>,
    pub holder_length_mm: Option<f64>,
    /// Explicit flag: holder geometry is heuristic / incomplete — never claim Clear for holder.
    pub holder_geometry_known: bool,
    pub tip_to_flute_end_mm: f64,
    pub notes: Vec<String>,
}

impl ToolAssemblyProfile {
    /// Catalogue-only cylinders (heuristic holder). Used when no CAD assembly is bound.
    pub fn from_tool_catalogue_only(tool: &CuttingToolSpec) -> Self {
        let (fr, fl) = flute_dims(tool);
        let (hr, hh, flute_h) = holder_dims(tool);
        let mut notes = Vec::new();
        // Mounted tool: flutes, measured neck, shank up to the holder, holder as
        // one enclosing cylinder — contiguous, no guessed dimension.
        if let Some(m) = &tool.mount {
            let neck_end = tool.usable_depth();
            let neck = match tool.neck_diameter {
                Some(d) if neck_end > fl + 1e-6 && d > 0.0 => Some((neck_end - fl, d * 0.5)),
                _ => None,
            };
            let shaft_z0 = fl + neck.map_or(0.0, |(l, _)| l);
            let known = m.validate(shaft_z0, tool.overall_length).is_ok();
            notes.push(format!(
                "Halter „{}“, Auskraglänge {:.2} mm",
                m.holder, m.stickout
            ));
            return Self {
                diameter_mm: tool.diameter,
                flute_radius_mm: fr,
                flute_length_mm: fl,
                neck_radius_mm: neck.map(|(_, r)| r),
                neck_length_mm: neck.map(|(l, _)| l),
                shaft_radius_mm: Some(m.shank_diameter * 0.5),
                shaft_length_mm: Some((m.holder_z0() - shaft_z0).max(0.0)),
                holder_radius_mm: Some(hr),
                holder_length_mm: Some(hh),
                holder_geometry_known: known,
                tip_to_flute_end_mm: flute_h,
                notes,
            };
        }
        // No holder given: none is assumed and none is checked. The tool is
        // flutes, a measured relieved neck (l3, thinner than Ø) and the shank
        // with the cutter Ø up to the overall length.
        let _ = (hr, hh);
        notes.push("Kein Halter angegeben — Halter wird nicht geprüft".into());
        let measured_neck = match tool.neck_diameter {
            Some(d) if tool.usable_depth() > fl + 1e-6 && d > 0.0 => {
                Some((tool.usable_depth() - fl, d * 0.5))
            }
            _ => None,
        };
        let shaft_z0 = fl + measured_neck.map_or(0.0, |(l, _)| l);
        let shaft_l = (tool.overall_length - shaft_z0).max(0.0);
        Self {
            diameter_mm: tool.diameter,
            flute_radius_mm: fr,
            flute_length_mm: fl,
            neck_radius_mm: measured_neck.map(|(_, r)| r),
            neck_length_mm: measured_neck.map(|(l, _)| l),
            shaft_radius_mm: (shaft_l > 1e-9)
                .then_some((fr - crate::cam::tool_mesh::SHANK_CLEARANCE_MM).max(0.05)),
            shaft_length_mm: (shaft_l > 1e-9).then_some(shaft_l),
            holder_radius_mm: None,
            holder_length_mm: None,
            // Complete when the lengths are (there is no holder to know).
            holder_geometry_known: tool.overall_length > tool.flute_length + 1e-6
                && tool.diameter.is_finite()
                && tool.diameter > 0.0
                && fl.is_finite()
                && fl > 0.0,
            tip_to_flute_end_mm: flute_h,
            notes,
        }
    }

    /// Build from tool: CAD assembly when present (Phase 13.31), else catalogue heuristic.
    /// Never silently upgrades heuristic catalogue data to ExactBRep.
    pub fn from_tool(tool: &CuttingToolSpec) -> Self {
        if tool.assembly_cad.is_some() {
            crate::cam::tool_assembly_cad::profile_from_tool_with_cad(tool)
        } else {
            Self::from_tool_catalogue_only(tool)
        }
    }

    pub fn collision_dims(&self) -> (f64, f64, f64, f64) {
        // No holder given: the non-cutting body is the shank / neck.
        let body_r = self
            .holder_radius_mm
            .or_else(|| {
                [self.shaft_radius_mm, self.neck_radius_mm].into_iter().flatten().reduce(f64::max)
            })
            .unwrap_or(0.0);
        (
            self.flute_radius_mm,
            self.flute_length_mm,
            body_r,
            self.holder_length_mm.unwrap_or(0.0)
                + self.shaft_length_mm.unwrap_or(0.0)
                + self.neck_length_mm.unwrap_or(0.0),
        )
    }

    /// Ordered segments tip → spindle. Cutting first; missing parts omitted (not invented Clear).
    pub fn segments(&self) -> Vec<AssemblySegment> {
        let mut out = Vec::with_capacity(4);
        let mut z = 0.0;
        let fl = self.flute_length_mm.max(0.0);
        if fl > 1e-9 && self.flute_radius_mm.is_finite() && self.flute_radius_mm > 0.0 {
            out.push(AssemblySegment {
                component: ToolComponent::Cutting,
                z0_mm: z,
                z1_mm: z + fl,
                radius_mm: self.flute_radius_mm,
                geometry_known: true,
            });
            z += fl;
        }
        if let (Some(l), Some(r)) = (self.neck_length_mm, self.neck_radius_mm) {
            if l > 1e-9 && r.is_finite() && r > 0.0 {
                out.push(AssemblySegment {
                    component: ToolComponent::Neck,
                    z0_mm: z,
                    z1_mm: z + l,
                    radius_mm: r,
                    geometry_known: true,
                });
                z += l;
            }
        }
        if let (Some(l), Some(r)) = (self.shaft_length_mm, self.shaft_radius_mm) {
            if l > 1e-9 && r.is_finite() && r > 0.0 {
                out.push(AssemblySegment {
                    component: ToolComponent::Shaft,
                    z0_mm: z,
                    z1_mm: z + l,
                    radius_mm: r,
                    geometry_known: true,
                });
                z += l;
            }
        }
        if let (Some(l), Some(r)) = (self.holder_length_mm, self.holder_radius_mm) {
            if l > 1e-9 && r.is_finite() && r > 0.0 {
                out.push(AssemblySegment {
                    component: ToolComponent::Holder,
                    z0_mm: z,
                    z1_mm: z + l,
                    radius_mm: r,
                    geometry_known: self.holder_geometry_known,
                });
            }
        }
        let _ = z;
        out
    }

    #[cfg(test)]
    pub fn non_cutting_segments(&self) -> Vec<AssemblySegment> {
        self.segments()
            .into_iter()
            .filter(|s| !s.component.is_cutting())
            .collect()
    }
}

/// Phase 13.8/13.9 — conservative swept-volume report.
#[derive(Debug, Clone)]
pub struct SweptCollisionReport {
    pub status: CollisionStatus,
    pub checked_segments: usize,
    pub checked_subdivisions: usize,
    pub collision_component: Option<ToolComponent>,
    pub collision_position: Option<DVec3>,
    pub minimum_clearance_mm: Option<f64>,
    pub uncertainty_reason: Option<String>,
    pub tolerance_mm: f64,
    pub analyze_ms: f64,
    pub message: String,
    /// Phase 13.9 — which obstacle kind hit (if any).
    pub obstacle_kind: Option<ObstacleKind>,
    pub obstacle_name: Option<String>,
    pub geometry_quality: Option<GeometryQuality>,
    /// Phase 13.11 — detailed collision profile (filled when profiling is active).
    pub collision_profile: Option<crate::cam::rest_machining::collision_accel::CollisionProfile>,
}

impl SweptCollisionReport {
    fn clear(segments: usize, subs: usize, tol: f64, ms: f64) -> Self {
        Self {
            status: CollisionStatus::Clear,
            checked_segments: segments,
            checked_subdivisions: subs,
            collision_component: None,
            collision_position: None,
            minimum_clearance_mm: Some(tol),
            uncertainty_reason: None,
            tolerance_mm: tol,
            analyze_ms: ms,
            message: format!(
                "Clear: Alle bekannten Hindernisse wurden konservativ geprüft ({segments} Segmente, {subs} Unterteilungen)."
            ),
            obstacle_kind: None,
            obstacle_name: None,
            geometry_quality: Some(GeometryQuality::ConservativeBoundingVolume),
            collision_profile: None,
        }
    }
}

/// Detailed finding for diagnostics / GUI.
#[derive(Debug, Clone)]
pub struct AccessibilityFinding {
    pub access: RestAccessStatus,
    pub collision: CollisionStatus,
    pub component: &'static str,
    pub world_position: Option<DVec3>,
    pub axis_distance_mm: Option<f64>,
    pub min_clearance_mm: Option<f64>,
    pub tolerance_mm: f64,
    pub data_complete: bool,
    pub message: String,
    pub path_report: Option<PathCollisionReport>,
    pub analyze_ms: f64,
    /// Phase 13.8 swept diagnostics (optional).
    pub swept: Option<SweptCollisionReport>,
}

impl AccessibilityFinding {
    pub fn clear_ok(ms: f64) -> Self {
        Self {
            access: RestAccessStatus::Reachable,
            collision: CollisionStatus::Clear,
            component: "assembly",
            world_position: None,
            axis_distance_mm: None,
            min_clearance_mm: None,
            tolerance_mm: 0.05,
            data_complete: true,
            message: "Reachable: Restfläche mit Werkzeugbaugruppe erreichbar.".into(),
            path_report: None,
            analyze_ms: ms,
            swept: None,
        }
    }

    pub fn from_swept(s: SweptCollisionReport) -> Self {
        let (access, component) = match s.status {
            CollisionStatus::Clear => (RestAccessStatus::Reachable, "assembly"),
            CollisionStatus::CuttingContact => (RestAccessStatus::Reachable, "cutting"),
            CollisionStatus::ShaftCollision => (RestAccessStatus::ShaftCollision, "shaft"),
            CollisionStatus::HolderCollision => (RestAccessStatus::HolderCollision, "holder"),
            CollisionStatus::ToolBodyCollision => {
                (RestAccessStatus::BlockedByWorkpiece, "tool_body")
            }
            CollisionStatus::WorkpieceCollision => {
                (RestAccessStatus::BlockedByWorkpiece, "workpiece")
            }
            CollisionStatus::Unknown => (RestAccessStatus::Unknown, "unknown"),
        };
        let component = s
            .collision_component
            .map(|c| match c {
                ToolComponent::Cutting => "cutting",
                ToolComponent::Neck => "neck",
                ToolComponent::Shaft => "shaft",
                ToolComponent::Holder => "holder",
                ToolComponent::ToolHolder => "tool_holder",
            })
            .unwrap_or(component);
        Self {
            access,
            collision: s.status,
            component,
            world_position: s.collision_position,
            axis_distance_mm: None,
            min_clearance_mm: s.minimum_clearance_mm,
            tolerance_mm: s.tolerance_mm,
            data_complete: !matches!(s.status, CollisionStatus::Unknown),
            message: s.message.clone(),
            path_report: None,
            analyze_ms: s.analyze_ms,
            swept: Some(s),
        }
    }
}

/// Context for path-level collision (machine + stock + optional HF).
#[derive(Debug, Clone)]
pub struct AccessibilityContext<'a> {
    pub stock: Option<&'a StockBox>,
    pub heightfield: Option<&'a HeightField>,
    pub table: Option<&'a Aabb>,
    pub fixtures: &'a [Aabb],
    /// Optional named fixture labels (same length as `fixtures` when present).
    pub fixture_names: &'a [&'a str],
    /// Explicit keep-out AABBs in world coordinates (may be empty).
    pub keepouts: &'a [Aabb],
    pub clearance_z: Option<f64>,
    pub work_envelope: Option<&'a Aabb>,
    pub envelope_quality: GeometryQuality,
    /// If true and `table` is None → Unknown (machine config requires table check).
    pub table_required: bool,
    /// Phase 13.31 — if true and `stock` is None → Unknown (no synthetic Clear).
    pub stock_required: bool,
    pub sample_count: usize,
    /// Phase 13.10: optional CAD table (BREP). When set, replaces AABB-only table.
    pub table_cad: Option<&'a CadObstacleGeometry>,
    /// Phase 13.10: optional CAD fixtures (parallel to `fixtures` when provided).
    pub fixture_cads: &'a [CadObstacleGeometry],
    /// Phase 13.10: optional CAD keep-outs (parallel to `keepouts` when provided).
    pub keepout_cads: &'a [CadObstacleGeometry],
    /// Phase 13.11.2 — if set, must match the swept `axis` or result is Unknown.
    pub tool_axis_end: Option<DVec3>,
    /// NC export (accepted 2026-12-05): the stock is judged by the rest
    /// material check in plan order (`rest_motion_check`: shaft / neck /
    /// holder on feeds, everything on rapids) — the untouched stock box is
    /// then no obstacle here (a shank in the tool's own bore is free).
    pub stock_by_rest_material: bool,
}

impl<'a> Default for AccessibilityContext<'a> {
    fn default() -> Self {
        Self {
            stock: None,
            heightfield: None,
            table: None,
            fixtures: &[],
            fixture_names: &[],
            keepouts: &[],
            clearance_z: None,
            work_envelope: None,
            envelope_quality: GeometryQuality::Unknown,
            table_required: false,
            stock_required: false,
            sample_count: 64,
            table_cad: None,
            fixture_cads: &[],
            keepout_cads: &[],
            tool_axis_end: None,
            stock_by_rest_material: false,
        }
    }
}

/// Collect world obstacles from the accessibility context (Phase 13.9 + 13.10 CAD).
pub fn collect_obstacles(
    ctx: &AccessibilityContext<'_>,
    tool: &CuttingToolSpec,
    tol: f64,
) -> Vec<Obstacle> {
    let mut out = Vec::new();
    if let Some(stock) = ctx.stock.filter(|_| !ctx.stock_by_rest_material) {
        out.push(Obstacle::stock_envelope(stock.aabb, tol));
    }
    if let Some(cad) = ctx.table_cad {
        out.push(Obstacle::machine_table_cad(
            cad.bounds_world,
            cad.clone(),
            tol,
        ));
    } else if let Some(table) = ctx.table {
        out.push(Obstacle::machine_table(*table, tol));
    }
    for (i, fx) in ctx.fixtures.iter().enumerate() {
        let name = ctx.fixture_names.get(i).copied().unwrap_or("Fixture");
        if let Some(cad) = ctx.fixture_cads.get(i) {
            out.push(Obstacle::fixture_cad(
                *fx,
                format!("{name} #{i}"),
                cad.clone(),
                tol,
            ));
        } else {
            out.push(Obstacle::fixture(*fx, format!("{name} #{i}"), tol));
        }
    }
    // Extra CAD fixtures without AABB slot
    for (i, cad) in ctx.fixture_cads.iter().enumerate().skip(ctx.fixtures.len()) {
        out.push(Obstacle::fixture_cad(
            cad.bounds_world,
            format!("Fixture-CAD #{i}"),
            cad.clone(),
            tol,
        ));
    }
    for (i, ko) in ctx.keepouts.iter().enumerate() {
        if let Some(cad) = ctx.keepout_cads.get(i) {
            out.push(Obstacle::keepout_cad(
                *ko,
                format!("Keep-out #{i}"),
                cad.clone(),
                tol,
            ));
        } else {
            out.push(Obstacle::keepout(*ko, format!("Keep-out #{i}"), tol));
        }
    }
    for (i, cad) in ctx.keepout_cads.iter().enumerate().skip(ctx.keepouts.len()) {
        out.push(Obstacle::keepout_cad(
            cad.bounds_world,
            format!("Keep-out-CAD #{i}"),
            cad.clone(),
            tol,
        ));
    }
    if let Some(env) = ctx.work_envelope {
        let stick = tool.overall_length.max(tool.flute_length) + 5.0;
        let expanded = expand_envelope_for_stickout(env, stick);
        let q = if matches!(
            ctx.envelope_quality,
            GeometryQuality::Unknown | GeometryQuality::Incomplete
        ) {
            GeometryQuality::ConservativeBoundingVolume
        } else {
            ctx.envelope_quality
        };
        out.push(Obstacle::machine_envelope(expanded, q, tol));
    }
    out
}

const MAX_SWEPT_DEPTH: u32 = 14;
const MAX_SWEPT_SUBDIVISIONS: usize = 8192;

/// Rest-assembly reject policy: non-cutting / machine hits only.
fn map_path_kind(
    kind: CollisionKind,
    holder_involved: bool,
) -> (CollisionStatus, RestAccessStatus) {
    if holder_involved
        || matches!(
            kind,
            CollisionKind::HolderInMachineTable | CollisionKind::HolderInFixture
        )
    {
        return (
            CollisionStatus::HolderCollision,
            RestAccessStatus::HolderCollision,
        );
    }
    match kind {
        // Fixture tip hits remain hard rejects; coplanar machine-table tip at stock floor
        // is treated as cutting-band contact (holder↔table still rejects below).
        CollisionKind::TipInFixture => (
            CollisionStatus::ToolBodyCollision,
            RestAccessStatus::BlockedByWorkpiece,
        ),
        CollisionKind::TipInMachineTable => {
            (CollisionStatus::CuttingContact, RestAccessStatus::Reachable)
        }
        CollisionKind::TipBelowStock | CollisionKind::RapidGougeSurface => (
            CollisionStatus::WorkpieceCollision,
            RestAccessStatus::BlockedByWorkpiece,
        ),
        CollisionKind::TipOutsideWorkEnvelope => (
            CollisionStatus::ToolBodyCollision,
            RestAccessStatus::BlockedByWorkpiece,
        ),
        CollisionKind::RapidInsideStock
        | CollisionKind::FeedOutsideStockXy
        | CollisionKind::RapidBelowClearance => {
            (CollisionStatus::CuttingContact, RestAccessStatus::Reachable)
        }
        CollisionKind::HolderInMachineTable | CollisionKind::HolderInFixture => (
            CollisionStatus::HolderCollision,
            RestAccessStatus::HolderCollision,
        ),
    }
}

fn path_hit_is_assembly_reject(kind: CollisionKind, holder_involved: bool) -> bool {
    holder_involved
        || matches!(
            kind,
            CollisionKind::HolderInMachineTable
                | CollisionKind::HolderInFixture
                | CollisionKind::TipInFixture
                | CollisionKind::TipBelowStock
                | CollisionKind::RapidGougeSurface
                | CollisionKind::TipOutsideWorkEnvelope
        )
}

fn status_for_component(comp: ToolComponent, class: StockDeviationClass) -> CollisionStatus {
    match (comp, class) {
        (ToolComponent::Cutting, StockDeviationClass::RemainingMaterial) => {
            CollisionStatus::CuttingContact
        }
        (ToolComponent::Cutting, StockDeviationClass::CorrectMaterial) => {
            CollisionStatus::WorkpieceCollision
        }
        (ToolComponent::Holder, _) => CollisionStatus::HolderCollision,
        (ToolComponent::Shaft, _) => CollisionStatus::ShaftCollision,
        (ToolComponent::Neck, _) => CollisionStatus::ToolBodyCollision,
        (_, StockDeviationClass::BoundaryUncertain) => CollisionStatus::Unknown,
        _ => CollisionStatus::ToolBodyCollision,
    }
}

#[cfg(test)]
fn access_for_collision(c: CollisionStatus) -> RestAccessStatus {
    match c {
        CollisionStatus::Clear | CollisionStatus::CuttingContact => RestAccessStatus::Reachable,
        CollisionStatus::ShaftCollision => RestAccessStatus::ShaftCollision,
        CollisionStatus::HolderCollision => RestAccessStatus::HolderCollision,
        CollisionStatus::ToolBodyCollision | CollisionStatus::WorkpieceCollision => {
            RestAccessStatus::BlockedByWorkpiece
        }
        CollisionStatus::Unknown => RestAccessStatus::Unknown,
    }
}

fn point_segment_dist_sq(p: DVec3, a: DVec3, b: DVec3) -> f64 {
    let ab = b - a;
    let len_sq = ab.length_squared();
    if len_sq < 1e-24 {
        return (p - a).length_squared();
    }
    let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
    (p - (a + ab * t)).length_squared()
}

/// Conservative swept AABB for a non-cutting cylinder moving tip0→tip1 (3-axis axis).
/// Legacy loose box: pads radius on all axes (including along Â).
fn swept_segment_aabb(
    tip0: DVec3,
    tip1: DVec3,
    axis: DVec3,
    seg: &AssemblySegment,
    tol: f64,
) -> Aabb {
    let r = seg.radius_mm + tol;
    let a0 = tip0 + axis * seg.z0_mm;
    let a1 = tip0 + axis * seg.z1_mm;
    let b0 = tip1 + axis * seg.z0_mm;
    let b1 = tip1 + axis * seg.z1_mm;
    let min = a0.min(a1).min(b0).min(b1) - DVec3::splat(r);
    let max = a0.max(a1).max(b0).max(b1) + DVec3::splat(r);
    Aabb { min, max }
}

/// Phase 13.12 — true iff CAD part bounds are known and disjoint from `swept`.
/// Invalid / missing bounds → false (must run narrow-phase or Unknown).
fn cad_part_broad_disjoint(swept: &Aabb, cad: &CadObstacleGeometry, otol: f64) -> bool {
    let t_broad = Instant::now();
    let Some(bb) = resolve_cad_bounds_world(
        &cad.brep_path,
        cad.bounds_world,
        cad.local_origin_world,
        cad.geometry_version,
        cad.transform_version,
    ) else {
        with_profile(|p| {
            p.obstacle_broad_phase_ms += t_broad.elapsed().as_secs_f64() * 1000.0;
        });
        return false;
    };
    let disjoint = !aabb_overlap(swept, &bb, otol);
    with_profile(|p| {
        p.obstacle_broad_phase_ms += t_broad.elapsed().as_secs_f64() * 1000.0;
        if disjoint {
            p.broad_phase_excluded += 1;
        }
    });
    disjoint
}

fn finite_pose(p: DVec3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

/// Scan a full toolpath for assembly collisions (existing machine engine).
pub fn assess_toolpath_accessibility(
    tp: &Toolpath,
    tool: &CuttingToolSpec,
    ctx: &AccessibilityContext<'_>,
) -> AccessibilityFinding {
    let t0 = Instant::now();
    let profile = ToolAssemblyProfile::from_tool(tool);
    let (fr, fl, hr, hh) = profile.collision_dims();
    if !fr.is_finite() || fr <= 0.0 || !fl.is_finite() {
        return AccessibilityFinding {
            access: RestAccessStatus::Unknown,
            collision: CollisionStatus::Unknown,
            component: "tool",
            world_position: None,
            axis_distance_mm: None,
            min_clearance_mm: None,
            tolerance_mm: 0.05,
            data_complete: false,
            message: "Unknown: ungültige Werkzeugabmessungen.".into(),
            path_report: None,
            analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
            swept: None,
        };
    }
    let report = scan_toolpath_collisions(
        tp,
        ctx.stock,
        ctx.heightfield,
        ctx.table,
        ctx.fixtures,
        fr,
        fl,
        hr,
        hh,
        ctx.clearance_z,
        ctx.work_envelope,
        ctx.sample_count,
    );
    let ms = t0.elapsed().as_secs_f64() * 1000.0;

    if let Some(first) = report
        .hits
        .iter()
        .find(|h| path_hit_is_assembly_reject(h.kind, h.holder_involved))
    {
        let (coll, access) = map_path_kind(first.kind, first.holder_involved);
        let component = if first.holder_involved {
            "holder"
        } else {
            "tool_body"
        };
        return AccessibilityFinding {
            access,
            collision: coll,
            component,
            world_position: Some(first.position),
            axis_distance_mm: None,
            min_clearance_mm: None,
            tolerance_mm: 0.05,
            data_complete: profile.holder_geometry_known,
            message: format!(
                "{}: {} bei ({:.2},{:.2},{:.2}) · {}",
                access.label_de(),
                first.kind.label(),
                first.position.x,
                first.position.y,
                first.position.z,
                report.summary()
            ),
            path_report: Some(report),
            analyze_ms: ms,
            swept: None,
        };
    }

    if !profile.holder_geometry_known {
        return AccessibilityFinding {
            access: RestAccessStatus::Unknown,
            collision: CollisionStatus::Unknown,
            component: "holder",
            world_position: None,
            axis_distance_mm: None,
            min_clearance_mm: None,
            tolerance_mm: 0.05,
            data_complete: false,
            message:
                "Unknown: Haltergeometrie nicht vorhanden; Kollisionsfreiheit nicht nachweisbar."
                    .into(),
            path_report: Some(report),
            analyze_ms: ms,
            swept: None,
        };
    }

    let mut finding = AccessibilityFinding::clear_ok(ms);
    finding.path_report = Some(report);
    finding.data_complete = true;
    finding.message = format!(
        "Reachable: Restfläche mit Werkzeug Ø{:.1} mm erreichbar (Bahnkollision Clear).",
        tool.diameter
    );
    finding
}

#[cfg(test)]
/// Occupancy probe: non-cutting volume vs RemainingMaterial **and** CorrectMaterial.
///
/// Cutting zone `[0, flute_length]` may touch RemainingMaterial. Above that, any occupied
/// RemainingMaterial or CorrectMaterial intersecting the non-cutting cylinder is a collision
/// (Phase 13.8 correction — RemainingMaterial is no longer ignored).
pub fn assess_axis_occupancy_clearance(
    tip: DVec3,
    axis: DVec3,
    tool: &CuttingToolSpec,
    rest: &RestVolume3D,
    cmp: Option<&RestMaterialComparison>,
) -> AccessibilityFinding {
    let t0 = Instant::now();
    if !finite_pose(tip) {
        return AccessibilityFinding {
            access: RestAccessStatus::Unknown,
            collision: CollisionStatus::Unknown,
            component: "pose",
            world_position: None,
            axis_distance_mm: None,
            min_clearance_mm: None,
            tolerance_mm: 0.05,
            data_complete: false,
            message: "Unknown: ungültige Werkzeugpose.".into(),
            path_report: None,
            analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
            swept: None,
        };
    }
    let profile = ToolAssemblyProfile::from_tool(tool);
    let axis = axis.normalize_or_zero();
    let axis = if axis.length_squared() < 1e-12 {
        DVec3::Z
    } else {
        axis
    };
    let cell = rest.cell_size();
    let tol = cell.x.max(cell.y).max(cell.z) * 0.5;

    let Some(cmp) = cmp else {
        return AccessibilityFinding {
            access: RestAccessStatus::Unknown,
            collision: CollisionStatus::Unknown,
            component: "occupancy",
            world_position: Some(tip),
            axis_distance_mm: None,
            min_clearance_mm: None,
            tolerance_mm: tol,
            data_complete: false,
            message: "Unknown: keine Soll/Ist-Diagnose für Occupancy-Achsenprüfung.".into(),
            path_report: None,
            analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
            swept: None,
        };
    };

    if cmp.cell_classes.len() != rest.nx * rest.ny * rest.nz {
        return AccessibilityFinding {
            access: RestAccessStatus::Unknown,
            collision: CollisionStatus::Unknown,
            component: "occupancy",
            world_position: Some(tip),
            axis_distance_mm: None,
            min_clearance_mm: None,
            tolerance_mm: tol,
            data_complete: false,
            message: "Unknown: Diagnose-Raster ≠ RestVolume3D.".into(),
            path_report: None,
            analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
            swept: None,
        };
    }

    for seg in profile.non_cutting_segments() {
        if !seg.geometry_known {
            return AccessibilityFinding {
                access: RestAccessStatus::Unknown,
                collision: CollisionStatus::Unknown,
                component: seg.component.label_de(),
                world_position: Some(tip),
                axis_distance_mm: None,
                min_clearance_mm: None,
                tolerance_mm: tol,
                data_complete: false,
                message: format!(
                    "Unknown: {}-Geometrie unvollständig — kein Clear.",
                    seg.component.label_de()
                ),
                path_report: None,
                analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
                swept: None,
            };
        }
        let query = swept_segment_aabb(tip, tip, axis, &seg, tol);
        let mut hit: Option<(CollisionStatus, DVec3, f64)> = None;
        rest.for_each_overlapping_cell(&query, |ix, iy, iz, occ| {
            if hit.is_some() || !occ {
                return;
            }
            let lin = rest.cell_linear_index(ix, iy, iz);
            if lin >= cmp.cell_classes.len() {
                return;
            }
            let class = StockDeviationClass::from_u8(cmp.cell_classes[lin])
                .unwrap_or(StockDeviationClass::BoundaryUncertain);
            if matches!(
                class,
                StockDeviationClass::OutsideOriginalStock
                    | StockDeviationClass::CorrectlyRemoved
                    | StockDeviationClass::InsufficientStock
            ) {
                return;
            }
            let c = rest.cell_center(ix, iy, iz);
            // Radial distance to tool axis through tip.
            let w = c - tip;
            let t = w.dot(axis);
            if t < seg.z0_mm - tol || t > seg.z1_mm + tol {
                return;
            }
            let radial = (w - axis * t).length();
            let half = 0.5 * cell.x.hypot(cell.y);
            if radial <= seg.radius_mm + tol + half {
                if class == StockDeviationClass::BoundaryUncertain {
                    hit = Some((CollisionStatus::Unknown, c, t));
                } else if matches!(
                    class,
                    StockDeviationClass::RemainingMaterial | StockDeviationClass::CorrectMaterial
                ) {
                    hit = Some((status_for_component(seg.component, class), c, t));
                }
            }
        });
        if let Some((coll, p, z)) = hit {
            if coll == CollisionStatus::CuttingContact {
                continue;
            }
            let access = if matches!(
                StockDeviationClass::from_u8(
                    cmp.cell_classes[rest
                        .world_to_cell(p)
                        .map(|(ix, iy, iz)| rest.cell_linear_index(ix, iy, iz))
                        .unwrap_or(0)]
                ),
                Some(StockDeviationClass::RemainingMaterial)
            ) && matches!(
                coll,
                CollisionStatus::ShaftCollision | CollisionStatus::HolderCollision
            ) {
                RestAccessStatus::BlockedByRestMaterial
            } else {
                access_for_collision(coll)
            };
            let access = match coll {
                CollisionStatus::ShaftCollision => RestAccessStatus::ShaftCollision,
                CollisionStatus::HolderCollision => RestAccessStatus::HolderCollision,
                CollisionStatus::Unknown => RestAccessStatus::Unknown,
                _ => access,
            };
            let msg = match coll {
                CollisionStatus::ShaftCollision => format!(
                    "ShaftCollision: Schaft kollidiert mit verbleibendem Restmaterial bei Achsabstand {:.2} mm · Welt ({:.2},{:.2},{:.2}).",
                    z, p.x, p.y, p.z
                ),
                CollisionStatus::HolderCollision => format!(
                    "HolderCollision: Halter kollidiert mit Material bei Achsabstand {:.2} mm.",
                    z
                ),
                CollisionStatus::ToolBodyCollision => format!(
                    "ToolBodyCollision: {} kollidiert bei ({:.2},{:.2},{:.2}).",
                    seg.component.label_de(),
                    p.x,
                    p.y,
                    p.z
                ),
                CollisionStatus::Unknown => {
                    "Unknown: Occupancy-Grenze / unklare Klassifikation im Nichtschneidbereich."
                        .into()
                }
                other => format!("{}: {}", other.label_de(), seg.component.label_de()),
            };
            return AccessibilityFinding {
                access,
                collision: coll,
                component: match seg.component {
                    ToolComponent::Neck => "neck",
                    ToolComponent::Shaft => "shaft",
                    ToolComponent::Holder => "holder",
                    ToolComponent::ToolHolder => "tool_holder",
                    ToolComponent::Cutting => "cutting",
                },
                world_position: Some(p),
                axis_distance_mm: Some(z),
                min_clearance_mm: Some(0.0),
                tolerance_mm: tol,
                data_complete: profile.holder_geometry_known,
                message: msg,
                path_report: None,
                analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
                swept: None,
            };
        }
    }

    if !profile.holder_geometry_known {
        return AccessibilityFinding {
            access: RestAccessStatus::Unknown,
            collision: CollisionStatus::Unknown,
            component: "holder",
            world_position: Some(tip),
            axis_distance_mm: None,
            min_clearance_mm: None,
            tolerance_mm: tol,
            data_complete: false,
            message: "Unknown: Haltergeometrie nicht vorhanden; Achsenprüfung ohne Halter-Clear."
                .into(),
            path_report: None,
            analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
            swept: None,
        };
    }

    AccessibilityFinding {
        access: RestAccessStatus::Reachable,
        collision: CollisionStatus::Clear,
        component: "assembly",
        world_position: Some(tip),
        axis_distance_mm: None,
        min_clearance_mm: Some(tol),
        tolerance_mm: tol,
        data_complete: true,
        message: format!(
            "Reachable: Occupancy-Achse Clear für Ø{:.1} mm (Schneide {:.1} mm).",
            tool.diameter, profile.flute_length_mm
        ),
        path_report: None,
        analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
        swept: None,
    }
}

struct SweptCounters {
    segments: usize,
    subdivisions: usize,
}

fn probe_swept_leaf(
    tip0: DVec3,
    tip1: DVec3,
    axis: DVec3,
    seg: &AssemblySegment,
    rest: &RestVolume3D,
    cmp: &RestMaterialComparison,
    tol: f64,
) -> Option<(CollisionStatus, ToolComponent, DVec3)> {
    if !seg.geometry_known {
        return Some((CollisionStatus::Unknown, seg.component, tip0));
    }
    let query = swept_segment_aabb(tip0, tip1, axis, seg, tol);
    let cell = rest.cell_size();
    let half = 0.5 * (cell.x.hypot(cell.y).hypot(cell.z));
    let o0 = tip0 + axis * ((seg.z0_mm + seg.z1_mm) * 0.5);
    let o1 = tip1 + axis * ((seg.z0_mm + seg.z1_mm) * 0.5);
    let mut found: Option<(CollisionStatus, DVec3)> = None;
    rest.for_each_overlapping_cell(&query, |ix, iy, iz, occ| {
        if found.is_some() || !occ {
            return;
        }
        let lin = rest.cell_linear_index(ix, iy, iz);
        if lin >= cmp.cell_classes.len() {
            return;
        }
        let class = StockDeviationClass::from_u8(cmp.cell_classes[lin])
            .unwrap_or(StockDeviationClass::BoundaryUncertain);
        if !matches!(
            class,
            StockDeviationClass::RemainingMaterial
                | StockDeviationClass::CorrectMaterial
                | StockDeviationClass::BoundaryUncertain
        ) {
            return;
        }
        let c = rest.cell_center(ix, iy, iz);
        // Distance to swept mid-axis capsule (conservative).
        let d = point_segment_dist_sq(c, o0, o1).sqrt();
        // Also require axial band overlap vs tip motion.
        let t0 = (c - tip0).dot(axis);
        let t1 = (c - tip1).dot(axis);
        let tmin = t0.min(t1) - tol - half;
        let tmax = t0.max(t1) + tol + half;
        if tmax < seg.z0_mm || tmin > seg.z1_mm {
            return;
        }
        if d <= seg.radius_mm + tol + half {
            let st = if class == StockDeviationClass::BoundaryUncertain {
                CollisionStatus::Unknown
            } else {
                status_for_component(seg.component, class)
            };
            if st != CollisionStatus::CuttingContact {
                found = Some((st, c));
            }
        }
    });
    found.map(|(st, p)| (st, seg.component, p))
}

/// Contact allowance of the cutting edge at the machine table [mm]: touching
/// the table top is a contact, anything deeper is a penetration.
const TABLE_CONTACT_EPS_MM: f64 = 0.01;

/// Does the cutting edge really enter a machine table along `tip0 → tip1`?
/// Un-padded test against the table bounds (T-slots count as table).
fn cutting_penetrates_table(
    tip0: DVec3,
    tip1: DVec3,
    axis: DVec3,
    segs: &[AssemblySegment],
    obstacles: &[Obstacle],
) -> Option<(DVec3, Obstacle)> {
    for obst in obstacles.iter().filter(|o| o.kind == ObstacleKind::MachineTable) {
        let eps = DVec3::splat(TABLE_CONTACT_EPS_MM);
        let core = Aabb {
            min: obst.aabb.min + eps,
            max: obst.aabb.max - eps,
        };
        for seg in segs.iter().filter(|s| s.component.is_cutting()) {
            if !aabb_overlap(&swept_segment_aabb(tip0, tip1, axis, seg, 0.0), &core, 0.0) {
                continue;
            }
            let pitch = (seg.radius_mm * 0.25).clamp(0.05, 0.5);
            let n = ((tip1 - tip0).length() / pitch).ceil().max(1.0) as usize;
            for i in 0..=n {
                let tip = tip0.lerp(tip1, i as f64 / n as f64);
                if cylinder_hits_aabb(
                    tip + axis * seg.z0_mm,
                    axis,
                    seg.z1_mm - seg.z0_mm,
                    seg.radius_mm,
                    &core,
                ) {
                    return Some((tip, obst.clone()));
                }
            }
        }
    }
    None
}

fn status_for_obstacle(comp: ToolComponent, kind: ObstacleKind) -> CollisionStatus {
    match (comp, kind) {
        (ToolComponent::Holder | ToolComponent::ToolHolder, _) => CollisionStatus::HolderCollision,
        (ToolComponent::Shaft, _) => CollisionStatus::ShaftCollision,
        (ToolComponent::Neck, _) => CollisionStatus::ToolBodyCollision,
        (ToolComponent::Cutting, ObstacleKind::StockEnvelope | ObstacleKind::MachineTable) => {
            CollisionStatus::CuttingContact
        }
        (ToolComponent::Cutting, _) => CollisionStatus::ToolBodyCollision,
    }
}

fn diagnose_obstacle(kind: ObstacleKind, comp: ToolComponent) -> String {
    match kind {
        ObstacleKind::MachineTable => format!(
            "MachineTableCollision: {} kollidiert mit Maschinentisch.",
            comp.label_de()
        ),
        ObstacleKind::StockEnvelope => format!(
            "StockEnvelopeCollision: {} kollidiert mit ursprünglichem Stock.",
            comp.label_de()
        ),
        ObstacleKind::Fixture => format!(
            "FixtureCollision: {} kollidiert mit Spannmittel.",
            comp.label_de()
        ),
        ObstacleKind::KeepOut => format!(
            "KeepOutCollision: {} kollidiert mit Keep-out.",
            comp.label_de()
        ),
        ObstacleKind::MachineStructure => format!(
            "MachineEnvelopeViolation: {} überschreitet Maschinen-Arbeitsraum.",
            comp.label_de()
        ),
        ObstacleKind::Workpiece => format!(
            "WorkpieceCollision: {} kollidiert mit Werkstückgrenze.",
            comp.label_de()
        ),
    }
}

/// Conservative swept obstacle test: AABB overlap of swept cylinder vs obstacle,
/// then denser pose samples. AABB overlap without sample miss → still reject
/// (false positive OK; false negative not).
///
/// Phase 13.12: broad-phase uses the AABB of the productive Mid-only cylinder
/// (R+H pad, radius only ⊥ axis) when enabled — never smaller than that solid.
fn check_obstacles_swept(
    tip0: DVec3,
    tip1: DVec3,
    axis: DVec3,
    seg: &AssemblySegment,
    obstacles: &[Obstacle],
    tol: f64,
) -> Option<(CollisionStatus, ToolComponent, DVec3, Obstacle)> {
    // Phase 13.11.1 — mid-only R_eff requires fixed tool axis (3-axis contract).
    if !fixed_axis_precondition(axis) {
        return Some((
            CollisionStatus::Unknown,
            seg.component,
            tip0,
            Obstacle::keepout(
                crate::geometry::bounding_box::Aabb {
                    min: tip0,
                    max: tip0,
                },
                "ungültige Werkzeugachse",
                tol,
            ),
        ));
    }
    let len = (seg.z1_mm - seg.z0_mm).max(0.0);
    let r = seg.radius_mm + tol;
    // Phase 13.12 — prefer AABB of Mid-only cylinder (exact ⊥-radius extents).
    // Fall back to looser endpoint±r box when flag off (reference) or params fail.
    let swept = if !legacy_narrow_phase() && tight_swept_broad_phase() {
        conservative_swept_broad_aabb(tip0, tip1, axis, seg.z0_mm, seg.z1_mm, r)
            .unwrap_or_else(|| swept_segment_aabb(tip0, tip1, axis, seg, tol))
    } else {
        swept_segment_aabb(tip0, tip1, axis, seg, tol)
    };
    let path_len = (tip1 - tip0).length();
    let n = ((path_len / (seg.radius_mm.max(0.5) * 0.5)).ceil() as usize).clamp(2, 64);

    for obst in obstacles {
        with_profile(|p| p.component_obstacle_pairs += 1);
        if !obst.quality.allows_clear_claim() {
            // Incomplete/unknown obstacle that is safety-relevant → Unknown
            if matches!(
                obst.kind,
                ObstacleKind::MachineTable | ObstacleKind::Fixture | ObstacleKind::KeepOut
            ) {
                return Some((CollisionStatus::Unknown, seg.component, tip0, obst.clone()));
            }
        }
        let otol = obst.tolerance_mm.max(tol);

        // Machine envelope: full assembly radius must stay inside (soft limits).
        // Shrink only in the plane ⊥ tool axis (disk of radius R). For axis≈Z that
        // means XY only — do not raise the Z floor, or tip-at-stock-bottom false-rejects.
        if obst.kind == ObstacleKind::MachineStructure {
            let ax = axis.normalize_or_zero();
            let shrink = DVec3::new(
                r * (1.0 - ax.x * ax.x).max(0.0).sqrt(),
                r * (1.0 - ax.y * ax.y).max(0.0).sqrt(),
                r * (1.0 - ax.z * ax.z).max(0.0).sqrt(),
            );
            let shrunk = Aabb {
                min: obst.aabb.min + shrink,
                max: obst.aabb.max - shrink,
            };
            if shrunk.min.x > shrunk.max.x
                || shrunk.min.y > shrunk.max.y
                || shrunk.min.z > shrunk.max.z
            {
                return Some((CollisionStatus::Unknown, seg.component, tip0, obst.clone()));
            }
            // Phase 13.19 — tip(t)=lerp is affine; a(t),b(t) are convex combinations.
            // An AABB is convex ⇒ endpoint tips alone decide continuous containment.
            // Dense samples (legacy) are therefore redundant for MachineStructure.
            let reject_tip =
                |tip: DVec3| -> Option<(CollisionStatus, ToolComponent, DVec3, Obstacle)> {
                    let a = tip + axis * seg.z0_mm;
                    let b = tip + axis * seg.z1_mm;
                    for p in [a, b] {
                        if point_outside_envelope(p, &shrunk, otol) {
                            let st = if seg.component == ToolComponent::Holder {
                                CollisionStatus::HolderCollision
                            } else {
                                CollisionStatus::ToolBodyCollision
                            };
                            return Some((st, seg.component, tip, obst.clone()));
                        }
                    }
                    None
                };
            if envelope_endpoint_check() {
                // Linear polyline segment, one axis (3-axis). Arcs are not a segment
                // type here; a non-linear motion must not be passed as `true`.
                match envelope_endpoint_containment(
                    tip0, tip1, axis, seg.z0_mm, seg.z1_mm, r, &obst.aabb, otol, true,
                ) {
                    EnvelopeContainment::Inside => {}
                    EnvelopeContainment::Outside { tip } => {
                        let st = if seg.component == ToolComponent::Holder {
                            CollisionStatus::HolderCollision
                        } else {
                            CollisionStatus::ToolBodyCollision
                        };
                        return Some((st, seg.component, tip, obst.clone()));
                    }
                    EnvelopeContainment::Unknown(_) => {
                        return Some((CollisionStatus::Unknown, seg.component, tip0, obst.clone()));
                    }
                }
            } else {
                for i in 0..=n {
                    let tip = tip0.lerp(tip1, i as f64 / n as f64);
                    if let Some(h) = reject_tip(tip) {
                        return Some(h);
                    }
                }
            }
            continue;
        }

        let t_broad = Instant::now();
        let overlaps = aabb_overlap(&swept, &obst.aabb, otol);
        with_profile(|p| {
            p.obstacle_broad_phase_ms += t_broad.elapsed().as_secs_f64() * 1000.0;
        });
        if !overlaps {
            // Stage A — Hindernis-AABB: Pair sicher ausgeschlossen, kein B-Rep.
            with_profile(|p| p.broad_phase_excluded += 1);
            continue;
        }
        with_profile(|p| p.broad_phase_candidates += 1);

        // Phase 13.10/13.11.1: CAD narrow phase (ExactKnown) — reduces AABB false positives.
        // Conservative cover: mid tip with R_eff = R + ½·|Δtip| (see SWEPT_MATH_PROOF).
        // ExactKnown is NOT a freigabe. Skip only Cutting×(Stock|Workpiece)×allow.
        let cad_parts = obst.cad_parts();
        if !cad_parts.is_empty() && matches!(obst.quality, GeometryQuality::ExactKnown) {
            if may_skip_brep_narrow(
                seg.component.is_cutting(),
                obst.kind,
                obst.allow_cutting_contact,
            ) {
                record_narrow_skip(seg.component.label_de(), obst.kind);
                continue;
            }
            record_dispatch(narrow_dispatch_label(
                legacy_narrow_phase(),
                prismatic_analytic_narrow(),
                obst.kind,
                obst.quality,
                &cad_parts,
            ));
            // Phase 13.19/13.20 — prismatic AABB solid. Analytic Clear only when the
            // distance proof succeeds. Unknown falls through to DistShapeShape for
            // that part (never treated as Clear). Fixtures and T-slot STEP stay here
            // on the OCCT path below.
            if machine_table_prismatic_eligible(obst.kind, obst.quality, &cad_parts)
                && !legacy_narrow_phase()
                && prismatic_analytic_narrow()
            {
                let t_narrow = Instant::now();
                let Some(cyl) =
                    conservative_swept_cylinder_params(tip0, tip1, axis, seg.z0_mm, seg.z1_mm, r)
                else {
                    return Some((
                        CollisionStatus::Unknown,
                        seg.component,
                        tip0.lerp(tip1, 0.5),
                        obst.clone(),
                    ));
                };
                let mut collided = false;
                let mut any_unknown = false;
                let mut hit_tip = cyl.tip_mid;
                for cad in &cad_parts {
                    if tight_swept_broad_phase() && cad_part_broad_disjoint(&swept, cad, otol) {
                        continue;
                    }
                    let t_an = Instant::now();
                    let verdict = cylinder_aabb_analytic(
                        cyl.origin,
                        cyl.axis,
                        cyl.height_mm,
                        cyl.radius_mm,
                        &cad.bounds_world,
                        otol,
                    );
                    let an_ms = t_an.elapsed().as_secs_f64() * 1000.0;
                    with_profile(|p| {
                        p.analytic_narrow_ms += an_ms;
                        p.analytic_narrow_calls += 1;
                        match verdict.kind {
                            AnalyticKind::Hit => p.analytic_hit += 1,
                            AnalyticKind::Clear => p.analytic_clear += 1,
                            AnalyticKind::Unknown => p.analytic_unknown += 1,
                        }
                    });
                    match verdict.kind {
                        AnalyticKind::Hit => {
                            collided = true;
                            hit_tip = cyl.tip_mid;
                            break;
                        }
                        AnalyticKind::Clear => {}
                        AnalyticKind::Unknown => {
                            record_dispatch("occt:MachineTable:analytic_unknown_fallback");
                            let origin_l = cyl.origin - cad.local_origin_world;
                            let rep = classify_cylinder_vs_brep_accel(
                                &cad.brep_path,
                                origin_l,
                                cyl.axis,
                                cyl.radius_mm,
                                cyl.height_mm,
                                otol,
                                cad.geometry_version,
                                cad.transform_version,
                                seg.component as u8,
                                &obst.name,
                            );
                            match rep.result {
                                BrepCollisionResult::Collision => {
                                    collided = true;
                                    hit_tip = cyl.tip_mid;
                                    break;
                                }
                                BrepCollisionResult::Clear => {}
                                BrepCollisionResult::Unknown
                                | BrepCollisionResult::InvalidGeometry => {
                                    any_unknown = true;
                                }
                            }
                        }
                    }
                }
                record_narrow_executed();
                with_profile(|p| {
                    p.obstacle_narrow_phase_ms += t_narrow.elapsed().as_secs_f64() * 1000.0;
                });
                if collided {
                    if seg.component.is_cutting() && obst.allow_cutting_contact {
                        continue;
                    }
                    let st = status_for_obstacle(seg.component, obst.kind);
                    if st == CollisionStatus::CuttingContact {
                        continue;
                    }
                    return Some((st, seg.component, hit_tip, obst.clone()));
                }
                if any_unknown {
                    return Some((
                        CollisionStatus::Unknown,
                        seg.component,
                        tip0.lerp(tip1, 0.5),
                        obst.clone(),
                    ));
                }
                continue;
            }
            let mut any_unknown = false;
            let mut hit_tip = tip0;
            let mut collided = false;
            let mut ran_narrow = false;
            let t_narrow = Instant::now();
            if legacy_narrow_phase() {
                // Phase 13.10: tip0/mid/tip1 with radial pad only (historical baseline).
                let path_len = (tip1 - tip0).length();
                let r_eff = r + 0.5 * path_len;
                for tip in legacy_swept_sample_tips(tip0, tip1) {
                    let origin_w = tip + axis * seg.z0_mm;
                    for cad in &cad_parts {
                        // Phase 13.12 — per-CAD-part bounds filter (Composite-safe).
                        if !legacy_narrow_phase()
                            && tight_swept_broad_phase()
                            && cad_part_broad_disjoint(&swept, cad, otol)
                        {
                            continue;
                        }
                        ran_narrow = true;
                        let origin_l = origin_w - cad.local_origin_world;
                        let rep = classify_cylinder_vs_brep_accel(
                            &cad.brep_path,
                            origin_l,
                            axis,
                            r_eff,
                            len.max(1e-6),
                            otol,
                            cad.geometry_version,
                            cad.transform_version,
                            seg.component as u8,
                            &obst.name,
                        );
                        match rep.result {
                            BrepCollisionResult::Collision => {
                                collided = true;
                                hit_tip = tip;
                                break;
                            }
                            BrepCollisionResult::Unknown | BrepCollisionResult::InvalidGeometry => {
                                any_unknown = true;
                            }
                            BrepCollisionResult::Clear => {}
                        }
                    }
                    if collided {
                        break;
                    }
                }
            } else {
                // Phase 13.11.2: one conservative cylinder (R and H expanded).
                let Some(cyl) =
                    conservative_swept_cylinder_params(tip0, tip1, axis, seg.z0_mm, seg.z1_mm, r)
                else {
                    return Some((
                        CollisionStatus::Unknown,
                        seg.component,
                        tip0.lerp(tip1, 0.5),
                        obst.clone(),
                    ));
                };
                hit_tip = cyl.tip_mid;
                for cad in &cad_parts {
                    // Phase 13.12 — per-CAD bounds: disjoint → skip Dist (not Clear claim).
                    if tight_swept_broad_phase() && cad_part_broad_disjoint(&swept, cad, otol) {
                        continue;
                    }
                    ran_narrow = true;
                    let origin_l = cyl.origin - cad.local_origin_world;
                    let rep = classify_cylinder_vs_brep_accel(
                        &cad.brep_path,
                        origin_l,
                        cyl.axis,
                        cyl.radius_mm,
                        cyl.height_mm,
                        otol,
                        cad.geometry_version,
                        cad.transform_version,
                        seg.component as u8,
                        &obst.name,
                    );
                    match rep.result {
                        BrepCollisionResult::Collision => {
                            collided = true;
                            break;
                        }
                        BrepCollisionResult::Unknown | BrepCollisionResult::InvalidGeometry => {
                            any_unknown = true;
                        }
                        BrepCollisionResult::Clear => {}
                    }
                }
            }
            if ran_narrow {
                record_narrow_executed();
            }
            with_profile(|p| {
                p.obstacle_narrow_phase_ms += t_narrow.elapsed().as_secs_f64() * 1000.0;
            });
            if collided {
                if seg.component.is_cutting() && obst.allow_cutting_contact {
                    continue;
                }
                let st = status_for_obstacle(seg.component, obst.kind);
                if st == CollisionStatus::CuttingContact {
                    continue;
                }
                return Some((st, seg.component, hit_tip, obst.clone()));
            }
            if any_unknown {
                return Some((
                    CollisionStatus::Unknown,
                    seg.component,
                    tip0.lerp(tip1, 0.5),
                    obst.clone(),
                ));
            }
            // Exact CAD Clear under conservative radius pad — no AABB reject.
            // Also: all CAD parts broad-excluded → mathematically Clear for this pair.
            continue;
        }

        let mut sample_hit = false;
        let mut hit_tip = tip0;
        for i in 0..=n {
            let tip = tip0.lerp(tip1, i as f64 / n as f64);
            let origin = tip + axis * seg.z0_mm;
            if cylinder_hits_aabb(origin, axis, len, r, &obst.aabb) {
                sample_hit = true;
                hit_tip = tip;
                break;
            }
        }
        // Conservative: swept AABB overlap implies potential contact even if samples miss.
        if !sample_hit {
            sample_hit = true;
            hit_tip = tip0.lerp(tip1, 0.5);
        }

        if sample_hit {
            if seg.component.is_cutting() && obst.allow_cutting_contact {
                // Tip/flute may touch stock or table top — not a hard reject here.
                continue;
            }
            let st = status_for_obstacle(seg.component, obst.kind);
            if st == CollisionStatus::CuttingContact {
                continue;
            }
            return Some((st, seg.component, hit_tip, obst.clone()));
        }
    }
    None
}

fn max_step_mm(profile: &ToolAssemblyProfile, rest: &RestVolume3D) -> f64 {
    let cell = rest.cell_size();
    let cell_e = cell.x.min(cell.y).min(cell.z);
    let r = profile
        .shaft_radius_mm
        .or(profile.holder_radius_mm)
        .unwrap_or(profile.flute_radius_mm)
        .max(0.25);
    (cell_e * 0.5).min(r * 0.5).max(0.05)
}

type RefineHit = (
    CollisionStatus,
    ToolComponent,
    DVec3,
    Option<String>,
    Option<Obstacle>,
);

fn probe_span_hit(
    tip0: DVec3,
    tip1: DVec3,
    axis: DVec3,
    segs: &[AssemblySegment],
    rest: &RestVolume3D,
    cmp: &RestMaterialComparison,
    obstacles: &[Obstacle],
    tol: f64,
) -> Option<RefineHit> {
    with_profile(|p| p.swept_span_checks += 1);
    // All assembly segments vs machine obstacles (cutting may contact stock/table only).
    for seg in segs {
        if let Some((st, comp, p, obst)) =
            check_obstacles_swept(tip0, tip1, axis, seg, obstacles, tol)
        {
            return Some((st, comp, p, None, Some(obst)));
        }
    }
    // Occupancy: non-cutting only.
    for seg in segs.iter().filter(|s| !s.component.is_cutting()) {
        if let Some((st, comp, p)) = probe_swept_leaf(tip0, tip1, axis, seg, rest, cmp, tol) {
            let reason = if st == CollisionStatus::Unknown {
                Some(
                    "SweptUnknown: Segment konnte nicht vollständig konservativ geprüft werden."
                        .into(),
                )
            } else {
                None
            };
            return Some((st, comp, p, reason, None));
        }
    }
    None
}

fn refine_segment(
    tip0: DVec3,
    tip1: DVec3,
    axis: DVec3,
    segs: &[AssemblySegment],
    rest: &RestVolume3D,
    cmp: &RestMaterialComparison,
    obstacles: &[Obstacle],
    tol: f64,
    max_step: f64,
    depth: u32,
    ctr: &mut SweptCounters,
    subdiv_budget: &mut usize,
) -> Option<RefineHit> {
    if !finite_pose(tip0) || !finite_pose(tip1) {
        return Some((
            CollisionStatus::Unknown,
            ToolComponent::Shaft,
            tip0,
            Some("ungültige Koordinaten".into()),
            None,
        ));
    }
    let len = (tip1 - tip0).length();
    let can_split = len > max_step && depth < MAX_SWEPT_DEPTH && *subdiv_budget > 0;

    // Phase 13.15 lazy path: Mid-only Clear on the full span needs no children
    // (children ⊂ Mid envelope). Subdivide only to refine a hit (FP reduction).
    // Legacy path: subdivide first, then check leaves (13.8–13.14 baseline).
    if swept_lazy_subdivide() {
        let hit = probe_span_hit(tip0, tip1, axis, segs, rest, cmp, obstacles, tol);
        if hit.is_none() {
            with_profile(|p| p.swept_early_clear += 1);
            return None;
        }
        if can_split {
            let mid = tip0.lerp(tip1, 0.5);
            *subdiv_budget -= 1;
            ctr.subdivisions += 1;
            with_profile(|p| p.swept_subdivide_events += 1);
            let left = refine_segment(
                tip0,
                mid,
                axis,
                segs,
                rest,
                cmp,
                obstacles,
                tol,
                max_step,
                depth + 1,
                ctr,
                subdiv_budget,
            );
            if left.is_some() {
                return left;
            }
            let right = refine_segment(
                mid,
                tip1,
                axis,
                segs,
                rest,
                cmp,
                obstacles,
                tol,
                max_step,
                depth + 1,
                ctr,
                subdiv_budget,
            );
            if right.is_none() {
                with_profile(|p| p.swept_fp_cleared_by_children += 1);
            }
            return right;
        }
        with_profile(|p| p.swept_leaf_hits += 1);
        return hit;
    }

    // Legacy: adaptive split first (reduces FP from oversized spans).
    if can_split {
        let mid = tip0.lerp(tip1, 0.5);
        *subdiv_budget -= 1;
        ctr.subdivisions += 1;
        with_profile(|p| p.swept_subdivide_events += 1);
        if let Some(h) = refine_segment(
            tip0,
            mid,
            axis,
            segs,
            rest,
            cmp,
            obstacles,
            tol,
            max_step,
            depth + 1,
            ctr,
            subdiv_budget,
        ) {
            return Some(h);
        }
        return refine_segment(
            mid,
            tip1,
            axis,
            segs,
            rest,
            cmp,
            obstacles,
            tol,
            max_step,
            depth + 1,
            ctr,
            subdiv_budget,
        );
    }
    let hit = probe_span_hit(tip0, tip1, axis, segs, rest, cmp, obstacles, tol);
    if hit.is_some() {
        with_profile(|p| p.swept_leaf_hits += 1);
    } else {
        with_profile(|p| p.swept_early_clear += 1);
    }
    hit
}

/// Phase 13.8 — conservative swept-volume Occupancy + machine check along the full toolpath.
pub fn assess_swept_assembly_collision(
    tp: &Toolpath,
    tool: &CuttingToolSpec,
    axis: DVec3,
    rest: &RestVolume3D,
    cmp: &RestMaterialComparison,
    ctx: &AccessibilityContext<'_>,
) -> SweptCollisionReport {
    let t0 = Instant::now();
    // Preflight already opened a profile. Do not wipe its counters.
    let owns_profile = !collision_profile_active();
    if owns_profile {
        begin_collision_profile();
    }
    let profile = ToolAssemblyProfile::from_tool(tool);
    let cell = rest.cell_size();
    let tol = cell.x.max(cell.y).max(cell.z) * 0.5;
    let axis = {
        let a = axis.normalize_or_zero();
        if a.length_squared() < 1e-12 {
            DVec3::Z
        } else {
            a
        }
    };

    // Phase 13.11.2 — refuse mid-only / fixed-axis check if caller supplies a
    // differing end orientation (3+2 / 5-axis must not silently use one axis).
    if let Some(a1) = ctx.tool_axis_end {
        if !axes_orientation_compatible(axis, a1, 1e-6) {
            if owns_profile {
                let _ = end_collision_profile();
            }
            return SweptCollisionReport {
                status: CollisionStatus::Unknown,
                checked_segments: 0,
                checked_subdivisions: 0,
                collision_component: None,
                collision_position: None,
                minimum_clearance_mm: None,
                uncertainty_reason: Some(
                    "Werkzeugachsenänderung zwischen Posen — Mid-only nicht anwendbar".into(),
                ),
                tolerance_mm: tol,
                analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
                message: "Unknown: Orientierungsänderung — keine feste-Achsen-Freigabe.".into(),
                obstacle_kind: None,
                obstacle_name: None,
                geometry_quality: Some(GeometryQuality::Unknown),
                collision_profile: None,
            };
        }
    }

    let finish = move |mut rep: SweptCollisionReport, assembly_ms: f64| -> SweptCollisionReport {
        let prof = if owns_profile {
            let mut prof = end_collision_profile();
            prof.assembly_check_ms = assembly_ms;
            prof.swept_occupancy_ms = (rep.analyze_ms - assembly_ms).max(0.0);
            prof.total_preflight_ms = rep.analyze_ms;
            prof
        } else {
            stamp_swept_profile(assembly_ms, rep.analyze_ms)
        };
        rep.collision_profile = Some(prof);
        rep
    };

    if cmp.cell_classes.len() != rest.nx * rest.ny * rest.nz {
        return finish(
            SweptCollisionReport {
                status: CollisionStatus::Unknown,
                checked_segments: 0,
                checked_subdivisions: 0,
                collision_component: None,
                collision_position: None,
                minimum_clearance_mm: None,
                uncertainty_reason: Some("Diagnose-Raster ≠ RestVolume3D".into()),
                tolerance_mm: tol,
                analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
                message: "Unknown: Diagnose-Raster ≠ RestVolume3D.".into(),
                obstacle_kind: None,
                obstacle_name: None,
                geometry_quality: None,
                collision_profile: None,
            },
            0.0,
        );
    }
    if ctx.table_required && ctx.table.is_none() {
        return finish(
            SweptCollisionReport {
                status: CollisionStatus::Unknown,
                checked_segments: 0,
                checked_subdivisions: 0,
                collision_component: None,
                collision_position: None,
                minimum_clearance_mm: None,
                uncertainty_reason: Some(
                    "Maschinentisch erforderlich, aber nicht definiert".into(),
                ),
                tolerance_mm: tol,
                analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
                message: "Unknown: Tischgeometrie fehlt bei erforderlicher Tischprüfung.".into(),
                obstacle_kind: Some(ObstacleKind::MachineTable),
                obstacle_name: Some("Maschinentisch".into()),
                geometry_quality: Some(GeometryQuality::Unknown),
                collision_profile: None,
            },
            0.0,
        );
    }
    // Phase 13.31 — missing stock must not become Clear / empty free space.
    if ctx.stock_required && ctx.stock.is_none() {
        return finish(
            SweptCollisionReport {
                status: CollisionStatus::Unknown,
                checked_segments: 0,
                checked_subdivisions: 0,
                collision_component: None,
                collision_position: None,
                minimum_clearance_mm: None,
                uncertainty_reason: Some(
                    "Stock fehlt — Swept-Prüfung nicht freigabefähig (fail-closed)".into(),
                ),
                tolerance_mm: tol,
                analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
                message: "Unknown: kein Stock — keine Swept-Freigabe.".into(),
                obstacle_kind: Some(ObstacleKind::StockEnvelope),
                obstacle_name: Some("Stock".into()),
                geometry_quality: Some(GeometryQuality::Unknown),
                collision_profile: None,
            },
            0.0,
        );
    }
    if !profile.holder_geometry_known {
        return finish(
            SweptCollisionReport {
                status: CollisionStatus::Unknown,
                checked_segments: 0,
                checked_subdivisions: 0,
                collision_component: Some(ToolComponent::Holder),
                collision_position: None,
                minimum_clearance_mm: None,
                uncertainty_reason: Some("Haltergeometrie unvollständig".into()),
                tolerance_mm: tol,
                analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
                message: "Unknown: Haltergeometrie nicht vorhanden; Swept-Clear nicht nachweisbar."
                    .into(),
                obstacle_kind: None,
                obstacle_name: None,
                geometry_quality: Some(GeometryQuality::Incomplete),
                collision_profile: None,
            },
            0.0,
        );
    }

    let segs = profile.segments();
    if segs.is_empty() {
        return finish(
            SweptCollisionReport {
                status: CollisionStatus::Unknown,
                checked_segments: 0,
                checked_subdivisions: 0,
                collision_component: None,
                collision_position: None,
                minimum_clearance_mm: None,
                uncertainty_reason: Some("Kein Werkzeugprofil".into()),
                tolerance_mm: tol,
                analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
                message: "Unknown: kein prüfbares Werkzeugprofil im Katalog.".into(),
                obstacle_kind: None,
                obstacle_name: None,
                geometry_quality: Some(GeometryQuality::Incomplete),
                collision_profile: None,
            },
            0.0,
        );
    }

    let obstacles = collect_obstacles(ctx, tool, tol);
    with_profile(|p| {
        p.tool_components = segs.len() as u64;
        p.obstacles = obstacles.len() as u64;
        // Path segment count filled as we iterate; seed expected windows here.
        p.tool_segments = tp.points.len().saturating_sub(1) as u64;
    });
    let max_step = max_step_mm(&profile, rest);
    with_profile(|p| p.max_step_mm = max_step);
    let mut ctr = SweptCounters {
        segments: 0,
        subdivisions: 0,
    };

    for w in tp.points.windows(2) {
        let tip0 = w[0].position;
        let tip1 = w[1].position;
        ctr.segments += 1;
        // The padded swept test below allows the cutting edge to touch the table
        // top (cut-through at stock bottom); real penetration is a collision.
        if let Some((tip, o)) = cutting_penetrates_table(tip0, tip1, axis, &segs, &obstacles) {
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            return finish(
                SweptCollisionReport {
                    status: CollisionStatus::ToolBodyCollision,
                    checked_segments: ctr.segments,
                    checked_subdivisions: ctr.subdivisions,
                    collision_component: Some(ToolComponent::Cutting),
                    collision_position: Some(tip),
                    minimum_clearance_mm: Some(0.0),
                    uncertainty_reason: None,
                    tolerance_mm: tol,
                    analyze_ms: ms,
                    message: format!(
                        "ToolBodyCollision: Schneide fährt in {} ({:.2},{:.2},{:.2}).",
                        o.name, tip.x, tip.y, tip.z
                    ),
                    obstacle_kind: Some(o.kind),
                    obstacle_name: Some(o.name.clone()),
                    geometry_quality: Some(o.quality),
                    collision_profile: None,
                },
                ms,
            );
        }
        // Fresh subdivision budget per path segment (not global across the toolpath).
        let mut budget = MAX_SWEPT_SUBDIVISIONS;
        if let Some((st, comp, p, reason, obst)) = refine_segment(
            tip0,
            tip1,
            axis,
            &segs,
            rest,
            cmp,
            &obstacles,
            tol,
            max_step,
            0,
            &mut ctr,
            &mut budget,
        ) {
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let msg = if let Some(ref o) = obst {
                diagnose_obstacle(o.kind, comp)
            } else {
                match st {
                    CollisionStatus::ShaftCollision => {
                        "ShaftCollision: Schaft kollidiert mit verbleibendem Restmaterial (Swept)."
                            .to_string()
                    }
                    CollisionStatus::HolderCollision => {
                        "HolderCollision: Halter kollidiert (Swept/Fixture).".to_string()
                    }
                    CollisionStatus::ToolBodyCollision => {
                        format!(
                            "ToolBodyCollision: {} kollidiert entlang der Bahn.",
                            comp.label_de()
                        )
                    }
                    CollisionStatus::Unknown => format!(
                        "SweptUnknown: {}",
                        reason.as_deref().unwrap_or("Segmentabdeckung unsicher")
                    ),
                    CollisionStatus::WorkpieceCollision => {
                        "WorkpieceCollision: CorrectMaterial im Nichtschneidbereich (Swept).".into()
                    }
                    other => format!(
                        "SweptCollision: {} an {} · ({:.2},{:.2},{:.2})",
                        other.label_de(),
                        comp.label_de(),
                        p.x,
                        p.y,
                        p.z
                    ),
                }
            };
            return finish(
                SweptCollisionReport {
                    status: st,
                    checked_segments: ctr.segments,
                    checked_subdivisions: ctr.subdivisions,
                    collision_component: Some(comp),
                    collision_position: Some(p),
                    minimum_clearance_mm: if st.is_rejecting() { Some(0.0) } else { None },
                    uncertainty_reason: reason,
                    tolerance_mm: tol,
                    analyze_ms: ms,
                    message: msg,
                    obstacle_kind: obst.as_ref().map(|o| o.kind),
                    obstacle_name: obst.as_ref().map(|o| o.name.clone()),
                    geometry_quality: obst.as_ref().map(|o| o.quality),
                    collision_profile: None,
                },
                ms,
            );
        }
    }

    let ms = t0.elapsed().as_secs_f64() * 1000.0;
    finish(
        SweptCollisionReport::clear(ctr.segments, ctr.subdivisions, tol, ms),
        ms,
    )
}

/// Full Phase-13.8 assembly assessment: machine path scan + swept Occupancy.
pub fn assess_assembly_motion(
    tp: &Toolpath,
    tool: &CuttingToolSpec,
    axis: DVec3,
    rest: &RestVolume3D,
    cmp: &RestMaterialComparison,
    ctx: &AccessibilityContext<'_>,
) -> AccessibilityFinding {
    let path = assess_toolpath_accessibility(tp, tool, ctx);
    if path.collision.is_rejecting() || matches!(path.collision, CollisionStatus::Unknown) {
        return path;
    }
    let swept = assess_swept_assembly_collision(tp, tool, axis, rest, cmp, ctx);
    let mut finding = AccessibilityFinding::from_swept(swept);
    // Preserve path report for GUI.
    finding.path_report = path.path_report;
    if finding.collision == CollisionStatus::Clear {
        finding.message = format!(
            "Clear: Vollständige konservative Prüfung erfolgreich. {}",
            finding
                .swept
                .as_ref()
                .map(|s| format!(
                    "Segmente {} · Unterteilungen {} · Ø{:.1} mm",
                    s.checked_segments, s.checked_subdivisions, tool.diameter
                ))
                .unwrap_or_default()
        );
        finding.access = RestAccessStatus::Reachable;
    }
    finding
}

#[cfg(test)]
/// Combine path + optional occupancy findings; worst reject wins.
pub fn merge_findings(a: AccessibilityFinding, b: AccessibilityFinding) -> AccessibilityFinding {
    let rank = |c: CollisionStatus| -> u8 {
        match c {
            CollisionStatus::HolderCollision => 5,
            CollisionStatus::ShaftCollision => 4,
            CollisionStatus::ToolBodyCollision | CollisionStatus::WorkpieceCollision => 3,
            CollisionStatus::Unknown => 2,
            CollisionStatus::CuttingContact => 1,
            CollisionStatus::Clear => 0,
        }
    };
    if rank(b.collision) > rank(a.collision) {
        b
    } else {
        a
    }
}

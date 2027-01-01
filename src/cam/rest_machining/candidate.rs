//! Rest-machining candidates: StockClearing + Pocket + Contour (Phase 13.4).

use crate::cam::cut_frame::CutFrame;
use crate::cam::feature::{
    CamFeature, DimensionOrigin, FeatureDimensions, FeatureKind, RecognitionStatus,
};
use crate::cam::heightfield::RemovalProfile;
use crate::cam::operations::OperationKind;
use crate::cam::rest_machining::accessibility::{
    CollisionStatus, RestAccessStatus, ToolAssemblyProfile,
};
use crate::cam::rest_machining::classify::{
    RestComponentFeatures3D, RestReachability, RestSurfaceClass, extract_component_features,
    reachability_from_status,
};
use crate::cam::rest_machining::components::{
    RestComponentId, RestMaterialComponent, RestMaterialFingerprint,
};
use crate::cam::rest_machining::contour_rest::{
    ContourDepthBand, parallel_grow_inner_world, parallel_inset_outer_world, plan_contour_depths,
    topology_counts,
};
use crate::cam::rest_machining::silhouette::{
    PocketContourStatus, RestRegion2D, contour_safe_inset_mm, expand_boundary_from_centroid,
    extract_rest_region, pocket_safe_outer_erode_mm,
};
use crate::cam::rest_volume3d::RestVolume3D;
use crate::cam::strategy::{StrategyVerdict, evaluate_machine_capability, evaluate_strategy};
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::scene::object_id::{BodyId, FeatureId, ToolId};
use glam::DVec3;
use std::time::Instant;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RestMachiningStatus {
    Feasible,
    Limited,
    NoSuitableTool,
    NoSupportedStrategy,
    MachineCapabilityLimited,
    GeometryInsufficient,
    ToolTooLarge,
    InsufficientSafeRegion,
    ToolReachInsufficient,
    PocketGeometryOpen,
    PocketGeometrySelfIntersecting,
    PocketTopologyInvalid,
    Rejected,
}

impl RestMachiningStatus {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Feasible => t!("rest.candidate.st_feasible"),
            Self::Limited => t!("rest.candidate.st_limited"),
            Self::NoSuitableTool => t!("rest.candidate.no_tool"),
            Self::NoSupportedStrategy => t!("rest.candidate.no_strategy"),
            Self::MachineCapabilityLimited => t!("rest.candidate.st_machine"),
            Self::GeometryInsufficient => t!("rest.candidate.st_geometry"),
            Self::ToolTooLarge => t!("rest.candidate.st_too_large"),
            Self::InsufficientSafeRegion => t!("rest.candidate.st_safe_region"),
            Self::ToolReachInsufficient => t!("rest.candidate.st_reach"),
            Self::PocketGeometryOpen => t!("rest.candidate.st_pocket_open"),
            Self::PocketGeometrySelfIntersecting => t!("rest.candidate.st_pocket_self"),
            Self::PocketTopologyInvalid => t!("rest.candidate.st_pocket_topo"),
            Self::Rejected => t!("rest.candidate.st_rejected"),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum RestCandidateReject {
    NoSuitableTool,
    NoSupportedStrategy,
    MachineCapabilityLimited {
        tilt_deg: f64,
    },
    GeometryInsufficient {
        reason: String,
    },
    UnsupportedToolProfile,
    EmptyBoundary,
    ToolTooLarge {
        diameter_mm: f64,
        safe_width_mm: f64,
        required_erode_mm: f64,
    },
    InsufficientSafeRegion {
        diameter_mm: f64,
        reason: String,
    },
    ToolReachInsufficient {
        flute_mm: f64,
        depth_mm: f64,
    },
    PocketGeometry {
        status: PocketContourStatus,
        reason: String,
    },
}

impl RestCandidateReject {
    pub fn label_de(&self) -> String {
        match self {
            Self::NoSuitableTool => t!("rest.candidate.no_tool").into(),
            Self::NoSupportedStrategy => t!("rest.candidate.no_strategy").into(),
            Self::MachineCapabilityLimited { tilt_deg } => {
                t!("rest.candidate.rj_machine", tilt = format!("{tilt_deg:.1}"))
            }
            Self::GeometryInsufficient { reason } => t!("rest.candidate.rj_geometry", reason = reason),
            Self::UnsupportedToolProfile => {
                t!("rest.candidate.rj_profile").into()
            }
            Self::EmptyBoundary => t!("rest.candidate.rj_empty_boundary").into(),
            Self::ToolTooLarge {
                diameter_mm,
                safe_width_mm,
                required_erode_mm,
            } => t!(
                "rest.candidate.rj_too_large",
                d = format!("{diameter_mm:.1}"),
                width = format!("{safe_width_mm:.1}"),
                erode = format!("{required_erode_mm:.1}")
            ),
            Self::InsufficientSafeRegion {
                diameter_mm,
                reason,
            } => {
                t!("rest.candidate.rj_safe_region", d = format!("{diameter_mm:.1}"), reason = reason)
            }
            Self::ToolReachInsufficient { flute_mm, depth_mm } => {
                t!("rest.candidate.rj_reach", flute = format!("{flute_mm:.1}"), depth = format!("{depth_mm:.1}"))
            }
            Self::PocketGeometry { status, reason } => {
                format!("{} — {reason}", status.label_de())
            }
        }
    }
}

#[derive(Debug, Clone)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct RestMachiningCandidate {
    pub component_id: RestComponentId,
    pub status: RestMachiningStatus,
    pub reject: Option<RestCandidateReject>,
    pub operation_kind: Option<OperationKind>,
    pub tool_id: Option<ToolId>,
    pub tool_name: Option<String>,
    pub tool_diameter_mm: Option<f64>,
    pub approach: DVec3,
    pub cut_frame_origin: DVec3,
    pub feature: Option<CamFeature>,
    pub boundary_polyline: Vec<DVec3>,
    pub inner_boundary_polylines: Vec<Vec<DVec3>>,
    pub source_fingerprint: RestMaterialFingerprint,
    pub notes: Vec<String>,
    pub erode_mm: Option<f64>,
    pub pocket_contour_status: Option<PocketContourStatus>,
    /// Phase 13.6 — adaptive surface class (recommendation).
    pub surface_class: Option<RestSurfaceClass>,
    /// Phase 13.6 — measured features snapshot (shared per component eval).
    pub features: Option<RestComponentFeatures3D>,
    /// Phase 13.6 — reachability derived from status/reject.
    pub reachability: RestReachability,
    /// Phase 13.7 — tool-assembly accessibility (provisional until Preflight path scan).
    pub accessibility: Option<RestAccessStatus>,
    /// Phase 13.7 — collision hint from assembly data completeness (never invent Clear).
    pub collision_status: Option<CollisionStatus>,
    /// Phase 13.7 — human-readable assembly / access note.
    pub accessibility_note: Option<String>,
    /// Phase 13.13.1 — Contour Z-band provenance (None for non-Contour / unbanded).
    pub z_band_id: Option<u32>,
    pub z_band_z_min_mm: Option<f64>,
    pub z_band_z_max_mm: Option<f64>,
    /// U4 (a) — planned radial engagement / stepover for AdaptiveClearing [mm]:
    /// the configured maximum reduced by the engage gate's measurement bound on
    /// this rest grid, so the independent gate can prove `value + bound ≤ limit
    /// + tol`. `None` = not an Adaptive candidate (job keeps its default).
    pub adaptive_engage_mm: Option<f64>,
}

#[derive(Debug, Clone, Default)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct CandidateEvalReport {
    pub candidates: Vec<RestMachiningCandidate>,
    pub eval_ms: f64,
    /// One feature profile per component (Phase 13.6).
    pub component_features: Vec<RestComponentFeatures3D>,
    pub classify_ms: f64,
    /// Phase 13.14.2 — Adaptive candidate-eval HeightField filter stats (productive path).
    pub adaptive_filter: crate::cam::rest_machining::adaptive_audit::AdaptiveCandidateFilterStats,
}

/// StockClearing Face-family compensation: cutting envelope ≈ silhouette ⊕ 2R.
pub fn safe_erode_mm(tool_diameter_mm: f64, rest: &RestVolume3D) -> f64 {
    let r = (tool_diameter_mm * 0.5).max(0.0);
    let cell = rest.cell_size();
    let pad = 0.5 * cell.x.max(cell.y);
    2.0 * r + pad
}

/// Pocket outer erode: R + raster pad (planner adds another −R).
pub fn pocket_erode_mm(tool_diameter_mm: f64, rest: &RestVolume3D) -> f64 {
    pocket_safe_outer_erode_mm(tool_diameter_mm, rest)
}

/// Contour rest inset: 2R + ½·cell (planner then offsets +R outward).
pub fn contour_erode_mm(tool_diameter_mm: f64, rest: &RestVolume3D) -> f64 {
    contour_safe_inset_mm(tool_diameter_mm, rest)
}

pub fn evaluate_rest_candidates(
    components: &[RestMaterialComponent],
    rest: &RestVolume3D,
    tools: &[CuttingToolSpec],
    body_id: BodyId,
    spindle_axis: DVec3,
) -> CandidateEvalReport {
    let t0 = Instant::now();
    let mut candidates = Vec::new();
    let mut classify_ms = 0.0;
    let mut component_features = Vec::new();
    let axis = spindle_axis.normalize_or_zero();
    let axis = if axis.length_squared() < 1e-12 {
        DVec3::Z
    } else {
        axis
    };

    let mut order: Vec<usize> = (0..tools.len()).collect();
    order.sort_by(|&a, &b| {
        tools[a]
            .diameter
            .partial_cmp(&tools[b].diameter)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    for comp in components {
        let origin = DVec3::new(comp.centroid.x, comp.centroid.y, comp.z_min);
        let frame = CutFrame::from_approach(origin, axis);
        let region = extract_rest_region(comp, rest, &frame);

        let features = extract_component_features(comp, rest, Some(&region));
        classify_ms += features.classify_ms;
        let class = features.class;
        component_features.push(features.clone());

        if tools.is_empty() {
            let mut c = reject_shell(
                comp,
                axis,
                RestMachiningStatus::NoSuitableTool,
                Some(RestCandidateReject::NoSuitableTool),
                region,
            );
            annotate_candidate(&mut c, Some(&features), None);
            candidates.push(c);
            continue;
        }

        for &ti in &order {
            let mut batch =
                evaluate_tool_strategies(comp, rest, &tools[ti], body_id, axis, &region, class);
            for c in &mut batch {
                annotate_candidate(c, Some(&features), Some(&tools[ti]));
            }
            candidates.extend(batch);
        }
    }

    // Phase 13.14.2 — Candidate-Eval HeightField filter (Occupancy must confirm skips).
    let hf = crate::cam::heightfield::HeightField::from_rest_volume3d(rest, 64);
    let adaptive_filter =
        crate::cam::rest_machining::adaptive_audit::filter_adaptive_candidates_heightfield(
            &mut candidates,
            rest,
            &hf,
        );

    CandidateEvalReport {
        candidates,
        eval_ms: t0.elapsed().as_secs_f64() * 1000.0,
        component_features,
        classify_ms,
        adaptive_filter,
    }
}

fn annotate_candidate(
    c: &mut RestMachiningCandidate,
    features: Option<&RestComponentFeatures3D>,
    tool: Option<&CuttingToolSpec>,
) {
    if let Some(f) = features {
        c.surface_class = Some(f.class);
        c.features = Some(f.clone());
    }
    c.reachability = reachability_from_status(c.status, c.reject.as_ref());
    // Phase 13.7 — concrete tool assembly; missing holder ≠ Clear.
    if let Some(t) = tool {
        let profile = ToolAssemblyProfile::from_tool(t);
        c.accessibility_note = Some(profile.notes.join("; "));
        if !profile.holder_geometry_known {
            c.accessibility = Some(RestAccessStatus::Unknown);
            c.collision_status = Some(CollisionStatus::Unknown);
            if matches!(c.reachability, RestReachability::Reachable) {
                c.reachability = RestReachability::Unknown;
            }
        } else {
            // Provisional: path-level Clear only after Preflight accessibility gate.
            c.accessibility = None;
            c.collision_status = None;
        }
    }
}

fn reject_shell(
    comp: &RestMaterialComponent,
    approach: DVec3,
    status: RestMachiningStatus,
    reject: Option<RestCandidateReject>,
    region: RestRegion2D,
) -> RestMachiningCandidate {
    RestMachiningCandidate {
        component_id: comp.id,
        status,
        reject,
        operation_kind: None,
        tool_id: None,
        tool_name: None,
        tool_diameter_mm: None,
        approach,
        cut_frame_origin: DVec3::new(comp.centroid.x, comp.centroid.y, comp.z_min),
        feature: None,
        boundary_polyline: region.outer,
        inner_boundary_polylines: region.inners,
        source_fingerprint: comp.source_fingerprint.clone(),
        notes: region.notes,
        erode_mm: None,
        pocket_contour_status: Some(region.status),
        surface_class: None,
        features: None,
        reachability: RestReachability::PresentUnreachable,
        accessibility: None,
        collision_status: None,
        accessibility_note: None,
        z_band_id: None,
        z_band_z_min_mm: None,
        z_band_z_max_mm: None,
        adaptive_engage_mm: None,
    }
}

fn evaluate_tool_strategies(
    comp: &RestMaterialComponent,
    rest: &RestVolume3D,
    tool: &CuttingToolSpec,
    body_id: BodyId,
    spindle_axis: DVec3,
    region: &RestRegion2D,
    class: RestSurfaceClass,
) -> Vec<RestMachiningCandidate> {
    let mut out = Vec::new();
    let primary = comp.principal_extent.x.max(1e-6);
    let secondary = comp.principal_extent.y.max(1e-6);
    let aspect = primary.max(secondary) / primary.min(secondary);
    let min_w = primary.min(secondary);
    let elongated = aspect >= 1.75;
    let narrow = min_w < 4.0 * tool.diameter;

    // Geometric gates remain authoritative (Phase 13.4/13.5). Classification
    // annotates preference and may *add* alternatives, never silently remove a
    // geometrically valid strategy.
    let class_prefers = |k: OperationKind| class.preferred_strategies().contains(&k);

    // StockClearing: compact filled regions without islands.
    if !region.has_inners() && region.fill_factor >= 0.45 {
        let mut c = evaluate_stock_clear(comp, rest, tool, body_id, spindle_axis, region);
        c.notes.push(t!(
            "rest.candidate.class_to",
            class = class.label_de(),
            strategy = "StockClearing",
            preferred = if class_prefers(OperationKind::StockClearing) {
                t!("rest.candidate.preferred")
            } else {
                ""
            }
        ));
        out.push(c);
    }

    // Pocket: islands, concave, rings, or any valid closed region as alternative.
    if region.status.is_valid() && region.outer.len() >= 4 {
        let pocket_fit = region.has_inners()
            || region.concave
            || region.fill_factor < 0.55
            || !elongated
            || class_prefers(OperationKind::PocketMilling);
        if pocket_fit {
            let mut c = evaluate_pocket(comp, rest, tool, body_id, spindle_axis, region);
            c.notes.push(t!(
                "rest.candidate.class_to",
                class = class.label_de(),
                strategy = "Pocket",
                preferred = if class_prefers(OperationKind::PocketMilling) {
                    t!("rest.candidate.preferred")
                } else {
                    ""
                }
            ));
            out.push(c);
        }
    }

    // Contour: elongated / narrow strips, or valid closed outer as alternative.
    if region.status.is_valid() && region.outer.len() >= 4 {
        let contour_fit = elongated
            || narrow
            || !region.has_inners()
            || class_prefers(OperationKind::ContourMilling);
        if contour_fit {
            let prefer = if class_prefers(OperationKind::ContourMilling) {
                t!("rest.candidate.preferred")
            } else {
                ""
            };
            for mut c in evaluate_contour_bands(comp, rest, tool, body_id, spindle_axis, region) {
                c.notes
                    .push(t!("rest.candidate.class_to", class = class.label_de(), strategy = "Contour", preferred = prefer));
                out.push(c);
            }
        }
    }

    // AdaptiveClearing: trochoidal rest clearing via existing adaptive_clear_trochoid.
    // Prefer compact / concave / deep / class preference; still require valid closed wire.
    if region.status.is_valid() && region.outer.len() >= 4 {
        let adaptive_fit = class_prefers(OperationKind::AdaptiveClearing)
            || region.fill_factor >= 0.35
            || region.concave
            || !narrow;
        if adaptive_fit {
            let prefer = if class_prefers(OperationKind::AdaptiveClearing) {
                t!("rest.candidate.preferred")
            } else {
                ""
            };
            for mut c in evaluate_adaptive_bands(comp, rest, tool, body_id, spindle_axis, region) {
                c.notes
                    .push(t!("rest.candidate.class_to", class = class.label_de(), strategy = "Adaptive", preferred = prefer));
                out.push(c);
            }
        }
    }

    if out.is_empty() {
        out.push(reject_shell(
            comp,
            spindle_axis,
            RestMachiningStatus::NoSupportedStrategy,
            Some(RestCandidateReject::NoSupportedStrategy),
            region.clone(),
        ));
    }
    out
}

fn tool_common_reject(
    tool: &CuttingToolSpec,
    depth: f64,
    region: &RestRegion2D,
    approach: DVec3,
    origin: DVec3,
    comp: &RestMaterialComponent,
) -> Option<RestMachiningCandidate> {
    if !matches!(
        tool.kind,
        ToolKind::EndMill | ToolKind::FaceMill | ToolKind::BullNose | ToolKind::BallMill
    ) {
        return Some(base_cand(
            comp,
            approach,
            origin,
            RestMachiningStatus::NoSuitableTool,
            Some(RestCandidateReject::NoSuitableTool),
            None,
            None,
            region.outer.clone(),
            region.inners.clone(),
            None,
            region,
            vec![],
        ));
    }
    if matches!(RemovalProfile::from_tool(tool), RemovalProfile::Unsupported) {
        return Some(base_cand(
            comp,
            approach,
            origin,
            RestMachiningStatus::Rejected,
            Some(RestCandidateReject::UnsupportedToolProfile),
            None,
            Some(tool),
            region.outer.clone(),
            region.inners.clone(),
            None,
            region,
            vec![],
        ));
    }
    // M45: l3 for relieved tools (neck thinner than Ø), else l2.
    if tool.usable_depth() + 1e-6 < depth {
        return Some(base_cand(
            comp,
            approach,
            origin,
            RestMachiningStatus::ToolReachInsufficient,
            Some(RestCandidateReject::ToolReachInsufficient {
                flute_mm: tool.usable_depth(),
                depth_mm: depth,
            }),
            None,
            Some(tool),
            region.outer.clone(),
            region.inners.clone(),
            None,
            region,
            vec![],
        ));
    }
    None
}

fn evaluate_pocket(
    comp: &RestMaterialComponent,
    rest: &RestVolume3D,
    tool: &CuttingToolSpec,
    body_id: BodyId,
    spindle_axis: DVec3,
    region: &RestRegion2D,
) -> RestMachiningCandidate {
    let mut notes = region.notes.clone();
    notes.push(t!(
        "rest.candidate.pocket_contour",
        status = region.status.label_de(),
        fill = format!("{:.2}", region.fill_factor),
        concave = region.concave,
        inners = region.inners.len()
    ));
    let approach = spindle_axis;
    let z_span = (comp.z_max - comp.z_min)
        .max(comp.principal_extent.z)
        .max(0.5);
    // Floor-origin paths cut to local z=0. With islands, leave the lower band
    // (boss height) uncut so tips stay above CorrectMaterial bosses. Without
    // islands, leave a half-cell floor skin against RestVolume3D tip−flute carve.
    let floor_pad = if region.has_inners() {
        (z_span * 0.55).max(tool.diameter).min(z_span * 0.85)
    } else {
        (0.5 * rest.cell_size().z).min(z_span * 0.25)
    };
    let origin = DVec3::new(comp.centroid.x, comp.centroid.y, comp.z_min + floor_pad);
    let depth = (comp.z_max - origin.z).max(0.5);
    let primary = comp.principal_extent.x.max(1.0);
    let secondary = comp.principal_extent.y.max(1.0);
    let safe_width = primary.min(secondary);
    notes.push(t!(
        "rest.candidate.pocket_floor",
        pad = format!("{floor_pad:.2}"),
        depth = format!("{depth:.2}")
    ));

    if let Some(r) = tool_common_reject(tool, depth, region, approach, origin, comp) {
        return r;
    }

    if !region.status.is_valid() {
        let status = match region.status {
            PocketContourStatus::PocketGeometryOpen => RestMachiningStatus::PocketGeometryOpen,
            PocketContourStatus::PocketGeometrySelfIntersecting => {
                RestMachiningStatus::PocketGeometrySelfIntersecting
            }
            PocketContourStatus::PocketTopologyInvalid => {
                RestMachiningStatus::PocketTopologyInvalid
            }
            _ => RestMachiningStatus::GeometryInsufficient,
        };
        return base_cand(
            comp,
            approach,
            origin,
            status,
            Some(RestCandidateReject::PocketGeometry {
                status: region.status,
                reason: t!("rest.candidate.pocket_unusable").into(),
            }),
            Some(OperationKind::PocketMilling),
            Some(tool),
            region.outer.clone(),
            region.inners.clone(),
            None,
            region,
            notes,
        );
    }

    // Pocket planner insets by −R; pre-erode by R+cell so cutting stays inside Rest.
    let erode = pocket_erode_mm(tool.diameter, rest);
    notes.push(format!(
        "Pocket-Erosion={erode:.3} mm (= R + cell; Planner inset −R); Ø={:.2}",
        tool.diameter
    ));

    if safe_width <= tool.diameter + 2.0 * erode + 1e-6 {
        return base_cand(
            comp,
            approach,
            origin,
            RestMachiningStatus::ToolTooLarge,
            Some(RestCandidateReject::ToolTooLarge {
                diameter_mm: tool.diameter,
                safe_width_mm: safe_width,
                required_erode_mm: erode,
            }),
            Some(OperationKind::PocketMilling),
            Some(tool),
            region.outer.clone(),
            region.inners.clone(),
            Some(erode),
            region,
            notes,
        );
    }

    let lift_z = |poly: &[DVec3]| -> Vec<DVec3> {
        poly.iter()
            .map(|p| DVec3::new(p.x, p.y, origin.z))
            .collect()
    };
    let outer_src = lift_z(&region.outer);
    let outer = erode_boundary_toward_centroid(&outer_src, origin, erode);
    if outer.len() < 3 {
        return base_cand(
            comp,
            approach,
            origin,
            RestMachiningStatus::InsufficientSafeRegion,
            Some(RestCandidateReject::InsufficientSafeRegion {
                diameter_mm: tool.diameter,
                reason: t!("rest.candidate.pocket_outer_empty").into(),
            }),
            Some(OperationKind::PocketMilling),
            Some(tool),
            region.outer.clone(),
            region.inners.clone(),
            Some(erode),
            region,
            notes,
        );
    }

    // Grow island keep-outs: raster holes underestimate B-Rep bosses; planner
    // adds R+0.75 once more. Expand by 2D+erode so tool centres stay clear.
    let island_grow = 2.0 * tool.diameter + erode;
    let inners: Vec<Vec<DVec3>> = region
        .inners
        .iter()
        .map(|inner| {
            let lifted = lift_z(inner);
            let n = lifted.len().saturating_sub(1).max(1);
            let c = lifted.iter().take(n).fold(DVec3::ZERO, |a, p| a + *p) / n as f64;
            expand_boundary_from_centroid(&lifted, c, island_grow)
        })
        .filter(|p| p.len() >= 3)
        .collect();
    notes.push(t!(
        "rest.candidate.island_keepout",
        grow = format!("{island_grow:.2}"),
        n = inners.len()
    ));
    let feature = make_pocket_feature(
        comp,
        body_id,
        origin,
        approach,
        primary,
        secondary,
        depth,
        outer.clone(),
        inners.clone(),
    );

    finalize_candidate(
        comp,
        tool,
        approach,
        origin,
        OperationKind::PocketMilling,
        feature,
        outer,
        inners,
        Some(erode),
        region,
        notes,
        spindle_axis,
    )
}

fn evaluate_stock_clear(
    comp: &RestMaterialComponent,
    rest: &RestVolume3D,
    tool: &CuttingToolSpec,
    body_id: BodyId,
    spindle_axis: DVec3,
    region: &RestRegion2D,
) -> RestMachiningCandidate {
    let mut notes = region.notes.clone();
    let approach = spindle_axis;
    let origin = DVec3::new(comp.centroid.x, comp.centroid.y, comp.z_min);
    let depth = (comp.z_max - comp.z_min)
        .max(comp.principal_extent.z)
        .max(0.5);
    let primary = comp.principal_extent.x.max(1.0);
    let secondary = comp.principal_extent.y.max(1.0);
    let safe_width = primary.min(secondary);
    let raw = region.outer.clone();

    if let Some(r) = tool_common_reject(tool, depth, region, approach, origin, comp) {
        return r;
    }

    if raw.len() < 3 {
        return base_cand(
            comp,
            approach,
            origin,
            RestMachiningStatus::GeometryInsufficient,
            Some(RestCandidateReject::EmptyBoundary),
            Some(OperationKind::StockClearing),
            Some(tool),
            raw,
            Vec::new(),
            None,
            region,
            notes,
        );
    }

    // Rings without reconstructed inners must not use StockClearing.
    if region.fill_factor < 0.45 {
        notes.push(t!(
            "rest.candidate.fill_low",
            fill = format!("{:.2}", region.fill_factor)
        ));
        return base_cand(
            comp,
            approach,
            origin,
            RestMachiningStatus::NoSupportedStrategy,
            Some(RestCandidateReject::GeometryInsufficient {
                reason: t!("rest.candidate.ring_cavity").into(),
            }),
            Some(OperationKind::StockClearing),
            Some(tool),
            raw,
            region.inners.clone(),
            None,
            region,
            notes,
        );
    }

    let erode = safe_erode_mm(tool.diameter, rest);
    notes.push(format!(
        "StockClear-Erosion={erode:.3} mm (= 2·R + ½·cell); Ø={:.2}",
        tool.diameter
    ));
    if safe_width <= 2.0 * erode + 1e-6 {
        return base_cand(
            comp,
            approach,
            origin,
            RestMachiningStatus::ToolTooLarge,
            Some(RestCandidateReject::ToolTooLarge {
                diameter_mm: tool.diameter,
                safe_width_mm: safe_width,
                required_erode_mm: erode,
            }),
            Some(OperationKind::StockClearing),
            Some(tool),
            raw,
            Vec::new(),
            Some(erode),
            region,
            notes,
        );
    }

    let boundary = erode_boundary_toward_centroid(&raw, origin, erode);
    if boundary.len() < 3 {
        return base_cand(
            comp,
            approach,
            origin,
            RestMachiningStatus::InsufficientSafeRegion,
            Some(RestCandidateReject::InsufficientSafeRegion {
                diameter_mm: tool.diameter,
                reason: t!("rest.candidate.silhouette_empty").into(),
            }),
            Some(OperationKind::StockClearing),
            Some(tool),
            raw,
            Vec::new(),
            Some(erode),
            region,
            notes,
        );
    }

    let feature = make_face_feature(
        comp,
        body_id,
        origin,
        approach,
        primary,
        secondary,
        depth,
        boundary.clone(),
    );
    finalize_candidate(
        comp,
        tool,
        approach,
        origin,
        OperationKind::StockClearing,
        feature,
        boundary,
        Vec::new(),
        Some(erode),
        region,
        notes,
        spindle_axis,
    )
}

/// Max radial engagement for Adaptive rest [mm] — capped fraction of diameter.
pub fn adaptive_max_engage_mm(tool_diameter_mm: f64) -> f64 {
    (tool_diameter_mm * 0.30).clamp(0.4, tool_diameter_mm.max(0.5) * 0.45)
}

pub use crate::geometry::tolerances::ADAPTIVE_ENGAGE_GATE_TOL_MM;

/// U4 (a) — planned Adaptive rest engagement (= trochoid stepover input) [mm].
///
/// The engage gate accepts only when `value + bound ≤ limit + tol`, with
/// `bound = max(R/16, ½·min(cell_x, cell_y))` (radial sample step / half cell of
/// the rest grid) and `limit = adaptive_max_engage_mm(D)`. Planning exactly at
/// the limit (pre-U4) can therefore never be proven. The planner keeps that
/// margin plus one radial sample step (measurement quantisation):
/// `engage = min(limit, limit + tol − bound − R/16)`, floored at 0.1 mm.
/// The gate itself (limit, bound, tolerance) is unchanged; on coarse grids the
/// trochoid generator's own minimum engagement may still keep the path above
/// the provable value, and the gate then rejects (fail-closed).
pub fn adaptive_planned_engage_mm(tool_diameter_mm: f64, rest: &RestVolume3D) -> f64 {
    let limit = adaptive_max_engage_mm(tool_diameter_mm);
    let r = (tool_diameter_mm * 0.5).max(0.0);
    let cell = rest.cell_size();
    let bound = (r / 16.0).max(0.5 * cell.x.min(cell.y));
    (limit + ADAPTIVE_ENGAGE_GATE_TOL_MM - bound - r / 16.0)
        .min(limit)
        .max(0.1)
}

/// Trochoid loop radius used by `adaptive_clear_trochoid` for a given engagement.
pub fn adaptive_loop_radius_mm(engage_mm: f64) -> f64 {
    (engage_mm * 0.55).max(0.4)
}

#[cfg(test)]
/// Independent trochoid engagement from observed loop radius (does **not** call
/// [`adaptive_max_engage_mm`]). Inverts `loop_r = max(0.4, engage·0.55)`.
pub fn independent_engage_from_loop_radius_mm(loop_r_mm: f64) -> f64 {
    if loop_r_mm <= 0.4 + 1e-9 {
        // Ambiguous floor — report the geometric lower bound implied by loop_r.
        return loop_r_mm / 0.55;
    }
    loop_r_mm / 0.55
}

#[cfg(test)]
/// Independent radial engagement from guide stepover used by Adaptive trochoid
/// (`so = max(engage·1.6, 2·loop_r)`). Does not call [`adaptive_max_engage_mm`].
pub fn independent_engage_from_stepover_mm(stepover_mm: f64, loop_r_mm: f64) -> f64 {
    // When so equals the 2·loop_r floor, invert via loop radius; otherwise so/1.6.
    if (stepover_mm - 2.0 * loop_r_mm).abs() < 1e-6 {
        independent_engage_from_loop_radius_mm(loop_r_mm)
    } else {
        stepover_mm / 1.6
    }
}

#[cfg(test)]
/// Sample radial cut width along a straight feed by counting Occupancy hits under
/// the tool disk — independent of the Adaptive planner engage helper.
pub fn independent_radial_engage_vs_occupancy_mm(
    rest: &RestVolume3D,
    tip_a: DVec3,
    tip_b: DVec3,
    tool_radius_mm: f64,
    samples: usize,
) -> f64 {
    let n = samples.max(2);
    let cell = rest.cell_size();
    let mut max_depth = 0.0_f64;
    for i in 0..n {
        let t = i as f64 / (n - 1) as f64;
        let tip = tip_a + (tip_b - tip_a) * t;
        // Probe along +X from tip center for first empty→occupied transition depth.
        let mut depth = 0.0;
        let steps = 16usize;
        for s in 0..=steps {
            let d = tool_radius_mm * (s as f64 / steps as f64);
            let p = tip + DVec3::new(d, 0.0, 0.0);
            if rest.contains_world(p) {
                depth = d;
            }
        }
        // Also probe −X, ±Y
        for dir in [
            DVec3::new(-1.0, 0.0, 0.0),
            DVec3::new(0.0, 1.0, 0.0),
            DVec3::new(0.0, -1.0, 0.0),
        ] {
            let mut d_hit = 0.0;
            for s in 0..=steps {
                let d = tool_radius_mm * (s as f64 / steps as f64);
                let p = tip + dir * d;
                if rest.contains_world(p) {
                    d_hit = d;
                }
            }
            depth = depth.max(d_hit);
        }
        // Engagement ≈ how far material reaches from periphery toward center.
        // Free air at center → 0; full disk filled → ≈ diameter (clamped to R as radial).
        let radial = if rest.contains_world(tip) {
            // Center in material: engagement up to R if periphery still in material.
            depth.min(tool_radius_mm)
        } else {
            // Center free: radial width of material ring under disk.
            (tool_radius_mm - (tool_radius_mm - depth).max(0.0)).min(tool_radius_mm)
        };
        max_depth = max_depth.max(radial);
        let _ = cell;
    }
    max_depth
}

/// Adaptive containment inset: R + ½·cell + trochoid loop_r.
///
/// Planner Face-family grows the silhouette by +R for tool-center bounds; trochoid
/// arcs then extend another `loop_r` beyond the sampled center. Both are covered once.
pub fn adaptive_containment_inset_mm(tool_diameter_mm: f64, rest: &RestVolume3D) -> f64 {
    let r = (tool_diameter_mm * 0.5).max(0.0);
    let cell = rest.cell_size();
    let pad = 0.5 * cell.x.max(cell.y);
    let loop_r = adaptive_loop_radius_mm(adaptive_max_engage_mm(tool_diameter_mm));
    // Phase 13.14.3: +1·R keeps trochoid orbits + tip disk clear of the finished
    // skin under fine Occupancy (was Gouge 0→10 cells at +½·R). Tighter, not looser.
    r + pad + loop_r + r
}

/// Phase 13.14 — one AdaptiveClearing candidate per occupancy Z-band.
fn evaluate_adaptive_bands(
    comp: &RestMaterialComponent,
    rest: &RestVolume3D,
    tool: &CuttingToolSpec,
    body_id: BodyId,
    spindle_axis: DVec3,
    region: &RestRegion2D,
) -> Vec<RestMachiningCandidate> {
    let approach = spindle_axis;
    let cell_z = rest.cell_size().z;
    let floor_skin = (0.5 * cell_z).min((comp.z_max - comp.z_min).abs() * 0.15);
    let frame = CutFrame::from_approach(
        DVec3::new(comp.centroid.x, comp.centroid.y, comp.z_max),
        approach,
    );
    let depth_plan = plan_contour_depths(comp, rest, &frame, floor_skin);
    let mut shared = region.notes.clone();
    shared.extend(depth_plan.notes.iter().cloned());
    shared.push(t!(
        "rest.candidate.adaptive_multiband",
        n = depth_plan.bands.len(),
        ms = format!("{:.2}", depth_plan.extract_ms)
    ));
    if depth_plan.bands.is_empty() {
        let origin = DVec3::new(comp.centroid.x, comp.centroid.y, comp.z_min);
        return vec![base_cand(
            comp,
            approach,
            origin,
            RestMachiningStatus::GeometryInsufficient,
            Some(RestCandidateReject::PocketGeometry {
                status: region.status,
                reason: t!("rest.candidate.adaptive_no_bands").into(),
            }),
            Some(OperationKind::AdaptiveClearing),
            Some(tool),
            region.outer.clone(),
            region.inners.clone(),
            None,
            region,
            shared,
        )];
    }
    depth_plan
        .bands
        .iter()
        .map(|band| evaluate_adaptive_one_band(comp, rest, tool, body_id, approach, band, &shared))
        .collect()
}

fn evaluate_adaptive_one_band(
    parent: &RestMaterialComponent,
    rest: &RestVolume3D,
    tool: &CuttingToolSpec,
    body_id: BodyId,
    approach: DVec3,
    band: &ContourDepthBand,
    shared_notes: &[String],
) -> RestMachiningCandidate {
    let comp = &band.band_component;
    let region = &band.region;
    let mut notes = shared_notes.to_vec();
    let (n_outer, n_inner, n_island) = topology_counts(region);
    let engage = adaptive_max_engage_mm(tool.diameter);
    let inset = adaptive_containment_inset_mm(tool.diameter, rest);
    notes.push(format!(
        "Adaptive-Band {} z=[{:.3},{:.3}] iz=[{}..{}]: {} · outer={} inner={} islands={} · \
         max_engage={engage:.2} mm · planned_engage={:.3} mm · containment_inset={inset:.2} mm",
        band.band_id,
        band.z_min_mm,
        band.z_max_mm,
        band.iz_lo,
        band.iz_hi,
        region.status.label_de(),
        n_outer,
        n_inner,
        n_island,
        adaptive_planned_engage_mm(tool.diameter, rest)
    ));

    // Face-family Adaptive: origin at band TOP (local z=0); cut to −depth (toward floor).
    // Floor origin would drive trochoid below Rohteil-Boden → BlockedByWorkpiece.
    let origin = DVec3::new(comp.centroid.x, comp.centroid.y, band.z_max_mm);
    let depth = (band.z_max_mm - band.z_min_mm).max(0.5);
    let primary = comp.principal_extent.x.max(1.0);
    let secondary = comp.principal_extent.y.max(1.0);
    let safe_width = primary.min(secondary);
    let frame = CutFrame::from_approach(origin, approach);

    let planned_engage = adaptive_planned_engage_mm(tool.diameter, rest);
    let tag = |mut c: RestMachiningCandidate| -> RestMachiningCandidate {
        c.z_band_id = Some(band.band_id);
        c.z_band_z_min_mm = Some(band.z_min_mm);
        c.z_band_z_max_mm = Some(band.z_max_mm);
        c.adaptive_engage_mm = Some(planned_engage);
        c
    };

    if !region.status.is_valid() {
        let status = match region.status {
            PocketContourStatus::PocketGeometryOpen => RestMachiningStatus::PocketGeometryOpen,
            PocketContourStatus::PocketGeometrySelfIntersecting => {
                RestMachiningStatus::PocketGeometrySelfIntersecting
            }
            PocketContourStatus::PocketTopologyInvalid => {
                RestMachiningStatus::PocketTopologyInvalid
            }
            _ => RestMachiningStatus::GeometryInsufficient,
        };
        return tag(base_cand(
            parent,
            approach,
            origin,
            status,
            Some(RestCandidateReject::PocketGeometry {
                status: region.status,
                reason: t!("rest.candidate.adaptive_band_topology", band = band.band_id),
            }),
            Some(OperationKind::AdaptiveClearing),
            Some(tool),
            region.outer.clone(),
            region.inners.clone(),
            None,
            region,
            notes,
        ));
    }

    if let Some(r) = tool_common_reject(tool, depth, region, approach, origin, comp) {
        let mut r = r;
        r.operation_kind = Some(OperationKind::AdaptiveClearing);
        return tag(r);
    }

    // Narrow channel / vanishing region: tool must fit with containment inset.
    if safe_width <= tool.diameter + 2.0 * inset + 1e-6 {
        return tag(base_cand(
            parent,
            approach,
            origin,
            RestMachiningStatus::ToolTooLarge,
            Some(RestCandidateReject::ToolTooLarge {
                diameter_mm: tool.diameter,
                safe_width_mm: safe_width,
                required_erode_mm: inset,
            }),
            Some(OperationKind::AdaptiveClearing),
            Some(tool),
            region.outer.clone(),
            region.inners.clone(),
            Some(inset),
            region,
            notes,
        ));
    }

    let lift_z = |poly: &[DVec3]| -> Vec<DVec3> {
        poly.iter()
            .map(|p| DVec3::new(p.x, p.y, origin.z))
            .collect()
    };
    let outer_src = lift_z(&region.outer);
    let inset_wire = parallel_inset_outer_world(&outer_src, &frame, origin.z, inset);
    let Some(p) = inset_wire.filter(|w| w.len() >= 3) else {
        return tag(base_cand(
            parent,
            approach,
            origin,
            RestMachiningStatus::InsufficientSafeRegion,
            Some(RestCandidateReject::InsufficientSafeRegion {
                diameter_mm: tool.diameter,
                reason: t!("rest.candidate.adaptive_band_inset_failed", band = band.band_id),
            }),
            Some(OperationKind::AdaptiveClearing),
            Some(tool),
            region.outer.clone(),
            region.inners.clone(),
            Some(inset),
            region,
            notes,
        ));
    };
    notes.push(t!(
        "rest.candidate.adaptive_band_inset_ok",
        band = band.band_id,
        z = format!("{:.3}", origin.z),
        depth = format!("{depth:.2}")
    ));
    let outer: Vec<DVec3> = p;

    let r_tool = tool.diameter * 0.5;
    let mut inners: Vec<Vec<DVec3>> = Vec::new();
    for (i, inner) in region.inners.iter().enumerate() {
        let lifted = lift_z(inner);
        if lifted.len() < 3 {
            continue;
        }
        match parallel_grow_inner_world(&lifted, &frame, origin.z, r_tool) {
            Some(g) if g.len() >= 3 => inners.push(g),
            _ => {
                notes.push(t!(
                    "rest.candidate.adaptive_island_grow_failed",
                    band = band.band_id,
                    i = i
                ));
                inners.push(lifted);
            }
        }
    }
    notes.push(format!(
        "Adaptive: Trochoid-Planer (adaptive_clear_trochoid) · stepover≡max_engage={engage:.2}"
    ));

    let feature = make_adaptive_feature(
        parent,
        body_id,
        origin,
        approach,
        primary,
        secondary,
        depth,
        outer.clone(),
        inners.clone(),
        band.band_id,
    );
    tag(finalize_candidate(
        parent,
        tool,
        approach,
        origin,
        OperationKind::AdaptiveClearing,
        feature,
        outer,
        inners,
        Some(inset),
        region,
        notes,
        approach,
    ))
}

/// Phase 13.13.1 — one Contour candidate per occupancy Z-band.
fn evaluate_contour_bands(
    comp: &RestMaterialComponent,
    rest: &RestVolume3D,
    tool: &CuttingToolSpec,
    body_id: BodyId,
    spindle_axis: DVec3,
    region: &RestRegion2D,
) -> Vec<RestMachiningCandidate> {
    let approach = spindle_axis;
    let cell_z = rest.cell_size().z;
    let floor_skin = (0.5 * cell_z).min((comp.z_max - comp.z_min).abs() * 0.15);
    let frame = CutFrame::from_approach(
        DVec3::new(comp.centroid.x, comp.centroid.y, comp.z_max),
        approach,
    );
    let depth_plan = plan_contour_depths(comp, rest, &frame, floor_skin);
    let mut shared_notes = region.notes.clone();
    shared_notes.extend(depth_plan.notes.iter().cloned());
    shared_notes.push(t!(
        "rest.candidate.multiband",
        n = depth_plan.bands.len(),
        ms = format!("{:.2}", depth_plan.extract_ms)
    ));

    if depth_plan.bands.is_empty() {
        let origin = DVec3::new(comp.centroid.x, comp.centroid.y, comp.z_max);
        let mut notes = shared_notes;
        notes.push(depth_plan.reject.unwrap_or(t!("rest.candidate.no_bands")).to_string());
        return vec![base_cand(
            comp,
            approach,
            origin,
            RestMachiningStatus::GeometryInsufficient,
            Some(RestCandidateReject::PocketGeometry {
                status: region.status,
                reason: t!("rest.candidate.contour_no_bands").into(),
            }),
            Some(OperationKind::ContourMilling),
            Some(tool),
            region.outer.clone(),
            region.inners.clone(),
            None,
            region,
            notes,
        )];
    }

    depth_plan
        .bands
        .iter()
        .map(|band| {
            evaluate_contour_one_band(comp, rest, tool, body_id, approach, band, &shared_notes)
        })
        .collect()
}

fn evaluate_contour_one_band(
    parent: &RestMaterialComponent,
    rest: &RestVolume3D,
    tool: &CuttingToolSpec,
    body_id: BodyId,
    approach: DVec3,
    band: &ContourDepthBand,
    shared_notes: &[String],
) -> RestMachiningCandidate {
    let comp = &band.band_component;
    let region = &band.region;
    let mut notes = shared_notes.to_vec();
    let (n_outer, n_inner, n_island) = topology_counts(region);
    notes.push(format!(
        "Contour-Band {} z=[{:.3},{:.3}] iz=[{}..{}]: {} · fill={:.2} · concave={} · \
         outer={} inner={} islands={}",
        band.band_id,
        band.z_min_mm,
        band.z_max_mm,
        band.iz_lo,
        band.iz_hi,
        region.status.label_de(),
        region.fill_factor,
        region.concave,
        n_outer,
        n_inner,
        n_island
    ));

    let origin = DVec3::new(comp.centroid.x, comp.centroid.y, band.z_max_mm);
    let depth = (band.z_max_mm - band.z_min_mm).max(0.5);
    let primary = comp.principal_extent.x.max(1.0);
    let secondary = comp.principal_extent.y.max(1.0);
    let safe_width = primary.min(secondary);
    let frame = CutFrame::from_approach(origin, approach);
    notes.push(t!(
        "rest.candidate.band_face",
        z = format!("{:.3}", band.z_max_mm),
        depth = format!("{depth:.2}"),
        floor = format!("{:.3}", band.z_min_mm)
    ));

    let tag = |mut c: RestMachiningCandidate| -> RestMachiningCandidate {
        c.z_band_id = Some(band.band_id);
        c.z_band_z_min_mm = Some(band.z_min_mm);
        c.z_band_z_max_mm = Some(band.z_max_mm);
        c
    };

    if !region.status.is_valid() {
        let status = match region.status {
            PocketContourStatus::PocketGeometryOpen => RestMachiningStatus::PocketGeometryOpen,
            PocketContourStatus::PocketGeometrySelfIntersecting => {
                RestMachiningStatus::PocketGeometrySelfIntersecting
            }
            PocketContourStatus::PocketTopologyInvalid => {
                RestMachiningStatus::PocketTopologyInvalid
            }
            _ => RestMachiningStatus::GeometryInsufficient,
        };
        return tag(base_cand(
            parent,
            approach,
            origin,
            status,
            Some(RestCandidateReject::PocketGeometry {
                status: region.status,
                reason: t!("rest.candidate.band_contour_unusable", band = band.band_id),
            }),
            Some(OperationKind::ContourMilling),
            Some(tool),
            region.outer.clone(),
            region.inners.clone(),
            None,
            region,
            notes,
        ));
    }

    if let Some(r) = tool_common_reject(tool, depth, region, approach, origin, comp) {
        return tag(r);
    }

    let erode = contour_erode_mm(tool.diameter, rest);
    notes.push(format!(
        "Contour-Inset={erode:.3} mm (= 2R + ½·cell; Parallel-Offset); Ø={:.2}",
        tool.diameter
    ));

    if safe_width <= tool.diameter + 2.0 * erode + 1e-6 {
        return tag(base_cand(
            parent,
            approach,
            origin,
            RestMachiningStatus::ToolTooLarge,
            Some(RestCandidateReject::ToolTooLarge {
                diameter_mm: tool.diameter,
                safe_width_mm: safe_width,
                required_erode_mm: erode,
            }),
            Some(OperationKind::ContourMilling),
            Some(tool),
            region.outer.clone(),
            region.inners.clone(),
            Some(erode),
            region,
            notes,
        ));
    }

    let lift_z = |poly: &[DVec3]| -> Vec<DVec3> {
        poly.iter()
            .map(|p| DVec3::new(p.x, p.y, origin.z))
            .collect()
    };
    let outer_src = lift_z(&region.outer);
    let outer = match parallel_inset_outer_world(&outer_src, &frame, origin.z, erode) {
        Some(p) if p.len() >= 3 => {
            notes.push(t!("rest.candidate.band_inset_ok", band = band.band_id));
            p
        }
        _ => {
            return tag(base_cand(
                parent,
                approach,
                origin,
                RestMachiningStatus::InsufficientSafeRegion,
                Some(RestCandidateReject::InsufficientSafeRegion {
                    diameter_mm: tool.diameter,
                    reason: t!("rest.candidate.band_inset_failed", band = band.band_id),
                }),
                Some(OperationKind::ContourMilling),
                Some(tool),
                region.outer.clone(),
                region.inners.clone(),
                Some(erode),
                region,
                notes,
            ));
        }
    };

    let r_tool = tool.diameter * 0.5;
    let mut inners: Vec<Vec<DVec3>> = Vec::new();
    for (i, inner) in region.inners.iter().enumerate() {
        let lifted = lift_z(inner);
        if lifted.len() < 3 {
            continue;
        }
        match parallel_grow_inner_world(&lifted, &frame, origin.z, r_tool) {
            Some(g) if g.len() >= 3 => inners.push(g),
            _ => {
                notes.push(t!(
                    "rest.candidate.band_inner_grow_failed",
                    band = band.band_id,
                    i = i
                ));
                inners.push(lifted);
            }
        }
    }
    if !inners.is_empty() {
        notes.push(t!(
            "rest.candidate.band_keepouts",
            band = band.band_id,
            n = inners.len()
        ));
    }

    let feature = make_contour_feature(
        parent,
        body_id,
        origin,
        approach,
        primary,
        secondary,
        depth,
        outer.clone(),
        inners.clone(),
        band.band_id,
    );
    tag(finalize_candidate(
        parent,
        tool,
        approach,
        origin,
        OperationKind::ContourMilling,
        feature,
        outer,
        inners,
        Some(erode),
        region,
        notes,
        approach,
    ))
}

fn finalize_candidate(
    comp: &RestMaterialComponent,
    tool: &CuttingToolSpec,
    approach: DVec3,
    origin: DVec3,
    kind: OperationKind,
    feature: CamFeature,
    boundary: Vec<DVec3>,
    inners: Vec<Vec<DVec3>>,
    erode: Option<f64>,
    region: &RestRegion2D,
    mut notes: Vec<String>,
    _spindle_axis: DVec3,
) -> RestMachiningCandidate {
    let geo = evaluate_strategy(&feature, kind, approach);
    notes.extend(geo.messages.iter().cloned());
    if matches!(
        geo.verdict,
        StrategyVerdict::Unsuitable | StrategyVerdict::InsufficientlyChecked
    ) {
        return base_cand(
            comp,
            approach,
            origin,
            RestMachiningStatus::NoSupportedStrategy,
            Some(RestCandidateReject::NoSupportedStrategy),
            Some(kind),
            Some(tool),
            boundary,
            inners,
            erode,
            region,
            notes,
        );
    }
    // 3-axis release: capability is vs. machine primary (Z), not vs. the same
    // approach vector. Comparing approach==spindle_axis would always look untilted
    // and incorrectly Feasible for 3+2 / tilted Contour (Phase 13.13).
    let setup_axis = DVec3::Z;
    let mach = evaluate_machine_capability(approach, setup_axis);
    notes.extend(mach.messages.iter().cloned());
    if matches!(mach.verdict, StrategyVerdict::Unsuitable) || mach.indexed_setup_suggested {
        let tilt = mach.tilt_to_axis_deg.unwrap_or(0.0);
        return base_cand(
            comp,
            approach,
            origin,
            RestMachiningStatus::MachineCapabilityLimited,
            Some(RestCandidateReject::MachineCapabilityLimited { tilt_deg: tilt }),
            Some(kind),
            Some(tool),
            boundary,
            inners,
            erode,
            region,
            notes,
        );
    }
    let status = if matches!(geo.verdict, StrategyVerdict::Limited)
        || matches!(mach.verdict, StrategyVerdict::Limited)
    {
        RestMachiningStatus::Limited
    } else {
        RestMachiningStatus::Feasible
    };
    RestMachiningCandidate {
        component_id: comp.id,
        status,
        reject: None,
        operation_kind: Some(kind),
        tool_id: Some(tool.id),
        tool_name: Some(tool.name.clone()),
        tool_diameter_mm: Some(tool.diameter),
        approach,
        cut_frame_origin: origin,
        feature: Some(feature),
        boundary_polyline: boundary,
        inner_boundary_polylines: inners,
        source_fingerprint: comp.source_fingerprint.clone(),
        notes,
        erode_mm: erode,
        pocket_contour_status: Some(region.status),
        surface_class: None,
        features: None,
        reachability: RestReachability::PresentUnreachable,
        accessibility: None,
        collision_status: None,
        accessibility_note: None,
        z_band_id: None,
        z_band_z_min_mm: None,
        z_band_z_max_mm: None,
        adaptive_engage_mm: None,
    }
}

fn base_cand(
    comp: &RestMaterialComponent,
    approach: DVec3,
    origin: DVec3,
    status: RestMachiningStatus,
    reject: Option<RestCandidateReject>,
    kind: Option<OperationKind>,
    tool: Option<&CuttingToolSpec>,
    boundary: Vec<DVec3>,
    inners: Vec<Vec<DVec3>>,
    erode: Option<f64>,
    region: &RestRegion2D,
    notes: Vec<String>,
) -> RestMachiningCandidate {
    RestMachiningCandidate {
        component_id: comp.id,
        status,
        reject,
        operation_kind: kind,
        tool_id: tool.map(|t| t.id),
        tool_name: tool.map(|t| t.name.clone()),
        tool_diameter_mm: tool.map(|t| t.diameter),
        approach,
        cut_frame_origin: origin,
        feature: None,
        boundary_polyline: boundary,
        inner_boundary_polylines: inners,
        source_fingerprint: comp.source_fingerprint.clone(),
        notes,
        erode_mm: erode,
        pocket_contour_status: Some(region.status),
        surface_class: None,
        features: None,
        reachability: RestReachability::PresentUnreachable,
        accessibility: None,
        collision_status: None,
        accessibility_note: None,
        z_band_id: None,
        z_band_z_min_mm: None,
        z_band_z_max_mm: None,
        adaptive_engage_mm: None,
    }
}

fn make_pocket_feature(
    comp: &RestMaterialComponent,
    body_id: BodyId,
    origin: DVec3,
    approach: DVec3,
    primary: f64,
    secondary: f64,
    depth: f64,
    outer: Vec<DVec3>,
    inners: Vec<Vec<DVec3>>,
) -> CamFeature {
    CamFeature {
        inner_contour: false,
        picked: false,
        drawn: None,
        step_thread: None,
        round_bottom_radius: None,
        flat_floor: false,
        wrap: None,
        id: FeatureId(comp.id.0.saturating_mul(1000).max(1)),
        kind: FeatureKind::Pocket,
        name: t!("rest.candidate.feat_pocket", id = comp.id.0),
        body_id,
        face_ids: Vec::new(),
        edge_ids: Vec::new(),
        bounds: None,
        position: origin,
        orientation: approach,
        dimensions: FeatureDimensions {
            primary,
            secondary,
            depth,
        },
        confidence: 1.0,
        recognition: RecognitionStatus::Manual,
        machining: crate::cam::feature::MachiningStatus::Pending,
        enabled: true,
        hole_kind: Default::default(),
        stable_key: format!("rest.pocket.{}", comp.id.0),
        hole_steps: Vec::new(),
        island_face_ids: Vec::new(),
        boundary_polyline: outer,
        inner_boundary_polylines: inners,
        tilt_to_axis_deg: Some(0.0),
        has_draft_walls: false,
        taper_angle_deg: None,
        counterbore_step: None,
        geometry_uncertain: false,
        covered_above: false,
        follow_lines: false,
        dimension_origin: DimensionOrigin::ExplicitUser,
        imported_dimension_origin: DimensionOrigin::Unknown,
        imported_dimensions: None,
        chamfer: None,
    }
}

fn make_face_feature(
    comp: &RestMaterialComponent,
    body_id: BodyId,
    origin: DVec3,
    approach: DVec3,
    primary: f64,
    secondary: f64,
    depth: f64,
    boundary: Vec<DVec3>,
) -> CamFeature {
    CamFeature {
        inner_contour: false,
        picked: false,
        drawn: None,
        step_thread: None,
        round_bottom_radius: None,
        flat_floor: false,
        wrap: None,
        id: FeatureId(comp.id.0.saturating_mul(1000).max(1)),
        kind: FeatureKind::PlanarFace,
        name: t!("rest.candidate.feat_component", id = comp.id.0),
        body_id,
        face_ids: Vec::new(),
        edge_ids: Vec::new(),
        bounds: None,
        position: origin,
        orientation: approach,
        dimensions: FeatureDimensions {
            primary,
            secondary,
            depth,
        },
        confidence: 1.0,
        recognition: RecognitionStatus::Manual,
        machining: crate::cam::feature::MachiningStatus::Pending,
        enabled: true,
        hole_kind: Default::default(),
        stable_key: format!("rest.{}", comp.id.0),
        hole_steps: Vec::new(),
        island_face_ids: Vec::new(),
        boundary_polyline: boundary,
        inner_boundary_polylines: Vec::new(),
        tilt_to_axis_deg: Some(0.0),
        has_draft_walls: false,
        taper_angle_deg: None,
        counterbore_step: None,
        geometry_uncertain: false,
        covered_above: false,
        follow_lines: false,
        dimension_origin: DimensionOrigin::ExplicitUser,
        imported_dimension_origin: DimensionOrigin::Unknown,
        imported_dimensions: None,
        chamfer: None,
    }
}

/// Adaptive rest clearing uses PlanarFace + wire (required by adaptive_clear_trochoid).
fn make_adaptive_feature(
    comp: &RestMaterialComponent,
    body_id: BodyId,
    origin: DVec3,
    approach: DVec3,
    primary: f64,
    secondary: f64,
    depth: f64,
    outer: Vec<DVec3>,
    inners: Vec<Vec<DVec3>>,
    band_id: u32,
) -> CamFeature {
    CamFeature {
        inner_contour: false,
        picked: false,
        drawn: None,
        step_thread: None,
        round_bottom_radius: None,
        flat_floor: false,
        wrap: None,
        id: FeatureId(
            comp.id
                .0
                .saturating_mul(1000)
                .saturating_add(500 + band_id as u64)
                .max(1),
        ),
        kind: FeatureKind::PlanarFace,
        name: t!("rest.candidate.feat_adaptive", id = comp.id.0, band = band_id),
        body_id,
        face_ids: Vec::new(),
        edge_ids: Vec::new(),
        bounds: None,
        position: origin,
        orientation: approach,
        dimensions: FeatureDimensions {
            primary,
            secondary,
            depth,
        },
        confidence: 1.0,
        recognition: RecognitionStatus::Manual,
        machining: crate::cam::feature::MachiningStatus::Pending,
        enabled: true,
        hole_kind: Default::default(),
        stable_key: format!("rest.adaptive.{}.band{}", comp.id.0, band_id),
        hole_steps: Vec::new(),
        island_face_ids: Vec::new(),
        boundary_polyline: outer,
        inner_boundary_polylines: inners,
        tilt_to_axis_deg: Some(0.0),
        has_draft_walls: false,
        taper_angle_deg: None,
        counterbore_step: None,
        geometry_uncertain: false,
        covered_above: false,
        follow_lines: false,
        dimension_origin: DimensionOrigin::Wire,
        imported_dimension_origin: DimensionOrigin::Unknown,
        imported_dimensions: None,
        chamfer: None,
    }
}

fn make_contour_feature(
    comp: &RestMaterialComponent,
    body_id: BodyId,
    origin: DVec3,
    approach: DVec3,
    primary: f64,
    secondary: f64,
    depth: f64,
    outer: Vec<DVec3>,
    inners: Vec<Vec<DVec3>>,
    band_id: u32,
) -> CamFeature {
    CamFeature {
        inner_contour: false,
        picked: false,
        drawn: None,
        step_thread: None,
        round_bottom_radius: None,
        flat_floor: false,
        wrap: None,
        id: FeatureId(
            comp.id
                .0
                .saturating_mul(1000)
                .saturating_add(band_id as u64)
                .max(1),
        ),
        kind: FeatureKind::Contour,
        name: t!("rest.candidate.feat_contour", id = comp.id.0, band = band_id),
        body_id,
        face_ids: Vec::new(),
        edge_ids: Vec::new(),
        bounds: None,
        position: origin,
        orientation: approach,
        dimensions: FeatureDimensions {
            primary,
            secondary,
            depth,
        },
        confidence: 1.0,
        recognition: RecognitionStatus::Manual,
        machining: crate::cam::feature::MachiningStatus::Pending,
        enabled: true,
        hole_kind: Default::default(),
        stable_key: format!("rest.contour.{}.band{}", comp.id.0, band_id),
        hole_steps: Vec::new(),
        island_face_ids: Vec::new(),
        boundary_polyline: outer,
        inner_boundary_polylines: inners,
        tilt_to_axis_deg: Some(0.0),
        has_draft_walls: false,
        taper_angle_deg: None,
        counterbore_step: None,
        geometry_uncertain: false,
        covered_above: false,
        follow_lines: false,
        dimension_origin: DimensionOrigin::Wire,
        imported_dimension_origin: DimensionOrigin::Unknown,
        imported_dimensions: None,
        chamfer: None,
    }
}

pub fn erode_boundary_toward_centroid(
    boundary: &[DVec3],
    centroid: DVec3,
    erode_mm: f64,
) -> Vec<DVec3> {
    if erode_mm <= 1e-9 || boundary.len() < 3 {
        return boundary.to_vec();
    }
    let mut out = Vec::with_capacity(boundary.len());
    for p in boundary {
        let d = *p - centroid;
        let len = d.length();
        if len <= erode_mm + 1e-9 {
            continue;
        }
        out.push(centroid + d * ((len - erode_mm) / len));
    }
    if out.len() >= 3 {
        if let (Some(f), Some(l)) = (out.first().copied(), out.last().copied()) {
            if (f - l).length() > 1e-6 {
                out.push(f);
            }
        }
        out
    } else {
        Vec::new()
    }
}

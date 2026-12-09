//! Tool clearance / machining permission (Phase 14.26 Level C).
//!
//! Strictly separate from [`super::kinds::MaterialSideKind`]: a ThroughHole stays
//! ThroughHole whether the tool fits or not.
//!
//! Phase 14.33: [`ClearancePolicy::Facing`] uses height vs. `target_z` (CutFrame
//! approach) for MaterialIsland / Uncertain / Unknown — feature type alone is
//! not a keep-out.

use super::entry::MaterialSideEntry;
use super::kinds::MaterialSideKind;
use crate::cam::feature::CamFeature;
use crate::cam::operations::OperationKind;
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Single radial safety margin shared with keep-out build (`KEEP_MARGIN_MM`).
/// Contour void release and keep-out growth must use **this** value — never invent
/// a second margin, never add it twice on the same decision axis.
pub const VOID_RADIAL_MARGIN_MM: f64 = 0.75;

/// Alias retained for Phase 14.25 call sites.
#[cfg(test)]
pub const CONTOUR_VOID_RADIAL_MARGIN_MM: f64 = VOID_RADIAL_MARGIN_MM;

/// Strategy-specific clearance policy — does **not** mutate geometry class.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ClearancePolicy {
    /// Face milling: skip keep-out for void openings and boss footprints
    /// (boss body remains an island obstacle). No tool-radius gate.
    Facing,
    /// Contour: void openings only when free_r ≥ tool_r + [`VOID_RADIAL_MARGIN_MM`]
    /// and blind/unknown depth is proven for the engagement depth.
    Contour {
        tool_diameter_mm: f64,
        engagement_depth_mm: f64,
    },
    /// Pocket (Phase 14.27): skip keep-out only for proven void openings that
    /// pass radial (+ blind depth) gates. `HoleUnknown` / Uncertain / Unknown
    /// stay denied. Boss footprint skip only (raised body via islands).
    Pocket {
        tool_diameter_mm: f64,
        engagement_depth_mm: f64,
    },
    /// Explicit deny (all strategies not migrated to a height/radial policy).
    DenyAll,
}

impl ClearancePolicy {
    pub fn for_operation(kind: OperationKind, tool_diameter_mm: f64, depth_mm: f64) -> Self {
        match kind {
            // M34: stock clearing of a planar face removes material above the same
            // target plane as Face Milling — same height authority (void openings
            // below target_z are air at that plane; raised/unproven inners stay).
            // M78: adaptive clearing of a planar face removes the same material
            // above the target plane as stock clearing — same authority (open
            // holes below the plane are air there; unproven inners stay).
            OperationKind::FaceMilling
            | OperationKind::StockClearing
            | OperationKind::AdaptiveClearing => Self::Facing,
            OperationKind::ContourMilling => Self::Contour {
                tool_diameter_mm,
                engagement_depth_mm: depth_mm,
            },
            OperationKind::PocketMilling => Self::Pocket {
                tool_diameter_mm,
                engagement_depth_mm: depth_mm,
            },
            _ => Self::DenyAll,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum ClearanceVerdict {
    Allowed,
    Denied,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolClearanceDecision {
    pub verdict: ClearanceVerdict,
    /// Geometric kind — **unchanged** by this decision.
    pub geometry_kind: MaterialSideKind,
    pub reason: String,
    pub tool_radius_mm: Option<f64>,
    pub radial_margin_mm: f64,
    pub required_free_radius_mm: Option<f64>,
    pub available_free_radius_mm: Option<f64>,
}

impl ToolClearanceDecision {
    pub fn allowed(kind: MaterialSideKind, reason: impl Into<String>) -> Self {
        Self {
            verdict: ClearanceVerdict::Allowed,
            geometry_kind: kind,
            reason: reason.into(),
            tool_radius_mm: None,
            radial_margin_mm: VOID_RADIAL_MARGIN_MM,
            required_free_radius_mm: None,
            available_free_radius_mm: None,
        }
    }

    pub fn denied(kind: MaterialSideKind, reason: impl Into<String>) -> Self {
        Self {
            verdict: ClearanceVerdict::Denied,
            geometry_kind: kind,
            reason: reason.into(),
            tool_radius_mm: None,
            radial_margin_mm: VOID_RADIAL_MARGIN_MM,
            required_free_radius_mm: None,
            available_free_radius_mm: None,
        }
    }

    pub fn is_allowed(&self) -> bool {
        matches!(self.verdict, ClearanceVerdict::Allowed)
    }
}

#[cfg(test)]
/// Evaluate whether a tool may treat this classified region as a keep-out skip.
///
/// Never changes `entry.kind`. Without parent face / approach, Facing cannot
/// prove height release and stays fail-closed for raised/uncertain classes.
pub fn evaluate_tool_clearance(
    entry: &MaterialSideEntry,
    policy: ClearancePolicy,
    matched_hole: Option<&CamFeature>,
) -> ToolClearanceDecision {
    evaluate_tool_clearance_with_face(entry, policy, matched_hole, None, DVec3::ZERO, &[])
}

/// Facing-aware clearance: `approach` + `parent_face` enable height vs. `target_z`.
pub fn evaluate_tool_clearance_with_face(
    entry: &MaterialSideEntry,
    policy: ClearancePolicy,
    matched: Option<&CamFeature>,
    parent_face: Option<&CamFeature>,
    approach: DVec3,
    all_features: &[CamFeature],
) -> ToolClearanceDecision {
    let kind = entry.kind;
    match policy {
        ClearancePolicy::DenyAll => {
            ToolClearanceDecision::denied(kind, "policy fail-closed (no void skip)")
        }
        ClearancePolicy::Facing => {
            let inner_poly = parent_face.and_then(|f| find_inner_poly_for_entry(f, entry));
            evaluate_facing_clearance(
                entry,
                kind,
                matched,
                parent_face,
                approach,
                all_features,
                inner_poly,
                0.0,
            )
        }
        ClearancePolicy::Contour {
            tool_diameter_mm,
            engagement_depth_mm,
        } => {
            evaluate_contour_clearance(entry, kind, tool_diameter_mm, engagement_depth_mm, matched)
        }
        ClearancePolicy::Pocket {
            tool_diameter_mm,
            engagement_depth_mm,
        } => evaluate_pocket_clearance(entry, kind, tool_diameter_mm, engagement_depth_mm, matched),
    }
}

fn find_inner_poly_for_entry<'a>(
    face: &'a CamFeature,
    entry: &MaterialSideEntry,
) -> Option<&'a [DVec3]> {
    // Prefer exact index encoded in MaterialSideId when present; else nearest center.
    let mut best: Option<(usize, f64)> = None;
    for (i, inner) in face.inner_boundary_polylines.iter().enumerate() {
        if inner.len() < 3 {
            continue;
        }
        let n = inner.len().saturating_sub(1).max(1);
        let cen = inner.iter().take(n).fold(DVec3::ZERO, |a, p| a + *p) / n as f64;
        let d = (cen - entry.position).length();
        if best.map(|(_, bd)| d < bd).unwrap_or(true) {
            best = Some((i, d));
        }
    }
    best.and_then(|(i, d)| {
        if d < 5.0 {
            Some(face.inner_boundary_polylines[i].as_slice())
        } else {
            face.inner_boundary_polylines.get(i).map(|v| v.as_slice())
        }
    })
}

fn evaluate_facing_clearance(
    entry: &MaterialSideEntry,
    kind: MaterialSideKind,
    _matched: Option<&CamFeature>,
    parent_face: Option<&CamFeature>,
    approach: DVec3,
    all_features: &[CamFeature],
    inner_poly: Option<&[DVec3]>,
    tool_diameter_mm: f64,
) -> ToolClearanceDecision {
    // Phase 14.33.1: authoritative local geometry vs target_z — not kind names.
    let Some(face) = parent_face else {
        return ToolClearanceDecision::denied(
            kind,
            "facing: keep-out (no parent face for geometry)",
        );
    };
    // Keepout growth still applies tool_r once in keepouts_xy_frame; pass diameter
    // for local sample pitch / contact footprint checks only.
    let d = super::facing_geometry::classify_facing_inner_region(
        entry,
        face,
        approach,
        all_features,
        tool_diameter_mm.max(0.0),
        inner_poly,
        None,
    );
    if d.void_skip {
        ToolClearanceDecision::allowed(kind, d.reason)
    } else {
        ToolClearanceDecision::denied(kind, d.reason)
    }
}

fn evaluate_contour_clearance(
    entry: &MaterialSideEntry,
    kind: MaterialSideKind,
    tool_diameter_mm: f64,
    engagement_depth_mm: f64,
    matched_hole: Option<&CamFeature>,
) -> ToolClearanceDecision {
    match kind {
        MaterialSideKind::MaterialIsland
        | MaterialSideKind::Uncertain
        | MaterialSideKind::Unknown => {
            return ToolClearanceDecision::denied(kind, "contour: fail-closed class");
        }
        MaterialSideKind::Boss => {
            return ToolClearanceDecision::allowed(
                kind,
                "contour: boss footprint skip (island covers raised body)",
            );
        }
        MaterialSideKind::ThroughHole
        | MaterialSideKind::BlindHole
        | MaterialSideKind::HoleUnknown
        | MaterialSideKind::PocketVoid => {}
    }

    let tool_r = (tool_diameter_mm * 0.5).max(0.0);
    let need_r = tool_r + VOID_RADIAL_MARGIN_MM;
    let depth = engagement_depth_mm.max(0.0);

    // Depth gate for blind / unknown holes.
    if matches!(
        kind,
        MaterialSideKind::BlindHole | MaterialSideKind::HoleUnknown
    ) {
        let free_depth = matched_hole
            .map(|h| h.dimensions.depth)
            .or(entry.proven_depth_mm)
            .unwrap_or(0.0);
        if !(free_depth.is_finite() && free_depth > 1e-6) {
            return ToolClearanceDecision::denied(kind, "contour: no proven blind depth");
        }
        if free_depth + 1e-6 < depth {
            let mut d = ToolClearanceDecision::denied(
                kind,
                format!("contour: blind depth {free_depth:.3} < engagement {depth:.3}"),
            );
            d.tool_radius_mm = Some(tool_r);
            return d;
        }
    }

    let mouth_r = entry.radius_mm.unwrap_or(0.0);
    let free_r = if let Some(hole) = matched_hole {
        hole_free_radius_to_depth(hole, mouth_r, depth).unwrap_or(0.0)
    } else if kind == MaterialSideKind::PocketVoid {
        mouth_r
    } else if let Some(r) = entry.free_radii_mm.iter().copied().reduce(f64::min) {
        r
    } else {
        mouth_r
    };

    let mut decision = if free_r + 1e-9 >= need_r {
        ToolClearanceDecision::allowed(
            kind,
            format!("contour: free_r {free_r:.3} ≥ need_r {need_r:.3}"),
        )
    } else {
        ToolClearanceDecision::denied(
            kind,
            format!("contour: free_r {free_r:.3} < need_r {need_r:.3}"),
        )
    };
    decision.tool_radius_mm = Some(tool_r);
    decision.radial_margin_mm = VOID_RADIAL_MARGIN_MM;
    decision.required_free_radius_mm = Some(need_r);
    decision.available_free_radius_mm = Some(free_r);
    // Invariant: geometry kind unchanged.
    debug_assert_eq!(decision.geometry_kind, kind);
    decision
}

/// Pocket clearance (Phase 14.27) — same radial margin as Contour/Keepout.
///
/// Stricter than Contour on `HoleUnknown` (always denied). Never mutates `kind`.
fn evaluate_pocket_clearance(
    entry: &MaterialSideEntry,
    kind: MaterialSideKind,
    tool_diameter_mm: f64,
    engagement_depth_mm: f64,
    matched_hole: Option<&CamFeature>,
) -> ToolClearanceDecision {
    match kind {
        MaterialSideKind::MaterialIsland
        | MaterialSideKind::Uncertain
        | MaterialSideKind::Unknown
        | MaterialSideKind::HoleUnknown => {
            return ToolClearanceDecision::denied(kind, "pocket: fail-closed class");
        }
        MaterialSideKind::Boss => {
            return ToolClearanceDecision::allowed(
                kind,
                "pocket: boss footprint skip (island covers raised body)",
            );
        }
        MaterialSideKind::ThroughHole
        | MaterialSideKind::BlindHole
        | MaterialSideKind::PocketVoid => {}
    }

    let tool_r = (tool_diameter_mm * 0.5).max(0.0);
    let need_r = tool_r + VOID_RADIAL_MARGIN_MM;
    let depth = engagement_depth_mm.max(0.0);

    if matches!(kind, MaterialSideKind::BlindHole) {
        let free_depth = matched_hole
            .map(|h| h.dimensions.depth)
            .or(entry.proven_depth_mm)
            .unwrap_or(0.0);
        if !(free_depth.is_finite() && free_depth > 1e-6) {
            return ToolClearanceDecision::denied(kind, "pocket: no proven blind depth");
        }
        if free_depth + 1e-6 < depth {
            let mut d = ToolClearanceDecision::denied(
                kind,
                format!("pocket: blind depth {free_depth:.3} < engagement {depth:.3}"),
            );
            d.tool_radius_mm = Some(tool_r);
            return d;
        }
    }

    let mouth_r = entry.radius_mm.unwrap_or(0.0);
    let free_r = if let Some(hole) = matched_hole {
        hole_free_radius_to_depth(hole, mouth_r, depth).unwrap_or(0.0)
    } else if kind == MaterialSideKind::PocketVoid {
        mouth_r
    } else if let Some(r) = entry.free_radii_mm.iter().copied().reduce(f64::min) {
        r
    } else {
        mouth_r
    };

    let mut decision = if free_r + 1e-9 >= need_r {
        ToolClearanceDecision::allowed(
            kind,
            format!("pocket: free_r {free_r:.3} ≥ need_r {need_r:.3}"),
        )
    } else {
        ToolClearanceDecision::denied(
            kind,
            format!("pocket: free_r {free_r:.3} < need_r {need_r:.3}"),
        )
    };
    decision.tool_radius_mm = Some(tool_r);
    decision.radial_margin_mm = VOID_RADIAL_MARGIN_MM;
    decision.required_free_radius_mm = Some(need_r);
    decision.available_free_radius_mm = Some(free_r);
    debug_assert_eq!(decision.geometry_kind, kind);
    decision
}

/// Free cylindrical radius from the face mouth down to `depth_mm` (steps).
///
/// Uses authoritative `hole_steps` when present; otherwise primary diameter ∩ mouth.
/// Does **not** invent missing step data.
pub fn hole_free_radius_to_depth(hole: &CamFeature, mouth_r: f64, depth_mm: f64) -> Option<f64> {
    let depth_mm = depth_mm.max(0.0);
    let primary_r = (hole.dimensions.primary * 0.5).max(1e-6);
    if hole.hole_steps.is_empty() {
        return Some(mouth_r.min(primary_r));
    }
    let mut z = 0.0;
    let mut free_r = mouth_r;
    let mut covered = false;
    for step in &hole.hole_steps {
        let r = (step.diameter * 0.5).max(1e-6);
        let z1 = z + step.depth.max(0.0);
        if depth_mm > z + 1e-12 || (z < 1e-12 && depth_mm < 1e-12) {
            free_r = free_r.min(r);
            covered = true;
        }
        z = z1;
        if z >= depth_mm - 1e-9 {
            covered = true;
            break;
        }
    }
    if depth_mm > z + 1e-6 {
        free_r = free_r.min(primary_r);
        covered = true;
    }
    if !covered {
        free_r = free_r.min(primary_r);
    }
    Some(free_r)
}

/// Build keep-out skip mask from central entries + policy (Level D helper).
///
/// `approach` is the CutFrame / operation approach (facing plane normal basis).
/// `parent_face` is the face/contour/pocket owning the inners (authoritative for `target_z`).
pub fn void_skip_mask(
    entries: &[MaterialSideEntry],
    policy: ClearancePolicy,
    all_features: &[CamFeature],
    approach: DVec3,
    parent_face: &CamFeature,
) -> Vec<bool> {
    entries
        .iter()
        .map(|e| {
            let matched = e
                .matched_feature_id
                .and_then(|id| all_features.iter().find(|f| f.id == id));
            evaluate_tool_clearance_with_face(
                e,
                policy,
                matched,
                Some(parent_face),
                approach,
                all_features,
            )
            .is_allowed()
        })
        .collect()
}

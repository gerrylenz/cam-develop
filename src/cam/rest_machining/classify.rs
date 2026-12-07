//! Phase 13.6 — 3D rest-surface features, adaptive classification, reachability.
//!
//! Classification recommends strategies for candidate generation. It never replaces
//! Preflight or Occupancy authority.

use crate::cam::operations::OperationKind;
use crate::cam::rest_machining::candidate::{RestCandidateReject, RestMachiningStatus};
use crate::cam::rest_machining::components::{RestComponentId, RestMaterialComponent};
use crate::cam::rest_machining::silhouette::RestRegion2D;
use crate::cam::rest_volume3d::RestVolume3D;
#[cfg(test)]
use crate::cam::tool::CuttingToolSpec;
use glam::DVec3;
use std::time::Instant;

/// Adaptive rest-surface class (recommendation only).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RestSurfaceClass {
    Compact,
    Concave,
    Elongated,
    SmallIsland,
    Deep,
    NarrowStrip,
    Mixed,
    Unclassified,
}

impl RestSurfaceClass {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Compact => t!("rest.classify.compact"),
            Self::Concave => t!("rest.classify.concave"),
            Self::Elongated => t!("rest.classify.elongated"),
            Self::SmallIsland => t!("rest.classify.small_island"),
            Self::Deep => t!("rest.classify.deep"),
            Self::NarrowStrip => t!("rest.classify.narrow_strip"),
            Self::Mixed => t!("rest.classify.mixed"),
            Self::Unclassified => t!("rest.classify.unclassified"),
        }
    }

    /// Preferred strategies for candidate generation (existing engines only).
    pub fn preferred_strategies(self) -> &'static [OperationKind] {
        match self {
            Self::Compact => &[
                OperationKind::AdaptiveClearing,
                OperationKind::StockClearing,
                OperationKind::PocketMilling,
            ],
            Self::Concave => &[
                OperationKind::AdaptiveClearing,
                OperationKind::PocketMilling,
                OperationKind::ContourMilling,
            ],
            Self::Elongated | Self::NarrowStrip => &[
                OperationKind::ContourMilling,
                OperationKind::AdaptiveClearing,
            ],
            Self::SmallIsland => &[
                OperationKind::PocketMilling,
                OperationKind::AdaptiveClearing,
                OperationKind::ContourMilling,
            ],
            Self::Deep => &[
                OperationKind::AdaptiveClearing,
                OperationKind::PocketMilling,
                OperationKind::StockClearing,
            ],
            Self::Mixed | Self::Unclassified => &[
                OperationKind::AdaptiveClearing,
                OperationKind::StockClearing,
                OperationKind::PocketMilling,
                OperationKind::ContourMilling,
            ],
        }
    }
}

/// Reachability of remaining material relative to available tooling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RestReachability {
    /// Present in Occupancy and at least one planable candidate exists.
    Reachable,
    /// Present but no geometrically admissible tool/strategy.
    PresentUnreachable,
    /// Present; tool diameter too large for local width.
    ToolTooLarge,
    /// Present; flute / depth access insufficient.
    DepthInaccessible,
    /// Present; profile / orientation / contour unsupported.
    GeometryBlocked,
    /// Phase 13.7 — workpiece solid blocks approach.
    BlockedByWorkpiece,
    /// Phase 13.7 — remaining material blocks non-cutting assembly.
    BlockedByRestMaterial,
    /// Phase 13.7 — shaft collision.
    ShaftCollision,
    /// Phase 13.7 — holder collision.
    HolderCollision,
    /// Phase 13.7 — incomplete assembly data; not Clear.
    Unknown,
    /// No remaining material in authoritative model.
    None,
}

impl RestReachability {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Reachable => t!("rest.classify.reachable"),
            Self::PresentUnreachable => t!("rest.classify.present_unreachable"),
            Self::ToolTooLarge => t!("rest.classify.tool_too_large"),
            Self::DepthInaccessible => t!("rest.classify.depth_inaccessible"),
            Self::GeometryBlocked => t!("rest.classify.geometry_blocked"),
            Self::BlockedByWorkpiece => t!("rest.classify.blocked_workpiece"),
            Self::BlockedByRestMaterial => t!("rest.classify.blocked_rest"),
            Self::ShaftCollision => t!("rest.classify.shaft_collision"),
            Self::HolderCollision => t!("rest.classify.holder_collision"),
            Self::Unknown => t!("rest.classify.access_unknown"),
            Self::None => t!("rest.classify.no_rest"),
        }
    }

    pub fn is_unsafe_or_blocked(self) -> bool {
        !matches!(self, Self::Reachable | Self::None)
    }
}

/// Measured 3D / silhouette features for one rest component.
///
/// All values are derived from Occupancy cells and/or extracted silhouettes.
/// Optional fields stay `None` when not measured — never invented.
#[derive(Debug, Clone)]
pub struct RestComponentFeatures3D {
    pub component_id: RestComponentId,
    pub volume_mm3: f64,
    pub cell_count: usize,
    pub extent_xyz_mm: DVec3,
    pub projected_area_mm2: f64,
    pub contour_length_mm: Option<f64>,
    pub compactness: f64,
    pub aspect_ratio: f64,
    pub concave: bool,
    pub concavity_hint: f64,
    pub inner_contour_count: usize,
    pub island_count: usize,
    pub min_width_mm: f64,
    pub max_width_mm: f64,
    pub min_depth_mm: f64,
    pub max_depth_mm: f64,
    /// Fraction of Z-columns that contain at least one occupied cell in the component.
    pub height_fill_factor: f64,
    /// Mean occupied fraction along Z for columns that have any rest.
    pub local_density: f64,
    pub centroid: DVec3,
    pub fill_factor_2d: f64,
    pub class: RestSurfaceClass,
    pub classify_ms: f64,
}

/// Polyline length in XY (world); `None` if fewer than 2 points.
pub fn polyline_length_mm(poly: &[DVec3]) -> Option<f64> {
    if poly.len() < 2 {
        return None;
    }
    let mut len = 0.0;
    for w in poly.windows(2) {
        let d = w[1] - w[0];
        len += (d.x * d.x + d.y * d.y).sqrt();
    }
    // Close if nearly closed.
    if let (Some(a), Some(b)) = (poly.first(), poly.last()) {
        let d = *a - *b;
        let gap = (d.x * d.x + d.y * d.y).sqrt();
        if gap > 1e-6 && gap < 0.5 {
            len += gap;
        }
    }
    Some(len)
}

/// Extract features from authoritative component cells + optional silhouette.
pub fn extract_component_features(
    comp: &RestMaterialComponent,
    rest: &RestVolume3D,
    region: Option<&RestRegion2D>,
) -> RestComponentFeatures3D {
    let t0 = Instant::now();
    let ext = comp.principal_extent;
    let ex = ext.x.max(1e-9);
    let ey = ext.y.max(1e-9);
    let ez = ext.z.max(1e-9);
    let min_w = ex.min(ey);
    let max_w = ex.max(ey);
    let aspect = max_w / min_w;
    let projected = ex * ey;
    let cell = rest.cell_size();

    // Height distribution from actual cell indices.
    let mut z_cols: std::collections::HashMap<(usize, usize), (usize, usize)> =
        std::collections::HashMap::new();
    let mut z_min_i = usize::MAX;
    let mut z_max_i = 0usize;
    for &lin in &comp.cell_indices {
        let plane = rest.nx * rest.ny;
        let iz = lin / plane;
        let rem = lin % plane;
        let iy = rem / rest.nx;
        let ix = rem % rest.nx;
        z_min_i = z_min_i.min(iz);
        z_max_i = z_max_i.max(iz);
        let e = z_cols.entry((ix, iy)).or_insert((usize::MAX, 0usize));
        e.0 = e.0.min(iz);
        e.1 = e.1.max(iz);
    }
    let n_cols = z_cols.len().max(1) as f64;
    let mut dens_sum = 0.0;
    for (_xy, (z0, z1)) in &z_cols {
        let span = (z1 - z0 + 1) as f64;
        dens_sum += span / (ez / cell.z).max(1.0);
    }
    let local_density = (dens_sum / n_cols).clamp(0.0, 1.0);
    let footprint_cols = ((ex / cell.x).ceil() * (ey / cell.y).ceil()).max(1.0);
    let height_fill = (n_cols / footprint_cols).clamp(0.0, 1.0);

    let (concave, fill_2d, inners, contour_len, area) = if let Some(r) = region {
        (
            r.concave,
            r.fill_factor,
            r.inners.len(),
            polyline_length_mm(&r.outer),
            r.outer_area_mm2.abs().max(projected * 0.01),
        )
    } else {
        let fill = (comp.cell_count as f64 * cell.x * cell.y) / projected;
        (false, fill.clamp(0.0, 1.5), 0, None, projected)
    };

    // Compactness: 4πA / P² when contour known; else fill_factor proxy.
    let compactness = if let Some(p) = contour_len {
        if p > 1e-6 {
            (std::f64::consts::TAU * 2.0 * area / (p * p)).clamp(0.0, 1.5)
        } else {
            fill_2d.clamp(0.0, 1.5)
        }
    } else {
        fill_2d.clamp(0.0, 1.5)
    };

    let concavity_hint = if concave {
        1.0
    } else if fill_2d < 0.45 {
        0.5
    } else {
        0.0
    };

    let min_depth = ez; // single solid depth from extent of occupied cells
    let max_depth = if z_max_i >= z_min_i {
        ((z_max_i - z_min_i + 1) as f64) * cell.z
    } else {
        ez
    };

    let mut feat = RestComponentFeatures3D {
        component_id: comp.id,
        volume_mm3: comp.volume_mm3,
        cell_count: comp.cell_count,
        extent_xyz_mm: ext,
        projected_area_mm2: projected,
        contour_length_mm: contour_len,
        compactness,
        aspect_ratio: aspect,
        concave,
        concavity_hint,
        inner_contour_count: inners,
        island_count: inners,
        min_width_mm: min_w,
        max_width_mm: max_w,
        min_depth_mm: min_depth.min(max_depth),
        max_depth_mm: max_depth.max(min_depth),
        height_fill_factor: height_fill,
        local_density,
        centroid: comp.centroid,
        fill_factor_2d: fill_2d,
        class: RestSurfaceClass::Unclassified,
        classify_ms: 0.0,
    };
    feat.class = classify_from_features(&feat);
    feat.classify_ms = t0.elapsed().as_secs_f64() * 1000.0;
    feat
}

/// Classify from measured features only.
pub fn classify_from_features(f: &RestComponentFeatures3D) -> RestSurfaceClass {
    let cell_vol = if f.cell_count > 0 {
        f.volume_mm3 / f.cell_count as f64
    } else {
        1.0
    };
    let fill = f.fill_factor_2d.clamp(0.0, 1.25);
    let small_vol = f.volume_mm3 < 8.0 * cell_vol.max(1e-6) || f.cell_count <= 12;
    let deep = f.max_depth_mm > 2.5 * f.min_width_mm.max(1e-6) && f.max_depth_mm > 6.0;
    let elongated = f.aspect_ratio >= 1.75;
    let narrow = f.min_width_mm < 0.35 * f.max_width_mm
        || (elongated && f.min_width_mm < 12.0)
        || f.min_width_mm < 4.0;
    let has_islands = f.inner_contour_count > 0;
    let concave_like = f.concave || has_islands || (fill < 0.40 && !elongated);

    // Priority: size → shape (elongation/narrow) → islands/concave → depth → compact.
    if small_vol {
        return RestSurfaceClass::SmallIsland;
    }
    if narrow && (elongated || f.min_width_mm < 5.0) {
        return RestSurfaceClass::NarrowStrip;
    }
    if elongated {
        return RestSurfaceClass::Elongated;
    }
    if concave_like {
        return RestSurfaceClass::Concave;
    }
    if deep {
        return RestSurfaceClass::Deep;
    }
    if fill >= 0.40 && !f.concave && !has_islands && f.aspect_ratio < 1.75 {
        return RestSurfaceClass::Compact;
    }
    RestSurfaceClass::Mixed
}

/// Map candidate status / reject to reachability for UI.
pub fn reachability_from_status(
    status: RestMachiningStatus,
    reject: Option<&RestCandidateReject>,
) -> RestReachability {
    match status {
        RestMachiningStatus::Feasible | RestMachiningStatus::Limited => RestReachability::Reachable,
        RestMachiningStatus::ToolTooLarge => RestReachability::ToolTooLarge,
        RestMachiningStatus::ToolReachInsufficient => RestReachability::DepthInaccessible,
        RestMachiningStatus::InsufficientSafeRegion => RestReachability::ToolTooLarge,
        RestMachiningStatus::NoSuitableTool
        | RestMachiningStatus::NoSupportedStrategy
        | RestMachiningStatus::MachineCapabilityLimited
        | RestMachiningStatus::GeometryInsufficient
        | RestMachiningStatus::PocketGeometryOpen
        | RestMachiningStatus::PocketGeometrySelfIntersecting
        | RestMachiningStatus::PocketTopologyInvalid
        | RestMachiningStatus::Rejected => {
            if let Some(r) = reject {
                match r {
                    RestCandidateReject::ToolTooLarge { .. }
                    | RestCandidateReject::InsufficientSafeRegion { .. } => {
                        RestReachability::ToolTooLarge
                    }
                    RestCandidateReject::ToolReachInsufficient { .. } => {
                        RestReachability::DepthInaccessible
                    }
                    _ => RestReachability::GeometryBlocked,
                }
            } else {
                RestReachability::GeometryBlocked
            }
        }
    }
}

/// Aggregate reachability for a component given its candidates.
pub fn component_reachability(
    statuses: &[(RestMachiningStatus, Option<&RestCandidateReject>)],
) -> RestReachability {
    if statuses.is_empty() {
        return RestReachability::PresentUnreachable;
    }
    if statuses.iter().any(|(s, _)| {
        matches!(
            s,
            RestMachiningStatus::Feasible | RestMachiningStatus::Limited
        )
    }) {
        return RestReachability::Reachable;
    }
    // Prefer most specific blocked reason.
    for (s, r) in statuses {
        let rr = reachability_from_status(*s, *r);
        if matches!(
            rr,
            RestReachability::ToolTooLarge | RestReachability::DepthInaccessible
        ) {
            return rr;
        }
    }
    RestReachability::PresentUnreachable
}

/// Soft bonus when candidate strategy matches classification preference order.
pub fn class_strategy_alignment_bonus(class: RestSurfaceClass, kind: Option<OperationKind>) -> f64 {
    let Some(k) = kind else { return 0.0 };
    let prefs = class.preferred_strategies();
    match prefs.iter().position(|p| *p == k) {
        Some(0) => 40.0,
        Some(1) => 20.0,
        Some(_) => 5.0,
        None => 0.0,
    }
}

#[cfg(test)]
/// Depth accessibility vs catalogue flute (geometric gate hint — Preflight still required).
pub fn flute_reaches_depth(tool: &CuttingToolSpec, depth_mm: f64) -> bool {
    // M45: l3 for relieved tools (neck thinner than Ø), else l2.
    tool.usable_depth() + 1e-9 >= depth_mm
}

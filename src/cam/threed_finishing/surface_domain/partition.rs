//! Machining regions from B-Rep faces — not stock AABB (Phase 14.4).

use super::analyze::{FaceDomain, SurfaceDomainAnalysis, TrimLoop, point_in_trimmed_face};
use super::reachability::{ReachabilityAssessment, ReachabilityStatus, assess_face_reachability};
use super::strategy::{RegionStrategy, boundary_finishing_allowed, select_strategy};
use crate::cam::cut_frame::CutFrame;
use crate::cam::heightfield::RemovalProfile;
use crate::cam::threed_finishing::classify::{SlopeClass, classify_alpha, slope_alpha_deg};
use crate::cam::threed_finishing::params::SlopeThresholds;
use crate::cam::tool::CuttingToolSpec;
use glam::DVec3;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct RegionId(pub u64);

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MachiningRegion {
    pub id: RegionId,
    pub face_index: i32,
    pub strategy: RegionStrategy,
    pub reach: ReachabilityAssessment,
    pub dominant_slope: SlopeClass,
    pub sample_points: Vec<DVec3>,
    pub sample_normals: Vec<DVec3>,
    pub outer_loops: Vec<TrimLoop>,
    pub inner_loops: Vec<TrimLoop>,
    pub area_mm2: f64,
    pub curvature_proxy_deg: f64,
    pub alpha_min_deg: f64,
    pub alpha_max_deg: f64,
    pub boundary_finishing: bool,
    pub uncertain: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RegionPartition {
    pub regions: Vec<MachiningRegion>,
    pub n_reachable: usize,
    pub n_unreachable: usize,
    pub n_uncertain: usize,
    pub partition_ms: f64,
    pub messages: Vec<String>,
}

/// Partition faces into machining regions (face-based; split mixed slopes).
pub fn partition_regions(
    analysis: &SurfaceDomainAnalysis,
    frame: &CutFrame,
    tool: &CuttingToolSpec,
    profile: RemovalProfile,
    thresholds: SlopeThresholds,
    keepouts: &[(DVec3, f64)],
) -> RegionPartition {
    let t0 = std::time::Instant::now();
    let mut regions = Vec::new();
    let mut messages = Vec::new();
    let mut next_id = 1u64;
    let spindle = frame.z;

    for face in &analysis.faces {
        let reach = assess_face_reachability(face, frame, tool, profile, keepouts);

        // Classify samples into slope buckets for possible split.
        let mut steep_pts = Vec::new();
        let mut steep_n = Vec::new();
        let mut shallow_pts = Vec::new();
        let mut shallow_n = Vec::new();
        let mut trans_pts = Vec::new();
        let mut trans_n = Vec::new();
        let mut a_min = f64::INFINITY;
        let mut a_max = f64::NEG_INFINITY;

        // Only spindle-facing samples enter machinable slope buckets (3-axis).
        let mut back_pts = Vec::new();
        let mut back_n = Vec::new();
        for (p, n) in face.sample_points.iter().zip(face.sample_normals.iter()) {
            let nn = n.normalize_or_zero();
            if nn.dot(spindle) < 0.05 {
                back_pts.push(*p);
                back_n.push(*n);
                continue;
            }
            let alpha = slope_alpha_deg(*n, spindle).unwrap_or(f64::NAN);
            if alpha.is_finite() {
                a_min = a_min.min(alpha);
                a_max = a_max.max(alpha);
            }
            let class = if alpha.is_finite() {
                classify_alpha(alpha, thresholds)
            } else {
                SlopeClass::Unclassified
            };
            match class {
                SlopeClass::Steep => {
                    steep_pts.push(*p);
                    steep_n.push(*n);
                }
                SlopeClass::Shallow => {
                    shallow_pts.push(*p);
                    shallow_n.push(*n);
                }
                SlopeClass::Transition => {
                    trans_pts.push(*p);
                    trans_n.push(*n);
                }
                SlopeClass::Unclassified => {
                    trans_pts.push(*p);
                    trans_n.push(*n);
                }
            }
        }
        if !a_min.is_finite() {
            a_min = 0.0;
            a_max = 0.0;
        }

        let mixed = (!steep_pts.is_empty() as u8)
            + (!shallow_pts.is_empty() as u8)
            + (!trans_pts.is_empty() as u8)
            > 1;

        let push_region = |regions: &mut Vec<MachiningRegion>,
                           next_id: &mut u64,
                           slope: SlopeClass,
                           pts: Vec<DVec3>,
                           norms: Vec<DVec3>,
                           face: &FaceDomain,
                           reach: &ReachabilityAssessment| {
            if pts.is_empty() && !matches!(slope, SlopeClass::Unclassified) {
                return;
            }
            let pts = if pts.is_empty() {
                face.sample_points.clone()
            } else {
                pts
            };
            let norms = if norms.is_empty() {
                face.sample_normals.clone()
            } else {
                norms
            };
            let strategy = select_strategy(face, reach.status, slope, thresholds, true);
            let boundary = boundary_finishing_allowed(face, reach.status, tool.diameter * 0.5)
                && matches!(
                    strategy,
                    RegionStrategy::Parallel | RegionStrategy::ZLevelAndParallel
                );
            regions.push(MachiningRegion {
                id: RegionId(*next_id),
                face_index: face.face_index,
                strategy,
                reach: reach.clone(),
                dominant_slope: slope,
                sample_points: pts,
                sample_normals: norms,
                outer_loops: face.outer_loops.clone(),
                inner_loops: face.inner_loops.clone(),
                area_mm2: face.area_mm2,
                curvature_proxy_deg: face.curvature_proxy_deg,
                alpha_min_deg: a_min,
                alpha_max_deg: a_max,
                boundary_finishing: boundary,
                uncertain: face.uncertain
                    || matches!(reach.status, ReachabilityStatus::UncertainAccessibility),
            });
            *next_id += 1;
        };

        let facing_pts: Vec<DVec3> = steep_pts
            .iter()
            .chain(shallow_pts.iter())
            .chain(trans_pts.iter())
            .copied()
            .collect();
        let facing_n: Vec<DVec3> = steep_n
            .iter()
            .chain(shallow_n.iter())
            .chain(trans_n.iter())
            .copied()
            .collect();

        if mixed && reach.status.is_machinable() {
            messages.push(format!(
                "Face {} gemischt — Slope-Teilregionen",
                face.face_index
            ));
            if !steep_pts.is_empty() {
                push_region(
                    &mut regions,
                    &mut next_id,
                    SlopeClass::Steep,
                    steep_pts,
                    steep_n,
                    face,
                    &reach,
                );
            }
            if !shallow_pts.is_empty() {
                push_region(
                    &mut regions,
                    &mut next_id,
                    SlopeClass::Shallow,
                    shallow_pts,
                    shallow_n,
                    face,
                    &reach,
                );
            }
            if !trans_pts.is_empty() {
                push_region(
                    &mut regions,
                    &mut next_id,
                    SlopeClass::Transition,
                    trans_pts,
                    trans_n,
                    face,
                    &reach,
                );
            }
        } else if reach.status.is_machinable() && !facing_pts.is_empty() {
            let dominant = if steep_pts.len() >= shallow_pts.len()
                && steep_pts.len() >= trans_pts.len()
                && !steep_pts.is_empty()
            {
                SlopeClass::Steep
            } else if shallow_pts.len() >= trans_pts.len() && !shallow_pts.is_empty() {
                SlopeClass::Shallow
            } else if !trans_pts.is_empty() {
                SlopeClass::Transition
            } else {
                SlopeClass::Unclassified
            };
            push_region(
                &mut regions,
                &mut next_id,
                dominant,
                facing_pts,
                facing_n,
                face,
                &reach,
            );
        } else {
            // Unreachable / uncertain / no facing samples — keep explicit region.
            push_region(
                &mut regions,
                &mut next_id,
                SlopeClass::Unclassified,
                if back_pts.is_empty() {
                    face.sample_points.clone()
                } else {
                    back_pts.clone()
                },
                if back_n.is_empty() {
                    face.sample_normals.clone()
                } else {
                    back_n.clone()
                },
                face,
                &reach,
            );
        }

        // Explicit back-face region when face is only partially spindle-facing.
        if reach.status.is_machinable() && !back_pts.is_empty() {
            let mut back_reach = reach.clone();
            back_reach.status = ReachabilityStatus::UnreachableSetupAxis;
            back_reach
                .notes
                .push("Rückseite / spindelferne Teilregion".into());
            regions.push(MachiningRegion {
                id: RegionId(next_id),
                face_index: face.face_index,
                strategy: RegionStrategy::Unmachinable,
                reach: back_reach,
                dominant_slope: SlopeClass::Unclassified,
                sample_points: back_pts,
                sample_normals: back_n,
                outer_loops: face.outer_loops.clone(),
                inner_loops: face.inner_loops.clone(),
                area_mm2: face.area_mm2 * 0.5,
                curvature_proxy_deg: face.curvature_proxy_deg,
                alpha_min_deg: a_min,
                alpha_max_deg: a_max,
                boundary_finishing: false,
                uncertain: false,
            });
            next_id += 1;
            messages.push(format!(
                "Face {} — spindelferne Teilregion als Unmachinable",
                face.face_index
            ));
        }
    }

    let n_reachable = regions
        .iter()
        .filter(|r| r.reach.status.is_machinable())
        .count();
    let n_unreachable = regions
        .iter()
        .filter(|r| {
            !r.reach.status.is_machinable()
                && !matches!(r.reach.status, ReachabilityStatus::UncertainAccessibility)
        })
        .count();
    let n_uncertain = regions.iter().filter(|r| r.uncertain).count();

    RegionPartition {
        regions,
        n_reachable,
        n_unreachable,
        n_uncertain,
        partition_ms: t0.elapsed().as_secs_f64() * 1000.0,
        messages,
    }
}

/// Tip allowed if inside any reachable region's trimmed face (holes excluded).
pub fn tip_allowed_in_regions(
    tip: DVec3,
    regions: &[MachiningRegion],
    analysis: &SurfaceDomainAnalysis,
    frame: &CutFrame,
) -> bool {
    let x = frame.x;
    let y = frame.y;
    for r in regions {
        if !r.reach.status.is_machinable() {
            continue;
        }
        let Some(face) = analysis.faces.iter().find(|f| f.face_index == r.face_index) else {
            continue;
        };
        if point_in_trimmed_face(face, tip, x, y) {
            return true;
        }
        // Fallback: near region samples.
        let near = r
            .sample_points
            .iter()
            .map(|p| (*p - tip).length_squared())
            .fold(f64::INFINITY, f64::min)
            .sqrt();
        if near < 6.0 {
            // Still reject if clearly inside an inner loop of this face.
            let in_hole = face
                .inner_loops
                .iter()
                .any(|h| super::analyze::point_in_loop_xy(&h.points_world, tip, x, y));
            if !in_hole {
                return true;
            }
        }
    }
    false
}

/// Local XY bounds from reachable region samples (not stock AABB).
pub fn region_xy_bounds(
    regions: &[MachiningRegion],
    frame: &CutFrame,
) -> Option<(f64, f64, f64, f64, f64, f64)> {
    let mut xmin = f64::INFINITY;
    let mut xmax = f64::NEG_INFINITY;
    let mut ymin = f64::INFINITY;
    let mut ymax = f64::NEG_INFINITY;
    let mut zmin = f64::INFINITY;
    let mut zmax = f64::NEG_INFINITY;
    for r in regions.iter().filter(|r| r.reach.status.is_machinable()) {
        for p in &r.sample_points {
            let l = frame.local(*p);
            xmin = xmin.min(l.x);
            xmax = xmax.max(l.x);
            ymin = ymin.min(l.y);
            ymax = ymax.max(l.y);
            zmin = zmin.min(l.z);
            zmax = zmax.max(l.z);
        }
    }
    if xmin.is_finite() {
        Some((xmin, xmax, ymin, ymax, zmin, zmax))
    } else {
        None
    }
}

//! Per-region strategy selection (Phase 14.4).

use super::analyze::FaceDomain;
use super::reachability::ReachabilityStatus;
use crate::cam::threed_finishing::classify::SlopeClass;
use crate::cam::threed_finishing::params::SlopeThresholds;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RegionStrategy {
    ZLevel,
    Parallel,
    ZLevelAndParallel,
    BoundaryFinishing,
    Unmachinable,
    Uncertain,
}

impl RegionStrategy {
    pub fn label(self) -> &'static str {
        match self {
            Self::ZLevel => "ZLevel",
            Self::Parallel => "Parallel",
            Self::ZLevelAndParallel => "ZLevelAndParallel",
            Self::BoundaryFinishing => "BoundaryFinishing",
            Self::Unmachinable => "Unmachinable",
            Self::Uncertain => "Uncertain",
        }
    }
}

pub fn select_strategy(
    face: &FaceDomain,
    reach: ReachabilityStatus,
    dominant_slope: SlopeClass,
    thresholds: SlopeThresholds,
    allow_boundary: bool,
) -> RegionStrategy {
    if matches!(reach, ReachabilityStatus::UncertainAccessibility) || face.uncertain {
        return RegionStrategy::Uncertain;
    }
    if !reach.is_machinable() {
        return RegionStrategy::Unmachinable;
    }
    match dominant_slope {
        SlopeClass::Steep => RegionStrategy::ZLevel,
        SlopeClass::Shallow => {
            if allow_boundary && !face.outer_loops.is_empty() && face.curvature_proxy_deg < 12.0 {
                // Boundary only as additive hint — primary still Parallel.
                RegionStrategy::Parallel
            } else {
                RegionStrategy::Parallel
            }
        }
        SlopeClass::Transition => RegionStrategy::ZLevelAndParallel,
        SlopeClass::Unclassified => {
            // Fallback from alpha range on face.
            let _ = thresholds;
            if face.curvature_proxy_deg < 10.0 {
                RegionStrategy::Parallel
            } else if face.curvature_proxy_deg > 40.0 {
                RegionStrategy::ZLevel
            } else {
                RegionStrategy::ZLevelAndParallel
            }
        }
    }
}

/// Optional boundary finishing eligibility (strict).
pub fn boundary_finishing_allowed(
    face: &FaceDomain,
    reach: ReachabilityStatus,
    tool_radius: f64,
) -> bool {
    if !reach.is_machinable() || face.uncertain {
        return false;
    }
    if face.outer_loops.is_empty() {
        return false;
    }
    // Require clear outer loop and not tiny features.
    face.area_mm2 > (tool_radius * tool_radius * 4.0) && face.curvature_proxy_deg < 20.0
}

//! Phase 14.29 — full-path revalidation via unchanged Phase 14.28 engine.

use crate::cam::collision::{
    CollisionResult, CollisionVerdict, ToolpathCollisionOptions, check_toolpath_3d,
};
use crate::cam::toolpath::Toolpath;

use super::request::PathRepairRequest;

/// Validate an entire candidate path — never only the edited segment.
pub fn revalidate_full_path(path: &Toolpath, req: &PathRepairRequest) -> CollisionResult {
    let opts = ToolpathCollisionOptions {
        tolerances: req.tolerances,
        default_axis: req.axis,
        allow_cutting_engagement: req.allow_cutting_engagement,
    };
    check_toolpath_3d(path, &req.assembly, &req.geometry, &opts)
}

pub fn revalidation_accepts(result: &CollisionResult) -> bool {
    matches!(
        result.verdict,
        CollisionVerdict::Clear | CollisionVerdict::AllowedCut
    )
}

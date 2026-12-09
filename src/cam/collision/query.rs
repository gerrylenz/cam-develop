//! Phase 14.28 — CollisionQuery: pose / segment / partners / tolerances.

use super::assembly::ToolAssembly;
use super::geometry::CollisionGeometry;
use super::types::{CollisionTolerances, MotionContext, ToolPose3d};

/// Single-pose or swept-segment collision query.
#[derive(Debug, Clone)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct CollisionQuery<'a> {
    pub assembly: &'a ToolAssembly,
    pub geometry: &'a CollisionGeometry,
    pub start: ToolPose3d,
    /// When `None`, only the start pose is checked (still fail-closed for Clear).
    pub end: Option<ToolPose3d>,
    pub motion: MotionContext,
    pub tolerances: CollisionTolerances,
    /// When true, cutting engagement with Stock/Workpiece/RestMaterial during
    /// feed-like motion is reported as AllowedCut instead of Collision.
    pub allow_cutting_engagement: bool,
    /// Optional path segment index for diagnostics.
    pub segment_index: Option<usize>,
}

impl<'a> CollisionQuery<'a> {
    #[cfg(test)]
    pub fn pose(
        assembly: &'a ToolAssembly,
        geometry: &'a CollisionGeometry,
        pose: ToolPose3d,
        motion: MotionContext,
    ) -> Self {
        Self {
            assembly,
            geometry,
            start: pose,
            end: None,
            motion,
            tolerances: CollisionTolerances::default(),
            allow_cutting_engagement: motion.allows_cutting_engagement(),
            segment_index: None,
        }
    }

    pub fn segment(
        assembly: &'a ToolAssembly,
        geometry: &'a CollisionGeometry,
        start: ToolPose3d,
        end: ToolPose3d,
        motion: MotionContext,
    ) -> Self {
        Self {
            assembly,
            geometry,
            start,
            end: Some(end),
            motion,
            tolerances: CollisionTolerances::default(),
            allow_cutting_engagement: motion.allows_cutting_engagement(),
            segment_index: None,
        }
    }

    pub fn with_tolerances(mut self, t: CollisionTolerances) -> Self {
        self.tolerances = t;
        self
    }

    pub fn with_segment_index(mut self, i: usize) -> Self {
        self.segment_index = Some(i);
        self
    }

    pub fn with_allow_cutting(mut self, allow: bool) -> Self {
        self.allow_cutting_engagement = allow;
        self
    }
}

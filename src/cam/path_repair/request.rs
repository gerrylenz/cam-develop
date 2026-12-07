//! Phase 14.29 — PathRepairRequest.

use crate::cam::collision::{CollisionGeometry, CollisionTolerances, ToolAssembly};
use crate::cam::material_side::GeometryEpoch;
use crate::cam::toolpath::Toolpath;
use glam::DVec3;

use super::types::RepairBudget;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RepairStrategyKind {
    FaceMilling,
    Contour,
    Pocket,
    Unknown,
}

/// Input for a repair attempt. GeometryEpoch must match the live document.
#[derive(Debug, Clone)]
pub struct PathRepairRequest {
    pub original: Toolpath,
    pub assembly: ToolAssembly,
    pub geometry: CollisionGeometry,
    pub axis: DVec3,
    pub tolerances: CollisionTolerances,
    pub allow_cutting_engagement: bool,
    pub strategy: RepairStrategyKind,
    pub geometry_epoch: GeometryEpoch,
    /// Epoch expected by the caller; mismatch → Uncertain (stale).
    pub expected_epoch: GeometryEpoch,
    pub budget: RepairBudget,
}

impl PathRepairRequest {
    pub fn new(original: Toolpath, assembly: ToolAssembly, geometry: CollisionGeometry) -> Self {
        let epoch = GeometryEpoch(0);
        Self {
            original,
            assembly,
            geometry,
            axis: DVec3::Z,
            tolerances: CollisionTolerances::default(),
            allow_cutting_engagement: true,
            strategy: RepairStrategyKind::Unknown,
            geometry_epoch: epoch,
            expected_epoch: epoch,
            budget: RepairBudget::default(),
        }
    }

    pub fn with_axis(mut self, axis: DVec3) -> Self {
        self.axis = axis.normalize_or_zero();
        if self.axis.length_squared() < 1e-18 {
            self.axis = DVec3::Z;
        }
        self
    }

    pub fn with_strategy(mut self, s: RepairStrategyKind) -> Self {
        self.strategy = s;
        self
    }

    pub fn epoch_is_fresh(&self) -> bool {
        self.geometry_epoch.is_compatible(self.expected_epoch)
    }
}

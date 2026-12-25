//! Phase 14.29 — PathRepairRequest.

use crate::cam::collision::{CollisionGeometry, CollisionTolerances, ToolAssembly};
use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::toolpath::Toolpath;
use glam::DVec3;

use super::types::RepairBudget;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RepairStrategyKind {
    Contour,
    Pocket,
    Unknown,
}

/// Input for a repair attempt. Both passes must be the same.
#[derive(Debug, Clone)]
pub struct PathRepairRequest {
    pub original: Toolpath,
    pub assembly: ToolAssembly,
    pub geometry: CollisionGeometry,
    pub axis: DVec3,
    pub tolerances: CollisionTolerances,
    pub allow_cutting_engagement: bool,
    pub strategy: RepairStrategyKind,
    pub derivation_seq: SessionDerivationSeq,
    /// Epoch expected by the caller; mismatch → Uncertain (stale).
    pub expected_seq: SessionDerivationSeq,
    pub budget: RepairBudget,
}

impl PathRepairRequest {
    pub fn new(original: Toolpath, assembly: ToolAssembly, geometry: CollisionGeometry) -> Self {
        let seq = SessionDerivationSeq(0);
        Self {
            original,
            assembly,
            geometry,
            axis: DVec3::Z,
            tolerances: CollisionTolerances::default(),
            allow_cutting_engagement: true,
            strategy: RepairStrategyKind::Unknown,
            derivation_seq: seq,
            expected_seq: seq,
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

    pub fn seq_is_fresh(&self) -> bool {
        self.derivation_seq.is_compatible(self.expected_seq)
    }
}

//! Phase 14.30 — StrategyReplanRequest.

use crate::cam::collision::{CollisionGeometry, CollisionTolerances, ToolAssembly};
use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::path_repair::RepairStrategyKind;
use crate::cam::toolpath::Toolpath;
use glam::DVec3;

use super::types::ReplanBudget;

#[derive(Debug, Clone)]
pub struct StrategyReplanRequest {
    pub original: Toolpath,
    pub assembly: ToolAssembly,
    pub geometry: CollisionGeometry,
    pub axis: DVec3,
    pub tolerances: CollisionTolerances,
    pub allow_cutting_engagement: bool,
    pub strategy: RepairStrategyKind,
    pub derivation_seq: SessionDerivationSeq,
    pub expected_seq: SessionDerivationSeq,
    /// When false, rest/occupancy claims are forbidden (conservative).
    pub occupancy_authoritative: bool,
    pub budget: ReplanBudget,
}

impl StrategyReplanRequest {
    pub fn new(original: Toolpath, assembly: ToolAssembly, geometry: CollisionGeometry) -> Self {
        let e = SessionDerivationSeq(0);
        Self {
            original,
            assembly,
            geometry,
            axis: DVec3::Z,
            tolerances: CollisionTolerances::default(),
            allow_cutting_engagement: true,
            strategy: RepairStrategyKind::Unknown,
            derivation_seq: e,
            expected_seq: e,
            occupancy_authoritative: false,
            budget: ReplanBudget::default(),
        }
    }

    pub fn with_strategy(mut self, s: RepairStrategyKind) -> Self {
        self.strategy = s;
        self
    }

    pub fn with_axis(mut self, axis: DVec3) -> Self {
        let a = axis.normalize_or_zero();
        self.axis = if a.length_squared() < 1e-18 {
            DVec3::Z
        } else {
            a
        };
        self
    }

    pub fn seq_fresh(&self) -> bool {
        self.derivation_seq.is_compatible(self.expected_seq)
    }
}

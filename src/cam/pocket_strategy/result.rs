//! Phase 14.31/14.32/14.32.1 — PocketStrategyResult.

use crate::cam::collision::{CollisionResult, CollisionVerdict};
use crate::cam::toolpath::Toolpath;

use super::classifier::{MachiningSubRegion, RegionSituation};
use super::clearance::AccessClass;
use super::cost::RegionStrategyProtocol;
use super::planner::{RegionPlan, RegionPlanKind};
use super::region::PocketRegion;
use super::stock::{PocketStockModel, StockVersion};
use super::types::{OccupancyCoverage, PocketMachiningVerdict};

#[derive(Debug, Clone)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct PocketPassRecord {
    pub path: Toolpath,
    pub collision: CollisionVerdict,
    pub stock_version_after: Option<StockVersion>,
}

#[derive(Debug, Clone)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct RegionDecisionRecord {
    pub region_id: u64,
    pub situation: RegionSituation,
    pub plan: RegionPlanKind,
    pub reason: String,
    pub aspect_ratio: f64,
    pub min_clearance_mm: f64,
    pub access: AccessClass,
}

impl RegionDecisionRecord {
    pub fn from_sub_and_plan(sub: &MachiningSubRegion, plan: &RegionPlan) -> Self {
        Self {
            region_id: sub.id,
            situation: sub.situation,
            plan: plan.kind,
            reason: plan.reason.clone(),
            aspect_ratio: sub.aspect_ratio,
            min_clearance_mm: sub.min_clearance_mm,
            access: sub.access,
        }
    }
}

#[derive(Debug, Clone)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct PocketStrategyResult {
    pub verdict: PocketMachiningVerdict,
    pub region: PocketRegion,
    pub passes: Vec<PocketPassRecord>,
    pub final_coverage: Option<OccupancyCoverage>,
    pub stock: PocketStockModel,
    pub revalidation: Option<CollisionResult>,
    pub message: String,
    pub exportable: bool,
    pub region_decisions: Vec<RegionDecisionRecord>,
    /// Phase 14.32.1 — per-region Zigzag/Spiral cost protocols.
    pub strategy_protocols: Vec<RegionStrategyProtocol>,
}

impl PocketStrategyResult {
    pub fn is_exportable(&self) -> bool {
        self.exportable && self.verdict.is_exportable()
    }
}

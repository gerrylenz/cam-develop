//! Phase 14.31 — PocketStrategyRequest.

use crate::cam::collision::{CollisionGeometry, CollisionTolerances, ToolAssembly};
use crate::cam::material_side::GeometryEpoch;
use crate::cam::toolpath_job::ToolpathJobSpec;
use glam::DVec3;

use super::stock::{PocketStockModel, StockVersion};
use super::types::PocketBudget;

#[derive(Debug, Clone)]
pub struct PocketStrategyRequest {
    pub job: ToolpathJobSpec,
    pub stock: PocketStockModel,
    /// Expected stock version at request time (stale → Uncertain).
    pub expected_stock_version: StockVersion,
    pub assembly: ToolAssembly,
    pub collision_geometry: CollisionGeometry,
    pub axis: DVec3,
    pub tolerances: CollisionTolerances,
    pub geometry_epoch: GeometryEpoch,
    pub expected_epoch: GeometryEpoch,
    pub budget: PocketBudget,
    /// Optional second tool for 2-pass (smaller).
    pub finish_job: Option<ToolpathJobSpec>,
    pub finish_assembly: Option<ToolAssembly>,
}

impl PocketStrategyRequest {
    pub fn new(job: ToolpathJobSpec, stock: PocketStockModel, assembly: ToolAssembly) -> Self {
        let ver = stock.version;
        let epoch = stock.geometry_epoch;
        Self {
            job,
            stock,
            expected_stock_version: ver,
            assembly,
            collision_geometry: CollisionGeometry::new(),
            axis: DVec3::Z,
            tolerances: CollisionTolerances::default(),
            geometry_epoch: epoch,
            expected_epoch: epoch,
            budget: PocketBudget::default(),
            finish_job: None,
            finish_assembly: None,
        }
    }

    pub fn with_collision_geometry(mut self, g: CollisionGeometry) -> Self {
        self.collision_geometry = g;
        self
    }

    pub fn with_epochs(mut self, cur: GeometryEpoch, exp: GeometryEpoch) -> Self {
        self.geometry_epoch = cur;
        self.expected_epoch = exp;
        self
    }

    #[cfg(test)]
    pub fn with_finish_pass(mut self, job: ToolpathJobSpec, assembly: ToolAssembly) -> Self {
        self.finish_job = Some(job);
        self.finish_assembly = Some(assembly);
        self
    }

    pub fn epoch_fresh(&self) -> bool {
        self.geometry_epoch.is_compatible(self.expected_epoch)
    }

    pub fn stock_fresh(&self) -> bool {
        self.stock
            .is_compatible(self.expected_epoch, self.expected_stock_version)
    }
}

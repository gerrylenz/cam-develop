//! Phase 14.31–14.32.3 — adaptive pocket with adaptive DT-ridge clearance + cost selection.
//!
//! Reuses `toolpath_gen` pocket paths, HeightField carve, OccupancyGrid coverage.
//! Collision authority remains Phase 14.28. Only [`PocketMachiningVerdict::FullyMachined`]
//! is exportable. Clearance = wall-to-wall free width (not Bounds−island). Strategy =
//! Zigzag/Spiral candidate costs (aspect is diagnostic only).

pub mod classifier;
pub mod clearance;
pub mod cost;
pub mod engine;
pub mod gui_bridge;
pub mod material_balance;
pub mod planner;
pub mod region;
pub mod request;
pub mod residual;
pub mod result;
pub mod stock;
pub mod types;

#[cfg(test)]
pub use classifier::{RegionSituation, classify_subregions};
pub use clearance::{AccessClass, evaluate_cluster_clearance, required_free_width_mm};
#[cfg(test)]
pub use clearance::{CONTOUR_CHORD_ERR_MM, ClearanceMethod, MAX_REFINE_LEVEL, MAX_REFINE_SAMPLES, MIN_CELL_MM};
#[cfg(test)]
pub use cost::{CandidateKind, StrategyCostWeights, measure_path_metrics};
#[cfg(test)]
pub use engine::run_pocket_strategy;
pub use gui_bridge::{PocketGuiDiagnosis, PocketPathOutcome, generate_pocket_for_gui};
#[cfg(test)]
pub use gui_bridge::PocketEngineMode;
pub use material_balance::{PocketMaterialBalance, pocket_volume_above_floor_rest3d};
#[cfg(test)]
pub use material_balance::release_verdict;
#[cfg(test)]
pub use planner::{ASPECT_SPIRAL_MAX, CLEARANCE_MARGIN_MM, RegionPlanKind, merge_regional_paths, plan_region};
pub use region::{PocketIsland, PocketRegion};
#[cfg(test)]
pub use request::PocketStrategyRequest;
#[cfg(test)]
pub use residual::ResidualLedger;
#[cfg(test)]
pub use stock::{PocketStockModel, StockVersion};
pub use types::{CoverageBasis, OccupancyCoverage, PocketBudget, PocketMachiningVerdict};
#[cfg(test)]
pub use types::PocketVolumeSample;

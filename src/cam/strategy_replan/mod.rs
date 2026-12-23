//! Phase 14.30 — collision-guided local feed strategy replan (MVP).
//!
//! Contour feed replan is the primary path. Pocket split is honest-partial /
//! fail-closed. Collision authority remains Phase 14.28 `check_toolpath_3d`.
//! Only [`ReplanVerdict::Replanned`] with complete coverage is exportable.

pub mod candidate;
pub mod contour;
pub mod engine;
pub mod pocket;
pub mod region;
pub mod request;
pub mod result;
pub mod types;
pub use engine::replan_strategy;
pub use request::StrategyReplanRequest;
pub use types::{CoverageReport, ReplanStrategyKind, ReplanVerdict};


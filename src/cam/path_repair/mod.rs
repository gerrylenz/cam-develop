//! Phase 14.29 — collision-aware toolpath repair (MVP).
//!
//! Reuses Phase 14.28 `check_toolpath_3d` as the **only** collision authority.
//! `RepairVerdict::Repaired` is the sole exportable outcome; partial repairs
//! are diagnostic only. Uncertain / Unsupported are never auto-cleared.

pub mod analysis;
pub mod candidate;
pub mod engine;
pub mod request;
pub mod result;
pub mod strategies;
pub mod types;
pub mod validator;

pub use analysis::CollisionAnalysis;
pub use request::RepairStrategyKind;
pub use engine::repair_toolpath;
pub use request::PathRepairRequest;
pub use types::{RepairStrategy, RepairVerdict};

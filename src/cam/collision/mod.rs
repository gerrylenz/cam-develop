//! Phase 14.28 — central 3D tool / shaft / holder collision along CAM paths.
//!
//! Architecture:
//! - [`assembly::ToolAssembly`] — full cutter / body / shaft / holder build-up
//! - [`geometry::CollisionGeometry`] — workpiece / fixtures / machine partners
//! - [`query::CollisionQuery`] — pose or swept segment query
//! - [`result::CollisionResult`] — Clear / AllowedCut / Collision / Uncertain / Unsupported
//! - [`engine`] — continuous / adaptive checks (reuses cylinder↔AABB heuristics)
//!
//! Legacy tip/stock/machine heuristics live in [`heuristics`] and remain the
//! authoritative narrow-phase for AABB obstacles. MaterialSide classification
//! is never mutated here; `VOID_RADIAL_MARGIN_MM` (0.75) is not re-applied.

pub mod assembly;
pub mod bridge;
pub mod continuous;
pub mod engine;
pub mod fixture_body;
pub mod geometry;
pub mod heuristics;
pub mod stock_body;
pub mod query;
pub mod result;
pub mod types;

// ── Legacy heuristic API (unchanged paths for existing callers) ─────────────
pub use heuristics::{
    CollisionHit, CollisionKind, HolderStep, check_tip_full_with_tool_ex, cylinder_hits_aabb,
};

// ── Phase 14.28 façade ──────────────────────────────────────────────────────
pub use assembly::ToolAssembly;
pub use bridge::diagnostic_from_collision_result;
pub use engine::{ToolpathCollisionOptions, check_toolpath_3d};
#[cfg(test)]
pub use continuous::tip_segment_hits_expanded_aabb;
#[cfg(test)]
pub use engine::check_query;
#[cfg(test)]
pub use query::CollisionQuery;
pub use fixture_body::{FixtureBody, FixtureShape, Obstacle};
pub use geometry::{CollisionGeometry, CollisionSolid};
pub use result::CollisionResult;
pub use types::{
    AssemblyPart, CollisionPartnerKind, CollisionTolerances, CollisionVerdict, MotionContext,
    ToolPose3d,
};

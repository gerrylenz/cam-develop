//! Central B-Rep material-side & void authority (Phase 14.26).
//!
//! | Level | Responsibility |
//! |---|---|
//! | A | OCCT / feature recognition (existing) |
//! | B | [`classify`] — strategy-independent geometry class |
//! | C | [`clearance`] — tool/operation permission (never mutates class) |
//! | D | CAM strategies consume via [`adapters`] / `void_skip_mask_for_operation` |

pub mod adapters;
pub mod classify;
pub mod clearance;
pub mod entry;
pub mod facing_geometry;
pub mod height_relation;
pub mod identity;
pub mod kinds;

#[cfg(test)]
mod index;

pub use adapters::{void_skip_mask_for_operation};
#[cfg(test)]
pub use adapters::{contour_inner_void_mask, facing_inner_void_mask};
#[cfg(test)]
pub use adapters::{classify_and_clearance, pocket_inner_void_mask};
pub use classify::classify_face_inners;
#[cfg(test)]
pub use classify::classify_inner;
pub use clearance::{VOID_RADIAL_MARGIN_MM};
#[cfg(test)]
pub use clearance::{CONTOUR_VOID_RADIAL_MARGIN_MM};
#[cfg(test)]
pub use clearance::{ClearancePolicy, ClearanceVerdict, evaluate_tool_clearance, evaluate_tool_clearance_with_face};
#[cfg(test)]
pub use entry::MaterialSideEntry;
pub use facing_geometry::{FacingKeepoutShape, FacingObstacleSet, IslandKeepout, classify_facing_inner_region, facing_obstacles_from_geometry};
#[cfg(test)]
pub use facing_geometry::{FacingLocalClass, facing_sample_pitch_mm};
pub use height_relation::{FACE_HEIGHT_EPS_MM, facing_target_z};
#[cfg(test)]
pub use height_relation::{MaterialHeightRelation, protrudes_into_facing, relate_feature_to_facing_plane};
pub use identity::GeometryEpoch;
#[cfg(test)]
pub use identity::MaterialSideId;
#[cfg(test)]
pub use index::MaterialSideIndex;
pub use kinds::MaterialSideKind;
#[cfg(test)]
pub use kinds::{MaterialSideProvenance, MaterialSideStatus};

// Re-exports are consumed by validation adapters, engine, and phase tests.

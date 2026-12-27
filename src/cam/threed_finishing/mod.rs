//! Phase 14.0 — integrated 3-axis 3D finishing (`ThreeD_Finishing`).
//!
//! Combines B-Rep Z-Level (steep) and Parallel (shallow) strategies with local
//! slope classification. Reuses CutFrame, MotionType, RemovalProfile, and the
//! existing material / safety pipeline — no parallel CAM engine.

mod classify;
mod generate;
pub(crate) mod merge;
pub(crate) mod ball_drop;
pub(crate) mod top_map;
mod parallel;
mod params;
pub mod region;
pub mod quality;
pub mod refine;
pub mod surface_domain;
mod validate;
mod zlevel;

#[cfg(test)]
pub use classify::{SlopeClass, slope_alpha_deg};
pub use generate::{ThreeDFinishingError, generate_threed_finishing};
#[cfg(test)]
pub use generate::attach_finishing_quality;
pub use params::ThreeDFinishingParams;
#[cfg(test)]
pub use params::SlopeThresholds;
pub use quality::{FinishingQualityInput, assess_finishing_quality};
pub use refine::{RefineInput, RefineOutcome, RefinementLimits, refine_finishing};

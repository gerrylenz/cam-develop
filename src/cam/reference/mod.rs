//! Phase 12.2 — independent geometric volume references (tests / diagnostics only).
//!
//! Does **not** call productive [`crate::cam::rest_volume3d::RestVolume3D`] carve APIs
//! and does not read Occupancy as a volume oracle for the reference itself.

pub mod reference_volume;
pub mod tool_sweep_reference;

pub use reference_volume::center_inside_e_max;
#[cfg(test)]
pub use reference_volume::{AnalyticRefReport, HighResSweepRefReport, OcctFeasibility, RasterResolutionInfo};
#[cfg(test)]
pub use tool_sweep_reference::{ToolSolidKind, flat_end_on_segment_continuous, per_segment_flat_end_volumes, point_in_ball_nose_solid, point_in_flat_end, spatial_disagreement_flat_end_at_points, spatial_disagreement_vs_highres, sweep_removed_volume_highres, sweep_removed_volume_highres_ex};

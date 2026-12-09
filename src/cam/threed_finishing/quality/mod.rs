//! Phase 14.1/14.2 — independent B-Rep finishing quality assessment.
//!
//! Separates theoretical CAM parameters, generated toolpath, geometrically
//! reached surface, remaining material (RestVolume3D), and numeric uncertainty.
//! Phase 14.2 adds continuous tool-track reconstruction, surface adjacency,
//! and adaptive sampling. Does **not** mutate Occupancy and does **not** raise ReleaseClass.

mod adaptive;
mod adjacency;
mod assess;
mod coverage;
mod envelope;
mod rest_check;
mod scallop;
mod surface_norm;
mod tracks;
mod transition;

pub use adaptive::CONTINUOUS_QUALITY_VERSION;
#[cfg(test)]
pub use adaptive::AdaptiveParams;
#[cfg(test)]
pub use adjacency::AdjacencyClass;
pub use assess::{FinishingQualityInput, FinishingQualityReport, assess_finishing_quality};
pub use coverage::{CoverageClass, CoverageSample};
#[cfg(test)]
pub use envelope::EnvelopeReport;
#[cfg(test)]
pub use envelope::{EnvelopeLimits, assess_ballnose_envelope};
#[cfg(test)]
pub use envelope::{ENVELOPE_DIAGNOSTIC_VERSION, EnvelopeCoverageClass, ballnose_envelope_supported, geometric_residual_mm, residual_at_point, residual_discrete_tips_only};
pub use scallop::ScallopStatus;
#[cfg(test)]
pub use scallop::{assess_scallop_continuous, theory_scallop_mm};
pub use surface_norm::{IntegrationStatus, SURFACE_NORM_QUALITY_VERSION, SurfaceNormMetrics, SurfaceNormStatus, surface_norm_improvement};
#[cfg(test)]
pub use surface_norm::{OCCT_AREA_REL_TOL, OCCT_AREA_REL_TOL_TIGHT, ReferenceResolution, assess_surface_normalized};
pub use tracks::{ToolTrack, TrackId, nearest_tip_on_track, reconstruct_tracks, sample_track_tips};
#[cfg(test)]
pub use tracks::count_feed_segments;
#[cfg(test)]
pub use tracks::{closest_on_segment, min_dist_to_ball_center_path};

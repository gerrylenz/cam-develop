//! Bounded refinement parameters (Phase 14.3).

use serde::{Deserialize, Serialize};

/// Conservative defaults — documented in Abschlussbericht.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RefinementLimits {
    pub max_refinement_iterations: u32,
    pub max_added_tracks: usize,
    pub max_added_segments: usize,
    /// Absolute floor for local stepover [mm].
    pub min_local_stepover: f64,
    /// Local density may not exceed base_stepover / factor.
    pub max_local_density_factor: f64,
    /// Wall-clock budget [ms] for the whole refine loop.
    pub max_refinement_runtime_ms: f64,
    /// Target: max verified scallop ≤ this, or relative to quality tol.
    pub quality_target_scallop_mm: Option<f64>,
    /// Target machinable coverage [%].
    pub quality_target_coverage_pct: f64,
    pub max_unresolved_regions: usize,
    /// When false, `refine_finishing` is a no-op diagnose-only path.
    pub enabled: bool,
    /// Phase 14.8 — max error regions considered from the quality map.
    #[serde(default = "default_max_error_regions")]
    pub max_error_regions: usize,
    /// Phase 14.8 — max candidate passes generated per selected region.
    #[serde(default = "default_max_candidates_per_region")]
    pub max_candidates_per_region: usize,
}

fn default_max_error_regions() -> usize {
    16
}
fn default_max_candidates_per_region() -> usize {
    2
}

impl Default for RefinementLimits {
    fn default() -> Self {
        Self {
            max_refinement_iterations: 4,
            max_added_tracks: 24,
            max_added_segments: 400,
            min_local_stepover: 0.15,
            max_local_density_factor: 4.0,
            max_refinement_runtime_ms: 15_000.0,
            quality_target_scallop_mm: None,
            quality_target_coverage_pct: 85.0,
            max_unresolved_regions: 32,
            enabled: true,
            max_error_regions: 16,
            max_candidates_per_region: 2,
        }
    }
}

//! Phase 14.2 — adaptive B-Rep sampling with explicit abort criteria.

use serde::{Deserialize, Serialize};

/// Algorithm version bound into any quality cache key.
pub const CONTINUOUS_QUALITY_VERSION: &str = "quality.continuous.v1";

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct AdaptiveParams {
    /// Max recursive splits per interval.
    pub max_depth: u32,
    /// Abort / refine when normal angle (deg) between ends exceeds this.
    pub normal_angle_deg: f64,
    /// Refine when |scallop_a − scallop_b| exceeds this fraction of tolerance.
    pub scallop_delta_frac: f64,
    /// Minimum interval length [mm] before stopping refinement.
    pub min_interval_mm: f64,
    /// Target surface sample spacing relative to tool radius.
    pub base_frac_radius: f64,
}

impl Default for AdaptiveParams {
    fn default() -> Self {
        Self {
            max_depth: 5,
            normal_angle_deg: 12.0,
            scallop_delta_frac: 0.45,
            min_interval_mm: 0.15,
            base_frac_radius: 0.55,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AdaptiveAbort {
    ToleranceMet,
    MaxDepthReached,
    ProjectionFailed,
    UncertaintyExceeded,
    MinInterval,
}

impl AdaptiveAbort {
    pub fn label(self) -> &'static str {
        match self {
            Self::ToleranceMet => "ToleranceMet",
            Self::MaxDepthReached => "MaxDepthReached",
            Self::ProjectionFailed => "ProjectionFailed",
            Self::UncertaintyExceeded => "UncertaintyExceeded",
            Self::MinInterval => "MinInterval",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AdaptiveStats {
    pub n_intervals: usize,
    pub n_refinements: usize,
    pub n_samples: usize,
    pub max_depth_reached: u32,
    pub n_max_depth_aborts: usize,
    pub n_projection_fails: usize,
    pub resolution_mm: f64,
    pub aborts: Vec<String>,
}

impl AdaptiveStats {
    pub fn new(resolution_mm: f64) -> Self {
        Self {
            n_intervals: 0,
            n_refinements: 0,
            n_samples: 0,
            max_depth_reached: 0,
            n_max_depth_aborts: 0,
            n_projection_fails: 0,
            resolution_mm,
            aborts: Vec::new(),
        }
    }
}

/// Decide whether an interval needs another split.
pub fn needs_refine(
    spacing_mm: f64,
    normal_dot: f64,
    scallop_a: f64,
    scallop_b: f64,
    tol_mm: f64,
    depth: u32,
    params: &AdaptiveParams,
) -> Option<AdaptiveAbort> {
    if depth >= params.max_depth {
        return Some(AdaptiveAbort::MaxDepthReached);
    }
    if spacing_mm <= params.min_interval_mm {
        return Some(AdaptiveAbort::MinInterval);
    }
    let angle = normal_dot.clamp(-1.0, 1.0).acos().to_degrees();
    let delta = if scallop_a.is_finite() && scallop_b.is_finite() {
        (scallop_a - scallop_b).abs()
    } else {
        f64::INFINITY
    };
    let refine = angle > params.normal_angle_deg
        || delta > tol_mm * params.scallop_delta_frac
        || !scallop_a.is_finite()
        || !scallop_b.is_finite();
    if refine {
        None // caller should refine
    } else {
        Some(AdaptiveAbort::ToleranceMet)
    }
}

pub fn base_sample_spacing(tool_radius: f64, stepover: f64, params: &AdaptiveParams) -> f64 {
    let from_r = (tool_radius * params.base_frac_radius).max(0.25);
    let from_step = if stepover > 1e-9 {
        (stepover * 0.6).max(0.25)
    } else {
        from_r
    };
    from_r.min(from_step).max(params.min_interval_mm)
}

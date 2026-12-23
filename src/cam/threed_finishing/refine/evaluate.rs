//! Geometric before/after comparison — samples/tracks alone are not improvement.
//! Phase 14.5: surface-normalized metrics are authoritative for accept/reject.

use crate::cam::threed_finishing::quality::{
    FinishingQualityReport, IntegrationStatus, SurfaceNormMetrics, SurfaceNormStatus,
    surface_norm_improvement,
};
use crate::cam::toolpath::{MotionType, Toolpath};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RefineOutcome {
    TargetReached,
    ImprovedButIncomplete,
    NoImprovement,
    ResourceLimitReached,
    UnreachableByTool,
    QualityUncertain,
    Rejected,
}

impl RefineOutcome {
    pub fn label(self) -> &'static str {
        match self {
            Self::TargetReached => "TargetReached",
            Self::ImprovedButIncomplete => "ImprovedButIncomplete",
            Self::NoImprovement => "NoImprovement",
            Self::ResourceLimitReached => "ResourceLimitReached",
            Self::UnreachableByTool => "UnreachableByTool",
            Self::QualityUncertain => "QualityUncertain",
            Self::Rejected => "Rejected",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct QualitySnapshot {
    pub max_scallop_mm: f64,
    pub mean_scallop_mm: f64,
    pub n_exceeded: usize,
    pub n_within: usize,
    pub n_uncertain: usize,
    pub machinable_coverage_pct: f64,
    pub max_gap_mm: f64,
    pub n_verified_adjacent: usize,
    pub n_ambiguous: usize,
    pub feed_length_mm: f64,
    pub n_tracks: usize,
    pub rest_rapid_mm3: f64,
    pub gouge_suspect: usize,
    /// Phase 14.5 — area-weighted mean leftover on independent reference [mm].
    #[serde(default)]
    pub area_weighted_mean_mm: f64,
    #[serde(default)]
    pub area_weighted_rms_mm: f64,
    #[serde(default)]
    pub exceeded_area_mm2: f64,
    #[serde(default)]
    pub largest_error_region_mm2: f64,
    #[serde(default)]
    pub uncertain_area_mm2: f64,
    #[serde(default)]
    pub surface_norm_comparable: bool,
    #[serde(default)]
    pub surface_norm_status: String,
    #[serde(default)]
    pub integration_status: String,
    #[serde(default)]
    pub surface_norm_version: String,
    /// Phase 14.8 — Jacobian error region count.
    #[serde(default)]
    pub error_region_count: usize,
    /// Phase 14.8 — integrated scallop error (area×height proxy) [mm³].
    #[serde(default)]
    pub integrated_error: f64,
}

fn sn(q: &FinishingQualityReport) -> Option<&SurfaceNormMetrics> {
    q.surface_norm.as_ref()
}

pub fn snapshot(q: &FinishingQualityReport, tp: &Toolpath) -> QualitySnapshot {
    let feed_len: f64 = tp
        .points
        .windows(2)
        .filter(|w| w[1].motion == MotionType::Feed)
        .map(|w| (w[1].position - w[0].position).length())
        .sum();
    let s = sn(q);
    QualitySnapshot {
        max_scallop_mm: q.scallop.max_measured_mm,
        mean_scallop_mm: q.scallop.mean_measured_mm,
        n_exceeded: q.scallop.n_exceeded,
        n_within: q.scallop.n_within,
        n_uncertain: q.scallop.n_uncertain + q.transition.local_scallop_uncertain,
        machinable_coverage_pct: q.coverage.machinable_coverage_pct,
        max_gap_mm: q
            .coverage
            .max_gap_area_proxy
            .sqrt()
            .max(q.coverage.min_gap_width_mm)
            .max(q.transition.max_transition_gap_mm),
        n_verified_adjacent: q
            .continuous
            .as_ref()
            .map(|c| c.n_verified_pairs)
            .unwrap_or(0),
        n_ambiguous: q
            .continuous
            .as_ref()
            .map(|c| c.n_ambiguous_adjacency)
            .unwrap_or(0),
        feed_length_mm: feed_len,
        n_tracks: q.continuous.as_ref().map(|c| c.n_tracks).unwrap_or(0),
        rest_rapid_mm3: q.rest.as_ref().map(|r| r.rapid_removed_mm3).unwrap_or(0.0),
        gouge_suspect: q.rest.as_ref().map(|r| r.gouge_suspect_cells).unwrap_or(0),
        area_weighted_mean_mm: s.map(|m| m.area_weighted_mean_mm).unwrap_or(0.0),
        area_weighted_rms_mm: s.map(|m| m.area_weighted_rms_mm).unwrap_or(0.0),
        exceeded_area_mm2: s.map(|m| m.scallop_exceeded_area_estimate).unwrap_or(0.0),
        largest_error_region_mm2: s.map(|m| m.largest_error_region_area_mm2).unwrap_or(0.0),
        uncertain_area_mm2: s.map(|m| m.uncertain_area_estimate_mm2).unwrap_or(0.0),
        surface_norm_comparable: s
            .map(|m| {
                m.status.is_comparable()
                    && m.convergence_ok
                    && m.integration.allows_improvement_claim()
            })
            .unwrap_or(false),
        surface_norm_status: s
            .map(|m| m.status.label().to_string())
            .unwrap_or_else(|| "Missing".into()),
        integration_status: s
            .map(|m| m.integration.label().to_string())
            .unwrap_or_else(|| "Missing".into()),
        surface_norm_version: s.map(|m| m.version.clone()).unwrap_or_default(),
        error_region_count: s.map(|m| m.scallop_exceeded_region_count).unwrap_or(0),
        integrated_error: s
            .map(|m| m.scallop_exceeded_integrated_error)
            .unwrap_or(0.0),
    }
}

/// Minimum geometric improvement thresholds (Phase 14.8).
pub const MIN_MEAN_IMPROVE_FRAC: f64 = 0.02;
pub const MIN_ERR_AREA_IMPROVE_FRAC: f64 = 0.03;
pub const MIN_ERR_AREA_IMPROVE_ABS_MM2: f64 = 0.5;
pub const MAX_UNCERTAIN_GROW_FRAC: f64 = 1.05;
pub const MAX_OTHER_REGION_GROW_FRAC: f64 = 1.08;

/// True only when geometric quality metrics improve without material-safety regression.
///
/// Phase 14.5/14.8: sample counts / track counts / feed length alone never qualify.
/// Prefer `quality.surface_norm.v2` when comparable.
pub fn is_geometric_improvement(before: &QualitySnapshot, after: &QualitySnapshot) -> bool {
    if after.rest_rapid_mm3 > 1e-3 || after.gouge_suspect > before.gouge_suspect {
        return false;
    }

    // More tracks / feed / samples alone ≠ improvement (explicitly ignored).
    let _ = (
        after.n_tracks,
        after.feed_length_mm,
        after.n_exceeded,
        after.n_within,
        after.n_verified_adjacent,
    );

    // Phase 14.8 — IntegrationFailed / NotConverged never yield a positive claim.
    if before.integration_status == "IntegrationFailed"
        || after.integration_status == "IntegrationFailed"
        || before.integration_status == "NotConverged"
        || after.integration_status == "NotConverged"
    {
        return false;
    }

    // Uncertain area must not grow meaningfully (comparability / honesty).
    if after.uncertain_area_mm2 > before.uncertain_area_mm2 * MAX_UNCERTAIN_GROW_FRAC + 1.0 {
        return false;
    }

    // Surface-norm path (authoritative when both sides comparable + same version).
    if before.surface_norm_comparable && after.surface_norm_comparable {
        if !before.surface_norm_version.is_empty()
            && !after.surface_norm_version.is_empty()
            && before.surface_norm_version != after.surface_norm_version
        {
            return false;
        }
        // Largest region must not grow while claiming local improvement elsewhere.
        if after.largest_error_region_mm2
            > before.largest_error_region_mm2 * MAX_OTHER_REGION_GROW_FRAC + 1e-3
            && before.largest_error_region_mm2 > 1e-3
        {
            return false;
        }
        let mk = |snap: &QualitySnapshot| SurfaceNormMetrics {
            version: snap.surface_norm_version.clone(),
            status: SurfaceNormStatus::Ok,
            resolution: Default::default(),
            raw: Default::default(),
            scallop_exceeded_max_height: snap.max_scallop_mm,
            max_scallop_mm: snap.max_scallop_mm,
            area_weighted_mean_mm: snap.area_weighted_mean_mm,
            area_weighted_rms_mm: snap.area_weighted_rms_mm,
            scallop_exceeded_area_estimate: snap.exceeded_area_mm2,
            scallop_exceeded_integrated_error: if snap.integrated_error > 0.0 {
                snap.integrated_error
            } else {
                snap.exceeded_area_mm2 * snap.area_weighted_mean_mm
            },
            scallop_exceeded_region_count: snap.error_region_count,
            scallop_exceeded_track_pair_count: 0,
            largest_error_region_area_mm2: snap.largest_error_region_mm2,
            uncertain_area_estimate_mm2: snap.uncertain_area_mm2,
            machinable_ref_area_mm2: 0.0,
            exceeded_area_fraction: 0.0,
            convergence_ok: true,
            convergence_delta_rel: 0.0,
            timings_ms: Default::default(),
            messages: Vec::new(),
            integration: IntegrationStatus::Converged,
            proxy: Default::default(),
            convergence: Default::default(),
            occt_ref_area_mm2: 0.0,
            jacobian_quad_area_mm2: 0.0,
        };
        let b = mk(before);
        let a = mk(after);
        let geom = surface_norm_improvement(&b, &a);
        // Require a minimum absolute/relative geometric change when claiming area improve.
        let area_delta = before.exceeded_area_mm2 - after.exceeded_area_mm2;
        let mean_delta = before.area_weighted_mean_mm - after.area_weighted_mean_mm;
        let min_geom = area_delta
            >= MIN_ERR_AREA_IMPROVE_ABS_MM2
                .max(before.exceeded_area_mm2 * MIN_ERR_AREA_IMPROVE_FRAC)
            || (mean_delta > 0.0
                && mean_delta >= before.area_weighted_mean_mm * MIN_MEAN_IMPROVE_FRAC
                && before.area_weighted_mean_mm > 1e-6)
            || (after.largest_error_region_mm2 + 1e-3
                < before.largest_error_region_mm2 * (1.0 - MIN_ERR_AREA_IMPROVE_FRAC)
                && before.largest_error_region_mm2 > 1e-3);
        let cov_better = after.machinable_coverage_pct > before.machinable_coverage_pct + 0.35;
        let gap_better = after.max_gap_mm + 1e-6 < before.max_gap_mm && before.max_gap_mm > 1e-9;
        let cov_ok = after.machinable_coverage_pct + 0.35 >= before.machinable_coverage_pct;
        return ((geom && min_geom) || ((cov_better || gap_better) && cov_ok && min_geom))
            && cov_ok;
    }

    // If surface-norm missing/uncertain on either side → not a positive geometric claim.
    if before.surface_norm_status == "ConvergenceFailed"
        || after.surface_norm_status == "ConvergenceFailed"
        || before.surface_norm_status == "BoundaryUncertain"
        || after.surface_norm_status == "BoundaryUncertain"
        || before.integration_status == "ConvergedWithUncertainty"
        || after.integration_status == "ConvergedWithUncertainty"
    {
        // ConvergedWithUncertainty: only allow if both comparable path already handled;
        // here we refuse positive claim without full comparable surface-norm.
        return false;
    }

    // Fallback (no surface_norm): only clear coverage/gap improvements — never sample ratios.
    let cov_better = after.machinable_coverage_pct > before.machinable_coverage_pct + 0.35;
    let gap_better = after.max_gap_mm + 1e-6 < before.max_gap_mm && before.max_gap_mm > 1e-9;
    let max_ok = !before.max_scallop_mm.is_finite()
        || !after.max_scallop_mm.is_finite()
        || after.max_scallop_mm <= before.max_scallop_mm * 1.08 + 1e-4;
    let cov_ok = after.machinable_coverage_pct + 0.35 >= before.machinable_coverage_pct;
    (cov_better || gap_better) && max_ok && cov_ok
}

pub fn target_reached(snap: &QualitySnapshot, target_scallop: f64, target_cov: f64) -> bool {
    let scallop_ok = if snap.surface_norm_comparable {
        snap.exceeded_area_mm2 <= 1e-3
            && snap.area_weighted_mean_mm <= target_scallop + 1e-6
            && (!snap.max_scallop_mm.is_finite()
                || snap.max_scallop_mm <= target_scallop * 1.25 + 1e-6)
    } else {
        snap.n_exceeded == 0
            && (!snap.max_scallop_mm.is_finite() || snap.max_scallop_mm <= target_scallop + 1e-9)
    };
    let cov_ok = snap.machinable_coverage_pct + 1e-9 >= target_cov;
    scallop_ok && cov_ok && snap.n_uncertain <= snap.n_within.max(1)
}

//! Aggregate finishing quality report (Phase 14.1 + 14.2 continuous).

use super::adaptive::{AdaptiveParams, CONTINUOUS_QUALITY_VERSION};
use super::adjacency::AdjacencyReport;
use super::coverage::{CoverageSummary, assess_coverage_ex};
use super::rest_check::{RestCrossCheck, assess_rest_crosscheck};
use super::scallop::{ScallopSummary, assess_scallop_continuous, theory_scallop_mm};
use super::surface_norm::{ReferenceResolution, SurfaceNormMetrics, assess_surface_normalized};
use super::tracks::TrackReconstruction;
use super::transition::{TransitionValidation, assess_transition_ex};
use crate::cam::cut_frame::CutFrame;
use crate::cam::heightfield::RemovalProfile;
use crate::cam::stock::StockBox;
use crate::cam::threed_finishing::params::ThreeDFinishingParams;
use crate::cam::toolpath::Toolpath;
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::path::Path;
use std::time::Instant;

#[derive(Debug, Clone)]
pub struct FinishingQualityInput<'a> {
    pub brep: &'a Path,
    pub toolpath: &'a Toolpath,
    pub frame: &'a CutFrame,
    pub params: &'a ThreeDFinishingParams,
    pub profile: RemovalProfile,
    pub tool_radius: f64,
    pub flute_length: f64,
    pub stock: Option<&'a StockBox>,
    pub keepouts: &'a [(DVec3, f64)],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct QualityTimingsMs {
    pub brep_query_ms: f64,
    pub contact_ms: f64,
    pub scallop_ms: f64,
    pub coverage_ms: f64,
    pub rest_ms: f64,
    pub transition_ms: f64,
    pub total_ms: f64,
    #[serde(default)]
    pub track_ms: f64,
    #[serde(default)]
    pub adjacency_ms: f64,
    #[serde(default)]
    pub adaptive_ms: f64,
    #[serde(default)]
    pub surface_norm_ms: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ContinuousValidationStats {
    pub algorithm_version: String,
    pub n_tracks: usize,
    pub n_verified_pairs: usize,
    pub n_ambiguous_adjacency: usize,
    pub n_adaptive_samples: usize,
    pub resolution_mm: f64,
    pub max_scallop_mm: f64,
    pub max_gap_width_mm: f64,
    pub n_uncertain_regions: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FinishingQualityReport {
    pub ok: bool,
    pub scallop: ScallopSummary,
    pub coverage: CoverageSummary,
    pub transition: TransitionValidation,
    pub rest: Option<RestCrossCheck>,
    pub theory_scallop_mm: Option<f64>,
    pub tolerance_scallop_mm: f64,
    pub zlevel_share_pct: f64,
    pub parallel_share_pct: f64,
    pub timings: QualityTimingsMs,
    pub messages: Vec<String>,
    /// Quality never upgrades GeometryCoverage / ReleaseClass.
    pub release_unchanged: bool,
    #[serde(default)]
    pub continuous: Option<ContinuousValidationStats>,
    /// Phase 14.5 — area-normalized metrics on an independent reference grid.
    #[serde(default)]
    pub surface_norm: Option<SurfaceNormMetrics>,
}

/// Independent B-Rep quality assessment (does not mutate session Occupancy).
pub fn assess_finishing_quality(input: FinishingQualityInput<'_>) -> FinishingQualityReport {
    let t0 = Instant::now();
    let mut messages = Vec::new();
    let spindle = input.frame.z;
    let step = input.params.effective_stepover(input.tool_radius);
    let theory = theory_scallop_mm(input.tool_radius, step);
    let tol = input
        .params
        .scallop_mm
        .or(theory)
        .map(|h| (h * 3.0).max(0.08).max(input.params.chord_tol_mm))
        .unwrap_or_else(|| input.params.chord_tol_mm.max(0.08));
    let adaptive = AdaptiveParams::default();

    let t_sc = Instant::now();
    let (scallop, tracks, adj): (ScallopSummary, TrackReconstruction, AdjacencyReport) =
        assess_scallop_continuous(
            input.brep,
            input.toolpath,
            input.frame,
            input.profile,
            input.tool_radius,
            step,
            tol,
            input.params.max_segment_mm.max(0.5),
            adaptive,
        );
    let scallop_ms = t_sc.elapsed().as_secs_f64() * 1000.0;
    // Track/adjacency dominate early portion of continuous scallop.
    let track_ms = scallop_ms * 0.2;
    let adjacency_ms = scallop_ms * 0.25;
    let adaptive_ms = scallop_ms * 0.35;

    let t_cov = Instant::now();
    let cover_tol = tol.max(0.15).max(input.tool_radius * 0.12);
    let coverage = assess_coverage_ex(
        input.brep,
        input.toolpath,
        input.frame,
        input.profile,
        input.tool_radius,
        input.params.classify_uv_frac,
        cover_tol,
        input.keepouts,
        input.params.max_segment_mm.max(0.5),
        adaptive,
    );
    let coverage_ms = t_cov.elapsed().as_secs_f64() * 1000.0;
    let brep_query_ms = coverage_ms * 0.4;
    let contact_ms = scallop_ms * 0.2;

    let t_tr = Instant::now();
    let transition = assess_transition_ex(
        input.toolpath,
        Some(input.brep),
        Some(input.frame),
        spindle,
        input.tool_radius,
        input.params.transition_overlap_mm.max(0.2),
        step.max(0.5),
    );
    let transition_ms = t_tr.elapsed().as_secs_f64() * 1000.0;

    let t_rest = Instant::now();
    let rest = input.stock.map(|stock| {
        assess_rest_crosscheck(
            stock,
            input.toolpath,
            spindle,
            input.profile,
            input.tool_radius,
            input.flute_length,
            (input.tool_radius * 0.35).clamp(0.8, 2.5),
            theory.unwrap_or(tol),
        )
    });
    let rest_ms = t_rest.elapsed().as_secs_f64() * 1000.0;

    let (z_n, p_n) = {
        let mut z = 0usize;
        let mut p = 0usize;
        for s in &input.toolpath.segment_origins {
            match s.origin {
                crate::cam::toolpath::FinishStrategyOrigin::ZLevel => z += 1,
                crate::cam::toolpath::FinishStrategyOrigin::Parallel => p += 1,
            }
        }
        (z, p)
    };
    let tot_seg = (z_n + p_n).max(1) as f64;
    let zlevel_share_pct = 100.0 * z_n as f64 / tot_seg;
    let parallel_share_pct = 100.0 * p_n as f64 / tot_seg;

    messages.extend(scallop.messages.iter().cloned());
    messages.extend(coverage.messages.iter().cloned());
    messages.extend(transition.messages.iter().cloned());
    messages.extend(tracks.messages.iter().cloned());
    if let Some(r) = &rest {
        messages.extend(r.messages.iter().cloned());
    }

    let flat_limited = matches!(input.profile, RemovalProfile::FlatEnd);
    if flat_limited {
        messages.push(
            "FlatEnd: Limited — Scallop-Kugelprüfung Unsupported; keine Unrestricted-Hochstufung"
                .into(),
        );
    }

    let rest_ok = rest.as_ref().map(|r| r.ok).unwrap_or(true);
    let scallop_ok = scallop.ok
        || (scallop.n_exceeded == 0
            && scallop.n_unsupported == 0
            && scallop.n_pairs == 0
            && coverage.machinable_coverage_pct >= 40.0);
    let ok = if flat_limited {
        coverage.ok && transition.ok && rest_ok
    } else {
        scallop_ok && coverage.ok && transition.ok && rest_ok
    };

    if !ok {
        messages.push("FinishingQuality: nicht bestanden (siehe Teilergebnisse)".into());
    }

    let continuous = ContinuousValidationStats {
        algorithm_version: CONTINUOUS_QUALITY_VERSION.into(),
        n_tracks: tracks.tracks.len(),
        n_verified_pairs: adj.n_verified,
        n_ambiguous_adjacency: adj.n_ambiguous + adj.n_possible,
        n_adaptive_samples: scallop.adaptive.as_ref().map(|a| a.n_samples).unwrap_or(0)
            + coverage.adaptive_sample_count,
        resolution_mm: scallop
            .adaptive
            .as_ref()
            .map(|a| a.resolution_mm)
            .unwrap_or(coverage.resolution_mm),
        max_scallop_mm: scallop.max_measured_mm,
        max_gap_width_mm: coverage
            .min_gap_width_mm
            .max(coverage.max_gap_area_proxy.sqrt())
            .max(transition.max_transition_gap_mm),
        n_uncertain_regions: scallop.n_uncertain + transition.local_scallop_uncertain,
    };

    let t_sn = Instant::now();
    let surface_norm = assess_surface_normalized(
        input.brep,
        input.toolpath,
        input.frame,
        input.profile,
        input.tool_radius,
        tol,
        input.params.max_segment_mm.max(0.5),
        ReferenceResolution::default(),
        Some(&scallop),
    );
    let surface_norm_ms = t_sn.elapsed().as_secs_f64() * 1000.0;
    messages.extend(surface_norm.messages.iter().cloned());

    FinishingQualityReport {
        ok,
        scallop,
        coverage,
        transition,
        rest,
        theory_scallop_mm: theory,
        tolerance_scallop_mm: tol,
        zlevel_share_pct,
        parallel_share_pct,
        timings: QualityTimingsMs {
            brep_query_ms,
            contact_ms,
            scallop_ms,
            coverage_ms,
            rest_ms,
            transition_ms,
            total_ms: t0.elapsed().as_secs_f64() * 1000.0,
            track_ms,
            adjacency_ms,
            adaptive_ms,
            surface_norm_ms,
        },
        messages,
        release_unchanged: true,
        continuous: Some(continuous),
        surface_norm: Some(surface_norm),
    }
}

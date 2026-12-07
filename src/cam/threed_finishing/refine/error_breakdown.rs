//! Phase 14.19 — authoritative error-area breakdown + multidimensional candidate gates.
//!
//! Does **not** replace `quality.surface_norm.v2`. Jacobian Exceeded remains the
//! sole ErrorArea authority. QualityMap classes are diagnostic localisation.

use super::provenance::quality_report_fingerprint;
use super::quality_map::{QualityErrorClass, QualityErrorRegion, QualityMap, build_quality_map};
use super::regional::{
    REG_ERR_AREA_ABS_MM2, REG_ERR_AREA_REL, RegionalBalanceSummary, RegionalDeltaStatus,
    compare_regional_quality,
};
use crate::cam::threed_finishing::quality::{EnvelopeReport, FinishingQualityReport};
use serde::{Deserialize, Serialize};

/// Spatial / class breakdown of finishing residuals (Phase 14.19).
#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct ErrorAreaBreakdown {
    /// Autoritativ: Jacobian ScallopExceeded [mm²] — Bestandteil der Accept-ErrorArea.
    pub scallop_error_area_mm2: f64,
    /// Diagnose: Map CoverageGap (nicht autoritative ErrorArea).
    pub coverage_gap_area_mm2: f64,
    /// Autoritativ separat: Unsicherheitsfläche (nicht ErrorArea).
    pub uncertain_area_mm2: f64,
    pub boundary_uncertain_area_mm2: f64,
    pub integration_uncertain_area_mm2: f64,
    /// Diagnose: nicht erreichbar / keep-out / within.
    pub unreachable_area_mm2: f64,
    pub keepout_excluded_area_mm2: f64,
    pub within_tolerance_area_mm2: f64,
    /// Autoritativ Mean/RMS/Max auf derselben machinable Grundgesamtheit.
    pub mean_error_mm: f64,
    pub rms_error_mm: f64,
    pub max_error_mm: f64,
    pub largest_error_region_mm2: f64,
    pub n_error_regions: usize,
    pub integration: String,
    pub surface_norm_status: String,
    pub notes: Vec<String>,
}

impl ErrorAreaBreakdown {
    pub fn from_quality_and_map(q: &FinishingQualityReport, map: &QualityMap) -> Self {
        let sn = q.surface_norm.as_ref();
        let ca = &map.class_areas;
        let mut notes = Vec::new();
        notes.push(
            "scallop_error_area_mm2 = Jacobian scallop_exceeded (authoritative ErrorArea)".into(),
        );
        notes.push(
            "coverage_gap_area_mm2 = QualityMap diagnose; not part of authoritative ErrorArea"
                .into(),
        );
        notes.push("uncertain_* are diagnostic/separate — never counted as error reduction".into());
        ErrorAreaBreakdown {
            scallop_error_area_mm2: sn
                .map(|m| m.scallop_exceeded_area_estimate)
                .unwrap_or(map.jacobian_exceeded_area_mm2),
            coverage_gap_area_mm2: ca.machinable_coverage_gap_mm2,
            uncertain_area_mm2: sn
                .map(|m| m.uncertain_area_estimate_mm2)
                .unwrap_or(map.uncertain_area_mm2),
            boundary_uncertain_area_mm2: ca.boundary_uncertain_mm2,
            integration_uncertain_area_mm2: ca.integration_uncertain_mm2,
            unreachable_area_mm2: ca.unreachable_mm2,
            keepout_excluded_area_mm2: ca.keepout_mm2,
            within_tolerance_area_mm2: ca.within_tolerance_mm2,
            mean_error_mm: sn.map(|m| m.area_weighted_mean_mm).unwrap_or(f64::NAN),
            rms_error_mm: sn.map(|m| m.area_weighted_rms_mm).unwrap_or(f64::NAN),
            max_error_mm: sn.map(|m| m.max_scallop_mm).unwrap_or(f64::NAN),
            largest_error_region_mm2: sn.map(|m| m.largest_error_region_area_mm2).unwrap_or(0.0),
            n_error_regions: sn
                .map(|m| m.scallop_exceeded_region_count)
                .unwrap_or(map.regions.len()),
            integration: sn
                .map(|m| m.integration.label().to_string())
                .unwrap_or_else(|| "Missing".into()),
            surface_norm_status: sn
                .map(|m| m.status.label().to_string())
                .unwrap_or_else(|| "None".into()),
            notes,
        }
    }
}

/// Per-metric Pareto classification for diagnosis (does not replace Accept).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ParetoMetricStatus {
    Improved,
    Regressed,
    Unchanged,
    NotComparable,
}

impl ParetoMetricStatus {}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MetricParetoReport {
    pub error_area: ParetoMetricStatus,
    pub scallop_error_area: ParetoMetricStatus,
    pub coverage_gap_area: ParetoMetricStatus,
    pub mean: ParetoMetricStatus,
    pub rms: ParetoMetricStatus,
    pub max: ParetoMetricStatus,
    pub largest_region: ParetoMetricStatus,
    pub uncertain_area: ParetoMetricStatus,
    pub envelope_max: ParetoMetricStatus,
    pub envelope_residual_area_proxy: ParetoMetricStatus,
    pub n_new_error_regions: i32,
    pub n_regressed_regions: usize,
    pub n_improved_regions: usize,
    pub improved: Vec<String>,
    pub regressed: Vec<String>,
    pub unchanged: Vec<String>,
    /// Multidimensional accept for Mode-D candidate (strict ErrorArea gate).
    pub accept_candidate: bool,
    pub reject_reason: String,
}

fn classify_lower_better(before: f64, after: f64, abs_eps: f64, rel: f64) -> ParetoMetricStatus {
    if !before.is_finite() || !after.is_finite() {
        return ParetoMetricStatus::NotComparable;
    }
    let tol = abs_eps.max(before.abs() * rel);
    if after + tol < before {
        ParetoMetricStatus::Improved
    } else if after > before + tol {
        ParetoMetricStatus::Regressed
    } else {
        ParetoMetricStatus::Unchanged
    }
}

fn grow_ok(before: f64, after: f64, abs_tol: f64, rel: f64) -> bool {
    if !before.is_finite() || !after.is_finite() {
        return false;
    }
    after <= before * (1.0 + rel) + abs_tol
}

/// Compare authoritative + diagnostic metrics without compensation.
pub fn compare_metric_pareto(
    before_q: &FinishingQualityReport,
    after_q: &FinishingQualityReport,
    before_bd: &ErrorAreaBreakdown,
    after_bd: &ErrorAreaBreakdown,
    before_env: Option<&EnvelopeReport>,
    after_env: Option<&EnvelopeReport>,
    regional: Option<&RegionalBalanceSummary>,
) -> MetricParetoReport {
    let sn_b = before_q.surface_norm.as_ref();
    let sn_a = after_q.surface_norm.as_ref();

    let comparable = sn_b
        .zip(sn_a)
        .map(|(b, a)| {
            b.integration.allows_improvement_claim()
                && a.integration.allows_improvement_claim()
                && b.status.is_comparable()
                && a.status.is_comparable()
                && b.version == a.version
        })
        .unwrap_or(false);

    let mut report = MetricParetoReport {
        error_area: ParetoMetricStatus::NotComparable,
        scallop_error_area: ParetoMetricStatus::NotComparable,
        coverage_gap_area: ParetoMetricStatus::NotComparable,
        mean: ParetoMetricStatus::NotComparable,
        rms: ParetoMetricStatus::NotComparable,
        max: ParetoMetricStatus::NotComparable,
        largest_region: ParetoMetricStatus::NotComparable,
        uncertain_area: ParetoMetricStatus::NotComparable,
        envelope_max: ParetoMetricStatus::NotComparable,
        envelope_residual_area_proxy: ParetoMetricStatus::NotComparable,
        n_new_error_regions: 0,
        n_regressed_regions: 0,
        n_improved_regions: 0,
        improved: Vec::new(),
        regressed: Vec::new(),
        unchanged: Vec::new(),
        accept_candidate: false,
        reject_reason: String::new(),
    };

    if !comparable {
        report.reject_reason = "NotComparable / NotConverged / IntegrationFailed".into();
        return report;
    }

    report.error_area = classify_lower_better(
        before_bd.scallop_error_area_mm2,
        after_bd.scallop_error_area_mm2,
        REG_ERR_AREA_ABS_MM2,
        REG_ERR_AREA_REL,
    );
    report.scallop_error_area = report.error_area;
    report.coverage_gap_area = classify_lower_better(
        before_bd.coverage_gap_area_mm2,
        after_bd.coverage_gap_area_mm2,
        REG_ERR_AREA_ABS_MM2,
        REG_ERR_AREA_REL,
    );
    report.mean =
        classify_lower_better(before_bd.mean_error_mm, after_bd.mean_error_mm, 1e-5, 0.02);
    report.rms = classify_lower_better(before_bd.rms_error_mm, after_bd.rms_error_mm, 1e-5, 0.02);
    report.max = classify_lower_better(before_bd.max_error_mm, after_bd.max_error_mm, 1e-4, 0.05);
    report.largest_region = classify_lower_better(
        before_bd.largest_error_region_mm2,
        after_bd.largest_error_region_mm2,
        REG_ERR_AREA_ABS_MM2,
        REG_ERR_AREA_REL,
    );
    report.uncertain_area = classify_lower_better(
        before_bd.uncertain_area_mm2,
        after_bd.uncertain_area_mm2,
        1.0,
        0.15,
    );

    if let (Some(eb), Some(ea)) = (before_env, after_env) {
        report.envelope_max =
            classify_lower_better(eb.max_residual_mm, ea.max_residual_mm, 1e-4, 0.05);
        let rb = eb.n_uncovered as f64 * eb.max_residual_mm.max(0.0);
        let ra = ea.n_uncovered as f64 * ea.max_residual_mm.max(0.0);
        report.envelope_residual_area_proxy = classify_lower_better(rb, ra, 1.0, 0.05);
    }

    if let Some(r) = regional {
        report.n_regressed_regions = r.n_regressed;
        report.n_improved_regions = r.n_improved;
        report.n_new_error_regions = r
            .deltas
            .iter()
            .filter(|d| d.status == RegionalDeltaStatus::NewError)
            .count() as i32;
    } else {
        report.n_new_error_regions =
            after_bd.n_error_regions as i32 - before_bd.n_error_regions as i32;
    }

    let push = |st: ParetoMetricStatus, name: &str, rep: &mut MetricParetoReport| match st {
        ParetoMetricStatus::Improved => rep.improved.push(name.into()),
        ParetoMetricStatus::Regressed => rep.regressed.push(name.into()),
        ParetoMetricStatus::Unchanged => rep.unchanged.push(name.into()),
        ParetoMetricStatus::NotComparable => {}
    };
    push(report.error_area, "ErrorArea", &mut report);
    push(report.coverage_gap_area, "CoverageGapArea", &mut report);
    push(report.mean, "Mean", &mut report);
    push(report.rms, "RMS", &mut report);
    push(report.max, "Max", &mut report);
    push(report.largest_region, "LargestRegion", &mut report);
    push(report.uncertain_area, "UncertainArea", &mut report);
    push(report.envelope_max, "EnvelopeMax", &mut report);

    // Strict multidimensional gate — no Mean-only compensation of ErrorArea growth.
    let area_ok = grow_ok(
        before_bd.scallop_error_area_mm2,
        after_bd.scallop_error_area_mm2,
        1e-3,
        0.05,
    );
    let mean_ok = grow_ok(before_bd.mean_error_mm, after_bd.mean_error_mm, 1e-5, 0.05);
    let max_ok = grow_ok(before_bd.max_error_mm, after_bd.max_error_mm, 1e-4, 0.05);
    let unc_ok = grow_ok(
        before_bd.uncertain_area_mm2,
        after_bd.uncertain_area_mm2,
        1.0,
        0.15,
    );
    let no_new_err_region = report.n_new_error_regions <= 0;
    let no_regional_regress = report.n_regressed_regions == 0;

    let mean_better = matches!(report.mean, ParetoMetricStatus::Improved);
    let area_better = matches!(report.error_area, ParetoMetricStatus::Improved);
    let rms_better = matches!(report.rms, ParetoMetricStatus::Improved);
    let max_better = matches!(report.max, ParetoMetricStatus::Improved);
    let region_better = matches!(report.largest_region, ParetoMetricStatus::Improved);
    let any_strict_better = mean_better || area_better || rms_better || max_better || region_better;

    if !area_ok {
        report.reject_reason =
            "ErrorArea grew beyond 5%/+1e-3 — Mean improvement does not compensate".into();
        report.accept_candidate = false;
    } else if !unc_ok {
        report.reject_reason = "UncertainArea grew beyond limits".into();
        report.accept_candidate = false;
    } else if !max_ok || !mean_ok {
        report.reject_reason = "Mean/Max grew beyond limits".into();
        report.accept_candidate = false;
    } else if !no_regional_regress {
        report.reject_reason = format!(
            "regional regression n_regressed={}",
            report.n_regressed_regions
        );
        report.accept_candidate = false;
    } else if !no_new_err_region {
        report.reject_reason = format!(
            "new authoritative error region(s) n={}",
            report.n_new_error_regions
        );
        report.accept_candidate = false;
    } else if !any_strict_better {
        report.reject_reason = "NoImprovement on authoritative metrics".into();
        report.accept_candidate = false;
    } else {
        report.accept_candidate = true;
        report.reject_reason.clear();
    }

    let _ = sn_b;
    report
}

/// Heuristic score for ranking envelope/quality candidates (deterministic).
/// Balances area-weighted contribution and local max — neither alone dominates.
pub fn candidate_error_score(region: &QualityErrorRegion) -> f64 {
    let class_w = match region.class {
        QualityErrorClass::MachinableScallopError => 1.0,
        QualityErrorClass::MachinableCoverageGap => 0.95,
        QualityErrorClass::AlreadyWithinTolerance => 0.0,
        QualityErrorClass::BoundaryUncertain
        | QualityErrorClass::IntegrationUncertain
        | QualityErrorClass::UnreachableByTool
        | QualityErrorClass::KeepoutExcluded => 0.0,
    };
    if class_w <= 0.0 || !region.refine_eligible {
        return 0.0;
    }
    let area = region.area_mm2.max(0.0);
    let mean = region.mean_error_mm.max(0.0);
    let max = region.max_error_mm.max(0.0);
    // Balanced: area*mean + 2*max — small high-max regions stay visible.
    class_w * (area * mean + 2.0 * max)
}

/// Build map + breakdown for a quality report (fingerprint for provenance).
pub fn breakdown_with_map(q: &FinishingQualityReport) -> (QualityMap, ErrorAreaBreakdown) {
    let fp = quality_report_fingerprint(q).to_hex();
    let map = build_quality_map(q, &fp);
    let bd = ErrorAreaBreakdown::from_quality_and_map(q, &map);
    (map, bd)
}

/// Full Pareto + regional compare for Mode-D candidate evaluation.
pub fn evaluate_candidate_multidim(
    before_q: &FinishingQualityReport,
    after_q: &FinishingQualityReport,
    before_env: Option<&EnvelopeReport>,
    after_env: Option<&EnvelopeReport>,
) -> (
    ErrorAreaBreakdown,
    ErrorAreaBreakdown,
    MetricParetoReport,
    RegionalBalanceSummary,
) {
    let (map_b, bd_b) = breakdown_with_map(before_q);
    let (map_a, bd_a) = breakdown_with_map(after_q);
    let regional = compare_regional_quality(&map_b, &map_a, before_q, after_q);
    let pareto = compare_metric_pareto(
        before_q,
        after_q,
        &bd_b,
        &bd_a,
        before_env,
        after_env,
        Some(&regional),
    );
    (bd_b, bd_a, pareto, regional)
}

//! Phase 14.12/14.13 — quality-map candidate planning (heuristic only).
//!
//! Prioritizes / ranks / filters refinement targets. Phase 14.13 adds
//! B-Rep principal-curvature-aware BallNose stepover. Does **not** claim quality
//! improvement; accept remains `surface_norm.v2` + regional balance 14.11.

use super::curvature::{
    CurvatureClass, CurvatureReliability, RegionCurvatureSummary, curvature_adaptive_stepover,
    smooth_stepover_transitions, summarize_region_curvature,
};
use super::limits::RefinementLimits;
use super::quality_map::{QualityErrorClass, QualityErrorRegion, QualityMap, ReachabilityStatus};
use super::targets::{DeficitClass, RefineAction, RefinementTarget, TargetExtraction};
use crate::cam::threed_finishing::quality::CONTINUOUS_QUALITY_VERSION;
use crate::cam::toolpath::FinishStrategyOrigin;
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::path::Path;

/// Planning priority — candidate heuristic only, not a quality verdict.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum RegionPlanPriority {
    HighPriorityMachinable,
    MediumPriorityMachinable,
    LowPriorityMachinable,
    Unreachable,
    KeepoutExcluded,
    Uncertain,
    AlreadyWithinTolerance,
}

impl RegionPlanPriority {
    pub fn label(self) -> &'static str {
        match self {
            Self::HighPriorityMachinable => "HighPriorityMachinable",
            Self::MediumPriorityMachinable => "MediumPriorityMachinable",
            Self::LowPriorityMachinable => "LowPriorityMachinable",
            Self::Unreachable => "Unreachable",
            Self::KeepoutExcluded => "KeepoutExcluded",
            Self::Uncertain => "Uncertain",
            Self::AlreadyWithinTolerance => "AlreadyWithinTolerance",
        }
    }

    pub fn machinable(self) -> bool {
        matches!(
            self,
            Self::HighPriorityMachinable
                | Self::MediumPriorityMachinable
                | Self::LowPriorityMachinable
        )
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PlannedRegion {
    pub region_id: i32,
    pub face_index: i32,
    pub priority: RegionPlanPriority,
    /// Ranking score (higher first). Heuristic only.
    pub score: f64,
    pub mean_error_mm: f64,
    pub max_error_mm: f64,
    pub area_mm2: f64,
    pub density: f64,
    pub curvature_proxy: f64,
    pub suggested_stepover_mm: f64,
    pub reject_reason: Option<String>,
    /// Phase 14.13
    #[serde(default)]
    pub curvature_class: String,
    #[serde(default)]
    pub curvature_reliability: String,
    #[serde(default)]
    pub abs_k_peak: f64,
    #[serde(default)]
    pub mean_k_max: f64,
    #[serde(default)]
    pub mean_k_min: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct CandidatePlanReport {
    pub planned: Vec<PlannedRegion>,
    pub targets: Vec<RefinementTarget>,
    pub n_high: usize,
    pub n_medium: usize,
    pub n_low: usize,
    pub n_unreachable: usize,
    pub n_keepout: usize,
    pub n_uncertain: usize,
    pub n_within: usize,
    pub n_targets_emitted: usize,
    pub n_prefiltered: usize,
    pub reject_reasons: Vec<String>,
    pub prioritize_ms: f64,
    pub rank_ms: f64,
    pub total_ms: f64,
    /// Phase 14.13
    #[serde(default)]
    pub curvature_ms: f64,
    #[serde(default)]
    pub stepover_ms: f64,
    #[serde(default)]
    pub n_curvature_uncertain: usize,
    #[serde(default)]
    pub n_convex: usize,
    #[serde(default)]
    pub n_concave: usize,
    #[serde(default)]
    pub n_flat: usize,
    #[serde(default)]
    pub stepover_min_mm: f64,
    #[serde(default)]
    pub stepover_max_mm: f64,
    /// Phase 14.17 — envelope diagnostic only (not Accept).
    #[serde(default)]
    pub envelope_ms: f64,
    #[serde(default)]
    pub envelope_n_uncovered: usize,
    #[serde(default)]
    pub envelope_max_residual_mm: f64,
    #[serde(default)]
    pub envelope_theory_mm: Option<f64>,
    #[serde(default)]
    pub envelope_gap_seeds: Vec<[f64; 3]>,
    #[serde(default)]
    pub envelope_messages: Vec<String>,
}

fn region_members<'a>(
    map: &'a QualityMap,
    region_id: i32,
) -> impl Iterator<Item = &'a super::quality_map::QualityMapEntry> {
    map.entries.iter().filter(move |e| e.region_id == region_id)
}

/// Normal-spread proxy for local curvature (0…~1); retained for ranking / A-compare.
fn curvature_proxy(map: &QualityMap, r: &QualityErrorRegion) -> f64 {
    let mut n_sum = DVec3::ZERO;
    let mut n_count = 0.0_f64;
    for e in region_members(map, r.region_id) {
        let n = e.normal.normalize_or_zero();
        if n.length_squared() > 1e-12 {
            n_sum += n;
            n_count += 1.0;
        }
    }
    if n_count < 2.0 {
        return 0.0;
    }
    let mean = (n_sum / n_count).normalize_or_zero();
    let mut var = 0.0;
    for e in region_members(map, r.region_id) {
        let n = e.normal.normalize_or_zero();
        if n.length_squared() > 1e-12 {
            var += (1.0 - n.dot(mean).clamp(-1.0, 1.0)).max(0.0);
        }
    }
    (var / n_count).clamp(0.0, 1.0)
}

fn local_density(map: &QualityMap, r: &QualityErrorRegion) -> f64 {
    let n = region_members(map, r.region_id).count().max(1) as f64;
    if r.area_mm2 > 1e-9 {
        n / r.area_mm2.sqrt().max(1e-3)
    } else {
        n
    }
}

fn classify_priority(
    r: &QualityErrorRegion,
    map: &QualityMap,
    keepouts: &[(DVec3, f64)],
    tool_radius: f64,
) -> (RegionPlanPriority, Option<String>) {
    if matches!(r.class, QualityErrorClass::AlreadyWithinTolerance) {
        return (RegionPlanPriority::AlreadyWithinTolerance, None);
    }
    if matches!(r.class, QualityErrorClass::KeepoutExcluded)
        || keepouts
            .iter()
            .any(|(c, rad)| (*c - r.centroid).length() <= *rad + tool_radius * 0.25)
    {
        return (
            RegionPlanPriority::KeepoutExcluded,
            Some("Keep-out / excluded".into()),
        );
    }
    if matches!(
        r.class,
        QualityErrorClass::UnreachableByTool
            | QualityErrorClass::BoundaryUncertain
            | QualityErrorClass::IntegrationUncertain
    ) || !r.refine_eligible
    {
        let reach = region_members(map, r.region_id)
            .map(|e| e.reachability)
            .find(|s| !matches!(s, ReachabilityStatus::Unknown))
            .unwrap_or(ReachabilityStatus::Unknown);
        if matches!(
            reach,
            ReachabilityStatus::UnreachableTool | ReachabilityStatus::Keepout
        ) || matches!(r.class, QualityErrorClass::UnreachableByTool)
        {
            return (
                RegionPlanPriority::Unreachable,
                Some("nicht erreichbar".into()),
            );
        }
        if matches!(
            r.class,
            QualityErrorClass::BoundaryUncertain | QualityErrorClass::IntegrationUncertain
        ) || region_members(map, r.region_id).any(|e| e.uncertain || e.trim_uncertain)
        {
            return (
                RegionPlanPriority::Uncertain,
                Some("unsicher / nicht konvergent — kein positives Ziel".into()),
            );
        }
        if !r.refine_eligible {
            return (
                RegionPlanPriority::Uncertain,
                Some("nicht refine-eligible".into()),
            );
        }
    }

    if !matches!(
        r.class,
        QualityErrorClass::MachinableScallopError | QualityErrorClass::MachinableCoverageGap
    ) {
        return (
            RegionPlanPriority::Uncertain,
            Some(format!(
                "Klasse {} nicht machinable-priorisiert",
                r.class.label()
            )),
        );
    }

    let severity = r.max_error_mm.max(r.mean_error_mm) * r.area_mm2.sqrt().max(1.0);
    if severity >= 8.0 || (r.max_error_mm >= 0.35 && r.area_mm2 >= 20.0) {
        (RegionPlanPriority::HighPriorityMachinable, None)
    } else if severity >= 2.0 || r.max_error_mm >= 0.12 {
        (RegionPlanPriority::MediumPriorityMachinable, None)
    } else {
        (RegionPlanPriority::LowPriorityMachinable, None)
    }
}

fn rank_score(p: &PlannedRegion) -> f64 {
    let prio = match p.priority {
        RegionPlanPriority::HighPriorityMachinable => 300.0,
        RegionPlanPriority::MediumPriorityMachinable => 200.0,
        RegionPlanPriority::LowPriorityMachinable => 100.0,
        _ => 0.0,
    };
    if prio < 1.0 {
        return 0.0;
    }
    prio + p.max_error_mm * 40.0
        + p.mean_error_mm * 25.0
        + p.area_mm2.sqrt() * 2.0
        + p.curvature_proxy * 5.0
        + p.abs_k_peak * 2.0
        - (p.density * 0.1).min(10.0)
}

/// Phase 14.12 adaptive stepover (proxy-only) — retained for A/B comparison.
pub fn adaptive_local_stepover(
    base_stepover: f64,
    measured_h: f64,
    tol: f64,
    tool_radius: f64,
    curvature_proxy: f64,
    limits: &RefinementLimits,
) -> f64 {
    let mut s = base_stepover;
    if measured_h.is_finite() && measured_h > tol && tol > 1e-9 {
        let factor = (measured_h / tol).clamp(1.0, limits.max_local_density_factor);
        s = base_stepover / factor;
    }
    if curvature_proxy > 0.05 {
        let curv_factor = (1.0 + curvature_proxy * 1.5).clamp(1.0, limits.max_local_density_factor);
        s /= curv_factor;
    }
    s = s.max(limits.min_local_stepover);
    s = s.min(base_stepover);
    s = s.min(tool_radius * 0.9);
    s.max(limits.min_local_stepover)
}

fn to_target(r: &QualityErrorRegion, p: &PlannedRegion) -> RefinementTarget {
    let (class, action) = match r.class {
        QualityErrorClass::MachinableScallopError => {
            (DeficitClass::ExcessiveScallop, RefineAction::InsertMidTrack)
        }
        QualityErrorClass::MachinableCoverageGap => {
            (DeficitClass::CoverageGap, RefineAction::InsertMidTrack)
        }
        _ => (
            DeficitClass::UncertainQualityRegion,
            RefineAction::NonePossible,
        ),
    };
    let dir = {
        let n = r.mean_normal.normalize_or_zero();
        let lat = n.cross(DVec3::Z).normalize_or_zero();
        if lat.length_squared() > 1e-12 {
            lat
        } else {
            DVec3::X
        }
    };
    RefinementTarget {
        class,
        face_index: r.face_index,
        position: r.centroid,
        normal: r.mean_normal,
        track_a: r.track_a,
        track_b: r.track_b,
        origin_hint: Some(FinishStrategyOrigin::Parallel),
        measured_error_mm: r.max_error_mm.max(r.mean_error_mm),
        refine_direction: dir,
        action,
        uncertain: matches!(
            p.priority,
            RegionPlanPriority::Uncertain | RegionPlanPriority::KeepoutExcluded
        ),
        reason_if_blocked: p.reject_reason.clone(),
        quality_version: CONTINUOUS_QUALITY_VERSION.into(),
        plan_priority: Some(p.priority.label().into()),
        plan_score: p.score,
        suggested_stepover_mm: Some(p.suggested_stepover_mm),
        map_region_id: Some(r.region_id),
        curvature_class: Some(p.curvature_class.clone()),
        curvature_reliability: Some(p.curvature_reliability.clone()),
        abs_k_peak: p.abs_k_peak,
    }
}

/// Options for Phase 14.13 stepover mode inside planning.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepoverPlanMode {
    /// Phase 14.12 proxy heuristic only.
    ProxyV12,
    /// Principal-curvature BallNose stepover without transition smoothing (no material orient).
    CurvatureV13,
    /// Full 14.13: curvature + uncertain guard + transition smoothing (no material orient).
    CurvatureV13Full,
    /// Phase 14.14: material-side orientation + uncertain guard + transition smoothing.
    CurvatureV14,
}

impl Default for StepoverPlanMode {
    fn default() -> Self {
        Self::CurvatureV14
    }
}

#[cfg(test)]
/// Build prioritized, ranked refinement targets from the quality map (+ classic merge).
pub fn plan_refinement_targets(
    map: &QualityMap,
    classic: &TargetExtraction,
    keepouts: &[(DVec3, f64)],
    tool_radius: f64,
    base_stepover: f64,
    quality_tol: f64,
    limits: &RefinementLimits,
) -> CandidatePlanReport {
    plan_refinement_targets_ex(
        map,
        classic,
        keepouts,
        tool_radius,
        base_stepover,
        quality_tol,
        limits,
        None,
        StepoverPlanMode::CurvatureV14,
    )
}

/// Extended planner with optional B-Rep curvature and stepover mode (A/B/C).
pub fn plan_refinement_targets_ex(
    map: &QualityMap,
    classic: &TargetExtraction,
    keepouts: &[(DVec3, f64)],
    tool_radius: f64,
    base_stepover: f64,
    quality_tol: f64,
    limits: &RefinementLimits,
    brep: Option<&Path>,
    mode: StepoverPlanMode,
) -> CandidatePlanReport {
    let t0 = std::time::Instant::now();
    let mut report = CandidatePlanReport::default();

    let integration_blocks = map.integration.contains("NotConverged")
        || map.integration.contains("IntegrationFailed")
        || map.integration.contains("Failed");

    // Batch curvature queries for region centroids + a few member samples.
    let mut curv_by_region: Vec<RegionCurvatureSummary> = Vec::with_capacity(map.regions.len());
    let mut curv_ms_total = 0.0;
    let orient_material = matches!(mode, StepoverPlanMode::CurvatureV14);
    if let Some(path) = brep {
        let mut seeds = Vec::new();
        let mut seed_region = Vec::new();
        for r in &map.regions {
            seeds.push(r.centroid);
            seed_region.push(r.region_id);
            // Up to 3 member positions for peak-κ capture.
            let mut n_extra = 0usize;
            for e in region_members(map, r.region_id) {
                if n_extra >= 3 {
                    break;
                }
                if (e.position - r.centroid).length() > 0.5 {
                    seeds.push(e.position);
                    seed_region.push(r.region_id);
                    n_extra += 1;
                }
            }
        }
        let (samples, ms) =
            super::curvature::analyze_curvature_at_ex(path, &seeds, orient_material);
        curv_ms_total += ms;
        for r in &map.regions {
            let local: Vec<_> = samples
                .iter()
                .zip(seed_region.iter())
                .filter(|(_, rid)| **rid == r.region_id)
                .map(|(s, _)| s.clone())
                .collect();
            curv_by_region.push(summarize_region_curvature(&local));
        }
    } else {
        for _ in &map.regions {
            curv_by_region.push(RegionCurvatureSummary {
                reliability: CurvatureReliability::CurvatureUncertain,
                class: CurvatureClass::Uncertain,
                ..Default::default()
            });
        }
    }
    report.curvature_ms = curv_ms_total;

    let t_step = std::time::Instant::now();
    let mut planned = Vec::new();
    let mut step_vals = Vec::new();
    let mut centroids = Vec::new();

    for (idx, r) in map.regions.iter().enumerate() {
        let curv_proxy = curvature_proxy(map, r);
        let dens = local_density(map, r);
        let summary = &curv_by_region[idx];
        let (priority, reject) = if integration_blocks && r.refine_eligible {
            (
                RegionPlanPriority::Uncertain,
                Some("Map-Integration nicht belastbar — kein positives Ziel".into()),
            )
        } else {
            classify_priority(r, map, keepouts, tool_radius)
        };

        let measured = r.max_error_mm.max(r.mean_error_mm);
        let step = match mode {
            StepoverPlanMode::ProxyV12 => adaptive_local_stepover(
                base_stepover,
                measured,
                quality_tol,
                tool_radius,
                curv_proxy,
                limits,
            ),
            StepoverPlanMode::CurvatureV13 => {
                if brep.is_some() {
                    curvature_adaptive_stepover(
                        base_stepover,
                        measured,
                        quality_tol,
                        tool_radius,
                        summary,
                        limits,
                        false,
                    )
                } else {
                    adaptive_local_stepover(
                        base_stepover,
                        measured,
                        quality_tol,
                        tool_radius,
                        curv_proxy,
                        limits,
                    )
                }
            }
            StepoverPlanMode::CurvatureV13Full | StepoverPlanMode::CurvatureV14 => {
                if brep.is_some() {
                    curvature_adaptive_stepover(
                        base_stepover,
                        measured,
                        quality_tol,
                        tool_radius,
                        summary,
                        limits,
                        true,
                    )
                } else {
                    adaptive_local_stepover(
                        base_stepover,
                        measured,
                        quality_tol,
                        tool_radius,
                        curv_proxy,
                        limits,
                    )
                }
            }
        };

        match summary.class {
            CurvatureClass::Convex => report.n_convex += 1,
            CurvatureClass::Concave => report.n_concave += 1,
            CurvatureClass::Flat => report.n_flat += 1,
            CurvatureClass::Uncertain | CurvatureClass::Saddle => {}
        }
        if summary.reliability == CurvatureReliability::CurvatureUncertain
            || summary.class == CurvatureClass::Uncertain
        {
            report.n_curvature_uncertain += 1;
        }

        let mut pr = PlannedRegion {
            region_id: r.region_id,
            face_index: r.face_index,
            priority,
            score: 0.0,
            mean_error_mm: r.mean_error_mm,
            max_error_mm: r.max_error_mm,
            area_mm2: r.area_mm2,
            density: dens,
            curvature_proxy: curv_proxy,
            suggested_stepover_mm: step,
            reject_reason: reject,
            curvature_class: summary.class.label().into(),
            curvature_reliability: summary.reliability.label().into(),
            abs_k_peak: summary.abs_k_peak,
            mean_k_max: summary.mean_k_max,
            mean_k_min: summary.mean_k_min,
        };
        pr.score = rank_score(&pr);
        match priority {
            RegionPlanPriority::HighPriorityMachinable => report.n_high += 1,
            RegionPlanPriority::MediumPriorityMachinable => report.n_medium += 1,
            RegionPlanPriority::LowPriorityMachinable => report.n_low += 1,
            RegionPlanPriority::Unreachable => report.n_unreachable += 1,
            RegionPlanPriority::KeepoutExcluded => report.n_keepout += 1,
            RegionPlanPriority::Uncertain => report.n_uncertain += 1,
            RegionPlanPriority::AlreadyWithinTolerance => report.n_within += 1,
        }
        if let Some(msg) = &pr.reject_reason {
            report
                .reject_reasons
                .push(format!("R{}: {msg}", r.region_id));
            report.n_prefiltered += 1;
        }
        step_vals.push(step);
        centroids.push(r.centroid);
        planned.push(pr);
    }

    if matches!(
        mode,
        StepoverPlanMode::CurvatureV13Full | StepoverPlanMode::CurvatureV14
    ) && step_vals.len() == planned.len()
    {
        smooth_stepover_transitions(&mut step_vals, &centroids, 0.45);
        for (p, s) in planned.iter_mut().zip(step_vals.iter()) {
            p.suggested_stepover_mm = (*s)
                .max(limits.min_local_stepover)
                .min(base_stepover)
                .min(tool_radius * 0.9);
        }
    }
    report.stepover_ms = t_step.elapsed().as_secs_f64() * 1000.0;
    if let Some(mn) = planned
        .iter()
        .map(|p| p.suggested_stepover_mm)
        .fold(None, |acc: Option<f64>, v| {
            Some(acc.map_or(v, |a| a.min(v)))
        })
    {
        report.stepover_min_mm = mn;
    }
    if let Some(mx) = planned
        .iter()
        .map(|p| p.suggested_stepover_mm)
        .fold(None, |acc: Option<f64>, v| {
            Some(acc.map_or(v, |a| a.max(v)))
        })
    {
        report.stepover_max_mm = mx;
    }

    report.prioritize_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let t1 = std::time::Instant::now();

    planned.sort_by(|a, b| {
        b.score
            .partial_cmp(&a.score)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.region_id.cmp(&b.region_id))
    });
    report.planned = planned;

    let mut targets = Vec::new();
    for p in report
        .planned
        .iter()
        .filter(|p| p.priority.machinable())
        .take(limits.max_error_regions)
    {
        let Some(r) = map.regions.iter().find(|r| r.region_id == p.region_id) else {
            continue;
        };
        targets.push(to_target(r, p));
    }

    for t in classic.targets.iter().filter(|t| t.class.refinable()) {
        let near = targets
            .iter()
            .any(|u| (u.position - t.position).length() < 1.25);
        if !near {
            let mut c = t.clone();
            if c.plan_priority.is_none() {
                c.plan_priority.replace("ClassicSample".into());
            }
            if c.suggested_stepover_mm.is_none() {
                c.suggested_stepover_mm = Some(adaptive_local_stepover(
                    base_stepover,
                    c.measured_error_mm,
                    quality_tol,
                    tool_radius,
                    0.0,
                    limits,
                ));
            }
            targets.push(c);
        }
    }
    for t in classic.targets.iter().filter(|t| !t.class.refinable()) {
        targets.push(t.clone());
    }

    report.n_targets_emitted = targets.iter().filter(|t| t.class.refinable()).count();
    report.targets = targets;
    report.rank_ms = t1.elapsed().as_secs_f64() * 1000.0;
    report.total_ms = t0.elapsed().as_secs_f64() * 1000.0;
    report
}

#[cfg(test)]
/// Phase 14.17 — attach continuous BallNose envelope diagnostics to a plan report.
///
/// Does **not** mutate Accept criteria, Occupancy, or target ranking scores.
/// Gap seeds are recorded for optional densification heuristics only.
pub fn attach_envelope_diagnostics(
    report: &mut CandidatePlanReport,
    brep: &Path,
    toolpath: &crate::cam::toolpath::Toolpath,
    frame: &crate::cam::cut_frame::CutFrame,
    profile: crate::cam::heightfield::RemovalProfile,
    radius: f64,
    flute_length: f64,
    stepover_nominal: f64,
) {
    use crate::cam::threed_finishing::quality::{EnvelopeLimits, assess_ballnose_envelope};
    let (env, _) = assess_ballnose_envelope(
        brep,
        toolpath,
        frame,
        profile,
        radius,
        flute_length,
        stepover_nominal,
        0.18,
        EnvelopeLimits::default(),
        true,
    );
    report.envelope_ms = env.analyze_ms;
    report.envelope_n_uncovered = env.n_uncovered;
    report.envelope_max_residual_mm = env.max_residual_mm;
    report.envelope_theory_mm = env.theory_ref_mm;
    report.envelope_gap_seeds = env.gap_seeds.iter().map(|p| [p.x, p.y, p.z]).collect();
    report.envelope_messages = env.messages;
    if env.n_uncovered > 0 {
        report.reject_reasons.push(format!(
            "envelope diagnostic: {} uncovered samples (max_residual={:.4} mm) — not Accept",
            env.n_uncovered, env.max_residual_mm
        ));
    }
}

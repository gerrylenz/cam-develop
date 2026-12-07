//! Phase 14.20 — error-surface-guided adaptive BallNose candidate generation.
//!
//! Analyzes ScallopExceeded regions from the quality map, proposes local
//! candidates tied to those regions, and emits a **diagnostic** impact
//! prognosis. Accept remains `quality.surface_norm.v2` + regional 14.11 via
//! `evaluate_candidate_multidim` — prognosis is never authoritative.

use super::candidate::{CandidateBatch, CandidatePass, build_candidates};
use super::curvature::{CurvatureReliability, analyze_curvature_at_ex, summarize_region_curvature};
use super::limits::RefinementLimits;
use super::plan::{CandidatePlanReport, StepoverPlanMode, plan_refinement_targets_ex};
use super::quality_map::{QualityErrorClass, QualityErrorRegion, QualityMap, ReachabilityStatus};
use super::targets::{DeficitClass, RefineAction, RefinementTarget, TargetExtraction};
use crate::cam::cut_frame::CutFrame;
use crate::cam::threed_finishing::quality::{
    CONTINUOUS_QUALITY_VERSION, nearest_tip_on_track, reconstruct_tracks,
};
use crate::cam::toolpath::{FinishStrategyOrigin, Toolpath};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::path::Path;

/// Diagnostic contract id (not a quality / accept authority).
pub const ERROR_REGION_GUIDE_VERSION: &str = "finishing.error_region_guide.v1";

/// Stable identity for an error region (Phase 14.20 §3).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ErrorRegionIdentity {
    pub region_id: i32,
    pub face_index: i32,
    pub class: String,
    pub centroid: [f64; 3],
    pub mean_normal: [f64; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ErrorRegionAnalysis {
    pub identity: ErrorRegionIdentity,
    pub area_mm2: f64,
    pub jacobian_area_proxy_mm2: f64,
    pub mean_error_mm: f64,
    pub rms_error_mm: f64,
    pub max_error_mm: f64,
    pub extent_mm: [f64; 3],
    pub curvature_proxy: f64,
    pub abs_k_peak: f64,
    pub curvature_reliability: String,
    pub nearest_track_dist_mm: f64,
    pub reachable: bool,
    pub refine_eligible: bool,
    pub n_uncertain_neighbors: usize,
    pub n_coverage_gap_neighbors: usize,
    pub path_to_error_area_ratio: f64,
    pub priority_score: f64,
    pub notes: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct ErrorRegionAnalysisReport {
    pub version: String,
    pub n_scallop_regions: usize,
    pub n_coverage_gap_regions: usize,
    pub n_uncertain_regions: usize,
    pub n_refine_eligible: usize,
    pub regions: Vec<ErrorRegionAnalysis>,
    pub messages: Vec<String>,
    pub analyze_ms: f64,
}

/// Non-authoritative candidate impact prognosis (Phase 14.20 §5).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CandidateImpactPrognosis {
    pub authoritative: bool,
    pub candidate_index: usize,
    pub assigned_region_ids: Vec<i32>,
    pub expected_affected_error_area_mm2: f64,
    pub expected_local_mean_delta_mm: f64,
    pub possible_new_error_risk: String,
    pub possible_coverage_gap_delta: String,
    pub uncertainty_share: f64,
    pub geometric_reachable: bool,
    pub notes: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct GuidedCandidateBatch {
    pub passes: Vec<CandidatePass>,
    pub region_ids: Vec<i32>,
    pub prognoses: Vec<CandidateImpactPrognosis>,
    pub analysis: ErrorRegionAnalysisReport,
    pub plan: CandidatePlanReport,
    pub messages: Vec<String>,
}

fn region_members<'a>(
    map: &'a QualityMap,
    region_id: i32,
) -> impl Iterator<Item = &'a super::quality_map::QualityMapEntry> {
    map.entries.iter().filter(move |e| e.region_id == region_id)
}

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

fn rms_of_region(map: &QualityMap, r: &QualityErrorRegion) -> f64 {
    let mut sum_a = 0.0;
    let mut sum_e2 = 0.0;
    for e in region_members(map, r.region_id) {
        sum_a += e.area_weight_mm2;
        sum_e2 += e.error_mm * e.error_mm * e.area_weight_mm2;
    }
    if sum_a > 1e-12 {
        (sum_e2 / sum_a).sqrt()
    } else {
        0.0
    }
}

fn extent_of_region(map: &QualityMap, r: &QualityErrorRegion) -> [f64; 3] {
    let mut mn = DVec3::splat(f64::INFINITY);
    let mut mx = DVec3::splat(f64::NEG_INFINITY);
    let mut any = false;
    for e in region_members(map, r.region_id) {
        mn = mn.min(e.position);
        mx = mx.max(e.position);
        any = true;
    }
    if !any {
        return [0.0, 0.0, 0.0];
    }
    let d = mx - mn;
    [d.x, d.y, d.z]
}

fn neighbor_counts(map: &QualityMap, r: &QualityErrorRegion) -> (usize, usize) {
    let link = 4.0_f64;
    let mut unc = 0usize;
    let mut gap = 0usize;
    for e in &map.entries {
        if e.region_id == r.region_id {
            continue;
        }
        if (e.position - r.centroid).length() > link {
            continue;
        }
        match e.class {
            QualityErrorClass::BoundaryUncertain | QualityErrorClass::IntegrationUncertain => {
                unc += 1;
            }
            QualityErrorClass::MachinableCoverageGap => gap += 1,
            _ => {}
        }
    }
    (unc, gap)
}

fn nearest_track_distance(
    toolpath: &Toolpath,
    frame: &CutFrame,
    tool_radius: f64,
    max_seg: f64,
    centroid: DVec3,
) -> f64 {
    let recon = reconstruct_tracks(toolpath, frame, tool_radius, max_seg);
    if recon.tracks.is_empty() {
        return f64::INFINITY;
    }
    let mut best = f64::INFINITY;
    for t in &recon.tracks {
        let near = nearest_tip_on_track(t, centroid);
        best = best.min((near - centroid).length());
    }
    best
}

/// Analyze ScallopExceeded (and related) quality-map regions.
///
/// Regions keep face identity from the quality map — proximity alone does not
/// merge distinct faces (Phase 14.20 §3).
pub fn analyze_error_regions(
    map: &QualityMap,
    toolpath: &Toolpath,
    frame: &CutFrame,
    tool_radius: f64,
    max_seg: f64,
    brep: Option<&Path>,
) -> ErrorRegionAnalysisReport {
    let t0 = std::time::Instant::now();
    let mut report = ErrorRegionAnalysisReport {
        version: ERROR_REGION_GUIDE_VERSION.into(),
        ..Default::default()
    };

    // Optional curvature batch at region centroids.
    let mut curv_by_rid: std::collections::HashMap<i32, (f64, String)> =
        std::collections::HashMap::new();
    if let Some(path) = brep {
        let seeds: Vec<DVec3> = map.regions.iter().map(|r| r.centroid).collect();
        let rids: Vec<i32> = map.regions.iter().map(|r| r.region_id).collect();
        let (samples, _) = analyze_curvature_at_ex(path, &seeds, true);
        for (i, s) in samples.into_iter().enumerate() {
            let sum = summarize_region_curvature(std::slice::from_ref(&s));
            curv_by_rid.insert(rids[i], (sum.abs_k_peak, format!("{:?}", sum.reliability)));
        }
    }

    for r in &map.regions {
        match r.class {
            QualityErrorClass::MachinableScallopError => report.n_scallop_regions += 1,
            QualityErrorClass::MachinableCoverageGap => report.n_coverage_gap_regions += 1,
            QualityErrorClass::BoundaryUncertain | QualityErrorClass::IntegrationUncertain => {
                report.n_uncertain_regions += 1
            }
            _ => {}
        }
        if r.refine_eligible {
            report.n_refine_eligible += 1;
        }

        // Primary analysis focuses on ScallopExceeded / coverage (diagnose) /
        // uncertain neighborhoods — skip Within/Keepout noise as "error regions".
        if !matches!(
            r.class,
            QualityErrorClass::MachinableScallopError
                | QualityErrorClass::MachinableCoverageGap
                | QualityErrorClass::BoundaryUncertain
                | QualityErrorClass::IntegrationUncertain
                | QualityErrorClass::UnreachableByTool
        ) {
            continue;
        }

        let rms = rms_of_region(map, r);
        let extent = extent_of_region(map, r);
        let curv_p = curvature_proxy(map, r);
        let (abs_k, reli) = curv_by_rid.get(&r.region_id).cloned().unwrap_or((
            0.0,
            format!("{:?}", CurvatureReliability::CurvatureUncertain),
        ));
        let track_d = nearest_track_distance(toolpath, frame, tool_radius, max_seg, r.centroid);
        let (unc_n, gap_n) = neighbor_counts(map, r);
        let reachable = region_members(map, r.region_id).any(|e| {
            matches!(
                e.reachability,
                ReachabilityStatus::Reachable | ReachabilityStatus::Unknown
            )
        }) && !matches!(r.class, QualityErrorClass::UnreachableByTool);

        // Heuristic path-length proxy vs error area (diagnose only).
        let extent_len = (extent[0].hypot(extent[1])).max(extent[2]).max(1e-3);
        let path_ratio = if r.area_mm2 > 1e-9 {
            extent_len / r.area_mm2.sqrt().max(1e-3)
        } else {
            0.0
        };

        // Priority: error area × intensity — NOT mean-only.
        let intensity = r.max_error_mm.max(r.mean_error_mm).max(rms);
        let priority = if matches!(r.class, QualityErrorClass::MachinableScallopError)
            && r.refine_eligible
            && reachable
        {
            r.area_mm2.sqrt() * intensity * 10.0
                + r.area_mm2 * 0.05
                + intensity * 5.0
                + curv_p * 2.0
                - (track_d.min(20.0) * 0.1)
        } else {
            0.0
        };

        let mut notes = Vec::new();
        if !r.refine_eligible {
            notes.push("not refine_eligible".into());
        }
        if !reachable {
            notes.push("unreachable / keepout class".into());
        }
        if unc_n > 0 {
            notes.push(format!("uncertain_neighbors={unc_n}"));
        }
        if gap_n > 0 {
            notes.push(format!("coverage_gap_neighbors={gap_n}"));
        }
        if matches!(r.class, QualityErrorClass::MachinableCoverageGap) {
            notes.push("CoverageGap is diagnose — not Accept-ErrorArea".into());
        }

        report.regions.push(ErrorRegionAnalysis {
            identity: ErrorRegionIdentity {
                region_id: r.region_id,
                face_index: r.face_index,
                class: r.class.label().into(),
                centroid: [r.centroid.x, r.centroid.y, r.centroid.z],
                mean_normal: [r.mean_normal.x, r.mean_normal.y, r.mean_normal.z],
            },
            area_mm2: r.area_mm2,
            jacobian_area_proxy_mm2: if matches!(r.class, QualityErrorClass::MachinableScallopError)
            {
                r.area_mm2
            } else {
                0.0
            },
            mean_error_mm: r.mean_error_mm,
            rms_error_mm: rms,
            max_error_mm: r.max_error_mm,
            extent_mm: extent,
            curvature_proxy: curv_p,
            abs_k_peak: abs_k,
            curvature_reliability: reli,
            nearest_track_dist_mm: track_d,
            reachable,
            refine_eligible: r.refine_eligible,
            n_uncertain_neighbors: unc_n,
            n_coverage_gap_neighbors: gap_n,
            path_to_error_area_ratio: path_ratio,
            priority_score: priority,
            notes,
        });
    }

    report.regions.sort_by(|a, b| {
        b.priority_score
            .partial_cmp(&a.priority_score)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.identity.region_id.cmp(&b.identity.region_id))
    });

    // Face-separation check message (analytisch).
    let mut faces: Vec<i32> = report
        .regions
        .iter()
        .map(|r| r.identity.face_index)
        .filter(|f| *f >= 0)
        .collect();
    faces.sort_unstable();
    faces.dedup();
    report.messages.push(format!(
        "{ERROR_REGION_GUIDE_VERSION}: {} analyzed regions across {} distinct faces (map face-split preserved)",
        report.regions.len(),
        faces.len()
    ));
    report.analyze_ms = t0.elapsed().as_secs_f64() * 1000.0;
    report
}

/// Diagnostic prognosis for a candidate tied to one or more error regions.
///
/// Explicitly **not** authoritative — measured quality after append decides.
pub fn prognose_candidate_impact(
    candidate_index: usize,
    tip_mid: DVec3,
    analysis: &ErrorRegionAnalysisReport,
    geometric_reachable: bool,
) -> CandidateImpactPrognosis {
    let mut assigned = Vec::new();
    let mut expected_area = 0.0_f64;
    let mut expected_mean_delta = 0.0_f64;
    let mut unc_share = 0.0_f64;
    let mut notes = Vec::new();
    notes.push("prognosis is diagnostic only — not Accept authority".into());

    for r in &analysis.regions {
        if !matches!(
            r.identity.class.as_str(),
            "MachinableScallopError" | "MachinableCoverageGap"
        ) {
            continue;
        }
        let c = DVec3::from_array(r.identity.centroid);
        let d = (c - tip_mid).length();
        // Influence radius ~ region extent.
        let rad = r.extent_mm[0]
            .hypot(r.extent_mm[1])
            .max(r.extent_mm[2])
            .max(3.0)
            * 0.75
            + 4.0;
        if d <= rad {
            assigned.push(r.identity.region_id);
            // Heuristic: expect partial local area reduction proportional to proximity.
            // Cap per-region contribution — map area weights can inflate vs Jacobian.
            let w = (1.0 - d / rad).clamp(0.0, 1.0);
            let local_cap = r.jacobian_area_proxy_mm2.min(5_000.0);
            expected_area += local_cap * w * 0.35;
            expected_mean_delta -= r.mean_error_mm * w * 0.15;
            unc_share += (r.n_uncertain_neighbors as f64) * 0.01 * w;
        }
    }
    // Global diagnostic cap (never presented as measured ErrorArea).
    expected_area = expected_area.min(2_000.0);

    let new_err_risk = if !geometric_reachable {
        "high — not reachable"
    } else if assigned.is_empty() {
        "medium — no clear error-region overlap"
    } else {
        "low–medium — local densify may expose previously uncertain cells"
    };

    let gap_delta = if analysis
        .regions
        .iter()
        .any(|r| r.n_coverage_gap_neighbors > 0)
    {
        "possible CoverageGap shrink (diagnose only)"
    } else {
        "no CoverageGap neighborhood observed"
    };

    if assigned.is_empty() {
        notes.push("no assigned ScallopExceeded region within influence radius".into());
    }

    CandidateImpactPrognosis {
        authoritative: false,
        candidate_index,
        assigned_region_ids: assigned,
        expected_affected_error_area_mm2: expected_area,
        expected_local_mean_delta_mm: expected_mean_delta,
        possible_new_error_risk: new_err_risk.into(),
        possible_coverage_gap_delta: gap_delta.into(),
        uncertainty_share: unc_share,
        geometric_reachable,
        notes,
    }
}

fn scallop_targets_from_analysis(
    map: &QualityMap,
    analysis: &ErrorRegionAnalysisReport,
    max_regions: usize,
) -> Vec<RefinementTarget> {
    let mut out = Vec::new();
    for a in analysis
        .regions
        .iter()
        .filter(|r| {
            r.identity.class == "MachinableScallopError"
                && r.refine_eligible
                && r.reachable
                && r.priority_score > 0.0
        })
        .take(max_regions)
    {
        let Some(r) = map
            .regions
            .iter()
            .find(|x| x.region_id == a.identity.region_id)
        else {
            continue;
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
        out.push(RefinementTarget {
            class: DeficitClass::ExcessiveScallop,
            face_index: r.face_index,
            position: r.centroid,
            normal: r.mean_normal,
            track_a: r.track_a,
            track_b: r.track_b,
            origin_hint: Some(FinishStrategyOrigin::Parallel),
            measured_error_mm: r.max_error_mm.max(r.mean_error_mm),
            refine_direction: dir,
            action: RefineAction::InsertMidTrack,
            uncertain: false,
            reason_if_blocked: None,
            quality_version: CONTINUOUS_QUALITY_VERSION.into(),
            plan_priority: Some("ErrorRegionGuided".into()),
            plan_score: a.priority_score,
            suggested_stepover_mm: None,
            map_region_id: Some(r.region_id),
            curvature_class: None,
            curvature_reliability: Some(a.curvature_reliability.clone()),
            abs_k_peak: a.abs_k_peak,
        });
    }
    out
}

/// Build candidates preferentially from ScallopExceeded error regions.
pub fn build_error_region_guided_candidates(
    brep: &Path,
    toolpath: &Toolpath,
    frame: &CutFrame,
    map: &QualityMap,
    tool_radius: f64,
    base_stepover: f64,
    quality_tol: f64,
    max_seg: f64,
    limits: &RefinementLimits,
    keepouts: &[(DVec3, f64)],
) -> GuidedCandidateBatch {
    let mut messages = Vec::new();
    messages.push(format!(
        "{ERROR_REGION_GUIDE_VERSION}: generating candidates from ScallopExceeded regions"
    ));

    let analysis = analyze_error_regions(map, toolpath, frame, tool_radius, max_seg, Some(brep));
    messages.extend(analysis.messages.iter().cloned());

    // Prefer planner ranking (curvature-aware) but filter to ScallopExceeded.
    let empty_classic = TargetExtraction {
        targets: Vec::new(),
        n_refinable: 0,
        n_blocked: 0,
        messages: Vec::new(),
    };
    let plan = plan_refinement_targets_ex(
        map,
        &empty_classic,
        keepouts,
        tool_radius,
        base_stepover,
        quality_tol,
        limits,
        Some(brep),
        StepoverPlanMode::CurvatureV14,
    );

    // Merge: analysis-ordered scallop targets first, then planner targets that
    // are ScallopExceeded and not already present.
    let mut targets = scallop_targets_from_analysis(map, &analysis, limits.max_error_regions);
    let mut seen: std::collections::HashSet<i32> =
        targets.iter().filter_map(|t| t.map_region_id).collect();
    for t in &plan.targets {
        if !matches!(t.class, DeficitClass::ExcessiveScallop) {
            continue;
        }
        if let Some(rid) = t.map_region_id {
            if seen.contains(&rid) {
                continue;
            }
            seen.insert(rid);
        }
        if targets.len() >= limits.max_error_regions {
            break;
        }
        targets.push(t.clone());
    }

    // Sort by plan_score desc (error-area × intensity), deterministic tie-break.
    targets.sort_by(|a, b| {
        b.plan_score
            .partial_cmp(&a.plan_score)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(
                a.map_region_id
                    .unwrap_or(-1)
                    .cmp(&b.map_region_id.unwrap_or(-1)),
            )
    });

    let batch: CandidateBatch = build_candidates(
        brep,
        toolpath,
        frame,
        &targets,
        tool_radius,
        base_stepover,
        quality_tol,
        max_seg,
        limits,
        keepouts,
    );
    messages.extend(batch.messages.iter().cloned());

    let mut region_ids = Vec::new();
    let mut prognoses = Vec::new();
    for (i, pass) in batch.passes.iter().enumerate() {
        let mid = pass
            .tips
            .get(pass.tips.len() / 2)
            .copied()
            .unwrap_or(DVec3::ZERO);
        // Assign nearest scallop analysis region (face-aware when possible).
        let mut best_rid = -1i32;
        let mut best_d = f64::INFINITY;
        for a in &analysis.regions {
            if a.identity.class != "MachinableScallopError" {
                continue;
            }
            if pass.face_index >= 0
                && a.identity.face_index >= 0
                && pass.face_index != a.identity.face_index
            {
                continue;
            }
            let c = DVec3::from_array(a.identity.centroid);
            let d = (c - mid).length();
            if d < best_d {
                best_d = d;
                best_rid = a.identity.region_id;
            }
        }
        // Fallback: target map_region_id by order if still unknown.
        if best_rid < 0 {
            if let Some(t) = targets.get(i) {
                best_rid = t.map_region_id.unwrap_or(-1);
            }
        }
        region_ids.push(best_rid);

        let reachable = keepouts
            .iter()
            .all(|(c, r)| (mid - *c).length() > *r + tool_radius * 0.25);
        let mut prog = prognose_candidate_impact(i, mid, &analysis, reachable);
        if best_rid >= 0 && !prog.assigned_region_ids.contains(&best_rid) {
            prog.assigned_region_ids.insert(0, best_rid);
        }
        prognoses.push(prog);
    }

    messages.push(format!(
        "guided candidates: proposed={} (scallop targets={})",
        batch.passes.len(),
        targets.len()
    ));

    GuidedCandidateBatch {
        passes: batch.passes,
        region_ids,
        prognoses,
        analysis,
        plan,
        messages,
    }
}

#[cfg(test)]
mod unit_tests {
    use super::*;

    #[test]
    fn prognosis_never_authoritative() {
        let analysis = ErrorRegionAnalysisReport {
            version: ERROR_REGION_GUIDE_VERSION.into(),
            ..Default::default()
        };
        let p = prognose_candidate_impact(0, DVec3::ZERO, &analysis, true);
        assert!(!p.authoritative);
        assert!(p.notes.iter().any(|n| n.contains("diagnostic")));
    }
}

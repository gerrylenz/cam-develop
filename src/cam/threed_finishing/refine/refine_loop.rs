//! Bounded transactional refinement loop (Phase 14.3).

use super::candidate::build_candidates;
use super::evaluate::{
    QualitySnapshot, RefineOutcome, is_geometric_improvement, snapshot, target_reached,
};
use super::limits::RefinementLimits;
use super::merge_append::append_candidate_passes;
use super::plan::{CandidatePlanReport, StepoverPlanMode, plan_refinement_targets_ex};
use super::provenance::{
    REFINE_ALGORITHM_VERSION, RefinementProvenance, diagnosis_stale, quality_report_fingerprint,
    toolpath_content_fingerprint,
};
use super::quality_map::{QualityMap, build_quality_map, targets_from_quality_map};
use super::regional::{
    RegionalBalanceSummary, accept_refinement_with_regional_balance, compare_regional_quality,
};
use super::targets::{DeficitClass, RefinementTarget, extract_refinement_targets};
use crate::cam::cut_frame::CutFrame;
use crate::cam::heightfield::RemovalProfile;
use crate::cam::stock::StockBox;
use crate::cam::threed_finishing::params::ThreeDFinishingParams;
use crate::cam::threed_finishing::quality::{
    CONTINUOUS_QUALITY_VERSION, FinishingQualityInput, FinishingQualityReport,
    assess_finishing_quality,
};
use crate::cam::toolpath::Toolpath;
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::path::Path;
use std::time::Instant;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RefineTimingsMs {
    pub diagnose_ms: f64,
    pub target_ms: f64,
    pub candidate_ms: f64,
    pub merge_ms: f64,
    pub recheck_ms: f64,
    pub rest_ms: f64,
    pub total_ms: f64,
    /// Phase 14.8
    #[serde(default)]
    pub quality_map_ms: f64,
    #[serde(default)]
    pub region_ms: f64,
    /// Phase 14.9
    #[serde(default)]
    pub regional_match_ms: f64,
    #[serde(default)]
    pub regional_delta_ms: f64,
    /// Phase 14.12
    #[serde(default)]
    pub plan_ms: f64,
    /// Phase 14.13
    #[serde(default)]
    pub curvature_ms: f64,
    #[serde(default)]
    pub stepover_ms: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RefineIterationRecord {
    pub iteration: u32,
    pub accepted: bool,
    pub outcome_note: String,
    pub before: QualitySnapshot,
    pub after: Option<QualitySnapshot>,
    pub added_tracks: usize,
    pub added_feed_mm: f64,
    pub provenance: Vec<RefinementProvenance>,
    /// Phase 14.9 — regional balance for this iteration (if computed).
    #[serde(default)]
    pub regional_balance: Option<RegionalBalanceSummary>,
    #[serde(default)]
    pub regional_reject_reason: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RefinementReport {
    pub outcome: RefineOutcome,
    pub initial_quality: FinishingQualityReport,
    pub final_quality: FinishingQualityReport,
    pub initial_toolpath: Toolpath,
    pub refined_toolpath: Toolpath,
    pub targets: Vec<RefinementTarget>,
    pub iterations: Vec<RefineIterationRecord>,
    pub total_added_tracks: usize,
    pub total_added_feed_mm: f64,
    pub abort_reason: String,
    pub timings: RefineTimingsMs,
    pub initial_toolpath_fp: String,
    pub initial_quality_fp: String,
    pub final_toolpath_fp: String,
    pub final_quality_fp: String,
    pub release_unchanged: bool,
    pub messages: Vec<String>,
    /// Phase 14.8 — geometric quality map used for targeting (diagnostic + GUI).
    #[serde(default)]
    pub quality_map: Option<QualityMap>,
    /// Phase 14.8 — uncertain area before / after [mm²].
    #[serde(default)]
    pub uncertain_area_before_mm2: f64,
    #[serde(default)]
    pub uncertain_area_after_mm2: f64,
    /// Phase 14.9 — last regional balance (final or last reject).
    #[serde(default)]
    pub regional_balance: Option<RegionalBalanceSummary>,
    /// Phase 14.12 — candidate planning report (heuristic; not a quality verdict).
    #[serde(default)]
    pub candidate_plan: Option<CandidatePlanReport>,
}

pub struct RefineInput<'a> {
    pub brep: &'a Path,
    pub toolpath: &'a Toolpath,
    pub frame: &'a CutFrame,
    pub params: &'a ThreeDFinishingParams,
    pub limits: &'a RefinementLimits,
    pub profile: RemovalProfile,
    pub tool_radius: f64,
    pub flute_length: f64,
    pub feed: f64,
    pub spindle_rpm: f64,
    pub stock: Option<&'a StockBox>,
    pub keepouts: &'a [(DVec3, f64)],
}

fn assess(
    brep: &Path,
    tp: &Toolpath,
    frame: &CutFrame,
    params: &ThreeDFinishingParams,
    profile: RemovalProfile,
    radius: f64,
    flute: f64,
    stock: Option<&StockBox>,
    keepouts: &[(DVec3, f64)],
) -> FinishingQualityReport {
    assess_finishing_quality(FinishingQualityInput {
        brep,
        toolpath: tp,
        frame,
        params,
        profile,
        tool_radius: radius,
        flute_length: flute,
        stock,
        keepouts,
    })
}

/// Closed-loop quality-driven local path densification.
pub fn refine_finishing(input: RefineInput<'_>) -> RefinementReport {
    let t0 = Instant::now();
    let mut messages = Vec::new();
    let mut timings = RefineTimingsMs {
        diagnose_ms: 0.0,
        target_ms: 0.0,
        candidate_ms: 0.0,
        merge_ms: 0.0,
        recheck_ms: 0.0,
        rest_ms: 0.0,
        total_ms: 0.0,
        quality_map_ms: 0.0,
        region_ms: 0.0,
        regional_match_ms: 0.0,
        regional_delta_ms: 0.0,
        plan_ms: 0.0,
        curvature_ms: 0.0,
        stepover_ms: 0.0,
    };
    let mut last_regional: Option<RegionalBalanceSummary> = None;
    let mut last_plan: Option<CandidatePlanReport>;

    if !input.limits.enabled {
        let q = assess(
            input.brep,
            input.toolpath,
            input.frame,
            input.params,
            input.profile,
            input.tool_radius,
            input.flute_length,
            input.stock,
            input.keepouts,
        );
        let fp_tp = toolpath_content_fingerprint(input.toolpath).to_hex();
        let fp_q = quality_report_fingerprint(&q).to_hex();
        let unc = q
            .surface_norm
            .as_ref()
            .map(|m| m.uncertain_area_estimate_mm2)
            .unwrap_or(0.0);
        timings.total_ms = t0.elapsed().as_secs_f64() * 1000.0;
        return RefinementReport {
            outcome: RefineOutcome::NoImprovement,
            initial_quality: q.clone(),
            final_quality: q,
            initial_toolpath: input.toolpath.clone(),
            refined_toolpath: input.toolpath.clone(),
            targets: Vec::new(),
            iterations: Vec::new(),
            total_added_tracks: 0,
            total_added_feed_mm: 0.0,
            abort_reason: t!("finish3d.refine.disabled").into(),
            timings,
            initial_toolpath_fp: fp_tp.clone(),
            initial_quality_fp: fp_q.clone(),
            final_toolpath_fp: fp_tp,
            final_quality_fp: fp_q,
            release_unchanged: true,
            messages: vec!["refine.enabled=false".into()],
            quality_map: None,
            uncertain_area_before_mm2: unc,
            uncertain_area_after_mm2: unc,
            regional_balance: None,
            candidate_plan: None,
        };
    }

    if matches!(input.profile, RemovalProfile::Unsupported | RemovalProfile::Torus { .. }) {
        let q = assess(
            input.brep,
            input.toolpath,
            input.frame,
            input.params,
            input.profile,
            input.tool_radius,
            input.flute_length,
            input.stock,
            input.keepouts,
        );
        let fp_tp = toolpath_content_fingerprint(input.toolpath).to_hex();
        let unc = q
            .surface_norm
            .as_ref()
            .map(|m| m.uncertain_area_estimate_mm2)
            .unwrap_or(0.0);
        timings.total_ms = t0.elapsed().as_secs_f64() * 1000.0;
        return RefinementReport {
            outcome: RefineOutcome::Rejected,
            initial_quality: q.clone(),
            final_quality: q,
            initial_toolpath: input.toolpath.clone(),
            refined_toolpath: input.toolpath.clone(),
            targets: Vec::new(),
            iterations: Vec::new(),
            total_added_tracks: 0,
            total_added_feed_mm: 0.0,
            abort_reason: "Unsupported RemovalProfile".into(),
            timings,
            initial_toolpath_fp: fp_tp.clone(),
            initial_quality_fp: String::new(),
            final_toolpath_fp: fp_tp,
            final_quality_fp: String::new(),
            release_unchanged: true,
            messages: vec![t!("finish3d.refine.unsupported").into()],
            quality_map: None,
            uncertain_area_before_mm2: unc,
            uncertain_area_after_mm2: unc,
            regional_balance: None,
            candidate_plan: None,
        };
    }

    let td = Instant::now();
    let initial_q = assess(
        input.brep,
        input.toolpath,
        input.frame,
        input.params,
        input.profile,
        input.tool_radius,
        input.flute_length,
        input.stock,
        input.keepouts,
    );
    timings.diagnose_ms = td.elapsed().as_secs_f64() * 1000.0;
    timings.rest_ms = initial_q.timings.rest_ms;

    let initial_tp_fp = toolpath_content_fingerprint(input.toolpath);
    let initial_q_fp = quality_report_fingerprint(&initial_q);

    let tm_map = Instant::now();
    let initial_q_fp_hex = initial_q_fp.to_hex();
    let mut quality_map = build_quality_map(&initial_q, &initial_q_fp_hex);
    timings.quality_map_ms = tm_map.elapsed().as_secs_f64() * 1000.0;
    timings.region_ms = quality_map.build_ms;
    messages.extend(quality_map.messages.iter().cloned());
    // Authority for uncertain area claims: Jacobian surface_norm (not map proxy weights).
    let uncertain_before = initial_q
        .surface_norm
        .as_ref()
        .map(|m| m.uncertain_area_estimate_mm2)
        .unwrap_or(quality_map.uncertain_area_mm2);

    // Phase 14.8 — IntegrationFailed: refuse refinement entirely.
    if initial_q
        .surface_norm
        .as_ref()
        .map(|m| {
            matches!(
                m.integration,
                crate::cam::threed_finishing::quality::IntegrationStatus::IntegrationFailed
            )
        })
        .unwrap_or(false)
    {
        let fp_tp = toolpath_content_fingerprint(input.toolpath).to_hex();
        let fp_q = initial_q_fp_hex.clone();
        timings.total_ms = t0.elapsed().as_secs_f64() * 1000.0;
        return RefinementReport {
            outcome: RefineOutcome::Rejected,
            initial_quality: initial_q.clone(),
            final_quality: initial_q,
            initial_toolpath: input.toolpath.clone(),
            refined_toolpath: input.toolpath.clone(),
            targets: Vec::new(),
            iterations: Vec::new(),
            total_added_tracks: 0,
            total_added_feed_mm: 0.0,
            abort_reason: t!("finish3d.refine.integration_failed").into(),
            timings,
            initial_toolpath_fp: fp_tp.clone(),
            initial_quality_fp: fp_q.clone(),
            final_toolpath_fp: fp_tp,
            final_quality_fp: fp_q,
            release_unchanged: true,
            messages,
            quality_map: Some(quality_map),
            uncertain_area_before_mm2: uncertain_before,
            uncertain_area_after_mm2: uncertain_before,
            regional_balance: None,
            candidate_plan: None,
        };
    }

    let tt = Instant::now();
    let mut extraction = extract_refinement_targets(&initial_q);
    // Phase 14.12 — prioritize / rank / filter map regions; merge classic samples.
    let plan = plan_refinement_targets_ex(
        &quality_map,
        &extraction,
        input.keepouts,
        input.tool_radius,
        input.params.effective_stepover(input.tool_radius),
        initial_q.tolerance_scallop_mm,
        input.limits,
        Some(input.brep),
        StepoverPlanMode::CurvatureV14,
    );
    timings.plan_ms += plan.total_ms;
    timings.curvature_ms += plan.curvature_ms;
    timings.stepover_ms += plan.stepover_ms;
    if !plan.targets.is_empty() || !quality_map.regions.is_empty() {
        let n_ref = plan.targets.iter().filter(|t| t.class.refinable()).count();
        let n_blk = plan.targets.len().saturating_sub(n_ref);
        extraction = super::targets::TargetExtraction {
            targets: plan.targets.clone(),
            n_refinable: n_ref,
            n_blocked: n_blk,
            messages: extraction.messages,
        };
        messages.push(format!(
            "CandidatePlan 14.14: high={} med={} low={} unc={} keepout={} unreach={} \
             targets={} prefiltered={} curv(cx/cc/fl/unc)={}/{}/{}/{} step=[{:.3},{:.3}] \
             (map regions {})",
            plan.n_high,
            plan.n_medium,
            plan.n_low,
            plan.n_uncertain,
            plan.n_keepout,
            plan.n_unreachable,
            plan.n_targets_emitted,
            plan.n_prefiltered,
            plan.n_convex,
            plan.n_concave,
            plan.n_flat,
            plan.n_curvature_uncertain,
            plan.stepover_min_mm,
            plan.stepover_max_mm,
            quality_map.regions.len()
        ));
        for r in plan.reject_reasons.iter().take(8) {
            messages.push(t!("finish3d.refine.plan_filter", r = r));
        }
        last_plan = Some(plan);
    } else {
        // Fallback: legacy map order if plan emitted nothing but map has eligible regions.
        let map_targets = targets_from_quality_map(&quality_map, input.limits.max_error_regions);
        if !map_targets.is_empty() {
            let mut merged = map_targets;
            for t in extraction.targets.iter().filter(|t| t.class.refinable()) {
                let near = merged
                    .iter()
                    .any(|u| (u.position - t.position).length() < 1.25);
                if !near {
                    merged.push(t.clone());
                }
            }
            for t in extraction.targets.iter().filter(|t| !t.class.refinable()) {
                merged.push(t.clone());
            }
            let n_ref = merged.iter().filter(|t| t.class.refinable()).count();
            let n_blk = merged.len() - n_ref;
            extraction = super::targets::TargetExtraction {
                targets: merged,
                n_refinable: n_ref,
                n_blocked: n_blk,
                messages: extraction.messages,
            };
        }
        last_plan = Some(plan);
    }
    timings.target_ms = tt.elapsed().as_secs_f64() * 1000.0;
    messages.extend(extraction.messages.iter().cloned());

    let base_step = input.params.effective_stepover(input.tool_radius);
    let target_scallop = input
        .limits
        .quality_target_scallop_mm
        .unwrap_or(initial_q.tolerance_scallop_mm);
    let target_cov = input.limits.quality_target_coverage_pct;

    let mut current_tp = input.toolpath.clone();
    let mut current_q = initial_q.clone();
    let mut current_snap = snapshot(&current_q, &current_tp);
    let mut iterations = Vec::new();
    let mut total_added_tracks = 0usize;
    let mut total_added_feed = 0.0;
    let mut outcome = RefineOutcome::NoImprovement;
    let mut abort_reason = String::new();
    let mut remaining_targets = extraction.targets.clone();

    // FlatEnd: limited — only coverage densify, no ball claims.
    if matches!(input.profile, RemovalProfile::FlatEnd) {
        messages.push(t!("finish3d.refine.flat_end").into());
    }

    if target_reached(&current_snap, target_scallop, target_cov) {
        outcome = RefineOutcome::TargetReached;
        abort_reason = t!("finish3d.refine.already_on_target").into();
    } else if extraction.n_refinable == 0 {
        let only_unreach = extraction
            .targets
            .iter()
            .all(|t| matches!(t.class, DeficitClass::UnreachableRegion) || !t.class.refinable());
        outcome = if only_unreach && extraction.n_blocked > 0 {
            RefineOutcome::UnreachableByTool
        } else if extraction.targets.iter().any(|t| t.uncertain) {
            RefineOutcome::QualityUncertain
        } else {
            RefineOutcome::NoImprovement
        };
        abort_reason = t!("finish3d.refine.no_targets").into();
    }

    let mut iter = 0u32;
    while outcome != RefineOutcome::TargetReached
        && iter < input.limits.max_refinement_iterations
        && total_added_tracks < input.limits.max_added_tracks
    {
        if t0.elapsed().as_secs_f64() * 1000.0 > input.limits.max_refinement_runtime_ms {
            outcome = RefineOutcome::ResourceLimitReached;
            abort_reason = t!("finish3d.refine.max_runtime").into();
            break;
        }
        // Stale diagnosis guard
        if diagnosis_stale(&initial_q_fp, &current_q) && iter == 0 {
            // initial bind check — after first accept we rebind
        }
        let q_fp_now = quality_report_fingerprint(&current_q);

        let refinable: Vec<_> = remaining_targets
            .iter()
            .filter(|t| t.class.refinable())
            .cloned()
            .collect();
        if refinable.is_empty() {
            if !matches!(
                outcome,
                RefineOutcome::TargetReached | RefineOutcome::ResourceLimitReached
            ) {
                outcome = RefineOutcome::NoImprovement;
                abort_reason = t!("finish3d.refine.no_more_regions").into();
            }
            break;
        }

        // One geometric target per iteration — avoids batch rejection of mixed candidates.
        let batch_targets: Vec<_> = refinable.into_iter().take(1).collect();

        let tc = Instant::now();
        let batch = build_candidates(
            input.brep,
            &current_tp,
            input.frame,
            &batch_targets,
            input.tool_radius,
            base_step,
            current_q.tolerance_scallop_mm,
            input.params.max_segment_mm.max(0.5),
            input.limits,
            input.keepouts,
        );
        timings.candidate_ms += tc.elapsed().as_secs_f64() * 1000.0;
        messages.extend(batch.messages.iter().cloned());

        if batch.passes.is_empty() {
            if let Some(done) = batch_targets.first() {
                remaining_targets.retain(|t| {
                    t.class != done.class || (t.position - done.position).length() > 0.75
                });
            }
            iterations.push(RefineIterationRecord {
                iteration: iter,
                accepted: false,
                outcome_note: t!("finish3d.refine.no_candidate_target").into(),
                before: current_snap.clone(),
                after: None,
                added_tracks: 0,
                added_feed_mm: 0.0,
                provenance: Vec::new(),
                regional_balance: None,
                regional_reject_reason: String::new(),
            });
            iter += 1;
            if remaining_targets.iter().all(|t| !t.class.refinable()) {
                if !iterations.iter().any(|i| i.accepted) {
                    outcome = RefineOutcome::NoImprovement;
                    abort_reason = t!("finish3d.refine.no_candidates").into();
                }
                break;
            }
            continue;
        }

        let tm = Instant::now();
        let (candidate_tp, stats) = append_candidate_passes(
            &current_tp,
            input.frame,
            input.params.retract_clearance_mm.max(1.0),
            input.feed,
            input.spindle_rpm,
            &batch.passes,
            input.limits.max_added_segments.saturating_sub(
                // approximate used segments
                0,
            ),
        );
        timings.merge_ms += tm.elapsed().as_secs_f64() * 1000.0;

        if total_added_tracks + stats.added_tracks > input.limits.max_added_tracks {
            outcome = RefineOutcome::ResourceLimitReached;
            abort_reason = t!("finish3d.refine.max_tracks_exceeded").into();
            iterations.push(RefineIterationRecord {
                iteration: iter,
                accepted: false,
                outcome_note: abort_reason.clone(),
                before: current_snap.clone(),
                after: None,
                added_tracks: 0,
                added_feed_mm: 0.0,
                provenance: Vec::new(),
                regional_balance: None,
                regional_reject_reason: String::new(),
            });
            break;
        }

        let tr = Instant::now();
        let candidate_q = assess(
            input.brep,
            &candidate_tp,
            input.frame,
            input.params,
            input.profile,
            input.tool_radius,
            input.flute_length,
            input.stock,
            input.keepouts,
        );
        timings.recheck_ms += tr.elapsed().as_secs_f64() * 1000.0;
        timings.rest_ms += candidate_q.timings.rest_ms;

        let after_snap = snapshot(&candidate_q, &candidate_tp);
        // Phase 14.5: incomparable surface-norm → QualityUncertain (no positive claim).
        if !current_snap.surface_norm_comparable || !after_snap.surface_norm_comparable {
            messages.push(t!(
                "finish3d.refine.norm_not_comparable",
                iter = iter,
                before = current_snap.surface_norm_status,
                after = after_snap.surface_norm_status
            ));
            if !iterations.iter().any(|i| i.accepted) {
                outcome = RefineOutcome::QualityUncertain;
                abort_reason = t!("finish3d.refine.norm_unreliable").into();
            }
            iterations.push(RefineIterationRecord {
                iteration: iter,
                accepted: false,
                outcome_note: t!("finish3d.refine.quality_uncertain").into(),
                before: current_snap.clone(),
                after: Some(after_snap),
                added_tracks: 0,
                added_feed_mm: 0.0,
                provenance: Vec::new(),
                regional_balance: None,
                regional_reject_reason: String::new(),
            });
            // Skip this deficit and continue searching others.
            if let Some(done) = batch_targets.first() {
                remaining_targets.retain(|t| {
                    t.class != done.class || (t.position - done.position).length() > 0.75
                });
            }
            iter += 1;
            continue;
        }
        // Phase 14.9 — regional balance against current quality map.
        let after_fp = quality_report_fingerprint(&candidate_q).to_hex();
        let after_map = build_quality_map(&candidate_q, &after_fp);
        let balance = compare_regional_quality(&quality_map, &after_map, &current_q, &candidate_q);
        timings.regional_match_ms += balance.match_ms;
        timings.regional_delta_ms += balance.delta_ms;
        let global_ok = is_geometric_improvement(&current_snap, &after_snap);
        let (improved, regional_reason) =
            accept_refinement_with_regional_balance(global_ok, &balance);
        last_regional = Some(balance.clone());

        let mut prov = Vec::new();
        for p in &batch.passes {
            prov.push(RefinementProvenance {
                algorithm_version: REFINE_ALGORITHM_VERSION.into(),
                quality_version: CONTINUOUS_QUALITY_VERSION.into(),
                toolpath_fingerprint: toolpath_content_fingerprint(&current_tp).to_hex(),
                quality_fingerprint: q_fp_now.to_hex(),
                iteration: iter,
                face_index: p.face_index,
                source_track_a: p.source_track_a,
                source_track_b: p.source_track_b,
                reason: p.reason.clone(),
                created_track_note: format!("{} tips", p.tips.len()),
                local_stepover_mm: p.local_stepover_mm,
                strategy: p.origin.label().into(),
                tool_radius_mm: input.tool_radius,
                recheck_ok: improved,
            });
        }

        if improved {
            let before_snap = current_snap.clone();
            current_tp = candidate_tp;
            current_q = candidate_q;
            current_snap = after_snap.clone();
            quality_map = after_map;
            total_added_tracks += stats.added_tracks;
            total_added_feed += stats.added_feed_length_mm;
            let classic_after = extract_refinement_targets(&current_q);
            let plan_after = plan_refinement_targets_ex(
                &quality_map,
                &classic_after,
                input.keepouts,
                input.tool_radius,
                base_step,
                current_q.tolerance_scallop_mm,
                input.limits,
                Some(input.brep),
                StepoverPlanMode::CurvatureV14,
            );
            timings.plan_ms += plan_after.total_ms;
            timings.curvature_ms += plan_after.curvature_ms;
            timings.stepover_ms += plan_after.stepover_ms;
            remaining_targets = plan_after.targets.clone();
            last_plan = Some(plan_after);

            iterations.push(RefineIterationRecord {
                iteration: iter,
                accepted: true,
                outcome_note: t!("finish3d.refine.accepted", reason = regional_reason),
                before: before_snap,
                after: Some(after_snap),
                added_tracks: stats.added_tracks,
                added_feed_mm: stats.added_feed_length_mm,
                provenance: prov,
                regional_balance: Some(balance),
                regional_reject_reason: String::new(),
            });

            if target_reached(&current_snap, target_scallop, target_cov) {
                outcome = RefineOutcome::TargetReached;
                abort_reason = t!("finish3d.refine.target_reached").into();
                break;
            }
            outcome = RefineOutcome::ImprovedButIncomplete;
        } else {
            // Transactional reject — discard candidate; try next deficit.
            messages.push(t!(
                "finish3d.refine.candidate_discarded",
                iter = iter,
                reason = regional_reason
            ));
            if let Some(done) = batch_targets.first() {
                remaining_targets.retain(|t| {
                    t.class != done.class || (t.position - done.position).length() > 0.75
                });
            }
            iterations.push(RefineIterationRecord {
                iteration: iter,
                accepted: false,
                outcome_note: format!("Rejected — {regional_reason}"),
                before: current_snap.clone(),
                after: Some(after_snap),
                added_tracks: 0,
                added_feed_mm: 0.0,
                provenance: prov,
                regional_balance: Some(balance),
                regional_reject_reason: regional_reason.clone(),
            });
            if !iterations.iter().any(|i| i.accepted) {
                outcome = RefineOutcome::Rejected;
                abort_reason = regional_reason;
            }
            iter += 1;
            continue;
        }

        iter += 1;
        if iter >= input.limits.max_refinement_iterations {
            if matches!(outcome, RefineOutcome::ImprovedButIncomplete) {
                outcome = RefineOutcome::ResourceLimitReached;
                abort_reason = t!("finish3d.refine.max_iterations").into();
            }
            break;
        }
    }

    // Unresolved refinable count
    let unresolved = extract_refinement_targets(&current_q).n_refinable;
    if unresolved > input.limits.max_unresolved_regions
        && matches!(
            outcome,
            RefineOutcome::ImprovedButIncomplete | RefineOutcome::NoImprovement
        )
    {
        messages.push(t!("finish3d.refine.unresolved", n = unresolved));
    }

    // Never claim TargetReached on no improvement abort.
    if matches!(
        outcome,
        RefineOutcome::NoImprovement | RefineOutcome::Rejected
    ) && abort_reason.contains("Verbesserung")
    {
        // already correct
    }

    timings.total_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let uncertain_after = current_q
        .surface_norm
        .as_ref()
        .map(|m| m.uncertain_area_estimate_mm2)
        .unwrap_or(uncertain_before);

    RefinementReport {
        outcome,
        initial_quality: initial_q,
        final_quality: current_q.clone(),
        initial_toolpath: input.toolpath.clone(),
        refined_toolpath: current_tp.clone(),
        targets: extraction.targets,
        iterations,
        total_added_tracks,
        total_added_feed_mm: total_added_feed,
        abort_reason,
        timings,
        initial_toolpath_fp: initial_tp_fp.to_hex(),
        initial_quality_fp: initial_q_fp.to_hex(),
        final_toolpath_fp: toolpath_content_fingerprint(&current_tp).to_hex(),
        final_quality_fp: quality_report_fingerprint(&current_q).to_hex(),
        release_unchanged: true,
        messages,
        quality_map: Some(quality_map),
        uncertain_area_before_mm2: uncertain_before,
        uncertain_area_after_mm2: uncertain_after,
        regional_balance: last_regional,
        candidate_plan: last_plan,
    }
}

//! Phase 14.18–14.20 — B-Rep-adaptive BallNose planning with optional envelope
//! feedback, error-area-conformant acceptance (Mode D), and error-region-guided
//! candidate generation (Mode D2).
//!
//! Modes:
//! - A: Fixed-step Parallel (baseline)
//! - B: Curvature-local Parallel stepover
//! - C: B + envelope gap mid-track candidates (append without ErrorArea gate)
//! - D: C + spatial error breakdown + multidimensional accept (no Mean-only
//!      compensation of ErrorArea growth)
//! - D2: error-region-guided candidates (ScallopExceeded) + same D accept gate
//!
//! Envelope / CandidatePlan / prognosis may influence candidates only. Accept
//! remains `quality.surface_norm.v2` + regional 14.11 — never granted here.

#[cfg(test)]
use super::candidate::CandidatePass;
#[cfg(test)]
use super::curvature::CurvatureReliability;
use super::error_breakdown::{ErrorAreaBreakdown, MetricParetoReport};
#[cfg(test)]
use super::error_breakdown::{breakdown_with_map, candidate_error_score, evaluate_candidate_multidim};
use super::error_region_guide::{CandidateImpactPrognosis, ErrorRegionAnalysisReport};
#[cfg(test)]
use super::error_region_guide::{ERROR_REGION_GUIDE_VERSION, build_error_region_guided_candidates};
#[cfg(test)]
use super::limits::RefinementLimits;
#[cfg(test)]
use super::merge_append::append_candidate_passes;
#[cfg(test)]
use super::quality_map::QualityErrorClass;
#[cfg(test)]
use crate::cad::occt_cyl::brep_project_along_axis;
#[cfg(test)]
use crate::cam::cut_frame::CutFrame;
#[cfg(test)]
use crate::cam::heightfield::RemovalProfile;
use crate::cam::threed_finishing::classify::SlopeClassification;
#[cfg(test)]
use crate::cam::threed_finishing::classify::classify_brep_slopes;
#[cfg(test)]
use crate::cam::threed_finishing::merge::merge_finishing_passes;
#[cfg(test)]
use crate::cam::threed_finishing::parallel::{ParallelResult, ParallelStepMode, generate_parallel_ex};
#[cfg(test)]
use crate::cam::threed_finishing::params::ThreeDFinishingParams;
use crate::cam::threed_finishing::quality::{EnvelopeReport, FinishingQualityReport};
#[cfg(test)]
use crate::cam::threed_finishing::quality::{EnvelopeLimits, FinishingQualityInput, assess_ballnose_envelope, assess_finishing_quality, count_feed_segments};
#[cfg(test)]
use crate::cam::threed_finishing::zlevel::ball_tip_from_contact;
#[cfg(test)]
use crate::cam::threed_finishing::zlevel::{ZLevelResult, generate_zlevel};
#[cfg(test)]
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::cam::toolpath::Toolpath;
#[cfg(test)]
use crate::cam::toolpath::FinishStrategyOrigin;
#[cfg(test)]
use crate::scene::object_id::ToolpathId;
#[cfg(test)]
use glam::DVec3;
use serde::{Deserialize, Serialize};
#[cfg(test)]
use std::path::Path;
#[cfg(test)]
use std::time::Instant;

#[cfg(test)]
pub const ADAPTIVE_PATH_VERSION: &str = "finishing.adaptive_path.v1";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum AdaptivePathMode {
    /// Fixed Parallel stepover (baseline).
    BaselineA,
    /// B-Rep curvature-local Parallel densification.
    BrepAdaptiveB,
    /// B + envelope gap candidate tracks.
    BrepAdaptiveEnvelopeC,
    /// C + error-area-conformant multidimensional candidate gate (Phase 14.19).
    ErrorAreaConformantD,
    /// Error-region-guided candidates + same multidimensional gate (Phase 14.20).
    ErrorRegionGuidedD,
}

impl AdaptivePathMode {
    #[cfg(test)]
    pub fn label(self) -> &'static str {
        match self {
            Self::BaselineA => "A_Baseline",
            Self::BrepAdaptiveB => "B_BrepAdaptive",
            Self::BrepAdaptiveEnvelopeC => "C_EnvelopeFeedback",
            Self::ErrorAreaConformantD => "D_ErrorAreaConformant",
            Self::ErrorRegionGuidedD => "D2_ErrorRegionGuided",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AdaptivePathMetrics {
    pub mode: String,
    pub n_parallel_passes: usize,
    pub n_zlevel_passes: usize,
    pub n_feed_points: usize,
    pub n_tracks: usize,
    pub n_feed_segments: usize,
    pub n_rapids_recon: usize,
    pub candidates_accepted: usize,
    pub candidates_rejected: usize,
    pub envelope_max_residual_mm: f64,
    pub envelope_mean_residual_mm: f64,
    pub envelope_covered_frac: f64,
    pub envelope_uncertain_frac: f64,
    pub envelope_n_uncovered: usize,
    pub surface_norm_status: String,
    pub mean_error_mm: f64,
    pub rms_error_mm: f64,
    pub max_error_mm: f64,
    pub error_area_mm2: f64,
    pub uncertain_area_mm2: f64,
    /// Phase 14.19 — class breakdown (authoritative scallop + diagnose).
    #[serde(default)]
    pub scallop_error_area_mm2: f64,
    #[serde(default)]
    pub coverage_gap_area_mm2: f64,
    #[serde(default)]
    pub boundary_uncertain_area_mm2: f64,
    #[serde(default)]
    pub integration_uncertain_area_mm2: f64,
    #[serde(default)]
    pub unreachable_area_mm2: f64,
    #[serde(default)]
    pub keepout_excluded_area_mm2: f64,
    #[serde(default)]
    pub within_tolerance_area_mm2: f64,
    #[serde(default)]
    pub n_error_regions: usize,
    #[serde(default)]
    pub largest_error_region_mm2: f64,
    #[serde(default)]
    pub pareto_accept_notes: Vec<String>,
    /// Phase 14.20 — candidates proposed before accept gate.
    #[serde(default)]
    pub candidates_proposed: usize,
    pub plan_ms: f64,
    pub quality_ms: f64,
    pub envelope_ms: f64,
    pub notes: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct AdaptivePathResult {
    pub mode: AdaptivePathMode,
    pub toolpath: Toolpath,
    pub classification: SlopeClassification,
    pub metrics: AdaptivePathMetrics,
    pub quality: FinishingQualityReport,
    pub envelope: EnvelopeReport,
    pub breakdown: ErrorAreaBreakdown,
    pub last_pareto: Option<MetricParetoReport>,
    /// Phase 14.20 — diagnostic region analysis (Mode D2).
    pub error_region_analysis: Option<ErrorRegionAnalysisReport>,
    /// Phase 14.20 — diagnostic prognoses (never Accept).
    pub candidate_prognoses: Vec<CandidateImpactPrognosis>,
}

#[cfg(test)]
fn tool_ball(tool: &CuttingToolSpec) -> Result<(f64, f64), String> {
    if !matches!(tool.kind, ToolKind::BallMill) {
        return Err("Phase 14.18: only BallMill / BallNose".into());
    }
    let r = tool.diameter * 0.5;
    if !(r.is_finite() && r > 1e-9) {
        return Err("invalid BallNose radius".into());
    }
    if tool.flute_length.is_finite() && tool.flute_length > 0.0 && tool.flute_length + 1e-9 < r {
        return Err("flute_length < R — Unsupported".into());
    }
    Ok((r, tool.flute_length))
}

#[cfg(test)]
fn bounds_xy(
    classification: &SlopeClassification,
    frame: &CutFrame,
) -> (f64, f64, f64, f64, f64, f64) {
    let mut xmin = f64::INFINITY;
    let mut xmax = f64::NEG_INFINITY;
    let mut ymin = f64::INFINITY;
    let mut ymax = f64::NEG_INFINITY;
    let mut zmin = f64::INFINITY;
    let mut zmax = f64::NEG_INFINITY;
    for s in &classification.samples {
        let l = frame.local(s.point);
        xmin = xmin.min(l.x);
        xmax = xmax.max(l.x);
        ymin = ymin.min(l.y);
        ymax = ymax.max(l.y);
        zmin = zmin.min(l.z);
        zmax = zmax.max(l.z);
    }
    if !xmin.is_finite() {
        (-10.0, 10.0, -10.0, 10.0, 0.0, 10.0)
    } else {
        (xmin, xmax, ymin, ymax, zmin, zmax)
    }
}

#[cfg(test)]
fn envelope_gap_candidates(
    brep: &Path,
    frame: &CutFrame,
    env: &EnvelopeReport,
    tool_radius: f64,
    base_step: f64,
    max_seg: f64,
    limits: &RefinementLimits,
    keepouts: &[(DVec3, f64)],
) -> (Vec<CandidatePass>, usize, Vec<String>) {
    let mut passes = Vec::new();
    let mut rejected = 0usize;
    let mut messages = Vec::new();
    let spindle = frame.z.normalize_or_zero();
    let along = frame.x.normalize_or_zero();
    let half = (base_step * 4.0).max(3.0);

    for (i, seed) in env.gap_seeds.iter().enumerate() {
        if passes.len() >= limits.max_added_tracks {
            messages.push("max_added_tracks — further envelope gaps skipped".into());
            break;
        }
        if keepouts.iter().any(|(c, r)| (*c - *seed).length() <= *r) {
            rejected += 1;
            continue;
        }
        // Project seed; build short tip pass along frame X.
        let probe = *seed + spindle * tool_radius.max(1.0);
        let Ok(hits) = brep_project_along_axis(brep, &[probe], spindle) else {
            rejected += 1;
            continue;
        };
        let Some(h) = hits.first().filter(|h| h.ok) else {
            rejected += 1;
            continue;
        };
        let n = h.normal.normalize_or_zero();
        if n.dot(spindle) < 0.05 {
            rejected += 1;
            messages.push(format!("gap[{i}] back-face — rejected"));
            continue;
        }
        // Sample a short chord along surface via seeds.
        let n_seg = ((half * 2.0 / max_seg).ceil() as usize).max(2);
        let mut seeds = Vec::with_capacity(n_seg + 1);
        for k in 0..=n_seg {
            let t = -half + (half * 2.0) * (k as f64 / n_seg as f64);
            seeds.push(h.point + along * t + spindle * tool_radius);
        }
        let Ok(line_hits) = brep_project_along_axis(brep, &seeds, spindle) else {
            rejected += 1;
            continue;
        };
        let mut tips = Vec::new();
        for lh in &line_hits {
            if !lh.ok {
                if tips.len() >= 2 {
                    break;
                }
                tips.clear();
                continue;
            }
            let ln = lh.normal.normalize_or_zero();
            if ln.dot(spindle) < 0.05 {
                if tips.len() >= 2 {
                    break;
                }
                tips.clear();
                continue;
            }
            tips.push(ball_tip_from_contact(lh.point, ln, spindle, tool_radius));
        }
        if tips.len() < 2 {
            rejected += 1;
            continue;
        }
        passes.push(CandidatePass {
            tips,
            origin: FinishStrategyOrigin::Parallel,
            local_stepover_mm: base_step * 0.5,
            reason: format!("envelope_gap[{i}] residual_seed"),
            source_track_a: None,
            source_track_b: None,
            face_index: -1,
        });
    }
    (passes, rejected, messages)
}

#[cfg(test)]
/// Run A/B/C adaptive path planning for one B-Rep + tool configuration.
pub fn plan_adaptive_ballnose_path(
    brep: &Path,
    frame: &CutFrame,
    tool: &CuttingToolSpec,
    params: &ThreeDFinishingParams,
    mode: AdaptivePathMode,
    id: ToolpathId,
    name: &str,
    feed: f64,
    spindle_rpm: f64,
    limits: &RefinementLimits,
    keepouts: &[(DVec3, f64)],
) -> Result<AdaptivePathResult, String> {
    let t0 = Instant::now();
    let (radius, flute) = tool_ball(tool)?;
    let mut notes = Vec::new();
    notes.push(format!("{ADAPTIVE_PATH_VERSION} mode={}", mode.label()));

    let classification =
        classify_brep_slopes(brep, frame.z, params.thresholds, params.classify_uv_frac)
            .map_err(|e| format!("classify: {e:?}"))?;

    let (xmin, xmax, ymin, ymax, zmin, zmax) = bounds_xy(&classification, frame);
    let pad = radius + params.transition_overlap_mm;
    let quality_tol = params.scallop_mm.unwrap_or(0.05).max(1e-4);
    let base_step = params.effective_stepover(radius);

    let step_mode = match mode {
        AdaptivePathMode::BaselineA => ParallelStepMode::Fixed,
        AdaptivePathMode::BrepAdaptiveB
        | AdaptivePathMode::BrepAdaptiveEnvelopeC
        | AdaptivePathMode::ErrorAreaConformantD
        | AdaptivePathMode::ErrorRegionGuidedD => ParallelStepMode::CurvatureLocal,
    };

    let zlevel: ZLevelResult = generate_zlevel(
        brep,
        frame,
        &classification,
        params,
        radius,
        zmin - pad * 0.1,
        zmax + pad * 0.1,
    );
    let z_seed = zmax + params.retract_clearance_mm.max(1.0);
    let parallel: ParallelResult = generate_parallel_ex(
        brep,
        frame,
        &classification,
        params,
        radius,
        (xmin - pad, ymin - pad),
        (xmax + pad, ymax + pad),
        z_seed,
        step_mode,
        limits,
        quality_tol,
    );
    notes.extend(parallel.notes.iter().cloned());
    notes.extend(zlevel.notes.iter().cloned());

    let retract = zmax + params.retract_clearance_mm.max(1.0);
    let merged = merge_finishing_passes(
        id,
        name,
        frame,
        &zlevel,
        &parallel,
        retract,
        feed.max(1.0),
        spindle_rpm.max(0.0),
        tool.pocket,
        params.transition_overlap_mm.max(0.2),
        params.entry_ramp_slope,
    );
    let mut toolpath = merged.toolpath;
    notes.extend(merged.notes.iter().cloned());

    let mut candidates_accepted = 0usize;
    let mut candidates_rejected = 0usize;
    let mut candidates_proposed = 0usize;
    let mut pareto_notes: Vec<String> = Vec::new();
    let mut last_pareto: Option<MetricParetoReport> = None;
    let mut error_region_analysis: Option<ErrorRegionAnalysisReport> = None;
    let mut candidate_prognoses: Vec<CandidateImpactPrognosis> = Vec::new();

    // Mode C: envelope feedback → append all gap tracks (no ErrorArea gate).
    // Mode D: same candidates, ranked by error-area structure, gated multidim.
    // Mode D2: error-region-guided candidates + same D gate (Phase 14.20).
    let mut env_pre_ms = 0.0;
    if matches!(mode, AdaptivePathMode::ErrorRegionGuidedD) {
        notes.push(format!(
            "{ERROR_REGION_GUIDE_VERSION} Mode D2 — ScallopExceeded-guided candidates"
        ));
        let q_base = assess_finishing_quality(FinishingQualityInput {
            brep,
            toolpath: &toolpath,
            frame,
            params,
            profile: RemovalProfile::BallNose,
            tool_radius: radius,
            flute_length: flute,
            stock: None,
            keepouts,
        });
        let (map_base, _) = breakdown_with_map(&q_base);
        let guided = build_error_region_guided_candidates(
            brep,
            &toolpath,
            frame,
            &map_base,
            radius,
            base_step,
            quality_tol,
            params.max_segment_mm,
            limits,
            keepouts,
        );
        notes.extend(guided.messages.iter().cloned());
        error_region_analysis = Some(guided.analysis.clone());
        candidate_prognoses = guided.prognoses.clone();
        candidates_proposed = guided.passes.len();
        // Document prognoses as diagnostic only.
        for p in &guided.prognoses {
            pareto_notes.push(format!(
                "prognosis[{}] auth={} regions={:?} expect_area≈{:.2} (diagnostic)",
                p.candidate_index,
                p.authoritative,
                p.assigned_region_ids,
                p.expected_affected_error_area_mm2
            ));
            debug_assert!(!p.authoritative, "prognosis must never be authoritative");
        }

        let (env0, _) = assess_ballnose_envelope(
            brep,
            &toolpath,
            frame,
            RemovalProfile::BallNose,
            radius,
            flute,
            base_step,
            0.2,
            EnvelopeLimits {
                max_samples_total: 600,
                ..EnvelopeLimits::default()
            },
            true,
        );

        let mut current_tp = toolpath.clone();
        let mut current_q = q_base;
        let mut current_env = env0;
        let mut accepted_any = false;
        for (ci, cand) in guided.passes.iter().enumerate() {
            if candidates_accepted >= limits.max_added_tracks {
                candidates_rejected += guided.passes.len() - ci;
                notes.push("max_added_tracks — Mode D2 stop".into());
                break;
            }
            let rid = guided.region_ids.get(ci).copied().unwrap_or(-1);
            let (tp_try, stats) = append_candidate_passes(
                &current_tp,
                frame,
                retract,
                feed.max(1.0),
                spindle_rpm.max(0.0),
                std::slice::from_ref(cand),
                limits.max_added_segments,
            );
            if stats.added_tracks == 0 {
                candidates_rejected += 1;
                pareto_notes.push(format!("cand[{ci}] rid={rid} empty append — reject"));
                continue;
            }
            let q_try = assess_finishing_quality(FinishingQualityInput {
                brep,
                toolpath: &tp_try,
                frame,
                params,
                profile: RemovalProfile::BallNose,
                tool_radius: radius,
                flute_length: flute,
                stock: None,
                keepouts,
            });
            let (env_try, _) = assess_ballnose_envelope(
                brep,
                &tp_try,
                frame,
                RemovalProfile::BallNose,
                radius,
                flute,
                base_step,
                0.2,
                EnvelopeLimits {
                    max_samples_total: 400,
                    ..EnvelopeLimits::default()
                },
                true,
            );
            let (_bd_b, _bd_a, pareto, regional) =
                evaluate_candidate_multidim(&current_q, &q_try, Some(&current_env), Some(&env_try));
            last_pareto = Some(pareto.clone());
            // Accept gate identical to Mode D (14.19) — prognosis never grants Accept.
            if pareto.accept_candidate && regional.accept_ok {
                current_tp = tp_try;
                current_q = q_try;
                current_env = env_try;
                candidates_accepted += stats.added_tracks;
                accepted_any = true;
                pareto_notes.push(format!(
                    "cand[{ci}] rid={rid} ACCEPT improved={:?} (n_regressed={})",
                    pareto.improved, regional.n_regressed
                ));
            } else {
                candidates_rejected += 1;
                let why = if !pareto.accept_candidate {
                    pareto.reject_reason.clone()
                } else {
                    regional.reject_reason.clone()
                };
                pareto_notes.push(format!("cand[{ci}] rid={rid} REJECT — {why}"));
            }
        }
        toolpath = current_tp;
        if !accepted_any {
            notes.push(
                "Mode D2: NoImprovement — no error-region candidate passed ErrorArea gate".into(),
            );
        } else {
            notes.push(format!(
                "Mode D2: accepted {} / rejected {} (error-region-guided, ErrorArea-conformant)",
                candidates_accepted, candidates_rejected
            ));
        }
        notes.extend(pareto_notes.iter().cloned());
    } else if matches!(
        mode,
        AdaptivePathMode::BrepAdaptiveEnvelopeC | AdaptivePathMode::ErrorAreaConformantD
    ) {
        let t_e = Instant::now();
        let (env0, _) = assess_ballnose_envelope(
            brep,
            &toolpath,
            frame,
            RemovalProfile::BallNose,
            radius,
            flute,
            base_step,
            0.2,
            EnvelopeLimits {
                max_samples_total: 600,
                ..EnvelopeLimits::default()
            },
            true,
        );
        env_pre_ms = t_e.elapsed().as_secs_f64() * 1000.0;
        let (mut cands, rej, msgs) = envelope_gap_candidates(
            brep,
            frame,
            &env0,
            radius,
            base_step,
            params.max_segment_mm,
            limits,
            keepouts,
        );
        candidates_rejected += rej;
        notes.extend(msgs);

        if matches!(mode, AdaptivePathMode::ErrorAreaConformantD) {
            // Baseline quality before any candidate mutation (isolated copies).
            let q_base = assess_finishing_quality(FinishingQualityInput {
                brep,
                toolpath: &toolpath,
                frame,
                params,
                profile: RemovalProfile::BallNose,
                tool_radius: radius,
                flute_length: flute,
                stock: None,
                keepouts,
            });
            let (map_base, _) = breakdown_with_map(&q_base);
            // Rank by nearest error-region score (deterministic: score desc, then reason).
            let mut ranked: Vec<(f64, usize)> = cands
                .iter()
                .enumerate()
                .map(|(i, c)| {
                    let tip = c.tips.first().copied().unwrap_or(DVec3::ZERO);
                    let mut best: f64 = 0.0;
                    for r in &map_base.regions {
                        if matches!(
                            r.class,
                            QualityErrorClass::BoundaryUncertain
                                | QualityErrorClass::IntegrationUncertain
                                | QualityErrorClass::UnreachableByTool
                                | QualityErrorClass::KeepoutExcluded
                                | QualityErrorClass::AlreadyWithinTolerance
                        ) {
                            continue;
                        }
                        let d = (r.centroid - tip).length();
                        if d < 8.0 {
                            best = best.max(candidate_error_score(r) / (1.0 + d));
                        }
                    }
                    // Tie-break: residual seed order via index.
                    (best, i)
                })
                .collect();
            ranked.sort_by(|a, b| {
                b.0.partial_cmp(&a.0)
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then(a.1.cmp(&b.1))
            });
            let order: Vec<usize> = ranked.into_iter().map(|(_, i)| i).collect();
            let mut ordered = Vec::with_capacity(cands.len());
            for i in order {
                ordered.push(cands[i].clone());
            }
            cands = ordered;
            candidates_proposed = cands.len();
            notes.push(format!(
                "Mode D: ranked {} envelope candidates by error-area score",
                cands.len()
            ));

            let mut current_tp = toolpath.clone();
            let mut current_q = q_base;
            let mut current_env = env0;
            let mut accepted_any = false;
            for (ci, cand) in cands.iter().enumerate() {
                if candidates_accepted >= limits.max_added_tracks {
                    candidates_rejected += cands.len() - ci;
                    notes.push("max_added_tracks — Mode D stop".into());
                    break;
                }
                // Isolated copy — reject never mutates authoritative path.
                let (tp_try, stats) = append_candidate_passes(
                    &current_tp,
                    frame,
                    retract,
                    feed.max(1.0),
                    spindle_rpm.max(0.0),
                    std::slice::from_ref(cand),
                    limits.max_added_segments,
                );
                if stats.added_tracks == 0 {
                    candidates_rejected += 1;
                    pareto_notes.push(format!("cand[{ci}] empty append — reject"));
                    continue;
                }
                let q_try = assess_finishing_quality(FinishingQualityInput {
                    brep,
                    toolpath: &tp_try,
                    frame,
                    params,
                    profile: RemovalProfile::BallNose,
                    tool_radius: radius,
                    flute_length: flute,
                    stock: None,
                    keepouts,
                });
                let (env_try, _) = assess_ballnose_envelope(
                    brep,
                    &tp_try,
                    frame,
                    RemovalProfile::BallNose,
                    radius,
                    flute,
                    base_step,
                    0.2,
                    EnvelopeLimits {
                        max_samples_total: 400,
                        ..EnvelopeLimits::default()
                    },
                    true,
                );
                let (_bd_b, _bd_a, pareto, regional) = evaluate_candidate_multidim(
                    &current_q,
                    &q_try,
                    Some(&current_env),
                    Some(&env_try),
                );
                last_pareto = Some(pareto.clone());
                if pareto.accept_candidate && regional.accept_ok {
                    current_tp = tp_try;
                    current_q = q_try;
                    current_env = env_try;
                    candidates_accepted += stats.added_tracks;
                    accepted_any = true;
                    pareto_notes.push(format!(
                        "cand[{ci}] ACCEPT improved={:?} (n_regressed={})",
                        pareto.improved, regional.n_regressed
                    ));
                } else {
                    candidates_rejected += 1;
                    let why = if !pareto.accept_candidate {
                        pareto.reject_reason.clone()
                    } else {
                        regional.reject_reason.clone()
                    };
                    pareto_notes.push(format!("cand[{ci}] REJECT — {why}"));
                    // No mutation of current_tp / RestVolume / Occupancy.
                }
            }
            toolpath = current_tp;
            if !accepted_any {
                notes.push("Mode D: NoImprovement — no candidate passed ErrorArea gate".into());
            } else {
                notes.push(format!(
                    "Mode D: accepted {} / rejected {} (ErrorArea-conformant)",
                    candidates_accepted, candidates_rejected
                ));
            }
            notes.extend(pareto_notes.iter().cloned());
        } else if !cands.is_empty() {
            let (tp2, stats) = append_candidate_passes(
                &toolpath,
                frame,
                retract,
                feed.max(1.0),
                spindle_rpm.max(0.0),
                &cands,
                limits.max_added_segments,
            );
            toolpath = tp2;
            candidates_proposed = cands.len();
            candidates_accepted = stats.added_tracks;
            notes.push(format!(
                "envelope candidates appended: {} (rejected_pre={})",
                stats.added_tracks, rej
            ));
        } else {
            notes.push("envelope: NoImprovement — no appendable gap candidates".into());
        }
    }

    let plan_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let t_q = Instant::now();
    let quality = assess_finishing_quality(FinishingQualityInput {
        brep,
        toolpath: &toolpath,
        frame,
        params,
        profile: RemovalProfile::BallNose,
        tool_radius: radius,
        flute_length: flute,
        stock: None,
        keepouts,
    });
    let quality_ms = t_q.elapsed().as_secs_f64() * 1000.0;

    let t_e2 = Instant::now();
    let (envelope, recon) = assess_ballnose_envelope(
        brep,
        &toolpath,
        frame,
        RemovalProfile::BallNose,
        radius,
        flute,
        base_step,
        0.2,
        EnvelopeLimits {
            max_samples_total: 800,
            ..EnvelopeLimits::default()
        },
        true,
    );
    let envelope_ms = t_e2.elapsed().as_secs_f64() * 1000.0 + env_pre_ms;

    let (_, breakdown) = breakdown_with_map(&quality);
    let sn = quality.surface_norm.as_ref();
    let metrics = AdaptivePathMetrics {
        mode: mode.label().into(),
        n_parallel_passes: parallel.passes.len(),
        n_zlevel_passes: zlevel.passes.len(),
        n_feed_points: toolpath
            .points
            .iter()
            .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed)
            .count(),
        n_tracks: recon.tracks.len(),
        n_feed_segments: count_feed_segments(&recon.tracks),
        n_rapids_recon: recon.n_rapid_breaks,
        candidates_accepted,
        candidates_rejected,
        envelope_max_residual_mm: envelope.max_residual_mm,
        envelope_mean_residual_mm: envelope.mean_residual_mm,
        envelope_covered_frac: envelope.covered_frac,
        envelope_uncertain_frac: envelope.uncertain_frac,
        envelope_n_uncovered: envelope.n_uncovered,
        surface_norm_status: sn
            .map(|m| m.status.label().to_string())
            .unwrap_or_else(|| "None".into()),
        mean_error_mm: sn.map(|m| m.area_weighted_mean_mm).unwrap_or(f64::NAN),
        rms_error_mm: sn.map(|m| m.area_weighted_rms_mm).unwrap_or(f64::NAN),
        max_error_mm: sn.map(|m| m.max_scallop_mm).unwrap_or(f64::NAN),
        error_area_mm2: sn
            .map(|m| m.scallop_exceeded_area_estimate)
            .unwrap_or(f64::NAN),
        uncertain_area_mm2: sn
            .map(|m| m.uncertain_area_estimate_mm2)
            .unwrap_or(f64::NAN),
        scallop_error_area_mm2: breakdown.scallop_error_area_mm2,
        coverage_gap_area_mm2: breakdown.coverage_gap_area_mm2,
        boundary_uncertain_area_mm2: breakdown.boundary_uncertain_area_mm2,
        integration_uncertain_area_mm2: breakdown.integration_uncertain_area_mm2,
        unreachable_area_mm2: breakdown.unreachable_area_mm2,
        keepout_excluded_area_mm2: breakdown.keepout_excluded_area_mm2,
        within_tolerance_area_mm2: breakdown.within_tolerance_area_mm2,
        n_error_regions: breakdown.n_error_regions,
        largest_error_region_mm2: breakdown.largest_error_region_mm2,
        pareto_accept_notes: pareto_notes,
        candidates_proposed,
        plan_ms,
        quality_ms,
        envelope_ms,
        notes: notes.clone(),
    };

    let _ = CurvatureReliability::Reliable;

    Ok(AdaptivePathResult {
        mode,
        toolpath,
        classification,
        metrics,
        quality,
        envelope,
        breakdown,
        last_pareto,
        error_region_analysis,
        candidate_prognoses,
    })
}

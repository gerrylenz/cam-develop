//! Phase 13.5 — multi-strategy global rest planning.
//!
//! Ranks existing StockClearing / Pocket / Contour candidates and sequences
//! preflight→commit iterations. Does **not** replace per-operation preflight.

use crate::cam::operations::OperationKind;
use crate::cam::rest_machining::candidate::{RestMachiningCandidate, RestMachiningStatus};
use crate::cam::rest_machining::classify::class_strategy_alignment_bonus;
use crate::cam::rest_machining::components::RestComponentId;
use crate::cam::rest_machining::preflight::{RestMachiningPreflightStatus, RestPreflightPackage};
use crate::scene::object_id::ToolId;
use std::collections::HashSet;

/// Configurable weights for ranking geometrically admissible candidates.
///
/// Only uses known fields (status, component volume, tool continuity). Path length /
/// time enter the score only after a real preflight (see [`ScoredRestCandidate`]).
#[derive(Debug, Clone, Copy)]
pub struct RestPlanScoreWeights {
    /// Prefer Feasible over Limited.
    pub feasible_bonus: f64,
    /// Weight on component remaining volume [mm³].
    pub volume_weight: f64,
    /// Bonus when tool matches the last committed tool (fewer changes).
    pub same_tool_bonus: f64,
    /// Soft preference for larger tool diameter (economic clearing).
    pub larger_tool_weight: f64,
    /// Soft preference among strategies (must not override safety — all are pre-gated).
    pub stock_clear_bonus: f64,
    pub pocket_bonus: f64,
    pub contour_bonus: f64,
    /// After preflight: weight on measured remaining reduction [mm³].
    pub measured_removal_weight: f64,
    /// After preflight: soft penalty per mm of measured feed length (if available).
    pub path_length_penalty: f64,
    /// After preflight: soft penalty per second of measured feed time (if available).
    pub feed_time_penalty: f64,
    /// After preflight: soft penalty per second of measured rapid time (if available).
    pub rapid_time_penalty: f64,
    /// Soft penalty when a tool change is required (economic).
    pub tool_change_penalty: f64,
    /// Bonus when strategy matches adaptive surface class preference.
    pub class_alignment_weight: f64,
}

impl Default for RestPlanScoreWeights {
    fn default() -> Self {
        Self {
            feasible_bonus: 1000.0,
            volume_weight: 1.0,
            same_tool_bonus: 500.0,
            larger_tool_weight: 10.0,
            stock_clear_bonus: 30.0,
            pocket_bonus: 20.0,
            contour_bonus: 10.0,
            measured_removal_weight: 2.0,
            path_length_penalty: 0.01,
            feed_time_penalty: 1.0,
            rapid_time_penalty: 0.2,
            tool_change_penalty: 50.0,
            class_alignment_weight: 1.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RestPlanCandidateStage {
    Recognized,
    Planable,
    PathGenerated,
    PreflightAccepted,
    Committed,
    ReDiagnosed,
    Rejected,
}

impl RestPlanCandidateStage {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Recognized => t!("rest.plan.recognized"),
            Self::Planable => t!("rest.plan.planable"),
            Self::PathGenerated => t!("rest.plan.path_generated"),
            Self::PreflightAccepted => t!("rest.plan.preflight_accepted"),
            Self::Committed => t!("rest.plan.committed"),
            Self::ReDiagnosed => t!("rest.plan.rediagnosed"),
            Self::Rejected => t!("rest.plan.rejected"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GlobalRestAbortReason {
    NoRestMaterial,
    NoValidCandidates,
    NoPreflightAccepted,
    NoMeasurableProgress,
    MaxIterations,
    SafetyReject,
    SimulationError,
    UserStopped,
    Completed,
}

impl GlobalRestAbortReason {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::NoRestMaterial => t!("rest.plan.no_rest"),
            Self::NoValidCandidates => t!("rest.plan.no_candidates"),
            Self::NoPreflightAccepted => t!("rest.plan.no_preflight"),
            Self::NoMeasurableProgress => t!("rest.plan.no_progress"),
            Self::MaxIterations => t!("rest.plan.max_iterations"),
            Self::SafetyReject => t!("rest.plan.safety_reject"),
            Self::SimulationError => t!("rest.plan.sim_error"),
            Self::UserStopped => t!("rest.plan.user_stopped"),
            Self::Completed => t!("rest.plan.completed"),
        }
    }
}

#[derive(Debug, Clone)]
pub struct ScoredRestCandidate {
    pub candidate_index: usize,
    pub component_id: RestComponentId,
    pub tool_id: Option<ToolId>,
    pub tool_name: Option<String>,
    pub strategy: Option<OperationKind>,
    pub status: RestMachiningStatus,
    pub component_volume_mm3: f64,
    pub tool_diameter_mm: Option<f64>,
    pub score: f64,
    pub stage: RestPlanCandidateStage,
    /// Only set after a real preflight — never invented.
    pub measured_removal_mm3: Option<f64>,
    pub feed_points: Option<usize>,
    pub rapid_points: Option<usize>,
    pub path_length_mm: Option<f64>,
    pub rapid_length_mm: Option<f64>,
    pub feed_time_s: Option<f64>,
    pub rapid_time_s: Option<f64>,
    pub gouge_before_mm3: Option<f64>,
    pub gouge_after_mm3: Option<f64>,
    pub preflight_status: Option<RestMachiningPreflightStatus>,
    pub reject_note: Option<String>,
    pub tool_change_from_previous: bool,
    pub surface_class: Option<crate::cam::rest_machining::classify::RestSurfaceClass>,
}

#[derive(Debug, Clone)]
pub struct GlobalRestPlanStepAudit {
    pub iteration: u32,
    pub candidate_index: usize,
    pub component_id: RestComponentId,
    pub strategy: Option<OperationKind>,
    pub tool_id: Option<ToolId>,
    pub tool_name: Option<String>,
    pub remaining_before_mm3: f64,
    pub remaining_after_mm3: Option<f64>,
    pub removed_mm3: Option<f64>,
    pub gouge_before_mm3: Option<f64>,
    pub gouge_after_mm3: Option<f64>,
    pub preflight_status: Option<RestMachiningPreflightStatus>,
    pub committed: bool,
    pub notes: String,
}

#[derive(Debug, Clone, Default)]
pub struct GlobalRestPlanAudit {
    pub starting_remaining_mm3: f64,
    pub final_remaining_mm3: Option<f64>,
    pub components_at_start: usize,
    pub candidates_generated: usize,
    pub candidates_planable: usize,
    pub iterations: u32,
    pub tool_changes: u32,
    pub steps: Vec<GlobalRestPlanStepAudit>,
    pub abort: Option<GlobalRestAbortReason>,
    pub diagnose_ms: f64,
    pub candidate_eval_ms: f64,
    pub classify_ms: f64,
    pub rank_ms: f64,
    pub preflight_ms: f64,
    pub commit_ms: f64,
    pub total_ms: f64,
    pub unreachable_components: usize,
}

#[derive(Debug, Clone, Default)]
pub struct GlobalRestPlan {
    pub weights: RestPlanScoreWeights,
    pub ranked: Vec<ScoredRestCandidate>,
    /// Ordered candidate indices for the **current** Occupancy snapshot (advisory).
    pub sequence: Vec<usize>,
    pub last_tool: Option<ToolId>,
    pub audit: GlobalRestPlanAudit,
    pub max_iterations: u32,
}

impl GlobalRestPlan {
    pub fn new(weights: RestPlanScoreWeights, max_iterations: u32) -> Self {
        Self {
            weights,
            ranked: Vec::new(),
            sequence: Vec::new(),
            last_tool: None,
            audit: GlobalRestPlanAudit::default(),
            max_iterations: max_iterations.max(1),
        }
    }
}

fn strategy_bonus(kind: Option<OperationKind>, w: &RestPlanScoreWeights) -> f64 {
    match kind {
        Some(OperationKind::StockClearing) => w.stock_clear_bonus,
        Some(OperationKind::PocketMilling) => w.pocket_bonus,
        Some(OperationKind::ContourMilling) => w.contour_bonus,
        _ => 0.0,
    }
}

fn is_planable(status: RestMachiningStatus) -> bool {
    matches!(
        status,
        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
    )
}

/// Score a candidate using only known pre-preflight fields (+ optional measured).
pub fn score_candidate(
    cand: &RestMachiningCandidate,
    component_volume_mm3: f64,
    last_tool: Option<ToolId>,
    measured: Option<&RestPreflightPackage>,
    w: &RestPlanScoreWeights,
) -> (f64, bool) {
    let mut score = 0.0;
    // Phase 13.7 — safety before economics: blocked / collision reachability never wins.
    if matches!(
        cand.reachability,
        crate::cam::rest_machining::RestReachability::ShaftCollision
            | crate::cam::rest_machining::RestReachability::HolderCollision
            | crate::cam::rest_machining::RestReachability::BlockedByWorkpiece
            | crate::cam::rest_machining::RestReachability::BlockedByRestMaterial
    ) || matches!(
        cand.collision_status,
        Some(
            crate::cam::rest_machining::CollisionStatus::ShaftCollision
                | crate::cam::rest_machining::CollisionStatus::HolderCollision
                | crate::cam::rest_machining::CollisionStatus::ToolBodyCollision
                | crate::cam::rest_machining::CollisionStatus::WorkpieceCollision
        )
    ) {
        return (f64::NEG_INFINITY, false);
    }
    if matches!(
        cand.reachability,
        crate::cam::rest_machining::RestReachability::Unknown
    ) || matches!(
        cand.collision_status,
        Some(crate::cam::rest_machining::CollisionStatus::Unknown)
    ) {
        score -= 1.0e6;
    }
    if cand.status == RestMachiningStatus::Feasible {
        score += w.feasible_bonus;
    } else if cand.status == RestMachiningStatus::Limited {
        score += w.feasible_bonus * 0.5;
    }
    score += component_volume_mm3 * w.volume_weight;
    score += strategy_bonus(cand.operation_kind, w);
    if let Some(class) = cand.surface_class {
        score +=
            class_strategy_alignment_bonus(class, cand.operation_kind) * w.class_alignment_weight;
    }
    if let Some(d) = cand.tool_diameter_mm {
        score += d * w.larger_tool_weight;
    }
    let tool_change = match (last_tool, cand.tool_id) {
        (Some(a), Some(b)) if a == b => {
            score += w.same_tool_bonus;
            false
        }
        (Some(_), Some(_)) => {
            score -= w.tool_change_penalty;
            true
        }
        (None, Some(_)) => false,
        _ => false,
    };
    if let Some(pkg) = measured {
        if pkg.preflight.status.is_accepted() {
            score += pkg.preflight.removed_remaining_mm3 * w.measured_removal_weight;
            if let Some(flen) = pkg.preflight.feed_length_mm {
                score -= flen * w.path_length_penalty;
            } else {
                // Fallback: feed points only when length unavailable (never invent mm).
                score -= (pkg.preflight.feed_points as f64) * w.path_length_penalty;
            }
            if let Some(ft) = pkg.preflight.feed_time_s {
                score -= ft * w.feed_time_penalty;
            }
            if let Some(rt) = pkg.preflight.rapid_time_s {
                score -= rt * w.rapid_time_penalty;
            }
        } else {
            // Safety rejects must never win.
            score = f64::NEG_INFINITY;
        }
    }
    (score, tool_change)
}

/// Rank planable candidates and build a tool-change-aware sequence for the current snapshot.
///
/// Safety: only Feasible/Limited enter the ranking. Gouge/Rejected never appear.
pub fn rank_and_sequence(
    candidates: &[RestMachiningCandidate],
    component_volumes: &[(RestComponentId, f64)],
    last_tool: Option<ToolId>,
    w: &RestPlanScoreWeights,
) -> (Vec<ScoredRestCandidate>, Vec<usize>) {
    let vol_of = |id: RestComponentId| -> f64 {
        component_volumes
            .iter()
            .find(|(c, _)| *c == id)
            .map(|(_, v)| *v)
            .unwrap_or(0.0)
    };

    let mut scored: Vec<ScoredRestCandidate> = Vec::new();
    for (i, c) in candidates.iter().enumerate() {
        if !is_planable(c.status) {
            continue;
        }
        let vol = vol_of(c.component_id);
        let (score, tool_change) = score_candidate(c, vol, last_tool, None, w);
        scored.push(ScoredRestCandidate {
            candidate_index: i,
            component_id: c.component_id,
            tool_id: c.tool_id,
            tool_name: c.tool_name.clone(),
            strategy: c.operation_kind,
            status: c.status,
            component_volume_mm3: vol,
            tool_diameter_mm: c.tool_diameter_mm,
            score,
            stage: RestPlanCandidateStage::Planable,
            measured_removal_mm3: None,
            feed_points: None,
            rapid_points: None,
            path_length_mm: None,
            rapid_length_mm: None,
            feed_time_s: None,
            rapid_time_s: None,
            gouge_before_mm3: None,
            gouge_after_mm3: None,
            preflight_status: None,
            reject_note: c.reject.as_ref().map(|r| r.label_de()),
            tool_change_from_previous: tool_change,
            surface_class: c.surface_class,
        });
    }
    scored.sort_by(|a, b| {
        b.score
            .partial_cmp(&a.score)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    // Tool-grouped greedy sequence: process all high-score candidates for current tool,
    // then switch. Never include the same component twice in one snapshot sequence.
    let mut sequence = Vec::new();
    let mut used_components: HashSet<u64> = HashSet::new();
    let mut remaining: Vec<ScoredRestCandidate> = scored.clone();
    let mut cur_tool = last_tool;

    while !remaining.is_empty() {
        // Prefer continuing with cur_tool if any remaining for that tool.
        let pick = if let Some(t) = cur_tool {
            remaining
                .iter()
                .position(|s| s.tool_id == Some(t))
                .or_else(|| Some(0))
        } else {
            Some(0)
        };
        let Some(pi) = pick else { break };
        let chosen = remaining.remove(pi);
        if !used_components.insert(chosen.component_id.0) {
            continue; // already scheduled another strategy for this component
        }
        cur_tool = chosen.tool_id;
        sequence.push(chosen.candidate_index);
    }

    (scored, sequence)
}

/// Pick the next live candidate index for the current Occupancy: highest score,
/// preferring `prefer_tool` when scores are within `same_tool_slack`.
pub fn select_next_candidate_index(
    scored: &[ScoredRestCandidate],
    prefer_tool: Option<ToolId>,
    same_tool_slack: f64,
    skip: &HashSet<usize>,
) -> Option<usize> {
    let mut best: Option<&ScoredRestCandidate> = None;
    for s in scored {
        if skip.contains(&s.candidate_index) {
            continue;
        }
        if !is_planable(s.status) {
            continue;
        }
        let adjusted = if prefer_tool.is_some() && s.tool_id == prefer_tool {
            s.score + same_tool_slack
        } else {
            s.score
        };
        if best
            .map(|b| {
                let b_adj = if prefer_tool.is_some() && b.tool_id == prefer_tool {
                    b.score + same_tool_slack
                } else {
                    b.score
                };
                adjusted > b_adj
            })
            .unwrap_or(true)
        {
            best = Some(s);
        }
    }
    best.map(|b| b.candidate_index)
}

/// True if preflight shows measurable Occupancy progress (remaining reduction > eps).
pub fn preflight_has_progress(pkg: &RestPreflightPackage, eps_mm3: f64) -> bool {
    pkg.preflight.status.is_accepted() && pkg.preflight.removed_remaining_mm3 > eps_mm3
}

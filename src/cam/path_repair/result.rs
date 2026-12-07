//! Phase 14.29 — PathRepairResult with full diagnostics.

use crate::cam::collision::{CollisionResult, CollisionVerdict};
use crate::cam::toolpath::Toolpath;

use super::analysis::CollisionAnalysis;
use super::candidate::PathRepairCandidate;
use super::types::{CandidateScore, RepairStrategy, RepairVerdict};

#[derive(Debug, Clone)]
pub struct PathRepairResult {
    pub verdict: RepairVerdict,
    pub strategy: Option<RepairStrategy>,
    pub original_analysis: CollisionAnalysis,
    pub original_collision_verdict: CollisionVerdict,
    pub repaired_path: Option<Toolpath>,
    pub revalidation: Option<CollisionResult>,
    pub candidates_tried: usize,
    pub candidates_validated_clear: usize,
    pub chosen_score: Option<CandidateScore>,
    pub rejected_candidates: Vec<String>,
    pub message: String,
    pub analyze_ms: f64,
    /// Original collision diagnoses — never cleared by a successful repair.
    pub preserved_original_reasons: Vec<String>,
}

impl PathRepairResult {
    pub fn repaired(
        analysis: CollisionAnalysis,
        candidate: PathRepairCandidate,
        reval: CollisionResult,
        tried: usize,
        clear_n: usize,
        rejected: Vec<String>,
        ms: f64,
    ) -> Self {
        let preserved: Vec<_> = analysis.segments.iter().map(|s| s.reason.clone()).collect();
        let orig_v = analysis.original_verdict;
        Self {
            verdict: RepairVerdict::Repaired,
            strategy: Some(candidate.strategy),
            original_analysis: analysis,
            original_collision_verdict: orig_v,
            repaired_path: Some(candidate.path),
            revalidation: Some(reval),
            candidates_tried: tried,
            candidates_validated_clear: clear_n,
            chosen_score: Some(candidate.score),
            rejected_candidates: rejected,
            message: format!(
                "Repaired: {} · Revalidierung Clear/AllowedCut",
                candidate.strategy.label_de()
            ),
            analyze_ms: ms,
            preserved_original_reasons: preserved,
        }
    }

    pub fn rejecting(
        verdict: RepairVerdict,
        analysis: CollisionAnalysis,
        message: impl Into<String>,
        tried: usize,
        rejected: Vec<String>,
        ms: f64,
    ) -> Self {
        let preserved: Vec<_> = analysis.segments.iter().map(|s| s.reason.clone()).collect();
        let orig_v = analysis.original_verdict;
        Self {
            verdict,
            strategy: None,
            original_analysis: analysis,
            original_collision_verdict: orig_v,
            repaired_path: None,
            revalidation: None,
            candidates_tried: tried,
            candidates_validated_clear: 0,
            chosen_score: None,
            rejected_candidates: rejected,
            message: message.into(),
            analyze_ms: ms,
            preserved_original_reasons: preserved,
        }
    }

    pub fn identity_clear(analysis: CollisionAnalysis, path: Toolpath, ms: f64) -> Self {
        Self {
            verdict: RepairVerdict::Repaired,
            strategy: Some(RepairStrategy::Identity),
            original_collision_verdict: analysis.original_verdict,
            original_analysis: analysis,
            repaired_path: Some(path),
            revalidation: None,
            candidates_tried: 1,
            candidates_validated_clear: 1,
            chosen_score: Some(CandidateScore::default()),
            rejected_candidates: Vec::new(),
            message: "Repaired(Identity): Bahn bereits freigegeben — keine Änderung".into(),
            analyze_ms: ms,
            preserved_original_reasons: Vec::new(),
        }
    }

    pub fn is_exportable(&self) -> bool {
        self.verdict.is_exportable() && self.repaired_path.is_some()
    }
}

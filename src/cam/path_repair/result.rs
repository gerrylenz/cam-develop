//! Phase 14.29 — PathRepairResult with full diagnostics.

use crate::cam::collision::CollisionResult;
use crate::cam::toolpath::Toolpath;

use super::analysis::CollisionAnalysis;
use super::candidate::PathRepairCandidate;
use super::types::{CandidateScore, RepairVerdict};

#[derive(Debug, Clone)]
pub struct PathRepairResult {
    pub verdict: RepairVerdict,
    pub repaired_path: Option<Toolpath>,
    pub revalidation: Option<CollisionResult>,
    pub candidates_validated_clear: usize,
    pub chosen_score: Option<CandidateScore>,
    pub message: String,
    /// Original collision diagnoses — never cleared by a successful repair.
    pub preserved_original_reasons: Vec<String>,
}

impl PathRepairResult {
    pub fn repaired(
        analysis: CollisionAnalysis,
        candidate: PathRepairCandidate,
        reval: CollisionResult,
        clear_n: usize,
    ) -> Self {
        let preserved: Vec<_> = analysis.segments.iter().map(|s| s.reason.clone()).collect();
        Self {
            verdict: RepairVerdict::Repaired,
            repaired_path: Some(candidate.path),
            revalidation: Some(reval),
            candidates_validated_clear: clear_n,
            chosen_score: Some(candidate.score),
            message: t!("repair.repaired", strategy = candidate.strategy.label_de()),
            preserved_original_reasons: preserved,
        }
    }

    pub fn rejecting(
        verdict: RepairVerdict,
        analysis: CollisionAnalysis,
        message: impl Into<String>,
    ) -> Self {
        let preserved: Vec<_> = analysis.segments.iter().map(|s| s.reason.clone()).collect();
        Self {
            verdict,
            repaired_path: None,
            revalidation: None,
            candidates_validated_clear: 0,
            chosen_score: None,
            message: message.into(),
            preserved_original_reasons: preserved,
        }
    }

    pub fn identity_clear( path: Toolpath) -> Self {
        Self {
            verdict: RepairVerdict::Repaired,
            repaired_path: Some(path),
            revalidation: None,
            candidates_validated_clear: 1,
            chosen_score: Some(CandidateScore::default()),
            message: t!("repair.identity").into(),
            preserved_original_reasons: Vec::new(),
        }
    }

    pub fn is_exportable(&self) -> bool {
        self.verdict.is_exportable() && self.repaired_path.is_some()
    }
}

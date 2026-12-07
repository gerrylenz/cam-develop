//! Phase 14.30 — StrategyReplanResult.

use crate::cam::collision::{CollisionResult, CollisionVerdict};
use crate::cam::toolpath::Toolpath;

use super::candidate::StrategyReplanCandidate;
use super::region::FeedCollisionRegion;
use super::types::{CoverageReport, ReplanScore, ReplanStrategyKind, ReplanVerdict};

#[derive(Debug, Clone)]
pub struct StrategyReplanResult {
    pub verdict: ReplanVerdict,
    pub strategy: Option<ReplanStrategyKind>,
    pub region: Option<FeedCollisionRegion>,
    pub original_collision_verdict: CollisionVerdict,
    pub replanned_path: Option<Toolpath>,
    pub revalidation: Option<CollisionResult>,
    pub coverage: Option<CoverageReport>,
    pub score: Option<ReplanScore>,
    pub candidates_tried: usize,
    pub candidates_validated: usize,
    pub rejected: Vec<String>,
    pub preserved_collision_reasons: Vec<String>,
    pub message: String,
    pub analyze_ms: f64,
}

impl StrategyReplanResult {
    pub fn is_exportable(&self) -> bool {
        self.verdict.is_exportable()
            && self.replanned_path.is_some()
            && self.coverage.map(|c| c.is_complete(1e-6)).unwrap_or(false)
    }

    pub fn rejecting(
        verdict: ReplanVerdict,
        orig: CollisionVerdict,
        region: Option<FeedCollisionRegion>,
        reasons: Vec<String>,
        message: impl Into<String>,
        tried: usize,
        rejected: Vec<String>,
        ms: f64,
    ) -> Self {
        Self {
            verdict,
            strategy: None,
            region,
            original_collision_verdict: orig,
            replanned_path: None,
            revalidation: None,
            coverage: None,
            score: None,
            candidates_tried: tried,
            candidates_validated: 0,
            rejected,
            preserved_collision_reasons: reasons,
            message: message.into(),
            analyze_ms: ms,
        }
    }

    pub fn from_candidate(
        verdict: ReplanVerdict,
        orig: CollisionVerdict,
        region: Option<FeedCollisionRegion>,
        cand: StrategyReplanCandidate,
        reval: CollisionResult,
        reasons: Vec<String>,
        tried: usize,
        validated: usize,
        rejected: Vec<String>,
        ms: f64,
    ) -> Self {
        let msg = match verdict {
            ReplanVerdict::Replanned => format!(
                "Replanned: {} · coverage={:.3} · reval={}",
                cand.strategy.label_de(),
                cand.coverage.ratio,
                reval.verdict.label_de()
            ),
            ReplanVerdict::PartiallyReplanned => t!(
                "replan.msg.partial",
                strategy = cand.strategy.label_de(),
                coverage = format!("{:.3}", cand.coverage.ratio),
                rest = format!("{:.3}", cand.coverage.residual_feed_mm)
            ),
            other => format!("{}: {}", other.label_de(), cand.strategy.label_de()),
        };
        Self {
            verdict,
            strategy: Some(cand.strategy),
            region,
            original_collision_verdict: orig,
            coverage: Some(cand.coverage),
            score: Some(cand.score),
            replanned_path: Some(cand.path),
            revalidation: Some(reval),
            candidates_tried: tried,
            candidates_validated: validated,
            rejected,
            preserved_collision_reasons: reasons,
            message: msg,
            analyze_ms: ms,
        }
    }
}

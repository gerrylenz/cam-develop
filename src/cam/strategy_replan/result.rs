//! Phase 14.30 — StrategyReplanResult.

use crate::cam::collision::CollisionResult;
use crate::cam::toolpath::Toolpath;

use super::candidate::StrategyReplanCandidate;
use super::region::FeedCollisionRegion;
use super::types::{CoverageReport, ReplanStrategyKind, ReplanVerdict};

#[derive(Debug, Clone)]
pub struct StrategyReplanResult {
    pub verdict: ReplanVerdict,
    pub strategy: Option<ReplanStrategyKind>,
    pub region: Option<FeedCollisionRegion>,
    pub replanned_path: Option<Toolpath>,
    pub revalidation: Option<CollisionResult>,
    pub coverage: Option<CoverageReport>,
    pub preserved_collision_reasons: Vec<String>,
    pub message: String,
}

impl StrategyReplanResult {
    pub fn is_exportable(&self) -> bool {
        self.verdict.is_exportable()
            && self.replanned_path.is_some()
            && self.coverage.map(|c| c.is_complete(1e-6)).unwrap_or(false)
    }

    pub fn rejecting(
        verdict: ReplanVerdict,
        region: Option<FeedCollisionRegion>,
        reasons: Vec<String>,
        message: impl Into<String>,
    ) -> Self {
        Self {
            verdict,
            strategy: None,
            region,
            replanned_path: None,
            revalidation: None,
            coverage: None,
            preserved_collision_reasons: reasons,
            message: message.into(),
        }
    }

    pub fn from_candidate(
        verdict: ReplanVerdict,
        region: Option<FeedCollisionRegion>,
        cand: StrategyReplanCandidate,
        reval: CollisionResult,
        reasons: Vec<String>,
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
            coverage: Some(cand.coverage),
            replanned_path: Some(cand.path),
            revalidation: Some(reval),
            preserved_collision_reasons: reasons,
            message: msg,
        }
    }
}

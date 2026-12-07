//! Phase 14.29 — repair verdicts and strategy labels (fail-closed).

use crate::cam::collision::{AssemblyPart, CollisionPartnerKind, CollisionVerdict, MotionContext};
use glam::DVec3;

/// Outcome of a path-repair attempt.
///
/// **Export / CAM freigabe only for [`RepairVerdict::Repaired`].**
/// [`RepairVerdict::PartiallyRepaired`] is diagnostic only.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RepairVerdict {
    Repaired,
    PartiallyRepaired,
    Unrepairable,
    Uncertain,
    Unsupported,
}

impl RepairVerdict {
    /// Only fully repaired paths may be treated as collision-cleared for export.
    pub fn is_exportable(self) -> bool {
        matches!(self, Self::Repaired)
    }

    pub fn is_rejecting(self) -> bool {
        !matches!(self, Self::Repaired)
    }
}

/// Which repair strategy produced a candidate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RepairStrategy {
    /// Path already Clear / AllowedCut — identity.
    Identity,
    /// Raise → lateral → descend around an obstacle (air move).
    SafeRetractGoAround,
    /// Alternative approach: retract, relocate, re-plunge as Rapid then Feed.
    AlternativeApproach,
    /// Replace a single colliding air/link segment with a validated detour.
    LocalLinkCorrection,
    /// Split path at collision into two validated sub-paths joined by air moves.
    PocketRegionSplit,
    /// Exit, relocate, re-enter remaining work (air only in MVP).
    Reentry,
}

impl RepairStrategy {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Identity => t!("repair.strategy.identity"),
            Self::SafeRetractGoAround => t!("repair.strategy.go_around"),
            Self::AlternativeApproach => t!("repair.strategy.alt_approach"),
            Self::LocalLinkCorrection => t!("repair.strategy.link_correction"),
            Self::PocketRegionSplit => t!("repair.strategy.split"),
            Self::Reentry => t!("repair.strategy.reentry"),
        }
    }
}

/// One colliding segment extracted from a 14.28 CollisionResult.
#[derive(Debug, Clone)]
pub struct CollisionSegmentInfo {
    pub segment_index: usize,
    pub position_mm: Option<DVec3>,
    pub partner: CollisionPartnerKind,
    pub partner_name: String,
    pub tool_part: AssemblyPart,
    pub motion: MotionContext,
    pub original_verdict: CollisionVerdict,
    pub reason: String,
}

/// Soft ranking metrics — applied **only** among already validated Clear candidates.
#[derive(Debug, Clone, Copy, Default)]
pub struct CandidateScore {
    pub extra_length_mm: f64,
    pub extra_retracts: u32,
    pub changed_segments: u32,
}

impl CandidateScore {
    /// Lower is better (among validated candidates).
    pub fn rank_key(self) -> (u32, i64, u32) {
        (
            self.extra_retracts,
            (self.extra_length_mm * 1000.0).round() as i64,
            self.changed_segments,
        )
    }
}

/// Repair budget — exceeding → Uncertain / Unrepairable, never weaker checks.
#[derive(Debug, Clone, Copy)]
pub struct RepairBudget {
    pub max_candidates: usize,
    pub max_detour_height_mm: f64,
    pub max_lateral_offsets: usize,
}

impl Default for RepairBudget {
    fn default() -> Self {
        Self {
            max_candidates: 8,
            max_detour_height_mm: 200.0,
            max_lateral_offsets: 6,
        }
    }
}

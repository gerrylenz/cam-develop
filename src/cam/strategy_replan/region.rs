//! Phase 14.30 — FeedCollisionRegion from 14.28 collision analysis.

use crate::cam::collision::{CollisionPartnerKind, CollisionVerdict};
use crate::cam::path_repair::CollisionAnalysis;
use crate::cam::toolpath::{MotionType, Toolpath};

use super::types::RegionEndpoints;

#[derive(Debug, Clone)]
pub struct FeedCollisionRegion {
    pub segment_index: usize,
    pub endpoints: RegionEndpoints,
    pub partner: CollisionPartnerKind,
    pub original_verdict: CollisionVerdict,
    /// Feed length [mm] of original path inside this region (coverage denominator).
    pub original_feed_mm: f64,
}

impl FeedCollisionRegion {
    /// Build from first rejecting hit. Single-segment → Exact; multi-span expand → Conservative.
    pub fn from_analysis(analysis: &CollisionAnalysis, path: &Toolpath) -> Option<Self> {
        let hit = analysis.first_collision_segment()?;
        let seg = hit.segment_index;
        if seg + 1 >= path.points.len() {
            return None;
        }
        let entry = path.points[seg].position;
        let exit = path.points[seg + 1].position;
        let feed_mm = if matches!(path.points[seg + 1].motion, MotionType::Feed) {
            (exit - entry).length()
        } else {
            // Rapid collision — not a feed replan region
            0.0
        };
        // Exact if we have a positional hit on this segment; else conservative.
        Some(Self {
            segment_index: seg,
            endpoints: RegionEndpoints {
                entry_mm: entry,
                exit_mm: exit,
            },
            partner: hit.partner,
            original_verdict: hit.original_verdict,
            original_feed_mm: feed_mm,
        })
    }

    pub fn is_feed_collision(&self) -> bool {
        self.original_feed_mm > 1e-9
            && matches!(
                self.original_verdict,
                CollisionVerdict::Collision
                    | CollisionVerdict::Uncertain
                    | CollisionVerdict::Unsupported
            )
    }
}

/// Sum Feed edge lengths on a toolpath.
pub fn path_feed_length_mm(path: &Toolpath) -> f64 {
    path.points
        .windows(2)
        .filter(|w| matches!(w[1].motion, MotionType::Feed))
        .map(|w| (w[1].position - w[0].position).length())
        .sum()
}

pub fn path_total_length_mm(path: &Toolpath) -> f64 {
    path.points
        .windows(2)
        .map(|w| (w[1].position - w[0].position).length())
        .sum()
}

//! Phase 14.29 — CollisionAnalysis from authoritative 14.28 CollisionResult.

use crate::cam::collision::{CollisionResult, CollisionVerdict, MotionContext};
use crate::cam::toolpath::{MotionType, Toolpath};

use super::types::CollisionSegmentInfo;

#[derive(Debug, Clone)]
pub struct CollisionAnalysis {
    pub original_verdict: CollisionVerdict,
    pub segments: Vec<CollisionSegmentInfo>,
    pub message: String,
    pub checked_samples: usize,
}

impl CollisionAnalysis {
    pub fn from_collision_result(result: &CollisionResult, path: &Toolpath) -> Self {
        let mut segments = Vec::new();
        for hit in &result.hits {
            if matches!(
                hit.verdict,
                CollisionVerdict::Clear | CollisionVerdict::AllowedCut
            ) {
                continue;
            }
            let seg_i = hit.segment_index.unwrap_or(0);
            let motion = if seg_i + 1 < path.points.len() {
                match path.points[seg_i + 1].motion {
                    MotionType::Rapid => MotionContext::Rapid,
                    MotionType::Feed => {
                        // Z-dominant feed ≈ plunge-like for repair routing.
                        let a = path.points[seg_i].position;
                        let b = path.points[seg_i + 1].position;
                        let d = b - a;
                        if d.z.abs() > d.x.abs().max(d.y.abs()) * 2.0 && d.z < 0.0 {
                            MotionContext::Plunge
                        } else {
                            MotionContext::Feed
                        }
                    }
                }
            } else {
                hit.pose
                    .map(|_| result.motion)
                    .unwrap_or(MotionContext::Unknown)
            };
            segments.push(CollisionSegmentInfo {
                segment_index: seg_i,
                position_mm: hit.position_mm,
                partner: hit.partner,
                partner_name: hit.partner_name.clone(),
                tool_part: hit.tool_part,
                motion,
                original_verdict: hit.verdict,
                reason: hit.reason.clone(),
            });
        }
        // Rejecting path-level verdict without positional hits (Unsupported etc.)
        if segments.is_empty() && result.verdict.is_rejecting() {
            segments.push(CollisionSegmentInfo {
                segment_index: 0,
                position_mm: None,
                partner: crate::cam::collision::CollisionPartnerKind::Unknown,
                partner_name: t!("collision.partner_path").into(),
                tool_part: crate::cam::collision::AssemblyPart::Unknown,
                motion: result.motion,
                original_verdict: result.verdict,
                reason: result.message.clone(),
            });
        }
        Self {
            original_verdict: result.verdict,
            segments,
            message: result.message.clone(),
            checked_samples: result.checked_samples,
        }
    }

    pub fn first_collision_segment(&self) -> Option<&CollisionSegmentInfo> {
        self.segments.iter().find(|s| {
            matches!(
                s.original_verdict,
                CollisionVerdict::Collision
                    | CollisionVerdict::Uncertain
                    | CollisionVerdict::Unsupported
            )
        })
    }
}

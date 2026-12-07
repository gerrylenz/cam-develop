//! Phase 14.30 — Pocket replan (honest partial / fail-closed).
//!
//! No AABB “fully machined” claim. Split keeps prefix/suffix Feed and marks
//! the skipped colliding feed as residual → PartiallyReplanned at best.

use crate::cam::path_repair::RepairStrategyKind;
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::scene::object_id::ToolpathId;
use glam::DVec3;

use super::candidate::StrategyReplanCandidate;
use super::contour::candidate_contour_split_skip;
use super::region::{FeedCollisionRegion, path_total_length_mm};
use super::request::StrategyReplanRequest;
use super::types::{CoverageReport, ReplanScore, ReplanStrategyKind};

fn clone_pt(p: &ToolpathPoint, pos: DVec3, motion: MotionType) -> ToolpathPoint {
    let mut q = p.clone();
    q.position = pos;
    q.motion = motion;
    q
}

/// Pocket split: same geometric split as contour skip, labeled PocketSplitPartial.
pub fn generate_pocket_candidates(
    req: &StrategyReplanRequest,
    region: &FeedCollisionRegion,
) -> Vec<StrategyReplanCandidate> {
    if !matches!(
        req.strategy,
        RepairStrategyKind::Pocket | RepairStrategyKind::Unknown
    ) {
        return Vec::new();
    }
    let mut out = Vec::new();
    // Reuse skip bridge but relabel — coverage residual stays honest.
    if let Some(mut c) = candidate_contour_split_skip(req, region) {
        c.strategy = ReplanStrategyKind::PocketSplitPartial;
        c.notes.push(
            "Pocket: Teilbahn mit Luftbrücke — übersprungener Feed = Rest, nicht abgedeckt".into(),
        );
        out.push(c);
    }
    // Optional: keep only prefix until collision (truncate) — residual rest of path feed
    let path = &req.original;
    let seg = region.segment_index;
    if seg >= 1 && seg + 1 < path.points.len() {
        let mut pts: Vec<_> = path.points[..=seg].to_vec();
        // Safe retract up
        let p = pts.last().unwrap().position;
        let mut z = p.z + 20.0;
        for s in &req.geometry.solids {
            if s.geometry_valid {
                z = z.max(s.aabb.max.z + 2.0);
            }
        }
        let up = DVec3::new(p.x, p.y, z);
        pts.push(clone_pt(pts.last().unwrap(), up, MotionType::Rapid));
        let new_path = Toolpath::new(
            ToolpathId(path.id.0.wrapping_add(3300)),
            format!("{}·pocket-prefix", path.name),
            pts,
        );
        // Covered: feed before collision; residual: region + everything after
        let covered = path
            .points
            .windows(2)
            .take(seg)
            .filter(|w| matches!(w[1].motion, MotionType::Feed))
            .map(|w| (w[1].position - w[0].position).length())
            .sum::<f64>();
        let total_feed = crate::cam::strategy_replan::region::path_feed_length_mm(path);
        let coverage = CoverageReport::from_lengths(total_feed, covered);
        let extra = (path_total_length_mm(&new_path) - path_total_length_mm(path))
            .abs()
            .max(0.0);
        out.push(StrategyReplanCandidate {
            strategy: ReplanStrategyKind::PocketSplitPartial,
            path: new_path,
            coverage,
            score: ReplanScore {
                residual_feed_mm: coverage.residual_feed_mm,
                extra_length_mm: extra,
                extra_retracts: 1,
                changed_segments: 1,
            },
            notes: vec![
                "Pocket Prefix-only: Rest der Bahn bewusst nicht als bearbeitet ausgewiesen".into(),
            ],
            residual_region_mm: coverage.residual_feed_mm,
        });
    }
    out.truncate(req.budget.max_candidates);
    out
}

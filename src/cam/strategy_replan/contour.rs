//! Phase 14.30 — MVP Contour feed replan candidates.
//!
//! Strategies:
//! - ContourReverse: reverse point order (Feed preserved) — full coverage if Clear
//! - ContourFeedDetour: replace colliding Feed with Feed polyline that clears
//!   the obstacle AABB laterally (same Z), coverage complete if detour replaces feed
//! - ContourSplitSkipFeed: keep prefix/suffix Feed, skip colliding Feed → residual

use crate::cam::collision::CollisionGeometry;
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::scene::object_id::ToolpathId;
use glam::DVec3;

use super::candidate::StrategyReplanCandidate;
use super::region::{FeedCollisionRegion, path_feed_length_mm, path_total_length_mm};
use super::request::StrategyReplanRequest;
use super::types::{CoverageReport, ReplanScore, ReplanStrategyKind};

fn clone_pt(p: &ToolpathPoint, pos: DVec3, motion: MotionType) -> ToolpathPoint {
    let mut q = p.clone();
    q.position = pos;
    q.motion = motion;
    q
}

fn tip_clears_solids(tip: DVec3, radius: f64, geom: &CollisionGeometry) -> bool {
    for s in &geom.solids {
        if !s.geometry_valid {
            continue;
        }
        let bb = &s.aabb;
        let expanded = (bb.min - DVec3::splat(radius), bb.max + DVec3::splat(radius));
        if tip.x >= expanded.0.x
            && tip.x <= expanded.1.x
            && tip.y >= expanded.0.y
            && tip.y <= expanded.1.y
            && tip.z >= expanded.0.z
            && tip.z <= expanded.1.z
        {
            return false;
        }
    }
    true
}

/// Reverse entire path — alternative contour direction.
pub fn candidate_contour_reverse(
    req: &StrategyReplanRequest,
    region: &FeedCollisionRegion,
) -> Option<StrategyReplanCandidate> {
    if req.original.points.len() < 2 {
        return None;
    }
    let mut pts: Vec<ToolpathPoint> = req.original.points.iter().rev().cloned().collect();
    // First point motion is irrelevant; subsequent edges keep Feed/Rapid of the
    // *destination* in reverse: map from original edge motion.
    for i in 1..pts.len() {
        let orig_i = req.original.points.len() - 1 - i;
        // Edge into pts[i] corresponds to original edge orig_i+1 → orig_i, motion of orig point orig_i
        // Use motion of the point that was the start of the reverse edge in original:
        let motion = req.original.points[orig_i + 1].motion;
        pts[i].motion = motion;
    }
    let path = Toolpath::new(
        ToolpathId(req.original.id.0.wrapping_add(3001)),
        format!("{}·rev", req.original.name),
        pts,
    );
    let orig_feed = path_feed_length_mm(&req.original);
    let new_feed = path_feed_length_mm(&path);
    // Reverse preserves feed length → complete coverage when revalidation passes.
    let coverage = CoverageReport::from_lengths(orig_feed, new_feed.min(orig_feed));
    let extra = (path_total_length_mm(&path) - path_total_length_mm(&req.original)).abs();
    let _ = region;
    Some(StrategyReplanCandidate {
        strategy: ReplanStrategyKind::ContourReverse,
        path,
        coverage,
        score: ReplanScore {
            residual_feed_mm: coverage.residual_feed_mm,
            extra_length_mm: extra,
            extra_retracts: 0,
            changed_segments: req.original.points.len().saturating_sub(1) as u32,
        },
        notes: vec!["Contour Richtungsumkehr".into()],
        residual_region_mm: coverage.residual_feed_mm,
    })
}

/// Feed detour: go around obstacle in XY at same Z with Feed motions (not Rapid).
pub fn candidate_contour_feed_detour(
    req: &StrategyReplanRequest,
    region: &FeedCollisionRegion,
) -> Option<StrategyReplanCandidate> {
    let path = &req.original;
    let seg = region.segment_index;
    if seg + 1 >= path.points.len() {
        return None;
    }
    if !matches!(path.points[seg + 1].motion, MotionType::Feed) {
        return None;
    }
    let p0 = path.points[seg].position;
    let p1 = path.points[seg + 1].position;
    let axis = req.axis;
    let side = if axis.x.abs() < 0.9 {
        axis.cross(DVec3::X).normalize_or_zero()
    } else {
        axis.cross(DVec3::Y).normalize_or_zero()
    };
    let r = req.assembly.flute_radius_mm + req.tolerances.contact_pad_mm() + 2.0;
    // Try several lateral offsets; build Feed polyline p0 → m0 → m1 → p1
    let step = (region.endpoints.exit_mm - region.endpoints.entry_mm)
        .length()
        .max(req.assembly.diameter_mm)
        .max(5.0);
    let mut best: Option<StrategyReplanCandidate> = None;
    for sign in [1.0_f64, -1.0] {
        for k in 1..=3 {
            let off = side * (step * 0.5 * k as f64 * sign);
            let m0 = p0 + off;
            let m1 = p1 + off;
            if !tip_clears_solids(m0, r, &req.geometry) || !tip_clears_solids(m1, r, &req.geometry)
            {
                continue;
            }
            // Mid of detour must also clear
            let mid = (m0 + m1) * 0.5;
            if !tip_clears_solids(mid, r, &req.geometry) {
                continue;
            }
            let mut pts = Vec::new();
            for i in 0..=seg {
                pts.push(path.points[i].clone());
            }
            let t = &path.points[seg];
            pts.push(clone_pt(t, m0, MotionType::Feed));
            pts.push(clone_pt(t, m1, MotionType::Feed));
            pts.push(clone_pt(&path.points[seg + 1], p1, MotionType::Feed));
            for i in (seg + 2)..path.points.len() {
                pts.push(path.points[i].clone());
            }
            let new_path = Toolpath::new(
                ToolpathId(path.id.0.wrapping_add(3100 + k as u64)),
                format!("{}·detour", path.name),
                pts,
            );
            // Detour replaces colliding feed with feed → coverage complete for region length
            let coverage =
                CoverageReport::from_lengths(region.original_feed_mm, region.original_feed_mm);
            let extra = (path_total_length_mm(&new_path) - path_total_length_mm(path)).max(0.0);
            let cand = StrategyReplanCandidate {
                strategy: ReplanStrategyKind::ContourFeedDetour,
                path: new_path,
                coverage,
                score: ReplanScore {
                    residual_feed_mm: 0.0,
                    extra_length_mm: extra,
                    extra_retracts: 0,
                    changed_segments: 1,
                },
                notes: vec![format!("Feed-Detour offset k={k} sign={sign}")],
                residual_region_mm: 0.0,
            };
            if best
                .as_ref()
                .map(|b| cand.score.rank_key() < b.score.rank_key())
                .unwrap_or(true)
            {
                best = Some(cand);
            }
        }
    }
    best
}

/// Skip colliding feed: prefix + Rapid bridge + suffix. Residual = skipped feed.
/// This is Partial by definition — never exportable as full Replanned.
pub fn candidate_contour_split_skip(
    req: &StrategyReplanRequest,
    region: &FeedCollisionRegion,
) -> Option<StrategyReplanCandidate> {
    let path = &req.original;
    let seg = region.segment_index;
    if seg + 1 >= path.points.len() || seg == 0 {
        return None;
    }
    let p0 = path.points[seg].position;
    let p1 = path.points[seg + 1].position;
    // Raise along axis for air bridge (14.29-style) — counts as NOT coverage
    let clear_z = {
        let mut z = p0.dot(req.axis).max(p1.dot(req.axis));
        for s in &req.geometry.solids {
            if s.geometry_valid {
                z = z.max(s.aabb.max.z) + 2.0;
            }
        }
        z
    };
    let raise0 = p0 + req.axis * (clear_z - p0.dot(req.axis)).max(2.0);
    let raise1 = p1 + req.axis * (clear_z - p1.dot(req.axis)).max(2.0);
    let mut pts = Vec::new();
    for i in 0..=seg {
        pts.push(path.points[i].clone());
    }
    let t = &path.points[seg];
    pts.push(clone_pt(t, raise0, MotionType::Rapid));
    pts.push(clone_pt(t, raise1, MotionType::Rapid));
    pts.push(clone_pt(&path.points[seg + 1], p1, MotionType::Rapid));
    for i in (seg + 2)..path.points.len() {
        pts.push(path.points[i].clone());
    }
    let new_path = Toolpath::new(
        ToolpathId(path.id.0.wrapping_add(3200)),
        format!("{}·skip", path.name),
        pts,
    );
    // Skipped feed → residual = full region feed
    let coverage = CoverageReport::from_lengths(region.original_feed_mm, 0.0);
    let extra = (path_total_length_mm(&new_path) - path_total_length_mm(path)).max(0.0);
    Some(StrategyReplanCandidate {
        strategy: ReplanStrategyKind::ContourSplitSkipFeed,
        path: new_path,
        coverage,
        score: ReplanScore {
            residual_feed_mm: coverage.residual_feed_mm,
            extra_length_mm: extra,
            extra_retracts: 1,
            changed_segments: 1,
        },
        notes: vec!["Split/Skip: kollidierender Feed entfernt — Restbereich ausgewiesen".into()],
        residual_region_mm: coverage.residual_feed_mm,
    })
}

pub fn generate_contour_candidates(
    req: &StrategyReplanRequest,
    region: &FeedCollisionRegion,
) -> Vec<StrategyReplanCandidate> {
    let mut out = Vec::new();
    if let Some(c) = candidate_contour_reverse(req, region) {
        out.push(c);
    }
    if let Some(c) = candidate_contour_feed_detour(req, region) {
        out.push(c);
    }
    if let Some(c) = candidate_contour_split_skip(req, region) {
        out.push(c);
    }
    out.truncate(req.budget.max_candidates);
    out
}

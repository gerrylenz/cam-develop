//! Phase 14.2 — geometric tool-track reconstruction (quality-only identity).

use crate::cam::cut_frame::CutFrame;
use crate::cam::toolpath::{FinishStrategyOrigin, MotionType, Toolpath};
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Quality-internal track identity — not ToolpathId / export identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct TrackId(pub u64);

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolTrack {
    pub id: TrackId,
    pub origin: FinishStrategyOrigin,
    /// Indices into `Toolpath.points` (Feed only).
    pub point_indices: Vec<usize>,
    pub tips: Vec<DVec3>,
    pub spindle: DVec3,
    pub length_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TrackReconstruction {
    pub tracks: Vec<ToolTrack>,
    pub n_feed_points: usize,
    pub n_rapid_breaks: usize,
    pub n_origin_breaks: usize,
    pub n_gap_breaks: usize,
    pub messages: Vec<String>,
}

/// Max tip-to-tip gap still considered continuous within one track (× tool radius).
pub fn continuity_gap_mm(tool_radius: f64, max_segment_mm: f64) -> f64 {
    (tool_radius * 4.0).max(max_segment_mm * 2.5).max(2.0)
}

fn origin_at(tp: &Toolpath, idx: usize) -> Option<FinishStrategyOrigin> {
    if tp.segment_origins.is_empty() {
        return Some(FinishStrategyOrigin::Parallel);
    }
    tp.segment_origins
        .iter()
        .find(|s| idx >= s.start_index && idx < s.end_index)
        .map(|s| s.origin)
}

/// Reconstruct continuous Feed tracks. Rapids never belong to a track.
pub fn reconstruct_tracks(
    tp: &Toolpath,
    frame: &CutFrame,
    tool_radius: f64,
    max_segment_mm: f64,
) -> TrackReconstruction {
    let spindle = frame.z.normalize_or_zero();
    let gap_lim = continuity_gap_mm(tool_radius, max_segment_mm);
    let mut tracks = Vec::new();
    let mut messages = Vec::new();
    let mut n_feed = 0usize;
    let mut n_rapid_breaks = 0usize;
    let mut n_origin_breaks = 0usize;
    let mut n_gap_breaks = 0usize;
    let mut next_id = 1u64;

    let mut cur_origin: Option<FinishStrategyOrigin> = None;
    let mut cur_idxs: Vec<usize> = Vec::new();
    let mut cur_tips: Vec<DVec3> = Vec::new();

    let flush = |origin: FinishStrategyOrigin,
                 idxs: &mut Vec<usize>,
                 tips: &mut Vec<DVec3>,
                 tracks: &mut Vec<ToolTrack>,
                 next_id: &mut u64| {
        if tips.len() < 2 {
            idxs.clear();
            tips.clear();
            return;
        }
        let mut len = 0.0;
        for w in tips.windows(2) {
            len += (w[1] - w[0]).length();
        }
        tracks.push(ToolTrack {
            id: TrackId(*next_id),
            origin,
            point_indices: std::mem::take(idxs),
            tips: std::mem::take(tips),
            spindle,
            length_mm: len,
        });
        *next_id += 1;
    };

    for (i, p) in tp.points.iter().enumerate() {
        // M66: entry ramps / straight entry feeds (role Plunge) are not
        // finishing tracks — they break a track like a rapid.
        if p.motion != MotionType::Feed || p.role == crate::cam::toolpath::MoveRole::Plunge {
            if cur_origin.is_some() {
                n_rapid_breaks += 1;
                if let Some(o) = cur_origin.take() {
                    flush(o, &mut cur_idxs, &mut cur_tips, &mut tracks, &mut next_id);
                }
            }
            continue;
        }
        n_feed += 1;
        let Some(origin) = origin_at(tp, i) else {
            // Unprovenanced feed → own track fragment, then break continuity.
            if let Some(o) = cur_origin.take() {
                flush(o, &mut cur_idxs, &mut cur_tips, &mut tracks, &mut next_id);
            }
            messages.push(format!(
                "Feed-Punkt {i} ohne segment_origins — eigene Spurfragmente"
            ));
            continue;
        };

        if let Some(prev) = cur_origin {
            if prev != origin {
                n_origin_breaks += 1;
                flush(
                    prev,
                    &mut cur_idxs,
                    &mut cur_tips,
                    &mut tracks,
                    &mut next_id,
                );
                cur_origin = Some(origin);
            } else if let Some(last) = cur_tips.last() {
                if (*last - p.position).length() > gap_lim {
                    n_gap_breaks += 1;
                    flush(
                        prev,
                        &mut cur_idxs,
                        &mut cur_tips,
                        &mut tracks,
                        &mut next_id,
                    );
                    cur_origin = Some(origin);
                }
            }
        } else {
            cur_origin = Some(origin);
        }

        cur_idxs.push(i);
        cur_tips.push(p.position);
    }
    if let Some(o) = cur_origin.take() {
        flush(o, &mut cur_idxs, &mut cur_tips, &mut tracks, &mut next_id);
    }

    if tracks.is_empty() {
        messages.push("keine zusammenhängenden Feed-Spuren rekonstruiert".into());
    }

    TrackReconstruction {
        tracks,
        n_feed_points: n_feed,
        n_rapid_breaks,
        n_origin_breaks,
        n_gap_breaks,
        messages,
    }
}

/// Sample tips along a track at approximately `ds` spacing (includes endpoints).
pub fn sample_track_tips(track: &ToolTrack, ds: f64) -> Vec<DVec3> {
    if track.tips.is_empty() {
        return Vec::new();
    }
    if track.tips.len() == 1 || ds <= 1e-9 {
        return track.tips.clone();
    }
    let mut out = vec![track.tips[0]];
    let mut acc = 0.0;
    for w in track.tips.windows(2) {
        let seg = w[1] - w[0];
        let len = seg.length();
        if len < 1e-12 {
            continue;
        }
        let dir = seg / len;
        let mut t = ds - acc;
        while t < len - 1e-9 {
            out.push(w[0] + dir * t);
            t += ds;
        }
        acc = (acc + len) % ds;
    }
    let last = *track.tips.last().unwrap();
    if out
        .last()
        .map(|p| (*p - last).length() > 1e-6)
        .unwrap_or(true)
    {
        out.push(last);
    }
    out
}

/// Closest point on segment `a→b` to `p`. Returns `(point, t∈[0,1], distance)`.
pub fn closest_on_segment(p: DVec3, a: DVec3, b: DVec3) -> (DVec3, f64, f64) {
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 < 1e-18 {
        let d = (p - a).length();
        return (a, 0.0, d);
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    let q = a + ab * t;
    (q, t, (p - q).length())
}

/// Nearest tip on track to a world point (exact polyline vertices + continuous segments).
pub fn nearest_tip_on_track(track: &ToolTrack, p: DVec3) -> DVec3 {
    let mut best = track.tips.first().copied().unwrap_or(p);
    let mut best_d = (best - p).length_squared();
    for tip in &track.tips {
        let d = (*tip - p).length_squared();
        if d < best_d {
            best_d = d;
            best = *tip;
        }
    }
    for w in track.tips.windows(2) {
        let (q, _, d) = closest_on_segment(p, w[0], w[1]);
        let d2 = d * d;
        if d2 < best_d {
            best_d = d2;
            best = q;
        }
    }
    best
}

/// Phase 14.17 — minimum distance from surface point `p` to the BallNose **center**
/// trajectory of one track (`C = tip + R · spindle`). Zero-length segments skipped.
///
/// Returns `(closest_center, d_min)`. Empty track → `(p, +∞)`.
pub fn min_dist_to_ball_center_path(
    track: &ToolTrack,
    p: DVec3,
    spindle: DVec3,
    radius: f64,
) -> (DVec3, f64) {
    let s = spindle.normalize_or_zero();
    if track.tips.is_empty() || !(radius.is_finite() && radius > 0.0) || s.length_squared() < 1e-12
    {
        return (p, f64::INFINITY);
    }
    let mut best_c = track.tips[0] + s * radius;
    let mut best_d = (p - best_c).length();
    if track.tips.len() == 1 {
        return (best_c, best_d);
    }
    for w in track.tips.windows(2) {
        let c0 = w[0] + s * radius;
        let c1 = w[1] + s * radius;
        let (c, _, d) = closest_on_segment(p, c0, c1);
        if d < best_d {
            best_d = d;
            best_c = c;
        }
    }
    (best_c, best_d)
}

/// Phase 14.17 — min center distance across all feed tracks (Rapids never present).
pub fn min_dist_to_all_ball_centers(
    tracks: &[ToolTrack],
    p: DVec3,
    spindle: DVec3,
    radius: f64,
) -> (DVec3, f64, Option<TrackId>) {
    let mut best_c = p;
    let mut best_d = f64::INFINITY;
    let mut best_id = None;
    for t in tracks {
        let (c, d) = min_dist_to_ball_center_path(t, p, spindle, radius);
        if d < best_d {
            best_d = d;
            best_c = c;
            best_id = Some(t.id);
        }
    }
    (best_c, best_d, best_id)
}

/// Count continuous feed segments (tip windows with length > ε).
pub fn count_feed_segments(tracks: &[ToolTrack]) -> usize {
    let mut n = 0usize;
    for t in tracks {
        for w in t.tips.windows(2) {
            if (w[1] - w[0]).length_squared() > 1e-18 {
                n += 1;
            }
        }
    }
    n
}

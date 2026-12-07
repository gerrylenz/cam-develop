//! Quantitative validation of ThreeD_Finishing paths (Phase 14.0).

use super::classify::{SlopeClass, SlopeClassification};
use super::merge::MergedFinishingPath;
use super::params::ThreeDFinishingParams;
use crate::cam::toolpath::FinishStrategyOrigin;
use crate::cam::toolpath::MotionType;
use glam::DVec3;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FinishingValidation {
    pub ok: bool,
    pub stepover_max_mm: f64,
    pub stepover_limit_mm: f64,
    pub chord_max_mm: f64,
    pub chord_limit_mm: f64,
    pub coverage_steep_pct: f64,
    pub coverage_shallow_pct: f64,
    pub inaccessible_pct: f64,
    pub duplicate_runs: usize,
    pub unlinked_feed_jumps: usize,
    pub scallop_theory_mm: Option<f64>,
    pub messages: Vec<String>,
}

fn feed_spans(path: &MergedFinishingPath) -> Vec<(usize, usize, FinishStrategyOrigin)> {
    let mut spans = Vec::new();
    for o in &path.origins {
        let pts = &path.toolpath.points[o.start_index..o.end_index.min(path.toolpath.points.len())];
        let mut i = 0;
        while i < pts.len() {
            if pts[i].motion != MotionType::Feed {
                i += 1;
                continue;
            }
            let start = o.start_index + i;
            while i < pts.len() && pts[i].motion == MotionType::Feed {
                i += 1;
            }
            let end = o.start_index + i;
            if end > start + 1 {
                spans.push((start, end, o.origin));
            }
        }
    }
    spans
}

fn max_chord_in_span(points: &[crate::cam::toolpath::ToolpathPoint], a: usize, b: usize) -> f64 {
    let mut m = 0.0_f64;
    for w in points[a..b].windows(2) {
        if w[0].motion == MotionType::Feed && w[1].motion == MotionType::Feed {
            m = m.max((w[1].position - w[0].position).length());
        }
    }
    m
}

fn lateral_spacing(passes: &[(DVec3, DVec3)], dir: DVec3) -> f64 {
    // Approximate consecutive pass midpoints projected on perpendicular in XY of dir.
    if passes.len() < 2 {
        return 0.0;
    }
    let d = DVec3::new(dir.x, dir.y, 0.0).normalize_or_zero();
    let perp = DVec3::new(-d.y, d.x, 0.0);
    let mut coords: Vec<f64> = passes
        .iter()
        .map(|(a, b)| {
            let mid = (*a + *b) * 0.5;
            mid.x * perp.x + mid.y * perp.y
        })
        .collect();
    coords.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut max_gap = 0.0_f64;
    for w in coords.windows(2) {
        max_gap = max_gap.max((w[1] - w[0]).abs());
    }
    max_gap
}

/// Validate merged path against CAM parameters and classification coverage.
pub fn validate_finishing(
    path: &MergedFinishingPath,
    classification: &SlopeClassification,
    params: &ThreeDFinishingParams,
    tool_radius: f64,
    parallel_mids: &[(DVec3, DVec3)],
) -> FinishingValidation {
    let mut messages = Vec::new();
    let step_limit = params.effective_stepover(tool_radius) * 2.0;
    let chord_limit = params.max_segment_mm.max(params.chord_tol_mm) * 2.5;

    let spans = feed_spans(path);
    let mut chord_max = 0.0_f64;
    for (a, b, _) in &spans {
        chord_max = chord_max.max(max_chord_in_span(&path.toolpath.points, *a, *b));
    }

    let stepover_max = lateral_spacing(parallel_mids, params.parallel_dir_local);

    // Coverage: fraction of classified samples with a nearby feed point.
    // Tips are BallNose-offset from contact samples → allow ~2R neighbourhood.
    let cover_r = (tool_radius * 2.0 + params.transition_overlap_mm).max(1.0);
    let cover_r2 = cover_r * cover_r;
    let mut steep_tot = 0usize;
    let mut steep_hit = 0usize;
    let mut shallow_tot = 0usize;
    let mut shallow_hit = 0usize;
    let mut unclass = 0usize;
    let feed_pts: Vec<DVec3> = path
        .toolpath
        .points
        .iter()
        .filter(|p| p.motion == MotionType::Feed)
        .map(|p| p.position)
        .collect();

    // Only samples facing the spindle (n·s > 0) are 3-axis machinable candidates.
    // Back-faces / underside count as intentionally inaccessible, not coverage failure.
    let spindle = classification.spindle.normalize_or_zero();
    let mut inaccessible_n = 0usize;
    for s in &classification.samples {
        let facing = s.normal.normalize_or_zero().dot(spindle) > 0.05;
        if !facing {
            inaccessible_n += 1;
            continue;
        }
        match s.class {
            SlopeClass::Steep | SlopeClass::Transition => {
                steep_tot += 1;
                if feed_pts
                    .iter()
                    .any(|p| (*p - s.point).length_squared() <= cover_r2)
                {
                    steep_hit += 1;
                }
            }
            SlopeClass::Shallow => {
                shallow_tot += 1;
                if feed_pts
                    .iter()
                    .any(|p| (*p - s.point).length_squared() <= cover_r2)
                {
                    shallow_hit += 1;
                }
            }
            SlopeClass::Unclassified => unclass += 1,
        }
    }
    if inaccessible_n > 0 {
        messages.push(t!("finish3d.validate.inaccessible", n = inaccessible_n));
    }
    let coverage_steep = if steep_tot > 0 {
        100.0 * steep_hit as f64 / steep_tot as f64
    } else {
        100.0
    };
    let coverage_shallow = if shallow_tot > 0 {
        100.0 * shallow_hit as f64 / shallow_tot as f64
    } else {
        100.0
    };
    let inaccessible = if classification.samples.is_empty() {
        0.0
    } else {
        100.0 * (unclass + inaccessible_n) as f64 / classification.samples.len() as f64
    };

    // Illegal feed jumps: large Feed without Rapid between distant points.
    let mut unlinked = 0usize;
    for w in path.toolpath.points.windows(2) {
        if w[0].motion == MotionType::Feed
            && w[1].motion == MotionType::Feed
            && (w[1].position - w[0].position).length() > params.max_segment_mm * 8.0
        {
            unlinked += 1;
        }
    }

    let scallop = params.scallop_mm.or_else(|| {
        let a = params.effective_stepover(tool_radius);
        let r = tool_radius;
        if a * 0.5 >= r {
            None
        } else {
            Some(r - (r * r - (a * 0.5).powi(2)).sqrt())
        }
    });

    let mut ok = true;
    if stepover_max > step_limit + 1e-6 && !parallel_mids.is_empty() {
        ok = false;
        messages.push(t!(
            "finish3d.validate.stepover",
            stepover = format!("{stepover_max:.3}"),
            limit = format!("{step_limit:.3}")
        ));
    }
    if chord_max > chord_limit + 1e-6 {
        ok = false;
        messages.push(t!(
            "finish3d.validate.chord",
            chord = format!("{chord_max:.3}"),
            limit = format!("{chord_limit:.3}")
        ));
    }
    // Discrete Z-steps / parallel pitch leave intentional gaps at UV sample sites;
    // require ≥60% of spindle-facing samples within the tool neighbourhood.
    if coverage_steep < 60.0 && steep_tot > 4 {
        ok = false;
        messages.push(t!("finish3d.validate.steep", pct = format!("{coverage_steep:.1}")));
    }
    if coverage_shallow < 60.0 && shallow_tot > 4 {
        ok = false;
        messages.push(t!("finish3d.validate.shallow", pct = format!("{coverage_shallow:.1}")));
    }
    if unlinked > 0 {
        ok = false;
        messages.push(t!("finish3d.validate.unlinked", n = unlinked));
    }
    if path
        .toolpath
        .points
        .iter()
        .all(|p| p.motion != MotionType::Feed)
    {
        ok = false;
        messages.push(t!("finish3d.validate.no_feed").into());
    }

    FinishingValidation {
        ok,
        stepover_max_mm: stepover_max,
        stepover_limit_mm: step_limit,
        chord_max_mm: chord_max,
        chord_limit_mm: chord_limit,
        coverage_steep_pct: coverage_steep,
        coverage_shallow_pct: coverage_shallow,
        inaccessible_pct: inaccessible,
        duplicate_runs: 0,
        unlinked_feed_jumps: unlinked,
        scallop_theory_mm: scallop,
        messages,
    }
}

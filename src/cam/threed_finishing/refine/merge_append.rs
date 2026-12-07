//! Append refinement passes onto a toolpath clone (transactional).

use super::candidate::CandidatePass;
use crate::cam::cut_frame::CutFrame;
use crate::cam::toolpath::{
    FinishStrategyOrigin, MotionType, SegmentOrigin, SpindleState, Toolpath, ToolpathPoint,
};
use glam::DVec3;

#[derive(Debug, Clone)]
pub struct AppendStats {
    pub added_tracks: usize,
    pub added_feed_segments: usize,
    pub added_feed_length_mm: f64,
}

/// Append candidate tip runs with Rapid retracts — never Feed across large gaps.
pub fn append_candidate_passes(
    base: &Toolpath,
    frame: &CutFrame,
    retract_z_local: f64,
    feed: f64,
    spindle_rpm: f64,
    passes: &[CandidatePass],
    max_added_segments: usize,
) -> (Toolpath, AppendStats) {
    let mut tp = base.clone();
    let mut added_tracks = 0usize;
    let mut added_segs = 0usize;
    let mut added_len = 0.0;
    let tool_number = tp.points.first().and_then(|p| p.tool_number);

    for pass in passes {
        if pass.tips.len() < 2 {
            continue;
        }
        if added_segs >= max_added_segments {
            break;
        }
        let origin = pass.origin;
        let origin_start = tp.points.len();

        // Retract / transit / approach
        rapid_clear_to(
            &mut tp,
            frame,
            retract_z_local,
            pass.tips[0],
            origin,
            spindle_rpm,
            tool_number,
        );

        // Plunge
        push_pt(
            &mut tp,
            pass.tips[0],
            MotionType::Rapid,
            spindle_rpm,
            None,
            tool_number,
        );

        let max_feed = 2.5_f64;
        for w in pass.tips.windows(2) {
            if added_segs >= max_added_segments {
                break;
            }
            let a = w[0];
            let b = w[1];
            let len = (b - a).length();
            if len > max_feed * 3.0 {
                rapid_clear_to(
                    &mut tp,
                    frame,
                    retract_z_local,
                    b,
                    origin,
                    spindle_rpm,
                    tool_number,
                );
                push_pt(
                    &mut tp,
                    b,
                    MotionType::Rapid,
                    spindle_rpm,
                    None,
                    tool_number,
                );
                continue;
            }
            let n = ((len / max_feed).ceil() as usize).max(1);
            for i in 1..=n {
                let t = i as f64 / n as f64;
                let p = a + (b - a) * t;
                push_pt(
                    &mut tp,
                    p,
                    MotionType::Feed,
                    spindle_rpm,
                    Some(feed),
                    tool_number,
                );
                added_segs += 1;
                added_len += len / n as f64;
            }
        }

        if tp.points.len() > origin_start {
            tp.segment_origins.push(SegmentOrigin {
                start_index: origin_start,
                end_index: tp.points.len(),
                origin,
            });
            added_tracks += 1;
        }
    }

    // Final retract
    if let Some(last) = tp.points.last().map(|p| p.position) {
        let ll = frame.local(last);
        if ll.z < retract_z_local - 1e-6 {
            let up = frame.world(DVec3::new(ll.x, ll.y, retract_z_local));
            let origin = tp
                .segment_origins
                .last()
                .map(|o| o.origin)
                .unwrap_or(FinishStrategyOrigin::Parallel);
            let start = tp.points.len();
            push_pt(
                &mut tp,
                up,
                MotionType::Rapid,
                spindle_rpm,
                None,
                tool_number,
            );
            tp.segment_origins.push(SegmentOrigin {
                start_index: start,
                end_index: tp.points.len(),
                origin,
            });
        }
    }

    (
        tp,
        AppendStats {
            added_tracks,
            added_feed_segments: added_segs,
            added_feed_length_mm: added_len,
        },
    )
}

fn push_pt(
    tp: &mut Toolpath,
    pos: DVec3,
    motion: MotionType,
    spindle_rpm: f64,
    feed: Option<f64>,
    tool_number: Option<u32>,
) {
    if let Some(last) = tp.points.last() {
        if (last.position - pos).length() < 1e-6 && last.motion == motion {
            return;
        }
    }
    let mut pt = ToolpathPoint::xyz(pos, motion)
        .with_spindle(SpindleState::Cw)
        .with_tool(tool_number);
    if motion == MotionType::Feed {
        pt = pt.with_rates(feed, Some(spindle_rpm));
    } else {
        pt = pt.with_rates(None, Some(spindle_rpm));
    }
    tp.points.push(pt);
}

fn rapid_clear_to(
    tp: &mut Toolpath,
    frame: &CutFrame,
    retract_z: f64,
    tip: DVec3,
    _origin: FinishStrategyOrigin,
    spindle_rpm: f64,
    tool_number: Option<u32>,
) {
    let local = frame.local(tip);
    if let Some(last) = tp.points.last().map(|p| p.position) {
        let ll = frame.local(last);
        if ll.z < retract_z - 1e-6 {
            let up = frame.world(DVec3::new(ll.x, ll.y, retract_z));
            push_pt(tp, up, MotionType::Rapid, spindle_rpm, None, tool_number);
        }
        let transit = frame.world(DVec3::new(local.x, local.y, retract_z));
        push_pt(
            tp,
            transit,
            MotionType::Rapid,
            spindle_rpm,
            None,
            tool_number,
        );
    } else {
        let start = frame.world(DVec3::new(local.x, local.y, retract_z));
        push_pt(tp, start, MotionType::Rapid, spindle_rpm, None, tool_number);
    }
}

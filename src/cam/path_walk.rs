//! Lengths and times along a toolpath, summed up once instead of anew in
//! every frame of the playback (a relief's path has over 200 000 points and
//! the player asks for the tool's place several times a frame).
//!
//! For the display while playing only: the checks walk the path themselves.

use crate::cam::playback::{ToolPose, pose_on_segment, sample_at_progress};
use crate::cam::toolpath::{DEFAULT_RAPID_RATE, ProgramStop, Toolpath};
use std::cell::RefCell;
use std::rc::Rc;

/// Shorter paths are walked directly.
const WORTH_KEEPING_POINTS: usize = 2_000;
/// Paths kept at a time (the ones on show).
const KEPT: usize = 8;

/// The sums along one path.
pub struct PathWalk {
    mark: u64,
    /// Length from the start to each point [mm].
    len: Vec<f64>,
    /// Programmed time from the start to each point [s].
    secs: Vec<f64>,
    total: f64,
    /// Points with a program stop.
    stops: Vec<usize>,
    /// Any point names its tool.
    tools: bool,
}

thread_local! {
    static WALKS: RefCell<Vec<Rc<PathWalk>>> = const { RefCell::new(Vec::new()) };
}

/// Marks the state of a path without reading all of it: its size, where it
/// lies and a few dozen of its points.
fn mark(tp: &Toolpath) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    let n = tp.points.len();
    (tp.id.0, n, tp.points.as_ptr() as usize).hash(&mut h);
    for p in tp.points.iter().step_by((n / 64).max(1)).chain(tp.points.last()) {
        for v in [p.position.x, p.position.y, p.position.z, p.feed_rate.unwrap_or(-1.0)] {
            v.to_bits().hash(&mut h);
        }
        std::mem::discriminant(&p.motion).hash(&mut h);
        std::mem::discriminant(&p.program_stop).hash(&mut h);
    }
    h.finish()
}

impl PathWalk {
    fn new(tp: &Toolpath, mark: u64) -> Self {
        let n = tp.points.len();
        let (mut len, mut secs) = (Vec::with_capacity(n), Vec::with_capacity(n));
        let (mut l, mut s) = (0.0, 0.0);
        len.push(l);
        secs.push(s);
        for w in tp.points.windows(2) {
            let seg = (w[1].position - w[0].position).length();
            l += seg;
            if seg >= 1e-12 {
                s += seg / Toolpath::segment_rate(&w[1], DEFAULT_RAPID_RATE).0 * 60.0;
            }
            len.push(l);
            secs.push(s);
        }
        Self { mark, len, secs, total: tp.total_length(), stops: tp.program_stop_indices(), tools: tp.points.iter().any(|p| p.tool_number.is_some()) }
    }

    /// The sums of `tp`, kept until it changes; `None` for a short path.
    pub fn of(tp: &Toolpath) -> Option<Rc<Self>> {
        if tp.points.len() < WORTH_KEEPING_POINTS {
            return None;
        }
        let m = mark(tp);
        WALKS.with_borrow_mut(|all| {
            if let Some(i) = all.iter().position(|w| w.mark == m) {
                let w = all.remove(i);
                all.push(w.clone());
                return Some(w);
            }
            if all.len() >= KEPT {
                all.remove(0);
            }
            let w = Rc::new(Self::new(tp, m));
            all.push(w.clone());
            Some(w)
        })
    }

    /// First segment that reaches `target` [mm] (by its start point).
    fn segment_at(&self, target: f64) -> usize {
        self.len[1..].partition_point(|l| *l < target).min(self.len.len() - 2)
    }

    /// Where a walk to the length share `from` may begin: the segment, the
    /// length before it and the whole length.
    pub fn start_at(&self, from: f64) -> (usize, f64, f64) {
        let k = self.segment_at(from.clamp(0.0, 1.0) * self.total.max(1e-12));
        (k, self.len[k], self.total)
    }
}

/// [`Toolpath::total_length`].
pub fn total_length(tp: &Toolpath) -> f64 {
    PathWalk::of(tp).map_or_else(|| tp.total_length(), |w| w.total)
}

/// [`sample_at_progress`].
pub fn sample(tp: &Toolpath, progress: f64) -> Option<ToolPose> {
    let Some(w) = PathWalk::of(tp).filter(|w| w.total >= 1e-12) else {
        return sample_at_progress(tp, progress);
    };
    let target = progress.clamp(0.0, 1.0) * w.total;
    let i = w.segment_at(target);
    Some(pose_on_segment(tp, i, target - w.len[i]))
}

/// [`Toolpath::progress_at_point`].
pub fn progress_at_point(tp: &Toolpath, index: usize) -> f64 {
    match PathWalk::of(tp).filter(|w| w.total >= 1e-12) {
        Some(w) => (w.len[index.min(w.len.len() - 1)] / w.total).clamp(0.0, 1.0),
        None => tp.progress_at_point(index),
    }
}

/// [`Toolpath::next_program_stop_after`].
pub fn next_program_stop_after(tp: &Toolpath, after: usize) -> Option<usize> {
    match PathWalk::of(tp) {
        Some(w) => w.stops.get(w.stops.partition_point(|s| *s <= after)).copied().filter(|s| tp.points[*s].program_stop != ProgramStop::None),
        None => tp.next_program_stop_after(after),
    }
}

/// Whether the path has program stops.
pub fn has_program_stops(tp: &Toolpath) -> bool {
    PathWalk::of(tp).map_or_else(|| !tp.program_stop_indices().is_empty(), |w| !w.stops.is_empty())
}

/// Whether the path has tool changes ([`Toolpath::tool_change_indices`]).
pub fn names_tools(tp: &Toolpath) -> bool {
    PathWalk::of(tp).map_or_else(|| !tp.tool_change_indices().is_empty(), |w| w.tools)
}

/// Programmed time [s] up to `progress` and of the whole path, at the
/// default rapid rate.
pub fn times(tp: &Toolpath, progress: f64) -> (f64, f64) {
    let Some(w) = PathWalk::of(tp).filter(|w| w.total >= 1e-12) else {
        return (tp.programmed_time_to_progress(progress, DEFAULT_RAPID_RATE), tp.estimate_cycle_time(DEFAULT_RAPID_RATE).seconds);
    };
    let target = progress.clamp(0.0, 1.0) * w.total;
    let i = w.segment_at(target);
    let seg = w.len[i + 1] - w.len[i];
    let t = if seg < 1e-12 { 1.0 } else { ((target - w.len[i]) / seg).clamp(0.0, 1.0) };
    (w.secs[i] + (w.secs[i + 1] - w.secs[i]) * t, w.secs[w.secs.len() - 1])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::toolpath::{MotionType, ToolpathPoint};
    use crate::scene::object_id::ToolpathId;
    use glam::dvec3;

    fn long_path() -> Toolpath {
        let points = (0..5_000)
            .map(|i| {
                let a = i as f64 * 0.037;
                let k = if i % 97 == 0 { i.max(1) - 1 } else { i } as f64; // some points twice
                let m = if i % 50 < 3 { MotionType::Rapid } else { MotionType::Feed };
                let mut p = ToolpathPoint::xyz(dvec3(k * 0.1, 20.0 * a.sin(), -a.cos()), m).with_rates(Some(200.0 + (i % 7) as f64 * 50.0), Some(9_000.0));
                if i % 1_700 == 1_699 {
                    p.program_stop = ProgramStop::Mandatory;
                }
                p
            })
            .collect();
        Toolpath::new(ToolpathId(77), "long", points)
    }

    /// The kept sums say the same as a walk over the whole path.
    #[test]
    fn the_sums_say_the_same_as_the_walk() {
        let mut tp = long_path();
        for round in 0..2 {
            assert_eq!(total_length(&tp), tp.total_length());
            assert!(has_program_stops(&tp) && !names_tools(&tp));
            for k in 0..=1_000 {
                let p = k as f64 / 1_000.0;
                assert_eq!(sample(&tp, p), sample_at_progress(&tp, p), "{round} {p}");
                let (at, all) = times(&tp, p);
                assert!((at - tp.programmed_time_to_progress(p, DEFAULT_RAPID_RATE)).abs() < 1e-6);
                assert!((all - tp.estimate_cycle_time(DEFAULT_RAPID_RATE).seconds).abs() < 1e-6);
            }
            for i in (0..5_100).step_by(13) {
                assert_eq!(progress_at_point(&tp, i), tp.progress_at_point(i));
                assert_eq!(next_program_stop_after(&tp, i), tp.next_program_stop_after(i));
            }
            // Changed in place: summed up anew.
            for p in &mut tp.points {
                p.position *= 1.5;
                p.feed_rate = Some(123.0);
            }
        }
    }
}

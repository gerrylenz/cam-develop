//! Toolpath playback — sample pose along polyline by arc-length progress.

use crate::cam::toolpath::{
    CoolantState, DEFAULT_FEED_RATE, DEFAULT_RAPID_RATE, MotionType, ProgramStop, SpindleState,
    Toolpath, ToolpathPoint,
};
use glam::DVec3;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToolPose {
    pub position: DVec3,
    /// Approximate tool axis (tip → shank). Default +Z for Phase 8.
    pub axis: DVec3,
    pub motion: MotionType,
    /// Index of the segment being traversed (end point index).
    pub segment_index: usize,
    /// Modal feed F [units/min] at the active segment end (Phase 33).
    pub feed_rate: Option<f64>,
    /// Modal spindle S [rpm] at the active segment end (Phase 33).
    pub spindle_rpm: Option<f64>,
    /// Modal tool number T at the active segment end (Phase 35).
    pub tool_number: Option<u32>,
    /// Modal spindle M3/M4/M5 (Phase 38).
    pub spindle: SpindleState,
    /// Modal coolant M7/M8/M9 (Phase 39).
    pub coolant: CoolantState,
    /// Program stop at this segment end (Phase 42).
    pub program_stop: ProgramStop,
    /// Angle of the rotary axis [deg] on a 4-axis simultaneous path.
    pub rotary_deg: Option<f64>,
}

/// Tool axis at `angle` of a simultaneous path; +Z on every other path.
fn axis_at(path: &Toolpath, angle: Option<f64>) -> DVec3 {
    match (angle, path.rotary.as_ref()) {
        (Some(a), Some(w)) => w.tool_axis_at(a),
        _ => DVec3::Z,
    }
}

impl ToolPose {
    fn from_point(path: &Toolpath, pt: &ToolpathPoint, segment_index: usize) -> Self {
        Self {
            position: pt.position,
            axis: axis_at(path, pt.rotary_deg),
            rotary_deg: pt.rotary_deg,
            motion: pt.motion,
            segment_index,
            feed_rate: pt.feed_rate,
            spindle_rpm: pt.spindle_rpm,
            tool_number: pt.tool_number,
            spindle: pt.spindle,
            coolant: pt.coolant,
            program_stop: pt.program_stop,
        }
    }
}

#[derive(Debug, Clone)]
pub struct ToolpathPlayback {
    /// Arc-length progress in \[0, 1\].
    pub progress: f64,
    pub playing: bool,
    /// Model units per second along the polyline (when not using feed time).
    pub speed: f64,
    pub loop_playback: bool,
    /// Advance using programmed F / rapid rates (Phase 34).
    pub use_feed_time: bool,
    /// Multiplier on programmed time (1.0 = real-time).
    pub time_scale: f64,
    /// Pause when reaching an M0 point (Phase 42).
    pub pause_on_m0: bool,
    /// Also pause on M1 optional stops.
    pub pause_on_m1: bool,
    /// Set when a tick reached the end of the path (playback stopped there);
    /// the session then starts the next operation. Cleared by the caller.
    pub reached_end: bool,
}

impl Default for ToolpathPlayback {
    fn default() -> Self {
        Self {
            progress: 0.0,
            playing: false,
            speed: 50.0,
            loop_playback: true,
            use_feed_time: false,
            time_scale: 10.0,
            pause_on_m0: true,
            pause_on_m1: false,
            reached_end: false,
        }
    }
}

impl ToolpathPlayback {
    pub fn reset(&mut self) {
        self.progress = 0.0;
        self.playing = false;
    }

    /// Start or resume play. If already at the end, wrap to the start.
    pub fn play(&mut self) {
        if self.progress >= 1.0 - 1e-9 {
            self.progress = 0.0;
        }
        self.playing = true;
    }

    /// Advance playback by `dt` seconds (wall clock).
    pub fn tick(&mut self, path: &Toolpath, dt: f64) {
        if !self.playing || path.segment_count() == 0 {
            return;
        }
        let total = path.total_length().max(1e-9);
        let before = self.progress;
        let delta = if self.use_feed_time {
            let rate = segment_rate_at_progress(path, self.progress);
            let units_per_sec = (rate / 60.0) * self.time_scale.max(1e-6);
            (units_per_sec * dt) / total
        } else {
            (self.speed.max(0.0) * dt) / total
        };
        let after = before + delta;

        // Stop at the first M0/M1 crossed in this step.
        if self.pause_on_m0 || self.pause_on_m1 {
            if let Some(pose_before) = sample_at_progress(path, before) {
                let start_idx = pose_before.segment_index;
                if let Some(stop_idx) = path.next_program_stop_after(start_idx.saturating_sub(1)) {
                    let stop = path.points[stop_idx].program_stop;
                    let should = match stop {
                        ProgramStop::Mandatory => self.pause_on_m0,
                        ProgramStop::Optional => self.pause_on_m1,
                        ProgramStop::None => false,
                    };
                    if should {
                        let stop_prog = path.progress_at_point(stop_idx);
                        if stop_prog > before + 1e-9 && stop_prog <= after + 1e-9 {
                            self.progress = stop_prog;
                            self.playing = false;
                            return;
                        }
                    }
                }
            }
        }

        self.progress = after;
        if self.progress >= 1.0 {
            // End of this operation's path: stop here; the session starts the
            // next operation (or, with `loop_playback`, the first again after
            // the last).
            self.progress = 1.0;
            self.playing = false;
            self.reached_end = true;
        }
    }

    pub fn sample(&self, path: &Toolpath) -> Option<ToolPose> {
        sample_at_progress(path, self.progress)
    }
}

/// Programmed travel rate [units/min] for the segment at `progress`.
pub fn segment_rate_at_progress(path: &Toolpath, progress: f64) -> f64 {
    let pose = match sample_at_progress(path, progress) {
        Some(p) => p,
        None => return DEFAULT_FEED_RATE,
    };
    match pose.motion {
        MotionType::Rapid => DEFAULT_RAPID_RATE,
        MotionType::Feed => pose
            .feed_rate
            .filter(|f| *f > 1e-9)
            .unwrap_or(DEFAULT_FEED_RATE),
    }
}

pub fn sample_at_progress(path: &Toolpath, progress: f64) -> Option<ToolPose> {
    let pts = &path.points;
    if pts.is_empty() {
        return None;
    }
    if pts.len() == 1 {
        return Some(ToolPose::from_point(path, &pts[0], 0));
    }

    let total = path.total_length();
    if total < 1e-12 {
        let last = pts.last()?;
        return Some(ToolPose::from_point(path, last, pts.len() - 1));
    }

    let target = progress.clamp(0.0, 1.0) * total;
    let mut walked = 0.0;
    for i in 0..pts.len() - 1 {
        let a = &pts[i];
        let b = &pts[i + 1];
        let seg = (b.position - a.position).length();
        if walked + seg >= target || i + 1 == pts.len() - 1 {
            let t = if seg < 1e-12 {
                0.0
            } else {
                ((target - walked) / seg).clamp(0.0, 1.0)
            };
            let position = a.position + (b.position - a.position) * t;
            let rotary_deg = match (a.rotary_deg, b.rotary_deg) {
                (Some(p), Some(q)) => Some(p + (q - p) * t),
                (p, q) => q.or(p),
            };
            return Some(ToolPose {
                position,
                axis: axis_at(path, rotary_deg),
                rotary_deg,
                motion: b.motion,
                segment_index: i + 1,
                feed_rate: b.feed_rate,
                spindle_rpm: b.spindle_rpm,
                tool_number: b.tool_number,
                spindle: b.spindle,
                coolant: b.coolant,
                program_stop: b.program_stop,
            });
        }
        walked += seg;
    }

    let last: &ToolpathPoint = pts.last()?;
    Some(ToolPose::from_point(path, last, pts.len() - 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;
    use crate::cam::toolpath::Toolpath;
    use crate::scene::object_id::ToolpathId;

    fn path_l() -> Toolpath {
        Toolpath::new(
            ToolpathId(1),
            "L",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(10.0, 0.0, 0.0), MotionType::Feed)
                    .with_rates(Some(300.0), Some(2000.0)),
                ToolpathPoint::xyz(dvec3(10.0, 10.0, 0.0), MotionType::Feed)
                    .with_rates(Some(300.0), Some(2000.0)),
            ],
        )
    }

    /// 4-axis simultaneous: angle and tool axis turn between the points.
    #[test]
    fn samples_the_rotary_angle() {
        let w = crate::cam::wrap::WrapAxis::new(DVec3::ZERO, DVec3::X, DVec3::Z).unwrap();
        let mut p = path_l();
        p.points.truncate(2);
        p.points[0].rotary_deg = Some(0.0);
        p.points[1].rotary_deg = Some(90.0);
        p.rotary = Some(w.clone());
        let pose = sample_at_progress(&p, 0.5).unwrap();
        assert_eq!(pose.rotary_deg, Some(45.0));
        assert!(pose.axis.abs_diff_eq(w.tool_axis_at(45.0), 1e-12));
        assert!((pose.axis.z - 0.5_f64.sqrt()).abs() < 1e-12);
        assert_eq!(sample_at_progress(&path_l(), 0.5).unwrap().rotary_deg, None);
    }

    #[test]
    fn samples_midpoint() {
        let p = path_l();
        // total length 20; progress 0.25 → 5 along first segment
        let pose = sample_at_progress(&p, 0.25).unwrap();
        assert!((pose.position.x - 5.0).abs() < 1e-6);
        assert_eq!(pose.motion, MotionType::Feed);
        assert_eq!(pose.feed_rate, Some(300.0));
        assert_eq!(pose.spindle_rpm, Some(2000.0));
    }

    #[test]
    fn tick_advances() {
        let p = path_l();
        let mut pb = ToolpathPlayback {
            playing: true,
            speed: 20.0, // 20 units/s, length 20 → 1s full
            ..Default::default()
        };
        pb.tick(&p, 0.25);
        assert!((pb.progress - 0.25).abs() < 1e-6);
    }

    /// At the end of the path playback stops there and reports it (the
    /// session goes on with the next operation) — also with loop on.
    #[test]
    fn end_of_path_stops_and_reports() {
        let p = path_l();
        let mut pb = ToolpathPlayback { playing: true, speed: 20.0, loop_playback: true, ..Default::default() };
        pb.tick(&p, 0.8);
        assert!(!pb.reached_end);
        pb.tick(&p, 0.8);
        assert_eq!((pb.progress, pb.playing, pb.reached_end), (1.0, false, true));
    }

    #[test]
    fn feed_time_uses_programmed_f() {
        let p = path_l(); // feed F=300, length 20
        let mut pb = ToolpathPlayback {
            playing: true,
            use_feed_time: true,
            time_scale: 1.0,
            ..Default::default()
        };
        // At start we're on first feed segment (after rapid start point).
        // F=300 units/min → 5 units/s; dt=1 → 5 units → progress 5/20 = 0.25
        pb.tick(&p, 1.0);
        assert!((pb.progress - 0.25).abs() < 1e-6);
        assert!((segment_rate_at_progress(&p, 0.0) - 300.0).abs() < 1e-9);
    }
}

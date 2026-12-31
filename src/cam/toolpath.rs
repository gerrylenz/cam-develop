//! Polyline toolpaths for display and later simulation.

use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::ToolpathId;
use glam::DVec3;
use std::path::PathBuf;

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum MotionType {
    /// Rapid / air move (G0).
    Rapid,
    /// Cutting feed (G1).
    Feed,
}

/// Semantic role of the motion that ends at a point.
///
/// [`MotionType`] stays the G0/G1 authority; the role only says *why* the move
/// exists, so cut, plunge, retract and link moves can be told apart (e.g. a
/// G1 retract out of material vs. a G1 cut). `Unspecified` is the default and
/// is not serialized — paths from generators that do not set roles keep their
/// exact previous serialization.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum MoveRole {
    #[default]
    Unspecified,
    /// Material-removing feed at the cut level.
    Cut,
    /// Feed along the tool axis down into the next cut level.
    Plunge,
    /// Controlled feed out of material / pocket along the tool axis.
    Retract,
    /// Feed link at a hop level through space proven to be already cleared.
    Link,
    /// Rapid down from Safe-Z to just above the stock (tool fully outside it).
    Approach,
    /// Rapid at or above Safe-Z (tool fully outside the stock).
    RapidTraverse,
}

impl MoveRole {
    pub fn is_unspecified(&self) -> bool {
        matches!(self, Self::Unspecified)
    }
}

/// Spindle modal state from M3/M4/M5 (Phase 38).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum SpindleState {
    #[default]
    Off,
    /// M3 — clockwise.
    Cw,
    /// M4 — counterclockwise.
    Ccw,
}

impl SpindleState {
    pub fn label(self) -> &'static str {
        match self {
            Self::Off => "M5",
            Self::Cw => "M3",
            Self::Ccw => "M4",
        }
    }

    pub fn is_on(self) -> bool {
        !matches!(self, Self::Off)
    }
}

/// Coolant modal state from M7/M8/M9 (Phase 39).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum CoolantState {
    #[default]
    Off,
    /// M7 — mist / nebulizer.
    Mist,
    /// M8 — flood.
    Flood,
    /// M7 + M8.
    Both,
}

impl CoolantState {
    pub fn label(self) -> &'static str {
        match self {
            Self::Off => "M9",
            Self::Mist => "M7",
            Self::Flood => "M8",
            Self::Both => "M7+M8",
        }
    }

    pub fn with_m7(self) -> Self {
        match self {
            Self::Off | Self::Mist => Self::Mist,
            Self::Flood | Self::Both => Self::Both,
        }
    }

    pub fn with_m8(self) -> Self {
        match self {
            Self::Off | Self::Flood => Self::Flood,
            Self::Mist | Self::Both => Self::Both,
        }
    }

    pub fn is_on(self) -> bool {
        !matches!(self, Self::Off)
    }
}

/// Program stop at a path point (Phase 42).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum ProgramStop {
    #[default]
    None,
    /// M0 / M00 — unconditional stop.
    Mandatory,
    /// M1 / M01 — optional stop.
    Optional,
}

impl ProgramStop {
    pub fn label(self) -> Option<&'static str> {
        match self {
            Self::None => None,
            Self::Mandatory => Some("M0"),
            Self::Optional => Some("M1"),
        }
    }
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ToolpathPoint {
    pub position: DVec3,
    pub motion: MotionType,
    /// Modal feed rate F [units/min] at this point (Phase 33).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed_rate: Option<f64>,
    /// Modal spindle S [rpm] at this point (Phase 33).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spindle_rpm: Option<f64>,
    /// Modal tool number T at this point (Phase 35).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_number: Option<u32>,
    /// Modal spindle M3/M4/M5 at this point (Phase 38).
    #[serde(default)]
    pub spindle: SpindleState,
    /// Modal coolant M7/M8/M9 at this point (Phase 39).
    #[serde(default)]
    pub coolant: CoolantState,
    /// Stop at this point (M0/M1) — Phase 42.
    #[serde(default)]
    pub program_stop: ProgramStop,
    /// Semantic move role (not serialized when unspecified).
    #[serde(default, skip_serializing_if = "MoveRole::is_unspecified")]
    pub role: MoveRole,
    /// 4-axis simultaneous: the rotary axis angle at this point [deg], in
    /// the axis' own convention (before `reversed`). The tip `position`
    /// stays in the part frame; the tool axis there is the spindle turned
    /// back by this angle. `None`: the setup's fixed angle (3-axis, 3+1) —
    /// such paths are written, hashed and checked exactly as before.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotary_deg: Option<f64>,
}

impl ToolpathPoint {
    pub fn xyz(position: DVec3, motion: MotionType) -> Self {
        Self {
            position,
            motion,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: SpindleState::Off,
            coolant: CoolantState::Off,
            program_stop: ProgramStop::None,
            role: MoveRole::Unspecified,
            rotary_deg: None,
        }
    }

    /// 4-axis simultaneous: the rotary angle of this point.
    pub fn with_rotary(mut self, deg: Option<f64>) -> Self {
        self.rotary_deg = deg;
        self
    }

    pub fn with_role(mut self, role: MoveRole) -> Self {
        self.role = role;
        self
    }

    pub fn with_rates(mut self, feed: Option<f64>, spindle: Option<f64>) -> Self {
        self.feed_rate = feed;
        self.spindle_rpm = spindle;
        self
    }

    pub fn with_tool(mut self, tool_number: Option<u32>) -> Self {
        self.tool_number = tool_number;
        self
    }

    pub fn with_spindle(mut self, spindle: SpindleState) -> Self {
        self.spindle = spindle;
        self
    }

    pub fn with_coolant(mut self, coolant: CoolantState) -> Self {
        self.coolant = coolant;
        self
    }

    pub fn with_stop(mut self, program_stop: ProgramStop) -> Self {
        self.program_stop = program_stop;
        self
    }
}

/// Phase 14.0 — which finishing sub-strategy produced a point run.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum FinishStrategyOrigin {
    ZLevel,
    Parallel,
}

impl FinishStrategyOrigin {
    pub fn label(self) -> &'static str {
        match self {
            Self::ZLevel => "Z-Level",
            Self::Parallel => "Parallel",
        }
    }
}

/// Inclusive-exclusive index range into [`Toolpath::points`] with strategy provenance.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct SegmentOrigin {
    pub start_index: usize,
    pub end_index: usize,
    pub origin: FinishStrategyOrigin,
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Toolpath {
    pub id: ToolpathId,
    pub name: String,
    pub points: Vec<ToolpathPoint>,
    pub source_path: Option<PathBuf>,
    /// Phase 14.0 — optional strategy provenance (Z-Level / Parallel). Ignored by G-Code export.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub segment_origins: Vec<SegmentOrigin>,
    /// Notes of the generator for the operation (e.g. material an entry rule
    /// leaves standing); taken over into the operation's notes.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<String>,
    /// 4-axis simultaneous: the rotary axis the points' angles turn about
    /// (part frame); the tool axis at a point is [`Self::tool_axis_at`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotary: Option<crate::cam::wrap::WrapAxis>,
    /// Mantel abtragen: what the whole path leaves (see [`Self::cut_mantle`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mantle: Option<crate::cam::mantle::MantleStretch>,
    /// Laser engraving: the head stays at its height between the lines, on
    /// purpose below the safe height (only where no stock stands higher).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub stays_down: bool,
}

/// Default rapid rate [units/min] when estimating cycle time without F on G0.
pub const DEFAULT_RAPID_RATE: f64 = 5_000.0;
/// Fallback feed [units/min] when a feed segment has no F word.
pub const DEFAULT_FEED_RATE: f64 = 200.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CycleTimeEstimate {
    /// Total estimated time in seconds.
    pub seconds: f64,
    /// True if any segment used a default F / rapid rate.
    pub used_defaults: bool,
}

impl Toolpath {
    pub fn new(id: ToolpathId, name: impl Into<String>, points: Vec<ToolpathPoint>) -> Self {
        Self {
            id,
            name: name.into(),
            points,
            source_path: None,
            segment_origins: Vec::new(),
            notes: Vec::new(),
            rotary: None,
            mantle: None,
            stays_down: false,
        }
    }

    /// The mantle this path cut, once it ran to its end: a height field
    /// (one tool axis) cannot follow the turning axis that cut it.
    pub fn cut_mantle(&self) -> Option<crate::cam::mantle::CutMantle> {
        let (m, a) = (self.mantle?, self.rotary?);
        Some(crate::cam::mantle::CutMantle {
            axis_point: a.point,
            axis_dir: a.dir,
            radius: m.radius,
            from: m.from.unwrap_or(f64::NEG_INFINITY),
            to: m.to.unwrap_or(f64::INFINITY),
        })
    }

    /// Tool axis (out of the material) at point `i`: from its rotary angle
    /// for a 4-axis simultaneous path, else `None` (the setup's axis).
    pub fn tool_axis_at(&self, i: usize) -> Option<DVec3> {
        let a = self.points.get(i)?.rotary_deg?;
        Some(self.rotary.as_ref()?.tool_axis_at(a))
    }

    /// Tool axes at the two ends of segment `k` (point k → k + 1): from the
    /// angles of a 4-axis simultaneous path, else `fixed` at both.
    pub fn segment_axes(&self, k: usize, fixed: DVec3) -> (DVec3, DVec3) {
        match (self.tool_axis_at(k), self.tool_axis_at(k + 1)) {
            (Some(a), Some(b)) => (a, b),
            _ => (fixed, fixed),
        }
    }

    /// The path turns the rotary axis while cutting (4-axis simultaneous).
    pub fn is_simultaneous(&self) -> bool {
        self.points.iter().any(|p| p.rotary_deg.is_some())
    }

    pub fn with_source(mut self, path: PathBuf) -> Self {
        self.source_path = Some(path);
        self
    }

    /// Any feed move (the first point has no move that leads to it).
    pub fn has_cutting_move(&self) -> bool {
        self.points.iter().skip(1).any(|p| p.motion == MotionType::Feed)
    }

    pub fn point_count(&self) -> usize {
        self.points.len()
    }

    pub fn segment_count(&self) -> usize {
        self.points.len().saturating_sub(1)
    }

    /// Polyline length for segments whose *end* point uses `motion`.
    pub fn length_of(&self, motion: MotionType) -> f64 {
        let mut len = 0.0;
        for w in self.points.windows(2) {
            if w[1].motion == motion {
                len += (w[1].position - w[0].position).length();
            }
        }
        len
    }

    pub fn total_length(&self) -> f64 {
        self.length_of(MotionType::Feed) + self.length_of(MotionType::Rapid)
    }

    /// Direction of the segment ending at `end_index` (point index ≥ 1).
    pub fn segment_travel(&self, end_index: usize) -> DVec3 {
        if end_index == 0 || end_index >= self.points.len() {
            return DVec3::ZERO;
        }
        self.points[end_index].position - self.points[end_index - 1].position
    }

    pub fn aabb(&self) -> Option<Aabb> {
        let mut iter = self.points.iter().map(|p| p.position);
        let first = iter.next()?;
        let mut min = first;
        let mut max = first;
        for p in iter {
            min = min.min(p);
            max = max.max(p);
        }
        Some(Aabb { min, max })
    }

    pub(crate) fn segment_rate(end: &ToolpathPoint, rapid_rate: f64) -> (f64, bool) {
        match end.motion {
            MotionType::Feed => match end.feed_rate.filter(|f| *f > 1e-9) {
                Some(f) => (f, false),
                None => (DEFAULT_FEED_RATE, true),
            },
            MotionType::Rapid => (rapid_rate.max(1e-6), true),
        }
    }

    /// Estimate machine time from F words (units/min). Rapid without F uses
    /// `rapid_rate`; feed without F uses [`DEFAULT_FEED_RATE`].
    pub fn estimate_cycle_time(&self, rapid_rate: f64) -> CycleTimeEstimate {
        let rapid = rapid_rate.max(1e-6);
        let mut seconds = 0.0;
        let mut used_defaults = false;
        for w in self.points.windows(2) {
            let len = (w[1].position - w[0].position).length();
            if len < 1e-12 {
                continue;
            }
            let (rate, def) = Self::segment_rate(&w[1], rapid);
            used_defaults |= def;
            seconds += len / rate * 60.0;
        }
        CycleTimeEstimate {
            seconds,
            used_defaults,
        }
    }

    /// Arc-length progress \[0,1\] when arriving at point `index`.
    pub fn progress_at_point(&self, index: usize) -> f64 {
        if self.points.is_empty() || index == 0 {
            return 0.0;
        }
        let total = self.total_length();
        if total < 1e-12 {
            return 1.0;
        }
        let end = index.min(self.points.len() - 1);
        let mut walked = 0.0;
        for i in 0..end {
            walked += (self.points[i + 1].position - self.points[i].position).length();
        }
        (walked / total).clamp(0.0, 1.0)
    }

    /// Min/max programmed F on feed segments (end-point F). Empty if none.
    pub fn feed_rate_range(&self) -> Option<(f64, f64)> {
        let mut min = f64::INFINITY;
        let mut max = f64::NEG_INFINITY;
        for w in self.points.windows(2) {
            if w[1].motion != MotionType::Feed {
                continue;
            }
            let Some(f) = w[1].feed_rate.filter(|f| *f > 1e-9) else {
                continue;
            };
            min = min.min(f);
            max = max.max(f);
        }
        if min.is_finite() && max.is_finite() {
            Some((min, max))
        } else {
            None
        }
    }

    /// Indices of points with M0/M1 (Phase 42/43).
    pub fn program_stop_indices(&self) -> Vec<usize> {
        self.points
            .iter()
            .enumerate()
            .filter(|(_, p)| p.program_stop != ProgramStop::None)
            .map(|(i, _)| i)
            .collect()
    }

    /// Point indices where modal T changes (incl. first T). Phase 45.
    pub fn tool_change_indices(&self) -> Vec<usize> {
        let mut out = Vec::new();
        let mut prev: Option<u32> = None;
        for (i, p) in self.points.iter().enumerate() {
            let Some(t) = p.tool_number else {
                continue;
            };
            if prev != Some(t) {
                out.push(i);
                prev = Some(t);
            }
        }
        out
    }

    /// Next point index after `after_index` that has a program stop.
    pub fn next_program_stop_after(&self, after_index: usize) -> Option<usize> {
        let start = after_index.saturating_add(1);
        self.points
            .iter()
            .enumerate()
            .skip(start)
            .find(|(_, p)| p.program_stop != ProgramStop::None)
            .map(|(i, _)| i)
    }

    #[cfg(test)]
    /// Previous stop at or before `before_index` (exclusive of exact match if seeking back).
    pub fn prev_program_stop_before(&self, before_index: usize) -> Option<usize> {
        self.points
            .iter()
            .enumerate()
            .take(before_index)
            .rev()
            .find(|(_, p)| p.program_stop != ProgramStop::None)
            .map(|(i, _)| i)
    }

    /// Programmed machine seconds from path start up to arc-length `progress` ∈ [0,1]
    /// (Phase 36). Not the same as `progress * total` when F varies.
    pub fn programmed_time_to_progress(&self, progress: f64, rapid_rate: f64) -> f64 {
        let total_len = self.total_length();
        if total_len < 1e-12 {
            return 0.0;
        }
        let target = progress.clamp(0.0, 1.0) * total_len;
        let rapid = rapid_rate.max(1e-6);
        let mut walked = 0.0;
        let mut seconds = 0.0;
        for w in self.points.windows(2) {
            let len = (w[1].position - w[0].position).length();
            if len < 1e-12 {
                continue;
            }
            let (rate, _) = Self::segment_rate(&w[1], rapid);
            if walked + len >= target {
                let part = (target - walked).clamp(0.0, len);
                seconds += part / rate * 60.0;
                return seconds;
            }
            seconds += len / rate * 60.0;
            walked += len;
        }
        seconds
    }
}

/// Map feed rate into \[0,1\] between `min_f` and `max_f` (Phase 44).
pub fn feed_rate_norm(f: f64, min_f: f64, max_f: f64) -> f64 {
    if max_f - min_f < 1e-9 {
        return 0.5;
    }
    ((f - min_f) / (max_f - min_f)).clamp(0.0, 1.0)
}

/// Blue (slow) → cyan → yellow → red (fast) for feed visualization.
pub fn feed_rate_rgb(t: f64) -> (u8, u8, u8) {
    let t = t.clamp(0.0, 1.0);
    let (r, g, b) = if t < 0.33 {
        let u = t / 0.33;
        (0.0, 80.0 + 140.0 * u, 220.0)
    } else if t < 0.66 {
        let u = (t - 0.33) / 0.33;
        (40.0 + 215.0 * u, 220.0 - 40.0 * u, 220.0 - 180.0 * u)
    } else {
        let u = (t - 0.66) / 0.34;
        (255.0, 180.0 - 120.0 * u, 40.0 - 40.0 * u)
    };
    (r as u8, g as u8, b.max(0.0) as u8)
}

/// Format seconds as `m:ss` or `h:mm:ss`.
pub fn format_cycle_time(seconds: f64) -> String {
    let s = seconds.max(0.0).round() as u64;
    let h = s / 3600;
    let m = (s % 3600) / 60;
    let sec = s % 60;
    if h > 0 {
        format!("{h}:{m:02}:{sec:02}")
    } else {
        format!("{m}:{sec:02}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;

    #[test]
    fn length_and_aabb() {
        let tp = Toolpath::new(
            ToolpathId(1),
            "t",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(10.0, 0.0, 0.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(10.0, 5.0, 0.0), MotionType::Feed),
            ],
        );
        assert_eq!(tp.segment_count(), 2);
        assert!((tp.length_of(MotionType::Feed) - 15.0).abs() < 1e-9);
        let bb = tp.aabb().unwrap();
        assert!((bb.size().x - 10.0).abs() < 1e-9);
        assert!((bb.size().y - 5.0).abs() < 1e-9);
    }

    #[test]
    fn cycle_time_from_feed() {
        // 100 units feed at F=100 → 1 min = 60 s; rapid 50 at 5000 → 0.6 s
        let tp = Toolpath::new(
            ToolpathId(1),
            "t",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(50.0, 0.0, 0.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(150.0, 0.0, 0.0), MotionType::Feed)
                    .with_rates(Some(100.0), Some(3000.0)),
            ],
        );
        let est = tp.estimate_cycle_time(DEFAULT_RAPID_RATE);
        assert!(est.used_defaults); // rapid uses default rapid rate
        assert!((est.seconds - 60.6).abs() < 0.05);
        assert_eq!(format_cycle_time(60.6), "1:01");
        // Halfway by length (75/150): rapid 50@5000=0.6s + 25 of feed@100 → 0.6+15=15.6s
        let mid = tp.programmed_time_to_progress(0.5, DEFAULT_RAPID_RATE);
        assert!((mid - 15.6).abs() < 0.05);
        let done = tp.programmed_time_to_progress(1.0, DEFAULT_RAPID_RATE);
        assert!((done - est.seconds).abs() < 1e-9);
    }

    #[test]
    fn feed_rate_range_and_norm() {
        let tp = Toolpath::new(
            ToolpathId(1),
            "t",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(10.0, 0.0, 0.0), MotionType::Feed)
                    .with_rates(Some(100.0), None),
                ToolpathPoint::xyz(dvec3(20.0, 0.0, 0.0), MotionType::Feed)
                    .with_rates(Some(400.0), None),
                ToolpathPoint::xyz(dvec3(30.0, 0.0, 0.0), MotionType::Feed)
                    .with_rates(Some(200.0), None),
            ],
        );
        let (lo, hi) = tp.feed_rate_range().unwrap();
        assert!((lo - 100.0).abs() < 1e-9);
        assert!((hi - 400.0).abs() < 1e-9);
        assert!((feed_rate_norm(100.0, lo, hi) - 0.0).abs() < 1e-9);
        assert!((feed_rate_norm(400.0, lo, hi) - 1.0).abs() < 1e-9);
        assert!((feed_rate_norm(250.0, lo, hi) - 0.5).abs() < 1e-9);
        let (r0, _, b0) = feed_rate_rgb(0.0);
        let (r1, _, _) = feed_rate_rgb(1.0);
        assert!(b0 > r0); // slow = blue-ish
        assert!(r1 > 200); // fast = red-ish
        let empty = Toolpath::new(
            ToolpathId(2),
            "e",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(1.0, 0.0, 0.0), MotionType::Rapid),
            ],
        );
        assert!(empty.feed_rate_range().is_none());
    }

    #[test]
    fn tool_change_indices() {
        let tp = Toolpath::new(
            ToolpathId(1),
            "t",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Rapid).with_tool(Some(1)),
                ToolpathPoint::xyz(dvec3(10.0, 0.0, 0.0), MotionType::Feed).with_tool(Some(1)),
                ToolpathPoint::xyz(dvec3(10.0, 0.0, 5.0), MotionType::Rapid).with_tool(Some(2)),
                ToolpathPoint::xyz(dvec3(20.0, 0.0, 5.0), MotionType::Feed).with_tool(Some(2)),
                ToolpathPoint::xyz(dvec3(20.0, 0.0, 10.0), MotionType::Rapid).with_tool(Some(1)),
            ],
        );
        assert_eq!(tp.tool_change_indices(), vec![0, 2, 4]);
    }
}

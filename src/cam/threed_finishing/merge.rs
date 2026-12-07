//! Merge Z-Level and Parallel passes into one toolpath (Phase 14.0).

use super::parallel::ParallelResult;
use super::zlevel::ZLevelResult;
use crate::cam::cut_frame::CutFrame;
use crate::cam::toolpath::{
    FinishStrategyOrigin, MotionType, MoveRole, SegmentOrigin, SpindleState, Toolpath,
    ToolpathPoint,
};
use crate::scene::object_id::ToolpathId;
use glam::DVec3;

/// Longest single feed move between densified points [mm].
const MAX_FEED_STEP_MM: f64 = 2.5;

/// M66 — height above the surface where the finishing entry ramp starts [mm].
pub const ENTRY_RAMP_HEIGHT_MM: f64 = 1.0;
/// M66 — the approach rapid stops this far above the ramp start [mm]; the
/// rest is fed.
pub const ENTRY_FEED_GAP_MM: f64 = 1.0;
/// M66 — slope of the finishing entry ramp (1:10, as the pocket ramps).
pub const ENTRY_RAMP_SLOPE: f64 = 0.1;

#[derive(Debug, Clone)]
pub struct MergedFinishingPath {
    pub toolpath: Toolpath,
    pub origins: Vec<SegmentOrigin>,
    pub feed_segments: usize,
    pub rapid_segments: usize,
    pub notes: Vec<String>,
}

struct PathEmitter {
    points: Vec<ToolpathPoint>,
    origins: Vec<SegmentOrigin>,
    feed: f64,
    spindle: f64,
    tool_number: Option<u32>,
    frame: CutFrame,
    retract_z: f64,
    feed_segments: usize,
    rapid_segments: usize,
    cur_origin: Option<FinishStrategyOrigin>,
    origin_start: usize,
    /// M73 — entry ramp slope (operation override or [`ENTRY_RAMP_SLOPE`]).
    slope: f64,
}

impl PathEmitter {
    fn new(
        frame: CutFrame,
        retract_z: f64,
        feed: f64,
        spindle: f64,
        tool_number: Option<u32>,
    ) -> Self {
        Self {
            points: Vec::new(),
            origins: Vec::new(),
            feed,
            spindle,
            tool_number,
            frame,
            retract_z,
            feed_segments: 0,
            rapid_segments: 0,
            cur_origin: None,
            origin_start: 0,
            slope: ENTRY_RAMP_SLOPE,
        }
    }

    fn push(&mut self, pos: DVec3, motion: MotionType, origin: FinishStrategyOrigin) {
        self.push_role(pos, motion, origin, MoveRole::Unspecified);
    }

    fn push_role(
        &mut self,
        pos: DVec3,
        motion: MotionType,
        origin: FinishStrategyOrigin,
        role: MoveRole,
    ) {
        if self.cur_origin != Some(origin) {
            self.close_origin();
            self.cur_origin = Some(origin);
            self.origin_start = self.points.len();
        }
        let mut pt = ToolpathPoint::xyz(pos, motion)
            .with_spindle(SpindleState::Cw)
            .with_tool(self.tool_number)
            .with_role(role);
        if motion == MotionType::Feed {
            pt = pt.with_rates(Some(self.feed), Some(self.spindle));
            if let Some(last) = self.points.last() {
                if last.motion == MotionType::Feed {
                    self.feed_segments += 1;
                }
            }
        } else {
            pt = pt.with_rates(None, Some(self.spindle));
            if let Some(last) = self.points.last() {
                if (last.position - pos).length() > 1e-6 {
                    self.rapid_segments += 1;
                }
            }
        }
        if let Some(last) = self.points.last() {
            if (last.position - pos).length() < 1e-6 && last.motion == motion {
                return;
            }
        }
        self.points.push(pt);
    }

    fn close_origin(&mut self) {
        if let Some(o) = self.cur_origin.take() {
            if self.points.len() > self.origin_start {
                self.origins.push(SegmentOrigin {
                    start_index: self.origin_start,
                    end_index: self.points.len(),
                    origin: o,
                });
            }
        }
    }

    fn rapid_clear_to(&mut self, tip: DVec3, origin: FinishStrategyOrigin) {
        let local = self.frame.local(tip);
        // Retract at current XY, then XY transit at retract, then approach.
        if let Some(last) = self.points.last().map(|p| p.position) {
            let ll = self.frame.local(last);
            if ll.z < self.retract_z - 1e-6 {
                let up = self.frame.world(DVec3::new(ll.x, ll.y, self.retract_z));
                self.push(up, MotionType::Rapid, origin);
            }
            let transit = self
                .frame
                .world(DVec3::new(local.x, local.y, self.retract_z));
            self.push(transit, MotionType::Rapid, origin);
        } else {
            let start = self
                .frame
                .world(DVec3::new(local.x, local.y, self.retract_z));
            self.push(start, MotionType::Rapid, origin);
        }
    }

    fn emit_pass(&mut self, tips: &[DVec3], origin: FinishStrategyOrigin) {
        if tips.len() < 2 {
            return;
        }
        // M66 — link to the previous pass of the same strategy on the surface
        // when its end is close (Parallel rows run back and forth); otherwise
        // retract and enter with a ramp (no rapid onto the surface).
        let last_feed = self
            .points
            .last()
            .filter(|p| p.motion == MotionType::Feed && self.cur_origin == Some(origin))
            .map(|p| p.position);
        let mut reversed: Vec<DVec3> = Vec::new();
        let tips: &[DVec3] = match last_feed {
            Some(l)
                if origin == FinishStrategyOrigin::Parallel
                    && (*tips.last().unwrap() - l).length() < (tips[0] - l).length() =>
            {
                reversed.extend(tips.iter().rev());
                &reversed
            }
            _ => tips,
        };
        let link_max = MAX_FEED_STEP_MM * 3.0;
        match last_feed {
            Some(l) if (tips[0] - l).length() <= link_max => self.link_to(tips, origin),
            _ => self.ramp_entry(tips, origin),
        }
        let max_feed = MAX_FEED_STEP_MM; // hard cap; params also densify upstream
        for (k, w) in tips.windows(2).enumerate() {
            let a = w[0];
            let b = w[1];
            let len = (b - a).length();
            if len > max_feed * 3.0 {
                // Gap too large → Rapid link at retract, then a ramp entry
                // again (no illegal Feed bridge, no rapid onto the surface).
                self.ramp_entry(&tips[k + 1..], origin);
                continue;
            }
            let n = ((len / max_feed).ceil() as usize).max(1);
            for i in 1..=n {
                let t = i as f64 / n as f64;
                self.push(a + (b - a) * t, MotionType::Feed, origin);
            }
        }
    }

    /// M66 — entry onto the surface at `tips[0]` (tool above it at retract):
    /// rapid to [`ENTRY_RAMP_HEIGHT_MM`] + [`ENTRY_FEED_GAP_MM`] above the
    /// surface, feed straight down to [`ENTRY_RAMP_HEIGHT_MM`] — the engagement
    /// guard refuses that feed if material stands there — then ramp
    /// down along the pass with slope [`ENTRY_RAMP_SLOPE`], never below the
    /// surface (z = max(surface, ramp)); short passes are ridden back and forth.
    /// Ends on the surface at `tips[0]`.
    fn ramp_entry(&mut self, tips: &[DVec3], origin: FinishStrategyOrigin) {
        self.backward_ramp(tips, ENTRY_RAMP_HEIGHT_MM, None, origin);
    }

    /// M66 — ramp `height` (local Z above the pass start) down onto
    /// `tips[0]`, driven backwards along the pass. `level_from = None`: from
    /// retract (rapid to the gap above the ramp start, guarded feed down);
    /// `Some(z)`: level link from the current point at height `z`.
    fn backward_ramp(
        &mut self,
        tips: &[DVec3],
        height: f64,
        level_from: Option<f64>,
        origin: FinishStrategyOrigin,
    ) {
        let Some(&first) = tips.first() else {
            return;
        };
        let local: Vec<DVec3> = tips.iter().map(|t| self.frame.local(*t)).collect();
        let l0 = local[0];
        // Index walk along the pass (back and forth on short passes) until it
        // is long enough for the ramp; the ramp is then driven *backwards*
        // along this walk and ends exactly at the pass start on the surface,
        // so the pass follows without a retrace.
        let need = height.max(0.0) / self.slope;
        let mut seq = vec![0usize];
        let mut cum = vec![0.0_f64];
        let pass_len: f64 = local.windows(2).map(|w| (w[1] - w[0]).truncate().length()).sum();
        if local.len() >= 2 && pass_len > 1e-3 {
            let (mut i, mut dir) = (0usize, 1isize);
            let mut n = 0usize;
            while *cum.last().unwrap() < need && n < 100_000 {
                n += 1;
                let j = i as isize + dir;
                if j < 0 || j as usize >= local.len() {
                    dir = -dir;
                    continue;
                }
                let j = j as usize;
                let seg = (local[j] - local[i]).truncate().length();
                cum.push(cum.last().unwrap() + seg);
                seq.push(j);
                i = j;
            }
        }
        let total = *cum.last().unwrap();
        // Ramp height at walk position k: a line through the pass start with
        // slope ENTRY_RAMP_SLOPE (cum[k] from the start), never below the
        // surface there.
        let k_start = seq.len() - 1;
        let s_local = local[seq[k_start]];
        let slope = self.slope;
        let h = (l0.z + slope * total)
            .max(s_local.z)
            .min(self.retract_z);
        match level_from {
            Some(z) => {
                // Level move above the ramp start, then down to it (guarded).
                let hz = z.max(h);
                self.feed_line(self.frame.world(DVec3::new(s_local.x, s_local.y, hz)), origin);
                if hz > h + 1e-9 {
                    self.push_role(
                        self.frame.world(DVec3::new(s_local.x, s_local.y, h)),
                        MotionType::Feed,
                        origin,
                        MoveRole::Plunge,
                    );
                }
            }
            None => {
                let start_world = self.frame.world(DVec3::new(s_local.x, s_local.y, l0.z));
                self.rapid_clear_to(start_world, origin);
                // Rapid only down to [`ENTRY_FEED_GAP_MM`] above the ramp start
                // (the rest-volume check refuses a rapid that would remove
                // material), feed the last gap (guarded), then ramp.
                let rapid_to = (h + ENTRY_FEED_GAP_MM).min(self.retract_z);
                if rapid_to < self.retract_z - 1e-9 {
                    self.push(
                        self.frame.world(DVec3::new(s_local.x, s_local.y, rapid_to)),
                        MotionType::Rapid,
                        origin,
                    );
                }
                self.push_role(
                    self.frame.world(DVec3::new(s_local.x, s_local.y, h)),
                    MotionType::Feed,
                    origin,
                    MoveRole::Plunge,
                );
            }
        }
        for k in (0..k_start).rev() {
            let p = local[seq[k]];
            let z = (l0.z + slope * cum[k]).max(p.z).min(h);
            let role = if k == 0 { MoveRole::Unspecified } else { MoveRole::Plunge };
            self.feed_line_role(self.frame.world(DVec3::new(p.x, p.y, z)), origin, role);
        }
        if seq.len() == 1 {
            self.feed_line(first, origin);
        }
    }

    /// M66 — short link from the end of the previous pass to `tips[0]` on
    /// the surface: straight feed when the next start is not lower; else level
    /// over it and ramp down along the new pass.
    fn link_to(&mut self, tips: &[DVec3], origin: FinishStrategyOrigin) {
        let Some(cur) = self.points.last().map(|p| self.frame.local(p.position)) else {
            return;
        };
        let l0 = self.frame.local(tips[0]);
        if l0.z >= cur.z - 1e-6 {
            self.feed_line(tips[0], origin);
            return;
        }
        self.backward_ramp(tips, cur.z - l0.z, Some(cur.z), origin);
    }

    /// Feed from the current point to `to` in pieces of at most
    /// [`MAX_FEED_STEP_MM`] (same densification as the passes).
    fn feed_line(&mut self, to: DVec3, origin: FinishStrategyOrigin) {
        self.feed_line_role(to, origin, MoveRole::Unspecified);
    }

    fn feed_line_role(&mut self, to: DVec3, origin: FinishStrategyOrigin, role: MoveRole) {
        let Some(from) = self.points.last().map(|p| p.position) else {
            self.push_role(to, MotionType::Feed, origin, role);
            return;
        };
        let n = ((to - from).length() / MAX_FEED_STEP_MM).ceil().max(1.0) as usize;
        for k in 1..=n {
            let t = k as f64 / n as f64;
            self.push_role(from + (to - from) * t, MotionType::Feed, origin, role);
        }
    }

    fn finish(mut self, id: ToolpathId, name: &str) -> MergedFinishingPath {
        self.close_origin();
        // Final retract
        if let Some(last) = self.points.last().map(|p| p.position) {
            let ll = self.frame.local(last);
            let up = self.frame.world(DVec3::new(ll.x, ll.y, self.retract_z));
            let origin = self
                .origins
                .last()
                .map(|o| o.origin)
                .unwrap_or(FinishStrategyOrigin::ZLevel);
            self.cur_origin = Some(origin);
            self.origin_start = self.points.len();
            self.push(up, MotionType::Rapid, origin);
            self.close_origin();
        }
        let mut toolpath = Toolpath::new(id, name, self.points);
        toolpath.segment_origins = self.origins.clone();
        MergedFinishingPath {
            toolpath,
            origins: self.origins,
            feed_segments: self.feed_segments,
            rapid_segments: self.rapid_segments,
            notes: Vec::new(),
        }
    }
}

/// Deduplicate near-identical tip runs between strategies (overlap band).
fn near_duplicate(a: &[DVec3], b: &[DVec3], tol: f64) -> bool {
    if a.len() < 2 || b.len() < 2 {
        return false;
    }
    let mid_a = a[a.len() / 2];
    let mid_b = b[b.len() / 2];
    if (mid_a - mid_b).length() > tol {
        return false;
    }
    let len_a: f64 = a.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let len_b: f64 = b.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    (len_a - len_b).abs() < tol * 4.0 && len_a > 1e-6
}

pub fn merge_finishing_passes(
    id: ToolpathId,
    name: &str,
    frame: &CutFrame,
    zlevel: &ZLevelResult,
    parallel: &ParallelResult,
    retract_z_local: f64,
    feed: f64,
    spindle: f64,
    tool_number: Option<u32>,
    overlap_tol: f64,
    entry_slope: Option<f64>,
) -> MergedFinishingPath {
    let mut em = PathEmitter::new(*frame, retract_z_local, feed, spindle, tool_number);
    if let Some(sl) = entry_slope {
        em.slope = sl.clamp(0.01, crate::cam::operations::EntryParams::MAX_SLOPE);
    }
    let mut notes = Vec::new();

    // Z-Level first (steep walls), then Parallel (floors) — Rapid between.
    for pass in &zlevel.passes {
        em.emit_pass(&pass.tip, FinishStrategyOrigin::ZLevel);
    }

    let mut skipped_dup = 0usize;
    for pass in &parallel.passes {
        let dup = zlevel
            .passes
            .iter()
            .any(|z| near_duplicate(&z.tip, &pass.tip, overlap_tol));
        if dup {
            skipped_dup += 1;
            continue;
        }
        em.emit_pass(&pass.tip, FinishStrategyOrigin::Parallel);
    }
    if skipped_dup > 0 {
        notes.push(format!(
            "Merge: {skipped_dup} Parallel-Läufe als Übergangsduplikat übersprungen"
        ));
    }

    let mut merged = em.finish(id, name);
    merged.notes.extend(notes);
    merged.notes.extend(zlevel.notes.iter().cloned());
    merged.notes.extend(parallel.notes.iter().cloned());
    merged
}

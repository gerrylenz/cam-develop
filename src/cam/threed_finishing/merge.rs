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
#[cfg_attr(not(test), allow(dead_code))]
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
    /// Height above the surface where an entry ramp starts [mm].
    entry_height: f64,
    /// Material left above the part (after a 3D roughing): entries start
    /// above it.
    entry_floor: Option<EntryFloor>,
}

/// Material a 3D roughing left above the part: within `above` of the part
/// (allowance plus one stepdown of steps). An entry over a point starts above
/// the highest part point under the cutter grown by `above`, plus `above`.
#[derive(Debug, Clone)]
pub struct EntryFloor {
    pub map: std::sync::Arc<super::top_map::TopMap>,
    /// Cutter radius plus `above` [mm].
    pub radius: f64,
    pub above: f64,
    /// The cutter itself (radius, corner radius) for ramps held above the
    /// part.
    pub tool_radius: f64,
    pub corner: f64,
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
            entry_height: ENTRY_RAMP_HEIGHT_MM,
            entry_floor: None,
        }
    }

    /// Lowest safe height (local) over the local point `l` for an entry:
    /// above the material the roughing left (`None` without a floor).
    fn floor_at(&self, l: DVec3) -> Option<f64> {
        let f = self.entry_floor.as_ref()?;
        f.map.drop_cutter(l.x, l.y, f.radius, 0.0).map(|z| z + f.above)
    }

    /// Tip height (local) of the cutter standing on the part over `l`
    /// (`None` without a floor or beside the part).
    fn part_at(&self, l: DVec3) -> Option<f64> {
        let f = self.entry_floor.as_ref()?;
        f.map.drop_cutter(l.x, l.y, f.tool_radius, f.corner)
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
            // After a 3D roughing the tool leaves the material that is left
            // above it (on a wall, the steps of the levels) at feed.
            let out = self.floor_at(ll).map_or(ll.z, |f| f.min(self.retract_z));
            if out > ll.z + 1e-6 {
                self.feed_line(self.frame.world(DVec3::new(ll.x, ll.y, out)), origin);
            }
            if out.max(ll.z) < self.retract_z - 1e-6 {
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
        let max_feed = MAX_FEED_STEP_MM; // hard cap; params also densify upstream
        // Connected pieces: a gap is left at retract and entered again with a
        // ramp (no illegal Feed bridge, no rapid onto the surface; a longer
        // straight bridge is a chord into a convex wall). A single point is
        // no pass — its entry would be a plunge.
        let mut pieces: Vec<&[DVec3]> = Vec::new();
        let mut start = 0;
        for k in 1..=tips.len() {
            if k == tips.len() || (tips[k] - tips[k - 1]).length() > max_feed * 1.2 {
                if k - start >= 2 {
                    pieces.push(&tips[start..k]);
                }
                start = k;
            }
        }
        let link_max = MAX_FEED_STEP_MM * 3.0;
        for (i, piece) in pieces.into_iter().enumerate() {
            match last_feed {
                Some(l) if i == 0 && (piece[0] - l).length() <= link_max => self.link_to(piece, origin),
                _ => self.ramp_entry(piece, origin),
            }
            for w in piece.windows(2) {
                let (a, b) = (w[0], w[1]);
                let n = (((b - a).length() / max_feed).ceil() as usize).max(1);
                for i in 1..=n {
                    let t = i as f64 / n as f64;
                    self.push(a + (b - a) * t, MotionType::Feed, origin);
                }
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
        self.backward_ramp(tips, self.entry_height, None, origin);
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
        let mut local: Vec<DVec3> = tips.iter().map(|t| self.frame.local(*t)).collect();
        // The walk stays on the connected start of the pass (a gap is left
        // with a new entry, see `emit_pass`; walking over it is a chord).
        if let Some(k) = local.windows(2).position(|w| (w[1] - w[0]).length() > MAX_FEED_STEP_MM * 1.2) {
            local.truncate(k + 1);
        }
        let l0 = local[0];
        // After a 3D roughing the ramp starts above the material it left.
        let floor0 = self.floor_at(l0);
        let height = floor0.map_or(height, |f| height.max(f - l0.z));
        // Index walk along the pass (back and forth on short passes) until it
        // is long enough for the ramp; the ramp is then driven *backwards*
        // along this walk and ends exactly at the pass start on the surface,
        // so the pass follows without a retrace.
        let need = height.max(0.0) / self.slope;
        let mut seq = vec![0usize];
        let mut cum = vec![0.0_f64];
        let pass_len: f64 = local.windows(2).map(|w| (w[1] - w[0]).truncate().length()).sum();
        // After a 3D roughing a short pass (a Z-level piece at a corner) is
        // no ramp: riding it back and forth descends into the material the
        // roughing left on a few millimetres. The ramp runs straight instead,
        // backwards along the pass's start direction, held above the part.
        if self.entry_floor.is_some() && pass_len < need {
            let dir = local.iter().skip(1).map(|p| (l0 - *p).truncate()).find(|d| d.length() > 0.1);
            if let Some(dir) = dir {
                self.straight_ramp(first, l0, dir.normalize(), need.min(60.0), origin);
                return;
            }
        }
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
        // Never below a point of the walk (the ramp is capped at `h`).
        let walk_top = seq.iter().map(|&k| local[k].z).fold(f64::NEG_INFINITY, f64::max);
        let h = (l0.z + slope * total)
            .max(walk_top)
            .max(if floor0.is_some() { self.floor_at(s_local).unwrap_or(f64::NEG_INFINITY) } else { f64::NEG_INFINITY })
            .min(self.retract_z);
        // The level link runs straight to the ramp start: only over one feed
        // step (a longer one is a chord over the surface) — else from retract.
        let level_from = level_from.filter(|_| {
            self.points
                .last()
                .map(|p| self.frame.local(p.position))
                .is_some_and(|c| (c - s_local).truncate().length() <= MAX_FEED_STEP_MM)
        });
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

    /// Ramp onto `first` (local `l0`) along a straight line from `l0`, at
    /// most `max_len` long, in direction `dir` (local XY, unit) or turned
    /// from it where the part lifts the ramp less: slope `self.slope`, never
    /// below the cutter standing on the part, as long as it takes to rise
    /// above the material the roughing left; from retract by rapid to its
    /// start.
    fn straight_ramp(&mut self, first: DVec3, l0: DVec3, dir: glam::DVec2, max_len: f64, origin: FinishStrategyOrigin) {
        const STEP: f64 = 0.5;
        let n_max = ((max_len / STEP).ceil() as usize).max(2);
        // The height map stands proud of the surface (cells, tessellation),
        // on steep slopes by tenths of a millimetre; its excess at `l0`, where
        // the tip is exact, is taken off the whole ramp (a proud map makes
        // the last step into `l0` a plunge).
        let bias = self.part_at(l0).map_or(0.0, |z| (z - l0.z).max(0.0));
        // Ramp points from `l0` outwards until the ramp stands above the
        // floor; and how far the part lifted it. At least five times the
        // material left above the part long: the ramp may meet it at the
        // pass start almost at full height (the guard allows 1:4).
        let min_len = (5.0 * self.entry_floor.as_ref().map_or(0.0, |f| f.above)).max(2.0 * STEP).min(max_len);
        let ramp = |dir: glam::DVec2| -> (Vec<DVec3>, f64) {
            let mut pts = vec![l0];
            let mut lift = 0.0_f64;
            for k in 1..=n_max {
                let d = STEP * k as f64;
                let xy = l0.truncate() + dir * d;
                let line = l0.z + self.slope * d;
                let on_part = self.part_at(DVec3::new(xy.x, xy.y, l0.z)).map_or(f64::NEG_INFINITY, |z| z - bias);
                // Descending all the way to `l0`: a dip after a rise or a
                // level stretch is a plunge into the material the roughing
                // left (the guard judges each descending run from its start).
                let z = line.max(on_part).max(pts[k - 1].z + 0.1 * self.slope * STEP);
                lift = lift.max(z - line);
                let p = DVec3::new(xy.x, xy.y, z);
                pts.push(p);
                if d >= min_len && self.floor_at(p).is_none_or(|f| z >= f) {
                    break;
                }
            }
            (pts, lift)
        };
        // The direction where the part lifts the ramp least, then the
        // shortest: back along the pass first, then turned away from it in
        // 30° steps (beside a steep wall the map is coarse — a lateral cell
        // error is a large height error — and a ramp leading away from the
        // wall rises above the material sooner).
        let (mut pts, mut best) = ramp(dir);
        for deg in [30.0_f64, -30.0, 60.0, -60.0, 90.0, -90.0, 120.0, -120.0, 150.0, -150.0] {
            let (cand, l) = ramp(glam::DVec2::from_angle(deg.to_radians()).rotate(dir));
            if l < best - 1e-3 || (l < best + 1e-3 && cand.len() < pts.len()) {
                (pts, best) = (cand, l);
            }
        }
        let s = *pts.last().unwrap();
        let h = s.z.max(self.floor_at(s).unwrap_or(f64::NEG_INFINITY)).min(self.retract_z);
        // Rapid straight to the ramp start: it lies above the floor of the
        // material the roughing left (often beside the stock, where a fed
        // descent counts as an entry from outside).
        self.rapid_clear_to(self.frame.world(DVec3::new(s.x, s.y, l0.z)), origin);
        if h < self.retract_z - 1e-9 {
            self.push(self.frame.world(DVec3::new(s.x, s.y, h)), MotionType::Rapid, origin);
        }
        for p in pts[1..pts.len() - 1].iter().rev() {
            self.feed_line_role(self.frame.world(DVec3::new(p.x, p.y, p.z.min(h))), origin, MoveRole::Plunge);
        }
        self.feed_line(first, origin);
    }

    /// M66 — short link from the end of the previous pass to `tips[0]` on
    /// the surface (at most one feed step away, else retract and ramp entry):
    /// straight feed on the same height; to a higher start first straight
    /// up, then level over (a slanted line between two tool positions on a
    /// convex surface runs through the part); to a lower start level over it
    /// and ramp down along the new pass.
    fn link_to(&mut self, tips: &[DVec3], origin: FinishStrategyOrigin) {
        let Some(cur) = self.points.last().map(|p| self.frame.local(p.position)) else {
            return;
        };
        let l0 = self.frame.local(tips[0]);
        // Farther than one feed step: a straight link would be a chord over
        // the surface (into a convex wall) — retract and enter again.
        if (l0 - cur).truncate().length() > MAX_FEED_STEP_MM {
            self.ramp_entry(tips, origin);
            return;
        }
        if l0.z >= cur.z - 1e-6 {
            if l0.z > cur.z + 1e-6 {
                self.feed_line(self.frame.world(DVec3::new(cur.x, cur.y, l0.z)), origin);
            }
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

#[cfg(test)]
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
    merge_finishing_passes_ex(
        id, name, frame, zlevel, parallel, retract_z_local, feed, spindle, tool_number, overlap_tol, entry_slope, None,
    )
}

/// [`merge_finishing_passes`] with the material a 3D roughing left above the
/// part (entries start above it; `None`: [`ENTRY_RAMP_HEIGHT_MM`] above the
/// surface).
#[allow(clippy::too_many_arguments)]
pub fn merge_finishing_passes_ex(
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
    entry_floor: Option<EntryFloor>,
) -> MergedFinishingPath {
    let mut em = PathEmitter::new(*frame, retract_z_local, feed, spindle, tool_number);
    if let Some(sl) = entry_slope {
        em.slope = sl.clamp(0.01, crate::cam::operations::EntryParams::MAX_SLOPE);
    }
    em.entry_floor = entry_floor;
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
        notes.push(t!("finish3d.merge.skipped_dup", n = skipped_dup));
    }

    let mut merged = em.finish(id, name);
    merged.notes.extend(notes);
    merged.notes.extend(zlevel.notes.iter().cloned());
    merged.notes.extend(parallel.notes.iter().cloned());
    merged
}

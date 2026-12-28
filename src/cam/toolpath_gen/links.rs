//! Safe in-pocket link / retract / approach moves for floor-origin pockets.
//!
//! The Phase 14.28 collision authority models the stock as its raw AABB and
//! rejects every **rapid** whose tool touches it. Pocket generators used to
//! lift and traverse with rapids inside the pocket, so those paths were
//! (correctly) rejected. This module replaces such moves — without touching
//! the collision check — by one of two sequences:
//!
//! 1. **Proven feed link** (G1, [`MoveRole::Link`]): only when every sample of
//!    the tool disk along the link lies within one tool radius of a real cut
//!    segment of the previous layer *and* of the first layer (layers repeat the
//!    same XY pattern), the link height is above the previous layer level, and
//!    no keep-out is crossed. Then the whole swept disk lies in space that the
//!    path itself has already cleared.
//! 2. **Controlled retract** otherwise: feed along the tool axis out of the
//!    stock ([`MoveRole::Retract`]) until the tilted tool disk is fully above
//!    the stock AABB, rapid only above that ([`MoveRole::RapidTraverse`]),
//!    rapid down only to just above the stock ([`MoveRole::Approach`]), then
//!    feed down ([`MoveRole::Plunge`]).
//!
//! Tool body / holder are still checked by 14.28 on the final path (non-cutting
//! parts never get AllowedCut), so nothing here weakens that check.

use crate::geometry::portable::PlaneLength;
use crate::geometry::polygon;
use super::keepout::{KeepOut, inside_keepout, segment_hits_keepout};
use super::{PathBuilder, tool_radius};
use crate::cam::toolpath::{MotionType, MoveRole};
use crate::cam::toolpath_job::ToolpathJobSpec;
use glam::DVec3;

/// Extra clearance of the tool disk above the stock AABB top before rapids [mm].
pub(crate) const STOCK_EXIT_MARGIN_MM: f64 = 0.5;
/// Coverage tolerance when proving a link disk lies in cleared space [mm].
/// Entry from outside: rapid down beside the pocket to this height above
/// the layer [mm] (as Planfräsen „von außen“).
const OUTSIDE_ENTRY_RAPID_ABOVE_MM: f64 = 0.2;
const COVER_TOL_MM: f64 = 0.01;
/// Hop above the previous layer level for proven links [mm].
const LINK_HOP_MM: f64 = 0.5;
/// M36 — ramp entry slope (descent per mm of lateral travel ≈ 5.7°).
pub(crate) const RAMP_SLOPE: f64 = 0.1;
/// M36 — straight descents stop this far above the expected material top;
/// the ramp starts in air (absorbs height-field quantisation, e.g. tilted frames).
pub(crate) const ENTRY_CLEARANCE_MM: f64 = 0.2;
/// M36 — longest ramp pass along the first cut segment [mm].
pub(crate) const RAMP_MAX_PASS_MM: f64 = 20.0;
/// M36 — a ramp pass must be at least this share of the tool radius long;
/// shorter back-and-forth "ramps" are plunges in disguise and not emitted.
const RAMP_MIN_PASS_RADIUS_SHARE: f64 = 1.0;

type Seg = ((f64, f64), (f64, f64));

/// Records cut segments per layer and plans moves between cuts.
pub(crate) struct PocketLinker {
    r_tool: f64,
    retract: f64,
    /// Local Z above which no stock exists (floor-origin `z_top`).
    z_free: f64,
    keepouts: Vec<KeepOut>,
    first: Option<Vec<Seg>>,
    prev: Option<Vec<Seg>>,
    current: Vec<Seg>,
    /// Local Z of the current layer and of the previous one.
    z: f64,
    z_prev: f64,
    /// M36 — height above the layer from which the next cut ramps down.
    pending_entry: Option<f64>,
    /// M36 — helix radius allowed around a cut start when the first segment is
    /// too short for a ramp (only set by generators that prove the circle is
    /// inside their cut area, e.g. spirals from the pocket centre).
    helix_radius: Option<f64>,
    stats: LinkStats,
}

/// Counters for diagnostics / tests.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct LinkStats {
    pub feed_links: usize,
    pub controlled_retracts: usize,
}

impl PocketLinker {
    pub(crate) fn new(
        job: &ToolpathJobSpec,
        retract: f64,
        z_free: f64,
        keepouts: Vec<KeepOut>,
    ) -> Self {
        Self {
            r_tool: tool_radius(job),
            retract,
            z_free,
            keepouts,
            first: None,
            prev: None,
            current: Vec::new(),
            z: z_free,
            z_prev: z_free,
            pending_entry: None,
            helix_radius: None,
            stats: LinkStats::default(),
        }
    }

    /// Keep-outs of the current layer (an island blocks only layers below
    /// its top).
    pub(crate) fn set_keepouts(&mut self, keepouts: Vec<KeepOut>) {
        self.keepouts = keepouts;
    }

    /// Start a new cut layer at local `z` (layers top → bottom).
    pub(crate) fn begin_layer(&mut self, z: f64) {
        // A layer that cut nothing (its pieces all kept out / skipped) cleared
        // nothing: the cleared level stays at the last layer that cut
        // (accepted 2026-12-05 — the next entry descended to a level never
        // cleared).
        if self.z < self.z_free - 1e-9 && self.current.is_empty() {
            self.z = z;
            return;
        }
        if self.z < self.z_free - 1e-9 {
            // A layer was cut before → it becomes the coverage reference.
            let done = std::mem::take(&mut self.current);
            if self.first.is_none() {
                self.first = Some(done.clone());
            }
            self.prev = Some(done);
        } else {
            self.current.clear();
        }
        self.z_prev = self.z;
        self.z = z;
    }

    /// Cut feed to `(x, y)` at the current layer, recording the segment.
    /// M36: a pending entry first ramps down along this segment (never a
    /// vertical plunge into material).
    pub(crate) fn cut_to(&mut self, b: &mut PathBuilder, x: f64, y: f64) {
        if let Some(h0) = self.pending_entry.take() {
            self.ramp_down_along(b, h0, x, y);
        }
        if let Some(p) = b.last_local() {
            if (p.z - self.z).abs() < 1e-6 && (p.x - x).plane_len(p.y - y) > 1e-9 {
                self.current.push(((p.x, p.y), (x, y)));
            }
        }
        b.push_local_role(DVec3::new(x, y, self.z), MotionType::Feed, MoveRole::Cut);
    }

    /// Move from the current tool position to `(x, y)` at the current layer
    /// level: proven feed link if possible, else controlled retract + approach.
    pub(crate) fn move_to_cut_start(
        &mut self,
        b: &mut PathBuilder,
        job: &ToolpathJobSpec,
        x: f64,
        y: f64,
    ) {
        self.pending_entry = None;
        let Some(cur) = b.last_local() else {
            self.approach_from_safe(b, job, x, y);
            return;
        };
        if (cur.x - x).plane_len(cur.y - y) < 1e-9 && (cur.z - self.z).abs() < 1e-9 {
            return;
        }
        // Already at/above Safe-Z: plain approach.
        if cur.z >= self.retract - 1e-9 {
            self.approach_from_safe(b, job, x, y);
            return;
        }
        let hop = self.link_hop();
        if self.link_proven((cur.x, cur.y), (x, y), cur.z, hop) {
            self.stats.feed_links += 1;
            if cur.z < hop - 1e-9 {
                b.push_local_role(
                    DVec3::new(cur.x, cur.y, hop),
                    MotionType::Feed,
                    MoveRole::Retract,
                );
            }
            b.push_local_role(
                DVec3::new(x, y, hop.max(cur.z)),
                MotionType::Feed,
                MoveRole::Link,
            );
            // M36: straight down only through the already cleared previous layer
            // (the link end is proven covered); the last stepdown is ramped.
            self.descend_then_ramp(b, x, y, self.z_prev);
            return;
        }
        self.stats.controlled_retracts += 1;
        self.retract_out(b, job);
        self.approach_from_safe(b, job, x, y);
    }

    /// Entry from outside through an open pocket side (accepted 2026-12-05):
    /// controlled retract, rapid over `e` (beside the pocket, where the
    /// session proved the way down free to the floor), rapid down to 0.2 mm
    /// above the layer and feed the rest — as Planfräsen „von außen“ — then
    /// cut horizontally to `p`: no ramp, no helix. The entry guard judges it
    /// as any path.
    pub(crate) fn enter_from_outside(
        &mut self,
        b: &mut PathBuilder,
        job: &ToolpathJobSpec,
        e: (f64, f64),
        p: (f64, f64),
    ) {
        self.pending_entry = None;
        self.stats.controlled_retracts += 1;
        self.retract_out(b, job);
        b.push_local_role(DVec3::new(e.0, e.1, self.retract), MotionType::Rapid, MoveRole::RapidTraverse);
        let above = (self.z + OUTSIDE_ENTRY_RAPID_ABOVE_MM).min(self.retract);
        if above < self.retract - 1e-9 {
            b.push_local_role(DVec3::new(e.0, e.1, above), MotionType::Rapid, MoveRole::Approach);
        }
        b.push_local_role(DVec3::new(e.0, e.1, self.z), MotionType::Feed, MoveRole::Plunge);
        self.cut_to(b, p.0, p.1);
    }

    /// Controlled retract from the current position to Safe-Z.
    pub(crate) fn retract_out(&mut self, b: &mut PathBuilder, job: &ToolpathJobSpec) {
        let Some(cur) = b.last_local() else {
            return;
        };
        if cur.z >= self.retract - 1e-9 {
            return;
        }
        let exit = stock_exit_local_z(job, b, cur.x, cur.y, self.retract);
        if cur.z < exit - 1e-9 {
            b.push_local_role(
                DVec3::new(cur.x, cur.y, exit),
                MotionType::Feed,
                MoveRole::Retract,
            );
        }
        b.push_local_role(
            DVec3::new(cur.x, cur.y, self.retract),
            MotionType::Rapid,
            MoveRole::RapidTraverse,
        );
    }

    /// From Safe-Z: rapid over `(x, y)`, rapid down to just above the stock,
    /// feed down to the current layer.
    fn approach_from_safe(&mut self, b: &mut PathBuilder, job: &ToolpathJobSpec, x: f64, y: f64) {
        b.push_local_role(
            DVec3::new(x, y, self.retract),
            MotionType::Rapid,
            MoveRole::RapidTraverse,
        );
        let exit = stock_exit_local_z(job, b, x, y, self.retract);
        if exit < self.retract - 1e-9 {
            b.push_local_role(
                DVec3::new(x, y, exit),
                MotionType::Rapid,
                MoveRole::Approach,
            );
        }
        // M36: feed down only to the previous layer level (above `z_free` on the
        // first layer: no stock there); the stepdown into material is ramped.
        self.descend_then_ramp(b, x, y, self.z_prev.min(exit));
    }

    /// Feed straight down to `free_z` (cleared / stock-free height) and arm a
    /// ramp entry from there to the layer; directly to the layer when it is
    /// not below `free_z`.
    fn descend_then_ramp(&mut self, b: &mut PathBuilder, x: f64, y: f64, free_z: f64) {
        let h0 = (free_z + ENTRY_CLEARANCE_MM).min(self.retract).max(self.z);
        b.push_local_role(DVec3::new(x, y, h0), MotionType::Feed, MoveRole::Plunge);
        if h0 > self.z + 1e-9 {
            self.pending_entry = Some(h0);
        }
    }

    /// M36 — consume a pending entry by ramping along `path` (local XY, starting
    /// at the current position): descend with [`RAMP_SLOPE`] over consecutive
    /// path segments, then retrace the ramp at layer height back to the start.
    /// Returns `false` (entry still pending) when the path is too short.
    pub(crate) fn ramp_along_pending(&mut self, b: &mut PathBuilder, path: &[(f64, f64)]) -> bool {
        let Some(h0) = self.pending_entry else {
            return true;
        };
        let slope = b.slope_or(RAMP_SLOPE);
        let need = (h0 - self.z) / slope;
        let mut total = 0.0;
        for w in path.windows(2) {
            total += (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1);
        }
        if total < need.max(self.r_tool * RAMP_MIN_PASS_RADIUS_SHARE) {
            return false;
        }
        self.pending_entry = None;
        let mut h = h0;
        let mut walked: Vec<(f64, f64)> = vec![path[0]];
        for w in path.windows(2) {
            if h <= self.z + 1e-9 {
                break;
            }
            let seg = (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1);
            let need_here = (h - self.z) / slope;
            let (px, py, nh) = if seg <= need_here {
                (w[1].0, w[1].1, h - seg * slope)
            } else {
                let t = need_here / seg;
                (
                    w[0].0 + (w[1].0 - w[0].0) * t,
                    w[0].1 + (w[1].1 - w[0].1) * t,
                    self.z,
                )
            };
            h = nh.max(self.z);
            b.push_local_role(DVec3::new(px, py, h), MotionType::Feed, MoveRole::Plunge);
            walked.push((px, py));
        }
        // Retrace at layer height (removes the wedge left under the ramp).
        for &(x, y) in walked.iter().rev().skip(1) {
            b.push_local_role(DVec3::new(x, y, self.z), MotionType::Feed, MoveRole::Cut);
        }
        true
    }

    /// Consume a pending entry by a ramp along `path` (starting at the current
    /// position), back and forth where it is shorter than the ramp; ends at its
    /// start on the layer.
    pub(crate) fn ramp_back_and_forth(&mut self, b: &mut PathBuilder, path: &[(f64, f64)]) {
        if let Some(h0) = self.pending_entry.take() {
            super::strategies::ramp_into_chain(b, path, h0, self.z);
        }
    }

    /// M36 — allow a helix of radius `r` around cut starts (see field doc).
    pub(crate) fn allow_entry_helix(&mut self, r: f64) {
        self.helix_radius = (r.is_finite() && r > 0.05).then_some(r);
    }

    /// M36 — public entry for generators that start the next layer at the
    /// current XY (e.g. adaptive spiral rings): ramp from `from_z` on the next cut.
    pub(crate) fn enter_layer_here(&mut self, b: &mut PathBuilder, from_z: f64) {
        let Some(p) = b.last_local() else {
            return;
        };
        self.descend_then_ramp(b, p.x, p.y, from_z.min(p.z));
    }

    /// Ramp from height `h0` at the current XY down to the layer along the
    /// direction of the next cut target; zig-zags on short segments; returns to
    /// the start at layer height (clearing the ramp wedge).
    fn ramp_down_along(&mut self, b: &mut PathBuilder, h0: f64, tx: f64, ty: f64) {
        let Some(p) = b.last_local() else {
            return;
        };
        let (sx, sy) = (p.x, p.y);
        let (dx, dy) = (tx - sx, ty - sy);
        let len = dx.plane_len(dy);
        if h0 <= self.z + 1e-9 {
            b.push_local_role(
                DVec3::new(sx, sy, self.z),
                MotionType::Feed,
                MoveRole::Plunge,
            );
            return;
        }
        if len < self.r_tool * RAMP_MIN_PASS_RADIUS_SHARE {
            if let Some(rh) = self.helix_radius {
                self.helix_down(b, sx, sy, h0, rh);
            } else {
                // No room for a ramp: vertical (the engagement guard rejects it).
                b.push_local_role(
                    DVec3::new(sx, sy, self.z),
                    MotionType::Feed,
                    MoveRole::Plunge,
                );
            }
            return;
        }
        let (ux, uy) = (dx / len, dy / len);
        let pass = len.min(RAMP_MAX_PASS_MM);
        let (mut s_pos, mut dir, mut h) = (0.0_f64, 1.0_f64, h0);
        let mut guard = 0;
        while h > self.z + 1e-9 && guard < 10_000 {
            guard += 1;
            let avail = if dir > 0.0 { pass - s_pos } else { s_pos };
            let need = (h - self.z) / b.slope_or(RAMP_SLOPE);
            let d = avail.min(need);
            s_pos += dir * d;
            h = (h - d * b.slope_or(RAMP_SLOPE)).max(self.z);
            b.push_local_role(
                DVec3::new(sx + ux * s_pos, sy + uy * s_pos, h),
                MotionType::Feed,
                MoveRole::Plunge,
            );
            if d >= avail - 1e-12 {
                dir = -dir;
            }
        }
        if s_pos > 1e-9 {
            b.push_local_role(DVec3::new(sx, sy, self.z), MotionType::Feed, MoveRole::Cut);
        }
    }

    /// Helix of radius `rh` around `(cx, cy)` from `h0` down to the layer
    /// (slope [`RAMP_SLOPE`]), one full circle at layer height, back to centre.
    fn helix_down(&mut self, b: &mut PathBuilder, cx: f64, cy: f64, h0: f64, rh: f64) {
        let seg = super::circle_steps(rh, std::f64::consts::TAU, 24);
        let dh = 2.0 * std::f64::consts::PI * rh / seg as f64 * b.slope_or(RAMP_SLOPE);
        b.push_local_role(
            DVec3::new(cx + rh, cy, h0),
            MotionType::Feed,
            MoveRole::Plunge,
        );
        let mut h = h0;
        let mut k = 0usize;
        // M81: tool-centre feed F·(Dh − Dc)/Dh on the helix and its full circle.
        b.begin_circle(rh);
        while h > self.z + 1e-9 && k < 100_000 {
            k += 1;
            h = (h - dh).max(self.z);
            let a = 2.0 * std::f64::consts::PI * (k % seg) as f64 / seg as f64;
            b.push_local_role(
                DVec3::new(cx + rh * a.cos(), cy + rh * a.sin(), h),
                MotionType::Feed,
                MoveRole::Plunge,
            );
        }
        for i in 1..=seg {
            let a = 2.0 * std::f64::consts::PI * ((k + i) % seg) as f64 / seg as f64;
            b.push_local_role(
                DVec3::new(cx + rh * a.cos(), cy + rh * a.sin(), self.z),
                MotionType::Feed,
                MoveRole::Cut,
            );
        }
        b.end_circle();
        b.push_local_role(DVec3::new(cx, cy, self.z), MotionType::Feed, MoveRole::Cut);
    }

    /// Length [mm] a cut must offer to ramp into the current layer (from the
    /// highest entry height the linker uses).
    pub(crate) fn ramp_need(&self, b: &PathBuilder) -> f64 {
        let h0 = (self.z_prev + ENTRY_CLEARANCE_MM).min(self.retract).max(self.z);
        ((h0 - self.z) / b.slope_or(RAMP_SLOPE)).max(self.r_tool * RAMP_MIN_PASS_RADIUS_SHARE)
    }

    /// Shortest first segment on which a cut ramps back and forth into the
    /// layer [mm] (see `ramp_down_along`).
    pub(crate) fn min_ramp_pass(&self) -> f64 {
        self.r_tool * RAMP_MIN_PASS_RADIUS_SHARE
    }

    /// Shortest run on which a ramp gets down to the layer without the guard
    /// taking it for a plunge ([`MAX_ENTRY_SLOPE`]: going back and forth does
    /// not count, only how far it gets from its start) [mm].
    ///
    /// [`MAX_ENTRY_SLOPE`]: crate::cam::engagement_guard::MAX_ENTRY_SLOPE
    pub(crate) fn accepted_ramp_pass(&self) -> f64 {
        let down = (self.z_prev - self.z).max(0.0);
        (1.1 * down / crate::cam::engagement_guard::MAX_ENTRY_SLOPE).min(RAMP_MAX_PASS_MM).max(self.min_ramp_pass())
    }

    /// Distance of `(x, y)` from the nearest cut of this layer.
    pub(crate) fn distance_to_cuts(&self, x: f64, y: f64) -> f64 {
        self.current
            .iter()
            .map(|&(a, c)| {
                let q = polygon::closest_on_segment(a, c, (x, y));
                (q.0 - x).plane_len(q.1 - y)
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// A point of this layer's cuts from which `(x, y)` can be reached
    /// sideways at layer height: the nearest point on a cut segment of the
    /// current layer, at most `max_engage` away (radial engagement ≤ that),
    /// the straight way clear of keep-outs. `None` when there is none.
    pub(crate) fn side_entry_point(&self, x: f64, y: f64, max_engage: f64) -> Option<(f64, f64)> {
        let mut best: Option<((f64, f64), f64)> = None;
        for &(s0, s1) in &self.current {
            let q = polygon::closest_on_segment(s0, s1, (x, y));
            let d = (q.0 - x).plane_len(q.1 - y);
            if d <= max_engage + 1e-9
                && best.is_none_or(|(_, bd)| d < bd)
                && !inside_keepout(q.0, q.1, &self.keepouts)
                && segment_hits_keepout(q, (x, y), &self.keepouts).is_none()
            {
                best = Some((q, d));
            }
        }
        best.map(|(q, _)| q)
    }

    /// Has this layer cleared all under the cutter at `(x, y)`?
    pub(crate) fn cleared_here(&self, x: f64, y: f64) -> bool {
        self.cleared_along((x, y), (x, y))
    }

    /// Has this layer cleared all under the cutter from `a` to `c`?
    pub(crate) fn cleared_along(&self, a: (f64, f64), c: (f64, f64)) -> bool {
        disk_sweep_covered(a, c, self.r_tool, &self.current)
    }

    /// Does the cutter stand at `(x, y)` on this layer already?
    pub(crate) fn goes_on_at_layer(&self, b: &PathBuilder, x: f64, y: f64) -> bool {
        b.last_local().is_some_and(|p| (p.z - self.z).abs() < 1e-9 && (p.x - x).plane_len(p.y - y) < 1e-9)
    }

    /// Enter a cut at `(x, y)` sideways from `p` (a point of this layer's
    /// cuts, see [`Self::side_entry_point`]): to `p` at layer height through
    /// this layer's cleared space when proven, else controlled retract and
    /// straight down at `p` (cleared down to the layer), then feed to `(x, y)`
    /// at layer height — no ramp needed, no plunge into material.
    pub(crate) fn enter_sideways(
        &mut self,
        b: &mut PathBuilder,
        job: &ToolpathJobSpec,
        p: (f64, f64),
        x: f64,
        y: f64,
    ) {
        self.pending_entry = None;
        let at_layer = b.last_local().filter(|c| (c.z - self.z).abs() < 1e-9);
        let proven = at_layer.is_some_and(|c| {
            !segment_hits_keepout((c.x, c.y), p, &self.keepouts).is_some()
                && disk_sweep_covered((c.x, c.y), p, self.r_tool, &self.current)
        });
        if proven {
            self.stats.feed_links += 1;
            b.push_local_role(DVec3::new(p.0, p.1, self.z), MotionType::Feed, MoveRole::Link);
        } else {
            self.stats.controlled_retracts += 1;
            self.retract_out(b, job);
            b.push_local_role(DVec3::new(p.0, p.1, self.retract), MotionType::Rapid, MoveRole::RapidTraverse);
            let exit = stock_exit_local_z(job, b, p.0, p.1, self.retract);
            if exit < self.retract - 1e-9 {
                b.push_local_role(DVec3::new(p.0, p.1, exit), MotionType::Rapid, MoveRole::Approach);
            }
            b.push_local_role(DVec3::new(p.0, p.1, self.z), MotionType::Feed, MoveRole::Plunge);
        }
        self.current.push((p, (x, y)));
        b.push_local_role(DVec3::new(x, y, self.z), MotionType::Feed, MoveRole::Cut);
    }

    fn link_hop(&self) -> f64 {
        (self.z_prev + LINK_HOP_MM)
            .min(self.retract)
            .max(self.z_prev + 0.15)
    }

    /// Whether a link `a → b` at height `hop` sweeps only already-cleared space.
    fn link_proven(&self, a: (f64, f64), b: (f64, f64), z_from: f64, hop: f64) -> bool {
        if hop >= self.retract - 1e-9 || z_from > hop + 1e-9 {
            return false;
        }
        if inside_keepout(a.0, a.1, &self.keepouts)
            || inside_keepout(b.0, b.1, &self.keepouts)
            || segment_hits_keepout(a, b, &self.keepouts).is_some()
        {
            return false;
        }
        // First layer: above `z_free` there is no stock at all.
        if self.z_prev >= self.z_free - 1e-9 {
            return true;
        }
        let (Some(prev), Some(first)) = (self.prev.as_ref(), self.first.as_ref()) else {
            return false;
        };
        disk_sweep_covered(a, b, self.r_tool, prev) && disk_sweep_covered(a, b, self.r_tool, first)
    }
}

/// Every sample of the tool disk swept along `a → b` lies within `r` of a cut.
fn disk_sweep_covered(a: (f64, f64), b: (f64, f64), r: f64, cuts: &[Seg]) -> bool {
    if cuts.is_empty() || r <= 0.0 {
        return false;
    }
    let len = (b.0 - a.0).plane_len(b.1 - a.1);
    let step = (r * 0.25).clamp(0.1, 1.0);
    let n = ((len / step).ceil() as usize).max(1);
    const RING: usize = 16;
    for i in 0..=n {
        let t = i as f64 / n as f64;
        let c = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
        if !covered(c, r, cuts) {
            return false;
        }
        for k in 0..RING {
            let ang = (k as f64) * std::f64::consts::TAU / RING as f64;
            for rr in [r * 0.5, r] {
                let q = (c.0 + rr * ang.cos(), c.1 + rr * ang.sin());
                if !covered(q, r, cuts) {
                    return false;
                }
            }
        }
    }
    true
}

fn covered(q: (f64, f64), r: f64, cuts: &[Seg]) -> bool {
    let lim = r + COVER_TOL_MM;
    cuts.iter().any(|&(s0, s1)| polygon::segment_distance(s0, s1, q) <= lim)
}

/// Lowest local Z at `(x, y)` where the (possibly tilted) tool disk of radius
/// `r + margin` lies fully above the stock AABB top; capped at `retract`.
///
/// Without a stock AABB, or for a near-horizontal tool axis, `retract` is
/// returned (fail-closed: feed all the way out).
pub(crate) fn stock_exit_local_z(
    job: &ToolpathJobSpec,
    b: &PathBuilder,
    x: f64,
    y: f64,
    retract: f64,
) -> f64 {
    let Some(bb) = job.stock_aabb else {
        return retract;
    };
    let f = &b.frame;
    let az = f.z.z;
    if az < 0.05 {
        return retract;
    }
    let r = tool_radius(job) + STOCK_EXIT_MARGIN_MM;
    let lateral = (1.0 - az * az).max(0.0).sqrt();
    let base = f.origin.z + x * f.x.z + y * f.y.z;
    let t = (bb.max.z + STOCK_EXIT_MARGIN_MM + r * lateral - base) / az;
    t.min(retract)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coverage_requires_cut_within_radius() {
        let cuts = vec![((0.0, 0.0), (10.0, 0.0)), ((0.0, 2.0), (10.0, 2.0))];
        // Link along the middle of two rows 2 mm apart, r = 3 → covered.
        assert!(disk_sweep_covered((2.0, 1.0), (8.0, 1.0), 3.0, &cuts));
        // Link reaching 6 mm beyond the rows with r = 3 → disk leaves cleared band.
        assert!(!disk_sweep_covered((2.0, 1.0), (2.0, 6.0), 3.0, &cuts));
        // No cuts → never proven.
        assert!(!disk_sweep_covered((0.0, 0.0), (1.0, 0.0), 3.0, &[]));
    }
}

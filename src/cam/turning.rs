//! Profil drehfräsen (4-axis simultaneous, accepted 2026-12-10): the outside
//! of a turned part (baluster, spindle, knob) on the rotary axis. The part
//! turns under a radial tool; the tool goes along the profile ring by ring.
//!
//! The part is seen by its envelope: for each position `u` along the axis the
//! largest distance from it. For a tool of revolution whose axis meets the
//! rotary axis at a right angle the half-plane through both decides: a point
//! of the tool beside that plane at the same height is further from the axis
//! than the one in it. So tool, part and stock are curves over `u`, and tip
//! heights, engagement and what is left are exact on them.

use crate::geometry::portable::PlaneLength;
use crate::cam::threed_finishing::top_map::profile_height;
use crate::cam::toolpath::{MotionType, MoveRole, Toolpath, ToolpathPoint};
use crate::cam::wrap::{Emit, WrapCut, WrapError, WrapJob};

/// Spacing of the curves along the axis [mm].
const DU: f64 = 0.02;
/// Roughing allowance [mm].
pub const DEFAULT_ALLOWANCE_MM: f64 = 0.5;
/// Two roughing rings at most this far apart in height [mm] (steps on a slope).
const STAIR: f64 = 0.4;
/// Thickest material the finishing rings take [mm]; thicker places are cut
/// down in layers before.
pub const FINISH_MAX: f64 = 1.2;
/// Height of the ridges between finishing rings [mm] (stepover not set).
const SCALLOP: f64 = 0.02;
/// Strips thinner than this at the side of the tool are no depth of cut.
const SLIVER: f64 = 0.06;
/// Rapids stop this far above the material [mm] (the export's rest volume
/// counts a cell as cut only when its centre was in the cutter's way).
const AIR: f64 = 1.5;
const TAU: f64 = std::f64::consts::TAU;

/// The outer envelope of a part about the axis.
#[derive(Debug, Clone, PartialEq, Default, serde::Serialize, serde::Deserialize)]
pub struct TurnProfile {
    /// (u, radius), u rising.
    pub pts: Vec<(f64, f64)>,
    /// Stretches that are really round (finished); elsewhere the envelope
    /// only goes round the corners of the part.
    pub round: Vec<(f64, f64)>,
}

impl TurnProfile {
    /// Envelope of triangles given as (u, distance from the axis) of their
    /// corners: along an edge the distance is at most the straight line
    /// between its ends, and exact for a surface of revolution.
    pub fn from_triangles(tris: &[[(f64, f64); 3]]) -> Option<Self> {
        const CELL: f64 = 0.01;
        let (lo, hi) = tris.iter().flatten().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
        if !(lo.is_finite() && hi - lo > 0.1 && hi - lo < 5000.0) {
            return None;
        }
        let n = ((hi - lo) / CELL).ceil() as usize;
        let step = (hi - lo) / n as f64;
        let mut e = vec![0.0f64; n];
        let cell = |u: f64| (((u - lo) / step) as usize).min(n - 1);
        for t in tris {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let (a, b) = if a.0 <= b.0 { (a, b) } else { (b, a) };
                let (i, j) = (cell(a.0), cell(b.0));
                let at = |u: f64| if b.0 - a.0 < 1e-9 { a.1.max(b.1) } else { a.1 + (b.1 - a.1) * ((u - a.0) / (b.0 - a.0)).clamp(0.0, 1.0) };
                for (k, c) in e.iter_mut().enumerate().take(j + 1).skip(i) {
                    let (u0, u1) = ((lo + k as f64 * step).max(a.0), (lo + (k + 1) as f64 * step).min(b.0));
                    *c = c.max(at(u0)).max(at(u1));
                    if i == j {
                        *c = c.max(a.1).max(b.1);
                    }
                }
            }
        }
        let raw: Vec<(f64, f64)> = std::iter::once((lo, e[0]))
            .chain(e.iter().enumerate().map(|(k, r)| (lo + (k as f64 + 0.5) * step, *r)))
            .chain(std::iter::once((hi, e[n - 1])))
            .collect();
        Some(Self { pts: simplify(&raw, 0.002), round: vec![(lo, hi)] })
    }

    pub fn range(&self) -> (f64, f64) {
        (self.pts.first().map_or(0.0, |p| p.0), self.pts.last().map_or(0.0, |p| p.0))
    }

    /// Radius at `u` (beyond the ends: that of the end).
    pub fn at(&self, u: f64) -> f64 {
        let i = self.pts.partition_point(|p| p.0 <= u);
        match (i.checked_sub(1).and_then(|k| self.pts.get(k)), self.pts.get(i)) {
            (Some(a), Some(b)) => a.1 + (b.1 - a.1) * (u - a.0) / (b.0 - a.0).max(1e-12),
            (Some(a), None) => a.1,
            (None, Some(b)) => b.1,
            _ => 0.0,
        }
    }

    /// Is a point of the part on the envelope? Against the lowest envelope
    /// within `w` of `u` (a wall square to the axis stands between two radii).
    pub fn on_within(&self, u: f64, r: f64, tol: f64, w: f64) -> bool {
        let n = (w / 0.02).ceil() as i32;
        let lowest = (-n..=n).map(|k| self.at(u + k as f64 * w / n as f64)).fold(f64::INFINITY, f64::min);
        r >= lowest - tol
    }

    pub fn min_max(&self) -> (f64, f64) {
        self.pts.iter().fold((f64::INFINITY, 0.0), |a, p| (a.0.min(p.1), a.1.max(p.1)))
    }

    /// Seen from the other end of the axis.
    pub fn mirrored(&self) -> Self {
        Self {
            pts: self.pts.iter().rev().map(|p| (-p.0, p.1)).collect(),
            round: self.round.iter().rev().map(|s| (-s.1, -s.0)).collect(),
        }
    }
}

/// The curve with fewer points, at most `tol` away and lifted by it.
fn simplify(p: &[(f64, f64)], tol: f64) -> Vec<(f64, f64)> {
    let mut keep = vec![false; p.len()];
    (keep[0], keep[p.len() - 1]) = (true, true);
    let mut todo = vec![(0usize, p.len() - 1)];
    while let Some((a, b)) = todo.pop() {
        let (mut worst, mut at) = (tol, None);
        for i in a + 1..b {
            let y = p[a].1 + (p[b].1 - p[a].1) * (p[i].0 - p[a].0) / (p[b].0 - p[a].0);
            if (p[i].1 - y).abs() > worst {
                (worst, at) = ((p[i].1 - y).abs(), Some(i));
            }
        }
        if let Some(i) = at {
            keep[i] = true;
            todo.extend([(a, i), (i, b)]);
        }
    }
    p.iter().zip(keep).filter(|(_, k)| *k).map(|(q, _)| (q.0, q.1 + tol)).collect()
}

/// The material over a turned profile left by the profile operations
/// before (on the grid of [`Field`]).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TurnedStock {
    pub u0: f64,
    pub r: Vec<f32>,
}

/// The material before a profile operation: the stock of `job` (without
/// [`WrapJob::turned`]) with the whole turns of `earlier` cut out.
pub fn stock_after(job: &WrapJob, earlier: &[(&Toolpath, Cutter)]) -> Result<TurnedStock, WrapError> {
    let mut j = job.clone();
    j.turned = None;
    let mut f = Field::new(&j)?;
    for (tp, c) in earlier {
        f.carve(tp, *c);
    }
    Ok(TurnedStock { u0: f.u0, r: f.stock.iter().map(|r| *r as f32).collect() })
}

/// The end of a cutter: radius and corner radius (0: flat, the radius: ball).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cutter {
    pub r: f64,
    pub rc: f64,
}

impl Cutter {
    pub fn of(t: &crate::cam::tool::CuttingToolSpec) -> Option<Self> {
        use crate::cam::tool::ToolKind as K;
        let r = 0.5 * t.diameter;
        let rc = match t.kind.normalize(t.corner_radius) {
            K::EndMill => 0.0,
            K::BallMill => r,
            K::BullNose => t.corner_radius.clamp(0.0, r),
            _ => return None,
        };
        (r > 0.05).then_some(Self { r, rc })
    }

    fn grown(self, a: f64) -> Self {
        Self { r: self.r + a, rc: self.rc + a }
    }

    /// Height of the cutter's end over its tip at 0, DU, 2·DU … off its axis
    /// (`slack`: taken this much closer to the axis).
    fn heights(self, slack: f64) -> Vec<f64> {
        let n = ((self.r + slack) / DU).floor().max(0.0) as usize;
        (0..=n).map(|k| profile_height((k as f64 * DU - slack).clamp(0.0, self.r), self.r, self.rc)).collect()
    }
}

/// Part, limits and material as curves over the same grid along the axis.
#[derive(Debug, Clone)]
pub struct Field {
    u0: f64,
    /// Part envelope; infinite where the tool may not go (jaws).
    part: Vec<f64>,
    /// Stock left.
    pub stock: Vec<f64>,
    /// Finished here (the part is round).
    round: Vec<bool>,
    top: f64,
}

impl Field {
    /// Part and whole stock of a job.
    pub fn new(job: &WrapJob) -> Result<Self, WrapError> {
        let g = &job.geom;
        let p = g.profile.as_ref().filter(|p| p.pts.len() >= 2).ok_or(WrapError::InvalidGeometry)?;
        // The profile in the machine axis' u.
        let s = g.axis_dir.dot(job.axis.dir);
        let off = g.axis_point - job.axis.point;
        let shift = off.dot(job.axis.dir);
        if (s.abs() - 1.0).abs() > 1e-6 || (off - job.axis.dir * shift).length() > 1e-3 {
            return Err(WrapError::OtherAxis);
        }
        let (mut a, mut b) = g.rings.iter().flatten().fold((f64::INFINITY, f64::NEG_INFINITY), |x, q| (x.0.min(q.0), x.1.max(q.0)));
        let mut free = g.mantle.ok_or(WrapError::InvalidGeometry)?;
        let turned = s < 0.0;
        let p = if turned { p.mirrored() } else { p.clone() };
        if turned {
            (a, b, free) = (-b, -a, (free.1, free.0));
        }
        let (a, b) = (a + shift, b + shift);
        if !(a.is_finite() && b > a) {
            return Err(WrapError::InvalidGeometry);
        }
        let stock = job.stock_span.unwrap_or((a, b));
        const ROOM: f64 = 30.0;
        let lo = if free.0 { a.min(stock.0) - ROOM } else { a };
        let hi = if free.1 { b.max(stock.1) + ROOM } else { b };
        let n = ((hi - lo) / DU).floor() as usize + 1;
        let top = job.layer_top(0.0);
        let u = |i: usize| lo + i as f64 * DU;
        let h = 0.5 * DU;
        let part = (0..n).map(|i| [-h, 0.0, h].iter().map(|d| p.at(u(i) + d - shift)).fold(0.0, f64::max)).collect();
        let inside = |i: usize| u(i) > stock.0 - h && u(i) < stock.1 + h;
        let mut stock: Vec<f64> = match job.material.as_ref() {
            // A block about the axis: its corners all round.
            Some(m) => (0..n).map(|i| if inside(i) { m.max_in(u(i) - h, u(i) + h, 0.0, TAU).min(top) } else { 0.0 }).collect(),
            None => (0..n).map(|i| if inside(i) { top } else { 0.0 }).collect(),
        };
        if let Some(t) = job.turned.as_ref().filter(|t| (t.u0 - lo).abs() < 1e-9 && t.r.len() == n) {
            for (s, r) in stock.iter_mut().zip(&t.r) {
                *s = s.min(*r as f64);
            }
        }
        let round = (0..n).map(|i| p.round.iter().any(|s| u(i) - shift >= s.0 && u(i) - shift <= s.1)).collect();
        Ok(Self { u0: lo, part, stock, round, top })
    }

    /// The field's ends along the axis.
    pub fn span(&self) -> (f64, f64) {
        (self.u0, self.u(self.part.len().saturating_sub(1)))
    }

    /// Lowest tips every few millimetres (place along the axis, radius), the
    /// outermost ones included.
    pub fn tip_points(&self, c: Cutter, a: f64) -> Vec<(f64, f64)> {
        let all: Vec<(f64, f64)> = self.tips(c, a).into_iter().enumerate().filter(|t| t.1.is_finite()).map(|(i, t)| (self.u(i), t)).collect();
        let k = (1.0 / DU).round().max(1.0) as usize;
        all.iter().step_by(k).chain(all.last()).copied().collect()
    }

    fn u(&self, i: usize) -> f64 {
        self.u0 + i as f64 * DU
    }

    fn near(&self, u: f64) -> f64 {
        (u - self.u0) / DU
    }

    /// Lowest tip for the cutter's axis at every grid point, `a` off the part
    /// all round (the part curve is already the highest over each grid
    /// cell); infinite where a wall of the field is in the way.
    pub fn tips(&self, c: Cutter, a: f64) -> Vec<f64> {
        let h = c.grown(a).heights(0.0);
        let n = self.part.len() as i64;
        (0..n)
            .map(|i| {
                let k = h.len() as i64 - 1;
                if i - k < 0 || i + k > n - 1 {
                    return f64::INFINITY;
                }
                let mut best = 0.0f64;
                for j in (i - k).max(0)..=(i + k).min(n - 1) {
                    best = best.max(self.part[j as usize] - h[(j - i).unsigned_abs() as usize]);
                }
                best + a
            })
            .collect()
    }

    /// Thickest material over the cutter's end with the tip at `rho`.
    fn engaged(&self, heights: &[f64], i: usize, rho: f64) -> f64 {
        let k = heights.len() - 1;
        let (a, b) = (i.saturating_sub(k), (i + k).min(self.stock.len() - 1));
        (a..=b).map(|j| self.stock[j] - heights[j.abs_diff(i)]).fold(f64::NEG_INFINITY, f64::max) - rho
    }

    /// Grid points within `r` of `u` (as a whole turn there cuts them).
    fn footprint(&self, u: f64, r: f64) -> std::ops::RangeInclusive<usize> {
        let (at, k) = (self.near(u), r / DU);
        let last = self.stock.len() as f64 - 1.0;
        let a = (at - k - 1e-6).ceil().clamp(0.0, last) as usize;
        let b = (at + k + 1e-6).floor().clamp(0.0, last) as usize;
        a..=b
    }

    /// Highest material within `r` of `u`.
    fn top_over(&self, u: f64, r: f64) -> f64 {
        self.stock[self.footprint(u, r)].iter().copied().fold(0.0, f64::max)
    }

    /// A whole turn of cutter `c` at (u, rho).
    fn turn(&mut self, c: Cutter, u: f64, rho: f64) {
        let at = self.near(u);
        for j in self.footprint(u, c.r) {
            let d = ((j as f64 - at).abs() * DU).min(c.r);
            let s = &mut self.stock[j];
            *s = s.min(rho + profile_height(d, c.r, c.rc));
        }
    }

    /// The material after a path: every stretch of feeds that goes a whole
    /// turn about the axis (a ring at one place, a turn of a helix) cuts
    /// each place down to the highest the cutter stood over it within that
    /// stretch — every angle met the cutter at one of its positions, and
    /// between two points the height over a place is at most that at the
    /// ends (the cutter's end is convex).
    pub fn carve(&mut self, tp: &Toolpath, c: Cutter) {
        let Some(w) = tp.rotary.as_ref() else { return };
        let mut s = Stretch::default();
        for p in &tp.points {
            if let Some(run) = s.add(w, p) {
                self.sweep(&run, c);
            }
        }
        self.sweep(&s.run, c);
    }

    /// The cuts of the whole turns within one stretch of feeds (u, rho,
    /// angle in degrees).
    fn sweep(&mut self, run: &[(f64, f64, f64)], c: Cutter) {
        // A window starts every 1/48 turn of the way the axis went.
        const START: f64 = 360.0 / 48.0;
        let n = run.len();
        let same = |a: &(f64, f64, f64), b: &(f64, f64, f64)| (a.0 - b.0).abs() < 1e-3 && (a.1 - b.1).abs() < 1e-3;
        let mut way = f64::INFINITY;
        for s in 0..n {
            if s > 0 {
                way += (run[s].2 - run[s - 1].2).abs();
            }
            // Also where a ring at one place begins (its own window).
            let ring = s + 1 < n && same(&run[s], &run[s + 1]) && (s == 0 || !same(&run[s - 1], &run[s]));
            if way < START && !ring {
                continue;
            }
            way = 0.0;
            // The shortest window from s that covers a whole turn.
            let (mut lo, mut hi) = (run[s].2, run[s].2);
            let mut k = s;
            while k < n && hi - lo < 360.0 - 1e-6 {
                (lo, hi) = (lo.min(run[k].2), hi.max(run[k].2));
                k += 1;
            }
            if hi - lo < 360.0 - 1e-6 {
                break;
            }
            // Places with the highest tip there (u to the grid).
            let mut at: Vec<(usize, f64, f64)> = Vec::new();
            for q in &run[s..k] {
                let j = self.near(q.0).round().max(0.0) as usize;
                match at.iter_mut().find(|a| a.0 == j) {
                    Some(a) if q.1 > a.2 => (a.1, a.2) = (q.0, q.1),
                    Some(_) => {}
                    None => at.push((j, q.0, q.1)),
                }
            }
            let (umin, umax) = at.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.1), a.1.max(p.1)));
            // Only where every position reaches.
            if umax - umin > 2.0 * c.r {
                continue;
            }
            let both = self.footprint(0.5 * (umin + umax), c.r - 0.5 * (umax - umin));
            for j in both {
                let uj = self.u(j);
                let high = at.iter().map(|p| p.2 + profile_height((uj - p.1).abs().min(c.r), c.r, c.rc)).fold(f64::NEG_INFINITY, f64::max);
                let st = &mut self.stock[j];
                *st = st.min(high);
            }
        }
    }

    /// Mean height left over the round stretches by the cutter, and the free
    /// length it needs beside the part (`holder_r`: radius above the neck).
    pub fn left_and_reach(&self, c: Cutter, a: f64, holder_r: f64) -> (f64, f64) {
        let tips = self.tips(c, a);
        let h = c.heights(0.0);
        let n = self.part.len();
        let (mut left, mut count) = (0.0, 0usize);
        for i in (0..n).step_by(5).filter(|&i| self.round[i] && self.part[i].is_finite()) {
            let k = h.len() - 1;
            let low = (i.saturating_sub(k)..=(i + k).min(n - 1)).map(|j| tips[j] + h[j.abs_diff(i)]).fold(f64::INFINITY, f64::min);
            if low.is_finite() {
                left += (low - self.part[i] - a).max(0.0);
                count += 1;
            }
        }
        let w = (holder_r / DU) as usize;
        let mut reach = 0.0f64;
        for i in (0..n).step_by(25).filter(|&i| tips[i].is_finite()) {
            let high = (i.saturating_sub(w)..=(i + w).min(n - 1)).step_by(5).map(|j| self.part[j]).fold(0.0, f64::max);
            reach = reach.max(high + a - tips[i]);
        }
        (left / count.max(1) as f64, reach)
    }
}

/// Tools for roughing (end mill or bull nose up to Ø16) and finishing (ball
/// mill) of a profile: each must reach — flutes (neck) and shank beside the
/// tool, the holder above it within its stickout. Roughing: the largest;
/// finishing: the largest leaving on average at most 0.1 mm on the round
/// stretches, else the smallest; same Ø: the lowest T number. Those whose
/// holder passes `room` (chuck, stock beside the cut) come first; `false`
/// beside a tool: none does.
pub fn pick_tools<'a>(f: &Field, room: &crate::cam::holder_room::Obstacles, tools: &'a [crate::cam::tool::CuttingToolSpec]) -> (Option<Pick<'a>>, Option<Pick<'a>>) {
    let passes = |t: &crate::cam::tool::CuttingToolSpec, a: f64| Cutter::of(t).is_some_and(|c| room.cleared_by(t, &f.tip_points(c, a)));
    let (rough, finish) = pick_reaching(f, tools);
    let sure = |p: Option<&'a crate::cam::tool::CuttingToolSpec>, a: f64| p.filter(|t| passes(t, a)).map(|t| (t, true));
    let (r, e) = (sure(rough, DEFAULT_ALLOWANCE_MM), sure(finish, 0.0));
    if r.is_some() && e.is_some() {
        return (r, e);
    }
    let among = |a: f64| -> Vec<&'a crate::cam::tool::CuttingToolSpec> { tools.iter().filter(|t| passes(t, a)).collect() };
    (
        r.or_else(|| pick_reaching(f, among(DEFAULT_ALLOWANCE_MM)).0.map(|t| (t, true))).or(rough.map(|t| (t, false))),
        e.or_else(|| pick_reaching(f, among(0.0)).1.map(|t| (t, true))).or(finish.map(|t| (t, false))),
    )
}

/// A tool, and whether its holder passes chuck and stock.
pub type Pick<'a> = (&'a crate::cam::tool::CuttingToolSpec, bool);

fn pick_reaching<'a>(
    f: &Field,
    tools: impl IntoIterator<Item = &'a crate::cam::tool::CuttingToolSpec>,
) -> (Option<&'a crate::cam::tool::CuttingToolSpec>, Option<&'a crate::cam::tool::CuttingToolSpec>) {
    let tools: Vec<&'a crate::cam::tool::CuttingToolSpec> = tools.into_iter().collect();
    use crate::cam::tool::ToolKind as K;
    let reaches = |t: &crate::cam::tool::CuttingToolSpec, c: Cutter, a: f64| {
        let shank = t.mount.as_ref().map_or(0.0, |m| 0.5 * m.shank_diameter).max(c.r);
        let (_, flutes) = f.left_and_reach(c, a, shank);
        let holder = t.mount.as_ref().map(|m| m.holder_radius() + crate::cam::tool::ToolMount::RADIAL_ALLOWANCE_MM);
        let held = holder.is_none_or(|h| f.left_and_reach(c, a, h).1 <= t.reach_depth() + 1e-6);
        flutes <= t.usable_depth() + 1e-6 && held && f.tips(c, a).iter().any(|x| x.is_finite())
    };
    let better = |a: &&crate::cam::tool::CuttingToolSpec, b: &&crate::cam::tool::CuttingToolSpec| crate::cam::tool::by_work(a, b).then(a.diameter.total_cmp(&b.diameter)).then(b.id.0.cmp(&a.id.0));
    let rough = tools
        .iter()
        .copied()
        .filter(|t| matches!(t.kind.normalize(t.corner_radius), K::EndMill | K::BullNose) && t.diameter <= 16.0 + 1e-6)
        .filter(|t| Cutter::of(t).is_some_and(|c| reaches(t, c, DEFAULT_ALLOWANCE_MM)))
        .max_by(better);
    let balls: Vec<(&'a crate::cam::tool::CuttingToolSpec, f64)> = tools
        .iter()
        .copied()
        .filter(|t| t.kind.normalize(t.corner_radius) == K::BallMill)
        .filter_map(|t| Cutter::of(t).filter(|c| reaches(t, *c, 0.0)).map(|c| (t, f.left_and_reach(c, 0.0, c.r).0)))
        .collect();
    let finish = balls.iter().filter(|b| b.1 <= 0.1).map(|b| b.0).max_by(better).or_else(|| balls.iter().map(|b| b.0).min_by(|a, b| a.work_fit.cmp(&b.work_fit).then(a.diameter.total_cmp(&b.diameter)).then(a.id.0.cmp(&b.id.0))));
    (rough, finish)
}

/// The feeds of a path between rapids, as (u, rho, angle in degrees) with
/// the point they start from: what [`Field::sweep`] cuts, the same for the
/// path, its check and its maker.
#[derive(Default)]
struct Stretch {
    run: Vec<(f64, f64, f64)>,
    last: Option<(f64, f64, f64)>,
}

impl Stretch {
    /// Takes the next point; a stretch it ends is returned.
    fn add(&mut self, w: &crate::cam::wrap::WrapAxis, p: &ToolpathPoint) -> Option<Vec<(f64, f64, f64)>> {
        let Some(th) = p.rotary_deg else {
            self.last = None;
            return Some(std::mem::take(&mut self.run));
        };
        let (u, _, rho) = w.cylindrical(p.position);
        let ended = if p.motion == MotionType::Feed {
            if self.run.is_empty() {
                self.run.extend(self.last);
            }
            self.run.push((u, rho, th));
            None
        } else {
            Some(std::mem::take(&mut self.run))
        };
        self.last = Some((u, rho, th));
        ended.filter(|r| !r.is_empty())
    }
}

/// What a path is made with.
#[derive(Debug, Clone, Copy)]
pub struct TurnCut {
    pub cutter: Cutter,
    pub wrap: WrapCut,
    /// Finishing down to the part; else roughing with this allowance.
    pub finish: bool,
    pub allowance: f64,
    /// Finishing: distance of the rings along the profile (0: by the ridges).
    pub ring_step: f64,
}

/// Levels, rings and the path. `stock`: the material before it.
pub fn turning_toolpath(job: &WrapJob, cut: &TurnCut, field: &mut Field) -> Result<(Vec<ToolpathPoint>, usize), WrapError> {
    let safe_r = field.top.max(job.clear_radius()) + cut.wrap.safe.max(1.0);
    let mut t = Turner {
        e: Emit { w: &job.axis, cut: &cut.wrap, out: Vec::new(), at: None },
        heights: cut.cutter.heights(0.0),
        cutter: cut.cutter,
        start: cut.wrap.phi_window.map_or(0.0, |x| x.0),
        endless: cut.wrap.phi_window.is_none(),
        safe_r,
        follows: 0,
    };
    if let Some((a, b)) = cut.wrap.phi_window {
        if b - a < TAU - 1e-9 {
            return Err(WrapError::AxisTravel(360.0));
        }
    }
    if cut.wrap.stepdown <= 0.0 || cut.wrap.stepover <= 0.0 {
        return Err(WrapError::InvalidGeometry);
    }
    let last = field.tips(cut.cutter, if cut.finish { 0.0 } else { cut.allowance });
    if !last.iter().any(|t| t.is_finite()) {
        return Err(WrapError::ToolTooWide);
    }
    let levels = if cut.finish {
        // Only where the roughing left too much for one ring.
        let thick: Vec<bool> = (0..last.len()).map(|i| last[i].is_finite() && field.engaged(&t.heights, i, last[i]) > FINISH_MAX).collect();
        let over = field.tips(cut.cutter, cut.allowance);
        let n = t.layers(field, &over, cut, Some(&thick));
        t.finish(field, &last, cut);
        n
    } else {
        t.layers(field, &last, cut, None)
    };
    t.leave(field);
    if let Some((u, phi, _)) = t.e.at {
        t.e.push(u, phi, safe_r, true, MoveRole::RapidTraverse, 0.0);
    }
    Ok((t.e.out, levels))
}

struct Turner<'a> {
    e: Emit<'a>,
    heights: Vec<f64>,
    cutter: Cutter,
    /// Angle of the seam [rad]; every ring goes one turn from or back to it.
    start: f64,
    /// The axis has no limits (accepted 2026-12-11): it turns one way only,
    /// as on a lathe — rings on from where it stands, ramps as a helix,
    /// the finishing one helix along the profile; no seam.
    endless: bool,
    safe_r: f64,
    /// Points pushed by [`Turner::follow`] since the last ring.
    follows: usize,
}

/// Stretches of `true` (gaps of up to `gap` points are bridged).
fn runs(on: &[bool], gap: usize) -> Vec<(usize, usize)> {
    let mut out: Vec<(usize, usize)> = Vec::new();
    for i in (0..on.len()).filter(|&i| on[i]) {
        match out.last_mut() {
            Some(r) if i - r.1 <= gap + 1 => r.1 = i,
            _ => out.push((i, i)),
        }
    }
    out
}

impl Turner<'_> {
    /// Angle at the end of a turn begun at the current one.
    fn other_side(&self) -> f64 {
        let at = self.e.at.map_or(self.start, |p| p.1);
        if self.endless {
            return at + TAU;
        }
        if (at - self.start).abs() < 1.0 { self.start + TAU } else { self.start }
    }

    /// One turn at the place the tool is.
    fn ring(&mut self, f: &mut Field) {
        let Some((u, _, rho)) = self.e.at else { return };
        let to = self.other_side();
        let feed = self.e.cut.feed;
        self.e.move_to(u, to, rho, false, MoveRole::Cut, feed);
        f.turn(self.cutter, u, rho);
        self.follows = 0;
    }

    /// Down to `rho` on a ramp to and fro along the ring.
    fn ramp(&mut self, rho: f64) {
        let Some((u, phi, from)) = self.e.at else { return };
        let drop = from - rho;
        if drop < 1e-6 {
            return;
        }
        let slope = self.e.cut.ramp_slope.clamp(0.01, 1.0);
        if self.endless {
            // On as the axis turns: a helix down, on the smaller circle.
            let feed = self.e.cut.plunge_feed;
            self.e.move_to(u, phi + drop / slope / rho.max(0.1), rho, false, MoveRole::Plunge, feed);
            return;
        }
        let side = if self.other_side() > phi { 1.0 } else { -1.0 };
        // On the smaller circle, so never steeper than asked.
        let arc = (drop / slope).clamp(2.0, 20.0).min(0.5 * TAU * rho);
        let legs = 2 * ((drop / slope / (2.0 * arc)).ceil().max(1.0) as usize);
        let feed = self.e.cut.plunge_feed;
        for k in 1..=legs {
            let r = from - drop * k as f64 / legs as f64;
            let p = if k % 2 == 1 { phi + side * arc / rho } else { phi };
            self.e.move_to(u, p, r, false, MoveRole::Plunge, feed);
        }
    }

    /// Out along the tool axis at feed until clear of the material within
    /// the cutter's radius (a ball's side stands in what its rings left).
    fn leave(&mut self, f: &Field) {
        let Some((u, phi, rho)) = self.e.at else { return };
        let out = (f.top_over(u, self.cutter.r) + AIR).min(self.safe_r);
        if out > rho + 1e-6 {
            let feed = self.e.cut.feed;
            self.e.push(u, phi, out, false, MoveRole::Retract, feed);
        }
    }

    /// Over the stock to (u, seam), down to just above the material within
    /// the cutter's radius there.
    fn approach(&mut self, f: &Field, i: usize, rho: f64) {
        let phi = match self.e.at {
            // Endless: where the axis stands (no turn back to a seam).
            Some((_, p, _)) if self.endless => p,
            Some((_, p, _)) if (p - self.start).abs() > 1.0 => self.start + TAU,
            _ => self.start,
        };
        self.leave(f);
        self.e.traverse(f.u(i), phi, self.safe_r);
        let free = (f.top_over(f.u(i), self.cutter.r) + AIR).max(rho).min(self.safe_r);
        self.e.push(f.u(i), phi, free, true, MoveRole::Approach, 0.0);
    }

    /// The material over `tips` in levels, each following the profile where
    /// it rises above the level. Returns the number of levels.
    fn layers(&mut self, f: &mut Field, tips: &[f64], cut: &TurnCut, only: Option<&[bool]>) -> usize {
        let wanted = |i: usize| tips[i].is_finite() && only.is_none_or(|o| o[i]);
        let low = (0..tips.len()).filter(|&i| wanted(i)).map(|i| tips[i]).fold(f64::INFINITY, f64::min);
        let top = (0..tips.len())
            .filter(|&i| wanted(i))
            .map(|i| tips[i] + f.engaged(&self.heights, i, tips[i]))
            .fold(0.0, f64::max);
        if !(top > low + 0.02) {
            return 0;
        }
        let n = ((top - low) / cut.wrap.stepdown - 1e-6).ceil().max(1.0) as usize;
        let ae = cut.wrap.stepover.min(1.6 * cut.cutter.r);
        let mut used = 0;
        for k in 1..=n {
            let level = top - (top - low) * k as f64 / n as f64;
            let tip = |i: usize| tips[i].max(level);
            let on: Vec<bool> = (0..tips.len()).map(|i| wanted(i) && f.engaged(&self.heights, i, tip(i)) > 0.05).collect();
            let mut any = false;
            // Gaps narrower than a station's spacing are crossed at feed
            // (links run over the highest tip between).
            for (a, b) in runs(&on, (ae / DU) as usize) {
                // From the side nearer to the tool.
                let here = self.e.at.map_or(b as f64, |p| f.near(p.0));
                let back = (here - b as f64).abs() < (here - a as f64).abs();
                let order: Vec<usize> = if back { (a..=b).rev().collect() } else { (a..=b).collect() };
                let order: Vec<usize> = order.into_iter().filter(|&i| tips[i].is_finite()).collect();
                let mut stations: Vec<usize> = Vec::new();
                for w in 0..order.len() {
                    let i = order[w];
                    let next = order.get(w + 1).copied();
                    let due = match (stations.last(), next) {
                        (None, _) | (_, None) => true,
                        (Some(&s), Some(nx)) => nx.abs_diff(s) as f64 * DU > ae || (tip(nx) - tip(s)).abs() > STAIR,
                    };
                    if due && stations.last() != Some(&i) {
                        stations.push(i);
                    }
                }
                for (q, &i) in stations.iter().enumerate() {
                    let rho = tip(i);
                    // Already down to it by the rings before.
                    if q > 0 && f.engaged(&self.heights, i, rho) < 0.01 {
                        continue;
                    }
                    let linked = self.e.at.filter(|_| q > 0 && any).map(|p| (f.near(p.0).round() as usize, p.1, p.2));
                    match linked {
                        Some((j, phi, r0)) => {
                            let span = i.min(j)..=i.max(j);
                            let high = span.clone().map(tip).fold(r0.max(rho), f64::max);
                            // No more than a stepdown along the way.
                            let over = span.map(|k| f.engaged(&self.heights, k, high)).fold(0.0, f64::max);
                            let high = high + (over - cut.wrap.stepdown).max(0.0);
                            let feed = self.e.cut.feed;
                            if high.is_finite() {
                                if high > r0 + 1e-9 {
                                    self.e.move_to(f.u(j), phi, high, false, MoveRole::Cut, feed);
                                }
                                self.e.move_to(f.u(i), phi, high, false, MoveRole::Cut, feed);
                            } else {
                                self.approach(f, i, rho);
                            }
                        }
                        None => self.approach(f, i, rho),
                    }
                    any = true;
                    // More over the cutter than a stepdown (rings of the level
                    // before stood higher on a slope): rings between.
                    loop {
                        let over = f.engaged(&self.heights, i, rho);
                        if over <= cut.wrap.stepdown + 1e-6 {
                            break;
                        }
                        let mid = rho + over - cut.wrap.stepdown;
                        self.ramp(mid);
                        self.ring(f);
                    }
                    self.ramp(rho);
                    self.ring(f);
                }
            }
            used += any as usize;
        }
        used
    }

    /// Rings along the profile, evenly spaced on it.
    fn finish(&mut self, f: &mut Field, tips: &[f64], cut: &TurnCut) {
        let r = cut.cutter.rc.max(0.2);
        let step = if cut.ring_step > 1e-6 { cut.ring_step } else { 2.0 * (2.0 * r * SCALLOP).sqrt() }.clamp(0.05, 1.5 * cut.cutter.r);
        let reach = (cut.cutter.r / DU) as usize;
        let n = tips.len();
        // Where the cutter stands beside a round stretch with stock on it.
        let mut on = vec![false; n];
        for (a, b) in runs(&f.round, 0) {
            for o in &mut on[a.saturating_sub(reach)..=(b + reach).min(n - 1)] {
                *o = true;
            }
        }
        for i in 0..n {
            on[i] = on[i] && tips[i].is_finite() && f.engaged(&self.heights, i, tips[i]) > 0.005;
        }
        let h = self.heights.clone();
        let k = h.len() - 1;
        for (a, b) in runs(&on, (2.0 / DU) as usize) {
            let here = self.e.at.map_or(b as f64, |p| f.near(p.0));
            let back = (here - b as f64).abs() < (here - a as f64).abs();
            let order: Vec<usize> = if back { (a..=b).rev().collect() } else { (a..=b).collect() };
            let order: Vec<usize> = order.into_iter().filter(|&i| tips[i].is_finite()).collect();
            let Some(&first) = order.first() else { continue };
            // Rings along the tip curve: (place in `order`, u, rho).
            let mut st: Vec<(f64, f64, f64)> = vec![(0.0, f.u(first), tips[first])];
            let mut left = step;
            for (w, s) in order.windows(2).enumerate() {
                let (p, q) = ((f.u(s[0]), tips[s[0]]), (f.u(s[1]), tips[s[1]]));
                let len = (q.0 - p.0).plane_len(q.1 - p.1);
                let mut done = 0.0;
                while len - done >= left {
                    done += left;
                    let t = done / len;
                    st.push((w as f64 + t, p.0 + (q.0 - p.0) * t, p.1 + (q.1 - p.1) * t));
                    left = step;
                }
                left -= len - done;
            }
            let last = *order.last().unwrap();
            st.push(((order.len() - 1) as f64, f.u(last), tips[last]));
            // Where more than two ridges would stand (a sharp turn of the
            // profile), one ring more: at the place that reaches lowest there.
            let place: std::collections::HashMap<usize, usize> = order.iter().enumerate().map(|(w, i)| (*i, w)).collect();
            let (lo, hi) = (a.saturating_sub(k), (b + k).min(f.stock.len() - 1));
            for _ in 0..4 {
                let mut g = f.clone();
                for q in &st {
                    g.turn(self.cutter, q.1, q.2);
                }
                let mut add: Vec<usize> = Vec::new();
                for i in lo..=hi {
                    let best = (i.saturating_sub(k)..=(i + k).min(f.stock.len() - 1))
                        .filter(|j| place.contains_key(j))
                        .map(|j| (j, tips[j] + h[j.abs_diff(i)]))
                        .min_by(|x, y| x.1.total_cmp(&y.1));
                    if let Some((j, low)) = best {
                        if g.stock[i] - low > 2.0 * SCALLOP && !add.contains(&j) {
                            add.push(j);
                        }
                    }
                }
                if add.is_empty() {
                    break;
                }
                st.extend(add.into_iter().map(|j| (place[&j] as f64, f.u(j), tips[j])));
                st.sort_by(|x, y| x.0.total_cmp(&y.0));
                st.dedup_by(|x, y| (x.1 - y.1).abs() < 1e-6 && (x.2 - y.2).abs() < 1e-6);
            }
            // Along the tip curve, a ring at each.
            self.approach(f, first, tips[first]);
            self.ramp(tips[first]);
            self.ring(f);
            if self.endless {
                self.helix(f, &order, &st, tips);
                continue;
            }
            let mut phi = self.e.at.map_or(self.start, |p| p.1);
            let mut next = 1;
            for (w, s) in order.windows(2).enumerate() {
                while next < st.len() && st[next].0 <= (w + 1) as f64 + 1e-9 {
                    let (_, u, rho) = st[next];
                    self.follow(u, phi, rho);
                    self.ring(f);
                    phi = self.e.at.map_or(phi, |p| p.1);
                    next += 1;
                }
                if next < st.len() {
                    self.follow(f.u(s[1]), phi, tips[s[1]]);
                }
            }
        }
    }

    /// Endless axis: from the ring at the first station one helix along the
    /// tip curve, a turn from each station to the next (the axis never
    /// stands), and a ring at the last. `st`: (place in `order`, u, rho).
    fn helix(&mut self, f: &mut Field, order: &[usize], st: &[(f64, f64, f64)], tips: &[f64]) {
        let Some((_, mut phi, _)) = self.e.at else { return };
        let feed = self.e.cut.feed;
        for k in 1..st.len() {
            let (a, b) = (st[k - 1], st[k]);
            let span = (b.0 - a.0).max(1e-9);
            let base = phi;
            // Through the tip curve's points between the two stations.
            let first = (a.0.floor() as usize + 1).min(order.len());
            for (w, &i) in order.iter().enumerate().skip(first) {
                if w as f64 >= b.0 - 1e-9 {
                    break;
                }
                self.e.move_to(f.u(i), base + TAU * (w as f64 - a.0) / span, tips[i], false, MoveRole::Cut, feed);
            }
            phi = base + TAU;
            self.e.move_to(b.1, phi, b.2, false, MoveRole::Cut, feed);
        }
        self.ring(f);
        // The material as the check sees it: the whole stretch of feeds.
        let from = self.e.out.iter().rposition(|p| p.motion != MotionType::Feed).unwrap_or(0);
        let mut s = Stretch::default();
        let mut run = Vec::new();
        for p in &self.e.out[from..] {
            if let Some(r) = s.add(self.e.w, p) {
                run = r;
            }
        }
        if s.run.len() > run.len() {
            run = s.run;
        }
        f.sweep(&run, self.cutter);
    }

    /// Along the profile at a standing part; straight stretches in one move.
    fn follow(&mut self, u: f64, phi: f64, rho: f64) {
        let feed = self.e.cut.feed;
        let n = self.e.out.len();
        if n >= 2 {
            let (a, b) = (self.e.w.cylindrical(self.e.out[n - 2].position), self.e.w.cylindrical(self.e.out[n - 1].position));
            let (x, y) = ((b.0 - a.0, b.2 - a.2), (u - b.0, rho - b.2));
            let straight = (x.0 * y.1 - x.1 * y.0).abs() < 1e-7 && x.0 * y.0 + x.1 * y.1 > 0.0;
            if self.follows >= 2 && straight {
                self.e.out.pop();
                self.follows -= 1;
            }
        }
        self.e.push(u, phi, rho, false, MoveRole::Cut, feed);
        self.follows += 1;
    }
}

/// Check of a path against part and material, independent of how it was
/// made: the tool radial at every point; never below the part's envelope and
/// never over the jaws; no more than `stepdown` of material over the cutter's
/// end (the finishing rings up to [`FINISH_MAX`]); down into material only on
/// a ramp no steeper than `slope`, or with a round end into a layer the
/// finishing takes anyway; rapids above the material, sideways only outside
/// the stock. `field`: the material before; after it the path is cut out.
pub fn check_turned_path(tp: &Toolpath, c: Cutter, stepdown: f64, slope: f64, finish: bool, field: &mut Field) -> Option<String> {
    const Q: f64 = 2e-3;
    let Some(w) = tp.rotary.as_ref() else {
        return Some(t!("wrap.check.no_axis").into());
    };
    let at = |p: glam::DVec3| format!("({:.2}, {:.2}, {:.2})", p.x, p.y, p.z);
    let tips = field.tips(c, 0.0);
    let inner = Cutter { r: (c.r - SLIVER).max(0.5 * c.r), rc: c.rc.min((c.r - SLIVER).max(0.5 * c.r)) }.heights(0.0);
    let limit = if finish { stepdown.max(FINISH_MAX) } else { stepdown };
    let mut turns: Option<(f64, f64, f64, f64)> = None;
    let mut prev: Option<(f64, f64, f64)> = None;
    let mut depth_at: Option<(f64, f64, f64)> = None;
    let mut stretch = Stretch::default();
    for (i, p) in tp.points.iter().enumerate() {
        // A stretch of feeds ended: its whole turns (a helix) cut.
        if let Some(run) = stretch.add(w, p) {
            field.sweep(&run, c);
            depth_at = None;
        }
        let (Some(axis), Some(th)) = (tp.tool_axis_at(i), p.rotary_deg) else {
            return Some(t!("wrap.check.no_angle", at = at(p.position)));
        };
        let (u, phi, rho) = w.cylindrical(p.position);
        if rho > 1e-9 && (axis - w.radial(phi)).length() > 5e-5 {
            return Some(t!("wrap.check.not_radial", at = at(p.position)));
        }
        let k = field.near(u);
        // Beside the field only free air outside the stock.
        let inside = k >= -0.5 && k <= tips.len() as f64 - 0.5;
        let tip = if inside { tips[(k.floor().max(0.0) as usize).min(tips.len() - 1)].min(tips[(k.ceil().max(0.0) as usize).min(tips.len() - 1)]) } else { f64::INFINITY };
        let outside = rho >= field.top + AIR - Q;
        // The jaws may reach further out than the stock: the fixture check.
        if !outside && rho < tip - 0.02 {
            return Some(t!("turning.check.part", depth = if tip.is_finite() { format!("{:.2}", tip - rho) } else { "∞".into() }, at = at(p.position)));
        }
        let (lateral, r0) = prev.map_or((0.0, rho), |(u0, p0, r0)| {
            let d = (th - p0).to_radians().abs();
            ((u - u0).plane_len(r0.min(rho) * d), r0)
        });
        let cut = if !inside {
            f64::NEG_INFINITY
        } else {
            match depth_at {
                Some((a, b, d)) if (a - u).abs() < 1e-4 && (b - rho).abs() < 1e-4 => d,
                _ => field.engaged(&inner, k.round().max(0.0) as usize, rho),
            }
        };
        depth_at = Some((u, rho, cut));
        match p.motion {
            MotionType::Rapid => {
                // Sideways only outside the stock; along the tool axis above
                // the material within the cutter's radius.
                let high = field.top + AIR - Q;
                let clear = !inside || rho.min(r0) >= field.top_over(u, c.r) + AIR - 0.05;
                if (lateral > Q && (rho < high || r0 < high)) || !clear {
                    return Some(t!("wrap.check.rapid_in_stock", at = at(p.position)));
                }
            }
            MotionType::Feed => {
                if cut > limit + 0.1 {
                    return Some(t!("wrap.check.over_stepdown", depth = format!("{cut:.2}"), limit = format!("{limit:.2}"), at = at(p.position)));
                }
                let down = r0 - rho;
                let thin = finish && c.rc > 0.5 * c.r && cut <= FINISH_MAX + 0.1;
                if down > Q && cut > 0.02 && !thin && down > slope * lateral * 1.05 + Q {
                    return Some(t!("wrap.check.plunge", at = at(p.position)));
                }
            }
        }
        turns = match turns {
            Some((u0, r1, lo, hi)) if p.motion == MotionType::Feed && (u - u0).abs() < 1e-3 && (rho - r1).abs() < 1e-3 => {
                let (lo2, hi2) = (lo.min(th), hi.max(th));
                if hi - lo < 359.99 && hi2 - lo2 >= 359.99 {
                    field.turn(c, u0, r1);
                    depth_at = None;
                }
                Some((u0, r1, lo2, hi2))
            }
            _ => Some((u, rho, th, th)),
        };
        prev = Some((u, th, rho));
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::wrap::WrapAxis;
    use glam::DVec3;

    /// Cylinder r 15 (u 0…30), cove down to r 10 (30…50), ball up to r 20
    /// (50…80), cylinder r 12 (80…100); jaws at u 0, free end at 100.
    fn profile() -> TurnProfile {
        let mut pts = Vec::new();
        for k in 0..=1000 {
            let u = k as f64 * 0.1;
            let r = match u {
                u if u < 30.0 => 15.0,
                u if u < 50.0 => 10.0 + 5.0 * ((u - 40.0) / 10.0).powi(2),
                u if u < 80.0 => 12.0 + (225.0 - (u - 65.0).powi(2)).max(0.0).sqrt() * 8.0 / 15.0,
                _ => 12.0,
            };
            pts.push((u, r));
        }
        TurnProfile { pts: simplify(&pts, 0.002), round: vec![(0.0, 100.0)] }
    }

    fn job(flip: f64) -> WrapJob {
        let p = profile();
        let p = if flip > 0.0 { p } else { p.mirrored() };
        let rings = if flip > 0.0 { vec![vec![(0.0, 0.0), (100.0, 0.0), (100.0, TAU), (0.0, TAU)]] } else { vec![vec![(-100.0, 0.0), (0.0, 0.0), (0.0, TAU), (-100.0, TAU)]] };
        WrapJob {
            geom: crate::cam::feature::WrapGeom {
                axis_point: DVec3::new(0.0, 0.0, 80.0),
                axis_dir: DVec3::X * flip,
                e1: DVec3::Z,
                floor_radius: 10.0,
                outer_radius: 20.0,
                full_round: true,
                rings,
                mantle: Some(if flip > 0.0 { (false, true) } else { (true, false) }),
                profile: Some(p),
                flanks: false,
                flank_deg: None,
                tube_end: Vec::new(),
            },
            axis: WrapAxis::new(DVec3::new(0.0, 0.0, 80.0), DVec3::X, DVec3::Z).unwrap(),
            stock_radius: 22.0,
            limits_deg: None,
            material: None,
            stock_span: Some((-10.0, 102.0)),
            cleared: None,
            turned: None,
            room: None, bore: 0.0,
        }
    }

    fn cut(r: f64, finish: bool) -> TurnCut {
        TurnCut {
            cutter: Cutter { r, rc: if finish { r } else { 0.0 } },
            wrap: WrapCut {
                tool_radius: r,
                stepover: if finish { 1.0 } else { 0.8 * r },
                stepdown: if finish { 1.0 } else { 2.0 },
                top_radius: 22.0,
                clear_radius: 22.0,
                safe: 5.0,
                feed: 1000.0,
                plunge_feed: 300.0,
                ramp_slope: 0.1,
                chord_tol: 0.01,
                phi_window: None,
            },
            finish,
            allowance: if finish { 0.0 } else { DEFAULT_ALLOWANCE_MM },
            ring_step: 0.0,
        }
    }

    fn path(job: &WrapJob, pts: Vec<ToolpathPoint>) -> Toolpath {
        let mut tp = Toolpath::new(crate::scene::object_id::ToolpathId(1), "t", pts);
        tp.rotary = Some(job.axis);
        tp
    }

    #[test]
    fn envelope_of_a_cone_is_its_line() {
        // A cone from r 10 at u 0 to r 20 at u 10, as triangles with their
        // corners on it.
        let tris = vec![[(0.0, 10.0), (10.0, 20.0), (0.0, 9.0)], [(0.0, 9.0), (10.0, 20.0), (10.0, 19.0)]];
        let p = TurnProfile::from_triangles(&tris).unwrap();
        for u in [0.0, 2.5, 5.0, 9.99] {
            let want = 10.0 + u;
            assert!((p.at(u) - want).abs() < 0.015, "u {u}: {}", p.at(u));
        }
        assert!(p.pts.len() <= 4, "{:?}", p.pts);
    }

    /// Roughing leaves the allowance and no more than a stair, finishing
    /// takes the rest; both pass the check; neither touches the part or
    /// goes over the jaws; the same from the other end of the axis, and
    /// with the axis endless (one way only, the finishing a helix) or
    /// within limits (to and fro).
    #[test]
    fn baluster_profile_is_roughed_and_finished() {
        for (flip, window) in [(1.0, None), (-1.0, None), (1.0, Some((-std::f64::consts::PI, std::f64::consts::PI)))] {
            let job = job(flip);
            let mut f = Field::new(&job).unwrap();
            let cut = |r: f64, finish: bool| {
                let mut c = cut(r, finish);
                c.wrap.phi_window = window;
                c
            };
            let one_way = |tp: &Toolpath| {
                let th: Vec<f64> = tp.points.iter().filter_map(|p| p.rotary_deg).collect();
                let (up, down) = th.windows(2).fold((false, false), |a, w| (a.0 || w[1] > w[0] + 1e-9, a.1 || w[1] < w[0] - 1e-9));
                !(up && down)
            };
            let rough = cut(5.0, false);
            let (pts, levels) = turning_toolpath(&job, &rough, &mut f.clone()).unwrap();
            assert!(levels >= 4, "{levels}");
            let tp = path(&job, pts);
            assert_eq!(one_way(&tp), window.is_none(), "flip {flip} window {window:?}");
            let mut check = f.clone();
            assert_eq!(check_turned_path(&tp, rough.cutter, 2.0, 0.1, false, &mut check), None);
            // Lowest surface the cutter reaches at each place.
            let reach = |f: &Field, c: Cutter, a: f64| -> Vec<f64> {
                let (tips, h) = (f.tips(c, a), c.heights(0.0));
                let k = h.len() - 1;
                (0..tips.len()).map(|i| (i.saturating_sub(k)..=(i + k).min(tips.len() - 1)).map(|j| tips[j] + h[j.abs_diff(i)]).fold(f64::INFINITY, f64::min)).collect()
            };
            let low = reach(&f, rough.cutter, 0.5);
            f.carve(&tp, rough.cutter);
            // Both ways the part lies at u 0…100 of the machine axis, jaws at 0.
            let part = |u: f64| profile().at(u);
            for i in (0..f.stock.len()).step_by(10) {
                let u = f.u(i);
                let (local, s) = (u, f.stock[i]);
                if (0.0..=100.0).contains(&local) {
                    assert!(s >= part(u) + 0.5 - 0.02, "u {u}: {s} over {}", part(u));
                }
                if (6.0..=100.0).contains(&local) {
                    assert!(s <= low[i] + 2.1, "u {u}: {s} over {}", low[i]);
                }
                if (s - check.stock[i]).abs() > 1e-9 {
                    panic!("check and carve differ at u {u}: {s} / {}", check.stock[i]);
                }
            }
            let fin = cut(3.0, true);
            let (pts, _) = turning_toolpath(&job, &fin, &mut f.clone()).unwrap();
            let tp = path(&job, pts);
            assert_eq!(one_way(&tp), window.is_none(), "flip {flip} window {window:?}");
            assert_eq!(check_turned_path(&tp, fin.cutter, 1.0, 0.1, true, &mut f.clone()), None);
            let low = reach(&f, fin.cutter, 0.0);
            f.carve(&tp, fin.cutter);
            for i in (0..f.stock.len()).step_by(10) {
                let u = f.u(i);
                let local = u;
                if (3.5..=100.0).contains(&local) {
                    assert!(f.stock[i] >= part(u) - 0.02, "u {u}: into the part");
                    let left = f.stock[i] - low[i].max(part(u));
                    // Ridges of 0.02 mm, steep walls seen on the 0.02 mm grid.
                    assert!(left <= 0.08, "u {u}: {left:.3} left");
                }
            }
            for p in &tp.points {
                let (u, _, rho) = job.axis.cylindrical(p.position);
                assert!(u >= 3.0 - 1e-6 || rho > 22.0, "over the jaws at u {u}");
            }
        }
    }

    /// The check refuses a path into the part and a plunge into material.
    #[test]
    fn check_finds_gouge_and_plunge() {
        let job = job(1.0);
        let f = Field::new(&job).unwrap();
        let c = Cutter { r: 3.0, rc: 3.0 };
        let w = job.axis;
        let pt = |u: f64, rho: f64, rapid: bool| {
            let m = if rapid { MotionType::Rapid } else { MotionType::Feed };
            let mut p = ToolpathPoint::xyz(w.point_at(u, 0.0, rho), m).with_rotary(Some(0.0));
            if !rapid {
                p.feed_rate = Some(500.0);
            }
            p
        };
        let into = path(&job, vec![pt(20.0, 30.0, true), pt(20.0, 23.6, true), pt(20.0, 14.0, false)]);
        assert!(check_turned_path(&into, c, 10.0, 0.1, false, &mut f.clone()).is_some_and(|m| m.contains("14") || !m.is_empty()));
        let plunge = path(&job, vec![pt(20.0, 30.0, true), pt(20.0, 23.6, true), pt(20.0, 21.0, false)]);
        assert!(check_turned_path(&plunge, c, 10.0, 0.1, false, &mut f.clone()).is_some());
    }
}

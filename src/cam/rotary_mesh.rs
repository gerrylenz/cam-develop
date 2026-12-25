//! Rundum 3D (4-axis simultaneous, step 1 of the plan 2026-12-20): a part
//! given as triangles — an STL relief, or the tessellation of a B-Rep with
//! free-form faces — machined all round on the rotary axis, the tool always
//! radial (its axis through the rotary axis).
//!
//! The part is seen as a radial map: for each cell in (u along the axis,
//! φ about it) the largest distance ρ of the part from the axis. A radial
//! cutter at (u₀, φ₀) sees a part point (u, φ, ρ) at the lateral offset
//! (u − u₀, ρ·sin(φ − φ₀)) from its axis and the height ρ·cos(φ − φ₀) along
//! it; the tip stands as far out as the highest point under the cutter's
//! profile demands — the drop-cutter of [`crate::cam::threed_finishing::top_map`]
//! in cylindrical coordinates. Cells count at their point nearest the tool
//! axis and highest (the safe side), as there.
//!
//! Paths: finishing as rings round the part (one helix when the axis turns
//! endlessly, else rings to and fro within its travel), roughing in radial
//! levels from the stock down to the part plus allowance, each level a
//! helix following the part where it rises above the level. Points in the
//! part frame with their rotary angle ([`crate::cam::wrap::Emit`]).

use crate::geometry::portable::PlaneLength;
use glam::DVec3;
use std::f64::consts::TAU;

use crate::cam::threed_finishing::top_map::profile_height;
use crate::cam::toolpath::{MoveRole, ToolpathPoint};
use crate::cam::turning::Cutter;
use crate::cam::wrap::{Emit, WrapAxis, WrapCut, WrapError};

/// Rows of the map per block of the coarse column maxima.
const BLOCK: usize = 8;
/// Distance of the path samples along a ring at the part [mm].
const SAMPLE_MM: f64 = 0.2;
/// Above the material before a ramp starts [mm] (as in profile turning:
/// clear of the rest material's cells).
const AIR: f64 = 1.5;

/// Largest distance of the part from the axis per (u, φ) cell.
#[derive(Debug, Clone)]
pub struct RadialMap {
    u0: f64,
    du: f64,
    nu: usize,
    nphi: usize,
    /// Row-major by u: `rho[i * nphi + j]`; 0 where there is no part.
    rho: Vec<f32>,
    /// Per block of [`BLOCK`] u rows and per φ column: the largest ρ.
    block: Vec<f32>,
    /// Per block of [`BLOCK`] u rows: the largest ρ all round.
    ring: Vec<f32>,
    top: f64,
}

impl RadialMap {
    /// Map of world triangles about `axis`, cells about `cell` mm along the
    /// axis and round it at the part's largest radius. `None` without
    /// triangles.
    pub fn from_triangles(tris: &[[DVec3; 3]], axis: &WrapAxis, cell: f64) -> Option<Self> {
        let cell = cell.max(0.02);
        let (mut u_lo, mut u_hi, mut top) = (f64::INFINITY, f64::NEG_INFINITY, 0.0f64);
        for p in tris.iter().flatten() {
            let (u, _, r) = axis.cylindrical(*p);
            u_lo = u_lo.min(u);
            u_hi = u_hi.max(u);
            top = top.max(r);
        }
        if !(u_hi > u_lo) || top <= 0.0 {
            return None;
        }
        let nu = ((u_hi - u_lo) / cell).ceil() as usize + 1;
        let nphi = ((TAU * top / cell).ceil() as usize).clamp(64, 20_000);
        let mut m = Self { u0: u_lo, du: cell, nu, nphi, rho: vec![0.0; nu * nphi], block: Vec::new(), ring: Vec::new(), top: 0.0 };
        // Samples at most half a cell apart in 3D; each raised by half a
        // sample step (the surface between samples).
        let step = 0.5 * cell.min(TAU * top / nphi as f64);
        for &[a, b, c] in tris {
            // In lines along the longest edge (p q), a step apart towards
            // the corner r opposite it: samples as many as the area needs
            // (a long sliver along the bar is no square of its length).
            let (p, q, r) = [(a, b, c), (b, c, a), (c, a, b)]
                .into_iter()
                .max_by(|x, y| (x.1 - x.0).length_squared().total_cmp(&(y.1 - y.0).length_squared()))
                .unwrap_or((a, b, c));
            let base = q - p;
            let len = base.length();
            let h = if len > 1e-12 { base.cross(r - p).length() / len } else { (r - p).length() };
            let lines = (h / step).ceil().max(1.0) as usize;
            for k in 0..=lines {
                let f = k as f64 / lines as f64;
                let (s0, s1) = (p + (r - p) * f, q + (r - q) * f);
                let n = (len * (1.0 - f) / step).ceil().max(1.0) as usize;
                for j in 0..=n {
                    let (u, phi, rho) = axis.cylindrical(s0 + (s1 - s0) * (j as f64 / n as f64));
                    m.raise(u, phi, rho + 0.5 * step);
                }
            }
        }
        m.top = m.rho.iter().copied().fold(0.0f32, f32::max) as f64;
        let nb = nu.div_ceil(BLOCK);
        m.block = vec![0.0; nb * nphi];
        for i in 0..nu {
            for j in 0..nphi {
                let k = (i / BLOCK) * nphi + j;
                m.block[k] = m.block[k].max(m.rho[i * nphi + j]);
            }
        }
        m.ring = (0..nb).map(|b| m.block[b * nphi..(b + 1) * nphi].iter().copied().fold(0.0f32, f32::max)).collect();
        Some(m)
    }

    fn dphi(&self) -> f64 {
        TAU / self.nphi as f64
    }

    fn col(&self, phi: f64) -> usize {
        ((phi.rem_euclid(TAU) / self.dphi()).floor() as usize).min(self.nphi - 1)
    }

    fn raise(&mut self, u: f64, phi: f64, r: f64) {
        let i = ((u - self.u0) / self.du).floor();
        if i < 0.0 || i as usize >= self.nu {
            return;
        }
        let k = i as usize * self.nphi + self.col(phi);
        if r as f32 > self.rho[k] {
            self.rho[k] = r as f32;
        }
    }

    /// Largest distance of the part from the axis [mm].
    pub fn top(&self) -> f64 {
        self.top
    }

    /// The cells: first u (lower edge), cell length along the axis, rows,
    /// columns round it (column j covers φ from j·2π/nphi) and the radii,
    /// row-major by u (0: no part).
    pub fn cells(&self) -> (f64, f64, usize, usize, &[f32]) {
        (self.u0, self.du, self.nu, self.nphi, &self.rho)
    }

    /// How far a cell's radius stands above the surface it was sampled
    /// from (half a sample step, see [`Self::from_triangles`]) [mm].
    pub fn raised_by(&self) -> f64 {
        0.25 * self.du.min(TAU * self.top / self.nphi as f64)
    }

    /// Stretch of the part along the axis (u).
    pub fn span(&self) -> (f64, f64) {
        (self.u0, self.u0 + self.nu as f64 * self.du)
    }

    /// Radius of the tip of the radial cutter `c` at (u, φ) on the part
    /// grown by `allowance`; `None` where nothing of the part is under it.
    pub fn tip(&self, u: f64, phi: f64, c: Cutter, allowance: f64) -> Option<f64> {
        // The grown cutter's tip lies `allowance` below the real one.
        let (r, rc) = (c.r + allowance, c.rc + allowance);
        self.tip_of(u, phi, r, &|lat| profile_height(lat, r, rc)).map(|t| t + allowance)
    }

    /// Radius of the tip of a radial cone (tip radius `tr`, `k` = tan of
    /// its half angle, radius `r` at its top) at (u, φ) resting on the
    /// part; `None` where nothing of the part is under it.
    pub fn cone_tip(&self, u: f64, phi: f64, tr: f64, k: f64, r: f64) -> Option<f64> {
        self.tip_of(u, phi, r, &|lat| (lat - tr).max(0.0) / k.max(1e-6))
    }

    /// Tip radius of a radial body of radius `r` whose end stands
    /// `profile(lat)` (≥ 0) over its tip at `lat` off its axis.
    fn tip_of(&self, u: f64, phi: f64, r: f64, profile: &dyn Fn(f64) -> f64) -> Option<f64> {
        let dphi = self.dphi();
        let (hu, hp) = (0.5 * self.du, 0.5 * dphi);
        let i0 = (((u - r - self.u0) / self.du).floor().max(0.0)) as usize;
        let i1f = ((u + r - self.u0) / self.du).floor();
        if i1f < 0.0 || i0 >= self.nu {
            return None;
        }
        let i1 = (i1f as usize).min(self.nu - 1);
        let j0 = self.col(phi);
        let mut best = f64::NEG_INFINITY;
        // Largest ρ within the u window, all round: the bound that falls
        // outward (a column's own maximum does not).
        let around = (i0 / BLOCK..=i1 / BLOCK).map(|b| self.ring[b]).fold(0.0f32, f32::max) as f64;
        // Columns outward from the cutter's own, both sides, until no cell
        // of the next one can lie higher.
        let half = self.nphi / 2;
        for k in 0..=half {
            let mut any = false;
            for side in [1i64, -1] {
                if k == 0 && side < 0 {
                    continue;
                }
                let j = (j0 as i64 + side * k as i64).rem_euclid(self.nphi as i64) as usize;
                let centre = (j as f64 + 0.5) * dphi;
                let mut d = (centre - phi.rem_euclid(TAU)).abs() % TAU;
                if d > std::f64::consts::PI {
                    d = TAU - d;
                }
                let d = (d - hp).max(0.0);
                if d >= std::f64::consts::FRAC_PI_2 {
                    continue;
                }
                let (sn, cs) = d.sin_cos();
                let bound = |m: f64| if sn > 1e-12 { (r / sn).min(m) } else { m } * cs;
                if bound(around) <= best {
                    continue;
                }
                any = true;
                // This column's own maximum within the u window.
                let colmax = (i0 / BLOCK..=i1 / BLOCK).map(|b| self.block[b * self.nphi + j]).fold(0.0f32, f32::max) as f64;
                if bound(colmax) <= best {
                    continue;
                }
                for i in i0..=i1 {
                    let rho = self.rho[i * self.nphi + j] as f64;
                    if rho <= 0.0 {
                        continue;
                    }
                    let cu = self.u0 + (i as f64 + 0.5) * self.du;
                    let lu = ((cu - u).abs() - hu).max(0.0);
                    let lat = lu.plane_len(rho * sn);
                    if lat > r {
                        continue;
                    }
                    best = best.max(rho * cs - profile(lat));
                }
            }
            if !any && k > 0 {
                break;
            }
        }
        best.is_finite().then_some(best)
    }

    /// Tips along a ring at `u` for the angles `phis`, in parallel.
    fn tips(&self, pts: &[(f64, f64)], c: Cutter, allowance: f64) -> Vec<Option<f64>> {
        let n = std::thread::available_parallelism().map_or(1, |n| n.get()).min(16);
        let chunk = pts.len().div_ceil(n).max(256);
        std::thread::scope(|sc| {
            let jobs: Vec<_> = pts
                .chunks(chunk)
                .map(|part| sc.spawn(move || part.iter().map(|&(u, phi)| self.tip(u, phi, c, allowance)).collect::<Vec<_>>()))
                .collect();
            jobs.into_iter().flat_map(|j| j.join().unwrap_or_default()).collect()
        })
    }
}

/// What a Rundum-3D path is made with.
#[derive(Debug, Clone, Copy)]
pub struct MeshCut {
    pub cutter: Cutter,
    pub wrap: WrapCut,
    /// Finishing down to the part; else roughing with `allowance`.
    pub finish: bool,
    pub allowance: f64,
    /// Stretch of the tool's centre along the axis (off the jaws, over a
    /// free end). Finishing stays within the cutter's reach of the part.
    pub u_range: (f64, f64),
}

/// Sample points of a helix from (u_a, φ_a) to (u_b, φ_b) at most
/// [`SAMPLE_MM`] apart round radius `rho`.
fn helix(a: (f64, f64), b: (f64, f64), rho: f64) -> Vec<(f64, f64)> {
    let len = (b.0 - a.0).plane_len((b.1 - a.1) * rho);
    let n = (len / SAMPLE_MM).ceil().max(1.0) as usize;
    (0..=n).map(|k| {
        let t = k as f64 / n as f64;
        (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
    }).collect()
}

/// The ring course over the stretch `u_range`: (u, φ) samples, each run
/// cut without lifting. Endless axis: one helix (pitch `ae` per turn) from
/// `u_range.0`, a ring all round at either end; with a travel window: rings at u, u + ae, … to and fro.
fn course(u_range: (f64, f64), ae: f64, rho: f64, window: Option<(f64, f64)>, reverse: bool) -> Result<Vec<Vec<(f64, f64)>>, WrapError> {
    let (lo, hi) = u_range;
    let (from, to) = if reverse { (hi, lo) } else { (lo, hi) };
    let turns = ((hi - lo) / ae).ceil().max(1.0);
    match window {
        None => {
            // A turn all round at either end: a helix alone leaves a
            // wedge at its start and its end.
            let mut run = helix((from, 0.0), (from, TAU), rho);
            run.extend(helix((from, TAU), (to, (turns + 1.0) * TAU), rho).into_iter().skip(1));
            run.extend(helix((to, (turns + 1.0) * TAU), (to, (turns + 2.0) * TAU), rho).into_iter().skip(1));
            Ok(vec![run])
        }
        Some((a, b)) => {
            if b - a < TAU - 1e-9 {
                return Err(WrapError::AxisTravel(360.0));
            }
            let n = turns as usize;
            let mut run: Vec<(f64, f64)> = Vec::new();
            for k in 0..=n {
                let u = from + (to - from) * k as f64 / n as f64;
                let (p0, p1) = if k % 2 == 0 { (a, a + TAU) } else { (a + TAU, a) };
                if let Some(&(lu, lp)) = run.last() {
                    // Step along the axis at the ring's end.
                    run.extend(helix((lu, lp), (u, p0), rho).into_iter().skip(1));
                }
                run.extend(helix((u, p0), (u, p1), rho).into_iter().skip(usize::from(!run.is_empty())));
            }
            Ok(vec![run])
        }
    }
}

struct Path<'a> {
    e: Emit<'a>,
    map: &'a RadialMap,
    cutter: Cutter,
    allowance: f64,
    safe_r: f64,
    /// Lowest tip at u (the holder kept off chuck and jaws).
    floor: &'a dyn Fn(f64) -> f64,
}

impl Path<'_> {
    /// Feed to (u, φ, ρ) in steps of the samples, never below the part
    /// (plus allowance) on the way.
    fn clamped(&mut self, u: f64, phi: f64, rho: f64, role: MoveRole, feed: f64) {
        let Some((u0, p0, r0)) = self.e.at else {
            self.e.push(u, phi, rho, false, role, feed);
            return;
        };
        let run = helix((u0, p0), (u, phi), rho.max(r0).max(1.0));
        let tips = self.map.tips(&run, self.cutter, self.allowance);
        let n = (run.len() - 1).max(1) as f64;
        for (k, (&(su, sp), t)) in run.iter().zip(tips).enumerate().skip(1) {
            let lin = r0 + (rho - r0) * k as f64 / n;
            self.e.move_to(su, sp, lin.max(t.unwrap_or(0.0)).max((self.floor)(su)), false, role, feed);
        }
    }

    /// From the safe radius over (u, φ), down to `air` above `from` (or
    /// above `rho`, where the part left the material higher), then
    /// on a ramp along the ring (helical when the axis turns endlessly,
    /// else to and fro) down to `rho`, kept off the part.
    /// `dir`: the way φ runs on (±1), `room`: how far [rad] the course
    /// turns on from (u, φ) — the to-and-fro ramp stays within it.
    fn enter(&mut self, u: f64, phi: f64, from: f64, rho: f64, endless: bool, dir: f64, room: f64) {
        let slope = self.e.cut.ramp_slope.clamp(0.01, 1.0);
        let feed = self.e.cut.plunge_feed;
        // A piece entered within a run: beside it the stock may stand
        // higher than the level before — where the course was at its final
        // height, its cutter left the material at that height round about
        // (a shadow of the part). Anything the cutters within reach left is
        // no higher than a flat cutter twice as wide stands at the entry
        // (or the holder kept them within that reach along the axis):
        // the rapid ends over that (at the ramp's start, back on the course
        // when the axis turns endlessly).
        let wide = Cutter { r: 2.0 * self.cutter.r, rc: 0.0 };
        let held = (0..=8).map(|k| (self.floor)(u - wide.r + wide.r * k as f64 / 4.0)).fold(0.0, f64::max);
        let over = |at: f64| self.map.tips(&[(u, at)], wide, self.allowance)[0].unwrap_or(0.0).max(held) + AIR;
        let mut start = (from.max(rho) + AIR).min(self.safe_r).max(rho);
        for _ in 0..3 {
            let at = if endless { phi - (start - rho) / slope / rho.max(0.1) } else { phi };
            let need = over(at).min(self.safe_r);
            if need <= start + 1e-9 {
                break;
            }
            start = need;
        }
        let drop = start - rho;
        let arc = drop / slope;
        if endless || drop < 1e-6 {
            // Back by the ramp's arc first, so it ends where the cut starts.
            let back = arc / rho.max(0.1);
            self.e.traverse(u, phi - back, self.safe_r);
            self.e.push(u, phi - back, start, true, MoveRole::Approach, 0.0);
            if drop >= 1e-6 {
                self.clamped(u, phi, rho, MoveRole::Plunge, feed);
            }
            return;
        }
        self.e.traverse(u, phi, self.safe_r);
        self.e.push(u, phi, start, true, MoveRole::Approach, 0.0);
        let leg = arc.clamp(2.0, 20.0).min(0.25 * TAU * rho).min((room * rho).max(0.05));
        let legs = 2 * ((arc / (2.0 * leg)).ceil().max(1.0) as usize);
        for k in 1..=legs {
            let r = start - drop * k as f64 / legs as f64;
            let p = if k % 2 == 1 { phi + dir * leg / rho } else { phi };
            self.clamped(u, p, r, MoveRole::Plunge, feed);
        }
    }

    fn leave(&mut self) {
        if let Some((u, phi, _)) = self.e.at {
            self.e.push(u, phi, self.safe_r, true, MoveRole::RapidTraverse, 0.0);
        }
    }
}

/// Roughing rides a stretch without material between two with it when it
/// is at most this many tool diameters long; longer, out and in again.
const ROUGH_GAP_TOOLS: f64 = 2.0;

/// Index ranges of a run of tips (u, φ, ρ) a roughing level entered from
/// `above` has to cut: where the tip lies below `above` (−∞, beyond a free
/// end: stock only), one sample more at each end; ranges less than `gap`
/// [mm] apart (arc at `r_ref`) joined.
fn material_pieces(run: &[(f64, f64, f64)], above: f64, gap: f64, r_ref: f64) -> Vec<std::ops::Range<usize>> {
    let n = run.len();
    let mut out: Vec<std::ops::Range<usize>> = Vec::new();
    let mut i = 0;
    while i < n {
        if run[i].2 >= above - 0.01 {
            i += 1;
            continue;
        }
        let a = i.saturating_sub(1);
        while i < n && run[i].2 < above - 0.01 {
            i += 1;
        }
        let b = (i + 1).min(n);
        match out.last_mut() {
            Some(last) if {
                let len: f64 = (last.end.max(1) - 1..a.max(last.end - 1)).map(|k| {
                    let (p, q) = (run[k], run[k + 1]);
                    (q.0 - p.0).plane_len(r_ref * (q.1 - p.1))
                }).sum();
                len <= gap
            } => last.end = b,
            _ => out.push(a..b),
        }
    }
    out
}

/// The Rundum-3D path on `map` about `axis`: finishing rings on the part,
/// or roughing levels from `stock_radius` down to it plus the allowance.
/// The tip never goes below `floor(u)` (the holder off chuck and jaws).
pub fn mesh_toolpath(map: &RadialMap, axis: &WrapAxis, cut: &MeshCut, stock_radius: f64, floor: &dyn Fn(f64) -> f64) -> Result<MeshPath, WrapError> {
    let c = cut.cutter;
    if cut.wrap.stepover <= 0.0 || (!cut.finish && cut.wrap.stepdown <= 0.0) {
        return Err(WrapError::InvalidGeometry);
    }
    let (lo, hi) = if cut.finish { (cut.u_range.0.max(map.span().0 - c.r), cut.u_range.1.min(map.span().1 + c.r)) } else { cut.u_range };
    if !(hi > lo) {
        return Err(WrapError::InvalidGeometry);
    }
    let top = map.top().max(stock_radius);
    // Rapids over the whole stretch: above the holder's floor too.
    let high = (0..=200).map(|k| floor(lo + (hi - lo) * k as f64 / 200.0)).fold(0.0, f64::max);
    let safe_r = (top + cut.wrap.safe.max(1.0)).max(high + AIR);
    let endless = cut.wrap.phi_window.is_none();
    let allowance = if cut.finish { 0.0 } else { cut.allowance };
    let mut p = Path { e: Emit { w: axis, cut: &cut.wrap, out: Vec::new(), at: None }, map, cutter: c, allowance, safe_r, floor };
    let ae = cut.wrap.stepover.min(if cut.finish { c.r } else { 1.6 * c.r });
    // Tips along the course, sampled at the part's top (close enough
    // everywhere below it).
    let start = cut.wrap.phi_window.map_or(0.0, |w| w.0);
    let plan: Vec<Vec<(f64, f64)>> = course((lo, hi), ae, map.top().max(1.0), cut.wrap.phi_window, false)?
        .into_iter()
        .map(|run| run.into_iter().map(|(u, phi)| (u, phi + if endless { start } else { 0.0 })).collect())
        .collect();
    let tipped: Vec<Vec<(f64, f64, f64)>> = plan
        .iter()
        .map(|run| {
            let t = map.tips(run, c, allowance);
            // No part in reach (beyond a free end): roughing down to the
            // levels only, finishing over the top (never down to the axis).
            let none = if cut.finish { top } else { f64::NEG_INFINITY };
            run.iter().zip(t).map(|(&(u, phi), r)| (u, phi, r.map_or(none, |r| r.max(0.0)))).collect()
        })
        .collect();
    // Where the holder keeps the tip off the part (plus allowance).
    let mut held_off = 0.0f64;
    let tipped: Vec<Vec<(f64, f64, f64)>> = tipped
        .into_iter()
        .map(|run| {
            run.into_iter()
                .map(|(u, phi, rho)| {
                    let f = floor(u);
                    if rho.is_finite() {
                        held_off = held_off.max(f - rho);
                    }
                    (u, phi, if rho.is_finite() { rho.max(f) } else { rho })
                })
                .collect()
        })
        .collect();
    let low = tipped.iter().flatten().map(|q| q.2).filter(|r| r.is_finite()).fold(f64::INFINITY, f64::min);
    if !low.is_finite() {
        return Err(WrapError::ToolTooWide);
    }
    let feed = cut.wrap.feed;
    let mut levels = 0;
    // One pass of the course at `level` (0: on the part), entered from
    // `above`: only the stretches where the part (plus allowance) lies
    // below `above` — elsewhere the level before left it at its final
    // height, nothing stands there. Gaps up to `GAP` are ridden through.
    let gap = ROUGH_GAP_TOOLS * 2.0 * c.r;
    let r_ref = map.top().max(1.0);
    let pass = |p: &mut Path, level: f64, above: f64| {
        for run in &tipped {
            let pieces = if cut.finish { vec![0..run.len()] } else { material_pieces(run, above, gap, r_ref) };
            for piece in pieces {
                // The ramp runs along the course, no farther than it goes:
                // on along the piece, or back where it came from when
                // the course ends close ahead.
                let all = &run[..];
                let run = &run[piece.clone()];
                let Some(&(u, phi, rho)) = run.first() else { continue };
                let on = all.get(piece.start + 1).map_or(1.0, |q| if q.1 < phi { -1.0 } else { 1.0 });
                // How far the course reaches from φ either way [rad].
                let reach = |d: f64| all.iter().map(|q| d * (q.1 - phi)).fold(0.0f64, f64::max);
                let (ahead, behind) = (reach(on), reach(-on));
                let (dir, room) = if ahead * rho >= 2.0 || ahead >= behind { (on, ahead) } else { (-on, behind) };
                p.enter(u, phi, above, rho.max(level).max(floor(u)), endless, dir, room);
                for &(u, phi, rho) in &run[1..] {
                    p.e.move_to(u, phi, rho.max(level).max(floor(u)), false, MoveRole::Cut, feed);
                }
                p.leave();
            }
        }
    };
    if cut.finish {
        let first = tipped.first().and_then(|r| r.first()).map_or(top, |q| q.2);
        pass(&mut p, 0.0, top.min(first + AIR));
        levels = 1;
    } else {
        let n = ((top - low) / cut.wrap.stepdown - 1e-6).ceil().max(1.0) as usize;
        let mut above = top;
        for k in 1..=n {
            let level = top - (top - low) * k as f64 / n as f64;
            // Only where the part plus allowance lies below the level before.
            if tipped.iter().flatten().any(|q| q.2 < above - 0.01) {
                levels += 1;
                pass(&mut p, level, above);
            }
            above = level;
        }
    }
    if p.e.out.is_empty() {
        return Err(WrapError::ToolTooWide);
    }
    Ok(MeshPath { points: p.e.out, levels, held_off })
}

/// A Rundum-3D path.
#[derive(Debug, Clone)]
pub struct MeshPath {
    pub points: Vec<ToolpathPoint>,
    /// Radial levels (finishing: 1).
    pub levels: usize,
    /// Most the holder kept the tip off the part plus allowance [mm] (0:
    /// nowhere).
    pub held_off: f64,
}

/// The rules of a Rundum-3D path: every point's tool axis radial (its
/// rotary angle turns it up to the spindle), rapids sideways only outside
/// the stock and the part (`clear`: their largest radius). `None`: kept.
pub fn check_mesh_path(tp: &crate::cam::toolpath::Toolpath, clear: f64) -> Option<String> {
    use crate::cam::toolpath::MotionType;
    let Some(w) = tp.rotary.as_ref() else {
        return Some(t!("wrap.check.no_axis").into());
    };
    const Q: f64 = 1e-3;
    let at = |p: DVec3| format!("({:.2}, {:.2}, {:.2})", p.x, p.y, p.z);
    let mut prev: Option<(f64, f64, f64)> = None;
    for (i, p) in tp.points.iter().enumerate() {
        let Some(axis) = tp.tool_axis_at(i) else {
            return Some(t!("wrap.check.no_angle", at = at(p.position)));
        };
        let (u, phi, rho) = w.cylindrical(p.position);
        if rho > 1e-9 && (axis - w.radial(phi)).length() > 5e-5 {
            return Some(t!("wrap.check.not_radial", at = at(p.position)));
        }
        if let (Some((u0, phi0, r0)), MotionType::Rapid) = (prev, p.motion) {
            let dphi = (phi - phi0 + std::f64::consts::PI).rem_euclid(TAU) - std::f64::consts::PI;
            let lateral = (u - u0).plane_len(0.5 * (rho + r0) * dphi);
            if lateral > Q && rho.min(r0) < clear + 0.5 - Q && p.role != MoveRole::Approach {
                return Some(t!("wrap.check.rapid_in_stock", at = at(p.position)));
            }
        }
        prev = Some((u, phi, rho));
    }
    None
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::cam::toolpath::MotionType;

    /// A closed bar along X about the origin: radius `f(x, φ)`, `ns` facets
    /// round, `nx` rows, ends closed by fans.
    pub(crate) fn bar(len: f64, ns: usize, nx: usize, f: impl Fn(f64, f64) -> f64) -> Vec<[DVec3; 3]> {
        let at = |i: usize, j: usize| {
            let th = TAU * (i % ns) as f64 / ns as f64;
            let x = len * j as f64 / (nx - 1) as f64;
            let r = f(x, th);
            DVec3::new(x, r * th.cos(), r * th.sin())
        };
        let mut t = Vec::new();
        for j in 0..nx - 1 {
            for i in 0..ns {
                let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
                t.extend([[a, b, c], [a, c, d]]);
            }
        }
        let (c0, c1) = (DVec3::ZERO, DVec3::new(len, 0.0, 0.0));
        for i in 0..ns {
            t.push([c0, at(i + 1, 0), at(i, 0)]);
            t.push([c1, at(i, nx - 1), at(i + 1, nx - 1)]);
        }
        t
    }

    pub(crate) fn axis() -> WrapAxis {
        WrapAxis::new(DVec3::ZERO, DVec3::X, DVec3::Z).unwrap()
    }

    /// A 90° V groove (2 mm wide, 1 deep) along the bar at φ = 0, R 10.
    pub(crate) fn v_groove(x: f64, th: f64) -> f64 {
        let s = 10.0 * ((th + std::f64::consts::PI).rem_euclid(TAU) - std::f64::consts::PI);
        if (5.0..25.0).contains(&x) { 10.0 - (1.0 - s.abs()).max(0.0) } else { 10.0 }
    }

    /// A 90° cone rests on the mantle of a plain bar and at the bottom of
    /// a 90° V groove.
    #[test]
    fn a_cone_rests_on_the_mantle_and_in_a_v_groove() {
        let map = RadialMap::from_triangles(&bar(30.0, 720, 301, v_groove), &axis(), 0.1).unwrap();
        // φ of the groove (the bar's θ = 0 lies along +Y).
        let g = axis().cylindrical(DVec3::new(15.0, 10.0, 0.0)).1;
        let mantle = map.cone_tip(15.0, g + 1.0, 0.0, 1.0, 2.0).unwrap();
        assert!((mantle - 10.0).abs() < 0.05, "{mantle}");
        let bottom = map.cone_tip(15.0, g, 0.0, 1.0, 2.0).unwrap();
        assert!((bottom - 9.0).abs() < 0.15, "{bottom}");
        // A blunter cone stays higher in the same groove.
        let blunt = map.cone_tip(15.0, g, 0.0, 2.0, 2.0).unwrap();
        assert!(blunt > bottom + 0.3, "{blunt} {bottom}");
    }

    fn cut(cutter: Cutter, finish: bool, window: Option<(f64, f64)>) -> MeshCut {
        MeshCut {
            cutter,
            wrap: WrapCut {
                tool_radius: cutter.r,
                stepover: if finish { 0.5 } else { 2.0 },
                stepdown: 1.0,
                top_radius: 0.0,
                clear_radius: 0.0,
                safe: 5.0,
                feed: 1000.0,
                plunge_feed: 300.0,
                ramp_slope: 0.1,
                chord_tol: 0.01,
                phi_window: window,
            },
            finish,
            allowance: if finish { 0.0 } else { 0.5 },
            u_range: (0.0, 30.0),
        }
    }

    /// Distance of the cutter's surface from a point: the ball (or the
    /// flat end with its corner) at the tip `rho` on the radial at φ.
    fn into_cutter(c: Cutter, u: f64, phi: f64, rho: f64, p: DVec3) -> f64 {
        let w = axis();
        let (pu, pphi, pr) = w.cylindrical(p);
        let d = pphi - phi;
        let (lat_y, h) = (pr * d.sin(), pr * d.cos());
        let lat = (pu - u).plane_len(lat_y);
        if lat > c.r {
            return f64::NEG_INFINITY;
        }
        // How far the point stands inside the cutter (positive: gouge).
        h - (rho + profile_height(lat, c.r, c.rc))
    }

    /// A plain bar: the tip of a ball stands on the mantle, of a flat end
    /// there too; within the map's half cell.
    #[test]
    fn tips_on_a_plain_bar_stand_on_the_mantle() {
        let tris = bar(30.0, 400, 61, |_, _| 15.0);
        let m = RadialMap::from_triangles(&tris, &axis(), 0.1).unwrap();
        for c in [Cutter { r: 3.0, rc: 3.0 }, Cutter { r: 3.0, rc: 0.0 }] {
            for (u, phi) in [(15.0, 0.3), (8.0, -2.0), (20.0, 3.0)] {
                let t = m.tip(u, phi, c, 0.0).unwrap();
                assert!((t - 15.0).abs() < 0.12, "{c:?} at {u}, {phi}: {t}");
                let a = m.tip(u, phi, c, 0.5).unwrap();
                assert!((a - 15.5).abs() < 0.12, "{a}");
            }
        }
    }

    /// A bar with lobes and a groove: the finishing ball touches the part
    /// and never cuts into it; one helix, the angle running on.
    #[test]
    fn finishing_follows_the_part_without_gouging() {
        let f = |x: f64, th: f64| 15.0 + 1.5 * (3.0 * th).sin() * (x / 5.0).cos() - if (14.0..16.0).contains(&x) { 1.0 } else { 0.0 };
        let tris = bar(30.0, 480, 151, f);
        let m = RadialMap::from_triangles(&tris, &axis(), 0.1).unwrap();
        let c = Cutter { r: 2.0, rc: 2.0 };
        let pts = mesh_toolpath(&m, &axis(), &cut(c, true, None), 17.0, &|_| 0.0).unwrap().points;
        let w = axis();
        let verts: Vec<DVec3> = tris.iter().flatten().copied().collect();
        let mut worst = f64::NEG_INFINITY;
        let mut touch = 0;
        let cuts: Vec<&ToolpathPoint> = pts.iter().filter(|p| p.role == MoveRole::Cut).collect();
        assert!(cuts.len() > 1000, "{}", cuts.len());
        for p in cuts.iter().step_by(37) {
            let (u, phi, rho) = w.cylindrical(p.position);
            let near = verts.iter().filter(|v| (v.x - u).abs() < c.r + 0.1).map(|v| into_cutter(c, u, phi, rho, *v)).fold(f64::NEG_INFINITY, f64::max);
            worst = worst.max(near);
            if near > -0.15 {
                touch += 1;
            }
        }
        // The facets lie below the true surface between corners: corners
        // count, a few hundredths of slack for the cells.
        assert!(worst < 0.02, "gouge {worst:.3}");
        assert!(touch * 10 > cuts.len() / 37 * 9, "touching {touch} of {}", cuts.len() / 37);
        // Endless: the angle never turns back.
        let angles: Vec<f64> = pts.iter().filter(|p| p.motion == MotionType::Feed).filter_map(|p| p.rotary_deg).collect();
        assert!(angles.windows(2).all(|a| a[1] <= a[0] + 1e-9), "turns back");
    }

    /// Roughing leaves the allowance (never deeper) and steps down level
    /// by level from the stock; within a travel window the angle stays in it.
    #[test]
    fn roughing_keeps_the_allowance_in_levels() {
        let f = |x: f64, th: f64| 12.0 + 2.0 * (2.0 * th).cos() * (x / 6.0).sin().abs();
        let tris = bar(30.0, 400, 121, f);
        let m = RadialMap::from_triangles(&tris, &axis(), 0.1).unwrap();
        let c = Cutter { r: 3.0, rc: 0.0 };
        for window in [None, Some((-std::f64::consts::PI, std::f64::consts::PI + 0.1))] {
            let k = cut(c, false, window);
            let MeshPath { points: pts, levels, .. } = mesh_toolpath(&m, &axis(), &k, 17.0, &|_| 0.0).unwrap();
            assert!(levels >= 3, "{levels}");
            let w = axis();
            let verts: Vec<DVec3> = tris.iter().flatten().copied().collect();
            for p in pts.iter().filter(|p| p.motion == MotionType::Feed).step_by(53) {
                let (u, phi, rho) = w.cylindrical(p.position);
                let near = verts.iter().filter(|v| (v.x - u).abs() < c.r + 0.6).map(|v| into_cutter(Cutter { r: c.r + 0.5, rc: 0.5 }, u, phi, rho - 0.5, *v)).fold(f64::NEG_INFINITY, f64::max);
                assert!(near < 0.03, "into the allowance by {near:.3} at {u:.2}, {phi:.2}, {rho:.2}");
            }
            if let Some((a, b)) = window {
                for (i, q) in pts.iter().enumerate() {
                    let Some(p) = q.rotary_deg else { continue };
                    let phi = -p.to_radians();
                    assert!(phi >= a - 1e-6 && phi <= b + 1e-6, "{phi} outside at {i}: {:?} {:?} / prev {:?}", q.role, q.motion, pts.get(i.wrapping_sub(1)).map(|p| (p.role, -p.rotary_deg.unwrap().to_radians())));
                }
            }
        }
    }

    /// A pocket 3 deep in a bar under 3 mm of stock: once the levels pass
    /// the bar's mantle (plus allowance) they cut only at the pocket, not
    /// round the whole bar again where nothing stands.
    #[test]
    fn lower_levels_rough_only_where_material_stands() {
        use std::f64::consts::PI;
        let pocket = |x: f64, th: f64| (11.0..=19.0).contains(&x) && ((th + PI).rem_euclid(TAU) - PI).abs() < 0.5;
        let tris = bar(30.0, 400, 121, |x, th| if pocket(x, th) { 9.0 } else { 12.0 });
        let m = RadialMap::from_triangles(&tris, &axis(), 0.1).unwrap();
        let c = Cutter { r: 2.0, rc: 0.0 };
        for window in [None, Some((-PI, PI + 0.1))] {
            let MeshPath { points: pts, levels, .. } = mesh_toolpath(&m, &axis(), &cut(c, false, window), 15.0, &|_| 0.0).unwrap();
            assert!(levels >= 5, "{levels}");
            let w = axis();
            let cuts: Vec<(f64, f64)> = pts.iter().filter(|p| p.role == MoveRole::Cut).map(|p| { let (u, _, r) = w.cylindrical(p.position); (u, r) }).collect();
            let deep = cuts.iter().position(|q| q.1 < 12.0).expect("into the pocket");
            let far = |u: f64| !(11.0 - 2.0 * c.r - 1.0..=19.0 + 2.0 * c.r + 1.0).contains(&u);
            assert!(cuts[..deep].iter().any(|q| far(q.0)), "the mantle roughed");
            let after = cuts[deep..].iter().filter(|q| far(q.0)).count();
            let bad: Vec<_> = cuts[deep..].iter().filter(|q| far(q.0)).take(5).collect();
            assert_eq!(after, 0, "{after} cuts round the bar below its mantle ({window:?}): {bad:?}");
        }
    }
}

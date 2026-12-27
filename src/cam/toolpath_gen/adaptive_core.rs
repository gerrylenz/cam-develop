//! Adaptive clearing core (own implementation, MIT): passes that hold the
//! tool's engagement angle on a material raster.
//!
//! Basis (published formulas):
//! - Radial engagement angle of side milling φ = arccos(1 − ae / R)
//!   (Sandvik Coromant, „radial engagement“; R = Dc / 2).
//! - Constant-engagement tool paths: each step's direction is chosen so the
//!   cutter's contact arc with the remaining material is the planned φ
//!   (Stori & Wright 2000, constant engagement tool paths; Ibaraki et al.
//!   2010, constant engagement tool paths for 2.5D pocket milling).
//!
//! One call plans one level in 2D (cut XY); Z, entries, links between
//! levels and every safety check stay with the caller. The engagement is a
//! hard limit: a step never meets more than φ(ae); where no direction keeps
//! it, the pass ends and a new one starts at the edge of the cleared area.

use crate::geometry::portable::PlaneLength;
use crate::geometry::polygon;
use super::adaptive::{
    AdaptiveParams, AdaptivePath, AdaptiveRegion, MT_CUTTING, MT_LINK_CLEAR, MT_LINK_NOT_CLEAR, offset,
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

type P = (f64, f64);

/// Bisection steps for the step direction (180° / 2⁸ ≈ 0.7°: a lateral
/// error below 0.01 mm per step).
const BISECT: usize = 8;
/// Upper bound of raster cells (memory / time).
const MAX_CELLS: f64 = 6.0e6;


/// Material raster of one level.
struct Grid {
    x0: f64,
    y0: f64,
    h: f64,
    nx: usize,
    ny: usize,
    /// Uncut material the tool is to remove (stock ∩ reach of the tool),
    /// one bit per cell, rows of `w` words.
    mat: Vec<u64>,
    w: usize,
    /// Tool centre allowed (the allowed area shrunk by ¾ cell, so a centre
    /// anywhere in an allowed cell lies inside the exact area).
    ok: Vec<bool>,
    /// Connected part of the allowed area per cell (u32::MAX: none).
    comp: Vec<u32>,
    /// Navigation raster (f × f fine cells per cell): pass starts, ways
    /// over the cleared area and entries are searched on it.
    f: usize,
    nnx: usize,
    nny: usize,
    /// Navigation cell: tool centre allowed at its centre.
    nok: Vec<bool>,
    /// Navigation cell: component of its centre.
    ncomp: Vec<u32>,
    /// Squared distance (navigation cells²) to the nearest cell with material.
    edt: Vec<f64>,
}

/// Row interval [x_lo, x_hi] of the capsule swept by a disc of radius `r`
/// from `a` to `c` (convex: hull of both discs and the band between).
fn capsule_row(y: f64, a: P, c: P, r: f64) -> Option<(f64, f64)> {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for q in [a, c] {
        let e = r * r - (y - q.1) * (y - q.1);
        if e >= 0.0 {
            let w = e.sqrt();
            lo = lo.min(q.0 - w);
            hi = hi.max(q.0 + w);
        }
    }
    let (dx, dy) = (c.0 - a.0, c.1 - a.1);
    let l = dx.plane_len(dy);
    if l > 1e-12 {
        let (nx, ny) = (-dy / l * r, dx / l * r);
        let quad = [(a.0 + nx, a.1 + ny), (c.0 + nx, c.1 + ny), (c.0 - nx, c.1 - ny), (a.0 - nx, a.1 - ny)];
        for k in 0..4 {
            let (p, q) = (quad[k], quad[(k + 1) % 4]);
            if (p.1 - y) * (q.1 - y) <= 0.0 && (p.1 - q.1).abs() > 1e-15 {
                let x = p.0 + (y - p.1) / (q.1 - p.1) * (q.0 - p.0);
                lo = lo.min(x);
                hi = hi.max(x);
            }
        }
    }
    (lo <= hi).then_some((lo, hi))
}

/// Even-odd fill of `rings` on the raster.
fn fill(rings: &[Vec<P>], x0: f64, y0: f64, h: f64, nx: usize, ny: usize) -> Vec<bool> {
    let mut out = vec![false; nx * ny];
    let mut cr: Vec<f64> = Vec::new();
    for j in 0..ny {
        let y = y0 + j as f64 * h;
        cr.clear();
        for ring in rings {
            let n = ring.len();
            for i in 0..n {
                let (a, c) = (ring[i], ring[(i + 1) % n]);
                if (a.1 > y) != (c.1 > y) {
                    cr.push(a.0 + (y - a.1) / (c.1 - a.1) * (c.0 - a.0));
                }
            }
        }
        cr.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        for pair in cr.chunks(2) {
            if pair.len() < 2 {
                break;
            }
            let i0 = ((pair[0] - x0) / h).ceil().max(0.0) as usize;
            let i1 = (((pair[1] - x0) / h).floor()).min(nx as f64 - 1.0);
            if i1 < 0.0 {
                continue;
            }
            for i in i0..=(i1 as usize) {
                out[j * nx + i] = true;
            }
        }
    }
    out
}

/// 1D squared distance transform (Felzenszwalb & Huttenlocher 2012).
fn edt_1d(f: &[f64], d: &mut [f64], v: &mut [usize], z: &mut [f64]) {
    let n = f.len();
    let mut k = 0usize;
    v[0] = 0;
    z[0] = f64::NEG_INFINITY;
    z[1] = f64::INFINITY;
    for q in 1..n {
        loop {
            let p = v[k];
            let s = ((f[q] + (q * q) as f64) - (f[p] + (p * p) as f64)) / (2.0 * q as f64 - 2.0 * p as f64);
            if s <= z[k] && k > 0 {
                k -= 1;
                continue;
            }
            if s <= z[k] {
                // k == 0 and the parabola dominates: replace.
                v[0] = q;
                z[0] = f64::NEG_INFINITY;
                z[1] = f64::INFINITY;
                break;
            }
            k += 1;
            v[k] = q;
            z[k] = s;
            z[k + 1] = f64::INFINITY;
            break;
        }
    }
    k = 0;
    for q in 0..n {
        while z[k + 1] < q as f64 {
            k += 1;
        }
        let p = v[k];
        let dq = q as f64 - p as f64;
        d[q] = dq * dq + f[p];
    }
}

/// Squared Euclidean distance transform in place (0 = feature cells).
fn edt_2d(g: &mut [f64], nx: usize, ny: usize) {
    let n = nx.max(ny);
    let (mut f, mut d) = (vec![0.0; n], vec![0.0; n]);
    let (mut v, mut z) = (vec![0usize; n], vec![0.0; n + 1]);
    for i in 0..nx {
        for j in 0..ny {
            f[j] = g[j * nx + i];
        }
        edt_1d(&f[..ny], &mut d[..ny], &mut v[..ny], &mut z[..ny + 1]);
        for j in 0..ny {
            g[j * nx + i] = d[j];
        }
    }
    for j in 0..ny {
        f[..nx].copy_from_slice(&g[j * nx..(j + 1) * nx]);
        edt_1d(&f[..nx], &mut d[..nx], &mut v[..nx], &mut z[..nx + 1]);
        g[j * nx..(j + 1) * nx].copy_from_slice(&d[..nx]);
    }
}

impl Grid {
    #[inline]
    fn idx(&self, x: f64, y: f64) -> Option<usize> {
        let i = ((x - self.x0) / self.h).round();
        let j = ((y - self.y0) / self.h).round();
        if i < 0.0 || j < 0.0 || i >= self.nx as f64 || j >= self.ny as f64 {
            return None;
        }
        Some(j as usize * self.nx + i as usize)
    }

    #[inline]
    fn at(&self, k: usize) -> P {
        (self.x0 + (k % self.nx) as f64 * self.h, self.y0 + (k / self.nx) as f64 * self.h)
    }

    #[inline]
    fn m(&self, k: usize) -> bool {
        let (i, j) = (k % self.nx, k / self.nx);
        self.mat[j * self.w + i / 64] >> (i % 64) & 1 == 1
    }

    fn bits_of(v: &[bool], nx: usize, ny: usize) -> (Vec<u64>, usize) {
        let w = nx / 64 + 1;
        let mut out = vec![0u64; w * ny];
        for j in 0..ny {
            for i in 0..nx {
                if v[j * nx + i] {
                    out[j * w + i / 64] |= 1u64 << (i % 64);
                }
            }
        }
        (out, w)
    }

    /// Cells of row `j` from column `i0` to `i1` (inclusive) with material.
    #[inline]
    fn count_row(&self, j: usize, i0: usize, i1: usize) -> u32 {
        let row = &self.mat[j * self.w..(j + 1) * self.w];
        let (w0, w1) = (i0 / 64, i1 / 64);
        let mut n = 0;
        for (wi, &word) in row.iter().enumerate().take(w1 + 1).skip(w0) {
            let lo = if wi == w0 { i0 % 64 } else { 0 };
            let hi = if wi == w1 { i1 % 64 } else { 63 };
            let mask = if hi == 63 { !0u64 << lo } else { ((1u64 << (hi + 1)) - 1) & (!0u64 << lo) };
            n += (word & mask).count_ones();
        }
        n
    }

    /// Clear row `j`, columns `i0..=i1`; logs the old words; returns the cells cleared.
    fn clear_row(&mut self, j: usize, i0: usize, i1: usize, log: &mut Vec<(usize, u64)>) -> u32 {
        let (w0, w1) = (i0 / 64, i1 / 64);
        let mut n = 0;
        for wi in w0..=w1 {
            let lo = if wi == w0 { i0 % 64 } else { 0 };
            let hi = if wi == w1 { i1 % 64 } else { 63 };
            let mask = if hi == 63 { !0u64 << lo } else { ((1u64 << (hi + 1)) - 1) & (!0u64 << lo) };
            let at = j * self.w + wi;
            let hit = self.mat[at] & mask;
            if hit != 0 {
                log.push((at, self.mat[at]));
                self.mat[at] &= !mask;
                n += hit.count_ones();
            }
        }
        n
    }

    /// Column range of the capsule on row `j` (cell centres inside).
    #[inline]
    fn row_span(&self, j: usize, a: P, c: P, r: f64) -> Option<(usize, usize)> {
        let y = self.y0 + j as f64 * self.h;
        let (lo, hi) = capsule_row(y, a, c, r)?;
        let i0 = ((lo - self.x0) / self.h).ceil().max(0.0);
        let i1 = ((hi - self.x0) / self.h).floor().min(self.nx as f64 - 1.0);
        (i1 >= i0).then_some((i0 as usize, i1 as usize))
    }

    /// Columns no capsule `a` → `c` (radius `r`) reaches beyond, on any row
    /// (one cell more than it needs): a row without material there needs no
    /// [`Self::row_span`]. `None`: beside the raster.
    #[inline]
    fn columns(&self, a: P, c: P, r: f64) -> Option<(usize, usize)> {
        let i0 = ((a.0.min(c.0) - r - self.x0) / self.h).floor() - 1.0;
        let i1 = (((a.0.max(c.0) + r - self.x0) / self.h).ceil() + 1.0).min(self.nx as f64 - 1.0);
        (i1 >= i0.max(0.0)).then(|| (i0.max(0.0) as usize, i1 as usize))
    }

    /// Row `j` holds material in the words of the columns `i0..=i1`.
    #[inline]
    fn row_has_material(&self, j: usize, i0: usize, i1: usize) -> bool {
        self.mat[j * self.w + i0 / 64..=j * self.w + i1 / 64].iter().any(|&word| word != 0)
    }

    /// Navigation cell size.
    #[inline]
    fn hn(&self) -> f64 {
        self.h * self.f as f64
    }

    /// Centre of navigation cell `k`.
    #[inline]
    fn nat(&self, k: usize) -> P {
        let (i, j) = (k % self.nnx, k / self.nnx);
        let off = 0.5 * (self.f as f64 - 1.0) * self.h;
        (self.x0 + (i * self.f) as f64 * self.h + off, self.y0 + (j * self.f) as f64 * self.h + off)
    }

    /// Navigation cells from the fine allowed area and components.
    fn init_nav(&mut self) {
        let (nnx, nny) = (self.nnx, self.nny);
        self.nok = vec![false; nnx * nny];
        self.ncomp = vec![u32::MAX; nnx * nny];
        for k in 0..nnx * nny {
            let p = self.nat(k);
            if let Some(fk) = self.idx(p.0, p.1) {
                self.nok[k] = self.ok[fk];
                self.ncomp[k] = self.comp[fk];
            }
        }
    }

    #[inline]
    fn ok_at(&self, x: f64, y: f64) -> bool {
        self.idx(x, y).is_some_and(|k| self.ok[k])
    }

    /// Recompute the distance transform of the material.
    fn update_edt(&mut self) {
        let (nx, ny, f) = (self.nnx, self.nny, self.f);
        let big = ((nx * nx + ny * ny) as f64) * 4.0 + 1.0;
        let mut g = vec![big; nx * ny];
        for jj in 0..ny {
            for ii in 0..nx {
                let (i0, i1) = (ii * f, ((ii + 1) * f).min(self.nx) - 1);
                let any = (jj * f..((jj + 1) * f).min(self.ny)).any(|j| self.count_row(j, i0, i1) > 0);
                if any {
                    g[jj * nx + ii] = 0.0;
                }
            }
        }
        edt_2d(&mut g, nx, ny);
        self.edt = g;
    }

    /// Clear the material a disc of radius `r` sweeps from `a` to `c`;
    /// returns the cells cleared (old words logged for an undo).
    fn stamp(&mut self, a: P, c: P, r: f64, log: &mut Vec<(usize, u64)>) -> usize {
        let h = self.h;
        let j0 = (((a.1.min(c.1) - r - self.y0) / h).floor().max(0.0)) as usize;
        let j1 = ((((a.1.max(c.1) + r - self.y0) / h).ceil()).max(0.0) as usize).min(self.ny - 1);
        let Some((c0, c1)) = self.columns(a, c, r) else { return 0 };
        let mut n = 0;
        for j in j0..=j1 {
            if !self.row_has_material(j, c0, c1) {
                continue;
            }
            if let Some((i0, i1)) = self.row_span(j, a, c, r) {
                n += self.clear_row(j, i0, i1, log) as usize;
            }
        }
        n
    }

    /// Material cells in the capsule `a` → `c` (radius `r`).
    fn count(&self, a: P, c: P, r: f64) -> usize {
        let h = self.h;
        let j0 = (((a.1.min(c.1) - r - self.y0) / h).floor().max(0.0)) as usize;
        let j1 = ((((a.1.max(c.1) + r - self.y0) / h).ceil()).max(0.0) as usize).min(self.ny - 1);
        let Some((c0, c1)) = self.columns(a, c, r) else { return 0 };
        let mut n = 0;
        for j in j0..=j1 {
            if !self.row_has_material(j, c0, c1) {
                continue;
            }
            if let Some((i0, i1)) = self.row_span(j, a, c, r) {
                n += self.count_row(j, i0, i1) as usize;
            }
        }
        n
    }
}

/// Engagement and stepping of one level.
struct Planner {
    g: Grid,
    r: f64,
    /// Planned radial engagement ae — the hard limit per step.
    phi_t: f64,
    /// Smallest engagement worth a pass (slivers are left to the finishing ring).
    phi_min: f64,
    /// Step length along a pass.
    step: f64,
    /// Free-centre distance (cells²): disc clear of material.
    free2: f64,
    /// Allowed tool-centre area (exact polygon, for ways at depth), grown by
    /// the polygon tolerance: points on its edge, where the finishing ring
    /// runs, count as inside.
    area_tol: Vec<Vec<P>>,
    ae: f64,
}

impl Planner {
    /// Radial engagement of a step from `p` to `q`: the material area the
    /// cutter newly removes per distance (the quantity the engagement check
    /// measures; for a straight cut beside a wall it is ae).
    fn removal(&self, p: P, q: P) -> f64 {
        let l = (q.0 - p.0).plane_len(q.1 - p.1).max(1e-9);
        self.g.count(p, q, self.r) as f64 * self.g.h * self.g.h / l
    }

    /// Engagement of a step from `p` in direction `a`; infinite outside the
    /// allowed area.
    fn step_phi(&self, p: P, a: f64) -> f64 {
        let q = (p.0 + self.step * a.cos(), p.1 + self.step * a.sin());
        if !self.g.ok_at(q.0, q.1) {
            return f64::INFINITY;
        }
        self.removal(p, q)
    }

    /// Direction from `p` to the nearest material (within r + 2 cells).
    fn material_dir(&self, p: P) -> Option<f64> {
        let reach = self.r + 2.0 * self.g.hn();
        let k = (reach / self.g.h).ceil() as i64;
        let (ci, cj) = (((p.0 - self.g.x0) / self.g.h).round() as i64, ((p.1 - self.g.y0) / self.g.h).round() as i64);
        let (mut sx, mut sy, mut best) = (0.0, 0.0, f64::MAX);
        for j in (cj - k).max(0)..=(cj + k).min(self.g.ny as i64 - 1) {
            for i in (ci - k).max(0)..=(ci + k).min(self.g.nx as i64 - 1) {
                let kk = j as usize * self.g.nx + i as usize;
                if !self.g.m(kk) {
                    continue;
                }
                let (x, y) = self.g.at(kk);
                let d = (x - p.0).plane_len(y - p.1);
                if d > reach {
                    continue;
                }
                // Weighted towards the nearest cells.
                let w = 1.0 / (d + self.g.h).powi(4);
                sx += (x - p.0) * w;
                sy += (y - p.1) * w;
                best = best.min(d);
            }
        }
        (best < f64::MAX && sx.plane_len(sy) > 1e-12).then(|| sy.atan2(sx))
    }

    /// One pass from `start` (heading `a0`, material on the right — climb
    /// milling with a right-hand spindle). Returns the points and the cells
    /// cleared (for undo).
    fn pass(&mut self, start: P, a0: f64, target: Option<P>, budget: &mut usize) -> (Vec<P>, Vec<(usize, u64)>, usize) {
        let mut pts = vec![start];
        let mut log = Vec::new();
        let (mut p, mut hd) = (start, a0);
        let mut idle = 0.0;
        let mut taken = 0usize;
        // From a free start the first steps may still be in air (the start
        // lies up to a navigation cell off the material): straight towards
        // it while a step meets nothing, then the pass proper.
        let mut walked = 0.0;
        // From an air point: straight to the edge point found first.
        if let Some(t) = target {
            loop {
                let d = (t.0 - p.0).plane_len(t.1 - p.1);
                if d < 1e-9 {
                    break;
                }
                let st = d.min(self.step);
                let q = (p.0 + (t.0 - p.0) / d * st, p.1 + (t.1 - p.1) / d * st);
                if self.g.count(p, q, self.r) > 0 {
                    break;
                }
                pts.push(q);
                p = q;
            }
        }
        while walked < 3.0 * self.g.hn() {
            let Some(m) = self.material_dir(p) else { break };
            let q = (p.0 + self.step * m.cos(), p.1 + self.step * m.sin());
            if !self.g.ok_at(q.0, q.1) || self.g.count(p, q, self.r) > 0 {
                break;
            }
            pts.push(q);
            p = q;
            walked += self.step;
        }
        while *budget > 0 {
            *budget -= 1;
            crate::cam::cancel::check();
            // Towards the material at most 45° per step (a smooth pass that
            // follows a convex edge over steps), away from it up to 90°.
            let mut lo = hd - 0.5 * FRAC_PI_2;
            // Away from the material: the leftmost allowed direction up to 90°
            // (beside a wall the full turn may leave the area).
            let mut hi = hd + FRAC_PI_2;
            let mut f_hi = self.step_phi(p, hi);
            let mut k = 0;
            while !f_hi.is_finite() && k < 5 {
                k += 1;
                hi = hd + FRAC_PI_2 - k as f64 * 0.25 * FRAC_PI_2;
                f_hi = self.step_phi(p, hi);
            }
            if f_hi > self.phi_t {
                break; // no direction keeps the engagement
            }
            let f_lo = self.step_phi(p, lo);
            let a = if f_lo.is_finite() && f_lo <= self.phi_t {
                if f_lo < self.phi_min {
                    break; // the pass has left the material
                }
                lo
            } else {
                for _ in 0..BISECT {
                    let mid = 0.5 * (lo + hi);
                    if self.step_phi(p, mid) > self.phi_t {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                hi
            };
            let q = (p.0 + self.step * a.cos(), p.1 + self.step * a.sin());
            let n = self.g.stamp(p, q, self.r, &mut log);
            taken += n;
            idle = if n == 0 { idle + self.step } else { 0.0 };
            if idle > 2.0 * self.step {
                // In air: the pass ends here (the air steps are dropped).
                pts.truncate(pts.len().saturating_sub(1));
                break;
            }
            pts.push(q);
            p = q;
            hd = a.rem_euclid(TAU);
        }
        (pts, log, taken)
    }

    /// A straight move at depth meets no material (exact, fine raster) and
    /// stays in the allowed area.
    fn clear_line(&self, a: P, c: P) -> bool {
        if self.g.count(a, c, self.r - 0.5 * self.g.h) > 0 {
            return false;
        }
        let l = (c.0 - a.0).plane_len(c.1 - a.1);
        let n = (l / self.g.h).ceil().max(1.0) as usize;
        (0..=n).all(|i| {
            let t = i as f64 / n as f64;
            let (x, y) = (a.0 + (c.0 - a.0) * t, a.1 + (c.1 - a.1) * t);
            // Exact: inside the allowed area (the raster flips cell by cell
            // along its edge, where the ways along the cleared area run).
            self.g.ok_at(x, y) || self.area_tol.iter().filter(|ring| super::region::point_in_poly(x, y, ring)).count() % 2 == 1
        })
    }

    /// Shortest way `a` → `c` at depth through the cleared area, at most
    /// `limit` long (a link around obstacles): A* over
    /// the navigation cells whose tool disc is free of material, then pulled
    /// straight; every piece is checked exactly ([`Self::clear_line`]).
    fn resolve_link(&self, a: P, c: P, limit: f64) -> Option<Vec<P>> {
        use std::cmp::Reverse;
        use std::collections::{BinaryHeap, HashMap};
        if (c.0 - a.0).plane_len(c.1 - a.1) > limit {
            return None;
        }
        let g = &self.g;
        let hn = g.hn();
        let off = 0.5 * (g.f as f64 - 1.0) * g.h;
        let cell = |p: P| -> Option<usize> {
            let i = ((p.0 - g.x0 - off) / hn).round();
            let j = ((p.1 - g.y0 - off) / hn).round();
            (i >= 0.0 && j >= 0.0 && i < g.nnx as f64 && j < g.nny as f64).then(|| j as usize * g.nnx + i as usize)
        };
        // Disc clear with room for the chord between neighbouring centres.
        let rr = self.r - 0.5 * g.h + 0.05;
        let mut free: HashMap<usize, bool> = HashMap::new();
        let mut is_free = |k: usize| -> bool {
            *free.entry(k).or_insert_with(|| {
                let p = g.nat(k);
                g.nok[k] && g.ok_at(p.0, p.1) && g.count(p, p, rr) == 0
            })
        };
        // End cells: free cells near each end, joined to it by a clear line
        // (the ends lie beside the material, their own cell often does not).
        let near = |p: P, is_free: &mut dyn FnMut(usize) -> bool| -> Vec<usize> {
            let Some(k0) = cell(p) else { return Vec::new() };
            let (i0, j0) = ((k0 % g.nnx) as i64, (k0 / g.nnx) as i64);
            let mut v = Vec::new();
            for dj in -3..=3_i64 {
                for di in -3..=3_i64 {
                    let (i, j) = (i0 + di, j0 + dj);
                    if i < 0 || j < 0 || i >= g.nnx as i64 || j >= g.nny as i64 {
                        continue;
                    }
                    let k = j as usize * g.nnx + i as usize;
                    if is_free(k) && self.clear_line(p, g.nat(k)) {
                        v.push(k);
                    }
                }
            }
            v
        };
        let starts = near(a, &mut is_free);
        let goals = near(c, &mut is_free);
        if starts.is_empty() || goals.is_empty() {
            return None;
        }
        let hd = |k: usize| {
            let p = g.nat(k);
            (p.0 - c.0).plane_len(p.1 - c.1)
        };
        let key = |v: f64| (v * 1e4) as i64;
        let mut best: HashMap<usize, f64> = HashMap::new();
        let mut prev: HashMap<usize, usize> = HashMap::new();
        let mut open = BinaryHeap::new();
        for &k in &starts {
            let p = g.nat(k);
            let d = (p.0 - a.0).plane_len(p.1 - a.1);
            best.insert(k, d);
            open.push(Reverse((key(d + hd(k)), k)));
        }
        let mut found: Option<usize> = None;
        while let Some(Reverse((_, k))) = open.pop() {
            if goals.contains(&k) {
                found = Some(k);
                break;
            }
            let gk = best[&k];
            let (i, j) = ((k % g.nnx) as i64, (k / g.nnx) as i64);
            for (di, dj) in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
                let (ii, jj) = (i + di, j + dj);
                if ii < 0 || jj < 0 || ii >= g.nnx as i64 || jj >= g.nny as i64 {
                    continue;
                }
                let kk = jj as usize * g.nnx + ii as usize;
                let gn = gk + hn * if di != 0 && dj != 0 { std::f64::consts::SQRT_2 } else { 1.0 };
                if gn + hd(kk) > limit || best.get(&kk).is_some_and(|&b| b <= gn) || !is_free(kk) {
                    continue;
                }
                best.insert(kk, gn);
                prev.insert(kk, k);
                open.push(Reverse((key(gn + hd(kk)), kk)));
            }
        }
        let kc = found?;
        let mut cells = vec![kc];
        while let Some(&p) = prev.get(cells.last().unwrap()) {
            cells.push(p);
        }
        cells.reverse();
        let mut raw = vec![a];
        raw.extend(cells.iter().map(|&k| g.nat(k)));
        raw.push(c);
        // Pulled straight: from each point the farthest one in clear sight.
        let mut out = vec![a];
        let mut i = 0;
        while i + 1 < raw.len() {
            let mut j = raw.len() - 1;
            while j > i + 1 && !self.clear_line(raw[i], raw[j]) {
                j -= 1;
            }
            if !self.clear_line(raw[i], raw[j]) {
                return None;
            }
            out.push(raw[j]);
            i = j;
        }
        let len: f64 = out.windows(2).map(|w| (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1)).sum();
        (len <= limit).then_some(out)
    }

    /// A short way `a` → `c` at depth that meets material but takes at most
    /// ae per distance on every step (inside the allowed area): it is cut
    /// instead of lifting. The cells it takes are cleared (`log` for undo);
    /// `false` leaves the raster as it was.
    fn cut_link(&mut self, a: P, c: P, log: &mut Vec<(usize, u64)>) -> bool {
        let l = (c.0 - a.0).plane_len(c.1 - a.1);
        if l > 2.0 * self.r {
            return false;
        }
        let n = (l / self.step).ceil().max(1.0) as usize;
        let mark = log.len();
        let mut p = a;
        for i in 1..=n {
            let t = i as f64 / n as f64;
            let q = (a.0 + (c.0 - a.0) * t, a.1 + (c.1 - a.1) * t);
            let inside = self.g.ok_at(q.0, q.1) || self.area_tol.iter().filter(|ring| super::region::point_in_poly(q.0, q.1, ring)).count() % 2 == 1;
            let d = (q.0 - p.0).plane_len(q.1 - p.1).max(self.step);
            if !inside || self.g.count(p, q, self.r) as f64 * self.g.h * self.g.h / d > self.phi_t {
                for &(at, old) in log[mark..].iter().rev() {
                    self.g.mat[at] = old;
                }
                log.truncate(mark);
                return false;
            }
            self.g.stamp(p, q, self.r, log);
            p = q;
        }
        true
    }

    /// A pass may start at `p` heading `a` (material on the right): the
    /// tool stands clear there, turning away keeps the engagement, and some
    /// allowed direction takes a worthwhile cut.
    fn start_ok(&self, p: P, a: f64) -> bool {
        let rr = self.r - 0.5 * self.g.h;
        if !self.g.ok_at(p.0, p.1) || self.g.count(p, p, rr) > 0 {
            return false;
        }
        // Too little material in reach of every probe below (all of them lie
        // in this disc): no start, whatever the direction. Most points
        // beside thin rests end here.
        let probe = self.step + 1.5 * self.g.h;
        let most = self.g.count(p, p, r_probe(self.r, probe)) as f64 * self.g.h * self.g.h / self.step;
        if most * (1.0 + 1e-6) < self.phi_min {
            return false;
        }
        // Some allowed direction keeps the engagement (beside a wall the
        // way straight away from the material may leave the area).
        if !(-2..=4).any(|k| self.step_phi(p, a + k as f64 * 0.25 * FRAC_PI_2) <= self.phi_t) {
            return false;
        }
        (0..=8).any(|i| {
            let d = a - FRAC_PI_2 + i as f64 * PI / 8.0;
            let q = (p.0 + probe * d.cos(), p.1 + probe * d.sin());
            self.g.ok_at(q.0, q.1) && self.removal(p, q) * probe / self.step >= self.phi_min
        })
    }

    /// A point near `s` to go down in air (no material within `clear` of
    /// it, allowed, a straight clear way to `s`): the nearest such point,
    /// searched up to `reach`.
    fn air_point(&self, s: P, clear: f64, reach: f64, away: f64) -> Option<P> {
        let st = 2.0 * self.g.h;
        let mut t = st;
        // Directions from straight away from the material outwards.
        let dirs: Vec<f64> = (0..24)
            .map(|k| {
                let o = (k as f64 / 2.0).ceil() * TAU / 24.0;
                if k % 2 == 1 { away + o } else { away - o }
            })
            .collect();
        while t <= reach {
            for &d in &dirs {
                let e = (s.0 + t * d.cos(), s.1 + t * d.sin());
                if self.g.ok_at(e.0, e.1) && self.g.count(e, e, clear) == 0 && self.clear_line(e, s) {
                    return Some(e);
                }
            }
            t += st;
        }
        None
    }

    /// Edge of the cleared area: the tool centres just clear of the material.
    fn edge(&self, mat: &[Vec<P>], safe: &[Vec<P>]) -> Edge {
        let grown = offset(mat, self.r + 0.5 * self.g.h, true);
        Edge { rings: super::adaptive::difference(safe, &grown), no_start: Default::default() }
    }

    /// The start nearest to `near` over all edges of the cleared area of
    /// this component (the first entry, from the chosen side).
    fn engage_nearest(&self, edge: &Edge, comp: u32, near: P, banned: &[P]) -> Option<(P, f64, Vec<P>)> {
        let in_comp = |q: &P| self.g.idx(q.0, q.1).is_some_and(|k| self.g.comp[k] == comp);
        let mut cand: Vec<(f64, P, f64)> = Vec::new();
        for ring in edge.rings.iter().filter(|ring| ring.len() >= 3 && ring.iter().any(in_comp)) {
            let n = ring.len();
            for t in 0..n {
                let (a, c) = (ring[t], ring[(t + 1) % n]);
                let l = (c.0 - a.0).plane_len(c.1 - a.1);
                if l < 1e-9 || self.g.count(a, c, self.r + 2.0 * self.g.h) == 0 {
                    continue;
                }
                let hd = (c.1 - a.1).atan2(c.0 - a.0);
                let m = (l / self.step).ceil().max(1.0) as usize;
                for u in 0..m {
                    let f = u as f64 / m as f64;
                    let p = (a.0 + (c.0 - a.0) * f, a.1 + (c.1 - a.1) * f);
                    cand.push(((p.0 - near.0).plane_len(p.1 - near.1), p, hd));
                }
            }
        }
        cand.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        cand.into_iter()
            .find(|&(_, p, hd)| !banned.iter().any(|b| (b.0 - p.0).plane_len(b.1 - p.1) < 2.0 * self.g.h) && edge.start_ok(self, p, hd))
            .map(|(_, p, hd)| (p, hd, Vec::new()))
    }

    /// Next pass start (engage point): walking along the edge of the
    /// cleared area — the tool-centre positions just clear of the material —
    /// from the point nearest to `from`, in the edge's direction (free area
    /// on the left, material on the right: climb milling), the first
    /// position where a pass can start. Edges of this component only,
    /// nearest first.
    fn engage(&self, edge: &Edge, comp: u32, from: P, banned: &[P]) -> Option<(P, f64, Vec<P>)> {
        let in_comp = |q: &P| self.g.idx(q.0, q.1).is_some_and(|k| self.g.comp[k] == comp);
        let mut rings: Vec<(f64, usize, &Vec<P>)> = edge
            .rings
            .iter()
            .filter(|ring| ring.len() >= 3 && ring.iter().any(in_comp))
            .map(|ring| {
                let (i0, d) = ring
                    .iter()
                    .enumerate()
                    .map(|(i, q)| (i, (q.0 - from.0).plane_len(q.1 - from.1)))
                    .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
                    .unwrap();
                (d, i0, ring)
            })
            .collect();
        rings.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let near_banned = |p: P| banned.iter().any(|b| (b.0 - p.0).plane_len(b.1 - p.1) < 2.0 * self.g.h);
        for (_, i0, ring) in rings {
            let n = ring.len();
            // The way walked along the edge (clear: r + ½ cell off the material).
            let mut walk: Vec<P> = vec![ring[i0]];
            for t in 0..n {
                let (a, c) = (ring[(i0 + t) % n], ring[(i0 + t + 1) % n]);
                if t > 0 {
                    walk.push(a);
                }
                let l = (c.0 - a.0).plane_len(c.1 - a.1);
                if l < 1e-9 {
                    continue;
                }
                // A piece of the edge with no material in reach (along a
                // wall, beside air) holds no start.
                if self.g.count(a, c, self.r + 2.0 * self.g.h) == 0 {
                    continue;
                }
                let hd = (c.1 - a.1).atan2(c.0 - a.0);
                let m = (l / self.step).ceil().max(1.0) as usize;
                for u in 0..m {
                    let f = u as f64 / m as f64;
                    let p = (a.0 + (c.0 - a.0) * f, a.1 + (c.1 - a.1) * f);
                    if !near_banned(p) && edge.start_ok(self, p, hd) {
                        walk.push(p);
                        return Some((p, hd, walk));
                    }
                }
            }
        }
        None
    }

    /// Material cells of a component (its tool reach).
    fn material_left(&self, reach: &[bool]) -> usize {
        let n = (0..self.g.nx * self.g.ny).filter(|&k| reach[k] && self.g.m(k)).count();
        n
    }
}

/// Radius about a point that holds the disc of radius `r` moved by `probe`
/// from it in any direction.
fn r_probe(r: f64, probe: f64) -> f64 {
    r + probe + 1e-6
}

/// The edge of the cleared area ([`Planner::edge`]) and the places on it no
/// pass can start at. Both hold while the material and the smallest
/// engagement stay as they are: a refused pass puts its material back, the
/// next search meets the same edge again.
struct Edge {
    rings: Vec<Vec<P>>,
    no_start: std::cell::RefCell<std::collections::HashSet<[u64; 3]>>,
}

impl Edge {
    /// [`Planner::start_ok`], asked once per place and heading.
    fn start_ok(&self, pl: &Planner, p: P, hd: f64) -> bool {
        let key = [p.0.to_bits(), p.1.to_bits(), hd.to_bits()];
        if self.no_start.borrow().contains(&key) {
            return false;
        }
        let ok = pl.start_ok(p, hd);
        if !ok {
            self.no_start.borrow_mut().insert(key);
        }
        ok
    }
}

/// Navigation cell size for fine cell `h` and tool radius `r` (≈ r/8).
fn pl_hn(h: f64, r: f64) -> f64 {
    h * ((0.125 * r / h).round()).max(1.0)
}

/// Douglas–Peucker within `tol` (open polyline).
fn simplify(p: &[P], tol: f64) -> Vec<P> {
    if p.len() < 3 {
        return p.to_vec();
    }
    let mut keep = vec![false; p.len()];
    keep[0] = true;
    keep[p.len() - 1] = true;
    let mut stack = vec![(0usize, p.len() - 1)];
    while let Some((a, c)) = stack.pop() {
        let (ax, ay) = p[a];
        let (dx, dy) = (p[c].0 - ax, p[c].1 - ay);
        let l2 = dx * dx + dy * dy;
        let (mut best, mut bi) = (0.0, 0);
        for (i, q) in p.iter().enumerate().take(c).skip(a + 1) {
            // Distance to the segment (not the line: a pass may turn back).
            let t = if l2 > 0.0 { (((q.0 - ax) * dx + (q.1 - ay) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
            let d = (ax + t * dx - q.0).plane_len(ay + t * dy - q.1);
            if d > best {
                (best, bi) = (d, i);
            }
        }
        if best > tol {
            keep[bi] = true;
            stack.push((a, bi));
            stack.push((bi, c));
        }
    }
    p.iter().zip(keep).filter(|(_, k)| *k).map(|(q, _)| *q).collect()
}

fn path(motion: i32, q: &[P]) -> AdaptivePath {
    AdaptivePath { motion, xy: q.iter().flat_map(|&(x, y)| [x, y]).collect() }
}

/// Plan one level. `stock`: where material is (outer rings, holes by
/// orientation); `paths`: machining boundary (outer rings counter-clockwise,
/// islands clockwise) — the tool keeps R + stock_to_leave off it. With
/// `op_type` 1 the region is the stock's surroundings minus `paths`.
pub fn run(params: &AdaptiveParams, stock: &[Vec<P>], paths: &[Vec<P>]) -> Result<Vec<AdaptiveRegion>, String> {
    let r = 0.5 * params.tool_diameter;
    if r <= 1e-6 || paths.is_empty() {
        return Err("adaptive: no tool or boundary".into());
    }
    let ae = (params.step_over_factor * params.tool_diameter).clamp(0.01 * r, 2.0 * r);
    let aw = params.stock_to_leave.max(0.0);
    // Machining region (material boundary).
    let region: Vec<Vec<P>> = if params.op_type == 1 {
        let mut reg: Vec<Vec<P>> = offset(stock, 2.0 * r + 1.0, false)
            .into_iter()
            .map(|mut q| {
                if polygon::signed_area(&q) < 0.0 {
                    q.reverse();
                }
                q
            })
            .collect();
        for p in paths {
            let mut q = p.clone();
            if polygon::signed_area(&q) > 0.0 {
                q.reverse();
            }
            reg.push(q);
        }
        reg
    } else {
        paths.to_vec()
    };
    // Allowed tool centres and the tool's reach.
    let area = offset(&region, -(r + aw), true);
    if area.is_empty() {
        return Ok(Vec::new());
    }
    let reach = offset(&area, r, true);
    let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for &(x, y) in reach.iter().flatten() {
        (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
    }
    let mut h = (r / 40.0).clamp(0.02, 0.5);
    while ((x1 - x0 + 2.0 * r) / h) * ((y1 - y0 + 2.0 * r) / h) > MAX_CELLS {
        h *= 1.25;
    }
    let (x0, y0) = (x0 - r - 2.0 * h, y0 - r - 2.0 * h);
    let nx = ((x1 + r + 2.0 * h - x0) / h).ceil() as usize + 1;
    let ny = ((y1 + r + 2.0 * h - y0) / h).ceil() as usize + 1;
    let in_stock = fill(stock, x0, y0, h, nx, ny);
    let in_reach = fill(&reach, x0, y0, h, nx, ny);
    let safe = offset(&area, -0.75 * h, true);
    let ok = fill(&safe, x0, y0, h, nx, ny);
    let matb: Vec<bool> = in_stock.iter().zip(&in_reach).map(|(s, r)| *s && *r).collect();
    let (mat, w) = Grid::bits_of(&matb, nx, ny);
    // Components of the allowed area (4-connected).
    let mut comp = vec![u32::MAX; nx * ny];
    let mut ncomp = 0u32;
    for s in 0..nx * ny {
        if !ok[s] || comp[s] != u32::MAX {
            continue;
        }
        let mut st = vec![s];
        comp[s] = ncomp;
        while let Some(k) = st.pop() {
            let (i, j) = (k % nx, k / nx);
            let mut nb = Vec::with_capacity(4);
            if i + 1 < nx {
                nb.push(k + 1);
            }
            if i > 0 {
                nb.push(k - 1);
            }
            if j + 1 < ny {
                nb.push(k + nx);
            }
            if j > 0 {
                nb.push(k - nx);
            }
            for kk in nb {
                if ok[kk] && comp[kk] == u32::MAX {
                    comp[kk] = ncomp;
                    st.push(kk);
                }
            }
        }
        ncomp += 1;
    }
    // Navigation cells of about r/8.
    let f = ((0.125 * r / h).round() as usize).max(1);
    let (nnx, nny) = (nx.div_ceil(f), ny.div_ceil(f));
    let mut g = Grid { x0, y0, h, nx, ny, mat, w, ok, comp, f, nnx, nny, nok: Vec::new(), ncomp: Vec::new(), edt: Vec::new() };
    g.init_nav();
    // Hard limit ae (engagement angle φ = arccos(1 − ae/R) follows); a
    // pass ends below 15 % of it (slivers stay for the finishing ring).
    let phi_t = ae;
    let phi_min = (0.15 * ae).max(1.5 * h).min(0.5 * ae);
    // Free navigation cell (search only): no block with material nearer
    // than r − ¾ cell; every way and start found is checked exactly on the
    // fine raster.
    let hn = pl_hn(h, r);
    let rf = (r - 0.71 * hn).max(0.5 * r);
    let mut pl = Planner {
        g,
        r,
        phi_t,
        phi_min,
        step: (0.1 * r).clamp(1.5 * h, 1.0),
        free2: (rf / hn) * (rf / hn),
        area_tol: offset(&area, 0.02, true),
        ae,
    };
    pl.g.update_edt();
    // Output points within 0.02 mm of the planned pass: coarser
    // straightening let the measured engagement grow beyond the plan.
    let tol = params.tolerance.clamp(0.005, 0.02).min(0.1 * pl.ae);
    let hr_want = 0.5 * params.helix_ramp_diameter.max(0.0);
    // Keep-tool-down ratio: a way at depth through the cleared
    // area may be at most this many times the direct distance.
    let keep_ratio = params.keep_tool_down_ratio.max(1.0);
    // Components in a fixed order: by their lowest cell.
    let mut budget: usize = 4_000_000;
    let mut out = Vec::new();
    // The material as polygons (for the edge of the cleared area) next to
    // the raster (for the engagement).
    let mut mat_poly = super::adaptive::intersect(stock, &reach);
    let nk = nx * ny;
    for c in 0..ncomp {
        // Reach of this component: cells within r of its allowed cells.
        let mut cr = vec![false; nk];
        {
            let rc = (r / h).ceil() as i64;
            for k in 0..nk {
                if pl.g.comp[k] != c {
                    continue;
                }
                let (i, j) = ((k % nx) as i64, (k / nx) as i64);
                // Only rim cells widen the reach.
                let rim = [(1, 0), (-1, 0), (0, 1), (0, -1)].iter().any(|&(di, dj)| {
                    let (ii, jj) = (i + di, j + dj);
                    ii < 0 || jj < 0 || ii >= nx as i64 || jj >= ny as i64 || pl.g.comp[(jj as usize) * nx + ii as usize] != c
                });
                if !rim {
                    cr[k] = true;
                    continue;
                }
                for jj in (j - rc).max(0)..=(j + rc).min(ny as i64 - 1) {
                    for ii in (i - rc).max(0)..=(i + rc).min(nx as i64 - 1) {
                        if (((ii - i) * (ii - i) + (jj - j) * (jj - j)) as f64) * h * h <= r * r {
                            cr[(jj as usize) * nx + ii as usize] = true;
                        }
                    }
                }
            }
        }
        if pl.material_left(&cr) == 0 {
            continue;
        }
        let mut banned: Vec<P> = Vec::new();
        let mut last_pass: Vec<P> = Vec::new();
        let mut entries_left = 8;
        // Round 0: passes worth their way; round 1: the remaining slivers.
        let mut cleanup = false;
        let phi_min0 = pl.phi_min;
        let mut cur: Option<P> = None;
        let mut rg: Option<AdaptiveRegion> = None;
        let mut regions_c: Vec<AdaptiveRegion> = Vec::new();
        let mut edge: Option<Edge> = None;
        loop {
            // Next pass start: along the edge of the cleared area, from the
            // current point — or, at the start, from outside (beside the
            // material, nearest to the chosen entry side).
            let found = match cur {
                Some(p) => pl.engage(edge.get_or_insert_with(|| pl.edge(&mat_poly, &safe)), c, p, &banned),
                None if !params.force_inside_out => {
                    let hint = if params.use_entry_hint { (params.entry_hint_x, params.entry_hint_y) } else { (x0, y0) };
                    pl.engage_nearest(edge.get_or_insert_with(|| pl.edge(&mat_poly, &safe)), c, hint, &banned)
                }
                None => None,
            };
            let (s, a, walk) = match found {
                Some(f) => f,
                None if !cleanup && cur.is_some() && pl.material_left(&cr) > 0 => {
                    // Nothing reachable may stay: a sliver of one level
                    // stacks up over the levels and bands below.
                    cleanup = true;
                    pl.phi_min = (0.25 * h).min(phi_min0);
                    if let Some(e) = &edge {
                        e.no_start.borrow_mut().clear();
                    }
                    banned.clear();
                    continue;
                }
                None => {
                    // No start beside the cleared area: helix in the material
                    // (a new region with its own entry), at the allowed cell
                    // farthest from the area's edge that still has material.
                    // Rests smaller than a tool disc (corners, walls) are the
                    // finishing ring's; a new entry only for real material.
                    let rest = pl.material_left(&cr) as f64 * h * h;
                    if entries_left == 0 || (rg.is_some() && rest < std::f64::consts::PI * r * r) || rest < 0.5 * r * r {
                        break;
                    }
                    entries_left -= 1;
                    pl.g.update_edt();
                    // Distance to the edge of the allowed area (navigation cells).
                    let (nnx, nny) = (pl.g.nnx, pl.g.nny);
                    let big = ((nnx * nnx + nny * nny) as f64) * 4.0 + 1.0;
                    let mut d2: Vec<f64> = (0..nnx * nny).map(|k| if pl.g.ncomp[k] != c { 0.0 } else { big }).collect();
                    edt_2d(&mut d2, nnx, nny);
                    let mut best: Option<(f64, usize)> = None;
                    for k in 0..nnx * nny {
                        if pl.g.ncomp[k] != c || pl.g.edt[k] >= pl.free2 {
                            continue;
                        }
                        if best.is_none_or(|b| d2[k] > b.0) {
                            best = Some((d2[k], k));
                        }
                    }
                    let Some((dd, k)) = best else { break };
                    let ctr = pl.g.nat(k);
                    let hn = pl.g.hn();
                    let hr = hr_want.min((dd.sqrt() * hn - hn) * 0.95).max(0.0);
                    let mut log = Vec::new();
                    // The helix bore: disc of hr + r about the centre.
                    pl.g.stamp(ctr, ctr, hr + r, &mut log);
                    mat_poly = super::adaptive::difference(&mat_poly, &super::adaptive::sweep(&[vec![ctr]], hr + r));
                    edge = None;
                    if let Some(done) = rg.take() {
                        regions_c.push(done);
                    }
                    rg = Some(AdaptiveRegion {
                        helix_x: ctr.0,
                        helix_y: ctr.1,
                        start_x: ctr.0 + hr,
                        start_y: ctr.1,
                        paths: Vec::new(),
                    });
                    cur = Some((ctr.0 + hr, ctr.1));
                    continue;
                }
            };
            // The way there (decided before the pass): at depth over cleared
            // area — straight, along the edge of the cleared area, or back
            // along the last pass (keep-tool-down ratio) — else a lift.
            let limit = cur.map_or(0.0, |from| keep_ratio * (from.0 - s.0).plane_len(from.1 - s.1));
            let mut link_log: Vec<(usize, u64)> = Vec::new();
            let mut way_cut = false;
            let way: Option<Vec<P>> = cur.and_then(|from| {
                let l = (from.0 - s.0).plane_len(from.1 - s.1);
                if l <= 1e-9 {
                    return Some(Vec::new());
                }
                if pl.clear_line(from, s) {
                    return Some(vec![from, s]);
                }
                if walk.len() >= 2 && pl.clear_line(from, walk[0]) {
                    let mut w = vec![from];
                    w.extend_from_slice(&walk);
                    let len: f64 = w.windows(2).map(|q| (q[1].0 - q[0].0).plane_len(q[1].1 - q[0].1)).sum();
                    if len <= limit {
                        let sw = simplify(&w, tol);
                        if sw.windows(2).all(|q| pl.clear_line(q[0], q[1])) {
                            return Some(sw);
                        }
                        if w.windows(2).all(|q| pl.clear_line(q[0], q[1])) {
                            return Some(w);
                        }
                    }
                }
                if last_pass.len() >= 2 && last_pass.last().is_some_and(|e| (e.0 - from.0).plane_len(e.1 - from.1) < 1e-6) {
                    let mut back = 0.0;
                    let mut k = last_pass.len() - 1;
                    while k > 0 {
                        back += (last_pass[k].0 - last_pass[k - 1].0).plane_len(last_pass[k].1 - last_pass[k - 1].1);
                        k -= 1;
                        if back > limit {
                            break;
                        }
                        let q = last_pass[k];
                        if back + (q.0 - s.0).plane_len(q.1 - s.1) <= limit && pl.clear_line(q, s) {
                            let mut w: Vec<P> = last_pass[k..].iter().rev().copied().collect();
                            w.push(s);
                            return Some(simplify(&w, tol));
                        }
                    }
                }
                pl.resolve_link(from, s, limit)
            });
            // A short way that meets material within ae: cut, no lift.
            let way = match (way, cur) {
                (None, Some(from)) if pl.cut_link(from, s, &mut link_log) => {
                    way_cut = true;
                    Some(vec![from, s])
                }
                (w, _) => w,
            };
            // After a lift, and at a region's first entry, the pass begins at
            // a point where the tool goes down in air (the material's edge is
            // too close for that) and runs in air up to the material. The
            // first entry looks for room as for an entry beside the stock.
            let (start, target) = if way.is_none() {
                let (clear, reach) = if cur.is_none() { (r + 4.0, 3.0 * r + 4.0) } else { (r + 1.0, 2.0 * r) };
                let away = a + FRAC_PI_2;
                // First entry: as far straight out as the area allows (the
                // region has room beside the stock for the entry clearance).
                let far = if cur.is_none() {
                    let (c, sn) = (away.cos(), away.sin());
                    let cap = r + 2.0 * params.tool_diameter;
                    let mut t = 0.0;
                    let mut last = None;
                    while t + h <= cap {
                        t += h;
                        let e = (s.0 + t * c, s.1 + t * sn);
                        if !pl.g.ok_at(e.0, e.1) {
                            break;
                        }
                        last = Some(e);
                    }
                    last.filter(|e| (e.0 - s.0).plane_len(e.1 - s.1) >= 4.0 && pl.clear_line(*e, s))
                } else {
                    None
                };
                let e = far.or_else(|| pl.air_point(s, clear, reach, away)).or_else(|| if cur.is_none() { pl.air_point(s, r + 1.0, 2.0 * r, away) } else { None });
                match e {
                    Some(e) => (e, Some(s)),
                    None => (s, None),
                }
            } else {
                (s, None)
            };
            let (pts, log, taken) = pl.pass(start, a, target, &mut budget);
            // A pass worth its way: at least ae_min · R of area (slivers along
            // the walls are the finishing ring's).
            let min_area = if cleanup { 0.5 * h * h } else { pl.phi_min * r };
            if pts.len() < 2 || (taken as f64) * h * h < min_area {
                // Nothing taken: undo, never start there again.
                for &(at, old) in log.iter().rev().chain(link_log.iter().rev()) {
                    pl.g.mat[at] = old;
                }
                banned.push(s);
                if budget == 0 {
                    break;
                }
                continue;
            }
            // A region begins at the first pass taken from outside (its entry
            // is that pass's start, in air beside the material).
            if rg.is_none() {
                rg = Some(AdaptiveRegion {
                    helix_x: start.0,
                    helix_y: start.1,
                    start_x: start.0,
                    start_y: start.1,
                    paths: Vec::new(),
                });
            }
            let region = rg.as_mut().unwrap();
            if let Some(from) = cur {
                match &way {
                    Some(w) if w.len() >= 2 && way_cut => region.paths.push(path(MT_CUTTING, w)),
                    Some(w) if w.len() >= 2 => region.paths.push(path(MT_LINK_CLEAR, w)),
                    Some(_) => {}
                    None => region.paths.push(path(MT_LINK_NOT_CLEAR, &[from])),
                }
            }
            let out_pts = simplify(&pts, tol);
            region.paths.push(path(MT_CUTTING, &out_pts));
            // Swept area in pieces (a long spiral swept at once makes the
            // polygon union very slow); overlapping pieces, read non-zero.
            let pieces: Vec<Vec<P>> = out_pts.chunks(63).enumerate().map(|(i, c)| {
                let mut v = Vec::with_capacity(c.len() + 1);
                if i > 0 {
                    v.push(out_pts[i * 63 - 1]);
                }
                v.extend_from_slice(c);
                v
            }).collect();
            let mut pieces = pieces;
            if way_cut {
                pieces.extend(way.clone());
            }
            let sw = super::adaptive::sweep(&pieces, r);
            mat_poly = super::adaptive::difference(&mat_poly, &sw);
            edge = None;
            cur = pts.last().copied();
            last_pass = pts;
            if budget == 0 {
                break;
            }
        }
        pl.phi_min = phi_min0;
        // Finishing ring along the area's edge (climb: outer rings
        // counter-clockwise, islands clockwise). Where it would take more
        // than ae, rings parallel to it come first, k · ae inside, from the
        // outside of the rest inwards — only the stretches that meet
        // material (accepted plan „Restkeile stufenweise abtragen“).
        if params.finishing_profile {
            if let Some(region) = rg.as_mut() {
                let mine: Vec<Vec<P>> = area
                    .iter()
                    .filter(|ring| {
                        ring.iter().any(|p| {
                            (-2..=2_i64).any(|dj| {
                                (-2..=2_i64).any(|di| {
                                    pl.g.idx(p.0 + di as f64 * h, p.1 + dj as f64 * h).is_some_and(|k| pl.g.comp[k] == c)
                                })
                            })
                        })
                    })
                    .cloned()
                    .collect();
                let samples = |ring: &[P], st: f64| -> Vec<P> {
                    let mut out = Vec::new();
                    let n = ring.len();
                    for i in 0..n {
                        let (a, b) = (ring[i], ring[(i + 1) % n]);
                        let l = (b.0 - a.0).plane_len(b.1 - a.1);
                        let m = (l / st).ceil().max(1.0) as usize;
                        for t in 0..m {
                            let u = t as f64 / m as f64;
                            out.push((a.0 + (b.0 - a.0) * u, a.1 + (b.1 - a.1) * u));
                        }
                    }
                    out
                };
                let st = pl.step;
                // Heaviest engagement of the finishing rings as they stand.
                let mut worst: f64 = 0.0;
                for ring in &mine {
                    let sm = samples(ring, st);
                    for i in 0..sm.len() {
                        worst = worst.max(pl.removal(sm[i], sm[(i + 1) % sm.len()]));
                    }
                }
                // A wedge is at most the tool's reach thick (2R).
                let n_max = (2.0 * r / ae).ceil() as usize;
                let n_app = if worst > ae { ((worst / ae).ceil() as usize).saturating_sub(1).min(n_max) } else { 0 };
                let link = |pl: &mut Planner, region: &mut AdaptiveRegion, from: P, to: P| {
                    if (from.0 - to.0).plane_len(from.1 - to.1) < 1e-9 {
                        return;
                    }
                    let mut log = Vec::new();
                    if pl.clear_line(from, to) {
                        region.paths.push(path(MT_LINK_CLEAR, &[from, to]));
                    } else if let Some(w) = pl.resolve_link(from, to, keep_ratio * (from.0 - to.0).plane_len(from.1 - to.1)) {
                        region.paths.push(path(MT_LINK_CLEAR, &w));
                    } else if pl.cut_link(from, to, &mut log) {
                        region.paths.push(path(MT_CUTTING, &[from, to]));
                    } else {
                        region.paths.push(path(MT_LINK_NOT_CLEAR, &[from]));
                    }
                };
                for k in (1..=n_app).rev() {
                    for ring in offset(&mine, -(k as f64) * ae, true) {
                        let sm = samples(&ring, st);
                        let m = sm.len();
                        if m < 3 {
                            continue;
                        }
                        let hit: Vec<bool> = (0..m).map(|i| pl.g.count(sm[i], sm[(i + 1) % m], r) > 0).collect();
                        let Some(gap0) = hit.iter().position(|h| !h) else {
                            let mut q = sm.clone();
                            q.push(sm[0]);
                            let from = cur.unwrap_or(q[0]);
                            link(&mut pl, region, from, q[0]);
                            let mut log = Vec::new();
                            for w in q.windows(2) {
                                pl.g.stamp(w[0], w[1], r, &mut log);
                            }
                            region.paths.push(path(MT_CUTTING, &simplify(&q, tol)));
                            cur = q.last().copied();
                            pl.g.update_edt();
                            continue;
                        };
                        // Runs of material in ring order (from a free sample), each
                        // with one free sample before and after.
                        let mut t = 0;
                        while t < m {
                            if !hit[(gap0 + t) % m] {
                                t += 1;
                                continue;
                            }
                            let a0 = t;
                            while t < m && hit[(gap0 + t) % m] {
                                t += 1;
                            }
                            let q: Vec<P> = (a0.saturating_sub(1)..=t.min(m)).map(|u| sm[(gap0 + u) % m]).collect();
                            let from = cur.unwrap_or(q[0]);
                            link(&mut pl, region, from, q[0]);
                            let mut log = Vec::new();
                            for w in q.windows(2) {
                                pl.g.stamp(w[0], w[1], r, &mut log);
                            }
                            region.paths.push(path(MT_CUTTING, &simplify(&q, tol)));
                            cur = q.last().copied();
                            pl.g.update_edt();
                        }
                    }
                }
                // Convex corners of the finishing ring rounded (radius ρc): the
                // tool does not turn on the spot there, which would take the
                // corner's rest over no way at all.
                let rho_c: f64 = 0.5;
                let rounded = if rho_c > 0.0 { offset(&offset(&mine, -rho_c, true), rho_c, true) } else { mine.clone() };
                let rounded = if rounded.is_empty() { mine.clone() } else { rounded };
                for ring in &rounded {
                    let touches = samples(ring, st).windows(2).any(|w| pl.g.count(w[0], w[1], r) > 0);
                    if !touches {
                        continue;
                    }
                    let from = cur.unwrap_or(ring[0]);
                    let i0 = (0..ring.len())
                        .min_by(|&a, &b| {
                            let da = (ring[a].0 - from.0).plane_len(ring[a].1 - from.1);
                            let db = (ring[b].0 - from.0).plane_len(ring[b].1 - from.1);
                            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                        })
                        .unwrap_or(0);
                    let mut q: Vec<P> = (0..=ring.len()).map(|t| ring[(i0 + t) % ring.len()]).collect();
                    q.dedup();
                    if q.len() < 2 {
                        continue;
                    }
                    link(&mut pl, region, from, q[0]);
                    let mut log = Vec::new();
                    for w in q.windows(2) {
                        pl.g.stamp(w[0], w[1], r, &mut log);
                    }
                    region.paths.push(path(MT_CUTTING, &q));
                    cur = q.last().copied();
                }
                // The exact edge where the rounded ring left material (narrow
                // tongues of the area the rounding cut off): only those
                // stretches, each from and back to air.
                for ring in &mine {
                    let sm = samples(ring, st);
                    let m = sm.len();
                    if m < 3 {
                        continue;
                    }
                    let hit: Vec<bool> = (0..m).map(|i| pl.g.count(sm[i], sm[(i + 1) % m], r) > 0).collect();
                    let Some(gap0) = hit.iter().position(|h| !h) else { continue };
                    let mut t = 0;
                    while t < m {
                        if !hit[(gap0 + t) % m] {
                            t += 1;
                            continue;
                        }
                        let a0 = t;
                        while t < m && hit[(gap0 + t) % m] {
                            t += 1;
                        }
                        let q: Vec<P> = (a0.saturating_sub(1)..=t.min(m)).map(|u| sm[(gap0 + u) % m]).collect();
                        let from = cur.unwrap_or(q[0]);
                        link(&mut pl, region, from, q[0]);
                        let mut log = Vec::new();
                        for w in q.windows(2) {
                            pl.g.stamp(w[0], w[1], r, &mut log);
                        }
                        region.paths.push(path(MT_CUTTING, &simplify(&q, tol)));
                        cur = q.last().copied();
                    }
                }
            }
        }
        if let Some(done) = rg.take() {
            regions_c.push(done);
        }
        out.extend(regions_c.into_iter().filter(|g| g.paths.iter().any(|p| p.motion == MT_CUTTING)));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Rows without material are passed over: the count stays the one of every
    /// cell in the capsule, at the raster's edges too.
    #[test]
    fn count_is_the_cells_in_the_capsule() {
        let (nx, ny, h) = (150, 90, 0.1);
        // Thin rests: a bar, a dot and a slanting line.
        let mat: Vec<bool> = (0..nx * ny)
            .map(|k| {
                let (i, j) = (k % nx, k / nx);
                (j == 40 && i > 20) || (i == 63 && j == 10) || i == j + 60
            })
            .collect();
        let (bits, w) = Grid::bits_of(&mat, nx, ny);
        let g = Grid {
            x0: 0.0, y0: 0.0, h, nx, ny, mat: bits, w, ok: Vec::new(), comp: Vec::new(), f: 1, nnx: nx, nny: ny,
            nok: Vec::new(), ncomp: Vec::new(), edt: Vec::new(),
        };
        let brute = |a: P, c: P, r: f64| -> usize {
            (0..nx * ny)
                .filter(|&k| {
                    let (x, y) = g.at(k);
                    let (dx, dy) = (c.0 - a.0, c.1 - a.1);
                    let l2 = dx * dx + dy * dy;
                    let t = if l2 > 0.0 { (((x - a.0) * dx + (y - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
                    mat[k] && (a.0 + t * dx - x).plane_len(a.1 + t * dy - y) <= r
                })
                .count()
        };
        let mut hits = 0;
        for i in 0..400 {
            let t = i as f64;
            let a = (7.5 + 9.03 * (t * 0.71).sin(), 4.5 + 6.07 * (t * 1.13).cos());
            let c = (a.0 + 0.513 * (t * 0.37).cos(), a.1 + 0.513 * (t * 0.37).sin());
            for c in [a, c] {
                let n = brute(a, c, 1.507);
                assert_eq!(g.count(a, c, 1.507), n, "{a:?} {c:?}");
                hits += (n > 0) as usize;
            }
        }
        assert!(hits > 100 && hits < 800, "{hits}");
    }

    fn params(d: f64, ae: f64, inside_out: bool) -> AdaptiveParams {
        AdaptiveParams {
            tool_diameter: d,
            helix_ramp_diameter: 0.6 * d,
            step_over_factor: ae / d,
            tolerance: 0.1,
            stock_to_leave: 0.0,
            force_inside_out: inside_out,
            finishing_profile: true,
            keep_tool_down_ratio: 3.0,
            op_type: 0,
            use_entry_hint: false,
            entry_hint_x: 0.0,
            entry_hint_y: 0.0,
        }
    }

    fn circle(cx: f64, cy: f64, r: f64, ccw: bool) -> Vec<P> {
        (0..96)
            .map(|i| {
                let a = TAU * i as f64 / 96.0 * if ccw { 1.0 } else { -1.0 };
                (cx + r * a.cos(), cy + r * a.sin())
            })
            .collect()
    }

    /// Replays the cutting moves on a fine raster (material = stock ∩ the
    /// tool's reach) and returns the largest removed area per distance over
    /// windows of D/6 — the quantity and window of the engagement check.
    fn max_engagement(out: &[AdaptiveRegion], stock: &[Vec<P>], paths: &[Vec<P>], r: f64, aw: f64) -> f64 {
        let reach = offset(&offset(paths, -(r + aw), true), r, true);
        let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        for &(x, y) in reach.iter().flatten() {
            (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
        }
        let h = 0.05;
        let (x0, y0) = (x0 - 1.0, y0 - 1.0);
        let nx = ((x1 + 1.0 - x0) / h).ceil() as usize + 1;
        let ny = ((y1 + 1.0 - y0) / h).ceil() as usize + 1;
        let st = fill(stock, x0, y0, h, nx, ny);
        let re = fill(&reach, x0, y0, h, nx, ny);
        let matb: Vec<bool> = st.iter().zip(&re).map(|(a, b)| *a && *b).collect();
        let (mat, w) = Grid::bits_of(&matb, nx, ny);
        let mut g = Grid { x0, y0, h, nx, ny, mat, w, ok: Vec::new(), comp: Vec::new(), f: 1, nnx: 0, nny: 0, nok: Vec::new(), ncomp: Vec::new(), edt: Vec::new() };
        let window = (2.0 * r / 6.0).max(4.0 * h);
        let mut worst: f64 = 0.0;
        for rg in out {
            // The helix bore is the entry's (judged by the entry guard).
            let hr = 0.5 * 0.6 * 2.0 * r;
            let c = (rg.helix_x, rg.helix_y);
            let mut log = Vec::new();
            g.stamp(c, c, hr + r, &mut log);
            for p in &rg.paths {
                let q: Vec<P> = p.xy.chunks(2).map(|c| (c[0], c[1])).collect();
                if p.motion != MT_CUTTING {
                    continue;
                }
                let mut win: std::collections::VecDeque<(f64, f64)> = std::collections::VecDeque::new();
                for w in q.windows(2) {
                    let l = (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1);
                    let n = (l / (window / 4.0)).ceil().max(1.0) as usize;
                    for k in 0..n {
                        let a = (w[0].0 + (w[1].0 - w[0].0) * k as f64 / n as f64, w[0].1 + (w[1].1 - w[0].1) * k as f64 / n as f64);
                        let b = (w[0].0 + (w[1].0 - w[0].0) * (k + 1) as f64 / n as f64, w[0].1 + (w[1].1 - w[0].1) * (k + 1) as f64 / n as f64);
                        let cells = g.stamp(a, b, r, &mut log);
                        win.push_back((l / n as f64, cells as f64 * h * h));
                        while win.iter().skip(1).map(|e| e.0).sum::<f64>() >= window {
                            win.pop_front();
                        }
                        let wl: f64 = win.iter().map(|e| e.0).sum();
                        if wl >= window - 1e-9 {
                            let v = win.iter().map(|e| e.1).sum::<f64>() / wl;
                            worst = worst.max(v);
                        }
                    }
                }
            }
        }
        worst
    }

    fn check(stock: Vec<Vec<P>>, paths: Vec<Vec<P>>, d: f64, ae: f64, inside_out: bool) -> Vec<AdaptiveRegion> {
        let p = params(d, ae, inside_out);
        let out = run(&p, &stock, &paths).unwrap();
        assert!(!out.is_empty(), "no region");
        let r = 0.5 * d;
        let worst = max_engagement(&out, &stock, &paths, r, 0.0);
        assert!(worst <= 1.25 * ae, "engagement {worst:.2} mm > 1.25 · ae {ae}");
        let target = super::super::adaptive::reachable(&paths, r, 0.0);
        let cov = super::super::adaptive::coverage(&out, &target, &stock, r, 0.3);
        assert!(cov.uncut_area <= 0.5, "uncut {:.2} mm² of {:.1} mm² at {:?}", cov.uncut_area, cov.target_area, cov.uncut_at);
        out
    }

    #[test]
    fn pocket_from_a_helix_holds_the_engagement_and_clears_all() {
        let rect = vec![(0.0, 0.0), (80.0, 0.0), (80.0, 60.0), (0.0, 60.0)];
        check(vec![rect.clone()], vec![rect], 12.0, 1.2, true);
    }

    #[test]
    fn pocket_with_an_island_holds_the_engagement_and_clears_all() {
        let rect = vec![(0.0, 0.0), (90.0, 0.0), (90.0, 60.0), (0.0, 60.0)];
        check(vec![rect.clone()], vec![rect, circle(45.0, 30.0, 12.0, false)], 10.0, 1.5, true);
    }

    #[test]
    fn narrow_passage_between_two_pockets() {
        // Two rooms joined by a 14 mm channel (tool Ø8 passes).
        let shape = vec![
            (0.0, 0.0), (40.0, 0.0), (40.0, 18.0), (60.0, 18.0), (60.0, 0.0), (100.0, 0.0),
            (100.0, 50.0), (60.0, 50.0), (60.0, 32.0), (40.0, 32.0), (40.0, 50.0), (0.0, 50.0),
        ];
        check(vec![shape.clone()], vec![shape], 8.0, 1.0, true);
    }

    #[test]
    fn face_beside_the_stock_enters_from_outside() {
        // Region larger than the stock: the first pass starts in air.
        let region = vec![(-15.0, -15.0), (95.0, -15.0), (95.0, 75.0), (-15.0, 75.0)];
        let stock = vec![(0.0, 0.0), (80.0, 0.0), (80.0, 60.0), (0.0, 60.0)];
        let out = check(vec![stock.clone()], vec![region], 12.0, 2.0, false);
        let (hx, hy) = (out[0].helix_x, out[0].helix_y);
        let inside = hx > 0.0 && hx < 80.0 && hy > 0.0 && hy < 60.0;
        assert!(!inside || hx.min(80.0 - hx).min(hy).min(60.0 - hy) < 6.0, "entry at ({hx:.1}, {hy:.1}) not beside the stock");
    }

    #[test]
    fn same_input_same_paths() {
        let rect = vec![(0.0, 0.0), (60.0, 0.0), (60.0, 40.0), (0.0, 40.0)];
        let p = params(10.0, 1.0, true);
        let flat = |r: &[AdaptiveRegion]| -> Vec<(i32, Vec<f64>)> {
            r.iter().flat_map(|g| g.paths.iter().map(|p| (p.motion, p.xy.clone()))).collect()
        };
        let a = run(&p, &[rect.clone()], &[rect.clone()]).unwrap();
        let b = run(&p, &[rect.clone()], &[rect]).unwrap();
        assert_eq!(flat(&a), flat(&b));
    }
}

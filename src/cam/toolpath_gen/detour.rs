//! The way of the tool centre round the keep-outs (M68): a point inside one is
//! moved out, a feed that crosses one is split around it.
//!
//! An entry in a narrow place asks this for every point of its helix, among
//! nearly 200 keep-outs, many times over. Two short cuts, neither of which
//! changes a path: a keep-out whose box the point or the segment does not
//! reach is not looked at, and where an end of the segment lies in a keep-out
//! itself no split point can be free, so none is tried.

use super::keepout::{KeepOut, inside_keepout, segment_hits_keepout};
use crate::geometry::portable::PlaneLength;
use glam::DVec3;
use std::f64::consts::PI;

/// A feed is split at most this often into halves of halves.
const MAX_DEPTH: u32 = 10;
/// The boxes are larger than the keep-outs by this [mm]: more than any
/// tolerance of their tests.
const BOX_MARGIN: f64 = 1e-3;
/// Moved out of a keep-out by this [mm] beyond its edge.
const OUT: f64 = 0.02;

/// Keep-outs with the box of each.
pub(super) struct Boxed<'a> {
    all: &'a [KeepOut],
    /// Least and greatest corner.
    boxes: Vec<((f64, f64), (f64, f64))>,
}

/// [`Boxed::push_out`] for a single point.
pub(super) fn push_out_of_keepouts(p: (f64, f64), keepouts: &[KeepOut]) -> (f64, f64) {
    Boxed::new(keepouts).push_out(p)
}

impl<'a> Boxed<'a> {
    pub(super) fn new(all: &'a [KeepOut]) -> Self {
        let boxes = all
            .iter()
            .map(|k| {
                let (lo, hi) = match k {
                    KeepOut::Circle { cx, cy, r } => ((cx - r, cy - r), (cx + r, cy + r)),
                    KeepOut::Polygon { pts } => pts.iter().fold(((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY)), |(lo, hi), p| {
                        ((lo.0.min(p.0), lo.1.min(p.1)), (hi.0.max(p.0), hi.1.max(p.1)))
                    }),
                };
                ((lo.0 - BOX_MARGIN, lo.1 - BOX_MARGIN), (hi.0 + BOX_MARGIN, hi.1 + BOX_MARGIN))
            })
            .collect();
        Self { all, boxes }
    }

    /// The keep-outs whose box the box of `a`–`c` reaches, with their index.
    fn near(&self, a: (f64, f64), c: (f64, f64)) -> impl Iterator<Item = (usize, &'a KeepOut)> + '_ {
        let (lo, hi) = ((a.0.min(c.0), a.1.min(c.1)), (a.0.max(c.0), a.1.max(c.1)));
        self.boxes
            .iter()
            .enumerate()
            .filter(move |(_, (l, h))| l.0 <= hi.0 && lo.0 <= h.0 && l.1 <= hi.1 && lo.1 <= h.1)
            .map(|(i, _)| (i, &self.all[i]))
    }

    /// As [`inside_keepout`].
    fn inside(&self, p: (f64, f64)) -> bool {
        self.near(p, p).any(|(_, k)| looked_at(k, |k| inside_keepout(p.0, p.1, k)))
    }

    /// As [`segment_hits_keepout`].
    fn hit(&self, a: (f64, f64), c: (f64, f64)) -> Option<usize> {
        self.near(a, c).find(|(_, k)| looked_at(k, |k| segment_hits_keepout(a, c, k).is_some())).map(|(i, _)| i)
    }

    /// Move a tool-centre point that lies inside a keep-out onto its boundary
    /// (+0.02 mm outwards). Only ever increases the distance to the part.
    pub(super) fn push_out(&self, mut p: (f64, f64)) -> (f64, f64) {
        for _ in 0..4 {
            let mut moved = false;
            for (k, (lo, hi)) in self.all.iter().zip(&self.boxes) {
                if p.0 < lo.0 || p.0 > hi.0 || p.1 < lo.1 || p.1 > hi.1 {
                    continue;
                }
                match k {
                    KeepOut::Circle { cx, cy, r } => {
                        let (dx, dy) = (p.0 - cx, p.1 - cy);
                        let d = dx.plane_len(dy);
                        if d <= *r + 1e-9 {
                            let (ux, uy) = if d > 1e-9 { (dx / d, dy / d) } else { (1.0, 0.0) };
                            p = (cx + ux * (r + OUT), cy + uy * (r + OUT));
                            moved = true;
                        }
                    }
                    KeepOut::Polygon { pts } => {
                        if !looked_at(k, |k| inside_keepout(p.0, p.1, k)) {
                            continue;
                        }
                        // Nearest boundary point; leave along the direction to it.
                        let n = pts.len();
                        let mut best = (f64::INFINITY, p);
                        for i in 0..n {
                            let (a, c) = (pts[i], pts[(i + 1) % n]);
                            let (ex, ey) = (c.0 - a.0, c.1 - a.1);
                            let l2 = ex * ex + ey * ey;
                            let t = if l2 > 1e-12 {
                                (((p.0 - a.0) * ex + (p.1 - a.1) * ey) / l2).clamp(0.0, 1.0)
                            } else {
                                0.0
                            };
                            let q = (a.0 + ex * t, a.1 + ey * t);
                            let d = (q.0 - p.0).plane_len(q.1 - p.1);
                            if d < best.0 {
                                best = (d, q);
                            }
                        }
                        let (d, q) = best;
                        let (ux, uy) = if d > 1e-6 {
                            ((q.0 - p.0) / d, (q.1 - p.1) / d)
                        } else {
                            // On the rim: leave away from the keep-out centre.
                            let m = pts.len() as f64;
                            let c = pts.iter().fold((0.0, 0.0), |s, v| (s.0 + v.0 / m, s.1 + v.1 / m));
                            let (vx, vy) = (q.0 - c.0, q.1 - c.1);
                            let l = vx.plane_len(vy).max(1e-9);
                            (vx / l, vy / l)
                        };
                        p = (q.0 + ux * OUT, q.1 + uy * OUT);
                        moved = true;
                    }
                }
            }
            if !moved {
                break;
            }
        }
        p
    }

    /// Split point for a segment that crosses keep-out `k`: just outside the
    /// keep-out vertex nearest to the segment (around a mitred corner), else
    /// the pushed-out midpoint.
    fn split_point(&self, a: (f64, f64), c: (f64, f64), k: &KeepOut) -> (f64, f64) {
        let mid = ((a.0 + c.0) * 0.5, (a.1 + c.1) * 0.5);
        match k {
            KeepOut::Polygon { pts } if pts.len() >= 3 => {
                let n = pts.len() as f64;
                let cen = pts.iter().fold((0.0, 0.0), |s, p| (s.0 + p.0 / n, s.1 + p.1 / n));
                let v = pts
                    .iter()
                    .copied()
                    .min_by(|p, q| {
                        let dp = (p.0 - mid.0).plane_len(p.1 - mid.1);
                        let dq = (q.0 - mid.0).plane_len(q.1 - mid.1);
                        dp.partial_cmp(&dq).unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .unwrap();
                let (dx, dy) = (v.0 - cen.0, v.1 - cen.1);
                let l = dx.plane_len(dy).max(1e-9);
                let cand = (v.0 + dx / l * 0.05, v.1 + dy / l * 0.05);
                // Every way from or to a point in a keep-out crosses it.
                let shut_in = self.hit(a, a).is_some() || self.hit(c, c).is_some();
                let free = |p: (f64, f64)| !shut_in && !self.inside(p) && self.hit(a, p).is_none() && self.hit(p, c).is_none();
                if free(cand) {
                    return cand;
                }
                // Concave keep-outs (the centroid direction points wrong): the
                // first point around the vertex from which both parts are free.
                for dist in [0.05, 0.1, 0.2].into_iter().filter(|_| !shut_in) {
                    for i in 0..16 {
                        let ang = i as f64 * PI / 8.0;
                        let q = (v.0 + dist * ang.cos(), v.1 + dist * ang.sin());
                        if free(q) {
                            return q;
                        }
                    }
                }
                if !self.inside(cand) {
                    return cand;
                }
                self.push_out(mid)
            }
            _ => self.push_out(mid),
        }
    }

    /// The points of the feed from `a` to `c` (without `a`), split around the
    /// keep-outs it crosses, the height halved with it.
    pub(super) fn way_around(&self, a: DVec3, c: DVec3, feed: &mut impl FnMut(DVec3)) {
        self.split(a, c, 0, feed);
    }

    fn split(&self, a: DVec3, c: DVec3, depth: u32, feed: &mut impl FnMut(DVec3)) {
        let (a2, c2) = ((a.x, a.y), (c.x, c.y));
        if let Some(i) = (depth < MAX_DEPTH).then(|| self.hit(a2, c2)).flatten() {
            let m = self.split_point(a2, c2, &self.all[i]);
            let m = DVec3::new(m.0, m.1, 0.5 * (a.z + c.z));
            self.split(a, m, depth + 1, feed);
            self.split(m, c, depth + 1, feed);
            return;
        }
        feed(c);
    }
}

/// One keep-out tested; the tests of this module count them.
fn looked_at(k: &KeepOut, test: impl FnOnce(&[KeepOut]) -> bool) -> bool {
    #[cfg(test)]
    tests::LOOKED_AT.set(tests::LOOKED_AT.get() + 1);
    test(std::slice::from_ref(k))
}

#[cfg(test)]
mod tests {
    use super::*;

    thread_local! {
        pub(super) static LOOKED_AT: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    }

    /// Plain form: move a tool-centre point that lies inside a keep-out onto its
    /// boundary (+0.02 mm outwards). Only ever increases the distance to the part.
    fn plain_push_out(mut p: (f64, f64), keepouts: &[KeepOut]) -> (f64, f64) {
        for _ in 0..4 {
            let mut moved = false;
            for k in keepouts {
                match k {
                    KeepOut::Circle { cx, cy, r } => {
                        let (dx, dy) = (p.0 - cx, p.1 - cy);
                        let d = dx.plane_len(dy);
                        if d <= *r + 1e-9 {
                            let (ux, uy) = if d > 1e-9 { (dx / d, dy / d) } else { (1.0, 0.0) };
                            p = (cx + ux * (r + OUT), cy + uy * (r + OUT));
                            moved = true;
                        }
                    }
                    KeepOut::Polygon { pts } => {
                        if !inside_keepout(p.0, p.1, std::slice::from_ref(k)) {
                            continue;
                        }
                        // Nearest boundary point; leave along the direction to it.
                        let n = pts.len();
                        let mut best = (f64::INFINITY, p);
                        for i in 0..n {
                            let (a, c) = (pts[i], pts[(i + 1) % n]);
                            let (ex, ey) = (c.0 - a.0, c.1 - a.1);
                            let l2 = ex * ex + ey * ey;
                            let t = if l2 > 1e-12 {
                                (((p.0 - a.0) * ex + (p.1 - a.1) * ey) / l2).clamp(0.0, 1.0)
                            } else {
                                0.0
                            };
                            let q = (a.0 + ex * t, a.1 + ey * t);
                            let d = (q.0 - p.0).plane_len(q.1 - p.1);
                            if d < best.0 {
                                best = (d, q);
                            }
                        }
                        let (d, q) = best;
                        let (ux, uy) = if d > 1e-6 {
                            ((q.0 - p.0) / d, (q.1 - p.1) / d)
                        } else {
                            // On the rim: leave away from the keep-out centre.
                            let m = pts.len() as f64;
                            let c = pts.iter().fold((0.0, 0.0), |s, v| (s.0 + v.0 / m, s.1 + v.1 / m));
                            let (vx, vy) = (q.0 - c.0, q.1 - c.1);
                            let l = vx.plane_len(vy).max(1e-9);
                            (vx / l, vy / l)
                        };
                        p = (q.0 + ux * OUT, q.1 + uy * OUT);
                        moved = true;
                    }
                }
            }
            if !moved {
                break;
            }
        }
        p
    }

    /// Plain form: split point for a segment that crosses keep-out `k`: just outside
    /// the keep-out vertex nearest to the segment (around a mitred corner), else
    /// the pushed-out midpoint.
    fn detour_point(a: (f64, f64), c: (f64, f64), k: &KeepOut, all: &[KeepOut]) -> (f64, f64) {
        let mid = ((a.0 + c.0) * 0.5, (a.1 + c.1) * 0.5);
        match k {
            KeepOut::Polygon { pts } if pts.len() >= 3 => {
                let n = pts.len() as f64;
                let cen = pts.iter().fold((0.0, 0.0), |s, p| (s.0 + p.0 / n, s.1 + p.1 / n));
                let v = pts
                    .iter()
                    .copied()
                    .min_by(|p, q| {
                        let dp = (p.0 - mid.0).plane_len(p.1 - mid.1);
                        let dq = (q.0 - mid.0).plane_len(q.1 - mid.1);
                        dp.partial_cmp(&dq).unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .unwrap();
                let (dx, dy) = (v.0 - cen.0, v.1 - cen.1);
                let l = dx.plane_len(dy).max(1e-9);
                let cand = (v.0 + dx / l * 0.05, v.1 + dy / l * 0.05);
                let free = |p: (f64, f64)| {
                    !inside_keepout(p.0, p.1, all)
                        && segment_hits_keepout(a, p, all).is_none()
                        && segment_hits_keepout(p, c, all).is_none()
                };
                if free(cand) {
                    return cand;
                }
                // Concave keep-outs (the centroid direction points wrong): the
                // first point around the vertex from which both parts are free.
                for dist in [0.05, 0.1, 0.2] {
                    for i in 0..16 {
                        let ang = i as f64 * PI / 8.0;
                        let q = (v.0 + dist * ang.cos(), v.1 + dist * ang.sin());
                        if free(q) {
                            return q;
                        }
                    }
                }
                if !inside_keepout(cand.0, cand.1, all) {
                    return cand;
                }
                plain_push_out(mid, all)
            }
            _ => plain_push_out(mid, all),
        }
    }

    /// Plain form of [`Boxed::way_around`].
    fn plain_way(a: DVec3, c: DVec3, k: &[KeepOut], depth: u32, out: &mut Vec<DVec3>) {
        if depth < 10 {
            if let Some(i) = segment_hits_keepout((a.x, a.y), (c.x, c.y), k) {
                let m = detour_point((a.x, a.y), (c.x, c.y), &k[i], k);
                let m = DVec3::new(m.0, m.1, 0.5 * (a.z + c.z));
                plain_way(a, m, k, depth + 1, out);
                plain_way(m, c, k, depth + 1, out);
                return;
            }
        }
        out.push(c);
    }

    fn ring(cx: f64, cy: f64, r: f64, n: usize, star: f64) -> KeepOut {
        let pts = (0..n)
            .map(|i| {
                let (s, c) = (i as f64 * 2.0 * PI / n as f64).sin_cos();
                let r = if i % 2 == 0 { r } else { r * star };
                (cx + r * c, cy + r * s)
            })
            .collect();
        KeepOut::Polygon { pts }
    }

    /// A bore with a slanted wall, in slices as the step milling of the slant
    /// has them: the wall round the entry in `n` overlapping pieces, the
    /// middle free or shut, and the rest of the part far away.
    fn narrow(n: usize, wall: f64, shut: bool) -> Vec<KeepOut> {
        let mut k: Vec<_> = (0..n)
            .map(|i| {
                let (s, c) = (i as f64 * 2.0 * PI / n as f64).sin_cos();
                ring(9.0 * c, 9.0 * s, wall, 40, 0.8)
            })
            .collect();
        if shut {
            k.push(ring(1.0, 0.5, 6.0, 60, 0.9));
            k.push(KeepOut::Circle { cx: -2.0, cy: 0.0, r: 5.0 });
        }
        k.extend((0..120).map(|i| ring(60.0 + 3.0 * (i % 12) as f64, 3.0 * (i / 12) as f64, 2.0, 40, 1.0)));
        k
    }

    /// The feeds of a helix of radius `hr` about the origin.
    fn helix(hr: f64, turns: usize) -> Vec<DVec3> {
        (0..=24 * turns).map(|i| { let a = i as f64 * PI / 12.0; DVec3::new(hr * a.cos(), hr * a.sin(), -0.01 * i as f64) }).collect()
    }

    fn ways(k: &[KeepOut], pts: &[DVec3]) -> Vec<DVec3> {
        let b = Boxed::new(k);
        let mut out = Vec::new();
        let mut from = pts[0];
        for p in &pts[1..] {
            let to = b.push_out((p.x, p.y));
            b.way_around(from, DVec3::new(to.0, to.1, p.z), &mut |q| out.push(q));
            from = *out.last().unwrap();
        }
        out
    }

    fn plain_ways(k: &[KeepOut], pts: &[DVec3]) -> Vec<DVec3> {
        let mut out = Vec::new();
        let mut from = pts[0];
        for p in &pts[1..] {
            let to = plain_push_out((p.x, p.y), k);
            plain_way(from, DVec3::new(to.0, to.1, p.z), k, 0, &mut out);
            from = *out.last().unwrap();
        }
        out
    }

    /// The short cuts change nothing: bit for bit the points of the plain
    /// form, in free, narrow and shut places and right across the part.
    #[test]
    fn the_way_is_that_of_the_plain_form() {
        for (n, wall, shut) in [(8, 3.0, false), (12, 5.0, false), (12, 6.5, false), (12, 4.0, true), (0, 1.0, true)] {
            let k = narrow(n, wall, shut);
            for hr in [1.0, 3.5, 6.0, 14.0] {
                let pts = helix(hr, 1);
                assert_eq!(ways(&k, &pts), plain_ways(&k, &pts), "{n} {wall} {shut} {hr}");
            }
            let across = [DVec3::new(-20.0, 0.3, 0.0), DVec3::new(20.0, 1.0, 0.0), DVec3::new(100.0, 14.0, -1.0), DVec3::new(-20.0, -12.0, -2.0)];
            assert_eq!(ways(&k, &across), plain_ways(&k, &across), "{n} {wall} {shut}");
        }
    }

    /// An entry in a place that is shut asks for no more than a few tests per
    /// point it returns (a slanted face of a real part ran for minutes, 49
    /// split points against every keep-out each time).
    #[test]
    fn a_shut_place_is_given_up_quickly() {
        let k = narrow(12, 4.0, true);
        LOOKED_AT.set(0);
        let out = ways(&k, &helix(3.5, 4));
        let per_point = LOOKED_AT.get() as f64 / out.len() as f64;
        println!("{} points, {per_point:.1} tests per point", out.len());
        assert!(per_point < 60.0, "{per_point}");
    }
}

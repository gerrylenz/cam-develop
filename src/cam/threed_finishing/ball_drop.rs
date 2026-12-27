//! A ball mill dropped onto triangles exactly (axis along +Z). The height map
//! ([`super::top_map::TopMap`]) holds the highest point per cell and counts it
//! at the cell's rim nearest the axis: quick and never too low, but 0.03 mm
//! above level ground and 0.1 mm above a slope of 45° (2026-12-27).

use crate::cam::threed_finishing::top_map::profile_height;
use glam::{DVec2, DVec3};

/// Bins across the triangles hold about this many edge lengths.
const EDGES_PER_BIN: f64 = 4.0;
/// Most bins.
const MAX_BINS: f64 = 4.0e6;

pub struct BallDrop<'a> {
    tris: &'a [[DVec3; 3]],
    lo: DVec2,
    bin: f64,
    nx: usize,
    ny: usize,
    /// Triangles of bin `k`: `items[start[k]..start[k + 1]]`.
    start: Vec<u32>,
    items: Vec<u32>,
    /// Highest point of the triangles in each bin.
    top: Vec<f64>,
}

impl<'a> BallDrop<'a> {
    /// `None` without an extent, or with a coordinate that is no number.
    pub fn new(tris: &'a [[DVec3; 3]]) -> Option<Self> {
        if tris.is_empty() || tris.len() > u32::MAX as usize || tris.iter().flatten().any(|p| !p.is_finite()) {
            return None;
        }
        let (lo, hi) = tris.iter().flatten().fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(l, h), p| (l.min(p.truncate()), h.max(p.truncate())));
        let size = hi - lo;
        if !(size.x > 0.0 && size.y > 0.0) {
            return None;
        }
        let area = size.x * size.y;
        let bin = (EDGES_PER_BIN * (area / tris.len() as f64).sqrt()).clamp(0.3, 3.0).max((area / MAX_BINS).sqrt());
        let (nx, ny) = ((size.x / bin) as usize + 1, (size.y / bin) as usize + 1);
        let mut d = Self { tris, lo, bin, nx, ny, start: vec![0; nx * ny + 1], items: Vec::new(), top: vec![f64::NEG_INFINITY; nx * ny] };
        for t in tris {
            let z = t[0].z.max(t[1].z).max(t[2].z);
            let (a, b) = d.span(t);
            for j in a.1..=b.1 {
                for i in a.0..=b.0 {
                    let k = j * nx + i;
                    d.start[k + 1] += 1;
                    d.top[k] = d.top[k].max(z);
                }
            }
        }
        for k in 0..nx * ny {
            d.start[k + 1] = d.start[k + 1].checked_add(d.start[k])?;
        }
        let mut at = d.start.clone();
        d.items = vec![0; d.start[nx * ny] as usize];
        for (n, t) in tris.iter().enumerate() {
            let (a, b) = d.span(t);
            for j in a.1..=b.1 {
                for i in a.0..=b.0 {
                    let k = &mut at[j * nx + i];
                    d.items[*k as usize] = n as u32;
                    *k += 1;
                }
            }
        }
        Some(d)
    }

    fn cell(&self, p: DVec2) -> (usize, usize) {
        let q = ((p - self.lo) / self.bin).max(DVec2::ZERO);
        ((q.x as usize).min(self.nx - 1), (q.y as usize).min(self.ny - 1))
    }

    fn span(&self, t: &[DVec3; 3]) -> ((usize, usize), (usize, usize)) {
        let p = t.map(|p| p.truncate());
        (self.cell(p[0].min(p[1]).min(p[2])), self.cell(p[0].max(p[1]).max(p[2])))
    }

    /// Height of the tip of a ball (radius `r`) dropped at `p`; `None` where
    /// nothing is under it. `near`: about where it will touch (looked at
    /// first, which leaves little of the rest to look at).
    pub fn tip(&self, p: DVec2, r: f64, near: DVec2) -> Option<f64> {
        let mut best = f64::NEG_INFINITY;
        let first = self.cell(near);
        self.look(first, p, r, &mut best);
        let (a, b) = (self.cell(p - DVec2::splat(r)), self.cell(p + DVec2::splat(r)));
        for j in a.1..=b.1 {
            for i in a.0..=b.0 {
                if (i, j) != first {
                    self.look((i, j), p, r, &mut best);
                }
            }
        }
        best.is_finite().then_some(best)
    }

    fn look(&self, (i, j): (usize, usize), p: DVec2, r: f64, best: &mut f64) {
        let k = j * self.nx + i;
        let from = self.lo + DVec2::new(i as f64, j as f64) * self.bin;
        // (A little wider: a triangle at the bin's rim is not lost to
        // rounding.)
        let d = p.distance(p.clamp(from, from + DVec2::splat(self.bin))) - 1e-9;
        if d > r || self.top[k] - profile_height(d.max(0.0), r, r) <= *best {
            return;
        }
        for n in &self.items[self.start[k] as usize..self.start[k + 1] as usize] {
            let t = &self.tris[*n as usize];
            // The highest it can hold the tip: its top at its nearest place.
            let q = t.map(|v| v.truncate());
            let d = p.distance(p.clamp(q[0].min(q[1]).min(q[2]), q[0].max(q[1]).max(q[2])));
            if d <= r && t[0].z.max(t[1].z).max(t[2].z) - profile_height(d, r, r) > *best {
                *best = best.max(on_triangle(t, p, r));
            }
        }
    }
}

/// The tip on one triangle: its face, its edges, its corners. −∞: beside it.
fn on_triangle(t: &[DVec3; 3], p: DVec2, r: f64) -> f64 {
    let mut best = f64::NEG_INFINITY;
    let n = (t[1] - t[0]).cross(t[2] - t[0]).normalize_or_zero();
    let n = if n.z < 0.0 { -n } else { n };
    if n.z > 1e-9 {
        // Centre height at which the ball touches the plane, and where.
        let zc = t[0].z - (p - t[0].truncate()).dot(n.truncate()) / n.z + r / n.z;
        let q = p.extend(zc) - n * r;
        let s = [0, 1, 2].map(|k| (t[(k + 1) % 3] - t[k]).cross(q - t[k]).dot(n));
        if s.iter().all(|v| *v >= 0.0) || s.iter().all(|v| *v <= 0.0) {
            // Nothing of the triangle holds the ball higher than its plane.
            return zc - r;
        }
    }
    for k in 0..3 {
        let (a, b) = (t[k], t[(k + 1) % 3]);
        let w = p - a.truncate();
        let h = r * r - w.length_squared();
        if h >= 0.0 {
            best = best.max(a.z + h.sqrt() - r);
        }
        let l = a.distance(b);
        if l < 1e-12 {
            continue;
        }
        // The centre above `p` at the distance `r` from the edge's line.
        let e = (b - a) / l;
        let (along, level) = (w.dot(e.truncate()), 1.0 - e.z * e.z);
        if level < 1e-12 {
            continue;
        }
        let disc = (e.z * along).powi(2) - level * (w.length_squared() - along * along - r * r);
        if disc < 0.0 {
            continue;
        }
        let s = (e.z * along + disc.sqrt()) / level;
        if (0.0..=l).contains(&(along + s * e.z)) {
            best = best.max(a.z + s - r);
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::threed_finishing::top_map::TopMap;

    /// Uneven ground: hills, a wall and a sharp ridge, 24 × 24.
    fn ground() -> Vec<[DVec3; 3]> {
        let h = |x: f64, y: f64| (0.9 * x).sin() * (0.6 * y).cos() + if x > 15.0 { 3.0 } else { 0.0 } + (1.5 - (y - 12.0).abs()).max(0.0);
        let p = |i: i32, j: i32| DVec3::new(0.3 * i as f64, 0.3 * j as f64, h(0.3 * i as f64, 0.3 * j as f64));
        (0..80).flat_map(|i| (0..80).flat_map(move |j| [[p(i, j), p(i + 1, j), p(i + 1, j + 1)], [p(i, j), p(i + 1, j + 1), p(i, j + 1)]])).collect()
    }

    #[test]
    fn on_a_slope_an_edge_and_a_corner() {
        let v = DVec3::new;
        let big = [[v(-50.0, -50.0, -50.0), v(50.0, -50.0, 50.0), v(0.0, 80.0, 0.0)]];
        let d = BallDrop::new(&big).unwrap();
        let want = 2.0 / 45f64.to_radians().cos() - 2.0;
        assert!((d.tip(DVec2::ZERO, 2.0, DVec2::ZERO).unwrap() - want).abs() < 1e-9);
        // Beside a level plate's edge and its corner.
        let plate = [[v(0.0, 0.0, 1.0), v(10.0, 0.0, 1.0), v(10.0, 10.0, 1.0)], [v(0.0, 0.0, 1.0), v(10.0, 10.0, 1.0), v(0.0, 10.0, 1.0)]];
        let d = BallDrop::new(&plate).unwrap();
        for (p, off) in [(DVec2::new(5.0, 5.0), 0.0), (DVec2::new(5.0, -1.0), 1.0), (DVec2::new(-0.6, -0.8), 1.0)] {
            let want = 1.0 + (4.0f64 - off * off).sqrt() - 2.0;
            assert!((d.tip(p, 2.0, p).unwrap() - want).abs() < 1e-9, "{p}");
        }
        assert!(d.tip(DVec2::new(5.0, -2.1), 2.0, DVec2::ZERO).is_none());
        assert!(BallDrop::new(&[]).is_none() && BallDrop::new(&[[v(f64::NAN, 0.0, 0.0), v(1.0, 0.0, 0.0), v(0.0, 1.0, 0.0)]]).is_none());
    }

    /// Against every triangle one by one and against points laid densely over
    /// them: nothing reaches into the ball, and it does touch. The map is
    /// never below it.
    #[test]
    fn it_rests_on_the_highest_place_and_reaches_into_none() {
        let tris = ground();
        let d = BallDrop::new(&tris).unwrap();
        let map = TopMap::from_triangles(&tris).unwrap();
        for r in [0.5, 1.5, 4.0] {
            for k in 0..60 {
                let p = DVec2::new(-1.0 + (k as f64 * 7.37) % 26.0, -1.0 + (k as f64 * 3.91) % 26.0);
                let Some(tip) = d.tip(p, r, DVec2::new(20.0, 3.0)) else { continue };
                let all = tris.iter().map(|t| on_triangle(t, p, r)).fold(f64::NEG_INFINITY, f64::max);
                assert_eq!(tip, all, "{p} r {r}");
                let c = p.extend(tip + r);
                let mut gap = f64::INFINITY;
                for t in tris.iter().filter(|t| t.iter().any(|v| v.truncate().distance(p) < r + 0.5)) {
                    for i in 0..=12 {
                        for j in 0..=12 - i {
                            let q = t[0] + (t[1] - t[0]) * (i as f64 / 12.0) + (t[2] - t[0]) * (j as f64 / 12.0);
                            if q.z <= c.z {
                                gap = gap.min(q.distance(c) - r);
                            }
                        }
                    }
                }
                assert!((-1e-9..0.01).contains(&gap), "{p} r {r}: {gap}");
                let m = map.drop_cutter(p.x, p.y, r, r).unwrap();
                assert!(m >= tip - 1e-6, "{p} r {r}: map {m} below {tip}");
            }
        }
    }
}

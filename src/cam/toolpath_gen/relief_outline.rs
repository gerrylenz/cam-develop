//! Outline of a relief (accepted 2026-12-16): closed loops round the mesh as
//! seen from above — outside and in its openings — at a given distance. The
//! finishing's rows end in steps on walls that run along them; a ball led
//! round the outline takes those off.

use crate::cam::threed_finishing::top_map::TopMap;
use glam::DVec2;
use std::collections::HashMap;

/// A mesh over more than this share of its box fills it: no ground beside
/// it, no outline to go round.
const FULL_SHARE: f64 = 0.97;
/// The loops are evened out over this length to either side [mm] (the map
/// shows the outline in cells).
const EVEN_MM: f64 = 0.4;

/// Distance [mm] of every cell of a grid round the mesh from its nearest cell.
pub(super) struct OutlineField {
    x0: f64,
    y0: f64,
    cell: f64,
    nx: usize,
    ny: usize,
    d: Vec<f64>,
}

impl OutlineField {
    /// Field of `map`, `margin` wider on each side. `None`: the mesh fills
    /// its box.
    pub(super) fn new(map: &TopMap, margin: f64) -> Option<Self> {
        let (mx0, my0, mx1, my1, cell) = map.extent();
        let pad = (margin / cell).ceil() as usize + 2;
        let (mx, my) = (((mx1 - mx0) / cell).round() as usize, ((my1 - my0) / cell).round() as usize);
        let (nx, ny) = (mx + 2 * pad, my + 2 * pad);
        let (x0, y0) = (mx0 - pad as f64 * cell, my0 - pad as f64 * cell);
        let far = ((nx + ny) as f64).powi(2);
        let mut d = vec![far; nx * ny];
        let mut part = 0usize;
        for j in pad..pad + my {
            for i in pad..pad + mx {
                if map.height(x0 + (i as f64 + 0.5) * cell, y0 + (j as f64 + 0.5) * cell).is_some() {
                    d[j * nx + i] = 0.0;
                    part += 1;
                }
            }
        }
        if part == 0 || part as f64 > FULL_SHARE * (mx * my) as f64 {
            return None;
        }
        // Exact squared distances, along the rows and then the columns.
        for row in d.chunks_mut(nx) {
            squared_distances(row);
        }
        let mut col = vec![0.0; ny];
        for i in 0..nx {
            for j in 0..ny {
                col[j] = d[j * nx + i];
            }
            squared_distances(&mut col);
            for j in 0..ny {
                d[j * nx + i] = col[j];
            }
        }
        d.iter_mut().for_each(|v| *v = v.sqrt() * cell);
        Some(Self { x0, y0, cell, nx, ny, d })
    }

    /// Closed loops (first point not repeated) `dist` beside the mesh, points
    /// about `step` apart.
    pub(super) fn loops(&self, dist: f64, step: f64) -> Vec<Vec<DVec2>> {
        // From the centre of the outermost cell to the outline: half a cell.
        let iso = dist + 0.5 * self.cell;
        let at = |i: usize, j: usize| self.d[j * self.nx + i] - iso;
        let point = |i: usize, j: usize, up: bool| {
            let (a, b) = (at(i, j), if up { at(i, j + 1) } else { at(i + 1, j) });
            let t = (a / (a - b)).clamp(0.0, 1.0);
            let (dx, dy) = if up { (0.0, t) } else { (t, 0.0) };
            DVec2::new(self.x0 + (i as f64 + 0.5 + dx) * self.cell, self.y0 + (j as f64 + 0.5 + dy) * self.cell)
        };
        // Marching squares: each crossed grid edge leads to the next one, the
        // near side on the left.
        type Edge = (usize, usize, bool);
        let mut next: HashMap<Edge, Edge> = HashMap::new();
        for j in 0..self.ny - 1 {
            for i in 0..self.nx - 1 {
                let near = [at(i, j) < 0.0, at(i + 1, j) < 0.0, at(i + 1, j + 1) < 0.0, at(i, j + 1) < 0.0];
                if near == [near[0]; 4] {
                    continue;
                }
                // Edges counter-clockwise: bottom, right, top, left.
                let edges: [Edge; 4] = [(i, j, false), (i + 1, j, true), (i, j + 1, false), (i, j, true)];
                for k in 0..4 {
                    // Out of the near side at edge k: in at the next edge back
                    // into it.
                    if near[k] && !near[(k + 1) % 4] {
                        let m = (1..4).map(|n| (k + n) % 4).find(|&m| !near[m] && near[(m + 1) % 4]);
                        if let Some(m) = m {
                            next.insert(edges[k], edges[m]);
                        }
                    }
                }
            }
        }
        let mut starts: Vec<Edge> = next.keys().copied().collect();
        starts.sort_unstable_by_key(|e| (e.1, e.0, e.2));
        let mut out = Vec::new();
        for s in starts {
            let mut pts = Vec::new();
            let mut e = s;
            while let Some(n) = next.remove(&e) {
                pts.push(point(e.0, e.1, e.2));
                e = n;
            }
            if e == s && pts.len() > 8 {
                let l = even(&pts, step);
                if l.len() >= 8 {
                    out.push(l);
                }
            }
        }
        out
    }
}

/// Squared distance to the nearest zero, in place (lower envelope of
/// parabolas, Felzenszwalb / Huttenlocher).
fn squared_distances(f: &mut [f64]) {
    let n = f.len();
    let mut v = vec![0usize; n];
    let mut z = vec![0.0; n + 1];
    let mut k = 0;
    (z[0], z[1]) = (f64::NEG_INFINITY, f64::INFINITY);
    let sq = |x: usize| (x * x) as f64;
    for q in 1..n {
        loop {
            let p = v[k];
            let s = ((f[q] + sq(q)) - (f[p] + sq(p))) / (2.0 * (q - p) as f64);
            if s <= z[k] && k > 0 {
                k -= 1;
                continue;
            }
            k += 1;
            (v[k], z[k], z[k + 1]) = (q, s, f64::INFINITY);
            break;
        }
    }
    let src = f.to_vec();
    k = 0;
    for (q, out) in f.iter_mut().enumerate() {
        while z[k + 1] < q as f64 {
            k += 1;
        }
        *out = (q as f64 - v[k] as f64).powi(2) + src[v[k]];
    }
}

/// The closed polyline with points `step` apart, each the mean of the line
/// over [`EVEN_MM`] to either side.
fn even(p: &[DVec2], step: f64) -> Vec<DVec2> {
    const FINE_MM: f64 = 0.1;
    let resample = |p: &[DVec2], d: f64| -> Vec<DVec2> {
        let len: f64 = (0..p.len()).map(|i| p[i].distance(p[(i + 1) % p.len()])).sum();
        let n = (len / d).round().max(1.0) as usize;
        let d = len / n as f64;
        let (mut out, mut walked) = (Vec::with_capacity(n), 0.0);
        for i in 0..p.len() {
            let (a, b) = (p[i], p[(i + 1) % p.len()]);
            let l = a.distance(b);
            while out.len() < n && out.len() as f64 * d < walked + l {
                out.push(a.lerp(b, (out.len() as f64 * d - walked) / l));
            }
            walked += l;
        }
        out
    };
    let fine = resample(p, FINE_MM);
    let (n, w) = (fine.len() as isize, (EVEN_MM / FINE_MM).round() as isize);
    if n <= 4 * w {
        return Vec::new();
    }
    let smooth: Vec<DVec2> =
        (0..n).map(|i| (-w..=w).map(|k| fine[(i + k).rem_euclid(n) as usize]).sum::<DVec2>() / (2 * w + 1) as f64).collect();
    resample(&smooth, step)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DVec3;

    /// A ring (radii 5 and 15): one loop outside, one in its opening, both at
    /// the distance; a full rectangle has none.
    #[test]
    fn a_ring_has_two_loops() {
        let p = |r: f64, k: usize| {
            let a = k as f64 * std::f64::consts::TAU / 180.0;
            DVec3::new(r * a.cos(), r * a.sin(), 3.0)
        };
        let tris: Vec<[DVec3; 3]> =
            (0..180).flat_map(|k| [[p(5.0, k), p(15.0, k), p(15.0, k + 1)], [p(5.0, k), p(15.0, k + 1), p(5.0, k + 1)]]).collect();
        let f = OutlineField::new(&TopMap::from_triangles(&tris).unwrap(), 4.0).unwrap();
        let mut radii: Vec<(f64, f64)> = f
            .loops(2.0, 0.4)
            .iter()
            .map(|l| l.iter().map(|q| q.length()).fold((f64::MAX, 0.0), |(a, b), r| (r.min(a), r.max(b))))
            .collect();
        radii.sort_by(|a, b| a.0.total_cmp(&b.0));
        assert_eq!(radii.len(), 2, "{radii:?}");
        for ((lo, hi), want) in radii.iter().zip([3.0, 17.0]) {
            // Off by the map's cells (0.1 mm), never nearer to the part.
            let off = |r: f64| if want < 10.0 { want - r } else { r - want };
            assert!((-0.02..0.15).contains(&off(*lo)) && (-0.02..0.15).contains(&off(*hi)), "{radii:?}");
        }
        let (a, b, c, d) = (DVec3::ZERO, DVec3::new(20.0, 0.0, 1.0), DVec3::new(20.0, 10.0, 1.0), DVec3::new(0.0, 10.0, 1.0));
        assert!(OutlineField::new(&TopMap::from_triangles(&[[a, b, c], [a, c, d]]).unwrap(), 4.0).is_none());
    }
}

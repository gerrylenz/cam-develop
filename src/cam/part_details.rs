//! Material of the finished part that the ray grid of the part check
//! ([`crate::cam::part_gouge`]) passes by: a rib, a pin or a tip that stands
//! between its rays.
//!
//! Every grid cell (the square between four neighbouring rays) that a steep
//! face runs through is cast again finely; an upward face too narrow for the
//! fine rays gets a ray of its own in every cell it crosses. Of these columns
//! only what the four rays do not know is kept: material that reaches two of
//! them, or a near one, without a gap is the wall or the floor the grid sees
//! already.
//!
//! A wall is where the part ends, and the next ray of the grid may stand half a
//! millimetre behind it: every cell a wall runs through gets a ray just behind
//! its face, so that a cut into it is found wherever the grid lies.

use crate::cam::rest_dexel::Column;
use crate::cam::rest_dexel_mesh::cast_vertical_rays;
use glam::DVec3;
use std::collections::HashMap;

/// Fine rays per cell and axis (0.1 mm in the 0.5 mm grid).
const FINE: usize = 5;
/// Faces steeper than this (|z| of the unit normal) can bound a detail: a
/// ridge with flatter sides rises less than 0.2 mm between two rays.
const STEEP_NZ: f64 = 0.87;
/// Material up to this height that the rays beside it do not show is the
/// curvature of a surface, not a detail [mm].
const MIN_HEIGHT_MM: f64 = 0.1;

/// How far a ray of the grid speaks for the material round it on its own [mm].
const NEAR_MM: f64 = 0.3;

/// How far behind the face of a wall its ray stands [mm].
const SKIN_MM: f64 = 0.01;

/// Part material on one line between the rays of the grid.
#[derive(Debug, Clone, PartialEq)]
pub struct DetailRay {
    pub x: f64,
    pub y: f64,
    /// `None`: unknown (the mesh is not closed there).
    pub col: Option<Column>,
}

/// A block of the ray grid with the columns of one body.
pub struct RayBlock<'a> {
    /// Corner of the block; its rays stand half a spacing further in.
    pub x0: f64,
    pub y0: f64,
    pub d: f64,
    pub nx: usize,
    pub ny: usize,
    pub rays: &'a [Option<Column>],
}

/// The triangles of a cell by the place in it they lie over: a cell of a fine
/// mesh holds thousands, a single line meets a few.
struct Places {
    corner: (f64, f64),
    /// Side of a place [mm].
    side: f64,
    /// Empty for a cell with few triangles: each line asks all of them.
    tris: Vec<Vec<[DVec3; 3]>>,
}

impl Places {
    /// Places per axis.
    const N: usize = 8;
    /// The lines asked for at a point stand this far from it at most [mm].
    const REACH: f64 = 0.005;

    fn of(near: &[[DVec3; 3]], corner: (f64, f64), d: f64) -> Self {
        let mut out = Self { corner, side: d / Self::N as f64, tris: Vec::new() };
        if near.len() <= 32 {
            return out;
        }
        out.tris = vec![Vec::new(); Self::N * Self::N];
        for t in near {
            let lo = t[0].min(t[1]).min(t[2]) - DVec3::splat(Self::REACH);
            let hi = t[0].max(t[1]).max(t[2]) + DVec3::splat(Self::REACH);
            let ((a, b), (c, e)) = (out.place(lo.x, lo.y), out.place(hi.x, hi.y));
            for iy in b..=e {
                for ix in a..=c {
                    out.tris[ix + iy * Self::N].push(*t);
                }
            }
        }
        out
    }

    /// The place of a point; one beside the cell counts to its border.
    fn place(&self, x: f64, y: f64) -> (usize, usize) {
        let i = |v: f64, o: f64| (((v - o) / self.side).max(0.0) as usize).min(Self::N - 1);
        (i(x, self.corner.0), i(y, self.corner.1))
    }

    /// Every triangle a line at the point can meet, in the order of `near`.
    fn at<'a>(&'a self, near: &'a [[DVec3; 3]], x: f64, y: f64) -> &'a [[DVec3; 3]] {
        let (ix, iy) = self.place(x, y);
        self.tris.get(ix + iy * Self::N).map_or(near, |t| t)
    }
}

/// The part of a convex polygon where `axis` (0 = x, 1 = y) is in `lo..=hi`.
fn clip(poly: &[DVec3], axis: usize, lo: f64, hi: f64) -> Vec<DVec3> {
    let half = |poly: &[DVec3], keep: &dyn Fn(f64) -> f64| {
        let mut out = Vec::with_capacity(poly.len() + 2);
        for i in 0..poly.len() {
            let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
            let (a, b) = (keep(p[axis]), keep(q[axis]));
            if a >= 0.0 {
                out.push(p);
            }
            if (a > 0.0 && b < 0.0) || (a < 0.0 && b > 0.0) {
                out.push(p + (q - p) * (a / (a - b)));
            }
        }
        out
    };
    half(&half(poly, &|v| v - lo), &|v| hi - v)
}

/// The parts of `iv` that lie in `col`.
fn within(iv: &[[f64; 2]], col: &Column) -> Column {
    iv.iter()
        .flat_map(|a| col.iter().map(move |b| [a[0].max(b[0]), a[1].min(b[1])]))
        .filter(|i| i[1] > i[0])
        .collect()
}

/// The parts of `iv` that lie outside `col`.
fn beyond(iv: Column, col: &Column) -> Column {
    col.iter().fold(iv, |iv, c| {
        iv.into_iter().flat_map(|a| [[a[0], a[1].min(c[0])], [a[0].max(c[1]), a[1]]]).filter(|i| i[1] > i[0]).collect()
    })
}

/// The same pieces of material but for the slope between two near lines.
fn alike(a: &Column, b: &Column) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(a, b)| (a[0] - b[0]).abs() + (a[1] - b[1]).abs() < 0.02)
}

impl RayBlock<'_> {
    /// Cells are counted from the one before the first ray to the one behind
    /// the last: cell `i` lies between the rays `i − 1` and `i`.
    fn cells(&self) -> (usize, usize) {
        (self.nx + 1, self.ny + 1)
    }

    fn cell_min(&self, ix: usize, iy: usize) -> (f64, f64) {
        (self.x0 + (ix as f64 - 0.5) * self.d, self.y0 + (iy as f64 - 0.5) * self.d)
    }

    /// Visit the cells a triangle (seen from above) touches.
    fn touched(&self, t: &[DVec3; 3], mut f: impl FnMut(usize)) {
        // A line of the cell may stand behind a wall on its border.
        const EPS: f64 = 2.0 * SKIN_MM;
        let (cx, cy) = self.cells();
        let range = |lo: f64, hi: f64, o: f64, n: usize| {
            let first = ((lo - EPS - o) / self.d + 0.5).floor().max(0.0);
            let last = ((hi + EPS - o) / self.d + 0.5).floor().min(n as f64 - 1.0);
            (first <= last).then_some((first as usize, last as usize))
        };
        let ends = |p: &[DVec3], a: usize| p.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| (l.min(p[a]), h.max(p[a])));
        let (y_lo, y_hi) = ends(t, 1);
        let Some((r0, r1)) = range(y_lo, y_hi, self.y0, cy) else { return };
        for iy in r0..=r1 {
            let y = self.cell_min(0, iy).1;
            let (x_lo, x_hi) = ends(&clip(t, 1, y - EPS, y + self.d + EPS), 0);
            if let Some((c0, c1)) = range(x_lo, x_hi, self.x0, cx) {
                (c0..=c1).for_each(|ix| f(ix + iy * cx));
            }
        }
    }

    /// What the rays of the block do not know of the closed mesh `tris`,
    /// sorted by cell.
    pub fn details(&self, tris: &[[DVec3; 3]]) -> Vec<DetailRay> {
        let mut cells: HashMap<usize, Vec<u32>> = HashMap::new();
        for t in tris {
            let n = (t[1] - t[0]).cross(t[2] - t[0]);
            if n.length_squared() > 1e-24 && n.z.abs() < STEEP_NZ * n.length() {
                self.touched(t, |c| {
                    cells.entry(c).or_default();
                });
            }
        }
        if cells.is_empty() {
            return Vec::new();
        }
        for (i, t) in tris.iter().enumerate() {
            self.touched(t, |c| {
                if let Some(l) = cells.get_mut(&c) {
                    l.push(i as u32);
                }
            });
        }
        let mut cells: Vec<(usize, Vec<u32>)> = cells.into_iter().collect();
        cells.sort_unstable_by_key(|c| c.0);
        let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).clamp(1, 8);
        let size = cells.len().div_ceil(threads).max(500);
        std::thread::scope(|s| {
            let jobs: Vec<_> = cells
                .chunks(size)
                .map(|part| s.spawn(move || part.iter().flat_map(|(c, l)| self.in_cell(*c, l, tris)).collect::<Vec<_>>()))
                .collect();
            jobs.into_iter().flat_map(|j| j.join().expect("rays of a cell")).collect()
        })
    }

    /// The columns of one cell that its four rays do not know.
    fn in_cell(&self, cell: usize, list: &[u32], tris: &[[DVec3; 3]]) -> Vec<DetailRay> {
        let (cx, _) = self.cells();
        let (ix, iy) = (cell % cx, cell / cx);
        let (x, y) = self.cell_min(ix, iy);
        let near: Vec<[DVec3; 3]> = list.iter().map(|&i| tris[i as usize]).collect();
        let step = self.d / FINE as f64;
        let fine = cast_vertical_rays(x, y, step, step, FINE, FINE, &near);
        let corner = |dx: usize, dy: usize| {
            let (i, j) = ((ix + dx).checked_sub(1)?, (iy + dy).checked_sub(1)?);
            if i < self.nx && j < self.ny { self.rays[i + j * self.nx].as_ref() } else { None }
        };
        let corners = [(0, 0), (1, 0), (0, 1), (1, 1)].map(|(a, b)| (a as f64 * self.d, b as f64 * self.d, corner(a, b)));
        let places = Places::of(&near, (x, y), self.d);
        // One exact column. A line through an edge of the mesh may miss a
        // surface or meet it twice: a second one a hair beside must agree.
        let ray = |px: f64, py: f64| {
            const W: f64 = 1e-4;
            let there = places.at(&near, px, py);
            let cast = |o: f64| cast_vertical_rays(px + o - W * 0.5, py + 0.7 * o - W * 0.5, W, W, 1, 1, there).pop().flatten();
            [0.0, 1.3e-3, -1.7e-3].into_iter().find_map(|o| cast(o).filter(|a| cast(o + 2.3e-4).is_some_and(|b| alike(a, &b))))
        };
        let unknown_to_corners = |px: f64, py: f64, col: Column| -> Column {
            // Where it goes on without a gap up to each of the rays.
            let joined = corners.map(|(ax, ay, c)| {
                let mut joined = c.map_or_else(Column::new, |c| within(&col, c));
                for k in 1..=FINE {
                    let t = (k as f64 - 0.5) / FINE as f64;
                    let at = |p: f64, a: f64| (((p + (a - p) * t) / step) as usize).min(FINE - 1);
                    match &fine[at(px, ax) + at(py, ay) * FINE] {
                        Some(f) => joined = within(&joined, f),
                        None => joined.clear(),
                    }
                }
                (joined, (px - ax).hypot(py - ay) <= NEAR_MM)
            });
            // Known: one of them stands close by, or it lies between two. (A
            // thin rib met by one ray alone goes on unseen beside it.)
            let mut left = col;
            for (a, (known, near)) in joined.iter().enumerate() {
                if *near {
                    left = beyond(left, known);
                }
                for (other, _) in &joined[a + 1..] {
                    left = beyond(left, &within(known, other));
                }
            }
            left
        };
        let mut out = Vec::new();
        let mut take = |px: f64, py: f64, col: Option<Column>| {
            let col = match col {
                Some(c) => {
                    let mut left = unknown_to_corners(px, py, c);
                    left.retain(|i| i[1] - i[0] > MIN_HEIGHT_MM);
                    if left.is_empty() {
                        return;
                    }
                    Some(left)
                }
                None => None,
            };
            out.push(DetailRay { x: x + px, y: y + py, col });
        };
        for (k, col) in fine.iter().enumerate() {
            let (px, py) = (((k % FINE) as f64 + 0.5) * step, ((k / FINE) as f64 + 0.5) * step);
            take(px, py, col.clone().or_else(|| ray(x + px, y + py)));
        }
        // Upward faces that may lie between the fine rays.
        for t in &near {
            let n = (t[1] - t[0]).cross(t[2] - t[0]);
            let long = (0..3).map(|i| (t[(i + 1) % 3] - t[i]).truncate().length()).fold(0.0, f64::max);
            // Twice the area over the longest side: the width from above.
            if n.z.abs() < 1e-9 || n.z.abs() / long.max(1e-12) > 1.5 * step {
                continue;
            }
            let p = clip(&clip(t, 0, x, x + self.d), 1, y, y + self.d);
            if p.len() < 3 {
                continue;
            }
            let c = p.iter().copied().sum::<DVec3>() / p.len() as f64;
            // A sliver met by no line is seen by its neighbours.
            if let Some(col) = ray(c.x, c.y) {
                take(c.x - x, c.y - y, Some(col));
            }
        }
        // Behind the faces of the walls. (Which side is the material, the
        // column says: not every mesh is wound outwards.)
        let mut walls: Vec<DetailRay> = Vec::new();
        for t in &near {
            let n = (t[1] - t[0]).cross(t[2] - t[0]);
            let flat = n.truncate().normalize_or_zero();
            if n.length_squared() <= 1e-24 || n.z.abs() >= STEEP_NZ * n.length() {
                continue;
            }
            let p = clip(&clip(t, 0, x, x + self.d), 1, y, y + self.d);
            if p.is_empty() {
                continue;
            }
            let c = p.iter().copied().sum::<DVec3>() / p.len() as f64;
            for side in [-SKIN_MM, SKIN_MM] {
                let at = c.truncate() + flat * side;
                let Some(col) = ray(at.x, at.y).filter(|c| !c.is_empty()) else { continue };
                let same = |w: &DetailRay| (w.x - at.x).hypot(w.y - at.y) < 0.05 && w.col.as_ref().is_some_and(|a| alike(a, &col));
                if !walls.iter().any(same) {
                    walls.push(DetailRay { x: at.x, y: at.y, col: Some(col) });
                }
            }
        }
        out.extend(walls);
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DMat3, dvec3};

    /// A closed box turned by `deg` about Z.
    fn turned_box(a: DVec3, b: DVec3, deg: f64) -> Vec<[DVec3; 3]> {
        let c = |i: usize| dvec3(if i & 1 == 0 { a.x } else { b.x }, if i & 2 == 0 { a.y } else { b.y }, if i & 4 == 0 { a.z } else { b.z });
        let m = DMat3::from_rotation_z(deg.to_radians());
        [[4, 5, 7, 6], [2, 3, 1, 0], [0, 1, 5, 4], [3, 2, 6, 7], [1, 3, 7, 5], [2, 0, 4, 6]]
            .iter()
            .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
            .map(|t| t.map(|i| m * c(i)))
            .collect()
    }

    fn details(tris: &[[DVec3; 3]]) -> (Vec<Option<Column>>, Vec<DetailRay>) {
        const N: usize = 80;
        let rays = cast_vertical_rays(-20.0, -20.0, 0.5, 0.5, N, N, tris);
        let d = RayBlock { x0: -20.0, y0: -20.0, d: 0.5, nx: N, ny: N, rays: &rays }.details(tris);
        (rays, d)
    }

    /// A rib at any angle: seen every half millimetre of its length by a ray
    /// of the grid or by one of its own, at its full height.
    #[test]
    fn a_rib_is_seen_all_along() {
        for w in [0.01, 0.08, 0.2, 0.4] {
            for deg in [0.0, 7.0, 30.0, 45.0, 90.0] {
                let (rays, found) = details(&turned_box(dvec3(-15.0, 0.03, 0.0), dvec3(15.0, 0.03 + w, 5.0), deg));
                let back = DMat3::from_rotation_z(-f64::to_radians(deg));
                let grid = rays.iter().enumerate().filter(|(_, c)| c.as_ref().is_some_and(|c| !c.is_empty())).map(|(i, _)| {
                    dvec3(-20.0 + ((i % 80) as f64 + 0.5) * 0.5, -20.0 + ((i / 80) as f64 + 0.5) * 0.5, 0.0)
                });
                let grid: Vec<f64> = grid.map(|p| (back * p).x).collect();
                if deg == 0.0 && w < 0.2 {
                    assert!(grid.is_empty(), "the grid alone passes the rib by");
                }
                for r in &found {
                    assert_eq!(r.col.as_ref().map(|c| (c.len(), (c[0][1] - c[0][0] - 5.0).abs() < 1e-6)), Some((1, true)), "{w} {deg}: {r:?}");
                }
                let mut at: Vec<f64> = found.iter().map(|r| (back * dvec3(r.x, r.y, 0.0)).x).chain(grid).collect();
                at.extend([-15.0, 15.0]);
                at.sort_by(f64::total_cmp);
                let gap = at.windows(2).map(|w| w[1] - w[0]).fold(0.0, f64::max);
                assert!(gap < 0.75, "{w} mm at {deg}°: {gap:.2} mm unseen");
            }
        }
    }

    /// The places leave out no triangle a line meets.
    #[test]
    fn a_place_holds_every_triangle_over_it() {
        // Some hundred slivers over one cell, reaching beyond it.
        let at = |i: usize, k: usize| ((i * 37 + k * 101) % 97) as f64 / 97.0 * 0.7 - 0.1;
        let near: Vec<[DVec3; 3]> = (0..400).map(|i| [0, 1, 2].map(|k| dvec3(3.0 + at(i, k), -2.0 + at(i, k + 5), at(i, k + 9)))).collect();
        let places = Places::of(&near, (3.0, -2.0), 0.5);
        for i in 0..53 {
            for k in 0..53 {
                let (x, y) = (2.99 + 0.01 * i as f64, -2.01 + 0.01 * k as f64);
                let cast = |t: &[[DVec3; 3]]| crate::cam::rest_dexel_mesh::cast_vertical_tops(x + 1.5e-3, y - 1.5e-3, 1e-4, 1e-4, 1, 1, t);
                assert_eq!(cast(&near), cast(places.at(&near, x, y)), "{x} {y}");
                let closed = |t: &[[DVec3; 3]]| cast_vertical_rays(x, y, 1e-4, 1e-4, 1, 1, t);
                assert_eq!(closed(&near), closed(places.at(&near, x, y)), "{x} {y}");
            }
        }
    }

    /// Every line kept says what the whole mesh says there: none loses a
    /// surface of a neighbouring cell or at an edge of the mesh.
    #[test]
    fn a_detail_agrees_with_the_whole_mesh() {
        // A bar with a round tunnel (24 sides) across, turned.
        let (n, r) = (24, 3.0);
        let round = |k: usize, y: f64| {
            let a = (k % n) as f64 * std::f64::consts::TAU / n as f64;
            dvec3(r * a.cos(), y, 5.0 + r * a.sin())
        };
        let outer = |k: usize, y: f64| {
            let p = round(k, y) - dvec3(0.0, 0.0, 5.0);
            let m = p.x.abs().max(p.z.abs());
            dvec3(p.x * 5.0 / m, y, 5.0 + p.z * 5.0 / m)
        };
        let mut flat = Vec::new();
        for k in 0..n {
            let mut quad = |a: DVec3, b: DVec3, c: DVec3, d: DVec3| flat.extend([[a, b, c], [a, c, d]]);
            let l = k + 1;
            quad(round(k, -6.0), round(l, -6.0), round(l, 6.0), round(k, 6.0));
            quad(outer(k, -6.0), outer(l, -6.0), outer(l, 6.0), outer(k, 6.0));
            for y in [-6.0, 6.0] {
                quad(round(k, y), round(l, y), outer(l, y), outer(k, y));
            }
        }
        for deg in [0.0, 5.0, 30.0, 90.0] {
            for by in [0.0, 0.13, 0.26, 0.39] {
                let m = DMat3::from_rotation_z(f64::to_radians(deg));
                let tris: Vec<_> = flat.iter().map(|t| t.map(|p| m * p + dvec3(by, 0.7 * by, 0.0))).collect();
                let (_, found) = details(&tris);
                assert!(found.len() > 50);
                for d in &found {
                    let c = d.col.as_ref().expect("known");
                    let whole = |o: f64| cast_vertical_rays(d.x + o - 5e-5, d.y + o - 5e-5, 1e-4, 1e-4, 1, 1, &tris).pop().flatten();
                    let ok = [0.0, 1e-3, -1e-3].into_iter().filter_map(whole).any(|w| beyond(c.clone(), &w).iter().all(|i| i[1] - i[0] < 0.05));
                    assert!(ok, "{deg}° +{by}: {d:?}, the mesh has {:?}", whole(0.0));
                }
            }
        }
    }

    /// A block is known to the grid but for the skin of its walls: the lines
    /// kept lie in it, none deeper than the grid's spacing.
    #[test]
    fn a_plain_block_has_details_in_its_skin_only() {
        for deg in [0.0, 12.0, 45.0] {
            let (_, found) = details(&turned_box(dvec3(-10.0, -8.0, 0.0), dvec3(10.0, 8.0, 5.0), deg));
            let back = DMat3::from_rotation_z(-f64::to_radians(deg));
            for r in &found {
                let p = back * dvec3(r.x, r.y, 0.0);
                let depth = (10.0 - p.x.abs()).min(8.0 - p.y.abs());
                assert!((-1e-6..0.5).contains(&depth), "{deg}: {p}, {depth:.3} mm in the block");
            }
        }
    }
}

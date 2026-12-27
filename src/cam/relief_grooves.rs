//! Lettering cut into a bar given as a mesh (2026-12-20): an STL relief
//! clamped on the rotary axis carries no outlines, only triangles. Its
//! radial map ([`crate::cam::rotary_mesh::RadialMap`]) tells where the part
//! lies below its mantle; those places are the grooves (letters, strokes),
//! their edges at the mantle the outlines unrolled to (u, φ) — as
//! [`crate::cam::feature::WrapGeom::rings`] of a feature cut into a shaft.
//!
//! The mantle is the radius most of the map stands at (a bar, not a free
//! form: else there are no grooves). A groove touching an end of the map is
//! the end of the bar (a chamfer), no lettering. The outline is the
//! contour a little below the mantle (above its facets' sag), traced over
//! the cell centres with linear interpolation (marching squares), round
//! the seam at φ = 0 as well. A groove that goes all round (a ring groove,
//! a ground line with everything standing on it) has no closed outline
//! unrolled: all grooves of its kind are then cut open along one seam and
//! marked [`Grooves::full_round`] (the planner joins them again there).
//!
//! Walls: lettering with walls radial to the axis has most of its area at
//! its floor; V-flanks (V-carved) have their depth only along the middle.

use crate::geometry::portable::PlaneLength;
use crate::geometry::polygon;
use std::collections::HashMap;
use std::f64::consts::TAU;

use crate::cam::rotary_mesh::RadialMap;

/// Least share of the map's cells at the mantle radius: below it the part
/// is no bar with grooves (a free form).
const MIN_MANTLE_SHARE: f64 = 0.3;
/// Least depth below the mantle that counts as a groove [mm].
const MIN_DEPTH_MM: f64 = 0.03;
/// Share of a groove's area at 80 % of its depth or deeper above which its
/// walls count as radial (a floor); below it the walls are flanks.
const FLOOR_SHARE: f64 = 0.5;
/// Outlines simplified within this [mm], at least within half a cell of
/// the map and half the mesh's spacing (a slanted edge of a raster mesh
/// comes out in steps: a V-Carving branch at each would-be corner).
const SIMPLIFY_MM: f64 = 0.005;
/// Field beside the strip a groove all round is cut open to: so high that
/// the outline closes along the seam itself.
const BESIDE: f64 = 1e9;

/// Depth a cell of lettering may differ from what its cutter leaves
/// ([`Grooves::cut_share`]) [mm].
const PLAIN_MM: f64 = 0.12;
/// Share of a groove's cells that has to agree within [`PLAIN_MM`] (letters
/// of a real bar: 0.94 and more; domes and bowls: 0.76 and less).
const PLAIN_SHARE: f64 = 0.88;

/// What a map shows of grooves.
#[derive(Debug, Clone)]
pub struct Reading {
    /// Radius most of the part stands at [mm].
    pub mantle: f64,
    /// Those with radial walls and those with flanks apart.
    pub grooves: Vec<Grooves>,
    /// Stretches (u) with places off the mantle that are no lettering: a
    /// chamfer at an end, specks, holes through the part.
    pub others: Vec<(f64, f64)>,
}

/// Grooves of one kind of wall.
#[derive(Debug, Clone, PartialEq)]
pub struct Grooves {
    /// Outlines at the mantle, unrolled (u along the axis, φ [rad]): outer
    /// rings counter-clockwise, holes clockwise.
    pub rings: Vec<Vec<(f64, f64)>>,
    /// Radius of the deepest point [mm].
    pub floor: f64,
    /// Walls slope (V-flanks) instead of standing radial on a floor.
    pub flanks: bool,
    /// Number of separate grooves (letters; a hole belongs to its letter).
    pub count: usize,
    /// With `flanks`: the angle the flanks enclose [deg] (`None`: too few
    /// flank cells to tell).
    pub flank_deg: Option<f64>,
    /// One of them goes all round: the rings span one turn from their seam,
    /// repeat every 2π and their edges along the seam are no walls.
    pub full_round: bool,
    /// Least share, of all these grooves, of a groove's cells as deep as the cutter of their kind leaves them:
    /// one flat floor, or flanks of one angle rising from the middle (down
    /// to the common floor at most).
    pub cut_share: f64,
}

impl Grooves {
    /// Lettering a cutter leaves so, no relief sunk into the mantle.
    pub fn plain(&self) -> bool {
        self.cut_share >= PLAIN_SHARE
    }
}

/// What the map shows of grooves: the mantle radius and the grooves,
/// those with radial walls and those with flanks apart (each may be
/// empty), and where else it lies off the mantle. `None`: no bar (no
/// radius most of the part stands at). `mesh_step`: the spacing of the mesh
/// the map was sampled from [mm] (0: unknown).
pub fn read(map: &RadialMap, mesh_step: f64) -> Option<Reading> {
    let (u0, du, nu, nphi, rho) = map.cells();
    if nu < 3 || nphi < 3 {
        return None;
    }
    let raised = map.raised_by();
    let (mantle, noise) = mantle(rho)?;
    let tol_depth = MIN_DEPTH_MM.max(4.0 * noise);
    let level = mantle - tol_depth;
    let idx = |i: usize, j: usize| i * nphi + j;
    // Groove cells, joined into grooves (round the seam too).
    let below = |k: usize| rho[k] > 0.0 && (rho[k] as f64) < level;
    let mut comp = vec![u32::MAX; nu * nphi];
    let mut groups: Vec<Group> = Vec::new();
    for start in 0..nu * nphi {
        if !below(start) || comp[start] != u32::MAX {
            continue;
        }
        let id = groups.len() as u32;
        let mut g = Group { cells: 0, deep: f64::INFINITY, at_end: false, depths: Vec::new(), rows: (start / nphi, start / nphi) };
        let mut stack = vec![start];
        comp[start] = id;
        while let Some(k) = stack.pop() {
            let (i, j) = (k / nphi, k % nphi);
            g.cells += 1;
            g.deep = g.deep.min(rho[k] as f64);
            g.depths.push(mantle - rho[k] as f64);
            g.rows = (g.rows.0.min(i), g.rows.1.max(i));
            if i == 0 || i == nu - 1 {
                g.at_end = true;
            }
            let mut push = |n: usize| {
                if below(n) && comp[n] == u32::MAX {
                    comp[n] = id;
                    stack.push(n);
                }
            };
            if i > 0 {
                push(idx(i - 1, j));
            }
            if i + 1 < nu {
                push(idx(i + 1, j));
            }
            push(idx(i, (j + 1) % nphi));
            push(idx(i, (j + nphi - 1) % nphi));
        }
        groups.push(g);
    }
    // Lettering: not at an end of the bar, more than a speck.
    let kept: Vec<bool> = groups.iter().map(|g| !g.at_end && g.cells >= 4).collect();
    let flanks: Vec<bool> = groups
        .iter()
        .map(|g| {
            let deep = mantle - g.deep;
            let floor = g.depths.iter().filter(|d| **d >= 0.8 * deep).count();
            (floor as f64) < FLOOR_SHARE * g.depths.len() as f64
        })
        .collect();
    let along = |a: usize, b: usize| (u0 + a as f64 * du, u0 + (b + 1) as f64 * du);
    let mut others: Vec<(f64, f64)> = groups.iter().zip(&kept).filter(|(_, k)| !**k).map(|(g, _)| along(g.rows.0, g.rows.1)).collect();
    // No part at all under a cell (the end rows may lie beyond the part).
    others.extend((1..nu - 1).filter(|&i| rho[idx(i, 0)..idx(i + 1, 0)].iter().any(|r| *r <= 0.0)).map(|i| along(i, i)));
    let mut out = Vec::new();
    for want in [false, true] {
        let take = |c: u32| c != u32::MAX && kept[c as usize] && flanks[c as usize] == want;
        // Field over the cell centres: below zero inside the grooves taken.
        let f = |i: usize, j: usize| -> f64 {
            let k = idx(i, j);
            if take(comp[k]) { rho[k] as f64 - level } else { (rho[k] as f64 - level).max(1e-6) }
        };
        let arc = TAU / nphi as f64 * mantle;
        let tol = SIMPLIFY_MM.max(0.5 * du.min(arc)).max(0.5 * mesh_step);
        let (raw, full_round) = trace(nu, nphi, &f);
        let mut rings = if full_round {
            // Cut open where the fewest cells lie in a groove: the columns
            // from the seam once round to the seam again, nothing beside.
            let seam = (0..nphi).min_by_key(|&j| (0..nu).filter(|&i| take(comp[idx(i, j)])).count()).unwrap_or(0);
            let strip = |i: usize, j: usize| if j == 0 || j == nphi + 2 { BESIDE } else { f(i, (seam + j - 1) % nphi) };
            let (raw, _) = trace(nu, nphi + 3, &strip);
            let on_seam = |p: (f64, f64)| (p.1 - 1.0).abs() < 1e-6 || (p.1 - (nphi + 1) as f64).abs() < 1e-6;
            let mut rings = simplified(&raw, tol, |p| (p.0 * du, p.1 * arc), on_seam);
            rings.iter_mut().flatten().for_each(|p| p.1 += seam as f64 - 1.0);
            rings
        } else {
            simplified(&raw, tol, |p| (p.0 * du, p.1 * arc), |_| false)
        };
        rings.retain(|r| r.len() >= 3);
        if rings.is_empty() {
            continue;
        }
        let rings: Vec<Vec<(f64, f64)>> = rings
            .into_iter()
            .map(|r| r.into_iter().map(|(i, j)| (u0 + (i + 0.5) * du, (j + 0.5) * TAU / nphi as f64)).collect())
            .collect();
        let ids: Vec<usize> = (0..groups.len()).filter(|&c| take(c as u32)).collect();
        let floor = ids.iter().map(|&c| groups[c].deep).fold(f64::INFINITY, f64::min) - raised;
        let flank_deg = if want { flank_angle(&ids, &groups, &comp, rho, mantle, (nu, nphi), (du, arc)) } else { None };
        let slope = if want { flank_deg.map(|a| 1.0 / (0.5 * a).to_radians().tan()) } else { Some(f64::INFINITY) };
        let deep = mantle - raised - floor;
        let cut_share = slope.map_or(0.0, |k| share_as_cut(&take, &comp, rho, mantle, (nu, nphi), (du, arc), (k, tol_depth, deep), mesh_step));
        out.push(Grooves { rings, floor, flanks: want, count: ids.len(), flank_deg, full_round, cut_share });
    }
    Some(Reading { mantle: mantle - raised, grooves: out, others })
}

/// Least share of a groove's cells, of the grooves taken, that are as deep
/// as a cutter leaves them: from
/// `edge` at the outline down with `slope` (depth per distance from the
/// nearest place outside, infinite: a radial wall) to `deep` at most.
#[allow(clippy::too_many_arguments)]
fn share_as_cut(
    take: &dyn Fn(u32) -> bool,
    comp: &[u32],
    rho: &[f32],
    mantle: f64,
    (nu, nphi): (usize, usize),
    (du, arc): (f64, f64),
    (slope, edge, deep): (f64, f64, f64),
    mesh_step: f64,
) -> f64 {
    // Distance to the nearest cell outside, handed on from cell to cell
    // with that cell's offset (rows, columns).
    let mut near: HashMap<usize, (i32, i32)> = HashMap::new();
    let len = |o: (i32, i32)| (o.0 as f64 * du).plane_len(o.1 as f64 * arc);
    let around = [(-1i32, 0i32), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)];
    let step = |k: usize, d: (i32, i32)| {
        let i = (k / nphi) as i32 + d.0;
        let j = ((k % nphi) as i32 + d.1).rem_euclid(nphi as i32);
        (i >= 0 && i < nu as i32).then(|| i as usize * nphi + j as usize)
    };
    let cells: Vec<usize> = (0..nu * nphi).filter(|&k| take(comp[k])).collect();
    let mut queue = std::collections::VecDeque::new();
    for &k in &cells {
        let o = around.iter().filter(|d| step(k, **d).is_some_and(|n| !take(comp[n]))).min_by(|a, b| len(**a).total_cmp(&len(**b)));
        if let Some(o) = o {
            near.insert(k, *o);
            queue.push_back(k);
        }
    }
    while let Some(k) = queue.pop_front() {
        let o = near[&k];
        for d in around {
            let Some(n) = step(k, d).filter(|n| take(comp[*n])) else { continue };
            let to = (o.0 - d.0, o.1 - d.1);
            if near.get(&n).is_none_or(|had| len(to) < len(*had) - 1e-9) {
                near.insert(n, to);
                queue.push_back(n);
            }
        }
    }
    // The outline runs about half a cell before the cell outside. A radial
    // wall slopes over a cell and over a row of the mesh.
    let half = 0.5 * du.max(arc);
    let wall = 2.0 * du.max(arc) + mesh_step;
    // Each groove by itself: a small relief among much lettering counts.
    let mut of: HashMap<u32, (usize, usize)> = HashMap::new();
    for k in &cells {
        let s = near.get(k).map_or(f64::INFINITY, |o| len(*o));
        let want = if slope.is_finite() {
            (edge + slope * (s - half).max(0.0)).min(deep)
        } else if s > wall {
            deep
        } else {
            continue;
        };
        let (n, good) = of.entry(comp[*k]).or_default();
        *n += 1;
        *good += usize::from((mantle - rho[*k] as f64 - want).abs() <= PLAIN_MM);
    }
    of.values().map(|(n, good)| *good as f64 / *n as f64).fold(1.0, f64::min)
}

struct Group {
    cells: usize,
    deep: f64,
    at_end: bool,
    depths: Vec<f64>,
    /// First and last row (along u).
    rows: (usize, usize),
}

/// The radius most cells stand at and the spread of the cells there.
fn mantle(rho: &[f32]) -> Option<(f64, f64)> {
    const BIN: f64 = 0.01;
    let mut bins: HashMap<i64, usize> = HashMap::new();
    let mut n = 0usize;
    for &r in rho.iter().filter(|r| **r > 0.0) {
        *bins.entry((r as f64 / BIN).round() as i64).or_default() += 1;
        n += 1;
    }
    let (&mode, _) = bins.iter().max_by_key(|(k, c)| (**c, **k))?;
    let at = mode as f64 * BIN;
    let near: Vec<f64> = rho.iter().map(|r| *r as f64).filter(|r| *r > 0.0 && (r - at).abs() <= 0.05).collect();
    if (near.len() as f64) < MIN_MANTLE_SHARE * n as f64 {
        return None;
    }
    let mean = near.iter().sum::<f64>() / near.len() as f64;
    let var = near.iter().map(|r| (r - mean).powi(2)).sum::<f64>() / near.len() as f64;
    Some((mean, var.sqrt()))
}

/// Closed contours of `f = 0` over the grid (i along u, j round, periodic),
/// in grid units (i, j unrolled: j continues over the seam), the side
/// below zero on the left. Contours that do not close unrolled (all round)
/// are left out; the flag tells whether there were any.
fn trace(nu: usize, nphi: usize, f: &dyn Fn(usize, usize) -> f64) -> (Vec<Vec<(f64, f64)>>, bool) {
    // Edge keys: (i, j, 0) from (i, j) to (i, j + 1); (i, j, 1) from (i, j)
    // to (i + 1, j); j taken round.
    type Key = (usize, usize, u8);
    let mut next: HashMap<Key, (Key, (f64, f64))> = HashMap::new();
    for i in 0..nu - 1 {
        for j in 0..nphi {
            let j1 = j + 1;
            // Corners round the square: a (i, j), b (i, j+1), c (i+1, j+1), d (i+1, j).
            let pos = [(i as f64, j as f64), (i as f64, j1 as f64), ((i + 1) as f64, j1 as f64), ((i + 1) as f64, j as f64)];
            let v = [f(i, j), f(i, j1 % nphi), f(i + 1, j1 % nphi), f(i + 1, j)];
            let inside = v.map(|x| x < 0.0);
            if inside.iter().all(|b| *b) || inside.iter().all(|b| !*b) {
                continue;
            }
            // Edges round the square: 0 a–b, 1 b–c, 2 c–d, 3 d–a.
            let key = |e: usize| -> Key {
                match e {
                    0 => (i, j, 0),
                    1 => (i, j1 % nphi, 1),
                    2 => (i + 1, j, 0),
                    _ => (i, j, 1),
                }
            };
            let at = |e: usize| -> (f64, f64) {
                let (p, q) = (e, (e + 1) % 4);
                let t = v[p] / (v[p] - v[q]);
                (pos[p].0 + t * (pos[q].0 - pos[p].0), pos[p].1 + t * (pos[q].1 - pos[p].1))
            };
            let cut: Vec<usize> = (0..4).filter(|&e| inside[e] != inside[(e + 1) % 4]).collect();
            let pairs: Vec<(usize, usize)> = if cut.len() == 2 {
                vec![(cut[0], cut[1])]
            } else {
                // Saddle: the middle decides which corners join.
                let mid = 0.25 * v.iter().sum::<f64>() < 0.0;
                if mid == inside[0] { vec![(0, 1), (2, 3)] } else { vec![(3, 0), (1, 2)] }
            };
            for (ea, eb) in pairs {
                // A corner on one side: the one after edge `ea` going round
                // towards `eb` (for (3, 0): corner a).
                let corner = (ea + 1) % 4;
                let (pa, pb) = (at(ea), at(eb));
                let c = pos[corner];
                let cross = (pb.0 - pa.0) * (c.1 - pa.1) - (pb.1 - pa.1) * (c.0 - pa.0);
                // The inside on the left.
                let forward = (cross > 0.0) == inside[corner];
                let (ka, kb, start) = if forward { (key(ea), key(eb), pa) } else { (key(eb), key(ea), pb) };
                next.insert(ka, (kb, start));
            }
        }
    }
    let n = nphi as f64;
    let mut rings = Vec::new();
    let mut round = false;
    let mut seen: std::collections::HashSet<Key> = std::collections::HashSet::new();
    // In order: the same rings, starting at the same points, every time.
    let mut keys: Vec<Key> = next.keys().copied().collect();
    keys.sort_unstable();
    for k0 in keys {
        if seen.contains(&k0) {
            continue;
        }
        let mut ring: Vec<(f64, f64)> = Vec::new();
        let mut k = k0;
        let mut closed = false;
        loop {
            if !seen.insert(k) {
                closed = k == k0;
                break;
            }
            let Some(&(kn, p)) = next.get(&k) else { break };
            // Unrolled: continuous with the point before.
            let p = match ring.last() {
                Some(&(_, jp)) => (p.0, p.1 + ((jp - p.1) / n).round() * n),
                None => p,
            };
            ring.push(p);
            k = kn;
        }
        if !closed || ring.len() < 3 {
            continue;
        }
        // All round: the last point does not come back to the first unrolled.
        let (first, last) = (ring[0], ring[ring.len() - 1]);
        if (last.1 - first.1).abs() > 0.5 * n {
            round = true;
            continue;
        }
        rings.push(ring);
    }
    (rings, round)
}

/// A closed ring with points dropped while they stay within `tol` (in the
/// plane `metric` maps to).
/// The angle the flanks of the grooves `ids` enclose [deg]: the median
/// slope of the map over their flank cells (between 20 % and 80 % of the
/// groove's depth, central differences in mm) gives the half angle
/// atan(1 / slope). `None` below 8 such cells.
fn flank_angle(
    ids: &[usize],
    groups: &[Group],
    comp: &[u32],
    rho: &[f32],
    mantle: f64,
    (nu, nphi): (usize, usize),
    (du, arc): (f64, f64),
) -> Option<f64> {
    let mut slopes = Vec::new();
    for i in 1..nu.saturating_sub(1) {
        for j in 0..nphi {
            let k = i * nphi + j;
            let c = comp[k];
            if c == u32::MAX || !ids.contains(&(c as usize)) {
                continue;
            }
            let deep = mantle - groups[c as usize].deep;
            let d = mantle - rho[k] as f64;
            if deep <= 0.0 || d < 0.2 * deep || d > 0.8 * deep {
                continue;
            }
            let at = |i: usize, j: usize| rho[i * nphi + j] as f64;
            let (n, s) = ((j + 1) % nphi, (j + nphi - 1) % nphi);
            if [at(i + 1, j), at(i - 1, j), at(i, n), at(i, s)].iter().any(|r| *r <= 0.0) {
                continue;
            }
            let gu = (at(i + 1, j) - at(i - 1, j)) / (2.0 * du);
            let gv = (at(i, n) - at(i, s)) / (2.0 * arc);
            slopes.push(gu.plane_len(gv));
        }
    }
    if slopes.len() < 8 {
        return None;
    }
    let mid = slopes.len() / 2;
    let s = *slopes.select_nth_unstable_by(mid, f64::total_cmp).1;
    (s > 1e-6).then(|| 2.0 * (1.0 / s).atan().to_degrees())
}

/// The traced rings simplified within `tol` (in the plane `metric` maps
/// to); a ring that comes to cross itself or another is simplified again
/// within half as much, down to [`SIMPLIFY_MM`], then kept as traced (the
/// contours of one field do not cross). Where a ring meets the seam
/// (`on_seam`) its points stay: both sides must meet there.
fn simplified(
    raw: &[Vec<(f64, f64)>],
    tol: f64,
    metric: impl Fn((f64, f64)) -> (f64, f64) + Copy,
    on_seam: impl Fn((f64, f64)) -> bool + Copy,
) -> Vec<Vec<(f64, f64)>> {
    let mut tols = vec![tol; raw.len()];
    let mut rings: Vec<Vec<(f64, f64)>> = raw.iter().map(|r| simplify(r, tol, metric, on_seam)).collect();
    loop {
        let bad = crossing(&rings);
        if bad.is_empty() {
            return rings;
        }
        for i in bad {
            tols[i] = if tols[i] > 2.0 * SIMPLIFY_MM { 0.5 * tols[i] } else { 0.0 };
            rings[i] = if tols[i] > 0.0 { simplify(&raw[i], tols[i], metric, on_seam) } else { raw[i].clone() };
        }
    }
}

/// Indices of the rings with an edge that crosses another edge (of the
/// same ring or another; touching ends do not count).
fn crossing(rings: &[Vec<(f64, f64)>]) -> Vec<usize> {
    type Seg = (usize, usize, (f64, f64), (f64, f64));
    let segs: Vec<Seg> = rings
        .iter()
        .enumerate()
        .flat_map(|(ri, r)| (0..r.len()).map(move |k| (ri, k, r[k], r[(k + 1) % r.len()])))
        .collect();
    // Edges into cells of the mean edge length (grid units).
    let cell = (segs.iter().map(|s| (s.3.0 - s.2.0).abs().max((s.3.1 - s.2.1).abs())).sum::<f64>() / segs.len().max(1) as f64).max(1.0);
    let key = |x: f64| (x / cell).floor() as i64;
    let mut grid: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (n, s) in segs.iter().enumerate() {
        for a in key(s.2.0.min(s.3.0))..=key(s.2.0.max(s.3.0)) {
            for b in key(s.2.1.min(s.3.1))..=key(s.2.1.max(s.3.1)) {
                grid.entry((a, b)).or_default().push(n);
            }
        }
    }
    let orient = |p: (f64, f64), q: (f64, f64), r: (f64, f64)| (q.0 - p.0) * (r.1 - p.1) - (q.1 - p.1) * (r.0 - p.0);
    let mut bad = std::collections::BTreeSet::new();
    for list in grid.values() {
        for (x, &a) in list.iter().enumerate() {
            for &b in &list[x + 1..] {
                let (s, t) = (segs[a], segs[b]);
                if s.0 == t.0 {
                    let n = rings[s.0].len();
                    if s.1.abs_diff(t.1) <= 1 || s.1.abs_diff(t.1) == n - 1 {
                        continue;
                    }
                }
                if orient(s.2, s.3, t.2) * orient(s.2, s.3, t.3) < 0.0 && orient(t.2, t.3, s.2) * orient(t.2, t.3, s.3) < 0.0 {
                    bad.insert(s.0);
                    bad.insert(t.0);
                }
            }
        }
    }
    bad.into_iter().collect()
}

fn simplify(
    ring: &[(f64, f64)],
    tol: f64,
    metric: impl Fn((f64, f64)) -> (f64, f64),
    on_seam: impl Fn((f64, f64)) -> bool,
) -> Vec<(f64, f64)> {
    if ring.len() < 4 {
        return ring.to_vec();
    }
    let m: Vec<(f64, f64)> = ring.iter().map(|p| metric(*p)).collect();
    // Split at the point farthest from the first.
    let far = (1..m.len()).max_by(|&a, &b| dist2(m[0], m[a]).total_cmp(&dist2(m[0], m[b]))).unwrap_or(1);
    let mut keep = vec![false; m.len()];
    keep[0] = true;
    keep[far] = true;
    let mut ext: Vec<(f64, f64)> = m.clone();
    ext.push(m[0]);
    // Ends of the stretches along the seam.
    let n = ring.len();
    for k in 0..n {
        if on_seam(ring[k]) && !(on_seam(ring[(k + 1) % n]) && on_seam(ring[(k + n - 1) % n])) {
            keep[k] = true;
        }
    }
    let ends: Vec<usize> = (0..n).filter(|&k| keep[k]).chain([n]).collect();
    let mut stack: Vec<(usize, usize)> = ends.windows(2).map(|w| (w[0], w[1])).collect();
    while let Some((a, b)) = stack.pop() {
        if b <= a + 1 {
            continue;
        }
        let (pa, pb) = (ext[a], ext[b]);
        let (k, d) = (a + 1..b).map(|k| (k, polygon::segment_distance(pa, pb, ext[k]))).max_by(|x, y| x.1.total_cmp(&y.1)).unwrap_or((a, 0.0));
        if d > tol {
            keep[k] = true;
            stack.push((a, k));
            stack.push((k, b));
        }
    }
    ring.iter().zip(keep).filter(|(_, k)| *k).map(|(p, _)| *p).collect()
}

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    (a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::wrap::WrapAxis;
    use glam::DVec3;

    fn grooves(map: &RadialMap, mesh_step: f64) -> Option<(f64, Vec<Grooves>)> {
        read(map, mesh_step).map(|r| (r.mantle, r.grooves))
    }

    /// 2026-12-27: letters are what their cutter leaves, a dome sunk into
    /// the mantle and one standing in a flat recess are not; a chamfer at
    /// the end is no lettering.
    #[test]
    fn a_relief_sunk_into_the_mantle_is_no_plain_lettering() {
        let letters = |x: f64, s: f64| {
            let flat = (5.0..=15.0).contains(&x) && (-5.0..=5.0).contains(&s);
            // Its ends as the V-bit leaves them.
            let v = (1.0 - (((x - 27.0).abs() - 4.0).max(0.0).powi(2) + (s - 10.0).powi(2)).sqrt()).max(0.0);
            if flat { 1.0 } else { v }
        };
        let of = |d: &dyn Fn(f64, f64) -> f64| read(&RadialMap::from_triangles(&bar(40.0, d), &axis(), 0.1).unwrap(), 0.1).unwrap();
        let r = of(&letters);
        assert!(r.grooves.len() == 2 && r.grooves.iter().all(|g| g.plain()), "{:?}", r.grooves);
        assert!(r.others.is_empty(), "{:?}", r.others);
        let from = |x: f64, s: f64| ((x - 20.0).powi(2) + s * s).sqrt();
        let bowl = of(&|x, s| (1.5 * (1.0 - (from(x, s) / 8.0).powi(2))).max(0.0));
        assert!(bowl.grooves.len() == 1 && !bowl.grooves[0].plain(), "{:?}", bowl.grooves);
        let dome = of(&|x, s| if from(x, s) < 8.0 { 1.5 - (1.0 - (from(x, s) / 5.0).powi(2)).max(0.0) } else { 0.0 });
        assert!(dome.grooves.len() == 1 && !dome.grooves[0].plain(), "{:?}", dome.grooves);
        let end = of(&|x, s| letters(x, s).max(x - 39.0));
        assert!(end.grooves.iter().all(|g| g.plain()) && end.others.len() == 1 && end.others[0].0 > 38.5, "{:?}", end.others);
    }

    fn area(r: &[(f64, f64)], scale: f64) -> f64 {
        let n = r.len();
        (0..n).map(|i| r[i].0 * r[(i + 1) % n].1 * scale - r[(i + 1) % n].0 * r[i].1 * scale).sum::<f64>() * 0.5
    }

    /// A bar along X about the origin, radius 10 less `depth(x, s)` (s the
    /// arc length at radius 10, −π·10 … π·10), on a fine grid, ends closed.
    fn bar(len: f64, depth: impl Fn(f64, f64) -> f64) -> Vec<[DVec3; 3]> {
        let (r0, ns, nx) = (10.0, 1000usize, (len / 0.1) as usize + 1);
        let at = |i: usize, j: usize| {
            let th = TAU * (i % ns) as f64 / ns as f64;
            let x = len * j as f64 / (nx - 1) as f64;
            let s = (th + std::f64::consts::PI).rem_euclid(TAU) - std::f64::consts::PI;
            let r = r0 - depth(x, s * r0);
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

    fn axis() -> WrapAxis {
        WrapAxis { point: DVec3::ZERO, dir: DVec3::X, e1: DVec3::Y, e2: DVec3::Z, up: DVec3::Z }
    }

    /// 2026-12-20: a square "O" with a square hole, walls radial, across
    /// the seam at φ = 0, and a V-stroke beside it: two kinds of grooves,
    /// outlines where they were cut, holes clockwise.
    #[test]
    fn lettering_in_a_bar_mesh_is_read_from_its_map() {
        let depth = |x: f64, s: f64| {
            // "O": u 5…15, s −5…5, hole u 8…12, s −2…2, 1 deep, flat.
            let o = (5.0..=15.0).contains(&x) && (-5.0..=5.0).contains(&s) && !((8.0..=12.0).contains(&x) && (-2.0..=2.0).contains(&s));
            // V-stroke along u 22…32 at s = 10, 90°: 1 deep, 2 wide.
            let v = if (22.0..=32.0).contains(&x) { (1.0 - (s - 10.0).abs()).max(0.0) } else { 0.0 };
            if o { 1.0 } else { v }
        };
        let tris = bar(40.0, depth);
        let map = RadialMap::from_triangles(&tris, &axis(), 0.1).unwrap();
        let (mantle, got) = grooves(&map, 0.0).expect("a bar");
        assert!((mantle - 10.0).abs() < 0.02, "mantle {mantle}");
        assert_eq!(got.len(), 2, "{got:?}");
        let flat = got.iter().find(|g| !g.flanks).expect("radial walls");
        let v = got.iter().find(|g| g.flanks).expect("V-flanks");
        assert_eq!((flat.count, v.count), (1, 1));
        // The V's flanks enclose 90° (1 deep on 1 aside).
        let deg = v.flank_deg.expect("flank angle");
        assert!((deg - 90.0).abs() < 5.0, "flanks {deg}°");
        assert_eq!(flat.flank_deg, None);
        assert!((flat.floor - 9.0).abs() < 0.05, "floor {}", flat.floor);
        assert!((v.floor - 9.0).abs() < 0.1, "V floor {}", v.floor);
        // The "O": an outer ring of 10 × 10 counter-clockwise, a hole of
        // 4 × 4 clockwise, in (u, arc at the mantle).
        let mut areas: Vec<f64> = flat.rings.iter().map(|r| area(r, mantle)).collect();
        areas.sort_by(|a, b| a.total_cmp(b));
        assert_eq!(areas.len(), 2, "{areas:?}");
        assert!((areas[0] + 16.0).abs() < 1.5, "hole {areas:?}");
        assert!((areas[1] - 100.0).abs() < 3.0, "outer {areas:?}");
        // Across the seam: the outer ring spans s −5…5 unrolled, not 2π.
        let outer = flat.rings.iter().max_by(|a, b| area(a, 1.0).total_cmp(&area(b, 1.0))).unwrap();
        let (lo, hi) = outer.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.1), a.1.max(p.1)));
        assert!(((hi - lo) * mantle - 10.0).abs() < 0.5, "arc {}", (hi - lo) * mantle);
        // The stroke: 10 long, 2 wide less the outline a little below the
        // mantle; its middle at s = 10.
        assert_eq!(v.rings.len(), 1);
        let a = area(&v.rings[0], mantle);
        assert!(a > 17.0 && a < 20.5, "stroke area {a}");
        let (ulo, uhi) = v.rings[0].iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
        assert!((ulo - 22.0).abs() < 0.2 && (uhi - 32.0).abs() < 0.2, "u {ulo}…{uhi}");
        let mid = v.rings[0].iter().map(|p| p.1.rem_euclid(TAU)).sum::<f64>() / v.rings[0].len() as f64 * mantle;
        assert!((mid - 10.0).abs() < 0.3, "middle at s {mid}");
    }

    /// A plain bar has no grooves; a free form (a cone) is no bar.
    /// 2026-12-21: a V line all round with a stroke standing on it (a
    /// ground line and a house) and a stroke apart: cut open along one
    /// seam, both ends of it alike, nothing left out.
    #[test]
    fn a_groove_all_round_is_cut_open_at_a_seam() {
        let v = |d: f64| (0.5 - d.abs()).max(0.0);
        let depth = |x: f64, s: f64| {
            let line = v(x - 10.0);
            let house = if (10.0..=18.0).contains(&x) { v(s - 3.0) } else { 0.0 };
            let apart = if (22.0..=28.0).contains(&x) { v(s + 8.0) } else { 0.0 };
            line.max(house).max(apart)
        };
        let map = RadialMap::from_triangles(&bar(40.0, depth), &axis(), 0.1).unwrap();
        let (mantle, got) = grooves(&map, 0.0).unwrap();
        assert_eq!(got.len(), 1, "{got:?}");
        let g = &got[0];
        assert!(g.full_round && g.flanks && g.count == 2, "{g:?}");
        let total: f64 = g.rings.iter().map(|r| area(r, mantle)).sum();
        // Line 1 × 20π, house 7.5 × 1, stroke 6 × 1, each a little
        // narrower (the outline is taken just below the mantle).
        let want = 20.0 * std::f64::consts::PI + 7.5 + 6.0;
        assert!(total < want && total > 0.85 * want, "{total} vs {want}");
        assert_eq!(g.rings.len(), 2, "the line with its house, the stroke");
        let top = |a: f64, b: f64| g.rings.iter().flatten().filter(|p| (a..b).contains(&p.0)).map(|p| p.0).fold(0.0, f64::max);
        assert!(top(0.0, 20.0) > 17.3 && top(20.0, 40.0) > 27.3);
        let (lo, hi) = g.rings.iter().flatten().fold((f64::MAX, f64::MIN), |a, p| (a.0.min(p.1), a.1.max(p.1)));
        assert!((hi - lo - TAU).abs() < 1e-6, "{lo} {hi}");
        let at = |phi: f64| {
            let mut us: Vec<f64> = g.rings.iter().flatten().filter(|p| (p.1 - phi).abs() < 1e-6).map(|p| p.0).collect();
            us.sort_by(f64::total_cmp);
            us
        };
        let (a, b) = (at(lo), at(hi));
        assert!(a.len() == 2 && b.len() == 2 && a.iter().zip(&b).all(|(x, y)| (x - y).abs() < 1e-6), "{a:?} {b:?}");
    }

    /// A ring simplified across a small one beside it comes back as
    /// traced where it would cross it; alone it is simplified.
    #[test]
    fn simplified_rings_do_not_cross() {
        let a = vec![(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (6.0, 10.0), (5.0, 9.4), (4.0, 10.0), (0.0, 10.0)];
        let b = vec![(4.5, 9.75), (5.5, 9.75), (5.5, 12.0), (4.5, 12.0)];
        assert!(crossing(&[a.clone(), b.clone()]).is_empty());
        let alone = simplified(&[a.clone()], 0.7, |p| p, |_| false);
        assert_eq!(alone[0].len(), 4, "{:?}", alone[0]);
        let both = simplified(&[a, b], 0.7, |p| p, |_| false);
        assert!(crossing(&both).is_empty(), "{both:?}");
        assert!(both[0].contains(&(5.0, 9.4)), "{:?}", both[0]);
        assert_eq!(both[1].len(), 4);
    }

    #[test]
    fn a_plain_bar_has_no_grooves_and_a_cone_is_no_bar() {
        let map = RadialMap::from_triangles(&bar(20.0, |_, _| 0.0), &axis(), 0.1).unwrap();
        let (_, got) = grooves(&map, 0.0).unwrap();
        assert!(got.is_empty(), "{got:?}");
        let cone = bar(20.0, |x, _| 0.3 * x);
        let map = RadialMap::from_triangles(&cone, &axis(), 0.1).unwrap();
        assert!(grooves(&map, 0.0).is_none());
    }
}

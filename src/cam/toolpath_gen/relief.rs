//! 3D finishing of a relief (accepted 2026-12-14): parallel rows over the
//! height map of its mesh, the cutter dropped onto it at every sample — a
//! ball, bull nose or flat end mill along the frame's X, rows `stepover`
//! apart. Where nothing of the part is under the cutter a row breaks; each
//! piece is entered by a short ramp along the row (1:4.2, never below the
//! surface); rows run back and forth, the step to the next row stays down
//! (over what stands between), the safe height only for far jumps.

use super::{PathBuilder, ToolpathGenError};
use crate::cam::threed_finishing::top_map::TopMap;
use crate::cam::toolpath::{MotionType, MoveRole};
use crate::cam::toolpath_job::ToolpathJobSpec;
use glam::DVec3;

/// Distance between samples along a row [mm] (at least the map's cell).
const SAMPLE_MM: f64 = 0.4;
/// Run of a finishing ramp per mm of descent (flatter than the guard's 1:4).
const ENTRY_RUN_PER_DEPTH: f64 = 4.2;
/// A ramp entry begins this far above the material left there [mm].
const RAMP_CLEAR_MM: f64 = 0.2;
/// A piece whose ramp begins at most this far away is reached over what
/// stands between, not over the safe height [mm].
const LOCAL_LINK_MM: f64 = 30.0;
/// Longest entry ramp [mm].
const MAX_RAMP_MM: f64 = 150.0;
/// Points on a straight stretch closer than this to it are left out [mm].
const SIMPLIFY_MM: f64 = 0.005;

pub(crate) fn finish(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&crate::cam::heightfield::HeightField>,
) -> Result<(), ToolpathGenError> {
    let tris = job.relief.as_ref().ok_or(ToolpathGenError::InvalidGeometry)?;
    let frame = b.frame;
    let local: Vec<[DVec3; 3]> = tris.iter().map(|t| t.map(|p| frame.local(p))).collect();
    let map = TopMap::from_triangles(&local).ok_or(ToolpathGenError::EmptyPath)?;
    let r = super::tool_radius(job);
    let rc = match job.tool.kind {
        crate::cam::tool::ToolKind::BallMill => r,
        _ => job.tool.corner_radius.clamp(0.0, r),
    };
    let allow = job.floor_allowance.max(0.0);
    let so = job.stepover.max(0.05);
    let (mx0, my0, mx1, my1, cell) = map.extent();
    let dx = SAMPLE_MM.max(cell);
    // Within the mesh's extent: beyond its edge the cutter would roll over
    // it into the stock beside the part (the relief's box is the part).
    let (x0, x1) = (mx0, mx1);
    let nxs = ((x1 - x0) / dx).ceil() as usize + 1;
    let nrows = ((my1 - my0) / so).ceil() as usize + 1;
    let ys: Vec<f64> = (0..nrows).map(|k| (my0 + k as f64 * so).min(my1)).collect();
    // Never below the relief's lowest point: what lies under it is the
    // base the roughing left standing, not part to uncover (a ball beside
    // the outer edge would drop by its radius into it).
    let floor = local.iter().flatten().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let drop = |x: f64, y: f64| map.drop_cutter(x, y, r, rc).map(|z| z.max(floor) + allow);

    // Rows in parallel: tip heights per sample.
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).max(1);
    let mut rows: Vec<Vec<Option<f64>>> = vec![Vec::new(); nrows];
    std::thread::scope(|s| {
        for (ci, chunk) in rows.chunks_mut(nrows.div_ceil(threads).max(1)).enumerate() {
            let base = ci * nrows.div_ceil(threads).max(1);
            let ys = &ys;
            let drop = &drop;
            s.spawn(move || {
                for (k, row) in chunk.iter_mut().enumerate() {
                    let y = ys[base + k];
                    *row = (0..nxs).map(|i| drop(x0 + i as f64 * dx, y)).collect();
                }
            });
        }
    });

    let top = map.top().ok_or(ToolpathGenError::EmptyPath)? + allow;
    let safe = super::strategies::retract_z_with_stock(job, top.max(super::stock_overhang_local(job, &frame)));
    // Ramps onto a row through the allowance: as steep as an entry may be
    // (the rows themselves run steeper over the relief than a tool's ramp
    // angle; at 2° each step to the next row rode some 15 mm above it).
    let slope = (1.0 / ENTRY_RUN_PER_DEPTH).max(crate::cam::entry_calc::effective_entry_slope(job.entry.slope, &job.tool).0);
    // Highest material left under the cutter at a local point (the rest the
    // paths before left; without it the stock top).
    let stock_top = super::stock_overhang_local(job, &frame);
    let material = |x: f64, y: f64| material_under(rest, &frame, stock_top, r, x, y);
    let mut last: Option<DVec3> = None;
    let mut any = false;
    for (k, row) in rows.iter().enumerate() {
        let y = ys[k];
        let forward = k % 2 == 0;
        let order: Vec<usize> = if forward { (0..nxs).collect() } else { (0..nxs).rev().collect() };
        // Pieces of the row with part under the cutter.
        let mut pieces: Vec<Vec<DVec3>> = Vec::new();
        let mut cur: Vec<DVec3> = Vec::new();
        for &i in &order {
            match row[i] {
                Some(z) => cur.push(DVec3::new(x0 + i as f64 * dx, y, z)),
                None if !cur.is_empty() => pieces.push(std::mem::take(&mut cur)),
                None => {}
            }
        }
        if !cur.is_empty() {
            pieces.push(cur);
        }
        for piece in pieces {
            let piece = simplify(&steady_descents(piece), SIMPLIFY_MM);
            let start = piece[0];
            let dir = if forward { 1.0 } else { -1.0 };
            match last {
                // Short step on the part to the next row: feed over it.
                // Short step on the part to the next row where nothing is
                // left to cut (else it would step down into the allowance
                // steeper than an entry may): feed over it.
                Some(p)
                    if (start - p).truncate().length() <= 3.0 * so
                        && material(start.x, start.y) <= start.z.max(p.z) + 0.02 =>
                {
                    let n = (((start - p).truncate().length()) / dx).ceil().max(1.0) as usize;
                    for s in 1..n {
                        let q = p.lerp(start, s as f64 / n as f64);
                        let z = drop(q.x, q.y).map_or(q.z, |z| z.max(q.z));
                        b.feed_local(DVec3::new(q.x, q.y, z));
                    }
                }
                _ => {
                    // Ramp along the row onto the start, from behind it:
                    // long enough that it begins above the material left
                    // there, never below the surface.
                    // Its top above all the material along it: no point
                    // of it lies deeper in material than a quarter of its
                    // run from the top (the guard's 1:4).
                    let mut ramp: Vec<DVec3> = vec![start];
                    let mut d = 0.0;
                    let mut stands = material(start.x, start.y);
                    loop {
                        d += dx;
                        let x = start.x - dir * d;
                        let z = start.z + slope * d;
                        let q = DVec3::new(x, y, drop(x, y).map_or(z, |h| h.max(z)));
                        ramp.push(q);
                        stands = stands.max(material(x, y));
                        if q.z >= stands + RAMP_CLEAR_MM || d > MAX_RAMP_MM {
                            break;
                        }
                    }
                    ramp.reverse();
                    let r0 = ramp[0];
                    match last {
                        // Close by (the next row): over at the height of what
                        // stands between, not up to the safe height.
                        Some(p) if (r0 - p).truncate().length() <= LOCAL_LINK_MM => {
                            let n = (((r0 - p).truncate().length()) / dx).ceil().max(1.0) as usize;
                            let mut h = p.z.max(r0.z);
                            for s in 0..=n {
                                let q = p.lerp(r0, s as f64 / n as f64);
                                let top = material(q.x, q.y).max(drop(q.x, q.y).unwrap_or(f64::NEG_INFINITY));
                                h = h.max(top + RAMP_CLEAR_MM);
                            }
                            let h = h.min(safe);
                            b.feed_local(DVec3::new(p.x, p.y, h));
                            b.feed_local(DVec3::new(r0.x, r0.y, h));
                            b.feed_local(r0);
                        }
                        Some(p) => {
                            b.rapid_local(DVec3::new(p.x, p.y, safe));
                            b.rapid_local(DVec3::new(r0.x, y, safe));
                            b.rapid_local(r0);
                        }
                        None => {
                            b.rapid_local(DVec3::new(r0.x, y, safe));
                            b.rapid_local(r0);
                        }
                    }
                    for q in &ramp[1..ramp.len() - 1] {
                        b.feed_local(*q);
                    }
                }
            }
            // The way onto its first point is the entry, the rest the row.
            b.feed_local(piece[0]);
            for q in &piece[1..] {
                b.push_local_role(*q, MotionType::Feed, MoveRole::Cut);
            }
            any = true;
            last = piece.last().copied();
        }
    }
    if !any {
        return Err(ToolpathGenError::EmptyPath);
    }
    if let Some(p) = last {
        b.rapid_local(DVec3::new(p.x, p.y, safe));
    }
    Ok(())
}

/// Highest material under a cutter of radius `r` at the local point (`x`,
/// `y`): the rest height field's (every cell under the disc), without one the stock top; `-∞` where the field holds nothing.
fn material_under(
    rest: Option<&crate::cam::heightfield::HeightField>,
    frame: &super::CutFrame,
    stock_top: f64,
    r: f64,
    x: f64,
    y: f64,
) -> f64 {
    let Some(hf) = rest else { return stock_top };
    // Every cell of the field under the disc.
    let f0 = hf.world_tip_to_field(frame.world(DVec3::new(x, y, 0.0)));
    let (cx, cy) = hf.cell_size_xy();
    let (nx, ny) = ((r / cx.max(1e-3)).ceil() as i64, (r / cy.max(1e-3)).ceil() as i64);
    let mut top = f64::NEG_INFINITY;
    for j in -ny..=ny {
        for i in -nx..=nx {
            let (ox, oy) = (i as f64 * cx, j as f64 * cy);
            if ox.hypot(oy) > r + 0.5 * cx.max(cy) {
                continue;
            }
            if let Some(t) = hf.sample_z(f0.x + ox, f0.y + oy) {
                top = top.max(frame.local(hf.field_point_to_world(DVec3::new(f0.x + ox, f0.y + oy, t))).z);
            }
        }
    }
    top
}

/// A piece of a row shorter than this is left to the levels below [mm].
const MIN_PIECE_MM: f64 = 0.5;
/// A ramp begins this far above the level cut before [mm].
const RAMP_START_MM: f64 = 0.5;
/// Run of a ramp per mm of depth (flatter than the guard's 1:4).
const RAMP_RUN_PER_DEPTH: f64 = 4.2;
/// Nearest pieces tried for a feed from where the cutter stands.
const LINK_CANDIDATES: usize = 8;
/// Moves over the part keep this far above what may stand there [mm].
const HOP_CLEARANCE_MM: f64 = 1.0;

/// 3D roughing of a relief (2026-12-14): level by level from the stock top
/// (one stepdown apart, intermediate levels on the flanks as in
/// [`super::rough3d`]), rows along the frame's X `stepover` apart. A row is
/// cut where the cutter grown by the allowance stays above the level over
/// the mesh and material stands above it; going down that area only grows,
/// so each level takes at most the slab since the level before. A piece is
/// entered by a ramp on itself (back and forth where it is short), the next
/// piece close by is reached by a feed where its way is free, else over
/// the part at the height that may stand there.
pub(crate) fn rough(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&crate::cam::heightfield::HeightField>,
) -> Result<(), ToolpathGenError> {
    use super::rough3d;
    let tris = job.relief.as_ref().ok_or(ToolpathGenError::InvalidGeometry)?;
    let frame = b.frame;
    let local: Vec<[DVec3; 3]> = tris.iter().map(|t| t.map(|p| frame.local(p))).collect();
    let map = TopMap::from_triangles(&local).ok_or(ToolpathGenError::EmptyPath)?;
    let r = super::tool_radius(job);
    let rc = match job.tool.kind {
        crate::cam::tool::ToolKind::BallMill => r,
        _ => job.tool.corner_radius.clamp(0.0, r),
    };
    let a = rough3d::allowance(job);
    let so = job.stepover.max(0.05);
    let sd = super::stepdown(job).max(0.2);
    let stock = job.stock_aabb.ok_or_else(|| ToolpathGenError::InvalidContour(t!("rough3d.no_stock").into()))?;
    let fb = job.feature.bounds.ok_or(ToolpathGenError::InvalidGeometry)?;
    // Tool centres over the relief, a radius beyond its outline, and at
    // most a radius beside the stock (a relief close to its edge is cleared
    // from outside) — local box of the world corners.
    let (wx0, wy0) = ((stock.min.x - r).max(fb.min.x - r), (stock.min.y - r).max(fb.min.y - r));
    let (wx1, wy1) = ((stock.max.x + r).min(fb.max.x + r), (stock.max.y + r).min(fb.max.y + r));
    if wx1 - wx0 < 1e-3 || wy1 - wy0 < 1e-3 {
        return Err(ToolpathGenError::EmptyPath);
    }
    let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for (x, y) in [(wx0, wy0), (wx1, wy0), (wx0, wy1), (wx1, wy1)] {
        let q = frame.local(DVec3::new(x, y, fb.min.z));
        (x0, y0, x1, y1) = (x0.min(q.x), y0.min(q.y), x1.max(q.x), y1.max(q.y));
    }
    let floor = frame.local(DVec3::new(fb.min.x, fb.min.y, fb.min.z.max(stock.min.z))).z;
    let top = super::stock_overhang_local(job, &frame);
    if top <= floor + a + 1e-3 {
        return Err(ToolpathGenError::EmptyPath);
    }
    let lv = rough3d::levels(top - floor, a, sd, &[]);
    let lf = rough3d::with_intermediate(&lv, (sd * rough3d::STEP_LEVEL_SHARE).max(rough3d::MIN_STEP_LEVEL_MM));

    let (_, _, _, _, cell) = map.extent();
    let dx = SAMPLE_MM.max(cell);
    let nxs = ((x1 - x0) / dx).ceil() as usize + 1;
    let nrows = ((y1 - y0) / so).ceil() as usize + 1;
    let xs: Vec<f64> = (0..nxs).map(|i| (x0 + i as f64 * dx).min(x1)).collect();
    let ys: Vec<f64> = (0..nrows).map(|k| (y0 + k as f64 * so).min(y1)).collect();
    // Lowest tip height of the cutter grown by the allowance, the allowance
    // added back; -∞ beside the relief. `pad`: wider by as much as the disc
    // swept between two samples `d` apart reaches beyond both (the sagitta).
    let sweep_pad = |d: f64| {
        let ra = r + a;
        ra * ((1.0 + (0.5 * d / ra).powi(2)).sqrt() - 1.0) + 0.01
    };
    let lowest = |x: f64, y: f64, pad: f64| map.drop_cutter(x, y, r + a + pad, rc + a).map_or(f64::NEG_INFINITY, |z| z + a);
    let pad = sweep_pad(dx);
    let stock_top = top;
    // Local XY box of the stock: a cutter beside it has no material.
    let (mut sx0, mut sy0, mut sx1, mut sy1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for (x, y) in [(stock.min.x, stock.min.y), (stock.max.x, stock.min.y), (stock.min.x, stock.max.y), (stock.max.x, stock.max.y)] {
        let q = frame.local(DVec3::new(x, y, stock.min.z));
        (sx0, sy0, sx1, sy1) = (sx0.min(q.x), sy0.min(q.y), sx1.max(q.x), sy1.max(q.y));
    }
    let on_stock = move |x: f64, y: f64| (x - x.clamp(sx0, sx1)).hypot(y - y.clamp(sy0, sy1)) < r;
    let (lowest, pad) = (&lowest, pad);
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).max(1);
    let per = nrows.div_ceil(threads).max(1);
    // Per row and sample: lowest tip, material top.
    let mut grid: Vec<Vec<(f64, f64)>> = vec![Vec::new(); nrows];
    std::thread::scope(|s| {
        for (ci, chunk) in grid.chunks_mut(per).enumerate() {
            let (xs, ys, frame) = (&xs, &ys, &frame);
            s.spawn(move || {
                for (k, row) in chunk.iter_mut().enumerate() {
                    let y = ys[ci * per + k];
                    *row = xs
                        .iter()
                        .map(|&x| {
                            let m = if on_stock(x, y) { material_under(rest, frame, stock_top, r, x, y) } else { f64::NEG_INFINITY };
                            (lowest(x, y, pad), m)
                        })
                        .collect();
                }
            });
        }
    });

    let safe = super::strategies::retract_z_with_stock(job, top.max(map.top().unwrap_or(top) + a));
    let slope = crate::cam::entry_calc::effective_entry_slope(job.entry.slope, &job.tool).0.max(0.02);
    // Per row and sample: the height the cutter there last cut to (at first
    // the material). Nothing under its disc there stands higher.
    let mut done: Vec<Vec<f64>> = grid.iter().map(|row| row.iter().map(|c| c.1).collect()).collect();
    // Highest that may stand under the cutter moved from p to q: what the
    // samples within reach of the way last cut to, the part with its
    // allowance under them.
    // Highest that the samples within `reach` of the way p → q last cut to,
    // with `at`: only those where the cutter may stand at that level; without,
    // the part (with its allowance) under them too.
    let stands_near = |done: &Vec<Vec<f64>>, p: DVec3, q: DVec3, reach: f64, at: Option<f64>| -> f64 {
        let (lx, hx) = (p.x.min(q.x) - reach, p.x.max(q.x) + reach);
        let (ly, hy) = (p.y.min(q.y) - reach, p.y.max(q.y) + reach);
        let i0 = (((lx - x0) / dx).floor().max(0.0)) as usize;
        let i1 = ((((hx - x0) / dx).ceil()).max(0.0) as usize).min(nxs - 1);
        let k0 = (((ly - y0) / so).floor().max(0.0)) as usize;
        let k1 = ((((hy - y0) / so).ceil()).max(0.0) as usize).min(nrows - 1);
        let (d, l2) = (q.truncate() - p.truncate(), (q.truncate() - p.truncate()).length_squared());
        let mut h = f64::NEG_INFINITY;
        for k in k0..=k1 {
            for i in i0..=i1 {
                let c = glam::DVec2::new(xs[i], ys[k]);
                let t = if l2 > 1e-18 { ((c - p.truncate()).dot(d) / l2).clamp(0.0, 1.0) } else { 0.0 };
                if (p.truncate() + d * t - c).length() > reach {
                    continue;
                }
                match at {
                    Some(z) if grid[k][i].0 > z + 1e-9 => {}
                    Some(_) => h = h.max(done[k][i]),
                    None => h = h.max(done[k][i]).max(grid[k][i].0),
                }
            }
        }
        h
    };
    let stands = |done: &Vec<Vec<f64>>, p: DVec3, q: DVec3| -> f64 { stands_near(done, p, q, r + dx.max(so), None) };
    // Material on a feed from p to q at level `z`: what the samples within a
    // radius of the way, where the cutter may stand at `z`, last cut to (the
    // part beside the way is `way_free`'s; a sample at the part stood for
    // its slope and refused nearly every feed along it).
    let material_on = |done: &Vec<Vec<f64>>, p: DVec3, q: DVec3, z: f64| -> f64 { stands_near(done, p, q, r, Some(z)) };
    // Free for the cutter at level z all along p → q (samples dx apart).
    let way_free = |p: DVec3, q: DVec3, z: f64| {
        let n = (((q - p).truncate().length()) / dx).ceil().max(1.0) as usize;
        (0..=n).all(|i| {
            let m = p.lerp(q, i as f64 / n as f64);
            lowest(m.x, m.y, pad) <= z + 1e-9
        })
    };

    let mut last: Option<DVec3> = None;
    let mut any = false;
    for (j, &(l, main)) in lf.iter().enumerate().skip(1) {
        let z = floor + l;
        // An intermediate level: only where the next level of the stepdown
        // stays off (the flanks' steps).
        let below = if main { None } else { lf[j + 1..].iter().find(|v| v.1).map(|v| floor + v.0) };
        let cut = |c: (f64, f64)| c.0 <= z + 1e-9 && below.is_none_or(|zb| c.0 > zb + 1e-9) && c.1 > z + 0.02;
        // The pieces of this level: per row, the runs of samples it cuts.
        let mut left: Vec<(usize, usize, usize)> = Vec::new();
        for k in 0..nrows {
            let row = &grid[k];
            let takes = |i: usize| cut(row[i]) && done[k][i] > z + 0.02;
            let mut i = 0;
            while i < nxs {
                if !takes(i) {
                    i += 1;
                    continue;
                }
                let s0 = i;
                while i < nxs && takes(i) {
                    i += 1;
                }
                if xs[i - 1] - xs[s0] >= MIN_PIECE_MM {
                    left.push((k, s0, i - 1));
                }
            }
        }
        // A piece cut from one end: its ends at the height it is taken to
        // (at most a stepdown deep, and a ramp at most a quarter of its run:
        // a piece too short for its slab, or a spot left standing, is taken
        // down that far now, the rest at the levels below) and the top of
        // its slab; `None` where nothing is left to take.
        let plan = |done: &Vec<Vec<f64>>, (k, s0, e0): (usize, usize, usize), forward: bool| {
            let (sx, ex) = if forward { (xs[s0], xs[e0]) } else { (xs[e0], xs[s0]) };
            let slab_top = done[k][s0..=e0].iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let zp = z.max(slab_top - sd).max(slab_top - (ex - sx).abs() / RAMP_RUN_PER_DEPTH);
            (zp <= slab_top - 0.05).then(|| (DVec3::new(sx, ys[k], zp), DVec3::new(ex, ys[k], zp), slab_top))
        };
        // Reached from `p` by a feed at its level: the way free of the part
        // and of material deeper than the slab.
        let linked = |done: &Vec<Vec<f64>>, p: DVec3, ps: DVec3, slab_top: f64| {
            (p.z - ps.z).abs() < 1e-9
                && (ps - p).truncate().length() <= LOCAL_LINK_MM
                && way_free(p, ps, ps.z)
                && material_on(done, p, ps, ps.z) <= slab_top.max(ps.z + sd) + 1e-6
        };
        // Nearest first (either end): a region is cleared back and forth
        // before the cutter moves on, not row by row across the whole relief.
        while !left.is_empty() {
            let pick = match last {
                None => Some((0, true)),
                Some(p) => {
                    let mut cand: Vec<(f64, usize, bool)> = left
                        .iter()
                        .enumerate()
                        .flat_map(|(n, &(k, s0, e0))| {
                            let d = |i: usize| (xs[i] - p.x).hypot(ys[k] - p.y);
                            [(d(s0), n, true), (d(e0), n, false)]
                        })
                        .collect();
                    // The nearest few in order (a full sort per piece was
                    // quadratic-log over thousands of pieces a level).
                    let m = LINK_CANDIDATES.min(cand.len());
                    if cand.len() > m {
                        cand.select_nth_unstable_by(m - 1, |a, b| a.0.total_cmp(&b.0));
                        cand.truncate(m);
                    }
                    cand.sort_by(|a, b| a.0.total_cmp(&b.0));
                    cand.iter()
                        .take(LINK_CANDIDATES)
                        .find(|&&(_, n, f)| plan(&done, left[n], f).is_some_and(|(ps, _, st)| linked(&done, p, ps, st)))
                        .or(cand.first())
                        .map(|&(_, n, f)| (n, f))
                }
            };
            let Some((n, forward)) = pick else { break };
            let piece = left.swap_remove(n);
            let (k, s0, e0) = piece;
            let y = ys[k];
            let Some((ps, pe, slab_top)) = plan(&done, piece, forward) else { continue };
            let z = ps.z;
            if last.is_some_and(|p| linked(&done, p, ps, slab_top)) {
                b.feed_local(ps);
            } else {
                // Ramp on the piece, from its start forward and back,
                // reversed: from above what stands there down to the start.
                let span = (pe.x - ps.x).abs();
                let dir = (pe.x - ps.x).signum();
                // Back and forth in whole strokes: the ramp begins at an
                // end of the piece (its run counts from there).
                let mut top_z = slab_top + RAMP_START_MM;
                let need = (top_z - z) / slope;
                if need > span && span > 1e-6 {
                    top_z = z + (need / span).ceil() * span * slope;
                }
                let mut ramp = vec![ps];
                let (mut pos, mut zc, mut fwd) = (0.0_f64, z, true);
                while zc < top_z - 1e-9 {
                    let room = if fwd { span - pos } else { pos };
                    let run = room.min((top_z - zc) / slope);
                    pos += if fwd { run } else { -run };
                    zc += run * slope;
                    ramp.push(DVec3::new(ps.x + dir * pos, y, zc.min(top_z)));
                    if run >= room - 1e-9 {
                        fwd = !fwd;
                    }
                }
                ramp.reverse();
                let r0 = ramp[0];
                match last {
                    Some(p) => {
                        let h = (stands(&done, p, r0) + HOP_CLEARANCE_MM).max(p.z).max(r0.z).min(safe);
                        b.rapid_local(DVec3::new(p.x, p.y, h));
                        b.rapid_local(DVec3::new(r0.x, r0.y, h));
                    }
                    None => b.rapid_local(DVec3::new(r0.x, r0.y, safe)),
                }
                b.rapid_local(r0);
                for q in &ramp[1..] {
                    b.feed_local(*q);
                }
            }
            b.feed_local(pe);
            for v in &mut done[k][s0..=e0] {
                *v = v.min(z);
            }
            any = true;
            last = Some(pe);
        }
    }
    if !any {
        return Err(ToolpathGenError::EmptyPath);
    }
    if let Some(p) = last {
        b.rapid_local(DVec3::new(p.x, p.y, safe));
    }
    Ok(())
}

/// Largest lift of a point so a descent runs on without a step up [mm].
const DESCENT_LIFT_MM: f64 = 0.02;

/// The row in its direction of travel with every rise of at most
/// [`DESCENT_LIFT_MM`] taken out of a descent (the point before it lifted
/// just above the next) and every descent of at most that much levelled
/// (never lowered — at most twice that stays). Sampling noise near a
/// crest broke a descent into pieces, and the engagement guard measures a
/// descent from where its last piece begins: the allowance under a short
/// one counted as a plunge (2026-12-14).
fn steady_descents(mut pts: Vec<DVec3>) -> Vec<DVec3> {
    const STEP: f64 = 1e-4;
    let orig: Vec<f64> = pts.iter().map(|p| p.z).collect();
    for i in (0..pts.len().saturating_sub(1)).rev() {
        let want = pts[i + 1].z + STEP;
        if pts[i].z < want && want - orig[i] <= DESCENT_LIFT_MM {
            pts[i].z = want;
        }
    }
    // A descent of no more than that (noise on a rise, or the lift above):
    // level with its start.
    let mut i = 0;
    while i + 1 < pts.len() {
        if pts[i + 1].z >= pts[i].z {
            i += 1;
            continue;
        }
        let mut j = i + 1;
        while j + 1 < pts.len() && pts[j + 1].z < pts[j].z {
            j += 1;
        }
        if pts[i].z - pts[j].z <= DESCENT_LIFT_MM {
            let top = pts[i].z;
            for p in &mut pts[i + 1..=j] {
                p.z = top;
            }
        }
        i = j;
    }
    pts
}

/// Drops points within `tol` of the straight line between their kept
/// neighbours.
fn simplify(pts: &[DVec3], tol: f64) -> Vec<DVec3> {
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let mut out = vec![pts[0]];
    let mut anchor = 0;
    for i in 1..pts.len() - 1 {
        let (a, c) = (pts[anchor], pts[i + 1]);
        let ab = c - a;
        let len2 = ab.length_squared();
        // Every point since the anchor must stay within tol of anchor → next.
        let ok = (anchor + 1..=i).all(|k| {
            let p = pts[k];
            let t = if len2 > 1e-18 { ((p - a).dot(ab) / len2).clamp(0.0, 1.0) } else { 0.0 };
            (a + ab * t - p).length() <= tol
        });
        if !ok {
            out.push(pts[i]);
            anchor = i;
        }
    }
    out.push(*pts.last().unwrap());
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steady_descents_lift_small_rises_only() {
        // A rise with a dip of 0.004 in it: levelled, no descent left.
        let rise: Vec<DVec3> = [0.5, 0.6, 0.596, 0.7].iter().enumerate().map(|(i, &z)| DVec3::new(i as f64, 0.0, z)).collect();
        let out = steady_descents(rise);
        assert!(out.windows(2).all(|w| w[1].z >= w[0].z), "{out:?}");
        let z = [1.0, 0.9, 0.905, 0.8, 0.9];
        let pts: Vec<DVec3> = z.iter().enumerate().map(|(i, &z)| DVec3::new(i as f64, 0.0, z)).collect();
        let out: Vec<f64> = steady_descents(pts).iter().map(|p| p.z).collect();
        // 0.9 → 0.905 is lifted out; the real rise 0.8 → 0.9 stays.
        assert!(out[1] > out[2] && out[2] > out[3], "{out:?}");
        assert!((out[1] - 0.9).abs() <= DESCENT_LIFT_MM, "{out:?}");
        assert_eq!(out[3], 0.8);
        assert_eq!(out[4], 0.9);
    }

    #[test]
    fn simplify_keeps_corners_and_drops_straight_points() {
        let pts: Vec<DVec3> = (0..=10).map(|i| DVec3::new(i as f64, 0.0, if i <= 5 { 0.0 } else { (i - 5) as f64 })).collect();
        let s = simplify(&pts, 1e-6);
        assert_eq!(s, vec![pts[0], pts[5], pts[10]]);
    }
}

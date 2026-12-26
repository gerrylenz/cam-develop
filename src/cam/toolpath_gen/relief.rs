//! 3D finishing of a relief (accepted 2026-12-14): parallel rows over the
//! height map of its mesh, the cutter dropped onto it at every sample — a
//! ball, bull nose or flat end mill along the frame's X, rows `stepover`
//! apart. Where nothing of the part is under the cutter a row breaks; each
//! piece is entered by ramps on the row itself (1:4.2, never below the
//! surface); rows run back and forth, the step to the next row stays down
//! (over what stands between), the safe height only for far jumps. Where
//! the roughing left more than the finishing may take (a groove its cutters
//! did not reach), the row first goes back and forth there ([`row_legs`]).

use crate::geometry::portable::PlaneLength;
use super::{PathBuilder, ToolpathGenError};
use crate::cam::threed_finishing::top_map::TopMap;
use crate::cam::toolpath::{MotionType, MoveRole};
use crate::cam::toolpath_job::ToolpathJobSpec;
use glam::DVec3;

/// Distance between samples along a row [mm] (at least the map's cell).
const SAMPLE_MM: f64 = 0.4;
/// Run of a finishing ramp per mm of descent (flatter than the guard's 1:4).
const ENTRY_RUN_PER_DEPTH: f64 = 4.2;
/// Feeds onto a row begin this far above the material left there [mm].
const RAMP_CLEAR_MM: f64 = 0.2;
/// A piece whose ramp begins at most this far away is reached over what
/// stands between, not over the safe height [mm].
const LOCAL_LINK_MM: f64 = 30.0;
/// Points on a straight stretch closer than this to it are left out [mm].
const SIMPLIFY_MM: f64 = 0.005;

/// More than this above the relief's lowest point is no ground a roughing
/// left [mm].
const MAX_GROUND_MM: f64 = 1.0;
/// Of the finishing's axial limit the layers of [`row_legs`] take this share
/// (room for the points between the samples).
const LAYER_SHARE: f64 = 0.9;
/// The way back and forth reaches this far beyond the deep material [mm].
const LAYER_PAD_MM: f64 = 3.0;
/// Back and forth in one row at most this often.
const MAX_LAYER_PAIRS: usize = 5000;
/// A row begins on its first sample from above when at most this stands there
/// [mm]; with more it ramps down on the row, back and forth.
const START_LEFT_MM: f64 = 0.01;
/// More samples of layers than this: none (the roughing is missing; the
/// guard says so).
const MAX_LAYER_SAMPLES: f64 = 6.0e6;

/// A row over the part heights `z` (samples `dx` apart) where the tip touches
/// the material at `c`, as legs (sample, height) in alternating directions.
/// Where more than `limit` stands, the row goes back and forth over that
/// stretch, `limit` deeper at most each time and entered into the material
/// with `slope` (so is its first sample wherever something stands there), until the rest is within the limit; then it goes on. No
/// lift: each leg begins where the one before ended.
fn row_legs(z: &[f64], c: &mut [f64], dx: f64, limit: f64, slope: f64) -> Vec<Vec<(usize, f64)>> {
    let n = z.len();
    let pad = (LAYER_PAD_MM / dx).ceil().max(1.0) as usize;
    let deep = |c: &[f64], k: usize| c[k] - z[k] > if k == 0 { START_LEFT_MM } else { limit + 1e-6 };
    let mut pairs = 0;
    let mut legs: Vec<Vec<(usize, f64)>> = Vec::new();
    let mut leg: Vec<(usize, f64)> = Vec::new();
    let mut i = 0;
    while i < n {
        let Some(first) = (i..n).find(|&k| deep(c, k)) else {
            leg.extend((i..n).map(|k| (k, z[k])));
            break;
        };
        let s = first.saturating_sub(pad).max(i);
        let mut last = first;
        while let Some(k) = (last + 1..n.min(last + 2 * pad + 1)).rev().find(|&k| deep(c, k)) {
            last = k;
        }
        let e = (last + pad).min(n - 1);
        // At the final height up to the stretch (its first sample only when
        // that is not deep itself).
        for k in i..=s {
            if !deep(c, k) {
                leg.push((k, z[k]));
                c[k] = z[k];
            }
        }
        if !leg.is_empty() {
            legs.push(std::mem::take(&mut leg));
        }
        // There and back; then what is still deep is looked at anew (the
        // stretch gets shorter from both ends).
        for forward in [true, false] {
            let order: Vec<usize> = if forward { (s..=e).collect() } else { (s..=e).rev().collect() };
            // Depth below the touching height: from 0 at the turn.
            let mut u = 0.0_f64;
            let mut pass = Vec::with_capacity(order.len());
            for (j, &k) in order.iter().enumerate() {
                if j > 0 {
                    u += slope * dx;
                }
                u = u.min(limit).min(c[k] - z[k]).max(0.0);
                c[k] -= u;
                pass.push((k, c[k]));
            }
            legs.push(pass);
        }
        pairs += 1;
        if pairs >= MAX_LAYER_PAIRS {
            // Given up: the guard judges what is left.
            for k in i..n {
                c[k] = z[k];
            }
        }
        i = s;
    }
    if !leg.is_empty() {
        legs.push(leg);
    }
    legs
}

/// 3D-Restschlichten: material lower than this above the tip is none [mm]
/// (the rows of the finishing before stand in ridges of a few hundredths).
const REST_MIN_MM: f64 = 0.1;
/// It goes this far beyond such a place [mm].
const REST_PAD_MM: f64 = 0.8;

/// Takes the samples out of `row` that lie further than [`REST_PAD_MM`] from
/// one with more than [`REST_MIN_MM`] (`over`) above the tip.
fn keep_rest(row: &mut [Option<f64>], over: &[f64], dx: f64) {
    let pad = (REST_PAD_MM / dx).ceil() as usize;
    let mut keep = vec![false; row.len()];
    for i in (0..row.len()).filter(|&i| row[i].is_some() && over[i] > REST_MIN_MM) {
        let end = (i + pad + 1).min(row.len());
        keep[i.saturating_sub(pad)..end].fill(true);
    }
    for (z, _) in row.iter_mut().zip(&keep).filter(|(_, k)| !**k) {
        *z = None;
    }
}

/// The cutter touches the region when it stands on it within this [mm].
const TOUCH_MM: f64 = 0.02;
/// Rows of a region stand no closer than this share of the step-over.
const MIN_ROW_SHARE: f64 = 0.25;

/// Places of the rows from `y0` to `y1`: `so` apart along the surface, so
/// closer together where it falls away sideways. `row`: tip heights at `y`.
fn rows_by_slope(y0: f64, y1: f64, so: f64, row: impl Fn(f64) -> Vec<Option<f64>>) -> Vec<f64> {
    let mut ys = vec![y0];
    let (mut y, mut here) = (y0, row(y0));
    while y < y1 - 1e-9 {
        let mut step = so;
        loop {
            let next = row((y + step).min(y1));
            let dz = here.iter().zip(&next).filter_map(|(a, b)| Some((a.as_ref()? - b.as_ref()?).abs())).fold(0.0, f64::max);
            // The first and the last row lie close to the region's border.
            let border = here.iter().any(Option::is_some) != next.iter().any(Option::is_some);
            if step <= MIN_ROW_SHARE * so + 1e-9 || (!border && step.plane_len(dz) <= so * 1.001) {
                y = (y + step).min(y1);
                here = next;
                break;
            }
            step = (step * 0.85).max(MIN_ROW_SHARE * so);
        }
        ys.push(y);
    }
    ys
}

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
    let (mut mx0, mut my0, mut mx1, mut my1, cell) = map.extent();
    let dx = SAMPLE_MM.max(cell);
    // Only a part of the mesh (a surface of facets on a part): rows where the
    // cutter standing on the whole part touches that surface.
    let region: Option<Vec<[DVec3; 3]>> = job
        .threed_finish
        .as_ref()
        .and_then(|p| p.region_mesh.as_ref())
        .map(|m| m.iter().map(|t| t.map(|p| frame.local(p))).collect());
    if let Some(tris) = &region {
        let (lo, hi) = tris.iter().flatten().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), p| (l.min(*p), h.max(*p)));
        (mx0, my0) = (mx0.max(lo.x - r), my0.max(lo.y - r));
        (mx1, my1) = (mx1.min(hi.x + r), my1.min(hi.y + r));
        if !(mx1 > mx0 && my1 > my0) {
            return Err(ToolpathGenError::EmptyPath);
        }
    }
    let region_map = region.as_ref().map(|t| map.same_cells(t));
    // Within the mesh's extent: beyond its edge the cutter would roll over
    // it into the stock beside the part (the relief's box is the part).
    let (x0, x1) = (mx0, mx1);
    let nxs = ((x1 - x0) / dx).ceil() as usize + 1;
    // Never below the relief's lowest point: what lies under it is the
    // base the roughing left standing, not part to uncover (a ball beside
    // the outer edge would drop by its radius into it).
    let floor = region.as_ref().unwrap_or(&local).iter().flatten().map(|p| p.z).fold(f64::INFINITY, f64::min);
    // Beside the mesh never below the ground the roughing left: the rows
    // dipped to the lowest point at every end along the outline, a hole each
    // (2026-12-16).
    let ground = rest.filter(|_| region.is_none()).map_or(floor, |hf| ground_beside(&map, hf, &frame, floor));
    let drop = |x: f64, y: f64| {
        map.drop_cutter(x, y, r, rc).map(|z| z.max(if map.height(x, y).is_some() { floor } else { ground }) + allow)
    };
    // The tip on a row: with a region only where the cutter touches it, and
    // not rolling over its border to below it.
    let on_row = |x: f64, y: f64| match &region_map {
        None => drop(x, y),
        Some(m) => {
            let z = map.drop_cutter(x, y, r, rc)?;
            let on = m.drop_cutter(x, y, r, rc).is_some_and(|q| q >= z - TOUCH_MM);
            (on && z >= floor - TOUCH_MM).then_some(z + allow)
        }
    };
    let ys: Vec<f64> = if region.is_some() {
        rows_by_slope(my0, my1, so, |y| (0..nxs).step_by(2).map(|i| on_row(x0 + i as f64 * dx, y)).collect())
    } else {
        (0..((my1 - my0) / so).ceil() as usize + 1).map(|k| (my0 + k as f64 * so).min(my1)).collect()
    };
    let nrows = ys.len();

    // Rows in parallel: tip heights per sample.
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).max(1);
    let mut rows: Vec<Vec<Option<f64>>> = vec![Vec::new(); nrows];
    // „Abbrechen“: the rows stop, the run leaves after the scope.
    let stop = crate::cam::cancel::token();
    let stopped = || stop.as_ref().is_some_and(|t| t.load(std::sync::atomic::Ordering::Relaxed));
    std::thread::scope(|s| {
        for (ci, chunk) in rows.chunks_mut(nrows.div_ceil(threads).max(1)).enumerate() {
            let base = ci * nrows.div_ceil(threads).max(1);
            let ys = &ys;
            let on_row = &on_row;
            let stopped = &stopped;
            s.spawn(move || {
                for (k, row) in chunk.iter_mut().enumerate() {
                    if stopped() {
                        break;
                    }
                    let y = ys[base + k];
                    *row = (0..nxs).map(|i| on_row(x0 + i as f64 * dx, y)).collect();
                }
            });
        }
    });
    crate::cam::cancel::check();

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
    // Axial limit of the finishing: what the guard allows, at most Dc.
    let limit = LAYER_SHARE * job.stepdown.min(job.tool.diameter).max(0.05);
    // Per sample what stands above the tip on the row there and half way to
    // its neighbours (the steps between two samples included).
    let profile = crate::cam::heightfield::RemovalProfile::from_tool(&job.tool);
    let strip = crate::cam::engagement_guard::strip_depth_mm(&job.tool);
    let touches_in = |hf: Option<&crate::cam::heightfield::HeightField>, q: DVec3| match hf {
        Some(hf) => {
            let f = hf.world_tip_to_field(frame.world(q));
            crate::cam::engagement_guard::touch_height(hf, f.x, f.y, r, profile).map_or(q.z, |t| q.z + t - f.z)
        }
        None => stock_top,
    };
    let touches = |q: DVec3| touches_in(rest, q);
    let mut over: Vec<Vec<f64>> = match rest {
        Some(_) => rows.iter().map(|r| vec![0.0; r.len()]).collect(),
        None => rows.iter().map(|r| r.iter().map(|z| z.map_or(0.0, |z| stock_top - z)).collect()).collect(),
    };
    if let Some(hf) = rest {
        let sub = (2.0 * dx / hf.cell_size_xy().0.max(1e-3)).ceil().clamp(2.0, 8.0) as usize;
        let per = nrows.div_ceil(threads).max(1);
        std::thread::scope(|s| {
            for (ci, chunk) in over.chunks_mut(per).enumerate() {
                let (rows, ys, frame) = (&rows, &ys, &frame);
                let stopped = &stopped;
                s.spawn(move || {
                    // Material above the tip at a local point.
                    let above = |x: f64, y: f64, z: f64| {
                        let f = hf.world_tip_to_field(frame.world(DVec3::new(x, y, z)));
                        crate::cam::engagement_guard::deep_material(hf, f, r, profile, limit, strip)
                    };
                    for (k, o) in chunk.iter_mut().enumerate() {
                        if stopped() {
                            break;
                        }
                        let (row, y) = (&rows[ci * per + k], ys[ci * per + k]);
                        for i in 0..row.len() {
                            let Some(z) = row[i] else { continue };
                            let x = x0 + i as f64 * dx;
                            o[i] = o[i].max(above(x, y, z));
                            let Some(z1) = row.get(i + 1).copied().flatten() else { continue };
                            for j in 1..sub {
                                let t = j as f64 / sub as f64;
                                let a = above(x + t * dx, y, z + (z1 - z) * t);
                                o[i] = o[i].max(a);
                                o[i + 1] = o[i + 1].max(a);
                            }
                        }
                    }
                });
            }
        });
        crate::cam::cancel::check();
    }
    if job.rest_finish && rest.is_some() {
        for (row, over) in rows.iter_mut().zip(&over) {
            keep_rest(row, over, dx);
        }
    }
    {
        let samples: f64 = over.iter().flatten().filter(|o| **o > limit).map(|o| o / limit).sum();
        if samples > MAX_LAYER_SAMPLES {
            over.iter_mut().flatten().for_each(|o| *o = 0.0);
        }
    }
    // A piece (its tip points, and where the tip touches the material there)
    // with the way onto it; `now`: the material as it is.
    let emit = |b: &mut PathBuilder, last: &mut Option<DVec3>, now: Option<&crate::cam::heightfield::HeightField>, piece: Vec<DVec3>, mut touch: Vec<f64>| {
        let piece = steady_descents(piece);
        let zs: Vec<f64> = piece.iter().map(|p| p.z).collect();
        // It begins where the tip touches what stands there, strips too.
        touch[0] = touch[0].max(touches_in(now, piece[0]));
        // The legs end to end, each simplified on its own (a turn stays).
        let mut way: Vec<DVec3> = Vec::new();
        for leg in row_legs(&zs, &mut touch, dx, limit, slope) {
            let pts: Vec<DVec3> = leg.iter().map(|&(i, z)| piece[i].truncate().extend(z)).collect();
            for q in simplify(&pts, SIMPLIFY_MM) {
                if way.last().is_none_or(|w| w.distance(q) > 1e-9) {
                    way.push(q);
                }
            }
        }
        let piece = way;
        let start = piece[0];
        // Short step on the part to the next row where nothing is left to
        // cut, neither at its end (it would step down into the allowance
        // steeper than an entry may) nor on the way: feed over the part.
        let step = last.filter(|p| (start - *p).truncate().length() <= 3.0 * so).and_then(|p| {
            if material(start.x, start.y) > start.z.max(p.z) + 0.02 {
                return None;
            }
            let n = (((start - p).truncate().length()) / dx).ceil().max(1.0) as usize;
            let way: Vec<DVec3> = (1..n)
                .map(|s| {
                    let q = p.lerp(start, s as f64 / n as f64);
                    DVec3::new(q.x, q.y, drop(q.x, q.y).map_or(q.z, |z| z.max(q.z)))
                })
                .collect();
            way.iter().all(|q| touches(*q) <= q.z + 0.02).then_some(way)
        });
        match step {
            Some(way) => {
                for q in way {
                    b.feed_local(q);
                }
            }
            _ => {
                // Down to the start from above what stands there: it
                // touches the material, the row ramps down by itself.
                let r0 = DVec3::new(start.x, start.y, start.z.max(material(start.x, start.y)) + RAMP_CLEAR_MM);
                match *last {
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
                        b.rapid_local(DVec3::new(r0.x, r0.y, safe));
                        b.rapid_local(r0);
                    }
                    None => {
                        b.rapid_local(DVec3::new(r0.x, r0.y, safe));
                        b.rapid_local(r0);
                    }
                }
            }
        }
        // The way onto its first point is the entry, the rest the row.
        b.feed_local(piece[0]);
        for q in &piece[1..] {
            b.push_local_role(*q, MotionType::Feed, MoveRole::Cut);
        }
        *last = piece.last().copied();
    };
    let mut last: Option<DVec3> = None;
    let mut any = false;
    for (k, row) in rows.iter().enumerate() {
        let y = ys[k];
        let forward = k % 2 == 0;
        let order: Vec<usize> = if forward { (0..nxs).collect() } else { (0..nxs).rev().collect() };
        // Pieces of the row with part under the cutter.
        let mut pieces: Vec<(Vec<DVec3>, Vec<f64>)> = Vec::new();
        let mut cur: (Vec<DVec3>, Vec<f64>) = Default::default();
        for &i in &order {
            match row[i] {
                Some(z) => {
                    cur.0.push(DVec3::new(x0 + i as f64 * dx, y, z));
                    cur.1.push(z + over[k][i].max(0.0));
                }
                None if !cur.0.is_empty() => pieces.push(std::mem::take(&mut cur)),
                None => {}
            }
        }
        if !cur.0.is_empty() {
            pieces.push(cur);
        }
        for (piece, touch) in pieces {
            // A single place at the region's border (the row grazes a corner
            // of a surface turned on the table) with more over it than the
            // limit: no way to go down in layers there. The row gets a
            // run-up on both sides, never below that place nor in the part.
            let (piece, touch) = if region.is_some() && piece.len() == 1 && touch[0] - piece[0].z > limit {
                let at = piece[0];
                let n = (LAYER_PAD_MM / dx).ceil() as i32;
                let run: Vec<DVec3> = (-n..=n)
                    .map(|i| {
                        let x = at.x + i as f64 * dx;
                        DVec3::new(x, at.y, if i == 0 { at.z } else { drop(x, at.y).map_or(at.z, |z| z.max(at.z)) })
                    })
                    .collect();
                let mut touch: Vec<f64> = run.iter().map(|q| touches(*q).max(q.z)).collect();
                // What stands between two samples counts for both.
                for i in 1..run.len() {
                    let mid = run[i - 1].lerp(run[i], 0.5);
                    let over = touches(mid) - mid.z;
                    touch[i - 1] = touch[i - 1].max(run[i - 1].z + over);
                    touch[i] = touch[i].max(run[i].z + over);
                }
                (run, touch)
            } else {
                (piece, touch)
            };
            emit(b, &mut last, rest, piece, touch);
            any = true;
        }
    }
    if let Some(hf) = rest.filter(|_| region.is_none()) {
        let round = Outline { map: &map, r, stepover: so, dx, z: ground + allow, limit, strip, profile, rest_only: job.rest_finish };
        any |= round.cut(b, &mut last, hf, &emit);
    }
    if !any {
        return Err(ToolpathGenError::EmptyPath);
    }
    if let Some(p) = last {
        b.rapid_local(DVec3::new(p.x, p.y, safe));
    }
    Ok(())
}

/// The way round a relief's outline after the rows ([`super::relief_outline`]).
struct Outline<'a> {
    map: &'a TopMap,
    r: f64,
    stepover: f64,
    dx: f64,
    /// Tip height: the ground beside the relief.
    z: f64,
    limit: f64,
    strip: f64,
    profile: crate::cam::heightfield::RemovalProfile,
    rest_only: bool,
}

impl Outline<'_> {
    /// Loops from outside in to the wall, each a strip no wider than the
    /// guard takes for side milling; where more stands, back and forth in
    /// layers as on a row. `before`: the material before this operation.
    /// True when it cut.
    fn cut(
        &self,
        b: &mut PathBuilder,
        last: &mut Option<DVec3>,
        before: &crate::cam::heightfield::HeightField,
        emit: &dyn Fn(&mut PathBuilder, &mut Option<DVec3>, Option<&crate::cam::heightfield::HeightField>, Vec<DVec3>, Vec<f64>),
    ) -> bool {
        use super::relief_outline::OutlineField;
        let frame = b.frame;
        let width = 2.0 * self.r * crate::cam::engagement_guard::STRIP_AE_SHARE * LAYER_SHARE;
        let n = (self.stepover / width).ceil().max(1.0) as usize;
        let Some(field) = OutlineField::new(self.map, self.r + (n + 1) as f64 * width) else { return false };
        let mut hf = before.clone();
        let mut seen = 0;
        let mut any = false;
        for k in (0..=n).rev() {
            // What was cut so far is gone.
            let from = seen.max(1) - 1;
            let done = crate::cam::toolpath::Toolpath::new(crate::scene::object_id::ToolpathId(0), "", b.points[from..].to_vec());
            hf.apply_toolpath_append_with_profile_ex(&done, 1.0, self.r, hf.cell_size_xy().0.max(0.02), self.profile, Some(frame.z));
            seen = b.points.len();
            let above = |q: DVec3| {
                let f = hf.world_tip_to_field(frame.world(q));
                crate::cam::engagement_guard::deep_material(&hf, f, self.r, self.profile, self.limit, self.strip)
            };
            let mut left = field.loops(self.r + k as f64 * width, self.dx);
            while !left.is_empty() {
                // The nearest loop, begun at its nearest point.
                let p = last.map_or(left[0][0], |p| p.truncate());
                let (l, at) = (0..left.len())
                    .flat_map(|l| (0..left[l].len()).map(move |i| (l, i)))
                    .min_by(|a, b| left[a.0][a.1].distance_squared(p).total_cmp(&left[b.0][b.1].distance_squared(p)))
                    .unwrap_or((0, 0));
                let mut ring = left.swap_remove(l);
                ring.rotate_left(at);
                ring.push(ring[0]);
                let pts: Vec<DVec3> = ring.iter().map(|q| q.extend(self.z)).collect();
                let mut over: Vec<f64> = pts.iter().map(|q| above(*q)).collect();
                for i in 1..pts.len() {
                    let m = above(pts[i - 1].lerp(pts[i], 0.5));
                    over[i - 1] = over[i - 1].max(m);
                    over[i] = over[i].max(m);
                }
                if over.iter().all(|o| *o <= REST_MIN_MM) || over.iter().map(|o| o / self.limit).sum::<f64>() > MAX_OUTLINE_SAMPLES {
                    continue;
                }
                let mut z: Vec<Option<f64>> = vec![Some(self.z); pts.len()];
                if self.rest_only {
                    keep_rest(&mut z, &over, self.dx);
                }
                // A piece begins and ends over the stock: beside it there is
                // nothing to cut, and no descent next to its edge.
                let on_stock = |q: &DVec3| {
                    let f = hf.world_tip_to_field(frame.world(*q));
                    crate::cam::engagement_guard::touch_height(&hf, f.x, f.y, self.r, self.profile).is_some()
                };
                let mut i = 0;
                while i < pts.len() {
                    if z[i].is_none() || !on_stock(&pts[i]) {
                        i += 1;
                        continue;
                    }
                    let end = (i..pts.len()).find(|&j| z[j].is_none()).unwrap_or(pts.len());
                    let stop = (i..end).rev().find(|&j| on_stock(&pts[j])).map_or(i, |j| j + 1);
                    if stop - i >= 2 {
                        let touch = over[i..stop].iter().map(|o| self.z + o.max(0.0)).collect();
                        emit(b, last, Some(&hf), pts[i..stop].to_vec(), touch);
                        any = true;
                    }
                    i = end + 1;
                }
            }
        }
        if any {
            b.notes.push(t!("toolpath_gen.relief_outline").into());
        }
        any
    }
}

/// Height of the ground beside the relief as the paths before left it: what
/// most of it has come down to, between the relief's lowest point `floor`
/// and [`MAX_GROUND_MM`] above it; `floor` where there is no ground.
fn ground_beside(map: &TopMap, hf: &crate::cam::heightfield::HeightField, frame: &super::CutFrame, floor: f64) -> f64 {
    let (x0, y0, x1, y1, _) = map.extent();
    let n = 200usize;
    let mut z: Vec<f64> = (0..n * n)
        .filter_map(|k| {
            let (x, y) = (x0 + (x1 - x0) * ((k % n) as f64 + 0.5) / n as f64, y0 + (y1 - y0) * ((k / n) as f64 + 0.5) / n as f64);
            if map.height(x, y).is_some() {
                return None;
            }
            let f = hf.world_tip_to_field(frame.world(DVec3::new(x, y, 0.0)));
            let t = hf.sample_z(f.x, f.y)?;
            Some(frame.local(hf.field_point_to_world(DVec3::new(f.x, f.y, t))).z)
        })
        .collect();
    if z.is_empty() {
        return floor;
    }
    z.sort_by(f64::total_cmp);
    z[z.len() / 10].clamp(floor, floor + MAX_GROUND_MM)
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
            if ox.plane_len(oy) > r + 0.5 * cx.max(cy) {
                continue;
            }
            if let Some(t) = hf.sample_z(f0.x + ox, f0.y + oy) {
                top = top.max(frame.local(hf.field_point_to_world(DVec3::new(f0.x + ox, f0.y + oy, t))).z);
            }
        }
    }
    top
}

/// More samples of layers than this on one loop round the outline: left out.
const MAX_OUTLINE_SAMPLES: f64 = 4.0e5;
/// A piece of a row shorter than this is left to the levels below [mm].
const MIN_PIECE_MM: f64 = 0.5;
/// A ramp begins this far above the level cut before [mm].
const RAMP_START_MM: f64 = 0.5;
/// Stock below a relief's lowest point from this thickness on is a base
/// plate [mm].
const MIN_BASE_MM: f64 = 0.5;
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
    // A base plate below the relief: its ground beside the mesh is cut flat
    // to the relief's lowest point (`lowest` keeps every place over the mesh
    // above that level). Without one the allowance stays as a thin ground
    // that holds the part.
    let mut lf = lf;
    if frame.local(DVec3::new(fb.min.x, fb.min.y, stock.min.z)).z < floor - MIN_BASE_MM {
        let n = (a / sd).ceil().max(1.0);
        lf.extend((1..=n as usize).map(|i| (a * (1.0 - i as f64 / n), true)));
    }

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
    let on_stock = move |x: f64, y: f64| (x - x.clamp(sx0, sx1)).plane_len(y - y.clamp(sy0, sy1)) < r;
    let (lowest, pad) = (&lowest, pad);
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).max(1);
    let per = nrows.div_ceil(threads).max(1);
    // Per row and sample: lowest tip, material top.
    let mut grid: Vec<Vec<(f64, f64)>> = vec![Vec::new(); nrows];
    let stop = crate::cam::cancel::token();
    let stopped = || stop.as_ref().is_some_and(|t| t.load(std::sync::atomic::Ordering::Relaxed));
    std::thread::scope(|s| {
        for (ci, chunk) in grid.chunks_mut(per).enumerate() {
            let (xs, ys, frame) = (&xs, &ys, &frame);
            let stopped = &stopped;
            s.spawn(move || {
                for (k, row) in chunk.iter_mut().enumerate() {
                    if stopped() {
                        break;
                    }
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
    crate::cam::cancel::check();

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
                            let d = |i: usize| (xs[i] - p.x).plane_len(ys[k] - p.y);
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
    fn a_row_takes_deep_material_back_and_forth() {
        // 20 mm of row, 0.2 above it everywhere, 6 mm in a groove of 4 mm.
        let dx = 0.4;
        let z: Vec<f64> = (0..=50).map(|i| if (20..=30).contains(&i) { -6.0 } else { 0.0 }).collect();
        let c0: Vec<f64> = z.iter().map(|z| if *z < -1.0 { 0.0 } else { 0.2 }).collect();
        let mut c = c0.clone();
        let legs = row_legs(&z, &mut c, dx, 1.0, 0.24);
        assert!(legs.len() > 6, "{}", legs.len());
        let mut left = c0;
        let mut at: Option<(usize, f64)> = None;
        for leg in &legs {
            if let Some(p) = at {
                assert!(p.0.abs_diff(leg[0].0) <= 1 && (p.0 != leg[0].0 || (p.1 - leg[0].1).abs() < 1.0 + 1e-9), "no jump {p:?} {:?}", leg[0]);
            }
            for &(i, h) in leg {
                assert!(h >= z[i] - 1e-9, "never below the surface");
                assert!(left[i] - h <= 1.0 + 1e-6, "{} deep at {i}", left[i] - h);
                left[i] = left[i].min(h);
            }
            at = leg.last().copied();
        }
        assert!(left.iter().zip(&z).all(|(l, z)| (l - z).abs() < 1e-9), "all taken");
        assert_eq!(at.unwrap().0, 50);
        // Nothing deep: the plain row.
        let mut c: Vec<f64> = z.iter().enumerate().map(|(i, z)| if i == 0 { *z } else { z + 0.5 }).collect();
        let legs = row_legs(&z, &mut c, dx, 1.0, 0.24);
        assert_eq!(legs.len(), 1);
        assert_eq!(legs[0], z.iter().copied().enumerate().collect::<Vec<_>>());
    }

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
    fn rest_rows_keep_only_what_stands() {
        let mut row = vec![Some(1.0); 20];
        row[11] = None;
        let mut over = vec![0.05; 20];
        over[10] = 0.3;
        keep_rest(&mut row, &over, 0.4);
        let kept: Vec<usize> = (0..20).filter(|&i| row[i].is_some()).collect();
        assert_eq!(kept, [8, 9, 10, 12]);
    }

    #[test]
    fn simplify_keeps_corners_and_drops_straight_points() {
        let pts: Vec<DVec3> = (0..=10).map(|i| DVec3::new(i as f64, 0.0, if i <= 5 { 0.0 } else { (i - 5) as f64 })).collect();
        let s = simplify(&pts, 1e-6);
        assert_eq!(s, vec![pts[0], pts[5], pts[10]]);
    }

    /// A button (radius 10, 4 high) in a stock that ends at its rim: the ring
    /// goes round it through the four corners, at the ball's radius in the
    /// end. Beside the stock's edges it neither begins nor ends (a descent
    /// there was refused by the guard: rosette, 2026-12-16).
    #[test]
    fn the_outline_is_cut_where_the_stock_is() {
        use crate::cam::heightfield::{HeightField, RemovalProfile};
        let p = |k: usize| {
            let a = k as f64 * std::f64::consts::TAU / 180.0;
            DVec3::new(10.0 * a.cos(), 10.0 * a.sin(), 4.0)
        };
        let tris: Vec<[DVec3; 3]> = (0..180).map(|k| [DVec3::new(0.0, 0.0, 4.0), p(k), p(k + 1)]).collect();
        let map = TopMap::from_triangles(&tris).unwrap();
        let frame = super::super::CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let stock = crate::cam::stock::StockBox::from_aabb(
            crate::geometry::bounding_box::Aabb { min: DVec3::new(-10.0, -10.0, -5.0), max: DVec3::new(10.0, 10.0, 4.0) },
            0.0,
        );
        let hf = HeightField::from_stock_in_frame_cells(&stock, 200, &frame);
        let mut b = PathBuilder {
            points: Vec::new(),
            feed: 500.0,
            spindle: 0.0,
            tool_number: None,
            frame,
            ramp_slope: None,
            in_entry: false,
            tool_r: 3.0,
            feed_scale: 1.0,
            notes: Vec::new(),
            spindle_dir: crate::cam::toolpath::SpindleState::Cw,
        };
        let pieces = std::cell::RefCell::new(Vec::new());
        let emit = |b: &mut PathBuilder, last: &mut Option<DVec3>, _: Option<&HeightField>, piece: Vec<DVec3>, _: Vec<f64>| {
            b.rapid_local(piece[0] + DVec3::Z * 20.0);
            piece.iter().for_each(|q| b.feed_local(*q));
            b.rapid_local(piece[piece.len() - 1] + DVec3::Z * 20.0);
            *last = piece.last().copied();
            pieces.borrow_mut().push(piece);
        };
        let round = Outline {
            map: &map,
            r: 3.0,
            stepover: 1.0,
            dx: 0.4,
            z: 0.0,
            limit: 1.0,
            strip: 12.0,
            profile: RemovalProfile::BallNose,
            rest_only: false,
        };
        assert!(round.cut(&mut b, &mut None, &hf, &emit));
        let pieces = pieces.into_inner();
        // Distance of a point from the stock seen from above.
        let off = |q: &DVec3| (q.x.abs() - 10.0).max(0.0).plane_len((q.y.abs() - 10.0).max(0.0));
        for piece in &pieces {
            for q in [piece[0], piece[piece.len() - 1]] {
                assert!(off(&q) < 3.0, "{q:?} is beside the stock");
            }
        }
        for m in [-135.0_f64, -45.0, 45.0, 135.0] {
            for d in [-15.0, 0.0, 15.0] {
                let a = (m + d).to_radians();
                let at = DVec3::new(13.0 * a.cos(), 13.0 * a.sin(), 0.0);
                assert!(pieces.iter().flatten().any(|q| q.distance(at) < 0.5), "not round at {}", m + d);
            }
        }
    }
}

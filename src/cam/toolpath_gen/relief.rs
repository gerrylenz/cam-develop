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
use crate::cam::threed_finishing::ball_drop::BallDrop;
use crate::cam::threed_finishing::top_map::{Cutter, TopMap};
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
/// Distance between the places looked at on a short step to the next row [mm].
const LINK_STEP_MM: f64 = 0.1;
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
/// stretch (and `pad` [mm] beyond), `limit` deeper at most each time and entered into the material
/// with `slope` (so is its first sample wherever something stands there), until the rest is within the limit; then it goes on. No
/// lift: each leg begins where the one before ended.
///
/// `point`: a pointed tool. Up and on the level it takes up to `point` at
/// once, going in sideways; only where it goes down the guard's rule for
/// entries counts (no more than `limit`, or `slope` times the way since it
/// began to go down). There and back each flank is gone up once.
fn row_legs(z: &[f64], c: &mut [f64], dx: f64, limit: f64, slope: f64, pad: f64, point: Option<f64>) -> Vec<Vec<(usize, f64)>> {
    let n = z.len();
    let pad = (pad / dx).ceil().max(1.0) as usize;
    let deep = |c: &[f64], k: usize| c[k] - z[k] > if k == 0 { START_LEFT_MM } else { limit + 1e-6 };
    let mut pairs = 0;
    let mut legs: Vec<Vec<(usize, f64)>> = Vec::new();
    let mut leg: Vec<(usize, f64)> = Vec::new();
    let mut i = 0;
    while i < n {
        let Some(first) = (i..n).find(|&k| deep(c, k)) else {
            leg.extend((i..n).map(|k| (k, z[k])));
            if point.is_some() && !legs.is_empty() {
                leg[0].1 = c[i];
            }
            if point.is_some() && !legs.is_empty() && leg.len() > 1 {
                leg[1].1 = leg[1].1.max(leg[0].1 + TURN_RISE_MM);
            }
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
                // A pointed tool goes on from where it stands: no way down
                // at the turn.
                if k > i || point.is_none() || legs.is_empty() {
                    c[k] = z[k];
                }
                leg.push((k, c[k]));
            }
        }
        if !leg.is_empty() {
            if point.is_some() && !legs.is_empty() && leg.len() > 1 {
                leg[1].1 = leg[1].1.max(leg[0].1 + TURN_RISE_MM);
                c[leg[1].0] = leg[1].1;
            }
            legs.push(std::mem::take(&mut leg));
        }
        // There and back; then what is still deep is looked at anew (the
        // stretch gets shorter from both ends).
        for forward in [true, false] {
            let order: Vec<usize> = if forward { (s..=e).collect() } else { (s..=e).rev().collect() };
            // Depth below the touching height: from 0 at the turn.
            let mut u = 0.0_f64;
            let mut pass = Vec::with_capacity(order.len());
            if let Some(point) = point {
                // Height the present descent began at, its length and its
                // lowest point so far: ended by any rise, and by one that
                // [`simplify`] cannot take out. Both have to pass.
                let mut down: [Option<(f64, f64, f64)>; 2] = [None; 2];
                let mut p = c[order[0]];
                for (j, &k) in order.iter().enumerate() {
                    if j > 0 {
                        let runs = down.map(|d| d.map_or((p, dx, p), |(z0, run, low)| (z0, run + dx, low)));
                        // Down a flank only the thin layer: the field's cells
                        // still show there what the leg before took.
                        let entry = |&(z0, run, _): &(f64, f64, f64)| {
                            c[k].min(z0) - if z0 - c[k] < limit { limit.max(slope * run) } else { limit }
                        };
                        let entry = runs.iter().map(entry).fold(f64::NEG_INFINITY, f64::max);
                        let q = entry.max(c[k] - point).max(z[k]);
                        // Turned round: a small step up ends the descent
                        // before (the guard would measure both as one).
                        let q = if j == 1 { q.max(p + TURN_RISE_MM) } else { q };
                        for ((d, (z0, run, low)), rise) in down.iter_mut().zip(runs).zip([0.0, 3.0 * SIMPLIFY_MM]) {
                            let low = low.min(q);
                            *d = (q < p || q - low < rise).then_some((z0, run, low));
                        }
                        p = q;
                    }
                    c[k] = c[k].min(p);
                    pass.push((k, p));
                }
                legs.push(pass);
                continue;
            }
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
pub(crate) const REST_MIN_MM: f64 = 0.1;
/// It goes this far beyond such a place [mm].
const REST_PAD_MM: f64 = 0.8;

/// Takes the samples out of `row` that lie further than `pad` [mm] from
/// one with more than `min` (`over`) above the tip.
fn keep_rest(row: &mut [Option<f64>], over: &[f64], dx: f64, pad: f64, min: f64) {
    let pad = (pad / dx).ceil() as usize;
    let mut keep = vec![false; row.len()];
    for i in (0..row.len()).filter(|&i| row[i].is_some() && over[i] > min) {
        let end = (i + pad + 1).min(row.len());
        keep[i.saturating_sub(pad)..end].fill(true);
    }
    for (z, _) in row.iter_mut().zip(&keep).filter(|(_, k)| !**k) {
        *z = None;
    }
}

/// At most this many inner edges are left out for want of an entry.
const MAX_LEFT_OUT: usize = 60;
/// Straight across a right angle, as a share of the way round it.
const CORNER_SHARE: f64 = 0.7;

/// An inner edge that goes up and down by less than this goes on [mm].
const TURN_LEFT_OUT_MM: f64 = 0.1;

/// The cutter touches the region when it stands on it within this [mm].
pub(super) const TOUCH_MM: f64 = 0.02;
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

/// Between two samples of a row a pointed cutter is looked at this often: a
/// crest there rises far above a straight line between them.
const CONE_CHECKS: usize = 4;
/// Ridge a pointed tool leaves between two rows on level ground [mm].
const CONE_RIDGE_MM: f64 = 0.05;

/// The shape a tool finishes a relief with, or why it cannot. Engraving
/// points and taper mills by their cone (2026-12-27; taken for a flat cutter
/// of their full Ø they stood far too high).
pub(crate) fn finishing_cutter(tool: &crate::cam::tool::CuttingToolSpec) -> Result<Cutter, String> {
    use crate::cam::tool::ToolKind as K;
    let r = (0.5 * tool.diameter).max(0.05);
    let kind = tool.kind.normalize(tool.corner_radius);
    match kind {
        K::BallMill => Ok(Cutter::Round { r, rc: r }),
        K::EndMill | K::FaceMill | K::BullNose => Ok(Cutter::Round { r, rc: tool.corner_radius.clamp(0.0, r) }),
        K::ChamferMill | K::TaperMill => {
            let Some(cone) = crate::cam::heightfield::RemovalProfile::from_tool(tool).cone_shape() else {
                return Err(t!("toolpath_gen.relief_cone_angle", name = tool.name));
            };
            // Wider above than its Ø: what it would touch there is not known.
            if cone.tip_r > r || (kind == K::TaperMill && !crate::cam::collision::assembly::taper_in_its_cylinder(tool)) {
                return Err(t!("toolpath_gen.relief_cone_wider", name = tool.name, d = format!("{:.3}", tool.diameter)));
            }
            Ok(Cutter::Cone { r, cone })
        }
        _ => Err(t!("toolpath_gen.relief_tool", kind = kind.label())),
    }
}

/// Step-over at which a pointed tool leaves ridges of [`CONE_RIDGE_MM`] on
/// level ground: its tip and the cone at that height; a rounded tip by its
/// radius. `None` for other tools.
pub(crate) fn cone_stepover(tool: &crate::cam::tool::CuttingToolSpec) -> Option<f64> {
    let Ok(Cutter::Cone { cone, .. }) = finishing_cutter(tool) else { return None };
    let flat = 2.0 * (cone.tip_r + CONE_RIDGE_MM * cone.tan_half);
    let rc = tool.corner_radius;
    let so = if rc > CONE_RIDGE_MM { flat.min(2.0 * (2.0 * rc * CONE_RIDGE_MM - CONE_RIDGE_MM * CONE_RIDGE_MM).sqrt()) } else { flat };
    Some(((so * 100.0).floor() / 100.0).max(0.05))
}

/// Ridge a pointed tool leaves on level ground with the step-over `so`, when
/// that is wider than [`cone_stepover`]: (ridge [mm], that step-over).
pub(crate) fn cone_ridge(tool: &crate::cam::tool::CuttingToolSpec, so: f64) -> Option<(f64, f64)> {
    let best = cone_stepover(tool)?;
    let Ok(Cutter::Cone { cone, .. }) = finishing_cutter(tool) else { return None };
    (so > best + 1e-6).then(|| (cone.height_at(0.5 * so).max(CONE_RIDGE_MM), best))
}

/// Of the material at its tip a pointed tool takes at most this much at once
/// [mm] (assumption: a few times the width of a fine tip).
const POINT_LAYER_MM: f64 = 0.5;
/// Beyond the deep material a pointed tool's way back and forth reaches this
/// far, and its rest finishing beyond such a place [mm].
const POINT_PAD_MM: f64 = 0.4;

/// Step up of a pointed tool where it turns round in the material [mm].
const TURN_RISE_MM: f64 = 0.02;

/// Material above the tip `f` (field) as the guard measures it; under a
/// pointed tool also what stands at the tip itself (the guard allows for the
/// field's cells, on a steep cone that is more than a millimetre).
fn over_tip(hf: &crate::cam::heightfield::HeightField, f: DVec3, r: f64, lim: &Limits) -> f64 {
    let d = crate::cam::engagement_guard::deep_material(hf, f, r, lim.profile, lim.limit, lim.strip);
    match lim.profile.cone_shape().and_then(|_| hf.sample_z(f.x, f.y)) {
        Some(z) => d.max(z - f.z),
        None => d,
    }
}

/// How much material a finishing takes at once.
#[derive(Clone, Copy)]
struct Limits {
    profile: crate::cam::heightfield::RemovalProfile,
    /// One layer, as the guard measures it [mm].
    limit: f64,
    /// A strip at the rim may stand this high [mm].
    strip: f64,
}

/// Raises the samples of a row so that a pointed cutter going straight from
/// one to the next stays above the surface between them too.
fn lift_over_crests(row: &mut [Option<f64>], tip: impl Fn(f64) -> Option<f64>) {
    let low: Vec<f64> = (1..row.len())
        .map(|i| {
            let (Some(a), Some(b)) = (row[i - 1], row[i]) else { return 0.0 };
            (1..CONE_CHECKS)
                .filter_map(|k| {
                    let t = k as f64 / CONE_CHECKS as f64;
                    Some(tip((i - 1) as f64 + t)? - (a + (b - a) * t))
                })
                .fold(0.0, f64::max)
        })
        .collect();
    for (i, d) in low.into_iter().enumerate().filter(|(_, d)| *d > 0.0) {
        for z in row[i..=i + 1].iter_mut().flatten() {
            *z += d;
        }
    }
}

/// Between two samples the ball stands higher than the straight line from one
/// to the other by at most this over a crest; by more the part jumps there
/// (a wall) [mm].
const CREST_MM: f64 = 0.05;
/// Distance between the points where a row goes up a wall [mm].
const WALL_STEP_MM: f64 = 0.02;

/// Tip heights `z` by the height map → the exact ones (`exact(i)` at the
/// fraction `i` of a sample). Over a crest between two samples both stand
/// higher; where the part jumps between them they keep the map's height.
fn settle(z: &mut [Option<f64>], exact: impl Fn(f64) -> Option<f64>) {
    let own: Vec<Option<f64>> = z.iter().enumerate().map(|(i, z)| z.and_then(|_| exact(i as f64))).collect();
    let mut lift: Vec<Option<f64>> = own.iter().map(|z| z.map(|_| 0.0)).collect();
    for i in 1..z.len() {
        let (Some(a), Some(b)) = (own[i - 1], own[i]) else { continue };
        let low = (1..CONE_CHECKS)
            .filter_map(|k| {
                let t = k as f64 / CONE_CHECKS as f64;
                Some(exact((i - 1) as f64 + t)? - (a + (b - a) * t))
            })
            .fold(0.0, f64::max);
        for l in &mut lift[i - 1..=i] {
            *l = l.filter(|_| low <= CREST_MM).map(|l| l.max(low));
        }
    }
    for ((z, own), lift) in z.iter_mut().zip(own).zip(lift) {
        if let (Some(z), Some(own), Some(lift)) = (z, own, lift) {
            *z = own + lift;
        }
    }
}

/// The way from one sample to the next, `dx` further at most, where a wall
/// stands between the two: straight on it would cut into the wall. Every
/// [`WALL_STEP_MM`] a point, each as high as `tip` has it beside it too;
/// nowhere lower than the straight way. `None`: no wall there.
fn over_wall(a: DVec3, c: DVec3, dx: f64, tip: &impl Fn(f64, f64) -> Option<f64>) -> Option<Vec<DVec3>> {
    let long = (c - a).truncate().length();
    // (A longer stretch is straight in all its samples; up a wall one between
    // may have been left out, close to the line sideways only.)
    let steep = (c.z - a.z).abs() > long;
    if (c.z - a.z).abs() <= CREST_MM || long <= WALL_STEP_MM || (long >= 1.01 * dx && !steep) {
        return None;
    }
    let n = (long / WALL_STEP_MM).ceil() as usize;
    let at = |s: usize| a.lerp(c, s as f64 / n as f64);
    let tip: Vec<f64> = (0..=n).map(at).map(|q| tip(q.x, q.y).unwrap_or(q.z)).collect();
    if !(1..n).any(|s| tip[s] > at(s).z + SIMPLIFY_MM) {
        return None;
    }
    let high = |s: usize| at(s).z.max(tip[s - 1]).max(tip[s]).max(tip[s + 1]);
    let mut steps = vec![a];
    steps.extend((1..n).map(|s| at(s).truncate().extend(high(s))));
    steps.push(c);
    Some(steps)
}

/// A way whose samples lie `dx` apart, beside the walls ([`over_wall`]).
/// `even_down`: down again without the steps of the map (each would be a new
/// way down for the guard), above them.
fn up_walls(way: Vec<DVec3>, dx: f64, even_down: bool, tip: impl Fn(f64, f64) -> Option<f64>) -> Vec<DVec3> {
    let mut out = vec![way[0]];
    for w in way.windows(2) {
        match over_wall(w[0], w[1], dx, &tip) {
            Some(steps) if even_down && w[1].z < w[0].z => {
                let mut steps = hull_over(&steps);
                // Nowhere level: that too would begin a new one.
                for i in (0..steps.len() - 1).rev() {
                    steps[i].z = steps[i].z.max(steps[i + 1].z + 1e-4);
                }
                out.pop();
                out.extend(steps);
            }
            Some(steps) => out.extend(simplify(&steps, SIMPLIFY_MM).into_iter().skip(1)),
            None => out.push(w[1]),
        }
    }
    out
}

/// The points of a way that lie on the convex line over it (seen from the side).
fn hull_over(way: &[DVec3]) -> Vec<DVec3> {
    let mut out: Vec<DVec3> = Vec::new();
    for &p in way {
        while let [.., a, b] = out[..] {
            let at = |q: DVec3| (q - way[0]).truncate().length();
            if (b.z - a.z) * (at(p) - at(a)) > (p.z - a.z) * (at(b) - at(a)) {
                break;
            }
            out.pop();
        }
        out.push(p);
    }
    out
}

/// A piece of a row between two walls.
#[derive(Default)]
struct Part {
    pts: Vec<DVec3>,
    /// Where the tip touches the material at each of them.
    touch: Vec<f64>,
    /// From its first point back up the wall behind it.
    behind: Vec<DVec3>,
    /// From its last point on up the wall before it.
    before: Vec<DVec3>,
    /// It goes up a flank: all that stands there at once, down again only the
    /// thin layer.
    climbs: bool,
}

/// Beside a wall it comes down a piece begins at most this many samples off.
const WALL_OFF: usize = 4;

/// Parts a piece of a row at its walls ([`over_wall`]), so that each is cut
/// from its foot up. Where the row comes down one and something still stands
/// there (`over`: above a tip point) the cutter would plunge into it: the next
/// part begins where at most `limit` stands, entered like any row, and first
/// goes back up the wall. Where it goes up one the layers of [`row_legs`]
/// close by end before it.
fn part_at_walls(pts: &[DVec3], touch: &[f64], dx: f64, limit: f64, tip: impl Fn(f64, f64) -> Option<f64>, over: impl Fn(DVec3) -> f64) -> Vec<Part> {
    let n = pts.len();
    let wall = |i: usize, up: bool| {
        let (a, c) = (*pts.get(i - 1)?, *pts.get(i)?);
        if (c.z > a.z) == up { over_wall(a, c, dx, &tip) } else { None }
    };
    let near = 2 * (LAYER_PAD_MM / dx).ceil() as usize;
    let mut out = Vec::new();
    let mut part = Part { pts: vec![pts[0]], touch: vec![touch[0]], ..Default::default() };
    let mut i = 1;
    while i < n {
        let up = pts[i].z > pts[i - 1].z;
        let layers = || (i.saturating_sub(near)..n.min(i + near)).any(|k| touch[k] - pts[k].z > limit);
        let Some(mut steps) = wall(i, up).filter(|_| if up { layers() } else { over(pts[i]) > START_LEFT_MM }) else {
            part.pts.push(pts[i]);
            part.touch.push(touch[i]);
            i += 1;
            continue;
        };
        // All of the wall, a rounded cutter comes over its edge by degrees.
        while let Some(more) = wall(i + 1, up) {
            steps.extend(more.into_iter().skip(1));
            i += 1;
        }
        let mut next = Part::default();
        if up {
            part.before = steps.split_off(1);
        } else {
            // Not beyond the next wall.
            let end = (i + 1..n.min(i + 1 + WALL_OFF)).find(|&k| (pts[k].z - pts[k - 1].z).abs() > dx).unwrap_or(n.min(i + 1 + WALL_OFF));
            let stands: Vec<f64> = (i..end).map(|k| over(pts[k])).collect();
            let least = || (0..stands.len()).min_by(|p, q| stands[*p].total_cmp(&stands[*q])).unwrap_or(0);
            let off = stands.iter().position(|o| *o <= limit).unwrap_or_else(least);
            steps.extend(&pts[i + 1..=i + off]);
            steps.pop();
            steps.reverse();
            next.behind = steps;
            i += off;
        }
        out.push(std::mem::replace(&mut part, next));
        part.pts.push(pts[i]);
        part.touch.push(touch[i]);
        i += 1;
    }
    out.push(part);
    out
}

/// The finishing in rows along the operation's direction ([`finish_rows`]),
/// then, where it asks for that, once more across them over what they left.
pub(crate) fn finish(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&crate::cam::heightfield::HeightField>,
) -> Result<(), ToolpathGenError> {
    let plain = b.frame;
    // Rows across them go up what falls away sideways to the first ones.
    let ball = matches!(finishing_cutter(&job.tool), Ok(Cutter::Round { r, rc }) if r == rc);
    let region = job.threed_finish.as_ref().is_some_and(|p| p.region_mesh.is_some());
    let asked = job.rows.even && !job.rows.cross && !job.pencil && !job.rest_finish && !region;
    let even = asked && ball;
    if asked && !ball {
        b.notes.push(t!("toolpath_gen.relief_even_ball").into());
    }
    if job.pencil || job.rows.along_x() {
        let from = b.points.len();
        finish_rows(job, b, rest, Pass::Only)?;
        return if even { between_rows(job, b, rest, plain, from) } else { Ok(()) };
    }
    let (from, notes) = (b.points.len(), b.notes.len());
    let angle = job.rows.angle_deg;
    let turned = |deg: f64| {
        let (s, c) = deg.to_radians().sin_cos();
        super::CutFrame { x: plain.x * c + plain.y * s, y: plain.y * c - plain.x * s, ..plain }
    };
    b.frame = turned(angle);
    let mut done = finish_rows(job, b, rest, if job.rows.cross { Pass::First(plain) } else { Pass::Last(plain, false) });
    if done.is_ok() && job.rows.cross {
        // What the rows before cut is gone.
        let left = rest.map(|hf| left_after(job, hf, &b.points[from..], plain.z));
        b.frame = turned(angle + 90.0);
        done = match finish_rows(job, b, left.as_ref(), Pass::Last(plain, true)) {
            // The rest finishing found nothing left for them.
            Err(_) if job.rest_finish => Ok(()),
            r => r,
        };
    }
    if done.is_ok() && even {
        done = between_rows(job, b, rest, plain, from);
    }
    b.frame = plain;
    done?;
    let mut seen = Vec::new();
    for n in b.notes.split_off(notes) {
        if !seen.contains(&n) {
            seen.push(n);
        }
    }
    b.notes.extend(seen);
    let angle = format!("{angle:.0}");
    b.notes.push(if job.rows.cross { t!("toolpath_gen.relief_rows_cross", angle = angle) } else { t!("toolpath_gen.relief_rows", angle = angle) });
    Ok(())
}

/// The material `hf` after the points `done` of this operation.
fn left_after(job: &ToolpathJobSpec, hf: &crate::cam::heightfield::HeightField, done: &[crate::cam::toolpath::ToolpathPoint], axis: DVec3) -> crate::cam::heightfield::HeightField {
    let mut hf = hf.clone();
    let tp = crate::cam::toolpath::Toolpath::new(crate::scene::object_id::ToolpathId(0), "", done.to_vec());
    let profile = crate::cam::heightfield::RemovalProfile::from_tool(&job.tool);
    hf.apply_toolpath_append_with_profile_ex(&tp, 1.0, 0.5 * job.tool.diameter, hf.cell_size_xy().0.max(0.02), profile, Some(axis));
    hf
}

/// After the rows (points from `from` on) the ones between them, where they
/// lie too far apart on the surface. A relief without such places has none.
fn between_rows(job: &ToolpathJobSpec, b: &mut PathBuilder, rest: Option<&crate::cam::heightfield::HeightField>, plain: super::CutFrame, from: usize) -> Result<(), ToolpathGenError> {
    let left = rest.map(|hf| left_after(job, hf, &b.points[from..], plain.z));
    let at = b.points.len();
    match finish_rows(job, b, left.as_ref(), Pass::Between(plain)) {
        Err(ToolpathGenError::EmptyPath) if b.points.len() == at => b.notes.push(t!("toolpath_gen.relief_even_none").into()),
        r => {
            r?;
            b.notes.push(t!("toolpath_gen.relief_even").into());
        }
    }
    Ok(())
}

/// Which rows of a finishing these are; turned ones with the frame along the
/// part's own box.
#[derive(Clone, Copy)]
enum Pass {
    /// The only ones, along the frame's X.
    Only,
    /// More follow across them.
    First(super::CutFrame),
    /// The last ones (`true`: over what the ones before left).
    Last(super::CutFrame, bool),
    /// Pieces between rows that lie too far apart ([`pieces_between`]).
    Between(super::CutFrame),
}

/// A ridge between two rows is too high from this many times the one on level
/// ground on (the rows 1.15 step-overs apart on a slope).
const TOO_HIGH: f64 = 1.33;
/// A piece between two rows reaches this far beyond such a place [mm]; two
/// closer together than this many of it are one, shorter ones are none.
const BETWEEN_PAD_MM: f64 = 1.0;

/// What a ball (radius `r`) at the tip height `mid` half way between two rows
/// `dy` apart with the heights `a` and `b` would take off the ridge between
/// them, square to the surface [mm].
fn ridge(dy: f64, a: f64, mid: f64, b: f64, r: f64) -> f64 {
    use glam::DVec2;
    // Centres of the ball across the rows, the middle of the two at 0.
    let half = 0.5 * DVec2::new(dy, b - a);
    let d = half.length();
    if d >= r {
        return r;
    }
    // Where the two circles meet below, seen from the third one's centre.
    let low = DVec2::new(half.y, -half.x) / d * (r * r - d * d).sqrt();
    (r - low.distance(DVec2::new(0.0, mid - 0.5 * (a + b)))).max(0.0)
}

/// Rows between two (places `y0`, `y1`, tip heights `a`, `b`) where these
/// leave a ridge of more than `most`: half way, then again on both sides,
/// not closer than `least`. `tip(i, y)`: height at sample `i`; `dx`: distance
/// of the samples; `r`: radius of the ball.
fn pieces_between(
    (y0, a): (f64, &[Option<f64>]),
    (y1, b): (f64, &[Option<f64>]),
    (most, least): (f64, f64),
    (dx, r): (f64, f64),
    tip: &impl Fn(usize, f64) -> Option<f64>,
    out: &mut Vec<(f64, Vec<Option<f64>>)>,
) {
    let dy = y1 - y0;
    if 0.5 * dy < least - 1e-9 {
        return;
    }
    let (n, y) = (a.len(), 0.5 * (y0 + y1));
    let pad = (BETWEEN_PAD_MM / dx).ceil() as usize;
    let mut mid: Vec<Option<f64>> = (0..n).map(|i| if a[i].is_some() && b[i].is_some() { tip(i, y) } else { None }).collect();
    let high: Vec<usize> = (0..n).filter(|&i| matches!((a[i], mid[i], b[i]), (Some(p), Some(m), Some(q)) if ridge(dy, p, m, q, r) > most)).collect();
    let mut on = vec![false; n];
    for group in high.chunk_by(|p, q| q - p <= 3 * pad) {
        let (lo, hi) = (group[0], group[group.len() - 1]);
        if hi - lo >= pad {
            on[lo.saturating_sub(pad)..(hi + pad + 1).min(n)].fill(true);
        }
    }
    if !on.contains(&true) {
        return;
    }
    for (z, _) in mid.iter_mut().zip(&on).filter(|(_, on)| !**on) {
        *z = None;
    }
    pieces_between((y0, a), (y, &mid), (most, least), (dx, r), tip, out);
    out.push((y, mid.clone()));
    pieces_between((y, &mid), (y1, b), (most, least), (dx, r), tip, out);
}

fn finish_rows(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&crate::cam::heightfield::HeightField>,
    pass: Pass,
) -> Result<(), ToolpathGenError> {
    let tris = job.relief.as_ref().ok_or(ToolpathGenError::InvalidGeometry)?;
    let frame = b.frame;
    let local: Vec<[DVec3; 3]> = tris.iter().map(|t| t.map(|p| frame.local(p))).collect();
    let map = TopMap::shared(&local).ok_or(ToolpathGenError::EmptyPath)?;
    let cutter = finishing_cutter(&job.tool).map_err(ToolpathGenError::InvalidContour)?;
    let r = cutter.radius();
    let pointed = matches!(cutter, Cutter::Cone { .. });
    let allow = job.floor_allowance.max(0.0);
    let so = job.stepover.max(0.05);
    let (mut mx0, mut my0, mut mx1, mut my1, cell) = map.extent();
    let dx = if pointed { cell } else { SAMPLE_MM.max(cell) };
    if let Some((ridge, best)) = cone_ridge(&job.tool, so) {
        b.notes.push(t!("toolpath_gen.relief_cone_ridge", so = format!("{so:.2}"), ridge = format!("{ridge:.2}"), best = format!("{best:.2}")));
    }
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
        map.drop_shape(x, y, &cutter).map(|z| z.max(if map.height(x, y).is_some() { floor } else { ground }) + allow)
    };
    // The map finds rows and edges; how low a ball goes on them is reckoned
    // on the triangles themselves. (The points left out of a straight
    // stretch may lie this far above it.) The triangles of a STEP surface
    // are chords of it: a ball larger by their error, so that it stays off
    // the surface itself. A relief is its mesh.
    let chord = if region.is_some() { crate::geometry::tolerances::CALC_DEFLECTION_MM } else { 0.0 };
    let ball = match cutter {
        Cutter::Round { r, rc } if r == rc => BallDrop::new(&local).map(|d| (d, r + chord)),
        _ => None,
    };
    let exact = |x: f64, y: f64| {
        let (ball, r) = ball.as_ref()?;
        let near = map.drop_contact(x, y, &cutter)?.1;
        let z = ball.tip(glam::DVec2::new(x, y), *r, near)? + chord + SIMPLIFY_MM;
        Some(z.max(if map.height(x, y).is_some() { floor } else { ground }) + allow)
    };
    // Turned rows end at the relief's own box, as those along it do.
    let own_box = match pass {
        Pass::First(plain) | Pass::Last(plain, _) | Pass::Between(plain) if region.is_none() => {
            let (lo, hi) = tris.iter().flatten().map(|p| plain.local(*p)).fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), p| (l.min(p), h.max(p)));
            Some((plain, lo - DVec3::splat(0.5 * dx), hi + DVec3::splat(0.5 * dx)))
        }
        _ => None,
    };
    let in_box = |x: f64, y: f64| {
        own_box.as_ref().is_none_or(|(plain, lo, hi)| {
            let q = plain.local(frame.world(DVec3::new(x, y, 0.0)));
            q.x >= lo.x && q.x <= hi.x && q.y >= lo.y && q.y <= hi.y
        })
    };
    // The tip on a row: with a region only where the cutter touches it, and
    // not rolling over its border to below it.
    let on_row = |x: f64, y: f64| match &region_map {
        None => in_box(x, y).then(|| drop(x, y)).flatten(),
        Some(m) => {
            let z = map.drop_shape(x, y, &cutter)?;
            let on = m.drop_shape(x, y, &cutter).is_some_and(|q| q >= z - TOUCH_MM);
            (on && z >= floor - TOUCH_MM).then_some(z + allow)
        }
    };
    // Pencil: only along the inner edges, no rows.
    let mut lines: Vec<Vec<DVec3>> = Vec::new();
    if job.pencil {
        let found = super::inner_edges::Finder { map: &map, cutter: &cutter, tip: &drop, dx }.edges(glam::DVec2::new(mx0, my0), glam::DVec2::new(mx1, my1));
        for l in found {
            // Only what lies on the region (a closed line stays whole).
            for part in l.split(|q| on_row(q.x, q.y).is_none() || map.height(q.x, q.y).is_none()).filter(|p| p.len() > 1) {
                let mut z: Vec<Option<f64>> = part.iter().map(|p| Some(p.z)).collect();
                if ball.is_some() {
                    settle(&mut z, |i| {
                        let k = (i as usize).min(part.len() - 1);
                        let q = part[k].lerp(part[(k + 1).min(part.len() - 1)], i - k as f64);
                        exact(q.x, q.y)
                    });
                }
                lines.push(part.iter().zip(z).map(|(p, z)| p.truncate().extend(z.unwrap_or(p.z))).collect());
            }
        }
        if lines.is_empty() {
            return Err(ToolpathGenError::InvalidContour(t!("toolpath_gen.no_inner_edges", name = job.tool.name)));
        }
    }
    let mut ys: Vec<f64> = if job.pencil {
        Vec::new()
    } else if region.is_some() {
        rows_by_slope(my0, my1, so, |y| (0..nxs).step_by(2).map(|i| on_row(x0 + i as f64 * dx, y)).collect())
    } else {
        (0..((my1 - my0) / so).ceil() as usize + 1).map(|k| (my0 + k as f64 * so).min(my1)).collect()
    };
    let between = matches!(pass, Pass::Between(_));
    let mut given: Vec<Vec<Option<f64>>> = Vec::new();
    if between {
        let Some((_, r)) = ball else { return Err(ToolpathGenError::EmptyPath) };
        let tip = |i: usize, y: f64| {
            let x = x0 + i as f64 * dx;
            on_row(x, y).map(|z| exact(x, y).unwrap_or(z))
        };
        let most = TOO_HIGH * ridge(so, 0.0, 0.0, 0.0, r);
        let plain = super::inner_edges::by_rows(ys.len(), |k| (0..nxs).map(|i| tip(i, ys[k])).collect::<Vec<_>>());
        let found = super::inner_edges::by_rows(ys.len().saturating_sub(1), |k| {
            let mut out = Vec::new();
            pieces_between((ys[k], &plain[k]), (ys[k + 1], &plain[k + 1]), (most, MIN_ROW_SHARE * so), (dx, r), &tip, &mut out);
            out
        });
        (ys, given) = found.into_iter().flatten().unzip();
        if ys.is_empty() {
            return Err(ToolpathGenError::EmptyPath);
        }
    }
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
            let (on_row, exact, precise, given) = (&on_row, &exact, ball.is_some(), &given);
            let stopped = &stopped;
            s.spawn(move || {
                for (k, row) in chunk.iter_mut().enumerate() {
                    if stopped() {
                        break;
                    }
                    let y = ys[base + k];
                    *row = match given.get(base + k) {
                        // (By the map again: beside a wall its height holds.)
                        Some(r) => r.iter().enumerate().map(|(i, z)| z.and_then(|_| on_row(x0 + i as f64 * dx, y))).collect(),
                        None => (0..nxs).map(|i| on_row(x0 + i as f64 * dx, y)).collect(),
                    };
                    if pointed {
                        lift_over_crests(row, |i| drop(x0 + i * dx, y));
                    }
                    if precise {
                        settle(row, |i| exact(x0 + i * dx, y));
                    }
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
    // The guard measures a way down straight across: round a corner of an
    // inner edge that is shorter than the way.
    let slope = if job.pencil { CORNER_SHARE * slope } else { slope };
    // Highest material left under the cutter at a local point (the rest the
    // paths before left; without it the stock top).
    let stock_top = if matches!(pass, Pass::Last(_, true) | Pass::Between(_)) { top } else { super::stock_overhang_local(job, &frame) };
    // Axial limit of the finishing: what the guard allows, at most Dc.
    let limit = LAYER_SHARE * job.stepdown.min(job.tool.diameter).max(0.05);
    // A pointed tool in thin layers: its rows go down the flanks steeper than
    // an entry into the material may, so never with more over the tip than
    // the guard takes for none.
    let thin = limit.min(LAYER_SHARE * crate::cam::engagement_guard::DEPTH_TOL_MM);
    // A flat cutter's flanks: its field and the map's cells take their share.
    let climb = CORNER_SHARE * thin;
    // (layer up and on the level, layer, over high places on ramps) one after
    // the other, until the guard takes the path. Along an inner edge, up and
    // down with the part, the plain layers first; ramps where a cutter left a
    // column in a corner.
    let ways: Vec<(Option<f64>, f64, bool)> = match (pointed, job.pencil) {
        (true, false) => vec![(Some(limit.min(POINT_LAYER_MM)), thin, false), (None, thin, false)],
        (true, true) => vec![(Some(limit.min(POINT_LAYER_MM)), thin, false), (None, thin, false), (None, thin, true)],
        (false, true) => vec![(None, limit, false), (None, limit, true), (Some(limit), thin, false), (None, thin, false)],
        // Steep flanks refused: gone up from their foot, first only where a
        // row has some.
        (false, false) if ball.is_none() => vec![(None, limit, false), (None, limit, false), (Some(limit), 0.5 * climb, false), (None, climb, false)],
        (false, false) => vec![(None, limit, false)],
    };
    let stage = std::cell::Cell::new(0);
    // On the way round the outline (it keeps off the part by itself).
    let on_outline = std::cell::Cell::new(false);
    let limit = if pointed { limit.min(LAYER_SHARE * crate::cam::engagement_guard::DEPTH_TOL_MM) } else { limit };
    // Per sample what stands above the tip on the row there and half way to
    // its neighbours (the steps between two samples included).
    let profile = crate::cam::heightfield::RemovalProfile::from_tool(&job.tool);
    let lim = Limits { profile, limit, strip: crate::cam::engagement_guard::strip_depth_mm(&job.tool) };
    let touches_in = |hf: Option<&crate::cam::heightfield::HeightField>, q: DVec3| match hf {
        Some(hf) => {
            let f = hf.world_tip_to_field(frame.world(q));
            let t = crate::cam::engagement_guard::touch_height(hf, f.x, f.y, r, profile);
            let t = if pointed { t.into_iter().chain(hf.sample_z(f.x, f.y)).reduce(f64::max) } else { t };
            t.map_or(q.z, |t| q.z + t - f.z)
        }
        None => stock_top,
    };
    let touches = |q: DVec3| touches_in(rest, q);
    // A pointed tool goes over it with its cone, not with its whole Ø.
    let material = |x: f64, y: f64| {
        if pointed && rest.is_some() {
            touches(DVec3::new(x, y, stock_top))
        } else {
            material_under(rest, &frame, stock_top, r, x, y)
        }
    };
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
                        over_tip(hf, f, r, &lim)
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
    let rest_min = job.threed_finish.as_ref().and_then(|p| p.rest_min_mm).map_or(REST_MIN_MM, |m| m.max(REST_MIN_MM));
    if job.rest_finish && rest.is_some() {
        for (row, over) in rows.iter_mut().zip(&over) {
            keep_rest(row, over, dx, if pointed { POINT_PAD_MM } else { REST_PAD_MM }, rest_min);
        }
    }
    {
        let samples: f64 = over.iter().flatten().filter(|o| **o > limit).map(|o| o / limit).sum();
        if samples > MAX_LAYER_SAMPLES {
            over.iter_mut().flatten().for_each(|o| *o = 0.0);
        }
    }
    // How low the cutter goes at a place: a ball by the triangles, others by
    // the map.
    let tip_at = |x: f64, y: f64| if ball.is_some() { exact(x, y) } else { drop(x, y) };
    // A piece (its tip points, and where the tip touches the material there)
    // with the way onto it; `now`: the material as it is.
    let emit_part = |b: &mut PathBuilder, last: &mut Option<DVec3>, now: Option<&crate::cam::heightfield::HeightField>, part: Part| {
        let Part { pts, mut touch, behind, before, climbs } = part;
        let piece = steady_descents(pts);
        let zs: Vec<f64> = piece.iter().map(|p| p.z).collect();
        // The points of an inner edge lie closer together here and there: the
        // way down counts by the shortest step.
        let run = if job.pencil { piece.windows(2).map(|w| (w[1] - w[0]).truncate().length()).fold(dx, f64::min) } else { dx };
        // It begins where the tip touches what stands there, strips too.
        touch[0] = touch[0].max(touches_in(now, piece[0]));
        let (point, layer, _) = if climbs { (Some(limit), climb, false) } else { ways[stage.get()] };
        let slope = if stage.get() > 0 && !pointed && !job.pencil { CORNER_SHARE * slope } else { slope };
        // (Where a way down begins counts there: hardly simplified.)
        let tol = if stage.get() > 0 && !pointed && !job.pencil { 0.1 * SIMPLIFY_MM } else { SIMPLIFY_MM };
        // The legs end to end, each simplified on its own (a turn stays).
        let mut way: Vec<DVec3> = Vec::new();
        for leg in row_legs(&zs, &mut touch, run, layer, slope, if pointed { POINT_PAD_MM } else { LAYER_PAD_MM }, point) {
            let pts: Vec<DVec3> = leg.iter().map(|&(i, z)| piece[i].truncate().extend(z)).collect();
            for q in simplify(&pts, tol) {
                if way.last().is_none_or(|w| w.distance(q) > 1e-9) {
                    way.push(q);
                }
            }
        }
        // Down at its first point: back up the wall behind it and down again.
        if let Some(k) = way.iter().position(|q| q.distance(piece[0]) < 1e-6).filter(|_| !behind.is_empty()) {
            let there = simplify(&[&[piece[0]], &behind[..]].concat(), SIMPLIFY_MM);
            let back: Vec<DVec3> = there.iter().rev().skip(1).copied().collect();
            way.splice(k + 1..k + 1, there.into_iter().skip(1).chain(back));
        }
        if !before.is_empty() {
            way.extend(simplify(&before, SIMPLIFY_MM));
        }
        let even_down = stage.get() > 0 && !job.pencil;
        let piece = if pointed || on_outline.get() { way } else { up_walls(way, dx, even_down, tip_at) };
        let start = piece[0];
        // Short step on the part to the next row where nothing is left to
        // cut, neither at its end (it would step down into the allowance
        // steeper than an entry may) nor on the way: feed over the part.
        let step = last.filter(|p| (start - *p).truncate().length() <= 3.0 * so).and_then(|p| {
            if material(start.x, start.y) > start.z.max(p.z) + 0.02 {
                return None;
            }
            // Every tenth, each point as high as its neighbours need it: a
            // wall on the way is not cut at a slant.
            let n = (((start - p).truncate().length()) / LINK_STEP_MM.max(cell)).ceil().max(1.0) as usize;
            let at = |s: usize| p.lerp(start, s as f64 / n as f64);
            let high: Vec<f64> = (0..=n).map(|s| at(s)).map(|q| drop(q.x, q.y).map_or(q.z, |z| z.max(q.z))).collect();
            let way: Vec<DVec3> = (1..n).map(|s| at(s).truncate().extend(high[s - 1].max(high[s]).max(high[s + 1]))).collect();
            way.iter().all(|q| touches(*q) <= q.z + 0.02).then(|| simplify(&way, SIMPLIFY_MM))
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
    let emit = |b: &mut PathBuilder, last: &mut Option<DVec3>, now: Option<&crate::cam::heightfield::HeightField>, piece: Vec<DVec3>, touch: Vec<f64>| {
        // (A ball gets down beside a wall as it is; a pointed tool's samples
        // lie close enough.)
        if pointed || ball.is_some() || job.pencil {
            return emit_part(b, last, now, Part { pts: piece, touch, ..Default::default() });
        }
        if stage.get() > 0 {
            // A strip at the rim counts here with its full height: going down
            // into it is an entry too.
            let mut touch = touch;
            for i in 0..piece.len() {
                touch[i] = touch[i].max(touches_in(now, piece[i]));
                if i > 0 {
                    let mid = piece[i - 1].lerp(piece[i], 0.5);
                    let over = touches_in(now, mid) - mid.z;
                    touch[i - 1] = touch[i - 1].max(piece[i - 1].z + over);
                    touch[i] = touch[i].max(piece[i].z + over);
                }
            }
            let over: Vec<f64> = piece.iter().zip(&touch).map(|(q, t)| t - q.z).collect();
            let slope = CORNER_SHARE * slope;
            let mut turns = turns_to_climb(&piece, &over, slope);
            // No short piece of its own: there is no room on it to get down.
            if let Some(t) = &mut turns {
                let room = 2 * (LAYER_PAD_MM / dx).ceil() as usize;
                while let Some(k) = (1..t.len()).find(|&k| t.len() > 2 && t[k] - t[k - 1] < room) {
                    let n = t.len();
                    match k {
                        1 => t.drain(1..2),
                        k if k + 1 == n => t.drain(k - 1..k),
                        k => t.drain(k - 1..=k),
                    };
                }
            }
            // Layers follow what stands there: they too go down its steps.
            let layered = |i: usize| i * 2 <= (LAYER_PAD_MM / dx).ceil() as usize || touch[i] - piece[i].z > limit;
            let stepped = (1..piece.len()).any(|i| layered(i) && touch[i] - piece[i].z > START_LEFT_MM && (touch[i] - touch[i - 1]).abs() > slope * dx);
            let climbs = (turns.is_some() || stepped) && stage.get() == 1;
            for w in turns.unwrap_or_else(|| vec![0, piece.len() - 1]).windows(2) {
                let (mut pts, mut touch) = (piece[w[0]..=w[1]].to_vec(), touch[w[0]..=w[1]].to_vec());
                if (climbs || stage.get() > 1) && w[1] - w[0] + 1 < piece.len() && pts[0].z > pts[pts.len() - 1].z {
                    pts.reverse();
                    touch.reverse();
                }
                emit_part(b, last, now, Part { pts, touch, climbs, ..Default::default() });
            }
            return;
        }
        for part in part_at_walls(&piece, &touch, dx, limit, tip_at, |q| touches_in(now, q) - q.z) {
            emit_part(b, last, now, part);
        }
    };
    // What stands above the tip on an inner edge, there and half way to the
    // next point, for layers of `limit`.
    let over_line = |l: &[DVec3], limit: f64| {
        let above = |q: DVec3| match rest {
            Some(hf) => over_tip(hf, hf.world_tip_to_field(frame.world(q)), r, &Limits { limit, ..lim }),
            None => stock_top - q.z,
        };
        let mut over: Vec<f64> = l.iter().map(|q| above(*q).max(0.0)).collect();
        for i in 1..l.len() {
            let m = above(l[i - 1].lerp(l[i], 0.5));
            over[i - 1] = over[i - 1].max(m);
            over[i] = over[i].max(m);
        }
        over
    };
    let mut lines: Vec<(Vec<DVec3>, bool)> = lines
        .into_iter()
        .flat_map(|l| {
            let over = over_line(&l, limit);
            uphill(l, &over, slope)
        })
        .collect();
    let begin = (b.points.len(), b.notes.len(), b.in_entry);
    let mut last: Option<DVec3> = None;
    let mut any = false;
    // A pointed tool first goes up the flanks through all that stands there.
    // What the engagement guard refuses in that (the field shows more on a
    // steep flank than the row's samples) is cut in thin layers instead.
    // An inner edge refused in thin layers too (no room on it to go down
    // through what stands there) is left out.
    let mut dropped = 0;
    let mut given_up = false;
    loop {
        // Pieces between the rows: the nearest next, from its nearer end.
        let mut loose: Vec<(Vec<DVec3>, Vec<f64>)> = Vec::new();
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
            if between {
                loose.extend(pieces.into_iter().filter(|p| p.0.len() > 1));
                continue;
            }
            for (piece, touch) in pieces {
                // A single place at the region's border (the row grazes a corner
                // of a surface turned on the table) with more over it than the
                // limit: no way to go down in layers there. The row gets a
                // run-up on both sides, never below that place nor in the part.
                // On a relief a flat cutter needs one at its corner too (rows
                // at an angle): it has no way to ramp down there.
                let most = if region.is_some() { limit } else if ball.is_none() && !pointed { START_LEFT_MM } else { f64::INFINITY };
                // Refused there, a row of a few places as well.
                let n = (LAYER_PAD_MM / dx).ceil() as usize;
                let few = if stage.get() > 0 && ball.is_none() && !pointed { n } else { 1 };
                let (piece, touch) = if piece.len() <= few && touch[0] - piece[0].z > most {
                    let on = if piece[0].x > piece[piece.len() - 1].x { -dx } else { dx };
                    let beyond = |at: DVec3, by: f64| {
                        let x = at.x + by * on;
                        DVec3::new(x, at.y, drop(x, at.y).map_or(at.z, |z| z.max(at.z)))
                    };
                    let (first, end) = (piece[0], piece[piece.len() - 1]);
                    let mut run: Vec<DVec3> = (1..=n).rev().map(|i| beyond(first, -(i as f64))).collect();
                    run.extend(&piece);
                    run.extend((1..=n).map(|i| beyond(end, i as f64)));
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
        while !loose.is_empty() {
            let from = last.unwrap_or(loose[0].0[0]).truncate();
            let far = |p: &DVec3| p.truncate().distance_squared(from);
            let ends = |p: &(Vec<DVec3>, Vec<f64>)| (far(&p.0[0]), far(&p.0[p.0.len() - 1]));
            let k = (0..loose.len()).min_by(|a, b| {
                let ((a0, a1), (b0, b1)) = (ends(&loose[*a]), ends(&loose[*b]));
                a0.min(a1).total_cmp(&b0.min(b1))
            });
            let (mut piece, mut touch) = loose.swap_remove(k.unwrap_or(0));
            if far(&piece[piece.len() - 1]) < far(&piece[0]) {
                piece.reverse();
                touch.reverse();
            }
            emit(b, &mut last, rest, piece, touch);
            any = true;
        }
        // The nearest inner edge next, from its nearer end (a closed one from
        // its nearest point).
        let layer = ways[stage.get()].1;
        let mut left: Vec<_> = lines.iter().cloned().enumerate().map(|(n, (l, up))| (over_line(&l, layer), l, up, n)).map(|(o, l, up, n)| (l, o, up, n)).collect();
        if left.iter().flat_map(|l| &l.1).filter(|o| **o > layer).map(|o| o / layer).sum::<f64>() > MAX_LAYER_SAMPLES {
            left.iter_mut().flat_map(|l| &mut l.1).for_each(|o| *o = 0.0);
        }
        let mut starts: Vec<(usize, usize)> = Vec::new();
        while !left.is_empty() {
            let from = last.unwrap_or(left[0].0[0]).truncate();
            let closed = |l: &[DVec3]| l.len() > 3 && l[0].truncate().distance(l[l.len() - 1].truncate()) < 1e-6;
            let (k, i) = (0..left.len())
                .flat_map(|k| {
                    let (l, up) = (&left[k].0, left[k].2);
                    let all = !up && closed(l);
                    (0..l.len()).filter(move |i| all || *i == 0 || (!up && *i + 1 == l.len())).map(move |i| (k, i))
                })
                .min_by(|a, b| left[a.0].0[a.1].truncate().distance_squared(from).total_cmp(&left[b.0].0[b.1].truncate().distance_squared(from)))
                .unwrap_or((0, 0));
            let (mut line, mut over, up, n) = left.swap_remove(k);
            starts.push((b.points.len(), n));
            if !up && closed(&line) {
                line.pop();
                let end = over.pop().unwrap_or(0.0);
                over[0] = over[0].max(end);
                let at = i % line.len();
                line.rotate_left(at);
                over.rotate_left(at);
                line.push(line[0]);
                over.push(over[0]);
            } else if i > 0 {
                line.reverse();
                over.reverse();
            }
            let mut touch: Vec<f64> = line.iter().zip(&over).map(|(q, o)| q.z + o).collect();
            if ways[stage.get()].2 {
                let step = |i: usize| slope * (line[i] - line[i - 1]).truncate().length();
                for i in 1..line.len() {
                    touch[i] = touch[i].max(touch[i - 1] - step(i));
                }
                for i in (1..line.len()).rev() {
                    touch[i - 1] = touch[i - 1].max(touch[i] - step(i));
                }
            }
            emit(b, &mut last, rest, line, touch);
            any = true;
        }
        if let Some(hf) = rest.filter(|_| region.is_none() && !job.pencil && !matches!(pass, Pass::First(_) | Pass::Between(_))) {
            // A cone beside the outline: its flank clears the relief's top.
            let beside = match cutter {
                Cutter::Cone { cone, .. } => cone.radius_at(top - (ground + allow), r),
                Cutter::Round { .. } => r,
            };
            let round = Outline { map: &map, r, beside, stepover: so, dx, z: ground + allow, lim, rest_only: job.rest_finish };
            on_outline.set(ball.is_none() && !pointed && stage.get() > 0);
            any |= round.cut(b, &mut last, hf, &emit);
            on_outline.set(false);
        }
        let refused = |b: &PathBuilder| {
            rest.and_then(|hf| {
                let tp = crate::cam::toolpath::Toolpath::new(crate::scene::object_id::ToolpathId(0), "", b.points[begin.0..].to_vec());
                let guard = crate::cam::engagement_guard::GuardParams {
                    tool_radius: r,
                    stepdown: job.stepdown,
                    profile,
                    tool_axis_world: frame.z,
                    removal_step: hf.cell_size_xy().0.max(0.02),
                    allow_plunge: false,
                    max_ramp_tan: 0.0,
                    helix_min_ratio: 0.0,
                    helix_max_ratio: None,
                    outside_clearance: job.entry.outside_clearance_mm(job.tool.diameter),
                    thread_ring: None,
                    row_depth: None,
                    strip_depth: Some(lim.strip),
                }
                .with_tool_limits(&job.tool);
                crate::cam::engagement_guard::check_toolpath_engagement(&tp, hf, &guard).map(|v| v.at_world)
            })
        };
        let more = stage.get() + 1 < ways.len();
        // A flat cutter's row: refused every way, the plain rows stand (the
        // check afterwards decides).
        let flat = ball.is_none() && !pointed && !job.pencil;
        let judged = if flat { !given_up } else { more || !lines.is_empty() };
        let at = if any && judged { refused(b) } else { None };
        given_up |= flat && at.is_some() && !more;
        if let Some(at) = at.filter(|_| more || given_up || (dropped < MAX_LEFT_OUT && !lines.is_empty())) {
            if more {
                stage.set(stage.get() + 1);
            } else if given_up {
                stage.set(0);
            } else {
                // The edge whose cut comes closest to the refused place.
                let near = b.points[begin.0..].iter().enumerate().min_by(|p, q| p.1.position.distance_squared(at).total_cmp(&q.1.position.distance_squared(at)));
                let k = near.map_or(0, |(k, _)| begin.0 + k);
                let n = starts.iter().rev().find(|s| s.0 <= k).or(starts.first()).map_or(0, |s| s.1);
                lines.remove(n);
                dropped += 1;
                stage.set(0);
            }
            b.points.truncate(begin.0);
            b.notes.truncate(begin.1);
            b.in_entry = begin.2;
            (last, any) = (None, false);
            continue;
        }
        break;
    }
    if dropped > 0 {
        if !any {
            return Err(ToolpathGenError::InvalidContour(t!("toolpath_gen.inner_edges_no_entry", name = job.tool.name)));
        }
        b.notes.push(t!("toolpath_gen.inner_edges_left_out", n = dropped));
    }
    if !any {
        return Err(if job.rest_finish && rest.is_some() {
            ToolpathGenError::InvalidContour(t!("toolpath_gen.relief_no_rest", name = job.tool.name, min = format!("{rest_min:.1}")))
        } else {
            ToolpathGenError::EmptyPath
        });
    }
    if let Some(p) = last {
        b.rapid_local(DVec3::new(p.x, p.y, safe));
    }
    Ok(())
}

/// An inner edge (tip points, material above them) as it is cut: whole, in
/// either direction (`false`), or where it goes down through material more
/// steeply than an entry may (`slope`), in pieces from their lower end up
/// (`true`).
fn uphill(line: Vec<DVec3>, over: &[f64], slope: f64) -> Vec<(Vec<DVec3>, bool)> {
    let Some(turns) = turns_to_climb(&line, over, slope) else { return vec![(line, false)] };
    turns
        .windows(2)
        .map(|w| {
            let mut l = line[w[0]..=w[1]].to_vec();
            if l[0].z > l[l.len() - 1].z {
                l.reverse();
            }
            (l, true)
        })
        .collect()
}

/// Where a line with a steep stretch in the material is parted so that each
/// piece goes only up or only down (its ends included). `None`: no such
/// stretch.
fn turns_to_climb(line: &[DVec3], over: &[f64], slope: f64) -> Option<Vec<usize>> {
    let left = 0.5 * crate::cam::engagement_guard::DEPTH_TOL_MM;
    let steep = |i: usize| {
        let d = line[i] - line[i - 1];
        over[i].max(over[i - 1]) > left && d.z.abs() > slope * d.truncate().length()
    };
    if !(1..line.len()).any(steep) {
        return None;
    }
    // The turns between up and down, small ones left out.
    let mut turns = vec![0];
    let (mut high, mut low) = (0, 0);
    let mut going = 0;
    for i in 1..line.len() {
        if line[i].z > line[high].z {
            high = i;
        }
        if line[i].z < line[low].z {
            low = i;
        }
        if going <= 0 && line[i].z - line[low].z > TURN_LEFT_OUT_MM {
            turns.push(low);
            (going, high) = (1, i);
        } else if going >= 0 && line[high].z - line[i].z > TURN_LEFT_OUT_MM {
            turns.push(high);
            (going, low) = (-1, i);
        }
    }
    turns.push(line.len() - 1);
    turns.dedup();
    Some(turns)
}

/// The way round a relief's outline after the rows ([`super::relief_outline`]).
struct Outline<'a> {
    map: &'a TopMap,
    r: f64,
    /// Distance of the innermost loop from the outline.
    beside: f64,
    stepover: f64,
    dx: f64,
    /// Tip height: the ground beside the relief.
    z: f64,
    lim: Limits,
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
            hf.apply_toolpath_append_with_profile_ex(&done, 1.0, self.r, hf.cell_size_xy().0.max(0.02), self.lim.profile, Some(frame.z));
            seen = b.points.len();
            let above = |q: DVec3| {
                let f = hf.world_tip_to_field(frame.world(q));
                over_tip(&hf, f, self.r, &self.lim)
            };
            let mut left = field.loops(self.beside + k as f64 * width, self.dx);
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
                if over.iter().all(|o| *o <= REST_MIN_MM) || over.iter().map(|o| o / self.lim.limit).sum::<f64>() > MAX_OUTLINE_SAMPLES {
                    continue;
                }
                let mut z: Vec<Option<f64>> = vec![Some(self.z); pts.len()];
                if self.rest_only {
                    keep_rest(&mut z, &over, self.dx, REST_PAD_MM, REST_MIN_MM);
                }
                // A piece begins and ends over the stock: beside it there is
                // nothing to cut, and no descent next to its edge.
                let on_stock = |q: &DVec3| {
                    let f = hf.world_tip_to_field(frame.world(*q));
                    crate::cam::engagement_guard::touch_height(&hf, f.x, f.y, self.r, self.lim.profile).is_some()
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
    let map = TopMap::shared(&local).ok_or(ToolpathGenError::EmptyPath)?;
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
        let legs = row_legs(&z, &mut c, dx, 1.0, 0.24, LAYER_PAD_MM, None);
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
        let legs = row_legs(&z, &mut c, dx, 1.0, 0.24, LAYER_PAD_MM, None);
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

    /// 2026-12-27: a pointed tool takes a groove's rest going up its flanks,
    /// down them only in thin layers — few legs, no steep way in.
    #[test]
    fn a_pointed_tool_takes_the_rest_going_up() {
        let (dx, limit, slope, point) = (0.1, 0.09, 0.238, 0.5);
        let z: Vec<f64> = (0..=60).map(|i| (i as f64 * dx - 3.0).abs()).collect();
        let was: Vec<f64> = z.iter().enumerate().map(|(i, z)| z + if (20..=40).contains(&i) { 0.45 } else { 0.0 }).collect();
        let mut c = was.clone();
        let legs = row_legs(&z, &mut c, dx, limit, slope, POINT_PAD_MM, Some(point));
        let thin = row_legs(&z, &mut was.clone(), dx, limit, slope, POINT_PAD_MM, None).len();
        assert!(legs.len() < thin, "{} legs, {thin} in thin layers", legs.len());
        eprintln!("{} legs, {thin} in thin layers", legs.len());
        let mut left = was;
        for leg in &legs {
            let mut run: Option<(f64, usize)> = None;
            let before = left.clone();
            for w in leg.windows(2) {
                let ((i, a), (k, b)) = (w[0], w[1]);
                assert!(b >= z[k] - 1e-9 && before[k] - b <= point + 1e-9);
                if b < a - 1e-9 {
                    let (z0, s) = *run.get_or_insert((a, i));
                    let d = before[k].min(z0) - b;
                    assert!(d <= limit + 1e-9 || d <= 0.25 * dx * k.abs_diff(s) as f64, "{d} at {k}");
                } else {
                    run = None;
                }
            }
            leg.iter().for_each(|&(k, h)| left[k] = left[k].min(h));
        }
        assert!(left.iter().zip(&z).all(|(l, z)| (l - z).abs() <= limit + 1e-9), "all taken");
        assert!(left.iter().zip(&z).filter(|(l, z)| *l - *z > 1e-9).count() <= 4, "{left:?}");
    }

    /// A V-shaped edge full of material is cut from the bottom up on both
    /// sides, a finished or gentle one in one go.
    #[test]
    fn steep_edges_are_cut_going_up() {
        let v: Vec<DVec3> = (-10..=10_i32).map(|i| DVec3::new(0.4 * i as f64, 0.0, 0.4 * i.abs() as f64)).collect();
        let up = uphill(v.clone(), &[1.0; 21], 0.24);
        assert_eq!(up.len(), 2);
        for (l, fixed) in &up {
            assert!(*fixed && l.len() == 11 && l[0].z == 0.0 && l[10].z == 4.0, "{l:?}");
        }
        assert_eq!(uphill(v, &[0.0; 21], 0.24).len(), 1);
        let flat: Vec<DVec3> = (0..20).map(|i| DVec3::new(0.4 * i as f64, 0.0, 0.05 * i as f64)).collect();
        assert_eq!(uphill(flat, &[1.0; 20], 0.24).len(), 1);
    }

    #[test]
    fn rest_rows_keep_only_what_stands() {
        let mut row = vec![Some(1.0); 20];
        row[11] = None;
        let mut over = vec![0.05; 20];
        over[10] = 0.3;
        keep_rest(&mut row, &over, 0.4, REST_PAD_MM, REST_MIN_MM);
        let kept: Vec<usize> = (0..20).filter(|&i| row[i].is_some()).collect();
        assert_eq!(kept, [8, 9, 10, 12]);
    }

    #[test]
    fn simplify_keeps_corners_and_drops_straight_points() {
        let pts: Vec<DVec3> = (0..=10).map(|i| DVec3::new(i as f64, 0.0, if i <= 5 { 0.0 } else { (i - 5) as f64 })).collect();
        let s = simplify(&pts, 1e-6);
        assert_eq!(s, vec![pts[0], pts[5], pts[10]]);
    }

    /// 2026-12-27: a crest between two samples: a 20° point led straight from
    /// one to the next would cut its top off.
    #[test]
    fn a_pointed_cutter_goes_over_a_crest_between_two_samples() {
        let tip = |i: f64| Some(5.0 - (i - 2.5).abs() * 0.1 / 0.176);
        let mut row: Vec<Option<f64>> = (0..6).map(|i| tip(i as f64)).collect();
        lift_over_crests(&mut row, tip);
        for k in 0..=50 {
            let (i, t) = ((k / 10).min(4), k as f64 / 10.0 - (k / 10).min(4) as f64);
            let z = row[i].unwrap() * (1.0 - t) + row[i + 1].unwrap() * t;
            assert!(z >= tip(i as f64 + t).unwrap() - 1e-9, "{k}: {z}");
        }
        assert!((row[0].unwrap() - tip(0.0).unwrap()).abs() < 1e-9, "a straight flank stays");
    }

    /// 2026-12-27: which tools finish a relief, and how far apart a pointed
    /// one's rows lie.
    #[test]
    fn a_pointed_tool_is_taken_by_its_cone() {
        use crate::cam::tool::{CuttingToolSpec, ToolKind as K};
        let tool = |kind, angle: Option<f64>, tip: f64, rc: f64, flute: f64| CuttingToolSpec {
            kind,
            tip_angle_deg: angle,
            tip_diameter: tip,
            corner_radius: rc,
            flute_length: flute,
            ..CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(1), "T", 3.175)
        };
        let point = tool(K::ChamferMill, Some(20.0), 0.1, 0.0, 8.5);
        let Ok(Cutter::Cone { r, cone }) = finishing_cutter(&point) else { panic!("a cone") };
        assert!((r - 1.5875).abs() < 1e-9 && (cone.height_at(1.05) - 1.0 / 10.0_f64.to_radians().tan()).abs() < 1e-3);
        assert_eq!(cone_stepover(&point), Some(0.11));
        assert!(cone_ridge(&point, 0.79).is_some_and(|(h, so)| h > 1.5 && so == 0.11) && cone_ridge(&point, 0.11).is_none());
        let taper = tool(K::TaperMill, Some(5.0), 0.0, 0.25, 15.0);
        assert!(matches!(finishing_cutter(&taper), Ok(Cutter::Cone { .. })));
        assert_eq!(cone_stepover(&taper), Some(0.3));
        // Wider than its Ø above, no angle, no milling cutter.
        assert!(finishing_cutter(&tool(K::TaperMill, Some(5.0), 0.0, 0.25, 40.0)).is_err());
        assert!(finishing_cutter(&tool(K::ChamferMill, None, 0.1, 0.0, 8.5)).is_err());
        assert!(finishing_cutter(&tool(K::Drill, Some(118.0), 0.0, 0.0, 20.0)).is_err());
        assert_eq!(cone_stepover(&tool(K::BallMill, None, 0.0, 1.5, 10.0)), None);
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
            cleared: None,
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
            beside: 3.0,
            stepover: 1.0,
            dx: 0.4,
            z: 0.0,
            lim: Limits { profile: RemovalProfile::BallNose, limit: 1.0, strip: 12.0 },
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

    /// Exact heights on a row: over a crest between two samples both stand as
    /// much higher as the straight line would cut it; at a wall they keep
    /// the map's height; gaps stay gaps.
    #[test]
    fn exact_heights_keep_off_crests_and_walls() {
        // A crest of 0.02 at 1.5, a wall up to 5 at 4.6, nothing at 7.
        let tip = |i: f64| (i < 6.5).then(|| if i > 4.6 { 5.0 } else { 0.02 * (1.0 - 2.0 * (i - 1.5).abs()).max(0.0) });
        let mut z = [Some(0.1), Some(0.1), Some(0.1), Some(0.1), Some(0.1), Some(5.1), Some(5.1), None];
        settle(&mut z, tip);
        let want = [Some(0.0), Some(0.02), Some(0.02), Some(0.0), Some(0.1), Some(5.1), Some(5.0), None];
        assert!(z.iter().zip(&want).all(|(a, b)| match (a, b) { (Some(a), Some(b)) => (a - b).abs() < 1e-9, _ => a.is_none() && b.is_none() }), "{z:?}");
        // Where nothing exact is known the map's height stays.
        let mut z = [Some(0.1), Some(0.2)];
        settle(&mut z, |_| None);
        assert_eq!(z, [Some(0.1), Some(0.2)]);
    }
}

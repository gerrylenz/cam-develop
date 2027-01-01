//! Concrete 2.5D cutting strategies.

use crate::geometry::portable::PlaneLength;
use crate::geometry::polygon;
use super::keepout::{
    KeepOut, clip_hline_around_keepouts, clip_vline_around_keepouts, inside_keepout, keepouts_xy,
    segment_hits_keepout,
};
use super::detour::{Boxed, push_out_of_keepouts};
use super::links::PocketLinker;
use super::poly_offset::{
    offset_closed_xy, offset_closed_xy_inward_multi, offset_closed_xy_multi,
};

/// M45: largest ring by absolute area (one connected region; the others stay
/// unmachined and show as rest material — never a self-intersecting raw offset).
fn largest_ring(rings: Vec<Vec<(f64, f64)>>) -> Vec<(f64, f64)> {
    rings
        .into_iter()
        .filter(|r| r.len() >= 4)
        .max_by(|a, b| {
            polygon::signed_area(a)
                .abs()
                .partial_cmp(&polygon::signed_area(b).abs())
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .unwrap_or_default()
}
use super::cam_region::{CamRegion, RegionOrigin, RegionUnknown, Ring, oriented};
use super::region::clip_hline_to_polygon;
use super::{
    PathBuilder, ToolpathGenError, clearance, cut_depth, face_region_polygon,
    face_xy_tool_center_bounds, half_extents, stepdown, stepover, stock_overhang_local,
    stock_region_polygon, stock_xy_tool_center_bounds, tool_radius,
};
use crate::cam::feature::FeatureKind;
use crate::cam::heightfield::HeightField;
use crate::cam::operations::{OperationKind, RoughFinish};
use crate::cam::toolpath::{MotionType, MoveRole};
use crate::cam::toolpath_job::ToolpathJobSpec;
use glam::DVec3;
use std::f64::consts::PI;

/// Next layer below `z`: one stepdown, ending on `z_final`. A remainder below
/// the numeric noise (the depth is a multiple of the stepdown) is no layer.
pub(crate) fn next_layer(z: f64, stepdown: f64, z_final: f64) -> f64 {
    const NOISE_MM: f64 = 1e-6;
    let next = z - stepdown;
    if next < z_final + NOISE_MM { z_final } else { next }
}

/// Floor-origin axial range: CutFrame origin on the pocket/slot floor, +Z = approach.
///
/// Material to remove lies **above** the floor. Layers run from stock top (or at
/// least feature depth) down to `z_final = 0` (floor). Cutting to `−depth` would
/// overcut below the CAD floor (Phase 9.4).
pub(crate) fn floor_origin_axial_range(job: &ToolpathJobSpec, b: &PathBuilder) -> (f64, f64) {
    let z_stock = floor_origin_stock_top(job, b);
    // Material already removed by earlier operations (accepted 2026-12-05):
    // the first layer starts below the highest material left in the
    // feature's outline (session, cumulative material field), never above
    // the stock and never below the floor.
    let z_top = match job.feature.material_top_axis {
        Some(s) => z_stock.min((s - b.frame.origin.dot(b.frame.z)).max(0.0)),
        None => z_stock,
    };
    (z_top, 0.0)
}

/// Stock top above the floor of a floor-origin job (local Z): the first
/// layer without material information, and the base of its retract.
fn floor_origin_stock_top(job: &ToolpathJobSpec, b: &PathBuilder) -> f64 {
    let overhang = stock_overhang_local(job, &b.frame);
    // At least 0.2 only without a stock above the floor to go by.
    let depth = if overhang > 1e-6 { cut_depth(job) } else { cut_depth(job).max(0.2) };
    overhang.max(depth)
}

/// Retract of a floor-origin job: above the stock as before — the start
/// lowered to the material left does not lower it.
pub(crate) fn floor_origin_retract(job: &ToolpathJobSpec, b: &PathBuilder) -> f64 {
    retract_z_with_stock(job, floor_origin_stock_top(job, b))
}

pub(crate) fn uses_floor_origin_axial(job: &ToolpathJobSpec) -> bool {
    matches!(
        job.operation_kind,
        OperationKind::PocketMilling | OperationKind::SlotMilling | OperationKind::Engraving | OperationKind::VCarving
    ) || (job.operation_kind == OperationKind::ContourMilling
        && matches!(job.feature.kind, FeatureKind::Pocket | FeatureKind::Slot))
}

/// Local retract Z: clearance above cut plane, plus max boss height so rapids clear islands.
fn retract_z(job: &ToolpathJobSpec) -> f64 {
    let boss_h = job
        .islands
        .iter()
        .map(|i| i.height)
        .chain(job.facing_obstacle_polys.iter().map(|p| p.height))
        .fold(0.0_f64, f64::max);
    clearance(job) + boss_h.max(0.0)
}

/// Retract clears islands and stock top above the face plane.
pub(crate) fn retract_z_with_stock(job: &ToolpathJobSpec, z_top: f64) -> f64 {
    retract_z(job).max(z_top + clearance(job))
}

/// True when helix/ramp at local origin would collide with a keep-out.
pub(crate) fn center_blocked_by_island(job: &ToolpathJobSpec, b: &PathBuilder) -> bool {
    let kos = keepouts_xy(job, b);
    inside_keepout(0.0, 0.0, &kos)
}

/// Highest remaining stock top in cut-frame local Z under the tool disk over the
/// face tool-center bounds.
///
/// M36: maximum (not median) — no layer may engage more than the stepdown.
fn face_remaining_z_top(job: &ToolpathJobSpec, b: &PathBuilder, rest: &HeightField) -> Option<f64> {
    let (x0, x1, y0, y1) = face_xy_tool_center_bounds(job, &b.frame);
    if !x0.is_finite() || !x1.is_finite() || !y0.is_finite() || !y1.is_finite() {
        return None;
    }
    // Only tool centres the rows can reach (face region, outside the grown
    // keep-outs): material over a keep-out (e.g. stock above a boss) is never
    // cut and must not lift the first layer (was: the whole bounding box).
    let region = face_region_polygon(job, &b.frame);
    let keepouts = keepouts_xy(job, b);
    let reachable = |x: f64, y: f64| {
        let in_region = region.len() < 3
            || super::region::point_in_poly(x, y, &region)
            || super::poly_offset::dist_point_to_poly_boundary(x, y, &region) <= 1e-6;
        in_region && !inside_keepout(x, y, &keepouts)
    };
    let nx = 24usize;
    let ny = 24usize;
    let mut heights: Vec<f64> = Vec::with_capacity((nx + 1) * (ny + 1));
    for iy in 0..=ny {
        let ty = iy as f64 / ny as f64;
        let y = y0 + (y1 - y0) * ty;
        for ix in 0..=nx {
            let tx = ix as f64 / nx as f64;
            let x = x0 + (x1 - x0) * tx;
            if !reachable(x, y) {
                continue;
            }
            // M36: material under the whole tool disk, not only its centre.
            let r = tool_radius(job);
            for k in 0..=8 {
                let (dx, dy) = if k == 8 {
                    (0.0, 0.0)
                } else {
                    let a = k as f64 * std::f64::consts::TAU / 8.0;
                    (r * a.cos(), r * a.sin())
                };
                let world = b.frame.world(DVec3::new(x + dx, y + dy, 0.0));
                let tip_f = rest.world_tip_to_field(world);
                if let Some(top) = rest.sample_z(tip_f.x, tip_f.y) {
                    heights.push(top);
                }
            }
        }
    }
    if heights.is_empty() {
        return None;
    }
    // M36: the first layer must start at the HIGHEST remaining material under
    // the face (a median let single layers cut deeper than the stepdown where
    // more stock remained). Air layers are dropped later by the engagement filter.
    heights
        .iter()
        .copied()
        .fold(None, |m: Option<f64>, h| Some(m.map_or(h, |m| m.max(h))))
}

/// M46 — highest remaining material (CutFrame-local z) under a tool disk of
/// radius `r` centred at each local XY point. `None` when any sample is
/// unknown (outside the field / tilted field): unknown is never treated as
/// clear — the caller then keeps its stock-based start.
pub(crate) fn rest_top_under(
    b: &PathBuilder,
    rest: &HeightField,
    centres: &[(f64, f64)],
    r: f64,
) -> Option<f64> {
    rest_top_under_ex(b, rest, centres, r, false)
}

/// `off_field_is_air`: samples beside the field (outside the stock) count
/// as no material instead of making the whole answer unknown — for an outer
/// contour, whose ring runs partly beside the stock.
pub(crate) fn rest_top_under_ex(
    b: &PathBuilder,
    rest: &HeightField,
    centres: &[(f64, f64)],
    r: f64,
    off_field_is_air: bool,
) -> Option<f64> {
    if centres.is_empty() || rest.field_height_axis().dot(b.frame.z) < 0.999_999 {
        return None;
    }
    let mut top = f64::NEG_INFINITY;
    for &(cx, cy) in centres {
        for ring in [0.0, 0.5, 1.0] {
            let n = if ring == 0.0 { 1 } else { 8 };
            for k in 0..n {
                let a = k as f64 * std::f64::consts::TAU / 8.0;
                let world = b.frame.world(DVec3::new(
                    cx + ring * r * a.cos(),
                    cy + ring * r * a.sin(),
                    0.0,
                ));
                let f = rest.world_tip_to_field(world);
                let h = match rest.sample_z(f.x, f.y) {
                    Some(h) => h,
                    // Beside the field (outside the stock): no material.
                    None if off_field_is_air => continue,
                    None => return None,
                };
                let top_world = match rest.frame {
                    Some(fr) => fr.world(DVec3::new(f.x, f.y, h)),
                    None => DVec3::new(f.x, f.y, h),
                };
                top = top.max((top_world - b.frame.origin).dot(b.frame.z));
            }
        }
    }
    // Nothing under the tool on the field at all: unknown, not "no material".
    top.is_finite().then_some(top)
}

/// M46 — points along a polyline every `step` (incl. vertices).
fn sample_polyline(pts: &[(f64, f64)], step: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for w in pts.windows(2) {
        let (a, c) = (w[0], w[1]);
        let l = (c.0 - a.0).plane_len(c.1 - a.1);
        let n = ((l / step.max(0.05)).ceil() as usize).max(1);
        for i in 0..n {
            let t = i as f64 / n as f64;
            out.push((a.0 + (c.0 - a.0) * t, a.1 + (c.1 - a.1) * t));
        }
    }
    if let Some(&p) = pts.last() {
        out.push(p);
    }
    out
}

/// One layer of Planfräsen: height (cut-local Z, 0 = face plane) and
/// whether it is a finishing stepdown.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct FaceLayer {
    pub z: f64,
    pub finish: bool,
}

/// Planfräsen layers from `z_top` down to `z_final`: the last `passes`
/// layers take `step` each (finishing stepdowns — only as many as there is
/// material for); above them roughing in equal layers of at most `ap`.
/// Nothing above the plane: one layer on it.
pub(crate) fn face_layers(z_top: f64, z_final: f64, ap: f64, passes: u32, step: f64) -> Vec<FaceLayer> {
    const EPS: f64 = 1e-6;
    let n = if step > EPS { passes } else { 0 };
    let h = z_top - z_final;
    if h <= EPS {
        return vec![FaceLayer { z: z_final, finish: n > 0 }];
    }
    let nf = if n == 0 { 0 } else { ((h / step - 1e-9).ceil().max(1.0) as u32).min(n) };
    let z_rough_end = z_final + nf as f64 * step;
    let mut out = Vec::new();
    let hr = z_top - z_rough_end;
    if hr > EPS {
        let k = (hr / ap.max(0.05) - 1e-9).ceil().max(1.0) as usize;
        let t = hr / k as f64;
        for i in 1..=k {
            let z = if i == k { z_rough_end } else { z_top - t * i as f64 };
            out.push(FaceLayer { z, finish: false });
        }
    }
    for i in (0..nf).rev() {
        out.push(FaceLayer { z: z_final + i as f64 * step, finish: true });
    }
    out
}

/// Planfräsen: roughing down to the finished plane in equal layers of at
/// most the stepdown; the last layers optionally as finishing stepdowns
/// (`job.finish` floor passes × floor step). Patterns: spiral, zig-zag,
/// trochoidal. The roughing layers run on the roughing job (Stock-Räumen
/// semantics: region of the outermost face, obstacle set, void mask); with
/// obstacles in that region, and for the trochoidal pattern, they are
/// cleared by the adaptive core — rows past an island would cut its shadow
/// as a full slot. Layers start at the remaining material. Returns `true`
/// when the adaptive core cut (the row air filter must not trim it).
pub(crate) fn face_milling(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&HeightField>,
) -> Result<bool, ToolpathGenError> {
    use crate::cam::operations::{FacePattern, FinishPasses};
    let z_stock = stock_overhang_local(job, &b.frame);
    let rough_job = job.face_rough_job.as_deref();
    let top_job = rough_job.unwrap_or(job);
    // Rest-aware top: never plan layers above material that is already gone.
    // Cap by virgin stock overhang; floor at 0 (face plane).
    let z_top = match rest {
        Some(hf) => face_remaining_z_top(top_job, b, hf).unwrap_or(z_stock).min(z_stock).max(0.0),
        None => z_stock,
    };
    let z_final = if job.face_floor_at_plane { 0.0 } else { -cut_depth(job).max(0.2) };
    let ap = stepdown(job).max(0.2);
    let layers = face_layers(z_top, z_final, ap, job.finish.floor_passes, job.finish.floor_step);
    let rough: Vec<f64> = layers.iter().filter(|l| !l.finish).map(|l| l.z).collect();
    let finish: Vec<f64> = layers.iter().filter(|l| l.finish).map(|l| l.z).collect();
    let rough_end = rough.last().copied().unwrap_or(z_top);
    // Equal roughing thickness (the adaptive core steps by its stepdown).
    let rough_t = if rough.is_empty() { ap } else { ((z_top - rough_end) / rough.len() as f64).max(0.05) };

    // Nothing above the plane (no stock, or already cleared): one pass on
    // the plane with the Planfräsen rows (the adaptive core has no layer).
    let skim = z_top <= z_final + 1e-6;
    if job.face_pattern == FacePattern::Trochoidal && !skim {
        // Every layer with the adaptive core; the finishing stepdowns are its
        // floor passes at the end.
        let mut tj = top_job.clone();
        tj.operation_kind = OperationKind::AdaptiveClearing;
        tj.face_rough_job = None;
        tj.depth = 0.0;
        tj.floor_allowance = 0.0;
        tj.stepdown = rough_t;
        tj.finish = FinishPasses {
            floor_passes: finish.len() as u32,
            floor_step: job.finish.floor_step,
            wall_passes: 0,
            wall_step: 0.0,
        };
        adaptive_clear_engaged(&tj, b, rest)?;
        return Ok(true);
    }

    let mut adaptive = false;
    if !rough.is_empty() {
        match rough_job {
            _ if skim => face_emit_layers(job, b, &rough, z_top, z_top)?,
            Some(rj) if !keepouts_xy(rj, b).is_empty() => {
                let mut rj = rj.clone();
                rj.face_rough_job = None;
                // Marks the layers of Planfräsen, as above (mitred keep-outs).
                rj.face_pattern = FacePattern::Trochoidal;
                rj.depth = 0.0;
                rj.floor_allowance = (rough_end - z_final).max(0.0);
                rj.finish = FinishPasses::default();
                rj.stepdown = rough_t;
                face_rough_adaptive(&rj, b, rest)?;
                adaptive = true;
            }
            Some(rj) => face_emit_layers(rj, b, &rough, z_top, z_top)?,
            None => face_emit_layers(job, b, &rough, z_top, z_top)?,
        }
    }
    if !finish.is_empty() {
        face_emit_layers(job, b, &finish, z_top, rough_end)?;
    }
    Ok(adaptive)
}

/// Roughing layers of Planfräsen around obstacles: the adaptive core on the
/// region Stock-Räumen around islands uses (the face with its lead, room
/// beside the stock for an entry from outside), starting at the remaining
/// material.
fn face_rough_adaptive(
    rj: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&HeightField>,
) -> Result<(), ToolpathGenError> {
    // The sides of the neighbours stay in the region: the finishing rows run
    // there too and must find them roughed.
    let region = region_with_room(rj, &b.frame, RegionOrigin::Face).map_err(region_error)?;
    adaptive_clear_region(rj, b, rest, &region)
}

/// Spiral / zig-zag rows of Planfräsen on the given layers (cut-local Z,
/// top to bottom). `z_top`: highest material (retract, approach height);
/// `z_prev0`: the level above the first layer (where its entry starts).
fn face_emit_layers(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    layers: &[f64],
    z_top: f64,
    z_prev0: f64,
) -> Result<(), ToolpathGenError> {
    // One part (a grown outline does not fall apart); its holes are closed to
    // the tool like an obstacle.
    let part = face_region(job, &b.frame).ok().and_then(|r| r.parts.into_iter().next());
    let (region, holes) = part.map_or_else(Default::default, |p| (p.outer, p.holes));
    let (x0, x1, y0, y1) = face_xy_tool_center_bounds(job, &b.frame);
    let so = stepover(job);
    let z_stock = stock_overhang_local(job, &b.frame);
    let retract = retract_z_with_stock(job, z_top.max(z_stock));
    let approach_z = z_top.max(0.0) + 0.2;
    let mut keepouts = keepouts_xy(job, b);
    keepouts.extend(holes.into_iter().map(|h| KeepOut::Polygon { pts: oriented(h, true) }));
    let hx = x1.max(-x0);

    // Face mill larger than the pad: center pass(es).
    if x1 <= x0 || y1 <= y0 || region.len() < 3 {
        if inside_keepout(0.0, 0.0, &keepouts) {
            return Err(ToolpathGenError::InvalidGeometry);
        }
        b.rapid_local(DVec3::new(0.0, 0.0, retract));
        b.rapid_local(DVec3::new(0.0, 0.0, approach_z));
        let dx = (hx * 0.1).max(0.2);
        for &z in layers {
            b.feed_local(DVec3::new(0.0, 0.0, z));
            b.feed_local(DVec3::new(dx, 0.0, z));
            b.feed_local(DVec3::new(0.0, 0.0, z));
        }
        b.rapid_local(DVec3::new(0.0, 0.0, retract));
        return Ok(());
    }

    // Tilted setup (tool axis not world Z): the rings leave the tilted stock
    // in places, the air filter bridges such gaps with a straight descent
    // that lands in the rising stock — zig-zag rows keep an entry each.
    let tilted = b.frame.z.dot(DVec3::Z) < 1.0 - 1e-6;
    if job.face_pattern == crate::cam::operations::FacePattern::Spiral && tilted {
        b.notes.push(t!("toolpath_gen.face_spiral_tilted").into());
    } else if job.face_pattern == crate::cam::operations::FacePattern::Spiral {
        match face_spiral_levels(&region, &keepouts, so, tool_radius(job)) {
            Some(levels) => {
                face_spiral_emit(job, b, &region, &keepouts, &levels, layers, z_prev0, retract, approach_z);
                return Ok(());
            }
            None => b.notes.push(t!("toolpath_gen.face_spiral_no_region").into()),
        }
    }

    b.rapid_local(DVec3::new(x0, y0, retract));

    let mut any_feed = false;
    let mut last_xy = (x0, y0);
    for (li, &z) in layers.iter().enumerate() {
        let z_prev = if li == 0 { z_prev0 } else { layers[li - 1] };

        let mut y = y0;
        let mut left_to_right = true;
        let mut row_end: Option<(f64, f64)> = None;
        while y <= y1 + 1e-9 {
            let (xa, xb) = if left_to_right { (x0, x1) } else { (x1, x0) };
            let segs = clip_hline_to_region_and_keepouts(xa, xb, y, &region, &keepouts);
            // A row with nothing to cut (on the region edge) keeps the
            // direction: the path starts on the WCS side and stays a zig-zag.
            let cut_row = segs.iter().any(|(sx, ex)| (ex - sx).abs() >= 0.05);
            for (sx, ex) in segs {
                // A sliver without length cuts nothing the neighbouring rows
                // do not, and could only be entered straight down.
                if (ex - sx).abs() < 0.05 {
                    continue;
                }
                // M36: short step-over to the next row at layer height — no new entry.
                if row_link_ok(row_end, (sx, y), so, &region, &keepouts) {
                    b.feed_local(DVec3::new(sx, y, z));
                    any_feed = true;
                    b.feed_local(DVec3::new(ex, y, z));
                    last_xy = (ex, y);
                    row_end = Some((ex, y));
                    continue;
                }
                // M36: down to the previous layer / remaining top, ramp the rest.
                let z_from = (z_prev.max(z) + super::links::ENTRY_CLEARANCE_MM)
                    .min(approach_z)
                    .max(z);
                if !row_enter_from_outside(job, b, sx, ex, y, z, retract, &keepouts) {
                    b.rapid_clear_xy(sx, y, retract);
                    b.rapid_local(DVec3::new(sx, y, approach_z.max(z_from)));
                    b.feed_local(DVec3::new(sx, y, z_from));
                    row_ramp_entry(b, sx, ex, y, z_from, z);
                }
                any_feed = true;
                b.feed_local(DVec3::new(ex, y, z));
                last_xy = (ex, y);
                row_end = Some((ex, y));
            }
            if cut_row {
                left_to_right = !left_to_right;
            }
            if y >= y1 - 1e-9 {
                break;
            }
            y = (y + so).min(y1);
        }
    }
    if !any_feed {
        b.rapid_local(DVec3::new(0.0, 0.0, retract));
        return Err(ToolpathGenError::InvalidGeometry);
    }
    b.rapid_local(DVec3::new(last_xy.0, last_xy.1, retract));
    Ok(())
}

/// Corner radius of the facing spiral as a share of Dc (¼–½ Dc for an even
/// load; the lower end keeps the face corners covered: the rounded ring
/// reaches a corner of the region face ⊕ R within R when rc ≥ 0.17 R).
const FACE_SPIRAL_CORNER_D: f64 = 0.25;

/// Facing spiral: closed rings of the tool-centre region (minus the
/// keep-outs) from outside to inside, `so` apart, corners rounded with ¼ Dc
/// (opening: inset by d + rc, out again by rc; where that loses a ring the
/// plain inset). Per level all rings (outer boundary and around islands),
/// oriented for climb milling with M3 (material right of the way: outer
/// rings clockwise, island rings counter-clockwise). Beyond the step-over
/// levels more levels 0.9 R apart until no core is out of reach of the
/// tool. `None`: nothing to face.
fn face_spiral_levels(
    region: &[(f64, f64)],
    keepouts: &[KeepOut],
    so: f64,
    r: f64,
) -> Option<Vec<Vec<Vec<(f64, f64)>>>> {
    use super::adaptive as ad;
    let area = |p: &[(f64, f64)]| polygon::signed_area(p);
    let mut reg = region.to_vec();
    if reg.len() > 1 && reg.first() == reg.last() {
        reg.pop();
    }
    if reg.len() < 3 {
        return None;
    }
    if area(&reg) < 0.0 {
        reg.reverse();
    }
    // Keep-outs (tool centres) as holes, 0.05 mm larger (a ring on the
    // keep-out edge counts as cutting it), circles circumscribed.
    const PAD: f64 = 0.05;
    let holes: Vec<Vec<(f64, f64)>> = keepouts
        .iter()
        .filter_map(|k| match k {
            KeepOut::Circle { cx, cy, r: kr } => {
                let n = 64usize;
                let rr = (kr + PAD) / (PI / n as f64).cos();
                Some((0..n).map(|i| {
                    let a = 2.0 * PI * i as f64 / n as f64;
                    (cx + rr * a.cos(), cy + rr * a.sin())
                }).collect())
            }
            KeepOut::Polygon { pts } if pts.len() >= 3 => {
                let mut ccw = pts.clone();
                if area(&ccw) < 0.0 {
                    ccw.reverse();
                }
                ad::offset(&[ccw], PAD, false).into_iter().max_by(|a, c| {
                    area(a).abs().partial_cmp(&area(c).abs()).unwrap_or(std::cmp::Ordering::Equal)
                })
            }
            _ => None,
        })
        .collect();
    let base = if holes.is_empty() { vec![reg] } else { ad::difference(&[reg], &holes) };
    if base.is_empty() {
        return None;
    }
    let rc = FACE_SPIRAL_CORNER_D * 2.0 * r;
    let eroded = |d: f64| if d <= 1e-9 { base.clone() } else { ad::offset(&base, -d, true) };
    let level_at = |d: f64| -> Vec<Vec<(f64, f64)>> {
        let plain = eroded(d);
        let inner = ad::offset(&base, -(d + rc), true);
        let opened = if inner.is_empty() { Vec::new() } else { ad::offset(&inner, rc, true) };
        if !opened.is_empty() && opened.len() == plain.len() { opened } else { plain }
    };
    let so = so.max(0.05);
    let mut levels: Vec<Vec<Vec<(f64, f64)>>> = Vec::new();
    let mut d = 0.0;
    let mut last = 0.0;
    loop {
        let lv: Vec<_> = level_at(d).into_iter().filter(|p| p.len() >= 3).collect();
        if lv.is_empty() {
            break;
        }
        levels.push(lv);
        last = d;
        d += so;
    }
    if levels.is_empty() {
        return None;
    }
    // Core beyond the reach of the last level.
    let step = 0.9 * r;
    let mut guard = 0;
    while guard < 1000 && !eroded(last + step).is_empty() && so > step {
        guard += 1;
        last += step;
        levels.push(eroded(last).into_iter().filter(|p| p.len() >= 3).collect());
    }
    // Clipper: outer CCW, holes CW — reversed for climb milling.
    for lv in &mut levels {
        for ring in lv.iter_mut() {
            ring.reverse();
        }
    }
    Some(levels)
}

/// Emits the facing spiral on every layer: entry at the start of the first
/// outer ring (lowest point, on its clockwise way along the bottom side)
/// from outside the stock when the operation asks for it, else a ramp along
/// that ring; then ring after ring, level by level from outside in. The next
/// ring starts at its point nearest to the tool; a short straight step
/// (≤ 1.5 step-overs, inside the region, clear of keep-outs) is cut at layer
/// height, otherwise the tool lifts and ramps down along that ring — never
/// straight down.
#[allow(clippy::too_many_arguments)]
fn face_spiral_emit(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    region: &[(f64, f64)],
    keepouts: &[KeepOut],
    levels: &[Vec<Vec<(f64, f64)>>],
    layers: &[f64],
    z_prev0: f64,
    retract: f64,
    approach_z: f64,
) {
    let so = stepover(job);
    let area = |p: &[(f64, f64)]| polygon::signed_area(p);
    // Nearest point on a ring, inserted as its start.
    let start_near = |ring: &[(f64, f64)], q: (f64, f64)| -> Vec<(f64, f64)> {
        let n = ring.len();
        let mut best = (f64::MAX, 0usize, ring[0]);
        for i in 0..n {
            let (a, c) = (ring[i], ring[(i + 1) % n]);
            let (dx, dy) = (c.0 - a.0, c.1 - a.1);
            let l2 = dx * dx + dy * dy;
            let t = if l2 > 1e-18 { (((q.0 - a.0) * dx + (q.1 - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
            let p = (a.0 + t * dx, a.1 + t * dy);
            let d = (p.0 - q.0).plane_len(p.1 - q.1);
            if d < best.0 {
                best = (d, i, p);
            }
        }
        let (_, i, p) = best;
        let mut out = vec![p];
        out.extend(ring[i + 1..].iter().copied());
        out.extend(ring[..=i].iter().copied());
        out
    };
    // First ring: the outer ring of level 0 (clockwise, largest), from its
    // lowest point at the right end of the bottom side.
    let outer_idx = (0..levels[0].len())
        .filter(|&i| area(&levels[0][i]) < 0.0)
        .max_by(|&a, &c| area(&levels[0][a]).abs().partial_cmp(&area(&levels[0][c]).abs()).unwrap_or(std::cmp::Ordering::Equal))
        .unwrap_or(0);
    let outer = &levels[0][outer_idx];
    let y_min = outer.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    let i0 = (0..outer.len())
        .filter(|&i| outer[i].1 <= y_min + 1e-3)
        .max_by(|&a, &c| outer[a].0.partial_cmp(&outer[c].0).unwrap_or(std::cmp::Ordering::Equal))
        .unwrap_or(0);
    let first: Vec<(f64, f64)> = outer[i0..].iter().chain(outer[..i0].iter()).copied().collect();
    let p0 = first[0];
    let side_end = first.iter().skip(1).find(|p| (p.1 - p0.1).abs() > 1e-3).copied().unwrap_or(first[1 % first.len()]);
    let ramp_to_x = (p0.0 - (p0.0 - side_end.0).abs().max(1.0)).min(p0.0 - 1.0);
    let closed = |ring: &[(f64, f64)]| -> Vec<(f64, f64)> {
        let mut c = ring.to_vec();
        c.push(ring[0]);
        c
    };
    // Descents in the cleared area only inside the stock (beside it the
    // entry-from-outside safety distance applies).
    let stock = super::stock_region_polygon(job, &b.frame);
    for (li, &z) in layers.iter().enumerate() {
        let z_prev = if li == 0 { z_prev0 } else { layers[li - 1] };
        let z_from = (z_prev.max(z) + super::links::ENTRY_CLEARANCE_MM)
            .min(approach_z)
            .max(z);
        // Entry on the first ring.
        if !row_enter_from_outside(job, b, p0.0, ramp_to_x, p0.1, z, retract, keepouts) {
            b.rapid_clear_xy(p0.0, p0.1, retract);
            b.rapid_local(DVec3::new(p0.0, p0.1, approach_z.max(z_from)));
            b.feed_local(DVec3::new(p0.0, p0.1, z_from));
            ramp_into_chain(b, &closed(&first), z_from, z);
        }
        let mut pos = p0;
        let mut cut_rings: Vec<Vec<(f64, f64)>> = Vec::new();
        for (k, lv) in levels.iter().enumerate() {
            let mut todo: Vec<usize> = (0..lv.len()).filter(|&i| !(k == 0 && i == outer_idx)).collect();
            let mut next: Option<Vec<(f64, f64)>> = (k == 0).then(|| first.clone());
            loop {
                let ring = match next.take() {
                    Some(r) => r,
                    None => {
                        // The nearest remaining ring of this level.
                        let Some(j) = (0..todo.len()).min_by(|&a, &c| {
                            let da = lv[todo[a]].iter().map(|p| (p.0 - pos.0).plane_len(p.1 - pos.1)).fold(f64::MAX, f64::min);
                            let dc = lv[todo[c]].iter().map(|p| (p.0 - pos.0).plane_len(p.1 - pos.1)).fold(f64::MAX, f64::min);
                            da.partial_cmp(&dc).unwrap_or(std::cmp::Ordering::Equal)
                        }) else {
                            break;
                        };
                        let ring = start_near(&lv[todo[j]], pos);
                        todo.remove(j);
                        let s = ring[0];
                        // Nearest point already cut on this layer: the tool disc
                        // there is cleared down to z.
                        let near_cut = cut_rings
                            .iter()
                            .map(|c: &Vec<(f64, f64)>| {
                                let q = nearest_on_poly(s.0, s.1, c);
                                ((q.0 - s.0).plane_len(q.1 - s.1), q)
                            })
                            .min_by(|a, c| a.0.partial_cmp(&c.0).unwrap_or(std::cmp::Ordering::Equal));
                        if row_link_ok(Some(pos), s, so, region, keepouts) {
                            b.feed_local(DVec3::new(s.0, s.1, z));
                        } else if let Some((_, c)) = near_cut.filter(|(d, c)| {
                            *d <= 1.5 * so
                                && stock.as_deref().is_none_or(|sp| super::region::point_in_poly(c.0, c.1, sp))
                                && row_link_ok(Some(*c), s, so, region, keepouts)
                        }) {
                            // Down in the cleared area, then sideways onto the ring.
                            b.rapid_clear_xy(c.0, c.1, retract);
                            b.rapid_local(DVec3::new(c.0, c.1, approach_z.max(z_from)));
                            b.begin_entry();
                            b.feed_local(DVec3::new(c.0, c.1, z));
                            b.feed_local(DVec3::new(s.0, s.1, z));
                            b.end_entry();
                        } else {
                            b.rapid_clear_xy(s.0, s.1, retract);
                            b.rapid_local(DVec3::new(s.0, s.1, approach_z.max(z_from)));
                            b.feed_local(DVec3::new(s.0, s.1, z_from));
                            ramp_into_chain(b, &closed(&ring), z_from, z);
                        }
                        ring
                    }
                };
                for &(x, y) in ring.iter().skip(1) {
                    b.feed_local(DVec3::new(x, y, z));
                }
                b.feed_local(DVec3::new(ring[0].0, ring[0].1, z));
                pos = ring[0];
                cut_rings.push(ring);
            }
        }
        b.rapid_local(DVec3::new(pos.0, pos.1, retract));
    }
}

/// M73 — „Von außen“ for a facing / stock-clearing row: extend the row
/// backwards (away from its end) until the whole tool stands outside the
/// stock silhouette, go down there through air and feed horizontally to the
/// row start at depth. `false` (nothing emitted) when the operation does not
/// ask for it or no free start exists (a keep-out on the extension, or none
/// within the stock width + 6 R) — the caller then ramps as before.
#[allow(clippy::too_many_arguments)]
fn row_enter_from_outside(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    sx: f64,
    ex: f64,
    y: f64,
    z: f64,
    retract: f64,
    keepouts: &[KeepOut],
) -> bool {
    if job.lead_in != crate::cam::operations::LeadStrategy::Outside {
        return false;
    }
    let Some(stock) = super::stock_region_polygon(job, &b.frame) else {
        return false;
    };
    let r = tool_radius(job);
    // Descend only with the tool edge the safety distance away from the stock.
    let r_clear = outside_entry_radius(job);
    let dir = if ex >= sx { -1.0 } else { 1.0 };
    let (minx, maxx) = stock
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |m, p| (m.0.min(p.0), m.1.max(p.0)));
    let reach = (maxx - minx) + 6.0 * r + 2.0 * (r_clear - r);
    let mut d = 0.0;
    while d <= reach {
        let xs = sx + dir * d;
        if disk_outside_poly(xs, y, r_clear, &stock) {
            if inside_keepout(xs, y, keepouts) || segment_hits_keepout((xs, y), (sx, y), keepouts).is_some() {
                return false;
            }
            b.rapid_clear_xy(xs, y, retract);
            b.rapid_local(DVec3::new(xs, y, z + 0.2));
            // Down through air and horizontally into the material: both are
            // the entry (entry feed; never trimmed by the air filter).
            b.begin_entry();
            b.feed_local(DVec3::new(xs, y, z));
            b.feed_local(DVec3::new(sx, y, z));
            b.end_entry();
            return true;
        }
        d += 0.5;
    }
    false
}

/// M36 — a zig-zag step-over from the previous row end to the next row start
/// may be cut at layer height (no retract, no new entry) when it is short
/// (≤ 1.5 step-overs), stays inside the machining region and crosses no keep-out.
fn row_link_ok(
    prev_end: Option<(f64, f64)>,
    start: (f64, f64),
    so: f64,
    region: &[(f64, f64)],
    keepouts: &[KeepOut],
) -> bool {
    let Some(pe) = prev_end else {
        return false;
    };
    let d = (pe.0 - start.0).plane_len(pe.1 - start.1);
    if d > 1.5 * so + 1e-6 {
        return false;
    }
    let mid = ((pe.0 + start.0) * 0.5, (pe.1 + start.1) * 0.5);
    !inside_keepout(start.0, start.1, keepouts)
        && segment_hits_keepout(pe, start, keepouts).is_none()
        && (region.len() < 3
            || super::region::point_in_poly(mid.0, mid.1, region)
            // On the region's edge (rows clipped to it end there): inside.
            || super::poly_offset::dist_point_to_poly_boundary(mid.0, mid.1, region) <= 1e-3)
}

/// M36 — ramp from `z_from` to `z` along the row `sx → ex` (slope
/// [`super::links::RAMP_SLOPE`]); zig-zags on rows shorter than the ramp and
/// returns to `sx` at layer height (wedge removed). Rows too short for a real
/// ramp are left steep — the engagement guard rejects them.
fn row_ramp_entry(b: &mut PathBuilder, sx: f64, ex: f64, y: f64, z_from: f64, z: f64) {
    b.begin_entry();
    row_ramp_entry_inner(b, sx, ex, y, z_from, z);
    b.end_entry();
}

fn row_ramp_entry_inner(b: &mut PathBuilder, sx: f64, ex: f64, y: f64, z_from: f64, z: f64) {
    let slope = b.slope_or(super::links::RAMP_SLOPE);
    let len = (ex - sx).abs();
    if z_from <= z + 1e-9 || len < 1e-6 {
        b.feed_local(DVec3::new(sx, y, z));
        return;
    }
    let dir = (ex - sx).signum();
    let pass = len.min(20.0);
    let (mut s, mut d, mut h) = (0.0_f64, 1.0_f64, z_from);
    let mut n = 0;
    while h > z + 1e-9 && n < 10_000 {
        n += 1;
        let avail = if d > 0.0 { pass - s } else { s };
        let dd = avail.min((h - z) / slope);
        s += d * dd;
        h = (h - dd * slope).max(z);
        b.feed_local(DVec3::new(sx + dir * s, y, h));
        if dd >= avail - 1e-12 {
            d = -d;
        }
    }
    if s > 1e-9 {
        b.feed_local(DVec3::new(sx, y, z));
    }
}

/// Clip hline to machining polygon, then carve keep-outs. Preserves pass direction.
fn clip_hline_to_region_and_keepouts(
    x_a: f64,
    x_b: f64,
    y: f64,
    region: &[(f64, f64)],
    keepouts: &[KeepOut],
) -> Vec<(f64, f64)> {
    let forward = x_b >= x_a;
    let (lo, hi) = if forward { (x_a, x_b) } else { (x_b, x_a) };
    let poly_segs = if region.len() >= 3 {
        clip_hline_to_polygon(lo, hi, y, region)
    } else {
        vec![(lo, hi)]
    };
    let mut out = Vec::new();
    for (a, b) in poly_segs {
        out.extend(clip_hline_around_keepouts(a, b, y, keepouts));
    }
    if !forward {
        out.reverse();
        for g in &mut out {
            *g = (g.1, g.0);
        }
    }
    out
}

/// Adaptive HF filter mode (Phase 13.14.1).
#[derive(Debug, Clone, Copy)]
pub enum AdaptiveHfMode {
    /// Legacy cumulative face clear: keep guide if top > face + tol.
    /// M68: planned operations use the engagement-controlled core here.
    FaceCleared,
    /// M78 — rest machining without a band: the trochoid planner with the
    /// `FaceCleared` filter (its analyses are built on the trochoid loops).
    RestTrochoid,
    /// RestVolume projection: keep guide if top > band_floor − tol.
    /// Skip only when the column is demonstrably empty for this band.
    BandFloor { band_floor_z: f64 },
}

thread_local! {
    static ADAPTIVE_HF_STATS: std::cell::Cell<(usize, usize)> = const { std::cell::Cell::new((0, 0)) };
}

/// Take Adaptive HeightField query/skip counters (queries, skips).
pub fn take_adaptive_hf_stats() -> (usize, usize) {
    ADAPTIVE_HF_STATS.with(|c| c.replace((0, 0)))
}

pub fn reset_adaptive_hf_stats() {
    ADAPTIVE_HF_STATS.with(|c| c.set((0, 0)));
}

pub(crate) fn adaptive_clear_trochoid_ex(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&crate::cam::heightfield::HeightField>,
    hf_mode: AdaptiveHfMode,
) -> Result<(), ToolpathGenError> {
    if job.feature.boundary_polyline.len() < 3 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    let region = face_region_polygon(job, &b.frame);
    let (x0, x1, y0, y1) = face_xy_tool_center_bounds(job, &b.frame);
    let r = tool_radius(job);
    let engage = stepover(job).max(0.5).min(r.max(0.5));
    let loop_r = (engage * 0.55).max(0.4);
    let so = (engage * 1.6).max(loop_r * 2.0);
    let z_top = stock_overhang_local(job, &b.frame);
    let retract = retract_z_with_stock(job, z_top);
    let sd = stepdown(job).max(0.2);
    let z_final = if cut_depth(job) > 1e-6 {
        -cut_depth(job)
    } else {
        0.0
    };
    let keepouts = keepouts_xy(job, b);
    if x1 <= x0 || y1 <= y0 || region.len() < 3 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    let stock_poly = super::stock_region_polygon(job, &b.frame);

    let frame = b.frame;
    let rest_tol = 0.15;
    let material_at = |lx: f64, ly: f64| -> bool {
        let Some(hf) = rest else {
            return true;
        };
        ADAPTIVE_HF_STATS.with(|c| {
            let (q, s) = c.get();
            c.set((q + 1, s));
        });
        // Field coords: local UV when HF is CutFrame-oriented, else world XY.
        let (qx, qy) = if hf.frame.is_some() {
            (lx, ly)
        } else {
            let world = frame.world(DVec3::new(lx, ly, 0.0));
            (world.x, world.y)
        };
        let keep = match hf.sample_z(qx, qy) {
            None => true, // uncertain / outside → keep (conservative)
            Some(top) => match hf_mode {
                AdaptiveHfMode::FaceCleared | AdaptiveHfMode::RestTrochoid => {
                    let thresh = if hf.frame.is_some() {
                        rest_tol
                    } else {
                        frame.origin.dot(frame.z) + rest_tol
                    };
                    top > thresh
                }
                AdaptiveHfMode::BandFloor { band_floor_z } => {
                    // Skip only when remaining top is clearly below the band floor.
                    top > band_floor_z - rest_tol
                }
            },
        };
        if !keep {
            ADAPTIVE_HF_STATS.with(|c| {
                let (q, s) = c.get();
                c.set((q, s + 1));
            });
        }
        keep
    };
    let in_region = |lx: f64, ly: f64| -> bool { super::region::point_in_poly(lx, ly, &region) };

    b.rapid_local(DVec3::new(x0, y0, retract));
    let mut z = if z_top > 1e-6 { z_top } else { sd };
    let mut any = false;
    let mut last_xy = (x0, y0);
    // Loops and the helix circles about them: chords fine enough for arcs.
    let n_arc = super::circle_steps(loop_r.max(0.5 * crate::cam::entry_calc::preferred_helix_path_d(&job.tool)), 2.0 * PI, 12);
    loop {
        // M65: material top at the loops before this level (stock top, then
        // the previous level the same loops cleared).
        let level_top = z;
        z = next_layer(z, sd, z_final);
        // Centre of the last loop on this level (cleared down to `z`).
        let mut prev: Option<(f64, f64)> = None;
        let mut y = y0;
        let mut left_to_right = true;
        while y <= y1 + 1e-9 {
            let (xa, xb) = if left_to_right { (x0, x1) } else { (x1, x0) };
            let mut x = xa;
            let dx = if left_to_right { so } else { -so };
            while (left_to_right && x <= xb + 1e-9) || (!left_to_right && x >= xb - 1e-9) {
                if !in_region(x, y)
                    || inside_keepout(x, y, &keepouts)
                    || trochoid_loop_hits_keepout(x, y, loop_r, n_arc, &keepouts)
                    || !material_at(x, y)
                {
                    x += dx;
                    continue;
                }
                // Next to a loop of this level: march there in circles, each
                // shifted by at most the engagement, from the cleared side. No
                // retract and no helix per loop.
                let march = prev.filter(|p| (x - p.0).plane_len(y - p.1) <= 1.5 * so).and_then(|p| {
                    let d = (x - p.0).plane_len(y - p.1);
                    let n = (d / engage).ceil().max(1.0) as usize;
                    let centres: Vec<(f64, f64)> = (1..=n)
                        .map(|k| {
                            let f = k as f64 / n as f64;
                            (p.0 + (x - p.0) * f, p.1 + (y - p.1) * f)
                        })
                        .collect();
                    centres
                        .iter()
                        .all(|c| {
                            in_region(c.0, c.1)
                                && !inside_keepout(c.0, c.1, &keepouts)
                                && !trochoid_loop_hits_keepout(c.0, c.1, loop_r, n_arc, &keepouts)
                        })
                        .then(|| (centres, (p.1 - y).atan2(p.0 - x)))
                });
                if let Some((centres, trailing)) = march {
                    for (cx, cy) in centres {
                        for i in 0..=n_arc {
                            let ang = trailing + 2.0 * PI * (i as f64) / (n_arc as f64);
                            b.feed_local(DVec3::new(
                                cx + loop_r * ang.cos(),
                                cy + loop_r * ang.sin(),
                                z,
                            ));
                        }
                    }
                    last_xy = (x + loop_r * trailing.cos(), y + loop_r * trailing.sin());
                    prev = Some((x, y));
                    any = true;
                    x += dx;
                    continue;
                }
                // M65 — entry: from outside the stock (tool disk clear of the
                // stock silhouette) straight down; otherwise a helix about the
                // loop centre from just above the material of the previous
                // level. No room for the helix → the loop is left out.
                let start_h = level_top + 0.2;
                let outside = stock_poly
                    .as_ref()
                    .is_some_and(|sp| disk_outside_poly(x + loop_r, y, outside_entry_radius(job), sp));
                // M81: helix radius from the tool's helix range.
                let helix_r = loop_r.max(0.5 * crate::cam::entry_calc::preferred_helix_path_d(&job.tool));
                if !outside
                    && (helix_r > loop_r + 1e-9)
                    && (!helix_circle_in_region(x, y, helix_r, &region)
                        || trochoid_loop_hits_keepout(x, y, helix_r, n_arc, &keepouts))
                {
                    x += dx;
                    continue;
                }
                b.rapid_clear_xy(x + loop_r, y, retract);
                if outside {
                    // No stock under the tool: rapid in air, feed the last level.
                    b.rapid_local(DVec3::new(x + loop_r, y, start_h));
                    b.feed_local(DVec3::new(x + loop_r, y, z));
                } else {
                    b.rapid_local(DVec3::new(x + helix_r, y, start_h));
                    helix_down_about(b, x, y, helix_r, start_h, z);
                    // A helix wider than the loop leaves the inside uncut: clear
                    // it in circles inward, each step ≤ the engagement (no full-
                    // width cut on the way to the loop).
                    let mut ri = helix_r;
                    while ri - engage > loop_r + 1e-9 {
                        ri -= engage;
                        b.feed_local(DVec3::new(x + ri, y, z));
                        for i in 1..=n_arc {
                            let ang = 2.0 * PI * (i as f64) / (n_arc as f64);
                            b.feed_local(DVec3::new(x + ri * ang.cos(), y + ri * ang.sin(), z));
                        }
                    }
                    if helix_r > loop_r + 1e-9 {
                        b.feed_local(DVec3::new(x + loop_r, y, z));
                    }
                }
                // Trochoid: full circle of radius loop_r centred at (x,y).
                for i in 1..=n_arc {
                    let ang = 2.0 * PI * (i as f64) / (n_arc as f64);
                    let px = x + loop_r * ang.cos();
                    let py = y + loop_r * ang.sin();
                    b.feed_local(DVec3::new(px, py, z));
                }
                last_xy = (x + loop_r, y);
                prev = Some((x, y));
                any = true;
                x += dx;
            }
            left_to_right = !left_to_right;
            if y >= y1 - 1e-9 {
                break;
            }
            y = (y + so).min(y1);
        }
        if (z - z_final).abs() < 1e-9 {
            break;
        }
    }
    if !any {
        match hf_mode {
            // Legacy cumulative HF: if filter removed everything, still clear the face.
            AdaptiveHfMode::FaceCleared | AdaptiveHfMode::RestTrochoid => {
                return stock_clear_zigzag(job, b);
            }
            // RestVolume band filter: do not invent a denser zigzag — empty path is correct.
            AdaptiveHfMode::BandFloor { .. } => {
                // Ensure ≥2 points so PathBuilder::finish accepts a no-cut transit.
                b.rapid_local(DVec3::new(last_xy.0, last_xy.1, retract));
                b.rapid_local(DVec3::new(last_xy.0 + 1e-3, last_xy.1, retract));
                return Ok(());
            }
        }
    }
    b.rapid_local(DVec3::new(last_xy.0, last_xy.1, retract));
    Ok(())
}

/// Pieces of the tool-centre room of `region` (its rings shrunk by `inset`)
/// without a way in for a cutter of radius `r`: no circle of the entry helix
/// (radius `helix`) fits, and the cutter stands nowhere beside `material`.
fn without_way_in(region: &[Vec<(f64, f64)>], material: &[Vec<(f64, f64)>], inset: f64, r: f64, helix: f64) -> Vec<Vec<Vec<(f64, f64)>>> {
    use super::adaptive as ad;
    // (Not as a `CamRegion`, which drops the smallest pieces.)
    let (outer, holes): (Vec<_>, Vec<_>) = ad::offset(region, -inset, true).into_iter().filter(|q| q.len() >= 3).partition(|q| polygon::signed_area(q) > 0.0);
    let blocked = ad::offset(material, r, true);
    outer
        .into_iter()
        .map(|o| {
            let inside: Vec<_> = holes.iter().filter(|h| super::region::point_in_poly(h[0].0, h[0].1, &o)).cloned().collect();
            [vec![o], inside].concat()
        })
        .filter(|p| ad::offset(p, -helix, true).is_empty() && ad::difference(p, &blocked).is_empty())
        .collect()
}

/// Up to this many plans at once (each holds its raster of the level).
const PLANS_AT_ONCE: usize = 8;

/// `f(0)`, …, `f(n − 1)` side by side, the results in this order; the error
/// is the one of the lowest index, as one after the other. „Abbrechen“
/// reaches the threads and leaves here as [`crate::cam::cancel::check`] does.
fn side_by_side<T: Send, E: Send>(n: usize, f: impl Fn(usize) -> Result<T, E> + Sync) -> Result<Vec<T>, E> {
    use std::sync::atomic::{AtomicUsize, Ordering};
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(PLANS_AT_ONCE).min(n);
    if threads < 2 {
        return (0..n).map(f).collect();
    }
    let (next, failed) = (AtomicUsize::new(0), AtomicUsize::new(usize::MAX));
    let stop = crate::cam::cancel::token();
    let work = || {
        let _cancel = crate::cam::cancel::scope(stop.clone());
        let mut done = Vec::new();
        loop {
            let i = next.fetch_add(1, Ordering::Relaxed);
            // Behind a failed one nothing is asked for any more.
            if i >= n || i > failed.load(Ordering::Relaxed) {
                return done;
            }
            let r = f(i);
            if r.is_err() {
                failed.fetch_min(i, Ordering::Relaxed);
            }
            done.push((i, r));
        }
    };
    let mut all: Vec<(usize, Result<T, E>)> = std::thread::scope(|s| {
        let jobs: Vec<_> = (0..threads).map(|_| s.spawn(work)).collect();
        jobs.into_iter().map(|j| j.join()).collect::<Vec<_>>()
    })
    .into_iter()
    .flat_map(|j| j.unwrap_or_else(|p| std::panic::resume_unwind(p)))
    .collect();
    all.sort_by_key(|(i, _)| *i);
    all.into_iter().map(|(_, r)| r).collect()
}

/// Says how many narrow places a 3D roughing left standing.
fn note_narrow(b: &mut PathBuilder, n: usize) {
    if n > 0 {
        b.notes.push(t!("rough3d.narrow_left", n = n).into());
    }
}

/// Reachable stock the adaptive core left uncut (after its retry entering
/// inside): an error with where and how much, never a silently incomplete
/// clearing.
fn uncut_error(cov: &super::adaptive::Coverage, r: f64) -> Result<(), ToolpathGenError> {
    if !cov.incomplete(r) {
        return Ok(());
    }
    let (x, y) = cov.uncut_at.unwrap_or((0.0, 0.0));
    Err(ToolpathGenError::InvalidContour(t!(
        "toolpath_gen.adaptive_uncut",
        uncut = format!("{:.0}", cov.uncut_area),
        target = format!("{:.0}", cov.target_area),
        x = format!("{x:.1}"),
        y = format!("{y:.1}")
    )))
}

/// M68 — adaptive clearing with controlled engagement (own adaptive core,
/// see `adaptive_core.rs`). The core plans one level in 2D: tool
/// paths whose cut area per step stays at the stepover, links through the
/// cleared area, entries from outside the stock or by helix. Here: levels
/// (stepdown), entries, links and retracts in the CutFrame; every check
/// (engagement guard, keep-outs, 14.28, gouge) runs on the result as for
/// any other path — nothing is relaxed.
pub(crate) fn adaptive_clear_engaged(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&HeightField>,
) -> Result<(), ToolpathGenError> {
    if job.feature.boundary_polyline.len() < 3 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    let region = clearing_region(job, &b.frame, RegionOrigin::Face).map_err(region_error)?;
    adaptive_clear_region(job, b, rest, &region)
}

/// [`face_region_polygon`] as a region. A bay of the face with a neck narrower
/// than the tool closes when the lead is added: its outline crosses itself
/// there, the middle of the bay is a hole.
fn face_region(job: &ToolpathJobSpec, frame: &super::CutFrame) -> Result<CamRegion, RegionUnknown> {
    let region = CamRegion::from_outline(face_region_polygon(job, frame), RegionOrigin::Face)?;
    let resolved = region.without_crossings();
    // One plain outline stays as it is, point by point.
    Ok(if resolved.parts.iter().map(|p| 1 + p.holes.len()).sum::<usize>() > 1 { resolved } else { region })
}

/// Tool-centre region for clearing a face: [`face_region`] with its
/// spikes cut off. Mitred, a corner of 28° ran out four tool radii past the
/// face, over its neighbours; a square corner (1.41 R) stays as it is.
fn face_clearing_region(job: &ToolpathJobSpec, frame: &super::CutFrame) -> Result<CamRegion, RegionUnknown> {
    use super::adaptive as ad;
    let region = face_region(job, frame)?;
    let r = tool_radius(job);
    let mitred = region.rings();
    // The face itself: the region without its lead.
    let (hx, hy) = super::half_extents(job, frame);
    let face = oriented(
        super::region::feature_silhouette_cut_xy(job.feature.bounds.as_ref(), &job.feature.boundary_polyline, frame, hx, hy),
        true,
    );
    let near = ad::offset(&[face], 1.5 * r, true);
    if near.is_empty() || ad::difference(&mitred, &near).is_empty() {
        return Ok(region);
    }
    let cut = CamRegion::from_rings(ad::intersect(&mitred, &near), RegionOrigin::Face);
    Ok(if cut.is_empty() { region } else { cut })
}

/// Clearing bound to a face with the part standing beside it: what is taken
/// off the tool-centre region, the places where the tool edge takes the
/// allowance on the sides of that neighbour (the room beside the stock let it run round the
/// whole part there, on every level, 2026-12-24). Stock up to one tool radius
/// past the face is still taken, so the face itself is cleared as before.
fn taken_by_the_neighbours(job: &ToolpathJobSpec, frame: &super::CutFrame) -> Vec<Vec<(f64, f64)>> {
    use super::adaptive as ad;
    let neighbours = super::keepout::neighbours_beside_face(job, frame);
    let r = tool_radius(job);
    let (Some(stock), false) = (super::stock_region_polygon(job, frame), neighbours.is_empty()) else {
        return Vec::new();
    };
    let ccw = |mut ring: Vec<(f64, f64)>| {
        if ring.len() > 1 && ring.first() == ring.last() {
            ring.pop();
        }
        if polygon::signed_area(&ring) < 0.0 {
            ring.reverse();
        }
        ring
    };
    let outline = ccw(super::keepout::face_outline(job, frame));
    let face = ad::offset(std::slice::from_ref(&outline), r, true);
    let skin = ad::intersect(&[ccw(stock)], &ad::offset(&neighbours, 2.0 * r, true));
    // Behind a wall of the face, past its ends: the side of the neighbour. The
    // path hooked round the corner there, cutting nothing.
    let dir = |i: usize| -> (f64, f64, f64) {
        let (a, c) = (outline[i], outline[(i + 1) % outline.len()]);
        let l = (c.0 - a.0).plane_len(c.1 - a.1).max(1e-9);
        ((c.0 - a.0) / l, (c.1 - a.1) / l, l)
    };
    // The outline turns into the face there (counter-clockwise, over 17°).
    let corner = |i: usize, k: usize| {
        let (a, c) = (dir(i), dir(k));
        a.0 * c.1 - a.1 * c.0 > 0.3
    };
    let (mut behind, mut ends) = (Vec::new(), Vec::new());
    let n = outline.len();
    for i in 0..n {
        let (a, (tx, ty, l)) = (outline[i], dir(i));
        if l < 1.0 {
            continue;
        }
        // (ty, −tx): outward of a counter-clockwise outline.
        let at = |along: f64, out: f64| (a.0 + tx * along + ty * out, a.1 + ty * along - tx * out);
        let m = at(0.5 * l, 0.3);
        if !neighbours.iter().any(|q| super::region::point_in_poly(m.0, m.1, q)) {
            continue;
        }
        let quad = |from: f64, to: f64| ccw(vec![at(from, 0.1 - r), at(from, 4.0 * r), at(to, 4.0 * r), at(to, 0.1 - r)]);
        behind.push(quad(-4.0 * r, l + 4.0 * r));
        if corner((i + n - 1) % n, i) {
            ends.push(quad(-2.0 * r, 0.0));
        }
        if corner(i, (i + 1) % n) {
            ends.push(quad(l, l + 2.0 * r));
        }
    }
    let mut behind = if behind.is_empty() { behind } else { ad::difference(&behind, &face) };
    if !ends.is_empty() {
        behind.extend(ad::difference(&ends, std::slice::from_ref(&outline)));
    }
    // Not the part itself: its keep-outs hold already.
    let skin = ad::difference(&skin, &[face, neighbours].concat());
    [if skin.is_empty() { skin } else { ad::offset(&skin, r - 0.05, true) }, behind].concat()
}

/// The face region (tool centres, face ⊕ R) ends ~R beside the stock, too
/// close for the tool plus the safety distance to go down there — the core
/// can only enter by helix inside („Nur von außen“ then leaves the region
/// out). Grow the region by `extra` only where that is beside the stock
/// (air): grown region minus the stock outside the face region. It never
/// reaches further into the stock than before. Where that air would close
/// around stock outside the region (a small stock: the ring around it is one
/// outline, the stock a hole in it that an outline cannot hold, so all of it
/// was cleared), less of it is taken.
fn room_beside_stock(region: &CamRegion, stock: &[(f64, f64)], extra: f64, band: f64) -> CamRegion {
    let mut extra = extra;
    while extra > 0.5 {
        if let Some(out) = room_beside_stock_by(region, stock, extra, band) {
            return out;
        }
        extra *= 0.5;
    }
    region.clone()
}

/// [`room_beside_stock`] with the region grown by `extra`; `None` when the
/// result has a hole the region does not have.
fn room_beside_stock_by(region: &CamRegion, stock: &[(f64, f64)], extra: f64, band: f64) -> Option<CamRegion> {
    use super::adaptive as ad;
    use super::cam_region::area;
    let reg = region.rings();
    let grown = ad::offset(&reg, extra, true);
    // Only a band beside the stock (`band`, tool centres): the core's entry
    // ring lies within one tool radius of the stock edge, and the wall
    // finishing needs cleared room of about one more radius beside the wall
    // for its lead-in; the descent with the safety distance is planned in
    // the air map, not bound to the region. A wider ring was cleared by the
    // core as if it were material — circles up to 24 mm beside a square
    // stock around a round face, on every level.
    let st = vec![oriented(stock.to_vec(), true)];
    let band = ad::offset(&st, band, true);
    let lim = ad::difference(&grown, &ad::difference(&grown, &band));
    // Never less than the face region itself (union).
    let grown = ad::offset(&[lim, reg.clone()].concat(), 0.0, true);
    let grown = if grown.is_empty() { reg.clone() } else { grown };
    let stock_not_region = ad::difference(&st, &reg);
    let out = if stock_not_region.is_empty() { grown } else { ad::difference(&grown, &stock_not_region) };
    let mut out = CamRegion::from_rings(out, region.origin);
    let own: Vec<_> = region.holes().map(|h| oriented(h.clone(), true)).collect();
    let wraps_stock = out.holes().any(|h| area(&ad::difference(&[oriented(h.clone(), true)], &own)) > 1.0);
    if wraps_stock {
        return None;
    }
    // The pieces of the region: air beside another edge is of no use.
    out.parts.retain(|p| area(&ad::intersect(&p.rings(), &reg)) > 1.0);
    Some(if out.is_empty() { region.clone() } else { out })
}

/// Stock clearing around islands: row by row, the first row past an island
/// runs through the material the island shadowed (up to a full slot). With
/// keep-outs in the region it is cleared adaptively instead — the same
/// region as the rows (face with its lead, or the whole stock ⊕ R), same
/// levels, keep-outs and checks. `None`: no islands, rows as before.
pub(crate) fn stock_clear_islands_adaptive(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
) -> Option<Result<(), ToolpathGenError>> {
    if keepouts_xy(job, b).is_empty() || job.feature.boundary_polyline.len() < 3 {
        return None;
    }
    // The same region as the rows': the face with its lead, or the stock ⊕ R.
    let origin = if job.feature_bound_region { RegionOrigin::Face } else { RegionOrigin::Stock };
    Some(clearing_region(job, &b.frame, origin).map_err(region_error).and_then(|region| adaptive_clear_region(job, b, None, &region)))
}

/// A region nobody knows: no path.
fn region_error(why: RegionUnknown) -> ToolpathGenError {
    match why {
        RegionUnknown::NoOutline => ToolpathGenError::InvalidGeometry,
        RegionUnknown::NoStock => ToolpathGenError::InvalidContour(t!("toolpath_gen.region_no_stock").into()),
    }
}

/// The region (tool centres) Stock-Räumen around islands and the adaptive
/// clearing clear: [`region_with_room`] off the sides of the neighbours.
fn clearing_region(job: &ToolpathJobSpec, frame: &super::CutFrame, origin: RegionOrigin) -> Result<CamRegion, RegionUnknown> {
    use super::adaptive as ad;
    let region = region_with_room(job, frame, origin)?;
    let taken = taken_by_the_neighbours(job, frame);
    if taken.is_empty() {
        return Ok(region);
    }
    // Neighbours are taken off within the stock only: it is known here.
    let stock = oriented(stock_region_polygon(job, frame).ok_or(RegionUnknown::NoStock)?, true);
    let target = match origin {
        RegionOrigin::Face | RegionOrigin::Pocket => ad::intersect(&[stock], &[oriented(super::keepout::face_outline(job, frame), true)]),
        RegionOrigin::Stock => vec![stock],
    };
    Ok(region.without(&taken).parts_reaching(&target, tool_radius(job)))
}

/// The face with its lead or the stock ⊕ R, with room beside the stock for an
/// entry from outside. With obstacles in it the stock must be known.
fn region_with_room(job: &ToolpathJobSpec, frame: &super::CutFrame, origin: RegionOrigin) -> Result<CamRegion, RegionUnknown> {
    let r = tool_radius(job);
    let Some(stock) = stock_region_polygon(job, frame) else {
        if origin == RegionOrigin::Stock || !super::keepout::keepouts_xy_frame(job, frame).is_empty() {
            return Err(RegionUnknown::NoStock);
        }
        return face_clearing_region(job, frame);
    };
    let region = match origin {
        RegionOrigin::Face => face_clearing_region(job, frame)?,
        RegionOrigin::Stock => CamRegion::from_outline(super::region::offset_region(&stock, r), origin)?,
        // Pockets have their own (`pocket_parts`), never room beside the stock.
        RegionOrigin::Pocket => return Err(RegionUnknown::NoOutline),
    };
    // Not for „Nur Helix“, which never enters there.
    if job.lead_in == crate::cam::operations::LeadStrategy::Helix {
        return Ok(region);
    }
    Ok(room_beside_stock(&region, &stock, outside_entry_radius(job) + 1.0, r + 1.0))
}

/// Chosen entry side (`job.entry.side`, `Auto` resolved by the session) as a
/// point far outside that side of the stock — or the work zero („Am
/// Nullpunkt“) — in cut XY; `None` = core's choice.
fn entry_side_hint(job: &ToolpathJobSpec, frame: &super::CutFrame, r: f64) -> Option<(f64, f64)> {
    if job.entry.side == crate::cam::operations::EntrySide::Wcs {
        let l = frame.local(job.wcs.origin);
        return Some((l.x, l.y));
    }
    let (dx, dy) = job.entry.side.dir()?;
    let bb = job.stock_aabb?;
    let c = (bb.min + bb.max) * 0.5;
    let h = bb.size() * 0.5;
    let w = DVec3::new(c.x + dx * (h.x + 10.0 * r), c.y + dy * (h.y + 10.0 * r), bb.max.z);
    let l = frame.local(w);
    Some((l.x, l.y))
}

/// Adaptive clearing of `region` (tool-centre region, cut XY).
fn adaptive_clear_region(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&HeightField>,
    region: &CamRegion,
) -> Result<(), ToolpathGenError> {
    use super::adaptive as ad;
    let r = tool_radius(job);
    if region.is_empty() || r <= 1e-6 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    let z_stock = stock_overhang_local(job, &b.frame);
    // Keep-outs with the top of their obstacle: above it the tool passes
    // over the obstacle, so the stock standing on it is cleared too.
    let kh = super::keepout::keepouts_xy_heights(job, b);
    let z_top = match rest {
        Some(hf) => {
            let over_islands = kh
                .iter()
                .filter(|(_, h)| h.is_finite())
                .filter_map(|(k, h)| {
                    let pts: Vec<(f64, f64)> = match k {
                        KeepOut::Circle { cx, cy, .. } => vec![(*cx, *cy)],
                        KeepOut::Polygon { pts } => pts.clone(),
                    };
                    rest_top_under(b, hf, &pts, 0.0).filter(|t| *t > h + 0.05)
                })
                .fold(f64::NEG_INFINITY, f64::max);
            face_remaining_z_top(job, b, hf)
                .unwrap_or(z_stock)
                .max(over_islands)
                .min(z_stock)
                .max(0.0)
        }
        None => z_stock,
    };
    let retract = retract_z_with_stock(job, z_top.max(z_stock));
    let sd = stepdown(job).max(0.2);
    // A finishing allowance (Planfräsen follows) keeps the last level above the plane.
    let z_final = if cut_depth(job) > 1e-6 { -cut_depth(job) } else { 0.0 } + job.floor_allowance.max(0.0);
    // Finishing in the last passes (adaptive clearing only): the clearing
    // stops `floor_total` above the floor and `wall_total` off the walls; the
    // floor levels and wall rings below take the allowance step by step.
    let fin = match job.operation_kind {
        OperationKind::AdaptiveClearing => job.finish,
        // Stock-Räumen: optional, off unless set (2026-12-24).
        OperationKind::StockClearing => job.finish.with_wall_minimum(),
        _ => crate::cam::operations::FinishPasses::default(),
    };
    // Islands in the region: the roughing keeps the finishing allowance off
    // them (no fixed margin, see `island_allowance_by_finish`) — never below
    // the minimum, and they are always finished in the last passes.
    let fin = if job.operation_kind == OperationKind::AdaptiveClearing
        && super::keepout::island_allowance_by_finish(job)
        && !keepouts_xy(job, b).is_empty() {
        fin.with_island_minimum()
    } else {
        fin
    };
    let (af, aw) = (fin.floor_total(), fin.wall_total());
    let z_rough = z_final + af;
    if z_top <= z_final + 1e-6 {
        // Nothing above the face: a no-cut transit (≥ 2 points).
        b.rapid_local(DVec3::new(0.0, 0.0, retract));
        b.rapid_local(DVec3::new(1e-3, 0.0, retract));
        return Ok(());
    }

    // Boundary for the tool *edge*: the tool-centre region grown by R; islands:
    // keep-outs (tool-centre exclusion, grown by R + margin) shrunk by R — the
    // margin stays. Orientation: outer CCW, holes CW.
    // Robust (Clipper) round offset: the tool edge reaches region ⊕ R.
    let outer_rings = ad::offset(&region.rings(), r - 0.05, true);
    if outer_rings.is_empty() {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    let outer: Vec<Vec<(f64, f64)>> = outer_rings
        .into_iter()
        .map(|ring| {
            let ccw = polygon::signed_area(&ring) > 0.0;
            oriented(ring, ccw)
        })
        .collect();
    // The core keeps the tool edge outside an island within its tolerance;
    // add that tolerance (+ slack) so the tool centre never reaches the
    // keep-out, and circumscribe circles (an inscribed polygon would let the
    // path cut across the chords).
    const CORE_PAD_MM: f64 = 0.05;
    let pad = CORE_PAD_MM;
    let island_rings = |k: &KeepOut| -> Vec<Vec<(f64, f64)>> {
        match k {
            KeepOut::Circle { cx, cy, r: kr } => {
                let n = 48usize;
                let rr = ((kr - r).max(0.05) + pad) / (PI / n as f64).cos();
                let ring = (0..n)
                    .map(|i| {
                        let a = 2.0 * PI * i as f64 / n as f64;
                        (cx + rr * a.cos(), cy + rr * a.sin())
                    })
                    .collect();
                vec![ring]
            }
            KeepOut::Polygon { pts } => {
                let ccw = oriented(pts.clone(), true);
                // Keep-out polygons have mitred corners while the core keeps a
                // round tool distance: sides are shrunk exactly by R; points
                // the core puts into a corner are pushed out on emission
                // (`feed_outside_keepouts_z`).
                let d = (r - pad).max(0.0);
                // Clipper mitred inset (sides exact, robust for concave
                // rings); a keep-out with a narrow waist gives several rings,
                // all of them are the island.
                let rings: Vec<_> = ad::offset(&[ccw.clone()], -d, false)
                    .into_iter()
                    .filter(|c| polygon::signed_area(c) > 0.0)
                    .collect();
                if rings.is_empty() { vec![ccw] } else { rings }
            }
        }
    };
    // Material: the stock silhouette (outside it the core may enter freely).
    let stock_poly = super::stock_region_polygon(job, &b.frame);
    let engage = stepover(job).max(0.05).min(r);
    // M81: helix Ø from the tool's helix range (accepted criteria), not from
    // the stepdown.
    let helix_d = crate::cam::entry_calc::preferred_helix_path_d(&job.tool).max(0.1);
    let hint = entry_side_hint(job, &b.frame, r);
    let params = ad::AdaptiveParams {
        tool_diameter: 2.0 * r,
        helix_ramp_diameter: helix_d,
        // The core cuts an area per distance of factor · Dc (optimalCutAreaPD):
        // the factor is a share of the diameter.
        step_over_factor: (engage / (2.0 * r)).clamp(0.01, 1.0),
        tolerance: 0.1,
        stock_to_leave: aw,
        // „Nur Helix“: the core plans from inside (helix in the material,
        // clearing outwards); otherwise it enters from outside where it can.
        force_inside_out: job.lead_in == crate::cam::operations::LeadStrategy::Helix,
        // Boundary clean-up pass of the core: without it a strip along the
        // region edge stays, which later operations (facing, contour) would
        // have to take deeper than their stepdown.
        finishing_profile: true,
        keep_tool_down_ratio: 3.0,
        op_type: 0,
        use_entry_hint: hint.is_some(),
        entry_hint_x: hint.map_or(0.0, |h| h.0),
        entry_hint_y: hint.map_or(0.0, |h| h.1),
    };
    // One 2D plan per set of keep-outs (the same polygons on every level of
    // a band). Checked: reachable stock the core leaves uncut is not accepted
    // silently.
    // Air map over the boundary (+ room for entries beside it) at the
    // band's lowest level: the material there is the most any level of the
    // band meets.
    let map_bounds = {
        let pad = 2.0 * outside_entry_radius(job) + 2.0 * r + 4.0;
        let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        for &(x, y) in outer.iter().flatten() {
            (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
        }
        (x0 - pad, y0 - pad, x1 + pad, y1 + pad)
    };
    let air_at = |b: &PathBuilder, z: f64| AirMap::new(map_bounds, stock_poly.as_deref(), b, rest, z);
    // 3D roughing: a place of a level the cutter fits in, but no helix and no
    // descent beside the material (the bottom of a hollow), stays standing for
    // a smaller cutter; it took the whole path with it (2026-12-27).
    let leaves_narrow = job.operation_kind == OperationKind::ThreeDRoughing;
    let plan = |kos: &[KeepOut], air: &AirMap, narrow: &mut usize| -> Result<(Vec<Vec<(f64, f64)>>, Vec<ad::AdaptiveRegion>), ToolpathGenError> {
        let mut paths = outer.clone();
        let n_outer = paths.len();
        for k in kos {
            paths.extend(island_rings(k).into_iter().filter(|ring| ring.len() >= 3).map(|ring| oriented(ring, false)));
        }
        // One valid topology for the core and the coverage check: keep-outs
        // reaching over the boundary (their lowest point below every outer
        // ring made Clipper flip all rings) become part of the boundary.
        let clean = ad::difference(&paths[..n_outer], &paths[n_outer..]);
        if clean.is_empty() {
            return Err(ToolpathGenError::EmptyPath);
        }
        let mut paths = clean;
        // Material: what still stands at the band's lowest level (earlier
        // operations cleared the rest), else the stock silhouette.
        let stock_paths = match (air.material_rings(), &stock_poly) {
            (Some(m), _) => m,
            (None, Some(sp)) => vec![oriented(sp.clone(), true)],
            (None, None) => paths[..1].to_vec(),
        };
        if stock_paths.is_empty() {
            return Err(ToolpathGenError::EmptyPath);
        }
        let target = ad::reachable(&paths, r, aw);
        let (mut regions, mut cov) = ad::run_checked(&params, &stock_paths, &paths, &target)
            .map_err(|_| ToolpathGenError::InvalidGeometry)?;
        if leaves_narrow && cov.incomplete(r) {
            let closed = without_way_in(&paths, &stock_paths, r + aw, r, 0.5 * helix_d);
            if !closed.is_empty() {
                *narrow += closed.len();
                paths = ad::difference(&paths, &ad::offset(&closed.concat(), r + aw + 0.02, true));
                let target = ad::reachable(&paths, r, aw);
                if target.is_empty() {
                    return Err(ToolpathGenError::EmptyPath);
                }
                (regions, cov) = ad::run_checked(&params, &stock_paths, &paths, &target).map_err(|_| ToolpathGenError::InvalidGeometry)?;
            }
        }
        uncut_error(&cov, r)?;
        let any_cut = regions
            .iter()
            .any(|rg| rg.paths.iter().any(|p| p.motion == ad::MT_CUTTING && p.xy.len() >= 4));
        if !any_cut {
            return Err(ToolpathGenError::EmptyPath);
        }
        let mut regions = regions;
        add_wedge_rings(&mut regions, &paths, air, r, aw, engage);
        Ok((paths, regions))
    };
    let levels = |z_top: f64, z_final: f64, sd: f64| AdaptiveLevels {
        mode: job.lead_in,
        z_top,
        z_final,
        sd,
        retract,
        r,
        helix_d,
        r_clear: outside_entry_radius(job),
        stands_to: leaves_narrow.then_some(z_stock),
    };
    // Bands between the island tops: above an island top its keep-out does
    // not apply, the stock on the island is cleared down to its top (the
    // band ends exactly there). An island top is a part surface without
    // anything standing beside it in its band: it is cut to size directly.
    // An obstacle holding only from a height up (the terraces of the 3D
    // roughing) starts a band there too.
    let kb = super::keepout::keepouts_xy_bands(job, b);
    let mut tops: Vec<f64> = kb
        .iter()
        .flat_map(|(_, h, bottom)| [*h, *bottom])
        .filter(|h| h.is_finite() && *h > z_rough + 1e-3 && *h < z_top - 1e-3)
        .collect();
    tops.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
    tops.dedup_by(|a, b| (*a - *b).abs() < 1e-3);
    let mut hi = z_top;
    // „Nur von außen“: a point of material left standing and its level.
    let mut left_out: Option<((f64, f64), f64)> = None;
    // 3D roughing of one feature: a level the cutter finds no room on (the
    // bottom of a bowl) is left out, not the path with the levels above it.
    // Around the whole part there is always air beside the stock.
    let skips = job.operation_kind == OperationKind::ThreeDRoughing && job.feature_bound_region;
    // One plan per band, its keep-outs and its air: none needs another's, nor
    // the path so far, so they are made side by side; written in their order.
    // The last one serves the floor finishing too: material down to the floor.
    let lowest = tops.last().copied().unwrap_or(z_top);
    let mut bands: Vec<(f64, Vec<KeepOut>)> = tops
        .iter()
        .map(|&h| (h, kb.iter().filter(|(_, top, bottom)| *top > h + 1e-3 && *bottom <= h + 1e-3).map(|(k, _, _)| k.clone()).collect()))
        .collect();
    bands.push((z_final, kb.iter().filter(|(_, _, bottom)| *bottom < lowest - 1e-3).map(|(k, _, _)| k.clone()).collect()));
    let mut plans = {
        let b = &*b;
        side_by_side(bands.len(), |i| {
            let (z, kos) = &bands[i];
            let air = air_at(b, *z);
            let mut narrow = 0usize;
            match plan(kos, &air, &mut narrow) {
                Err(ToolpathGenError::EmptyPath) if skips => Ok((air, None, narrow)),
                other => other.map(|p| (air, Some(p), narrow)),
            }
        })?
    };
    let narrow: usize = plans.iter().map(|(_, _, n)| n).sum();
    let (air, last_plan, _) = plans.pop().ok_or(ToolpathGenError::EmptyPath)?;
    let keepouts_now = bands.pop().map(|(_, k)| k).unwrap_or_default();
    let mut cut_any = false;
    for ((h, active), (air, planned, _)) in bands.into_iter().zip(plans) {
        let Some((_, regions)) = planned else {
            hi = h;
            continue;
        };
        cut_any = true;
        let e = emit_adaptive_levels(b, &regions, levels(hi, h, sd), &air, &active);
        left_out = left_out.or(e.left_out.map(|p| (p, h)));
        hi = h;
    }
    let Some((paths, regions)) = last_plan else {
        note_narrow(b, narrow);
        return if cut_any { Ok(()) } else { Err(ToolpathGenError::EmptyPath) };
    };
    let mut last = Emitted::default();
    if hi > z_rough + 1e-6 {
        last = emit_adaptive_levels(b, &regions, levels(hi, z_rough, sd), &air, &keepouts_now);
    }
    // Floor finishing: the same plan, one level per finishing step.
    if af > 1e-6 {
        let from = hi.min(z_rough);
        let step = fin.floor_step.max(0.01);
        let e = emit_adaptive_levels(b, &regions, levels(from, z_final, step), &air, &keepouts_now);
        if last.cut.is_empty() {
            last = e;
        }
    }
    note_narrow(b, narrow);
    left_out = left_out.or(last.left_out.map(|p| (p, z_final)));
    if let Some(((x, y), z)) = left_out {
        let w = b.frame.world(DVec3::new(x, y, z));
        b.notes.push(t!(
            "toolpath_gen.outside_only_left",
            x = format!("{:.1}", w.x),
            y = format!("{:.1}", w.y),
            z = format!("{:.1}", w.z)
        ));
    }
    // Wall finishing next to material left standing would run into it:
    // only where the clearing reached (what the last plan cut, plus air).
    let wall_guard = last.left_out.map(|_| {
        let mut done = air.clone();
        for q in &last.cut {
            done.cut(q, r);
        }
        let mut band = air.blank();
        for ring in &paths {
            let mut closed = ring.clone();
            if let Some(&f) = ring.first() {
                closed.push(f);
            }
            band.cut(&closed, aw + 0.4);
        }
        WallGuard { done, band }
    });
    // Wall finishing: rings along the walls, the floor is at size by now. An
    // island wall stands only up to the island top.
    if aw > 1e-6 {
        let wall_top = |foot: (f64, f64)| -> f64 {
            kh.iter()
                .filter(|(k, _)| {
                    let d = match k {
                        KeepOut::Circle { cx, cy, r: kr } => ((foot.0 - cx).plane_len(foot.1 - cy) - (kr - r)).abs(),
                        KeepOut::Polygon { pts } => {
                            (super::poly_offset::dist_point_to_poly_boundary(foot.0, foot.1, pts) - r).abs()
                        }
                    };
                    d < 0.3
                })
                .map(|(_, h)| *h)
                .fold(None, |m: Option<f64>, h| Some(m.map_or(h, |m| m.max(h))))
                .unwrap_or(z_top)
                .min(z_top)
        };
        emit_wall_finish(
            b,
            &paths,
            WallFinish { r, passes: fin.wall_passes, step: fin.wall_step, z_top, z_final, sd, retract, r_clear: outside_entry_radius(job) },
            stock_poly.as_deref(),
            &keepouts_now,
            &wall_top,
            wall_guard.as_ref(),
            &walls_of_the_face(job, &b.frame),
        )?;
    }
    Ok(())
}

/// Area (cut XY) the wall foot must lie in for a wall finishing of a face with
/// the part standing beside it: the face itself, with the tolerances of the
/// outline. Empty: everywhere.
fn walls_of_the_face(job: &ToolpathJobSpec, frame: &super::CutFrame) -> Vec<Vec<(f64, f64)>> {
    if super::keepout::neighbours_beside_face(job, frame).is_empty() {
        return Vec::new();
    }
    let mut face = super::keepout::face_outline(job, frame);
    if polygon::signed_area(&face) < 0.0 {
        face.reverse();
    }
    const OUTLINE_TOL_MM: f64 = 0.3;
    super::adaptive::offset(&[face], OUTLINE_TOL_MM, true)
}

struct WallFinish {
    r: f64,
    passes: u32,
    step: f64,
    z_top: f64,
    z_final: f64,
    sd: f64,
    retract: f64,
    /// Tool radius + safety distance for a descent beside the stock.
    r_clear: f64,
}

/// Wall finishing after an adaptive clearing that left `passes × step` on the
/// walls: per pass (outermost first) one ring at tool-centre distance
/// R + k·step from the walls (`edge`: the boundary for the tool edge, outer
/// CCW / islands CW — climb milling along that orientation), in levels of at
/// most one stepdown down to the floor. Only where a wall stands: a ring
/// stretch whose wall foot lies beside the stock (the face runs out over the
/// stock edge) has no material and is left out. Each stretch is entered from
/// a point in the cleared area (tool edge ≥ 1 mm off the remaining wall
/// material): the descent there runs in air, lead-in / lead-out are
/// horizontal moves.
fn emit_wall_finish(
    b: &mut PathBuilder,
    edge: &[Vec<(f64, f64)>],
    wf: WallFinish,
    stock_poly: Option<&[(f64, f64)]>,
    keepouts: &[KeepOut],
    wall_top: &dyn Fn((f64, f64)) -> f64,
    guard: Option<&WallGuard>,
    own_walls: &[Vec<(f64, f64)>],
) -> Result<(), ToolpathGenError> {
    use super::adaptive as ad;
    let WallFinish { r, passes, step, z_top: z_max, z_final, sd, retract, r_clear } = wf;
    // Wall foot of `p`: its nearest boundary point.
    let foot_of = |p: (f64, f64)| -> (f64, f64) {
        let mut foot = p;
        let mut best = f64::INFINITY;
        for e in edge {
            let q = nearest_on_poly(p.0, p.1, e);
            let d = (q.0 - p.0).plane_len(q.1 - p.1);
            if d < best {
                best = d;
                foot = q;
            }
        }
        foot
    };
    let step = step.max(0.01);
    let aw = passes as f64 * step;
    let gap = step.max(1.0);
    let clear = ad::offset(edge, -(r + aw + gap), true);
    let no_entry = || {
        ToolpathGenError::InvalidContour(t!("toolpath_gen.wall_no_entry").into())
    };
    // Nearest point in the cleared area for `p` (lead-in / lead-out), within
    // the remaining wall material + gap.
    let clear_point = |p: (f64, f64), reach: f64| -> Option<(f64, f64)> {
        let mut best: Option<(f64, (f64, f64))> = None;
        for c in &clear {
            let q = nearest_on_poly(p.0, p.1, c);
            let d = (q.0 - p.0).plane_len(q.1 - p.1);
            if best.is_none_or(|bb| d < bb.0)
                && !inside_keepout(q.0, q.1, keepouts)
                && segment_hits_keepout(q, p, keepouts).is_none()
            {
                best = Some((d, q));
            }
        }
        best.filter(|bb| bb.0 <= reach).map(|bb| bb.1)
    };
    // A stretch end with the whole tool beside the stock is reached through
    // the air: the lead may be two tool radii longer there (the region keeps
    // only a narrow band beside the stock, its cleared area lies farther).
    let reach_at = |p: (f64, f64), reach: f64| -> f64 {
        match stock_poly {
            Some(sp)
                if !super::region::point_in_poly(p.0, p.1, sp)
                    && super::poly_offset::dist_point_to_poly_boundary(p.0, p.1, sp) > r =>
            {
                reach + 2.0 * r
            }
            _ => reach,
        }
    };
    // A wall stands behind `p` when its wall foot (nearest boundary point)
    // lies inside the stock.
    let has_wall = |p: (f64, f64)| -> bool {
        let Some(sp) = stock_poly else { return true };
        let foot = foot_of(p);
        // Inside the stock, or so close outside that the allowance band
        // (wall foot + aw) still reaches stock the clearing left standing.
        let d = super::poly_offset::dist_point_to_poly_boundary(foot.0, foot.1, sp);
        super::region::point_in_poly(foot.0, foot.1, sp) || d < aw + 0.05
    };
    // Material the clearing left standing beside the wall: no ring there.
    let has_wall = |p: (f64, f64)| -> bool { has_wall(p) && guard.is_none_or(|g| !g.blocks(p, r)) };
    // Only the walls of the face, not round the corner along its neighbours.
    let has_wall = |p: (f64, f64)| -> bool {
        let own = |foot: (f64, f64)| own_walls.is_empty() || own_walls.iter().any(|w| super::region::point_in_poly(foot.0, foot.1, w));
        has_wall(p) && own(foot_of(p))
    };
    // The tool edge along the stock's side cuts nothing.
    const TOUCH_MM: f64 = 0.02;
    // Wholly beside the stock, but nearer than a descent there may be.
    let too_close = |q: (f64, f64)| -> bool {
        stock_poly.is_some_and(|sp| {
            let d = super::poly_offset::dist_point_to_poly_boundary(q.0, q.1, sp);
            !super::region::point_in_poly(q.0, q.1, sp) && d >= r - TOUCH_MM && d < r_clear
        })
    };
    // A stretch running out beside the stock ends in the air, away from the
    // cleared area: the way in or out there leads straight off the stock, to
    // the safety distance a descent beside it needs.
    let air_point = |p: (f64, f64)| -> Option<(f64, f64)> {
        let sp = stock_poly?;
        let near = nearest_on_poly(p.0, p.1, sp);
        let d = (p.0 - near.0).plane_len(p.1 - near.1);
        if super::region::point_in_poly(p.0, p.1, sp) || d < r - TOUCH_MM {
            return None;
        }
        let t = (r_clear + 0.1).max(d) / d;
        let q = (near.0 + (p.0 - near.0) * t, near.1 + (p.1 - near.1) * t);
        (super::poly_offset::dist_point_to_poly_boundary(q.0, q.1, sp) >= r_clear
            && !super::region::point_in_poly(q.0, q.1, sp)
            && !inside_keepout(q.0, q.1, keepouts)
            && segment_hits_keepout(q, p, keepouts).is_none())
        .then_some(q)
    };
    // The end of a wall of the face: straight on along it, off the stock to
    // where a descent beside it may be (`p`: the end, `inner`: a point of the
    // stretch before it).
    let run_off = |p: (f64, f64), inner: (f64, f64)| -> Option<(f64, f64)> {
        let sp = stock_poly.filter(|_| !own_walls.is_empty())?;
        let l = (p.0 - inner.0).plane_len(p.1 - inner.1);
        if l < 1e-6 {
            return None;
        }
        let (tx, ty) = ((p.0 - inner.0) / l, (p.1 - inner.1) / l);
        (1..=(8.0 * r_clear) as usize)
            .map(|i| (p.0 + tx * 0.5 * i as f64, p.1 + ty * 0.5 * i as f64))
            .find(|q| {
                !super::region::point_in_poly(q.0, q.1, sp)
                    && super::poly_offset::dist_point_to_poly_boundary(q.0, q.1, sp) >= r_clear + 0.1
            })
            .filter(|&q| !inside_keepout(q.0, q.1, keepouts) && segment_hits_keepout(p, q, keepouts).is_none())
    };
    for k in (0..passes).rev() {
        let reach = aw - k as f64 * step + gap + r;
        for ring in ad::offset(edge, -(r + k as f64 * step), true) {
            // Dense samples (≤ 0.5 mm) so stretches start and end near the wall.
            let mut pts: Vec<(f64, f64)> = Vec::new();
            for i in 0..ring.len() {
                let (a, c) = (ring[i], ring[(i + 1) % ring.len()]);
                let n = ((c.0 - a.0).plane_len(c.1 - a.1) / 0.5).ceil().max(1.0) as usize;
                for s in 0..n {
                    let t = s as f64 / n as f64;
                    pts.push((a.0 + (c.0 - a.0) * t, a.1 + (c.1 - a.1) * t));
                }
            }
            let n = pts.len();
            if n < 3 {
                continue;
            }
            let wall: Vec<bool> = pts.iter().map(|&p| has_wall(p)).collect();
            // Run on a little before and after a wall (one tool radius); past
            // the wall of a chosen face straight on instead ([`run_off`]), not
            // round the corner along its neighbours.
            let grow = if own_walls.is_empty() { (r / 0.5).ceil() as usize } else { 0 };
            let mut cut = vec![false; n];
            for i in (0..n).filter(|&i| wall[i]) {
                for d in 0..=grow {
                    cut[(i + d) % n] = true;
                    cut[(i + n - d % n) % n] = true;
                }
            }
            // Stretches: the whole ring closed, or the open runs of `cut`.
            let stretches: Vec<Vec<(f64, f64)>> = if cut.iter().all(|&c| c) {
                let mut s = pts.clone();
                s.push(pts[0]);
                vec![s]
            } else {
                let start = (0..n).find(|&i| !cut[i]).unwrap_or(0);
                let mut out = Vec::new();
                let mut cur: Vec<(f64, f64)> = Vec::new();
                for j in 0..n {
                    let i = (start + j) % n;
                    if cut[i] {
                        cur.push(pts[i]);
                    } else if !cur.is_empty() {
                        out.push(std::mem::take(&mut cur));
                    }
                }
                if !cur.is_empty() {
                    out.push(cur);
                }
                out.into_iter().filter(|s| s.len() >= 2).collect()
            };
            for mut st in stretches {
                // Round the end of a wall the ring turns about its edge (the
                // foot all but stands still, in small steps where the edge is
                // rounded): that arc cuts nothing, the wall ends before it.
                if !own_walls.is_empty() && st.first() != st.last() {
                    const CORNER_MM: f64 = 1.0;
                    let dist = |a: (f64, f64), c: (f64, f64)| (a.0 - c.0).plane_len(a.1 - c.1);
                    let arc_len = |s: &[(f64, f64)]| {
                        let end = foot_of(s[0]);
                        (0..s.len() - 2)
                            .take_while(|&i| dist(foot_of(s[i]), end) < CORNER_MM)
                            .filter(|&i| dist(foot_of(s[i]), foot_of(s[i + 1])) < 0.5 * dist(s[i], s[i + 1]))
                            .last()
                            .map_or(0, |i| i + 1)
                    };
                    for _ in 0..2 {
                        let n = arc_len(&st);
                        st.drain(..n);
                        st.reverse();
                    }
                }
                let first = st[0];
                let last = *st.last().unwrap();
                // Levels from the top of the highest wall along the stretch.
                let z_top = st
                    .iter()
                    .map(|&p| wall_top(foot_of(p)))
                    .fold(f64::NEG_INFINITY, f64::max)
                    .clamp(z_final, z_max);
                if z_top <= z_final + 1e-6 {
                    continue;
                }
                // Direction of the wall at the ends: over about 2 mm.
                let back = st.len().min(5) - 1;
                let q_in = run_off(first, st[back])
                    .or_else(|| clear_point(first, reach_at(first, reach)))
                    .filter(|&q| !too_close(q))
                    .or_else(|| air_point(first))
                    .or_else(|| clear_point(first, reach_at(first, reach)))
                    .ok_or_else(no_entry)?;
                let q_out = run_off(last, st[st.len() - 1 - back])
                    .or_else(|| clear_point(last, reach_at(last, reach))).or_else(|| air_point(last)).ok_or_else(no_entry)?;
                let mut z = z_top;
                b.rapid_clear_xy(q_in.0, q_in.1, retract);
                b.rapid_local(DVec3::new(q_in.0, q_in.1, z_top + 0.2));
                loop {
                    let above = z;
                    z = next_layer(z, sd, z_final);
                    let closed = (q_out.0 - q_in.0).plane_len(q_out.1 - q_in.1) < 1e-6;
                    if above < z_top && !closed {
                        // Back to the entry above the level just cut: over the
                        // cut stretch the way is free only at retract height.
                        b.rapid_clear_xy(q_in.0, q_in.1, retract);
                        b.rapid_local(DVec3::new(q_in.0, q_in.1, above + 0.2));
                    }
                    b.begin_entry();
                    b.feed_local(DVec3::new(q_in.0, q_in.1, z));
                    b.end_entry();
                    for &p in &st {
                        feed_outside_keepouts(b, p, z, keepouts);
                    }
                    b.feed_local(DVec3::new(q_out.0, q_out.1, z));
                    if (z - z_final).abs() < 1e-9 {
                        break;
                    }
                }
                b.rapid_local(DVec3::new(q_out.0, q_out.1, retract));
            }
        }
    }
    Ok(())
}

/// M69 — adaptive profiling outside a contour (adaptive core, op type
/// „clearing outside“): clears the stock between the stock silhouette and the
/// contour with controlled engagement and ends on the contour (tool centre at
/// R outside it). Levels like the contour pass; entries / links / keep-outs as
/// adaptive clearing; every check runs on the result.
pub(crate) fn adaptive_profile_engaged(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&HeightField>,
) -> Result<(), ToolpathGenError> {
    use super::adaptive as ad;
    if uses_floor_origin_axial(job) || job.feature.boundary_polyline.len() < 3 {
        // Inner / floor-origin contours: the plain contour pass.
        return contour_pass(job, b, rest);
    }
    let r = tool_radius(job);
    let sd = stepdown(job).max(0.2);
    let total = cut_depth(job).max(sd);
    let z_final = -total;
    // Layers start at the highest material around the contour: the remaining
    // material along the loop, else the stock top (the stock may stand above
    // the contour top — that is cleared here too, from where it is).
    let loop_xy = contour_loop_xy(job, b, r)?;
    let z_stock = stock_overhang_local(job, &b.frame).max(0.0);
    // The ring runs around the part, partly beside the stock: no material there.
    let z_top = match rest
        .and_then(|hf| rest_top_under_ex(b, hf, &sample_polyline(&loop_xy, (r * 0.5).max(0.5)), r, true))
    {
        Some(t) => t.min(z_stock).max(z_final),
        None => z_stock,
    };
    let retract = retract_z_with_stock(job, z_top.max(z_stock));
    let orient = |mut ring: Vec<(f64, f64)>, ccw: bool| {
        if ring.len() > 1 && ring.first() == ring.last() {
            ring.pop();
        }
        if (polygon::signed_area(&ring) > 0.0) != ccw {
            ring.reverse();
        }
        ring
    };
    let outline: Vec<(f64, f64)> = job
        .feature
        .boundary_polyline
        .iter()
        .map(|p| {
            let d = *p - b.frame.origin;
            (d.dot(b.frame.x), d.dot(b.frame.y))
        })
        .collect();
    let outline = orient(outline, true);
    let Some(stock_poly) = super::stock_region_polygon(job, &b.frame) else {
        return Err(ToolpathGenError::InvalidGeometry);
    };
    let stock_paths = vec![orient(stock_poly.clone(), true)];
    let engage = stepover(job).max(0.05).min(r);
    // M81: helix Ø from the tool's helix range (accepted criteria), not from
    // the stepdown.
    let _ = sd;
    let helix_d = crate::cam::entry_calc::preferred_helix_path_d(&job.tool).max(0.1);
    let params = ad::AdaptiveParams {
        tool_diameter: 2.0 * r,
        helix_ramp_diameter: helix_d,
        // The core cuts an area per distance of factor · Dc (optimalCutAreaPD):
        // the factor is a share of the diameter.
        step_over_factor: (engage / (2.0 * r)).clamp(0.01, 1.0),
        tolerance: 0.1,
        // Roughing allowance: the core works on the polygonal outline within
        // its tolerance; the exact contour is cut by the contour pass below.
        stock_to_leave: PROFILE_ALLOWANCE_MM,
        force_inside_out: false,
        finishing_profile: true,
        keep_tool_down_ratio: 3.0,
        // Clearing outside: region = stock (with the core's overshoot) minus
        // the contour, so the whole stock around the part is cleared and the
        // core may enter from outside the stock. (Its „profiling“ types only
        // clear a narrow band of 2·(helix + R) along the contour.)
        op_type: 1,
        use_entry_hint: false,
        entry_hint_x: 0.0,
        entry_hint_y: 0.0,
    };
    // Region the core clears: the stock with its overshoot minus the contour.
    let mut region: Vec<Vec<(f64, f64)>> = ad::offset(&stock_paths, 4.0 * r + PROFILE_ALLOWANCE_MM, false)
        .into_iter()
        .map(|ring| orient(ring, true))
        .collect();
    region.push(orient(outline.clone(), false));
    let target = ad::reachable(&region, r, PROFILE_ALLOWANCE_MM);
    let (regions, cov) = ad::run_checked(&params, &stock_paths, &[outline.clone()], &target)
        .map_err(|_| ToolpathGenError::InvalidGeometry)?;
    // A thin stock band (e.g. 1 mm of allowance): the core filters cuts
    // below its minimum area per step, takes the band as cleared and leaves
    // most of it standing. The contour pass cuts it (wider stock with its
    // outer rings) — with a note, never an incomplete adaptive path.
    if cov.incomplete(r) {
        b.notes.push(t!(
            "toolpath_gen.adaptive_profile_uncut",
            uncut = format!("{:.0}", cov.uncut_area),
            target = format!("{:.0}", cov.target_area)
        ));
        return contour_pass(job, b, rest);
    }
    if !regions
        .iter()
        .any(|rg| rg.paths.iter().any(|p| p.motion == ad::MT_CUTTING && p.xy.len() >= 4))
    {
        return Err(ToolpathGenError::EmptyPath);
    }
    // The part itself is a keep-out for the emitted moves: the contour grown
    // by R (round) — entry helices / detours are pushed out of it like out of
    // any other keep-out (the core plans with the allowance already).
    let mut keepouts_now = keepouts_xy(job, b);
    for ring in ad::offset(&[outline.clone()], r + 0.05, true) {
        keepouts_now.push(KeepOut::Polygon { pts: ring });
    }
    // Entries beside the stock only (the core plans against the stock).
    let air = {
        let pad = 2.0 * outside_entry_radius(job) + 2.0 * r + 4.0;
        let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        for &(x, y) in stock_poly.iter() {
            (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
        }
        AirMap::new((x0 - pad, y0 - pad, x1 + pad, y1 + pad), Some(&stock_poly), b, None, z_final)
    };
    emit_adaptive_levels(
        b,
        &regions,
        AdaptiveLevels { mode: job.lead_in, z_top, z_final, sd, retract, r, helix_d, r_clear: outside_entry_radius(job), stands_to: None },
        &air,
        &keepouts_now,
    );
    // Finish on the contour: the existing contour pass (ramps on its own
    // path, keep-outs, levels) takes the allowance.
    contour_pass(job, b, rest)
}

/// M69 — radial allowance of the adaptive profiling roughing [mm].
const PROFILE_ALLOWANCE_MM: f64 = 0.3;

/// M68/M69 — levels of an adaptive 2D plan: per level and region an entry
/// (from outside the stock straight down, else helix ≤ 1:10), the core's
/// cutting / link paths at depth (never into a keep-out), retract links with
/// a backward ramp re-entry, retract at the end of each region.
struct AdaptiveLevels {
    /// M73 — `LeadStrategy::Helix`: always helix; `Outside`: only regions
    /// enterable from outside the stock (others are left out); else auto.
    mode: crate::cam::operations::LeadStrategy,
    z_top: f64,
    z_final: f64,
    sd: f64,
    retract: f64,
    r: f64,
    helix_d: f64,
    /// Tool radius + safety distance for a descent beside the stock.
    r_clear: f64,
    /// 3D roughing: top of the stock. Its levels clear different areas; a
    /// helix goes down from above what the path left standing there.
    stands_to: Option<f64>,
}

/// How high the stock (up to `top`) stands anywhere a cutter of radius `r`
/// sweeps on a helix of radius `hr` about `c`, the path so far cut out of it.
pub(super) fn stands_under_helix(b: &PathBuilder, c: (f64, f64), hr: f64, r: f64, top: f64) -> f64 {
    let reach = hr + r;
    // Feed moves near it: start, way, higher end.
    let mut near: Vec<((f64, f64), (f64, f64), f64)> = Vec::new();
    let mut last: Option<DVec3> = None;
    for p in &b.points {
        let q = b.frame.local(p.position);
        if let (Some(a), crate::cam::toolpath::MotionType::Feed) = (last, p.motion) {
            let beside = |lo: f64, hi: f64, at: f64| lo - r > at + reach || hi + r < at - reach;
            if !beside(a.x.min(q.x), a.x.max(q.x), c.0) && !beside(a.y.min(q.y), a.y.max(q.y), c.1) {
                near.push(((a.x, a.y), (q.x - a.x, q.y - a.y), a.z.max(q.z)));
            }
        }
        last = Some(q);
    }
    // Samples at most half a millimetre apart, the rim just inside the cut
    // of the same helix one level higher.
    let rim = reach - 0.05;
    let rings = (rim / 0.5).ceil().max(1.0) as usize;
    let mut stands = f64::NEG_INFINITY;
    for i in 0..=rings {
        let rr = rim * i as f64 / rings as f64;
        let n = ((2.0 * PI * rr / 0.5).ceil() as usize).max(1);
        for k in 0..n {
            let (sin, cos) = (2.0 * PI * k as f64 / n as f64).sin_cos();
            let q = (c.0 + rr * cos, c.1 + rr * sin);
            let mut h = top;
            for (a, w, z) in near.iter().filter(|m| m.2 < top) {
                if *z >= h {
                    continue;
                }
                let (dx, dy) = (q.0 - a.0, q.1 - a.1);
                let t = ((dx * w.0 + dy * w.1) / (w.0 * w.0 + w.1 * w.1).max(1e-18)).clamp(0.0, 1.0);
                if (dx - t * w.0).plane_len(dy - t * w.1) <= r {
                    h = *z;
                }
            }
            stands = stands.max(h);
        }
    }
    stands
}

fn emit_adaptive_levels(
    b: &mut PathBuilder,
    regions: &[super::adaptive::AdaptiveRegion],
    lv: AdaptiveLevels,
    air: &AirMap,
    keepouts_now: &[KeepOut],
) -> Emitted {
    use super::adaptive as ad;
    let AdaptiveLevels { mode, z_top, z_final, sd, retract, r, helix_d, r_clear, stands_to } = lv;
    use crate::cam::operations::LeadStrategy as LS;
    let pts = |p: &ad::AdaptivePath| -> Vec<(f64, f64)> {
        p.xy.chunks(2).map(|c| (c[0], c[1])).collect()
    };

    // Entries in air: each region's descent and, „Nur von außen“, each
    // re-entry — beside the stock, or where the remaining material (earlier
    // operations, and what this level has already cleared) leaves room. The
    // plan is the same on every level and the map holds the material at the
    // band's lowest level, so the points are found once.
    let entries = plan_air_entries(regions, air, r, r_clear, keepouts_now, mode != LS::Helix);
    // Helix about `c` from `from` to `to`: from above what stands there.
    let helix = |b: &mut PathBuilder, c: (f64, f64), from: f64, to: f64| {
        let hr = 0.5 * helix_d;
        let top = stands_to.map_or(from, |t| stands_under_helix(b, c, hr, r, t) + 0.2);
        let from = if top > from + 0.05 { top } else { from };
        let p0 = push_out_of_keepouts((c.0 + hr, c.1), keepouts_now);
        b.rapid_clear_xy(p0.0, p0.1, retract);
        b.rapid_local(DVec3::new(p0.0, p0.1, from));
        let mut h = from;
        while h > to + 1e-9 {
            // One stepdown (and the 0.2 mm above it) at a time.
            let next = if h - sd - 0.2 <= to + 1e-6 { to } else { h - sd };
            stepped_helix_down(b, c, hr, h, next, keepouts_now);
            h = next;
        }
    };
    let mut emitted = Emitted::default();
    let mut z = z_top;
    let mut first_level = true;
    loop {
        let level_top = z;
        z = next_layer(z, sd, z_final);
        let start_h = level_top + 0.2;
        for (ri, rg) in regions.iter().enumerate() {
            // Entry: straight down in air (beside the stock with the tool
            // edge the safety distance away, beside remaining material with
            // [`AIR_MARGIN_MM`] + one rest cell), reaching the core's entry
            // point horizontally at depth; else helix about the core's helix
            // centre (the engagement guard decides).
            let (hx, hy) = (rg.helix_x, rg.helix_y);
            let descent = if mode == LS::Helix { None } else { entries.get(ri).and_then(|e| e.0) };
            let outside = descent.is_some();
            if mode == LS::Outside && !outside {
                // „Nur von außen“: this region has no outside entry — left out.
                if first_level {
                    emitted.left_out.get_or_insert((hx, hy));
                }
                continue;
            }
            b.begin_entry();
            if let Some((ex, ey)) = descent {
                b.rapid_clear_xy(ex, ey, retract);
                b.rapid_local(DVec3::new(ex, ey, start_h));
                b.feed_local(DVec3::new(ex, ey, z));
                if (ex - hx).plane_len(ey - hy) > 1e-6 {
                    b.feed_local(DVec3::new(hx, hy, z));
                }
            } else {
                helix(b, (hx, hy), start_h, z);
            }
            b.end_entry();
            let mut reenter = false;
            for (pi, p) in rg.paths.iter().enumerate() {
                let q = pts(p);
                if q.is_empty() {
                    continue;
                }
                if reenter && p.motion != ad::MT_LINK_NOT_CLEAR {
                    // Re-entry straight down in air (cleared area or beside
                    // the stock), then onto the pass start — no ramp in the
                    // material where that is possible.
                    let air_entry = entries.get(ri).and_then(|e| e.1.get(pi)).copied().flatten();
                    if mode == LS::Outside && air_entry.is_none() {
                        // „Nur von außen“ without such a point: the region
                        // ends here, on every level at the same pass (the
                        // plan is the same), so no level cuts under material
                        // a level above left standing.
                        if first_level {
                            emitted.left_out.get_or_insert(q[0]);
                        }
                        break;
                    }
                    if let Some((ex, ey)) = air_entry {
                        reenter = false;
                        b.begin_entry();
                        b.rapid_clear_xy(ex, ey, retract);
                        b.rapid_local(DVec3::new(ex, ey, start_h));
                        b.feed_local(DVec3::new(ex, ey, z));
                        b.feed_local(DVec3::new(q[0].0, q[0].1, z));
                        b.end_entry();
                    } else {
                    b.begin_entry();
                    // Re-entry after a retract: a pass starts touching uncut
                    // material, so no straight descent — ramp (≤ 1:10)
                    // backwards along this pass, reaching depth at its start.
                    reenter = false;
                    let need = (start_h - z) / b.slope_or(super::links::RAMP_SLOPE);
                    let pass_len: f64 =
                        q.windows(2).map(|w| (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1)).sum();
                    // M80: the backward ramp must also satisfy the guard's 1:4
                    // over its straight extent (ramp start → pass start).
                    let ramp_ok = pass_len >= need && {
                        let walk = ramp_walk(&q, need);
                        let e = q[*walk.last().unwrap()];
                        let chord = (e.0 - q[0].0).plane_len(e.1 - q[0].1);
                        (start_h - z) <= 0.25 * chord - 0.15
                    };
                    if !ramp_ok {
                        // Too short for a straight backward ramp (a back-and-
                        // forth ramp gains depth without lateral extent): helix
                        // about the pass start instead, then onto it.
                        helix(b, q[0], start_h, z);
                        feed_outside_keepouts_z(b, q[0], z, keepouts_now);
                    } else {
                    let walk = ramp_walk(&q, need);
                    let (sx, sy) = push_out_of_keepouts(q[*walk.last().unwrap()], keepouts_now);
                    b.rapid_clear_xy(sx, sy, retract);
                    b.rapid_local(DVec3::new(sx, sy, start_h));
                    let total: f64 = walk
                        .windows(2)
                        .map(|w| (q[w[1]].0 - q[w[0]].0).plane_len(q[w[1]].1 - q[w[0]].1))
                        .sum();
                    let mut dist = total;
                    for k in (0..walk.len().saturating_sub(1)).rev() {
                        let (a, c) = (q[walk[k + 1]], q[walk[k]]);
                        dist -= (a.0 - c.0).plane_len(a.1 - c.1);
                        let zz = z + (start_h - z) * (dist.max(0.0) / total.max(1e-9));
                        feed_outside_keepouts_z(b, c, zz, keepouts_now);
                    }
                    feed_outside_keepouts_z(b, q[0], z, keepouts_now);
                    }
                    b.end_entry();
                    }
                }
                match p.motion {
                    ad::MT_LINK_NOT_CLEAR => {
                        // Leave (retract); the next pass is entered by a ramp.
                        reenter = true;
                        if let Some(last) = b.last_local() {
                            b.rapid_local(DVec3::new(last.x, last.y, retract));
                        }
                    }
                    _ => {
                        // Cutting and links through the cleared area: at depth;
                        // never into a (mitred) keep-out corner. Links are
                        // marked as such (feed through cleared space).
                        let n0 = b.points.len();
                        for &(x, y) in &q {
                            feed_outside_keepouts(b, (x, y), z, keepouts_now);
                        }
                        if p.motion == ad::MT_LINK_CLEAR {
                            for pt in &mut b.points[n0..] {
                                pt.role = crate::cam::toolpath::MoveRole::Link;
                            }
                        }
                        if first_level && p.motion == ad::MT_CUTTING {
                            emitted.cut.push(q.clone());
                        }
                    }
                }
            }
            if let Some(last) = b.points.last().map(|p| p.position) {
                let l = b.frame.local(last);
                b.rapid_local(DVec3::new(l.x, l.y, retract));
            }
        }
        first_level = false;
        if (z - z_final).abs() < 1e-9 {
            break;
        }
    }
    emitted
}

/// Wall finishing beside material „Nur von außen“ left standing: `done` is
/// air plus what the clearing cut, `band` the allowance strip along the
/// walls (the rings' own material).
struct WallGuard {
    done: AirMap,
    band: AirMap,
}

impl WallGuard {
    /// The tool disc at `p` meets material beyond the allowance strip (more
    /// than [`WALL_GUARD_MM2`], cusps between passes stay below).
    fn blocks(&self, p: (f64, f64), r: f64) -> bool {
        let m = &self.done;
        let k = (r / m.h).ceil() as i64 + 1;
        let (ci, cj) = (((p.0 - m.x0) / m.h).round() as i64, ((p.1 - m.y0) / m.h).round() as i64);
        let mut n = 0usize;
        for j in cj - k..=cj + k {
            for i in ci - k..=ci + k {
                let (x, y) = (m.x0 + i as f64 * m.h, m.y0 + j as f64 * m.h);
                if (x - p.0).plane_len(y - p.1) > r || i < 0 || j < 0 || i as usize >= m.nx || j as usize >= m.ny {
                    continue;
                }
                let c = j as usize * m.nx + i as usize;
                if !m.air[c] && !self.band.air[c] {
                    n += 1;
                }
            }
        }
        n as f64 * m.h * m.h > WALL_GUARD_MM2
    }
}

/// Material beside a wall ring that blocks it [mm²].
const WALL_GUARD_MM2: f64 = 2.0;

/// What [`emit_adaptive_levels`] cut (the plan is the same on every level).
#[derive(Default)]
struct Emitted {
    /// Cutting polylines of one level (cut XY).
    cut: Vec<Vec<(f64, f64)>>,
    /// „Nur von außen“ left material standing: one point of it (cut XY).
    left_out: Option<(f64, f64)>,
}

/// Air / material in cut XY at one height: a raster ([`AIR_CELL_MM`]) where
/// `true` is air — beside the stock, or where the remaining material (rest
/// height field of the earlier operations) stands no higher than that
/// height. Unknown rest counts as material. Cutting moves of the plan being
/// emitted clear cells as they go ([`AirMap::cut`]).
#[derive(Clone)]
pub(crate) struct AirMap {
    x0: f64,
    y0: f64,
    h: f64,
    nx: usize,
    ny: usize,
    air: Vec<bool>,
    /// Stock silhouette (cut XY): a descent outside it keeps the safety
    /// distance (the blank is never exactly to size).
    stock: Option<Vec<(f64, f64)>>,
    /// Extra distance tool edge → remaining material at a descent [mm].
    margin: f64,
    /// Some air inside the stock comes from the rest height field.
    from_rest: bool,
}

impl AirMap {
    /// Map over `bounds` (x0, y0, x1, y1) at local height `z`.
    fn new(
        bounds: (f64, f64, f64, f64),
        stock: Option<&[(f64, f64)]>,
        b: &PathBuilder,
        rest: Option<&HeightField>,
        z: f64,
    ) -> Self {
        let (x0, y0, x1, y1) = bounds;
        let mut h = AIR_CELL_MM;
        while ((x1 - x0) / h) * ((y1 - y0) / h) > 4.0e6 {
            h *= 1.5;
        }
        let nx = ((x1 - x0) / h).ceil().max(1.0) as usize + 1;
        let ny = ((y1 - y0) / h).ceil().max(1.0) as usize + 1;
        // Rest only in a field along the cut axis.
        let rest = rest.filter(|hf| hf.field_height_axis().dot(b.frame.z) >= 0.999_999);
        let top = |x: f64, y: f64| -> Option<f64> {
            let hf = rest?;
            let f = hf.world_tip_to_field(b.frame.world(DVec3::new(x, y, 0.0)));
            let t = hf.sample_z(f.x, f.y)?;
            let w = match hf.frame {
                Some(fr) => fr.world(DVec3::new(f.x, f.y, t)),
                None => DVec3::new(f.x, f.y, t),
            };
            Some((w - b.frame.origin).dot(b.frame.z))
        };
        let mut from_rest = false;
        let air = (0..nx * ny)
            .map(|k| {
                let (x, y) = (x0 + (k % nx) as f64 * h, y0 + (k / nx) as f64 * h);
                if stock.is_some_and(|sp| !super::region::point_in_poly(x, y, sp)) {
                    return true;
                }
                let a = top(x, y).is_some_and(|t| t <= z + 0.05);
                from_rest |= a;
                a
            })
            .collect();
        let cell = rest.map_or(0.0, |hf| {
            let (cx, cy) = hf.cell_size_xy();
            cx.plane_len(cy)
        });
        Self { x0, y0, h, nx, ny, air, stock: stock.map(|s| s.to_vec()), margin: AIR_MARGIN_MM + cell, from_rest }
    }

    /// Same raster, all material.
    fn blank(&self) -> Self {
        Self { air: vec![false; self.air.len()], from_rest: false, ..self.clone() }
    }

    fn at(&self, i: usize, j: usize) -> (f64, f64) {
        (self.x0 + i as f64 * self.h, self.y0 + j as f64 * self.h)
    }

    /// Cells a disc of radius `r` (less a tolerance, conservative) along the
    /// polyline `q` clears.
    fn cut(&mut self, q: &[(f64, f64)], r: f64) {
        let rr = (r - 0.1).max(0.0);
        let (h, nx, ny) = (self.h, self.nx, self.ny);
        let segs: Vec<((f64, f64), (f64, f64))> =
            if q.len() == 1 { vec![(q[0], q[0])] } else { q.windows(2).map(|w| (w[0], w[1])).collect() };
        for (a, c) in segs {
            let (dx, dy) = (c.0 - a.0, c.1 - a.1);
            let l2 = dx * dx + dy * dy;
            let i0 = (((a.0.min(c.0) - rr - self.x0) / h).floor().max(0.0)) as usize;
            let i1 = ((((a.0.max(c.0) + rr - self.x0) / h).ceil()).max(0.0) as usize).min(nx - 1);
            let j0 = (((a.1.min(c.1) - rr - self.y0) / h).floor().max(0.0)) as usize;
            let j1 = ((((a.1.max(c.1) + rr - self.y0) / h).ceil()).max(0.0) as usize).min(ny - 1);
            for j in j0..=j1 {
                for i in i0..=i1 {
                    let (x, y) = self.at(i, j);
                    let t = if l2 > 0.0 { (((x - a.0) * dx + (y - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
                    let (ex, ey) = (a.0 + t * dx - x, a.1 + t * dy - y);
                    if ex * ex + ey * ey <= rr * rr {
                        self.air[j * nx + i] = true;
                    }
                }
            }
        }
    }

    /// Material cells within `rad` of (x, y); off the map counts as material.
    fn uncut(&self, x: f64, y: f64, rad: f64) -> usize {
        let mut n = 0;
        let k = (rad / self.h).ceil() as i64 + 1;
        let (ci, cj) = (((x - self.x0) / self.h).round() as i64, ((y - self.y0) / self.h).round() as i64);
        for j in cj - k..=cj + k {
            for i in ci - k..=ci + k {
                let (px, py) = (self.x0 + i as f64 * self.h, self.y0 + j as f64 * self.h);
                if (px - x).plane_len(py - y) > rad {
                    continue;
                }
                if i < 0 || j < 0 || i as usize >= self.nx || j as usize >= self.ny || !self.air[j as usize * self.nx + i as usize] {
                    n += 1;
                }
            }
        }
        n
    }

    /// How far uncut material within `rad` of `p` reaches along the unit
    /// direction `n` (largest projection; off the map counts as material);
    /// `None` without material.
    fn reach(&self, p: (f64, f64), rad: f64, n: (f64, f64)) -> Option<f64> {
        let mut best: Option<f64> = None;
        let k = (rad / self.h).ceil() as i64 + 1;
        let (ci, cj) = (((p.0 - self.x0) / self.h).round() as i64, ((p.1 - self.y0) / self.h).round() as i64);
        for j in cj - k..=cj + k {
            for i in ci - k..=ci + k {
                let (px, py) = (self.x0 + i as f64 * self.h, self.y0 + j as f64 * self.h);
                if (px - p.0).plane_len(py - p.1) > rad {
                    continue;
                }
                if i < 0 || j < 0 || i as usize >= self.nx || j as usize >= self.ny || !self.air[j as usize * self.nx + i as usize] {
                    let d = (px - p.0) * n.0 + (py - p.1) * n.1;
                    best = Some(best.map_or(d, |b| b.max(d)));
                }
            }
        }
        best
    }

    /// The material as rings for the core (outer CCW, holes CW), grown by
    /// the margin; `None` when no rest makes room inside the stock (the
    /// stock silhouette stays the material, as before).
    fn material_rings(&self) -> Option<Vec<Vec<(f64, f64)>>> {
        if !self.from_rest {
            return None;
        }
        let h2 = 0.5 * self.h;
        let mut rects: Vec<Vec<(f64, f64)>> = Vec::new();
        for j in 0..self.ny {
            let mut i = 0;
            while i < self.nx {
                if self.air[j * self.nx + i] {
                    i += 1;
                    continue;
                }
                let s = i;
                while i < self.nx && !self.air[j * self.nx + i] {
                    i += 1;
                }
                let (a, _) = self.at(s, j);
                let (c, y) = self.at(i - 1, j);
                rects.push(vec![(a - h2, y - h2), (c + h2, y - h2), (c + h2, y + h2), (a - h2, y + h2)]);
            }
        }
        Some(super::adaptive::offset(&rects, self.margin, false))
    }
}

/// Descent points of an adaptive plan, per region: the region's entry and
/// („Nur von außen“, `reentries`) each re-entry — indexed by path, `Some`
/// only at a pass that follows a link over material. A point qualifies when
/// the tool disc plus the map's margin lies in air at that moment of the
/// level (the map, plus what earlier cutting moves of this level cleared),
/// beside the stock only with the tool edge `r_clear − r` away from it, and
/// the horizontal way to the entry point meets no more material than that
/// point itself.
fn plan_air_entries(
    regions: &[super::adaptive::AdaptiveRegion],
    map: &AirMap,
    r: f64,
    r_clear: f64,
    keepouts: &[KeepOut],
    reentries: bool,
) -> Vec<(Option<(f64, f64)>, Vec<Option<(f64, f64)>>)> {
    use super::adaptive as ad;
    let pts = |p: &ad::AdaptivePath| -> Vec<(f64, f64)> { p.xy.chunks(2).map(|c| (c[0], c[1])).collect() };
    let reach = r_clear + r + 2.0;
    let mut air = map.clone();
    let find = |air: &AirMap, s: (f64, f64)| -> Option<(f64, f64)> {
        let at_start = air.uncut(s.0, s.1, r);
        let ok = |e: (f64, f64)| -> bool {
            let beside_ok = air.stock.as_deref().is_none_or(|sp| {
                super::region::point_in_poly(e.0, e.1, sp) || disk_outside_poly(e.0, e.1, r_clear, sp)
            });
            if !beside_ok
                || air.uncut(e.0, e.1, r + air.margin) > 0
                || inside_keepout(e.0, e.1, keepouts)
                || segment_hits_keepout(e, s, keepouts).is_some()
            {
                return false;
            }
            let l = (s.0 - e.0).plane_len(s.1 - e.1);
            let n = (l / air.h).ceil().max(1.0) as usize;
            (1..n).all(|k| {
                let t = k as f64 / n as f64;
                air.uncut(e.0 + (s.0 - e.0) * t, e.1 + (s.1 - e.1) * t, r) <= at_start
            })
        };
        if ok(s) {
            return Some(s);
        }
        // Straight out of the stock (the usual entry beside it).
        if let Some(sp) = air.stock.as_deref().filter(|sp| !super::region::point_in_poly(s.0, s.1, sp)) {
            let q = nearest_on_poly(s.0, s.1, sp);
            let (dx, dy) = (s.0 - q.0, s.1 - q.1);
            let l = dx.plane_len(dy);
            if l > 1e-9 {
                let e = (q.0 + dx / l * (r_clear + 0.1), q.1 + dy / l * (r_clear + 0.1));
                if ok(e) {
                    return Some(e);
                }
            }
        }
        let mut d = AIR_CELL_MM;
        while d <= reach {
            for k in 0..32 {
                let a = 2.0 * PI * k as f64 / 32.0;
                let e = (s.0 + d * a.cos(), s.1 + d * a.sin());
                if ok(e) {
                    return Some(e);
                }
            }
            d += AIR_CELL_MM;
        }
        None
    };
    let mut out = Vec::with_capacity(regions.len());
    for rg in regions {
        let start = find(&air, (rg.helix_x, rg.helix_y));
        let mut row = vec![None; rg.paths.len()];
        let mut reenter = false;
        for (pi, p) in rg.paths.iter().enumerate() {
            let q = pts(p);
            if q.is_empty() {
                continue;
            }
            if reenter && p.motion != ad::MT_LINK_NOT_CLEAR {
                reenter = false;
                if reentries {
                    row[pi] = find(&air, q[0]);
                }
            }
            if p.motion == ad::MT_LINK_NOT_CLEAR {
                reenter = true;
            } else if p.motion == ad::MT_CUTTING {
                air.cut(&q, r);
            }
        }
        out.push((start, row));
    }
    out
}

/// Wedge removal before the core's finishing ring: tool-edge slack of the
/// raster tests against the conservative [`AirMap::cut`] (r − 0.1) [mm].
const WEDGE_SLACK_MM: f64 = 0.25;
/// Engagement of the finishing ring above which approach rings are added
/// (the engagement check's overload factor).
const WEDGE_OVERLOAD: f64 = 1.25;

/// Closed ring resampled at about `step` (the first point not repeated).
fn resample_closed(ring: &[(f64, f64)], step: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    let n = ring.len();
    for i in 0..n {
        let (a, c) = (ring[i], ring[(i + 1) % n]);
        let l = (c.0 - a.0).plane_len(c.1 - a.1);
        let k = (l / step).ceil().max(1.0) as usize;
        for j in 0..k {
            let t = j as f64 / k as f64;
            out.push((a.0 + (c.0 - a.0) * t, a.1 + (c.1 - a.1) * t));
        }
    }
    out
}

/// Even-odd inside of a set of rings.
fn inside_rings(x: f64, y: f64, rings: &[Vec<(f64, f64)>]) -> bool {
    rings.iter().filter(|r| r.len() >= 3 && super::region::point_in_poly(x, y, r)).count() % 2 == 1
}

/// Path is a closed ring on the tool-centre boundary `f` (within `tol`).
fn on_rings(q: &[(f64, f64)], f: &[Vec<(f64, f64)>], tol: f64) -> bool {
    if q.len() < 4 || (q[0].0 - q[q.len() - 1].0).plane_len(q[0].1 - q[q.len() - 1].1) > tol {
        return false;
    }
    let d = |p: (f64, f64)| -> f64 {
        f.iter()
            .flat_map(|r| (0..r.len()).map(move |i| (r[i], r[(i + 1) % r.len()])))
            .map(|(a, c)| {
                let (dx, dy) = (c.0 - a.0, c.1 - a.1);
                let l2 = dx * dx + dy * dy;
                let t = if l2 > 0.0 { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
                (a.0 + t * dx - p.0).plane_len(a.1 + t * dy - p.1)
            })
            .fold(f64::MAX, f64::min)
    };
    let stride = (q.len() / 24).max(1);
    q.iter().step_by(stride).all(|&p| d(p) <= tol)
}

/// Rest wedges before the core's finishing ring (accepted plan „Restkeile
/// stufenweise abtragen“): where the clearing leaves material such that the
/// finishing ring would engage more than [`WEDGE_OVERLOAD`] · `ae`, rings
/// parallel to it are cut first, from the outside of the rest inwards in
/// steps of `ae` — only the stretches that meet material, linked over
/// cleared area at depth or lifted. The finishing ring itself and regions
/// without such a wedge stay as the core planned them.
///
/// Engagement of a ring point: tool radius + how far uncut material reaches
/// from it into the cleared side (raster, the same cell as the air map).
/// Ring k (offset k·ae into the area) meets after ring k+1 only material
/// below (k+1)·ae − r, so its radial engagement is ≤ ae; rings lie at the
/// tool-centre distance r + aw + k·ae from every wall and island (Clipper
/// offset of the whole area), so they never touch the allowance.
fn add_wedge_rings(
    regions: &mut [super::adaptive::AdaptiveRegion],
    paths: &[Vec<(f64, f64)>],
    air: &AirMap,
    r: f64,
    aw: f64,
    ae: f64,
) {
    use super::adaptive as ad;
    if ae <= 1e-6 || r <= WEDGE_SLACK_MM + 0.1 {
        return;
    }
    let f_all = ad::offset(paths, -(r + aw), true);
    if f_all.is_empty() {
        return;
    }
    let pts = |p: &ad::AdaptivePath| -> Vec<(f64, f64)> { p.xy.chunks(2).map(|c| (c[0], c[1])).collect() };
    let mk = |motion: i32, q: &[(f64, f64)]| ad::AdaptivePath {
        motion,
        xy: q.iter().flat_map(|&(x, y)| [x, y]).collect(),
    };
    let rr = r - WEDGE_SLACK_MM;
    let mut map = air.clone();
    // A straight move at depth meets no material (and so no wall).
    let clear = |map: &AirMap, a: (f64, f64), c: (f64, f64)| -> bool {
        let l = (c.0 - a.0).plane_len(c.1 - a.1);
        let n = (l / map.h).ceil().max(1.0) as usize;
        (0..=n).all(|k| {
            let t = k as f64 / n as f64;
            map.uncut(a.0 + (c.0 - a.0) * t, a.1 + (c.1 - a.1) * t, rr) == 0
        })
    };
    for rg in regions.iter_mut() {
        // The finishing rings: the trailing closed cutting paths on the
        // tool-centre boundary.
        let mut fin = rg.paths.len();
        for (i, p) in rg.paths.iter().enumerate().rev() {
            if p.motion != ad::MT_CUTTING {
                continue;
            }
            if on_rings(&pts(p), &f_all, 0.2) {
                fin = i;
            } else {
                break;
            }
        }
        for p in &rg.paths[..fin] {
            if p.motion == ad::MT_CUTTING {
                map.cut(&pts(p), r);
            }
        }
        if fin == rg.paths.len() {
            continue;
        }
        // Engagement of the finishing rings on the cleared map.
        let mut fin_pts: Vec<(f64, f64)> = Vec::new();
        let mut ae_max: f64 = 0.0;
        for p in rg.paths[fin..].iter().filter(|p| p.motion == ad::MT_CUTTING) {
            let q = pts(p);
            let s = resample_closed(&q[..q.len() - 1], map.h);
            let m = s.len();
            if m < 3 {
                continue;
            }
            // Side of the area: left of the ring when most probes say so.
            let left = (0..m)
                .step_by((m / 16).max(1))
                .filter(|&i| {
                    let (a, c) = (s[i], s[(i + 1) % m]);
                    let l = (c.0 - a.0).plane_len(c.1 - a.1).max(1e-12);
                    inside_rings(a.0 - (c.1 - a.1) / l * 0.5, a.1 + (c.0 - a.0) / l * 0.5, &f_all)
                })
                .count()
                * 2
                >= m.div_ceil((m / 16).max(1));
            for i in 0..m {
                let (a, c) = (s[(i + m - 1) % m], s[(i + 1) % m]);
                let l = (c.0 - a.0).plane_len(c.1 - a.1).max(1e-12);
                let (tx, ty) = ((c.0 - a.0) / l, (c.1 - a.1) / l);
                let nrm = if left { (-ty, tx) } else { (ty, -tx) };
                if let Some(d) = map.reach(s[i], rr, nrm) {
                    ae_max = ae_max.max(r + d);
                }
            }
            fin_pts.extend(s);
        }
        if ae_max <= WEDGE_OVERLOAD * ae || fin_pts.is_empty() {
            for p in &rg.paths[fin..] {
                if p.motion == ad::MT_CUTTING {
                    map.cut(&pts(p), r);
                }
            }
            continue;
        }
        let n = ((ae_max / ae).ceil() as usize).saturating_sub(1).min(64);
        let near = |p: (f64, f64)| -> f64 {
            fin_pts.iter().map(|q| (q.0 - p.0).plane_len(q.1 - p.1)).fold(f64::MAX, f64::min)
        };
        let mut cur = {
            let q = pts(&rg.paths[fin - 1]);
            q.last().copied().unwrap_or((rg.start_x, rg.start_y))
        };
        // Where the core's link to the finishing ring starts (the clearing end).
        let link_at = fin.checked_sub(1).filter(|&i| rg.paths[i].motion != ad::MT_CUTTING);
        let insert_at = link_at.unwrap_or(fin);
        if let Some(i) = link_at {
            if let Some(&p0) = pts(&rg.paths[i]).first() {
                cur = p0;
            }
        }
        let mut added: Vec<ad::AdaptivePath> = Vec::new();
        for k in (1..=n).rev() {
            let off = k as f64 * ae;
            for ring in ad::offset(&f_all, -off, true) {
                let s = resample_closed(&ring, map.h);
                let m = s.len();
                if m < 3 || near(s[0]) > off + 2.0 * r {
                    continue;
                }
                let hit: Vec<bool> = s.iter().map(|&p| map.uncut(p.0, p.1, rr) > 0).collect();
                let Some(gap0) = hit.iter().position(|h| !h) else {
                    // Material all round: the whole ring.
                    let mut q = s.clone();
                    q.push(s[0]);
                    added.push(mk(ad::MT_LINK_NOT_CLEAR, &[cur]));
                    added.push(mk(ad::MT_CUTTING, &q));
                    map.cut(&q, r);
                    cur = s[0];
                    continue;
                };
                // Runs of material in ring order, starting after a free point;
                // free stretches shorter than 3·r are cut through (air).
                let bridge = ((3.0 * r) / map.h).ceil() as usize;
                let mut runs: Vec<(usize, usize)> = Vec::new();
                let mut i = 0;
                while i < m {
                    let j = (gap0 + i) % m;
                    if hit[j] {
                        let s0 = i;
                        while i < m && hit[(gap0 + i) % m] {
                            i += 1;
                        }
                        match runs.last_mut() {
                            Some(last) if s0 - last.1 <= bridge => last.1 = i,
                            _ => runs.push((s0, i)),
                        }
                    } else {
                        i += 1;
                    }
                }
                for (a, e) in runs {
                    // One free point before and after: start and end in air.
                    let q: Vec<(f64, f64)> =
                        (a.saturating_sub(1)..=(e).min(m)).map(|t| s[(gap0 + t) % m]).collect();
                    if q.len() < 2 {
                        continue;
                    }
                    if clear(&map, cur, q[0]) {
                        added.push(mk(ad::MT_LINK_CLEAR, &[cur, q[0]]));
                    } else {
                        added.push(mk(ad::MT_LINK_NOT_CLEAR, &[cur]));
                    }
                    added.push(mk(ad::MT_CUTTING, &q));
                    map.cut(&q, r);
                    cur = *q.last().unwrap();
                }
            }
        }
        if added.is_empty() {
            for p in &rg.paths[fin..] {
                if p.motion == ad::MT_CUTTING {
                    map.cut(&pts(p), r);
                }
            }
            continue;
        }
        // Back onto the core's way to the finishing ring: straight at depth
        // to its start where that meets no material, else lift (re-entry).
        let resume = match link_at {
            Some(i) => pts(&rg.paths[i]).first().copied(),
            None => pts(&rg.paths[fin]).first().copied(),
        };
        match resume {
            Some(p0) if clear(&map, cur, p0) => added.push(mk(ad::MT_LINK_CLEAR, &[cur, p0])),
            _ => added.push(mk(ad::MT_LINK_NOT_CLEAR, &[cur])),
        }
        let tail: Vec<ad::AdaptivePath> = rg.paths.drain(insert_at..).collect();
        rg.paths.extend(added);
        rg.paths.extend(tail);
        for p in rg.paths.iter().skip(insert_at) {
            if p.motion == ad::MT_CUTTING {
                map.cut(&pts(p), r);
            }
        }
    }
}

/// Tool edge distance to uncut material at a re-entry descent in the cleared
/// area [mm].
const AIR_MARGIN_MM: f64 = 0.5;
/// Raster cell of the cleared-area test [mm].
const AIR_CELL_MM: f64 = 0.25;

/// A squeezed helix steeper than its slope by more than this share goes down
/// by its way instead of its angle (the entry guard allows 5 %).
const HELIX_STEEP_SLACK: f64 = 1.04;

/// M80 — helix entry down from `from_h` to `to_z` about `c` (radius `hr`,
/// starting at angle 0 on the circle) in steps: the entry guard allows a
/// descent of ¼ of the lateral extent (here the helix Ø) per run, so each
/// step goes down at most ½·hr − slack, followed by a flat full turn (which
/// clears the helix disk and ends the run). Slope ≤ the operation's ramp
/// slope; every point kept out of the keep-outs.
fn stepped_helix_down(
    b: &mut PathBuilder,
    c: (f64, f64),
    hr: f64,
    from_h: f64,
    to_z: f64,
    keepouts: &[KeepOut],
) {
    let keepouts = &Boxed::new(keepouts);
    let per_turn = super::circle_steps(hr, 2.0 * PI, 24);
    let slope = b.slope_or(super::links::RAMP_SLOPE);
    // M81: the guard judges a helix by the accepted criteria (ramping angle,
    // helix Ø), so it goes down to the level in one run (≤ stepdown).
    let max_step = f64::INFINITY;
    let on_circle = |i: usize| {
        let ang = 2.0 * PI * i as f64 / per_turn as f64;
        (c.0 + hr * ang.cos(), c.1 + hr * ang.sin())
    };
    // A circle that reaches into a keep-out is squeezed at its edge: the
    // points lie closer together there, and a descent by angle became steeper
    // than the tool's ramping angle (a slanted face turned on the table).
    // Then the way travelled after each point of a turn [mm].
    let pushed: Vec<(f64, f64)> = (0..=per_turn).map(|i| keepouts.push_out(on_circle(i))).collect();
    let moved = pushed.iter().enumerate().any(|(i, p)| (p.0 - on_circle(i).0).plane_len(p.1 - on_circle(i).1) > 1e-9);
    let squeezed: Option<Vec<f64>> = moved
        .then(|| {
            pushed
                .windows(2)
                .scan(0.0, |way, w| {
                    *way += (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1);
                    Some(*way)
                })
                .collect::<Vec<f64>>()
        })
        // (Squeezed to nearly nothing: no helix, the guard refuses it.)
        .filter(|way| way.last().is_some_and(|w| *w > hr));
    let mut h = from_h;
    b.begin_circle(hr);
    while h > to_z + 1e-9 {
        let next = (h - max_step).max(to_z);
        let drop = h - next;
        let by_angle = (drop / slope / (2.0 * PI * hr)).ceil().max(1.0) * per_turn as f64;
        let too_steep = |way: &&Vec<f64>| {
            let shortest = way.windows(2).map(|w| w[1] - w[0]).fold(way[0], f64::min);
            drop / by_angle > HELIX_STEEP_SLACK * slope * shortest
        };
        if let Some(way) = squeezed.as_ref().filter(too_steep) {
            // Down by the way travelled, whole turns of it.
            let turn = *way.last().unwrap_or(&0.0);
            let turns = (drop / slope / turn).ceil().max(1.0);
            for n in 0..turns as usize {
                for (i, w) in way.iter().enumerate() {
                    let gone = (n as f64 + w / turn) / turns;
                    feed_outside(b, on_circle(i + 1), h - drop * gone, keepouts);
                }
            }
        } else {
            let steps = by_angle as usize;
            for i in 1..=steps {
                feed_outside(b, on_circle(i), h - drop * (i as f64 / steps as f64), keepouts);
            }
        }
        // Flat full turn at this depth.
        for i in 1..=per_turn {
            let ang = 2.0 * PI * i as f64 / per_turn as f64;
            feed_outside(b, (c.0 + hr * ang.cos(), c.1 + hr * ang.sin()), next, keepouts);
        }
        h = next;
    }
    b.end_circle();
}

/// M68 — index walk along `q` from its start (back and forth on short
/// passes) until at least `need` mm long; first entry is 0.
fn ramp_walk(q: &[(f64, f64)], need: f64) -> Vec<usize> {
    let mut walk = vec![0usize];
    if q.len() < 2 {
        return walk;
    }
    let len: f64 = q.windows(2).map(|w| (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1)).sum();
    if len < 1e-3 {
        return walk;
    }
    let (mut i, mut dir, mut acc, mut n) = (0usize, 1isize, 0.0_f64, 0usize);
    while acc < need && n < 100_000 {
        n += 1;
        let j = i as isize + dir;
        if j < 0 || j as usize >= q.len() {
            dir = -dir;
            continue;
        }
        let j = j as usize;
        acc += (q[j].0 - q[i].0).plane_len(q[j].1 - q[i].1);
        walk.push(j);
        i = j;
    }
    walk
}

/// M68 — feed to `to` at local `z`, keeping the tool centre out of every
/// keep-out (see [`feed_outside_keepouts_z`]).
fn feed_outside_keepouts(b: &mut PathBuilder, to: (f64, f64), z: f64, keepouts: &[KeepOut]) {
    feed_outside_keepouts_z(b, to, z, keepouts);
}

/// M68 — feed to `to` (local XY, end height `z`; height interpolated on
/// splits), the tool centre never entering a keep-out: the target is pushed
/// out, a segment that still crosses a keep-out is split around it.
fn feed_outside_keepouts_z(b: &mut PathBuilder, to: (f64, f64), z: f64, keepouts: &[KeepOut]) {
    feed_outside(b, to, z, &Boxed::new(keepouts));
}

/// [`feed_outside_keepouts_z`] with the boxes of the keep-outs at hand.
fn feed_outside(b: &mut PathBuilder, to: (f64, f64), z: f64, keepouts: &Boxed) {
    let to = keepouts.push_out(to);
    let Some(from) = b.last_local() else {
        b.feed_local(DVec3::new(to.0, to.1, z));
        return;
    };
    keepouts.way_around(from, DVec3::new(to.0, to.1, z), &mut |p| b.feed_local(p));
}

/// M65 — helix about `(cx, cy)` with radius `rh` from `z_from` down to `z_to`
/// (slope ≤ [`super::links::RAMP_SLOPE`], whole turns), starting and ending at
/// angle 0; finishes with one flat turn so the helix wedge is cut away.
fn helix_down_about(b: &mut PathBuilder, cx: f64, cy: f64, rh: f64, z_from: f64, z_to: f64) {
    b.begin_entry();
    b.begin_circle(rh);
    helix_down_about_inner(b, cx, cy, rh, z_from, z_to);
    b.end_circle();
    b.end_entry();
}

fn helix_down_about_inner(b: &mut PathBuilder, cx: f64, cy: f64, rh: f64, z_from: f64, z_to: f64) {
    let drop = (z_from - z_to).max(0.0);
    let circ = 2.0 * PI * rh;
    let turns = (drop / b.slope_or(super::links::RAMP_SLOPE) / circ).ceil().max(1.0);
    let per_turn = super::circle_steps(rh, 2.0 * PI, 24);
    let steps = (turns as usize) * per_turn;
    for i in 1..=steps {
        let t = i as f64 / steps as f64;
        let ang = 2.0 * PI * turns * t;
        b.feed_local(DVec3::new(
            cx + rh * ang.cos(),
            cy + rh * ang.sin(),
            z_from - drop * t,
        ));
    }
    for i in 1..=per_turn {
        let ang = 2.0 * PI * i as f64 / per_turn as f64;
        b.feed_local(DVec3::new(cx + rh * ang.cos(), cy + rh * ang.sin(), z_to));
    }
}

/// M65 — every point of the circle lies inside the machining region.
fn helix_circle_in_region(cx: f64, cy: f64, rh: f64, region: &[(f64, f64)]) -> bool {
    (0..24).all(|i| {
        let ang = 2.0 * PI * i as f64 / 24.0;
        super::region::point_in_poly(cx + rh * ang.cos(), cy + rh * ang.sin(), region)
    })
}

/// M65 — the tool disk (centre `x, y`, radius `r`) lies completely outside
/// the stock silhouette `poly` (no material under it → straight descent).
/// Radius of the tool disk that must be clear of the stock to descend beside
/// it: tool radius + safety distance (tool edge → stock).
pub(crate) fn outside_entry_radius(job: &ToolpathJobSpec) -> f64 {
    tool_radius(job) + job.entry.outside_clearance_mm(job.tool.diameter)
}

/// Point on the boundary of `poly` nearest to (x, y).
fn nearest_on_poly(x: f64, y: f64, poly: &[(f64, f64)]) -> (f64, f64) {
    let n = poly.len();
    let mut best = (f64::MAX, poly[0]);
    for i in 0..n {
        let (a, c) = (poly[i], poly[(i + 1) % n]);
        let (dx, dy) = (c.0 - a.0, c.1 - a.1);
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 1e-18 { (((x - a.0) * dx + (y - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
        let q = (a.0 + t * dx, a.1 + t * dy);
        let d = (q.0 - x).plane_len(q.1 - y);
        if d < best.0 {
            best = (d, q);
        }
    }
    best.1
}

fn disk_outside_poly(x: f64, y: f64, r: f64, poly: &[(f64, f64)]) -> bool {
    !super::region::point_in_poly(x, y, poly)
        && super::poly_offset::dist_point_to_poly_boundary(x, y, poly) > r + 0.05
}

/// Whether the trochoid loop (entry at angle 0, `n_arc` chords of radius `loop_r`
/// about `(x, y)`) touches a keep-out. Checking only the loop centre lets the
/// loop itself run into the keep-out (tool centre path), which the central
/// keep-out validation then rejects.
fn trochoid_loop_hits_keepout(
    x: f64,
    y: f64,
    loop_r: f64,
    n_arc: usize,
    keepouts: &[KeepOut],
) -> bool {
    if keepouts.is_empty() {
        return false;
    }
    let pt = |i: usize| {
        let ang = 2.0 * PI * (i as f64) / (n_arc as f64);
        (x + loop_r * ang.cos(), y + loop_r * ang.sin())
    };
    (0..n_arc).any(|i| {
        let (a, c) = (pt(i), pt(i + 1));
        inside_keepout(a.0, a.1, keepouts) || segment_hits_keepout(a, c, keepouts).is_some()
    })
}

/// Stock clearing: zigzag from stock top down to feature plane (z=0).
///
/// - `feature_bound_region`: XY = feature silhouette (+ lead), same family as FaceMilling.
/// - otherwise: XY = full stock silhouette (general stock clear).
pub(crate) fn stock_clear_zigzag(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
) -> Result<(), ToolpathGenError> {
    let region = if job.feature_bound_region {
        face_region_polygon(job, &b.frame)
    } else {
        stock_region_polygon(job, &b.frame).unwrap_or_else(|| face_region_polygon(job, &b.frame))
    };
    let (x0, x1, y0, y1) = if job.feature_bound_region {
        face_xy_tool_center_bounds(job, &b.frame)
    } else {
        stock_xy_tool_center_bounds(job, &b.frame)
            .unwrap_or_else(|| polygon_scan_or_face(job, &b.frame, &region))
    };
    let so = stepover(job);
    let z_top = stock_overhang_local(job, &b.frame);
    // Finishing allowance: the last layer stays this far above the plane.
    let z_final = job.floor_allowance.max(0.0);
    // Optional finishing layers on the floor (no walls here: with obstacles
    // the clearing runs through the adaptive core).
    let z_rough = z_final + job.finish.floor_total().min((z_top - z_final).max(0.0));
    let finish_step = job.finish.floor_step.max(0.01);
    if z_top < z_final + 0.2 {
        let retract = retract_z(job);
        let dx = ((x1 - x0).abs() * 0.05).max(0.2);
        b.rapid_local(DVec3::new(0.0, 0.0, retract));
        b.rapid_local(DVec3::new(0.0, 0.0, 0.2));
        b.feed_local(DVec3::new(0.0, 0.0, 0.0));
        b.feed_local(DVec3::new(dx, 0.0, 0.0));
        b.rapid_local(DVec3::new(0.0, 0.0, retract));
        return Ok(());
    }
    let retract = retract_z_with_stock(job, z_top);
    let approach_z = z_top + 0.2;
    let sd = stepdown(job).max(0.2);
    let keepouts = keepouts_xy(job, b);
    // First row of a layer: over the stock edge the tool takes the stepover,
    // not more (centre R − stepover outside the stock). Rows in between lie
    // in air; a region ending inside the stock keeps its first row.
    let r = tool_radius(job);
    let y_first = match stock_xy_tool_center_bounds(job, &b.frame) {
        Some((_, _, sy0, _)) if job.feature_bound_region => (sy0 - r + so.clamp(0.05, r)).max(y0),
        Some((_, _, sy0, _)) => sy0 - r + so.clamp(0.05, r),
        None => y0,
    };
    if x1 <= x0 || y1 <= y0 || region.len() < 3 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    b.rapid_local(DVec3::new(x0, y0, retract));
    let mut z = z_top;
    let mut any_feed = false;
    let mut last_xy = (x0, y0);
    loop {
        let z_prev = z;
        z = if z > z_rough + 1e-6 { next_layer(z, sd, z_rough) } else { next_layer(z, finish_step, z_final) };
        let mut y = y_first;
        let mut left_to_right = true;
        let mut layer_started = false;
        let mut row_end: Option<(f64, f64)> = None;
        while y <= y1 + 1e-9 {
            let (xa, xb) = if left_to_right { (x0, x1) } else { (x1, x0) };
            // Rows below the stock edge are clipped like the edge row.
            let y_in = y.max(y0 + 1e-6);
            let segs = clip_hline_to_region_and_keepouts(xa, xb, y_in, &region, &keepouts);
            for (sx, ex) in segs {
                // A sliver without length cuts nothing the neighbouring rows
                // do not, and could only be entered straight down.
                if (ex - sx).abs() < 0.05 {
                    continue;
                }
                // M36: short step-over to the next row at layer height — no new entry.
                if row_link_ok(row_end, (sx, y_in), so, &region, &keepouts) {
                    b.feed_local(DVec3::new(sx, y, z));
                    b.feed_local(DVec3::new(ex, y, z));
                    last_xy = (ex, y);
                    row_end = Some((ex, y_in));
                    any_feed = true;
                    continue;
                }
                // M36: straight down only to the previous layer (cleared on this
                // same row) / stock top, then ramp the stepdown along the row.
                let z_from = (z_prev + super::links::ENTRY_CLEARANCE_MM)
                    .min(approach_z)
                    .max(z);
                if !row_enter_from_outside(job, b, sx, ex, y, z, retract, &keepouts) {
                    b.rapid_clear_xy(sx, y, retract);
                    b.rapid_local(DVec3::new(sx, y, approach_z.max(z_from)));
                    b.feed_local(DVec3::new(sx, y, z_from));
                    row_ramp_entry(b, sx, ex, y, z_from, z);
                }
                b.feed_local(DVec3::new(ex, y, z));
                last_xy = (ex, y);
                row_end = Some((ex, y_in));
                layer_started = true;
                any_feed = true;
            }
            let _ = layer_started;
            left_to_right = !left_to_right;
            if y >= y1 - 1e-9 {
                break;
            }
            y = (y + so).min(y1);
        }
        if (z - z_final).abs() < 1e-9 {
            break;
        }
    }
    if !any_feed {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    b.rapid_local(DVec3::new(last_xy.0, last_xy.1, retract));
    Ok(())
}

fn polygon_scan_or_face(
    job: &ToolpathJobSpec,
    frame: &super::CutFrame,
    region: &[(f64, f64)],
) -> (f64, f64, f64, f64) {
    if let Some(b) = super::region::polygon_aabb(region) {
        return b;
    }
    face_xy_tool_center_bounds(job, frame)
}

/// Phase 14.32.2 — pocket clear strategy selection (not aspect-forced from outside).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PocketPathMode {
    /// Legacy: nearly-square pockets may use spiral inside zigzag.
    #[default]
    Auto,
    /// Zigzag only — never dispatch to spiral via aspect ratio.
    ZigzagOnly,
    /// Spiral only — never fall back to zigzag via aspect; fail if invalid.
    SpiralOnly,
}

/// True when pocket extents are nearly circular (Auto mode only).
fn pocket_is_circular(job: &ToolpathJobSpec) -> bool {
    let a = job.feature.primary.max(0.0);
    let b = job.feature.secondary.max(0.0);
    if a < 1.0 || b < 1.0 {
        return false;
    }
    let ratio = a.max(b) / a.min(b);
    ratio < 1.15
}

/// Archimedes spiral pocket clear.
pub(crate) fn pocket_spiral(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
) -> Result<(), ToolpathGenError> {
    let r_tool = tool_radius(job);
    let wall_stock = pocket_wall_stock(job);
    let r_outer = (job.feature.primary.min(job.feature.secondary) * 0.5 - r_tool - wall_stock)
        .max(r_tool * 0.5);
    let so = stepover(job).max(0.5);
    let sd = stepdown(job);
    let (z_top, z_final) = floor_origin_axial_range(job, b);
    let retract = floor_origin_retract(job, b);
    if cut_depth(job) < 1e-6 || center_blocked_by_island(job, b) {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    let turns = (r_outer / so).ceil().max(1.0);
    let steps = super::circle_steps(r_outer, turns * 2.0 * PI, 24);
    let kos = keepouts_xy(job, b).iter().map(|k| grow_keepout(k, pocket_wall_stock(job))).collect();
    let mut linker = PocketLinker::new(job, retract, z_top, kos);
    // M36: entry helix around the centre stays inside the spiral's own area.
    // M81: at least the tool's minimum helix Ø where the region allows it.
    let min_hr = crate::cam::entry_calc::min_helix_path_r(&job.tool);
    let hr = (r_outer * 0.5).min(so);
    linker.allow_entry_helix(if hr < min_hr && min_hr <= 0.9 * r_outer { min_hr } else { hr });
    for z in pocket_layers(job, z_top, z_final, sd) {
        linker.begin_layer(z);
        // Layer start at the centre: proven feed link or controlled retract.
        linker.move_to_cut_start(b, job, 0.0, 0.0);
        for i in 1..=steps {
            let t = i as f64 / steps as f64;
            let rad = r_outer * t;
            let ang = turns * 2.0 * PI * t;
            linker.cut_to(b, rad * ang.cos(), rad * ang.sin());
        }
        // Finish ring at outer radius.
        let ring = super::circle_steps(r_outer, 2.0 * PI, 24);
        for i in 0..=ring {
            let ang = 2.0 * PI * (i as f64) / (ring as f64);
            linker.cut_to(b, r_outer * ang.cos(), r_outer * ang.sin());
        }
    }
    linker.retract_out(b, job);
    Ok(())
}

/// Phase 14.32.3 — geometry-adaptive spiral via successive inward offsets of the
/// real outer contour (not Archimedes about feature centre). Falls back to
/// [`pocket_spiral`] when no usable polyline rings exist.
///
/// Korrektur 2: same-Z ring linking without full Safe-Z retract between rings;
/// full retract only on Z-layer change or blocked keepout gap. Uses
/// [`offset_closed_xy_inward_multi`] (no keep-out raw fallback).
pub(crate) fn pocket_spiral_adaptive(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
) -> Result<(), ToolpathGenError> {
    if job.feature.boundary_polyline.len() < 3 && !explicit_pocket_rect_allowed(job) {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    let r_tool = tool_radius(job);
    let wall_stock = pocket_wall_stock(job);
    let inset0 = r_tool + wall_stock;
    let so = stepover(job).max(0.5);
    let sd = stepdown(job);
    let (z_top, z_final) = floor_origin_axial_range(job, b);
    let retract = floor_origin_retract(job, b);
    if cut_depth(job) < 1e-6 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    // Islands block only the layers below their top (accepted 2026-12-04);
    // the clearing keeps the wall allowance off them.
    let kh = pocket_clearing_keepouts(job, b);
    let keepouts: Vec<KeepOut> = kh.iter().map(|(k, _)| k.clone()).collect();

    let local: Vec<(f64, f64)> = if job.feature.boundary_polyline.len() >= 3 {
        job.feature
            .boundary_polyline
            .iter()
            .map(|p| {
                let d = *p - b.frame.origin;
                (d.dot(b.frame.x), d.dot(b.frame.y))
            })
            .collect()
    } else {
        let (hx, hy) = half_extents(job, &b.frame);
        vec![(hx, -hy), (hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)]
    };

    let (ox0, ox1, oy0, oy1) = poly_xy_bounds(&local);
    let outer_area = polygon::signed_area(&local).abs();
    if !ox0.is_finite() || outer_area < 1e-3 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    let half_min = ((ox1 - ox0).min(oy1 - oy0) * 0.5).max(0.0);
    let inset_limit = (half_min - r_tool * 0.25).max(inset0);

    let mut levels: Vec<Vec<Ring>> = Vec::new();
    let mut inset = inset0;
    for k in 0..48 {
        if inset > inset_limit + 1e-9 {
            break;
        }
        let mut rings = if k == 0 {
            pocket_parts(&local, inset, r_tool)
        } else {
            offset_closed_xy_inward_multi(&local, -inset)
        };
        if rings.iter().flatten().any(|(x, y)| !x.is_finite() || !y.is_finite()) {
            return Err(ToolpathGenError::InvalidGeometry);
        }
        rings.retain(|r| {
            let area = polygon_abs_area(r);
            r.len() >= 4 && area >= 1e-3 && area <= outer_area * 1.001 && ring_inside_bounds(r, ox0, ox1, oy0, oy1, 1e-3)
        });
        if rings.is_empty() {
            break;
        }
        levels.push(rings);
        inset += so;
    }
    // A side lobe the ring around it clears already needs no rings.
    let mut chains = ring_chains(&levels, &|r| r_tool <= so || !offset_closed_xy_inward_multi(r, so - r_tool).is_empty());
    // No silent Archimedes claim as adaptive spiral — fail closed to Archimedes only
    // as documented fallback when rings cannot be built.
    if chains.is_empty() {
        return pocket_spiral(job, b);
    }
    // The part with the most rings as ever; every other part of the pocket,
    // and every lobe behind a neck, only where the tool gets in for sure.
    let main = chains.remove(0);
    let run = SpiralRun { retract, z_top, z_final, sd, so, kh, keepouts };
    let (mut any, _, mut rest_pieces) = run.chain(job, b, &main, false);
    for part in &chains {
        let (fed, _, rest) = run.chain(job, b, part, true);
        any |= fed;
        // Not a part an island fills.
        let open = part.rings[0].iter().any(|&(x, y)| !inside_keepout(x, y, &run.keepouts));
        rest_pieces += rest + usize::from(!fed && open);
    }
    if !any {
        return pocket_spiral(job, b);
    }
    if rest_pieces > 0 {
        b.notes.push(t!("toolpath_gen.rest_pieces_skipped", n = rest_pieces));
    }
    Ok(())
}

/// The parts of a pocket for tool centres `inset` off its outline, largest
/// first: a neck narrower than the tool splits it. A part that clears
/// nothing the larger ones leave is none. Rings closed, turning as `local`.
fn pocket_parts(local: &[(f64, f64)], inset: f64, r_tool: f64) -> Vec<Ring> {
    let cw = polygon::signed_area(local) < 0.0;
    CamRegion::from_outlines(offset_closed_xy_inward_multi(local, -inset), RegionOrigin::Pocket)
        .parts_reaching(&[oriented(local.to_vec(), true)], r_tool)
        .parts
        .into_iter()
        .map(|p| {
            let mut ring = p.outer;
            if cw {
                ring.reverse();
            }
            ring.push(ring[0]);
            ring
        })
        .collect()
}

/// Rings inside one another, outermost first, and the lobes beside them
/// where the pocket splits.
struct RingChain {
    rings: Vec<Ring>,
    sides: Vec<RingChain>,
}

/// The rings of successive insets as chains, one per ring of the first
/// level, the one with the most rings (then the largest) first. A chain goes
/// on with the lobe that has the most rings; the others are its `sides`
/// when they are `wanted`.
fn ring_chains(levels: &[Vec<Ring>], wanted: &dyn Fn(&Ring) -> bool) -> Vec<RingChain> {
    fn build(levels: &[Vec<Ring>], ring: &Ring, wanted: &dyn Fn(&Ring) -> bool) -> RingChain {
        let mut out = RingChain { rings: vec![ring.clone()], sides: Vec::new() };
        if let Some((next, rest)) = levels.split_first() {
            let inner = next.iter().filter(|r| r.first().is_some_and(|q| super::region::point_in_poly(q.0, q.1, ring)));
            let mut lobes: Vec<RingChain> = inner.map(|r| build(rest, r, wanted)).collect();
            sort_chains(&mut lobes);
            let mut lobes = lobes.into_iter();
            if let Some(main) = lobes.next() {
                out.rings.extend(main.rings);
                out.sides.extend(main.sides);
            }
            out.sides.extend(lobes.filter(|c| wanted(&c.rings[0])));
        }
        out
    }
    fn sort_chains(c: &mut [RingChain]) {
        c.sort_by(|a, b| {
            b.rings.len().cmp(&a.rings.len()).then(polygon_abs_area(&b.rings[0]).total_cmp(&polygon_abs_area(&a.rings[0])))
        });
    }
    let Some((first, rest)) = levels.split_first() else { return Vec::new() };
    let mut out: Vec<RingChain> = first.iter().map(|r| build(rest, r, wanted)).collect();
    sort_chains(&mut out);
    out
}

/// Whether a ramp or helix along the closed ring `pts` gets one stepdown deep
/// for sure: the helix Ø of the tool, and the length the entry guard asks for
/// ([`MAX_ENTRY_SLOPE`]).
fn ring_has_entry_room(job: &ToolpathJobSpec, pts: &[(f64, f64)]) -> bool {
    let (x0, x1, y0, y1) = poly_xy_bounds(pts);
    let (w, h) = (x1 - x0, y1 - y0);
    let room = w.min(h).max(0.5 * w.max(h));
    room >= min_entry_run(job) && room >= 1.02 * 2.0 * crate::cam::entry_calc::min_helix_path_r(&job.tool)
}

/// Shortest straight run on which a ramp gets one stepdown deep for sure [mm].
fn min_entry_run(job: &ToolpathJobSpec) -> f64 {
    (1.1 * stepdown(job) / crate::cam::engagement_guard::MAX_ENTRY_SLOPE).max(tool_radius(job))
}

/// What the chains of one spiral pocket have in common.
struct SpiralRun {
    retract: f64,
    z_top: f64,
    z_final: f64,
    sd: f64,
    so: f64,
    kh: Vec<(KeepOut, f64)>,
    keepouts: Vec<KeepOut>,
}

impl SpiralRun {
    /// Clears one chain of rings, its side lobes before it: their material is
    /// gone when the common rings around them come. `strict`: only entries that
    /// fit for sure (a further part must not cost the pocket its path); a lobe
    /// without one is cut sideways from the ring around it, layer by layer.
    /// Returns whether anything was cut, the rings of the lobes that were not,
    /// and the pieces left as rest material.
    fn chain(&self, job: &ToolpathJobSpec, b: &mut PathBuilder, chain: &RingChain, strict: bool) -> (bool, Vec<Vec<Ring>>, usize) {
        let Self { retract, z_top, z_final, sd, so, .. } = *self;
        let (kh, keepouts, rings) = (&self.kh, &self.keepouts, &chain.rings);
        let mut lobes: Vec<Vec<Ring>> = Vec::new();
        let mut lobe_rest = 0usize;
        for side in &chain.sides {
            let (fed, open, rest) = self.chain(job, b, side, true);
            lobe_rest += rest;
            if !fed {
                lobes.push(side.rings.clone());
            }
            lobes.extend(open);
        }
        let mut lobe_left = vec![false; lobes.len()];

        // Rotate each ring so its start is near previous end (minimise link length).
        // Moves between cuts go through [`PocketLinker`]: proven feed link through
        // already-cleared space, else controlled retract out of the stock.
        let mut linker = PocketLinker::new(job, retract, z_top, keepouts.clone());
        let mut last_xy = (0.0_f64, 0.0_f64);
        let mut any = false;
        let mut rest_pieces = 0usize;

        for z in pocket_layers(job, z_top, z_final, sd) {
            linker.begin_layer(z);
            let mut layer_fed = false;
            let keepouts = pocket_layer_keepouts(job, kh, z);
            linker.set_keepouts(keepouts.clone());
            let mut deferred: Vec<Vec<(f64, f64)>> = Vec::new();
            let mut sideways: Vec<(Option<usize>, Vec<(f64, f64)>)> = Vec::new();

            // Inside out (accepted 2026-12-04): the layer starts on the innermost
            // ring and works outward, each ring at the stepover — a full slot
            // only on that first ring, the wall last (Sandvik / Harvey). Rings
            // counter-clockwise: material outside = right of the way = climb
            // with M3. Only when the innermost ring is free of keep-outs and long
            // enough for the ramp entry; else the layer runs outside in as before.
            let inside_out = rings.last().is_some_and(|inner| {
                ring_pieces(inner, &keepouts).len() == 1
                    && inner.iter().all(|&(x, y)| !inside_keepout(x, y, &keepouts))
                    && 2.0 * closed_len(inner) >= linker.ramp_need(b) - 1e-9
                    && (!strict || ring_has_entry_room(job, inner))
            });
            let order: Vec<Vec<(f64, f64)>> = if inside_out {
                rings
                    .iter()
                    .rev()
                    .map(|r| {
                        let mut r = r.clone();
                        if polygon::signed_area(&r) < 0.0 {
                            r.reverse();
                        }
                        r
                    })
                    .collect()
            } else {
                rings.clone()
            };

            for ring_src in order.iter() {
                let mut ring = rotate_ring_near(ring_src, last_xy);
                // Drop closing duplicate for traversal; re-close by returning to start.
                if ring.len() >= 2 {
                    let a = ring[0];
                    let b0 = *ring.last().unwrap();
                    if (a.0 - b0.0).plane_len(a.1 - b0.1) < 1e-9 {
                        ring.pop();
                    }
                }
                let Some(&(sx, sy)) = ring
                    .iter()
                    .find(|(x, y)| !inside_keepout(*x, *y, &keepouts))
                else {
                    continue;
                };
                // Align start to first free point.
                if let Some(idx) = ring
                    .iter()
                    .position(|&(x, y)| (x - sx).plane_len(y - sy) < 1e-12)
                {
                    ring.rotate_left(idx);
                }

                // The ring's free pieces between the keep-outs (the first starts
                // at the ring start).
                let pieces = ring_pieces(&ring, &keepouts);
                for (pi, piece) in pieces.iter().enumerate() {
                    let (sx, sy) = piece[0];
                    // Adjacent ring / next layer at (nearly) the same XY: a genuine
                    // cutting move (the material in between belongs to this layer).
                    // Everything else is a link.
                    let near_cut = pi == 0
                        && any
                        && b.last_local().is_some_and(|p| {
                            (p.x - sx).plane_len(p.y - sy) <= so * 2.5
                                && p.z >= z - 1e-9
                                && p.z <= z + sd + 1e-9
                        })
                        && segment_hits_keepout(last_xy, (sx, sy), &keepouts).is_none()
                        && !inside_keepout(sx, sy, &keepouts);
                    // M36: enter the layer by ramping along the piece (the first:
                    // the ring's free prefix, around the ring when it is whole).
                    let ramp_path: Vec<(f64, f64)> = if pi == 0 {
                        // A whole ring free of keep-outs: as many laps as the
                        // depth needs at the ramp slope (a helical ramp along the
                        // ring, at most 20; accepted 2026-12-05); else two.
                        let laps = if pieces.len() == 1 {
                            let per = closed_len(&ring).max(1e-6);
                            ((linker.ramp_need(b) / per).ceil() as usize + 1).clamp(2, 20)
                        } else {
                            2
                        };
                        let mut prefix: Vec<(f64, f64)> = Vec::new();
                        for &(x, y) in ring.iter().cycle().take(ring.len() * laps + 1) {
                            if inside_keepout(x, y, &keepouts)
                                || prefix
                                    .last()
                                    .is_some_and(|&l| segment_hits_keepout(l, (x, y), &keepouts).is_some())
                            {
                                break;
                            }
                            prefix.push((x, y));
                        }
                        prefix
                    } else {
                        piece.clone()
                    };
                    // Too short for a ramp along it or back and forth on its first
                    // segment (between two islands' keep-outs): cut at
                    // the end of the layer, entered sideways from its cleared area
                    // (accepted 2026-12-04).
                    let first_seg = piece.get(1).map_or(0.0, |q| (q.0 - sx).plane_len(q.1 - sy));
                    if !near_cut
                        && polyline_len(&ramp_path) < linker.ramp_need(b) - 1e-9
                        && first_seg < linker.min_ramp_pass() - 1e-9
                    {
                        deferred.push(piece.clone());
                        continue;
                    }
                    let at_layer = near_cut && b.last_local().is_some_and(|p| (p.z - z).abs() < 1e-9);
                    if strict && !at_layer && !(pieces.len() == 1 && ring_has_entry_room(job, &ring)) {
                        sideways.push((None, piece.clone()));
                        continue;
                    }
                    layer_fed = true;
                    if near_cut {
                        let p = b.last_local().unwrap_or(DVec3::new(sx, sy, z));
                        if (p.z - z).abs() < 1e-9 {
                            linker.cut_to(b, sx, sy);
                        } else {
                            // M36: next layer at (nearly) the same XY — move over at the
                            // cleared previous level, then ramp into the new layer.
                            b.push_local_role(DVec3::new(sx, sy, p.z), MotionType::Feed, MoveRole::Link);
                            linker.enter_layer_here(b, p.z);
                        }
                    } else {
                        linker.move_to_cut_start(b, job, sx, sy);
                    }
                    linker.ramp_along_pending(b, &ramp_path);
                    for &(x, y) in piece.iter().skip(1) {
                        linker.cut_to(b, x, y);
                    }
                    last_xy = *piece.last().unwrap_or(&(sx, sy));
                    any = true;
                }
            }
            // Short pieces: sideways from this layer's cuts (radial engagement ≤
            // stepover), else they stay as rest material.
            for piece in deferred.drain(..) {
                let fwd = linker.side_entry_point(piece[0].0, piece[0].1, so).map(|p| (p, false));
                let end = *piece.last().unwrap_or(&piece[0]);
                let Some((p, rev)) = fwd.or_else(|| linker.side_entry_point(end.0, end.1, so).map(|p| (p, true))) else {
                    rest_pieces += 1;
                    continue;
                };
                let pts: Vec<(f64, f64)> = if rev { piece.iter().rev().copied().collect() } else { piece };
                linker.enter_sideways(b, job, p, pts[0].0, pts[0].1);
                for &(x, y) in pts.iter().skip(1) {
                    linker.cut_to(b, x, y);
                }
                last_xy = *pts.last().unwrap_or(&pts[0]);
                any = true;
                layer_fed = true;
            }
            if !layer_fed && strict {
                // Nothing cut here: the layers below have no way in either.
                break;
            }
            // Lobes and pieces without an entry of their own: sideways, from the
            // ring around them inwards, as long as one is in reach.
            for (k, lobe) in lobes.iter().enumerate() {
                for ring in lobe {
                    let mut ring = oriented(ring.clone(), true);
                    let Some(free) = ring.iter().position(|&(x, y)| !inside_keepout(x, y, &keepouts)) else { continue };
                    ring.rotate_left(free);
                    sideways.extend(ring_pieces(&ring, &keepouts).into_iter().map(|p| (Some(k), p)));
                }
            }
            loop {
                let before = sideways.len();
                sideways.retain(|(_, piece)| {
                    let reach = so + SIDE_ENTRY_TOL_MM;
                    let Some((at, p)) = (0..piece.len()).find_map(|i| linker.side_entry_point(piece[i].0, piece[i].1, reach).map(|p| (i, p))) else {
                        return true;
                    };
                    let pts = piece_from(piece, at);
                    linker.enter_sideways(b, job, p, pts[0].0, pts[0].1);
                    for &(x, y) in pts.iter().skip(1) {
                        linker.cut_to(b, x, y);
                    }
                    last_xy = pts[pts.len() - 1];
                    false
                });
                if sideways.is_empty() || sideways.len() == before {
                    break;
                }
            }
            for (lobe, _) in &sideways {
                match lobe {
                    Some(k) => lobe_left[*k] = true,
                    None => rest_pieces += 1,
                }
            }
        }
        if !any {
            return (false, lobes, 0);
        }
        linker.retract_out(b, job);
        (true, Vec::new(), rest_pieces + lobe_rest + lobe_left.iter().filter(|&&l| l).count())
    }
}

/// A lobe's ring lies one stepover off the ring around it, up to the
/// rounding of the polygon offsets [mm].
const SIDE_ENTRY_TOL_MM: f64 = 0.01;

/// All of `piece` cut from its point `at` on: round a closed one, else on to
/// its end and back over the whole of it.
fn piece_from(piece: &[(f64, f64)], at: usize) -> Vec<(f64, f64)> {
    let n = piece.len();
    if at == 0 || n < 2 {
        return piece.to_vec();
    }
    if piece[0] == piece[n - 1] {
        return piece[at..].iter().chain(&piece[1..=at]).copied().collect();
    }
    if at == n - 1 {
        return piece.iter().rev().copied().collect();
    }
    piece[at..].iter().chain(piece[..n - 1].iter().rev()).copied().collect()
}

/// Free pieces of a closed ring between keep-outs (ring start first, as the
/// ring is traversed); the ring is closed back to its start when that way is
/// free.
fn ring_pieces(ring: &[(f64, f64)], keepouts: &[KeepOut]) -> Vec<Vec<(f64, f64)>> {
    let Some(&start) = ring.first() else {
        return Vec::new();
    };
    let mut out = vec![vec![start]];
    let mut cutting = true;
    let mut last = start;
    for &(x, y) in ring.iter().skip(1) {
        if inside_keepout(x, y, keepouts) {
            cutting = false;
            continue;
        }
        if cutting && segment_hits_keepout(last, (x, y), keepouts).is_some() {
            cutting = false;
        }
        if cutting {
            if let Some(p) = out.last_mut() {
                p.push((x, y));
            }
        } else {
            out.push(vec![(x, y)]);
            cutting = true;
        }
        last = (x, y);
    }
    if cutting
        && (last.0 - start.0).plane_len(last.1 - start.1) > 1e-6
        && segment_hits_keepout(last, start, keepouts).is_none()
        && !inside_keepout(start.0, start.1, keepouts)
    {
        if let Some(p) = out.last_mut() {
            p.push(start);
        }
    }
    out
}

/// Length of a closed ring [mm] (closing edge included).
fn closed_len(ring: &[(f64, f64)]) -> f64 {
    let n = ring.len();
    (0..n)
        .map(|i| {
            let (a, c) = (ring[i], ring[(i + 1) % n]);
            (c.0 - a.0).plane_len(c.1 - a.1)
        })
        .sum()
}

fn polyline_len(pts: &[(f64, f64)]) -> f64 {
    pts.windows(2).map(|w| (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1)).sum()
}

/// Rotate closed ring so its first vertex is nearest to `near`.
fn rotate_ring_near(ring: &[(f64, f64)], near: (f64, f64)) -> Vec<(f64, f64)> {
    if ring.is_empty() {
        return Vec::new();
    }
    let mut best_i = 0usize;
    let mut best_d = f64::INFINITY;
    for (i, &(x, y)) in ring.iter().enumerate() {
        let d = (x - near.0).plane_len(y - near.1);
        if d < best_d {
            best_d = d;
            best_i = i;
        }
    }
    let mut out = ring.to_vec();
    out.rotate_left(best_i);
    out
}

fn polygon_abs_area(pts: &[(f64, f64)]) -> f64 {
    polygon::signed_area(pts).abs()
}

fn poly_xy_bounds(pts: &[(f64, f64)]) -> (f64, f64, f64, f64) {
    let mut x0 = f64::INFINITY;
    let mut x1 = f64::NEG_INFINITY;
    let mut y0 = f64::INFINITY;
    let mut y1 = f64::NEG_INFINITY;
    for &(x, y) in pts {
        x0 = x0.min(x);
        x1 = x1.max(x);
        y0 = y0.min(y);
        y1 = y1.max(y);
    }
    (x0, x1, y0, y1)
}

fn ring_inside_bounds(ring: &[(f64, f64)], x0: f64, x1: f64, y0: f64, y1: f64, eps: f64) -> bool {
    ring.iter()
        .all(|&(x, y)| x >= x0 - eps && x <= x1 + eps && y >= y0 - eps && y <= y1 + eps)
}

/// Taschenfräsen: clearing to the allowances, then the wall finishing
/// passes ([`RoughFinish::Single`]); [`RoughFinish::Rough`] leaves the wall
/// allowance to a following „Wand schlichten“; [`RoughFinish::Finish`] is
/// that one — wall passes only, no clearing.
pub(crate) fn pocket_clear(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    mode: PocketPathMode,
) -> Result<(), ToolpathGenError> {
    if job.rough_finish == RoughFinish::Finish {
        if job.finish.wall_passes == 0 || job.finish.wall_step <= 1e-6 {
            return Err(ToolpathGenError::InvalidContour(t!("toolpath_gen.wall_finish_no_passes").into()));
        }
        return pocket_wall_passes(job, b);
    }
    let from = b.points.len();
    pocket_clear_area(job, b, mode)?;
    if job.rough_finish == RoughFinish::Single && job.finish.wall_passes > 0 && job.finish.wall_step > 1e-6 {
        b.cleared = Some(b.points[from..].iter().map(|p| p.position).collect());
        pocket_wall_passes(job, b)?;
    }
    Ok(())
}

/// Taschenfräsen: the island keep-outs of the clearing with their heights —
/// the exact ones (tool radius off the island) grown by the wall allowance,
/// so an island keeps the same allowance as the walls and the wall
/// finishing passes bring it to size.
fn pocket_clearing_keepouts(job: &ToolpathJobSpec, b: &PathBuilder) -> Vec<(KeepOut, f64)> {
    let d = pocket_wall_stock(job);
    super::keepout::keepouts_xy_heights(job, b).into_iter().map(|(k, h)| (grow_keepout(&k, d), h)).collect()
}

/// `k` grown by `d` [mm] (tool-centre exclusion `d` farther off the island).
fn grow_keepout(k: &KeepOut, d: f64) -> KeepOut {
    if d <= 1e-9 {
        return k.clone();
    }
    match k {
        KeepOut::Circle { cx, cy, r } => KeepOut::Circle { cx: *cx, cy: *cy, r: r + d },
        KeepOut::Polygon { pts } => {
            let grown = offset_closed_xy_multi(pts, d)
                .into_iter()
                .max_by(|a, c| polygon_abs_area(a).total_cmp(&polygon_abs_area(c)))
                .map(|mut g| {
                    if g.len() > 1 && g.first() == g.last() {
                        g.pop();
                    }
                    g
                })
                .filter(|g| g.len() >= 3)
                .unwrap_or_else(|| pts.clone());
            KeepOut::Polygon { pts: grown }
        }
    }
}

/// Finishing ring around an island at `d` [mm] beyond its exact keep-out
/// (tool centre), clockwise: climb milling with the material inside. Open
/// (first point not repeated).
fn island_ring(k: &KeepOut, d: f64, chord: f64) -> Vec<(f64, f64)> {
    let mut ring = match k {
        KeepOut::Circle { cx, cy, r } => {
            let rc = r + d;
            let n = ((std::f64::consts::TAU * rc / chord.max(0.2)).ceil() as usize)
                .clamp(24, 720)
                .max(super::circle_steps(rc, std::f64::consts::TAU, 24));
            (0..n)
                .map(|i| {
                    let a = -std::f64::consts::TAU * i as f64 / n as f64;
                    (cx + rc * a.cos(), cy + rc * a.sin())
                })
                .collect()
        }
        KeepOut::Polygon { pts } => {
            let Some(g) = offset_closed_xy_multi(pts, d)
                .into_iter()
                .filter(|g| g.len() >= 3)
                .max_by(|a, c| polygon_abs_area(a).total_cmp(&polygon_abs_area(c)))
            else {
                return Vec::new();
            };
            let mut g = densify_closed(&g, chord.max(0.2));
            g.pop();
            g
        }
    };
    if ring.len() >= 3 && polygon::signed_area(&ring) > 0.0 {
        ring.reverse();
    }
    ring
}

/// Wall allowance the pocket clearing leaves [mm]: the wall finishing
/// passes' total (done in the same operation, or by „Wand schlichten“).
fn pocket_wall_stock(job: &ToolpathJobSpec) -> f64 {
    match job.rough_finish {
        RoughFinish::Rough | RoughFinish::Single => job.finish.wall_total(),
        RoughFinish::Finish => 0.0,
    }
}

/// Clearing layers of a pocket (local Z, floor at `z_final`): down to the
/// floor allowance in steps of `sd` (the last one shorter, as before), then
/// the floor finishing passes of `job.finish` (each at most `sd`). Without
/// floor passes these are exactly the former layers.
pub(crate) fn pocket_layers(job: &ToolpathJobSpec, z_top: f64, z_final: f64, sd: f64) -> Vec<f64> {
    const EPS: f64 = 1e-6;
    // A floor pass never takes more than the stepdown (never deeper than ap).
    let (passes, step) = (job.finish.floor_passes, job.finish.floor_step.max(0.0).min(sd));
    let nf = if job.rough_finish == RoughFinish::Finish || step <= EPS || passes == 0 {
        0
    } else {
        ((((z_top - z_final) / step) - 1e-9).ceil().max(0.0) as u32).min(passes)
    };
    let z_end = z_final + nf as f64 * step;
    let mut out = Vec::new();
    if z_top - z_end > EPS {
        let mut z = z_top;
        loop {
            z = next_layer(z, sd, z_end);
            out.push(z);
            if (z - z_end).abs() < 1e-9 {
                break;
            }
        }
    }
    for i in (0..nf).rev() {
        out.push(z_final + i as f64 * step);
    }
    if out.is_empty() {
        out.push(z_final);
    }
    out
}

/// Farthest the points of `run` get from its start [mm].
fn run_reach(run: &[(f64, f64)]) -> f64 {
    run.iter().map(|q| (q.0 - run[0].0).plane_len(q.1 - run[0].1)).fold(0.0, f64::max)
}

/// Wall finishing of a pocket: `job.finish.wall_passes` rings along the
/// outer wall, each `wall_step` closer, the last on the wall (tool radius
/// off it); in layers of at most the stepdown, climb milling
/// (counter-clockwise inside the pocket). A layer is entered by a ramp along
/// its first ring from the layer above (never a plunge); the next ring of
/// the layer is reached by a short radial feed. Islands get the same rings
/// around them (clockwise, the last one tool radius off the island), in the
/// layers below their top, after the outer wall. Where the
/// clearing ([`PathBuilder::cleared`]) did not get to, a run too
/// short to ramp into stays as well.
fn pocket_wall_passes(job: &ToolpathJobSpec, b: &mut PathBuilder) -> Result<(), ToolpathGenError> {
    let passes = job.finish.wall_passes;
    let step = job.finish.wall_step;
    if passes == 0 || step <= 1e-6 {
        return Ok(());
    }
    if job.feature.boundary_polyline.len() < 3 {
        return Err(ToolpathGenError::InvalidContour(t!("toolpath_gen.wall_pass_no_contour").into()));
    }
    let local: Vec<(f64, f64)> = job
        .feature
        .boundary_polyline
        .iter()
        .map(|p| {
            let d = *p - b.frame.origin;
            (d.dot(b.frame.x), d.dot(b.frame.y))
        })
        .collect();
    let r = tool_radius(job);
    // Exact keep-outs (tool radius off the island) with their heights.
    let kh = super::keepout::keepouts_xy_heights(job, b);
    // The rings of every pass, outermost (on the wall) first; a neck may
    // split them.
    let mut levels: Vec<Vec<Ring>> = Vec::new();
    for k in 0..passes {
        let inset = r + k as f64 * step;
        let mut rings = if k == 0 { pocket_parts(&local, inset, r) } else { offset_closed_xy_inward_multi(&local, -inset) };
        rings.retain(|ring| ring.len() >= 4);
        if rings.is_empty() {
            return Err(ToolpathGenError::InvalidContour(t!("toolpath_gen.tool_not_fit_wall").into()));
        }
        levels.push(rings);
    }
    // The first part as ever; a further one only where all passes fit and the
    // tool gets in for sure, as in the clearing. Lobes behind a neck run
    // before the rings they have in common with the rest.
    let mut wall_rings: Vec<(Vec<Ring>, bool)> = Vec::new();
    // Tool-centre region of the pocket: island rings stay inside it.
    let mut centre_region: Vec<Ring> = Vec::new();
    fn lobes_first(chain: RingChain, strict: bool, job: &ToolpathJobSpec, out: &mut Vec<(Vec<Ring>, bool)>) {
        for side in chain.sides {
            lobes_first(side, true, job, out);
        }
        let rings: Vec<Ring> = chain.rings.into_iter().rev().map(|r| oriented(r, true)).collect();
        if !strict || ring_has_entry_room(job, &rings[0]) {
            out.push((rings, strict));
        }
    }
    for (k, chain) in ring_chains(&levels, &|_| true).into_iter().enumerate() {
        if k > 0 && (chain.rings.len() < passes as usize || !ring_has_entry_room(job, &chain.rings[chain.rings.len() - 1])) {
            continue;
        }
        centre_region.push(chain.rings[0].clone());
        lobes_first(chain, k > 0, job, &mut wall_rings);
    }
    let (z_top, z_final) = floor_origin_axial_range(job, b);
    let retract = floor_origin_retract(job, b);
    let sd = stepdown(job);
    let z_prev = z_top + super::links::ENTRY_CLEARANCE_MM;
    let mut levels = Vec::new();
    let mut z = z_top;
    loop {
        z = next_layer(z, sd, z_final);
        levels.push(z);
        if (z - z_final).abs() < 1e-9 {
            break;
        }
    }
    let w = b.frame.local(job.wcs.origin);
    let mut near = (w.x, w.y);
    // Entry of a chain from above: down over the cleared pocket to the layer
    // above, then a ramp along the chain (never a plunge).
    // Out of the stock at feed, above it at rapid (as the pocket linker).
    let lift = |b: &mut PathBuilder| {
        if let Some(p) = b.last_local() {
            if p.z < retract - 1e-9 {
                let exit = super::links::stock_exit_local_z(job, b, p.x, p.y, retract);
                if p.z < exit - 1e-9 {
                    b.push_local_role(DVec3::new(p.x, p.y, exit), MotionType::Feed, MoveRole::Retract);
                }
                b.push_local_role(DVec3::new(p.x, p.y, retract), MotionType::Rapid, MoveRole::RapidTraverse);
            }
        }
    };
    let enter = |b: &mut PathBuilder, chain: &[(f64, f64)], z_prev: f64, z: f64| -> Result<(), ToolpathGenError> {
        let (sx, sy) = chain[0];
        lift(b);
        b.push_local_role(DVec3::new(sx, sy, retract), MotionType::Rapid, MoveRole::RapidTraverse);
        let exit = super::links::stock_exit_local_z(job, b, sx, sy, retract);
        let h0 = z_prev.max(z);
        if exit > h0 + 1e-9 && exit < retract - 1e-9 {
            b.push_local_role(DVec3::new(sx, sy, exit), MotionType::Rapid, MoveRole::Approach);
        }
        b.push_local_role(DVec3::new(sx, sy, h0), MotionType::Feed, MoveRole::Plunge);
        if !ramp_into_chain(b, chain, z_prev, z) {
            return Err(ToolpathGenError::InvalidContour(t!("toolpath_gen.wall_pass_no_length").into()));
        }
        Ok(())
    };
    // The outer wall in every layer, then each island in the layers below
    // its top (as the clearing: plus the floor allowance).
    let allow = job.floor_allowance.max(0.0);
    let chord = (stepover(job) * 0.5).max(0.5);
    let mut groups: Vec<(Vec<Ring>, Option<f64>, bool)> = wall_rings.into_iter().map(|(rings, strict)| (rings, None, strict)).collect();
    for (ko, h) in &kh {
        let island: Vec<Vec<(f64, f64)>> = (1..=passes)
            .map(|k| island_ring(ko, (passes - k) as f64 * step + ISLAND_CONTOUR_EPS_MM, chord))
            .filter(|ring| ring.len() >= 3)
            .collect();
        if !island.is_empty() {
            groups.push((island, Some(*h), false));
        }
    }
    // The cuts of the clearing; the walls lie its allowance and at most the
    // width between two rows beside them.
    let clearing: Option<Vec<(DVec3, DVec3)>> = b.cleared.take().map(|pts| {
        let pts: Vec<DVec3> = pts.into_iter().map(|p| b.frame.local(p)).collect();
        pts.windows(2).filter(|w| (w[0].z - w[1].z).abs() < 1e-6).map(|w| (w[0], w[1])).collect()
    });
    let mut left = 0usize;
    let beside = pocket_wall_stock(job) + stepover(job) + SIDE_ENTRY_TOL_MM;
    let cleared_to = |q: (f64, f64), z: f64| {
        clearing.as_ref().is_none_or(|cuts| {
            cuts.iter().any(|(a, c)| {
                let n = polygon::closest_on_segment((a.x, a.y), (c.x, c.y), q);
                a.z < z + 1e-6 && (n.0 - q.0).plane_len(n.1 - q.1) <= beside
            })
        })
    };
    let in_centre_region = |q: (f64, f64)| {
        centre_region.iter().any(|r| {
            super::region::point_in_poly(q.0, q.1, r) || super::poly_offset::dist_point_to_poly_boundary(q.0, q.1, r) <= 1e-6
        })
    };
    for (rings, top, strict) in groups {
        let is_island = top.is_some();
        // `true` while the tool stands on the current layer at the last ring.
        let mut at_layer = false;
        let mut z_prev = z_prev;
        for &z in &levels {
            if top.is_some_and(|h| z >= h + allow - 1e-6) {
                z_prev = z;
                continue;
            }
            let keepouts = pocket_layer_keepouts(job, &kh, z);
            for (k, ring) in rings.iter().enumerate() {
                let mut loop_xy = start_loop_near(ring, near);
                if loop_xy.first() != loop_xy.last() {
                    loop_xy.push(loop_xy[0]);
                }
                let n = loop_xy.len() - 1;
                let seg_ok = |i: usize| {
                    let (a, c) = (loop_xy[i], loop_xy[i + 1]);
                    !inside_keepout(a.0, a.1, &keepouts)
                        && !inside_keepout(c.0, c.1, &keepouts)
                        && segment_hits_keepout(a, c, &keepouts).is_none()
                        && (!is_island || (in_centre_region(a) && in_centre_region(c)))
                };
                if (0..n).all(seg_ok) {
                    let (sx, sy) = loop_xy[0];
                    if k > 0 && at_layer {
                        // Next ring of the layer: a short radial feed.
                        b.feed_local(DVec3::new(sx, sy, z));
                    } else if at_layer {
                        // Next layer, same wall: over the cleared pocket at the
                        // layer above, then the ramp.
                        b.feed_local(DVec3::new(sx, sy, z_prev));
                        if !ramp_into_chain(b, &loop_xy, z_prev, z) {
                            return Err(ToolpathGenError::InvalidContour(t!("toolpath_gen.wall_pass_no_length").into()));
                        }
                    } else {
                        enter(b, &loop_xy, z_prev, z)?;
                    }
                    for &(x, y) in loop_xy.iter().skip(1) {
                        b.feed_local(DVec3::new(x, y, z));
                    }
                    near = (sx, sy);
                    at_layer = true;
                    continue;
                }
                // The ring passes an island's keep-out: its free runs, each
                // entered from above.
                let Some(gap) = (0..n).find(|&i| !seg_ok(i)) else { continue };
                let mut run: Vec<(f64, f64)> = Vec::new();
                for t in 1..=n {
                    let i = (gap + t) % n;
                    if seg_ok(i) {
                        if run.is_empty() {
                            run.push(loop_xy[i]);
                        }
                        run.push(loop_xy[i + 1]);
                    }
                    let ends = !seg_ok(i) || t == n;
                    let enters = |run: &[(f64, f64)]| {
                        run_reach(run) >= min_entry_run(job) || (!strict && run.iter().all(|&q| cleared_to(q, z)))
                    };
                    if ends && run.len() >= 2 && enters(&run) {
                        enter(b, &run, z_prev, z)?;
                        for &(x, y) in run.iter().skip(1) {
                            b.feed_local(DVec3::new(x, y, z));
                        }
                        near = run[0];
                        run.clear();
                    } else if ends {
                        left += usize::from(!strict && run.len() >= 2);
                        run.clear();
                    }
                }
                at_layer = false;
            }
            z_prev = z;
        }
    }
    lift(b);
    if left > 0 {
        b.notes.push(t!("toolpath_gen.rest_pieces_skipped", n = left));
    }
    Ok(())
}

fn pocket_clear_area(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    mode: PocketPathMode,
) -> Result<(), ToolpathGenError> {
    if job.feature.boundary_polyline.len() < 3 && !explicit_pocket_rect_allowed(job) {
        // No wire and no traced user sizes: do not invent a rectangle from the AABB.
        return Err(ToolpathGenError::InvalidGeometry);
    }
    match mode {
        PocketPathMode::SpiralOnly => {
            // An open side with an entry from outside: the rows start there;
            // the spiral starts inside (helix) — not offered.
            if !outside_entries(job, b).is_empty() {
                return Err(ToolpathGenError::InvalidContour(
                    t!("toolpath_gen.open_side_zigzag").into(),
                ));
            }
            // Adaptive offset-ring spiral first; Archimedes only as fallback inside.
            return pocket_spiral_adaptive(job, b);
        }
        PocketPathMode::Auto => {
            // Korrektur 2: try geometry-adaptive offset-ring spiral whenever the
            // centre is free — including asymmetric contours. Fall back to zigzag
            // only if spiral cannot build rings (or keepouts block the centre).
            // Not with an entry from outside (rows start beside the pocket).
            if !center_blocked_by_island(job, b) && outside_entries(job, b).is_empty() {
                let before = b.points.len();
                let ok = if job.feature.boundary_polyline.len() >= 3 {
                    pocket_spiral_adaptive(job, b).is_ok()
                } else if pocket_is_circular(job) {
                    pocket_spiral(job, b).is_ok()
                } else {
                    false
                };
                if ok {
                    return Ok(());
                }
                b.points.truncate(before);
            }
        }
        PocketPathMode::ZigzagOnly => {
            // No aspect-based spiral dispatch.
        }
    }
    let r = tool_radius(job);
    let wall_stock = pocket_wall_stock(job);
    let inset = r + wall_stock;
    let so = match job.rough_finish {
        RoughFinish::Finish => stepover(job).min((job.tool.diameter * 0.25).max(0.2)),
        _ => stepover(job),
    };
    let sd = stepdown(job);
    let (z_top, z_final) = floor_origin_axial_range(job, b);
    let retract = floor_origin_retract(job, b);
    if cut_depth(job) < 1e-6 {
        return Err(ToolpathGenError::InvalidGeometry);
    }

    // Islands block only the layers below their top (accepted 2026-12-04);
    // the clearing keeps the wall allowance off them.
    let kh = pocket_clearing_keepouts(job, b);
    // The parts of the outline for the tool centre, largest first — feeds are
    // clipped to the real pocket, not its box. Sizes typed without an
    // outline: the box itself.
    let mut parts: Vec<(Ring, (f64, f64, f64, f64))> = Vec::new();
    if job.feature.boundary_polyline.len() >= 3 {
        let local: Vec<(f64, f64)> = job.feature.boundary_polyline.iter().map(|p| b.frame.local_xy(*p)).collect();
        parts = pocket_parts(&local, inset, r)
            .into_iter()
            .map(|ring| {
                let bounds = poly_xy_bounds(&ring);
                (ring, bounds)
            })
            .filter(|(_, (x0, x1, y0, y1))| *x1 > x0 + 1e-3 && *y1 > y0 + 1e-3)
            .collect();
    }
    if parts.is_empty() {
        let (hx, hy) = half_extents(job, &b.frame);
        let (x0, x1, y0, y1) = (-hx + inset, hx - inset, -hy + inset, hy - inset);
        if x1 <= x0 + 1e-6 || y1 <= y0 + 1e-6 {
            if kh.iter().any(|(k, _)| inside_keepout(0.0, 0.0, std::slice::from_ref(k))) {
                return Err(ToolpathGenError::InvalidGeometry);
            }
            b.rapid_local(DVec3::new(0.0, 0.0, retract));
            for z in pocket_layers(job, z_top, z_final, sd) {
                b.feed_local(DVec3::new(0.0, 0.0, z));
            }
            return Ok(());
        }
        // The box of an outline the tool does not fit into is not the pocket.
        if job.feature.boundary_polyline.len() >= 3 {
            return Err(ToolpathGenError::InvalidContour(t!("toolpath_gen.tool_not_fit_wall").into()));
        }
        parts.push((Ring::new(), (x0, x1, y0, y1)));
    }
    let entries = outside_entries(job, b);
    let run = RowsRun { retract, z_top, z_final, sd, so, kh, entries, parts };
    let mut any_feed = false;
    let mut rest_segments = 0usize;
    let mut outside_layers = 0usize;
    let mut too_much_left = false;
    for part in 0..run.parts.len() {
        let (fed, rest, outside, too_much) = run.part(job, b, part);
        too_much_left |= too_much;
        any_feed |= fed;
        // A further part the tool does not get into stays as rest material.
        rest_segments += if fed || part == 0 { rest } else { rest.min(1) };
        outside_layers += outside;
    }
    if !any_feed {
        b.rapid_local(DVec3::new(0.0, 0.0, retract));
        if rest_segments > 0 {
            return Err(ToolpathGenError::InvalidContour(t!("toolpath_gen.pocket_no_entry", d = format!("{:.1}", job.tool.diameter))));
        }
        return Err(ToolpathGenError::InvalidGeometry);
    }
    if too_much_left {
        return Err(ToolpathGenError::InvalidContour(t!("toolpath_gen.pocket_no_entry", d = format!("{:.1}", job.tool.diameter))));
    }
    if rest_segments > 0 {
        b.notes.push(t!("toolpath_gen.rest_pieces_skipped", n = rest_segments));
    }
    if outside_layers > 0 {
        b.notes.push(t!("toolpath_gen.outside_entry_layers", n = outside_layers));
    }
    Ok(())
}

/// The stretches of the wall line `region` (tool centres, `r` off the wall)
/// where the cuts of the layer leave a strip: more than twice the cusps
/// between two row ends on a wall across the rows. Counter-clockwise (climb),
/// each from where the wall is clean to where it is clean again. Nothing
/// through a keep-out.
fn walls_off_the_rows(region: &[(f64, f64)], r: f64, so: f64, linker: &PocketLinker, keepouts: &[KeepOut]) -> Vec<Vec<(f64, f64)>> {
    let mut pts = densify_closed(&oriented(region.to_vec(), true), (so * 0.25).max(0.1));
    pts.dedup_by(|a, b| (a.0 - b.0).plane_len(a.1 - b.1) < 1e-9);
    pts.pop();
    let n = pts.len();
    if n < 3 {
        return Vec::new();
    }
    let limit = (2.0 * (r.plane_len(0.5 * so) - r)).max(0.1 * so);
    // Material left at the wall beside point `i`, seen from the edge `a`–`c`.
    let left_at = |q: (f64, f64), a: (f64, f64), c: (f64, f64)| {
        let l = (c.0 - a.0).plane_len(c.1 - a.1);
        linker.distance_to_cuts(q.0 + r * (c.1 - a.1) / l, q.1 - r * (c.0 - a.0) / l) - r
    };
    let left: Vec<Option<f64>> = (0..n)
        .map(|i| {
            let (a, q, c) = (pts[(i + n - 1) % n], pts[i], pts[(i + 1) % n]);
            (!inside_keepout(q.0, q.1, keepouts)).then(|| left_at(q, a, q).max(left_at(q, q, c)))
        })
        .collect();
    // From the cleanest point once around.
    let Some(first) = (0..n).filter(|&i| left[i].is_some()).min_by(|&a, &b| left[a].partial_cmp(&left[b]).unwrap_or(std::cmp::Ordering::Equal)) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let mut run: Vec<(f64, f64)> = Vec::new();
    let mut strip = false;
    for k in 0..=n {
        let i = (first + k) % n;
        let q = pts[i];
        let cut_off = left[i].is_none() || run.last().is_some_and(|&l| segment_hits_keepout(l, q, keepouts).is_some());
        let clean = left[i].is_some_and(|d| d <= limit);
        if !cut_off {
            run.push(q);
            strip |= !clean;
        }
        if cut_off || clean || k == n {
            if strip && run.len() >= 2 {
                out.push(std::mem::take(&mut run));
            }
            run.clear();
            strip = false;
            if left[i].is_some() {
                run.push(q);
                strip = cut_off && !clean;
            }
        }
    }
    out
}

/// What the parts of one pocket cleared in rows have in common.
struct RowsRun {
    retract: f64,
    z_top: f64,
    z_final: f64,
    sd: f64,
    so: f64,
    kh: Vec<(KeepOut, f64)>,
    entries: Vec<LocalEntry>,
    /// Region of the tool centre (empty: the bounds) and its bounds.
    parts: Vec<(Ring, (f64, f64, f64, f64))>,
}

impl RowsRun {
    /// Clears one part of the pocket in rows. A part after the first is only
    /// entered where the ramp fits for sure. Returns whether anything was cut,
    /// the rows left as rest material and the layers entered from outside.
    fn part(&self, job: &ToolpathJobSpec, b: &mut PathBuilder, part: usize) -> (bool, usize, usize, bool) {
        let Self { retract, z_top, z_final, sd, so, .. } = *self;
        let (kh, entries) = (&self.kh, &self.entries);
        let (region, (x0, x1, y0, y1)) = &self.parts[part];
        let (x0, x1, y0, y1) = (*x0, *x1, *y0, *y1);
        let strict = part > 0;
        let keepouts: Vec<KeepOut> = kh.iter().map(|(k, _)| k.clone()).collect();
        let mut linker = PocketLinker::new(job, retract, z_top, keepouts.clone());
        let mut any_feed = false;
        let mut rest_segments = 0usize;
        // Way of all rows and runs around the islands, and of those left [mm].
        let (mut way, mut way_left) = (0.0_f64, 0.0_f64);
        let mut runs_left = false;
        // Shortest row entered from above. Where every row of the layer is
        // shorter than the guard wants, the ramp is tried all the same.
        let min_row = |linker: &PocketLinker, longest: f64| {
            if !strict {
                let safe = linker.accepted_ramp_pass();
                (if longest >= safe { safe } else { linker.min_ramp_pass() }) - 1e-9
            } else if min_entry_run(job) <= super::links::RAMP_MAX_PASS_MM {
                min_entry_run(job)
            } else {
                f64::INFINITY
            }
        };
        let mut outside_layers = 0usize;
        // Pieces a layer left: beside them the material is higher than the
        // layer above, so no way down there.
        let mut standing: Vec<Piece> = Vec::new();
        let r_tool = tool_radius(job);
        for z in pocket_layers(job, z_top, z_final, sd) {
            linker.begin_layer(z);
            let keepouts = pocket_layer_keepouts(job, kh, z);
            linker.set_keepouts(keepouts.clone());

            // Collect this layer's zigzag segments (row order, alternating direction).
            // The outermost rows lie exactly on an edge of the offset region; a
            // scan line on a polygon edge clips to nothing, which dropped the first
            // and last row (a stepover-wide band stayed at those walls). Nudge the
            // scan range inside by ROW_EDGE_EPS_MM.
            let (ry0, ry1) = if y1 - y0 > 2.0 * ROW_EDGE_EPS_MM {
                (y0 + ROW_EDGE_EPS_MM, y1 - ROW_EDGE_EPS_MM)
            } else {
                (y0, y1)
            };
            let mut segments: Vec<(f64, f64, f64)> = Vec::new(); // (y, x_start, x_end)
            let mut y = ry0;
            let mut left_to_right = true;
            while y <= ry1 + 1e-9 {
                let (xa, xb) = if left_to_right { (x0, x1) } else { (x1, x0) };
                let segs = if region.len() >= 3 {
                    clip_hline_to_region_and_keepouts(xa, xb, y, region, &keepouts)
                } else {
                    clip_hline_around_keepouts(xa, xb, y, &keepouts)
                };
                for (sx, ex) in segs {
                    segments.push((y, sx, ex));
                }
                left_to_right = !left_to_right;
                if y >= ry1 - 1e-9 {
                    break;
                }
                y = (y + so).min(ry1);
            }

            // Phase 14.36.2: order segments nearest-first, preferring a genuine
            // stepover cut (short, inside the region, off keep-outs). Rows split by
            // an island are then finished side by side instead of retracting on
            // every row.
            let step_ok = |a: (f64, f64), c: (f64, f64)| {
                (a.0 - c.0).plane_len(a.1 - c.1) <= so * 2.5
                    && segment_inside_region(a, c, region, (x0, x1, y0, y1))
                    && segment_hits_keepout(a, c, &keepouts).is_none()
            };
            // Two row ends on the same island keep-out circle: cut along the short
            // arc just outside the circle instead of a chord through it.
            let arc_link = |a: (f64, f64), c: (f64, f64)| -> Option<Vec<(f64, f64)>> {
                for ko in &keepouts {
                    let KeepOut::Circle { cx, cy, r: rk } = *ko else {
                        continue;
                    };
                    let (da, dc) = ((a.0 - cx).plane_len(a.1 - cy), (c.0 - cx).plane_len(c.1 - cy));
                    if (da - rk).abs() > 0.05 || (dc - rk).abs() > 0.05 {
                        continue;
                    }
                    let rc = rk + ISLAND_CONTOUR_EPS_MM;
                    let a0 = (a.1 - cy).atan2(a.0 - cx);
                    let mut d = (c.1 - cy).atan2(c.0 - cx) - a0;
                    while d > std::f64::consts::PI {
                        d -= std::f64::consts::TAU;
                    }
                    while d < -std::f64::consts::PI {
                        d += std::f64::consts::TAU;
                    }
                    if (d.abs() * rc) > so * 4.0 {
                        return None;
                    }
                    let n = ((d.abs() * rc / 0.5).ceil() as usize).max(2);
                    let mut pts = Vec::with_capacity(n + 1);
                    for i in 0..=n {
                        let t = a0 + d * i as f64 / n as f64;
                        pts.push((cx + rc * t.cos(), cy + rc * t.sin()));
                    }
                    let ok = pts.iter().all(|&q| {
                        segment_inside_region(q, q, region, (x0, x1, y0, y1))
                            && !inside_keepout(q.0, q.1, &keepouts)
                    }) && pts
                        .windows(2)
                        .all(|w| segment_hits_keepout(w[0], w[1], &keepouts).is_none());
                    return ok.then_some(pts);
                }
                None
            };
            let longest = segments.iter().map(|s| (s.2 - s.1).abs()).fold(0.0, f64::max);
            let min_row = min_row(&linker, longest);
            let mut done = vec![false; segments.len()];
            let mut deferred: Vec<usize> = Vec::new();
            // Rows not entered from above, but still from the row beside them.
            let mut only_step = vec![false; segments.len()];
            let mut layer_feed = false;
            // Entry from outside (accepted 2026-12-05): the layer starts beside
            // the pocket — down through air, in along the corridor to the first
            // point inside the region, across to the nearest row, to its nearer
            // end; the rows follow from there.
            if let Some((e, p, s, end)) = entries.iter().find_map(|en| {
                let p = en.first_inside(region, (x0, x1, y0, y1))?;
                // Not through another part (and the wall between them).
                if self.parts.iter().enumerate().any(|(k, (r, bb))| k != part && en.first_inside(r, *bb).is_some_and(|q| en.along(q) > en.along(p))) {
                    return None;
                }
                let (k, s) = segments
                    .iter()
                    .enumerate()
                    .map(|(k, &(sy, sx, ex))| (k, polygon::closest_on_segment((sx, sy), (ex, sy), p)))
                    .filter(|(_, s)| segment_inside_region(p, *s, region, (x0, x1, y0, y1))
                        && segment_hits_keepout(p, *s, &keepouts).is_none())
                    .min_by(|a, b| {
                        let da = (a.1.0 - p.0).plane_len(a.1.1 - p.1);
                        let db = (b.1.0 - p.0).plane_len(b.1.1 - p.1);
                        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                    })?;
                let (sy, sx, ex) = segments[k];
                let end = if (sx - s.0).abs() <= (ex - s.0).abs() { (sx, sy) } else { (ex, sy) };
                Some((en.e, p, s, end))
            }) {
                linker.enter_from_outside(b, job, e, p);
                linker.cut_to(b, s.0, s.1);
                linker.cut_to(b, end.0, end.1);
                layer_feed = true;
                any_feed = true;
                outside_layers += 1;
            }
            for _ in 0..2 * segments.len() {
                let cur = b
                    .last_local()
                    .filter(|p| (p.z - z).abs() < 1e-9 && layer_feed);
                // (index, reversed, is_step, distance, arc)
                let mut best: Option<(usize, bool, bool, f64, Option<Vec<(f64, f64)>>)> = None;
                for (k, &(sy, sx, ex)) in segments.iter().enumerate() {
                    if done[k] {
                        continue;
                    }
                    for rev in [false, true] {
                        let start = if rev { (ex, sy) } else { (sx, sy) };
                        let (d, step, arc) = match cur {
                            Some(p) => {
                                let d = (p.x - start.0).plane_len(p.y - start.1);
                                if step_ok((p.x, p.y), start) {
                                    (d, true, None)
                                } else if let Some(arc) = arc_link((p.x, p.y), start) {
                                    let len: f64 = arc
                                        .windows(2)
                                        .map(|w| (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1))
                                        .sum();
                                    (len, true, Some(arc))
                                } else {
                                    (d, false, None)
                                }
                            }
                            // Layer start: keep the row order (first segment first).
                            None => (k as f64 + if rev { 0.5 } else { 0.0 }, false, None),
                        };
                        if only_step[k] && !step {
                            continue;
                        }
                        let better = match &best {
                            None => true,
                            Some((_, _, bs, bd, _)) => (step && !bs) || (step == *bs && d < bd - 1e-9),
                        };
                        if better {
                            best = Some((k, rev, step, d, arc));
                        }
                    }
                }
                let Some((k, rev, step, _, arc)) = best else {
                    break;
                };
                // Too short to ramp into (between islands' keep-outs): at the end
                // of the layer, entered sideways (accepted 2026-12-04). One the
                // cutter fits on is taken along when a row beside it is cut.
                if !step {
                    let (sy, sx, ex) = segments[k];
                    let len = (ex - sx).abs();
                    let below = beside_standing(&standing, (sx, sy), (ex, sy), r_tool);
                    if len < min_row || below {
                        if len >= linker.min_ramp_pass() - 1e-9 {
                            only_step[k] = true;
                        } else {
                            done[k] = true;
                            deferred.push(k);
                        }
                        continue;
                    }
                }
                done[k] = true;
                let (sy, sx0, ex0) = segments[k];
                let (sx, ex) = if rev { (ex0, sx0) } else { (sx0, ex0) };
                if step {
                    for q in arc.iter().flatten() {
                        linker.cut_to(b, q.0, q.1);
                    }
                    linker.cut_to(b, sx, sy);
                } else {
                    linker.move_to_cut_start(b, job, sx, sy);
                }
                layer_feed = true;
                any_feed = true;
                linker.cut_to(b, ex, sy);
            }
            let waiting = (0..segments.len()).filter(|&k| !done[k]).collect::<Vec<_>>();
            let again = strict || !waiting.is_empty();
            deferred.extend(waiting);
            if strict && !layer_feed {
                // Nothing cut here: the layers below have no way in either.
                rest_segments += deferred.len();
                break;
            }
            // Short segments: sideways from this layer's cuts (radial engagement
            // ≤ stepover), else they stay as rest material. In a further part
            // again as long as one comes into reach.
            loop {
                let before = deferred.len();
                deferred.retain(|&k| {
                    let (sy, sx, ex) = segments[k];
                    let entry = linker
                        .side_entry_point(sx, sy, so)
                        .map(|p| (p, sx, ex))
                        .or_else(|| linker.side_entry_point(ex, sy, so).map(|p| (p, ex, sx)));
                    let Some((p, a, c)) = entry else {
                        return true;
                    };
                    linker.enter_sideways(b, job, p, a, sy);
                    linker.cut_to(b, c, sy);
                    any_feed = true;
                    false
                });
                if !again || deferred.is_empty() || deferred.len() == before {
                    break;
                }
            }
            // Rows too short to ramp into that lie one above the other: down
            // along a slot across them, then the rows out of the slot.
            if !strict {
                let clear = |a: (f64, f64), c: (f64, f64)| {
                    segment_inside_region(a, c, region, (x0, x1, y0, y1)) && segment_hits_keepout(a, c, &keepouts).is_none()
                };
                for (x, rows) in stacked_rows(&segments, &deferred, so, &clear) {
                    let (from, to) = ((x, segments[rows[0]].0), (x, segments[rows[rows.len() - 1]].0));
                    if to.1 - from.1 < linker.accepted_ramp_pass() || beside_standing(&standing, from, to, r_tool) {
                        continue;
                    }
                    linker.move_to_cut_start(b, job, from.0, from.1);
                    linker.cut_to(b, to.0, to.1);
                    let mut at = to;
                    for &k in rows.iter().rev() {
                        let (y, xa, xb) = segments[k];
                        let (first, last) = if (xa - at.0).abs() <= (xb - at.0).abs() { (xa, xb) } else { (xb, xa) };
                        if !step_ok(at, (first, y)) {
                            linker.cut_to(b, x, at.1);
                            linker.cut_to(b, x, y);
                        }
                        linker.cut_to(b, first, y);
                        linker.cut_to(b, last, y);
                        at = (last, y);
                    }
                    deferred.retain(|k| !rows.contains(k));
                    layer_feed = true;
                    any_feed = true;
                }
            }
            // A wall that runs (nearly) along the rows without one on it keeps
            // a strip: cut along the wall, sideways from the rows.
            if layer_feed && region.len() >= 3 {
                for run in walls_off_the_rows(region, tool_radius(job) + pocket_wall_stock(job), so, &linker, &keepouts) {
                    let (sx, sy) = run[0];
                    let Some(p) = linker.side_entry_point(sx, sy, so + SIDE_ENTRY_TOL_MM) else {
                        rest_segments += 1;
                        continue;
                    };
                    linker.enter_sideways(b, job, p, sx, sy);
                    for &(x, y) in run.iter().skip(1) {
                        linker.cut_to(b, x, y);
                    }
                }
            }

            // Phase 14.36.2: contour pass around circular islands (tool centre just
            // outside the keep-out circle) removes the cusps the zigzag leaves
            // between rows at the island; the safety margin stays untouched.
            // Polygon islands (W1.3 footprints, accepted 2026-12-04): along the
            // grown outline, just outside it.
            let island_rings: Vec<Vec<(f64, f64)>> = keepouts
                .iter()
                .flat_map(|ko| match ko {
                    KeepOut::Circle { cx, cy, r: rk } => {
                        let rc = rk + ISLAND_CONTOUR_EPS_MM;
                        let n = ((std::f64::consts::TAU * rc / (so * 0.5).max(0.5)).ceil() as usize)
                            .clamp(24, 720)
                            .max(super::circle_steps(rc, std::f64::consts::TAU, 24));
                        vec![(0..=n)
                            .map(|i| {
                                let a = std::f64::consts::TAU * i as f64 / n as f64;
                                (cx + rc * a.cos(), cy + rc * a.sin())
                            })
                            .collect()]
                    }
                    KeepOut::Polygon { pts } => super::poly_offset::offset_closed_xy_multi(pts, ISLAND_CONTOUR_EPS_MM)
                        .into_iter()
                        .filter(|r| r.len() >= 3)
                        .map(|r| densify_closed(&r, (so * 0.5).max(0.5)))
                        .collect(),
                })
                .collect();
            let mut left_runs: Vec<Piece> = Vec::new();
            for pts in island_rings {
                let ok = |q: (f64, f64)| {
                    segment_inside_region(q, q, region, (x0, x1, y0, y1))
                        && !inside_keepout(q.0, q.1, &keepouts)
                };
                // The free runs along the island.
                let mut runs: Vec<Vec<(f64, f64)>> = Vec::new();
                let mut run_open = false;
                for w in pts.windows(2) {
                    let (a, c) = (w[0], w[1]);
                    if !ok(a) || !ok(c) || segment_hits_keepout(a, c, &keepouts).is_some() {
                        run_open = false;
                        continue;
                    }
                    match runs.last_mut().filter(|_| run_open) {
                        Some(run) => run.push(c),
                        None => runs.push(vec![a, c]),
                    }
                    run_open = true;
                }
                for run in runs {
                    let (sx, sy) = run[0];
                    way += polyline_len(&run);
                    let below = beside_standing(&standing, run[0], run[1], r_tool);
                    let first = (run[1].0 - sx).plane_len(run[1].1 - sy);
                    // Down where this layer is cleared already, or on a ramp;
                    // else from the side, else it stays: straight down into
                    // the material costs the pocket its path (2026-12-28).
                    if (!below && first >= linker.accepted_ramp_pass() - 1e-9) || linker.cleared_here(sx, sy) || linker.goes_on_at_layer(b, sx, sy) {
                        linker.move_to_cut_start(b, job, sx, sy);
                    } else if let Some(p) = linker.side_entry_point(sx, sy, so) {
                        linker.enter_sideways(b, job, p, sx, sy);
                    } else if !below && run_reach(&run) >= linker.accepted_ramp_pass() {
                        linker.move_to_cut_start(b, job, sx, sy);
                        linker.ramp_back_and_forth(b, &run);
                    } else {
                        rest_segments += 1;
                        way_left += polyline_len(&run);
                        runs_left = true;
                        left_runs.extend(run.windows(2).map(|w| (w[0], w[1])));
                        continue;
                    }
                    for &(x, y) in run.iter().skip(1) {
                        linker.cut_to(b, x, y);
                    }
                    any_feed = true;
                }
            }
            // What the runs around the islands cleared or gave a way into.
            deferred.retain(|&k| {
                let (sy, sx, ex) = segments[k];
                if linker.cleared_along((sx, sy), (ex, sy)) {
                    return false;
                }
                let entry = linker
                    .side_entry_point(sx, sy, so)
                    .map(|p| (p, sx, ex))
                    .or_else(|| linker.side_entry_point(ex, sy, so).map(|p| (p, ex, sx)));
                let Some((p, a, c)) = entry else {
                    return true;
                };
                linker.enter_sideways(b, job, p, a, sy);
                linker.cut_to(b, c, sy);
                any_feed = true;
                false
            });
            rest_segments += deferred.len();
            let row_len = |k: usize| (segments[k].2 - segments[k].1).abs();
            way += (0..segments.len()).map(row_len).sum::<f64>();
            way_left += deferred.iter().map(|&k| row_len(k)).sum::<f64>();
            standing.extend(left_runs);
            standing.extend(deferred.iter().map(|&k| {
                let (sy, sx, ex) = segments[k];
                ((sx, sy), (ex, sy))
            }));
        }
        if any_feed {
            linker.retract_out(b, job);
        }
        (any_feed, rest_segments, outside_layers, runs_left && way_left > MAX_LEFT_SHARE * way)
    }
}

/// Stacks of the rows `left` that a straight way across joins without leaving
/// the region (`clear`): its x and the rows by rising y, each at most a
/// stepover above the one before.
fn stacked_rows(rows: &[(f64, f64, f64)], left: &[usize], so: f64, clear: &dyn Fn((f64, f64), (f64, f64)) -> bool) -> Vec<(f64, Vec<usize>)> {
    let mut left = left.to_vec();
    left.sort_by(|&a, &b| rows[a].0.total_cmp(&rows[b].0));
    // Open stacks with the span of x all their rows have in common.
    let mut stacks: Vec<(f64, f64, Vec<usize>)> = Vec::new();
    for k in left {
        let (y, a, b) = rows[k];
        let (lo, hi) = (a.min(b), a.max(b));
        let joined = stacks.iter_mut().find_map(|st| {
            let (y0, yk) = (rows[st.2[0]].0, rows[st.2[st.2.len() - 1]].0);
            let (l, h) = (st.0.max(lo), st.1.min(hi));
            let x = 0.5 * (l + h);
            (y > yk + 1e-9 && y - yk <= so + 1e-6 && l <= h && clear((x, y0), (x, y))).then_some((st, l, h))
        });
        match joined {
            Some((st, l, h)) => {
                (st.0, st.1) = (l, h);
                st.2.push(k);
            }
            None => stacks.push((lo, hi, vec![k])),
        }
    }
    stacks.into_iter().filter(|s| s.2.len() > 1).map(|(l, h, r)| (0.5 * (l + h), r)).collect()
}

/// A row or a stretch of a wall the clearing left (tool centre, cut frame).
type Piece = ((f64, f64), (f64, f64));

/// Does the cutter on `a`–`b` touch what one of the pieces left stands for?
fn beside_standing(standing: &[Piece], a: (f64, f64), b: (f64, f64), r_tool: f64) -> bool {
    standing.iter().any(|&(c, d)| segments_dist(a, b, c, d) < 2.0 * r_tool)
}

/// Smallest distance between two segments that do not cross [mm].
fn segments_dist(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> f64 {
    let to = |p: (f64, f64), s: (f64, f64), e: (f64, f64)| {
        let q = polygon::closest_on_segment(s, e, p);
        (q.0 - p.0).plane_len(q.1 - p.1)
    };
    to(a, c, d).min(to(b, c, d)).min(to(c, a, b)).min(to(d, a, b))
}

/// An entry from outside in the cut frame (see `pocket_open_sides`).
struct LocalEntry {
    /// Tool centre of the entry.
    e: (f64, f64),
    /// Middle of the open side and the outward unit direction.
    m: (f64, f64),
    u: (f64, f64),
    /// Distance of `e` beyond the side [mm].
    d: f64,
}

impl LocalEntry {
    /// First point of the corridor (from `e` straight inward along the
    /// side's middle line) that lies in the clearing region.
    /// How far out along the way in `q` lies.
    fn along(&self, q: (f64, f64)) -> f64 {
        (q.0 - self.m.0) * self.u.0 + (q.1 - self.m.1) * self.u.1
    }

    fn first_inside(&self, region: &[(f64, f64)], bounds: (f64, f64, f64, f64)) -> Option<(f64, f64)> {
        let mut t = self.d;
        while t >= -self.d {
            let q = (self.m.0 + self.u.0 * t, self.m.1 + self.u.1 * t);
            if segment_inside_region(q, q, region, bounds) {
                return Some(q);
            }
            t -= 0.25;
        }
        None
    }
}

/// Entries from outside of this (sub-)job: the open sides with an entry
/// point chosen by the session whose middle lies at this job's bounds
/// (a regional cluster only uses the sides at its own area).
fn outside_entries(job: &ToolpathJobSpec, b: &PathBuilder) -> Vec<LocalEntry> {
    let r = tool_radius(job);
    job.feature
        .open_side_entries
        .iter()
        .filter_map(|en| {
            let (pw, d) = (en.point()?, en.d?);
            if let Some(bb) = job.feature.bounds {
                let g = r + 1.5;
                if en.mid.x < bb.min.x - g || en.mid.x > bb.max.x + g || en.mid.y < bb.min.y - g || en.mid.y > bb.max.y + g {
                    return None;
                }
            }
            let (e, m) = (b.frame.local(pw), b.frame.local(en.mid));
            let (ux, uy) = (e.x - m.x, e.y - m.y);
            let l = ux.plane_len(uy);
            (l > 1e-9).then(|| LocalEntry { e: (e.x, e.y), m: (m.x, m.y), u: (ux / l, uy / l), d })
        })
        .collect()
}

/// Taschenfräsen: the keep-outs of the islands at a cut layer `z` (local,
/// floor origin). An island blocks only layers below its top plus the floor
/// allowance (the roughing leaves that on the island top as on the floor);
/// above it the tool passes over — the part check (14.28) still checks the
/// path against the real part. Unknown heights (fail-closed inner contours)
/// block every layer.
pub(super) fn pocket_layer_keepouts(job: &ToolpathJobSpec, kh: &[(KeepOut, f64)], z: f64) -> Vec<KeepOut> {
    let allow = job.floor_allowance.max(0.0);
    kh.iter().filter(|(_, h)| z < h + allow - 1e-6).map(|(k, _)| k.clone()).collect()
}

/// Closed ring (first point repeated at the end) with no edge longer than
/// `step` [mm].
fn densify_closed(ring: &[(f64, f64)], step: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for i in 0..ring.len() {
        let a = ring[i];
        let c = ring[(i + 1) % ring.len()];
        let n = (((c.0 - a.0).plane_len(c.1 - a.1) / step).ceil() as usize).max(1);
        for k in 0..n {
            let t = k as f64 / n as f64;
            out.push((a.0 + (c.0 - a.0) * t, a.1 + (c.1 - a.1) * t));
        }
    }
    if let Some(&f) = out.first() {
        out.push(f);
    }
    out
}

/// Share of the ways of a pocket with islands that may stay for want of room
/// for a ramp; more is work for a smaller cutter (2026-12-28).
const MAX_LEFT_SHARE: f64 = 0.25;

/// Inward nudge of the outermost zigzag rows off the region edge [mm].
const ROW_EDGE_EPS_MM: f64 = 1e-4;

/// Radial offset of the island contour pass beyond the keep-out circle [mm]
/// (the keep-out boundary itself counts as inside).
pub(super) const ISLAND_CONTOUR_EPS_MM: f64 = 0.02;

/// Tool-centre segment lies inside the clearing region (sampled), or inside
/// the scan bounds when no region polygon exists.
fn segment_inside_region(
    a: (f64, f64),
    b: (f64, f64),
    region: &[(f64, f64)],
    bounds: (f64, f64, f64, f64),
) -> bool {
    let len = (b.0 - a.0).plane_len(b.1 - a.1);
    let n = ((len / 0.25).ceil() as usize).max(1);
    (0..=n).all(|i| {
        let t = i as f64 / n as f64;
        let (x, y) = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
        if region.len() >= 3 {
            super::region::point_in_poly(x, y, region)
                || super::poly_offset::dist_point_to_poly_boundary(x, y, region) <= 1e-6
        } else {
            x >= bounds.0 - 1e-9
                && x <= bounds.1 + 1e-9
                && y >= bounds.2 - 1e-9
                && y <= bounds.3 + 1e-9
        }
    })
}

/// Contour: prefer boundary polyline with parallel tool-radius offset; else AABB.
/// Edges skip keep-outs (circles + polygons); retract clears boss height.
///
/// Pocket/slot contours use floor-origin axial levels (down to z=0). Planar /
/// outer contours keep the face-origin convention (0 → −depth).
pub(crate) fn contour_pass(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&HeightField>,
) -> Result<(), ToolpathGenError> {
    let r = tool_radius(job);
    let sd = stepdown(job);
    let floor_axial = uses_floor_origin_axial(job);
    let (z_top, z_final, retract, approach_z) = if floor_axial {
        let (zt, zf) = floor_origin_axial_range(job, b);
        (zt, zf, floor_origin_retract(job, b), zt + 0.2)
    } else {
        let total = cut_depth(job).max(sd);
        // Around a boss or an outer contour there may be stock above its
        // top: layers start there (lowered to the remaining material below).
        if matches!(job.feature.kind, FeatureKind::Boss | FeatureKind::Contour) {
            let zt = stock_overhang_local(job, &b.frame).max(0.0);
            (zt, -total, retract_z_with_stock(job, zt), zt + 0.2)
        } else {
            (0.0, -total, retract_z(job), 0.2)
        }
    };
    let keepouts = keepouts_xy(job, b);
    // Finishing in the last passes: the roughing stays `aw` off the wall and,
    // where the contour has a floor (not cut through), `af` above it.
    let fin = job.finish;
    let aw = fin.wall_total();
    let through = stock_corner_range(job, b)
        .map_or(true, |(lo, _)| z_final <= lo + crate::cam::sacrificial_plate::REACH_TOL_MM);
    let af = if through { 0.0 } else { fin.floor_total() };
    // Outside contour: tool centre offset outward by radius (+ wall allowance).
    let base = r + aw;

    let loop_xy = contour_loop_xy(job, b, base)?;
    if loop_xy.len() < 2 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    // Start on the loop where it comes nearest to the work zero.
    let w = b.frame.local(job.wcs.origin);
    let loop_xy = start_loop_near(&loop_xy, (w.x, w.y));
    let (sx0, sy0) = loop_xy[0];
    // M71: arc leads (outward = away from the part: the ring encloses it).
    // Inside an opening the material lies all round until it is cut out:
    // no arc into it, the ramp along the path.
    let inner = job.feature.inner_contour;
    let arc_leads = job.lead_in == crate::cam::operations::LeadStrategy::Arc && !inner;
    let outward_sign = if polygon::signed_area(&loop_xy) >= 0.0 { 1.0 } else { -1.0 };
    // Away from the part: inward for an opening.
    let outward_sign = if inner { -outward_sign } else { outward_sign };
    let stock_poly = super::stock_region_polygon(job, &b.frame);
    // M46: layers start at the highest remaining material along the loop
    // (earlier operations already removed the rest); unknown → unchanged.
    // The loop runs outside an outer contour or a boss: samples beside the
    // stock are air there.
    let outer = matches!(job.feature.kind, FeatureKind::Contour | FeatureKind::Boss) && !inner;
    let (z_top, approach_z) = match rest
        .and_then(|hf| rest_top_under_ex(b, hf, &sample_polyline(&loop_xy, (r * 0.5).max(0.5)), r, outer))
    {
        Some(t) if t < z_top - 1e-9 => {
            let zt = t.max(z_final);
            // An outer contour runs along the part wall: descend only down to
            // above the part top (contour plane), never beside the wall, and
            // ramp from there along the contour.
            let floor = if job.feature.kind == FeatureKind::Contour { 0.2 } else { f64::NEG_INFINITY };
            (zt, (zt + 0.2).max(floor))
        }
        _ => (z_top, approach_z),
    };

    if b.points.is_empty() {
        b.rapid_local(DVec3::new(sx0, sy0, retract));
    }

    // Holding tabs: below `tab_top` the contour is cut in pieces with a gap at
    // every tab (arc length of the tool centre path).
    // (A tab holds from its own top down: round walls lie lower at the sides.)
    let (tab_top, gaps) = match job.tabs {
        Some(tabs) => tab_gaps(job, b, &loop_xy, &tabs, r, outward_sign, z_final)?,
        None => (f64::NEG_INFINITY, Vec::new()),
    };
    // Stock wider than one tool Ø beside an outer contour that does not cut
    // through: rings outward clear it, outer first, so the part is to size
    // (a single loop left the rest standing as a frame on the part).
    let rings = contour_outer_rings(job, b, r, base, z_final, stock_poly.as_deref(), &keepouts);
    let z_contour_top = z_top;
    let z_top = match (&rings, rest) {
        (Some(rg), Some(hf)) if !rg.chains.is_empty() => {
            let samples: Vec<(f64, f64)> =
                rg.chains.iter().flat_map(|c| sample_polyline(c, (r * 0.5).max(0.5))).collect();
            rest_top_under_ex(b, hf, &samples, r, true).map_or(z_top, |t| t.min(z_stock_top(job, b)).max(z_top))
        }
        (Some(rg), None) if !rg.chains.is_empty() => z_top.max(z_stock_top(job, b)),
        _ => z_top,
    };
    if let Some(note) = rings.as_ref().and_then(|rg| rg.note.clone()) {
        b.notes.push(note);
    }
    // Passes: roughing (rings + loop at `base`, down to the floor allowance),
    // floor finishing (one level each, rings + loop), wall finishing (a loop
    // `wall_step` closer each, levels ≤ stepdown down to the floor).
    let layers_from = |z0: f64, z_end: f64| {
        let mut out = Vec::new();
        let mut z = z0;
        loop {
            let above = z;
            z = next_layer(z, sd, z_end);
            // A layer ends exactly on the tab top (the next one starts there).
            if above > tab_top + 1e-6 && z < tab_top - 1e-6 {
                z = tab_top;
            }
            out.push((above, z));
            if (z - z_end).abs() < 1e-9 || out.len() > 100_000 {
                break;
            }
        }
        out
    };
    let z_rough = z_final + af;
    let mut passes: Vec<(Vec<(f64, f64)>, bool, Vec<(f64, f64)>)> = vec![(loop_xy.clone(), true, layers_from(z_top, z_rough))];
    if af > 0.0 {
        let step = fin.floor_step.max(0.0);
        for k in 1..=fin.floor_passes {
            let z = (z_rough - k as f64 * step).max(z_final);
            passes.push((loop_xy.clone(), true, vec![(z + step, z)]));
        }
    }
    if aw > 0.0 {
        let step = fin.wall_step.max(0.0);
        for k in 1..=fin.wall_passes {
            let o = (base - k as f64 * step).max(r);
            let lp = start_loop_near(&contour_loop_xy(job, b, o)?, (w.x, w.y));
            passes.push((lp, false, layers_from(z_contour_top, z_final)));
        }
    }
    let mut any = false;
    let mut last_xy = (sx0, sy0);
    let mut cur_z = approach_z;
    for (pi, (loop_xy, with_rings, layers)) in passes.into_iter().enumerate() {
        // Every pass starts with a new entry; tabs keep their gaps on its loop.
        if pi > 0 {
            last_xy = (f64::NAN, f64::NAN);
            cur_z = approach_z;
        }
        let gaps = if job.tabs.is_some() && tab_top.is_finite() {
            match job.tabs {
                Some(tabs) => tab_gaps(job, b, &loop_xy, &tabs, r, outward_sign, z_final)?.1,
                None => Vec::new(),
            }
        } else {
            gaps.clone()
        };
        let pass_rings: &[Vec<(f64, f64)>] = if with_rings { rings.as_ref().map_or(&[], |rg| &rg.chains[..]) } else { &[] };
        for (above, z) in layers {
        let mut z = z;
                // Outer rings of this layer (outer first): from above the material
                // ramp along the ring (through the own kerf of the layers above).
                for chain in pass_rings {
                    let (sx, sy) = chain[0];
                    b.rapid_clear_xy(sx, sy, retract);
                    b.rapid_local(DVec3::new(sx, sy, z_top + 0.2));
                    if !ramp_into_chain(b, chain, z_top + 0.2, z) {
                        continue;
                    }
                    for &(px, py) in &chain[1..] {
                        b.feed_local(DVec3::new(px, py, z));
                    }
                    any = true;
                    last_xy = *chain.last().unwrap();
                    cur_z = retract;
                }
                // Layers above the contour's own remaining material are the rings'.
                if z > z_contour_top + 1e-9 {
                    continue;
                }
                if cur_z >= retract - 1e-9 {
                    // After the rings: a new entry onto the contour.
                    cur_z = approach_z;
                    last_xy = (f64::NAN, f64::NAN);
                }
                // A layer ends exactly on the tab top.
                if above > tab_top + 1e-6 && z < tab_top - 1e-6 {
                    z = tab_top;
                }
                let gaps: Vec<(f64, f64)> = gaps.iter().filter(|g| z < g.2 - 1e-6).map(|g| (g.0, g.1)).collect();
                let gapped = !gaps.is_empty();
                // Arc leads would run into the tabs.
                let arc_leads = arc_leads && !gapped;
                let mut s0 = 0.0;
                let mut segs_all: Vec<(f64, f64, f64, f64)> = Vec::new();
                for w in loop_xy.windows(2) {
                    let (x0, y0) = w[0];
                    let (x1, y1) = w[1];
                    let segs: Vec<(f64, f64, f64, f64)> = if (y0 - y1).abs() < 1e-9 {
                        clip_hline_around_keepouts(x0, x1, y0, &keepouts)
                            .into_iter()
                            .map(|(a, c)| (a, y0, c, y0))
                            .collect()
                    } else if (x0 - x1).abs() < 1e-9 {
                        clip_vline_around_keepouts(y0, y1, x0, &keepouts)
                            .into_iter()
                            .map(|(a, c)| (x0, a, x0, c))
                            .collect()
                    } else {
                        // General edge: skip if midpoint inside keep-out.
                        let mx = 0.5 * (x0 + x1);
                        let my = 0.5 * (y0 + y1);
                        if inside_keepout(mx, my, &keepouts) {
                            Vec::new()
                        } else {
                            vec![(x0, y0, x1, y1)]
                        }
                    };
                    let segs = if gapped {
                        segs.into_iter()
                            .flat_map(|(ax, ay, bx, by)| {
                                let off = s0 + (ax - x0).plane_len(ay - y0);
                                cut_by_gaps(off, (ax, ay), (bx, by), &gaps)
                            })
                            .collect()
                    } else {
                        segs
                    };
                    s0 += (x1 - x0).plane_len(y1 - y0);
                    segs_all.extend(segs);
                }
                // M45: contiguous pieces → chains; each chain is entered by a ramp along
                // its own path (never a vertical plunge), the ramp wedge is cut back to
                // the chain start at full depth, then the chain is cut.
                let mut chains: Vec<Vec<(f64, f64)>> = Vec::new();
                for (sx, sy, ex, ey) in segs_all {
                    match chains.last_mut() {
                        Some(c) if c.last().is_some_and(|p| (p.0 - sx).plane_len(p.1 - sy) <= 1e-3) => {
                            c.push((ex, ey));
                        }
                        _ => chains.push(vec![(sx, sy), (ex, ey)]),
                    }
                }
                for chain in chains {
                    let (sx, sy) = chain[0];
                    let continuous = any && (last_xy.0 - sx).plane_len(last_xy.1 - sy) <= 1e-3;
                    // M71: tangential arc lead-in where its start is free of material.
                    // Arc start beside the stock closer than the safety
                    // distance (the arc radius is only R): a straight lead
                    // outwards along the arc's start direction to where the
                    // tool goes down with that distance — the same line on
                    // every level, so it never cuts more than one stepdown.
                    let arc_in = (arc_leads && !continuous)
                        .then(|| lead_arc(&chain, true, r, outward_sign))
                        .flatten()
                        .and_then(|arc| {
                            if lead_arc_is_free(&arc, z, r, outside_entry_radius(job), stock_poly.as_deref(), rest, b, &keepouts) {
                                Some(arc)
                            } else {
                                extend_lead_arc(&arc, outside_entry_radius(job), stock_poly.as_deref(), &keepouts)
                            }
                        });
                    if let Some(arc) = &arc_in {
                        let (ax, ay) = arc[0];
                        b.rapid_clear_xy(ax, ay, retract);
                        b.rapid_local(DVec3::new(ax, ay, approach_z.max(z + 0.2)));
                        b.begin_entry();
                        b.feed_local(DVec3::new(ax, ay, z));
                        for &(px, py) in &arc[1..] {
                            b.feed_local(DVec3::new(px, py, z));
                        }
                        b.end_entry();
                    } else {
                        if !continuous {
                            // Retract at current XY, traverse above keep-outs, down to approach.
                            b.rapid_clear_xy(sx, sy, retract);
                            b.rapid_local(DVec3::new(sx, sy, approach_z));
                            cur_z = approach_z;
                            // Between tabs: down the kerf of the layer above (air),
                            // the ramp starts just above its floor.
                            if gapped && above + 0.2 < approach_z {
                                b.feed_local(DVec3::new(sx, sy, above + 0.2));
                                cur_z = above + 0.2;
                            }
                        }
                        if !ramp_into_chain(b, &chain, cur_z, z) {
                            // Degenerate chain (no length to ramp on): leave it uncut.
                            last_xy = (sx, sy);
                            continue;
                        }
                    }
                    for &(px, py) in &chain[1..] {
                        b.feed_local(DVec3::new(px, py, z));
                    }
                    any = true;
                    cur_z = z;
                    last_xy = *chain.last().unwrap();
                    // M71: tangential arc lead-out away from the part (no dwell mark).
                    if arc_leads {
                        if let Some(arc) = lead_arc(&chain, false, r, outward_sign) {
                            let clear = arc.windows(2).all(|w| segment_hits_keepout(w[0], w[1], &keepouts).is_none())
                                && !arc.iter().any(|p| inside_keepout(p.0, p.1, &keepouts));
                            if clear {
                                for &(px, py) in &arc[1..] {
                                    b.feed_local(DVec3::new(px, py, z));
                                }
                                last_xy = *arc.last().unwrap();
                            }
                        }
                    }
                }
        }
    }
    if !any {
        b.rapid_local(DVec3::new(sx0, sy0, retract));
        return Err(ToolpathGenError::InvalidGeometry);
    }
    b.rapid_local(DVec3::new(last_xy.0, last_xy.1, retract));
    Ok(())
}

/// Outer rings of a contour (tool centre paths outside the contour loop).
struct OuterRings {
    /// Pieces over the stock, outermost ring first.
    chains: Vec<Vec<(f64, f64)>>,
    /// Material that stays standing (a keep-out on a ring).
    note: Option<String>,
}

/// Stock top in cut-local Z (highest stock corner).
fn z_stock_top(job: &ToolpathJobSpec, b: &PathBuilder) -> f64 {
    stock_corner_range(job, b).map_or(0.0, |r| r.1)
}

/// Lowest / highest stock corner along the cut axis (cut-local Z).
fn stock_corner_range(job: &ToolpathJobSpec, b: &PathBuilder) -> Option<(f64, f64)> {
    let s = job.stock_aabb?;
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for i in 0..8 {
        let c = DVec3::new(
            if i & 1 == 0 { s.min.x } else { s.max.x },
            if i & 2 == 0 { s.min.y } else { s.max.y },
            if i & 4 == 0 { s.min.z } else { s.max.z },
        );
        let z = (c - b.frame.origin).dot(b.frame.z);
        lo = lo.min(z);
        hi = hi.max(z);
    }
    Some((lo, hi))
}

/// Rings outward of an outer contour that clear the stock beside it, every
/// radial stepover from the stock edge in to the contour loop (offset `r`):
/// the outermost engages one stepover, the contour loop at most one. Only
/// where the tool reaches stock; none with holding tabs (the stock outside
/// holds them), for a contour that cuts through (the rest falls off as a
/// frame) or when the stock lies within one tool Ø of the contour.
fn contour_outer_rings(
    job: &ToolpathJobSpec,
    b: &PathBuilder,
    r: f64,
    base: f64,
    z_final: f64,
    stock_poly: Option<&[(f64, f64)]>,
    keepouts: &[KeepOut],
) -> Option<OuterRings> {
    if !job.feature.outer_part_contour || job.tabs.is_some() || job.feature.boundary_polyline.len() < 3 {
        return None;
    }
    let stock = stock_poly?;
    let (under, _) = stock_corner_range(job, b)?;
    if z_final <= under + crate::cam::sacrificial_plate::REACH_TOL_MM {
        return None;
    }
    // Farthest stock from the roughing loop (tool centre path at `base`): the
    // loop clears up to `r` from itself. Stock edge sampled (corners incl.).
    let mut lp = contour_loop_xy(job, b, base).ok()?;
    if lp.first() != lp.last() {
        lp.push(lp[0]);
    }
    let mut edge = stock.to_vec();
    if edge.first() != edge.last() {
        edge.push(edge[0]);
    }
    let dl_max = sample_polyline(&edge, 1.0)
        .into_iter()
        .filter(|p| !super::region::point_in_poly(p.0, p.1, &lp))
        .map(|p| super::poly_offset::dist_point_to_poly_boundary(p.0, p.1, &lp))
        .fold(0.0_f64, f64::max);
    if dl_max <= r + 0.05 {
        return None;
    }
    // In outline offsets: the roughing loop lies at `base` (radius + wall
    // allowance).
    let d_max = dl_max + base;
    let so = stepover(job).min(1.8 * r).max(0.2);
    let reach = |x: f64, y: f64| {
        super::region::point_in_poly(x, y, stock)
            || super::poly_offset::dist_point_to_poly_boundary(x, y, stock) < r - 0.05
    };
    let mut chains = Vec::new();
    let mut blocked = 0.0_f64;
    let mut o = d_max + r - so;
    while o > base + 0.05 {
        let Ok(mut ring) = contour_loop_xy(job, b, o) else {
            o -= so;
            continue;
        };
        if ring.first() != ring.last() {
            ring.push(ring[0]);
        }
        let pts = sample_polyline(&ring, 1.0);
        let mut pieces: Vec<Vec<(f64, f64)>> = Vec::new();
        let mut open = false;
        for &(x, y) in &pts {
            let ok = reach(x, y) && !inside_keepout(x, y, keepouts);
            if reach(x, y) && inside_keepout(x, y, keepouts) {
                blocked = blocked.max(o);
            }
            match (ok, open) {
                (true, true) => pieces.last_mut().unwrap().push((x, y)),
                (true, false) => {
                    pieces.push(vec![(x, y)]);
                    open = true;
                }
                (false, _) => open = false,
            }
        }
        // A piece running over the ring's start continues the first one.
        if pieces.len() > 1 && pts.first().is_some_and(|p| reach(p.0, p.1) && !inside_keepout(p.0, p.1, keepouts)) && open {
            let last = pieces.pop().unwrap();
            let mut first = std::mem::take(&mut pieces[0]);
            let mut joined = last;
            joined.extend(first.drain(1..));
            pieces[0] = joined;
        }
        chains.extend(pieces.into_iter().filter(|c| {
            c.len() >= 2 && c.windows(2).map(|w| (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1)).sum::<f64>() >= 0.5
        }));
        o -= so;
    }
    let note = (blocked > 0.0).then(|| {
        t!("toolpath_gen.contour_stock_left", d = format!("{:.1}", blocked + r))
    });
    Some(OuterRings { chains, note })
}

/// Local height of the tab top and the gaps `(from, to)` in arc length of
/// `loop_xy`, each with the height its tab begins at. Refused: adaptive profile is handled by the caller; no stock
/// outside the kerf to hold on; tabs that do not fit.
fn tab_gaps(
    job: &ToolpathJobSpec,
    b: &PathBuilder,
    loop_xy: &[(f64, f64)],
    tabs: &crate::cam::operations::HoldingTabs,
    r: f64,
    outward_sign: f64,
    z_final: f64,
) -> Result<(f64, Vec<(f64, f64, f64)>), ToolpathGenError> {
    let refuse = |why: &str| ToolpathGenError::KeepOutCollision(t!("toolpath_gen.tabs", why = why));
    let Some(stock) = job.stock_aabb else {
        return Err(refuse(t!("toolpath_gen.tabs_no_stock")));
    };
    // A window in a round tube: each tab is measured from the inner wall.
    let tube = job.stock_solid.as_ref().filter(|s| job.feature.inner_contour && s.bore() > 0.0);
    if tube.is_none() && b.frame.z.dot(DVec3::Z) < 0.999_999 {
        return Err(refuse(t!("toolpath_gen.tabs_vertical_only")));
    }
    if !(tabs.count >= 2 && tabs.width >= 0.5 && tabs.height >= 0.2) {
        return Err(refuse(t!("toolpath_gen.tabs_minimum")));
    }
    let under = stock.min.z - b.frame.origin.z;
    let top = under + tabs.height;
    if tube.is_none() && z_final >= top - 1e-6 {
        // Does not reach the tabs: nothing to leave.
        return Ok((f64::NEG_INFINITY, Vec::new()));
    }
    if tube.is_none() && z_final > under + crate::cam::sacrificial_plate::REACH_TOL_MM {
        return Err(refuse(t!("toolpath_gen.tabs_not_through")));
    }
    let mut cum = vec![0.0_f64];
    for w in loop_xy.windows(2) {
        cum.push(cum.last().unwrap() + (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1));
    }
    let total = *cum.last().unwrap();
    let gap = tabs.width + 2.0 * r;
    let pitch = total / tabs.count as f64;
    // At least one tool diameter of cut between two tabs.
    if pitch < gap + 2.0 * r {
        return Err(refuse(t!("toolpath_gen.tabs_too_many")));
    }
    let mut gaps: Vec<(f64, f64, f64)> = Vec::new();
    for i in 0..tabs.count {
        let want = (i as f64 + 0.5) * pitch;
        // On a straight edge: keep the whole gap off the corners.
        let k = cum.partition_point(|&c| c <= want).clamp(1, loop_xy.len() - 1);
        let (e0, e1) = (cum[k - 1], cum[k]);
        let c = if e1 - e0 >= gap {
            want.clamp(e0 + gap * 0.5, e1 - gap * 0.5)
        } else {
            want.clamp(gap * 0.5, total - gap * 0.5)
        };
        if gaps.last().is_some_and(|g| c - gap * 0.5 < g.1 + 2.0 * r) {
            return Err(refuse(t!("toolpath_gen.tabs_too_close")));
        }
        // Stock beyond the kerf, over the whole width, holds the tab.
        let mut tab_top = top;
        if tube.is_some() {
            tab_top = f64::NEG_INFINITY;
        }
        for s in [c - tabs.width * 0.5, c, c + tabs.width * 0.5] {
            let k = cum.partition_point(|&x| x <= s).clamp(1, loop_xy.len() - 1);
            let (p, q) = (loop_xy[k - 1], loop_xy[k]);
            let l = (cum[k] - cum[k - 1]).max(1e-12);
            let t = ((q.0 - p.0) / l, (q.1 - p.1) / l);
            let (x, y) = (p.0 + t.0 * (s - cum[k - 1]), p.1 + t.1 * (s - cum[k - 1]));
            let out = r + TAB_ANCHOR_MM;
            if let Some(tube) = tube {
                // The wall across the kerf and beyond it on both sides, under
                // the tool's path the upper one; as high over its highest
                // place as wanted.
                for k in -4..=4 {
                    let o = out * k as f64 / 4.0;
                    let q = b.frame.world(DVec3::new(x + t.1 * o, y - t.0 * o, 0.0));
                    let wall = tube.ray_material(q, b.frame.z);
                    let [_, (inner, _)] = wall[..] else {
                        return Err(refuse(&t!("toolpath_gen.tabs_no_anchor", mm = format!("{TAB_ANCHOR_MM:.0}"))));
                    };
                    tab_top = tab_top.max(inner + tabs.height);
                }
                continue;
            }
            let w = b.frame.world(DVec3::new(
                x + t.1 * outward_sign * out,
                y - t.0 * outward_sign * out,
                0.0,
            ));
            if w.x < stock.min.x || w.x > stock.max.x || w.y < stock.min.y || w.y > stock.max.y {
                return Err(refuse(&t!("toolpath_gen.tabs_no_anchor", mm = format!("{TAB_ANCHOR_MM:.0}"))));
            }
        }
        gaps.push((c - gap * 0.5, c + gap * 0.5, tab_top));
    }
    Ok((gaps.iter().map(|g| g.2).fold(f64::NEG_INFINITY, f64::max), gaps))
}

/// A holding tab as an obstacle: no tool closer than `reach` to `at` below
/// `top` (cut XY / Z).
pub(crate) struct TabPlace {
    pub at: (f64, f64),
    pub reach: f64,
    pub top: f64,
}

/// Where the contour before, cut with a tool of radius `r`, left its tabs.
pub(crate) fn tab_places(
    job: &ToolpathJobSpec,
    b: &PathBuilder,
    tabs: &crate::cam::operations::HoldingTabs,
    r: f64,
    z_final: f64,
) -> Result<Vec<TabPlace>, ToolpathGenError> {
    let w = b.frame.local(job.wcs.origin);
    let lp = start_loop_near(&contour_loop_xy(job, b, r)?, (w.x, w.y));
    let outward = if polygon::signed_area(&lp) >= 0.0 { 1.0 } else { -1.0 };
    let outward = if job.feature.inner_contour { -outward } else { outward };
    let (_, gaps) = tab_gaps(job, b, &lp, tabs, r, outward, z_final)?;
    let at = |s: f64| {
        let mut s = s;
        for w in lp.windows(2) {
            let l = (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1);
            if s <= l {
                let t = s / l.max(1e-12);
                return (w[0].0 + (w[1].0 - w[0].0) * t, w[0].1 + (w[1].1 - w[0].1) * t);
            }
            s -= l;
        }
        lp[0]
    };
    // (It stands across the whole kerf.)
    let reach = (0.5 * tabs.width).plane_len(r);
    Ok(gaps.iter().map(|g| TabPlace { at: at(0.5 * (g.0 + g.1)), reach, top: g.2 }).collect())
}

/// Stock a tab must have beyond the kerf [mm].
const TAB_ANCHOR_MM: f64 = 2.0;

/// Pieces of the segment `a → b` (starting at arc length `s0`) outside the gaps.
fn cut_by_gaps(
    s0: f64,
    a: (f64, f64),
    b: (f64, f64),
    gaps: &[(f64, f64)],
) -> Vec<(f64, f64, f64, f64)> {
    let len = (b.0 - a.0).plane_len(b.1 - a.1);
    let at = |s: f64| {
        let f = if len > 1e-12 { (s - s0) / len } else { 0.0 };
        (a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f)
    };
    let mut out = Vec::new();
    let mut s = s0;
    let end = s0 + len;
    for &(g0, g1) in gaps {
        if g1 <= s || g0 >= end {
            continue;
        }
        if g0 > s + 1e-6 {
            let (p, q) = (at(s), at(g0));
            out.push((p.0, p.1, q.0, q.1));
        }
        s = g1;
    }
    if end > s + 1e-6 {
        let (p, q) = (at(s), b);
        out.push((p.0, p.1, q.0, q.1));
    }
    out
}

/// M71 — quarter-arc lead (radius `rl`) tangential to the chain: lead-in
/// ends at the chain start moving along the chain; lead-out starts at the
/// chain end and turns away. `outward_sign` = +1 for a CCW ring (outside is
/// to the right of the direction of travel). `None` for a degenerate chain.
fn lead_arc(chain: &[(f64, f64)], lead_in: bool, rl: f64, outward_sign: f64) -> Option<Vec<(f64, f64)>> {
    if chain.len() < 2 || rl <= 1e-6 {
        return None;
    }
    let (p, q) = if lead_in { (chain[0], chain[1]) } else { (chain[chain.len() - 1], chain[chain.len() - 2]) };
    let (dx, dy) = if lead_in { (q.0 - p.0, q.1 - p.1) } else { (p.0 - q.0, p.1 - q.1) };
    let l = dx.plane_len(dy);
    if l < 1e-9 {
        return None;
    }
    let t = (dx / l, dy / l);
    // Right-hand normal of the travel direction, scaled to "outside".
    let n = (t.1 * outward_sign, -t.0 * outward_sign);
    let c = (p.0 + n.0 * rl, p.1 + n.1 * rl);
    let steps = 8;
    let pts = (0..=steps)
        .map(|i| {
            let f = i as f64 / steps as f64;
            let phi = if lead_in { -0.5 * PI * (1.0 - f) } else { 0.5 * PI * f };
            (
                c.0 + rl * (phi.cos() * -n.0 + phi.sin() * t.0),
                c.1 + rl * (phi.cos() * -n.1 + phi.sin() * t.1),
            )
        })
        .collect();
    Some(pts)
}

/// M71 — a lead-in arc whose start is too close to the stock, preceded by a
/// straight lead outwards (opposite to the arc's start direction, i.e. along
/// the contour normal) to the first point where the tool disc plus the
/// safety distance lies outside the stock. `None`: no stock silhouette, a
/// keep-out on the way or no such point within the stock size + 6 R.
fn extend_lead_arc(
    arc: &[(f64, f64)],
    r_clear: f64,
    stock_poly: Option<&[(f64, f64)]>,
    keepouts: &[KeepOut],
) -> Option<Vec<(f64, f64)>> {
    let sp = stock_poly?;
    if arc.len() < 2 || arc.iter().any(|p| inside_keepout(p.0, p.1, keepouts))
        || arc.windows(2).any(|w| segment_hits_keepout(w[0], w[1], keepouts).is_some())
    {
        return None;
    }
    let (s, n) = (arc[0], arc[1]);
    let (dx, dy) = (s.0 - n.0, s.1 - n.1);
    let l = dx.plane_len(dy);
    if l < 1e-9 {
        return None;
    }
    let dir = (dx / l, dy / l);
    let (x0, x1, y0, y1) = sp.iter().fold((f64::MAX, f64::MIN, f64::MAX, f64::MIN), |a, p| {
        (a.0.min(p.0), a.1.max(p.0), a.2.min(p.1), a.3.max(p.1))
    });
    let reach = (x1 - x0).plane_len(y1 - y0) + 6.0 * r_clear;
    let mut d = 0.5;
    while d <= reach {
        let p = (s.0 + dir.0 * d, s.1 + dir.1 * d);
        // 0.1 mm reserve (as the entries from outside of facing rows).
        if disk_outside_poly(p.0, p.1, r_clear + 0.1, sp) {
            if inside_keepout(p.0, p.1, keepouts) || segment_hits_keepout(p, s, keepouts).is_some() {
                return None;
            }
            let mut out = vec![p];
            out.extend_from_slice(arc);
            return Some(out);
        }
        d += 0.5;
    }
    None
}

/// M71 — the lead-in arc may only start where the tool can go down without
/// cutting: its start disk outside the stock silhouette, or no remaining
/// material above the level there (rest field); and the arc clear of keep-outs.
fn lead_arc_is_free(
    arc: &[(f64, f64)],
    z: f64,
    r: f64,
    r_clear: f64,
    stock_poly: Option<&[(f64, f64)]>,
    rest: Option<&HeightField>,
    b: &PathBuilder,
    keepouts: &[KeepOut],
) -> bool {
    if arc.iter().any(|p| inside_keepout(p.0, p.1, keepouts))
        || arc.windows(2).any(|w| segment_hits_keepout(w[0], w[1], keepouts).is_some())
    {
        return false;
    }
    let s = arc[0];
    // Beside the stock: tool edge the safety distance away (r = radius + clearance).
    if stock_poly.is_some_and(|sp| disk_outside_poly(s.0, s.1, r_clear, sp)) {
        return true;
    }
    match rest.and_then(|hf| rest_top_under(b, hf, &[s], r)) {
        Some(top) => top <= z + 0.05,
        None => false,
    }
}

/// M45: ramp angle of contour entries [°] (descent along the cutting path).
pub(crate) const CONTOUR_RAMP_DEG: f64 = 3.0;

/// M45: from the chain start at `z_from`, descend to `z_to` along the chain
/// (back and forth when it is shorter than the ramp), then return to the
/// chain start at `z_to` so the ramp wedge is removed. Ends at the chain start
/// on `z_to`. `false` when the chain has no length (nothing emitted).
pub(crate) fn ramp_into_chain(
    b: &mut PathBuilder,
    chain: &[(f64, f64)],
    z_from: f64,
    z_to: f64,
) -> bool {
    b.begin_entry();
    let ok = ramp_into_chain_inner(b, chain, z_from, z_to);
    b.end_entry();
    ok
}

fn ramp_into_chain_inner(
    b: &mut PathBuilder,
    chain: &[(f64, f64)],
    z_from: f64,
    z_to: f64,
) -> bool {
    let mut cum = vec![0.0_f64];
    for w in chain.windows(2) {
        let l = (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1);
        cum.push(cum.last().unwrap() + l);
    }
    let total = *cum.last().unwrap();
    if total < 1e-6 {
        return false;
    }
    if z_from - z_to <= 1e-9 {
        b.feed_local(DVec3::new(chain[0].0, chain[0].1, z_to));
        return true;
    }
    let slope = b.slope_or(CONTOUR_RAMP_DEG.to_radians().tan());
    // Point at arc length s.
    let at = |s: f64| -> (f64, f64) {
        let s = s.clamp(0.0, total);
        let i = cum.partition_point(|&c| c < s).clamp(1, chain.len() - 1);
        let (a, bb) = (chain[i - 1], chain[i]);
        let l = cum[i] - cum[i - 1];
        let t = if l > 1e-12 { (s - cum[i - 1]) / l } else { 0.0 };
        (a.0 + (bb.0 - a.0) * t, a.1 + (bb.1 - a.1) * t)
    };
    // Walk s_a → s_b with z linear from z_a to z_b, emitting chain vertices.
    let walk = |b: &mut PathBuilder, s_a: f64, s_b: f64, z_a: f64, z_b: f64| {
        let len = (s_b - s_a).abs();
        let zat = |s: f64| if len > 1e-12 { z_a + (z_b - z_a) * ((s - s_a).abs() / len) } else { z_b };
        if s_b > s_a {
            for &c in cum.iter().filter(|&&c| c > s_a + 1e-9 && c < s_b - 1e-9) {
                let (x, y) = at(c);
                b.feed_local(DVec3::new(x, y, zat(c)));
            }
        } else {
            for &c in cum.iter().rev().filter(|&&c| c < s_a - 1e-9 && c > s_b + 1e-9) {
                let (x, y) = at(c);
                b.feed_local(DVec3::new(x, y, zat(c)));
            }
        }
        let (x, y) = at(s_b);
        b.feed_local(DVec3::new(x, y, z_b));
    };
    let mut s = 0.0;
    let mut forward = true;
    let mut zc = z_from;
    let mut guard = 0;
    while zc > z_to + 1e-9 && guard < 10_000 {
        guard += 1;
        let end = if forward { total } else { 0.0 };
        let avail = (end - s).abs();
        let need = (zc - z_to) / slope;
        let step = avail.min(need);
        if step < 1e-9 {
            forward = !forward;
            continue;
        }
        let s_next = if forward { s + step } else { s - step };
        let z_next = if step >= need - 1e-12 { z_to } else { zc - step * slope };
        walk(b, s, s_next, zc, z_next);
        s = s_next;
        zc = z_next;
        if (s - end).abs() < 1e-9 {
            forward = !forward;
        }
    }
    if s > 1e-9 {
        walk(b, s, 0.0, z_to, z_to);
    }
    true
}

/// A closed loop restarted at its point nearest to `p` (inserted on the
/// nearest segment); same orientation, same closing convention as the input.
pub(crate) fn start_loop_near(loop_xy: &[(f64, f64)], p: (f64, f64)) -> Vec<(f64, f64)> {
    let closed = loop_xy.len() > 2 && loop_xy.first() == loop_xy.last();
    let mut ring: Vec<(f64, f64)> = loop_xy.to_vec();
    if closed {
        ring.pop();
    }
    let n = ring.len();
    if n < 2 {
        return loop_xy.to_vec();
    }
    let mut best = (f64::MAX, 0usize, ring[0]);
    for i in 0..n {
        let (a, c) = (ring[i], ring[(i + 1) % n]);
        let (dx, dy) = (c.0 - a.0, c.1 - a.1);
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 1e-18 { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
        let q = (a.0 + t * dx, a.1 + t * dy);
        let d = (q.0 - p.0).plane_len(q.1 - p.1);
        if d < best.0 - 1e-9 {
            best = (d, i, q);
        }
    }
    let (_, i, q) = best;
    let mut out = vec![q];
    for k in 1..=n {
        let v = ring[(i + k) % n];
        if (v.0 - q.0).plane_len(v.1 - q.1) > 1e-9 {
            out.push(v);
        }
    }
    if closed || (out.first() != out.last()) {
        out.push(q);
    }
    out
}

fn contour_loop_xy(job: &ToolpathJobSpec, b: &PathBuilder, offset: f64) -> Result<Vec<(f64, f64)>, ToolpathGenError> {
    let poly = &job.feature.boundary_polyline;
    if poly.len() >= 3 {
        let local: Vec<(f64, f64)> = poly
            .iter()
            .map(|p| {
                let d = *p - b.frame.origin;
                (d.dot(b.frame.x), d.dot(b.frame.y))
            })
            .collect();
        // The contour of an opening: the tool centre runs inside it (the
        // chords of a curved outline lie inside the curve, away from the
        // wall). Too narrow for the tool: nothing left.
        if job.feature.inner_contour {
            let off = largest_ring(super::poly_offset::offset_closed_xy_inward_multi(&local, -offset));
            return if off.len() >= 3 {
                Ok(off)
            } else {
                Err(ToolpathGenError::InvalidContour(t!("toolpath_gen.tool_not_fit_opening").into()))
            };
        }
        // M69: the outline is a polygon with its vertices on the true curve;
        // between two vertices the curve bulges out by the chord sagitta.
        // Keep the tool that much further away (never into the part).
        let offset = offset + polyline_max_sagitta(&local);
        // M45: cleaned offset — where a notch is narrower than the tool the raw
        // miter offset loops into the part; the reverse loop is dropped here.
        let off = largest_ring(offset_closed_xy_multi(&local, offset));
        if off.len() >= 3 {
            return Ok(off);
        }
    }
    // A rectangle instead of the outline would be another contour: only for
    // sizes the user entered.
    if !poly.is_empty() || !explicit_pocket_rect_allowed(job) {
        return Err(ToolpathGenError::InvalidContour(
            if poly.len() < 3 {
                t!("toolpath_gen.contour_line_missing").into()
            } else {
                t!("toolpath_gen.tool_not_fit_contour").into()
            },
        ));
    }
    let (hx, hy) = half_extents(job, &b.frame);
    let rect = vec![(hx, -hy), (hx, hy), (-hx, hy), (-hx, -hy)];
    let off = offset_closed_xy(&rect, offset);
    if off.len() >= 3 {
        return Ok(off);
    }
    let ox = hx + offset;
    let oy = hy + offset;
    Ok(vec![(ox, -oy), (ox, oy), (-ox, oy), (-ox, -oy), (ox, -oy)])
}

/// Stock an outer contour leaves in notches of the outline too narrow for the
/// cutter [mm]: how far the middle of an outline edge stays from the tool on
/// its loop. (The round in a corner the tool reaches from both sides is no
/// notch: both edges are cut.)
pub(crate) fn contour_notch_left(job: &ToolpathJobSpec, b: &PathBuilder) -> Option<f64> {
    /// Shorter edges are chords of a curve or a fillet [mm].
    const MIN_EDGE_MM: f64 = 0.5;
    const TOL_MM: f64 = 0.1;
    if job.feature.inner_contour || job.feature.boundary_polyline.len() < 3 {
        return None;
    }
    let local: Vec<(f64, f64)> = job
        .feature
        .boundary_polyline
        .iter()
        .map(|p| {
            let d = *p - b.frame.origin;
            (d.dot(b.frame.x), d.dot(b.frame.y))
        })
        .collect();
    let r = tool_radius(job);
    let lp = contour_loop_xy(job, b, r).ok()?;
    let reach = r + polyline_max_sagitta(&local) + TOL_MM;
    let n = local.len();
    (0..n)
        .map(|i| (local[i], local[(i + 1) % n]))
        .filter(|(p, q)| (q.0 - p.0).plane_len(q.1 - p.1) >= MIN_EDGE_MM)
        .map(|(p, q)| super::poly_offset::dist_point_to_poly_boundary(0.5 * (p.0 + q.0), 0.5 * (p.1 + q.1), &lp) - reach + TOL_MM)
        .filter(|d| *d > TOL_MM)
        .reduce(f64::max)
}

/// M69 — largest chord sagitta of a closed polyline sampled from a curve:
/// at gently turning vertices (turn < 30°; sharper ones are real corners)
/// the local radius is ρ ≈ c / (2·sin(θ/2)), the sagitta c²/(8ρ) = c·sin(θ/2)/4.
pub(super) fn polyline_max_sagitta(pts: &[(f64, f64)]) -> f64 {
    let mut ring = pts.to_vec();
    if ring.len() > 1 && ring.first() == ring.last() {
        ring.pop();
    }
    let n = ring.len();
    if n < 3 {
        return 0.0;
    }
    let mut best = 0.0_f64;
    for i in 0..n {
        let (a, p, c) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
        let (e1, e2) = ((p.0 - a.0, p.1 - a.1), (c.0 - p.0, c.1 - p.1));
        let (l1, l2) = (e1.0.plane_len(e1.1), e2.0.plane_len(e2.1));
        if l1 < 1e-9 || l2 < 1e-9 {
            continue;
        }
        let cos_t = ((e1.0 * e2.0 + e1.1 * e2.1) / (l1 * l2)).clamp(-1.0, 1.0);
        let theta = cos_t.acos();
        if theta < 1e-6 || theta > 30f64.to_radians() {
            continue;
        }
        // The chord of the curve is the shorter edge: a straight edge that
        // runs on from an arc turns only by the arc's own step there and is no
        // chord (taking the longer edge set a 68 mm side of a plate with R6
        // corners 0.95 mm off the wall — the part stayed that much oversize).
        // Circular segment of chord L, central angle θ: h = R(1 − cos θ/2),
        // R = L / (2 sin θ/2) → h = L/2 · tan θ/4.
        best = best.max(0.5 * l1.min(l2) * (0.25 * theta).tan());
    }
    best
}

/// Rectangle from typed sizes only. Imported AABB / unknown provenance is refused.
fn explicit_pocket_rect_allowed(job: &ToolpathJobSpec) -> bool {
    use crate::cam::feature::{DimensionOrigin, explicit_dims_plausible};
    job.feature.dimension_origin == DimensionOrigin::ExplicitUser
        && job.feature.imported_dimension_origin == DimensionOrigin::Unknown
        && explicit_dims_plausible(
            job.feature.primary,
            job.feature.secondary,
            job.feature.depth,
        )
}

/// Slot: passes along primary length at stepdowns (floor-origin axial).
pub(crate) fn slot_pass(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&HeightField>,
) -> Result<(), ToolpathGenError> {
    let (hx, _hy) = half_extents(job, &b.frame);
    let r = tool_radius(job);
    let sd = stepdown(job);
    let (z_stock_top, z_final) = floor_origin_axial_range(job, b);
    let retract = floor_origin_retract(job, b);
    let (x0, x1) = (-hx + r, hx - r);
    if x1 <= x0 {
        return Err(ToolpathGenError::InvalidContour(t!(
            "toolpath_gen.slot_too_short",
            d = format!("{:.2}", 2.0 * r),
            length = format!("{:.2}", 2.0 * hx)
        )));
    }
    // Start at the slot end nearer to the work zero.
    let (x0, x1) = if b.frame.local(job.wcs.origin).x > 0.0 { (x1, x0) } else { (x0, x1) };
    // M46: start at the highest remaining material over the slot (facing etc.
    // already removed the stock above it); unknown → the stock top.
    let line = [(x0, 0.0), (x1, 0.0)];
    let z_top = match rest.and_then(|hf| rest_top_under(b, hf, &sample_polyline(&line, (r * 0.5).max(0.5)), r)) {
        Some(t) => t.min(z_stock_top).max(z_final),
        None => z_stock_top,
    };
    let approach_z = z_top + 0.2;
    let wall_rings = slot_wall_rings(job, &b.frame, r);

    // M36: no vertical entry. Down to the slot top in air, then every layer is
    // entered by a ramp along the slot. M66: back-and-forth ramp ≤ 1:10
    // (also short slots: a single pass over the length was too steep there),
    // ending at x0 at layer depth; then a full pass x0 → x1 → x0 at depth.
    b.rapid_local(DVec3::new(x0, 0.0, retract));
    b.rapid_local(DVec3::new(x0, 0.0, approach_z));
    b.feed_local(DVec3::new(x0, 0.0, z_top));
    // M73: entry per the operation — Rampe (once over the whole length when
    // that is not steeper than the slope), Helix (slot wider than the tool),
    // else the back-and-forth ramp.
    let (_, hy_slot) = half_extents(job, &b.frame);
    let helix_r = (hy_slot - r) * 0.9;
    let slope = b.slope_or(super::links::RAMP_SLOPE);
    let mut z = z_top;
    loop {
        let z_from = z;
        z = next_layer(z, sd, z_final);
        match job.lead_in {
            crate::cam::operations::LeadStrategy::Ramp if (z_from - z) <= slope * (x1 - x0).abs() + 1e-9 => {
                b.begin_entry();
                b.feed_local(DVec3::new(x1, 0.0, z));
                b.end_entry();
                b.feed_local(DVec3::new(x0, 0.0, z));
            }
            crate::cam::operations::LeadStrategy::Helix if helix_r >= 0.25 * r && 2.0 * helix_r <= (x1 - x0).abs() => {
                // Centred one radius in from the slot end: the circle stays
                // inside the slot.
                let cx = x0 + helix_r * (x1 - x0).signum();
                b.feed_local(DVec3::new(cx + helix_r, 0.0, z_from));
                helix_down_about(b, cx, 0.0, helix_r, z_from, z);
                b.feed_local(DVec3::new(x0, 0.0, z));
            }
            _ => row_ramp_entry(b, x0, x1, 0.0, z_from, z),
        }
        b.feed_local(DVec3::new(x1, 0.0, z));
        b.feed_local(DVec3::new(x0, 0.0, z));
        // A cutter narrower than the slot widens it on this layer: rings
        // inside out to the walls, then back to the start of the next ramp
        // (inside the slot just cleared).
        if !wall_rings.is_empty() {
            for ring in &wall_rings {
                let (cx, cy) = b.last_local().map(|p| (p.x, p.y)).unwrap_or((x0, 0.0));
                for (x, y) in ring_from_nearest(ring, cx, cy) {
                    b.feed_local(DVec3::new(x, y, z));
                }
            }
            b.feed_local(DVec3::new(x0, 0.0, z));
        }
        if (z - z_final).abs() < 1e-9 {
            break;
        }
    }
    b.rapid_local(DVec3::new(x0, 0.0, retract));
    Ok(())
}

/// Least room [mm] between the cutter and each slot wall for the slot to be
/// widened by rings (else the centre line alone makes the slot).
const SLOT_WIDEN_MIN_MM: f64 = 0.02;

/// Rings that widen a slot milled with a cutter narrower than the slot,
/// inside out, counter-clockwise (climb with M3), the last one on the walls.
/// The centre pass clears ±R about the middle; each ring is at most the
/// stepover further out, the roughing ones up to the wall allowance of
/// `job.finish` (wall passes × ae), then the finishing ones `ae` closer each.
/// Empty when the cutter is as wide as the slot or the slot is milled by a
/// ball (round bottom: the ball forms it).
fn slot_wall_rings(job: &ToolpathJobSpec, frame: &crate::cam::cut_frame::CutFrame, r: f64) -> Vec<Vec<(f64, f64)>> {
    if job.tool.kind == crate::cam::tool::ToolKind::BallMill {
        return Vec::new();
    }
    let (_, hy) = half_extents(job, frame);
    if hy - r < SLOT_WIDEN_MIN_MM {
        return Vec::new();
    }
    let local: Vec<(f64, f64)> = if job.feature.boundary_polyline.len() >= 3 {
        job.feature.boundary_polyline.iter().map(|p| frame.local_xy(*p)).collect()
    } else {
        let (hx, hy) = half_extents(job, frame);
        vec![(hx, -hy), (hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)]
    };
    let so = stepover(job).min(2.0 * r * 0.9).max(0.05);
    // Wall finishing: the allowance left by the roughing rings (never more
    // than the room beside the cutter), taken off in passes of ae.
    let (passes, ae) = (job.finish.wall_passes, job.finish.wall_step.max(0.0));
    let aw = if passes > 0 && ae > 1e-6 {
        (passes as f64 * ae).min(hy - r - SLOT_WIDEN_MIN_MM).max(0.0)
    } else {
        0.0
    };
    let finish: Vec<f64> = if aw > 1e-9 {
        let step = aw / passes as f64;
        (1..=passes).map(|k| r + (passes - k) as f64 * step).collect()
    } else {
        Vec::new()
    };
    // Roughing offsets from the wall: R + allowance and further in until
    // the ring meets what the centre pass cleared.
    let mut offsets = vec![r + aw];
    let mut d = r + aw;
    while hy - d - r > r + 1e-6 {
        d = (d + so).min(hy - 2.0 * r);
        offsets.push(d);
    }
    offsets.reverse();
    offsets.extend(finish.iter().filter(|&&f| f < r + aw - 1e-9));
    offsets
        .iter()
        .map(|&d| largest_ring(offset_closed_xy_inward_multi(&local, -d)))
        .filter(|ring| !ring.is_empty())
        .map(|mut ring| {
            if polygon::signed_area(&ring) < 0.0 {
                ring.reverse();
            }
            ring
        })
        .collect()
}

/// A closed ring walked once round from its vertex nearest (x, y), ending
/// where it started.
fn ring_from_nearest(ring: &[(f64, f64)], x: f64, y: f64) -> Vec<(f64, f64)> {
    let mut pts: Vec<(f64, f64)> = ring.to_vec();
    if pts.len() > 1 && pts.first() == pts.last() {
        pts.pop();
    }
    if pts.is_empty() {
        return pts;
    }
    let start = (0..pts.len())
        .min_by(|&a, &b| {
            let da = (pts[a].0 - x).plane_len(pts[a].1 - y);
            let db = (pts[b].0 - x).plane_len(pts[b].1 - y);
            da.total_cmp(&db)
        })
        .unwrap_or(0);
    pts.rotate_left(start);
    pts.push(pts[0]);
    pts
}

/// M70 — smallest allowed helix circle radius as a share of the tool radius
/// for a cutter that does not cut over centre (its centre must not run over
/// uncut material at the hole centre).
pub const HELIX_BORE_MIN_RING_SHARE: f64 = 0.25;

/// M70 — helix boring with a milling cutter at the hole centre (local 0,0).
/// Per level: helix on the innermost ring down by at most
/// min(stepdown, ½·ring radius − slack) — the entry guard allows a descent of
/// ¼ of the lateral extent (ring diameter) — then a flat full turn (resets
/// the descent), then flat rings outwards (radial step ≤ stepover) up to the
/// hole wall (tool centre at hole radius − R). Ends in the hole centre and
/// retracts. Hole Ø from the feature; no axial plunge anywhere.
/// Bohrungsgrund planen: the helix starts this far above the depth from
/// which the drilled bore is no longer full Ø [mm].
pub(crate) const BORE_FLOOR_START_MM: f64 = 0.3;

pub(crate) fn helix_bore(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&HeightField>,
) -> Result<(), ToolpathGenError> {
    let r = tool_radius(job);
    let hole_r = 0.5 * job.feature.primary;
    let outer = hole_r - r;
    if outer < 0.05 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    // M81: also the tool's minimum helix Ø (Dh ≥ min ratio · Dc).
    let min_ring = if job.tool.may_enter_axially() { 0.05 } else { HELIX_BORE_MIN_RING_SHARE * r }
        .max(crate::cam::entry_calc::min_helix_path_r(&job.tool));
    if outer < min_ring - 1e-9 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    // Innermost ring: as small as allowed but covering the centre (< R).
    let r1 = outer.min(r * 0.9).max(min_ring);
    let so = stepover(job).max(0.05).min(r);
    let mut rings = vec![r1];
    let mut ring = r1;
    while ring + 1e-9 < outer {
        ring = (ring + so).min(outer);
        rings.push(ring);
    }
    let clear = clearance(job);
    let total = cut_depth(job).max(0.5);
    // Bohrungsgrund planen: the bore is open down to `start_depth` (drilled);
    // the tool goes down its middle and starts the helix just above.
    let opened = job.start_depth.filter(|s| *s > 0.0 && *s < total).map(|s| -(s - BORE_FLOOR_START_MM).max(0.0));
    let z0 = match opened {
        Some(z) => z,
        None => rest
            .and_then(|hf| rest_top_under(b, hf, &[(0.0, 0.0)], hole_r))
            .map(|t| t.min(clear - 0.5).max(-total + 0.05))
            .unwrap_or(0.0),
    };
    // M81: per level ≤ stepdown (the helix is judged by ramping angle and Ø).
    let dz_max = stepdown(job).max(0.05);
    // Every turn starts on the local X axis; with radius compensation at the
    // control on alternating ends of it: from ring to ring in a half circle
    // that touches both (no corner the correction could not follow).
    let circle = |b: &mut PathBuilder, rr: f64, z: f64, side: f64| {
        let n = super::circle_steps(rr, 2.0 * PI, 24);
        // M81: tool-centre feed of the internal circle.
        b.begin_circle(rr);
        for i in 1..=n {
            let a = 2.0 * PI * i as f64 / n as f64;
            b.feed_local(DVec3::new(side * rr * a.cos(), side * rr * a.sin(), z));
        }
        b.end_circle();
    };
    let to_ring = |b: &mut PathBuilder, from: f64, to: f64, z: f64, side: f64| -> f64 {
        if !job.cutter_comp {
            b.feed_local(DVec3::new(to, 0.0, z));
            return side;
        }
        let (c, rr) = (0.5 * (from - to), 0.5 * (from + to));
        let n = super::circle_steps(rr, PI, 12);
        b.begin_circle(rr);
        for i in 1..=n {
            let a = PI * i as f64 / n as f64;
            b.feed_local(DVec3::new(side * (c + rr * a.cos()), side * rr * a.sin(), z));
        }
        b.end_circle();
        -side
    };
    let mut side = 1.0;
    if opened.is_some() {
        b.rapid_local(DVec3::new(0.0, 0.0, clear));
        b.rapid_local(DVec3::new(0.0, 0.0, z0));
        b.feed_local(DVec3::new(r1, 0.0, z0));
    } else {
        b.rapid_local(DVec3::new(r1, 0.0, clear));
        b.rapid_local(DVec3::new(r1, 0.0, z0 + 0.5));
        b.feed_local(DVec3::new(r1, 0.0, z0));
    }
    let mut z = z0;
    let z_end = -total;
    while z > z_end + 1e-9 {
        let next = next_layer(z, dz_max, z_end);
        // Helix on r1: slope ≤ RAMP_SLOPE, whole turns ending at angle 0.
        let drop = z - next;
        let turns = (drop / b.slope_or(super::links::RAMP_SLOPE) / (2.0 * PI * r1)).ceil().max(1.0);
        let per_turn = super::circle_steps(r1, 2.0 * PI, 24);
        let steps = turns as usize * per_turn;
        b.begin_entry();
        b.begin_circle(r1);
        for i in 1..=steps {
            let t = i as f64 / steps as f64;
            let a = 2.0 * PI * turns * t;
            b.feed_local(DVec3::new(side * r1 * a.cos(), side * r1 * a.sin(), z - drop * t));
        }
        b.end_circle();
        b.end_entry();
        // Flat turn at depth, then rings outwards (each from the last angle 0).
        circle(b, r1, next, side);
        let mut on = r1;
        for &rr in rings.iter().skip(1) {
            side = to_ring(b, on, rr, next, side);
            circle(b, rr, next, side);
            on = rr;
        }
        if rings.len() > 1 {
            side = to_ring(b, on, r1, next, side);
        }
        z = next;
    }
    // Leave through the cleared hole.
    to_ring(b, r1, 0.0, z_end, side);
    b.rapid_local(DVec3::new(0.0, 0.0, clear));
    Ok(())
}

/// Gewindefräsen: the helical ride of [`crate::cam::thread::ride`] at the
/// feature's axis (local (0, 0), top at z 0), feed scaled to the tool
/// centre. Named refusals (tool too wide, neck, reach, pitch) come from
/// the ride.
pub(crate) fn thread_mill(job: &ToolpathJobSpec, b: &mut PathBuilder) -> Result<(), ToolpathGenError> {
    use crate::cam::thread;
    let site = thread::site_of(job.feature.kind, job.feature.primary, cut_depth(job), job.feature.hole_kind);
    let t = job.thread.resolve(&site).map_err(ToolpathGenError::InvalidContour)?;
    let pts = thread::ride(&t, &site, &thread::tool_of(&job.tool), clearance(job)).map_err(ToolpathGenError::InvalidContour)?;
    for p in pts {
        if p.feed {
            b.set_feed_scale(p.feed_factor);
            b.feed_local(p.p);
        } else {
            b.end_circle();
            b.rapid_local(p.p);
        }
    }
    b.end_circle();
    let starts = if t.starts > 1 { t!("toolpath_gen.thread_starts", n = t.starts) } else { String::new() };
    b.notes.push(t!(
        "toolpath_gen.thread_note",
        des = t.designation(),
        side = if t.internal { t!("toolpath_gen.thread_internal") } else { t!("toolpath_gen.thread_external") },
        hand = if t.right_hand { t!("toolpath_gen.thread_right") } else { t!("toolpath_gen.thread_left") },
        len = format!("{:.1}", t.length),
        depth = format!("{:.3}", t.depth),
        passes = t.passes,
        starts = starts
    ));
    if let Some(n) = thread::npt_crest_note(&t, &site) {
        b.notes.push(n);
    }
    Ok(())
}

/// Peck drilling along local −Z at feature center.
///
/// One operation = one tool: the whole depth is drilled with the operation's
/// tool. Wider steps (`hole_steps`) are separate operations; a step narrower
/// than the drill is refused, the drill would cut into the part.
/// Rapid back into the hole between pecks: this far above the depth
/// reached [mm].
pub(crate) const PECK_BACK_MM: f64 = 0.2;

pub(crate) fn drill_peck(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&HeightField>,
) -> Result<(), ToolpathGenError> {
    let clear = clearance(job);
    // M36: never peck deeper than the configured stepdown (was clamped up to 0.5).
    let peck = stepdown(job).max(0.05);
    let total = cut_depth(job).max(0.5);

    for s in job.feature.hole_steps.iter().filter(|s| s.depth.abs() > 1e-6) {
        if s.diameter > 1e-6 && job.tool.diameter > s.diameter + 0.05 {
            return Err(ToolpathGenError::KeepOutCollision(t!(
                "toolpath_gen.drill_wider_than_step",
                d = format!("{:.2}", job.tool.diameter),
                step = format!("{:.2}", s.diameter)
            )));
        }
    }
    let floor = -job
        .feature
        .hole_steps
        .iter()
        .map(|s| s.depth.abs())
        .fold(total, f64::max);

    // M46: peck from the remaining material over the hole (a milled
    // counterbore left air above, unfaced stock lies higher); unknown → the
    // hole top as before.
    let z0 = rest
        .and_then(|hf| rest_top_under(b, hf, &[(0.0, 0.0)], (job.tool.diameter * 0.5).max(0.05)))
        .map(|t| t.min(clear - 0.5).max(floor + 0.05))
        .unwrap_or(0.0);

    // As LinuxCNC's G83 (see `drill_cycle`): pecks counted from the R
    // plane 0.5 mm above the material, each the previous less the peck;
    // between them rapid out to R and back to 0.2 mm above the depth
    // reached; the export can write it as one cycle.
    let r = z0 + 0.5;
    b.rapid_local(DVec3::new(0.0, 0.0, clear));
    b.rapid_local(DVec3::new(0.0, 0.0, r));
    let mut d = r - peck;
    while d > floor + 1e-9 {
        b.feed_local(DVec3::new(0.0, 0.0, d));
        b.rapid_local(DVec3::new(0.0, 0.0, r));
        b.rapid_local(DVec3::new(0.0, 0.0, d + PECK_BACK_MM));
        d -= peck;
    }
    b.feed_local(DVec3::new(0.0, 0.0, floor));
    // Back to the start height (the cycle's G98 retract).
    b.rapid_local(DVec3::new(0.0, 0.0, clear));
    Ok(())
}

/// Reiben: rapid over the bore, at feed down to its depth in one pass and
/// at feed back out (a rapid retract would scratch the reamed wall), then
/// rapid up. The reamer needs the pre-drilled bore — the engagement guard
/// judges its core like any plunge (only the allowance ring is the cut).
pub(crate) fn ream_pass(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&HeightField>,
) -> Result<(), ToolpathGenError> {
    if job.tool.kind != crate::cam::tool::ToolKind::Reamer {
        return Err(ToolpathGenError::KeepOutCollision(t!(
            "toolpath_gen.ream_needs_reamer",
            kind = job.tool.kind.label()
        )));
    }
    let clear = clearance(job);
    let total = cut_depth(job).max(0.5);
    for s in job.feature.hole_steps.iter().filter(|s| s.depth.abs() > 1e-6) {
        if s.diameter > 1e-6 && job.tool.diameter > s.diameter + crate::cam::reaming::SIZE_TOL_MM {
            return Err(ToolpathGenError::KeepOutCollision(t!(
                "toolpath_gen.drill_wider_than_step",
                d = format!("{:.2}", job.tool.diameter),
                step = format!("{:.2}", s.diameter)
            )));
        }
    }
    let steps = job.feature.hole_steps.iter().map(|s| s.depth.abs()).fold(total, f64::max);
    // A set depth limits the steps too (a blind hole: down to where the
    // drilled bore has its full Ø, see `blind_full_bore_depth`).
    let floor = -if job.depth > 1e-6 { steps.min(job.depth) } else { steps };
    // Start just above the material left over the bore (as the drill).
    let z0 = rest
        .and_then(|hf| rest_top_under(b, hf, &[(0.0, 0.0)], (job.tool.diameter * 0.5).max(0.05)))
        .map(|t| t.min(clear - 1.0).max(floor + 0.05))
        .unwrap_or(0.0);
    let start = (z0 + 1.0).min(clear);
    b.rapid_local(DVec3::new(0.0, 0.0, clear));
    b.rapid_local(DVec3::new(0.0, 0.0, start));
    b.feed_local(DVec3::new(0.0, 0.0, floor));
    b.feed_local(DVec3::new(0.0, 0.0, start));
    b.rapid_local(DVec3::new(0.0, 0.0, clear));
    Ok(())
}

/// Zentrieren: rapid over the hole to 0.5 mm above the material left there,
/// at feed down to the spot depth below it, rapid back to the start height
/// (as G81; see `center_drilling` for the depth).
pub(crate) fn center_pass(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&HeightField>,
) -> Result<(), ToolpathGenError> {
    use crate::cam::center_drilling as cd;
    if job.tool.kind != crate::cam::tool::ToolKind::CenterDrill {
        return Err(ToolpathGenError::KeepOutCollision(t!(
            "toolpath_gen.center_needs_center_drill",
            kind = job.tool.kind.label()
        )));
    }
    let clear = clearance(job);
    let spot = cd::depth_with(job.depth, &job.tool, job.feature.primary, job.feature.depth, &job.feature.hole_steps);
    // What it meets: a pilot drill's cone is no wider than the bore.
    let bore = cd::bore_of(job.feature.primary, &job.feature.hole_steps);
    let wide = if job.tool.centre.is_some() && bore > 1e-6 { bore.min(job.tool.diameter) } else { job.tool.diameter };
    let total = cut_depth(job).max(spot);
    let z0 = rest
        .and_then(|hf| rest_top_under(b, hf, &[(0.0, 0.0)], (wide * 0.5).max(0.05)))
        .map(|t| t.min(clear - 0.5).max(-total))
        .unwrap_or(0.0);
    let r = z0 + 0.5;
    b.rapid_local(DVec3::new(0.0, 0.0, clear));
    b.rapid_local(DVec3::new(0.0, 0.0, r));
    b.feed_local(DVec3::new(0.0, 0.0, z0 - spot));
    b.rapid_local(DVec3::new(0.0, 0.0, clear));
    Ok(())
}

/// Gewindebohren: rapid above the core hole, in at rpm × pitch to the tip
/// depth (full thread + lead chamfer, see `tapping`), spindle reversed,
/// out at the same feed to the start, spindle forward again. One path for
/// both machines: the export writes it as `G33.1` (spindle encoder) or as
/// it stands (floating tap holder).
pub(crate) fn tap_pass(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    rest: Option<&HeightField>,
) -> Result<(), ToolpathGenError> {
    use crate::cam::tapping as tp;
    use crate::cam::toolpath::{MoveRole, SpindleState};
    if job.tool.kind != crate::cam::tool::ToolKind::Tap {
        return Err(ToolpathGenError::KeepOutCollision(t!(
            "toolpath_gen.tap_needs_tap",
            kind = job.tool.kind.label()
        )));
    }
    let clear = clearance(job);
    let hole = job.feature.hole_steps.iter().map(|s| s.depth.abs()).fold(job.feature.depth.max(0.0), f64::max);
    let (t, _) = tp::resolve(&job.thread, job.feature.kind, job.feature.primary, hole, job.feature.hole_kind)
        .map_err(ToolpathGenError::KeepOutCollision)?;
    if !tp::tap_fits(&job.tool, t.nominal, t.pitch) {
        return Err(ToolpathGenError::KeepOutCollision(t!(
            "tapping.tap_size",
            tool = job.tool.name,
            d = format!("{:.2}", job.tool.diameter),
            p = format!("{:.3}", job.tool.thread_pitch),
            des = t.designation()
        )));
    }
    let rpm = b.spindle_rpm();
    if rpm <= 0.0 {
        return Err(ToolpathGenError::KeepOutCollision(t!("tapping.no_rpm").into()));
    }
    // A blind hole: down to where the drilled core has its full Ø (set
    // depth, see `blind_full_bore_depth`); a through hole: its depth.
    let limit = if job.depth > 1e-6 { job.depth.min(hole) } else { hole };
    let tip = tp::tip_depth(t.length, t.pitch).min(limit).min(job.tool.usable_depth());
    let full = tip - tp::LEAD_PITCHES * t.pitch;
    if full <= 0.0 {
        return Err(ToolpathGenError::KeepOutCollision(t!(
            "tapping.no_full_thread",
            depth = format!("{tip:.2}"),
            lead = format!("{:.2}", tp::LEAD_PITCHES * t.pitch)
        )));
    }
    if full + 0.01 < t.length {
        b.notes.push(t!(
            "tapping.thread_shortened",
            full = format!("{full:.2}"),
            len = format!("{:.2}", t.length),
            lead = format!("{:.2}", tp::LEAD_PITCHES * t.pitch)
        ));
    }
    // Start the R plane above the material left over the hole.
    let z0 = rest
        .and_then(|hf| rest_top_under(b, hf, &[(0.0, 0.0)], (job.tool.diameter * 0.5).max(0.05)))
        .map(|z| z.min(clear - tp::START_ABOVE_MM).max(-tip + 0.05))
        .unwrap_or(0.0);
    let start = (z0 + tp::START_ABOVE_MM).min(clear);
    b.set_feed(rpm * t.pitch);
    b.rapid_local(DVec3::new(0.0, 0.0, clear));
    b.rapid_local(DVec3::new(0.0, 0.0, start));
    b.push_local_role(DVec3::new(0.0, 0.0, -tip), MotionType::Feed, MoveRole::Cut);
    b.set_spindle_dir(SpindleState::Ccw);
    b.push_local_role(DVec3::new(0.0, 0.0, start), MotionType::Feed, MoveRole::Retract);
    b.set_spindle_dir(SpindleState::Cw);
    b.rapid_local(DVec3::new(0.0, 0.0, clear));
    Ok(())
}

/// Radius of the tool centre's helix of [`helix_entry`] [mm].
fn helix_entry_radius(job: &ToolpathJobSpec) -> f64 {
    (tool_radius(job) * 0.6).max(0.5)
}

/// Does the cutter on the helix of [`helix_entry`] stay within the walls of
/// the pocket (as closely as the part check looks)? `true` without outline.
pub(crate) fn helix_fits_pocket(job: &ToolpathJobSpec, b: &PathBuilder) -> bool {
    let ring: Vec<(f64, f64)> = job
        .feature
        .boundary_polyline
        .iter()
        .map(|p| {
            let d = *p - b.frame.origin;
            (d.dot(b.frame.x), d.dot(b.frame.y))
        })
        .collect();
    if ring.len() < 3 {
        return true;
    }
    let need = tool_radius(job) + helix_entry_radius(job) - crate::geometry::tolerances::PART_LATERAL_TOL_MM;
    super::region::point_in_poly(0.0, 0.0, &ring) && super::poly_offset::dist_point_to_poly_boundary(0.0, 0.0, &ring) >= need
}

/// Helix entry into pocket center down to `z_target`.
pub(crate) fn helix_entry(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    z_target: f64,
) -> Result<(), ToolpathGenError> {
    b.begin_entry();
    b.begin_circle(helix_entry_radius(job));
    let r = helix_entry_inner(job, b, z_target);
    b.end_circle();
    b.end_entry();
    r
}

fn helix_entry_inner(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    z_target: f64,
) -> Result<(), ToolpathGenError> {
    let (z_start, clear) = entry_start_levels(job, b);
    let r = helix_entry_radius(job);
    // M81: pitch = π(Dh − Dc)·tan α = 2πr·tan α (Tungaloy) at the tool's
    // ramping angle.
    let slope = b.slope_or(super::links::RAMP_SLOPE);
    let turns = 2.0_f64.max(((z_start - z_target) / (slope * 2.0 * PI * r)).ceil());
    let steps = (turns as usize * super::circle_steps(r, 2.0 * PI, 16)).clamp(16, 200_000);

    let role = entry_role(job);
    entry_approach(job, b, r, 0.0, z_start, clear);
    for i in 0..=steps {
        let t = i as f64 / steps as f64;
        let ang = t * turns * 2.0 * PI;
        let z = z_start + t * (z_target - z_start);
        b.push_local_role(
            DVec3::new(r * ang.cos(), r * ang.sin(), z),
            MotionType::Feed,
            role(MoveRole::Plunge),
        );
    }
    Ok(())
}

/// Roles for entry moves: only floor-origin entries are proven to rapid above
/// all stock (`z_top` bounds it); face-origin entries keep `Unspecified`.
fn entry_role(job: &ToolpathJobSpec) -> impl Fn(MoveRole) -> MoveRole {
    let floor = uses_floor_origin_axial(job);
    move |r| if floor { r } else { MoveRole::Unspecified }
}

/// Entry start level and rapid level in the CutFrame (local Z).
///
/// Face-origin frames (z=0 at the cut surface): start 0.2 above it, rapid at
/// clearance. Floor-origin frames (pocket/slot, z=0 on the floor, material
/// above): start 0.2 above the stock top `z_top` and rapid at the stock-aware
/// retract — otherwise the entry rapids into material just above the floor and
/// then feeds *upwards* to the first cut plane.
fn entry_start_levels(job: &ToolpathJobSpec, b: &PathBuilder) -> (f64, f64) {
    if uses_floor_origin_axial(job) {
        let (z_top, _) = floor_origin_axial_range(job, b);
        (z_top + 0.2, floor_origin_retract(job, b))
    } else {
        (0.2, clearance(job))
    }
}

/// Rapid down to the entry start `z_start` — but rapids stay above the
/// stock top (+0.2 mm): a start lowered to the material left (2026-12-05)
/// is reached by feed from there (the material height is measured, the
/// stock box is certain).
fn entry_approach(job: &ToolpathJobSpec, b: &mut PathBuilder, x: f64, y: f64, z_start: f64, clear: f64) {
    let role = entry_role(job);
    let rapid_z = if uses_floor_origin_axial(job) {
        (floor_origin_stock_top(job, b) + 0.2).min(clear).max(z_start)
    } else {
        z_start
    };
    b.push_local_role(DVec3::new(x, y, clear), MotionType::Rapid, role(MoveRole::RapidTraverse));
    b.push_local_role(DVec3::new(x, y, rapid_z), MotionType::Rapid, role(MoveRole::Approach));
    if rapid_z > z_start + 1e-9 {
        b.push_local_role(DVec3::new(x, y, z_start), MotionType::Feed, MoveRole::Approach);
    }
}

/// Linear ramp entry along +X.
pub(crate) fn ramp_entry(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    z_target: f64,
) -> Result<(), ToolpathGenError> {
    b.begin_entry();
    let r = ramp_entry_inner(job, b, z_target);
    b.end_entry();
    r
}

fn ramp_entry_inner(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    z_target: f64,
) -> Result<(), ToolpathGenError> {
    let (z_start, clear) = entry_start_levels(job, b);
    let (hx, _) = half_extents(job, &b.frame);
    let r = tool_radius(job);
    let x0 = (-hx + r).min(0.0);
    let x1 = (hx - r).max(0.0).max(x0 + 1.0);

    let role = entry_role(job);
    entry_approach(job, b, x0, 0.0, z_start, clear);
    b.push_local_role(
        DVec3::new(x1, 0.0, z_target),
        MotionType::Feed,
        role(MoveRole::Plunge),
    );
    Ok(())
}

#[cfg(test)]
mod face_layer_tests {
    use super::{FaceLayer, face_layers};

    /// Three rooms Ø13, Ø20 and Ø13 for a cutter Ø12 with a helix of radius 3:
    /// only the first has no way in; the last stands open to the air.
    #[test]
    fn a_narrow_place_has_no_way_in() {
        let ring = |x: f64, d: f64| -> Vec<(f64, f64)> {
            (0..64).map(|i| i as f64 * std::f64::consts::TAU / 64.0).map(|a| (x + 0.5 * d * a.cos(), 0.5 * d * a.sin())).collect()
        };
        let region = [ring(0.0, 13.0), ring(40.0, 20.0), ring(80.0, 13.0)];
        let material = [vec![(-20.0, -20.0), (60.0, -20.0), (60.0, 20.0), (-20.0, 20.0)]];
        let closed = super::without_way_in(&region, &material, 6.0, 6.0, 3.0);
        assert!(closed.len() == 1 && closed[0][0].iter().all(|q| q.0.abs() < 1.0), "{closed:?}");
    }

    fn zs(l: &[FaceLayer]) -> Vec<(f64, bool)> {
        l.iter().map(|l| ((l.z * 1e6).round() / 1e6, l.finish)).collect()
    }

    /// A region inside a small stock stays itself: the air around the stock
    /// is one ring, taken as an outline it covered the whole stock. At the
    /// stock's edge the region gets its room beside it, no stock more.
    #[test]
    fn room_beside_stock_never_wraps_the_stock() {
        let rect = |x0: f64, y0: f64, x1: f64, y1: f64| vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
        let area = |r: &[(f64, f64)]| crate::geometry::polygon::signed_area(r).abs();
        let stock = rect(-22.0, -22.0, 22.0, 22.0);
        let room = |region: Vec<(f64, f64)>, extra: f64| {
            let region = super::CamRegion::from_outline(region, super::RegionOrigin::Face).unwrap();
            let mut out = super::room_beside_stock(&region, &stock, extra, 7.0);
            assert!(out.parts.len() == 1 && out.parts[0].holes.is_empty(), "{out:?}");
            out.parts.remove(0).outer
        };
        let inside = room(rect(-8.6, -8.6, 8.6, 8.6), 30.0);
        assert!((area(&inside) - 17.2 * 17.2).abs() < 1.0, "{}", area(&inside));
        let edge = room(rect(10.0, -8.0, 28.0, 8.0), 40.0);
        assert!(area(&edge) > 18.0 * 16.0 + 1.0, "no room beside the stock: {}", area(&edge));
        let in_stock = crate::cam::toolpath_gen::adaptive::difference(&[stock.clone()], &[edge]);
        let left: f64 = in_stock.iter().map(|r| crate::geometry::polygon::signed_area(r)).sum();
        assert!((left - (44.0 * 44.0 - 12.0 * 16.0)).abs() < 1.0, "{left}");
    }

    /// 5 mm overhang, ap 2 → 3 equal layers of 1.667 mm, the last on the plane.
    #[test]
    fn equal_roughing_layers_to_the_plane() {
        let l = face_layers(5.0, 0.0, 2.0, 0, 0.0);
        assert_eq!(zs(&l), vec![(3.333333, false), (1.666667, false), (0.0, false)]);
    }

    /// One finishing stepdown of 0.5: roughing in equal layers to 0.5 above
    /// the plane, then the finishing layer on it.
    #[test]
    fn finishing_stepdowns_are_the_last_layers() {
        let l = face_layers(5.0, 0.0, 2.0, 1, 0.5);
        assert_eq!(zs(&l), vec![(3.5, false), (2.0, false), (0.5, false), (0.0, true)]);
        // Two finishing stepdowns, 1.2 mm material: 0.2 roughing, 2 × 0.5 finishing.
        let l = face_layers(1.2, 0.0, 2.0, 2, 0.5);
        assert_eq!(zs(&l), vec![(1.0, false), (0.5, true), (0.0, true)]);
    }

    /// Less material than the finishing stepdowns: only those that cut.
    #[test]
    fn finishing_only_where_material_is() {
        assert_eq!(zs(&face_layers(0.3, 0.0, 2.0, 2, 0.5)), vec![(0.0, true)]);
        assert_eq!(zs(&face_layers(0.7, 0.0, 2.0, 3, 0.5)), vec![(0.5, true), (0.0, true)]);
    }

    /// Nothing above the plane: one pass on it.
    #[test]
    fn nothing_above_the_plane_one_layer() {
        assert_eq!(zs(&face_layers(0.0, 0.0, 2.0, 0, 0.0)), vec![(0.0, false)]);
    }

    /// No layer is thicker than ap, whatever the numbers.
    #[test]
    fn no_layer_thicker_than_ap() {
        for &(h, ap, n, s) in &[(7.3, 1.1, 0, 0.0), (9.99, 2.5, 2, 0.4), (0.21, 0.2, 0, 0.0), (12.0, 3.0, 1, 0.5)] {
            let l = face_layers(h, 0.0, ap, n, s);
            let mut prev = h;
            for x in &l {
                assert!(prev - x.z <= ap + 1e-9, "h {h} ap {ap}: {:?}", zs(&l));
                prev = x.z;
            }
            assert!(l.last().unwrap().z.abs() < 1e-12);
        }
    }
}

/// Fasen: the (virtual) sharp edge of the chamfer feature, offset by the
/// axis distance `a` into the free side, with the tip `h + e` below the edge
/// ([`crate::cam::chamfer::chamfer_cut`]). The axial engagement is the
/// chamfer height h (the tip offset e lies in the air below the chamfer):
/// tip depths e + h·k/n with n = ⌈h / stepdown⌉, all on the same offset —
/// each level cuts a smaller chamfer of the same angle, the last the full one. Entry: ramp along the loop from just
/// above the edge (never straight down into material); the next level ramps
/// on from the one above.
pub(crate) fn chamfer_pass(job: &ToolpathJobSpec, b: &mut PathBuilder) -> Result<(), ToolpathGenError> {
    let geom = job
        .feature
        .chamfer
        .ok_or_else(|| ToolpathGenError::InvalidContour("Fase ohne Seite (Kante neu wählen)".into()))?;
    let cut = crate::cam::chamfer::chamfer_cut(&job.tool, &job.chamfer, Some(&geom))
        .map_err(ToolpathGenError::InvalidContour)?;
    let poly = &job.feature.boundary_polyline;
    if geom.open {
        return chamfer_open_pass(job, b, &cut);
    }
    if poly.len() < 3 {
        return Err(ToolpathGenError::InvalidContour("Fase ohne Kantenkette".into()));
    }
    let mut local: Vec<(f64, f64)> = poly.iter().map(|p| b.frame.local_xy(*p)).collect();
    if local.len() > 3 && local.first() == local.last() {
        local.pop();
    }
    let z_edge = poly.iter().map(|p| (*p - b.frame.origin).dot(b.frame.z)).sum::<f64>() / poly.len() as f64;
    // Into the free side: outward of an outer edge, inward of an opening. On
    // an outer curve the chords lie inside the curve: keep the tool the
    // sagitta further out (as the contour does).
    let delta = if geom.part_inside {
        cut.offset + polyline_max_sagitta(&local)
    } else {
        -cut.offset
    };
    let ring = if delta.abs() < 1e-9 {
        local.clone()
    } else {
        largest_ring(super::poly_offset::offset_closed_xy_multi(&local, delta))
    };
    if ring.len() < 3 {
        return Err(ToolpathGenError::InvalidContour("Fasenbahn passt nicht an die Kante".into()));
    }
    let w = b.frame.local(job.wcs.origin);
    let mut ring = start_loop_near(&ring, (w.x, w.y));
    if ring.first() != ring.last() {
        ring.push(ring[0]);
    }
    let z_stock = stock_overhang_local(job, &b.frame);
    let retract = retract_z_with_stock(job, z_stock.max(z_edge));
    let sd = stepdown(job).max(0.05);
    let n = ((cut.height / sd) - 1e-9).ceil().max(1.0) as usize;
    let (sx, sy) = ring[0];
    b.rapid_local(DVec3::new(sx, sy, retract));
    let z_start = z_edge + super::links::ENTRY_CLEARANCE_MM;
    b.rapid_local(DVec3::new(sx, sy, z_start + 0.2));
    b.feed_local(DVec3::new(sx, sy, z_start));
    let mut z_prev = z_start;
    for k in 1..=n {
        let z = z_edge - cut.tip_offset - cut.height * k as f64 / n as f64;
        if !ramp_into_chain(b, &ring, z_prev, z) {
            return Err(ToolpathGenError::InvalidContour("Fasenbahn ohne Länge".into()));
        }
        for &(x, y) in ring.iter().skip(1) {
            b.feed_local(DVec3::new(x, y, z));
        }
        z_prev = z;
    }
    b.rapid_local(DVec3::new(sx, sy, retract));
    Ok(())
}

/// Run-out of an open chamfer cut past each end of the edge, beyond the
/// tool's reach there (D_cap / 2) [mm].
const CHAMFER_RUNOUT_MM: f64 = 0.5;

/// Fasen along an open edge chain (part on its right): the tool axis `a`
/// (plus the chord sagitta where the edge bends round the part) to the left,
/// lengthened by D_cap / 2 + run-out at both ends so the cut starts and ends
/// in the air beyond the edge. Every level in the same direction (climb:
/// part on the right), entry by a ramp along the path from its air end.
fn chamfer_open_pass(
    job: &ToolpathJobSpec,
    b: &mut PathBuilder,
    cut: &crate::cam::chamfer::ChamferCut,
) -> Result<(), ToolpathGenError> {
    let poly = &job.feature.boundary_polyline;
    if poly.len() < 2 {
        return Err(ToolpathGenError::InvalidContour("Fase ohne Kantenzug".into()));
    }
    let local: Vec<(f64, f64)> = poly.iter().map(|p| b.frame.local_xy(*p)).collect();
    let z_edge = poly.iter().map(|p| (*p - b.frame.origin).dot(b.frame.z)).sum::<f64>() / poly.len() as f64;
    let side = super::poly_offset::offset_open_left_xy(&local, cut.offset + open_right_turn_sagitta(&local));
    if side.len() < 2 {
        return Err(ToolpathGenError::InvalidContour("Fasenbahn ohne Länge".into()));
    }
    let path = super::poly_offset::extend_open_xy(&side, cut.dcap * 0.5 + CHAMFER_RUNOUT_MM);
    let z_stock = stock_overhang_local(job, &b.frame);
    let retract = retract_z_with_stock(job, z_stock.max(z_edge));
    let sd = stepdown(job).max(0.05);
    let n = ((cut.height / sd) - 1e-9).ceil().max(1.0) as usize;
    let (sx, sy) = path[0];
    let z_start = z_edge + super::links::ENTRY_CLEARANCE_MM;
    for k in 1..=n {
        let z = z_edge - cut.tip_offset - cut.height * k as f64 / n as f64;
        b.rapid_local(DVec3::new(sx, sy, retract));
        b.rapid_local(DVec3::new(sx, sy, z_start + 0.2));
        b.feed_local(DVec3::new(sx, sy, z_start));
        if !ramp_into_chain(b, &path, z_start, z) {
            return Err(ToolpathGenError::InvalidContour("Fasenbahn ohne Länge".into()));
        }
        for &(x, y) in path.iter().skip(1) {
            b.feed_local(DVec3::new(x, y, z));
        }
        let (ex, ey) = *path.last().unwrap();
        b.rapid_local(DVec3::new(ex, ey, retract));
    }
    Ok(())
}

/// Largest chord sagitta at the right-turning (round the part) vertices of
/// an open polyline sampled from a curve — as [`polyline_max_sagitta`].
fn open_right_turn_sagitta(pts: &[(f64, f64)]) -> f64 {
    let mut best = 0.0_f64;
    for w in pts.windows(3) {
        let (a, p, c) = (w[0], w[1], w[2]);
        let (e1, e2) = ((p.0 - a.0, p.1 - a.1), (c.0 - p.0, c.1 - p.1));
        let (l1, l2) = (e1.0.plane_len(e1.1), e2.0.plane_len(e2.1));
        if l1 < 1e-9 || l2 < 1e-9 || e1.0 * e2.1 - e1.1 * e2.0 >= 0.0 {
            continue;
        }
        let theta = ((e1.0 * e2.0 + e1.1 * e2.1) / (l1 * l2)).clamp(-1.0, 1.0).acos();
        if theta < 1e-6 || theta > 30f64.to_radians() {
            continue;
        }
        best = best.max(0.5 * l1.min(l2) * (0.25 * theta).tan());
    }
    best
}

#[cfg(test)]
mod side_by_side_tests {
    use super::side_by_side;
    use crate::cam::cancel;

    /// In order, the first error counts, and „Abbrechen“ leaves as anywhere else.
    #[test]
    fn as_one_after_the_other() {
        assert_eq!(side_by_side(40, |i| Ok::<_, usize>(i * i)), Ok((0..40).map(|i| i * i).collect()));
        assert_eq!(side_by_side(0, |i| Ok::<_, usize>(i)), Ok(Vec::new()));
        for _ in 0..50 {
            let r = side_by_side(40, |i| if i % 7 == 5 { Err(i) } else { Ok(i) });
            assert_eq!(r, Err(5));
        }
        let flag = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(true));
        let _s = cancel::scope(Some(flag));
        let r = std::panic::catch_unwind(|| {
            side_by_side(4, |i| {
                cancel::check();
                Ok::<_, usize>(i)
            })
        });
        assert!(r.is_err_and(|p| cancel::is_cancelled(p.as_ref())));
    }
}

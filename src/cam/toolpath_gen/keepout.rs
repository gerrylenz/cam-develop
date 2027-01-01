//! Cut-local keep-outs from boss islands and closed inner contours that are
//! **not** classified as voids (Phase 14.21).
//!
//! Circles stay circular (exact disk clip). Non-circular inners become polygons
//! grown by `tool_radius + KEEP_MARGIN_MM` via [`super::poly_offset::offset_closed_xy_multi`]
//! (miter + self-intersection cleanup into one or more simple rings).
//!
//! Hole mouths / pocket depressions on `inner_void_mask` are skipped — they are
//! voids, not raised material. Unclassified inners remain fail-closed keep-outs.
//!
//! Keep-out distance is applied **once** at build time; scanline clip and the
//! post-path collision check both operate on tool-centre exclusion zones.

use crate::geometry::portable::PlaneLength;
use crate::geometry::polygon;
use super::poly_offset::{
    has_self_intersection, offset_closed_xy_multi, segment_hits_circle, segment_hits_polygon,
};
use super::region::{clip_hline_to_polygon, point_in_poly};
use super::{CutFrame, PathBuilder, tool_radius};
use crate::cam::feature_recognition::wire_poly::fit_circle_polyline;
use crate::cam::operations::OperationKind;
use crate::cam::toolpath::{MotionType, ToolpathPoint};
use crate::cam::toolpath_job::ToolpathJobSpec;

/// Extra clearance beyond tool radius [mm] (safety margin; applied once).
/// Must stay identical to [`crate::cam::material_side::VOID_RADIAL_MARGIN_MM`].
pub(crate) const KEEP_MARGIN_MM: f64 = crate::cam::material_side::VOID_RADIAL_MARGIN_MM;

/// Shrink free scanline segments so clip endpoints stay strictly outside keep-outs [mm].
const CLIP_BOUNDARY_EPS: f64 = 0.05;

/// Tool-center exclusion zone in cut-local XY (already includes tool radius + margin).
#[derive(Debug, Clone)]
pub(crate) enum KeepOut {
    /// Disk of radius `r` at `(cx, cy)`.
    Circle { cx: f64, cy: f64, r: f64 },
    /// Closed polygon already expanded for tool radius (tool centre must stay outside).
    Polygon { pts: Vec<(f64, f64)> },
}

/// Unified keep-out growth distance [mm]: tool radius + safety margin (exactly once).
/// Operation kinds whose generated paths are validated against keep-outs
/// (single source for the generator check and the safety overlay display).
/// Other kinds (drilling, slot, …) use islands only for retract height.
pub(crate) fn operation_uses_keepouts(kind: OperationKind) -> bool {
    matches!(
        kind,
        OperationKind::FaceMilling
            | OperationKind::StockClearing
            | OperationKind::AdaptiveClearing
            | OperationKind::PocketMilling
            | OperationKind::ContourMilling
            | OperationKind::ThreeDRoughing
    )
}

pub(crate) fn keepout_clearance_mm(job: &ToolpathJobSpec) -> f64 {
    // 3D-Schruppen: the terraces carry the allowance already. Taschenfräsen
    // (2026-12-18): the clearing keeps its wall allowance off the islands and
    // the wall finishing brings them to size, as the outer wall — no fixed
    // margin.
    if island_allowance_by_finish(job)
        || matches!(job.operation_kind, OperationKind::ThreeDRoughing | OperationKind::PocketMilling)
    {
        return tool_radius(job);
    }
    tool_radius(job) + KEEP_MARGIN_MM
}

/// Clearing of a planar face with the adaptive core (adaptive clearing,
/// stock clearing around islands): above an island top its keep-out does not
/// apply — the stock standing on the island is cleared down to that top.
pub(crate) fn clears_over_island_tops(job: &ToolpathJobSpec) -> bool {
    matches!(job.operation_kind, OperationKind::AdaptiveClearing | OperationKind::StockClearing)
        && job.feature.kind == crate::cam::feature::FeatureKind::PlanarFace
}

/// Share of an obstacle past the face outline that makes it a neighbour.
const BESIDE_SHARE: f64 = 0.05;

/// An obstacle of a clearing bound to its face that reaches out past the face
/// outline: the part beside it (a wall, a higher face), no island on it. It
/// holds at every height, so the stock on top of it is left standing — with
/// 2 mm on top of the part the corner face of a gallery part cleared the
/// top beside it too (2026-12-24).
fn beside_the_face(job: &ToolpathJobSpec, frame: &CutFrame, obstacle: &[(f64, f64)]) -> bool {
    clears_over_island_tops(job) && job.feature_bound_region && reaches_past_face(job, frame, obstacle)
}

fn reaches_past_face(job: &ToolpathJobSpec, frame: &CutFrame, obstacle: &[(f64, f64)]) -> bool {
    use super::adaptive as ad;
    if job.feature.boundary_polyline.len() < 3 {
        return false;
    }
    let ccw = |mut ring: Vec<(f64, f64)>| {
        if polygon::signed_area(&ring) < 0.0 {
            ring.reverse();
        }
        ring
    };
    let face = face_outline(job, frame);
    let area = |rings: &[Vec<(f64, f64)>]| rings.iter().map(|r| polygon::signed_area(r)).sum::<f64>();
    let own = ccw(obstacle.to_vec());
    let past = ad::difference(std::slice::from_ref(&own), &ad::offset(&[ccw(face)], 0.2, true));
    area(&past) > BESIDE_SHARE * area(&[own])
}

/// Outline of the job's face in cut XY.
pub(crate) fn face_outline(job: &ToolpathJobSpec, frame: &CutFrame) -> Vec<(f64, f64)> {
    outline_local(&job.feature.boundary_polyline, frame)
}

fn outline_local(points: &[glam::DVec3], frame: &CutFrame) -> Vec<(f64, f64)> {
    points
        .iter()
        .map(|p| {
            let d = *p - frame.origin;
            (d.dot(frame.x), d.dot(frame.y))
        })
        .collect()
}

/// Outlines (cut XY, counter-clockwise, not grown) of the obstacles
/// [`beside_the_face`]; for the Stufenfräsen the terraces of the part that
/// reach past the face.
pub(crate) fn neighbours_beside_face(job: &ToolpathJobSpec, frame: &CutFrame) -> Vec<Vec<(f64, f64)>> {
    let steps = job.steps && job.feature_bound_region;
    job.facing_obstacle_polys
        .iter()
        .filter(|p| (p.height > crate::cam::material_side::FACE_HEIGHT_EPS_MM || crate::cam::validation::holds_at_every_height(&p.name)) && p.points_world.len() >= 3)
        .map(|p| outline_local(&p.points_world, frame))
        .filter(|o| if steps { reaches_past_face(job, frame, o) } else { beside_the_face(job, frame, o) })
        .map(|mut o| {
            if polygon::signed_area(&o) < 0.0 {
                o.reverse();
            }
            o
        })
        .collect()
}

/// Adaptive clearing of a planar face: the distance to islands is its wall
/// finishing allowance (core stock-to-leave, at least
/// `FinishPasses::ISLAND_MIN_MM`), and the wall finishing passes go to the
/// island itself — no fixed margin on top.
///
/// Not for Planfräsen „Trochoidal“ (its layers run through the adaptive core
/// as an adaptive job with that pattern): it keeps the Planfräsen distance
/// (tool radius + [`KEEP_MARGIN_MM`]) its keep-out check uses.
pub(crate) fn island_allowance_by_finish(job: &ToolpathJobSpec) -> bool {
    // Stock-Räumen with wall finishing passes: the same, they bring the wall to
    // size. Without them it keeps the fixed margin.
    let finishes = job.operation_kind == OperationKind::AdaptiveClearing
        || (job.operation_kind == OperationKind::StockClearing && job.finish.wall_total() > 0.0);
    finishes
        && job.feature.kind == crate::cam::feature::FeatureKind::PlanarFace
        && job.face_pattern != crate::cam::operations::FacePattern::Trochoidal
}

/// Build keep-outs: circular islands (bosses + fail-closed circular inners)
/// plus **non-void** closed inner polylines (rect, slot, ellipse, polygon, …).
///
/// Phase 14.21: entries with `inner_void_mask[i] == true` are skipped (holes /
/// pocket depressions / boss footprints). Empty mask → legacy fail-closed for
/// all inners (unit tests without FR context).
pub(crate) fn keepouts_xy(job: &ToolpathJobSpec, b: &PathBuilder) -> Vec<KeepOut> {
    keepouts_xy_frame(job, &b.frame)
}

fn inner_is_void(job: &ToolpathJobSpec, index: usize) -> bool {
    job.inner_void_mask.get(index).copied().unwrap_or(false)
}

pub(crate) fn keepouts_xy_frame(job: &ToolpathJobSpec, frame: &CutFrame) -> Vec<KeepOut> {
    keepouts_xy_frame_heights(job, frame).into_iter().map(|(k, _)| k).collect()
}

/// Keep-outs with the top of their obstacle above the cut plane (cut-local
/// Z): above it the tool passes over the obstacle. Unknown heights
/// (fail-closed inner contours, height 0) are `f64::INFINITY`.
pub(crate) fn keepouts_xy_heights(job: &ToolpathJobSpec, b: &PathBuilder) -> Vec<(KeepOut, f64)> {
    keepouts_xy_frame_heights(job, &b.frame)
}

fn known_height(h: f64) -> f64 {
    if h > crate::cam::material_side::FACE_HEIGHT_EPS_MM { h } else { f64::INFINITY }
}

pub(crate) fn keepouts_xy_frame_heights(job: &ToolpathJobSpec, frame: &CutFrame) -> Vec<(KeepOut, f64)> {
    keepouts_xy_frame_bands(job, frame).into_iter().map(|(k, top, _)| (k, top)).collect()
}

/// A keep-out with the height band of its obstacle (cut-local Z): it holds
/// for a tool tip at or above `bottom` and below `top`.
pub(crate) type KeepBand = (KeepOut, f64, f64);

/// Does the band of a keep-out hold at tool tip height `z`?
pub(crate) fn band_holds(top: f64, bottom: f64, z: f64) -> bool {
    z < top - 1e-6 && z >= bottom - 1e-6
}

/// As [`keepouts_xy_frame_heights`], with the bottom of each band: an
/// obstacle with a lower bound ([`FacingObstaclePoly::bottom`], the terraces
/// of the 3D roughing) holds only from there up; every other one down to
/// minus infinity.
///
/// [`FacingObstaclePoly::bottom`]: crate::cam::toolpath_job::FacingObstaclePoly::bottom
pub(crate) fn keepouts_xy_bands(job: &ToolpathJobSpec, b: &PathBuilder) -> Vec<KeepBand> {
    keepouts_xy_frame_bands(job, &b.frame)
}

pub(crate) fn keepouts_xy_frame_bands(job: &ToolpathJobSpec, frame: &CutFrame) -> Vec<KeepBand> {
    let grow = keepout_clearance_mm(job);
    let face_eps = crate::cam::material_side::FACE_HEIGHT_EPS_MM;
    let mut out: Vec<KeepBand> = job
        .islands
        .iter()
        // Inside an outer contour's outline: only its height counts (retract).
        .filter(|isl| !crate::cam::validation::has_inside_outer_contour_tag(&isl.name))
        .filter(|isl| {
            // Phase 14.33 — Face milling only: boss/island obstacles need real
            // protrusion above target_z. Fail-closed Innenkontur (height 0) stay.
            // Contour / Pocket / others unchanged (all islands remain keep-outs).
            if !matches!(job.operation_kind, OperationKind::FaceMilling) {
                return true;
            }
            let fail_closed_inner = crate::cam::validation::holds_at_every_height(&isl.name);
            if fail_closed_inner {
                return true;
            }
            isl.height > face_eps
        })
        .map(|isl| {
            let d = isl.center_world - frame.origin;
            let h = if crate::cam::validation::holds_at_every_height(&isl.name) { f64::INFINITY } else { known_height(isl.height) };
            (
                KeepOut::Circle {
                    cx: d.dot(frame.x),
                    cy: d.dot(frame.y),
                    r: isl.radius + grow,
                },
                h,
                f64::NEG_INFINITY,
            )
        })
        .collect();

    // Phase 14.33.2 — polygonal facing obstacles (B-Rep / local footprint).
    // Grow once here (tool_r + margin); do not Circumdisk-collapse.
    // W1.3: Stock clearing of a face carries the same precise footprints.
    if matches!(
        job.operation_kind,
        OperationKind::FaceMilling
            | OperationKind::StockClearing
            | OperationKind::AdaptiveClearing
            | OperationKind::PocketMilling
            | OperationKind::ThreeDRoughing
            | OperationKind::ContourMilling
    ) {
        for poly in &job.facing_obstacle_polys {
            if poly.height <= face_eps && !crate::cam::validation::holds_at_every_height(&poly.name) {
                continue;
            }
            if poly.points_world.len() < 3 {
                continue;
            }
            let local = outline_local(&poly.points_world, frame);
            let h = if crate::cam::validation::holds_at_every_height(&poly.name) { f64::INFINITY } else { known_height(poly.height) };
            // The part beside a chosen face: what stands on it belongs to
            // the neighbours, not to that face.
            let beside = beside_the_face(job, frame, &local);
            let h = if beside { f64::INFINITY } else { h };
            let bottom = poly.bottom.unwrap_or(f64::NEG_INFINITY);
            // 3D-Schruppen: the terraces grown round (exactly terrace ⊕ R).
            // Mitred, the acute corners where a terrace is cut at a hole
            // ([`super::rough3d`]) and its narrow notches ran out in spikes and
            // self-crossing loops past it, which the clearing could not get
            // around (2026-12-09).
            // The part beside a chosen face too: its thin wall footprints ended
            // in squares that stood in the way past the end of the wall.
            // Not for the layers of Planfräsen, checked against its mitred ones.
            let round = beside && job.face_pattern != crate::cam::operations::FacePattern::Trochoidal;
            let kos = if round || job.operation_kind == OperationKind::ThreeDRoughing {
                polygon_keepouts_round(&local, grow)
            } else {
                polygon_keepouts_from_local(&local, grow)
            };
            out.extend(kos.into_iter().map(|k| (k, h, bottom)));
        }
    }

    for (i, inner) in job.feature.inner_boundary_polylines.iter().enumerate() {
        if inner.len() < 3 {
            continue;
        }
        if inner_is_void(job, i) {
            continue;
        }
        // Circles already covered via `job.islands` when engine attached facing_islands.
        // Still add a circle if the job has no matching island (standalone unit tests /
        // Uncertain fail-closed).
        if let Some((c, rad)) = fit_circle_polyline(inner, 0.05) {
            let d = c - frame.origin;
            let cx = d.dot(frame.x);
            let cy = d.dot(frame.y);
            let already = out.iter().any(|(ko, _, _)| match ko {
                KeepOut::Circle {
                    cx: ox,
                    cy: oy,
                    r: or,
                } => (ox - cx).plane_len(oy - cy) < 0.5 && (or - (rad + grow)).abs() < 1.0,
                _ => false,
            });
            if !already {
                out.push((
                    KeepOut::Circle {
                        cx,
                        cy,
                        r: rad + grow,
                    },
                    f64::INFINITY,
                    f64::NEG_INFINITY,
                ));
            }
            continue;
        }
        let local: Vec<(f64, f64)> = inner
            .iter()
            .map(|p| {
                let d = *p - frame.origin;
                (d.dot(frame.x), d.dot(frame.y))
            })
            .collect();
        out.extend(polygon_keepouts_from_local(&local, grow).into_iter().map(|k| (k, f64::INFINITY, f64::NEG_INFINITY)));
    }
    out
}

/// Edges shorter than this are left out before an outline is grown [mm]: the
/// foot line of a surface made of facets has edges of 0.1 µm at any angle,
/// mitred each ran out in a spike far past the outline.
const TINY_EDGE_MM: f64 = 0.01;

fn without_tiny_edges(local: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let far = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).plane_len(a.1 - b.1) > TINY_EDGE_MM;
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(local.len());
    for &q in local {
        if out.last().is_none_or(|l| far(*l, q)) {
            out.push(q);
        }
    }
    while out.len() > 3 && !far(out[0], out[out.len() - 1]) {
        out.pop();
    }
    if out.len() >= 3 { out } else { local.to_vec() }
}

/// Grow a local-XY closed polyline into one or more tool-centre keep-out polygons.
pub(crate) fn polygon_keepouts_from_local(local: &[(f64, f64)], grow: f64) -> Vec<KeepOut> {
    if local.len() < 3 || grow < 0.0 {
        return Vec::new();
    }
    let local = &without_tiny_edges(local)[..];
    let rings = offset_closed_xy_multi(local, grow);
    let mut out: Vec<KeepOut> = rings
        .into_iter()
        .filter(|r| r.len() >= 3 && !has_self_intersection(r))
        .map(|pts| KeepOut::Polygon { pts })
        .collect();
    if out.is_empty() {
        // Offset collapsed or still unclean: circum-disk fallback (never shrinks keep-out).
        if let Some((cx, cy, rad)) = circum_disk_xy(local) {
            out.push(KeepOut::Circle {
                cx,
                cy,
                r: rad + grow,
            });
        }
    }
    out
}

/// Grow a local-XY closed polyline by `grow` with round joins (Clipper):
/// the tool-centre keep-out of a disk of that radius, no mitre spikes.
pub(crate) fn polygon_keepouts_round(local: &[(f64, f64)], grow: f64) -> Vec<KeepOut> {
    if local.len() < 3 || grow < 0.0 {
        return Vec::new();
    }
    let mut ring = local.to_vec();
    if ring.len() > 1 && ring.first() == ring.last() {
        ring.pop();
    }
    if polygon::signed_area(&ring) < 0.0 {
        ring.reverse();
    }
    let rings = super::adaptive::offset(&[ring], grow, true);
    // Outer rings only: a hole closed by the growth is part of the keep-out.
    let out: Vec<KeepOut> = rings
        .into_iter()
        .filter(|r| r.len() >= 3 && polygon::signed_area(r) > 0.0)
        .map(|pts| KeepOut::Polygon { pts })
        .collect();
    if out.is_empty() { polygon_keepouts_from_local(local, grow) } else { out }
}

#[cfg(test)]
/// Single-ring helper (tests / simple callers).
pub(crate) fn polygon_keepout_from_local(local: &[(f64, f64)], grow: f64) -> Option<KeepOut> {
    polygon_keepouts_from_local(local, grow).into_iter().next()
}

fn circum_disk_xy(pts: &[(f64, f64)]) -> Option<(f64, f64, f64)> {
    if pts.is_empty() {
        return None;
    }
    let mut cx = 0.0;
    let mut cy = 0.0;
    let mut n = 0.0;
    for &(x, y) in pts {
        cx += x;
        cy += y;
        n += 1.0;
    }
    cx /= n;
    cy /= n;
    let mut r = 0.0_f64;
    for &(x, y) in pts {
        r = r.max((x - cx).plane_len(y - cy));
    }
    if r < 1e-9 { None } else { Some((cx, cy, r)) }
}

pub(crate) fn inside_keepout(x: f64, y: f64, keepouts: &[KeepOut]) -> bool {
    keepouts.iter().any(|ko| point_in_keepout(x, y, ko))
}

fn point_in_keepout(x: f64, y: f64, ko: &KeepOut) -> bool {
    match ko {
        // Boundary counts as inside so clip endpoints on the rim are rejected by validation.
        KeepOut::Circle { cx, cy, r } => (x - cx).plane_len(y - cy) <= *r + 1e-9,
        KeepOut::Polygon { pts } => {
            point_in_poly(x, y, pts)
                || super::poly_offset::dist_point_to_poly_boundary(x, y, pts) <= 1e-6
        }
    }
}

/// True if open segment a→b (tool centre) intersects any keep-out.
pub(crate) fn segment_hits_keepout(
    a: (f64, f64),
    b: (f64, f64),
    keepouts: &[KeepOut],
) -> Option<usize> {
    for (i, ko) in keepouts.iter().enumerate() {
        let hit = match ko {
            KeepOut::Circle { cx, cy, r } => segment_hits_circle(a, b, *cx, *cy, *r),
            KeepOut::Polygon { pts } => segment_hits_polygon(a, b, pts),
        };
        if hit {
            return Some(i);
        }
    }
    None
}

/// Post-generation collision check: every relevant XY motion vs keep-outs.
///
/// - **Feed**: always checked (tool centre path).
/// - **Rapid**: checked when either endpoint is below `safe_z_local` (not cleared above bosses/stock).
///
/// Keep-outs already include tool radius + margin — no second radius is applied.
#[cfg(test)]
pub(crate) fn validate_toolpath_keepouts(
    points: &[ToolpathPoint],
    frame: &CutFrame,
    keepouts: &[KeepOut],
    safe_z_local: f64,
) -> Result<(), String> {
    let kh: Vec<(KeepOut, f64)> = keepouts.iter().map(|k| (k.clone(), f64::INFINITY)).collect();
    validate_toolpath_keepouts_heights(points, frame, &kh, safe_z_local)
}

/// As [`validate_toolpath_keepouts`], with the obstacle top of each keep-out
/// (cut-local Z): a move whose tool tip stays at or above it passes over the
/// obstacle.
#[cfg(test)]
pub(crate) fn validate_toolpath_keepouts_heights(
    points: &[ToolpathPoint],
    frame: &CutFrame,
    kh: &[(KeepOut, f64)],
    safe_z_local: f64,
) -> Result<(), String> {
    let kb: Vec<KeepBand> = kh.iter().map(|(k, h)| (k.clone(), *h, f64::NEG_INFINITY)).collect();
    validate_toolpath_keepouts_bands(points, frame, &kb, safe_z_local)
}

/// As [`validate_toolpath_keepouts_heights`], with the height band of each
/// keep-out: a move checks the keep-outs whose band it passes through.
pub(crate) fn validate_toolpath_keepouts_bands(
    points: &[ToolpathPoint],
    frame: &CutFrame,
    kh: &[KeepBand],
    safe_z_local: f64,
) -> Result<(), String> {
    if kh.is_empty() || points.len() < 2 {
        return Ok(());
    }
    for seg in 0..points.len() - 1 {
        let p0 = &points[seg];
        let p1 = &points[seg + 1];
        let motion = p1.motion;
        let d0 = p0.position - frame.origin;
        let d1 = p1.position - frame.origin;
        let (x0, y0, z0) = (d0.dot(frame.x), d0.dot(frame.y), d0.dot(frame.z));
        let (x1, y1, z1) = (d1.dot(frame.x), d1.dot(frame.y), d1.dot(frame.z));
        // Pure axial move — no XY travel.
        if (x0 - x1).plane_len(y0 - y1) < 1e-9 {
            continue;
        }
        match motion {
            MotionType::Feed => {
                let (low, high) = (z0.min(z1), z0.max(z1));
                let hit = kh.iter().position(|(ko, h, bottom)| {
                    low < h - 1e-6 && high >= bottom - 1e-6 && segment_hits_keepout((x0, y0), (x1, y1), std::slice::from_ref(ko)).is_some()
                });
                if let Some(ki) = hit {
                    return Err(t!(
                        "toolpath_gen.keepout_feed",
                        seg = seg,
                        ki = ki,
                        x0 = format!("{x0:.3}"),
                        y0 = format!("{y0:.3}"),
                        z0 = format!("{z0:.3}"),
                        x1 = format!("{x1:.3}"),
                        y1 = format!("{y1:.3}"),
                        z1 = format!("{z1:.3}")
                    ));
                }
            }
            MotionType::Rapid => {
                // Z-aware: only the portion of the rapid below safe_z must stay clear.
                if z0.min(z1) >= safe_z_local - 1e-6 {
                    continue;
                }
                let n = 24usize;
                for i in 0..=n {
                    let t = i as f64 / n as f64;
                    let z = z0 + t * (z1 - z0);
                    if z >= safe_z_local - 1e-6 {
                        continue;
                    }
                    let x = x0 + t * (x1 - x0);
                    let y = y0 + t * (y1 - y0);
                    if let Some(ki) = kh.iter().position(|(ko, h, bottom)| band_holds(*h, *bottom, z) && point_in_keepout(x, y, ko)) {
                        return Err(t!(
                            "toolpath_gen.keepout_rapid",
                            seg = seg,
                            ki = ki,
                            x = format!("{x:.3}"),
                            y = format!("{y:.3}"),
                            z = format!("{z:.3}"),
                            x0 = format!("{x0:.3}"),
                            y0 = format!("{y0:.3}"),
                            z0 = format!("{z0:.3}"),
                            x1 = format!("{x1:.3}"),
                            y1 = format!("{y1:.3}"),
                            z1 = format!("{z1:.3}")
                        ));
                    }
                }
            }
        }
    }
    Ok(())
}

/// Clip hline [x_a→x_b] at `y` against all keep-outs (tool stays in returned segments).
pub(crate) fn clip_hline_around_keepouts(
    x_a: f64,
    x_b: f64,
    y: f64,
    keepouts: &[KeepOut],
) -> Vec<(f64, f64)> {
    clip_1d_around_keepouts(x_a, x_b, y, true, keepouts)
}

pub(crate) fn clip_vline_around_keepouts(
    y_a: f64,
    y_b: f64,
    x: f64,
    keepouts: &[KeepOut],
) -> Vec<(f64, f64)> {
    clip_1d_around_keepouts(y_a, y_b, x, false, keepouts)
}

fn clip_1d_around_keepouts(
    a: f64,
    b: f64,
    fixed: f64,
    horizontal: bool,
    keepouts: &[KeepOut],
) -> Vec<(f64, f64)> {
    let forward = b >= a;
    let (lo, hi) = if forward { (a, b) } else { (b, a) };
    let mut segs = vec![(lo, hi)];
    for ko in keepouts {
        let mut next = Vec::new();
        for (s0, s1) in segs {
            next.extend(subtract_keepout_1d(s0, s1, fixed, horizontal, ko));
        }
        segs = next;
        if segs.is_empty() {
            break;
        }
    }
    if !forward {
        segs.reverse();
        for g in &mut segs {
            *g = (g.1, g.0);
        }
    }
    segs
}

fn subtract_keepout_1d(
    lo: f64,
    hi: f64,
    fixed: f64,
    horizontal: bool,
    ko: &KeepOut,
) -> Vec<(f64, f64)> {
    if hi <= lo + 1e-9 {
        return Vec::new();
    }
    match ko {
        KeepOut::Circle { cx, cy, r } => {
            let (c_along, c_perp) = if horizontal { (*cx, *cy) } else { (*cy, *cx) };
            let d_perp = (fixed - c_perp).abs();
            if d_perp >= *r - 1e-9 {
                return vec![(lo, hi)];
            }
            let half = (r * r - d_perp * d_perp).sqrt();
            // Expand blocked interval so free endpoints stay strictly outside.
            let b0 = (c_along - half - CLIP_BOUNDARY_EPS).clamp(lo, hi);
            let b1 = (c_along + half + CLIP_BOUNDARY_EPS).clamp(lo, hi);
            complement_1d(lo, hi, &[(b0, b1)])
        }
        KeepOut::Polygon { pts } => {
            if pts.len() < 3 {
                return vec![(lo, hi)];
            }
            // Intervals of the scan line that lie *inside* the keep-out polygon.
            // W1.3: clip over the range widened by CLIP_BOUNDARY_EPS (as the
            // circle case does): a keep-out that only touches the row end would
            // otherwise clamp to a zero-length interval and lose its boundary
            // margin, leaving the tool centre exactly on the keep-out edge.
            let (wlo, whi) = (lo - CLIP_BOUNDARY_EPS, hi + CLIP_BOUNDARY_EPS);
            let mut inside = if horizontal {
                clip_hline_to_polygon(wlo, whi, fixed, pts)
            } else {
                // Reuse hline clip in swapped coordinates: treat poly as (y,x).
                let swapped: Vec<(f64, f64)> = pts.iter().map(|&(x, y)| (y, x)).collect();
                clip_hline_to_polygon(wlo, whi, fixed, &swapped)
            };
            for (a, b) in &mut inside {
                *a -= CLIP_BOUNDARY_EPS;
                *b += CLIP_BOUNDARY_EPS;
            }
            complement_1d(lo, hi, &inside)
        }
    }
}

fn complement_1d(lo: f64, hi: f64, blocked: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut merged: Vec<(f64, f64)> = blocked
        .iter()
        .copied()
        .filter(|&(a, b)| b > a + 1e-9)
        .map(|(a, b)| (a.clamp(lo, hi), b.clamp(lo, hi)))
        .filter(|&(a, b)| b > a + 1e-9)
        .collect();
    merged.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    let mut tight: Vec<(f64, f64)> = Vec::new();
    for (a, c) in merged {
        if let Some(last) = tight.last_mut() {
            if a <= last.1 + 1e-6 {
                last.1 = last.1.max(c);
                continue;
            }
        }
        tight.push((a, c));
    }
    let mut gaps = Vec::new();
    let mut cursor = lo;
    for (a, c) in tight {
        if a > cursor + 1e-6 {
            gaps.push((cursor, a));
        }
        cursor = cursor.max(c);
    }
    if hi > cursor + 1e-6 {
        gaps.push((cursor, hi));
    }
    gaps
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::feature::{CamFeature, FeatureKind};
    use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath_job::{FeatureJobSnapshot, ToolpathJobSpec};
    use crate::cam::wcs::WcsFrame;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId, OperationId, ToolId};
    use glam::{DVec3, dvec3};

    fn planar_feat(inners: Vec<Vec<DVec3>>) -> CamFeature {
        let mut feat = CamFeature::planar_face(
            FeatureId(1),
            "f",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            100.0,
            None,
            1.0,
        );
        feat.kind = FeatureKind::PlanarFace;
        feat.inner_boundary_polylines = inners;
        feat
    }

    fn job_with_inner(inner: Vec<DVec3>, dia: f64) -> ToolpathJobSpec {
        let feat = planar_feat(if inner.is_empty() {
            vec![]
        } else {
            vec![inner]
        });
        let tool = CuttingToolSpec::end_mill(ToolId(1), "em", dia);
        ToolpathJobSpec {
            adaptive_profile: false,
            helix_bore: false,
            cutter_comp: false,
            rest_finish: false,
            pencil: false,
            corners: None,
            rows: Default::default(),
            tool_anyway: None,
            start_depth: None,
            dogbone: false,
            tabs: None,
            entry: Default::default(),
            operation_id: OperationId(1),
            operation_kind: OperationKind::FaceMilling,
            rough_finish: RoughFinish::Single,
            feature: FeatureJobSnapshot::from_feature(&feat),
            tool_id: ToolId(1),
            tool,
            setup_id: None,
            wcs: WcsFrame::default(),
            stock_aabb: None,
            stock_round: None,
            floor_allowance: 0.0,
            finish: Default::default(),
            depth: 1.0,
            clearance: 5.0,
            stepdown: 1.0,
            stepover: 3.0,
            feed_rate: 500.0,
            spindle_rpm: 6000.0,
            approach: DVec3::Z,
            lead_in: LeadStrategy::Plunge,
            lead_out: LeadStrategy::None,
            islands: vec![],
            inner_void_mask: vec![],
            feature_bound_region: false,
            steps: false,
            facing_obstacle_polys: vec![],
            brep_path: None,
            plasma: None,
            threed_finish: None,
            face_floor_at_plane: false,
            geometry_snapshot: None,
            face_pattern: Default::default(),
            relief: None,
            face_rough_job: None,
            chamfer: Default::default(),
            thread: Default::default(),
            stock_solid: None,
            wrap: None,
        }
    }

    fn closed_rect(cx: f64, cy: f64, hx: f64, hy: f64) -> Vec<DVec3> {
        vec![
            dvec3(cx - hx, cy - hy, 0.0),
            dvec3(cx + hx, cy - hy, 0.0),
            dvec3(cx + hx, cy + hy, 0.0),
            dvec3(cx - hx, cy + hy, 0.0),
            dvec3(cx - hx, cy - hy, 0.0),
        ]
    }

    fn closed_ellipse(cx: f64, cy: f64, rx: f64, ry: f64, n: usize) -> Vec<DVec3> {
        let mut pts = Vec::with_capacity(n + 1);
        for i in 0..n {
            let a = std::f64::consts::TAU * (i as f64) / n as f64;
            pts.push(dvec3(cx + rx * a.cos(), cy + ry * a.sin(), 0.0));
        }
        pts.push(pts[0]);
        pts
    }

    fn closed_circle(cx: f64, cy: f64, r: f64, n: usize) -> Vec<DVec3> {
        closed_ellipse(cx, cy, r, r, n)
    }

    /// Stadium / Langloch: two semicircles + parallel sides along X.
    fn closed_slot(cx: f64, cy: f64, half_len: f64, r: f64, n_arc: usize) -> Vec<DVec3> {
        let mut pts = Vec::new();
        // Right semicircle
        for i in 0..=n_arc {
            let a = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * (i as f64) / n_arc as f64;
            pts.push(dvec3(cx + half_len + r * a.cos(), cy + r * a.sin(), 0.0));
        }
        // Left semicircle
        for i in 0..=n_arc {
            let a = std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * (i as f64) / n_arc as f64;
            pts.push(dvec3(cx - half_len + r * a.cos(), cy + r * a.sin(), 0.0));
        }
        pts.push(pts[0]);
        pts
    }

    fn assert_poly_keepout(job: &ToolpathJobSpec) -> Vec<KeepOut> {
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let kos = keepouts_xy_frame(job, &frame);
        assert!(
            kos.iter().any(|k| matches!(k, KeepOut::Polygon { .. })),
            "expected polygon keep-out, got {kos:?}"
        );
        kos
    }

    /// The foot circle of a dome of facets has edges of 0.1 µm at some
    /// angle: the keep-out stays a circle, no spike runs out of it.
    #[test]
    fn a_tiny_kink_makes_no_spike() {
        let mut ring: Vec<(f64, f64)> = (0..90).map(|i| (4.0 * i as f64).to_radians()).map(|a| (2.6 * a.cos(), 2.6 * a.sin())).collect();
        ring.insert(1, (ring[0].0 + 1e-4, ring[0].1));
        let kos = polygon_keepouts_from_local(&ring, 6.75);
        assert_eq!(kos.len(), 1);
        let KeepOut::Polygon { pts } = &kos[0] else { panic!("{kos:?}") };
        for p in pts {
            assert!((9.3..9.36).contains(&p.0.plane_len(p.1)), "{p:?}");
        }
    }

    #[test]
    fn circular_inner_stays_circle_keepout() {
        let job = job_with_inner(closed_circle(0.0, 0.0, 10.0, 48), 4.0);
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let kos = keepouts_xy_frame(&job, &frame);
        assert!(matches!(kos[0], KeepOut::Circle { .. }));
        assert!(inside_keepout(0.0, 0.0, &kos));
        assert!(!inside_keepout(20.0, 0.0, &kos));
        // Tool radius 2 + margin 0.75 → keep ≈ 12.75
        assert!(inside_keepout(12.0, 0.0, &kos));
        assert!(!inside_keepout(13.5, 0.0, &kos));
    }

    #[test]
    fn rectangular_inner_becomes_polygon_keepout() {
        let job = job_with_inner(closed_rect(0.0, 0.0, 5.0, 3.0), 6.0);
        let kos = assert_poly_keepout(&job);
        assert!(inside_keepout(0.0, 0.0, &kos));
        assert!(!inside_keepout(40.0, 0.0, &kos));
        // Grow = 3 + 0.75 = 3.75 → outside half-width 5+3.75
        assert!(!inside_keepout(9.5, 0.0, &kos));
    }

    #[test]
    fn square_inner_becomes_polygon_keepout() {
        let job = job_with_inner(closed_rect(0.0, 0.0, 4.0, 4.0), 4.0);
        let kos = assert_poly_keepout(&job);
        assert!(inside_keepout(0.0, 0.0, &kos));
        assert!(!inside_keepout(12.0, 0.0, &kos));
    }

    #[test]
    fn slot_inner_becomes_polygon_keepout() {
        let job = job_with_inner(closed_slot(0.0, 0.0, 8.0, 3.0, 16), 4.0);
        let kos = assert_poly_keepout(&job);
        assert!(inside_keepout(0.0, 0.0, &kos));
        assert!(inside_keepout(8.0, 0.0, &kos));
        assert!(!inside_keepout(0.0, 20.0, &kos));
    }

    #[test]
    fn elliptical_inner_becomes_polygon_keepout() {
        let job = job_with_inner(closed_ellipse(0.0, 0.0, 12.0, 5.0, 64), 4.0);
        let kos = assert_poly_keepout(&job);
        assert!(inside_keepout(0.0, 0.0, &kos));
        assert!(!inside_keepout(30.0, 0.0, &kos));
    }

    #[test]
    fn irregular_polygon_inner() {
        let inner = vec![
            dvec3(-6.0, -2.0, 0.0),
            dvec3(2.0, -4.0, 0.0),
            dvec3(7.0, 1.0, 0.0),
            dvec3(1.0, 5.0, 0.0),
            dvec3(-5.0, 3.0, 0.0),
            dvec3(-6.0, -2.0, 0.0),
        ];
        let job = job_with_inner(inner, 4.0);
        let kos = assert_poly_keepout(&job);
        assert!(inside_keepout(0.0, 0.0, &kos));
        assert!(!inside_keepout(40.0, 40.0, &kos));
    }

    #[test]
    fn two_separate_inners() {
        let feat = planar_feat(vec![
            closed_rect(-15.0, 0.0, 4.0, 3.0),
            closed_rect(15.0, 0.0, 4.0, 3.0),
        ]);
        let mut job = job_with_inner(Vec::new(), 4.0);
        job.feature = FeatureJobSnapshot::from_feature(&feat);
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let kos = keepouts_xy_frame(&job, &frame);
        assert_eq!(kos.len(), 2);
        assert!(inside_keepout(-15.0, 0.0, &kos));
        assert!(inside_keepout(15.0, 0.0, &kos));
        assert!(!inside_keepout(0.0, 0.0, &kos));
    }

    #[test]
    fn nested_inners_both_kept() {
        // Outer square hole + smaller circle — both independent face inners.
        let feat = planar_feat(vec![
            closed_rect(0.0, 0.0, 20.0, 20.0),
            closed_circle(0.0, 0.0, 5.0, 48),
        ]);
        let mut job = job_with_inner(Vec::new(), 4.0);
        job.feature = FeatureJobSnapshot::from_feature(&feat);
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let kos = keepouts_xy_frame(&job, &frame);
        assert!(kos.len() >= 2);
        assert!(kos.iter().any(|k| matches!(k, KeepOut::Polygon { .. })));
        assert!(kos.iter().any(|k| matches!(k, KeepOut::Circle { .. })));
    }

    #[test]
    fn concave_inner_offset_keeps_center_blocked() {
        // C-shaped / concave: notch from +X.
        let inner = vec![
            dvec3(-8.0, -8.0, 0.0),
            dvec3(8.0, -8.0, 0.0),
            dvec3(8.0, -2.0, 0.0),
            dvec3(2.0, -2.0, 0.0),
            dvec3(2.0, 2.0, 0.0),
            dvec3(8.0, 2.0, 0.0),
            dvec3(8.0, 8.0, 0.0),
            dvec3(-8.0, 8.0, 0.0),
            dvec3(-8.0, -8.0, 0.0),
        ];
        let job = job_with_inner(inner, 4.0);
        let kos = assert_poly_keepout(&job);
        assert!(inside_keepout(0.0, 0.0, &kos));
        // Far right of the notch mouth can remain free after offset.
        assert!(!inside_keepout(30.0, 0.0, &kos));
    }

    #[test]
    fn narrow_corridor_blocked_by_radius() {
        // Faces at x=±2 leave a 4 mm corridor; Ø6 tool + 0.75 mm margin cannot pass.
        let feat = planar_feat(vec![
            closed_rect(-4.0, 0.0, 2.0, 10.0),
            closed_rect(4.0, 0.0, 2.0, 10.0),
        ]);
        let mut job = job_with_inner(Vec::new(), 6.0);
        job.feature = FeatureJobSnapshot::from_feature(&feat);
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let kos = keepouts_xy_frame(&job, &frame);
        assert_eq!(kos.len(), 2);
        // Inner faces at ±2; grow = 3.75 → keep-outs meet/overlap at centre.
        assert!(
            inside_keepout(0.0, 0.0, &kos),
            "narrow gap must be closed by tool-radius offset"
        );
    }

    #[test]
    fn hline_clips_around_rect_keepout() {
        let poly = vec![
            (-4.0, -2.0),
            (4.0, -2.0),
            (4.0, 2.0),
            (-4.0, 2.0),
            (-4.0, -2.0),
        ];
        let ko = polygon_keepout_from_local(&poly, 1.0).unwrap();
        let segs = clip_hline_around_keepouts(-20.0, 20.0, 0.0, &[ko]);
        assert!(
            segs.len() >= 2,
            "should split left/right of rect, got {segs:?}"
        );
        for &(a, b) in &segs {
            let mid = 0.5 * (a + b);
            assert!(mid.abs() > 3.0, "midpoint {mid} must stay outside keep-out");
        }
    }

    #[test]
    fn offset_grows_beyond_raw_contour() {
        let poly = vec![
            (-5.0, -5.0),
            (5.0, -5.0),
            (5.0, 5.0),
            (-5.0, 5.0),
            (-5.0, -5.0),
        ];
        let ko = polygon_keepout_from_local(&poly, 2.0).unwrap();
        // Point just outside raw square but inside grown keep-out.
        assert!(inside_keepout(6.5, 0.0, &[ko]));
    }

    // --- Phase 5.1 ---

    #[test]
    fn margin_is_075_once() {
        let job = job_with_inner(closed_circle(0.0, 0.0, 10.0, 48), 10.0); // r_tool=5
        assert!((keepout_clearance_mm(&job) - 5.75).abs() < 1e-9);
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let kos = keepouts_xy_frame(&job, &frame);
        match &kos[0] {
            KeepOut::Circle { r, .. } => assert!((r - (10.0 + 5.75)).abs() < 1e-6),
            _ => panic!("expected circle"),
        }
    }

    #[test]
    fn strong_concave_offset_simple() {
        let inner = vec![
            dvec3(0.0, 0.0, 0.0),
            dvec3(30.0, 0.0, 0.0),
            dvec3(30.0, 10.0, 0.0),
            dvec3(18.0, 10.0, 0.0),
            dvec3(18.0, 20.0, 0.0),
            dvec3(30.0, 20.0, 0.0),
            dvec3(30.0, 30.0, 0.0),
            dvec3(0.0, 30.0, 0.0),
            dvec3(0.0, 0.0, 0.0),
        ];
        let job = job_with_inner(inner, 4.0);
        let kos = assert_poly_keepout(&job);
        for ko in &kos {
            if let KeepOut::Polygon { pts } = ko {
                assert!(
                    !has_self_intersection(pts),
                    "keep-out must be simple after cleanup"
                );
            }
        }
        assert!(inside_keepout(5.0, 15.0, &kos));
    }

    #[test]
    fn sharp_corner_keepout() {
        let inner = vec![
            dvec3(0.0, 0.0, 0.0),
            dvec3(20.0, 0.05, 0.0),
            dvec3(0.0, 0.1, 0.0),
            dvec3(0.0, 0.0, 0.0),
        ];
        let job = job_with_inner(inner, 2.0);
        let kos = keepouts_xy_frame(&job, &CutFrame::from_approach(DVec3::ZERO, DVec3::Z));
        assert!(!kos.is_empty());
        for ko in &kos {
            if let KeepOut::Polygon { pts } = ko {
                assert!(!has_self_intersection(pts));
            }
        }
    }

    #[test]
    fn circle_beside_polygon() {
        let feat = planar_feat(vec![
            closed_rect(-15.0, 0.0, 5.0, 4.0),
            closed_circle(15.0, 0.0, 5.0, 48),
        ]);
        let mut job = job_with_inner(Vec::new(), 4.0);
        job.feature = FeatureJobSnapshot::from_feature(&feat);
        let kos = keepouts_xy_frame(&job, &CutFrame::from_approach(DVec3::ZERO, DVec3::Z));
        assert!(kos.iter().any(|k| matches!(k, KeepOut::Polygon { .. })));
        assert!(kos.iter().any(|k| matches!(k, KeepOut::Circle { .. })));
        assert!(inside_keepout(-15.0, 0.0, &kos));
        assert!(inside_keepout(15.0, 0.0, &kos));
        assert!(!inside_keepout(0.0, 0.0, &kos));
    }

    #[test]
    fn two_close_keepouts_gap_closes() {
        // Gap 3 mm; Ø4 + 0.75 cannot pass.
        let feat = planar_feat(vec![
            closed_rect(-4.0, 0.0, 2.5, 8.0),
            closed_rect(4.0, 0.0, 2.5, 8.0),
        ]);
        let mut job = job_with_inner(Vec::new(), 4.0);
        job.feature = FeatureJobSnapshot::from_feature(&feat);
        let kos = keepouts_xy_frame(&job, &CutFrame::from_approach(DVec3::ZERO, DVec3::Z));
        assert!(inside_keepout(0.0, 0.0, &kos));
    }

    #[test]
    fn segment_midpoint_collision_detected() {
        let ko = KeepOut::Circle {
            cx: 0.0,
            cy: 0.0,
            r: 5.0,
        };
        // Endpoints outside, segment through centre.
        assert!(segment_hits_keepout((-10.0, 0.0), (10.0, 0.0), &[ko.clone()]).is_some());
        assert!(segment_hits_keepout((-10.0, 8.0), (10.0, 8.0), &[ko]).is_none());
    }

    #[test]
    fn validate_rejects_feed_through_keepout() {
        use crate::cam::toolpath::ToolpathPoint;
        let ko = KeepOut::Polygon {
            pts: vec![
                (-4.0, -4.0),
                (4.0, -4.0),
                (4.0, 4.0),
                (-4.0, 4.0),
                (-4.0, -4.0),
            ],
        };
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let pts = vec![
            ToolpathPoint::xyz(dvec3(-10.0, 0.0, 0.0), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(10.0, 0.0, 0.0), MotionType::Feed),
        ];
        let err = validate_toolpath_keepouts(&pts, &frame, &[ko], 5.0);
        assert!(err.is_err(), "must reject mid-segment collision");
    }

    #[test]
    fn validate_rejects_low_rapid_through_keepout() {
        use crate::cam::toolpath::ToolpathPoint;
        let ko = KeepOut::Circle {
            cx: 0.0,
            cy: 0.0,
            r: 5.0,
        };
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let pts = vec![
            ToolpathPoint::xyz(dvec3(-10.0, 0.0, 0.5), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(10.0, 0.0, 0.5), MotionType::Rapid),
        ];
        assert!(validate_toolpath_keepouts(&pts, &frame, &[ko], 5.0).is_err());
    }

    #[test]
    fn validate_allows_high_rapid_over_keepout() {
        use crate::cam::toolpath::ToolpathPoint;
        let ko = KeepOut::Circle {
            cx: 0.0,
            cy: 0.0,
            r: 5.0,
        };
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let pts = vec![
            ToolpathPoint::xyz(dvec3(-10.0, 0.0, 10.0), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(10.0, 0.0, 10.0), MotionType::Rapid),
        ];
        assert!(validate_toolpath_keepouts(&pts, &frame, &[ko], 5.0).is_ok());
    }

    #[test]
    fn w13_polygon_touching_row_end_keeps_boundary_margin() {
        // Row range ends exactly on the keep-out edge (x = 3): the clipped free
        // segment must still stay CLIP_BOUNDARY_EPS away and validate clean.
        let ko = KeepOut::Polygon {
            pts: vec![
                (3.0, -5.0),
                (9.0, -5.0),
                (9.0, 5.0),
                (3.0, 5.0),
                (3.0, -5.0),
            ],
        };
        let segs = clip_hline_around_keepouts(-3.0, 3.0, 0.0, std::slice::from_ref(&ko));
        assert_eq!(segs.len(), 1, "{segs:?}");
        let (a, b) = segs[0];
        assert!((a + 3.0).abs() < 1e-12, "{segs:?}");
        assert!(b <= 3.0 - CLIP_BOUNDARY_EPS + 1e-12, "{segs:?}");
        use crate::cam::toolpath::ToolpathPoint;
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let pts = vec![
            ToolpathPoint::xyz(dvec3(a, 0.0, 0.0), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(b, 0.0, 0.0), MotionType::Feed),
        ];
        assert!(validate_toolpath_keepouts(&pts, &frame, &[ko.clone()], 5.0).is_ok());
        // Same on the left end and for the vertical scan.
        let mirror = KeepOut::Polygon {
            pts: vec![(-9.0, -5.0), (-3.0, -5.0), (-3.0, 5.0), (-9.0, 5.0)],
        };
        let segs = clip_hline_around_keepouts(-3.0, 3.0, 0.0, &[mirror]);
        assert!(segs[0].0 >= -3.0 + CLIP_BOUNDARY_EPS - 1e-12, "{segs:?}");
        let vert = KeepOut::Polygon {
            pts: vec![(-5.0, 3.0), (5.0, 3.0), (5.0, 9.0), (-5.0, 9.0)],
        };
        let segs = clip_vline_around_keepouts(-3.0, 3.0, 0.0, &[vert]);
        assert!(segs[0].1 <= 3.0 - CLIP_BOUNDARY_EPS + 1e-12, "{segs:?}");
    }

    #[test]
    fn clip_endpoints_outside_keepout() {
        let poly = vec![
            (-4.0, -2.0),
            (4.0, -2.0),
            (4.0, 2.0),
            (-4.0, 2.0),
            (-4.0, -2.0),
        ];
        let ko = polygon_keepout_from_local(&poly, 1.0).unwrap();
        let segs = clip_hline_around_keepouts(-20.0, 20.0, 0.0, &[ko.clone()]);
        for &(a, b) in &segs {
            assert!(
                !point_in_keepout(a, 0.0, &ko),
                "endpoint a={a} on/in keep-out"
            );
            assert!(
                !point_in_keepout(b, 0.0, &ko),
                "endpoint b={b} on/in keep-out"
            );
        }
    }

    #[test]
    fn tool_diameter_scales_clearance() {
        let small = job_with_inner(closed_rect(0.0, 0.0, 5.0, 5.0), 2.0); // r=1
        let large = job_with_inner(closed_rect(0.0, 0.0, 5.0, 5.0), 20.0); // r=10
        assert!((keepout_clearance_mm(&small) - 1.75).abs() < 1e-9);
        assert!((keepout_clearance_mm(&large) - 10.75).abs() < 1e-9);
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let ks = keepouts_xy_frame(&small, &frame);
        let kl = keepouts_xy_frame(&large, &frame);
        // Far point may be free for small tool but blocked for large.
        assert!(!inside_keepout(8.0, 0.0, &ks) || inside_keepout(8.0, 0.0, &kl));
        assert!(inside_keepout(8.0, 0.0, &kl));
    }
}

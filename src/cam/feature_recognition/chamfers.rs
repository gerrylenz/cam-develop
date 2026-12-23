//! Fasen, Fall B — chamfer faces of the model.
//!
//! A chamfer face is a planar face inclined 10°…80° to the spindle axis
//! (+Z) and facing up, or a cone with its axis along +Z, that meets a
//! horizontal face above it and a wall below it at convex edges (AAG). Its
//! angle to the axis α = 90° − tilt of the plane (cone: its semi-angle), its
//! height h the face's Z extent, its width b = h · tan α.
//!
//! Connected chamfer faces along one wire of the face above form one chamfer
//! feature: that wire (the chamfer's top edge), moved b into the free side,
//! is the virtual sharp edge the operation works on — outward of the outer
//! wire (part inside), into an opening for an inner wire (part outside).
//! A wire chamfered only along a part of it gives an open chamfer: that run
//! of the wire, turned so the part lies on its right, moved b to its left.
//!
//! A free-form (BSpline) face of the same angle joining chamfer faces is
//! part of the chamfer (transition pieces between arc and line); a top face
//! split into coplanar pieces is taken as their union.

use crate::cad::geometry::{CadBody, CadDocument, CadFace, CadSurfaceKind};
use crate::cad::topology_query::face_wire_polylines;
use crate::cam::feature::{CamFeature, ChamferGeom, FeatureKind, RecognitionStatus};
use crate::cam::feature_recognition::graph::{Convexity, FaceGraph};
/// Chord tolerance of the wires a chamfer is found on [mm]: coarser than
/// [`crate::cam::feature_recognition::wire_poly::DEFAULT_CHORD_TOL_MM`]. Finer
/// wire points fall between the mesh boxes of free-form transition faces
/// and would split a closed chamfer into open runs.
const CHAMFER_CHORD_TOL_MM: f64 = 0.05;
use crate::scene::object_id::{FaceId, FeatureId, IdGenerator};
use glam::DVec3;
use std::collections::{HashMap, HashSet};

/// Inclination of a chamfer face to the axis accepted [deg].
const TILT_MIN_DEG: f64 = 10.0;
const TILT_MAX_DEG: f64 = 80.0;
/// Faces of one chamfer may differ this much in angle [deg].
const ANGLE_SPREAD_DEG: f64 = 0.5;
/// Widest chamfer [mm]: an inclined face wider than a chamfer mill reaches
/// (Ø10 at 90°: ≈ 4.5) stays an inclined planar face (Planfräsen).
const MAX_WIDTH_MM: f64 = 5.0;
/// A wire point lies on a chamfer face when this close to its box [mm].
const ON_FACE_MM: f64 = 0.05;

/// Angle α of a chamfer face to the +Z axis [deg], or `None`; free-form
/// faces by their centre normal (accepted only between chamfer faces).
fn chamfer_angle(f: &CadFace) -> Option<f64> {
    let up = DVec3::Z;
    match f.surface_kind {
        CadSurfaceKind::Plane | CadSurfaceKind::BSpline => {
            let c = f.normal.normalize_or_zero().dot(up);
            if c <= 0.0 {
                return None;
            }
            let tilt = c.clamp(-1.0, 1.0).acos().to_degrees();
            (TILT_MIN_DEG..=TILT_MAX_DEG).contains(&tilt).then_some(90.0 - tilt)
        }
        CadSurfaceKind::Cone => {
            let axis = f.cone_axis?.normalize_or_zero();
            if axis.dot(up).abs() < 0.999 {
                return None;
            }
            let a = f.cone_semi_angle?.abs().to_degrees();
            (TILT_MIN_DEG..=TILT_MAX_DEG).contains(&a).then_some(a)
        }
        _ => None,
    }
}

fn horizontal_up(f: &CadFace) -> bool {
    f.surface_kind == CadSurfaceKind::Plane && f.normal.normalize_or_zero().dot(DVec3::Z) > 0.999
}

fn wall(f: &CadFace) -> bool {
    match f.surface_kind {
        CadSurfaceKind::Plane => f.normal.normalize_or_zero().dot(DVec3::Z).abs() < 0.02,
        CadSurfaceKind::Cylinder => f.cylinder_axis.is_some_and(|a| a.normalize_or_zero().dot(DVec3::Z).abs() > 0.999),
        _ => false,
    }
}

/// Chamfer features of the document (owned faces are skipped).
pub fn recognize_chamfers(
    doc: &CadDocument,
    ids: &mut IdGenerator,
    graphs: &[FaceGraph],
    owned: &HashSet<FaceId>,
) -> Vec<CamFeature> {
    let mut out = Vec::new();
    for (body, g) in doc.bodies.iter().zip(graphs) {
        out.extend(body_chamfers(body, g, ids, owned));
    }
    out
}

fn body_chamfers(body: &CadBody, g: &FaceGraph, ids: &mut IdGenerator, owned: &HashSet<FaceId>) -> Vec<CamFeature> {
    let by_id: HashMap<FaceId, &CadFace> = body.faces.iter().map(|f| (f.id, f)).collect();
    let convex = |id: FaceId| -> Vec<FaceId> {
        g.adjacencies
            .iter()
            .filter(|e| e.convexity == Convexity::Convex && (e.a == id || e.b == id))
            .map(|e| if e.a == id { e.b } else { e.a })
            .collect()
    };
    // A horizontal face above (convex edge), a wall below.
    let chamfer_frame = |f: &CadFace| -> bool {
        let nb: Vec<&CadFace> = convex(f.id).iter().filter_map(|id| by_id.get(id).copied()).collect();
        let top = nb.iter().any(|n| horizontal_up(n) && n.center.z >= f.center.z);
        // The wall below, whatever the graph calls the edge: its convexity is
        // judged from face centres, which a concave curved wall (the waist of
        // a figure-8 outline) puts on the wrong side — a wall reaching up to
        // the chamfer's lower rim is the chamfer's wall.
        let z_lo = f.bounding_box.map_or(f.center.z, |b| b.min.z);
        let below = g.neighbors.get(&f.id).into_iter().flatten().filter_map(|id| by_id.get(id).copied()).any(|n| {
            wall(n) && n.bounding_box.is_some_and(|b| b.max.z <= z_lo + ON_FACE_MM)
        });
        top && below
    };
    // Chamfer faces: angle, a horizontal face above, a wall below.
    let mut cand: HashMap<FaceId, f64> = HashMap::new();
    for f in &body.faces {
        if owned.contains(&f.id) {
            continue;
        }
        if f.surface_kind == CadSurfaceKind::BSpline {
            continue; // below, only as a link between chamfer faces
        }
        let Some(alpha) = chamfer_angle(f) else {
            continue;
        };
        if chamfer_frame(f) {
            cand.insert(f.id, alpha);
        }
    }
    // Free-form links: same angle as a neighbouring chamfer face, same top
    // and wall (chains of them as well).
    loop {
        let mut added = false;
        for f in body.faces.iter().filter(|f| f.surface_kind == CadSurfaceKind::BSpline) {
            if owned.contains(&f.id) || cand.contains_key(&f.id) {
                continue;
            }
            let Some(alpha) = chamfer_angle(f) else {
                continue;
            };
            let linked = g.neighbors.get(&f.id).into_iter().flatten().any(|n| {
                cand.get(n).is_some_and(|a| (a - alpha).abs() <= ANGLE_SPREAD_DEG)
            });
            if linked && chamfer_frame(f) {
                cand.insert(f.id, alpha);
                added = true;
            }
        }
        if !added {
            break;
        }
    }
    // Connected groups (chamfer faces meeting each other at corners).
    let mut seen: HashSet<FaceId> = HashSet::new();
    let mut out = Vec::new();
    let mut keys: Vec<FaceId> = cand.keys().copied().collect();
    keys.sort_by_key(|f| f.0);
    for start in keys {
        if !seen.insert(start) {
            continue;
        }
        let mut group = vec![start];
        let mut stack = vec![start];
        while let Some(f) = stack.pop() {
            for n in g.neighbors.get(&f).into_iter().flatten() {
                if cand.contains_key(n) && seen.insert(*n) {
                    group.push(*n);
                    stack.push(*n);
                }
            }
        }
        out.extend(group_features(body, &by_id, &convex, &cand, &group, ids));
    }
    out
}

fn group_features(
    body: &CadBody,
    by_id: &HashMap<FaceId, &CadFace>,
    convex: &dyn Fn(FaceId) -> Vec<FaceId>,
    cand: &HashMap<FaceId, f64>,
    group: &[FaceId],
    ids: &mut IdGenerator,
) -> Vec<CamFeature> {
    group_features_opt(body, by_id, convex, cand, group, ids).unwrap_or_default()
}

fn group_features_opt(
    body: &CadBody,
    by_id: &HashMap<FaceId, &CadFace>,
    convex: &dyn Fn(FaceId) -> Vec<FaceId>,
    cand: &HashMap<FaceId, f64>,
    group: &[FaceId],
    ids: &mut IdGenerator,
) -> Option<Vec<CamFeature>> {
    let faces: Vec<&CadFace> = group.iter().filter_map(|id| by_id.get(id).copied()).collect();
    let angles: Vec<f64> = group.iter().filter_map(|id| cand.get(id).copied()).collect();
    let (amin, amax) = angles.iter().fold((f64::MAX, f64::MIN), |m, a| (m.0.min(*a), m.1.max(*a)));
    if amax - amin > ANGLE_SPREAD_DEG {
        return None;
    }
    let alpha = angles.iter().sum::<f64>() / angles.len() as f64;
    let boxes: Vec<_> = faces.iter().filter_map(|f| f.bounding_box).collect();
    if boxes.len() != faces.len() {
        return None;
    }
    let z_hi = boxes.iter().map(|b| b.max.z).fold(f64::MIN, f64::max);
    let z_lo = boxes.iter().map(|b| b.min.z).fold(f64::MAX, f64::min);
    let h = z_hi - z_lo;
    if h <= 1e-3 {
        return None;
    }
    let b = h * alpha.to_radians().tan();
    if b > MAX_WIDTH_MM {
        return None;
    }
    // The face above: horizontal, convex to the group, its plane on the
    // chamfer's top.
    let mut tops: Vec<&CadFace> = group
        .iter()
        .flat_map(|id| convex(*id))
        .filter_map(|id| by_id.get(&id).copied())
        .filter(|f| horizontal_up(f) && (f.center.z - z_hi).abs() < 0.05)
        .collect();
    tops.sort_by_key(|f| f.id.0);
    tops.dedup_by_key(|f| f.id.0);
    let top = tops.iter().copied().max_by(|a, b| a.area.total_cmp(&b.area))?;
    let (outer, inners) = if tops.len() == 1 {
        face_wire_polylines(body, top.local_index, CHAMFER_CHORD_TOL_MM).ok()?
    } else {
        top_union_wires(body, &tops, z_hi)?
    };
    // The wire of the top face the chamfer runs along: every point on a
    // chamfer face (a chamfer along part of a wire is left out).
    let in_box = |bb: &crate::geometry::bounding_box::Aabb, p: &DVec3| {
        p.x >= bb.min.x - ON_FACE_MM
            && p.x <= bb.max.x + ON_FACE_MM
            && p.y >= bb.min.y - ON_FACE_MM
            && p.y <= bb.max.y + ON_FACE_MM
            && (p.z - z_hi).abs() <= ON_FACE_MM
    };
    // Face boxes come from the mesh (short of a curved face by up to the
    // tessellation deflection): a cone face is judged by its exact geometry —
    // the point at the cone's radius for its height; a cone running once
    // round takes every angle, an arc piece also needs its box.
    let on_group = |p: &DVec3| {
        faces.iter().zip(&boxes).any(|(f, bb)| match cone_contains(f, p) {
            Some((on, full)) => on && (full || in_box(bb, p)),
            None => in_box(bb, p),
        })
    };
    let wires = std::iter::once((outer, true)).chain(inners.into_iter().map(|w| (w, false)));
    let key = format!(
        "chamfer.{}.{}",
        body.id.0,
        group.iter().map(|f| f.0.to_string()).collect::<Vec<_>>().join("-")
    );
    let name = t!(
        "recognition.chamfer",
        b = format!("{b:.2}"),
        angle = format!("{:.0}", 2.0 * alpha),
        face = group.iter().map(|f| f.0).min().unwrap_or(0)
    );
    let make = |edge: Vec<DVec3>, part_inside: bool, open: bool, key: String, ids: &mut IdGenerator| {
        let n = edge.len() as f64;
        let centre = edge.iter().fold(DVec3::ZERO, |s, p| s + *p / n);
        let (x0, x1, y0, y1) = edge.iter().fold((f64::MAX, f64::MIN, f64::MAX, f64::MIN), |m, p| {
            (m.0.min(p.x), m.1.max(p.x), m.2.min(p.y), m.3.max(p.y))
        });
        let mut feat = CamFeature::contour(
            FeatureId(ids.next()),
            name.clone(),
            body.id,
            group.to_vec(),
            centre,
            DVec3::Z,
            (x1 - x0).max(y1 - y0),
            !open,
            body.bounding_box,
            0.9,
        );
        feat.kind = FeatureKind::Chamfer;
        feat.recognition = RecognitionStatus::Auto;
        feat.dimensions.primary = (x1 - x0).max(y1 - y0);
        feat.dimensions.secondary = (x1 - x0).min(y1 - y0);
        feat.dimensions.depth = h;
        feat.boundary_polyline = edge;
        feat.stable_key = key;
        feat.chamfer = Some(ChamferGeom {
            part_inside,
            model_width: Some(b),
            model_half_angle_deg: Some(alpha),
            open,
        });
        feat
    };
    let mut out = Vec::new();
    for (wire, part_inside) in wires {
        if wire.len() < 3 {
            continue;
        }
        let on: Vec<bool> = wire.iter().map(on_group).collect();
        if on.iter().all(|o| *o) {
            // The whole wire: a closed chamfer.
            let xy: Vec<(f64, f64)> = wire.iter().map(|p| (p.x, p.y)).collect();
            // Free side: outward of the outer wire, into the opening of an inner one.
            let delta = if part_inside { b } else { -b };
            let rings = crate::cam::toolpath_gen::poly_offset::offset_closed_xy_multi(&xy, delta);
            let ring = rings.into_iter().max_by(|a, c| {
                crate::cam::toolpath_gen::poly_offset::signed_area(a)
                    .abs()
                    .total_cmp(&crate::cam::toolpath_gen::poly_offset::signed_area(c).abs())
            })?;
            if ring.len() < 3 {
                return None;
            }
            let edge: Vec<DVec3> = ring.iter().map(|&(x, y)| DVec3::new(x, y, z_hi)).collect();
            out.push(make(edge, part_inside, false, key.clone(), ids));
            continue;
        }
        // Runs of the wire along the chamfer: open chamfers.
        for (k, run) in wire_runs(&wire, &on).into_iter().enumerate() {
            let mut xy: Vec<(f64, f64)> = run.iter().map(|p| (p.x, p.y)).collect();
            // Part on the right: the outer wire counter-clockwise has the
            // face (part) on its left, an inner one has the opening there.
            let ccw = crate::cam::toolpath_gen::poly_offset::signed_area(
                &wire.iter().map(|p| (p.x, p.y)).collect::<Vec<_>>(),
            ) > 0.0;
            if ccw == part_inside {
                xy.reverse();
            }
            let side = crate::cam::toolpath_gen::poly_offset::offset_open_left_xy(&xy, b);
            if side.len() < 2 {
                continue;
            }
            let edge: Vec<DVec3> = side.iter().map(|&(x, y)| DVec3::new(x, y, z_hi)).collect();
            out.push(make(edge, true, true, format!("{key}.{k}"), ids));
        }
    }
    (!out.is_empty()).then_some(out)
}

/// For an analytic cone face: whether `p` lies on the cone (distance from
/// its axis = cone radius at that height, ±[`ON_FACE_MM`]) and whether the face
/// runs once round (its area ≥ 85 % of the full frustum). `None`: no cone data.
fn cone_contains(f: &CadFace, p: &DVec3) -> Option<(bool, bool)> {
    if f.surface_kind != CadSurfaceKind::Cone {
        return None;
    }
    let (apex, axis, semi) = (f.cone_apex?, f.cone_axis?.normalize_or_zero(), f.cone_semi_angle?);
    let (r0, r1, depth) = (f.cone_r_min?, f.cone_r_max?, f.cone_depth?);
    let tan = semi.abs().tan();
    if axis.length_squared() < 0.5 || !tan.is_finite() || tan < 1e-9 {
        return None;
    }
    let d = *p - apex;
    let t = d.dot(axis);
    let radial = (d - axis * t).length();
    let on = (radial - t.abs() * tan).abs() <= ON_FACE_MM;
    let full_area = std::f64::consts::PI * (r0 + r1) * depth / semi.abs().cos();
    let full = full_area > 1e-9 && f.area >= full_area * 0.85;
    Some((on, full))
}

/// Wires of the union of coplanar horizontal faces at `z`: the outer wire
/// (the largest counter-clockwise ring) and the holes inside it; further
/// outlines (faces not joined to it) are left out.
pub(crate) fn top_union_wires(body: &CadBody, tops: &[&CadFace], z: f64) -> Option<(Vec<DVec3>, Vec<Vec<DVec3>>)> {
    use crate::cam::toolpath_gen::adaptive::{difference, offset};
    use crate::cam::toolpath_gen::poly_offset::signed_area;
    let xy = |w: &[DVec3]| -> Vec<(f64, f64)> { w.iter().map(|p| (p.x, p.y)).collect() };
    let mut outers = Vec::new();
    let mut holes = Vec::new();
    for f in tops {
        let (o, ins) = face_wire_polylines(body, f.local_index, CHAMFER_CHORD_TOL_MM).ok()?;
        let mut o = xy(&o);
        if signed_area(&o) < 0.0 {
            o.reverse();
        }
        outers.push(o);
        holes.extend(ins.iter().map(|w| xy(w)));
    }
    // Merged, the seams between the pieces closed (10 µm in and out).
    const SEAM: f64 = 0.01;
    let merged = offset(&offset(&outers, SEAM, false), -SEAM, false);
    let rings = if holes.is_empty() { merged } else { difference(&merged, &holes) };
    let mut ccw: Vec<Vec<(f64, f64)>> = Vec::new();
    let mut others: Vec<Vec<(f64, f64)>> = Vec::new();
    for r in rings {
        if signed_area(&r) > 0.0 { ccw.push(r) } else { others.push(r) }
    }
    ccw.sort_by(|a, b| signed_area(b).total_cmp(&signed_area(a)));
    let outer = ccw.into_iter().next()?;
    others.retain(|h| h.first().is_some_and(|q| crate::cam::toolpath_gen::region::point_in_poly(q.0, q.1, &outer)));
    let lift = |r: &[(f64, f64)]| -> Vec<DVec3> { r.iter().map(|&(x, y)| DVec3::new(x, y, z)).collect() };
    Some((lift(&outer), others.iter().map(|r| lift(r)).collect()))
}

/// Maximal runs (≥ 2 points, in wire order) of a closed wire's points that
/// lie on the chamfer, `on` true for each such point (not all of them).
fn wire_runs(wire: &[DVec3], on: &[bool]) -> Vec<Vec<DVec3>> {
    let n = wire.len();
    let mut runs = Vec::new();
    for s in (0..n).filter(|&i| on[i] && !on[(i + n - 1) % n]) {
        let run: Vec<DVec3> = (0..n).map(|k| (s + k) % n).take_while(|&i| on[i]).map(|i| wire[i]).collect();
        if run.len() >= 2 {
            runs.push(run);
        }
    }
    runs
}

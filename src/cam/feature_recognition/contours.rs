//! Outer / inner contour features (Phase 51 / Prompt 8 §6.4).

use crate::cad::geometry::CadDocument;
use crate::cad::occt_cyl::query_brep_faces_topo;
use crate::cad::surface_query::classify_document_surfaces;
use crate::cad::topology_query::face_wire_polylines;
use crate::cam::feature::CamFeature;
use crate::cam::feature_recognition::wire_poly::closed_loops_from_edge_ids;
use crate::scene::object_id::{FeatureId, IdGenerator};
use glam::DVec3;

/// Extents (u,v) and polyline perimeter in the plane of `normal`.
fn wire_extents_and_perimeter(poly: &[DVec3], normal: DVec3) -> Option<(f64, f64, f64)> {
    if poly.len() < 3 {
        return None;
    }
    let n = normal.normalize_or_zero();
    if n.length_squared() < 1e-12 {
        return None;
    }
    let x_hat = if n.z.abs() < 0.9 {
        n.cross(DVec3::Z).normalize_or_zero()
    } else {
        n.cross(DVec3::X).normalize_or_zero()
    };
    if x_hat.length_squared() < 1e-12 {
        return None;
    }
    let y_hat = n.cross(x_hat).normalize_or_zero();
    let origin = poly[0];
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    let mut peri = 0.0;
    for w in poly.windows(2) {
        peri += (w[1] - w[0]).length();
    }
    for p in poly {
        let d = *p - origin;
        let u = d.dot(x_hat);
        let v = d.dot(y_hat);
        u_min = u_min.min(u);
        u_max = u_max.max(u);
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }
    if !u_min.is_finite() || peri < 1e-9 {
        return None;
    }
    Some((u_max - u_min, v_max - v_min, peri))
}

/// Height over which the outer contour is cut: from the carrier face down to
/// the body bottom, but only as far as no part of the body lies outside the
/// outline (a wider section below would be cut into). 0 without an outline.
pub(crate) fn outline_depth(
    body: &crate::cad::geometry::CadBody,
    bb: &crate::geometry::bounding_box::Aabb,
    center: DVec3,
    n: DVec3,
    outline: &[DVec3],
) -> f64 {
    if outline.len() < 3 {
        return 0.0;
    }
    let bottom = (0..8)
        .map(|i| {
            let pick = |bit: usize, lo: f64, hi: f64| if i & bit == 0 { lo } else { hi };
            DVec3::new(pick(1, bb.min.x, bb.max.x), pick(2, bb.min.y, bb.max.y), pick(4, bb.min.z, bb.max.z))
        })
        .map(|c| (c - center).dot(n))
        .fold(f64::INFINITY, f64::min);
    let full = (-bottom).max(0.0);
    let Ok(dir) = tempfile::tempdir() else {
        return 0.0;
    };
    let path = dir.path().join("body.brep");
    if std::fs::write(&path, body.occt_shape.brep_bytes()).is_err() {
        return 0.0;
    }
    let wires: Vec<Vec<DVec3>> = crate::cad::occt_cyl::query_brep_face_wire_points(&path, 0.05)
        .into_iter()
        .map(|w| w.points)
        .collect();
    if wires.is_empty() {
        // Body unknown: no depth beyond the plane (as before).
        return 0.0;
    }
    match depth_limit(&wires, center, n, outline) {
        Some(limit) => limit.clamp(0.0, full),
        None => full,
    }
}

/// Depth below the face (along `n` from `center`) of the highest body edge
/// point that lies outside the outline; None: nothing outside. Edges are
/// sampled every 0.5 mm, so a wall leaving the outline right below the face
/// (outward draft) is found, not only its far end.
fn depth_limit(wires: &[Vec<DVec3>], center: DVec3, n: DVec3, outline: &[DVec3]) -> Option<f64> {
    // Chord tolerance of the wires (0.05) plus margin: wall points below a
    // sampled arc may lie that far outside its chords.
    const ON_OUTLINE_MM: f64 = 0.06;
    const STEP_MM: f64 = 0.5;
    let x_hat = if n.z.abs() < 0.9 { n.cross(DVec3::Z) } else { n.cross(DVec3::X) }.normalize_or_zero();
    let y_hat = n.cross(x_hat).normalize_or_zero();
    let uv = |p: DVec3| ((p - center).dot(x_hat), (p - center).dot(y_hat));
    let poly: Vec<(f64, f64)> = outline.iter().map(|p| uv(*p)).collect();
    let inside_or_on = |(x, y): (f64, f64)| {
        let mut inside = false;
        let mut near = f64::INFINITY;
        for i in 0..poly.len() {
            let (ax, ay) = poly[i];
            let (bx, by) = poly[(i + 1) % poly.len()];
            if (ay > y) != (by > y) && x < ax + (y - ay) / (by - ay) * (bx - ax) {
                inside = !inside;
            }
            let (dx, dy) = (bx - ax, by - ay);
            let t = (((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy).max(1e-18)).clamp(0.0, 1.0);
            near = near.min((x - ax - t * dx).hypot(y - ay - t * dy));
        }
        inside || near <= ON_OUTLINE_MM
    };
    let mut limit = f64::NEG_INFINITY;
    let mut test = |p: DVec3| {
        let h = (p - center).dot(n);
        if h < -1e-6 && h > limit && !inside_or_on(uv(p)) {
            limit = h;
        }
    };
    for w in wires {
        if let Some(&p) = w.first() {
            test(p);
        }
        for seg in w.windows(2) {
            let k = ((seg[1] - seg[0]).length() / STEP_MM).ceil().max(1.0) as usize;
            for i in 1..=k {
                test(seg[0].lerp(seg[1], i as f64 / k as f64));
            }
        }
    }
    limit.is_finite().then_some(-limit)
}

/// An outer contour shallower than this is no contour (nothing to cut) [mm].
const MIN_OUTER_DEPTH_MM: f64 = 1.0;

/// A broken top edge is at most this deep (share of the body height).
const EDGE_BREAK_MAX_SHARE: f64 = 0.5;
/// Section this far below the break [mm].
const BELOW_BREAK_MM: f64 = 0.05;

/// Outline of the walls when the outer edge of the top `face` is broken:
/// faces that start at the top plane, are neither walls nor horizontal
/// (chamfers, rounds) and reach outside the top outline form a ring at most
/// half the body high; the body section just below that ring, lifted to the
/// top plane, is the outline (when it holds the top outline). `None`: the
/// top outline is the outline (sharp edge, or a draft over the height).
fn broken_edge_outline(
    body: &crate::cad::geometry::CadBody,
    face: &crate::cad::geometry::CadFace,
    n: DVec3,
    outline: &[DVec3],
) -> Option<Vec<DVec3>> {
    use crate::cad::geometry::CadSurfaceKind as S;
    if outline.len() < 3 {
        return None;
    }
    let top = face.center.dot(n);
    let x_hat = if n.z.abs() < 0.9 { n.cross(DVec3::Z) } else { n.cross(DVec3::X) }.normalize_or_zero();
    let y_hat = n.cross(x_hat).normalize_or_zero();
    let uv = |p: DVec3| (p.dot(x_hat), p.dot(y_hat));
    let poly: Vec<(f64, f64)> = outline.iter().map(|p| uv(*p)).collect();
    let outside = |q: (f64, f64)| {
        let mut ins = false;
        let mut near = f64::INFINITY;
        for i in 0..poly.len() {
            let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
            if (a.1 > q.1) != (b.1 > q.1) && q.0 < a.0 + (q.1 - a.1) * (b.0 - a.0) / (b.1 - a.1) {
                ins = !ins;
            }
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let t = (((q.0 - a.0) * dx + (q.1 - a.1) * dy) / (dx * dx + dy * dy).max(1e-18)).clamp(0.0, 1.0);
            near = near.min((q.0 - a.0 - t * dx).hypot(q.1 - a.1 - t * dy));
        }
        !ins && near > 0.06
    };
    fn corners(b: &crate::geometry::bounding_box::Aabb) -> impl Iterator<Item = DVec3> + '_ {
        (0..8).map(move |i| {
            let pick = |bit: usize, lo: f64, hi: f64| if i & bit == 0 { lo } else { hi };
            DVec3::new(pick(1, b.min.x, b.max.x), pick(2, b.min.y, b.max.y), pick(4, b.min.z, b.max.z))
        })
    }
    let wall = |f: &crate::cad::geometry::CadFace| match f.surface_kind {
        S::Plane => f.normal.normalize_or_zero().dot(n).abs() < 0.02,
        S::Cylinder => f.cylinder_axis.is_some_and(|a| a.normalize_or_zero().dot(n).abs() > 0.999),
        _ => false,
    };
    let horizontal = |f: &crate::cad::geometry::CadFace| {
        f.surface_kind == S::Plane && f.normal.normalize_or_zero().dot(n).abs() > 0.999
    };
    let body_bb = body.bounding_box?;
    let height = top - corners(&body_bb).map(|c| c.dot(n)).fold(f64::INFINITY, f64::min);
    let mut ring_depth: Option<f64> = None;
    for f in body.faces.iter().filter(|f| f.id != face.id && !wall(f) && !horizontal(f)) {
        let Some(bb) = f.bounding_box else { continue };
        let hi = corners(&bb).map(|c| c.dot(n)).fold(f64::NEG_INFINITY, f64::max);
        if (hi - top).abs() > 0.05 || !corners(&bb).any(|c| outside(uv(c))) {
            continue;
        }
        let lo = corners(&bb).map(|c| c.dot(n)).fold(f64::INFINITY, f64::min);
        ring_depth = Some(ring_depth.unwrap_or(0.0).max(top - lo));
    }
    let depth = ring_depth?;
    if depth <= 1e-6 || depth > height * EDGE_BREAK_MAX_SHARE {
        return None;
    }
    let dir = tempfile::tempdir().ok()?;
    let path = dir.path().join("body.brep");
    std::fs::write(&path, body.occt_shape.brep_bytes()).ok()?;
    let origin = face.center - n * (depth + BELOW_BREAK_MM);
    let pieces = crate::cad::occt_cyl::brep_plane_section(&path, origin, n, 0.05).ok()?;
    let loops = join_loops(pieces.into_iter().map(|p| p.points).collect());
    let area = |l: &[DVec3]| {
        let r: Vec<(f64, f64)> = l.iter().map(|p| uv(*p)).collect();
        (0..r.len()).map(|i| r[i].0 * r[(i + 1) % r.len()].1 - r[(i + 1) % r.len()].0 * r[i].1).sum::<f64>().abs() * 0.5
    };
    let walls = loops.into_iter().filter(|l| l.len() >= 3).max_by(|a, b| area(a).total_cmp(&area(b)))?;
    let lifted: Vec<DVec3> = walls.iter().map(|p| *p + n * (top - p.dot(n))).collect();
    // The wall outline holds the top outline.
    let wpoly: Vec<(f64, f64)> = lifted.iter().map(|p| uv(*p)).collect();
    let holds = |q: (f64, f64)| {
        let mut ins = false;
        let mut near = f64::INFINITY;
        for i in 0..wpoly.len() {
            let (a, b) = (wpoly[i], wpoly[(i + 1) % wpoly.len()]);
            if (a.1 > q.1) != (b.1 > q.1) && q.0 < a.0 + (q.1 - a.1) * (b.0 - a.0) / (b.1 - a.1) {
                ins = !ins;
            }
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let t = (((q.0 - a.0) * dx + (q.1 - a.1) * dy) / (dx * dx + dy * dy).max(1e-18)).clamp(0.0, 1.0);
            near = near.min((q.0 - a.0 - t * dx).hypot(q.1 - a.1 - t * dy));
        }
        ins || near <= 0.06
    };
    poly.iter().all(|q| holds(*q)).then_some(lifted)
}

/// Share of the bottom outline's length that must lie on the top outline.
const NOTCHED_SHARE: f64 = 0.5;

/// Point `q` inside the closed polygon `poly` or within `tol` of it.
fn inside_or_on(poly: &[(f64, f64)], q: (f64, f64), tol: f64) -> bool {
    let mut ins = false;
    let mut near = f64::INFINITY;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        if (a.1 > q.1) != (b.1 > q.1) && q.0 < a.0 + (q.1 - a.1) * (b.0 - a.0) / (b.1 - a.1) {
            ins = !ins;
        }
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let t = (((q.0 - a.0) * dx + (q.1 - a.1) * dy) / (dx * dx + dy * dy).max(1e-18)).clamp(0.0, 1.0);
        near = near.min((q.0 - a.0 - t * dx).hypot(q.1 - a.1 - t * dy));
    }
    ins || near <= tol
}

/// The outline of the largest face facing away from `n` (the bottom),
/// lifted to the plane of the top `face`, when the top outline lies inside
/// it and at least [`NOTCHED_SHARE`] of its length runs on the top outline
/// (the top is the part's outline with notches at the rim — not a narrower
/// section standing on a wider one). The caller keeps it only when the part
/// stays inside it deeper than inside the top outline.
fn notched_top_silhouette(
    body: &crate::cad::geometry::CadBody,
    face: &crate::cad::geometry::CadFace,
    n: DVec3,
    outline: &[DVec3],
) -> Option<Vec<DVec3>> {
    const ON_MM: f64 = 0.06;
    const STEP_MM: f64 = 0.5;
    if outline.len() < 3 {
        return None;
    }
    let bottom = body
        .faces
        .iter()
        .filter(|f| f.surface_kind.is_planar() && f.normal.normalize_or_zero().dot(n) < -0.999)
        .max_by(|a, b| a.area.total_cmp(&b.area))?;
    let (outer, _) = face_wire_polylines(body, bottom.local_index, super::wire_poly::DEFAULT_CHORD_TOL_MM).ok()?;
    if outer.len() < 3 {
        return None;
    }
    let top = face.center.dot(n);
    let lifted: Vec<DVec3> = outer.iter().map(|p| *p + n * (top - p.dot(n))).collect();
    let x_hat = if n.z.abs() < 0.9 { n.cross(DVec3::Z) } else { n.cross(DVec3::X) }.normalize_or_zero();
    let y_hat = n.cross(x_hat).normalize_or_zero();
    let uv = |p: &DVec3| (p.dot(x_hat), p.dot(y_hat));
    let top_poly: Vec<(f64, f64)> = outline.iter().map(uv).collect();
    let sil: Vec<(f64, f64)> = lifted.iter().map(uv).collect();
    if !top_poly.iter().all(|q| inside_or_on(&sil, *q, ON_MM)) {
        return None;
    }
    // Length of the bottom outline on the top outline.
    let on_top = |q: (f64, f64)| {
        (0..top_poly.len()).any(|i| {
            let (a, b) = (top_poly[i], top_poly[(i + 1) % top_poly.len()]);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let t = (((q.0 - a.0) * dx + (q.1 - a.1) * dy) / (dx * dx + dy * dy).max(1e-18)).clamp(0.0, 1.0);
            (q.0 - a.0 - t * dx).hypot(q.1 - a.1 - t * dy) <= ON_MM
        })
    };
    let (mut total, mut shared) = (0.0, 0.0);
    for i in 0..sil.len() {
        let (a, b) = (sil[i], sil[(i + 1) % sil.len()]);
        let len = (b.0 - a.0).hypot(b.1 - a.1);
        let k = (len / STEP_MM).ceil().max(1.0) as usize;
        for j in 0..k {
            let t = (j as f64 + 0.5) / k as f64;
            total += len / k as f64;
            if on_top((a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)) {
                shared += len / k as f64;
            }
        }
    }
    (total > 0.0 && shared >= NOTCHED_SHARE * total).then_some(lifted)
}

/// Section pieces joined end to end into closed loops (first point not
/// repeated); pieces that do not close are dropped.
pub(crate) fn join_loops(mut pieces: Vec<Vec<DVec3>>) -> Vec<Vec<DVec3>> {
    const JOIN_MM: f64 = 0.01;
    pieces.retain(|p| p.len() >= 2);
    let mut loops = Vec::new();
    while let Some(mut cur) = pieces.pop() {
        loop {
            let (start, end) = (cur[0], *cur.last().unwrap());
            if cur.len() > 2 && start.distance(end) <= JOIN_MM {
                cur.pop();
                loops.push(cur);
                break;
            }
            let Some(i) = pieces
                .iter()
                .position(|p| p[0].distance(end) <= JOIN_MM || p.last().unwrap().distance(end) <= JOIN_MM)
            else {
                break;
            };
            let mut next = pieces.swap_remove(i);
            if next[0].distance(end) > JOIN_MM {
                next.reverse();
            }
            cur.extend(next.into_iter().skip(1));
        }
    }
    loops
}

/// Outline of the vertical walls under a slanted top `face`: the largest loop
/// of a horizontal body section just below the face's lowest point (just
/// above the bottom when the slant reaches it), lifted to the body top.
fn vertical_outline_below_slant(
    body: &crate::cad::geometry::CadBody,
    face: &crate::cad::geometry::CadFace,
    bb: &crate::geometry::bounding_box::Aabb,
) -> Option<Vec<DVec3>> {
    // Just below the slant; a slant down to the bottom: just above the
    // bottom (the walls' footprint is widest there, the slant recedes above).
    let low = face.bounding_box?.min.z;
    let z = (low - BELOW_BREAK_MM).max(bb.min.z + BELOW_BREAK_MM);
    section_outline_at(body, face, bb, z)
}

/// The largest loop of the horizontal body section at height `z`, lifted to
/// the body top (`None`: no section there).
fn section_outline_at(
    body: &crate::cad::geometry::CadBody,
    face: &crate::cad::geometry::CadFace,
    bb: &crate::geometry::bounding_box::Aabb,
    z: f64,
) -> Option<Vec<DVec3>> {
    if z >= bb.max.z || z <= bb.min.z {
        return None;
    }
    let dir = tempfile::tempdir().ok()?;
    let path = dir.path().join("body.brep");
    std::fs::write(&path, body.occt_shape.brep_bytes()).ok()?;
    let origin = DVec3::new(face.center.x, face.center.y, z);
    let pieces = crate::cad::occt_cyl::brep_plane_section(&path, origin, DVec3::Z, 0.05).ok()?;
    let loops = join_loops(pieces.into_iter().map(|p| p.points).collect());
    let area = |l: &[DVec3]| crate::cam::toolpath_gen::poly_offset::signed_area(&l.iter().map(|p| (p.x, p.y)).collect::<Vec<_>>()).abs();
    let walls = loops.into_iter().filter(|l| l.len() >= 3).max_by(|a, b| area(a).total_cmp(&area(b)))?;
    Some(walls.into_iter().map(|p| DVec3::new(p.x, p.y, bb.max.z)).collect())
}

pub fn recognize_contours(
    doc: &mut CadDocument,
    ids: &mut IdGenerator,
) -> Result<Vec<CamFeature>, String> {
    let _ = classify_document_surfaces(doc).map_err(|e| e.to_string())?;
    let mut features = Vec::new();
    for body in &doc.bodies {
        let Some(bb) = body.bounding_box else {
            continue;
        };
        let size = bb.size();
        // The spindle is world +Z (fixed, accepted 2026-12-03): the contour
        // is cut from above. (The thinnest body extent flipped between axes
        // on cube-like parts.)
        let (up, aabb_length, aabb_width) = (DVec3::Z, size.x, size.y);
        // Prefer the largest planar face facing +up (flange plate top).
        // Mild tilt is allowed (cos≥0.85 ≈ 32°) for the carrier; a tilted
        // carrier still gives a vertical contour (below). Steeper inclined
        // faces are planned via PlanarFace + ContourMilling without inventing
        // a Contour feature from AABB.
        let carrier = body
            .faces
            .iter()
            .filter(|f| f.surface_kind.is_planar())
            .filter(|f| f.normal.normalize_or_zero().dot(up) > 0.85)
            .max_by(|a, b| a.area.partial_cmp(&b.area).unwrap());
        let Some(face) = carrier else {
            continue;
        };
        let face_n = {
            let n = face.normal.normalize_or_zero();
            if n.dot(up) >= 0.0 { n } else { -n }
        };

        let mut has_openings = false;
        if let Ok(dir) = tempfile::tempdir() {
            let path = dir.path().join("body.brep");
            if std::fs::write(&path, body.occt_shape.brep_bytes()).is_ok() {
                let topo = query_brep_faces_topo(&path);
                if let Some(ft) = topo
                    .iter()
                    .find(|t| t.face_index == face.local_index as i32)
                {
                    has_openings = ft.inner_wire_count > 0;
                }
            }
        }

        let edge_ids = face.edge_ids.clone();
        let mut outer_poly = Vec::new();
        let mut inner_polys = Vec::new();
        if let Ok((outer, inners)) = face_wire_polylines(body, face.local_index, super::wire_poly::DEFAULT_CHORD_TOL_MM) {
            if outer.len() >= 3 {
                outer_poly = outer;
                inner_polys = inners;
            }
        } else {
            let loops = closed_loops_from_edge_ids(body, &edge_ids, 0.05);
            if let Some(outer) = loops.first() {
                outer_poly = outer.clone();
                if loops.len() > 1 {
                    inner_polys = loops[1..].to_vec();
                }
            }
        }

        // A top split into coplanar pieces (seams through holes, lines
        // between arcs and flats): the outline of their union — the piece
        // the carrier belongs to.
        if face_n.dot(DVec3::Z) > 0.999 && outer_poly.len() >= 3 {
            let z = face.center.z;
            let tops: Vec<&crate::cad::geometry::CadFace> = body
                .faces
                .iter()
                .filter(|f| {
                    f.surface_kind.is_planar()
                        && f.normal.normalize_or_zero().dot(DVec3::Z) > 0.999
                        && (f.center.z - z).abs() < 0.05
                })
                .collect();
            if tops.len() > 1 {
                if let Some((o, ins)) = crate::cam::feature_recognition::chamfers::top_union_wires(body, &tops, z) {
                    let ring: Vec<(f64, f64)> = o.iter().map(|p| (p.x, p.y)).collect();
                    let holds_carrier = outer_poly.iter().all(|p| inside_or_on(&ring, (p.x, p.y), 0.06));
                    let area = |r: &[DVec3]| {
                        crate::cam::toolpath_gen::poly_offset::signed_area(&r.iter().map(|p| (p.x, p.y)).collect::<Vec<_>>()).abs()
                    };
                    if holds_carrier && area(&o) > area(&outer_poly) + 1e-3 {
                        outer_poly = o;
                        // Holes in the union; "Inseln" (and the inner contour
                        // from a recessed face) stay as the carrier says.
                        inner_polys = ins;
                    }
                }
            }
        }
        // The spindle is world +Z (fixed): an outer contour is cut with a
        // vertical axis along vertical walls. A tilted carrier (a slanted top)
        // gives the walls' outline from a horizontal section just below the
        // slant, lifted to the part top — not the slanted face's outline with
        // its normal (unmachinable, and its depth stopped at the first wall).
        let mut frame_n = face_n;
        let mut frame_c = face.center;
        let mut tilted = face_n.dot(DVec3::Z) < 0.999 && up == DVec3::Z;
        if tilted {
            match vertical_outline_below_slant(body, face, &bb) {
                Some(walls) => {
                    frame_n = DVec3::Z;
                    frame_c = walls.iter().copied().sum::<DVec3>() / walls.len() as f64;
                    outer_poly = walls;
                    inner_polys.clear();
                }
                // No section: as before (the slanted face's own outline).
                None => tilted = false,
            }
        }
        if !tilted {
            // Broken top edge (chamfer / round): the top face's outline lies
            // inside the walls — the contour follows the walls below the break.
            if let Some(walls) = broken_edge_outline(body, face, face_n, &outer_poly) {
                outer_poly = walls;
            }
        }
        // Openings at the rim (open pockets, cuts at an edge) notch the top
        // outline and stop its depth at their floors: the bottom outline,
        // when it is the part's outline and runs mostly on the top outline.
        let mut depth = outline_depth(body, &bb, frame_c, frame_n, &outer_poly);
        if !tilted {
            if let Some(sil) = notched_top_silhouette(body, face, face_n, &outer_poly) {
                let d = outline_depth(body, &bb, face.center, face_n, &sil);
                if d > depth + 1e-6 {
                    outer_poly = sil;
                    depth = d;
                }
            }
        }
        // No depth below the top outline (a part wider further down — an
        // upright part seen from above): the walls' footprint just above the
        // bottom, lifted to the top; still under 1 mm: no outer contour
        // rather than one of ~0 depth (accepted 2026-12-04).
        // The largest upward face is the floor of a cavity (a thin-walled
        // box: its rim is smaller than the pocket floor) — the walls rise
        // around it: no top; the walls' footprint just above the bottom, full
        // height (accepted 2026-12-05).
        let floor_carrier = up == DVec3::Z && {
            let g = crate::cam::feature_recognition::graph::build_face_graph(body);
            crate::cam::feature_recognition::graph::walls_rise_above(face, body, &g) == Some(true)
        };
        if (depth < MIN_OUTER_DEPTH_MM || floor_carrier) && up == DVec3::Z {
            let foot = section_outline_at(body, face, &bb, bb.min.z + BELOW_BREAK_MM).and_then(|walls| {
                let c = walls.iter().copied().sum::<DVec3>() / walls.len() as f64;
                let d = outline_depth(body, &bb, c, DVec3::Z, &walls);
                (d >= MIN_OUTER_DEPTH_MM).then_some((walls, c, d))
            });
            match foot {
                Some((walls, c, d)) => {
                    outer_poly = walls;
                    inner_polys.clear();
                    frame_n = DVec3::Z;
                    frame_c = c;
                    depth = d;
                }
                None => continue,
            }
        }
        let (length, width, contour_len, dims_from_wire) =
            if let Some((l, w, p)) = wire_extents_and_perimeter(&outer_poly, frame_n) {
                (l, w, p, true)
            } else {
                (
                    aabb_length,
                    aabb_width,
                    2.0 * (aabb_length + aabb_width),
                    false,
                )
            };

        let id = FeatureId(ids.next());
        // Inner wires of the carrier are openings (holes, pockets), no
        // islands — they are features of their own; the name stays plain
        // (accepted 2026-12-04).
        let name = t!("recognition.outer_contour", length = format!("{length:.0}"), width = format!("{width:.0}"));
        let mut feat = CamFeature::contour(
            id,
            name,
            body.id,
            // A cavity floor as carrier belongs to its pocket: the outer
            // contour then claims no face (it follows the walls' footprint).
            if floor_carrier { Vec::new() } else { vec![face.id] },
            frame_c,
            frame_n,
            contour_len,
            true,
            Some(bb),
            if dims_from_wire {
                0.9
            } else if has_openings || !edge_ids.is_empty() {
                0.75
            } else {
                0.55
            },
        );
        if !dims_from_wire {
            feat.geometry_uncertain = true;
        }
        // The constructor stores one length in both axes. The name already
        // uses the two wire extents; the stored size must match that, not the
        // perimeter of a badly ordered edge list.
        feat.dimensions.primary = length.max(width);
        feat.dimensions.secondary = length.min(width);
        feat.dimensions.depth = depth;
        feat.edge_ids = if floor_carrier { Vec::new() } else { edge_ids.clone() };
        feat.boundary_polyline = outer_poly;
        feat.inner_boundary_polylines = inner_polys;
        features.push(feat);

        // Emit a separate inner-contour feature when the top face has inner wires
        // and pocket floors exist (hole/pocket openings on the top).
        if has_openings {
            for other in &body.faces {
                if other.id == face.id || !other.surface_kind.is_planar() {
                    continue;
                }
                if other.area >= face.area * 0.5 {
                    continue;
                }
                // Only faces looking up carry an inner contour: one looking
                // down is a ceiling or the underside of a pillar — a feature
                // of the other pose („Seite auf Tisch“, accepted 2026-12-03).
                if other.normal.normalize_or_zero().dot(face_n) < 0.9 {
                    continue;
                }
                // Recessed below the carrier → inner contour carrier. A face
                // above it (a rim or island top over a large floor) is no
                // recess (accepted 2026-12-04).
                if face.center.dot(face_n) - other.center.dot(face_n) < 0.1 {
                    continue;
                }
                let iid = FeatureId(ids.next());
                let mut inner = CamFeature::contour(
                    iid,
                    t!("recognition.inner_contour", size = format!("{:.0}", other.area.sqrt())),
                    body.id,
                    vec![other.id],
                    other.center,
                    face_n,
                    other.area.sqrt() * 4.0,
                    true,
                    other.bounding_box,
                    0.65,
                );
                inner.edge_ids = other.edge_ids.clone();
                // Depth of the recess (accepted 2026-12-04): the walls rising
                // from this floor; without such walls, up to the carrier top.
                let g = crate::cam::feature_recognition::graph::build_face_graph(body);
                inner.dimensions.depth =
                    crate::cam::feature_recognition::graph::rising_wall_height(other, body, &g)
                        .unwrap_or_else(|| {
                            (face.center.dot(face_n) - other.center.dot(face_n)).max(0.0)
                        });
                if let Ok((outer, inners)) = face_wire_polylines(body, other.local_index, super::wire_poly::DEFAULT_CHORD_TOL_MM) {
                    if outer.len() >= 3 {
                        inner.boundary_polyline = outer;
                        inner.inner_boundary_polylines = inners;
                    }
                } else {
                    let iloops = closed_loops_from_edge_ids(body, &other.edge_ids, 0.05);
                    if let Some(outer) = iloops.first() {
                        inner.boundary_polyline = outer.clone();
                        if iloops.len() > 1 {
                            inner.inner_boundary_polylines = iloops[1..].to_vec();
                        }
                    }
                }
                features.push(inner);
                break; // one representative inner contour for v2
            }
        }
    }
    Ok(features)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(z: f64, h: f64) -> Vec<DVec3> {
        vec![
            DVec3::new(-h, -h, z),
            DVec3::new(h, -h, z),
            DVec3::new(h, h, z),
            DVec3::new(-h, h, z),
            DVec3::new(-h, -h, z),
        ]
    }

    /// Straight walls: nothing outside → full depth. Outward draft: the wall
    /// leaves the outline right below the face → depth ≈ 0. A wider section
    /// from z 3 down: the contour stops above it.
    #[test]
    fn depth_stops_where_the_body_leaves_the_outline() {
        let (c, n) = (DVec3::new(0.0, 0.0, 10.0), DVec3::Z);
        let top = square(10.0, 20.0);
        let side = |a: DVec3, b: DVec3| vec![a, b];
        let prism = vec![top.clone(), square(0.0, 20.0), side(DVec3::new(20.0, 20.0, 10.0), DVec3::new(20.0, 20.0, 0.0))];
        assert_eq!(depth_limit(&prism, c, n, &top), None);
        let draft = vec![top.clone(), square(0.0, 22.0), side(DVec3::new(20.0, 20.0, 10.0), DVec3::new(22.0, 22.0, 0.0))];
        let d = depth_limit(&draft, c, n, &top).expect("draft leaves the outline");
        assert!(d < 0.6, "draft limit {d}");
        let step = vec![top.clone(), square(3.0, 25.0), square(0.0, 25.0), side(DVec3::new(25.0, 25.0, 3.0), DVec3::new(25.0, 25.0, 0.0))];
        let d = depth_limit(&step, c, n, &top).expect("wider below");
        assert!((d - 7.0).abs() < 1e-9, "step limit {d}");
    }
}

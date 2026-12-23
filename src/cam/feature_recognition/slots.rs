//! Slot / Nut recognition (Phase 50 / Prompt 8 §6.3).
//!
//! Straight and D-shaped slots: elongated recessed floor + partial end-cylinder(s).

use crate::cad::geometry::{CadBody, CadDocument, CadFace};
use crate::cad::surface_query::classify_document_surfaces;
use crate::cad::topology_query::face_wire_polylines;
use crate::cam::feature::CamFeature;
use crate::cam::feature_recognition::graph::FaceGraph;
use crate::cam::feature_recognition::wire_poly::{
    DEFAULT_CHORD_TOL_MM, plane_extents_and_perimeter,
};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{FaceId, FeatureId, IdGenerator};
use glam::DVec3;

/// Emit slot features (elongated recesses with rounded ends).
pub fn recognize_slots(
    doc: &mut CadDocument,
    ids: &mut IdGenerator,
    graphs: &[FaceGraph],
) -> Result<Vec<CamFeature>, String> {
    let _ = classify_document_surfaces(doc).map_err(|e| e.to_string())?;
    let mut features = Vec::new();
    for (bi, body) in doc.bodies.iter().enumerate() {
        let Some(body_bb) = body.bounding_box else {
            continue;
        };
        // The spindle is world +Z (fixed, accepted 2026-12-04, as pockets):
        // the thinnest body extent flipped between axes on cube-like parts.
        let up = DVec3::Z;
        let graph = graphs.get(bi);
        for face in &body.faces {
            // Covered from above: the wall of a groove open to the side.
            if super::graph::covered_from_above(face, body) {
                continue;
            }
            if let Some(mut feat) = slot_from_floor(face, body, body_bb, up, ids) {
                if let Some(g) = graph {
                    for n in g.concave_neighbors(face.id) {
                        if !feat.face_ids.contains(&n) {
                            feat.face_ids.push(n);
                        }
                    }
                }
                features.push(feat);
            }
        }
    }
    Ok(features)
}

/// Floor approach for slots: face normal toward free space (same hemisphere as body up).
fn floor_approach(face_normal: DVec3, body_up: DVec3) -> DVec3 {
    let n = face_normal.normalize_or_zero();
    if n.length_squared() < 1e-12 {
        return body_up.normalize_or_zero();
    }
    if n.dot(body_up) >= 0.0 { n } else { -n }
}

fn slot_from_floor(
    face: &CadFace,
    body: &CadBody,
    body_bb: Aabb,
    up: DVec3,
    ids: &mut IdGenerator,
) -> Option<CamFeature> {
    if !face.surface_kind.is_planar() {
        return None;
    }
    let bb = face.bounding_box?;
    let n = face.normal.normalize_or_zero();
    // Phase 9: inclined slot floors up to ~60° from body thin-axis.
    const MIN_FLOOR_ALIGN: f64 = 0.50;
    let align_body = n.dot(up).abs();
    if align_body < MIN_FLOOR_ALIGN {
        return None;
    }
    let approach = floor_approach(n, up);

    let body_lo = project_min(body_bb, approach);
    let body_hi = project_max(body_bb, approach);
    let face_h = face.center.dot(approach);
    let span = body_hi - body_lo;
    if span < 1e-6 {
        return None;
    }
    let eps = (span * 0.02).max(0.25);
    // Not outer stock top/bottom along the floor normal.
    if (face_h - body_hi).abs() < eps || (face_h - body_lo).abs() < eps {
        return None;
    }
    if body_hi - face_h < eps {
        return None;
    }

    let (outer, inners) = face_wire_polylines(body, face.local_index, DEFAULT_CHORD_TOL_MM)
        .unwrap_or((Vec::new(), Vec::new()));
    let near_horizontal = align_body >= 0.92;
    if near_horizontal {
        if !laterally_inset(bb, body_bb, up, 0.4) {
            return None;
        }
    } else if outer.len() < 3 {
        return None;
    }

    let (mut length, mut width, dims_from_wire) =
        if let Some((a, b, _)) = plane_extents_and_perimeter(&outer, approach) {
            let (l, w) = if a >= b { (a, b) } else { (b, a) };
            (l, w, true)
        } else if near_horizontal {
            let (l, w) = lateral_extents(bb, up);
            (l, w, false)
        } else {
            return None;
        };
    if length < width {
        std::mem::swap(&mut length, &mut width);
    }
    if length < 4.0 || width < 2.0 {
        return None;
    }
    let aspect = length / width;
    // True slots are clearly channel-like; D-/rounded closed pockets are Taschen.
    if aspect < 2.5 {
        return None;
    }

    let area = if face.area > 1.0 {
        face.area
    } else {
        length * width * 0.5
    };
    let footprint = lateral_area(body_bb, up);
    // Main pockets are large; slots are mid-sized recesses.
    if area < 40.0 || (footprint > 1e-6 && area >= footprint * 0.35) {
        return None;
    }
    // Thin rings around holes.
    let rect = length * width;
    if rect > 1e-6 && area / rect < 0.2 {
        return None;
    }

    let end_cyls = nearby_partial_cylinders(face, body, approach, width);
    if end_cyls.is_empty() {
        return None;
    }
    // Boss tops look like floors but walls go downward; slot floors have rising walls.
    if !has_walls_rising_from_floor(face, body, approach) {
        return None;
    }

    let depth = slot_depth(face, body, approach, &end_cyls).max(width * 0.15);
    if depth < 0.8 {
        return None;
    }

    let length_dir = major_lateral_axis(bb, approach);
    let mut face_ids: Vec<FaceId> = vec![face.id];
    face_ids.extend(end_cyls.iter().map(|c| c.id));

    let mut bounds = bb;
    for c in &end_cyls {
        if let Some(cb) = c.bounding_box {
            bounds = Aabb {
                min: bounds.min.min(cb.min),
                max: bounds.max.max(cb.max),
            };
        }
    }

    let confidence = if dims_from_wire {
        slot_confidence(aspect, depth, width, end_cyls.len())
    } else {
        slot_confidence(aspect, depth, width, end_cyls.len()) * 0.55
    };
    let id = FeatureId(ids.next());
    let name = t!(
        "recognition.slot",
        length = format!("{length:.1}"),
        width = format!("{width:.1}"),
        depth = format!("{depth:.1}")
    );
    let mut feat = CamFeature::slot(
        id,
        name,
        body.id,
        face_ids,
        face.center,
        length_dir,
        length,
        width,
        depth,
        Some(bounds),
        confidence,
    );
    if outer.len() >= 3 {
        feat.boundary_polyline = outer;
        feat.inner_boundary_polylines = inners;
    }
    if !dims_from_wire || feat.boundary_polyline.len() < 3 {
        feat.geometry_uncertain = true;
    }
    // Rounded ends are separate cylinder faces. The planar floor wire is only the
    // straight section, so length and the toolpath outline must include the caps.
    extend_outline_with_end_caps(&mut feat, &end_cyls, approach, face.center);
    Some(feat)
}

/// When end cylinders stick out past the planar floor wire, replace that wire
/// with the stadium that lies on those cylinders. A wire that already spans
/// the caps is left unchanged.
fn extend_outline_with_end_caps(
    feat: &mut CamFeature,
    end_cyls: &[&CadFace],
    up: DVec3,
    floor_point: DVec3,
) {
    let up = up.normalize_or_zero();
    if up.length_squared() < 0.5 || end_cyls.len() < 2 || feat.boundary_polyline.len() < 3 {
        return;
    }
    let mut caps: Vec<(DVec3, f64)> = Vec::new();
    for cyl in end_cyls {
        let Some(r) = cyl.cylinder_radius.filter(|r| *r > 1e-6) else {
            continue;
        };
        let center = cyl.center - up * (cyl.center - floor_point).dot(up);
        caps.push((center, r));
    }
    if caps.len() < 2 {
        return;
    }
    let mut best: Option<(usize, usize, f64)> = None;
    for i in 0..caps.len() {
        for j in (i + 1)..caps.len() {
            let d = (caps[i].0 - caps[j].0).length();
            if best.map(|(_, _, bd)| d > bd).unwrap_or(true) {
                best = Some((i, j, d));
            }
        }
    }
    let Some((i, j, dist)) = best else {
        return;
    };
    if dist < 1.0 {
        return;
    }
    let (c0, r0) = caps[i];
    let (c1, r1) = caps[j];
    if (r0 - r1).abs() > 0.4 {
        return;
    }
    let width = feat.dimensions.secondary.max(feat.dimensions.primary);
    if (r0 * 2.0 - width).abs() > 1.2 && (r0 * 2.0 - feat.dimensions.secondary).abs() > 1.2 {
        return;
    }
    let axis = (c1 - c0).normalize_or_zero();
    if axis.length_squared() < 0.5 {
        return;
    }
    let overall = dist + r0 + r1;
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for p in &feat.boundary_polyline {
        let t = (*p - c0).dot(axis);
        lo = lo.min(t);
        hi = hi.max(t);
    }
    if hi - lo >= overall - 0.6 {
        return;
    }
    let side = up.cross(axis).normalize_or_zero();
    if side.length_squared() < 0.5 {
        return;
    }
    let n = 10i32;
    let mut poly = Vec::with_capacity((n as usize) * 2 + 3);
    for k in 0..=n {
        let a = std::f64::consts::PI * (k as f64) / (n as f64);
        let dir = side * a.cos() - axis * a.sin();
        poly.push(c0 + dir * r0);
    }
    for k in 0..=n {
        let a = std::f64::consts::PI * (k as f64) / (n as f64);
        let dir = -side * a.cos() + axis * a.sin();
        poly.push(c1 + dir * r1);
    }
    poly.push(poly[0]);
    feat.boundary_polyline = poly;
    feat.dimensions.primary = overall.max(feat.dimensions.secondary);
    feat.dimensions.secondary = (r0 + r1).min(feat.dimensions.primary);
    if feat.dimensions.primary < feat.dimensions.secondary {
        std::mem::swap(&mut feat.dimensions.primary, &mut feat.dimensions.secondary);
    }
    feat.orientation = axis;
    feat.position = (c0 + c1) * 0.5;
    feat.name = t!(
        "recognition.slot",
        length = format!("{:.1}", feat.dimensions.primary),
        width = format!("{:.1}", feat.dimensions.secondary),
        depth = format!("{:.1}", feat.dimensions.depth)
    );
}

fn has_walls_rising_from_floor(floor: &CadFace, body: &CadBody, up: DVec3) -> bool {
    let floor_h = floor.center.dot(up);
    let Some(floor_bb) = floor.bounding_box else {
        return false;
    };
    for f in &body.faces {
        let Some(wbb) = f.bounding_box else {
            continue;
        };
        if !aabb_overlaps_lateral(floor_bb, wbb, up) {
            continue;
        }
        let wlo = project_min(wbb, up);
        let whi = project_max(wbb, up);
        // Wall/cylinder must start near the floor and rise above it.
        if wlo > floor_h + 1.0 || whi < floor_h + 2.0 {
            continue;
        }
        if f.surface_kind.is_cylinder() {
            return true;
        }
        if f.surface_kind.is_planar() {
            let n = f.normal.normalize_or_zero();
            if n.dot(up).abs() < 0.35 {
                return true;
            }
        }
    }
    false
}

fn nearby_partial_cylinders<'a>(
    floor: &CadFace,
    body: &'a CadBody,
    up: DVec3,
    slot_width: f64,
) -> Vec<&'a CadFace> {
    let mut out = Vec::new();
    for f in &body.faces {
        if !f.surface_kind.is_cylinder() {
            continue;
        }
        let Some(r) = f.cylinder_radius.filter(|r| *r > 1e-9) else {
            continue;
        };
        // End radius in the ballpark of slot width (D-end ≈ width, obround ≈ width/2).
        if r < slot_width * 0.35 || r > slot_width * 2.2 {
            continue;
        }
        if !is_partial_arc(f, r) {
            continue;
        }
        let axis = f.cylinder_axis.map(|a| a.normalize_or_zero()).unwrap_or(up);
        if axis.dot(up).abs() < 0.85 {
            continue;
        }
        let to = f.center - floor.center;
        let axial = to.dot(up);
        let radial = (to - up * axial).length();
        // Cylinder axis near the floor footprint.
        if radial > (slot_width * 1.5).max(length_hint(floor, up) * 0.7) {
            continue;
        }
        if axial.abs() > 40.0 {
            continue;
        }
        out.push(f);
    }
    out
}

fn length_hint(floor: &CadFace, up: DVec3) -> f64 {
    floor
        .bounding_box
        .map(|bb| {
            let (l, w) = lateral_extents(bb, up);
            l.max(w)
        })
        .unwrap_or(0.0)
}

fn is_partial_arc(face: &CadFace, radius: f64) -> bool {
    let depth = face.cylinder_depth.filter(|d| *d > 1e-9).unwrap_or(0.0);
    if depth < 1e-9 || face.area < 1.0 {
        return false;
    }
    let full = 2.0 * std::f64::consts::PI * radius * depth;
    face.area < full * 0.65
}

fn slot_depth(floor: &CadFace, body: &CadBody, up: DVec3, end_cyls: &[&CadFace]) -> f64 {
    // Prefer OCCT cylinder depth (pad / local cut height).
    let cyl_d = end_cyls
        .iter()
        .filter_map(|c| c.cylinder_depth)
        .fold(0.0_f64, f64::max);
    if cyl_d > 0.5 {
        return cyl_d;
    }
    // Local top: planar face above floor covering similar XY.
    let floor_h = floor.center.dot(up);
    let Some(floor_bb) = floor.bounding_box else {
        return 0.0;
    };
    let mut best = 0.0_f64;
    for f in &body.faces {
        if !f.surface_kind.is_planar() {
            continue;
        }
        let n = f.normal.normalize_or_zero();
        if n.dot(up).abs() < 0.9 {
            continue;
        }
        let h = f.center.dot(up);
        if h <= floor_h + 0.5 {
            continue;
        }
        let Some(tbb) = f.bounding_box else {
            continue;
        };
        if !aabb_overlaps_lateral(floor_bb, tbb, up) {
            continue;
        }
        best = best.max(h - floor_h);
    }
    best
}

fn aabb_overlaps_lateral(a: Aabb, b: Aabb, up: DVec3) -> bool {
    let u = up.abs();
    if u.z >= u.x && u.z >= u.y {
        a.min.x <= b.max.x && a.max.x >= b.min.x && a.min.y <= b.max.y && a.max.y >= b.min.y
    } else if u.y >= u.x {
        a.min.x <= b.max.x && a.max.x >= b.min.x && a.min.z <= b.max.z && a.max.z >= b.min.z
    } else {
        a.min.y <= b.max.y && a.max.y >= b.min.y && a.min.z <= b.max.z && a.max.z >= b.min.z
    }
}

fn major_lateral_axis(bb: Aabb, up: DVec3) -> DVec3 {
    let s = bb.size();
    let u = up.abs();
    if u.z >= u.x && u.z >= u.y {
        if s.x >= s.y { DVec3::X } else { DVec3::Y }
    } else if u.y >= u.x {
        if s.x >= s.z { DVec3::X } else { DVec3::Z }
    } else if s.y >= s.z {
        DVec3::Y
    } else {
        DVec3::Z
    }
}

fn slot_confidence(aspect: f64, depth: f64, width: f64, n_ends: usize) -> f64 {
    let aspect_s = if (1.4..=8.0).contains(&aspect) {
        0.9
    } else {
        0.65
    };
    let depth_s = if width > 1e-9 && (0.15..=3.0).contains(&(depth / width)) {
        0.9
    } else {
        0.7
    };
    let end_s = if n_ends >= 1 { 0.9 } else { 0.5 };
    (0.4_f64 + 0.2 * aspect_s + 0.2 * depth_s + 0.2 * end_s).clamp(0.55, 0.92)
}

fn lateral_extents(bb: Aabb, up: DVec3) -> (f64, f64) {
    let s = bb.size();
    let u = up.abs();
    if u.z >= u.x && u.z >= u.y {
        (s.x.max(s.y), s.x.min(s.y))
    } else if u.y >= u.x {
        (s.x.max(s.z), s.x.min(s.z))
    } else {
        (s.y.max(s.z), s.y.min(s.z))
    }
}

fn lateral_area(bb: Aabb, up: DVec3) -> f64 {
    let (l, w) = lateral_extents(bb, up);
    l * w
}

fn laterally_inset(face_bb: Aabb, body_bb: Aabb, up: DVec3, margin: f64) -> bool {
    let u = up.abs();
    if u.z >= u.x && u.z >= u.y {
        face_bb.min.x > body_bb.min.x + margin
            && face_bb.max.x < body_bb.max.x - margin
            && face_bb.min.y > body_bb.min.y + margin
            && face_bb.max.y < body_bb.max.y - margin
    } else if u.y >= u.x {
        face_bb.min.x > body_bb.min.x + margin
            && face_bb.max.x < body_bb.max.x - margin
            && face_bb.min.z > body_bb.min.z + margin
            && face_bb.max.z < body_bb.max.z - margin
    } else {
        face_bb.min.y > body_bb.min.y + margin
            && face_bb.max.y < body_bb.max.y - margin
            && face_bb.min.z > body_bb.min.z + margin
            && face_bb.max.z < body_bb.max.z - margin
    }
}

fn project_min(bb: Aabb, axis: DVec3) -> f64 {
    let a = axis.normalize_or_zero();
    if a.length_squared() < 1e-12 {
        return bb.min.z;
    }
    let xs = [bb.min.x, bb.max.x];
    let ys = [bb.min.y, bb.max.y];
    let zs = [bb.min.z, bb.max.z];
    let mut best = f64::INFINITY;
    for &x in &xs {
        for &y in &ys {
            for &z in &zs {
                best = best.min(a.dot(DVec3::new(x, y, z)));
            }
        }
    }
    best
}

fn project_max(bb: Aabb, axis: DVec3) -> f64 {
    let a = axis.normalize_or_zero();
    if a.length_squared() < 1e-12 {
        return bb.max.z;
    }
    let xs = [bb.min.x, bb.max.x];
    let ys = [bb.min.y, bb.max.y];
    let zs = [bb.min.z, bb.max.z];
    let mut best = f64::NEG_INFINITY;
    for &x in &xs {
        for &y in &ys {
            for &z in &zs {
                best = best.max(a.dot(DVec3::new(x, y, z)));
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::geometry::{CadShapeKind, OcctShapeHandle};
    use crate::cad::topology::aabb_of;
    use crate::cam::feature::FeatureKind;
    use crate::cam::feature_recognition::recognize_features;
    use crate::scene::object_id::{BodyId, CadObjectId, IdGenerator, MeshId};
    use glam::dvec3;
    use opencascade::primitives::Shape;

    #[test]
    fn tasche2_two_pockets_one_hole_no_slot() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/tasche_2.step");
        assert!(path.exists(), "missing vendored STEP: {}", path.display());
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut ids = IdGenerator::new();
        let report = recognize_features(&mut doc, &mut ids).unwrap();
        assert_eq!(
            report.pocket_count,
            2,
            "main + D-pocket: {}",
            report.summary()
        );
        assert_eq!(report.hole_count, 1, "{}", report.summary());
        assert_eq!(
            report.slot_count,
            0,
            "no slot in tasche_2: {}",
            report.summary()
        );
        assert!(report.boss_count >= 1, "zapfen: {}", report.summary());
        let small = report
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::Pocket)
            .min_by(|a, b| {
                a.dimensions
                    .primary
                    .partial_cmp(&b.dimensions.primary)
                    .unwrap()
            })
            .unwrap();
        assert!(
            (small.dimensions.depth - 10.0).abs() < 1.5,
            "D-pocket depth={}",
            small.dimensions.depth
        );
    }

    #[test]
    fn elongated_box_pocket_with_round_end_is_slot() {
        // Stock with an elongated rectangular cut (slot-like); no cylinder needed if
        // we only test the helper path via recognize on a synthetic with cylinders —
        // plain elongated floor without arcs should NOT become a slot.
        let stock = Shape::box_with_dimensions(60.0, 40.0, 20.0);
        let cutter = Shape::box_from_corners(dvec3(10.0, 15.0, 10.0), dvec3(50.0, 25.0, 25.0));
        let part = stock.subtract(&cutter);
        let shape = &part.shape;
        let bb = aabb_of(shape);
        let handle = OcctShapeHandle::from_shape(shape).unwrap();
        let mut ids = IdGenerator::new();
        let body_id = BodyId(ids.next());
        let faces = crate::cad::topology::extract_faces(shape, body_id, &mut ids);
        let body = CadBody {
            id: body_id,
            name: "elong".into(),
            assembly_id: None,
            shape_kind: CadShapeKind::Solid,
            faces,
            edges: Vec::new(),
            vertices: Vec::new(),
            mesh_id: Some(MeshId(ids.next())),
            bounding_box: bb,
            triangle_count: 0,
            vertex_count: 0,
            surface_area: 0.0,
            volume: None,
            occt_shape: handle.clone(),
            relief: None,
        };
        let mut doc = CadDocument {
            source_path: std::path::PathBuf::from("test"),
            root_id: CadObjectId(1),
            root_shape_type: CadShapeKind::Solid,
            assemblies: Vec::new(),
            bodies: vec![body],
            bounding_box: bb,
            occt_root: handle,
        };
        let mut ids = IdGenerator::new();
        let graphs: Vec<_> = doc
            .bodies
            .iter()
            .map(crate::cam::feature_recognition::graph::build_face_graph)
            .collect();
        let slots = recognize_slots(&mut doc, &mut ids, &graphs).unwrap();
        // No partial cylinders → not a slot (pocket recognizer may own the floor).
        assert!(
            slots.is_empty(),
            "plain elongated floor without end arcs: {}",
            slots.len()
        );
    }
}

/// Lowest a lying cylinder's face must reach, as a share of its radius below
/// the axis (the groove's bottom line is part of the face).
const ROUND_BOTTOM_REACH: f64 = 0.9;
/// A round-bottom slot at least this many diameters long.
const ROUND_SLOT_MIN_ASPECT: f64 = 1.5;

/// Nut mit rundem Grund (accepted 2026-12-08): a lying (horizontal) concave
/// cylinder no feature took — a runner channel in a mould half. Its bottom
/// line is the ball mill's path; an end at the part's side is open (the
/// path runs out past it).
pub fn recognize_round_slots(
    doc: &CadDocument,
    ids: &mut IdGenerator,
    owned: &std::collections::HashSet<FaceId>,
) -> Vec<CamFeature> {
    let mut out = Vec::new();
    for body in &doc.bodies {
        let Some(body_bb) = body.bounding_box else {
            continue;
        };
        for face in &body.faces {
            if face.surface_kind != crate::cad::geometry::CadSurfaceKind::Cylinder
                || owned.contains(&face.id)
                || face.cylinder_convex == Some(true)
            {
                continue;
            }
            let (Some(r), Some(axis), Some(len), Some(bb)) =
                (face.cylinder_radius, face.cylinder_axis, face.cylinder_depth, face.bounding_box)
            else {
                continue;
            };
            let axis = axis.normalize_or_zero();
            if r <= 0.1 || axis.z.abs() > 0.05 || len < ROUND_SLOT_MIN_ASPECT * 2.0 * r {
                continue;
            }
            // `center` lies on the axis (mid-span). The face reaches the
            // circle's bottom and its outward normal points up, toward the
            // axis: a groove, not a rod lying on the part.
            let c = face.center;
            if bb.min.z > c.z - ROUND_BOTTOM_REACH * r || face.normal.z < 0.3 {
                continue;
            }
            let bottom = DVec3::new(c.x, c.y, c.z - r);
            let half = axis * (len * 0.5);
            // Ends at the part's side are open: the path runs out past them.
            let open = |p: DVec3| {
                let lo = project_min(body_bb, axis);
                let hi = project_max(body_bb, axis);
                let t = p.dot(axis);
                t <= lo + 0.2 || t >= hi - 0.2
            };
            let (mut a, mut b) = (bottom - half, bottom + half);
            if open(a) {
                a -= axis * (r + 1.0);
            }
            if open(b) {
                b += axis * (r + 1.0);
            }
            let length = (b - a).length();
            let side = DVec3::Z.cross(axis).normalize_or_zero() * r;
            let outline = vec![a - side, b - side, b + side, a + side, a - side];
            let id = FeatureId(ids.next());
            let name = t!(
                "recognition.round_slot",
                length = format!("{len:.1}"),
                r = format!("{r:.1}")
            );
            let mut feat = CamFeature::slot(
                id,
                name,
                body.id,
                vec![face.id],
                (a + b) * 0.5,
                axis,
                length,
                2.0 * r,
                r,
                Some(bb),
                0.8,
            );
            feat.boundary_polyline = outline;
            feat.round_bottom_radius = Some(r);
            feat.stable_key = crate::cam::feature::feature_stable_key(body.id, &[face.local_index]);
            out.push(feat);
        }
    }
    out
}

//! Cylindrical hole recognition from inner B-Rep cylinder faces (Phase 48).

use crate::cad::geometry::{CadBody, CadDocument, CadFace};
use crate::cad::surface_query::classify_document_surfaces;
use crate::cam::feature::{CamFeature, HoleKind};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{FaceId, FeatureId, IdGenerator};
use glam::DVec3;

/// Emit hole features for concave (inner) cylindrical faces.
/// Co-axial / equal-radius cylinder scraps are merged into one hole.
pub fn recognize_holes(
    doc: &mut CadDocument,
    ids: &mut IdGenerator,
) -> Result<Vec<CamFeature>, String> {
    recognize_holes_skipping(doc, ids, &std::collections::HashSet::new())
}

/// As [`recognize_holes`], the cone faces in `chamfer_cones` left out (bore
/// rim chamfers taken by the chamfer recognition).
pub fn recognize_holes_skipping(
    doc: &mut CadDocument,
    ids: &mut IdGenerator,
    chamfer_cones: &std::collections::HashSet<crate::scene::object_id::FaceId>,
) -> Result<Vec<CamFeature>, String> {
    let _ = classify_document_surfaces(doc).map_err(|e| e.to_string())?;
    let mut features = Vec::new();
    for body in &doc.bodies {
        let body_center = body
            .bounding_box
            .map(|bb| bb.center())
            .unwrap_or(DVec3::ZERO);
        let body_size = body.bounding_box.map(|bb| bb.size()).unwrap_or(DVec3::ZERO);
        let mut raw = Vec::new();
        for face in &body.faces {
            if let Some(feat) = hole_from_face(face, body, body_center, body_size, ids) {
                raw.push(feat);
            } else if chamfer_cones.contains(&face.id) {
                continue;
            } else if let Some(feat) = countersink_from_cone(face, body, body_size, ids) {
                raw.push(feat);
            }
        }
        let merged = merge_coaxial_holes(raw, ids);
        let mut split = split_counterbores(merged, body, ids);
        for f in split.iter_mut() {
            if let Some(floor) = blind_floor_disk(f, body) {
                if !f.face_ids.contains(&floor) {
                    f.face_ids.push(floor);
                }
                f.flat_floor = true;
            }
        }
        features.extend(split);
    }
    Ok(features)
}

/// The flat floor of a blind hole (a planar disk ⟂ the axis, centred on it,
/// area ≈ π r², at the hole's closed end): part of the hole, not a planar
/// face of its own (2026-12-05 — the gallery's Ø8 blind hole floor was
/// planned as „Planfräsen“ without a tool).
fn blind_floor_disk(f: &CamFeature, body: &CadBody) -> Option<FaceId> {
    if f.kind != crate::cam::feature::FeatureKind::Hole || f.hole_kind != HoleKind::Blind {
        return None;
    }
    let axis = f.orientation.normalize_or_zero();
    let r = 0.5 * f.dimensions.primary;
    if axis.length_squared() < 0.5 || r < 1e-3 {
        return None;
    }
    let bb = f.bounds?;
    let disk = std::f64::consts::PI * r * r;
    let (lo, hi) = [bb.min, bb.max].iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| {
        let t = (*p - f.position).dot(axis);
        (l.min(t), h.max(t))
    });
    // The floor looks out of the hole (towards its opening, the hole's
    // axis) and lies at the closed end — never the top of a boss read as a
    // hole the other way round.
    let end = lo + 0.25 * (hi - lo);
    body.faces
        .iter()
        .filter(|g| g.surface_kind.is_planar() && g.normal.normalize_or_zero().dot(axis) > 0.99)
        .filter(|g| (g.area - disk).abs() < 0.05 * disk + 1e-3)
        .find(|g| {
            let d = g.center - f.position;
            let t = d.dot(axis);
            (d - axis * t).length() < 0.05 && t > lo - 0.05 && t < end
        })
        .map(|g| g.id)
}

/// M33 — cylindrical counterbore (Flachsenkung) → Ø bore hole + Senkstufe pocket.
///
/// Only from exact B-Rep data: sink and bore cylinders (radius, axis, length,
/// box) and the planar annular step floor with its wire. Without a proven
/// floor wire the hole is left untouched (stays blocked with its M32 reason).
/// The floor's inner wire is the bore mouth (air after drilling), not an
/// island, so the pocket boundary is the outer circle only.
fn split_counterbores(
    groups: Vec<CamFeature>,
    body: &CadBody,
    ids: &mut IdGenerator,
) -> Vec<CamFeature> {
    use crate::cam::finding_classification::Counterbore;
    let mut out = Vec::with_capacity(groups.len());
    for g in groups {
        let Some(cb) = Counterbore::from_feature(&g) else {
            out.push(g);
            continue;
        };
        match counterbore_parts(&g, cb, body, ids) {
            Some((hole, step)) => {
                out.push(step);
                out.push(hole);
            }
            // The counterbore opens to −Z (part upside down): the plain bore
            // from above; the step belongs to the other side (accepted
            // 2026-12-05, +Z-only recognition).
            None => out.push(bottom_counterbore_hole(&g, cb, body).unwrap_or(g)),
        }
    }
    out
}

/// A rounding at the foot of a counterbore up to this radius is left to the
/// corner of a sharp cutter [mm]: it lies within what the part check allows
/// beside a wall.
const STEP_ROUNDING_MAX_MM: f64 = crate::geometry::tolerances::PART_LATERAL_TOL_MM;

/// The faces of the rounding between a counterbore's wall and floor: curved,
/// all of them between the two circles (`r_f`, `r_s`) and the two heights
/// along the axis. Empty when they do not go all round.
fn step_rounding(body: &CadBody, axis: DVec3, on_axis: DVec3, (floor, height): (f64, f64), (r_f, r_s): (f64, f64)) -> Vec<FaceId> {
    const TOL_MM: f64 = 0.03;
    let Ok(mesh) = body.occt_shape.calc_mesh() else { return Vec::new() };
    let faces: Vec<&CadFace> = body
        .faces
        .iter()
        .filter(|f| !f.surface_kind.is_planar() && !f.surface_kind.is_cylinder())
        .filter(|f| {
            let pts = mesh.face_vertices(f.local_index as usize);
            !pts.is_empty()
                && pts.iter().all(|p| {
                    let h = p.dot(axis) - floor;
                    let to = *p - on_axis;
                    let r = (to - axis * to.dot(axis)).length();
                    (-TOL_MM..=height + TOL_MM).contains(&h) && (r_f - TOL_MM..=r_s + TOL_MM).contains(&r)
                })
        })
        .collect();
    // Quarter circle turned about the axis (Guldin).
    let quarter = std::f64::consts::FRAC_PI_2 * height * std::f64::consts::TAU * (r_f + height * std::f64::consts::FRAC_2_PI);
    let area: f64 = faces.iter().flat_map(|f| mesh.face_triangles(f.local_index as usize)).map(|t| 0.5 * (t[1] - t[0]).cross(t[2] - t[0]).length()).sum();
    if (area - quarter).abs() > 0.05 * quarter { Vec::new() } else { faces.iter().map(|f| f.id).collect() }
}

fn counterbore_parts(
    g: &CamFeature,
    cb: crate::cam::finding_classification::Counterbore,
    body: &CadBody,
    ids: &mut IdGenerator,
) -> Option<(CamFeature, CamFeature)> {
    use crate::cad::topology_query::face_wire_polylines;
    use crate::cam::feature_recognition::wire_poly::DEFAULT_CHORD_TOL_MM;
    let axis = g.orientation.normalize_or_zero();
    if axis.length_squared() < 0.5 {
        return None;
    }
    let cyl = |d: f64| {
        g.face_ids.iter().find_map(|id| {
            body.faces.iter().find(|f| {
                f.id == *id
                    && f.surface_kind.is_cylinder()
                    && f.cylinder_radius
                        .is_some_and(|r| (2.0 * r - d).abs() < 1e-3)
                    && f.cylinder_axis
                        .is_some_and(|a| a.normalize_or_zero().dot(axis).abs() > 0.999)
            })
        })
    };
    let sink = cyl(cb.sink_diameter)?;
    let bore = cyl(cb.bore_diameter)?;
    let sink_bb = sink.bounding_box?;
    let bore_bb = bore.bounding_box?;
    let sink_len = sink.cylinder_depth.filter(|d| d.is_finite() && *d > 1e-6)?;
    let bore_len = bore.cylinder_depth.filter(|d| d.is_finite() && *d > 1e-6)?;
    // Opening side: sink sits above the bore along +axis.
    let sink_lo = sink.center.dot(axis) - 0.5 * sink_len;
    let bore_hi = bore.center.dot(axis) + 0.5 * bore_len;
    // A small rounding between wall and floor: the wall ends its radius above
    // the floor (2026-12-28). The step is made to size with a sharp cutter.
    let rounding = sink_lo - bore_hi;
    if !(-1e-3..=STEP_ROUNDING_MAX_MM + 1e-3).contains(&rounding) {
        return None;
    }
    let rounding = if rounding > 1e-3 { rounding } else { 0.0 };
    let (sink_lo, sink_len) = (sink_lo - rounding, sink_len + rounding);
    // Annular step floor: planar, normal = +axis, plane at sink_lo, on the axis.
    let r_s = 0.5 * cb.sink_diameter;
    let r_b = 0.5 * cb.bore_diameter;
    let r_f = r_s - rounding;
    if r_f <= r_b {
        return None;
    }
    let annulus = std::f64::consts::PI * (r_f * r_f - r_b * r_b);
    let floor = body.faces.iter().find(|f| {
        if !f.surface_kind.is_planar() || f.normal.normalize_or_zero().dot(axis) < 0.999 {
            return false;
        }
        let to = f.center - sink.center;
        (f.center.dot(axis) - sink_lo).abs() < 1e-3
            && (to - axis * to.dot(axis)).length() < 1e-3
            && (f.area - annulus).abs() < annulus * 0.02
    })?;
    let (mut outer, _inner) =
        face_wire_polylines(body, floor.local_index, DEFAULT_CHORD_TOL_MM).ok()?;
    if outer.len() < 3 {
        return None;
    }
    // Outer wire must be the sink circle (exact radius within chord tolerance;
    // with a rounding the circle where that begins).
    let axis_pt = sink.center;
    let on_circle = outer.iter().all(|p| {
        let to = *p - axis_pt;
        ((to - axis * to.dot(axis)).length() - r_f).abs() < 0.05
    });
    if !on_circle {
        return None;
    }
    let mut rounding_faces = Vec::new();
    let mut sink_bb = sink_bb;
    if rounding > 0.0 {
        rounding_faces = step_rounding(body, axis, axis_pt, (sink_lo, rounding), (r_f, r_s));
        if rounding_faces.is_empty() {
            return None;
        }
        // The step's outline is the wall.
        for p in &mut outer {
            let to = *p - axis_pt;
            let along = axis * to.dot(axis);
            *p = axis_pt + along + (to - along) * (r_s / r_f);
        }
        let floor_bb = floor.bounding_box?;
        sink_bb = Aabb { min: sink_bb.min.min(floor_bb.min), max: sink_bb.max.max(floor_bb.max) };
    }

    let mut step = CamFeature::pocket(
        FeatureId(ids.next()),
        t!(
            "recognition.counterbore_step",
            d = format!("{:.1}", cb.sink_diameter),
            len = format!("{sink_len:.1}"),
            bore = format!("{:.1}", cb.bore_diameter)
        ),
        g.body_id,
        floor.id,
        floor.center,
        axis,
        cb.sink_diameter,
        cb.sink_diameter,
        sink_len,
        Some(sink_bb),
        g.confidence,
    );
    step.face_ids.push(sink.id);
    step.face_ids.extend(rounding_faces);
    step.boundary_polyline = outer;
    step.note_imported_dimensions(crate::cam::feature::DimensionOrigin::Wire);

    let mut hole = g.clone();
    hole.name = t!(
        "recognition.hole_under_step",
        d = format!("{:.3}", cb.bore_diameter),
        kind = g.hole_kind.label(),
        step_d = format!("{:.1}", cb.sink_diameter),
        step_len = format!("{sink_len:.1}")
    );
    hole.position = bore.center;
    hole.bounds = Some(bore_bb);
    hole.face_ids = vec![bore.id];
    hole.dimensions.primary = cb.bore_diameter;
    hole.dimensions.secondary = cb.bore_diameter;
    hole.dimensions.depth = bore_len;
    hole.hole_steps = vec![crate::cam::feature::HoleStep {
        diameter: cb.bore_diameter,
        depth: bore_len,
    }];
    hole.counterbore_step = Some(step.id);
    Some((hole, step))
}

/// A counterbore at the lower end of a vertical hole (it opens to −Z): the
/// bore alone as a plain hole from above — „(Senkstufe unten)“; the step is
/// machined from the other side after turning the part. `None` when the
/// sink does not sit right below the bore on a world-Z axis.
fn bottom_counterbore_hole(
    g: &CamFeature,
    cb: crate::cam::finding_classification::Counterbore,
    body: &CadBody,
) -> Option<CamFeature> {
    let axis = g.orientation.normalize_or_zero();
    if axis.dot(DVec3::Z).abs() < 0.999 {
        return None;
    }
    let up = DVec3::Z;
    let cyl = |d: f64| {
        g.face_ids.iter().find_map(|id| {
            body.faces.iter().find(|f| {
                f.id == *id
                    && f.surface_kind.is_cylinder()
                    && f.cylinder_radius.is_some_and(|r| (2.0 * r - d).abs() < 1e-3)
                    && f.cylinder_axis.is_some_and(|a| a.normalize_or_zero().dot(up).abs() > 0.999)
            })
        })
    };
    let sink = cyl(cb.sink_diameter)?;
    let bore = cyl(cb.bore_diameter)?;
    let sink_len = sink.cylinder_depth.filter(|d| d.is_finite() && *d > 1e-6)?;
    let bore_len = bore.cylinder_depth.filter(|d| d.is_finite() && *d > 1e-6)?;
    let sink_hi = sink.center.z + 0.5 * sink_len;
    let bore_lo = bore.center.z - 0.5 * bore_len;
    if (sink_hi - bore_lo).abs() > 1e-3 {
        return None;
    }
    let mut hole = g.clone();
    hole.name = t!("recognition.hole_step_below", d = format!("{:.3}", cb.bore_diameter), kind = g.hole_kind.label());
    hole.position = bore.center;
    hole.orientation = up;
    hole.bounds = bore.bounding_box;
    hole.face_ids = vec![bore.id];
    hole.dimensions.primary = cb.bore_diameter;
    hole.dimensions.secondary = cb.bore_diameter;
    hole.dimensions.depth = bore_len;
    hole.hole_steps = vec![crate::cam::feature::HoleStep { diameter: cb.bore_diameter, depth: bore_len }];
    Some(hole)
}

fn hole_from_face(
    face: &CadFace,
    body: &CadBody,
    body_center: DVec3,
    body_size: DVec3,
    ids: &mut IdGenerator,
) -> Option<CamFeature> {
    if !face.surface_kind.is_cylinder() {
        return None;
    }
    // An outer wall (its normal points away from the axis) is never a bore
    // (2026-12-11: a baluster's turned cylinders were read as a counterbore).
    if face.cylinder_convex == Some(true) {
        return None;
    }
    let bb = face.bounding_box?;
    let body_bb = body.bounding_box?;
    let (radius, axis) = match (face.cylinder_radius, face.cylinder_axis) {
        (Some(r), Some(a)) if r.is_finite() && r > 1e-9 => (r, canonical_axis(a.normalize_or_zero())),
        _ => return None, // refuse AABB guesses for displayed Ø
    };
    // Corner / edge fillets touch the body silhouette on two lateral sides.
    if is_boundary_fillet(bb, body_bb, axis) {
        return None;
    }
    // Slot / pocket end radii are partial arcs (≪ full 2πr·h), not closed holes.
    if is_partial_cylinder_arc(face, body, radius, axis) {
        return None;
    }
    // Lateral body radius (perp. to axis) — not plate thickness.
    let body_r = body_lateral_radius(body_size, axis);
    let looks_outer = body_r > 1e-9 && radius >= body_r * 0.85;

    // `face.center` for cylinders is the axis midpoint (not on the wall), so
    // radial·normal is unreliable — use lateral normal vs axis instead.
    let outer_wall = is_outer_cylinder_wall(face, body, radius, axis);
    if looks_outer || outer_wall {
        return None;
    }
    // Solid cylindrical boss: coaxial end cap area ≈ πr² (not an annular hole mouth).
    if has_solid_cylindrical_end_cap(face, body, radius, axis) {
        return None;
    }
    let _ = body_center;

    let diameter = radius * 2.0;
    let face_depth = face.cylinder_depth.filter(|d| *d > 1e-9).unwrap_or(0.0);
    let body_along = body_extent_along_axis(body_size, axis);
    // Through holes: prefer body thickness along axis when face spans it.
    let spans_body = body_along > 1e-9 && face_depth >= body_along * 0.85;
    let depth = if spans_body {
        body_along
    } else if face_depth > 1e-9 {
        face_depth
    } else {
        depth_along_thickness(bb, body_size).max(depth_along_axis(bb, axis))
    };
    // Shallow circular pocket (floor disk + depth ≪ Ø) — not a drill hole.
    if looks_like_circular_pocket(face, body, radius, axis, depth) {
        return None;
    }
    let hole_kind = classify_through_blind(face, body, radius, axis, depth, body_size);
    // Depth over the body thickness (the cylinder is shorter by the rim
    // chamfers): the bounds span the body along the axis too, so the top
    // the operation starts from and the depth agree.
    let bb = if spans_body { span_body_along(bb, body_bb, axis) } else { bb };
    // A blind hole points out of its mouth (the tool comes from there); a
    // drill point marks the closed end.
    let ends = face.bounding_box.map(|fb| axial_ends(face, fb, axis));
    let point_lo = ends.and_then(|(lo, _)| drill_point_at(face, body, radius, axis, lo));
    let point_hi = ends.and_then(|(_, hi)| drill_point_at(face, body, radius, axis, hi));
    let axis = match (hole_kind, ends) {
        (HoleKind::Blind, Some(_)) if point_hi.is_some() => -axis,
        (HoleKind::Blind, Some(_)) if point_lo.is_some() => axis,
        (HoleKind::Blind, Some((lo, hi))) => {
            match (planar_opening_at(face, body, axis, lo, radius), planar_opening_at(face, body, axis, hi, radius)) {
                (true, false) => -axis,
                (false, true) => axis,
                // No plane square to the axis tells (an oblique bore, a
                // mouth in a curved face): the mouth is where the material
                // ends, whatever the sign of the CAD axis.
                _ if material_beyond(face, body, axis, hi, radius) && !material_beyond(face, body, axis, lo, radius) => -axis,
                _ => axis,
            }
        }
        _ => axis,
    };
    let confidence = hole_confidence(radius, depth, bb);

    // Drill point at the closed end (blind hole): named, its cone faces owned.
    let point = if hole_kind == HoleKind::Blind { point_lo.or(point_hi) } else { None };
    let id = FeatureId(ids.next());
    let name = t!(
        "recognition.hole",
        d = format!("{diameter:.3}"),
        kind = hole_kind.label(),
        point = point.as_ref().map(|(a, _)| t!("recognition.drill_point", a = format!("{a:.0}"))).unwrap_or_default(),
        face = face.id.0
    );
    let mut feat = CamFeature::hole(
        id,
        name,
        body.id,
        face.id,
        face.center,
        axis,
        diameter,
        depth,
        Some(bb),
        hole_kind,
        confidence,
    );
    if let Some((_, cones)) = point {
        feat.face_ids.extend(cones);
    }
    Some(feat)
}

/// Opening Ø below this multiple of the bore Ø: the cone on the bore rim is
/// an edge break (Fase), not a countersink for a screw head (DIN 74 /
/// ISO 10642: ≈ 2 × bore).
pub const BORE_CHAMFER_MAX_RATIO: f64 = 1.6;

/// A cone face that is a small chamfer on a bore rim (by its radii).
pub fn is_bore_rim_chamfer_cone(face: &CadFace) -> bool {
    if !face.surface_kind.is_cone() {
        return false;
    }
    match (face.cone_r_min, face.cone_r_max) {
        (Some(r0), Some(r1)) if r0 > 1e-6 && r1 > r0 => r1 < r0 * BORE_CHAMFER_MAX_RATIO,
        _ => false,
    }
}

/// Conical countersink from analytical `Geom_ConicalSurface` params (Phase 7 / F6).
/// Refuses AABB-invented Ø / depth / angle. Outer cones are not emitted as Senkung.
fn countersink_from_cone(
    face: &CadFace,
    body: &CadBody,
    body_size: DVec3,
    ids: &mut IdGenerator,
) -> Option<CamFeature> {
    if !face.surface_kind.is_cone() {
        return None;
    }
    let semi = face
        .cone_semi_angle
        .filter(|a| a.is_finite() && a.abs() > 1e-6)?;
    let axis = face.cone_axis?.normalize_or_zero();
    if axis.length_squared() < 1e-12 {
        return None;
    }
    let r_min = face.cone_r_min.filter(|r| r.is_finite() && *r >= 0.0)?;
    let r_max = face.cone_r_max.filter(|r| r.is_finite() && *r > 1e-9)?;
    if r_max < r_min - 1e-9 {
        return None;
    }
    let depth = face
        .cone_depth
        .filter(|d| d.is_finite() && *d > 1e-9)
        .unwrap_or(0.0);
    if depth < 1e-9 {
        // Depth unknown analytically — do not invent from AABB.
        return None;
    }
    let open_d = r_max * 2.0;
    let bottom_d = r_min * 2.0;

    // Spatial filter only: skip cones that sit on the body silhouette corner.
    if let (Some(bb), Some(body_bb)) = (face.bounding_box, body.bounding_box) {
        if is_boundary_fillet(bb, body_bb, axis) {
            return None;
        }
    }

    // Outer conical envelope ≈ body lateral radius → not a countersink.
    let body_r = body_lateral_radius(body_size, axis);
    if body_r > 1e-9 && r_max >= body_r * 0.85 {
        return None;
    }

    // A drill point at the bottom of a blind bore is not a countersink.
    if is_drill_point_cone(face, body, axis, r_min, r_max) {
        return None;
    }

    // A countersink runs once round its axis. An arc piece of a cone is a
    // chamfer along a rounded contour edge, not a hole.
    if !cone_runs_full_circle(face, body, axis, semi, r_min, r_max, depth) {
        return None;
    }

    let attached_bore = coaxial_cylinder_near_cone(face, body, axis, r_min, r_max);
    // Outer protruding cones (boss tip near body AABB max) are not countersinks.
    if is_protruding_outer_cone(face, body, axis, r_min) && attached_bore.is_none() {
        return None;
    }
    let looks_inner = attached_bore.is_some() || r_max > r_min + 1e-6;
    if !looks_inner {
        return None;
    }

    let angle_deg = semi.abs().to_degrees();
    let mut confidence = 0.78;
    if attached_bore.is_some() {
        confidence = 0.92;
    }
    // Face normal vs cone axis are independent — keep axis for hole orientation.
    let _face_n = face.normal;

    let id = FeatureId(ids.next());
    let name = t!(
        "recognition.countersink",
        open = format!("{open_d:.3}"),
        bottom = format!("{bottom_d:.3}"),
        depth = format!("{depth:.3}"),
        angle = format!("{angle_deg:.1}"),
        face = face.id.0
    );
    let mut feat = CamFeature::hole(
        id,
        name,
        body.id,
        face.id,
        face.center,
        axis,
        open_d,
        depth,
        face.bounding_box,
        HoleKind::Blind,
        confidence,
    );
    feat.dimensions.secondary = bottom_d;
    feat.taper_angle_deg = Some(angle_deg);
    feat.hole_steps = vec![
        crate::cam::feature::HoleStep {
            diameter: open_d,
            depth,
        },
        crate::cam::feature::HoleStep {
            diameter: bottom_d,
            depth: 0.0,
        },
    ];
    if let Some(bore_r) = attached_bore {
        feat.hole_steps.push(crate::cam::feature::HoleStep {
            diameter: bore_r * 2.0,
            depth: 0.0,
        });
    } else if let Some(floor) = cone_floor_disk(face, body, axis, r_min) {
        // A cone-only countersink owns its flat floor (Ø = small end) — no
        // separate inner contour from it (accepted 2026-12-04).
        feat.face_ids.push(floor);
    }
    Some(feat)
}

/// Flat full disk closing the small end of a cone: a plane across the axis,
/// centred on it, area π·r_min².
fn cone_floor_disk(cone: &CadFace, body: &CadBody, axis: DVec3, r_min: f64) -> Option<FaceId> {
    if r_min < 1e-3 {
        return None;
    }
    let apex = cone.cone_apex?;
    let disk = std::f64::consts::PI * r_min * r_min;
    let cb = cone.bounding_box?;
    let (lo, hi) = [cb.min, cb.max].iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| {
        let t = (*p - apex).dot(axis);
        (l.min(t), h.max(t))
    });
    body.faces
        .iter()
        .filter(|f| f.surface_kind.is_planar() && f.normal.normalize_or_zero().dot(axis).abs() > 0.99)
        .filter(|f| (f.area - disk).abs() < 0.05 * disk + 1e-3)
        .find(|f| {
            let d = f.center - apex;
            let t = d.dot(axis);
            (d - axis * t).length() < 0.05 && t > lo - 0.05 && t < hi + 0.05
        })
        .map(|f| f.id)
}

/// Protruding outer cone: small-end planar tip disk sits at the body AABB extremity.
/// A tip disk at either body end whose outward normal points away from the
/// cone (a protruding tip, not a countersink floor) — whichever way the part lies.
fn is_protruding_outer_cone(face: &CadFace, body: &CadBody, axis: DVec3, r_min: f64) -> bool {
    let Some(body_bb) = body.bounding_box else {
        return false;
    };
    let axis = axis.normalize_or_zero();
    let a = axis.abs();
    let (body_lo, body_hi) = if a.z >= a.x && a.z >= a.y {
        (body_bb.min.z, body_bb.max.z)
    } else if a.y >= a.x {
        (body_bb.min.y, body_bb.max.y)
    } else {
        (body_bb.min.x, body_bb.max.x)
    };
    let span = (body_hi - body_lo).abs();
    if span < 1e-9 || r_min < 1e-9 {
        return false;
    }
    let tip_area = std::f64::consts::PI * r_min * r_min;
    for f in &body.faces {
        if !f.surface_kind.is_planar() {
            continue;
        }
        if f.area < tip_area * 0.7 || f.area > tip_area * 1.35 {
            continue;
        }
        if f.normal.normalize_or_zero().dot(axis).abs() < 0.9 {
            continue;
        }
        let h = if a.z >= a.x && a.z >= a.y {
            f.center.z
        } else if a.y >= a.x {
            f.center.y
        } else {
            f.center.x
        };
        let tol = (span * 0.08).max(0.6);
        if (body_hi - h).abs() >= tol && (h - body_lo).abs() >= tol {
            continue;
        }
        // Coaxial with the cone, normal pointing away from it.
        let n = f.normal.normalize_or_zero();
        let to = f.center - face.center;
        let radial = (to - axis * to.dot(axis)).length();
        if radial > r_min.max(0.5) {
            continue;
        }
        if to.dot(n) > 0.0 {
            return true;
        }
    }
    false
}

/// Coaxial cylindrical bore near the cone small end (supports countersink classification).
fn coaxial_cylinder_near_cone(
    cone: &CadFace,
    body: &CadBody,
    axis: DVec3,
    r_min: f64,
    r_max: f64,
) -> Option<f64> {
    let axis = axis.normalize_or_zero();
    let c0 = cone.center;
    let mut best: Option<f64> = None;
    for f in &body.faces {
        if f.id == cone.id || !f.surface_kind.is_cylinder() {
            continue;
        }
        let (Some(r), Some(a)) = (f.cylinder_radius, f.cylinder_axis) else {
            continue;
        };
        let a = a.normalize_or_zero();
        if a.dot(axis).abs() < 0.98 {
            continue;
        }
        let radial = (f.center - c0) - axis * (f.center - c0).dot(axis);
        if radial.length() > (r_max * 0.35).max(0.5) {
            continue;
        }
        if (r - r_min).abs() > (r_min * 0.25).max(0.4)
            && (r - r_max).abs() > (r_max * 0.25).max(0.4)
        {
            continue;
        }
        best = Some(match best {
            Some(b) if b <= r => b,
            _ => r,
        });
    }
    best
}

/// True when the cone face — together with cone faces of the same apex, axis and
/// angle (some CAD systems split a countersink into two half shells) — covers the
/// full frustum area π·(r_min + r_max)·depth / cos(semi). Arc pieces of a chamfer
/// along a rounded outline cover only part of it.
fn cone_runs_full_circle(
    face: &CadFace,
    body: &CadBody,
    axis: DVec3,
    semi: f64,
    r_min: f64,
    r_max: f64,
    depth: f64,
) -> bool {
    let cos = semi.abs().cos();
    if cos < 1e-6 || face.area <= 0.0 {
        // No area to compare — keep the earlier behaviour.
        return true;
    }
    let full = std::f64::consts::PI * (r_min + r_max) * depth / cos;
    let Some(apex) = face.cone_apex else {
        return true;
    };
    let tol = (r_max * 1e-3).max(1e-3);
    let mut area = 0.0;
    for f in &body.faces {
        if !f.surface_kind.is_cone() {
            continue;
        }
        let (Some(a), Some(ax), Some(s)) = (f.cone_apex, f.cone_axis, f.cone_semi_angle) else {
            continue;
        };
        if f.id != face.id
            && ((a - apex).length() > tol
                || ax.normalize_or_zero().dot(axis).abs() < 0.9999
                || (s.abs() - semi.abs()).abs() > 1e-4)
        {
            continue;
        }
        area += f.area;
    }
    // Tessellated area runs slightly under the exact one.
    area >= full * 0.85
}

/// True when the cylinder face is only a partial arc (fillet / slot end), not a full bore.
/// Coaxial cylinder faces of the same radius and axial span count together:
/// many CAD systems store a bore as two half shells.
fn is_partial_cylinder_arc(face: &CadFace, body: &CadBody, radius: f64, axis: DVec3) -> bool {
    let depth = face
        .cylinder_depth
        .filter(|d| *d > 1e-9)
        .unwrap_or_else(|| {
            face.bounding_box
                .map(|bb| {
                    let s = bb.size();
                    s.x.min(s.y).min(s.z).max(s.x.max(s.y).max(s.z) * 0.05)
                })
                .unwrap_or(0.0)
        });
    if radius < 1e-9 || depth < 1e-9 || face.area < 1.0 {
        return false;
    }
    let full = 2.0 * std::f64::consts::PI * radius * depth;
    // Closed holes are ~full lateral area; slot ends / corner fillets are often ≤ half.
    if face.area >= full * 0.65 {
        return false;
    }
    let area: f64 = face.area + same_cylinder_shells(face, body, radius, axis).map(|f| f.area).sum::<f64>();
    area < full * 0.65
}

/// The other cylinder faces of the same cylinder as `face` (same radius,
/// coaxial, same axial span) — the second half shell of a split bore.
fn same_cylinder_shells<'a>(face: &'a CadFace, body: &'a CadBody, radius: f64, axis: DVec3) -> impl Iterator<Item = &'a CadFace> + 'a {
    let axis = axis.normalize_or_zero();
    let tol = (radius * 1e-3).max(1e-3);
    let d0 = face.cylinder_depth.unwrap_or(0.0);
    body.faces.iter().filter(move |f| {
        if f.id == face.id || !f.surface_kind.is_cylinder() {
            return false;
        }
        let (Some(r), Some(a)) = (f.cylinder_radius, f.cylinder_axis) else {
            return false;
        };
        let to = f.center - face.center;
        (r - radius).abs() <= tol
            && a.normalize_or_zero().dot(axis).abs() > 0.9999
            && (to - axis * to.dot(axis)).length() <= tol
            && to.dot(axis).abs() <= tol
            && (f.cylinder_depth.unwrap_or(0.0) - d0).abs() <= tol
    })
}

/// Drill point at the closed end of a bore: coaxial cone faces from r ≈ 0 to
/// r ≈ `radius` whose apex lies beyond the end at `height` (outside the
/// cylinder). Returns the point angle (°, included) and the cone faces.
fn drill_point_at(face: &CadFace, body: &CadBody, radius: f64, axis: DVec3, height: f64) -> Option<(f64, Vec<FaceId>)> {
    let axis = axis.normalize_or_zero();
    let mid = face.center.dot(axis);
    let tol = (radius * 0.02).max(0.01);
    let mut ids = Vec::new();
    let mut angle = None;
    for f in &body.faces {
        if !f.surface_kind.is_cone() {
            continue;
        }
        let (Some(apex), Some(a), Some(semi), Some(r0), Some(r1)) =
            (f.cone_apex, f.cone_axis, f.cone_semi_angle, f.cone_r_min, f.cone_r_max)
        else {
            continue;
        };
        if a.normalize_or_zero().dot(axis).abs() < 0.9999 || r0 > tol || (r1 - radius).abs() > tol {
            continue;
        }
        let to = apex - face.center;
        if (to - axis * to.dot(axis)).length() > tol {
            continue;
        }
        // Apex beyond this end of the cylinder, on the far side from its middle.
        let h = apex.dot(axis);
        if (h - height).signum() != (height - mid).signum() && (h - height).abs() > tol || (h - height).abs() > radius * 2.0 + tol {
            continue;
        }
        angle = Some(2.0 * semi.abs().to_degrees());
        ids.push(f.id);
    }
    angle.map(|a| (a, ids))
}

/// A cone from r ≈ 0 ending on a coaxial bore of its large radius: a drill
/// point (blind-hole bottom), not a countersink.
fn is_drill_point_cone(face: &CadFace, body: &CadBody, axis: DVec3, r_min: f64, r_max: f64) -> bool {
    let tol = (r_max * 0.02).max(0.01);
    if r_min > tol {
        return false;
    }
    body.faces.iter().any(|f| {
        f.surface_kind.is_cylinder()
            && f.cylinder_radius.is_some_and(|r| (r - r_max).abs() <= tol)
            && f.cylinder_axis.is_some_and(|a| a.normalize_or_zero().dot(axis).abs() > 0.9999)
            && {
                let to = f.center - face.center;
                (to - axis * to.dot(axis)).length() <= tol
            }
    })
}

/// Blind circular pocket: coaxial floor ≈ πr² at one end and shallow aspect.
fn looks_like_circular_pocket(
    cyl: &CadFace,
    body: &CadBody,
    radius: f64,
    axis: DVec3,
    depth: f64,
) -> bool {
    let diameter = radius * 2.0;
    if diameter < 1e-9 || depth / diameter > 0.55 {
        return false;
    }
    let full = std::f64::consts::PI * radius * radius;
    let eps = (depth * 0.12).max(0.4);
    // The floor may sit at either end (a part laid upside down): it is the
    // disk whose outward normal points into the cylinder.
    end_disks(cyl, body, radius, axis, eps, 0.4)
        .into_iter()
        .any(|(face, into_cyl)| face.area >= full * 0.85 && face.area <= full * 1.2 && into_cyl)
}

/// True when a coaxial planar face covers ~the full disk (boss top), not an annulus (hole).
/// A boss cap's outward normal points away from the cylinder, a blind-hole
/// floor's into it — so either end is checked, whichever way the part lies.
fn has_solid_cylindrical_end_cap(cyl: &CadFace, body: &CadBody, radius: f64, axis: DVec3) -> bool {
    let full = std::f64::consts::PI * radius * radius;
    if full < 1.0 {
        return false;
    }
    let Some(cyl_bb) = cyl.bounding_box else {
        return false;
    };
    let len = project_max_axis(cyl_bb, axis) - project_min_axis(cyl_bb, axis);
    let eps = (len * 0.08).max(0.4);
    // Full disk ≈ πr² (boss). Counterbore annuli differ from πr².
    end_disks(cyl, body, radius, axis, eps, 0.35)
        .into_iter()
        .any(|(face, into_cyl)| face.area >= full * 0.85 && face.area <= full * 1.2 && !into_cyl)
}

/// Planar faces across the axis at either end of the cylinder face `cyl`
/// (within `eps` along the axis, centre within `radial_frac`·r of the axis),
/// each with whether its outward normal points into the cylinder.
fn end_disks<'a>(
    cyl: &CadFace,
    body: &'a CadBody,
    radius: f64,
    axis: DVec3,
    eps: f64,
    radial_frac: f64,
) -> Vec<(&'a CadFace, bool)> {
    let Some(cyl_bb) = cyl.bounding_box else {
        return Vec::new();
    };
    // Heights along the axis with its dominant component positive, so they
    // match the bounding-box coordinates.
    let axis = axis.normalize_or_zero();
    let axis = if dominant_axis_unit(axis).dot(axis) < 0.0 { -axis } else { axis };
    let lo = project_min_axis(cyl_bb, axis);
    let hi = project_max_axis(cyl_bb, axis);
    let mut out = Vec::new();
    for face in &body.faces {
        if !face.surface_kind.is_planar() {
            continue;
        }
        let n = face.normal.normalize_or_zero();
        if n.dot(axis).abs() < 0.9 {
            continue;
        }
        let h = face.center.dot(axis);
        // Direction from this end into the cylinder.
        let into = if (h - lo).abs() <= eps {
            axis
        } else if (h - hi).abs() <= eps {
            -axis
        } else {
            continue;
        };
        let to = face.center - cyl.center;
        let radial = (to - axis * to.dot(axis)).length();
        if radial > radius * radial_frac {
            continue;
        }
        out.push((face, n.dot(into) > 0.0));
    }
    out
}

fn dominant_axis_unit(axis: DVec3) -> DVec3 {
    let a = axis.abs();
    if a.z >= a.x && a.z >= a.y {
        DVec3::Z
    } else if a.y >= a.x {
        DVec3::Y
    } else {
        DVec3::X
    }
}

/// Heights of the two ends of a cylinder face along `axis` (as
/// `face.center.dot(axis)` measures them). Axis along X, Y or Z: the
/// bounding-box coordinates; an oblique axis: the cylinder's axis midpoint
/// ± half its length — box coordinates do not lie on an oblique axis.
fn axial_ends(face: &CadFace, bb: Aabb, axis: DVec3) -> (f64, f64) {
    let aligned = axis.abs().max_element() >= 0.999;
    match face.cylinder_depth.filter(|d| *d > 1e-9) {
        Some(d) if !aligned => {
            let c = face.center.dot(axis);
            (c - d * 0.5, c + d * 0.5)
        }
        _ => (project_min_axis(bb, axis), project_max_axis(bb, axis)),
    }
}

fn project_min_axis(bb: Aabb, axis: DVec3) -> f64 {
    let a = axis.abs();
    if a.z >= a.x && a.z >= a.y {
        bb.min.z
    } else if a.y >= a.x {
        bb.min.y
    } else {
        bb.min.x
    }
}

fn project_max_axis(bb: Aabb, axis: DVec3) -> f64 {
    let a = axis.abs();
    if a.z >= a.x && a.z >= a.y {
        bb.max.z
    } else if a.y >= a.x {
        bb.max.y
    } else {
        bb.max.x
    }
}

/// Merge co-axial cylinder scraps (same hole / stepped counterbore) into one feature.
/// Diameter = smallest (drill); depth = largest axial extent; steps retained.
/// The „ (Spitze 118°)“ part of a hole name (drill point at its closed end).
fn drill_point_suffix(name: &str) -> Option<String> {
    let i = name
        .char_indices()
        .map(|(i, _)| i)
        .find(|&i| crate::i18n::starts_with_key(&name[i..], "recognition.drill_point"))?;
    let j = name[i..].find(')')? + i + 1;
    Some(name[i..j].to_string())
}

fn merge_coaxial_holes(raw: Vec<CamFeature>, ids: &mut IdGenerator) -> Vec<CamFeature> {
    use crate::cam::feature::HoleStep;
    let mut groups: Vec<CamFeature> = Vec::new();
    for feat in raw {
        let mut merged = false;
        for g in &mut groups {
            // The other half shell of the same bore: same Ø, depth and span —
            // only its faces and bounds join, no step.
            // (A cylinder's position is its axis midpoint: equal for both halves.)
            let same_span = (g.position - feat.position).length() < 1e-3;
            if same_axis_hole(g, &feat)
                && same_span
                && feat.taper_angle_deg.is_none()
                && g.hole_steps.len() == 1
                && (g.dimensions.primary - feat.dimensions.primary).abs() < 1e-3
                && (g.dimensions.depth - feat.dimensions.depth).abs() < 1e-3
            {
                for f in &feat.face_ids {
                    if !g.face_ids.contains(f) {
                        g.face_ids.push(*f);
                    }
                }
                if let (Some(a), Some(b)) = (g.bounds, feat.bounds) {
                    g.bounds = Some(Aabb { min: a.min.min(b.min), max: a.max.max(b.max) });
                }
                // A drill point closes the hole: it stays blind.
                let pointed = drill_point_suffix(&g.name).or_else(|| drill_point_suffix(&feat.name));
                if pointed.is_some() {
                    g.hole_kind = HoleKind::Blind;
                } else if feat.hole_kind == HoleKind::Through {
                    g.hole_kind = HoleKind::Through;
                }
                g.confidence = g.confidence.max(feat.confidence);
                merged = true;
                break;
            }
            if same_axis_hole(g, &feat) {
                g.hole_steps.push(HoleStep {
                    diameter: feat.dimensions.primary,
                    depth: feat.dimensions.depth,
                });
                // Preserve analytical countersink taper across merges.
                if feat.taper_angle_deg.is_some() {
                    g.taper_angle_deg = feat.taper_angle_deg.or(g.taper_angle_deg);
                    // Cone depth is the countersink depth (not the through bore).
                    if feat.dimensions.depth > 1e-9 {
                        g.dimensions.depth = feat.dimensions.depth;
                    }
                    if feat.dimensions.secondary > 1e-9 {
                        g.dimensions.secondary = feat.dimensions.secondary;
                    }
                }
                let has_taper = g.taper_angle_deg.is_some();
                if has_taper {
                    // Senkung: primary = opening (max Ø), secondary = bore (min Ø).
                    let open = g.dimensions.primary.max(feat.dimensions.primary);
                    let bore = g.dimensions.primary.min(feat.dimensions.primary).min(
                        if g.dimensions.secondary > 1e-9 {
                            g.dimensions.secondary
                        } else {
                            open
                        },
                    );
                    g.dimensions.primary = open;
                    g.dimensions.secondary = bore;
                } else if feat.dimensions.primary < g.dimensions.primary - 1e-6 {
                    // Plain stepped hole: keep drill Ø (min) and full depth (max).
                    g.dimensions.primary = feat.dimensions.primary;
                    g.dimensions.secondary = feat.dimensions.secondary;
                    g.position = feat.position;
                    g.orientation = feat.orientation;
                }
                if !has_taper {
                    g.dimensions.depth = g.dimensions.depth.max(feat.dimensions.depth);
                }
                g.face_ids.extend(feat.face_ids.iter().copied());
                if let (Some(a), Some(b)) = (g.bounds, feat.bounds) {
                    g.bounds = Some(Aabb {
                        min: a.min.min(b.min),
                        max: a.max.max(b.max),
                    });
                }
                // A drill point closes the hole: it stays blind.
                let pointed = drill_point_suffix(&g.name).or_else(|| drill_point_suffix(&feat.name));
                if pointed.is_some() {
                    g.hole_kind = HoleKind::Blind;
                } else if feat.hole_kind == HoleKind::Through {
                    g.hole_kind = HoleKind::Through;
                }
                let stepped = g.hole_steps.len() > 1;
                let countersink = has_taper
                    || (stepped
                        && g.hole_steps.iter().map(|s| s.diameter).fold(0.0, f64::max)
                            > g.hole_steps
                                .iter()
                                .map(|s| s.diameter)
                                .fold(f64::INFINITY, f64::min)
                                + 0.5
                        && g.hole_steps.iter().map(|s| s.depth).fold(0.0, f64::max) * 0.55
                            > g.hole_steps
                                .iter()
                                .map(|s| s.depth)
                                .fold(f64::INFINITY, f64::min));
                // M32: stepped cylinders without cone = Flachsenkung (counterbore);
                // name both measured diameters instead of the bore twice.
                let cyl_counterbore = if countersink && !has_taper {
                    let sink = g
                        .hole_steps
                        .iter()
                        .max_by(|a, b| a.diameter.total_cmp(&b.diameter))
                        .map(|s| (s.diameter, s.depth));
                    let bore = g
                        .hole_steps
                        .iter()
                        .map(|s| s.diameter)
                        .fold(f64::INFINITY, f64::min);
                    sink.map(|s| (s, bore))
                } else {
                    None
                };
                g.name = if let Some((sink, bore)) = cyl_counterbore {
                    t!(
                        "recognition.counterbore",
                        d = format!("{:.1}", sink.0),
                        depth = format!("{:.1}", sink.1),
                        bore = format!("{bore:.1}"),
                        kind = g.hole_kind.label(),
                        point = pointed.clone().unwrap_or_default()
                    )
                } else if countersink || has_taper {
                    t!(
                        "recognition.countersink_merged",
                        open = format!("{:.1}", g.dimensions.primary),
                        bottom = format!("{:.1}", g.dimensions.secondary),
                        kind = g.hole_kind.label()
                    )
                } else {
                    t!(
                        "recognition.hole_merged",
                        d = format!("{:.3}", g.dimensions.primary),
                        kind = g.hole_kind.label(),
                        steps = if stepped { t!("recognition.stepped") } else { "" },
                        point = pointed.clone().unwrap_or_default()
                    )
                };
                g.confidence = g.confidence.max(feat.confidence);
                merged = true;
                break;
            }
        }
        if !merged {
            let mut f = feat;
            f.hole_steps = vec![HoleStep {
                diameter: f.dimensions.primary,
                depth: f.dimensions.depth,
            }];
            groups.push(f);
        }
    }
    // Sort steps largest diameter first.
    for g in &mut groups {
        g.hole_steps
            .sort_by(|a, b| b.diameter.partial_cmp(&a.diameter).unwrap());
    }
    let _ = ids;
    groups
}

fn same_axis_hole(a: &CamFeature, b: &CamFeature) -> bool {
    let ax = a.orientation.normalize_or_zero();
    let bx = b.orientation.normalize_or_zero();
    if ax.dot(bx).abs() < 0.98 {
        return false;
    }
    // Radial distance between centers (perp. to axis).
    let delta = b.position - a.position;
    let axial = delta.dot(ax);
    // Two blind bores from opposite sides with material left between them:
    // two holes, each drilled from its own mouth.
    if a.hole_kind == HoleKind::Blind
        && b.hole_kind == HoleKind::Blind
        && ax.dot(bx) < 0.0
        && axial.abs() > (a.dimensions.depth + b.dimensions.depth) * 0.5 + 1e-3
    {
        return false;
    }
    let radial = (delta - ax * axial).length();
    // Allow stepped counterbore (different Ø) on the same axis.
    let max_r = a.dimensions.primary.max(b.dimensions.primary) * 0.5;
    radial < max_r * 0.35 + 0.35
}

/// True when the cylinder AABB sits on a body outer corner/edge (fillet), not inside.
fn is_boundary_fillet(face_bb: Aabb, body_bb: Aabb, axis: DVec3) -> bool {
    let a = axis.abs();
    let eps = 0.35;
    let touch = |fmin: f64, fmax: f64, bmin: f64, bmax: f64| {
        (fmin - bmin).abs() < eps || (fmax - bmax).abs() < eps
    };
    // Lateral plane = the two axes perpendicular to the cylinder axis.
    let (t0, t1) = if a.z >= a.x && a.z >= a.y {
        (
            touch(face_bb.min.x, face_bb.max.x, body_bb.min.x, body_bb.max.x),
            touch(face_bb.min.y, face_bb.max.y, body_bb.min.y, body_bb.max.y),
        )
    } else if a.y >= a.x {
        (
            touch(face_bb.min.x, face_bb.max.x, body_bb.min.x, body_bb.max.x),
            touch(face_bb.min.z, face_bb.max.z, body_bb.min.z, body_bb.max.z),
        )
    } else {
        (
            touch(face_bb.min.y, face_bb.max.y, body_bb.min.y, body_bb.max.y),
            touch(face_bb.min.z, face_bb.max.z, body_bb.min.z, body_bb.max.z),
        )
    };
    t0 && t1
}

fn body_lateral_radius(body_size: DVec3, axis: DVec3) -> f64 {
    let a = axis.abs();
    let (u, v) = if a.z >= a.x && a.z >= a.y {
        (body_size.x, body_size.y)
    } else if a.y >= a.x {
        (body_size.x, body_size.z)
    } else {
        (body_size.y, body_size.z)
    };
    0.5 * u.max(v)
}

fn body_extent_along_axis(body_size: DVec3, axis: DVec3) -> f64 {
    let a = axis.abs();
    if a.z >= a.x && a.z >= a.y {
        body_size.z
    } else if a.y >= a.x {
        body_size.y
    } else {
        body_size.x
    }
}

fn depth_along_axis(bb: Aabb, axis: DVec3) -> f64 {
    let s = bb.size();
    let a = axis.abs();
    if a.z >= a.x && a.z >= a.y {
        s.z
    } else if a.y >= a.x {
        s.y
    } else {
        s.x
    }
}

fn depth_along_thickness(bb: Aabb, body_size: DVec3) -> f64 {
    let s = bb.size();
    if body_size.z <= body_size.x && body_size.z <= body_size.y {
        s.z
    } else if body_size.y <= body_size.x {
        s.y
    } else {
        s.x
    }
}

/// Outer hub / boss wall: coaxial smaller bore + annular (or solid) end cap.
/// Also: B-Rep normal pointing away from the axis (solid inside the cylinder).
fn is_outer_cylinder_wall(face: &CadFace, body: &CadBody, radius: f64, axis: DVec3) -> bool {
    let axis = axis.normalize_or_zero();
    let n = face.normal.normalize_or_zero();
    let n_lat = n - axis * n.dot(axis);
    // Outward-from-solid lateral normal away from axis ⇒ outer wall.
    // (Hole walls point toward the axis / cavity.)
    // Require a high-end disk/annulus so counterbore walls (step floor at the
    // *low* end) stay holes and can merge as stepped drills.
    let inner = coaxial_inner_bore(body, face, radius, axis);
    if let Some(inner_r) = inner {
        if has_boss_end_cap(face, body, radius, axis, Some(inner_r)) {
            return true;
        }
    }
    if n_lat.length_squared() > 1e-8 && n.dot(n_lat.normalize()) > 0.25 {
        if has_boss_end_cap(face, body, radius, axis, None) {
            return true;
        }
    }
    false
}

fn coaxial_inner_bore(body: &CadBody, face: &CadFace, radius: f64, axis: DVec3) -> Option<f64> {
    let mut best = None;
    for other in &body.faces {
        if other.id == face.id || !other.surface_kind.is_cylinder() {
            continue;
        }
        let Some(or) = other.cylinder_radius.filter(|r| *r > 1e-9) else {
            continue;
        };
        if or >= radius * 0.95 {
            continue;
        }
        let oaxis = other
            .cylinder_axis
            .map(|a| a.normalize_or_zero())
            .unwrap_or(DVec3::Z);
        if oaxis.dot(axis).abs() < 0.98 {
            continue;
        }
        let delta = other.center - face.center;
        let radial = (delta - axis * delta.dot(axis)).length();
        if radial > (radius - or).max(0.5) * 0.5 + 0.5 {
            continue;
        }
        if !axial_ranges_overlap(face, other, axis) {
            continue;
        }
        best = Some(match best {
            Some(b) if b < or => b,
            _ => or,
        });
    }
    best
}

fn axial_ranges_overlap(a: &CadFace, b: &CadFace, axis: DVec3) -> bool {
    let (Some(ab), Some(bb)) = (a.bounding_box, b.bounding_box) else {
        return true;
    };
    let a0 = project_min_axis(ab, axis);
    let a1 = project_max_axis(ab, axis);
    let b0 = project_min_axis(bb, axis);
    let b1 = project_max_axis(bb, axis);
    a0 <= b1 + 0.5 && b0 <= a1 + 0.5
}

/// Solid disk ≈ πR² or annulus ≈ π(R²−r²) closing a protruding boss: at
/// either end, its outward normal pointing away from the cylinder (a blind
/// floor or a counterbore step points into it) — whichever way the part lies.
fn has_boss_end_cap(
    cyl: &CadFace,
    body: &CadBody,
    radius: f64,
    axis: DVec3,
    inner_r: Option<f64>,
) -> bool {
    let full = std::f64::consts::PI * radius * radius;
    let expected = match inner_r {
        Some(ir) if ir > 1e-9 && ir < radius => std::f64::consts::PI * (radius * radius - ir * ir),
        _ => full,
    };
    if expected < 1.0 {
        return false;
    }
    let Some(cyl_bb) = cyl.bounding_box else {
        return false;
    };
    let len = project_max_axis(cyl_bb, axis) - project_min_axis(cyl_bb, axis);
    let eps = (len * 0.12).max(0.5);
    end_disks(cyl, body, radius, axis, eps, 0.45)
        .into_iter()
        .any(|(face, into_cyl)| face.area >= expected * 0.7 && face.area <= expected * 1.35 && !into_cyl)
}

/// `bb` with its extent along the dominant component of `axis` taken from `body`.
fn span_body_along(mut bb: Aabb, body: Aabb, axis: DVec3) -> Aabb {
    let a = axis.abs();
    if a.z >= a.x && a.z >= a.y {
        (bb.min.z, bb.max.z) = (body.min.z, body.max.z);
    } else if a.y >= a.x {
        (bb.min.y, bb.max.y) = (body.min.y, body.max.y);
    } else {
        (bb.min.x, bb.max.x) = (body.min.x, body.max.x);
    }
    bb
}

/// The CAD cylinder axis has any sign: its dominant component made positive,
/// so heights along it match the bounding-box coordinates
/// ([`project_min_axis`] / [`project_max_axis`]).
fn canonical_axis(a: DVec3) -> DVec3 {
    let m = a.abs();
    let c = if m.z >= m.x && m.z >= m.y {
        a.z
    } else if m.y >= m.x {
        a.y
    } else {
        a.x
    };
    if c < 0.0 { -a } else { a }
}

fn classify_through_blind(
    face: &CadFace,
    body: &CadBody,
    radius: f64,
    axis: DVec3,
    depth: f64,
    body_size: DVec3,
) -> HoleKind {
    // Prefer openings on both axial ends (pierces local plate), not full body AABB
    // height (flange+hub would make bolt holes look blind).
    if let Some(bb) = face.bounding_box {
        let (lo, hi) = axial_ends(face, bb, axis);
        // A drill point closes its end: blind, whatever planes lie at that height.
        if drill_point_at(face, body, radius, axis, lo).is_some() || drill_point_at(face, body, radius, axis, hi).is_some() {
            return HoleKind::Blind;
        }
        let open_lo = planar_opening_at(face, body, axis, lo, radius);
        let open_hi = planar_opening_at(face, body, axis, hi, radius);
        if open_lo && open_hi {
            return HoleKind::Through;
        }
        if open_lo || open_hi {
            // One mouth open + nothing closing the other end → still through
            // on thin plates (the far side may be curved or slanted).
            let closed = if open_lo { hi } else { lo };
            if !has_blind_floor(face, body, axis, closed, radius) && !material_beyond(face, body, axis, closed, radius) {
                return HoleKind::Through;
            }
            return HoleKind::Blind;
        }
    }
    let body_along = body_extent_along_axis(body_size, axis);
    let thickness = body_size.x.min(body_size.y).min(body_size.z);
    if thickness < 1e-6 {
        return HoleKind::Unknown;
    }
    let through_by_thickness = depth >= thickness * 0.85;
    let through_by_axis = body_along > 1e-6 && depth / body_along >= 0.85;
    if through_by_thickness || through_by_axis {
        HoleKind::Through
    } else if depth >= thickness * 0.05 {
        HoleKind::Blind
    } else {
        HoleKind::Unknown
    }
}

/// The bore `cyl` ends in a plane at `height`: a face that lies round its
/// axis and looks out of it. A face at the same height anywhere else on the
/// part says nothing (2026-12-28: the floor of a wider bore beside it made
/// a blind bore „Durchgang“, which is drilled deeper than drawn).
fn planar_opening_at(cyl: &CadFace, body: &CadBody, axis: DVec3, height: f64, radius: f64) -> bool {
    let out = if height >= cyl.center.dot(axis) { axis } else { -axis };
    let mouth = std::f64::consts::PI * radius * radius;
    let eps = (radius * 0.15).max(0.4);
    for face in &body.faces {
        if !face.surface_kind.is_planar() {
            continue;
        }
        let n = face.normal.normalize_or_zero();
        if n.dot(out) < 0.9 {
            continue;
        }
        if (face.center.dot(axis) - height).abs() > eps {
            continue;
        }
        let mouth_at = cyl.center + axis * (height - cyl.center.dot(axis));
        let round_it = face.bounding_box.map_or(true, |b| {
            let reach = DVec3::splat(radius + eps);
            mouth_at.cmpge(b.min - reach).all() && mouth_at.cmple(b.max + reach).all()
        });
        if !round_it {
            continue;
        }
        // Outer skin / annulus around the hole — must be clearly larger than the
        // blind floor disk (≈ πr²). Threshold 1.5 avoids classifying floors as mouths.
        if face.area >= mouth * 1.5 {
            return true;
        }
    }
    false
}

/// A disk of the bore's size on its axis at `height`, looking into it.
fn has_blind_floor(cyl: &CadFace, body: &CadBody, axis: DVec3, height: f64, radius: f64) -> bool {
    let into = if height >= cyl.center.dot(axis) { -axis } else { axis };
    let full = std::f64::consts::PI * radius * radius;
    let eps = (radius * 0.2).max(0.4);
    for face in &body.faces {
        if !face.surface_kind.is_planar() {
            continue;
        }
        if face.area < full * 0.75 || face.area > full * 1.3 {
            continue;
        }
        let n = face.normal.normalize_or_zero();
        if n.dot(into) < 0.9 {
            continue;
        }
        if (face.center.dot(axis) - height).abs() > eps {
            continue;
        }
        let d = face.center - cyl.center;
        if (d - axis * d.dot(axis)).length() > 0.45 * radius {
            continue;
        }
        return true;
    }
    false
}

/// Material on the axis within one radius beyond the end at `height`: a
/// floor of any other form (rounded corner, ball) closes the bore.
fn material_beyond(cyl: &CadFace, body: &CadBody, axis: DVec3, height: f64, radius: f64) -> bool {
    let up = if height >= cyl.center.dot(axis) { 1.0 } else { -1.0 };
    let end = cyl.center + axis * (height - cyl.center.dot(axis));
    let probes: Vec<DVec3> = (1..=5).map(|k| end + axis * (up * (0.05 + 0.2 * k as f64 * radius))).collect();
    // Not readable: closed, a blind bore never cuts deeper than drawn.
    let Ok(dir) = tempfile::tempdir() else { return true };
    let path = dir.path().join("body.brep");
    if std::fs::write(&path, body.occt_shape.brep_bytes()).is_err() {
        return true;
    }
    use crate::cad::occt_cyl::BrepPointClass as C;
    crate::cad::occt_cyl::classify_brep_points(&path, &probes, 1e-6).iter().any(|c| matches!(c, C::Inside | C::Unknown))
}

fn hole_confidence(radius: f64, depth: f64, bb: Aabb) -> f64 {
    let s = bb.size();
    let mut cross = [s.x, s.y, s.z];
    cross.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let roundness = if cross[1] < 1e-9 {
        0.0
    } else {
        1.0 - ((cross[0] - cross[1]).abs() / cross[1]).min(1.0)
    };
    let aspect_ok = if radius > 1e-6 {
        (depth / (radius * 2.0)).clamp(0.05, 20.0)
    } else {
        0.0
    };
    let aspect_score = if (0.1..=15.0).contains(&aspect_ok) {
        0.9
    } else {
        0.6
    };
    (0.55 + 0.25 * roundness + 0.15 * aspect_score).clamp(0.5, 0.95)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::geometry::{CadDocument, CadShapeKind, OcctShapeHandle};
    use crate::cad::surface_query::classify_body_surfaces;
    use crate::cad::topology::aabb_of;
    use crate::cam::feature::FeatureKind;
    use crate::scene::object_id::{BodyId, CadObjectId, IdGenerator, MeshId};
    use glam::dvec3;
    use opencascade::primitives::Shape;

    fn body_from_shape(shape: &Shape, name: &str) -> CadBody {
        let bb = aabb_of(shape);
        let handle = OcctShapeHandle::from_shape(shape).expect("brep");
        let mut ids = IdGenerator::new();
        let body_id = BodyId(ids.next());
        let faces = crate::cad::topology::extract_faces(shape, body_id, &mut ids);
        CadBody {
            id: body_id,
            name: name.into(),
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
            occt_shape: handle,
            relief: None,
        }
    }

    #[test]
    fn plate_with_hole_finds_cylindrical_hole() {
        let plate = Shape::box_with_dimensions(40.0, 40.0, 10.0);
        let drill = Shape::cylinder(dvec3(20.0, 20.0, -5.0), 5.0, dvec3(0.0, 0.0, 1.0), 20.0);
        let part = plate.subtract(&drill);
        let shape = &part.shape;
        let mut body = body_from_shape(shape, "plate_hole");
        classify_body_surfaces(&mut body).expect("classify");

        let mut doc = CadDocument {
            source_fingerprint: None,
            source_path: std::path::PathBuf::from("test"),
            root_id: CadObjectId(1),
            root_shape_type: CadShapeKind::Solid,
            assemblies: Vec::new(),
            bodies: vec![body],
            bounding_box: None,
            occt_root: OcctShapeHandle::from_shape(shape).unwrap(),
        };
        doc.bounding_box = doc.bodies[0].bounding_box;

        let mut ids = IdGenerator::new();
        let holes = recognize_holes(&mut doc, &mut ids).expect("holes");
        assert!(!holes.is_empty());
        let h = holes
            .iter()
            .max_by(|a, b| a.dimensions.depth.partial_cmp(&b.dimensions.depth).unwrap())
            .unwrap();
        assert_eq!(h.kind, FeatureKind::Hole);
        assert!(
            (h.dimensions.primary - 10.0).abs() < 1e-3,
            "Ø={}",
            h.dimensions.primary
        );
        assert!(
            (h.dimensions.depth - 10.0).abs() < 0.05,
            "depth={}",
            h.dimensions.depth
        );
        assert_eq!(h.hole_kind, HoleKind::Through);
    }

    /// 2026-12-28: a blind bore beside a wider one, a pocket or a step of the
    /// same depth stays blind, from either side; its floor may be rounded.
    /// A through bore stays one, out of a slanted face too.
    #[test]
    fn faces_elsewhere_do_not_open_a_blind_bore() {
        let bore = |x: f64, y: f64, d: f64, t: f64| Shape::cylinder(dvec3(x, y, -t), d / 2.0, DVec3::Z, t + 1.0);
        let find = |shape: &Shape| {
            let mut body = body_from_shape(shape, "plate");
            classify_body_surfaces(&mut body).unwrap();
            let mut doc = CadDocument {
                source_fingerprint: None,
                source_path: std::path::PathBuf::from("test"),
                root_id: CadObjectId(1),
                root_shape_type: CadShapeKind::Solid,
                assemblies: Vec::new(),
                bounding_box: body.bounding_box,
                bodies: vec![body],
                occt_root: OcctShapeHandle::from_shape(shape).unwrap(),
            };
            recognize_holes(&mut doc, &mut IdGenerator::new()).unwrap()
        };
        let plate = || Shape::box_from_corners(dvec3(0.0, 0.0, -20.0), dvec3(100.0, 60.0, 0.0));
        let kind = |holes: &[CamFeature], d: f64| {
            let h = holes.iter().find(|h| (h.dimensions.primary - d).abs() < 1e-3).unwrap_or_else(|| panic!("Ø{d}: {:?}", holes.iter().map(|h| &h.name).collect::<Vec<_>>()));
            (h.hole_kind, h.orientation.z.round())
        };
        for t in [10.0, 12.0] {
            let mut s: Shape = plate();
            for b in [bore(15.0, 15.0, 5.0, t), bore(15.0, 45.0, 8.0, t), bore(85.0, 15.0, 6.0, 21.0)] {
                s = s.subtract(&b).into();
            }
            s = s.subtract(&Shape::box_from_corners(dvec3(40.0, 15.0, -t), dvec3(70.0, 45.0, 1.0))).into();
            let holes = find(&s);
            assert_eq!(kind(&holes, 5.0), (HoleKind::Blind, 1.0), "{t}");
            assert_eq!(kind(&holes, 8.0), (HoleKind::Blind, 1.0), "{t}");
            assert_eq!(kind(&holes, 6.0).0, HoleKind::Through);
        }
        // From below, a wider one from above ending at the same height.
        let mut s: Shape = plate();
        s = s.subtract(&Shape::cylinder(dvec3(15.0, 15.0, -21.0), 2.5, DVec3::Z, 11.0)).into();
        s = s.subtract(&bore(30.0, 15.0, 9.0, 10.0)).into();
        let holes = find(&s);
        assert_eq!(kind(&holes, 5.0), (HoleKind::Blind, -1.0));
        assert_eq!(kind(&holes, 9.0), (HoleKind::Blind, 1.0));
        // Ball floor.
        let mut s: Shape = plate().subtract(&bore(15.0, 15.0, 6.0, 10.0)).into();
        s = s.subtract(&Shape::sphere(3.0).at(dvec3(15.0, 15.0, -10.0)).build()).into();
        assert_eq!(kind(&find(&s), 6.0), (HoleKind::Blind, 1.0));
        // Through, out of a slanted underside.
        let cut = Shape::cylinder(dvec3(-20.0, 30.0, -60.0), 45.0, DVec3::X, 140.0);
        let s: Shape = plate().subtract(&cut).into();
        let s: Shape = s.subtract(&bore(50.0, 45.0, 6.0, 30.0)).into();
        assert_eq!(kind(&find(&s), 6.0).0, HoleKind::Through);
    }

    /// An oblique blind bore points out of its mouth, drilled from above or
    /// from below (its mouth lies in no plane square to its axis).
    #[test]
    fn an_oblique_blind_bore_points_out_of_its_mouth() {
        let plate = || Shape::box_from_corners(dvec3(0.0, 0.0, -20.0), dvec3(100.0, 60.0, 0.0));
        let lean = dvec3(0.5, 0.0, 0.75_f64.sqrt());
        for (mouth, out) in [(dvec3(50.0, 30.0, 0.0), lean), (dvec3(50.0, 30.0, -20.0), -lean)] {
            let bore = Shape::cylinder(mouth - out * 10.0, 2.0, out, 14.0);
            let shape: Shape = plate().subtract(&bore).into();
            let mut body = body_from_shape(&shape, "plate");
            classify_body_surfaces(&mut body).unwrap();
            let mut doc = CadDocument {
                source_fingerprint: None,
                source_path: std::path::PathBuf::from("test"),
                root_id: CadObjectId(1),
                root_shape_type: CadShapeKind::Solid,
                assemblies: Vec::new(),
                bounding_box: body.bounding_box,
                bodies: vec![body],
                occt_root: OcctShapeHandle::from_shape(&shape).unwrap(),
            };
            let holes = recognize_holes(&mut doc, &mut IdGenerator::new()).unwrap();
            assert_eq!(holes.len(), 1, "{:?}", holes.iter().map(|h| &h.name).collect::<Vec<_>>());
            assert_eq!(holes[0].hole_kind, HoleKind::Blind);
            assert!(holes[0].orientation.dot(out) > 0.99, "{:?}, mouth {out:?}", holes[0].orientation);
        }
    }

    /// Two blind bores on one axis from opposite sides of a block are two
    /// holes, each with its own direction and depth.
    #[test]
    fn opposite_blind_bores_stay_two_holes() {
        let bar = Shape::box_from_corners(dvec3(0.0, -25.0, -25.0), dvec3(40.0, 25.0, 25.0));
        let up = Shape::cylinder(dvec3(20.0, 0.0, 17.0), 2.5, DVec3::Z, 20.0);
        let down = Shape::cylinder(dvec3(20.0, 0.0, -17.0), 2.5, -DVec3::Z, 20.0);
        let cut: Shape = bar.subtract(&up).into();
        let shape: Shape = cut.subtract(&down).into();
        let mut body = body_from_shape(&shape, "bar");
        classify_body_surfaces(&mut body).unwrap();
        let mut doc = CadDocument {
            source_fingerprint: None,
            source_path: std::path::PathBuf::from("test"),
            root_id: CadObjectId(1),
            root_shape_type: CadShapeKind::Solid,
            assemblies: Vec::new(),
            bounding_box: body.bounding_box,
            bodies: vec![body],
            occt_root: OcctShapeHandle::from_shape(&shape).unwrap(),
        };
        let holes = recognize_holes(&mut doc, &mut IdGenerator::new()).unwrap();
        assert_eq!(holes.len(), 2, "{:?}", holes.iter().map(|h| &h.name).collect::<Vec<_>>());
        for h in &holes {
            assert_eq!(h.hole_kind, HoleKind::Blind);
            assert!(h.orientation.dot(DVec3::Z * h.position.z.signum()) > 0.99, "{:?} at {:?}", h.orientation, h.position);
            assert!(h.dimensions.depth < 9.0, "{}", h.dimensions.depth);
        }
    }

    #[test]
    fn solid_cylinder_is_not_a_hole() {
        let shape = Shape::cylinder_radius_height(5.0, 20.0);
        let mut body = body_from_shape(&shape, "pin");
        classify_body_surfaces(&mut body).unwrap();

        let mut doc = CadDocument {
            source_fingerprint: None,
            source_path: std::path::PathBuf::from("test"),
            root_id: CadObjectId(1),
            root_shape_type: CadShapeKind::Solid,
            assemblies: Vec::new(),
            bodies: vec![body],
            bounding_box: None,
            occt_root: OcctShapeHandle::from_shape(&shape).unwrap(),
        };
        doc.bounding_box = doc.bodies[0].bounding_box;

        let mut ids = IdGenerator::new();
        let holes = recognize_holes(&mut doc, &mut ids).unwrap();
        assert!(holes.is_empty(), "outer cylinder must not be a hole");
    }

    #[test]
    fn two_holes_keep_distinct_diameters() {
        let plate = Shape::box_with_dimensions(80.0, 40.0, 10.0);
        let d1 = Shape::cylinder(dvec3(20.0, 20.0, -5.0), 3.0, dvec3(0.0, 0.0, 1.0), 20.0);
        let d2 = Shape::cylinder(dvec3(55.0, 20.0, -5.0), 8.0, dvec3(0.0, 0.0, 1.0), 20.0);
        let part = plate.subtract(&d1).subtract(&d2);
        let shape = &part.shape;
        let body = body_from_shape(shape, "two_holes");
        let mut doc = CadDocument {
            source_fingerprint: None,
            source_path: std::path::PathBuf::from("test"),
            root_id: CadObjectId(1),
            root_shape_type: CadShapeKind::Solid,
            assemblies: Vec::new(),
            bodies: vec![body],
            bounding_box: None,
            occt_root: OcctShapeHandle::from_shape(shape).unwrap(),
        };
        doc.bounding_box = doc.bodies[0].bounding_box;
        let mut ids = IdGenerator::new();
        let holes = recognize_holes(&mut doc, &mut ids).expect("holes");
        assert_eq!(holes.len(), 2, "merged holes={holes:?}");
        let mut dias: Vec<f64> = holes.iter().map(|h| h.dimensions.primary).collect();
        dias.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert!(
            (dias[0] - 6.0).abs() < 1e-3 && (dias[1] - 16.0).abs() < 1e-3,
            "Øs={dias:?}"
        );
        for h in &holes {
            assert!(
                (h.dimensions.depth - 10.0).abs() < 0.05,
                "depth={}",
                h.dimensions.depth
            );
        }
    }

    #[test]
    fn sample_plate_expected_three_holes() {
        let path =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
        assert!(path.exists(), "missing vendored STEP: {}", path.display());
        let shape = crate::cad::step_io::read_step(&path).expect("read sample plate");
        let body = body_from_shape(&shape, "sample_plate");
        let handle = body.occt_shape.clone();
        let bb = body.bounding_box;
        let mut doc = CadDocument {
            source_fingerprint: None,
            source_path: path.to_path_buf(),
            root_id: CadObjectId(1),
            root_shape_type: CadShapeKind::Solid,
            assemblies: Vec::new(),
            bodies: vec![body],
            bounding_box: bb,
            occt_root: handle,
        };
        let mut ids = IdGenerator::new();
        let holes = recognize_holes(&mut doc, &mut ids).unwrap();
        assert_eq!(holes.len(), 3, "holes={holes:?}");
        let mut rows: Vec<(f64, f64)> = holes
            .iter()
            .map(|h| (h.dimensions.primary, h.dimensions.depth))
            .collect();
        rows.sort_by(|a, b| {
            a.0.partial_cmp(&b.0)
                .unwrap()
                .then(a.1.partial_cmp(&b.1).unwrap())
        });
        // 2× Ø8×8 and 1× Ø12×22
        assert!(
            (rows[0].0 - 8.0).abs() < 0.05 && (rows[0].1 - 8.0).abs() < 0.05,
            "{rows:?}"
        );
        assert!(
            (rows[1].0 - 8.0).abs() < 0.05 && (rows[1].1 - 8.0).abs() < 0.05,
            "{rows:?}"
        );
        assert!(
            (rows[2].0 - 12.0).abs() < 0.05 && (rows[2].1 - 22.0).abs() < 0.05,
            "{rows:?}"
        );
    }

    #[test]
    fn tasche1_one_hole_rejects_cylindrical_boss() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/tasche_1.step");
        assert!(path.exists(), "missing vendored STEP: {}", path.display());
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .unwrap();
        let mut ids = IdGenerator::new();
        let holes = recognize_holes(&mut doc, &mut ids).unwrap();
        assert_eq!(
            holes.len(),
            1,
            "boss Ø14 must not count as hole; got {:?}",
            holes
                .iter()
                .map(|h| h.dimensions.primary)
                .collect::<Vec<_>>()
        );
        assert!(
            (holes[0].dimensions.primary - 11.0).abs() < 0.05,
            "expected Ø11 counterbore drill, got Ø{}",
            holes[0].dimensions.primary
        );
    }

    #[test]
    fn light_topology_plate_hole_still_recognized() {
        let plate = Shape::box_with_dimensions(40.0, 40.0, 10.0);
        let drill = Shape::cylinder(dvec3(20.0, 20.0, -5.0), 5.0, dvec3(0.0, 0.0, 1.0), 20.0);
        let part = plate.subtract(&drill);
        let shape = &part.shape;
        let handle = OcctShapeHandle::from_shape(shape).unwrap();
        let bb = aabb_of(shape);
        let mut ids = IdGenerator::new();
        let body_id = BodyId(ids.next());
        let n_faces = shape.faces().count();
        let mut faces = Vec::with_capacity(n_faces);
        for i in 0..n_faces {
            faces.push(CadFace {
                id: crate::scene::object_id::FaceId(ids.next()),
                body_id,
                local_index: i as u32,
                mesh_id: None,
                bounding_box: None,
                center: DVec3::ZERO,
                normal: dvec3(0.0, 0.0, 1.0),
                area: 0.0,
                edge_ids: Vec::new(),
                triangle_count: 0,
                surface_kind: crate::cad::geometry::CadSurfaceKind::Unknown,
                plane_origin: None,
                cylinder_radius: None,
                cylinder_axis: None,
                cylinder_depth: None,
                cone_semi_angle: None,
                cone_ref_radius: None,
                cone_axis: None,
                cone_apex: None,
                cone_location: None,
                cone_depth: None,
                cone_r_min: None,
                cone_r_max: None,
                cylinder_convex: None,
            });
        }
        let body = CadBody {
            id: body_id,
            name: "light_hole".into(),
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
            source_fingerprint: None,
            source_path: std::path::PathBuf::from("test"),
            root_id: CadObjectId(1),
            root_shape_type: CadShapeKind::Solid,
            assemblies: Vec::new(),
            bodies: vec![body],
            bounding_box: bb,
            occt_root: handle,
        };
        let holes = recognize_holes(&mut doc, &mut ids).expect("holes");
        assert!(!holes.is_empty());
        assert!((holes[0].dimensions.primary - 10.0).abs() < 1e-3);
    }

    #[test]
    fn cone_face_emits_countersink() {
        use crate::cad::geometry::CadSurfaceKind;
        use crate::geometry::bounding_box::Aabb;
        use crate::scene::object_id::{BodyId, FaceId};
        use std::f64::consts::PI;

        let body_bb = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(100.0, 80.0, 25.0),
        };
        let face_bb = Aabb {
            min: dvec3(40.0, 35.0, 20.0),
            max: dvec3(54.0, 49.0, 25.0),
        };
        // Analytical 90° included (45° semi) countersink: Ø14 → Ø6 over 4 mm.
        let face = CadFace {
            id: FaceId(7),
            body_id: BodyId(1),
            local_index: 0,
            mesh_id: None,
            bounding_box: Some(face_bb),
            center: face_bb.center(),
            normal: dvec3(0.0, 0.0, 1.0),
            // Full frustum lateral area π·(r_min + r_max)·depth / cos(semi).
            area: PI * 10.0 * 4.0 * std::f64::consts::SQRT_2,
            edge_ids: Vec::new(),
            triangle_count: 0,
            surface_kind: CadSurfaceKind::Cone,
            plane_origin: None,
            cylinder_radius: None,
            cylinder_axis: None,
            cylinder_depth: None,
            cone_semi_angle: Some(PI / 4.0),
            cone_ref_radius: Some(7.0),
            cone_axis: Some(DVec3::Z),
            cone_apex: Some(dvec3(47.0, 42.0, 29.0)),
            cone_location: Some(dvec3(47.0, 42.0, 22.0)),
            cone_depth: Some(4.0),
            cone_r_min: Some(3.0),
            cone_r_max: Some(7.0),
            cylinder_convex: None,
        };
        let mk_body = |faces: Vec<CadFace>| CadBody {
            id: BodyId(1),
            name: "synth".into(),
            assembly_id: None,
            shape_kind: CadShapeKind::Solid,
            faces,
            edges: Vec::new(),
            vertices: Vec::new(),
            mesh_id: None,
            bounding_box: Some(body_bb),
            triangle_count: 0,
            vertex_count: 0,
            surface_area: 0.0,
            volume: None,
            occt_shape: OcctShapeHandle::from_shape(&Shape::box_with_dimensions(1.0, 1.0, 1.0))
                .unwrap(),
            relief: None,
        };
        let body = mk_body(vec![face.clone()]);
        let mut ids = IdGenerator::new();
        let feat =
            countersink_from_cone(&face, &body, body_bb.size(), &mut ids).expect("cone → Senkung");
        assert!(feat.name.contains("Senkung"), "{}", feat.name);
        assert!((feat.dimensions.primary - 14.0).abs() < 1e-6);
        assert!((feat.dimensions.secondary - 6.0).abs() < 1e-6);
        assert!((feat.dimensions.depth - 4.0).abs() < 1e-6);
        assert!((feat.taper_angle_deg.unwrap() - 45.0).abs() < 1e-3);

        // Arc piece of the same cone (chamfer along a rounded outline): no Senkung.
        let mut arc = face.clone();
        arc.area = face.area * 0.25;
        let arc_body = mk_body(vec![arc.clone()]);
        assert!(
            countersink_from_cone(&arc, &arc_body, body_bb.size(), &mut ids).is_none(),
            "a quarter arc of a cone is a contour chamfer, not a countersink"
        );

        // The same countersink exported as two half shells is still one.
        let mut half_a = face.clone();
        half_a.area = face.area * 0.5;
        let mut half_b = half_a.clone();
        half_b.id = FaceId(8);
        half_b.local_index = 1;
        let halves = mk_body(vec![half_a.clone(), half_b]);
        assert!(
            countersink_from_cone(&half_a, &halves, body_bb.size(), &mut ids).is_some(),
            "two half shells make a full countersink"
        );
    }

    /// A blind bore Ø10 × 12 stored as two half-shell cylinders with a 118°
    /// drill point (also two half shells), opening at the top Z 20: one blind
    /// hole pointing up, its point named and owned — no „Senkung“.
    #[test]
    fn split_bore_with_drill_point_is_one_blind_hole() {
        use crate::cad::geometry::CadSurfaceKind;
        use crate::geometry::bounding_box::Aabb;
        use crate::scene::object_id::{BodyId, FaceId};
        use std::f64::consts::PI;

        let (cx, cy, r, top, depth) = (50.0, 40.0, 5.0, 20.0, 12.0);
        let semi = 59.0_f64.to_radians();
        let tip_h = r / semi.tan();
        let bottom = top - depth;
        let base = |id: u64, kind: CadSurfaceKind, bb: Aabb, center: DVec3, normal: DVec3, area: f64| CadFace {
            id: FaceId(id),
            body_id: BodyId(1),
            local_index: id as u32,
            mesh_id: None,
            bounding_box: Some(bb),
            center,
            normal,
            area,
            edge_ids: Vec::new(),
            triangle_count: 0,
            surface_kind: kind,
            plane_origin: None,
            cylinder_radius: None,
            cylinder_axis: None,
            cylinder_depth: None,
            cone_semi_angle: None,
            cone_ref_radius: None,
            cone_axis: None,
            cone_apex: None,
            cone_location: None,
            cone_depth: None,
            cone_r_min: None,
            cone_r_max: None,
            cylinder_convex: None,
        };
        let half_bb = |y0: f64, y1: f64, z0: f64, z1: f64| Aabb { min: dvec3(cx - r, y0, z0), max: dvec3(cx + r, y1, z1) };
        let mut faces = Vec::new();
        // Top face with the mouth (plate 100 × 80 minus the hole).
        faces.push(base(1, CadSurfaceKind::Plane, Aabb { min: dvec3(0.0, 0.0, top), max: dvec3(100.0, 80.0, top) }, dvec3(50.0, 40.0, top), DVec3::Z, 8000.0 - PI * r * r));
        // Bottom face of the plate.
        faces.push(base(2, CadSurfaceKind::Plane, Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(100.0, 80.0, 0.0) }, dvec3(50.0, 40.0, 0.0), -DVec3::Z, 8000.0));
        for (id, y0, y1, n) in [(3, cy - r, cy, -DVec3::Y), (4, cy, cy + r, DVec3::Y)] {
            let mut f = base(id, CadSurfaceKind::Cylinder, half_bb(y0, y1, bottom, top), dvec3(cx, cy, bottom + depth * 0.5), n, PI * r * depth);
            f.cylinder_radius = Some(r);
            f.cylinder_axis = Some(DVec3::Z);
            f.cylinder_depth = Some(depth);
            faces.push(f);
        }
        let slant = (r * r + tip_h * tip_h).sqrt();
        for (id, y0, y1) in [(5, cy - r, cy), (6, cy, cy + r)] {
            let mut f = base(id, CadSurfaceKind::Cone, half_bb(y0, y1, bottom - tip_h, bottom), dvec3(cx, cy, bottom - tip_h * 0.5), DVec3::Z, PI * r * slant * 0.5);
            f.cone_semi_angle = Some(semi);
            f.cone_axis = Some(DVec3::Z);
            f.cone_apex = Some(dvec3(cx, cy, bottom - tip_h));
            f.cone_depth = Some(tip_h);
            f.cone_r_min = Some(0.0);
            f.cone_r_max = Some(r);
            faces.push(f);
        }
        let body_bb = Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(100.0, 80.0, top) };
        let body = CadBody {
            id: BodyId(1),
            name: "synth".into(),
            assembly_id: None,
            shape_kind: CadShapeKind::Solid,
            faces,
            edges: Vec::new(),
            vertices: Vec::new(),
            mesh_id: None,
            bounding_box: Some(body_bb),
            triangle_count: 0,
            vertex_count: 0,
            surface_area: 0.0,
            volume: None,
            occt_shape: OcctShapeHandle::from_shape(&Shape::box_with_dimensions(1.0, 1.0, 1.0)).unwrap(),
            relief: None,
        };
        let mut ids = IdGenerator::new();
        let mut raw = Vec::new();
        for f in &body.faces {
            if let Some(h) = hole_from_face(f, &body, body_bb.center(), body_bb.size(), &mut ids) {
                raw.push(h);
            } else if let Some(h) = countersink_from_cone(f, &body, body_bb.size(), &mut ids) {
                raw.push(h);
            }
        }
        let holes = merge_coaxial_holes(raw, &mut ids);
        let names: Vec<_> = holes.iter().map(|h| h.name.clone()).collect();
        assert_eq!(holes.len(), 1, "{names:?}");
        let h = &holes[0];
        assert!(!h.name.contains("Senkung") && h.name.contains("Spitze 118°"), "{}", h.name);
        assert_eq!(h.hole_kind, HoleKind::Blind, "{}", h.name);
        assert!((h.dimensions.primary - 10.0).abs() < 1e-9 && (h.dimensions.depth - depth).abs() < 1e-9);
        assert_eq!(h.hole_steps.len(), 1, "{:?}", h.hole_steps);
        assert!(h.orientation.z > 0.999, "{:?}", h.orientation);
        for id in [3, 4, 5, 6] {
            assert!(h.face_ids.contains(&FaceId(id)), "F{id} not owned: {:?}", h.face_ids);
        }
        // One half shell alone is a partial arc (a slot end), not a bore.
        let lone = CadBody { faces: body.faces.iter().filter(|f| f.id != FaceId(4)).cloned().collect(), ..body };
        assert!(hole_from_face(&lone.faces[2], &lone, body_bb.center(), body_bb.size(), &mut ids).is_none());
    }

    #[test]
    fn cone_without_analytical_params_refuses_aabb() {
        use crate::cad::geometry::CadSurfaceKind;
        use crate::geometry::bounding_box::Aabb;
        use crate::scene::object_id::{BodyId, FaceId};

        let body_bb = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(100.0, 80.0, 25.0),
        };
        let face_bb = Aabb {
            min: dvec3(40.0, 35.0, 20.0),
            max: dvec3(54.0, 49.0, 25.0),
        };
        let face = CadFace {
            id: FaceId(7),
            body_id: BodyId(1),
            local_index: 0,
            mesh_id: None,
            bounding_box: Some(face_bb),
            center: face_bb.center(),
            normal: dvec3(0.0, 0.0, 1.0),
            area: 80.0,
            edge_ids: Vec::new(),
            triangle_count: 0,
            surface_kind: CadSurfaceKind::Cone,
            plane_origin: None,
            cylinder_radius: None,
            cylinder_axis: None,
            cylinder_depth: None,
            cone_semi_angle: None,
            cone_ref_radius: None,
            cone_axis: None,
            cone_apex: None,
            cone_location: None,
            cone_depth: None,
            cone_r_min: None,
            cone_r_max: None,
            cylinder_convex: None,
        };
        let body = CadBody {
            id: BodyId(1),
            name: "synth".into(),
            assembly_id: None,
            shape_kind: CadShapeKind::Solid,
            faces: vec![face.clone()],
            edges: Vec::new(),
            vertices: Vec::new(),
            mesh_id: None,
            bounding_box: Some(body_bb),
            triangle_count: 0,
            vertex_count: 0,
            surface_area: 0.0,
            volume: None,
            occt_shape: OcctShapeHandle::from_shape(&Shape::box_with_dimensions(1.0, 1.0, 1.0))
                .unwrap(),
            relief: None,
        };
        let mut ids = IdGenerator::new();
        assert!(
            countersink_from_cone(&face, &body, body_bb.size(), &mut ids).is_none(),
            "must not invent Ø/depth from AABB"
        );
    }
}

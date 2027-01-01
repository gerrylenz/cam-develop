//! Pocket recognition (Phase 49 / Prompt 8 §6.1).
//!
//! - Closed pockets: recessed planar floors, laterally inset.
//! - Open / through pockets: large top opening + inner vertical walls (no floor).

use super::own_axes::OwnAxes;
use crate::cad::geometry::{CadBody, CadDocument, CadFace};
use crate::cad::surface_query::classify_document_surfaces;
use crate::cad::topology_query::face_wire_polylines;
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::feature_recognition::graph::FaceGraph;
use crate::cam::feature_recognition::wire_poly::{
    DEFAULT_CHORD_TOL_MM, fit_circle_polyline, plane_extents_and_perimeter,
};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{FeatureId, IdGenerator};
use glam::DVec3;

/// Emit pocket features for recessed floors and open through-pockets.
pub fn recognize_pockets(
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
        let body_size = body_bb.size();
        // The spindle is world +Z (fixed, accepted 2026-12-03): pockets are
        // worked from above. (The thinnest body extent flipped between axes
        // on cube-like parts — tasche.step 50 × 100 × 50.)
        let _ = body_size;
        let up = DVec3::Z;
        let graph = graphs.get(bi);
        let before = features.len();
        for face in &body.faces {
            // A face looking down is a floor only with an inverted normal;
            // walls hanging below it make it a ceiling (a cavity open
            // downward — machined in the other pose, „Seite auf Tisch“).
            // Joined to them by a rounding, only the bores going up from it
            // are next to it: the part right over it tells (2026-12-28).
            if face.surface_kind.is_planar()
                && face.normal.normalize_or_zero().dot(up) <= -0.98
                && (graph.and_then(|g| super::graph::walls_rise_above(face, body, g)) == Some(false) || super::graph::is_ceiling(face, body) == Some(true))
            {
                continue;
            }
            // A face the part covers from above is the wall of a cavity open
            // to the side, not a floor seen from the spindle (2026-12-23).
            if super::graph::covered_from_above(face, body) {
                continue;
            }
            if let Some(mut feat) = pocket_from_face(face, body, body_bb, up, ids) {
                let floor_n = feat.orientation.normalize_or_zero();
                if let Some(g) = graph {
                    // Attach concave wall neighbors — but leave island boss cylinders
                    // for boss recognition (priority would otherwise swallow them).
                    for n in g.concave_neighbors(face.id) {
                        if feat.face_ids.contains(&n) {
                            continue;
                        }
                        if let Some(nf) = body.faces.iter().find(|f| f.id == n) {
                            if is_island_boss_cylinder(nf, body, floor_n) {
                                if !feat.island_face_ids.contains(&n) {
                                    feat.island_face_ids.push(n);
                                }
                                continue;
                            }
                        }
                        feat.face_ids.push(n);
                    }
                }
                // Draft / tapered walls: planar faces with mild tilt vs approach.
                let faces_before = feat.face_ids.len();
                attach_draft_walls(&mut feat, face, body, floor_n);
                if feat.face_ids.len() > faces_before {
                    feat.has_draft_walls = true;
                }
                // Island hint: planar faces above floor with smaller area (boss tops).
                if let Some(bb) = feat.bounds {
                    for other in &body.faces {
                        if other.id == face.id {
                            continue;
                        }
                        if let Some(obb) = other.bounding_box {
                            let inside = obb.min.x >= bb.min.x - 0.5
                                && obb.max.x <= bb.max.x + 0.5
                                && obb.min.y >= bb.min.y - 0.5
                                && obb.max.y <= bb.max.y + 0.5;
                            if !inside {
                                continue;
                            }
                        } else {
                            continue;
                        }
                        if other.surface_kind.is_planar() {
                            if other.area >= face.area * 0.95 {
                                continue;
                            }
                            if other.normal.normalize_or_zero().dot(floor_n) < 0.9 {
                                continue;
                            }
                            if !feat.island_face_ids.contains(&other.id) {
                                feat.island_face_ids.push(other.id);
                            }
                        } else if is_island_boss_cylinder(other, body, floor_n) {
                            if !feat.island_face_ids.contains(&other.id) {
                                feat.island_face_ids.push(other.id);
                            }
                        }
                    }
                }
                features.push(feat);
            }
        }
        for face in &body.faces {
            if let Some(feat) = circular_pocket_from_cylinder(face, body, up, ids) {
                // Skip if a pocket already owns this region (same center).
                let dup = features.iter().any(|p| {
                    (p.position - feat.position).length() < feat.dimensions.primary * 0.35
                });
                if !dup {
                    features.push(feat);
                }
            }
        }
        features.extend(super::through_openings::through_openings(body, body_bb, up, ids));
        // Through / open pocket when no closed floor was found on this body.
        if features.len() == before {
            if let Some(feat) = through_pocket_from_body(body, body_bb, up, ids) {
                features.push(feat);
            }
        }
    }
    Ok(features)
}

#[cfg(test)]
fn approach_axis(body_size: DVec3) -> DVec3 {
    // Prefer the thinnest body extent as milling approach (typical plate).
    if body_size.z <= body_size.x && body_size.z <= body_size.y {
        DVec3::Z
    } else if body_size.y <= body_size.x {
        DVec3::Y
    } else {
        DVec3::X
    }
}

/// Attach planar draft walls (≈5°–33° from vertical) that laterally overlap the pocket.
fn attach_draft_walls(feat: &mut CamFeature, floor: &CadFace, body: &CadBody, up: DVec3) {
    let Some(bb) = feat.bounds else {
        return;
    };
    let floor_h = floor.center.dot(up);
    let a = up.abs();
    for other in &body.faces {
        if other.id == floor.id || feat.face_ids.contains(&other.id) {
            continue;
        }
        if !other.surface_kind.is_planar() {
            continue;
        }
        let n = other.normal.normalize_or_zero();
        let nd = n.dot(up).abs();
        // Vertical walls ≈0; floors ≈1. Draft band between.
        if nd < 0.05 || nd > 0.55 {
            continue;
        }
        let Some(obb) = other.bounding_box else {
            continue;
        };
        // Must sit at/above the floor plane.
        if other.center.dot(up) < floor_h - 0.75 {
            continue;
        }
        // Lateral overlap with pocket footprint (with slack for taper).
        let slack = 1.5;
        let overlaps = if a.z >= a.x && a.z >= a.y {
            obb.max.x >= bb.min.x - slack
                && obb.min.x <= bb.max.x + slack
                && obb.max.y >= bb.min.y - slack
                && obb.min.y <= bb.max.y + slack
        } else if a.y >= a.x {
            obb.max.x >= bb.min.x - slack
                && obb.min.x <= bb.max.x + slack
                && obb.max.z >= bb.min.z - slack
                && obb.min.z <= bb.max.z + slack
        } else {
            obb.max.y >= bb.min.y - slack
                && obb.min.y <= bb.max.y + slack
                && obb.max.z >= bb.min.z - slack
                && obb.min.z <= bb.max.z + slack
        };
        if !overlaps {
            continue;
        }
        // Skip large outer body faces.
        if other.area > floor.area * 2.5 && floor.area > 1.0 {
            continue;
        }
        feat.face_ids.push(other.id);
    }
}

/// Full cylindrical island boss inside a pocket (not a pocket wall).
fn is_island_boss_cylinder(face: &CadFace, body: &CadBody, up: DVec3) -> bool {
    if !face.surface_kind.is_cylinder() {
        return false;
    }
    let Some(r) = face.cylinder_radius.filter(|r| *r > 1e-9) else {
        return false;
    };
    let Some(depth) = face.cylinder_depth.filter(|d| *d > 1e-9) else {
        return false;
    };
    let full = 2.0 * std::f64::consts::PI * r * depth;
    // Partial walls are well below a full boss sleeve; keep a soft floor.
    if face.area < full * 0.55 {
        return false;
    }
    let axis = face
        .cylinder_axis
        .map(|a| a.normalize_or_zero())
        .unwrap_or(up);
    if axis.dot(up).abs() < 0.85 {
        return false;
    }
    let disk = std::f64::consts::PI * r * r;
    let Some(cyl_bb) = face.bounding_box else {
        return false;
    };
    let hi = project_max(cyl_bb, up);
    // Phase 9.1: tilted boss AABBs overestimate support along the floor normal —
    // allow a larger height window so the planar island top still matches.
    let eps = (depth * 0.45).max(1.0);
    body.faces.iter().any(|f| {
        if !f.surface_kind.is_planar() {
            return false;
        }
        if f.area < disk * 0.7 || f.area > disk * 1.4 {
            return false;
        }
        if f.normal.normalize_or_zero().dot(up) <= 0.9 {
            return false;
        }
        // Top near the cylinder high end, or centre lies on the boss axis.
        let on_height = (f.center.dot(up) - hi).abs() <= eps;
        let to = f.center - face.center;
        let radial = (to - axis * to.dot(axis)).length();
        let on_axis = radial <= (r * 0.45).max(0.6);
        on_height || on_axis
    })
}

fn pocket_from_face(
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
    // Phase 9 / 9.1: pocket floor normals face the cavity (toward free space).
    // Allow up to ~60° from the body thin-axis (cos 60° = 0.5).
    // Only flip nearly exact anti-alignment (classic OCCT inverted horizontal
    // floors). Do **not** flip tilted roof/ledge faces of a breakthrough — those
    // become false floors with truncated wires (Phase 9.1 F11 vs F13).
    const MIN_FLOOR_ALIGN: f64 = 0.50;
    const INVERT_FLIP_ALIGN: f64 = 0.98;
    let align_body = n.dot(up);
    let approach = if align_body >= MIN_FLOOR_ALIGN {
        n
    } else if align_body <= -INVERT_FLIP_ALIGN {
        -n
    } else {
        return None;
    };
    let align_abs = align_body.abs();

    let body_lo = project_min(body_bb, approach);
    let body_hi = project_max(body_bb, approach);
    let face_h = face.center.dot(approach);
    let span = body_hi - body_lo;
    if span < 1e-6 {
        return None;
    }
    // Not the outer top or outer bottom of the solid (along the floor normal).
    let eps = (span * 0.02).max(0.25);
    if (face_h - body_hi).abs() < eps || (face_h - body_lo).abs() < eps {
        return None;
    }
    // Prefer exact B-Rep area (AABB overestimates faces with holes).
    let area = if face.area > 1.0 { face.area } else { 0.0 };
    if area < 20.0 && face.area <= 1.0 {
        return None;
    }
    // Wire geometry first (Phase 7.1) — AABB only for spatial prefilter above.
    let (outer, inners) = face_wire_polylines(body, face.local_index, DEFAULT_CHORD_TOL_MM)
        .unwrap_or((Vec::new(), Vec::new()));
    // Near-horizontal: AABB lateral inset. Inclined: require a real closed wire
    // (no AABB stand-in for a tilted recess).
    let near_horizontal = align_abs >= 0.92;
    if near_horizontal {
        if !laterally_pocket_ok(bb, body_bb, up, 0.4) {
            return None;
        }
    } else if outer.len() < 3 {
        return None;
    }
    let (mut length, mut width, dims_from_wire) =
        if let Some((a, b, _)) = plane_extents_and_perimeter(&outer, approach) {
            let (l, w) = if a >= b { (a, b) } else { (b, a) };
            (l, w, true)
        } else if let Some((_c, r)) = fit_circle_polyline(&outer, 0.03) {
            (2.0 * r, 2.0 * r, true)
        } else if near_horizontal {
            // No reliable wire dims — keep AABB extents only for recognition filters,
            // but mark the emitted feature uncertain (no silent trust of AABB as contour).
            let (l, w) = lateral_extents(bb, up);
            (l, w, false)
        } else {
            return None;
        };
    if length < width {
        std::mem::swap(&mut length, &mut width);
    }
    if length < 1.0 || width < 1.0 {
        return None;
    }
    let area = if face.area > 1.0 {
        face.area
    } else {
        length * width * 0.5
    };
    if area < 20.0 {
        return None;
    }
    let footprint = lateral_area(body_bb, up);
    let local_depth = local_pocket_depth(face, body, approach);
    let rising = local_depth >= 0.8;
    if !near_horizontal {
        // Inclined outer free faces (e.g. Phase-8 tilt plates) have rising stock
        // walls and a closed wire, but they are the large free surface — not a
        // recess. Reject anything that covers most of the body footprint, and
        // require wall-measured depth (AABB support along a tilt overestimates).
        if !rising || outer.len() < 3 {
            return None;
        }
        if footprint > 1e-6 && area >= footprint * 0.45 {
            return None;
        }
        if local_depth < 1.0 {
            return None;
        }
    }
    // Small closed pockets (e.g. D-pocket on a larger floor) are << body footprint
    // but have rising walls; hole caps do not.
    if footprint > 1e-6 && area < footprint * 0.08 && !rising {
        return None;
    }
    // Very thin rings: area << bounding rectangle.
    let rect = length * width;
    if rect > 1e-6 && area / rect < 0.25 {
        return None;
    }
    // Planes belonging to holes (entrance, counterbore floor, boss top).
    if face_belongs_to_hole(face, body, approach) {
        return None;
    }
    // Elongated channel with end radii → Nut, not Tasche.
    let aspect = length.max(width) / length.min(width).max(1e-9);
    if aspect >= 2.5 && has_partial_end_cylinders(face, body, approach, length.min(width)) {
        return None;
    }
    // Prefer wall-bounded depth (nested pocket) over full stock height.
    // For inclined floors the AABB support along the normal is unreliable —
    // depth must come from rising walls.
    let stock_depth = body_hi - face_h;
    if near_horizontal && stock_depth < eps {
        return None;
    }
    let depth = if !near_horizontal {
        local_depth
    } else if rising && local_depth < stock_depth * 0.85 {
        local_depth
    } else {
        stock_depth
    };
    if depth < eps {
        return None;
    }

    let confidence = if dims_from_wire {
        pocket_confidence(depth, length, width, area, rect)
    } else {
        pocket_confidence(depth, length, width, area, rect) * 0.55
    };
    let id = FeatureId(ids.next());
    let name = t!(
        "recognition.pocket",
        length = format!("{length:.1}"),
        width = format!("{width:.1}"),
        depth = format!("{depth:.1}"),
        face = face.id.0
    );
    let mut feat = CamFeature::pocket(
        id,
        name,
        body.id,
        face.id,
        face.center,
        approach, // Feature CutFrame +Z = floor normal (Phase 9)
        length,
        width,
        depth,
        Some(bb),
        confidence,
    );
    if outer.len() >= 3 {
        feat.boundary_polyline = outer;
        feat.inner_boundary_polylines = inners;
    }
    if dims_from_wire && feat.boundary_polyline.len() >= 3 {
        feat.note_imported_dimensions(crate::cam::feature::DimensionOrigin::Wire);
    } else {
        feat.geometry_uncertain = true;
        feat.note_imported_dimensions(crate::cam::feature::DimensionOrigin::AabbEstimate);
    }
    Some(feat)
}

fn has_partial_end_cylinders(floor: &CadFace, body: &CadBody, up: DVec3, slot_width: f64) -> bool {
    let mut n = 0usize;
    for f in &body.faces {
        if !f.surface_kind.is_cylinder() {
            continue;
        }
        let Some(r) = f.cylinder_radius.filter(|r| *r > 1e-9) else {
            continue;
        };
        if r < slot_width * 0.35 || r > slot_width * 2.2 {
            continue;
        }
        let depth = f.cylinder_depth.unwrap_or(0.0);
        if depth < 1e-9 {
            continue;
        }
        let full = 2.0 * std::f64::consts::PI * r * depth;
        if f.area >= full * 0.65 {
            continue;
        }
        let to = f.center - floor.center;
        let axial = to.dot(up);
        let radial = (to - up * axial).length();
        if radial < (slot_width * 1.6).max(8.0) {
            n += 1;
        }
    }
    n >= 1
}

/// Circular pocket: full cylinder + floor disk ≈ πr², shallow vs diameter.
fn circular_pocket_from_cylinder(
    face: &CadFace,
    body: &CadBody,
    up: DVec3,
    ids: &mut IdGenerator,
) -> Option<CamFeature> {
    if !face.surface_kind.is_cylinder() {
        return None;
    }
    let r = face.cylinder_radius.filter(|r| *r > 1e-9)?;
    let axis = face
        .cylinder_axis
        .map(|a| a.normalize_or_zero())
        .unwrap_or(up);
    if axis.dot(up).abs() < 0.9 {
        return None;
    }
    let depth = face.cylinder_depth.filter(|d| *d > 0.5)?;
    let diameter = r * 2.0;
    if depth / diameter > 0.55 {
        return None;
    }
    let full_lat = 2.0 * std::f64::consts::PI * r * depth;
    if face.area < full_lat * 0.75 {
        return None;
    }
    let disk = std::f64::consts::PI * r * r;
    let Some(cyl_bb) = face.bounding_box else {
        return None;
    };
    // The floor lies at the low end along `up` and faces up into the cavity.
    // (Measured along the CAD axis its sign decided which end was "low": the
    // end disk of a solid cylinder, facing out of the material, read as a
    // floor once the part lay upside down.)
    let up_n = up.normalize_or_zero();
    let lo = project_min(cyl_bb, up_n);
    let eps = (depth * 0.12).max(0.4);
    let mut floor_id = face.id;
    let mut floor_center = face.center;
    let mut found = false;
    for f in &body.faces {
        if !f.surface_kind.is_planar() {
            continue;
        }
        if f.area < disk * 0.85 || f.area > disk * 1.2 {
            continue;
        }
        if f.normal.normalize_or_zero().dot(up_n) < 0.9 {
            continue;
        }
        if (f.center.dot(up_n) - lo).abs() > eps {
            continue;
        }
        let to = f.center - face.center;
        if (to - axis * to.dot(axis)).length() > r * 0.4 {
            continue;
        }
        floor_id = f.id;
        floor_center = f.center;
        found = true;
        break;
    }
    if !found {
        return None;
    }
    let id = FeatureId(ids.next());
    let name = t!("recognition.round_pocket", d = format!("{diameter:.1}"), depth = format!("{depth:.1}"));
    let mut feat = CamFeature::pocket(
        id,
        name,
        body.id,
        floor_id,
        floor_center,
        up,
        diameter,
        diameter,
        depth,
        face.bounding_box,
        0.86,
    );
    // Circular pocket Ø is analytical (cylinder) — attach floor wire when present.
    if let Some(floor) = body.faces.iter().find(|f| f.id == floor_id) {
        if let Ok((outer, inners)) =
            face_wire_polylines(body, floor.local_index, DEFAULT_CHORD_TOL_MM)
        {
            if outer.len() >= 3 {
                feat.boundary_polyline = outer;
                feat.inner_boundary_polylines = inners;
            }
        }
    }
    if feat.boundary_polyline.len() >= 3 {
        feat.note_imported_dimensions(crate::cam::feature::DimensionOrigin::Wire);
    } else {
        feat.geometry_uncertain = true;
        feat.note_imported_dimensions(crate::cam::feature::DimensionOrigin::Analytical);
    }
    Some(feat)
}

/// Depth from floor up to surrounding vertical walls / partial cylinders.
///
/// Phase 9.1: only walls that stay laterally on the floor footprint (expanded)
/// contribute. Outer stock walls that merely overlap in projection used to
/// inflate depth (e.g. 22 mm plate side vs 12 mm pocket wall).
fn local_pocket_depth(floor: &CadFace, body: &CadBody, up: DVec3) -> f64 {
    let floor_h = floor.center.dot(up);
    let Some(floor_bb) = floor.bounding_box else {
        return 0.0;
    };
    let mut best = 0.0_f64;
    for f in &body.faces {
        let Some(wbb) = f.bounding_box else {
            continue;
        };
        if !aabb_overlaps_xy(floor_bb, wbb, up) {
            continue;
        }
        // Wall must share a real lateral footprint with the floor. Containment is
        // too strict for breakthrough pockets (side wall AABB sticks out past the
        // floor). Outer plate walls only graze the floor projection — reject those
        // via a minimum overlap fraction of the wall's own lateral span.
        if !aabb_lateral_overlap_with_floor(floor_bb, wbb, up, 0.35) {
            continue;
        }
        let wlo = project_min(wbb, up);
        let whi = project_max(wbb, up);
        // Exactly 1.5 mm counts as a wall on every system: the last digit of
        // the sizes is not the same everywhere.
        if wlo > floor_h + 1.0 || whi < floor_h + 1.5 - 1e-6 {
            continue;
        }
        let vertical = if f.surface_kind.is_cylinder() {
            true
        } else if f.surface_kind.is_planar() {
            f.normal.normalize_or_zero().dot(up).abs() < 0.35
        } else {
            false
        };
        if !vertical {
            continue;
        }
        if let Some(d) = f.cylinder_depth.filter(|d| *d > 0.5) {
            best = best.max(d);
        }
        // Axis-aligned pocket walls under a tilted approach have AABBs that
        // straddle the floor plane and inflate `whi - floor_h` (e.g. 21 mm vs
        // true 12 mm). Skip planar walls whose support extends clearly below
        // the floor — their height along the feature normal is not trustworthy.
        if f.surface_kind.is_planar() && wlo < floor_h - 0.75 {
            continue;
        }
        best = best.max(whi - floor_h);
    }
    best
}

/// True when `wall` and `floor` share ≥ `min_frac` of the wall's lateral span.
fn aabb_lateral_overlap_with_floor(floor: Aabb, wall: Aabb, up: DVec3, min_frac: f64) -> bool {
    let u = up.abs();
    // Expand the floor slightly so walls that share an edge still overlap
    // (AABB faces are coplanar with the floor rim and otherwise have zero area).
    let m = 2.0;
    let (fa0, fa1, fb0, fb1, wa0, wa1, wb0, wb1) = if u.z >= u.x && u.z >= u.y {
        (
            floor.min.x - m,
            floor.max.x + m,
            floor.min.y - m,
            floor.max.y + m,
            wall.min.x,
            wall.max.x,
            wall.min.y,
            wall.max.y,
        )
    } else if u.y >= u.x {
        (
            floor.min.x - m,
            floor.max.x + m,
            floor.min.z - m,
            floor.max.z + m,
            wall.min.x,
            wall.max.x,
            wall.min.z,
            wall.max.z,
        )
    } else {
        (
            floor.min.y - m,
            floor.max.y + m,
            floor.min.z - m,
            floor.max.z + m,
            wall.min.y,
            wall.max.y,
            wall.min.z,
            wall.max.z,
        )
    };
    let ox0 = fa0.max(wa0);
    let ox1 = fa1.min(wa1);
    let oy0 = fb0.max(wb0);
    let oy1 = fb1.min(wb1);
    let wall_ax = (wa1 - wa0).max(0.0);
    let wall_ay = (wb1 - wb0).max(0.0);
    let wall_area = wall_ax * wall_ay;
    // Planar pocket walls are zero-thickness: their lateral AABB collapses to a
    // line (area ≈ 0). Rejecting those made local_pocket_depth return 0 for every
    // horizontal pocket (Phase 9.1 regression on multi_orient). Accept a
    // degenerate wall when its centre lies in the expanded floor and its long
    // edge is not a full plate side (those inflate depth on inclined pockets).
    if wall_area < 1e-9 {
        let long = wall_ax.max(wall_ay);
        if long < 1.0 {
            return false;
        }
        let cx = 0.5 * (wa0 + wa1);
        let cy = 0.5 * (wb0 + wb1);
        if !(cx >= fa0 && cx <= fa1 && cy >= fb0 && cy <= fb1) {
            return false;
        }
        let floor_long = (fa1 - fa0).max(fb1 - fb0);
        return long <= floor_long * 1.15 + 4.0;
    }
    if ox1 <= ox0 || oy1 <= oy0 {
        return false;
    }
    let overlap = (ox1 - ox0) * (oy1 - oy0);
    overlap / wall_area >= min_frac
}

pub(super) fn aabb_overlaps_xy(a: Aabb, b: Aabb, up: DVec3) -> bool {
    let u = up.abs();
    if u.z >= u.x && u.z >= u.y {
        a.min.x <= b.max.x && a.max.x >= b.min.x && a.min.y <= b.max.y && a.max.y >= b.min.y
    } else if u.y >= u.x {
        a.min.x <= b.max.x && a.max.x >= b.min.x && a.min.z <= b.max.z && a.max.z >= b.min.z
    } else {
        a.min.y <= b.max.y && a.max.y >= b.min.y && a.min.z <= b.max.z && a.max.z >= b.min.z
    }
}

/// True when a planar face is a hole entrance, counterbore step, or boss top.
fn face_belongs_to_hole(face: &CadFace, body: &CadBody, up: DVec3) -> bool {
    let Some(bb) = face.bounding_box else {
        return false;
    };
    let (l, w) = lateral_extents(bb, up);
    let face_r = 0.5 * l.max(w);
    for cyl in body.faces.iter().filter(|f| f.surface_kind.is_cylinder()) {
        let Some(r) = cyl.cylinder_radius.filter(|r| *r > 1e-9) else {
            continue;
        };
        let axis = cyl
            .cylinder_axis
            .map(|a| a.normalize_or_zero())
            .unwrap_or(up);
        if axis.length_squared() < 1e-12 {
            continue;
        }
        let to = face.center - cyl.center;
        let radial = (to - axis * to.dot(axis)).length();
        // Face center on / near the cylinder axis.
        if radial > (r * 0.45).max(0.6) {
            continue;
        }
        // Lateral size in the ballpark of the hole diameter.
        if face_r <= r * 2.6 && face_r >= r * 0.35 {
            return true;
        }
    }
    false
}

/// Open pocket: top face area ≪ footprint, cavity from inner vertical walls.
fn through_pocket_from_body(
    body: &CadBody,
    body_bb: Aabb,
    up: DVec3,
    ids: &mut IdGenerator,
) -> Option<CamFeature> {
    // Measured as the body lies itself: turned on the table, its box is no
    // footprint, an outer wall not flush with it and the cavity not as large
    // as the box round it.
    let own = OwnAxes::of(body, up)?;
    let own_bb = if own.along_the_table() { body_bb } else { own.body_box(body)? };
    let footprint = lateral_area(own_bb, up);
    if footprint < 50.0 {
        return None;
    }
    let body_hi = project_max(body_bb, up);
    let body_lo = project_min(body_bb, up);
    let span = body_hi - body_lo;
    if span < 1.0 {
        return None;
    }
    let eps = (span * 0.02).max(0.3);
    let mut top_area = 0.0;
    for face in &body.faces {
        if !face.surface_kind.is_planar() {
            continue;
        }
        let n = face.normal.normalize_or_zero();
        if n.dot(up) < 0.9 {
            continue;
        }
        if (face.center.dot(up) - body_hi).abs() > eps {
            continue;
        }
        // Prefer exact B-Rep area: rim faces have full-stock AABBs (hole not in AABB).
        if face.area > 1.0 {
            top_area += face.area;
        } else if let Some(bb) = face.bounding_box {
            let (l, w) = lateral_extents(bb, up);
            top_area += l * w * 0.5;
        }
    }
    // Near-solid top → not an open pocket (closed floors handled elsewhere).
    // Rim frames around a cavity are often 10–40% of the footprint.
    if top_area >= footprint * 0.85 {
        return None;
    }
    // Need a meaningful opening (not just a tiny hole).
    if footprint - top_area < footprint * 0.12 {
        return None;
    }

    // Prefer wall *centers* to build the cavity (face AABBs of thin walls are fragile).
    let mut xs = Vec::new();
    let mut ys = Vec::new();
    let mut zs = Vec::new();
    let mut walls = 0usize;
    let mut seed_face = None;
    for face in &body.faces {
        if !face.surface_kind.is_planar() {
            continue;
        }
        let n = face.normal.normalize_or_zero();
        if n.dot(up).abs() > 0.35 {
            continue;
        }
        let Some(bb) = own.face_box(face) else {
            continue;
        };
        if is_outer_vertical_wall(bb, own_bb, own.straightened(n)) {
            continue;
        }
        let c = if own.along_the_table() { face.center } else { bb.center() };
        // Expand a thin slab around the wall center in-plane.
        let half = bb.size() * 0.5;
        xs.push(c.x - half.x.max(0.05));
        xs.push(c.x + half.x.max(0.05));
        ys.push(c.y - half.y.max(0.05));
        ys.push(c.y + half.y.max(0.05));
        zs.push(c.z - half.z.max(0.05));
        zs.push(c.z + half.z.max(0.05));
        walls += 1;
        if seed_face.is_none() {
            seed_face = Some(face.id);
        }
    }
    if walls < 3 || seed_face.is_none() {
        return None;
    }
    let cav = Aabb {
        min: DVec3::new(
            xs.iter().cloned().fold(f64::INFINITY, f64::min),
            ys.iter().cloned().fold(f64::INFINITY, f64::min),
            zs.iter().cloned().fold(f64::INFINITY, f64::min),
        ),
        max: DVec3::new(
            xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
            ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
            zs.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
        ),
    };
    let (length, width) = lateral_extents(cav, up);
    if length < 2.0 || width < 2.0 || length * width < footprint * 0.08 {
        return None;
    }
    let depth = span;
    let center = own.in_place(cav.center());
    // An opening is air: material at the box's centre just below the top or
    // half way down means the walls belong to other features (an upright
    // part seen from above — NIST STC 10), not to one open cavity.
    if centre_is_material(body, center, up, body_hi, body_lo) {
        return None;
    }
    let face_id = seed_face.unwrap();
    let confidence = 0.72;
    // With an outline from the edges of the part it can be planned; without
    // one it is shown only.
    let proven = super::through_openings::open_notch(body, &own, own_bb, up);
    let (length, width) = proven.as_ref().map_or((length, width), |o| (o.length, o.width));
    let id = FeatureId(ids.next());
    let name = t!(
        "recognition.open_pocket",
        length = format!("{length:.1}"),
        width = format!("{width:.1}"),
        depth = format!("{depth:.1}")
    );
    let Some(o) = proven else {
        let bounds = Some(own.box_in_place(cav));
        return Some(CamFeature::pocket(id, name, body.id, face_id, center, up, length, width, depth, bounds, confidence));
    };
    let (lo, hi) = o.outline.iter().flat_map(|p| [*p, *p + up * depth]).fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, b), p| (a.min(p), b.max(p)));
    let bounds = Some(Aabb { min: lo, max: hi });
    let mut feat = CamFeature::pocket(id, name, body.id, o.walls[0].id, o.centre, up, length, width, depth, bounds, 0.9);
    feat.face_ids = o.walls.iter().map(|f| f.id).collect();
    feat.boundary_polyline = o.outline;
    feat.note_imported_dimensions(crate::cam::feature::DimensionOrigin::Wire);
    Some(feat)
}

/// The column through `centre` along `up` holds material just below the top
/// or half way down (OCCT point classification; unknown counts as air).
fn centre_is_material(body: &CadBody, centre: DVec3, up: DVec3, hi: f64, lo: f64) -> bool {
    use crate::cad::occt_cyl::{BrepPointClass, classify_brep_points};
    let Ok(dir) = tempfile::tempdir() else {
        return false;
    };
    let path = dir.path().join("body.brep");
    if std::fs::write(&path, body.occt_shape.brep_bytes()).is_err() {
        return false;
    }
    let at = |h: f64| centre + up * (h - centre.dot(up));
    let pts = [at(hi - 1.0_f64.min((hi - lo) * 0.1)), at((hi + lo) * 0.5)];
    classify_brep_points(&path, &pts, 1e-7).iter().any(|c| *c == BrepPointClass::Inside)
}

pub(super) fn lateral_area(bb: Aabb, up: DVec3) -> f64 {
    let (l, w) = lateral_extents(bb, up);
    l * w
}

fn is_outer_vertical_wall(face_bb: Aabb, body_bb: Aabb, normal: DVec3) -> bool {
    let eps = 0.4;
    let n = normal.normalize_or_zero();
    if n.x > 0.85 {
        (face_bb.max.x - body_bb.max.x).abs() < eps
    } else if n.x < -0.85 {
        (face_bb.min.x - body_bb.min.x).abs() < eps
    } else if n.y > 0.85 {
        (face_bb.max.y - body_bb.max.y).abs() < eps
    } else if n.y < -0.85 {
        (face_bb.min.y - body_bb.min.y).abs() < eps
    } else if n.z > 0.85 {
        (face_bb.max.z - body_bb.max.z).abs() < eps
    } else if n.z < -0.85 {
        (face_bb.min.z - body_bb.min.z).abs() < eps
    } else {
        false
    }
}

pub(super) fn project_min(bb: Aabb, axis: DVec3) -> f64 {
    let a = axis.normalize_or_zero();
    if a.length_squared() < 1e-12 {
        return bb.min.z;
    }
    // True support of the AABB along `axis` (works for tilted CutFrame normals).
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

pub(super) fn project_max(bb: Aabb, axis: DVec3) -> f64 {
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

/// Closed pocket (4 sides inset) or open-edge pocket (exactly one side flush).
fn laterally_pocket_ok(face_bb: Aabb, body_bb: Aabb, up: DVec3, margin: f64) -> bool {
    let inset = lateral_inset_flags(face_bb, body_bb, up, margin)
        .into_iter()
        .filter(|ok| *ok)
        .count();
    inset >= 3
}

fn lateral_inset_flags(face_bb: Aabb, body_bb: Aabb, up: DVec3, margin: f64) -> [bool; 4] {
    let a = up.abs();
    if a.z >= a.x && a.z >= a.y {
        [
            face_bb.min.x >= body_bb.min.x + margin,
            face_bb.max.x <= body_bb.max.x - margin,
            face_bb.min.y >= body_bb.min.y + margin,
            face_bb.max.y <= body_bb.max.y - margin,
        ]
    } else if a.y >= a.x {
        [
            face_bb.min.x >= body_bb.min.x + margin,
            face_bb.max.x <= body_bb.max.x - margin,
            face_bb.min.z >= body_bb.min.z + margin,
            face_bb.max.z <= body_bb.max.z - margin,
        ]
    } else {
        [
            face_bb.min.y >= body_bb.min.y + margin,
            face_bb.max.y <= body_bb.max.y - margin,
            face_bb.min.z >= body_bb.min.z + margin,
            face_bb.max.z <= body_bb.max.z - margin,
        ]
    }
}

pub(super) fn lateral_extents(bb: Aabb, up: DVec3) -> (f64, f64) {
    let s = bb.size();
    let a = up.abs();
    let (u, v) = if a.z >= a.x && a.z >= a.y {
        (s.x, s.y)
    } else if a.y >= a.x {
        (s.x, s.z)
    } else {
        (s.y, s.z)
    };
    (u.max(v), u.min(v))
}

fn pocket_confidence(depth: f64, length: f64, width: f64, area: f64, rect: f64) -> f64 {
    let fill = if rect > 1e-9 {
        (area / rect).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let aspect = if width > 1e-9 {
        (length / width).clamp(1.0, 10.0)
    } else {
        10.0
    };
    let aspect_score = if aspect <= 5.0 { 0.9 } else { 0.65 };
    let depth_score = if (0.5..=80.0).contains(&depth) {
        0.9
    } else {
        0.6
    };
    (0.45 + 0.25 * fill + 0.15 * aspect_score + 0.15 * depth_score).clamp(0.5, 0.93)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::geometry::{CadShapeKind, OcctShapeHandle};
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
    fn tasche2_pocket_hole_and_slot() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/tasche_2.step");
        assert!(path.exists(), "missing vendored STEP: {}", path.display());
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        use crate::cam::feature_recognition::recognize_features;
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut ids = IdGenerator::new();
        let report = recognize_features(&mut doc, &mut ids).unwrap();
        assert_eq!(
            report.pocket_count,
            2,
            "main pocket + D-pocket: {}",
            report.summary()
        );
        assert_eq!(
            report.hole_count,
            1,
            "boss / arcs must not be holes: {}",
            report.summary()
        );
        assert_eq!(
            report.slot_count,
            0,
            "D-pocket is not a slot: {}",
            report.summary()
        );
        // Solid zapfen Ø14 + hollow zapfen Ø17 (Ø11 bore) are both present.
        assert!(
            report.boss_count >= 1,
            "expected zapfen: {}",
            report.summary()
        );
        assert!(
            report.features.iter().any(|f| {
                f.kind == FeatureKind::Boss && (f.dimensions.primary - 14.1).abs() < 1.0
            }),
            "missing solid zapfen Ø14: {}",
            report.summary()
        );
        let hole = report
            .features
            .iter()
            .find(|f| f.kind == FeatureKind::Hole)
            .unwrap();
        assert!(
            (hole.dimensions.primary - 11.0).abs() < 0.05,
            "expected Ø11, got Ø{}",
            hole.dimensions.primary
        );
    }

    #[test]
    fn tasche1_one_pocket_one_hole_one_boss() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/tasche_1.step");
        assert!(path.exists(), "missing vendored STEP: {}", path.display());
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        use crate::cam::feature_recognition::recognize_features;
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut ids = IdGenerator::new();
        let report = recognize_features(&mut doc, &mut ids).unwrap();
        assert_eq!(
            report.pocket_count,
            1,
            "hole caps must not become pockets: {}",
            report.summary()
        );
        assert_eq!(
            report.hole_count,
            1,
            "cylindrical boss is not a hole: {}",
            report.summary()
        );
        assert_eq!(
            report.boss_count,
            1,
            "expected cylindrical boss: {}",
            report.summary()
        );
        let pocket = report
            .features
            .iter()
            .find(|f| f.kind == FeatureKind::Pocket)
            .unwrap();
        assert!(
            pocket.dimensions.primary > 40.0 && pocket.dimensions.secondary > 20.0,
            "main pocket too small: {}×{}",
            pocket.dimensions.primary,
            pocket.dimensions.secondary
        );
    }

    #[test]
    fn tasche_step_open_pocket_and_holes_first() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/tasche.step");
        assert!(path.exists(), "missing vendored STEP: {}", path.display());
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        use crate::cam::feature_recognition::recognize_features;
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let _ = classify_document_surfaces(&mut doc).unwrap();
        assert_eq!(doc.bodies.len(), 2, "tasche.step should have 2 solids");
        // Body 0 = open rectangular shell (through pocket). Body 1 = plate with holes.
        let body0 = &doc.bodies[0];
        let bb0 = body0.bounding_box.unwrap();
        let up0 = approach_axis(bb0.size());
        let mut ids = IdGenerator::new();
        let direct = through_pocket_from_body(body0, bb0, up0, &mut ids);
        assert!(
            direct.is_some(),
            "body0 should yield open pocket; faces={}",
            body0.faces.len()
        );
        let mut ids = IdGenerator::new();
        let report = recognize_features(&mut doc, &mut ids).unwrap();
        assert!(report.hole_count >= 1, "{}", report.summary());
        assert!(
            report.pocket_count >= 1,
            "expected open pocket on body0, {}",
            report.summary()
        );
        let first_kinds: Vec<_> = report.features.iter().take(4).map(|f| f.kind).collect();
        assert!(
            first_kinds
                .iter()
                .any(|k| *k == FeatureKind::Hole || *k == FeatureKind::Pocket),
            "expected hole/pocket first, got {first_kinds:?}"
        );
    }

    #[test]
    fn box_with_rectangular_pocket() {
        let stock = Shape::box_with_dimensions(40.0, 40.0, 20.0);
        // Pocket from top: 20×20×10 floor at z=10, open to +Z.
        let cutter = Shape::box_from_corners(dvec3(10.0, 10.0, 10.0), dvec3(30.0, 30.0, 25.0));
        let part = stock.subtract(&cutter);
        let shape = &part.shape;
        let body = body_from_shape(shape, "pocket_plate");
        let handle = body.occt_shape.clone();
        let bb = body.bounding_box;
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
        let mut ids = IdGenerator::new();
        let graphs: Vec<_> = doc
            .bodies
            .iter()
            .map(crate::cam::feature_recognition::graph::build_face_graph)
            .collect();
        let pockets = recognize_pockets(&mut doc, &mut ids, &graphs).expect("pockets");
        assert!(
            !pockets.is_empty(),
            "expected pocket; planar={}",
            doc.bodies[0]
                .faces
                .iter()
                .filter(|f| f.surface_kind.is_planar())
                .count()
        );
        let p = pockets
            .iter()
            .max_by(|a, b| a.dimensions.depth.partial_cmp(&b.dimensions.depth).unwrap())
            .unwrap();
        assert_eq!(p.kind, FeatureKind::Pocket);
        assert!(
            (p.dimensions.depth - 10.0).abs() < 0.5,
            "depth={}",
            p.dimensions.depth
        );
        assert!(
            (p.dimensions.primary - 20.0).abs() < 1.5,
            "len={}",
            p.dimensions.primary
        );
        assert!(
            (p.dimensions.secondary - 20.0).abs() < 1.5,
            "wid={}",
            p.dimensions.secondary
        );
    }

    #[test]
    fn plain_box_has_no_pocket() {
        let shape = Shape::box_with_dimensions(40.0, 40.0, 20.0);
        let mut body = body_from_shape(&shape, "box");
        classify_body_surfaces(&mut body).unwrap();
        let handle = body.occt_shape.clone();
        let bb = body.bounding_box;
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
        let mut ids = IdGenerator::new();
        let graphs: Vec<_> = doc
            .bodies
            .iter()
            .map(crate::cam::feature_recognition::graph::build_face_graph)
            .collect();
        let pockets = recognize_pockets(&mut doc, &mut ids, &graphs).unwrap();
        assert!(pockets.is_empty(), "got {}", pockets.len());
    }
}

/// Tolerance of the bore circle for an outline point [mm].
const HOLE_NOTCH_TOL_MM: f64 = 0.05;

/// Axial extent (lo, hi) of a feature's bounds along `axis`.
fn axial_extent(f: &CamFeature, axis: DVec3) -> Option<(f64, f64)> {
    f.bounds.map(|b| (project_min(b, axis), project_max(b, axis)))
}

/// A bore crossing a pocket's floor plane, parallel to the pocket axis:
/// (axis point, axis, radii, lo, hi along the pocket axis). `None` else.
fn crossing_bore(hole: &CamFeature, pocket_axis: DVec3, floor: f64) -> Option<(DVec3, Vec<f64>, f64, f64)> {
    if hole.kind != FeatureKind::Hole {
        return None;
    }
    let a = hole.orientation.normalize_or_zero();
    if a.dot(pocket_axis).abs() < 0.9998 {
        return None;
    }
    let (lo, hi) = axial_extent(hole, pocket_axis)?;
    if !(lo < floor - HOLE_NOTCH_TOL_MM && hi > floor + HOLE_NOTCH_TOL_MM) {
        return None;
    }
    let mut radii = vec![0.5 * hole.dimensions.primary];
    radii.extend(hole.hole_steps.iter().map(|s| 0.5 * s.diameter));
    radii.retain(|r| *r > 0.1);
    (!radii.is_empty()).then_some((hole.position, radii, lo, hi))
}

/// Accepted 2026-12-06: a bore whose axis lies on a pocket wall (it cuts
/// the wall and goes through the floor plane) leaves a half-round notch in
/// the floor's outer wire. The notch is no wall — below the floor there is
/// the bore, air — so the pocket outline bridges it with the chord: the
/// tool runs over the bore, no material stays in the corners beside it.
/// Only arcs on the circle of such a bore that bulge into the pocket; a
/// rounded pocket end (bulging out), a blind bore ending above the floor and
/// a pocket that is the bore circle itself stay as they are.
pub fn bridge_hole_notches(features: &mut [CamFeature]) -> usize {
    let holes: Vec<CamFeature> = features.iter().filter(|f| f.kind == FeatureKind::Hole).cloned().collect();
    if holes.is_empty() {
        return 0;
    }
    let mut bridged = 0;
    for pocket in features.iter_mut().filter(|f| f.kind == FeatureKind::Pocket) {
        let axis = pocket.orientation.normalize_or_zero();
        if axis.length_squared() < 0.5 || pocket.boundary_polyline.len() < 4 {
            continue;
        }
        let floor = pocket.boundary_polyline.iter().map(|p| p.dot(axis)).sum::<f64>() / pocket.boundary_polyline.len() as f64;
        for hole in &holes {
            if hole.body_id != pocket.body_id {
                continue;
            }
            let Some((c, radii, _, _)) = crossing_bore(hole, axis, floor) else {
                continue;
            };
            for r in radii {
                if let Some(ring) = bridge_notch(&pocket.boundary_polyline, c, axis, r) {
                    pocket.boundary_polyline = ring;
                    bridged += 1;
                }
            }
        }
    }
    bridged
}

/// The closed `ring` with every run of ≥ 3 consecutive points on the circle
/// (centre `c`, radius `r`, about `axis`) that bulges into the ring replaced
/// by its chord. `None`: nothing bridged.
fn bridge_notch(ring: &[DVec3], c: DVec3, axis: DVec3, r: f64) -> Option<Vec<DVec3>> {
    let mut pts: Vec<DVec3> = ring.to_vec();
    let closed = pts.len() > 2 && (pts[0] - pts[pts.len() - 1]).length() < 1e-6;
    if closed {
        pts.pop();
    }
    let n = pts.len();
    if n < 4 {
        return None;
    }
    let radial = |p: DVec3| {
        let d = p - c;
        (d - axis * d.dot(axis)).length()
    };
    let on: Vec<bool> = pts.iter().map(|p| (radial(*p) - r).abs() <= HOLE_NOTCH_TOL_MM).collect();
    let count = on.iter().filter(|x| **x).count();
    if count < 3 || count >= n - 1 {
        return None;
    }
    // Orientation of the ring about the axis (interior on the left when > 0).
    let (u, v) = {
        let t = if axis.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
        let u = (t - axis * t.dot(axis)).normalize();
        (u, axis.cross(u))
    };
    let xy = |p: DVec3| (p.dot(u), p.dot(v));
    let area: f64 = (0..n)
        .map(|i| {
            let (a, b) = (xy(pts[i]), xy(pts[(i + 1) % n]));
            a.0 * b.1 - b.0 * a.1
        })
        .sum();
    // Start at a point off the circle so runs do not wrap.
    let start = (0..n).find(|&i| !on[i])?;
    let mut keep = vec![true; n];
    let mut any = false;
    let mut k = 0;
    while k < n {
        let i = (start + k) % n;
        if !on[i] {
            k += 1;
            continue;
        }
        let mut len = 0;
        while k + len < n && on[(start + k + len) % n] {
            len += 1;
        }
        if len >= 3 {
            let a = pts[i];
            let b = pts[(start + k + len - 1) % n];
            let m = pts[(start + k + len / 2) % n];
            let (pa, pb, pm) = (xy(a), xy(b), xy(m));
            let side = (pb.0 - pa.0) * (pm.1 - pa.1) - (pb.1 - pa.1) * (pm.0 - pa.0);
            // Bulges into the pocket: the arc's middle on the interior side.
            if side * area > 0.0 && (b - a).length() > 1e-3 {
                for j in 1..len - 1 {
                    keep[(start + k + j) % n] = false;
                }
                any = true;
            }
        }
        k += len;
    }
    if !any {
        return None;
    }
    let mut out: Vec<DVec3> = pts.iter().zip(&keep).filter(|(_, k)| **k).map(|(p, _)| *p).collect();
    if closed {
        out.push(out[0]);
    }
    Some(out)
}

/// Accepted 2026-12-06: a bore that cuts a pocket wall from the pocket top
/// (its axis within its radius of the outline, through the floor plane) is
/// drilled before the pocket — on the still flat top, not on the step the
/// pocket would leave under the drill.
pub fn bore_on_pocket_wall(hole: &CamFeature, pocket: &CamFeature) -> bool {
    if pocket.kind != FeatureKind::Pocket || hole.body_id != pocket.body_id || pocket.boundary_polyline.len() < 3 {
        return false;
    }
    let axis = pocket.orientation.normalize_or_zero();
    if axis.length_squared() < 0.5 {
        return false;
    }
    let floor = pocket.boundary_polyline.iter().map(|p| p.dot(axis)).sum::<f64>() / pocket.boundary_polyline.len() as f64;
    let top = floor + pocket.dimensions.depth.max(0.0);
    let Some((c, radii, _, hi)) = crossing_bore(hole, axis, floor) else {
        return false;
    };
    if hi < top - HOLE_NOTCH_TOL_MM {
        return false;
    }
    let r = radii.iter().cloned().fold(0.0_f64, f64::max);
    let flat = |p: DVec3| p - axis * p.dot(axis);
    let cf = flat(c);
    let pl = &pocket.boundary_polyline;
    let dist = pl
        .windows(2)
        .map(|w| {
            let (a, b) = (flat(w[0]), flat(w[1]));
            let ab = b - a;
            let t = if ab.length_squared() < 1e-18 { 0.0 } else { ((cf - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0) };
            (a + ab * t - cf).length()
        })
        .fold(f64::INFINITY, f64::min);
    dist < r - HOLE_NOTCH_TOL_MM
}

#[cfg(test)]
mod hole_notch_tests {
    use super::*;
    use crate::scene::object_id::{BodyId, FaceId};

    fn pocket(outline: Vec<DVec3>) -> CamFeature {
        let mut f = CamFeature::pocket(FeatureId(2), "T", BodyId(1), FaceId(10), DVec3::new(0.0, 0.0, 11.0), DVec3::Z, 140.0, 50.0, 4.0, None, 0.9);
        f.boundary_polyline = outline;
        f
    }

    fn bore(x: f64, d: f64, z0: f64, z1: f64) -> CamFeature {
        let mut h = CamFeature::pocket(FeatureId(1), "B", BodyId(1), FaceId(15), DVec3::new(x, 0.0, 0.5 * (z0 + z1)), DVec3::Z, d, d, z1 - z0, None, 0.9);
        h.kind = FeatureKind::Hole;
        h.bounds = Some(Aabb { min: DVec3::new(x - 0.5 * d, -0.5 * d, z0), max: DVec3::new(x + 0.5 * d, 0.5 * d, z1) });
        h
    }

    /// The floor wire of hole_on_pocket_wall.step: wall x = 70 with the
    /// notch of the Ø6 bore whose axis lies on it.
    fn notched() -> Vec<DVec3> {
        let mut v = vec![(70.0, 3.0), (70.0, 25.0), (-70.0, 25.0), (-70.0, -25.0), (70.0, -25.0), (70.0, -3.0)];
        for k in 1..8 {
            let a = -std::f64::consts::FRAC_PI_2 - std::f64::consts::PI * k as f64 / 8.0;
            v.push((70.0 + 3.0 * a.cos(), 3.0 * a.sin()));
        }
        v.push((70.0, 3.0));
        v.into_iter().map(|(x, y)| DVec3::new(x, y, 11.0)).collect()
    }

    /// Accepted 2026-12-06: the notch of a through bore on the wall becomes
    /// the chord; a blind bore ending above the floor, a bore elsewhere, a
    /// rounded pocket end (bulging out) and a pocket that is the circle
    /// itself stay.
    #[test]
    fn bore_notch_in_the_pocket_wall_is_bridged() {
        let mut f = vec![bore(70.0, 6.0, 0.0, 15.0), pocket(notched())];
        assert_eq!(bridge_hole_notches(&mut f), 1);
        let pl = &f[1].boundary_polyline;
        assert_eq!(pl.len(), 7, "{pl:?}");
        assert!(pl.iter().all(|p| p.x >= 70.0 - 1e-9 || p.x <= -70.0 + 1e-9 || p.y.abs() >= 25.0 - 1e-9), "{pl:?}");
        assert!(bore_on_pocket_wall(&f[0], &f[1]));
        // Blind bore from the top ending above the floor: unchanged.
        let mut blind = vec![bore(70.0, 6.0, 12.0, 15.0), pocket(notched())];
        assert_eq!(bridge_hole_notches(&mut blind), 0);
        assert!(!bore_on_pocket_wall(&blind[0], &blind[1]));
        // A bore on another radius / place: unchanged; a bore in the floor
        // (not on the wall) is no wall bore.
        let mut other = vec![bore(30.0, 6.0, 0.0, 15.0), pocket(notched())];
        assert_eq!(bridge_hole_notches(&mut other), 0);
        assert!(!bore_on_pocket_wall(&other[0], &other[1]));
        // Rounded end bulging outwards (a slot-like pocket end, coaxial with a
        // bore of the same radius): unchanged.
        let mut round = vec![(0.0, -3.0), (70.0, -3.0)];
        for k in 1..8 {
            let a = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * k as f64 / 8.0;
            round.push((70.0 + 3.0 * a.cos(), 3.0 * a.sin()));
        }
        round.extend([(70.0, 3.0), (0.0, 3.0), (0.0, -3.0)]);
        let mut rnd = vec![bore(70.0, 6.0, 0.0, 15.0), pocket(round.iter().map(|&(x, y)| DVec3::new(x, y, 11.0)).collect())];
        assert_eq!(bridge_hole_notches(&mut rnd), 0);
    }
}


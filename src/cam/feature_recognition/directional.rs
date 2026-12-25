//! 3+1: recognition from every direction the rotary axis can turn up.
//!
//! The prismatic recognisers read world +Z only (pockets, slots, bosses,
//! chamfers — "Weg 2", 2026-12-03): on a 3-axis machine the other sides are
//! machined after „Seite auf Tisch“. With a rotary axis the part is turned
//! instead, so each further direction `d` (outward normal of a planar face
//! across the rotary axis, reachable within its limits) is recognised by
//! importing the model turned about the axis so that `d` is +Z, running the
//! unchanged recognition there and turning the features back. Faces are
//! matched by body index and local face index (same B-Rep, same order).
//!
//! Accepted 2026-12-06 (plan 1). Without a configured rotary axis nothing
//! here runs (3-axis recognition unchanged).

use std::collections::{HashMap, HashSet};

use glam::{DMat4, DQuat, DVec3};

use crate::cad::geometry::CadDocument;
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::machine_kinematics::{MachineKinematics, OrientationReach, RotaryConfig, orientation_reach};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{EdgeId, FaceId, FeatureId, IdGenerator};

/// Feature kinds taken from a turned direction (holes come from the base
/// recognition in every direction; outer contours and planar faces stay
/// with the base pose).
fn taken_kind(k: FeatureKind) -> bool {
    matches!(k, FeatureKind::Pocket | FeatureKind::Slot | FeatureKind::Boss | FeatureKind::Chamfer | FeatureKind::Engraving)
}

/// Directions to recognise from: outward planar normals across the axis,
/// reachable, not +Z, distinct within 0.5°.
pub fn candidate_directions(doc: &CadDocument, kin: &MachineKinematics) -> Vec<DVec3> {
    let RotaryConfig::Configured(axis) = kin.rotary else {
        return Vec::new();
    };
    let u = axis.axis_machine.normalize();
    let mut dirs: Vec<DVec3> = Vec::new();
    for f in doc.bodies.iter().flat_map(|b| b.faces.iter()) {
        if f.plane_origin.is_none() {
            continue;
        }
        let n = f.normal.normalize_or_zero();
        if n.length_squared() < 0.5 || n.dot(u).abs() > 0.02 || n.z > 1.0 - 1e-6 {
            continue;
        }
        if !matches!(orientation_reach(n, DVec3::Z, Some(DQuat::IDENTITY), kin), Some(OrientationReach::Positioned { .. })) {
            continue;
        }
        if dirs.iter().all(|d| d.dot(n) < (0.5_f64).to_radians().cos()) {
            dirs.push(n);
        }
    }
    dirs
}

/// Features found from the other directions (in the coordinates of `doc`)
/// and the base features they replace.
pub struct Directional {
    pub added: Vec<CamFeature>,
    pub replaced: HashSet<FeatureId>,
    /// Leftover groups („Fläche …“) of the base, trimmed to the faces no
    /// turned feature took (they stand for replaced ones, not new finds).
    pub trimmed: Vec<CamFeature>,
    pub directions: usize,
}

/// A feature of a turned view, mapped to the coordinates of `doc`.
struct Mapped {
    d: DVec3,
    f: CamFeature,
    /// Open towards `d` (pockets / bosses: its axis is +Z in the turned
    /// pose; slots, chamfers and holes are read along +Z there).
    open_to_d: bool,
}

/// Rank of a pool candidate: depth, floor area.
/// Rounded: of two pockets equally deep the larger one comes first, not the one
/// whose depth is less by the last digits of a calculation.
fn depth_area(f: &CamFeature) -> (f64, f64) {
    let r = |v: f64| crate::geometry::portable::round_to(v, 5);
    (r(f.dimensions.depth.max(0.0)), r(f.dimensions.primary.max(0.0) * f.dimensions.secondary.max(0.0)))
}

fn faces_of(f: &CamFeature) -> impl Iterator<Item = &FaceId> {
    f.face_ids.iter().chain(&f.island_face_ids)
}

/// Recognise `doc` from every candidate direction. `step_pose` is the pose
/// the model was imported with; `base` the features of the base pose.
///
/// Accepted 2026-12-06: (1) pockets, slots, bosses and chamfers of every
/// direction — the base pose included — compete for their faces: the one
/// with the smaller depth wins, on a tie the larger floor (machined from
/// the open side with the shortest reach); (2) a hole across the rotary
/// axis (not along Z) is taken as recognised from its own opening
/// direction (with its counterbore step, as on an upright part).
pub fn recognize_other_directions(
    doc: &CadDocument,
    base: &[CamFeature],
    kin: &MachineKinematics,
    step_pose: Option<DMat4>,
    ids: &mut IdGenerator,
) -> Result<Directional, String> {
    let mut out = Directional { added: Vec::new(), replaced: HashSet::new(), trimmed: Vec::new(), directions: 0 };
    let RotaryConfig::Configured(axis) = kin.rotary else {
        return Ok(out);
    };
    let u = axis.axis_machine.normalize();
    // Original faces / edges by (body index, local index).
    let face_of: HashMap<(usize, u32), (FaceId, DVec3)> = doc
        .bodies
        .iter()
        .enumerate()
        .flat_map(|(bi, b)| b.faces.iter().map(move |f| ((bi, f.local_index), (f.id, f.center))))
        .collect();
    let edge_of: HashMap<(usize, u32), EdgeId> = doc
        .bodies
        .iter()
        .enumerate()
        .flat_map(|(bi, b)| b.edges.iter().map(move |e| ((bi, e.local_index), e.id)))
        .collect();
    let pose0 = step_pose.unwrap_or(DMat4::IDENTITY);
    let mut views: Vec<Mapped> = Vec::new();
    for d in candidate_directions(doc, kin) {
        // Turn about u so that d becomes +Z.
        let (dp, zp) = ((d - u * d.dot(u)).normalize(), (DVec3::Z - u * u.z).normalize());
        let ang = dp.cross(zp).dot(u).atan2(dp.dot(zp));
        let turn = DQuat::from_axis_angle(u, ang);
        let pose = DMat4::from_quat(turn) * pose0;
        let (mut tdoc, _) = crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new())
            .import_posed(&doc.source_path, 0.2, Some(pose))
            .map_err(|e| {
                t!(
                    "recognition.direction_failed",
                    x = format!("{:.2}", d.x),
                    y = format!("{:.2}", d.y),
                    z = format!("{:.2}", d.z),
                    e = e
                )
            })?;
        if tdoc.bodies.len() != doc.bodies.len() {
            return Err(t!("recognition.direction_body_count").into());
        }
        let report = super::recognize_features(&mut tdoc, ids)?;
        out.directions += 1;
        // Turned → original: p = back·p' + t, t from matching face centres.
        let back = turn.inverse();
        let tface: HashMap<FaceId, (usize, u32, DVec3)> = tdoc
            .bodies
            .iter()
            .enumerate()
            .flat_map(|(bi, b)| b.faces.iter().map(move |f| (f.id, (bi, f.local_index, f.center))))
            .collect();
        let tedge: HashMap<EdgeId, (usize, u32)> = tdoc
            .bodies
            .iter()
            .enumerate()
            .flat_map(|(bi, b)| b.edges.iter().map(move |e| (e.id, (bi, e.local_index))))
            .collect();
        // The first face both have (a HashMap's order changes from run to run).
        let Some(t) = tdoc
            .bodies
            .iter()
            .enumerate()
            .flat_map(|(bi, b)| b.faces.iter().map(move |f| (bi, f)))
            .find_map(|(bi, f)| face_of.get(&(bi, f.local_index)).map(|&(_, oc)| oc - back * f.center))
        else {
            continue;
        };
        let map_p = |p: DVec3| back * p + t;
        let map_faces = |v: &[FaceId]| -> Option<Vec<FaceId>> {
            v.iter().map(|id| tface.get(id).and_then(|&(bi, li, _)| face_of.get(&(bi, li)).map(|x| x.0))).collect()
        };
        for f in report.features {
            if !(taken_kind(f.kind) || f.kind == FeatureKind::Hole) {
                continue;
            }
            let (Some(faces), Some(islands)) = (map_faces(&f.face_ids), map_faces(&f.island_face_ids)) else {
                continue;
            };
            let open_to_d = match f.kind {
                FeatureKind::Pocket | FeatureKind::Boss | FeatureKind::Hole => f.orientation.normalize_or_zero().z > 1.0 - 1e-6,
                _ => true,
            };
            let body_index = f.face_ids.first().and_then(|id| tface.get(id)).map(|x| x.0).unwrap_or(0);
            let mut g = f.clone();
            g.body_id = doc.bodies[body_index].id;
            g.face_ids = faces;
            g.island_face_ids = islands;
            g.edge_ids = f
                .edge_ids
                .iter()
                .filter_map(|id| tedge.get(id).and_then(|k| edge_of.get(k)).copied())
                .collect();
            g.position = map_p(f.position);
            g.orientation = (back * f.orientation).normalize();
            g.bounds = f.bounds.map(|b| {
                let pts: Vec<DVec3> = (0..8)
                    .map(|i| {
                        map_p(DVec3::new(
                            if i & 1 == 0 { b.min.x } else { b.max.x },
                            if i & 2 == 0 { b.min.y } else { b.max.y },
                            if i & 4 == 0 { b.min.z } else { b.max.z },
                        ))
                    })
                    .collect();
                let lo = pts.iter().copied().fold(DVec3::splat(f64::INFINITY), DVec3::min);
                let hi = pts.iter().copied().fold(DVec3::splat(f64::NEG_INFINITY), DVec3::max);
                Aabb { min: lo, max: hi }
            });
            g.boundary_polyline = f.boundary_polyline.iter().map(|p| map_p(*p)).collect();
            g.inner_boundary_polylines =
                f.inner_boundary_polylines.iter().map(|r| r.iter().map(|p| map_p(*p)).collect()).collect();
            views.push(Mapped { d, f: g, open_to_d });
        }
    }

    // Faces of base features that stay as they are (outer contours and
    // planar faces do not own here; holes are handled below). Bosses are no
    // competitors: a boss is often the island of a pocket (the pocket path
    // needs it as such) — base bosses stay, turned ones only on free faces.
    let pool_kind = |f: &CamFeature| {
        matches!(f.kind, FeatureKind::Pocket | FeatureKind::Slot | FeatureKind::Chamfer | FeatureKind::Engraving)
    };
    let mut owned: HashSet<FaceId> = base
        .iter()
        // The leftover faces („Fläche …“) are free for the other directions.
        .filter(|f| {
            !pool_kind(f) && !matches!(f.kind, FeatureKind::PlanarFace | FeatureKind::Hole | FeatureKind::Boss | FeatureKind::Other)
        })
        .flat_map(|f| faces_of(f).copied())
        .collect();

    // (2) Holes across the axis, not along Z: from their own direction.
    let mut extra: Vec<CamFeature> = Vec::new();
    for h in base.iter().filter(|f| f.kind == FeatureKind::Hole) {
        let a = h.orientation.normalize_or_zero();
        let across = a.dot(u).abs() < 0.02 && a.z.abs() < 1.0 - 1e-6;
        let pick = across.then(|| {
            let cands: Vec<&Mapped> = views
                .iter()
                .filter(|m| m.f.kind == FeatureKind::Hole && m.open_to_d && faces_of(&m.f).any(|x| h.face_ids.contains(x)))
                .collect();
            // With its counterbore step first, then the direction the hole
            // opens to in the base pose, else the first view.
            cands
                .iter()
                .find(|m| m.f.counterbore_step.is_some())
                .or(cands.iter().find(|m| m.d.dot(a) > 0.99))
                .or(cands.first())
                .copied()
        });
        match pick.flatten() {
            Some(m) => {
                out.replaced.insert(h.id);
                owned.extend(faces_of(&m.f).copied());
                extra.push(m.f.clone());
                // Its counterbore step (a pocket of the same view) joins the pool.
                if let Some(step) = m.f.counterbore_step {
                    if let Some(p) = views.iter().find(|v| v.f.id == step) {
                        extra.push(p.f.clone());
                        owned.extend(faces_of(&p.f).copied());
                    }
                }
            }
            None => owned.extend(faces_of(h).copied()),
        }
    }

    // A pocket from a turned view counts only with walls along its
    // direction (planar walls parallel to d, the floor across it).
    let face_by_id: HashMap<FaceId, &crate::cad::geometry::CadFace> =
        doc.bodies.iter().flat_map(|b| b.faces.iter()).map(|f| (f.id, f)).collect();
    // Not a floor with exactly one planar wall: that is a step (tilt_45: the
    // slanted face beside the end face).
    let walls_along = |m: &Mapped| {
        if m.f.kind != FeatureKind::Pocket {
            return true;
        }
        let faces: Vec<&&crate::cad::geometry::CadFace> = m.f.face_ids.iter().filter_map(|id| face_by_id.get(id)).collect();
        let along = faces.iter().all(|f| {
            f.plane_origin.is_none() || {
                let c = f.normal.normalize_or_zero().dot(m.d).abs();
                c < 0.02 || c > 1.0 - 1e-3
            }
        });
        let walls = faces
            .iter()
            .filter(|f| f.plane_origin.is_some() && f.normal.normalize_or_zero().dot(m.d).abs() < 0.02)
            .count();
        // A curved wall (round pocket) encloses on its own; a pocket that
        // lists only its floor (round pocket: the wall is not among its
        // faces) is taken as recognised.
        let curved = faces.iter().any(|f| f.plane_origin.is_none());
        along && !(walls == 1 && !curved)
    };

    // (1) Pool: base and turned pockets / slots / bosses / chamfers.
    let mut pool: Vec<(bool, CamFeature)> = base.iter().filter(|f| pool_kind(f)).map(|f| (true, f.clone())).collect();
    pool.extend(views.iter().filter(|m| pool_kind(&m.f) && m.open_to_d && walls_along(m)).map(|m| (false, m.f.clone())));
    pool.sort_by(|(ab, a), (bb, b)| {
        let ((da, aa), (db, ba)) = (depth_area(a), depth_area(b));
        da.partial_cmp(&db)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(ba.partial_cmp(&aa).unwrap_or(std::cmp::Ordering::Equal))
            .then(bb.cmp(ab)) // base first on a full tie
    });
    let extra_ids: HashSet<FeatureId> = extra.iter().map(|f| f.id).collect();
    // Faces a turned feature took. Only these push a base feature out: base
    // features may share a face with each other (a pocket round the boss
    // another pocket is in), as they do on a machine without the axis.
    let mut turned: HashSet<FaceId> = extra.iter().flat_map(|f| faces_of(f).copied()).collect();
    for (is_base, f) in pool {
        if extra_ids.contains(&f.id) {
            continue;
        }
        let free = faces_of(&f).all(|x| if is_base { !turned.contains(x) } else { !owned.contains(x) });
        if free {
            owned.extend(faces_of(&f).copied());
            if !is_base {
                turned.extend(faces_of(&f).copied());
                out.added.push(f);
            }
        } else if is_base {
            out.replaced.insert(f.id);
        }
    }
    out.added.extend(extra);
    // Bosses: the base ones stay; a turned one where no other feature owns
    // its faces (being a pocket's island is fine — the pocket path needs the
    // boss as its island) and no base boss has them already.
    let base_bosses: HashSet<FaceId> =
        base.iter().filter(|f| f.kind == FeatureKind::Boss).flat_map(|f| f.face_ids.iter().copied()).collect();
    let real: HashSet<FaceId> = out.added.iter().flat_map(|f| f.face_ids.iter().copied()).chain(owned.iter().copied()).collect();
    let islands: HashSet<FaceId> =
        base.iter().chain(&out.added).flat_map(|f| f.island_face_ids.iter().copied()).collect();
    for m in views.iter().filter(|m| m.f.kind == FeatureKind::Boss && m.open_to_d) {
        if m.f.face_ids.iter().all(|x| !base_bosses.contains(x) && (islands.contains(x) || !real.contains(x))) {
            owned.extend(m.f.face_ids.iter().copied());
            out.added.push(m.f.clone());
        }
    }
    // Links to steps that did not come along are dropped.
    let present: HashSet<FeatureId> = out.added.iter().map(|f| f.id).chain(base.iter().map(|f| f.id)).collect();
    for f in &mut out.added {
        if f.counterbore_step.is_some_and(|s| !present.contains(&s)) {
            f.counterbore_step = None;
        }
    }
    // Planar faces now owned by another feature leave.
    let now_owned: HashSet<FaceId> = out.added.iter().flat_map(|g| faces_of(g).copied()).collect();
    for f in base.iter().filter(|f| f.kind == FeatureKind::PlanarFace) {
        if f.face_ids.iter().all(|id| now_owned.contains(id)) {
            out.replaced.insert(f.id);
        }
    }
    // Leftover groups give up the faces a turned feature took; the rest
    // stays selectable.
    for f in base.iter().filter(|f| f.kind == FeatureKind::Other) {
        if !f.face_ids.iter().any(|id| now_owned.contains(id)) {
            continue;
        }
        out.replaced.insert(f.id);
        let rest: Vec<FaceId> = f.face_ids.iter().copied().filter(|id| !now_owned.contains(id)).collect();
        if !rest.is_empty() {
            let mut g = f.clone();
            g.id = FeatureId(ids.next());
            g.face_ids = rest;
            out.trimmed.push(g);
        }
    }
    Ok(out)
}

//! Free-form features (accepted 2026-12-08): faces no other feature takes
//! whose surface is free-form — B-spline, sphere, torus or another
//! non-analytic surface — are grouped by adjacency; each group is one
//! [`FeatureKind::Freeform`] feature. Without it such faces could not be
//! selected (no feature owns them) and the auto plan passed them by.
//!
//! Faces still left after that (a turned part's outer cylinders, say) are
//! grouped the same way into [`FeatureKind::Other`] features (accepted
//! 2026-12-11): selectable, not planned by the auto plan.

use crate::cad::geometry::{CadDocument, CadSurfaceKind};
use crate::cam::feature::{CamFeature, FeatureDimensions, FeatureKind, feature_stable_key};
use crate::cam::feature_recognition::graph::FaceGraph;
use crate::cam::feature_recognition::own_axes::OwnAxes;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{FaceId, FeatureId, IdGenerator};
use glam::DVec3;
use std::cell::OnceCell;
use std::collections::{HashMap, HashSet};

/// Surface kinds that make a free-form face.
pub fn is_free_form_surface(kind: CadSurfaceKind) -> bool {
    matches!(kind, CadSurfaceKind::BSpline | CadSurfaceKind::Sphere | CadSurfaceKind::Torus | CadSurfaceKind::Other)
}

/// One feature per connected group of free-form faces not in `owned`,
/// numbered after the `before` free-form features there are already.
/// `graphs[i]` is the face graph of `doc.bodies[i]`.
pub fn recognize_freeform(
    doc: &CadDocument,
    ids: &mut IdGenerator,
    graphs: &[FaceGraph],
    owned: &HashSet<FaceId>,
    before: usize,
) -> Vec<CamFeature> {
    group_faces(doc, ids, graphs, owned, FeatureKind::Freeform, before)
}

/// Facets of one curved surface meet at no more than this angle.
const FACET_MAX_ANGLE_DEG: f64 = 30.0;
/// Fewer facets than this are faces of their own (a few slanted planes).
const FACETS_MIN: usize = 12;

/// A curved surface made of small planes (what the STL import leaves of a
/// dome): at least [`FACETS_MIN`] triangles or quadrangles in a row, each
/// meeting the next at a small angle. One free-form feature per group — as
/// single planar faces they were hundreds of facing operations. A group of
/// upright facets only is a wall and stays with the contours and pockets.
pub fn recognize_faceted(doc: &CadDocument, ids: &mut IdGenerator, graphs: &[FaceGraph]) -> Vec<CamFeature> {
    let cos_max = FACET_MAX_ANGLE_DEG.to_radians().cos();
    let mut out = Vec::new();
    for (body, graph) in doc.bodies.iter().zip(graphs) {
        let faces: HashMap<FaceId, &crate::cad::geometry::CadFace> =
            body.faces.iter().filter(|f| f.surface_kind.is_planar()).map(|f| (f.id, f)).collect();
        let smooth = |a: FaceId, b: FaceId| {
            let n = |id: FaceId| faces[&id].normal.normalize_or_zero();
            n(a).dot(n(b)) >= cos_max
        };
        let neighbours = |id: FaceId| -> Vec<FaceId> {
            let next = graph.neighbors.get(&id).into_iter().flatten().copied();
            next.filter(|nb| faces.contains_key(nb) && smooth(id, *nb)).collect()
        };
        let is_facet = |id: FaceId| matches!(faces[&id].edge_ids.len(), 3 | 4);
        let own = OnceCell::new();
        let mut seen: HashSet<FaceId> = HashSet::new();
        for start in body.faces.iter().map(|f| f.id).filter(|id| faces.contains_key(id) && is_facet(*id)) {
            if !seen.insert(start) {
                continue;
            }
            let mut group = vec![start];
            let mut i = 0;
            while i < group.len() {
                for nb in neighbours(group[i]) {
                    if is_facet(nb) && seen.insert(nb) {
                        group.push(nb);
                    }
                }
                i += 1;
            }
            if group.len() < FACETS_MIN || group.iter().all(|id| faces[id].normal.z.abs() < 0.02) {
                continue;
            }
            // Facets cut by a bore's rim have more edges, and a needle of a
            // triangle stands at any angle: those between the others, no
            // larger than them, belong to the surface too.
            let largest = group.iter().map(|id| faces[id].area).fold(0.0, f64::max);
            let mut members: HashSet<FaceId> = group.iter().copied().collect();
            let mut i = 0;
            while i < group.len() {
                for &nb in graph.neighbors.get(&group[i]).into_iter().flatten() {
                    if members.contains(&nb) || !faces.get(&nb).is_some_and(|f| f.area <= largest) {
                        continue;
                    }
                    let between = neighbours(nb).iter().filter(|n| members.contains(n)).count() >= 2;
                    let enclosed = || graph.neighbors[&nb].iter().all(|n| members.contains(n));
                    if between || enclosed() {
                        seen.insert(nb);
                        members.insert(nb);
                        group.push(nb);
                    }
                }
                i += 1;
            }
            group.sort_by_key(|id| faces[id].local_index);
            let mut feat = feature(FeatureId(ids.next()), out.len() + 1, (body, &own), &group, &faces, FeatureKind::Freeform);
            feat.name = t!("recognition.faceted", n = out.len() + 1, count = group.len());
            out.push(feat);
        }
    }
    out
}

/// One [`FeatureKind::Other`] feature per connected group of the faces in
/// no feature of `owned` (any surface): every face can be selected.
pub fn recognize_leftover(
    doc: &CadDocument,
    ids: &mut IdGenerator,
    graphs: &[FaceGraph],
    owned: &HashSet<FaceId>,
) -> Vec<CamFeature> {
    group_faces(doc, ids, graphs, owned, FeatureKind::Other, 0)
}

/// Is `f` the free-form feature of a relief body (named by
/// [`relief_feature`], in any language)?
pub fn is_relief(f: &CamFeature) -> bool {
    f.kind == crate::cam::feature::FeatureKind::Freeform && crate::i18n::starts_with_key(&f.name, "recognition.relief")
}

/// Is `f` a surface made of facets (named by [`recognize_faceted`], in any
/// language)?
pub fn is_faceted(f: &CamFeature) -> bool {
    f.kind == FeatureKind::Freeform && crate::i18n::starts_with_key(&f.name, "recognition.faceted")
}

/// The free-form feature of a relief body: its mesh from above, the whole
/// box outline (accepted 2026-12-14). Named after the top face of the box.
pub fn relief_feature(ids: &mut IdGenerator, body: &crate::cad::geometry::CadBody) -> Option<CamFeature> {
    let mesh = body.relief.as_ref()?;
    let (lo, hi) = mesh.bounds();
    let top = body
        .faces
        .iter()
        .max_by(|a, b| {
            let z = |f: &crate::cad::geometry::CadFace| f.bounding_box.map_or(f.center.z, |b| b.min.z);
            z(a).total_cmp(&z(b))
        })?;
    let bounds = Aabb { min: lo, max: hi };
    let size = hi - lo;
    let mut feat = CamFeature::planar_face(
        FeatureId(ids.next()),
        t!("recognition.relief", n = mesh.tris.len()),
        body.id,
        top.id,
        bounds.center(),
        DVec3::Z,
        size.x * size.y,
        Some(bounds),
        0.9,
    );
    feat.kind = FeatureKind::Freeform;
    feat.face_ids = vec![top.id];
    feat.dimensions = FeatureDimensions { primary: size.x, secondary: size.y, depth: size.z };
    feat.stable_key = feature_stable_key(body.id, &[top.local_index]);
    Some(feat)
}

/// A free-form face of its own? A torus between circular edges is the
/// rounding of a corner or a rim: selectable with the faces left over, no
/// surface to finish in 3D by itself.
fn is_free_form_face(f: &crate::cad::geometry::CadFace) -> bool {
    // The domes of a lying turned part are its profile, seen from the side.
    let lying = f.cylinder_axis.is_some_and(|a| a.normalize_or_zero().z.abs() < 0.5);
    is_free_form_surface(f.surface_kind) && !(f.cylinder_radius.is_some() && (f.surface_kind == CadSurfaceKind::Torus || lying))
}

fn group_faces(
    doc: &CadDocument,
    ids: &mut IdGenerator,
    graphs: &[FaceGraph],
    owned: &HashSet<FaceId>,
    kind: FeatureKind,
    before: usize,
) -> Vec<CamFeature> {
    let mut out = Vec::new();
    let mut n = before;
    for (bi, body) in doc.bodies.iter().enumerate() {
        let faces: HashMap<FaceId, &crate::cad::geometry::CadFace> = body
            .faces
            .iter()
            .filter(|f| (kind != FeatureKind::Freeform || is_free_form_face(f)) && !owned.contains(&f.id))
            .map(|f| (f.id, f))
            .collect();
        if faces.is_empty() {
            continue;
        }
        let graph = graphs.get(bi);
        let own = OnceCell::new();
        let mut seen: HashSet<FaceId> = HashSet::new();
        // Faces in body order: deterministic groups and names.
        for start in body.faces.iter().map(|f| f.id).filter(|id| faces.contains_key(id)) {
            if !seen.insert(start) {
                continue;
            }
            let mut group = vec![start];
            let mut i = 0;
            while i < group.len() {
                let id = group[i];
                i += 1;
                let Some(next) = graph.and_then(|g| g.neighbors.get(&id)) else { continue };
                for nb in next {
                    if faces.contains_key(nb) && seen.insert(*nb) {
                        group.push(*nb);
                    }
                }
            }
            group.sort_by_key(|id| faces[id].local_index);
            n += 1;
            out.push(feature(FeatureId(ids.next()), n, (body, &own), &group, &faces, kind));
        }
    }
    out
}

fn feature(
    id: FeatureId,
    n: usize,
    (body, own): (&crate::cad::geometry::CadBody, &OnceCell<Option<OwnAxes>>),
    group: &[FaceId],
    faces: &HashMap<FaceId, &crate::cad::geometry::CadFace>,
    kind: FeatureKind,
) -> CamFeature {
    let mut bounds: Option<Aabb> = None;
    let mut normal = DVec3::ZERO;
    let mut area = 0.0;
    for id in group {
        let f = faces[id];
        if let Some(b) = f.bounding_box {
            bounds = Some(match bounds {
                Some(a) => Aabb { min: a.min.min(b.min), max: a.max.max(b.max) },
                None => b,
            });
        }
        normal += f.normal * f.area.max(0.0);
        area += f.area.max(0.0);
    }
    // Machined from the spindle side its faces look to (3-axis from above,
    // or from below after turning the part over).
    let up = if normal.z >= 0.0 { DVec3::Z } else { DVec3::NEG_Z };
    // Sizes as the body lies itself, not along the table (without a mesh to
    // measure on: the box).
    let own = own.get_or_init(|| OwnAxes::of(body, DVec3::Z)).as_ref().and_then(|o| o.faces_box(group.iter().map(|id| faces[id])));
    let size = own.or(bounds).map(|b| b.size()).unwrap_or(DVec3::ZERO);
    let center = bounds.map(|b| b.center()).unwrap_or(DVec3::ZERO);
    let first = faces[&group[0]];
    let name = match (kind, group.len()) {
        (FeatureKind::Freeform, 1) => t!("recognition.freeform_one", n = n, face = first.id.0),
        (FeatureKind::Freeform, _) => t!("recognition.freeform_many", n = n, count = group.len()),
        (_, 1) => t!("recognition.leftover_one", face = first.id.0),
        _ => t!("recognition.leftover_many", n = n, count = group.len()),
    };
    let mut feat = CamFeature::planar_face(id, name, body.id, first.id, center, up, area, bounds, 0.9);
    feat.kind = kind;
    feat.face_ids = group.to_vec();
    // Length first, however the part lies.
    feat.dimensions = FeatureDimensions { primary: size.x.max(size.y), secondary: size.x.min(size.y), depth: size.z };
    let locals: Vec<u32> = group.iter().map(|id| faces[id].local_index).collect();
    feat.stable_key = feature_stable_key(body.id, &locals);
    feat
}

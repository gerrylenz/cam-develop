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
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{FaceId, FeatureId, IdGenerator};
use glam::DVec3;
use std::collections::{HashMap, HashSet};

/// Surface kinds that make a free-form face.
pub fn is_free_form_surface(kind: CadSurfaceKind) -> bool {
    matches!(kind, CadSurfaceKind::BSpline | CadSurfaceKind::Sphere | CadSurfaceKind::Torus | CadSurfaceKind::Other)
}

/// One feature per connected group of free-form faces not in `owned`.
/// `graphs[i]` is the face graph of `doc.bodies[i]`.
pub fn recognize_freeform(
    doc: &CadDocument,
    ids: &mut IdGenerator,
    graphs: &[FaceGraph],
    owned: &HashSet<FaceId>,
) -> Vec<CamFeature> {
    group_faces(doc, ids, graphs, owned, FeatureKind::Freeform)
}

/// One [`FeatureKind::Other`] feature per connected group of the faces in
/// no feature of `owned` (any surface): every face can be selected.
pub fn recognize_leftover(
    doc: &CadDocument,
    ids: &mut IdGenerator,
    graphs: &[FaceGraph],
    owned: &HashSet<FaceId>,
) -> Vec<CamFeature> {
    group_faces(doc, ids, graphs, owned, FeatureKind::Other)
}

/// Is `f` the free-form feature of a relief body (named by
/// [`relief_feature`], in any language)?
pub fn is_relief(f: &CamFeature) -> bool {
    f.kind == crate::cam::feature::FeatureKind::Freeform && crate::i18n::starts_with_key(&f.name, "recognition.relief")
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

fn group_faces(
    doc: &CadDocument,
    ids: &mut IdGenerator,
    graphs: &[FaceGraph],
    owned: &HashSet<FaceId>,
    kind: FeatureKind,
) -> Vec<CamFeature> {
    let mut out = Vec::new();
    let mut n = 0usize;
    for (bi, body) in doc.bodies.iter().enumerate() {
        let faces: HashMap<FaceId, &crate::cad::geometry::CadFace> = body
            .faces
            .iter()
            .filter(|f| (kind != FeatureKind::Freeform || is_free_form_surface(f.surface_kind)) && !owned.contains(&f.id))
            .map(|f| (f.id, f))
            .collect();
        if faces.is_empty() {
            continue;
        }
        let graph = graphs.get(bi);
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
            out.push(feature(FeatureId(ids.next()), n, body.id, &group, &faces, kind));
        }
    }
    out
}

fn feature(
    id: FeatureId,
    n: usize,
    body_id: crate::scene::object_id::BodyId,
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
    let size = bounds.map(|b| b.size()).unwrap_or(DVec3::ZERO);
    let center = bounds.map(|b| b.center()).unwrap_or(DVec3::ZERO);
    let first = faces[&group[0]];
    let name = match (kind, group.len()) {
        (FeatureKind::Freeform, 1) => t!("recognition.freeform_one", n = n, face = first.id.0),
        (FeatureKind::Freeform, _) => t!("recognition.freeform_many", n = n, count = group.len()),
        (_, 1) => t!("recognition.leftover_one", face = first.id.0),
        _ => t!("recognition.leftover_many", n = n, count = group.len()),
    };
    let mut feat = CamFeature::planar_face(id, name, body_id, first.id, center, up, area, bounds, 0.9);
    feat.kind = kind;
    feat.face_ids = group.to_vec();
    feat.dimensions = FeatureDimensions { primary: size.x, secondary: size.y, depth: size.z };
    let locals: Vec<u32> = group.iter().map(|id| faces[id].local_index).collect();
    feat.stable_key = feature_stable_key(body_id, &locals);
    feat
}

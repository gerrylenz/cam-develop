//! CPU ray casting against render meshes (CAD-linked via MeshId / BodyId).

use crate::geometry::spatial_query::{self, RayHit};
use crate::scene::object_id::CadObjectId;
use crate::scene::scene::Scene;
use glam::{DMat4, DVec2, DVec3};

pub use crate::geometry::spatial_query::Ray;

#[derive(Debug, Clone, Copy)]
pub struct PickResult {
    pub object_id: CadObjectId,
    pub distance: f64,
    pub point: DVec3,
}

/// Build a world-space ray from normalized device coords in [-1,1] (x right, y up).
pub fn ray_from_ndc(view_proj_inv: DMat4, ndc: DVec2, perspective: bool) -> Ray {
    if perspective {
        let near = view_proj_inv * glam::dvec4(ndc.x, ndc.y, -1.0, 1.0);
        let far = view_proj_inv * glam::dvec4(ndc.x, ndc.y, 1.0, 1.0);
        let near = near.truncate() / near.w;
        let far = far.truncate() / far.w;
        let direction = (far - near).normalize();
        Ray {
            origin: near,
            direction,
        }
    } else {
        let origin = view_proj_inv * glam::dvec4(ndc.x, ndc.y, -1.0, 1.0);
        let origin = origin.truncate() / origin.w;
        let target = view_proj_inv * glam::dvec4(ndc.x, ndc.y, 1.0, 1.0);
        let target = target.truncate() / target.w;
        Ray {
            origin,
            direction: (target - origin).normalize(),
        }
    }
}

pub fn pointer_to_ndc(pos: DVec2, rect_min: DVec2, rect_size: DVec2) -> DVec2 {
    let u = ((pos.x - rect_min.x) / rect_size.x.max(1e-6)) * 2.0 - 1.0;
    let v = 1.0 - ((pos.y - rect_min.y) / rect_size.y.max(1e-6)) * 2.0;
    DVec2::new(u, v)
}

#[derive(Debug, Clone, Copy)]
pub struct FacePickResult {
    pub face_id: crate::scene::object_id::FaceId,
    pub body_id: crate::scene::object_id::BodyId,
    pub distance: f64,
    pub point: DVec3,
}

/// Pick a CAD face via per-face render meshes (`cad_face_id` set).
pub fn pick_face(
    scene: &Scene,
    ray: Ray,
    world_of: &dyn Fn(CadObjectId) -> DMat4,
) -> Option<FacePickResult> {
    let mut best: Option<FacePickResult> = None;
    for (mesh_id, mesh) in &scene.render_meshes {
        let Some(face_id) = mesh.cad_face_id else {
            continue;
        };
        // Find a scene object that owns this body mesh for transform.
        let obj = scene
            .objects
            .iter()
            .find(|o| o.cad_body_id == Some(mesh.cad_body_id) && o.mesh_id.is_some());
        let Some(obj) = obj else {
            continue;
        };
        if !scene.is_effectively_visible(obj.id) {
            continue;
        }
        let _ = mesh_id;
        let model = world_of(obj.id);
        for tri in mesh.indices.chunks_exact(3) {
            let a = model.transform_point3(mesh.vertices[tri[0] as usize]);
            let b = model.transform_point3(mesh.vertices[tri[1] as usize]);
            let c = model.transform_point3(mesh.vertices[tri[2] as usize]);
            if let Some(RayHit { t, point }) = spatial_query::ray_triangle(ray, a, b, c) {
                if best.map(|b| t < b.distance).unwrap_or(true) {
                    best = Some(FacePickResult {
                        face_id,
                        body_id: mesh.cad_body_id,
                        distance: t,
                        point,
                    });
                }
            }
        }
    }
    best
}

/// Pick closest visible mesh object. Uses body meshes (cad_face_id == None).
/// Skips kinds that are not [`ObjectKind::selectable`] (e.g. machine table).
pub fn pick_scene(
    scene: &Scene,
    ray: Ray,
    world_of: &dyn Fn(CadObjectId) -> DMat4,
) -> Option<PickResult> {
    let mut best: Option<PickResult> = None;
    for obj in scene.visible_mesh_objects() {
        if !obj.kind.selectable() {
            continue;
        }
        let Some(mesh_id) = obj.mesh_id else {
            continue;
        };
        let Some(mesh) = scene.render_meshes.get(&mesh_id) else {
            continue;
        };
        if mesh.cad_face_id.is_some() {
            continue; // body-level mesh only for object pick
        }
        let model = world_of(obj.id);
        for tri in mesh.indices.chunks_exact(3) {
            let a = model.transform_point3(mesh.vertices[tri[0] as usize]);
            let b = model.transform_point3(mesh.vertices[tri[1] as usize]);
            let c = model.transform_point3(mesh.vertices[tri[2] as usize]);
            if let Some(RayHit { t, point }) = spatial_query::ray_triangle(ray, a, b, c) {
                if best.map(|b| t < b.distance).unwrap_or(true) {
                    best = Some(PickResult {
                        object_id: obj.id,
                        distance: t,
                        point,
                    });
                }
            }
        }
    }
    best
}

/// Ray hit on one object's body mesh, whether selectable or not (the chuck
/// takes a click to turn the rotary view).
pub fn pick_object(
    scene: &Scene,
    ray: Ray,
    world_of: &dyn Fn(CadObjectId) -> DMat4,
    id: CadObjectId,
) -> Option<PickResult> {
    let obj = scene.get(id).filter(|o| o.visible)?;
    let mesh = scene.render_meshes.get(&obj.mesh_id?)?;
    let model = world_of(id);
    let mut best: Option<PickResult> = None;
    for tri in mesh.indices.chunks_exact(3) {
        let [a, b, c] = [0, 1, 2].map(|k| model.transform_point3(mesh.vertices[tri[k] as usize]));
        if let Some(RayHit { t, point }) = spatial_query::ray_triangle(ray, a, b, c) {
            if best.is_none_or(|b| t < b.distance) {
                best = Some(PickResult { object_id: id, distance: t, point });
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::geometry::RenderMeshData;
    use crate::scene::object::{ObjectKind, SceneObject};
    use crate::scene::object_id::{BodyId, CadObjectId, MeshId};
    use glam::dvec3;

    #[test]
    fn hits_unit_triangle() {
        let mut scene = Scene::new();
        let id = CadObjectId(1);
        let mid = MeshId(1);
        scene
            .add(
                SceneObject::new(id, "tri", ObjectKind::Part)
                    .with_mesh(mid)
                    .with_cad_body(BodyId(1)),
            )
            .unwrap();
        scene.render_meshes.insert(
            mid,
            RenderMeshData {
                id: mid,
                cad_body_id: BodyId(1),
                cad_face_id: None,
                vertices: vec![
                    dvec3(-1.0, -1.0, 0.0),
                    dvec3(1.0, -1.0, 0.0),
                    dvec3(0.0, 1.0, 0.0),
                ],
                normals: vec![dvec3(0.0, 0.0, 1.0); 3],
                indices: vec![0, 1, 2],
            },
        );
        let ray = Ray {
            origin: dvec3(0.0, 0.0, 5.0),
            direction: dvec3(0.0, 0.0, -1.0),
        };
        let hit = pick_scene(&scene, ray, &|_| DMat4::IDENTITY).unwrap();
        assert_eq!(hit.object_id, id);
    }
}

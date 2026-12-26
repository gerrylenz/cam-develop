//! Hooks for exact CAD queries, SDF and octree (Phase 7/15/16).
//!
//! Exact B-Rep remains the CAD source of truth (`cad` layer). Derived
//! acceleration structures must stay discardable and kernel-agnostic.
//! [`HeightField`](crate::cam::heightfield::HeightField) implements both
//! volume traits as a 2.5D stand-in; [`AdaptiveOctree`](crate::cam::octree::AdaptiveOctree)
//! provides an adaptive 3D occupancy / coarse SDF derived from that field.
//! Mesh ray/distance helpers prepare for later OCCT kernel queries.

use crate::cad::calc_mesh::CalcMesh;
use crate::cad::geometry::RenderMeshData;
use crate::geometry::spatial_query::{self, Ray, RayHit};
use crate::scene::object::ObjectKind;
use crate::scene::object_id::CadObjectId;
use crate::scene::scene::Scene;
use glam::{DMat4, DVec3};
use std::sync::Arc;

/// Closest ray hit against a display mesh (Phase 16).
pub fn mesh_raycast(mesh: &RenderMeshData, ray: Ray) -> Option<RayHit> {
    spatial_query::ray_triangle_mesh(ray, &mesh.vertices, &mesh.indices)
}

fn is_cad_part(kind: ObjectKind) -> bool {
    matches!(
        kind,
        ObjectKind::Solid | ObjectKind::Part | ObjectKind::Workpiece | ObjectKind::FinishedPart
    )
}

/// Minimum tip→selected CAD-mesh distance (Phase 16).
/// Requires a selected Solid/Part/…; uses inverse world transform (local mesh).
/// `mesh_of` gives the mesh calculations take of an object
/// ([`crate::cam::CamSession::body_mesh`]): the display quality does not
/// change the distance. `None` also when a body cannot be meshed.
pub fn tip_distance_to_cad(
    scene: &Scene,
    tip: DVec3,
    mesh_of: impl Fn(CadObjectId) -> Result<Option<Arc<CalcMesh>>, String>,
) -> Option<f64> {
    let mut best = None::<f64>;
    let mut any_selected = false;
    for obj in &scene.objects {
        if !is_cad_part(obj.kind) || !obj.selected {
            continue;
        }
        any_selected = true;
        if !scene.is_effectively_visible(obj.id) {
            continue;
        }
        let Some(mid) = obj.mesh_id else {
            continue;
        };
        // A face drawn on its own is no body.
        if scene.render_meshes.get(&mid).is_none_or(|m| m.cad_face_id.is_some()) {
            continue;
        }

        let model = scene.world_matrix(obj.id).unwrap_or(DMat4::IDENTITY);
        let inv = model.inverse();
        let local = inv.transform_point3(tip);

        if let Some(bb) = &obj.bounding_box {
            let c = bb.center();
            let r = (bb.size() * 0.5).length();
            let d_aabb = (local - c).length() - r;
            if let Some(b) = best {
                if d_aabb > b {
                    continue;
                }
            }
        }

        let Some(mesh) = mesh_of(obj.id).ok()? else {
            continue;
        };
        if let Some(d) = spatial_query::point_to_triangle_mesh_distance(local, &mesh.vertices, &mesh.indices) {
            best = Some(best.map_or(d, |b| b.min(d)));
        }
    }
    if !any_selected { None } else { best }
}

/// Ray from tip along −tool axis into the remaining-stock mesh (Phase 16).
pub fn tip_axis_hit_remaining(
    scene: &Scene,
    tip: DVec3,
    axis: DVec3,
    remaining_mesh_id: Option<crate::scene::object_id::MeshId>,
) -> Option<f64> {
    let mid = remaining_mesh_id?;
    let mesh = scene.render_meshes.get(&mid)?;
    let dir = (-axis).try_normalize()?;
    let ray = Ray {
        origin: tip,
        direction: dir,
    };
    mesh_raycast(mesh, ray).map(|h| h.t)
}

/// Signed distance to a solid: ≤0 inside / on surface, >0 outside.
pub trait SignedDistanceField: Send + Sync {
    fn sample(&self, point: DVec3) -> f64;
}

/// Occupancy / bounds for adaptive octree / voxel stock models.
///
/// For [`crate::cam::octree::AdaptiveOctree`], [`Self::contains`] is
/// **conservative** (`may_contain_material`): Mixed leaves return true.
/// Exact material queries must use
/// [`crate::cam::octree::AdaptiveOctree::query_material_exact`] against
/// [`crate::cam::rest_volume3d::RestVolume3D`].
#[cfg(test)]
pub trait SpatialVolume: Send + Sync {
    fn contains(&self, point: DVec3) -> bool;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::geometry::RenderMeshData;
    use crate::scene::object::{ObjectKind, SceneObject};
    use crate::scene::object_id::{BodyId, CadObjectId, MeshId};
    use glam::dvec3;

    #[test]
    fn raycast_hits_plane() {
        let mesh = RenderMeshData {
            id: MeshId(1),
            cad_body_id: BodyId(1),
            cad_face_id: None,
            vertices: vec![
                dvec3(-1.0, -1.0, 0.0),
                dvec3(1.0, -1.0, 0.0),
                dvec3(0.0, 1.0, 0.0),
            ],
            normals: vec![dvec3(0.0, 0.0, 1.0); 3],
            indices: vec![0, 1, 2],
        };
        let hit = mesh_raycast(
            &mesh,
            Ray {
                origin: dvec3(0.0, 0.0, 4.0),
                direction: dvec3(0.0, 0.0, -1.0),
            },
        )
        .unwrap();
        assert!((hit.t - 4.0).abs() < 1e-9);
    }

    #[test]
    fn tip_distance_selected_part() {
        let mut scene = Scene::new();
        let id = CadObjectId(1);
        let mid = MeshId(1);
        let mut obj = SceneObject::new(id, "box", ObjectKind::Solid)
            .with_mesh(mid)
            .with_cad_body(BodyId(1));
        obj.selected = true;
        obj.bounding_box = Some(crate::geometry::bounding_box::Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(2.0, 2.0, 0.0),
        });
        scene.add(obj).unwrap();
        scene.render_meshes.insert(
            mid,
            RenderMeshData {
                id: mid,
                cad_body_id: BodyId(1),
                cad_face_id: None,
                vertices: vec![
                    dvec3(0.0, 0.0, 0.0),
                    dvec3(2.0, 0.0, 0.0),
                    dvec3(0.0, 2.0, 0.0),
                ],
                normals: vec![dvec3(0.0, 0.0, 1.0); 3],
                indices: vec![0, 1, 2],
            },
        );
        let d = tip_distance_to_cad(&scene, dvec3(0.5, 0.5, 5.0), |id| crate::cam::CamSession::default().body_mesh(&scene, id)).unwrap();
        assert!((d - 5.0).abs() < 1e-6);
        // A body the kernel cannot mesh: no distance rather than one without it.
        assert_eq!(tip_distance_to_cad(&scene, dvec3(0.5, 0.5, 5.0), |_| Err(String::new())), None);
    }
}

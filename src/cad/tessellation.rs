//! Tessellation: derived meshes only. Exact B-Rep is never replaced.

use crate::cad::geometry::RenderMeshData;
use crate::cad::kernel::CadError;
use crate::scene::object_id::{BodyId, FaceId, MeshId};
use opencascade::primitives::Shape;

/// Tessellation quality presets (Prompt §10).
///
/// The current `opencascade` binding exposes linear deflection only
/// (`mesh_with_tolerance`). Angular deflection can be added when the
/// binding supports it — presets already map to sensible linear values.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum TessellationQuality {
    Coarse,
    Medium,
    Fine,
    Custom(f64),
}

impl TessellationQuality {
    /// Linear deflection passed to `BRepMesh_IncrementalMesh`.
    pub fn linear_deflection(self) -> f64 {
        match self {
            Self::Coarse => 1.0,
            Self::Medium => 0.1,
            Self::Fine => 0.01,
            Self::Custom(v) => v.max(1e-6),
        }
    }
}

impl Default for TessellationQuality {
    fn default() -> Self {
        Self::Medium
    }
}

pub fn mesh_shape(
    shape: &Shape,
    tolerance: f64,
    mesh_id: MeshId,
    body_id: BodyId,
    face_id: Option<FaceId>,
) -> Result<RenderMeshData, CadError> {
    let mesh = shape
        .mesh_with_tolerance(tolerance)
        .map_err(|e| CadError::Tessellation(e.to_string()))?;
    Ok(RenderMeshData {
        id: mesh_id,
        cad_body_id: body_id,
        cad_face_id: face_id,
        vertices: mesh.vertices,
        normals: mesh.normals,
        indices: mesh.indices.iter().map(|&i| i as u32).collect(),
    })
}

/// Tessellate each face of `shape` into its own render mesh (CAD↔Mesh IDs).
pub fn mesh_faces(
    shape: &Shape,
    tolerance: f64,
    body_id: BodyId,
    face_ids: &[FaceId],
    next_mesh_id: &mut dyn FnMut() -> MeshId,
) -> Result<Vec<(FaceId, RenderMeshData)>, CadError> {
    let mut out = Vec::new();
    for (face, &face_id) in shape.faces().zip(face_ids.iter()) {
        let face_shape = Shape::from(&face);
        let mesh_id = next_mesh_id();
        let data = mesh_shape(&face_shape, tolerance, mesh_id, body_id, Some(face_id))?;
        out.push((face_id, data));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::object_id::IdGenerator;
    use opencascade::primitives::Shape;

    #[test]
    fn face_meshes_link_to_face_ids() {
        let shape = Shape::box_with_dimensions(5.0, 5.0, 5.0);
        let mut ids = IdGenerator::new();
        let body = BodyId(ids.next());
        let face_ids: Vec<_> = (0..6).map(|_| FaceId(ids.next())).collect();
        let meshes =
            mesh_faces(&shape, 0.5, body, &face_ids, &mut || MeshId(ids.next())).expect("mesh");
        assert_eq!(meshes.len(), 6);
        for (fid, mesh) in &meshes {
            assert_eq!(mesh.cad_face_id, Some(*fid));
            assert_eq!(mesh.cad_body_id, body);
            assert!(!mesh.indices.is_empty());
        }
        let total_tris: usize = meshes.iter().map(|(_, m)| m.indices.len() / 3).sum();
        assert!(total_tris >= 12);
    }

    #[test]
    fn quality_presets_are_ordered() {
        assert!(
            TessellationQuality::Fine.linear_deflection()
                < TessellationQuality::Medium.linear_deflection()
        );
        assert!(
            TessellationQuality::Medium.linear_deflection()
                < TessellationQuality::Coarse.linear_deflection()
        );
        assert_eq!(TessellationQuality::Custom(0.05).linear_deflection(), 0.05);
        assert_eq!(TessellationQuality::Custom(0.0).linear_deflection(), 1e-6);
    }
}

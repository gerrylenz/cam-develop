//! The calculation mesh of a body: tessellated from its exact B-Rep at one
//! fixed tolerance, whatever the display quality. Checks and calculations
//! that need triangles take these; the render meshes of the scene are for
//! the screen.
//!
//! One mesh per body: [`crate::cad::geometry::OcctShapeHandle::calc_mesh`]
//! makes it when it is first asked for and keeps it with the B-Rep.
//! [`of_file`] is the same mesh for a B-Rep written to a file (a body placed
//! in the scene, as path generation reads it).
//!
//! Unknown is not free: a B-Rep that cannot be tessellated gives an error,
//! never another mesh in its place.

use glam::{DMat4, DVec3};
use std::ops::Range;
use std::path::Path;
use std::sync::{Arc, Mutex};

/// Largest distance of a chord from the surface [mm].
pub const CALC_DEFLECTION_MM: f64 = 0.01;
/// Largest angle between neighbouring chords [rad].
pub const CALC_ANGLE_RAD: f64 = 0.1;

/// Triangles of one body, in the body's coordinates, turned outward as its
/// faces are.
#[derive(Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CalcMesh {
    pub vertices: Vec<DVec3>,
    pub indices: Vec<u32>,
    /// Triangles of every B-Rep face, in the order of the faces in the shape;
    /// empty for a face without any.
    pub faces: Vec<Range<usize>>,
}

impl std::fmt::Debug for CalcMesh {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "CalcMesh({} triangles on {} faces)", self.triangle_count(), self.faces.len())
    }
}

impl CalcMesh {
    /// A mesh that is the body itself (a relief), without faces.
    pub fn of_relief(mesh: &crate::cad::relief::ReliefMesh) -> Self {
        Self { vertices: mesh.verts.clone(), indices: mesh.tris.iter().flatten().copied().collect(), faces: Vec::new() }
    }

    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    fn triangle(&self, t: &[u32]) -> [DVec3; 3] {
        [0, 1, 2].map(|k| self.vertices[t[k] as usize])
    }

    /// Every face of the B-Rep gave triangles: nothing of it is missing.
    pub fn is_complete(&self) -> bool {
        !self.indices.is_empty() && self.faces.iter().all(|f| !f.is_empty())
    }

    /// The triangles of face `k`.
    pub fn face_triangles(&self, k: usize) -> impl Iterator<Item = [DVec3; 3]> + '_ {
        let r = self.faces.get(k).cloned().unwrap_or(0..0);
        self.indices[3 * r.start..3 * r.end].chunks_exact(3).map(|t| self.triangle(t))
    }

    /// The corners of face `k`'s triangles, each once (the vertices of a face
    /// stand together).
    pub fn face_vertices(&self, k: usize) -> &[DVec3] {
        let r = self.faces.get(k).cloned().unwrap_or(0..0);
        let of = &self.indices[3 * r.start..3 * r.end];
        match (of.iter().min(), of.iter().max()) {
            (Some(&a), Some(&b)) => &self.vertices[a as usize..=b as usize],
            _ => &[],
        }
    }

    /// All triangles, moved by `world`.
    pub fn triangles(&self, world: DMat4) -> impl Iterator<Item = [DVec3; 3]> + '_ {
        self.indices.chunks_exact(3).map(move |t| self.triangle(t).map(|p| world.transform_point3(p)))
    }

    /// The triangles of every face.
    pub fn triangles_by_face(&self) -> Vec<Vec<[DVec3; 3]>> {
        (0..self.faces.len()).map(|k| self.face_triangles(k).collect()).collect()
    }

    /// From the kernel's buffer. Any inconsistency is an error.
    fn decode(flat: &[f64]) -> Result<Self, String> {
        use crate::cam::face_mapped_mesh::{FaceMeshError, FaceOrientation, decode_bridge_mesh};
        let raw = decode_bridge_mesh(flat).map_err(|e| e.to_string())?;
        if raw.status != 0 {
            return Err(FaceMeshError::Kernel { status: raw.status }.to_string());
        }
        let mut out = Self::default();
        for f in &raw.faces {
            let base = out.vertices.len();
            let first = out.triangle_count();
            if !f.nodes.iter().all(|p| p.is_finite()) || base + f.nodes.len() > u32::MAX as usize {
                return Err(format!("face {}: bad points", f.face_index));
            }
            out.vertices.extend(&f.nodes);
            for t in &f.raw_triangles {
                let [a, b, c] = *t;
                if [a, b, c].iter().any(|&i| i < 1 || i as usize > f.nodes.len()) {
                    return Err(format!("face {}: bad triangle", f.face_index));
                }
                let t = if f.orientation == Some(FaceOrientation::Reversed) { [a, c, b] } else { [a, b, c] };
                out.indices.extend(t.map(|i| (base + i as usize - 1) as u32));
            }
            out.faces.push(first..out.triangle_count());
        }
        if out.indices.is_empty() {
            return Err("no triangles".into());
        }
        Ok(out)
    }
}

/// The calculation mesh of the B-Rep file `path`. The last few are kept by
/// their content: every pass over a part asks for the same one.
pub fn of_file(path: &Path) -> Result<Arc<CalcMesh>, String> {
    const KEPT: usize = 4;
    type Kept = Vec<(blake3::Hash, Arc<CalcMesh>)>;
    static LAST: Mutex<Kept> = Mutex::new(Vec::new());
    let key = blake3::hash(&std::fs::read(path).map_err(|e| e.to_string())?);
    if let Ok(mut last) = LAST.lock() {
        if let Some(i) = last.iter().position(|k| k.0 == key) {
            let k = last.remove(i);
            let mesh = k.1.clone();
            last.push(k);
            return Ok(mesh);
        }
    }
    // A triangulation stored in the B-Rep (the display's) is cleaned away.
    let flat = crate::cad::occt_cyl::mesh_brep_faces_raw(path, CALC_DEFLECTION_MM, CALC_ANGLE_RAD, false, true, -1);
    let mesh = Arc::new(CalcMesh::decode(&flat)?);
    if let Ok(mut last) = LAST.lock() {
        if last.len() >= KEPT {
            last.remove(0);
        }
        last.push((key, mesh.clone()));
    }
    Ok(mesh)
}

/// The calculation mesh of a B-Rep given as text.
pub(crate) fn of_text(brep: &str) -> Result<Arc<CalcMesh>, String> {
    let file = tempfile::Builder::new().prefix("cam_calc_").suffix(".brep").tempfile().map_err(|e| e.to_string())?;
    std::fs::write(file.path(), brep).map_err(|e| e.to_string())?;
    of_file(file.path())
}

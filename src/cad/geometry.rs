use crate::cad::kernel::CadError;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{AssemblyId, BodyId, CadObjectId, EdgeId, FaceId, MeshId, VertexId};
use glam::DVec3;
use opencascade::primitives::Shape;
use std::path::PathBuf;

/// Exact CAD document: B-Rep is preserved as BREP text for the whole session.
/// Rendering meshes are linked by IDs only — they never replace this data.
#[derive(Debug, serde::Serialize, serde::Deserialize)]
pub struct CadDocument {
    pub source_path: PathBuf,
    /// blake3 and size of the file as it was read ([`crate::cam::project::file_fingerprint`]):
    /// tells a file changed since then.
    #[serde(default)]
    pub source_fingerprint: Option<(String, u64)>,
    pub root_id: CadObjectId,
    pub root_shape_type: CadShapeKind,
    pub assemblies: Vec<CadAssembly>,
    pub bodies: Vec<CadBody>,
    pub bounding_box: Option<Aabb>,
    /// Exact root B-Rep (serialized). Live OCCT handles are not kept in the UI.
    pub(crate) occt_root: OcctShapeHandle,
}

/// Exact B-Rep stored as BREP text so we do not keep live `TopoDS_Shape`
/// handles across the egui/wgpu frame loop (OCCT is not safe to own there).
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub struct OcctShapeHandle {
    brep_text: String,
    /// See [`Self::calc_mesh`]; shared by the copies of this handle.
    /// The import worker hands it over with the document.
    #[serde(default, with = "calc_mesh_cell")]
    calc: CalcMeshCell,
}

type CalcMeshResult = Result<std::sync::Arc<crate::cad::calc_mesh::CalcMesh>, String>;
type CalcMeshCell = std::sync::Arc<std::sync::OnceLock<CalcMeshResult>>;

/// The mesh when it is made already; an error is not kept (asked again).
mod calc_mesh_cell {
    use super::{CalcMeshCell, CalcMeshResult};
    use crate::cad::calc_mesh::CalcMesh;
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    pub fn serialize<S: Serializer>(cell: &CalcMeshCell, s: S) -> Result<S::Ok, S::Error> {
        let made: Option<&CalcMesh> = cell.get().and_then(|m: &CalcMeshResult| m.as_deref().ok());
        made.serialize(s)
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<CalcMeshCell, D::Error> {
        let cell = CalcMeshCell::default();
        if let Some(m) = Option::<CalcMesh>::deserialize(d)? {
            let _ = cell.set(Ok(std::sync::Arc::new(m)));
        }
        Ok(cell)
    }
}

impl OcctShapeHandle {
    pub fn from_shape(shape: &Shape) -> Result<Self, CadError> {
        let dir = tempfile::tempdir().map_err(|e| CadError::Other(e.to_string()))?;
        let path = dir.path().join("shape.brep");
        shape
            .write_brep_text(&path)
            .map_err(|e| CadError::Other(e.to_string()))?;
        let brep_text =
            std::fs::read_to_string(&path).map_err(|e| CadError::Other(e.to_string()))?;
        Ok(Self { brep_text, calc: Default::default() })
    }

    pub fn to_shape(&self) -> Result<Shape, CadError> {
        let dir = tempfile::tempdir().map_err(|e| CadError::Other(e.to_string()))?;
        let path = dir.path().join("shape.brep");
        std::fs::write(&path, &self.brep_text).map_err(|e| CadError::Other(e.to_string()))?;
        Shape::read_brep_text(&path).map_err(|e| CadError::Other(e.to_string()))
    }

    pub fn is_present(&self) -> bool {
        !self.brep_text.is_empty()
    }

    /// The body's calculation mesh ([`crate::cad::calc_mesh`]), made once;
    /// `Err`: why there is none.
    pub fn calc_mesh(&self) -> CalcMeshResult {
        self.calc.get_or_init(|| crate::cad::calc_mesh::of_text(&self.brep_text)).clone()
    }

    #[cfg(test)]
    pub(crate) fn has_calc_mesh(&self) -> bool {
        self.calc.get().is_some()
    }

    /// Another calculation mesh in its place (damaged meshes in tests).
    #[cfg(test)]
    pub(crate) fn set_calc_mesh(&mut self, mesh: CalcMeshResult) {
        self.calc = std::sync::Arc::new(std::sync::OnceLock::from(mesh));
    }

    /// Raw BREP text for OCCT sys helpers (surface classify, explode).
    pub fn brep_bytes(&self) -> &str {
        &self.brep_text
    }
}

impl std::fmt::Debug for OcctShapeHandle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "OcctShapeHandle(brep_bytes={})", self.brep_text.len())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum CadShapeKind {
    Solid,
    Compound,
    CompoundSolid,
    Shell,
    Face,
    Other,
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct CadAssembly {
    pub id: AssemblyId,
    pub name: String,
    pub child_body_ids: Vec<BodyId>,
    pub child_assembly_ids: Vec<AssemblyId>,
    pub bounding_box: Option<Aabb>,
}

#[derive(Debug, serde::Serialize, serde::Deserialize)]
pub struct CadBody {
    pub id: BodyId,
    pub name: String,
    pub assembly_id: Option<AssemblyId>,
    pub shape_kind: CadShapeKind,
    pub faces: Vec<CadFace>,
    pub edges: Vec<CadEdge>,
    pub vertices: Vec<CadVertex>,
    /// Aggregated mesh for the whole body (all faces).
    pub mesh_id: Option<MeshId>,
    pub bounding_box: Option<Aabb>,
    pub triangle_count: usize,
    pub vertex_count: usize,
    /// Surface area from tessellated mesh (exact OCCT face area when safe).
    pub surface_area: f64,
    /// Volume from closed triangle mesh when estimable; else `None`.
    pub volume: Option<f64>,
    /// Exact B-Rep for this body (solid / shell) — not replaced by meshes.
    pub(crate) occt_shape: OcctShapeHandle,
    /// Relief (an STL machined on its height map): the mesh; the B-Rep is
    /// then only a box round it. See [`crate::cad::relief`].
    #[serde(skip)]
    pub relief: Option<std::sync::Arc<crate::cad::relief::ReliefMesh>>,
}

/// Exact B-Rep surface class from OCCT `DynamicType` (Prompt 8 / Phase 47).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum CadSurfaceKind {
    #[default]
    Unknown,
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    BSpline,
    Other,
}

impl CadSurfaceKind {
    pub fn is_planar(self) -> bool {
        matches!(self, Self::Plane)
    }

    pub fn is_cylinder(self) -> bool {
        matches!(self, Self::Cylinder)
    }

    pub fn is_cone(self) -> bool {
        matches!(self, Self::Cone)
    }
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct CadFace {
    pub id: FaceId,
    pub body_id: BodyId,
    /// Index among faces of the body (stable order from OCCT explorer).
    pub local_index: u32,
    pub mesh_id: Option<MeshId>,
    pub bounding_box: Option<Aabb>,
    pub center: DVec3,
    pub normal: DVec3,
    pub area: f64,
    pub edge_ids: Vec<EdgeId>,
    pub triangle_count: usize,
    /// B-Rep surface kind (filled by [`crate::cad::surface_query`]).
    /// Skipped in bincode IPC — import worker ↔ GUI must stay layout-stable.
    #[serde(skip)]
    pub surface_kind: CadSurfaceKind,
    /// Point on plane for planar faces (OCCT Geom_Plane location), else None.
    #[serde(skip)]
    pub plane_origin: Option<DVec3>,
    /// Exact cylinder radius [mm] from `Geom_CylindricalSurface` when classified.
    #[serde(skip)]
    pub cylinder_radius: Option<f64>,
    /// Cylinder axis direction (unit).
    #[serde(skip)]
    pub cylinder_axis: Option<DVec3>,
    /// Face extent along cylinder axis [mm] (vertex projection).
    #[serde(skip)]
    pub cylinder_depth: Option<f64>,
    /// Cone semi-angle [rad] from `Geom_ConicalSurface` when classified.
    #[serde(skip)]
    pub cone_semi_angle: Option<f64>,
    /// Cone reference radius [mm] at the surface location.
    #[serde(skip)]
    pub cone_ref_radius: Option<f64>,
    /// Cone axis direction (unit) — distinct from face normal.
    #[serde(skip)]
    pub cone_axis: Option<DVec3>,
    /// Cone apex in world [mm].
    #[serde(skip)]
    pub cone_apex: Option<DVec3>,
    /// Cone location / reference point on axis [mm].
    #[serde(skip)]
    pub cone_location: Option<DVec3>,
    /// Axial span of the conical face [mm].
    #[serde(skip)]
    pub cone_depth: Option<f64>,
    /// Smallest radius on the conical face extent [mm].
    #[serde(skip)]
    pub cone_r_min: Option<f64>,
    /// Largest radius on the conical face extent [mm].
    #[serde(skip)]
    pub cone_r_max: Option<f64>,
    /// Cylinder faces only: whether the face's outward normal points away
    /// from the axis (an outer wall, convex) or towards it (a bore, concave);
    /// None when OCCT gave no exact cylinder.
    #[serde(skip)]
    pub cylinder_convex: Option<bool>,
}

/// M39 — how a B-Rep edge is drawn in the viewport (display only).
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum EdgeLineKind {
    /// Two faces meeting at an angle.
    Sharp,
    /// Two faces meeting tangentially (fillet boundary, plane tangent to a cylinder).
    Smooth,
    /// A face meeting itself (cylinder seam) — not drawn.
    Seam,
    /// Boundary of a single face (open shell).
    Free,
}

impl EdgeLineKind {
    pub fn from_code(c: i32) -> Self {
        match c {
            0 => Self::Sharp,
            1 => Self::Smooth,
            2 => Self::Seam,
            _ => Self::Free,
        }
    }

    pub fn is_drawn(self) -> bool {
        !matches!(self, Self::Seam)
    }
}

/// M39 — one B-Rep edge as a polyline on the display mesh nodes.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct EdgeLine {
    pub kind: EdgeLineKind,
    pub points: Vec<DVec3>,
    /// 0-based B-Rep edge index (TopExp::MapShapes order); -1 unknown.
    #[serde(default = "unknown_edge_index")]
    pub edge_index: i32,
    /// Adjacent faces as `CadFace::local_index`.
    #[serde(default)]
    pub faces: Vec<u32>,
}

fn unknown_edge_index() -> i32 {
    -1
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct CadEdge {
    pub id: EdgeId,
    pub body_id: BodyId,
    pub local_index: u32,
    pub start: DVec3,
    pub end: DVec3,
    pub curve_type: CadCurveType,
    pub vertex_ids: Vec<VertexId>,
    /// Exact circle radius [mm] when `curve_type == Circle` (from OCCT).
    /// Skipped in bincode IPC — filled by [`crate::cad::topology_query`] after import.
    #[serde(skip)]
    pub circle_radius: Option<f64>,
    /// Circle center in world [mm].
    #[serde(skip)]
    pub circle_center: Option<DVec3>,
    /// Circle axis / plane normal (unit).
    #[serde(skip)]
    pub circle_axis: Option<DVec3>,
    /// Mid-parameter sample on the edge (arc sense / full-circle check).
    #[serde(skip)]
    pub arc_mid: Option<DVec3>,
    /// Ellipse major half-axis [mm] when `curve_type == Ellipse`.
    #[serde(skip)]
    pub ellipse_major: Option<f64>,
    /// Ellipse minor half-axis [mm].
    #[serde(skip)]
    pub ellipse_minor: Option<f64>,
    /// Ellipse major-axis direction (unit).
    #[serde(skip)]
    pub ellipse_major_dir: Option<DVec3>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum CadCurveType {
    Line,
    Circle,
    Ellipse,
    Hyperbola,
    Parabola,
    Bezier,
    BSpline,
    Offset,
    Other,
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct CadVertex {
    pub id: VertexId,
    pub body_id: BodyId,
    pub local_index: u32,
    pub position: DVec3,
}

/// Tessellated render mesh derived from CAD — separate from B-Rep.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct RenderMeshData {
    pub id: MeshId,
    pub cad_body_id: BodyId,
    /// `Some` when this mesh represents a single face; `None` for whole-body mesh.
    pub cad_face_id: Option<FaceId>,
    pub vertices: Vec<DVec3>,
    pub normals: Vec<DVec3>,
    pub indices: Vec<u32>,
}

impl CadDocument {
    pub fn face_count(&self) -> usize {
        self.bodies.iter().map(|b| b.faces.len()).sum()
    }

    pub fn edge_count(&self) -> usize {
        self.bodies.iter().map(|b| b.edges.len()).sum()
    }

    pub fn brep_vertex_count(&self) -> usize {
        self.bodies.iter().map(|b| b.vertices.len()).sum()
    }

    pub fn triangle_count(&self) -> usize {
        self.bodies.iter().map(|b| b.triangle_count).sum()
    }

    pub fn find_body(&self, id: BodyId) -> Option<&CadBody> {
        self.bodies.iter().find(|b| b.id == id)
    }
}

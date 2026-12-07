use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{BodyId, CadObjectId, MaterialId, MeshId, ToolpathId};
use crate::scene::transform::Transform3;

/// Extensible object classes for later CNC / CAM use.
/// Scene stays independent of OCCT and wgpu — new kinds can be added
/// without changing the graph structure.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum ObjectKind {
    Assembly,
    Part,
    Solid,
    Workpiece,
    Stock,
    FinishedPart,
    CuttingTool,
    ToolHolder,
    Toolpath,
    Fixture,
    MachineTable,
    MachineComponent,
    Jig,
    RemainingStock,
    MachiningResult,
    Other,
}

impl ObjectKind {
    pub fn display_name(self) -> &'static str {
        match self {
            Self::Assembly => t!("scene.kind.assembly"),
            Self::Part => t!("scene.kind.part"),
            Self::Solid => t!("scene.kind.solid"),
            Self::Workpiece => t!("scene.kind.workpiece"),
            Self::Stock => t!("scene.kind.stock"),
            Self::FinishedPart => t!("scene.kind.finished_part"),
            Self::CuttingTool => t!("scene.kind.cutting_tool"),
            Self::ToolHolder => t!("scene.kind.tool_holder"),
            Self::Toolpath => t!("scene.kind.toolpath"),
            Self::Fixture => t!("scene.kind.fixture"),
            Self::MachineTable => t!("scene.kind.machine_table"),
            Self::MachineComponent => t!("scene.kind.machine_component"),
            Self::Jig => t!("scene.kind.jig"),
            Self::RemainingStock => t!("scene.kind.remaining_stock"),
            Self::MachiningResult => t!("scene.kind.machining_result"),
            Self::Other => t!("scene.kind.other"),
        }
    }

    /// Viewport left-click may select this kind (machine table is never pickable).
    pub fn selectable(self) -> bool {
        !matches!(
            self,
            Self::MachineTable
                | Self::MachineComponent
                | Self::Toolpath
                | Self::CuttingTool
                | Self::ToolHolder
                | Self::RemainingStock
        )
    }

    /// May be dragged on the table plane (XY) with the left mouse button.
    pub fn movable_on_table(self) -> bool {
        matches!(
            self,
            Self::Assembly | Self::Part | Self::Solid | Self::Workpiece | Self::FinishedPart
        )
    }
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct SceneObject {
    pub id: CadObjectId,
    pub name: String,
    pub kind: ObjectKind,
    /// Reference into CAD layer (exact B-Rep). Optional for pure scene objects
    /// (tools, fixtures, machine parts added later).
    pub cad_body_id: Option<BodyId>,
    /// Reference into render-mesh store (display only).
    pub mesh_id: Option<MeshId>,
    pub material_id: Option<MaterialId>,
    /// Reference into CAM session toolpaths (display polyline).
    #[serde(default)]
    pub toolpath_id: Option<ToolpathId>,
    /// Local transform relative to parent.
    pub transform: Transform3,
    /// Local visibility flag (combined with ancestors for effective visibility).
    pub visible: bool,
    pub selected: bool,
    pub bounding_box: Option<Aabb>,
    pub parent: Option<CadObjectId>,
    pub children: Vec<CadObjectId>,
}

impl SceneObject {
    pub fn new(id: CadObjectId, name: impl Into<String>, kind: ObjectKind) -> Self {
        Self {
            id,
            name: name.into(),
            kind,
            cad_body_id: None,
            mesh_id: None,
            material_id: None,
            toolpath_id: None,
            transform: Transform3::identity(),
            visible: true,
            selected: false,
            bounding_box: None,
            parent: None,
            children: vec![],
        }
    }

    pub fn with_cad_body(mut self, body_id: BodyId) -> Self {
        self.cad_body_id = Some(body_id);
        self
    }

    pub fn with_mesh(mut self, mesh_id: MeshId) -> Self {
        self.mesh_id = Some(mesh_id);
        self
    }

    pub fn with_material(mut self, material_id: MaterialId) -> Self {
        self.material_id = Some(material_id);
        self
    }

    pub fn with_toolpath(mut self, toolpath_id: ToolpathId) -> Self {
        self.toolpath_id = Some(toolpath_id);
        self
    }

    pub fn with_transform(mut self, transform: Transform3) -> Self {
        self.transform = transform;
        self
    }

    pub fn with_bounds(mut self, bb: Option<Aabb>) -> Self {
        self.bounding_box = bb;
        self
    }

    pub fn with_parent(mut self, parent: CadObjectId) -> Self {
        self.parent = Some(parent);
        self
    }
}

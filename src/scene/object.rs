use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{BodyId, CadObjectId, MaterialId, MeshId, ToolpathId};
use crate::scene::transform::Transform3;

/// What a body of the imported file is for the machining. The one place that
/// decides which checks it takes part in; [`ObjectKind`] only says what an
/// object of the scene is drawn as.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum BodyRole {
    /// Finished part: no tool may cut into it.
    FinishedPart,
    /// Raw stock: may be cut away.
    Stock,
    /// Clamping: nothing may touch it.
    Fixture,
    /// Drawing aid: no obstacle, no material.
    Reference,
    /// Nobody said yet: guarded like the finished part, and no NC program.
    Unclassified,
}

impl BodyRole {
    pub const ALL: [Self; 5] = [Self::FinishedPart, Self::Stock, Self::Fixture, Self::Reference, Self::Unclassified];

    /// Checked against cutting. A body nobody classified is no free space.
    pub fn is_part(self) -> bool {
        matches!(self, Self::FinishedPart | Self::Unclassified)
    }

    /// The role of the bodies of a fresh import: a single body is the part;
    /// which of several is what, only the user knows.
    pub fn of_import(bodies: usize) -> Self {
        if bodies > 1 { Self::Unclassified } else { Self::FinishedPart }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::FinishedPart => t!("roles.finished_part"),
            Self::Stock => t!("roles.stock"),
            Self::Fixture => t!("roles.fixture"),
            Self::Reference => t!("roles.reference"),
            Self::Unclassified => t!("roles.unclassified"),
        }
    }

    pub fn tip(self) -> &'static str {
        match self {
            Self::FinishedPart => t!("roles.finished_part_tip"),
            Self::Stock => t!("roles.stock_tip"),
            Self::Fixture => t!("roles.fixture_tip"),
            Self::Reference => t!("roles.reference_tip"),
            Self::Unclassified => t!("roles.unclassified_tip"),
        }
    }
}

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
    /// Role of an imported body; `None`: what its kind says
    /// ([`SceneObject::body_role`]).
    #[serde(default)]
    pub role: Option<BodyRole>,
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
            role: None,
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

    pub fn with_role(mut self, role: BodyRole) -> Self {
        self.role = Some(role);
        self
    }

    /// Its role in the machining: the one given, else after its kind — a
    /// model body without one is the finished part. `None` for tools, paths,
    /// machine and drawings of the program.
    pub fn body_role(&self) -> Option<BodyRole> {
        match self.kind {
            ObjectKind::Assembly
            | ObjectKind::Part
            | ObjectKind::Solid
            | ObjectKind::Workpiece
            | ObjectKind::FinishedPart
            | ObjectKind::Other => Some(self.role.unwrap_or(BodyRole::FinishedPart)),
            ObjectKind::Stock => Some(BodyRole::Stock),
            ObjectKind::Fixture | ObjectKind::Jig => Some(BodyRole::Fixture),
            ObjectKind::CuttingTool
            | ObjectKind::ToolHolder
            | ObjectKind::Toolpath
            | ObjectKind::MachineTable
            | ObjectKind::MachineComponent
            | ObjectKind::RemainingStock
            | ObjectKind::MachiningResult => None,
        }
    }

    /// Part of what the checks guard ([`BodyRole::is_part`]).
    pub fn is_part(&self) -> bool {
        self.body_role().is_some_and(BodyRole::is_part)
    }

    /// A body known to be the finished part (the target of the comparison).
    pub fn is_finished_body(&self) -> bool {
        self.kind != ObjectKind::Assembly
            && self.body_role() == Some(BodyRole::FinishedPart)
            && (self.cad_body_id.is_some() || self.kind == ObjectKind::Workpiece)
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

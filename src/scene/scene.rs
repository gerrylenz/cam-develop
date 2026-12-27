//! Independent scene graph — not tied to OCCT or wgpu.

use crate::cad::geometry::RenderMeshData;
use crate::scene::hierarchy::{ancestors, descendants};
use crate::scene::material::Material;
use crate::scene::object::{BodyRole, ObjectKind, SceneObject};
use crate::scene::object_id::{CadObjectId, MaterialId, MeshId};
use crate::scene::transform::Transform3;
use glam::DMat4;
use std::collections::HashMap;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SceneError {
    Missing(CadObjectId),
    Duplicate(CadObjectId),
    Cycle,
    InvalidParent(CadObjectId),
    /// M59 — a domain rule refused the object (reason for the user).
    Rejected(String),
}

impl std::fmt::Display for SceneError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Missing(id) => write!(f, "scene object {} not found", id.0),
            Self::Duplicate(id) => write!(f, "scene object {} already exists", id.0),
            Self::Cycle => write!(f, "parent assignment would create a cycle"),
            Self::InvalidParent(id) => write!(f, "invalid parent {}", id.0),
            Self::Rejected(reason) => write!(f, "{reason}"),
        }
    }
}

impl std::error::Error for SceneError {}

/// Objects drawn `by` [mm] beside their place; red where they must not lie.
#[derive(Debug, Clone, PartialEq)]
pub struct ShownMoved {
    pub objects: Vec<CadObjectId>,
    pub by: glam::DVec3,
    pub wrong: bool,
}

#[derive(Debug, Default, Clone, serde::Serialize, serde::Deserialize)]
pub struct Scene {
    pub objects: Vec<SceneObject>,
    #[serde(skip)]
    index: HashMap<CadObjectId, usize>,
    pub materials: HashMap<MaterialId, Material>,
    pub render_meshes: HashMap<MeshId, RenderMeshData>,
    /// M39 — B-Rep edge lines per body mesh (display only; absent → triangle wireframe).
    #[serde(default)]
    pub edge_lines: HashMap<MeshId, Vec<crate::cad::geometry::EdgeLine>>,
    /// M44c — optional per-vertex colours (multiplied with the material
    /// albedo); absent → white. Display only, not saved.
    #[serde(skip)]
    pub mesh_colors: HashMap<MeshId, Vec<[f32; 4]>>,
    /// Further meshes drawn with the object of a mesh: the rest material all
    /// round a rotary axis is made in patches, so that a small change is a
    /// small upload. Display only, not saved.
    #[serde(skip)]
    pub mesh_patches: HashMap<MeshId, Vec<MeshId>>,
    /// M50 — B-Rep faces drawn orange over the part (marked feature).
    /// Display only, not saved; the GPU uploads only these per-face meshes.
    #[serde(skip)]
    pub highlight_faces: Vec<crate::scene::object_id::FaceId>,
    /// Faces of the feature under the pointer, drawn light orange (like the
    /// chain preview). Display only, not saved.
    #[serde(skip)]
    pub hover_faces: Vec<crate::scene::object_id::FaceId>,
    /// Objects drawn beside their place (a part being dragged). Display
    /// only, not saved.
    #[serde(skip)]
    pub shown_moved: Option<ShownMoved>,
    pub selection: Vec<CadObjectId>,
    pub root_ids: Vec<CadObjectId>,
}

impl Scene {
    /// The part's bodies (not stock, tools, machine).
    pub fn model_object_ids(&self) -> Vec<CadObjectId> {
        use crate::scene::object::ObjectKind as K;
        self.objects
            .iter()
            .filter(|o| matches!(o.kind, K::Solid | K::Part | K::Workpiece | K::FinishedPart | K::Assembly | K::Other) && o.cad_body_id.is_some())
            .map(|o| o.id)
            .collect()
    }

    /// The objects of the part the machining makes: [`Self::model_object_ids`]
    /// without the bodies that are stock, fixture or reference. The box of an
    /// assembly that holds such a body is not the part's.
    pub fn part_object_ids(&self) -> Vec<CadObjectId> {
        use crate::scene::object::ObjectKind as K;
        self.objects
            .iter()
            .filter(|o| o.is_part())
            .filter(|o| o.kind != K::Assembly || !self.subtree_ids(o.id).iter().any(|i| self.get(*i).is_some_and(|c| !c.is_part())))
            .map(|o| o.id)
            .collect()
    }

    /// The bodies of the part ([`Self::model_object_ids`] that are part).
    pub fn part_body_ids(&self) -> Vec<CadObjectId> {
        let part = self.part_object_ids();
        self.model_object_ids().into_iter().filter(|id| part.contains(id)).collect()
    }

    /// What a stock made by the program takes in: the part and the bodies
    /// that are raw stock.
    pub fn stock_source_ids(&self) -> Vec<CadObjectId> {
        let mut ids = self.part_object_ids();
        ids.extend(self.bodies_with_role(BodyRole::Stock));
        ids
    }

    /// The imported bodies that were given `role`.
    pub fn bodies_with_role(&self, role: BodyRole) -> Vec<CadObjectId> {
        self.objects.iter().filter(|o| o.cad_body_id.is_some() && o.role == Some(role)).map(|o| o.id).collect()
    }

    /// Bodies that are not the part: nothing is machined on them.
    pub fn unmachined_bodies(&self) -> std::collections::HashSet<crate::scene::object_id::BodyId> {
        self.objects.iter().filter(|o| !o.is_part()).filter_map(|o| o.cad_body_id).collect()
    }

    /// Give a body its role; it is drawn like what it is.
    pub fn set_body_role(&mut self, id: CadObjectId, role: BodyRole) {
        use crate::scene::object::ObjectKind as K;
        let Some(o) = self.get_mut(id) else { return };
        if o.role == Some(role) {
            return;
        }
        let was = o.body_role();
        o.role = Some(role);
        let look = |r: Option<BodyRole>, kind: K| match r {
            Some(BodyRole::Stock) => Self::default_material_for(K::Stock),
            Some(BodyRole::Fixture) => Self::default_material_for(K::Fixture),
            Some(BodyRole::Reference) => Self::default_material_for(K::Assembly),
            _ => Self::default_material_for(kind),
        };
        if look(was, o.kind) != look(Some(role), o.kind) {
            o.material_id = Some(look(Some(role), o.kind));
        }
    }

    /// The top-level objects of the model (each once): the whole workpiece.
    pub fn model_root_ids(&self) -> Vec<CadObjectId> {
        let mut roots: Vec<_> = Vec::new();
        for id in self.model_object_ids() {
            let mut r = id;
            while let Some(p) = self.get(r).and_then(|o| o.parent) {
                r = p;
            }
            if !roots.contains(&r) {
                roots.push(r);
            }
        }
        roots
    }

    pub fn new() -> Self {
        Self::default()
    }

    pub fn ensure_default_materials(&mut self) {
        let presets = [
            Material::metal_gray(MaterialId(1)),
            Material::assembly_dim(MaterialId(2)),
            Material::stock(MaterialId(3)),
            Material::tool(MaterialId(4)),
            Material::highlight(MaterialId(5)),
            Material::remaining_stock(MaterialId(6)),
            Material::machine_table(MaterialId(7)),
            Material::fixture(MaterialId(8)),
            Material::aluminium(MaterialId(9)),
            Material::rest_compare(MaterialId(10)),
        ];
        for m in presets {
            self.materials.entry(m.id).or_insert(m);
        }
    }

    pub fn default_material_for(kind: ObjectKind) -> MaterialId {
        match kind {
            ObjectKind::Assembly => MaterialId(2),
            ObjectKind::Stock => MaterialId(3),
            ObjectKind::Workpiece => MaterialId(9),
            ObjectKind::RemainingStock => MaterialId(6),
            ObjectKind::CuttingTool | ObjectKind::ToolHolder | ObjectKind::Toolpath => {
                MaterialId(4)
            }
            ObjectKind::MachineTable | ObjectKind::MachineComponent => MaterialId(7),
            ObjectKind::Fixture | ObjectKind::Jig => MaterialId(8),
            _ => MaterialId(1),
        }
    }

    /// Rebuild lookup tables after deserialize / IPC load.
    pub fn reindex(&mut self) {
        self.rebuild_index();
    }

    fn rebuild_index(&mut self) {
        self.index.clear();
        for (i, obj) in self.objects.iter().enumerate() {
            self.index.insert(obj.id, i);
        }
        self.root_ids = self
            .objects
            .iter()
            .filter(|o| o.parent.is_none())
            .map(|o| o.id)
            .collect();
    }

    pub fn get(&self, id: CadObjectId) -> Option<&SceneObject> {
        self.index.get(&id).map(|&i| &self.objects[i])
    }

    pub fn get_mut(&mut self, id: CadObjectId) -> Option<&mut SceneObject> {
        let i = *self.index.get(&id)?;
        Some(&mut self.objects[i])
    }

    /// Insert an object. If `parent` is set, registers as child of that parent.
    pub fn add(&mut self, mut object: SceneObject) -> Result<CadObjectId, SceneError> {
        if self.index.contains_key(&object.id) {
            return Err(SceneError::Duplicate(object.id));
        }
        if object.material_id.is_none() {
            self.ensure_default_materials();
            object.material_id = Some(Self::default_material_for(object.kind));
        }
        let parent = object.parent;
        let id = object.id;
        self.objects.push(object);
        self.rebuild_index();
        if let Some(pid) = parent {
            self.attach_child(pid, id)?;
        }
        Ok(id)
    }

    fn attach_child(&mut self, parent: CadObjectId, child: CadObjectId) -> Result<(), SceneError> {
        if parent == child {
            return Err(SceneError::Cycle);
        }
        if ancestors(self, parent).contains(&child) {
            return Err(SceneError::Cycle);
        }
        {
            let p = self
                .get_mut(parent)
                .ok_or(SceneError::InvalidParent(parent))?;
            if !p.children.contains(&child) {
                p.children.push(child);
            }
        }
        if let Some(c) = self.get_mut(child) {
            c.parent = Some(parent);
        }
        self.rebuild_index();
        Ok(())
    }

    #[cfg(test)]
    pub fn set_parent(
        &mut self,
        child: CadObjectId,
        new_parent: Option<CadObjectId>,
    ) -> Result<(), SceneError> {
        let old_parent = self.get(child).ok_or(SceneError::Missing(child))?.parent;
        if old_parent == new_parent {
            return Ok(());
        }
        // Validate before mutating — otherwise ancestors() can loop on a half-written cycle.
        if let Some(np) = new_parent {
            if np == child {
                return Err(SceneError::Cycle);
            }
            if !self.index.contains_key(&np) {
                return Err(SceneError::InvalidParent(np));
            }
            if ancestors(self, np).contains(&child) || np == child {
                return Err(SceneError::Cycle);
            }
        }
        if let Some(op) = old_parent {
            if let Some(p) = self.get_mut(op) {
                p.children.retain(|c| *c != child);
            }
        }
        if let Some(c) = self.get_mut(child) {
            c.parent = new_parent;
        }
        if let Some(np) = new_parent {
            if let Some(p) = self.get_mut(np) {
                if !p.children.contains(&child) {
                    p.children.push(child);
                }
            }
        }
        self.rebuild_index();
        Ok(())
    }

    pub fn set_visible(&mut self, id: CadObjectId, visible: bool) -> Result<(), SceneError> {
        self.get_mut(id).ok_or(SceneError::Missing(id))?.visible = visible;
        Ok(())
    }

    pub fn set_transform(
        &mut self,
        id: CadObjectId,
        transform: Transform3,
    ) -> Result<(), SceneError> {
        self.get_mut(id).ok_or(SceneError::Missing(id))?.transform = transform;
        Ok(())
    }

    /// Remove an object and detach from parent; children become roots.
    pub fn remove(&mut self, id: CadObjectId) -> Result<(), SceneError> {
        let obj = self.get(id).ok_or(SceneError::Missing(id))?.clone();
        if let Some(parent) = obj.parent {
            if let Some(p) = self.get_mut(parent) {
                p.children.retain(|c| *c != id);
            }
        }
        for child in obj.children {
            if let Some(c) = self.get_mut(child) {
                c.parent = None;
            }
        }
        self.objects.retain(|o| o.id != id);
        self.selection.retain(|s| *s != id);
        self.rebuild_index();
        Ok(())
    }

    pub fn set_material(
        &mut self,
        id: CadObjectId,
        material_id: MaterialId,
    ) -> Result<(), SceneError> {
        self.get_mut(id).ok_or(SceneError::Missing(id))?.material_id = Some(material_id);
        Ok(())
    }

    /// Effective visibility: object and all ancestors must be visible.
    pub fn is_effectively_visible(&self, id: CadObjectId) -> bool {
        let Some(obj) = self.get(id) else {
            return false;
        };
        if !obj.visible {
            return false;
        }
        ancestors(self, id)
            .into_iter()
            .all(|aid| self.get(aid).map(|o| o.visible).unwrap_or(false))
    }

    /// World transform = parent_world ∘ local.
    pub fn world_transform(&self, id: CadObjectId) -> Option<Transform3> {
        let obj = self.get(id)?;
        let mut chain = ancestors(self, id);
        chain.reverse(); // root → … → parent
        let mut world = Transform3::identity();
        for aid in chain {
            world = world.mul(&self.get(aid)?.transform);
        }
        Some(world.mul(&obj.transform))
    }

    pub fn world_matrix(&self, id: CadObjectId) -> Option<DMat4> {
        self.world_transform(id).map(|t| t.matrix())
    }

    /// Where the object is drawn ([`Self::shown_moved`]).
    pub fn shown_matrix(&self, id: CadObjectId) -> DMat4 {
        let world = self.world_matrix(id).unwrap_or(DMat4::IDENTITY);
        match &self.shown_moved {
            Some(m) if m.objects.contains(&id) => DMat4::from_translation(m.by) * world,
            _ => world,
        }
    }

    pub fn selected_object(&self) -> Option<&SceneObject> {
        let id = *self.selection.first()?;
        self.get(id)
    }

    pub fn set_selection(&mut self, id: Option<CadObjectId>) {
        for obj in &mut self.objects {
            obj.selected = id == Some(obj.id);
        }
        self.selection = id.into_iter().collect();
    }

    pub fn toggle_selection_multi(&mut self, id: CadObjectId) {
        if let Some(pos) = self.selection.iter().position(|x| *x == id) {
            self.selection.remove(pos);
        } else {
            self.selection.push(id);
        }
        let selected = self.selection.clone();
        for obj in &mut self.objects {
            obj.selected = selected.contains(&obj.id);
        }
    }

    pub fn material_of(&self, id: CadObjectId) -> Option<&Material> {
        let mid = self.get(id)?.material_id?;
        self.materials.get(&mid)
    }

    pub fn visible_mesh_objects(&self) -> Vec<&SceneObject> {
        self.objects
            .iter()
            .filter(|o| o.mesh_id.is_some() && self.is_effectively_visible(o.id))
            .collect()
    }

    pub fn object_count(&self) -> usize {
        self.objects.len()
    }

    pub fn subtree_ids(&self, root: CadObjectId) -> Vec<CadObjectId> {
        let mut ids = vec![root];
        ids.extend(descendants(self, root));
        ids
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;

    fn sample_tree() -> (Scene, CadObjectId, CadObjectId, CadObjectId) {
        let mut scene = Scene::new();
        scene.ensure_default_materials();
        let root = CadObjectId(10);
        let child = CadObjectId(11);
        let leaf = CadObjectId(12);
        scene
            .add(SceneObject::new(root, "Asm", ObjectKind::Assembly))
            .unwrap();
        scene
            .add(
                SceneObject::new(child, "Part", ObjectKind::Part)
                    .with_parent(root)
                    .with_transform(Transform3::from_translation(dvec3(1.0, 0.0, 0.0))),
            )
            .unwrap();
        scene
            .add(
                SceneObject::new(leaf, "Solid", ObjectKind::Solid)
                    .with_parent(child)
                    .with_transform(Transform3::from_translation(dvec3(0.0, 2.0, 0.0))),
            )
            .unwrap();
        (scene, root, child, leaf)
    }

    #[test]
    fn world_transform_composes() {
        let (scene, _, _, leaf) = sample_tree();
        let world = scene.world_transform(leaf).unwrap();
        let p = world.transform_point(dvec3(0.0, 0.0, 0.0));
        assert!((p - dvec3(1.0, 2.0, 0.0)).length() < 1e-9);
    }

    #[test]
    fn visibility_inherits() {
        let (mut scene, root, child, leaf) = sample_tree();
        assert!(scene.is_effectively_visible(leaf));
        scene.set_visible(root, false).unwrap();
        assert!(!scene.is_effectively_visible(child));
        assert!(!scene.is_effectively_visible(leaf));
        scene.set_visible(root, true).unwrap();
        scene.set_visible(child, false).unwrap();
        assert!(scene.is_effectively_visible(root));
        assert!(!scene.is_effectively_visible(leaf));
    }

    #[test]
    fn materials_assigned_by_kind() {
        let (scene, root, child, _) = sample_tree();
        assert_eq!(scene.get(root).unwrap().material_id, Some(MaterialId(2)));
        assert_eq!(scene.get(child).unwrap().material_id, Some(MaterialId(1)));
        assert!(scene.material_of(root).is_some());
    }

    #[test]
    fn rejects_cycle() {
        let (mut scene, root, child, _) = sample_tree();
        let err = scene.set_parent(root, Some(child)).unwrap_err();
        assert_eq!(err, SceneError::Cycle);
    }

    #[test]
    fn multi_selection_toggle() {
        let (mut scene, root, child, leaf) = sample_tree();
        scene.set_selection(Some(root));
        assert_eq!(scene.selection, vec![root]);
        assert!(scene.get(root).unwrap().selected);
        scene.toggle_selection_multi(child);
        assert_eq!(scene.selection.len(), 2);
        assert!(scene.get(root).unwrap().selected);
        assert!(scene.get(child).unwrap().selected);
        assert!(!scene.get(leaf).unwrap().selected);
        scene.toggle_selection_multi(root);
        assert_eq!(scene.selection, vec![child]);
        assert!(!scene.get(root).unwrap().selected);
    }

    #[test]
    fn cnc_kinds_are_constructible() {
        let mut scene = Scene::new();
        for (i, kind) in [
            ObjectKind::Stock,
            ObjectKind::CuttingTool,
            ObjectKind::Toolpath,
            ObjectKind::Fixture,
            ObjectKind::MachineTable,
            ObjectKind::RemainingStock,
        ]
        .into_iter()
        .enumerate()
        {
            scene
                .add(SceneObject::new(
                    CadObjectId(100 + i as u64),
                    kind.display_name(),
                    kind,
                ))
                .unwrap();
        }
        assert_eq!(scene.object_count(), 6);
        assert_eq!(scene.root_ids.len(), 6);
    }
}

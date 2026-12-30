//! Stock, plate, jaws, zero and the part where it stands, as one state for
//! undo / redo (2026-12-21, step 3). They hang together: another stock lays
//! the part on the table anew, moves the zero and the jaws — so they are
//! kept and put back together, each exactly as it was (a value computed
//! again could differ in the last bit, and no path would fit it).

use super::*;
use crate::cad::geometry::RenderMeshData;
use crate::scene::object::BodyRole;

#[derive(Debug, Clone)]
pub struct Place {
    stock: Option<StockBox>,
    stock_reason: Option<String>,
    plate: Option<crate::cam::sacrificial_plate::SacrificialPlate>,
    /// Every object of the model, in its parent.
    parts: Vec<(CadObjectId, Transform3)>,
    /// The bodies' roles, with the look that goes with them.
    roles: Vec<(CadObjectId, Option<BodyRole>, Option<MaterialId>)>,
    /// Jaws (or the chuck's boxes) with their meshes.
    fixtures: Vec<(SceneObject, Option<RenderMeshData>)>,
    table: bool,
    wcs_origin: DVec3,
    zero_placed: bool,
    /// The safe plane stands above the stock; with the distance it had.
    clearance: (f64, f64),
}

impl CamSession {
    fn part_transforms(scene: &Scene) -> Vec<(CadObjectId, Transform3)> {
        let mut ids: Vec<_> = scene.model_root_ids().into_iter().flat_map(|r| scene.subtree_ids(r)).collect();
        ids.sort_unstable_by_key(|i| i.0);
        ids.dedup();
        ids.into_iter().filter_map(|i| Some((i, scene.get(i)?.transform))).collect()
    }

    fn table_present(&self, scene: &Scene) -> bool {
        self.machine_table_object.is_some_and(|id| scene.get(id).is_some())
    }

    pub fn place(&self, scene: &Scene) -> Place {
        Place {
            stock: self.stock.clone(),
            stock_reason: self.stock_aabb_fallback_reason.clone(),
            plate: self.plate,
            parts: Self::part_transforms(scene),
            roles: scene.objects.iter().filter(|o| o.cad_body_id.is_some()).map(|o| (o.id, o.role, o.material_id)).collect(),
            fixtures: self
                .fixture_objects
                .iter()
                .filter_map(|id| scene.get(*id))
                .map(|o| (o.clone(), o.mesh_id.and_then(|m| scene.render_meshes.get(&m)).cloned()))
                .collect(),
            table: self.table_present(scene),
            wcs_origin: self.wcs_origin,
            zero_placed: self.zero_placed,
            clearance: (self.clearance_z, self.clearance_offset),
        }
    }

    /// What [`Self::place`] holds, as a key (without the safe plane, a
    /// setting of its own).
    pub fn place_key(&self, scene: &Scene) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        serde_json::to_value(&self.stock).map(|v| v.to_string()).unwrap_or_default().hash(&mut h);
        format!("{:?}|{:?}|{}", self.plate, self.wcs_origin, self.table_present(scene)).hash(&mut h);
        let bits = |t: &Transform3| t.matrix().to_cols_array().map(f64::to_bits);
        for (id, t) in Self::part_transforms(scene) {
            (id.0, bits(&t), scene.get(id).and_then(|o| o.role)).hash(&mut h);
        }
        for o in self.fixture_objects.iter().filter_map(|id| scene.get(*id)) {
            bits(&o.transform).hash(&mut h);
            o.bounding_box.map(|b| [b.min.to_array(), b.max.to_array()].map(|a| a.map(f64::to_bits))).hash(&mut h);
        }
        h.finish()
    }

    /// Puts everything back where it was in `p`. A confirmed clamping is for
    /// what the user saw: none holds afterwards.
    pub fn put_place(&mut self, scene: &mut Scene, p: &Place) -> Result<(), String> {
        for (id, t) in &p.parts {
            if scene.get(*id).is_some_and(|o| o.transform != *t) {
                scene.set_transform(*id, *t).map_err(|e| e.to_string())?;
            }
        }
        for (id, role, material) in &p.roles {
            if let Some(o) = scene.get_mut(*id).filter(|o| o.role != *role) {
                (o.role, o.material_id) = (*role, *material);
            }
        }
        self.drop_fixtures(scene);
        self.plate = p.plate;
        if self.stock != p.stock {
            match &p.stock {
                Some(s) => {
                    self.bump_session_derivation_only();
                    self.pocket_diagnoses.clear();
                    self.pocket_export_ok.clear();
                    // (It held the part before: not refused.)
                    self.put_stock(scene, s.clone()).map_err(|e| e.to_string())?;
                    // Another distance entered since stays.
                    if p.clearance.1 == self.clearance_offset {
                        self.clearance_z = p.clearance.0;
                    }
                }
                None => self.clear_stock(scene),
            }
        }
        self.stock_aabb_fallback_reason = p.stock_reason.clone();
        self.wcs_origin = p.wcs_origin;
        self.zero_placed = p.zero_placed;
        for (object, mesh) in &p.fixtures {
            let mut o = object.clone();
            o.id = Self::alloc_scene_id(scene);
            o.visible = self.show_fixtures;
            o.selected = false;
            if let Some(m) = mesh {
                let id = MeshId(9_200_000 + self.ids.next());
                let mut m = m.clone();
                m.id = id;
                scene.render_meshes.insert(id, m);
                self.fixture_mesh_ids.push(id);
                o.mesh_id = Some(id);
            }
            let id = o.id;
            scene.add(o).map_err(|e| e.to_string())?;
            self.fixture_objects.push(id);
        }
        // The plate and the chuck go with the table.
        if p.table {
            self.add_machine_table(scene)?;
        } else {
            self.drop_table(scene);
            self.sync_plate(scene);
            self.sync_chuck_object(scene);
        }
        self.sync_work_envelope();
        self.sync_machine_visibility(scene);
        self.clamping.clear();
        self.clear_collision_diagnostic();
        self.invalidate_rest_material_comparison();
        self.machine_mesh_gpu_dirty = true;
        Ok(())
    }

    pub(super) fn drop_table(&mut self, scene: &mut Scene) {
        if let Some(id) = self.machine_table_object.take() {
            let _ = scene.remove(id);
        }
        if let Some(mid) = self.machine_table_mesh_id.take() {
            scene.render_meshes.remove(&mid);
            self.machine_mesh_gpu_dirty = true;
        }
    }

    pub(super) fn drop_fixtures(&mut self, scene: &mut Scene) {
        for id in self.fixture_objects.drain(..) {
            let _ = scene.remove(id);
        }
        for mid in self.fixture_mesh_ids.drain(..) {
            scene.render_meshes.remove(&mid);
            self.machine_mesh_gpu_dirty = true;
        }
    }
}

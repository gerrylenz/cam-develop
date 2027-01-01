//! Moving the workpiece, the stock and the zero point, and what has to follow a move.

use super::*;

impl CamSession {
    /// Shift the session WCS origin in XY (call together with feature/setup updates).
    pub fn translate_wcs_origin_xy(&mut self, dx: f64, dy: f64) {
        if dx.abs() < 1e-15 && dy.abs() < 1e-15 {
            return;
        }
        self.wcs_origin += glam::dvec3(dx, dy, 0.0);
    }

    /// Shift Rohteil + derived CAM geometry in XY with the workpiece (table stays fixed).
    pub fn translate_stock_xy(&mut self, scene: &mut Scene, dx: f64, dy: f64) {
        self.translate_stock(scene, glam::dvec3(dx, dy, 0.0));
    }

    /// Held on the rotary axis: the axis carries the part, not the table.
    pub fn held_on_axis(&self, engine: &CamEngine) -> bool {
        self.rotary_mount.is_some()
            || (matches!(engine.machine_kinematics.rotary, crate::cam::machine_kinematics::RotaryConfig::Configured(_))
                && !engine.machine_kinematics.part_off_axis)
    }

    /// The table stands fixed; the stock lies on it — on
    /// the sacrificial plate when there is one. A stock that does not: the
    /// whole workpiece (part, features, work offsets, stock) moves by the
    /// difference in Z, its paths are dropped and outdated (they were made for
    /// the old place). Not on the rotary axis (the chuck holds it). Returns the move.
    pub fn seat_on_table(&mut self, engine: &mut CamEngine, scene: &mut Scene) -> Option<f64> {
        if self.held_on_axis(engine) {
            return None;
        }
        let dz = self.stock_floor_z() - self.stock.as_ref()?.aabb.min.z;
        if dz.abs() < 1e-9 {
            return None;
        }
        self.translate_workpiece_z(engine, scene, dz);
        if !self.toolpaths.is_empty() {
            self.clear_toolpaths(scene);
            for op in &mut engine.operations {
                // With the notes that were about the path.
                let (path, note) = drop_path_results(op);
                if path.is_some() || note {
                    self.outdated_ops.insert(op.id);
                }
            }
        }
        Some(dz)
    }

    /// Move the whole workpiece in Z: the model's objects, the features of
    /// its bodies, work offsets and stock (`engine.workpiece_z` counts it).
    pub fn translate_workpiece_z(&mut self, engine: &mut CamEngine, scene: &mut Scene, dz: f64) {
        let delta = DVec3::Z * dz;
        // Every feature belongs to the workpiece: all move.
        let mut bodies: Vec<_> = engine.features.iter().map(|f| f.body_id).collect();
        bodies.dedup();
        for root in scene.model_root_ids() {
            if let Some(t) = scene.get(root).map(|o| o.transform) {
                let _ = scene.set_transform(root, Transform3::from_trs(t.translation() + delta, t.rotation(), t.scale()));
            }
        }
        engine.translate_features(&bodies, delta);
        engine.translate_wcs(delta);
        engine.workpiece_z += dz;
        self.wcs_origin += delta;
        self.translate_stock(scene, delta);
    }

    /// Shift Rohteil + derived CAM geometry with the workpiece (table stays fixed).
    pub fn translate_stock(&mut self, scene: &mut Scene, delta: DVec3) {
        if delta.length_squared() < 1e-30 {
            return;
        }
        let Some(stock) = self.stock.as_mut() else {
            return;
        };
        // Box and shape together: a bar's centre left behind made the chuck
        // jaws close onto its old place.
        stock.translate(delta);
        // Carved (and its mesh perhaps being built) at the old place.
        self.live_rest = None;

        if let Some(oid) = self.stock_object {
            if let Some(obj) = scene.get_mut(oid) {
                if let Some(bb) = obj.bounding_box.as_mut() {
                    bb.min += delta;
                    bb.max += delta;
                }
            }
        }

        for &oid in &self.fixture_objects {
            let Some(obj) = scene.get(oid) else {
                continue;
            };
            let t = obj.transform;
            let p = t.translation();
            let _ = scene.set_transform(
                oid,
                Transform3::from_trs(p + delta, t.rotation(), t.scale()),
            );
            // Its cached world box goes along.
            if let Some(bb) = scene.get_mut(oid).and_then(|o| o.bounding_box.as_mut()) {
                bb.min += delta;
                bb.max += delta;
            }
        }

        // The envelope is the machine's; the table stays.
        self.sync_work_envelope();

        if let Some(hf) = self.heightfield.as_mut() {
            hf.translate(delta);
        }
        // The safe plane stands above the stock: it moves with it.
        self.clearance_z += delta.z;
        self.sync_plate(scene);
        self.rebuild_occupancy();
        // Bounds translated → content fingerprint (quantized bounds) changes → miss.
        self.sync_octree_after_occupancy_change();

        if let Some(oid) = self.remaining_object {
            if let Some(obj) = scene.get(oid) {
                let t = obj.transform;
                let p = t.translation();
                let _ = scene.set_transform(
                    oid,
                    Transform3::from_trs(p + delta, t.rotation(), t.scale()),
                );
            }
        }
    }

    /// Snap Rohteil (+ envelope / fixtures / heightfield) to the workpiece world AABB.
    /// Corrects any drift after a table move; preserves the stock margin.
    pub fn realign_stock_to_workpiece(&mut self, scene: &mut Scene, root: CadObjectId) {
        if self.stock.is_none() {
            return;
        }
        let subtree = scene.subtree_ids(root);
        let parts = scene.part_object_ids();
        let cad_ids: Vec<CadObjectId> = subtree
            .into_iter()
            .filter(|&oid| {
                scene.get(oid).is_some_and(|o| {
                    o.cad_body_id.is_some()
                        || matches!(
                            o.kind,
                            ObjectKind::Workpiece
                                | ObjectKind::Part
                                | ObjectKind::Solid
                                | ObjectKind::FinishedPart
                                | ObjectKind::Assembly
                        )
                }) && parts.contains(&oid)
            })
            .collect();
        let Some(bb) = Self::union_cad_aabb(scene, &cad_ids) else {
            return;
        };
        // Raw blocks went with their parts; there is no one margin round all.
        if self.stock.as_ref().is_some_and(|s| s.blocks().is_some()) {
            return;
        }
        let margin = self.stock.as_ref().map(|s| s.margin).unwrap_or(0.0);
        let m = glam::DVec3::splat(margin.max(0.0));
        let mut new_aabb = Aabb {
            min: bb.min - m,
            max: bb.max + m,
        };
        if self.stock.as_ref().is_some_and(|s| s.bottom_flush) {
            new_aabb.min.z = bb.min.z;
        }
        if let Some(stock) = self.stock.as_mut() {
            stock.aabb = new_aabb;
        }
        if let Some(oid) = self.stock_object {
            if let Some(obj) = scene.get_mut(oid) {
                obj.bounding_box = Some(new_aabb);
                obj.transform = Transform3::identity();
            }
        }
        self.sync_work_envelope();
        let _ = self.add_machine_table(scene);
        if !self.fixture_objects.is_empty() {
            let _ = self.add_fixtures(scene);
        }
        self.rebuild_heightfield(true);
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
    }

    /// After the workpiece was moved on the table: realign stock, refresh WCS, regen toolpaths.
    ///
    /// Generated like „Bahnen“ — with the CAD document, so every check that
    /// needs the B-Rep runs (without it a refused path could come back).
    pub fn regenerate_after_workpiece_move(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
        moved_root: Option<CadObjectId>,
    ) -> Result<Option<String>, ToolpathGenError> {
        if let Some(root) = moved_root {
            self.realign_stock_to_workpiece(scene, root);
        }

        // Active setup → keep session WCS origin aligned with that frame.
        if let Some(id) = engine.selected_setup {
            if let Some((slot, frame)) = engine.setup(id).map(|s| (s.wcs_slot, s.frame)) {
                self.wcs_origin = frame.origin;
                engine.wcs.active = slot;
                *engine.wcs.frame_mut(slot) = frame;
            }
        }

        if self.toolpaths.is_empty() {
            return Ok(Some(t!(
                "session.wcs_after_move",
                x = format!("{:.2}", self.wcs_origin.x),
                y = format!("{:.2}", self.wcs_origin.y),
                z = format!("{:.2}", self.wcs_origin.z)
            )));
        }

        let replace = self.is_toolpath_placed_on_wcs() || self.auto_place_on_wcs;
        self.clear_toolpaths(scene);
        for op in &mut engine.operations {
            op.toolpath_id = None;
        }
        let msg = self.generate_planned_toolpaths_ex(engine, scene, doc)?;
        if replace {
            let _ = self.place_active_toolpath_on_wcs(scene);
        }
        self.rebuild_heightfield(true);
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        Ok(Some(t!(
            "session.wcs_paths_regenerated",
            x = format!("{:.2}", self.wcs_origin.x),
            y = format!("{:.2}", self.wcs_origin.y),
            z = format!("{:.2}", self.wcs_origin.z),
            msg = msg
        )))
    }

    /// Profil drehfräsen: the material the profile operations before `op`
    /// on its feature left (those with a current path); `None`: none.
    pub fn turned_stock_before(
        &self,
        engine: &CamEngine,
        op: crate::scene::object_id::OperationId,
        w: &crate::cam::wrap::WrapJob,
    ) -> Option<crate::cam::turning::TurnedStock> {
        use crate::cam::operations::OperationKind as K;
        let me = engine.operation(op)?;
        let end = engine.operation_order.iter().position(|id| *id == op)?;
        let earlier: Vec<(&Toolpath, crate::cam::turning::Cutter)> = engine.operation_order[..end]
            .iter()
            .filter_map(|id| engine.operation(*id))
            .filter(|o| o.enabled && o.kind == K::ProfileTurning && o.feature_id == me.feature_id && !self.outdated_ops.contains(&o.id))
            .filter_map(|o| {
                let tp = self.toolpaths.get(&o.toolpath_id?)?;
                Some((tp, crate::cam::turning::Cutter::of(self.tools.get(&o.tool_id?)?)?))
            })
            .collect();
        if earlier.is_empty() {
            return None;
        }
        crate::cam::turning::stock_after(w, &earlier).ok()
    }
}

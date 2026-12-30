//! The work coordinate system: setting it, placing paths on it, the work envelope and the machine zero in the scene.

use super::*;

impl CamSession {
    pub fn to_wcs(&self, world: glam::DVec3) -> glam::DVec3 {
        world - self.wcs_origin
    }

    /// The tool position the simulation bar shows for the path point `tip`:
    /// under the plasma the nozzle — the path runs the end of the arc, a
    /// torch's arc length (flute length) below it — else the tool tip; in
    /// work coordinates when the zero is shown.
    pub fn shown_tool_position(&self, tip: glam::DVec3) -> glam::DVec3 {
        let nozzle = self
            .active_tool_spec()
            .filter(|t| self.is_plasma() && t.kind == crate::cam::tool::ToolKind::PlasmaTorch)
            .map_or(0.0, |t| t.flute_length);
        let p = tip + glam::DVec3::Z * nozzle;
        if self.show_wcs { self.to_wcs(p) } else { p }
    }

    #[cfg(test)]
    pub fn set_wcs(&mut self, origin: glam::DVec3) {
        self.wcs_origin = origin;
    }

    pub fn reset_wcs(&mut self) {
        self.wcs_origin = glam::DVec3::ZERO;
    }

    /// WCS at selection AABB center (multi-select aware).
    pub fn set_wcs_from_selection(&mut self, scene: &Scene) -> Result<(), String> {
        let bb = Self::selection_world_aabb(scene)
            .ok_or_else(|| t!("session.no_selection_aabb").to_string())?;
        self.wcs_origin = bb.center();
        Ok(())
    }

    /// WCS at stock AABB minimum corner (typical fixture zero).
    pub fn set_wcs_from_stock_min(&mut self) -> Result<(), String> {
        let stock = self
            .stock
            .as_ref()
            .ok_or_else(|| t!("session.no_stock").to_string())?;
        self.wcs_origin = stock.aabb.min;
        Ok(())
    }

    /// Rohteil nodes the WCS can be put on (Vorbereiten): the 8 corners and 6
    /// face centres of a box stock; for a round stock the centres of top and
    /// bottom and the ±X / ±Y points of both rims.
    pub fn wcs_nodes(&self) -> Vec<glam::DVec3> {
        let Some(st) = &self.stock else {
            return Vec::new();
        };
        if let Some(blocks) = st.blocks() {
            return blocks.iter().flat_map(|b| Self::nodes_of(&b.stock)).collect();
        }
        Self::nodes_of(st)
    }

    pub(crate) fn nodes_of(st: &StockBox) -> Vec<glam::DVec3> {
        use glam::DVec3;
        if let crate::cam::stock::StockShape::Cylinder { center, radius, half_len, axis, .. } = st.shape {
            // End faces and four rim points each, about the stock's axis.
            let (e1, e2) = crate::cam::stock::cylinder_basis(axis);
            let mut v = Vec::new();
            for s in [-half_len, half_len] {
                let c = center + axis * s;
                v.push(c);
                for (dx, dy) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
                    v.push(c + e1 * (dx * radius) + e2 * (dy * radius));
                }
            }
            return v;
        }
        let (a, b) = (st.aabb.min, st.aabb.max);
        let c = (a + b) * 0.5;
        let mut v = Vec::new();
        for x in [a.x, b.x] {
            for y in [a.y, b.y] {
                for z in [a.z, b.z] {
                    v.push(DVec3::new(x, y, z));
                }
            }
        }
        v.extend([
            DVec3::new(a.x, c.y, c.z),
            DVec3::new(b.x, c.y, c.z),
            DVec3::new(c.x, a.y, c.z),
            DVec3::new(c.x, b.y, c.z),
            DVec3::new(c.x, c.y, a.z),
            DVec3::new(c.x, c.y, b.z),
        ]);
        v
    }

    /// Put the WCS origin at `origin` for every path: the session, every
    /// setup's frame (the export's G54 … zero, orientation kept) and their WCS
    /// slots, and the active slot; with a zero per raw block the same place on
    /// every block again.
    pub fn set_wcs_origin_everywhere(&mut self, engine: &mut CamEngine, origin: glam::DVec3) {
        self.wcs_origin = origin;
        engine.block_places.clear();
        let mut slots = vec![engine.wcs.active];
        for s in &mut engine.setups {
            s.frame.origin = origin;
            slots.push(s.wcs_slot);
        }
        for slot in slots {
            engine.wcs.frame_mut(slot).origin = origin;
        }
        // Drilling order starts at the work zero.
        engine.recompute_order();
    }

    /// A WCS set by hand applies to every path at once: set it everywhere
    /// ([`Self::set_wcs_origin_everywhere`]) and generate existing paths
    /// again (their start follows the WCS). Returns the status text.
    ///
    /// Generated like „Bahnen“ — with the CAD document, so every check that
    /// needs the B-Rep runs (without it a refused path could come back).
    pub fn apply_wcs(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
        origin: glam::DVec3,
    ) -> String {
        self.set_wcs_origin_everywhere(engine, origin);
        let head = t!(
            "session.wcs_set",
            x = format!("{:.2}", origin.x),
            y = format!("{:.2}", origin.y),
            z = format!("{:.2}", origin.z)
        );
        if self.toolpaths.is_empty() {
            return head;
        }
        let replace = self.is_toolpath_placed_on_wcs() || self.auto_place_on_wcs;
        self.clear_toolpaths(scene);
        for op in &mut engine.operations {
            op.toolpath_id = None;
        }
        let msg = match self.generate_planned_toolpaths_ex(engine, scene, doc) {
            Ok(m) => m,
            Err(e) => return t!("session.wcs_paths_error", head = head, e = e),
        };
        if replace {
            let _ = self.place_active_toolpath_on_wcs(scene);
        }
        self.rebuild_heightfield(true);
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        t!("session.wcs_paths_new", head = head, msg = msg)
    }

    /// The zero put on the raw stock's node `p` with a click. With a zero per
    /// block it counts for that block, the others keep theirs (`all`: for the
    /// same place of every block). Returns the status text.
    pub fn put_wcs_on_node(&mut self, engine: &mut CamEngine, scene: &mut Scene, doc: Option<&CadDocument>, p: glam::DVec3, all: bool) -> String {
        if all {
            return self.apply_wcs(engine, scene, doc, p);
        }
        let Some((k, slot)) = crate::cam::part_zero::put_on_block(engine, self.stock.as_ref(), p) else {
            return self.apply_wcs(engine, scene, doc, p);
        };
        let head = t!(
            "session.wcs_set_block",
            slot = slot.label(),
            x = format!("{:.2}", p.x),
            y = format!("{:.2}", p.y),
            z = format!("{:.2}", p.z)
        );
        // The first block's zero is the one the paths are ordered from; that
        // of another block changes nothing but the numbers in the program.
        if k > 0 {
            return head;
        }
        let places = engine.block_places.clone();
        let msg = self.apply_wcs(engine, scene, doc, p);
        engine.block_places = places;
        format!("{head} · {msg}")
    }

    /// WCS at stock AABB center.
    pub fn set_wcs_from_stock_center(&mut self) -> Result<(), String> {
        let stock = self
            .stock
            .as_ref()
            .ok_or_else(|| t!("session.no_stock").to_string())?;
        self.wcs_origin = stock.aabb.center();
        Ok(())
    }

    /// Translate active toolpath by `delta` (world). Updates scene AABB / HF.
    pub fn shift_active_toolpath(
        &mut self,
        scene: &mut Scene,
        delta: glam::DVec3,
    ) -> Result<(), String> {
        let id = self
            .active_toolpath
            .or_else(|| self.toolpaths.keys().next().copied())
            .ok_or_else(|| t!("session.no_toolpath").to_string())?;
        let Some(tp) = self.toolpaths.get_mut(&id) else {
            return Err(t!("session.path_not_found").into());
        };
        for p in &mut tp.points {
            p.position += delta;
        }
        // No longer the path its operation made.
        self.path_origins.remove(&id);
        self.path_made.remove(&id);
        let bb = tp.aabb();
        if let Some(&oid) = self.toolpath_objects.get(&id) {
            if let Some(obj) = scene.get_mut(oid) {
                obj.bounding_box = bb;
            }
        }
        self.active_toolpath = Some(id);
        self.clear_collision_diagnostic();
        self.rebuild_heightfield(false);
        Ok(())
    }

    /// NC was programmed in WCS: move path into world by adding WCS origin (Phase 37).
    /// Remembers the applied offset so **lösen** can undo exactly, even if WCS moves.
    pub fn place_active_toolpath_on_wcs(&mut self, scene: &mut Scene) -> Result<(), String> {
        if self.wcs_place_offset.is_some() {
            return Err(t!("session.path_already_on_wcs").into());
        }
        let origin = self.wcs_origin;
        if origin.length_squared() < 1e-18 {
            return Err(t!("session.wcs_is_world_zero").into());
        }
        self.shift_active_toolpath(scene, origin)?;
        self.wcs_place_offset = Some(origin);
        Ok(())
    }

    /// Undo the last **legen** using the stored offset (not the current WCS).
    pub fn unplace_active_toolpath_from_wcs(&mut self, scene: &mut Scene) -> Result<(), String> {
        let Some(offset) = self.wcs_place_offset.take() else {
            return Err(t!("session.path_not_placed_on_wcs").into());
        };
        self.shift_active_toolpath(scene, -offset)
    }

    pub fn is_toolpath_placed_on_wcs(&self) -> bool {
        self.wcs_place_offset.is_some()
    }

    /// Work envelope from the machine data (Setup → Arbeitsraum): the travel
    /// in machine coordinates, placed by the machine zero; independent of
    /// the stock. `None` while not entered.
    pub fn sync_work_envelope(&mut self) {
        let zero = self.machine_zero_in_scene();
        let entered_zero = self.tool_library.machine.machine_zero.is_some();
        self.work_envelope = self.tool_library.machine.work_envelope.filter(|w| w.is_valid()).map(|w| {
            let mut bb = w.in_machine(zero);
            // Without an entered machine zero the envelope starts on the
            // table top, not on the floor under the table.
            if !entered_zero {
                bb.min.z = bb.min.z.max(if self.table_shown() { self.table_top().z } else { 0.0 });
            }
            bb
        });
        // Tests: the table under a stock on the axis carries the envelope.
        #[cfg(test)]
        if self.test_table_under_stock {
            let z = DVec3::Z * self.table_aabb().max.z;
            if let Some(e) = self.work_envelope.as_mut() {
                e.min += z;
                e.max += z;
            }
        }
    }

    /// Where the machine zero (X0 Y0 Z0, G53) lies in the scene: as entered
    /// in Setup, else the origin: the table's corner on the machine floor.
    pub fn machine_zero_in_scene(&self) -> DVec3 {
        match self.tool_library.machine.machine_zero {
            Some(z) => self.table_corner() + DVec3::from(z),
            None if self.table_at_zero => DVec3::ZERO,
            None => DVec3::new(0.0, 0.0, -self.shown_table_height()),
        }
    }

    /// The table's front left corner on its underside (scene), which the
    /// machine zero is measured from. The scene's origin; under plasma, where
    /// no table is shown, that is the middle of the table's top (plates are
    /// laid and the chuck is measured there). The table's height only takes
    /// itself out of the entered Z again: the setup window shows Z from where
    /// the plate lies.
    pub fn table_corner(&self) -> DVec3 {
        if self.is_plasma() {
            let s = self.table_size();
            -DVec3::new(0.5 * s.x, 0.5 * s.y, s.z)
        } else {
            DVec3::ZERO
        }
    }

    /// Height of the table that is shown (it takes that much of the
    /// envelope's Z); 0 without one — plasma, or switched off.
    pub fn shown_table_height(&self) -> f64 {
        if self.table_shown() {
            self.table_size().z
        } else {
            0.0
        }
    }
}

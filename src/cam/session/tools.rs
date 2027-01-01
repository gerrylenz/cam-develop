//! Tools of the session: the library, their scene objects, holders, the pose of the tool shown and the pockets of the changer.

use super::*;

impl CamSession {
    /// Replace session tools from the persistent library.
    /// Specs only — no Struktur clutter; meshes are created lazily for the active tool.
    pub fn sync_tools_from_library(&mut self, scene: &mut Scene) -> Result<(), SceneError> {
        let specs = self.tool_library.to_session_tools(self.library_material);
        // Drop existing tool scene nodes (catalog is data, not a scene hierarchy).
        self.drop_tool_objects(scene);
        let shown = self.active_tool;
        self.tools.clear();
        self.active_tool = None;
        for spec in specs {
            let id = spec.id;
            self.tools.insert(id, spec);
        }
        // The tool shown before stays shown; else the lowest number (never an
        // arbitrary one).
        // Plasma shows the torch, milling never does.
        let torch = |t: &CuttingToolSpec| t.kind == crate::cam::tool::ToolKind::PlasmaTorch;
        let plasma = self.is_plasma();
        let fits = |t: &CuttingToolSpec| torch(t) == plasma;
        let id = shown
            .filter(|id| self.tools.get(id).is_some_and(fits))
            .or_else(|| self.tools.iter().filter(|(_, t)| fits(t)).map(|(id, _)| *id).min_by_key(|id| id.0))
            .or_else(|| self.tools.keys().copied().min_by_key(|id| id.0));
        if let Some(id) = id {
            self.ensure_tool_scene(scene, id)?;
            self.active_tool = Some(id);
        }
        Ok(())
    }

    /// Takes every cutter and holder out of the view, also one the session no
    /// longer knows: a project opened left the tool shown before standing
    /// there without its holder (2027-01-01).
    pub(super) fn drop_tool_objects(&mut self, scene: &mut Scene) {
        let gone: Vec<(CadObjectId, Option<MeshId>)> = scene
            .objects
            .iter()
            .filter(|o| matches!(o.kind, ObjectKind::CuttingTool | ObjectKind::ToolHolder))
            .map(|o| (o.id, o.mesh_id))
            .collect();
        for (id, mesh) in gone {
            let _ = scene.remove(id);
            if let Some(m) = mesh {
                scene.render_meshes.remove(&m);
            }
        }
        self.tool_objects.clear();
        self.tool_mesh_id = None;
        self.holder_object = None;
        self.holder_mesh_id = None;
        self.tool_mesh_gpu_dirty = true;
    }

    /// Create viewport mesh + holder for a library tool if missing.
    pub fn ensure_tool_scene(
        &mut self,
        scene: &mut Scene,
        tool_id: ToolId,
    ) -> Result<(), SceneError> {
        let Some(tool) = self.tools.get(&tool_id).cloned() else {
            return Ok(());
        };
        if self.tool_objects.contains_key(&tool_id) {
            self.active_tool = Some(tool_id);
            return Ok(());
        }
        // Remove other tool scene nodes — only the active cutter is visualized.
        self.drop_tool_objects(scene);

        let name = tool.name.clone();
        let mesh_id = MeshId(9_100_000 + self.ids.next());
        let mesh = end_mill_mesh(mesh_id, &tool, 48);
        let h = tool.flute_length.max(tool.diameter);
        let r = tool.diameter * 0.5;
        let bb = Aabb {
            min: dvec3(-r, -r, 0.0),
            max: dvec3(r, r, h),
        };
        scene.ensure_default_materials();
        scene.render_meshes.insert(mesh_id, mesh);
        let scene_id = Self::alloc_scene_id(scene);
        scene.add(
            SceneObject::new(scene_id, name, ObjectKind::CuttingTool)
                .with_mesh(mesh_id)
                .with_material(Scene::default_material_for(ObjectKind::CuttingTool))
                .with_bounds(Some(bb)),
        )?;
        if let Some(obj) = scene.get_mut(scene_id) {
            obj.visible = self.show_tool_mesh;
        }
        self.tool_objects.insert(tool_id, scene_id);
        self.active_tool = Some(tool_id);
        self.tool_mesh_id = Some(mesh_id);
        self.tool_mesh_gpu_dirty = true;
        self.ensure_holder(scene, &tool)?;
        Ok(())
    }

    /// The tools the program may choose by itself: the own ones that are
    /// there; the whole table while there is no own tool.
    pub fn tools_at_hand(&self) -> Vec<CuttingToolSpec> {
        let at_hand = self.tool_library.numbers_at_hand();
        self.tools.values().filter(|t| at_hand.as_ref().is_none_or(|n| n.iter().any(|n| u64::from(*n) == t.id.0))).cloned().collect()
    }

    pub fn save_tool_library(&mut self) -> Result<(), String> {
        self.tool_library.save_user_file()?;
        self.tool_library_unsaved = false;
        Ok(())
    }

    /// Create missing end mills for NC T numbers (Phase 35).
    /// Returns how many tools were newly created.
    pub fn ensure_tools_for_pockets(
        &mut self,
        scene: &mut Scene,
        pockets: &[u32],
    ) -> Result<usize, SceneError> {
        let mut created = 0;
        for &pocket in pockets {
            if self.tool_id_for_pocket(pocket).is_some() {
                continue;
            }
            let diameter = match pocket {
                1 => 10.0,
                2 => 6.0,
                3 => 8.0,
                n => 5.0 + (n % 5) as f64,
            };
            let id = ToolId(self.ids.next());
            let name = t!("session.end_mill_pocket", d = format!("{diameter:.1}"), pocket = pocket);
            let tool = CuttingToolSpec::end_mill(id, name, diameter).with_pocket(pocket);
            self.add_tool_spec(scene, tool)?;
            created += 1;
        }
        Ok(created)
    }

    pub fn add_default_end_mill(
        &mut self,
        scene: &mut Scene,
        diameter: f64,
    ) -> Result<ToolId, SceneError> {
        let id = ToolId(self.ids.next());
        let name = t!("session.end_mill_name", d = format!("{diameter:.1}"));
        let tool = CuttingToolSpec::end_mill(id, name, diameter);
        self.add_tool_spec(scene, tool)
    }

    /// Insert a tool (keeps `tool.id`) and create scene / GPU meshes.
    pub fn add_tool_spec(
        &mut self,
        scene: &mut Scene,
        tool: CuttingToolSpec,
    ) -> Result<ToolId, SceneError> {
        let id = tool.id;
        let name = tool.name.clone();
        let mesh_id = MeshId(9_100_000 + self.ids.next());
        let mesh = end_mill_mesh(mesh_id, &tool, 48);
        let h = tool.flute_length.max(tool.diameter);
        let r = tool.diameter * 0.5;
        let bb = Aabb {
            min: dvec3(-r, -r, 0.0),
            max: dvec3(r, r, h),
        };
        scene.ensure_default_materials();
        scene.render_meshes.insert(mesh_id, mesh);
        let scene_id = Self::alloc_scene_id(scene);
        scene.add(
            SceneObject::new(scene_id, name, ObjectKind::CuttingTool)
                .with_mesh(mesh_id)
                .with_material(Scene::default_material_for(ObjectKind::CuttingTool))
                .with_bounds(Some(bb)),
        )?;
        self.tool_objects.insert(id, scene_id);
        self.tools.insert(id, tool.clone());
        self.active_tool = Some(id);
        self.tool_mesh_id = Some(mesh_id);
        self.tool_mesh_gpu_dirty = true;
        self.ensure_holder(scene, &tool)?;
        Ok(id)
    }

    pub(super) fn ensure_holder(
        &mut self,
        scene: &mut Scene,
        tool: &CuttingToolSpec,
    ) -> Result<(), SceneError> {
        if self.holder_object.is_some() {
            return Ok(());
        }
        let mesh_id = MeshId(9_110_000 + self.ids.next());
        let mesh = holder_mesh(mesh_id, tool, 40);
        let (r, holder_h, flute_h) = holder_dims(tool);
        let bb = Aabb {
            min: dvec3(-r, -r, flute_h),
            max: dvec3(r, r, flute_h + holder_h),
        };
        scene.render_meshes.insert(mesh_id, mesh);
        let scene_id = Self::alloc_scene_id(scene);
        scene.add(
            SceneObject::new(scene_id, t!("session.tool_holder"), ObjectKind::ToolHolder)
                .with_mesh(mesh_id)
                .with_material(MaterialId(1))
                .with_bounds(Some(bb)),
        )?;
        self.holder_mesh_id = Some(mesh_id);
        self.holder_object = Some(scene_id);
        self.tool_mesh_gpu_dirty = true;
        Ok(())
    }

    pub fn tool_mesh_id_public(&self) -> Option<MeshId> {
        self.tool_mesh_id
    }

    pub fn holder_mesh_id_public(&self) -> Option<MeshId> {
        self.holder_mesh_id
    }

    /// Resolve CAM tool id from a CuttingTool / ToolHolder scene object.
    pub fn tool_id_for_scene_object(&self, scene_id: CadObjectId) -> Option<ToolId> {
        if let Some((tid, _)) = self.tool_objects.iter().find(|(_, sid)| **sid == scene_id) {
            return Some(*tid);
        }
        if self.holder_object == Some(scene_id) {
            return self
                .active_tool
                .or_else(|| self.tools.keys().next().copied());
        }
        None
    }

    /// Update tool dimensions and rebuild flute / holder meshes (Phase 27).
    pub fn update_tool_geometry(
        &mut self,
        scene: &mut Scene,
        tool_id: ToolId,
        diameter: f64,
        flute_length: f64,
        overall_length: f64,
    ) -> Result<(), String> {
        let diameter = diameter.clamp(0.2, 200.0);
        let flute_length = flute_length.clamp(0.2, 500.0);
        let overall_length = overall_length
            .max(flute_length + diameter * 0.5)
            .clamp(0.5, 800.0);

        let Some(tool) = self.tools.get_mut(&tool_id) else {
            return Err(t!("session.tool_not_found").into());
        };
        tool.diameter = diameter;
        tool.flute_length = flute_length;
        tool.overall_length = overall_length;
        if crate::i18n::starts_with_key(&tool.name, "session.end_mill_name") || tool.name.contains('Ø') {
            tool.name = t!("session.end_mill_name", d = format!("{diameter:.1}"));
        }
        let tool_snap = tool.clone();

        let mesh_id = self.tool_mesh_id.unwrap_or_else(|| {
            let mid = MeshId(9_100_000 + self.ids.next());
            self.tool_mesh_id = Some(mid);
            mid
        });
        scene
            .render_meshes
            .insert(mesh_id, end_mill_mesh(mesh_id, &tool_snap, 48));
        let (r, h) = flute_dims(&tool_snap);
        let bb = Aabb {
            min: dvec3(-r, -r, 0.0),
            max: dvec3(r, r, h),
        };
        if let Some(&oid) = self.tool_objects.get(&tool_id) {
            if let Some(obj) = scene.get_mut(oid) {
                obj.mesh_id = Some(mesh_id);
                obj.bounding_box = Some(bb);
                obj.name = tool_snap.name.clone();
            }
        }

        let holder_mid = self.holder_mesh_id.unwrap_or_else(|| {
            let mid = MeshId(9_110_000 + self.ids.next());
            self.holder_mesh_id = Some(mid);
            mid
        });
        scene
            .render_meshes
            .insert(holder_mid, holder_mesh(holder_mid, &tool_snap, 40));
        let (hr, holder_h, flute_h) = holder_dims(&tool_snap);
        let hbb = Aabb {
            min: dvec3(-hr, -hr, flute_h),
            max: dvec3(hr, hr, flute_h + holder_h),
        };
        if let Some(oid) = self.holder_object {
            if let Some(obj) = scene.get_mut(oid) {
                obj.mesh_id = Some(holder_mid);
                obj.bounding_box = Some(hbb);
            }
        } else {
            let _ = self.ensure_holder(scene, &tool_snap);
        }

        self.active_tool = Some(tool_id);
        self.tool_mesh_gpu_dirty = true;
        self.clear_collision_diagnostic();
        // Height-field cut radius depends on diameter — rebuild if stock exists.
        if self.stock.is_some() {
            self.rebuild_heightfield(false);
        }
        Ok(())
    }

    /// Evaluate collisions + place tool / holder meshes.
    #[cfg(test)]
    pub fn sync_tool_pose(&mut self, scene: &mut Scene) {
        self.sync_tool_pose_in(scene, None);
    }

    /// [`Self::sync_tool_pose`]; with `engine` the active path's setup puts
    /// table and work envelope where they stand on the machine (3+1).
    pub fn sync_tool_pose_in(&mut self, scene: &mut Scene, engine: Option<&CamEngine>) {
        let pose = self.current_pose();
        // The machine check takes the tool along the path's real axis (part
        // frame); the drawn tool stands on the spindle anyway.
        let check_pose = pose.map(|mut p| {
            if let Some(id) = self.active_toolpath.filter(|_| p.rotary_deg.is_none()) {
                p.axis = self.axis_of_path(engine, id);
            }
            p
        });
        let placement = match (engine, self.active_toolpath) {
            (Some(e), Some(id)) => self.machine_placement(e, id),
            _ => crate::cam::machine_kinematics::MachinePlacement::Upright,
        };
        let tool_spec = self.active_tool_spec().cloned();
        let (radius, flute) = tool_spec.as_ref().map(scan_dims).unwrap_or((0.0, 0.0));
        let holder = tool_spec.as_ref().map(holder_steps).unwrap_or_default();

        // World-space AABBs so moved table/fixtures still collide.
        let askew = turned_askew(&placement);
        let table = self.checked_table_object().and_then(|id| world_aabb_of(scene, id));
        let table_bb = table.filter(|_| !askew).and_then(|bb| machine_box_in_part(&placement, bb));
        let envelope = self.work_envelope_active().copied().filter(|_| !askew).and_then(|bb| machine_box_in_part(&placement, bb));
        let fixture_bbs = self.fixture_shapes(scene);

        let travel = pose.as_ref().and_then(|p| {
            self.active_path()
                .map(|path| path.segment_travel(p.segment_index))
        });
        let hit: Option<CollisionHit> = check_pose.as_ref().and_then(|p| {
            if p.rotary_deg.is_some() {
                return self.simultaneous_hit(engine, scene, p, &fixture_bbs, radius, flute, &holder);
            }
            check_tip_full_with_tool_ex(
                p,
                self.stock.as_ref(),
                // Only the field of this path (its frame, its material).
                self.heightfield.as_ref().filter(|_| self.heightfield_path_cached == self.active_toolpath),
                table_bb.as_ref(),
                &fixture_bbs,
                radius,
                flute,
                &holder,
                self.active_path().and_then(|path| self.safe_z_for(path.id)),
                travel.unwrap_or(glam::DVec3::ZERO),
                envelope.as_ref(),
            )
            .or_else(|| {
                // Turned askew: against the table and the envelope as they stand.
                let crate::cam::machine_kinematics::MachinePlacement::Turned { q, .. } = placement else { return None };
                let mut on_machine = *p;
                on_machine.position = placement.to_machine(p.position).filter(|_| askew)?;
                on_machine.axis = q * p.axis;
                let fix: &[Aabb] = &[];
                let mut hit = check_tip_full_with_tool_ex(
                    &on_machine, None, None, table.as_ref(), fix, radius, flute, &holder, None, DVec3::ZERO, self.work_envelope_active(),
                )?;
                // Drawn with the part.
                hit.zone = machine_box_in_part(&placement, hit.zone)?;
                Some(hit)
            })
        });
        // Allowed break-through into the plate is no finding.
        let hit = hit.filter(|h| {
            let (Some(stock), Some(p), Some(depth)) = (
                self.stock.as_ref(),
                pose.as_ref(),
                tool_spec.as_ref().and_then(|t| self.allowed_through(t)),
            ) else {
                return true;
            };
            h.kind != crate::cam::CollisionKind::TipBelowStock || p.position.z < stock.aabb.min.z - depth - 1e-6
        });
        // Feeding beside the stock is overrun, no collision.
        let hit = hit.filter(|h| h.kind != crate::cam::CollisionKind::FeedOutsideStockXy);
        self.collision = hit.map(|h| h.kind);
        self.holder_colliding = hit.map(|h| h.holder_involved).unwrap_or(false);
        self.collision_zone = hit.map(|h| h.zone);
        self.tip_clearance = match (&pose, &self.heightfield) {
            // The height field does not carry simultaneous paths.
            (Some(pose), Some(hf)) if pose.rotary_deg.is_none() => Some(hf.signed_distance(pose.position)),
            _ => None,
        };
        // Phase 12.4: never sample a stale / non-current derived octree.
        self.tip_octree_clearance = match (&pose, &self.octree) {
            (Some(pose), Some(tree)) if self.octree_is_current() => {
                use crate::cam::geometry_prep::SignedDistanceField;
                Some(tree.sample(pose.position))
            }
            _ => None,
        };
        // Dense calculation mesh distance / remaining-mesh raycast freeze the UI at play
        // frame rate (scrub is event-driven so it still felt fine). Skip while playing.
        if self.playback.playing {
            self.tip_part_distance = None;
            self.tip_axis_hit = None;
        } else {
            self.tip_part_distance = pose
                .as_ref()
                .and_then(|p| tip_distance_to_cad(scene, p.position, |id| self.body_mesh(scene, id)));
            self.tip_axis_hit = pose.as_ref().and_then(|p| {
                let mid = self.remaining_mesh_id?;
                let patches = scene.mesh_patches.get(&mid).into_iter().flatten().copied();
                std::iter::once(mid)
                    .chain(patches)
                    .filter_map(|m| tip_axis_hit_remaining(scene, p.position, p.axis, Some(m)))
                    .min_by(f64::total_cmp)
            });
        }

        let Some(tool_id) = self
            .active_tool
            .or_else(|| self.tools.keys().next().copied())
        else {
            return;
        };
        self.active_tool = Some(tool_id);
        let Some(_scene_id) = self.tool_objects.get(&tool_id).copied() else {
            return;
        };

        let transform = if let Some(pose) = pose {
            pose_transform(pose.position, pose.axis)
        } else {
            let z = self
                .stock
                .as_ref()
                .map(|s| s.aabb.max.z + 20.0)
                .unwrap_or(50.0);
            pose_transform(dvec3(0.0, 0.0, z), glam::DVec3::Z)
        };

        // Yellow tool only when the flute/tip hits — not for holder-only collisions.
        // Spindle off (M5): muted tool color (Phase 38).
        let spindle_on = pose.as_ref().is_none_or(|p| p.spindle.is_on());
        let tool_mat = match self.collision {
            Some(CollisionKind::HolderInMachineTable | CollisionKind::HolderInFixture) => {
                Scene::default_material_for(ObjectKind::CuttingTool)
            }
            Some(_) => MaterialId(5),
            None if !spindle_on => MaterialId(1), // muted / holder-like when M5
            None => Scene::default_material_for(ObjectKind::CuttingTool),
        };

        // Only the active pocket tool follows the path; hide the others.
        for (&tid, &oid) in &self.tool_objects {
            let active = tid == tool_id;
            if let Some(obj) = scene.get_mut(oid) {
                if active {
                    obj.transform = transform;
                    obj.visible = self.show_tool_mesh;
                    obj.material_id = Some(tool_mat);
                    let r = radius.max(0.5);
                    let h = flute.max(r * 2.0);
                    let local = Aabb {
                        min: dvec3(-r, -r, 0.0),
                        max: dvec3(r, r, h),
                    };
                    obj.bounding_box = Some(transform_aabb_corners(local, transform.matrix()));
                } else {
                    obj.visible = false;
                }
            }
        }

        if let Some(hid) = self.holder_object {
            if let Some(obj) = scene.get_mut(hid) {
                obj.transform = transform;
                obj.visible = self.show_tool_holder && self.show_tool_mesh;
                obj.material_id = Some(if self.holder_colliding {
                    MaterialId(5)
                } else {
                    MaterialId(1)
                });
            }
        }
    }

    /// Switch active tool when pose T matches a tool pocket (Phase 35).
    /// Returns true if the active tool changed (meshes need refresh).
    /// The torch is the tool of the plasma cutter, and only of it.
    pub fn tool_fits_process(&self, tool: &CuttingToolSpec) -> bool {
        (tool.kind == crate::cam::tool::ToolKind::PlasmaTorch) == self.is_plasma()
    }

    /// Show a tool of the machine's process when the shown one is not
    /// (a project or a path brought a milling cutter under the plasma, or
    /// the torch onto the mill): the lowest fitting session tool, under the
    /// plasma else the library's torch. True when the tool changed.
    pub fn fit_tool_to_process(&mut self, scene: &mut Scene) -> bool {
        match self.active_tool_spec() {
            None => return false,
            Some(t) if self.tool_fits_process(t) => return false,
            Some(_) => {}
        }
        let fitting = self
            .tools
            .iter()
            .filter(|(_, t)| self.tool_fits_process(t))
            .map(|(id, _)| *id)
            .min_by_key(|id| id.0);
        let id = fitting.or_else(|| {
            if !self.is_plasma() {
                return None;
            }
            let torch = self
                .tool_library
                .to_session_tools(self.library_material)
                .into_iter()
                .find(|t| t.kind == crate::cam::tool::ToolKind::PlasmaTorch)?;
            let id = torch.id;
            self.tools.insert(id, torch);
            Some(id)
        });
        let Some(id) = id else { return false };
        self.ensure_tool_scene(scene, id).is_ok()
    }

    pub fn sync_tool_from_pose_t(&mut self, scene: &mut Scene) -> bool {
        let Some(pose) = self.current_pose() else {
            return false;
        };
        let Some(t) = pose.tool_number else {
            return false;
        };
        // Only a tool of the machine's process (no cutter under the plasma).
        let Some((tool_id, _)) = self
            .tools
            .iter()
            .find(|(_, spec)| spec.pocket == Some(t) && self.tool_fits_process(spec))
            .map(|(id, _)| (*id, ()))
        else {
            return false;
        };
        if self.active_tool == Some(tool_id) && self.tool_objects.contains_key(&tool_id) {
            return false;
        }
        // Activate matching tool and refresh flute/holder meshes for that spec.
        let Some(spec) = self.tools.get(&tool_id).cloned() else {
            return false;
        };
        let _ = self.ensure_tool_scene(scene, tool_id);
        if let Some(&oid) = self.tool_objects.get(&tool_id) {
            if let Some(obj) = scene.get_mut(oid) {
                if let Some(mid) = obj.mesh_id {
                    self.tool_mesh_id = Some(mid);
                    scene
                        .render_meshes
                        .insert(mid, end_mill_mesh(mid, &spec, 48));
                }
            }
        }
        if let Some(holder_mid) = self.holder_mesh_id {
            scene
                .render_meshes
                .insert(holder_mid, holder_mesh(holder_mid, &spec, 40));
        }
        self.tool_mesh_gpu_dirty = true;
        // Cut radius follows the new diameter on the next height-field pass.
        // Defer during play — same freeze as per-frame remesh on long paths.
        if self.stock.is_some() && !self.playback.playing {
            self.rebuild_heightfield(false);
        }
        true
    }

    /// Find tool id by NC T / pocket number.
    pub fn tool_id_for_pocket(&self, pocket: u32) -> Option<ToolId> {
        self.tools
            .iter()
            .find(|(_, s)| s.pocket == Some(pocket))
            .map(|(id, _)| *id)
    }

    pub fn set_tool_pocket(&mut self, tool_id: ToolId, pocket: Option<u32>) -> Result<(), String> {
        let Some(tool) = self.tools.get_mut(&tool_id) else {
            return Err(t!("session.tool_not_found").into());
        };
        tool.pocket = pocket;
        Ok(())
    }
}

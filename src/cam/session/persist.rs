//! Starting over and the project file: what the session writes and reads back.

use super::*;

impl CamSession {
    /// Drop model-derived CAM after a new STEP import (stock, bahnen, simulation).
    /// Keeps the tool library / session tool specs; recreates table + tool meshes.
    pub fn reset_for_new_document(&mut self, scene: &mut Scene) -> Result<(), SceneError> {
        self.parked.clear();
        self.path_origins.clear();
        self.path_made.clear();
        self.toolpaths.clear();
        self.toolpath_objects.clear();
        self.active_toolpath = None;
        self.safety_overlay.clear();
        self.playback.reset();
        self.clear_collision_diagnostic();
        self.wcs_place_offset = None;
        self.collision = None;
        self.holder_colliding = false;
        self.collision_zone = None;
        self.tip_clearance = None;
        self.tip_part_distance = None;
        self.tip_axis_hit = None;
        self.tip_octree_clearance = None;

        self.stock = None;
        self.stock_object = None;
        self.plate = None;
        self.heightfield = None;
        self.occupancy = None;
        self.invalidate_octree();
        self.heightfield_progress_cached = -1.0;
        self.clear_remaining_mesh(scene);

        self.tool_objects.clear();
        self.holder_object = None;
        if let Some(mid) = self.holder_mesh_id.take() {
            scene.render_meshes.remove(&mid);
        }
        if let Some(mid) = self.tool_mesh_id.take() {
            scene.render_meshes.remove(&mid);
        }

        // Only the shown tool goes onto the fresh scene (with its holder) —
        // the one shown before if it fits the process, else the lowest
        // fitting one: plasma keeps the torch, never a spindle.
        let shown = self.active_tool.filter(|id| self.tools.get(id).is_some_and(|t| self.tool_fits_process(t)));
        let id = shown.or_else(|| {
            self.tools
                .iter()
                .filter(|(_, t)| self.tool_fits_process(t))
                .map(|(id, _)| *id)
                .min_by_key(|id| id.0)
        });
        let id = id.or(self.active_tool.filter(|id| self.tools.contains_key(id)));
        if let Some(id) = id {
            self.ensure_tool_scene(scene, id)?;
        }

        self.machine_table_object = None;
        self.fixture_objects.clear();
        for mid in self.fixture_mesh_ids.drain(..) {
            scene.render_meshes.remove(&mid);
        }
        // The chuck's ids belonged to the old scene (an id there may be a
        // part object in the new one).
        self.chuck_object = None;
        self.chuck_mesh_id = None;
        let _ = self.add_machine_table(scene);
        Ok(())
    }

    pub fn to_project(&self, step_path: Option<PathBuf>, scene: &Scene) -> CamProjectFile {
        let mut fixture_transforms = Vec::new();
        for &id in &self.fixture_objects {
            if let Some(obj) = scene.get(id) {
                fixture_transforms.push(obj.transform);
            }
        }
        let table_transform = self
            .machine_table_object
            .and_then(|id| scene.get(id).map(|o| o.transform));

        CamProjectFile {
            body_roles: Vec::new(),
            clampings: Vec::new(),
            active_clamping: 0,
            version: CAM_PROJECT_VERSION,
            step_path,
            toolpaths: self.toolpaths.values().cloned().collect(),
            tools: self.tools.values().cloned().collect(),
            stock: self.stock.clone(),
            material: Some(self.library_material.base()),
            own_material: self.library_material.own(),
            active_toolpath: self.active_toolpath,
            active_tool: self.active_tool,
            playback: PlaybackSnapshot {
                progress: self.playback.progress,
                speed: self.playback.speed,
                loop_playback: self.playback.loop_playback,
                use_feed_time: self.playback.use_feed_time,
                time_scale: self.playback.time_scale,
                pause_on_m0: self.playback.pause_on_m0,
                pause_on_m1: self.playback.pause_on_m1,
            },
            view: ViewSnapshot {
                show_stock: self.show_stock,
                show_tool_mesh: self.show_tool_mesh,
                show_tool_holder: self.show_tool_holder,
                show_tool_preview: self.show_tool_preview,
                show_machining_progress: self.show_machining_progress,
                show_remaining_mesh: self.show_remaining_mesh,
                show_heightfield_wire: self.show_heightfield_wire,
                show_occupancy: self.show_occupancy,
                show_octree: self.show_octree,
                show_path_scan_markers: self.show_path_scan_markers,
                show_program_stops: self.show_program_stops,
                show_feed_colors: self.show_feed_colors,
                show_tool_changes: self.show_tool_changes,
                show_collision_zone: self.show_collision_zone,
                show_machine_table: self.show_machine_table,
                show_fixtures: self.show_fixtures,
                show_clearance_plane: self.show_clearance_plane,
                heightfield_resolution: self.heightfield_resolution,
                occupancy_resolution: self.occupancy_resolution,
                octree_max_depth: self.octree_max_depth,
                clearance_enabled: self.clearance_enabled,
                clearance_z: self.clearance_z,
                clearance_offset: self.clearance_offset,
                show_work_envelope: self.show_work_envelope,
                work_envelope_enabled: self.work_envelope_enabled,
                work_envelope_margin: 0.0,
                work_envelope: self.work_envelope,
                show_wcs: self.show_wcs,
                wcs_origin: [self.wcs_origin.x, self.wcs_origin.y, self.wcs_origin.z],
                wcs_place_offset: self.wcs_place_offset.map(|o| [o.x, o.y, o.z]),
                auto_place_on_wcs: self.auto_place_on_wcs,
                rotary_mount: self.rotary_mount,
            },
            machine: MachineSnapshot {
                include_table: self.machine_table_object.is_some(),
                include_fixtures: !self.fixture_objects.is_empty(),
                fixture_transforms,
                table_transform,
                plate: self.plate,
                clamping: self.clamping.clone(),
                table_top: self.table_base,
            },
            cam_plan: None,
            workpiece: None,
        }
    }

    /// Replace CAM content from a project file (keeps current CAD scene).
    pub fn apply_project(
        &mut self,
        scene: &mut Scene,
        project: &CamProjectFile,
    ) -> Result<(), CamProjectError> {
        if project.version < crate::cam::project::CAM_PROJECT_VERSION_MIN
            || project.version > CAM_PROJECT_VERSION
        {
            return Err(CamProjectError::Version(project.version));
        }

        self.clear_toolpaths(scene);
        self.clear_stock(scene);
        self.library_material = project.material.unwrap_or_default();
        // The values here count where it is known already.
        if let Some(own) = project.own_material.as_ref().filter(|o| o.validate().is_ok()) {
            if !crate::cam::work_material::is_listed(own.id) {
                crate::cam::work_material::know(own);
            }
            self.library_material = Material::Own(own.id);
        }
        self.plate = project.machine.plate;
        self.tools.clear();
        self.active_tool = None;
        self.drop_tool_objects(scene);

        for tp in &project.toolpaths {
            self.add_toolpath(tp.clone(), scene)
                .map_err(|e| CamProjectError::Other(e.to_string()))?;
        }

        for tool in &project.tools {
            // (Not stored; a tool of that number with another name is another.)
            let listed = self.tool_library.tools.iter().find(|t| u64::from(t.number) == tool.id.0 && t.name == tool.name);
            let work_fit = listed.map_or_else(Default::default, |t| t.work_fit(self.library_material));
            let engraving_point = listed.map_or(tool.kind == crate::cam::tool::ToolKind::ChamferMill && tool.flutes == 1, |t| t.is_engraving_point());
            self.tools.insert(tool.id, crate::cam::tool::CuttingToolSpec { work_fit, engraving_point, ..tool.clone() });
        }

        let max_tid = project
            .toolpaths
            .iter()
            .map(|t| t.id.0)
            .chain(project.tools.iter().map(|t| t.id.0))
            .max()
            .unwrap_or(0);
        self.ids.bump_at_least(max_tid);

        if let Some(stock) = &project.stock {
            // Preserve Occupancy / OrientedBox from saved projects (not AABB-only).
            self.set_stock_box(scene, stock.clone())
                .map_err(|e| CamProjectError::Other(e.to_string()))?;
        }

        if project.machine.include_table {
            let _ = self.add_machine_table(scene);
            if let (Some(oid), Some(t)) =
                (self.machine_table_object, project.machine.table_transform)
            {
                let _ = scene.set_transform(oid, t);
            }
        }
        self.clamping = project.machine.clamping.clone();
        // Where the table stood: `AppState::follow_table` moves the workpiece.
        self.table_base = project.machine.table_top;
        if project.machine.include_fixtures {
            let _ = self.add_fixtures(scene);
            for (i, &oid) in self.fixture_objects.iter().enumerate() {
                if let Some(t) = project.machine.fixture_transforms.get(i) {
                    let _ = scene.set_transform(oid, *t);
                }
            }
        }

        self.active_toolpath = project
            .active_toolpath
            .or_else(|| self.toolpaths.keys().next().copied());
        self.active_tool = project
            .active_tool
            .filter(|id| self.tools.contains_key(id))
            .or_else(|| self.tools.keys().copied().min_by_key(|id| id.0));

        self.playback = ToolpathPlayback {
            progress: project.playback.progress.clamp(0.0, 1.0),
            playing: false,
            speed: project.playback.speed.max(0.1),
            loop_playback: project.playback.loop_playback,
            use_feed_time: project.playback.use_feed_time,
            time_scale: project.playback.time_scale.clamp(0.1, 1000.0),
            pause_on_m0: project.playback.pause_on_m0,
            pause_on_m1: project.playback.pause_on_m1,
            reached_end: false,
        };

        let v = &project.view;
        self.show_stock = v.show_stock;
        self.show_tool_mesh = v.show_tool_mesh;
        self.show_tool_holder = v.show_tool_holder;
        // Only the active one stands in the view.
        if let Some(id) = self.active_tool {
            self.ensure_tool_scene(scene, id).map_err(|e| CamProjectError::Other(e.to_string()))?;
        }
        self.show_tool_preview = v.show_tool_preview;
        self.show_machining_progress = v.show_machining_progress;
        self.show_remaining_mesh = v.show_remaining_mesh;
        self.show_heightfield_wire = v.show_heightfield_wire;
        self.show_occupancy = v.show_occupancy;
        self.show_octree = v.show_octree;
        self.show_path_scan_markers = v.show_path_scan_markers;
        self.show_program_stops = v.show_program_stops;
        self.show_feed_colors = v.show_feed_colors;
        self.show_tool_changes = v.show_tool_changes;
        self.show_collision_zone = v.show_collision_zone;
        self.show_machine_table = v.show_machine_table;
        self.show_fixtures = v.show_fixtures;
        self.show_clearance_plane = v.show_clearance_plane;
        self.clearance_enabled = v.clearance_enabled;
        self.clearance_z = v.clearance_z;
        self.clearance_offset = v.clearance_offset.max(0.0);
        self.show_work_envelope = v.show_work_envelope;
        self.work_envelope_enabled = v.work_envelope_enabled;
        self.rotary_mount = v.rotary_mount;
        // The chuck's jaws on the clamped part (or closed).
        self.sync_chuck_object(scene);
        // The envelope is machine data now (saved projects' boxes ignored).
        self.sync_work_envelope();
        self.show_wcs = v.show_wcs;
        self.wcs_origin = glam::dvec3(v.wcs_origin[0], v.wcs_origin[1], v.wcs_origin[2]);
        self.wcs_place_offset = v.wcs_place_offset.map(|o| glam::dvec3(o[0], o[1], o[2]));
        self.auto_place_on_wcs = v.auto_place_on_wcs;
        self.heightfield_resolution = v.heightfield_resolution.clamp(8, 128);
        self.occupancy_resolution = v.occupancy_resolution.clamp(8, 32);
        self.octree_max_depth = v.octree_max_depth.clamp(2, 7);

        self.follow_playback(true);
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        self.sync_machine_visibility(scene);
        self.remaining_mesh_gpu_dirty = true;
        self.tool_mesh_gpu_dirty = true;
        self.machine_mesh_gpu_dirty = true;
        Ok(())
    }
}

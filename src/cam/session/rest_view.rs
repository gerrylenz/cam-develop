//! The rest material shown: the radial view, the height field, the live removal while playing and the rest mesh in the scene.

use super::*;

impl CamSession {
    #[cfg(test)]
    /// Volume of the all-round display and the progress it is cut to.
    pub fn radial_volume(&self) -> Option<(f64, f64)> {
        self.radial.as_ref().map(|v| (v.rest.volume(), v.progress))
    }

    /// Whether the rest material can be shown all round the rotary axis: the
    /// paths cut so far (the active one last) are all 4-axis simultaneous
    /// about one axis.
    pub(super) fn radial_paths(&self) -> Option<(crate::cam::wrap::WrapAxis, Vec<ToolpathId>)> {
        let active = self.active_toolpath?;
        if self.is_plasma() || !self.remaining_mesh_from_rest3d {
            return None;
        }
        let mut ids = vec![active];
        if self.playback_cumulative {
            if let Some(end) = self.toolpath_playback_order.iter().position(|t| *t == active) {
                ids = self.toolpath_playback_order[..=end].iter().copied().filter(|t| self.toolpaths.contains_key(t)).collect();
            }
        }
        let axis = crate::cam::rest_radial::axis_of(self.toolpaths.get(&active)?)?;
        let same = |t: &ToolpathId| self.toolpaths.get(t).and_then(crate::cam::rest_radial::axis_of) == Some(axis);
        ids.iter().all(same).then_some((axis, ids))
    }

    pub(super) fn radial_tool(&self, id: ToolpathId) -> crate::cam::rest_radial::RadialTool {
        crate::cam::rest_radial::RadialTool {
            radius: self.toolpath_tool_radius.get(&id).copied().unwrap_or(5.0),
            profile: self.toolpath_removal_profile.get(&id).copied().unwrap_or(RemovalProfile::FlatEnd),
        }
    }

    /// The path and its tool as they cut (a path made anew keeps its id).
    pub(super) fn path_content(&self, id: ToolpathId) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        id.0.hash(&mut h);
        format!("{:?}", self.radial_tool(id)).hash(&mut h);
        for p in self.toolpaths.get(&id).into_iter().flat_map(|t| &t.points) {
            for v in p.position.to_array() {
                v.to_bits().hash(&mut h);
            }
            p.rotary_deg.map(f64::to_bits).hash(&mut h);
            (p.motion == crate::cam::toolpath::MotionType::Feed).hash(&mut h);
        }
        h.finish()
    }

    /// Bring the rest material all round to the playback position and its
    /// patches into `scene` under the mesh `mesh_id`. `None`: not to be shown
    /// that way; else whether something changed. `same_paths`: the paths are
    /// those of the last call (while playing).
    pub(super) fn sync_radial(&mut self, scene: &mut Scene, mesh_id: MeshId, same_paths: bool) -> Option<bool> {
        use crate::cam::rest_radial as rr;
        let Some((axis, ids)) = self.radial_paths() else {
            self.drop_radial(scene);
            return None;
        };
        let stock = self.stock.as_ref()?;
        let cell = if self.rest_fine_display { rr::CELL_FINE_MM } else { rr::CELL_COARSE_MM };
        let progress = self.playback.progress.clamp(0.0, 1.0);
        let fits = self.radial.as_ref().is_some_and(|v| v.stock.0 == *stock && v.stock.1 == cell && v.rest.grid.axis == axis);
        if !fits {
            let Some(rest) = rr::RadialRest::from_stock(stock, axis, cell) else {
                self.drop_radial(scene);
                return None;
            };
            let stock = (stock.clone(), cell);
            self.drop_radial(scene);
            let n = rest.grid.patch_count();
            self.radial = Some(RadialView {
                base: std::sync::Arc::new(rest.clone()),
                rest,
                stock,
                done: Vec::new(),
                active: 0,
                progress: 0.0,
                part: None,
                shown_part: None,
                patches: (0..n).map(|_| MeshId(9_000_000 + self.ids.next())).collect(),
                touched: vec![true; n],
            });
        }
        let mut v = self.radial.take()?;
        let (&active, before) = ids.split_last()?;
        let keep = same_paths && fits && v.done.len() == before.len();
        let (done, content) = if keep {
            (v.done.clone(), v.active)
        } else {
            (before.iter().map(|t| self.path_content(*t)).collect::<Vec<_>>(), self.path_content(active))
        };
        if done != v.done || content != v.active || progress + 1e-12 < v.progress {
            if done != v.done {
                let keys = self.rest_keys(before);
                let kept = self.rest_cache.round_best(&keys, &v.rest.grid);
                // On from the path before when it is the last one cut.
                let next = v.active != 0 && done.len() == v.done.len() + 1 && done.starts_with(&v.done) && done.last() == Some(&v.active);
                if let Some((n, rest)) = kept.filter(|k| k.0 == before.len() || !next) {
                    v.rest = (*rest).clone();
                    for t in &before[n..] {
                        v.rest.carve(&self.toolpaths[t], 0.0, 1.0, self.radial_tool(*t), &mut v.touched);
                    }
                    v.touched.fill(true);
                } else if next {
                    let last = before[before.len() - 1];
                    v.rest.carve(&self.toolpaths[&last], v.progress, 1.0, self.radial_tool(last), &mut v.touched);
                } else {
                    v.rest = rr::RadialRest::from_stock(&v.stock.0, axis, cell)?;
                    for t in before {
                        v.rest.carve(&self.toolpaths[t], 0.0, 1.0, self.radial_tool(*t), &mut v.touched);
                    }
                    v.touched.fill(true);
                }
                v.base = std::sync::Arc::new(v.rest.clone());
                v.done = done;
            } else {
                v.rest = (*v.base).clone();
                v.touched.fill(true);
            }
            v.active = content;
            v.progress = 0.0;
        }
        // Made in the background up to here.
        if !keep && progress > v.progress {
            let keys = self.rest_keys(&ids);
            if let Some(rest) = self.rest_cache.round_at(&keys, progress, &v.rest.grid) {
                v.rest = (*rest).clone();
                v.touched.fill(true);
                v.progress = progress;
            }
        }
        if progress > v.progress {
            v.rest.carve(&self.toolpaths[&active], v.progress, progress, self.radial_tool(active), &mut v.touched);
            v.progress = progress;
        }
        // The part to compare with.
        if self.rest_compare_colors {
            let found = compare_parts(scene, &self.part_compare);
            let key: RadialPartKey = found.iter().map(|p| (p.mesh, p.size.0, p.size.1, p.world.to_cols_array().map(f64::to_bits))).collect();
            if !found.is_empty() && v.part.as_ref().is_none_or(|(k, _)| *k != key) {
                let tris = compare_triangles(scene, &found);
                v.part = Some((key, std::sync::Arc::new(rr::RadialPart::from_triangles(&tris, &v.rest.grid))));
            }
            if found.is_empty() {
                v.part = None;
            }
        }
        let part = v.part.as_ref().filter(|_| self.rest_compare_colors);
        let shown = part.map(|(k, _)| k.clone());
        if shown != v.shown_part || scene.mesh_patches.get(&mesh_id) != Some(&v.patches) {
            v.touched.fill(true);
            v.shown_part = shown;
        }
        let which: Vec<(usize, MeshId)> = (0..v.touched.len()).filter(|n| v.touched[*n]).map(|n| (n, v.patches[n])).collect();
        let changed = !which.is_empty();
        if changed {
            let part = part.map(|(_, p)| p.as_ref());
            let meshes = rr::mesh_patches(&v.rest, &which, part, REST_COMPARE_TOL_MM);
            let caps = v.rest.caps_mesh(mesh_id, part, REST_COMPARE_TOL_MM);
            for (mesh, colors) in meshes.into_iter().chain([caps]) {
                match colors {
                    Some(c) => scene.mesh_colors.insert(mesh.id, c),
                    None => scene.mesh_colors.remove(&mesh.id),
                };
                scene.render_meshes.insert(mesh.id, mesh);
            }
            self.dirty_rest_patches.extend(which.iter().map(|w| w.1));
            scene.mesh_patches.insert(mesh_id, v.patches.clone());
            v.touched.fill(false);
        }
        self.radial = Some(v);
        Some(changed)
    }

    /// Back to the vertical rays: the patches go.
    pub(super) fn drop_radial(&mut self, scene: &mut Scene) {
        if let Some(v) = self.radial.take() {
            for m in &v.patches {
                scene.render_meshes.remove(m);
                scene.mesh_colors.remove(m);
            }
            scene.mesh_patches.retain(|_, p| *p != v.patches);
            self.dirty_rest_patches.extend(v.patches);
            self.remaining_mesh_gpu_dirty = true;
        }
    }

    pub(super) fn clear_remaining_mesh(&mut self, scene: &mut Scene) {
        self.drop_radial(scene);
        if let Some(id) = self.remaining_object.take() {
            let _ = scene.remove(id);
        }
        if let Some(mid) = self.remaining_mesh_id.take() {
            scene.render_meshes.remove(&mid);
            scene.mesh_colors.remove(&mid);
            self.remaining_mesh_gpu_dirty = true;
        }
    }

    /// Ensure height field matches stock + path + current progress.
    /// Returns `true` if the remaining-stock mesh was updated (GPU resync needed).
    ///
    /// While **playing**, stock remesh is skipped so the tool can animate in real time
    /// (full HF rebuild on long Prompt-10 paths blocked the UI). Abtrag updates on
    /// pause / scrub / seek.
    pub fn sync_heightfield(&mut self, scene: &mut Scene) -> bool {
        if self.stock.is_none() {
            self.heightfield = None;
            self.occupancy = None;
            self.invalidate_octree();
            self.clear_remaining_mesh(scene);
            return false;
        }
        if let Some(changed) = self.frame_rest(scene) {
            return changed;
        }
        if !self.show_remaining_mesh
            && !self.show_heightfield_wire
            && !self.show_occupancy
            && !self.show_octree
        {
            return false;
        }
        // Keep the cutter moving: no full rebuild while playing (≈ 1 s on long
        // plans). M43c: carve only the newly travelled part into a display copy.
        if self.playback.playing {
            return self.sync_live_rest(scene);
        }
        self.live_rest = None;
        // Synthetic Restmesh demos (`--demo-restmesh`) set RestVolume3D without a
        // toolpath. Do not wipe that carve via an empty HeightField rebuild.
        if self.active_toolpath.is_none()
            && self.toolpaths.is_empty()
            && self.rest3d.is_some()
            && self.remaining_mesh_from_rest3d
        {
            return false;
        }
        let progress = self.playback.progress;
        let needs_rebuild = self.heightfield.is_none()
            || (progress - self.heightfield_progress_cached).abs() > 1e-4
            || self.heightfield_path_cached != self.active_toolpath
            || self.heightfield_cumulative_cached != self.playback_cumulative;
        if needs_rebuild {
            if self.background_rest && self.active_toolpath.is_some() {
                self.follow_playback(false);
                return self.frame_rest(scene).unwrap_or(false);
            }
            self.rebuild_heightfield(false);
            if self.show_remaining_mesh {
                return self.push_remaining_mesh(scene);
            }
        }
        false
    }

    /// M43c — live removal while playing: carve the path stretch travelled
    /// since the last frame into a display copy of the rest volume and remesh
    /// at most every [`LIVE_REST_MESH_INTERVAL_MS`]. Returns `true` when the
    /// remaining-stock mesh changed.
    pub(super) fn sync_live_rest(&mut self, scene: &mut Scene) -> bool {
        if !self.show_remaining_mesh
            || !self.remaining_mesh_from_rest3d
            || self.rest_material_stale
            || self.stock.is_none()
        {
            self.live_rest = None;
            return false;
        }
        let Some(active) = self.active_toolpath else {
            self.live_rest = None;
            return false;
        };
        let progress = self.playback.progress.clamp(0.0, 1.0);
        // The raster chosen for playback (never finer than at rest).
        let rays = self.live_rest_rays.max(1).min(self.rest3d.as_ref().map_or(usize::MAX, |v| v.display_rays_per_cell()));
        if let Some(l) = self.live_rest.as_mut() {
            // Coarser now: thinned in place; finer: built again below.
            if rays < l.vol.display_rays_per_cell() {
                l.vol = l.vol.with_display_rays(rays);
                l.dirty = true;
            }
        }
        let restart = match self.live_rest.as_ref() {
            None => true,
            Some(l) => {
                l.path != active
                    || l.cumulative != self.playback_cumulative
                    || progress + 1e-9 < l.progress
                    || l.vol.display_rays_per_cell() != rays
            }
        };
        if restart {
            // Base: the exact volume, when it belongs to this path and lies at or
            // before the current position; otherwise one exact rebuild here.
            let base_ok = self.rest3d.is_some()
                && self.heightfield_path_cached == Some(active)
                && self.heightfield_cumulative_cached == self.playback_cumulative
                && self.heightfield_progress_cached <= progress + 1e-9;
            if !base_ok {
                self.rebuild_heightfield(false);
            }
            // Coarse rays while playing (as chosen): the fine mesh (millions
            // of vertices) cannot be rebuilt and uploaded several times a
            // second; the pause shows the exact, fine one again.
            let Some(vol) = self.rest3d.as_ref().map(|v| v.with_display_rays(rays)) else {
                self.live_rest = None;
                return false;
            };
            self.live_rest = Some(LiveRest {
                vol,
                path: active,
                cumulative: self.playback_cumulative,
                progress: self.heightfield_progress_cached.min(progress),
                dirty: true,
                last_mesh: None,
                pending: None,
                old: None,
            });
        }
        let Some(path) = self.toolpaths.get(&active) else {
            return false;
        };
        let radius = self.toolpath_tool_radius.get(&active).copied().unwrap_or(5.0);
        let profile = self
            .toolpath_removal_profile
            .get(&active)
            .copied()
            .unwrap_or(RemovalProfile::FlatEnd);
        let axis = self
            .toolpath_frames
            .get(&active)
            .map(|f| f.z)
            .unwrap_or(DVec3::Z);
        let flute = self
            .toolpath_flute_length
            .get(&active)
            .copied()
            .unwrap_or_else(|| (radius * 4.0).max(8.0));
        let Some(live) = self.live_rest.as_mut() else {
            return false;
        };
        // A mesh built in the background: shown when ready; until then the
        // tool moves on over the last one. The material is cut on only then:
        // while the mesh is built it reads the same storage, and cutting
        // would copy all of it (a million rays at the finest display).
        let mut built = None;
        if let Some(rx) = live.pending.as_ref() {
            match rx.try_recv() {
                Ok(m) => {
                    live.pending = None;
                    built = Some(m);
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => return false,
                Err(std::sync::mpsc::TryRecvError::Disconnected) => live.pending = None,
            }
        }
        if progress > live.progress {
            let start = crate::cam::path_walk::PathWalk::of(path).map(|w| w.start_at(live.progress));
            live.vol
                .apply_toolpath_range_from(path, live.progress, progress, radius, axis, profile, flute, start);
            live.progress = progress;
            live.dirty = true;
        }
        let (Some(mesh_id), Some(oid)) = (self.remaining_mesh_id, self.remaining_object) else {
            return false;
        };
        // All round the rotary axis: only the patches the tool touched.
        let due = self.live_rest.as_ref().and_then(|l| l.last_mesh).is_none_or(|t| t.elapsed().as_secs_f64() * 1000.0 >= LIVE_RADIAL_MESH_INTERVAL_MS);
        if self.radial_paths().is_some() {
            if !due && !restart {
                return false;
            }
            if let Some(changed) = self.sync_radial(scene, mesh_id, !restart) {
                if let Some(l) = self.live_rest.as_mut() {
                    (l.last_mesh, l.pending) = (Some(Instant::now()), None);
                }
                self.place_live_rest(scene, oid);
                self.remaining_mesh_gpu_dirty |= changed;
                return changed;
            }
        } else if self.radial.is_some() {
            self.drop_radial(scene);
        }
        let Some(live) = self.live_rest.as_mut() else {
            return false;
        };
        if built.is_none() {
            let due = live
                .last_mesh
                .is_none_or(|t| t.elapsed().as_secs_f64() * 1000.0 >= LIVE_REST_MESH_INTERVAL_MS);
            if !(live.dirty || restart) || !due {
                return false;
            }
            live.dirty = false;
            live.last_mesh = Some(Instant::now());
            // The volume shares its storage (`Arc`): the copy is cheap, the
            // carving goes on in `live.vol`.
            let vol = live.vol.clone();
            let part = if self.rest_compare_colors { rest_part_dexels(&vol, scene, &mut self.part_dexels, &self.part_compare) } else { None };
            let (tx, rx) = std::sync::mpsc::channel();
            let (uploader, old) = (self.mesh_uploader.clone(), live.old.take());
            let spawned = std::thread::Builder::new().name("rest-mesh".into()).spawn(move || {
                drop(old);
                let (mesh, colors) = build_rest_display_mesh(&vol, mesh_id, part.as_deref());
                drop(vol);
                let ready = uploader.and_then(|u| u.prepare(&mesh, colors.as_deref()));
                let _ = tx.send((mesh, colors, ready));
            });
            match spawned {
                Ok(_) => {
                    live.pending = Some(rx);
                    return false;
                }
                // No thread: build here.
                Err(_) => {
                    let (mesh, colors) = build_rest_display_mesh(&live.vol, mesh_id, None);
                    built = Some((mesh, colors, None));
                }
            }
        }
        let Some((mesh, colors, ready)) = built else {
            return false;
        };
        let old_colors = scene.mesh_colors.remove(&mesh_id);
        live.old = scene.render_meshes.insert(mesh_id, mesh).map(|m| (m, old_colors));
        if let (Some(u), Some(ready)) = (self.mesh_uploader.as_ref(), ready) {
            u.hand_over(mesh_id, ready);
        }
        set_rest_colors(scene, Some(oid), mesh_id, colors);
        self.place_live_rest(scene, oid);
        self.remaining_mesh_gpu_dirty = true;
        true
    }

    /// The live mesh stands where the stock is now: what the object was moved
    /// by with the workpiece ([`Self::translate_stock`]) was for the mesh
    /// before.
    fn place_live_rest(&self, scene: &mut Scene, oid: CadObjectId) {
        if let Some(obj) = scene.get_mut(oid) {
            obj.transform = Transform3::identity();
            if let Some(l) = self.live_rest.as_ref() {
                obj.bounding_box = Some(l.vol.bounds);
            }
            obj.visible = true;
        }
    }

    /// Playback runs on from the end of the active path: the live display
    /// copy, carved to the path's end, stays as the material the next path
    /// of the plan starts from — no exact rebuild of every path before it
    /// (seconds per switch on a turned part). False when there is no such
    /// copy (then the next path is built as usual).
    pub fn finish_live_rest(&mut self) -> bool {
        let Some(active) = self.active_toolpath else {
            return false;
        };
        let ok = self.playback_cumulative
            && self.live_rest.as_ref().is_some_and(|l| l.path == active && l.cumulative);
        let Some(path) = self.toolpaths.get(&active).filter(|_| ok) else {
            return false;
        };
        let radius = self.toolpath_tool_radius.get(&active).copied().unwrap_or(5.0);
        let profile = self.toolpath_removal_profile.get(&active).copied().unwrap_or(RemovalProfile::FlatEnd);
        let axis = self.toolpath_frames.get(&active).map(|f| f.z).unwrap_or(DVec3::Z);
        let flute = self.toolpath_flute_length.get(&active).copied().unwrap_or_else(|| (radius * 4.0).max(8.0));
        let Some(live) = self.live_rest.as_mut() else {
            return false;
        };
        if live.progress < 1.0 {
            live.vol.apply_toolpath_range(path, live.progress, 1.0, radius, axis, profile, flute);
            live.progress = 1.0;
            live.dirty = true;
        }
        true
    }

    /// After [`Self::finish_live_rest`] and the switch to the next path
    /// (active now): the live copy goes on from its start.
    pub fn continue_live_rest(&mut self) {
        let Some(active) = self.active_toolpath else {
            return;
        };
        if let Some(live) = self.live_rest.as_mut() {
            live.path = active;
            live.progress = 0.0;
            live.dirty = true;
        }
    }

    #[cfg(test)]
    /// M43c — progress up to which the live display copy is carved (tests).
    pub fn live_rest_progress(&self) -> Option<f64> {
        self.live_rest.as_ref().map(|l| l.progress)
    }

    #[cfg(test)]
    /// M43c — the live display copy (tests / diagnostics only).
    pub fn live_rest_volume(&self) -> Option<&RestVolume3D> {
        self.live_rest.as_ref().map(|l| &l.vol)
    }

    /// Material before the active path: virgin stock, in plan playback with
    /// the prior paths of the plan carved (same chain as `rebuild_heightfield`),
    /// in the active path's frame.
    pub fn field_before_active_path(&self) -> Option<HeightField> {
        let stock = self.stock.clone()?;
        let active = self.active_toolpath?;
        let res = self.plan_field_resolution();
        let step = (stock.size().x / res as f64).max(0.2);
        let fresh = |f: Option<CutFrame>| match f {
            Some(f) => HeightField::from_stock_in_frame(&stock, res, &f),
            None => HeightField::from_stock(&stock, res),
        };
        let mut hf: Option<HeightField> = None;
        let mut kept: Vec<HeightField> = Vec::new();
        let mut mantles = Vec::new();
        if self.playback_cumulative {
            if let Some(end) = self.toolpath_playback_order.iter().position(|id| *id == active) {
                for tid in &self.toolpath_playback_order[..end] {
                    let Some(path) = self.toolpaths.get(tid) else { continue };
                    let frame = self.toolpath_frames.get(tid).copied();
                    let radius = self.toolpath_tool_radius.get(tid).copied().unwrap_or(5.0);
                    let profile =
                        self.toolpath_removal_profile.get(tid).copied().unwrap_or(RemovalProfile::FlatEnd);
                    let h = hf.get_or_insert_with(|| fresh(frame));
                    match frame {
                        Some(f) => {
                            if !h.frame_matches(&f) {
                                h.switch_frame(&stock, &f, res, &mut kept);
                            }
                            h.apply_toolpath_append_with_profile_ex(path, 1.0, radius, step, profile, Some(f.z));
                        }
                        // Framed → frameless is not remapped (as in playback).
                        None if h.frame.is_some() => break,
                        None => h.apply_toolpath_append_with_profile_ex(path, 1.0, radius, step, profile, None),
                    }
                    mantles.extend(path.cut_mantle());
                    mantles.iter().for_each(|m| h.limit_to_mantle(m));
                }
            }
        }
        let frame = self.toolpath_frames.get(&active).copied();
        Some(match (hf, frame) {
            (Some(mut h), Some(f)) if !h.frame_matches(&f) => {
                h.switch_frame(&stock, &f, res, &mut kept);
                mantles.iter().for_each(|m| h.limit_to_mantle(m));
                h
            }
            (Some(h), Some(_)) => h,
            (Some(h), None) if h.frame.is_none() => h,
            (_, f) => fresh(f),
        })
    }

    /// The mantles the paths `ids` cut whole (Mantel abtragen) in `hf`.
    fn limit_to_mantles(&self, hf: &mut HeightField, ids: &[ToolpathId]) {
        for m in ids.iter().filter_map(|id| self.toolpaths.get(id)?.cut_mantle()) {
            hf.limit_to_mantle(&m);
        }
    }

    pub fn rebuild_heightfield(&mut self, force_new_grid: bool) {
        self.rest_caught_up();
        let Some(stock) = self.stock.clone() else {
            self.heightfield = None;
            self.rest3d = None;
            self.invalidate_rest_material_comparison();
            self.occupancy = None;
            self.invalidate_octree();
            return;
        };
        self.bind_rest_cache();
        let progress = self.playback.progress.clamp(0.0, 1.0);
        let active = self.active_toolpath;
        let step = (stock.size().x / self.heightfield_resolution as f64).max(0.2);
        let mut hf_reset_ms = 0.0_f64;
        let mut hf_carve_ms = 0.0_f64;

        // Phase 9.3: cumulative plan playback reapplies prior paths with remap.
        let use_cumulative = self.playback_cumulative
            && active.is_some()
            && !self.toolpath_playback_order.is_empty();

        if use_cumulative {
            let active_id = active.unwrap();
            let end_idx = self
                .toolpath_playback_order
                .iter()
                .position(|id| *id == active_id)
                .unwrap_or(0);
            let mut built: Option<HeightField> = None;
            let mut kept: Vec<HeightField> = Vec::new();
            // On from the field after the paths before, when it is kept.
            let ids = self.toolpath_playback_order[..=end_idx].to_vec();
            let keys = self.rest_keys(&ids);
            let mut start = 0;
            if let Some((n, f)) = self.rest_cache.field(&keys[..=end_idx]) {
                (start, built, kept) = (n, f.built, f.kept);
                self.heightfield_frame = f.frame;
            }
            for (i, tid) in ids.iter().enumerate().skip(start) {
                let Some(path) = self.toolpaths.get(tid).cloned() else {
                    continue;
                };
                let frame = self.toolpath_frames.get(tid).copied();
                let radius = self.toolpath_tool_radius.get(tid).copied().unwrap_or(5.0);
                let profile = self
                    .toolpath_removal_profile
                    .get(tid)
                    .copied()
                    .unwrap_or(RemovalProfile::FlatEnd);
                let prog = if i == end_idx { progress } else { 1.0 };
                match (&mut built, frame) {
                    (None, Some(f)) => {
                        let t0 = Instant::now();
                        let mut hf = HeightField::from_stock_in_frame(
                            &stock,
                            self.heightfield_resolution,
                            &f,
                        );
                        hf_reset_ms += t0.elapsed().as_secs_f64() * 1000.0;
                        let t1 = Instant::now();
                        hf.apply_toolpath_append_with_profile_ex(
                            &path,
                            prog,
                            radius,
                            step,
                            profile,
                            Some(f.z),
                        );
                        hf_carve_ms += t1.elapsed().as_secs_f64() * 1000.0;
                        self.heightfield_frame = Some(f);
                        built = Some(hf);
                    }
                    (None, None) => {
                        let t0 = Instant::now();
                        let mut hf = HeightField::from_stock(&stock, self.heightfield_resolution);
                        hf_reset_ms += t0.elapsed().as_secs_f64() * 1000.0;
                        let t1 = Instant::now();
                        hf.apply_toolpath_append_with_profile_ex(
                            &path, prog, radius, step, profile, None,
                        );
                        hf_carve_ms += t1.elapsed().as_secs_f64() * 1000.0;
                        self.heightfield_frame = None;
                        built = Some(hf);
                    }
                    (Some(hf), Some(f)) => {
                        if !hf.frame_matches(&f) {
                            let t0 = Instant::now();
                            hf.switch_frame(&stock, &f, self.heightfield_resolution, &mut kept);
                            hf_reset_ms += t0.elapsed().as_secs_f64() * 1000.0;
                        }
                        let t1 = Instant::now();
                        hf.apply_toolpath_append_with_profile_ex(
                            &path,
                            prog,
                            radius,
                            step,
                            profile,
                            Some(f.z),
                        );
                        hf_carve_ms += t1.elapsed().as_secs_f64() * 1000.0;
                        self.heightfield_frame = Some(f);
                    }
                    (Some(hf), None) => {
                        // Phase 9.4: framed → frameless is unsupported for cumulative
                        // remaining transfer. Refuse silent loss: keep prior framed
                        // field and skip this world-mode path in the cumulative chain.
                        if hf.frame.is_some() {
                            eprintln!(
                                "cam-develop: cumulative playback skips frameless path \
                                 after framed field (unsupported remap)"
                            );
                            break;
                        }
                        let t1 = Instant::now();
                        hf.apply_toolpath_append_with_profile_ex(
                            &path, prog, radius, step, profile, None,
                        );
                        hf_carve_ms += t1.elapsed().as_secs_f64() * 1000.0;
                        self.heightfield_frame = None;
                    }
                }
                // After a frame change too: a field seen from the side knows
                // no more than half of the turned cut.
                if let Some(hf) = built.as_mut() {
                    self.limit_to_mantles(hf, &ids[..if prog >= 1.0 { i + 1 } else { i }]);
                }
                if i < end_idx {
                    let state = super::rest_cache::FieldState { built: built.clone(), kept: kept.clone(), frame: self.heightfield_frame };
                    self.rest_cache.keep_field(keys[i + 1], state);
                }
            }
            self.heightfield = built;
            self.heightfield_progress_cached = progress;
            self.heightfield_path_cached = active;
            self.heightfield_cumulative_cached = true;
            self.last_direct_hf_reset_ms = hf_reset_ms;
            self.last_direct_hf_carve_ms = hf_carve_ms;
            let _ = self.rebuild_rest3d_timed();
            let t_occ = Instant::now();
            self.rebuild_occupancy();
            self.last_direct_occupancy_ms = t_occ.elapsed().as_secs_f64() * 1000.0;
            self.sync_octree_after_occupancy_change();
            return;
        }

        // Single-path mode (Phase 9.2): virgin in active frame + active path only.
        if let Some(tid) = active {
            if let Some(f) = self.toolpath_frames.get(&tid).copied() {
                self.heightfield_frame = Some(f);
            }
        }
        let frame_mismatch = match (self.heightfield.as_ref(), self.heightfield_frame) {
            (Some(hf), Some(f)) => !hf.frame_matches(&f),
            (Some(hf), None) => hf.frame.is_some(),
            (None, _) => true,
        };
        if force_new_grid || self.heightfield.is_none() || frame_mismatch {
            let t0 = Instant::now();
            self.heightfield = Some(match self.heightfield_frame {
                Some(f) => {
                    HeightField::from_stock_in_frame(&stock, self.heightfield_resolution, &f)
                }
                None => HeightField::from_stock(&stock, self.heightfield_resolution),
            });
            hf_reset_ms += t0.elapsed().as_secs_f64() * 1000.0;
        }
        let (radius, profile) = if let Some(tid) = active {
            (
                self.toolpath_tool_radius.get(&tid).copied().unwrap_or(5.0),
                self.toolpath_removal_profile
                    .get(&tid)
                    .copied()
                    .unwrap_or(RemovalProfile::FlatEnd),
            )
        } else {
            self.active_tool_spec()
                .map(|t| (t.diameter * 0.5, RemovalProfile::from_tool(t)))
                .unwrap_or((5.0, RemovalProfile::FlatEnd))
        };
        let path = self.active_path().cloned();
        let axis = self.heightfield_frame.map(|f| f.z);
        if let (Some(hf), Some(path)) = (self.heightfield.as_mut(), path) {
            let t0 = Instant::now();
            hf.reset();
            hf_reset_ms += t0.elapsed().as_secs_f64() * 1000.0;
            let t1 = Instant::now();
            hf.apply_toolpath_append_with_profile_ex(&path, progress, radius, step, profile, axis);
            hf_carve_ms += t1.elapsed().as_secs_f64() * 1000.0;
            self.heightfield_progress_cached = progress;
        } else if let Some(hf) = self.heightfield.as_mut() {
            let t0 = Instant::now();
            hf.reset();
            hf_reset_ms += t0.elapsed().as_secs_f64() * 1000.0;
            self.heightfield_progress_cached = progress;
        }
        self.heightfield_path_cached = active;
        self.heightfield_cumulative_cached = false;
        self.last_direct_hf_reset_ms = hf_reset_ms;
        self.last_direct_hf_carve_ms = hf_carve_ms;
        let _ = self.rebuild_rest3d_timed();
        let t_occ = Instant::now();
        self.rebuild_occupancy();
        self.last_direct_occupancy_ms = t_occ.elapsed().as_secs_f64() * 1000.0;
        self.sync_octree_after_occupancy_change();
    }

    /// Phase 10.4 — load a synthetic RestVolume3D demo into the session (same pipeline as CAM).
    ///
    /// Creates stock + carved RestVolume3D and uploads Restmesh. No parallel simulator.
    pub fn load_synthetic_rest_demo(
        &mut self,
        scene: &mut Scene,
        kind: &str,
        cell_mm: f64,
    ) -> Result<String, String> {
        use crate::cam::stock::StockBox;
        use crate::geometry::bounding_box::Aabb;
        use glam::dvec3;

        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 20.0),
            },
            0.0,
        );
        self.stock = Some(stock.clone());
        self.rest3d_max_cell_mm = cell_mm;
        let mut vol = RestVolume3D::from_stock(&stock, cell_mm);
        let tip = dvec3(20.0, 20.0, 10.0);
        let r = 5.0_f64;
        let label = match kind {
            "flat" | "flatend" => {
                vol.carve_flat_cylinder(tip, DVec3::Z, r, 10.0);
                "FlatEnd-Zylinder"
            }
            "flat_axial" => {
                let tp = crate::cam::toolpath::Toolpath::new(
                    crate::scene::object_id::ToolpathId(9001),
                    "flat_axial",
                    vec![
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(20.0, 20.0, 16.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(20.0, 20.0, 6.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                    ],
                );
                vol.apply_toolpath_append(&tp, 1.0, r, DVec3::Z, RemovalProfile::FlatEnd, 10.0);
                "FlatEnd axial Sweep"
            }
            "flat_turn" => {
                let tp = crate::cam::toolpath::Toolpath::new(
                    crate::scene::object_id::ToolpathId(9002),
                    "flat_turn",
                    vec![
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(10.0, 20.0, 10.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(20.0, 20.0, 10.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(20.0, 30.0, 10.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                    ],
                );
                vol.apply_toolpath_append(&tp, 1.0, r, DVec3::Z, RemovalProfile::FlatEnd, 10.0);
                "FlatEnd Richtungswechsel"
            }
            "ball_hemi" => {
                vol.carve_ball_nose(tip, DVec3::Z, r, r);
                "BallNose Halbkugel"
            }
            "ball_flute" => {
                vol.carve_ball_nose(dvec3(20.0, 20.0, 5.0), DVec3::Z, r, 12.0);
                "BallNose Halbkugel+Flute"
            }
            "ball_turn" => {
                let tp = crate::cam::toolpath::Toolpath::new(
                    crate::scene::object_id::ToolpathId(9003),
                    "ball_turn",
                    vec![
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(14.0, 14.0, 8.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(20.0, 14.0, 8.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(20.0, 26.0, 8.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                    ],
                );
                vol.apply_toolpath_append(&tp, 1.0, r, DVec3::Z, RemovalProfile::BallNose, 12.0);
                "BallNose Richtungswechsel"
            }
            other => {
                return Err(format!(
                    "unbekanntes Demo '{other}' (flat|flat_axial|flat_turn|ball_hemi|ball_flute|ball_turn)"
                ));
            }
        };
        let removed = vol.removed_volume_mm3();
        let carved = vol.carved_cells;
        self.rest3d = Some(vol);
        self.invalidate_rest_material_comparison();
        self.remaining_mesh_from_rest3d = true;
        self.show_remaining_mesh = true;
        let _ = self.push_remaining_mesh(scene);
        self.rebuild_occupancy();
        Ok(format!(
            "demo-restmesh {label} cell={cell_mm} carved={carved} removed={removed:.1}mm³"
        ))
    }

    /// Like [`Self::rebuild_rest3d`] but returns virgin / carve timing (Phase 12.1).
    /// On a stock an earlier clamping left: `path` touches no material that
    /// is still there — the stock's own fine columns (exact) where the plan's
    /// rest volume (coarser at walls, never less) still holds material.
    pub(super) fn taken_stock_misses(&self, rest: Option<&RestVolume3D>, path: &Toolpath, tool: &CuttingToolSpec) -> bool {
        use crate::cam::stock::StockShape;
        let (Some(stock), Some(rest)) = (self.stock.as_ref(), rest) else { return false };
        let StockShape::Columns { bounds, nx, ny, .. } = &stock.shape else { return false };
        let cell = (bounds.size().x / *nx as f64).max(bounds.size().y / *ny as f64);
        crate::cam::stock::path_misses_columns(path, tool, cell, |x, y, lo, hi| {
            let (Some(s), Some(r)) = (stock.column_at(x, y), rest.dexel_ray_at(x, y)) else { return false };
            s.iter().any(|a| r.iter().any(|b| a[1].min(b[1]).min(hi) - a[0].max(b[0]).max(lo) > 1e-6))
        })
    }

    /// Cell of the fine balance grid around a pocket on a column stock [mm].
    const FINE_BALANCE_CELL_MM: f64 = 0.25;
    /// Most cells per axis of that grid.
    const FINE_BALANCE_MAX_CELLS: usize = 256;

    /// The material of a pocket on a stock an earlier clamping left, on a
    /// fine grid: the stock's columns over the pocket outline (and a tool's
    /// reach around it), from its floor up, less what this plan took before
    /// (`rest`'s rays). `None` on another stock or without an outline.
    pub(super) fn fine_pocket_volume(&self, rest: &RestVolume3D, region: &crate::cam::pocket_strategy::PocketRegion) -> Option<RestVolume3D> {
        let stock = self.stock.as_ref()?;
        if !matches!(stock.shape, crate::cam::stock::StockShape::Columns { .. }) || region.outer_polyline.len() < 3 {
            return None;
        }
        let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
        for p in &region.outer_polyline {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        let floor = region.outer_polyline.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
        let area = Aabb { min: DVec3::new(lo.x - 1.0, lo.y - 1.0, floor - 1.0), max: DVec3::new(hi.x + 1.0, hi.y + 1.0, stock.aabb.max.z) };
        let crop = stock.columns_within(&area)?;
        let mut fine = RestVolume3D::from_stock_ex(&crop, Self::FINE_BALANCE_CELL_MM, Self::FINE_BALANCE_MAX_CELLS);
        for iz in 0..fine.nz {
            for iy in 0..fine.ny {
                for ix in 0..fine.nx {
                    if !fine.is_occupied(ix, iy, iz) {
                        continue;
                    }
                    let c = fine.cell_center(ix, iy, iz);
                    let kept = rest.dexel_ray_at(c.x, c.y).is_some_and(|r| r.iter().any(|iv| c.z >= iv[0] - 1e-9 && c.z <= iv[1] + 1e-9));
                    if !kept {
                        fine.set_occupied(ix, iy, iz, false);
                    }
                }
            }
        }
        Some(fine)
    }

    /// The material of a pocket whose corners are reworked, on a fine grid:
    /// what stands in them is narrower than a cell of the plan's volume, its
    /// balance would be drawn on walls and rounding alone. The stock over the
    /// outline from its floor up along `axis`, less every path accepted
    /// before. `cell`: its cells [mm].
    pub(super) fn fine_corner_volume(&self, outline: &[DVec3], axis: DVec3, cell: f64, priors: &[GuardPrior]) -> Option<RestVolume3D> {
        let stock = self.stock.as_ref()?;
        let first = *outline.first().filter(|_| outline.len() >= 3)?;
        let (lo, hi) = outline.iter().fold((first, first), |(a, b), p| (a.min(*p), b.max(*p)));
        let sub = if axis.z >= 1.0 - 1e-6 {
            Aabb { min: DVec3::new(lo.x - 1.0, lo.y - 1.0, hi.z - 1.0), max: DVec3::new(hi.x + 1.0, hi.y + 1.0, stock.aabb.max.z) }
        } else {
            // Turned: the outline and, along the tool axis, the way out of
            // the stock.
            let out = axis * stock.aabb.size().length();
            let (lo, hi) = (lo - DVec3::ONE, hi + DVec3::ONE);
            Aabb { min: lo.min(lo + out).max(stock.aabb.min), max: hi.max(hi + out).min(stock.aabb.max) }
        };
        if sub.size().min_element() <= 1e-9 {
            return None;
        }
        let mut fine = RestVolume3D::from_stock_ex(&stock.window(sub), cell.max(Self::FINE_BALANCE_CELL_MM), Self::FINE_BALANCE_MAX_CELLS).cells_only();
        for (path, r, profile, axis) in priors {
            let flute = self.toolpath_flute_length.get(&path.id).copied().unwrap_or(0.0);
            Self::carve_near(&mut fine, path, *r, *axis, *profile, flute);
        }
        Some(fine)
    }

    /// Takes off `vol` what `path` cuts of it. `vol` is a small window of the
    /// part: motions that stay clear of it are passed over, and a flat end
    /// mill is swept exactly instead of stamped every half cell.
    pub(super) fn carve_near(vol: &mut RestVolume3D, path: &Toolpath, r: f64, axis: DVec3, profile: RemovalProfile, flute: f64) {
        let upright = axis.z >= 1.0 - 1e-9;
        if path.is_simultaneous() || !(upright || matches!(profile, RemovalProfile::FlatEnd)) {
            vol.apply_toolpath_append(path, 1.0, r, axis, profile, flute);
            return;
        }
        let (lo, hi) = (vol.bounds.min, vol.bounds.max);
        // (The cutter counts up to a cell wider than it is.)
        let reach = r + vol.cell_size().max_element();
        let near = |a: DVec3, b: DVec3| {
            if !upright {
                // The cutter lies across: its whole length counts.
                let up = axis * flute;
                let (min, max) = (a.min(b).min(a + up).min(b + up), a.max(b).max(a + up).max(b + up));
                return (0..3).all(|k| min[k] - reach <= hi[k] && max[k] + reach >= lo[k]);
            }
            let (min, max) = (a.min(b), a.max(b));
            min.z <= hi.z && (0..2).all(|k| min[k] - reach <= hi[k] && max[k] + reach >= lo[k])
        };
        if matches!(profile, RemovalProfile::FlatEnd) {
            for w in path.points.windows(2).filter(|w| w[1].motion == crate::cam::toolpath::MotionType::Feed && near(w[0].position, w[1].position)) {
                vol.carve_flat_cylinder_sweep(w[0].position, w[1].position, axis, r, flute);
            }
            return;
        }
        let mut part = path.clone();
        for k in 1..part.points.len() {
            if !near(path.points[k - 1].position, path.points[k].position) {
                part.points[k].motion = crate::cam::toolpath::MotionType::Rapid;
            }
        }
        vol.apply_toolpath_append(&part, 1.0, r, axis, profile, flute);
    }

    /// [`crate::cam::stock::trim_path_to_columns`] on the stock an earlier
    /// clamping left, less what this plan took before (`rest`); `false`
    /// when nothing of the path cuts. Unchanged without such a stock.
    pub(super) fn trim_to_taken_stock(&self, rest: Option<&RestVolume3D>, path: &mut Toolpath, tool: &CuttingToolSpec) -> bool {
        use crate::cam::stock::StockShape;
        let (Some(stock), Some(rest)) = (self.stock.as_ref(), rest) else { return true };
        let StockShape::Columns { bounds, nx, ny, .. } = &stock.shape else { return true };
        let cell = (bounds.size().x / *nx as f64).max(bounds.size().y / *ny as f64);
        crate::cam::stock::trim_path_to_columns(path, tool, cell, |x, y, lo, hi| {
            let (Some(s), Some(r)) = (stock.column_at(x, y), rest.dexel_ray_at(x, y)) else { return false };
            s.iter().any(|a| r.iter().any(|b| a[1].min(b[1]).min(hi) - a[0].max(b[0]).max(lo) > 1e-6))
        })
    }

    /// [`crate::cam::stock::trim_path_to_rest`] on what the operations
    /// before left in this plan (`rest`). `clearance`: the entry clearance
    /// beside the stock; `guard_cell`: cell of the field the entries are
    /// judged on.
    pub(super) fn trim_to_rest(&self, rest: &RestVolume3D, path: &mut Toolpath, tool: &CuttingToolSpec, clearance: f64, guard_cell: f64) {
        let Some(stock) = self.stock.as_ref() else { return };
        let ((nx, ny), size) = (rest.dexel_dims(), rest.bounds.size());
        let cell = (size.x / nx.max(1) as f64).max(size.y / ny.max(1) as f64);
        let (bb, r) = (stock.aabb, 0.5 * tool.diameter);
        let plain = matches!(stock.shape, crate::cam::stock::StockShape::Aabb);
        // Over the stock, or as far beside it as an entry from outside.
        let may_descend = |p: DVec3| {
            let d = (p - p.clamp(bb.min, bb.max)).truncate().length();
            (plain && d <= (r - 2.0 * guard_cell).max(0.0)) || d >= r + clearance + guard_cell
        };
        crate::cam::stock::trim_path_to_rest(
            path,
            tool,
            cell,
            |x, y, lo, hi| rest.dexel_ray_at(x, y).is_some_and(|r| r.iter().any(|b| b[1].min(hi) - b[0].max(lo) > 1e-6)),
            1.5 * guard_cell,
            may_descend,
        );
    }

    /// Carve toolpath `tid` up to `prog` (0…1) into `vol`, with its tool.
    pub(super) fn carve_path_into(&self, vol: &mut RestVolume3D, tid: ToolpathId, prog: f64) {
        let Some(path) = self.toolpaths.get(&tid) else {
            return;
        };
        let radius = self.toolpath_tool_radius.get(&tid).copied().unwrap_or(5.0);
        let profile = self.toolpath_removal_profile.get(&tid).copied().unwrap_or(RemovalProfile::FlatEnd);
        let axis = self.toolpath_frames.get(&tid).map(|f| f.z).unwrap_or(DVec3::Z);
        let flute = self.toolpath_flute_length.get(&tid).copied().unwrap_or_else(|| (radius * 4.0).max(8.0));
        vol.apply_toolpath_append(path, prog, radius, axis, profile, flute);
    }

    /// What is left of the stock after every path of the plan, in playback
    /// order (2026-12-23): the stock of the next clamping. Columns of the
    /// simulation's display rays, at most [`FINISHED_STOCK_COLUMNS`] of
    /// them: several rays make one column holding all their material
    /// (never less than is there).
    pub fn finished_stock(&self) -> Result<StockBox, String> {
        let stock = self.stock.as_ref().ok_or_else(|| t!("session.finished_no_stock").to_string())?;
        if self.rotary_mount.is_some() {
            return Err(t!("session.finished_rotary").into());
        }
        let order: Vec<ToolpathId> = self.toolpath_playback_order.iter().copied().filter(|t| self.toolpaths.contains_key(t)).collect();
        if order.is_empty() {
            return Err(t!("session.finished_no_paths").into());
        }
        // Only what the spindle cuts (2026-12-23): a path along a normal the
        // spindle cannot take is shown (limited, not exported), never
        // milled — its stock is still there for the next clamping.
        let max_tilt = crate::cam::machine_kinematics::MACHINE_PARALLEL_MAX_DEG.to_radians().cos();
        let cut = |t: &ToolpathId| self.toolpath_frames.get(t).is_none_or(|f| f.z.normalize_or_zero().dot(DVec3::Z) >= max_tilt);
        let mut vol = RestVolume3D::from_stock_ex(stock, self.rest3d_max_cell_mm, self.rest3d_max_cells_per_axis.max(8));
        for tid in order.into_iter().filter(cut) {
            self.carve_path_into(&mut vol, tid, 1.0);
        }
        Self::stock_of_rest(&vol, None).ok_or_else(|| t!("session.finished_empty").to_string())
    }

    /// The material of `vol` as a column stock (see [`Self::finished_stock`]);
    /// `plate_z`: the span of a sacrificial plate under it, material as well.
    /// `None` without any material.
    pub(super) fn stock_of_rest(vol: &RestVolume3D, plate_z: Option<[f64; 2]>) -> Option<StockBox> {
        let (fnx, fny) = vol.dexel_dims();
        let step = ((fnx * fny) as f64 / FINISHED_STOCK_COLUMNS as f64).sqrt().ceil().max(1.0) as usize;
        let (nx, ny) = (fnx.div_ceil(step), fny.div_ceil(step));
        // The columns cover the grid exactly; a ray goes to the column its
        // middle lies in.
        let b = vol.bounds;
        let col_of = |f: usize, fn_: usize, n: usize| ((f as f64 + 0.5) / fn_ as f64 * n as f64).floor().min(n as f64 - 1.0) as usize;
        let mut cols = vec![Vec::new(); nx * ny];
        for fy in 0..fny {
            for fx in 0..fnx {
                let col = &mut cols[col_of(fx, fnx, nx) + col_of(fy, fny, ny) * nx];
                for iv in vol.dexel_ray(fx, fy) {
                    crate::cam::rest_dexel::add(col, iv[0], iv[1]);
                }
            }
        }
        if let Some([lo, hi]) = plate_z.filter(|p| p[1] > p[0]) {
            for col in &mut cols {
                crate::cam::rest_dexel::add(col, lo, hi);
            }
        }
        StockBox::from_columns(b, nx, ny, cols)
    }

    pub fn rebuild_rest3d_timed(&mut self) -> (f64, f64, bool, [f64; 3], [usize; 3]) {
        let Some(stock) = self.stock.clone() else {
            self.rest3d = None;
            self.invalidate_rest_material_comparison();
            self.last_direct_rest3d_virgin_ms = 0.0;
            self.last_direct_rest3d_carve_ms = 0.0;
            return (0.0, 0.0, false, [0.0; 3], [0; 3]);
        };
        let max_n = self.rest3d_max_cells_per_axis.max(8);
        let (_, _, _, _planned_cell, capped) =
            StockBox::plan_occupancy_dims(&stock.aabb, self.rest3d_max_cell_mm.max(0.25), max_n);
        self.bind_rest_cache();
        let progress = self.playback.progress.clamp(0.0, 1.0);
        let (paths, _) = self.rest_paths();
        let (vol, virgin_ms, mut carve_ms) = self.carve_rest(&stock, &paths, progress);
        let grid = [vol.nx, vol.ny, vol.nz];
        let actual_cell = [vol.cell_size().x, vol.cell_size().y, vol.cell_size().z];
        // Freeing the volume before takes 5 ms and more under Windows.
        let t_swap = Instant::now();
        self.rest3d = Some(vol);
        carve_ms += t_swap.elapsed().as_secs_f64() * 1000.0;
        self.invalidate_rest_material_comparison();
        self.last_direct_rest3d_virgin_ms = virgin_ms;
        self.last_direct_rest3d_carve_ms = carve_ms;
        self.last_direct_cell_capped = capped;
        self.last_direct_actual_cell = actual_cell;
        self.last_direct_grid = grid;
        (virgin_ms, carve_ms, capped, actual_cell, grid)
    }

    /// Upload / refresh RemainingStock scene mesh (3D Occupancy or HeightField).
    ///
    /// Empty Occupancy → empty mesh (no dummy vertices). GPU upload is skipped for
    /// empty buffers. Visibility is suppressed while [`Self::rest_material_stale`].
    pub fn push_remaining_mesh(&mut self, scene: &mut Scene) -> bool {
        // Behind the playback position: made when it is there.
        if self.rest_is_behind() {
            return true;
        }
        scene.ensure_default_materials();
        let mesh_id = self
            .remaining_mesh_id
            .unwrap_or_else(|| MeshId(9_000_000 + self.ids.next()));
        self.remaining_mesh_id = Some(mesh_id);

        if let Some(r3) = self.rest3d.as_ref().filter(|_| self.remaining_mesh_from_rest3d) {
            let bounds = r3.bounds;
            if self.sync_radial(scene, mesh_id, false).is_some() {
                self.show_rest_object(scene, mesh_id, Some(bounds));
                let mat = if scene.mesh_colors.contains_key(&mesh_id) { MaterialId(10) } else { Scene::default_material_for(ObjectKind::RemainingStock) };
                if let Some(oid) = self.remaining_object {
                    let _ = scene.set_material(oid, mat);
                }
                return true;
            }
        } else {
            self.drop_radial(scene);
        }

        let mut colors = None;
        let (mesh, bounds, occupied) = if self.remaining_mesh_from_rest3d {
            if let Some(r3) = self.rest3d.as_ref() {
                let occ = r3.occupied_count();
                let (m, c) = rest_display_mesh(
                    r3,
                    scene,
                    mesh_id,
                    self.rest_compare_colors,
                    &mut self.part_dexels,
                    &self.part_compare,
                );
                colors = c;
                (m, Some(r3.bounds), occ)
            } else if let Some(hf) = self.heightfield.as_ref() {
                (
                    hf.to_render_mesh(mesh_id),
                    Some(hf.world_aabb()),
                    usize::MAX,
                )
            } else {
                self.clear_remaining_mesh(scene);
                return false;
            }
        } else if let Some(hf) = self.heightfield.as_ref() {
            (
                hf.to_render_mesh(mesh_id),
                Some(hf.world_aabb()),
                usize::MAX,
            )
        } else {
            self.clear_remaining_mesh(scene);
            return false;
        };
        // Empty mesh is valid; never invent vertices. Renderer skips empty GPU upload.
        // M42: with no occupied cell the mesh may only show dexel material (thin
        // layers below a cell centre) — never invented vertices.
        debug_assert!(
            occupied != 0
                || mesh.vertices.is_empty()
                || self.rest3d.as_ref().is_some_and(|r| r.has_dexel_material()),
            "empty Occupancy must not produce remaining-stock triangles"
        );
        scene.render_meshes.insert(mesh_id, mesh);
        self.show_rest_object(scene, mesh_id, bounds);
        set_rest_colors(scene, self.remaining_object, mesh_id, colors);
        true
    }

    /// The scene object of the rest material over its mesh.
    pub(super) fn show_rest_object(&mut self, scene: &mut Scene, mesh_id: MeshId, bounds: Option<Aabb>) {
        let visible = self.show_remaining_mesh && !self.rest_material_stale;
        if let Some(oid) = self.remaining_object {
            if let Some(obj) = scene.get_mut(oid) {
                obj.mesh_id = Some(mesh_id);
                obj.bounding_box = bounds;
                obj.transform = Transform3::identity();
                obj.visible = visible;
            }
        } else {
            let oid = Self::alloc_scene_id(scene);
            let _ = scene.add(
                SceneObject::new(oid, t!("session.remaining_stock"), ObjectKind::RemainingStock)
                    .with_mesh(mesh_id)
                    .with_material(Scene::default_material_for(ObjectKind::RemainingStock))
                    .with_bounds(bounds),
            );
            self.remaining_object = Some(oid);
            if let Some(obj) = scene.get_mut(oid) {
                obj.visible = visible;
            }
        }
        // Stock AABB wire is reference geometry only (not remaining material).
        if let Some(oid) = self.stock_object {
            let emptyish = matches!(
                self.rest_material_display(),
                RestMaterialDisplayKind::Empty | RestMaterialDisplayKind::NearEmpty
            );
            let show_wire = self.show_stock || (self.show_stock_wire_reference && emptyish);
            let _ = scene.set_visible(oid, show_wire);
        }
        self.remaining_mesh_gpu_dirty = true;
    }
}

//! Seeking in the playback, the occupancy and the adaptive octree (built at once or in the background).

use super::*;

impl CamSession {
    /// Queue a Seek without presenting the previous mesh as the new result.
    pub fn request_seek_progress(&mut self, scene: &mut Scene, progress: f64) {
        self.pending_seek_progress = Some(progress.clamp(0.0, 1.0));
        self.rest_material_stale = true;
        self.invalidate_rest_material_comparison();
        // Hide remaining mesh while stale so an old Occupancy mesh is not read as current.
        if let Some(oid) = self.remaining_object {
            let _ = scene.set_visible(oid, false);
        }
    }

    /// Apply [`Self::pending_seek_progress`] with a single Full-Rebuild (Phase 12.1).
    ///
    /// Returns `true` when a rebuild ran (GPU remesh likely needed).
    pub fn flush_pending_seek(&mut self, scene: &mut Scene) -> bool {
        let Some(p) = self.pending_seek_progress.take() else {
            return false;
        };
        self.playback.progress = p;
        self.playback.playing = false;
        if self.background_rest {
            self.follow_playback(false);
            return false;
        }
        let t0 = Instant::now();
        let t_hf = Instant::now();
        self.rebuild_heightfield(false);
        let hf_ms = t_hf.elapsed().as_secs_f64() * 1000.0;
        let t_m = Instant::now();
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        let mesh_ms = t_m.elapsed().as_secs_f64() * 1000.0;
        let total_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let (
            occupied,
            virgin_occupied,
            remaining_mm3,
            grid,
            cell,
        ) = match self.rest3d.as_ref() {
            Some(r3) => (
                r3.occupied_count(),
                r3.virgin_occupied_count(),
                r3.remaining_volume_mm3(),
                [r3.nx, r3.ny, r3.nz],
                [r3.cell_size().x, r3.cell_size().y, r3.cell_size().z],
            ),
            None => (0, 0, 0.0, [0; 3], [0.0; 3]),
        };
        self.rest_material_stale = false;
        // The mesh was pushed while still stale (hidden): show the rebuilt
        // rest material again — after a pause the removal stays visible.
        if self.show_remaining_mesh {
            if let Some(oid) = self.remaining_object {
                let _ = scene.set_visible(oid, true);
            }
        }
        self.last_seek_profile = Some(self.make_seek_profile(
            total_ms,
            mesh_ms,
            0.0,
            occupied,
            virgin_occupied,
            remaining_mm3,
            cell,
            grid,
        ));
        let _ = hf_ms;
        true
    }

    pub(super) fn make_seek_profile(
        &self,
        total_ms: f64,
        mesh_ms: f64,
        gpu_upload_ms: f64,
        occupied: usize,
        virgin_occupied: usize,
        remaining_mm3: f64,
        actual_cell: [f64; 3],
        grid: [usize; 3],
    ) -> SeekRebuildProfile {
        let rest_v = self.last_direct_rest3d_virgin_ms;
        let rest_c = self.last_direct_rest3d_carve_ms;
        let hf_r = self.last_direct_hf_reset_ms;
        let hf_c = self.last_direct_hf_carve_ms;
        let occ = self.last_direct_occupancy_ms;
        let oct = self.last_direct_octree_ms;
        let oct_lookup = self.last_direct_octree_cache_lookup_ms;
        let disp = self.last_direct_dispatch_ms;
        // Exclusive: lookup is outside build; only count build in octree_ms.
        let accounted =
            rest_v + rest_c + hf_r + hf_c + occ + oct + oct_lookup + disp + mesh_ms + gpu_upload_ms;
        SeekRebuildProfile {
            rest3d_virgin_ms: rest_v,
            rest3d_carve_ms: rest_c,
            hf_reset_ms: hf_r,
            hf_carve_ms: hf_c,
            occupancy_ms: occ,
            octree_ms: oct,
            octree_build_ms: oct,
            octree_cache_lookup_ms: oct_lookup,
            octree_cache_hit: self.last_direct_octree_cache_hit,
            octree_cache_miss: self.last_direct_octree_cache_miss,
            octree_built: self.last_direct_octree_built,
            octree_skipped: self.last_direct_octree_skipped,
            octree_nodes: self.last_direct_octree_nodes,
            octree_leaves: self.last_direct_octree_leaves,
            dispatch_ms: disp,
            mesh_ms,
            gpu_upload_ms,
            accounted_ms: accounted,
            unaccounted_ms: (total_ms - accounted).max(0.0),
            total_ms,
            direct_same_pass: true,
            virgin_ms: rest_v,
            carve_ms: rest_c,
            heightfield_ms: hf_r + hf_c,
            occupied,
            virgin_occupied,
            remaining_mm3,
            display: self.rest_material_display(),
            actual_cell_mm: actual_cell,
            grid,
        }
    }

    #[cfg(test)]
    /// Full HeightField + RestVolume3D + mesh rebuild with **direct same-pass** timings.
    ///
    /// Phase 12.3: includes occupancy + octree exclusive times; `unaccounted_ms` must be small.
    pub fn rebuild_rest_material_profiled(
        &mut self,
        scene: &mut Scene,
        force_new_grid: bool,
    ) -> SeekRebuildProfile {
        let t0 = Instant::now();
        let t_disp = Instant::now();
        // Lightweight dispatch: resolve active path / cumulative end index.
        let _ = self.active_toolpath;
        let _ = self.toolpath_playback_order.len();
        self.last_direct_dispatch_ms = t_disp.elapsed().as_secs_f64() * 1000.0;
        self.rebuild_heightfield(force_new_grid);
        let actual_cell = self.last_direct_actual_cell;
        let grid = self.last_direct_grid;

        let t_m = Instant::now();
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        let mesh_ms = t_m.elapsed().as_secs_f64() * 1000.0;
        let total_ms = t0.elapsed().as_secs_f64() * 1000.0;

        let (occupied, virgin_occupied, remaining_mm3) = if let Some(r3) = self.rest3d.as_ref() {
            (
                r3.occupied_count(),
                r3.virgin_occupied_count(),
                r3.remaining_volume_mm3(),
            )
        } else {
            (0, 0, 0.0)
        };

        let profile = self.make_seek_profile(
            total_ms,
            mesh_ms,
            0.0,
            occupied,
            virgin_occupied,
            remaining_mm3,
            actual_cell,
            grid,
        );
        self.rest_material_stale = false;
        self.last_seek_profile = Some(profile.clone());
        profile
    }

    pub fn rebuild_occupancy(&mut self) {
        // Prefer 3D remaining when present (Phase 10); else HF extrusion.
        if let Some(r3) = self.rest3d.as_ref() {
            self.occupancy = Some(OccupancyGrid::from_rest_volume3d(
                r3,
                self.occupancy_resolution,
            ));
            return;
        }
        self.occupancy = self
            .heightfield
            .as_ref()
            .map(|hf| OccupancyGrid::from_heightfield(hf, self.occupancy_resolution));
    }

    /// Mark derived AdaptiveOctree as not current (Phase 12.4–12.6).
    ///
    /// Drops the published tree. In-flight workers are cancelled cooperatively;
    /// stale results are discarded on poll via request generation.
    pub fn invalidate_octree(&mut self) {
        self.octree = None;
        self.octree_cache_key = None;
        self.last_direct_octree_nodes = 0;
        self.last_direct_octree_leaves = 0;
        self.bump_octree_request_generation();
        if let Some(p) = self.octree_pending.as_ref() {
            p.cancel.store(true, AtomicOrdering::Release);
        }
        if !matches!(self.octree_lifecycle, OctreeLifecycle::Building { .. }) {
            self.octree_lifecycle = OctreeLifecycle::Missing;
        }
    }

    pub(super) fn bump_octree_request_generation(&mut self) {
        self.octree_request_generation = self.octree_request_generation.saturating_add(1);
        self.octree_valid_generation = self.octree_request_generation;
        self.octree_async_timings.request_generation = self.octree_valid_generation;
    }

    pub fn octree_lifecycle(&self) -> &OctreeLifecycle {
        &self.octree_lifecycle
    }

    #[cfg(test)]
    pub fn octree_valid_generation(&self) -> u64 {
        self.octree_valid_generation
    }

    /// True iff session octree matches current RestVolume3D content + depth.
    pub fn octree_is_current(&self) -> bool {
        match self.rest3d.as_ref() {
            Some(r3) => match (&self.octree, &self.octree_cache_key) {
                (Some(_), Some(key)) => {
                    *key == OctreeBuildIdentity::from_rest3d(r3, self.octree_max_depth)
                }
                _ => false,
            },
            None => self.octree.is_some() && self.heightfield.is_some(),
        }
    }

    pub(super) fn current_octree_identity(&self) -> Option<OctreeBuildIdentity> {
        self.rest3d
            .as_ref()
            .map(|r3| OctreeBuildIdentity::from_rest3d(r3, self.octree_max_depth))
    }

    /// After RestVolume3D/HF change: reuse octree on content hit, else invalidate;
    /// demand starts an **async** build (Phase 12.5 / 12.6).
    pub(super) fn sync_octree_after_occupancy_change(&mut self) {
        let t_lookup = Instant::now();
        let demand = self.show_octree;
        let key_now = self.current_octree_identity();

        let hit = match (&self.octree, &self.octree_cache_key, &key_now) {
            (Some(_), Some(cached), Some(now)) if cached == now => true,
            _ => false,
        };
        self.last_direct_octree_cache_lookup_ms = t_lookup.elapsed().as_secs_f64() * 1000.0;
        self.octree_async_timings.cache_lookup_ms = self.last_direct_octree_cache_lookup_ms;
        self.last_direct_octree_cache_hit = hit;
        self.last_direct_octree_cache_miss = !hit;
        self.octree_async_timings.cache_hit = hit;
        self.octree_async_timings.cache_miss = !hit;

        if hit {
            self.last_direct_octree_ms = 0.0;
            self.last_direct_octree_built = false;
            self.last_direct_octree_skipped = !demand;
            if let Some(t) = self.octree.as_ref() {
                self.last_direct_octree_nodes = t.node_count();
                self.last_direct_octree_leaves = t.leaf_count;
            }
            if let Some(id) = key_now {
                self.octree_lifecycle = OctreeLifecycle::Ready {
                    identity: id,
                    request_generation: self.octree_valid_generation,
                };
            }
            return;
        }

        // Miss: drop stale published tree; invalidate prior request gens.
        self.octree = None;
        self.octree_cache_key = None;
        self.last_direct_octree_nodes = 0;
        self.last_direct_octree_leaves = 0;
        self.bump_octree_request_generation();
        if let Some(p) = self.octree_pending.as_ref() {
            p.cancel.store(true, AtomicOrdering::Release);
        }

        if !demand {
            self.last_direct_octree_ms = 0.0;
            self.last_direct_octree_built = false;
            self.last_direct_octree_skipped = true;
            if !matches!(self.octree_lifecycle, OctreeLifecycle::Building { .. }) {
                self.octree_lifecycle = OctreeLifecycle::Missing;
            }
            return;
        }

        self.last_direct_octree_skipped = false;
        let _ = self.request_octree_async();
    }

    /// Synchronous build (tests / reference). Prefer [`Self::ensure_octree`] in the GUI.
    pub fn build_octree_now(&mut self) {
        let t0 = Instant::now();
        if let Some(r3) = self.rest3d.as_ref() {
            let key = OctreeBuildIdentity::from_rest3d(r3, self.octree_max_depth);
            let tree = AdaptiveOctree::from_rest_volume3d(r3, self.octree_max_depth);
            self.last_direct_octree_nodes = tree.node_count();
            self.last_direct_octree_leaves = tree.leaf_count;
            self.octree = Some(tree);
            self.octree_cache_key = Some(key.clone());
            self.bump_octree_request_generation();
            self.octree_lifecycle = OctreeLifecycle::Ready {
                identity: key,
                request_generation: self.octree_valid_generation,
            };
        } else if let Some(hf) = self.heightfield.as_ref() {
            let tree = AdaptiveOctree::from_heightfield(hf, self.octree_max_depth);
            self.last_direct_octree_nodes = tree.node_count();
            self.last_direct_octree_leaves = tree.leaf_count;
            self.octree = Some(tree);
            self.octree_cache_key = None;
            self.octree_lifecycle = OctreeLifecycle::Missing;
        } else {
            self.octree = None;
            self.octree_cache_key = None;
            self.last_direct_octree_nodes = 0;
            self.last_direct_octree_leaves = 0;
            self.octree_lifecycle = OctreeLifecycle::Missing;
        }
        self.last_direct_octree_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_direct_octree_built = self.octree.is_some();
        self.octree_async_timings.build_ms = Some(self.last_direct_octree_ms);
    }

    /// Poll in-flight worker and publish or discard (GUI frame, non-blocking).
    pub fn poll_octree_async(&mut self) {
        let outcome = {
            let Some(pending) = self.octree_pending.as_ref() else {
                return;
            };
            match try_recv_pending(pending) {
                Ok(msg) => {
                    let wait_ms = pending.started.elapsed().as_secs_f64() * 1000.0;
                    Some(Ok((msg, wait_ms)))
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => None,
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    Some(Err(pending.request.clone()))
                }
            }
        };
        let Some(outcome) = outcome else {
            return;
        };
        self.octree_pending = None;
        self.octree_async_timings.worker_active = 0;
        match outcome {
            Err(req) => {
                if req.request_generation != self.octree_valid_generation {
                    self.octree_async_timings.results_discarded += 1;
                    self.octree_async_timings.stale_result_count += 1;
                    self.octree_async_timings.last_discard_reason = Some("stale_disconnect".into());
                    return;
                }
                self.octree_lifecycle = OctreeLifecycle::Failed {
                    identity: req.identity,
                    request_generation: req.request_generation,
                    error: "worker disconnected".into(),
                };
            }
            Ok((msg, wait_ms)) => {
                self.octree_async_timings
                    .worker_queue_and_build_wait_observed_ms = Some(wait_ms);
                self.octree_async_timings.build_ms = Some(msg.build_ms);
                if msg.cancelled {
                    self.octree_async_timings.workers_cancelled += 1;
                    self.octree_async_timings.results_discarded += 1;
                    self.octree_async_timings.last_discard_reason = Some("cancelled".into());
                    if !matches!(self.octree_lifecycle, OctreeLifecycle::Ready { .. })
                        && msg.request.request_generation == self.octree_valid_generation
                    {
                        self.octree_lifecycle = OctreeLifecycle::Missing;
                    }
                    return;
                }
                let t_val = Instant::now();
                let current = self.current_octree_identity();
                let gen_ok = msg.request.request_generation == self.octree_valid_generation;
                let id_ok = current.as_ref() == Some(&msg.request.identity);
                let ok = gen_ok && id_ok;
                self.octree_async_timings.result_validation_ms =
                    t_val.elapsed().as_secs_f64() * 1000.0;
                if !ok {
                    let t_d = Instant::now();
                    self.octree_async_timings.results_discarded += 1;
                    self.octree_async_timings.stale_result_count += 1;
                    self.octree_async_timings.last_discard_reason = Some(if !gen_ok {
                        "stale_generation".into()
                    } else {
                        "identity_mismatch".into()
                    });
                    self.octree_async_timings.discard_ms = t_d.elapsed().as_secs_f64() * 1000.0;
                    // Never overwrite a newer Ready with a stale result.
                    return;
                }
                match msg.result {
                    Ok(tree) => {
                        let t_p = Instant::now();
                        self.last_direct_octree_nodes = tree.node_count();
                        self.last_direct_octree_leaves = tree.leaf_count;
                        self.octree = Some(tree);
                        self.octree_cache_key = Some(msg.request.identity.clone());
                        self.octree_lifecycle = OctreeLifecycle::Ready {
                            identity: msg.request.identity,
                            request_generation: msg.request.request_generation,
                        };
                        self.last_direct_octree_ms = msg.build_ms;
                        self.last_direct_octree_built = true;
                        self.octree_async_timings.publish_ms = t_p.elapsed().as_secs_f64() * 1000.0;
                        self.octree_async_timings.result_transfer_ms =
                            self.octree_async_timings.publish_ms;
                    }
                    Err(e) => {
                        self.octree = None;
                        self.octree_cache_key = None;
                        self.octree_lifecycle = OctreeLifecycle::Failed {
                            identity: msg.request.identity,
                            request_generation: msg.request.request_generation,
                            error: e,
                        };
                    }
                }
            }
        }
    }

    /// Non-blocking request: cache hit / coalesce / spawn worker (max one active).
    ///
    /// Returns `true` if a **new** worker was started.
    pub fn request_octree_async(&mut self) -> bool {
        let t_req = Instant::now();
        self.poll_octree_async();
        let t_lookup = Instant::now();
        if self.octree_is_current() {
            self.last_direct_octree_cache_lookup_ms = t_lookup.elapsed().as_secs_f64() * 1000.0;
            self.octree_async_timings.cache_lookup_ms = self.last_direct_octree_cache_lookup_ms;
            self.last_direct_octree_cache_hit = true;
            self.last_direct_octree_cache_miss = false;
            self.octree_async_timings.cache_hit = true;
            self.octree_async_timings.cache_miss = false;
            self.last_direct_octree_built = false;
            self.octree_async_timings.request_ms = t_req.elapsed().as_secs_f64() * 1000.0;
            if let Some(id) = self.current_octree_identity() {
                self.octree_lifecycle = OctreeLifecycle::Ready {
                    identity: id,
                    request_generation: self.octree_valid_generation,
                };
            }
            return false;
        }
        self.last_direct_octree_cache_hit = false;
        self.last_direct_octree_cache_miss = true;
        self.octree_async_timings.cache_hit = false;
        self.octree_async_timings.cache_miss = true;
        self.last_direct_octree_cache_lookup_ms = t_lookup.elapsed().as_secs_f64() * 1000.0;
        self.octree_async_timings.cache_lookup_ms = self.last_direct_octree_cache_lookup_ms;

        let Some(identity) = self.current_octree_identity() else {
            // HF-only fallback: small sync build (rare).
            self.build_octree_now();
            self.octree_async_timings.request_ms = t_req.elapsed().as_secs_f64() * 1000.0;
            return self.last_direct_octree_built;
        };

        // Coalesce: same content identity already building under a valid pending.
        if let Some(pending) = self.octree_pending.as_ref() {
            if pending.request.identity == identity
                && pending.request.request_generation == self.octree_valid_generation
                && !pending.cancel.load(AtomicOrdering::Acquire)
            {
                self.octree_lifecycle = OctreeLifecycle::Building {
                    identity: identity.clone(),
                    request_generation: pending.request.request_generation,
                };
                self.octree_async_timings.request_ms = t_req.elapsed().as_secs_f64() * 1000.0;
                return false;
            }
            // Different content or invalidated: cancel old, replace pending.
            pending.cancel.store(true, AtomicOrdering::Release);
            self.octree_async_timings.workers_cancelled += 1;
        }

        let Some(r3) = self.rest3d.as_ref() else {
            self.octree_async_timings.request_ms = t_req.elapsed().as_secs_f64() * 1000.0;
            return false;
        };
        let t_snap = Instant::now();
        let snap = Arc::new(r3.clone());
        let snap_ms = t_snap.elapsed().as_secs_f64() * 1000.0;
        let shared = r3.shares_occupied_storage_with(snap.as_ref());
        self.octree_async_timings.snapshot_ms = snap_ms;
        self.octree_async_timings.snapshot_bytes = if shared {
            0
        } else {
            r3.occupied_storage_bytes()
        };
        self.octree_async_timings.snapshot_shared = shared;

        self.bump_octree_request_generation();
        let request = OctreeBuildRequest {
            identity: identity.clone(),
            request_generation: self.octree_valid_generation,
        };
        let cancel = Arc::new(AtomicBool::new(false));
        // Drop previous pending listener (orphan worker finishes; result discarded).
        self.octree_pending = Some(spawn_octree_worker(
            snap,
            request.clone(),
            Arc::clone(&cancel),
        ));
        self.octree_lifecycle = OctreeLifecycle::Building {
            identity,
            request_generation: request.request_generation,
        };
        self.octree_async_timings.builds_started += 1;
        self.octree_async_timings.worker_active = 1;
        self.octree_async_timings.worker_peak = self.octree_async_timings.worker_peak.max(1);
        self.octree_async_timings.request_ms = t_req.elapsed().as_secs_f64() * 1000.0;
        self.last_direct_octree_built = false;
        true
    }

    #[cfg(test)]
    /// Blocking ensure for tests — waits for async result or builds synchronously.
    pub fn ensure_octree_blocking(&mut self) -> bool {
        if self.octree_is_current() {
            return false;
        }
        if self.request_octree_async() || self.octree_pending.is_some() {
            let deadline = Instant::now() + std::time::Duration::from_secs(120);
            while Instant::now() < deadline {
                self.poll_octree_async();
                if self.octree_is_current()
                    || matches!(self.octree_lifecycle, OctreeLifecycle::Failed { .. })
                {
                    break;
                }
                std::thread::sleep(std::time::Duration::from_millis(2));
            }
            return self.octree_is_current();
        }
        self.build_octree_now();
        self.octree_is_current()
    }

    /// Drop the pending-result listener and cancel the worker (Phase 12.6).
    pub fn clear_octree_pending(&mut self) {
        if let Some(p) = self.octree_pending.as_ref() {
            p.cancel.store(true, AtomicOrdering::Release);
            self.octree_async_timings.workers_cancelled += 1;
        }
        self.octree_pending = None;
        self.octree_async_timings.worker_active = 0;
        self.bump_octree_request_generation();
        if matches!(self.octree_lifecycle, OctreeLifecycle::Building { .. })
            && !self.octree_is_current()
        {
            self.octree_lifecycle = OctreeLifecycle::Missing;
        }
    }

    /// Force rebuild (UI depth change). Invalidates published tree; starts async build.
    pub fn rebuild_octree(&mut self) {
        self.invalidate_octree();
        self.clear_octree_pending();
        let _ = self.request_octree_async();
    }
}

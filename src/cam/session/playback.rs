//! Playback: the paths in machining order, the active path and its overlays, stepping and jumping through a path.

use super::*;

impl CamSession {
    /// Toolpaths listed like Bearbeitungsreihenfolge (`N. Op-Name`), then orphans.
    pub fn toolpaths_for_playback(&self, engine: &CamEngine) -> Vec<(ToolpathId, String)> {
        let mut out = Vec::new();
        let mut seen = std::collections::HashSet::new();
        let order: Vec<_> = if engine.operation_order.is_empty() {
            engine.operations.iter().map(|o| o.id).collect()
        } else {
            engine.operation_order.clone()
        };
        for (i, oid) in order.iter().enumerate() {
            let Some(op) = engine.operation(*oid) else {
                continue;
            };
            let Some(tid) = op.toolpath_id else {
                continue;
            };
            if !self.toolpaths.contains_key(&tid) {
                continue;
            }
            let label = format!("{}. {}", i + 1, op.name);
            out.push((tid, label));
            seen.insert(tid);
        }
        for (id, tp) in &self.toolpaths {
            if seen.contains(id) {
                continue;
            }
            out.push((*id, tp.name.clone()));
        }
        out
    }

    /// Select the toolpath linked to an operation (if any).
    pub fn activate_operation_toolpath(&mut self, engine: &CamEngine, op_id: OperationId) -> bool {
        // Phase 14.25 — drop stale collision diagnostics on operation switch.
        self.clear_collision_diagnostic();
        let Some(tid) = engine.operation(op_id).and_then(|o| o.toolpath_id) else {
            self.safety_overlay.clear();
            return false;
        };
        if !self.toolpaths.contains_key(&tid) {
            self.safety_overlay.clear();
            return false;
        }
        self.active_toolpath = Some(tid);
        self.playback.reset();
        if let Some(f) = self.toolpath_frames.get(&tid).copied() {
            self.heightfield_frame = Some(f);
        }
        self.heightfield_progress_cached = -1.0;
        self.refresh_safety_overlay(engine, op_id);
        true
    }

    /// Korrektur 2 — hide non-active toolpath scene nodes (overlay also filters).
    pub fn set_only_active_toolpath_visible(&mut self, scene: &mut Scene) {
        let active = self.active_toolpath;
        for (&tid, &oid) in &self.toolpath_objects {
            let show = active == Some(tid);
            let _ = scene.set_visible(oid, show);
        }
    }

    /// Clear collision diagnostic + path-scan binding (visibility toggles untouched).
    pub fn clear_collision_diagnostic(&mut self) {
        self.collision_diagnostic.clear();
        self.collision_diag_focus = 0;
        self.last_path_scan = None;
        self.last_path_scan_path = None;
        self.path_scan_focus = 0;
    }

    /// Publish diagnostic only when identity matches the active toolpath.
    pub fn publish_collision_diagnostic(&mut self, diag: CamCollisionDiagnostic) {
        if let Some(tid) = diag.toolpath_id {
            let n = self
                .toolpaths
                .get(&tid)
                .map(|tp| tp.points.len())
                .unwrap_or(0);
            if diag.is_stale_for(tid, n) {
                self.clear_collision_diagnostic();
                return;
            }
        } else if !matches!(
            diag.check_status,
            crate::cam::collision_diagnostic::CollisionCheckStatus::NotChecked
        ) {
            // Findings without a toolpath binding are not kept as path diagnostics.
            self.clear_collision_diagnostic();
            return;
        }
        self.collision_diag_focus = 0;
        self.collision_diagnostic = diag;
    }

    /// Rebuild [`Self::safety_overlay`] from authoritative job data for `op_id`.
    /// Does not mutate Occupancy, toolpaths, or classification.
    pub fn refresh_safety_overlay(&mut self, engine: &CamEngine, op_id: OperationId) {
        let tools: Vec<CuttingToolSpec> = self.tools.values().cloned().collect();
        let jobs = engine.toolpath_jobs(&tools, self.stock.as_ref());
        if let Some(job) = jobs.into_iter().find(|j| j.operation_id == op_id) {
            self.safety_overlay = CamSafetyOverlay::from_job(&job, &engine.features);
        } else {
            self.safety_overlay.clear();
        }
    }

    /// The blocked regions belong to the path shown, however it became the
    /// active one (computed, loaded, a setup switched to): taken once it is
    /// not theirs. They appeared only when an operation was selected, so the
    /// first run of a simulation had none and its repetition did (2026-12-24).
    pub fn sync_safety_overlay(&mut self, engine: &CamEngine) {
        let Some(op) = self.active_toolpath.and_then(|t| engine.operations.iter().find(|o| o.toolpath_id == Some(t))).map(|o| o.id) else {
            return;
        };
        // Another operation selected (without a path): nothing of this one.
        if self.safety_overlay.operation_id == Some(op) || engine.selected_operation.is_some_and(|s| s != op) {
            return;
        }
        self.refresh_safety_overlay(engine, op);
        // Without a job there is nothing to show: not asked for every frame.
        self.safety_overlay.operation_id = Some(op);
    }

    /// Jump playback to the next scan hit (wraps). Returns focused event label.
    pub fn focus_next_scan_hit(&mut self) -> Option<String> {
        if !self.collision_diagnostic.items.is_empty() {
            let n = self.collision_diagnostic.items.len();
            self.collision_diag_focus = (self.collision_diag_focus + 1) % n;
            self.path_scan_focus = self.collision_diag_focus;
            let item = &self.collision_diagnostic.items[self.collision_diag_focus];
            if let Some(p) = item.segment.progress {
                self.playback.progress = p;
                self.playback.playing = false;
            }
            return Some(t!(
                "session.diagnostic_focus",
                i = self.collision_diag_focus + 1,
                n = n,
                severity = item.severity.label_de(),
                msg = item.message
            ));
        }
        let report = self.last_path_scan.as_ref()?;
        if report.hits.is_empty() {
            return None;
        }
        self.path_scan_focus = (self.path_scan_focus + 1) % report.hits.len();
        self.collision_diag_focus = self.path_scan_focus;
        let hit = &report.hits[self.path_scan_focus];
        self.playback.progress = hit.progress;
        self.playback.playing = false;
        Some(t!(
            "session.scan_hit",
            i = self.path_scan_focus + 1,
            n = report.hits.len(),
            pct = format!("{:.0}", hit.progress * 100.0),
            kind = hit.kind.label()
        ))
    }

    /// Jump to next M0/M1 along the active path (wraps). Phase 43.
    pub fn focus_next_program_stop(&mut self) -> Option<String> {
        let path = self.active_path()?;
        let stops = path.program_stop_indices();
        if stops.is_empty() {
            return None;
        }
        let cur = self.playback.progress;
        let next = stops
            .iter()
            .copied()
            .find(|&i| path.progress_at_point(i) > cur + 1e-6)
            .unwrap_or(stops[0]);
        self.jump_to_program_stop(next, &stops)
    }

    /// Jump to previous M0/M1 (wraps to last). Phase 43.
    pub fn focus_prev_program_stop(&mut self) -> Option<String> {
        let path = self.active_path()?;
        let stops = path.program_stop_indices();
        if stops.is_empty() {
            return None;
        }
        let cur = self.playback.progress;
        let prev = stops
            .iter()
            .copied()
            .rev()
            .find(|&i| path.progress_at_point(i) < cur - 1e-6)
            .unwrap_or(*stops.last().unwrap());
        self.jump_to_program_stop(prev, &stops)
    }

    pub(super) fn jump_to_program_stop(&mut self, index: usize, stops: &[usize]) -> Option<String> {
        let path = self.active_path()?;
        let label = path.points.get(index)?.program_stop.label().unwrap_or("?");
        let prog = path.progress_at_point(index);
        self.playback.progress = prog;
        self.playback.playing = false;
        self.follow_playback(false);
        let which = stops.iter().position(|&i| i == index).unwrap_or(0) + 1;
        Some(t!(
            "session.program_stop",
            which = which,
            n = stops.len(),
            label = label,
            pct = format!("{:.0}", prog * 100.0)
        ))
    }

    /// Step to next segment end (or finish current). Phase 46.
    pub fn step_segment_forward(&mut self) -> Option<String> {
        let path = self.active_path()?;
        let n = path.points.len();
        if n < 2 {
            return None;
        }
        let cur = self.playback.progress;
        let target = (1..n)
            .find(|&i| path.progress_at_point(i) > cur + 1e-6)
            .unwrap_or(n - 1);
        self.jump_to_point_index(target, t!("session.segment"))
    }

    /// Step to previous segment start / prior point. Phase 46.
    pub fn step_segment_back(&mut self) -> Option<String> {
        let path = self.active_path()?;
        let n = path.points.len();
        if n < 2 {
            return None;
        }
        let cur = self.playback.progress;
        let target = (0..n)
            .rev()
            .find(|&i| path.progress_at_point(i) < cur - 1e-6)
            .unwrap_or(0);
        self.jump_to_point_index(target, t!("session.segment"))
    }

    /// Jump to path start and pause. Phase 46.
    pub fn jump_to_start(&mut self) -> Option<String> {
        if self.active_path().is_none() {
            return None;
        }
        self.playback.reset();
        self.follow_playback(false);
        Some(t!("session.path_start").into())
    }

    /// Jump to path end and pause. Phase 46.
    pub fn jump_to_end(&mut self) -> Option<String> {
        if self.active_path().is_none() {
            return None;
        }
        self.playback.progress = 1.0;
        self.playback.playing = false;
        self.follow_playback(false);
        Some(t!("session.path_end").into())
    }

    pub(super) fn jump_to_point_index(&mut self, index: usize, kind: &str) -> Option<String> {
        let path = self.active_path()?;
        let prog = path.progress_at_point(index);
        let last = path.points.len().saturating_sub(1);
        self.playback.progress = prog;
        self.playback.playing = false;
        self.follow_playback(false);
        Some(t!("session.point_jump", kind = kind, index = index, last = last, pct = format!("{:.0}", prog * 100.0)))
    }

    /// Jump to next tool change (T) along the active path (wraps). Phase 45.
    pub fn focus_next_tool_change(&mut self) -> Option<String> {
        let path = self.active_path()?;
        let changes = path.tool_change_indices();
        if changes.is_empty() {
            return None;
        }
        let cur = self.playback.progress;
        let next = changes
            .iter()
            .copied()
            .find(|&i| path.progress_at_point(i) > cur + 1e-6)
            .unwrap_or(changes[0]);
        self.jump_to_tool_change(next, &changes)
    }

    /// Jump to previous tool change (wraps to last). Phase 45.
    pub fn focus_prev_tool_change(&mut self) -> Option<String> {
        let path = self.active_path()?;
        let changes = path.tool_change_indices();
        if changes.is_empty() {
            return None;
        }
        let cur = self.playback.progress;
        let prev = changes
            .iter()
            .copied()
            .rev()
            .find(|&i| path.progress_at_point(i) < cur - 1e-6)
            .unwrap_or(*changes.last().unwrap());
        self.jump_to_tool_change(prev, &changes)
    }

    pub(super) fn jump_to_tool_change(&mut self, index: usize, changes: &[usize]) -> Option<String> {
        let path = self.active_path()?;
        let t = path.points.get(index)?.tool_number?;
        let prog = path.progress_at_point(index);
        self.playback.progress = prog;
        self.playback.playing = false;
        self.follow_playback(false);
        let which = changes.iter().position(|&i| i == index).unwrap_or(0) + 1;
        Some(t!(
            "session.tool_change",
            which = which,
            n = changes.len(),
            t = t,
            pct = format!("{:.0}", prog * 100.0)
        ))
    }

    pub fn tick_playback(&mut self, dt: f64) {
        let id = self
            .active_toolpath
            .filter(|id| self.toolpaths.contains_key(id))
            .or_else(|| self.toolpaths.keys().next().copied());
        let Some(id) = id else {
            self.playback.playing = false;
            return;
        };
        self.active_toolpath = Some(id);
        let Some(path) = self.toolpaths.get(&id) else {
            self.playback.playing = false;
            return;
        };
        if path.segment_count() == 0 || crate::cam::path_walk::total_length(path) < 1e-9 {
            self.playback.playing = false;
            return;
        }
        self.playback.tick(path, dt);
    }
}

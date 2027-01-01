//! The GUI plan pipeline (Auto-Plan → paths) and what runs around the path generation: retooling refused pockets, single paths, cancelling, the inputs a generation depends on.

use super::*;

impl CamSession {
    /// Same sequence the GUI uses after STEP load when Rohteil + Auto-Plan + Bahnen
    /// are applied: sync tools → optional stock from body AABB → plan → validate → paths.
    ///
    /// Does not invent operations. Unsupported / Unsuitable features stay excluded by
    /// the existing planner. Limited ops remain Limited and still emit paths.
    #[cfg(test)]
    pub fn run_gui_plan_pipeline(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        body_aabb: Option<Aabb>,
        create_stock_if_missing: bool,
    ) -> Result<GuiPlanReport, String> {
        self.run_gui_plan_pipeline_ex(engine, scene, None, body_aabb, create_stock_if_missing)
    }

    /// [`Self::run_gui_plan_pipeline`] with the CAD document: paths are
    /// generated like „Bahnen“, so every check that needs the B-Rep runs.
    pub fn run_gui_plan_pipeline_ex(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
        mut body_aabb: Option<Aabb>,
        create_stock_if_missing: bool,
    ) -> Result<GuiPlanReport, String> {
        self.sync_tools_from_library(scene)
            .map_err(|e| t!("session.tool_table_error", e = e))?;
        let tools: Vec<_> = self.tools.values().cloned().collect();
        if tools.is_empty() {
            return Err(t!("session.no_tools_in_table").into());
        }

        if create_stock_if_missing && self.stock.is_none() {
            if let Some(bb) = body_aabb {
                self.set_stock_from_aabb(scene, bb, 2.0)
                    .map_err(|e| t!("session.stock_error", e = e))?;
                // Onto the fixed table before anything is planned on it.
                if let Some(dz) = self.seat_on_table(engine, scene) {
                    body_aabb = body_aabb.map(|b| Aabb { min: b.min + DVec3::Z * dz, max: b.max + DVec3::Z * dz });
                }
            }
        }

        let breps = body_breps(doc, scene);
        engine.center_drill_first = self.tool_library.machine.center_drill_first;
        engine.outer_contour_order = self.tool_library.machine.outer_contour_order;
        let at_hand = self.tools_at_hand();
        if at_hand.is_empty() {
            return Err(t!("commands.no_own_tools").into());
        }
        let plan_summary = engine.run_automatic_plan_ex(
            &at_hand,
            self.wcs_origin,
            self.stock.as_ref(),
            (!breps.map.is_empty()).then_some(&breps.map),
        );
        drop(breps);
        engine.validate_all(&tools, self.stock.as_ref(), body_aabb.as_ref());

        let ops_total = engine.operations.len();

        let paths_summary = match self.generate_planned_toolpaths_ex(engine, scene, doc) {
            Ok(msg) => msg,
            Err(e) => t!("session.paths_error", e = e),
        };

        // Re-count after path generation — keep-out rejects may mark ops Limited.
        let ops_limited = engine
            .operations
            .iter()
            .filter(|o| matches!(o.feasibility, crate::cam::FeasibilityStatus::Limited))
            .count();
        let ops_infeasible = engine
            .operations
            .iter()
            .filter(|o| matches!(o.feasibility, crate::cam::FeasibilityStatus::Infeasible))
            .count();
        let ops_feasible = engine
            .operations
            .iter()
            .filter(|o| matches!(o.feasibility, crate::cam::FeasibilityStatus::Feasible))
            .count();

        Ok(GuiPlanReport {
            features: engine.features.iter().filter(|f| f.enabled && !f.picked).count(),
            setups: engine.setups.len(),
            operations: ops_total,
            operations_feasible: ops_feasible,
            operations_limited: ops_limited,
            operations_infeasible: ops_infeasible,
            toolpaths: self.toolpaths.len(),
            paths_failed: self.last_toolpath_gen_failed,
            stock_present: self.stock.is_some(),
            plan_summary,
            paths_summary,
        })
    }

    /// Generate 2.5D toolpaths from the planned CAM engine jobs and add them to the session.
    /// Links each successful path back to `CamOperation::toolpath_id`.
    /// Names follow Bearbeitungsreihenfolge (`N. Op-Name`).
    #[cfg(test)]
    pub fn generate_planned_toolpaths(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
    ) -> Result<String, ToolpathGenError> {
        self.generate_planned_toolpaths_ex(engine, scene, None)
    }

    /// Like [`Self::generate_planned_toolpaths`], with optional CAD document so
    /// `ThreeDFinishing` can materialize a temporary B-Rep for section/project.
    pub fn generate_planned_toolpaths_ex(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
    ) -> Result<String, ToolpathGenError> {
        let had_path: std::collections::HashSet<_> = engine
            .operations
            .iter()
            .filter(|o| o.toolpath_id.is_some())
            .map(|o| o.id)
            .chain(self.outdated_ops.iter().copied())
            .collect();
        // „Abbrechen“ reaches into the running operation (`cam::cancel`).
        let _cancel = crate::cam::cancel::scope(self.gen_progress.as_ref().map(|p| std::sync::Arc::clone(&p.cancel)));
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            self.generate_planned_toolpaths_inner(engine, scene, doc, &had_path)
        }));
        self.making_paths = false;
        self.only_path_of = None;
        crate::cam::threed_finishing::top_map::TopMap::forget_shared();
        match r {
            Ok(r) => r,
            Err(p) if crate::cam::cancel::is_cancelled(p.as_ref()) => Ok(self.after_cancel(engine, scene, &had_path)),
            Err(p) => std::panic::resume_unwind(p),
        }
    }

    pub(super) fn generate_planned_toolpaths_inner(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
        had_path: &std::collections::HashSet<crate::scene::object_id::OperationId>,
    ) -> Result<String, ToolpathGenError> {
        // M65: findings as before the first pass (a fallback re-run must not
        // keep the refusals of paths it replaced).
        let findings_before = engine.machine_findings.clone();
        let mut msg = self.generate_planned_toolpaths_pass(engine, scene, doc)?;
        msg = self.after_generation_inputs(engine, msg);
        if self.gen_progress.as_ref().is_some_and(|p| p.cancelled()) {
            return Ok(self.after_cancel(engine, scene, had_path));
        }
        // A pocket whose path the engagement guard refused is tried again
        // with the next smaller cutter that fits (2026-12-18), at most
        // POCKET_RETOOL_ROUNDS times smaller.
        let mut retooled: Vec<String> = Vec::new();
        for _ in 0..POCKET_RETOOL_ROUNDS {
            let changed = self.retool_refused_pockets(engine, &body_breps(doc, scene).map);
            if changed.is_empty() {
                break;
            }
            retooled.extend(changed);
            engine.machine_findings = findings_before.clone();
            msg = self.generate_planned_toolpaths_pass(engine, scene, doc)?;
            msg = self.after_generation_inputs(engine, msg);
            if self.gen_progress.as_ref().is_some_and(|p| p.cancelled()) {
                return Ok(self.after_cancel(engine, scene, had_path));
            }
        }
        if !retooled.is_empty() {
            msg = t!("session.retool_summary", msg = msg, list = retooled.join(", "));
        }
        // Corners the auto plan added whose path is refused: the plan goes on
        // without them.
        let dropped = self.drop_refused_corners(engine, scene);
        if !dropped.is_empty() {
            engine.machine_findings = findings_before.clone();
            msg = self.generate_planned_toolpaths_pass(engine, scene, doc)?;
            msg = self.after_generation_inputs(engine, msg);
            if self.gen_progress.as_ref().is_some_and(|p| p.cancelled()) {
                return Ok(self.after_cancel(engine, scene, had_path));
            }
            msg = t!("session.corners_dropped_summary", msg = msg, list = dropped.join(", "));
        }
        let msg = msg;
        // M65 — trochoidal clearing chosen by the auto plan is only kept when
        // its path passes every check; a refused path falls back to
        // Stock-Räumen (reason in the notes) and the plan is generated again.
        let fallback: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| {
                self.pass_redone.as_ref().is_none_or(|r| r.contains(&o.id))
                    && o.kind == crate::cam::operations::OperationKind::AdaptiveClearing
                    && o.strategy_notes
                        .first()
                        .is_some_and(|n| crate::cam::planning::is_trochoid_chosen_note(n))
                    && o.toolpath_id.is_none()
            })
            .map(|o| o.id)
            .collect();
        if fallback.is_empty() {
            return self.compare_trochoid_with_stock(engine, scene, doc, msg, findings_before, had_path);
        }
        for id in &fallback {
            if let Some(op) = engine.operation_mut(*id) {
                let reason = op
                    .strategy_notes
                    .iter()
                    .rev()
                    .find_map(|n| path_rejected_reason(n))
                    .map(|r| r.to_string())
                    .unwrap_or_else(|| t!("session.no_path").into());
                op.kind = crate::cam::operations::OperationKind::StockClearing;
                // The finishing passes were the adaptive clearing's.
                op.finish = Default::default();
                op.name = op.name.replacen(
                    crate::cam::operations::OperationKind::AdaptiveClearing.label(),
                    crate::cam::operations::OperationKind::StockClearing.label(),
                    1,
                );
                op.strategy_notes.retain(|n| !crate::i18n::starts_with_key(n, PATH_REJECTED_NOTE));
                op.strategy_notes[0] = t!("session.trochoid_rejected", reason = reason);
            }
        }
        engine.machine_findings = findings_before.clone();
        let msg = self.generate_planned_toolpaths_pass(engine, scene, doc)?;
        let msg = self.after_generation_inputs(engine, msg);
        if self.gen_progress.as_ref().is_some_and(|p| p.cancelled()) {
            return Ok(self.after_cancel(engine, scene, had_path));
        }
        let msg = t!("session.trochoid_fallback", msg = msg, n = fallback.len());
        self.compare_trochoid_with_stock(engine, scene, doc, msg, findings_before, had_path)
    }

    /// How high the wall allowance stands that „Wand schlichten“ `job` takes,
    /// along `axis`: the first layer of the pocket's roughing, and one
    /// stepdown above it (the layer came from there at most). Without a path
    /// of the roughing nothing is known: as high as the stock. `None`: no
    /// such job.
    pub(super) fn allowance_top(&self, engine: &CamEngine, job: &crate::cam::toolpath_job::ToolpathJobSpec, axis: DVec3) -> Option<f64> {
        use crate::cam::operations::{OperationKind as K, RoughFinish as R};
        if job.operation_kind != K::PocketMilling || job.rough_finish != R::Finish || job.corners.is_some() {
            return None;
        }
        let rough = engine.operations.iter().find(|o| {
            o.feature_id == job.feature.feature_id && o.kind == K::PocketMilling && !o.corners && o.enabled && o.rough_finish == R::Rough
        })?;
        let path = rough.toolpath_id.and_then(|id| self.toolpaths.get(&id));
        let first = path.and_then(|p| {
            let level = |w: &[crate::cam::toolpath::ToolpathPoint]| {
                let (a, b) = (w[0].position, w[1].position);
                let flat = (a - b).dot(axis).abs() < 1e-6 && a.distance(b) > 1e-6;
                (w[1].motion == crate::cam::toolpath::MotionType::Feed && flat).then(|| b.dot(axis))
            };
            p.points.windows(2).filter_map(level).reduce(f64::max)
        });
        Some(first.map_or(f64::INFINITY, |h| h + rough.stepdown.max(0.0)))
    }

    /// Takes out every Ecken nacharbeiten the auto plan added that got no
    /// path, or one that is not released; the operation before it says why, and „Wand schlichten“ takes
    /// the corners along again. Returns the features' names.
    fn drop_refused_corners(&mut self, engine: &mut CamEngine, scene: &mut Scene) -> Vec<String> {
        use crate::cam::operations::RoughFinish;
        use crate::cam::planning::auto_corners::added_by_plan;
        if self.only_path_of.is_some() {
            return Vec::new();
        }
        let refused: Vec<(crate::cam::operations::CamOperation, String)> = engine
            .operations
            .iter()
            .filter(|o| o.enabled && added_by_plan(o) && self.pass_redone.as_ref().is_none_or(|r| r.contains(&o.id)))
            .filter_map(|o| {
                let why = match o.toolpath_id {
                    None => o.strategy_notes.iter().rev().find_map(|n| path_rejected_reason(n))?.to_string(),
                    // A path the export would hold back holds all of it.
                    Some(t) => (self.pocket_export_ok.get(&t) == Some(&false)).then(|| t!("session.corners_not_released").to_string())?,
                };
                Some((o.clone(), why))
            })
            .collect();
        let mut names = Vec::new();
        self.remove_toolpaths(scene, &refused.iter().filter_map(|(o, _)| o.toolpath_id).collect::<Vec<_>>());
        for (op, reason) in refused {
            engine.remove_operation(op.id);
            let along = |o: &&mut crate::cam::operations::CamOperation| o.feature_id == op.feature_id && o.kind == op.kind && !o.corners;
            if let Some(o) = engine.operations.iter_mut().filter(along).last() {
                o.strategy_notes.push(t!("session.corners_dropped", reason = reason.clone()));
            }
            if op.reworks_before_wall() {
                let d_of = |o: &crate::cam::operations::CamOperation| o.tool_id.and_then(|t| self.tools.get(&t)).map(|t| t.diameter);
                let rough = engine.operations.iter().find(|o| o.feature_id == op.feature_id && o.kind == op.kind && !o.corners && o.rough_finish == RoughFinish::Rough).cloned();
                if let Some((rough, rd)) = rough.and_then(|r| Some((d_of(&r)?, r))).map(|(d, r)| (r, d)) {
                    for fin in engine.operations.iter_mut().filter(|o| o.feature_id == op.feature_id) {
                        if let Some(fd) = d_of(fin) {
                            crate::cam::cutting_data::match_wall_finish(fin, fd, &rough, rd, false);
                        }
                    }
                }
            }
            eprintln!("cam-develop: {} left out: {reason}", op.name);
            names.push(engine.feature(op.feature_id).map(|f| f.name.clone()).unwrap_or(op.name));
        }
        names
    }

    /// Pockets without a path because the engagement guard refused it: the
    /// next smaller cutter that fits (as the plan chooses), its cutting
    /// values, a note with the reason. Returns „name: Ø8 → Ø6“ per change.
    pub(super) fn retool_refused_pockets(
        &self,
        engine: &mut CamEngine,
        breps: &std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>,
    ) -> Vec<String> {
        use crate::cam::operations::OperationKind as K;
        const GUARD_KEYS: [&str; 5] = [
            "engagement.plunge",
            "engagement.over_stepdown",
            "engagement.helix_steep",
            "engagement.outside_close",
            "engagement.helix_diameter",
        ];
        let tools = self.tools_at_hand();
        let features = engine.features.clone();
        let mut out = Vec::new();
        for op in engine.operations.iter_mut() {
            // (A cutter the user insisted on stays; corners the plan added
            // are left out instead: `drop_refused_corners`.)
            if crate::cam::planning::auto_corners::added_by_plan(op) {
                continue;
            }
            if self.pass_redone.as_ref().is_some_and(|r| !r.contains(&op.id)) || op.kind != K::PocketMilling || !op.enabled || op.toolpath_id.is_some() || op.tool_anyway.is_some_and(|a| Some(a.tool_id) == op.tool_id) {
                continue;
            }
            let Some(reason) = op.strategy_notes.iter().rev().find_map(|n| path_rejected_reason(n)).map(str::to_string) else {
                continue;
            };
            // Nor where no piece of it is long enough to get in.
            if !GUARD_KEYS.iter().any(|k| crate::i18n::starts_with_key(&reason, k)) && !crate::i18n::contains_key(&reason, "toolpath_gen.pocket_no_entry") {
                continue;
            }
            let Some(cur) = op.tool_id.and_then(|id| self.tools.get(&id)) else { continue };
            let Some(feat) = features.iter().find(|f| f.id == op.feature_id) else { continue };
            let Some(next) = crate::cam::planning::automatic_planner::next_smaller_pocket_tool(
                &tools,
                feat,
                op.approach,
                &features,
                breps.get(&feat.body_id).map(|p| p.as_path()),
                self.stock.as_ref(),
                cur.diameter,
            ) else {
                continue;
            };
            let Some(t) = self.tools.get(&next) else { continue };
            let (from, to) = (format!("{:.1}", cur.diameter), format!("{:.1}", t.diameter));
            crate::cam::cutting_data::change_tool(op, t, &self.tool_library.machine, self.library_material);
            op.strategy_notes.retain(|n| !crate::i18n::starts_with_key(n, PATH_REJECTED_NOTE));
            op.strategy_notes.push(t!("session.retool_note", from = from.clone(), to = to.clone(), reason = reason));
            out.push(format!("{}: Ø{from} → Ø{to}", feat.name));
        }
        out
    }

    /// The path of operation `target` only (browser: „Bahn erzeugen“), from
    /// the material the operations before it left (kept from the pass that
    /// made them). Nothing else is computed or touched. Without that
    /// material (a project just loaded, something before it changed) the
    /// operations since the last known one are computed first: a path made
    /// from the very same inputs is taken over and checked again, and their
    /// paths stay only where they had one before. A path after it stays when
    /// it still fits, else it leaves and is outdated.
    pub fn generate_toolpath_for(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
        target: crate::scene::object_id::OperationId,
    ) -> Result<String, ToolpathGenError> {
        let Some(op) = engine.operation(target) else {
            return Err(ToolpathGenError::InvalidContour(t!("session.single_path_no_op").into()));
        };
        let name = op.name.clone();
        if !op.enabled {
            return Err(ToolpathGenError::InvalidContour(t!("session.single_path_disabled", name = name)));
        }
        engine.recompute_order();
        let order = engine.operation_order.clone();
        let pos = order.iter().position(|id| *id == target).unwrap_or(order.len());
        let had_path: std::collections::HashSet<_> =
            engine.operations.iter().filter(|o| o.toolpath_id.is_some()).map(|o| o.id).collect();
        let outdated_before = self.outdated_ops.clone();
        // Later operations without a path: not computed.
        let skipped: Vec<_> = order[(pos + 1).min(order.len())..]
            .iter()
            .copied()
            .filter(|id| !had_path.contains(id))
            .filter(|id| engine.operation(*id).is_some_and(|o| o.enabled))
            .collect();
        for id in &skipped {
            if let Some(o) = engine.operation_mut(*id) {
                o.enabled = false;
            }
        }
        // What stood in the plan, and what was refused.
        let before: HashMap<_, _> = engine
            .operations
            .iter()
            .map(|o| {
                let refused = o.strategy_notes.iter().any(|n| crate::i18n::starts_with_key(n, PATH_REJECTED_NOTE));
                (o.id, (o.toolpath_id.and_then(|t| self.toolpaths.get(&t)).map(parked::path_sum), refused))
            })
            .collect();
        self.only_path_of = Some(target);
        let r = self.generate_planned_toolpaths_ex(engine, scene, doc);
        for id in &skipped {
            if let Some(o) = engine.operation_mut(*id) {
                o.enabled = true;
            }
        }
        r?;
        // The paths after it start from what it leaves: another path (or
        // none any more) takes them out.
        let other = self.pass_redone.iter().flatten().any(|id| {
            let now = engine.operation(*id).and_then(|o| self.toolpaths.get(&o.toolpath_id?)).map(parked::path_sum);
            match before.get(id) {
                Some((Some(was), _)) => now != Some(*was),
                Some((None, refused)) => *refused && now.is_some(),
                None => true,
            }
        });
        let later = self.later_paths_that_do_not_fit(engine, target, other);
        let mut gone = Vec::new();
        for id in later {
            gone.extend(engine.operation_mut(id).and_then(|o| o.toolpath_id.take()));
            self.path_inputs.remove(&id);
            self.outdated_ops.insert(id);
        }
        self.remove_toolpaths(scene, &gone);
        // Paths computed only for the rest material leave again.
        let mut drop = Vec::new();
        for o in &mut engine.operations {
            if o.id != target && !had_path.contains(&o.id) {
                drop.extend(o.toolpath_id.take());
            }
        }
        self.remove_toolpaths(scene, &drop);
        self.paths_changed(scene);
        // Outdated stays what was outdated and still has no new path.
        for id in outdated_before {
            if engine.operation(id).is_some_and(|o| o.toolpath_id.is_none()) {
                self.outdated_ops.insert(id);
            }
        }
        let op = engine.operation(target);
        if self.gen_progress.as_ref().is_some_and(|p| p.cancelled()) && op.is_some_and(|o| o.toolpath_id.is_none()) {
            return Ok(t!("session.single_path_cancelled", name = name));
        }
        Ok(match op.filter(|o| o.toolpath_id.is_some()) {
            Some(_) => {
                let with = self.pass_redone.as_ref().map_or(0, |r| r.iter().filter(|id| **id != target).count());
                let mut msg: String = if with == 0 { t!("session.single_path_done", name = name) } else { t!("session.single_path_done_with", name = name, n = with) };
                if !gone.is_empty() {
                    msg.push_str(&t!("session.single_path_later", n = gone.len()));
                }
                msg
            }
            None => {
                let reason = op
                    .and_then(|o| o.strategy_notes.iter().rev().find_map(|n| path_rejected_reason(n)))
                    .map(str::to_string)
                    .unwrap_or_else(|| t!("session.no_path").into());
                t!("session.single_path_none", name = name, reason = reason)
            }
        })
    }

    /// [`Self::remove_toolpath`] for several, the rest material rebuilt once.
    pub fn remove_toolpaths(&mut self, scene: &mut Scene, ids: &[ToolpathId]) {
        if ids.is_empty() {
            return;
        }
        for &tid in ids {
            self.take_out(scene, tid);
            if self.active_toolpath == Some(tid) {
                self.active_toolpath = None;
                self.playback.reset();
                self.clear_collision_diagnostic();
            }
        }
        self.paths_changed(scene);
    }

    /// Generation cancelled: the paths made so far stay; operations that had
    /// a path (or an outdated one) and got none are outdated.
    pub(super) fn after_cancel(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        had_path: &std::collections::HashSet<crate::scene::object_id::OperationId>,
    ) -> String {
        // The run is over: cleaning up is not cancelled. The flag still set
        // unwound out of the rebuild below, past the catch of the run — the
        // rest of the clean-up was left out and an internal error reported.
        let _uncancelled = crate::cam::cancel::scope(None);
        // Left in the middle of an operation: links to paths never stored,
        // paths no operation took.
        for o in &mut engine.operations {
            if o.toolpath_id.is_some_and(|t| !self.toolpaths.contains_key(&t)) {
                o.toolpath_id = None;
            }
        }
        let linked: std::collections::HashSet<_> = engine.operations.iter().filter_map(|o| o.toolpath_id).collect();
        let loose: Vec<_> = self.toolpaths.keys().copied().filter(|t| !linked.contains(t)).collect();
        if loose.is_empty() {
            self.heightfield_path_cached = None;
            self.follow_playback(true);
            if self.show_remaining_mesh {
                let _ = self.push_remaining_mesh(scene);
            }
        } else {
            self.remove_toolpaths(scene, &loose);
        }
        if let Some(p) = &self.gen_progress {
            p.checking();
        }
        let ops: Vec<_> = engine.operations.iter().filter(|o| o.enabled).collect();
        for o in &ops {
            if o.toolpath_id.is_none() && had_path.contains(&o.id) {
                self.outdated_ops.insert(o.id);
            }
        }
        let made = ops.iter().filter(|o| o.toolpath_id.is_some()).count();
        t!("session.paths_cancelled", made = made, ops = ops.len())
    }

    #[cfg(test)]
    /// [`Self::after_cancel`] with the flag still set, as in a cancelled run.
    pub fn clean_up_cancelled(&mut self, engine: &mut CamEngine, scene: &mut Scene) -> String {
        let _cancel = crate::cam::cancel::scope(Some(std::sync::Arc::new(std::sync::atomic::AtomicBool::new(true))));
        self.after_cancel(engine, scene, &std::collections::HashSet::new())
    }

    /// M79 — record the input fingerprints of the operations that got a path.
    pub(crate) fn after_generation_inputs(&mut self, engine: &mut CamEngine, msg: String) -> String {
        if let Some(p) = &self.gen_progress {
            p.checking();
        }
        // Undersized bores are judged on the finished plan (another operation may
        // finish them); the note is the last one, shown in the browser.
        let notes: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| o.toolpath_id.is_some())
            .flat_map(|o| {
                [self.open_hole_steps(engine, o), self.undersized_hole(engine, o)]
                    .into_iter()
                    .flatten()
                    .map(|n| (o.id, n))
            })
            .collect();
        for op in &mut engine.operations {
            op.strategy_notes
                .retain(|n| {
                    !crate::i18n::starts_with_key(n, UNDERSIZED_NOTE)
                        && !crate::i18n::starts_with_key(n, BORE_FINISH_NOTE)
                        && !crate::i18n::starts_with_key(n, OPEN_COUNTERSINK_NOTE)
                        && !crate::i18n::starts_with_key(n, OPEN_STEP_NOTE)
                        && !crate::i18n::starts_with_key(n, FREE_PART_NOTE)
                        && !crate::i18n::starts_with_key(n, FREE_PIECE_NOTE)
                        && !crate::i18n::starts_with_key(n, CHAMFER_NOT_FREE_NOTE)
                });
        }
        // A chamfer needs the material beside its edge gone: checked here on
        // the rest material of the plan as the export will (user 2026-12-03:
        // say so when generating, not only at the export).
        let mut msg = msg;
        let blocked: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| o.kind == crate::cam::operations::OperationKind::Chamfering)
            .filter_map(|o| {
                let tp = self.toolpaths.get(&o.toolpath_id?)?;
                let tool = self.tools.get(&o.tool_id?)?;
                let r = self.check_path_against_rest(Some(engine), tp, tool, o.approach.normalize_or_zero()).ok()?;
                (r.verdict == crate::cam::collision::CollisionVerdict::Collision).then(|| {
                    let at = r
                        .hits
                        .first()
                        .and_then(|h| h.position_mm)
                        .map(|p| t!("session.at_point", x = format!("{:.1}", p.x), y = format!("{:.1}", p.y), z = format!("{:.1}", p.z)))
                        .unwrap_or_default();
                    (o.id, at)
                })
            })
            .collect();
        for (id, at) in &blocked {
            if let Some(op) = engine.operation_mut(*id) {
                op.strategy_notes.push(t!("session.chamfer_not_free_blocked", note = crate::i18n::tr(CHAMFER_NOT_FREE_NOTE), at = at));
                if op.feasibility == crate::cam::feasibility::FeasibilityStatus::Feasible {
                    op.feasibility = crate::cam::feasibility::FeasibilityStatus::Limited;
                }
            }
        }
        if let Some((_, at)) = blocked.first() {
            msg.push_str(&t!("session.chamfer_not_free_msg", note = crate::i18n::tr(CHAMFER_NOT_FREE_NOTE), at = at));
        }
        let finishes: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| o.toolpath_id.is_some())
            .filter_map(|o| Some((o.id, self.bore_finish_note(engine, o)?)))
            .collect();
        for (id, note) in finishes {
            if let Some(op) = engine.operation_mut(id) {
                op.strategy_notes.push(note);
            }
        }
        // A contour that cuts the part free without tabs.
        let free: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| {
                o.kind == crate::cam::operations::OperationKind::ContourMilling
                    && o.tabs.is_none()
                    && self.reaches_underside(o)
            })
            .map(|o| o.id)
            .collect();
        for id in free {
            if let Some(op) = engine.operation_mut(id) {
                op.strategy_notes.push(t!("session.free_part_no_tabs", note = crate::i18n::tr(FREE_PART_NOTE)));
            }
        }
        // A window cut out of a tube without tabs: its piece comes loose.
        let loose: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| o.kind == crate::cam::operations::OperationKind::ContourMilling && o.tabs.is_none() && o.toolpath_id.is_some())
            .filter(|o| engine.feature(o.feature_id).is_some_and(|f| f.is_tube_window()))
            .map(|o| o.id)
            .collect();
        for id in loose {
            if let Some(op) = engine.operation_mut(id) {
                op.strategy_notes.push(t!("session.free_piece").into());
            }
        }
        for (id, note) in notes {
            if let Some(op) = engine.operation_mut(id) {
                op.strategy_notes.push(t!("session.note_export_blocked", note = note));
                if op.feasibility == crate::cam::feasibility::FeasibilityStatus::Feasible {
                    op.feasibility = crate::cam::feasibility::FeasibilityStatus::Limited;
                }
            }
        }
        let fps = self.path_input_fingerprints(engine);
        self.path_inputs = engine
            .operations
            .iter()
            .filter(|o| o.toolpath_id.is_some() || nothing_to_cut_note(o).is_some())
            .filter_map(|o| {
                // What the pass left alone was made from what it was.
                let stayed = self.pass_redone.as_ref().is_some_and(|r| !r.contains(&o.id));
                let made_from = if stayed { &self.path_inputs } else { &fps };
                made_from.get(&o.id).map(|f| (o.id, *f))
            })
            .collect();
        self.path_features = Some(parked::feature_keys(engine));
        if let Some(env) = self.pass_environment.take() {
            self.record_origins(engine, env);
        }
        msg
    }

    /// M79 — fingerprint of everything a path depends on, per operation, in
    /// machining order and chained (an earlier change changes every later
    /// fingerprint: later paths build on its rest material): the operation's
    /// parameters (without its results: path id, feasibility, notes), its
    /// tool from the table, its setup, the stock and the WCS origin; under the
    /// plasma the cut chart line and the leads.
    pub fn path_input_fingerprints(
        &self,
        engine: &CamEngine,
    ) -> HashMap<crate::scene::object_id::OperationId, u64> {
        use std::hash::{Hash, Hasher};
        let mut base = std::collections::hash_map::DefaultHasher::new();
        if let Some(st) = &self.stock {
            format!("{:?}|{}|{}", st.aabb, st.margin, st.shape_kind_label()).hash(&mut base);
            if let Some(b) = st.blocks() {
                format!("{b:?}").hash(&mut base);
            }
        }
        if let Some(p) = &self.plate {
            format!("Opferplatte {:?}", (p.thickness, p.margin)).hash(&mut base);
        }
        format!("{:?}", self.wcs_origin).hash(&mut base);
        format!("{:?}", self.entry_outside_clearance).hash(&mut base);
        if self.is_plasma() {
            self.tool_library.machine.cutter().path_inputs().hash(&mut base);
            if self.is_laser() {
                "laser".hash(&mut base);
            }
        }
        let mut chain = base.finish();
        let order: Vec<_> = if engine.operation_order.is_empty() {
            engine.operations.iter().map(|o| o.id).collect()
        } else {
            engine.operation_order.clone()
        };
        let mut out = HashMap::new();
        for id in order {
            let Some(op) = engine.operation(id) else {
                continue;
            };
            let mut v = serde_json::to_value(op).unwrap_or_default();
            if let Some(m) = v.as_object_mut() {
                for k in [
                    "toolpath_id",
                    "feasibility",
                    "feasibility_before_paths",
                    "strategy_notes",
                    "sequence",
                ] {
                    m.remove(k);
                }
                // The correction is only written into the program.
                if op.cutter_comp.is_some() {
                    m.insert("cutter_comp".into(), true.into());
                }
            }
            let mut h = std::collections::hash_map::DefaultHasher::new();
            chain.hash(&mut h);
            v.to_string().hash(&mut h);
            if let Some(t) = op.tool_id.and_then(|t| self.tools.get(&t)) {
                serde_json::to_string(t).unwrap_or_default().hash(&mut h);
            }
            if let Some(su) = op.setup_id.and_then(|sid| engine.setup(sid)) {
                // Without its list of operations: the earlier ones are in the
                // chain, a later one changes nothing here.
                let mut v = serde_json::to_value(su).unwrap_or_default();
                if let Some(m) = v.as_object_mut() {
                    m.remove("operation_ids");
                }
                v.to_string().hash(&mut h);
            }
            chain = h.finish();
            out.insert(id, chain);
        }
        out
    }

    /// M65 — trochoidal clearings that got a path stay only when the plan as a
    /// whole does not lose a path by them (they leave a different rest than
    /// Stock-Räumen, a later operation may then exceed its stepdown). The plan
    /// is generated once with Stock-Räumen instead; the variant with more
    /// accepted paths wins (tie → trochoidal), and it is the one left in place.
    pub(super) fn compare_trochoid_with_stock(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
        msg: String,
        findings_before: Vec<crate::cam::machine_kinematics::MachineFinding>,
        had_path: &std::collections::HashSet<crate::scene::object_id::OperationId>,
    ) -> Result<String, ToolpathGenError> {
        use crate::cam::operations::OperationKind as K;
        let troch: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| {
                self.pass_redone.as_ref().is_none_or(|r| r.contains(&o.id))
                    && o.kind == K::AdaptiveClearing
                    && o.toolpath_id.is_some()
                    && o.strategy_notes
                        .first()
                        .is_some_and(|n| crate::cam::planning::is_trochoid_chosen_note(n))
            })
            .map(|o| o.id)
            .collect();
        if troch.is_empty() {
            return Ok(msg);
        }
        let paths = |e: &CamEngine| {
            e.operations
                .iter()
                .filter(|o| o.enabled && o.toolpath_id.is_some())
                .count()
        };
        let with_troch = paths(engine);
        // The finishing passes go with the adaptive clearing.
        let passes: Vec<_> = troch.iter().map(|id| engine.operation(*id).map(|o| o.finish).unwrap_or_default()).collect();
        let set_kind = |e: &mut CamEngine, kind: K| {
            for (id, fin) in troch.iter().zip(&passes) {
                if let Some(op) = e.operation_mut(*id) {
                    op.finish = if kind == K::StockClearing { Default::default() } else { *fin };
                    let (from, to) = if kind == K::StockClearing {
                        (K::AdaptiveClearing, K::StockClearing)
                    } else {
                        (K::StockClearing, K::AdaptiveClearing)
                    };
                    op.kind = kind;
                    op.name = op.name.replacen(from.label(), to.label(), 1);
                }
            }
        };
        set_kind(engine, K::StockClearing);
        engine.machine_findings = findings_before.clone();
        let stock = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let m = self.generate_planned_toolpaths_pass(engine, scene, doc);
            m.map(|m| self.after_generation_inputs(engine, m))
        }));
        let unwound = match stock {
            Ok(m) => {
                let m = m?;
                (None, m)
            }
            Err(p) if crate::cam::cancel::is_cancelled(p.as_ref()) => (Some(p), String::new()),
            Err(p) => std::panic::resume_unwind(p),
        };
        let (unwound, stock_msg) = unwound;
        if unwound.is_some() || self.gen_progress.as_ref().is_some_and(|p| p.cancelled()) {
            // Cancelled in the comparison: the plan keeps trochoidal clearing;
            // paths from its first operation on were made for the other
            // variant and leave.
            set_kind(engine, K::AdaptiveClearing);
            let first = engine.operation_order.iter().position(|id| troch.contains(id)).unwrap_or(0);
            let mut drop = Vec::new();
            for id in engine.operation_order[first..].to_vec() {
                if let Some(op) = engine.operation_mut(id) {
                    drop.extend(op.toolpath_id.take());
                }
            }
            let _uncancelled = crate::cam::cancel::scope(None);
            self.remove_toolpaths(scene, &drop);
            return Ok(self.after_cancel(engine, scene, had_path));
        }
        let with_stock = paths(engine);
        if with_stock > with_troch {
            for id in &troch {
                if let Some(op) = engine.operation_mut(*id) {
                    op.strategy_notes[0] = t!("session.trochoid_loses_paths", n = with_stock - with_troch);
                }
            }
            return Ok(t!("session.trochoid_costs_paths", msg = stock_msg, n = with_stock - with_troch));
        }
        // Trochoidal is at least as good: restore it (the session holds the
        // Stock-Räumen variant now).
        set_kind(engine, K::AdaptiveClearing);
        engine.machine_findings = findings_before;
        let msg = self.generate_planned_toolpaths_pass(engine, scene, doc)?;
        let msg = self.after_generation_inputs(engine, msg);
        if self.gen_progress.as_ref().is_some_and(|p| p.cancelled()) {
            return Ok(self.after_cancel(engine, scene, had_path));
        }
        Ok(t!("session.trochoid_kept", msg = msg))
    }
}

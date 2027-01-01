//! M56/M58 — operation window (modal, left navigation + grouped settings): edits a draft copy of one operation; nothing changes
//! in the plan until OK / Übernehmen. Applying marks the path of the edited
//! operation and of every later operation as outdated (later operations start
//! from the rest material the edited one leaves behind). Display state only —
//! no check is skipped or weakened, paths are rebuilt by „Bahnen“.

use crate::app::state::AppState;
use crate::cam::operations::{CamOperation, OperationKind};
use crate::scene::object_id::{FeatureId, OperationId};

/// M58 — pages of the operation window (left navigation), in groups.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpPage {
    Uebersicht,
    Werkzeug,
    Schnittdaten,
    Hoehen,
    Durchgaenge,
    Anfahren,
    Aufspannung,
    Rohteil,
    Maschine,
    Sicherheit,
    Notizen,
    Diagnose,
}

impl OpPage {
    /// (group title, pages) in navigation order.
    pub const GROUPS: [(&'static str, &'static [OpPage]); 4] = [
        ("op_dialog.group.general", &[OpPage::Uebersicht]),
        (
            "op_dialog.group.machining",
            &[
                OpPage::Werkzeug,
                OpPage::Schnittdaten,
                OpPage::Hoehen,
                OpPage::Durchgaenge,
                OpPage::Anfahren,
            ],
        ),
        ("op_dialog.group.context", &[OpPage::Aufspannung, OpPage::Rohteil, OpPage::Maschine]),
        ("op_dialog.group.checks", &[OpPage::Sicherheit, OpPage::Notizen, OpPage::Diagnose]),
    ];

    pub fn label(self) -> &'static str {
        match self {
            OpPage::Uebersicht => t!("op_dialog.page.overview"),
            OpPage::Werkzeug => t!("op_dialog.page.tool"),
            OpPage::Schnittdaten => t!("op_dialog.page.cutting"),
            OpPage::Hoehen => t!("op_dialog.page.heights"),
            OpPage::Durchgaenge => t!("op_dialog.page.passes"),
            OpPage::Anfahren => t!("op_dialog.page.entry"),
            OpPage::Aufspannung => t!("op_dialog.page.setup"),
            OpPage::Rohteil => t!("op_dialog.page.stock"),
            OpPage::Maschine => t!("op_dialog.page.machine"),
            OpPage::Sicherheit => t!("op_dialog.page.safety"),
            OpPage::Notizen => t!("op_dialog.page.notes"),
            OpPage::Diagnose => t!("op_dialog.page.diagnostics"),
        }
    }

    pub fn subtitle(self) -> &'static str {
        match self {
            OpPage::Uebersicht => t!("op_dialog.subtitle.overview"),
            OpPage::Werkzeug => t!("op_dialog.subtitle.tool"),
            OpPage::Schnittdaten => t!("op_dialog.subtitle.cutting"),
            OpPage::Hoehen => t!("op_dialog.subtitle.heights"),
            OpPage::Durchgaenge => t!("op_dialog.subtitle.passes"),
            OpPage::Anfahren => t!("op_dialog.subtitle.entry"),
            OpPage::Aufspannung => t!("op_dialog.subtitle.setup"),
            OpPage::Rohteil => t!("op_dialog.subtitle.stock"),
            OpPage::Maschine => t!("op_dialog.subtitle.machine"),
            OpPage::Sicherheit => t!("op_dialog.subtitle.safety"),
            OpPage::Notizen => t!("op_dialog.subtitle.notes"),
            OpPage::Diagnose => t!("op_dialog.subtitle.diagnostics"),
        }
    }

    /// Search words (label + the settings on the page).
    pub fn keywords(self) -> &'static str {
        match self {
            OpPage::Uebersicht => t!("op_dialog.keywords.overview"),
            OpPage::Werkzeug => t!("op_dialog.keywords.tool"),
            OpPage::Schnittdaten => t!("op_dialog.keywords.cutting"),
            OpPage::Hoehen => t!("op_dialog.keywords.heights"),
            OpPage::Durchgaenge => t!("op_dialog.keywords.passes"),
            OpPage::Anfahren => t!("op_dialog.keywords.entry"),
            OpPage::Aufspannung => t!("op_dialog.keywords.setup"),
            OpPage::Rohteil => t!("op_dialog.keywords.stock"),
            OpPage::Maschine => t!("op_dialog.keywords.machine"),
            OpPage::Sicherheit => t!("op_dialog.keywords.safety"),
            OpPage::Notizen => t!("op_dialog.keywords.notes"),
            OpPage::Diagnose => t!("op_dialog.keywords.diagnostics"),
        }
    }

    pub fn matches(self, query: &str) -> bool {
        let q = query.trim().to_lowercase();
        q.is_empty()
            || self.label().to_lowercase().contains(&q)
            || self.keywords().contains(&q)
    }
}

#[derive(Debug, Clone)]
pub struct OpDialog {
    pub op_id: OperationId,
    pub draft: CamOperation,
    pub page: OpPage,
    /// Settings search (left navigation filter).
    pub search: String,
    /// M77 — clearing (adaptive / stock) over a planar face: requested state of the
    /// paired facing pass („Fläche danach planfräsen“); `None` = unchanged.
    pub face_after: Option<bool>,
}

/// Field-wise equality via serde (CamOperation has no PartialEq).
fn same_op(a: &CamOperation, b: &CamOperation) -> bool {
    serde_json::to_value(a).ok() == serde_json::to_value(b).ok()
}

/// Strategy change in the dialog: same defaults as the former property combo.
pub fn set_draft_kind(op: &mut CamOperation, kind: OperationKind) {
    if op.kind == kind {
        return;
    }
    op.kind = kind;
    op.name = kind.label().to_string();
    if kind == OperationKind::ThreeDFinishing {
        op.rough_finish = crate::cam::operations::RoughFinish::Finish;
        op.strategy_notes = vec![
            t!("op_dialog.note_3d_finish").into(),
            t!("op_dialog.note_3d_finish_params").into(),
        ];
    }
}

pub(crate) use crate::cam::session::drop_path_results;

impl AppState {
    /// Open the dialog for `id` (draft = current operation). Selects it.
    pub fn open_op_dialog(&mut self, id: OperationId) -> bool {
        let Some(op) = self.cam_engine.operation(id).cloned() else {
            return false;
        };
        self.cam_engine.selected_operation = Some(id);
        self.op_dialog = Some(OpDialog {
            op_id: id,
            draft: op,
            page: OpPage::Uebersicht,
            search: String::new(),
            face_after: None,
        });
        true
    }

    /// True when the draft differs from the operation in the plan.
    pub fn op_dialog_dirty(&self) -> bool {
        let Some(d) = &self.op_dialog else {
            return false;
        };
        match self.cam_engine.operation(d.op_id) {
            Some(op) => !same_op(op, &d.draft) || d.face_after.is_some(),
            None => false,
        }
    }

    /// „Wand schlichten“ `fin`: wall passes for its tool and what the pocket's
    /// roughing leaves. `None`: no such operation, roughing or tool.
    pub fn match_wall_passes(&self, fin: &mut CamOperation) -> Option<u32> {
        let d_of = |o: &CamOperation| o.tool_id.and_then(|t| self.cam.tools.get(&t)).map(|t| t.diameter);
        let rough = self.cam_engine.operations.iter().find(|o| {
            o.feature_id == fin.feature_id
                && o.kind == OperationKind::PocketMilling
                && !o.corners
                && o.rough_finish == crate::cam::operations::RoughFinish::Rough
        })?;
        let (finish_d, rough_d) = (d_of(fin)?, d_of(rough)?);
        // Corners reworked before it with a cutter no larger than this one.
        let corners_done = self.cam_engine.corners_before_wall(fin.feature_id).and_then(d_of).is_some_and(|d| d <= finish_d + 1e-6);
        crate::cam::cutting_data::match_wall_finish(fin, finish_d, rough, rough_d, corners_done)
    }

    /// Write the draft into the plan (Übernehmen). Marks this and all later
    /// operations outdated when they have a path. Returns false when nothing
    /// changed or the operation no longer exists.
    pub fn apply_op_dialog(&mut self) -> bool {
        let name = self.op_dialog.as_ref().and_then(|d| self.cam_engine.operation(d.op_id)).map(|o| o.name.clone());
        let label = t!("undo.what.edit", name = name.unwrap_or_default());
        self.undoable(&label, Self::apply_op_dialog_now)
    }

    fn apply_op_dialog_now(&mut self) -> bool {
        if !self.op_dialog_dirty() {
            return false;
        }
        let Some(d) = self.op_dialog.clone() else {
            return false;
        };
        if self.cam_engine.operation(d.op_id).is_some_and(|o| o.kind != d.draft.kind) {
            return self.switch_op_strategy(d.op_id, d.draft.kind);
        }
        let Some(dst) = self.cam_engine.operation_mut(d.op_id) else {
            return false;
        };
        let other_tool = dst.tool_id != d.draft.tool_id;
        *dst = d.draft.clone();
        crate::cam::planning::auto_corners::now_the_users(dst);
        // Another roughing tool of a pocket: its „Wand schlichten“ gets the
        // passes for the allowance and corners this one leaves.
        let mut wall_note = None;
        if other_tool {
            for i in 0..self.cam_engine.operations.len() {
                let mut fin = self.cam_engine.operations[i].clone();
                if fin.id == d.op_id || fin.feature_id != d.draft.feature_id {
                    continue;
                }
                let before = fin.finish.wall_passes;
                if let Some(n) = self.match_wall_passes(&mut fin) {
                    if n != before {
                        wall_note = Some(t!("op_dialog.wall_passes", name = fin.name, n = n));
                    }
                    self.cam_engine.operations[i] = fin;
                }
            }
        }
        // M77: add / remove the facing pass after an adaptive face clearing.
        if let Some(want) = d.face_after {
            self.set_face_after(d.op_id, want);
            if let Some(dlg) = self.op_dialog.as_mut() {
                dlg.face_after = None;
            }
        }
        self.cam_engine.recompute_order();
        let order = self.cam_engine.operation_order.clone();
        let start = order.iter().position(|id| *id == d.op_id).unwrap_or(0);
        let mut n = 0usize;
        for id in &order[start..] {
            // M79: invalid paths are removed from the viewport.
            if self.invalidate_path(*id) {
                n += 1;
            }
        }
        // Fresh draft from the stored operation (sequence may be renumbered).
        if let (Some(dlg), Some(op)) = (self.op_dialog.as_mut(), self.cam_engine.operation(d.op_id)) {
            dlg.draft = op.clone();
        }
        self.status = if n > 0 {
            t!("op_dialog.applied_outdated", name = d.draft.name, n = n)
        } else {
            t!("op_dialog.applied", name = d.draft.name)
        };
        if let Some(w) = wall_note {
            self.status = format!("{} · {w}", self.status);
        }
        true
    }

    /// Another strategy for operation `id`: its feature is planned with `kind`
    /// as the strategy tile does it (tool, cutting data, notes chosen anew);
    /// the operation is replaced, or kept where the new one goes beside it
    /// ([`switch_keeps`](crate::cam::planning::automatic_planner::switch_keeps)).
    /// Refused (nothing planned): the plan stays as it was, the dialog keeps
    /// the old strategy. Done: the dialog shows the new operation.
    pub fn switch_op_strategy(&mut self, id: OperationId, kind: OperationKind) -> bool {
        let Some(old) = self.cam_engine.operation(id).cloned() else {
            return false;
        };
        let snap = self.cam_engine.snapshot();
        let findings = self.cam_engine.machine_findings.clone();
        let selection = (self.cam_engine.selected_features.clone(), self.cam_engine.selected_feature);
        let new = crate::app::commands::plan_strategy_for(self, kind, &[old.feature_id]);
        (self.cam_engine.selected_features, self.cam_engine.selected_feature) = selection;
        let Some(first) = new
            .iter()
            .copied()
            .find(|n| self.cam_engine.operation(*n).is_some_and(|o| o.kind == kind && o.feature_id == old.feature_id))
        else {
            // Nothing of the new strategy: the plan as before.
            self.cam_engine.restore_from_snapshot(snap);
            self.cam_engine.machine_findings = findings;
            if let Some(dlg) = self.op_dialog.as_mut().filter(|d| d.op_id == id) {
                dlg.draft = old;
            }
            return false;
        };
        let keep = crate::cam::planning::automatic_planner::switch_keeps(old.kind, kind);
        // Operations the plan replaced: their paths leave the viewport.
        for gone in snap.operations.iter().filter(|o| self.cam_engine.operation(o.id).is_none()) {
            self.cam.outdated_ops.remove(&gone.id);
            self.cam.pocket_diagnoses.remove(&gone.id);
            self.cam.engagement_reports.remove(&gone.id);
            if let Some(tid) = gone.toolpath_id {
                self.cam.remove_toolpath(&mut self.scene, tid);
            }
        }
        if !keep && self.cam_engine.operation(id).is_some() {
            self.delete_operation(id);
        }
        // Later operations start from other rest material.
        self.cam_engine.recompute_order();
        let start = self.cam_engine.operation_order.iter().position(|o| *o == first).unwrap_or(0);
        let n = self.invalidate_from(start);
        let name = self.cam_engine.operation(first).map(|o| o.name.clone()).unwrap_or_default();
        self.open_op_dialog(first);
        self.status = match (keep, n > 0) {
            (true, _) => t!("op_dialog.strategy_added", old = old.name, name = name),
            (false, true) => t!("op_dialog.strategy_switched_outdated", old = old.name, name = name, n = n),
            (false, false) => t!("op_dialog.strategy_switched", old = old.name, name = name),
        };
        true
    }

    /// Browser drag & drop: operation `id` before `before` (`None`: end of
    /// its setup). Paths from the first changed position are outdated and
    /// removed; a broken dependency refuses with its reason.
    pub fn move_operation_in_order(
        &mut self,
        id: crate::scene::object_id::OperationId,
        before: Option<crate::scene::object_id::OperationId>,
    ) {
        self.undoable(t!("undo.what.move"), |s| s.move_operation_now(id, before));
    }

    fn move_operation_now(&mut self, id: OperationId, before: Option<OperationId>) {
        match self.cam_engine.move_operation(id, before) {
            Ok(first) => {
                let n = self.invalidate_from(first);
                let name = self.cam_engine.operation(id).map(|o| o.name.clone()).unwrap_or_default();
                self.status = if n > 0 {
                    t!("op_dialog.moved_outdated", name = name, n = n)
                } else {
                    t!("op_dialog.moved", name = name)
                };
            }
            Err(e) => self.status = t!("op_dialog.not_moved", error = e),
        }
    }

    /// Several parts: one after the other, or by tool over all of them.
    pub fn order_part_by_part(&mut self, on: bool) {
        self.undoable(t!("undo.what.order"), |s| {
            let first = s.cam_engine.set_part_by_part(on);
            let n = s.invalidate_from(first);
            let how = if on { t!("tree.by_part") } else { t!("tree.by_tool") };
            s.status = t!("op_dialog.part_order", how = how, n = n);
        });
    }

    /// Back to the computed order; paths from the first change are outdated.
    pub fn automatic_operation_order(&mut self) {
        self.undoable(t!("undo.what.order"), Self::automatic_order_now);
    }

    fn automatic_order_now(&mut self) {
        let first = self.cam_engine.automatic_order();
        let n = self.invalidate_from(first);
        self.status = if n > 0 {
            t!("op_dialog.auto_order_outdated", n = n)
        } else {
            t!("op_dialog.auto_order").into()
        };
    }

    /// Removes the paths of the operations from position `first` of the
    /// order on; returns how many.
    pub(crate) fn invalidate_from(&mut self, first: usize) -> usize {
        let order = self.cam_engine.operation_order.clone();
        let mut n = 0;
        for id in order.iter().skip(first) {
            if self.invalidate_path(*id) {
                n += 1;
            }
        }
        self.meshes_dirty = true;
        n
    }

    /// Workpiece material of the stock: the tools take its cutting values
    /// and every operation is recalculated (tool values, then the formula);
    /// their paths are outdated and removed. Returns the number of
    /// recalculated operations (0: unchanged material).
    pub fn set_workpiece_material(&mut self, material: crate::cam::tool_library::Material) -> usize {
        if self.cam.library_material == material {
            return 0;
        }
        self.cam.library_material = material;
        self.recalc_for_material()
    }

    /// The operations with the values of the stock's material as they are now.
    pub fn recalc_for_material(&mut self) -> usize {
        let material = self.cam.library_material;
        self.tool_table.material = material;
        let _ = self.cam.sync_tools_from_library(&mut self.scene);
        let machine = self.cam.tool_library.machine.clone();
        let ids: Vec<_> = self.cam_engine.operations.iter().map(|o| o.id).collect();
        let mut n = 0usize;
        for id in ids {
            let Some(op) = self.cam_engine.operation_mut(id) else {
                continue;
            };
            let Some(tool) = op.tool_id.and_then(|t| self.cam.tools.get(&t)) else {
                continue;
            };
            crate::cam::planning::apply_tool_defaults(op, tool);
            crate::cam::cutting_data::apply_formula_cut(op, tool, &machine, material);
            n += 1;
            self.invalidate_path(id);
        }
        self.meshes_dirty = true;
        n
    }

    /// The triangles of the operation's relief where it lies, seen along +Z.
    pub fn relief_from_above(&self, op: &crate::cam::operations::CamOperation) -> Option<Vec<[glam::DVec3; 3]>> {
        let f = self.cam_engine.feature(op.feature_id).filter(|f| crate::cam::feature_recognition::freeform::is_relief(f))?;
        let body = self.document.as_ref()?.bodies.iter().find(|b| b.id == f.body_id)?;
        let place = self.scene.objects.iter().find(|o| o.cad_body_id == Some(body.id)).and_then(|o| self.scene.world_matrix(o.id))?;
        Some(body.relief.as_ref()?.world_triangles(place))
    }

    /// „Werkzeugwerte übernehmen“: F, S, Zustellung, Schrittweite from the
    /// draft's tool (draft only; nothing is applied until Anwenden / OK).
    pub fn op_dialog_tool_defaults(&mut self) -> bool {
        let Some(d) = self.op_dialog.as_mut() else {
            return false;
        };
        let Some(tool) = d.draft.tool_id.and_then(|t| self.cam.tools.get(&t)) else {
            return false;
        };
        crate::cam::cutting_data::apply_tool_values(
            &mut d.draft,
            tool,
            &self.cam.tool_library.machine,
            self.cam.library_material,
        );
        true
    }

    /// M79 — an invalid path leaves the viewport: the toolpath of `id` is
    /// removed (scene object, caches) and the operation is marked outdated
    /// („Bahn veraltet — Planen → Bahnen“ until the paths are rebuilt).
    pub fn invalidate_path(&mut self, id: OperationId) -> bool {
        let Some(op) = self.cam_engine.operation_mut(id) else {
            return false;
        };
        let (tid, had_note) = drop_path_results(op);
        self.cam.engagement_reports.remove(&id);
        if tid.is_none() && !had_note {
            return false;
        }
        if let Some(tid) = tid {
            self.cam.remove_toolpath(&mut self.scene, tid);
        }
        self.cam.outdated_ops.insert(id);
        self.meshes_dirty = true;
        true
    }

    /// Every path is invalid ([`Self::invalidate_path`]). Returns how many
    /// operations became outdated.
    pub fn invalidate_all_paths(&mut self) -> usize {
        let ids: Vec<_> = self.cam_engine.operations.iter().map(|o| o.id).collect();
        ids.into_iter().filter(|id| self.invalidate_path(*id)).count()
    }

    /// Paths no operation has any more (it was replaced or left the plan)
    /// leave the viewport and the simulation, with what else was kept for it.
    pub fn drop_loose_paths(&mut self) {
        let linked: std::collections::HashSet<_> = self.cam_engine.operations.iter().filter_map(|o| o.toolpath_id).collect();
        let mut loose: Vec<_> = self.cam.toolpaths.keys().copied().filter(|t| !linked.contains(t)).collect();
        if loose.is_empty() {
            return;
        }
        loose.sort_unstable_by_key(|t| t.0);
        self.cam.remove_toolpaths(&mut self.scene, &loose);
        let there: std::collections::HashSet<_> = self.cam_engine.operations.iter().map(|o| o.id).collect();
        self.cam.outdated_ops.retain(|id| there.contains(id));
        self.cam.pocket_diagnoses.retain(|id, _| there.contains(id));
        self.cam.engagement_reports.retain(|id, _| there.contains(id));
        self.meshes_dirty = true;
    }

    /// M79 — paths whose inputs changed since their generation (stock, tool
    /// table, setup / WCS, operation, or any earlier operation) leave the
    /// viewport: the first changed operation in machining order and every
    /// later one with a path. Returns the number of removed paths.
    pub fn check_path_inputs(&mut self) -> usize {
        self.drop_loose_paths();
        let made = |o: &crate::cam::operations::CamOperation| {
            o.toolpath_id.is_some() || crate::cam::session::nothing_to_cut_note(o).is_some()
        };
        if !self.cam_engine.operations.iter().any(made) {
            return 0;
        }
        // A changed feature: it may bound any path (island, wall, floor), not
        // only those of its own operations.
        if self.cam.path_features_changed(&self.cam_engine) {
            let n = self.invalidate_all_paths();
            self.cam.path_inputs.clear();
            if n > 0 {
                self.status = t!("op_dialog.features_changed", n = n);
            }
            return n;
        }
        if self.cam.path_inputs.is_empty() {
            return 0;
        }
        let now = self.cam.path_input_fingerprints(&self.cam_engine);
        let order: Vec<_> = if self.cam_engine.operation_order.is_empty() {
            self.cam_engine.operations.iter().map(|o| o.id).collect()
        } else {
            self.cam_engine.operation_order.clone()
        };
        let first_changed = order.iter().position(|id| {
            self.cam_engine.operation(*id).is_some_and(made)
                && self.cam.path_inputs.get(id) != now.get(id)
        });
        let Some(p) = first_changed else {
            return 0;
        };
        let mut n = 0;
        for id in &order[p..] {
            if self.invalidate_path(*id) {
                self.cam.path_inputs.remove(id);
                n += 1;
            }
        }
        if n > 0 {
            self.status = t!("op_dialog.inputs_changed", n = n);
        }
        n
    }

    /// M77 — the facing pass (FaceMilling on the same planar face) that
    /// follows an adaptive or stock clearing, if any.
    pub fn face_after_op(&self, adaptive: OperationId) -> Option<OperationId> {
        let op = self.cam_engine.operation(adaptive)?;
        if !matches!(op.kind, OperationKind::AdaptiveClearing | OperationKind::StockClearing) {
            return None;
        }
        self.cam_engine
            .operations
            .iter()
            .find(|o| o.kind == OperationKind::FaceMilling && o.feature_id == op.feature_id)
            .map(|o| o.id)
    }

    /// M77 — switch the facing pass after an adaptive face clearing on / off:
    /// off deletes it (with its path, M76); on adds it with the clearing's
    /// tool and setup (tool defaults), placed right after the clearing.
    pub fn set_face_after(&mut self, adaptive: OperationId, want: bool) {
        let existing = self.face_after_op(adaptive);
        match (want, existing) {
            (false, Some(fid)) => {
                self.delete_operation(fid);
            }
            (true, None) => {
                let Some(op) = self.cam_engine.operation(adaptive).cloned() else {
                    return;
                };
                let nid = self.cam_engine.add_operation(
                    op.feature_id,
                    OperationKind::FaceMilling,
                    op.tool_id,
                    op.setup_id,
                );
                let tool = op.tool_id.and_then(|t| self.cam.tools.get(&t)).cloned();
                let machine = self.cam.tool_library.machine.clone();
                let material = self.cam.library_material;
                if let Some(face) = self.cam_engine.operation_mut(nid) {
                    if let Some(t) = &tool {
                        crate::cam::planning::apply_tool_defaults(face, t);
                        crate::cam::cutting_data::apply_face_cut(face, t, &machine, material);
                    }
                    face.name = format!(
                        "{} — {}",
                        OperationKind::FaceMilling.label(),
                        op.name.split(" — ").nth(1).unwrap_or("")
                    );
                    face.sequence = op.sequence + 1;
                }
                self.cam_engine.recompute_order();
                self.status = t!("op_dialog.face_after_added").into();
            }
            _ => {}
        }
    }

    /// M76 — delete an operation with everything that belongs to it: its
    /// toolpath (scene object, caches) and an open dialog on it. Every later
    /// operation that has a path is marked outdated — it was computed on the
    /// rest material the deleted one left behind.
    pub fn delete_operation(&mut self, id: crate::scene::object_id::OperationId) -> bool {
        let name = self.cam_engine.operation(id).map(|o| o.name.clone()).unwrap_or_default();
        self.undoable(&t!("undo.what.delete", name = name), |s| s.delete_operation_now(id))
    }

    fn delete_operation_now(&mut self, id: OperationId) -> bool {
        let Some(op) = self.cam_engine.operation(id).cloned() else {
            return false;
        };
        let order = self.cam_engine.operation_order.clone();
        let pos = order.iter().position(|o| *o == id);
        if self.op_dialog.as_ref().is_some_and(|d| d.op_id == id) {
            self.op_dialog = None;
        }
        if !self.cam_engine.remove_operation(id) {
            return false;
        }
        self.cam.outdated_ops.remove(&id);
        self.cam.pocket_diagnoses.remove(&id);
        self.cam.engagement_reports.remove(&id);
        if let Some(tid) = op.toolpath_id {
            self.cam.remove_toolpath(&mut self.scene, tid);
        }
        let mut outdated = 0usize;
        if let Some(p) = pos {
            for later in order.iter().skip(p + 1) {
                // M79: invalid paths are removed from the viewport.
                if self.invalidate_path(*later) {
                    outdated += 1;
                }
            }
        }
        self.meshes_dirty = true;
        self.status = if outdated > 0 {
            t!("op_dialog.deleted_outdated", name = op.name, n = outdated)
        } else {
            t!("op_dialog.deleted", name = op.name)
        };
        true
    }

    /// „Duplizieren“ (browser): a second operation like `id` right after it,
    /// e.g. for another tool; its window opens.
    pub fn duplicate_operation(&mut self, id: OperationId) -> Option<OperationId> {
        let name = self.cam_engine.operation(id)?.name.clone();
        let new = self.undoable(&t!("undo.what.duplicate", name = name), |s| {
            let new = s.cam_engine.duplicate_operation(id)?;
            // Later operations start from other rest material.
            let order = &s.cam_engine.operation_order;
            let n = order.iter().position(|o| *o == new).map(|i| i + 1).map_or(0, |i| s.invalidate_from(i));
            s.status = if n > 0 {
                t!("op_dialog.duplicated_outdated", name = name, n = n)
            } else {
                t!("op_dialog.duplicated", name = name)
            };
            Some(new)
        })?;
        self.meshes_dirty = true;
        self.open_op_dialog(new);
        Some(new)
    }

    /// Delete several operations (browser multi-selection), each as
    /// [`Self::delete_operation`]; one status line for all.
    pub fn delete_operations(&mut self, ids: &[crate::scene::object_id::OperationId]) -> usize {
        if let [id] = ids {
            return usize::from(self.delete_operation(*id));
        }
        self.undoable(&t!("undo.what.delete_many", n = ids.len()), |s| s.delete_operations_now(ids))
    }

    fn delete_operations_now(&mut self, ids: &[OperationId]) -> usize {
        let before: std::collections::HashSet<_> = self
            .cam_engine
            .operations
            .iter()
            .filter(|o| o.toolpath_id.is_some())
            .map(|o| o.id)
            .collect();
        let deleted = ids.iter().filter(|id| self.delete_operation(**id)).count();
        if deleted > 1 {
            let lost = before
                .iter()
                .filter(|id| !ids.contains(id))
                .filter(|id| self.cam_engine.operation(**id).is_some_and(|o| o.toolpath_id.is_none()))
                .count();
            self.status = if lost > 0 {
                t!("op_dialog.deleted_many_outdated", count = deleted, n = lost)
            } else {
                t!("op_dialog.deleted_many", count = deleted)
            };
        }
        deleted
    }

    /// Delete features (browser) with their operations and the paths of
    /// these; later paths are outdated as in [`Self::delete_operation`].
    /// A bore under a deleted counterbore keeps its link: it stays blocked.
    pub fn delete_features(&mut self, ids: &[FeatureId]) -> usize {
        let names: Vec<_> = ids.iter().filter_map(|id| self.cam_engine.feature(*id)).map(|f| f.name.clone()).collect();
        let what = match names.as_slice() {
            [] => return 0,
            [name] => name.clone(),
            _ => t!("op_dialog.features_n", n = names.len()),
        };
        self.undoable(&t!("undo.what.delete", name = what), |s| {
            let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| ids.contains(&o.feature_id)).map(|o| o.id).collect();
            let with_path = |s: &Self| s.cam_engine.operations.iter().filter(|o| !ops.contains(&o.id) && o.toolpath_id.is_some()).count();
            let before = with_path(s);
            for id in &ops {
                s.delete_operation_now(*id);
            }
            let outdated = before - with_path(s);
            s.cam_engine.remove_features(ids);
            s.meshes_dirty = true;
            s.status = t!("op_dialog.deleted", name = what);
            if !ops.is_empty() {
                s.status.push_str(&t!("op_dialog.deleted_with_ops", n = ops.len()));
            }
            if outdated > 0 {
                s.status.push_str(&t!("op_dialog.deleted_and_outdated", n = outdated));
            }
        });
        names.len()
    }

    /// Switches operations on or off (browser).
    pub fn enable_operations(&mut self, ids: &[OperationId], on: bool) {
        let what = if on { t!("undo.what.enable", n = ids.len()) } else { t!("undo.what.disable", n = ids.len()) };
        self.undoable(&what, |s| {
            for id in ids {
                if let Some(op) = s.cam_engine.operation_mut(*id) {
                    op.enabled = on;
                }
            }
        });
    }

    /// Close the dialog; `apply` = OK, otherwise Abbrechen (draft dropped).
    pub fn close_op_dialog(&mut self, apply: bool) {
        if apply {
            self.apply_op_dialog();
        } else if self.op_dialog_dirty() {
            self.status = t!("op_dialog.discarded").into();
        }
        self.op_dialog = None;
    }
}

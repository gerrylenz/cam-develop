//! Undo / redo for the plan and its operations (2026-12-21, step 1).
//!
//! Every action that changes the plan runs in [`AppState::undoable`]: the
//! plan before it is one step. Actions inside an action (switching the
//! strategy deletes the old operation) belong to the outer one.
//!
//! - A path stays when it is in the session now and everything it was made
//!   from is the same after the step (the fingerprints of
//!   [`crate::cam::CamSession::path_input_fingerprints`]). One removed since
//!   comes back under the stricter comparison of
//!   [`crate::cam::session::parked`] (step 2). Any other operation is
//!   outdated and its path made again by „Bahnen“.
//! - Stock, plate, jaws, work zero, material and the part's place belong to
//!   a step ([`Place`], step 3): put back together as they were. Changed
//!   past the history, the steps are refused ([`UndoHistory::place_now`]).
//! - Machine, chuck, the part's pose and the table are not part of a step
//!   ([`AppState::plan_context`]): one from before a change of those is not
//!   taken back.
//! - A confirmed clamping never comes back with its setup.

use crate::app::state::AppState;
use crate::cam::engine::CamEngineSnapshot;
use crate::cam::feature::CamFeature;
use crate::cam::machine_kinematics::MachineFinding;
use crate::cam::session::{nothing_to_cut_note, parked::{feature_keys, FeatureKey}};
use crate::scene::object_id::OperationId;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

/// Steps kept; the oldest goes first.
pub const MAX_STEPS: usize = 50;

/// The plan at one moment.
#[derive(Debug, Clone)]
struct PlanState {
    /// Shared between steps that did not change them.
    features: Arc<Vec<CamFeature>>,
    features_key: u64,
    /// Without the features.
    plan: CamEngineSnapshot,
    plan_key: u64,
    findings: Vec<MachineFinding>,
    outdated: HashSet<OperationId>,
    /// Shared like the features.
    place: Arc<Place>,
    place_key: u64,
    context: u64,
}

/// Where everything stands: what the session keeps and the app beside it.
#[derive(Debug)]
struct Place {
    cam: crate::cam::session::place::Place,
    workpiece: (glam::DVec2, f64),
    material: crate::cam::tool_library::Material,
    stock_origin: Option<crate::app::state::StockOrigin>,
    removed_stock: Option<(crate::geometry::bounding_box::Aabb, glam::DVec2)>,
    removed_jaws: bool,
}

#[derive(Debug, Clone)]
struct Step {
    label: String,
    state: PlanState,
}

#[derive(Debug, Default)]
pub struct UndoHistory {
    undo: Vec<Step>,
    redo: Vec<Step>,
    /// Inside an action.
    depth: usize,
    /// [`AppState::place_key`] after the last step: another one means that
    /// something moved past the history.
    place_now: Option<u64>,
    /// A drag on the table since its press: the plan before it.
    gesture: Option<PlanState>,
    /// The value being dragged: its changes are one step.
    joined: Option<&'static str>,
    /// The auto plan is being made on its thread from the plan as it stands.
    pub hold: bool,
}

impl UndoHistory {
    pub fn clear(&mut self) {
        self.undo.clear();
        self.redo.clear();
        self.place_now = None;
        self.gesture = None;
        self.joined = None;
    }

    /// The value is let go: the next change is a step of its own.
    pub fn end_joined(&mut self) {
        self.joined = None;
    }
}

fn hash(text: &str) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    text.hash(&mut h);
    h.finish()
}

fn json<T: serde::Serialize>(v: &T) -> String {
    // Through a value: its maps are sorted.
    serde_json::to_value(v).map(|v| v.to_string()).unwrap_or_default()
}

/// What the user edits in a plan: without the selection and without what the
/// check and the path generation write into the operations.
fn plan_key(s: &CamEngineSnapshot) -> u64 {
    let mut ops = serde_json::to_value(&s.operations).unwrap_or_default();
    for op in ops.as_array_mut().into_iter().flatten().filter_map(|o| o.as_object_mut()) {
        for k in ["toolpath_id", "feasibility", "feasibility_before_paths", "strategy_notes", "sequence"] {
            op.remove(k);
        }
    }
    hash(&format!("{ops}|{}|{}|{}|{}|{}|{}|{}", json(&s.setups), json(&s.wcs), json(&s.operation_order), s.manual_order, s.part_by_part, s.zero_per_block, json(&s.block_places)))
}

impl AppState {
    /// Everything a plan is made for that is not part of a step.
    fn plan_context(&self) -> u64 {
        let c = &self.cam;
        let m = &c.tool_library.machine;
        let plasma = c.is_plasma().then(|| m.cutter().path_inputs());
        hash(&format!(
            "{:?}|{}|{}|{}|{:?}|{plasma:?}",
            (self.model_pose, c.table_top()),
            json(&c.rotary_mount),
            json(&m.kinematics),
            json(&m.process),
            c.wcs_place_offset,
        ))
    }

    fn place_key(&self) -> u64 {
        let e = &self.cam_engine;
        hash(&format!("{}|{:?}|{:?}", self.cam.place_key(&self.scene), (e.workpiece_xy, e.workpiece_z), self.cam.library_material))
    }

    fn place(&self) -> Place {
        Place {
            cam: self.cam.place(&self.scene),
            workpiece: (self.cam_engine.workpiece_xy, self.cam_engine.workpiece_z),
            material: self.cam.library_material,
            stock_origin: self.stock_origin.clone(),
            removed_stock: self.removed_stock,
            removed_jaws: self.removed_jaws,
        }
    }

    fn put_place(&mut self, p: &Place) {
        if let Err(e) = self.cam.put_place(&mut self.scene, &p.cam) {
            // (Objects of this model only; said, not hidden.)
            self.show_notice(t!("commands.why.undo_other_context"), e);
        }
        (self.cam_engine.workpiece_xy, self.cam_engine.workpiece_z) = p.workpiece;
        (self.stock_origin, self.removed_stock, self.removed_jaws) = (p.stock_origin.clone(), p.removed_stock, p.removed_jaws);
        if self.cam.library_material != p.material {
            self.cam.library_material = p.material;
            self.tool_table.material = p.material;
            let _ = self.cam.sync_tools_from_library(&mut self.scene);
        }
    }

    fn plan_state(&self) -> PlanState {
        let features_key = hash(&json(&self.cam_engine.features));
        let h = &self.history;
        let known = h.undo.last().into_iter().chain(h.redo.last()).find(|s| s.state.features_key == features_key);
        let place_key = self.place_key();
        let stood = h.undo.last().into_iter().chain(h.redo.last()).find(|s| s.state.place_key == place_key);
        let place = stood.map_or_else(|| Arc::new(self.place()), |s| Arc::clone(&s.state.place));
        let mut plan = self.cam_engine.snapshot();
        let own = std::mem::take(&mut plan.features);
        PlanState {
            features: known.map_or_else(|| Arc::new(own), |s| Arc::clone(&s.state.features)),
            features_key,
            plan_key: plan_key(&plan),
            plan,
            findings: self.cam_engine.machine_findings.clone(),
            outdated: self.cam.outdated_ops.clone(),
            place,
            place_key,
            context: self.plan_context(),
        }
    }

    fn before_step(&mut self) -> PlanState {
        self.cam.confirm_origins(&self.cam_engine, &self.scene);
        self.plan_state()
    }

    /// Runs `action`; when it changed the plan, it becomes the step `label`.
    pub fn undoable<R>(&mut self, label: &str, action: impl FnOnce(&mut Self) -> R) -> R {
        if self.history.depth > 0 {
            return action(self);
        }
        (self.history.joined, self.history.gesture) = (None, None);
        let before = self.before_step();
        self.history.depth += 1;
        let r = action(self);
        self.history.depth -= 1;
        self.drop_loose_paths();
        self.take_step(label, before);
        r
    }

    /// [`Self::undoable`] for a value that is dragged (`key`): all its
    /// changes until [`UndoHistory::end_joined`] are one step.
    pub fn undoable_joined<R>(&mut self, label: &str, key: &'static str, action: impl FnOnce(&mut Self) -> R) -> R {
        if self.history.depth > 0 {
            return action(self);
        }
        let goes_on = self.history.joined == Some(key);
        let before = self.before_step();
        self.history.depth += 1;
        let r = action(self);
        self.history.depth -= 1;
        self.history.gesture = None;
        if self.take_step(label, before) {
            let h = &mut self.history;
            if goes_on && h.undo.len() > 1 {
                // The step of the first change stands for all.
                h.undo.pop();
            }
            h.joined = Some(key);
        }
        r
    }

    /// The pointer goes down on the view: a drag of the part may start.
    pub fn gesture_starts(&mut self) {
        if self.history.depth == 0 {
            self.history.gesture = Some(self.before_step());
        }
    }

    /// The drag is over (its paths made again): one step.
    fn gesture_ends(&mut self, label: &str) {
        if let Some(before) = self.history.gesture.take() {
            self.history.joined = None;
            self.take_step(label, before);
        }
    }

    /// Something that moves the zero without being a step (another setup is
    /// chosen): the steps before it stay good.
    pub fn no_step<R>(&mut self, action: impl FnOnce(&mut Self) -> R) -> R {
        let in_step = self.history.place_now.is_some_and(|k| k == self.place_key());
        let r = action(self);
        if in_step {
            self.history.place_now = Some(self.place_key());
        }
        r
    }

    /// `before` becomes a step when the plan or the place is another now.
    fn take_step(&mut self, label: &str, before: PlanState) -> bool {
        if self.history.place_now.is_some_and(|k| k != before.place_key) {
            // Moved past the history: what was before does not fit.
            self.history.clear();
        }
        let context = self.plan_context();
        if before.context != context {
            // Another machine, pose …: nothing from before fits.
            self.history.clear();
            self.cam.parked.clear();
            return false;
        }
        let place_key = self.place_key();
        if before.place_key == place_key
            && before.features_key == hash(&json(&self.cam_engine.features)) && before.plan_key == plan_key(&self.plan_only())
        {
            return false;
        }
        let h = &mut self.history;
        h.place_now = Some(place_key);
        h.redo.clear();
        h.undo.retain(|s| s.state.context == context);
        h.undo.push(Step { label: label.to_string(), state: before });
        if h.undo.len() > MAX_STEPS {
            h.undo.remove(0);
        }
        true
    }

    /// The part is dragged on the table by `by`: zero and stock go along
    /// (the view moved its objects and features). `dropped`: let go — stock,
    /// jaws and paths are made again, the whole drag is one step.
    pub fn drag_on_table(&mut self, by: glam::DVec2, dropped: Option<crate::scene::object_id::CadObjectId>) {
        if by.length_squared() > 0.0 {
            self.cam.translate_wcs_origin_xy(by.x, by.y);
            self.cam.translate_stock_xy(&mut self.scene, by.x, by.y);
            self.meshes_dirty = true;
        }
        let Some(root) = dropped else { return };
        let doc = self.document.as_ref();
        match self.cam.regenerate_after_workpiece_move(&mut self.cam_engine, &mut self.scene, doc, Some(root)) {
            Ok(Some(msg)) => {
                self.status = msg;
                self.meshes_dirty = true;
            }
            Ok(None) => {}
            Err(err) => self.status = t!("app.after_move", err = err),
        }
        self.gesture_ends(t!("undo.what.place"));
    }

    fn plan_only(&self) -> CamEngineSnapshot {
        let mut s = self.cam_engine.snapshot();
        s.features = Vec::new();
        s
    }

    /// The step „Rückgängig“ takes back, or why there is none.
    pub fn undo_label(&self) -> Result<&str, &'static str> {
        self.step_label(self.history.undo.last(), t!("commands.why.nothing_to_undo"))
    }

    pub fn redo_label(&self) -> Result<&str, &'static str> {
        self.step_label(self.history.redo.last(), t!("commands.why.nothing_to_redo"))
    }

    fn step_label<'a>(&self, step: Option<&'a Step>, none: &'static str) -> Result<&'a str, &'static str> {
        let step = step.ok_or(none)?;
        if self.history.hold || self.plan_requested || self.paths_requested {
            return Err(t!("commands.why.undo_busy"));
        }
        if self.op_dialog_dirty() || self.tool_question.is_some() || self.question.is_some() || self.template_dialog.is_some() || self.stock_dialog.is_some() || self.shapes.open || self.confirm_rerecognize {
            return Err(t!("commands.why.undo_window_open"));
        }
        if step.state.context != self.plan_context() || self.history.place_now.is_some_and(|k| k != self.place_key()) {
            return Err(t!("commands.why.undo_other_context"));
        }
        Ok(&step.label)
    }

    pub fn undo(&mut self) -> bool {
        self.step(false)
    }

    pub fn redo(&mut self) -> bool {
        self.step(true)
    }

    fn step(&mut self, redo: bool) -> bool {
        let ok = if redo { self.redo_label() } else { self.undo_label() };
        if let Err(why) = ok {
            self.status = why.into();
            return false;
        }
        let now = self.before_step();
        let h = &mut self.history;
        let (from, to) = if redo { (&mut h.redo, &mut h.undo) } else { (&mut h.undo, &mut h.redo) };
        let Some(Step { label, state }) = from.pop() else { return false };
        to.push(Step { label: label.clone(), state: now });
        (self.history.joined, self.history.gesture) = (None, None);
        let outdated = self.put_plan(state);
        self.history.place_now = Some(self.place_key());
        let what = if redo { t!("undo.redone", what = label) } else { t!("undo.undone", what = label) };
        self.status = if outdated > 0 { format!("{what} · {}", t!("undo.outdated", n = outdated)) } else { what };
        true
    }

    /// Puts the plan of a step in place; returns how many operations lost
    /// their path by it.
    fn put_plan(&mut self, to: PlanState) -> usize {
        let mut old_ops: HashMap<OperationId, _> = self.cam_engine.operations.iter().map(|o| (o.id, o.clone())).collect();
        // „Bahnen entfernen“ leaves the operations pointing at nothing.
        for o in old_ops.values_mut() {
            o.toolpath_id = o.toolpath_id.filter(|t| self.cam.toolpaths.contains_key(t));
        }
        // What the clamping of a setup depends on (not which operations it has).
        let clamped = |s: &crate::cam::setup::CamSetup| json(&(&s.name, s.wcs_slot, &s.frame, &s.rotary_position));
        let old_setups: HashMap<u64, String> = self.cam_engine.setups.iter().map(|s| (s.id.0, clamped(s))).collect();
        let old_fps = self.cam.path_input_fingerprints(&self.cam_engine);
        let (sel_op, sel_feature) = (self.cam_engine.selected_operation, self.cam_engine.selected_feature);
        let sel_features = std::mem::take(&mut self.cam_engine.selected_features);
        // A feature that is in both plans but not the same, or anything that
        // stood elsewhere: no path of now is safe.
        let stays = to.place_key == self.place_key();
        if !stays {
            self.put_place(&to.place);
        }
        let same_features = stays && {
            // The paths of now were made from these; an edit of this very
            // frame is not in them.
            let old = self.cam.path_features.clone().unwrap_or_else(|| feature_keys(&self.cam_engine));
            to.features.iter().all(|f| old.get(&f.id).is_none_or(|o| o.fits(&FeatureKey::of(f))))
        };

        let mut plan = to.plan;
        plan.features = to.features.as_ref().clone();
        self.cam_engine.restore_from_snapshot(plan);
        self.cam_engine.machine_findings = to.findings;
        // What is selected stays selected while it exists.
        if let Some(id) = sel_op.filter(|id| self.cam_engine.operation(*id).is_some()) {
            self.cam_engine.selected_operation = Some(id);
        }
        if let Some(id) = sel_feature.filter(|id| self.cam_engine.feature(*id).is_some()) {
            self.cam_engine.selected_feature = Some(id);
            self.cam_engine.selected_features = sel_features.into_iter().filter(|f| self.cam_engine.feature(*f).is_some()).collect();
        }

        let fps = self.cam.path_input_fingerprints(&self.cam_engine);
        let made = |o: &crate::cam::operations::CamOperation| o.toolpath_id.is_some() || nothing_to_cut_note(o).is_some();
        // Paths that do not stay leave first: with the features as they are
        // now one of them may be the very path looked for below.
        let keeps = |cam: &crate::cam::CamSession, o: &crate::cam::operations::CamOperation| {
            let from = cam.path_inputs.get(&o.id).or(old_fps.get(&o.id));
            made(o) && same_features && from.is_some() && fps.get(&o.id) == from
        };
        let gone: Vec<_> = {
            let mut gone: Vec<_> = old_ops
                .values()
                .filter(|o| self.cam_engine.operation(o.id).is_none() || !keeps(&self.cam, o))
                .filter_map(|o| o.toolpath_id)
                .collect();
            gone.sort_unstable_by_key(|t| t.0);
            gone
        };
        self.cam.park_toolpaths(&mut self.scene, &gone);
        // Computed only when a path may come back.
        let mut around = None;
        let mut back = Vec::new();
        // An earlier operation lost its path: the later ones, made on what it
        // left, are made again with it.
        let mut gap = false;
        let mut lost = 0;
        let mut order = self.cam_engine.operation_order.clone();
        order.extend(self.cam_engine.operations.iter().map(|o| o.id).filter(|id| !self.cam_engine.operation_order.contains(id)));
        for id in order.iter().copied() {
            let Some(op) = self.cam_engine.operations.iter_mut().find(|o| o.id == id) else { continue };
            let old = old_ops.get(&id);
            if let Some(o) = old.filter(|o| keeps(&self.cam, o)) {
                op.toolpath_id = o.toolpath_id;
                op.feasibility = o.feasibility;
                op.feasibility_before_paths = o.feasibility_before_paths;
                op.strategy_notes = o.strategy_notes.clone();
                if let Some(fp) = fps.get(&id) {
                    self.cam.path_inputs.insert(id, *fp);
                }
                continue;
            }
            let had = made(op) || to.outdated.contains(&id) || self.cam.outdated_ops.contains(&id) || old.is_some_and(made);
            let then = op.clone();
            crate::app::op_dialog::drop_path_results(op);
            self.cam.path_inputs.remove(&id);
            self.cam.engagement_reports.remove(&id);
            if !had {
                continue;
            }
            if let Some(fp) = fps.get(&id).filter(|_| !gap && then.enabled) {
                let (env, features) = around
                    .get_or_insert_with(|| (self.cam.path_environment(&self.cam_engine, &self.scene), feature_keys(&self.cam_engine)));
                if let Some(p) = self.cam.parked.take(id, *fp, *env, features) {
                    let tid = p.path.as_ref().map(|t| t.id);
                    if let Some(op) = self.cam_engine.operation_mut(id) {
                        op.toolpath_id = tid;
                        // The step's own results when they are of this path.
                        let own = then.toolpath_id == tid && made(&then);
                        let r = &p.origin.results;
                        op.feasibility = if own { then.feasibility } else { r.feasibility };
                        op.feasibility_before_paths = if own { then.feasibility_before_paths } else { r.feasibility_before_paths };
                        op.strategy_notes = if own { then.strategy_notes } else { r.notes.clone() };
                    }
                    self.cam.path_inputs.insert(id, *fp);
                    self.cam.outdated_ops.remove(&id);
                    back.push(p);
                    continue;
                }
            }
            gap |= then.enabled;
            if old.is_some_and(|o| o.toolpath_id.is_some()) {
                lost += 1;
            }
            self.cam.outdated_ops.insert(id);
        }

        let in_order: Vec<_> = order.iter().filter_map(|id| self.cam_engine.operation(*id)?.toolpath_id).collect();
        if !gone.is_empty() || !back.is_empty() {
            self.cam.unpark_toolpaths(&mut self.scene, back, &in_order);
        }
        let ids: HashSet<_> = self.cam_engine.operations.iter().map(|o| o.id).collect();
        self.cam.outdated_ops.retain(|id| ids.contains(id));
        self.cam.path_inputs.retain(|id, _| ids.contains(id));
        // What came back was made from the features as they are now; what
        // stayed keeps what it was made from.
        let mut made_from = feature_keys(&self.cam_engine);
        if let Some(old) = self.cam.path_features.take().filter(|_| same_features) {
            Arc::make_mut(&mut made_from).extend(old.iter().map(|(id, k)| (*id, *k)));
        }
        self.cam.path_features = Some(made_from);
        self.cam.pocket_diagnoses.retain(|id, _| ids.contains(id));
        self.cam.engagement_reports.retain(|id, _| ids.contains(id));
        // A clamping is confirmed for the setup the user saw.
        for s in &self.cam_engine.setups {
            if old_setups.get(&s.id.0) != Some(&clamped(s)) {
                self.cam.clamping.remove(&s.id.0);
            }
        }

        if let Some((id, page)) = self.op_dialog.as_ref().map(|d| (d.op_id, d.page)) {
            self.op_dialog = None;
            if self.cam_engine.operation(id).is_some() {
                self.open_op_dialog(id);
                if let Some(d) = self.op_dialog.as_mut() {
                    d.page = page;
                }
            }
        }
        self.meshes_dirty = true;
        lost
    }
}

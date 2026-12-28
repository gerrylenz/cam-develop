//! Clampings of the part (accepted 2026-12-23): when the plan of one
//! clamping is done, the part is turned over and clamped again; the stock of
//! the new clamping is the part plus the allowance the one before left. Each
//! clamping keeps its own pose, stock, plan, work offsets and NC program; the
//! one worked on is the live state, the others are stored as projects.

use crate::app::commands::FileDialogs;
use crate::app::project_io::ProjectLoad;
use crate::app::state::AppState;
use crate::cam::project::{CamProjectFile, Clamping};
use glam::{DMat4, DQuat};
use std::path::PathBuf;

/// Dialogs of a switch: the STEP file is the one loaded, nothing to pick.
struct Quiet;
impl FileDialogs for Quiet {
    fn pick_step(&mut self) -> Option<PathBuf> {
        None
    }
    fn pick_toolpath(&mut self) -> Option<PathBuf> {
        None
    }
    fn save_toolpath(&mut self) -> Option<PathBuf> {
        None
    }
    fn save_collision_report(&mut self) -> Option<PathBuf> {
        None
    }
    fn pick_project(&mut self) -> Option<PathBuf> {
        None
    }
    fn save_project(&mut self) -> Option<PathBuf> {
        None
    }
}

impl AppState {
    /// Where the stored clampings say they were saved: next to the STEP
    /// file (only the relative STEP path depends on it).
    fn clamping_path(&self) -> PathBuf {
        let step = self.last_path.clone().or_else(|| self.document.as_ref().map(|d| d.source_path.clone())).unwrap_or_default();
        step.with_extension("camproj")
    }

    /// The clamping worked on as a project (without the list of clampings).
    fn clamping_snapshot(&self) -> CamProjectFile {
        let mut p = self.project_for_save(&self.clamping_path());
        p.clampings.clear();
        p.active_clamping = 0;
        p
    }

    /// Names of the clampings and which one is worked on (`None`: only one).
    pub fn clamping_names(&self) -> Option<(Vec<String>, usize)> {
        (self.clampings.len() > 1).then(|| (self.clampings.iter().map(|c| c.name.clone()).collect(), self.active_clamping))
    }

    /// Why the part cannot be turned over now (`None`: it can).
    pub fn turn_over_blocked(&self) -> Option<&'static str> {
        if self.document.is_none() {
            return Some(t!("clamping.no_model"));
        }
        if self.cam.is_plasma() {
            return Some(t!("clamping.plasma"));
        }
        let step = self.last_path.as_ref().and_then(|p| p.extension()).map(|e| e.to_ascii_lowercase());
        if !step.is_some_and(|e| e == "step" || e == "stp") {
            return Some(t!("clamping.step_only"));
        }
        if self.cam.rotary_mount.is_some() {
            return Some(t!("session.finished_rotary"));
        }
        if self.cam.stock.is_none() {
            return Some(t!("session.finished_no_stock"));
        }
        if !self.cam_engine.operations.iter().any(|o| o.enabled && o.toolpath_id.is_some()) {
            return Some(t!("session.finished_no_paths"));
        }
        // An outdated path would leave a stock that is not what is milled.
        (self.outdated_paths() > 0).then(|| t!("clamping.paths_open_any"))
    }

    /// Operations switched on whose path is outdated.
    fn outdated_paths(&self) -> usize {
        self.cam_engine.operations.iter().filter(|o| o.enabled && o.toolpath_id.is_some() && self.cam.outdated_ops.contains(&o.id)).count()
    }

    /// Operations switched on without a path: what they would cut stays
    /// in the stock of the next clamping (often the underside, which only
    /// the next clamping can reach).
    fn ops_without_path(&self) -> usize {
        self.cam_engine.operations.iter().filter(|o| o.enabled && o.toolpath_id.is_none()).count()
    }

    /// [`Self::turn_over_blocked`] as said in the status line.
    pub fn turn_over_refusal(&self) -> Option<String> {
        let why = self.turn_over_blocked()?;
        let n = self.outdated_paths();
        Some(if n > 0 { t!("clamping.paths_open", n = n).to_string() } else { why.to_string() })
    }

    /// Turn the part over (180° about X) into a new clamping whose stock is
    /// what the plan of this one leaves. The plan of this clamping is kept
    /// with it; the new one starts without a plan. Returns the status.
    pub fn turn_over_clamping(&mut self) -> Result<String, String> {
        self.new_clamping(true)
    }

    /// A new clamping with the part lying as it does (laid anew there with
    /// the side onto the table or ±90°, the stock going with it), its stock
    /// what the plan of this one leaves.
    pub fn add_clamping(&mut self) -> Result<String, String> {
        self.new_clamping(false)
    }

    /// Every clamping is of the part as it was loaded: its file is read
    /// again for each.
    fn same_file_for_clampings(&self) -> Result<(), String> {
        if self.model_file_changed()? { Err(t!("clamping.file_changed").into()) } else { Ok(()) }
    }

    fn new_clamping(&mut self, turn_over: bool) -> Result<String, String> {
        if let Some(why) = self.turn_over_refusal() {
            return Err(why);
        }
        self.same_file_for_clampings()?;
        let path = self.last_path.clone().or_else(|| self.document.as_ref().map(|d| d.source_path.clone())).ok_or_else(|| t!("clamping.no_model").to_string())?;
        let finished = self.finished_part_stock()?;
        let old = crate::app::part_pose::model_world_pose(self).ok_or_else(|| t!("clamping.no_model").to_string())?;
        // Turned about the stock's middle: the part lies where the stock
        // was; laid onto the table middle after the import.
        let c = (finished.aabb.min + finished.aabb.max) * 0.5;
        let turn = if turn_over {
            DMat4::from_translation(c) * DMat4::from_quat(DQuat::from_rotation_x(std::f64::consts::PI)) * DMat4::from_translation(-c)
        } else {
            DMat4::IDENTITY
        };
        let snapshot = self.clamping_snapshot();
        if self.clampings.is_empty() {
            self.clampings.push(Clamping { name: t!("clamping.name", n = 1).into(), project: None, kept: None });
            self.active_clamping = 0;
        }
        self.clampings[self.active_clamping].project = Some(Box::new(snapshot));
        self.clampings[self.active_clamping].kept = Some(self.kept_clamping());
        let n = self.clampings.len() + 1;
        let name = if turn_over { t!("clamping.name_turned", n = n) } else { t!("clamping.name", n = n) };
        self.clampings.push(Clamping { name: name.into(), project: None, kept: None });
        self.active_clamping = self.clampings.len() - 1;
        let mut note = if turn_over { t!("clamping.turned", n = n) } else { t!("clamping.added", n = n) }.to_string();
        let left = self.ops_without_path();
        if left > 0 {
            note.push_str(&format!(" · {}", t!("clamping.ops_left", n = left)));
        }
        self.pending_reimport = Some((path, turn * self.model_pose, note.clone()));
        self.pending_restock = None;
        self.pending_plate = self.cam.plate();
        self.pending_turned_stock = Some((finished, old));
        self.stock_origin = None;
        self.status = format!("{note} …");
        Ok(note)
    }

    /// The stock the next clamping starts from: the part as this clamping
    /// leaves it. Outside it is the part plus the allowance not milled away
    /// (a side the contour or the facing took is the part's face, exactly);
    /// inside, the simulation says what was taken (bores and openings
    /// through the part are open, the underside not milled yet is still
    /// there).
    pub(crate) fn finished_part_stock(&self) -> Result<crate::cam::stock::StockBox, String> {
        let finished = self.cam.finished_stock()?;
        let raw = self.cam.stock.as_ref().map(|s| s.aabb).ok_or_else(|| t!("session.finished_no_stock").to_string())?;
        let Some(part) = crate::cam::CamSession::union_cad_aabb(&self.scene, &self.scene.part_body_ids()) else {
            return Ok(finished);
        };
        Ok(finished.fitted_to_part(&part, &raw).unwrap_or(finished))
    }

    /// A clamping after the first: its stock is what the ones before left.
    pub(crate) fn later_clamping(&self) -> bool {
        self.active_clamping > 0 && self.clampings.len() > 1
    }

    /// Share of the room over a feature an earlier clamping did not mill
    /// that may hold stock with the feature still finished: the corners a
    /// cutter's radius left of the feature beside it that was milled.
    const OTHERS_REST_SHARE: f64 = 0.02;
    /// Samples of thicker stock a feature an earlier clamping milled may
    /// show with it still finished (single columns at its edge).
    const OWN_REST_SAMPLES: usize = 3;

    /// What a later clamping plans of the features (2026-12-23): `done`,
    /// those the clampings before left no stock on but the part; `rest`,
    /// those one of them milled (a path its spindle could cut) that still
    /// hold stock — a rest for a tool smaller than the smallest it took.
    /// By the stable key of the feature, the same in every clamping of the
    /// STEP file.
    pub(crate) fn later_clamping_plan(&self) -> (Vec<crate::scene::object_id::FeatureId>, Vec<crate::cam::engine::RestFeature>) {
        let Some(stock) = self.cam.stock.as_ref() else { return Default::default() };
        let mut tris = Vec::new();
        for id in self.scene.part_body_ids() {
            let m = match self.cam.body_mesh(&self.scene, id) {
                Ok(Some(m)) => m,
                Ok(None) => continue,
                // Nobody knows what is left on it: everything is planned.
                Err(_) => return Default::default(),
            };
            let w = self.scene.world_matrix(id).unwrap_or(DMat4::IDENTITY);
            tris.extend(m.triangles(w));
        }
        let earlier = self.milled_before();
        let (mut done, mut rest) = (Vec::new(), Vec::new());
        for r in crate::cam::stock::feature_rests(stock, &tris, &self.cam_engine.features) {
            let Some(f) = self.cam_engine.feature(r.id) else { continue };
            match earlier.get(f.stable_key.as_str()) {
                Some((d, of)) if r.thick > Self::OWN_REST_SAMPLES => {
                    rest.push(crate::cam::engine::RestFeature { id: r.id, below: *d, of: of.clone() });
                }
                Some(_) => done.push(r.id),
                None if r.share <= Self::OTHERS_REST_SHARE => done.push(r.id),
                None => {}
            }
        }
        (done, rest)
    }

    /// Features the clampings before milled with a path their spindle could
    /// cut, by stable key: the smallest tool Ø on each and that operation.
    fn milled_before(&self) -> std::collections::HashMap<&str, (f64, String)> {
        let cut = crate::cam::machine_kinematics::MACHINE_PARALLEL_MAX_DEG.to_radians().cos();
        let mut earlier: std::collections::HashMap<&str, (f64, String)> = std::collections::HashMap::new();
        for c in self.clampings.iter().take(self.active_clamping) {
            let Some(p) = c.project.as_ref() else { continue };
            let Some(plan) = p.cam_plan.as_ref() else { continue };
            for op in plan.operations.iter().filter(|o| o.enabled && o.toolpath_id.is_some() && o.approach.normalize_or_zero().z >= cut) {
                let Some(f) = plan.features.iter().find(|f| f.id == op.feature_id).filter(|f| !f.stable_key.is_empty()) else { continue };
                let Some(d) = op.tool_id.and_then(|t| p.tools.iter().find(|x| x.id == t)).map(|t| t.diameter) else { continue };
                let label = format!("{}: {} (Ø{d:.1})", c.name, op.name);
                let e = earlier.entry(f.stable_key.as_str()).or_insert_with(|| (d, label.clone()));
                if d < e.0 {
                    *e = (d, label);
                }
            }
        }
        earlier
    }

    /// What the clampings before the one worked on finished, for its path
    /// generation: bores drilled to their full depth there (by the stable
    /// key of the feature, the same in every clamping of the STEP file).
    pub(crate) fn refresh_earlier_clampings(&mut self) {
        use crate::cam::feature::FeatureKind;
        use crate::cam::operations::OperationKind;
        let mut done = std::collections::HashMap::new();
        for c in self.clampings.iter().take(self.active_clamping) {
            let Some(plan) = c.project.as_ref().and_then(|p| p.cam_plan.as_ref()) else { continue };
            for op in plan.operations.iter().filter(|o| o.enabled && o.toolpath_id.is_some() && o.kind == OperationKind::Drilling) {
                let Some(f) = plan.features.iter().find(|f| f.id == op.feature_id) else { continue };
                if f.kind != FeatureKind::Hole || f.stable_key.is_empty() {
                    continue;
                }
                // Depth 0: the whole bore.
                let full = op.depth <= 1e-6 || op.depth >= f.dimensions.depth - 1e-3;
                if full {
                    done.entry(f.stable_key.clone()).or_insert_with(|| format!("{}: {}", c.name, op.name));
                }
            }
        }
        self.cam.done_in_earlier_clamping = done;
    }

    /// After the import of a turned part: the stock of the clamping before,
    /// moved exactly as the part was (turned over, laid on the table), then
    /// both onto the table. Returns the status addition.
    pub(crate) fn lay_turned_stock(&mut self) -> Option<String> {
        self.refresh_earlier_clampings();
        let (stock, old) = self.pending_turned_stock.take()?;
        let new = crate::app::part_pose::model_world_pose(self)?;
        // Quarter turns and a shift (turned over, side onto the table, ±90°).
        let Some(turned) = stock.moved_square(new * old.inverse(), crate::cam::session::FINISHED_STOCK_COLUMNS) else {
            return Some(t!("clamping.stock_lost").into());
        };
        let plate = self.pending_plate.take();
        if let Err(e) = self.cam.set_stock_box(&mut self.scene, turned) {
            return Some(t!("state.restock_failed", err = e.to_string()).into());
        }
        if let Some(p) = plate {
            if let Err(e) = self.cam.set_plate(&mut self.scene, Some(p)) {
                eprintln!("cam-develop: Opferplatte: {e}");
            }
        }
        self.meshes_dirty = true;
        let mut out = vec![t!("clamping.stock_taken").to_string()];
        out.extend(self.after_stock_change(None));
        Some(out.join(" · "))
    }

    /// The import of a turned part or of a clamping switched to failed: the
    /// clamping worked on stays the one before.
    pub fn clamping_import_failed(&mut self) {
        if self.pending_turned_stock.take().is_some() && self.clampings.len() > 1 {
            self.clampings.pop();
            self.active_clamping = self.clampings.len() - 1;
            self.clampings[self.active_clamping].project = None;
            if self.clampings.len() == 1 {
                self.clampings.clear();
                self.active_clamping = 0;
            }
        }
        self.clamping_switch = None;
        self.clamping_delete = false;
    }

    /// Why clamping `k` cannot be deleted now (`None`: it can). Only the
    /// last one: the stock of each is what the one before leaves, a later
    /// one would count on stock milled away that still stands.
    pub fn delete_clamping_blocked(&self, k: usize) -> Option<&'static str> {
        if self.clampings.len() < 2 || k >= self.clampings.len() {
            return Some(t!("clamping.no_such"));
        }
        if k + 1 != self.clampings.len() {
            return Some(t!("clamping.delete_last_first"));
        }
        // An import under way belongs to a new clamping or a switch.
        let busy = self.pending_reimport.is_some() || self.pending_project.is_some() || self.clamping_switch.is_some() || self.pending_turned_stock.is_some();
        busy.then(|| t!("clamping.delete_busy"))
    }

    /// Delete the last clamping `k` with its plan. Worked on, the one before
    /// is loaded first; where that fails nothing is deleted.
    pub fn delete_clamping(&mut self, k: usize) -> Result<(), String> {
        self.confirm_delete_clamping = None;
        if let Some(why) = self.delete_clamping_blocked(k) {
            return Err(why.into());
        }
        if k != self.active_clamping {
            self.drop_last_clamping();
            return Ok(());
        }
        self.clamping_delete = true;
        let done = self.switch_clamping(k - 1);
        if done.is_err() {
            self.clamping_delete = false;
        }
        done.map(|_| ())
    }

    /// The last clamping goes; a single one left is the project itself.
    pub(crate) fn drop_last_clamping(&mut self) {
        let Some(gone) = self.clampings.pop() else { return };
        if self.clampings.len() < 2 {
            self.clampings.clear();
            self.active_clamping = 0;
        }
        self.status = t!("clamping.deleted", name = gone.name);
    }

    /// The session-only state of the clamping worked on.
    fn kept_clamping(&self) -> crate::cam::project::KeptClamping {
        crate::cam::project::KeptClamping {
            pocket_diagnoses: self.cam.pocket_diagnoses.clone(),
            pocket_export_ok: self.cam.pocket_export_ok.clone(),
            path_inputs: self.cam.path_inputs.clone(),
        }
    }

    /// Back on a clamping switched to: its pocket releases and what its
    /// paths were made from, as they were.
    pub(crate) fn restore_kept_clamping(&mut self) {
        if let Some(k) = self.clampings.get_mut(self.active_clamping).and_then(|c| c.kept.take()) {
            self.cam.pocket_diagnoses = k.pocket_diagnoses;
            self.cam.pocket_export_ok = k.pocket_export_ok;
            self.cam.path_inputs = k.path_inputs;
        }
    }

    /// Work on clamping `k`: this one is stored, `k` is loaded in its pose
    /// with its stock and plan. Returns whether it was applied or queued.
    pub fn switch_clamping(&mut self, k: usize) -> Result<ProjectLoad, String> {
        if k == self.active_clamping || k >= self.clampings.len() {
            return Err(t!("clamping.no_such").into());
        }
        self.same_file_for_clampings()?;
        let target = self.clampings[k].project.clone().ok_or_else(|| t!("clamping.no_such").to_string())?;
        let mut list = self.clampings.clone();
        list[self.active_clamping].project = Some(Box::new(self.clamping_snapshot()));
        list[self.active_clamping].kept = Some(self.kept_clamping());
        let kept = list.clone();
        list[k].project = None;
        self.clamping_switch = Some((list, k));
        let path = self.clamping_path();
        let load = self.begin_project_load(&path, *target, &mut Quiet);
        if load == ProjectLoad::Aborted {
            self.clamping_switch = None;
            self.clampings = kept;
            return Err(self.status.clone());
        }
        Ok(load)
    }
}

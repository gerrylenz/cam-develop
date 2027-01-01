//! CAM project save / load with the workpiece: the STEP file is re-imported in
//! the stored pose and put back at its stored place on the table before the
//! plan (stored in table coordinates) is applied (project version 3).

use crate::app::commands::{Answer, FileDialogs};
use crate::app::state::{AppState, Question};
use crate::cam::project::{CamProjectFile, WorkpiecePlacement, file_fingerprint, relative_path};
use glam::{DMat4, DVec2};
use std::path::{Path, PathBuf};

/// A project waiting for its STEP re-import.
#[derive(Debug, Clone)]
pub struct PendingProject {
    pub project: CamProjectFile,
    pub project_path: PathBuf,
    /// The STEP file is another than the plan was made for: the plan is
    /// fitted to the new part ([`crate::app::model_reload`]).
    pub changed: Option<crate::app::model_reload::Changed>,
}

/// Outcome of [`AppState::begin_project_load`].
#[derive(Debug, Clone, PartialEq)]
pub enum ProjectLoad {
    /// Applied now (status line set).
    Applied,
    /// STEP re-import queued (`pending_reimport`); the application calls
    /// [`AppState::finish_project_load`] when it is done.
    Queued,
    /// The user is asked in the program's window first
    /// ([`AppState::answer_question`] goes on).
    Asked,
    /// Nothing changed (status line set).
    Aborted,
}

fn pose_of(w: &WorkpiecePlacement) -> DMat4 {
    DMat4::from_cols_array(&w.pose)
}

fn same_pose(a: DMat4, b: DMat4) -> bool {
    a.to_cols_array().iter().zip(b.to_cols_array()).all(|(x, y)| (x - y).abs() < 1e-9)
}

fn same_file(a: &Path, b: &Path) -> bool {
    match (a.canonicalize(), b.canonicalize()) {
        (Ok(x), Ok(y)) => x == y,
        _ => a == b,
    }
}

impl AppState {
    /// Path of the loaded STEP model, if any.
    pub(crate) fn model_path(&self) -> Option<PathBuf> {
        self.document.as_ref()?;
        self.last_path.clone().or_else(|| self.document.as_ref().map(|d| d.source_path.clone()))
    }

    /// The model with its pose, as [`crate::ui::arrange`] takes it apart.
    pub(crate) fn arranged_model(&self) -> Option<(PathBuf, DMat4)> {
        Some((self.model_path()?, self.model_pose))
    }

    /// The workpiece record for a project saved at `project_path`
    /// (`None`: no model loaded or its file cannot be read).
    pub fn workpiece_placement(&self, project_path: &Path) -> Option<WorkpiecePlacement> {
        let step = self.model_path()?;
        let step = step.canonicalize().unwrap_or(step);
        // As it was read, not as it is now: changed since then, the plan
        // is not for it.
        let read = self.document.as_ref().filter(|d| same_file(&d.source_path, &step)).and_then(|d| d.source_fingerprint.clone());
        let (step_blake3, step_size) = read.or_else(|| file_fingerprint(&step).ok())?;
        let dir = project_path.parent().map(|d| d.canonicalize().unwrap_or_else(|_| d.to_path_buf()));
        let xy = self.cam_engine.workpiece_xy;
        Some(WorkpiecePlacement {
            step_path_relative: dir.and_then(|d| relative_path(&step, &d)),
            step_path: step,
            pose: self.model_pose.to_cols_array(),
            offset_xy: [xy.x, xy.y],
            offset_z: self.cam_engine.workpiece_z,
            step_blake3,
            step_size,
        })
    }

    /// The project to save at `project_path`: CAM state, plan and workpiece.
    pub fn project_for_save(&self, project_path: &Path) -> CamProjectFile {
        let mut proj = self.cam.to_project(self.last_path.clone(), &self.scene);
        proj.cam_plan = Some(self.cam_engine.snapshot());
        proj.workpiece = self.workpiece_placement(project_path);
        proj.body_roles = self.body_role_records();
        proj.version = proj.version_for_roles();
        proj.clampings = self.clampings.clone();
        proj.active_clamping = self.active_clamping;
        proj
    }

    /// Start loading `project` (read from `project_path`). With a workpiece
    /// record the STEP file is found (stored path, path relative to the
    /// project, else picked by the user), checked against its fingerprint
    /// (asks when changed) and re-imported in the stored pose unless that
    /// exact model is already loaded. Without a record (version ≤ 2) or when
    /// no STEP file is found, the project is applied to the current scene.
    pub fn begin_project_load(
        &mut self,
        project_path: &Path,
        project: CamProjectFile,
        dialogs: &mut dyn FileDialogs,
    ) -> ProjectLoad {
        let Some(w) = project.workpiece.clone() else {
            return self.apply_loaded_project(project_path, project, None);
        };
        let relative = w
            .step_path_relative
            .as_ref()
            .and_then(|r| project_path.parent().map(|d| d.join(r)));
        let found = [Some(w.step_path.clone()), relative]
            .into_iter()
            .flatten()
            .find(|p| p.is_file())
            .or_else(|| dialogs.pick_step());
        let Some(step) = found else {
            let warn = t!("project.step_not_found", path = w.step_path.display());
            return self.apply_loaded_project(project_path, project, Some(warn));
        };
        match file_fingerprint(&step) {
            Ok((hash, size)) if hash == w.step_blake3 && size == w.step_size => {}
            Ok(_) => match dialogs.confirm(t!("project.step_changed_question")) {
                Answer::Yes => {}
                Answer::No => {
                    self.status = t!("project.load_aborted").into();
                    return ProjectLoad::Aborted;
                }
                Answer::Ask => {
                    self.question = Some(Question::StepChanged { project: Box::new(project), project_path: project_path.to_path_buf(), step });
                    return ProjectLoad::Asked;
                }
            },
            Err(err) => {
                self.status = t!("project.step_unreadable", err = err);
                return ProjectLoad::Aborted;
            }
        }
        self.load_project_with(project_path, project, step)
    }

    /// [`Self::begin_project_load`] with the STEP file found and accepted.
    pub(crate) fn load_project_with(&mut self, project_path: &Path, project: CamProjectFile, step: PathBuf) -> ProjectLoad {
        let Some(w) = project.workpiece.clone() else {
            return self.apply_loaded_project(project_path, project, None);
        };
        let pose = pose_of(&w);
        let as_saved = Some((w.step_blake3.clone(), w.step_size));
        if file_fingerprint(&step).ok() != as_saved {
            use crate::app::model_reload::{Changed, first_clamping};
            let (project, clampings) = first_clamping(project);
            return self.queue_changed(project_path, project, step, Changed { stock: None, part: None, reload: false, clampings });
        }
        let loaded = self.document.as_ref().is_some_and(|d| d.source_fingerprint == as_saved)
            && self.model_path().is_some_and(|p| same_file(&p, &step)) && same_pose(self.model_pose, pose);
        if loaded {
            self.put_model_at(&w);
            return self.apply_loaded_project(project_path, project, None);
        }
        self.pending_project = Some(PendingProject { project, project_path: project_path.to_path_buf(), changed: None });
        self.pending_reimport = Some((step, pose, t!("project.part_loaded").into()));
        self.status = t!("project.part_importing").into();
        ProjectLoad::Queued
    }

    /// After the queued STEP import: the part to its stored place, then the
    /// project. `None` when no project was waiting.
    pub fn finish_project_load(&mut self) -> Option<ProjectLoad> {
        let PendingProject { mut project, project_path, changed } = self.pending_project.take()?;
        if let Some(w) = &project.workpiece {
            self.put_model_at(w);
        }
        let Some(changed) = changed else { return Some(self.apply_loaded_project(&project_path, project, None)) };
        let placed = crate::cam::CamSession::union_cad_aabb(&self.scene, &self.scene.part_body_ids());
        let report = self.carry_plan(&mut project);
        let raw = self.stock_for_changed(&mut project, &changed, placed);
        let plate = project.machine.plate;
        let done = self.apply_loaded_project(&project_path, project, None);
        if done == ProjectLoad::Applied {
            self.finish_changed(report, changed, placed, raw, plate);
        }
        Some(done)
    }

    /// A project knows its tools by their numbers, and computing again takes
    /// them from the tool table: says which numbers of the plan stand for
    /// another tool there (or for none).
    fn other_tools(&self, of_project: &[crate::cam::tool::CuttingToolSpec]) -> Option<String> {
        let table = self.cam.tool_library.to_session_tools(self.cam.library_material);
        let same = |a: &crate::cam::tool::CuttingToolSpec, b: &crate::cam::tool::CuttingToolSpec| {
            let near = |a: f64, b: f64| (a - b).abs() < 1e-6;
            // (A centre drill of an earlier version has no pilot in the file.)
            if a.kind == crate::cam::tool::ToolKind::CenterDrill && b.kind == a.kind {
                return near(a.nominal_diameter(), b.nominal_diameter());
            }
            a.kind == b.kind && near(a.diameter, b.diameter) && near(a.corner_radius, b.corner_radius) && a.flutes == b.flutes && near(a.flute_length, b.flute_length)
                && near(a.tip_angle_deg.unwrap_or(0.0), b.tip_angle_deg.unwrap_or(0.0)) && near(a.tip_diameter, b.tip_diameter)
        };
        let used: std::collections::BTreeSet<_> = self.cam_engine.operations.iter().filter_map(|o| o.tool_id).collect();
        let other: Vec<String> = used
            .into_iter()
            .filter_map(|id| of_project.iter().find(|t| t.id == id))
            .filter(|t| t.kind != crate::cam::tool::ToolKind::PlasmaTorch && !table.iter().any(|l| l.id == t.id && same(l, t)))
            .map(|t| format!("T{} ({})", t.id.0, t.name))
            .collect();
        (!other.is_empty()).then(|| t!("project.other_tools", list = other.join(", ")))
    }

    /// Move the loaded model so its XY move since import is the stored one.
    fn put_model_at(&mut self, w: &WorkpiecePlacement) {
        let d = DVec2::new(w.offset_xy[0], w.offset_xy[1]) - self.cam_engine.workpiece_xy;
        if d.x.abs() > 1e-12 || d.y.abs() > 1e-12 {
            self.move_model_xy(d.x, d.y);
        }
        let dz = w.offset_z - self.cam_engine.workpiece_z;
        if dz.abs() > 1e-12 {
            self.move_model(glam::DVec3::Z * dz);
        }
    }

    /// Apply CAM state and plan of `project` to the current scene.
    /// The setup's safety, travel limits and raster stay as they are: the
    /// project's own copies of them are not taken over.
    fn apply_loaded_project(&mut self, project_path: &Path, project: CamProjectFile, warning: Option<String>) -> ProjectLoad {
        let setup = crate::app::setup_presets::SetupPreset::values(self);
        let switched = self.clamping_switch.take();
        let delete = std::mem::take(&mut self.clamping_delete);
        // A clamping switched to keeps the roles: they belong to the part.
        let before = if switched.is_none() { self.take_project_roles(&project) } else { Vec::new() };
        match self.cam.apply_project(&mut self.scene, &project) {
            Ok(()) => {
                // Its STEP file stays as it is.
                self.arrange.own = None;
                // A project file brings its clampings; a stored clamping
                // switched to keeps the list it was switched in.
                let switched_to = switched.as_ref().map(|(list, k)| list[*k].name.clone());
                (self.clampings, self.active_clamping) = match switched {
                    Some((list, k)) => (list, k),
                    None => {
                        let n = project.clampings.len();
                        (project.clampings.clone(), project.active_clamping.min(n.saturating_sub(1)))
                    }
                };
                let v = &project.view;
                // A clamping switched to has a stock of its own: its safe
                // height stands over that stock, not over the one before.
                let made_for = self.cam.clearance_z;
                let mut other_safety = setup.clearance_enabled != Some(v.clearance_enabled)
                    || setup.clearance_offset.is_some_and(|o| (o - v.clearance_offset.max(0.0)).abs() > 1e-9);
                let raster = (self.cam.heightfield_resolution, self.cam.occupancy_resolution, self.cam.octree_max_depth);
                setup.apply_values(self);
                // The setup's height may come from a lower stock: inside this
                // one it is no safe height (the rapids run at it, 2026-12-29).
                if self.cam.stock.as_ref().is_some_and(|b| self.cam.clearance_z <= b.aabb.max.z) {
                    self.cam.sync_clearance_from_stock();
                }
                other_safety |= switched_to.is_none() && (self.cam.clearance_z - made_for).abs() > 1e-9;
                // What the paths of the plan before were made from: not of
                // this plan (its operation ids are the same numbers, a
                // clamping switched to would lose every path to the
                // „inputs changed“ check, 2026-12-23).
                self.cam.path_inputs.clear();
                if switched_to.is_some() {
                    self.cam.sync_clearance_from_stock();
                    self.restore_kept_clamping();
                }
                self.cam.sync_work_envelope();
                if raster != (self.cam.heightfield_resolution, self.cam.occupancy_resolution, self.cam.octree_max_depth) {
                    self.cam.rebuild_heightfield(true);
                    if self.cam.show_remaining_mesh {
                        let _ = self.cam.push_remaining_mesh(&mut self.scene);
                    }
                }
                self.cam.sync_machine_visibility(&mut self.scene);
                // Rotary positions only for a part clamped in the chuck.
                self.cam_engine.machine_kinematics.part_off_axis = self.cam.rotary_mount.is_none();
                self.clamped_chuck_step = Some(self.cam.tool_library.machine.chuck_step.clone());
                self.history.clear();
                self.cam.parked.clear();
                match project.cam_plan {
                    Some(plan) => self.cam_engine.restore_from_snapshot(plan),
                    None => self.cam_engine.clear(),
                }
                self.refresh_earlier_clampings();
                self.cam.restore_path_data(&mut self.cam_engine, &mut self.scene);
                // The torch over this part (its thickness).
                if self.cam.is_plasma() {
                    if let Err(e) = crate::app::commands::ensure_torch(self) {
                        eprintln!("cam-develop: Plasmabrenner: {e}");
                    }
                }
                self.meshes_dirty = true;
                let stale: Vec<_> = if other_safety {
                    self.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).map(|o| o.id).collect()
                } else {
                    Vec::new()
                };
                let n = stale.iter().filter(|id| !self.cam.outdated_ops.contains(id)).count();
                self.cam.outdated_ops.extend(stale);
                self.status = match &switched_to {
                    Some(name) => t!("clamping.switched", name = name.clone()).into(),
                    None => t!("project.loaded", path = project_path.display()),
                };
                if delete && switched_to.is_some() {
                    self.drop_last_clamping();
                }
                if n > 0 {
                    self.status.push_str(&t!("project.setup_safety_kept", n = n));
                }
                if let Some(m) = self.follow_table() {
                    self.status.push_str(&format!(" · {m}"));
                }
                if let Some(m) = self.other_tools(&project.tools) {
                    self.status.push_str(&format!(" · {m}"));
                }
                self.cam.record_loaded_origins(&self.cam_engine, &self.scene);
                if let Some(open) = self.unclassified_notice() {
                    // In front: the end of a long message is cut off.
                    self.status = format!("{open} · {}", self.status);
                }
                if let Some(warn) = warning {
                    self.status.push_str(&format!(" — {warn}"));
                } else if project.workpiece.is_none() {
                    if let Some(hint) = &project.step_path {
                        self.status.push_str(&t!("project.step_hint", path = hint.display()));
                    }
                }
                ProjectLoad::Applied
            }
            Err(err) => {
                if let Some((list, _)) = switched {
                    self.clampings = list;
                }
                for (id, role) in before {
                    self.scene.set_body_role(id, role);
                }
                self.error = Some(err.to_string());
                self.show_error_modal = true;
                self.status = t!("project.load_failed", err = err);
                ProjectLoad::Aborted
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::part_pose::rotate_z_pose;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use glam::DVec3;

    /// Dialogs of a test: no file picked, a fixed answer, questions counted.
    struct Fake {
        answer: Answer,
        asked: usize,
        pick: Option<PathBuf>,
    }
    impl FileDialogs for Fake {
        fn pick_step(&mut self) -> Option<PathBuf> {
            self.pick.clone()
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
        fn confirm(&mut self, _q: &str) -> Answer {
            self.asked += 1;
            self.answer
        }
    }
    fn fake(answer: impl Into<Answer>) -> Fake {
        Fake { answer: answer.into(), asked: 0, pick: None }
    }

    fn fresh() -> AppState {
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        s
    }

    /// The import the application runs for a queued (re-)import.
    fn run_queued_import(s: &mut AppState) {
        let (path, pose, _) = s.pending_reimport.take().expect("queued import");
        let pose = (pose != DMat4::IDENTITY).then_some(pose);
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, pose).expect("import");
        s.last_path = Some(path);
        s.apply_import(doc, scene, pose);
    }

    fn open_step(path: &Path) -> AppState {
        let mut s = fresh();
        s.pending_reimport = Some((path.to_path_buf(), DMat4::IDENTITY, String::new()));
        run_queued_import(&mut s);
        s
    }

    fn model_bbox(s: &AppState) -> (DVec3, DVec3) {
        let bb = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).expect("model");
        (bb.min, bb.max)
    }

    fn close(a: DVec3, b: DVec3) -> bool {
        (a - b).length() < 1e-6
    }

    /// Turned (Z +90°), dragged, saved; the folder moved; loaded into a fresh
    /// app: part, features, work offsets and stock are where they were. A
    /// second load with that model loaded applies at once.
    #[test]
    fn pose_and_place_survive_save_and_load() {
        let tmp = tempfile::tempdir().unwrap();
        let a = tmp.path().join("a");
        std::fs::create_dir(&a).unwrap();
        let step = a.join("gallery.step");
        std::fs::copy(Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step"), &step).unwrap();

        let mut s = open_step(&step);
        let c = rotate_z_pose(&s, 1).unwrap();
        assert!(s.request_repose(c, |_| true));
        run_queued_import(&mut s);
        s.move_model_xy(37.5, -12.25);
        let before = model_bbox(&s);
        let feats: Vec<_> = s.cam_engine.features.iter().map(|f| (f.id, f.position)).collect();
        assert!(!feats.is_empty());
        let wcs = s.cam.wcs_origin;
        let proj = s.project_for_save(&a.join("p.camproj"));
        let w = proj.workpiece.clone().expect("workpiece record");
        assert_eq!(w.step_path_relative.as_deref(), Some(Path::new("gallery.step")));
        assert!(!same_pose(pose_of(&w), DMat4::IDENTITY));
        crate::cam::save_cam_project(&a.join("p.camproj"), &proj).unwrap();

        // The folder moves: the stored absolute path is gone, the relative one holds.
        let b = tmp.path().join("b");
        std::fs::rename(&a, &b).unwrap();
        let pp = b.join("p.camproj");
        let loaded = crate::cam::load_cam_project(&pp).unwrap();
        // One body, the finished part: the released program reads it too.
        assert_eq!(loaded.version, 3);

        let mut t = fresh();
        let mut d = fake(true);
        assert_eq!(t.begin_project_load(&pp, loaded.clone(), &mut d), ProjectLoad::Queued);
        assert_eq!(d.asked, 0, "unchanged STEP file: no question");
        run_queued_import(&mut t);
        assert_eq!(t.finish_project_load(), Some(ProjectLoad::Applied));
        let after = model_bbox(&t);
        assert!(close(before.0, after.0) && close(before.1, after.1), "{before:?} vs {after:?}");
        for (id, p) in &feats {
            let q = t.cam_engine.feature(*id).expect("feature").position;
            assert!(close(*p, q), "feature {id:?}: {p:?} vs {q:?}");
        }
        assert!(close(wcs, t.cam.wcs_origin));
        assert!(t.status.starts_with("CAM-Projekt geladen"), "{}", t.status);

        // Same model in the same pose already loaded: applied at once.
        assert_eq!(t.begin_project_load(&pp, loaded, &mut d), ProjectLoad::Applied);
        assert!(t.pending_reimport.is_none());
        let again = model_bbox(&t);
        assert!(close(before.0, again.0) && close(before.1, again.1));
    }

    /// A part of an assembly (tasche.step: frame + insert) dragged on
    /// the table moves the whole workpiece (accepted 2026-12-04): both parts,
    /// features and WCS by the same amount, one stored offset; after save and
    /// load both parts and the features are where they were.
    #[test]
    fn dragging_one_part_moves_the_workpiece_and_survives_load() {
        let tmp = tempfile::tempdir().unwrap();
        let step = tmp.path().join("tasche.step");
        std::fs::copy(Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/tasche.step"), &step).unwrap();
        let mut s = open_step(&step);
        // The solids (frame, insert) under the assembly root.
        let parts = |s: &AppState| -> Vec<_> {
            s.model_object_ids().into_iter().filter(|&id| s.scene.get(id).is_some_and(|o| o.parent.is_some())).collect()
        };
        let ids = parts(&s);
        assert!(ids.len() >= 2, "two parts under the root: {ids:?}");
        let bb = |s: &AppState, id| crate::cam::CamSession::union_cad_aabb(&s.scene, &[id]).expect("part box");
        let before: Vec<_> = ids.iter().map(|&id| bb(&s, id)).collect();
        let xy0 = s.cam_engine.workpiece_xy;
        let wcs0 = s.cam.wcs_origin;
        // Drag the second part as the viewport does, then the application's
        // follow-up (WCS origin, stock).
        let d = DVec3::new(11.5, -7.25, 0.0);
        crate::viewport::viewport::translate_object_xy(&mut s.scene, &mut s.cam_engine, &mut s.viewport, ids[1], d.x, d.y);
        let m = s.viewport.pending_move_delta_xy;
        s.cam.translate_wcs_origin_xy(m.x, m.y);
        s.cam.translate_stock_xy(&mut s.scene, m.x, m.y);
        s.viewport.pending_move_delta_xy = glam::DVec2::ZERO;
        for (i, &id) in ids.iter().enumerate() {
            let b = bb(&s, id);
            assert!(close(b.min, before[i].min + d) && close(b.max, before[i].max + d), "part {i}: {b:?} vs {:?}", before[i]);
        }
        assert!((s.cam_engine.workpiece_xy - xy0 - glam::DVec2::new(d.x, d.y)).length() < 1e-9);
        assert!(close(s.cam.wcs_origin, wcs0 + d));

        let after: Vec<_> = ids.iter().map(|&id| bb(&s, id)).collect();
        let feats: Vec<_> = s.cam_engine.features.iter().map(|f| (f.id, f.position)).collect();
        let pp = tmp.path().join("p.camproj");
        crate::cam::save_cam_project(&pp, &s.project_for_save(&pp)).unwrap();
        let loaded = crate::cam::load_cam_project(&pp).unwrap();
        let mut t = fresh();
        let mut dl = fake(true);
        assert_eq!(t.begin_project_load(&pp, loaded, &mut dl), ProjectLoad::Queued);
        run_queued_import(&mut t);
        assert_eq!(t.finish_project_load(), Some(ProjectLoad::Applied));
        let tids = parts(&t);
        assert_eq!(tids.len(), ids.len());
        for (i, &id) in tids.iter().enumerate() {
            let b = bb(&t, id);
            assert!(close(b.min, after[i].min) && close(b.max, after[i].max), "loaded part {i}: {b:?} vs {:?}", after[i]);
        }
        for (id, p) in &feats {
            let q = t.cam_engine.feature(*id).expect("feature").position;
            assert!(close(*p, q), "feature {id:?}: {p:?} vs {q:?}");
        }
    }

    /// A pocket path restored from a project has no release yet (it lives
    /// with the computed path): the export says to recompute the paths
    /// (2026-12-05).
    #[test]
    fn loaded_pocket_path_says_recompute() {
        let tmp = tempfile::tempdir().unwrap();
        let step = tmp.path().join("gallery.step");
        std::fs::copy(Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step"), &step).unwrap();
        let mut s = open_step(&step);
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        for cmd in ["plan.auto", "plan.toolpaths"] {
            let mut d = fake(true);
            let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
            crate::app::commands::run(cmd, &mut s, &mut ctx);
        }
        let pocket = s
            .cam_engine
            .operations
            .iter()
            .find(|o| o.kind == crate::cam::operations::OperationKind::PocketMilling && o.toolpath_id.is_some())
            .expect("pocket with a path")
            .clone();
        let pp = tmp.path().join("p.camproj");
        crate::cam::save_cam_project(&pp, &s.project_for_save(&pp)).unwrap();
        let loaded = crate::cam::load_cam_project(&pp).unwrap();
        let mut t = fresh();
        t.cam.clearance_z = loaded.view.clearance_z + 10.0;
        let mut d = fake(true);
        assert_eq!(t.begin_project_load(&pp, loaded.clone(), &mut d), ProjectLoad::Queued);
        run_queued_import(&mut t);
        assert_eq!(t.finish_project_load(), Some(ProjectLoad::Applied));
        // The setup's clearance stays; the paths made for the other are outdated.
        assert!((t.cam.clearance_z - loaded.view.clearance_z - 10.0).abs() < 1e-9);
        assert!(t.cam.outdated_ops.contains(&pocket.id) && t.status.contains("veraltet"), "{}", t.status);
        let op = t.cam_engine.operation(pocket.id).expect("pocket op restored");
        let tid = op.toolpath_id.expect("path restored");
        let err = t.cam.assert_pocket_export_allowed(tid, Some(&t.cam_engine)).expect_err("no release after load");
        assert!(err.contains("Bahnen neu berechnen"), "{err}");
        // Its features are known from here on: a change is found.
        assert!(t.cam.assert_path_features(&t.cam_engine, tid).is_ok());
        t.cam_engine.feature_mut(op.feature_id).unwrap().dimensions.depth += 0.001;
        assert!(t.cam.assert_path_features(&t.cam_engine, tid).is_err());
        assert!(t.check_path_inputs() > 0 && t.cam.toolpaths.is_empty(), "{}", t.status);
    }

    /// Version 2 (no workpiece record): applied to the scene as before.
    /// Missing STEP file and nothing picked: loaded without the part, warned.
    /// Changed STEP file: asks; „no“ changes nothing, „yes“ re-imports.
    #[test]
    fn old_projects_missing_and_changed_step_files() {
        let tmp = tempfile::tempdir().unwrap();
        let step = tmp.path().join("box.step");
        std::fs::copy(Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/box.step"), &step).unwrap();
        let s = open_step(&step);
        let pp = tmp.path().join("p.camproj");
        let proj = s.project_for_save(&pp);

        let mut v2 = proj.clone();
        v2.version = 2;
        v2.workpiece = None;
        let mut t = fresh();
        assert_eq!(t.begin_project_load(&pp, v2, &mut fake(true)), ProjectLoad::Applied);
        assert!(t.pending_reimport.is_none() && t.status.contains("STEP-Hinweis"), "{}", t.status);

        let mut gone = proj.clone();
        let w = gone.workpiece.as_mut().unwrap();
        w.step_path = tmp.path().join("weg.step");
        w.step_path_relative = None;
        let mut t = fresh();
        assert_eq!(t.begin_project_load(&pp, gone, &mut fake(true)), ProjectLoad::Applied);
        assert!(t.pending_reimport.is_none() && t.status.contains("nicht gefunden"), "{}", t.status);

        let mut changed = proj.clone();
        changed.workpiece.as_mut().unwrap().step_blake3 = "0".repeat(64);
        let mut t = fresh();
        let mut no = fake(false);
        assert_eq!(t.begin_project_load(&pp, changed.clone(), &mut no), ProjectLoad::Aborted);
        assert_eq!(no.asked, 1);
        assert!(t.pending_reimport.is_none() && t.pending_project.is_none());
        assert_eq!(t.status, "Projekt laden abgebrochen");
        let mut yes = fake(true);
        assert_eq!(t.begin_project_load(&pp, changed, &mut yes), ProjectLoad::Queued);
        assert_eq!(yes.asked, 1);
    }

    /// The program itself asks in its window (2026-12-24, before a native
    /// box that Linux did not show): nothing happens until the answer.
    #[test]
    fn a_changed_step_file_is_asked_in_the_window() {
        let tmp = tempfile::tempdir().unwrap();
        let pp = tmp.path().join("p.camproj");
        let s = open_step(&Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/box.step"));
        let mut changed = s.project_for_save(&pp);
        changed.workpiece.as_mut().unwrap().step_blake3 = "0".repeat(64);
        for yes in [false, true] {
            let mut t = fresh();
            assert_eq!(t.begin_project_load(&pp, changed.clone(), &mut crate::app::commands::NativeDialogs), ProjectLoad::Asked);
            assert!(t.question.is_some() && t.pending_reimport.is_none() && t.pending_project.is_none());
            t.answer_question(yes);
            assert!(t.question.is_none());
            assert_eq!((t.pending_reimport.is_some(), t.pending_project.is_some()), (yes, yes), "{}", t.status);
            if !yes {
                assert_eq!(t.status, "Projekt laden abgebrochen");
            }
        }
    }

    /// The setup as it stands wins over the project's copies of safety,
    /// travel limits and raster; nothing is outdated without paths.
    #[test]
    fn a_loaded_project_keeps_the_setup() {
        let tmp = tempfile::tempdir().unwrap();
        let step = tmp.path().join("box.step");
        std::fs::copy(Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/box.step"), &step).unwrap();
        let s = open_step(&step);
        let pp = tmp.path().join("p.camproj");
        let mut proj = s.project_for_save(&pp);
        proj.view.clearance_enabled = false;
        proj.view.clearance_z = 12.0;
        proj.view.clearance_offset = 1.0;
        proj.view.work_envelope_enabled = false;
        proj.view.heightfield_resolution = 32;
        let mut t = fresh();
        t.cam.clearance_enabled = true;
        t.cam.clearance_z = 75.0;
        t.cam.clearance_offset = 5.0;
        t.cam.work_envelope_enabled = true;
        t.cam.heightfield_resolution = 64;
        let _ = t.begin_project_load(&pp, proj, &mut fake(true));
        run_queued_import(&mut t);
        assert_eq!(t.finish_project_load(), Some(ProjectLoad::Applied));
        assert!(t.cam.clearance_enabled && t.cam.work_envelope_enabled);
        assert_eq!((t.cam.clearance_z, t.cam.clearance_offset, t.cam.heightfield_resolution), (75.0, 5.0, 64));
        assert!(!t.status.contains("veraltet"), "{}", t.status);
    }

    #[test]
    fn relative_paths() {
        assert_eq!(relative_path(Path::new("/a/b/c.step"), Path::new("/a/b")), Some(PathBuf::from("c.step")));
        assert_eq!(relative_path(Path::new("/a/x/c.step"), Path::new("/a/b")), Some(PathBuf::from("../x/c.step")));
    }

    /// 2027-01-01: a tool number that means another tool in the table than in
    /// the project is said.
    #[test]
    fn another_tool_under_the_same_number_is_said() {
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        let of_project = s.cam.tool_library.to_session_tools(s.cam.library_material);
        let mut op = crate::cam::operations::defaults_for_kind(crate::scene::object_id::OperationId(7), crate::scene::object_id::FeatureId(1), crate::cam::OperationKind::PocketMilling);
        op.tool_id = Some(crate::scene::object_id::ToolId(3));
        s.cam_engine.operations.push(op);
        assert_eq!(s.other_tools(&of_project), None);
        s.cam.tool_library.copy_to_own(5).unwrap();
        assert!(s.other_tools(&of_project).unwrap().contains("T3"));
    }
}

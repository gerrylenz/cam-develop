//! Removed paths kept for undo / redo (2026-12-21, step 2).
//!
//! A path gets its [`PathOrigin`] when it is made: the fingerprint of its
//! inputs, of everything around the plan it was made with and of the
//! features. Whoever removes it, it is moved here with that origin and
//! comes back only for the same operation with the same origin
//! ([`ParkedPaths::take`]). A path without one (imported, moved by hand) is
//! never kept. A path that stood in the plan as good while something beside
//! it changed (jaws added) is good there too
//! ([`CamSession::confirm_origins`]). At most [`PARKED_MAX_BYTES`]; the oldest leaves first.

use super::*;
use crate::cam::feasibility::FeasibilityStatus;
use crate::cam::feature::CamFeature;
use crate::cam::material_side::GeometryEpoch;
use crate::scene::object_id::FeatureId;
use std::sync::Arc;

/// Memory of all kept paths together.
pub const PARKED_MAX_BYTES: usize = 500 * 1024 * 1024;

/// A feature as a path was made from it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FeatureKey {
    content: GeometryEpoch,
    enabled: bool,
}

impl FeatureKey {
    pub fn of(f: &CamFeature) -> Self {
        Self { content: GeometryEpoch::of_feature(f), enabled: f.enabled }
    }

    /// A path made from `self` is still good with the feature as `now`: the
    /// content is the same. Excluded since then it keeps its path until the
    /// next plan; one the path knew nothing of (excluded then) is new to it.
    pub fn fits(&self, now: &Self) -> bool {
        self.content == now.content && (self.enabled || !now.enabled)
    }
}

pub type FeatureKeys = Arc<HashMap<FeatureId, FeatureKey>>;

/// What the generation wrote into the operation of a path.
#[derive(Debug, Clone)]
pub struct PathResults {
    pub feasibility: FeasibilityStatus,
    pub feasibility_before_paths: Option<FeasibilityStatus>,
    pub notes: Vec<String>,
}

/// All a path depends on at one time.
#[derive(Debug, Clone, PartialEq)]
struct Fit {
    /// [`CamSession::path_input_fingerprints`].
    inputs: u64,
    /// [`CamSession::path_environment`].
    env: u64,
    features: FeatureKeys,
}

/// What the generation of a path left beside it: with it the path is taken
/// over as if it had just been made (all checks run on it again).
#[derive(Debug, Clone)]
pub struct Made {
    /// The generator's own notes (they move from the path to the operation).
    pub notes: Vec<String>,
    /// A 3D finishing over the part's triangles instead of its B-Rep.
    pub over_triangles: bool,
    /// The planning field after a pocket of the regional engine.
    pub pocket_rest: Option<HeightField>,
}

/// A path another pass may take over ([`CamSession::paths_to_take_over`]).
pub struct TakenOver {
    pub path: Toolpath,
    pub made: Arc<Made>,
    pub diagnosis: Option<crate::cam::pocket_strategy::PocketGuiDiagnosis>,
}

/// What a path was made from, and what was found out about it.
#[derive(Debug, Clone)]
pub struct PathOrigin {
    pub op: OperationId,
    /// Where it was good: as made, then as it stood in the plan.
    fits: Vec<Fit>,
    pub results: PathResults,
    diagnosis: Option<crate::cam::pocket_strategy::PocketGuiDiagnosis>,
    /// Pocket release as made: another stock clears it before the path goes.
    export_ok: Option<bool>,
    report: Option<crate::cam::engagement_angle::EngagementReport>,
    /// `None`: not known (loaded, or changed after it was made).
    made: Option<Arc<Made>>,
}

/// A path out of the session with all that belongs to it.
#[derive(Debug, Clone)]
pub struct ParkedPath {
    pub origin: PathOrigin,
    /// `None`: „nothing to cut“ — the result is a note, not a path.
    pub path: Option<Toolpath>,
    frame: Option<CutFrame>,
    tool_radius: Option<f64>,
    flute_length: Option<f64>,
    profile: Option<RemovalProfile>,
}

impl ParkedPath {
    fn bytes(&self) -> usize {
        let points = self.path.as_ref().map_or(0, |p| {
            p.points.capacity() * std::mem::size_of::<crate::cam::toolpath::ToolpathPoint>()
        });
        points + std::mem::size_of::<Self>() + self.origin.results.notes.iter().map(String::len).sum::<usize>()
    }
}

/// Oldest first.
#[derive(Debug, Default)]
pub struct ParkedPaths {
    list: Vec<ParkedPath>,
}

/// The features both know are the same for a path made from
/// `a` (as undo asks of the paths it keeps).
pub fn features_fit(a: &FeatureKeys, b: &FeatureKeys) -> bool {
    a.iter().all(|(id, k)| b.get(id).is_none_or(|now| k.fits(now)))
}

impl ParkedPaths {
    pub fn clear(&mut self) {
        self.list.clear();
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.list.iter().filter(|p| p.path.is_some()).count()
    }

    pub fn bytes(&self) -> usize {
        self.list.iter().map(ParkedPath::bytes).sum()
    }

    fn put(&mut self, p: ParkedPath) {
        self.forget_same(&p.origin);
        self.list.push(p);
        self.limit(PARKED_MAX_BYTES);
    }

    fn forget_same(&mut self, o: &PathOrigin) {
        self.list.retain(|q| {
            let q = &q.origin;
            q.op != o.op || !o.fits.iter().any(|f| q.fits.contains(f))
        });
    }

    /// The oldest leave until the rest takes at most `max` bytes.
    pub(crate) fn limit(&mut self, max: usize) {
        let mut sum = self.bytes();
        let n = self
            .list
            .iter()
            .take_while(|p| {
                let over = sum > max;
                if over {
                    sum -= p.bytes();
                }
                over
            })
            .count();
        self.list.drain(..n);
    }

    /// The path of `op` made from exactly these inputs, the latest one.
    pub fn take(&mut self, op: OperationId, inputs: u64, env: u64, features: &FeatureKeys) -> Option<ParkedPath> {
        let i = self.list.iter().rposition(|p| {
            let o = &p.origin;
            o.op == op && o.fits.iter().any(|f| (f.inputs, f.env) == (inputs, env) && features_fit(&f.features, features))
        })?;
        // Without a path nothing will put it back here: it stays.
        Some(if self.list[i].path.is_none() { self.list[i].clone() } else { self.list.remove(i) })
    }
}

/// The features as they are, each by its content hash.
pub fn feature_keys(engine: &CamEngine) -> FeatureKeys {
    Arc::new(engine.features.iter().map(|f| (f.id, FeatureKey::of(f))).collect())
}

impl CamSession {
    /// A feature the paths were made from is another one now. Features added
    /// since then changed nothing about them.
    pub fn path_features_changed(&self, engine: &CamEngine) -> bool {
        self.path_features.as_ref().is_some_and(|made| !features_fit(made, &feature_keys(engine)))
    }

    /// Before an export: the path of an operation is released only when the
    /// features it was made from are known and still the same.
    pub fn assert_path_features(&self, engine: &CamEngine, path: ToolpathId) -> Result<(), String> {
        let Some(op) = engine.operations.iter().find(|o| o.toolpath_id == Some(path)) else {
            return Ok(());
        };
        let known = self.path_features.as_ref().is_some_and(|made| made.contains_key(&op.feature_id));
        if !known || engine.feature(op.feature_id).is_none() || self.path_features_changed(engine) {
            return Err(t!("session.path_features_changed", name = op.name.clone()));
        }
        Ok(())
    }

    /// Fingerprint of what a path is made with beside the plan (which
    /// [`Self::path_input_fingerprints`] covers): the whole stock, plate,
    /// zero, axes and chuck, spindle and holder, process, safety distances,
    /// material, the parts and the fixtures where they stand.
    pub fn path_environment(&self, engine: &CamEngine, scene: &Scene) -> u64 {
        use std::hash::{Hash, Hasher};
        fn json<T: serde::Serialize>(v: &T) -> String {
            serde_json::to_value(v).map(|v| v.to_string()).unwrap_or_default()
        }
        let m = &self.tool_library.machine;
        let mut h = std::collections::hash_map::DefaultHasher::new();
        for part in [
            json(&self.stock),
            json(&self.plate),
            json(&self.rotary_mount),
            json(&m.kinematics),
            json(&engine.machine_kinematics),
            json(&(&m.spindle_mount, m.spindle_housing_d, m.spindle_nose_len, m.spindle_housing_len)),
            json(&self.tool_library.default_holder),
            json(&(&m.process, &m.plasma)),
            json(&(self.clearance_enabled, self.clearance_z, self.clearance_offset, self.entry_outside_clearance)),
            json(&(self.heightfield_resolution, self.occupancy_resolution, self.octree_max_depth)),
        ] {
            part.hash(&mut h);
        }
        format!(
            "{:?}",
            (
                self.wcs_origin,
                self.wcs_place_offset,
                self.library_material,
                self.chuck_jaw_r,
                self.table_top(),
                engine.workpiece_xy,
                engine.workpiece_z,
            )
        )
        .hash(&mut h);
        let place = |id: CadObjectId, h: &mut std::collections::hash_map::DefaultHasher| {
            scene.world_matrix(id).map(|w| w.to_cols_array().map(f64::to_bits)).hash(h);
            let bb = scene.get(id).and_then(|o| o.bounding_box);
            bb.map(|b| [b.min.to_array(), b.max.to_array()].map(|a| a.map(f64::to_bits))).hash(h);
        };
        let mut parts: Vec<_> = scene.objects.iter().filter_map(|o| Some((o.cad_body_id?.0, o.id))).collect();
        parts.sort_unstable_by_key(|(b, o)| (*b, o.0));
        for (body, id) in parts {
            body.hash(&mut h);
            scene.get(id).and_then(|o| o.body_role()).hash(&mut h);
            place(id, &mut h);
        }
        for id in &self.fixture_objects {
            place(*id, &mut h);
        }
        h.finish()
    }

    /// The paths of the plan as it stands were made in `env`: each gets its
    /// origin; one kept from before with the same origin is not needed.
    pub(super) fn record_origins(&mut self, engine: &CamEngine, env: u64) {
        let fps = self.path_input_fingerprints(engine);
        let features = feature_keys(engine);
        self.path_features = Some(Arc::clone(&features));
        self.path_origins.clear();
        for op in &engine.operations {
            let Some(inputs) = fps.get(&op.id).copied() else { continue };
            let tid = op.toolpath_id.filter(|t| self.toolpaths.contains_key(t));
            if tid.is_none() && nothing_to_cut_note(op).is_none() {
                continue;
            }
            let origin = PathOrigin {
                op: op.id,
                fits: vec![Fit { inputs, env, features: Arc::clone(&features) }],
                results: PathResults {
                    feasibility: op.feasibility,
                    feasibility_before_paths: op.feasibility_before_paths,
                    notes: op.strategy_notes.clone(),
                },
                diagnosis: self.pocket_diagnoses.get(&op.id).cloned(),
                export_ok: tid.and_then(|t| self.pocket_export_ok.get(&t).copied()),
                report: self.engagement_reports.get(&op.id).cloned(),
                made: tid.and_then(|t| self.path_made.get(&t).cloned()),
            };
            match tid {
                Some(t) => {
                    self.parked.forget_same(&origin);
                    self.path_origins.insert(t, origin);
                }
                None => self.parked.put(ParkedPath {
                    origin,
                    path: None,
                    frame: None,
                    tool_radius: None,
                    flute_length: None,
                    profile: None,
                }),
            }
        }
    }

    /// The paths that were made from exactly what is there now (`env`: the
    /// environment now), of every operation but `target`: those in the plan
    /// and those kept from before. Anything not known for sure is left out
    /// and made again.
    pub(super) fn paths_to_take_over(&self, engine: &CamEngine, env: u64, target: OperationId) -> HashMap<OperationId, TakenOver> {
        let fps = self.path_input_fingerprints(engine);
        let features = feature_keys(engine);
        let good = |o: &PathOrigin| {
            fps.get(&o.op).is_some_and(|i| o.fits.iter().any(|f| (f.inputs, f.env) == (*i, env) && features_fit(&f.features, &features)))
        };
        let mut out = HashMap::new();
        for op in engine.operations.iter().filter(|o| o.enabled && o.id != target) {
            let here = op.toolpath_id.and_then(|t| Some((self.path_origins.get(&t)?, self.toolpaths.get(&t)?)));
            let kept = || self.parked.list.iter().rev().filter_map(|p| Some((&p.origin, p.path.as_ref()?)));
            let Some((origin, path)) = here.into_iter().chain(kept()).find(|(o, _)| o.op == op.id && o.made.is_some() && good(o)) else { continue };
            let Some(made) = origin.made.clone() else { continue };
            let mut path = path.clone();
            path.notes = made.notes.clone();
            out.insert(op.id, TakenOver { path, made, diagnosis: origin.diagnosis.clone() });
        }
        out
    }

    /// Before an action: the paths that are good in the plan as it stands
    /// come back to it, whatever was added beside them since they were made.
    pub fn confirm_origins(&mut self, engine: &CamEngine, scene: &Scene) {
        if self.path_origins.is_empty() {
            return;
        }
        let fps = self.path_input_fingerprints(engine);
        let env = self.path_environment(engine, scene);
        let features = feature_keys(engine);
        let confirm = |o: &mut PathOrigin| {
            let Some(inputs) = fps.get(&o.op).copied().filter(|i| o.fits.iter().any(|f| f.inputs == *i)) else { return };
            let now = Fit { inputs, env, features: Arc::clone(&features) };
            if !o.fits.contains(&now) {
                o.fits.push(now);
            }
        };
        for op in engine.operations.iter().filter(|o| !self.outdated_ops.contains(&o.id)) {
            match op.toolpath_id {
                Some(t) => {
                    if let Some(o) = self.path_origins.get_mut(&t).filter(|o| o.op == op.id) {
                        confirm(o);
                    }
                }
                None if nothing_to_cut_note(op).is_some() => {
                    let kept = self.parked.list.iter_mut().filter(|p| p.path.is_none() && p.origin.op == op.id);
                    kept.for_each(|p| confirm(&mut p.origin));
                }
                None => {}
            }
        }
    }

    /// A project was loaded: its paths that are not outdated count as made
    /// from what is there now.
    pub fn record_loaded_origins(&mut self, engine: &CamEngine, scene: &Scene) {
        let env = self.path_environment(engine, scene);
        self.path_made.clear();
        self.record_origins(engine, env);
        let outdated = &self.outdated_ops;
        self.path_origins.retain(|_, o| !outdated.contains(&o.op));
    }

    /// A project (or a stored setup) was loaded: machining order, tool axis,
    /// radius, flute length and cutter shape of its paths, as the generation
    /// set them. The file holds only the paths, in no order; without this the
    /// material simulation took a flat 5 mm radius cutter along +Z and only
    /// the active path, and no further setup could be made (2026-12-24).
    pub fn restore_path_data(&mut self, engine: &mut CamEngine, scene: &mut Scene) {
        // The generation may refuse an operation after its path was made; a
        // path that is there is described all the same.
        let judged: Vec<_> = engine.operations.iter().map(|o| o.feasibility).collect();
        for op in engine.operations.iter_mut().filter(|o| o.toolpath_id.is_some()) {
            op.feasibility = FeasibilityStatus::Unknown;
        }
        let tools: Vec<_> = self.tools.values().cloned().collect();
        let jobs = engine.toolpath_jobs(&tools, self.stock.as_ref());
        for (op, was) in engine.operations.iter_mut().zip(judged) {
            op.feasibility = was;
        }
        let mut order = Vec::new();
        for job in jobs {
            let Some(tid) = engine.operation(job.operation_id).and_then(|o| o.toolpath_id) else { continue };
            if !self.toolpaths.contains_key(&tid) || order.contains(&tid) {
                continue;
            }
            let radius = crate::cam::thread::removal_radius(&job).unwrap_or(job.tool.diameter * 0.5);
            self.toolpath_frames.insert(tid, crate::cam::toolpath_gen::cut_frame_for_job(&job));
            self.toolpath_tool_radius.insert(tid, radius);
            self.toolpath_flute_length.insert(tid, job.tool.flute_length.max(0.0));
            self.toolpath_removal_profile.insert(tid, RemovalProfile::from_tool(&job.tool));
            order.push(tid);
        }
        if order.is_empty() {
            return;
        }
        self.toolpath_playback_order = order;
        self.paths_changed(scene);
    }

    /// Takes the path out of every map, into [`Self::parked`] when it has an
    /// origin. The views are not rebuilt.
    pub(super) fn take_out(&mut self, scene: &mut Scene, tid: ToolpathId) {
        if let Some(oid) = self.toolpath_objects.remove(&tid) {
            let _ = scene.remove(oid);
        }
        let path = self.toolpaths.remove(&tid);
        let frame = self.toolpath_frames.remove(&tid);
        let tool_radius = self.toolpath_tool_radius.remove(&tid);
        let flute_length = self.toolpath_flute_length.remove(&tid);
        let profile = self.toolpath_removal_profile.remove(&tid);
        self.pocket_export_ok.remove(&tid);
        self.toolpath_playback_order.retain(|t| *t != tid);
        self.path_made.remove(&tid);
        let origin = self.path_origins.remove(&tid);
        if let (Some(origin), Some(path), false) = (origin, path, self.making_paths) {
            self.parked.put(ParkedPath { origin, path: Some(path), frame, tool_radius, flute_length, profile });
        }
    }

    /// Undo / redo: these paths leave; [`Self::unpark_toolpaths`] follows and
    /// rebuilds the views.
    pub fn park_toolpaths(&mut self, scene: &mut Scene, gone: &[ToolpathId]) {
        for tid in gone {
            self.take_out(scene, *tid);
        }
    }

    /// Undo / redo: the paths `back` come in; the views and the rest material
    /// are rebuilt once. Playback follows `order`.
    pub fn unpark_toolpaths(&mut self, scene: &mut Scene, back: Vec<ParkedPath>, order: &[ToolpathId]) {
        for p in back {
            let op = p.origin.op;
            match p.origin.diagnosis.clone() {
                Some(d) => self.pocket_diagnoses.insert(op, d),
                None => self.pocket_diagnoses.remove(&op),
            };
            match p.origin.report.clone() {
                Some(r) => self.engagement_reports.insert(op, r),
                None => self.engagement_reports.remove(&op),
            };
            let Some(path) = p.path else { continue };
            let tid = path.id;
            let oid = Self::alloc_scene_id(scene);
            let object = SceneObject::new(oid, path.name.clone(), ObjectKind::Toolpath)
                .with_toolpath(tid)
                .with_bounds(path.aabb());
            // (The id is free: it cannot be refused.)
            if scene.add(object).is_ok() {
                self.toolpath_objects.insert(tid, oid);
            }
            self.toolpaths.insert(tid, path);
            let export_ok = p.origin.export_ok;
            self.path_origins.insert(tid, p.origin);
            fn set<T>(map: &mut HashMap<ToolpathId, T>, tid: ToolpathId, v: Option<T>) {
                if let Some(v) = v {
                    map.insert(tid, v);
                }
            }
            set(&mut self.toolpath_frames, tid, p.frame);
            set(&mut self.toolpath_tool_radius, tid, p.tool_radius);
            set(&mut self.toolpath_flute_length, tid, p.flute_length);
            set(&mut self.toolpath_removal_profile, tid, p.profile);
            set(&mut self.pocket_export_ok, tid, export_ok);
        }
        // Paths of no operation (imported) stay behind those of the plan.
        let others: Vec<_> = self.toolpath_playback_order.iter().copied().filter(|t| !order.contains(t)).collect();
        self.toolpath_playback_order = order.iter().copied().filter(|t| self.toolpaths.contains_key(t)).chain(others).collect();
        if self.active_toolpath.is_none_or(|t| !self.toolpaths.contains_key(&t)) {
            self.active_toolpath = self.toolpath_playback_order.last().copied();
            self.playback.reset();
        }
        // Checked with other paths before them.
        self.clear_collision_diagnostic();
        self.last_rest_preflight = None;
        self.paths_changed(scene);
    }

    /// What is kept beside the path itself (tests).
    #[cfg(test)]
    pub(crate) fn path_side_data(&self, tid: ToolpathId) -> String {
        format!(
            "{:?}",
            (
                self.toolpath_frames.get(&tid),
                self.toolpath_tool_radius.get(&tid),
                self.toolpath_flute_length.get(&tid),
                self.toolpath_removal_profile.get(&tid),
                self.pocket_export_ok.get(&tid),
            )
        )
    }

    /// The material views after paths came or left.
    pub(super) fn paths_changed(&mut self, scene: &mut Scene) {
        self.heightfield_path_cached = None;
        self.safety_overlay.clear();
        self.follow_playback(true);
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
    }
}

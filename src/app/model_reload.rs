//! „Modell neu laden“: the STEP file was changed in the CAD, the plan goes on
//! with the new part. Every feature of the plan is looked for among those
//! recognised on the new part (kind, direction, place, size — the face
//! numbers of the two files have nothing to do with each other); its
//! operations go with it. What is not found goes with its operations and is
//! named. No path is kept: they were made for, and checked against, the
//! part before.

use crate::app::project_io::{PendingProject, ProjectLoad};
use crate::app::state::{AppState, Question, StockOrigin};
use crate::cam::engine::CamEngineSnapshot;
use crate::cam::feature::{CamFeature, DimensionOrigin, FeatureDimensions, FeatureKind};
use crate::cam::feature_recognition::edge_chain;
use crate::cam::stock::{StockBox, StockShape};
use crate::cam::project::{CamProjectFile, file_fingerprint};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::FeatureId;
use glam::{DMat4, DVec2, DVec3};
use std::collections::{HashMap, HashSet};

/// Sizes and places this close are the same [mm].
const SAME_MM: f64 = 0.01;
/// Outlines are polylines: arcs may be divided otherwise [mm].
const OUTLINE_MM: f64 = 0.05;
/// Share of the common outline box two features at the same place cover.
const SAME_PLACE: f64 = 0.3;
/// Names listed per heading in the report.
const NAMES: usize = 12;

/// How the project waiting for its import goes onto a changed part.
#[derive(Debug, Clone)]
pub struct Changed {
    /// The stock is made again this way when the part's size changed
    /// (`None`: not known, the stock stays).
    pub stock: Option<StockOrigin>,
    /// Box of the part in the plan (`None`: not known).
    pub part: Option<Aabb>,
    /// Asked for with „Modell neu laden“ (else: a project with another file).
    pub reload: bool,
    /// Later clampings left out.
    pub clampings: usize,
}

/// What became of the features of the plan.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Report {
    /// Operations that stay.
    pub kept: usize,
    /// Machined features; of the others nobody needs to know.
    /// Name and what is different.
    pub changed: Vec<(String, String)>,
    pub moved: Vec<String>,
    /// Gone with this many operations (or made by hand).
    pub gone: Vec<(String, usize)>,
    /// On the new part only.
    pub new: Vec<String>,
}

/// One feature of the plan on the new part.
#[derive(Debug, Clone, PartialEq)]
enum Fate {
    Same,
    Moved,
    Changed(String),
}

fn dims(f: &CamFeature) -> FeatureDimensions {
    // What was measured, not what was typed over it.
    match f.dimension_origin {
        DimensionOrigin::ExplicitUser => f.imported_dimensions.clone().unwrap_or_else(|| f.dimensions.clone()),
        _ => f.dimensions.clone(),
    }
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= SAME_MM
}

fn same_dims(a: &FeatureDimensions, b: &FeatureDimensions) -> bool {
    near(a.primary, b.primary) && near(a.secondary, b.secondary) && near(a.depth, b.depth)
}

fn to_line(p: DVec3, ring: &[DVec3], closed: bool) -> f64 {
    let n = ring.len();
    let segs = if closed { n } else { n.saturating_sub(1) };
    (0..segs)
        .map(|i| {
            let (a, b) = (ring[i], ring[(i + 1) % n]);
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.length_squared().max(1e-18)).clamp(0.0, 1.0);
            p.distance(a + ab * t)
        })
        .fold(f64::INFINITY, f64::min)
}

/// The same curve, wherever it starts and however it is divided.
fn same_ring(a: &[DVec3], b: &[DVec3], closed: bool) -> bool {
    if a.is_empty() || b.is_empty() {
        return a.is_empty() == b.is_empty();
    }
    a.iter().all(|p| to_line(*p, b, closed) <= OUTLINE_MM) && b.iter().all(|p| to_line(*p, a, closed) <= OUTLINE_MM)
}

/// Outlines equal after moving `a` by `by`.
fn same_outline(a: &CamFeature, b: &CamFeature, by: DVec3) -> bool {
    let closed = !a.chamfer.is_some_and(|c| c.open);
    let shift = |r: &[DVec3]| r.iter().map(|p| *p + by).collect::<Vec<_>>();
    if !same_ring(&shift(&a.boundary_polyline), &b.boundary_polyline, closed) {
        return false;
    }
    // The bores and pockets in a face are features of their own.
    let whole = matches!(a.kind, FeatureKind::PlanarFace | FeatureKind::Contour);
    if !whole && a.inner_boundary_polylines.len() != b.inner_boundary_polylines.len() {
        return false;
    }
    let inner = |r: &Vec<DVec3>| {
        let r = shift(r);
        b.inner_boundary_polylines.iter().any(|q| same_ring(&r, q, true))
    };
    if !whole && !a.inner_boundary_polylines.iter().all(inner) {
        return false;
    }
    match (&a.wrap, &b.wrap) {
        (None, None) => true,
        (Some(x), Some(y)) => {
            // Unrolled outlines as millimetres on the floor.
            let mm = |w: &crate::cam::feature::WrapGeom| {
                w.rings.iter().map(|r| r.iter().map(|(u, phi)| DVec3::new(*u, phi * w.floor_radius, 0.0)).collect::<Vec<_>>()).collect::<Vec<_>>()
            };
            let (p, q) = (mm(x), mm(y));
            near(x.floor_radius, y.floor_radius)
                && near(x.outer_radius, y.outer_radius)
                && p.len() == q.len()
                && p.iter().zip(&q).all(|(r, s)| same_ring(r, s, true))
        }
        _ => false,
    }
}

/// Everything about the feature but its place.
fn same_shape(a: &CamFeature, b: &CamFeature) -> bool {
    let steps = a.hole_steps.len() == b.hole_steps.len() && a.hole_steps.iter().zip(&b.hole_steps).all(|(x, y)| near(x.diameter, y.diameter) && near(x.depth, y.depth));
    let opt = |x: Option<f64>, y: Option<f64>| match (x, y) {
        (Some(x), Some(y)) => near(x, y),
        (None, None) => true,
        _ => false,
    };
    let chamfer = match (&a.chamfer, &b.chamfer) {
        (Some(x), Some(y)) => x.part_inside == y.part_inside && opt(x.model_width, y.model_width) && opt(x.model_half_angle_deg, y.model_half_angle_deg),
        (None, None) => true,
        _ => false,
    };
    same_dims(&dims(a), &dims(b))
        && steps
        && chamfer
        && a.hole_kind == b.hole_kind
        && a.flat_floor == b.flat_floor
        && a.step_thread == b.step_thread
        && opt(a.taper_angle_deg, b.taper_angle_deg)
        && opt(a.round_bottom_radius, b.round_bottom_radius)
}

fn fate(old: &CamFeature, new: &CamFeature) -> Fate {
    let by = new.position - old.position;
    if same_shape(old, new) {
        // (The place of an outline is the mean of its corners: it moves with
        // where the outline starts.)
        let drawn = !old.boundary_polyline.is_empty();
        if (drawn || by.length() <= OUTLINE_MM) && same_outline(old, new, DVec3::ZERO) {
            return Fate::Same;
        }
        if by.length() > OUTLINE_MM && same_outline(old, new, by) {
            return Fate::Moved;
        }
    }
    let (a, b) = (dims(old), dims(new));
    if same_dims(&a, &b) {
        return Fate::Changed(t!("reload.form").into());
    }
    let size = |d: &FeatureDimensions| {
        if old.kind == FeatureKind::Hole {
            t!("reload.bore", d = format!("{:.2}", d.primary), depth = format!("{:.2}", d.depth))
        } else {
            t!("reload.size", a = format!("{:.2}", d.primary), b = format!("{:.2}", d.secondary), depth = format!("{:.2}", d.depth))
        }
    };
    Fate::Changed(format!("{} → {}", size(&a), size(&b)))
}

/// Box of the feature seen along its direction and its height along it.
fn footprint(f: &CamFeature) -> Option<(DVec2, DVec2, f64)> {
    let up = f.orientation.normalize_or_zero();
    if up == DVec3::ZERO {
        return None;
    }
    let x = if up.z.abs() < 0.9 { up.cross(DVec3::Z) } else { up.cross(DVec3::X) }.normalize_or_zero();
    let y = up.cross(x);
    let flat = |p: DVec3| DVec2::new(p.dot(x), p.dot(y));
    let h = f.position.dot(up);
    if f.kind == FeatureKind::Hole {
        let (c, r) = (flat(f.position), DVec2::splat(0.5 * dims(f).primary.max(SAME_MM)));
        return Some((c - r, c + r, h));
    }
    let pts: Vec<DVec3> = if f.boundary_polyline.is_empty() {
        let b = f.bounds?;
        (0..8).map(|i| DVec3::new(if i & 1 == 0 { b.min.x } else { b.max.x }, if i & 2 == 0 { b.min.y } else { b.max.y }, if i & 4 == 0 { b.min.z } else { b.max.z })).collect()
    } else {
        f.boundary_polyline.clone()
    };
    let (lo, hi) = pts.iter().map(|p| flat(*p)).fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(l, h), p| (l.min(p), h.max(p)));
    Some((lo, hi, h))
}

/// Share the two footprints have in common (0…1), and the height between.
fn overlap(a: &CamFeature, b: &CamFeature) -> Option<(f64, f64)> {
    let ((a0, a1, ha), (b0, b1, hb)) = (footprint(a)?, footprint(b)?);
    let area = |s: DVec2| s.x.max(1e-6) * s.y.max(1e-6);
    let c = a1.min(b1) - a0.max(b0);
    if c.x <= 0.0 || c.y <= 0.0 {
        return Some((0.0, (ha - hb).abs()));
    }
    let common = area(c);
    Some((common / (area(a1 - a0) + area(b1 - b0) - common), (ha - hb).abs()))
}

/// Pairs (old, new) of the same feature on the two parts, one to one: first
/// those that did not change, then the best at the same place, then those
/// of the same size somewhere else, the nearest first.
fn pair(old: &[&CamFeature], new: &[CamFeature]) -> Vec<(usize, usize)> {
    let alike = |a: &CamFeature, b: &CamFeature| a.kind == b.kind && a.inner_contour == b.inner_contour && a.orientation.normalize_or_zero().dot(b.orientation.normalize_or_zero()) > 0.9999;
    let mut out: Vec<(usize, usize)> = Vec::new();
    let (mut o_done, mut n_done) = (vec![false; old.len()], vec![false; new.len()]);
    for round in 0..3 {
        // The cost of each pair this round takes.
        let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
        for (i, a) in old.iter().enumerate().filter(|(i, _)| !o_done[*i]) {
            for (k, b) in new.iter().enumerate().filter(|(k, b)| !n_done[*k] && alike(a, b)) {
                let cost = match round {
                    0 => (fate(a, b) == Fate::Same).then(|| a.position.distance(b.position)),
                    1 => overlap(a, b).filter(|(c, _)| *c >= SAME_PLACE).map(|(c, dh)| -c - 0.5 / (1.0 + dh)),
                    _ => same_dims(&dims(a), &dims(b)).then(|| a.position.distance(b.position)),
                };
                pairs.extend(cost.map(|c| (c, i, k)));
            }
        }
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0).then((a.1, a.2).cmp(&(b.1, b.2))));
        for (_, i, k) in pairs {
            if !o_done[i] && !n_done[k] {
                (o_done[i], n_done[k]) = (true, true);
                out.push((i, k));
            }
        }
    }
    out
}

/// Depth of an operation on its changed feature: the whole depth stays the
/// whole depth, what went further goes as much further, less stays (never
/// deeper than the feature).
fn new_depth(op: f64, old: f64, new: f64) -> f64 {
    if op >= old - 1e-3 { new + (op - old).max(0.0) } else { op.min(new) }
}

/// Features made by hand from the edges, the outline or a template, not by
/// the recognition.
fn from_chain(f: &CamFeature) -> bool {
    f.stable_key.starts_with("chain.") || f.stable_key.starts_with(edge_chain::EDGE_KEY_PREFIX)
}

const CHAMFER_KEY: &str = "chamfer.";

fn special(f: &CamFeature) -> bool {
    from_chain(f) || f.stable_key.starts_with(CHAMFER_KEY) || f.is_tube_window() || crate::cam::engrave_template::is_template(f) || matches!(f.kind, FeatureKind::Mantle | FeatureKind::Turned | FeatureKind::RoundMesh | FeatureKind::TubeEnd)
}

fn file_name(p: &std::path::Path) -> String {
    p.file_name().unwrap_or_default().to_string_lossy().into_owned()
}

impl AppState {
    /// What the loaded model was read from (blake3, size) is what the file
    /// holds now; `Err`: the file cannot be read.
    pub(crate) fn model_file_changed(&self) -> Result<bool, String> {
        let (Some(doc), Some(path)) = (self.document.as_ref(), self.model_path()) else {
            return Err(t!("state.no_model").into());
        };
        let now = file_fingerprint(&path).map_err(|e| t!("project.step_unreadable", err = e))?;
        Ok(doc.source_fingerprint.as_ref() != Some(&now))
    }

    /// „Modell neu laden“: the changed file in the pose and at the place the
    /// part has now, the plan going on with it. Asks first where something
    /// is lost by it (paths, later clampings).
    pub fn reload_model(&mut self, confirm: impl FnOnce(&str) -> crate::app::commands::Answer) -> bool {
        use crate::app::commands::Answer;
        match self.model_file_changed() {
            Err(why) => {
                self.status = why;
                return false;
            }
            Ok(false) => {
                self.status = t!("reload.unchanged").into();
                return false;
            }
            Ok(true) => {}
        }
        if self.cam_engine.operations.iter().any(|o| o.toolpath_id.is_some()) || self.clampings.len() > 1 {
            match confirm(&self.reload_question()) {
                Answer::Yes => {}
                Answer::No => {
                    self.status = t!("reload.aborted").into();
                    return false;
                }
                Answer::Ask => {
                    self.question = Some(Question::ReloadModel);
                    return false;
                }
            }
        }
        let Some(step) = self.model_path() else { return false };
        self.reload_from(step);
        true
    }

    /// The part anew from `step`, its own file or another one, the plan
    /// going on with it.
    fn reload_from(&mut self, step: std::path::PathBuf) {
        // Taken off a sheet or left by a clamping: not made again.
        let columns = self.cam.stock.as_ref().is_some_and(|s| matches!(s.shape, crate::cam::stock::StockShape::Columns { .. }));
        let first = self.active_clamping == 0;
        let stock = self.stock_origin.clone().filter(|_| !columns && first);
        let part = crate::cam::CamSession::union_cad_aabb(&self.scene, &self.scene.part_body_ids()).filter(|_| first);
        let path = step.with_extension("camproj");
        let project = self.project_for_save(&path);
        let (project, clampings) = first_clamping(project);
        self.queue_changed(&path, project, step, Changed { stock, part, reload: true, clampings });
    }

    /// „Als geänderten Stand laden“: another file is the part of this window
    /// now.
    pub(crate) fn load_as_changed(&mut self, step: std::path::PathBuf) {
        if self.document.is_none() {
            self.status = t!("state.no_model").into();
        } else if let Err(e) = file_fingerprint(&step) {
            self.status = t!("project.step_unreadable", err = e);
        } else {
            self.reload_from(step);
        }
    }

    /// „In neuem Fenster öffnen“: all stays here as it is.
    pub(crate) fn sent_to_new_window(&mut self) {
        let Some(Question::OtherModel(step)) = self.question.take() else { return };
        self.status = match crate::app::running::open_window(&step) {
            Ok(()) => t!("reload.other_window", file = file_name(&step)),
            Err(e) => t!("reload.other_window_failed", file = file_name(&step), err = e),
        };
    }

    /// No other question and no half-made input is in the way.
    pub(crate) fn can_ask_reload(&self) -> bool {
        self.question.is_none()
            && self.tool_question.is_none()
            && self.pending_project.is_none()
            && self.pending_reimport.is_none()
            && !self.confirm_remove_model
            && !self.confirm_rerecognize
            && self.dxf_import.is_none()
            && self.error.is_none()
            && !self.restart_prompt
            && self.confirm_delete_clamping.is_none()
            && self.template_dialog.is_none()
            && self.stock_dialog.is_none()
            && !self.shapes.open
            && !self.arrange.busy()
            && !self.op_dialog_dirty()
    }

    /// The model `path` was sent by the CAD: always asks, whatever there is
    /// to lose — it was not asked for in this window. Another file than the
    /// one loaded: whether it is a new state of this part.
    pub(crate) fn ask_reload(&mut self, path: &std::path::Path) {
        if !self.model_path().is_some_and(|m| crate::app::running::same_file(&m, path)) {
            self.question = Some(Question::OtherModel(path.to_path_buf()));
            return;
        }
        match self.model_file_changed() {
            Err(why) => self.status = why,
            Ok(false) => self.status = t!("reload.unchanged").into(),
            Ok(true) => self.question = Some(Question::ReloadModel),
        }
    }

    /// The question of [`Self::reload_model`].
    pub fn reload_question(&self) -> String {
        self.with_clampings(t!("reload.question").to_string())
    }

    /// The question about another file, `step`.
    pub fn other_model_question(&self, step: &std::path::Path) -> String {
        let here = self.model_path().map(|p| file_name(&p)).unwrap_or_default();
        self.with_clampings(t!("reload.other_question", new = file_name(step), here = here))
    }

    fn with_clampings(&self, mut q: String) -> String {
        if self.clampings.len() > 1 {
            q.push_str(&format!(" {}", t!("reload.question_clampings", n = self.clampings.len() - 1)));
        }
        q
    }

    /// Import `step` for `project`, made for another version of the file.
    pub(crate) fn queue_changed(&mut self, project_path: &std::path::Path, project: CamProjectFile, step: std::path::PathBuf, changed: Changed) -> ProjectLoad {
        let pose = project.workpiece.as_ref().map_or(DMat4::IDENTITY, |w| DMat4::from_cols_array(&w.pose));
        self.pending_restock = None;
        self.pending_project = Some(PendingProject { project, project_path: project_path.to_path_buf(), changed: Some(changed) });
        self.pending_reimport = Some((step, pose, t!("project.part_loaded").into()));
        self.status = t!("project.part_importing").into();
        ProjectLoad::Queued
    }

    /// The plan of `project` onto the features just recognised on the part
    /// at its place: features, operations, no paths.
    pub(crate) fn carry_plan(&mut self, project: &mut CamProjectFile) -> Report {
        project.toolpaths.clear();
        project.active_toolpath = None;
        // Confirmed for the part as it was.
        project.machine.clamping = Default::default();
        project.playback.progress = 0.0;
        let Some(plan) = project.cam_plan.as_mut() else { return Report::default() };
        for op in &mut plan.operations {
            op.toolpath_id = None;
            op.feasibility_before_paths = None;
        }
        self.carry_features(plan)
    }

    fn carry_features(&mut self, plan: &mut CamEngineSnapshot) -> Report {
        let mut rep = Report::default();
        let old = std::mem::take(&mut plan.features);
        let (own, by_hand): (Vec<&CamFeature>, Vec<&CamFeature>) = old.iter().partition(|f| !special(f));
        let mut fresh = std::mem::take(&mut self.cam_engine.features);
        let pairs = pair(&own, &fresh);
        // New ids, none of the plan's: a feature found keeps its old one,
        // so do the setups and the operations with it.
        let top = old.iter().map(|f| f.id.0).chain(plan.operations.iter().map(|o| o.id.0)).chain(plan.setups.iter().map(|s| s.id.0)).chain(fresh.iter().map(|f| f.id.0)).max().unwrap_or(0);
        let mut ids: HashMap<FeatureId, FeatureId> = fresh.iter().enumerate().map(|(i, f)| (f.id, FeatureId(top + 1 + i as u64))).collect();
        let mut fates: HashMap<FeatureId, (Fate, CamFeature)> = HashMap::new();
        for &(i, k) in &pairs {
            let (a, b) = (own[i], &mut fresh[k]);
            ids.insert(b.id, a.id);
            let what = fate(a, b);
            b.enabled = a.enabled;
            if what == Fate::Same || what == Fate::Moved {
                // Typed over the measured size: still meant.
                if a.dimension_origin == DimensionOrigin::ExplicitUser {
                    b.imported_dimensions = Some(b.dimensions.clone());
                    b.imported_dimension_origin = b.dimension_origin;
                    (b.dimensions, b.dimension_origin) = (a.dimensions.clone(), a.dimension_origin);
                }
            }
        }
        for f in &mut fresh {
            f.id = ids[&f.id];
            f.counterbore_step = f.counterbore_step.and_then(|s| ids.get(&s).copied());
        }
        for &(i, k) in &pairs {
            fates.insert(own[i].id, (fate(own[i], &fresh[k]), fresh[k].clone()));
        }
        let found: HashSet<FeatureId> = fates.keys().copied().collect();
        rep.new = fresh.iter().filter(|f| !found.contains(&f.id)).map(|f| f.name.clone()).collect();
        self.cam_engine.features = fresh;
        self.cam_engine.bump_ids_at_least(top + 1 + ids.len() as u64);

        // Contours and edges picked by hand and templates before the
        // chamfers: those may be made from them.
        let mut later: Vec<&CamFeature> = Vec::new();
        for f in by_hand {
            if f.stable_key.starts_with(CHAMFER_KEY) {
                later.push(f);
                continue;
            }
            let made = if from_chain(f) {
                self.chain_again(f)
            } else if crate::cam::engrave_template::is_template(f) {
                self.template_again(f)
            } else {
                None
            };
            if let Some(mut n) = made {
                n.id = f.id;
                (n.enabled, n.picked) = (f.enabled, f.picked);
                fates.insert(f.id, (fate(f, &n), n.clone()));
                self.cam_engine.features.push(n);
            }
        }
        for f in later {
            let key = &f.stable_key[CHAMFER_KEY.len()..];
            let src = old.iter().find(|s| if s.stable_key.is_empty() { s.id.0.to_string() == key } else { s.stable_key == key }).map(|s| s.id);
            let Some(src) = src.filter(|s| fates.contains_key(s)) else { continue };
            let before = self.cam_engine.features.len();
            let (made, _) = self.cam_engine.chamfer_features_for(&[src]);
            let Some(n) = made.first().filter(|_| self.cam_engine.features.len() > before).and_then(|id| self.cam_engine.feature_mut(*id)) else { continue };
            n.id = f.id;
            (n.enabled, n.picked) = (f.enabled, f.picked);
            let n = n.clone();
            fates.insert(f.id, (fate(f, &n), n));
        }

        // The operations go with their features.
        for op in &mut plan.operations {
            let Some((what, new)) = fates.get(&op.feature_id) else { continue };
            let Some(was) = old.iter().find(|f| f.id == op.feature_id) else { continue };
            op.name = op.name.replace(&was.name, &new.name);
            op.depth = new_depth(op.depth, was.dimensions.depth, new.dimensions.depth);
            if let Some(c) = op.plasma_contour.as_mut().filter(|_| *what != Fate::Same) {
                c.at += new.position - was.position;
            }
        }
        let known: HashSet<FeatureId> = old.iter().map(|f| f.id).collect();
        // (An operation on no feature — the whole stock — stays.)
        let gone = |id: &FeatureId| known.contains(id) && !fates.contains_key(id);
        for f in &old {
            let ops = plan.operations.iter().filter(|o| o.feature_id == f.id).count();
            if ops == 0 && (fates.contains_key(&f.id) || !special(f)) {
                continue;
            }
            match fates.get(&f.id) {
                Some((Fate::Same, _)) => {}
                Some((Fate::Moved, n)) => rep.moved.push(n.name.clone()),
                Some((Fate::Changed(how), n)) => rep.changed.push((n.name.clone(), how.clone())),
                None => rep.gone.push((f.name.clone(), ops)),
            }
        }
        plan.operations.retain(|o| !gone(&o.feature_id));
        rep.kept = plan.operations.len();
        let left: HashSet<_> = plan.operations.iter().map(|o| o.id).collect();
        for s in &mut plan.setups {
            s.operation_ids.retain(|o| left.contains(o));
            s.feature_ids.retain(|f| !gone(f));
        }
        plan.operation_order.retain(|o| left.contains(o));
        plan.selected_operation = plan.selected_operation.filter(|o| left.contains(o));
        plan.selected_feature = plan.selected_feature.filter(|f| !gone(f));
        plan.last_report = self.cam_engine.last_report.clone();
        plan.features = self.cam_engine.features.clone();
        rep
    }

    /// The contour or edge run picked by hand, on the edges of the new part.
    fn chain_again(&self, old: &CamFeature) -> Option<CamFeature> {
        let closed = !old.chamfer.is_some_and(|c| c.open);
        let run = old.stable_key.starts_with(edge_chain::EDGE_KEY_PREFIX);
        let up = old.orientation.normalize_or_zero();
        // Along the direction: a contour's outline lies on top of its walls,
        // the edges picked may be at their foot.
        let flat = |p: DVec3| if run { p } else { p - up * p.dot(up) };
        let outline: Vec<DVec3> = old.boundary_polyline.iter().map(|p| flat(*p)).collect();
        let mut best: Option<(f64, CamFeature)> = None;
        for obj in &self.scene.objects {
            let (Some(body), Some(mesh)) = (obj.cad_body_id, obj.mesh_id) else { continue };
            let Some(body) = self.document.as_ref().and_then(|d| d.bodies.iter().find(|b| b.id == body)) else { continue };
            let Some(lines) = self.scene.edge_lines.get(&mesh) else { continue };
            let w = self.scene.world_matrix(obj.id).unwrap_or(DMat4::IDENTITY);
            let up_local = w.inverse().transform_vector3(up).normalize_or_zero();
            let on: Vec<usize> = (0..lines.len())
                .filter(|&i| lines[i].edge_index >= 0 && lines[i].points.len() >= 2 && lines[i].points.iter().all(|p| to_line(flat(w.transform_point3(*p)), &outline, closed) <= OUTLINE_MM))
                // An upright edge is a point seen from above.
                .filter(|&i| lines[i].points.windows(2).any(|s| flat(w.transform_vector3(s[1] - s[0])).length() > SAME_MM))
                .collect();
            let mut tried: HashSet<usize> = HashSet::new();
            for &start in &on {
                if tried.contains(&start) {
                    continue;
                }
                let chain = if run { edge_chain::edge_run(lines, start, up_local, false, Some(&on)) } else { edge_chain::chain_from_edge(lines, start, up_local) };
                let Some(chain) = chain else { continue };
                tried.extend(chain.lines.iter().copied());
                let made = if run {
                    edge_chain::chamfer_from_chain(body, lines, &chain, up_local, old.id)
                } else {
                    edge_chain::contour_from_chain(body, lines, &chain, up_local, old.id)
                };
                let Some(mut f) = made.ok().filter(|f| f.inner_contour == old.inner_contour) else { continue };
                f.position = w.transform_point3(f.position);
                f.orientation = w.transform_vector3(f.orientation).normalize_or_zero();
                for p in &mut f.boundary_polyline {
                    *p = w.transform_point3(*p);
                }
                if let Some(bb) = f.bounds.as_mut() {
                    let d = w.transform_point3(bb.min) - bb.min;
                    (bb.min, bb.max) = (bb.min + d, bb.max + d);
                }
                // The nearest to what it was; far from it is another contour.
                let Some((common, dh)) = overlap(old, &f) else { continue };
                let same = fate(old, &f) == Fate::Same;
                if !same && (run || common < SAME_PLACE) {
                    continue;
                }
                let cost = if same { -10.0 } else { -common - 0.5 / (1.0 + dh) };
                if best.as_ref().is_none_or(|(c, _)| cost < *c) {
                    best = Some((cost, f));
                }
            }
        }
        best.map(|(_, f)| f)
    }

    /// The engraving template, on the top of the new part.
    fn template_again(&self, old: &CamFeature) -> Option<CamFeature> {
        let other = self.scene.unmachined_bodies();
        let body = self.document.as_ref()?.bodies.iter().find(|b| !other.contains(&b.id))?.id;
        if old.wrap.is_some() {
            return crate::cam::engrave_template::wound_again(old, body, &self.drawing_mantles());
        }
        let top = crate::cam::CamSession::union_cad_aabb(&self.scene, &self.scene.part_body_ids())?.max.z;
        let mut f = old.clone();
        f.body_id = body;
        let dz = top - f.position.z;
        if dz.abs() > SAME_MM {
            f.position.z += dz;
            for p in f.boundary_polyline.iter_mut().chain(f.inner_boundary_polylines.iter_mut().flatten()) {
                p.z += dz;
            }
            if let Some(b) = f.bounds.as_mut() {
                b.min.z += dz;
                b.max.z += dz;
            }
        }
        Some(f)
    }

    /// The stock of the plan taken out of `project` where the changed part
    /// (its box now: `placed`) is not the size of the one before: it is laid
    /// round it in [`Self::finish_changed`]. The part may stick out of it.
    pub(crate) fn stock_for_changed(&self, project: &mut CamProjectFile, changed: &Changed, placed: Option<Aabb>) -> Option<StockBox> {
        let same_box = matches!((changed.part, placed), (Some(a), Some(b)) if (a.min - b.min).abs().max_element() <= SAME_MM && (a.max - b.max).abs().max_element() <= SAME_MM);
        // Raw blocks name the bodies they are for: those of the file before.
        let blocks = project.stock.as_ref().is_some_and(|s| s.blocks().is_some());
        if same_box && !blocks { None } else { project.stock.take() }
    }

    fn changed_stock(&mut self, raw: StockBox, changed: &Changed, placed: Option<Aabb>, plate: Option<crate::cam::sacrificial_plate::SacrificialPlate>) -> Vec<String> {
        let mut notes = Vec::new();
        let now = crate::cam::CamSession::union_cad_aabb(&self.scene, &self.scene.part_body_ids());
        // Applying the plan may have moved the part (another table).
        let shift = now.zip(placed).map_or(DVec3::ZERO, |(n, p)| n.min - p.min);
        let old = Aabb { min: raw.aabb.min + shift, max: raw.aabb.max + shift };
        let made = if let Some(origin) = changed.stock.clone() {
            notes.push(self.restock(origin));
            self.cam.stock.is_some()
        } else if let (Some(was), Some(now), StockShape::Aabb) = (changed.part, now, &raw.shape) {
            // A plain block: the allowance on each side stays.
            let bb = Aabb { min: now.min - (was.min - raw.aabb.min), max: now.max + (raw.aabb.max - was.max) };
            let made = self.cam.set_stock_from_aabb(&mut self.scene, bb, 0.0);
            notes.push(match &made {
                Ok(_) => t!("state.restocked").into(),
                Err(e) => t!("state.restock_failed", err = e),
            });
            made.is_ok()
        } else if raw.blocks().is_some() {
            notes.push(t!("reload.stock_blocks").into());
            false
        } else {
            // Refused where the part sticks out of it.
            let made = raw.moved_square(DMat4::from_translation(shift), crate::cam::session::FINISHED_STOCK_COLUMNS).is_some_and(|s| self.cam.set_stock_box(&mut self.scene, s).is_ok());
            notes.push(if made { t!("reload.stock_kept") } else { t!("reload.stock_too_small") }.into());
            made
        };
        if made {
            if let Some(p) = plate {
                if let Err(e) = self.cam.set_plate(&mut self.scene, Some(p)) {
                    notes.push(e.to_string());
                }
            }
            notes.extend(self.after_stock_change(Some(old)));
        }
        notes
    }

    /// After the plan went onto the changed part (`placed`: its box where
    /// the plan has it, `raw`: [`Self::stock_for_changed`]): the stock for
    /// its new size, what the tools can do, and the report in a window.
    pub(crate) fn finish_changed(&mut self, rep: Report, changed: Changed, placed: Option<Aabb>, raw: Option<StockBox>, plate: Option<crate::cam::sacrificial_plate::SacrificialPlate>) {
        let mut notes: Vec<String> = Vec::new();
        if let Some(raw) = raw {
            notes = self.changed_stock(raw, &changed, placed, plate);
        }
        if changed.clampings > 0 {
            notes.push(t!("reload.clampings_gone", n = changed.clampings));
        }
        let tools: Vec<_> = self.cam.tools.values().cloned().collect();
        let body_bb = self.document.as_ref().and_then(|d| d.bounding_box);
        self.cam_engine.validate_all(&tools, self.cam.stock.as_ref(), body_bb.as_ref());
        self.meshes_dirty = true;

        let summary = t!("reload.summary", kept = rep.kept, gone = rep.gone.iter().map(|g| g.1).sum::<usize>(), changed = rep.changed.len(), moved = rep.moved.len(), new = rep.new.len());
        self.status = format!("{summary} · {}", t!("reload.paths_gone"));
        if let Some(open) = self.unclassified_notice() {
            self.status = format!("{open} · {}", self.status);
            notes.insert(0, open);
        }
        let mut out = vec![summary, t!("reload.paths_gone").to_string()];
        out.extend(notes);
        let mut list = |head: &str, names: Vec<String>| {
            if names.is_empty() {
                return;
            }
            let more = names.len().saturating_sub(NAMES);
            let mut text = format!("{head}\n{}", names.iter().take(NAMES).map(|n| format!("   • {n}")).collect::<Vec<_>>().join("\n"));
            if more > 0 {
                text.push_str(&format!("\n   {}", t!("reload.more", n = more)));
            }
            out.push(text);
        };
        list(t!("reload.changed"), rep.changed.iter().map(|(n, how)| format!("{n}: {how}")).collect());
        list(t!("reload.moved"), rep.moved.clone());
        list(t!("reload.gone"), rep.gone.iter().map(|(n, k)| if *k > 0 { t!("reload.gone_ops", name = n, n = k) } else { n.clone() }).collect());
        list(t!("reload.new"), rep.new.clone());
        let title = if changed.reload { t!("reload.title") } else { t!("project.step_changed_title") };
        self.show_notice(title, out.join("\n\n"));
    }
}

/// Only the first clamping of `project`, and how many are left out: the
/// stock of each later one is what the one before left of the old part.
pub(crate) fn first_clamping(mut project: CamProjectFile) -> (CamProjectFile, usize) {
    let n = project.clampings.len();
    if n < 2 {
        return (project, 0);
    }
    let mut list = std::mem::take(&mut project.clampings);
    if project.active_clamping > 0 {
        if let Some(first) = list.swap_remove(0).project {
            project = *first;
        }
    }
    project.clampings.clear();
    project.active_clamping = 0;
    (project, n - 1)
}

#[cfg(test)]
#[path = "model_reload_tests.rs"]
mod tests;

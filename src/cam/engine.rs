//! CAM engine — feature recognition, setups, operations & planning (Prompt 8).
//!
//! Independent of egui/wgpu. Session/UI bind into this via AppState.

use crate::cad::geometry::CadDocument;
use crate::cam::feasibility::FeasibilityStatus;
use crate::cam::feature::{CamFeature, FeatureKind, MachiningStatus, RecognitionStatus};
use crate::cam::feature_recognition::{RecognitionReport, recognize_features};
use crate::cam::operations::{CamOperation, OperationKind};
use crate::cam::planning::{AutoPlanInput, ManualPlanner, plan_automatic};
use crate::cam::refusal::Refusal;
use crate::cam::setup::CamSetup;
use crate::cam::stock::StockBox;
use crate::cam::tool::{CuttingToolSpec, by_work};
use crate::cam::toolpath_job::ToolpathJobSpec;
use crate::cam::validation::{ValidationContext, facing_islands, validate_operation};
use crate::cam::wcs::{WcsFrame, WcsSlot, WcsTable};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{
    EdgeId, FaceId, FeatureId, IdGenerator, OperationId, SetupId, ToolId,
};
use glam::DVec3;
use serde::{Deserialize, Serialize};

#[derive(Debug, Default, Serialize, Deserialize)]
pub struct CamEngine {
    #[serde(skip)]
    ids: IdGenerator,
    pub features: Vec<CamFeature>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_report: Option<RecognitionReportSnapshot>,
    /// Feature highlighted in the viewport (Prompt 8 UI).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub selected_feature: Option<FeatureId>,
    /// M55 — multi selection (Strg/Shift). Only valid while it contains
    /// `selected_feature`; see [`CamEngine::marked_features`].
    #[serde(skip)]
    pub selected_features: Vec<FeatureId>,
    #[serde(default)]
    pub setups: Vec<CamSetup>,
    #[serde(default)]
    pub operations: Vec<CamOperation>,
    #[serde(default)]
    pub wcs: WcsTable,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub selected_setup: Option<SetupId>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub selected_operation: Option<OperationId>,
    /// Ordered operation ids after last plan / reorder.
    #[serde(default)]
    pub operation_order: Vec<OperationId>,
    /// The user reordered operations by hand: `sequence` decides between
    /// operations the dependencies leave free (not the kind priority).
    #[serde(default)]
    pub manual_order: bool,
    /// Several parts: one after the other, else by tool over all of them.
    #[serde(default)]
    pub part_by_part: bool,
    /// Raw blocks of their own: each with its own zero (G54, G55 …).
    #[serde(default)]
    pub zero_per_block: bool,
    /// The zeros put on single blocks; empty: the same place on every block.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub block_places: Vec<crate::cam::part_zero::BlockPlace>,
    /// Faces selected for manual feature definition.
    #[serde(default)]
    pub selected_face_ids: Vec<FaceId>,
    /// Pose the model was imported with (file → model coordinates; `None`:
    /// as in the file) — STEP thread sites are read in file coordinates.
    #[serde(skip)]
    pub step_pose: Option<glam::DMat4>,
    /// Meshes of the relief bodies: the auto plan measures how fine they
    /// are ([`crate::cam::planning::relief_detail`]).
    #[serde(skip)]
    pub reliefs: crate::cam::planning::relief_detail::Reliefs,
    /// The chuck the part is clamped in, as it stands: the planning of work
    /// about the rotary axis picks tools whose holder passes it. Set by the
    /// app before planning.
    #[serde(skip)]
    pub chuck_outline: Option<crate::cam::holder_room::ChuckOutline>,
    /// XY move of the model on the table since its import (table middle +
    /// drags) — stored in a project so loading puts the part back there.
    #[serde(skip)]
    pub workpiece_xy: glam::DVec2,
    /// The workpiece's move in Z since the import: its stock laid onto the
    /// fixed table (`CamSession::seat_on_table`) — stored with `workpiece_xy`.
    #[serde(skip)]
    pub workpiece_z: f64,
    /// Central machine capability (max 3+1, rotary positioning only). Default:
    /// rotary kinematics not configured (nothing needing the rotary is provable).
    #[serde(default)]
    pub machine_kinematics: crate::cam::machine_kinematics::MachineKinematics,
    /// Zentrieren before drilling (machine profile, set before each plan).
    #[serde(skip)]
    pub center_drill_first: bool,
    /// Tests: a slanted face keeps its operation with a tilted spindle (as
    /// one too steep for the steps does).
    #[cfg(test)]
    #[serde(skip)]
    pub keep_tilted: bool,
    /// Where the outer contour goes in the order (machine profile; kept in
    /// step with it by the shell).
    #[serde(skip)]
    pub outer_contour_order: crate::cam::planning::OuterContourOrder,
    /// Bodies that are stock, fixture or reference: the auto plan leaves
    /// their features out (follows the roles in the scene).
    #[serde(skip)]
    pub unmachined: std::collections::HashSet<crate::scene::object_id::BodyId>,
    /// Findings of the last plan: feature + concrete reason + alternatives.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub machine_findings: Vec<crate::cam::machine_kinematics::MachineFinding>,
    /// What the last scoped plan refused; taken by the notice window.
    #[serde(skip)]
    pub last_refusals: Vec<Refusal>,
}

/// Serializable subset of recognition report counts.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct RecognitionReportSnapshot {
    pub planar_count: usize,
    pub hole_count: usize,
    pub pocket_count: usize,
    pub slot_count: usize,
    pub boss_count: usize,
    pub contour_count: usize,
    pub total_faces: usize,
    pub classified_faces: usize,
    pub summary: String,
}

impl From<&RecognitionReport> for RecognitionReportSnapshot {
    fn from(r: &RecognitionReport) -> Self {
        Self {
            planar_count: r.planar_count,
            hole_count: r.hole_count,
            pocket_count: r.pocket_count,
            slot_count: r.slot_count,
            boss_count: r.boss_count,
            contour_count: r.contour_count,
            total_faces: r.total_faces,
            classified_faces: r.classified_faces,
            summary: r.summary(),
        }
    }
}

/// A 3D roughing inside a pocket, slot or bore takes a cutter of at most this
/// share of its width (room for the helix entry and the allowance).
const ROUGH_TOOL_SHARE: f64 = 0.6;

/// The plan before a strategy replaces operations in it.
struct PlanBefore {
    operations: Vec<CamOperation>,
    by_setup: Vec<(crate::scene::object_id::SetupId, Vec<OperationId>)>,
    selected: Option<OperationId>,
    findings: Vec<crate::cam::machine_kinematics::MachineFinding>,
}

impl CamEngine {

    pub fn new() -> Self {
        Self::default()
    }

    pub fn clear(&mut self) {
        self.features.clear();
        self.last_report = None;
        self.selected_feature = None;
        self.selected_features.clear();
        self.setups.clear();
        self.operations.clear();
        self.selected_setup = None;
        self.selected_operation = None;
        self.operation_order.clear();
        self.selected_face_ids.clear();
        self.wcs = WcsTable::default();
        self.ids = IdGenerator::new();
    }

    /// M52 — drop setups and operations (the plan) but keep features, WCS
    /// and the id generator, so a re-recognition leaves no dangling feature
    /// references in operations.
    pub fn clear_plan(&mut self) {
        self.setups.clear();
        self.operations.clear();
        self.selected_setup = None;
        self.selected_operation = None;
        self.operation_order.clear();
    }

    /// Ids given from here on are above `v`.
    pub(crate) fn bump_ids_at_least(&mut self, v: u64) {
        self.ids.bump_at_least(v);
    }

    fn bump_ids_from_state(&mut self) {
        for f in &self.features {
            self.ids.bump_at_least(f.id.0);
        }
        for s in &self.setups {
            self.ids.bump_at_least(s.id.0);
        }
        for o in &self.operations {
            self.ids.bump_at_least(o.id.0);
        }
    }

    /// Restore engine after `.camproj` load.
    pub fn restore_from_snapshot(&mut self, snap: CamEngineSnapshot) {
        self.features = snap.features;
        self.setups = snap.setups;
        self.operations = snap.operations;
        self.wcs = snap.wcs;
        self.selected_feature = snap.selected_feature;
        self.selected_setup = snap.selected_setup;
        self.selected_operation = snap.selected_operation;
        self.operation_order = snap.operation_order;
        self.manual_order = snap.manual_order;
        self.part_by_part = snap.part_by_part;
        self.zero_per_block = snap.zero_per_block;
        self.block_places = snap.block_places;
        self.last_report = snap.last_report;
        self.bump_ids_from_state();
    }

    pub fn snapshot(&self) -> CamEngineSnapshot {
        CamEngineSnapshot {
            features: self.features.clone(),
            setups: self.setups.clone(),
            operations: self.operations.clone(),
            wcs: self.wcs.clone(),
            selected_feature: self.selected_feature,
            selected_setup: self.selected_setup,
            selected_operation: self.selected_operation,
            operation_order: self.operation_order.clone(),
            manual_order: self.manual_order,
            part_by_part: self.part_by_part,
            zero_per_block: self.zero_per_block,
            block_places: self.block_places.clone(),
            last_report: self.last_report.clone(),
        }
    }

    /// The relief meshes of `doc`, for the auto plan.
    /// The lettering read from the mesh of the relief `body`
    /// ([`crate::cam::relief_grooves`]) in place of what was read before;
    /// the features get their ids here.
    pub fn replace_relief_lettering(&mut self, body: crate::scene::object_id::BodyId, features: Vec<CamFeature>) {
        self.features.retain(|f| !(f.kind == FeatureKind::Wrapped && f.body_id == body));
        for mut f in features {
            f.id = FeatureId(self.ids.next());
            self.features.push(f);
        }
    }

    pub fn take_reliefs(&mut self, doc: &CadDocument) {
        self.reliefs = crate::cam::planning::relief_detail::reliefs_of(doc);
    }

    /// Run B-Rep feature recognition on the CAD document.
    pub fn run_recognition(&mut self, doc: &mut CadDocument) -> Result<String, String> {
        self.take_reliefs(doc);
        let report = recognize_features(doc, &mut self.ids)?;
        // Fill stable keys from face local indices.
        let mut features = report.features.clone();
        // Relief: one free-form feature of the mesh instead of the faces of
        // the box round it.
        for body in doc.bodies.iter().filter(|b| b.relief.is_some()) {
            features.retain(|f| f.body_id != body.id);
            if let Some(f) = crate::cam::feature_recognition::freeform::relief_feature(&mut self.ids, body) {
                features.push(f);
            }
        }
        // 3+1: pockets, slots, bosses and chamfers from the other directions
        // the rotary axis turns up (accepted 2026-12-06); 3-axis: nothing.
        let mut turned_note = None;
        if matches!(self.machine_kinematics.rotary, crate::cam::machine_kinematics::RotaryConfig::Configured(_)) {
            let dir = crate::cam::feature_recognition::directional::recognize_other_directions(
                doc,
                &features,
                &self.machine_kinematics,
                self.step_pose,
                &mut self.ids,
            )?;
            if !dir.added.is_empty() {
                turned_note = Some(t!(
                    "engine.turned_features",
                    n = dir.added.len(),
                    dirs = dir.directions
                ));
            }
            features.retain(|f| !dir.replaced.contains(&f.id));
            features.extend(dir.added);
            features.extend(dir.trimmed);
        }
        for feat in &mut features {
            let locals: Vec<u32> = doc
                .bodies
                .iter()
                .find(|b| b.id == feat.body_id)
                .map(|b| {
                    feat.face_ids
                        .iter()
                        .filter_map(|fid| {
                            b.faces.iter().find(|f| f.id == *fid).map(|f| f.local_index)
                        })
                        .collect()
                })
                .unwrap_or_default();
            *feat = feat.clone().with_stable_key(&locals);
        }
        let summary = match turned_note {
            Some(n) => format!("{} · {n}", report.summary()),
            None => report.summary(),
        };
        self.last_report = Some(RecognitionReportSnapshot::from(&report));
        // Contours chosen by chain selection, edge runs chosen for Fasen and
        // engravings laid on from a template stay (the B-Rep is the same).
        let chains: Vec<CamFeature> = self
            .features
            .drain(..)
            .filter(|f| {
                (f.stable_key.starts_with("chain.")
                    || f.stable_key.starts_with(crate::cam::feature_recognition::edge_chain::EDGE_KEY_PREFIX)
                    || f.stable_key.starts_with(crate::cam::engrave_template::KEY_PREFIX))
                    && doc.bodies.iter().any(|b| b.id == f.body_id)
            })
            .collect();
        features.extend(chains);
        // Threads the STEP file specifies (callout text / thread cylinders).
        let mut summary = summary;
        let is_step = doc
            .source_path
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp"));
        if is_step {
            let pose = self.step_pose;
            if let Some(line) = crate::cad::step_threads::scan_file(&doc.source_path)
                .map(|mut scan| {
                    if let Some(m) = pose {
                        scan.transform(m);
                    }
                    scan
                })
                .and_then(|scan| crate::cam::thread::assign_step_threads(&mut features, &scan))
            {
                summary = format!("{summary} · {line}");
            }
        }
        self.features = features;
        self.selected_feature = self.features.first().map(|f| f.id);
        Ok(summary)
    }

    pub fn feature(&self, id: FeatureId) -> Option<&CamFeature> {
        self.features.iter().find(|f| f.id == id)
    }

    pub fn feature_mut(&mut self, id: FeatureId) -> Option<&mut CamFeature> {
        self.features.iter_mut().find(|f| f.id == id)
    }

    /// Shift feature positions/bounds in XY after the workpiece was moved on the table.
    /// Re-recognition is not needed — B-Rep is unchanged; CAM poses must follow the scene.
    pub fn translate_features_xy(
        &mut self,
        body_ids: &[crate::scene::object_id::BodyId],
        dx: f64,
        dy: f64,
    ) {
        self.translate_features(body_ids, glam::dvec3(dx, dy, 0.0));
    }

    /// Shift feature positions, bounds and outlines with the workpiece (all
    /// absolute; depths and widths are relative and stay).
    pub fn translate_features(&mut self, body_ids: &[crate::scene::object_id::BodyId], delta: glam::DVec3) {
        if delta.length_squared() < 1e-30 {
            return;
        }
        for f in &mut self.features {
            if !body_ids.contains(&f.body_id) {
                continue;
            }
            f.position += delta;
            if let Some(bb) = f.bounds.as_mut() {
                bb.min += delta;
                bb.max += delta;
            }
            // The outlines are world coordinates too: the machining region of
            // every strategy is built from them.
            for p in &mut f.boundary_polyline {
                *p += delta;
            }
            for ring in &mut f.inner_boundary_polylines {
                for p in ring {
                    *p += delta;
                }
            }
            // A wrapped outline is measured from this point along the axis.
            if let Some(w) = f.wrap.as_mut() {
                w.axis_point += delta;
            }
        }
    }

    /// Shift setup frames and WCS table origins in XY (same delta as the workpiece move).
    pub fn translate_wcs_xy(&mut self, dx: f64, dy: f64) {
        self.translate_wcs(glam::dvec3(dx, dy, 0.0));
    }

    /// Shift setup frames and work offsets with the workpiece.
    pub fn translate_wcs(&mut self, delta: glam::DVec3) {
        if delta.length_squared() < 1e-30 {
            return;
        }
        for setup in &mut self.setups {
            setup.frame.origin += delta;
        }
        for frame in &mut self.wcs.frames {
            frame.origin += delta;
        }
    }

    pub fn set_feature_enabled(&mut self, id: FeatureId, enabled: bool) -> bool {
        if let Some(f) = self.feature_mut(id) {
            f.enabled = enabled;
            if !enabled {
                f.recognition = RecognitionStatus::Excluded;
                f.machining = MachiningStatus::Skipped;
            }
            true
        } else {
            false
        }
    }

    // --- Manual feature editing ---

    pub fn exclude_feature(&mut self, id: FeatureId) -> bool {
        self.set_feature_enabled(id, false)
    }

    pub fn set_feature_orientation(&mut self, id: FeatureId, orientation: DVec3) -> bool {
        if let Some(f) = self.feature_mut(id) {
            f.orientation = orientation.normalize_or_zero();
            f.recognition = RecognitionStatus::Edited;
            true
        } else {
            false
        }
    }

    /// Phase 8: pocket without a wire may take user-typed sizes only.
    pub fn set_explicit_pocket_dimensions(
        &mut self,
        id: FeatureId,
        primary: f64,
        secondary: f64,
        depth: f64,
    ) -> Result<(), String> {
        let f = self
            .feature_mut(id)
            .ok_or_else(|| t!("engine.feature_not_found").to_string())?;
        if f.kind != FeatureKind::Pocket {
            return Err(t!("engine.explicit_dims_pocket_only").into());
        }
        f.set_explicit_dimensions(primary, secondary, depth)
    }

    pub fn merge_features(&mut self, keep: FeatureId, absorb: FeatureId) -> Result<(), String> {
        if keep == absorb {
            return Err(t!("engine.same_feature_id").into());
        }
        let other = self
            .features
            .iter()
            .find(|f| f.id == absorb)
            .cloned()
            .ok_or_else(|| t!("engine.merge_feature_not_found").to_string())?;
        let dest = self
            .feature_mut(keep)
            .ok_or_else(|| t!("engine.target_feature_not_found").to_string())?;
        if dest.body_id != other.body_id {
            return Err(t!("engine.features_different_bodies").into());
        }
        for fid in other.face_ids {
            if !dest.face_ids.contains(&fid) {
                dest.face_ids.push(fid);
            }
        }
        for eid in other.edge_ids {
            if !dest.edge_ids.contains(&eid) {
                dest.edge_ids.push(eid);
            }
        }
        if let (Some(a), Some(b)) = (dest.bounds, other.bounds) {
            dest.bounds = Some(Aabb {
                min: a.min.min(b.min),
                max: a.max.max(b.max),
            });
        }
        dest.recognition = RecognitionStatus::Edited;
        self.features.retain(|f| f.id != absorb);
        self.operations.retain(|o| o.feature_id != absorb);
        Ok(())
    }

    /// Chains clicked in the view and not among the features yet.
    pub fn loose_picks(&self) -> impl Iterator<Item = &CamFeature> {
        self.features.iter().filter(|f| f.picked)
    }

    /// Clicked chains become features like the others.
    pub fn take_over_picks(&mut self, ids: &[FeatureId]) {
        self.features.iter_mut().filter(|f| ids.contains(&f.id)).for_each(|f| f.picked = false);
    }

    /// Takes features off the list; their operations must be gone already.
    pub fn remove_features(&mut self, ids: &[FeatureId]) {
        self.features.retain(|f| !ids.contains(&f.id));
        for s in &mut self.setups {
            s.feature_ids.retain(|f| !ids.contains(f));
        }
        self.machine_findings.retain(|f| !ids.contains(&f.feature_id));
        self.selected_features.retain(|f| !ids.contains(f));
        if self.selected_feature.is_some_and(|f| ids.contains(&f)) {
            self.selected_feature = None;
            self.selected_features.clear();
        }
    }

    pub fn split_feature_faces(
        &mut self,
        id: FeatureId,
        move_faces: &[FaceId],
    ) -> Result<FeatureId, String> {
        if move_faces.is_empty() {
            return Err(t!("engine.no_faces_to_split").into());
        }
        let src = self
            .feature_mut(id)
            .ok_or_else(|| t!("engine.feature_not_found").to_string())?;
        let remaining: Vec<FaceId> = src
            .face_ids
            .iter()
            .copied()
            .filter(|f| !move_faces.contains(f))
            .collect();
        if remaining.is_empty() {
            return Err(t!("engine.split_all_faces").into());
        }
        let moved: Vec<FaceId> = src
            .face_ids
            .iter()
            .copied()
            .filter(|f| move_faces.contains(f))
            .collect();
        if moved.is_empty() {
            return Err(t!("engine.faces_not_in_feature").into());
        }
        let kind = src.kind;
        let body_id = src.body_id;
        let orientation = src.orientation;
        let position = src.position;
        src.face_ids = remaining;
        src.recognition = RecognitionStatus::Edited;

        let new_id = FeatureId(self.ids.next());
        let mut neu = CamFeature {
            inner_contour: false,
            picked: false,
            drawn: None,
            step_thread: None,
            round_bottom_radius: None,
            flat_floor: false,
            wrap: None,
            id: new_id,
            kind,
            name: t!("engine.split_part_name", kind = kind.label()),
            body_id,
            face_ids: moved,
            edge_ids: Vec::new(),
            bounds: None,
            position,
            orientation,
            dimensions: Default::default(),
            confidence: 0.5,
            recognition: RecognitionStatus::Manual,
            machining: MachiningStatus::Pending,
            enabled: true,
            hole_kind: Default::default(),
            stable_key: String::new(),
            hole_steps: Vec::new(),
            island_face_ids: Vec::new(),
            boundary_polyline: Vec::new(),
            inner_boundary_polylines: Vec::new(),
            tilt_to_axis_deg: None,
            has_draft_walls: false,
            taper_angle_deg: None,
            counterbore_step: None,
            geometry_uncertain: false,
            covered_above: false,
            follow_lines: false,
            dimension_origin: crate::cam::feature::DimensionOrigin::Unknown,
            imported_dimension_origin: crate::cam::feature::DimensionOrigin::Unknown,
            imported_dimensions: None,
            chamfer: None,
        };
        neu.stable_key = format!("manual.{}", new_id.0);
        self.features.push(neu);
        self.selected_feature = Some(new_id);
        Ok(new_id)
    }

    /// Contour from a chain selection ([`crate::cam::feature_recognition::edge_chain`]):
    /// the same chain (stable key), or the other rim of the same walls, is the
    /// existing feature, else `make` builds it with a new id. Returns its id.
    pub fn add_chain_feature(
        &mut self,
        stable_key: &str,
        make: impl FnOnce(FeatureId) -> Result<CamFeature, String>,
    ) -> Result<FeatureId, String> {
        if let Some(i) = self.features.iter().position(|f| f.stable_key == stable_key) {
            // Saved before openings were told apart: the chain built again
            // on the other side replaces it (same id, its operations stay).
            let old = &self.features[i];
            if let Ok(mut neu) = make(old.id) {
                if neu.inner_contour != old.inner_contour {
                    (neu.enabled, neu.picked) = (old.enabled, old.picked);
                    self.features[i] = neu;
                }
            }
            return Ok(self.features[i].id);
        }
        let feat = make(FeatureId(self.ids.next()))?;
        // The other rim of walls picked before: the same contour.
        if let Some(f) = self.features.iter().find(|f| crate::cam::feature_recognition::edge_chain::same_cut(f, &feat)) {
            return Ok(f.id);
        }
        let id = feat.id;
        self.features.push(feat);
        Ok(id)
    }

    /// Fall A of Fasen: the edges of the marked features to be broken — an
    /// outer contour (part inside its outline, at its top) or a pocket (the
    /// opening: its floor outline lifted by the depth, part outside). A
    /// chamfer feature is kept as it is. The same source gives the same
    /// chamfer feature. Returns the chamfer features and the refused ones.
    pub fn chamfer_features_for(&mut self, marked: &[FeatureId]) -> (Vec<FeatureId>, Vec<Refusal>) {
        let mut out = Vec::new();
        let mut refused = Vec::new();
        for &fid in marked {
            let Some(src) = self.feature(fid).cloned() else {
                continue;
            };
            let (part_inside, lift) = match src.kind {
                FeatureKind::Chamfer => {
                    out.push(fid);
                    continue;
                }
                // An opening: a picked one has its outline at the top, a
                // recognised one on its floor.
                FeatureKind::Contour if src.inner_contour => (false, 0.0),
                FeatureKind::Contour if crate::cam::geometry_quality::is_inner_floor_contour(&src) => {
                    (false, src.dimensions.depth.max(0.0))
                }
                FeatureKind::Contour => (true, 0.0),
                FeatureKind::Pocket => (false, src.dimensions.depth.max(0.0)),
                k => {
                    refused.push(Refusal::new(&src.name, t!("engine.chamfer_only_contour_pocket", kind = k.label())));
                    continue;
                }
            };
            if src.boundary_polyline.len() < 3 {
                refused.push(Refusal::new(&src.name, t!("engine.no_edge_chain")));
                continue;
            }
            let key = format!("chamfer.{}", if src.stable_key.is_empty() { fid.0.to_string() } else { src.stable_key.clone() });
            let up = src.orientation.normalize_or_zero();
            let made = self.add_chain_feature(&key, |id| {
                let mut f = src.clone();
                f.id = id;
                f.kind = FeatureKind::Chamfer;
                f.name = t!("engine.chamfer_on", name = src.name);
                f.stable_key = key.clone();
                f.recognition = crate::cam::feature::RecognitionStatus::Manual;
                f.machining = MachiningStatus::Pending;
                f.boundary_polyline = src.boundary_polyline.iter().map(|p| *p + up * lift).collect();
                f.inner_boundary_polylines.clear();
                f.position = src.position + up * lift;
                f.chamfer = Some(crate::cam::feature::ChamferGeom {
                    part_inside,
                    model_width: None,
                    model_half_angle_deg: None,
                    open: false,
                });
                Ok(f)
            });
            match made {
                Ok(id) => out.push(id),
                Err(e) => refused.push(Refusal::new(&src.name, e)),
            }
        }
        (out, refused)
    }

    pub fn create_manual_feature(
        &mut self,
        kind: FeatureKind,
        body_id: crate::scene::object_id::BodyId,
        face_ids: Vec<FaceId>,
        edge_ids: Vec<EdgeId>,
        position: DVec3,
        orientation: DVec3,
    ) -> FeatureId {
        let id = FeatureId(self.ids.next());
        let mut f = CamFeature {
            inner_contour: false,
            picked: false,
            drawn: None,
            step_thread: None,
            round_bottom_radius: None,
            flat_floor: false,
            wrap: None,
            id,
            kind,
            name: t!("engine.manual_name", kind = kind.label()),
            body_id,
            face_ids,
            edge_ids,
            bounds: None,
            position,
            orientation: orientation.normalize_or_zero(),
            dimensions: Default::default(),
            confidence: 1.0,
            recognition: RecognitionStatus::Manual,
            machining: MachiningStatus::Pending,
            enabled: true,
            hole_kind: Default::default(),
            stable_key: format!("manual.{}", id.0),
            hole_steps: Vec::new(),
            island_face_ids: Vec::new(),
            boundary_polyline: Vec::new(),
            inner_boundary_polylines: Vec::new(),
            tilt_to_axis_deg: None,
            has_draft_walls: false,
            taper_angle_deg: None,
            counterbore_step: None,
            geometry_uncertain: false,
            covered_above: false,
            follow_lines: false,
            dimension_origin: crate::cam::feature::DimensionOrigin::Unknown,
            imported_dimension_origin: crate::cam::feature::DimensionOrigin::Unknown,
            imported_dimensions: None,
            chamfer: None,
        };
        let _ = &mut f;
        self.features.push(f);
        self.selected_feature = Some(id);
        id
    }

    pub fn toggle_face_selection(&mut self, face: FaceId) {
        if let Some(i) = self.selected_face_ids.iter().position(|f| *f == face) {
            self.selected_face_ids.remove(i);
        } else {
            self.selected_face_ids.push(face);
        }
    }

    // --- Setups ---

    pub fn add_setup(&mut self, name: impl Into<String>, frame: WcsFrame) -> SetupId {
        let id = SetupId(self.ids.next());
        let slot = WcsSlot::from_index(self.setups.len().min(5)).unwrap_or(WcsSlot::G54);
        self.wcs.frames[slot.index()] = frame;
        let setup = CamSetup::new(id, name, frame).with_slot(slot);
        self.setups.push(setup);
        self.selected_setup = Some(id);
        id
    }

    pub fn setup(&self, id: SetupId) -> Option<&CamSetup> {
        self.setups.iter().find(|s| s.id == id)
    }

    pub fn setup_mut(&mut self, id: SetupId) -> Option<&mut CamSetup> {
        self.setups.iter_mut().find(|s| s.id == id)
    }

    pub fn activate_setup_wcs(&mut self, id: SetupId) -> bool {
        let Some(s) = self.setup(id).cloned() else {
            return false;
        };
        self.wcs.active = s.wcs_slot;
        *self.wcs.frame_mut(s.wcs_slot) = s.frame;
        self.selected_setup = Some(id);
        true
    }

    // --- Planning ---

    #[cfg(test)]
    pub fn run_automatic_plan(&mut self, tools: &[CuttingToolSpec], origin_hint: DVec3) -> String {
        self.run_automatic_plan_with_stock(tools, origin_hint, None)
    }

    #[cfg(test)]
    pub fn run_automatic_plan_with_stock(
        &mut self,
        tools: &[CuttingToolSpec],
        origin_hint: DVec3,
        stock: Option<&StockBox>,
    ) -> String {
        self.run_automatic_plan_ex(tools, origin_hint, stock, None)
    }

    /// [`Self::run_automatic_plan_with_stock`] with the bodies' B-Rep
    /// (world pose): pockets that are certainly entered from outside need no
    /// helix room (2026-12-05).
    pub fn run_automatic_plan_ex(
        &mut self,
        tools: &[CuttingToolSpec],
        origin_hint: DVec3,
        stock: Option<&StockBox>,
        body_brep: Option<&std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>>,
    ) -> String {
        let done = self.auto_plan_job(tools, origin_hint, stock, body_brep).run(None);
        self.apply_auto_plan(done)
    }

    /// Owned inputs of an auto plan, to run on a worker thread (progress
    /// display); [`Self::apply_auto_plan`] takes its result.
    pub fn auto_plan_job(
        &self,
        tools: &[CuttingToolSpec],
        origin_hint: DVec3,
        stock: Option<&StockBox>,
        body_brep: Option<&std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>>,
    ) -> AutoPlanJob {
        AutoPlanJob {
            features: self.features.iter().filter(|f| !f.picked && !self.unmachined.contains(&f.body_id)).cloned().collect(),
            tools: tools.to_vec(),
            setups: self.setups.clone(),
            kinematics: self.machine_kinematics.clone(),
            center_drill: self.center_drill_first,
            origin_hint,
            stock: stock.cloned(),
            body_brep: body_brep.cloned(),
            reliefs: self.reliefs.clone(),
            ids: self.ids.clone(),
            reachable_only: false,
            rest: Vec::new(),
            parts: Vec::new(),
        }
    }

    /// Take a finished auto plan: operations, setups, findings, feature
    /// status, order. Returns the summary.
    pub fn apply_auto_plan(&mut self, done: AutoPlanDone) -> String {
        let AutoPlanDone { result, setups, ids, tools, stock, parts } = done;
        // Only some parts planned: what the others have stays as it is.
        let mut other = Vec::new();
        let mut other_findings = Vec::new();
        let order = self.operation_order.clone();
        if !parts.is_empty() {
            let planned = |id: FeatureId| self.feature(id).is_some_and(|f| parts.contains(&f.body_id));
            other = self.operations.iter().filter(|o| o.roughs_whole_part() || !planned(o.feature_id)).cloned().collect::<Vec<_>>();
            other_findings = self.machine_findings.iter().filter(|f| !planned(f.feature_id)).cloned().collect();
        }
        self.setups = setups;
        self.ids = ids;
        self.operations = result.operations;
        self.machine_findings = result.findings;
        let stepped = self.steps_for_slanted_faces(&tools, stock.as_ref());
        let first_new = self.operations.first().map(|o| o.id);
        if !parts.is_empty() {
            // Behind the ones there are, where the order is the user's.
            let last = other.iter().map(|o| o.sequence + 1).max().unwrap_or(0);
            for (i, o) in self.operations.iter_mut().enumerate() {
                o.sequence = last + i as u32;
            }
            self.operation_order = order.into_iter().filter(|id| other.iter().any(|o| o.id == *id)).chain(self.operations.iter().map(|o| o.id)).collect();
            self.operations.splice(0..0, other);
            self.machine_findings.splice(0..0, other_findings);
            for s in &mut self.setups {
                s.operation_ids.retain(|id| self.operations.iter().any(|o| o.id == *id));
            }
        }
        for feat in &mut self.features {
            if !feat.enabled {
                feat.machining = MachiningStatus::Skipped;
            } else if self.operations.iter().any(|o| o.feature_id == feat.id) {
                feat.machining = MachiningStatus::Planned;
            }
        }
        self.recompute_order();
        let first = if parts.is_empty() { self.operation_order.first().copied() } else { first_new };
        if first.is_some() {
            self.selected_operation = first;
        }
        let mut summary = result.summary;
        if !stepped.is_empty() {
            summary = format!("{summary} · {}", t!("engine.steps_in_plan", names = stepped.join(", ")));
        }
        let left = self.loose_picks().count();
        if left > 0 {
            summary = format!("{summary} · {}", t!("engine.picks_not_planned", n = left));
        }
        summary
    }

    /// Nothing picked: no feature marked, no face, no operation.
    pub fn clear_picks(&mut self) {
        self.selected_feature = None;
        self.selected_features.clear();
        self.selected_face_ids.clear();
        self.selected_operation = None;
    }

    /// M55 — the marked features: the multi selection when it contains the
    /// primary `selected_feature`, else just the primary (a plain selection
    /// set anywhere else collapses a stale multi selection).
    pub fn marked_features(&self) -> Vec<FeatureId> {
        match self.selected_feature {
            Some(p) if self.selected_features.contains(&p) => self.selected_features.clone(),
            Some(p) => vec![p],
            None => Vec::new(),
        }
    }

    /// M55 — plain selection of one feature (clears the multi selection).
    pub fn select_feature_only(&mut self, id: FeatureId) {
        self.selected_feature = Some(id);
        self.selected_features = vec![id];
    }

    /// M55 — Strg/Shift: add or remove `id` from the marked features. The
    /// primary becomes `id` when added, else the last remaining one.
    pub fn toggle_feature_mark(&mut self, id: FeatureId) {
        let mut marked = self.marked_features();
        if let Some(i) = marked.iter().position(|f| *f == id) {
            marked.remove(i);
            self.selected_feature = marked.last().copied();
        } else {
            marked.push(id);
            self.selected_feature = Some(id);
        }
        self.selected_features = marked;
    }

    /// M55 — auto plan for the marked features with the chosen main strategy.
    /// Operations of these features are replaced; all others stay. Strategies
    /// that do not fit a feature are refused with a reason (findings).
    /// 3D-Schlichten has no automatic roughing: one finishing operation each.
    #[cfg(test)]
    pub fn run_scoped_plan(
        &mut self,
        tools: &[CuttingToolSpec],
        origin_hint: DVec3,
        stock: Option<&StockBox>,
        features: &[FeatureId],
        strategy: OperationKind,
    ) -> String {
        self.run_scoped_plan_ex(tools, origin_hint, stock, features, strategy, None)
    }

    /// Kehlen nachfahren: one pass along the inner edges of each of these
    /// surfaces, beside the operations they have. An earlier one with the
    /// proposed ball is replaced; one with a tool chosen by hand and a copy
    /// stay, those with a finer tool after the new one.
    pub fn plan_pencil(
        &mut self,
        tools: &[CuttingToolSpec],
        features: &[FeatureId],
        body_brep: Option<&std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>>,
    ) -> String {
        use crate::cam::planning::automatic_planner as planner;
        let setup = self.selected_setup;
        let axis = setup.and_then(|s| self.setup(s)).map_or(DVec3::Z, |s| s.tool_axis());
        let parts = body_brep.map(crate::cam::planning::relief_detail::PartMaps::new);
        let (mut names, mut refused, mut replaced) = (Vec::new(), Vec::new(), 0);
        for &fid in features {
            let Some(feat) = self.feature(fid).cloned() else { continue };
            let d = crate::cam::strategy::evaluate_strategy(&feat, OperationKind::ThreeDFinishing, axis);
            if matches!(d.verdict, crate::cam::strategy::StrategyVerdict::Unsuitable) {
                refused.push(Refusal::new(&feat.name, d.messages.join(" · ")));
                continue;
            }
            let choice = planner::choose_finish_ball(tools, Some(&self.reliefs), parts.as_ref().map(|p| (p, axis)), &feat);
            let Some(ball) = planner::pencil_ball(tools, &choice, &feat).and_then(|id| tools.iter().find(|t| t.id == id)) else {
                let why = t!("planning.no_ball_mill", depth = format!("{:.1}", feat.dimensions.depth));
                refused.push(Refusal::new(&feat.name, why).advise(t!("planning.alt.add_ball_mill")));
                continue;
            };
            let old: Vec<OperationId> = self.operations.iter().filter(|o| o.feature_id == fid && o.pencil && o.runs_after.is_none() && o.tool_id == Some(ball.id)).map(|o| o.id).collect();
            self.operations.retain(|o| !old.contains(&o.id));
            for s in &mut self.setups {
                s.operation_ids.retain(|id| !old.contains(id));
            }
            if self.selected_operation.is_some_and(|id| old.contains(&id)) {
                self.selected_operation = None;
            }
            replaced += old.len();
            // Where the surface's finishing is, else in the selected setup.
            let setup = self.setups.iter().find(|s| self.operations.iter().any(|o| o.feature_id == fid && s.operation_ids.contains(&o.id))).map(|s| s.id).or(setup);
            let oid = self.add_operation(fid, OperationKind::ThreeDFinishing, Some(ball.id), setup);
            if let Some(op) = self.operations.iter_mut().find(|o| o.id == oid) {
                planner::as_pencil(op, &feat, ball);
            }
            let finer = |o: &CamOperation| {
                let t = o.tool_id.and_then(|id| tools.iter().find(|t| t.id == id));
                t.is_some_and(|t| t.engraving_cone().is_some() || t.diameter < ball.diameter - 1e-6)
            };
            for o in self.operations.iter_mut().filter(|o| o.id != oid && o.feature_id == fid && o.pencil) {
                if o.runs_after.is_some_and(|a| old.contains(&a)) || (o.runs_after.is_none() && finer(o)) {
                    o.runs_after = Some(oid);
                }
            }
            if let Some(f) = self.features.iter_mut().find(|f| f.id == fid) {
                f.machining = MachiningStatus::Planned;
            }
            names.push(feat.name);
        }
        self.recompute_order();
        let mut msg = t!("engine.scoped_plan_done", strategy = t!("planning.pencil_op"), n = names.len(), names = names.join(", "), replaced = replaced);
        if !refused.is_empty() {
            msg.push_str(&t!("engine.scoped_plan_refused", list = Refusal::list(&refused)));
        }
        self.last_refusals = refused;
        msg
    }

    /// Ecken nacharbeiten: the corners the cutters of each of these pockets and
    /// contours did not get into once more with a smaller one, beside the
    /// operations they have. An earlier one with the proposed cutter is
    /// replaced; one with a tool chosen by hand and a copy stay, those with a
    /// finer tool after the new one.
    pub fn plan_corners(&mut self, tools: &[CuttingToolSpec], all_tools: &[CuttingToolSpec], stock: Option<&StockBox>, features: &[FeatureId]) -> String {
        use crate::cam::planning::automatic_planner as planner;
        let (mut names, mut refused, mut replaced) = (Vec::new(), Vec::new(), 0);
        for &fid in features {
            let Some(feat) = self.feature(fid).cloned() else { continue };
            let before: Vec<CamOperation> = self
                .operation_order
                .iter()
                .filter_map(|id| self.operation(*id))
                .filter(|o| o.enabled && !o.corners && runs_along_outline(o, fid))
                .cloned()
                .collect();
            let d_of = |o: &CamOperation| o.tool_id.and_then(|id| all_tools.iter().find(|t| t.id == id)).map(|t| t.diameter);
            let (Some(last), Some(d)) = (before.last(), before.iter().filter_map(d_of).reduce(f64::min)) else {
                refused.push(Refusal::new(&feat.name, t!("planning.corners_nothing_before")).advise(t!("planning.alt.mill_before_corners")));
                continue;
            };
            let tool = match planner::corner_tool(tools, &feat, last, d, stock) {
                Ok(t) => t.clone(),
                Err(r) => {
                    refused.push(r);
                    continue;
                }
            };
            let old: Vec<OperationId> = self.operations.iter().filter(|o| o.feature_id == fid && o.corners && !o.reworks_before_wall() && o.runs_after.is_none() && o.tool_id == Some(tool.id)).map(|o| o.id).collect();
            self.operations.retain(|o| !old.contains(&o.id));
            for s in &mut self.setups {
                s.operation_ids.retain(|id| !old.contains(id));
            }
            if self.selected_operation.is_some_and(|id| old.contains(&id)) {
                self.selected_operation = None;
            }
            replaced += old.len();
            let setup = last.setup_id.or_else(|| self.setups.iter().find(|s| s.operation_ids.contains(&last.id)).map(|s| s.id)).or(self.selected_setup);
            let oid = self.add_operation(fid, last.kind, Some(tool.id), setup);
            if let Some(op) = self.operations.iter_mut().find(|o| o.id == oid) {
                planner::as_corners(op, &feat, &tool, last, d);
            }
            let finer = |o: &CamOperation| o.tool_id.and_then(|id| all_tools.iter().find(|t| t.id == id)).is_some_and(|t| t.diameter < tool.diameter - 1e-6);
            for o in self.operations.iter_mut().filter(|o| o.id != oid && o.feature_id == fid && o.corners) {
                if o.runs_after.is_some_and(|a| old.contains(&a)) || (o.runs_after.is_none() && finer(o)) {
                    o.runs_after = Some(oid);
                }
            }
            if let Some(f) = self.features.iter_mut().find(|f| f.id == fid) {
                f.machining = MachiningStatus::Planned;
            }
            names.push(feat.name);
        }
        self.recompute_order();
        let mut msg = t!("engine.scoped_plan_done", strategy = t!("planning.corners_op"), n = names.len(), names = names.join(", "), replaced = replaced);
        if !refused.is_empty() {
            msg.push_str(&t!("engine.scoped_plan_refused", list = Refusal::list(&refused)));
        }
        self.last_refusals = refused;
        msg
    }

    /// [`Self::run_scoped_plan`] with the bodies' B-Rep (see
    /// [`Self::run_automatic_plan_ex`]).
    pub fn run_scoped_plan_ex(
        &mut self,
        tools: &[CuttingToolSpec],
        origin_hint: DVec3,
        stock: Option<&StockBox>,
        features: &[FeatureId],
        strategy: OperationKind,
        body_brep: Option<&std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>>,
    ) -> String {
        if features.is_empty() {
            return t!("engine.mark_feature").into();
        }
        // Replace: drop the existing operations of the scoped features (a
        // thread replaces only a thread, a reaming only a reaming: the
        // drilling stays; a 3D roughing only a 3D roughing: the finishing
        // stays; a 3D finishing keeps the 3D roughing before it).
        let removed: Vec<OperationId> = self
            .operations
            .iter()
            .filter(|o| features.contains(&o.feature_id))
            .filter(|o| {
                !matches!(
                    strategy,
                    OperationKind::ThreadMilling | OperationKind::Reaming | OperationKind::ThreeDRoughing | OperationKind::Tapping | OperationKind::CenterDrilling
                ) || o.kind == strategy
            })
            // The 3D finishing follows a 3D roughing of the same surface.
            .filter(|o| !(strategy == OperationKind::ThreeDFinishing && matches!(o.kind, OperationKind::ThreeDRoughing | OperationKind::StepMilling)))
            // The roughing of the whole part only hangs on this feature.
            .filter(|o| !o.roughs_whole_part())
            // Kehlen nachfahren stands beside them: its own tile replaces it.
            .filter(|o| !o.pencil)
            // So does Ecken nacharbeiten, after a cut of its kind (the one
            // before „Wand schlichten“ goes with the pair it stands between).
            .filter(|o| !(o.corners && o.kind == strategy && !o.reworks_before_wall()))
            .map(|o| o.id)
            .collect();
        let before = PlanBefore {
            operations: self.operations.clone(),
            by_setup: self.setups.iter().map(|s| (s.id, s.operation_ids.clone())).collect(),
            selected: self.selected_operation,
            findings: self.machine_findings.clone(),
        };
        self.operations.retain(|o| !removed.contains(&o.id));
        for s in &mut self.setups {
            s.operation_ids.retain(|id| !removed.contains(id));
        }
        if self.selected_operation.is_some_and(|id| removed.contains(&id)) {
            self.selected_operation = None;
        }
        let names: Vec<String> = features
            .iter()
            .filter_map(|id| self.feature(*id).map(|f| f.name.clone()))
            .collect();
        let mut refused: Vec<Refusal> = Vec::new();
        let mut notes_extra: Vec<String> = Vec::new();
        let mut created = 0usize;
        if matches!(strategy, OperationKind::ThreeDRoughing | OperationKind::StepMilling) {
            // 3D-Schruppen: one roughing each with the roughing cutter that
            // suits best; no finishing added (the 3D-Schlichten tile does that).
            // Stufenfräsen: the same over a planar face, up to it.
            let setup = self.selected_setup;
            for &fid in features {
                if strategy == OperationKind::StepMilling {
                    let Some(f) = self.feature(fid) else { continue };
                    let axis = setup.and_then(|s| self.setup(s)).map(|s| s.tool_axis()).unwrap_or(DVec3::Z);
                    let fit = crate::cam::planning::automatic_planner::scoped_base_kind(f.kind, strategy).and_then(|_| {
                        let d = crate::cam::strategy::evaluate_strategy(f, strategy, axis);
                        if matches!(d.verdict, crate::cam::strategy::StrategyVerdict::Unsuitable) { Err(d.messages.join(" · ")) } else { Ok(()) }
                    });
                    if let Err(e) = fit {
                        refused.push(Refusal::new(&f.name, e));
                        continue;
                    }
                }
                let depth = match (stock, self.feature(fid).and_then(|f| f.bounds)) {
                    (Some(s), Some(b)) => (s.aabb.max.z - b.min.z).max(0.0),
                    _ => 0.0,
                };
                // Only the feature is cleared: a cutter that fits into it.
                let room = self.feature(fid).and_then(|f| {
                    let d = &f.dimensions;
                    matches!(f.kind, FeatureKind::Pocket | FeatureKind::Slot | FeatureKind::Hole)
                        .then(|| [d.primary, d.secondary].into_iter().filter(|v| *v > 0.0).reduce(f64::min))
                        .flatten()
                });
                let fitting: Vec<CuttingToolSpec> =
                    tools.iter().filter(|t| room.is_none_or(|w| t.diameter <= ROUGH_TOOL_SHARE * w)).cloned().collect();
                let pick = crate::cam::toolpath_gen::rough3d::pick_tool;
                let tool = pick(&fitting, depth).or_else(|| pick(tools, depth));
                let Some(tool) = tool else {
                    let name = self.feature(fid).map(|f| f.name.clone()).unwrap_or_default();
                    refused.push(Refusal::new(name.as_str(), t!("rough3d.no_tool")).advise(t!("planning.alt.add_mill")));
                    continue;
                };
                let region = self.feature(fid).map(|f| crate::cam::operations::RoughRegion::feature_only(f.kind)).unwrap_or_default();
                let oid = self.add_operation(fid, strategy, Some(tool.id), setup);
                if let Some(op) = self.operations.iter_mut().find(|o| o.id == oid) {
                    if strategy == OperationKind::StepMilling {
                        op.strategy_notes.push(t!("engine.steps_note").into());
                    } else {
                        op.rough_region = region;
                        op.strategy_notes.push(t!("engine.rough3d_note").into());
                    }
                }
                created += 1;
            }
        } else if strategy == OperationKind::SideFacing {
            // Seitenplanen: in the selected setup (its tool axis lies in the
            // face), with the end mill that reaches down the stock height.
            let setup = self.selected_setup;
            let axis = setup.and_then(|s| self.setup(s)).map(|s| s.tool_axis()).unwrap_or(DVec3::Z);
            let mills: Vec<CuttingToolSpec> = tools
                .iter()
                .filter(|t| {
                    matches!(
                        t.kind.normalize(t.corner_radius),
                        crate::cam::tool::ToolKind::EndMill | crate::cam::tool::ToolKind::BullNose
                    )
                })
                .cloned()
                .collect();
            for &fid in features {
                let Some(feat) = self.feature(fid) else { continue };
                // A planar face, parallel to the tool axis: else refused
                // (never an operation that cannot run).
                let fit = crate::cam::planning::automatic_planner::scoped_base_kind(feat.kind, strategy).and_then(|_| {
                    let d = crate::cam::strategy::evaluate_strategy(feat, strategy, axis);
                    if matches!(d.verdict, crate::cam::strategy::StrategyVerdict::Unsuitable) {
                        Err(d.messages.join(" · "))
                    } else {
                        Ok(())
                    }
                });
                if let Err(e) = fit {
                    refused.push(Refusal::new(&feat.name, e));
                    continue;
                }
                let depth = stock
                    .map(|s| crate::cam::toolpath_gen::side_facing::stock_height(s.of_body(feat.body_id), feat.position, axis))
                    .unwrap_or(0.0);
                let Some(tool) = crate::cam::toolpath_gen::rough3d::pick_tool(&mills, depth) else {
                    let name = self.feature(fid).map(|f| f.name.clone()).unwrap_or_default();
                    refused.push(Refusal::new(name.as_str(), t!("side_face.no_tool")).advise(t!("planning.alt.add_mill")));
                    continue;
                };
                // The flank must not run into the part beyond the face plane.
                let outermost = self.feature(fid).is_some_and(|f| {
                    let n = f.orientation - axis * f.orientation.dot(axis);
                    face_is_outermost_with_stock(f, n, &self.features, stock.map(|s| &s.of_body(f.body_id).aabb))
                });
                let oid = self.add_operation(fid, strategy, Some(tool.id), setup);
                if let Some(op) = self.operations.iter_mut().find(|o| o.id == oid) {
                    op.depth = depth;
                    if !outermost && op.feasibility != FeasibilityStatus::Infeasible {
                        op.feasibility = FeasibilityStatus::Infeasible;
                        op.strategy_notes.push(t!("side_face.not_outermost").into());
                    }
                }
                created += 1;
            }
        } else if matches!(strategy, OperationKind::Wrapping | OperationKind::MantleClearing | OperationKind::WrappedVCarving | OperationKind::WrappedEngraving) {
            // Abwickeln: about the machine's rotary axis, with the largest
            // end mill that gets through every stroke of the outline and
            // reaches the depth (none does: the smallest with a path);
            // V-Carving abgewickelt: the pointed tool the flat V-Carving
            // would take (full depth, engraving point, finer tip); Gravieren
            // abgewickelt: that one too, else the widest mill in its strokes.
            let setup = self.selected_setup;
            let up = self.wcs.frame(crate::cam::wcs::WcsSlot::G54).orientation * DVec3::Z;
            for &fid in features {
                let Some(feat) = self.feature(fid) else { continue };
                let fit = crate::cam::planning::automatic_planner::scoped_base_kind(feat.kind, strategy)
                    .and_then(|_| {
                        let d = crate::cam::strategy::evaluate_strategy(feat, strategy, up);
                        if matches!(d.verdict, crate::cam::strategy::StrategyVerdict::Unsuitable) {
                            Err(d.messages.join(" · "))
                        } else {
                            Ok(())
                        }
                    })
                    .and_then(|_| self.wrap_job(feat, stock));
                let job = match fit {
                    Ok(j) => j,
                    Err(e) => {
                        refused.push(Refusal::new(&feat.name, e));
                        continue;
                    }
                };
                // A mantle open at an end: the tool may be wider than it is long,
                // not wider than the shaft.
                let width = match feat.wrap.as_ref() {
                    Some(g) if g.mantle.is_some_and(|m| m.0 || m.1) => 1.8 * g.floor_radius,
                    _ => feat.dimensions.primary.min(feat.dimensions.secondary),
                };
                let depth = feat.dimensions.depth;
                let span = stock.map(|s| stock_along(s, &job.axis));
                let room = crate::cam::holder_room::Obstacles::new(&job, self.chuck_outline.as_ref(), span, crate::cam::holder_room::outline_span(&job));
                let held = |t: &CuttingToolSpec| room.cleared_by(t, &crate::cam::holder_room::mantle_tips(&job, 0.5 * t.diameter, span));
                use crate::cam::wrap::WrapFit;
                let mut fits: std::collections::HashMap<u64, WrapFit> = Default::default();
                let mut fit = |t: &CuttingToolSpec| match strategy {
                    OperationKind::Wrapping => *fits.entry(t.diameter.to_bits()).or_insert_with(|| crate::cam::wrap::wrap_fit(&job, 0.5 * t.diameter)),
                    _ => WrapFit::All,
                };
                let engrave = strategy == OperationKind::WrappedEngraving;
                let along = |t: &CuttingToolSpec| match feat.wrap.as_ref() {
                    Some(_) if feat.follow_lines => Some(depth),
                    g => g.and_then(|g| crate::cam::engraving_tool::wrapped_depth(t, g).ok()),
                };
                let tool = if engrave && feat.follow_lines {
                    // The lines of a drawing: as the flat Gravieren takes it.
                    tools
                        .iter()
                        .filter(|t| t.reach_depth() + 1e-6 >= depth)
                        .filter_map(|t| crate::cam::engraving_tool::line_rank(t, depth).map(|r| (t, held(t), r)))
                        .max_by(|(a, ha, ra), (b, hb, rb)| ha.cmp(hb).then(ra.total_cmp(rb)).then(b.id.0.cmp(&a.id.0)))
                        .map(|(t, h, _)| (t, h))
                } else if strategy == OperationKind::WrappedVCarving || engrave {
                    // Flanks read from a mesh: the angle nearest to theirs
                    // (the V cut as it is) among those reaching the depth.
                    let flank = feat.wrap.as_ref().and_then(|g| g.flank_deg);
                    let off = |t: &CuttingToolSpec| match (flank, t.engraving_cone()) {
                        (Some(f), Some((_, k))) => (2.0 * k.atan().to_degrees() - f).abs().round(),
                        _ => 0.0,
                    };
                    let full = |t: &CuttingToolSpec| crate::cam::engraving_tool::vcarve_depth(t, depth).is_ok_and(|d| d >= depth - 1e-6);
                    tools
                        .iter()
                        .filter_map(|t| crate::cam::engraving_tool::vcarve_rank(t, depth).map(|r| (t, r)))
                        .filter(|(t, _)| t.reach_depth() + 1e-6 >= crate::cam::engraving_tool::vcarve_depth(t, depth).unwrap_or(0.0))
                        .filter(|(t, _)| !engrave || along(t).is_some())
                        .map(|(t, r)| (t, held(t), full(t), off(t), r))
                        .max_by(|(a, ha, fa, oa, ra), (b, hb, fb, ob, rb)| {
                            ha.cmp(hb).then(fa.cmp(fb)).then(ob.total_cmp(oa)).then(ra.total_cmp(rb)).then(b.id.0.cmp(&a.id.0))
                        })
                        .map(|(t, h, ..)| (t, h))
                        .or_else(|| {
                            let mill = |t: &&CuttingToolSpec| matches!(t.kind.normalize(t.corner_radius), crate::cam::tool::ToolKind::EndMill | crate::cam::tool::ToolKind::BallMill);
                            tools
                                .iter()
                                .filter(|t| engrave && mill(t) && along(t).is_some_and(|d| t.reach_depth() + 1e-6 >= d))
                                .map(|t| (t, held(t)))
                                .max_by(|(a, ha), (b, hb)| ha.cmp(hb).then(by_work(a, b)).then(a.diameter.total_cmp(&b.diameter)).then(b.id.0.cmp(&a.id.0)))
                        })
                } else {
                    tools
                        .iter()
                        .filter(|t| t.kind.normalize(t.corner_radius) == crate::cam::tool::ToolKind::EndMill)
                        .filter(|t| t.diameter <= width + 1e-6 && t.reach_depth() + 1e-6 >= depth)
                        .map(|t| (t, held(t), fit(t)))
                        .filter(|(.., f)| *f != WrapFit::No)
                        // One whose holder passes chuck and stock first; same Ø:
                        // the lowest T number.
                        .max_by(|(a, ha, fa), (b, hb, fb)| {
                            let wide = a.diameter.total_cmp(&b.diameter);
                            let wide = if *fa == WrapFit::Part { wide.reverse() } else { wide };
                            ha.cmp(hb).then(fa.cmp(fb)).then(by_work(a, b)).then(wide).then(b.id.0.cmp(&a.id.0))
                        })
                        .map(|(t, h, _)| (t, h))
                };
                let Some((tool, held)) = tool else {
                    let why = if strategy == OperationKind::WrappedVCarving || engrave {
                        Refusal {
                            brief: Some(t!("wrap.no_vcarve_tool_brief").into()),
                            ..Refusal::new(&feat.name, t!("wrap.no_vcarve_tool")).advise(t!("wrap.add_vcarve_tool"))
                        }
                    } else {
                        // Rounded down: a tool of that Ø has a path.
                        let w = if strategy == OperationKind::Wrapping { width.min(crate::cam::wrap::widest_stroke(&job)) } else { width };
                        Refusal::new(&feat.name, t!("wrap.no_tool", w = format!("{:.1}", (w * 10.0 + 1e-6).floor() / 10.0), depth = format!("{depth:.1}"))).advise(t!("wrap.add_mill"))
                    };
                    refused.push(why);
                    continue;
                };
                let tid = tool.id;
                let tight = (!held).then(|| t!("wrap.holder_tight", tool = tool.name));
                let even = along(tool).filter(|_| engrave);
                let partly = (fit(tool) == WrapFit::Part).then(|| t!("wrap.partly", d = format!("{:.1}", tool.diameter)));
                let oid = self.add_operation(fid, strategy, Some(tid), setup);
                // The spindle axis: the rotary axis turns each point under it.
                if let Some(op) = self.operations.iter_mut().find(|o| o.id == oid) {
                    op.approach = up.normalize();
                    op.depth = even.unwrap_or(op.depth);
                    op.strategy_notes.extend(tight);
                    op.strategy_notes.extend(partly);
                }
                created += 1;
            }
        } else if strategy == OperationKind::ProfileTurning {
            // Profil drehfräsen: roughing with the largest end mill up to
            // Ø16 that reaches, finishing with the largest ball mill that
            // leaves little on the profile.
            let setup = self.selected_setup;
            let up = self.wcs.frame(crate::cam::wcs::WcsSlot::G54).orientation * DVec3::Z;
            for &fid in features {
                let Some(feat) = self.feature(fid) else { continue };
                let job = crate::cam::planning::automatic_planner::scoped_base_kind(feat.kind, strategy).and_then(|_| {
                    let d = crate::cam::strategy::evaluate_strategy(feat, strategy, up);
                    if matches!(d.verdict, crate::cam::strategy::StrategyVerdict::Unsuitable) {
                        return Err(d.messages.join(" · "));
                    }
                    self.wrap_job(feat, stock)
                });
                let field = job.and_then(|j| {
                    let f = crate::cam::turning::Field::new(&j).map_err(|_| t!("strategy.turning.no_profile").to_string())?;
                    let room = crate::cam::holder_room::Obstacles::new(&j, self.chuck_outline.as_ref(), stock.map(|s| stock_along(s, &j.axis)), f.span());
                    Ok((f, room))
                });
                let (field, room) = match field {
                    Ok(f) => f,
                    Err(e) => {
                        refused.push(Refusal::new(&feat.name, e));
                        continue;
                    }
                };
                let name = feat.name.clone();
                let (rough, finish) = crate::cam::turning::pick_tools(&field, &room, tools);
                let Some(rough) = rough else {
                    refused.push(Refusal::new(name.as_str(), t!("turning.no_rough_tool")).advise(t!("planning.alt.add_mill")));
                    continue;
                };
                for (tool, rf) in [(Some(rough), crate::cam::operations::RoughFinish::Rough), (finish, crate::cam::operations::RoughFinish::Finish)] {
                    let Some(tool) = tool else {
                        refused.push(Refusal::new(name.as_str(), t!("turning.no_finish_tool")).advise(t!("planning.alt.add_ball_mill")));
                        continue;
                    };
                    let tight = (!tool.1).then(|| t!("wrap.holder_tight", tool = tool.0.name));
                    let oid = self.add_operation(fid, strategy, Some(tool.0.id), setup);
                    if let Some(op) = self.operations.iter_mut().find(|o| o.id == oid) {
                        op.strategy_notes.extend(tight);
                        let d = crate::cam::operations::turning_defaults(op.id, fid, rf);
                        (op.name, op.rough_finish, op.stepdown, op.stepover, op.floor_allowance) = (d.name, d.rough_finish, d.stepdown, d.stepover, d.floor_allowance);
                        op.approach = up.normalize();
                    }
                    created += 1;
                }
            }
        } else if strategy == OperationKind::TubeEnd {
            // Rohrende fräsen: the widest end mill up to Ø8 and a quarter of
            // the tube whose flutes go through the wall and that leaves no
            // more at the end than the finest one; none so thin: the smallest.
            let setup = self.selected_setup;
            let up = self.wcs.frame(crate::cam::wcs::WcsSlot::G54).orientation * DVec3::Z;
            for &fid in features {
                let Some(feat) = self.feature(fid) else { continue };
                let job = crate::cam::planning::automatic_planner::scoped_base_kind(feat.kind, strategy).and_then(|_| {
                    let d = crate::cam::strategy::evaluate_strategy(feat, strategy, up);
                    if matches!(d.verdict, crate::cam::strategy::StrategyVerdict::Unsuitable) {
                        return Err(d.messages.join(" · "));
                    }
                    self.wrap_job(feat, stock)
                });
                let job = match job {
                    Ok(j) => j,
                    Err(e) => {
                        refused.push(Refusal::new(&feat.name, e));
                        continue;
                    }
                };
                let span = stock.map(|s| stock_along(s, &job.axis));
                let room = crate::cam::holder_room::Obstacles::new(&job, self.chuck_outline.as_ref(), span, crate::cam::holder_room::outline_span(&job));
                let depth = feat.dimensions.depth;
                /// More than the finest cutter leaves that counts as the same [mm].
                const SAME_MM: f64 = 0.1;
                let fits: Vec<(&CuttingToolSpec, bool, f64)> = tools
                    .iter()
                    .filter(|t| t.kind.normalize(t.corner_radius) == crate::cam::tool::ToolKind::EndMill && t.reach_depth() + 1e-6 >= depth)
                    .filter_map(|t| {
                        let p = crate::cam::tube_end::TubePlan::new(&job, (0.5 * t.diameter).max(0.1)).ok()?;
                        Some((t, room.cleared_by(t, &p.tips()), p.left.0.max(p.left.1)))
                    })
                    .collect();
                let widest = 8.0f64.min(0.5 * job.geom.outer_radius);
                let least = fits.iter().filter(|f| f.0.diameter <= widest + 1e-6).map(|f| f.2).fold(f64::INFINITY, f64::min);
                let tool = fits
                    .iter()
                    .filter(|f| f.0.diameter <= widest + 1e-6 && f.2 <= least + SAME_MM)
                    .max_by(|a, b| a.1.cmp(&b.1).then(by_work(a.0, b.0)).then(a.0.diameter.total_cmp(&b.0.diameter)).then(b.0.id.0.cmp(&a.0.id.0)))
                    .or_else(|| fits.iter().max_by(|a, b| a.1.cmp(&b.1).then(by_work(a.0, b.0)).then(b.0.diameter.total_cmp(&a.0.diameter)).then(b.0.id.0.cmp(&a.0.id.0))));
                let Some(&(tool, held, _)) = tool else {
                    refused.push(Refusal::new(&feat.name, t!("tube_end.no_tool", depth = format!("{depth:.1}"))).advise(t!("wrap.add_mill")));
                    continue;
                };
                let tight = (!held).then(|| t!("wrap.holder_tight", tool = tool.name));
                let tid = tool.id;
                let oid = self.add_operation(fid, strategy, Some(tid), setup);
                if let Some(op) = self.operations.iter_mut().find(|o| o.id == oid) {
                    op.approach = up.normalize();
                    op.strategy_notes.extend(tight);
                }
                created += 1;
            }
        } else if strategy == OperationKind::RotaryMesh {
            // Rundum 3D: roughing with the largest end mill up to Ø16 (and
            // 40 % of the part's diameter) whose flutes reach from the stock
            // to the part's deepest point; finishing with the largest ball
            // mill up to a tenth of the part's diameter (at least Ø1),
            // else the smallest.
            let setup = self.selected_setup;
            let up = self.wcs.frame(crate::cam::wcs::WcsSlot::G54).orientation * DVec3::Z;
            for &fid in features {
                let Some(feat) = self.feature(fid) else { continue };
                let job = crate::cam::planning::automatic_planner::scoped_base_kind(feat.kind, strategy).and_then(|_| {
                    let d = crate::cam::strategy::evaluate_strategy(feat, strategy, up);
                    if matches!(d.verdict, crate::cam::strategy::StrategyVerdict::Unsuitable) {
                        return Err(d.messages.join(" · "));
                    }
                    self.wrap_job(feat, stock)
                });
                let job = match job {
                    Ok(j) => j,
                    Err(e) => {
                        refused.push(Refusal::new(&feat.name, e));
                        continue;
                    }
                };
                use crate::cam::tool::ToolKind as K;
                let (floor, outer) = (job.geom.floor_radius, job.geom.outer_radius);
                let depth = job.clear_radius() - floor;
                let reaches = |t: &&CuttingToolSpec| t.usable_depth() + 1e-6 >= depth && crate::cam::turning::Cutter::of(t).is_some();
                // One whose holder passes chuck and jaws (and the stock
                // beside the cut) first, as in Profil drehfräsen.
                let span = stock.map(|s| stock_along(s, &job.axis));
                let room = crate::cam::holder_room::Obstacles::new(&job, self.chuck_outline.as_ref(), span, crate::cam::holder_room::outline_span(&job));
                let held = |t: &CuttingToolSpec| room.cleared_by(t, &crate::cam::holder_room::mantle_tips(&job, 0.5 * t.diameter, span));
                let better = |a: &(&CuttingToolSpec, bool), b: &(&CuttingToolSpec, bool)| a.1.cmp(&b.1).then(by_work(a.0, b.0)).then(a.0.diameter.total_cmp(&b.0.diameter)).then(b.0.id.0.cmp(&a.0.id.0));
                let rough = tools
                    .iter()
                    .filter(|t| matches!(t.kind.normalize(t.corner_radius), K::EndMill | K::BullNose))
                    .filter(|t| t.diameter <= 16.0f64.min(0.8 * outer) + 1e-6)
                    .filter(reaches)
                    .map(|t| (t, held(t)))
                    .max_by(better);
                let balls: Vec<(&CuttingToolSpec, bool)> = tools.iter().filter(|t| t.kind.normalize(t.corner_radius) == K::BallMill).filter(reaches).map(|t| (t, held(t))).collect();
                let finish = balls
                    .iter()
                    .copied()
                    .filter(|t| t.0.diameter <= (0.2 * outer).max(1.0) + 1e-6)
                    .max_by(better)
                    .filter(|t| t.1 || balls.iter().all(|b| !b.1))
                    .or_else(|| balls.iter().copied().max_by(|a, b| a.1.cmp(&b.1).then(by_work(a.0, b.0)).then(b.0.diameter.total_cmp(&a.0.diameter)).then(b.0.id.0.cmp(&a.0.id.0))));
                let name = feat.name.clone();
                // No stock over the part (the bar is the stock): nothing to
                // rough, the finishing alone.
                let stock_over = job.clear_radius() > outer + ROUND_MESH_STOCK_OVER_MM;
                let rough = match rough {
                    Some(r) if stock_over => Some(r),
                    Some(_) => {
                        notes_extra.push(t!("round_mesh.no_stock_over", name = name));
                        None
                    }
                    None if stock_over => {
                        refused.push(Refusal::new(name.as_str(), t!("round_mesh.no_rough_tool")).advise(t!("planning.alt.add_mill")));
                        continue;
                    }
                    None => None,
                };
                let ops = [(rough, crate::cam::operations::RoughFinish::Rough), (finish, crate::cam::operations::RoughFinish::Finish)];
                for (tool, rf) in ops.into_iter().filter(|(t, rf)| t.is_some() || *rf == crate::cam::operations::RoughFinish::Finish) {
                    let Some(tool) = tool else {
                        refused.push(Refusal::new(name.as_str(), t!("round_mesh.no_finish_tool")).advise(t!("planning.alt.add_ball_mill")));
                        continue;
                    };
                    // A holder that does not pass: the path keeps it off
                    // (and says so), no refusal.
                    let oid = self.add_operation(fid, strategy, Some(tool.0.id), setup);
                    if let Some(op) = self.operations.iter_mut().find(|o| o.id == oid) {
                        let d = crate::cam::operations::round_mesh_defaults(op.id, fid, rf);
                        (op.name, op.rough_finish, op.stepdown, op.stepover, op.floor_allowance) = (d.name, d.rough_finish, d.stepdown, d.stepover, d.floor_allowance);
                        op.approach = up.normalize();
                    }
                    created += 1;
                }
            }
        } else if strategy == OperationKind::ThreeDFinishing {
            let setup = self.selected_setup;
            let axis = setup.and_then(|s| self.setup(s)).map_or(DVec3::Z, |s| s.tool_axis());
            let parts = body_brep.map(crate::cam::planning::relief_detail::PartMaps::new);
            for &fid in features {
                use crate::cam::planning::automatic_planner as planner;
                let Some(feat) = self.feature(fid).cloned() else { continue };
                let relief = crate::cam::feature_recognition::freeform::is_relief(&feat);
                let faceted = crate::cam::feature_recognition::freeform::is_faceted(&feat);
                // The ball as the Auto-Plan takes it (without one the
                // operation never got a path and did not say why).
                let choice = planner::choose_finish_ball(tools, Some(&self.reliefs), parts.as_ref().map(|p| (p, axis)), &feat);
                let spec = |id: ToolId| tools.iter().find(|t| t.id == id);
                let Some(ball) = choice.ball.and_then(spec) else {
                    let why = t!("planning.no_ball_mill", depth = format!("{:.1}", feat.dimensions.depth));
                    refused.push(Refusal::new(&feat.name, why).advise(t!("planning.alt.add_ball_mill")));
                    continue;
                };
                let oid = self.add_operation(fid, strategy, Some(ball.id), setup);
                if let Some(op) = self.operations.iter_mut().find(|o| o.id == oid) {
                    planner::apply_tool_defaults(op, ball);
                    op.rough_finish = crate::cam::operations::RoughFinish::Finish;
                    op.strategy_notes = vec![
                        if relief { t!("engine.finish3d_relief_note") } else if faceted { t!("engine.finish3d_faceted_note") } else { t!("engine.finish3d_note") }.into(),
                        t!("engine.finish3d_no_roughing").into(),
                    ];
                    op.strategy_notes.extend(choice.note);
                }
                created += 1;
                if let Some((tool, note)) = choice.rest.and_then(|(id, note)| Some((spec(id)?, note))) {
                    let oid = self.add_operation(fid, strategy, Some(tool.id), setup);
                    if let Some(op) = self.operations.iter_mut().find(|o| o.id == oid) {
                        planner::as_rest_finishing(op, &feat, tool, note);
                    }
                    created += 1;
                }
            }
        } else {
            let scope = crate::cam::planning::PlanScope {
                features: features.to_vec(),
                strategy,
            };
            let result = plan_automatic(
                AutoPlanInput {
                    body_brep,
                    reliefs: Some(&self.reliefs),
                    kinematics: &self.machine_kinematics,
                    features: &self.features,
                    tools,
                    setups: &mut self.setups,
                    origin_hint,
                    stock,
                    scope: Some(&scope),
                    progress: None,
                    center_drill: self.center_drill_first,
                    reachable_only: false,
                },
                &mut self.ids,
            );
            created = result.operations.len();
            refused = result
                .findings
                .iter()
                .filter(|f| f.blocked)
                .map(|f| Refusal { advice: f.alternatives.clone(), ..Refusal::new(&f.feature_name, &f.reason) })
                .collect();
            // Findings of these features are replaced, others stay.
            self.machine_findings.retain(|f| !features.contains(&f.feature_id));
            self.machine_findings.extend(result.findings);
            self.operations.extend(result.operations);
            // A slanted face the machine cannot tilt to: in stairs.
            let stepped = self.steps_for_slanted_faces(tools, stock);
            if !stepped.is_empty() {
                refused.retain(|r| !stepped.contains(&r.feature));
                notes_extra.push(t!("engine.steps_instead", strategy = strategy.label(), names = stepped.join(", ")));
            }
        }
        let kept = self.keep_where_refused(before, &removed, features);
        for feat in &mut self.features {
            if features.contains(&feat.id)
                && self.operations.iter().any(|o| o.feature_id == feat.id)
            {
                feat.machining = MachiningStatus::Planned;
            }
        }
        self.recompute_order();
        let mut msg = t!(
            "engine.scoped_plan_done",
            strategy = strategy.label(),
            n = created,
            names = names.join(", "),
            replaced = removed.len() - kept
        );
        if !refused.is_empty() {
            msg.push_str(&t!("engine.scoped_plan_refused", list = Refusal::list(&refused)));
        }
        for n in notes_extra {
            msg.push_str(" · ");
            msg.push_str(&n);
        }
        self.last_refusals = refused;
        msg
    }

    /// A strategy refused for a feature replaces nothing there: its removed
    /// operations come back as they were, at their place, with the findings
    /// of the feature. Returns how many.
    fn keep_where_refused(&mut self, before: PlanBefore, removed: &[OperationId], features: &[FeatureId]) -> usize {
        let was = |id: OperationId| before.operations.iter().position(|o| o.id == id);
        let kept: Vec<FeatureId> = features
            .iter()
            .copied()
            .filter(|f| before.operations.iter().any(|o| o.feature_id == *f && removed.contains(&o.id)))
            .filter(|f| !self.operations.iter().any(|o| o.feature_id == *f && was(o.id).is_none()))
            .collect();
        if kept.is_empty() {
            return 0;
        }
        let back: Vec<CamOperation> =
            before.operations.iter().filter(|o| removed.contains(&o.id) && kept.contains(&o.feature_id)).cloned().collect();
        let ids: Vec<OperationId> = back.iter().map(|o| o.id).collect();
        self.operations.extend(back);
        self.operations.sort_by_key(|o| was(o.id).unwrap_or(usize::MAX));
        for (sid, list) in &before.by_setup {
            let Some(s) = self.setups.iter_mut().find(|s| s.id == *sid) else { continue };
            s.operation_ids.extend(list.iter().filter(|id| ids.contains(id)));
            s.operation_ids.sort_by_key(|id| list.iter().position(|o| o == id).unwrap_or(usize::MAX));
        }
        if self.selected_operation.is_none() {
            self.selected_operation = before.selected.filter(|id| ids.contains(id));
        }
        self.machine_findings.retain(|f| !kept.contains(&f.feature_id));
        self.machine_findings.extend(before.findings.into_iter().filter(|f| kept.contains(&f.feature_id)));
        ids.len()
    }

    /// Stufenfräsen instead of Planfräsen / Stock-Räumen / Adaptiv on a
    /// planar face that stands slanted to its setup's spindle (the machine
    /// cannot tilt to it: the operation was planned along the face normal
    /// with a tilted spindle). The face's 2.5D operations are replaced by
    /// one Stufenfräsen with the roughing cutter that reaches it; the
    /// planner's refusal for the face goes. Returns the faces' names.
    pub fn steps_for_slanted_faces(&mut self, tools: &[CuttingToolSpec], stock: Option<&StockBox>) -> Vec<String> {
        use crate::cam::feature::FeatureKind;
        #[cfg(test)]
        if self.keep_tilted {
            return Vec::new();
        }
        let tilted: Vec<(FeatureId, Option<SetupId>, OperationKind, f64)> = self
            .operations
            .iter()
            .filter(|o| matches!(o.kind, OperationKind::FaceMilling | OperationKind::StockClearing | OperationKind::AdaptiveClearing))
            .filter_map(|o| {
                let f = self.feature(o.feature_id).filter(|f| f.kind == FeatureKind::PlanarFace)?;
                let axis = o.setup_id.and_then(|s| self.setup(s)).map(|s| s.tool_axis()).unwrap_or(DVec3::Z).normalize_or_zero();
                let tilt = o.approach.normalize_or_zero().dot(axis).clamp(-1.0, 1.0).acos().to_degrees();
                if tilt < 1.0 {
                    return None;
                }
                let d = crate::cam::strategy::evaluate_strategy(f, OperationKind::StepMilling, axis);
                (!matches!(d.verdict, crate::cam::strategy::StrategyVerdict::Unsuitable)).then_some((f.id, o.setup_id, o.kind, tilt))
            })
            .collect();
        let mut names = Vec::new();
        let mut done: Vec<FeatureId> = Vec::new();
        for (fid, setup, old, tilt) in tilted {
            if done.contains(&fid) {
                continue;
            }
            done.push(fid);
            let Some(feat) = self.feature(fid).cloned() else { continue };
            let depth = match (stock, feat.bounds) {
                (Some(s), Some(b)) => (s.aabb.max.z - b.min.z).max(0.0),
                _ => 0.0,
            };
            let Some(tool) = crate::cam::toolpath_gen::rough3d::pick_tool(tools, depth) else { continue };
            let tool = tool.id;
            let gone: Vec<OperationId> = self
                .operations
                .iter()
                .filter(|o| o.feature_id == fid)
                .filter(|o| matches!(o.kind, OperationKind::FaceMilling | OperationKind::StockClearing | OperationKind::AdaptiveClearing))
                .map(|o| o.id)
                .collect();
            self.operations.retain(|o| !gone.contains(&o.id));
            for s in &mut self.setups {
                s.operation_ids.retain(|id| !gone.contains(id));
            }
            let oid = self.add_operation(fid, OperationKind::StepMilling, Some(tool), setup);
            if let Some(op) = self.operation_mut(oid) {
                op.strategy_notes.push(t!("engine.steps_note").into());
                op.strategy_notes.push(t!("engine.steps_auto", strategy = old.label(), tilt = format!("{tilt:.1}")));
            }
            // The steps stand on the face: a 3D finishing with a ball
            // follows them, on this face only.
            use crate::cam::planning::automatic_planner as planner;
            let choice = planner::choose_finish_ball(tools, Some(&self.reliefs), None, &feat);
            if let Some(ball) = choice.ball.and_then(|id| tools.iter().find(|t| t.id == id)) {
                let oid = self.add_operation(fid, OperationKind::ThreeDFinishing, Some(ball.id), setup);
                if let Some(op) = self.operation_mut(oid) {
                    planner::apply_tool_defaults(op, ball);
                    op.rough_finish = crate::cam::operations::RoughFinish::Finish;
                    op.strategy_notes = vec![t!("engine.steps_finish_note").into()];
                    op.strategy_notes.extend(choice.note);
                }
            }
            self.machine_findings.retain(|f| f.feature_id != fid || f.from_path);
            names.push(feat.name.clone());
        }
        if !names.is_empty() {
            self.recompute_order();
        }
        names
    }

    /// 3D-Schruppen of the whole part: the stock around it, down to its
    /// lowest point; replaces the one planned before in this setup. Needs no
    /// marked feature: it hangs on one the spindle reaches (the outer contour
    /// first, else the largest one).
    pub fn plan_part_roughing(&mut self, tools: &[CuttingToolSpec], stock: &StockBox) -> Result<String, String> {
        let setup = self.selected_setup;
        let axis = setup.and_then(|s| self.setup(s)).map(|s| s.tool_axis()).unwrap_or(DVec3::Z);
        let size = |f: &CamFeature| f.bounds.map_or(0.0, |b| (b.max.x - b.min.x) * (b.max.y - b.min.y));
        let holder = self
            .features
            .iter()
            .filter(|f| f.bounds.is_some())
            .filter(|f| {
                let d = crate::cam::strategy::evaluate_strategy(f, OperationKind::ThreeDRoughing, axis);
                !matches!(d.verdict, crate::cam::strategy::StrategyVerdict::Unsuitable)
            })
            .max_by(|a, b| a.is_outer_part_contour().cmp(&b.is_outer_part_contour()).then(size(a).total_cmp(&size(b))))
            .ok_or_else(|| t!("rough3d.no_holder").to_string())?;
        let (fid, body) = (holder.id, holder.body_id);
        let low = self
            .features
            .iter()
            .filter(|f| f.body_id == body)
            .filter_map(|f| f.bounds)
            .map(|b| b.min.z)
            .fold(f64::INFINITY, f64::min);
        let tool = crate::cam::toolpath_gen::rough3d::pick_tool(tools, (stock.aabb.max.z - low).max(0.0))
            .ok_or_else(|| t!("rough3d.no_tool").to_string())?
            .id;
        let gone: Vec<OperationId> =
            self.operations.iter().filter(|o| o.roughs_whole_part() && o.setup_id == setup).map(|o| o.id).collect();
        self.operations.retain(|o| !gone.contains(&o.id));
        for s in &mut self.setups {
            s.operation_ids.retain(|id| !gone.contains(id));
        }
        let oid = self.add_operation(fid, OperationKind::ThreeDRoughing, Some(tool), setup);
        if let Some(op) = self.operation_mut(oid) {
            op.rough_region = crate::cam::operations::RoughRegion::Part;
            op.name = t!("rough3d.part_name").into();
            op.strategy_notes.push(t!("rough3d.part_note").into());
        }
        // Before everything else: the order again with its area set.
        self.recompute_order();
        Ok(t!("rough3d.part_planned", replaced = gone.len()).to_string())
    }

    /// Operations on the part's outer contour (they come after drilling).
    fn outer_contour_ops(&self) -> std::collections::HashSet<OperationId> {
        self.operations
            .iter()
            .filter(|o| self.feature(o.feature_id).is_some_and(|f| f.is_outer_part_contour()))
            .map(|o| o.id)
            .collect()
    }

    /// (drill, pocket) operation pairs of bores on that pocket's wall.
    fn wall_bore_pairs(&self) -> Vec<(OperationId, OperationId)> {
        let mut out = Vec::new();
        for d in self.operations.iter().filter(|o| o.kind == OperationKind::Drilling) {
            for p in self.operations.iter().filter(|o| o.kind == OperationKind::PocketMilling) {
                if self.drill_before_pocket(d, p) {
                    out.push((d.id, p.id));
                }
            }
        }
        out
    }

    /// Bore on a pocket wall: drilled before that pocket (accepted 2026-12-06).
    fn drill_before_pocket(&self, drill: &crate::cam::operations::CamOperation, pocket: &crate::cam::operations::CamOperation) -> bool {
        match (self.feature(drill.feature_id), self.feature(pocket.feature_id)) {
            (Some(h), Some(p)) => crate::cam::feature_recognition::pockets::bore_on_pocket_wall(h, p),
            _ => false,
        }
    }

    /// The parts in the order of the file.
    fn part_order(&self) -> Vec<crate::scene::object_id::BodyId> {
        // Bodies are numbered as the file is read; the features are sorted.
        let mut out: Vec<_> = self.features.iter().map(|f| f.body_id).collect();
        out.sort_unstable_by_key(|b| b.0);
        out.dedup();
        out
    }

    /// The part an operation works on; `None`: it reaches over the stock of
    /// all of them.
    pub fn part_of_op(&self, o: &CamOperation) -> Option<crate::scene::object_id::BodyId> {
        let f = self.feature(o.feature_id)?;
        let whole = match o.kind {
            OperationKind::StockClearing | OperationKind::AdaptiveClearing => {
                !o.feature_bound_region && !matches!(f.kind, FeatureKind::Pocket | FeatureKind::Slot | FeatureKind::Hole)
            }
            OperationKind::ThreeDRoughing => !o.rough_region.is_feature_only(f.kind),
            OperationKind::MantleClearing | OperationKind::ProfileTurning | OperationKind::RotaryMesh | OperationKind::TubeEnd => true,
            _ => false,
        };
        (!whole).then_some(f.body_id)
    }

    /// How many parts the plan works on.
    pub fn parts_in_plan(&self) -> usize {
        self.operations.iter().filter_map(|o| self.feature(o.feature_id)).map(|f| f.body_id).collect::<std::collections::HashSet<_>>().len()
    }

    /// Per operation its place among the parts, for the order; nothing where
    /// it goes by tool.
    fn op_parts(&self) -> std::collections::HashMap<OperationId, usize> {
        if !self.part_by_part {
            return Default::default();
        }
        let parts = self.part_order();
        let place = |o: &CamOperation| {
            self.part_of_op(o).and_then(|b| parts.iter().position(|p| *p == b)).map_or(crate::cam::planning::WHOLE_STOCK, |i| i + 1)
        };
        self.operations.iter().map(|o| (o.id, place(o))).collect()
    }

    /// One part after the other, or by tool over all parts: the computed
    /// order. Returns the first position whose operation changed.
    pub fn set_part_by_part(&mut self, on: bool) -> usize {
        self.part_by_part = on;
        self.automatic_order()
    }

    pub fn recompute_order(&mut self) {
        // A chain only clicked so far belongs to the features with its
        // first operation.
        let used: Vec<FeatureId> = self.loose_picks().filter(|f| self.operations.iter().any(|o| o.feature_id == f.id)).map(|f| f.id).collect();
        self.take_over_picks(&used);
        let parts = self.op_parts();
        let part = |o: &CamOperation| parts.get(&o.id).copied().unwrap_or(crate::cam::planning::WHOLE_STOCK);
        let outer = self.outer_contour_ops();
        let outer = |o: &crate::cam::operations::CamOperation| outer.contains(&o.id);
        let pairs = self.wall_bore_pairs();
        let drill_first = |d: &crate::cam::operations::CamOperation, p: &crate::cam::operations::CamOperation| {
            pairs.contains(&(d.id, p.id))
        };
        if self.manual_order {
            // New operations (not in the last order) go to the end.
            let mut next = self.operations.iter().map(|o| o.sequence).max().unwrap_or(0) + 1;
            for o in &mut self.operations {
                if !self.operation_order.contains(&o.id) {
                    o.sequence = next;
                    next += 1;
                }
            }
            let order = crate::cam::planning::order_operations_ex(&self.operations, true, &outer, self.outer_contour_order, &drill_first, &part);
            self.operation_order = order;
        } else {
            let order = crate::cam::planning::order_operations_ex(&self.operations, false, &outer, self.outer_contour_order, &drill_first, &part);
            self.operation_order = order;
            let edges = crate::cam::planning::build_edges_ex(&self.operations, &outer, self.outer_contour_order, &drill_first, &part);
            self.shorten_travel(&edges, &part);
        }
        for (i, id) in self.operation_order.iter().enumerate() {
            if let Some(op) = self.operations.iter_mut().find(|o| o.id == *id) {
                op.sequence = i as u32;
            }
        }
    }

    /// Moves operation `id` in the machining order before `before` (`None`:
    /// after the last operation of its setup), within its setup. Refused
    /// (with the reason) when a dependency would break. From then on the
    /// order is the user's ([`Self::manual_order`]). Returns the first
    /// position whose operation changed (paths from there are outdated).
    pub fn move_operation(&mut self, id: OperationId, before: Option<OperationId>) -> Result<usize, String> {
        let setup = self.operation(id).ok_or(t!("engine.op_not_found"))?.setup_id;
        let old = self.operation_order.clone();
        let mut order: Vec<OperationId> = old.iter().copied().filter(|o| *o != id).collect();
        if !old.contains(&id) {
            return Err(t!("engine.op_disabled").into());
        }
        let at = match before {
            Some(b) => {
                if b == id {
                    return Ok(old.len());
                }
                if self.operation(b).map(|o| o.setup_id) != Some(setup) {
                    return Err(t!("engine.move_within_setup").into());
                }
                order.iter().position(|o| *o == b).ok_or(t!("engine.target_not_in_order"))?
            }
            None => order
                .iter()
                .rposition(|o| self.operation(*o).map(|x| x.setup_id) == Some(setup))
                .map_or(order.len(), |i| i + 1),
        };
        order.insert(at, id);
        let pos = |o: OperationId| order.iter().position(|x| *x == o);
        let name = |o: OperationId| self.operation(o).map(|x| x.name.clone()).unwrap_or_default();
        let outer = self.outer_contour_ops();
        let drill_first = |d: &crate::cam::operations::CamOperation, p: &crate::cam::operations::CamOperation| {
            self.drill_before_pocket(d, p)
        };
        let parts = self.op_parts();
        let part = |o: &CamOperation| parts.get(&o.id).copied().unwrap_or(crate::cam::planning::WHOLE_STOCK);
        for e in crate::cam::planning::build_edges_ex(&self.operations, &|o| outer.contains(&o.id), self.outer_contour_order, &drill_first, &part) {
            if let (Some(a), Some(b)) = (pos(e.prerequisite), pos(e.dependent)) {
                if a > b {
                    return Err(t!("engine.must_come_after", a = name(e.dependent), b = name(e.prerequisite), why = crate::i18n::tr(e.reason)));
                }
            }
        }
        let first = old.iter().zip(&order).position(|(a, b)| a != b).unwrap_or(old.len());
        for (i, o) in order.iter().enumerate() {
            if let Some(op) = self.operations.iter_mut().find(|x| x.id == *o) {
                op.sequence = i as u32;
            }
        }
        self.manual_order = true;
        self.operation_order = order;
        self.recompute_order();
        Ok(first)
    }

    /// Back to the computed order (kind priority, short ways from the work zero).
    /// Returns the first position whose operation changed.
    pub fn automatic_order(&mut self) -> usize {
        let old = self.operation_order.clone();
        self.manual_order = false;
        // The hand order must not break ties any more (then: creation order).
        for o in &mut self.operations {
            o.sequence = 0;
        }
        self.recompute_order();
        old.iter().zip(&self.operation_order).position(|(a, b)| a != b).unwrap_or(old.len().min(self.operation_order.len()))
    }

    /// Short ways between operations with the same tool, from the work zero
    /// on ([`crate::cam::planning::shorten_travel`]).
    fn shorten_travel(&mut self, edges: &[crate::cam::planning::DependencyEdge], part: &dyn Fn(&CamOperation) -> usize) {
        use crate::cam::planning::WorkPlace;
        let mut order = std::mem::take(&mut self.operation_order);
        let place = |o: &CamOperation| match self.feature(o.feature_id) {
            Some(f) if f.kind == FeatureKind::Hole => WorkPlace { at: f.position, bounds: f.bounds },
            // Round the axis: the middle of the outline on the mantle.
            Some(CamFeature { wrap: Some(w), .. }) if !w.rings.is_empty() => {
                let mid = |v: &dyn Fn(&(f64, f64)) -> f64| {
                    let (lo, hi) = w.rings.iter().flatten().map(v).fold((f64::INFINITY, f64::NEG_INFINITY), |a, x| (a.0.min(x), a.1.max(x)));
                    0.5 * (lo + hi)
                };
                let (u, phi) = (mid(&|p| p.0), mid(&|p| p.1));
                let e2 = w.axis_dir.cross(w.e1);
                let at = w.axis_point + w.axis_dir * u + (w.e1 * phi.cos() + e2 * phi.sin()) * w.outer_radius;
                WorkPlace { at, bounds: None }
            }
            Some(f) => WorkPlace { at: f.bounds.map_or(f.position, |b| b.center()), bounds: f.bounds },
            None => WorkPlace { at: DVec3::ZERO, bounds: None },
        };
        let zero = |o: &CamOperation| {
            o.setup_id.and_then(|sid| self.setup(sid)).map_or_else(|| self.wcs.active_frame().origin, |s| s.frame.origin)
        };
        crate::cam::planning::shorten_travel(&mut order, &self.operations, edges, &place, &zero, part);
        self.operation_order = order;
    }

    pub fn add_operation(
        &mut self,
        feature_id: FeatureId,
        kind: OperationKind,
        tool_id: Option<ToolId>,
        setup_id: Option<SetupId>,
    ) -> OperationId {
        let id = ManualPlanner::add_operation(
            &mut self.ids,
            &mut self.operations,
            feature_id,
            kind,
            tool_id,
            setup_id,
        );
        // Phase 6: facing approach = feature normal; setup spindle checked separately.
        let setup_axis = setup_id
            .and_then(|sid| self.setup(sid).map(|s| s.tool_axis()))
            .unwrap_or(DVec3::Z);
        if let Some(feat) = self.feature(feature_id).cloned() {
            let cut_approach = match kind {
                OperationKind::FaceMilling
                | OperationKind::StockClearing
                | OperationKind::AdaptiveClearing
                    if feat.kind == crate::cam::feature::FeatureKind::PlanarFace =>
                {
                    let n = feat.orientation.normalize_or_zero();
                    if n.length_squared() > 1e-12 {
                        n
                    } else {
                        setup_axis.normalize_or_zero()
                    }
                }
                _ => setup_axis.normalize_or_zero(),
            };
            let decision = crate::cam::strategy::evaluate_strategy(&feat, kind, cut_approach);
            let machine =
                crate::cam::strategy::evaluate_machine_capability(cut_approach, setup_axis);
            if let Some(op) = self.operation_mut(id) {
                op.approach = cut_approach;
                if op.approach.length_squared() < 1e-12 {
                    op.approach = feat.orientation.normalize_or_zero();
                }
                op.strategy_notes = decision.messages.clone();
                for m in &machine.messages {
                    if !op.strategy_notes.iter().any(|x| x == m) {
                        op.strategy_notes.push(m.clone());
                    }
                }
                let mut status = decision.verdict.to_feasibility();
                status = status.merge(machine.verdict.to_feasibility());
                op.feasibility = status;
                op.feasibility_before_paths = None;
            }
            if let Some(f) = self.feature_mut(feature_id) {
                f.tilt_to_axis_deg = machine.tilt_to_axis_deg.or(decision.tilt_to_axis_deg);
                f.machining = MachiningStatus::Planned;
            }
        } else if let Some(f) = self.feature_mut(feature_id) {
            f.machining = MachiningStatus::Planned;
        }
        if let Some(sid) = setup_id {
            if let Some(s) = self.setup_mut(sid) {
                if !s.operation_ids.contains(&id) {
                    s.operation_ids.push(id);
                }
            }
        }
        self.recompute_order();
        self.selected_operation = Some(id);
        id
    }

    /// A second operation like `id`, right after it, without its path.
    pub fn duplicate_operation(&mut self, id: OperationId) -> Option<OperationId> {
        let mut op = self.operation(id)?.clone();
        let new = OperationId(self.ids.next());
        // „Name (2)“, the copy of that one „Name (3)“.
        let base = match op.name.rsplit_once(" (") {
            Some((b, n)) if n.strip_suffix(')').is_some_and(|n| n.parse::<u32>().is_ok()) => b,
            _ => &op.name,
        };
        op.name = (2..).map(|n| format!("{base} ({n})")).find(|n| self.operations.iter().all(|o| o.name != *n))?;
        let _ = crate::cam::session::drop_path_results(&mut op);
        (op.id, op.runs_after, op.toolpath_id) = (new, Some(id), None);
        for o in self.operations.iter_mut().filter(|o| o.sequence > op.sequence) {
            o.sequence += 1;
        }
        op.sequence += 1;
        let after = |ids: &mut Vec<OperationId>| {
            if let Some(i) = ids.iter().position(|o| *o == id) {
                ids.insert(i + 1, new);
            }
        };
        for s in &mut self.setups {
            after(&mut s.operation_ids);
        }
        after(&mut self.operation_order);
        self.operations.push(op);
        self.recompute_order();
        Some(new)
    }

    pub fn remove_operation(&mut self, id: OperationId) -> bool {
        // Its copies go after what it went after.
        let before = self.operation(id).and_then(|o| o.runs_after);
        for o in self.operations.iter_mut().filter(|o| o.runs_after == Some(id)) {
            o.runs_after = before;
        }
        let ok = ManualPlanner::remove_operation(&mut self.operations, id);
        for s in &mut self.setups {
            s.operation_ids.retain(|oid| *oid != id);
        }
        if self.selected_operation == Some(id) {
            self.selected_operation = None;
        }
        self.recompute_order();
        ok
    }

    pub fn operation(&self, id: OperationId) -> Option<&CamOperation> {
        self.operations.iter().find(|o| o.id == id)
    }

    pub fn operation_mut(&mut self, id: OperationId) -> Option<&mut CamOperation> {
        self.operations.iter_mut().find(|o| o.id == id)
    }

    pub fn validate_all(
        &mut self,
        tools: &[CuttingToolSpec],
        stock: Option<&StockBox>,
        body_bounds: Option<&Aabb>,
    ) {
        let tools_map: Vec<_> = tools.to_vec();
        let ops: Vec<_> = self.operations.clone();
        let features = self.features.clone();
        for op in ops.iter().cloned() {
            let feature = match features.iter().find(|f| f.id == op.feature_id) {
                Some(f) => f,
                None => continue,
            };
            let tool = op
                .tool_id
                .and_then(|tid| tools_map.iter().find(|t| t.id == tid));
            let setup = op.setup_id.and_then(|sid| self.setup(sid)).cloned();
            let setup_axis = setup.as_ref().map(|s| s.tool_axis()).unwrap_or(op.approach);
            let decision = crate::cam::strategy::evaluate_operation(feature, &op, op.approach);
            let machine =
                crate::cam::strategy::evaluate_machine_capability(op.approach, setup_axis);
            let mut report = validate_operation(ValidationContext {
                feature,
                operation: &op,
                tool,
                setup: setup.as_ref(),
                stock,
                body_bounds,
                all_features: &features,
            });
            // Reiben: a drilling operation on the bore before it must leave
            // the allowance (fail-closed).
            if let Some(why) = crate::cam::reaming::predrill_problem(&op, feature, &ops, &self.operation_order, &tools_map) {
                report.push(crate::cam::feasibility::FeasibilityStatus::Infeasible, why);
            }
            // Gewindebohren: the core hole is drilled before it (fail-closed).
            if let Some(why) = crate::cam::tapping::predrill_problem(&op, feature, &ops, &self.operation_order, &tools_map) {
                report.push(crate::cam::feasibility::FeasibilityStatus::Infeasible, why);
            }
            if let Some(o) = self.operation_mut(op.id) {
                o.feasibility = report.status;
                o.feasibility_before_paths = None;
                // Why the check limited the status: one marked note each
                // (replaced per run) — the status shows it (2026-12-05).
                o.strategy_notes.retain(|n| crate::cam::feasibility::strip_limit_note(n).is_none());
                let limits: Vec<&String> = if matches!(
                    report.status,
                    crate::cam::feasibility::FeasibilityStatus::Limited
                        | crate::cam::feasibility::FeasibilityStatus::Infeasible
                ) {
                    report.limits.iter().collect()
                } else {
                    Vec::new()
                };
                let is_limit = |m: &String| limits.iter().any(|l| *l == m);
                for m in decision.messages.iter().chain(&machine.messages) {
                    if !is_limit(m) && !o.strategy_notes.iter().any(|x| x == m) {
                        o.strategy_notes.push(m.clone());
                    }
                }
                for m in &limits {
                    let note = crate::cam::feasibility::limit_note(m);
                    o.strategy_notes.retain(|x| x != *m);
                    if !o.strategy_notes.contains(&note) {
                        o.strategy_notes.push(note);
                    }
                }
            }
            if let Some(f) = self.feature_mut(op.feature_id) {
                f.tilt_to_axis_deg = machine.tilt_to_axis_deg.or(decision.tilt_to_axis_deg);
            }
        }
    }

    pub fn toolpath_jobs(
        &self,
        tools: &[CuttingToolSpec],
        stock: Option<&StockBox>,
    ) -> Vec<ToolpathJobSpec> {
        self.toolpath_jobs_ex(tools, stock, None)
    }

    /// Phase 14.33.2 — optional per-body B-Rep paths for Face-Milling narrowphase.
    pub fn toolpath_jobs_ex(
        &self,
        tools: &[CuttingToolSpec],
        stock: Option<&StockBox>,
        body_brep: Option<
            &std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>,
        >,
    ) -> Vec<ToolpathJobSpec> {
        self.jobs_of(None, tools, stock, body_brep)
    }

    /// The path jobs in plan order; `only`: just that operation's.
    pub fn jobs_of(
        &self,
        only: Option<crate::scene::object_id::OperationId>,
        tools: &[CuttingToolSpec],
        stock: Option<&StockBox>,
        body_brep: Option<
            &std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>,
        >,
    ) -> Vec<ToolpathJobSpec> {
        let mut jobs = Vec::new();
        for id in self.operation_order.iter().filter(|id| only.is_none_or(|o| o == **id)) {
            let Some(op) = self.operation(*id) else {
                continue;
            };
            if !op.enabled {
                continue;
            }
            let Some(feature) = self.feature(op.feature_id) else {
                continue;
            };
            let Some(tid) = op.tool_id else {
                continue;
            };
            let Some(tool) = tools.iter().find(|t| t.id == tid) else {
                continue;
            };
            if matches!(op.feasibility, FeasibilityStatus::Infeasible) {
                continue;
            }
            // Hard stop: never emit facing that attacks the face through the solid
            // (e.g. underside with +Z approach / "von oben").
            if matches!(op.kind, OperationKind::FaceMilling)
                && feature.kind == FeatureKind::PlanarFace
            {
                let n = feature.orientation.normalize_or_zero();
                let a = op.approach.normalize_or_zero();
                if n.length_squared() > 1e-12 && a.length_squared() > 1e-12 && n.dot(a) < 0.5 {
                    continue;
                }
            }
            // Each part from its own raw block: only that one is worked on.
            let stock = stock.map(|s| s.of_body(feature.body_id));
            let Some(mut job) = self.job_for_op(op, feature, tool, stock, body_brep) else {
                continue;
            };
            // Planfräsen: the roughing layers clear the region Stock-Räumen
            // would (M35: the hull of the body footprint on the outermost
            // face); obstacles, void mask and everything else stay those of
            // the Planfräsen — the keep-out check of the path measures
            // against them. Kind Stock-Räumen: low islands stay keep-outs too
            // (never fewer keep-outs than the check).
            // Default (FaceRegion::Stock): roughing and finishing layers face
            // the whole stock top — its outline on the face plane — when the
            // face is the outermost of the part; the region adds the lead of
            // one tool radius beyond the stock edge.
            let stock_outline = (op.kind == OperationKind::FaceMilling
                && op.face_region == crate::cam::operations::FaceRegion::Stock)
                .then(|| stock)
                .flatten()
                .filter(|s| {
                    face_is_outermost_with_stock(feature, op.approach, &self.features, Some(&s.aabb))
                })
                .and_then(|s| stock_outline_on_face_plane(s, feature, op.approach));
            if let Some(outline) = stock_outline {
                job.feature.boundary_polyline = outline.clone();
                let mut rough = job.clone();
                rough.operation_kind = OperationKind::StockClearing;
                rough.feature_bound_region = true;
                rough.feature.boundary_polyline = outline;
                job.face_rough_job = Some(Box::new(rough));
            } else if op.kind == OperationKind::FaceMilling {
                let mut clearing = op.clone();
                clearing.kind = OperationKind::StockClearing;
                clearing.feature_bound_region = true;
                if let Some(c) = self.job_for_op(&clearing, feature, tool, stock, body_brep) {
                    let mut rough = job.clone();
                    rough.operation_kind = OperationKind::StockClearing;
                    rough.feature_bound_region = true;
                    rough.feature.boundary_polyline = c.feature.boundary_polyline;
                    job.face_rough_job = Some(Box::new(rough));
                }
            }
            if op.corners {
                job.corners = Some(self.cut_before_corners(op, tools));
            }
            if let Some(n) = self.passes_for_corners_left(op, tools) {
                job.finish.wall_passes = job.finish.wall_passes.max(n);
            }
            if let Some(d) = self.blind_full_bore_depth(op, feature, tools) {
                if op.bore_floor {
                    job.start_depth = Some(d);
                } else if job.depth <= 1e-6 || job.depth > d {
                    job.depth = d;
                }
            }
            jobs.push(job);
        }
        jobs
    }

    /// The corners of `feature` are reworked between its roughing and „Wand
    /// schlichten“: that operation.
    pub fn corners_before_wall(&self, feature: FeatureId) -> Option<&CamOperation> {
        self.operations.iter().find(|o| {
            o.feature_id == feature && o.reworks_before_wall() && o.enabled && o.feasibility != FeasibilityStatus::Infeasible
        })
    }

    /// „Wand schlichten“ `op`, planned for corners reworked before it, where
    /// that operation is gone or switched off: the wall passes that take the
    /// corners along again.
    fn passes_for_corners_left(&self, op: &CamOperation, tools: &[CuttingToolSpec]) -> Option<u32> {
        use crate::cam::{cutting_data as cd, operations::RoughFinish};
        if !cd::wall_finish_after_corners(op) || self.corners_before_wall(op.feature_id).is_some() {
            return None;
        }
        let d_of = |o: &CamOperation| o.tool_id.and_then(|id| tools.iter().find(|t| t.id == id)).map(|t| t.diameter);
        let rough = self.operations.iter().find(|o| {
            o.feature_id == op.feature_id && o.kind == OperationKind::PocketMilling && !o.corners && o.rough_finish == RoughFinish::Rough
        })?;
        Some(cd::pocket_wall_finish_passes(rough.finish.wall_total(), d_of(rough)?, d_of(op)?, op.finish.wall_step))
    }

    /// Ecken nacharbeiten `op`: the operations before it along the same
    /// outline, with their cutters.
    fn cut_before_corners(&self, op: &CamOperation, tools: &[CuttingToolSpec]) -> crate::cam::toolpath_job::CornerJob {
        let end = self.operation_order.iter().position(|id| *id == op.id).unwrap_or(0);
        let before: Vec<&CamOperation> = self.operation_order[..end].iter().filter_map(|id| self.operation(*id)).filter(|o| o.enabled && o.feasibility != FeasibilityStatus::Infeasible && runs_along_outline(o, op.feature_id)).collect();
        // Between roughing and „Wand schlichten“ the corners keep the
        // allowance of the roughing.
        let rough = |o: &CamOperation| o.rough_finish == crate::cam::operations::RoughFinish::Rough;
        let mut allowance = 0.0;
        let mut earlier = Vec::new();
        for o in &before {
            if rough(o) && !o.corners {
                allowance = o.finish.wall_total();
            }
            if let Some(t) = o.tool_id.and_then(|id| tools.iter().find(|t| t.id == id)) {
                earlier.push(crate::cam::toolpath_job::EarlierCut { radius: 0.5 * t.diameter, wall_left: if rough(o) { allowance } else { 0.0 } });
            }
        }
        crate::cam::toolpath_job::CornerJob {
            earlier,
            leave: if rough(op) { allowance } else { 0.0 },
            tabs: before.iter().rev().find(|o| !o.corners).and_then(|o| o.tabs),
            material: None,
        }
    }

    /// Reiben / Gewindefräsen in a blind hole that is drilled: the depth down
    /// to which the bore has its full Ø — the hole's depth less the point of
    /// the deepest-reaching drill of that hole (its tip stands on the bottom,
    /// the cone above stays). `None`: no such limit (other operation, a
    /// through hole, no drilling). Bohrungsgrund planen starts there.
    fn blind_full_bore_depth(
        &self,
        op: &crate::cam::operations::CamOperation,
        feature: &CamFeature,
        tools: &[CuttingToolSpec],
    ) -> Option<f64> {
        let floor = op.kind == OperationKind::Drilling && op.helix_bore && op.bore_floor;
        if !(floor || matches!(op.kind, OperationKind::Reaming | OperationKind::ThreadMilling | OperationKind::Tapping))
            || feature.kind != crate::cam::feature::FeatureKind::Hole
            || feature.hole_kind != crate::cam::feature::HoleKind::Blind
        {
            return None;
        }
        let point = self
            .operations
            .iter()
            .filter(|o| o.enabled && o.kind == OperationKind::Drilling && !o.helix_bore && o.feature_id == feature.id)
            .filter_map(|o| o.tool_id.and_then(|t| tools.iter().find(|x| x.id == t)))
            .map(crate::cam::sacrificial_plate::drill_point_length)
            // The floor starts above the longest point (else its first ring
            // cuts sideways into a cone); the others stay above the shortest.
            .fold(None::<f64>, |m, p| Some(m.map_or(p, |m: f64| if floor { m.max(p) } else { m.min(p) })))?;
        Some((feature.dimensions.depth - point).max(0.1))
    }

    /// The path job of one operation (tool, setup frame, obstacles, void
    /// mask, region rules). `None` when the operation gives no job.
    /// The machine's rotary axis in the part frame (the part as modelled in
    /// the base offset G54, the axis at 0°): needs a configured axis whose
    /// centre in G54 is known, the part clamped on it. With the wrapped
    /// feature and the stock's reach from the axis.
    pub fn wrap_job(&self, feature: &CamFeature, stock: Option<&StockBox>) -> Result<crate::cam::wrap::WrapJob, String> {
        use crate::cam::machine_kinematics::RotaryConfig;
        let geom = feature.wrap.clone().ok_or_else(|| t!("wrap.no_outline").to_string())?;
        let kin = &self.machine_kinematics;
        let RotaryConfig::Configured(a) = kin.rotary else {
            return Err(t!("wrap.no_rotary").into());
        };
        let c = a.center_wcs.ok_or_else(|| t!("wrap.no_centre").to_string())?;
        if kin.part_off_axis {
            return Err(t!("wrap.part_off_axis").into());
        }
        let base = *self.wcs.frame(crate::cam::wcs::WcsSlot::G54);
        let point = base.wcs_to_world(c);
        let dir = (base.orientation * a.axis_machine).normalize();
        let up = (base.orientation * DVec3::Z).normalize();
        let axis = crate::cam::wrap::WrapAxis::new(point, dir, up).ok_or_else(|| t!("wrap.axis_not_square").to_string())?;
        let off = geom.axis_point - point;
        if geom.axis_dir.cross(dir).length() > 1e-6 || (off - dir * off.dot(dir)).length() > 1e-3 {
            return Err(t!("wrap.other_axis").into());
        }
        let dist = |p: DVec3| {
            let d = p - point;
            (d - dir * d.dot(dir)).length()
        };
        let stock_radius = match stock.map(|s| (&s.shape, s.aabb)) {
            Some((crate::cam::stock::StockShape::Cylinder { center, radius, axis: sa, .. }, _)) if sa.cross(dir).length() < 1e-6 => {
                dist(*center) + radius
            }
            Some((_, b)) => (0..8)
                .map(|i| {
                    dist(DVec3::new(
                        if i & 1 == 0 { b.min.x } else { b.max.x },
                        if i & 2 == 0 { b.min.y } else { b.max.y },
                        if i & 4 == 0 { b.min.z } else { b.max.z },
                    ))
                })
                .fold(0.0, f64::max),
            None => 0.0,
        };
        let limits_deg = a.travel_theta();
        // Where a block (not a bar round about the axis) really stands.
        let material = stock.and_then(|s| match &s.shape {
            crate::cam::stock::StockShape::Occupancy { .. } | crate::cam::stock::StockShape::Columns { .. } => None,
            crate::cam::stock::StockShape::Cylinder { axis: sa, center, .. } if sa.cross(dir).length() < 1e-6 && dist(*center) < 1e-6 => None,
            _ => crate::cam::wrap::MaterialMap::for_feature(&geom, &axis, 30.0, |o, d| s.ray_solid_interval(o, d).map(|(_, t1)| t1)),
        });
        // A tube about the axis: below this radius there is nothing to cut.
        let bore = stock.map_or(0.0, |s| match s.shape {
            crate::cam::stock::StockShape::Cylinder { center, axis: sa, bore, .. } if sa.cross(dir).length() < 1e-6 && dist(center) < 1e-3 => bore,
            _ => 0.0,
        });
        let cleared = self.mantle_cut_before(feature);
        let stock_span = geom.mantle.and(stock).map(|s| stock_along(s, &axis));
        Ok(crate::cam::wrap::WrapJob { geom, axis, stock_radius, limits_deg, material, stock_span, cleared, turned: None, room: None, bore })
    }

    /// The tightest mantle an operation before the one on `feature` cuts over
    /// the feature's whole length: a Mantel abtragen over it, or Rundum 3D
    /// of the same body (down to the mantle, the roughing its allowance
    /// above).
    fn mantle_cut_before(&self, feature: &CamFeature) -> Option<crate::cam::wrap::ClearedMantle> {
        let g = feature.wrap.as_ref()?;
        let own = self.operations.iter().find(|o| o.enabled && o.feature_id == feature.id)?.id;
        let end = self.operation_order.iter().position(|id| *id == own)?;
        let range = |g: &crate::cam::feature::WrapGeom, o: &crate::cam::feature::WrapGeom| {
            // A tube's end: up to the part's end; over the scrap beyond the
            // mantle's passes run on.
            let ends = g.tube_end.iter().flat_map(|e| &e.points);
            let rings = g.rings.iter().flatten().filter(|_| g.tube_end.is_empty());
            rings.chain(ends).map(|p| (g.axis_point + g.axis_dir * p.0 - o.axis_point).dot(o.axis_dir)).fold(
                (f64::INFINITY, f64::NEG_INFINITY),
                |a, u| (a.0.min(u), a.1.max(u)),
            )
        };
        self.operation_order[..end]
            .iter()
            .filter_map(|id| self.operation(*id))
            .filter(|o| o.enabled && o.kind == OperationKind::MantleClearing && o.feasibility != FeasibilityStatus::Infeasible)
            .filter_map(|o| {
                let m = self.feature(o.feature_id)?.wrap.as_ref()?;
                let (a, b) = range(g, m);
                let (ma, mb) = range(m, m);
                let over = a >= ma - 1e-3 && b <= mb + 1e-3 && m.floor_radius >= g.outer_radius - 1e-3;
                over.then_some(crate::cam::wrap::ClearedMantle { radius: m.floor_radius, op: o.id })
            })
            .chain(
                self.operation_order[..end]
                    .iter()
                    .filter_map(|id| self.operation(*id))
                    .filter(|o| o.enabled && o.kind == OperationKind::RotaryMesh && o.feasibility != FeasibilityStatus::Infeasible)
                    .filter(|o| self.feature(o.feature_id).is_some_and(|m| m.body_id == feature.body_id))
                    .map(|o| {
                        let left = if o.rough_finish == crate::cam::operations::RoughFinish::Finish { 0.0 } else { o.floor_allowance.max(0.0) };
                        crate::cam::wrap::ClearedMantle { radius: g.outer_radius + left, op: o.id }
                    }),
            )
            .min_by(|a, b| a.radius.total_cmp(&b.radius))
    }

    /// Mantel abtragen: one operation for each cylinder of the shaft with
    /// stock over it, the largest first; those planned before are replaced.
    /// Returns what was planned or why nothing was.
    pub fn plan_mantles(
        &mut self,
        tools: &[CuttingToolSpec],
        stock: &StockBox,
        spans: &[(crate::cam::mantle::Span, crate::scene::object_id::BodyId, FaceId)],
        axis: &crate::cam::wrap::WrapAxis,
    ) -> Result<String, String> {
        let old: Vec<FeatureId> = self.features.iter().filter(|f| f.kind == crate::cam::feature::FeatureKind::Mantle).map(|f| f.id).collect();
        let gone: Vec<OperationId> = self.operations.iter().filter(|o| old.contains(&o.feature_id)).map(|o| o.id).collect();
        self.operations.retain(|o| !gone.contains(&o.id));
        for s in &mut self.setups {
            s.operation_ids.retain(|id| !gone.contains(id));
        }
        self.features.retain(|f| !old.contains(&f.id));
        self.recompute_order();
        let tau = std::f64::consts::TAU;
        let mut fids = Vec::new();
        let mut done: Vec<crate::cam::mantle::Span> = Vec::new();
        for (s, body, face) in spans {
            let geom = crate::cam::feature::WrapGeom {
                axis_point: axis.point,
                axis_dir: axis.dir,
                e1: axis.e1,
                floor_radius: s.radius,
                outer_radius: s.radius,
                full_round: true,
                rings: vec![vec![(s.from, 0.0), (s.to, 0.0), (s.to, tau), (s.from, tau)]],
                mantle: Some(s.free),
                profile: None,
                flanks: false,
                flank_deg: None,
                tube_end: Vec::new(),
            };
            let at = |u: f64| axis.point + axis.dir * u;
            let (a, b) = (at(s.from), at(s.to));
            let side = DVec3::new(
                (1.0 - axis.dir.x * axis.dir.x).max(0.0).sqrt(),
                (1.0 - axis.dir.y * axis.dir.y).max(0.0).sqrt(),
                (1.0 - axis.dir.z * axis.dir.z).max(0.0).sqrt(),
            ) * s.radius;
            let bounds = crate::geometry::bounding_box::Aabb { min: a.min(b) - side, max: a.max(b) + side };
            let mut f = CamFeature::pocket(
                FeatureId(self.ids.next()),
                t!("mantle.name", d = format!("{:.1}", 2.0 * s.radius), length = format!("{:.1}", s.to - s.from)),
                *body,
                *face,
                at(0.5 * (s.from + s.to)) + axis.up * s.radius,
                axis.up,
                s.to - s.from,
                tau * s.radius,
                0.0,
                Some(bounds),
                1.0,
            );
            f.kind = crate::cam::feature::FeatureKind::Mantle;
            f.wrap = Some(geom);
            // Stock over it, after the larger ones planned before.
            let top = match done.iter().filter(|o| o.from <= s.from + 1e-6 && o.to >= s.to - 1e-6).map(|o| o.radius).reduce(f64::min) {
                Some(r) => r,
                None => self.wrap_job(&f, Some(stock))?.layer_top(0.0),
            };
            let depth = top - s.radius;
            if depth < 0.05 {
                continue;
            }
            f.dimensions = crate::cam::feature::FeatureDimensions { primary: s.to - s.from, secondary: tau * s.radius, depth };
            fids.push(f.id);
            self.features.push(f);
            done.push(*s);
        }
        if fids.is_empty() {
            return Err(t!("mantle.no_stock").into());
        }
        let msg = self.run_scoped_plan_ex(tools, DVec3::ZERO, Some(stock), &fids, OperationKind::MantleClearing, None);
        // Without an operation (no tool) a mantle is no use in the list.
        let unused: Vec<FeatureId> = fids.iter().copied().filter(|f| !self.operations.iter().any(|o| o.feature_id == *f)).collect();
        self.features.retain(|f| !unused.contains(&f.id));
        if unused.len() == fids.len() { Err(msg) } else { Ok(msg) }
    }

    /// Profil drehfräsen: one turned feature for the part's outside about
    /// `axis` (u from `axis.point`), the tool allowed over `band`; roughing
    /// and finishing planned on it. Turned features planned before are
    /// replaced.
    #[allow(clippy::too_many_arguments)]
    pub fn plan_turned(
        &mut self,
        tools: &[CuttingToolSpec],
        stock: &StockBox,
        profile: &crate::cam::turning::TurnProfile,
        band: (f64, f64),
        free: (bool, bool),
        axis: &crate::cam::wrap::WrapAxis,
        body: crate::scene::object_id::BodyId,
        face: FaceId,
    ) -> Result<String, String> {
        let old: Vec<FeatureId> = self.features.iter().filter(|f| f.kind == FeatureKind::Turned).map(|f| f.id).collect();
        let gone: Vec<OperationId> = self.operations.iter().filter(|o| old.contains(&o.feature_id)).map(|o| o.id).collect();
        self.operations.retain(|o| !gone.contains(&o.id));
        for s in &mut self.setups {
            s.operation_ids.retain(|id| !gone.contains(id));
        }
        self.features.retain(|f| !old.contains(&f.id));
        self.recompute_order();
        let tau = std::f64::consts::TAU;
        let (lo, hi) = profile.min_max();
        let geom = crate::cam::feature::WrapGeom {
            axis_point: axis.point,
            axis_dir: axis.dir,
            e1: axis.e1,
            floor_radius: lo,
            outer_radius: hi,
            full_round: true,
            rings: vec![vec![(band.0, 0.0), (band.1, 0.0), (band.1, tau), (band.0, tau)]],
            mantle: Some(free),
            profile: Some(profile.clone()),
            flanks: false,
            flank_deg: None,
            tube_end: Vec::new(),
        };
        let at = |u: f64| axis.point + axis.dir * u;
        let (a, b) = (at(band.0), at(band.1));
        let side = DVec3::new(
            (1.0 - axis.dir.x * axis.dir.x).max(0.0).sqrt(),
            (1.0 - axis.dir.y * axis.dir.y).max(0.0).sqrt(),
            (1.0 - axis.dir.z * axis.dir.z).max(0.0).sqrt(),
        ) * hi;
        let bounds = crate::geometry::bounding_box::Aabb { min: a.min(b) - side, max: a.max(b) + side };
        let length = band.1 - band.0;
        let mut f = CamFeature::pocket(
            FeatureId(self.ids.next()),
            t!("turning.name", from = format!("{:.1}", 2.0 * lo), to = format!("{:.1}", 2.0 * hi), length = format!("{length:.1}")),
            body,
            face,
            at(0.5 * (band.0 + band.1)) + axis.up * hi,
            axis.up,
            length,
            tau * hi,
            0.0,
            Some(bounds),
            1.0,
        );
        f.kind = FeatureKind::Turned;
        f.wrap = Some(geom);
        let top = self.wrap_job(&f, Some(stock))?.layer_top(0.0);
        if top <= lo + 0.05 {
            return Err(t!("mantle.no_stock").into());
        }
        f.dimensions = crate::cam::feature::FeatureDimensions { primary: length, secondary: tau * hi, depth: top - lo };
        let fid = f.id;
        self.features.push(f);
        let msg = self.run_scoped_plan_ex(tools, DVec3::ZERO, Some(stock), &[fid], OperationKind::ProfileTurning, None);
        if !self.operations.iter().any(|o| o.feature_id == fid) {
            self.features.retain(|f| f.id != fid);
            return Err(msg);
        }
        Ok(msg)
    }

    /// Take out Rundum 3D: its feature and operations.
    pub fn drop_round_mesh(&mut self) {
        self.drop_features_of(FeatureKind::RoundMesh);
    }

    fn drop_features_of(&mut self, kind: FeatureKind) {
        self.drop_features_where(|f| f.kind == kind);
    }

    /// Take out the windows of a tube: their features and operations.
    pub fn drop_tube_windows(&mut self) {
        self.drop_features_where(|f| f.is_tube_window());
    }

    fn drop_features_where(&mut self, gone: impl Fn(&CamFeature) -> bool) {
        let old: Vec<FeatureId> = self.features.iter().filter(|f| gone(f)).map(|f| f.id).collect();
        let gone: Vec<OperationId> = self.operations.iter().filter(|o| old.contains(&o.feature_id)).map(|o| o.id).collect();
        self.operations.retain(|o| !gone.contains(&o.id));
        for s in &mut self.setups {
            s.operation_ids.retain(|id| !gone.contains(id));
        }
        self.features.retain(|f| !old.contains(&f.id));
        self.recompute_order();
    }

    /// Take out Rohrende fräsen: its feature and operations.
    pub fn drop_tube_end(&mut self) {
        self.drop_features_of(FeatureKind::TubeEnd);
    }

    /// The windows of a round tube (their ids set here), each cleared as a
    /// pocket with the tube turned to it: with an end mill no wider than a
    /// third of the window where there is one (small corners, little force on
    /// a thin wall), else as any pocket. Returns what to say.
    pub fn plan_tube_windows(
        &mut self,
        tools: &[CuttingToolSpec],
        origin_hint: DVec3,
        stock: &StockBox,
        windows: Vec<CamFeature>,
        body_brep: Option<&std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>>,
    ) -> String {
        let ids: Vec<FeatureId> = windows
            .into_iter()
            .map(|mut f| {
                f.id = FeatureId(self.ids.next());
                let id = f.id;
                self.features.push(f);
                id
            })
            .collect();
        let mut said = Vec::new();
        for id in ids {
            let Some(f) = self.feature(id).cloned() else { continue };
            let most = crate::cam::tube_window::slim_tool_d(&f);
            let slim: Vec<CuttingToolSpec> = crate::cam::tool::suited(tools).into_iter().filter(|t| t.diameter <= most + 1e-6).collect();
            let planned = |e: &Self| e.operations.iter().any(|o| o.feature_id == id);
            let mut plan = |tools: &[CuttingToolSpec]| self.run_scoped_plan_ex(tools, origin_hint, Some(stock), &[id], OperationKind::PocketMilling, body_brep);
            let mut msg = if slim.is_empty() { String::new() } else { plan(&slim) };
            if !planned(self) {
                msg = self.run_scoped_plan_ex(tools, origin_hint, Some(stock), &[id], OperationKind::PocketMilling, body_brep);
            }
            said.push(msg);
            // The corners keep the radius of the last cutter.
            if crate::cam::planning::automatic_planner::inner_corner_count(&f.boundary_polyline, f.orientation) > 0 {
                let d = |o: &CamOperation| o.tool_id.and_then(|t| tools.iter().find(|s| s.id == t)).map(|t| t.diameter);
                let of = |o: &&mut CamOperation| o.feature_id == id;
                if let Some((o, d)) = self.operations.iter_mut().filter(of).filter_map(|o| d(o).map(|d| (o, d))).min_by(|a, b| a.1.total_cmp(&b.1)) {
                    o.strategy_notes.push(t!("planning.inner_contour_corners", r = format!("{:.1}", 0.5 * d), d = format!("{d:.1}")));
                }
            }
        }
        said.join(" · ")
    }

    /// Rohrende fräsen: the free end of a round tube, its `edges` from the
    /// inner to the outer wall about `axis` (which starts at the jaws, the end
    /// away from them), planned on one feature; one planned before is
    /// replaced.
    pub fn plan_tube_end(
        &mut self,
        tools: &[CuttingToolSpec],
        stock: &StockBox,
        axis: &crate::cam::wrap::WrapAxis,
        edges: Vec<crate::cam::tube_end::TubeEdge>,
        body: crate::scene::object_id::BodyId,
        face: FaceId,
    ) -> Result<String, String> {
        self.drop_tube_end();
        let tau = std::f64::consts::TAU;
        let (Some(inner), Some(outer)) = (edges.first().map(|e| e.radius), edges.last().map(|e| e.radius)) else {
            return Err(t!("tube_end.no_end").into());
        };
        let (lo, hi) = edges.iter().flat_map(|e| &e.points).fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
        // Over the scrap too: the levels start at the stock there.
        let far = stock_along(stock, axis).1.max(hi + 1.0);
        let geom = crate::cam::feature::WrapGeom {
            axis_point: axis.point,
            axis_dir: axis.dir,
            e1: axis.e1,
            floor_radius: inner - crate::cam::tube_end::THROUGH_MM,
            outer_radius: outer,
            full_round: true,
            rings: vec![vec![(lo, 0.0), (far, 0.0), (far, tau), (lo, tau)]],
            mantle: Some((false, true)),
            profile: None,
            flanks: false,
            flank_deg: None,
            tube_end: edges,
        };
        let at = |u: f64| axis.point + axis.dir * u;
        let (a, b) = (at(lo), at(hi));
        let side = DVec3::new(
            (1.0 - axis.dir.x * axis.dir.x).max(0.0).sqrt(),
            (1.0 - axis.dir.y * axis.dir.y).max(0.0).sqrt(),
            (1.0 - axis.dir.z * axis.dir.z).max(0.0).sqrt(),
        ) * outer;
        let bounds = crate::geometry::bounding_box::Aabb { min: a.min(b) - side, max: a.max(b) + side };
        let depth = outer - geom.floor_radius;
        let mut f = CamFeature::pocket(
            FeatureId(self.ids.next()),
            t!("tube_end.name", d = format!("{:.1}", 2.0 * outer), wall = format!("{:.1}", outer - inner)),
            body,
            face,
            at(0.5 * (lo + hi)) + axis.up * outer,
            axis.up,
            far - lo,
            tau * outer,
            depth,
            Some(bounds),
            1.0,
        );
        f.kind = FeatureKind::TubeEnd;
        f.wrap = Some(geom);
        f.dimensions = crate::cam::feature::FeatureDimensions { primary: far - lo, secondary: tau * outer, depth };
        let fid = f.id;
        self.features.push(f);
        let msg = self.run_scoped_plan_ex(tools, DVec3::ZERO, Some(stock), &[fid], OperationKind::TubeEnd, None);
        if !self.operations.iter().any(|o| o.feature_id == fid) {
            self.features.retain(|f| f.id != fid);
            return Err(msg);
        }
        Ok(msg)
    }

    /// Rundum 3D: one feature for the part all round about `axis` (u from
    /// `axis.point`), the tool allowed over `band`, the part between the
    /// `radii` there; roughing and finishing planned on it. Such features
    /// planned before are replaced.
    #[allow(clippy::too_many_arguments)]
    pub fn plan_round_mesh(
        &mut self,
        tools: &[CuttingToolSpec],
        stock: &StockBox,
        axis: &crate::cam::wrap::WrapAxis,
        band: (f64, f64),
        free: (bool, bool),
        radii: (f64, f64),
        body: crate::scene::object_id::BodyId,
        face: FaceId,
    ) -> Result<String, String> {
        self.drop_round_mesh();
        let tau = std::f64::consts::TAU;
        let (lo, hi) = radii;
        let geom = crate::cam::feature::WrapGeom {
            axis_point: axis.point,
            axis_dir: axis.dir,
            e1: axis.e1,
            floor_radius: lo,
            outer_radius: hi,
            full_round: true,
            rings: vec![vec![(band.0, 0.0), (band.1, 0.0), (band.1, tau), (band.0, tau)]],
            mantle: Some(free),
            profile: None,
            flanks: false,
            flank_deg: None,
            tube_end: Vec::new(),
        };
        let at = |u: f64| axis.point + axis.dir * u;
        let (a, b) = (at(band.0), at(band.1));
        let side = DVec3::new(
            (1.0 - axis.dir.x * axis.dir.x).max(0.0).sqrt(),
            (1.0 - axis.dir.y * axis.dir.y).max(0.0).sqrt(),
            (1.0 - axis.dir.z * axis.dir.z).max(0.0).sqrt(),
        ) * hi;
        let bounds = crate::geometry::bounding_box::Aabb { min: a.min(b) - side, max: a.max(b) + side };
        let length = band.1 - band.0;
        let mut f = CamFeature::pocket(
            FeatureId(self.ids.next()),
            t!("round_mesh.name", d = format!("{:.1}", 2.0 * hi), length = format!("{length:.1}")),
            body,
            face,
            at(0.5 * (band.0 + band.1)) + axis.up * hi,
            axis.up,
            length,
            tau * hi,
            0.0,
            Some(bounds),
            1.0,
        );
        f.kind = FeatureKind::RoundMesh;
        f.wrap = Some(geom);
        let clear = self.wrap_job(&f, Some(stock))?.clear_radius();
        f.dimensions = crate::cam::feature::FeatureDimensions { primary: length, secondary: tau * hi, depth: clear - lo };
        let fid = f.id;
        self.features.push(f);
        let msg = self.run_scoped_plan_ex(tools, DVec3::ZERO, Some(stock), &[fid], OperationKind::RotaryMesh, None);
        if !self.operations.iter().any(|o| o.feature_id == fid) {
            self.features.retain(|f| f.id != fid);
            return Err(msg);
        }
        Ok(msg)
    }

    fn job_for_op(
        &self,
        op: &CamOperation,
        feature: &CamFeature,
        tool: &CuttingToolSpec,
        stock: Option<&StockBox>,
        body_brep: Option<
            &std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>,
        >,
    ) -> Option<ToolpathJobSpec> {
        let wcs = op
            .setup_id
            .and_then(|sid| self.setup(sid))
            .map(|s| s.frame)
            .unwrap_or_else(|| *self.wcs.active_frame());
        let brep = body_brep
            .and_then(|m| m.get(&feature.body_id))
            .map(|p| p.as_path());
        // Phase 14.33.1/2: Face obstacles from facing_geometry (+ optional B-Rep).
        let (islands, facing_polys) = if matches!(
            op.kind,
            OperationKind::FaceMilling | OperationKind::StockClearing | OperationKind::PocketMilling
        ) || (op.kind == OperationKind::AdaptiveClearing
            && feature.kind == crate::cam::feature::FeatureKind::PlanarFace)
        {
            // One obstacle set for all strategies that clear a face or a
            // pocket (2026-12-25): the same tool, the same B-Rep. W1.3: planar
            // faces by their outline, not a circle; M78: voids over open holes
            // are no keep-outs.
            crate::cam::validation::facing_obstacle_set_ex(feature, op.approach, &self.features, tool.diameter, brep).path_keepouts()
        } else if let Some((pocket, _)) =
            (op.kind == OperationKind::ContourMilling).then(|| crate::cam::validation::pocket_around_boss(feature, &self.features)).flatten()
        {
            // Round a boss in a pocket: what stands in the pocket. (The faces
            // round the pocket, each a disc over all of it, left no way.)
            let (circles, mut polys) =
                crate::cam::validation::facing_obstacle_set_ex(pocket, op.approach, &self.features, tool.diameter, brep).path_keepouts();
            let a = feature.orientation.normalize_or_zero();
            let r = feature.dimensions.primary * 0.5 + 0.05;
            polys.retain(|p| {
                p.points_world.iter().any(|q| {
                    let d = *q - feature.position;
                    (d - a * d.dot(a)).length() > r
                })
            });
            (circles, polys)
        } else {
            (
                facing_islands(feature, op.approach, &self.features),
                Vec::new(),
            )
        };
        // Phase 14.26/14.27: shared material-side classification + operation-
        // specific tool clearance (Facing / Contour / Pocket). Geometry class
        // is never mutated by clearance.
        let void_mask = crate::cam::material_side::void_skip_mask_for_operation(
            op.kind,
            feature,
            op.approach,
            &self.features,
            tool.diameter,
            op.depth,
        );
        if let Some(mut job) = ToolpathJobSpec::from_parts_ex(
            op,
            feature,
            tool,
            wcs,
            stock.map(|s| s.aabb),
            islands,
            void_mask,
        ) {
            job.facing_obstacle_polys = facing_polys;
            // A window in a round tube cut out along its edge.
            if op.kind == OperationKind::ContourMilling && feature.is_tube_window() {
                job.feature.inner_contour = true;
                job.stock_solid = stock.cloned();
            }
            if op.kind == OperationKind::SideFacing {
                job.stock_solid = stock.cloned();
            }
            if matches!(
                op.kind,
                OperationKind::Wrapping | OperationKind::MantleClearing | OperationKind::ProfileTurning | OperationKind::RotaryMesh | OperationKind::TubeEnd | OperationKind::WrappedVCarving | OperationKind::WrappedEngraving
            ) {
                job.wrap = self.wrap_job(feature, stock).ok();
            }
            // Rundum 3D: the holder kept off chuck and jaws along the path.
            if op.kind == OperationKind::RotaryMesh {
                if let Some(w) = job.wrap.as_mut() {
                    let span = stock.map(|s| stock_along(s, &w.axis));
                    w.room = Some(crate::cam::holder_room::Obstacles::new(w, self.chuck_outline.as_ref(), span, crate::cam::holder_room::outline_span(w)));
                }
            }
            // Round stock: the generators clear / filter on its circle.
            job.stock_round = stock.and_then(|s| match s.shape {
                // Only a round stock along Z bounds facing from above by its
                // circle; along X / Y its silhouette is the box (2026-12-06).
                crate::cam::stock::StockShape::Cylinder { center, radius, axis, .. } if axis.z.abs() > 1.0 - 1e-9 => {
                    Some((center.x, center.y, radius))
                }
                _ => None,
            });
            // M35: stock clearing of the outermost face must leave nothing out
            // that lies below its target plane — open pockets, lower steps and
            // inclined corners that cut into the face outline included. By the
            // outermost proof the whole body lies below the plane, so the
            // clearing region is the convex hull of the body's footprint
            // (feature outlines). Keep-outs, 14.28 and RestVolume3D
            // stay as they are.
            if matches!(op.kind, OperationKind::StockClearing)
                && op.feature_bound_region
                && face_is_outermost_with_stock(
                    feature,
                    op.approach,
                    &self.features,
                    job.stock_aabb.as_ref(),
                )
            {
                let mut pts: Vec<DVec3> = Vec::new();
                for f in self
                    .features
                    .iter()
                    .filter(|f| f.body_id == feature.body_id)
                {
                    // Real outlines only — AABB corners would turn a round
                    // part into a square and clear stock outside the part.
                    pts.extend(f.boundary_polyline.iter().copied());
                }
                // Hull points must lie ON the face plane: the cut frame is
                // derived from the outline, a lower point would lower the floor.
                let n = op.approach.normalize_or_zero();
                let plane = crate::cam::material_side::facing_target_z(feature, n);
                for p in pts.iter_mut() {
                    *p -= n * (p.dot(n) - plane);
                }
                if let Some(hull) = convex_hull_in_plane(&pts, op.approach) {
                    job.feature.boundary_polyline = hull;
                }
            }
            // Open pocket sides (accepted 2026-12-05): a side without a wall
            // (part edge, deeper neighbouring pocket) is moved outward for
            // the path, so the tool runs over it — sharp corners there, no
            // strip left. Probed against the body (OCCT); `On`/`Unknown`
            // count as material.
            // (A window in a tube is all walls; the thin round one passed
            // between the heights probed and was cut into.)
            if op.kind == OperationKind::PocketMilling
                && feature.kind == FeatureKind::Pocket
                && feature.boundary_polyline.len() >= 3
                && !feature.is_tube_window()
            {
                if let Some(path) = brep {
                    let mut is_air = |pts: &[DVec3]| -> Vec<bool> {
                        crate::cad::occt_cyl::classify_brep_points(path, pts, 1e-7)
                            .into_iter()
                            .map(|c| c == crate::cad::occt_cyl::BrepPointClass::Outside)
                            .collect()
                    };
                    // Entry from outside (accepted 2026-12-05): only with
                    // that entry option — a chosen helix / ramp stays.
                    let r = 0.5 * tool.diameter;
                    let entry_max_d = (op.lead_in == crate::cam::operations::LeadStrategy::Outside).then(|| {
                        r + job.entry.outside_clearance_mm(tool.diameter)
                            + crate::cam::pocket_open_sides::ENTRY_EXTRA_MAX_MM
                    });
                    if let Some(crate::cam::pocket_open_sides::OpenSides { outline, entries, .. }) =
                        crate::cam::pocket_open_sides::pocket_open_sides(
                            &feature.boundary_polyline,
                            feature.dimensions.depth,
                            op.approach,
                            r,
                            entry_max_d,
                            &mut is_air,
                        )
                    {
                        job.feature.open_side_entries = entries;
                        // The bounds grow with it: the regional engine clips
                        // its clearing to them — else only the wall passes
                        // at the end ran over the open side (full strip).
                        if let Some(bb) = job.feature.bounds.as_mut() {
                            for p in &outline {
                                bb.min.x = bb.min.x.min(p.x);
                                bb.min.y = bb.min.y.min(p.y);
                                bb.max.x = bb.max.x.max(p.x);
                                bb.max.y = bb.max.y.max(p.y);
                            }
                        }
                        job.feature.boundary_polyline = outline;
                    }
                }
            }
            // The outline of a boss belongs to the job only: the feature itself
            // stays without one (obstacles and identity are unchanged).
            if op.kind == OperationKind::ContourMilling
                && job.feature.boundary_polyline.is_empty()
            {
                if let Some(circle) = feature.boss_outline() {
                    job.feature.boundary_polyline = circle;
                    // The boss is what the contour goes around, not an obstacle:
                    // drop circles that lie inside its own outline.
                    let a = feature.orientation.normalize_or_zero();
                    let r = feature.dimensions.primary * 0.5;
                    job.islands.retain(|i| {
                        let d = i.center_world - feature.position;
                        (d - a * d.dot(a)).length() + i.radius > r + 0.02
                    });
                }
            }
            if matches!(op.kind, OperationKind::FaceMilling) {
                job.brep_path = brep.map(|p| p.to_path_buf());
                // M45: a recognised planar face is finished part geometry —
                // Face Milling ends on its plane. The legacy skim of `depth`
                // below the plane cut into the part on every inner face
                // (F37: 0.5 mm into an inclined face). Non-planar features
                // keep the M34 rule.
                job.face_floor_at_plane = matches!(feature.kind, FeatureKind::PlanarFace)
                    || face_is_outermost_with_stock(
                        feature,
                        op.approach,
                        &self.features,
                        job.stock_aabb.as_ref(),
                    );
            }
            return Some(job);
        }
        None
    }
}

/// M34 — a planar face is the finished outermost part surface along `approach`
/// when no feature of the same body reaches beyond its plane, and the stock
/// demonstrably overhangs that plane. Only then Face Milling must end on the
/// plane. AABB corners over-estimate for tilted approaches → stays `false`
/// (legacy behaviour) whenever not proven.
/// M35 — convex hull of points projected onto the plane normal to `approach`;
/// returns a closed polyline made of input points (their height is irrelevant —
/// the cut frame projects them), or `None` when degenerate.
pub(crate) fn convex_hull_in_plane(outline: &[DVec3], approach: DVec3) -> Option<Vec<DVec3>> {
    let n = approach.normalize_or_zero();
    if n.length_squared() < 1e-12 || outline.len() < 3 {
        return None;
    }
    let u = n.any_orthonormal_vector();
    let v = n.cross(u);
    let mut pts: Vec<(f64, f64, DVec3)> =
        outline.iter().map(|p| (p.dot(u), p.dot(v), *p)).collect();
    pts.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    pts.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9);
    if pts.len() < 3 {
        return None;
    }
    let cross = |o: &(f64, f64, DVec3), a: &(f64, f64, DVec3), b: &(f64, f64, DVec3)| {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    // Andrew's monotone chain.
    let mut lower: Vec<(f64, f64, DVec3)> = Vec::new();
    for p in &pts {
        while lower.len() >= 2
            && cross(&lower[lower.len() - 2], &lower[lower.len() - 1], p) <= 1e-12
        {
            lower.pop();
        }
        lower.push(*p);
    }
    let mut upper: Vec<(f64, f64, DVec3)> = Vec::new();
    for p in pts.iter().rev() {
        while upper.len() >= 2
            && cross(&upper[upper.len() - 2], &upper[upper.len() - 1], p) <= 1e-12
        {
            upper.pop();
        }
        upper.push(*p);
    }
    lower.pop();
    upper.pop();
    let mut hull: Vec<DVec3> = lower.into_iter().chain(upper).map(|p| p.2).collect();
    if hull.len() < 3 {
        return None;
    }
    hull.push(hull[0]);
    Some(hull)
}

/// Stock outline on the plane of a face (box: its corners, round stock: its
/// circle at both ends), as the convex hull in that plane — the area a
/// Planfräsen on the whole stock top covers.
pub(crate) fn stock_outline_on_face_plane(
    stock: &StockBox,
    face: &CamFeature,
    approach: DVec3,
) -> Option<Vec<DVec3>> {
    let n = approach.normalize_or_zero();
    if n.length_squared() < 1e-12 {
        return None;
    }
    let mut pts: Vec<DVec3> = Vec::new();
    match &stock.shape {
        crate::cam::stock::StockShape::Cylinder { center, radius, half_len, axis, .. } => {
            const SEG: usize = 72;
            let (e1, e2) = crate::cam::stock::cylinder_basis(*axis);
            for z in [-half_len, *half_len] {
                for i in 0..SEG {
                    let a = std::f64::consts::TAU * i as f64 / SEG as f64;
                    pts.push(*center + e1 * (radius * a.cos()) + e2 * (radius * a.sin()) + *axis * z);
                }
            }
        }
        _ => {
            let b = &stock.aabb;
            for &x in &[b.min.x, b.max.x] {
                for &y in &[b.min.y, b.max.y] {
                    for &z in &[b.min.z, b.max.z] {
                        pts.push(DVec3::new(x, y, z));
                    }
                }
            }
        }
    }
    let plane = crate::cam::material_side::facing_target_z(face, n);
    for p in pts.iter_mut() {
        *p -= n * (p.dot(n) - plane);
    }
    convex_hull_in_plane(&pts, n)
}

pub(crate) fn face_is_outermost_with_stock(
    face: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    stock: Option<&Aabb>,
) -> bool {
    const EPS: f64 = 1e-3;
    if !matches!(face.kind, FeatureKind::PlanarFace) {
        return false;
    }
    let axis = approach.normalize_or_zero();
    if axis.length_squared() < 1e-12 {
        return false;
    }
    let plane = crate::cam::material_side::facing_target_z(face, axis);
    let corners_max = |b: &Aabb| -> f64 {
        let mut m = f64::NEG_INFINITY;
        for &x in &[b.min.x, b.max.x] {
            for &y in &[b.min.y, b.max.y] {
                for &z in &[b.min.z, b.max.z] {
                    m = m.max(DVec3::new(x, y, z).dot(axis));
                }
            }
        }
        m
    };
    let Some(stock) = stock else {
        return false;
    };
    if corners_max(stock) <= plane + EPS {
        return false;
    }
    let mut any = false;
    for f in all.iter().filter(|f| f.body_id == face.body_id) {
        let Some(b) = f.bounds.as_ref() else {
            return false;
        };
        let top = corners_max(b);
        if !top.is_finite() || top > plane + EPS {
            return false;
        }
        any = true;
    }
    any
}

/// Rundum 3D roughs only where the stock stands more than this over the
/// part [mm].
const ROUND_MESH_STOCK_OVER_MM: f64 = 0.1;

/// An operation that cuts along the outline of this feature: what it leaves
/// in the corners follows from its cutter.
fn runs_along_outline(o: &CamOperation, feature: FeatureId) -> bool {
    o.feature_id == feature && matches!(o.kind, OperationKind::PocketMilling | OperationKind::ContourMilling) && o.tool_anyway.is_none()
}

/// The stock's stretch along a rotary axis [mm].
fn stock_along(s: &StockBox, axis: &crate::cam::wrap::WrapAxis) -> (f64, f64) {
    let at = |p: DVec3| (p - axis.point).dot(axis.dir);
    let (a, b) = (at(s.aabb.min), at(s.aabb.max));
    (a.min(b), a.max(b))
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CamEngineSnapshot {
    #[serde(default)]
    pub features: Vec<CamFeature>,
    #[serde(default)]
    pub setups: Vec<CamSetup>,
    #[serde(default)]
    pub operations: Vec<CamOperation>,
    #[serde(default)]
    pub wcs: WcsTable,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub selected_feature: Option<FeatureId>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub selected_setup: Option<SetupId>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub selected_operation: Option<OperationId>,
    #[serde(default)]
    pub operation_order: Vec<OperationId>,
    #[serde(default)]
    pub manual_order: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub part_by_part: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub zero_per_block: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub block_places: Vec<crate::cam::part_zero::BlockPlace>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_report: Option<RecognitionReportSnapshot>,
}

#[cfg(test)]
mod manual_api_tests {
    use super::*;
    use crate::scene::object_id::BodyId;
    use glam::dvec3;

    #[test]
    fn operations_move_by_hand_within_their_dependencies() {
        use crate::cam::operations::CamOperation;
        use crate::scene::object_id::SetupId;
        let mut eng = CamEngine::new();
        let op = |id: u64, kind: OperationKind, f: u64| {
            let mut o = CamOperation::base(OperationId(id), kind, &format!("Op{id}"), FeatureId(f));
            o.setup_id = Some(SetupId(1));
            o
        };
        // Facing 1, pocket 2, slot 3, adaptive 4 (computed: 4, 1, 2, 3).
        eng.operations = vec![
            op(1, OperationKind::FaceMilling, 10),
            op(2, OperationKind::PocketMilling, 11),
            op(3, OperationKind::SlotMilling, 12),
            op(4, OperationKind::AdaptiveClearing, 13),
        ];
        eng.recompute_order();
        let ids = |e: &CamEngine| e.operation_order.iter().map(|o| o.0).collect::<Vec<_>>();
        assert_eq!(ids(&eng), vec![4, 1, 2, 3]);
        // Slot before pocket: free of dependencies → moved, first change at 2.
        assert_eq!(eng.move_operation(OperationId(3), Some(OperationId(2))), Ok(2));
        assert_eq!(ids(&eng), vec![4, 1, 3, 2]);
        assert!(eng.manual_order);
        // Recomputing keeps the hand order.
        eng.recompute_order();
        assert_eq!(ids(&eng), vec![4, 1, 3, 2]);
        // Pocket before facing breaks „facing first“: refused with the reason.
        let e = eng.move_operation(OperationId(2), Some(OperationId(1))).unwrap_err();
        assert!(e.contains("Op2 muss nach Op1 kommen") && e.contains("Material oben zuerst"), "{e}");
        assert_eq!(ids(&eng), vec![4, 1, 3, 2]);
        // Drilling 6 and the outer contour 7: drilling
        // is free before a contour, the outer contour comes after drilling.
        // A chain selected on the part's walls counts as its outer contour.
        let outer = eng.create_manual_feature(
            FeatureKind::Contour,
            BodyId(1),
            vec![FaceId(1)],
            Vec::new(),
            dvec3(0.0, 0.0, 0.0),
            dvec3(0.0, 0.0, 1.0),
        );
        assert!(eng.feature(outer).unwrap().is_outer_part_contour());
        let saved = (eng.operations.clone(), eng.operation_order.clone());
        eng.operations.push(op(6, OperationKind::Drilling, 15));
        eng.operations.push(op(7, OperationKind::ContourMilling, outer.0));
        eng.recompute_order();
        let p = |e: &CamEngine, id: u64| e.operation_order.iter().position(|o| o.0 == id).unwrap();
        assert!(p(&eng, 6) < p(&eng, 7));
        let e = eng.move_operation(OperationId(7), Some(OperationId(6))).unwrap_err();
        assert!(e.contains("Außenkontur nach dem Bohren"), "{e}");
        // Drilling still after the pocket (finished surface).
        let e = eng.move_operation(OperationId(6), Some(OperationId(2))).unwrap_err();
        assert!(e.contains("fertigen Oberfläche"), "{e}");
        (eng.operations, eng.operation_order) = saved;
        eng.features.clear();
        // Adaptive to the end of the setup: allowed (no dependency).
        assert_eq!(eng.move_operation(OperationId(4), None), Ok(0));
        assert_eq!(ids(&eng), vec![1, 3, 2, 4]);
        // A new operation goes to the end.
        eng.operations.push(op(5, OperationKind::ContourMilling, 14));
        eng.recompute_order();
        assert_eq!(ids(&eng), vec![1, 3, 2, 4, 5]);
        // Saved with the plan.
        let mut back = CamEngine::new();
        back.restore_from_snapshot(eng.snapshot());
        assert!(back.manual_order);
        back.recompute_order();
        assert_eq!(ids(&back), vec![1, 3, 2, 4, 5]);
        // Automatic again: computed order, first change at 0.
        assert_eq!(eng.automatic_order(), 0);
        assert!(!eng.manual_order);
        assert_eq!(ids(&eng), vec![4, 1, 2, 3, 5]);
    }

    #[test]
    fn create_merge_exclude_manual_features() {
        let mut eng = CamEngine::new();
        let body = BodyId(1);
        let a = eng.create_manual_feature(
            FeatureKind::PlanarFace,
            body,
            vec![FaceId(10), FaceId(11)],
            Vec::new(),
            dvec3(0.0, 0.0, 25.0),
            dvec3(0.0, 0.0, 1.0),
        );
        let b = eng.create_manual_feature(
            FeatureKind::PlanarFace,
            body,
            vec![FaceId(12)],
            Vec::new(),
            dvec3(40.0, 0.0, 25.0),
            dvec3(0.0, 0.0, 1.0),
        );
        assert_eq!(eng.features.len(), 2);
        eng.merge_features(a, b).expect("merge");
        assert_eq!(eng.features.len(), 1);
        let f = eng.feature(a).unwrap();
        assert!(f.face_ids.contains(&FaceId(10)));
        assert!(f.face_ids.contains(&FaceId(12)));
        assert_eq!(f.recognition, RecognitionStatus::Edited);
        assert!(eng.exclude_feature(a));
        let f = eng.feature(a).unwrap();
        assert!(!f.enabled);
        assert_eq!(f.recognition, RecognitionStatus::Excluded);
    }
}

/// Auto plan inputs owned by a worker thread ([`CamEngine::auto_plan_job`]).
pub struct AutoPlanJob {
    features: Vec<CamFeature>,
    tools: Vec<CuttingToolSpec>,
    setups: Vec<CamSetup>,
    kinematics: crate::cam::machine_kinematics::MachineKinematics,
    center_drill: bool,
    origin_hint: DVec3,
    stock: Option<StockBox>,
    body_brep: Option<std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>>,
    reliefs: crate::cam::planning::relief_detail::Reliefs,
    ids: IdGenerator,
    /// A later clamping: only what the spindle reaches as the part lies.
    reachable_only: bool,
    /// A later clamping: features an earlier one milled that still hold
    /// stock — planned apart, with tools smaller than it took.
    rest: Vec<RestFeature>,
    /// Only these parts are planned (none given: all).
    parts: Vec<crate::scene::object_id::BodyId>,
}

/// A planar face this far below the part's top in a later clamping has
/// stock over it to clear, not a skin to face [mm].
const LATER_FACE_BELOW_TOP_MM: f64 = 0.5;

/// A feature an earlier clamping milled that still holds its stock
/// (2026-12-23): a rest for a tool smaller than `below` [mm].
#[derive(Debug, Clone)]
pub struct RestFeature {
    pub id: crate::scene::object_id::FeatureId,
    /// Smallest tool Ø the earlier clamping took on it.
    pub below: f64,
    /// That operation ("Einspannung 1: Taschenfräsen … (Ø6)").
    pub of: String,
}

impl AutoPlanJob {
    /// Leave these features out of the plan (another strategy takes them).
    pub fn leave_out(&mut self, out: impl Fn(&CamFeature) -> bool) {
        self.features.retain(|f| !out(f));
    }

    /// Plan these parts only; the operations of the others stay.
    pub fn only_parts(&mut self, parts: &[crate::scene::object_id::BodyId]) {
        self.features.retain(|f| parts.contains(&f.body_id));
        self.parts = parts.to_vec();
    }

    /// Names of the features worked through, for the progress display.
    pub fn feature_names(&self) -> Vec<String> {
        self.features.iter().filter(|f| f.enabled).map(|f| f.name.clone()).collect()
    }

    /// A later clamping: features the spindle cannot reach as the part
    /// lies are left for another one (no path along their normal).
    pub fn reachable_only(&mut self) {
        self.reachable_only = true;
    }

    /// These features are rests of an earlier clamping: planned with tools
    /// smaller than it took, their operations marked as rest.
    pub fn rest_of_earlier(&mut self, rest: Vec<RestFeature>) {
        self.rest = rest;
    }
}

/// A finished auto plan for [`CamEngine::apply_auto_plan`].
pub struct AutoPlanDone {
    result: crate::cam::planning::automatic_planner::AutoPlanResult,
    setups: Vec<CamSetup>,
    ids: IdGenerator,
    /// For the Stufenfräsen of slanted faces after the plan.
    tools: Vec<CuttingToolSpec>,
    stock: Option<StockBox>,
    /// Only these parts were planned (none given: all).
    parts: Vec<crate::scene::object_id::BodyId>,
}

impl AutoPlanJob {
    /// Features the planner works through (the progress total).
    pub fn feature_count(&self) -> usize {
        self.features.iter().filter(|f| f.enabled).count()
    }

    /// Plan (existing setups kept, the planner may add more); `progress`
    /// counts the features worked through.
    pub fn run(mut self, progress: Option<&std::sync::atomic::AtomicUsize>) -> AutoPlanDone {
        let rest = std::mem::take(&mut self.rest);
        let all = std::mem::take(&mut self.features);
        let (rest_feats, main): (Vec<CamFeature>, Vec<CamFeature>) = all.into_iter().partition(|f| rest.iter().any(|r| r.id == f.id));
        let mut result = self.plan(&main, None, None, progress);
        // A later clamping: a planar face below the part's top has the
        // stock an earlier clamping left over it (a corner it could not
        // reach) — Stock-Räumen clears it down to the face along the part's
        // walls, where Planfräsen finds nothing to face. The top face keeps
        // Planfräsen (the skin over it).
        if self.reachable_only {
            let top = main.iter().chain(&rest_feats).filter_map(|f| f.bounds).map(|b| b.max.z).reduce(f64::max);
            let under: Vec<FeatureId> = result
                .operations
                .iter()
                .filter(|o| o.kind == OperationKind::FaceMilling && (o.approach.normalize_or_zero().z - 1.0).abs() < 1e-6)
                .filter_map(|o| main.iter().find(|f| f.id == o.feature_id))
                .filter(|f| f.kind == crate::cam::feature::FeatureKind::PlanarFace)
                .filter(|f| top.zip(f.bounds).is_some_and(|(top, b)| b.max.z < top - LATER_FACE_BELOW_TOP_MM))
                .map(|f| f.id)
                .collect();
            if !under.is_empty() {
                let scope = crate::cam::planning::PlanScope { features: under.clone(), strategy: OperationKind::StockClearing };
                let feats: Vec<CamFeature> = main.iter().filter(|f| under.contains(&f.id)).cloned().collect();
                let r = self.plan(&feats, None, Some(&scope), None);
                if !r.operations.is_empty() {
                    let cleared: Vec<FeatureId> = r.operations.iter().map(|o| o.feature_id).collect();
                    result.operations.retain(|o| !(o.kind == OperationKind::FaceMilling && cleared.contains(&o.feature_id)));
                    result.operations.extend(r.operations);
                }
            }
        }
        // The rests, by the tool they must stay below: a plan of their own
        // with the smaller tools only.
        let mut belows: Vec<f64> = rest.iter().map(|r| r.below).collect();
        belows.sort_by(f64::total_cmp);
        belows.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        let mut planned = 0;
        for below in belows {
            let group: Vec<&RestFeature> = rest.iter().filter(|r| (r.below - below).abs() < 1e-6).collect();
            let feats: Vec<CamFeature> = rest_feats.iter().filter(|f| group.iter().any(|r| r.id == f.id)).cloned().collect();
            let tools: Vec<CuttingToolSpec> = self.tools.iter().filter(|t| t.diameter < below - 1e-6).cloned().collect();
            if feats.is_empty() {
                continue;
            }
            if tools.is_empty() {
                let names: Vec<&str> = feats.iter().map(|f| f.name.as_str()).collect();
                result.summary = format!("{} · {}", result.summary, t!("clamping.rest_no_tool", d = format!("{below:.1}"), features = names.join(", ")));
                result.excluded += feats.len();
                continue;
            }
            let r = self.plan(&feats, Some(&tools), None, progress);
            for mut op in r.operations {
                if let Some(of) = group.iter().find(|g| g.id == op.feature_id) {
                    op.rest_of = Some(of.of.clone());
                    op.name = t!("clamping.rest_op", name = op.name).into();
                    planned += 1;
                }
                result.operations.push(op);
            }
            result.findings.extend(r.findings);
            result.excluded += r.excluded;
        }
        if planned > 0 {
            result.summary = format!("{} · {}", result.summary, t!("clamping.rest_planned", n = planned));
        }
        AutoPlanDone { result, setups: self.setups, ids: self.ids, tools: self.tools, stock: self.stock, parts: self.parts }
    }

    /// One planner run over `features`, with `tools` (else the job's).
    fn plan(
        &mut self,
        features: &[CamFeature],
        tools: Option<&[CuttingToolSpec]>,
        scope: Option<&crate::cam::planning::PlanScope>,
        progress: Option<&std::sync::atomic::AtomicUsize>,
    ) -> crate::cam::planning::automatic_planner::AutoPlanResult {
        let tools = tools.unwrap_or(&self.tools);
        plan_automatic(
            AutoPlanInput {
                body_brep: self.body_brep.as_ref(),
                reliefs: Some(&self.reliefs),
                kinematics: &self.kinematics,
                features,
                tools,
                setups: &mut self.setups,
                origin_hint: self.origin_hint,
                stock: self.stock.as_ref(),
                scope,
                progress,
                center_drill: self.center_drill,
                reachable_only: self.reachable_only,
            },
            &mut self.ids,
        )
    }
}

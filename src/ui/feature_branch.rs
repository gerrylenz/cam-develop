//! M62 — properties of a CAM feature as its branch in the browser (formerly
//! the separate properties panel). Drawing only reads the state; every change
//! is returned as a [`FeatureEdit`] and applied after the tree was drawn, with
//! the same engine calls as before (no check is skipped or weakened).

use crate::app::state::AppState;
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::scene::object_id::{FaceId, FeatureId};
use eframe::egui;

/// A change requested in a feature branch.
#[derive(Debug, Clone, PartialEq)]
pub enum FeatureEdit {
    /// Explicit pocket dimensions (pocket without wire).
    PocketDims { primary: f64, secondary: f64, depth: f64 },
    Exclude,
    ReverseDirection,
    MergeWith(FeatureId),
    SplitFaces(Vec<FaceId>),
    /// New manual feature from the selected faces.
    CreateManual(FeatureKind),
    /// The hole is the core hole of this thread: a Gewindefräsen operation
    /// with it (series, D, P).
    ThreadInCoreHole(crate::cam::thread::ThreadSeries, f64, f64),
}

/// Read-out rows of a feature branch (key, value).
pub fn feature_rows(state: &AppState, f: &CamFeature) -> Vec<(&'static str, String)> {
    let mut rows = vec![
        ("Typ", f.kind.label().to_string()),
        ("Konfidenz", format!("{:.0}%", f.confidence * 100.0)),
        ("Status", format!("{:?}", f.recognition)),
        (
            "Maße",
            format!(
                "{:.3} × {:.3} × {:.3}",
                f.dimensions.primary, f.dimensions.secondary, f.dimensions.depth
            ),
        ),
        (
            "Maßherkunft",
            format!(
                "{} · Import: {}",
                f.dimension_origin.label(),
                f.imported_dimension_origin.label()
            ),
        ),
    ];
    if let Some(tilt) = f.tilt_to_axis_deg {
        rows.push(("Neigung", format!("{tilt:.1}° zur Werkzeugachse")));
    }
    if f.has_draft_walls {
        rows.push(("Seitenwände", "Draft/geneigt (Heuristik)".into()));
    }
    rows.push((
        "Flächen",
        format!(
            "{} · Kanten {} · gewählt {}",
            f.face_ids.len(),
            f.edge_ids.len(),
            state.cam_engine.selected_face_ids.len()
        ),
    ));
    let ops = state
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.feature_id == f.id)
        .count();
    rows.push(("Operationen", ops.to_string()));
    if !f.stable_key.is_empty() {
        rows.push(("Key", f.stable_key.clone()));
    }
    rows
}

/// Draw the branch body of `f`; returns the requested change, if any.
pub fn show(ui: &mut egui::Ui, state: &AppState, f: &CamFeature) -> Option<FeatureEdit> {
    let mut edit = None;
    let id = f.id;
    egui::Grid::new(("feat_branch_grid", id))
        .num_columns(2)
        .spacing(egui::vec2(10.0, 2.0))
        .show(ui, |ui| {
            for (k, v) in feature_rows(state, f) {
                ui.label(egui::RichText::new(k).small().weak());
                ui.label(egui::RichText::new(v).small());
                ui.end_row();
            }
        });

    // Central machine capability (3+1): concrete reason + alternatives.
    for m in state
        .cam_engine
        .machine_findings
        .iter()
        .filter(|m| m.feature_id == id)
    {
        let t = crate::ui::theme::tokens();
        let head = if m.blocked { "Maschine: nicht ausführbar" } else { "Maschine" };
        ui.colored_label(
            if m.blocked { t.error } else { t.warning },
            egui::RichText::new(format!("{head} — {}", m.reason)).small(),
        );
        for a in &m.alternatives {
            ui.label(egui::RichText::new(format!("→ {a}")).small());
        }
    }

    if f.kind == FeatureKind::Pocket && f.boundary_polyline.len() < 3 {
        ui.label(
            egui::RichText::new(
                "Ohne Wire nur mit explizit eingegebenen Maßen planbar (Limited). \
                 Geschätzte oder AABB-Maße sperren den Auto-Plan.",
            )
            .small()
            .weak(),
        );
        let (mut p, mut s, mut d) = (f.dimensions.primary, f.dimensions.secondary, f.dimensions.depth);
        let mut changed = false;
        ui.horizontal(|ui| {
            changed |= ui.add(egui::DragValue::new(&mut p).speed(0.1).prefix("L ")).changed();
            changed |= ui.add(egui::DragValue::new(&mut s).speed(0.1).prefix("B ")).changed();
            changed |= ui.add(egui::DragValue::new(&mut d).speed(0.1).prefix("T ")).changed();
        });
        if changed {
            edit = Some(FeatureEdit::PocketDims { primary: p, secondary: s, depth: d });
        }
    }

    ui.horizontal(|ui| {
        if ui.small_button("Ausschließen").clicked() {
            edit = Some(FeatureEdit::Exclude);
        }
        if ui.small_button("Richtung umkehren").clicked() {
            edit = Some(FeatureEdit::ReverseDirection);
        }
    });

    // Merge with another feature on the same body.
    let merge: Vec<_> = state
        .cam_engine
        .features
        .iter()
        .filter(|o| o.id != id && o.body_id == f.body_id)
        .map(|o| (o.id, o.name.clone()))
        .collect();
    if !merge.is_empty() {
        egui::ComboBox::from_id_salt(("feat_merge", id))
            .selected_text("Zusammenfassen mit …")
            .show_ui(ui, |ui| {
                for (oid, name) in &merge {
                    if ui.selectable_label(false, name).clicked() {
                        edit = Some(FeatureEdit::MergeWith(*oid));
                    }
                }
            });
    }

    // Split selected faces off this feature (Shift+click faces first).
    let split: Vec<FaceId> = state
        .cam_engine
        .selected_face_ids
        .iter()
        .copied()
        .filter(|fid| f.face_ids.contains(fid))
        .collect();
    if ui
        .add_enabled(
            !split.is_empty(),
            egui::Button::new(format!("Abspalten ({} Flächen)", split.len())).small(),
        )
        .clicked()
    {
        edit = Some(FeatureEdit::SplitFaces(split));
    }

    // Create a manual feature from the face selection.
    if !state.cam_engine.selected_face_ids.is_empty() {
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new("Aus Auswahl:").small());
            for (label, kind) in [
                ("Tasche", FeatureKind::Pocket),
                ("Plan", FeatureKind::PlanarFace),
                ("Kontur", FeatureKind::Contour),
                ("Nut", FeatureKind::Slot),
                ("Bohrung", FeatureKind::Hole),
            ] {
                if ui.small_button(label).clicked() {
                    edit = Some(FeatureEdit::CreateManual(kind));
                }
            }
        });
    }
    edit
}

/// Apply a branch change (same engine calls as the former properties panel).
pub fn apply(state: &mut AppState, id: FeatureId, edit: FeatureEdit) {
    let Some(f) = state.cam_engine.feature(id).cloned() else {
        return;
    };
    match edit {
        FeatureEdit::PocketDims { primary, secondary, depth } => {
            match state
                .cam_engine
                .set_explicit_pocket_dimensions(id, primary, secondary, depth)
            {
                Ok(()) => {
                    state.status =
                        "Explizite Taschenmaße übernommen — ohne Wire nur Limited".into();
                }
                Err(e) => state.status = e,
            }
        }
        FeatureEdit::Exclude => {
            state.cam_engine.exclude_feature(id);
        }
        FeatureEdit::ThreadInCoreHole(series, d, p) => thread_in_core_hole(state, &f, series, d, p),
        FeatureEdit::ReverseDirection => {
            state.cam_engine.set_feature_orientation(id, f.orientation * -1.0);
        }
        FeatureEdit::MergeWith(other) => match state.cam_engine.merge_features(id, other) {
            Ok(()) => state.status = "Features zusammengefasst".into(),
            Err(e) => state.status = e,
        },
        FeatureEdit::SplitFaces(faces) => match state.cam_engine.split_feature_faces(id, &faces) {
            Ok(nid) => {
                state.cam_engine.selected_face_ids.clear();
                state.status = format!("Feature abgespaltet ({})", nid.0);
            }
            Err(e) => state.status = e,
        },
        FeatureEdit::CreateManual(kind) => {
            let faces = state.cam_engine.selected_face_ids.clone();
            let nid = state.cam_engine.create_manual_feature(
                kind,
                f.body_id,
                faces,
                Vec::new(),
                f.position,
                f.orientation,
            );
            state.cam_engine.selected_face_ids.clear();
            state.status = format!("Manuelles Feature ({})", nid.0);
        }
    }
}

/// „Kernloch M10?“ accepted: a Gewindefräsen operation on the hole with
/// that thread and the largest thread mill that fits it.
fn thread_in_core_hole(state: &mut AppState, f: &CamFeature, series: crate::cam::thread::ThreadSeries, d: f64, p: f64) {
    use crate::cam::OperationKind;
    let before: Vec<_> = state.cam_engine.operations.iter().map(|o| o.id).collect();
    state.cam_engine.select_feature_only(f.id);
    state.cam_engine.selected_operation = None;
    crate::app::commands::add_strategy_op(state, OperationKind::ThreadMilling);
    let site = crate::cam::thread::site_of(f.kind, f.dimensions.primary, f.dimensions.depth, f.hole_kind);
    let tools: Vec<_> = state.cam.tools.values().cloned().collect();
    let Some(op) = state
        .cam_engine
        .operations
        .iter_mut()
        .find(|o| o.kind == OperationKind::ThreadMilling && o.feature_id == f.id && !before.contains(&o.id))
    else {
        return; // add_strategy_op said why (status)
    };
    // From the STEP file: its length and side when it is this thread.
    let step = f.step_thread.as_ref().filter(|t| t.series == series && t.nominal_d == d && t.pitch == p);
    let internal = step.map_or(f.kind != crate::cam::feature::FeatureKind::Boss, |t| t.internal);
    (op.thread.series, op.thread.nominal_d, op.thread.pitch, op.thread.internal) = (series, d, p, internal);
    if let Some(t) = step.filter(|t| t.length > 0.0) {
        op.thread.length = t.length;
    }
    // The planner's findings were about the default thread of the hole.
    state
        .cam_engine
        .machine_findings
        .retain(|m| !(m.feature_id == f.id && m.operation == Some(OperationKind::ThreadMilling)));
    let des = crate::cam::thread::designation(series, d, p);
    match crate::cam::thread::pick_tool(&op.thread, &site, &tools) {
        Some(t) => {
            op.tool_id = Some(t);
            // The planner looked for the default thread of the hole.
            op.strategy_notes.retain(|n| !n.starts_with("Kein "));
            state.status = format!("Gewinde {des} angelegt · Planen → Bahnen für Werkzeugwege");
        }
        None => {
            op.tool_id = None;
            state.status = format!("Gewinde {des} angelegt — kein passender Gewindefräser in der Werkzeugtabelle");
        }
    }
}

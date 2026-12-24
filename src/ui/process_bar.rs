//! G5 — machining order helpers (previous / next operation, the material
//! state after an operation) and the findings window (feature · cause ·
//! alternatives). The former bar at the bottom is gone.
//!
//! Display only: selecting a chip uses the same path as the tree click
//! (`AppState::select_operation_gui`) and then jumps playback to the path end so
//! the remaining stock (RestVolume3D, cumulative plan playback) is the state
//! *after* the operation. Nothing is recomputed or released here.

use crate::app::state::AppState;
use crate::scene::object_id::OperationId;
use crate::ui::theme;
use eframe::egui::{self, Sense, Vec2};

/// Operations in machining order (engine order, else creation order).
pub fn ordered_ops(state: &AppState) -> Vec<OperationId> {
    if state.cam_engine.operation_order.is_empty() {
        state.cam_engine.operations.iter().map(|o| o.id).collect()
    } else {
        state.cam_engine.operation_order.clone()
    }
}

/// Select an operation and show the material state after it (same path as the tree).
pub fn select_op_after(state: &mut AppState, id: OperationId) {
    state.select_operation_gui(id);
    let has_path = state
        .cam_engine
        .operation(id)
        .and_then(|o| o.toolpath_id)
        .is_some();
    if has_path && state.cam.jump_to_end().is_some() && state.cam.show_remaining_mesh {
        let _ = state.cam.push_remaining_mesh(&mut state.scene);
        state.meshes_dirty = true;
    }
}

/// Neighbour in machining order (`dir` = +1 next, -1 previous).
pub fn neighbour_op(state: &AppState, dir: i32) -> Option<OperationId> {
    let order = ordered_ops(state);
    if order.is_empty() {
        return None;
    }
    let cur = state
        .cam_engine
        .selected_operation
        .and_then(|id| order.iter().position(|o| *o == id));
    let idx = match cur {
        None if dir > 0 => 0,
        None => order.len() - 1,
        Some(i) => (i as i32 + dir).clamp(0, order.len() as i32 - 1) as usize,
    };
    order.get(idx).copied()
}


/// A key of the current findings: a new plan or check with other findings
/// opens the findings window again.
pub fn findings_key(state: &AppState) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    for f in &state.cam_engine.machine_findings {
        f.feature_id.0.hash(&mut h);
        f.reason.hash(&mut h);
        f.blocked.hash(&mut h);
    }
    h.finish()
}

/// „Leeren“ in the findings window: the findings go, the window closes
/// (it opens again when new ones appear).
pub(crate) fn clear_findings(state: &mut AppState) {
    let n = state.cam_engine.machine_findings.len();
    state.cam_engine.machine_findings.clear();
    state.findings_seen = findings_key(state);
    state.show_findings = false;
    state.status = t!("process_bar.findings_cleared", n = n);
}

/// Open the findings window when the findings changed and there are some
/// (a closed window stays closed for the same findings).
pub fn sync_findings_window(state: &mut AppState) {
    let key = findings_key(state);
    if key != state.findings_seen {
        state.findings_seen = key;
        state.show_findings = !state.cam_engine.machine_findings.is_empty();
    }
}

/// Findings window (dialog): opens by itself when new findings appear; a
/// click on a feature selects and shows it. Reopened with „Befunde“
/// (PRÜFEN → Machbarkeit). Its title bar holds „Leeren“ beside the close
/// button: the list is emptied and the window closes until new findings
/// come (2026-12-24).
pub fn show_findings_window(ctx: &egui::Context, state: &mut AppState) {
    sync_findings_window(state);
    if !state.show_findings {
        return;
    }
    let t = theme::tokens();
    let mut focus: Option<crate::scene::object_id::FeatureId> = None;
    let mut open = true;
    let mut clear = false;
    let n = state.cam_engine.machine_findings.len();
    egui::Window::new(t!("process_bar.findings_title", n = n))
        .id(egui::Id::new("findings_window"))
        .title_bar(false)
        .collapsible(false)
        .resizable(true)
        .default_size([480.0, 340.0])
        .pivot(egui::Align2::CENTER_CENTER)
        .default_pos(ctx.screen_rect().center())
        .show(ctx, |ui| {
            // Own title bar: the title, then „Leeren“ and × on the right.
            ui.horizontal(|ui| {
                ui.heading(t!("process_bar.findings_title", n = n));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.add(egui::Button::new("×").frame(false)).on_hover_text(t!("process_bar.close")).clicked() {
                        open = false;
                    }
                    if ui
                        .add_enabled(n > 0, egui::Button::new(t!("process_bar.clear_findings")))
                        .on_hover_text(t!("process_bar.clear_findings_tip"))
                        .clicked()
                    {
                        clear = true;
                    }
                });
            });
            ui.separator();
            if state.cam_engine.machine_findings.is_empty() {
                ui.label(egui::RichText::new(t!("process_bar.no_findings")).color(t.text_dim));
                return;
            }
            egui::ScrollArea::vertical().show(ui, |ui| {
                for f in &state.cam_engine.machine_findings {
                    let c = if f.blocked { t.error } else { t.warning };
                    ui.horizontal(|ui| {
                        let (dot, _) = ui.allocate_exact_size(Vec2::splat(10.0), Sense::hover());
                        ui.painter().circle_filled(dot.center(), 4.0, c);
                        if ui
                            .link(egui::RichText::new(&f.feature_name).strong())
                            .on_hover_text(t!("process_bar.select_feature"))
                            .clicked()
                        {
                            focus = Some(f.feature_id);
                        }
                    });
                    ui.label(&f.reason);
                    for a in &f.alternatives {
                        ui.label(egui::RichText::new(format!("→ {a}")).small());
                    }
                    ui.separator();
                }
            });
        });
    state.show_findings = open;
    if clear {
        clear_findings(state);
        return;
    }
    if let Some(fid) = focus {
        state.cam_engine.selected_operation = None;
        state.cam_engine.selected_feature = Some(fid);
        if let Some(bb) = state.cam_engine.feature(fid).and_then(|f| f.bounds) {
            state.viewport.fit_bounds(&bb);
            state.viewport.camera.set_pivot(bb.center());
        }
        if let Some(f) = state.cam_engine.feature(fid) {
            state.status = t!("process_bar.feature_status", name = &f.name);
        }
    }
}

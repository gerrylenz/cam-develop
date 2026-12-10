use crate::app::state::AppState;
use eframe::egui;

/// Modal dialog for the last import / runtime error.
pub fn show(ctx: &egui::Context, state: &mut AppState) {
    if !state.show_error_modal {
        return;
    }
    let Some(message) = state.error.clone() else {
        state.show_error_modal = false;
        return;
    };

    let mut open = true;
    let mut close_clicked = false;
    let notice = state.error_title.clone();
    egui::Window::new(notice.clone().unwrap_or_else(|| t!("error_modal.import_error").into()))
        .id(egui::Id::new("import_error_modal"))
        .collapsible(false)
        .resizable(true)
        .default_width(480.0)
        .open(&mut open)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            if notice.is_some() {
                ui.label(&message);
            } else {
                ui.colored_label(
                    egui::Color32::from_rgb(220, 80, 80),
                    t!("error_modal.step_import_failed"),
                );
                ui.separator();
                ui.label(&message);
                ui.add_space(8.0);
                ui.label(
                    egui::RichText::new(t!("error_modal.model_kept"))
                        .weak()
                        .italics(),
                );
            }
            ui.add_space(8.0);
            if crate::ui::chrome::icon_button(ui, "close", t!("common.close")).clicked() {
                close_clicked = true;
            }
        });

    if !open || close_clicked {
        state.show_error_modal = false;
        state.error_title = None;
    }
}

/// M52 — confirmation before „Features neu erkennen“ discards the plan.
pub fn show_rerecognize_confirm(ctx: &egui::Context, state: &mut AppState) {
    if !state.confirm_rerecognize {
        return;
    }
    let n_ops = state.cam_engine.operations.len();
    let n_paths = state.cam.toolpaths.len();
    let mut confirm = false;
    let mut cancel = false;
    egui::Window::new(t!("error_modal.rerecognize_title"))
        .id(egui::Id::new("rerecognize_confirm"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.label(t!("error_modal.rerecognize_body", n_ops = n_ops, n_paths = n_paths));
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if crate::ui::chrome::icon_button(ui, "refresh", t!("error_modal.rerecognize_confirm")).clicked() {
                    confirm = true;
                }
                if crate::ui::chrome::icon_button(ui, "close", t!("common.cancel")).clicked() {
                    cancel = true;
                }
            });
        });
    if confirm {
        state.rerecognize_features(true);
    } else if cancel {
        state.rerecognize_features(false);
    }
}

/// After importing a shaft: clamp it on the rotary axis? `Some(answer)`
/// once answered (the caller takes `state.mount_offer`).
pub fn show_mount_offer(ctx: &egui::Context, state: &mut AppState) -> Option<bool> {
    let offer = state.mount_offer?;
    let mut answer = None;
    egui::Window::new(t!("error_modal.mount_offer_title"))
        .id(egui::Id::new("mount_offer"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.label(t!("error_modal.mount_offer_body", clamp_len = format!("{:.1}", offer.clamp_len)));
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if ui.button(t!("error_modal.mount_offer_yes")).clicked() {
                    answer = Some(true);
                }
                if ui.button(t!("error_modal.mount_offer_no")).clicked() {
                    answer = Some(false);
                }
            });
        });
    answer
}

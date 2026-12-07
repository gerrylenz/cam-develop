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
    egui::Window::new("Importfehler")
        .collapsible(false)
        .resizable(true)
        .default_width(480.0)
        .open(&mut open)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.colored_label(
                egui::Color32::from_rgb(220, 80, 80),
                "STEP-Import fehlgeschlagen",
            );
            ui.separator();
            ui.label(&message);
            ui.add_space(8.0);
            ui.label(
                egui::RichText::new("Das zuvor geladene Modell bleibt erhalten.")
                    .weak()
                    .italics(),
            );
            ui.add_space(8.0);
            if crate::ui::chrome::icon_button(ui, "close", "Schließen").clicked() {
                close_clicked = true;
            }
        });

    if !open || close_clicked {
        state.show_error_modal = false;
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
    egui::Window::new("Features neu erkennen?")
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.label(format!(
                "Der vorhandene Plan ({n_ops} Operationen, {n_paths} Bahnen) wird verworfen,\n\
                 weil die Operationen auf die bisherigen Features verweisen."
            ));
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if crate::ui::chrome::icon_button(ui, "refresh", "Neu erkennen und Plan verwerfen").clicked() {
                    confirm = true;
                }
                if crate::ui::chrome::icon_button(ui, "close", "Abbrechen").clicked() {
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

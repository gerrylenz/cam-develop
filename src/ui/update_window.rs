//! Update window (Hilfe → Nach Updates suchen).

use crate::app::state::AppState;
use crate::app::updater::{UpdateStatus, Updater};
use eframe::egui;

pub fn show(ctx: &egui::Context, state: &mut AppState) {
    state.updater.poll_silent();
    if !state.updater.open {
        return;
    }
    let mut open = true;
    let status = state.updater.status();
    let mut install = None;
    let mut restart = None;
    let mut recheck = false;
    egui::Window::new(t!("update.title"))
        .id(egui::Id::new("update_window"))
        .collapsible(false)
        .resizable(false)
        .default_width(460.0)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .open(&mut open)
        .show(ctx, |ui| {
            ui.label(t!("update.running", version = crate::app::build_info::version()));
            ui.separator();
            match &status {
                UpdateStatus::Idle | UpdateStatus::Checking => {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(t!("update.checking"));
                    });
                }
                UpdateStatus::UpToDate => {
                    ui.label(t!("update.up_to_date"));
                    recheck = ui.button(t!("update.check_again")).clicked();
                }
                UpdateStatus::Available(r) => {
                    ui.heading(t!("update.available", version = r.version));
                    notes(ui, &r.notes);
                    let appimage = Updater::appimage_path();
                    ui.horizontal(|ui| {
                        if appimage.is_some() && r.installable() {
                            if ui.button(t!("update.install")).clicked() {
                                install = Some(r.clone());
                            }
                        }
                        if ui.button(t!("update.open_page")).clicked() {
                            ctx.open_url(egui::OpenUrl::new_tab(&r.page_url));
                        }
                    });
                    if appimage.is_none() {
                        small(ui, t!("update.not_appimage"));
                    } else if !r.installable() {
                        small(ui, t!("update.manual_only"));
                    } else {
                        small(ui, t!("update.install_note"));
                    }
                }
                UpdateStatus::Downloading { release, done, total } => {
                    ui.label(t!("update.downloading", version = release.version));
                    let frac = if *total > 0 { *done as f32 / *total as f32 } else { 0.0 };
                    ui.add(egui::ProgressBar::new(frac).text(format!(
                        "{:.1} / {:.1} MB",
                        *done as f64 / 1e6,
                        *total as f64 / 1e6
                    )));
                }
                UpdateStatus::Installed { release, path } => {
                    ui.label(t!("update.installed", version = release.version));
                    small(ui, t!("update.restart_note"));
                    if ui.button(t!("update.restart")).clicked() {
                        restart = Some(path.clone());
                    }
                }
                UpdateStatus::Failed(e) => {
                    ui.colored_label(ui.visuals().error_fg_color, e);
                    recheck = ui.button(t!("update.check_again")).clicked();
                }
            }
        });
    if let Some(r) = install {
        state.updater.install(ctx, r);
    }
    if let Some(path) = restart {
        if let Err(e) = crate::app::updater::restart(ctx, &path) {
            state.status = e;
        }
    }
    if recheck {
        state.updater.check(ctx, false);
    }
    // Closing does not stop a running download; it finishes in the background.
    state.updater.open = open;
}

fn notes(ui: &mut egui::Ui, text: &str) {
    if text.trim().is_empty() {
        return;
    }
    egui::ScrollArea::vertical().max_height(240.0).show(ui, |ui| {
        ui.label(text);
    });
}

fn small(ui: &mut egui::Ui, text: &str) {
    ui.label(egui::RichText::new(text).small().weak());
}

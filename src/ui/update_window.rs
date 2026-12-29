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
                UpdateStatus::UpToDate(since) => {
                    ui.label(t!("update.up_to_date"));
                    ui.add_space(4.0);
                    match &since.tag {
                        Some(tag) => ui.label(egui::RichText::new(t!("update.since_release", tag = tag)).strong()),
                        None => ui.label(egui::RichText::new(t!("update.since_start")).strong()),
                    };
                    match &since.commits {
                        Ok(c) if c.is_empty() => small(ui, t!("update.no_changes")),
                        Ok(c) => commit_list(ui, c),
                        Err(e) => small(ui, e),
                    }
                    recheck = ui.button(t!("update.check_again")).clicked();
                }
                UpdateStatus::Available(r) => {
                    ui.heading(t!("update.available", version = r.version));
                    ui.label(egui::RichText::new(t!("update.changes_since", version = crate::app::build_info::version())).strong());
                    changes(ui, r);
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

/// Notes of every newer release, newest first, in the language set.
fn changes(ui: &mut egui::Ui, r: &crate::app::updater::ReleaseInfo) {
    egui::ScrollArea::vertical().max_height(300.0).show(ui, |ui| {
        for c in &r.changes {
            let title = if c.name.trim().is_empty() { c.version.to_string() } else { c.name.clone() };
            ui.label(egui::RichText::new(title).strong());
            let notes = crate::app::updater::notes_in(&c.notes, crate::i18n::lang().code());
            if notes.is_empty() {
                small(ui, t!("update.no_notes"));
            } else {
                ui.label(notes);
            }
            ui.add_space(6.0);
        }
    });
}

fn commit_list(ui: &mut egui::Ui, commits: &[String]) {
    egui::ScrollArea::vertical().max_height(300.0).show(ui, |ui| {
        for c in commits {
            ui.label(format!("• {c}"));
        }
    });
}

fn small(ui: &mut egui::Ui, text: &str) {
    ui.label(egui::RichText::new(text).small().weak());
}

//! G3 — command search (`S` / `Strg+K`): every registered command by name.
//!
//! Unavailable commands stay in the list, greyed, with their reason. Running a
//! command goes through `app::commands::run` like every ribbon tile.

use crate::app::commands::{self, Availability, CommandSpec};
use crate::app::state::AppState;
use crate::ui::theme::{self, metrics};
use crate::ui::tips::Tip as _;
use eframe::egui;

/// Height of the list of commands.
fn list_h() -> f32 {
    #[cfg(test)]
    return crate::ui::tips::audit::height(360.0);
    #[cfg(not(test))]
    360.0
}

#[derive(Debug, Default, Clone)]
pub struct CommandSearchState {
    pub open: bool,
    pub query: String,
    /// Give the text field focus on the next frame.
    pub focus: bool,
}

impl CommandSearchState {
    pub fn open(&mut self) {
        self.open = true;
        self.query.clear();
        self.focus = true;
    }
}

fn norm(s: &str) -> String {
    s.to_lowercase()
}

/// Commands matching every word of `query` (label, short label or id), available
/// ones first, then by label. Empty query lists everything.
pub fn search(
    query: &str,
    state: &AppState,
    importing: bool,
) -> Vec<(&'static CommandSpec, Availability)> {
    let words: Vec<String> = query.split_whitespace().map(norm).collect();
    let mut hits: Vec<(&'static CommandSpec, Availability)> = commands::registry()
        .iter()
        .filter(|c| {
            let hay = norm(&format!("{} {} {}", c.label(), c.short(), c.id));
            words.iter().all(|w| hay.contains(w.as_str()))
        })
        .map(|c| (c, (c.available)(state, importing)))
        .collect();
    hits.sort_by(|a, b| {
        a.1.is_err()
            .cmp(&b.1.is_err())
            .then_with(|| a.0.label().cmp(b.0.label()))
    });
    hits
}

/// True when the search hot key was pressed (no text field focused).
pub fn hotkey_pressed(ctx: &egui::Context) -> bool {
    if ctx.wants_keyboard_input() {
        return false;
    }
    ctx.input(|i| {
        (i.key_pressed(egui::Key::S) && i.modifiers.is_none())
            || (i.key_pressed(egui::Key::K) && i.modifiers.command)
    })
}

/// Draw the search popup; returns the command id to run.
pub fn show(ctx: &egui::Context, state: &mut AppState, importing: bool) -> Option<&'static str> {
    if !state.command_search.open {
        return None;
    }
    let t = theme::tokens();
    let mut chosen = None;
    let mut close = false;
    let hits = search(&state.command_search.query, state, importing);
    let mut query = state.command_search.query.clone();
    let focus = std::mem::take(&mut state.command_search.focus);
    egui::Window::new(t!("command_search.title"))
        .id(egui::Id::new("command_search_window"))
        .collapsible(false)
        .resizable(false)
        .title_bar(false)
        .fixed_size([440.0, 0.0])
        .anchor(egui::Align2::CENTER_TOP, [0.0, metrics::APP_BAR + 40.0])
        .show(ctx, |ui| {
            let edit = ui.add(
                egui::TextEdit::singleline(&mut query)
                    .hint_text(t!("command_search.hint"))
                    .desired_width(f32::INFINITY),
            ).on_hover_text(t!("command_search.field_tip"));
            if focus {
                edit.request_focus();
            }
            ui.separator();
            egui::ScrollArea::vertical()
                .max_height(list_h())
                // (The window has no height of its own to hand on: without
                // this only three commands were in view.)
                .min_scrolled_height(list_h())
                .show(ui, |ui| {
                    for (c, avail) in hits.iter().take(40) {
                        let enabled = avail.is_ok();
                        let mut text = egui::RichText::new(c.label());
                        if !enabled {
                            text = text.color(t.text_dim.gamma_multiply(0.6));
                        }
                        let tip = crate::ui::toolbar::command_tooltip(c.id, state, importing);
                        let row = ui.horizontal(|ui| {
                            let r = ui.add_enabled(enabled, egui::Button::new(text).frame(false));
                            if let Some(k) = c.key() {
                                ui.label(egui::RichText::new(k).small().color(t.text_dim));
                            }
                            if let Err(why) = avail {
                                ui.label(egui::RichText::new(*why).small().color(t.warning));
                            }
                            r
                        });
                        if row.inner.tip(&tip).clicked() {
                            chosen = Some(c.id);
                        }
                    }
                    if hits.is_empty() {
                        ui.label(egui::RichText::new(t!("command_search.no_match")).color(t.text_dim));
                    }
                });
            if ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                chosen = hits.iter().find(|(_, a)| a.is_ok()).map(|(c, _)| c.id);
            }
            if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                close = true;
            }
        });
    state.command_search.query = query;
    if chosen.is_some() || close {
        state.command_search.open = false;
    }
    chosen
}

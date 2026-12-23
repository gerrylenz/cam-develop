//! CAM keyboard shortcuts (Phase 46) — G1: dispatched through the command layer.

use crate::app::commands::{self, CommandCtx, NativeDialogs};
use crate::app::state::AppState;
use eframe::egui;

/// Key → command id (same keys as before G1).
pub const CAM_KEYS: [(egui::Key, &str); 9] = [
    (egui::Key::Space, "sim.play_pause"),
    (egui::Key::Home, "sim.start"),
    (egui::Key::End, "sim.end"),
    (egui::Key::ArrowRight, "sim.step_fwd"),
    (egui::Key::ArrowLeft, "sim.step_back"),
    (egui::Key::CloseBracket, "sim.next_stop"),
    (egui::Key::OpenBracket, "sim.prev_stop"),
    (egui::Key::Period, "sim.next_tool"),
    (egui::Key::Comma, "sim.prev_tool"),
];

/// Strg+Z undoes, Strg+Umschalt+Z or Strg+Y does it again. In a text field
/// the keys belong to its text.
pub fn handle_undo(ctx: &egui::Context, state: &mut AppState, importing: bool) {
    use egui::{Key, Modifiers};
    if ctx.wants_keyboard_input() {
        return;
    }
    let id = ctx.input_mut(|i| {
        if i.consume_key(Modifiers::COMMAND | Modifiers::SHIFT, Key::Z) || i.consume_key(Modifiers::COMMAND, Key::Y) {
            Some("edit.redo")
        } else {
            i.consume_key(Modifiers::COMMAND, Key::Z).then_some("edit.undo")
        }
    });
    if let Some(id) = id {
        let mut dialogs = NativeDialogs;
        commands::run(id, state, &mut CommandCtx::new(&mut dialogs, importing));
        ctx.request_repaint();
    }
}

/// Handle CAM transport keys when no text field is focused.
/// Returns true if a shortcut was consumed.
pub fn handle_cam(ctx: &egui::Context, state: &mut AppState) -> bool {
    if state.cam.toolpaths.is_empty() {
        return false;
    }
    if ctx.wants_keyboard_input() {
        return false;
    }
    let pressed: Vec<&str> = ctx.input(|i| {
        CAM_KEYS
            .iter()
            .filter(|(k, _)| i.key_pressed(*k))
            .map(|(_, id)| *id)
            .collect()
    });
    let mut used = false;
    for id in pressed {
        // Keys stay silent when the command has nothing to act on (as before G1).
        if commands::availability(id, state, false).is_err() {
            continue;
        }
        let before = state.status.clone();
        let mut dialogs = NativeDialogs;
        let mut cctx = CommandCtx::new(&mut dialogs, false);
        commands::run(id, state, &mut cctx);
        used |= state.status != before || id == "sim.play_pause";
    }
    used
}

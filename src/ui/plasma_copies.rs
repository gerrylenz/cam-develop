//! Plasma: copies of the loaded part on the sheet — how many, with a web
//! between them or sharing their cuts (rectangular parts).

use crate::i18n::units::UnitField;
use crate::app::state::AppState;
use crate::cam::plasma::NestGrid;
use crate::ui::tips::Tip as _;
use eframe::egui;

/// The window (open: `state.plasma_copies_open`). „Übernehmen“ stores the
/// values in the plasma settings and plans the sheet again with its paths.
pub fn show(ctx: &egui::Context, state: &mut AppState) {
    if !state.plasma_copies_open {
        return;
    }
    let mut open = true;
    let mut apply = false;
    let mut close = false;
    let key = egui::Id::new("plasma_copies_edit");
    let saved = state.cam.tool_library.machine.cutter();
    let mut edit: (u32, f64, bool) =
        ctx.data(|d| d.get_temp(key)).unwrap_or((saved.copies.max(1), saved.web, saved.common_cut));
    let kerf = saved.material().map_or(1.0, |m| m.kerf);
    let part = crate::app::commands::stock_aabb_from_model(state).map(|bb| glam::DVec2::new(bb.size().x, bb.size().y));
    egui::Window::new(t!("plasma.copies.title"))
        .id(egui::Id::new("plasma_copies_window"))
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .show(ctx, |ui| {
            egui::Grid::new("plasma_copies_grid").num_columns(2).spacing([16.0, 8.0]).show(ui, |ui| {
                ui.label(t!("plasma.copies.count")).tip(t!("plasma.copies.count_tip"));
                ui.add(egui::DragValue::new(&mut edit.0).range(1..=999).speed(0.2)).tip(t!("plasma.copies.count_tip"));
                ui.end_row();
                ui.label(t!("plasma.copies.mode"));
                ui.vertical(|ui| {
                    ui.radio_value(&mut edit.2, false, t!("plasma.copies.web_mode")).tip(t!("plasma.copies.web_mode_tip"));
                    ui.radio_value(&mut edit.2, true, t!("plasma.copies.common_mode")).tip(t!("plasma.copies.common_mode_tip"));
                });
                ui.end_row();
                ui.label(t!("plasma.copies.web")).tip(t!("plasma.copies.web_tip"));
                ui.add_enabled(!edit.2, egui::DragValue::new(&mut edit.1).range(0.0..=200.0).unit(" mm").speed(0.1)).tip(t!("plasma.copies.web_tip"));
                ui.end_row();
            });
            ui.add_space(4.0);
            let note = if edit.2 { t!("plasma.copies.common_note") } else { t!("plasma.copies.web_note") };
            ui.label(egui::RichText::new(note).small().weak());
            if let Some(size) = part {
                let gap = if edit.2 { kerf } else { edit.1.max(kerf) };
                let g = NestGrid::for_copies(edit.0 as usize, size, gap);
                let sheet = glam::DVec2::new(g.cols as f64 * g.pitch.x - gap, g.rows as f64 * g.pitch.y - gap);
                ui.label(t!(
                    "plasma.copies.layout",
                    cols = g.cols,
                    rows = g.rows,
                    w = format!("{:.0}", sheet.x),
                    h = format!("{:.0}", sheet.y)
                ));
            }
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                apply = ui.button(t!("plasma.copies.apply")).tip(t!("plasma.copies.apply_tip")).clicked();
                close = ui.button(t!("plasma.copies.close")).clicked();
            });
        });
    if apply {
        let p = state.cam.tool_library.machine.cutter_mut();
        (p.copies, p.web, p.common_cut) = edit;
        crate::ui::setup_window::library_changed(state);
        state.plasma_replan = true;
    }
    if !open || close || apply {
        state.plasma_copies_open = false;
        ctx.data_mut(|d| d.remove::<(u32, f64, bool)>(key));
    } else {
        ctx.data_mut(|d| d.insert_temp(key, edit));
    }
}

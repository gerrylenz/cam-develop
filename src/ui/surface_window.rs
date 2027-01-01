//! „Oberfläche messen“: how close the milled surface is to the model, in
//! figures, beside those of the measurement before.

use crate::app::state::AppState;
use crate::cam::surface_measure::{LIMITS_MM, SurfaceFigures};
use crate::i18n::units::length;
use crate::ui::tips::Tip as _;
use eframe::egui;

/// Share as text: „all of it“ only when it is.
fn percent(share: f64) -> String {
    let p = (share * 1000.0).floor() / 10.0;
    if share >= 1.0 - 1e-9 { "100 %".into() } else { format!("{p:.1} %") }
}

/// The window (open while `state.cam.surface.open`).
pub fn show(ctx: &egui::Context, state: &mut AppState) {
    if !state.cam.surface.open {
        return;
    }
    let mut open = true;
    let mut again = false;
    let busy = state.cam.playback.playing || state.cam.rest_is_behind() || state.cam.rest_material_stale || state.cam.pending_seek_progress.is_some();
    let s = &state.cam.surface;
    egui::Window::new(t!("surface.title")).id(egui::Id::new("surface_window")).open(&mut open).collapsible(true).resizable(false).show(ctx, |ui| {
        if let Some(now) = &s.now {
            let state_of = |r: &crate::cam::session::surface::SurfaceReport| t!("surface.after", op = r.after, pct = format!("{:.0}", r.progress * 100.0));
            ui.label(t!("surface.now_line", state = state_of(now)));
            if let Some(b) = &s.before {
                ui.label(egui::RichText::new(t!("surface.before_line", state = state_of(b))).weak());
            }
            if s.stale {
                ui.colored_label(egui::Color32::from_rgb(200, 140, 80), t!("surface.stale"));
            }
            for (k, (name, figures)) in now.rows.iter().enumerate() {
                ui.add_space(6.0);
                ui.label(egui::RichText::new(name).strong());
                let Some(f) = figures else {
                    ui.label(t!("surface.not_seen"));
                    continue;
                };
                let old = s.before.as_ref().and_then(|b| b.rows.iter().find(|r| r.0 == *name)).and_then(|r| r.1.as_ref());
                table(ui, k, f, old);
                let at = crate::ui::cam_panel::shown_position(state, f.max_at);
                ui.label(egui::RichText::new(t!("surface.max_at", x = format!("{:.1}", at.x), y = format!("{:.1}", at.y), z = format!("{:.1}", at.z))).small().weak());
            }
            ui.add_space(6.0);
            ui.label(egui::RichText::new(t!("surface.note", ray = length(now.ray_mm, 2))).small().weak());
        }
        ui.add_space(4.0);
        again = ui.add_enabled(!busy, egui::Button::new(t!("surface.again"))).tip(t!("surface.again_tip")).clicked();
    });
    state.cam.surface.open = open;
    if again {
        crate::app::commands::measure_surface(state);
    }
}

fn table(ui: &mut egui::Ui, k: usize, f: &SurfaceFigures, old: Option<&SurfaceFigures>) {
    egui::Grid::new(("surface_grid", k)).num_columns(3).spacing([18.0, 4.0]).striped(true).show(ui, |ui| {
        let mut row = |name: String, of: &dyn Fn(&SurfaceFigures) -> String| {
            ui.label(name);
            ui.monospace(of(f));
            if let Some(o) = old {
                ui.label(egui::RichText::new(of(o)).monospace().weak());
            }
            ui.end_row();
        };
        if old.is_some() {
            row(String::new(), &|x| if std::ptr::eq(x, f) { t!("surface.now").to_string() } else { t!("surface.before").to_string() });
        }
        for (i, l) in LIMITS_MM.iter().enumerate() {
            row(t!("surface.within", limit = length(*l, 2)), &|x| percent(x.within[i]));
        }
        row(t!("surface.most").to_string(), &|x| length(x.most, 2));
        row(t!("surface.max").to_string(), &|x| length(x.max, 2));
        row(t!("surface.gouged").to_string(), &|x| if x.gouged > 0.0 { format!("{} ({:.0} mm²)", length(x.deepest, 2), x.gouged) } else { "–".into() });
        row(t!("surface.steep").to_string(), &|x| format!("{:.0} mm²", x.steep));
    });
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_share_is_never_rounded_up_to_all() {
        assert_eq!((super::percent(1.0), super::percent(0.99999), super::percent(0.905)), ("100 %".into(), "99.9 %".into(), "90.5 %".into()));
    }
}

//! „Gravurvorlage laden…“ (accepted 2026-12-19): the drawing read, shown as
//! a preview; its width on the stock (height in proportion) and the depth
//! are asked, then it is laid onto the middle of the part's top as an
//! engraving feature.

use crate::i18n::units::UnitField;
use crate::app::state::AppState;
use eframe::egui;

/// The window (open while `state.template_dialog` holds a drawing).
pub fn show(ctx: &egui::Context, state: &mut AppState) {
    let Some(mut d) = state.template_dialog.take() else { return };
    let mut open = true;
    let mut apply = false;
    let mut cancel = false;
    let size = d.template.size();
    let aspect = if size.x > 1e-9 { size.y / size.x } else { 1.0 };
    let stock = state.cam.stock.as_ref().map(|s| s.aabb.size());
    egui::Window::new(t!("template.title"))
        .id(egui::Id::new("engrave_template_window"))
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .show(ctx, |ui| {
            ui.label(egui::RichText::new(&d.name).strong());
            ui.label(
                egui::RichText::new(t!(
                    "template.natural",
                    w = format!("{:.1}", size.x),
                    h = format!("{:.1}", size.y),
                    n = d.template.rings.len()
                ))
                .small()
                .weak(),
            );
            ui.add_space(4.0);
            preview(ui, &d, egui::vec2(360.0, 220.0));
            ui.add_space(6.0);
            egui::Grid::new("engrave_template_grid").num_columns(2).spacing([16.0, 6.0]).show(ui, |ui| {
                ui.label(t!("template.width"));
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut d.width).range(0.1..=5000.0).speed(0.5).max_decimals(1).unit(" mm"));
                    ui.label(egui::RichText::new(t!("template.height", h = format!("{:.1}", d.width * aspect))).weak());
                });
                ui.end_row();
                ui.label(t!("template.scale"));
                let mut pct = if size.x > 1e-9 { d.width / size.x * 100.0 } else { 100.0 };
                if ui.add(egui::DragValue::new(&mut pct).range(0.1..=100_000.0).speed(1.0).max_decimals(1).suffix(" %")).changed() {
                    d.width = size.x * pct / 100.0;
                }
                ui.end_row();
                ui.label(t!("template.depth"));
                ui.add(egui::DragValue::new(&mut d.depth).range(0.01..=50.0).speed(0.05).max_decimals(2).unit(" mm"))
                    .on_hover_text(t!("template.depth_hint"));
                ui.end_row();
            });
            ui.add_space(4.0);
            ui.label(egui::RichText::new(t!("template.place_note")).small().weak());
            if let Some(s) = stock {
                if d.width > s.x + 1e-6 || d.width * aspect > s.y + 1e-6 {
                    ui.colored_label(egui::Color32::from_rgb(230, 150, 60), t!("template.larger_than_stock"));
                }
            }
            for n in &d.template.notes {
                ui.colored_label(egui::Color32::from_rgb(230, 150, 60), n);
            }
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                apply = ui.button(t!("template.apply")).clicked();
                cancel = ui.button(t!("template.cancel")).clicked();
            });
        });
    if apply {
        if let Err(e) = state.add_engrave_template(&d.name, &d.template, d.width, d.depth) {
            state.status = e;
        }
        return;
    }
    if open && !cancel {
        state.template_dialog = Some(d);
    }
}

/// The outlines scaled into `size` (y up).
fn preview(ui: &mut egui::Ui, d: &crate::app::state::TemplateDialog, size: egui::Vec2) {
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, ui.visuals().extreme_bg_color);
    let Some((lo, hi)) = d.template.extent() else { return };
    let ext = hi - lo;
    let pad = 10.0;
    let s = ((rect.width() - 2.0 * pad) as f64 / ext.x.max(1e-9)).min((rect.height() - 2.0 * pad) as f64 / ext.y.max(1e-9));
    let mid = (lo + hi) * 0.5;
    let to_screen = |p: glam::DVec2| {
        let q = (p - mid) * s;
        egui::pos2(rect.center().x + q.x as f32, rect.center().y - q.y as f32)
    };
    let accent = crate::ui::theme::tokens().accent;
    for r in &d.template.rings {
        let mut pts: Vec<egui::Pos2> = r.iter().map(|p| to_screen(*p)).collect();
        if let Some(f) = pts.first().copied() {
            pts.push(f);
        }
        painter.add(egui::Shape::line(pts, egui::Stroke::new(1.2_f32, accent)));
    }
}

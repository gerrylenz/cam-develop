//! „Zeichnung auflegen…“: a drawing (DXF, SVG) on the part, seen from above.
//! It is pushed about with the mouse or placed by numbers, and engraved,
//! milled as pockets, cut through the part or cut out of it
//! ([`crate::app::drawing`]).

use crate::app::drawing::{DrawingDialog, DrawingUse};
use crate::app::state::AppState;
use crate::i18n::units::UnitField;
use eframe::egui;
use glam::DVec2;
use std::path::PathBuf;
use std::sync::mpsc::TryRecvError;

const WARN: egui::Color32 = egui::Color32::from_rgb(230, 150, 60);

/// The window (open while `state.template_dialog` holds a drawing). Returns
/// the STEP file of parts cut out, to import.
pub fn show(ctx: &egui::Context, state: &mut AppState, importing: bool) -> Option<PathBuf> {
    let mut d = state.template_dialog.take()?;
    if let Some(rx) = state.drawing_job.take() {
        match rx.try_recv() {
            Ok(Ok(path)) => return state.take_drawing(&d, path),
            Ok(Err(e)) => d.error = Some(e),
            Err(TryRecvError::Empty) => state.drawing_job = Some(rx),
            Err(TryRecvError::Disconnected) => d.error = Some(t!("drawing.not_written").into()),
        }
    }
    let busy = state.drawing_job.is_some();
    let mut open = true;
    let mut apply = false;
    let mut cancel = false;
    let size = d.template.size();
    let aspect = if size.x > 1e-9 { size.y / size.x } else { 1.0 };
    let bad = state.drawing_check(&d).err();
    let before = (d.place, d.what, d.depth);
    egui::Window::new(t!("template.title"))
        .id(egui::Id::new("engrave_template_window"))
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .show(ctx, |ui| {
            ui.label(egui::RichText::new(&d.name).strong());
            ui.label(
                egui::RichText::new(t!("template.natural", w = format!("{:.1}", size.x), h = format!("{:.1}", size.y), n = d.template.rings.len()))
                    .small()
                    .weak(),
            );
            ui.add_space(4.0);
            ui.add_enabled_ui(!busy, |ui| {
                ui.horizontal(|ui| {
                    for u in DrawingUse::ALL {
                        let why = state.drawing_refused(u);
                        let r = ui.add_enabled(why.is_none(), egui::SelectableLabel::new(d.what == u, u.label()));
                        let r = r.on_hover_text(u.note()).on_disabled_hover_text(why.unwrap_or_default());
                        if r.clicked() {
                            d.what = u;
                        }
                    }
                });
                ui.add(egui::Label::new(egui::RichText::new(d.what.note()).small().weak()).wrap());
                ui.add_space(4.0);
                ui.horizontal_top(|ui| {
                    top_view(ui, &mut d, bad.is_some());
                    ui.add_space(8.0);
                    fields(ui, &mut d, aspect);
                });
            });
            ui.add_space(4.0);
            for n in &d.template.notes {
                ui.colored_label(WARN, n);
            }
            if let Some(e) = bad.as_ref().or(d.error.as_ref()) {
                ui.colored_label(WARN, e);
            }
            if d.what != DrawingUse::Engrave && state.something_made() {
                ui.label(egui::RichText::new(t!("drawing.drops_plan")).small().weak());
            }
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                apply = ui.add_enabled(bad.is_none() && !busy && !importing, egui::Button::new(t!("template.apply"))).clicked();
                cancel = ui.button(t!("template.cancel")).clicked();
                if busy {
                    ui.spinner();
                }
            });
        });
    if before != (d.place, d.what, d.depth) {
        d.error = None;
    }
    if !open || cancel {
        state.drawing_job = None;
        return None;
    }
    if apply {
        if d.what == DrawingUse::Engrave {
            match state.engrave_drawing(&d.name, &d.template, &d.place, d.depth, d.follow_lines, d.mantle()) {
                Ok(_) => return None,
                Err(e) => d.error = Some(e),
            }
        } else {
            match state.drawing_job(&d) {
                Ok((job, model)) => {
                    let (tx, rx) = std::sync::mpsc::channel();
                    let ctx = ctx.clone();
                    std::thread::spawn(move || {
                        let _ = tx.send(crate::cad::drawing::make(&job, &model));
                        ctx.request_repaint();
                    });
                    d.error = None;
                    state.drawing_job = Some(rx);
                }
                Err(e) => d.error = Some(e),
            }
        }
    }
    state.template_dialog = Some(d);
    None
}

fn fields(ui: &mut egui::Ui, d: &mut DrawingDialog, aspect: f64) {
    let natural = d.template.size().x;
    let corner = d.area().0;
    egui::Grid::new("engrave_template_grid").num_columns(2).spacing([14.0, 6.0]).show(ui, |ui| {
        ui.label(t!("template.width"));
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut d.place.width).range(0.1..=5000.0).speed(0.5).max_decimals(2).unit(" mm"));
            ui.label(egui::RichText::new(t!("template.height", h = format!("{:.1}", d.place.width * aspect))).weak());
        });
        ui.end_row();
        ui.label(t!("template.scale"));
        let mut pct = if natural > 1e-9 { d.place.width / natural * 100.0 } else { 100.0 };
        if ui.add(egui::DragValue::new(&mut pct).range(0.1..=100_000.0).speed(1.0).max_decimals(1).suffix(" %")).changed() {
            d.place.width = natural * pct / 100.0;
        }
        ui.end_row();
        for (label, v, from) in [(t!("drawing.x"), &mut d.place.center.x, corner.x), (t!("drawing.y"), &mut d.place.center.y, corner.y)] {
            ui.label(label).on_hover_text(t!("drawing.xy_hint"));
            let mut at = *v - from;
            if ui.add(egui::DragValue::new(&mut at).speed(0.5).max_decimals(2).unit(" mm")).on_hover_text(t!("drawing.xy_hint")).changed() {
                *v = from + at;
            }
            ui.end_row();
        }
        ui.label(t!("drawing.angle"));
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut d.place.angle_deg).range(-360.0..=360.0).speed(1.0).max_decimals(2).suffix("°"));
            if ui.button("+90°").clicked() {
                d.place.angle_deg = (d.place.angle_deg + 90.0).rem_euclid(360.0);
            }
        });
        ui.end_row();
        ui.label("");
        ui.checkbox(&mut d.place.mirror, t!("drawing.mirror"));
        ui.end_row();
        ui.label("");
        if ui.button(t!("drawing.centre")).clicked() {
            let (lo, hi) = d.area();
            d.place.center = 0.5 * (lo + hi);
        }
        ui.end_row();
        if d.what == DrawingUse::Engrave && !d.mantles.is_empty() {
            ui.label("");
            ui.checkbox(&mut d.wind, t!("drawing.wind")).on_hover_text(t!("drawing.wind_hint"));
            ui.end_row();
        }
        if d.what == DrawingUse::Engrave {
            ui.label(t!("drawing.engrave_what"));
            ui.vertical(|ui| {
                ui.radio_value(&mut d.follow_lines, true, t!("drawing.engrave_lines")).on_hover_text(t!("drawing.engrave_lines_hint"));
                ui.radio_value(&mut d.follow_lines, false, t!("drawing.engrave_areas")).on_hover_text(t!("drawing.engrave_areas_hint"));
            });
            ui.end_row();
        }
        if d.what.has_depth() {
            ui.label(t!("template.depth"));
            let r = ui.add(egui::DragValue::new(&mut d.depth).range(0.01..=500.0).speed(0.05).max_decimals(2).unit(" mm"));
            if d.what == DrawingUse::Engrave {
                r.on_hover_text(t!("template.depth_hint"));
            }
            ui.end_row();
        }
    });
}

/// The part from above (y up) with the drawing on it, which the mouse moves.
fn top_view(ui: &mut egui::Ui, d: &mut DrawingDialog, bad: bool) {
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(420.0, 300.0), egui::Sense::drag());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, ui.visuals().extreme_bg_color);
    let (lo, hi) = d.area();
    let mantle = d.mantle().copied();
    let ext = (hi - lo).max(DVec2::splat(1e-9));
    let pad = 24.0;
    let s = ((rect.width() - 2.0 * pad) as f64 / ext.x).min((rect.height() - 2.0 * pad) as f64 / ext.y);
    if resp.dragged() {
        let by = resp.drag_delta();
        d.place.center += DVec2::new(by.x as f64, -by.y as f64) / s;
    }
    let mid = (lo + hi) * 0.5;
    let at = |p: DVec2| {
        let q = (p - mid) * s;
        egui::pos2(rect.center().x + q.x as f32, rect.center().y - q.y as f32)
    };
    let t = crate::ui::theme::tokens();
    if let Some(m) = &mantle {
        // Unrolled: its top in the middle, the sides a quarter turn off it.
        let side = m.dir.cross(glam::DVec3::Z).truncate() * m.radius * std::f64::consts::FRAC_PI_2;
        for k in [-1.0, 0.0, 1.0] {
            let from = m.start.truncate() + side * k;
            let line = [at(from), at(from + m.dir.truncate() * m.length)];
            painter.extend(egui::Shape::dashed_line(&line, egui::Stroke::new(1.0_f32, t.text_dim), if k == 0.0 { 8.0 } else { 3.0 }, 5.0));
        }
        painter.text(rect.left_top() + egui::vec2(8.0, 6.0), egui::Align2::LEFT_TOP, t!("drawing.unrolled", d = format!("{:.1}", 2.0 * m.radius)), egui::FontId::proportional(11.0), t.text_dim);
    }
    for l in d.lines.iter().filter(|_| mantle.is_none()) {
        painter.add(egui::Shape::line(l.iter().map(|p| at(*p)).collect(), egui::Stroke::new(1.0_f32, t.text_dim)));
    }
    if d.lines.is_empty() || mantle.is_some() {
        painter.rect_stroke(egui::Rect::from_two_pos(at(lo), at(hi)), 0.0, egui::Stroke::new(1.0_f32, t.text_dim), egui::StrokeKind::Middle);
    }
    let color = if bad { WARN } else { t.accent };
    for r in d.template.placed_at(&d.place) {
        painter.add(egui::Shape::closed_line(r.iter().map(|p| at(*p)).collect(), egui::Stroke::new(1.6_f32, color)));
    }
    resp.on_hover_cursor(egui::CursorIcon::Grab);
}

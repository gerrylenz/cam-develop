//! „Zeichnung auflegen…“ and „Text…“: a drawing (DXF, SVG) or a text on the
//! part, seen from above.
//! It is pushed about with the mouse or placed by numbers, and engraved,
//! milled as pockets, cut through the part or cut out of it
//! ([`crate::app::drawing`]).

use crate::ui::tips::Tip as _;
use crate::app::drawing::{DrawingDialog, DrawingUse, Written, TEXT_HEIGHT};
use crate::app::fonts;
use crate::app::state::AppState;
use crate::cam::lettering::Align;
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
    let mut unread = None;
    let font = d.text.as_ref().map(|w| w.font.style.clone());
    let title = match (d.edit.is_some(), d.text.is_some()) {
        (false, false) => t!("template.title"),
        (false, true) => t!("lettering.title"),
        (true, false) => t!("template.title_edit"),
        (true, true) => t!("lettering.title_edit"),
    };
    egui::Window::new(title)
        .id(egui::Id::new("engrave_template_window"))
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .show(ctx, |ui| {
            if let Some(w) = d.text.as_mut() {
                unread = ui.add_enabled_ui(!busy, |ui| text_fields(ui, w)).inner.err();
            } else {
                ui.label(egui::RichText::new(&d.name).strong());
                ui.label(
                    egui::RichText::new(t!("template.natural", w = format!("{:.1}", size.x), h = format!("{:.1}", size.y), n = d.template.rings.len()))
                        .small()
                        .weak(),
                );
            }
            ui.add_space(4.0);
            ui.add_enabled_ui(!busy, |ui| {
                // (Changed, it stays the engraving it is.)
                ui.horizontal(|ui| {
                    for u in DrawingUse::ALL.into_iter().filter(|_| d.edit.is_none()) {
                        let lines = d.template.strokes && u != DrawingUse::Engrave;
                        let why = state.drawing_refused(u).or(lines.then(|| t!("lettering.lines_only")));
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
                    fields(ui, &mut d, aspect, state.cam.is_laser());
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
                apply = ui.add_enabled(bad.is_none() && !busy && !importing, egui::Button::new(t!("template.apply"))).tip(t!("template.apply_tip")).clicked();
                cancel = ui.button(t!("template.cancel")).clicked();
                if busy {
                    ui.spinner();
                }
            });
        });
    if before != (d.place, d.what, d.depth) {
        d.error = None;
    }
    let new_font = d.text.as_ref().map(|w| w.font.style.clone());
    if let Some(e) = unread.or(d.write_text().err()) {
        d.error = Some(e);
    } else if new_font != font {
        d.error = None;
    }
    if !open || cancel {
        state.drawing_job = None;
        return None;
    }
    if apply {
        state.text_setup = d.text_setup().or(state.text_setup.take());
        if d.what == DrawingUse::Engrave {
            match state.lay_drawing(&d) {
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

/// The text itself, its font and how it is set. Err: a font chosen that
/// cannot be read (the one before stays).
fn text_fields(ui: &mut egui::Ui, w: &mut Written) -> Result<(), String> {
    let l = &mut w.letters;
    let edit = ui.add(egui::TextEdit::multiline(&mut l.text).id(egui::Id::new("lettering_text")).desired_rows(2).desired_width(f32::INFINITY).hint_text(t!("lettering.hint"))).tip(t!("lettering.text_tip"));
    let first = egui::Id::new("lettering_first");
    let now = ui.ctx().cumulative_pass_nr();
    if ui.data(|m| m.get_temp::<u64>(first)).is_none_or(|seen| now > seen + 1) {
        // Just opened: typing replaces the text there.
        edit.request_focus();
        let mut s = egui::TextEdit::load_state(ui.ctx(), edit.id).unwrap_or_default();
        s.cursor.set_char_range(Some(egui::text::CCursorRange::two(egui::text::CCursor::new(0), egui::text::CCursor::new(l.text.chars().count()))));
        s.store(ui.ctx(), edit.id);
    }
    ui.data_mut(|m| m.insert_temp(first, now));
    let mut chosen = Ok(());
    ui.horizontal(|ui| {
        ui.label(t!("lettering.font")).tip(t!("lettering.font_tip"));
        let mut family: Option<fonts::Family> = None;
        egui::ComboBox::from_id_salt("lettering_font")
            .selected_text(&w.font.family)
            .width(260.0)
            .height(420.0)
            .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside)
            .show_ui(ui, |ui| {
                ui.add(egui::TextEdit::singleline(&mut w.search).hint_text(t!("lettering.search")).desired_width(f32::INFINITY));
                ui.horizontal(|ui| {
                    let r = ui.button(t!("lettering.own_folder"));
                    let hint = fonts::own_folder().map(|d| t!("lettering.own_folder_hint", dir = d.display())).unwrap_or_default();
                    if r.on_hover_text(hint).clicked() {
                        chosen = fonts::open_own_folder();
                    }
                });
                // Fonts copied there meanwhile appear.
                ui.ctx().request_repaint_after(std::time::Duration::from_secs(1));
                ui.checkbox(&mut w.only_lines, t!("lettering.only_lines")).on_hover_text(t!("lettering.only_lines_hint"));
                let Some(all) = fonts::all() else {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(t!("lettering.searching"));
                    });
                    ui.ctx().request_repaint_after(std::time::Duration::from_millis(100));
                    return;
                };
                let search = w.search.trim().to_lowercase();
                let found: Vec<_> = all.iter().filter(|f| f.name.to_lowercase().contains(&search) && (f.lines || !w.only_lines) && f.offered(&l.text).next().is_some()).collect();
                if found.is_empty() && search.is_empty() {
                    ui.label(t!("lettering.no_font"));
                }
                family = crate::ui::font_names::list(ui, &found, &w.font.family).cloned();
                if family.is_some() {
                    ui.memory_mut(|m| m.close_popup());
                }
            })
            .response
            .tip(t!("lettering.font_tip"));
        if let Some(f) = family {
            // The same style again where the family has it.
            let style = f.offered(&l.text).find(|s| s.name == w.font.style.name).or_else(|| f.offered(&l.text).next());
            chosen = style.map_or(Ok(()), |s| fonts::load(&f.name, s).map(|f| w.font = f));
        }
        let all = fonts::all().unwrap_or_default();
        let styles: Vec<_> = all.iter().find(|f| f.name == w.font.family).map_or(Vec::new(), |f| f.offered(&l.text).collect());
        let mut style = None;
        ui.add_enabled_ui(styles.iter().any(|s| **s != w.font.style), |ui| {
            egui::ComboBox::from_id_salt("lettering_style").selected_text(&w.font.style.name).width(130.0).show_ui(ui, |ui| {
                for s in &styles {
                    if ui.selectable_label(**s == w.font.style, &s.name).clicked() {
                        style = Some(*s);
                    }
                }
            })
            .response
            .tip(t!("lettering.style_tip"));
        });
        if let Some(s) = style {
            let name = w.font.family.clone();
            chosen = fonts::load(&name, s).map(|f| w.font = f);
        }
    });
    let l = &mut w.letters;
    let lines = l.text.lines().count() > 1;
    ui.horizontal(|ui| {
        ui.label(t!("lettering.height")).on_hover_text(t!("lettering.height_hint"));
        ui.add(egui::DragValue::new(&mut l.height).range(TEXT_HEIGHT.0..=TEXT_HEIGHT.1).speed(0.1).max_decimals(2).unit(" mm")).on_hover_text(t!("lettering.height_hint"));
        ui.label(t!("lettering.spacing")).on_hover_text(t!("lettering.spacing_hint"));
        ui.add(egui::DragValue::new(&mut l.spacing).range(-50.0..=300.0).speed(0.5).max_decimals(1).suffix(" %")).on_hover_text(t!("lettering.spacing_hint"));
        ui.add_enabled_ui(lines, |ui| {
            ui.label(t!("lettering.line")).tip(t!("lettering.line_tip"));
            ui.add(egui::DragValue::new(&mut l.line).range(30.0..=400.0).speed(1.0).max_decimals(0).suffix(" %")).tip(t!("lettering.line_tip"));
            for (a, name) in [(Align::Left, t!("lettering.left")), (Align::Centre, t!("lettering.centre")), (Align::Right, t!("lettering.right"))] {
                ui.selectable_value(&mut l.align, a, name).tip(t!("lettering.align_tip"));
            }
        });
    });
    chosen
}

fn fields(ui: &mut egui::Ui, d: &mut DrawingDialog, aspect: f64, laser: bool) {
    let natural = d.template.size().x;
    let corner = d.area().0;
    egui::Grid::new("engrave_template_grid").num_columns(2).spacing([14.0, 6.0]).show(ui, |ui| {
        ui.label(t!("template.width")).tip(t!("template.width_tip"));
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut d.place.width).range(crate::app::drawing::MIN_WIDTH..=5000.0).speed(0.5).max_decimals(2).unit(" mm")).tip(t!("template.width_tip"));
            ui.label(egui::RichText::new(t!("template.height", h = format!("{:.1}", d.place.width * aspect * d.place.stretch))).weak());
        });
        ui.end_row();
        // A text is set anew in every size: its letters' height says it.
        if d.text.is_none() {
            ui.label(t!("template.scale")).tip(t!("template.scale_tip"));
            let mut pct = if natural > 1e-9 { d.place.width / natural * 100.0 } else { 100.0 };
            if ui.add(egui::DragValue::new(&mut pct).range(0.1..=100_000.0).speed(1.0).max_decimals(1).suffix(" %")).tip(t!("template.scale_tip")).changed() {
                d.place.width = natural * pct / 100.0;
            }
            ui.end_row();
        }
        if (d.place.stretch - 1.0).abs() > 1e-6 {
            ui.label(t!("template.stretch")).on_hover_text(t!("template.stretch_hint"));
            ui.horizontal(|ui| {
                let mut pct = d.place.stretch * 100.0;
                if ui.add(egui::DragValue::new(&mut pct).range(1.0..=10_000.0).speed(1.0).max_decimals(1).suffix(" %")).on_hover_text(t!("template.stretch_hint")).changed() {
                    d.place.stretch = pct / 100.0;
                }
                if ui.button(t!("template.unstretch")).tip(t!("template.unstretch_tip")).clicked() {
                    d.place.stretch = 1.0;
                }
            });
            ui.end_row();
        }
        for (label, v, from) in [(t!("drawing.x"), &mut d.place.center.x, corner.x), (t!("drawing.y"), &mut d.place.center.y, corner.y)] {
            ui.label(label).on_hover_text(t!("drawing.xy_hint"));
            let mut at = *v - from;
            if ui.add(egui::DragValue::new(&mut at).speed(0.5).max_decimals(2).unit(" mm")).on_hover_text(t!("drawing.xy_hint")).changed() {
                *v = from + at;
            }
            ui.end_row();
        }
        ui.label(t!("drawing.angle")).tip(t!("drawing.angle_tip"));
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut d.place.angle_deg).range(-360.0..=360.0).speed(1.0).max_decimals(2).suffix("°")).tip(t!("drawing.angle_tip"));
            if ui.button("+90°").tip(t!("drawing.quarter_tip")).clicked() {
                d.place.angle_deg = (d.place.angle_deg + 90.0).rem_euclid(360.0);
            }
        });
        ui.end_row();
        ui.label("");
        ui.checkbox(&mut d.place.mirror, t!("drawing.mirror")).tip(t!("drawing.mirror_tip"));
        ui.end_row();
        ui.label("");
        if ui.button(t!("drawing.centre")).tip(t!("drawing.centre_tip")).clicked() {
            let (lo, hi) = d.area();
            d.place.center = 0.5 * (lo + hi);
        }
        ui.end_row();
        if d.what == DrawingUse::Engrave && !d.mantles.is_empty() {
            ui.label("");
            ui.checkbox(&mut d.wind, t!("drawing.wind")).on_hover_text(t!("drawing.wind_hint"));
            ui.end_row();
        }
        if d.what == DrawingUse::Engrave && !d.template.strokes {
            ui.label(t!("drawing.engrave_what"));
            ui.vertical(|ui| {
                ui.radio_value(&mut d.follow_lines, true, t!("drawing.engrave_lines")).on_hover_text(t!("drawing.engrave_lines_hint"));
                ui.radio_value(&mut d.follow_lines, false, t!("drawing.engrave_areas")).on_hover_text(t!("drawing.engrave_areas_hint"));
            });
            ui.end_row();
        }
        // Under the laser power and feed decide how deep it gets.
        if d.what.has_depth() && !laser {
            let tip = if d.what == DrawingUse::Engrave { t!("template.depth_hint") } else { t!("template.depth_tip") };
            ui.label(t!("template.depth")).tip(tip);
            ui.add(egui::DragValue::new(&mut d.depth).range(0.01..=500.0).speed(0.05).max_decimals(2).unit(" mm")).tip(tip);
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

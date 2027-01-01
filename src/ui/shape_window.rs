//! Ribbon „Formen“: a simple part from its sizes, without a CAD file
//! ([`crate::cad::shapes`]). It takes the place of the loaded part, or lies
//! down beside it.

use crate::app::state::AppState;
use crate::cad::shapes::{self, BarAxis, CORNERS, MAX_MM, MIN_MM, ShapeKind, ShapeSpec, TriangleKind};
use crate::i18n::units::UnitField;
use crate::ui::tips::Tip as _;
use eframe::egui;
use glam::{DVec2, DVec3};
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, TryRecvError, channel};

#[derive(Default)]
pub struct ShapeWindow {
    /// The sizes entered last; kept between sessions.
    pub spec: ShapeSpec,
    pub open: bool,
    /// The STEP file being written, and whether it goes beside the model.
    job: Option<(Receiver<Result<PathBuf, String>>, bool)>,
    error: Option<String>,
}

impl ShapeWindow {
    pub fn open(&mut self, kind: ShapeKind) {
        if self.job.is_none() {
            self.spec.kind = kind;
            self.error = None;
        }
        self.open = true;
    }

    fn start(&mut self, beside: bool, ctx: &egui::Context) {
        let (tx, rx) = channel();
        let (spec, ctx) = (self.spec.clone(), ctx.clone());
        self.error = None;
        self.job = Some((rx, beside));
        std::thread::spawn(move || {
            let _ = tx.send(shapes::folder().and_then(|dir| shapes::make(&spec, &dir)));
            ctx.request_repaint();
        });
    }

    /// The file just written, and whether it goes beside the model.
    fn poll(&mut self) -> Option<(PathBuf, bool)> {
        let (rx, beside) = self.job.take()?;
        match rx.try_recv() {
            Ok(Ok(path)) => {
                self.open = false;
                return Some((path, beside));
            }
            Ok(Err(e)) => self.error = Some(e),
            Err(TryRecvError::Empty) => self.job = Some((rx, beside)),
            Err(TryRecvError::Disconnected) => self.error = Some(t!("shapes.not_written").into()),
        }
        None
    }
}

const PREVIEW: egui::Vec2 = egui::vec2(300.0, 230.0);

/// Towards the viewer: X to the lower right, Y to the upper right, Z up, as
/// in the picture of the stock window.
const TO_VIEWER: DVec3 = DVec3::new(1.0, -1.0, 1.0);

fn on_screen(p: DVec3) -> DVec2 {
    let (c, s) = (0.75_f64.sqrt(), 0.5);
    DVec2::new((p.x + p.y) * c, (p.x - p.y) * s - p.z)
}

/// The body as it will lie, in its proportions.
fn preview(ui: &mut egui::Ui, spec: &ShapeSpec) {
    use egui::{Color32, Pos2, Shape, Stroke};
    let (rect, _) = ui.allocate_exact_size(PREVIEW, egui::Sense::hover());
    let t = crate::ui::theme::tokens();
    let painter = ui.painter_at(rect);
    let (outer, inner) = spec.outline();
    let depth = spec.depth();
    let (mut lo, mut hi) = (DVec2::INFINITY, DVec2::NEG_INFINITY);
    for q in outer.iter().flat_map(|p| [0.0, depth].map(|w| on_screen(spec.place(*p, w)))) {
        (lo, hi) = (lo.min(q), hi.max(q));
    }
    let size = (hi - lo).max(DVec2::splat(1e-6));
    let scale = ((rect.width() as f64 - 24.0) / size.x).min((rect.height() as f64 - 24.0) / size.y);
    let at = |p: DVec2, w: f64| -> Pos2 {
        let q = (on_screen(spec.place(p, w)) - (lo + hi) * 0.5) * scale;
        rect.center() + egui::vec2(q.x as f32, q.y as f32)
    };
    let edge = Stroke::new(1.4_f32, t.text);
    let shade = |n: DVec3| {
        let light = (0.55 + 0.45 * n.dot(DVec3::new(0.35, -0.25, 0.9).normalize()).max(0.0)) as f32;
        let c = t.accent;
        Color32::from_rgb((c.r() as f32 * light) as u8, (c.g() as f32 * light) as u8, (c.b() as f32 * light) as u8)
    };
    let along = (spec.place(DVec2::ZERO, 1.0) - spec.place(DVec2::ZERO, 0.0)).normalize();
    // The end looked at.
    let (near, far) = if along.dot(TO_VIEWER) > 0.0 { (depth, 0.0) } else { (0.0, depth) };
    let sides = |points: &[DVec2], turn: f64| {
        let n = points.len();
        let round = n > *CORNERS.end() as usize;
        let normal = |i: usize| {
            let d = points[(i + 1) % n] - points[i];
            let o = spec.place(DVec2::ZERO, 0.0);
            (spec.place(DVec2::new(d.y, -d.x), 0.0) - o).normalize() * turn
        };
        let seen: Vec<bool> = (0..n).map(|i| normal(i).dot(TO_VIEWER) > 1e-9).collect();
        for i in (0..n).filter(|i| seen[*i]) {
            let (a, b) = (points[i], points[(i + 1) % n]);
            let c = shade(normal(i));
            // The thin line closes the seam to the next one.
            painter.add(Shape::convex_polygon(vec![at(a, near), at(b, near), at(b, far), at(a, far)], c, Stroke::new(0.7_f32, c)));
        }
        for i in (0..n).filter(|i| seen[*i]) {
            painter.line_segment([at(points[i], far), at(points[(i + 1) % n], far)], edge);
            for (k, other) in [(i, (i + n - 1) % n), ((i + 1) % n, (i + 1) % n)] {
                // On a circle only where the wall turns away.
                if !round || !seen[other] {
                    painter.line_segment([at(points[k], near), at(points[k], far)], edge);
                }
            }
        }
    };
    if let Some(i) = &inner {
        sides(i, -1.0);
    }
    sides(&outer, 1.0);
    let cap = shade(if near > far { along } else { -along });
    let n = outer.len();
    let ring = |p: &[DVec2]| p.iter().map(|q| at(*q, near)).collect::<Vec<_>>();
    match &inner {
        Some(i) => {
            for k in 0..n {
                let l = (k + 1) % n;
                painter.add(Shape::convex_polygon(vec![at(outer[k], near), at(outer[l], near), at(i[l], near), at(i[k], near)], cap, Stroke::new(0.7_f32, cap)));
            }
            painter.add(Shape::closed_line(ring(i), edge));
        }
        None => {
            painter.add(Shape::convex_polygon(ring(&outer), cap, Stroke::NONE));
        }
    }
    painter.add(Shape::closed_line(ring(&outer), edge));
}

fn sizes(ui: &mut egui::Ui, s: &mut ShapeSpec) {
    use ShapeKind as K;
    crate::ui::tips::rows(ui, egui::Id::new("shape_size_tips"), |ui| {
    let name = |ui: &mut egui::Ui, key: &str| {
        crate::ui::tips::row_begins(ui, crate::ui::tips::of(key));
        ui.label(crate::i18n::tr(key));
    };
    egui::Grid::new("shape_sizes").num_columns(2).spacing([14.0, 7.0]).show(ui, |ui| {
        let row = |ui: &mut egui::Ui, key: &str, v: &mut f64| {
            name(ui, key);
            ui.add(egui::DragValue::new(v).speed(0.5).range(MIN_MM..=MAX_MM).unit(" mm").max_decimals(3));
            ui.end_row();
        };
        match s.kind {
            K::Rect | K::Frame => {
                row(ui, "shapes.length_x", &mut s.len_x);
                row(ui, "shapes.width_y", &mut s.len_y);
                if s.kind == K::Frame {
                    row(ui, "shapes.wall", &mut s.frame_wall);
                }
            }
            K::Triangle => {
                name(ui, "shapes.triangle");
                ui.vertical(|ui| {
                    ui.radio_value(&mut s.triangle, TriangleKind::Equal, t!("shapes.triangle_equal"));
                    ui.radio_value(&mut s.triangle, TriangleKind::Isosceles, t!("shapes.triangle_isosceles"));
                    ui.radio_value(&mut s.triangle, TriangleKind::Right, t!("shapes.triangle_right"));
                });
                ui.end_row();
                row(ui, "shapes.base", &mut s.len_x);
                if s.triangle != TriangleKind::Equal {
                    row(ui, "shapes.triangle_height", &mut s.len_y);
                }
            }
            K::Polygon => {
                name(ui, "shapes.corners");
                ui.add(egui::DragValue::new(&mut s.corners).speed(0.05).range(CORNERS));
                ui.end_row();
                row(ui, "shapes.flats", &mut s.flats);
            }
            K::Disc | K::Shaft | K::Tube => {
                row(ui, "shapes.diameter", &mut s.diameter);
                if s.kind == K::Tube {
                    row(ui, "shapes.wall", &mut s.tube_wall);
                    name(ui, "shapes.bore");
                    ui.label(crate::i18n::units::shown(format!("{:.2} mm", (s.diameter - 2.0 * s.tube_wall).max(0.0))));
                    ui.end_row();
                }
            }
        }
        if s.kind.bar() {
            row(ui, "shapes.length", &mut s.length);
            name(ui, "shapes.axis");
            ui.horizontal(|ui| {
                ui.selectable_value(&mut s.axis, BarAxis::X, t!("shapes.axis_x"));
                ui.selectable_value(&mut s.axis, BarAxis::Y, t!("shapes.axis_y"));
                ui.selectable_value(&mut s.axis, BarAxis::Z, t!("shapes.axis_z"));
            });
            ui.end_row();
        } else {
            row(ui, "shapes.height", &mut s.height);
        }
    });
    });
}

/// The window. Returns the STEP file of a new part to import.
pub fn show(ctx: &egui::Context, state: &mut AppState, importing: bool) -> Option<PathBuf> {
    if let Some((path, beside)) = state.shapes.poll() {
        if !beside && !importing {
            state.pending_shape = Some((path.clone(), state.shapes.spec.stock()));
            return Some(path);
        }
        // Asked again: another part may have come in the meantime.
        match crate::app::commands::can_add_parts(state, importing) {
            Ok(()) if beside => state.arrange.add_files(vec![path]),
            Ok(()) => {}
            Err(why) => state.status = why.into(),
        }
        return None;
    }
    if !state.shapes.open {
        return None;
    }
    let loaded = state.document.is_some();
    let made = state.something_made();
    let beside = crate::app::commands::can_add_parts(state, importing);
    let w = &mut state.shapes;
    let mut start = None;
    let mut close = false;
    let modal = egui::Modal::new(egui::Id::new("shape_window")).show(ctx, |ui| {
        ui.set_width(620.0);
        let busy = w.job.is_some();
        ui.heading(t!("shapes.title"));
        ui.separator();
        ui.add_enabled_ui(!busy, |ui| {
            ui.horizontal(|ui| {
                for k in ShapeKind::ALL {
                    ui.selectable_value(&mut w.spec.kind, k, k.label()).tip(t!("shapes.kind_tip"));
                }
            });
            ui.add_space(8.0);
            ui.horizontal_top(|ui| {
                preview(ui, &w.spec);
                ui.add_space(12.0);
                sizes(ui, &mut w.spec);
            });
        });
        let bad = w.spec.check().err();
        if let Some(e) = bad.as_ref().or(w.error.as_ref()) {
            ui.colored_label(ui.visuals().warn_fg_color, e);
        }
        ui.label(egui::RichText::new(if w.spec.stock().form == crate::cam::stock_spec::StockForm::Round { t!("shapes.stock_round") } else { t!("shapes.stock_rect") }).small().weak());
        if loaded {
            let note = if made { t!("shapes.replaces_plan") } else { t!("shapes.replaces") };
            ui.label(egui::RichText::new(note).small().weak());
        }
        ui.separator();
        ui.with_layout(egui::Layout::right_to_left(egui::Align::TOP), |ui| {
            use crate::ui::chrome::{icon_button, icon_button_enabled};
            close |= icon_button(ui, "close", t!("common.cancel")).clicked();
            let ready = bad.is_none() && !busy && !importing;
            if icon_button_enabled(ui, ready, "check", if loaded { t!("shapes.replace") } else { t!("shapes.create") }).tip(t!("shapes.create_tip")).clicked() {
                start = Some(false);
            }
            if loaded {
                let r = icon_button_enabled(ui, ready && beside.is_ok(), "part_add", t!("shapes.beside"));
                if r.tip(beside.err().unwrap_or(t!("shapes.beside_tip"))).clicked() {
                    start = Some(true);
                }
            }
            if busy {
                ui.spinner();
            }
        });
    });
    if let Some(beside) = start {
        w.start(beside, ctx);
    } else if close || modal.should_close() {
        // What is still being written is not taken any more.
        (w.open, w.job) = (false, None);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn draw(s: &mut AppState) -> (Option<PathBuf>, String) {
        let ctx = egui::Context::default();
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 800.0));
        let (mut made, mut text) = (None, String::new());
        for _ in 0..2 {
            let out = ctx.run(egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ctx| made = made.take().or(show(ctx, s, false)));
            text.clear();
            for c in out.shapes {
                collect(&c.shape, &mut text);
            }
        }
        (made, text)
    }

    fn collect(s: &egui::Shape, to: &mut String) {
        match s {
            egui::Shape::Text(t) => {
                to.push_str(t.galley.text());
                to.push('\n');
            }
            egui::Shape::Vec(v) => v.iter().for_each(|s| collect(s, to)),
            _ => {}
        }
    }

    #[test]
    fn every_shape_shows_its_sizes_and_the_written_part_is_handed_over_once() {
        let mut s = AppState::default();
        for (kind, want) in [
            (ShapeKind::Rect, t!("shapes.length_x")),
            (ShapeKind::Frame, t!("shapes.wall")),
            (ShapeKind::Triangle, t!("shapes.triangle_right")),
            (ShapeKind::Polygon, t!("shapes.corners")),
            (ShapeKind::Disc, t!("shapes.diameter")),
            (ShapeKind::Shaft, t!("shapes.axis_x")),
            (ShapeKind::Tube, t!("shapes.bore")),
        ] {
            let mut dialogs = crate::app::commands::NativeDialogs;
            let mut ctx = crate::app::commands::CommandCtx::new(&mut dialogs, false);
            crate::app::commands::run(kind.command(), &mut s, &mut ctx);
            assert!(s.shapes.open && s.shapes.spec.kind == kind);
            let (made, text) = draw(&mut s);
            assert!(made.is_none() && text.contains(want), "{kind:?}: {text}");
            // Nothing loaded: nothing to lie beside.
            assert!(text.contains(t!("shapes.create")) && !text.contains(t!("shapes.beside")), "{text}");
        }
        let (tx, rx) = channel();
        tx.send(Ok(PathBuf::from("teil.step"))).unwrap();
        s.shapes.job = Some((rx, false));
        assert_eq!(draw(&mut s).0, Some(PathBuf::from("teil.step")));
        assert!(!s.shapes.open && draw(&mut s).0.is_none());
        // Its raw block comes with it.
        assert_eq!(s.pending_shape, Some((PathBuf::from("teil.step"), s.shapes.spec.stock())));
    }

    #[test]
    fn a_failure_stays_in_the_window() {
        let mut s = AppState::default();
        s.shapes.open(ShapeKind::Disc);
        let (tx, rx) = channel();
        tx.send(Err("disk full".to_string())).unwrap();
        s.shapes.job = Some((rx, false));
        let (made, text) = draw(&mut s);
        assert!(made.is_none() && s.shapes.open && text.contains("disk full"), "{text}");
    }
}

//! Rohteil-Dialog (ribbon „Modell“): before the stock is created — round or
//! rectangular, from the workpiece with allowances or with exact dimensions.

use crate::i18n::units::UnitField;
use crate::app::state::AppState;
use crate::cam::stock_spec::{StockForm, StockSizing, StockSpec};
use crate::cam::tool_library::{Material, MaterialGroup};
use crate::geometry::bounding_box::Aabb;
use crate::ui::tips::Tip as _;
use eframe::egui;

/// Open dialog: values being edited (taken over into `AppState::stock_spec`
/// on „Anlegen“) and the last refusal.
#[derive(Debug, Clone)]
pub struct StockDialog {
    pub spec: StockSpec,
    pub part: Aabb,
    /// How many raw blocks one per part would be (1: no choice to make).
    pub parts: usize,
    /// Zero points of the control, and its name.
    offsets: (usize, String),
    /// Workpiece vertices (world) for the round radius, taken on opening.
    pub verts: Vec<glam::DVec3>,
    /// Radius the part leaves free about a round stock along X, Y, Z (0:
    /// it is solid there), taken on opening.
    pub inner: [f64; 3],
    /// The wall follows the part (a tube is made of a tube) until the user
    /// enters one.
    pub wall_auto: bool,
    /// The form last used, while the dialog itself has chosen round for a
    /// round tube on the rotary axis.
    pub form_before: Option<StockForm>,
    /// Workpiece material (all operations take their cutting values from it).
    pub material: Material,
    pub error: Option<String>,
    /// The values of the stock there is, when that one is edited.
    pub edited: Option<StockSpec>,
}

impl StockDialog {
    /// Start from the last values; exact dimensions not set yet are filled
    /// from the workpiece.
    pub fn open(state: &AppState, part: Aabb) -> Self {
        let mut d = Self::with(state, part, state.stock_spec.clone());
        d.wall_auto = d.spec.wall == 0.0;
        let clamped = state.cam.rotary_mount.map(|m| m.axis);
        d.round_for_tube(clamped);
        d.follow_tube(clamped);
        d
    }

    /// The thinnest wall of the round stock that still holds the part, up to
    /// the next hundredth; `None`: the part is solid, or several blocks.
    pub fn least_wall(&self, clamped: Option<glam::DVec3>) -> Option<f64> {
        if self.parts > 1 && self.spec.per_part {
            return None;
        }
        let inner = self.inner[self.spec.resolved_axis(&self.part, clamped)];
        let wall = self.outer_radius(&self.spec, clamped)? - inner;
        // A tenth of a micron is rounding, not wall: a tube of 1.00 mm came
        // to 1.0000007 from its file and was offered 1.01.
        (inner > 0.05 && wall > 0.01).then(|| (wall * 100.0 - 1e-2).ceil() / 100.0)
    }

    fn outer_radius(&self, spec: &StockSpec, clamped: Option<glam::DVec3>) -> Option<f64> {
        let spec = StockSpec { form: StockForm::Round, ..spec.clone() };
        match spec.build_ex(&self.part, &self.verts, clamped).ok()?.shape {
            crate::cam::stock::StockShape::Cylinder { radius, .. } => Some(radius),
            _ => None,
        }
    }

    /// The part is a tube: hollow all along with a wall up to four tenths of
    /// its radius, and at least as long as thick. A ring, a flange or a bush
    /// is rather turned out of a solid bar.
    fn is_tube(&self, clamped: Option<glam::DVec3>) -> bool {
        let k = self.spec.resolved_axis(&self.part, clamped);
        let bare = StockSpec { sizing: StockSizing::PartOnly, ..self.spec.clone() };
        self.outer_radius(&bare, clamped).is_some_and(|r| self.inner[k] >= 0.6 * r && self.part.size()[k] >= 2.0 * r)
    }

    /// A round tube on the rotary axis is made of a round tube, whatever form
    /// was used last (a block has no bore and corners all round to mill off).
    fn round_for_tube(&mut self, clamped: Option<glam::DVec3>) {
        use crate::cam::stock_spec::RoundAxis;
        let Some(axis) = clamped.filter(|_| self.spec.form != StockForm::Round) else { return };
        let was = self.spec.clone();
        (self.spec.form, self.spec.round_axis, self.spec.per_part) = (StockForm::Round, RoundAxis::Auto, false);
        let k = self.spec.resolved_axis(&self.part, clamped);
        let size = self.part.size();
        let half = 0.5 * (0..3).filter(|i| *i != k).map(|i| size[i]).fold(0.0, f64::max);
        let bare = StockSpec { sizing: StockSizing::PartOnly, ..self.spec.clone() };
        // A square tube reaches farther out at its corners.
        let round = self.outer_radius(&bare, Some(axis)).is_some_and(|r| r <= 1.02 * half);
        if round && self.is_tube(clamped) {
            self.form_before = Some(was.form);
        } else {
            self.spec = was;
        }
    }

    /// Keeps the wall that of the tube the part is, else 0 (solid).
    fn follow_tube(&mut self, clamped: Option<glam::DVec3>) {
        if self.wall_auto {
            self.spec.wall = if self.is_tube(clamped) { self.least_wall(clamped).unwrap_or(0.0) } else { 0.0 };
        }
    }

    /// The stock there is again, made with `spec`.
    pub fn edit(state: &AppState, part: Aabb, spec: StockSpec) -> Self {
        let mut d = Self::with(state, part, spec);
        d.edited = Some(d.spec.clone());
        d
    }

    fn with(state: &AppState, part: Aabb, mut spec: StockSpec) -> Self {
        let verts = state.cam.workpiece_vertices_world(&state.scene);
        // Only those not set: the others are the stock's own.
        let mut fill = spec.clone();
        fill.prefill_exact(&part, &verts);
        for (v, f) in [(&mut spec.len_x, fill.len_x), (&mut spec.len_y, fill.len_y), (&mut spec.diameter, fill.diameter), (&mut spec.height, fill.height)] {
            if *v <= 0.0 {
                *v = f;
            }
        }
        let ids = state.scene.stock_source_ids();
        let inner = [0, 1, 2].map(|k| {
            let mut axis = glam::DVec3::ZERO;
            axis[k] = 1.0;
            // Clamped along it: about the rotary axis, as the stock is made.
            let mount = state.cam.rotary_mount.filter(|m| m.axis[k].abs() > 1.0 - 1e-9);
            state.cam.inner_radius(&state.scene, &ids, mount.map_or((part.min + part.max) * 0.5, |m| m.jaw_end()), axis)
        });
        let parts = match state.cam.rotary_mount {
            Some(_) => 1,
            None => state.cam.stock_groups(&state.scene).map_or(1, |g| g.len()),
        };
        Self { spec, part, parts, offsets: crate::app::commands::work_offsets(state), verts, inner, wall_auto: false, form_before: None, material: state.cam.library_material, error: None, edited: None }
    }
}

/// Size of the stock sketch (a picture of what each field means, not to scale).
const SKETCH_W: f32 = 620.0;
const SKETCH_H: f32 = 330.0;
/// Size of one value field in the sketch.
const FIELD_W: f32 = 92.0;
const FIELD_H: f32 = 20.0;

/// Isometric picture of the stock (X right-down, Y right-up, Z up) with its
/// value fields at the sides they set: allowances at the faces, lengths at
/// the edges, the workpiece dashed inside. Same picture for every part.
fn stock_sketch(ui: &mut egui::Ui, spec: &mut StockSpec, part_h: f64) {
    use egui::{Align2, FontId, Pos2, Rect, Shape, Stroke, Vec2};
    let t = crate::ui::theme::tokens();
    let (rect, _) = ui.allocate_exact_size(Vec2::new(SKETCH_W, SKETCH_H), egui::Sense::hover());
    // The fields are placed by hand in a child of the sketch's size: `put`
    // on the dialog itself would move its cursor back up to the last field
    // (the lines below the sketch were drawn into it).
    let ui = &mut ui.new_child(egui::UiBuilder::new().max_rect(rect));
    let painter = ui.painter_at(rect);
    let (c30, s30) = (30f32.to_radians().cos(), 30f32.to_radians().sin());
    let k = 92.0;
    let origin = rect.center() + Vec2::new(-1.3 * k, 0.2 * k);
    let p = |x: f32, y: f32, z: f32| origin + Vec2::new((x + y) * c30 * k, (x - y) * s30 * k - z * k);
    let wire = Stroke::new(1.6_f32, t.text);
    let hidden = Stroke::new(1.0_f32, t.text_dim);
    let part = Stroke::new(1.2_f32, t.text_dim);
    let arrow_c = t.accent;
    let dashed = |pts: &[Pos2], st: Stroke| Shape::dashed_line(pts, st, 5.0, 4.0);
    let round = spec.form == StockForm::Round;
    // Stock body (A × B × C, schematic).
    let (a, b, c) = (1.7f32, 1.1f32, 0.75f32);
    let ell = |cx: f32, cy: f32, z: f32, r: f32, t0: f32, t1: f32| -> Vec<Pos2> {
        (0..=48).map(|i| {
            let th = t0 + (t1 - t0) * i as f32 / 48.0;
            p(cx + r * th.cos(), cy + r * th.sin(), z)
        }).collect()
    };
    let (cx, cy, r) = (a * 0.5, b * 0.5, 0.62f32);
    // Screen-left / right of the circle: directions ±(1, 1)/√2 in XY.
    let (t_left, t_right) = (std::f32::consts::PI * 1.25, std::f32::consts::PI * 0.25);
    if round {
        use std::f32::consts::PI;
        painter.add(Shape::line(ell(cx, cy, c, r, 0.0, 2.0 * PI), wire));
        // Bottom: front half solid, back half hidden.
        painter.add(Shape::line(ell(cx, cy, 0.0, r, t_left - 2.0 * PI + 2.0 * PI, t_right + 2.0 * PI), wire));
        painter.extend(dashed(&ell(cx, cy, 0.0, r, t_right, t_left), hidden));
        for th in [t_left, t_right] {
            let (x, y) = (cx + r * th.cos(), cy + r * th.sin());
            painter.line_segment([p(x, y, 0.0), p(x, y, c)], wire);
        }
    } else {
        let corner = |i: usize| p(if i & 1 == 0 { 0.0 } else { a }, if i & 2 == 0 { 0.0 } else { b }, if i & 4 == 0 { 0.0 } else { c });
        // Hidden corner: x 0, y B, z 0 (index 2).
        for (i, j) in [(0, 1), (0, 2), (1, 3), (2, 3), (4, 5), (4, 6), (5, 7), (6, 7), (0, 4), (1, 5), (2, 6), (3, 7)] {
            if i == 2 || j == 2 {
                painter.extend(dashed(&[corner(i), corner(j)], hidden));
            } else {
                painter.line_segment([corner(i), corner(j)], wire);
            }
        }
    }
    // Workpiece inside (dashed) when the stock comes from it.
    if spec.sizing == StockSizing::FromPart {
        if round {
            use std::f32::consts::PI;
            painter.extend(dashed(&ell(cx, cy, c * 0.72, r * 0.7, 0.0, 2.0 * PI), part));
            painter.extend(dashed(&ell(cx, cy, 0.0, r * 0.7, t_left - 2.0 * PI + 2.0 * PI, t_right + 2.0 * PI), part));
        } else {
            let (x0, x1, y0, y1, z0, z1) = (0.28, a - 0.28, 0.24, b - 0.24, 0.0, c * 0.72);
            let q = |i: usize| p(if i & 1 == 0 { x0 } else { x1 }, if i & 2 == 0 { y0 } else { y1 }, if i & 4 == 0 { z0 } else { z1 });
            for (i, j) in [(0, 1), (1, 3), (4, 5), (4, 6), (5, 7), (6, 7), (0, 4), (1, 5), (3, 7)] {
                painter.extend(dashed(&[q(i), q(j)], part));
            }
        }
        painter.text(p(a * 0.5, 0.0, c * 0.36) + Vec2::new(-26.0, 4.0), Align2::CENTER_CENTER, t!("stock_dialog.workpiece"), FontId::proportional(11.0), t.text_dim);
    }
    // Axis triad.
    let o = Pos2::new(rect.left() + 30.0, rect.top() + 185.0);
    for (d, col, name) in [
        (Vec2::new(c30, s30), egui::Color32::from_rgb(208, 87, 75), "X"),
        (Vec2::new(c30, -s30), egui::Color32::from_rgb(79, 163, 92), "Y"),
        (Vec2::new(0.0, -1.0), egui::Color32::from_rgb(41, 118, 184), "Z"),
    ] {
        painter.arrow(o, d * 22.0, Stroke::new(1.6_f32, col));
        painter.text(o + d * 30.0, Align2::CENTER_CENTER, name, FontId::proportional(11.0), col);
    }
    // A value field: caption above, value below, at `at` (field centre); an
    // arrow from it to `target`.
    let field = |ui: &mut egui::Ui, at: Pos2, target: Option<Pos2>, label: &str, v: &mut f64, hint: &str| {
        let fr = Rect::from_center_size(at, Vec2::new(FIELD_W, FIELD_H));
        if let Some(tg) = target {
            let from = Pos2::new(fr.center().x.clamp(fr.left(), fr.right()), fr.center().y);
            let dir = tg - from;
            let start = from + dir.normalized() * (FIELD_W * 0.5).min(dir.length() * 0.3);
            painter.arrow(start, (tg - start) * 0.92, Stroke::new(1.2_f32, arrow_c));
        }
        painter.text(fr.center_top() - Vec2::new(0.0, 2.0), Align2::CENTER_BOTTOM, label, FontId::proportional(11.5), t.text);
        ui.put(fr, egui::DragValue::new(v).speed(0.1).range(0.0..=5000.0).unit(" mm").max_decimals(2))
            .on_hover_text(hint);
    };
    // A value that follows from the others: caption and value, no field.
    let shown = |at: Pos2, target: Pos2, label: &str, v: f64| {
        let fr = Rect::from_center_size(at, Vec2::new(FIELD_W, FIELD_H));
        let dir = target - fr.center();
        let start = fr.center() + dir.normalized() * (FIELD_H * 0.5 + 2.0);
        painter.arrow(start, (target - start) * 0.92, Stroke::new(1.2_f32, arrow_c));
        painter.text(fr.center_top() - Vec2::new(0.0, 2.0), Align2::CENTER_BOTTOM, label, FontId::proportional(11.5), t.text);
        let col = if v < -1e-6 { ui.visuals().warn_fg_color } else { t.text_dim };
        painter.text(fr.center(), Align2::CENTER_CENTER, crate::i18n::units::shown(format!("{v:.2} mm")), FontId::proportional(13.0), col);
    };
    let top_c = p(cx, cy, c);
    match (spec.sizing, round) {
        (StockSizing::PartOnly, _) => {
            painter.text(
                Pos2::new(rect.center().x, rect.top() + 14.0),
                Align2::CENTER_CENTER,
                if round { t!("stock_dialog.part_only_round") } else { t!("stock_dialog.part_only_rect") },
                FontId::proportional(12.0),
                t.text_dim,
            );
        }
        (StockSizing::FromPart, false) => {
            field(ui, top_c + Vec2::new(0.0, -95.0), Some(top_c), t!("stock_dialog.allow_top"), &mut spec.z_pos, t!("stock_dialog.allow_top_hint"));
            let front = p(a * 0.5, 0.0, c * 0.5);
            field(ui, front + Vec2::new(-150.0, 78.0), Some(front), t!("stock_dialog.allow_front"), &mut spec.y_neg, t!("stock_dialog.allow_front_hint"));
            let right = p(a, b * 0.5, c * 0.5);
            field(ui, right + Vec2::new(130.0, 52.0), Some(right), t!("stock_dialog.allow_right"), &mut spec.x_pos, t!("stock_dialog.allow_right_hint"));
            let back = p(a * 0.5, b, c * 0.5);
            field(ui, back + Vec2::new(150.0, -46.0), Some(back), t!("stock_dialog.allow_back"), &mut spec.y_pos, t!("stock_dialog.allow_back_hint"));
            let left = p(0.0, b * 0.5, c * 0.5);
            field(ui, left + Vec2::new(-120.0, -40.0), Some(left), t!("stock_dialog.allow_left"), &mut spec.x_neg, t!("stock_dialog.allow_left_hint"));
            let bottom = p(a, 0.0, 0.0);
            field(ui, bottom + Vec2::new(40.0, 50.0), Some(p(cx, cy, 0.0)), t!("stock_dialog.allow_bottom"), &mut spec.z_neg, t!("stock_dialog.allow_bottom_hint"));
        }
        (StockSizing::FromPart, true) => {
            field(ui, top_c + Vec2::new(0.0, -95.0), Some(top_c), t!("stock_dialog.allow_top"), &mut spec.z_pos, t!("stock_dialog.allow_top_hint"));
            let side = p(cx + r * t_right.cos(), cy + r * t_right.sin(), c * 0.5);
            field(ui, side + Vec2::new(130.0, 0.0), Some(side), t!("stock_dialog.allow_radius"), &mut spec.radial, t!("stock_dialog.allow_radius_hint"));
            let bottom = p(cx, cy, 0.0);
            field(ui, bottom + Vec2::new(0.0, 84.0), Some(bottom), t!("stock_dialog.allow_bottom"), &mut spec.z_neg, t!("stock_dialog.allow_bottom_hint"));
        }
        (StockSizing::Exact, false) => {
            shown(top_c + Vec2::new(0.0, -95.0), top_c, t!("stock_dialog.allow_top"), spec.height - part_h);
            let ex = p(a * 0.5, 0.0, 0.0);
            field(ui, ex + Vec2::new(-110.0, 46.0), Some(ex), t!("stock_dialog.length_x"), &mut spec.len_x, t!("stock_dialog.length_x_hint"));
            let ey = p(a, b * 0.5, 0.0);
            field(ui, ey + Vec2::new(120.0, 40.0), Some(ey), t!("stock_dialog.width_y"), &mut spec.len_y, t!("stock_dialog.width_y_hint"));
            let ez = p(a, 0.0, c * 0.5);
            field(ui, ez + Vec2::new(110.0, -10.0), Some(ez), t!("stock_dialog.height"), &mut spec.height, t!("stock_dialog.height_hint"));
        }
        (StockSizing::Exact, true) => {
            shown(top_c + Vec2::new(0.0, -95.0), top_c, t!("stock_dialog.allow_top"), spec.height - part_h);
            let rim = p(cx + r * t_right.cos(), cy + r * t_right.sin(), c);
            field(ui, rim + Vec2::new(130.0, -30.0), Some(rim), t!("stock_dialog.diameter"), &mut spec.diameter, t!("stock_dialog.diameter_hint"));
            let side = p(cx + r * t_right.cos(), cy + r * t_right.sin(), c * 0.5);
            field(ui, side + Vec2::new(130.0, 40.0), Some(side), t!("stock_dialog.height"), &mut spec.height, t!("stock_dialog.height_hint"));
        }
    }
}

pub fn show(ctx: &egui::Context, state: &mut AppState) {
    let Some(mut dlg) = state.stock_dialog.take() else {
        return;
    };
    let mut create = false;
    let mut cancel = false;
    let mut edit_own = false;
    let clamped = state.cam.rotary_mount.map(|m| m.axis);
    dlg.follow_tube(clamped);
    let least = dlg.least_wall(clamped);
    let modal = egui::Modal::new(egui::Id::new("stock_dialog")).show(ctx, |ui| {
        ui.set_width(SKETCH_W);
        // Title with the workpiece beside it.
        let s = dlg.part.size();
        // One line: title and workpiece on a common bottom edge.
        ui.allocate_ui_with_layout(
            egui::vec2(ui.available_width(), 26.0),
            egui::Layout::left_to_right(egui::Align::Max),
            |ui| {
            ui.heading(if dlg.edited.is_some() { t!("stock_dialog.edit_title") } else { t!("stock_dialog.title") });
            ui.add_space(10.0);
            ui.label(egui::RichText::new(t!("stock_dialog.part_size", x = format!("{:.1}", s.x), y = format!("{:.1}", s.y), z = format!("{:.1}", s.z))).weak());
            },
        );
        ui.separator();
        edit_own = material_picker(ui, &mut dlg.material);
        ui.separator();
        let spec = &mut dlg.spec;
        if dlg.parts > 1 {
            ui.horizontal(|ui| {
                ui.label(t!("stock_dialog.parts"));
                ui.selectable_value(&mut spec.per_part, false, t!("stock_dialog.one_plate")).tip(t!("stock_dialog.one_plate_tip"));
                ui.selectable_value(&mut spec.per_part, true, t!("stock_dialog.block_each")).on_hover_text(t!("stock_dialog.block_each_hint"));
                ui.add_enabled(spec.per_part, egui::Checkbox::new(&mut spec.own_zero, t!("stock_dialog.own_zero")))
                    .on_hover_text(t!("stock_dialog.own_zero_hint"));
            });
        }
        ui.horizontal(|ui| {
            ui.label(t!("stock_dialog.form"));
            let rect = ui.selectable_value(&mut spec.form, StockForm::Rect, t!("stock_dialog.rect")).tip(t!("stock_dialog.rect_tip")).clicked();
            let round = ui.selectable_value(&mut spec.form, StockForm::Round, t!("stock_dialog.round")).tip(t!("stock_dialog.round_tip")).clicked();
            if rect || round {
                dlg.form_before = None;
            }
        });
        // Round: axis X / Y / Z (2026-12-06); automatic = the rotary axis
        // the part is clamped on, else its longest side.
        let axis_k = spec.resolved_axis(&dlg.part, clamped);
        if spec.form == StockForm::Round {
            use crate::cam::stock_spec::RoundAxis;
            ui.horizontal(|ui| {
                ui.label(t!("stock_dialog.axis"));
                for a in [RoundAxis::Auto, RoundAxis::X, RoundAxis::Y, RoundAxis::Z] {
                    ui.selectable_value(&mut spec.round_axis, a, a.label()).tip(t!("stock_dialog.axis_tip"));
                }
                if spec.round_axis == RoundAxis::Auto {
                    let why = if clamped.is_some() { t!("stock_dialog.axis_rotary") } else { t!("stock_dialog.axis_round_section") };
                    ui.label(egui::RichText::new(format!("→ {} ({why})", ["X", "Y", "Z"][axis_k])).weak());
                }
            });
        }
        ui.horizontal(|ui| {
            ui.label(t!("stock_dialog.size"));
            ui.selectable_value(&mut spec.sizing, StockSizing::PartOnly, t!("stock_dialog.sizing_part_only")).tip(t!("stock_dialog.sizing_part_only_tip"));
            ui.selectable_value(&mut spec.sizing, StockSizing::FromPart, t!("stock_dialog.sizing_from_part")).tip(t!("stock_dialog.sizing_from_part_tip"));
            ui.selectable_value(&mut spec.sizing, StockSizing::Exact, t!("stock_dialog.sizing_exact")).tip(t!("stock_dialog.sizing_exact_tip"));
        });
        ui.add_space(6.0);
        let axis_k = spec.resolved_axis(&dlg.part, clamped);
        if spec.form == StockForm::Round && axis_k != 2 {
            // Lying round stock: its values as a list (the sketch shows Z).
            let name = ["X", "Y", "Z"][axis_k];
            egui::Grid::new("round_across").num_columns(2).spacing([16.0, 6.0]).show(ui, |ui| {
                let row = |ui: &mut egui::Ui, label: &str, v: &mut f64, tip: &str| {
                    ui.label(label).on_hover_text(tip);
                    ui.add(egui::DragValue::new(v).range(0.0..=1000.0).speed(0.1).unit(" mm")).on_hover_text(tip);
                    ui.end_row();
                };
                if spec.sizing == StockSizing::Exact {
                    row(ui, t!("stock_dialog.diameter"), &mut spec.diameter, t!("stock_dialog.bar_diameter_hint"));
                    row(ui, &t!("stock_dialog.length_along", name = name), &mut spec.height, t!("stock_dialog.length_along_hint"));
                } else if spec.sizing == StockSizing::FromPart {
                    row(ui, t!("stock_dialog.allow_radius"), &mut spec.radial, t!("stock_dialog.allow_radius_hint"));
                    row(ui, &t!("stock_dialog.allow_axis_neg", name = name), &mut spec.z_neg, t!("stock_dialog.allow_axis_neg_hint"));
                    row(ui, &t!("stock_dialog.allow_axis_pos", name = name), &mut spec.z_pos, t!("stock_dialog.allow_axis_pos_hint"));
                }
            });
        } else {
            stock_sketch(ui, spec, dlg.part.size().z);
        }
        if spec.form == StockForm::Round {
            ui.horizontal(|ui| {
                ui.label(t!("stock_dialog.wall")).on_hover_text(t!("stock_dialog.wall_hint"));
                if ui.add(egui::DragValue::new(&mut spec.wall).range(0.0..=1000.0).speed(0.1).unit(" mm")).on_hover_text(t!("stock_dialog.wall_hint")).changed() {
                    dlg.wall_auto = false;
                }
                ui.label(egui::RichText::new(t!("stock_dialog.wall_full")).weak());
                if let Some(least) = least {
                    ui.add_space(10.0);
                    ui.label(egui::RichText::new(t!("stock_dialog.wall_fit", need = format!("{least:.2}"))).weak());
                    if ui.button(t!("stock_dialog.wall_take")).tip(t!("stock_dialog.wall_take_tip")).clicked() {
                        spec.wall = least;
                    }
                }
            });
        }
        if spec.sizing == StockSizing::Exact {
            ui.label(
                egui::RichText::new(t!("stock_dialog.exact_note"))
                    .weak()
                    .small(),
            );
        }
        // Preview of the result (same rule as „Anlegen“).
        let made = if dlg.parts > 1 && spec.per_part {
            state.cam.blocks_from_spec(&state.scene, spec)
        } else {
            spec.build_ex(&dlg.part, &dlg.verts, clamped).and_then(|s| spec.hollow(s, dlg.inner[axis_k]))
        };
        match made {
            Ok(st) if st.blocks().is_some() => {
                for b in st.blocks().unwrap_or_default() {
                    let (z, name) = (b.stock.size(), crate::app::commands::block_name(state, b));
                    ui.label(t!("stock_dialog.result_block", name = name, x = format!("{:.2}", z.x), y = format!("{:.2}", z.y), z = format!("{:.2}", z.z)));
                }
            }
            Ok(st) => {
                let z = st.size();
                let txt = match st.shape {
                    crate::cam::stock::StockShape::Cylinder { radius, half_len, bore, .. } if bore > 0.0 => t!(
                        "stock_dialog.result_tube",
                        d = format!("{:.2}", 2.0 * radius),
                        len = format!("{:.2}", 2.0 * half_len),
                        wall = format!("{:.2}", radius - bore),
                        inner = format!("{:.2}", 2.0 * bore)
                    ),
                    crate::cam::stock::StockShape::Cylinder { radius, half_len, .. } => {
                        t!("stock_dialog.result_round", d = format!("{:.2}", 2.0 * radius), len = format!("{:.2}", 2.0 * half_len))
                    }
                    _ => t!("stock_dialog.result_rect", x = format!("{:.2}", z.x), y = format!("{:.2}", z.y), z = format!("{:.2}", z.z)),
                };
                ui.label(txt);
            }
            Err(e) => {
                ui.colored_label(ui.visuals().warn_fg_color, e);
            }
        }
        let many = (dlg.parts > 1 && spec.per_part && spec.own_zero).then(|| crate::app::commands::too_many_zeros(dlg.parts, &dlg.offsets)).flatten();
        if let Some(why) = &many {
            ui.colored_label(ui.visuals().warn_fg_color, why);
        }
        if let Some(e) = dlg.error.as_ref().filter(|e| many.as_ref() != Some(*e)) {
            ui.colored_label(ui.visuals().error_fg_color, e);
        }
        ui.separator();
        // Buttons right-aligned (right to left: Abbrechen, then Anlegen).
        ui.with_layout(egui::Layout::right_to_left(egui::Align::TOP), |ui| {
            if crate::ui::chrome::icon_button(ui, "close", t!("common.cancel")).clicked() {
                cancel = true;
            }
            let ok = if dlg.edited.is_some() { t!("stock_dialog.apply") } else { t!("stock_dialog.create") };
            if crate::ui::chrome::icon_button(ui, "check", ok).tip(t!("stock_dialog.create_tip")).clicked() {
                create = true;
            }
        });
    });
    if edit_own {
        crate::ui::own_materials::open(state, crate::ui::own_materials::For::Stock, dlg.material);
    }
    if modal.should_close() {
        cancel = true;
    }
    if create {
        match accept(state, &dlg) {
            Ok(n) => {
                if n > 0 {
                    state.status = t!(
                        "stock_dialog.material_set",
                        status = state.status,
                        material = dlg.material.label(),
                        n = n
                    );
                }
                return;
            }
            Err(e) => dlg.error = Some(e),
        }
    }
    if !cancel {
        state.stock_dialog = Some(dlg);
    }
}

/// „Anlegen“ / „Übernehmen“: stock and material are one step. An edited stock
/// left as it was stays, with its paths. Returns how many operations took the
/// material.
pub(crate) fn accept(state: &mut AppState, dlg: &StockDialog) -> Result<usize, String> {
    let Some(before) = &dlg.edited else {
        state.stock_spec = dlg.spec.clone();
        return state.undoable(crate::i18n::tr("cmd.stock.dialog.label"), |s| {
            crate::app::commands::create_stock_from_spec(s).map(|()| {
                // The wall belongs to this part; the next one may be solid.
                s.stock_spec.wall = 0.0;
                if let Some(form) = dlg.form_before {
                    s.stock_spec.form = form;
                }
                s.set_workpiece_material(dlg.material)
            })
        });
    };
    if *before == dlg.spec && dlg.material == state.cam.library_material {
        return Ok(0);
    }
    state.undoable(t!("stock_dialog.edit_title"), |s| {
        if *before != dlg.spec {
            crate::app::commands::create_stock(s, dlg.spec.clone())?;
            // The sizes belong to this part; the next one starts from the
            // values last used to make a stock.
            (s.stock_spec.per_part, s.stock_spec.own_zero) = (dlg.spec.per_part, dlg.spec.own_zero);
        }
        Ok(s.set_workpiece_material(dlg.material))
    })
}

/// Every workpiece material, grouped by ISO 513 main group (with its colour
/// code) and material group, as selectable rows. True when one was picked.
pub(crate) fn material_list(ui: &mut egui::Ui, material: &mut Material) -> bool {
    let mut picked = false;
    let own = crate::cam::work_material::own_materials();
    if !own.is_empty() {
        ui.label(egui::RichText::new(t!("tool_table.own")).strong().small());
        for o in &own {
            picked |= ui.selectable_value(material, Material::Own(o.id), format!("     {}", o.name)).clicked();
        }
    }
    for iso in crate::cam::work_material::IsoGroup::ALL {
        let [r, g, b] = iso.rgb();
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new(format!(" {} ", iso.letter()))
                    .strong()
                    .small()
                    .color(egui::Color32::WHITE)
                    .background_color(egui::Color32::from_rgb(r, g, b)),
            );
            ui.label(egui::RichText::new(iso.label()).strong().small());
        });
        for grp in MaterialGroup::ALL.into_iter().filter(|grp| grp.iso() == iso) {
            ui.label(egui::RichText::new(format!("  {}", grp.label())).small().weak());
            for m in Material::ALL.into_iter().filter(|m| m.group() == grp) {
                picked |= ui.selectable_value(material, m, format!("     {}", m.label())).clicked();
            }
        }
    }
    picked
}

/// Workpiece material, grouped; below it the source of the values and the
/// hints (safety, assumptions).
fn material_picker(ui: &mut egui::Ui, material: &mut Material) -> bool {
    let mut edit_own = false;
    ui.horizontal(|ui| {
        ui.label(t!("stock_dialog.material"));
        egui::ComboBox::from_id_salt("stock_material")
            .selected_text(material.label())
            .width(260.0)
            .height(420.0)
            .show_ui(ui, |ui| {
                material_list(ui, material);
            })
            .response
            .on_hover_text(t!("stock_dialog.material_hint"));
        edit_own = ui.button(t!("own_material.open")).on_hover_text(t!("own_material.open_hint")).clicked();
    });
    let d = material.data();
    let kc = d.kc.map_or_else(
        || t!("stock_dialog.no_kc").to_string(),
        |(k, m, code)| format!("kc1.1 {k:.0} N/mm², mc {m:.2} ({code}, Kienzle)"),
    );
    let iso = material.iso();
    let [r, g, b] = iso.rgb();
    ui.horizontal(|ui| {
        ui.label(
            egui::RichText::new(format!(" {} ", iso.letter()))
                .strong()
                .color(egui::Color32::WHITE)
                .background_color(egui::Color32::from_rgb(r, g, b)),
        );
        ui.label(egui::RichText::new(format!("ISO 513 · {}", iso.label())).small());
    });
    // Cutting values of the material (a little larger than small print).
    ui.label(
        egui::RichText::new(crate::i18n::units::shown(format!("vc {:.0} m/min · fz Ø6 {:.3} mm · {kc}", d.vc, d.fz6)))
            .size(crate::ui::theme::metrics::FONT_BODY)
            .weak(),
    );
    for h in material.hints() {
        ui.colored_label(ui.visuals().warn_fg_color, egui::RichText::new(h).small());
    }
    edit_own
}


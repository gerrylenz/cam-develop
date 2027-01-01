//! Dimensioned side view of a cutting tool, upright (tip down, holder up),
//! shown next to the geometry fields of the tool table.

use crate::cam::tool::ToolKind;
use eframe::egui::{self, Color32, Pos2, Rect, Stroke, Vec2};

/// Tool data for the sketch (mm, angles in degrees; 0 = not set).
#[derive(Debug, Clone, PartialEq)]
pub struct ToolSketch {
    pub kind: ToolKind,
    pub diameter: f64,
    pub corner: f64,
    pub flute_len: f64,
    pub overall: f64,
    pub shoulder_len: f64,
    pub neck_dia: f64,
    pub shank_dia: f64,
    pub tip_deg: f64,
    pub helix_deg: f64,
    /// Tip → lower edge of the holder (None: no holder known).
    pub stickout: Option<f64>,
    /// Engraving point: a round shank ground to a cone, half of it cut away.
    pub engraving: bool,
    /// Its flat tip.
    pub tip_dia: f64,
    /// Centre drill: length of the thin pilot before the 60° cone.
    pub pilot_len: f64,
}

impl ToolSketch {
    /// The fixed picture of a tool kind: the same for every tool of that
    /// kind; only the dimension values come from the tool.
    pub fn template(kind: ToolKind) -> Self {
        let base = |diameter, flute_len, overall, shank_dia, stickout| ToolSketch {
            kind,
            diameter,
            corner: 0.0,
            flute_len,
            overall,
            shoulder_len: 0.0,
            neck_dia: 0.0,
            shank_dia,
            tip_deg: 0.0,
            helix_deg: 30.0,
            stickout: Some(stickout),
            engraving: false,
            tip_dia: 0.0,
            pilot_len: 0.0,
        };
        let neck = |mut t: ToolSketch| {
            t.shoulder_len = 30.0;
            t.neck_dia = 8.6;
            t
        };
        match kind {
            ToolKind::FaceMill => base(40.0, 8.0, 45.0, 16.0, 30.0),
            ToolKind::EndMill => neck(base(10.0, 20.0, 58.0, 10.0, 40.0)),
            ToolKind::BullNose => ToolSketch { corner: 2.0, ..neck(base(10.0, 20.0, 58.0, 10.0, 40.0)) },
            ToolKind::BallMill => ToolSketch { corner: 5.0, ..neck(base(10.0, 20.0, 58.0, 10.0, 40.0)) },
            ToolKind::ChamferMill => ToolSketch { tip_deg: 90.0, ..base(12.0, 6.0, 50.0, 8.0, 32.0) },
            ToolKind::TaperMill => ToolSketch { tip_deg: 20.0, ..base(6.0, 20.0, 55.0, 8.0, 38.0) },
            ToolKind::Drill => ToolSketch { tip_deg: 118.0, ..base(8.0, 40.0, 75.0, 8.0, 52.0) },
            // DIN 333 form A, Ø3.15 on a shank of Ø8.
            ToolKind::CenterDrill => ToolSketch { tip_deg: 118.0, pilot_len: 3.9, ..base(3.15, 14.0, 40.0, 8.0, 24.0) },
            ToolKind::ThreadMill => neck(base(4.8, 2.0, 58.0, 6.0, 40.0)),
            ToolKind::Reamer => base(10.0, 40.0, 100.0, 10.0, 60.0),
            // DIN 371 M8: thread part 20 mm, overall 90 mm.
            ToolKind::Tap => base(8.0, 20.0, 90.0, 8.0, 50.0),
            ToolKind::PlasmaTorch => base(1.0, 40.0, 120.0, 30.0, 80.0),
        }
    }

    /// The picture drawn for this tool: that of its kind; an engraving point
    /// with its own angle and tip, on which its shape hangs.
    pub fn picture(&self) -> Self {
        if self.kind == ToolKind::CenterDrill && self.pilot_len <= 0.0 {
            // Spotting drill: pointed up to its Ø.
            return ToolSketch { kind: self.kind, tip_deg: 90.0, flute_len: 16.0, ..Self::template(ToolKind::Drill) };
        }
        if !self.engraving {
            return Self::template(self.kind.normalize(self.corner));
        }
        let d = 8.0;
        let deg = if self.tip_deg > 1.0 { self.tip_deg.clamp(8.0, 150.0) } else { 90.0 };
        let tip = (self.tip_dia * d / self.diameter.max(0.1)).clamp(0.0, 0.9 * d);
        let cone = 0.5 * (d - tip) / (deg.to_radians() * 0.5).tan();
        ToolSketch {
            kind: self.kind,
            diameter: d,
            corner: 0.0,
            flute_len: cone,
            overall: cone + 34.0,
            shoulder_len: 0.0,
            neck_dia: 0.0,
            shank_dia: d,
            tip_deg: deg,
            helix_deg: 0.0,
            stickout: Some(cone + 20.0),
            engraving: true,
            tip_dia: tip,
            pilot_len: 0.0,
        }
    }

    fn r(&self) -> f64 {
        (self.diameter * 0.5).max(0.05)
    }

    fn shank_r(&self) -> f64 {
        if self.shank_dia > 0.0 { self.shank_dia * 0.5 } else { self.r() }
    }

    fn l1(&self) -> f64 {
        self.overall.max(self.flute_len).max(self.shoulder_len).max(0.5)
    }

    fn tip_r(&self) -> f64 {
        if self.engraving { (self.tip_dia * 0.5).clamp(0.0, self.r()) } else { 0.0 }
    }

    /// Height of the tip geometry (end of the pointed / round end).
    fn tip_height(&self) -> f64 {
        let r = self.r();
        match self.kind.normalize(self.corner) {
            ToolKind::BallMill => r,
            ToolKind::BullNose => self.corner.clamp(0.0, r),
            ToolKind::Drill | ToolKind::CenterDrill | ToolKind::ChamferMill | ToolKind::TaperMill => {
                let def = if self.kind.is_drill() { 118.0 } else { 90.0 };
                let a = if self.tip_deg > 1.0 && self.tip_deg < 179.0 { self.tip_deg } else { def };
                (r - self.tip_r()) / (a.to_radians() * 0.5).tan()
            }
            _ => 0.0,
        }
        .min(self.flute_len.max(0.1))
    }

    /// Centre drill: where its 60° cone reaches the shank.
    fn cone_end(&self) -> f64 {
        self.pilot_len + (self.shank_r() - self.r()).max(0.0) / 30f64.to_radians().tan()
    }

    /// Centre drill: radius at height `y`.
    fn centre_r(&self, y: f64) -> f64 {
        let (r, th) = (self.r(), self.tip_height());
        if y < th {
            r * y / th
        } else {
            (r + (y - self.pilot_len).max(0.0) * 30f64.to_radians().tan()).min(self.shank_r())
        }
    }

    /// Half profile (radius, height above the tip), from the tip centre up
    /// to the end of the shank. Heights never decrease.
    pub fn profile(&self) -> Vec<(f64, f64)> {
        let r = self.r();
        let l1 = self.l1();
        let l2 = self.flute_len.clamp(0.1, l1);
        let mut p = vec![(0.0, 0.0)];
        let th = self.tip_height();
        match self.kind.normalize(self.corner) {
            ToolKind::BallMill | ToolKind::BullNose if th > 1e-6 => {
                // Arc of radius th around (r - th, th).
                let c = r - th;
                p.push((c, 0.0));
                for i in 1..=12 {
                    let a = std::f64::consts::FRAC_PI_2 * i as f64 / 12.0;
                    p.push((c + th * a.sin(), th - th * a.cos()));
                }
            }
            ToolKind::Drill | ToolKind::CenterDrill | ToolKind::ChamferMill | ToolKind::TaperMill => {
                if self.tip_r() > 1e-9 {
                    p.push((self.tip_r(), 0.0));
                }
                p.push((r, th));
            }
            _ => p.push((r, 0.0)),
        }
        if self.pilot_len > 0.0 {
            let rs = self.shank_r();
            p.extend([(r, self.pilot_len), (rs, self.cone_end()), (rs, l1), (0.0, l1)]);
            return p;
        }
        p.push((r, l2));
        let mut cur_r = r;
        let mut y = l2;
        if self.shoulder_len > l2 + 1e-6 && self.neck_dia > 0.0 {
            let rn = (self.neck_dia * 0.5).min(self.shank_r().max(r));
            p.push((rn, l2));
            let l3 = self.shoulder_len.min(l1);
            p.push((rn, l3));
            cur_r = rn;
            y = l3;
        }
        let rs = self.shank_r();
        if (rs - cur_r).abs() > 1e-6 {
            // 45° transition, at most half of what is left.
            let t = (rs - cur_r).abs().min((l1 - y) * 0.5);
            y += t;
            p.push((rs, y));
        }
        p.push((rs, l1));
        p.push((0.0, l1));
        p
    }
}

const W: f32 = 430.0;
const H: f32 = 400.0;

/// Draw the picture of the tool kind of `t` (allocates `W`×`H`); the
/// dimension boxes show the values of `t`.
pub fn show(ui: &mut egui::Ui, t: &ToolSketch) {
    let g = t.picture();
    let (rect, _) = ui.allocate_exact_size(Vec2::new(W, H), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    let vis = ui.visuals();
    let dark = vis.dark_mode;
    let ink = vis.text_color();
    let dim = if dark { Color32::from_gray(150) } else { Color32::from_gray(90) };
    let body = if dark { Color32::from_gray(120) } else { Color32::from_gray(185) };
    let flute = if dark { Color32::from_gray(95) } else { Color32::from_gray(150) };
    let holder_fill = if dark { Color32::from_gray(70) } else { Color32::from_gray(215) };
    let outline = if dark { Color32::from_gray(200) } else { Color32::from_gray(60) };

    let prof = g.profile();
    let l1 = g.l1();
    let max_r = prof.iter().map(|p| p.0).fold(0.0, f64::max).max(0.05);
    // Uniform scale: room below for the Ø dimension, above for the holder.
    let (bottom, top) = (58.0_f32, 46.0_f32);
    let s = ((H - bottom - top) / l1 as f32).min(38.0 / max_r as f32);
    // Room on the left for the horizontal diameter names.
    let names_w = [t!("tool_sketch.diameter"), t!("tool_sketch.shank_diameter"), t!("tool_sketch.tip_angle"), t!("tool_sketch.tip_diameter")]
        .iter()
        .map(|n| painter.layout_no_wrap(n.to_string(), egui::FontId::proportional(11.0), Color32::WHITE).size().x)
        .fold(0.0_f32, f32::max);
    let axis_x = rect.left() + names_w + 12.0 + max_r as f32 * s;
    let tip_y = rect.bottom() - bottom;
    let at = |x: f64, y: f64| Pos2::new(axis_x + x as f32 * s, tip_y - y as f32 * s);

    // Body as stacked trapezoids (the outline is not convex).
    for w in prof.windows(2) {
        let ((r0, y0), (r1, y1)) = (w[0], w[1]);
        if (y1 - y0).abs() < 1e-9 {
            continue;
        }
        let pts = vec![at(-r0, y0), at(r0, y0), at(r1, y1), at(-r1, y1)];
        painter.add(egui::Shape::convex_polygon(pts, body, Stroke::NONE));
    }
    // Flutes: helix lines across the cutting length.
    let r = g.r();
    let l2 = g.flute_len.clamp(0.1, l1);
    let th = g.tip_height();
    let helix = g.helix_deg;
    let rise = 2.0 * r * helix.to_radians().tan();
    let pitch = (l2 / 6.0).clamp(r * 0.6, r * 2.5).max(0.2);
    let mut y = th - rise;
    while y < l2 && !g.engraving && g.pilot_len <= 0.0 {
        // Segment from (-r, y) to (r, y + rise), clipped to [th, l2].
        let (ya, yb) = (y.max(th), (y + rise).min(l2));
        if yb > ya {
            let xa = -r + (ya - y) / rise * 2.0 * r;
            let xb = -r + (yb - y) / rise * 2.0 * r;
            painter.line_segment([at(xa, ya), at(xb, yb)], Stroke::new(2.0_f32, flute));
        }
        y += pitch;
    }
    // Centre drill: its two wide grooves wind from the point over the cone
    // and run out round in the shank.
    if g.pilot_len > 0.0 {
        let out = l2 - g.cone_end();
        for turn in [-1.15_f64, -1.15 - std::f64::consts::PI] {
            let edge = |y: f64| {
                let a = turn + y * 0.16;
                let left = ((l2 - y) / out).clamp(0.0, 1.0);
                let w = 1.25 * (1.0 - (1.0 - left).powi(2)).sqrt();
                let x = |a: f64| g.centre_r(y) * a.clamp(-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2).sin();
                (at(x(a + 1.25 - w), y), at(x(a + 1.25), y))
            };
            let steps: Vec<(Pos2, Pos2)> = (0..=56).map(|i| edge(l2 * i as f64 / 56.0)).collect();
            // One mesh: single slices would show their soft edges as stripes.
            let mut groove = egui::Mesh::default();
            for (i, e) in steps.iter().enumerate() {
                groove.colored_vertex(e.0, flute);
                groove.colored_vertex(e.1, flute);
                if i > 0 {
                    let k = 2 * i as u32;
                    groove.add_triangle(k - 2, k - 1, k);
                    groove.add_triangle(k - 1, k + 1, k);
                }
            }
            painter.add(egui::Shape::mesh(groove));
            let seen: Vec<&(Pos2, Pos2)> = steps.iter().filter(|e| e.1.x - e.0.x > 0.05).collect();
            painter.add(egui::Shape::line(seen.iter().map(|e| e.0).collect(), Stroke::new(1.0_f32, outline)));
            painter.add(egui::Shape::line(seen.iter().map(|e| e.1).collect(), Stroke::new(1.0_f32, outline)));
        }
    }
    // Engraving point: the flat along its middle, running out in the shank.
    if g.engraving {
        let top = th + 6.0;
        let mut flat = vec![at(-r, th), at(-g.tip_r(), 0.0), at(g.tip_r(), 0.0), at(r, th)];
        let arc: Vec<Pos2> = (0..=16).map(|i| std::f64::consts::PI * i as f64 / 16.0).map(|a| at(r * a.cos(), top + 0.8 * r * a.sin())).collect();
        flat.extend(&arc);
        painter.add(egui::Shape::convex_polygon(flat, flute, Stroke::NONE));
        painter.add(egui::Shape::line(arc, Stroke::new(1.0_f32, outline)));
    }
    // Outline.
    let mut out: Vec<Pos2> = prof.iter().map(|&(x, y)| at(x, y)).collect();
    out.extend(prof.iter().rev().map(|&(x, y)| at(-x, y)));
    painter.add(egui::Shape::closed_line(out, Stroke::new(1.2_f32, outline)));

    // Holder: collet nut and body from the stickout up.
    let rs = g.shank_r();
    if let Some(st) = g.stickout.filter(|&v| v > 0.0 && v < l1) {
        let nut = (rs * 1.6).max(rs + 3.0);
        let body_r = (rs * 2.4).max(rs + 8.0).min(max_r * 2.4 + 8.0);
        let ny = st + (nut - rs).max(2.0);
        let y_top = (rect.top() - tip_y) as f64 / -(s as f64);
        let nut_pts = vec![at(-rs - 0.3, st), at(rs + 0.3, st), at(nut, ny), at(-nut, ny)];
        painter.add(egui::Shape::convex_polygon(nut_pts, holder_fill, Stroke::new(1.0_f32, outline)));
        let nh = ny + (nut * 0.8).max(3.0);
        painter.add(egui::Shape::rect_filled(Rect::from_two_pos(at(-nut, ny), at(nut, nh)), 0.0, holder_fill));
        painter.add(egui::Shape::rect_stroke(
            Rect::from_two_pos(at(-nut, ny), at(nut, nh)),
            0.0,
            Stroke::new(1.0_f32, outline),
            egui::StrokeKind::Middle,
        ));
        if y_top > nh {
            let b = Rect::from_two_pos(at(-body_r, nh), at(body_r, y_top));
            painter.add(egui::Shape::rect_filled(b, 0.0_f32, holder_fill));
            painter.add(egui::Shape::rect_stroke(b, 0.0_f32, Stroke::new(1.0_f32, outline), egui::StrokeKind::Middle));
        }
    }

    let font = egui::FontId::proportional(11.0);
    let arrow = |tip: Pos2, dir: Vec2| {
        let n = Vec2::new(-dir.y, dir.x);
        let b = tip - dir * 6.0;
        painter.add(egui::Shape::convex_polygon(vec![tip, b + n * 2.5, b - n * 2.5], dim, Stroke::NONE));
    };
    let fmt = |v: f64| {
        if v <= 0.0 {
            return "—".to_string();
        }
        let t = format!("{v:.3}");
        let t = t.trim_end_matches('0').trim_end_matches('.');
        crate::i18n::units::shown(format!("{t} mm"))
    };

    // Length dimensions right of the tool, all from the tip.
    // (name, height in the picture, value of the tool)
    let mut lens: Vec<(&str, f64, f64)> = vec![(t!("tool_sketch.flute_length"), l2, t.flute_len)];
    if g.shoulder_len > l2 {
        lens.push((t!("tool_sketch.shoulder_length"), g.shoulder_len, t.shoulder_len));
    }
    if let Some(st) = g.stickout {
        lens.push((t!("tool_sketch.stickout"), st, t.stickout.unwrap_or(0.0)));
    }
    lens.push((t!("tool_sketch.overall_length"), l1, t.overall));
    // Dimension lines close together; the labels in a column to their
    // right, horizontal, each at the height of its dimension end.
    let x0 = axis_x + max_r as f32 * s + 18.0;
    let step = 13.0_f32;
    let label_x = x0 + (lens.len() - 1) as f32 * step + 14.0;
    let edge = axis_x + max_r as f32 * s + 3.0;
    for (i, (name, h, v)) in lens.iter().enumerate() {
        let x = x0 + i as f32 * step;
        let (yb, ya) = (tip_y, at(0.0, *h).y);
        painter.line_segment([Pos2::new(edge, ya), Pos2::new(x + 4.0, ya)], Stroke::new(0.6_f32, dim));
        painter.line_segment([Pos2::new(x, yb), Pos2::new(x, ya)], Stroke::new(1.0_f32, dim));
        if yb - ya > 14.0 {
            arrow(Pos2::new(x, ya), Vec2::new(0.0, -1.0));
            arrow(Pos2::new(x, yb), Vec2::new(0.0, 1.0));
        }
        // Leader from the dimension line to the label.
        painter.line_segment([Pos2::new(x, ya), Pos2::new(label_x - 2.0, ya)], Stroke::new(0.6_f32, dim));
        let g = painter.layout_no_wrap(name.to_string(), font.clone(), dim);
        let name_h = g.size().y;
        painter.galley(Pos2::new(label_x, ya - name_h - 1.0), g, dim);
        let gv = painter.layout_no_wrap(fmt(*v), font.clone(), ink);
        let rr = Rect::from_min_size(Pos2::new(label_x, ya + 2.0), gv.size() + Vec2::new(8.0, 4.0));
        painter.rect_filled(rr, 2.0_f32, vis.extreme_bg_color);
        painter.rect_stroke(rr, 2.0_f32, Stroke::new(1.0_f32, dim), egui::StrokeKind::Inside);
        painter.galley(rr.min + Vec2::new(4.0, 2.0), gv, ink);
    }
    // Extension line at the tip for all length dimensions.
    let tip_line_end = x0 + (lens.len() - 1) as f32 * step + 4.0;
    painter.line_segment([Pos2::new(axis_x + 3.0, tip_y), Pos2::new(tip_line_end, tip_y)], Stroke::new(0.6_f32, dim));

    // Diameter below the tip.
    let hdim = |y_obj: f64, rad: f64, y_line: f32, name: &str, val: f64| {
        let (xl, xr) = (at(-rad, 0.0).x, at(rad, 0.0).x);
        let yo = at(0.0, y_obj).y;
        painter.line_segment([Pos2::new(xl, yo), Pos2::new(xl, y_line + 4.0)], Stroke::new(0.6_f32, dim));
        painter.line_segment([Pos2::new(xr, yo), Pos2::new(xr, y_line + 4.0)], Stroke::new(0.6_f32, dim));
        painter.line_segment([Pos2::new(xl, y_line), Pos2::new(xr, y_line)], Stroke::new(1.0_f32, dim));
        arrow(Pos2::new(xl, y_line), Vec2::new(-1.0, 0.0));
        arrow(Pos2::new(xr, y_line), Vec2::new(1.0, 0.0));
        let g = painter.layout_no_wrap(name.to_string(), font.clone(), dim);
        painter.galley(Pos2::new(rect.left() + 2.0, y_line - g.size().y - 10.0), g, dim);
        let vb = fmt(val);
        let gv = painter.layout_no_wrap(vb, font.clone(), ink);
        let rr = Rect::from_min_size(Pos2::new(rect.left() + 2.0, y_line - 8.0), gv.size() + Vec2::new(8.0, 4.0));
        painter.rect_filled(rr, 2.0_f32, vis.extreme_bg_color);
        painter.rect_stroke(rr, 2.0_f32, Stroke::new(1.0_f32, dim), egui::StrokeKind::Inside);
        painter.galley(rr.min + Vec2::new(4.0, 2.0), gv, ink);
        painter.line_segment([Pos2::new(rr.right(), y_line), Pos2::new(xl - 6.0, y_line)], Stroke::new(0.6_f32, dim));
    };
    hdim(if g.engraving { th } else { 0.0 }, r, tip_y + 30.0, t!("tool_sketch.diameter"), t.diameter);
    if g.engraving {
        // Value boxes on the left, a line to the place each belongs to.
        let mid = th * 0.5;
        let angle = if t.tip_deg > 0.0 { format!("{:.1}", t.tip_deg).trim_end_matches(".0").to_string() + "°" } else { "—".into() };
        let marks = [(tip_y - 14.0, at(-g.tip_r(), 0.0), t!("tool_sketch.tip_diameter"), fmt(t.tip_dia)), (tip_y - 56.0, at(-(g.tip_r() + r) * 0.5, mid), t!("tool_sketch.tip_angle"), angle)];
        for (y, to, name, value) in marks {
            let n = painter.layout_no_wrap(name.to_string(), font.clone(), dim);
            painter.galley(Pos2::new(rect.left() + 2.0, y - n.size().y - 10.0), n, dim);
            let gv = painter.layout_no_wrap(value, font.clone(), ink);
            let rr = Rect::from_min_size(Pos2::new(rect.left() + 2.0, y - 8.0), gv.size() + Vec2::new(8.0, 4.0));
            painter.rect_filled(rr, 2.0_f32, vis.extreme_bg_color);
            painter.rect_stroke(rr, 2.0_f32, Stroke::new(1.0_f32, dim), egui::StrokeKind::Inside);
            painter.galley(rr.min + Vec2::new(4.0, 2.0), gv, ink);
            painter.line_segment([Pos2::new(rr.right(), y), to], Stroke::new(0.6_f32, dim));
        }
    }
    // Shank diameter between the flutes and the holder (or the shank end).
    let shank_top = g.stickout.filter(|&v| v > 0.0 && v < l1).unwrap_or(l1);
    // The point before (rs, l1) is where the full shank begins.
    let shank_start = prof[prof.len().saturating_sub(3)].1;
    let shank_y = (shank_start + shank_top) * 0.5;
    let sy = at(0.0, shank_y).y;
    if sy < tip_y - 60.0 {
        hdim(shank_y, rs, sy, t!("tool_sketch.shank_diameter"), t.shank_dia);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sketch(kind: ToolKind) -> ToolSketch {
        ToolSketch {
            kind,
            diameter: 10.0,
            corner: 0.0,
            flute_len: 20.0,
            overall: 50.0,
            shoulder_len: 30.0,
            neck_dia: 9.0,
            shank_dia: 10.0,
            tip_deg: 0.0,
            helix_deg: 30.0,
            stickout: Some(35.0),
            engraving: false,
            tip_dia: 0.0,
            pilot_len: 0.0,
        }
    }

    /// 2027-01-01 (the user's photo): a centre drill is a thin pilot with a
    /// drill point, then a 60° cone up to the thicker shank.
    #[test]
    fn a_centre_drill_has_a_pilot_and_a_cone() {
        let t = ToolSketch::template(ToolKind::CenterDrill);
        let p = t.profile();
        let (foot, top) = (p[2], p[3]);
        assert_eq!((p[1].0, foot), (1.575, (1.575, 3.9)), "{p:?}");
        assert!(p[1].1 < foot.1 && top.0 == 4.0 && top.1 < t.flute_len, "{p:?}");
        assert!((2.0 * ((top.0 - foot.0) / (top.1 - foot.1)).atan().to_degrees() - 60.0).abs() < 1e-9, "{p:?}");
    }


    /// The profile climbs from the tip to l1 and passes the flute end,
    /// the neck and the shank at their diameters.
    #[test]
    fn profile_follows_the_tool_data() {
        for kind in ToolKind::ALL {
            let p = sketch(kind).profile();
            assert!(p.windows(2).all(|w| w[1].1 >= w[0].1 - 1e-9), "{kind:?}: {p:?}");
            assert_eq!(p.first(), Some(&(0.0, 0.0)));
            assert_eq!(p.last(), Some(&(0.0, 50.0)));
            assert!(p.contains(&(5.0, 20.0)), "{kind:?}: flute end missing {p:?}");
            assert!(p.contains(&(4.5, 30.0)), "{kind:?}: neck missing {p:?}");
            assert!(p.contains(&(5.0, 50.0)), "{kind:?}: shank missing {p:?}");
        }
        let ball = ToolSketch::template(ToolKind::BallMill).profile();
        assert!(ball.iter().any(|&(x, y)| (x - 5.0).abs() < 1e-9 && (y - 5.0).abs() < 1e-9));
    }

    /// An engraving point is drawn with its own angle and tip, not as the
    /// 90° chamfer mill.
    #[test]
    fn an_engraving_point_has_its_own_shape() {
        for (deg, tip) in [(20.0_f64, 0.1), (30.0, 0.2), (60.0, 0.2), (90.0, 0.2)] {
            let t = ToolSketch { diameter: 3.175, tip_deg: deg, tip_dia: tip, engraving: true, ..sketch(ToolKind::ChamferMill) };
            let p = t.picture().profile();
            let ((r0, y0), (r1, y1)) = (p[1], p[2]);
            assert!((r0 / r1 - tip / 3.175).abs() < 1e-9 && y0 == 0.0, "{p:?}");
            assert!((2.0 * ((r1 - r0) / (y1 - y0)).atan().to_degrees() - deg).abs() < 1e-9, "{p:?}");
            assert!(p[3..p.len() - 1].iter().all(|q| q.0 == r1), "a round shank above: {p:?}");
        }
    }

    /// Every kind has its own fixed picture, valid for all its tools.
    #[test]
    fn every_kind_has_one_picture() {
        let mut seen = Vec::new();
        for kind in ToolKind::ALL {
            let p = ToolSketch::template(kind.normalize(0.0)).profile();
            assert!(p.windows(2).all(|w| w[1].1 >= w[0].1 - 1e-9), "{kind:?}: {p:?}");
            assert!(!seen.contains(&p), "{kind:?} has the picture of another kind");
            seen.push(p);
        }
    }
}

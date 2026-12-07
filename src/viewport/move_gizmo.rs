//! 3-axis move gizmo (accepted 2026-12-06): three arrows X / Y / Z at a
//! point, drawn over the view; dragging an arrow moves along that world
//! axis only. The offset follows the pointer ray exactly (closest point of
//! the ray to the axis line), not the screen distance, so a slanted view
//! does not distort it. Used by „Futter ausrichten“.

use eframe::egui;
use glam::{DMat4, DVec3};

use crate::geometry::spatial_query::Ray;

/// Arrow length on screen [px] and pick distance to an arrow [px].
pub const ARROW_PX: f32 = 90.0;
pub const PICK_PX: f32 = 9.0;

pub const AXES: [DVec3; 3] = [DVec3::X, DVec3::Y, DVec3::Z];
const COLORS: [egui::Color32; 3] = [
    egui::Color32::from_rgb(220, 60, 60),
    egui::Color32::from_rgb(60, 180, 75),
    egui::Color32::from_rgb(60, 110, 230),
];

/// World length of the arrows so they show about [`ARROW_PX`] long (the
/// mean screen scale of the three axes at `origin`).
pub fn arrow_len(vp: DMat4, rect: egui::Rect, origin: DVec3) -> Option<f64> {
    let o = super::overlays::project(vp, origin, rect)?;
    let px: Vec<f32> = AXES
        .iter()
        .filter_map(|a| super::overlays::project(vp, origin + *a, rect).map(|p| p.distance(o)))
        .filter(|d| *d > 1e-3)
        .collect();
    if px.is_empty() {
        return None;
    }
    let mean = px.iter().sum::<f32>() / px.len() as f32;
    Some((ARROW_PX / mean) as f64)
}

fn seg_dist(p: egui::Pos2, a: egui::Pos2, b: egui::Pos2) -> f32 {
    let ab = b - a;
    let l2 = ab.length_sq();
    let t = if l2 < 1e-6 { 0.0 } else { ((p - a).dot(ab) / l2).clamp(0.0, 1.0) };
    p.distance(a + ab * t)
}

/// The arrow under `pos` (0 = X, 1 = Y, 2 = Z).
pub fn axis_at(vp: DMat4, rect: egui::Rect, origin: DVec3, pos: egui::Pos2) -> Option<usize> {
    let len = arrow_len(vp, rect, origin)?;
    let o = super::overlays::project(vp, origin, rect)?;
    (0..3)
        .filter_map(|i| super::overlays::project(vp, origin + AXES[i] * len, rect).map(|e| (i, seg_dist(pos, o, e))))
        .filter(|(_, d)| *d <= PICK_PX)
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(i, _)| i)
}

/// Parameter along the line `p + t·a` (unit `a`) of its point closest to the
/// ray; `None` when the ray runs along the line.
pub fn line_param(ray: &Ray, p: DVec3, a: DVec3) -> Option<f64> {
    let d = ray.direction.normalize_or_zero();
    let w = ray.origin - p;
    let b = a.dot(d);
    let den = 1.0 - b * b;
    if den < 1e-6 {
        return None;
    }
    Some((a.dot(w) - b * d.dot(w)) / den)
}

/// Snap `v` to `step`.
pub fn snap(v: f64, step: f64) -> f64 {
    (v / step).round() * step
}

pub fn draw(painter: &egui::Painter, vp: DMat4, rect: egui::Rect, origin: DVec3, hot: Option<usize>) {
    let Some(len) = arrow_len(vp, rect, origin) else { return };
    let Some(o) = super::overlays::project(vp, origin, rect) else { return };
    for i in 0..3 {
        let Some(e) = super::overlays::project(vp, origin + AXES[i] * len, rect) else { continue };
        let w = if hot == Some(i) { 4.5 } else { 3.0 };
        painter.line_segment([o, e], egui::Stroke::new(w, COLORS[i]));
        let dir = (e - o).normalized();
        let side = egui::vec2(-dir.y, dir.x) * 6.0;
        painter.add(egui::Shape::convex_polygon(
            vec![e + dir * 12.0, e + side, e - side],
            COLORS[i],
            egui::Stroke::NONE,
        ));
        painter.text(e + dir * 20.0, egui::Align2::CENTER_CENTER, ["X", "Y", "Z"][i], egui::FontId::proportional(13.0), COLORS[i]);
    }
    painter.circle_filled(o, 4.0, egui::Color32::WHITE);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The offset along an axis follows the ray exactly: a ray through
    /// p + 7·a (from any side) gives 7.
    #[test]
    fn line_param_is_exact() {
        let p = DVec3::new(1.0, 2.0, 3.0);
        for a in AXES {
            for from in [DVec3::new(50.0, -80.0, 40.0), DVec3::new(-30.0, 20.0, 90.0)] {
                let target = p + a * 7.0;
                let ray = Ray { origin: from, direction: (target - from).normalize() };
                assert!((line_param(&ray, p, a).unwrap() - 7.0).abs() < 1e-9);
            }
        }
        assert!((snap(1.26, 0.1) - 1.3).abs() < 1e-9);
        assert!((snap(1.6, 1.0) - 2.0).abs() < 1e-9);
    }
}

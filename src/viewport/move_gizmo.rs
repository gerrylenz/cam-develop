//! 3-axis move gizmo (accepted 2026-12-06): three arrows X / Y / Z at a
//! point, drawn over the view; dragging an arrow moves along that world
//! axis only. The offset follows the pointer ray exactly (closest point of
//! the ray to the axis line), not the screen distance, so a slanted view
//! does not distort it. Optionally a horizontal ring about the point: a drag
//! on it turns about world Z (the angle in the table plane). Used by
//! „Futter ausrichten“ (ring 2026-12-09: turn the chuck in 90° steps).

use eframe::egui;
use glam::{DMat4, DVec3};

use crate::geometry::spatial_query::Ray;

/// Arrow length on screen [px] and pick distance to an arrow [px].
pub const ARROW_PX: f32 = 140.0;
pub const PICK_PX: f32 = 12.0;
/// Ring radius as a share of the arrow length.
const RING_SHARE: f64 = 0.7;
/// Index of the ring in [`axis_at`] / the drag (after the three arrows).
pub const RING: usize = 3;
const RING_COLOR: egui::Color32 = egui::Color32::from_rgb(235, 170, 40);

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

/// The ring on screen: a closed polyline of the horizontal circle.
fn ring_points(vp: DMat4, rect: egui::Rect, origin: DVec3, len: f64) -> Vec<egui::Pos2> {
    let r = len * RING_SHARE;
    (0..=72)
        .filter_map(|k| {
            let a = k as f64 * std::f64::consts::TAU / 72.0;
            super::overlays::project(vp, origin + DVec3::new(a.cos() * r, a.sin() * r, 0.0), rect)
        })
        .collect()
}

/// The arrow under `pos` (0 = X, 1 = Y, 2 = Z) or, with `ring`, the ring
/// ([`RING`]).
pub fn axis_at(vp: DMat4, rect: egui::Rect, origin: DVec3, pos: egui::Pos2, ring: bool) -> Option<usize> {
    let len = arrow_len(vp, rect, origin)?;
    let o = super::overlays::project(vp, origin, rect)?;
    let arrows = (0..3).filter_map(|i| super::overlays::project(vp, origin + AXES[i] * len, rect).map(|e| (i, seg_dist(pos, o, e))));
    let ring_d = ring
        .then(|| ring_points(vp, rect, origin, len).windows(2).map(|w| seg_dist(pos, w[0], w[1])).fold(f32::INFINITY, f32::min))
        .map(|d| (RING, d));
    arrows
        .chain(ring_d)
        .filter(|(_, d)| *d <= PICK_PX)
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(i, _)| i)
}

/// Angle about world Z [rad] of the point where the ray meets the horizontal
/// plane through `origin`; `None` when the ray runs along the plane.
pub fn ring_angle(ray: &Ray, origin: DVec3) -> Option<f64> {
    let d = ray.direction;
    if d.z.abs() < 1e-9 {
        return None;
    }
    let t = (origin.z - ray.origin.z) / d.z;
    let h = ray.origin + d * t - origin;
    (h.x.hypot(h.y) > 1e-9).then(|| h.y.atan2(h.x))
}

/// `a` wrapped into (−π, π].
pub fn wrap_angle(a: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    let w = a.rem_euclid(tau);
    if w > std::f64::consts::PI { w - tau } else { w }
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

pub fn draw(painter: &egui::Painter, vp: DMat4, rect: egui::Rect, origin: DVec3, hot: Option<usize>, ring: bool) {
    let Some(len) = arrow_len(vp, rect, origin) else { return };
    let Some(o) = super::overlays::project(vp, origin, rect) else { return };
    if ring {
        let w = if hot == Some(RING) { 6.0 } else { 3.5_f32 };
        painter.add(egui::Shape::line(ring_points(vp, rect, origin, len), egui::Stroke::new(w, RING_COLOR)));
    }
    for i in 0..3 {
        let Some(e) = super::overlays::project(vp, origin + AXES[i] * len, rect) else { continue };
        let w = if hot == Some(i) { 6.0 } else { 4.0_f32 };
        painter.line_segment([o, e], egui::Stroke::new(w, COLORS[i]));
        let dir = (e - o).normalized();
        let side = egui::vec2(-dir.y, dir.x) * 9.0;
        painter.add(egui::Shape::convex_polygon(
            vec![e + dir * 18.0, e + side, e - side],
            COLORS[i],
            egui::Stroke::NONE,
        ));
        painter.text(e + dir * 30.0, egui::Align2::CENTER_CENTER, ["X", "Y", "Z"][i], egui::FontId::proportional(17.0), COLORS[i]);
    }
    painter.circle_filled(o, 6.0, egui::Color32::WHITE);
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

    /// The ring angle is the direction of the hit point in the table plane,
    /// from above or from a slanted view alike.
    #[test]
    fn ring_angle_is_exact() {
        let o = DVec3::new(10.0, -5.0, 40.0);
        for deg in [0.0_f64, 30.0, 90.0, 135.0, -100.0] {
            let a = deg.to_radians();
            let target = o + DVec3::new(a.cos(), a.sin(), 0.0) * 25.0;
            for from in [DVec3::new(0.0, 0.0, 300.0), DVec3::new(-200.0, 150.0, 120.0)] {
                let ray = Ray { origin: from, direction: (target - from).normalize() };
                assert!((wrap_angle(ring_angle(&ray, o).unwrap() - a)).abs() < 1e-9, "{deg}");
            }
        }
        assert!((wrap_angle(3.5 * std::f64::consts::PI) + 0.5 * std::f64::consts::PI).abs() < 1e-12);
    }
}

//! View selector in the viewport (top right of the free area): the axes as
//! seen from the camera — a click on an axis ball looks along it (+X right,
//! −Y front, +Z top …), dragging the disc orbits; a home button for the
//! isometric overview of the model and a button back to the previous view.

use crate::app::state::AppState;
use crate::viewport::navigation::StandardView;
use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};
use glam::{DVec2, DVec3};

/// Disc radius and axis length [px].
const DISC_R: f32 = 46.0;
const AXIS_R: f32 = 34.0;
const BALL_R: f32 = 11.0;
const RING_R: f32 = 7.0;
/// Size of the whole selector (disc + the two buttons above it).
pub const SIZE: Vec2 = Vec2::new(124.0, 118.0);

/// The standard view along one axis ball (+X → from the right, …).
fn view_of(axis: DVec3) -> StandardView {
    match (axis.x as i32, axis.y as i32, axis.z as i32) {
        (1, _, _) => StandardView::Right,
        (-1, _, _) => StandardView::Left,
        (_, 1, _) => StandardView::Back,
        (_, -1, _) => StandardView::Front,
        (_, _, 1) => StandardView::Top,
        _ => StandardView::Bottom,
    }
}

/// Draw the selector with its top-right corner at `top_right`.
pub fn show(ctx: &egui::Context, state: &mut AppState, top_right: Pos2) {
    let rect = Rect::from_min_size(Pos2::new(top_right.x - SIZE.x, top_right.y), SIZE);
    egui::Area::new(egui::Id::new("view_gizmo"))
        .fixed_pos(rect.min)
        .order(egui::Order::Middle)
        .show(ctx, |ui| {
            let (rect, _) = ui.allocate_exact_size(SIZE, Sense::hover());
            let center = Pos2::new(rect.center().x, rect.bottom() - DISC_R - 2.0);
            let painter = ui.painter();
            let dark = ui.visuals().dark_mode;
            let disc = Rect::from_center_size(center, Vec2::splat(DISC_R * 2.0));
            let disc_resp = ui.interact(disc, ui.id().with("gizmo_disc"), Sense::click_and_drag());
            // No background disc: the axes stand freely on the viewport (the
            // disc area still takes drags / clicks). The fill stays for the
            // small home / back buttons.
            let disc_fill = if dark { Color32::from_rgba_unmultiplied(20, 23, 28, 170) } else { Color32::from_rgba_unmultiplied(235, 238, 242, 200) };

            // Axes in camera space: x right, y up, z towards the viewer.
            let view = state.viewport.camera.view_matrix();
            let axes = [
                (DVec3::X, Color32::from_rgb(208, 72, 64), "X"),
                (DVec3::Y, Color32::from_rgb(70, 160, 80), "Y"),
                (DVec3::Z, Color32::from_rgb(52, 110, 200), "Z"),
            ];
            let mut balls: Vec<(f64, Pos2, DVec3, Color32, Option<&str>)> = Vec::new();
            for (dir, col, name) in axes {
                for (sign, label) in [(1.0, Some(name)), (-1.0, None)] {
                    let a = dir * sign;
                    let v = view.transform_vector3(a);
                    let p = center + Vec2::new(v.x as f32, -v.y as f32) * AXIS_R;
                    balls.push((v.z, p, a, col, label));
                }
            }
            // Far ones first.
            balls.sort_by(|a, b| a.0.total_cmp(&b.0));
            let pointer = ui.input(|i| i.pointer.hover_pos());
            let hit = |p: Pos2, r: f32| pointer.is_some_and(|q| q.distance(p) <= r + 2.0);
            let mut hovered: Option<DVec3> = None;
            for (_, p, a, _, label) in balls.iter().rev() {
                let r = if label.is_some() { BALL_R } else { RING_R };
                if hit(*p, r) {
                    hovered = Some(*a);
                    break;
                }
            }
            // The centre dot sits at depth 0: axes pointing at the viewer
            // cover it (top view: the Z ball is not marked by the dot).
            let dot_col = if dark { Color32::from_gray(200) } else { Color32::from_gray(60) };
            let mut dot_drawn = false;
            for (depth, p, a, col, label) in &balls {
                if !dot_drawn && *depth > 0.0 {
                    painter.circle_filled(center, 3.0, dot_col);
                    dot_drawn = true;
                }
                let hot = hovered == Some(*a);
                match label {
                    Some(l) => {
                        painter.line_segment([center, *p], Stroke::new(3.0_f32, *col));
                        let fill = if hot { col.gamma_multiply(1.35) } else { *col };
                        painter.circle_filled(*p, BALL_R, fill);
                        painter.text(*p, Align2::CENTER_CENTER, *l, FontId::proportional(13.0), Color32::WHITE);
                    }
                    None => {
                        painter.line_segment([center, *p], Stroke::new(2.0_f32, col.gamma_multiply(0.6)));
                        painter.circle_stroke(*p, RING_R, Stroke::new(if hot { 3.0_f32 } else { 2.0_f32 }, *col));
                    }
                }
            }
            if !dot_drawn {
                painter.circle_filled(center, 3.0, dot_col);
            }

            // Click on a ball: look along it. Drag on the disc: orbit.
            if disc_resp.clicked() {
                if let Some(a) = hovered {
                    state.viewport.prev_camera = Some(state.viewport.camera.clone());
                    state.viewport.apply_standard_view(view_of(a));
                }
            }
            if disc_resp.drag_started() {
                state.viewport.prev_camera = Some(state.viewport.camera.clone());
            }
            if disc_resp.dragged() {
                let d = disc_resp.drag_delta();
                state.viewport.camera.orbit(DVec2::new(d.x as f64 * 0.01, d.y as f64 * 0.01));
            }
            let tip = match hovered {
                Some(a) => format!("Ansicht {}", match view_of(a) {
                    StandardView::Right => "von rechts (+X)",
                    StandardView::Left => "von links (−X)",
                    StandardView::Back => "von hinten (+Y)",
                    StandardView::Front => "von vorn (−Y)",
                    StandardView::Top => "von oben (+Z)",
                    StandardView::Bottom => "von unten (−Z)",
                    StandardView::Isometric => "isometrisch",
                }),
                None => "Ziehen: Ansicht drehen · Klick auf eine Achse: entlang der Achse sehen".into(),
            };
            disc_resp.on_hover_text(tip);

            // Buttons above the disc: home (left), previous view (right).
            let b = 26.0;
            let home = Rect::from_min_size(Pos2::new(center.x - DISC_R - 4.0, rect.top()), Vec2::splat(b));
            let back = Rect::from_min_size(Pos2::new(center.x + DISC_R + 4.0 - b, rect.top()), Vec2::splat(b));
            for (r, icon, tip, id) in [
                (home, "home", "Startansicht: isometrisch, ganzes Modell", "gizmo_home"),
                (back, "undo", "Vorherige Ansicht", "gizmo_back"),
            ] {
                let resp = ui.interact(r, ui.id().with(id), Sense::click());
                let fill = if resp.hovered() { disc_fill.gamma_multiply(1.5) } else { disc_fill };
                ui.painter().circle_filled(r.center(), b * 0.5, fill);
                crate::ui::svg_icons::paint(ui.painter(), Rect::from_center_size(r.center(), Vec2::splat(16.0)), icon, 1.0);
                let resp = resp.on_hover_text(tip);
                if resp.clicked() {
                    match id {
                        "gizmo_home" => {
                            state.viewport.prev_camera = Some(state.viewport.camera.clone());
                            state.viewport.apply_standard_view(StandardView::Isometric);
                            state.viewport.fit_scene(&state.scene, 1.0);
                        }
                        _ => {
                            if let Some(prev) = state.viewport.prev_camera.take() {
                                let now = std::mem::replace(&mut state.viewport.camera, prev);
                                state.viewport.prev_camera = Some(now);
                            }
                        }
                    }
                }
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Each ball looks along its axis from that side.
    #[test]
    fn balls_map_to_the_standard_views() {
        assert_eq!(view_of(DVec3::X), StandardView::Right);
        assert_eq!(view_of(-DVec3::X), StandardView::Left);
        assert_eq!(view_of(DVec3::Y), StandardView::Back);
        assert_eq!(view_of(-DVec3::Y), StandardView::Front);
        assert_eq!(view_of(DVec3::Z), StandardView::Top);
        assert_eq!(view_of(-DVec3::Z), StandardView::Bottom);
    }
}

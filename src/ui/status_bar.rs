use crate::app::state::AppState;
use crate::renderer::camera::Projection;
use crate::ui::shell;
use crate::ui::theme::{self, metrics};
use crate::viewport::navigation::DisplayMode;
use eframe::egui::{self, Align2, FontId, Pos2, Rect, Sense, Stroke, Vec2};

pub fn show(ctx: &egui::Context, state: &AppState, importing: bool, card: Rect) {
    let tokens = theme::tokens();
    egui::Area::new(egui::Id::new("status_bar_card"))
        .fixed_pos(card.min)
        .order(egui::Order::Middle)
        .interactable(true)
        .show(ctx, |ui| {
            let frame = egui::Frame::NONE
                .fill(shell::chrome_fill())
                .stroke(Stroke::new(1.0_f32, tokens.border));
            frame.show(ui, |ui| {
                ui.set_min_size(card.size());
                ui.set_max_size(card.size());
                let rect = ui.max_rect();
                ui.interact(rect, ui.id().with("status_bg"), Sense::click());
                ui.painter().line_segment(
                    [
                        Pos2::new(rect.left(), rect.top() + 0.5),
                        Pos2::new(rect.right(), rect.top() + 0.5),
                    ],
                    Stroke::new(1.0_f32, tokens.border),
                );
                ui.allocate_exact_size(Vec2::new(rect.width(), metrics::STATUS), Sense::hover());

                let file = state
                    .last_path
                    .as_ref()
                    .and_then(|p| p.file_name())
                    .map(|s| s.to_string_lossy().into_owned())
                    .unwrap_or_else(|| "—".into());
                let status_left = if importing {
                    t!("status_bar.importing").to_string()
                } else if state.error.is_some() {
                    t!("status_bar.error").to_string()
                } else if state.document.is_some() {
                    t!("common.ok").to_string()
                } else {
                    t!("status_bar.ready").to_string()
                };
                let status_color = if state.error.is_some() {
                    tokens.error
                } else if state.document.is_some() && !importing {
                    tokens.ok
                } else {
                    tokens.text_dim
                };

                let bodies = state
                    .document
                    .as_ref()
                    .map(|d| d.bodies.len())
                    .unwrap_or(0);
                let tris = state
                    .document
                    .as_ref()
                    .map(|d| d.triangle_count())
                    .unwrap_or(0);
                let proj = match state.viewport.camera.projection {
                    Projection::Perspective => t!("status_bar.perspective"),
                    Projection::Orthographic => t!("status_bar.orthographic"),
                };
                let mode = match state.viewport.display_mode {
                    DisplayMode::Shaded => "Shaded",
                    DisplayMode::ShadedWithEdges => "Shaded+Edges",
                    DisplayMode::Wireframe => "Wireframe",
                    DisplayMode::HiddenLineRemoval => "HLR",
                };
                let mut left = t!(
                    "status_bar.summary",
                    file = file,
                    status_left = status_left,
                    bodies = bodies,
                    tris = tris,
                    proj = proj,
                    mode = mode
                );
                if let Some(d) = state.import_duration {
                    left.push_str(&format!("  ·  {:.2}s", d.as_secs_f64()));
                }

                ui.painter().text(
                    Pos2::new(rect.left() + 10.0, rect.center().y),
                    Align2::LEFT_CENTER,
                    left,
                    FontId::proportional(metrics::FONT_CAPTION),
                    status_color,
                );

                let hint = if let Some(err) = &state.error {
                    truncate(err, 48)
                } else {
                    truncate(&state.status, 56)
                };
                let hint_color = if state.error.is_some() {
                    tokens.error
                } else {
                    tokens.text_dim
                };
                ui.painter().text(
                    Pos2::new(rect.right() - 10.0, rect.center().y),
                    Align2::RIGHT_CENTER,
                    hint,
                    FontId::proportional(metrics::FONT_CAPTION),
                    hint_color,
                );
            });
        });
}

fn truncate(s: &str, max_chars: usize) -> String {
    let count = s.chars().count();
    if count <= max_chars {
        s.to_string()
    } else {
        let mut out: String = s.chars().take(max_chars.saturating_sub(1)).collect();
        out.push('…');
        out
    }
}

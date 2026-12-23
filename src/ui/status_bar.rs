use crate::app::state::AppState;
use crate::renderer::camera::Projection;
use crate::ui::shell;
use crate::ui::theme::{self, metrics};
use crate::viewport::navigation::DisplayMode;
use eframe::egui::{self, FontId, Pos2, Rect, Sense, Stroke, Vec2};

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

                let font = FontId::proportional(metrics::FONT_CAPTION);
                let left_g = ui.painter().layout_no_wrap(left, font.clone(), status_color);
                let left_end = rect.left() + 10.0 + left_g.size().x;
                ui.painter().galley(Pos2::new(rect.left() + 10.0, rect.center().y - 0.5 * left_g.size().y), left_g, status_color);

                // Messages made earlier, or in code: lengths in the unit shown.
                let full = crate::i18n::units::text(state.error.as_deref().unwrap_or(&state.status));
                let full = full.as_ref();
                let hint_color = if state.error.is_some() {
                    tokens.error
                } else {
                    tokens.text_dim
                };
                // The message takes the room right of the summary; cut to it
                // (the whole text in the tooltip).
                let room = (rect.right() - 10.0 - (left_end + 24.0)).max(0.0);
                let fits = |t: &str| ui.painter().layout_no_wrap(t.to_string(), font.clone(), hint_color).size().x <= room;
                let one_line = full.replace('\n', " · ");
                let hint = fit_to(&one_line, fits);
                let cut = hint != one_line;
                let hint_g = ui.painter().layout_no_wrap(hint, font.clone(), hint_color);
                let at = Pos2::new(rect.right() - 10.0 - hint_g.size().x, rect.center().y - 0.5 * hint_g.size().y);
                let hint_rect = Rect::from_min_size(at, hint_g.size());
                ui.painter().galley(at, hint_g, hint_color);
                if cut && !full.is_empty() {
                    ui.interact(hint_rect, ui.id().with("status_hint"), Sense::hover()).on_hover_ui(|ui| {
                        ui.set_max_width(640.0);
                        ui.label(full);
                    });
                }
            });
        });
}

/// The longest start of `s` (with „…“ when cut) for which `fits` holds.
fn fit_to(s: &str, fits: impl Fn(&str) -> bool) -> String {
    if fits(s) {
        return s.to_string();
    }
    let chars: Vec<char> = s.chars().collect();
    let cut = |n: usize| {
        let mut out: String = chars[..n].iter().collect();
        out.push('…');
        out
    };
    // Binary search on the number of characters kept.
    let (mut lo, mut hi) = (0usize, chars.len());
    while lo < hi {
        let mid = (lo + hi).div_ceil(2);
        if fits(&cut(mid)) { lo = mid } else { hi = mid - 1 }
    }
    if lo == 0 && !fits(&cut(0)) { String::new() } else { cut(lo) }
}

#[cfg(test)]
mod tests {
    use super::fit_to;

    #[test]
    fn the_status_message_is_cut_to_the_room_it_has() {
        let fits = |n: usize| move |t: &str| t.chars().count() <= n;
        assert_eq!(fit_to("kurz", fits(10)), "kurz");
        assert_eq!(fit_to("eine lange Meldung", fits(8)), "eine la…");
        assert_eq!(fit_to("abc", fits(0)), "");
    }
}

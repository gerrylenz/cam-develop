//! Client-side window decoration: the app bar is the window title bar.
//!
//! The native decoration is switched off in `main.rs` (unless
//! `CAM_DEVELOP_SYSTEM_TITLEBAR=1`). This module supplies what the system
//! title bar did: move by dragging, maximise by double-click, minimise /
//! maximise / close buttons, and resize zones along the window edges.

use crate::ui::theme;
use eframe::egui::{
    self, Color32, CornerRadius, CursorIcon, Pos2, Rect, ResizeDirection, Sense, Stroke, Ui, Vec2,
    ViewportCommand,
};

/// Width of one window-control button.
pub const CONTROL_W: f32 = 44.0;
/// Edge band that resizes the window [points].
pub const RESIZE_BAND: f32 = 5.0;

/// True when the client draws its own title bar (system decoration off).
pub fn client_side_decorations() -> bool {
    std::env::var_os("CAM_DEVELOP_SYSTEM_TITLEBAR").is_none()
}

fn is_maximized(ctx: &egui::Context) -> bool {
    ctx.input(|i| i.viewport().maximized.unwrap_or(false))
}

/// Whole-bar background interaction: drag = move window, double-click = maximise
/// / restore. Call **before** painting the bar's buttons so they stay on top.
pub fn window_drag_area(ui: &mut Ui, bar: Rect) {
    if !client_side_decorations() {
        return;
    }
    let resp = ui.interact(bar, ui.id().with("title_bar_drag"), Sense::click_and_drag());
    if resp.double_clicked() {
        let max = is_maximized(ui.ctx());
        ui.ctx().send_viewport_cmd(ViewportCommand::Maximized(!max));
    } else if resp.drag_started_by(egui::PointerButton::Primary) {
        ui.ctx().send_viewport_cmd(ViewportCommand::StartDrag);
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Control {
    Minimize,
    Maximize,
    Close,
}

/// Paint minimise / maximise-restore / close at the right end of `bar`.
/// Returns the x coordinate left of the buttons (or `bar.right()` when the
/// system title bar is used).
pub fn window_controls(ui: &mut Ui, bar: Rect) -> f32 {
    if !client_side_decorations() {
        return bar.right();
    }
    let ctx = ui.ctx().clone();
    let maximized = is_maximized(&ctx);
    let mut x = bar.right();
    for c in [Control::Close, Control::Maximize, Control::Minimize] {
        let r = Rect::from_min_max(
            Pos2::new(x - CONTROL_W, bar.top()),
            Pos2::new(x, bar.bottom()),
        );
        x -= CONTROL_W;
        if control_button(ui, r, c, maximized) {
            match c {
                Control::Minimize => ctx.send_viewport_cmd(ViewportCommand::Minimized(true)),
                Control::Maximize => ctx.send_viewport_cmd(ViewportCommand::Maximized(!maximized)),
                Control::Close => ctx.send_viewport_cmd(ViewportCommand::Close),
            }
        }
    }
    x
}

fn control_button(ui: &mut Ui, rect: Rect, c: Control, maximized: bool) -> bool {
    let t = theme::tokens();
    let resp = ui.interact(rect, ui.id().with(("win_ctl", c as u8)), Sense::click());
    if resp.hovered() {
        let fill = if c == Control::Close {
            t.error
        } else {
            t.app_bar_hover_button
        };
        ui.painter().rect_filled(rect, CornerRadius::ZERO, fill);
    }
    let ink = if resp.hovered() && c == Control::Close {
        Color32::WHITE
    } else {
        t.app_bar_text
    };
    let s = Stroke::new(1.2_f32, ink);
    let cen = rect.center();
    let h = 5.0;
    let p = ui.painter();
    match c {
        Control::Minimize => {
            p.line_segment([cen + Vec2::new(-h, 0.0), cen + Vec2::new(h, 0.0)], s);
        }
        Control::Maximize if maximized => {
            // Restore glyph: two offset squares.
            let back =
                Rect::from_center_size(cen + Vec2::new(1.5, -1.5), Vec2::splat(2.0 * h - 2.0));
            let front =
                Rect::from_center_size(cen + Vec2::new(-1.5, 1.5), Vec2::splat(2.0 * h - 2.0));
            p.rect_stroke(back, CornerRadius::ZERO, s, egui::StrokeKind::Middle);
            p.rect_filled(front, CornerRadius::ZERO, t.app_bar);
            p.rect_stroke(front, CornerRadius::ZERO, s, egui::StrokeKind::Middle);
        }
        Control::Maximize => {
            let r = Rect::from_center_size(cen, Vec2::splat(2.0 * h));
            p.rect_stroke(r, CornerRadius::ZERO, s, egui::StrokeKind::Middle);
        }
        Control::Close => {
            p.line_segment([cen + Vec2::new(-h, -h), cen + Vec2::new(h, h)], s);
            p.line_segment([cen + Vec2::new(-h, h), cen + Vec2::new(h, -h)], s);
        }
    }
    let tip = match c {
        Control::Minimize => t!("title_bar.minimize"),
        Control::Maximize if maximized => t!("title_bar.restore"),
        Control::Maximize => t!("title_bar.maximize"),
        Control::Close => t!("common.close"),
    };
    resp.on_hover_text(tip).clicked()
}

/// Edge / corner zones that start a native window resize (not when maximised).
pub fn resize_zones(ctx: &egui::Context) {
    if !client_side_decorations() || is_maximized(ctx) {
        return;
    }
    let full = ctx.screen_rect();
    let b = RESIZE_BAND;
    let c = b * 3.0; // corner grab size
    let zones: [(Rect, ResizeDirection, CursorIcon); 8] = [
        (
            Rect::from_min_max(full.left_top(), Pos2::new(full.left() + c, full.top() + c)),
            ResizeDirection::NorthWest,
            CursorIcon::ResizeNorthWest,
        ),
        (
            Rect::from_min_max(
                Pos2::new(full.right() - c, full.top()),
                Pos2::new(full.right(), full.top() + c),
            ),
            ResizeDirection::NorthEast,
            CursorIcon::ResizeNorthEast,
        ),
        (
            Rect::from_min_max(
                Pos2::new(full.left(), full.bottom() - c),
                Pos2::new(full.left() + c, full.bottom()),
            ),
            ResizeDirection::SouthWest,
            CursorIcon::ResizeSouthWest,
        ),
        (
            Rect::from_min_max(
                Pos2::new(full.right() - c, full.bottom() - c),
                full.right_bottom(),
            ),
            ResizeDirection::SouthEast,
            CursorIcon::ResizeSouthEast,
        ),
        (
            Rect::from_min_max(
                Pos2::new(full.left() + c, full.top()),
                Pos2::new(full.right() - c, full.top() + b),
            ),
            ResizeDirection::North,
            CursorIcon::ResizeNorth,
        ),
        (
            Rect::from_min_max(
                Pos2::new(full.left() + c, full.bottom() - b),
                Pos2::new(full.right() - c, full.bottom()),
            ),
            ResizeDirection::South,
            CursorIcon::ResizeSouth,
        ),
        (
            Rect::from_min_max(
                Pos2::new(full.left(), full.top() + c),
                Pos2::new(full.left() + b, full.bottom() - c),
            ),
            ResizeDirection::West,
            CursorIcon::ResizeWest,
        ),
        (
            Rect::from_min_max(
                Pos2::new(full.right() - b, full.top() + c),
                Pos2::new(full.right(), full.bottom() - c),
            ),
            ResizeDirection::East,
            CursorIcon::ResizeEast,
        ),
    ];
    egui::Area::new(egui::Id::new("window_resize_zones"))
        .fixed_pos(full.min)
        .order(egui::Order::Foreground)
        .interactable(true)
        .show(ctx, |ui| {
            for (i, (rect, dir, cursor)) in zones.into_iter().enumerate() {
                let resp = ui
                    .interact(rect, ui.id().with(("resize", i)), Sense::drag())
                    .on_hover_cursor(cursor);
                if resp.drag_started_by(egui::PointerButton::Primary) {
                    ctx.send_viewport_cmd(ViewportCommand::BeginResize(dir));
                }
            }
        });
}

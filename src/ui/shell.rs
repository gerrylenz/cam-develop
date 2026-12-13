//! Floating shell geometry — full-bleed viewport with overlay cards below the title bar.

use crate::ui::theme::{self, metrics};
use eframe::egui::{self, Color32, Pos2, Rect, Sense, Ui, Vec2};

/// Gap from the viewport edge to floating cards.
pub const SHELL_GAP: f32 = metrics::SHELL_GAP;

/// Width of the playback card at most [px].
pub const PLAYBACK_MAX_W: f32 = 860.0;
/// Gap between the playback card and the status bar [px].
pub const PLAYBACK_ABOVE_STATUS: f32 = 5.0;

/// Per-card drag offsets from the docked default position.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct CardOffsets {
    pub top_chrome: Vec2,
    pub browser: Vec2,
    pub properties: Vec2,
    pub playback: Vec2,
    /// Phase 14.10 — Restbearbeitung panel.
    #[serde(default)]
    pub rest: Vec2,
}

/// Planned card rectangles for one frame.
#[derive(Clone, Debug)]
pub struct Layout {
    /// Window title bar = app bar (full width, top edge).
    pub title_bar: Rect,
    /// Combined app-bar + ribbon card.
    pub top_chrome: Rect,
    pub browser: Rect,
    pub properties: Rect,
    pub playback: Option<Rect>,
    /// Phase 14.10 — optional Restbearbeitung panel (shell card, not Window).
    pub rest: Option<Rect>,
    pub status: Rect,
    /// Interior used to clamp dragged cards (excludes status bar).
    pub drag_bounds: Rect,
    /// Max user-resizable height for browser/properties (status bar top − 10px).
    pub side_max_height: f32,
}

impl Layout {
    /// Compute floating card rects inside `available` (usually the full window).
    ///
    /// `browser_height` / `props_height` are user-chosen heights (0 = fill to max).
    /// Side cards end `PLAYBACK_ABOVE_STATUS` above the status bar at most.
    pub fn compute(
        available: Rect,
        browser_width: f32,
        props_width: f32,
        browser_height: f32,
        props_height: f32,
        playback_height: Option<f32>,
        // When `Some((w,h))`, dock a Restbearbeitung panel in the center strip.
        rest_size: Option<(f32, f32)>,
        offsets: &CardOffsets,
    ) -> Self {
        let gap = SHELL_GAP;
        let title_bar = Rect::from_min_size(
            available.left_top(),
            Vec2::new(available.width(), metrics::APP_BAR),
        );
        let left = available.left() + gap;
        let top = title_bar.bottom() + gap;
        let right = (available.right() - gap).max(left);
        let bottom = available.bottom();

        let status = Rect::from_min_max(
            Pos2::new(available.left(), bottom - metrics::STATUS),
            Pos2::new(available.right(), bottom),
        );
        // Floor of the cards: their outer edge ends PLAYBACK_ABOVE_STATUS
        // above the status bar (same gap as the playback card).
        let card_floor = status.top() - PLAYBACK_ABOVE_STATUS;

        let drag_bounds = Rect::from_min_max(
            Pos2::new(available.left() + gap, title_bar.bottom() + gap),
            Pos2::new(available.right() - gap, card_floor),
        );

        // Docked anchors (before user drag).
        let top_docked = Rect::from_min_size(
            Pos2::new(left, top),
            Vec2::new((right - left).max(0.0), metrics::RIBBON),
        );

        let content_top = top_docked.bottom() + gap;
        let max_side_h = (card_floor - content_top).max(metrics::CARD_MIN_HEIGHT);

        let browser_w = browser_width
            .clamp(170.0, 620.0)
            .min((right - left - gap - props_width.clamp(160.0, 480.0)).max(120.0));
        let props_w = props_width
            .clamp(160.0, 480.0)
            .min((right - left - gap - browser_w).max(120.0));

        let browser_h = clamp_card_height(browser_height, max_side_h);
        let props_h = clamp_card_height(props_height, max_side_h);

        let browser_docked = Rect::from_min_size(
            Pos2::new(left, content_top),
            Vec2::new(browser_w, browser_h),
        );
        let properties_docked = Rect::from_min_size(
            Pos2::new(right - props_w, content_top),
            Vec2::new(props_w, props_h),
        );

        let mid_left = browser_docked.right() + gap;
        let mid_right = (properties_docked.left() - gap).max(mid_left);
        let mid_w = (mid_right - mid_left).max(0.0);

        let rest_docked = rest_size.map(|(rw, rh)| {
            let w = rw.clamp(640.0, mid_w.max(640.0)).min(mid_w.max(320.0));
            let h = rh.clamp(metrics::CARD_MIN_HEIGHT, max_side_h);
            let x = mid_left + ((mid_w - w) * 0.5).max(0.0);
            let y = content_top;
            Rect::from_min_size(Pos2::new(x, y), Vec2::new(w, h))
        });

        // Playback sits below the rest panel when both are open; otherwise bottom of mid strip.
        // Playback: fixed — centred in the window, PLAYBACK_ABOVE_STATUS above
        // the status bar, at most PLAYBACK_MAX_W wide (not draggable).
        let playback_docked = playback_height.map(|h| {
            let h = h.clamp(60.0, max_side_h.min(240.0));
            let pb_bottom = status.top() - PLAYBACK_ABOVE_STATUS;
            let w = (available.width() - 2.0 * gap).min(PLAYBACK_MAX_W);
            let x = available.center().x - w * 0.5;
            Rect::from_min_max(Pos2::new(x, pb_bottom - h), Pos2::new(x + w, pb_bottom))
        });

        Self {
            title_bar,
            top_chrome: place_card(top_docked, offsets.top_chrome, drag_bounds),
            browser: place_card(browser_docked, offsets.browser, drag_bounds),
            properties: place_card(properties_docked, offsets.properties, drag_bounds),
            playback: playback_docked,
            rest: rest_docked.map(|r| place_card(r, offsets.rest, drag_bounds)),
            status,
            drag_bounds,
            side_max_height: max_side_h,
        }
    }

    /// Rects that block viewport input when the pointer is over them.
    /// The cards that take the pointer: [`Self::chrome_rects`] without the
    /// properties card when it is not drawn (its empty place on the right
    /// had kept clicks and drags from the viewport).
    pub fn input_rects(&self, properties_shown: bool) -> Vec<Rect> {
        let mut v = self.chrome_rects();
        if !properties_shown {
            v.retain(|r| *r != self.properties);
        }
        v
    }

    pub fn chrome_rects(&self) -> Vec<Rect> {
        let mut v = vec![
            self.title_bar,
            self.top_chrome,
            self.browser,
            self.properties,
            self.status,
        ];
        if let Some(pb) = self.playback {
            v.push(pb);
        }
        if let Some(rest) = self.rest {
            v.push(rest);
        }
        v
    }
}

fn clamp_card_height(preferred: f32, max_h: f32) -> f32 {
    let max_h = max_h.max(metrics::CARD_MIN_HEIGHT);
    if preferred < metrics::CARD_MIN_HEIGHT {
        // Unset (0): fill the available slot down to the bottom margin.
        max_h
    } else {
        preferred.clamp(metrics::CARD_MIN_HEIGHT, max_h)
    }
}

/// True if `pos` lies over any chrome card.
pub fn covered(rects: &[Rect], pos: Pos2) -> bool {
    rects.iter().any(|r| r.contains(pos))
}

/// Translate `docked` by `offset`, then keep the card fully inside `bounds`.
pub fn place_card(docked: Rect, offset: Vec2, bounds: Rect) -> Rect {
    let size = docked.size();
    if size.x <= 0.0 || size.y <= 0.0 || !bounds.is_positive() {
        return docked.translate(offset);
    }
    let max_x = (bounds.right() - size.x).max(bounds.left());
    let max_y = (bounds.bottom() - size.y).max(bounds.top());
    let min = Pos2::new(
        (docked.min.x + offset.x).clamp(bounds.left(), max_x),
        (docked.min.y + offset.y).clamp(bounds.top(), max_y),
    );
    Rect::from_min_size(min, size)
}

/// Drag a title band to move a floating card. Double-click resets the offset.
///
/// `docked` is the un-offset default rect (same size as the card); `offset` is updated in place
/// and re-clamped so the card stays inside `bounds`.
pub fn drag_card(
    ui: &mut Ui,
    band: Rect,
    id_salt: &'static str,
    offset: &mut Vec2,
    docked: Rect,
    bounds: Rect,
) {
    let resp = ui
        .interact(
            band,
            ui.id().with(("card_drag", id_salt)),
            Sense::click_and_drag(),
        )
        .on_hover_cursor(egui::CursorIcon::Grab)
        .on_hover_text(t!("shell.card_drag"));
    if resp.dragged() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
        *offset += resp.drag_delta();
        let placed = place_card(docked, *offset, bounds);
        *offset = placed.min - docked.min;
    }
    if resp.double_clicked() {
        *offset = Vec2::ZERO;
    }
}

/// Fill the concave corners where the app-bar color meets a rounded viewport edge.
pub fn paint_top_corners(painter: &egui::Painter, viewport: Rect, color: Color32) {
    let r = SHELL_GAP
        .max(f32::from(metrics::RADIUS_LG))
        .min(viewport.width() / 2.0)
        .min(viewport.height() / 2.0);
    if !(r.is_finite() && r > 0.5) {
        return;
    }
    const STEPS: usize = 24;
    for left in [true, false] {
        let (corner, centre, dir) = if left {
            (
                viewport.left_top(),
                Pos2::new(viewport.left() + r, viewport.top() + r),
                -1.0_f32,
            )
        } else {
            (
                viewport.right_top(),
                Pos2::new(viewport.right() - r, viewport.top() + r),
                1.0_f32,
            )
        };
        let mut mesh = egui::Mesh::default();
        mesh.colored_vertex(corner, color);
        for i in 0..=STEPS {
            let a = std::f32::consts::FRAC_PI_2 * i as f32 / STEPS as f32;
            mesh.colored_vertex(
                Pos2::new(centre.x + dir * r * a.sin(), centre.y - r * a.cos()),
                color,
            );
        }
        for i in 0..STEPS as u32 {
            mesh.add_triangle(0, i + 1, i + 2);
        }
        painter.add(egui::Shape::mesh(mesh));
    }
}

/// Opaque chrome fill (ribbon / status).
pub fn chrome_fill() -> Color32 {
    theme::tokens().toolbar
}

/// Opaque panel fill for floating browser/properties.
pub fn float_panel_fill() -> Color32 {
    theme::tokens().panel
}

/// Card frame for floating side panels.
/// Inner content size of a `floating_card_frame` whose outer rect is `outer`
/// (frame margin and stroke subtracted).
pub fn card_inner_size(outer: Vec2) -> Vec2 {
    let chrome = floating_card_frame(Color32::TRANSPARENT).total_margin().sum();
    (outer - chrome).max(Vec2::ZERO)
}

pub fn floating_card_frame(fill: Color32) -> egui::Frame {
    let t = theme::tokens();
    egui::Frame::NONE
        .fill(fill)
        .stroke(egui::Stroke::new(1.0_f32, t.border))
        .corner_radius(egui::CornerRadius::same(metrics::RADIUS_LG))
        .inner_margin(egui::Margin::symmetric(8, 6))
}

/// Frame for the ribbon card (the app bar is the window title bar).
pub fn top_chrome_frame() -> egui::Frame {
    let t = theme::tokens();
    egui::Frame::NONE
        .fill(chrome_fill())
        .stroke(egui::Stroke::new(1.0_f32, t.border))
        .corner_radius(egui::CornerRadius::same(metrics::RADIUS_LG))
        .inner_margin(egui::Margin::ZERO)
}

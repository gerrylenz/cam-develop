//! Hand-painted chrome widgets (app-bar buttons, ribbon pills/tiles) in the „Werkstatt“ theme.

use crate::ui::theme::{self, metrics};
use eframe::egui::{
    self, Align2, Color32, CornerRadius, FontId, Pos2, Rect, Sense, Stroke, StrokeKind, Ui, Vec2,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IconKind {
    Folder,
    Save,
    Open,
    Help,
    Iso,
    Zoom,
    Grid,
    Shaded,
    Path,
    Scan,
    Feature,
    Trash,
    Wcs,
    Stock,
    Tool,
    Machine,
    Export,
    About,
    Quit,
    Undo,
    Redo,
    Tess,
    View,
    Play,
    /// M54 — machining strategy tiles (Planen → Strategien).
    StratFace,
    StratPocket,
    StratAdaptive,
    StratContour,
    StratSlot,
    StratDrill,
    Strat3D,
}

/// M56 — strategy icon of an operation kind (ribbon tiles, browser, dialog).
pub fn strategy_icon(kind: crate::cam::OperationKind) -> IconKind {
    use crate::cam::OperationKind as K;
    match kind {
        K::FaceMilling => IconKind::StratFace,
        K::StockClearing => IconKind::Stock,
        K::PocketMilling => IconKind::StratPocket,
        K::AdaptiveClearing => IconKind::StratAdaptive,
        K::ContourMilling => IconKind::StratContour,
        K::SlotMilling => IconKind::StratSlot,
        K::Drilling => IconKind::StratDrill,
        K::ThreeDFinishing => IconKind::Strat3D,
        K::Chamfering => IconKind::StratContour,
        K::ThreadMilling => IconKind::StratDrill,
        K::Engraving | K::VCarving | K::WrappedVCarving | K::WrappedEngraving => IconKind::StratSlot,
        K::Reaming | K::CenterDrilling => IconKind::StratDrill,
        K::Tapping => IconKind::StratDrill,
        K::ThreeDRoughing => IconKind::Strat3D,
        K::StepMilling => IconKind::Strat3D,
        K::SideFacing => IconKind::StratFace,
        K::Wrapping | K::MantleClearing | K::TubeEnd => IconKind::StratSlot,
        K::ProfileTurning | K::RotaryMesh => IconKind::Strat3D,
        K::PlasmaCutting => IconKind::StratContour,
    }
}

/// Vertical hairline between ribbon panels.
pub fn panel_separator(ui: &Ui, rect: Rect) {
    let t = theme::tokens();
    let x = rect.center().x;
    ui.painter().line_segment(
        [
            Pos2::new(x, rect.top() + 8.0),
            Pos2::new(x, rect.bottom() - metrics::SECTION_FOOTER - 4.0),
        ],
        Stroke::new(1.0_f32, t.panel_rule()),
    );
}

/// Short vertical separator on the app bar.
pub fn app_bar_separator(ui: &Ui, bar: Rect, x: f32) {
    let t = theme::tokens();
    let y = bar.center().y;
    ui.painter().line_segment(
        [Pos2::new(x, y - 10.0), Pos2::new(x, y + 10.0)],
        Stroke::new(1.0_f32, t.separator_line()),
    );
}

/// Icon button well on the app bar (32×32). Returns true if clicked.
pub fn app_bar_icon(ui: &mut Ui, center: Pos2, icon: IconKind, tip: &str, enabled: bool) -> bool {
    app_bar_icon_id(ui, tip, center, icon, tip, enabled)
}

/// [`app_bar_icon`] with its own `id`, for a tooltip that changes.
pub fn app_bar_icon_id(ui: &mut Ui, id: &str, center: Pos2, icon: IconKind, tip: &str, enabled: bool) -> bool {
    let t = theme::tokens();
    let br = Rect::from_center_size(center, Vec2::splat(32.0));
    let sense = if enabled {
        Sense::click()
    } else {
        Sense::hover()
    };
    let resp = ui.interact(br, ui.id().with(("ab", id)), sense);
    if enabled && (resp.hovered() || resp.has_focus()) {
        ui.painter().rect_filled(
            br.shrink(3.0),
            CornerRadius::same(metrics::RADIUS_SM),
            t.app_bar_hover_button,
        );
    }
    let alpha = if enabled { 1.0 } else { 0.35 };
    paint_icon(
        ui.painter(),
        Rect::from_center_size(br.center(), Vec2::splat(18.0)),
        icon,
        t.app_bar_text.gamma_multiply(alpha),
    );
    resp.on_hover_text(tip).clicked() && enabled
}

/// Text pill on the app bar (e.g. "Projekt"). `menu` adds a drawn chevron.
pub fn app_bar_text_button(
    ui: &mut Ui,
    left: f32,
    bar: Rect,
    label: &str,
    menu: bool,
) -> (bool, Rect) {
    let t = theme::tokens();
    let galley = ui.painter().layout_no_wrap(
        label.to_string(),
        FontId::proportional(metrics::FONT_BUTTON),
        t.app_bar_text,
    );
    let extra = if menu { 12.0 } else { 0.0 };
    let br = Rect::from_min_size(
        Pos2::new(left, bar.center().y - 13.0),
        Vec2::new(galley.size().x + 16.0 + extra, 26.0),
    );
    if menu {
        paint_chevron_down(
            ui.painter(),
            Pos2::new(br.right() - 10.0, br.center().y),
            7.0,
            t.text_dim,
        );
    }
    let resp = ui.interact(br, ui.id().with(("abtxt", label)), Sense::click());
    if resp.hovered() || resp.has_focus() {
        ui.painter()
            .rect_filled(br, CornerRadius::same(metrics::RADIUS_SM), t.app_bar_hover);
    }
    ui.painter().galley(
        Pos2::new(br.left() + 8.0, br.center().y - galley.size().y * 0.5),
        galley,
        t.app_bar_text,
    );
    (resp.clicked(), br)
}

/// Ribbon tab pill. Active = accent_soft + accent ink.
pub fn ribbon_tab_pill(ui: &mut Ui, rect: Rect, label: &str, active: bool) -> bool {
    // „Werkstatt“: no filled pill — the active tab gets an amber underline bar.
    let t = theme::tokens();
    let resp = ui.interact(rect, ui.id().with(("rtab", label)), Sense::click());
    if resp.hovered() && !active {
        ui.painter()
            .rect_filled(rect, CornerRadius::same(metrics::RADIUS_SM), t.hover);
    }
    let ink = if active { t.accent_ink } else { t.text_dim };
    ui.painter().text(
        rect.center(),
        Align2::CENTER_CENTER,
        label,
        FontId::proportional(metrics::FONT_BUTTON),
        ink,
    );
    if active {
        let bar = Rect::from_min_max(
            Pos2::new(rect.left() + 6.0, rect.bottom() - 2.5),
            Pos2::new(rect.right() - 6.0, rect.bottom() + 0.5),
        );
        ui.painter()
            .rect_filled(bar, CornerRadius::same(1), t.accent);
    }
    resp.clicked()
}

/// One ribbon command tile (icon above, caption below) with tooltip
/// (command label + key / refusal reason). `movable`: it can be dragged,
/// also while the command is not available; `lifted`: it is just being
/// dragged. The click counts only when `enabled`.
pub fn ribbon_tile_tip(
    ui: &mut Ui,
    rect: Rect,
    icon: IconKind,
    svg: Option<&'static str>,
    label: &str,
    enabled: bool,
    tip: &str,
    (movable, lifted): (bool, bool),
) -> egui::Response {
    let t = theme::tokens();
    let sense = if movable {
        Sense::click_and_drag()
    } else if enabled {
        Sense::click()
    } else {
        Sense::hover()
    };
    let resp = ui.interact(rect, ui.id().with(("rtile", label)), sense);
    let fill = if !enabled || lifted {
        Color32::TRANSPARENT
    } else if resp.is_pointer_button_down_on() {
        t.accent_soft
    } else if resp.hovered() || resp.has_focus() {
        t.hover
    } else {
        Color32::TRANSPARENT
    };
    if fill != Color32::TRANSPARENT {
        let stroke = if resp.is_pointer_button_down_on() {
            Stroke::new(1.0_f32, t.accent)
        } else {
            Stroke::NONE
        };
        ui.painter().rect(
            rect,
            CornerRadius::same(metrics::RADIUS_SM),
            fill,
            stroke,
            StrokeKind::Inside,
        );
    }
    paint_ribbon_tile(ui.painter(), rect, icon, svg, label, if enabled && !lifted { 1.0 } else { 0.35 });
    resp.on_hover_text(tip)
}

/// Icon and caption of a ribbon tile.
fn paint_ribbon_tile(painter: &egui::Painter, rect: Rect, icon: IconKind, svg: Option<&'static str>, label: &str, alpha: f32) {
    let t = theme::tokens();
    let icon_c = Pos2::new(rect.center().x, rect.top() + 16.0);
    let drawn = svg.is_some_and(|name| {
        crate::ui::svg_icons::paint(
            painter,
            Rect::from_center_size(icon_c, Vec2::splat(metrics::ICON_SVG)),
            name,
            alpha,
        )
    });
    if !drawn {
        paint_icon(
            painter,
            Rect::from_center_size(icon_c, Vec2::splat(metrics::ICON)),
            icon,
            t.text.gamma_multiply(alpha),
        );
    }
    painter.text(
        Pos2::new(rect.center().x, rect.top() + 40.0),
        Align2::CENTER_TOP,
        label,
        FontId::proportional(metrics::FONT_CAPTION),
        t.text_dim.gamma_multiply(alpha),
    );
}

/// What happened in a ribbon section this frame.
pub struct SectionHit {
    /// The clicked tile.
    pub clicked: Option<usize>,
    /// Title of the section; with a menu its click opens it.
    pub footer: egui::Response,
    /// A tile was dropped: its index and the gap it goes to (0 = before the
    /// first tile, number of tiles = behind the last).
    pub moved: Option<(usize, usize)>,
}

/// Height of a window / dialog button with icon above its caption.
pub const ICON_BUTTON_H: f32 = 46.0;
/// Icon size inside it.
const ICON_BUTTON_ICON: f32 = 22.0;

/// Window / dialog button: icon (`svg`, a ribbon icon name) above its
/// caption, framed like a button so it stands out; greyed and inert when
/// not `enabled`. Hover text and clicks as with `ui.button`.
pub fn icon_button(ui: &mut Ui, svg: &'static str, label: &str) -> egui::Response {
    icon_button_enabled(ui, true, svg, label)
}

/// [`icon_button`] that can be disabled.
pub fn icon_button_enabled(ui: &mut Ui, enabled: bool, svg: &'static str, label: &str) -> egui::Response {
    let t = theme::tokens();
    let font = FontId::proportional(metrics::FONT_CAPTION);
    let text_w = ui.painter().layout_no_wrap(label.to_string(), font.clone(), t.text).size().x;
    let size = Vec2::new((text_w + 14.0).max(56.0), ICON_BUTTON_H);
    let sense = if enabled { Sense::click() } else { Sense::hover() };
    let (rect, resp) = ui.allocate_exact_size(size, sense);
    if ui.is_rect_visible(rect) {
        let v = if enabled { ui.style().interact(&resp) } else { &ui.style().visuals.widgets.noninteractive };
        ui.painter().rect(
            rect,
            CornerRadius::same(metrics::RADIUS_SM),
            if enabled { v.weak_bg_fill } else { Color32::TRANSPARENT },
            v.bg_stroke,
            StrokeKind::Inside,
        );
        let alpha = if enabled { 1.0 } else { 0.35 };
        let icon_c = Pos2::new(rect.center().x, rect.top() + 4.0 + ICON_BUTTON_ICON * 0.5);
        crate::ui::svg_icons::paint(
            ui.painter(),
            Rect::from_center_size(icon_c, Vec2::splat(ICON_BUTTON_ICON)),
            svg,
            alpha,
        );
        ui.painter().text(
            Pos2::new(rect.center().x, rect.bottom() - 4.0),
            Align2::CENTER_BOTTOM,
            label,
            font,
            t.text.gamma_multiply(alpha),
        );
    }
    resp
}

/// Small square button with an icon only (compact bars); the meaning goes
/// into the tooltip.
pub fn icon_only_button(ui: &mut Ui, enabled: bool, svg: &'static str, tip: &str) -> egui::Response {
    let size = Vec2::new(28.0, 24.0);
    let sense = if enabled { Sense::click() } else { Sense::hover() };
    let (rect, resp) = ui.allocate_exact_size(size, sense);
    if ui.is_rect_visible(rect) {
        let v = if enabled { ui.style().interact(&resp) } else { &ui.style().visuals.widgets.noninteractive };
        ui.painter().rect(
            rect,
            CornerRadius::same(metrics::RADIUS_SM),
            if enabled { v.weak_bg_fill } else { Color32::TRANSPARENT },
            v.bg_stroke,
            StrokeKind::Inside,
        );
        crate::ui::svg_icons::paint(
            ui.painter(),
            Rect::from_center_size(rect.center(), Vec2::splat(18.0)),
            svg,
            if enabled { 1.0 } else { 0.35 },
        );
    }
    resp.on_hover_text(tip)
}

/// Section footer label under a ribbon group.
pub fn section_footer(ui: &mut Ui, rect: Rect, label: &str) -> egui::Response {
    let t = theme::tokens();
    let resp = ui.interact(rect, ui.id().with(("rsec", label)), Sense::click());
    if resp.hovered() {
        ui.painter()
            .rect_filled(rect, CornerRadius::same(2), t.hover);
    }
    // No chevron: the footer does not open a list (the glyph was also missing
    // from the UI font and rendered as a box).
    ui.painter().text(
        rect.center(),
        Align2::CENTER_CENTER,
        label,
        FontId::proportional(metrics::FONT_CAPTION),
        t.text_dim,
    );
    resp
}

/// Small down-pointing triangle (drawn, not a font glyph).
pub fn paint_chevron_down(painter: &egui::Painter, center: Pos2, size: f32, color: Color32) {
    let h = size * 0.5;
    painter.add(egui::Shape::convex_polygon(
        vec![
            Pos2::new(center.x - h, center.y - h * 0.5),
            Pos2::new(center.x + h, center.y - h * 0.5),
            Pos2::new(center.x, center.y + h * 0.6),
        ],
        color,
        Stroke::NONE,
    ));
}

/// M51 — ribbon section with a single drop-down tile (same size as a command
/// tile): icon, label and a drawn chevron. Returns (clicked, tile rect) so the
/// caller can anchor its list below the tile.
pub fn ribbon_dropdown_section(
    ui: &mut Ui,
    group_rect: Rect,
    x: &mut f32,
    title: &str,
    icon: IconKind,
    svg: Option<&'static str>,
    label: &str,
    tip: &str,
) -> (bool, Rect) {
    let width = metrics::TILE_W + 8.0;
    let section = Rect::from_min_size(
        Pos2::new(*x, group_rect.top()),
        Vec2::new(width, group_rect.height()),
    );
    let tile_row = Rect::from_min_max(
        section.left_top() + Vec2::new(4.0, 2.0),
        Pos2::new(section.right() - 4.0, section.bottom() - metrics::SECTION_FOOTER),
    );
    let tr = Rect::from_min_size(
        Pos2::new(
            tile_row.left(),
            tile_row.top() + (tile_row.height() - metrics::TILE_H) * 0.5,
        ),
        Vec2::new(metrics::TILE_W, metrics::TILE_H),
    );
    let t = theme::tokens();
    let resp = ui.interact(tr, ui.id().with(("rdrop", title)), Sense::click());
    let fill = if resp.is_pointer_button_down_on() {
        t.accent_soft
    } else if resp.hovered() || resp.has_focus() {
        t.hover
    } else {
        Color32::TRANSPARENT
    };
    // Box outline so the tile reads as a selection box, not a plain button.
    ui.painter().rect(
        tr,
        CornerRadius::same(metrics::RADIUS_SM),
        fill,
        Stroke::new(1.0_f32, t.border),
        StrokeKind::Inside,
    );
    let icon_c = Pos2::new(tr.center().x, tr.top() + 16.0);
    let drawn = svg.is_some_and(|name| {
        crate::ui::svg_icons::paint(
            ui.painter(),
            Rect::from_center_size(icon_c, Vec2::splat(metrics::ICON_SVG)),
            name,
            1.0,
        )
    });
    if !drawn {
        paint_icon(ui.painter(), Rect::from_center_size(icon_c, Vec2::splat(metrics::ICON)), icon, t.text);
    }
    let text = ui.painter().text(
        Pos2::new(tr.center().x - 5.0, tr.top() + 40.0),
        Align2::CENTER_TOP,
        label,
        FontId::proportional(metrics::FONT_CAPTION),
        t.text_dim,
    );
    paint_chevron_down(
        ui.painter(),
        Pos2::new(text.right() + 7.0, text.center().y),
        7.0,
        t.text_dim,
    );
    let clicked = resp.on_hover_text(tip).clicked();
    let foot = Rect::from_min_size(
        Pos2::new(section.left() + 2.0, section.bottom() - metrics::SECTION_FOOTER),
        Vec2::new(section.width() - 4.0, metrics::SECTION_FOOTER - 2.0),
    );
    let _ = section_footer(ui, foot, title);
    *x = section.right() + 6.0;
    let sep = Rect::from_min_size(Pos2::new(*x, group_rect.top()), Vec2::new(1.0, group_rect.height()));
    panel_separator(ui, sep);
    *x += 6.0;
    (clicked, tr)
}

/// A ribbon section: tiles with icon, label, enabled flag and tooltip; with
/// `menu` its footer (title with a chevron) opens the group's menu. A tile
/// is dragged to another place in its section (Esc: stays where it was).
pub fn ribbon_section_tips(
    ui: &mut Ui,
    group_rect: Rect,
    x: &mut f32,
    title: &str,
    tiles: &[(IconKind, Option<&'static str>, &str, bool, &str)],
    menu: bool,
) -> SectionHit {
    let n = tiles.len().max(1) as f32;
    // Wide enough for the title and its chevron, also with few tiles.
    let title_w = ui
        .painter()
        .layout_no_wrap(title.to_string(), FontId::proportional(metrics::FONT_CAPTION), Color32::WHITE)
        .size()
        .x
        + 26.0;
    let width = ((metrics::TILE_W + metrics::TILE_GAP) * n - metrics::TILE_GAP + 8.0).max(title_w);
    let section = Rect::from_min_size(
        Pos2::new(*x, group_rect.top()),
        Vec2::new(width, group_rect.height()),
    );
    let tile_row = Rect::from_min_max(
        section.left_top() + Vec2::new(4.0, 2.0),
        Pos2::new(
            section.right() - 4.0,
            section.bottom() - metrics::SECTION_FOOTER,
        ),
    );
    let mut clicked = None;
    let mut moved = None;
    let pitch = metrics::TILE_W + metrics::TILE_GAP;
    let tile_rect = |i: usize| {
        Rect::from_min_size(
            Pos2::new(
                tile_row.left() + i as f32 * pitch,
                tile_row.top() + (tile_row.height() - metrics::TILE_H) * 0.5,
            ),
            Vec2::new(metrics::TILE_W, metrics::TILE_H),
        )
    };
    let movable = tiles.len() > 1;
    // The tile being dragged and where in it the pointer took hold.
    let drag_key = ui.id().with(("rsec_drag", title));
    let mut drag = ui.ctx().memory(|m| m.data.get_temp::<(usize, f32)>(drag_key)).filter(|d| d.0 < tiles.len());
    for (i, (icon, svg, label, enabled, tip)) in tiles.iter().enumerate() {
        let tr = tile_rect(i);
        let lifted = drag.is_some_and(|d| d.0 == i);
        let resp = ribbon_tile_tip(ui, tr, *icon, *svg, label, *enabled, tip, (movable, lifted));
        if resp.clicked() && *enabled {
            clicked = Some(i);
        }
        if movable && resp.drag_started_by(egui::PointerButton::Primary) {
            let hold = ui.input(|inp| inp.pointer.press_origin()).map_or(0.5 * metrics::TILE_W, |p| p.x - tr.left());
            drag = Some((i, hold));
        }
    }
    if let Some((from, hold)) = drag {
        let (pointer, down, esc) =
            ui.input(|inp| (inp.pointer.latest_pos(), inp.pointer.primary_down(), inp.key_pressed(egui::Key::Escape)));
        // The tile follows the pointer sideways, within its section.
        let home = tile_rect(from);
        let last = tile_rect(tiles.len() - 1).left();
        let left = pointer.map_or(home.left(), |p| (p.x - hold).clamp(tile_row.left(), last));
        // It takes the place it covers most.
        let to = (((left - tile_row.left()) / pitch).round() as usize).min(tiles.len() - 1);
        let gap = if to >= from { to + 1 } else { to };
        let stays = to == from;
        if !esc && down {
            let t = theme::tokens();
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if !stays {
                let line = tile_row.left() + gap as f32 * pitch - 0.5 * metrics::TILE_GAP;
                ui.painter().line_segment(
                    [Pos2::new(line, home.top() + 2.0), Pos2::new(line, home.bottom() - 2.0)],
                    Stroke::new(2.0_f32, t.accent),
                );
            }
            let painter = ui
                .ctx()
                .layer_painter(egui::LayerId::new(egui::Order::Tooltip, drag_key))
                .with_clip_rect(ui.clip_rect());
            let r = Rect::from_min_size(Pos2::new(left, home.top()), home.size());
            painter.rect(r, CornerRadius::same(metrics::RADIUS_SM), t.hover, Stroke::new(1.0_f32, t.accent), StrokeKind::Inside);
            let (icon, svg, label, ..) = &tiles[from];
            paint_ribbon_tile(&painter, r, *icon, *svg, label, 1.0);
        } else {
            if !esc && !stays {
                moved = Some((from, gap));
            }
            drag = None;
        }
    }
    ui.ctx().memory_mut(|m| match drag {
        Some(d) => {
            m.data.insert_temp(drag_key, d);
        }
        None => m.data.remove::<(usize, f32)>(drag_key),
    });
    let foot = Rect::from_min_size(
        Pos2::new(
            section.left() + 2.0,
            section.bottom() - metrics::SECTION_FOOTER,
        ),
        Vec2::new(section.width() - 4.0, metrics::SECTION_FOOTER - 2.0),
    );
    let footer = if menu { section_footer_menu(ui, foot, title) } else { section_footer(ui, foot, title) };
    *x = section.right() + 6.0;
    // Panel separator after section
    let sep = Rect::from_min_size(
        Pos2::new(*x, group_rect.top()),
        Vec2::new(1.0, group_rect.height()),
    );
    panel_separator(ui, sep);
    *x += 6.0;
    SectionHit { clicked, footer, moved }
}

/// Section footer that opens the group's menu: the title and a drawn
/// chevron after it.
pub fn section_footer_menu(ui: &mut Ui, rect: Rect, label: &str) -> egui::Response {
    let t = theme::tokens();
    let resp = ui.interact(rect, ui.id().with(("rsec_menu", label)), Sense::click());
    if resp.hovered() {
        ui.painter().rect_filled(rect, CornerRadius::same(2), t.hover);
    }
    let galley = ui.painter().layout_no_wrap(label.to_string(), FontId::proportional(metrics::FONT_CAPTION), t.text_dim);
    let w = galley.size().x + 12.0;
    let left = rect.center().x - w * 0.5;
    ui.painter().galley(Pos2::new(left, rect.center().y - galley.size().y * 0.5), galley, t.text_dim);
    paint_chevron_down(ui.painter(), Pos2::new(left + w - 4.0, rect.center().y + 1.0), 7.0, t.text_dim);
    resp
}

pub fn paint_icon(painter: &egui::Painter, rect: Rect, kind: IconKind, color: Color32) {
    let stroke = Stroke::new(1.4_f32, color);
    let c = rect.center();
    let r = rect.width() * 0.42;
    match kind {
        IconKind::Folder => {
            let top = Rect::from_min_max(
                Pos2::new(c.x - r, c.y - r * 0.35),
                Pos2::new(c.x - r * 0.15, c.y - r * 0.05),
            );
            painter.rect_stroke(top, CornerRadius::same(1), stroke, StrokeKind::Outside);
            painter.rect_stroke(
                Rect::from_center_size(Pos2::new(c.x, c.y + r * 0.15), Vec2::new(r * 1.7, r * 1.1)),
                CornerRadius::same(2),
                stroke,
                StrokeKind::Outside,
            );
        }
        IconKind::Undo | IconKind::Redo => {
            // An arrow back (forward: mirrored) bending round below.
            let m = if kind == IconKind::Undo { 1.0 } else { -1.0 };
            let p = |x: f32, y: f32| Pos2::new(c.x + m * x * r, c.y + y * r);
            let mut line = vec![p(-0.85, -0.35), p(0.3, -0.35)];
            line.extend((1..=10).map(|i| {
                let a = -std::f32::consts::FRAC_PI_2 + std::f32::consts::PI * i as f32 / 10.0;
                p(0.3 + 0.55 * a.cos(), 0.2 + 0.55 * a.sin())
            }));
            line.push(p(-0.35, 0.75));
            painter.add(egui::Shape::line(line, stroke));
            painter.add(egui::Shape::line(vec![p(-0.4, -0.8), p(-0.85, -0.35), p(-0.4, 0.1)], stroke));
        }
        IconKind::Save => {
            // Floppy disk: case with the top right corner cut off, the
            // metal shutter at the top (with its slot), the label below.
            let p = |x: f32, y: f32| Pos2::new(c.x + x * r, c.y + y * r);
            painter.add(egui::Shape::closed_line(
                vec![p(-0.85, -0.85), p(0.55, -0.85), p(0.85, -0.55), p(0.85, 0.85), p(-0.85, 0.85)],
                stroke,
            ));
            painter.add(egui::Shape::closed_line(
                vec![p(-0.45, -0.85), p(0.4, -0.85), p(0.4, -0.3), p(-0.45, -0.3)],
                stroke,
            ));
            painter.line_segment([p(0.15, -0.72), p(0.15, -0.43)], stroke);
            painter.rect_stroke(
                Rect::from_min_max(p(-0.55, 0.12), p(0.55, 0.85)),
                CornerRadius::same(1),
                stroke,
                StrokeKind::Inside,
            );
        }
        IconKind::Open => {
            // Open folder: back panel with tab, front flap tilted open (one outline each).
            let p = |x: f32, y: f32| Pos2::new(c.x + x * r, c.y + y * r);
            painter.add(egui::Shape::line(
                vec![
                    p(-0.95, 0.72),
                    p(-0.95, -0.68),
                    p(-0.38, -0.68),
                    p(-0.2, -0.48),
                    p(0.72, -0.48),
                    p(0.72, -0.12),
                ],
                stroke,
            ));
            painter.add(egui::Shape::closed_line(
                vec![p(-0.95, 0.72), p(-0.6, -0.12), p(1.0, -0.12), p(0.65, 0.72)],
                stroke,
            ));
        }
        IconKind::Help => {
            painter.circle_stroke(c, r, stroke);
            painter.text(
                c + Vec2::new(0.0, -1.0),
                Align2::CENTER_CENTER,
                "?",
                FontId::proportional(r * 1.4),
                color,
            );
        }
        IconKind::Iso | IconKind::View => {
            let a = Pos2::new(c.x, c.y - r);
            let b = Pos2::new(c.x + r * 0.9, c.y + r * 0.2);
            let d = Pos2::new(c.x - r * 0.9, c.y + r * 0.2);
            painter.line_segment([a, b], stroke);
            painter.line_segment([b, d], stroke);
            painter.line_segment([d, a], stroke);
            painter.line_segment([c, Pos2::new(c.x, c.y + r * 0.85)], stroke);
        }
        IconKind::Zoom => {
            painter.circle_stroke(Pos2::new(c.x - r * 0.15, c.y - r * 0.1), r * 0.7, stroke);
            painter.line_segment(
                [
                    Pos2::new(c.x + r * 0.35, c.y + r * 0.35),
                    Pos2::new(c.x + r * 0.95, c.y + r * 0.95),
                ],
                stroke,
            );
        }
        IconKind::Grid => {
            for i in 0..3 {
                let o = (i as f32 - 1.0) * r * 0.7;
                painter.line_segment(
                    [Pos2::new(c.x - r, c.y + o), Pos2::new(c.x + r, c.y + o)],
                    stroke,
                );
                painter.line_segment(
                    [Pos2::new(c.x + o, c.y - r), Pos2::new(c.x + o, c.y + r)],
                    stroke,
                );
            }
        }
        IconKind::Shaded | IconKind::Tess => {
            painter.rect_filled(
                Rect::from_center_size(c, Vec2::splat(r * 1.4)),
                CornerRadius::same(2),
                color.gamma_multiply(0.35),
            );
            painter.rect_stroke(
                Rect::from_center_size(c, Vec2::splat(r * 1.4)),
                CornerRadius::same(2),
                stroke,
                StrokeKind::Outside,
            );
        }
        IconKind::Path | IconKind::Play => {
            painter.line_segment(
                [
                    Pos2::new(c.x - r, c.y + r * 0.4),
                    Pos2::new(c.x - r * 0.2, c.y - r * 0.5),
                ],
                stroke,
            );
            painter.line_segment(
                [
                    Pos2::new(c.x - r * 0.2, c.y - r * 0.5),
                    Pos2::new(c.x + r * 0.3, c.y + r * 0.2),
                ],
                stroke,
            );
            painter.line_segment(
                [
                    Pos2::new(c.x + r * 0.3, c.y + r * 0.2),
                    Pos2::new(c.x + r, c.y - r * 0.35),
                ],
                stroke,
            );
        }
        IconKind::Scan => {
            painter.circle_stroke(c, r * 0.55, stroke);
            painter.circle_stroke(c, r * 0.95, stroke);
        }
        IconKind::Feature => {
            painter.circle_filled(c, r * 0.35, color);
            painter.rect_stroke(
                Rect::from_center_size(c, Vec2::new(r * 1.7, r * 1.2)),
                CornerRadius::same(2),
                stroke,
                StrokeKind::Outside,
            );
        }
        IconKind::Trash => {
            painter.line_segment(
                [
                    Pos2::new(c.x - r * 0.7, c.y - r * 0.55),
                    Pos2::new(c.x + r * 0.7, c.y - r * 0.55),
                ],
                stroke,
            );
            painter.rect_stroke(
                Rect::from_min_max(
                    Pos2::new(c.x - r * 0.55, c.y - r * 0.35),
                    Pos2::new(c.x + r * 0.55, c.y + r * 0.75),
                ),
                CornerRadius::same(1),
                stroke,
                StrokeKind::Outside,
            );
        }
        IconKind::Wcs => {
            painter.line_segment(
                [c, Pos2::new(c.x + r, c.y)],
                Stroke::new(1.6_f32, theme::tokens().axis_x),
            );
            painter.line_segment(
                [c, Pos2::new(c.x, c.y - r)],
                Stroke::new(1.6_f32, theme::tokens().axis_y),
            );
            painter.line_segment(
                [c, Pos2::new(c.x - r * 0.7, c.y + r * 0.5)],
                Stroke::new(1.6_f32, theme::tokens().axis_z),
            );
        }
        IconKind::Stock => {
            painter.rect_stroke(
                Rect::from_center_size(c, Vec2::new(r * 1.6, r * 1.1)),
                CornerRadius::ZERO,
                stroke,
                StrokeKind::Outside,
            );
            painter.line_segment(
                [
                    Pos2::new(c.x - r * 0.8, c.y - r * 0.55),
                    Pos2::new(c.x - r * 0.3, c.y - r),
                ],
                stroke,
            );
            painter.line_segment(
                [
                    Pos2::new(c.x + r * 0.8, c.y - r * 0.55),
                    Pos2::new(c.x + r * 1.1, c.y - r * 0.15),
                ],
                stroke,
            );
        }
        IconKind::Tool => {
            painter.line_segment(
                [Pos2::new(c.x, c.y - r), Pos2::new(c.x, c.y + r * 0.2)],
                stroke,
            );
            painter.line_segment(
                [
                    Pos2::new(c.x - r * 0.45, c.y + r * 0.2),
                    Pos2::new(c.x + r * 0.45, c.y + r * 0.2),
                ],
                stroke,
            );
            painter.line_segment(
                [
                    Pos2::new(c.x - r * 0.35, c.y + r * 0.2),
                    Pos2::new(c.x, c.y + r),
                ],
                stroke,
            );
            painter.line_segment(
                [
                    Pos2::new(c.x + r * 0.35, c.y + r * 0.2),
                    Pos2::new(c.x, c.y + r),
                ],
                stroke,
            );
        }
        IconKind::Machine => {
            painter.rect_stroke(
                Rect::from_min_max(
                    Pos2::new(c.x - r, c.y - r * 0.2),
                    Pos2::new(c.x + r, c.y + r * 0.7),
                ),
                CornerRadius::same(1),
                stroke,
                StrokeKind::Outside,
            );
            painter.line_segment(
                [
                    Pos2::new(c.x - r * 0.6, c.y - r * 0.7),
                    Pos2::new(c.x - r * 0.6, c.y - r * 0.2),
                ],
                stroke,
            );
        }
        IconKind::Export => {
            painter.line_segment(
                [Pos2::new(c.x, c.y + r * 0.6), Pos2::new(c.x, c.y - r * 0.5)],
                stroke,
            );
            painter.line_segment(
                [
                    Pos2::new(c.x - r * 0.45, c.y - r * 0.05),
                    Pos2::new(c.x, c.y - r * 0.55),
                ],
                stroke,
            );
            painter.line_segment(
                [
                    Pos2::new(c.x + r * 0.45, c.y - r * 0.05),
                    Pos2::new(c.x, c.y - r * 0.55),
                ],
                stroke,
            );
            painter.line_segment(
                [
                    Pos2::new(c.x - r * 0.7, c.y + r * 0.7),
                    Pos2::new(c.x + r * 0.7, c.y + r * 0.7),
                ],
                stroke,
            );
        }
        IconKind::About => {
            painter.circle_stroke(c, r, stroke);
            painter.text(
                c + Vec2::new(0.0, -1.0),
                Align2::CENTER_CENTER,
                "i",
                FontId::proportional(r * 1.3),
                color,
            );
        }
        IconKind::Quit => {
            painter.line_segment(
                [
                    Pos2::new(c.x - r * 0.6, c.y - r * 0.6),
                    Pos2::new(c.x + r * 0.6, c.y + r * 0.6),
                ],
                stroke,
            );
            painter.line_segment(
                [
                    Pos2::new(c.x + r * 0.6, c.y - r * 0.6),
                    Pos2::new(c.x - r * 0.6, c.y + r * 0.6),
                ],
                stroke,
            );
        }
        // M54 — strategy icons: plan view of the typical path.
        IconKind::StratFace => {
            // Zig-zag face passes over a plate edge.
            let w = r * 0.9;
            for i in 0..4 {
                let y = c.y - r * 0.6 + i as f32 * r * 0.4;
                painter.line_segment([Pos2::new(c.x - w, y), Pos2::new(c.x + w, y)], stroke);
            }
            for i in 0..3 {
                let y = c.y - r * 0.6 + i as f32 * r * 0.4;
                let x = if i % 2 == 0 { c.x + w } else { c.x - w };
                painter.line_segment([Pos2::new(x, y), Pos2::new(x, y + r * 0.4)], stroke);
            }
            painter.line_segment(
                [Pos2::new(c.x - r, c.y + r * 0.85), Pos2::new(c.x + r, c.y + r * 0.85)],
                Stroke::new(2.0_f32, color),
            );
        }
        IconKind::StratPocket => {
            // Pocket outline with inner offset rings.
            for k in 0..3 {
                let s = 1.0 - k as f32 * 0.32;
                painter.rect_stroke(
                    Rect::from_center_size(c, Vec2::new(r * 1.8 * s, r * 1.3 * s)),
                    CornerRadius::same((3.0 * s) as u8),
                    stroke,
                    StrokeKind::Outside,
                );
            }
        }
        IconKind::StratAdaptive => {
            // Trochoidal loops along a line.
            let n = 4;
            for i in 0..n {
                let cx = c.x - r * 0.75 + i as f32 * r * 0.5;
                painter.circle_stroke(Pos2::new(cx, c.y), r * 0.32, stroke);
            }
            painter.line_segment(
                [Pos2::new(c.x - r, c.y + r * 0.6), Pos2::new(c.x + r, c.y + r * 0.6)],
                stroke,
            );
        }
        IconKind::StratContour => {
            // Part outline (filled) with the tool path around it.
            painter.rect_filled(
                Rect::from_center_size(c, Vec2::new(r * 1.1, r * 0.8)),
                CornerRadius::same(2),
                color.gamma_multiply(0.45),
            );
            painter.rect_stroke(
                Rect::from_center_size(c, Vec2::new(r * 1.7, r * 1.4)),
                CornerRadius::same(5),
                stroke,
                StrokeKind::Outside,
            );
        }
        IconKind::StratSlot => {
            // Stadium-shaped slot with its centre line.
            let h = r * 0.35;
            painter.rect_stroke(
                Rect::from_center_size(c, Vec2::new(r * 1.9, h * 2.0)),
                CornerRadius::same(h as u8),
                stroke,
                StrokeKind::Outside,
            );
            painter.line_segment(
                [Pos2::new(c.x - r * 0.6, c.y), Pos2::new(c.x + r * 0.6, c.y)],
                Stroke::new(1.0_f32, color),
            );
        }
        IconKind::StratDrill => {
            // Drill: shank, flutes, point.
            let w = r * 0.32;
            let top = c.y - r;
            let tip = c.y + r;
            painter.line_segment([Pos2::new(c.x - w, top), Pos2::new(c.x - w, c.y + r * 0.5)], stroke);
            painter.line_segment([Pos2::new(c.x + w, top), Pos2::new(c.x + w, c.y + r * 0.5)], stroke);
            painter.line_segment([Pos2::new(c.x - w, c.y + r * 0.5), Pos2::new(c.x, tip)], stroke);
            painter.line_segment([Pos2::new(c.x + w, c.y + r * 0.5), Pos2::new(c.x, tip)], stroke);
            for i in 0..3 {
                let y = c.y - r * 0.4 + i as f32 * r * 0.35;
                painter.line_segment(
                    [Pos2::new(c.x - w, y), Pos2::new(c.x + w, y - r * 0.25)],
                    Stroke::new(1.0_f32, color),
                );
            }
        }
        IconKind::Strat3D => {
            // Free-form surface with parallel finishing passes.
            for k in 0..3 {
                let off = k as f32 * r * 0.45 - r * 0.45;
                let pts: Vec<Pos2> = (0..=12)
                    .map(|i| {
                        let t = i as f32 / 12.0;
                        let x = c.x - r + t * 2.0 * r;
                        let y = c.y + off - (t * std::f32::consts::PI).sin() * r * 0.45;
                        Pos2::new(x, y)
                    })
                    .collect();
                painter.add(egui::Shape::line(pts, stroke));
            }
        }
    }
}

/// Draw a 26px panel header strip; call inside the panel before content.
/// Returns the header rect (use with [`crate::ui::shell::drag_card`]).
pub fn panel_header(ui: &mut Ui, title: &str, subtitle: Option<&str>) -> Rect {
    let t = theme::tokens();
    let (rect, _) = ui.allocate_exact_size(
        Vec2::new(ui.available_width(), metrics::PANEL_HEADER),
        Sense::hover(),
    );
    ui.painter()
        .rect_filled(rect, CornerRadius::ZERO, t.panel_header);
    ui.painter().text(
        Pos2::new(rect.left() + 6.0, rect.center().y),
        Align2::LEFT_CENTER,
        title,
        FontId::proportional(metrics::FONT_HEADING),
        t.text,
    );
    if let Some(sub) = subtitle {
        ui.painter().text(
            Pos2::new(rect.right() - 6.0, rect.center().y),
            Align2::RIGHT_CENTER,
            sub,
            FontId::proportional(metrics::FONT_CAPTION),
            t.text_dim,
        );
    }
    ui.add_space(4.0);
    rect
}

//! cam-develop „Werkstatt“ theme: own colour tokens and layout metrics (GUI 2.0 / G2).
//!
//! Dark slate base, amber for actions and chosen options, teal for selections
//! in the 3D view and the process bar. Status colours are
//! fixed by meaning: green = released, yellow = limited, red = blocked /
//! collision, grey = unknown. Unknown is never shown green (rule: unknown ≠ clear).

use eframe::egui::{self, Color32, CornerRadius, Stroke, Visuals};

/// Layout metrics of the cam-develop shell.
pub mod metrics {
    /// Window title bar (= app bar, client-side decoration).
    pub const APP_BAR: f32 = 36.0;
    pub const TAB_ROW: f32 = 30.0;
    pub const SECTION_FOOTER: f32 = 20.0;
    /// Ribbon card height (tab row + tile row + footer).
    pub const RIBBON: f32 = 118.0;
    pub const STATUS: f32 = 24.0;
    pub const BROWSER_WIDTH: f32 = 290.0;
    pub const PROPS_WIDTH: f32 = 300.0;
    pub const PANEL_HEADER: f32 = 26.0;
    pub const TAB_INSET: f32 = 4.0;
    pub const TILE_W: f32 = 66.0;
    pub const TILE_H: f32 = 60.0;
    pub const TILE_GAP: f32 = 2.0;
    pub const ICON: f32 = 26.0;
    /// SVG ribbon icons (SolidCraft style): a little larger than the painted glyphs.
    pub const ICON_SVG: f32 = 30.0;
    pub const RADIUS_SM: u8 = 3;
    /// Card corner radius for floating shell panels.
    pub const RADIUS_LG: u8 = 10;
    /// Gap from window edge to floating cards and between cards.
    pub const SHELL_GAP: f32 = 8.0;
    /// Minimum content height for browser / properties cards.
    pub const CARD_MIN_HEIGHT: f32 = 120.0;
    pub const FONT_CAPTION: f32 = 11.0;
    pub const FONT_BODY: f32 = 12.0;
    pub const FONT_BUTTON: f32 = 13.0;
    pub const FONT_HEADING: f32 = 14.0;
}

/// UI-Farbtokens „Werkstatt“.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct ThemeTokens {
    pub app_bar: Color32,
    pub app_bar_text: Color32,
    pub app_bar_separator: Color32,
    pub app_bar_hover: Color32,
    pub app_bar_hover_button: Color32,
    pub app_bar_tab_active: Color32,
    pub toolbar: Color32,
    pub panel: Color32,
    pub panel_header: Color32,
    pub border: Color32,
    pub text: Color32,
    pub text_dim: Color32,
    /// Action colour (amber).
    pub accent: Color32,
    pub accent_soft: Color32,
    pub accent_ink: Color32,
    pub on_accent: Color32,
    pub hover: Color32,
    /// Selection colour (teal) — distinct from the action colour.
    pub select: Color32,
    pub select_soft: Color32,
    /// Status: released / feasible.
    pub ok: Color32,
    /// Status: blocked / collision / error.
    pub error: Color32,
    /// Status: limited (eingeschränkt).
    pub warning: Color32,
    /// Status: unknown / not proven — never green.
    pub unknown: Color32,
    /// Axis colours for WCS glyphs.
    pub axis_x: Color32,
    pub axis_y: Color32,
    pub axis_z: Color32,
    pub viewport: Color32,
}

impl ThemeTokens {
    pub fn werkstatt() -> Self {
        Self {
            app_bar: Color32::from_rgb(0x1a, 0x1d, 0x22),
            app_bar_text: Color32::from_rgb(0xe6, 0xe8, 0xeb),
            app_bar_separator: Color32::from_rgb(0x3d, 0x43, 0x4c),
            app_bar_hover: Color32::from_rgba_unmultiplied(0xe6, 0xe8, 0xeb, 0x16),
            app_bar_hover_button: Color32::from_rgba_unmultiplied(0xe6, 0xe8, 0xeb, 0x26),
            app_bar_tab_active: Color32::from_rgb(0x2c, 0x31, 0x39),
            toolbar: Color32::from_rgb(0x22, 0x26, 0x2c),
            panel: Color32::from_rgb(0x20, 0x24, 0x2a),
            panel_header: Color32::from_rgb(0x2b, 0x30, 0x38),
            border: Color32::from_rgb(0x3f, 0x46, 0x50),
            text: Color32::from_rgb(0xe6, 0xe8, 0xeb),
            text_dim: Color32::from_rgb(0x9a, 0xa3, 0xad),
            accent: Color32::from_rgb(0xe8, 0xa3, 0x3d),
            accent_soft: Color32::from_rgb(0x3d, 0x32, 0x22),
            accent_ink: Color32::from_rgb(0xf0, 0xb6, 0x5a),
            on_accent: Color32::from_rgb(0x1a, 0x1d, 0x22),
            hover: Color32::from_rgb(0x2f, 0x35, 0x40),
            select: Color32::from_rgb(0x2f, 0xb3, 0xa6),
            select_soft: Color32::from_rgb(0x1f, 0x3c, 0x3a),
            ok: Color32::from_rgb(0x6c, 0xc4, 0x8a),
            error: Color32::from_rgb(0xe5, 0x63, 0x6a),
            warning: Color32::from_rgb(0xe6, 0xc2, 0x5a),
            unknown: Color32::from_rgb(0x8a, 0x92, 0x9c),
            axis_x: Color32::from_rgb(0xe0, 0x5a, 0x4f),
            axis_y: Color32::from_rgb(0x5f, 0xb8, 0x5c),
            axis_z: Color32::from_rgb(0x4f, 0x8c, 0xe0),
            viewport: Color32::from_rgb(0x14, 0x17, 0x1b),
        }
    }

    pub fn separator_line(self) -> Color32 {
        Color32::from_rgb(
            ((self.app_bar.r() as u16 * 6 + self.app_bar_separator.r() as u16 * 4) / 10) as u8,
            ((self.app_bar.g() as u16 * 6 + self.app_bar_separator.g() as u16 * 4) / 10) as u8,
            ((self.app_bar.b() as u16 * 6 + self.app_bar_separator.b() as u16 * 4) / 10) as u8,
        )
    }

    pub fn panel_rule(self) -> Color32 {
        Color32::from_rgb(
            ((self.toolbar.r() as u16 + self.border.r() as u16) / 2) as u8,
            ((self.toolbar.g() as u16 + self.border.g() as u16) / 2) as u8,
            ((self.toolbar.b() as u16 + self.border.b() as u16) / 2) as u8,
        )
    }
}

/// System fonts tried (in order) as fallback for symbols the egui default fonts
/// lack (arrows, ▾, ◇ …). Loaded at runtime, not bundled.
const SYMBOL_FALLBACK_FONTS: [&str; 4] = [
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    "/usr/share/fonts/dejavu/DejaVuSans.ttf",
    "/usr/share/fonts/TTF/DejaVuSans.ttf",
    // Windows: Segoe UI Symbol ships with every install.
    "C:/Windows/Fonts/seguisym.ttf",
];

/// The interface font, as the programs of the system have it: Segoe UI on
/// Windows, Noto Sans on Linux (the first one found). Read at runtime, not
/// bundled; without one egui's own font stays.
fn ui_font() -> Option<Vec<u8>> {
    let mut files: Vec<std::path::PathBuf> = Vec::new();
    if cfg!(windows) {
        let windows = std::env::var_os("WINDIR").unwrap_or_else(|| "C:/Windows".into());
        files.push(std::path::Path::new(&windows).join("Fonts/segoeui.ttf"));
    }
    files.extend(
        [
            "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf",
            "/usr/share/fonts/noto/NotoSans-Regular.ttf",
            "/usr/share/fonts/google-noto/NotoSans-Regular.ttf",
            "/usr/share/fonts/google-noto-vf/NotoSans[wght].ttf",
            "/usr/share/fonts/truetype/NotoSans-Regular.ttf",
        ]
        .map(Into::into),
    );
    // egui panics on a file that is no font.
    files.iter().filter_map(|p| std::fs::read(p).ok()).find(|b| ttf_parser::Face::parse(b, 0).is_ok())
}

/// The interface font first, egui's own ones after it (they have the icons),
/// the symbol font last.
fn install_fonts(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::default();
    if let Some(bytes) = ui_font() {
        fonts.font_data.insert("ui".into(), std::sync::Arc::new(egui::FontData::from_owned(bytes)));
        fonts.families.entry(egui::FontFamily::Proportional).or_default().insert(0, "ui".into());
    }
    if let Some(bytes) = SYMBOL_FALLBACK_FONTS.iter().find_map(|p| std::fs::read(p).ok()) {
        fonts.font_data.insert("symbol_fallback".into(), std::sync::Arc::new(egui::FontData::from_owned(bytes)));
        for fam in [egui::FontFamily::Proportional, egui::FontFamily::Monospace] {
            fonts.families.entry(fam).or_default().push("symbol_fallback".into());
        }
    }
    ctx.set_fonts(fonts);
}

/// egui Visuals + Spacing im Compact-Stil setzen.
pub fn apply(ctx: &egui::Context) {
    install_fonts(ctx);
    // egui keeps a style for light and one for dark and follows the system
    // (macOS, Windows): what is set below would not hold on a light one.
    ctx.set_theme(egui::Theme::Dark);
    let t = ThemeTokens::werkstatt();
    let mut visuals = Visuals::dark();
    visuals.override_text_color = Some(t.text);
    visuals.panel_fill = t.panel;
    visuals.window_fill = t.panel;
    visuals.extreme_bg_color = t.app_bar;
    visuals.faint_bg_color = t.panel_header;
    visuals.code_bg_color = t.app_bar;
    visuals.hyperlink_color = t.accent;
    visuals.warn_fg_color = t.warning;
    visuals.error_fg_color = t.error;
    visuals.window_stroke = Stroke::new(1.0_f32, t.border);
    visuals.window_corner_radius = CornerRadius::same(metrics::RADIUS_SM);
    visuals.widgets.noninteractive.bg_fill = t.panel;
    visuals.widgets.noninteractive.weak_bg_fill = t.panel_header;
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, t.text_dim);
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, t.border);
    visuals.widgets.noninteractive.corner_radius = CornerRadius::same(metrics::RADIUS_SM);
    visuals.widgets.inactive.bg_fill = t.panel_header;
    visuals.widgets.inactive.weak_bg_fill = t.app_bar;
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.0_f32, t.text);
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0_f32, t.border);
    visuals.widgets.inactive.corner_radius = CornerRadius::same(metrics::RADIUS_SM);
    visuals.widgets.hovered.bg_fill = t.hover;
    // Hover = the ribbon's accent orange with dark ink (menus, buttons).
    visuals.widgets.hovered.weak_bg_fill = t.accent;
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.0_f32, t.on_accent);
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.0_f32, t.accent);
    visuals.widgets.hovered.corner_radius = CornerRadius::same(metrics::RADIUS_SM);
    visuals.widgets.active.bg_fill = t.accent_soft;
    // Light text on the dark amber: egui also uses this colour for `strong` text.
    visuals.widgets.active.weak_bg_fill = t.accent_soft;
    visuals.widgets.active.fg_stroke = Stroke::new(1.0_f32, t.text);
    visuals.widgets.active.bg_stroke = Stroke::new(1.0_f32, t.accent);
    visuals.widgets.active.corner_radius = CornerRadius::same(metrics::RADIUS_SM);
    visuals.widgets.open.bg_fill = t.accent_soft;
    visuals.widgets.open.fg_stroke = Stroke::new(1.0_f32, t.text);
    visuals.widgets.open.corner_radius = CornerRadius::same(metrics::RADIUS_SM);
    // Chosen options (selectable labels, radio-like choices, text selection)
    // in the orange of the OK button, with its dark text.
    visuals.selection.bg_fill = t.accent;
    visuals.selection.stroke = Stroke::new(1.0_f32, t.on_accent);

    ctx.set_visuals(visuals);

    let mut style = (*ctx.style()).clone();
    style.spacing.item_spacing = egui::vec2(6.0, 4.0);
    style.spacing.button_padding = egui::vec2(8.0, 4.0);
    style.spacing.indent = 14.0;
    style.spacing.window_margin = egui::Margin::same(8);
    style.spacing.menu_margin = egui::Margin::same(4);
    style.interaction.resize_grab_radius_side = 4.0;
    // egui's small text (9 px) is too small to read on the hints, notes and
    // property rows that use it: 11 px, still below the body text (12.5 px).
    if let Some(f) = style.text_styles.get_mut(&egui::TextStyle::Small) {
        f.size = 11.0;
    }
    style.visuals = ctx.style().visuals.clone();
    ctx.set_style(style);
}

pub fn tokens() -> ThemeTokens {
    ThemeTokens::werkstatt()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A light system (macOS, Windows) does not change the colours.
    #[test]
    fn a_light_system_keeps_the_colours() {
        let ctx = egui::Context::default();
        apply(&ctx);
        let input = egui::RawInput { system_theme: Some(egui::Theme::Light), ..Default::default() };
        let _ = ctx.run(input, |ctx| {
            assert_eq!(ctx.style().visuals.override_text_color, Some(ThemeTokens::werkstatt().text));
            assert!(ctx.style().visuals.dark_mode);
        });
    }

    /// G2: none of the earlier (pre-G2) chrome colours remains.
    #[test]
    fn g2_no_legacy_chrome_colour() {
        const LEGACY: [u32; 17] = [
            0x1c1e21, 0xe0e2e5, 0x484d55, 0x303338, 0x25272b, 0xa0a6b0, 0x4aa3d8, 0x293c49,
            0xf5f7fa, 0x83c69b, 0xed7777, 0xdbb879, 0x17191d, 0x2878a9, 0x1d1f23, 0x2b2d31,
            0x3a3d42,
        ];
        let t = ThemeTokens::werkstatt();
        let all = [
            t.app_bar,
            t.app_bar_text,
            t.app_bar_separator,
            t.app_bar_tab_active,
            t.toolbar,
            t.panel,
            t.panel_header,
            t.border,
            t.text,
            t.text_dim,
            t.accent,
            t.accent_soft,
            t.accent_ink,
            t.on_accent,
            t.hover,
            t.select,
            t.select_soft,
            t.ok,
            t.error,
            t.warning,
            t.unknown,
            t.axis_x,
            t.axis_y,
            t.axis_z,
            t.viewport,
        ];
        for c in all {
            let rgb = (c.r() as u32) << 16 | (c.g() as u32) << 8 | c.b() as u32;
            assert!(
                !LEGACY.contains(&rgb),
                "legacy colour #{rgb:06x} still used"
            );
        }
    }

    /// Status colours are distinct and unknown is never green-dominant.
    #[test]
    fn g2_status_colours_by_meaning() {
        let t = ThemeTokens::werkstatt();
        let st = [t.ok, t.warning, t.error, t.unknown];
        for i in 0..st.len() {
            for j in i + 1..st.len() {
                assert_ne!(st[i], st[j]);
            }
        }
        assert!(t.ok.g() > t.ok.r() && t.ok.g() > t.ok.b(), "ok is green");
        assert!(
            t.error.r() > t.error.g() && t.error.r() > t.error.b(),
            "error is red"
        );
        let u = t.unknown;
        assert!(
            (u.g() as i32 - u.r() as i32).abs() < 20 && (u.g() as i32 - u.b() as i32).abs() < 20,
            "unknown is neutral grey, not green"
        );
        assert_ne!(t.accent, t.select, "action and selection colours differ");
    }
}

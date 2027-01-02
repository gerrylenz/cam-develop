use crate::app::commands::{self, CommandCtx, NativeDialogs, UiRequest};
use crate::app::state::{AppState, RibbonTab};
use crate::ui::chrome::{self, IconKind};
use crate::ui::shell;
use crate::ui::theme::{self, metrics};
use eframe::egui::{self, Align2, FontId, Pos2, Rect, Sense, Vec2};
use std::path::PathBuf;

/// Material named beside the part in the title bar: the stock's, under the
/// plasma the active line of the cut chart. None without a part.
/// What the material in the title bar is and where it is chosen.
fn title_material_tip(state: &AppState, material: &str) -> String {
    if state.cam.is_plasma() {
        t!("toolbar.title_material_plasma_tip", m = material).into()
    } else {
        t!("toolbar.title_material_tip", m = material).into()
    }
}

/// Room for the drop-down arrow right of the material in the title bar.
const ARROW_W: f32 = 14.0;

/// A material chosen in the title bar.
#[derive(Debug, Clone, Copy, PartialEq)]
enum TitlePick {
    /// Workpiece material (milling): cutting values follow.
    Stock(crate::cam::tool_library::Material),
    /// Line of the plasma cut chart.
    PlasmaLine(usize),
    /// Window „Eigene Werkstoffe“.
    OwnMaterials,
}

/// The list under the material in the title bar: every workpiece material,
/// under the plasma the lines of the cut chart.
fn material_menu(ui: &mut egui::Ui, state: &AppState) -> Option<TitlePick> {
    if state.cam.is_plasma() {
        let plasma = state.cam.tool_library.machine.cutter();
        let mut pick = None;
        for (i, m) in plasma.materials.iter().enumerate() {
            if ui.selectable_label(plasma.active == i, &m.name).clicked() && plasma.active != i {
                pick = Some(TitlePick::PlasmaLine(i));
            }
        }
        if plasma.materials.is_empty() {
            ui.label(t!("toolbar.title_material_no_lines"));
        }
        return pick;
    }
    let mut m = state.cam.library_material;
    if ui.button(t!("own_material.open")).on_hover_text(t!("own_material.open_hint")).clicked() {
        return Some(TitlePick::OwnMaterials);
    }
    egui::ScrollArea::vertical()
        .max_height(420.0)
        .show(ui, |ui| crate::ui::stock_dialog::material_list(ui, &mut m))
        .inner
        .then_some(m)
        .filter(|m| *m != state.cam.library_material)
        .map(TitlePick::Stock)
}

/// Apply a material chosen in the title bar: the stock's material (one undo
/// step; speed, feed and stepdown of every operation follow), or the active
/// line of the plasma cut chart (as under Setup → Plasma).
fn apply_title_pick(state: &mut AppState, pick: TitlePick) {
    match pick {
        TitlePick::OwnMaterials => crate::ui::own_materials::open(state, crate::ui::own_materials::For::Workpiece, state.cam.library_material),
        TitlePick::Stock(m) => {
            let n = state.undoable(crate::i18n::tr("toolbar.title_material_undo"), |s| s.set_workpiece_material(m));
            state.status = t!("toolbar.title_material_set", material = m.label(), n = n).into();
        }
        TitlePick::PlasmaLine(i) => {
            state.cam.tool_library.machine.cutter_mut().active = i;
            crate::ui::setup_window::library_changed(state);
            let name = state.cam.tool_library.machine.cutter().material().map(|m| m.name.clone()).unwrap_or_default();
            state.status = t!("toolbar.title_material_plasma_set", material = name).into();
        }
    }
}

fn title_material(state: &AppState) -> Option<String> {
    state.document.as_ref()?;
    if state.cam.is_plasma() {
        return state.cam.tool_library.machine.cutter().material().map(|m| m.name.clone());
    }
    Some(state.cam.library_material.label().to_string())
}

/// Window title bar (app bar, full width, replaces the system decoration) and the
/// floating ribbon card below it. Returns a path if the user chose Open.
pub fn show(
    ctx: &egui::Context,
    state: &mut AppState,
    importing: bool,
    title_bar: Rect,
    card: Rect,
    drag_bounds: Rect,
) -> Option<PathBuf> {
    let mut open_path = None;
    // G1: every action is a command id, dispatched once after painting.
    let mut clicked: Option<&'static str> = None;
    let mut title_pick: Option<TitlePick> = None;
    let mut show_file_menu = false;
    let mut show_help_menu = false;
    let mut file_menu_x = 120.0;
    let tokens = theme::tokens();

    // —— Title bar = app bar (client-side window decoration) ——
    egui::Area::new(egui::Id::new("title_bar"))
        .fixed_pos(title_bar.min)
        .order(egui::Order::Middle)
        .interactable(true)
        .show(ctx, |ui| {
            ui.set_min_size(title_bar.size());
            ui.set_max_size(title_bar.size());
            let bar = title_bar;
            ui.painter().rect_filled(bar, 0.0, tokens.app_bar);
            // Background of the whole bar: drag moves the window, double-click maximises.
            // Registered first so the buttons painted on top keep their own clicks.
            crate::ui::title_bar::window_drag_area(ui, bar);

            let brand_rect = ui.painter().text(
                Pos2::new(bar.left() + 12.0, bar.center().y),
                Align2::LEFT_CENTER,
                crate::app::build_info::APP_NAME,
                FontId::proportional(metrics::FONT_HEADING),
                tokens.accent,
            );
            // Version: major.minor from Cargo.toml + build number (0.2.1162).
            let build_label = crate::app::build_info::version();
            let build_rect = ui.painter().text(
                Pos2::new(brand_rect.right() + 8.0, bar.center().y),
                Align2::LEFT_CENTER,
                build_label,
                FontId::proportional(metrics::FONT_BODY),
                tokens.text_dim,
            );
            let mut x = build_rect.right() + 12.0;
            chrome::app_bar_separator(ui, bar, x);
            x += 12.0;

            let (file_clicked, file_rect) =
                chrome::app_bar_text_button(ui, x, bar, t!("toolbar.project"), true);
            file_menu_x = file_rect.left();
            if file_clicked {
                show_file_menu = true;
            }
            x = file_rect.right() + 6.0;
            let (setup_clicked, setup_rect) =
                chrome::app_bar_text_button(ui, x, bar, t!("toolbar.setup"), false);
            if setup_clicked {
                clicked = Some("app.setup");
            }
            x = setup_rect.right() + 6.0;

            if chrome::app_bar_icon(
                ui,
                Pos2::new(x + 16.0, bar.center().y),
                IconKind::Open,
                t!("toolbar.open_step"),
                !importing,
            ) {
                clicked = Some("file.open_step");
            }
            x += 34.0;
            if chrome::app_bar_icon(
                ui,
                Pos2::new(x + 16.0, bar.center().y),
                IconKind::Save,
                t!("toolbar.save_project"),
                true,
            ) {
                clicked = Some("file.save_project");
            }
            x += 34.0;
            // Undo / redo: the tooltip names the step, or why there is none.
            for (id, icon, step) in [
                (EDIT_BUTTONS[0], IconKind::Undo, state.undo_label()),
                (EDIT_BUTTONS[1], IconKind::Redo, state.redo_label()),
            ] {
                let name = commands::find(id).map_or("", |c| c.label());
                let key = commands::find(id).and_then(|c| c.key()).unwrap_or("");
                let tip = match step {
                    Ok(what) => format!("{name}: {what} ({key})"),
                    Err(why) => format!("{name} — {why}"),
                };
                if chrome::app_bar_icon_id(ui, id, Pos2::new(x + 16.0, bar.center().y), icon, &tip, step.is_ok() && !importing) {
                    clicked = Some(id);
                }
                x += 34.0;
            }
            if chrome::app_bar_icon(
                ui,
                Pos2::new(x + 16.0, bar.center().y),
                IconKind::Zoom,
                t!("toolbar.search"),
                true,
            ) {
                clicked = Some("app.search");
            }
            x += 40.0;
            chrome::app_bar_separator(ui, bar, x);

            let title = state
                .last_path
                .as_ref()
                .and_then(|p| p.file_name())
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_else(|| t!("toolbar.no_document").into());
            let title_tip: String = match &state.last_path {
                Some(p) => t!("toolbar.title_file_tip", path = p.display().to_string()).into(),
                None => t!("toolbar.title_no_file_tip").into(),
            };
            let material_text = title_material(state);
            // Right: window controls, then help left of them.
            let controls_left = crate::ui::title_bar::window_controls(ui, bar);
            chrome::app_bar_separator(ui, bar, controls_left - 6.0);
            let help_c = Pos2::new(controls_left - 28.0, bar.center().y);
            if chrome::app_bar_icon(ui, help_c, IconKind::Help, t!("toolbar.help"), true) {
                show_help_menu = true;
            }

            // Part name and its material, in the room up to the help button:
            // a long name is shortened, the material stays readable.
            let material = material_text.clone().map(|m| {
                ui.painter().layout_no_wrap(m, FontId::proportional(metrics::FONT_BODY), tokens.app_bar_text)
            });
            let left = x + 16.0;
            let room = help_c.x - 28.0 - left;
            let material_w = material.as_ref().map_or(0.0, |g| g.size().x + 24.0 + ARROW_W);
            let mut job = egui::text::LayoutJob::simple_singleline(
                title,
                FontId::proportional(metrics::FONT_BODY),
                tokens.text_dim,
            );
            job.wrap = egui::text::TextWrapping::truncate_at_width((room - material_w).max(40.0));
            let name = ui.painter().layout_job(job);
            let mid = bar.center().y;
            let name_right = left + name.size().x;
            let name_rect = Rect::from_min_size(Pos2::new(left, mid - name.size().y / 2.0), name.size());
            ui.painter().galley(name_rect.min, name, tokens.text_dim);
            // Hover only: a drag on the text still moves the window.
            ui.interact(name_rect, ui.id().with("title_file_tip"), Sense::hover()).on_hover_text(title_tip);
            if let Some(g) = material {
                chrome::app_bar_separator(ui, bar, name_right + 12.0);
                let m_rect = Rect::from_min_size(Pos2::new(name_right + 24.0, mid - g.size().y / 2.0), g.size());
                // The material with a small arrow: a click opens the list.
                let hit = m_rect.expand2(Vec2::new(6.0, 4.0)).with_max_x(m_rect.right() + ARROW_W);
                let tip = title_material_tip(state, material_text.as_deref().unwrap_or_default());
                let resp = ui.interact(hit, ui.id().with("title_material_tip"), Sense::click());
                if resp.hovered() {
                    ui.painter().rect_filled(hit, 4.0, ui.visuals().widgets.hovered.weak_bg_fill);
                }
                ui.painter().galley(m_rect.min, g, tokens.app_bar_text);
                let a = Pos2::new(m_rect.right() + ARROW_W / 2.0, mid);
                ui.painter().add(egui::Shape::convex_polygon(
                    vec![a + Vec2::new(-3.5, -1.5), a + Vec2::new(3.5, -1.5), a + Vec2::new(0.0, 2.5)],
                    tokens.app_bar_text,
                    egui::Stroke::NONE,
                ));
                let popup = ui.id().with("title_material_popup");
                let resp = resp.on_hover_cursor(egui::CursorIcon::PointingHand);
                let resp = if ui.memory(|m| m.is_popup_open(popup)) { resp } else { resp.on_hover_text(tip) };
                if resp.clicked() {
                    ui.memory_mut(|m| m.toggle_popup(popup));
                }
                egui::popup_below_widget(ui, popup, &resp, egui::PopupCloseBehavior::CloseOnClickOutside, |ui| {
                    ui.set_min_width(240.0);
                    if let Some(p) = material_menu(ui, state) {
                        title_pick = Some(p);
                        ui.memory_mut(|m| m.close_popup());
                    }
                });
            }
        });

    if let Some(p) = title_pick {
        apply_title_pick(state, p);
    }

    // —— Process card (its own card left of the ribbon): Fräsen / Plasma ——
    let process_card = Rect::from_min_size(card.min, Vec2::new(MODE_W, card.height()));
    if let Some(id) = process_card_ui(ctx, process_card, state) {
        clicked = Some(id);
    }

    // —— Ribbon card (floating, below the title bar) ——
    let ribbon_card = Rect::from_min_max(Pos2::new(card.left() + MODE_W + MODE_GAP, card.top()), card.max);
    egui::Area::new(egui::Id::new("top_chrome_card"))
        .fixed_pos(ribbon_card.min)
        .order(egui::Order::Middle)
        .interactable(true)
        .show(ctx, |ui| {
            shell::top_chrome_frame().show(ui, |ui| {
                ui.set_min_size(ribbon_card.size());
                ui.set_max_size(ribbon_card.size());
                let inner = ui.max_rect();
                // Own clicks on blank chrome so they don't fall through to the viewport.
                ui.interact(inner, ui.id().with("top_chrome_bg"), Sense::click());
                let ribbon = inner;
                let tab_row = Rect::from_min_size(
                    ribbon.left_top(),
                    Vec2::new(ribbon.width(), metrics::TAB_ROW),
                );
                let inset = metrics::TAB_INSET;
                let mut tx = tab_row.left() + inset;
                for tab in state.sync_context_tab() {
                    if tab.is_context() {
                        // Context tab: hairline separator, then the tab.
                        tx += 6.0;
                        ui.painter().line_segment(
                            [
                                Pos2::new(tx, tab_row.top() + 7.0),
                                Pos2::new(tx, tab_row.bottom() - 7.0),
                            ],
                            egui::Stroke::new(1.0_f32, tokens.border),
                        );
                        tx += 8.0;
                    }
                    let label = tab.label();
                    let w = ui
                        .painter()
                        .layout_no_wrap(
                            label.to_string(),
                            FontId::proportional(metrics::FONT_BUTTON),
                            tokens.text,
                        )
                        .size()
                        .x
                        + 24.0;
                    let tr = Rect::from_min_size(
                        Pos2::new(tx, tab_row.top() + inset),
                        Vec2::new(w, metrics::TAB_ROW - 2.0 * inset),
                    );
                    if chrome::ribbon_tab_pill(ui, tr, label, state.ribbon_tab == tab) {
                        state.ribbon_tab = tab;
                    }
                    tx += w + 2.0;
                }
                // Empty tab-row area right of the tabs drags the ribbon card.
                let docked =
                    Rect::from_min_size(card.min - state.card_offsets.top_chrome, card.size());
                let drag_band = Rect::from_min_max(
                    Pos2::new(tx + 8.0, tab_row.top()),
                    Pos2::new(tab_row.right() - 8.0, tab_row.bottom()),
                );
                if drag_band.width() > 20.0 {
                    shell::drag_card(
                        ui,
                        drag_band,
                        "top_chrome",
                        &mut state.card_offsets.top_chrome,
                        docked,
                        drag_bounds,
                    );
                }
                ui.painter().line_segment(
                    [
                        Pos2::new(ribbon.left(), tab_row.bottom() - 0.5),
                        Pos2::new(ribbon.right(), tab_row.bottom() - 0.5),
                    ],
                    egui::Stroke::new(1.0_f32, tokens.panel_rule()),
                );

                let group = Rect::from_min_max(
                    Pos2::new(ribbon.left() + 4.0, tab_row.bottom()),
                    Pos2::new(ribbon.right() - 4.0, ribbon.bottom()),
                );
                ui.allocate_rect(group, Sense::hover());

                // More tiles than room: the band scrolls sideways (wheel over
                // it, or the arrows at its ends); the place is kept per tab.
                let scroll = RibbonScroll::begin(ui, group, state.ribbon_tab);
                let view = scroll.view;
                let mut x = view.left() - scroll.offset;
                let start = x;
                let mut tess_tol: Option<f64> = None;
                // Pins changed in a group menu this frame.
                let mut unpinned = state.ribbon_unpinned.clone();
                // Tiles moved in their group this frame.
                let mut order = state.ribbon_order.clone();
                ui.scope(|ui| {
                    ui.set_clip_rect(view.intersect(ui.clip_rect()));
                    for (key, ids) in ribbon_layout_for(state.ribbon_tab, state.cam.tool_library.machine.process) {
                        // The table holds text keys; shown in the current language.
                        let title = crate::i18n::tr(key);
                        let hit = if *key == ORIENTATION_SECTION {
                            orientation_dropdown(ui, group, &mut x, title, ids)
                        } else if *key == CHUCK_SECTION {
                            crate::ui::chuck_menu::section(ui, group, &mut x, title, state);
                            None
                        } else if *key == TESS_SECTION {
                            let (hit, tol) = tess_dropdown(ui, group, &mut x, title, ids, state);
                            tess_tol = tol;
                            hit
                        } else {
                            command_section(ui, group, &mut x, (key, title), ids, state, importing, &mut unpinned, &mut order)
                        };
                        if let Some(id) = hit {
                            clicked = Some(id);
                        }
                    }
                });
                scroll.end(ui, x - start);
                state.ribbon_unpinned = unpinned;
                state.ribbon_order = order;
                if let Some(t) = tess_tol {
                    state.tessellation_tolerance = t;
                    state.set_tessellation_quality(
                        crate::cad::tessellation::TessellationQuality::Custom(t),
                    );
                }
            });
        });

    if show_file_menu {
        ctx.memory_mut(|m| m.data.insert_temp(egui::Id::new("file_menu_open"), true));
    }
    if show_help_menu {
        ctx.memory_mut(|m| m.data.insert_temp(egui::Id::new("help_menu_open"), true));
    }
    if let Some(id) = show_menu_popup(
        ctx,
        state,
        importing,
        "file_menu_open",
        PROJECT_MENU,
        MenuAnchor::Left(file_menu_x),
        show_file_menu,
    ) {
        clicked = Some(id);
    }
    if let Some(id) = show_menu_popup(
        ctx,
        state,
        importing,
        "help_menu_open",
        HELP_MENU,
        MenuAnchor::Right(8.0 + 3.0 * crate::ui::title_bar::CONTROL_W),
        show_help_menu,
    ) {
        clicked = Some(id);
    }
    if crate::ui::command_search::hotkey_pressed(ctx) {
        state.command_search.open();
    }
    if let Some(id) = crate::ui::command_search::show(ctx, state, importing) {
        clicked = Some(id);
    }
    if let Some(id) = clicked {
        let mut dialogs = NativeDialogs;
        let mut cctx = CommandCtx::new(&mut dialogs, importing);
        commands::run(id, state, &mut cctx);
        for req in cctx.requests {
            match req {
                UiRequest::OpenStep(path) => open_path = Some(path),
                UiRequest::OpenCommandSearch => state.command_search.open(),
                UiRequest::ShowAbout => {
                    ctx.memory_mut(|m| m.data.insert_temp(egui::Id::new("about_open"), true))
                }
                UiRequest::CheckUpdate => state.updater.check(ctx, false),
                UiRequest::LoadAppData => state.status = state.appdata.check_now(ctx),
                UiRequest::ShowShortcuts => {
                    ctx.memory_mut(|m| m.data.insert_temp(egui::Id::new("shortcuts_open"), true))
                }
                UiRequest::Restart => state.restart_prompt = true,
                UiRequest::Quit => ctx.send_viewport_cmd(egui::ViewportCommand::Close),
            }
        }
    }
    show_about_window(ctx);
    show_shortcuts_window(ctx);
    crate::ui::update_window::show(ctx, state);

    open_path
}

/// Title-bar „Projekt“ menu (command ids).
pub const PROJECT_MENU: &[&str] = &[
    "file.new",
    "file.open_step",
    "file.reload_model",
    "file.add_parts",
    "file.load_project",
    "file.save_project",
    "path.load",
    "path.load_wcs",
    "app.quit",
];

/// Title-bar undo / redo buttons (command ids).
pub const EDIT_BUTTONS: [&str; 2] = ["edit.undo", "edit.redo"];

/// Title-bar help menu (command ids).
pub const HELP_MENU: &[&str] = &["app.search", "help.shortcuts", "help.update", "help.appdata", "help.about"];

/// M52 — commands deliberately reachable only via the command search
/// (S / Strg+K), not from the ribbon.
#[cfg(test)]
pub const SEARCH_ONLY: &[&str] = &["feature.recognize", "stock.from_model", "plan.auto", "plan.part", "machine.chuck_align", "setup.add", "clamping.turn_over"];

/// M51 — the view-orientation section of the „Ansicht“ tab is drawn as one
/// drop-down tile (button size) instead of one tile per orientation.
pub const ORIENTATION_SECTION: &str = "toolbar.section.orientation";
/// M51 — entries of the orientation drop-down, in list order
/// (`view.reset` last, below a separator).
pub const ORIENTATION_IDS: &[&str] = &[
    "view.iso",
    "view.front",
    "view.top",
    "view.right",
    "view.back",
    "view.left",
    "view.bottom",
    "view.reset",
];

/// M60 — the tessellation section of the „Ansicht“ tab is one drop-down tile
/// (presets + free tolerance); it replaced the block in the browser panel.
pub const TESS_SECTION: &str = "toolbar.section.tessellation";
/// Futter: a split tile — click toggles the chuck on the table, ▾ opens
/// its settings (2026-12-06).
pub const CHUCK_SECTION: &str = "toolbar.section.chuck";
pub const TESS_IDS: &[&str] = &["tess.coarse", "tess.medium", "tess.fine"];

/// G3 ribbon layout: tabs in workflow order, sections of command ids.
/// Width of the process tile left of the ribbon.
pub const MODE_W: f32 = 74.0;
/// Gap between the process card and the ribbon card.
pub const MODE_GAP: f32 = 8.0;
/// The commands of the process tile left of the ribbon.
pub const PROCESS_TILE: [&str; 3] = ["process.milling", "process.plasma", "process.laser"];

/// The process card: one tile with the active process (Fräsen, Plasma or Laser).
/// A click opens the choices right below it; the one picked becomes
/// active and the ribbon follows.
fn process_card_ui(ctx: &egui::Context, card: Rect, state: &AppState) -> Option<&'static str> {
    use crate::cam::plasma::MachineProcess as P;
    let t = theme::tokens();
    let now = state.cam.tool_library.machine.process;
    let open_key = egui::Id::new("process_card_open");
    let mut open = ctx.memory(|m| m.data.get_temp::<bool>(open_key)).unwrap_or(false);
    let icon_of = |p: P| match p {
        P::Milling => "strat_pocket",
        P::Plasma => "strat_contour",
        P::Laser => "laser",
    };
    let id_of = |p: P| match p {
        P::Milling => PROCESS_TILE[0],
        P::Plasma => PROCESS_TILE[1],
        P::Laser => PROCESS_TILE[2],
    };
    // One tile: icon, short name, a small chevron for the choice.
    let tile = |ui: &mut egui::Ui, r: Rect, p: P, active: bool, salt: &str| -> egui::Response {
        let resp = ui.interact(r, ui.id().with((salt, id_of(p))), Sense::click());
        let fill = if active {
            t.accent_soft
        } else if resp.hovered() {
            t.hover
        } else {
            egui::Color32::TRANSPARENT
        };
        ui.painter().rect_filled(r, egui::CornerRadius::same(metrics::RADIUS_SM), fill);
        if active {
            ui.painter().rect_stroke(r, egui::CornerRadius::same(metrics::RADIUS_SM), egui::Stroke::new(1.0_f32, t.accent), egui::StrokeKind::Inside);
        }
        let ir = Rect::from_center_size(Pos2::new(r.center().x, r.center().y - 9.0), Vec2::splat(26.0));
        crate::ui::svg_icons::paint(ui.painter(), ir, icon_of(p), 1.0);
        ui.painter().text(
            Pos2::new(r.center().x, r.center().y + 16.0),
            Align2::CENTER_CENTER,
            p.label_short(),
            FontId::proportional(metrics::FONT_CAPTION),
            if active { t.accent_ink } else { t.text },
        );
        resp.on_hover_text(crate::i18n::tr(&format!("cmd.{}.label", id_of(p))))
    };
    let mut toggled = false;
    egui::Area::new(egui::Id::new("process_card"))
        .fixed_pos(card.min)
        .order(egui::Order::Middle)
        .interactable(true)
        .show(ctx, |ui| {
            shell::top_chrome_frame().show(ui, |ui| {
                ui.set_min_size(card.size());
                ui.set_max_size(card.size());
                let r = ui.max_rect().shrink(5.0);
                let resp = tile(ui, r, now, false, "process_now");
                // Chevron: the tile opens a choice.
                let c = Pos2::new(r.right() - 8.0, r.bottom() - 8.0);
                ui.painter().add(egui::Shape::convex_polygon(
                    vec![c + Vec2::new(-4.0, -2.0), c + Vec2::new(4.0, -2.0), c + Vec2::new(0.0, 3.0)],
                    t.text_dim,
                    egui::Stroke::NONE,
                ));
                if resp.clicked() {
                    open = !open;
                    toggled = true;
                }
            });
        });
    let mut chosen = None;
    if open {
        let h = card.height() - 10.0;
        let area = egui::Area::new(egui::Id::new("process_card_choice"))
            .order(egui::Order::Foreground)
            .fixed_pos(card.left_bottom() + Vec2::new(0.0, 4.0))
            .show(ctx, |ui| {
                shell::top_chrome_frame().show(ui, |ui| {
                    let size = Vec2::new(card.width(), 3.0 * h + 18.0);
                    ui.set_min_size(size);
                    ui.set_max_size(size);
                    let inner = ui.max_rect();
                    for (i, p) in [P::Milling, P::Plasma, P::Laser].into_iter().enumerate() {
                        let r = Rect::from_min_size(
                            Pos2::new(inner.left() + 5.0, inner.top() + 5.0 + i as f32 * (h + 4.0)),
                            Vec2::new(inner.width() - 10.0, h),
                        );
                        if tile(ui, r, p, p == now, "process_choice").clicked() {
                            chosen = Some(p);
                        }
                    }
                });
            });
        let outside = ctx.input(|i| i.pointer.any_click()) && !area.response.contains_pointer() && !toggled;
        if chosen.is_some() || outside || ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            open = false;
        }
    }
    ctx.memory_mut(|m| m.data.insert_temp(open_key, open));
    chosen.filter(|p| *p != now).map(id_of)
}

const FLAT_SHAPES: (&str, &[&str]) = ("toolbar.section.shapes_flat", &["shape.rect", "shape.frame", "shape.triangle", "shape.polygon"]);
const ROUND_SHAPES: (&str, &[&str]) = ("toolbar.section.shapes_round", &["shape.disc", "shape.shaft", "shape.tube"]);
/// Simple parts from their sizes, and drawings laid on a part.
const SHAPE_SECTIONS: &[(&str, &[&str])] = &[FLAT_SHAPES, ROUND_SHAPES, ("toolbar.section.drawing", &["drawing.place", "engrave.template", "drawing.text"])];
/// The plasma cutter does not engrave.
const PLASMA_SHAPE_SECTIONS: &[(&str, &[&str])] = &[FLAT_SHAPES, ROUND_SHAPES, ("toolbar.section.drawing", &["drawing.place", "drawing.text"])];

/// The ribbon of the machine's process: milling, or the plasma set (only
/// what plasma cutting needs).
pub fn ribbon_layout_for(tab: RibbonTab, process: crate::cam::plasma::MachineProcess) -> &'static [(&'static str, &'static [&'static str])] {
    match process {
        crate::cam::plasma::MachineProcess::Milling => ribbon_layout(tab),
        crate::cam::plasma::MachineProcess::Plasma => plasma_ribbon_layout(tab),
        crate::cam::plasma::MachineProcess::Laser => laser_ribbon_layout(tab),
    }
}

/// Laser ribbon: the plasma's, and engraving.
pub fn laser_ribbon_layout(tab: RibbonTab) -> &'static [(&'static str, &'static [&'static str])] {
    match tab {
        RibbonTab::Formen => SHAPE_SECTIONS,
        RibbonTab::Planen => &[
            ("toolbar.section.toolpaths", &["plan.toolpaths"]),
            ("toolbar.section.plan", &["plasma.plan", "laser.engrave", "plasma.copies", "plasma.nest"]),
            ("toolbar.section.plasma", &["plasma.chart"]),
            ("toolbar.section.operation", &["op.remove"]),
        ],
        _ => plasma_ribbon_layout(tab),
    }
}

/// Plasma ribbon: stock and zero point, the cut chart, one plan for the
/// plate, its paths, playback and the QtPlasmaC program.
pub fn plasma_ribbon_layout(tab: RibbonTab) -> &'static [(&'static str, &'static [&'static str])] {
    match tab {
        RibbonTab::Vorbereiten => &[
            ("toolbar.section.stock", &["stock.dialog", "stock.from_selection", "stock.clear"]),
            ("toolbar.section.wcs", &["wcs.from_selection", "wcs.stock_min", "wcs.stock_center", "wcs.reset"]),
            ("toolbar.section.placement", &["part.lay_face", "part.rot_z_ccw", "part.rot_z_cw", "part.mount_rotary"]),
            // No table and no sacrificial plate on the plasma cutter: jaws
            // and the chuck of the rotary axis.
            ("toolbar.section.machine", &["machine.fixtures", "machine.clear"]),
            (CHUCK_SECTION, &[]),
            ("toolbar.section.plasma", &["plasma.chart"]),
            ("toolbar.section.setup", &["app.setup"]),
        ],
        RibbonTab::Formen => PLASMA_SHAPE_SECTIONS,
        RibbonTab::Planen => &[
            ("toolbar.section.toolpaths", &["plan.toolpaths"]),
            ("toolbar.section.plan", &["plasma.plan", "plasma.copies", "plasma.nest"]),
            ("toolbar.section.plasma", &["plasma.chart"]),
            // As on the milling machine: far right (2026-12-18).
            ("toolbar.section.operation", &["op.remove"]),
        ],
        RibbonTab::Pruefen => &[("toolbar.section.feasibility", &["plan.validate", "findings.toggle"])],
        RibbonTab::Simulation => &[
            ("toolbar.section.playback", &["sim.play_pause", "sim.start", "sim.step_back", "sim.step_fwd", "sim.end"]),
            ("toolbar.section.sequence", &["flow.prev_op", "flow.next_op"]),
        ],
        RibbonTab::Export => &[
            ("toolbar.section.nc_export", &["export.program"]),
            ("toolbar.section.project", &["file.save_project"]),
        ],
        RibbonTab::Ansicht => ribbon_layout(RibbonTab::Ansicht),
        RibbonTab::Operation => &[
            ("toolbar.section.operation", &["op.focus", "op.toggle_enabled", "op.remove"]),
            ("toolbar.section.toolpaths", &["plan.toolpaths"]),
            ("toolbar.section.selection", &["op.deselect"]),
        ],
    }
}

pub fn ribbon_layout(tab: RibbonTab) -> &'static [(&'static str, &'static [&'static str])] {
    match tab {
        RibbonTab::Vorbereiten => &[
            (
                "toolbar.section.stock",
                &["stock.dialog", "stock.from_selection", "stock.clear"],
            ),
            (
                "toolbar.section.wcs",
                &[
                    "wcs.from_selection",
                    "wcs.stock_min",
                    "wcs.stock_center",
                    "wcs.reset",
                ],
            ),
            ("toolbar.section.placement", &["part.arrange", "part.lay_face", "part.rot_z_ccw", "part.rot_z_cw", "part.mount_rotary"]),
            (
                "toolbar.section.machine",
                &[
                    "machine.table",
                    "machine.fixtures",
                    "machine.plate",
                    "machine.clear",
                ],
            ),
            (CHUCK_SECTION, &[]),
            ("toolbar.section.tools", &["tools.table"]),
            ("toolbar.section.setup", &["app.setup"]),
        ],
        RibbonTab::Formen => SHAPE_SECTIONS,
        RibbonTab::Planen => &[
            ("toolbar.section.toolpaths", &["plan.toolpaths"]),
            ("toolbar.section.plan", &["plan.dialog"]),
            (
                "toolbar.section.milling_2d",
                &["strat.face", "strat.stock", "strat.adaptive", "strat.pocket", "strat.slot", "strat.contour", "strat.corners"],
            ),
            ("toolbar.section.milling_3d", &["strat.rough3d", "strat.rough3d_part", "strat.steps", "strat.3d", "strat.pencil"]),
            ("toolbar.section.milling_4axis", &["strat.side_face", "strat.mantle", "strat.turning", "strat.round_mesh", "strat.tube_end", "strat.wrap", "strat.wrap_vcarve", "strat.wrap_engrave"]),
            ("toolbar.section.holes", &["strat.center", "strat.drill", "strat.ream", "strat.thread", "strat.tap", "strat.chamfer"]),
            ("toolbar.section.engraving", &["strat.engrave", "strat.vcarve"]),
            // Adding and removing operations: far right (2026-12-18),
            // "Bahnen" is the first tile. Setups: „+“ and „×“ at their tabs
            // in the browser (2026-12-24).
            ("toolbar.section.operation", &["op.add", "op.remove"]),
        ],
        RibbonTab::Pruefen => &[
            ("toolbar.section.feasibility", &["plan.validate", "findings.toggle"]),
            (
                "toolbar.section.collision",
                &["check.collision", "check.next_hit", "report.collision"],
            ),
            ("toolbar.section.surface", &["check.surface"]),
        ],
        RibbonTab::Simulation => &[
            (
                "toolbar.section.playback",
                &[
                    "sim.play_pause",
                    "sim.start",
                    "sim.step_back",
                    "sim.step_fwd",
                    "sim.end",
                ],
            ),
            ("toolbar.section.program_stop", &["sim.prev_stop", "sim.next_stop"]),
            ("toolbar.section.tool_change", &["sim.prev_tool", "sim.next_tool"]),
            ("toolbar.section.sequence", &["flow.prev_op", "flow.next_op"]),
        ],
        RibbonTab::Export => &[
            ("toolbar.section.nc_export", &["export.world", "export.wcs", "export.program", "export.program_setup"]),
            (
                "toolbar.section.path_wcs",
                &["path.place_wcs", "path.unplace_wcs", "opt.auto_wcs"],
            ),
            ("toolbar.section.toolpaths", &["path.load", "path.load_wcs", "path.clear"]),
            ("toolbar.section.project", &["file.save_project"]),
        ],
        RibbonTab::Ansicht => &[
            (ORIENTATION_SECTION, ORIENTATION_IDS),
            (
                "toolbar.section.zoom",
                &[
                    "zoom.model",
                    "zoom.selection",
                    "zoom.toolpath",
                    "zoom.stock",
                    "zoom.wcs",
                ],
            ),
            (
                "toolbar.section.show",
                &[
                    "show.grid",
                    "show.axes",
                    "show.bbox",
                    "show.toolpaths",
                    "show.feature_outlines",
                ],
            ),
            (
                "toolbar.section.display",
                &[
                    "display.shaded",
                    "display.edges",
                    "display.wire",
                    "display.hlr",
                ],
            ),
            (TESS_SECTION, TESS_IDS),
        ],
        RibbonTab::Operation => &[
            ("toolbar.section.operation", &["op.focus", "op.toggle_enabled", "op.remove"]),
            ("toolbar.section.toolpaths", &["plan.toolpaths", "check.collision"]),
            ("toolbar.section.export", &["export.world", "export.wcs"]),
            ("toolbar.section.selection", &["op.deselect"]),
        ],
    }
}

/// Tooltip: full label, key hint, and the refusal reason when unavailable.
pub fn command_tooltip(id: &str, state: &AppState, importing: bool) -> String {
    let Some(c) = commands::find(id) else {
        return id.to_string();
    };
    let mut tip = c.label_in(state).to_string();
    if let Some(k) = c.key() {
        tip.push_str(&format!("  [{k}]"));
    }
    if let Err(why) = (c.available)(state, importing) {
        tip.push('\n');
        tip.push_str(&t!("toolbar.unavailable", why = why));
    }
    tip
}

/// A group of command tiles. With more than two commands only the pinned
/// ones stand as tiles and the footer (title with a chevron) opens the menu
/// of all of them, where each can be pinned or not (`unpinned`: commands
/// only in the menu); a group of one or two shows its tiles, no menu. A tile
/// is dragged to another place in its group (`order`), the menu follows.
#[allow(clippy::too_many_arguments)]
fn command_section(
    ui: &mut egui::Ui,
    group: Rect,
    x: &mut f32,
    (key, title): (&str, &str),
    ids: &[&'static str],
    state: &AppState,
    importing: bool,
    unpinned: &mut std::collections::BTreeSet<String>,
    order: &mut RibbonOrder,
) -> Option<&'static str> {
    let order_key = RibbonOrder::key(state.ribbon_tab, key);
    let ids = order.of(&order_key, ids);
    let all: Vec<_> = ids.iter().filter_map(|id| commands::find(id)).collect();
    let menu = all.len() > MENU_MIN_COMMANDS;
    let specs: Vec<_> = all.iter().copied().filter(|c| !menu || !unpinned.contains(c.id)).collect();
    let tips: Vec<String> = specs
        .iter()
        .map(|c| command_tooltip(c.id, state, importing))
        .collect();
    let tiles: Vec<(IconKind, Option<&'static str>, &str, bool, &str)> = specs
        .iter()
        .zip(tips.iter())
        .map(|(c, tip)| {
            // Play turns into Pause while the simulation runs.
            let pause = c.id == "sim.play_pause" && state.cam.playback.playing;
            (
                c.icon,
                if pause { Some("pause") } else { crate::ui::svg_icons::for_command(c.id) },
                if pause { crate::i18n::tr("cmd.sim.play_pause.short_pause") } else { c.short_in(state) },
                (c.available)(state, importing).is_ok(),
                tip.as_str(),
            )
        })
        .collect();
    let hit = chrome::ribbon_section_tips(ui, group, x, title, &tiles, menu);
    let chosen = if menu { group_menu(ui, (key, title), &hit.footer, &all, state, importing, unpinned, (&order_key, &mut *order)) } else { None };
    if let Some((from, gap)) = hit.moved {
        let shown: Vec<_> = specs.iter().map(|c| c.id).collect();
        order.moved(&order_key, &ids, &shown, from, gap);
    }
    hit.clicked.map(|i| specs[i].id).or(chosen)
}

/// The order of the tiles in the groups where the user moved some: command
/// ids by tab and group. Groups not listed stand as the program has them.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(transparent)]
pub struct RibbonOrder(std::collections::BTreeMap<String, Vec<String>>);

impl RibbonOrder {
    fn key(tab: RibbonTab, group: &str) -> String {
        format!("{tab:?}/{group}")
    }

    /// `ids` of the group in the user's order. A command the stored order
    /// does not know (new in the program) stands behind the one before it in
    /// `ids`; stored ones the group does not have are left out.
    fn of(&self, key: &str, ids: &[&'static str]) -> Vec<&'static str> {
        let Some(saved) = self.0.get(key) else { return ids.to_vec() };
        let mut out: Vec<&'static str> = Vec::with_capacity(ids.len());
        for s in saved {
            if let Some(id) = ids.iter().find(|id| *id == s).filter(|id| !out.contains(id)) {
                out.push(id);
            }
        }
        for (i, id) in ids.iter().enumerate() {
            if !out.contains(id) {
                let at = i.checked_sub(1).and_then(|p| out.iter().position(|o| *o == ids[p])).map_or(0, |p| p + 1);
                out.insert(at, id);
            }
        }
        out
    }

    /// Tile `from` of the `shown` ones was dropped at `gap`; `ids`: the whole
    /// group in its order, those only in the menu included.
    fn moved(&mut self, key: &str, ids: &[&'static str], shown: &[&'static str], from: usize, gap: usize) {
        let Some(id) = shown.get(from) else { return };
        let mut new: Vec<&str> = ids.iter().copied().filter(|i| i != id).collect();
        let place = |of: &str| new.iter().position(|i| *i == of);
        let at = match shown.get(gap) {
            Some(next) => place(next),
            None => shown.iter().rev().find(|i| *i != id).and_then(|l| place(l)).map(|p| p + 1),
        };
        let Some(at) = at else { return };
        new.insert(at, id);
        // The same group under the other process has commands of its own.
        let others: Vec<String> =
            self.0.get(key).into_iter().flatten().filter(|s| !ids.contains(&s.as_str())).cloned().collect();
        self.0.insert(key.to_string(), new.into_iter().map(str::to_string).chain(others).collect());
    }
}

/// Sideways scrolling of the ribbon's tiles when they need more room than
/// the band has: the offset and the width of the tiles (last frame's) kept
/// per tab in egui's memory.
struct RibbonScroll {
    id: egui::Id,
    /// Where the tiles are shown (between the arrows when they overflow).
    view: Rect,
    offset: f32,
    width: f32,
}

/// Width of the arrow at either end of a band that scrolls.
const SCROLL_ARROW_W: f32 = 18.0;

impl RibbonScroll {
    fn id(tab: RibbonTab) -> egui::Id {
        egui::Id::new(("ribbon_scroll", tab as u8))
    }

    /// The offset of the tiles this frame: last frame's, moved by the wheel
    /// over the band and by the arrows, kept within the tiles' width.
    fn begin(ui: &mut egui::Ui, group: Rect, tab: RibbonTab) -> Self {
        let id = Self::id(tab);
        let (mut offset, width) = ui.ctx().memory(|m| m.data.get_temp::<(f32, f32)>(id)).unwrap_or((0.0, 0.0));
        if width <= group.width() + 0.5 {
            return Self { id, view: group, offset: 0.0, width };
        }
        let view = group.shrink2(Vec2::new(SCROLL_ARROW_W, 0.0));
        let max = (width - view.width()).max(0.0);
        if ui.rect_contains_pointer(group) {
            // Either wheel direction moves the band (it has no vertical scroll).
            let d = ui.input(|i| i.smooth_scroll_delta);
            offset -= if d.x.abs() > d.y.abs() { d.x } else { d.y };
        }
        let step = (view.width() * 0.6).max(metrics::TILE_W);
        for (left, rect) in [
            (true, Rect::from_min_max(group.min, Pos2::new(view.left(), group.bottom()))),
            (false, Rect::from_min_max(Pos2::new(view.right(), group.top()), group.max)),
        ] {
            let on = if left { offset > 0.5 } else { offset < max - 0.5 };
            let resp = ui.interact(rect, id.with(left), if on { Sense::click() } else { Sense::hover() });
            let tokens = theme::tokens();
            if on && resp.hovered() {
                ui.painter().rect_filled(rect.shrink(1.0), 4.0, ui.visuals().widgets.hovered.weak_bg_fill);
            }
            let c = rect.center();
            let s = if left { -1.0 } else { 1.0 };
            ui.painter().add(egui::Shape::convex_polygon(
                vec![c + Vec2::new(-3.0 * s, -6.0), c + Vec2::new(3.0 * s, 0.0), c + Vec2::new(-3.0 * s, 6.0)],
                if on { tokens.text } else { tokens.text_dim.gamma_multiply(0.4) },
                egui::Stroke::NONE,
            ));
            let resp = resp.on_hover_text(crate::i18n::tr(if left { "toolbar.ribbon_scroll_left" } else { "toolbar.ribbon_scroll_right" }));
            if on && resp.clicked() {
                offset += if left { -step } else { step };
            }
        }
        Self { id, view, offset: offset.clamp(0.0, max), width }
    }

    /// Keeps the offset and the tiles' `width` drawn this frame for the next.
    fn end(self, ui: &egui::Ui, width: f32) {
        if (width - self.width).abs() > 0.5 {
            ui.ctx().request_repaint();
        }
        ui.ctx().memory_mut(|m| m.data.insert_temp(self.id, (self.offset, width)));
    }
}

/// A group gets its menu only with more commands than this.
const MENU_MIN_COMMANDS: usize = 2;

/// The menu of a ribbon group under its footer: every command with icon and
/// name (greyed when not available, the reason as tooltip) and a check box
/// „in der Leiste“; below them the way back to the program's order when
/// tiles were moved. Returns the chosen command.
#[allow(clippy::too_many_arguments)]
fn group_menu(
    ui: &mut egui::Ui,
    (key, title): (&str, &str),
    footer: &egui::Response,
    all: &[&'static commands::CommandSpec],
    state: &AppState,
    importing: bool,
    unpinned: &mut std::collections::BTreeSet<String>,
    (order_key, order): (&str, &mut RibbonOrder),
) -> Option<&'static str> {
    let open_key = egui::Id::new(("ribbon_group_menu", key, state.ribbon_tab as u8));
    let mut open = ui.ctx().memory(|m| m.data.get_temp::<bool>(open_key)).unwrap_or(false);
    if footer.clicked() {
        open = !open;
    }
    let mut chosen = None;
    if open {
        let area = egui::Area::new(open_key)
            .order(egui::Order::Foreground)
            .fixed_pos(footer.rect.left_bottom() + Vec2::new(0.0, 4.0))
            .show(ui.ctx(), |ui| {
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    ui.set_min_width(240.0);
                    ui.label(egui::RichText::new(title.to_uppercase()).small().weak());
                    egui::Grid::new((open_key, "rows")).num_columns(2).spacing(Vec2::new(10.0, 4.0)).show(ui, |ui| {
                        ui.label("");
                        ui.label(egui::RichText::new(t!("toolbar.pin_head")).small().weak());
                        ui.end_row();
                        for c in all {
                            let ok = (c.available)(state, importing);
                            ui.horizontal(|ui| {
                                let alpha = if ok.is_ok() { 1.0 } else { 0.4 };
                                if let Some(svg) = crate::ui::svg_icons::for_command(c.id) {
                                    crate::ui::svg_icons::row_icon(ui, svg, 18.0, alpha);
                                }
                                let tip = command_tooltip(c.id, state, importing);
                                let b = ui.add_enabled(ok.is_ok(), egui::Button::new(c.short_in(state)).frame(false));
                                let b = if ok.is_ok() { b.on_hover_text(tip) } else { b.on_disabled_hover_text(tip) };
                                if b.clicked() {
                                    chosen = Some(c.id);
                                }
                            });
                            let mut pinned = !unpinned.contains(c.id);
                            if ui.checkbox(&mut pinned, "").on_hover_text(t!("toolbar.pin_tip")).changed() {
                                if pinned {
                                    unpinned.remove(c.id);
                                } else {
                                    unpinned.insert(c.id.to_string());
                                }
                            }
                            ui.end_row();
                        }
                    });
                    ui.separator();
                    ui.label(egui::RichText::new(t!("toolbar.order_hint")).small().weak());
                    if order.0.contains_key(order_key) && ui.button(t!("toolbar.order_reset")).clicked() {
                        order.0.remove(order_key);
                    }
                });
            });
        let outside_click = ui.ctx().input(|i| i.pointer.any_click())
            && !area.response.contains_pointer()
            && !footer.clicked();
        if chosen.is_some() || outside_click {
            open = false;
        }
    }
    ui.ctx().memory_mut(|m| m.data.insert_temp(open_key, open));
    chosen
}

/// M51 — one button-sized tile showing the last chosen orientation; a click
/// opens the list of all orientations. Returns the chosen command id.
fn orientation_dropdown(
    ui: &mut egui::Ui,
    group: Rect,
    x: &mut f32,
    title: &str,
    ids: &[&'static str],
) -> Option<&'static str> {
    let last_key = egui::Id::new("view_orientation_last");
    let open_key = egui::Id::new("view_orientation_open");
    let last: String = ui
        .ctx()
        .memory(|m| m.data.get_temp::<String>(last_key))
        .unwrap_or_else(|| "view.iso".into());
    let current = commands::find(&last).or_else(|| ids.first().and_then(|id| commands::find(id)));
    let (icon, short) = current.map(|c| (c.icon, c.short())).unwrap_or((IconKind::View, t!("toolbar.view")));
    let (clicked, tile) = chrome::ribbon_dropdown_section(
        ui,
        group,
        x,
        title,
        icon,
        Some(crate::ui::svg_icons::VIEW_ORIENT),
        short,
        t!("toolbar.orientation_tip"),
    );
    let mut open = ui
        .ctx()
        .memory(|m| m.data.get_temp::<bool>(open_key))
        .unwrap_or(false);
    if clicked {
        open = !open;
    }
    let mut chosen = None;
    if open {
        let area = egui::Area::new(open_key)
            .order(egui::Order::Foreground)
            .fixed_pos(tile.left_bottom() + Vec2::new(0.0, 2.0))
            .show(ui.ctx(), |ui| {
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    ui.set_min_width(tile.width() * 2.2);
                    flat_entries(ui);
                    for id in ids {
                        let Some(c) = commands::find(id) else {
                            continue;
                        };
                        if *id == "view.reset" {
                            ui.separator();
                        }
                        let icon = crate::ui::svg_icons::for_command(c.id);
                        let entry = crate::ui::svg_icons::menu_entry(ui.ctx(), icon, c.label()).selected(c.id == last);
                        if ui.add(entry).clicked() {
                            chosen = Some(c.id);
                        }
                    }
                });
            });
        let outside_click = ui.ctx().input(|i| i.pointer.any_click())
            && !area.response.contains_pointer()
            && !clicked;
        if chosen.is_some() || outside_click {
            open = false;
        }
    }
    ui.ctx().memory_mut(|m| {
        m.data.insert_temp(open_key, open);
        if let Some(id) = chosen.filter(|id| *id != "view.reset") {
            m.data.insert_temp(last_key, id.to_string());
        }
    });
    chosen
}

/// M60 — one button-sized tile showing the tessellation preset; the list
/// holds Grob / Mittel / Fein and the free tolerance (applies to the next
/// import). Returns (chosen preset command, changed free tolerance).
fn tess_dropdown(
    ui: &mut egui::Ui,
    group: Rect,
    x: &mut f32,
    title: &str,
    ids: &[&'static str],
    state: &AppState,
) -> (Option<&'static str>, Option<f64>) {
    use crate::cad::tessellation::TessellationQuality as Q;
    let open_key = egui::Id::new("tess_dropdown_open");
    let current = state.tessellation_quality;
    let short = match current {
        Q::Coarse => t!("toolbar.tess_coarse"),
        Q::Medium => t!("toolbar.tess_medium"),
        Q::Fine => t!("toolbar.tess_fine"),
        Q::Custom(_) => t!("toolbar.tess_custom"),
    };
    let (clicked, tile) = chrome::ribbon_dropdown_section(
        ui,
        group,
        x,
        title,
        IconKind::Tess,
        Some(crate::ui::svg_icons::TESSELLATION),
        short,
        t!("toolbar.tess_tip"),
    );
    let mut open = ui
        .ctx()
        .memory(|m| m.data.get_temp::<bool>(open_key))
        .unwrap_or(false);
    if clicked {
        open = !open;
    }
    let mut chosen = None;
    let mut tol_changed = None;
    if open {
        let mut tol = state.tessellation_tolerance;
        let area = egui::Area::new(open_key)
            .order(egui::Order::Foreground)
            .fixed_pos(tile.left_bottom() + Vec2::new(0.0, 2.0))
            .show(ui.ctx(), |ui| {
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    ui.set_min_width(tile.width() * 3.2);
                    for id in ids {
                        let Some(c) = commands::find(id) else {
                            continue;
                        };
                        let selected = matches!(
                            (*id, current),
                            ("tess.coarse", Q::Coarse)
                                | ("tess.medium", Q::Medium)
                                | ("tess.fine", Q::Fine)
                        );
                        if ui.selectable_label(selected, c.label()).clicked() {
                            chosen = Some(c.id);
                        }
                    }
                    ui.separator();
                    if ui
                        .add(
                            egui::Slider::new(&mut tol, 0.005..=2.0)
                                .text(t!("toolbar.tolerance_mm"))
                                .logarithmic(true),
                        )
                        .changed()
                    {
                        tol_changed = Some(tol);
                    }
                    ui.label(
                        egui::RichText::new(t!("toolbar.next_import"))
                            .small()
                            .weak(),
                    );
                });
            });
        let outside_click = ui.ctx().input(|i| i.pointer.any_click())
            && !area.response.contains_pointer()
            && !clicked;
        if chosen.is_some() || outside_click {
            open = false;
        }
    }
    ui.ctx().memory_mut(|m| m.data.insert_temp(open_key, open));
    (chosen, tol_changed)
}

fn flat_entries(ui: &mut egui::Ui) {
    let w = &mut ui.visuals_mut().widgets.inactive;
    w.weak_bg_fill = egui::Color32::TRANSPARENT;
    w.bg_stroke = egui::Stroke::NONE;
}

pub enum MenuAnchor {
    Left(f32),
    Right(f32),
}

/// Title-bar popup menu built from command ids; returns the chosen id.
fn show_menu_popup(
    ctx: &egui::Context,
    state: &AppState,
    importing: bool,
    mem_key: &'static str,
    ids: &[&'static str],
    anchor: MenuAnchor,
    just_opened: bool,
) -> Option<&'static str> {
    let mut open = ctx.memory(|m| {
        m.data
            .get_temp::<bool>(egui::Id::new(mem_key))
            .unwrap_or(false)
    });
    if !open {
        return None;
    }
    let mut chosen = None;
    let mut close = false;
    // A real dropdown: menu frame, flat full-width entries, shortcut right.
    let mut area = egui::Area::new(egui::Id::new(mem_key))
        .order(egui::Order::Foreground)
        .interactable(true);
    area = match anchor {
        MenuAnchor::Left(x) => area.fixed_pos(egui::pos2(x, metrics::APP_BAR + 2.0)),
        MenuAnchor::Right(dx) => area.anchor(
            egui::Align2::RIGHT_TOP,
            egui::vec2(-dx, metrics::APP_BAR + 2.0),
        ),
    };
    let resp = area.show(ctx, |ui| {
        egui::Frame::menu(ui.style()).show(ui, |ui| {
            ui.set_min_width(220.0);
            ui.spacing_mut().button_padding = egui::vec2(8.0, 4.0);
            ui.spacing_mut().item_spacing.y = 1.0;
            // Menu look: entries without a frame at rest; under the pointer
            // the theme's hover colours (theme::apply).
            flat_entries(ui);
            ui.with_layout(egui::Layout::top_down_justified(egui::Align::LEFT), |ui| {
                for id in ids {
                    let Some(c) = commands::find(id) else {
                        continue;
                    };
                    if *id == "app.quit" {
                        ui.separator();
                    }
                    let avail = (c.available)(state, importing);
                    let mut btn = crate::ui::svg_icons::menu_entry(ui.ctx(), crate::ui::svg_icons::for_command(c.id), c.label());
                    if let Some(k) = c.key() {
                        btn = btn.shortcut_text(k);
                    }
                    let resp = ui.add_enabled(avail.is_ok(), btn);
                    let resp = match avail {
                        Err(why) => resp.on_disabled_hover_text(why),
                        Ok(()) => resp,
                    };
                    if resp.clicked() {
                        chosen = Some(c.id);
                        close = true;
                    }
                }
            });
        });
    });
    // The click that opened the menu lies outside it: not a close click.
    let outside_click = ctx.input(|i| i.pointer.any_click())
        && !ctx
            .pointer_interact_pos()
            .is_some_and(|p| resp.response.rect.contains(p));
    if (!just_opened && outside_click) || ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        close = true;
    }
    if close {
        open = false;
    }
    ctx.memory_mut(|m| m.data.insert_temp(egui::Id::new(mem_key), open));
    chosen
}

fn show_about_window(ctx: &egui::Context) {
    let mut about_open = ctx.memory(|m| {
        m.data
            .get_temp::<bool>(egui::Id::new("about_open"))
            .unwrap_or(false)
    });
    if about_open {
        egui::Window::new(t!("toolbar.about_title"))
            .id(egui::Id::new("about_window"))
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .open(&mut about_open)
            .show(ctx, |ui| {
                // The app logo (the AppImage icon is rendered from it).
                ui.horizontal(|ui| {
                    crate::ui::svg_icons::row_icon(ui, crate::ui::svg_icons::APP_LOGO, 72.0, 1.0);
                    ui.add_space(8.0);
                    ui.vertical(|ui| {
                        ui.heading(crate::app::build_info::APP_NAME);
                        ui.label(format!("Version {}", crate::app::build_info::version()));
                        ui.label(format!("Build {}", crate::app::build_info::build_label()));
                    });
                });
                ui.add_space(4.0);
                ui.label(t!("toolbar.about_tagline"));
                ui.label("OCCT · wgpu · egui");
                ui.label(t!("toolbar.about_author"));
                ui.add_space(4.0);
                ui.scope(|ui| {
                    ui.set_max_width(420.0);
                    ui.add(egui::Label::new(t!("toolbar.about_story")).wrap());
                });
                ui.add_space(4.0);
                coffee(ui);
                ui.add_space(4.0);
                // Where the AppImage is downloaded (the latest release).
                let releases = format!("https://github.com/{}/releases/latest", crate::app::updater::REPO);
                ui.horizontal(|ui| {
                    ui.label(t!("toolbar.about_download"));
                    ui.hyperlink_to(format!("github.com/{}", crate::app::updater::REPO), releases);
                });
                ui.separator();
                ui.label(t!("toolbar.about_controls"));
                ui.label(t!("toolbar.about_search"));
                ui.separator();
                third_party(ui);
                ui.separator();
                own_risk(ui);
            });
        ctx.memory_mut(|m| m.data.insert_temp(egui::Id::new("about_open"), about_open));
    }
}

/// The coffee: a small cup, the sentence, the link.
fn coffee(ui: &mut egui::Ui) {
    ui.horizontal(|ui| {
        crate::ui::svg_icons::row_icon(ui, "coffee", 22.0, 1.0);
        ui.label(egui::RichText::new(t!("toolbar.about_coffee")).strong());
        ui.hyperlink_to("ko-fi.com/gerrylenz", "https://ko-fi.com/gerrylenz");
    });
}

/// „Benutzung auf eigene Gefahr“ and what to check, as in the README.
fn own_risk(ui: &mut egui::Ui) {
    ui.scope(|ui| {
        ui.set_max_width(460.0);
        ui.label(egui::RichText::new(t!("risk.title")).strong().color(theme::tokens().warning));
        ui.add(egui::Label::new(t!("risk.text")).wrap());
    });
}

/// About: the third-party components and their licenses (as in the README).
fn third_party(ui: &mut egui::Ui) {
    let rows = [
        (t!("toolbar.tp_occt"), t!("toolbar.tp_occt_license"), t!("toolbar.tp_occt_note")),
        (t!("toolbar.tp_clipper"), "BSL-1.0", t!("toolbar.tp_clipper_note")),
        (t!("toolbar.tp_fonts"), "OFL-1.1, Ubuntu Font Licence", t!("toolbar.tp_embedded")),
        (t!("toolbar.tp_icons"), t!("toolbar.tp_icons_license"), t!("toolbar.tp_icons_note")),
        (t!("toolbar.tp_boa"), t!("toolbar.tp_boa_license"), t!("toolbar.tp_linked")),
        (t!("toolbar.tp_roots"), "CDLA-Permissive-2.0", t!("toolbar.tp_embedded")),
        (t!("toolbar.tp_crates"), "MIT, Apache-2.0, Zlib, BSD, ISC, Unicode-3.0, CC0", t!("toolbar.tp_crates_note")),
    ];
    egui::CollapsingHeader::new(egui::RichText::new(t!("toolbar.tp_title")).strong())
        .id_salt("about_third_party")
        .default_open(false)
        .show(ui, |ui| {
            let cell = |ui: &mut egui::Ui, w: f32, text: egui::RichText| {
                ui.scope(|ui| {
                    ui.set_max_width(w);
                    ui.add(egui::Label::new(text).wrap());
                });
            };
            egui::Grid::new("about_third_party_grid").num_columns(3).spacing([14.0, 6.0]).striped(true).show(ui, |ui| {
                for head in [t!("toolbar.tp_component"), t!("toolbar.tp_license"), t!("toolbar.tp_note")] {
                    ui.label(egui::RichText::new(head).strong());
                }
                ui.end_row();
                for (name, license, note) in rows {
                    cell(ui, 260.0, egui::RichText::new(name));
                    cell(ui, 150.0, egui::RichText::new(license));
                    cell(ui, 170.0, egui::RichText::new(note).weak());
                    ui.end_row();
                }
            });
            let readme = format!("https://github.com/{}/blob/main/{}", crate::app::updater::REPO, t!("toolbar.tp_readme_file"));
            ui.hyperlink_to(t!("toolbar.tp_readme"), readme);
        });
}

fn show_shortcuts_window(ctx: &egui::Context) {
    let mut shortcuts_open = ctx.memory(|m| {
        m.data
            .get_temp::<bool>(egui::Id::new("shortcuts_open"))
            .unwrap_or(false)
    });
    if shortcuts_open {
        egui::Window::new(t!("toolbar.shortcuts_title"))
            .id(egui::Id::new("shortcuts_window"))
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .open(&mut shortcuts_open)
            .show(ctx, |ui| {
                ui.label(t!("toolbar.shortcuts_intro"));
                ui.separator();
                ui.monospace(t!("toolbar.key_undo"));
                ui.monospace(t!("toolbar.key_redo"));
                ui.monospace(t!("toolbar.key_space"));
                ui.monospace(t!("toolbar.key_home"));
                ui.monospace(t!("toolbar.key_end"));
                ui.monospace(t!("toolbar.key_arrows"));
                ui.monospace(t!("toolbar.key_stops"));
                ui.monospace(t!("toolbar.key_tools"));
            });
        ctx.memory_mut(|m| {
            m.data
                .insert_temp(egui::Id::new("shortcuts_open"), shortcuts_open)
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The title bar names the stock's material, under the plasma the active
    /// line of the cut chart, and nothing without a part.
    #[test]
    fn the_title_bar_names_the_material() {
        use crate::cam::tool_library::Material;
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        assert_eq!(title_material(&s), None);
        let step = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/box.step");
        let (doc, scene) = crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new())
            .import(std::path::Path::new(step), 0.2)
            .expect("import box");
        s.replace_model(doc, scene);
        s.set_workpiece_material(Material::Wood);
        assert_eq!(title_material(&s).as_deref(), Some(Material::Wood.label()));
        let machine = &mut s.cam.tool_library.machine;
        machine.process = crate::cam::plasma::MachineProcess::Plasma;
        let mut line = crate::cam::plasma::PlasmaMaterial::example();
        line.name = "S235 3 mm".into();
        machine.plasma.materials.push(line);
        machine.plasma.active = machine.plasma.materials.len() - 1;
        assert_eq!(title_material(&s).as_deref(), Some("S235 3 mm"));

        // Painted behind the name and left of the help button, also behind a
        // name far too long for the bar.
        for (file, width) in [("box.step".to_string(), 1600.0), (format!("{}.step", "long_name_".repeat(40)), 1100.0)] {
            s.last_path = Some(PathBuf::from(&file));
            let ctx = egui::Context::default();
            theme::apply(&ctx);
            let full = Rect::from_min_size(Pos2::ZERO, Vec2::new(width, 800.0));
            let input = || egui::RawInput { screen_rect: Some(full), ..Default::default() };
            let mut texts = Vec::new();
            for _ in 0..2 {
                let out = ctx.run(input(), |ctx| {
                    let bar = Rect::from_min_size(Pos2::ZERO, Vec2::new(width, 40.0));
                    let card = Rect::from_min_size(Pos2::new(8.0, 48.0), Vec2::new(width - 16.0, 110.0));
                    show(ctx, &mut s, false, bar, card, full);
                });
                texts = out
                    .shapes
                    .iter()
                    .filter_map(|c| match &c.shape {
                        egui::Shape::Text(t) => Some((t.galley.job.text.clone(), t.visual_bounding_rect())),
                        _ => None,
                    })
                    .collect();
            }
            let rect = |text: &str| texts.iter().find(|(t, _)| t == text).unwrap_or_else(|| panic!("{text} not painted")).1;
            let (name, material) = (rect(&file), rect("S235 3 mm"));
            assert!(material.left() > name.right() + 12.0, "{name:?} {material:?}");
            let controls = 3.0 * crate::ui::title_bar::CONTROL_W;
            assert!(material.right() < width - controls - 44.0, "{material:?}");
        }
    }

    /// A material chosen in the title bar becomes the stock's material in
    /// one undo step; under the plasma it makes that cut chart line active.
    #[test]
    fn the_title_bar_changes_the_material() {
        use crate::cam::tool_library::Material;
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        let step = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/box.step");
        let (doc, scene) = crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new())
            .import(std::path::Path::new(step), 0.2)
            .expect("import box");
        s.replace_model(doc, scene);
        s.set_workpiece_material(Material::Wood);
        apply_title_pick(&mut s, TitlePick::Stock(Material::Aluminum));
        assert_eq!(s.cam.library_material, Material::Aluminum);
        assert_eq!(s.tool_table.material, Material::Aluminum);
        assert_eq!(title_material(&s).as_deref(), Some(Material::Aluminum.label()));
        s.undo();
        assert_eq!(s.cam.library_material, Material::Wood);

        let machine = &mut s.cam.tool_library.machine;
        machine.process = crate::cam::plasma::MachineProcess::Plasma;
        for name in ["S235 3 mm", "S235 6 mm"] {
            let mut line = crate::cam::plasma::PlasmaMaterial::example();
            line.name = name.into();
            machine.plasma.materials.push(line);
        }
        let last = machine.plasma.materials.len() - 1;
        machine.plasma.active = last - 1;
        apply_title_pick(&mut s, TitlePick::PlasmaLine(last));
        assert_eq!(title_material(&s).as_deref(), Some("S235 6 mm"));
    }

    /// Tiles wider than the band: the wheel over the band and the arrows
    /// move them, never past either end; a band with room does not scroll.
    #[test]
    fn a_full_ribbon_scrolls_its_tiles() {
        let mut s = AppState::new();
        s.ribbon_tab = RibbonTab::Planen;
        let ctx = egui::Context::default();
        theme::apply(&ctx);
        let id = RibbonScroll::id(RibbonTab::Planen);
        let frame = |s: &mut AppState, w: f32, events: Vec<egui::Event>| {
            let full = Rect::from_min_size(Pos2::ZERO, Vec2::new(w + 20.0, 800.0));
            let _ = ctx.run(egui::RawInput { screen_rect: Some(full), events, ..Default::default() }, |ctx| {
                let bar = Rect::from_min_size(Pos2::ZERO, Vec2::new(w + 20.0, 40.0));
                let card = Rect::from_min_size(Pos2::new(8.0, 48.0), Vec2::new(w, 110.0));
                show(ctx, s, false, bar, card, full);
            });
            ctx.memory(|m| m.data.get_temp::<(f32, f32)>(id)).unwrap()
        };
        let over = egui::Pos2::new(400.0, 48.0 + metrics::TAB_ROW + 30.0);
        let wheel = |dy: f32| {
            vec![
                egui::Event::PointerMoved(over),
                egui::Event::MouseWheel { unit: egui::MouseWheelUnit::Point, delta: Vec2::new(0.0, dy), modifiers: Default::default() },
            ]
        };
        // Room enough: no scrolling, whatever the wheel does.
        frame(&mut s, 2600.0, vec![]);
        for _ in 0..10 {
            assert_eq!(frame(&mut s, 2600.0, wheel(-200.0)).0, 0.0);
        }
        // Narrow: the wheel moves the tiles, up to their end and back.
        let (_, width) = frame(&mut s, 700.0, vec![]);
        assert!(width > 700.0, "the Planen tab needs more than 700 px: {width}");
        let mut off = 0.0;
        for _ in 0..40 {
            off = frame(&mut s, 700.0, wheel(-400.0)).0;
        }
        // At the end it stops: the last tiles stay in view.
        assert!(off > 0.0 && off < width - 500.0, "offset {off} of {width}");
        assert_eq!(frame(&mut s, 700.0, wheel(-400.0)).0, off);
        for _ in 0..40 {
            off = frame(&mut s, 700.0, wheel(400.0)).0;
        }
        assert_eq!(off, 0.0);
        // The right arrow moves them too.
        let arrow = egui::Pos2::new(8.0 + 700.0 - 4.0 - SCROLL_ARROW_W / 2.0, over.y);
        let click = vec![
            egui::Event::PointerMoved(arrow),
            egui::Event::PointerButton { pos: arrow, button: egui::PointerButton::Primary, pressed: true, modifiers: Default::default() },
            egui::Event::PointerButton { pos: arrow, button: egui::PointerButton::Primary, pressed: false, modifiers: Default::default() },
        ];
        frame(&mut s, 700.0, vec![egui::Event::PointerMoved(arrow)]);
        assert!(frame(&mut s, 700.0, click).0 > 0.0);
    }

    /// A command taken off the ribbon is no tile any more; the menu of its
    /// group (opened from the group's title) still lists it.
    #[test]
    fn unpinned_commands_stand_only_in_their_group_menu() {
        let mut s = AppState::new();
        s.ribbon_tab = RibbonTab::Planen;
        let ctx = egui::Context::default();
        theme::apply(&ctx);
        let full = Rect::from_min_size(Pos2::ZERO, Vec2::new(2400.0, 800.0));
        let paint = |s: &mut AppState| {
            let mut texts = Vec::new();
            for _ in 0..2 {
                let out = ctx.run(egui::RawInput { screen_rect: Some(full), ..Default::default() }, |ctx| {
                    let bar = Rect::from_min_size(Pos2::ZERO, Vec2::new(2400.0, 40.0));
                    let card = Rect::from_min_size(Pos2::new(8.0, 48.0), Vec2::new(2380.0, 110.0));
                    show(ctx, s, false, bar, card, full);
                });
                texts = out
                    .shapes
                    .iter()
                    .filter_map(|c| match &c.shape {
                        egui::Shape::Text(t) => Some(t.galley.job.text.clone()),
                        _ => None,
                    })
                    .collect::<Vec<_>>();
            }
            texts
        };
        let adaptive = crate::i18n::tr("cmd.strat.adaptive.short").to_string();
        assert!(paint(&mut s).contains(&adaptive), "a tile while pinned");
        s.ribbon_unpinned.insert("strat.adaptive".into());
        let texts = paint(&mut s);
        assert!(!texts.contains(&adaptive), "no tile once taken off");
        assert!(texts.contains(&crate::i18n::tr("cmd.strat.face.short").to_string()), "the others stay");
        let menu = egui::Id::new(("ribbon_group_menu", "toolbar.section.milling_2d", RibbonTab::Planen as u8));
        ctx.memory_mut(|m| m.data.insert_temp(menu, true));
        assert!(paint(&mut s).contains(&adaptive), "in the group menu");
        assert!(s.ribbon_unpinned.contains("strat.adaptive"), "the pin stays as set");
        // A group of two (Operation: anlegen, entfernen) has no menu: its
        // tiles stay, whatever is stored.
        ctx.memory_mut(|m| m.data.insert_temp(menu, false));
        s.ribbon_unpinned.insert("op.remove".into());
        assert!(paint(&mut s).contains(&crate::i18n::tr("cmd.op.remove.short").to_string()), "two tiles stay");
    }

    /// The stored order of a group: moves with hidden tiles between, commands
    /// new in the program, and those of the other process kept.
    #[test]
    fn ribbon_order_keeps_hidden_new_and_foreign_commands() {
        let mut o = RibbonOrder::default();
        let ids = ["a", "b", "c", "d"];
        assert_eq!(o.of("k", &ids), ids);
        // „b“ only in the menu: „d“ dropped before „c“ (gap 1 of a c d).
        o.moved("k", &ids, &["a", "c", "d"], 2, 1);
        assert_eq!(o.of("k", &ids), ["a", "b", "d", "c"]);
        // „a“ behind the last tile.
        o.moved("k", &["a", "b", "d", "c"], &["a", "d", "c"], 0, 3);
        assert_eq!(o.of("k", &ids), ["b", "d", "c", "a"]);
        // „n“ came with an update, behind „c“; „b“ is gone.
        assert_eq!(o.of("k", &["a", "c", "n", "d"]), ["d", "c", "n", "a"]);
        // Moved among other commands: these keep their order.
        o.moved("k", &["x", "y"], &["x", "y"], 0, 2);
        assert_eq!(o.of("k", &["x", "y"]), ["y", "x"]);
        assert_eq!(o.of("k", &ids), ["b", "d", "c", "a"]);
        assert_eq!(o.of("other", &ids), ids);
    }

    /// A tile dragged with the mouse stands at its new place in its group,
    /// also one whose command is not available, and never leaves the group;
    /// Esc and a click move nothing; the group's menu resets the order.
    #[test]
    fn a_tile_is_dragged_within_its_group() {
        let mut s = AppState::new();
        s.ribbon_tab = RibbonTab::Planen;
        let ctx = egui::Context::default();
        theme::apply(&ctx);
        let time = std::cell::Cell::new(0.0);
        let frame = |s: &mut AppState, events: Vec<egui::Event>| {
            time.set(time.get() + 0.05);
            let full = Rect::from_min_size(Pos2::ZERO, Vec2::new(2400.0, 800.0));
            let out = ctx.run(egui::RawInput { screen_rect: Some(full), time: Some(time.get()), events, ..Default::default() }, |ctx| {
                let bar = Rect::from_min_size(Pos2::ZERO, Vec2::new(2400.0, 40.0));
                let card = Rect::from_min_size(Pos2::new(8.0, 48.0), Vec2::new(2380.0, 110.0));
                show(ctx, s, false, bar, card, full);
            });
            out.shapes
                .iter()
                .filter_map(|c| match &c.shape {
                    egui::Shape::Text(t) => Some((t.galley.job.text.clone(), t.pos + t.galley.rect.center().to_vec2())),
                    _ => None,
                })
                .collect::<Vec<_>>()
        };
        let short = |id: &str| commands::find(id).unwrap().short().to_string();
        let group = ["strat.face", "strat.stock", "strat.adaptive", "strat.pocket", "strat.slot", "strat.contour"];
        let at = |s: &mut AppState, id: &str| {
            let (t, want) = (frame(s, vec![]), short(id));
            t.iter().find(|(x, _)| *x == want).unwrap_or_else(|| panic!("{want} not shown")).1
        };
        let shown = |s: &mut AppState, ids: &[&'static str]| {
            let mut v: Vec<_> = ids.iter().map(|id| (at(s, id).x, *id)).collect();
            v.sort_by(|a, b| a.0.total_cmp(&b.0));
            v.into_iter().map(|p| p.1).collect::<Vec<_>>()
        };
        let button = |pos, pressed| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
        let drag = |s: &mut AppState, from: Pos2, to: Pos2, esc: bool| {
            frame(s, vec![egui::Event::PointerMoved(from)]);
            frame(s, vec![button(from, true)]);
            for k in 1..=4 {
                frame(s, vec![egui::Event::PointerMoved(from + (to - from) * (k as f32 / 4.0))]);
            }
            if esc {
                frame(s, vec![egui::Event::Key { key: egui::Key::Escape, physical_key: None, pressed: true, repeat: false, modifiers: Default::default() }]);
            }
            frame(s, vec![button(to, false)]);
            frame(s, vec![egui::Event::PointerMoved(Pos2::new(1200.0, 600.0))]);
        };
        // The first frame only measures.
        frame(&mut s, vec![]);
        assert_eq!(shown(&mut s, &group), group);
        // (No part loaded: the strategies are not available.)
        let (face, slot) = (at(&mut s, "strat.face"), at(&mut s, "strat.slot"));
        drag(&mut s, face, slot, true);
        assert_eq!(shown(&mut s, &group), group, "Esc");
        drag(&mut s, face, face, false);
        assert_eq!(shown(&mut s, &group), group, "a click");
        assert_eq!(s.ribbon_order, RibbonOrder::default());
        drag(&mut s, face, slot, false);
        let new = ["strat.stock", "strat.adaptive", "strat.pocket", "strat.slot", "strat.face", "strat.contour"];
        assert_eq!(shown(&mut s, &group), new);
        // To the left, and far past the group's end: first in its own group.
        let slot = at(&mut s, "strat.slot");
        drag(&mut s, slot, Pos2::new(10.0, 700.0), false);
        let new = ["strat.slot", "strat.stock", "strat.adaptive", "strat.pocket", "strat.face", "strat.contour"];
        assert_eq!(shown(&mut s, &group), new);
        let holes = ["strat.center", "strat.drill", "strat.ream", "strat.thread", "strat.tap", "strat.chamfer"];
        assert_eq!(shown(&mut s, &holes), holes);
        // Kept over a restart as the settings store it.
        let text = serde_json::to_string(&s.ribbon_order).unwrap();
        assert_eq!(serde_json::from_str::<RibbonOrder>(&text).unwrap(), s.ribbon_order);
        // The menu of the group: back to the program's order.
        let menu = egui::Id::new(("ribbon_group_menu", "toolbar.section.milling_2d", RibbonTab::Planen as u8));
        ctx.memory_mut(|m| m.data.insert_temp(menu, true));
        frame(&mut s, vec![]);
        let reset = frame(&mut s, vec![]).into_iter().find(|(t, _)| t == t!("toolbar.order_reset")).expect("reset in the menu").1;
        drag(&mut s, reset, reset, false);
        ctx.memory_mut(|m| m.data.insert_temp(menu, false));
        assert_eq!(shown(&mut s, &group), group);
    }

    /// Every tile caption fits its tile with a margin to the next one, every
    /// section title its section, in every language.
    #[test]
    fn ribbon_captions_fit_their_tiles() {
        const MARGIN: f32 = 3.0;
        let ctx = egui::Context::default();
        theme::apply(&ctx);
        let _ = ctx.run(egui::RawInput::default(), |_| {});
        let width = |text: &str| {
            ctx.fonts(|f| f.layout_no_wrap(text.to_string(), FontId::proportional(metrics::FONT_CAPTION), egui::Color32::WHITE).size().x)
        };
        let mut tabs = RibbonTab::ALL.to_vec();
        tabs.push(RibbonTab::Operation);
        let mut wide = Vec::new();
        for lang in [crate::i18n::Lang::De, crate::i18n::Lang::En] {
            let texts = crate::i18n::table(lang);
            let mut check = |key: &str, room: f32| {
                let text = texts.get(key).unwrap_or_else(|| panic!("{key} missing"));
                let w = width(text);
                if w > room {
                    wide.push(format!("{} {key} {text:?}: {w:.1} of {room:.1}", lang.code()));
                }
            };
            for tab in &tabs {
                for (title, ids) in [ribbon_layout(*tab), plasma_ribbon_layout(*tab), laser_ribbon_layout(*tab)].concat() {
                    let one_tile = [ORIENTATION_SECTION, TESS_SECTION, CHUCK_SECTION].contains(&title);
                    let n = if one_tile { 1.0 } else { ids.len() as f32 };
                    check(title, (metrics::TILE_W + metrics::TILE_GAP) * n - metrics::TILE_GAP + 8.0);
                    for id in ids {
                        check(&format!("cmd.{id}.short"), metrics::TILE_W - 2.0 * MARGIN);
                    }
                }
            }
            for key in ["plasma.short_milling", "plasma.short_plasma"] {
                check(key, MODE_W - 14.0);
            }
        }
        assert!(wide.is_empty(), "too wide:\n{}", wide.join("\n"));
    }
}

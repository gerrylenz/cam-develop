//! Setup window: machine, holder, limits, clamping, display and diagnosis —
//! everything that is not needed to play a path.

use crate::i18n::units::UnitField;
use crate::app::state::AppState;
use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryConfig};
use crate::cam::tool_library::MachineClass;
use crate::ui::chrome::{self, IconKind};
use crate::ui::tips::Tip as _;
use eframe::egui;
use glam::DVec3;

type Body = fn(&mut egui::Ui, &mut AppState);

/// One page of the setup window: title (a text key, also the key of
/// [`open_section`]), subtitle (a text key), navigation icon, contents.
struct Page {
    title: &'static str,
    subtitle: &'static str,
    icon: IconKind,
    body: Body,
}

/// Navigation of the setup window, in groups (as the operation window).
const GROUPS: &[(&str, &[Page])] = &[
    (
        "setup.group.machine",
        &[
            Page { title: "setup.page.machine", subtitle: "setup.page.machine_sub", icon: IconKind::Machine, body: machine },
            Page { title: "setup.page.plasma", subtitle: "setup.page.plasma_sub", icon: IconKind::StratContour, body: plasma },
            Page { title: "setup.page.laser", subtitle: "setup.page.laser_sub", icon: IconKind::StratContour, body: laser },
            Page { title: "setup.page.holder", subtitle: "setup.page.holder_sub", icon: IconKind::Tool, body: holder },
            Page { title: "setup.page.soft_limits", subtitle: "setup.page.soft_limits_sub", icon: IconKind::Grid, body: soft_limits },
            Page { title: "setup.page.safety", subtitle: "setup.page.safety_sub", icon: IconKind::View, body: safety },
        ],
    ),
    (
        "setup.group.workpiece",
        &[
            Page { title: "setup.page.clamping", subtitle: "setup.page.clamping_sub", icon: IconKind::Stock, body: clamping },
            Page { title: "setup.page.wcs", subtitle: "setup.page.wcs_sub", icon: IconKind::Wcs, body: wcs_origin },
            Page { title: "setup.page.import", subtitle: "setup.page.import_sub", icon: IconKind::Stock, body: import_placement },
        ],
    ),
    (
        "setup.group.view",
        &[
            Page { title: "setup.page.view", subtitle: "setup.page.view_sub", icon: IconKind::Shaded, body: view },
            Page { title: "setup.page.raster", subtitle: "setup.page.raster_sub", icon: IconKind::Tess, body: raster },
            Page { title: "setup.page.diagnosis", subtitle: "setup.page.diagnosis_sub", icon: IconKind::Scan, body: diagnosis },
            Page { title: "setup.page.rest", subtitle: "setup.page.rest_sub", icon: IconKind::Export, body: rest_material },
            Page { title: "setup.page.language", subtitle: "setup.page.language_sub", icon: IconKind::Help, body: language },
            Page { title: "setup.page.update", subtitle: "setup.page.update_sub", icon: IconKind::Export, body: updates },
        ],
    ),
];

const WIN_W: f32 = 920.0;
fn win_h() -> f32 {
    #[cfg(test)]
    return crate::ui::tips::audit::height(620.0);
    #[cfg(not(test))]
    620.0
}
const NAV_W: f32 = 196.0;

fn page_key() -> egui::Id {
    egui::Id::new("setup_window_page")
}

fn search_key() -> egui::Id {
    egui::Id::new("setup_window_search_text")
}

fn pages() -> impl Iterator<Item = &'static Page> {
    GROUPS.iter().flat_map(|(_, p)| p.iter())
}

fn matches(p: &Page, q: &str) -> bool {
    let q = q.trim().to_lowercase();
    q.is_empty()
        || crate::i18n::tr(p.title).to_lowercase().contains(&q)
        || crate::i18n::tr(p.subtitle).to_lowercase().contains(&q)
}

/// The settings of a page in a framed card (as the operation window).
fn page_card(ui: &mut egui::Ui, p: &Page, state: &mut AppState) {
    let t = crate::ui::theme::tokens();
    let w = ui.available_width();
    egui::Frame::new()
        .stroke(egui::Stroke::new(1.0_f32, t.border))
        .corner_radius(egui::CornerRadius::same(6))
        .inner_margin(egui::Margin::same(12))
        .show(ui, |ui| {
            ui.set_width(w - 26.0);
            let (before, said) = (path_inputs(state), state.status.clone());
            (p.body)(ui, state);
            if path_inputs(state) != before {
                // What the page just said stays in front.
                let now = (state.status != said).then(|| state.status.clone());
                paths_outdated(state);
                if let Some(now) = now.filter(|n| *n != state.status) {
                    state.status = format!("{now} · {}", state.status);
                }
            }
        });
    ui.add_space(8.0);
}

/// What of the setup the toolpaths are made with: the axes and chuck, the
/// spindle and the default holder (tool choice, holder clearance), the
/// process and the plasma chart, the safety distances.
fn path_inputs(state: &AppState) -> String {
    let c = &state.cam;
    let m = &c.tool_library.machine;
    serde_json::to_string(&(
        &m.kinematics,
        (&m.spindle_mount, m.spindle_housing_d, m.spindle_nose_len, m.spindle_housing_len),
        &c.tool_library.default_holder,
        (&m.process, &m.plasma),
        (c.clearance_enabled, c.clearance_z, c.clearance_offset, c.entry_outside_clearance),
    ))
    .unwrap_or_default()
}

/// A setup change the paths were made without: every operation with a path
/// is marked outdated (Bahnen makes them anew).
pub(crate) fn paths_outdated(state: &mut AppState) {
    let ops: Vec<_> = state.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).map(|o| o.id).collect();
    let fresh = ops.iter().filter(|id| !state.cam.outdated_ops.contains(id)).count();
    state.cam.outdated_ops.extend(ops);
    if fresh > 0 {
        state.status = t!("setup.paths_outdated", n = fresh);
        state.meshes_dirty = true;
    }
}

fn page_head(ui: &mut egui::Ui, p: &Page) {
    ui.add_space(4.0);
    ui.label(egui::RichText::new(crate::i18n::tr(p.title)).size(20.0).strong());
    ui.label(egui::RichText::new(crate::i18n::tr(p.subtitle)).weak());
    ui.add_space(12.0);
}

pub fn show(ctx: &egui::Context, state: &mut AppState) {
    if !state.show_setup_window {
        return;
    }
    if let Some(key) = state.setup_open_page.take() {
        open_section(ctx, key);
    }
    let t = crate::ui::theme::tokens();
    let mut current: String = ctx
        .data(|d| d.get_temp::<String>(page_key()))
        .unwrap_or_else(|| GROUPS[0].1[0].title.to_string());
    let mut search: String = ctx.data(|d| d.get_temp::<String>(search_key())).unwrap_or_default();
    let search_id = egui::Id::new("setup_window_search");
    let mut open = true;
    let mut close = false;
    egui::Window::new(t!("setup.title"))
        .id(egui::Id::new("setup_window"))
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .movable(true)
        .default_pos(ctx.screen_rect().center() - egui::vec2(WIN_W * 0.5, win_h() * 0.5))
        .show(ctx, |ui| {
            ui.set_width(WIN_W);
            ui.set_max_width(WIN_W);
            ui.set_height(win_h());
            if ui.input(|i| i.modifiers.command && i.key_pressed(egui::Key::F)) {
                ui.memory_mut(|m| m.request_focus(search_id));
            }
            // —— Header ——
            ui.horizontal(|ui| {
                let (r, _) = ui.allocate_exact_size(egui::vec2(22.0, 22.0), egui::Sense::hover());
                chrome::paint_icon(ui.painter(), r, IconKind::Machine, t.accent);
                ui.label(egui::RichText::new(t!("setup.title")).strong().size(15.0));
                ui.add_space(12.0);
                presets(ui, state);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut search)
                            .id(search_id)
                            .hint_text(t!("setup.search_hint"))
                            .desired_width(220.0),
                    )
                    .tip(t!("setup.search_tip"));
                });
            });
            ui.separator();
            let body_h = win_h() - 92.0;
            ui.horizontal_top(|ui| {
                // —— Left navigation ——
                ui.allocate_ui_with_layout(
                    egui::vec2(NAV_W, body_h),
                    egui::Layout::top_down(egui::Align::Min),
                    |ui| {
                        ui.set_min_size(egui::vec2(NAV_W, body_h));
                        egui::ScrollArea::vertical()
                            .id_salt("setup_window_nav")
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                ui.set_width(NAV_W - 8.0);
                                let mut any = false;
                                for (group, pages) in GROUPS {
                                    let visible: Vec<&Page> = pages.iter().filter(|p| matches(p, &search)).collect();
                                    if visible.is_empty() {
                                        continue;
                                    }
                                    any = true;
                                    ui.add_space(6.0);
                                    ui.label(egui::RichText::new(crate::i18n::tr(group)).small().strong().color(t.text_dim));
                                    for p in visible {
                                        let active = current == p.title;
                                        let (r, resp) = ui.allocate_exact_size(
                                            egui::vec2(ui.available_width(), 28.0),
                                            egui::Sense::click(),
                                        );
                                        let fill = if active {
                                            t.accent_soft
                                        } else if resp.hovered() {
                                            t.hover
                                        } else {
                                            egui::Color32::TRANSPARENT
                                        };
                                        ui.painter().rect_filled(r, egui::CornerRadius::same(5), fill);
                                        let ir = egui::Rect::from_center_size(
                                            egui::pos2(r.left() + 16.0, r.center().y),
                                            egui::vec2(16.0, 16.0),
                                        );
                                        let col = if active { t.accent } else { t.text };
                                        chrome::paint_icon(ui.painter(), ir, p.icon, col);
                                        ui.painter().text(
                                            egui::pos2(r.left() + 32.0, r.center().y),
                                            egui::Align2::LEFT_CENTER,
                                            crate::i18n::tr(p.title),
                                            egui::FontId::proportional(13.0),
                                            col,
                                        );
                                        if resp.clicked() {
                                            current = p.title.to_string();
                                        }
                                    }
                                }
                                if !any {
                                    ui.label(egui::RichText::new(t!("setup.no_matches")).small().weak().italics());
                                }
                            });
                    },
                );
                ui.separator();
                // —— Right content ——
                let content_w = WIN_W - NAV_W - 24.0;
                ui.allocate_ui_with_layout(
                    egui::vec2(content_w, body_h),
                    egui::Layout::top_down(egui::Align::Min),
                    |ui| {
                        ui.set_min_size(egui::vec2(content_w, body_h));
                        ui.set_max_width(content_w);
                        let page = pages().find(|p| p.title == current).unwrap_or(&GROUPS[0].1[0]);
                        egui::ScrollArea::vertical()
                            .id_salt(("setup_window_page", page.title))
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                page_head(ui, page);
                                ui.set_max_width(content_w - 16.0);
                                page_card(ui, page, state);
                            });
                    },
                );
            });
            // —— Footer ——
            ui.separator();
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new(t!("setup.footer"))
                        .small()
                        .weak(),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let b = egui::Button::new(
                        egui::RichText::new(t!("common.close")).strong().color(egui::Color32::WHITE),
                    )
                    .fill(t.accent)
                    .min_size(egui::vec2(90.0, 26.0));
                    if ui.add(b).clicked() {
                        close = true;
                    }
                });
            });
        });
    ctx.data_mut(|d| {
        d.insert_temp(page_key(), current);
        d.insert_temp(search_key(), search);
    });
    state.show_setup_window = open && !close;
}

/// Every page one below the other, in the window's style (layout checks).
#[cfg(test)]
pub(crate) fn contents(ui: &mut egui::Ui, state: &mut AppState) {
    for p in pages() {
        page_head(ui, p);
        page_card(ui, p, state);
    }
}

#[cfg(test)]
pub(crate) fn page_keys() -> Vec<&'static str> {
    pages().map(|p| p.title).collect()
}

/// Shows the page with the text key `key` (e.g. `"setup.page.holder"`).
pub fn open_section(ctx: &egui::Context, key: &str) {
    if let Some(p) = pages().find(|p| p.title == key) {
        ctx.data_mut(|d| d.insert_temp(page_key(), p.title.to_string()));
    }
}

/// Library changed here: save it and refresh the tools of the session.
pub(crate) fn library_changed(state: &mut AppState) {
    if let Err(e) = state.cam.save_tool_library() {
        state.status = t!("setup.not_saved", error = e);
    }
    crate::ui::tool_table::sync_tools(state);
    // Process or table changed: the envelope's Z follows.
    state.cam.sync_work_envelope();
    // Plasma: the torch follows the active material (kerf, arc).
    if state.cam.is_plasma() {
        if let Err(e) = crate::app::commands::ensure_torch(state) {
            state.status = e;
        }
    }
    state.cam.refresh_machine_table(&mut state.scene);
    // The workpiece goes with the table (other size or process).
    if let Some(m) = state.follow_table() {
        state.status = m;
    }
    state.meshes_dirty = true;
}

/// A titled block of the machine page: frame, heading, two-column grid
/// (labels left-aligned, values right of them).
fn machine_block(ui: &mut egui::Ui, title: &str, id: &str, add: impl FnOnce(&mut egui::Ui)) {
    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.label(egui::RichText::new(title).strong());
        ui.add_space(6.0);
        // Rows well apart; a value and its note (inside a cell) a little.
        ui.spacing_mut().item_spacing.y = 5.0;
        crate::ui::tips::rows(ui, egui::Id::new((id, "tips")), |ui| {
            egui::Grid::new(id).num_columns(2).spacing([16.0, 14.0]).min_col_width(130.0).show(ui, add);
        });
    });
    ui.add_space(4.0);
}

/// Label of an optional value: indented under the setting it belongs to,
/// in the label column of its own row.
fn sub_label(ui: &mut egui::Ui, text: &str) -> egui::Response {
    ui.horizontal(|ui| {
        ui.add_space(14.0);
        ui.label(egui::RichText::new(format!("↳ {text}")).weak());
    })
    .response
}

/// A parameter's label with its tooltip, the text of `{key}_tip`.
/// It shows over the whole row.
fn param(ui: &mut egui::Ui, key: &str) {
    named(ui, crate::i18n::tr(key), tip(key));
}

/// A row's label with a tooltip of its own.
fn named(ui: &mut egui::Ui, label: &str, tip: &str) {
    crate::ui::tips::row_begins(ui, tip);
    ui.label(label);
}

/// [`sub_label`] with its tooltip, the text of `{key}_tip`.
fn sub_param(ui: &mut egui::Ui, key: &str) {
    sub_named(ui, crate::i18n::tr(key), tip(key));
}

/// [`named`] for an optional value.
fn sub_named(ui: &mut egui::Ui, label: &str, tip: &str) {
    crate::ui::tips::row_begins(ui, tip);
    sub_label(ui, label);
}

use crate::ui::tips::of as tip;

/// Chuck measures from the chuck STEP the machine uses (`own` empty: the
/// shipped one).
fn chuck_dims_for(own: &str) -> Result<(f64, f64, f64), String> {
    let path = crate::cam::machine::chuck_step_path(own).ok_or(t!("setup.chuck_step_missing"))?;
    crate::cam::machine::chuck_dims_from_model(&path)
}

/// The post scripts of the data folder, read again every few seconds (a
/// download or an own script shows up without a restart).
fn post_scripts() -> Vec<Result<crate::cam::nc_post::Script, (String, String)>> {
    use std::sync::Mutex;
    use std::time::{Duration, Instant};
    type Cache = Option<(Instant, Vec<Result<crate::cam::nc_post::Script, (String, String)>>)>;
    static CACHE: Mutex<Cache> = Mutex::new(None);
    let mut c = CACHE.lock().unwrap_or_else(|e| e.into_inner());
    if c.as_ref().is_none_or(|(t, _)| t.elapsed() > Duration::from_secs(3)) {
        *c = Some((Instant::now(), crate::cam::nc_post::list()));
    }
    c.as_ref().map(|(_, l)| l.clone()).unwrap_or_default()
}

/// The saved setups (cached; `fresh` reads the folder again).
fn preset_names(fresh: bool) -> Vec<String> {
    use std::sync::Mutex;
    use std::time::{Duration, Instant};
    static CACHE: Mutex<Option<(Instant, Vec<String>)>> = Mutex::new(None);
    let mut c = CACHE.lock().unwrap_or_else(|e| e.into_inner());
    if fresh || c.as_ref().is_none_or(|(t, _)| t.elapsed() > Duration::from_secs(3)) {
        let names = crate::app::setup_presets::dir().map(|d| crate::app::setup_presets::list(&d)).unwrap_or_default();
        *c = Some((Instant::now(), names));
    }
    c.as_ref().map(|(_, l)| l.clone()).unwrap_or_default()
}

fn name_edit_id() -> egui::Id {
    egui::Id::new("setup_preset_name")
}

/// Header: save the settings of the window under a name, load or delete a
/// saved setup.
fn presets(ui: &mut egui::Ui, state: &mut AppState) {
    use crate::app::setup_presets as sp;
    let chosen_id = egui::Id::new("setup_preset_chosen");
    let naming_id = egui::Id::new("setup_preset_naming");
    let delete_id = egui::Id::new("setup_preset_delete");
    // The setup last loaded or saved, from the program settings.
    let mut chosen: String = ui.data(|d| d.get_temp(chosen_id)).unwrap_or_else(|| state.setup_preset.clone());
    let mut naming: Option<String> = ui.data(|d| d.get_temp(naming_id)).unwrap_or(None);
    let mut confirm_delete: bool = ui.data(|d| d.get_temp(delete_id)).unwrap_or(false);
    let Some(dir) = sp::dir() else {
        note(ui, t!("setup.preset.no_folder"));
        return;
    };
    let mut fresh = false;
    if let Some(name) = naming.as_mut() {
        // Saving: the name, then save or cancel.
        let edit = ui.add(egui::TextEdit::singleline(name).id(name_edit_id()).hint_text(t!("setup.preset.name_hint")).desired_width(170.0));
        let error = sp::name_error(name);
        let replace = error.is_none() && sp::exists(&dir, name);
        let label = if replace { t!("setup.preset.replace") } else { t!("setup.preset.save") };
        let tip = match &error {
            Some(e) => e.clone(),
            None if replace => t!("setup.preset.replace_tip", name = name.trim()),
            None => t!("setup.preset.save_tip", name = name.trim(), dir = dir.display()),
        };
        let enter = edit.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
        let save = chrome::icon_button_enabled(ui, error.is_none(), "save", label).on_hover_text(tip).clicked() || (enter && error.is_none());
        if save {
            let n = name.trim().to_string();
            state.status = match sp::save(&dir, &n, &sp::SetupPreset::of(state)) {
                Ok(()) => t!("setup.preset.saved", name = n.as_str()),
                Err(e) => e,
            };
            state.setup_preset = n.clone();
            chosen = n;
            naming = None;
            fresh = true;
        } else if chrome::icon_button(ui, "close", t!("setup.preset.cancel")).clicked() || ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            naming = None;
        }
    } else {
        let names = preset_names(false);
        if !chosen.is_empty() && !names.contains(&chosen) {
            chosen.clear();
        }
        let before = chosen.clone();
        egui::ComboBox::from_id_salt("setup_preset_combo")
            .width(170.0)
            .selected_text(if chosen.is_empty() { t!("setup.preset.none").to_string() } else { chosen.clone() })
            .show_ui(ui, |ui| {
                if names.is_empty() {
                    ui.label(egui::RichText::new(t!("setup.preset.empty")).weak());
                }
                for n in &names {
                    ui.selectable_value(&mut chosen, n.clone(), n);
                }
            })
            .response
            .on_hover_text(t!("setup.preset.combo_tip"));
        if chosen != before {
            confirm_delete = false;
        }
        let any = !chosen.is_empty();
        if chrome::icon_button_enabled(ui, any, "import", t!("setup.preset.load"))
            .on_hover_text(t!("setup.preset.load_tip"))
            .clicked()
        {
            state.status = match sp::load(&dir, &chosen) {
                Ok(p) => {
                    let notes = p.apply(state);
                    state.setup_preset = chosen.clone();
                    let done = t!("setup.preset.loaded", name = chosen.as_str());
                    std::iter::once(done).chain(notes).collect::<Vec<_>>().join(" · ")
                }
                Err(e) => e,
            };
            confirm_delete = false;
        }
        if chrome::icon_button(ui, "save", t!("setup.preset.save_as"))
            .on_hover_text(t!("setup.preset.save_as_tip"))
            .clicked()
        {
            naming = Some(chosen.clone());
            ui.memory_mut(|m| m.request_focus(name_edit_id()));
            confirm_delete = false;
        }
        if confirm_delete {
            if chrome::icon_button(ui, "delete", &t!("setup.preset.delete_sure", name = chosen.as_str())).clicked() {
                state.status = match sp::delete(&dir, &chosen) {
                    Ok(()) => {
                        if state.setup_preset == chosen {
                            state.setup_preset.clear();
                        }
                        t!("setup.preset.deleted", name = chosen.as_str())
                    }
                    Err(e) => e,
                };
                chosen.clear();
                confirm_delete = false;
                fresh = true;
            } else if chrome::icon_button(ui, "close", t!("setup.preset.cancel")).clicked() {
                confirm_delete = false;
            }
        } else if chrome::icon_button_enabled(ui, any, "delete", t!("setup.preset.delete"))
            .on_hover_text(t!("setup.preset.delete_tip"))
            .clicked()
        {
            confirm_delete = true;
        }
    }
    if fresh {
        preset_names(true);
    }
    ui.data_mut(|d| {
        d.insert_temp(chosen_id, chosen);
        d.insert_temp(naming_id, naming);
        d.insert_temp(delete_id, confirm_delete);
    });
}

/// The settings a post script declares, folded below the control. A value
/// as the script has it is not kept, so a newer script's own value counts.
fn post_options(
    ui: &mut egui::Ui,
    script: &crate::cam::nc_post::Script,
    all: &mut std::collections::BTreeMap<String, crate::cam::nc_post::Options>,
) -> bool {
    use crate::cam::nc_post::PropertyKind;
    if script.properties.is_empty() {
        return false;
    }
    let mut changed = false;
    let mut own = all.get(&script.name).cloned().unwrap_or_default();
    egui::CollapsingHeader::new(t!("setup.post_options", name = &script.description)).id_salt(("post_options", &script.name)).show(ui, |ui| {
        for p in &script.properties {
            let mut v = p.chosen(&own);
            let before = v.clone();
            let title = p.title.get();
            let r = match p.kind {
                PropertyKind::Boolean => {
                    let mut on = v.as_bool().unwrap_or_default();
                    let r = ui.checkbox(&mut on, title);
                    v = on.into();
                    r
                }
                PropertyKind::Integer => {
                    ui.horizontal(|ui| {
                        let mut n = v.as_i64().unwrap_or_default();
                        ui.add(egui::DragValue::new(&mut n).range(p.min.unwrap_or(0)..=p.max.unwrap_or(i64::from(i32::MAX))));
                        v = n.into();
                        ui.label(title);
                    })
                    .response
                }
                PropertyKind::Enum => {
                    ui.horizontal(|ui| {
                        let id = v.as_str().unwrap_or_default().to_string();
                        let shown = p.values.iter().find(|c| c.id == id).map_or("", |c| c.title.get());
                        egui::ComboBox::from_id_salt(("post_option", &script.name, &p.id)).selected_text(shown).show_ui(ui, |ui| {
                            for c in &p.values {
                                if ui.selectable_label(c.id == id, c.title.get()).clicked() {
                                    v = c.id.clone().into();
                                }
                            }
                        });
                        ui.label(title);
                    })
                    .response
                }
            };
            if let Some(d) = &p.description {
                r.on_hover_text(d.get());
            }
            if v != before {
                if v == p.value {
                    own.remove(&p.id);
                } else {
                    own.insert(p.id.clone(), v);
                }
                changed = true;
            }
        }
        if !own.is_empty() && ui.button(t!("setup.post_options_reset")).clicked() {
            own.clear();
            changed = true;
        }
    });
    if changed {
        if own.is_empty() {
            all.remove(&script.name);
        } else {
            all.insert(script.name.clone(), own);
        }
    }
    changed
}

/// What a post script's control can do, in one line.
fn caps_note(c: &crate::cam::nc_post::Capabilities) -> String {
    let yes_no = |b: bool| if b { t!("setup.post_yes") } else { t!("setup.post_no") };
    let mut s = t!(
        "setup.post_caps",
        m6 = yes_no(c.m6),
        g43 = yes_no(c.length_offset),
        cycles = yes_no(c.drill_cycles),
        arcs = yes_no(c.arcs),
        tap = yes_no(c.rigid_tapping || c.floating_tapping),
        rotary = yes_no(c.rotary),
        sim = yes_no(c.simultaneous)
    );
    if c.max_line_length > 0 {
        s.push_str(&t!("setup.post_line", n = c.max_line_length));
    }
    s
}

fn note(ui: &mut egui::Ui, text: &str) {
    // Wrapped to the value column: a grid cell does not wrap by itself,
    // a long note would widen the window.
    let w = NOTE_W.min(ui.available_width().max(120.0));
    ui.scope(|ui| {
        ui.set_max_width(w);
        ui.add(egui::Label::new(egui::RichText::new(text).small().weak()).wrap());
    });
}

/// Width of the value column of a page's grid: the content beside the
/// navigation, less the frame, the label column (`machine_block`) and the
/// spacing.
const NOTE_W: f32 = WIN_W - NAV_W - 24.0 - 16.0 - 16.0 - 130.0 - 16.0 - 8.0;

fn language(ui: &mut egui::Ui, state: &mut AppState) {
    use crate::i18n::{self, Lang};
    machine_block(ui, t!("lang.name"), "setup_language_grid", |ui| {
        named(ui, t!("lang.choice"), t!("lang.choice_tip"));
        ui.horizontal_wrapped(|ui| {
            for lang in Lang::all() {
                if ui.radio(i18n::lang() == lang, lang.native_name()).clicked() && i18n::lang() != lang {
                    // The files are read again at every switch.
                    let lang = i18n::switch(lang);
                    state.status = match i18n::save(lang) {
                        Ok(()) => t!("lang.changed", lang = lang.native_name()),
                        Err(e) => t!("lang.not_saved", error = e),
                    };
                }
            }
        });
        ui.end_row();
        ui.label("");
        note(ui, t!("lang.note"));
        ui.end_row();
        param(ui, "lang.unit");
        ui.vertical(|ui| {
            use crate::i18n::units::{self, Unit};
            ui.horizontal(|ui| {
                for (u, label) in [(Unit::Mm, t!("lang.unit_mm")), (Unit::Inch, t!("lang.unit_inch"))] {
                    if ui.radio(units::unit() == u, label).clicked() && units::unit() != u {
                        units::set_unit(u);
                        state.status = match units::save(u) {
                            Ok(()) => t!("lang.unit_changed", unit = label),
                            Err(e) => t!("lang.not_saved", error = e),
                        };
                    }
                }
            });
            note(ui, t!("lang.unit_note"));
        });
        ui.end_row();
        param(ui, "lang.files");
        ui.vertical(|ui| {
            let dir = i18n::lang_dir();
            ui.horizontal_wrapped(|ui| {
                match &dir {
                    Some(d) => ui.monospace(d.display().to_string()),
                    None => ui.weak(t!("lang.no_folder")),
                };
            });
            ui.horizontal(|ui| {
                if ui.button(t!("lang.reload")).on_hover_text(t!("lang.reload_tip")).clicked() {
                    i18n::switch(i18n::lang());
                    state.status = t!("lang.reloaded", n = i18n::file_reports().len());
                }
                if ui.button(t!("lang.templates")).on_hover_text(t!("lang.templates_tip")).clicked() {
                    state.status = match i18n::save_templates() {
                        Ok(p) => t!("lang.templates_saved", path = p.display()),
                        Err(e) => t!("lang.templates_failed", error = e),
                    };
                }
            });
            for r in i18n::file_reports() {
                let line = match &r.error {
                    _ if r.bad_name => t!("lang.file_error", file = r.file, error = t!("lang.file_bad_name")),
                    Some(e) => t!("lang.file_error", file = r.file, error = e),
                    None if r.unknown + r.bad_placeholders > 0 => t!(
                        "lang.file_partly",
                        file = r.file,
                        n = r.used,
                        unknown = r.unknown,
                        bad = r.bad_placeholders
                    ),
                    None => t!("lang.file_ok", file = r.file, n = r.used),
                };
                note(ui, &line);
            }
            note(ui, t!("lang.files_note"));
        });
        ui.end_row();
    });
}

fn updates(ui: &mut egui::Ui, state: &mut AppState) {
    machine_block(ui, t!("update.setup_title"), "setup_update_grid", |ui| {
        named(ui, t!("update.setup_auto"), t!("update.setup_auto_tip"));
        ui.checkbox(&mut state.updater.auto_check, t!("update.setup_auto_check"));
        ui.end_row();
        ui.label("");
        note(ui, t!("update.setup_note"));
        ui.end_row();
        ui.label("");
        if ui.button(crate::i18n::tr("cmd.help.update.label")).clicked() {
            state.updater.check(ui.ctx(), false);
        }
        ui.end_row();
    });
}

fn machine(ui: &mut egui::Ui, state: &mut AppState) {
    let before = state.cam.tool_library.machine.clone();
    let table_size = state.cam.table_size();
    let m = &mut state.cam.tool_library.machine;
    let mut commit = false;
    let mut measuring_program = false;
    let value = |ui: &mut egui::Ui, v: &mut f64, lo: f64, hi: f64, suffix: &str, speed: f64| -> bool {
        let r = ui.add(egui::DragValue::new(v).range(lo..=hi).unit(suffix).speed(speed));
        r.drag_stopped() || r.lost_focus()
    };
    machine_block(ui, t!("setup.machine"), "setup_machine_grid", |ui| {
        param(ui, "setup.name");
        commit |= ui.add(egui::TextEdit::singleline(&mut m.name).desired_width(200.0)).lost_focus();
        ui.end_row();
    });
    machine_block(ui, t!("setup.spindle"), "setup_spindle_grid", |ui| {
        param(ui, "setup.speed");
        ui.horizontal(|ui| {
            commit |= value(ui, &mut m.spindle_rpm_min, 100.0, 60_000.0, t!("setup.rpm_suffix"), 10.0);
            ui.label(t!("setup.to"));
            commit |= value(ui, &mut m.spindle_rpm_max, 100.0, 60_000.0, t!("setup.rpm_suffix"), 10.0);
        });
        ui.end_row();
        param(ui, "setup.power");
        ui.horizontal(|ui| {
            commit |= value(ui, &mut m.spindle_power_kw, 0.0, 100.0, " kW", 0.05);
            note(ui, t!("setup.power_note"));
        });
        ui.end_row();
        param(ui, "setup.efficiency");
        ui.horizontal(|ui| {
            commit |= value(ui, &mut m.efficiency, 0.3, 1.0, "", 0.01);
            note(ui, t!("setup.efficiency_note"));
        });
        ui.end_row();
        param(ui, "setup.torque");
        ui.horizontal(|ui| {
            commit |= value(ui, &mut m.spindle_torque_nm, 0.0, 2000.0, " Nm", 0.1);
            note(ui, t!("setup.torque_note"));
        });
        ui.end_row();
        param(ui, "setup.controller");
        ui.vertical(|ui| {
            let scripts: Vec<_> = post_scripts().into_iter().filter(|x| x.as_ref().map_or(true, |x| !x.caps.plasma)).collect();
            let current = scripts.iter().flatten().find(|x| x.name == m.post);
            let shown = current.map_or_else(|| format!("{} ({})", m.post, t!("setup.post_missing")), |x| x.description.clone());
            egui::ComboBox::from_id_salt("setup_controller").width(260.0).selected_text(shown).show_ui(ui, |ui| {
                for x in scripts.iter().flatten() {
                    if ui.selectable_label(m.post == x.name, &x.description).on_hover_text(format!("posts/{}.js", x.name)).clicked() && m.post != x.name {
                        m.post = x.name.clone();
                        commit = true;
                    }
                }
            });
            match current {
                Some(x) => {
                    note(ui, &caps_note(&x.caps));
                    commit |= post_options(ui, x, &mut m.post_options);
                }
                None => note(ui, &t!("setup.post_not_found", name = &m.post)),
            }
            for (n, e) in scripts.iter().filter_map(|x| x.as_ref().err()) {
                note(ui, &t!("setup.post_broken", name = n, e = e));
            }
        });
        ui.end_row();
        param(ui, "setup.nc_unit");
        ui.vertical(|ui| {
            use crate::cam::nc_post::NcUnit;
            for unit in [NcUnit::Mm, NcUnit::Inch] {
                if ui.radio(m.nc_unit == unit, unit.label()).clicked() && m.nc_unit != unit {
                    m.nc_unit = unit;
                    commit = true;
                }
            }
            note(ui, t!("setup.nc_unit_note"));
        });
        ui.end_row();
        param(ui, "setup.tool_change");
        ui.vertical(|ui| {
            use crate::cam::tool_library::ToolChangeMode;
            for mode in [ToolChangeMode::ManualTouchOff, ToolChangeMode::M6ToolTable] {
                if ui.radio(m.tool_change == mode, mode.label()).clicked() && m.tool_change != mode {
                    m.tool_change = mode;
                    commit = true;
                }
            }
        });
        ui.end_row();
        if m.tool_change == crate::cam::tool_library::ToolChangeMode::M6ToolTable {
            // The word written for the change: M6 or an own M-code.
            sub_param(ui, "setup.m6_code_label");
            ui.vertical(|ui| {
                let r = ui.add(egui::TextEdit::singleline(&mut m.m6_code).hint_text("M6").desired_width(90.0));
                if r.lost_focus() {
                    let c = m.m6_code.trim().to_uppercase();
                    m.m6_code = if c.is_empty() { crate::cam::tool_library::default_m6_code() } else { c };
                    commit = true;
                }
                match crate::cam::tool_library::m6_code_number(&m.m6_code) {
                    Ok(_) => note(ui, t!("setup.m6_code_note")),
                    Err(e) => {
                        ui.colored_label(egui::Color32::from_rgb(220, 120, 40), e);
                    }
                }
            });
            ui.end_row();
            sub_param(ui, "setup.m6_g43_label");
            ui.vertical(|ui| {
                commit |= ui.checkbox(&mut m.m6_g43, t!("setup.m6_g43")).changed();
                note(ui, t!("setup.m6_g43_note"));
            });
            ui.end_row();
        }
        if m.tool_change == crate::cam::tool_library::ToolChangeMode::ManualTouchOff {
            sub_param(ui, "setup.sensor");
            ui.vertical(|ui| {
                commit |= ui.checkbox(&mut m.tool_sensor.on, t!("setup.sensor_on")).changed();
                note(ui, t!("setup.sensor_note"));
                if m.tool_sensor.on {
                    if let Some(x) = post_scripts().into_iter().flatten().find(|x| x.name == m.post && !x.tool_sensor()) {
                        ui.colored_label(ui.visuals().warn_fg_color, t!("tool_sensor.not_here", c = x.description.as_str()));
                    }
                }
            });
            ui.end_row();
        }
        if m.measures_tools() {
            let s = &mut m.tool_sensor;
            sub_param(ui, "setup.sensor_at");
            ui.horizontal(|ui| {
                for (name, v) in [("X", &mut s.x), ("Y", &mut s.y)] {
                    ui.label(name);
                    commit |= value(ui, v, -10_000.0, 10_000.0, " mm", 0.5);
                }
            });
            ui.end_row();
            sub_param(ui, "setup.sensor_down");
            commit |= value(ui, &mut s.rapid_down, 0.0, 2000.0, " mm", 0.5);
            ui.end_row();
            sub_param(ui, "setup.sensor_reach");
            commit |= value(ui, &mut s.reach, 1.0, 2000.0, " mm", 0.5);
            ui.end_row();
            sub_param(ui, "setup.sensor_feeds");
            ui.horizontal(|ui| {
                commit |= value(ui, &mut s.fast, 1.0, 2000.0, " mm/min", 5.0);
                ui.label("/");
                commit |= value(ui, &mut s.slow, 1.0, 500.0, " mm/min", 1.0);
            });
            ui.end_row();
            sub_param(ui, "setup.sensor_reference");
            commit |= value(ui, &mut s.reference_z, -2000.0, 2000.0, " mm", 0.5);
            ui.end_row();
            sub_param(ui, "setup.sensor_wide");
            ui.horizontal(|ui| {
                commit |= value(ui, &mut s.wide_from, 0.0, 500.0, " mm", 0.5);
                if s.wide_from > 0.0 {
                    ui.label(t!("setup.sensor_edge"));
                    for e in crate::cam::tool_sensor::EdgeSide::ALL {
                        commit |= ui.radio_value(&mut s.edge, e, e.label()).changed();
                    }
                }
            });
            ui.end_row();
            sub_label(ui, "");
            ui.vertical(|ui| {
                if let Err(e) = m.sensor_block(0.0, 0.0) {
                    ui.colored_label(ui.visuals().warn_fg_color, e);
                }
                measuring_program = ui.button(t!("setup.sensor_program")).on_hover_text(t!("setup.sensor_program_tip")).clicked();
            });
            ui.end_row();
        }
        param(ui, "setup.arcs");
        ui.vertical(|ui| {
            commit |= ui.checkbox(&mut m.arcs, t!("setup.arcs_on")).changed();
            note(ui, t!("setup.arcs_note"));
        });
        ui.end_row();
        param(ui, "setup.drill_cycles");
        ui.vertical(|ui| {
            commit |= ui.checkbox(&mut m.drill_cycles, t!("setup.drill_cycles_on")).changed();
            note(ui, t!("setup.drill_cycles_note"));
        });
        ui.end_row();
        param(ui, "setup.center_drill");
        ui.vertical(|ui| {
            commit |= ui.checkbox(&mut m.center_drill_first, t!("setup.center_drill_on")).changed();
            note(ui, t!("setup.center_drill_note"));
        });
        ui.end_row();
        param(ui, "setup.outer_contour");
        ui.vertical(|ui| {
            use crate::cam::planning::OuterContourOrder;
            for o in OuterContourOrder::ALL {
                if ui.radio(m.outer_contour_order == o, o.label()).clicked() && m.outer_contour_order != o {
                    m.outer_contour_order = o;
                    commit = true;
                }
            }
            note(ui, t!("setup.outer_contour_note"));
        });
        ui.end_row();
        param(ui, "setup.tapping");
        ui.vertical(|ui| {
            use crate::cam::tapping::TappingMode;
            for mode in TappingMode::ALL {
                if ui.radio(m.tapping == mode, mode.label()).clicked() && m.tapping != mode {
                    m.tapping = mode;
                    commit = true;
                }
            }
            note(ui, t!("setup.tapping_note"));
        });
        ui.end_row();
        param(ui, "setup.spindle_mount");
        ui.vertical(|ui| {
            use crate::cam::holder_catalog::SpindleMount;
            egui::ComboBox::from_id_salt("setup_spindle_mount")
                .width(260.0)
                .selected_text(m.spindle_mount.label())
                .show_ui(ui, |ui| {
                    for sm in SpindleMount::ALL {
                        if ui.selectable_value(&mut m.spindle_mount, sm, sm.label()).changed() {
                            // A measured flange belongs to the former mount.
                            m.spindle_flange = None;
                            commit = true;
                        }
                    }
                });
            note(
                ui,
                if m.spindle_mount.direct_er().is_some() { t!("setup.housing_on_holder_page") } else { t!("setup.mount_note") },
            );
        });
        ui.end_row();
        if m.spindle_mount.assumed() {
            // No source for this flange / collar: measured values replace
            // the assumption (accepted 2026-12-04).
            let t = m.spindle_mount.taper().unwrap_or(crate::cam::holder_catalog::ISO20);
            sub_param(ui, "setup.flange");
            ui.vertical(|ui| {
                let mut measured = m.spindle_flange.is_some();
                if ui
                    .checkbox(&mut measured, t!("setup.flange_measured"))
                    .on_hover_text(t!("setup.flange_measured_hint"))
                    .changed()
                {
                    m.spindle_flange = measured.then_some(crate::cam::tool_library::MeasuredFlange {
                        flange_d: t.flange_d,
                        flange_t: t.flange_t,
                        standoff: t.standoff,
                    });
                    commit = true;
                }
                if m.spindle_flange.is_none() {
                    ui.colored_label(
                        ui.visuals().warn_fg_color,
                        egui::RichText::new(t!("setup.flange_assumed", d = t.flange_d, thick = t.flange_t)).small(),
                    );
                }
            });
            ui.end_row();
            if let Some(f) = m.spindle_flange.as_mut() {
                sub_param(ui, "setup.flange_dia");
                commit |= value(ui, &mut f.flange_d, 5.0, 200.0, " mm", 0.1);
                ui.end_row();
                sub_param(ui, "setup.flange_thickness");
                commit |= value(ui, &mut f.flange_t, 1.0, 60.0, " mm", 0.1);
                ui.end_row();
                sub_param(ui, "setup.standoff");
                commit |= value(ui, &mut f.standoff, 0.0, 30.0, " mm", 0.1);
                ui.end_row();
            }
        }
        param(ui, "setup.spin_up");
        ui.horizontal(|ui| {
            commit |= value(ui, &mut m.spindle_start_s, 0.0, 60.0, " s", 0.1);
            note(ui, t!("setup.spin_up_note"));
        });
        ui.end_row();
        named(ui, t!("setup.stiffness"), t!("setup.stiffness_hint"));
        ui.vertical(|ui| {
            ui.horizontal(|ui| {
                commit |= value(ui, &mut m.stiffness_pct, 1.0, 100.0, " %", 0.5);
                note(ui, t!("setup.stiffness_note"));
            });
            note(
                ui,
                match m.class() {
                    MachineClass::Hobby => t!("setup.class_hobby"),
                    MachineClass::Industry => t!("setup.class_industry"),
                },
            );
        })
        .response
        .on_hover_text(
            t!("setup.stiffness_hint"),
        );
        ui.end_row();
    });
    machine_block(ui, t!("setup.axes"), "setup_axes_grid", |ui| {
        param(ui, "setup.count");
        let rotary = !matches!(m.kinematics.rotary, RotaryConfig::NotPresent);
        ui.vertical(|ui| {
            if ui.radio(!rotary, "3 (X/Y/Z)").clicked() {
                m.kinematics.rotary = RotaryConfig::NotPresent;
            }
            if ui.radio(rotary, t!("setup.axes_3p1")).clicked() && !rotary {
                m.kinematics.rotary = RotaryConfig::Unconfigured;
            }
        });
        ui.end_row();
        param(ui, "setup.retract");
        ui.horizontal(|ui| {
            commit |= value(ui, &mut m.retract_g53_z, -2000.0, 2000.0, " mm", 0.5);
            note(ui, t!("setup.retract_note"));
        });
        ui.end_row();
    });
    if !matches!(m.kinematics.rotary, RotaryConfig::NotPresent) {
        machine_block(ui, t!("setup.rotary_axis"), "setup_rotary_grid", |ui| {
            param(ui, "setup.rotary_which");
            let now = match m.kinematics.rotary {
                RotaryConfig::Configured(a) => Some(a.name),
                _ => None,
            };
            ui.vertical(|ui| {
                ui.horizontal(|ui| {
                    for (name, dir) in [
                        (RotaryAxisName::A, DVec3::X),
                        (RotaryAxisName::B, DVec3::Y),
                        (RotaryAxisName::C, DVec3::Z),
                    ] {
                        let text = t!("setup.rotary_about", axis = name.label(), around = ["X", "Y", "Z"][name as usize]);
                        if ui.radio(now == Some(name), text).clicked() && now != Some(name) {
                            m.kinematics.postprocessor_rotary_output = true;
                            m.kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
                                name,
                                axis_machine: dir,
                                limits_deg: None,
                                center_wcs: None,
                                reversed: false,
                                chuck: None,
                            });
                        }
                    }
                });
                if ui.radio(now.is_none(), t!("setup.not_set_up")).clicked() {
                    m.kinematics.rotary = RotaryConfig::Unconfigured;
                }
            });
            ui.end_row();
            if let RotaryConfig::Configured(a) = &mut m.kinematics.rotary {
                param(ui, "setup.travel_limits");
                ui.horizontal(|ui| {
                    // Without limits the axis turns endlessly.
                    let mut limited = a.limits_deg.is_some();
                    if ui.checkbox(&mut limited, t!("setup.limited")).changed() {
                        a.limits_deg = limited.then_some((-90.0, 90.0));
                    }
                    if a.limits_deg.is_none() {
                        ui.label(egui::RichText::new(t!("setup.endless")).weak());
                    }
                });
                ui.end_row();
                if let Some((lo, hi)) = &mut a.limits_deg {
                    sub_param(ui, "setup.limit_from");
                    ui.add(egui::DragValue::new(lo).range(-36_000.0..=*hi).suffix(" °"));
                    ui.end_row();
                    sub_param(ui, "setup.limit_to");
                    ui.add(egui::DragValue::new(hi).range(*lo..=36_000.0).suffix(" °"));
                    ui.end_row();
                }
                param(ui, "setup.axis_center");
                ui.vertical(|ui| {
                    let mut known = a.center_wcs.is_some();
                    if ui.checkbox(&mut known, t!("setup.known_g54")).changed() {
                        a.center_wcs = known.then_some(DVec3::ZERO);
                    }
                    note(ui, if a.center_wcs.is_some() { t!("setup.center_known_note") } else { t!("setup.center_unknown_note") });
                });
                ui.end_row();
                if let Some(c) = &mut a.center_wcs {
                    for (l, v) in [("X", &mut c.x), ("Y", &mut c.y), ("Z", &mut c.z)] {
                        sub_named(ui, &t!("setup.center_coord", axis = l), &t!("setup.center_coord_tip", axis = l));
                        ui.add(egui::DragValue::new(v).speed(0.1).unit(" mm"));
                        ui.end_row();
                    }
                }
                param(ui, "setup.direction");
                ui.vertical(|ui| {
                    ui.checkbox(&mut a.reversed, t!("setup.reversed"));
                    note(ui, t!("setup.right_hand_note"));
                });
                ui.end_row();
                // Three-jaw chuck and where the axis stands (accepted
                // 2026-12-06): needed for „Auf 4. Achse spannen“.
                param(ui, "setup.chuck_axis");
                ui.vertical(|ui| {
                    let mut known = a.chuck.is_some();
                    if ui.checkbox(&mut known, t!("setup.chuck_entered")).changed() {
                        // Measures from the chuck model, start position on the
                        // table at the −axis edge (2026-12-06).
                        a.chuck = if known {
                            match chuck_dims_for(&m.chuck_step) {
                                Ok(dims) => Some(crate::cam::machine_kinematics::RotaryChuck::at_start(dims, a.axis_machine.normalize(), table_size)),
                                Err(e) => {
                                    state.status = e;
                                    None
                                }
                            }
                        } else {
                            None
                        };
                    }
                    if let Some(c) = &a.chuck {
                        if !c.is_valid() {
                            note(ui, t!("setup.chuck_incomplete"));
                        }
                        let (d, l, j) = crate::cam::chuck_model::K11_100;
                        note(ui, &t!("setup.chuck_typical", d = format!("{d:.0}"), l = format!("{l:.0}"), j = format!("{j:.0}")));
                    }
                });
                ui.end_row();
                if let Some(c) = &mut a.chuck {
                    for (label, v, tip) in [
                        (t!("setup.axis_height"), &mut c.axis_height, t!("setup.axis_height_hint")),
                        (t!("setup.axis_cross"), &mut c.axis_cross, t!("setup.axis_cross_hint")),
                        (t!("setup.chuck_face"), &mut c.face_pos, t!("setup.chuck_face_hint")),
                        (t!("setup.chuck_dia"), &mut c.chuck_d, t!("setup.chuck_dia_hint")),
                        (t!("setup.chuck_len"), &mut c.body_len, t!("setup.chuck_len_hint")),
                        (t!("setup.jaw_len"), &mut c.jaw_len, t!("setup.jaw_len_hint")),
                    ] {
                        sub_named(ui, label, tip);
                        ui.add(egui::DragValue::new(v).speed(0.5).unit(" mm")).on_hover_text(tip);
                        ui.end_row();
                    }
                }
                if a.chuck.is_some() {
                    sub_param(ui, "setup.chuck_model");
                    ui.horizontal(|ui| {
                        // The file name; the whole path on hover.
                        let shown = if m.chuck_step.is_empty() {
                            t!("setup.chuck_default").to_string()
                        } else {
                            std::path::Path::new(&m.chuck_step)
                                .file_name()
                                .map(|n| n.to_string_lossy().into_owned())
                                .unwrap_or_else(|| m.chuck_step.clone())
                        };
                        let name = ui.label(shown);
                        if !m.chuck_step.is_empty() {
                            name.on_hover_text(&m.chuck_step);
                        }
                        if ui.button(t!("setup.chuck_step")).on_hover_text(t!("setup.chuck_step_hint")).clicked() {
                            if let Some(p) = crate::ui::dialogs::pick_fixture_file() {
                                let own = p.to_string_lossy().into_owned();
                                // Measures follow the file; position and status stay.
                                match chuck_dims_for(&own) {
                                    Ok((d, l, j)) => {
                                        m.chuck_step = own;
                                        if let Some(c) = a.chuck.as_mut() {
                                            (c.chuck_d, c.body_len, c.jaw_len) = (d, l, j);
                                        }
                                    }
                                    Err(e) => state.status = e,
                                }
                            }
                        }
                        if !m.chuck_step.is_empty() && ui.button(t!("setup.default")).clicked() {
                            m.chuck_step.clear();
                            if let (Ok((d, l, j)), Some(c)) = (chuck_dims_for(""), a.chuck.as_mut()) {
                                (c.chuck_d, c.body_len, c.jaw_len) = (d, l, j);
                            }
                        }
                    });
                    ui.end_row();
                    sub_param(ui, "setup.chuck_position");
                    ui.vertical(|ui| {
                        let on = state.chuck_align;
                        if ui
                            .add(egui::Button::new(if on { t!("setup.done") } else { t!("setup.align_chuck") }).selected(on))
                            .on_hover_text(t!("setup.align_chuck_hint"))
                            .clicked()
                        {
                            state.chuck_align = !on;
                        }
                        note(ui, t!("setup.chuck_fixed_note"));
                    });
                    ui.end_row();
                }
                param(ui, "setup.clamp");
                ui.horizontal(|ui| {
                    commit |= ui.add(egui::TextEdit::singleline(&mut m.rotary_clamp).hint_text(t!("setup.eg_m64")).desired_width(110.0)).lost_focus();
                    note(ui, t!("setup.no_clamp_note"));
                });
                ui.end_row();
                param(ui, "setup.unclamp");
                ui.horizontal(|ui| {
                    commit |= ui.add(egui::TextEdit::singleline(&mut m.rotary_unclamp).hint_text(t!("setup.eg_m65")).desired_width(110.0)).lost_focus();
                    note(ui, t!("setup.no_clamp_note"));
                });
                ui.end_row();
                param(ui, "setup.output");
                ui.checkbox(&mut m.kinematics.postprocessor_rotary_output, t!("setup.output_rotary"));
                ui.end_row();
            }
            param(ui, "setup.clamp_len");
            ui.add(egui::DragValue::new(&mut state.mount_clamp_len).range(0.0..=500.0).speed(0.5).unit(" mm"));
            ui.end_row();
            param(ui, "setup.clamp_part");
            ui.vertical(|ui| {
                ui.checkbox(&mut state.mount_flip, t!("setup.other_end"));
                note(ui, t!("setup.mount_a_note"));
            });
            ui.end_row();
            ui.label("");
            note(ui, t!("setup.setups_rotary_note"));
            ui.end_row();
            ui.label("");
            note(ui, t!("setup.fixtures_rotate_note"));
            ui.end_row();
        });
    }
    let kin = m.kinematics;
    let changed_kin = kin != before.kinematics;
    let outer_order = m.outer_contour_order;
    let chuck_file = m.chuck_step != before.chuck_step;
    if commit || changed_kin || chuck_file {
        library_changed(state);
    }
    if measuring_program {
        crate::app::commands::save_measuring_program(state, &mut crate::app::commands::NativeDialogs);
    }
    // The order follows at once (no new plan needed).
    if outer_order != before.outer_contour_order {
        state.cam_engine.outer_contour_order = outer_order;
        state.cam_engine.recompute_order();
        state.status = t!("setup.outer_contour_changed").into();
    }
    if changed_kin {
        state.cam_engine.machine_kinematics = kin;
        state.cam_engine.machine_kinematics.part_off_axis = state.cam.rotary_mount.is_none();
        state.status = t!("setup.axes_changed").into();
    }
    // The chuck (machine part) follows its data and file.
    if changed_kin || chuck_file {
        state.cam.sync_chuck_object(&mut state.scene);
        if let Some(m) = state.follow_chuck() {
            state.status = m;
        }
    }
    // The plasma cutter has no table.
    if !state.cam.is_plasma() {
        ui.add_space(6.0);
        machine_table(ui, state);
    }
}

/// The machine table: its model in the `fixtures` folder and its size.
fn machine_table(ui: &mut egui::Ui, state: &mut AppState) {
    use crate::cam::machine as mt;
    let before = {
        let m = &state.cam.tool_library.machine;
        (m.table_step.clone(), m.table_size)
    };
    let mut commit = false;
    machine_block(ui, t!("setup.table"), "setup_table_grid", |ui| {
        let path = mt::table_step_path(&state.cam.tool_library.machine.table_step);
        param(ui, "setup.table_model");
        ui.vertical(|ui| {
            ui.horizontal(|ui| {
                let own = state.cam.tool_library.machine.table_step.clone();
                ui.label(if own.is_empty() { t!("setup.table_default") } else { own.as_str() });
                if ui.button(t!("setup.table_step")).on_hover_text(t!("setup.table_step_hint")).clicked() {
                    if let Some(p) = crate::ui::dialogs::pick_fixture_file() {
                        // Read first: only a model that works is copied.
                        match mt::table_dims_from_model(&p).and_then(|s| Ok((s, crate::app::appdata::add_fixture(&p)?))) {
                            Ok((size, name)) => {
                                let m = &mut state.cam.tool_library.machine;
                                m.table_step = if name == crate::app::appdata::TABLE_FILE { String::new() } else { name };
                                m.table_size = size;
                                commit = true;
                            }
                            Err(e) => state.status = e,
                        }
                    }
                }
                if !own.is_empty() && ui.button(t!("setup.default")).clicked() {
                    let m = &mut state.cam.tool_library.machine;
                    m.table_step.clear();
                    m.table_size = mt::table_step_path("").and_then(|p| mt::table_dims_from_model(&p).ok()).unwrap_or_else(mt::default_table_size);
                    commit = true;
                }
            });
            if path.is_none() {
                note(ui, t!("setup.table_missing"));
            }
        });
        ui.end_row();
        param(ui, "setup.table_size");
        ui.vertical(|ui| {
            ui.horizontal(|ui| {
                let s = &mut state.cam.tool_library.machine.table_size;
                for (k, (label, range)) in [("X", 50.0..=5000.0), ("Y", 50.0..=5000.0), ("Z", 1.0..=500.0)].into_iter().enumerate() {
                    ui.label(label);
                    let r = ui.add(egui::DragValue::new(&mut s[k]).range(range).speed(1.0).unit(" mm"));
                    commit |= r.drag_stopped() || r.lost_focus();
                }
            });
            let size = state.cam.tool_library.machine.table_size;
            if let Some(d) = path.as_ref().and_then(|p| mt::table_dims_from_model(p).ok()).filter(|d| (0..3).any(|k| (d[k] - size[k]).abs() > 0.06)) {
                ui.horizontal(|ui| {
                    note(ui, &t!("setup.table_stretched", x = d[0], y = d[1], z = d[2]));
                    if ui.button(t!("setup.table_from_model")).clicked() {
                        state.cam.tool_library.machine.table_size = d;
                        commit = true;
                    }
                });
            }
            note(ui, t!("setup.table_note"));
        });
        ui.end_row();
    });
    let m = &state.cam.tool_library.machine;
    let changed = before != (m.table_step.clone(), m.table_size);
    if changed {
        // Shown at once; the checks made with the old table no longer count.
        state.cam.sync_work_envelope();
        state.cam.clear_collision_diagnostic();
        state.cam.refresh_machine_table(&mut state.scene);
        state.meshes_dirty = true;
    }
    if commit {
        library_changed(state);
    }
}

fn plasma(ui: &mut egui::Ui, state: &mut AppState) {
    crate::i18n::with_laser(false, || cutter(ui, state, false));
}

fn laser(ui: &mut egui::Ui, state: &mut AppState) {
    crate::i18n::with_laser(true, || cutter(ui, state, true));
}

/// Plasma or laser: the cut chart and the cut rules, each with values of its
/// own.
fn cutter(ui: &mut egui::Ui, state: &mut AppState, laser: bool) {
    use crate::cam::plasma::PlasmaMaterial;
    let before = state.cam.tool_library.machine.clone();
    let m = &mut state.cam.tool_library.machine;
    let mut edited = false;
    let kind = if laser { "laser" } else { "plasma" };
    let num = |ui: &mut egui::Ui, v: &mut f64, lo: f64, hi: f64, suffix: &str, speed: f64, w: f32| -> bool {
        let r = ui.add_sized([w, 20.0], egui::DragValue::new(v).range(lo..=hi).unit(suffix).speed(speed));
        r.drag_stopped() || r.lost_focus()
    };
    // (A cell of the cut chart, with the tooltip of its column.)
    let cell = |ui: &mut egui::Ui, tip: &str, v: &mut f64, lo: f64, hi: f64, suffix: &str, speed: f64, w: f32| -> bool {
        let r = ui.add_sized([w, 20.0], egui::DragValue::new(v).range(lo..=hi).unit(suffix).speed(speed)).tip(tip);
        r.drag_stopped() || r.lost_focus()
    };
    let s = if laser { &mut m.laser } else { &mut m.plasma };
    // Kerf steps finer than the plasma's.
    let fine = if laser { 0.002 } else { 0.01 };
    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.label(egui::RichText::new(t!("setup.plasma.chart")).strong());
        note(ui, t!("setup.plasma.chart_note"));
        ui.add_space(4.0);
        let mut remove = None;
        egui::Grid::new(format!("setup_{kind}_chart")).num_columns(10).spacing([6.0, 4.0]).show(ui, |ui| {
            for h in ["", "name", "thickness", "kerf", "feed", "pierce_height", "pierce_delay", "cut_height", if laser { "power" } else { "amps" }, ""] {
                if h.is_empty() {
                    ui.label("");
                } else {
                    ui.label(egui::RichText::new(crate::i18n::tr(&format!("setup.plasma.col_{h}"))).small().strong())
                        .on_hover_text(crate::i18n::tr(&format!("setup.plasma.col_{h}_tip")));
                }
            }
            ui.end_row();
            let n = s.materials.len();
            let col = |h: &str| tip(&format!("setup.plasma.col_{h}"));
            for (i, mat) in s.materials.iter_mut().enumerate() {
                if ui.radio(s.active == i, "").on_hover_text(t!("setup.plasma.active")).clicked() {
                    s.active = i;
                }
                edited |= ui.add(egui::TextEdit::singleline(&mut mat.name).desired_width(170.0)).tip(col("name")).lost_focus();
                edited |= cell(ui, col("thickness"), &mut mat.thickness, 0.1, 100.0, " mm", 0.1, 70.0);
                edited |= cell(ui, col("kerf"), &mut mat.kerf, 0.1, 10.0, " mm", fine, 70.0);
                edited |= cell(ui, col("feed"), &mut mat.feed, 10.0, 30_000.0, "", 10.0, 70.0);
                edited |= cell(ui, col("pierce_height"), &mut mat.pierce_height, 0.0, 20.0, " mm", 0.05, 70.0);
                edited |= cell(ui, col("pierce_delay"), &mut mat.pierce_delay, 0.0, 10.0, " s", 0.01, 60.0);
                edited |= cell(ui, col("cut_height"), &mut mat.cut_height, 0.0, 20.0, " mm", 0.05, 70.0);
                if laser {
                    let l = mat.laser.get_or_insert_with(Default::default);
                    edited |= cell(ui, col("power"), &mut l.power_pct, 1.0, 100.0, " %", 1.0, 60.0);
                } else {
                    edited |= cell(ui, col("amps"), &mut mat.amps, 0.0, 400.0, " A", 1.0, 60.0);
                }
                if n > 1 && ui.small_button("✕").on_hover_text(t!("setup.plasma.remove")).clicked() {
                    remove = Some(i);
                } else if n <= 1 {
                    ui.label("");
                }
                ui.end_row();
            }
        });
        if let Some(i) = remove {
            s.materials.remove(i);
            if s.active >= s.materials.len() {
                s.active = s.materials.len().saturating_sub(1);
            }
        }
        if ui.button(t!("setup.plasma.add")).tip(t!("setup.plasma.add_tip")).clicked() {
            let copy = s.material().cloned().unwrap_or_else(if laser { PlasmaMaterial::laser_example } else { PlasmaMaterial::example });
            s.materials.push(copy);
            s.active = s.materials.len() - 1;
        }
        note(ui, t!("setup.plasma.feed_note"));
    });
    ui.add_space(4.0);
    let active = s.active.min(s.materials.len().saturating_sub(1));
    if let Some(mat) = s.materials.get_mut(active) {
        if let Some(l) = mat.laser.as_mut().filter(|_| laser) {
            let title = t!("setup.laser.source", name = mat.name.clone());
            machine_block(ui, &title, "setup_laser_source", |ui| {
                param(ui, "setup.laser.gas");
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("setup_laser_gas").width(120.0).selected_text(l.gas.label()).show_ui(ui, |ui| {
                        for g in crate::cam::plasma::LaserGas::ALL {
                            edited |= ui.selectable_value(&mut l.gas, g, g.label()).changed();
                        }
                    });
                    param(ui, "setup.laser.pressure");
                    edited |= num(ui, &mut l.pressure, 0.0, 30.0, " bar", 0.1, 70.0);
                });
                ui.end_row();
                param(ui, "setup.laser.nozzle");
                ui.horizontal(|ui| {
                    edited |= num(ui, &mut l.nozzle, 0.5, 6.0, " mm", 0.1, 70.0);
                    param(ui, "setup.laser.focus");
                    edited |= num(ui, &mut l.focus, -20.0, 20.0, " mm", 0.1, 70.0);
                });
                ui.end_row();
                param(ui, "setup.laser.frequency");
                ui.horizontal(|ui| {
                    edited |= num(ui, &mut l.frequency, 0.0, 50_000.0, " Hz", 10.0, 80.0);
                    note(ui, t!("setup.laser.frequency_note"));
                });
                ui.end_row();
                ui.label("");
                note(ui, t!("setup.laser.source_note"));
                ui.end_row();
            });
            let title = t!("setup.laser.engrave", name = mat.name.clone());
            let e = &mut l.engrave;
            machine_block(ui, &title, "setup_laser_engrave", |ui| {
                param(ui, "setup.laser.engrave_width");
                ui.horizontal(|ui| {
                    edited |= num(ui, &mut e.width, 0.1, 3.0, " mm", 0.002, 70.0);
                    param(ui, "setup.laser.engrave_feed");
                    edited |= num(ui, &mut e.feed, 10.0, 60_000.0, " mm/min", 10.0, 110.0);
                    param(ui, "setup.laser.engrave_power");
                    edited |= num(ui, &mut e.power_pct, 1.0, 100.0, " %", 1.0, 60.0);
                });
                ui.end_row();
                param(ui, "setup.laser.engrave_height");
                ui.horizontal(|ui| {
                    edited |= num(ui, &mut e.height, 0.1, 20.0, " mm", 0.05, 70.0);
                    param(ui, "setup.laser.focus");
                    edited |= num(ui, &mut e.focus, -20.0, 20.0, " mm", 0.1, 70.0);
                    param(ui, "setup.laser.engrave_delay");
                    edited |= num(ui, &mut e.delay, 0.0, 10.0, " s", 0.01, 60.0);
                });
                ui.end_row();
                param(ui, "setup.laser.gas");
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("setup_laser_engrave_gas").width(120.0).selected_text(e.gas.label()).show_ui(ui, |ui| {
                        for g in crate::cam::plasma::LaserGas::ALL {
                            edited |= ui.selectable_value(&mut e.gas, g, g.label()).changed();
                        }
                    });
                    param(ui, "setup.laser.pressure");
                    edited |= num(ui, &mut e.pressure, 0.0, 30.0, " bar", 0.1, 70.0);
                    param(ui, "setup.laser.frequency");
                    edited |= num(ui, &mut e.frequency, 0.0, 50_000.0, " Hz", 10.0, 80.0);
                });
                ui.end_row();
                ui.label("");
                note(ui, t!("setup.laser.engrave_note"));
                ui.end_row();
            });
        }
        let title = t!("setup.plasma.rules", name = mat.name.clone());
        machine_block(ui, &title, &format!("setup_{kind}_rules"), |ui| {
            let r = &mut mat.rules;
            param(ui, "setup.plasma.rule_corner");
            ui.vertical(|ui| {
                ui.horizontal(|ui| {
                    edited |= num(ui, &mut r.corner_pct, 10.0, 100.0, " %", 1.0, 60.0);
                    param(ui, "setup.plasma.rule_corner_angle");
                    edited |= num(ui, &mut r.corner_angle, 5.0, 170.0, "°", 1.0, 60.0);
                    param(ui, "setup.plasma.rule_before");
                    edited |= num(ui, &mut r.corner_before, 0.0, 100.0, " mm", 0.1, 60.0);
                    param(ui, "setup.plasma.rule_after");
                    edited |= num(ui, &mut r.corner_after, 0.0, 100.0, " mm", 0.1, 60.0);
                });
            });
            ui.end_row();
            param(ui, "setup.plasma.rule_radius");
            ui.horizontal(|ui| {
                edited |= num(ui, &mut r.radius_pct, 10.0, 100.0, " %", 1.0, 60.0);
                param(ui, "setup.plasma.rule_radius_to");
                edited |= num(ui, &mut r.radius, 0.1, 500.0, " mm", 0.1, 60.0);
            });
            ui.end_row();
            param(ui, "setup.plasma.rule_end");
            ui.horizontal(|ui| {
                edited |= num(ui, &mut r.end_pct, 10.0, 100.0, " %", 1.0, 60.0);
                param(ui, "setup.plasma.rule_end_len");
                edited |= num(ui, &mut r.end_len, 0.0, 100.0, " mm", 0.1, 60.0);
            });
            ui.end_row();
            ui.label("");
            note(ui, t!("setup.plasma.rules_note"));
            ui.end_row();
        });
    }
    machine_block(ui, t!("setup.plasma.leads"), &format!("setup_{kind}_leads"), |ui| {
        param(ui, "setup.plasma.lead_in");
        ui.horizontal(|ui| {
            edited |= num(ui, &mut s.lead_in, 0.0, 50.0, " mm", 0.1, 70.0);
            note(ui, t!("setup.plasma.lead_in_note"));
        });
        ui.end_row();
        param(ui, "setup.plasma.lead_out");
        ui.horizontal(|ui| {
            edited |= num(ui, &mut s.lead_out, 0.0, 50.0, " mm", 0.1, 70.0);
            note(ui, t!("setup.plasma.lead_out_note"));
        });
        ui.end_row();
    });
    machine_block(ui, t!("setup.plasma.holes"), &format!("setup_{kind}_holes"), |ui| {
        param(ui, "setup.plasma.hole_diameter");
        ui.horizontal(|ui| {
            edited |= num(ui, &mut s.hole_diameter, 0.0, 500.0, " mm", 0.5, 70.0);
            note(ui, t!("setup.plasma.hole_diameter_note"));
        });
        ui.end_row();
        param(ui, "setup.plasma.hole_speed");
        ui.horizontal(|ui| {
            edited |= num(ui, &mut s.hole_speed_pct, 10.0, 100.0, " %", 1.0, 70.0);
            note(ui, t!("setup.plasma.hole_speed_note"));
        });
        ui.end_row();
        param(ui, "setup.plasma.overcut");
        ui.horizontal(|ui| {
            edited |= num(ui, &mut s.overcut, 0.0, 50.0, " mm", 0.1, 70.0);
            note(ui, t!("setup.plasma.overcut_note"));
        });
        ui.end_row();
    });
    machine_block(ui, t!("setup.plasma.machine"), &format!("setup_{kind}_machine"), |ui| {
        param(ui, "setup.plasma.torch");
        ui.horizontal(|ui| {
            ui.label("Ø");
            edited |= num(ui, &mut s.torch_d, 10.0, 200.0, " mm", 0.5, 70.0);
            param(ui, "setup.plasma.torch_len");
            edited |= num(ui, &mut s.torch_len, 60.0, 600.0, " mm", 1.0, 70.0);
            note(ui, t!("setup.plasma.torch_note"));
        });
        ui.end_row();
    });
    machine_block(ui, t!("setup.plasma.control"), &format!("setup_{kind}_control"), |ui| {
        param(ui, "setup.plasma.post");
        ui.vertical(|ui| {
            let scripts: Vec<_> = post_scripts().into_iter().flatten().filter(|x| x.caps.plasma).collect();
            let current = scripts.iter().find(|x| x.name == s.post);
            let shown = current.map_or_else(|| format!("{} ({})", s.post, t!("setup.post_missing")), |x| x.description.clone());
            egui::ComboBox::from_id_salt((kind, "post")).width(260.0).selected_text(shown).show_ui(ui, |ui| {
                for x in &scripts {
                    if ui.selectable_label(s.post == x.name, &x.description).on_hover_text(format!("posts/{}.js", x.name)).clicked() && s.post != x.name {
                        s.post = x.name.clone();
                        edited = true;
                    }
                }
            });
            if current.is_none() {
                note(ui, &t!("setup.post_not_found", name = &s.post));
            }
        });
        ui.end_row();
    });
    machine_block(ui, t!("setup.plasma.tubes"), &format!("setup_{kind}_tubes"), |ui| {
        use crate::cam::plasma::TubeProgram;
        param(ui, "setup.plasma.tube_program");
        ui.vertical(|ui| {
            for (mode, label, hint) in [
                (TubeProgram::TubeMode, t!("setup.plasma.tube_mode"), t!("setup.plasma.tube_mode_note")),
                (TubeProgram::HeightControl, t!("setup.plasma.tube_height_control"), t!("setup.plasma.tube_height_control_note")),
            ] {
                ui.radio_value(&mut s.tube_program, mode, label);
                note(ui, hint);
            }
        });
        ui.end_row();
    });
    let now = &state.cam.tool_library.machine;
    let of = |m: &crate::cam::tool_library::MachineProfile| {
        let c = if laser { &m.laser } else { &m.plasma };
        (c.active, c.tube_program, c.post.clone(), c.materials.len())
    };
    // Structural changes (process, active line, rows) at once; values when
    // the edit ends.
    let structural = of(now) != of(&before);
    // An edit ends a frame after the value changed (the field updates while
    // dragging or typing): saved when it ends, whatever this frame did.
    if edited || structural {
        library_changed(state);
        state.status = t!("setup.plasma.changed").into();
    }
}

fn holder(ui: &mut egui::Ui, state: &mut AppState) {
    let lib = &mut state.cam.tool_library;
    let before = lib.default_holder.clone();
    ui.horizontal_wrapped(|ui| {
        param(ui, "setup.default_holder");
        egui::ComboBox::from_id_salt("setup_default_holder")
            .width(240.0)
            .selected_text(if lib.default_holder.is_empty() {
                t!("setup.no_holder")
            } else {
                lib.default_holder.as_str()
            })
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut lib.default_holder, String::new(), t!("setup.no_holder"));
                for name in lib.holder_names() {
                    ui.selectable_value(&mut lib.default_holder, name.clone(), &name);
                }
            }).response.tip(t!("setup.default_holder_tip"));
    });
    let lib = &state.cam.tool_library;
    for text in [t!("setup.holder_catalog_note"), t!("setup.holder_all_note")] {
        ui.add(egui::Label::new(egui::RichText::new(text).small().weak()).wrap());
    }
    // Picture of the chosen holder.
    let holder = lib.holder(&lib.default_holder);
    match holder {
        Some(h) => holder_sketch(ui, &h.segments),
        None => {
            ui.label(egui::RichText::new(t!("setup.no_holder_chosen")).weak());
        }
    }
    let holder_changed = state.cam.tool_library.default_holder != before;
    // ER collet directly in the spindle: nut, nose and housing are the
    // holder (collision contour).
    let m = &mut state.cam.tool_library.machine;
    let mut housing = false;
    if m.spindle_mount.direct_er().is_some() {
        ui.add_space(8.0);
        let value = |ui: &mut egui::Ui, v: &mut f64, lo: f64, hi: f64, speed: f64| -> bool {
            let r = ui.add(egui::DragValue::new(v).range(lo..=hi).unit(" mm").speed(speed));
            r.drag_stopped() || r.lost_focus()
        };
        machine_block(ui, t!("setup.housing"), "setup_housing_grid", |ui| {
            param(ui, "setup.housing_dia");
            housing |= value(ui, &mut m.spindle_housing_d, 10.0, 300.0, 0.5);
            ui.end_row();
            param(ui, "setup.nut_to_housing");
            housing |= value(ui, &mut m.spindle_nose_len, 0.0, 200.0, 0.5);
            ui.end_row();
            param(ui, "setup.housing_len");
            housing |= value(ui, &mut m.spindle_housing_len, 10.0, 600.0, 1.0);
            ui.end_row();
            ui.label("");
            note(ui, t!("setup.collision_contour"));
            ui.end_row();
        });
    }
    if holder_changed || housing {
        library_changed(state);
    }
    if holder_changed {
        state.status = t!("setup.default_holder_changed").into();
    }
}

/// Side view of a holder from its sections (bottom = nose, each section
/// height, Ø below → Ø above), to scale, with the section heights on the
/// right, the total length on the left, the tool hinted below the nose.
fn holder_sketch(ui: &mut egui::Ui, segs: &[crate::cam::tool::HolderSegment]) {
    use egui::{Align2, FontId, Pos2, Rect, Shape, Stroke, Vec2};
    let t = crate::ui::theme::tokens();
    let (rect, _) = ui.allocate_exact_size(Vec2::new(ui.available_width().min(380.0), 240.0), egui::Sense::hover());
    if segs.is_empty() {
        return;
    }
    let painter = ui.painter_at(rect);
    let total: f64 = segs.iter().map(|s| s.height.max(0.0)).sum();
    let dmax = segs.iter().map(|s| s.lower_diameter.max(s.upper_diameter)).fold(0.0_f64, f64::max);
    if total <= 1e-6 || dmax <= 1e-6 {
        return;
    }
    let tool_px = 34.0;
    let avail_h = rect.height() - 24.0 - tool_px;
    let avail_w = rect.width() - 150.0;
    let k = (avail_h as f64 / total).min(avail_w as f64 / dmax) as f32;
    let cx = rect.left() + 70.0 + avail_w * 0.5;
    let base = rect.top() + 12.0 + avail_h;
    let at = |r: f64, z: f64| Pos2::new(cx + r as f32 * k, base - z as f32 * k);
    let fill = if ui.visuals().dark_mode { egui::Color32::from_gray(70) } else { egui::Color32::from_gray(215) };
    let line = Stroke::new(1.2_f32, t.text);
    let small = FontId::proportional(11.0);
    let mut z = 0.0;
    for s in segs {
        let (rl, ru, h) = (s.lower_diameter * 0.5, s.upper_diameter * 0.5, s.height.max(0.0));
        let pts = vec![at(-rl, z), at(rl, z), at(ru, z + h), at(-ru, z + h)];
        painter.add(Shape::convex_polygon(pts, fill, line));
        let y0 = at(0.0, z).y;
        let y1 = at(0.0, z + h).y;
        // Section height on the right.
        let xr = at(dmax * 0.5, 0.0).x + 10.0;
        painter.line_segment([Pos2::new(xr, y0), Pos2::new(xr + 6.0, y0)], Stroke::new(1.0_f32, t.text_dim));
        if (y0 - y1) >= 11.0 {
            painter.text(Pos2::new(xr + 10.0, (y0 + y1) * 0.5), Align2::LEFT_CENTER, format!("{h:.0}"), small.clone(), t.text_dim);
        }
        // Ø inside the section when there is room.
        let w = (rl.min(ru) * 2.0) as f32 * k;
        if (y0 - y1) >= 13.0 && w >= 34.0 {
            let txt = if (s.lower_diameter - s.upper_diameter).abs() < 1e-6 {
                format!("Ø{:.0}", s.lower_diameter)
            } else {
                format!("Ø{:.0}→{:.0}", s.lower_diameter, s.upper_diameter)
            };
            painter.text(Pos2::new(cx, (y0 + y1) * 0.5), Align2::CENTER_CENTER, txt, small.clone(), t.text);
        }
        z += h;
    }
    // Total length on the left.
    let xl = at(-dmax * 0.5, 0.0).x - 14.0;
    let (yb, yt) = (at(0.0, 0.0).y, at(0.0, total).y);
    painter.line_segment([Pos2::new(xl, yb), Pos2::new(xl, yt)], Stroke::new(1.0_f32, t.text_dim));
    for y in [yb, yt] {
        painter.line_segment([Pos2::new(xl - 4.0, y), Pos2::new(xl + 4.0, y)], Stroke::new(1.0_f32, t.text_dim));
    }
    painter.text(Pos2::new(xl - 6.0, (yb + yt) * 0.5), Align2::RIGHT_CENTER, crate::i18n::units::shown(format!("{total:.0} mm")), small.clone(), t.text_dim);
    // Tool hinted below the nose.
    let tw = ((segs[0].lower_diameter * 0.35) as f32 * k).clamp(4.0, 18.0);
    let tool = Rect::from_min_max(Pos2::new(cx - tw * 0.5, base), Pos2::new(cx + tw * 0.5, base + tool_px - 6.0));
    painter.rect_filled(tool, 1.0, t.accent.gamma_multiply(0.55));
    painter.text(Pos2::new(cx + tw * 0.5 + 6.0, base + tool_px * 0.5 - 3.0), Align2::LEFT_CENTER, t!("setup.tool"), small, t.text_dim);
    let _ = Rect::NOTHING;
}

fn soft_limits(ui: &mut egui::Ui, state: &mut AppState) {
    machine_block(ui, t!("setup.envelope"), "setup_envelope_grid", |ui| {
        param(ui, "setup.soft_limits");
        ui.horizontal(|ui| {
            ui.checkbox(&mut state.cam.work_envelope_enabled, t!("setup.check"));
            ui.checkbox(&mut state.cam.show_work_envelope, t!("setup.show_envelope"));
        });
        ui.end_row();
        let field = |ui: &mut egui::Ui, v: &mut f64| {
            ui.add(egui::DragValue::new(v).range(-5000.0..=5000.0).speed(1.0).unit(" mm"));
        };
        // Machine data: where the machine's own zero (G53 X0 Y0 Z0) lies.
        let zero_before = state.cam.tool_library.machine.machine_zero;
        let mut zero_entered = zero_before.is_some();
        param(ui, "setup.machine_zero");
        ui.horizontal(|ui| {
            if ui.checkbox(&mut zero_entered, t!("setup.entered")).changed() {
                // Start where it was assumed so far.
                let z = (state.cam.machine_zero_in_scene() - state.cam.table_corner()).to_array();
                state.cam.tool_library.machine.machine_zero = zero_entered.then_some(z);
            }
        });
        ui.end_row();
        // Plasma has no table height: Z counts from where the plate lies. The
        // value is kept from the milling table's underside, for both.
        let plasma = state.cam.is_plasma();
        let lift = -state.cam.table_corner().z;
        if let Some(z) = state.cam.tool_library.machine.machine_zero.as_mut() {
            for (i, a) in ["X", "Y", "Z"].into_iter().enumerate() {
                if plasma && i == 2 {
                    named(ui, a, t!("setup.machine_zero_z_plasma_tip"));
                    let was = z[i] - lift;
                    let mut v = was;
                    field(ui, &mut v);
                    if v != was {
                        z[i] = v + lift;
                    }
                } else {
                    named(ui, a, &t!("setup.machine_zero_axis_tip", axis = a));
                    field(ui, &mut z[i]);
                }
                ui.end_row();
            }
        }
        if state.cam.tool_library.machine.machine_zero != zero_before {
            library_changed(state);
            state.cam.sync_work_envelope();
            state.cam.clear_collision_diagnostic();
        }
        let machine_coords = state.cam.tool_library.machine.machine_zero.is_some();
        // Machine data: travel of the tool tip.
        let before = state.cam.tool_library.machine.work_envelope;
        let mut entered = before.is_some();
        param(ui, "setup.travel");
        ui.horizontal(|ui| {
            if ui.checkbox(&mut entered, t!("setup.entered")).changed() {
                // Start from the table model (X/Y); Z has no source: 0 =
                // to be entered (invalid until then). The plasma cutter has
                // no table: everything to be entered.
                let t = state.cam.table_aabb();
                let (lo, hi) = if state.cam.is_plasma() { (glam::DVec3::ZERO, glam::DVec3::ZERO) } else { (t.min, t.max) };
                // In machine coordinates the table lies off the machine zero.
                let o = if machine_coords { -state.cam.machine_zero_in_scene() } else { glam::DVec3::ZERO };
                state.cam.tool_library.machine.work_envelope = entered.then_some(crate::cam::tool_library::WorkEnvelope {
                    x_min: o.x + lo.x,
                    x_max: o.x + hi.x,
                    y_min: o.y + lo.y,
                    y_max: o.y + hi.y,
                    z_min: 0.0,
                    z_max: 0.0,
                });
            }
        });
        ui.end_row();
        if let Some(w) = state.cam.tool_library.machine.work_envelope.as_mut() {
            for (label, lo, hi) in [("X", &mut w.x_min, &mut w.x_max), ("Y", &mut w.y_min, &mut w.y_max)] {
                named(ui, &t!("setup.axis_from_to", axis = label), &t!("setup.axis_from_to_tip", axis = label));
                ui.horizontal(|ui| {
                    field(ui, lo);
                    ui.label("…");
                    field(ui, hi);
                });
                ui.end_row();
            }
            if machine_coords {
                // Machine coordinates: Z has a lower end as well.
                named(ui, &t!("setup.axis_from_to", axis = "Z"), &t!("setup.axis_from_to_tip", axis = "Z"));
                ui.horizontal(|ui| {
                    field(ui, &mut w.z_min);
                    ui.label("…");
                    field(ui, &mut w.z_max);
                });
            } else {
                param(ui, "setup.z_to");
                ui.horizontal(|ui| {
                    field(ui, &mut w.z_max);
                    ui.label(t!("setup.above_floor"));
                });
            }
            ui.end_row();
        }
        ui.label("");
        if machine_coords {
            note(ui, t!("setup.envelope_note_machine_zero"));
        } else {
            note(ui, &t!("setup.envelope_note", table = format!("{:.0}", state.cam.table_size().z)));
        }
        ui.end_row();
        if state.cam.tool_library.machine.work_envelope != before {
            library_changed(state);
            state.cam.sync_work_envelope();
            state.cam.clear_collision_diagnostic();
        }
        param(ui, "setup.limits");
        match (state.cam.tool_library.machine.work_envelope, state.cam.work_envelope) {
            (Some(w), _) if !w.is_valid() => {
                note(ui, t!("setup.envelope_invalid"));
            }
            (Some(_), Some(env)) => {
                ui.vertical(|ui| {
                    for (a, lo, hi) in [("X", env.min.x, env.max.x), ("Y", env.min.y, env.max.y), ("Z", env.min.z, env.max.z)] {
                        ui.monospace(format!("{a} {lo:>9.1} … {hi:>9.1}"));
                    }
                });
            }
            _ => {
                note(ui, t!("setup.envelope_missing"));
            }
        }
        ui.end_row();
    });
}

/// Safety: the safe height, the entry from outside and the display of the
/// blocked regions.
fn safety(ui: &mut egui::Ui, state: &mut AppState) {
    machine_block(ui, t!("setup.safe_z_title"), "setup_safez_grid", |ui| {
        param(ui, "setup.safe_z");
        ui.horizontal(|ui| {
            ui.checkbox(&mut state.cam.clearance_enabled, t!("setup.active"));
            ui.checkbox(&mut state.cam.show_clearance_plane, t!("setup.show_plane"));
        });
        ui.end_row();
        param(ui, "setup.height");
        ui.horizontal(|ui| {
            // Over the work zero, as the playback and the program count.
            let zero = state.cam.wcs_origin.z;
            let mut z = state.cam.clearance_z - zero;
            if ui.add(egui::DragValue::new(&mut z).range(-50.0..=500.0).speed(0.5).prefix("Z ").unit(" mm")).changed() {
                state.cam.set_clearance_z(z + zero);
                state.cam.clear_collision_diagnostic();
            }
            if chrome::icon_button(ui, "stock_model", t!("setup.from_stock")).clicked() {
                state.cam.sync_clearance_from_stock();
                state.cam.clear_collision_diagnostic();
            }
        });
        ui.end_row();
        param(ui, "setup.offset_above_stock");
        ui.horizontal(|ui| {
            let mut o = state.cam.clearance_offset;
            if ui.add(egui::DragValue::new(&mut o).range(0.0..=500.0).speed(0.1).unit(" mm")).changed() {
                state.cam.set_clearance_offset(o);
                state.cam.clear_collision_diagnostic();
            }
            note(ui, t!("setup.for_from_stock"));
        });
        ui.end_row();
    });
    machine_block(ui, t!("setup.entry_outside"), "setup_entry_grid", |ui| {
        param(ui, "setup.clearance");
        ui.horizontal(|ui| {
            let mut own = state.cam.entry_outside_clearance.is_some();
            if ui
                .checkbox(&mut own, t!("setup.own_value"))
                .on_hover_text(t!("setup.own_value_hint"))
                .changed()
            {
                state.cam.entry_outside_clearance = own.then_some(5.0);
            }
            match state.cam.entry_outside_clearance.as_mut() {
                Some(v) => {
                    ui.add(egui::DragValue::new(v).range(0.0..=100.0).speed(0.1).unit(" mm"));
                }
                None => {
                    note(ui, t!("setup.one_tool_dia"));
                }
            }
        });
        ui.end_row();
        ui.label("");
        note(
            ui,
            t!("setup.entry_note"),
        );
        ui.end_row();
    });
    machine_block(ui, t!("setup.show_keepouts"), "setup_keepout_grid", |ui| {
        named(ui, t!("setup.display"), t!("setup.keepouts_display_tip"));
        ui.horizontal(|ui| {
            ui.checkbox(&mut state.cam.show_keepouts, t!("setup.keepouts"));
            ui.checkbox(&mut state.cam.show_material_islands, t!("setup.islands"));
            ui.checkbox(&mut state.cam.show_uncertain, t!("setup.uncertain_regions"));
        });
        ui.end_row();
    });
}

fn clamping(ui: &mut egui::Ui, state: &mut AppState) {
    // Through features that stop above an allowance below the part.
    if let Some((ops, left)) = state.cam.ops_stopped_by_bottom_stock(&state.cam_engine, &state.scene) {
        machine_block(ui, t!("setup.stock_bottom"), "setup_bottom_grid", |ui| {
            param(ui, "setup.through");
            ui.vertical(|ui| {
                ui.colored_label(
                    egui::Color32::from_rgb(220, 120, 40),
                    t!("setup.not_through", n = ops.len(), left = format!("{left:.1}")),
                )
                .on_hover_text(ops.join("\n"));
                if chrome::icon_button(ui, "align_bottom", t!("setup.flush_bottom"))
                    .on_hover_text(
                        t!("setup.flush_bottom_hint"),
                    )
                    .clicked()
                {
                    state.undoable(t!("setup.flush_bottom"), flush_bottom);
                }
            });
            ui.end_row();
        });
    }

    // Sacrificial plate: suggested when a path reaches the stock underside.
    machine_block(ui, t!("setup.plate"), "setup_plate_grid", |ui| match state.cam.plate() {
        None => {
            let ops = state.cam.ops_reaching_underside(&state.cam_engine);
            param(ui, "setup.status");
            if ops.is_empty() {
                note(ui, t!("setup.plate_not_needed"));
            } else {
                ui.colored_label(egui::Color32::from_rgb(220, 120, 40), t!("setup.plate_needed", n = ops.len()))
                    .on_hover_text(t!("setup.reach_underside", ops = ops.join("\n")));
            }
            ui.end_row();
            ui.label("");
            if chrome::icon_button(ui, "plate", t!("setup.plate_add"))
                .on_hover_text(t!("setup.plate_add_hint"))
                .clicked()
            {
                state.undoable(t!("setup.plate"), |s| put_plate(s, Some(Default::default()), Some(t!("setup.plate_added"))));
            }
            ui.end_row();
        }
        Some(plate) => {
            let mut p = plate;
            param(ui, "setup.thickness");
            let a = ui.add(egui::DragValue::new(&mut p.thickness).range(2.0..=100.0).speed(0.1).unit(" mm"));
            ui.end_row();
            param(ui, "setup.margin");
            let b = ui.add(egui::DragValue::new(&mut p.margin).range(0.0..=200.0).speed(0.1).unit(" mm"));
            ui.end_row();
            let mut new = (a.changed() || b.changed()).then_some(Some(p));
            if let Some(why) = state.cam.plate_fixture_conflict(&state.scene) {
                named(ui, t!("setup.fixtures"), t!("setup.plate_fixtures_tip"));
                ui.vertical(|ui| {
                    ui.colored_label(egui::Color32::from_rgb(220, 120, 40), why);
                    if plate.margin > 0.0 && chrome::icon_button(ui, "plate", t!("setup.margin_zero")).clicked() {
                        p.margin = 0.0;
                        new = Some(Some(p));
                    }
                });
                ui.end_row();
            }
            ui.label("");
            if chrome::icon_button(ui, "delete", t!("setup.remove")).clicked() {
                new = Some(None);
            }
            ui.end_row();
            if let Some(new) = new {
                state.undoable_joined(t!("setup.plate"), "plate", |s| put_plate(s, new, None));
            }
            if [&a, &b].iter().any(|r| r.drag_stopped() || r.lost_focus()) {
                state.history.end_joined();
            }
        }
    });

    // Clamping of the active path's setup.
    machine_block(ui, t!("setup.fixtures"), "setup_clamp_grid", |ui| {
        let n_fix = state.cam.fixture_object_ids().len();
        param(ui, "setup.in_work_area");
        match n_fix {
            0 => note(ui, t!("setup.no_fixtures")),
            n => {
                ui.label(format!("{n}"));
            }
        }
        ui.end_row();
        param(ui, "setup.confirmation");
        let Some(tid) = state.cam.active_toolpath else {
            note(ui, t!("setup.select_path_first"));
            ui.end_row();
            return;
        };
        let setup = state
            .cam_engine
            .operations
            .iter()
            .find(|o| o.toolpath_id == Some(tid))
            .and_then(|o| o.setup_id)
            .and_then(|id| state.cam_engine.setup(id));
        let date = state.cam.confirmed_clamping(setup, &state.scene).map(str::to_string);
        let what = match n_fix {
            0 => t!("setup.no_fixtures_confirm").to_string(),
            n => t!("setup.fixtures_as_shown", n = n),
        };
        let mut on = date.is_some();
        let text = match &date {
            Some(d) => t!("setup.confirmed_on", what = what, date = d),
            None => t!("setup.to_confirm", what = what),
        };
        let name = setup.map_or(t!("setup.no_setup"), |s| s.name.as_str());
        if ui
            .checkbox(&mut on, text)
            .on_hover_text(t!("setup.confirm_hint", name = name))
            .changed()
        {
            if on {
                if let Err(e) = state.cam.confirm_clamping(setup, &state.scene) {
                    state.status = e;
                }
            } else {
                state.cam.revoke_clamping(setup);
            }
        }
        ui.end_row();
    });
}

fn wcs_origin(ui: &mut egui::Ui, state: &mut AppState) {
    machine_block(ui, t!("setup.wcs_origin"), "setup_wcs_grid", |ui| {
        if !state.cam.show_wcs {
            named(ui, t!("setup.display"), t!("setup.wcs_display_tip"));
            note(ui, t!("setup.wcs_hidden"));
            ui.end_row();
            return;
        }
        let mut o = state.cam.wcs_origin;
        let mut done = false;
        for (a, v) in [("X", &mut o.x), ("Y", &mut o.y), ("Z", &mut o.z)] {
            named(ui, a, &t!("setup.wcs_axis_tip", axis = a));
            let r = ui.add(egui::DragValue::new(v).speed(0.5).max_decimals(3).unit(" mm"));
            done |= r.drag_stopped() || r.lost_focus();
            ui.end_row();
        }
        if o != state.cam.wcs_origin {
            state.undoable_joined(t!("setup.wcs_origin"), "wcs", |s| s.cam.wcs_origin = o);
        }
        if done {
            state.history.end_joined();
        }
        ui.label("");
        if chrome::icon_button(ui, "wcs_reset", t!("setup.zero")).on_hover_text(t!("setup.zero_hint")).clicked() {
            state.undoable(t!("setup.wcs_origin"), |s| s.cam.reset_wcs());
        }
        ui.end_row();
    });
}

/// The stock without allowance below; the table and the paths follow.
fn flush_bottom(state: &mut AppState) {
    let made = state.cam.flush_stock_bottom(&mut state.scene);
    let flushed = made.is_ok();
    state.status = match made {
        Ok(()) => t!("setup.flushed").into(),
        Err(e) => t!("setup.stock_error", error = e),
    };
    if let Some(m) = state.seat_on_table() {
        state.status = format!("{} · {m}", state.status);
    }
    if flushed {
        let n = state.invalidate_all_paths();
        if n > 0 {
            state.status = format!("{} · {}", state.status, t!("commands.stock_paths_outdated", n = n));
        }
    }
    state.meshes_dirty = true;
}

/// The sacrificial plate put in, changed or taken out (`done`: the status).
fn put_plate(state: &mut AppState, plate: Option<crate::cam::sacrificial_plate::SacrificialPlate>, done: Option<&str>) {
    match state.cam.set_plate(&mut state.scene, plate) {
        Ok(()) => {
            if let Some(d) = done {
                state.status = d.into();
            }
        }
        Err(e) => state.status = e,
    }
    if let Some(m) = state.seat_on_table() {
        state.status = format!("{} · {m}", state.status);
    }
    state.meshes_dirty = true;
}

fn import_placement(ui: &mut egui::Ui, state: &mut AppState) {
    machine_block(ui, t!("setup.import_place"), "setup_import_place_grid", |ui| {
        param(ui, "setup.table_center");
        ui.checkbox(&mut state.place_on_table_on_import, t!("setup.center_on_import"));
        ui.end_row();
        ui.label("");
        note(
            ui,
            t!("setup.import_note"),
        );
        ui.end_row();
    });
}

/// One display option: checkbox with its name, short explanation beside it.
fn view_opt(ui: &mut egui::Ui, on: &mut bool, name: &str, what: &str) -> bool {
    let changed = ui.checkbox(on, name).on_hover_text(what).changed();
    ui.label(egui::RichText::new(what).weak());
    ui.end_row();
    changed
}

/// Group heading plus a two-column grid of options.
fn view_group(ui: &mut egui::Ui, title: &str, add: impl FnOnce(&mut egui::Ui)) {
    ui.add_space(6.0);
    ui.label(egui::RichText::new(title).strong());
    ui.separator();
    egui::Grid::new(("view_group", title))
        .num_columns(2)
        .spacing([18.0, 4.0])
        .min_col_width(190.0)
        .show(ui, add);
}

fn view(ui: &mut egui::Ui, state: &mut AppState) {
    ui.label(
        egui::RichText::new(
            t!("setup.view_note"),
        )
        .weak(),
    );
    view_group(ui, t!("setup.tool"), |ui| {
        let c = &mut state.cam;
        view_opt(ui, &mut c.show_tool_mesh, t!("setup.tool"), t!("setup.v_tool"));
        view_opt(ui, &mut c.show_tool_holder, t!("setup.holder"), t!("setup.v_holder"));
        view_opt(ui, &mut c.show_tool_preview, t!("setup.wireframe"), t!("setup.v_wire"));
    });
    view_group(ui, t!("setup.g_stock"), |ui| {
        if view_opt(ui, &mut state.cam.show_stock, t!("setup.stock_frame"), t!("setup.v_stock_frame")) {
            if let Some(oid) = state.cam.stock_object {
                let _ = state.scene.set_visible(oid, state.cam.show_stock);
            }
        }
        view_opt(
            ui,
            &mut state.cam.show_stock_wire_reference,
            t!("setup.frame_empty"),
            t!("setup.v_frame_empty"),
        );
        if view_opt(ui, &mut state.cam.show_remaining_mesh, t!("setup.rest"), t!("setup.v_rest")) {
            let on = state.cam.show_remaining_mesh;
            state.meshes_dirty |= state.cam.set_remaining_visible(&mut state.scene, on);
        }
        let mut fine = state.cam.rest_fine_display;
        if view_opt(ui, &mut fine, t!("setup.rest_fine"), t!("setup.v_rest_fine")) {
            state.meshes_dirty |= state.cam.set_rest_fine_display(&mut state.scene, fine);
        }
        if view_opt(
            ui,
            &mut state.cam.rest_compare_colors,
            t!("setup.compare_colors"),
            t!("setup.v_compare_colors"),
        ) && state.cam.show_remaining_mesh
        {
            let _ = state.cam.push_remaining_mesh(&mut state.scene);
            state.meshes_dirty = true;
        }
    });
    view_group(ui, t!("setup.g_machine"), |ui| {
        if view_opt(ui, &mut state.cam.show_machine_table, t!("setup.machine_table"), t!("setup.v_table")) {
            state.cam.sync_machine_visibility(&mut state.scene);
        }
        if view_opt(ui, &mut state.cam.show_fixtures, t!("setup.fixtures"), t!("setup.v_fixtures")) {
            state.cam.sync_machine_visibility(&mut state.scene);
        }
        view_opt(ui, &mut state.cam.show_wcs, t!("setup.wcs"), t!("setup.v_wcs"));
    });
    view_group(ui, t!("setup.g_toolpath"), |ui| {
        let c = &mut state.cam;
        view_opt(ui, &mut c.show_machining_progress, t!("setup.progress"), t!("setup.v_progress"));
        view_opt(ui, &mut c.show_feed_colors, t!("setup.feed_colors"), t!("setup.v_feed_colors"));
        view_opt(ui, &mut c.show_program_stops, t!("setup.program_stops"), t!("setup.v_program_stops"));
        view_opt(ui, &mut c.show_tool_changes, t!("setup.tool_change"), t!("setup.v_tool_changes"));
    });
    view_group(ui, t!("setup.g_check"), |ui| {
        let c = &mut state.cam;
        view_opt(ui, &mut c.show_collisions, t!("setup.collisions"), t!("setup.v_collisions"));
        view_opt(ui, &mut c.show_collision_zone, t!("setup.collision_zone"), t!("setup.v_collision_zone"));
        view_opt(ui, &mut c.show_uncertain_collisions, t!("setup.uncertain_spots"), t!("setup.v_uncertain"));
        view_opt(ui, &mut c.show_clearance_warnings, t!("setup.near_misses"), t!("setup.v_near_misses"));
        view_opt(ui, &mut c.show_collision_segments, t!("setup.critical_segments"), t!("setup.v_critical"));
        view_opt(ui, &mut c.show_path_scan_markers, t!("setup.scan_marks"), t!("setup.v_scan"));
        view_opt(ui, &mut c.show_deviation_overlay, t!("setup.deviation_points"), t!("setup.v_deviation"));
    });
    view_group(ui, t!("setup.g_grid"), |ui| {
        view_opt(ui, &mut state.cam.show_heightfield_wire, t!("setup.hf_grid"), t!("setup.v_hf_grid"));
        if view_opt(ui, &mut state.cam.show_occupancy, "Voxel", t!("setup.v_voxel")) && state.cam.show_occupancy {
            state.cam.rebuild_heightfield(false);
        }
        if view_opt(ui, &mut state.cam.show_octree, "Octree", t!("setup.v_octree"))
            && state.cam.show_octree
        {
            // Phase 12.5: async request — do not rebuild HF / block GUI.
            let _ = state.cam.request_octree_async();
        }
    });
}

fn raster(ui: &mut egui::Ui, state: &mut AppState) {
    ui.horizontal_wrapped(|ui| {
        param(ui, "setup.grid_label");
        let mut res = state.cam.heightfield_resolution as u32;
        if ui
            .add(egui::Slider::new(&mut res, 16..=96).text(t!("setup.resolution")))
            .tip(tip("setup.grid_label"))
            .changed()
        {
            state.cam.heightfield_resolution = res as usize;
            state.cam.rebuild_heightfield(true);
            if state.cam.show_remaining_mesh {
                let _ = state.cam.push_remaining_mesh(&mut state.scene);
                state.meshes_dirty = true;
            }
        }
        // Phase 12.1 — Occupancy-based remaining (not HeightField / mesh volume).
        match state.cam.rest_material_display() {
            crate::cam::RestMaterialDisplayKind::Unsupported => {
                if let Some(hf) = &state.cam.heightfield {
                    ui.label(t!(
                        "setup.hf_removed",
                        pct = format!("{:.0}", hf.removed_cell_fraction() * 100.0)
                    ));
                }
            }
            kind => {
                let frac = state
                    .cam
                    .rest_material_remaining_fraction()
                    .unwrap_or(0.0);
                let rem_mm3 = state
                    .cam
                    .rest3d
                    .as_ref()
                    .map(|r| r.remaining_volume_mm3())
                    .unwrap_or(0.0);
                let color = match kind {
                    crate::cam::RestMaterialDisplayKind::Empty => {
                        egui::Color32::from_rgb(220, 140, 40)
                    }
                    crate::cam::RestMaterialDisplayKind::NearEmpty => {
                        egui::Color32::from_rgb(200, 180, 60)
                    }
                    _ => ui.visuals().text_color(),
                };
                ui.colored_label(
                    color,
                    t!(
                        "setup.rest_line",
                        pct = format!("{:.1}", frac * 100.0),
                        vol = format!("{:.0}", rem_mm3),
                        kind = kind.label_de()
                    ),
                );
                if let Some(info) = state.cam.rest3d_raster_info() {
                    let [ax, ay, az] = info.actual_cell_mm;
                    let [nx, ny, nz] = info.grid;
                    ui.label(
                        egui::RichText::new(t!(
                            "setup.cell_line",
                            ax = format!("{ax:.3}"),
                            ay = format!("{ay:.3}"),
                            az = format!("{az:.3}"),
                            nx = nx,
                            ny = ny,
                            nz = nz,
                            e = format!("{:.3}", info.e_max_mm)
                        ))
                        .small(),
                    );
                    if info.capped
                        || ax > info.wanted_cell_mm * 1.05
                        || ay > info.wanted_cell_mm * 1.05
                        || az > info.wanted_cell_mm * 1.05
                    {
                        ui.colored_label(
                            egui::Color32::from_rgb(200, 140, 80),
                            t!("setup.capped", cell = format!("{:.3}", info.wanted_cell_mm)),
                        );
                    } else if matches!(
                        kind,
                        crate::cam::RestMaterialDisplayKind::Empty
                            | crate::cam::RestMaterialDisplayKind::NearEmpty
                    ) {
                        ui.label(
                            egui::RichText::new(
                                t!("setup.small_rest"),
                            )
                            .small()
                            .color(egui::Color32::from_rgb(160, 160, 160)),
                        );
                    }
                }
            }
        }
        if state.cam.show_occupancy {
            ui.separator();
            ui.label("Voxel:");
            let mut ores = state.cam.occupancy_resolution as u32;
            if ui
                .add(egui::Slider::new(&mut ores, 8..=32).text("n³"))
                .tip(t!("setup.voxel_tip"))
                .changed()
            {
                state.cam.occupancy_resolution = ores as usize;
                state.cam.rebuild_occupancy();
            }
            if let Some(g) = &state.cam.occupancy {
                ui.label(t!("setup.occupied", pct = format!("{:.0}", g.occupancy_fraction() * 100.0)));
            }
        }
        if state.cam.show_octree {
            ui.separator();
            ui.label("Octree:");
            let life = state.cam.octree_lifecycle().label();
            ui.label(t!("setup.octree_status", life = life));
            if let crate::cam::octree_async::OctreeLifecycle::Failed { error, .. } =
                state.cam.octree_lifecycle()
            {
                ui.colored_label(
                    egui::Color32::from_rgb(200, 80, 80),
                    t!("setup.error", error = error),
                );
                if crate::ui::chrome::icon_button(ui, "refresh", t!("setup.retry")).clicked() {
                    let _ = state.cam.request_octree_async();
                }
            }
            if matches!(
                state.cam.octree_lifecycle(),
                crate::cam::octree_async::OctreeLifecycle::Building { .. }
            ) {
                ui.spinner();
                ui.label(t!("setup.building"));
            }
            let mut depth = state.cam.octree_max_depth as u32;
            if ui
                .add(egui::Slider::new(&mut depth, 2..=7).text(t!("setup.depth")))
                .tip(t!("setup.octree_tip"))
                .changed()
            {
                state.cam.octree_max_depth = depth as u8;
                state.cam.rebuild_octree();
            }
            if state.cam.octree_is_current() {
                if let Some(t) = &state.cam.octree {
                    ui.label(t!(
                        "setup.leaves",
                        n = t.leaf_count,
                        pct = format!("{:.0}", t.occupancy_fraction() * 100.0)
                    ));
                }
            }
        }
    });
}

fn diagnosis(ui: &mut egui::Ui, state: &mut AppState) {
    // Phase 13.31 — tool assembly coverage (same source as collision / export).
    if let Some(tool) = state.cam.active_tool_spec() {
        if let Some(asm) = tool.assembly_cad.as_ref() {
            for line in asm.gui_lines().into_iter().take(6) {
                ui.label(
                    egui::RichText::new(line)
                        .small()
                        .color(egui::Color32::from_rgb(70, 110, 140)),
                );
            }
        } else if let Some(m) = tool.mount.as_ref() {
            ui.label(
                egui::RichText::new(t!("setup.assembly", holder = m.holder))
                .small()
                .color(egui::Color32::from_rgb(70, 110, 140)),
            );
        } else {
            ui.label(
                egui::RichText::new(
                    t!("setup.assembly_heuristic"),
                )
                .small()
                .color(egui::Color32::from_rgb(140, 110, 70)),
            );
        }
    }

    metrics(ui, state);
    if (!state.cam.collision_diagnostic.items.is_empty()
        || state
            .cam
            .last_path_scan
            .as_ref()
            .is_some_and(|r| !r.hits.is_empty()))
        && ui
            .add_sized([72.0, 22.0], egui::Button::new(t!("setup.next")))
            .clicked()
    {
        if let Some(msg) = state.cam.focus_next_scan_hit() {
            state.status = msg;
        }
    }
    // Phase 14.25 — selected collision diagnostic (read-only; missing fields explicit).
    if !state.cam.collision_diagnostic.items.is_empty() {
        let n = state.cam.collision_diagnostic.items.len();
        let idx = state.cam.collision_diag_focus.min(n - 1);
        state.cam.collision_diag_focus = idx;
        let item = &state.cam.collision_diagnostic.items[idx];
        ui.group(|ui| {
            ui.label(
                egui::RichText::new(t!(
                    "setup.diag_title",
                    i = idx + 1,
                    n = n,
                    severity = item.severity.label_de()
                ))
                .strong(),
            );
            ui.label(t!("setup.diag_kind", v = item.classification.label_de()));
            ui.label(t!("setup.diag_source", v = item.source.kind.label_de()));
            ui.label(t!(
                "setup.diag_operation",
                v = item.source
                    .operation_id
                    .map(|o| format!("{}", o.0))
                    .unwrap_or_else(|| t!("setup.not_available").into())
            ));
            ui.label(t!(
                "setup.diag_tool",
                v = item.source
                    .tool_id
                    .map(|t| format!("{}", t.0))
                    .unwrap_or_else(|| t!("setup.not_available").into())
            ));
            ui.label(t!(
                "setup.diag_component",
                v = item.tool_component
                    .map(|c| c.label_de().to_string())
                    .unwrap_or_else(|| t!("setup.not_available").into())
            ));
            ui.label(t!(
                "setup.diag_geometry",
                v = item.geometry.role.label_de(),
                name = item.geometry
                    .name
                    .as_ref()
                    .map(|n| format!(" ({n})"))
                    .unwrap_or_default()
            ));
            if let Some(p) = item.position {
                ui.label(t!(
                    "setup.diag_position",
                    x = format!("{:.3}", p.world_mm.x),
                    y = format!("{:.3}", p.world_mm.y),
                    z = format!("{:.3}", p.world_mm.z)
                ));
            } else {
                ui.label(t!("setup.diag_no_position"));
            }
            ui.label(t!(
                "setup.diag_segment",
                v = item.segment
                    .segment_index
                    .map(|s| s.to_string())
                    .unwrap_or_else(|| t!("setup.not_available").into())
            ));
            ui.label(t!(
                "setup.diag_distance",
                v = item.distance_mm
                    .map(|d| crate::i18n::units::shown(format!("{d:.4} mm")))
                    .unwrap_or_else(|| t!("setup.not_available").into())
            ));
            ui.label(t!(
                "setup.diag_penetration",
                v = item.penetration_mm
                    .map(|d| crate::i18n::units::shown(format!("{d:.4} mm")))
                    .unwrap_or_else(|| t!("setup.not_available").into())
            ));
            if let Some(reason) = &item.uncertainty_reason {
                ui.label(t!("setup.diag_uncertainty", reason = reason));
            }
        });
    }

}

/// Distances at the tool tip and the state of the collision check.
fn metrics(ui: &mut egui::Ui, state: &AppState) {
    ui.horizontal_wrapped(|ui| {
        let normal = ui.visuals().text_color();
        let mut paint_metric = |text: String, color: egui::Color32| {
            ui.label(egui::RichText::new(text).monospace().color(color));
        };
                if let Some(sdf) = state.cam.tip_clearance {
                    let color = if sdf < 0.0 {
                        egui::Color32::from_rgb(220, 140, 40)
                    } else {
                        normal
                    };
                    paint_metric(format!("SDF {sdf:+.2}"), color);
                }
                if let Some(oct) = state.cam.tip_octree_clearance {
                    let color = if oct < 0.0 {
                        egui::Color32::from_rgb(80, 150, 220)
                    } else {
                        normal
                    };
                    paint_metric(format!("Oct {oct:+.2}"), color);
                }
                if let Some(d) = state.cam.tip_part_distance {
                    paint_metric(t!("setup.part_delta", d = format!("{d:.2}")), normal);
                }
                if let Some(t) = state.cam.tip_axis_hit {
                    paint_metric(t!("setup.axis_t", t = format!("{t:.2}")), normal);
                }
                {
                    use crate::cam::CollisionCheckStatus;
                    let diag = &state.cam.collision_diagnostic;
                    match diag.check_status {
                        CollisionCheckStatus::NotChecked => {
                            paint_metric(
                                t!("setup.coll_unchecked").into(),
                                egui::Color32::from_rgb(160, 160, 160),
                            );
                        }
                        CollisionCheckStatus::CheckedClear => {
                            paint_metric(
                                t!("setup.coll_ok").into(),
                                egui::Color32::from_rgb(80, 180, 100),
                            );
                        }
                        CollisionCheckStatus::CheckedWithFindings => {
                            paint_metric(
                                t!("setup.coll_findings", n = diag.items.len()),
                                egui::Color32::from_rgb(255, 70, 50),
                            );
                        }
                    }
                }
                if let Some(report) = &state.cam.last_path_scan {
                    let color = if report.hits.is_empty() {
                        egui::Color32::from_rgb(80, 180, 100)
                    } else {
                        egui::Color32::from_rgb(255, 70, 50)
                    };
                    paint_metric(
                        if report.hits.is_empty() {
                            format!("Scan OK ({})", report.samples)
                        } else {
                            format!("Scan {}×", report.hits.len())
                        },
                        color,
                    );
                }
    });
}

fn rest_material(ui: &mut egui::Ui, state: &mut AppState) {
    ui.horizontal_wrapped(|ui| {
        ui.separator();
        ui.label(t!("setup.compare_title"));
        if ui
            .add_sized([140.0, 22.0], egui::Button::new(t!("setup.compare")))
            .on_hover_text(t!("setup.compare_hint"))
            .clicked()
        {
            match state.document.as_ref() {
                Some(doc) => match state
                    .cam
                    .run_rest_material_comparison(doc, &state.scene)
                {
                    Ok(msg) => {
                        state.status = t!("setup.compare_status", msg = msg);
                        state.cam.show_deviation_overlay = true;
                    }
                    Err(e) => state.status = t!("setup.compare_status", msg = e),
                },
                None => state.status = t!("setup.compare_no_step").into(),
            }
        }
        if let Some(doc) = state.document.as_ref() {
            if let Some(cmp) = state.cam.current_rest_material_comparison(doc) {
                ui.label(
                    egui::RichText::new(t!(
                        "setup.compare_line",
                        rest = format!("{:.0}", cmp.remaining_material_volume),
                        gouge = format!("{:.0}", cmp.gouge_volume),
                        short = format!("{:.0}", cmp.insufficient_stock_volume),
                        boundary = cmp.boundary_uncertain_cells
                    ))
                    .small(),
                );
            } else if state.cam.last_rest_material_comparison.is_some() {
                ui.colored_label(
                    egui::Color32::from_rgb(200, 140, 80),
                    t!("setup.compare_stale"),
                );
            }
        }
        if let Some(diag) = &state.cam.last_classical_export_diagnosis {
            let (cr, cg, cb) = diag.release.ui_color_rgb();
            ui.label(
                egui::RichText::new(t!(
                    "setup.classic_export",
                    status = diag.gui_status,
                    collision = diag.collision.label_de(),
                    ms = format!("{:.1}", diag.analyze_ms)
                ))
                .small()
                .color(egui::Color32::from_rgb(cr, cg, cb)),
            );
            if let Some(name) = &diag.obstacle_name {
                ui.label(
                    egui::RichText::new(t!(
                        "setup.obstacle",
                        name = name,
                        component = diag.collision_component
                            .as_ref()
                            .map(|c| format!(" · {c}"))
                            .unwrap_or_default()
                    ))
                    .small()
                    .color(egui::Color32::from_rgb(160, 100, 60)),
                );
            }
            if let Some(u) = &diag.uncertainty {
                ui.label(
                    egui::RichText::new(t!("setup.uncertain", u = u))
                        .small()
                        .color(egui::Color32::from_rgb(180, 120, 40)),
                );
            }
            for line in diag.coverage_lines.iter().take(8) {
                ui.label(
                    egui::RichText::new(line.as_str())
                        .small()
                        .color(egui::Color32::from_rgb(cr, cg, cb)),
                );
            }
        }
    });
}

#[cfg(test)]
mod tests {
    /// 2026-12-21: with inches chosen no page of the setup shows a length in
    /// mm (fields, notes, tables); in mm they do.
    #[test]
    fn every_setup_page_shows_inches() {
        use crate::i18n::units::{Unit, set_unit};
        let mut s = crate::app::state::AppState::default();
        s.cam.tool_library.machine.plasma.materials = vec![crate::cam::plasma::PlasmaMaterial::example()];
        let ctx = egui::Context::default();
        let texts = |s: &mut crate::app::state::AppState| {
            let mut found = Vec::new();
            for page in super::pages() {
                let out = ctx.run(egui::RawInput::default(), |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| egui::ScrollArea::vertical().show(ui, |ui| (page.body)(ui, s)));
                });
                fn walk(shape: &egui::Shape, out: &mut Vec<String>) {
                    match shape {
                        egui::Shape::Text(t) => out.push(t.galley.text().to_string()),
                        egui::Shape::Vec(v) => v.iter().for_each(|s| walk(s, out)),
                        _ => {}
                    }
                }
                out.shapes.iter().for_each(|c| walk(&c.shape, &mut found));
            }
            found
        };
        let mm_number = |t: &str| {
            let b = t.as_bytes();
            t.match_indices("mm").any(|(i, _)| {
                let after = t[i + 2..].chars().next();
                let mut k = i;
                if k > 0 && b[k - 1] == b' ' {
                    k -= 1;
                }
                k > 0 && b[k - 1].is_ascii_digit() && after.is_none_or(|c| !c.is_alphanumeric())
            })
        };
        let mm: Vec<String> = texts(&mut s).into_iter().filter(|t| mm_number(t)).collect();
        assert!(mm.len() > 30, "{mm:?}");
        set_unit(Unit::Inch);
        let found = texts(&mut s);
        set_unit(Unit::Mm);
        // The material's own name stays as it was entered.
        let m = &s.cam.tool_library.machine;
        let names = [&m.plasma, &m.laser].map(|c| c.materials[0].name.as_str());
        let left: Vec<&String> = found.iter().filter(|t| mm_number(t) && !names.iter().any(|n| t.contains(n))).collect();
        assert!(left.is_empty(), "{left:?}");
        assert!(found.iter().filter(|t| t.contains(" in")).count() > 30, "{found:?}");
    }

    /// Every label shown with `param` / `sub_param` has its text and its
    /// tooltip (`{key}_tip`) in every language.
    #[test]
    fn every_setup_parameter_has_a_tooltip() {
        use crate::i18n::{table, Lang};
        let src = include_str!("setup_window.rs");
        let mut keys = Vec::new();
        for pat in ["param(ui, \"", "sub_param(ui, \""] {
            let mut rest = src;
            while let Some(i) = rest.find(pat) {
                rest = &rest[i + pat.len()..];
                keys.push(rest[..rest.find('"').unwrap()].to_string());
            }
        }
        assert!(keys.len() > 60, "{}", keys.len());
        let cols = ["name", "thickness", "kerf", "feed", "pierce_height", "pierce_delay", "cut_height", "amps", "power"];
        keys.extend(cols.iter().map(|c| format!("setup.plasma.col_{c}")));
        for lang in Lang::BUILT_IN {
            let t = table(lang);
            for k in &keys {
                assert!(t.contains_key(k.as_str()), "{k} fehlt in lang/{}.toml", lang.code());
                let tip = format!("{k}_tip");
                assert!(t.get(tip.as_str()).is_some_and(|s| s.len() > 20), "{tip} fehlt in lang/{}.toml", lang.code());
            }
        }
    }

    /// 2026-12-20: a setup change the paths depend on (clearance, axes,
    /// holder) marks every operation with a path outdated; one they do not
    /// (the machine's name) leaves them.
    #[test]
    fn a_setup_change_outdates_the_paths() {
        use crate::scene::object_id::{FeatureId, OperationId, ToolpathId};
        let mut s = crate::app::state::AppState::default();
        let mut op = crate::cam::operations::defaults_for_kind(OperationId(1), FeatureId(1), crate::cam::OperationKind::PocketMilling);
        op.toolpath_id = Some(ToolpathId(1));
        s.cam_engine.operations.push(op);
        let before = super::path_inputs(&s);
        s.cam.tool_library.machine.name = "andere".into();
        assert_eq!(super::path_inputs(&s), before);
        for change in [
            |s: &mut crate::app::state::AppState| s.cam.clearance_z += 5.0,
            |s: &mut crate::app::state::AppState| s.cam.tool_library.machine.spindle_housing_d += 10.0,
            |s: &mut crate::app::state::AppState| s.cam.tool_library.default_holder = "anderer".into(),
        ] {
            let before = super::path_inputs(&s);
            change(&mut s);
            assert_ne!(super::path_inputs(&s), before);
        }
        super::paths_outdated(&mut s);
        assert!(s.cam.outdated_ops.contains(&OperationId(1)), "{}", s.status);
    }
}

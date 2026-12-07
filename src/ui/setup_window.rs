//! Setup window: machine, holder, limits, clamping, display and diagnosis —
//! everything that is not needed to play a path.

use crate::app::state::AppState;
use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryConfig};
use crate::cam::tool_library::MachineClass;
use crate::ui::chrome::{self, IconKind};
use eframe::egui;
use glam::DVec3;

type Body = fn(&mut egui::Ui, &mut AppState);

/// One page of the setup window: title (also the key of [`open_section`]),
/// subtitle, navigation icon, contents.
struct Page {
    title: &'static str,
    subtitle: &'static str,
    icon: IconKind,
    body: Body,
}

/// Navigation of the setup window, in groups (as the operation window).
const GROUPS: &[(&str, &[Page])] = &[
    (
        "Maschine",
        &[
            Page { title: "Maschine und Achsen", subtitle: "Maschinenklasse, Spindel und Rotationsachsen", icon: IconKind::Machine, body: machine },
            Page { title: "Standard-Halter", subtitle: "Werkzeughalter und Haltermaße der Werkzeuge", icon: IconKind::Tool, body: holder },
            Page { title: "Arbeitsraum (Soft-Limits)", subtitle: "Verfahrgrenzen der Maschine", icon: IconKind::Grid, body: soft_limits },
            Page { title: "Sicherheit", subtitle: "Sicherheitshöhe, Einfahren von außen und Sperrbereiche", icon: IconKind::View, body: safety },
        ],
    ),
    (
        "Werkstück",
        &[
            Page { title: "Spannen und Opferplatte", subtitle: "Opferplatte unter dem Rohteil und Bestätigung der Spannmittel", icon: IconKind::Stock, body: clamping },
            Page { title: "Nullpunkt (WCS)", subtitle: "Werkstück-Nullpunkt der Bahnen und des Exports", icon: IconKind::Wcs, body: wcs_origin },
            Page { title: "Lage beim Import", subtitle: "Importiertes Teil auf die Tischmitte setzen", icon: IconKind::Stock, body: import_placement },
        ],
    ),
    (
        "Anzeige und Prüfung",
        &[
            Page { title: "Anzeige", subtitle: "Darstellung im Viewport", icon: IconKind::Shaded, body: view },
            Page { title: "Simulation (Raster)", subtitle: "Auflösung des Materialmodells", icon: IconKind::Tess, body: raster },
            Page { title: "Prüfung und Diagnose", subtitle: "Kollisionsprüfung und Kennzahlen", icon: IconKind::Scan, body: diagnosis },
            Page { title: "Restmaterial und Export", subtitle: "Restmaterial-Anzeige und NC-Export", icon: IconKind::Export, body: rest_material },
        ],
    ),
];

const WIN_W: f32 = 920.0;
const WIN_H: f32 = 620.0;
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
    q.is_empty() || p.title.to_lowercase().contains(&q) || p.subtitle.to_lowercase().contains(&q)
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
            (p.body)(ui, state);
        });
    ui.add_space(8.0);
}

fn page_head(ui: &mut egui::Ui, p: &Page) {
    ui.add_space(4.0);
    ui.label(egui::RichText::new(p.title).size(20.0).strong());
    ui.label(egui::RichText::new(p.subtitle).weak());
    ui.add_space(12.0);
}

pub fn show(ctx: &egui::Context, state: &mut AppState) {
    if !state.show_setup_window {
        return;
    }
    let t = crate::ui::theme::tokens();
    let mut current: String = ctx
        .data(|d| d.get_temp::<String>(page_key()))
        .unwrap_or_else(|| GROUPS[0].1[0].title.to_string());
    let mut search: String = ctx.data(|d| d.get_temp::<String>(search_key())).unwrap_or_default();
    let search_id = egui::Id::new("setup_window_search");
    let mut open = true;
    let mut close = false;
    egui::Window::new("Setup")
        .id(egui::Id::new("setup_window"))
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .movable(true)
        .default_pos(ctx.screen_rect().center() - egui::vec2(WIN_W * 0.5, WIN_H * 0.5))
        .show(ctx, |ui| {
            ui.set_width(WIN_W);
            ui.set_max_width(WIN_W);
            ui.set_height(WIN_H);
            if ui.input(|i| i.modifiers.command && i.key_pressed(egui::Key::F)) {
                ui.memory_mut(|m| m.request_focus(search_id));
            }
            // —— Header ——
            ui.horizontal(|ui| {
                let (r, _) = ui.allocate_exact_size(egui::vec2(22.0, 22.0), egui::Sense::hover());
                chrome::paint_icon(ui.painter(), r, IconKind::Machine, t.accent);
                ui.label(egui::RichText::new("Setup").strong().size(15.0));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut search)
                            .id(search_id)
                            .hint_text("Einstellung suchen   Strg F")
                            .desired_width(220.0),
                    );
                });
            });
            ui.separator();
            let body_h = WIN_H - 92.0;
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
                                    ui.label(egui::RichText::new(*group).small().strong().color(t.text_dim));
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
                                            p.title,
                                            egui::FontId::proportional(13.0),
                                            col,
                                        );
                                        if resp.clicked() {
                                            current = p.title.to_string();
                                        }
                                    }
                                }
                                if !any {
                                    ui.label(egui::RichText::new("keine Treffer").small().weak().italics());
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
                    egui::RichText::new("Änderungen gelten sofort und werden gespeichert.")
                        .small()
                        .weak(),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let b = egui::Button::new(
                        egui::RichText::new("Schließen").strong().color(egui::Color32::WHITE),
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

/// Shows the page `title` (e.g. from „→ Setup, Standard-Halter“).
#[allow(dead_code)]
pub fn open_section(ctx: &egui::Context, title: &str) {
    if let Some(p) = pages().find(|p| p.title == title || title.starts_with(p.title) || p.title.starts_with(title)) {
        ctx.data_mut(|d| d.insert_temp(page_key(), p.title.to_string()));
    }
}

/// Library changed here: save it and refresh the tools of the session.
pub(crate) fn library_changed(state: &mut AppState) {
    if let Err(e) = state.cam.save_tool_library() {
        state.status = format!("Setup nicht gespeichert: {e}");
    }
    crate::ui::tool_table::sync_tools(state);
    state.meshes_dirty = true;
}

/// A titled block of the machine page: frame, heading, two-column grid
/// (labels left-aligned, values right of them).
fn machine_block(ui: &mut egui::Ui, title: &str, id: &str, add: impl FnOnce(&mut egui::Ui)) {
    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.label(egui::RichText::new(title).strong());
        ui.add_space(2.0);
        egui::Grid::new(id).num_columns(2).spacing([16.0, 6.0]).min_col_width(130.0).show(ui, add);
    });
    ui.add_space(4.0);
}

/// Grey short note after a value.
/// Chuck measures from the chuck STEP the machine uses (`own` empty: the
/// shipped one).
fn chuck_dims_for(own: &str) -> Result<(f64, f64, f64), String> {
    let path = crate::cam::machine::chuck_step_path(own).ok_or("Futter-STEP nicht gefunden")?;
    crate::cam::machine::chuck_dims_from_model(&path)
}

fn note(ui: &mut egui::Ui, text: &str) {
    ui.label(egui::RichText::new(text).small().weak());
}

fn machine(ui: &mut egui::Ui, state: &mut AppState) {
    let before = state.cam.tool_library.machine.clone();
    let m = &mut state.cam.tool_library.machine;
    let mut commit = false;
    let value = |ui: &mut egui::Ui, v: &mut f64, lo: f64, hi: f64, suffix: &str, speed: f64| -> bool {
        let r = ui.add(egui::DragValue::new(v).range(lo..=hi).suffix(suffix).speed(speed));
        r.drag_stopped() || r.lost_focus()
    };
    machine_block(ui, "Maschine", "setup_machine_grid", |ui| {
        ui.label("Name");
        commit |= ui.add(egui::TextEdit::singleline(&mut m.name).desired_width(200.0)).lost_focus();
        ui.end_row();
    });
    machine_block(ui, "Spindel", "setup_spindle_grid", |ui| {
        ui.label("Drehzahl");
        ui.horizontal(|ui| {
            commit |= value(ui, &mut m.spindle_rpm_min, 100.0, 60_000.0, " U/min", 10.0);
            ui.label("bis");
            commit |= value(ui, &mut m.spindle_rpm_max, 100.0, 60_000.0, " U/min", 10.0);
        });
        ui.end_row();
        ui.label("Leistung");
        ui.horizontal(|ui| {
            commit |= value(ui, &mut m.spindle_power_kw, 0.0, 100.0, " kW", 0.05);
            note(ui, "0 = unbekannt · bestimmt die Zustellung aller Fräsoperationen");
        });
        ui.end_row();
        ui.label("Wirkungsgrad η");
        ui.horizontal(|ui| {
            commit |= value(ui, &mut m.efficiency, 0.3, 1.0, "", 0.01);
            note(ui, "Anteil der Spindelleistung an der Schneide · Sandvik rechnet mit 0,8");
        });
        ui.end_row();
        ui.label("Drehmoment");
        ui.horizontal(|ui| {
            commit |= value(ui, &mut m.spindle_torque_nm, 0.0, 2000.0, " Nm", 0.1);
            note(ui, "0 = unbekannt · Warnung, wenn Mc / η darüber liegt");
        });
        ui.end_row();
        ui.label("Werkzeugwechsel");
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
        ui.label("Rückzug (G53 Z)");
        ui.horizontal(|ui| {
            commit |= value(ui, &mut m.retract_g53_z, -2000.0, 2000.0, " mm", 0.5);
            note(ui, "Maschinen-Z vor Werkzeugwechsel und Drehung (LinuxCNC meist 0 = oben)");
        });
        ui.end_row();
        ui.label("Aufnahme");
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
            if m.spindle_mount.direct_er().is_some() {
                ui.horizontal(|ui| {
                    ui.label("Gehäuse Ø");
                    commit |= value(ui, &mut m.spindle_housing_d, 10.0, 300.0, " mm", 0.5);
                    ui.label("Mutter → Gehäuse");
                    commit |= value(ui, &mut m.spindle_nose_len, 0.0, 200.0, " mm", 0.5);
                    ui.label("Länge");
                    commit |= value(ui, &mut m.spindle_housing_len, 10.0, 600.0, " mm", 1.0);
                });
                note(ui, "Kollisionskontur: Spannmutter, Spindelnase, Gehäuse");
            } else {
                note(ui, "bestimmt die Halter im Katalog (Standard-Halter unten)");
            }
            if m.spindle_mount.assumed() {
                // No source for this flange / collar: measured values replace
                // the assumption (accepted 2026-12-04).
                let t = m.spindle_mount.taper().unwrap_or(crate::cam::holder_catalog::ISO20);
                let mut measured = m.spindle_flange.is_some();
                if ui
                    .checkbox(&mut measured, "Flansch/Bund am Halter gemessen")
                    .on_hover_text("Ohne Messung rechnet die Kollision mit angenommenen Maßen (keine Herstellerzeichnung gefunden).")
                    .changed()
                {
                    m.spindle_flange = measured.then_some(crate::cam::tool_library::MeasuredFlange {
                        flange_d: t.flange_d,
                        flange_t: t.flange_t,
                        standoff: t.standoff,
                    });
                    commit = true;
                }
                if let Some(f) = m.spindle_flange.as_mut() {
                    ui.horizontal(|ui| {
                        ui.label("Ø");
                        commit |= value(ui, &mut f.flange_d, 5.0, 200.0, " mm", 0.1);
                        ui.label("Dicke");
                        commit |= value(ui, &mut f.flange_t, 1.0, 60.0, " mm", 0.1);
                        ui.label("Spindelanlage → Flansch");
                        commit |= value(ui, &mut f.standoff, 0.0, 30.0, " mm", 0.1);
                    });
                } else {
                    ui.colored_label(
                        ui.visuals().warn_fg_color,
                        egui::RichText::new(format!(
                            "Flansch-/Bundmaße ohne Quelle angenommen (Ø{} × {} mm) — am Halter nachmessen",
                            t.flange_d, t.flange_t
                        ))
                        .small(),
                    );
                }
            }
        });
        ui.end_row();
        ui.label("Hochlauf");
        ui.horizontal(|ui| {
            commit |= value(ui, &mut m.spindle_start_s, 0.0, 60.0, " s", 0.1);
            note(ui, "Wartezeit nach dem Einschalten (NC-Export)");
        });
        ui.end_row();
        ui.label("Steifigkeit");
        ui.vertical(|ui| {
            ui.horizontal(|ui| {
                commit |= value(ui, &mut m.stiffness_pct, 1.0, 100.0, " %", 0.5);
                note(ui, "Zustellung aus der Leistung × dieser Anteil");
            });
            note(
                ui,
                match m.class() {
                    MachineClass::Hobby => "unter 100 % = Portalmaschine: adaptives Räumen ae 10 % Dc · Bohren vc −25 %",
                    MachineClass::Industry => "100 % = Industriemaschine: adaptives Räumen ae 15 % Dc · Bohren vc nach Tabelle",
                },
            );
        })
        .response
        .on_hover_text(
            "Die Zustellung der Fräsoperationen wird zuerst aus der vollen Spindelleistung \
             berechnet und dann auf diesen Anteil gesenkt (Steifigkeit des Gestells). \
             Vorschub und Spandicke bleiben. Eine Einstellung, keine Formel. Bei 100 % \
             gelten die Werte für Industriemaschinen, darunter die für Portalmaschinen.",
        );
        ui.end_row();
    });
    machine_block(ui, "Achsen", "setup_axes_grid", |ui| {
        ui.label("Anzahl");
        let rotary = !matches!(m.kinematics.rotary, RotaryConfig::NotPresent);
        ui.vertical(|ui| {
            if ui.radio(!rotary, "3 (X/Y/Z)").clicked() {
                m.kinematics.rotary = RotaryConfig::NotPresent;
            }
            if ui.radio(rotary, "3+1 (Drehachse nur positionierend)").clicked() && !rotary {
                m.kinematics.rotary = RotaryConfig::Unconfigured;
            }
        });
        ui.end_row();
        if !matches!(m.kinematics.rotary, RotaryConfig::NotPresent) {
            ui.label("Drehachse");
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
                        let text = format!("{} um {}", name.label(), ["X", "Y", "Z"][name as usize]);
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
                if ui.radio(now.is_none(), "nicht eingerichtet").clicked() {
                    m.kinematics.rotary = RotaryConfig::Unconfigured;
                }
            });
            ui.end_row();
            if let RotaryConfig::Configured(a) = &mut m.kinematics.rotary {
                ui.label("Verfahrgrenzen");
                ui.horizontal(|ui| {
                    let mut known = a.limits_deg.is_some();
                    if ui.checkbox(&mut known, "bekannt").changed() {
                        a.limits_deg = known.then_some((-90.0, 90.0));
                    }
                    if let Some((lo, hi)) = &mut a.limits_deg {
                        ui.add(egui::DragValue::new(lo).range(-36_000.0..=*hi).suffix(" °"));
                        ui.label("bis");
                        ui.add(egui::DragValue::new(hi).range(*lo..=36_000.0).suffix(" °"));
                    }
                });
                ui.end_row();
            }
            if let RotaryConfig::Configured(a) = &mut m.kinematics.rotary {
                ui.label("Achsmitte");
                ui.vertical(|ui| {
                    let mut known = a.center_wcs.is_some();
                    if ui.checkbox(&mut known, "bekannt (in G54)").changed() {
                        a.center_wcs = known.then_some(DVec3::ZERO);
                    }
                    if let Some(c) = &mut a.center_wcs {
                        ui.horizontal(|ui| {
                            for (l, v) in [("X", &mut c.x), ("Y", &mut c.y), ("Z", &mut c.z)] {
                                ui.label(l);
                                ui.add(egui::DragValue::new(v).speed(0.1).suffix(" mm"));
                            }
                        });
                        note(ui, "ein Nullpunkt G54 für alle Drehlagen — das Programm rechnet um die Achse um");
                    } else {
                        note(ui, "unbekannt: jede Drehlage hat ihren eigenen Nullpunkt (nach dem Drehen antasten)");
                    }
                });
                ui.end_row();
                ui.label("Drehsinn");
                ui.vertical(|ui| {
                    ui.checkbox(&mut a.reversed, "umgekehrt (gegen die Rechte-Hand-Regel)");
                    note(ui, "Rechte Hand: Daumen in +X (A) — positive Drehung in Fingerrichtung. Im Zweifel ohne Werkstück prüfen.");
                });
                ui.end_row();
                // Three-jaw chuck and where the axis stands (accepted
                // 2026-12-06): needed for „Auf A-Achse spannen“.
                ui.label("Futter / Achslage");
                ui.vertical(|ui| {
                    let mut known = a.chuck.is_some();
                    if ui.checkbox(&mut known, "Dreibackenfutter eingetragen").changed() {
                        // Measures from the chuck model, start position on the
                        // table at the −axis edge, not aligned (2026-12-06).
                        a.chuck = if known {
                            match chuck_dims_for(&m.chuck_step) {
                                Ok(dims) => Some(crate::cam::machine_kinematics::RotaryChuck::at_start(dims, a.axis_machine.normalize())),
                                Err(e) => {
                                    state.status = e;
                                    None
                                }
                            }
                        } else {
                            None
                        };
                    }
                    if let Some(c) = &mut a.chuck {
                        let place_before = (c.axis_height, c.axis_cross, c.face_pos);
                        for (label, v, tip) in [
                            ("Achshöhe über Tisch", &mut c.axis_height, "Achsmitte über der Tischoberseite (Datenblatt des Teilapparats)"),
                            ("Lage quer zur Achse", &mut c.axis_cross, "Abstand der Achse von der Tischmitte, quer zur Achse in der Tischebene"),
                            ("Futter-Planfläche", &mut c.face_pos, "Lage der Futter-Planfläche entlang der Achse, von der Tischmitte"),
                            ("Futter-Ø", &mut c.chuck_d, "Außendurchmesser des Futters (auch Hülle der Backen)"),
                            ("Futterlänge", &mut c.body_len, "Länge des Futterkörpers hinter der Planfläche"),
                            ("Backenüberstand", &mut c.jaw_len, "So weit ragen die Backen vor die Planfläche"),
                        ] {
                            ui.horizontal(|ui| {
                                ui.label(label).on_hover_text(tip);
                                ui.add(egui::DragValue::new(v).speed(0.5).suffix(" mm")).on_hover_text(tip);
                            });
                        }
                        // A position typed in counts as aligned.
                        if (c.axis_height, c.axis_cross, c.face_pos) != place_before {
                            c.aligned = true;
                        }
                        if !c.is_valid() {
                            note(ui, "unvollständig: Achshöhe, Futter-Ø und Futterlänge > 0 eintragen");
                        } else if c.aligned {
                            note(ui, "Lage ausgerichtet");
                        } else {
                            note(ui, "Lage noch nicht ausgerichtet — Vorbereiten → Maschine → Futter (Startlage: auf dem Tisch am Rand −X)");
                        }
                        let (d, l, j) = crate::cam::chuck_model::K11_100;
                        note(ui, &format!("typisch K11-100: Ø {d:.0}, Länge {l:.0}, Backenüberstand {j:.0} mm (Annahme — nachmessen)"));
                    }
                });
                ui.end_row();
                if a.chuck.is_some() {
                    ui.label("Futter-Modell");
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            let shown = if m.chuck_step.is_empty() { "Standard (futter_k11_100.step)".to_string() } else { m.chuck_step.clone() };
                            ui.label(egui::RichText::new(shown).small());
                            if crate::ui::chrome::icon_button(ui, "path_load", "Futter-STEP…")
                                .on_hover_text("Eigene STEP-Datei des Futters (Achse +X, Planfläche bei X 0)")
                                .clicked()
                            {
                                if let Some(p) = rfd::FileDialog::new().add_filter("STEP", &["step", "stp"]).pick_file() {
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
                            if !m.chuck_step.is_empty() && crate::ui::chrome::icon_button(ui, "undo", "Standard").clicked() {
                                m.chuck_step.clear();
                                if let (Ok((d, l, j)), Some(c)) = (chuck_dims_for(""), a.chuck.as_mut()) {
                                    (c.chuck_d, c.body_len, c.jaw_len) = (d, l, j);
                                }
                            }
                        });
                        let on = state.chuck_align;
                        if crate::ui::chrome::icon_button(ui, "fixtures", if on { "Fertig" } else { "Futter ausrichten" })
                            .on_hover_text("Futter mit dem 3-Achsen-Gizmo in der Ansicht verschieben (Raster 1 mm, Shift 0,1 mm); Esc beendet")
                            .clicked()
                        {
                            state.chuck_align = !on;
                        }
                        note(ui, "Futter ist ein Maschinenteil wie der Tisch: außerhalb von „Futter ausrichten“ nicht verschiebbar.");
                    });
                    ui.end_row();
                }
                ui.label("Klemmen / Lösen");
                ui.horizontal(|ui| {
                    commit |= ui.add(egui::TextEdit::singleline(&mut m.rotary_clamp).hint_text("z. B. M64 P0").desired_width(90.0)).lost_focus();
                    commit |= ui.add(egui::TextEdit::singleline(&mut m.rotary_unclamp).hint_text("z. B. M65 P0").desired_width(90.0)).lost_focus();
                    note(ui, "leer = keine Klemmung");
                });
                ui.end_row();
                ui.label("Ausgabe");
                ui.checkbox(&mut m.kinematics.postprocessor_rotary_output, "NC-Programm gibt die Drehachse aus");
                ui.end_row();
            }
            ui.label("Werkstück spannen");
            ui.vertical(|ui| {
                ui.horizontal(|ui| {
                    ui.label("Einspannlänge");
                    ui.add(egui::DragValue::new(&mut state.mount_clamp_len).range(0.0..=500.0).speed(0.5).suffix(" mm"));
                    ui.checkbox(&mut state.mount_flip, "anderes Ende ins Futter");
                });
                note(ui, "Vorbereiten → Lage → „Auf A-Achse“: Teilachse auf die Drehachse, G54 an der freien Stirnfläche.");
            });
            ui.end_row();
            ui.label("");
            note(ui, "Aufspannungen mit Drehlage: Export → NC-Programm (Rückzug G53, Drehachse, Klemmung).");
            ui.label("");
            note(ui, "Spannmittel gelten als mitdrehend (Futter/Reitstock); Tisch, Arbeitsraum und Opferplatte drehen nicht mit.");
            ui.end_row();
        }
    });
    let kin = m.kinematics;
    let changed_kin = kin != before.kinematics;
    let chuck_file = m.chuck_step != before.chuck_step;
    if commit || changed_kin || chuck_file {
        library_changed(state);
    }
    if changed_kin {
        state.cam_engine.machine_kinematics = kin;
        state.status = "Achsen geändert — Plan neu berechnen (Planen → Auto-Plan)".into();
    }
    // The chuck (machine part) follows its data and file.
    if changed_kin || chuck_file {
        state.cam.sync_chuck_object(&mut state.scene);
    }
}

fn holder(ui: &mut egui::Ui, state: &mut AppState) {
    let lib = &mut state.cam.tool_library;
    let before = lib.default_holder.clone();
    ui.horizontal_wrapped(|ui| {
        ui.label("Standard-Halter");
        egui::ComboBox::from_id_salt("setup_default_holder")
            .width(240.0)
            .selected_text(if lib.default_holder.is_empty() {
                "— keiner —"
            } else {
                lib.default_holder.as_str()
            })
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut lib.default_holder, String::new(), "— keiner —");
                for name in lib.holder_names() {
                    ui.selectable_value(&mut lib.default_holder, name.clone(), &name);
                }
            });
        if crate::ui::chrome::icon_button(ui, "tool", "Werkzeugtabelle…").clicked() {
            state.tool_table.open = true;
            state.tool_table.pick_for_op = false;
        }
    });
    let lib = &state.cam.tool_library;
    ui.label(
        egui::RichText::new(
            "Halter aus dem Katalog passend zur Spindelaufnahme (Maschine); eigene Halter: \
             Werkzeugtabelle → Import… (Fusion-Format).",
        )
        .small()
        .weak(),
    );
    ui.label(
        egui::RichText::new(
            "Gilt für alle Werkzeuge. Ohne Angabe beim Werkzeug wird mit der kürzestmöglichen \
             Auskraglänge gerechnet (Halter direkt über der Schneide); weiter auszuspannen ist \
             sicherer. Kürzer darf nicht gespannt werden.",
        )
        .small()
        .weak(),
    );
    // Picture of the chosen holder.
    let holder = lib.holder(&lib.default_holder);
    match holder {
        Some(h) => holder_sketch(ui, &h.segments),
        None => {
            ui.label(egui::RichText::new("— kein Halter gewählt —").weak());
        }
    }
    if state.cam.tool_library.default_holder != before {
        library_changed(state);
        state.status = "Standard-Halter geändert — Bahnen prüfen".into();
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
    painter.text(Pos2::new(xl - 6.0, (yb + yt) * 0.5), Align2::RIGHT_CENTER, format!("{total:.0} mm"), small.clone(), t.text_dim);
    // Tool hinted below the nose.
    let tw = ((segs[0].lower_diameter * 0.35) as f32 * k).clamp(4.0, 18.0);
    let tool = Rect::from_min_max(Pos2::new(cx - tw * 0.5, base), Pos2::new(cx + tw * 0.5, base + tool_px - 6.0));
    painter.rect_filled(tool, 1.0, t.accent.gamma_multiply(0.55));
    painter.text(Pos2::new(cx + tw * 0.5 + 6.0, base + tool_px * 0.5 - 3.0), Align2::LEFT_CENTER, "Werkzeug", small, t.text_dim);
    let _ = Rect::NOTHING;
}

fn soft_limits(ui: &mut egui::Ui, state: &mut AppState) {
    machine_block(ui, "Arbeitsraum", "setup_envelope_grid", |ui| {
        ui.label("Soft-Limits");
        ui.horizontal(|ui| {
            ui.checkbox(&mut state.cam.work_envelope_enabled, "prüfen");
            ui.checkbox(&mut state.cam.show_work_envelope, "Raum anzeigen");
        });
        ui.end_row();
        // Machine data: travel of the tool tip on the table.
        let before = state.cam.tool_library.machine.work_envelope;
        let mut entered = before.is_some();
        ui.label("Verfahrbereich");
        ui.horizontal(|ui| {
            if ui.checkbox(&mut entered, "eingetragen").changed() {
                // Start from the table model (X/Y); Z has no source: 0 =
                // to be entered (invalid until then).
                let t = state.cam.table_aabb();
                let h = t.size() * 0.5;
                state.cam.tool_library.machine.work_envelope = entered.then_some(
                    crate::cam::tool_library::WorkEnvelope { x_min: -h.x, x_max: h.x, y_min: -h.y, y_max: h.y, z_max: 0.0 },
                );
            }
        });
        ui.end_row();
        if let Some(w) = state.cam.tool_library.machine.work_envelope.as_mut() {
            let field = |ui: &mut egui::Ui, v: &mut f64| {
                ui.add(egui::DragValue::new(v).range(-5000.0..=5000.0).speed(1.0).suffix(" mm"));
            };
            for (label, lo, hi) in [("X", &mut w.x_min, &mut w.x_max), ("Y", &mut w.y_min, &mut w.y_max)] {
                ui.label(format!("{label} von / bis"));
                ui.horizontal(|ui| {
                    field(ui, lo);
                    ui.label("…");
                    field(ui, hi);
                });
                ui.end_row();
            }
            ui.label("Z bis");
            ui.horizontal(|ui| {
                field(ui, &mut w.z_max);
                ui.label("über der Tischoberseite");
            });
            ui.end_row();
        }
        ui.label("");
        note(ui, "Werkzeugspitze, in Tischkoordinaten: X/Y um die Tischmitte, Z ab Tischoberseite (Boden: Tisch / Opferplatte). Gilt für die Maschine, nicht für das Rohteil.");
        ui.end_row();
        if state.cam.tool_library.machine.work_envelope != before {
            library_changed(state);
            state.cam.sync_work_envelope();
            state.cam.clear_collision_diagnostic();
        }
        ui.label("Grenzen");
        match (state.cam.tool_library.machine.work_envelope, state.cam.work_envelope) {
            (Some(w), _) if !w.is_valid() => {
                note(ui, "ungültig: bis muss größer als von sein, Z größer 0 — Arbeitsraum nicht geprüft");
            }
            (Some(_), Some(env)) => {
                ui.vertical(|ui| {
                    for (a, lo, hi) in [("X", env.min.x, env.max.x), ("Y", env.min.y, env.max.y), ("Z", env.min.z, env.max.z)] {
                        ui.monospace(format!("{a} {lo:>9.1} … {hi:>9.1}"));
                    }
                });
            }
            _ => {
                note(ui, "Arbeitsraum nicht eingetragen — der Export prüft ihn nicht.");
            }
        }
        ui.end_row();
    });
}

/// Safety: the safe height, the entry from outside and the display of the
/// blocked regions.
fn safety(ui: &mut egui::Ui, state: &mut AppState) {
    machine_block(ui, "Sicherheitshöhe (Safe-Z)", "setup_safez_grid", |ui| {
        ui.label("Safe-Z");
        ui.horizontal(|ui| {
            ui.checkbox(&mut state.cam.clearance_enabled, "aktiv");
            ui.checkbox(&mut state.cam.show_clearance_plane, "Ebene anzeigen");
        });
        ui.end_row();
        ui.label("Höhe");
        ui.horizontal(|ui| {
            let mut z = state.cam.clearance_z;
            if ui.add(egui::DragValue::new(&mut z).range(-50.0..=500.0).speed(0.5).prefix("Z ").suffix(" mm")).changed() {
                state.cam.clearance_z = z;
                state.cam.clear_collision_diagnostic();
            }
            if chrome::icon_button(ui, "stock_model", "aus Rohteil").clicked() {
                state.cam.sync_clearance_from_stock();
                state.cam.clear_collision_diagnostic();
            }
        });
        ui.end_row();
        ui.label("Abstand über Rohteil");
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut state.cam.clearance_offset).range(0.0..=50.0).speed(0.1).suffix(" mm"));
            note(ui, "für „aus Rohteil“");
        });
        ui.end_row();
    });
    machine_block(ui, "Einfahren von außen", "setup_entry_grid", |ui| {
        ui.label("Sicherheitsabstand");
        ui.horizontal(|ui| {
            let mut own = state.cam.entry_outside_clearance.is_some();
            if ui
                .checkbox(&mut own, "eigener Wert")
                .on_hover_text("Ohne eigenen Wert: 1 × Werkzeugdurchmesser")
                .changed()
            {
                state.cam.entry_outside_clearance = own.then_some(5.0);
            }
            match state.cam.entry_outside_clearance.as_mut() {
                Some(v) => {
                    ui.add(egui::DragValue::new(v).range(0.0..=100.0).speed(0.1).suffix(" mm"));
                }
                None => {
                    note(ui, "1 × Werkzeug-Ø");
                }
            }
        });
        ui.end_row();
        ui.label("");
        note(
            ui,
            "Abstand Werkzeugkante → Rohteil, bevor neben dem Rohteil senkrecht abgesenkt wird. \
             Gilt für alle Strategien; Bahnen danach neu erzeugen.",
        );
        ui.end_row();
    });
    machine_block(ui, "Sperrbereiche anzeigen", "setup_keepout_grid", |ui| {
        ui.label("Anzeige");
        ui.horizontal(|ui| {
            ui.checkbox(&mut state.cam.show_keepouts, "Keepouts");
            ui.checkbox(&mut state.cam.show_material_islands, "Inseln");
            ui.checkbox(&mut state.cam.show_uncertain, "Unsichere Bereiche");
        });
        ui.end_row();
    });
}

fn clamping(ui: &mut egui::Ui, state: &mut AppState) {
    // Through features that stop above an allowance below the part.
    if let Some((ops, left)) = state.cam.ops_stopped_by_bottom_stock(&state.cam_engine, &state.scene) {
        machine_block(ui, "Rohteil unten", "setup_bottom_grid", |ui| {
            ui.label("Durchbrüche");
            ui.vertical(|ui| {
                ui.colored_label(
                    egui::Color32::from_rgb(220, 120, 40),
                    format!("{} Operationen gehen nicht durch: {left:.1} mm Rohteil bleiben unten", ops.len()),
                )
                .on_hover_text(ops.join("\n"));
                if chrome::icon_button(ui, "align_bottom", "Rohteil unten bündig")
                    .on_hover_text(
                        "Nur wenn das echte Rohteil unten kein Aufmaß hat. Danach \
                         Bahnen neu berechnen; ggf. Opferplatte einlegen.",
                    )
                    .clicked()
                {
                    state.status = match state.cam.flush_stock_bottom(&mut state.scene) {
                        Ok(()) => "Rohteil unten bündig — Bahnen neu berechnen".into(),
                        Err(e) => format!("Rohteil: {e}"),
                    };
                    state.meshes_dirty = true;
                }
            });
            ui.end_row();
        });
    }

    // Sacrificial plate: suggested when a path reaches the stock underside.
    machine_block(ui, "Opferplatte", "setup_plate_grid", |ui| match state.cam.plate() {
        None => {
            let ops = state.cam.ops_reaching_underside(&state.cam_engine);
            ui.label("Status");
            if ops.is_empty() {
                note(ui, "keine – keine Bahn erreicht die Rohteil-Unterseite");
            } else {
                ui.colored_label(egui::Color32::from_rgb(220, 120, 40), format!("nötig ({} Operationen)", ops.len()))
                    .on_hover_text(format!("Erreichen die Rohteil-Unterseite:\n{}", ops.join("\n")));
            }
            ui.end_row();
            ui.label("");
            if chrome::icon_button(ui, "plate", "Einlegen (MDF 10 mm)")
                .on_hover_text("Platte unter das Rohteil legen. Danach Bahnen neu berechnen.")
                .clicked()
            {
                let p = Some(Default::default());
                state.status = match state.cam.set_plate(&mut state.scene, p) {
                    Ok(()) => "Opferplatte eingelegt — Bahnen neu berechnen".into(),
                    Err(e) => e,
                };
                state.meshes_dirty = true;
            }
            ui.end_row();
        }
        Some(plate) => {
            let mut p = plate;
            ui.label("Dicke");
            let a = ui.add(egui::DragValue::new(&mut p.thickness).range(2.0..=100.0).speed(0.1).suffix(" mm"));
            ui.end_row();
            ui.label("Überstand");
            let b = ui.add(egui::DragValue::new(&mut p.margin).range(0.0..=200.0).speed(0.1).suffix(" mm"));
            ui.end_row();
            let mut new = (a.changed() || b.changed()).then_some(Some(p));
            if let Some(why) = state.cam.plate_fixture_conflict(&state.scene) {
                ui.label("Spannmittel");
                ui.vertical(|ui| {
                    ui.colored_label(egui::Color32::from_rgb(220, 120, 40), why);
                    if plate.margin > 0.0 && chrome::icon_button(ui, "plate", "Überstand 0").clicked() {
                        p.margin = 0.0;
                        new = Some(Some(p));
                    }
                });
                ui.end_row();
            }
            ui.label("");
            if chrome::icon_button(ui, "delete", "Entfernen").clicked() {
                new = Some(None);
            }
            ui.end_row();
            if let Some(new) = new {
                if let Err(e) = state.cam.set_plate(&mut state.scene, new) {
                    state.status = e;
                }
                state.meshes_dirty = true;
            }
        }
    });

    // Clamping of the active path's setup.
    machine_block(ui, "Spannmittel", "setup_clamp_grid", |ui| {
        let n_fix = state.cam.fixture_object_ids().len();
        ui.label("Im Arbeitsbereich");
        match n_fix {
            0 => note(ui, "keine – anlegen unter VORBEREITEN → Spann"),
            n => {
                ui.label(format!("{n}"));
            }
        }
        ui.end_row();
        ui.label("Bestätigung");
        let Some(tid) = state.cam.active_toolpath else {
            note(ui, "zuerst eine Werkzeugbahn auswählen");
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
            0 => "Keine Spannmittel im Arbeitsbereich".to_string(),
            n => format!("{n} Spannmittel wie angezeigt"),
        };
        let mut on = date.is_some();
        let text = match &date {
            Some(d) => format!("{what} (bestätigt am {d})"),
            None => format!("{what} – bestätigen"),
        };
        let name = setup.map_or("ohne Aufspannung", |s| s.name.as_str());
        if ui
            .checkbox(&mut on, text)
            .on_hover_text(format!(
                "Aufspannung: {name}. Freiwillig: der NC-Export hängt nicht davon ab \
                 (Verantwortung beim Anwender); jede Änderung an Rohteil, Spannmitteln \
                 oder Aufspannung hebt sie auf."
            ))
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
    machine_block(ui, "WCS-Ursprung", "setup_wcs_grid", |ui| {
        if !state.cam.show_wcs {
            ui.label("Anzeige");
            note(ui, "WCS ausgeblendet — einblenden unter Setup → Anzeige → Nullpunkt (WCS)");
            ui.end_row();
            return;
        }
        let o = &mut state.cam.wcs_origin;
        for (a, v) in [("X", &mut o.x), ("Y", &mut o.y), ("Z", &mut o.z)] {
            ui.label(a);
            ui.add(egui::DragValue::new(v).speed(0.5).max_decimals(3).suffix(" mm"));
            ui.end_row();
        }
        ui.label("");
        if chrome::icon_button(ui, "wcs_reset", "Null").on_hover_text("WCS auf den Weltnullpunkt").clicked() {
            state.cam.reset_wcs();
        }
        ui.end_row();
    });
}

fn import_placement(ui: &mut egui::Ui, state: &mut AppState) {
    machine_block(ui, "Lage beim Import", "setup_import_place_grid", |ui| {
        ui.label("Tischmitte");
        ui.checkbox(&mut state.place_on_table_on_import, "Beim Import auf Tischmitte setzen");
        ui.end_row();
        ui.label("");
        note(
            ui,
            "Die Mitte des Teils (XY) kommt auf die Tischmitte, Z bleibt; Features und Nullpunkt wandern mit. \
             Aus: das Teil bleibt an den Koordinaten der STEP-Datei (z. B. schon in Maschinenkoordinaten modelliert).",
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
            "Nur Darstellung: Bahnen, Restmaterial und Prüfungen ändern sich dadurch nicht.",
        )
        .weak(),
    );
    view_group(ui, "Werkzeug", |ui| {
        let c = &mut state.cam;
        view_opt(ui, &mut c.show_tool_mesh, "Werkzeug", "Schattiertes Werkzeug an der aktuellen Position.");
        view_opt(ui, &mut c.show_tool_holder, "Halter", "Halter über der Schneide.");
        view_opt(ui, &mut c.show_tool_preview, "Drahtmodell", "Werkzeugumriss als Linien.");
    });
    view_group(ui, "Rohteil und Restmaterial", |ui| {
        if view_opt(ui, &mut state.cam.show_stock, "Rohteil-Rahmen", "Umriss des Rohteils (Referenz, nicht das Restmaterial).") {
            if let Some(oid) = state.cam.stock_object {
                let _ = state.scene.set_visible(oid, state.cam.show_stock);
            }
        }
        view_opt(
            ui,
            &mut state.cam.show_stock_wire_reference,
            "Rahmen bei leerem Rest",
            "Rohteil-Umriss automatisch zeigen, wenn kaum Restmaterial übrig ist.",
        );
        if view_opt(ui, &mut state.cam.show_remaining_mesh, "Restmaterial", "Material, das nach den Bahnen noch steht.") {
            let on = state.cam.show_remaining_mesh;
            state.meshes_dirty |= state.cam.set_remaining_visible(&mut state.scene, on);
        }
        let mut fine = state.cam.rest_fine_display;
        if view_opt(ui, &mut fine, "Restmaterial fein", "Feinere Säulen, weiche Wände. Aus = schneller bei großen Rohteilen.") {
            state.meshes_dirty |= state.cam.set_rest_fine_display(&mut state.scene, fine);
        }
        if view_opt(
            ui,
            &mut state.cam.rest_compare_colors,
            "Soll-Ist-Farben",
            "Grün = fertig, gelb→orange = Überstand, rot = Bauteil verletzt.",
        ) && state.cam.show_remaining_mesh
        {
            let _ = state.cam.push_remaining_mesh(&mut state.scene);
            state.meshes_dirty = true;
        }
    });
    view_group(ui, "Maschine und Aufspannung", |ui| {
        if view_opt(ui, &mut state.cam.show_machine_table, "Maschinentisch", "Tisch unter dem Rohteil.") {
            state.cam.sync_machine_visibility(&mut state.scene);
        }
        if view_opt(ui, &mut state.cam.show_fixtures, "Spannmittel", "Spannbacken im Arbeitsbereich.") {
            state.cam.sync_machine_visibility(&mut state.scene);
        }
        view_opt(ui, &mut state.cam.show_wcs, "Nullpunkt (WCS)", "Achsenkreuz des Werkstück-Nullpunkts.");
    });
    view_group(ui, "Werkzeugbahn", |ui| {
        let c = &mut state.cam;
        view_opt(ui, &mut c.show_machining_progress, "Fortschritt", "Abgefahrene Bahn anders färben als die restliche.");
        view_opt(ui, &mut c.show_feed_colors, "Vorschub-Farben", "Vorschubstrecken nach programmiertem F färben.");
        view_opt(ui, &mut c.show_program_stops, "Programmhalt (M0/M1)", "Markierungen an Programmhalten.");
        view_opt(ui, &mut c.show_tool_changes, "Werkzeugwechsel", "Markierungen an T-Wechseln.");
    });
    view_group(ui, "Prüfung und Kollision", |ui| {
        let c = &mut state.cam;
        view_opt(ui, &mut c.show_collisions, "Kollisionen", "Bestätigte Kollisionen (rot).");
        view_opt(ui, &mut c.show_collision_zone, "Kollisionszone", "Umriss des getroffenen Hindernisses.");
        view_opt(ui, &mut c.show_uncertain_collisions, "Unsichere Stellen", "Stellen, die nicht sicher geprüft werden konnten.");
        view_opt(ui, &mut c.show_clearance_warnings, "Knappe Abstände", "Beinahe-Kollisionen (gelb/orange), keine Kollision.");
        view_opt(ui, &mut c.show_collision_segments, "Kritische Segmente", "Bahnstücke mit Befund hervorheben.");
        view_opt(ui, &mut c.show_path_scan_markers, "Scan-Marken", "Treffer der Bahnprüfung.");
        view_opt(ui, &mut c.show_deviation_overlay, "Soll/Ist-Punkte", "Abweichungen: Rest, Verletzung, Rohteil (Punkte).");
    });
    view_group(ui, "Rechenraster (Diagnose)", |ui| {
        view_opt(ui, &mut state.cam.show_heightfield_wire, "Höhenfeld-Gitter", "Gitter des Höhenfelds als Linien.");
        if view_opt(ui, &mut state.cam.show_occupancy, "Voxel", "Grobes Belegungsraster.") && state.cam.show_occupancy {
            state.cam.rebuild_heightfield(false);
        }
        if view_opt(ui, &mut state.cam.show_octree, "Octree", "Adaptives Raster; wird im Hintergrund berechnet.")
            && state.cam.show_octree
        {
            // Phase 12.5: async request — do not rebuild HF / block GUI.
            let _ = state.cam.request_octree_async();
        }
    });
}

fn raster(ui: &mut egui::Ui, state: &mut AppState) {
    ui.horizontal_wrapped(|ui| {
        ui.label("Raster:");
        let mut res = state.cam.heightfield_resolution as u32;
        if ui
            .add(egui::Slider::new(&mut res, 16..=96).text("Auflösung"))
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
                    ui.label(format!(
                        "HF abgetragen ≈ {:.0}%",
                        hf.removed_cell_fraction() * 100.0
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
                    format!(
                        "Rest {:.1}% · {:.0} mm³ · {}",
                        frac * 100.0,
                        rem_mm3,
                        kind.label_de()
                    ),
                );
                if let Some(info) = state.cam.rest3d_raster_info() {
                    let [ax, ay, az] = info.actual_cell_mm;
                    let [nx, ny, nz] = info.grid;
                    ui.label(
                        egui::RichText::new(format!(
                            "Zelle Ist {:.3}/{:.3}/{:.3} mm · Raster {}×{}×{} · e_max {:.3} mm",
                            ax, ay, az, nx, ny, nz, info.e_max_mm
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
                            format!(
                                "Gewünscht {:.3} mm — gekappt (Limit 128/Achse)",
                                info.wanted_cell_mm
                            ),
                        );
                    } else if matches!(
                        kind,
                        crate::cam::RestMaterialDisplayKind::Empty
                            | crate::cam::RestMaterialDisplayKind::NearEmpty
                    ) {
                        ui.label(
                            egui::RichText::new(
                                "Kleine Reste ggf. unter CenterInside-Unsicherheit",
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
                .changed()
            {
                state.cam.occupancy_resolution = ores as usize;
                state.cam.rebuild_occupancy();
            }
            if let Some(g) = &state.cam.occupancy {
                ui.label(format!("belegt {:.0}%", g.occupancy_fraction() * 100.0));
            }
        }
        if state.cam.show_octree {
            ui.separator();
            ui.label("Octree:");
            let life = state.cam.octree_lifecycle().label();
            ui.label(format!("Status: {life}"));
            if let crate::cam::octree_async::OctreeLifecycle::Failed { error, .. } =
                state.cam.octree_lifecycle()
            {
                ui.colored_label(
                    egui::Color32::from_rgb(200, 80, 80),
                    format!("Fehler: {error}"),
                );
                if crate::ui::chrome::icon_button(ui, "refresh", "Erneut").clicked() {
                    let _ = state.cam.request_octree_async();
                }
            }
            if matches!(
                state.cam.octree_lifecycle(),
                crate::cam::octree_async::OctreeLifecycle::Building { .. }
            ) {
                ui.spinner();
                ui.label("Aufbau im Hintergrund…");
            }
            let mut depth = state.cam.octree_max_depth as u32;
            if ui
                .add(egui::Slider::new(&mut depth, 2..=7).text("Tiefe"))
                .changed()
            {
                state.cam.octree_max_depth = depth as u8;
                state.cam.rebuild_octree();
            }
            if state.cam.octree_is_current() {
                if let Some(t) = &state.cam.octree {
                    ui.label(format!(
                        "{} Blätter · {:.0}%",
                        t.leaf_count,
                        t.occupancy_fraction() * 100.0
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
                egui::RichText::new(format!("Werkzeugmontage: {}", m.holder))
                .small()
                .color(egui::Color32::from_rgb(70, 110, 140)),
            );
        } else {
            ui.label(
                egui::RichText::new(
                    "Werkzeugmontage: Katalog-Heuristik (keine CAD-B-Rep-Montage)",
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
            .add_sized([72.0, 22.0], egui::Button::new("Nächster"))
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
                egui::RichText::new(format!(
                    "Kollisionsdiagnose {}/{} — {}",
                    idx + 1,
                    n,
                    item.severity.label_de()
                ))
                .strong(),
            );
            ui.label(format!("Art: {}", item.classification.label_de()));
            ui.label(format!(
                "Quelle: {}",
                item.source.kind.label_de()
            ));
            ui.label(format!(
                "Operation: {}",
                item.source
                    .operation_id
                    .map(|o| format!("{}", o.0))
                    .unwrap_or_else(|| "nicht verfügbar".into())
            ));
            ui.label(format!(
                "Werkzeug: {}",
                item.source
                    .tool_id
                    .map(|t| format!("{}", t.0))
                    .unwrap_or_else(|| "nicht verfügbar".into())
            ));
            ui.label(format!(
                "Komponente: {}",
                item.tool_component
                    .map(|c| c.label_de().to_string())
                    .unwrap_or_else(|| "nicht verfügbar".into())
            ));
            ui.label(format!(
                "Geometrie: {}{}",
                item.geometry.role.label_de(),
                item.geometry
                    .name
                    .as_ref()
                    .map(|n| format!(" ({n})"))
                    .unwrap_or_default()
            ));
            if let Some(p) = item.position {
                ui.label(format!(
                    "Position [mm]: X={:.3} Y={:.3} Z={:.3}",
                    p.world_mm.x, p.world_mm.y, p.world_mm.z
                ));
            } else {
                ui.label("Position: nicht verfügbar");
            }
            ui.label(format!(
                "Bahnsegment: {}",
                item.segment
                    .segment_index
                    .map(|s| s.to_string())
                    .unwrap_or_else(|| "nicht verfügbar".into())
            ));
            ui.label(format!(
                "Abstand: {}",
                item.distance_mm
                    .map(|d| format!("{d:.4} mm"))
                    .unwrap_or_else(|| "nicht verfügbar".into())
            ));
            ui.label(format!(
                "Eindringtiefe: {}",
                item.penetration_mm
                    .map(|d| format!("{d:.4} mm"))
                    .unwrap_or_else(|| "nicht verfügbar".into())
            ));
            if let Some(reason) = &item.uncertainty_reason {
                ui.label(format!("Unsicherheit: {reason}"));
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
                    paint_metric(format!("Bauteil Δ {d:.2}"), normal);
                }
                if let Some(t) = state.cam.tip_axis_hit {
                    paint_metric(format!("Achse t={t:.2}"), normal);
                }
                {
                    use crate::cam::CollisionCheckStatus;
                    let diag = &state.cam.collision_diagnostic;
                    match diag.check_status {
                        CollisionCheckStatus::NotChecked => {
                            paint_metric(
                                "Kollision: nicht geprüft".into(),
                                egui::Color32::from_rgb(160, 160, 160),
                            );
                        }
                        CollisionCheckStatus::CheckedClear => {
                            paint_metric(
                                "Kollision: geprüft OK".into(),
                                egui::Color32::from_rgb(80, 180, 100),
                            );
                        }
                        CollisionCheckStatus::CheckedWithFindings => {
                            paint_metric(
                                format!("Kollision: {} Befunde", diag.items.len()),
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
        ui.label("Soll-/Ist-Diagnose (Phase 13.0):");
        if ui
            .add_sized([140.0, 22.0], egui::Button::new("Vergleichen"))
            .on_hover_text("RestVolume3D gegen STEP-Sollgeometrie klassifizieren")
            .clicked()
        {
            match state.document.as_ref() {
                Some(doc) => match state
                    .cam
                    .run_rest_material_comparison(doc, &state.scene)
                {
                    Ok(msg) => {
                        state.status = format!("Soll/Ist: {msg}");
                        state.cam.show_deviation_overlay = true;
                    }
                    Err(e) => state.status = format!("Soll/Ist: {e}"),
                },
                None => state.status = "Soll/Ist: kein STEP geladen".into(),
            }
        }
        if let Some(doc) = state.document.as_ref() {
            if let Some(cmp) = state.cam.current_rest_material_comparison(doc) {
                ui.label(
                    egui::RichText::new(format!(
                        "Rest {:.0} mm³ · Gouge {:.0} mm³ · Rohteil− {:.0} mm³ · Grenze {}",
                        cmp.remaining_material_volume,
                        cmp.gouge_volume,
                        cmp.insufficient_stock_volume,
                        cmp.boundary_uncertain_cells
                    ))
                    .small(),
                );
            } else if state.cam.last_rest_material_comparison.is_some() {
                ui.colored_label(
                    egui::Color32::from_rgb(200, 140, 80),
                    "Diagnose veraltet — erneut Vergleichen",
                );
            }
        }
        ui.separator();
        ui.label("Restbearbeitung (Phase 14.10):");
        ui.checkbox(&mut state.cam.show_rest_components, "Overlay Komponenten")
            .on_hover_text(
                "Restmaterial-Komponenten und Pocket-Konturen (Außen/Inseln) im Overlay",
            );
        ui.horizontal(|ui| {
            if ui
                .add_sized([160.0, 22.0], egui::Button::new("Restbearbeitung…"))
                .on_hover_text(
                    "Eigenständiges Panel: Baum, Detail, Filter, Aktionen \
                     (keine CAM-Neuberechnung beim Öffnen)",
                )
                .clicked()
            {
                state.rest_window.open = true;
                state.status =
                    "Restbearbeitung: Panel geöffnet (keine CAM-Neuberechnung)"
                        .into();
            }
            ui.label(
                egui::RichText::new(format!(
                    "{} Komp. · {} Kand. · Sel. {:?}",
                    state.cam.rest_components.len(),
                    state.cam.rest_candidates.len(),
                    state.cam.selected_rest_candidate
                ))
                .small()
                .weak(),
            );
        });
        if let Some(diag) = &state.cam.last_classical_export_diagnosis {
            let (cr, cg, cb) = diag.release.ui_color_rgb();
            ui.label(
                egui::RichText::new(format!(
                    "Klassischer Export: {} · {} · Swept {:.1} ms",
                    diag.gui_status,
                    diag.collision.label_de(),
                    diag.analyze_ms
                ))
                .small()
                .color(egui::Color32::from_rgb(cr, cg, cb)),
            );
            if let Some(name) = &diag.obstacle_name {
                ui.label(
                    egui::RichText::new(format!(
                        "Hindernis: {name}{}",
                        diag.collision_component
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
                    egui::RichText::new(format!("Unsicher: {u}"))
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
        if let Some(pkg) = &state.cam.last_rest_preflight {
            let pf = &pkg.preflight;
            let release = crate::cam::geometry_coverage_policy::release_class_for(
                pf.status,
                pkg.coverage_verdict.as_ref(),
            );
            let (cr, cg, cb) = release.ui_color_rgb();
            ui.label(
                egui::RichText::new(format!(
                    "Preflight: {} · {} · Rem {:.0}→{:.0} · Details im Restbearbeitungspanel",
                    release.label_de(),
                    pf.status.label_de(),
                    pf.remaining_before_mm3,
                    pf.remaining_after_mm3,
                ))
                .small()
                .color(egui::Color32::from_rgb(cr, cg, cb)),
            );
        }
        if let Some(plan) = &state.cam.global_rest_plan {
            ui.label(
                egui::RichText::new(format!(
                    "Globalplan: Sequenz {} · planbar {} · siehe Restbearbeitungspanel",
                    plan.sequence.len(),
                    plan.audit.candidates_planable
                ))
                .small()
                .color(egui::Color32::from_rgb(120, 120, 140)),
            );
        }
    });
}

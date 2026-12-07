//! M58 — operation window: modal, left navigation in groups, grouped
//! settings on the right, search, footer Werkzeugwerte / Abbrechen /
//! Anwenden / OK. Edits a draft (see `app::op_dialog`); the safety pages only
//! display results of the central checks.

use crate::app::op_dialog::OpPage;
use crate::app::state::AppState;
use crate::ui::chrome::{self, IconKind};
use eframe::egui::{self, Color32, CornerRadius, Sense, Stroke};

const WIN_W: f32 = 920.0;
const WIN_H: f32 = 620.0;
const NAV_W: f32 = 196.0;

fn page_icon(p: OpPage, kind: crate::cam::OperationKind) -> IconKind {
    match p {
        OpPage::Uebersicht => chrome::strategy_icon(kind),
        OpPage::Werkzeug => IconKind::Tool,
        OpPage::Schnittdaten => IconKind::Path,
        OpPage::Hoehen => IconKind::View,
        OpPage::Durchgaenge => IconKind::Tess,
        OpPage::Anfahren => IconKind::Play,
        OpPage::Aufspannung => IconKind::Wcs,
        OpPage::Rohteil => IconKind::Stock,
        OpPage::Maschine => IconKind::Machine,
        OpPage::Sicherheit => IconKind::Scan,
        OpPage::Notizen => IconKind::About,
        OpPage::Diagnose => IconKind::Zoom,
    }
}

/// One settings group: icon + title on the left, controls on the right.
fn card(ui: &mut egui::Ui, icon: IconKind, title: &str, body: impl FnOnce(&mut egui::Ui)) {
    let t = crate::ui::theme::tokens();
    let w = ui.available_width();
    egui::Frame::new()
        .stroke(Stroke::new(1.0_f32, t.border))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(egui::Margin::same(12))
        .show(ui, |ui| {
            ui.set_width(w - 26.0);
            ui.horizontal_top(|ui| {
                ui.allocate_ui(egui::vec2(200.0, 30.0), |ui| {
                    ui.set_min_width(200.0);
                    ui.horizontal(|ui| {
                        let (r, _) = ui.allocate_exact_size(egui::vec2(28.0, 28.0), Sense::hover());
                        ui.painter().rect_filled(r, CornerRadius::same(5), t.hover);
                        chrome::paint_icon(ui.painter(), r.shrink(5.0), icon, t.text);
                        ui.strong(title);
                    });
                });
                ui.allocate_ui_with_layout(
                    egui::vec2(ui.available_width(), 0.0),
                    egui::Layout::top_down(egui::Align::Min),
                    |ui| body(ui),
                );
            });
        });
    ui.add_space(8.0);
}

fn row(ui: &mut egui::Ui, label: &str, add: impl FnOnce(&mut egui::Ui)) {
    ui.horizontal(|ui| {
        ui.allocate_ui_with_layout(
            egui::vec2(150.0, 20.0),
            egui::Layout::left_to_right(egui::Align::Center),
            |ui| {
                ui.set_min_width(150.0);
                ui.label(label);
            },
        );
        add(ui);
    });
}

fn info(ui: &mut egui::Ui, label: &str, value: impl Into<String>) {
    row(ui, label, |ui| {
        ui.label(egui::RichText::new(value.into()).weak());
    });
}

pub fn show(ctx: &egui::Context, state: &mut AppState) {
    let Some(mut dlg) = state.op_dialog.clone() else {
        return;
    };
    if state.cam_engine.operation(dlg.op_id).is_none() {
        state.op_dialog = None;
        return;
    }
    let t = crate::ui::theme::tokens();
    let mut action_ok = false;
    let mut action_cancel = false;
    let mut action_apply = false;
    let mut action_tool_defaults = false;
    let search_id = egui::Id::new("op_window_search");
    if ctx.input(|i| i.modifiers.command && i.key_pressed(egui::Key::F)) {
        ctx.memory_mut(|m| m.request_focus(search_id));
    }

    // M58b: a normal window — movable by its title bar, not modal, not pinned
    // above the other cards (raised only when clicked).
    let mut open = true;
    let title = format!("Operation — {}", dlg.draft.name);
    egui::Window::new(title)
        .id(egui::Id::new("op_window"))
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .movable(true)
        .default_pos(ctx.screen_rect().center() - egui::vec2(WIN_W * 0.5, WIN_H * 0.5))
        .show(ctx, |ui| {
            ui.set_width(WIN_W);
            ui.set_max_width(WIN_W);
            ui.set_height(WIN_H);
            // —— Header ——
            ui.horizontal(|ui| {
                let (r, _) = ui.allocate_exact_size(egui::vec2(22.0, 22.0), Sense::hover());
                chrome::paint_icon(
                    ui.painter(),
                    r,
                    chrome::strategy_icon(dlg.draft.kind),
                    t.accent,
                );
                ui.label(
                    egui::RichText::new(dlg.draft.kind.label())
                        .strong()
                        .size(15.0),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut dlg.search)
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
                            .id_salt("op_window_nav")
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                ui.set_width(NAV_W - 8.0);
                                let mut any = false;
                                for (group, pages) in OpPage::GROUPS {
                                    let visible: Vec<_> = pages
                                        .iter()
                                        .copied()
                                        .filter(|p| p.matches(&dlg.search))
                                        .collect();
                                    if visible.is_empty() {
                                        continue;
                                    }
                                    any = true;
                                    ui.add_space(6.0);
                                    ui.label(
                                        egui::RichText::new(group)
                                            .small()
                                            .strong()
                                            .color(t.text_dim),
                                    );
                                    for p in visible {
                                        let active = dlg.page == p;
                                        let (r, resp) = ui.allocate_exact_size(
                                            egui::vec2(ui.available_width(), 28.0),
                                            Sense::click(),
                                        );
                                        let fill = if active {
                                            t.accent_soft
                                        } else if resp.hovered() {
                                            t.hover
                                        } else {
                                            Color32::TRANSPARENT
                                        };
                                        ui.painter().rect_filled(r, CornerRadius::same(5), fill);
                                        let ir = egui::Rect::from_center_size(
                                            egui::pos2(r.left() + 16.0, r.center().y),
                                            egui::vec2(16.0, 16.0),
                                        );
                                        let col = if active { t.accent } else { t.text };
                                        chrome::paint_icon(
                                            ui.painter(),
                                            ir,
                                            page_icon(p, dlg.draft.kind),
                                            col,
                                        );
                                        ui.painter().text(
                                            egui::pos2(r.left() + 32.0, r.center().y),
                                            egui::Align2::LEFT_CENTER,
                                            p.label(),
                                            egui::FontId::proportional(13.0),
                                            col,
                                        );
                                        if resp.clicked() {
                                            dlg.page = p;
                                        }
                                    }
                                }
                                if !any {
                                    ui.label(
                                        egui::RichText::new("keine Treffer")
                                            .small()
                                            .weak()
                                            .italics(),
                                    );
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
                        egui::ScrollArea::vertical()
                            .id_salt(("op_window_page", dlg.page as u8))
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                ui.add_space(4.0);
                                ui.label(egui::RichText::new(dlg.page.label()).size(20.0).strong());
                                ui.label(egui::RichText::new(dlg.page.subtitle()).weak());
                                ui.add_space(12.0);
                                ui.set_max_width(content_w - 16.0);
                                page_content(ui, state, &mut dlg);
                            });
                    },
                );
            });

            // —— Footer ——
            ui.separator();
            let dirty_now = {
                let cur = state.cam_engine.operation(dlg.op_id);
                cur.is_some_and(|op| {
                    serde_json::to_value(op).ok() != serde_json::to_value(&dlg.draft).ok()
                })
            };
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(
                        dlg.draft.tool_id.is_some(),
                        egui::Button::new("Werkzeugwerte übernehmen"),
                    )
                    .on_hover_text(
                        "Vorschub, Drehzahl, Zustellung, Schrittweite aus der Werkzeugtabelle",
                    )
                    .clicked()
                {
                    action_tool_defaults = true;
                }
                if dirty_now {
                    ui.label(egui::RichText::new("geändert").small().color(t.warning));
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let ok =
                        egui::Button::new(egui::RichText::new("OK").strong().color(Color32::WHITE))
                            .fill(t.accent)
                            .min_size(egui::vec2(72.0, 26.0));
                    if ui.add(ok).clicked() {
                        action_ok = true;
                    }
                    if ui
                        .add_enabled(
                            dirty_now,
                            egui::Button::new("Anwenden").min_size(egui::vec2(80.0, 26.0)),
                        )
                        .clicked()
                    {
                        action_apply = true;
                    }
                    if ui
                        .add(egui::Button::new("Abbrechen").min_size(egui::vec2(80.0, 26.0)))
                        .clicked()
                    {
                        action_cancel = true;
                    }
                });
            });
        });

    state.op_dialog = Some(dlg);
    if action_tool_defaults {
        state.op_dialog_tool_defaults();
    }
    // Title-bar ✕ = Abbrechen (draft dropped, the status line says so).
    if !open && !action_ok && !action_apply {
        action_cancel = true;
    }
    if action_apply {
        state.apply_op_dialog();
    } else if action_ok {
        state.close_op_dialog(true);
    } else if action_cancel {
        state.close_op_dialog(false);
    }
}

/// Number field that takes a typed value with Enter (or on leaving the field),
/// not while typing. Returns the new value.
fn entry(
    ui: &mut egui::Ui,
    value: f64,
    speed: f64,
    range: std::ops::RangeInclusive<f64>,
    decimals: usize,
    suffix: &str,
) -> Option<f64> {
    let mut v = value;
    ui.add(
        egui::DragValue::new(&mut v)
            .speed(speed)
            .range(range)
            .clamp_existing_to_range(false)
            .max_decimals(decimals)
            .suffix(suffix)
            .update_while_editing(false),
    )
    .changed();
    // A click only rounds to the shown digits: not an entry.
    ((v - value).abs() > 0.501 * 10f64.powi(-(decimals as i32))).then_some(v)
}

/// „Schnittdaten“: every value follows from the one that was entered.
fn cutting_data_page(
    ui: &mut egui::Ui,
    state: &mut AppState,
    op_id: crate::scene::object_id::OperationId,
    op: &mut crate::cam::operations::CamOperation,
) {
    use crate::cam::cutting_data::{CutInput, apply_cut_input, cut_data, cut_warnings, formula_ae};
    let tool = op.tool_id.and_then(|t| state.cam.tools.get(&t)).cloned();
    let machine = state.cam.tool_library.machine.clone();
    if op.kind == crate::cam::OperationKind::FaceMilling {
        if let Some(t) = tool.as_ref().filter(|t| !t.kind.is_drill() && t.diameter > 1e-6) {
            face_cutting_page(ui, state, t, op);
            return;
        }
    }
    if op.kind == crate::cam::OperationKind::Chamfering {
        if let Some(t) = tool.as_ref().filter(|t| t.diameter > 1e-6) {
            chamfer_cutting_page(ui, state, t, op);
            return;
        }
    }
    let data = tool.as_ref().and_then(|t| cut_data(op, t));
    let drill = tool.as_ref().is_some_and(|t| t.kind.is_drill());
    let mut input = None;
    card(ui, IconKind::Path, "Vorschub & Drehzahl", |ui| {
        if let Some(d) = data {
            row(ui, "Schnittgeschw. vc", |ui| {
                input = entry(ui, d.vc, 1.0, 0.1..=5000.0, 1, " m/min").map(CutInput::Vc);
            });
        }
        row(ui, "Drehzahl S", |ui| {
            if let Some(v) = entry(ui, op.spindle_rpm, 50.0, 1.0..=100000.0, 0, " 1/min") {
                input = Some(CutInput::Rpm(v));
            }
        });
        if let Some(d) = data {
            let label = if drill { "Vorschub/Umdr. fn" } else { "Vorschub/Zahn fz" };
            row(ui, label, |ui| {
                if let Some(v) = entry(ui, d.fz, 0.001, 0.0001..=10.0, 4, " mm") {
                    input = Some(CutInput::Fz(v));
                }
            });
        }
        row(ui, "Vorschub F", |ui| {
            if let Some(v) = entry(ui, op.feed_rate, 10.0, 1.0..=100000.0, 1, " mm/min") {
                input = Some(CutInput::Vf(v));
            }
        });
        match &tool {
            Some(t) if !drill => info(ui, "Zähne / Ø", format!("{} / {:.2} mm", t.flutes, t.diameter)),
            Some(t) => info(ui, "Ø", format!("{:.2} mm", t.diameter)),
            None => {
                ui.label(egui::RichText::new("Ohne Werkzeug keine Umrechnung.").small().weak());
            }
        }
        ui.label(
            egui::RichText::new("Mit Enter übernehmen; vc und S halten den Vorschub je Zahn.")
                .small()
                .weak(),
        );
    });
    if let Some(i) = input {
        match (&tool, data) {
            (Some(t), Some(_)) => {
                if let Some(note) = apply_cut_input(op, t, &machine, i) {
                    state.status = note;
                }
            }
            // No tool data: plain values.
            _ => match i {
                CutInput::Rpm(v) => op.spindle_rpm = v,
                CutInput::Vf(v) => op.feed_rate = v,
                _ => {}
            },
        }
    }
    if op.kind == crate::cam::OperationKind::ThreadMilling {
        thread_power_card(ui, state, op, tool.as_ref(), &machine);
    } else {
    card(ui, IconKind::Tess, "Zustellung", |ui| {
        row(ui, "Zustellung (axial)", |ui| {
            if let Some(v) = entry(ui, op.stepdown, 0.05, 0.01..=100.0, 3, " mm") {
                op.stepdown = v;
            }
        });
        if !drill {
            row(ui, "Schrittweite (seitlich)", |ui| {
                if let Some(v) = entry(ui, op.stepover, 0.05, 0.01..=100.0, 3, " mm") {
                    op.stepover = v;
                }
                if let Some(t) = tool.as_ref().filter(|t| t.diameter > 1e-6) {
                    let pct = op.stepover / t.diameter * 100.0;
                    if let Some(p) = entry(ui, pct, 1.0, 0.1..=100.0, 1, " % Ø") {
                        op.stepover = ((p / 100.0 * t.diameter) * 1000.0).round() / 1000.0;
                    }
                }
            });
        }
        // Every kind but 3D finishing: net power at these values and the
        // values by formula.
        if let Some(t) = tool.as_ref().filter(|t| t.diameter > 1e-6)
            && (t.kind.is_drill() || formula_ae(op, t.diameter).is_some())
        {
            use crate::cam::cutting_data::apply_formula_cut;
            let material = state.cam.library_material;
            kienzle_rows(ui, op, t, &machine, material, crate::cam::cutting_data::cut_load(op, t, &machine, material));
            if !t.kind.is_drill()
                && crate::ui::chrome::icon_button(ui, "calc", "Schnittwerte berechnen")
                    .on_hover_text(
                        "ap aus der vollen Spindelleistung (Pc = ae·ap·vf·kc / 60·10⁶), \
                         begrenzt auf Schneidenlänge und 2 × Dc (HEM) bzw. 1 × Dc (Nut, Vollnut), \
                         dann × Steifigkeit (Portal). Adaptives Räumen: ae 10 % / 15 % Dc und fz nach \
                         Spanausdünnung.",
                    )
                    .clicked()
            {
                apply_formula_cut(op, t, &machine, material);
            }
        }
        ui.label(
            egui::RichText::new("Die Zustellung wird nie überschritten (Eingriffswächter).")
                .small()
                .weak(),
        );
    });
    }
    if let Some((t, d)) = tool.as_ref().and_then(|t| cut_data(op, t).map(|d| (t, d))) {
        if let (Some(q), Some(hex)) = (d.q, d.hex) {
            let report = state.cam.engagement_reports.get(&op_id).cloned();
            let material = state.cam.library_material;
            card(ui, IconKind::Scan, "Berechnet", |ui| {
                if let Some((ae, why)) = formula_ae(op, t.diameter) {
                    info(ui, "Gerechnet mit", format!("ae {ae:.2} mm · {why}"));
                }
                info(ui, "Zeitspanvolumen Q", format!("{q:.2} cm³/min"));
                info(ui, "Max. Spandicke hex", format!("{hex:.4} mm"));
                // Measured along the planned path: the largest engagement.
                if let (Some(rep), Some(k)) =
                    (report, crate::cam::cutting_data::Kienzle::of(material, t.tool_material))
                {
                    let ae = rep.max_ae.min(t.diameter);
                    let pc = crate::cam::cutting_data::net_power_kw(op.stepdown, ae, op.feed_rate, d.fz, t.diameter, &k);
                    info(
                        ui,
                        "Bahn gemessen max.",
                        format!("ae {ae:.2} mm · Q {:.2} cm³/min · Pc {pc:.2} kW", op.stepdown * ae * op.feed_rate / 1000.0),
                    );
                }
            });
        }
    }
    // Measured along the generated path (stepover the path really takes).
    if let (Some(rep), Some(t)) = (state.cam.engagement_reports.get(&op_id).cloned(), &tool) {
        use crate::cam::engagement_angle::{angle_deg, hex_at};
        let fz = cut_data(op, t).map(|d| d.fz);
        card(ui, IconKind::Path, "Eingriff entlang der Bahn", |ui| {
            info(
                ui,
                "Geplant",
                if rep.planned_ae > 1e-6 {
                    format!("ae {:.2} mm · φ {:.0}°", rep.planned_ae, angle_deg(rep.planned_ae, rep.tool_d))
                } else {
                    "keine Schrittweite (nur Vollnut wird gewarnt)".to_string()
                },
            );
            info(
                ui,
                "Gemessen Median",
                format!("ae {:.2} mm · φ {:.0}°", rep.median_ae, angle_deg(rep.median_ae, rep.tool_d)),
            );
            info(
                ui,
                "Gemessen max.",
                format!(
                    "ae {:.2} mm · φ {:.0}° · ap {:.2} mm",
                    rep.max_ae,
                    angle_deg(rep.max_ae, rep.tool_d),
                    rep.max_ap
                ),
            );
            if let Some(fz) = fz {
                info(ui, "hex dort", format!("{:.4} mm", hex_at(fz, rep.max_ae, rep.tool_d)));
            }
            ui.label(
                egui::RichText::new(format!(
                    "Abgetragene Fläche je Vorschubweg, Raster {:.2} mm{}; φ = arccos(1 − 2·ae/Dc).",
                    rep.cell_mm,
                    if rep.approximate { ", frühere Bahnen anderer Achse grob" } else { "" }
                ))
                .small()
                .weak(),
            );
        });
        let warn = crate::ui::theme::tokens().warning;
        for w in rep.warnings_de(fz) {
            ui.colored_label(warn, w);
        }
    }
    // Workpiece material of the stock and its hints.
    {
        let m = state.cam.library_material;
        let warn = crate::ui::theme::tokens().warning;
        ui.label(egui::RichText::new(format!("Werkstoff: {} (Rohteil)", m.label())).small().weak());
        for h in m.hints() {
            ui.colored_label(warn, egui::RichText::new(*h).small());
        }
    }
    if let Some(t) = &tool {
        let warn = crate::ui::theme::tokens().warning;
        for w in cut_warnings(op, t, &machine, state.cam.library_material) {
            ui.colored_label(warn, w);
        }
    }
}

/// Planfräsen „Schnittdaten“: every value by the Sandvik formulas; an entered
/// value recalculates all others ([`crate::cam::cutting_data::face_cut_input`]).
fn face_cutting_page(
    ui: &mut egui::Ui,
    state: &mut AppState,
    t: &crate::cam::tool::CuttingToolSpec,
    op: &mut crate::cam::operations::CamOperation,
) {
    use crate::cam::cutting_data::{FaceInput, cut_data, cut_warnings, face_cut_input, hex_of};
    let machine = state.cam.tool_library.machine.clone();
    let material = state.cam.library_material;
    let d = t.diameter;
    let Some(now) = cut_data(op, t) else {
        ui.label(egui::RichText::new("Drehzahl fehlt — keine Umrechnung.").small().weak());
        return;
    };
    let hex = hex_of(now.fz, d, op.stepover.min(d));
    let mut input = None;
    card(ui, IconKind::Path, "Schnittwerte", |ui| {
        let mut put = |i: Option<FaceInput>| {
            if i.is_some() {
                input = i;
            }
        };
        row(ui, "Schnittgeschw. vc", |ui| {
            put(entry(ui, now.vc, 1.0, 0.1..=5000.0, 1, " m/min").map(FaceInput::Vc));
            ui.label(egui::RichText::new("ⓘ").weak()).on_hover_text("vc = π·Dc·n / 1000");
        });
        row(ui, "Drehzahl n", |ui| {
            put(entry(ui, op.spindle_rpm, 50.0, 1.0..=100000.0, 0, " 1/min").map(FaceInput::Rpm));
        });
        row(ui, "Vorschub/Zahn fz", |ui| {
            put(entry(ui, now.fz, 0.001, 0.0001..=10.0, 4, " mm").map(FaceInput::Fz));
            ui.label(egui::RichText::new("ⓘ").weak()).on_hover_text("vf = n·zc·fz");
        });
        row(ui, "Max. Spandicke hex", |ui| {
            put(entry(ui, hex, 0.001, 0.0001..=10.0, 4, " mm").map(FaceInput::Hex));
            ui.label(egui::RichText::new("ⓘ").weak()).on_hover_text("ae < Dc/2: hex = fz·2·√(ae/Dc − (ae/Dc)²), sonst hex = fz (κr 90° angenommen)");
        });
        row(ui, "Vorschub vf", |ui| {
            put(entry(ui, op.feed_rate, 10.0, 1.0..=100000.0, 1, " mm/min").map(FaceInput::Vf));
        });
        row(ui, "Schrittweite ae", |ui| {
            put(entry(ui, op.stepover, 0.05, 0.01..=d, 2, " mm").map(FaceInput::Ae));
            let pct = op.stepover / d * 100.0;
            put(entry(ui, pct, 1.0, 0.1..=100.0, 1, " % Dc").map(|p| FaceInput::Ae(p / 100.0 * d)));
            ui.label(egui::RichText::new("ⓘ").weak()).on_hover_text(
            "Spirale / Zickzack: Dc / 1,35 — aus „Fräserdurchmesser 20–50 % größer als das \
             Werkstück“ je Bahn (abgeleitet). Trochoidal: 10 % / 15 % Dc.",
        );
        });
        row(ui, "Zustellung ap", |ui| {
            put(entry(ui, op.stepdown, 0.05, 0.01..=100.0, 2, " mm").map(FaceInput::Ap));
            ui.label(egui::RichText::new("ⓘ").weak()).on_hover_text(
            "Aus der Spindelleistung: Pc = ae·ap·vf·kc / 60·10⁶, begrenzt auf Schneidenlänge und \
             1 × Dc (2 × Dc bei ae ≤ 30 % Dc), × Steifigkeit. Eingegeben: vf wird gesenkt, wenn die \
             Leistung nicht reicht.",
        );
        });
        info(ui, "Zähne / Ø", format!("{} / {:.2} mm", t.flutes, d));
        if let Some(q) = now.q {
            info(ui, "Zeitspanvolumen Q", format!("{q:.2} cm³/min"));
        }
        kienzle_rows(ui, op, t, &machine, material, crate::cam::cutting_data::cut_load(op, t, &machine, material));
        if crate::ui::chrome::icon_button(ui, "calc", "Aus Werkzeugtabelle neu berechnen")
            .on_hover_text("n und fz (als hex) aus der Werkzeugtabelle, ae nach Muster, ap aus der Leistung.")
            .clicked()
        {
            input = Some(FaceInput::Tool);
        }
        ui.label(
            egui::RichText::new("Mit Enter übernehmen; jeder Wert berechnet die anderen neu.")
                .small()
                .weak(),
        );
    });
    if let Some(i) = input {
        if let Some(note) = face_cut_input(op, t, &machine, material, i) {
            state.status = note;
        }
    }
    let warn = cut_warnings(op, t, &machine, material);
    if !warn.is_empty() {
        card(ui, IconKind::Scan, "Hinweise", |ui| {
            for w in &warn {
                ui.colored_label(ui.visuals().warn_fg_color, egui::RichText::new(w).small());
            }
        });
    }
}

/// Fasen „Schnittdaten“: vc at the effective diameter D_cap (Sandvik), n,
/// fz, vf; an entered value recalculates the others.
fn chamfer_cutting_page(
    ui: &mut egui::Ui,
    state: &mut AppState,
    t: &crate::cam::tool::CuttingToolSpec,
    op: &mut crate::cam::operations::CamOperation,
) {
    use crate::cam::cutting_data::{CutInput, apply_chamfer_cut, chamfer_cut_input, chamfer_vc_at_dcap, cut_data, cut_warnings};
    let machine = state.cam.tool_library.machine.clone();
    let material = state.cam.library_material;
    let mut input = None;
    let mut recompute = false;
    card(ui, IconKind::Path, "Schnittwerte", |ui| {
        match chamfer_vc_at_dcap(op, t) {
            Some((vc, dcap)) => {
                row(ui, "vc bei D_cap", |ui| {
                    input = entry(ui, vc, 1.0, 0.1..=5000.0, 1, " m/min").map(CutInput::Vc);
                    ui.label(egui::RichText::new("ⓘ").weak()).on_hover_text(
                        "Schnittgeschwindigkeit am wirksamen Ø D_cap — n = vc · 1000 / (π · D_cap).",
                    );
                });
                info(ui, "D_cap", format!("{dcap:.2} mm (Werkzeug-Ø {:.2} mm)", t.diameter));
            }
            None => info(ui, "D_cap", "— (Fase passt nicht zum Werkzeug, siehe Übersicht)".to_string()),
        }
        row(ui, "Drehzahl n", |ui| {
            if let Some(v) = entry(ui, op.spindle_rpm, 50.0, 1.0..=100000.0, 0, " 1/min") {
                input = Some(CutInput::Rpm(v));
            }
        });
        if let Some(d) = cut_data(op, t) {
            row(ui, "Vorschub/Zahn fz", |ui| {
                if let Some(v) = entry(ui, d.fz, 0.001, 0.0001..=10.0, 4, " mm") {
                    input = Some(CutInput::Fz(v));
                }
            });
        }
        row(ui, "Vorschub vf", |ui| {
            if let Some(v) = entry(ui, op.feed_rate, 10.0, 1.0..=100000.0, 1, " mm/min") {
                input = Some(CutInput::Vf(v));
            }
        });
        row(ui, "Zustellung je Ebene", |ui| {
            if let Some(v) = entry(ui, op.stepdown, 0.05, 0.01..=100.0, 2, " mm") {
                op.stepdown = v;
            }
        });
        if crate::ui::chrome::icon_button(ui, "calc", "Aus Werkzeugtabelle neu berechnen").clicked() {
            recompute = true;
        }
    });
    if let Some(i) = input {
        if let Some(note) = chamfer_cut_input(op, t, &machine, i) {
            state.status = note;
        }
    }
    if recompute {
        apply_chamfer_cut(op, t, &machine);
    }
    let warn = cut_warnings(op, t, &machine, material);
    if !warn.is_empty() {
        card(ui, IconKind::Scan, "Hinweise", |ui| {
            for w in &warn {
                ui.colored_label(ui.visuals().warn_fg_color, egui::RichText::new(w).small());
            }
        });
    }
}

/// Fasen „Übersicht“: width and tip offset, and what follows from them.
fn chamfer_card(ui: &mut egui::Ui, state: &AppState, op: &mut crate::cam::operations::CamOperation) {
    let geom = state.cam_engine.feature(op.feature_id).and_then(|f| f.chamfer);
    let tool = op.tool_id.and_then(|t| state.cam.tools.get(&t)).cloned();
    card(ui, IconKind::StratContour, "Fase", |ui| {
        let model = geom.and_then(|g| g.model_width);
        if let Some(w) = model {
            info(ui, "Fasenbreite (Modell)", format!("{w:.2} mm"));
            if let Some(a) = geom.and_then(|g| g.model_half_angle_deg) {
                info(ui, "Fasenwinkel (Modell)", format!("{a:.1}° zur Achse"));
            }
        } else {
            row(ui, "Fasenbreite b", |ui| {
                ui.add(egui::DragValue::new(&mut op.chamfer.width).speed(0.05).range(0.05..=20.0).max_decimals(2).suffix(" mm"))
                    .on_hover_text("Waagerechter Schenkel der Fase (Kante brechen).");
            });
        }
        row(ui, "Spitzenversatz e", |ui| {
            ui.add(egui::DragValue::new(&mut op.chamfer.tip_offset).speed(0.05).range(0.0..=10.0).max_decimals(2).suffix(" mm"))
                .on_hover_text("So weit geht die Spitze unter die Fase, damit sie deren Unterkante nicht schneidet.");
        });
        if let Some(g) = geom {
            info(ui, "Seite", if g.part_inside { "Außenkante (Bauteil innen)" } else { "Öffnung (Bauteil außen)" });
        }
        match tool.as_ref().map(|t| crate::cam::chamfer::chamfer_cut(t, &op.chamfer, geom.as_ref())) {
            Some(Ok(c)) => {
                info(ui, "Fasenhöhe h = b / tan α", format!("{:.2} mm (α {:.1}°)", c.height, c.half_angle_deg));
                info(ui, "Spitzentiefe h + e", format!("{:.2} mm unter der Kante", c.depth));
                info(ui, "Achse a = d_t/2 + e·tan α", format!("{:.2} mm neben der Kante", c.offset));
                info(ui, "D_cap", format!("{:.2} mm", c.dcap));
            }
            Some(Err(e)) => {
                ui.colored_label(ui.visuals().warn_fg_color, egui::RichText::new(e).small());
            }
            None => {
                ui.label(egui::RichText::new("Kein Werkzeug — Fasenfräser wählen.").small().weak());
            }
        }
    });
}

/// Gewindefräsen: the thread (empty = suggested from the hole / boss) and
/// what follows from it (ISO depths, passes, refusals of the ride).
fn thread_card(ui: &mut egui::Ui, state: &AppState, op: &mut crate::cam::operations::CamOperation) {
    use crate::cam::thread;
    let feature = state.cam_engine.feature(op.feature_id).cloned();
    let tool = op.tool_id.and_then(|t| state.cam.tools.get(&t)).cloned();
    card(ui, IconKind::StratDrill, "Gewinde", |ui| {
        let t = &mut op.thread;
        row(ui, "Art", |ui| {
            ui.selectable_value(&mut t.internal, true, "Innengewinde (Bohrung)");
            ui.selectable_value(&mut t.internal, false, "Außengewinde (Zapfen)");
        });
        row(ui, "Reihe", |ui| {
            for se in thread::ThreadSeries::ALL {
                if ui.selectable_label(t.series == se, se.label()).clicked() && t.series != se {
                    t.series = se;
                    // Another series: D and P from the hole / boss again.
                    (t.nominal_d, t.pitch) = (0.0, 0.0);
                }
            }
        });
        row(ui, "Größe", |ui| {
            let table = thread::series_table(t.series);
            let current = table
                .iter()
                .find(|(_, d, p)| (d - t.nominal_d).abs() < 1e-3 && (t.pitch == 0.0 || (p - t.pitch).abs() < 1e-4))
                .map_or_else(|| if t.nominal_d > 0.0 { "eigene".to_string() } else { "aus der Bohrung".to_string() }, |r| r.0.clone());
            egui::ComboBox::from_id_salt("thread_size").selected_text(current).show_ui(ui, |ui| {
                if ui.selectable_label(t.nominal_d == 0.0, "aus der Bohrung / dem Zapfen").clicked() {
                    (t.nominal_d, t.pitch) = (0.0, 0.0);
                }
                for (name, d, p) in &table {
                    if ui.selectable_label((d - t.nominal_d).abs() < 1e-3 && (p - t.pitch).abs() < 1e-4, name).clicked() {
                        (t.nominal_d, t.pitch) = (*d, *p);
                    }
                }
            });
        });
        row(ui, "Nenn-Ø D", |ui| {
            ui.add(egui::DragValue::new(&mut t.nominal_d).speed(0.1).range(0.0..=200.0).max_decimals(2).suffix(" mm"))
                .on_hover_text("0 = aus der Bohrung (Kernloch = D − P, DIN 336; Zoll D − 1/TPI) bzw. dem Zapfen-Ø");
            ui.label("Steigung P");
            ui.add(egui::DragValue::new(&mut t.pitch).speed(0.01).range(0.0..=10.0).max_decimals(4).suffix(" mm"))
                .on_hover_text("0 = aus der Tabelle der Reihe (ISO 261 Regelgewinde, ASME B1.1 UNC/UNF)");
        });
        row(ui, "Richtung", |ui| {
            ui.selectable_value(&mut t.right_hand, true, "rechts");
            ui.selectable_value(&mut t.right_hand, false, "links");
            ui.label("Gänge");
            ui.add(egui::DragValue::new(&mut t.starts).range(1..=8));
        });
        row(ui, "Gewindelänge", |ui| {
            ui.add(egui::DragValue::new(&mut t.length).speed(0.1).range(0.0..=500.0).max_decimals(2).suffix(" mm"))
                .on_hover_text("0 = ganze Tiefe des Features");
        });
        row(ui, "Radiale Durchgänge", |ui| {
            ui.add(egui::DragValue::new(&mut t.passes).range(1..=10))
                .on_hover_text("Gleicher Spanquerschnitt je Durchgang: Tiefe T·√(i/n) (Smid). Harte und zähe Werkstoffe: 2 und mehr (Sandvik).");
            ui.checkbox(&mut t.spring_pass, "Leerschnitt");
        });
        let Some(f) = feature.as_ref() else { return };
        let site = thread::site_of(f.kind, f.dimensions.primary, op.depth.max(f.dimensions.depth), f.hole_kind);
        match op.thread.resolve(&site) {
            Ok(r) => {
                info(ui, "Gewinde", format!("{} {}", r.designation(), if r.right_hand { "rechts" } else { "links" }));
                match r.series {
                    thread::ThreadSeries::Metric => {}
                    thread::ThreadSeries::Npt => {
                        if let Some(g) = thread::npt_geometry(r.nominal) {
                            let (lo, hi) = thread::npt_core_range(&g);
                            info(ui, "NPT (ASME B1.20.1)", format!("{:.1} TPI · Kegel 1:16 · h = 0,8·P = {:.3} mm", 25.4 / r.pitch, r.depth));
                            info(ui, "E0 / E1 · L1 / L2", format!("Ø{:.3} / Ø{:.3} mm · {:.2} / {:.2} mm", g.e0, g.e1, g.l1, g.l2));
                            info(ui, "Kernloch gerade", format!("Ø{lo:.2} (Handeinschraubtiefe) … Ø{hi:.2} (Stirn)"));
                        }
                        if let Some(f) = feature.as_ref() {
                            let site = thread::site_of(f.kind, f.dimensions.primary, op.depth.max(f.dimensions.depth), f.hole_kind);
                            if let Some(n) = thread::npt_crest_note(&r, &site) {
                                ui.colored_label(ui.visuals().warn_fg_color, egui::RichText::new(n).small());
                            }
                        }
                    }
                    _ => info(ui, "Gänge pro Zoll", format!("{:.1} TPI · P {:.4} mm · Kernloch D − 1/TPI Ø{:.3} mm", 25.4 / r.pitch, r.pitch, r.d - r.pitch)),
                }
                info(
                    ui,
                    if r.internal { "Gewindetiefe H1 = 0,5413·P" } else { "Gewindetiefe h3 = 0,6134·P" },
                    format!("{:.3} mm", r.depth),
                );
                match tool.as_ref() {
                    Some(tl) if tl.kind == crate::cam::tool::ToolKind::ThreadMill => {
                        match thread::ride(&r, &site, &thread::tool_of(tl), 5.0) {
                            Ok(_) => {
                                let radii = thread::pass_radii(&r, &site, 0.5 * tl.diameter);
                                info(ui, "Mittelpunktsbahn", format!("r {:.3} mm (letzter Durchgang)", radii.last().copied().unwrap_or(0.0)));
                            }
                            Err(e) => {
                                ui.colored_label(ui.visuals().warn_fg_color, egui::RichText::new(e).small());
                            }
                        }
                    }
                    _ => {
                        ui.label(egui::RichText::new("Gewindefräser wählen.").small().weak());
                    }
                }
            }
            Err(e) => {
                ui.colored_label(ui.visuals().warn_fg_color, egui::RichText::new(e).small());
            }
        }
    });
}

/// Taschenfräsen „Aufmaß & Schlichtdurchgänge“: wall passes (count, ae) and
/// floor passes (count, ap); the clearing leaves their totals. A pocket
/// operation followed by „Wand schlichten“ only leaves the wall allowance.
fn pocket_finish_card(
    ui: &mut egui::Ui,
    op: &mut crate::cam::operations::CamOperation,
    tool: Option<&crate::cam::tool::CuttingToolSpec>,
) {
    use crate::cam::operations::RoughFinish;
    let d = tool.map(|t| t.diameter).unwrap_or(0.0);
    let wall_only = op.rough_finish == RoughFinish::Finish;
    card(ui, IconKind::StratPocket, "Aufmaß & Schlichtdurchgänge", |ui| {
        let f = &mut op.finish;
        row(ui, "Wand: Gänge", |ui| {
            ui.add(egui::DragValue::new(&mut f.wall_passes).range(0..=20).suffix(" Gänge"));
        });
        row(ui, "Wand: ae je Gang", |ui| {
            ui.add(egui::DragValue::new(&mut f.wall_step).speed(0.01).range(0.01..=5.0).max_decimals(2).suffix(" mm"))
                .on_hover_text("Seitliche Zustellung beim Schlichten: 2 … 5 % des Fräserdurchmessers. Standard 5 % Dc.");
            if d > 1e-6 && crate::ui::chrome::icon_button(ui, "calc", "5 % Dc").clicked() {
                f.wall_step = crate::cam::cutting_data::pocket_finish_defaults(d).wall_step;
            }
        });
        if !wall_only {
            row(ui, "Boden: Gänge", |ui| {
                ui.add(egui::DragValue::new(&mut f.floor_passes).range(0..=10).suffix(" Gänge"));
            });
            row(ui, "Boden: ap je Gang", |ui| {
                ui.add(egui::DragValue::new(&mut f.floor_step).speed(0.01).range(0.05..=5.0).max_decimals(2).suffix(" mm"))
                    .on_hover_text("Axiale Zustellung beim Schlichten: 0,5 … 1,0 mm.");
            });
        }
        let note = match op.rough_finish {
            RoughFinish::Finish => format!(
                "Nur Wandbahnen: {} Ringe à {:.2} mm, der letzte auf der Wand — nimmt Aufmaß und Ecken der Operation davor ab.",
                f.wall_passes, f.wall_step
            ),
            RoughFinish::Rough => format!(
                "Schruppt auf Aufmaß Wand {:.2} mm (für „Wand schlichten“ danach), Boden {:.2} mm in {} Gängen.",
                f.wall_total(),
                f.floor_total(),
                f.floor_passes
            ),
            RoughFinish::Single => format!(
                "Schruppt auf Aufmaß Wand {:.2} / Boden {:.2} mm, dann die Schlichtgänge — alle Ebenen ≤ Zustellung.",
                f.wall_total(),
                f.floor_total()
            ),
        };
        ui.label(egui::RichText::new(note).small().weak());
        if d > 1e-6 && f.wall_passes > 0 && op.spindle_rpm > 1e-6 {
            let z = tool.map(|t| t.flutes.max(1) as f64).unwrap_or(1.0);
            let fz = op.feed_rate / (op.spindle_rpm * z);
            info(ui, "hex Wandgang", format!("{:.4} mm", crate::cam::cutting_data::hex_of(fz, d, f.wall_step)));
        }
        let warn = crate::ui::theme::tokens().warning;
        for w in crate::cam::cutting_data::pocket_finish_warnings(f, d) {
            ui.colored_label(warn, w);
        }
        if !wall_only && f.floor_passes > 0 && f.floor_step > op.stepdown + 1e-9 {
            ui.colored_label(
                warn,
                format!(
                    "Boden-ap {:.2} mm > Zustellung {:.2} mm — der Bodengang nimmt nur die Zustellung (nie tiefer als ap).",
                    f.floor_step, op.stepdown
                ),
            );
        }
    });
}

/// Planfräsen „Durchgänge“: optional finishing stepdowns at the end (the
/// last layers before the plane).
fn face_finish_card(ui: &mut egui::Ui, op: &mut crate::cam::operations::CamOperation) {
    card(ui, IconKind::StratFace, "Schlichtdurchgänge", |ui| {
        let f = &mut op.finish;
        let mut on = f.floor_passes > 0;
        if ui
            .checkbox(&mut on, "Schlichtdurchgänge")
            .on_hover_text("Die letzten Lagen vor dem Endmaß mit eigener, kleiner Zustellung.")
            .changed()
        {
            if on {
                f.floor_passes = 1;
                if f.floor_step <= 1e-6 {
                    f.floor_step = crate::cam::cutting_data::FACE_FINISH_AP_MM;
                }
            } else {
                f.floor_passes = 0;
            }
        }
        if f.floor_passes > 0 {
            row(ui, "Anzahl", |ui| {
                ui.add(egui::DragValue::new(&mut f.floor_passes).range(1..=10).suffix(" Gänge"));
            });
            row(ui, "Zustellung je Gang", |ui| {
                ui.add(egui::DragValue::new(&mut f.floor_step).speed(0.01).range(0.05..=5.0).max_decimals(2).suffix(" mm"))
                    .on_hover_text("Axiale Zustellung beim Schlichten: 0,5 … 1,0 mm.");
            });
        }
        f.wall_passes = 0;
        ui.label(
            egui::RichText::new(
                "Geschruppt wird bis auf Endmaß in gleichen Lagen ≤ Zustellung ap; \
                 Schlichtdurchgänge sind die letzten Lagen davon.",
            )
            .small()
            .weak(),
        );
    });
}

fn page_content(
    ui: &mut egui::Ui,
    state: &mut AppState,
    dlg: &mut crate::app::op_dialog::OpDialog,
) {
    let op_id = dlg.op_id;
    let op = &mut dlg.draft;
    match dlg.page {
        OpPage::Uebersicht => {
            card(ui, chrome::strategy_icon(op.kind), "Strategie", |ui| {
                let mut kind = op.kind;
                egui::ComboBox::from_id_salt("ow_kind")
                    .selected_text(kind.label())
                    .width(220.0)
                    .show_ui(ui, |ui| {
                        use crate::cam::OperationKind::*;
                        for k in [
                            FaceMilling,
                            StockClearing,
                            PocketMilling,
                            AdaptiveClearing,
                            ContourMilling,
                            SlotMilling,
                            Drilling,
                            ThreeDFinishing,
                        ] {
                            ui.selectable_value(&mut kind, k, k.label());
                        }
                    });
                crate::app::op_dialog::set_draft_kind(op, kind);
                row(ui, "Name", |ui| {
                    ui.add(egui::TextEdit::singleline(&mut op.name).desired_width(280.0));
                });
                ui.checkbox(&mut op.enabled, "Operation aktiv");
                if op.kind == crate::cam::OperationKind::Chamfering {
                    chamfer_card(ui, state, op);
                }
                if op.kind == crate::cam::OperationKind::ThreadMilling {
                    thread_card(ui, state, op);
                }
                if op.kind == crate::cam::OperationKind::FaceMilling {
                    use crate::cam::operations::{FacePattern, FaceRegion};
                    row(ui, "Bereich", |ui| {
                        for r in FaceRegion::ALL {
                            ui.selectable_value(&mut op.face_region, r, r.label());
                        }
                    });
                    ui.label(
                        egui::RichText::new(match op.face_region {
                            FaceRegion::Stock => {
                                "Die ganze Rohteil-Oberseite bis auf die Fläche, Überlauf ein Werkzeugradius                                  über die Rohteilkante (nur wenn die Fläche die oberste des Bauteils ist)."
                            }
                            FaceRegion::PartHull => {
                                "Nur die Hülle des Bauteil-Grundrisses; Rohteil daneben bleibt stehen."
                            }
                        })
                        .small()
                        .weak(),
                    );
                    let before = op.face_pattern;
                    row(ui, "Bahnmuster", |ui| {
                        for p in FacePattern::ALL {
                            ui.selectable_value(&mut op.face_pattern, p, p.label());
                        }
                    });
                    // Another pattern: ae for it, the other values follow.
                    if op.face_pattern != before {
                        if let Some(t) = op.tool_id.and_then(|t| state.cam.tools.get(&t)) {
                            crate::cam::cutting_data::face_cut_input(
                                op,
                                t,
                                &state.cam.tool_library.machine,
                                state.cam.library_material,
                                crate::cam::cutting_data::FaceInput::Pattern,
                            );
                        }
                    }
                    if op.face_pattern == FacePattern::Trochoidal {
                        ui.label(
                            egui::RichText::new(
                                "Jede Lage mit konstantem Eingriff (adaptiver Kern), kleine Schrittweite, \
                                 Vorschub nach Spanausdünnung.",
                            )
                            .small()
                            .weak(),
                        );
                    }
                    if op.face_pattern == FacePattern::Spiral {
                        ui.label(
                            egui::RichText::new(
                                "Ringe von außen nach innen, auch um Inseln, Ecken mit ¼ Dc gerundet, \
                                 Gleichlauf.",
                            )
                            .small()
                            .weak(),
                        );
                    }
                }
            });
            card(ui, IconKind::Feature, "Feature", |ui| {
                let feat = state.cam_engine.feature(op.feature_id);
                info(
                    ui,
                    "Feature",
                    feat.map(|f| f.name.clone()).unwrap_or_else(|| "—".into()),
                );
                if let Some(f) = feat {
                    info(ui, "Art", f.kind.label());
                    info(
                        ui,
                        "Maße",
                        format!(
                            "{:.1} × {:.1} × {:.1} mm",
                            f.dimensions.primary, f.dimensions.secondary, f.dimensions.depth
                        ),
                    );
                    if let Some(tilt) = f.tilt_to_axis_deg {
                        info(ui, "Neigung zur Achse", format!("{tilt:.1}°"));
                    }
                }
                info(
                    ui,
                    "Bereich",
                    if op.feature_bound_region {
                        "auf Feature begrenzt"
                    } else {
                        "Feature-Kontur"
                    },
                );
            });
            card(ui, IconKind::Stock, "Rohteil", |ui| {
                let m = state.cam.library_material;
                info(ui, "Werkstoff", m.label().to_string());
                info(ui, "Gruppe", m.group().label().to_string());
                info(
                    ui,
                    "kc1 / mc",
                    m.data().kc.map_or_else(
                        || "kein Wert (Zustellung aus der Werkzeugtabelle)".to_string(),
                        |(k, mc, code)| format!("{k:.0} N/mm² / {mc:.2} ({code})"),
                    ),
                );
                if state.cam.stock.is_none() {
                    ui.label(egui::RichText::new("Noch kein Rohteil angelegt — Werkstoff im Rohteil-Dialog wählen.").small().weak());
                }
            });
            card(ui, IconKind::Scan, "Zustand", |ui| {
                if let Some(cur) = state.cam_engine.operation(op_id) {
                    let st = crate::app::op_status::op_status(&state.cam, cur);
                    ui.horizontal(|ui| {
                        let (d, _) = ui.allocate_exact_size(egui::vec2(12.0, 12.0), Sense::hover());
                        ui.painter().circle_filled(
                            d.center(),
                            5.0,
                            st.color(&crate::ui::theme::tokens()),
                        );
                        ui.label(st.label());
                    });
                    if let Some(r) = st.reason() {
                        ui.label(egui::RichText::new(r).small().weak());
                    }
                    info(ui, "Machbarkeit", cur.feasibility.label());
                }
            });
        }
        OpPage::Werkzeug => {
            card(ui, IconKind::Tool, "Werkzeug", |ui| {
                let mut tools: Vec<_> = state
                    .cam
                    .tools
                    .values()
                    .map(|t| (t.id, t.pocket, t.name.clone(), t.diameter, t.kind))
                    .collect();
                tools.sort_by(|a, b| {
                    a.3.partial_cmp(&b.3)
                        .unwrap_or(std::cmp::Ordering::Equal)
                        .then(a.1.cmp(&b.1))
                });
                let label = |tid: Option<crate::scene::object_id::ToolId>| -> String {
                    tid.and_then(|id| tools.iter().find(|x| x.0 == id))
                        .map(|x| match x.1 {
                            Some(p) => format!("T{p} · {} · Ø{:.1}", x.2, x.3),
                            None => format!("{} · Ø{:.1}", x.2, x.3),
                        })
                        .unwrap_or_else(|| "(kein Werkzeug)".into())
                };
                let tool_before = op.tool_id;
                // „Auswählen“ in the tool table (opened from here).
                if let Some(id) = state.tool_table.chosen.take() {
                    op.tool_id = Some(id);
                }
                // Combo and table button in one row, the combo centred on
                // the (taller) button height.
                ui.allocate_ui_with_layout(
                    egui::vec2(ui.available_width(), crate::ui::chrome::ICON_BUTTON_H),
                    egui::Layout::left_to_right(egui::Align::Center),
                    |ui| {
                        egui::ComboBox::from_id_salt("ow_tool")
                            .selected_text(label(op.tool_id))
                            .width(360.0)
                            .height(320.0)
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut op.tool_id, None, "(kein Werkzeug)");
                                for x in &tools {
                                    ui.selectable_value(&mut op.tool_id, Some(x.0), label(Some(x.0)));
                                }
                            });
                        if crate::ui::chrome::icon_button(ui, "tool", "Werkzeugtabelle öffnen…").clicked() {
                            crate::ui::tool_table::open_for_op(state, op.tool_id);
                        }
                    },
                );
                // Fasen: another tool — cutting values at its D_cap anew.
                if op.tool_id != tool_before && op.kind == crate::cam::OperationKind::Chamfering {
                    if let Some(t) = op.tool_id.and_then(|t| state.cam.tools.get(&t)) {
                        crate::cam::cutting_data::apply_chamfer_cut(op, t, &state.cam.tool_library.machine);
                    }
                }
                // Taschenfräsen: another tool — wall pass ae 5 % of its Dc.
                if op.tool_id != tool_before && op.kind == crate::cam::OperationKind::PocketMilling {
                    if let Some(t) = op.tool_id.and_then(|t| state.cam.tools.get(&t)) {
                        op.finish.wall_step = crate::cam::cutting_data::pocket_finish_defaults(t.diameter).wall_step;
                    }
                }
                // Planfräsen: another tool — all cutting values by formula anew.
                if op.tool_id != tool_before && op.kind == crate::cam::OperationKind::FaceMilling {
                    if let Some(t) = op.tool_id.and_then(|t| state.cam.tools.get(&t)) {
                        crate::cam::cutting_data::face_cut_input(
                            op,
                            t,
                            &state.cam.tool_library.machine,
                            state.cam.library_material,
                            crate::cam::cutting_data::FaceInput::Tool,
                        );
                    }
                }
            });
            if let Some(tool) = op.tool_id.and_then(|t| state.cam.tools.get(&t)) {
                card(ui, IconKind::Tool, "Werkzeugdaten", |ui| {
                    info(ui, "Typ", format!("{:?}", tool.kind));
                    info(ui, "Durchmesser", format!("{:.2} mm", tool.diameter));
                    info(ui, "Eckenradius", format!("{:.2} mm", tool.corner_radius));
                    info(
                        ui,
                        "Schneidenlänge l2",
                        format!("{:.1} mm", tool.flute_length),
                    );
                    info(
                        ui,
                        "Nutzbare Tiefe (l3)",
                        format!("{:.1} mm", tool.usable_depth()),
                    );
                    info(ui, "Gesamtlänge", format!("{:.1} mm", tool.overall_length));
                    info(ui, "Zähne", tool.flutes.to_string());
                    info(
                        ui,
                        "Axial eintauchen",
                        if tool.may_enter_axially() {
                            "ja (Bohrer / über Mitte schneidend)"
                        } else {
                            "nein — nur Rampe / Helix / von außen"
                        },
                    );
                    ui.label(
                        egui::RichText::new("Werkzeugdaten ändern: Werkzeugtabelle.")
                            .small()
                            .weak(),
                    );
                });
            }
        }
        OpPage::Schnittdaten => {
            cutting_data_page(ui, state, op_id, op);
        }
        OpPage::Hoehen => {
            card(ui, IconKind::View, "Höhen", |ui| {
                row(ui, "Sicherheitsabstand", |ui| {
                    ui.add(
                        egui::DragValue::new(&mut op.clearance)
                            .speed(0.1)
                            .range(0.5..=200.0)
                            .suffix(" mm"),
                    );
                });
                row(ui, "Tiefe", |ui| {
                    ui.add(
                        egui::DragValue::new(&mut op.depth)
                            .speed(0.1)
                            .range(0.0..=500.0)
                            .suffix(" mm"),
                    );
                });
                info(ui, "Oberkante", "aus Restmaterial (automatisch)");
            });
        }
        OpPage::Durchgaenge => {
            if op.kind == crate::cam::OperationKind::FaceMilling {
                face_finish_card(ui, op);
            }
            if op.kind == crate::cam::operations::OperationKind::PocketMilling {
                let tool = op.tool_id.and_then(|t| state.cam.tools.get(&t)).cloned();
                pocket_finish_card(ui, op, tool.as_ref());
            }
            let contour = op.kind == crate::cam::operations::OperationKind::ContourMilling;
            if op.kind == crate::cam::operations::OperationKind::AdaptiveClearing || contour {
                // Islands in the region of a planar face: the minimum holds.
                let islands = !contour && state.cam_engine.feature(op.feature_id).is_some_and(|f| {
                    f.kind == crate::cam::feature::FeatureKind::PlanarFace
                        && crate::cam::validation::face_clearing_has_islands(
                            f,
                            op.approach,
                            &state.cam_engine.features,
                        )
                });
                card(ui, IconKind::StratFace, "Schlichten im letzten Gang", |ui| {
                    let f = &mut op.finish;
                    let min_n = if islands { 1 } else { 0 };
                    let pair = |ui: &mut egui::Ui, label: &str, n: &mut u32, mm: &mut f64, tip: &str| {
                        row(ui, label, |ui| {
                            ui.add(egui::DragValue::new(n).range(min_n..=10).suffix(" Gänge"))
                                .on_hover_text(tip);
                            ui.label("je");
                            ui.add(
                                egui::DragValue::new(mm)
                                    .speed(0.01)
                                    .range(0.0..=5.0)
                                    .max_decimals(2)
                                    .suffix(" mm"),
                            )
                            .on_hover_text("Material, das jeder Schlichtgang abnimmt.");
                        });
                    };
                    pair(
                        ui,
                        "Boden",
                        &mut f.floor_passes,
                        &mut f.floor_step,
                        "Das Räumen bleibt Anzahl × mm über dem Boden; danach je Gang eine \
                         Ebene von mm Tiefe. 0 = aus.",
                    );
                    pair(
                        ui,
                        "Wand",
                        &mut f.wall_passes,
                        &mut f.wall_step,
                        "Das Räumen bleibt Anzahl × mm von Wänden und Inseln weg; danach je \
                         Gang ein Umlauf, der mm seitlich nimmt (Gleichlauf, Ebenen ≤ Zustellung). 0 = aus.",
                    );
                    if islands {
                        *f = f.with_island_minimum();
                        ui.label(
                            egui::RichText::new(format!(
                                "Inseln im Bereich: Boden und Wand mindestens {:.1} mm, mindestens ein Gang. \
                                 Der Räumkern rechnet auf einem Raster und kommt bis etwa 0,25 mm näher an \
                                 die Insel als geplant — mit weniger Aufmaß würde das Schruppen sie anschneiden. \
                                 Und ein Schlichtgang braucht eine Schicht, die er schneidet statt schabt.",
                                crate::cam::operations::FinishPasses::ISLAND_MIN_MM
                            ))
                            .small()
                            .weak(),
                        );
                    }
                    if contour {
                        ui.label(
                            egui::RichText::new(
                                "Konturfräsen: das Schruppen bleibt Anzahl × mm von der Wand weg, \
                                 jeder Wandgang fährt einen Umlauf näher (Ebenen ≤ Zustellung). \
                                 Boden nur, wo die Kontur nicht durch das Rohteil geht.",
                            )
                            .small()
                            .weak(),
                        );
                    }
                    let (af, aw) = (f.floor_total(), f.wall_total());
                    if af > 0.0 || aw > 0.0 {
                        let what = if contour { "Aufmaß beim Schruppen" } else { "Aufmaß beim Räumen" };
                        info(ui, what, format!("Boden {af:.2} mm · Wand {aw:.2} mm"));
                    }
                });
            }
            if op.kind == crate::cam::operations::OperationKind::PocketMilling {
                // M72: dogbone reliefs (released per operation).
                card(ui, IconKind::StratPocket, "Ecken", |ui| {
                    ui.checkbox(&mut op.dogbone, "Dogbone-Freischnitte in Innenecken")
                        .on_hover_text(
                            "Fräst in jeder spitzen Innenecke der Tasche entlang der \
                             Winkelhalbierenden bis die Schneide die Ecke erreicht — damit \
                             eckige Gegenstücke passen. Das geht absichtlich über die CAD-Kontur \
                             hinaus; die Bauteilprüfung nimmt genau diese Eckbereiche aus. Wirkt im \
                             Gang auf der Wand (Schlichten / Einzeln), nicht beim Schruppen mit Aufmaß.",
                        );
                });
            }
            if op.kind == crate::cam::operations::OperationKind::Drilling {
                // M70: helix boring with a milling cutter.
                card(ui, IconKind::StratDrill, "Bohrverfahren", |ui| {
                    ui.checkbox(&mut op.helix_bore, "Helixbohren (mit Fräser)")
                        .on_hover_text(
                            "Bohrung per Helix-Interpolation mit einem Schaftfräser kleiner als \
                             die Bohrung: ebenenweise Helix (keine axiale Einfahrt), dann Ringe \
                             bis zur Wand. Für Bohrungen ohne passenden Bohrer.",
                        );
                    ui.horizontal(|ui| {
                        use crate::cam::operations::BoreFinish;
                        ui.label("Danach separat").on_hover_text(
                            "Bohrung wird bewusst kleiner gebohrt und außerhalb des Programms \
                             auf Maß gebracht. Hebt die Untermaß-Sperre des Exports auf.",
                        );
                        egui::ComboBox::from_id_salt("op_bore_finish")
                            .selected_text(op.bore_finish.map_or("nein", |f| f.label_de()))
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut op.bore_finish, None, "nein");
                                for f in [BoreFinish::Reaming, BoreFinish::Thread] {
                                    ui.selectable_value(&mut op.bore_finish, Some(f), f.label_de());
                                }
                            });
                    });
                    ui.checkbox(&mut op.steps_elsewhere, "Stufen/Senkung werden separat gefertigt")
                        .on_hover_text(
                            "Ohne Haken sperrt eine offene Stufe oder Senkung dieser Bohrung \
                             den Export.",
                        );
                });
            }
            if op.kind == crate::cam::operations::OperationKind::ContourMilling {
                // M69: adaptive profiling (engagement controlled) instead of a
                // plain contour pass.
                card(ui, IconKind::StratAdaptive, "Profil", |ui| {
                    ui.checkbox(&mut op.adaptive_profile, "Adaptiv profilieren (eingriffsgeregelt)")
                        .on_hover_text(
                            "Räumt das Rohteil außerhalb der Kontur mit gleichbleibendem \
                             Eingriff (Schrittweite) und endet auf der Kontur. Sinnvoll bei \
                             viel Material um die Kontur (z. B. Rohteilecken um runde Teile).",
                        );
                    let mut on = op.tabs.is_some();
                    if ui
                        .checkbox(&mut on, "Haltestege")
                        .on_hover_text(
                            "Lässt Brücken zum umgebenden Rohteil stehen, wenn die Kontur das \
                             Teil freischneidet. Nur ohne adaptives Profilieren; außerhalb der \
                             Fräsbahn muss Rohteil stehen bleiben.",
                        )
                        .changed()
                    {
                        op.tabs = on.then(Default::default);
                    }
                    if let Some(t) = op.tabs.as_mut() {
                        ui.horizontal(|ui| {
                            ui.label("Anzahl");
                            ui.add(egui::DragValue::new(&mut t.count).range(2..=50));
                            ui.label("Breite");
                            ui.add(
                                egui::DragValue::new(&mut t.width)
                                    .range(0.5..=100.0)
                                    .speed(0.1)
                                    .suffix(" mm"),
                            );
                            ui.label("Höhe");
                            ui.add(
                                egui::DragValue::new(&mut t.height)
                                    .range(0.2..=50.0)
                                    .speed(0.1)
                                    .suffix(" mm"),
                            );
                        });
                    }
                });
            }
            card(ui, IconKind::Path, "Reihenfolge", |ui| {
                let order = &state.cam_engine.operation_order;
                let pos = order
                    .iter()
                    .position(|id| *id == op_id)
                    .map(|i| i + 1)
                    .unwrap_or(0);
                info(ui, "Position im Plan", format!("{pos} von {}", order.len()));
                ui.label(
                    egui::RichText::new(
                        "Die Reihenfolge ergibt sich aus der Planung (Abhängigkeiten).",
                    )
                    .small()
                    .weak(),
                );
            });
        }
        OpPage::Anfahren => {
            card(ui, IconKind::Play, "Einfahren", |ui| {
                // M67: only the entries the generator implements for this
                // strategy; a single one is fixed (shown, not selectable).
                let tool = op.tool_id.and_then(|t| state.cam.tools.get(&t));
                let opts = if op.kind == crate::cam::operations::OperationKind::Drilling && op.helix_bore {
                    vec![crate::cam::operations::EntryOption {
                        lead: crate::cam::operations::LeadStrategy::Plunge,
                        label: "Helix (ebenenweise)",
                        detail: "Je Ebene Helix ≤ 1:10, höchstens ¼ des Helixkreis-Ø tief, dann flache Runde.",
                    }]
                } else {
                    crate::cam::operations::entry_options(op.kind, tool)
                };
                let cur = crate::cam::operations::current_entry(op.kind, op.lead_in, tool);
                match opts.len() {
                    0 => {
                        row(ui, "Eintauchen", |ui| {
                            ui.colored_label(
                                crate::ui::theme::tokens().error,
                                "kein zulässiges Eintauchen — Werkzeug schneidet nicht über Mitte",
                            );
                        });
                    }
                    1 => info(ui, "Eintauchen", opts[0].label),
                    _ => {
                        row(ui, "Eintauchen", |ui| {
                            egui::ComboBox::from_id_salt("ow_lead_in")
                                .selected_text(cur.as_ref().map(|c| c.label).unwrap_or("—"))
                                .width(260.0)
                                .show_ui(ui, |ui| {
                                    for o in &opts {
                                        let sel = cur.as_ref().is_some_and(|c| c.lead == o.lead);
                                        if ui
                                            .selectable_label(sel, o.label)
                                            .on_hover_text(o.detail)
                                            .clicked()
                                        {
                                            op.lead_in = o.lead;
                                        }
                                    }
                                });
                        });
                    }
                }
                if let Some(c) = crate::cam::operations::current_entry(op.kind, op.lead_in, tool) {
                    ui.label(egui::RichText::new(c.detail).small().weak());
                }
                // Adaptive clearing from outside: the stock side it starts at.
                if op.kind == crate::cam::operations::OperationKind::AdaptiveClearing
                    && op.lead_in != crate::cam::operations::LeadStrategy::Helix
                {
                    row(ui, "Einfahrseite", |ui| {
                        egui::ComboBox::from_id_salt("ow_entry_side")
                            .selected_text(op.entry.side.label())
                            .width(260.0)
                            .show_ui(ui, |ui| {
                                for side in crate::cam::operations::EntrySide::ALL {
                                    ui.selectable_value(&mut op.entry.side, side, side.label());
                                }
                            })
                            .response
                            .on_hover_text(
                                "Rohteilseite, an der die Einfahrt von außen beginnt. Automatisch: \
                                 die erste Seite (−Y, +Y, −X, +X) ohne Spannmittel daneben. \
                                 Am Nullpunkt: die zulässige Einfahrstelle, die dem WCS-Nullpunkt \
                                 am nächsten liegt.",
                            );
                    });
                }
                info(ui, "Austauchen", "Rückzug aus dem geräumten Bereich");
            });
            // M73: entry slope and entry feed (strategy default when unset).
            card(ui, IconKind::Play, "Einfahrwerte", |ui| {
                row(ui, "Steigung", |ui| {
                    let mut own = op.entry.slope.is_some();
                    if ui.checkbox(&mut own, "eigene").changed() {
                        op.entry.slope = own.then_some(0.1);
                    }
                    match op.entry.slope.as_mut() {
                        Some(sl) => {
                            let mut n = 1.0 / sl.max(1e-3);
                            if ui
                                .add(egui::DragValue::new(&mut n).range(4.0..=100.0).speed(0.2).prefix("1 : "))
                                .on_hover_text("Höhe : Länge von Rampe / Helix. Steiler als 1 : 4 lässt der Einfahr-Wächter nicht zu.")
                                .changed()
                            {
                                *sl = 1.0 / n.max(4.0);
                            }
                        }
                        None => {
                            ui.label(
                                egui::RichText::new("Standard der Strategie (1 : 10, Kontur 1 : 19)")
                                    .small()
                                    .weak(),
                            );
                        }
                    }
                });
                row(ui, "Einfahr-Vorschub", |ui| {
                    let mut own = op.entry.feed_factor.is_some();
                    if ui.checkbox(&mut own, "eigener").changed() {
                        op.entry.feed_factor = own.then_some(0.5);
                    }
                    match op.entry.feed_factor.as_mut() {
                        Some(f) => {
                            let mut pct = *f * 100.0;
                            if ui
                                .add(egui::DragValue::new(&mut pct).range(5.0..=100.0).speed(1.0).suffix(" %"))
                                .on_hover_text("Vorschub auf Rampe, Helix und Bogen in % des Bahnvorschubs.")
                                .changed()
                            {
                                *f = (pct / 100.0).clamp(0.05, 1.0);
                            }
                            ui.label(
                                egui::RichText::new(format!("= {:.0} mm/min", op.feed_rate * *f))
                                    .small()
                                    .weak(),
                            );
                        }
                        None => {
                            ui.label(egui::RichText::new("wie Bahnvorschub").small().weak());
                        }
                    }
                });
                ui.label(
                    egui::RichText::new(
                        "Ins Material nur über Rampe, Helix, von außen oder vorgebohrt. \
                         Senkrecht nur beim Bohren mit Bohrer / über Mitte schneidendem Fräser.",
                    )
                    .small()
                    .weak(),
                );
            });
        }
        OpPage::Aufspannung => {
            card(ui, IconKind::Wcs, "Aufspannung", |ui| {
                let setups: Vec<_> = state
                    .cam_engine
                    .setups
                    .iter()
                    .map(|s| (s.id, format!("{} · {}", s.name, s.wcs_slot.label())))
                    .collect();
                let cur = op
                    .setup_id
                    .and_then(|sid| setups.iter().find(|x| x.0 == sid))
                    .map(|x| x.1.clone())
                    .unwrap_or_else(|| "(keine)".into());
                egui::ComboBox::from_id_salt("ow_setup")
                    .selected_text(cur)
                    .width(260.0)
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut op.setup_id, None, "(keine)");
                        for (sid, name) in &setups {
                            ui.selectable_value(&mut op.setup_id, Some(*sid), name);
                        }
                    });
                if let Some(s) = op.setup_id.and_then(|sid| state.cam_engine.setup(sid)) {
                    let o = s.origin();
                    let a = s.tool_axis();
                    info(
                        ui,
                        "Nullpunkt",
                        format!("X {:.2} · Y {:.2} · Z {:.2}", o.x, o.y, o.z),
                    );
                    info(
                        ui,
                        "Werkzeugachse",
                        format!("({:.3}, {:.3}, {:.3})", a.x, a.y, a.z),
                    );
                    info(ui, "Features", s.feature_ids.len().to_string());
                }
            });
        }
        OpPage::Rohteil => {
            card(ui, IconKind::Stock, "Rohteil", |ui| {
                match state.cam.stock.as_ref() {
                    Some(st) => {
                        let s = st.size();
                        info(
                            ui,
                            "Größe",
                            format!("{:.1} × {:.1} × {:.1} mm", s.x, s.y, s.z),
                        );
                        info(ui, "Oberkante", format!("Z {:.2}", st.aabb.max.z));
                    }
                    None => {
                        ui.label(
                            egui::RichText::new("Kein Rohteil — Vorbereiten → Rohteil").weak(),
                        );
                    }
                }
            });
        }
        OpPage::Maschine => {
            card(ui, IconKind::Machine, "Maschine", |ui| {
                info(
                    ui,
                    "Achsen",
                    "3 Linearachsen, max. 3+1 (Rotation nur positionierend)",
                );
                let findings = state
                    .cam_engine
                    .machine_findings
                    .iter()
                    .filter(|f| f.feature_id == op.feature_id)
                    .collect::<Vec<_>>();
                if findings.is_empty() {
                    ui.label(
                        egui::RichText::new("keine Befunde zu diesem Feature")
                            .small()
                            .weak(),
                    );
                }
                for f in findings {
                    ui.label(egui::RichText::new(&f.reason).small());
                    for a in &f.alternatives {
                        ui.label(egui::RichText::new(format!("→ {a}")).small().weak());
                    }
                }
            });
        }
        OpPage::Sicherheit => {
            card(ui, IconKind::Scan, "Sicherheit", |ui| {
                crate::ui::properties::show_operation_safety(ui, state, op_id);
            });
        }
        OpPage::Notizen => {
            // Sentences to read: the full page width (no title column) and a
            // larger font than the value rows.
            let t = crate::ui::theme::tokens();
            let w = ui.available_width();
            egui::Frame::new()
                .stroke(Stroke::new(1.0_f32, t.border))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(egui::Margin::same(14))
                .show(ui, |ui| {
                    ui.set_width(w - 30.0);
                    ui.set_min_height(440.0);
                    if op.strategy_notes.is_empty() {
                        ui.label(egui::RichText::new("keine").size(15.0).weak());
                    }
                    for n in &op.strategy_notes {
                        ui.add(egui::Label::new(egui::RichText::new(format!("• {n}")).size(15.0)).wrap());
                        ui.add_space(8.0);
                    }
                });
        }
        OpPage::Diagnose => {
            let snapshot = op.clone();
            card(ui, IconKind::Zoom, "Diagnose", |ui| {
                crate::ui::properties::show_operation_advanced(ui, state, &snapshot, op_id);
            });
        }
    }
}

/// Gewindefräsen: power at the largest radial pass (groove area, Kienzle)
/// and its spindle warnings.
fn thread_power_card(
    ui: &mut egui::Ui,
    state: &AppState,
    op: &crate::cam::operations::CamOperation,
    tool: Option<&crate::cam::tool::CuttingToolSpec>,
    machine: &crate::cam::tool_library::MachineProfile,
) {
    use crate::cam::{cutting_data, thread};
    let Some(t) = tool.filter(|t| t.diameter > 1e-6) else { return };
    let Some(f) = state.cam_engine.feature(op.feature_id) else { return };
    let site = thread::site_of(f.kind, f.dimensions.primary, op.depth.max(f.dimensions.depth), f.hole_kind);
    let Ok(r) = op.thread.resolve(&site) else { return };
    let material = state.cam.library_material;
    let load = cutting_data::thread_cut_load(op, t, machine, material, &r, &site);
    card(ui, IconKind::Tess, "Leistung (größter Durchgang)", |ui| {
        kienzle_rows(ui, op, t, machine, material, load);
        ui.label(egui::RichText::new("ⓘ Gerechnet mit").small().weak()).on_hover_text(
            "Pc = A·vf·kc / 60·10⁶ (Sandvik, ae·ap = A): A die Fläche der Gewindefurche, die der \
             größte radiale Durchgang abträgt (ISO 68-1, Flanken 60°), × Zahnreihen eines \
             Mehrzahn-Fräsers; vf der Vorschub an der Schneide (EMUGE); kc bei der mittleren \
             Spandicke eines geraden Schnitts mit ae = Durchgangstiefe (innen ist der \
             Eingriffsbogen etwas länger, kc etwas höher).",
        );
        if let Some(l) = load {
            let warn = crate::ui::theme::tokens().warning;
            for w in cutting_data::load_warnings(&l, machine) {
                ui.colored_label(warn, w);
            }
        }
    });
}

/// Kienzle rows of the cutting values: ISO group and kc, power at the
/// cutter and at the spindle (η), torque, the force on one tooth, and the
/// reserve a worn edge needs (K_ver).
fn kienzle_rows(
    ui: &mut egui::Ui,
    op: &crate::cam::operations::CamOperation,
    t: &crate::cam::tool::CuttingToolSpec,
    machine: &crate::cam::tool_library::MachineProfile,
    material: crate::cam::tool_library::Material,
    load: Option<crate::cam::cutting_data::CutLoad>,
) {
    use crate::cam::cutting_data::WEAR_FACTOR;
    let iso = material.iso();
    let [r, g, b] = iso.rgb();
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(format!(" {} ", iso.letter())).strong().color(egui::Color32::WHITE).background_color(egui::Color32::from_rgb(r, g, b)));
        let kc = material
            .data()
            .kc
            .map_or_else(|| "keine Kienzle-Werte".to_string(), |(k, m, code)| format!("kc1.1 {k:.0} N/mm² · mc {m:.2} ({code})"));
        ui.label(egui::RichText::new(format!("{} · {kc} · {}", material.label(), t.tool_material.label())).small());
    });
    let _ = op;
    let Some(l) = load else {
        info(ui, "Schnittleistung Pc", "kein kc für diesen Werkstoff".to_string());
        return;
    };
    let limit = machine
        .spindle_power()
        .map_or_else(|| "Spindelleistung nicht angegeben".to_string(), |p| format!("Spindel {p:.2} kW"));
    info(ui, "kc (Kienzle)", format!("{:.0} N/mm²", l.kc));
    info(
        ui,
        "Schnittleistung Pc",
        format!("{:.2} kW · an der Spindel {:.2} kW (η {:.2}) · {limit}", l.pc, l.p_spindle, machine.eta()),
    );
    let mlimit = machine.spindle_torque().map_or_else(String::new, |m| format!(" · Spindel {m:.1} Nm"));
    info(ui, "Drehmoment Mc", format!("{:.2} Nm{mlimit}", l.torque));
    info(ui, "Schnittkraft je Schneide", format!("{:.0} N (bei hex)", l.fc_tooth));
    info(
        ui,
        "Mit Verschleiß",
        format!("Pc × {WEAR_FACTOR:.1} = {:.2} kW an der Spindel", l.p_spindle * WEAR_FACTOR),
    );
}

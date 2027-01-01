//! M58 — operation window: modal, left navigation in groups, grouped
//! settings on the right, search, footer Werkzeugwerte / Abbrechen /
//! Anwenden / OK. Edits a draft (see `app::op_dialog`); the safety pages only
//! display results of the central checks.

use crate::i18n::units::UnitField;
use crate::app::op_dialog::OpPage;
use crate::app::state::AppState;
use crate::ui::chrome::{self, IconKind};
use crate::ui::tips::Tip as _;
use eframe::egui::{self, Color32, CornerRadius, Sense, Stroke};

const WIN_W: f32 = 920.0;
fn win_h() -> f32 {
    #[cfg(test)]
    return crate::ui::tips::audit::height(620.0);
    #[cfg(not(test))]
    620.0
}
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
/// 3D-Schruppen: only the feature or the whole part, and how deep at most.
fn rough_region_rows(ui: &mut egui::Ui, state: &AppState, op: &mut crate::cam::operations::CamOperation) {
    use crate::cam::operations::RoughRegion as R;
    let Some(kind) = state.cam_engine.feature(op.feature_id).map(|f| f.kind) else {
        return;
    };
    row(ui, "op_window.region", |ui| {
        if ui.selectable_label(op.rough_region.is_feature_only(kind), R::Feature.label()).clicked() {
            op.rough_region = R::feature_only(kind);
        }
        ui.selectable_value(&mut op.rough_region, R::Part, R::Part.label());
        // An operation from before the choice keeps its area until changed.
        if op.rough_region == R::Auto && !R::Auto.is_feature_only(kind) {
            let _ = ui.selectable_label(true, R::Auto.label());
        }
    });
    rough_depth_row(ui, op);
}

/// 3D-Schruppen: the deepest the cutter goes below the stock top.
/// Stufenfräsen: the stair height (the stepdown) and how far the stairs keep
/// off the face (0: up to it).
fn steps_rows(ui: &mut egui::Ui, op: &mut crate::cam::operations::CamOperation) {
    row(ui, "op_window.steps.height", |ui| {
        ui.add(egui::DragValue::new(&mut op.stepdown).speed(0.05).range(0.1..=20.0).max_decimals(2).unit(" mm"))
            .on_hover_text(t!("op_window.steps.height_hint"));
    });
    row(ui, "op_window.steps.allowance", |ui| {
        ui.add(egui::DragValue::new(&mut op.floor_allowance).speed(0.01).range(0.0..=5.0).max_decimals(2).unit(" mm"))
            .on_hover_text(t!("op_window.steps.allowance_hint"));
    });
    // The stair left between two levels on a face of slope α: stepdown high,
    // stepdown / tan α wide.
    ui.label(egui::RichText::new(t!("op_window.steps.note")).small().weak());
}

fn rough_depth_row(ui: &mut egui::Ui, op: &mut crate::cam::operations::CamOperation) {
    row(ui, "rough3d.depth_limit", |ui| {
        ui.add(
            egui::DragValue::new(&mut op.rough_depth)
                .speed(0.1)
                .range(0.0..=500.0)
                .max_decimals(2)
                .custom_formatter(|v, _| if v > 0.0 { crate::i18n::units::length(v, 2) } else { t!("rough3d.depth_auto").into() })
                .custom_parser(crate::i18n::units::parse_length),
        )
        .on_hover_text(t!("rough3d.depth_hint"));
    });
}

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

/// A setting: the text of `key` with the tooltip `{key}_tip` over the whole
/// row.
fn row(ui: &mut egui::Ui, key: &str, add: impl FnOnce(&mut egui::Ui)) {
    row_text(ui, crate::i18n::tr(key), crate::ui::tips::of(key), add);
}

fn row_text(ui: &mut egui::Ui, label: &str, tip: &str, add: impl FnOnce(&mut egui::Ui)) {
    let r = ui.horizontal(|ui| {
        ui.allocate_ui_with_layout(
            egui::vec2(150.0, 20.0),
            egui::Layout::left_to_right(egui::Align::Center),
            |ui| {
                ui.set_min_width(150.0);
                ui.label(label);
            },
        );
        // What does not fit goes on below: a row never widens the window.
        let w = ui.available_width();
        ui.allocate_ui_with_layout(egui::vec2(w, 20.0), egui::Layout::left_to_right(egui::Align::Center).with_main_wrap(true), |ui| {
            ui.set_max_width(w);
            add(ui);
        });
    });
    crate::ui::tips::over(ui, r.response.rect, r.response.id.with("tip"), tip);
}

/// A value to read, with its tooltip like [`row`].
fn info(ui: &mut egui::Ui, key: &str, value: impl Into<String>) {
    info_text(ui, crate::i18n::tr(key), crate::ui::tips::of(key), value);
}

fn info_text(ui: &mut egui::Ui, label: &str, tip: &str, value: impl Into<String>) {
    row_text(ui, label, tip, |ui| {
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
    let title = t!("op_window.title", name = dlg.draft.name);
    egui::Window::new(title)
        .id(egui::Id::new("op_window"))
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .movable(true)
        .default_pos(ctx.screen_rect().center() - egui::vec2(WIN_W * 0.5, win_h() * 0.5))
        .show(ctx, |ui| {
            ui.set_width(WIN_W);
            ui.set_max_width(WIN_W);
            ui.set_height(win_h());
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
                            .hint_text(t!("op_window.search_hint"))
                            .desired_width(220.0),
                    )
                    .tip(t!("op_window.search_tip"));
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
                                        egui::RichText::new(crate::i18n::tr(group))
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
                                        egui::RichText::new(t!("op_window.no_matches"))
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
                                // Another step-over entered on any page.
                                if let Some(t) = dlg.draft.tool_id.and_then(|t| state.cam.tools.get(&t)) {
                                    crate::cam::surface_level::drop_if_changed(&mut dlg.draft, t, state.cam.library_material);
                                }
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
                        egui::Button::new(t!("op_window.tool_defaults")),
                    )
                    .on_hover_text(
                        t!("op_window.tool_defaults_hint"),
                    )
                    .clicked()
                {
                    action_tool_defaults = true;
                }
                if dirty_now {
                    ui.label(egui::RichText::new(t!("op_window.modified")).small().color(t.warning));
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let ok =
                        egui::Button::new(egui::RichText::new(t!("common.ok")).strong().color(Color32::WHITE))
                            .fill(t.accent)
                            .min_size(egui::vec2(72.0, 26.0));
                    if ui.add(ok).clicked() {
                        action_ok = true;
                    }
                    if ui
                        .add_enabled(
                            dirty_now,
                            egui::Button::new(t!("op_window.apply")).min_size(egui::vec2(80.0, 26.0)),
                        )
                        .tip(t!("op_window.apply_tip"))
                        .clicked()
                    {
                        action_apply = true;
                    }
                    if ui
                        .add(egui::Button::new(t!("common.cancel")).min_size(egui::vec2(80.0, 26.0)))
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
            .unit(suffix)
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
    let drill = tool.as_ref().is_some_and(|t| t.kind.is_axial());
    let mut input = None;
    card(ui, IconKind::Path, t!("op_window.cutting.feed_speed"), |ui| {
        if let Some(d) = data {
            row(ui, "op_window.cutting.vc", |ui| {
                input = entry(ui, d.vc, 1.0, 0.1..=5000.0, 1, " m/min").map(CutInput::Vc);
            });
        }
        row(ui, "op_window.cutting.spindle_s", |ui| {
            if let Some(v) = entry(ui, op.spindle_rpm, 50.0, 1.0..=100000.0, 0, " 1/min") {
                input = Some(CutInput::Rpm(v));
            }
        });
        if let Some(d) = data {
            let label = if drill { "op_window.cutting.feed_rev" } else { "op_window.cutting.feed_tooth" };
            row(ui, label, |ui| {
                if let Some(v) = entry(ui, d.fz, 0.001, 0.0001..=10.0, 4, " mm") {
                    input = Some(CutInput::Fz(v));
                }
            });
        }
        row(ui, "op_window.cutting.feed_f", |ui| {
            if let Some(v) = entry(ui, op.feed_rate, 10.0, 1.0..=100000.0, 1, " mm/min") {
                input = Some(CutInput::Vf(v));
            }
        });
        match &tool {
            Some(t) if !drill => info(ui, "op_window.cutting.flutes_dia", crate::i18n::units::shown(format!("{} / {:.2} mm", t.flutes, t.diameter))),
            Some(t) => info_text(ui, "Ø", t!("op_window.tool.diameter_tip"), crate::i18n::units::shown(format!("{:.2} mm", t.nominal_diameter()))),
            None => {
                ui.label(egui::RichText::new(t!("op_window.cutting.no_tool")).small().weak());
            }
        }
        ui.label(
            egui::RichText::new(t!("op_window.cutting.enter_hint"))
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
    card(ui, IconKind::Tess, t!("op_window.cutting.stepdown"), |ui| {
        row(ui, "op_window.cutting.stepdown_axial", |ui| {
            if let Some(v) = entry(ui, op.stepdown, 0.05, 0.01..=100.0, 3, " mm") {
                op.stepdown = v;
            }
        });
        if !drill {
            row(ui, "op_window.cutting.stepover_side", |ui| {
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
            if !t.kind.is_axial()
                && crate::ui::chrome::icon_button(ui, "calc", t!("op_window.cutting.calc"))
                    .on_hover_text(
                        t!("op_window.cutting.calc_hint"),
                    )
                    .clicked()
            {
                apply_formula_cut(op, t, &machine, material);
            }
        }
        ui.label(
            egui::RichText::new(t!("op_window.cutting.stepdown_never"))
                .small()
                .weak(),
        );
    });
    }
    if let Some((t, d)) = tool.as_ref().and_then(|t| cut_data(op, t).map(|d| (t, d))) {
        if let (Some(q), Some(hex)) = (d.q, d.hex) {
            let report = state.cam.engagement_reports.get(&op_id).cloned();
            let material = state.cam.library_material;
            card(ui, IconKind::Scan, t!("op_window.cutting.computed"), |ui| {
                if let Some((ae, why)) = formula_ae(op, t.diameter) {
                    info(ui, "op_window.cutting.computed_with", crate::i18n::units::shown(format!("ae {ae:.2} mm · {why}")));
                }
                info(ui, "op_window.cutting.mrr", format!("{q:.2} cm³/min"));
                info(ui, "op_window.cutting.max_chip", crate::i18n::units::shown(format!("{hex:.4} mm")));
                // Measured along the planned path: the largest engagement.
                if let (Some(rep), Some(k)) =
                    (report, crate::cam::cutting_data::Kienzle::of(material, t.tool_material))
                {
                    let ae = rep.max_ae.min(t.diameter);
                    let pc = crate::cam::cutting_data::net_power_kw(op.stepdown, ae, op.feed_rate, d.fz, t.diameter, &k);
                    info(ui, "op_window.cutting.path_measured_max",
                        crate::i18n::units::shown(format!("ae {ae:.2} mm · Q {:.2} cm³/min · Pc {pc:.2} kW", op.stepdown * ae * op.feed_rate / 1000.0)),
                    );
                }
            });
        }
    }
    // Measured along the generated path (stepover the path really takes).
    if let (Some(rep), Some(t)) = (state.cam.engagement_reports.get(&op_id).cloned(), &tool) {
        use crate::cam::engagement_angle::{angle_deg, hex_at};
        let fz = cut_data(op, t).map(|d| d.fz);
        card(ui, IconKind::Path, t!("op_window.cutting.engagement"), |ui| {
            info(ui, "op_window.cutting.planned",
                if rep.planned_ae > 1e-6 {
                    crate::i18n::units::shown(format!("ae {:.2} mm · φ {:.0}°", rep.planned_ae, angle_deg(rep.planned_ae, rep.tool_d)))
                } else {
                    t!("op_window.cutting.no_stepover").to_string()
                },
            );
            info(ui, "op_window.cutting.measured_median",
                crate::i18n::units::shown(format!("ae {:.2} mm · φ {:.0}°", rep.median_ae, angle_deg(rep.median_ae, rep.tool_d))),
            );
            info(ui, "op_window.cutting.measured_max",
                crate::i18n::units::shown(format!(
                    "ae {:.2} mm · φ {:.0}° · ap {:.2} mm",
                    rep.max_ae,
                    angle_deg(rep.max_ae, rep.tool_d),
                    rep.max_ap
                )),
            );
            if let Some(fz) = fz {
                info(ui, "op_window.cutting.hex_there", crate::i18n::units::shown(format!("{:.4} mm", hex_at(fz, rep.max_ae, rep.tool_d))));
            }
            ui.label(
                egui::RichText::new({
                    let cell = format!("{:.2}", rep.cell_mm);
                    if rep.approximate {
                        t!("op_window.cutting.engagement_note_rough", cell = cell)
                    } else {
                        t!("op_window.cutting.engagement_note", cell = cell)
                    }
                })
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
        ui.label(egui::RichText::new(t!("op_window.cutting.material_of_stock", material = m.label())).small().weak());
        for h in m.hints() {
            ui.colored_label(warn, egui::RichText::new(h).small());
        }
    }
    if let Some(t) = &tool {
        let warn = crate::ui::theme::tokens().warning;
        if t.work_fit == crate::cam::tool::WorkFit::Other {
            ui.colored_label(warn, t!("op_window.cutting.tool_other_material", tool = t.name, material = state.cam.library_material.label()));
        }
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
        ui.label(egui::RichText::new(t!("op_window.cutting.no_rpm")).small().weak());
        return;
    };
    let hex = hex_of(now.fz, d, op.stepover.min(d));
    let mut input = None;
    card(ui, IconKind::Path, t!("op_window.cutting.values"), |ui| {
        let mut put = |i: Option<FaceInput>| {
            if i.is_some() {
                input = i;
            }
        };
        row(ui, "op_window.cutting.vc", |ui| {
            put(entry(ui, now.vc, 1.0, 0.1..=5000.0, 1, " m/min").map(FaceInput::Vc));
            ui.label(egui::RichText::new("ⓘ").weak()).on_hover_text("vc = π·Dc·n / 1000");
        });
        row(ui, "op_window.cutting.spindle_n", |ui| {
            put(entry(ui, op.spindle_rpm, 50.0, 1.0..=100000.0, 0, " 1/min").map(FaceInput::Rpm));
        });
        row(ui, "op_window.cutting.feed_tooth", |ui| {
            put(entry(ui, now.fz, 0.001, 0.0001..=10.0, 4, " mm").map(FaceInput::Fz));
            ui.label(egui::RichText::new("ⓘ").weak()).on_hover_text("vf = n·zc·fz");
        });
        row(ui, "op_window.cutting.max_chip", |ui| {
            put(entry(ui, hex, 0.001, 0.0001..=10.0, 4, " mm").map(FaceInput::Hex));
            ui.label(egui::RichText::new("ⓘ").weak()).on_hover_text(t!("op_window.cutting.hex_hint"));
        });
        row(ui, "op_window.cutting.feed_vf", |ui| {
            put(entry(ui, op.feed_rate, 10.0, 1.0..=100000.0, 1, " mm/min").map(FaceInput::Vf));
        });
        row(ui, "op_window.cutting.stepover_ae", |ui| {
            put(entry(ui, op.stepover, 0.05, 0.01..=d, 2, " mm").map(FaceInput::Ae));
            let pct = op.stepover / d * 100.0;
            put(entry(ui, pct, 1.0, 0.1..=100.0, 1, " % Dc").map(|p| FaceInput::Ae(p / 100.0 * d)));
            ui.label(egui::RichText::new("ⓘ").weak()).on_hover_text(
            t!("op_window.cutting.face_ae_hint"),
        );
        });
        row(ui, "op_window.cutting.stepdown_ap", |ui| {
            put(entry(ui, op.stepdown, 0.05, 0.01..=100.0, 2, " mm").map(FaceInput::Ap));
            ui.label(egui::RichText::new("ⓘ").weak()).on_hover_text(
            t!("op_window.cutting.face_ap_hint"),
        );
        });
        info(ui, "op_window.cutting.flutes_dia", crate::i18n::units::shown(format!("{} / {:.2} mm", t.flutes, d)));
        if let Some(q) = now.q {
            info(ui, "op_window.cutting.mrr", format!("{q:.2} cm³/min"));
        }
        kienzle_rows(ui, op, t, &machine, material, crate::cam::cutting_data::cut_load(op, t, &machine, material));
        if crate::ui::chrome::icon_button(ui, "calc", t!("op_window.cutting.recalc"))
            .on_hover_text(t!("op_window.cutting.recalc_face_hint"))
            .clicked()
        {
            input = Some(FaceInput::Tool);
        }
        ui.label(
            egui::RichText::new(t!("op_window.cutting.enter_hint_all"))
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
        card(ui, IconKind::Scan, t!("op_window.cutting.hints"), |ui| {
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
    card(ui, IconKind::Path, t!("op_window.cutting.values"), |ui| {
        match chamfer_vc_at_dcap(op, t) {
            Some((vc, dcap)) => {
                row(ui, "op_window.cutting.vc_at_dcap", |ui| {
                    input = entry(ui, vc, 1.0, 0.1..=5000.0, 1, " m/min").map(CutInput::Vc);
                    ui.label(egui::RichText::new("ⓘ").weak()).on_hover_text(
                        t!("op_window.cutting.vc_dcap_hint"),
                    );
                });
                info_text(ui, "D_cap", t!("op_window.cutting.dcap_tip"), t!("op_window.cutting.dcap_value", dcap = format!("{dcap:.2}"), dia = format!("{:.2}", t.diameter)));
            }
            None => info_text(ui, "D_cap", t!("op_window.cutting.dcap_tip"), t!("op_window.cutting.dcap_none").to_string()),
        }
        row(ui, "op_window.cutting.spindle_n", |ui| {
            if let Some(v) = entry(ui, op.spindle_rpm, 50.0, 1.0..=100000.0, 0, " 1/min") {
                input = Some(CutInput::Rpm(v));
            }
        });
        if let Some(d) = cut_data(op, t) {
            row(ui, "op_window.cutting.feed_tooth", |ui| {
                if let Some(v) = entry(ui, d.fz, 0.001, 0.0001..=10.0, 4, " mm") {
                    input = Some(CutInput::Fz(v));
                }
            });
        }
        row(ui, "op_window.cutting.feed_vf", |ui| {
            if let Some(v) = entry(ui, op.feed_rate, 10.0, 1.0..=100000.0, 1, " mm/min") {
                input = Some(CutInput::Vf(v));
            }
        });
        row(ui, "op_window.cutting.stepdown_per_level", |ui| {
            if let Some(v) = entry(ui, op.stepdown, 0.05, 0.01..=100.0, 2, " mm") {
                op.stepdown = v;
            }
        });
        if crate::ui::chrome::icon_button(ui, "calc", t!("op_window.cutting.recalc")).clicked() {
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
        card(ui, IconKind::Scan, t!("op_window.cutting.hints"), |ui| {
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
    card(ui, IconKind::StratContour, t!("op_window.chamfer.title"), |ui| {
        let model = geom.and_then(|g| g.model_width);
        if let Some(w) = model {
            info(ui, "op_window.chamfer.width_model", crate::i18n::units::shown(format!("{w:.2} mm")));
            if let Some(a) = geom.and_then(|g| g.model_half_angle_deg) {
                info(ui, "op_window.chamfer.angle_model", t!("op_window.chamfer.angle_value", a = format!("{a:.1}")));
            }
        } else {
            row(ui, "op_window.chamfer.width", |ui| {
                ui.add(egui::DragValue::new(&mut op.chamfer.width).speed(0.05).range(0.05..=20.0).max_decimals(2).unit(" mm"))
                    .on_hover_text(t!("op_window.chamfer.width_hint"));
            });
        }
        row(ui, "op_window.chamfer.tip_offset", |ui| {
            ui.add(egui::DragValue::new(&mut op.chamfer.tip_offset).speed(0.05).range(0.0..=10.0).max_decimals(2).unit(" mm"))
                .on_hover_text(t!("op_window.chamfer.tip_offset_hint"));
        });
        if let Some(g) = geom {
            info(ui, "op_window.chamfer.side", if g.part_inside { t!("op_window.chamfer.side_outer") } else { t!("op_window.chamfer.side_opening") });
        }
        match tool.as_ref().map(|t| crate::cam::chamfer::chamfer_cut(t, &op.chamfer, geom.as_ref())) {
            Some(Ok(c)) => {
                info(ui, "op_window.chamfer.height", crate::i18n::units::shown(format!("{:.2} mm (α {:.1}°)", c.height, c.half_angle_deg)));
                info(ui, "op_window.chamfer.tip_depth", t!("op_window.chamfer.below_edge", d = format!("{:.2}", c.depth)));
                info(ui, "op_window.chamfer.axis", t!("op_window.chamfer.beside_edge", d = format!("{:.2}", c.offset)));
                info_text(ui, "D_cap", t!("op_window.cutting.dcap_tip"), crate::i18n::units::shown(format!("{:.2} mm", c.dcap)));
            }
            Some(Err(e)) => {
                ui.colored_label(ui.visuals().warn_fg_color, egui::RichText::new(e).small());
            }
            None => {
                ui.label(egui::RichText::new(t!("op_window.chamfer.no_tool")).small().weak());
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
    card(ui, IconKind::StratDrill, t!("op_window.thread.title"), |ui| {
        let t = &mut op.thread;
        row(ui, "op_window.kind", |ui| {
            ui.selectable_value(&mut t.internal, true, t!("op_window.thread.internal"));
            ui.selectable_value(&mut t.internal, false, t!("op_window.thread.external"));
        });
        row(ui, "op_window.thread.series", |ui| {
            for se in thread::ThreadSeries::ALL {
                if ui.selectable_label(t.series == se, se.label()).clicked() && t.series != se {
                    t.series = se;
                    // Another series: D and P from the hole / boss again.
                    (t.nominal_d, t.pitch) = (0.0, 0.0);
                }
            }
        });
        row(ui, "op_window.size", |ui| {
            let table = thread::series_table(t.series);
            let current = table
                .iter()
                .find(|(_, d, p)| (d - t.nominal_d).abs() < 1e-3 && (t.pitch == 0.0 || (p - t.pitch).abs() < 1e-4))
                .map_or_else(|| if t.nominal_d > 0.0 { t!("op_window.thread.custom").to_string() } else { t!("op_window.thread.from_hole").to_string() }, |r| r.0.clone());
            egui::ComboBox::from_id_salt("thread_size").selected_text(current).show_ui(ui, |ui| {
                if ui.selectable_label(t.nominal_d == 0.0, t!("op_window.thread.from_hole_boss")).clicked() {
                    (t.nominal_d, t.pitch) = (0.0, 0.0);
                }
                for (name, d, p) in &table {
                    if ui.selectable_label((d - t.nominal_d).abs() < 1e-3 && (p - t.pitch).abs() < 1e-4, name).clicked() {
                        (t.nominal_d, t.pitch) = (*d, *p);
                    }
                }
            });
        });
        row(ui, "op_window.thread.nominal", |ui| {
            ui.add(egui::DragValue::new(&mut t.nominal_d).speed(0.1).range(0.0..=200.0).max_decimals(2).unit(" mm"))
                .on_hover_text(t!("op_window.thread.nominal_hint"));
        });
        row(ui, "op_window.thread.pitch", |ui| {
            ui.add(egui::DragValue::new(&mut t.pitch).speed(0.01).range(0.0..=10.0).max_decimals(4).unit(" mm"))
                .on_hover_text(t!("op_window.thread.pitch_hint"));
        });
        row(ui, "op_window.thread.hand", |ui| {
            ui.selectable_value(&mut t.right_hand, true, t!("op_window.thread.right"));
            ui.selectable_value(&mut t.right_hand, false, t!("op_window.thread.left"));
            ui.label(t!("op_window.thread.starts"));
            ui.add(egui::DragValue::new(&mut t.starts).range(1..=8));
        });
        row(ui, "op_window.thread.length", |ui| {
            ui.add(egui::DragValue::new(&mut t.length).speed(0.1).range(0.0..=500.0).max_decimals(2).unit(" mm"))
                .on_hover_text(t!("op_window.thread.length_hint"));
        });
        row(ui, "op_window.thread.radial_passes", |ui| {
            ui.add(egui::DragValue::new(&mut t.passes).range(1..=10))
                .on_hover_text(t!("op_window.thread.passes_hint"));
            ui.checkbox(&mut t.spring_pass, t!("op_window.thread.spring_pass"));
        });
        let Some(f) = feature.as_ref() else { return };
        let site = thread::site_of(f.kind, f.dimensions.primary, op.depth.max(f.dimensions.depth), f.hole_kind);
        match op.thread.resolve(&site) {
            Ok(r) => {
                info(ui, "op_window.thread.title", format!("{} {}", r.designation(), if r.right_hand { t!("op_window.thread.right") } else { t!("op_window.thread.left") }));
                match r.series {
                    thread::ThreadSeries::Metric => {}
                    thread::ThreadSeries::Npt => {
                        if let Some(g) = thread::npt_geometry(r.nominal) {
                            let (lo, hi) = thread::npt_core_range(&g);
                            info_text(ui, "NPT (ASME B1.20.1)", t!("op_window.thread.npt_tip"), t!("op_window.thread.npt_value", tpi = format!("{:.1}", 25.4 / r.pitch), h = format!("{:.3}", r.depth)));
                            info_text(ui, "E0 / E1 · L1 / L2", t!("op_window.thread.npt_sizes_tip"), crate::i18n::units::shown(format!("Ø{:.3} / Ø{:.3} mm · {:.2} / {:.2} mm", g.e0, g.e1, g.l1, g.l2)));
                            info(ui, "op_window.thread.straight_core", t!("op_window.thread.straight_core_value", lo = format!("{lo:.2}"), hi = format!("{hi:.2}")));
                        }
                        if let Some(f) = feature.as_ref() {
                            let site = thread::site_of(f.kind, f.dimensions.primary, op.depth.max(f.dimensions.depth), f.hole_kind);
                            if let Some(n) = thread::npt_crest_note(&r, &site) {
                                ui.colored_label(ui.visuals().warn_fg_color, egui::RichText::new(n).small());
                            }
                        }
                    }
                    _ => info(ui, "op_window.thread.tpi", t!("op_window.thread.tpi_value", tpi = format!("{:.1}", 25.4 / r.pitch), p = format!("{:.4}", r.pitch), core = format!("{:.3}", r.d - r.pitch))),
                }
                info(ui, if r.internal { "op_window.thread.depth_internal" } else { "op_window.thread.depth_external" },
                    crate::i18n::units::shown(format!("{:.3} mm", r.depth)),
                );
                match tool.as_ref() {
                    Some(tl) if tl.kind == crate::cam::tool::ToolKind::ThreadMill => {
                        match thread::ride(&r, &site, &thread::tool_of(tl), 5.0) {
                            Ok(_) => {
                                let radii = thread::pass_radii(&r, &site, 0.5 * tl.diameter);
                                info(ui, "op_window.thread.center_path", { let r = format!("{:.3}", radii.last().copied().unwrap_or(0.0)); t!("op_window.thread.center_path_value", r = r) });
                            }
                            Err(e) => {
                                ui.colored_label(ui.visuals().warn_fg_color, egui::RichText::new(e).small());
                            }
                        }
                    }
                    _ => {
                        ui.label(egui::RichText::new(t!("op_window.thread.choose_mill")).small().weak());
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
    card(ui, IconKind::StratPocket, t!("op_window.pocket.title"), |ui| {
        let f = &mut op.finish;
        row(ui, "op_window.pocket.wall_passes", |ui| {
            ui.add(egui::DragValue::new(&mut f.wall_passes).range(0..=20).suffix(t!("op_window.passes_suffix")));
        });
        row(ui, "op_window.pocket.wall_ae", |ui| {
            ui.add(egui::DragValue::new(&mut f.wall_step).speed(0.01).range(0.01..=5.0).max_decimals(2).unit(" mm"))
                .on_hover_text(t!("op_window.pocket.wall_ae_hint"));
            if d > 1e-6 && crate::ui::chrome::icon_button(ui, "calc", "5 % Dc").clicked() {
                f.wall_step = crate::cam::cutting_data::pocket_finish_defaults(d).wall_step;
            }
        });
        if !wall_only {
            row(ui, "op_window.pocket.floor_passes", |ui| {
                ui.add(egui::DragValue::new(&mut f.floor_passes).range(0..=10).suffix(t!("op_window.passes_suffix")));
            });
            row(ui, "op_window.pocket.floor_ap", |ui| {
                ui.add(egui::DragValue::new(&mut f.floor_step).speed(0.01).range(0.05..=5.0).max_decimals(2).unit(" mm"))
                    .on_hover_text(t!("op_window.floor_ap_hint"));
            });
        }
        let note = match op.rough_finish {
            RoughFinish::Finish => t!("op_window.pocket.note_finish", n = f.wall_passes, step = format!("{:.2}", f.wall_step)),
            RoughFinish::Rough => {
                let (wall, floor) = (format!("{:.2}", f.wall_total()), format!("{:.2}", f.floor_total()));
                t!("op_window.pocket.note_rough", wall = wall, floor = floor, n = f.floor_passes)
            },
            RoughFinish::Single => {
                let (wall, floor) = (format!("{:.2}", f.wall_total()), format!("{:.2}", f.floor_total()));
                t!("op_window.pocket.note_single", wall = wall, floor = floor)
            },
        };
        ui.label(egui::RichText::new(note).small().weak());
        if d > 1e-6 && f.wall_passes > 0 && op.spindle_rpm > 1e-6 {
            let z = tool.map(|t| t.flutes.max(1) as f64).unwrap_or(1.0);
            let fz = op.feed_rate / (op.spindle_rpm * z);
            info(ui, "op_window.pocket.hex_wall", crate::i18n::units::shown(format!("{:.4} mm", crate::cam::cutting_data::hex_of(fz, d, f.wall_step))));
        }
        let warn = crate::ui::theme::tokens().warning;
        for w in crate::cam::cutting_data::pocket_finish_warnings(f, d) {
            ui.colored_label(warn, w);
        }
        if !wall_only && f.floor_passes > 0 && f.floor_step > op.stepdown + 1e-9 {
            ui.colored_label(
                warn,
                t!("op_window.pocket.floor_ap_warn", ap = format!("{:.2}", f.floor_step), stepdown = format!("{:.2}", op.stepdown)),
            );
        }
    });
}

/// Nutfräsen „Schlichtgänge an den Wänden“: wall passes (count, ae) of a
/// cutter narrower than the slot; the roughing rings leave their total.
fn slot_finish_card(
    ui: &mut egui::Ui,
    op: &mut crate::cam::operations::CamOperation,
    tool: Option<&crate::cam::tool::CuttingToolSpec>,
    slot_width: Option<f64>,
) {
    let d = tool.map(|t| t.diameter).unwrap_or(0.0);
    card(ui, IconKind::StratSlot, t!("op_window.slot.title"), |ui| {
        let f = &mut op.finish;
        f.floor_passes = 0;
        row(ui, "op_window.pocket.wall_passes", |ui| {
            ui.add(egui::DragValue::new(&mut f.wall_passes).range(0..=20).suffix(t!("op_window.passes_suffix")));
        });
        row(ui, "op_window.pocket.wall_ae", |ui| {
            ui.add(egui::DragValue::new(&mut f.wall_step).speed(0.01).range(0.01..=5.0).max_decimals(2).unit(" mm"))
                .on_hover_text(t!("op_window.pocket.wall_ae_hint"));
            if d > 1e-6 && crate::ui::chrome::icon_button(ui, "calc", "5 % Dc").clicked() {
                f.wall_step = crate::cam::cutting_data::pocket_finish_defaults(d).wall_step;
            }
        });
        let full = matches!(slot_width, Some(w) if d > w * crate::cam::validation::tool_validation::NEARLY_WIDE_SHARE);
        let note: String = if full {
            t!("op_window.slot.full_width").into()
        } else if f.wall_passes > 0 && f.wall_step > 1e-6 {
            t!("op_window.slot.note", wall = format!("{:.2}", f.wall_total()), n = f.wall_passes)
        } else {
            t!("op_window.slot.note_none").into()
        };
        ui.label(egui::RichText::new(note).small().weak());
        if !full && d > 1e-6 && f.wall_passes > 0 && op.spindle_rpm > 1e-6 {
            let z = tool.map(|t| t.flutes.max(1) as f64).unwrap_or(1.0);
            let fz = op.feed_rate / (op.spindle_rpm * z);
            info(ui, "op_window.pocket.hex_wall", crate::i18n::units::shown(format!("{:.4} mm", crate::cam::cutting_data::hex_of(fz, d, f.wall_step))));
        }
    });
}

/// Stock-Räumen „Durchgänge“: optional finishing passes at the end, on the
/// floor and, with a wall or an island at the face, along it.
fn clearing_finish_card(ui: &mut egui::Ui, op: &mut crate::cam::operations::CamOperation, walls: bool) {
    use crate::cam::operations::FinishPasses;
    card(ui, IconKind::StratFace, t!("op_window.passes.finish_last"), |ui| {
        let f = &mut op.finish;
        let mut on = f.floor_passes > 0 || f.wall_passes > 0;
        if ui
            .checkbox(&mut on, t!("op_window.passes.clearing_finish"))
            .on_hover_text(t!("op_window.passes.clearing_finish_hint"))
            .changed()
        {
            let was = *f;
            *f = if on { FinishPasses::island_default() } else { FinishPasses { floor_passes: 0, wall_passes: 0, ..was } };
            if on {
                f.floor_step = f.floor_step.min(op.stepdown.max(0.05));
            }
        }
        if !walls {
            f.wall_passes = 0;
        }
        // Said with the passes off too: the wall is not finished then.
        if walls && f.wall_passes == 0 {
            let margin = crate::i18n::units::length(crate::cam::toolpath_gen::keepout::KEEP_MARGIN_MM, 2);
            ui.label(egui::RichText::new(t!("op_window.passes.clearing_margin_note", margin = margin)).small().weak());
        }
        if !on {
            return;
        }
        let pair = |ui: &mut egui::Ui, label: &str, n: &mut u32, mm: &mut f64, tip: &str| {
            row_text(ui, label, tip, |ui| {
                ui.add(egui::DragValue::new(n).range(0..=10).suffix(t!("op_window.passes_suffix"))).on_hover_text(tip);
                ui.label(t!("op_window.passes.each"));
                ui.add(egui::DragValue::new(mm).speed(0.01).range(0.05..=5.0).max_decimals(2).unit(" mm"))
                    .on_hover_text(t!("op_window.passes.per_pass_hint"));
            });
        };
        pair(ui, t!("op_window.passes.floor"), &mut f.floor_passes, &mut f.floor_step, t!("op_window.passes.floor_hint"));
        if walls {
            pair(ui, t!("op_window.passes.wall"), &mut f.wall_passes, &mut f.wall_step, t!("op_window.passes.wall_hint"));
            *f = f.with_wall_minimum();
            let min = format!("{:.1}", FinishPasses::ISLAND_MIN_MM);
            if f.wall_passes > 0 {
                ui.label(egui::RichText::new(t!("op_window.passes.clearing_wall_note", min = min)).small().weak());
            }
        }
        info(ui, "op_window.passes.allowance_clear",
            t!("op_window.passes.allowance_value", floor = format!("{:.2}", f.floor_total()), wall = format!("{:.2}", f.wall_total())),
        );
    });
}

/// Planfräsen „Durchgänge“: optional finishing stepdowns at the end (the
/// last layers before the plane).
fn face_finish_card(ui: &mut egui::Ui, op: &mut crate::cam::operations::CamOperation) {
    card(ui, IconKind::StratFace, t!("op_window.face.finish_passes"), |ui| {
        let f = &mut op.finish;
        let mut on = f.floor_passes > 0;
        if ui
            .checkbox(&mut on, t!("op_window.face.finish_passes"))
            .on_hover_text(t!("op_window.face.finish_hint"))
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
            row(ui, "op_window.count", |ui| {
                ui.add(egui::DragValue::new(&mut f.floor_passes).range(1..=10).suffix(t!("op_window.passes_suffix")));
            });
            row(ui, "op_window.face.stepdown_per_pass", |ui| {
                ui.add(egui::DragValue::new(&mut f.floor_step).speed(0.01).range(0.05..=5.0).max_decimals(2).unit(" mm"))
                    .on_hover_text(t!("op_window.floor_ap_hint"));
            });
        }
        f.wall_passes = 0;
        ui.label(
            egui::RichText::new(
                t!("op_window.face.finish_note"),
            )
            .small()
            .weak(),
        );
    });
}

/// Strategies the operation can switch to: those its feature can be planned
/// with (as the tiles plan them), the stored one first if it is not among
/// them. The roughing of the whole part keeps its strategy.
fn strategy_choices(
    state: &AppState,
    op: &crate::cam::operations::CamOperation,
    stored: crate::cam::OperationKind,
) -> Vec<crate::cam::OperationKind> {
    use crate::cam::planning::automatic_planner as ap;
    let feature = state.cam_engine.feature(op.feature_id);
    let mut kinds = match feature {
        Some(f) if !op.roughs_whole_part() => {
            let mut kinds = ap::switchable_kinds(f.kind);
            let contour = crate::cam::OperationKind::ContourMilling;
            if !kinds.contains(&contour) && ap::scoped_base_kind_of(f, contour).is_ok() {
                kinds.push(contour);
            }
            kinds
        }
        _ => Vec::new(),
    };
    if !kinds.contains(&stored) {
        kinds.insert(0, stored);
    }
    kinds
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
            card(ui, chrome::strategy_icon(op.kind), t!("op_window.overview.strategy"), |ui| {
                let mut kind = op.kind;
                let stored = state.cam_engine.operation(op_id).map(|o| o.kind).unwrap_or(op.kind);
                let choices = strategy_choices(state, op, stored);
                egui::ComboBox::from_id_salt("ow_kind")
                    .selected_text(kind.label())
                    .width(220.0)
                    .show_ui(ui, |ui| {
                        for k in choices {
                            ui.selectable_value(&mut kind, k, k.label());
                        }
                    }).response.tip(t!("op_window.overview.kind_tip"));
                crate::app::op_dialog::set_draft_kind(op, kind);
                if op.kind != stored {
                    let keeps = crate::cam::planning::automatic_planner::switch_keeps(stored, op.kind);
                    let note = if keeps {
                        t!("op_window.overview.switch_adds", old = stored.label(), new = op.kind.label())
                    } else {
                        t!("op_window.overview.switch_replans", new = op.kind.label())
                    };
                    ui.label(egui::RichText::new(note).small().color(ui.visuals().warn_fg_color));
                }
                row(ui, "op_window.overview.name", |ui| {
                    ui.add(egui::TextEdit::singleline(&mut op.name).desired_width(280.0));
                });
                ui.checkbox(&mut op.enabled, t!("op_window.overview.enabled")).tip(t!("op_window.overview.enabled_tip"));
                if op.kind == crate::cam::OperationKind::ThreeDRoughing {
                    rough_region_rows(ui, state, op);
                }
                if op.kind == crate::cam::OperationKind::StepMilling {
                    steps_rows(ui, op);
                }
                if op.kind == crate::cam::OperationKind::FaceMilling {
                    use crate::cam::operations::{FacePattern, FaceRegion};
                    row(ui, "op_window.region", |ui| {
                        for r in FaceRegion::ALL {
                            ui.selectable_value(&mut op.face_region, r, r.label());
                        }
                    });
                    ui.label(
                        egui::RichText::new(match op.face_region {
                            FaceRegion::Stock => {
                                t!("op_window.overview.stock_region")
                            }
                            FaceRegion::PartHull => {
                                t!("op_window.overview.hull_region")
                            }
                        })
                        .small()
                        .weak(),
                    );
                    let before = op.face_pattern;
                    row(ui, "op_window.overview.pattern", |ui| {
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
                                t!("op_window.overview.trochoidal_note"),
                            )
                            .small()
                            .weak(),
                        );
                    }
                    if op.face_pattern == FacePattern::Spiral {
                        ui.label(
                            egui::RichText::new(
                                t!("op_window.overview.spiral_note"),
                            )
                            .small()
                            .weak(),
                        );
                    }
                }
            });
            match op.kind {
                crate::cam::OperationKind::Chamfering => chamfer_card(ui, state, op),
                crate::cam::OperationKind::ThreadMilling => thread_card(ui, state, op),
                _ => {}
            }
            card(ui, IconKind::Feature, t!("op_window.overview.feature"), |ui| {
                let feat = state.cam_engine.feature(op.feature_id);
                info(ui, "op_window.overview.feature",
                    feat.map(|f| f.name.clone()).unwrap_or_else(|| "—".into()),
                );
                if let Some(f) = feat {
                    info(ui, "op_window.kind", f.kind.label());
                    info(ui, "op_window.overview.dimensions",
                        crate::i18n::units::shown(format!(
                            "{:.1} × {:.1} × {:.1} mm",
                            f.dimensions.primary, f.dimensions.secondary, f.dimensions.depth
                        )),
                    );
                    if let Some(tilt) = f.tilt_to_axis_deg {
                        info(ui, "op_window.overview.tilt", format!("{tilt:.1}°"));
                    }
                }
                info(ui, "op_window.region",
                    if op.kind == crate::cam::OperationKind::ThreeDRoughing {
                        match feat {
                            Some(f) if op.rough_region.is_feature_only(f.kind) => crate::cam::operations::RoughRegion::Feature,
                            _ => op.rough_region,
                        }
                        .label()
                    } else if op.feature_bound_region {
                        t!("op_window.overview.bounded")
                    } else {
                        t!("op_window.overview.contour")
                    },
                );
            });
            card(ui, IconKind::Stock, t!("op_window.stock"), |ui| {
                let m = state.cam.library_material;
                info(ui, "op_window.overview.material", m.label().to_string());
                info(ui, "op_window.overview.group", m.group().label().to_string());
                info_text(ui, "kc1 / mc", t!("op_window.overview.kc_tip"),
                    m.data().kc.map_or_else(
                        || t!("op_window.overview.no_kc").to_string(),
                        |(k, mc, code)| format!("{k:.0} N/mm² / {mc:.2} ({code})"),
                    ),
                );
                if state.cam.stock.is_none() {
                    ui.label(egui::RichText::new(t!("op_window.overview.no_stock")).small().weak());
                }
            });
            card(ui, IconKind::Scan, t!("op_window.overview.state"), |ui| {
                if let Some(cur) = state.cam_engine.operation(op_id) {
                    let st = crate::app::op_status::op_status(&state.cam, cur);
                    ui.horizontal_wrapped(|ui| {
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
                    info(ui, "op_window.overview.feasibility", cur.feasibility.label());
                }
            });
        }
        OpPage::Werkzeug => {
            card(ui, IconKind::Tool, t!("op_window.tool.title"), |ui| {
                let mut tools: Vec<_> = state
                    .cam
                    .tools
                    .values()
                    .map(|t| (t.id, t.pocket, t.name.clone(), t.nominal_diameter(), t.kind))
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
                        .unwrap_or_else(|| t!("op_window.tool.none").into())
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
                        let font = egui::FontId::proportional(crate::ui::theme::metrics::FONT_CAPTION);
                        let button = ui.painter().layout_no_wrap(t!("op_window.tool.open_table").to_string(), font, Color32::WHITE).size().x + 14.0;
                        let combo_w = (ui.available_width() - button.max(56.0) - 2.0 * ui.spacing().item_spacing.x).clamp(120.0, 360.0);
                        egui::ComboBox::from_id_salt("ow_tool")
                            .selected_text(label(op.tool_id))
                            .width(combo_w)
                            .truncate()
                            .height(320.0)
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut op.tool_id, None, t!("op_window.tool.none"));
                                for x in &tools {
                                    ui.selectable_value(&mut op.tool_id, Some(x.0), label(Some(x.0)));
                                }
                            }).response.tip(t!("op_window.tool.pick_tip"));
                        if crate::ui::chrome::icon_button(ui, "tool", t!("op_window.tool.open_table")).clicked() {
                            crate::ui::tool_table::open_for_op(state, op.tool_id);
                        }
                    },
                );
                // Another tool: all cutting values anew (draft only).
                if op.tool_id != tool_before {
                    if let Some(t) = op.tool_id.and_then(|t| state.cam.tools.get(&t)) {
                        crate::cam::cutting_data::change_tool(
                            op,
                            t,
                            &state.cam.tool_library.machine,
                            state.cam.library_material,
                        );
                        // Plasma keeps the values of its cut chart.
                        if op.kind != crate::cam::OperationKind::PlasmaCutting {
                            state.status = t!("op_window.tool.values_taken", tool = t.name);
                        }
                        // „Wand schlichten“: the passes for this tool.
                        if let Some(n) = state.match_wall_passes(op) {
                            state.status = format!("{} · {}", state.status, t!("op_window.tool.wall_passes", n = n));
                        }
                    }
                }
            });
            if let Some(tool) = op.tool_id.and_then(|t| state.cam.tools.get(&t)) {
                card(ui, IconKind::Tool, t!("op_window.tool.data"), |ui| {
                    info(ui, "op_window.tool.type", format!("{:?}", tool.kind));
                    info(ui, "op_window.tool.diameter", crate::i18n::units::shown(format!("{:.2} mm", tool.nominal_diameter())));
                    info(ui, "op_window.tool.corner_radius", crate::i18n::units::shown(format!("{:.2} mm", tool.corner_radius)));
                    info(ui, "op_window.tool.flute_length",
                        crate::i18n::units::shown(format!("{:.1} mm", tool.flute_length)),
                    );
                    info(ui, "op_window.tool.usable_depth",
                        crate::i18n::units::shown(format!("{:.1} mm", tool.usable_depth())),
                    );
                    info(ui, "op_window.tool.overall_length", crate::i18n::units::shown(format!("{:.1} mm", tool.overall_length)));
                    info(ui, "op_window.tool.flutes", tool.flutes.to_string());
                    info(ui, "op_window.tool.plunge",
                        if tool.may_enter_axially() {
                            t!("op_window.tool.plunge_yes")
                        } else {
                            t!("op_window.tool.plunge_no")
                        },
                    );
                    ui.label(
                        egui::RichText::new(t!("op_window.tool.edit_hint"))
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
            card(ui, IconKind::View, t!("op_window.heights.title"), |ui| {
                row(ui, "op_window.heights.clearance", |ui| {
                    ui.add(
                        egui::DragValue::new(&mut op.clearance)
                            .speed(0.1)
                            .range(0.5..=200.0)
                            .unit(" mm"),
                    );
                });
                // 3D-Schruppen / Stufenfräsen find their depth themselves,
                // up to a limit.
                if matches!(op.kind, crate::cam::OperationKind::ThreeDRoughing | crate::cam::OperationKind::StepMilling) {
                    rough_depth_row(ui, op);
                } else {
                    row(ui, "op_window.heights.depth", |ui| {
                        let engraves = matches!(
                            op.kind,
                            crate::cam::OperationKind::Engraving
                                | crate::cam::OperationKind::VCarving
                                | crate::cam::OperationKind::WrappedEngraving
                                | crate::cam::OperationKind::WrappedVCarving
                        );
                        let r = ui.add(
                            egui::DragValue::new(&mut op.depth)
                                .speed(if engraves { 0.01 } else { 0.1 })
                                .max_decimals(if engraves { 2 } else { 3 })
                                .range(0.0..=500.0)
                                .unit(" mm"),
                        );
                        if engraves {
                            r.on_hover_text(t!("op_window.heights.engrave_hint"));
                        }
                    });
                    if op.kind == crate::cam::OperationKind::CenterDrilling {
                        info(ui, "op_window.heights.depth", t!("op_window.heights.center_auto"));
                    }
                }
                info(ui, "op_window.top", t!("op_window.heights.top_auto"));
            });
        }
        OpPage::Durchgaenge => {
            if op.kind == crate::cam::OperationKind::FaceMilling {
                face_finish_card(ui, op);
            }
            if op.corners {
                let d = op.tool_id.and_then(|t| state.cam.tools.get(&t)).map_or(0.0, |t| t.diameter);
                card(ui, IconKind::StratPocket, t!("op_window.corners.title"), |ui| {
                    row(ui, "op_window.corners.ae", |ui| {
                        ui.add(egui::DragValue::new(&mut op.finish.wall_step).speed(0.01).range(0.01..=5.0).max_decimals(2).unit(" mm"));
                        if d > 1e-6 && crate::ui::chrome::icon_button(ui, "calc", "5 % Dc").clicked() {
                            op.finish.wall_step = crate::cam::cutting_data::pocket_finish_defaults(d).wall_step;
                        }
                    });
                    ui.label(egui::RichText::new(t!("op_window.corners.note")).small().weak());
                });
            }
            if op.kind == crate::cam::operations::OperationKind::PocketMilling && !op.corners {
                let tool = op.tool_id.and_then(|t| state.cam.tools.get(&t)).cloned();
                pocket_finish_card(ui, op, tool.as_ref());
            }
            if op.kind == crate::cam::operations::OperationKind::SlotMilling {
                let tool = op.tool_id.and_then(|t| state.cam.tools.get(&t)).cloned();
                if tool.as_ref().is_none_or(|t| t.kind != crate::cam::tool::ToolKind::BallMill) {
                    let width = state
                        .cam_engine
                        .features
                        .iter()
                        .find(|f| f.id == op.feature_id)
                        .map(|f| f.dimensions.primary.min(f.dimensions.secondary));
                    slot_finish_card(ui, op, tool.as_ref(), width);
                }
            }
            if op.kind == crate::cam::operations::OperationKind::ThreeDFinishing && !op.pencil {
                surface_level_card(ui, state, op);
            }
            // 3D-Schlichten in rows: their direction.
            if op.kind == crate::cam::operations::OperationKind::ThreeDFinishing && !op.pencil {
                card(ui, IconKind::Strat3D, t!("op_window.rows.title"), |ui| {
                    row(ui, "op_window.rows.angle", |ui| {
                        ui.add(egui::DragValue::new(&mut op.rows.angle_deg).speed(1.0).range(0.0..=179.0).max_decimals(0).suffix("°"))
                            .on_hover_text(t!("op_window.rows.angle_hint"));
                    });
                    ui.checkbox(&mut op.rows.cross, t!("op_window.rows.cross")).on_hover_text(t!("op_window.rows.cross_hint"));
                    // The pass across them already goes up the flanks.
                    let relief = state.cam_engine.feature(op.feature_id).is_some_and(crate::cam::feature_recognition::freeform::is_relief);
                    if relief && !op.rest_finish {
                        ui.add_enabled(!op.rows.cross, egui::Checkbox::new(&mut op.rows.even, t!("op_window.rows.even")))
                            .on_hover_text(t!("op_window.rows.even_hint"))
                            .on_disabled_hover_text(t!("op_window.rows.even_cross"));
                    }
                });
            }
            // 3D-Schruppen: the allowance kept on the part (radial and axial).
            if op.kind == crate::cam::operations::OperationKind::ThreeDRoughing {
                card(ui, IconKind::Strat3D, t!("rough3d.allowance_title"), |ui| {
                    let min = crate::cam::operations::FinishPasses::ISLAND_MIN_MM;
                    row(ui, "rough3d.allowance", |ui| {
                        ui.add(
                            egui::DragValue::new(&mut op.floor_allowance)
                                .speed(0.01)
                                .range(min..=5.0)
                                .max_decimals(2)
                                .unit(" mm"),
                        )
                        .on_hover_text(t!("rough3d.allowance_hint"));
                    });
                });
            }
            let contour = op.kind == crate::cam::operations::OperationKind::ContourMilling && !op.corners;
            if op.kind == crate::cam::operations::OperationKind::StockClearing {
                let walls = state
                    .cam_engine
                    .feature(op.feature_id)
                    .is_some_and(|f| crate::cam::validation::face_clearing_has_islands(f, op.approach, &state.cam_engine.features));
                clearing_finish_card(ui, op, walls);
            }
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
                card(ui, IconKind::StratFace, t!("op_window.passes.finish_last"), |ui| {
                    let f = &mut op.finish;
                    let min_n = if islands { 1 } else { 0 };
                    let pair = |ui: &mut egui::Ui, label: &str, n: &mut u32, mm: &mut f64, tip: &str| {
                        row_text(ui, label, tip, |ui| {
                            ui.add(egui::DragValue::new(n).range(min_n..=10).suffix(t!("op_window.passes_suffix")))
                                .on_hover_text(tip);
                            ui.label(t!("op_window.passes.each"));
                            ui.add(
                                egui::DragValue::new(mm)
                                    .speed(0.01)
                                    .range(0.0..=5.0)
                                    .max_decimals(2)
                                    .unit(" mm"),
                            )
                            .on_hover_text(t!("op_window.passes.per_pass_hint"));
                        });
                    };
                    pair(
                        ui,
                        t!("op_window.passes.floor"),
                        &mut f.floor_passes,
                        &mut f.floor_step,
                        t!("op_window.passes.floor_hint"),
                    );
                    pair(
                        ui,
                        t!("op_window.passes.wall"),
                        &mut f.wall_passes,
                        &mut f.wall_step,
                        t!("op_window.passes.wall_hint"),
                    );
                    if islands {
                        *f = f.with_island_minimum();
                        ui.label(
                            egui::RichText::new({
                                let min = format!("{:.1}", crate::cam::operations::FinishPasses::ISLAND_MIN_MM);
                                t!("op_window.passes.islands_note", min = min)
                            })
                            .small()
                            .weak(),
                        );
                    }
                    if contour {
                        ui.label(
                            egui::RichText::new(
                                t!("op_window.passes.contour_note"),
                            )
                            .small()
                            .weak(),
                        );
                    }
                    let (af, aw) = (f.floor_total(), f.wall_total());
                    if af > 0.0 || aw > 0.0 {
                        let what = if contour { "op_window.passes.allowance_rough" } else { "op_window.passes.allowance_clear" };
                        info(ui, what, t!("op_window.passes.allowance_value", floor = format!("{af:.2}"), wall = format!("{aw:.2}")));
                    }
                });
            }
            if op.kind == crate::cam::operations::OperationKind::PocketMilling && !op.corners {
                // M72: dogbone reliefs (released per operation).
                card(ui, IconKind::StratPocket, t!("op_window.passes.corners"), |ui| {
                    ui.checkbox(&mut op.dogbone, t!("op_window.passes.dogbone"))
                        .on_hover_text(
                            t!("op_window.passes.dogbone_hint"),
                        );
                });
            }
            if op.kind == crate::cam::operations::OperationKind::Drilling {
                // M70: helix boring with a milling cutter.
                card(ui, IconKind::StratDrill, t!("op_window.passes.drill_method"), |ui| {
                    ui.checkbox(&mut op.helix_bore, t!("op_window.passes.helix_bore"))
                        .on_hover_text(
                            t!("op_window.passes.helix_bore_hint"),
                        );
                    ui.horizontal_wrapped(|ui| {
                        use crate::cam::operations::BoreFinish;
                        ui.label(t!("op_window.passes.finish_later")).on_hover_text(
                            t!("op_window.passes.finish_later_hint"),
                        );
                        egui::ComboBox::from_id_salt("op_bore_finish")
                            .selected_text(op.bore_finish.map_or(t!("op_window.passes.no"), |f| f.label_de()))
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut op.bore_finish, None, t!("op_window.passes.no"));
                                for f in [BoreFinish::Reaming, BoreFinish::Thread] {
                                    ui.selectable_value(&mut op.bore_finish, Some(f), f.label_de());
                                }
                            }).response.tip(t!("op_window.passes.bore_finish_tip"));
                    });
                    ui.checkbox(&mut op.steps_elsewhere, t!("op_window.passes.steps_elsewhere"))
                        .on_hover_text(
                            t!("op_window.passes.steps_elsewhere_hint"),
                        );
                });
            }
            if op.kind == crate::cam::operations::OperationKind::ContourMilling && !op.corners {
                // M69: adaptive profiling (engagement controlled) instead of a
                // plain contour pass.
                card(ui, IconKind::StratAdaptive, t!("op_window.passes.profile"), |ui| {
                    ui.checkbox(&mut op.adaptive_profile, t!("op_window.passes.adaptive_profile"))
                        .on_hover_text(
                            t!("op_window.passes.adaptive_profile_hint"),
                        );
                    let mut on = op.tabs.is_some();
                    if ui
                        .checkbox(&mut on, t!("op_window.passes.tabs"))
                        .on_hover_text(
                            t!("op_window.passes.tabs_hint"),
                        )
                        .changed()
                    {
                        let window = state.cam_engine.feature(op.feature_id).is_some_and(|f| f.is_tube_window());
                        op.tabs = on.then(|| if window { crate::cam::operations::HoldingTabs::of_tube_window() } else { Default::default() });
                    }
                    if let Some(t) = op.tabs.as_mut() {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(t!("op_window.count")).tip(t!("op_window.passes.tabs_count_tip"));
                            ui.add(egui::DragValue::new(&mut t.count).range(2..=50)).tip(t!("op_window.passes.tabs_count_tip"));
                            ui.label(t!("op_window.passes.width")).tip(t!("op_window.passes.tabs_width_tip"));
                            ui.add(
                                egui::DragValue::new(&mut t.width)
                                    .range(0.5..=100.0)
                                    .speed(0.1)
                                    .unit(" mm"),
                            ).tip(t!("op_window.passes.tabs_width_tip"));
                            ui.label(t!("op_window.passes.height")).tip(t!("op_window.passes.tabs_height_tip"));
                            ui.add(
                                egui::DragValue::new(&mut t.height)
                                    .range(0.2..=50.0)
                                    .speed(0.1)
                                    .unit(" mm"),
                            ).tip(t!("op_window.passes.tabs_height_tip"));
                        });
                    }
                });
            }
            if op.can_compensate() {
                card(ui, IconKind::StratContour, t!("op_window.passes.comp"), |ui| {
                    let mut on = op.cutter_comp.is_some();
                    if ui.checkbox(&mut on, t!("op_window.passes.comp_on")).on_hover_text(t!("op_window.passes.comp_hint")).changed() {
                        op.set_cutter_comp(on);
                    }
                    if let Some(v) = op.cutter_comp.as_mut() {
                        let max = crate::cam::cutter_comp::MAX_MM;
                        ui.horizontal_wrapped(|ui| {
                            ui.label(t!("op_window.passes.comp_value"));
                            ui.add(egui::DragValue::new(v).range(-max..=max).speed(0.001).max_decimals(3).unit(" mm"));
                        });
                        ui.label(egui::RichText::new(t!("op_window.passes.comp_note")).small().weak());
                    }
                });
            }
            card(ui, IconKind::Path, t!("op_window.passes.order"), |ui| {
                let order = &state.cam_engine.operation_order;
                let pos = order
                    .iter()
                    .position(|id| *id == op_id)
                    .map(|i| i + 1)
                    .unwrap_or(0);
                info(ui, "op_window.passes.position", t!("op_window.passes.position_value", pos = pos, total = order.len()));
                ui.label(
                    egui::RichText::new(
                        t!("op_window.passes.order_note"),
                    )
                    .small()
                    .weak(),
                );
            });
        }
        OpPage::Anfahren => {
            card(ui, IconKind::Play, t!("op_window.entry.title"), |ui| {
                // M67: only the entries the generator implements for this
                // strategy; a single one is fixed (shown, not selectable).
                let tool = op.tool_id.and_then(|t| state.cam.tools.get(&t));
                let opts = if op.kind == crate::cam::operations::OperationKind::Drilling && op.helix_bore {
                    vec![crate::cam::operations::EntryOption {
                        lead: crate::cam::operations::LeadStrategy::Plunge,
                        label: t!("op_window.entry.helix_layers"),
                        detail: t!("op_window.entry.helix_layers_detail"),
                    }]
                } else {
                    crate::cam::operations::entry_options(op.kind, tool)
                };
                let cur = crate::cam::operations::current_entry(op.kind, op.lead_in, tool);
                match opts.len() {
                    0 => {
                        row(ui, "op_window.entry.plunge", |ui| {
                            ui.colored_label(
                                crate::ui::theme::tokens().error,
                                t!("op_window.entry.no_entry"),
                            );
                        });
                    }
                    1 => info(ui, "op_window.entry.plunge", opts[0].label),
                    _ => {
                        row(ui, "op_window.entry.plunge", |ui| {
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
                    row(ui, "op_window.entry.side", |ui| {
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
                                t!("op_window.entry.side_hint"),
                            );
                    });
                }
                info(ui, "op_window.entry.exit", t!("op_window.entry.exit_value"));
            });
            // M73: entry slope and entry feed (strategy default when unset).
            card(ui, IconKind::Play, t!("op_window.entry.values"), |ui| {
                row(ui, "op_window.entry.slope", |ui| {
                    let mut own = op.entry.slope.is_some();
                    if ui.checkbox(&mut own, t!("op_window.entry.own_slope")).changed() {
                        op.entry.slope = own.then_some(0.1);
                    }
                    match op.entry.slope.as_mut() {
                        Some(sl) => {
                            let mut n = 1.0 / sl.max(1e-3);
                            if ui
                                .add(egui::DragValue::new(&mut n).range(4.0..=100.0).speed(0.2).prefix("1 : "))
                                .on_hover_text(t!("op_window.entry.slope_hint"))
                                .changed()
                            {
                                *sl = 1.0 / n.max(4.0);
                            }
                        }
                        None => {
                            ui.label(
                                egui::RichText::new(t!("op_window.entry.slope_default"))
                                    .small()
                                    .weak(),
                            );
                        }
                    }
                });
                row(ui, "op_window.entry.feed", |ui| {
                    let mut own = op.entry.feed_factor.is_some();
                    if ui.checkbox(&mut own, t!("op_window.entry.own_feed")).changed() {
                        op.entry.feed_factor = own.then_some(0.5);
                    }
                    match op.entry.feed_factor.as_mut() {
                        Some(f) => {
                            let mut pct = *f * 100.0;
                            if ui
                                .add(egui::DragValue::new(&mut pct).range(5.0..=100.0).speed(1.0).suffix(" %"))
                                .on_hover_text(t!("op_window.entry.feed_hint"))
                                .changed()
                            {
                                *f = (pct / 100.0).clamp(0.05, 1.0);
                            }
                            ui.label(
                                egui::RichText::new(crate::i18n::units::shown(format!("= {:.0} mm/min", op.feed_rate * *f)))
                                    .small()
                                    .weak(),
                            );
                        }
                        None => {
                            ui.label(egui::RichText::new(t!("op_window.entry.same_feed")).small().weak());
                        }
                    }
                });
                ui.label(
                    egui::RichText::new(
                        t!("op_window.entry.note"),
                    )
                    .small()
                    .weak(),
                );
            });
        }
        OpPage::Aufspannung => {
            card(ui, IconKind::Wcs, t!("op_window.setup.title"), |ui| {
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
                    .unwrap_or_else(|| t!("op_window.setup.none").into());
                egui::ComboBox::from_id_salt("ow_setup")
                    .selected_text(cur)
                    .width(260.0)
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut op.setup_id, None, t!("op_window.setup.none"));
                        for (sid, name) in &setups {
                            ui.selectable_value(&mut op.setup_id, Some(*sid), name);
                        }
                    }).response.tip(t!("op_window.setup.pick_tip"));
                if let Some(s) = op.setup_id.and_then(|sid| state.cam_engine.setup(sid)) {
                    let o = s.origin();
                    let a = s.tool_axis();
                    info(ui, "op_window.setup.origin",
                        format!("X {:.2} · Y {:.2} · Z {:.2}", o.x, o.y, o.z),
                    );
                    info(ui, "op_window.setup.tool_axis",
                        format!("({:.3}, {:.3}, {:.3})", a.x, a.y, a.z),
                    );
                    info(ui, "op_window.setup.features", s.feature_ids.len().to_string());
                }
            });
        }
        OpPage::Rohteil => {
            card(ui, IconKind::Stock, t!("op_window.stock"), |ui| {
                match state.cam.stock.as_ref() {
                    Some(st) => {
                        let s = st.size();
                        info(ui, "op_window.size",
                            crate::i18n::units::shown(format!("{:.1} × {:.1} × {:.1} mm", s.x, s.y, s.z)),
                        );
                        info(ui, "op_window.top", format!("Z {:.2}", st.aabb.max.z));
                    }
                    None => {
                        ui.label(
                            egui::RichText::new(t!("op_window.stock_none")).weak(),
                        );
                    }
                }
            });
        }
        OpPage::Maschine => {
            card(ui, IconKind::Machine, t!("op_window.machine.title"), |ui| {
                use crate::cam::machine_kinematics::RotaryConfig as R;
                let axes = match state.cam.tool_library.machine.kinematics.rotary {
                    R::NotPresent => t!("op_window.machine.axes_linear").to_string(),
                    R::Unconfigured => t!("op_window.machine.axes_not_set_up").to_string(),
                    R::Configured(a) => t!("op_window.machine.axes_rotary", axis = a.name.label()),
                };
                info(ui, "op_window.machine.axes", axes);
                let findings = state
                    .cam_engine
                    .machine_findings
                    .iter()
                    .filter(|f| f.feature_id == op.feature_id)
                    .collect::<Vec<_>>();
                if findings.is_empty() {
                    ui.label(
                        egui::RichText::new(t!("op_window.machine.no_findings"))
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
            card(ui, IconKind::Scan, t!("op_window.safety"), |ui| {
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
                        ui.label(egui::RichText::new(t!("common.none")).size(15.0).weak());
                    }
                    for n in &op.strategy_notes {
                        ui.add(egui::Label::new(egui::RichText::new(crate::i18n::units::shown(format!("• {n}"))).size(15.0)).wrap());
                        ui.add_space(8.0);
                    }
                });
        }
        OpPage::Diagnose => {
            let snapshot = op.clone();
            card(ui, IconKind::Zoom, t!("op_window.diagnostics"), |ui| {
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
    card(ui, IconKind::Tess, t!("op_window.power.title"), |ui| {
        kienzle_rows(ui, op, t, machine, material, load);
        ui.label(egui::RichText::new(t!("op_window.power.computed_with")).small().weak()).on_hover_text(
            t!("op_window.power.hint"),
        );
        if let Some(l) = load {
            let warn = crate::ui::theme::tokens().warning;
            for w in cutting_data::load_warnings(&l, machine) {
                ui.colored_label(warn, w);
            }
        }
    });
}

/// 3D-Schlichten: the surface in three levels; the values follow from the
/// material, the tool and the shape ([`crate::cam::surface_level`]).
fn surface_level_card(ui: &mut egui::Ui, state: &AppState, op: &mut crate::cam::operations::CamOperation) {
    use crate::cam::surface_level::{SurfaceLevel, choose, stepover_for};
    let material = state.cam.library_material;
    let Some(tool) = op.tool_id.and_then(|t| state.cam.tools.get(&t)) else { return };
    let shown = |l: SurfaceLevel, so: f64| {
        crate::i18n::units::shown(t!("surface_level.values", so = format!("{so:.2}"), ridge = format!("{:.3}", l.ridge_mm(material))))
    };
    card(ui, IconKind::Scan, t!("surface_level.title"), |ui| {
        row(ui, "surface_level.level", |ui| {
            for l in SurfaceLevel::ALL {
                let so = stepover_for(l, tool, material);
                let r = ui.add_enabled(so.is_some(), egui::SelectableLabel::new(op.surface_level == Some(l), l.label()));
                let r = match so {
                    Some(so) => r.on_hover_text(shown(l, so)),
                    None => r.on_disabled_hover_text(t!("surface_level.other_tool")),
                };
                if r.clicked() {
                    choose(op, l, tool, material, state.relief_from_above(op).as_deref());
                }
            }
        });
        let text = match (op.surface_level, stepover_for(SurfaceLevel::Good, tool, material)) {
            (_, None) => t!("surface_level.other_tool").to_string(),
            (Some(l), _) => {
                info_text(ui, material.label(), t!("surface_level.values_tip"), shown(l, op.stepover));
                t!("surface_level.note").to_string()
            }
            (None, _) => t!("surface_level.none").to_string(),
        };
        ui.label(egui::RichText::new(text).small().weak());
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
    ui.horizontal_wrapped(|ui| {
        ui.label(egui::RichText::new(format!(" {} ", iso.letter())).strong().color(egui::Color32::WHITE).background_color(egui::Color32::from_rgb(r, g, b)));
        let kc = material
            .data()
            .kc
            .map_or_else(|| t!("op_window.kienzle.no_values").to_string(), |(k, m, code)| format!("kc1.1 {k:.0} N/mm² · mc {m:.2} ({code})"));
        ui.label(egui::RichText::new(format!("{} · {kc} · {}", material.label(), t.tool_material.label())).small());
    });
    let _ = op;
    let Some(l) = load else {
        info(ui, "op_window.kienzle.power", t!("op_window.kienzle.no_kc").to_string());
        return;
    };
    let limit = machine
        .spindle_power()
        .map_or_else(|| t!("op_window.kienzle.no_spindle_power").to_string(), |p| t!("op_window.kienzle.spindle_kw", p = format!("{p:.2}")));
    info_text(ui, "kc (Kienzle)", t!("op_window.kienzle.kc_tip"), format!("{:.0} N/mm²", l.kc));
    info(ui, "op_window.kienzle.power",
        { let (pc, ps, eta) = (format!("{:.2}", l.pc), format!("{:.2}", l.p_spindle), format!("{:.2}", machine.eta())); t!("op_window.kienzle.power_value", pc = pc, ps = ps, eta = eta, limit = limit) },
    );
    let mlimit = machine.spindle_torque().map_or_else(String::new, |m| t!("op_window.kienzle.torque_limit", m = format!("{m:.1}")));
    info(ui, "op_window.kienzle.torque", format!("{:.2} Nm{mlimit}", l.torque));
    info(ui, "op_window.kienzle.force", t!("op_window.kienzle.force_value", f = format!("{:.0}", l.fc_tooth)));
    info(ui, "op_window.kienzle.wear",
        t!("op_window.kienzle.wear_value", factor = format!("{WEAR_FACTOR:.1}"), p = format!("{:.2}", l.p_spindle * WEAR_FACTOR)),
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 2026-12-21: with inches chosen no page of the operation window shows
    /// a length in mm, for the usual kinds of operation; in mm they do.
    #[test]
    fn every_op_page_shows_inches() {
        use crate::cam::OperationKind as K;
        use crate::i18n::units::{Unit, set_unit};
        use crate::scene::object_id::{FeatureId, OperationId};
        let mut s = AppState::default();
        let tool = s.cam.add_default_end_mill(&mut s.scene, 6.0).unwrap();
        let kinds = [K::PocketMilling, K::ContourMilling, K::Drilling, K::FaceMilling, K::SlotMilling, K::AdaptiveClearing, K::StockClearing, K::ThreeDRoughing, K::Chamfering, K::ThreadMilling, K::Tapping, K::Engraving, K::CenterDrilling, K::ThreeDFinishing];
        let mut ball = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9001), "K6", 6.0);
        (ball.kind, ball.corner_radius) = (crate::cam::tool::ToolKind::BallMill, 3.0);
        s.cam.tools.insert(ball.id, ball.clone());
        for (i, k) in kinds.iter().enumerate() {
            let mut op = crate::cam::operations::defaults_for_kind(OperationId(100 + i as u64), FeatureId(1), *k);
            op.tool_id = Some(tool);
            if *k == K::ThreeDFinishing {
                op.tool_id = Some(ball.id);
                assert!(crate::cam::surface_level::choose(&mut op, crate::cam::surface_level::SurfaceLevel::Good, &ball, s.cam.library_material, None));
            }
            s.cam_engine.operations.push(op);
        }
        let ctx = egui::Context::default();
        let texts = |s: &mut AppState| {
            let mut found = Vec::new();
            for i in 0..kinds.len() {
                assert!(s.open_op_dialog(OperationId(100 + i as u64)));
                for (_, pages) in OpPage::GROUPS {
                    for page in pages {
                        if let Some(d) = s.op_dialog.as_mut() {
                            d.page = *page;
                        }
                        let out = ctx.run(egui::RawInput::default(), |ctx| show(ctx, s));
                        fn walk(shape: &egui::Shape, out: &mut Vec<String>) {
                            match shape {
                                egui::Shape::Text(t) => out.push(t.galley.text().to_string()),
                                egui::Shape::Vec(v) => v.iter().for_each(|s| walk(s, out)),
                                _ => {}
                            }
                        }
                        out.shapes.iter().for_each(|c| walk(&c.shape, &mut found));
                    }
                }
            }
            found
        };
        let mm_number = |t: &str| {
            let b = t.as_bytes();
            t.match_indices("mm").any(|(i, _)| {
                let after = t[i + 2..].chars().next();
                let k = if i > 0 && b[i - 1] == b' ' { i - 1 } else { i };
                k > 0 && b[k - 1].is_ascii_digit() && after.is_none_or(|c| !c.is_alphanumeric())
            })
        };
        let mm = texts(&mut s).into_iter().filter(|t| mm_number(t)).count();
        assert!(mm > 30, "{mm}");
        let level = t!("surface_level.values", so = "0.69", ridge = "0.020");
        assert!(texts(&mut s).contains(&level), "the surface level's values");
        set_unit(Unit::Inch);
        let found = texts(&mut s);
        set_unit(Unit::Mm);
        let left: Vec<&String> = found.iter().filter(|t| mm_number(t)).collect();
        assert!(left.is_empty(), "{left:?}");
    }

    /// 2027-01-01: no page is wider than the window: a long text wraps. It
    /// pushed the window out, its header ended in the middle.
    #[test]
    fn every_op_page_keeps_the_window_width() {
        use crate::cam::OperationKind as K;
        use crate::scene::object_id::{FeatureId, OperationId};
        let mut s = AppState::default();
        let tool = s.cam.add_default_end_mill(&mut s.scene, 6.0).unwrap();
        let kinds = [K::PocketMilling, K::ContourMilling, K::Drilling, K::FaceMilling, K::SlotMilling, K::AdaptiveClearing, K::StockClearing, K::ThreeDRoughing, K::Chamfering, K::ThreadMilling, K::Tapping, K::Engraving, K::CenterDrilling, K::ThreeDFinishing, K::VCarving, K::StepMilling, K::Reaming];
        for (i, k) in kinds.iter().enumerate() {
            let mut op = crate::cam::operations::defaults_for_kind(OperationId(100 + i as u64), FeatureId(1), *k);
            op.tool_id = Some(tool);
            s.cam_engine.operations.push(op);
        }
        // The same once more as Ecken nacharbeiten.
        let mut corners = s.cam_engine.operations[0].clone();
        (corners.id, corners.corners) = (OperationId(100 + kinds.len() as u64), true);
        s.cam_engine.operations.push(corners);
        let mut wide = Vec::new();
        for i in 0..s.cam_engine.operations.len() {
            for page in OpPage::GROUPS.iter().flat_map(|(_, pages)| pages.iter()) {
                let ctx = egui::Context::default();
                assert!(s.open_op_dialog(OperationId(100 + i as u64)));
                s.op_dialog.as_mut().unwrap().page = *page;
                let input = || egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1920.0, 1200.0))), ..Default::default() };
                for _ in 0..3 {
                    let _ = ctx.run(input(), |ctx| show(ctx, &mut s));
                }
                let w = ctx.memory(|m| m.area_rect(egui::Id::new("op_window"))).unwrap().width();
                if w > WIN_W + 20.0 {
                    wide.push(format!("{} / {}: {w:.0}", s.cam_engine.operations[i].kind.label(), page.label()));
                }
            }
        }
        assert!(wide.is_empty(), "{wide:#?}");
    }
}

use crate::i18n::units::UnitField;
use crate::app::state::AppState;
use crate::cad::stl::StlUnit;
use eframe::egui;

/// Modal dialog for the last import / runtime error.
pub fn show(ctx: &egui::Context, state: &mut AppState) {
    if !state.show_error_modal {
        return;
    }
    let Some(message) = state.error.as_deref().map(|m| crate::i18n::units::text(m).into_owned()) else {
        state.show_error_modal = false;
        return;
    };

    let mut open = true;
    let mut close_clicked = false;
    let notice = state.error_title.clone();
    egui::Window::new(notice.clone().unwrap_or_else(|| t!("error_modal.import_error").into()))
        .id(egui::Id::new("import_error_modal"))
        .collapsible(false)
        .resizable(true)
        .default_width(480.0)
        .open(&mut open)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            if notice.is_some() {
                ui.label(&message);
            } else {
                ui.colored_label(
                    egui::Color32::from_rgb(220, 80, 80),
                    t!("error_modal.step_import_failed"),
                );
                ui.separator();
                ui.label(&message);
                ui.add_space(8.0);
                ui.label(
                    egui::RichText::new(t!("error_modal.model_kept"))
                        .weak()
                        .italics(),
                );
            }
            ui.add_space(8.0);
            if crate::ui::chrome::icon_button(ui, "close", t!("common.close")).clicked() {
                close_clicked = true;
            }
        });

    if !open || close_clicked {
        state.show_error_modal = false;
        // A notice (warning) is read once closed; an import error stays in
        // the status bar.
        if state.error_title.take().is_some() {
            state.error = None;
        }
    }
}

/// M52 — confirmation before „Features neu erkennen“ discards the plan.
pub fn show_rerecognize_confirm(ctx: &egui::Context, state: &mut AppState) {
    if !state.confirm_rerecognize {
        return;
    }
    let n_ops = state.cam_engine.operations.len();
    let n_paths = state.cam.toolpaths.len();
    let mut confirm = false;
    let mut cancel = false;
    egui::Window::new(t!("error_modal.rerecognize_title"))
        .id(egui::Id::new("rerecognize_confirm"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.label(t!("error_modal.rerecognize_body", n_ops = n_ops, n_paths = n_paths));
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if crate::ui::chrome::icon_button(ui, "refresh", t!("error_modal.rerecognize_confirm")).clicked() {
                    confirm = true;
                }
                if crate::ui::chrome::icon_button(ui, "close", t!("common.cancel")).clicked() {
                    cancel = true;
                }
            });
        });
    if confirm {
        state.rerecognize_features(true);
    } else if cancel {
        state.rerecognize_features(false);
    }
}

/// Confirmation before „Modell löschen“ removes the model and all that
/// belongs to it.
pub fn show_remove_model_confirm(ctx: &egui::Context, state: &mut AppState) {
    if !state.confirm_remove_model {
        return;
    }
    let n_features = state.cam_engine.features.len();
    let n_ops = state.cam_engine.operations.len();
    let n_paths = state.cam.toolpaths.len();
    let mut confirm = false;
    let mut cancel = false;
    egui::Window::new(t!("error_modal.remove_model_title"))
        .id(egui::Id::new("remove_model_confirm"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.label(t!("error_modal.remove_model_body", n_features = n_features, n_ops = n_ops, n_paths = n_paths));
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if crate::ui::chrome::icon_button(ui, "delete", t!("error_modal.remove_model_confirm")).clicked() {
                    confirm = true;
                }
                if crate::ui::chrome::icon_button(ui, "close", t!("common.cancel")).clicked() {
                    cancel = true;
                }
            });
        });
    if confirm {
        state.remove_model();
    } else if cancel {
        state.confirm_remove_model = false;
    }
}

/// Confirmation before the „×“ of a setup tab deletes that setup.
pub fn show_delete_setup_confirm(ctx: &egui::Context, state: &mut AppState) {
    let Some(k) = state.confirm_delete_clamping else { return };
    let Some(name) = state.clampings.get(k).map(|c| c.name.clone()) else {
        state.confirm_delete_clamping = None;
        return;
    };
    let n_ops = if k == state.active_clamping {
        state.cam_engine.operations.len()
    } else {
        state.clampings[k].project.as_ref().and_then(|p| p.cam_plan.as_ref()).map_or(0, |p| p.operations.len())
    };
    let mut confirm = false;
    let mut cancel = false;
    egui::Window::new(t!("clamping.delete_title", name = name.clone()))
        .id(egui::Id::new("delete_setup_confirm"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.label(t!("clamping.delete_body", n = n_ops));
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if crate::ui::chrome::icon_button(ui, "delete", t!("clamping.delete_confirm")).clicked() {
                    confirm = true;
                }
                if crate::ui::chrome::icon_button(ui, "close", t!("common.cancel")).clicked() {
                    cancel = true;
                }
            });
        });
    if confirm {
        if let Err(why) = state.delete_clamping(k) {
            state.status = why;
        }
    } else if cancel {
        state.confirm_delete_clamping = None;
    }
}

/// The yes / no question of [`AppState::question`]. Esc and a click beside
/// it count as „no“.
pub fn show_question(ctx: &egui::Context, state: &mut AppState) {
    use crate::app::state::Question;
    let (title, body, yes) = match &state.question {
        Some(Question::Repose { .. }) => (t!("state.repose_title"), t!("state.repose_confirm"), t!("state.repose_yes")),
        Some(Question::StepChanged { .. }) => (t!("project.step_changed_title"), t!("project.step_changed_question"), t!("project.step_changed_yes")),
        None => return,
    };
    let mut answer = None;
    let modal = egui::Modal::new(egui::Id::new("yes_no_question")).show(ctx, |ui| {
        ui.set_max_width(460.0);
        ui.heading(title);
        ui.add_space(6.0);
        ui.label(body);
        ui.add_space(8.0);
        ui.horizontal(|ui| {
            if crate::ui::chrome::icon_button(ui, "warning", yes).clicked() {
                answer = Some(true);
            }
            if crate::ui::chrome::icon_button(ui, "close", t!("common.cancel")).clicked() {
                answer = Some(false);
            }
        });
    });
    if answer.is_none() && modal.should_close() {
        answer = Some(false);
    }
    if let Some(yes) = answer {
        state.answer_question(yes);
    }
}

/// Operations whose tool does not fit their feature: cut them all the same?
pub fn show_tool_question(ctx: &egui::Context, state: &mut AppState) {
    use crate::app::state::ToolAnswer;
    let Some(q) = state.tool_question.clone() else { return };
    let mut answer = None;
    let modal = egui::Modal::new(egui::Id::new("tool_question")).show(ctx, |ui| {
        ui.set_max_width(520.0);
        ui.heading(t!("error_modal.tool_title"));
        ui.add_space(6.0);
        egui::ScrollArea::vertical().max_height(260.0).show(ui, |ui| {
            for a in &q.ops {
                let Some(op) = state.cam_engine.operation(a.op) else { continue };
                let n = state.cam_engine.operation_order.iter().position(|o| *o == a.op).map_or(0, |i| i + 1);
                let tool = state.cam.tools.get(&a.tool).map_or("", |t| t.name.as_str());
                ui.strong(format!("{n}. {} · {tool}", op.name));
                ui.label(&a.why);
                ui.label(t!(
                    "error_modal.tool_line",
                    groove = format!("{:.2}", a.cut.groove),
                    width = format!("{:.2}", a.cut.width),
                    depth = format!("{:.2}", a.cut.depth)
                ));
                ui.add_space(6.0);
            }
        });
        ui.label(t!("error_modal.tool_body"));
        ui.add_space(8.0);
        ui.horizontal(|ui| {
            if ui.button(t!("error_modal.tool_yes")).clicked() {
                answer = Some(ToolAnswer::Anyway);
            }
            // Nothing else to make when only this path was asked for.
            if q.only.is_none() && ui.button(t!("error_modal.tool_without")).clicked() {
                answer = Some(ToolAnswer::Without);
            }
            if crate::ui::chrome::icon_button(ui, "close", t!("common.cancel")).clicked() {
                answer = Some(ToolAnswer::Cancel);
            }
        });
    });
    if answer.is_none() && modal.should_close() {
        answer = Some(ToolAnswer::Cancel);
    }
    if let Some(a) = answer {
        crate::app::commands::answer_tool_question(state, a);
    }
}

/// The DXF plate dialog: drawing summary and thickness; under the plasma the
/// sheet is a line of the cut chart, which loading makes the active one.
/// `Some(Some(t))` = load with thickness `t`, `Some(None)` = cancelled,
/// `None` = still open.
pub fn show_dxf_import(ctx: &egui::Context, state: &mut AppState) -> Option<Option<f64>> {
    let d = state.dxf_import.as_ref()?;
    let mut answer = None;
    let mut thickness = state.dxf_thickness;
    let chart = &state.cam.tool_library.machine.plasma;
    let lines: &[crate::cam::plasma::PlasmaMaterial] = if state.cam.is_plasma() { &chart.materials } else { &[] };
    let mut line = d.line.unwrap_or(chart.active).min(lines.len().saturating_sub(1));
    if let Some(m) = lines.get(line) {
        thickness = m.thickness;
    }
    let target = d.target_dir.join(crate::cad::dxf::plate_file_name(&d.path, thickness));
    // Fixed width and pinned by its top edge: dragging the thickness changes
    // the number's and the file name's length, and a centred auto-sized
    // window would jump with every step.
    const W: f32 = 420.0;
    let top = (ctx.screen_rect().height() * 0.22).max(40.0);
    egui::Window::new(t!("dxf.title"))
        .id(egui::Id::new("dxf_import"))
        .collapsible(false)
        .resizable(false)
        .min_width(W)
        .max_width(W)
        .anchor(egui::Align2::CENTER_TOP, [0.0, top])
        .show(ctx, |ui| {
            ui.set_width(W);
            let name = d.path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
            ui.label(t!("dxf.file", name = name));
            if let Some((lo, hi)) = d.drawing.extent {
                ui.label(t!("dxf.size", w = format!("{:.2}", hi.x - lo.x), h = format!("{:.2}", hi.y - lo.y)));
            }
            ui.label(match d.drawing.unit {
                Some(u) => t!("dxf.unit", unit = u),
                None => t!("dxf.unit_missing").to_string(),
            });
            ui.label(t!("dxf.pieces", n = d.drawing.regions.len(), holes = d.drawing.hole_count()));
            if d.drawing.open_chains > 0 {
                ui.colored_label(egui::Color32::from_rgb(220, 160, 40), t!("dxf.open_chains", n = d.drawing.open_chains));
            }
            if !d.drawing.skipped.is_empty() {
                let list: Vec<String> = d.drawing.skipped.iter().map(|(k, n)| format!("{k} ×{n}")).collect();
                ui.label(t!("dxf.skipped", list = list.join(", ")));
            }
            ui.add_space(6.0);
            if lines.is_empty() {
                ui.horizontal(|ui| {
                    ui.label(t!("dxf.thickness"));
                    ui.add_sized([90.0, 20.0], egui::DragValue::new(&mut thickness).range(0.1..=500.0).speed(0.1).max_decimals(2).unit(" mm"));
                });
            } else {
                // The thickness first: lines may share a name.
                let text = |m: &crate::cam::plasma::PlasmaMaterial| crate::i18n::units::shown(format!("{} mm · {}", (m.thickness * 100.0).round() / 100.0, m.name));
                ui.horizontal(|ui| {
                    ui.label(t!("dxf.chart_line"));
                    egui::ComboBox::from_id_salt("dxf_chart_line").width(300.0).truncate().selected_text(text(&lines[line])).show_ui(ui, |ui| {
                        for (i, m) in lines.iter().enumerate() {
                            ui.selectable_value(&mut line, i, text(m));
                        }
                    });
                });
                thickness = lines[line].thickness;
                ui.label(egui::RichText::new(t!("dxf.chart_note")).small());
            }
            ui.label(egui::RichText::new(t!("dxf.explain")).small());
            ui.label(egui::RichText::new(t!("dxf.target", path = target.display())).small());
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if ui.button(t!("dxf.import")).clicked() {
                    answer = Some(Some(thickness));
                }
                if ui.button(t!("dxf.cancel")).clicked() {
                    answer = Some(None);
                }
            });
        });
    let chosen = (!lines.is_empty()).then_some(line);
    state.dxf_thickness = thickness;
    if let Some(d) = state.dxf_import.as_mut() {
        d.line = chosen;
    }
    // Loaded: planned with that line, too.
    if let (Some(Some(_)), Some(i)) = (answer, chosen) {
        if state.cam.tool_library.machine.plasma.active != i {
            state.cam.tool_library.machine.plasma.active = i;
            crate::ui::setup_window::library_changed(state);
        }
    }
    answer
}

/// An STL was picked: as a solid (planes and cylinders recognised, tried
/// first, a relief only if that fails) or straight as a mesh (relief), and
/// its numbers in mm or inches (the file does not say: both sizes shown).
/// `Some(Some(as_mesh))` to load, `Some(None)` cancelled.
pub fn show_stl_import(ctx: &egui::Context, state: &mut AppState) -> Option<Option<bool>> {
    let d = state.stl_import.as_ref()?;
    let mut unit = d.unit;
    let mut answer = None;
    let mut as_mesh = state.stl_as_mesh;
    let name = d.path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    // How large the part is when the numbers are read as `u`.
    let size = |u: StlUnit| match d.size.get() {
        Some(Ok(s)) => {
            let mm = |v: f64| format!("{:.2}", v * u.mm());
            t!("stl.size", x = mm(s.x), y = mm(s.y), z = mm(s.z)).to_string()
        }
        Some(Err(_)) => String::new(),
        None => t!("stl.size_pending").to_string(),
    };
    egui::Window::new(t!("stl.dialog_title"))
        .id(egui::Id::new("stl_import"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.set_max_width(440.0);
            ui.label(t!("stl.dialog_file", name = name));
            ui.add_space(6.0);
            ui.radio_value(&mut as_mesh, false, t!("stl.as_solid"));
            ui.label(egui::RichText::new(t!("stl.as_solid_hint")).small());
            ui.radio_value(&mut as_mesh, true, t!("stl.as_mesh"));
            ui.label(egui::RichText::new(t!("stl.as_mesh_hint")).small());
            ui.add_space(8.0);
            ui.label(t!("stl.unit"));
            for (u, text) in [(StlUnit::Mm, t!("stl.unit_mm")), (StlUnit::Inch, t!("stl.unit_inch"))] {
                ui.radio_value(&mut unit, u, format!("{text}{}", size(u)));
            }
            if let Some(Err(e)) = d.size.get() {
                ui.colored_label(egui::Color32::from_rgb(220, 160, 40), e);
            }
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if ui.button(t!("stl.load")).clicked() {
                    answer = Some(Some(as_mesh));
                }
                if ui.button(t!("dxf.cancel")).clicked() {
                    answer = Some(None);
                }
            });
        });
    state.stl_as_mesh = as_mesh;
    if let Some(d) = state.stl_import.as_mut() {
        d.unit = unit;
    }
    if answer == Some(None) {
        state.stl_import = None;
    }
    answer
}

/// After importing a shaft: clamp it on the rotary axis? `Some(answer)`
/// once answered (the caller takes `state.mount_offer`).
pub fn show_mount_offer(ctx: &egui::Context, state: &mut AppState) -> Option<bool> {
    let offer = state.mount_offer?;
    let mut answer = None;
    egui::Window::new(t!("error_modal.mount_offer_title"))
        .id(egui::Id::new("mount_offer"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.label(t!("error_modal.mount_offer_body", clamp_len = format!("{:.1}", offer.clamp_len)));
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if ui.button(t!("error_modal.mount_offer_yes")).clicked() {
                    answer = Some(true);
                }
                if ui.button(t!("error_modal.mount_offer_no")).clicked() {
                    answer = Some(false);
                }
            });
        });
    answer
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::plasma::{MachineProcess, PlasmaMaterial};

    type Dialog<A> = fn(&egui::Context, &mut AppState) -> Option<A>;

    /// A frame with `events`; the answer and where each text stands.
    fn frame<A>(ctx: &egui::Context, s: &mut AppState, show: Dialog<A>, events: Vec<egui::Event>) -> (Option<A>, Vec<(String, egui::Pos2)>) {
        let mut answer = None;
        let screen_rect = Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 900.0)));
        let out = ctx.run(egui::RawInput { events, screen_rect, ..Default::default() }, |ctx| {
            let a = show(ctx, s);
            answer = answer.take().or(a);
        });
        fn texts(shape: &egui::Shape, out: &mut Vec<(String, egui::Pos2)>) {
            match shape {
                egui::Shape::Text(t) => out.push((t.galley.text().to_string(), t.visual_bounding_rect().center())),
                egui::Shape::Vec(v) => v.iter().for_each(|s| texts(s, out)),
                _ => {}
            }
        }
        let mut found = Vec::new();
        out.shapes.iter().for_each(|c| texts(&c.shape, &mut found));
        (answer, found)
    }

    /// Clicks the last text that begins with `what`.
    fn click<A>(ctx: &egui::Context, s: &mut AppState, show: Dialog<A>, what: &str) -> Option<A> {
        for _ in 0..3 {
            frame(ctx, s, show, Vec::new());
        }
        let (_, found) = frame(ctx, s, show, Vec::new());
        let pos = found.iter().rev().find(|t| t.0.starts_with(what)).unwrap_or_else(|| panic!("{what}: {found:?}")).1;
        let button = |pressed| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
        frame(ctx, s, show, vec![egui::Event::PointerMoved(pos)]);
        let a = frame(ctx, s, show, vec![button(true)]).0;
        a.or(frame(ctx, s, show, vec![button(false)]).0)
    }

    /// The STL dialog shows the part's size read in mm and in inches; every
    /// file starts in mm, the choice stands when it is loaded.
    #[test]
    fn the_stl_dialog_asks_for_the_unit() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("teil.stl");
        let v = |x: f64, y: f64, z: f64| glam::DVec3::new(x, y, z);
        let mesh = crate::cad::stl::weld(&[[v(1.0, 0.0, 0.0), v(3.0, 0.0, 0.0), v(1.0, 1.0, 0.5)]]);
        crate::cad::relief::write_binary_stl(&path, &mesh).unwrap();
        let mut s = AppState::default();
        let ctx = egui::Context::default();
        let open = |s: &mut AppState| {
            let (tx, rx) = std::sync::mpsc::channel();
            s.stl_import = Some(crate::app::state::StlImport::new(path.clone(), move || tx.send(()).unwrap()));
            rx.recv().unwrap();
        };
        open(&mut s);
        for _ in 0..3 {
            frame(&ctx, &mut s, show_stl_import, Vec::new());
        }
        let (_, found) = frame(&ctx, &mut s, show_stl_import, Vec::new());
        for size in ["2.00 × 1.00 × 0.50 mm", "50.80 × 25.40 × 12.70 mm"] {
            assert!(found.iter().any(|t| t.0.contains(size)), "{size}: {found:?}");
        }
        assert_eq!(s.stl_import.as_ref().unwrap().unit, StlUnit::Mm);
        assert!(click(&ctx, &mut s, show_stl_import, &t!("stl.unit_inch")).is_none());
        assert_eq!(click(&ctx, &mut s, show_stl_import, &t!("stl.load")), Some(Some(false)));
        assert_eq!(s.stl_import.as_ref().unwrap().unit, StlUnit::Inch);
        open(&mut s);
        assert_eq!(click(&ctx, &mut s, show_stl_import, &t!("stl.load")), Some(Some(false)));
        assert_eq!(s.stl_import.as_ref().unwrap().unit, StlUnit::Mm);
    }

    /// 2026-12-17: under the plasma the DXF dialog offers the cut chart's
    /// lines instead of a free thickness, the active one first; cancelled the
    /// active line stays, loaded the chosen one is active. Milling: a number.
    #[test]
    fn the_dxf_dialog_offers_the_cut_chart() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/dxf/platte.dxf");
        let drawing = crate::cad::dxf::read_dxf(&path).unwrap();
        let import = crate::app::state::DxfImport { path, drawing, target_dir: std::env::temp_dir(), line: None };
        let mut s = AppState::default();
        s.cam.tool_library.machine.process = MachineProcess::Plasma;
        let line = |thickness: f64| PlasmaMaterial { name: "Baustahl".into(), thickness, ..PlasmaMaterial::example() };
        s.cam.tool_library.machine.plasma.materials = vec![line(3.0), line(6.0)];
        s.cam.tool_library.machine.plasma.active = 0;
        let ctx = egui::Context::default();
        for (button, answer, active) in [(t!("dxf.cancel"), None, 0), (t!("dxf.import"), Some(6.0), 1)] {
            s.dxf_import = Some(import.clone());
            assert!(click(&ctx, &mut s, show_dxf_import, "3 mm · Baustahl").is_none(), "opens the list");
            assert!(click(&ctx, &mut s, show_dxf_import, "6 mm · Baustahl").is_none());
            assert_eq!(s.dxf_import.as_ref().unwrap().line, Some(1));
            let got = click(&ctx, &mut s, show_dxf_import, &button);
            assert_eq!(got, Some(answer));
            assert_eq!(s.cam.tool_library.machine.plasma.active, active);
        }
        s.cam.tool_library.machine.process = MachineProcess::Milling;
        s.dxf_thickness = 12.0;
        s.dxf_import = Some(import);
        assert_eq!(click(&ctx, &mut s, show_dxf_import, &t!("dxf.import")), Some(Some(12.0)));
    }
}

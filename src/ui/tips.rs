//! Tooltips over whole rows: the text of a setting shows on its label and on
//! its value, not on the label alone (2027-01-01).

use eframe::egui::{self, Order, Rect, Sense};

/// The tooltip of a label: the text of `{key}_tip`, or of `{key}_hint` where
/// the value has had one of that name.
pub(crate) fn of(key: &str) -> &'static str {
    let hint = format!("{key}_hint");
    crate::i18n::tr_opt(&hint).unwrap_or_else(|| crate::i18n::tr(&format!("{key}_tip")))
}

/// Shows `tip` while the pointer rests anywhere in `rect`. Call it after the
/// widgets in there: one with a tooltip of its own keeps that one.
pub(crate) fn over(ui: &mut egui::Ui, rect: Rect, id: egui::Id, tip: &str) {
    if tip.is_empty() {
        return;
    }
    // (Sense::hover takes no click from the widgets below.)
    let r = ui.interact(rect, id, Sense::hover());
    let delay = ui.style().interaction.tooltip_delay;
    let still = ui.input(|i| i.pointer.time_since_last_movement()) >= delay;
    let other = !r.is_tooltip_open() && ui.ctx().memory(|m| m.areas().visible_layer_ids().iter().any(|l| l.order == Order::Tooltip));
    if r.contains_pointer() && other {
        // It is gone in the next pass when the pointer has left its widget.
        ui.ctx().request_repaint_after_secs(delay);
    } else if still || !r.is_tooltip_open() {
        r.on_hover_text(tip);
    }
}

/// A tooltip that also shows on a control that cannot be used right now.
pub(crate) trait Tip {
    fn tip(self, text: &str) -> Self;
}

impl Tip for egui::Response {
    fn tip(self, text: &str) -> Self {
        self.on_hover_text(text).on_disabled_hover_text(text)
    }
}

/// The rows of a grid seen so far: where each begins, and its tooltip.
type Rows = Vec<(egui::Pos2, String)>;

fn rows_id() -> egui::Id {
    egui::Id::new("tips_rows")
}

/// A row of the grid in [`rows`] begins here; up to the next one it shows
/// `tip`.
pub(crate) fn row_begins(ui: &egui::Ui, tip: &str) {
    let at = ui.cursor().left_top();
    ui.data_mut(|d| d.get_temp_mut_or_default::<Rows>(rows_id()).push((at, tip.to_string())));
}

/// Draws a grid (`add`) and puts the tooltips of its rows over them.
pub(crate) fn rows(ui: &mut egui::Ui, id: egui::Id, add: impl FnOnce(&mut egui::Ui)) {
    let before = ui.data_mut(|d| std::mem::take(d.get_temp_mut_or_default::<Rows>(rows_id())));
    let drawn = ui.scope(add).response.rect;
    let found = ui.data_mut(|d| std::mem::replace(d.get_temp_mut_or_default::<Rows>(rows_id()), before));
    // (Two settings can stand side by side: closer than this in height.)
    let same = |a: &egui::Pos2, b: &egui::Pos2| (a.y - b.y).abs() < 10.0;
    for (k, (at, tip)) in found.iter().enumerate() {
        let left = if k > 0 && same(&found[k - 1].0, at) { at.x } else { drawn.left() };
        let right = found.get(k + 1).filter(|n| same(&n.0, at)).map_or(drawn.right(), |n| n.0.x);
        let bottom = found[k + 1..].iter().find(|n| !same(&n.0, at)).map_or(drawn.bottom(), |n| n.0.y);
        over(ui, Rect::from_x_y_ranges(left..=right, at.y..=bottom), id.with(("row", k)), tip);
    }
}

#[cfg(test)]
pub(crate) mod audit {
    //! Points at every control a window shows and looks whether a tooltip
    //! comes up.
    use super::*;
    use egui::accesskit::Role;

    thread_local! {
        static TALL: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    }

    /// The windows with a fixed height are drawn so tall that nothing has to
    /// be scrolled.
    pub(crate) fn height(usual: f32) -> f32 {
        if TALL.get() { 5200.0 } else { usual }
    }

    fn tooltip_shown(ctx: &egui::Context) -> bool {
        ctx.memory(|m| m.areas().visible_layer_ids().iter().any(|l| l.order == Order::Tooltip))
    }

    /// The controls without a tooltip, as „role: text“. Those that say all
    /// by themselves (OK, Cancel, Close …) are left out.
    pub(crate) fn without_tooltip(mut show: impl FnMut(&egui::Context)) -> Vec<String> {
        TALL.set(true);
        let ctx = egui::Context::default();
        ctx.enable_accesskit();
        let mut time = 0.0;
        let mut frame = |dt: f64, events: Vec<egui::Event>| {
            time += dt;
            let input = egui::RawInput { screen_rect: Some(Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(2400.0, 5400.0))), time: Some(time), events, ..Default::default() };
            ctx.run(input, &mut show)
        };
        for _ in 0..12 {
            frame(0.1, vec![]);
        }
        let mut nodes = || frame(0.1, vec![]).platform_output.accesskit_update.expect("accesskit").nodes;
        // 2027-01-01: the window of one's own materials grew with every frame.
        let (before, nodes) = (nodes(), nodes());
        for ((_, a), (_, b)) in before.iter().zip(&nodes) {
            assert!(a.bounds() == b.bounds(), "the window does not come to rest: {:?} {:?} → {:?}", a.label(), a.bounds(), b.bounds());
        }
        let plain = ["common.ok", "common.cancel", "common.close", "common.yes", "common.no", "plasma.copies.close"].map(crate::i18n::tr);
        let mut bare = Vec::new();
        for (_, n) in nodes {
            let control = matches!(n.role(), Role::Button | Role::CheckBox | Role::RadioButton | Role::ComboBox | Role::SpinButton | Role::TextInput | Role::MultilineTextInput | Role::Slider | Role::ColorWell | Role::Link);
            let Some(b) = n.bounds().filter(|_| control) else { continue };
            let text = n.label().or(n.value()).unwrap_or_default().trim().to_string();
            if plain.contains(&text.as_str()) || text == "Close window" || b.x1 - b.x0 < 1.0 {
                continue;
            }
            let at = egui::pos2(0.5 * (b.x0 + b.x1) as f32, 0.5 * (b.y0 + b.y1) as f32);
            frame(1.0, vec![egui::Event::PointerGone]);
            frame(1.0, vec![]);
            frame(0.1, vec![egui::Event::PointerMoved(at)]);
            for _ in 0..3 {
                frame(0.6, vec![]);
            }
            if !tooltip_shown(&ctx) {
                bare.push(format!("{:?}: {text:?} @{:.0},{:.0}", n.role(), at.x, at.y));
            }
        }
        TALL.set(false);
        bare
    }
}

#[cfg(test)]
mod tests {
    use super::audit::without_tooltip;
    use crate::app::state::AppState;
    use crate::cam::OperationKind as K;
    use crate::cam::plasma::MachineProcess;
    use crate::scene::object_id::{FeatureId, OperationId};

    fn loaded() -> AppState {
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        let gallery = std::path::Path::new("testdata/feature_gallery.step");
        let (doc, scene) = crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new()).import(gallery, 0.2).unwrap();
        s.replace_model(doc, scene);
        s
    }

    fn done(window: &str, bare: Vec<String>, all: &mut Vec<String>) {
        all.extend(bare.into_iter().map(|b| format!("{window} · {b}")));
    }

    /// Two settings side by side in one row: each shows its own text.
    #[test]
    fn settings_side_by_side_keep_their_own_tooltips() {
        use eframe::egui;
        let ctx = egui::Context::default();
        let (mut at, mut time) = (Vec::new(), 0.0);
        let mut frame = |pos: Option<egui::Pos2>| {
            time += 0.6;
            let input = egui::RawInput { time: Some(time), events: pos.map(egui::Event::PointerMoved).into_iter().collect(), ..Default::default() };
            let out = ctx.run(input, |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    super::rows(ui, egui::Id::new("t"), |ui| {
                        egui::Grid::new("g").num_columns(2).show(ui, |ui| {
                            at.clear();
                            ui.horizontal(|ui| {
                                for tip in ["tip one", "tip two"] {
                                    super::row_begins(ui, tip);
                                    ui.label("a label");
                                    at.push(ui.button("value").rect.center());
                                }
                            });
                            ui.end_row();
                            super::row_begins(ui, "tip three");
                            at.push(ui.button("below").rect.center());
                            ui.end_row();
                        });
                    });
                });
            });
            let text: String = out.shapes.iter().filter_map(|c| match &c.shape {
                egui::Shape::Text(t) if t.galley.text().starts_with("tip ") => Some(t.galley.text().to_string()),
                _ => None,
            }).collect();
            (text, at.clone())
        };
        let places = (0..3).map(|_| frame(None)).last().unwrap().1;
        for (pos, want) in places.iter().zip(["tip one", "tip two", "tip three"]) {
            frame(Some(*pos));
            let text = (0..3).map(|_| frame(None)).last().unwrap().0;
            assert_eq!(text, want);
            frame(Some(egui::pos2(900.0, 900.0)));
            frame(None);
        }
    }

    /// 2027-01-01: every control of the setup shows a tooltip, with every
    /// option on that brings fields of its own.
    #[test]
    fn every_control_of_the_setup_has_a_tooltip() {
        let mut all = Vec::new();
        let mut s = loaded();
        let m = &mut s.cam.tool_library.machine;
        m.tool_sensor.on = true;
        (m.tool_sensor.x, m.tool_sensor.wide_from) = (10.0, 20.0);
        m.plasma.materials = vec![crate::cam::plasma::PlasmaMaterial::example()];
        for m6 in [false, true] {
            use crate::cam::tool_library::ToolChangeMode as T;
            s.cam.tool_library.machine.tool_change = if m6 { T::M6ToolTable } else { T::ManualTouchOff };
            for page in crate::ui::setup_window::page_keys() {
                let bare = without_tooltip(|ctx| {
                    s.show_setup_window = true;
                    crate::ui::setup_window::open_section(ctx, page);
                    crate::ui::setup_window::show(ctx, &mut s);
                });
                done(page, bare, &mut all);
            }
        }
        all.sort();
        all.dedup();
        assert!(all.is_empty(), "{all:#?}");
    }

    #[test]
    fn every_control_of_an_operation_has_a_tooltip() {
        let mut all = Vec::new();
        let mut s = loaded();
        let tool = s.cam.add_default_end_mill(&mut s.scene, 6.0).unwrap();
        let kinds = [K::PocketMilling, K::ContourMilling, K::Drilling, K::FaceMilling, K::SlotMilling, K::AdaptiveClearing, K::StockClearing, K::ThreeDRoughing, K::Chamfering, K::ThreadMilling, K::Tapping, K::Engraving, K::CenterDrilling, K::ThreeDFinishing, K::VCarving, K::StepMilling, K::Reaming, K::PlasmaCutting];
        for (i, k) in kinds.iter().enumerate() {
            let mut op = crate::cam::operations::defaults_for_kind(OperationId(100 + i as u64), FeatureId(1), *k);
            op.tool_id = Some(tool);
            op.tabs = (*k == K::ContourMilling).then(Default::default);
            op.corners = false;
            s.cam_engine.operations.push(op);
        }
        for (i, k) in kinds.iter().enumerate() {
            for page in crate::app::op_dialog::OpPage::GROUPS.iter().flat_map(|(_, p)| p.iter()) {
                assert!(s.open_op_dialog(OperationId(100 + i as u64)));
                s.op_dialog.as_mut().unwrap().page = *page;
                let bare = without_tooltip(|ctx| crate::ui::op_window::show(ctx, &mut s));
                done(&format!("{} / {}", k.label(), page.label()), bare, &mut all);
            }
        }
        assert!(all.is_empty(), "{all:#?}");
    }

    #[test]
    fn every_control_of_the_other_windows_has_a_tooltip() {
        let mut all = Vec::new();
        let mut s = loaded();
        s.tool_table.open = true;
        for kind in 0..crate::ui::tool_table::kind_count() {
            s.tool_table.pick = usize::MAX;
            s.tool_table.edit_kind = kind;
            done(&format!("tool table {kind}"), without_tooltip(|ctx| crate::ui::tool_table::show(ctx, &mut s)), &mut all);
        }
        s.tool_table.open = false;
        let part = crate::app::commands::stock_aabb_from_model(&s).unwrap();
        for kind in [crate::cam::stock_spec::StockForm::Rect, crate::cam::stock_spec::StockForm::Round] {
            let mut d = crate::ui::stock_dialog::StockDialog::open(&s, part);
            d.spec.form = kind;
            s.stock_dialog = Some(d);
            done("stock", without_tooltip(|ctx| crate::ui::stock_dialog::show(ctx, &mut s)), &mut all);
        }
        s.stock_dialog = None;
        for kind in crate::cad::shapes::ShapeKind::ALL {
            s.shapes.open(kind);
            done("shape", without_tooltip(|ctx| drop(crate::ui::shape_window::show(ctx, &mut s, false))), &mut all);
        }
        s.shapes.open = false;
        crate::ui::own_materials::open(&mut s, crate::ui::own_materials::For::Workpiece, crate::cam::tool_library::Material::default());
        done("own material", without_tooltip(|ctx| crate::ui::own_materials::show(ctx, &mut s)), &mut all);
        s.own_materials = None;
        s.arrange.open = true;
        // (It reads the model in the background: wait for it, the test must
        // not end in the middle of that.)
        let ctx = eframe::egui::Context::default();
        for k in 0..600 {
            let _ = ctx.run(Default::default(), |ctx| drop(crate::ui::arrange::show(ctx, &mut s, false)));
            if k > 0 && !s.arrange.busy() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(50));
        }
        done("arrange", without_tooltip(|ctx| drop(crate::ui::arrange::show(ctx, &mut s, false))), &mut all);
        s.arrange.open = false;
        (s.confirm_rerecognize, s.confirm_remove_model) = (true, true);
        done("question", without_tooltip(|ctx| crate::ui::error_modal::show_rerecognize_confirm(ctx, &mut s)), &mut all);
        done("question", without_tooltip(|ctx| crate::ui::error_modal::show_remove_model_confirm(ctx, &mut s)), &mut all);
        for p in [MachineProcess::Plasma, MachineProcess::Laser] {
            s.cam.tool_library.machine.process = p;
            s.plasma_copies_open = true;
            done("copies", without_tooltip(|ctx| crate::ui::plasma_copies::show(ctx, &mut s)), &mut all);
            s.plasma_nest.open = true;
            done("nest", without_tooltip(|ctx| drop(crate::ui::plasma_nest::show(ctx, &mut s, false))), &mut all);
        }
        s.updater.open = true;
        done("update", without_tooltip(|ctx| crate::ui::update_window::show(ctx, &mut s)), &mut all);
        all.sort();
        all.dedup();
        assert!(all.is_empty(), "{all:#?}");
    }
    /// The windows that open from the ribbon: drawing, text, chuck, tool
    /// import.
    #[test]
    fn every_control_of_the_ribbon_windows_has_a_tooltip() {
        use crate::app::drawing::DrawingUse;
        use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryConfig};
        let mut all = Vec::new();
        let mut s = loaded();
        for what in DrawingUse::ALL {
            s.open_drawing(std::path::Path::new("testdata/vorlagen/schild.svg"), what).unwrap();
            done("drawing", without_tooltip(|ctx| drop(crate::ui::template_window::show(ctx, &mut s, false))), &mut all);
            s.template_dialog = None;
            if s.open_text(what).is_ok() {
                done("text", without_tooltip(|ctx| drop(crate::ui::template_window::show(ctx, &mut s, false))), &mut all);
            }
            s.template_dialog = None;
        }
        for chuck in [false, true] {
            let axis = glam::DVec3::X;
            let chuck = chuck.then(|| crate::cam::machine_kinematics::RotaryChuck::at_start((100.0, 80.0, 30.0), axis, s.cam.table_size()));
            s.cam.tool_library.machine.kinematics.rotary = RotaryConfig::Configured(RotaryAxis { name: RotaryAxisName::A, axis_machine: axis, limits_deg: None, center_wcs: None, reversed: false, chuck });
            done("chuck", without_tooltip(|ctx| { eframe::egui::CentralPanel::default().show(ctx, |ui| crate::ui::chuck_menu::menu(ui, &mut s)); }), &mut all);
        }
        let file = crate::cam::tool_library::FusionFile { tools: s.cam.tool_library.tools[..6].to_vec(), holders: 2, ..Default::default() };
        s.tool_table.import = Some(crate::ui::tool_table::ImportState::new("tools.json".into(), file));
        done("tool import", without_tooltip(|ctx| crate::ui::tool_table::show_import(ctx, &mut s)), &mut all);
        all.sort();
        all.dedup();
        assert!(all.is_empty(), "{all:#?}");
    }

    /// Every row of the operation window has its text in both languages.
    #[test]
    fn every_row_of_the_operation_window_has_a_text() {
        use crate::i18n::{table, Lang};
        let src = include_str!("op_window.rs");
        let keys: Vec<&str> = ["row(ui, \"", "info(ui, \""].iter().flat_map(|pat| src.split(pat).skip(1)).map(|s| &s[..s.find('"').unwrap()]).collect();
        assert!(keys.len() > 80, "{}", keys.len());
        for lang in Lang::BUILT_IN {
            for k in &keys {
                let has = |end: &str| table(lang).get(format!("{k}{end}").as_str()).is_some_and(|t| t.len() > 10);
                assert!(has("_tip") || has("_hint"), "{k}: no tooltip in lang/{}.toml", lang.code());
            }
        }
    }

    /// Ribbon, browser, simulation card, command search and the questions.
    #[test]
    fn every_control_of_the_main_window_has_a_tooltip() {
        use crate::app::state::{BrowserTab, Question, RibbonTab};
        use super::{Rect, egui::{pos2, vec2}};
        let mut all = Vec::new();
        let mut s = loaded();
        let area = Rect::from_min_size(pos2(0.0, 0.0), vec2(2400.0, 5400.0));
        let bb = s.document.as_ref().unwrap().bounding_box;
        let mut doc = s.document.take().unwrap();
        s.cam_engine.run_recognition(&mut doc).unwrap();
        s.document = Some(doc);
        s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bb, true).unwrap();
        for p in [MachineProcess::Milling, MachineProcess::Plasma, MachineProcess::Laser] {
            s.cam.tool_library.machine.process = p;
            for tab in RibbonTab::ALL {
                s.ribbon_tab = tab;
                let (title, top) = (Rect::from_min_size(pos2(0.0, 0.0), vec2(2400.0, 36.0)), Rect::from_min_size(pos2(0.0, 40.0), vec2(2400.0, 130.0)));
                done(&format!("ribbon {p:?} {tab:?}"), without_tooltip(|ctx| drop(crate::ui::toolbar::show(ctx, &mut s, false, title, top, area))), &mut all);
            }
        }
        s.cam.tool_library.machine.process = MachineProcess::Milling;
        let card = Rect::from_min_size(pos2(10.0, 10.0), vec2(600.0, 2900.0));
        for tab in BrowserTab::ALL {
            s.browser_tab = tab;
            done(&format!("browser {tab:?}"), without_tooltip(|ctx| crate::ui::model_tree::show(ctx, &mut s, card, 2900.0, area)), &mut all);
        }
        let card = Rect::from_min_size(pos2(10.0, 400.0), vec2(1400.0, 160.0));
        done("simulation", without_tooltip(|ctx| crate::ui::cam_panel::show(ctx, &mut s, card, area)), &mut all);
        s.command_search.open();
        done("command search", without_tooltip(|ctx| { crate::ui::command_search::show(ctx, &mut s, false); }), &mut all);
        s.command_search.open = false;
        s.question = Some(Question::ReloadModel);
        done("question", without_tooltip(|ctx| crate::ui::error_modal::show_question(ctx, &mut s)), &mut all);
        s.question = Some(Question::OtherModel("testdata/feature_gallery.step".into()));
        done("question", without_tooltip(|ctx| crate::ui::error_modal::show_question(ctx, &mut s)), &mut all);
        s.question = None;
        s.confirm_delete_clamping = Some(0);
        done("question", without_tooltip(|ctx| crate::ui::error_modal::show_delete_setup_confirm(ctx, &mut s)), &mut all);
        s.confirm_delete_clamping = None;
        s.mount_offer = Some(crate::app::state::MountOffer { clamp_len: 20.0, auto_plan: false });
        done("question", without_tooltip(|ctx| { crate::ui::error_modal::show_mount_offer(ctx, &mut s); }), &mut all);
        all.sort();
        all.dedup();
        assert!(all.is_empty(), "{all:#?}");
    }
}

//! Ribbon Vorbereiten → Futter (2026-12-06): a split tile — a click on the
//! tile puts the three-jaw chuck on the table or takes it off, the ▾ part
//! opens its settings: model file, measures, position (with „Ausrichten“),
//! clamping length / end and „Auf A-Achse spannen“. Writes the machine data
//! (library + engine), shows the chuck at once and saves the library.

use crate::i18n::units::UnitField;
use eframe::egui::{self, Rect, Vec2};

use crate::app::state::AppState;
use crate::cam::machine_kinematics::{RotaryChuck, RotaryConfig};
use crate::ui::chrome::{self, IconKind};

/// Size of the ▾ part in the lower right corner of the tile [px].
const ARROW: Vec2 = Vec2::new(22.0, 24.0);

/// The ▾ part of the tile. 2027-01-01: it was the right third over the whole
/// height, a click beside the icon opened the menu instead of switching.
fn arrow_part(tile: Rect) -> Rect {
    Rect::from_min_max(tile.max - ARROW, tile.max)
}

fn chuck(state: &AppState) -> Option<RotaryChuck> {
    match state.cam.tool_library.machine.kinematics.rotary {
        RotaryConfig::Configured(a) => a.chuck,
        _ => None,
    }
}

/// Write `c` into the machine data, show it, save.
fn set_chuck(state: &mut AppState, c: Option<RotaryChuck>) {
    for kin in [&mut state.cam.tool_library.machine.kinematics, &mut state.cam_engine.machine_kinematics] {
        if let RotaryConfig::Configured(a) = &mut kin.rotary {
            a.chuck = c;
        }
    }
    if c.is_some_and(|c| c.on_table) {
        let _ = state.cam.add_machine_table(&mut state.scene);
    } else {
        state.cam.sync_chuck_object(&mut state.scene);
    }
    state.meshes_dirty = true;
    crate::ui::setup_window::library_changed(state);
    if let Some(m) = state.follow_chuck() {
        state.status = m;
    }
}

/// Turn the rotary axis by `steps` × 90° about Z: new direction and name
/// (A along X, B along Y) in library and engine; the chuck goes to the start
/// position at the table edge (measures and axis height kept);
/// a known axis centre no longer holds.
fn turn_axis(state: &mut AppState, axis: crate::cam::machine_kinematics::RotaryAxis, c: RotaryChuck, steps: i32) {
    use crate::cam::machine_kinematics::{axis_name_for, axis_turned_90};
    let u = axis_turned_90(axis.axis_machine, steps);
    let mut nc = RotaryChuck::at_start((c.chuck_d, c.body_len, c.jaw_len), u, state.cam.table_size());
    (nc.axis_height, nc.on_table) = (c.axis_height, c.on_table);
    for kin in [&mut state.cam.tool_library.machine.kinematics, &mut state.cam_engine.machine_kinematics] {
        if let RotaryConfig::Configured(a) = &mut kin.rotary {
            a.axis_machine = u;
            a.name = axis_name_for(u);
            a.center_wcs = None;
            a.chuck = Some(nc);
        }
    }
    state.view_a_deg = 0.0;
    set_chuck(state, Some(nc));
    state.status = t!(
        "chuck_menu.axis_turned",
        dir = crate::cam::machine_kinematics::axis_dir_label(u),
        axis = axis_name_for(u).label()
    );
}

/// Takes over what the menu changed against `before` (chuck, model file):
/// another model may have the same measures (three or four jaws).
pub(crate) fn apply(state: &mut AppState, c: RotaryChuck, before: (RotaryChuck, String)) {
    if c != before.0 || state.cam.tool_library.machine.chuck_step != before.1 {
        set_chuck(state, Some(c));
    }
}

fn dims_for(own: &str) -> Result<(f64, f64, f64), String> {
    let path = crate::cam::machine::chuck_step_path(own).ok_or(t!("chuck_menu.step_not_found"))?;
    crate::cam::machine::chuck_dims_from_model(&path)
}

/// The tile and its menu.
pub fn section(ui: &mut egui::Ui, group: Rect, x: &mut f32, title: &str, state: &mut AppState) {
    let open_key = egui::Id::new("chuck_menu_open");
    let c = chuck(state);
    let on = c.is_some_and(|c| c.on_table);
    let label = if on { t!("chuck_menu.chuck_on") } else { t!("chuck_menu.chuck_off") };
    let (clicked, tile) = chrome::ribbon_dropdown_section(
        ui,
        group,
        x,
        title,
        IconKind::Machine,
        Some("fixtures"),
        label,
        t!("chuck_menu.tile_hint"),
    );
    if on {
        ui.painter().rect_stroke(
            tile.shrink(1.0),
            egui::CornerRadius::same(4),
            egui::Stroke::new(1.5_f32, crate::ui::theme::tokens().accent),
            egui::StrokeKind::Inside,
        );
    }
    // The pointer on the arrow: its part is framed, so that it shows what the
    // click will do.
    if ui.rect_contains_pointer(arrow_part(tile)) {
        ui.painter().rect_stroke(
            arrow_part(tile).shrink(3.0),
            egui::CornerRadius::same(3),
            egui::Stroke::new(1.0_f32, crate::ui::theme::tokens().text_dim),
            egui::StrokeKind::Inside,
        );
    }
    let mut open = ui.ctx().memory(|m| m.data.get_temp::<bool>(open_key)).unwrap_or(false);
    if clicked {
        let at = ui.ctx().input(|i| i.pointer.interact_pos()).unwrap_or(tile.center());
        let arrow = arrow_part(tile).contains(at) || c.is_none();
        if arrow {
            open = !open;
        } else if let Some(mut k) = c {
            k.on_table = !k.on_table;
            set_chuck(state, Some(k));
            state.status = if k.on_table { t!("chuck_menu.on_table").into() } else { t!("chuck_menu.removed").into() };
        }
    }
    if open {
        let area = egui::Area::new(open_key)
            .order(egui::Order::Foreground)
            .fixed_pos(tile.left_bottom() + Vec2::new(0.0, 2.0))
            .show(ui.ctx(), |ui| {
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    ui.set_min_width(330.0);
                    menu(ui, state);
                });
            });
        // Any button pressed outside the panel and the tile closes it — also
        // over the viewport or a browser card (other areas: is_pointer_over_area
        // kept it open there).
        let pressed_at = ui.ctx().input(|i| if i.pointer.any_pressed() { i.pointer.press_origin() } else { None });
        if pressed_at.is_some_and(|p| !area.response.rect.contains(p) && !tile.contains(p)) && !clicked {
            open = false;
        }
    }
    ui.ctx().memory_mut(|m| m.data.insert_temp(open_key, open));
}

fn num(ui: &mut egui::Ui, label: &str, v: &mut f64, tip: &str) -> bool {
    ui.horizontal(|ui| {
        ui.label(label).on_hover_text(tip);
        ui.add(egui::DragValue::new(v).speed(0.5).unit(" mm")).on_hover_text(tip).changed()
    })
    .inner
}

pub(crate) fn menu(ui: &mut egui::Ui, state: &mut AppState) {
    let RotaryConfig::Configured(axis) = state.cam.tool_library.machine.kinematics.rotary else {
        ui.label(t!("chuck_menu.no_rotary"));
        ui.label(egui::RichText::new(t!("chuck_menu.no_rotary_hint")).small().weak());
        return;
    };
    let Some(mut c) = axis.chuck else {
        if ui.button(t!("chuck_menu.add_chuck")).on_hover_text(t!("chuck_menu.add_chuck_tip")).clicked() {
            match dims_for(&state.cam.tool_library.machine.chuck_step) {
                Ok(d) => set_chuck(state, Some(RotaryChuck::at_start(d, axis.axis_machine.normalize(), state.cam.table_size()))),
                Err(e) => state.status = e,
            }
        }
        return;
    };
    let before = (c, state.cam.tool_library.machine.chuck_step.clone());
    ui.checkbox(&mut c.on_table, t!("chuck_menu.on_table")).on_hover_text(t!("chuck_menu.on_table_tip"));
    ui.separator();
    // Model file.
    ui.label(egui::RichText::new(t!("chuck_menu.model")).strong());
    ui.horizontal(|ui| {
        let own = state.cam.tool_library.machine.chuck_step.clone();
        let shown = if own.is_empty() {
            t!("chuck_menu.default_model").to_string()
        } else {
            std::path::Path::new(&own).file_name().map_or(own.clone(), |n| n.to_string_lossy().into_owned())
        };
        ui.label(egui::RichText::new(shown).small());
        if ui.button(t!("chuck_menu.file")).on_hover_text(t!("chuck_menu.file_tip")).clicked() {
            if let Some(p) = crate::ui::dialogs::pick_fixture_file() {
                let own = p.to_string_lossy().into_owned();
                match dims_for(&own) {
                    Ok((d, l, j)) => {
                        state.cam.tool_library.machine.chuck_step = own;
                        (c.chuck_d, c.body_len, c.jaw_len) = (d, l, j);
                    }
                    Err(e) => state.status = e,
                }
            }
        }
        if !own.is_empty() && ui.button(t!("chuck_menu.default")).on_hover_text(t!("chuck_menu.default_tip")).clicked() {
            state.cam.tool_library.machine.chuck_step.clear();
            if let Ok((d, l, j)) = dims_for("") {
                (c.chuck_d, c.body_len, c.jaw_len) = (d, l, j);
            }
        }
    });
    num(ui, t!("chuck_menu.chuck_dia"), &mut c.chuck_d, t!("chuck_menu.chuck_dia_tip"));
    num(ui, t!("chuck_menu.body_len"), &mut c.body_len, t!("chuck_menu.body_len_tip"));
    num(ui, t!("chuck_menu.jaw_len"), &mut c.jaw_len, t!("chuck_menu.jaw_len_tip"));
    ui.separator();
    // Position.
    ui.label(egui::RichText::new(t!("chuck_menu.position")).strong());
    let mut turn = 0;
    ui.horizontal(|ui| {
        let free = state.cam.rotary_mount.is_none();
        ui.label(t!("chuck_menu.axis_dir")).on_hover_text(t!("chuck_menu.axis_dir_tip"));
        let tip = if free { t!("chuck_menu.axis_dir_tip") } else { t!("chuck_menu.axis_dir_clamped") };
        if ui.add_enabled(free, egui::Button::new("⟲ 90°")).on_hover_text(tip).on_disabled_hover_text(tip).clicked() {
            turn = 1;
        }
        ui.label(egui::RichText::new(crate::cam::machine_kinematics::axis_dir_label(axis.axis_machine)).strong());
        if ui.add_enabled(free, egui::Button::new("⟳ 90°")).on_hover_text(tip).on_disabled_hover_text(tip).clicked() {
            turn = -1;
        }
    });
    if turn != 0 {
        turn_axis(state, axis, c, turn);
        return;
    }
    num(ui, t!("chuck_menu.axis_height"), &mut c.axis_height, t!("chuck_menu.axis_height_tip"));
    num(ui, t!("chuck_menu.axis_cross"), &mut c.axis_cross, t!("chuck_menu.axis_cross_tip"));
    num(ui, t!("chuck_menu.face_pos"), &mut c.face_pos, t!("chuck_menu.face_pos_tip"));
    ui.horizontal(|ui| {
        let on = state.chuck_align;
        if ui.button(if on { t!("chuck_menu.align_stop") } else { t!("chuck_menu.align_gizmo") }).on_hover_text(t!("chuck_menu.align_tip")).clicked() {
            state.chuck_align = !on;
            if !on {
                let _ = state.cam.add_machine_table(&mut state.scene);
                state.meshes_dirty = true;
            }
        }
    });
    ui.separator();
    // Clamping.
    ui.label(egui::RichText::new(t!("chuck_menu.clamp_part")).strong());
    ui.horizontal(|ui| {
        ui.label(t!("chuck_menu.clamp_len")).on_hover_text(t!("chuck_menu.clamp_len_tip"));
        ui.add(egui::DragValue::new(&mut state.mount_clamp_len).range(0.0..=500.0).speed(0.5).unit(" mm")).on_hover_text(t!("chuck_menu.clamp_len_tip"));
        ui.checkbox(&mut state.mount_flip, t!("chuck_menu.other_end")).on_hover_text(t!("chuck_menu.other_end_tip"));
    });
    apply(state, c, before);
    if ui.button(t!("chuck_menu.mount_a")).on_hover_text(t!("chuck_menu.mount_a_tip")).clicked() {
        match crate::app::part_pose::mount_on_rotary_pose(state, state.mount_clamp_len, state.mount_flip) {
            Ok((change, mount)) => {
                state.request_mount(change, mount, |_| crate::app::commands::Answer::Ask);
            }
            Err(e) => {
                state.status = t!("chuck_menu.mount_a_status", e = &e);
                state.error = Some(t!("chuck_menu.mount_a_failed", e = &e));
                state.show_error_modal = true;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName};
    use eframe::egui::{pos2, vec2, Event, Modifiers, PointerButton, Pos2};

    /// What a click on the ribbon at `at` does: 'x' the chuck goes off the
    /// table, 'm' its menu opens, '.' nothing.
    fn click(s: &mut AppState, at: Pos2) -> char {
        let mut c = chuck(s).unwrap();
        c.on_table = true;
        set_chuck(s, Some(c));
        let ctx = egui::Context::default();
        let button = |pressed| Event::PointerButton { pos: at, button: PointerButton::Primary, pressed, modifiers: Modifiers::NONE };
        for (i, events) in [vec![], vec![], vec![Event::PointerMoved(at)], vec![button(true)], vec![button(false)], vec![]].into_iter().enumerate() {
            let screen = Rect::from_min_size(Pos2::ZERO, vec2(2400.0, 1200.0));
            let input = egui::RawInput { screen_rect: Some(screen), time: Some(i as f64 * 0.05), events, ..Default::default() };
            let _ = ctx.run(input, |ctx| {
                let (title, top) = (Rect::from_min_size(Pos2::ZERO, vec2(2400.0, 36.0)), Rect::from_min_size(pos2(0.0, 40.0), vec2(2400.0, crate::ui::theme::metrics::RIBBON)));
                drop(crate::ui::toolbar::show(ctx, s, false, title, top, screen));
            });
        }
        let open = ctx.memory(|m| m.data.get_temp::<bool>(egui::Id::new("chuck_menu_open"))).unwrap_or(false);
        match (open, chuck(s).unwrap().on_table) {
            (true, _) => 'm',
            (false, false) => 'x',
            (false, true) => '.',
        }
    }

    #[test]
    fn a_click_on_the_chuck_tile_switches_it_and_only_its_arrow_opens_the_menu() {
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        s.ribbon_tab = crate::app::state::RibbonTab::Vorbereiten;
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: glam::DVec3::X,
            limits_deg: None,
            center_wcs: None,
            reversed: false,
            chuck: Some(RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true }),
        });
        s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
        // The tile on the ribbon: the first place that switches the chuck.
        let y = 100.0;
        let left = (0..600).map(|i| 4.0 * i as f32).find(|x| click(&mut s, pos2(*x, y)) != '.').expect("the tile");
        let top = (0..60).map(|i| 40.0 + 2.0 * i as f32).find(|y| click(&mut s, pos2(left + 30.0, *y)) != '.').expect("the tile");
        let rows: Vec<String> = [4.0, 16.0, 28.0, 42.0, 54.0].iter().map(|dy| [4.0, 20.0, 36.0, 50.0, 58.0].iter().map(|dx| click(&mut s, pos2(left + dx, top + dy))).collect()).collect();
        assert_eq!(rows, ["xxxxx", "xxxxx", "xxxxx", "xxxmm", "xxxmm"], "{left} {top}");
    }
}

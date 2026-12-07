//! Ribbon Vorbereiten → Futter (2026-12-06): a split tile — a click on the
//! tile puts the three-jaw chuck on the table or takes it off, the ▾ part
//! opens its settings: model file, measures, position (with „Ausrichten“),
//! clamping length / end and „Auf A-Achse spannen“. Writes the machine data
//! (library + engine), shows the chuck at once and saves the library.

use eframe::egui::{self, Rect, Vec2};

use crate::app::state::AppState;
use crate::cam::machine_kinematics::{RotaryChuck, RotaryConfig};
use crate::ui::chrome::{self, IconKind};

/// Width of the ▾ part of the tile (from its right edge) [px].
const ARROW_W: f32 = 22.0;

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
}

fn dims_for(own: &str) -> Result<(f64, f64, f64), String> {
    let path = crate::cam::machine::chuck_step_path(own).ok_or("Futter-STEP nicht gefunden")?;
    crate::cam::machine::chuck_dims_from_model(&path)
}

/// The tile and its menu.
pub fn section(ui: &mut egui::Ui, group: Rect, x: &mut f32, title: &str, state: &mut AppState) {
    let open_key = egui::Id::new("chuck_menu_open");
    let c = chuck(state);
    let on = c.is_some_and(|c| c.on_table);
    let label = if on { "Futter an" } else { "Futter aus" };
    let (clicked, tile) = chrome::ribbon_dropdown_section(
        ui,
        group,
        x,
        title,
        IconKind::Machine,
        Some("fixtures"),
        label,
        "Klick: Dreibackenfutter auf den Tisch / vom Tisch · ▾: Einstellungen des Futters",
    );
    if on {
        ui.painter().rect_stroke(
            tile.shrink(1.0),
            egui::CornerRadius::same(4),
            egui::Stroke::new(1.5, crate::ui::theme::tokens().accent),
            egui::StrokeKind::Inside,
        );
    }
    let mut open = ui.ctx().memory(|m| m.data.get_temp::<bool>(open_key)).unwrap_or(false);
    if clicked {
        let at = ui.ctx().input(|i| i.pointer.interact_pos()).unwrap_or(tile.center());
        let arrow = at.x >= tile.right() - ARROW_W || c.is_none();
        if arrow {
            open = !open;
        } else if let Some(mut k) = c {
            k.on_table = !k.on_table;
            set_chuck(state, Some(k));
            state.status = if k.on_table { "Futter auf dem Tisch".into() } else { "Futter vom Tisch genommen".into() };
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
        ui.add(egui::DragValue::new(v).speed(0.5).suffix(" mm")).on_hover_text(tip).changed()
    })
    .inner
}

fn menu(ui: &mut egui::Ui, state: &mut AppState) {
    let RotaryConfig::Configured(axis) = state.cam.tool_library.machine.kinematics.rotary else {
        ui.label("Keine Drehachse eingerichtet.");
        ui.label(egui::RichText::new("Setup → Achsen: „3+1“ und A/B/C wählen.").small().weak());
        return;
    };
    let Some(mut c) = axis.chuck else {
        if ui.button("Dreibackenfutter eintragen").on_hover_text("Maße aus dem Futter-Modell, Startlage auf dem Tisch am Rand −X").clicked() {
            match dims_for(&state.cam.tool_library.machine.chuck_step) {
                Ok(d) => set_chuck(state, Some(RotaryChuck::at_start(d, axis.axis_machine.normalize()))),
                Err(e) => state.status = e,
            }
        }
        return;
    };
    let before = c;
    ui.checkbox(&mut c.on_table, "Futter auf dem Tisch");
    ui.separator();
    // Model file.
    ui.label(egui::RichText::new("Modell").strong());
    ui.horizontal(|ui| {
        let own = state.cam.tool_library.machine.chuck_step.clone();
        let shown = if own.is_empty() {
            "Standard (futter_k11_100.step)".to_string()
        } else {
            std::path::Path::new(&own).file_name().map_or(own.clone(), |n| n.to_string_lossy().into_owned())
        };
        ui.label(egui::RichText::new(shown).small());
        if ui.button("Datei…").clicked() {
            if let Some(p) = rfd::FileDialog::new().add_filter("STEP", &["step", "stp"]).pick_file() {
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
        if !own.is_empty() && ui.button("Standard").clicked() {
            state.cam.tool_library.machine.chuck_step.clear();
            if let Ok((d, l, j)) = dims_for("") {
                (c.chuck_d, c.body_len, c.jaw_len) = (d, l, j);
            }
        }
    });
    num(ui, "Futter-Ø", &mut c.chuck_d, "Außendurchmesser (auch Hülle der Backen)");
    num(ui, "Futterlänge", &mut c.body_len, "Futterkörper hinter der Planfläche");
    num(ui, "Backenüberstand", &mut c.jaw_len, "So weit ragen die Backen vor die Planfläche");
    ui.separator();
    // Position.
    ui.label(egui::RichText::new("Lage auf dem Tisch").strong());
    let mut placed = false;
    placed |= num(ui, "Achshöhe über Tisch", &mut c.axis_height, "Achsmitte über der Tischoberseite");
    placed |= num(ui, "Lage quer zur Achse", &mut c.axis_cross, "Von der Tischmitte, quer zur Achse");
    placed |= num(ui, "Futter-Planfläche", &mut c.face_pos, "Entlang der Achse, von der Tischmitte");
    if placed {
        c.aligned = true;
    }
    ui.horizontal(|ui| {
        let on = state.chuck_align;
        if ui.button(if on { "Ausrichten beenden" } else { "Mit Gizmo ausrichten" }).clicked() {
            state.chuck_align = !on;
            if !on {
                let _ = state.cam.add_machine_table(&mut state.scene);
                state.meshes_dirty = true;
            }
        }
        ui.label(
            egui::RichText::new(if c.aligned { "ausgerichtet" } else { "noch nicht ausgerichtet" })
                .small()
                .weak(),
        );
    });
    ui.separator();
    // Clamping.
    ui.label(egui::RichText::new("Werkstück spannen").strong());
    ui.horizontal(|ui| {
        ui.label("Einspannlänge");
        ui.add(egui::DragValue::new(&mut state.mount_clamp_len).range(0.0..=500.0).speed(0.5).suffix(" mm"));
        ui.checkbox(&mut state.mount_flip, "anderes Ende");
    });
    if c != before {
        set_chuck(state, Some(c));
    }
    if ui.button("Auf A-Achse spannen").clicked() {
        match crate::app::part_pose::mount_on_rotary_pose(state, state.mount_clamp_len, state.mount_flip) {
            Ok((change, mount)) => {
                let mut d = crate::app::commands::NativeDialogs;
                if state.request_repose(change, |q| crate::app::commands::FileDialogs::confirm(&mut d, q)) {
                    state.pending_mount = Some(mount);
                }
            }
            Err(e) => {
                state.status = format!("Auf A-Achse: {e}");
                state.error = Some(format!("Auf A-Achse spannen nicht möglich: {e}"));
                state.show_error_modal = true;
            }
        }
    }
}

//! Window „Eigene Werkstoffe“: work materials the user makes, each from one of
//! the catalogue. Kept in the tool table's file.

use crate::app::state::AppState;
use crate::cam::tool_library::{MachineClass, Material, ToolWork};
use crate::cam::work_material::{self, IsoGroup, MaterialGroup, OwnMaterial};
use crate::i18n::units::UnitField;
use crate::ui::tips::Tip as _;
use eframe::egui;

/// What the saved material is taken for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum For {
    /// The open stock dialog.
    Stock,
    /// The tool in the tool table's editor.
    Tool,
    /// The stock at once (list in the title bar).
    Workpiece,
    /// The tree of the tool table: nothing but the material itself.
    Table,
}

#[derive(Debug, Clone)]
pub struct OwnMaterials {
    pub target: For,
    pub draft: OwnMaterial,
    /// Not saved yet: the values follow the material it is like.
    pub fresh: bool,
    pub confirm_delete: bool,
    pub error: Option<String>,
}

fn fresh(state: &AppState, like: Material) -> OwnMaterial {
    OwnMaterial::like(like, state.cam.tool_library.machine.class() == MachineClass::Hobby)
}

/// Opens the window: at `current` when that is an own one, else at a new one
/// made from it.
pub fn open(state: &mut AppState, target: For, current: Material) {
    let own = current.own();
    state.own_materials = Some(OwnMaterials {
        target,
        fresh: own.is_none(),
        draft: own.unwrap_or_else(|| fresh(state, current)),
        confirm_delete: false,
        error: None,
    });
}

/// Saves the draft and uses it for what the window was opened for. Operations
/// of a part of this material are calculated again.
fn save(state: &mut AppState, w: &OwnMaterials) -> Result<(), String> {
    let mut own = w.draft.clone();
    own.name = own.name.trim().to_string();
    let material = state.cam.tool_library.put_own_material(own)?;
    if let Err(e) = state.cam.save_tool_library() {
        return Err(t!("tool_table.not_saved", error = e));
    }
    let mut n = 0;
    if state.cam.library_material == material {
        n = state.undoable(crate::i18n::tr("toolbar.title_material_undo"), |s| s.recalc_for_material());
    }
    match w.target {
        For::Stock => {
            if let Some(d) = state.stock_dialog.as_mut() {
                d.material = material;
            }
        }
        For::Tool => state.tool_table.edit_work = material.own_id().map_or(ToolWork::Any, ToolWork::Own),
        For::Table => {}
        For::Workpiece => {
            if state.cam.library_material != material {
                n = state.undoable(crate::i18n::tr("toolbar.title_material_undo"), |s| s.set_workpiece_material(material));
            }
        }
    }
    state.status = t!("own_material.saved", name = material.label(), n = n);
    Ok(())
}

fn delete(state: &mut AppState, id: u64) -> Result<(), String> {
    let used = |m: Material| m.own_id() == Some(id);
    if used(state.cam.library_material) || state.stock_dialog.as_ref().is_some_and(|d| used(d.material)) {
        return Err(t!("own_material.in_use").into());
    }
    let name = Material::Own(id).label();
    let n = state.cam.tool_library.remove_own_material(id);
    if state.tool_table.edit_work == ToolWork::Own(id) {
        state.tool_table.edit_work = ToolWork::Any;
    }
    if let Err(e) = state.cam.save_tool_library() {
        return Err(t!("tool_table.not_saved", error = e));
    }
    state.status = t!("own_material.deleted", name = name, n = n);
    Ok(())
}

pub fn show(ctx: &egui::Context, state: &mut AppState) {
    let Some(mut w) = state.own_materials.take() else { return };
    let (mut do_save, mut do_delete, mut close) = (false, false, false);
    let all = work_material::own_materials();
    let modal = egui::Modal::new(egui::Id::new("own_materials")).show(ctx, |ui| {
        ui.set_width(640.0);
        ui.heading(t!("own_material.title"));
        ui.label(egui::RichText::new(t!("own_material.intro")).small().weak());
        ui.separator();
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| {
                ui.set_width(200.0);
                egui::ScrollArea::vertical().id_salt("own_materials_list").max_height(300.0).show(ui, |ui| {
                    if ui.selectable_label(w.fresh, t!("tool_table.new")).tip(t!("own_material.new_tip")).clicked() && !w.fresh {
                        (w.draft, w.fresh) = (fresh(state, w.draft.like), true);
                        (w.confirm_delete, w.error) = (false, None);
                    }
                    for o in &all {
                        if ui.selectable_label(!w.fresh && w.draft.id == o.id, &o.name).tip(t!("own_material.pick_tip")).clicked() {
                            (w.draft, w.fresh) = (o.clone(), false);
                            (w.confirm_delete, w.error) = (false, None);
                        }
                    }
                });
            });
            ui.add_space(6.0);
            let (x, top) = (ui.cursor().left(), ui.cursor().top());
            ui.add_space(6.0);
            let drawn = ui.vertical(|ui| paint_draft(ui, state, &mut w)).response.rect;
            // (A separator here would take the height left on the screen, and
            // the window would grow with every frame.)
            ui.painter().vline(x, top..=drawn.bottom(), ui.visuals().widgets.noninteractive.bg_stroke);
        });
        if let Some(e) = &w.error {
            ui.colored_label(ui.visuals().warn_fg_color, e);
        }
        ui.separator();
        ui.horizontal(|ui| {
            do_save = crate::ui::chrome::icon_button(ui, "save", t!("common.save")).tip(t!("own_material.save_tip")).clicked();
            let label = if w.confirm_delete { t!("own_material.delete_really") } else { t!("common.delete") };
            do_delete = crate::ui::chrome::icon_button_enabled(ui, !w.fresh, "op_remove", label).tip(t!("own_material.delete_tip")).clicked();
            close = crate::ui::chrome::icon_button(ui, "close", t!("common.close")).clicked();
        });
    });
    if do_save {
        match save(state, &w) {
            Ok(()) => return,
            Err(e) => w.error = Some(e),
        }
    } else if do_delete && !w.confirm_delete {
        w.confirm_delete = true;
    } else if do_delete {
        w.confirm_delete = false;
        match delete(state, w.draft.id) {
            Ok(()) => (w.draft, w.fresh, w.error) = (fresh(state, w.draft.like), true, None),
            Err(e) => w.error = Some(e),
        }
    }
    if !(close || modal.should_close()) {
        state.own_materials = Some(w);
    }
}

fn paint_draft(ui: &mut egui::Ui, state: &AppState, w: &mut OwnMaterials) {
    egui::Grid::new("own_material_values").num_columns(2).spacing([12.0, 6.0]).show(ui, |ui| {
        ui.label(t!("tool_table.name")).tip(t!("own_material.name_tip"));
        ui.add(egui::TextEdit::singleline(&mut w.draft.name).hint_text(t!("own_material.name_example")).desired_width(240.0)).tip(t!("own_material.name_tip"));
        ui.end_row();

        ui.label(t!("own_material.like")).on_hover_text(t!("own_material.like_hint"));
        let before = w.draft.like;
        egui::ComboBox::from_id_salt("own_material_like")
            .selected_text(before.label())
            .width(240.0)
            .height(360.0)
            .show_ui(ui, |ui| {
                for g in MaterialGroup::ALL {
                    ui.label(egui::RichText::new(g.label()).strong().small());
                    for m in Material::ALL.into_iter().filter(|m| m.group() == g) {
                        ui.selectable_value(&mut w.draft.like, m, format!("  {}", m.label()));
                    }
                }
            })
            .response
            .on_hover_text(t!("own_material.like_hint"));
        ui.end_row();
        if w.draft.like != before && w.fresh {
            let name = std::mem::take(&mut w.draft.name);
            w.draft = OwnMaterial { name, ..fresh(state, w.draft.like) };
        }

        let d = &mut w.draft;
        let mut row = |label: &str, hint: &str, field: egui::DragValue<'_>| {
            ui.label(label).on_hover_text(hint);
            ui.add(field).on_hover_text(hint);
            ui.end_row();
        };
        row(t!("own_material.vc"), t!("own_material.vc_hint"), egui::DragValue::new(&mut d.vc).range(1.0..=2000.0).speed(1.0).unit(" m/min"));
        row(t!("own_material.fz"), t!("own_material.fz_hint"), egui::DragValue::new(&mut d.fz6).range(0.001..=1.0).speed(0.001).max_decimals(4).unit(" mm"));
        row(t!("own_material.vc_drill"), t!("own_material.vc_drill_hint"), egui::DragValue::new(&mut d.vc_drill).range(1.0..=1000.0).speed(1.0).unit(" m/min"));
        row(t!("own_material.f_rev"), t!("own_material.f_rev_hint"), egui::DragValue::new(&mut d.f_rev).range(0.005..=2.0).speed(0.005).max_decimals(3).unit(" mm"));
        // Wood, plastics and composites have no cutting force in the tables.
        if d.like.iso() != IsoGroup::O {
            row("kc1.1", t!("own_material.kc_hint"), egui::DragValue::new(&mut d.kc1).range(0.0..=10_000.0).speed(10.0).suffix(" N/mm²"));
            row("mc", t!("own_material.kc_hint"), egui::DragValue::new(&mut d.mc).range(0.0..=0.6).speed(0.01).max_decimals(3));
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 2026-12-31: a material of one's own: cuts with its values, groups tools,
    /// is kept in the file and travels with a project.
    #[test]
    fn a_material_of_ones_own() {
        let mut s = AppState::new();
        s.cam.tool_library = Default::default();
        let mill = s.cam.tool_library.tools.iter().find(|t| t.kind == crate::cam::tool::ToolKind::EndMill && t.diameter == 6.0).unwrap().clone();
        open(&mut s, For::Workpiece, Material::Aluminum);
        let mut w = s.own_materials.clone().unwrap();
        assert!(w.fresh);
        assert!(save(&mut s, &w).is_err(), "no name");
        // Untouched it cuts and drills as the one it is like.
        w.draft.name = " AlZn5 Platte ".into();
        save(&mut s, &w).unwrap();
        let own = s.cam.library_material;
        assert_eq!((own.label(), own.group()), ("AlZn5 Platte", Material::Aluminum.group()));
        let lib = &s.cam.tool_library;
        let drill = lib.tools.iter().find(|t| t.kind == crate::cam::tool::ToolKind::Drill).unwrap().clone();
        for t in [&mill, &drill] {
            assert_eq!(lib.derive_cuts(t, own), lib.derive_cuts(t, Material::Aluminum), "{}", t.name);
        }
        // The same name twice: refused.
        let twice = OwnMaterials { draft: OwnMaterial { name: "alzn5 platte".into(), ..fresh(&s, Material::C45) }, ..w.clone() };
        assert!(save(&mut s, &twice).is_err());
        // A metal without its cutting force: the load could not be judged.
        let mut bad = w.clone();
        bad.draft.kc1 = 0.0;
        assert!(save(&mut s, &bad).is_err());

        // Changed: an operation of the part follows, its values are new.
        let mut op = crate::cam::operations::defaults_for_kind(crate::scene::object_id::OperationId(7), crate::scene::object_id::FeatureId(1), crate::cam::OperationKind::PocketMilling);
        s.cam.sync_tools_from_library(&mut s.scene).unwrap();
        op.tool_id = Some(crate::scene::object_id::ToolId(mill.number.into()));
        s.cam_engine.operations.push(op);
        s.recalc_for_material();
        let before = s.cam_engine.operations[0].feed_rate;
        w.draft.id = own.own_id().unwrap();
        w.draft.fz6 *= 0.5;
        w.fresh = false;
        save(&mut s, &w).unwrap();
        assert_eq!(s.cam.library_material, own);
        let after = s.cam_engine.operations[0].feed_rate;
        assert!((after / before - 0.5).abs() < 0.02, "{before} → {after}");
        assert!(delete(&mut s, w.draft.id).is_err(), "the part is of it");

        // A tool meant for it; both in the file.
        s.cam.tool_library.find_mut(mill.number).unwrap().work = Some(ToolWork::Own(w.draft.id));
        assert_eq!(s.cam.tool_library.find(mill.number).unwrap().work_material().label(), "AlZn5 Platte");
        assert!(ToolWork::list().contains(&ToolWork::Own(w.draft.id)));
        let dir = tempfile::tempdir().unwrap();
        s.cam.tool_library.save_to_path(&dir.path().join("t.json")).unwrap();
        let back = crate::cam::tool_library::ToolLibrary::load_from_path(&dir.path().join("t.json")).unwrap();
        assert_eq!(back.own_materials, s.cam.tool_library.own_materials);
        assert_eq!(back.find(mill.number), s.cam.tool_library.find(mill.number));

        // The project carries it; an older program reads the one it is like.
        let p = s.cam.to_project(None, &s.scene);
        let json = serde_json::to_value(&p).unwrap();
        assert_eq!(json["material"], "aluminum");
        assert_eq!(json["own_material"]["name"], "AlZn5 Platte");
        s.cam.library_material = Material::Wood;
        let mut scene = std::mem::take(&mut s.scene);
        s.cam.apply_project(&mut scene, &serde_json::from_value(json).unwrap()).unwrap();
        assert_eq!(s.cam.library_material, own);

        // Not used any more: gone from the lists, its tools stay.
        s.cam.library_material = Material::Wood;
        delete(&mut s, w.draft.id).unwrap();
        assert!(!work_material::own_materials().iter().any(|o| o.id == w.draft.id));
        assert_eq!(s.cam.tool_library.find(mill.number).unwrap().work, None);
    }

    /// The window is painted over the stock dialog and closes when saved.
    #[test]
    fn the_window_opens_and_shows_its_values() {
        let mut s = AppState::new();
        open(&mut s, For::Workpiece, Material::Hardwood);
        let ctx = egui::Context::default();
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 900.0));
        let mut texts = Vec::new();
        for _ in 0..4 {
            let out = ctx.run(egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ctx| show(ctx, &mut s));
            texts.clear();
            fn go(s: &egui::Shape, out: &mut Vec<String>) {
                match s {
                    egui::Shape::Text(t) => out.push(t.galley.text().to_string()),
                    egui::Shape::Vec(v) => v.iter().for_each(|x| go(x, out)),
                    _ => {}
                }
            }
            out.shapes.iter().for_each(|c| go(&c.shape, &mut texts));
        }
        assert!(s.own_materials.is_some());
        for t in [t!("own_material.title"), t!("own_material.vc"), "450 m/min"] {
            assert!(texts.iter().any(|x| x == t), "{t}: {texts:?}");
        }
        // Wood: no cutting force asked for.
        assert!(!texts.iter().any(|x| x == "kc1.1"));
    }
}

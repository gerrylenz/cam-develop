//! Undo / redo of the plan: each action taken back gives the plan as it was
//! (step 1) with the paths it had (step 2), and no operation gets a path
//! that is not its own.

use crate::app::commands::{self, CommandCtx, Dispatch, NativeDialogs};
use crate::app::state::AppState;
use crate::scene::object_id::OperationId;

fn run(s: &mut AppState, id: &str) -> Dispatch {
    commands::run(id, s, &mut CommandCtx::new(&mut NativeDialogs, false))
}

fn planned() -> AppState {
    let step = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step");
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    let (doc, scene) = crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new())
        .import(std::path::Path::new(step), 0.2)
        .expect("import gallery");
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize"), Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model"), Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto"), Dispatch::Ran);
    assert!(s.cam_engine.operations.len() > 3);
    s
}

/// The plan as text: without the selection.
fn plan(s: &AppState) -> String {
    let mut p = s.cam_engine.snapshot();
    (p.selected_feature, p.selected_operation, p.selected_setup) = (None, None, None);
    // (A value, its maps sorted; a line each: a difference shows as one.)
    serde_json::to_string_pretty(&serde_json::to_value(&p).unwrap()).unwrap()
}

/// Every path is held by exactly one operation and is in the session; what
/// has none and had one says so.
fn paths_sound(s: &AppState) {
    let mut seen = std::collections::HashSet::new();
    for o in &s.cam_engine.operations {
        if let Some(t) = o.toolpath_id {
            assert!(s.cam.toolpaths.contains_key(&t), "{} without its path", o.name);
            assert!(seen.insert(t), "{} shares a path", o.name);
        }
    }
    assert_eq!(seen.len(), s.cam.toolpaths.len(), "paths of no operation");
    let ids: std::collections::HashSet<_> = s.cam_engine.operations.iter().map(|o| o.id).collect();
    assert!(s.cam.outdated_ops.iter().all(|id| ids.contains(id)));
}

/// Moves the last operation that may go there before an earlier one.
fn move_one(s: &mut AppState) -> bool {
    let order = s.cam_engine.operation_order.clone();
    for j in (1..order.len()).rev() {
        for i in 0..j {
            s.move_operation_in_order(order[j], Some(order[i]));
            if s.cam_engine.operation_order != order {
                return true;
            }
        }
    }
    false
}

#[test]
fn every_plan_action_is_undone_and_done_again() {
    let mut s = planned();
    let ids: Vec<OperationId> = s.cam_engine.operation_order.clone();
    let feature = s.cam_engine.operation(ids[0]).unwrap().feature_id;
    type Act = Box<dyn Fn(&mut AppState)>;
    let (a, b) = (ids[0], ids[1]);
    let last = *ids.last().unwrap();
    let actions: Vec<(&str, Act)> = vec![
        ("delete", Box::new(move |s| assert!(s.delete_operation(a)))),
        ("delete many", Box::new(move |s| assert_eq!(s.delete_operations(&[a, b]), 2))),
        ("disable", Box::new(move |s| s.enable_operations(&[a, b], false))),
        ("toggle", Box::new(move |s| {
            s.cam_engine.selected_operation = Some(a);
            assert_eq!(run(s, "op.toggle_enabled"), Dispatch::Ran);
        })),
        ("remove", Box::new(move |s| {
            s.cam_engine.selected_operation = Some(b);
            assert_eq!(run(s, "op.remove"), Dispatch::Ran);
        })),
        ("dialog", Box::new(move |s| {
            assert!(s.open_op_dialog(last));
            s.op_dialog.as_mut().unwrap().draft.feed_rate *= 0.5;
            s.close_op_dialog(true);
        })),
        ("add", Box::new(move |s| {
            s.cam_engine.select_feature_only(feature);
            assert_eq!(run(s, "op.add"), Dispatch::Ran);
        })),
        ("setup", Box::new(|s| assert_eq!(run(s, "setup.add"), Dispatch::Ran))),
        ("exclude feature", Box::new(move |s| {
            crate::ui::feature_branch::apply(s, feature, crate::ui::feature_branch::FeatureEdit::Exclude)
        })),
        ("move", Box::new(|s| assert!(move_one(s), "{}", s.status))),
        ("switch strategy", Box::new(|s| {
            use crate::cam::OperationKind as K;
            let pocket = s.cam_engine.operations.iter().find(|o| o.kind == K::PocketMilling).expect("a pocket").id;
            assert!(s.open_op_dialog(pocket));
            crate::app::op_dialog::set_draft_kind(&mut s.op_dialog.as_mut().unwrap().draft, K::ThreeDRoughing);
            assert!(s.apply_op_dialog(), "{}", s.status);
            s.close_op_dialog(false);
            assert!(s.cam_engine.operations.iter().any(|o| o.kind == K::ThreeDRoughing));
        })),
        ("engraving template", Box::new(|s| {
            let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="20mm" viewBox="0 0 40 20">
                <path d="M5 5 H25 V15 H5 Z M8 8 V12 H22 V8 Z" fill="black"/></svg>"#;
            let t = crate::cam::engrave_template::parse_svg(svg).unwrap();
            s.add_engrave_template("O", &t, 30.0, 1.0).unwrap();
        })),
        ("recognize", Box::new(|s| s.rerecognize_features(true))),
        ("auto plan", Box::new(|s| {
            s.rerecognize_features(true);
            assert_eq!(run(s, "plan.auto"), Dispatch::Ran);
        })),
    ];
    for (name, act) in actions {
        s.history.clear();
        let before = plan(&s);
        act(&mut s);
        let after = plan(&s);
        assert_ne!(before, after, "{name} changed nothing");
        let mut n = 0;
        while s.undo_label().is_ok() {
            assert!(s.undo(), "{name}: {}", s.status);
            n += 1;
        }
        assert_eq!(n, if name == "auto plan" { 2 } else { 1 }, "{name}: steps");
        assert_eq!(plan(&s), before, "{name} undone");
        paths_sound(&s);
        while s.redo_label().is_ok() {
            assert!(s.redo());
        }
        assert_eq!(plan(&s), after, "{name} done again");
        paths_sound(&s);
        while s.undo_label().is_ok() {
            s.undo();
        }
        assert_eq!(plan(&s), before, "{name} undone again");
    }
}

fn with_paths() -> AppState {
    let mut s = planned();
    assert_eq!(run(&mut s, "plan.toolpaths"), Dispatch::Ran);
    paths_sound(&s);
    assert!(s.cam.toolpaths.len() > 3);
    s
}

/// Everything the paths of the plan consist of, as text.
fn paths(s: &AppState) -> Vec<String> {
    s.cam_engine
        .operation_order
        .iter()
        .filter_map(|id| s.cam_engine.operation(*id)?.toolpath_id)
        .map(|t| {
            let ok = s.cam.assert_pocket_export_allowed(t, Some(&s.cam_engine));
            let shown = s.cam.toolpath_objects.get(&t).and_then(|o| s.scene.get(*o)).is_some_and(|o| o.toolpath_id == Some(t));
            format!("{shown} {ok:?} {} {}", s.cam.path_side_data(t), serde_json::to_string(&s.cam.toolpaths[&t]).unwrap())
        })
        .collect()
}

/// An operation in the middle of the plan with a path, and its position.
fn middle(s: &AppState) -> (OperationId, usize) {
    let order = &s.cam_engine.operation_order;
    let i = (order.len() / 2..order.len()).find(|i| s.cam_engine.operation(order[*i]).unwrap().toolpath_id.is_some()).unwrap();
    (order[i], i)
}

/// The paths an action removed are there again after it is taken back: the
/// very same, shown, with their release, in the order of the plan.
#[test]
fn undo_brings_the_paths_back() {
    let mut s = with_paths();
    // Making paths is no step of its own.
    assert_eq!(s.undo_label(), Ok(crate::i18n::tr("cmd.plan.auto.label")));
    let (mid, _) = middle(&s);
    let feature = s.cam_engine.operation(mid).unwrap().feature_id;
    let (before, plan_before, played) = (paths(&s), plan(&s), s.cam.toolpath_playback_order().to_vec());
    let reports: std::collections::BTreeSet<_> = s.cam.engagement_reports.keys().map(|i| i.0).collect();
    type Act = Box<dyn Fn(&mut AppState)>;
    let actions: Vec<(&str, Act)> = vec![
        ("delete", Box::new(move |s| assert!(s.delete_operation(mid)))),
        ("disable", Box::new(move |s| s.enable_operations(&[mid], false))),
        ("edit", Box::new(move |s| {
            s.open_op_dialog(mid);
            s.op_dialog.as_mut().unwrap().draft.feed_rate *= 0.5;
            s.close_op_dialog(true);
        })),
        ("move", Box::new(|s| assert!(move_one(s)))),
        ("exclude feature", Box::new(move |s| {
            crate::ui::feature_branch::apply(s, feature, crate::ui::feature_branch::FeatureEdit::Exclude)
        })),
        ("recognize", Box::new(|s| s.rerecognize_features(true))),
        ("auto plan", Box::new(|s| {
            s.rerecognize_features(true);
            assert_eq!(run(s, "plan.auto"), Dispatch::Ran);
        })),
    ];
    for (name, act) in actions {
        s.history.clear();
        act(&mut s);
        // The app looks at the inputs in every frame.
        s.check_path_inputs();
        // (An excluded feature keeps its operation until the next plan.)
        let removes = name != "exclude feature";
        assert_eq!(paths(&s) != before, removes, "{name}");
        for round in 0..2 {
            while s.undo_label().is_ok() {
                assert!(s.undo());
                assert_eq!(s.check_path_inputs(), 0, "{name}: what is there fits its inputs");
            }
            paths_sound(&s);
            assert_eq!(paths(&s), before, "{name} {round}");
            assert_eq!(plan(&s), plan_before, "{name} {round}");
            assert_eq!(s.cam.toolpath_playback_order(), played, "{name}");
            assert!(s.cam.outdated_ops.is_empty(), "{name}: nothing to make again");
            assert_eq!(reports, s.cam.engagement_reports.keys().map(|i| i.0).collect(), "{name}");
            if round == 0 {
                while s.redo_label().is_ok() {
                    assert!(s.redo());
                    s.check_path_inputs();
                }
                paths_sound(&s);
                assert!(!removes || paths(&s) != before, "{name} done again");
            }
        }
    }
}

/// Two versions of a path: undo and redo give each its own.
#[test]
fn each_version_of_an_operation_has_its_own_path() {
    let mut s = with_paths();
    let (mid, pos) = middle(&s);
    let old = paths(&s);
    let was = s.cam_engine.operation(mid).unwrap().feed_rate;
    s.open_op_dialog(mid);
    s.op_dialog.as_mut().unwrap().draft.feed_rate = was * 0.5;
    s.close_op_dialog(true);
    assert_eq!(run(&mut s, "plan.toolpaths"), Dispatch::Ran);
    let slow = paths(&s);
    let points = |s: &AppState| -> Vec<_> {
        let of = |id: &OperationId| s.cam_engine.operation(*id)?.toolpath_id;
        s.cam_engine.operation_order.iter().filter_map(of).map(|t| serde_json::to_string(&s.cam.toolpaths[&t].points).unwrap()).collect()
    };
    let slow_points = points(&s);
    assert!(s.undo());
    assert_eq!(s.cam_engine.operation(mid).unwrap().feed_rate, was);
    paths_sound(&s);
    // The ones before it were made again meanwhile and stay as they are.
    let n = s.cam_engine.operation_order[..pos].iter().filter(|i| s.cam_engine.operation(**i).unwrap().toolpath_id.is_some()).count();
    assert_eq!(paths(&s)[..n], slow[..n]);
    assert_eq!(paths(&s)[n..], old[n..]);
    assert_ne!(points(&s), slow_points);
    assert!(s.cam.outdated_ops.is_empty());
    assert!(s.redo());
    assert_eq!(paths(&s), slow);
    paths_sound(&s);
    assert_eq!(s.check_path_inputs(), 0);
}

/// What the paths were made with has changed meanwhile without the step
/// being refused: they are outdated, not brought back. Set back, they come.
#[test]
fn no_path_comes_back_into_other_surroundings() {
    let mut s = with_paths();
    let (mid, pos) = middle(&s);
    let before = paths(&s);
    let ids: Vec<_> = s.cam_engine.operation_order[pos..].iter().copied().filter(|i| s.cam_engine.operation(*i).unwrap().toolpath_id.is_some()).collect();
    type Change = fn(&mut AppState, f64);
    let changes: [(&str, Change); 3] = [
        ("safety height", |s, d| s.cam.clearance_z += d),
        ("entry clearance", |s, d| s.cam.entry_outside_clearance = (d > 0.0).then_some(7.0)),
        ("spindle nose", |s, d| s.cam.tool_library.machine.spindle_nose_len += d),
    ];
    for (name, change) in changes {
        s.history.clear();
        assert!(s.delete_operation(mid));
        change(&mut s, 4.0);
        assert!(s.undo(), "{name}: {}", s.status);
        paths_sound(&s);
        for id in &ids {
            assert!(s.cam_engine.operation(*id).unwrap().toolpath_id.is_none(), "{name}");
            assert!(s.cam.outdated_ops.contains(id), "{name}");
        }
        assert!(s.redo());
        change(&mut s, -4.0);
        assert!(s.undo());
        assert_eq!(paths(&s), before, "{name} as before");
        assert!(s.cam.outdated_ops.is_empty(), "{name}");
    }
    // The tool itself changed.
    let tool = s.cam_engine.operation(mid).unwrap().tool_id.unwrap();
    assert!(s.delete_operation(mid));
    s.cam.tools.get_mut(&tool).unwrap().flute_length += 1.0;
    s.check_path_inputs();
    assert!(s.undo());
    assert!(s.cam_engine.operation(mid).unwrap().toolpath_id.is_none());
    paths_sound(&s);
}

/// The plate counts with its size, not only that it is there.
#[test]
fn another_plate_is_another_input() {
    use crate::cam::sacrificial_plate::SacrificialPlate;
    let mut s = planned();
    let mut seen = std::collections::HashSet::new();
    let id = s.cam_engine.operation_order[0];
    for plate in [None, Some((10.0, 10.0)), Some((18.0, 10.0)), Some((10.0, 25.0))] {
        let plate = plate.map(|(thickness, margin)| SacrificialPlate { thickness, margin });
        s.cam.set_plate(&mut s.scene, plate).unwrap();
        let (o, fps) = (s.cam.wcs_origin, &mut seen);
        s.cam.wcs_origin = glam::DVec3::ZERO;
        assert!(fps.insert(s.cam.path_input_fingerprints(&s.cam_engine)[&id]), "{plate:?}");
        s.cam.wcs_origin = o;
    }
}

/// Paths moved by hand or without room are not brought back; an earlier one
/// missing, the later ones are made again too.
#[test]
fn a_path_without_origin_or_room_stays_away() {
    let mut s = with_paths();
    let all = s.cam.toolpaths.len();
    let first = *s.cam_engine.operation_order.iter().find(|i| s.cam_engine.operation(**i).unwrap().toolpath_id.is_some()).unwrap();
    assert!(s.delete_operation(first));
    assert_eq!((s.cam.toolpaths.len(), s.cam.parked.len()), (0, all));
    let full = s.cam.parked.bytes();
    assert!(full > 0 && full < crate::cam::session::parked::PARKED_MAX_BYTES);
    // The oldest leaves: that of the first operation.
    s.cam.parked.limit(full - 1);
    assert_eq!(s.cam.parked.len(), all - 1);
    assert!(s.undo());
    assert_eq!(s.cam.toolpaths.len(), 0);
    paths_sound(&s);
    s.cam.parked.limit(0);
    assert_eq!((s.cam.parked.len(), s.cam.parked.bytes()), (0, 0));

    assert_eq!(run(&mut s, "plan.toolpaths"), Dispatch::Ran);
    let t = s.cam_engine.operation(first).unwrap().toolpath_id.unwrap();
    s.cam.active_toolpath = Some(t);
    s.cam.shift_active_toolpath(&mut s.scene, glam::DVec3::X).unwrap();
    assert!(s.delete_operation(first));
    assert!(s.undo());
    assert!(s.cam_engine.operation(first).unwrap().toolpath_id.is_none(), "it was moved");
    paths_sound(&s);
    // Another model: nothing is kept.
    s.remove_model();
    assert_eq!(s.cam.parked.bytes(), 0);
}

/// „Bahnen entfernen“ is no step; an earlier step taken back leaves no
/// operation pointing at a path that is gone.
#[test]
fn removed_by_hand_no_operation_points_at_nothing() {
    let mut s = with_paths();
    let before = paths(&s);
    let (mid, _) = middle(&s);
    assert!(s.delete_operation(mid));
    assert_eq!(run(&mut s, "path.clear"), Dispatch::Ran);
    assert!(s.cam.toolpaths.is_empty());
    assert!(s.undo());
    paths_sound(&s);
    assert_eq!(paths(&s), before);
}

/// The paths of an opened project come back as well.
#[test]
fn paths_of_a_loaded_project_come_back() {
    let mut s = with_paths();
    // As after loading: nothing recorded by a generation.
    s.cam.path_inputs.clear();
    s.cam.record_loaded_origins(&s.cam_engine, &s.scene);
    let (mid, before) = (middle(&s).0, paths(&s));
    assert!(s.delete_operation(mid));
    assert!(s.undo());
    assert_eq!(paths(&s), before);
    assert_eq!(s.check_path_inputs(), 0);
    // An outdated one does not count as good.
    s.cam.outdated_ops.insert(mid);
    s.cam.record_loaded_origins(&s.cam_engine, &s.scene);
    assert!(s.delete_operation(mid));
    assert!(s.undo());
    assert!(s.cam_engine.operation(mid).unwrap().toolpath_id.is_none());
    assert!(s.cam.outdated_ops.contains(&mid));
}

/// Changed past the history (here the material): a step from before is refused.
#[test]
fn a_step_from_before_an_unknown_change_is_refused() {
    let mut s = planned();
    let id = s.cam_engine.operation_order[0];
    assert!(s.delete_operation(id));
    assert!(s.undo_label().is_ok());
    let after = plan(&s);
    let m = if s.cam.library_material == crate::cam::tool_library::Material::Wood {
        crate::cam::tool_library::Material::C45
    } else {
        crate::cam::tool_library::Material::Wood
    };
    s.set_workpiece_material(m);
    assert_eq!(s.undo_label(), Err(t!("commands.why.undo_other_context")));
    let now = plan(&s);
    assert_ne!(after, now);
    assert!(!s.undo());
    assert_eq!(plan(&s), now);
    // The next step starts anew: only itself can be taken back.
    assert_eq!(run(&mut s, "stock.clear"), Dispatch::Ran);
    assert!(s.undo(), "{}", s.status);
    assert_eq!(plan(&s), now);
    assert_eq!(s.undo_label(), Err(t!("commands.why.nothing_to_undo")));
    // Another machine: nothing from before fits.
    assert!(s.redo());
    s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
    assert_eq!(s.undo_label(), Err(t!("commands.why.undo_other_context")));
}

/// Everything that stands somewhere, as text: scene (without paths and the
/// ids given anew), stock, plate, zero, material, clearance.
fn place(s: &AppState) -> String {
    use crate::scene::object::ObjectKind as K;
    let mut objects: Vec<_> = s
        .scene
        .objects
        .iter()
        .filter(|o| !matches!(o.kind, K::Toolpath | K::CuttingTool | K::ToolHolder | K::RemainingStock))
        .map(|o| {
            let mesh = o.mesh_id.and_then(|m| s.scene.render_meshes.get(&m)).map(|m| (m.vertices.len(), m.vertices.first().copied(), m.vertices.last().copied()));
            format!("{:?} {} {:?} {:?} {} {mesh:?}", o.kind, o.name, o.transform, o.bounding_box, o.visible)
        })
        .collect();
    objects.sort();
    let c = &s.cam;
    format!(
        "{}\n{:?}",
        objects.join("\n"),
        (&c.stock, c.plate(), c.wcs_origin, c.library_material, c.clearance_z, s.cam_engine.workpiece_xy, s.cam_engine.workpiece_z, c.chuck_jaw_r, s.stock_origin.is_some(), s.removed_jaws)
    )
}

fn drag(s: &mut AppState, by: glam::DVec2) {
    s.gesture_starts();
    // As the view does it, in several frames.
    for _ in 0..3 {
        let roots = crate::app::state::model_root_ids(&s.scene);
        crate::app::state::translate_workpiece_xy(&mut s.scene, &mut s.cam_engine, &roots, by.x / 3.0, by.y / 3.0);
        s.drag_on_table(by / 3.0, None);
        s.check_path_inputs();
    }
    let root = crate::app::state::model_root_ids(&s.scene)[0];
    s.drag_on_table(glam::DVec2::ZERO, Some(root));
}

/// Stock, plate, jaws, zero, material and the part's place go back together,
/// exactly, with the paths made there — and forth again.
fn goes_back_and_forth(s: &mut AppState, actions: &[(&str, &dyn Fn(&mut AppState))]) {
    let (place0, plan0, paths0) = (place(s), plan(s), paths(s));
    for (name, act) in actions {
        s.history.clear();
        act(s);
        s.check_path_inputs();
        assert_ne!(place(s), place0, "{name} changed nothing: {}", s.status);
        let (place1, plan1, paths1) = (place(s), plan(s), paths(s));
        paths_sound(s);
        for round in 0..2 {
            assert!(s.undo(), "{name} {round}: {}", s.status);
            assert_eq!(s.undo_label(), Err(t!("commands.why.nothing_to_undo")), "{name}: one step");
            assert_eq!(s.check_path_inputs(), 0, "{name}");
            similar(&place(s), &place0, name);
            similar(&plan(s), &plan0, name);
            assert_eq!(paths(s), paths0, "{name} {round}: paths");
            assert!(s.cam.outdated_ops.is_empty(), "{name}");
            assert!(s.cam.clamping.is_empty(), "{name}: confirmed clamping");
            paths_sound(s);
            assert!(s.redo(), "{name}: {}", s.status);
            assert_eq!(s.check_path_inputs(), 0, "{name}");
            similar(&place(s), &place1, name);
            similar(&plan(s), &plan1, name);
            assert_eq!(paths(s), paths1, "{name} {round}: paths done again");
            paths_sound(s);
        }
        assert!(s.undo());
    }
}

/// The first line that differs, not two walls of text.
fn similar(a: &str, b: &str, what: &str) {
    if let Some((x, y)) = a.lines().zip(b.lines()).find(|(x, y)| x != y) {
        let n = a.lines().zip(b.lines()).position(|(x, y)| x != y).unwrap();
        let near: Vec<_> = b.lines().skip(n.saturating_sub(12)).take(14).collect();
        panic!("{what}:\n  is  {x}\n  was {y}\n{}", near.join("\n"));
    }
    assert_eq!(a.lines().count(), b.lines().count(), "{what}");
}

#[test]
fn stock_and_plate_are_undone() {
    let mut s = with_paths();
    assert_eq!(run(&mut s, "machine.fixtures"), Dispatch::Ran);
    let c = crate::cam::confirmation::ClampingConfirmation { no_fixtures: false, confirmation: crate::cam::confirmation::Confirmation::now("x".into()) };
    let sid = s.cam_engine.setups[0].id.0;
    let other = |s: &mut AppState| {
        s.cam.clamping.insert(sid, c.clone());
        s.stock_spec = crate::cam::stock_spec::StockSpec { x_neg: 9.0, z_pos: 4.0, z_neg: 3.0, ..Default::default() };
        s.undoable("x", |s| {
            crate::app::commands::create_stock_from_spec(s).unwrap();
            s.set_workpiece_material(crate::cam::tool_library::Material::Wood);
        });
    };
    goes_back_and_forth(
        &mut s,
        &[
            ("another stock and material", &other),
            ("no stock", &|s| assert_eq!(run(s, "stock.clear"), Dispatch::Ran)),
            ("plate", &|s| assert_eq!(run(s, "machine.plate"), Dispatch::Ran)),
            ("machine parts", &|s| assert_eq!(run(s, "machine.clear"), Dispatch::Ran)),
        ],
    );
}

#[test]
fn zero_and_a_drag_are_undone() {
    let mut s = with_paths();
    assert_eq!(run(&mut s, "machine.fixtures"), Dispatch::Ran);
    goes_back_and_forth(
        &mut s,
        &[
            ("zero at the corner", &|s| assert_eq!(run(s, "wcs.stock_min"), Dispatch::Ran)),
            ("dragged", &|s| drag(s, glam::dvec2(31.7, -12.3))),
        ],
    );
}

/// Several steps of all kinds, back to the start and forth to the end.
#[test]
fn a_chain_of_steps_goes_back_to_the_start() {
    let mut s = planned();
    s.history.clear();
    let id = s.cam_engine.operation_order[0];
    let mut states = vec![(place(&s), plan(&s))];
    let acts: Vec<Box<dyn Fn(&mut AppState)>> = vec![
        Box::new(|s| assert_eq!(run(s, "machine.fixtures"), Dispatch::Ran)),
        Box::new(|s| drag(s, glam::dvec2(10.1, 7.7))),
        Box::new(move |s| assert!(s.delete_operation(id))),
        Box::new(|s| assert_eq!(run(s, "stock.clear"), Dispatch::Ran)),
        Box::new(|s| assert_eq!(run(s, "stock.from_model"), Dispatch::Ran)),
        Box::new(|s| assert_eq!(run(s, "machine.plate"), Dispatch::Ran)),
        Box::new(|s| assert_eq!(run(s, "wcs.stock_center"), Dispatch::Ran)),
    ];
    for a in &acts {
        a(&mut s);
        states.push((place(&s), plan(&s)));
    }
    for (p, q) in states.iter().rev().skip(1) {
        assert!(s.undo(), "{}", s.status);
        similar(&place(&s), p, "back");
        assert_eq!(&plan(&s), q);
    }
    assert!(!s.undo());
    for (p, q) in states.iter().skip(1) {
        assert!(s.redo(), "{}", s.status);
        similar(&place(&s), p, "forth");
        assert_eq!(&plan(&s), q);
    }
    assert!(!s.redo());
}

/// A value dragged in the setup window is one step; without a change it is
/// none and takes no other step away. Choosing another setup is no step.
#[test]
fn a_dragged_value_is_one_step() {
    let mut s = planned();
    s.history.clear();
    let id = s.cam_engine.operation_order[0];
    assert!(s.delete_operation(id));
    let zero = s.cam.wcs_origin;
    let to = |s: &mut AppState, x: f64| s.undoable_joined("zero", "wcs", |s| s.cam.wcs_origin.x = x);
    for x in [1.0, 2.0, 2.0, 3.0] {
        to(&mut s, x);
    }
    s.history.end_joined();
    to(&mut s, 3.0);
    to(&mut s, 7.0);
    s.history.end_joined();
    assert!(s.undo());
    assert_eq!(s.cam.wcs_origin.x, 3.0);
    assert!(s.undo());
    assert_eq!(s.cam.wcs_origin, zero);
    assert_eq!(s.undo_label().map(str::to_string).unwrap(), t!("undo.what.delete", name = {
        s.no_step(|s| s.cam.wcs_origin.x += 5.0);
        assert!(s.undo_label().is_ok(), "another setup chosen");
        s.undo();
        s.cam_engine.operation(id).unwrap().name.clone()
    }));
    assert_eq!(s.cam.wcs_origin, zero);
}

/// Clamped in the chuck: another stock moves the part along the axis, opens
/// the jaws and moves G54 — all of it goes back.
#[test]
fn stock_in_the_chuck_is_undone() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    use crate::cam::stock_spec::{StockForm, StockSpec};
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/wrap_cylinder.step");
    let import = |pose| crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new()).import_posed(&p, 0.2, pose).unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
        name: RotaryAxisName::A,
        axis_machine: glam::DVec3::X,
        limits_deg: Some((-180.0, 180.0)),
        center_wcs: None,
        reversed: false,
        chuck: Some(RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true }),
    });
    s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
    let (doc, scene) = import(None);
    s.last_path = Some(p.clone());
    s.apply_import(doc, scene, None);
    let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 12.0, false).unwrap();
    assert!(s.request_repose(change, |_| true));
    s.pending_mount = Some(mount);
    let (_, pose, _) = s.pending_reimport.take().unwrap();
    let (doc, scene) = import(Some(pose));
    s.apply_import(doc, scene, Some(pose));
    let bar = |r: f64, z: f64| StockSpec { form: StockForm::Round, radial: r, z_neg: z, z_pos: z, ..Default::default() };
    s.stock_spec = bar(5.0, 15.0);
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    goes_back_and_forth(
        &mut s,
        &[
            ("thicker bar", &|s| {
                s.stock_spec = bar(8.0, 21.0);
                s.undoable("x", |s| crate::app::commands::create_stock_from_spec(s).unwrap());
            }),
            ("no stock", &|s| assert_eq!(run(s, "stock.clear"), Dispatch::Ran)),
        ],
    );
}

#[test]
fn open_changes_and_the_running_plan_hold_the_history() {
    let mut s = planned();
    let (a, b) = (s.cam_engine.operation_order[0], s.cam_engine.operation_order[1]);
    assert!(s.delete_operation(a));
    s.open_op_dialog(b);
    s.op_dialog.as_mut().unwrap().draft.feed_rate *= 0.5;
    assert_eq!(s.undo_label(), Err(t!("commands.why.undo_window_open")));
    s.close_op_dialog(false);
    s.history.hold = true;
    assert_eq!(s.undo_label(), Err(t!("commands.why.undo_busy")));
    s.history.hold = false;
    assert!(matches!(run(&mut s, "edit.undo"), Dispatch::Ran));
    assert!(s.cam_engine.operation(a).is_some());
    assert!(matches!(run(&mut s, "edit.redo"), Dispatch::Ran));
    assert!(s.cam_engine.operation(a).is_none());
    // Something new: nothing to do again. A new id is never an old one.
    assert!(s.undo());
    let top = s.cam_engine.operations.iter().map(|o| o.id.0).max().unwrap();
    let f = s.cam_engine.operation(b).unwrap().feature_id;
    s.cam_engine.select_feature_only(f);
    assert_eq!(run(&mut s, "op.add"), Dispatch::Ran);
    assert_eq!(s.redo_label(), Err(t!("commands.why.nothing_to_redo")));
    let new = s.cam_engine.operations.iter().map(|o| o.id.0).max().unwrap();
    assert!(new > top);
    assert!(s.undo());
    s.cam_engine.select_feature_only(f);
    assert_eq!(run(&mut s, "op.add"), Dispatch::Ran);
    assert!(s.cam_engine.operations.iter().map(|o| o.id.0).max().unwrap() > new, "the id of an undone operation is not used again");
}

/// The clamping is confirmed for the setup the user saw: a setup that comes
/// back has to be confirmed again; one that stays keeps it.
#[test]
fn a_confirmed_clamping_does_not_come_back() {
    use crate::cam::confirmation::{ClampingConfirmation, Confirmation};
    let mut s = planned();
    let sid = s.cam_engine.setups[0].id.0;
    let c = ClampingConfirmation { no_fixtures: true, confirmation: Confirmation::now("x".into()) };
    s.cam.clamping.insert(sid, c.clone());
    let id = s.cam_engine.operation_order[0];
    assert!(s.delete_operation(id));
    assert!(s.undo());
    assert!(s.cam.clamping.contains_key(&sid), "the setup did not change");
    s.rerecognize_features(true);
    assert!(s.undo());
    assert!(s.cam_engine.setups.iter().any(|x| x.id.0 == sid));
    assert!(!s.cam.clamping.contains_key(&sid), "it left the plan in between");
}

#[test]
fn the_history_is_limited_and_ends_with_the_model() {
    let mut s = planned();
    let id = s.cam_engine.operation_order[0];
    for i in 0..crate::app::undo::MAX_STEPS + 5 {
        s.enable_operations(&[id], i % 2 == 1);
    }
    let mut n = 0;
    while s.undo() {
        n += 1;
    }
    assert_eq!(n, crate::app::undo::MAX_STEPS);
    assert!(s.redo_label().is_ok());
    s.remove_model();
    assert!(s.undo_label().is_err() && s.redo_label().is_err());
}

/// „Automatische Reihenfolge“ after a move by hand: taken back, the order
/// made by hand is there again, then the computed one.
#[test]
fn the_automatic_order_is_undone() {
    let mut s = planned();
    let computed = plan(&s);
    s.history.clear();
    assert!(move_one(&mut s));
    let by_hand = plan(&s);
    s.automatic_operation_order();
    assert!(!s.cam_engine.manual_order);
    assert!(s.undo());
    assert_eq!(plan(&s), by_hand);
    assert!(s.cam_engine.manual_order);
    assert!(s.undo());
    assert_eq!(plan(&s), computed);
    assert!(!s.undo(), "a refused move is no step");
}

/// The running program compares the features by content: one changed without
/// touching an operation takes every path away, and the export refuses it by
/// itself. Excluded only, the paths stay; undone, they come back.
#[test]
fn a_changed_feature_outdates_the_paths_and_blocks_their_export() {
    use crate::ui::feature_branch::{apply, FeatureEdit};
    let mut s = with_paths();
    let before = paths(&s);
    let (mid, _) = middle(&s);
    let feature = s.cam_engine.operation(mid).unwrap().feature_id;
    let ids: Vec<_> = s.cam_engine.operations.iter().filter_map(|o| o.toolpath_id).collect();
    let released = |s: &AppState| ids.iter().filter(|t| s.cam.assert_path_features(&s.cam_engine, **t).is_ok()).count();
    assert_eq!((s.check_path_inputs(), released(&s)), (0, before.len()));

    // Status only.
    apply(&mut s, feature, FeatureEdit::Exclude);
    assert_eq!((s.check_path_inputs(), released(&s)), (0, before.len()));
    assert!(s.undo());
    assert_eq!((s.check_path_inputs(), released(&s)), (0, before.len()));

    // The content: refused at once, removed at the next look, back by undo.
    apply(&mut s, feature, FeatureEdit::ReverseDirection);
    assert_eq!(released(&s), 0);
    assert_eq!(s.check_path_inputs(), before.len(), "{}", s.status);
    assert!(paths(&s).is_empty());
    assert!(s.undo());
    assert_eq!(paths(&s), before);
    assert_eq!((s.check_path_inputs(), released(&s)), (0, before.len()));

    // The least change of a feature no matter whose operation.
    let was = s.cam_engine.features[0].position.x;
    s.cam_engine.features[0].position.x = was.next_up();
    assert_eq!(released(&s), 0);
    s.cam_engine.features[0].position.x = was;
    assert_eq!(released(&s), before.len());

    // A feature the paths were made without is another one when it is on.
    let i = s.cam_engine.features.iter().position(|f| f.id == feature).unwrap();
    s.cam_engine.features[i].enabled = false;
    s.cam.path_features = Some(crate::cam::session::parked::feature_keys(&s.cam_engine));
    s.cam_engine.features[i].enabled = true;
    assert_eq!(released(&s), 0);

    // Not known: not released.
    s.cam.path_features = None;
    assert_eq!(released(&s), 0);
}

/// 2026-12-26 (3D finishing, then V-carving on the same surface: the plan was
/// empty, its paths stayed in the view). A strategy refused for a feature
/// replaces nothing: plan, paths and selection stay, no step is made. One
/// that replaces the last operation with a path takes the path along, and
/// undo brings both back.
#[test]
fn a_refused_strategy_leaves_the_plan_and_no_path_stays_without_an_operation() {
    use crate::cam::OperationKind as K;
    let loose = |s: &AppState| {
        let linked: std::collections::HashSet<_> = s.cam_engine.operations.iter().filter_map(|o| o.toolpath_id).collect();
        s.cam.toolpaths.keys().filter(|t| !linked.contains(t)).count()
    };
    let mut s = with_paths();
    let pocket = s.cam_engine.operations.iter().find(|o| o.kind == K::PocketMilling && o.toolpath_id.is_some()).expect("a pocket").clone();
    // Among the others, then alone in the plan.
    for alone in [false, true] {
        if alone {
            let others: Vec<_> = s.cam_engine.operations.iter().map(|o| o.id).filter(|id| *id != pocket.id).collect();
            s.delete_operations(&others);
            if s.cam_engine.operation(pocket.id).unwrap().toolpath_id.is_none() {
                assert_eq!(run(&mut s, "plan.toolpaths"), Dispatch::Ran);
            }
            assert_eq!(s.cam.toolpaths.len(), 1);
        }
        s.history.clear();
        s.cam_engine.select_feature_only(pocket.feature_id);
        s.cam_engine.selected_operation = Some(pocket.id);
        let (before, paths_before) = (plan(&s), paths(&s));
        assert_eq!(run(&mut s, "strat.vcarve"), Dispatch::Ran);
        assert!(!s.notice_refused.is_empty(), "{}", s.status);
        assert_eq!(plan(&s), before, "alone {alone}: {}", s.status);
        assert_eq!(s.cam_engine.selected_operation, Some(pocket.id));
        assert_eq!(s.check_path_inputs(), 0, "{}", s.status);
        assert_eq!(paths(&s), paths_before);
        assert_eq!(loose(&s), 0);
        paths_sound(&s);
        assert!(s.undo_label().is_err(), "nothing changed, no step");
    }
    let (before, paths_before) = (plan(&s), paths(&s));
    assert_eq!(run(&mut s, "strat.3d"), Dispatch::Ran);
    assert!(s.cam_engine.operation(pocket.id).is_none(), "{}", s.status);
    assert!(s.cam_engine.operations.iter().any(|o| o.kind == K::ThreeDFinishing), "{}", s.status);
    assert!(s.cam.toolpaths.is_empty(), "a path without its operation");
    assert!(s.cam.active_toolpath.is_none());
    assert!(s.undo());
    assert_eq!((plan(&s), paths(&s)), (before, paths_before));
    paths_sound(&s);
}

/// Each operation duplicated: the copy in the plan after its original, with
/// the same setup and without a path; undo takes it back, the original
/// deleted leaves the copy.
#[test]
fn a_duplicated_operation_and_back() {
    let mut s = with_paths();
    let ids = s.cam_engine.operation_order.clone();
    for id in ids {
        let (before, n) = (plan(&s), s.cam_engine.operation_order.len());
        let new = s.duplicate_operation(id).unwrap();
        let order = &s.cam_engine.operation_order;
        let at = |id| order.iter().position(|o| *o == id).unwrap();
        assert_eq!(order.len(), n + 1);
        assert!(at(new) > at(id), "{}", s.status);
        let (a, b) = (s.cam_engine.operation(id).unwrap(), s.cam_engine.operation(new).unwrap());
        assert_eq!((a.tool_id, a.setup_id, a.kind, a.feature_id), (b.tool_id, b.setup_id, b.kind, b.feature_id));
        assert!(b.toolpath_id.is_none() && b.name == format!("{} (2)", a.name), "{}", b.name);
        assert!(s.cam_engine.setups.iter().any(|x| x.operation_ids.contains(&new)));
        paths_sound(&s);
        s.close_op_dialog(false);
        assert!(s.undo());
        assert_eq!(plan(&s), before);
        paths_sound(&s);
    }
    let id = s.cam_engine.operation_order[0];
    let new = s.duplicate_operation(id).unwrap();
    let third = s.duplicate_operation(new).unwrap();
    assert!(s.cam_engine.operation(third).unwrap().name.ends_with(" (3)"));
    s.delete_operation(new);
    assert_eq!(s.cam_engine.operation(third).unwrap().runs_after, Some(id));
    s.delete_operation(id);
    assert!(s.cam_engine.operation(third).is_some_and(|o| o.runs_after.is_none()));
    assert!(s.cam_engine.operation_order.contains(&third));
}

/// Everything a run of the paths leaves, but the ids of the paths.
fn made(s: &AppState) -> Vec<String> {
    let mut out = Vec::new();
    for id in &s.cam_engine.operation_order {
        let o = s.cam_engine.operation(*id).unwrap();
        // (Each once: lines of a pocket's diagnosis stay from every run
        // before; one of them counts the runs.)
        let notes: std::collections::BTreeSet<_> = o.strategy_notes.iter().filter(|n| !crate::i18n::starts_with_key(n, "pocket.gui.stock_version")).collect();
        out.push(format!("{} {:?} {:?} {:?}", o.name, o.feasibility, o.feasibility_before_paths, notes));
        if let Some(t) = o.toolpath_id {
            let p = &s.cam.toolpaths[&t];
            out.push(format!("{} {} {:?}", p.name, p.points.len(), p.points));
            out.push(s.cam.path_side_data(t));
            out.push(format!("{:?}", s.cam.pocket_diagnoses.get(id).map(|d| (d.verdict, d.exportable, d.material_balance, d.toolpath_id == Some(t)))));
            out.push(format!("{:?}", s.cam.engagement_reports.get(id)));
        }
    }
    out.push(format!("{:?}", s.cam_engine.machine_findings));
    out
}

/// 2026-12-28: „Bahnen erzeugen“ of one operation computes that one only, from
/// the material kept after the one before it. The result is that of a whole
/// run, to the point; the others are not touched.
#[test]
fn one_path_leaves_the_others_alone() {
    let mut s = with_paths();
    assert_eq!(run(&mut s, "plan.toolpaths"), Dispatch::Ran);
    let whole = made(&s);
    let same = |s: &AppState, what: &str| {
        for (a, b) in whole.iter().zip(&made(s)) {
            let i = a.bytes().zip(b.bytes()).position(|(x, y)| x != y).unwrap_or(0).saturating_sub(120);
            assert!(a == b, "{what}\n{}\n{}", String::from_utf8_lossy(&a.as_bytes()[i..(i + 300).min(a.len())]), String::from_utf8_lossy(&b.as_bytes()[i..(i + 300).min(b.len())]));
        }
    };
    let order = s.cam_engine.operation_order.clone();
    let ids = |s: &AppState| -> Vec<_> { order.iter().map(|id| s.cam_engine.operation(*id).unwrap().toolpath_id).collect() };
    let has: Vec<_> = order.iter().copied().filter(|id| s.cam_engine.operation(*id).unwrap().toolpath_id.is_some()).collect();
    assert!(has.len() > 3);
    for target in &has {
        let before = ids(&s);
        commands::request_toolpaths(&mut s, Some(*target));
        assert_eq!((&s.cam.computed, s.cam.taken_over.len()), (&vec![*target], 0), "{}", s.status);
        for ((id, a), b) in order.iter().zip(before).zip(ids(&s)) {
            assert_eq!(a == b, id != target || a.is_none(), "{id:?}");
        }
        assert!(s.cam.outdated_ops.is_empty());
        same(&s, &format!("{target:?}"));
        assert_eq!(s.check_path_inputs(), 0);
        paths_sound(&s);
    }
    // The material not known: the paths before it are taken over, those
    // after it stay.
    let (mid, last) = (has[has.len() / 2], *has.last().unwrap());
    s.cam.parked.forget_states();
    commands::request_toolpaths(&mut s, Some(mid));
    assert_eq!(s.cam.taken_over, has[..has.len() / 2]);
    assert!(!s.cam.computed.contains(&last));
    same(&s, "without the material");
    paths_sound(&s);
    // A copy at the end: only its own path.
    commands::request_toolpaths(&mut s, None);
    let copy = s.duplicate_operation(last).unwrap();
    s.close_op_dialog(false);
    commands::request_toolpaths(&mut s, Some(copy));
    assert_eq!(s.cam.computed, [copy]);
    // An operation changed: from it on, and what follows is outdated.
    let i = has.len() / 2;
    s.cam_engine.operation_mut(mid).unwrap().feed_rate += 10.0;
    commands::request_toolpaths(&mut s, Some(mid));
    assert_eq!(s.cam.computed, [mid]);
    for id in &has[i + 1..] {
        assert!(s.cam_engine.operation(*id).unwrap().toolpath_id.is_none() && s.cam.outdated_ops.contains(id), "{id:?}");
    }
    assert!(has[..=i].iter().all(|id| s.cam_engine.operation(*id).unwrap().toolpath_id.is_some()));
    paths_sound(&s);
    // Another zero: nothing before it is known any more.
    s.cam.wcs_origin.x += 1.0;
    commands::request_toolpaths(&mut s, Some(mid));
    assert!(s.cam.taken_over.is_empty() && has[..=i].iter().all(|id| s.cam.computed.contains(id)), "{:?}", s.cam.computed);
    // The whole plan asked for: everything.
    commands::request_toolpaths(&mut s, None);
    assert!(s.cam.taken_over.is_empty() && has.iter().all(|id| s.cam.computed.contains(id)));
}

/// Right click on a feature in the browser: it goes with its operations and
/// their paths, a marked one with all marked; undo brings everything back.
#[test]
fn a_feature_is_deleted_from_its_menu_and_back() {
    let mut s = with_paths();
    s.browser_tab = crate::app::state::BrowserTab::Modell;
    let (before, before_paths) = (plan(&s), paths(&s));
    let ctx = egui::Context::default();
    let frame = |s: &mut AppState, events: Vec<egui::Event>| {
        let area = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 3000.0));
        let out = ctx.run(egui::RawInput { events, screen_rect: Some(area), ..Default::default() }, |ctx| {
            crate::ui::model_tree::show(ctx, s, egui::Rect::from_min_size(egui::pos2(10.0, 10.0), egui::vec2(600.0, 2900.0)), 2900.0, area);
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
        found
    };
    let click = |s: &mut AppState, pos: egui::Pos2, button| {
        let press = |pressed| egui::Event::PointerButton { pos, button, pressed, modifiers: Default::default() };
        frame(s, vec![egui::Event::PointerMoved(pos)]);
        frame(s, vec![press(true)]);
        frame(s, vec![press(false)]);
        frame(s, Vec::new());
        frame(s, Vec::new())
    };
    let at = |found: &[(String, egui::Pos2)], text: &str| found.iter().find(|t| t.0.starts_with(text)).unwrap_or_else(|| panic!("{text}: {found:?}")).1;

    // An operation in the middle: later paths are made on what it leaves.
    let (mid, _) = middle(&s);
    let one = s.cam_engine.operation(mid).unwrap().feature_id;
    let name = s.cam_engine.feature(one).unwrap().name.clone();
    let of = |s: &AppState, f| s.cam_engine.operations.iter().filter(|o| o.feature_id == f).count();
    let (features, ops, own) = (s.cam_engine.features.len(), s.cam_engine.operations.len(), of(&s, one));
    // Selected: its folder opens.
    s.cam_engine.selected_operation = None;
    s.cam_engine.select_feature_only(one);
    for _ in 0..20 {
        frame(&mut s, Vec::new());
    }
    // Another one marked: the menu is for the row under the pointer.
    let other = s.cam_engine.features.iter().find(|f| f.id != one && of(&s, f.id) > 0).unwrap().id;
    s.cam_engine.select_feature_only(other);
    let row = at(&frame(&mut s, Vec::new()), &name);
    let menu = click(&mut s, row, egui::PointerButton::Secondary);
    click(&mut s, at(&menu, t!("tree.feature.delete")), egui::PointerButton::Primary);
    assert!(s.cam_engine.feature(one).is_none() && s.cam_engine.feature(other).is_some(), "{}", s.status);
    assert_eq!((s.cam_engine.features.len(), s.cam_engine.operations.len(), of(&s, one)), (features - 1, ops - own, 0));
    assert!(s.cam_engine.setups.iter().all(|u| !u.feature_ids.contains(&one)));
    assert_eq!(s.cam_engine.selected_feature, Some(other));
    assert!(s.status.starts_with(&name), "{}", s.status);
    paths_sound(&s);
    assert!(s.undo(), "{}", s.status);
    assert_eq!((plan(&s), paths(&s)), (before.clone(), before_paths.clone()));

    // Both marked, right click on one of them: both.
    s.cam_engine.select_feature_only(other);
    s.cam_engine.toggle_feature_mark(one);
    let row = at(&frame(&mut s, Vec::new()), &name);
    let menu = click(&mut s, row, egui::PointerButton::Secondary);
    click(&mut s, at(&menu, &t!("tree.feature.delete_n", n = 2)), egui::PointerButton::Primary);
    assert_eq!(s.cam_engine.features.len(), features - 2, "{}", s.status);
    assert!(of(&s, one) + of(&s, other) == 0 && s.cam_engine.selected_feature.is_none());
    paths_sound(&s);
    assert!(s.undo() && plan(&s) == before && paths(&s) == before_paths);
    assert!(s.redo());
    assert_eq!(s.cam_engine.features.len(), features - 2);
    paths_sound(&s);
}

/// The bore under a deleted counterbore is not drilled into the full stock.
#[test]
fn a_bore_stays_blocked_without_its_counterbore() {
    let mut s = planned();
    let Some((bore, step)) = s.cam_engine.features.iter().find_map(|f| Some((f.id, f.counterbore_step?))) else { panic!("no counterbore in the part") };
    assert_eq!(s.delete_features(&[step]), 1);
    assert_eq!(run(&mut s, "plan.toolpaths"), Dispatch::Ran);
    let drills: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == bore && o.kind == crate::cam::OperationKind::Drilling).collect();
    assert!(!drills.is_empty() && drills.iter().all(|o| o.toolpath_id.is_none()), "{}", s.status);
}

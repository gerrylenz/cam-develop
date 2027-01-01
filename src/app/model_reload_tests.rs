//! „Modell neu laden“ and a project opened with a changed STEP file: the
//! plan goes onto the new part.

use super::*;
use crate::app::commands::Answer;
use crate::app::pose_survey_tests::load;
use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::operations::OperationKind;
use glam::dvec3;
use opencascade::primitives::Shape;
use std::path::Path;

/// Plate (its top at z = 0) with bores (x, y, Ø, depth) and pockets (corner, corner).
fn plate(step: &Path, size: (f64, f64, f64), bores: &[(f64, f64, f64, f64)], pockets: &[(DVec3, DVec3)]) {
    let mut s = Shape::box_from_corners(dvec3(0.0, 0.0, -size.2), dvec3(size.0, size.1, 0.0));
    for &(x, y, d, t) in bores {
        s = s.subtract(&Shape::cylinder(dvec3(x, y, -t), d / 2.0, DVec3::Z, t + 1.0)).into();
    }
    for &(a, b) in pockets {
        s = s.subtract(&Shape::box_from_corners(a, dvec3(b.x, b.y, 1.0))).into();
    }
    crate::cad::step_io::write_step(&s, step).unwrap();
}

const SIZE: (f64, f64, f64) = (100.0, 60.0, 20.0);
const B1: (f64, f64, f64, f64) = (15.0, 15.0, 6.0, 12.0);
const B2: (f64, f64, f64, f64) = (15.0, 45.0, 8.0, 12.0);
fn pocket(depth: f64) -> (DVec3, DVec3) {
    (dvec3(40.0, 15.0, -depth), dvec3(80.0, 45.0, 0.0))
}

fn run(s: &mut AppState, cmd: &str) {
    crate::app::fail_closed_tests::run(s, cmd);
}

/// The import the application runs.
fn import(s: &mut AppState) {
    let (path, pose, _) = s.pending_reimport.take().expect("queued");
    let pose = (pose != DMat4::IDENTITY).then_some(pose);
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, pose).expect("import");
    s.last_path = Some(path);
    s.apply_import(doc, scene, pose);
    assert_eq!(s.finish_project_load(), Some(ProjectLoad::Applied), "{} {:?}", s.status, s.error);
}

fn planned(step: &Path) -> AppState {
    let mut s = load(step, None).unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    assert!(!s.cam.toolpaths.is_empty(), "{}", s.status);
    s
}

/// (operation, feature kind, tool, feature id) of the whole plan.
fn plan(s: &AppState) -> Vec<(u64, OperationKind, Option<u64>, u64)> {
    let mut v: Vec<_> = s.cam_engine.operations.iter().map(|o| (o.id.0, o.kind, o.tool_id.map(|t| t.0), o.feature_id.0)).collect();
    v.sort_by_key(|x| x.0);
    v
}

fn hole(s: &AppState, d: f64) -> CamFeature {
    s.cam_engine.features.iter().find(|f| f.kind == FeatureKind::Hole && near(f.dimensions.primary, d)).unwrap_or_else(|| panic!("bore Ø{d}")).clone()
}

fn no_paths(s: &AppState) {
    assert!(s.cam.toolpaths.is_empty() && s.cam_engine.operations.iter().all(|o| o.toolpath_id.is_none()));
}

/// Every operation stands on a feature there is, ids are used once.
fn consistent(s: &AppState) {
    let e = &s.cam_engine;
    let ids: HashSet<_> = e.features.iter().map(|f| f.id).collect();
    assert_eq!(ids.len(), e.features.len(), "an id twice");
    for o in &e.operations {
        assert!(ids.contains(&o.feature_id) , "{} without a feature", o.name);
        assert!(e.operation_order.contains(&o.id));
    }
    let bodies: HashSet<_> = s.document.as_ref().unwrap().bodies.iter().map(|b| b.id).collect();
    assert!(e.features.iter().all(|f| bodies.contains(&f.body_id)));
}

/// Unchanged: nothing happens. Changed: a bore larger, one moved, the
/// pocket deeper, one bore more — asked first, the operations stay with
/// their tools, the paths go and can be made again; the part lies where it
/// lay.
#[test]
fn a_changed_file_keeps_its_operations() {
    let tmp = tempfile::tempdir().unwrap();
    let step = tmp.path().join("p.step");
    plate(&step, SIZE, &[B1, B2], &[pocket(8.0)]);
    let mut s = planned(&step);
    s.move_model_xy(12.5, -3.0);
    let (before, at, raw) = (plan(&s), s.cam_engine.workpiece_xy, s.cam.stock.as_ref().unwrap().aabb);
    let (b1, b2) = (hole(&s, 6.0), hole(&s, 8.0));

    assert!(!s.reload_model(|_| panic!("asked")));
    assert_eq!(s.status, t!("reload.unchanged"));

    plate(&step, SIZE, &[(15.0, 15.0, 7.0, 14.0), (22.0, 33.0, 8.0, 12.0), (90.0, 10.0, 5.0, 10.0)], &[pocket(10.0)]);
    assert!(!s.reload_model(|_| Answer::No));
    assert!(s.pending_reimport.is_none() && plan(&s) == before && !s.cam.toolpaths.is_empty());
    assert!(!s.reload_model(|_| Answer::Ask));
    assert!(s.question.is_some() && s.pending_reimport.is_none());
    s.answer_question(true);
    // Until the import is there everything stands as it was.
    assert!(plan(&s) == before && !s.cam.toolpaths.is_empty());
    import(&mut s);

    assert_eq!(plan(&s), before);
    no_paths(&s);
    consistent(&s);
    assert!((s.cam_engine.workpiece_xy - at).length() < 1e-9);
    let (n1, n2) = (hole(&s, 7.0), hole(&s, 8.0));
    assert_eq!((n1.id, n2.id), (b1.id, b2.id));
    assert!((n2.position - b2.position - dvec3(7.0, -12.0, 0.0)).length() < 1e-6, "{:?} {:?}", n2.position, b2.position);
    let drill = s.cam_engine.operations.iter().find(|o| o.feature_id == n1.id && o.kind == OperationKind::Drilling).expect("drilling");
    assert!(near(n1.dimensions.depth, 14.0) && near(drill.depth, 14.0), "{} / {}", n1.dimensions.depth, drill.depth);
    let mill = s.cam_engine.operations.iter().find(|o| o.kind == OperationKind::PocketMilling).expect("pocket");
    assert!(near(mill.depth, 10.0), "{}", mill.depth);
    // The new bore has no operation.
    let n3 = hole(&s, 5.0);
    assert!(s.cam_engine.operations.iter().all(|o| o.feature_id != n3.id));
    // Same size: same stock.
    let now = s.cam.stock.as_ref().unwrap().aabb;
    assert!((now.min - raw.min).length() < 1e-6 && (now.max - raw.max).length() < 1e-6);
    let text = s.error.clone().unwrap();
    assert!(s.show_error_modal && text.contains(t!("reload.changed")) && text.contains(t!("reload.moved")) && text.contains(t!("reload.new")) && !text.contains(t!("reload.gone")), "{text}");
    println!("{text}");

    assert_eq!(s.model_file_changed(), Ok(false));
    run(&mut s, "plan.toolpaths");
    assert!(s.cam_engine.operations.iter().any(|o| o.feature_id == n2.id && o.toolpath_id.is_some()), "{}", s.status);
    assert!(s.cam_engine.operations.iter().any(|o| o.kind == OperationKind::PocketMilling && o.toolpath_id.is_some()), "{}", s.status);
}

/// A pocket gone takes its operations with it; a larger part gets a larger
/// stock with the same allowance.
#[test]
fn what_is_gone_goes_and_the_stock_follows() {
    let tmp = tempfile::tempdir().unwrap();
    let step = tmp.path().join("p.step");
    plate(&step, SIZE, &[B1, B2], &[pocket(8.0)]);
    let mut s = planned(&step);
    let stock0 = s.cam.stock.as_ref().unwrap().aabb.size();
    let pocket_ops = s.cam_engine.operations.iter().filter(|o| s.cam_engine.feature(o.feature_id).unwrap().kind == FeatureKind::Pocket).count();
    assert!(pocket_ops > 0);
    let left = s.cam_engine.operations.len() - pocket_ops;
    plate(&step, (120.0, 60.0, 25.0), &[B1, B2], &[]);
    assert!(s.reload_model(|_| Answer::Yes));
    import(&mut s);
    no_paths(&s);
    consistent(&s);
    assert_eq!(s.cam_engine.operations.len(), left, "{:?}", s.error);
    let d = s.cam.stock.as_ref().unwrap().aabb.size() - stock0;
    assert!((d - dvec3(20.0, 0.0, 5.0)).length() < 1e-6, "{d:?}");
    let part = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.scene.part_body_ids()).unwrap();
    let raw = s.cam.stock.as_ref().unwrap().aabb;
    assert!((raw.min - part.min).max_element() < 1e-6 && (part.max - raw.max).max_element() < 1e-6);
    let text = s.error.clone().unwrap();
    assert!(text.contains(t!("reload.gone")), "{text}");
    println!("{text}");
}

/// A contour picked by hand and a chamfer made from it are found again; a
/// confirmed clamping is asked for anew.
#[test]
fn hand_picked_contours_and_their_chamfers_stay() {
    let tmp = tempfile::tempdir().unwrap();
    let step = tmp.path().join("p.step");
    plate(&step, SIZE, &[B1, B2], &[pocket(8.0)]);
    let mut s = load(&step, None).unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    // The rim of the pocket.
    let (body_id, mesh_id, world) = s.scene.objects.iter().find_map(|o| Some((o.cad_body_id?, o.mesh_id?, s.scene.world_matrix(o.id)?))).unwrap();
    let lines = s.scene.edge_lines[&mesh_id].clone();
    let up_local = world.inverse().transform_vector3(DVec3::Z).normalize();
    let chain = (0..lines.len())
        .filter_map(|i| edge_chain::chain_from_edge(&lines, i, up_local))
        .find(|c| {
            let (lo, hi) = c.points.iter().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), p| (l.min(*p), h.max(*p)));
            near(hi.x - lo.x, 40.0) && c.carrier_faces.len() == 1 && hi.z >= lines.iter().flat_map(|l| &l.points).map(|p| p.z).fold(f64::MIN, f64::max) - 0.01
        })
        .expect("rim");
    s.apply_chain_pick(&crate::viewport::viewport::HoverChain { body_id, mesh_id, world, up_local, chain, edge_run: false, round_wall: false }, false);
    let rim = s.cam_engine.features.iter().find(|f| f.stable_key.starts_with("chain.")).expect("contour").clone();
    let (made, refused) = s.cam_engine.chamfer_features_for(&[rim.id]);
    assert!(refused.is_empty() && made.len() == 1);
    for f in [rim.id, made[0]] {
        let mut op = crate::cam::operations::CamOperation::base(crate::scene::object_id::OperationId(9000 + f.0), OperationKind::ContourMilling, "Op", f);
        op.depth = 1.0;
        s.cam_engine.operations.push(op);
    }
    s.cam_engine.recompute_order();
    // The bores change, the pocket gets wider on one side.
    let mut p = pocket(8.0);
    p.1.x += 5.0;
    plate(&step, SIZE, &[B1, (15.0, 45.0, 9.0, 12.0)], &[p]);
    assert!(s.reload_model(|_| Answer::Yes));
    import(&mut s);
    consistent(&s);
    let again = s.cam_engine.feature(rim.id).expect("contour again");
    assert!(near(again.dimensions.primary, 45.0) && again.inner_contour == rim.inner_contour && again.stable_key.starts_with("chain."), "{again:?}");
    let chamfer = s.cam_engine.feature(made[0]).expect("chamfer again");
    assert_eq!(chamfer.kind, FeatureKind::Chamfer);
    assert_eq!(s.cam_engine.operations.len(), 2);
}

/// A saved project whose file was changed: fitted, not put on blindly. The
/// file changed after it was loaded and the project saved then: still found.
#[test]
fn a_project_with_a_changed_file_is_fitted() {
    let tmp = tempfile::tempdir().unwrap();
    let step = tmp.path().join("p.step");
    plate(&step, SIZE, &[B1, B2], &[pocket(8.0)]);
    let mut s = planned(&step);
    s.cam.clamping.insert(0, crate::cam::confirmation::ClampingConfirmation { no_fixtures: true, confirmation: crate::cam::confirmation::Confirmation::now("x".into()) });
    plate(&step, SIZE, &[(15.0, 15.0, 7.0, 12.0), B2], &[]);
    let pp = tmp.path().join("p.camproj");
    crate::cam::save_cam_project(&pp, &s.project_for_save(&pp)).unwrap();
    let project = crate::cam::load_cam_project(&pp).unwrap();
    let mut t = AppState::new();
    t.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    assert_eq!(t.begin_project_load(&pp, project.clone(), &mut crate::app::commands::NativeDialogs), ProjectLoad::Asked);
    t.answer_question(true);
    import(&mut t);
    no_paths(&t);
    consistent(&t);
    assert_eq!(hole(&t, 7.0).id, hole(&s, 6.0).id);
    assert!(t.cam.clamping.is_empty());
    assert!(t.cam_engine.features.iter().all(|f| f.kind != FeatureKind::Pocket));
    assert!(t.show_error_modal && t.error.as_ref().unwrap().contains(t!("reload.gone")));
    assert!(t.cam.stock.is_some());

    // With the changed part loaded already: no less.
    let mut u = load(&step, None).unwrap();
    assert_eq!(u.begin_project_load(&pp, project, &mut crate::app::commands::NativeDialogs), ProjectLoad::Asked);
    u.answer_question(true);
    import(&mut u);
    assert_eq!(hole(&u, 7.0).id, hole(&s, 6.0).id);
}

/// Two clampings: no switching between the file before and the one now; the
/// reload keeps the first.
#[test]
fn later_clampings_are_left_out() {
    let tmp = tempfile::tempdir().unwrap();
    let step = tmp.path().join("p.step");
    plate(&step, SIZE, &[B1, B2], &[pocket(8.0)]);
    let mut s = planned(&step);
    let before = plan(&s);
    s.turn_over_clamping().unwrap();
    let (path, pose, _) = s.pending_reimport.take().unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
    s.apply_import(doc, scene, Some(pose));
    assert_eq!((s.clampings.len(), s.active_clamping), (2, 1));
    plate(&step, SIZE, &[(15.0, 15.0, 7.0, 12.0), B2], &[pocket(8.0)]);
    assert_eq!(s.switch_clamping(0), Err(t!("clamping.file_changed").to_string()));
    assert_eq!((s.clampings.len(), s.active_clamping), (2, 1));
    let mut asked = String::new();
    assert!(s.reload_model(|q| {
        asked = q.into();
        Answer::Yes
    }));
    assert!(asked.contains("1 später"), "{asked}");
    import(&mut s);
    assert!(s.clampings.is_empty() && s.active_clamping == 0);
    assert_eq!(plan(&s), before);
    no_paths(&s);
    consistent(&s);
}

/// A saved project whose part grew out of its stock: the project opens, the
/// stock is gone and said so; without a stock known how it was made.
#[test]
fn a_part_grown_out_of_its_stock_leaves_it() {
    let tmp = tempfile::tempdir().unwrap();
    let step = tmp.path().join("p.step");
    plate(&step, SIZE, &[B1, B2], &[pocket(8.0)]);
    let s = planned(&step);
    let project = s.project_for_save(&tmp.path().join("p.camproj"));
    plate(&step, (150.0, 60.0, 20.0), &[B1, B2], &[pocket(8.0)]);
    let mut t = AppState::new();
    t.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    let pp = tmp.path().join("p.camproj");
    assert_eq!(t.begin_project_load(&pp, project, &mut crate::app::commands::NativeDialogs), ProjectLoad::Asked);
    t.answer_question(true);
    import(&mut t);
    consistent(&t);
    assert_eq!(plan(&t), plan(&s));
    assert!(t.cam.stock.is_none() && t.error.as_ref().unwrap().contains(t!("reload.stock_too_small")), "{:?}", t.error);

    // Reloaded without knowing how the stock was made: the allowance stays.
    let mut u = planned(&tmp.path().join("p.step"));
    u.stock_origin = None;
    let size = u.cam.stock.as_ref().unwrap().aabb.size();
    plate(&step, (155.0, 60.0, 20.0), &[B1, B2], &[pocket(8.0)]);
    assert!(u.reload_model(|_| Answer::Yes));
    import(&mut u);
    let d = u.cam.stock.as_ref().unwrap().aabb.size() - size;
    assert!((d - dvec3(5.0, 0.0, 0.0)).length() < 1e-6, "{d:?}");
}

#[test]
fn depths_go_with_the_feature() {
    assert_eq!(new_depth(10.0, 10.0, 12.0), 12.0);
    assert_eq!(new_depth(10.5, 10.0, 12.0), 12.5);
    assert_eq!(new_depth(4.0, 10.0, 12.0), 4.0);
    assert_eq!(new_depth(4.0, 10.0, 3.0), 3.0);
    // Facing: depth 0 of the face, the operation's own.
    assert_eq!(new_depth(0.5, 0.0, 0.0), 0.5);
}

/// Sent again by the CAD: asked even where nothing is lost, „no“ keeps the
/// part, an unchanged file asks nothing.
#[test]
fn a_model_sent_again_is_always_asked_about() {
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("part.step");
    plate(&step, SIZE, &[B1], &[]);
    let mut s = load(&step, None).unwrap();
    s.last_path = Some(step.clone());
    assert!(s.can_ask_reload());
    s.ask_reload(&step);
    assert!(s.question.is_none(), "unchanged");
    plate(&step, SIZE, &[B1, B2], &[]);
    s.ask_reload(&step);
    assert!(s.question.is_some() && !s.can_ask_reload());
    s.answer_question(false);
    assert!(s.question.is_none() && s.pending_reimport.is_none(), "{}", s.status);
    s.ask_reload(&step);
    s.answer_question(true);
    import(&mut s);
    assert_eq!(hole(&s, 8.0).kind, FeatureKind::Hole);
    s.ask_reload(&step);
    assert!(s.question.is_none(), "loaded now");
}

/// Another file handed over: asked, and on „yes“ it is the part of this
/// window, with the plan carried over; „no“ leaves all as it was.
#[test]
fn another_file_can_be_the_changed_part() {
    let dir = tempfile::tempdir().unwrap();
    let (step, other) = (dir.path().join("part.step"), dir.path().join("other.step"));
    plate(&step, SIZE, &[B1, B2], &[pocket(8.0)]);
    let mut s = planned(&step);
    let before = plan(&s);
    plate(&other, SIZE, &[B1, B2, (15.0, 45.0, 7.0, 12.0)], &[pocket(8.0)]);
    s.ask_reload(&other);
    assert!(matches!(&s.question, Some(Question::OtherModel(p)) if *p == other));
    let q = s.other_model_question(&other);
    assert!(q.contains("part.step") && q.contains("other.step"), "{q}");
    s.answer_question(false);
    assert!(s.question.is_none() && s.pending_reimport.is_none() && plan(&s) == before);
    assert_eq!(s.model_path(), Some(step.clone()));
    // Gone before the answer: nothing is lost.
    s.ask_reload(&dir.path().join("gone.step"));
    s.answer_question(true);
    assert!(s.pending_reimport.is_none() && plan(&s) == before, "{}", s.status);
    s.ask_reload(&other);
    s.answer_question(true);
    import(&mut s);
    assert_eq!(s.model_path(), Some(other.clone()));
    assert_eq!(plan(&s), before);
    no_paths(&s);
    consistent(&s);
    // From now on that file is the one of this window.
    s.ask_reload(&other);
    assert!(s.question.is_none(), "loaded now");
    s.ask_reload(&step);
    assert!(matches!(s.question, Some(Question::OtherModel(_))));
}

/// The question of a model sent again waits while another dialog is open.
#[test]
fn a_model_sent_again_waits_for_other_dialogs() {
    let mut s = AppState::new();
    assert!(s.can_ask_reload());
    s.confirm_rerecognize = true;
    assert!(!s.can_ask_reload());
    s.confirm_rerecognize = false;
    s.restart_prompt = true;
    assert!(!s.can_ask_reload());
    s.restart_prompt = false;
    s.error = Some("x".into());
    assert!(!s.can_ask_reload());
}

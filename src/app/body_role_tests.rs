//! Roles of the bodies of a STEP file: what each of them means for the part
//! check, the collision check, the stock and the NC program; saving, loading,
//! old projects.

use super::fail_closed_tests::{BLOCK, PLATE, deepest_in_box, exported, let_through, line, run, shift, testdata};
use super::pose_survey_tests::load;
use crate::app::state::AppState;
use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::project::CamProjectFile;
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::scene::object::{BodyRole, ObjectKind};
use crate::scene::object_id::{CadObjectId, ToolpathId};
use glam::{DMat4, DVec3, dvec3};
use std::path::{Path, PathBuf};

const EXPORTS: [&str; 2] = ["export.wcs", "export.program"];

/// Writes a STEP file of `boxes`, one body each.
fn step_of(dir: &Path, name: &str, boxes: &[(DVec3, DVec3)]) -> PathBuf {
    use opencascade::primitives::Shape;
    let step = dir.join(name);
    let mut all = Shape::box_from_corners(boxes[0].0, boxes[0].1);
    for b in &boxes[1..] {
        all = all.union(&Shape::box_from_corners(b.0, b.1)).into();
    }
    crate::cad::step_io::write_step(&all, &step).unwrap();
    step
}

/// The body whose box ends at `max` (file coordinates).
fn body(s: &AppState, max: DVec3) -> CadObjectId {
    let o = shift(s);
    s.scene
        .objects
        .iter()
        .filter(|x| x.cad_body_id.is_some())
        .find(|x| crate::cam::session::world_aabb_of(&s.scene, x.id).is_some_and(|b| (b.max - max - o).length() < 0.05))
        .map(|x| x.id)
        .expect("body")
}

fn role(s: &AppState, id: CadObjectId) -> BodyRole {
    s.scene.get(id).unwrap().body_role().unwrap()
}

/// Plate and block, loaded, with these roles.
fn plate_and_block(dir: &Path, plate: BodyRole, block: BodyRole) -> AppState {
    let mut s = load(&step_of(dir, "two.step", &[PLATE, BLOCK]), None).unwrap();
    let (p, b) = (body(&s, PLATE.1), body(&s, BLOCK.1));
    s.set_body_role(&[p], plate);
    s.set_body_role(&[b], block);
    assert_eq!((role(&s, p), role(&s, b)), (plate, block));
    s
}

fn plan(s: &mut AppState) {
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
    crate::app::commands::create_stock_from_spec(s).unwrap();
    run(s, "plan.auto");
    run(s, "plan.toolpaths");
}

fn activate_first(s: &mut AppState) {
    let id = s.cam_engine.operations.iter().find_map(|o| o.toolpath_id);
    assert!(id.is_some(), "no path: {:?}", s.cam_engine.operations.iter().map(|o| (&o.name, &o.strategy_notes)).collect::<Vec<_>>());
    s.cam.active_toolpath = id;
}

fn gate(s: &AppState) -> Result<(), String> {
    let id = s.cam.active_toolpath.expect("active path");
    s.cam.assert_body_roles(&s.cam_engine, &s.scene, s.document.as_ref(), id)
}

/// Every way out is refused, and says `why`.
#[track_caller]
fn refused(s: &mut AppState, why: &str) {
    for cmd in EXPORTS {
        match exported(s, cmd) {
            Ok(_) => panic!("{cmd} released"),
            Err(e) => assert!(e.contains(why), "{cmd}: „{e}“ without „{why}“"),
        }
    }
}

/// The end mill of the table nearest to Ø10.
fn end_mill(s: &AppState) -> crate::cam::tool::CuttingToolSpec {
    let mut all: Vec<_> = s.cam.tools.values().filter(|t| t.kind == crate::cam::tool::ToolKind::EndMill).collect();
    all.sort_by(|a, b| (a.diameter - 10.0).abs().total_cmp(&(b.diameter - 10.0).abs()));
    all.first().copied().cloned().unwrap_or_else(|| panic!("no end mill: {:?}", s.cam.tools.values().map(|t| (t.kind, t.diameter)).collect::<Vec<_>>()))
}

/// The export's collision check of a feed at Z 25 through where the block is.
fn collides_with_block(s: &AppState) -> Result<(), String> {
    let o = shift(s);
    let tool = end_mill(s);
    let p = |x: f64, z: f64, m| ToolpathPoint::xyz(dvec3(x, 30.0, z) + o, m);
    let path = Toolpath::new(ToolpathId(1), "t", vec![p(-20.0, 60.0, MotionType::Rapid), p(-20.0, 25.0, MotionType::Feed), p(120.0, 25.0, MotionType::Feed), p(120.0, 60.0, MotionType::Feed)]);
    s.cam.assert_export_motion_safe(&s.cam_engine, &path, &tool, DVec3::Z, &s.scene)
}

#[test]
fn one_body_is_the_part_and_several_are_open() {
    let s = load(&testdata("feature_gallery.step"), None).unwrap();
    let roles: Vec<_> = s.body_role_records().iter().map(|r| r.role).collect();
    assert_eq!(roles, [BodyRole::FinishedPart]);
    assert_eq!(s.unclassified_notice(), None);
    let dir = tempfile::tempdir().unwrap();
    let s = load(&step_of(dir.path(), "two.step", &[PLATE, BLOCK]), None).unwrap();
    let roles: Vec<_> = s.body_role_records().iter().map(|r| r.role).collect();
    assert_eq!(roles, [BodyRole::Unclassified; 2]);
    assert!(s.unclassified_notice().is_some());
}

/// Which bodies the part check guards, and what the part and its stock are.
#[test]
fn each_role_in_the_part_check_and_the_stock() {
    let dir = tempfile::tempdir().unwrap();
    for r in BodyRole::ALL {
        let s = plate_and_block(dir.path(), BodyRole::FinishedPart, r);
        let o = shift(&s);
        let through_block = line(dvec3(-10.0, 30.0, 22.0) + o, dvec3(110.0, 30.0, 22.0) + o);
        let into_plate = line(dvec3(-10.0, 8.0, 18.0) + o, dvec3(110.0, 8.0, 18.0) + o);
        assert_eq!(let_through(&s, &through_block), !r.is_part(), "{r:?}: through the block");
        assert!(!let_through(&s, &into_plate), "{r:?}: the plate stays guarded");
        let top = |ids: &[CadObjectId]| crate::cam::CamSession::union_cad_aabb(&s.scene, ids).unwrap().max.z - o.z;
        let part_top = if r.is_part() { BLOCK.1.z } else { PLATE.1.z };
        let stock_top = if r.is_part() || r == BodyRole::Stock { BLOCK.1.z } else { PLATE.1.z };
        assert!((top(&s.scene.part_object_ids()) - part_top).abs() < 1e-3, "{r:?}: part");
        assert!((top(&s.scene.stock_source_ids()) - stock_top).abs() < 1e-3, "{r:?}: stock");
    }
}

/// Collision with the block is refused by the 3D check exactly when it is a
/// fixture.
#[test]
fn only_a_fixture_is_in_the_collision_check() {
    let dir = tempfile::tempdir().unwrap();
    for r in [BodyRole::Stock, BodyRole::Fixture, BodyRole::Reference] {
        let mut s = plate_and_block(dir.path(), BodyRole::FinishedPart, r);
        s.cam.sync_tools_from_library(&mut s.scene).unwrap();
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        let res = collides_with_block(&s);
        assert_eq!(res.is_err(), r == BodyRole::Fixture, "{r:?}: {res:?}");
    }
}

/// Planned and exported with every role of the block.
#[test]
fn nc_program_for_every_role_of_the_second_body() {
    let dir = tempfile::tempdir().unwrap();
    for r in BodyRole::ALL {
        let mut s = plate_and_block(dir.path(), BodyRole::FinishedPart, r);
        plan(&mut s);
        let o = shift(&s);
        if matches!(r, BodyRole::FinishedPart | BodyRole::Unclassified | BodyRole::Fixture) {
            let cut = deepest_in_box(&s, (BLOCK.0 + o, BLOCK.1 + o));
            assert!(cut.is_none() || r == BodyRole::Fixture, "{r:?}: {cut:?}");
            if cut.is_some() {
                // The plan does not know every fixture; the program must.
                let e = exported(&mut s, "export.program").expect_err("through the fixture");
                eprintln!("{r:?}: {e}");
            }
        }
        if r == BodyRole::Unclassified {
            activate_first(&mut s);
            refused(&mut s, "ohne Rolle");
            continue;
        }
        let block = s.scene.get(body(&s, BLOCK.1)).unwrap().cad_body_id.unwrap();
        if !r.is_part() {
            let on_it = s.cam_engine.operations.iter().filter(|o| s.cam_engine.feature(o.feature_id).is_some_and(|f| f.body_id == block)).count();
            assert_eq!(on_it, 0, "{r:?}: operations on the block");
        }
        if matches!(r, BodyRole::Stock | BodyRole::Reference | BodyRole::FinishedPart) {
            activate_first(&mut s);
            gate(&s).unwrap_or_else(|e| panic!("{r:?}: {e}"));
        }
        if matches!(r, BodyRole::Stock | BodyRole::Reference) {
            exported(&mut s, "export.program").unwrap_or_else(|e| panic!("{r:?}: {e}"));
        }
    }
}

/// A vice in one body, round the plate and below its top: its box holds the
/// whole plate, the body does not. Facing is released; a path through a jaw
/// is not.
#[test]
fn a_vice_in_one_body_is_checked_by_its_shape() {
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("vice.step");
    let b = |x0: f64, y0: f64, z0: f64, x1: f64, y1: f64, z1: f64| Shape::box_from_corners(dvec3(x0, y0, z0), dvec3(x1, y1, z1));
    let vice: Shape = b(0.0, -30.0, -20.0, 100.0, 90.0, -0.1).union(&b(0.0, -30.0, -20.0, 100.0, -5.0, 10.0)).into();
    let vice: Shape = vice.union(&b(0.0, 65.0, -20.0, 100.0, 90.0, 10.0)).into();
    let all: Shape = vice.union(&Shape::box_from_corners(PLATE.0, PLATE.1)).into();
    crate::cad::step_io::write_step(&all, &step).unwrap();
    let mut s = load(&step, None).unwrap();
    assert_eq!(s.document.as_ref().unwrap().bodies.len(), 2);
    let (plate, vice) = (body(&s, PLATE.1), body(&s, dvec3(100.0, 90.0, 10.0)));
    s.set_body_role(&[plate], BodyRole::FinishedPart);
    s.set_body_role(&[vice], BodyRole::Fixture);
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run(&mut s, "plan.auto");
    // Facing alone: a contour would need more room beside the plate.
    let other: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind != crate::cam::OperationKind::FaceMilling).map(|o| o.id).collect();
    for id in other {
        s.cam_engine.operation_mut(id).unwrap().enabled = false;
    }
    run(&mut s, "plan.toolpaths");
    activate_first(&mut s);
    exported(&mut s, "export.wcs").expect("facing over the vice");
    let o = shift(&s);
    let tool = end_mill(&s);
    let p = |x: f64, z: f64| ToolpathPoint::xyz(dvec3(x, 78.0, z) + o, MotionType::Feed);
    let path = Toolpath::new(ToolpathId(1), "t", vec![p(-20.0, 40.0), p(-20.0, 5.0), p(120.0, 5.0)]);
    let e = s.cam.assert_export_motion_safe(&s.cam_engine, &path, &tool, DVec3::Z, &s.scene).unwrap_err();
    eprintln!("{e}");
}

/// Raw stock the program's stock leaves out: no program.
#[test]
fn the_stock_must_hold_the_raw_body() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = plate_and_block(dir.path(), BodyRole::FinishedPart, BodyRole::Reference);
    plan(&mut s);
    activate_first(&mut s);
    gate(&s).unwrap();
    let block = body(&s, BLOCK.1);
    // Behind the app's back: the paths stay.
    s.scene.set_body_role(block, BodyRole::Stock);
    refused(&mut s, "enthält");
    s.cam.stock = None;
    assert!(gate(&s).is_err(), "no stock at all");
}

/// No finished part, or a path on a body that is none: no program.
#[test]
fn a_program_needs_a_finished_part_under_its_path() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = plate_and_block(dir.path(), BodyRole::FinishedPart, BodyRole::FinishedPart);
    plan(&mut s);
    activate_first(&mut s);
    gate(&s).unwrap();
    let active = s.cam.active_toolpath;
    let of = s.cam_engine.operations.iter().find(|o| o.toolpath_id == active).unwrap().feature_id;
    let of = s.cam_engine.feature(of).unwrap().body_id;
    let mine = s.scene.objects.iter().find(|o| o.cad_body_id == Some(of)).unwrap().id;
    let bodies = [body(&s, PLATE.1), body(&s, BLOCK.1)];
    for r in [BodyRole::Fixture, BodyRole::Reference, BodyRole::Stock] {
        s.scene.set_body_role(mine, r);
        refused(&mut s, "wird nicht gefräst");
        for b in bodies {
            s.scene.set_body_role(b, r);
        }
        refused(&mut s, "Kein Körper ist als Fertigteil");
        for b in bodies {
            s.scene.set_body_role(b, BodyRole::FinishedPart);
        }
    }
    gate(&s).unwrap();
}

/// Operations made before the body became a fixture get no path, with the
/// reason.
#[test]
fn no_path_on_a_fixture() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = plate_and_block(dir.path(), BodyRole::FinishedPart, BodyRole::FinishedPart);
    plan(&mut s);
    let ids = [body(&s, PLATE.1), body(&s, BLOCK.1)];
    s.set_body_role(&ids, BodyRole::Fixture);
    assert!(s.cam_engine.operations.iter().all(|o| o.toolpath_id.is_none()), "the paths are dropped");
    run(&mut s, "plan.toolpaths");
    assert!(!s.cam_engine.operations.is_empty());
    for o in s.cam_engine.operations.iter().filter(|o| o.enabled) {
        assert!(o.toolpath_id.is_none(), "{} has a path", o.name);
        assert!(o.strategy_notes.iter().any(|n| n.contains("wird nicht gefräst")), "{}: {:?}", o.name, o.strategy_notes);
    }
}

/// A fixture whose geometry is not there cannot be avoided: no program.
#[test]
fn a_fixture_without_geometry_blocks() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = plate_and_block(dir.path(), BodyRole::FinishedPart, BodyRole::Reference);
    plan(&mut s);
    activate_first(&mut s);
    let block = body(&s, BLOCK.1);
    s.scene.set_body_role(block, BodyRole::Fixture);
    let mesh = s.scene.get(block).unwrap().mesh_id.unwrap();
    s.scene.render_meshes.remove(&mesh);
    refused(&mut s, "ohne prüfbare Geometrie");
}

/// The gallery with each role: a program for the finished part only.
#[test]
fn the_gallery_in_every_role() {
    let mut s = super::pose_survey_tests::plan_with(&testdata("feature_gallery.step"), &[]);
    activate_first(&mut s);
    let id = s.scene.model_object_ids()[0];
    exported(&mut s, "export.program").expect("finished part");
    for (r, why) in [
        (BodyRole::Unclassified, "ohne Rolle"),
        (BodyRole::Fixture, "Kein Körper ist als Fertigteil"),
        (BodyRole::Reference, "Kein Körper ist als Fertigteil"),
        (BodyRole::Stock, "Kein Körper ist als Fertigteil"),
    ] {
        s.scene.set_body_role(id, r);
        refused(&mut s, why);
    }
    s.scene.set_body_role(id, BodyRole::FinishedPart);
    exported(&mut s, "export.program").expect("finished part again");
}

// ---- saving, loading, old files ---------------------------------------------

fn run_queued_import(s: &mut AppState) {
    let (path, pose, _) = s.pending_reimport.take().unwrap_or_else(|| panic!("no import: {}", s.status));
    let pose = (pose != DMat4::IDENTITY).then_some(pose);
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, pose).unwrap();
    s.last_path = Some(path);
    s.apply_import(doc, scene, pose);
    if s.pending_project.is_some() {
        s.finish_project_load();
    }
}

fn load_into(mut s: AppState, at: &Path, p: CamProjectFile, answer: bool) -> AppState {
    struct D(bool);
    impl crate::app::commands::FileDialogs for D {
        fn pick_step(&mut self) -> Option<PathBuf> { None }
        fn pick_toolpath(&mut self) -> Option<PathBuf> { None }
        fn save_toolpath(&mut self) -> Option<PathBuf> { None }
        fn save_collision_report(&mut self) -> Option<PathBuf> { None }
        fn pick_project(&mut self) -> Option<PathBuf> { None }
        fn save_project(&mut self) -> Option<PathBuf> { None }
        fn confirm(&mut self, _: &str) -> crate::app::commands::Answer { self.0.into() }
    }
    if s.begin_project_load(at, p, &mut D(answer)) == crate::app::project_io::ProjectLoad::Queued {
        run_queued_import(&mut s);
    }
    s
}

fn fresh() -> AppState {
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    s
}

fn roles(s: &AppState) -> Vec<BodyRole> {
    s.body_role_records().iter().map(|r| r.role).collect()
}

#[test]
fn roles_are_saved_and_loaded() {
    let dir = tempfile::tempdir().unwrap();
    let at = dir.path().join("p.camproj");
    for r in BodyRole::ALL {
        let s = plate_and_block(dir.path(), BodyRole::FinishedPart, r);
        crate::cam::project::save_cam_project(&at, &s.project_for_save(&at)).unwrap();
        let p = crate::cam::project::load_cam_project(&at).unwrap();
        // Only a body that is not the part keeps an older program out.
        assert_eq!(p.version, if r == BodyRole::FinishedPart { 3 } else { 4 });
        assert_eq!(p.body_roles.len(), 2);
        // Into an empty program, and onto the model loaded without roles.
        let t = load_into(fresh(), &at, p.clone(), true);
        assert_eq!(roles(&t), roles(&s), "{r:?}");
        assert_eq!(t.unclassified_notice().is_some(), r == BodyRole::Unclassified);
        let t = load_into(load(&dir.path().join("two.step"), None).unwrap(), &at, p, true);
        assert_eq!(roles(&t), roles(&s), "{r:?}, loaded before");
    }
}

/// Files from before the roles: their bodies were all checked as the finished
/// part, and are again.
#[test]
fn a_project_from_before_the_roles_is_all_finished_part() {
    let dir = tempfile::tempdir().unwrap();
    let at = dir.path().join("p.camproj");
    let s = plate_and_block(dir.path(), BodyRole::FinishedPart, BodyRole::Fixture);
    let mut v = serde_json::to_value(s.project_for_save(&at)).unwrap();
    v["version"] = 3.into();
    v.as_object_mut().unwrap().remove("body_roles");
    std::fs::write(&at, v.to_string()).unwrap();
    let p = crate::cam::project::load_cam_project(&at).unwrap();
    let t = load_into(fresh(), &at, p.clone(), true);
    assert_eq!(roles(&t), [BodyRole::FinishedPart; 2]);
    // Saved again, it is a file with roles.
    assert_eq!(t.project_for_save(&at).body_roles.len(), 2);
    // Its STEP file changed since: nobody knows these bodies.
    step_of(dir.path(), "two.step", &[PLATE, (BLOCK.0, BLOCK.1 + DVec3::X)]);
    let t = load_into(fresh(), &at, p, true);
    assert_eq!(roles(&t), [BodyRole::Unclassified; 2]);
    // Version 2 names no STEP file: the loaded model stays as it is.
    v["version"] = 2.into();
    v.as_object_mut().unwrap().remove("workpiece");
    let p: CamProjectFile = serde_json::from_value(v).unwrap();
    let t = load_into(load(&dir.path().join("two.step"), None).unwrap(), &at, p, true);
    assert_eq!(roles(&t), [BodyRole::Unclassified; 2]);
}

#[test]
fn an_old_project_of_one_body_stays_released() {
    let dir = tempfile::tempdir().unwrap();
    let at = dir.path().join("p.camproj");
    let step = dir.path().join("gallery.step");
    std::fs::copy(testdata("feature_gallery.step"), &step).unwrap();
    let s = load(&step, None).unwrap();
    let mut v = serde_json::to_value(s.project_for_save(&at)).unwrap();
    v["version"] = 3.into();
    v.as_object_mut().unwrap().remove("body_roles");
    let t = load_into(fresh(), &at, serde_json::from_value(v).unwrap(), true);
    assert_eq!(roles(&t), [BodyRole::FinishedPart]);
}

/// A changed STEP file: the body that moved loses its role, the other keeps it.
#[test]
fn a_changed_body_does_not_inherit_a_role() {
    let dir = tempfile::tempdir().unwrap();
    let at = dir.path().join("p.camproj");
    let s = plate_and_block(dir.path(), BodyRole::FinishedPart, BodyRole::Reference);
    let p = s.project_for_save(&at);
    step_of(dir.path(), "two.step", &[PLATE, (BLOCK.0 + DVec3::X, BLOCK.1 + DVec3::X)]);
    let t = load_into(fresh(), &at, p, true);
    assert_eq!(role(&t, body(&t, PLATE.1)), BodyRole::FinishedPart);
    assert_eq!(role(&t, body(&t, BLOCK.1 + DVec3::X)), BodyRole::Unclassified);
}

/// Turned: the same bodies, the same roles. Another file: none of them.
#[test]
fn roles_stay_when_the_part_is_turned() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = plate_and_block(dir.path(), BodyRole::FinishedPart, BodyRole::Fixture);
    let was = roles(&s);
    let c = crate::app::part_pose::rotate_z_pose(&s, 1).unwrap();
    assert!(s.request_repose(c, |_| true));
    run_queued_import(&mut s);
    assert_eq!(roles(&s), was);
    let other = step_of(dir.path(), "other.step", &[PLATE, BLOCK]);
    s.pending_reimport = Some((other, DMat4::IDENTITY, String::new()));
    run_queued_import(&mut s);
    assert_eq!(roles(&s), [BodyRole::Unclassified; 2]);
}

#[test]
fn a_role_is_undone_and_done_again() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = plate_and_block(dir.path(), BodyRole::FinishedPart, BodyRole::FinishedPart);
    plan(&mut s);
    let paths = |s: &AppState| s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).count();
    let (n, block) = (paths(&s), body(&s, BLOCK.1));
    assert!(n > 0);
    let look = s.scene.get(block).unwrap().material_id;
    s.set_body_role(&[block], BodyRole::Fixture);
    assert_ne!(s.scene.get(block).unwrap().material_id, look);
    assert_eq!(paths(&s), 0);
    assert!(s.undo());
    assert_eq!((role(&s, block), paths(&s)), (BodyRole::FinishedPart, n));
    assert_eq!(s.scene.get(block).unwrap().material_id, look);
    assert!(s.redo());
    assert_eq!((role(&s, block), paths(&s)), (BodyRole::Fixture, 0));
}

/// A role on the assembly goes to all its bodies.
#[test]
fn the_assembly_gives_its_bodies_a_role() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = load(&step_of(dir.path(), "two.step", &[PLATE, BLOCK]), None).unwrap();
    let root = s.scene.objects.iter().find(|o| o.kind == ObjectKind::Assembly).unwrap().id;
    s.set_body_role(&[root], BodyRole::FinishedPart);
    assert_eq!(roles(&s), [BodyRole::FinishedPart; 2]);
    assert_eq!(s.unclassified_notice(), None);
}

//! Clampings (2026-12-23): turning the planned part over into a new
//! clamping whose stock is what the one before leaves.

use crate::app::project_io::ProjectLoad;
use crate::app::state::AppState;
use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::stock::{StockBox, StockShape};
use crate::geometry::bounding_box::Aabb;
use glam::{DMat4, DVec3, dvec3};
use std::path::{Path, PathBuf};

/// Dialogs of a headless run: programs written to `0`, nothing picked.
struct Headless(PathBuf);
impl crate::app::commands::FileDialogs for Headless {
    fn pick_step(&mut self) -> Option<PathBuf> {
        None
    }
    fn pick_toolpath(&mut self) -> Option<PathBuf> {
        None
    }
    fn save_toolpath(&mut self) -> Option<PathBuf> {
        Some(self.0.clone())
    }
    fn save_collision_report(&mut self) -> Option<PathBuf> {
        None
    }
    fn pick_project(&mut self) -> Option<PathBuf> {
        None
    }
    fn save_project(&mut self) -> Option<PathBuf> {
        None
    }
}

fn run(s: &mut AppState, cmd: &str) {
    let mut d = Headless(PathBuf::new());
    crate::app::commands::run(cmd, s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
    eprintln!("{cmd}: {}", s.status);
}

fn program(s: &mut AppState) -> String {
    let dir = tempfile::tempdir().unwrap();
    let out = dir.path().join("p.ngc");
    let mut d = Headless(out.clone());
    crate::app::commands::run("export.program", s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
    std::fs::read_to_string(&out).unwrap_or_else(|_| panic!("no program: {}", s.status))
}

/// The program without its header (file name, date).
fn moves(p: &str) -> Vec<String> {
    p.lines().filter(|l| !l.trim_start().starts_with('(')).map(str::to_string).collect()
}

/// What the application does for a queued import (and a queued project).
#[track_caller]
fn run_queued_import(s: &mut AppState) {
    let (path, pose, _) = s.pending_reimport.take().unwrap_or_else(|| panic!("no queued import: {}", s.status));
    let pose = (pose != DMat4::IDENTITY).then_some(pose);
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, pose).expect("import");
    s.last_path = Some(path);
    s.apply_import(doc, scene, pose);
    if s.pending_project.is_some() {
        s.finish_project_load();
    }
}

fn planned(rel: &str) -> AppState {
    planned_at(&Path::new(env!("CARGO_MANIFEST_DIR")).join(rel), 0.0)
}

/// The part of `p` with a stock `below` mm under it, planned with paths.
fn planned_at(p: &Path, below: f64) -> AppState {
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    s.last_path = Some(p.to_path_buf());
    s.apply_import(doc, scene, None);
    s.stock_spec.z_neg = below;
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    s
}

/// 60 × 40 × 20 plate, a 20 × 20 × 8 pocket on top, a 20 × 20 × 6 one on
/// its underside: work for both clampings (written into `dir`).
fn two_sided_plate(dir: &Path) -> PathBuf {
    use opencascade::primitives::Shape;
    let mut part: Shape = Shape::box_from_corners(DVec3::ZERO, dvec3(60.0, 40.0, 20.0));
    for (a, b) in [(dvec3(8.0, 10.0, 12.0), dvec3(28.0, 30.0, 21.0)), (dvec3(34.0, 10.0, -1.0), dvec3(54.0, 30.0, 6.0))] {
        part = part.subtract(&Shape::box_from_corners(a, b)).into();
    }
    let path = dir.join("platte_zwei_seiten.step");
    crate::cad::step_io::write_step(&part, &path).unwrap();
    path
}

/// In the viewport only the clamping worked on: one model, its stock, its
/// paths, its rest material.
fn only_this_clamping(s: &AppState, stock: &Aabb) {
    assert_eq!(s.model_object_ids().len(), s.document.as_ref().unwrap().bodies.len());
    let st = s.cam.stock.as_ref().unwrap().aabb;
    assert!((st.min - stock.min).abs().max_element() < 1e-6 && (st.max - stock.max).abs().max_element() < 1e-6, "{st:?} · {stock:?}");
    let with_path: std::collections::HashSet<_> = s.cam_engine.operations.iter().filter_map(|o| o.toolpath_id).collect();
    assert!(s.cam.toolpaths.keys().all(|t| with_path.contains(t)), "paths of another clamping shown");
    if let Some(r) = &s.cam.rest3d {
        assert!((r.bounds.min - st.min).abs().max_element() < 1.0 && (r.bounds.max - st.max).abs().max_element() < 1.0, "rest of another clamping: {:?}", r.bounds);
    }
}

fn part_box(s: &AppState) -> Aabb {
    crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap()
}

#[test]
fn a_column_stock_turns_over_and_moves() {
    let bounds = Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(4.0, 2.0, 10.0) };
    // Four columns in X, two in Y: a step (low left, high right), a gap.
    let mut cols = vec![vec![[0.0, 5.0]]; 8];
    cols[3] = vec![[0.0, 10.0]];
    cols[7] = vec![[0.0, 2.0], [6.0, 10.0]];
    let s = StockBox::from_columns(bounds, 4, 2, cols).unwrap();
    assert_eq!(s.aabb, bounds);
    assert!(s.contains_world(dvec3(3.5, 0.5, 8.0)) && !s.contains_world(dvec3(0.5, 0.5, 8.0)));
    assert!(!s.contains_world(dvec3(3.5, 1.5, 4.0)) && s.contains_world(dvec3(3.5, 1.5, 7.0)));
    assert_eq!(s.ray_solid_interval(dvec3(3.5, 1.5, 20.0), -DVec3::Z), Some((10.0, 20.0)));
    assert_eq!(s.ray_solid_interval(dvec3(3.5, 1.5, 20.0), DVec3::X), None);
    assert!((s.volume() - (6.0 * 5.0 + 10.0 + 6.0)).abs() < 1e-9);
    // Turned over about the line along X through (·, 1, 5): y and z turn round.
    let c = dvec3(0.0, 1.0, 5.0);
    let turn = DMat4::from_translation(c) * DMat4::from_rotation_x(std::f64::consts::PI) * DMat4::from_translation(-c);
    let t = s.moved_square(turn, 1000).unwrap();
    assert!((t.aabb.min - bounds.min).abs().max_element() < 1e-9 && (t.aabb.max - bounds.max).abs().max_element() < 1e-9, "{:?}", t.aabb);
    assert!((t.volume() - s.volume()).abs() < 1e-9);
    for p in [dvec3(3.5, 0.5, 8.0), dvec3(0.5, 0.5, 8.0), dvec3(3.5, 1.5, 4.0), dvec3(3.5, 1.5, 7.0), dvec3(1.5, 1.5, 1.0)] {
        assert_eq!(s.contains_world(p), t.contains_world(dvec3(p.x, 2.0 - p.y, 10.0 - p.z)), "{p}");
    }
    let m = t.clone().translated(dvec3(1.0, 2.0, 3.0));
    assert!(m.contains_world(dvec3(4.5, 2.5, 5.5)) == t.contains_world(dvec3(3.5, 0.5, 2.5)));
    assert!((m.aabb.min - dvec3(1.0, 2.0, 3.0)).abs().max_element() < 1e-9);
    // Kept in a project file.
    let back: StockBox = serde_json::from_str(&serde_json::to_string(&m).unwrap()).unwrap();
    assert_eq!(back, m);
}

/// The simulated part gets exact outer faces: where the material ends near
/// the part's face (allowance milled away) it is that face, near the stock's
/// face (allowance left) that one; inside, the columns stay.
#[test]
fn the_finished_stock_is_the_part_plus_the_allowance_left() {
    let raw = Aabb { min: dvec3(-2.0, -2.0, 0.0), max: dvec3(22.0, 12.0, 14.0) };
    let part = Aabb { min: dvec3(0.0, 0.0, 2.0), max: dvec3(20.0, 10.0, 12.0) };
    // As simulated: 0.5 mm columns over the stock, the sides milled to
    // about the part, the top faced to about 12, the 2 mm below left, a
    // bore through the middle.
    let (nx, ny) = (48, 28);
    let mut cols = vec![Vec::new(); nx * ny];
    for iy in 0..ny {
        for ix in 0..nx {
            let (x, y) = (-2.0 + (ix as f64 + 0.5) * 0.5, -2.0 + (iy as f64 + 0.5) * 0.5);
            let inside = (-0.1..=20.1).contains(&x) && (-0.1..=10.1).contains(&y);
            let bore = (x - 10.0).hypot(y - 5.0) < 2.0;
            cols[ix + iy * nx] = match (inside, bore) {
                (true, false) => vec![[0.03, 11.93]],
                (true, true) => vec![],
                _ => vec![[0.03, 1.97]],
            };
        }
    }
    let sim = StockBox::from_columns(raw, nx, ny, cols).unwrap();
    let f = sim.fitted_to_part(&part, &raw).unwrap();
    // The rim below goes out to the stock's sides: those stay.
    assert_eq!(f.aabb, Aabb { min: raw.min, max: dvec3(raw.max.x, raw.max.y, part.max.z) });
    assert!(f.contains_world(dvec3(5.0, 5.0, 11.99)) && f.contains_world(dvec3(5.0, 5.0, 0.01)));
    assert!(!f.contains_world(dvec3(10.0, 5.0, 6.0)), "the bore stays open");
    assert!(!f.contains_world(dvec3(-1.0, 5.0, 6.0)) && f.contains_world(dvec3(-1.0, 5.0, 1.0)));
    // Without the rim (milled through): the sides are the part's.
    let no_rim: Vec<_> = (0..nx * ny)
        .map(|i| {
            let (x, y) = (-2.0 + ((i % nx) as f64 + 0.5) * 0.5, -2.0 + ((i / nx) as f64 + 0.5) * 0.5);
            if (-0.1..=20.1).contains(&x) && (-0.1..=10.1).contains(&y) { vec![[0.03, 11.93]] } else { vec![] }
        })
        .collect();
    let f = StockBox::from_columns(raw, nx, ny, no_rim).unwrap().fitted_to_part(&part, &raw).unwrap();
    assert_eq!(f.aabb, Aabb { min: dvec3(part.min.x, part.min.y, raw.min.z), max: part.max });
}

/// The part planned and milled in its first clamping is turned over: the
/// stock of the second one is what the first leaves, turned with the part
/// and lying on the table; each clamping keeps its plan and program, also
/// switched between and saved.
#[test]
fn the_part_turned_over_takes_the_milled_part_as_stock() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = planned_at(&two_sided_plate(dir.path()), 2.0);
    assert!(!s.cam.toolpaths.is_empty(), "{}", s.status);
    assert!(s.clamping_names().is_none() && s.turn_over_blocked().is_none(), "{:?}", s.turn_over_refusal());
    let first = program(&mut s);
    let finished = s.finished_part_stock().unwrap();
    assert!(matches!(finished.shape, StockShape::Columns { .. }));
    let raw = s.cam.stock.clone().unwrap();
    // Outside: the part plus the allowance left (the 2 mm below), exactly.
    let part_1 = part_box(&s);
    // Faced on top: the part's top. Below: the 2 mm the first clamping
    // cannot reach, and with them a rim the width of the stock (the contour
    // goes down to the part's underside only).
    let want = Aabb { min: raw.aabb.min, max: dvec3(raw.aabb.max.x, raw.aabb.max.y, part_1.max.z) };
    assert!((finished.aabb.min - want.min).abs().max_element() < 1e-9 && (finished.aabb.max - want.max).abs().max_element() < 1e-9, "{:?} · {want:?}", finished.aabb);
    assert!(finished.volume() < raw.volume() - 1.0, "{} · {}", finished.volume(), raw.volume());
    let old = crate::app::part_pose::model_world_pose(&s).unwrap();
    let ops_1 = s.cam_engine.operations.len();

    run(&mut s, "clamping.turn_over");
    assert!(s.pending_reimport.is_some(), "{}", s.status);
    run_queued_import(&mut s);
    eprintln!("turned: {}", s.status);
    assert_eq!(s.clamping_names().map(|(n, k)| (n.len(), k)), Some((2, 1)));
    let stock = s.cam.stock.clone().expect("stock of the clamping before");
    assert!(matches!(stock.shape, StockShape::Columns { .. }), "{}", stock.shape_kind_label());
    assert!((stock.volume() - finished.volume()).abs() < 1e-6 * finished.volume());
    assert!((stock.aabb.min.z - s.cam.stock_floor_z()).abs() < 1e-6, "on the table: {}", stock.aabb.min.z);
    // The material went the part's way: a point of the milled part is one
    // of the new stock where the part took it.
    let moved = crate::app::part_pose::model_world_pose(&s).unwrap() * old.inverse();
    let (_, r, _) = moved.to_scale_rotation_translation();
    assert!(r.dot(glam::DQuat::from_rotation_x(std::f64::consts::PI)).abs() > 1.0 - 1e-9);
    let b = finished.aabb;
    let (mut inside, mut checked) = (0, 0);
    for i in 0..4000u32 {
        let f = |k: u32| ((i.wrapping_mul(2654435761).wrapping_add(k * 40503) % 1000) as f64 + 0.5) / 1000.0;
        let p = b.min + (b.max - b.min) * dvec3(f(1), f(2), f(3));
        let q = moved.transform_point3(p);
        // Off the column edges (a column is a ray through its middle).
        checked += 1;
        if finished.contains_world(p) {
            inside += 1;
        }
        assert_eq!(finished.contains_world(p), stock.contains_world(q), "{p} → {q}");
    }
    assert!(inside > 100 && inside < checked, "{inside}/{checked}");
    let part = part_box(&s);
    assert!(part.min.z >= stock.aabb.min.z - 1e-6 && part.max.z <= stock.aabb.max.z + 1e-6);
    assert!((stock.aabb.max.z - part.max.z - 2.0).abs() < 1e-9 && (stock.aabb.min.z - part.min.z).abs() < 1e-9, "{part:?} · {:?}", stock.aabb);
    assert!(s.cam_engine.operations.is_empty() && s.cam.toolpaths.is_empty(), "a plan of its own");

    // The second clamping planned and exported: its program is its own.
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    assert!(!s.cam.toolpaths.is_empty(), "{}", s.status);
    assert_eq!(crate::app::commands::program_stem(&s), format!("toolpath_{}", t!("clamping.file_stem", n = 2)));
    let second = program(&mut s);
    assert_ne!(moves(&first), moves(&second));
    let head = second.lines().next().unwrap();
    let said = t!("clamping.program_comment", name = t!("clamping.name_turned", n = 2).to_string(), total = 2).to_string();
    assert!(head.contains(&crate::cam::export_fidelity::comment_text(&said)), "{head}");
    assert!(!first.lines().next().unwrap().contains(t!("clamping.name", n = 1).to_string().as_str()));
    // It faces the 2 mm below the part (now on top) and mills the pocket of
    // the underside, down to 6 mm under the face; the outer contour was
    // milled before.
    let top = part_box(&s).max.z;
    let deepest = |s: &AppState| s.cam.toolpaths.values().flat_map(|t| t.points.iter()).map(|p| p.position.z).fold(f64::INFINITY, f64::min);
    assert!((deepest(&s) - (top - 6.0)).abs() < 0.3, "deepest {} top {top}", deepest(&s));
    assert!(s.cam_engine.operations.iter().any(|o| o.toolpath_id.is_some() && o.kind == crate::cam::OperationKind::FaceMilling), "{}", s.status);
    let ops_2 = s.cam_engine.operations.len();

    // Back to the first: its pose, stock, plan and program.
    assert!(s.switch_clamping(1).is_err());
    let load = s.switch_clamping(0).unwrap();
    if load == ProjectLoad::Queued {
        run_queued_import(&mut s);
    }
    assert_eq!(s.clamping_names().map(|(_, k)| k), Some(0), "{}", s.status);
    assert_eq!(s.cam.stock.as_ref().unwrap().shape_kind_label(), raw.shape_kind_label());
    assert_eq!(s.cam_engine.operations.len(), ops_1);
    only_this_clamping(&s, &raw.aabb);
    assert_eq!(moves(&program(&mut s)), moves(&first));
    // And to the second again.
    if s.switch_clamping(1).unwrap() == ProjectLoad::Queued {
        run_queued_import(&mut s);
    }
    assert_eq!(s.clamping_names().map(|(_, k)| k), Some(1), "{}", s.status);
    assert!(matches!(s.cam.stock.as_ref().unwrap().shape, StockShape::Columns { .. }));
    assert_eq!(s.cam_engine.operations.len(), ops_2);
    only_this_clamping(&s, &stock.aabb);
    assert_eq!(moves(&program(&mut s)), moves(&second));

    // Saved and loaded: both clampings, the second worked on.
    let file = dir.path().join("zwei.camproj");
    let project = s.project_for_save(&file);
    let text = serde_json::to_string(&project).unwrap();
    let project: crate::cam::project::CamProjectFile = serde_json::from_str(&text).unwrap();
    let mut t = AppState::new();
    t.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    // The same safety in the setup (another one marks the paths outdated).
    (t.cam.clearance_enabled, t.cam.clearance_z, t.cam.clearance_offset) = (s.cam.clearance_enabled, s.cam.clearance_z, s.cam.clearance_offset);
    let mut d = Headless(PathBuf::new());
    if t.begin_project_load(&file, project, &mut d) == ProjectLoad::Queued {
        run_queued_import(&mut t);
    }
    assert_eq!(t.clamping_names().map(|(n, k)| (n.len(), k)), Some((2, 1)), "{}", t.status);
    // Pockets of a loaded project are computed again (their release is not
    // saved), the same paths as before.
    run(&mut t, "plan.toolpaths");
    assert_eq!(moves(&program(&mut t)), moves(&second));
    if t.switch_clamping(0).unwrap() == ProjectLoad::Queued {
        run_queued_import(&mut t);
    }
    run(&mut t, "plan.toolpaths");
    assert_eq!(moves(&program(&mut t)), moves(&first));
    // Switched back and forth in this session, no pocket is computed again.
    if t.switch_clamping(1).unwrap() == ProjectLoad::Queued {
        run_queued_import(&mut t);
    }
    assert_eq!(moves(&program(&mut t)), moves(&second));
}

/// Not without paths, nor with an outdated one.
#[test]
fn turning_over_needs_the_paths_of_this_clamping() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/fig8.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    s.last_path = Some(p);
    s.apply_import(doc, scene, None);
    assert_eq!(s.turn_over_blocked(), Some(t!("session.finished_no_stock")));
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run(&mut s, "plan.auto");
    assert_eq!(s.turn_over_blocked(), Some(t!("session.finished_no_paths")));
    run(&mut s, "plan.toolpaths");
    assert_eq!(s.turn_over_blocked(), None, "{:?}", s.turn_over_refusal());
    let op = s.cam_engine.operations.iter().find(|o| o.toolpath_id.is_some()).unwrap().id;
    s.cam.outdated_ops.insert(op);
    assert_eq!(s.turn_over_blocked(), Some(t!("clamping.paths_open_any")));
    run(&mut s, "clamping.turn_over");
    assert!(s.pending_reimport.is_none() && s.clamping_names().is_none());
}

/// fig8 is milled through in its first clamping: turned over, nothing is
/// left to mill. What the first clamping finished is not planned again
/// (2026-12-23): no bore, no pocket; what is planned cuts only air.
#[test]
fn a_part_milled_through_leaves_nothing_for_the_second_clamping() {
    let mut s = planned("testdata/fig8.step");
    let first = s.cam_engine.operations.len();
    run(&mut s, "clamping.turn_over");
    run_queued_import(&mut s);
    assert!(!s.later_clamping_plan().0.is_empty(), "{}", s.status);
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    assert!(s.cam.toolpaths.is_empty(), "{}", s.status);
    let ops = &s.cam_engine.operations;
    assert!(ops.len() < first, "{} · {first}", ops.len());
    assert!(ops.iter().all(|o| o.kind != crate::cam::OperationKind::Drilling), "{:?}", ops.iter().map(|o| &o.name).collect::<Vec<_>>());
    assert!(ops.iter().all(|o| o.strategy_notes.iter().any(|n| crate::i18n::starts_with_key(n, "session.nothing_to_cut"))), "{:?}", ops.iter().map(|o| (&o.name, o.strategy_notes.last())).collect::<Vec<_>>());
}

/// A new clamping keeps the part as it lies; laid onto a side there, the
/// stock the first clamping left turns with it, and laid back it is the
/// same again.
#[test]
fn a_new_clamping_lays_the_milled_part_onto_any_side() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = planned_at(&two_sided_plate(dir.path()), 2.0);
    let finished = s.finished_part_stock().unwrap();
    run(&mut s, "clamping.add");
    run_queued_import(&mut s);
    assert_eq!(s.clamping_names().map(|(n, k)| (n.len(), k)), Some((2, 1)), "{}", s.status);
    let stock = s.cam.stock.clone().unwrap();
    assert!(matches!(stock.shape, StockShape::Columns { .. }));
    assert!((stock.volume() - finished.volume()).abs() < 0.01 * finished.volume(), "{} · {}", stock.volume(), finished.volume());
    let before = crate::app::part_pose::model_world_pose(&s).unwrap();
    // The side of the part at its smallest y onto the table.
    let doc = s.document.as_ref().unwrap();
    let mut side = None;
    for b in &doc.bodies {
        let w = crate::app::part_pose::world_of_body(&s, b.id);
        for f in &b.faces {
            let Some(m) = f.mesh_id.and_then(|id| s.scene.render_meshes.get(&id)) else { continue };
            let v: Vec<DVec3> = m.vertices.iter().map(|p| w.transform_point3(*p)).collect();
            if v.len() >= 3 && v.iter().all(|p| (p.y - part_box(&s).min.y).abs() < 1e-6) {
                side = Some(f.id);
            }
        }
    }
    let lay = crate::app::part_pose::lay_face_pose(&s, side.expect("side face")).unwrap();
    assert!(s.request_repose(lay, |_| true), "{}", s.status);
    run_queued_import(&mut s);
    eprintln!("on its side: {}", s.status);
    let laid = s.cam.stock.clone().unwrap();
    assert!(matches!(laid.shape, StockShape::Columns { .. }), "{}", laid.shape_kind_label());
    assert!((laid.aabb.min.z - s.cam.stock_floor_z()).abs() < 1e-6, "on the table: {:?}", laid.aabb);
    // 64 × 44 × 22 stood up: 44 high now.
    assert!((laid.aabb.size().z - stock.aabb.size().y).abs() < 1e-6, "{:?} · {:?}", laid.aabb, stock.aabb);
    let moved = crate::app::part_pose::model_world_pose(&s).unwrap() * before.inverse();
    let b = stock.aabb;
    let (mut same, mut n) = (0, 0);
    for i in 0..4000u32 {
        let f = |k: u32| ((i.wrapping_mul(2654435761).wrapping_add(k * 40503) % 1000) as f64 + 0.5) / 1000.0;
        let p = b.min + (b.max - b.min) * dvec3(f(1), f(2), f(3));
        n += 1;
        if stock.contains_world(p) == laid.contains_world(moved.transform_point3(p)) {
            same += 1;
        }
    }
    // Read anew across the columns: the same but for the column edges.
    assert!(same as f64 > 0.98 * n as f64, "{same}/{n}");
    // The pocket of the underside is still there to mill, the 2 mm below
    // still stand: planned and milled in this pose.
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    assert!(!s.cam.toolpaths.is_empty(), "{}", s.status);
}

/// A coarse display raster (Setup → Anzeige, 16 cells: 14 mm on this part)
/// does not make path generation see material long milled away: every
/// operation of the gallery gets its path, as with the default raster.
#[test]
fn a_coarse_display_raster_plans_every_path() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    s.last_path = Some(p);
    s.apply_import(doc, scene, None);
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    s.cam.heightfield_resolution = 16;
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    let without: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.enabled && o.toolpath_id.is_none()).map(|o| (&o.name, o.strategy_notes.first())).collect();
    assert!(!s.cam_engine.operations.is_empty() && without.is_empty(), "{without:?}");
    assert_eq!(s.cam.heightfield_resolution, 16, "the display keeps its raster");
}

/// The gallery milled from above, then stood on its long side (2026-12-23):
/// every feature of it is on its top, milled in the first clamping — the
/// auto plan of the second plans nothing again (no bore, no pocket, no face,
/// no path along a normal lying sideways) and says so.
#[test]
fn a_later_clamping_plans_only_what_is_left_and_reachable() {
    let mut s = planned("testdata/feature_gallery.step");
    let first = s.cam_engine.operations.len();
    run(&mut s, "clamping.add");
    run_queued_import(&mut s);
    let pb = part_box(&s);
    let doc = s.document.as_ref().unwrap();
    let mut side = None;
    for b in &doc.bodies {
        let w = crate::app::part_pose::world_of_body(&s, b.id);
        for f in &b.faces {
            let Some(m) = f.mesh_id.and_then(|id| s.scene.render_meshes.get(&id)) else { continue };
            let v: Vec<DVec3> = m.vertices.iter().map(|p| w.transform_point3(*p)).collect();
            if v.len() >= 3 && v.iter().all(|p| (p.y - pb.min.y).abs() < 1e-6) {
                side = Some(f.id);
            }
        }
    }
    let lay = crate::app::part_pose::lay_face_pose(&s, side.expect("side face")).unwrap();
    assert!(s.request_repose(lay, |_| true), "{}", s.status);
    run_queued_import(&mut s);
    run(&mut s, "plan.auto");
    let ops = &s.cam_engine.operations;
    let show = || ops.iter().map(|o| (&o.name, o.strategy_notes.last())).collect::<Vec<_>>();
    assert!(first > 0 && ops.is_empty(), "{:?}", show());
    assert_eq!(s.status, t!("clamping.nothing_left"));
}

/// A pocket with sharp corners milled in the first clamping with Ø10 only
/// (2026-12-23): in the next one it is a rest — planned with a smaller
/// tool, as a rest of that operation, its path only at the corners the Ø10
/// left.
#[test]
fn a_rest_of_the_clamping_before_is_milled_with_a_smaller_tool() {
    let dir = tempfile::tempdir().unwrap();
    let p = two_sided_plate(dir.path());
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    s.cam.tool_library.tools.retain(|t| t.diameter >= 10.0 - 1e-9);
    s.last_path = Some(p);
    s.apply_import(doc, scene, None);
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    let pocket = |s: &AppState| s.cam_engine.operations.iter().find(|o| o.kind == crate::cam::OperationKind::PocketMilling && s.cam_engine.feature(o.feature_id).is_some_and(|f| f.orientation.z > 0.99)).cloned();
    let first = pocket(&s).expect("pocket on top");
    assert!(first.toolpath_id.is_some(), "{}", s.status);
    run(&mut s, "clamping.add");
    run_queued_import(&mut s);
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    let rest = pocket(&s).unwrap_or_else(|| panic!("no rest: {}", s.status));
    // The contour and the face were finished in the first clamping.
    assert!(s.cam_engine.operations.iter().all(|o| o.rest_of.is_some()), "{:?}", s.cam_engine.operations.iter().map(|o| &o.name).collect::<Vec<_>>());
    let of = rest.rest_of.clone().unwrap_or_else(|| panic!("not a rest: {}", rest.name));
    assert!(of.contains(&first.name), "{of}");
    let tool = s.cam.tools.values().find(|t| Some(t.id) == rest.tool_id).unwrap().clone();
    assert!(tool.diameter < 10.0, "{}", tool.diameter);
    let path = &s.cam.toolpaths[&rest.toolpath_id.unwrap_or_else(|| panic!("{:?}", rest.strategy_notes))];
    // The pocket: 20 × 20 at (8..28, 10..30) of the plate, now as it lies.
    let f = s.cam_engine.feature(rest.feature_id).unwrap();
    let b = f.bounds.unwrap();
    let corners = [dvec3(b.min.x, b.min.y, 0.0), dvec3(b.max.x, b.min.y, 0.0), dvec3(b.min.x, b.max.y, 0.0), dvec3(b.max.x, b.max.y, 0.0)];
    let reach = 0.5 * tool.diameter + 1.0 + 0.5 * tool.diameter + 5.0;
    let cuts: Vec<DVec3> = path.points.iter().filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed && p.role == crate::cam::toolpath::MoveRole::Cut).map(|p| p.position).collect();
    assert!(!cuts.is_empty());
    for c in &cuts {
        let near = corners.iter().map(|k| dvec3(c.x - k.x, c.y - k.y, 0.0).length()).fold(f64::INFINITY, f64::min);
        assert!(near < reach, "cut {c} {near:.1} mm from a corner");
    }
}

/// The gallery lying on its long side (2026-12-23): its pockets and grooves
/// open to the side now. None of them is taken for a pocket or slot seen
/// from above (a wall of it looking up was its floor, with the part right
/// over it), and a face looking up the part covers is marked as such.
#[test]
fn pockets_open_to_the_side_are_not_seen_from_above() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let pose = DMat4::from_rotation_x(std::f64::consts::FRAC_PI_2);
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&p, 0.2, Some(pose)).unwrap();
    let mut s = AppState::new();
    s.last_path = Some(p);
    s.apply_import(doc, scene, Some(pose));
    let mut tris = Vec::new();
    for id in s.model_object_ids() {
        let Some(m) = s.scene.get(id).and_then(|o| o.mesh_id).and_then(|m| s.scene.render_meshes.get(&m)) else { continue };
        let w = s.scene.world_matrix(id).unwrap_or(DMat4::IDENTITY);
        let v = |i: u32| w.transform_point3(m.vertices[i as usize]);
        tris.extend(m.indices.chunks_exact(3).map(|t| [v(t[0]), v(t[1]), v(t[2])]));
    }
    // The part right over (x, y) above `z`.
    let part_over = |x: f64, y: f64, z: f64| {
        crate::cam::rest_dexel_mesh::cast_vertical_rays(x - 0.05, y - 0.05, 0.1, 0.1, 1, 1, &tris)[0]
            .as_ref()
            .is_some_and(|c| c.iter().any(|iv| iv[1] > z + 0.5))
    };
    use crate::cam::feature::FeatureKind;
    let feats = &s.cam_engine.features;
    assert!(!feats.is_empty());
    for f in feats.iter().filter(|f| matches!(f.kind, FeatureKind::Pocket | FeatureKind::Slot)) {
        let b = f.bounds.unwrap();
        let c = b.center();
        assert!(!part_over(c.x, c.y, b.min.z), "{} at {c} is covered: {:?}", f.name, f.orientation);
    }
    // A point on a face: the middle of its largest triangle.
    let on_face = |face: crate::scene::object_id::FaceId| -> Option<DVec3> {
        let doc = s.document.as_ref()?;
        let (b, f) = doc.bodies.iter().find_map(|b| b.faces.iter().find(|f| f.id == face).map(|f| (b, f)))?;
        let m = s.scene.render_meshes.get(&f.mesh_id?)?;
        let w = crate::app::part_pose::world_of_body(&s, b.id);
        m.indices
            .chunks_exact(3)
            .map(|t| [t[0], t[1], t[2]].map(|i| w.transform_point3(m.vertices[i as usize])))
            .max_by(|a, b| (a[1] - a[0]).cross(a[2] - a[0]).length().total_cmp(&(b[1] - b[0]).cross(b[2] - b[0]).length()))
            .map(|t| (t[0] + t[1] + t[2]) / 3.0)
    };
    let mut covered = 0;
    for f in feats.iter().filter(|f| f.kind == FeatureKind::PlanarFace && f.orientation.normalize().z > 0.98) {
        let c = on_face(f.face_ids[0]).unwrap();
        if part_over(c.x, c.y, c.z) {
            assert!(f.covered_above, "{} at {c} not marked covered", f.name);
            covered += 1;
        }
    }
    assert!(covered >= 3, "{covered}");
}

/// The browser's „+“ is a new clamping, its tab „Setup 2“ after „Setup 1“;
/// a click on „Setup 1“ works on the first again.
#[test]
fn the_plus_tab_clamps_anew_as_setup_2() {
    use crate::ui::model_tree::{TabPick, apply_tab_pick, setup_tabs};
    let dir = tempfile::tempdir().unwrap();
    let mut s = planned_at(&two_sided_plate(dir.path()), 2.0);
    assert_eq!(setup_tabs(&s), (vec!["Setup 1".to_string()], 0));
    apply_tab_pick(&mut s, TabPick::NewSetup);
    run_queued_import(&mut s);
    assert_eq!(setup_tabs(&s), (vec!["Setup 1".to_string(), "Setup 2".to_string()], 1), "{}", s.status);
    assert_eq!(s.browser_tab, crate::app::state::BrowserTab::Setup);
    apply_tab_pick(&mut s, TabPick::Setup(0));
    if s.pending_reimport.is_some() {
        run_queued_import(&mut s);
    }
    assert_eq!(setup_tabs(&s).1, 0, "{}", s.status);
}

/// Setup 2 of the gallery stood on its side: the allowance under the part
/// left by Setup 1 (2 mm, the contour stopped at the part) stands up as a
/// rim 1 mm above the part, far from the pocket. The rest of the pocket at
/// the top edge gets its path: the shaft above the milled part is checked
/// against the stock as it is, not against the box the rim makes higher;
/// and it is released.
#[test]
fn a_rim_far_off_does_not_block_the_rest_pocket_of_setup_2() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    s.last_path = Some(p.to_path_buf());
    s.apply_import(doc, scene, None);
    (s.stock_spec.x_neg, s.stock_spec.x_pos, s.stock_spec.y_neg, s.stock_spec.y_pos, s.stock_spec.z_neg, s.stock_spec.z_pos) = (1.0, 1.0, 1.0, 1.0, 2.0, 0.0);
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run(&mut s, "plan.auto");
    // (Without Ecken nacharbeiten: the corners are the rest of Setup 2.)
    for id in s.cam_engine.operations.iter().filter(|o| o.corners).map(|o| o.id).collect::<Vec<_>>() {
        s.cam_engine.remove_operation(id);
    }
    run(&mut s, "plan.toolpaths");
    run(&mut s, "clamping.add");
    run_queued_import(&mut s);
    let y = part_box(&s).max.y;
    let doc = s.document.as_ref().unwrap();
    let mut side = None;
    for b in &doc.bodies {
        let w = crate::app::part_pose::world_of_body(&s, b.id);
        for f in &b.faces {
            let Some(m) = f.mesh_id.and_then(|id| s.scene.render_meshes.get(&id)) else { continue };
            let v: Vec<DVec3> = m.vertices.iter().map(|p| w.transform_point3(*p)).collect();
            if v.len() >= 3 && v.iter().all(|p| (p.y - y).abs() < 1e-6) {
                side = Some(f.id);
            }
        }
    }
    let lay = crate::app::part_pose::lay_face_pose(&s, side.expect("side face")).unwrap();
    assert!(s.request_repose(lay, |_| true), "{}", s.status);
    run_queued_import(&mut s);
    // The rim: stock above the part's top, but not over the pocket.
    let (part, stock) = (part_box(&s), s.cam.stock.clone().unwrap());
    assert!(stock.aabb.max.z > part.max.z + 0.5, "{:?} · {:?}", stock.aabb, part);
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    let rest: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.name.starts_with("Rest:")).collect();
    assert!(!rest.is_empty(), "{}", s.status);
    for o in rest {
        eprintln!("{}", o.name);
        assert!(o.toolpath_id.is_some(), "{}: {:?}", o.name, o.strategy_notes);
        // Released: the balance on a fine grid around the pocket, not on
        // the plan's 2 mm grid whose wall cells the cutter never empties.
        assert_eq!(s.cam.pocket_export_gate(o.toolpath_id.unwrap()), Some(true), "{}: {:?}", o.name, o.strategy_notes);
    }
    // Back to Setup 1: its paths stay as they are; the „inputs changed“
    // check compares them with what they were made from, not with what the
    // paths of Setup 2 were (the operation ids are the same numbers).
    let paths_2 = s.cam.toolpaths.len();
    if s.switch_clamping(0).unwrap() == ProjectLoad::Queued {
        run_queued_import(&mut s);
    }
    assert_eq!(s.check_path_inputs(), 0, "{}", s.status);
    assert!(s.cam.outdated_ops.is_empty(), "{:?}", s.cam.outdated_ops);
    assert!(s.cam_engine.operations.iter().filter(|o| o.enabled).all(|o| o.toolpath_id.is_some() || o.strategy_notes.iter().any(|n| !n.is_empty())));
    // A change there is still caught: what its paths were made from is back.
    assert!(!s.cam.path_inputs.is_empty());
    // And to Setup 2 again: its paths too.
    if s.switch_clamping(1).unwrap() == ProjectLoad::Queued {
        run_queued_import(&mut s);
    }
    assert_eq!(s.check_path_inputs(), 0, "{}", s.status);
    assert_eq!(s.cam.toolpaths.len(), paths_2);
}

/// 2026-12-23: Setup 1 without the Stufenfräsen of the slanted face F12
/// leaves the corner over F13 standing. Laid on its −Y side for Setup 2,
/// F12 is a wall square to the table and F13 the floor of a corner open to
/// the side: the auto plan clears the stock over F13 (Stock-Räumen, not
/// Planfräsen, which found nothing to face) along the wall, not into it.
#[test]
fn the_corner_setup_1_left_is_cleared_in_setup_2() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    s.last_path = Some(p.to_path_buf());
    s.apply_import(doc, scene, None);
    (s.stock_spec.x_neg, s.stock_spec.x_pos, s.stock_spec.y_neg, s.stock_spec.y_pos, s.stock_spec.z_neg, s.stock_spec.z_pos) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run(&mut s, "plan.auto");
    let f12 = s.cam_engine.features.iter().find(|f| f.name.ends_with("F12")).unwrap().id;
    let gone: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == f12).map(|o| o.id).collect();
    assert!(!gone.is_empty());
    s.cam_engine.operations.retain(|o| !gone.contains(&o.id));
    for st in &mut s.cam_engine.setups {
        st.operation_ids.retain(|id| !gone.contains(id));
    }
    s.cam_engine.recompute_order();
    run(&mut s, "plan.toolpaths");
    run(&mut s, "clamping.add");
    run_queued_import(&mut s);
    let y = part_box(&s).min.y;
    let doc = s.document.as_ref().unwrap();
    let mut side = None;
    for b in &doc.bodies {
        let w = crate::app::part_pose::world_of_body(&s, b.id);
        for f in &b.faces {
            let Some(m) = f.mesh_id.and_then(|id| s.scene.render_meshes.get(&id)) else { continue };
            let v: Vec<DVec3> = m.vertices.iter().map(|p| w.transform_point3(*p)).collect();
            if v.len() >= 3 && v.iter().all(|p| (p.y - y).abs() < 1e-6) {
                side = Some(f.id);
            }
        }
    }
    let lay = crate::app::part_pose::lay_face_pose(&s, side.expect("side face")).unwrap();
    assert!(s.request_repose(lay, |_| true), "{}", s.status);
    run_queued_import(&mut s);
    run(&mut s, "plan.auto");
    let feat = |n: &str| s.cam_engine.features.iter().find(|f| f.name.ends_with(n)).cloned().unwrap();
    let (wall, floor) = (feat("F12"), feat("F13"));
    assert!(wall.orientation.z.abs() < 1e-6, "F12 stands square to the table: {:?}", wall.orientation);
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == floor.id).map(|o| o.kind).collect();
    assert_eq!(ops, vec![crate::cam::OperationKind::StockClearing], "{}", s.status);
    run(&mut s, "plan.toolpaths");
    let op = s.cam_engine.operations.iter().find(|o| o.feature_id == floor.id).unwrap();
    let tp = s.cam.toolpaths.get(&op.toolpath_id.expect("path")).unwrap();
    let r = s.cam.tools[&op.tool_id.unwrap()].diameter * 0.5;
    let z_floor = floor.bounds.unwrap().min.z;
    let feeds: Vec<DVec3> = tp.points.iter().filter(|p| p.motion != crate::cam::toolpath::MotionType::Rapid).map(|p| p.position).collect();
    let low = feeds.iter().map(|p| p.z).fold(f64::MAX, f64::min);
    assert!((low - z_floor).abs() < 0.05, "down to F13: {low} · {z_floor}");
    // The wall: no cutter flank past it (above the floor, over its length).
    let n = wall.orientation.normalize();
    let b = wall.bounds.unwrap();
    let into: Vec<_> = feeds
        .iter()
        .filter(|p| p.z > z_floor + 0.05 && (b.min.x - r..=b.max.x + r).contains(&p.x) && (b.min.y - r..=b.max.y + r).contains(&p.y))
        .filter(|p| (**p - wall.position).dot(n) < r - 0.05)
        .collect();
    assert!(into.is_empty(), "into F12 at {:?} (r {r})", into.first());
    // And up to it: the clearing keeps less than a millimetre off the
    // wall (its island margin), the corner is not left standing.
    let near = feeds.iter().filter(|p| p.z > z_floor + 0.05).map(|p| (*p - wall.position).dot(n)).fold(f64::MAX, f64::min);
    assert!(near < r + 1.0, "{near} off F12 (r {r})");
}

/// Stock-Räumen of a chosen face keeps to that face: the feature gallery on
/// its side, the corner face F13 with a wall beside it. An allowance on the
/// sides and on top made the path run round the part and clear the top, on
/// three times the length (2026-12-24).
#[test]
fn clearing_a_face_leaves_the_allowance_of_its_neighbours() {
    keeps_to_the_corner_face(crate::cam::OperationKind::StockClearing);
}

/// Adaptive clearing of the same face: the wall finishing ran round the corner
/// along the part and found no way in there, so there was no path at all.
#[test]
fn adaptive_clearing_of_a_corner_face_gets_its_path() {
    keeps_to_the_corner_face(crate::cam::OperationKind::AdaptiveClearing);
}

/// The blocked regions are there with the path, not only once the playback
/// starts again; the Simulation tab does not draw them.
#[test]
fn blocked_regions_come_with_the_path() {
    use crate::app::state::RibbonTab;
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.apply_import(doc, scene, None);
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let f = s.cam_engine.features.iter().find(|f| f.name.ends_with("F4")).unwrap().id;
    s.cam_engine.select_feature_only(f);
    super::commands::add_strategy_op(&mut s, crate::cam::OperationKind::StockClearing);
    run(&mut s, "plan.toolpaths");
    s.cam.sync_safety_overlay(&s.cam_engine);
    let first = s.cam.safety_overlay.items.len();
    assert!(first > 0, "no blocked regions with the path: {}", s.status);
    s.cam.playback.loop_playback = true;
    s.play_next_operation();
    s.cam.sync_safety_overlay(&s.cam_engine);
    assert_eq!(s.cam.safety_overlay.items.len(), first, "the repetition shows the same");
    s.ribbon_tab = RibbonTab::Simulation;
    assert!(!crate::app::commands::safety_regions_in_view(&s));
    s.ribbon_tab = RibbonTab::Pruefen;
    assert!(crate::app::commands::safety_regions_in_view(&s));
}

type Feeds = Vec<(DVec3, DVec3)>;

/// Feeds of an operation on the corner face F13 (gallery on its side, stock
/// allowance `sides` and `top`), the bounds of the face and the tool radius.
fn corner_face_path(kind: crate::cam::OperationKind, finish: crate::cam::operations::FinishPasses, sides: f64, top: f64) -> (Feeds, crate::geometry::bounding_box::Aabb, f64) {
    use crate::cam::toolpath::MotionType;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    s.last_path = Some(p.to_path_buf());
    s.apply_import(doc, scene, None);
    let y = part_box(&s).min.y;
    let mut side = None;
    for b in &s.document.as_ref().unwrap().bodies {
        let w = crate::app::part_pose::world_of_body(&s, b.id);
        for f in &b.faces {
            let Some(m) = f.mesh_id.and_then(|id| s.scene.render_meshes.get(&id)) else { continue };
            if m.vertices.len() >= 3 && m.vertices.iter().all(|p| (w.transform_point3(*p).y - y).abs() < 1e-6) {
                side = Some(f.id);
            }
        }
    }
    let lay = crate::app::part_pose::lay_face_pose(&s, side.unwrap()).unwrap();
    assert!(s.request_repose(lay, |_| true), "{}", s.status);
    run_queued_import(&mut s);
    let spec = &mut s.stock_spec;
    (spec.x_neg, spec.x_pos, spec.y_neg, spec.y_pos, spec.z_neg, spec.z_pos) = (sides, sides, sides, sides, 0.0, top);
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let f = s.cam_engine.features.iter().find(|f| f.name.ends_with("F13")).unwrap().clone();
    s.cam_engine.select_feature_only(f.id);
    super::commands::add_strategy_op(&mut s, kind);
    s.cam_engine.operations.iter_mut().filter(|o| o.feature_id == f.id && o.kind == crate::cam::OperationKind::StockClearing).for_each(|o| o.finish = finish);
    run(&mut s, "plan.toolpaths");
    let op = s.cam_engine.operations.iter().find(|o| o.feature_id == f.id).unwrap();
    let r = s.cam.tools[&op.tool_id.unwrap()].diameter * 0.5;
    let tp = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).unwrap_or_else(|| panic!("{sides} no path: {:?}", op.strategy_notes));
    let feeds: Vec<_> = tp
        .points
        .windows(2)
        .filter(|w| w[1].motion == MotionType::Feed)
        .map(|w| (w[0].position, w[1].position))
        .collect();
    (feeds, f.bounds.unwrap(), r)
}

fn keeps_to_the_corner_face(kind: crate::cam::OperationKind) {
    let path_with = |sides: f64, top: f64| corner_face_path(kind, Default::default(), sides, top);
    let length = |feeds: &[(DVec3, DVec3)]| feeds.iter().map(|(a, b)| (*b - *a).length()).sum::<f64>();
    let bare = length(&path_with(0.0, 0.0).0);
    let (feeds, face, r) = path_with(1.0, 2.0);
    // The gallery on its side is 220 x 25 mm about the origin, the stock 1 mm more all round.
    let in_stock = |p: DVec3| (p.x.abs() - 111.0).max(0.0).hypot((p.y.abs() - 13.5).max(0.0)) < r - 0.1;
    for (_, p) in feeds.iter().filter(|(_, p)| in_stock(*p)) {
        assert!(p.x > face.min.x - r - 0.5 && p.y < face.max.y + r + 0.5, "beside the neighbours at {p}");
    }
    assert!(length(&feeds) < 2.0 * bare, "{} mm, without allowance {bare} mm", length(&feeds));
    // The face itself is cleared, but for the wall's margin (0.5 mm) and the corner there.
    let floor: Vec<_> = feeds.iter().filter(|(a, b)| a.z.max(b.z) < face.min.z + 0.05).collect();
    let (dx, dy) = (face.max.x - face.min.x, face.max.y - face.min.y);
    for i in 1..20 {
        for j in 1..20 {
            let (x, y) = (face.min.x + dx * i as f64 / 20.0, face.min.y + dy * j as f64 / 20.0);
            let off_wall = ((x - face.min.x) * dy - (y - face.min.y) * dx) / dx.hypot(dy);
            if off_wall < 1.0 {
                continue;
            }
            let near = floor.iter().map(|(a, b)| {
                let (d, q) = (b.truncate() - a.truncate(), glam::DVec2::new(x, y) - a.truncate());
                let t = if d.length_squared() > 1e-12 { (q.dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
                (q - d * t).length()
            });
            assert!(near.fold(f64::MAX, f64::min) < r + 0.1, "not cleared at {x:.1} {y:.1}");
        }
    }
}

/// Stock-Räumen with a finishing pass: floor and wall keep their allowance
/// until the last passes take it.
#[test]
fn stock_clearing_finishes_floor_and_wall_when_asked() {
    use crate::cam::operations::FinishPasses;
    let fin = FinishPasses { floor_passes: 1, floor_step: 0.2, wall_passes: 1, wall_step: 0.4 };
    let (feeds, face, r) = corner_face_path(crate::cam::OperationKind::StockClearing, fin, 1.0, 2.0);
    let on = |z: f64| feeds.iter().filter(|(a, b)| (a.z - z).abs() < 0.01 && (b.z - z).abs() < 0.01).map(|(a, b)| (*b - *a).length()).sum::<f64>();
    assert!(on(face.min.z) > 100.0 && on(face.min.z + 0.2) > 100.0, "floor {:.0} mm, above it {:.0} mm", on(face.min.z), on(face.min.z + 0.2));
    // Distance of the tool edge to the slanted wall, in the order of the path.
    let (dx, dy) = (face.max.x - face.min.x, face.max.y - face.min.y);
    let off = |p: DVec3| ((p.x - face.min.x) * dy - (p.y - face.min.y) * dx) / dx.hypot(dy) - r;
    let beside = |p: DVec3| p.x > face.min.x + 8.0 && p.x < face.max.x + 2.0 && p.y > face.min.y - 4.0;
    let near: Vec<f64> = feeds.iter().filter(|(_, p)| beside(*p)).map(|(_, p)| off(*p)).collect();
    let first = near.iter().position(|d| *d < 0.12).expect("no pass along the wall");
    assert!(near.iter().all(|d| *d > -0.01), "into the wall: {:.3}", near.iter().copied().fold(f64::MAX, f64::min));
    assert!(near[first..].iter().all(|d| *d < 0.12), "the wall is finished after the clearing");
    // Straight along the wall and on past its ends, not round the corners
    // along the neighbours.
    let behind = |from: f64, to: f64| {
        feeds.iter().filter(|(_, p)| p.z > from && p.z < to).map(|(_, p)| -off(*p)).fold(f64::MIN, f64::max)
    };
    let top = 140.0;
    assert!(behind(f64::MIN, top - 0.01) < 0.05, "behind the wall by {:.2} mm", behind(f64::MIN, top - 0.01));
    // In the allowance on top of the part the acute corner is cut less exactly.
    assert!(behind(top - 0.01, f64::MAX) < 1.5, "behind the wall by {:.2} mm above the part", behind(top - 0.01, f64::MAX));
}

/// „×“ on the last setup tab (2026-12-24): asked first, then the setup goes
/// and the one before is worked on with its plan and paths; an earlier one
/// cannot go while a later one stands on its stock.
#[test]
fn the_last_setup_is_deleted_and_the_one_before_is_back() {
    use crate::ui::model_tree::{TabPick, apply_tab_pick, setup_tabs};
    let dir = tempfile::tempdir().unwrap();
    let p = two_sided_plate(dir.path());
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    s.last_path = Some(p);
    s.apply_import(doc, scene, None);
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    let plan = |s: &AppState| s.cam_engine.operations.iter().map(|o| (o.id, o.name.clone(), o.toolpath_id.is_some())).collect::<Vec<_>>();
    let (first, stock) = (plan(&s), s.cam.stock.as_ref().unwrap().aabb);
    let left = format!("{:?}", s.cam.finished_stock().unwrap());
    assert!(first.iter().any(|o| o.2));
    // Alone it cannot go.
    assert!(s.delete_clamping(0).is_err());
    // Worked on, the part turned over: back to the one before.
    run(&mut s, "clamping.turn_over");
    // Not while its part is still loaded.
    assert!(s.delete_clamping_blocked(1).is_some());
    run_queued_import(&mut s);
    apply_tab_pick(&mut s, TabPick::DeleteSetup(0));
    assert_eq!(s.confirm_delete_clamping, None, "Setup 1 under Setup 2: {}", s.status);
    apply_tab_pick(&mut s, TabPick::DeleteSetup(1));
    assert_eq!((s.confirm_delete_clamping, s.clampings.len()), (Some(1), 2), "asked first");
    s.delete_clamping(1).unwrap();
    run_queued_import(&mut s);
    assert_eq!(setup_tabs(&s), (vec!["Setup 1".to_string()], 0));
    assert!(s.clampings.is_empty() && !s.clamping_delete && s.confirm_delete_clamping.is_none());
    assert_eq!(plan(&s), first);
    assert_eq!(s.cam.stock.as_ref().unwrap().aabb, stock);
    assert!(s.cam.outdated_ops.is_empty(), "{:?}", s.cam.outdated_ops);
    assert!(s.status.contains("gelöscht"), "{}", s.status);
    // The next setup starts from the same stock as before.
    assert_eq!(format!("{:?}", s.cam.finished_stock().unwrap()), left);
    // The part lying the same: done at once, nothing to load.
    run(&mut s, "clamping.add");
    run_queued_import(&mut s);
    s.delete_clamping(1).unwrap();
    assert!(s.pending_reimport.is_none() && s.clampings.is_empty());
    assert_eq!(plan(&s), first);
    // Not worked on: only the tab goes; the next one is Setup 2 again.
    run(&mut s, "clamping.add");
    run_queued_import(&mut s);
    apply_tab_pick(&mut s, TabPick::Setup(0));
    assert_eq!(setup_tabs(&s).1, 0);
    s.delete_clamping(1).unwrap();
    assert!(s.clampings.is_empty());
    assert_eq!(plan(&s), first);
    run(&mut s, "clamping.add");
    run_queued_import(&mut s);
    assert_eq!(setup_tabs(&s), (vec!["Setup 1".to_string(), "Setup 2".to_string()], 1));
}

/// A loaded project (2026-12-24): its paths have the machining order, tool
/// axis, radius, flute length and cutter shape they were generated with. All
/// of it was lost: the simulation cut with a flat Ø10 along +Z and no
/// further setup could be made.
#[test]
fn loaded_paths_have_their_order_and_tools() {
    for rel in ["testdata/feature_gallery.step", "testdata/fig8.step"] {
        let s = planned(rel);
        let data = |s: &AppState| {
            let mut ops: Vec<_> = s.cam.toolpath_playback_order().to_vec();
            assert!(!ops.is_empty());
            ops.retain(|t| s.cam.toolpaths.contains_key(t));
            ops.into_iter()
                .map(|t| {
                    let c = &s.cam;
                    // The axis only: the frame's origin (where the grid of
                    // the simulation lies) may differ at an open pocket.
                    let z = c.toolpath_cut_frame(t).unwrap().z;
                    let axis = [z.x, z.y, z.z].map(|v| (v * 1e9).round() as i64);
                    format!("{t:?} {axis:?} {:?} {:?} {:?}", c.toolpath_radius(t), c.toolpath_flute_length_of(t), c.toolpath_removal_profile_of(t))
                })
                .collect::<Vec<_>>()
        };
        let file = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/geladen.camproj");
        let text = serde_json::to_string(&s.project_for_save(&file)).unwrap();
        let mut t = AppState::new();
        t.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        let mut d = Headless(PathBuf::new());
        if t.begin_project_load(&file, serde_json::from_str(&text).unwrap(), &mut d) == ProjectLoad::Queued {
            run_queued_import(&mut t);
        }
        assert_eq!(data(&t), data(&s), "{rel}");
        // The same material left (the axes differ in the last bit).
        let cols = |s: &AppState| match s.cam.finished_stock().unwrap().shape {
            StockShape::Columns { nx, ny, cols, .. } => (nx, ny, cols),
            o => panic!("{o:?}"),
        };
        let ((nx, ny, a), (mx, my, b)) = (cols(&t), cols(&s));
        assert_eq!((nx, ny), (mx, my), "{rel}");
        let same = |a: &Vec<[f64; 2]>, b: &Vec<[f64; 2]>| a.len() == b.len() && a.iter().zip(b).all(|(p, q)| (p[0] - q[0]).abs() < 1e-9 && (p[1] - q[1]).abs() < 1e-9);
        assert_eq!(a.iter().zip(&b).filter(|(a, b)| !same(a, b)).count(), 0, "{rel}");
    }
}

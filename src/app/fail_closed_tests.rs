//! Reference paths of `feature_gallery` and the proof that an unknown part
//! state never counts as free space (part bodies, meshes, rays, heights).
//!
//! The reference files in `testdata/reference` hold every operation with its
//! path, its refusal and its release for export. Written anew with
//! `CAM_WRITE_REFERENCE=1`.

use super::pose_survey_tests::{NoDialogs, SaveNc, load, part_on_rotary, plan_with};
use crate::app::state::AppState;
use crate::cad::calc_mesh::CalcMesh;
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::heightfield::RemovalProfile;
use crate::cam::part_gouge::{PART_RAY_SPACING_MM, PartGougeChecker};
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object::ObjectKind;
use crate::scene::object_id::{BodyId, FaceId, FeatureId, ToolpathId};
use glam::{DVec3, dvec3};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

pub(super) fn testdata(rel: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata").join(rel)
}

pub(super) fn run(s: &mut AppState, cmd: &str) {
    let mut d = NoDialogs;
    let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
    crate::app::commands::run(cmd, s, &mut ctx);
}

/// The program `cmd` writes, or why it writes none.
pub(super) fn exported(s: &mut AppState, cmd: &str) -> Result<String, String> {
    let dir = tempfile::tempdir().unwrap();
    let out = dir.path().join("p.ngc");
    let mut d = SaveNc(out.clone());
    let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
    crate::app::commands::run(cmd, s, &mut ctx);
    std::fs::read_to_string(&out).map_err(|_| s.status.clone())
}

fn fnv(text: impl IntoIterator<Item = u8>) -> u64 {
    text.into_iter().fold(0xcbf2_9ce4_8422_2325, |h, b| (h ^ b as u64).wrapping_mul(0x0100_0000_01b3))
}

/// A program without its first line (file name and date): lines and hash.
fn program_line(r: Result<String, String>) -> String {
    match r {
        Ok(t) => {
            let body: Vec<&str> = t.lines().skip(1).collect();
            format!("released, {} lines, {:016x}", body.len(), fnv(body.join("\n").bytes()))
        }
        Err(why) => format!("refused: {}", why.replace('\n', " / ")),
    }
}

/// Every operation: its path (points, length, hash of the points in µm), its
/// refusal, and what the export of that path alone and of the whole program says.
fn record(s: &mut AppState) -> String {
    let mut out = String::new();
    let ops: Vec<_> = s.cam_engine.operations.iter().map(|o| (o.id, o.toolpath_id)).collect();
    for (id, tid) in ops {
        let op = s.cam_engine.operation(id).unwrap();
        let turn = op.setup_id.and_then(|i| s.cam_engine.setup(i)).and_then(|x| x.rotary_position).map_or(String::from("-"), |p| format!("{:.1}", p.angle_deg));
        let feature = s.cam_engine.feature(op.feature_id).map_or(String::new(), |f| f.name.clone());
        let _ = writeln!(out, "{:?} | {feature} | A {turn} | {:?}", op.kind, op.feasibility);
        for n in op.strategy_notes.iter().filter(|n| n.contains("verworfen") || n.contains("Nichts zu")) {
            let _ = writeln!(out, "  note: {}", n.replace('\n', " / "));
        }
        let Some(tp) = tid.and_then(|t| s.cam.toolpaths.get(&t)) else {
            let _ = writeln!(out, "  no path");
            continue;
        };
        let um = |v: f64| (crate::geometry::portable::round_to(v, 3) * 1000.0).round() as i64;
        let bytes = tp.points.iter().flat_map(|p| {
            let q = p.position;
            [um(q.x), um(q.y), um(q.z), p.motion as i64].into_iter().flat_map(i64::to_le_bytes)
        });
        let len: f64 = tp.points.windows(2).map(|w| (w[1].position - w[0].position).length()).sum();
        let _ = writeln!(out, "  path: {} points, {len:.1} mm, {:016x}", tp.points.len(), fnv(bytes));
        s.cam.active_toolpath = tid;
        let one = exported(s, "export.wcs");
        let _ = writeln!(out, "  alone: {}", program_line(one));
    }
    let _ = writeln!(out, "program: {}", program_line(exported(s, "export.program")));
    out
}

fn against_reference(name: &str, s: &mut AppState) {
    let now = record(s);
    let file = testdata("reference").join(name);
    if std::env::var_os("CAM_WRITE_REFERENCE").is_some() {
        std::fs::create_dir_all(file.parent().unwrap()).unwrap();
        std::fs::write(&file, &now).unwrap();
        return;
    }
    let was = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
    let diff: Vec<String> = was
        .lines()
        .map(Some)
        .chain(std::iter::repeat(None))
        .zip(now.lines().map(Some).chain(std::iter::repeat(None)))
        .take(was.lines().count().max(now.lines().count()))
        .filter(|(a, b)| a != b)
        .map(|(a, b)| format!("- {}\n+ {}", a.unwrap_or(""), b.unwrap_or("")))
        .collect();
    assert!(diff.is_empty(), "{name}: {} lines differ\n{}", diff.len(), diff.join("\n"));
}

#[test]
fn gallery_upright_is_as_the_reference() {
    against_reference("gallery_upright.txt", &mut plan_with(&testdata("feature_gallery.step"), &[]));
}

#[test]
fn gallery_upright_on_the_rotary_axis_is_as_the_reference() {
    against_reference("gallery_upright_rotary.txt", &mut part_on_rotary("testdata/feature_gallery.step", 0.0, None));
}

#[test]
fn gallery_lying_is_as_the_reference() {
    against_reference("gallery_lying_rotary.txt", &mut part_on_rotary("testdata/feature_gallery.step", 90.0, None));
}

// ---- part bodies and meshes -------------------------------------------------

/// Is `path` (upright flat tool Ø10, flute 30) let through by the part check?
pub(super) fn let_through(s: &AppState, path: &Toolpath) -> bool {
    let window = s.cam.stock.as_ref().map(|b| b.aabb).unwrap_or(Aabb { min: DVec3::splat(-50.0), max: DVec3::splat(150.0) });
    match checker_of(s, &window) {
        Some(c) => c.check(path, 5.0, DVec3::Z, RemovalProfile::FlatEnd, 30.0).is_none(),
        None => NO_CHECKER_LETS_THROUGH,
    }
}

pub(super) const PLATE: (DVec3, DVec3) = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(100.0, 60.0, 20.0));
/// 0.1 mm over the plate: two bodies, not one.
pub(super) const BLOCK: (DVec3, DVec3) = (DVec3::new(40.0, 20.0, 20.1), DVec3::new(60.0, 40.0, 30.0));

/// A STEP file with two solids: a plate and a block on it.
fn two_bodies() -> AppState {
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("two_bodies.step");
    let a = Shape::box_from_corners(PLATE.0, PLATE.1);
    let b = Shape::box_from_corners(BLOCK.0, BLOCK.1);
    crate::cad::step_io::write_step(&a.union(&b).into(), &step).unwrap();
    let s = load(&step, None).unwrap();
    assert_eq!(s.document.as_ref().unwrap().bodies.len(), 2);
    assert_eq!(s.scene.objects.iter().filter(|o| o.kind == ObjectKind::Part).count(), 2, "both bodies are parts");
    assert!(!s.scene.objects.iter().any(|o| o.kind == ObjectKind::Workpiece));
    s
}

/// Where loading put the part (it is centred over the zero point): the tests
/// give their places in the coordinates of the file.
pub(super) fn shift(s: &AppState) -> DVec3 {
    let o = s.scene.objects.iter().find(|o| o.cad_body_id.is_some()).unwrap();
    s.scene.world_matrix(o.id).unwrap().transform_point3(DVec3::ZERO)
}

pub(super) fn line(a: DVec3, b: DVec3) -> Toolpath {
    Toolpath::new(ToolpathId(1), "t", vec![ToolpathPoint::xyz(a, MotionType::Feed), ToolpathPoint::xyz(b, MotionType::Feed)])
}

/// A1: the bodies of a STEP file with several solids are the finished part,
/// each of them.
#[test]
fn a1_every_body_of_a_multi_body_step_is_the_part() {
    let s = two_bodies();
    let o = shift(&s);
    let line = |a: DVec3, b: DVec3| line(a + o, b + o);
    // Over the plate, through the block.
    assert!(!let_through(&s, &line(dvec3(-10.0, 30.0, 22.0), dvec3(110.0, 30.0, 22.0))), "cuts the block");
    // Into the plate beside the block.
    assert!(!let_through(&s, &line(dvec3(-10.0, 8.0, 18.0), dvec3(110.0, 8.0, 18.0))), "cuts the plate");
    // On the plate beside the block: free.
    assert!(let_through(&s, &line(dvec3(-10.0, 8.0, 20.0), dvec3(110.0, 8.0, 20.0))));
}

/// tasche.step is a frame with an opening and a floor plate set flush into
/// it, two bodies. Their features are found one body at a time: every path
/// that runs into the other body is refused saying so, and the summary names
/// the two (2026-12-25; before: only „Bauteilverletzung … 50 mm“). With a
/// long cutter the frame's pocket runs through the plate's bosses: the same.
#[test]
fn a_path_into_a_touching_body_says_the_bodies_touch() {
    let p = testdata("tasche.step");
    let long = serde_json::json!({
        "number": 77, "name": "Schaftfräser D10 lang", "kind": "end_mill", "diameter": 10.0,
        "flutes": 3, "flute_length": 60.0, "overall_length": 100.0
    });
    for extra in [vec![], vec![long]] {
        let s = plan_with(&p, &extra);
        let refused: Vec<_> = s
            .cam_engine
            .operations
            .iter()
            .filter_map(|o| o.strategy_notes.iter().find(|n| n.contains("Bauteilverletzung")).map(|n| (o.name.clone(), n.clone())))
            .collect();
        assert!(!refused.is_empty(), "nothing cuts into the part: {:?}", s.status);
        for (op, n) in &refused {
            assert!(n.contains("anliegt") && n.contains("im CAD zu einem Körper vereinigen"), "{op}: {n}");
        }
        assert!(s.status.contains("Körper berühren sich"), "{}", s.status);
    }
    // One body: nothing about touching.
    let s = plan_with(&testdata("tasche_1.step"), &[]);
    assert!(!s.status.contains("Körper berühren sich"), "{}", s.status);
}

/// Deepest cut of the released paths into the box `b` (tip and radius only,
/// 0.3 mm less all round): independent of the part check.
pub(super) fn deepest_in_box(s: &AppState, b: (DVec3, DVec3)) -> Option<(String, DVec3)> {
    for op in &s.cam_engine.operations {
        let Some(tp) = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)) else { continue };
        let r = s.cam.tools[&op.tool_id.unwrap()].diameter * 0.5 - 0.3;
        if op.approach.z < 0.999 || r <= 0.0 {
            continue;
        }
        for w in tp.points.windows(2) {
            let n = ((w[1].position - w[0].position).length() / 0.5).ceil().max(1.0) as usize;
            for k in 0..=n {
                let p = w[0].position.lerp(w[1].position, k as f64 / n as f64);
                let q = dvec3(p.x.clamp(b.0.x, b.1.x), p.y.clamp(b.0.y, b.1.y), p.z);
                if (p.x - q.x).hypot(p.y - q.y) < r && p.z < b.1.z - 0.3 {
                    return Some((op.name.clone(), p));
                }
            }
        }
    }
    None
}

/// A1 through the app: facing the plate would run through the block, which is
/// another body. No released path cuts it.
#[test]
fn a1_no_released_path_cuts_another_body() {
    let mut s = two_bodies();
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run(&mut s, "plan.auto");
    // Facing the plate as well, whatever the plan chose.
    let top = s
        .cam_engine
        .features
        .iter()
        .find(|f| f.kind == FeatureKind::PlanarFace && f.orientation.z > 0.99 && (f.position.z - PLATE.1.z).abs() < 0.01)
        .map(|f| f.id)
        .expect("top of the plate");
    if !s.cam_engine.operations.iter().any(|o| o.feature_id == top) {
        let tool = s.cam.tools.values().find(|t| (t.diameter - 10.0).abs() < 1e-6).map(|t| t.id);
        let id = s.cam_engine.add_operation(top, crate::cam::OperationKind::FaceMilling, tool, None);
        s.cam_engine.operation_mut(id).unwrap().approach = DVec3::Z;
    }
    run(&mut s, "plan.toolpaths");
    let o = shift(&s);
    let all: Vec<DVec3> = s.scene.objects.iter().filter(|o| o.cad_body_id.is_some()).filter_map(|o| crate::cam::session::world_aabb_of(&s.scene, o.id)).map(|b| b.max).collect();
    assert!(all.iter().any(|m| (*m - BLOCK.1 - o).length() < 0.01), "the block stands where the test looks: {all:?}");
    let cut = deepest_in_box(&s, (BLOCK.0 + o, BLOCK.1 + o));
    assert!(cut.is_none(), "{cut:?}");
}

/// The box of the plate, planned; `spoil` changes the scene before the paths.
fn plate_planned(spoil: impl FnOnce(&mut AppState)) -> AppState {
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("plate.step");
    crate::cad::step_io::write_step(&Shape::box_from_corners(PLATE.0, PLATE.1), &step).unwrap();
    let mut s = load(&step, None).unwrap();
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run(&mut s, "plan.auto");
    spoil(&mut s);
    run(&mut s, "plan.toolpaths");
    s
}

/// The B-Rep of the plate.
fn part_shape(s: &mut AppState) -> &mut crate::cad::geometry::OcctShapeHandle {
    let id = s.scene.objects.iter().find(|o| o.kind == ObjectKind::Workpiece).and_then(|o| o.cad_body_id).unwrap();
    &mut s.document.as_mut().unwrap().bodies.iter_mut().find(|b| b.id == id).unwrap().occt_shape
}

/// Change the mesh the plate is checked by.
fn spoil_mesh(s: &mut AppState, how: impl FnOnce(&mut CalcMesh)) {
    let shape = part_shape(s);
    let mut m = (*shape.calc_mesh().unwrap()).clone();
    how(&mut m);
    shape.set_calc_mesh(Ok(std::sync::Arc::new(m)));
}

fn no_calc_mesh(s: &mut AppState) {
    part_shape(s).set_calc_mesh(Err("kernel".into()));
}

fn drop_mesh(s: &mut AppState) {
    let id = s.scene.objects.iter().find(|o| o.kind == ObjectKind::Workpiece).and_then(|o| o.mesh_id).unwrap();
    s.scene.render_meshes.remove(&id);
}

/// Without the triangles of the top: every ray through the part meets one
/// surface only.
fn open_the_top(s: &mut AppState) {
    spoil_mesh(s, |m| without_plane(m, f64::max));
}

/// Without the triangles in the highest (lowest) plane.
fn without_plane(m: &mut CalcMesh, end: fn(f64, f64) -> f64) {
    let z = m.vertices.iter().map(|v| v.z).reduce(end).unwrap();
    let v = &m.vertices;
    let keep: Vec<u32> = m.indices.chunks_exact(3).filter(|t| !t.iter().all(|&i| (v[i as usize].z - z).abs() < 1e-6)).flatten().copied().collect();
    assert!(keep.len() < m.indices.len());
    m.indices = keep;
}

/// Without the top and the bottom: every ray misses the mesh altogether.
fn open_top_and_bottom(s: &mut AppState) {
    open_the_top(s);
    spoil_mesh(s, |m| without_plane(m, f64::min));
}

fn paths(s: &AppState) -> usize {
    s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).count()
}

/// A2 through the app: a part without a usable mesh cannot be checked — no
/// path, and every operation says why.
#[test]
fn a2_no_path_without_a_usable_part_mesh() {
    let whole = plate_planned(|_| {});
    assert!(paths(&whole) > 0, "the plate as it is gets paths");
    let ways: [(&str, fn(&mut AppState)); 5] = [
        ("no mesh", drop_mesh),
        ("no calculation mesh", no_calc_mesh),
        ("open top", open_the_top),
        ("open top and bottom", open_top_and_bottom),
        ("not a number", |s| spoil_mesh(s, |m| m.vertices[0].x = f64::NAN)),
    ];
    let mut bad = Vec::new();
    for (name, spoil) in ways {
        let s = plate_planned(spoil);
        if paths(&s) > 0 {
            bad.push(format!("{name}: {} paths", paths(&s)));
        }
        for o in s.cam_engine.operations.iter().filter(|o| o.enabled) {
            if !o.strategy_notes.iter().any(|n| n.starts_with("Bahn verworfen") && n.contains("Fertigteil")) {
                bad.push(format!("{name}: {} without the reason: {:?}", o.name, o.strategy_notes));
            }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

/// The release judges the part as well: a path made before, the part's mesh
/// lost or opened since, or another body come into its way.
#[test]
fn a2_no_export_without_a_usable_part_mesh() {
    let mut s = plate_planned(|_| {});
    let id = s.cam_engine.operations.iter().find(|o| o.toolpath_id.is_some()).unwrap().toolpath_id;
    s.cam.active_toolpath = id;
    exported(&mut s, "export.wcs").expect("the plate as it is");
    let ways: [(&str, fn(&mut AppState)); 4] = [("no mesh", drop_mesh), ("no calculation mesh", no_calc_mesh), ("open top", open_the_top), ("open top and bottom", open_top_and_bottom)];
    let mut bad = Vec::new();
    for (name, spoil) in ways {
        let shape = part_shape(&mut s).clone();
        let meshes = s.scene.render_meshes.clone();
        spoil(&mut s);
        for cmd in ["export.wcs", "export.program"] {
            match exported(&mut s, cmd) {
                Ok(_) => bad.push(format!("{name}: {cmd} released")),
                Err(why) if !why.contains("Fertigteil") => bad.push(format!("{name}: {cmd}: {why}")),
                Err(_) => {}
            }
        }
        *part_shape(&mut s) = shape;
        s.scene.render_meshes = meshes;
    }
    exported(&mut s, "export.wcs").expect("the plate as it was");
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

/// A path from elsewhere (an old project, an import) that cuts 2 mm into the
/// part is not released, upright too.
#[test]
fn an_upright_path_that_cuts_the_part_is_not_released() {
    let mut s = plate_planned(|_| {});
    let op = s.cam_engine.operations.iter().find(|o| o.toolpath_id.is_some() && o.kind == crate::cam::OperationKind::FaceMilling).expect("facing");
    let id = op.toolpath_id.unwrap();
    s.cam.active_toolpath = Some(id);
    exported(&mut s, "export.wcs").expect("as generated");
    for p in &mut s.cam.toolpaths.get_mut(&id).unwrap().points {
        p.position.z -= 2.0;
    }
    let why = exported(&mut s, "export.wcs").expect_err("2 mm into the part");
    assert!(why.contains("Bauteilverletzung"), "{why}");
}

fn box_tris(a: DVec3, b: DVec3) -> Vec<[DVec3; 3]> {
    let c = |i: usize| dvec3(if i & 1 == 0 { a.x } else { b.x }, if i & 2 == 0 { a.y } else { b.y }, if i & 4 == 0 { a.z } else { b.z });
    // Bottom first, top second.
    [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]]
        .iter()
        .flat_map(|q| [[c(q[0]), c(q[1]), c(q[2])], [c(q[0]), c(q[2]), c(q[3])]])
        .collect()
}

/// A2: a ray that meets an odd number of surfaces is unknown, not free; the
/// path beside and above the part stays free.
#[test]
fn a2_an_unknown_ray_is_not_free_space() {
    let (a, b) = (DVec3::ZERO, dvec3(40.0, 30.0, 20.0));
    let win = Aabb { min: dvec3(-20.0, -20.0, -5.0), max: dvec3(60.0, 50.0, 30.0) };
    let mut tris = box_tris(a, b);
    // One of the two triangles of the top.
    tris.remove(2);
    let c = PartGougeChecker::from_triangles(&tris, &win, PART_RAY_SPACING_MM).unwrap();
    let hit = |p: &Toolpath| c.check(p, 3.0, DVec3::Z, RemovalProfile::FlatEnd, 30.0).is_some();
    assert!(hit(&line(dvec3(35.0, 4.0, 10.0), dvec3(38.0, 5.0, 10.0))), "under the missing triangle");
    assert!(hit(&line(dvec3(4.0, 24.0, 10.0), dvec3(5.0, 26.0, 10.0))), "under the other one");
    assert!(!hit(&line(dvec3(-10.0, -10.0, 10.0), dvec3(50.0, -10.0, 10.0))), "beside the part");
    assert!(!hit(&line(dvec3(-10.0, 15.0, 20.0), dvec3(50.0, 15.0, 20.0))), "on the top");
}

/// A check that cannot be made (no axis, no flute, no numbers) is no pass, and
/// a tool thinner than the lateral tolerance is checked too.
#[test]
fn a2_a_check_that_cannot_be_made_is_no_pass() {
    let win = Aabb { min: dvec3(-20.0, -20.0, -5.0), max: dvec3(60.0, 50.0, 30.0) };
    let c = PartGougeChecker::from_triangles(&box_tris(DVec3::ZERO, dvec3(40.0, 30.0, 20.0)), &win, 0.1).unwrap();
    let flat = RemovalProfile::FlatEnd;
    let free = line(dvec3(-10.0, -10.0, 10.0), dvec3(50.0, -10.0, 10.0));
    assert!(c.check(&free, 3.0, DVec3::Z, flat, 20.0).is_none());
    assert!(c.check(&free, 3.0, DVec3::ZERO, flat, 20.0).is_some(), "no axis");
    assert!(c.check(&free, 3.0, DVec3::Z, flat, 0.0).is_some(), "no flute");
    assert!(c.check(&free, f64::NAN, DVec3::Z, flat, 20.0).is_some(), "no diameter");
    let nowhere = line(dvec3(-10.0, f64::NAN, 10.0), dvec3(50.0, -10.0, 10.0));
    assert!(c.check(&nowhere, 3.0, DVec3::Z, flat, 20.0).is_some(), "no place");
    // Ø0.4 mm, 3 mm deep into the top.
    assert!(c.check(&line(dvec3(5.0, 15.0, 17.0), dvec3(30.0, 15.0, 17.0)), 0.2, DVec3::Z, flat, 20.0).is_some(), "thin tool");
    assert!(c.check(&line(dvec3(5.0, 15.0, 20.0), dvec3(30.0, 15.0, 20.0)), 0.2, DVec3::Z, flat, 20.0).is_none(), "thin tool on the top");
}

/// The rays are limited in number (4000 per axis): what lies beyond them is
/// not free.
#[test]
fn a2_beyond_the_rays_is_not_free_space() {
    let (a, b) = (DVec3::ZERO, dvec3(3000.0, 10.0, 20.0));
    let win = Aabb { min: a - DVec3::splat(2.0), max: b + DVec3::splat(2.0) };
    let c = PartGougeChecker::from_triangles(&box_tris(a, b), &win, PART_RAY_SPACING_MM).unwrap();
    let at = |x: f64, z: f64| c.check(&line(dvec3(x, 5.0, z), dvec3(x + 10.0, 5.0, z)), 3.0, DVec3::Z, RemovalProfile::FlatEnd, 30.0).is_some();
    assert!(at(1000.0, 15.0));
    assert!(at(2900.0, 15.0), "beyond the last ray");
    assert!(!at(1000.0, 20.0));
}

// ---- heights of obstacles ---------------------------------------------------

fn plate_face() -> CamFeature {
    let mut f = CamFeature::planar_face(
        FeatureId(1),
        "Fläche",
        BodyId(1),
        FaceId(1),
        dvec3(50.0, 30.0, 20.0),
        DVec3::Z,
        6000.0,
        Some(Aabb { min: dvec3(0.0, 0.0, 20.0), max: dvec3(100.0, 60.0, 20.0) }),
        1.0,
    );
    f.boundary_polyline = [(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)].iter().map(|&(x, y)| dvec3(x, y, 20.0)).collect();
    f
}

fn boss(bounds: Option<Aabb>, depth: f64) -> CamFeature {
    CamFeature::boss(FeatureId(2), "Zapfen", BodyId(1), vec![FaceId(2)], dvec3(50.0, 30.0, 25.0), DVec3::Z, 20.0, 20.0, depth, bounds, 0.9)
}

/// A3: a boss whose height nobody knows stands in the way like one that is
/// known to stand up — it is not left out and gets no made-up height.
#[test]
fn a3_an_obstacle_of_unknown_height_is_not_left_out() {
    let nan = Some(Aabb { min: dvec3(40.0, 20.0, f64::NAN), max: dvec3(60.0, 40.0, f64::NAN) });
    let mut bad = Vec::new();
    for (name, b) in [("no bounds, no depth", boss(None, 0.0)), ("bounds without numbers", boss(nan, 10.0)), ("depth without a number", boss(None, f64::NAN))] {
        let face = plate_face();
        let all = [face.clone(), b];
        let set = crate::cam::validation::facing_obstacle_set_ex(&face, DVec3::Z, &all, 10.0, None);
        if !blocks(&set) {
            bad.push(name);
        }
    }
    assert!(bad.is_empty(), "taken for free space: {bad:?}");
    // Known and below the face: free as before.
    let low = boss(Some(Aabb { min: dvec3(40.0, 20.0, 5.0), max: dvec3(60.0, 40.0, 12.0) }), 7.0);
    let face = plate_face();
    let set = crate::cam::validation::facing_obstacle_set_ex(&face, DVec3::Z, &[face.clone(), low], 10.0, None);
    assert!(!blocks(&set));
}

/// A3: a planar face without bounds has its height from its outline.
#[test]
fn a3_a_face_without_bounds_is_judged_by_its_outline() {
    let face = plate_face();
    let mut step = plate_face();
    step.id = FeatureId(3);
    step.name = "Stufe".into();
    step.bounds = None;
    step.dimensions.depth = 0.0;
    step.position = dvec3(50.0, 30.0, 35.0);
    step.boundary_polyline = [(40.0, 20.0), (60.0, 20.0), (60.0, 40.0), (40.0, 40.0)].iter().map(|&(x, y)| dvec3(x, y, 35.0)).collect();
    let set = crate::cam::validation::facing_obstacle_set_ex(&face, DVec3::Z, &[face.clone(), step.clone()], 10.0, None);
    let (circles, polys) = set.path_keepouts();
    let h = circles.iter().map(|c| c.height).chain(polys.iter().map(|p| p.height)).fold(0.0, f64::max);
    assert!((h - 15.0).abs() < 1e-6, "15 mm over the face, found {h}");
    // Lower than the face: free.
    step.position.z = 10.0;
    step.boundary_polyline.iter_mut().for_each(|p| p.z = 10.0);
    let set = crate::cam::validation::facing_obstacle_set_ex(&face, DVec3::Z, &[face.clone(), step], 10.0, None);
    assert!(!blocks(&set));
}

/// A3: whether an opening of a face is clear is asked of the B-Rep; no answer
/// is no „clear“, and material reaching high above the opening is found.
#[test]
fn a3_an_opening_is_clear_only_when_the_brep_says_so() {
    use crate::cam::material_side::{GeometryEpoch, classify_face_inners, classify_facing_inner_region};
    let dir = tempfile::tempdir().unwrap();
    let inner: Vec<DVec3> = [(30.0, 20.0), (60.0, 20.0), (60.0, 45.0), (30.0, 45.0)].iter().map(|&(x, y)| dvec3(x, y, 20.0)).collect();
    let mut face = plate_face();
    face.inner_boundary_polylines = vec![inner.clone()];
    let all = [face.clone()];
    let entries = classify_face_inners(&face, DVec3::Z, &all, GeometryEpoch::from_features(&all));
    let skip = |brep: Option<&Path>| classify_facing_inner_region(&entries[0], &face, DVec3::Z, &all, 10.0, Some(&inner), brep).void_skip;
    // The plate alone, its top at the face: clear.
    let brep = dir.path().join("plate.brep");
    assert!(crate::cad::occt_cyl::write_box_solid_brep(&brep, PLATE.0, dvec3(100.0, 60.0, 12.0)));
    assert!(skip(Some(&brep)), "nothing over the opening");
    // A tower 60 mm over it.
    let tower = dir.path().join("tower.brep");
    assert!(crate::cad::occt_cyl::write_box_solid_brep(&tower, PLATE.0, dvec3(100.0, 60.0, 80.0)));
    assert!(!skip(Some(&tower)), "material over the opening");
    // A B-Rep that cannot be read.
    let broken = dir.path().join("broken.brep");
    std::fs::write(&broken, "no brep").unwrap();
    assert!(!skip(Some(&broken)), "no answer is no clear opening");
}

/// Material beside the middle of an opening is an obstacle too; a wall that
/// only touches the outline is not.
#[test]
fn an_opening_is_looked_at_everywhere() {
    use crate::cam::material_side::{GeometryEpoch, MaterialSideKind, classify_face_inners, classify_facing_inner_region};
    let dir = tempfile::tempdir().unwrap();
    let inner: Vec<DVec3> = [(30.0, 20.0), (60.0, 20.0), (60.0, 45.0), (30.0, 45.0)].iter().map(|&(x, y)| dvec3(x, y, 20.0)).collect();
    let mut face = plate_face();
    face.inner_boundary_polylines = vec![inner.clone()];
    let all = [face.clone()];
    let mut entries = classify_face_inners(&face, DVec3::Z, &all, GeometryEpoch::from_features(&all));
    let brep = |name: &str, a: DVec3, b: DVec3| {
        let f = dir.path().join(name);
        assert!(crate::cad::occt_cyl::write_box_solid_brep(&f, a, b));
        f
    };
    let blocked = [
        brep("post", dvec3(32.0, 22.0, 0.0), dvec3(33.0, 23.0, 40.0)),
        brep("rib", dvec3(31.0, 40.0, 0.0), dvec3(59.0, 40.05, 21.0)),
        brep("roof", dvec3(10.0, 10.0, 30.0), dvec3(90.0, 50.0, 40.0)),
        brep("half a roof", dvec3(10.0, 10.0, 30.0), dvec3(35.0, 50.0, 40.0)),
    ];
    let clear = [
        brep("floor", dvec3(0.0, 0.0, 0.0), dvec3(100.0, 60.0, 12.0)),
        brep("wall at the rim", dvec3(60.0, 0.0, 0.0), dvec3(100.0, 60.0, 80.0)),
        brep("post below the face", dvec3(32.0, 22.0, 0.0), dvec3(33.0, 23.0, 19.0)),
    ];
    // As an opening of the face, and as a recognised pocket.
    for matched in [false, true] {
        if matched {
            entries[0].kind = MaterialSideKind::PocketVoid;
            entries[0].matched_feature_id = Some(FeatureId(77));
        }
        let decide = |f: &Path| classify_facing_inner_region(&entries[0], &face, DVec3::Z, &all, 10.0, Some(&inner), Some(f));
        for f in &blocked {
            let d = decide(f);
            assert!(!d.void_skip && d.emit_keepout, "{}, matched {matched}: {}", f.display(), d.reason);
        }
        for f in &clear {
            assert!(decide(f).void_skip, "{}, matched {matched}", f.display());
        }
    }
}

/// The plate with `detail` standing on it (one body).
fn plate_with(detail: opencascade::primitives::Shape) -> AppState {
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("detail.step");
    let all: Shape = Shape::box_from_corners(PLATE.0, PLATE.1).union(&detail).into();
    crate::cad::step_io::write_step(&all, &step).unwrap();
    let s = load(&step, None).unwrap();
    assert_eq!(s.document.as_ref().unwrap().bodies.len(), 1);
    s
}

/// A detail narrower than the ray grid is found wherever it stands between
/// the rays, and what passes beside it is let through.
#[test]
fn details_between_the_rays_are_found() {
    use opencascade::primitives::Shape;
    let mut missed = Vec::new();
    for k in 0..7 {
        let x = 40.0 + 0.083 * k as f64;
        let y = 30.0 + 0.071 * k as f64;
        for w in [0.02, 0.1, 0.3, 0.45] {
            // A rib and a pin (a slanting rib: `part_details`).
            let straight = Shape::box_from_corners(dvec3(x, 5.0, 19.0), dvec3(x + w, 55.0, 25.0));
            let pin = Shape::cylinder(dvec3(x, y, 19.0), w * 0.5, DVec3::Z, 6.0);
            for (name, shape) in [("rib", straight), ("pin", pin)] {
                let s = plate_with(shape);
                let o = shift(&s);
                let at = |x: f64, y: f64, z: f64| dvec3(x, y, z) + o;
                // Across it, 3 mm over the plate; the tool centre runs by.
                if let_through(&s, &line(at(10.0, y, 23.0), at(80.0, y, 23.0))) {
                    missed.push(format!("{name} {w} at {x:.3}"));
                }
                // Along it, a hair beside, and over it.
                assert!(let_through(&s, &line(at(x - 5.02 - w, 0.0, 23.0), at(x - 5.02 - w, 60.0, 23.0))), "{name} {w} at {x:.3}: beside");
                assert!(let_through(&s, &line(at(10.0, y, 25.0), at(80.0, y, 25.0))), "{name} {w} at {x:.3}: over");
            }
        }
    }
    assert!(missed.is_empty(), "missed: {}", missed.join(", "));
}

/// A cut into a wall is found from the lateral tolerance on, wherever the
/// grid lies to it: along the axes, slanting, round, and in a pocket.
#[test]
fn a_cut_into_a_wall_is_found_wherever_the_grid_lies() {
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("walls.step");
    let pocket = Shape::box_from_corners(dvec3(20.0, 15.0, 10.0), dvec3(50.0, 45.0, 30.0));
    let bore = Shape::cylinder(dvec3(75.0, 30.0, -1.0), 12.0, DVec3::Z, 40.0);
    let part: Shape = Shape::box_from_corners(PLATE.0, PLATE.1).subtract(&pocket).into();
    let part: Shape = part.subtract(&bore).into();
    crate::cad::step_io::write_step(&part, &step).unwrap();
    let mut wrong = Vec::new();
    for deg in [0.0f64, 23.0] {
        let turn = glam::DMat4::from_rotation_z(deg.to_radians());
        let s = load(&step, (deg != 0.0).then_some(turn)).unwrap();
        let w = {
            let o = s.scene.objects.iter().find(|o| o.cad_body_id.is_some()).unwrap();
            s.scene.world_matrix(o.id).unwrap() * turn
        };
        for k in 0..7 {
            let at = 0.077 * k as f64;
            let window = Aabb { min: DVec3::splat(-100.0) + dvec3(at, 0.5 - at, 0.0), max: DVec3::splat(100.0) };
            let c = checker_of(&s, &window).unwrap();
            let free = |cut: f64| {
                let p = |x: f64, y: f64| w.transform_point3(dvec3(x, y, 12.0));
                let e = 5.0 - cut;
                let ring: Vec<DVec3> = (0..=180).map(|i| (i as f64 * 2.0f64).to_radians()).map(|a| p(75.0 + (12.0 - e) * a.cos(), 30.0 + (12.0 - e) * a.sin())).collect();
                [
                    ("left side", vec![p(-e, -10.0), p(-e, 70.0)]),
                    ("right side", vec![p(100.0 + e, -10.0), p(100.0 + e, 70.0)]),
                    ("front side", vec![p(-10.0, -e), p(110.0, -e)]),
                    ("pocket", vec![p(20.0 + e, 25.0), p(20.0 + e, 35.0)]),
                    ("bore", ring),
                ]
                .map(|(name, pts)| {
                    let path = Toolpath::new(ToolpathId(1), "t", pts.into_iter().map(|q| ToolpathPoint::xyz(q, MotionType::Feed)).collect());
                    (name, c.check(&path, 5.0, DVec3::Z, RemovalProfile::FlatEnd, 30.0).is_none())
                })
            };
            wrong.extend(free(0.0).into_iter().filter(|r| !r.1).map(|r| format!("{} {deg}°/{k}: to size, refused", r.0)));
            wrong.extend(free(0.3).into_iter().filter(|r| r.1).map(|r| format!("{} {deg}°/{k}: 0.3 mm too deep, passed", r.0)));
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// How much the search for details finds on the parts here, and how long it
/// takes beside the ray grid.
#[test]
#[ignore = "measurement"]
fn survey_details() {
    for rel in ["feature_gallery.step", "tasche.step", "tasche_1.step", "bolted_flange.step", "fig8.step", "baluster.step", "engraved_cylinder.step", "rundstab_example_helix.step", "platte_vcarve.step", "nist/nist_stc_10_asme1_ap242-e2.stp"] {
        let s = load(&testdata(rel), None).unwrap();
        let t = std::time::Instant::now();
        let c = PartGougeChecker::of_parts(&s.scene, s.document.as_ref(), None, 2.0);
        let ms = t.elapsed().as_millis();
        match c {
            Ok(Some(c)) => eprintln!("SURVEY {rel}: {} rays, {:?} details, {ms} ms", c.ray_count(), c.detail_count()),
            Ok(None) => eprintln!("SURVEY {rel}: no part"),
            Err(e) => eprintln!("SURVEY {rel}: {e}"),
        }
    }
}

/// The part check as path generation and export make it; a part that cannot
/// be checked lets nothing through.
const NO_CHECKER_LETS_THROUGH: bool = false;
pub(super) fn checker_of(s: &AppState, window: &Aabb) -> Option<PartGougeChecker> {
    PartGougeChecker::of_parts(&s.scene, s.document.as_ref(), Some(window), 2.0).ok().flatten()
}
/// Something stands in the way of the path at every height it could cut.
fn blocks(set: &crate::cam::material_side::FacingObstacleSet) -> bool {
    let (circles, polys) = set.path_keepouts();
    let eps = crate::cam::material_side::FACE_HEIGHT_EPS_MM;
    let holds = |h: f64, name: &str| h > eps || crate::cam::validation::holds_at_every_height(name);
    circles.iter().any(|c| holds(c.height, &c.name)) || polys.iter().any(|p| holds(p.height, &p.name))
}

/// A gap in the top right over one in the bottom, too few edges to call the
/// mesh open: a ray through both meets nothing, and is unknown all the same.
#[test]
fn a2_a_ray_through_two_gaps_is_unknown() {
    let mut s = plate_planned(|_| {});
    // The top and the bottom as a net of 40 x 24 squares, one square missing.
    let o = shift(&s);
    let mut m = (*part_shape(&mut s).calc_mesh().unwrap()).clone();
    let (lo, hi) = m.vertices.iter().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), p| (l.min(*p), h.max(*p)));
    let (nx, ny) = (40usize, 24usize);
    let at = |i: usize, j: usize, z: f64| dvec3(lo.x + (hi.x - lo.x) * i as f64 / nx as f64, lo.y + (hi.y - lo.y) * j as f64 / ny as f64, z);
    let mut quads: Vec<[DVec3; 4]> = Vec::new();
    for z in [lo.z, hi.z] {
        for i in 0..nx {
            for j in 0..ny {
                if (i, j) != (20, 12) {
                    quads.push([at(i, j, z), at(i + 1, j, z), at(i + 1, j + 1, z), at(i, j + 1, z)]);
                }
            }
        }
    }
    for i in 0..nx {
        for j in [0, ny] {
            quads.push([at(i, j, lo.z), at(i + 1, j, lo.z), at(i + 1, j, hi.z), at(i, j, hi.z)]);
        }
    }
    for j in 0..ny {
        for i in [0, nx] {
            quads.push([at(i, j, lo.z), at(i, j + 1, lo.z), at(i, j + 1, hi.z), at(i, j, hi.z)]);
        }
    }
    m.vertices = quads.iter().flatten().copied().collect();
    m.indices = (0..quads.len() as u32).flat_map(|q| [0, 1, 2, 0, 2, 3].map(|k| 4 * q + k)).collect();
    part_shape(&mut s).set_calc_mesh(Ok(std::sync::Arc::new(m)));
    let win = Aabb { min: lo + o, max: hi + o };
    let c = PartGougeChecker::of_parts(&s.scene, s.document.as_ref(), Some(&win), 2.0).expect("usable but for the gap").unwrap();
    let gap = (at(20, 12, 0.0) + at(21, 13, 0.0)) * 0.5 + dvec3(o.x, o.y, 0.0);
    let hit = |z: f64| c.check(&line(dvec3(gap.x, gap.y, z), dvec3(gap.x + 0.3, gap.y, z)), 0.6, DVec3::Z, RemovalProfile::FlatEnd, 40.0);
    assert_eq!(hit(lo.z + o.z + 5.0).expect("in the gap").kind, crate::cam::part_gouge::GougeKind::Unknown);
    assert!(hit(hi.z + o.z).is_none(), "over the part");
}

// ---- survey -----------------------------------------------------------------

/// Survey (not a regression test): the part meshes of every test part — open
/// edges after welding, the widest gap, rays with an odd number of hits.
/// `CAM_MESH_DIR` names a further folder.
#[test]
#[ignore = "survey"]
fn survey_part_meshes() {
    let mut files = Vec::new();
    let mut dirs: Vec<PathBuf> = ["", "nist", "phase7_1", "phase8", "phase9", "stl"].iter().map(|d| testdata(d)).collect();
    dirs.extend(std::env::var_os("CAM_MESH_DIR").map(PathBuf::from));
    for d in dirs {
        for e in std::fs::read_dir(d).unwrap().flatten() {
            if e.path().extension().and_then(|x| x.to_str()).is_some_and(|x| matches!(x, "step" | "stp" | "stl")) {
                files.push(e.path());
            }
        }
    }
    files.sort();
    let tmp = tempfile::tempdir().unwrap();
    for f in files {
        let name = f.file_name().unwrap().to_string_lossy().into_owned();
        let step = if f.extension().is_some_and(|x| x == "stl") {
            match stl_as_step(&f, tmp.path()) {
                Ok(p) => p,
                Err(e) => {
                    println!("{name}: {e}");
                    continue;
                }
            }
        } else {
            f.clone()
        };
        let s = match load(&step, None) {
            Ok(s) => s,
            Err(e) => {
                println!("{name}: {e}");
                continue;
            }
        };
        for o in s.scene.objects.iter().filter(|o| o.cad_body_id.is_some()) {
            let Some(m) = o.mesh_id.and_then(|i| s.scene.render_meshes.get(&i)) else {
                println!("{name}: {} no mesh", o.name);
                continue;
            };
            let key = |p: DVec3| [p.x, p.y, p.z].map(|v| (v * 1000.0).round() as i64);
            let mut edges: std::collections::HashMap<([i64; 3], [i64; 3]), u32> = Default::default();
            for t in m.indices.chunks_exact(3) {
                let k = [0, 1, 2].map(|i| key(m.vertices[t[i] as usize]));
                if k[0] == k[1] || k[1] == k[2] || k[0] == k[2] {
                    continue;
                }
                for (a, b) in [(k[0], k[1]), (k[1], k[2]), (k[2], k[0])] {
                    *edges.entry(if a < b { (a, b) } else { (b, a) }).or_default() += 1;
                }
            }
            let open: Vec<f64> = edges
                .iter()
                .filter(|(_, n)| *n % 2 == 1)
                .map(|((a, b), _)| (0..3).map(|i| ((a[i] - b[i]) as f64 / 1000.0).powi(2)).sum::<f64>().sqrt())
                .collect();
            let tris: Vec<[DVec3; 3]> = m.indices.chunks_exact(3).map(|t| [0, 1, 2].map(|i| m.vertices[t[i] as usize])).collect();
            let lo = m.vertices.iter().copied().fold(DVec3::splat(f64::INFINITY), DVec3::min);
            let hi = m.vertices.iter().copied().fold(DVec3::splat(f64::NEG_INFINITY), DVec3::max);
            let d = 0.5;
            let (nx, ny) = ((((hi.x - lo.x) / d) as usize + 4).min(4000), (((hi.y - lo.y) / d) as usize + 4).min(4000));
            let rays = crate::cam::rest_dexel_mesh::cast_vertical_rays(lo.x - 1.0, lo.y - 1.0, d, d, nx, ny, &tris);
            println!(
                "{name}: {} tris {} open {} (sum {:.2} mm, max {:.2}) rays {} unknown {}",
                o.name,
                tris.len(),
                open.len(),
                open.iter().sum::<f64>(),
                open.iter().copied().fold(0.0, f64::max),
                rays.len(),
                rays.iter().filter(|r| r.is_none()).count()
            );
        }
    }
}

fn stl_as_step(stl: &Path, dir: &Path) -> Result<PathBuf, String> {
    let out = dir.join(stl.file_name().unwrap()).with_extension("step");
    crate::cad::stl::stl_to_step(stl, &out, crate::cad::stl::StlUnit::Mm)?;
    Ok(out)
}

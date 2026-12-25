//! One obstacle set for every strategy (2026-12-25): the same face gives the
//! same obstacles whatever clears it, and the pocket's balance, the tool
//! diameter limit and the tilted view work with the outlines the path keeps off.

use super::fail_closed_tests::{exported, run};
use super::pose_survey_tests::{part_on_rotary, plan_with};
use crate::app::state::AppState;
use crate::cam::feature::FeatureKind;
use crate::cam::operations::OperationKind;
use crate::cam::toolpath_job::ToolpathJobSpec;
use glam::{DVec3, dvec3};

type Outline = Vec<[i64; 3]>;

/// The obstacles of a job in µm, in a fixed order.
fn obstacles(j: &ToolpathJobSpec) -> (Vec<(Outline, i64)>, Vec<(Outline, i64)>) {
    let um = |v: f64| (v * 1000.0).round() as i64;
    let at = |p: DVec3| [um(p.x), um(p.y), um(p.z)];
    let mut circles: Vec<_> = j.islands.iter().map(|i| (vec![at(i.center_world), [um(i.radius), 0, 0]], um(i.height))).collect();
    let mut polys: Vec<_> = j.facing_obstacle_polys.iter().map(|p| (p.points_world.iter().map(|q| at(*q)).collect(), um(p.height))).collect();
    circles.sort();
    polys.sort();
    (circles, polys)
}

/// The job of the operation on `face` when it runs as `kind` with tool `tool_d`.
fn job_as(s: &mut AppState, face: &str, kind: OperationKind, tool_d: f64) -> ToolpathJobSpec {
    let engine = &mut s.cam_engine;
    let id = engine.features.iter().find(|f| f.name.ends_with(face)).unwrap().id;
    let mut tool = s.cam.tools.values().find(|t| (t.diameter - 12.0).abs() < 1e-6).unwrap().clone();
    tool.diameter = tool_d;
    let i = engine.operations.iter().position(|o| o.feature_id == id && o.kind == OperationKind::FaceMilling).expect("operation on the face");
    let was = engine.operations[i].clone();
    engine.operations[i].kind = kind;
    engine.operations[i].tool_id = Some(tool.id);
    let breps = crate::cam::session::body_breps(s.document.as_ref(), &s.scene);
    let job = engine.jobs_of(Some(was.id), &[tool], s.cam.stock.as_ref(), Some(&breps.map)).pop().expect("job");
    engine.operations[i] = was;
    job
}

/// B2: Stock-Räumen, Adaptiv and the pocket strategy took a fixed Ø10 and no
/// B-Rep, Planfräsen its tool and the B-Rep: other obstacles on one face.
#[test]
fn a_face_has_the_same_obstacles_for_every_strategy() {
    let mut s = part_on_rotary("testdata/feature_gallery.step", 90.0, None);
    let want = obstacles(&job_as(&mut s, "F13", OperationKind::FaceMilling, 12.0));
    assert!(!want.1.is_empty(), "F13 has neighbours above it");
    for kind in [OperationKind::FaceMilling, OperationKind::StockClearing, OperationKind::AdaptiveClearing, OperationKind::PocketMilling] {
        for d in [4.0, 12.0, 20.0] {
            assert_eq!(obstacles(&job_as(&mut s, "F13", kind, d)), want, "{kind:?} Ø{d}");
        }
    }
}

/// A plate with a pocket and a block standing in it (part of the plate).
fn pocket_with_block(dir: &std::path::Path) -> AppState {
    use opencascade::primitives::Shape;
    let plate = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(120.0, 80.0, 20.0));
    let pocket = Shape::box_from_corners(dvec3(15.0, 15.0, 10.0), dvec3(105.0, 65.0, 21.0));
    let block = Shape::box_from_corners(dvec3(40.0, 36.0, 9.0), dvec3(80.0, 44.0, 20.0));
    let part: Shape = Shape::from(plate.subtract(&pocket)).union(&block).into();
    let step = dir.join("pocket_block.step");
    crate::cad::step_io::write_step(&part, &step).unwrap();
    plan_with(&step, &[])
}

/// B3: the pocket knew round islands only. A long block in it counted as
/// material left over (balance) and as free room (passages).
#[test]
fn a_pocket_knows_the_outline_of_its_island() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = pocket_with_block(dir.path());
    let op = s.cam_engine.operations.iter().find(|o| o.kind == OperationKind::PocketMilling).expect("pocket operation").clone();
    let breps = crate::cam::session::body_breps(s.document.as_ref(), &s.scene);
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let job = s.cam_engine.jobs_of(Some(op.id), &tools, s.cam.stock.as_ref(), Some(&breps.map)).pop().expect("job");
    let region = crate::cam::pocket_strategy::PocketRegion::from_job(&job, crate::cam::material_side::GeometryEpoch(0));
    let footprint = crate::cam::pocket_strategy::stock::PocketFootprint::from_region(&region).expect("footprint");
    // The part lies with its middle on the origin: the block is ±20 × ±4.
    // On the block, beside its long side, and past its end.
    assert!(!footprint.contains(0.0, 0.0), "the block is no pocket: {:?}", region.islands);
    assert!(footprint.contains(0.0, -10.0) && footprint.contains(-30.0, 0.0), "{:?}", region.islands);
    // Its path stays off the block and the program is released.
    let tid = op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?}", op.strategy_notes));
    let r = tools.iter().find(|t| Some(t.id) == op.tool_id).unwrap().diameter * 0.5;
    let top = s.cam.stock.as_ref().unwrap().aabb.max.z;
    for p in s.cam.toolpaths[&tid].points.iter().filter(|p| p.position.z < top - 3.0) {
        let q = p.position;
        let d = (q.x.abs() - 20.0).max(0.0).hypot((q.y.abs() - 4.0).max(0.0));
        assert!(d >= r - 0.02, "tool at {q} on the block");
    }
    run(&mut s, "plan.toolpaths");
    exported(&mut s, "export.program").unwrap();
}

/// B4: a long thin wall on a face is no disc of its length.
#[test]
fn a_thin_wall_does_not_limit_the_tool_like_a_disc() {
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let plate = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(120.0, 60.0, 15.0));
    let wall = Shape::box_from_corners(dvec3(35.0, 28.0, 14.0), dvec3(85.0, 32.0, 25.0));
    let part: Shape = plate.union(&wall).into();
    let step = dir.path().join("wall.step");
    crate::cad::step_io::write_step(&part, &step).unwrap();
    let s = super::pose_survey_tests::load(&step, None).unwrap();
    let face = s
        .cam_engine
        .features
        .iter()
        .find(|f| f.kind == FeatureKind::PlanarFace && f.orientation.z > 0.99 && f.bounds.is_some_and(|b| b.size().x > 100.0))
        .expect("top face");
    let d = crate::cam::validation::max_facing_tool_diameter(face, DVec3::Z, &s.cam_engine.features).expect("the wall limits it");
    // Beside the wall 28 mm stay free on each side (less 0.5 reserve).
    assert!((d - 27.5).abs() < 0.2, "Ø {d}");
}

/// A shape on a tilted face that is no feature is an obstacle there too, as
/// seen from above (`free_form_obstacles`).
#[test]
fn a_free_form_on_a_tilted_face_is_an_obstacle() {
    let mut s = part_on_rotary("testdata/feature_gallery.step", 90.0, None);
    let mut job = job_as(&mut s, "F7", OperationKind::FaceMilling, 12.0);
    assert!(job.approach.z.abs() < 0.1, "F7 is cut turned: {}", job.approach);
    // Everything recognised is covered: nothing left over.
    let left = crate::cam::toolpath_gen::rough3d::free_form_obstacles(&job);
    assert!(left.is_empty(), "{left:?}");
    // A bump on the plane whose feature nobody recognised.
    use opencascade::primitives::Shape;
    let a = job.approach.normalize();
    let c = job.feature.boundary_polyline.iter().copied().sum::<DVec3>() / job.feature.boundary_polyline.len() as f64;
    let ball = Shape::sphere(6.0).at(c).build();
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("bump.brep");
    Shape::from(ball).write_brep_text(&path).unwrap();
    job.brep_path = Some(path);
    job.islands.clear();
    job.facing_obstacle_polys.clear();
    job.stock_aabb = Some(crate::geometry::bounding_box::Aabb { min: c - DVec3::splat(20.0), max: c + DVec3::splat(20.0) });
    let found = crate::cam::toolpath_gen::rough3d::free_form_obstacles(&job);
    assert_eq!(found.len(), 1, "{found:?}");
    let far = found[0].points_world.iter().map(|p| (*p - c - a * (*p - c).dot(a)).length()).fold(0.0, f64::max);
    assert!((far - 6.0).abs() < 0.3, "radius {far}");
}

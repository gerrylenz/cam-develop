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
    let region = crate::cam::pocket_strategy::PocketRegion::from_job(&job, crate::cam::geometry_snapshot::SessionDerivationSeq(0));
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
    let d = crate::cam::validation::max_facing_tool_diameter(face, DVec3::Z, &s.cam_engine.features, None).expect("the wall limits it");
    // Beside the wall 28 mm stay free on each side (less 0.5 reserve).
    assert!((d - 27.5).abs() < 0.2, "Ø {d}");
}

/// A cone standing in a ring groove is Ø 60 at its foot, Ø 40 where the face
/// is: the tool choice sees it there, as the path does, not its foot.
#[test]
fn a_conical_boss_limits_the_tool_where_the_face_is() {
    use crate::cam::validation::max_facing_tool_diameter;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId};
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("cone.brep");
    let plate = Shape::box_from_corners(dvec3(-60.0, -60.0, 0.0), dvec3(60.0, 60.0, 15.0));
    let groove = Shape::cylinder(dvec3(0.0, 0.0, 5.0), 35.0, DVec3::Z, 11.0);
    let cone = Shape::cone().at(dvec3(0.0, 0.0, 5.0)).bottom_radius(30.0).top_radius(10.0).height(20.0).z_angle(std::f64::consts::TAU).build();
    let part: Shape = plate.subtract(&groove).union(&cone).into();
    part.write_brep_text(&path).unwrap();
    let planar = |id: u64, z: f64, half: f64| {
        let b = Aabb { min: dvec3(-half, -half, z), max: dvec3(half, half, z) };
        crate::cam::feature::CamFeature::planar_face(FeatureId(id), "f", BodyId(1), FaceId(id), dvec3(0.0, 0.0, z), DVec3::Z, 100.0, Some(b), 1.0)
    };
    let face = planar(1, 15.0, 60.0);
    let mut boss = planar(2, 5.0, 30.0);
    boss.kind = FeatureKind::Boss;
    boss.name = "Zapfen".into();
    boss.dimensions = crate::cam::feature::FeatureDimensions { primary: 60.0, secondary: 0.0, depth: 20.0 };
    boss.bounds = Some(Aabb { min: dvec3(-30.0, -30.0, 5.0), max: dvec3(30.0, 30.0, 25.0) });
    let all = [face.clone(), boss];
    let foot = max_facing_tool_diameter(&face, DVec3::Z, &all, None).expect("limited");
    let seen = max_facing_tool_diameter(&face, DVec3::Z, &all, Some(&path)).expect("limited");
    // 60 - 30 - 0.5 beside the foot, 60 - 20 - 0.5 beside the cone at the face.
    assert!((foot - 29.5).abs() < 0.2, "Ø {foot}");
    assert!((seen - 39.5).abs() < 0.8, "Ø {seen}");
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

/// Where a low pad stands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Pad {
    /// In the middle of a plate.
    Middle,
    /// At its edge.
    Edge,
    /// A step over its whole width.
    Step,
    /// Round, in the middle.
    Round,
    /// On the floor of a pocket, in the middle.
    Pocket,
    /// On the floor of a pocket, against its wall.
    PocketWall,
    /// On the floor of a round pocket, against its wall.
    RoundPocketWall,
    /// A lip along the open side of a pocket, on its floor.
    Lip,
}

/// A pad of height `h` on a plate.
pub(super) fn low_pad(dir: &std::path::Path, h: f64, at: Pad) -> AppState {
    use opencascade::primitives::Shape;
    let plate = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(120.0, 80.0, 20.0));
    let pocket = matches!(at, Pad::Pocket | Pad::PocketWall | Pad::RoundPocketWall | Pad::Lip);
    let (base, floor): (Shape, f64) = if at == Pad::RoundPocketWall {
        (plate.subtract(&Shape::cylinder(dvec3(60.0, 40.0, 10.0), 30.0, DVec3::Z, 11.0)).into(), 10.0)
    } else if pocket {
        (plate.subtract(&Shape::box_from_corners(dvec3(15.0, 15.0, 10.0), dvec3(if at == Pad::Lip { 121.0 } else { 105.0 }, 65.0, 21.0))).into(), 10.0)
    } else {
        (plate, 20.0)
    };
    let block = |x0: f64, y0: f64, x1: f64, y1: f64| Shape::box_from_corners(dvec3(x0, y0, floor - 1.0), dvec3(x1, y1, floor + h));
    let pad = match at {
        Pad::Middle | Pad::Pocket => block(45.0, 30.0, 75.0, 50.0),
        Pad::Edge => block(90.0, 30.0, 120.0, 50.0),
        Pad::Step => block(90.0, 0.0, 120.0, 80.0),
        Pad::PocketWall => block(80.0, 30.0, 105.0, 50.0),
        // Up to the round wall: what lies past it is the plate itself.
        Pad::RoundPocketWall => block(80.0, 30.0, 95.0, 50.0),
        Pad::Lip => block(110.0, 15.0, 120.0, 65.0),
        Pad::Round => Shape::cylinder(dvec3(60.0, 40.0, floor - 1.0), 12.0, DVec3::Z, h + 1.0),
    };
    let part: Shape = base.union(&pad).into();
    let step = dir.join(format!("pad_{h}_{at:?}.step"));
    crate::cad::step_io::write_step(&part, &step).unwrap();
    plan_with(&step, &[])
}

/// What the check against the finished part does not let a path cut is an
/// obstacle when the path is planned: no height between the two at which a
/// path is made only to be refused (until 2026-12-25: 0.05 to 0.35 mm over a
/// face, to 0.5 mm beside a pocket's floor).
#[test]
fn a_low_pad_is_planned_round_not_cut_and_refused() {
    let wrong = std::sync::Mutex::new(Vec::new());
    let dir = tempfile::tempdir().unwrap();
    let check = |at: Pad| {
        for h in [0.04, 0.06, 0.2, 0.34, 0.45, 0.6] {
            let mut s = low_pad(dir.path(), h, at);
            for o in s.cam_engine.operations.iter().filter(|o| o.enabled && o.toolpath_id.is_none()) {
                // The pad's own face may be cut already, on the way over it.
                let why = o.strategy_notes.last().cloned().unwrap_or_default();
                if crate::cam::session::nothing_to_cut_note(o).is_none() {
                    wrong.lock().unwrap().push(format!("pad {h} {at:?}: {} has no path: {why}", o.name));
                }
            }
            if let Err(e) = exported(&mut s, "export.program") {
                wrong.lock().unwrap().push(format!("pad {h} {at:?}: {e}"));
            }
        }
    };
    std::thread::scope(|t| {
        for some in [&[Pad::Middle, Pad::Edge][..], &[Pad::Step, Pad::Round], &[Pad::Pocket, Pad::PocketWall], &[Pad::RoundPocketWall, Pad::Lip]] {
            t.spawn(|| some.iter().for_each(|at| check(*at)));
        }
    });
    let wrong = wrong.into_inner().unwrap();
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The top of a ledge against a pocket's wall lies in no pocket floor's
/// outline: the top face round the pocket was an obstacle with its opening
/// filled, and the ledge got no path (2026-12-25).
#[test]
fn a_ledge_at_the_pocket_wall_is_faced() {
    let dir = tempfile::tempdir().unwrap();
    for (at, h) in [(Pad::PocketWall, 5.0), (Pad::RoundPocketWall, 5.0), (Pad::PocketWall, 0.6)] {
        let mut s = low_pad(dir.path(), h, at);
        // Part on z = 0..20 with its middle on the origin of the plane.
        let bottom = s.cam_engine.features.iter().filter_map(|f| f.bounds).map(|b| b.min.z).fold(f64::INFINITY, f64::min);
        let level = bottom + 10.0 + h;
        let f = s.cam_engine.features.iter().find(|f| f.kind == FeatureKind::PlanarFace && f.orientation.z > 0.99 && (f.position.z - level).abs() < 0.01).expect("ledge top").clone();
        assert!(crate::cam::validation::pocket_around_face(&f, DVec3::Z, &s.cam_engine.features).is_none());
        let op = s.cam_engine.operations.iter().find(|o| o.feature_id == f.id && o.kind == OperationKind::FaceMilling).expect("operation on the ledge").clone();
        // It is cut: by its own path, or already on the way over it.
        let Some(tid) = op.toolpath_id else {
            assert!(h < 1.0 && crate::cam::session::nothing_to_cut_note(&op).is_some(), "{at:?} {h}: {:?}", op.strategy_notes);
            continue;
        };
        let r = s.cam.tools.values().find(|t| Some(t.id) == op.tool_id).unwrap().diameter * 0.5;
        let low: Vec<_> = s.cam.toolpaths[&tid].points.iter().map(|p| p.position).filter(|p| p.z < bottom + 19.9).collect();
        assert!(low.iter().any(|p| (p.z - level).abs() < 0.01), "{at:?} {h}: reaches the ledge");
        for p in low {
            let free = if at == Pad::PocketWall { (45.0 - p.x.abs()).min(25.0 - p.y.abs()) } else { 30.0 - p.x.hypot(p.y) };
            assert!(free >= r - 0.02, "{at:?} {h}: tool Ø{} at {p} in the wall", 2.0 * r);
        }
        run(&mut s, "plan.toolpaths");
        exported(&mut s, "export.program").unwrap();
    }
}

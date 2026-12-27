//! Hollows with a round rim (spherical, turned from a curve) are free forms,
//! no bores (2026-12-27).

use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::feature::{CamFeature, FeatureKind};
use glam::DVec3;
use opencascade::primitives::{Edge, Face, Shape, Wire};

fn v(x: f64, y: f64, z: f64) -> DVec3 {
    DVec3::new(x, y, z)
}

fn features(shape: &Shape) -> Vec<CamFeature> {
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("part.step");
    crate::cad::step_io::write_step(shape, &step).unwrap();
    let (mut doc, _) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
    let mut engine = crate::cam::engine::CamEngine::default();
    engine.run_recognition(&mut doc).unwrap();
    engine.features
}

fn block() -> Shape {
    Shape::box_from_corners(v(-35.0, -35.0, 0.0), v(35.0, 35.0, 20.0))
}

fn ball(r: f64, x: f64, z: f64) -> Shape {
    Shape::sphere(r).at(v(x, 0.0, z)).build()
}

/// A shallow spherical dish in the block, three small hollows in its bottom.
fn dish_with_hollows() -> Shape {
    [-10.0, 0.0, 10.0].into_iter().fold(block().subtract(&ball(60.0, 0.0, 76.0)).into(), |s: Shape, x| s.subtract(&ball(2.5, x, 17.0)).into())
}

/// `shape` with its stock, auto plan and paths.
fn planned(shape: &Shape) -> crate::cam::engine::CamEngine {
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("part.step");
    crate::cad::step_io::write_step(shape, &step).unwrap();
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
    let mut engine = crate::cam::engine::CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = crate::cam::session::CamSession::new();
    let bb = doc.bounding_box;
    let _ = cam.run_gui_plan_pipeline_ex(&mut engine, &mut scene, Some(&doc), bb, true);
    engine
}

fn count(f: &[CamFeature], kind: FeatureKind) -> usize {
    f.iter().filter(|f| f.kind == kind).count()
}

/// The dish has four round edges and was read as a through bore Ø43.
#[test]
fn a_spherical_dish_with_hollows_is_one_free_form() {
    let f = features(&dish_with_hollows());
    let free: Vec<_> = f.iter().filter(|f| f.kind == FeatureKind::Freeform).map(|f| f.face_ids.len()).collect();
    assert_eq!((count(&f, FeatureKind::Hole), free), (0, vec![4]), "{:?}", f.iter().map(|f| &f.name).collect::<Vec<_>>());
}

/// A dish turned from a spline was a through bore Ø40 (with a bore in its
/// middle: a counterbore Ø40); the bore in the middle stays one.
#[test]
fn a_turned_dish_is_a_free_form_and_its_bore_a_bore() {
    let pts = (0..=10).map(|i| i as f64 * 2.0).map(|x| v(x, 0.0, 14.0 + 6.0 * (x / 20.0).powi(2)));
    let profile = Wire::from_edges(&[
        Edge::spline_from_points(pts, None),
        Edge::segment(v(20.0, 0.0, 20.0), v(20.0, 0.0, 30.0)),
        Edge::segment(v(20.0, 0.0, 30.0), v(0.0, 0.0, 30.0)),
        Edge::segment(v(0.0, 0.0, 30.0), v(0.0, 0.0, 14.0)),
    ]);
    let dish: Shape = Face::from_wire(&profile).revolve(DVec3::ZERO, DVec3::Z, None).into();
    let dished: Shape = block().subtract(&dish).into();
    let f = features(&dished);
    assert_eq!((count(&f, FeatureKind::Hole), count(&f, FeatureKind::Freeform)), (0, 1));
    let bored: Shape = dished.subtract(&Shape::cylinder(v(0.0, 0.0, -1.0), 4.0, DVec3::Z, 30.0)).into();
    let f = features(&bored);
    let bores: Vec<_> = f.iter().filter(|f| f.kind == FeatureKind::Hole).map(|f| (f.dimensions.primary, f.face_ids.len())).collect();
    assert!(bores.len() == 1 && (bores[0].0 - 8.0).abs() < 1e-3 && bores[0].1 == 1, "{bores:?}");
    assert_eq!(count(&f, FeatureKind::Freeform), 1);
}

/// What only borders on such faces stays as it was: a bore with a round end,
/// a round-bottomed slot with round ends, the rounded edges of a pocket.
#[test]
fn round_ends_and_rounded_corners_stay() {
    let bore = Shape::cylinder(v(0.0, 0.0, 10.0), 5.0, DVec3::Z, 20.0);
    let f = features(&Shape::from(block().subtract(&bore)).subtract(&ball(5.0, 0.0, 10.0)).into());
    assert_eq!(count(&f, FeatureKind::Hole), 1);
    let lying = Shape::cylinder(v(-10.0, 0.0, 20.0), 4.0, DVec3::X, 20.0);
    let slot = Shape::from(Shape::from(block().subtract(&lying)).subtract(&ball(4.0, -10.0, 20.0))).subtract(&ball(4.0, 10.0, 20.0));
    let f = features(&slot.into());
    assert_eq!((count(&f, FeatureKind::Hole), count(&f, FeatureKind::Slot)), (0, 1));
    let pocket = Shape::box_from_corners(v(-15.0, -10.0, 10.0), v(15.0, 10.0, 40.0)).fillet(3.0);
    let f = features(&block().subtract(&pocket).into());
    assert_eq!((count(&f, FeatureKind::Hole), count(&f, FeatureKind::Freeform)), (0, 0));
}

/// A dome on the block, bored through or flattened (its face has two round
/// edges then): one free form, no pin and no face without a strategy.
#[test]
fn a_dome_with_a_second_round_edge_is_a_free_form() {
    // Cap of a ball R 40, 12 mm high, on the block.
    let above = Shape::box_from_corners(v(-35.0, -35.0, 20.0), v(35.0, 35.0, 60.0));
    let cap: Shape = ball(40.0, 0.0, -8.0).intersect(&above).into();
    let domed = || -> Shape { block().union(&cap).into() };
    let bore = Shape::cylinder(v(0.0, 0.0, -1.0), 4.0, DVec3::Z, 60.0);
    let flat = Shape::box_from_corners(v(-35.0, -35.0, 30.0), v(35.0, 35.0, 60.0));
    // A turned dome (a spline about Z) with a flat top.
    let pts = (0..=10).map(|i| 4.0 + i as f64 * 1.6).map(|x| v(x, 0.0, 32.0 - 12.0 * ((x - 4.0) / 16.0).powi(2)));
    let profile = Wire::from_edges(&[
        Edge::spline_from_points(pts, None),
        Edge::segment(v(20.0, 0.0, 20.0), v(20.0, 0.0, 10.0)),
        Edge::segment(v(20.0, 0.0, 10.0), v(0.0, 0.0, 10.0)),
        Edge::segment(v(0.0, 0.0, 10.0), v(0.0, 0.0, 32.0)),
        Edge::segment(v(0.0, 0.0, 32.0), v(4.0, 0.0, 32.0)),
    ]);
    let turned: Shape = Face::from_wire(&profile).revolve(DVec3::ZERO, DVec3::Z, None).into();
    let cases: [(&str, Shape, usize); 3] = [
        ("bored", domed().subtract(&bore).into(), 1),
        ("flattened", domed().subtract(&flat).into(), 0),
        ("turned", block().union(&turned).into(), 0),
    ];
    for (name, shape, bores) in cases {
        let f = features(&shape);
        let names: Vec<_> = f.iter().map(|f| &f.name).collect();
        let n = |k| count(&f, k);
        assert_eq!((n(FeatureKind::Freeform), n(FeatureKind::Hole), n(FeatureKind::Boss), n(FeatureKind::Other)), (1, bores, 0, 0), "{name}: {names:?}");
    }
}

/// The flattened dome planned by the auto plan: every path is there.
#[test]
fn a_flattened_dome_gets_its_paths() {
    // Low: the roughing clears level by level.
    let above = Shape::box_from_corners(v(-35.0, -35.0, 20.0), v(35.0, 35.0, 21.5));
    let cap: Shape = ball(40.0, 0.0, -16.0).intersect(&above).into();
    let engine = planned(&block().union(&cap).into());
    assert!(engine.operations.iter().any(|o| o.kind == crate::cam::OperationKind::ThreeDFinishing));
    for o in &engine.operations {
        assert!(o.toolpath_id.is_some(), "{}: {:#?}", o.name, o.strategy_notes);
    }
}

/// The dish planned by the auto plan: nothing is bored (the helix boring Ø43
/// was refused by the part check), and roughing and finishing get their paths.
#[test]
fn the_dish_with_hollows_is_finished_not_bored() {
    let engine = planned(&dish_with_hollows());
    let ops = || engine.operations.iter().map(|o| (o.name.clone(), o.toolpath_id.is_some(), &o.strategy_notes));
    assert!(!engine.operations.iter().any(|o| o.kind == crate::cam::OperationKind::Drilling), "{:#?}", ops().collect::<Vec<_>>());
    // The bottom of the dish has no room for the entry helix: that place stays
    // standing, not the whole roughing (2026-12-27).
    for o in &engine.operations {
        assert!(o.toolpath_id.is_some(), "{}: {:#?}", o.name, o.strategy_notes);
    }
    let rough: Vec<_> = engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::ThreeDRoughing).collect();
    assert!(rough.len() == 2 && rough.iter().all(|o| o.strategy_notes.iter().any(|n| crate::i18n::starts_with_key(n, "rough3d.narrow_left"))));
    assert!(engine.operations.iter().any(|o| o.kind == crate::cam::OperationKind::ThreeDFinishing));
}

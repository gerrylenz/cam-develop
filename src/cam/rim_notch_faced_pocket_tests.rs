//! A slot with rounded rims is an opening, no stepped bores; a cutter wider
//! than a notch of the outline passes it; a pocket below a face that is milled
//! first is judged against the material left there.

use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::engine::CamEngine;
use crate::cam::feature::FeatureKind;
use crate::cam::operations::OperationKind;
use crate::cam::session::CamSession;
use glam::{DVec3, dvec3};
use opencascade::primitives::Shape;

fn planned(shape: &Shape, extra: impl Fn(&mut CamSession, &mut crate::scene::scene::Scene)) -> (CamEngine, CamSession) {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("part.step");
    crate::cad::step_io::write_step(shape, &path).unwrap();
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(&path, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    extra(&mut cam, &mut scene);
    let bb = doc.bounding_box;
    let _ = cam.run_gui_plan_pipeline_ex(&mut engine, &mut scene, Some(&doc), bb, true);
    (engine, cam)
}

fn slot(x0: f64, x1: f64, y: f64, r: f64, z0: f64, z1: f64) -> Shape {
    let bar = Shape::box_from_corners(dvec3(x0, y - r, z0), dvec3(x1, y + r, z1));
    let end = |x: f64| Shape::cylinder(dvec3(x, y, z0), r, DVec3::Z, z1 - z0);
    let s: Shape = bar.union(&end(x0)).into();
    let s: Shape = s.union(&end(x1)).into();
    s.clean()
}

/// Both rims of an 8 mm slot rounded with 0.8 mm: its ends have torus faces
/// between circles of Ø8 and Ø9.6. They were bores Ø8, 0.8 deep.
#[test]
fn a_slot_with_rounded_rims_is_one_opening() {
    let plate = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(80.0, 50.0, 8.0));
    let s: Shape = plate.subtract(&slot(29.0, 51.0, 25.0, 4.0, -1.0, 9.0)).into();
    let rounded = s.clean().fillet(0.8);
    let (engine, _) = planned(&rounded, |_, _| {});
    assert!(engine.features.iter().all(|f| f.kind != FeatureKind::Hole), "{:?}", engine.features.iter().map(|f| &f.name).collect::<Vec<_>>());
    // The roundings themselves get no 3D finishing.
    assert!(engine.features.iter().all(|f| f.kind != FeatureKind::Freeform));
    let open: Vec<_> = engine.features.iter().filter(|f| f.kind == FeatureKind::Pocket).collect();
    assert_eq!(open.len(), 1);
    let d = &open[0].dimensions;
    assert!((d.primary - 30.0).abs() < 0.05 && (d.secondary - 8.0).abs() < 0.05 && (d.depth - 8.0).abs() < 0.05, "{d:?}");
    // The outline is the one of the walls, not of the wider rim.
    let ys = open[0].boundary_polyline.iter().map(|p| p.y);
    let (lo, hi) = ys.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), y| (a.min(y), b.max(y)));
    assert!((lo - 21.0).abs() < 0.01 && (hi - 29.0).abs() < 0.01, "{lo} {hi}");
    let op = engine.operations.iter().find(|o| o.feature_id == open[0].id && o.kind == OperationKind::PocketMilling).unwrap();
    assert!(op.toolpath_id.is_some(), "{:?}", op.strategy_notes);
}

/// A step half way down is no broken rim: only the slot below the step is an
/// opening.
#[test]
fn a_stepped_slot_is_no_plain_opening() {
    let plate = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(80.0, 50.0, 8.0));
    let s: Shape = plate.subtract(&slot(29.0, 51.0, 25.0, 4.0, -1.0, 9.0)).into();
    let s: Shape = s.subtract(&slot(29.0, 51.0, 25.0, 6.0, 5.0, 9.0)).into();
    let (engine, _) = planned(&s.clean(), |_, _| {});
    let open: Vec<f64> = engine
        .features
        .iter()
        .filter(|f| crate::i18n::starts_with_key(&f.name, "recognition.through_opening"))
        .map(|f| f.dimensions.depth)
        .collect();
    assert!(open.iter().all(|d| (d - 5.0).abs() < 0.05), "{open:?}");
}

/// Plate 12 thick with a boss 20 high beside a 16 × 6 opening, and an 8 × 4 notch in
/// its long edge: the opening needs 12 mm of flute after the facing, not 20;
/// the Ø12 contour passes the notch.
fn stepped() -> Shape {
    let plate = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(100.0, 56.0, 12.0));
    let boss = Shape::box_from_corners(dvec3(70.0, 18.0, 0.0), dvec3(90.0, 38.0, 20.0));
    let s: Shape = plate.union(&boss).into();
    let s: Shape = s.subtract(&Shape::box_from_corners(dvec3(46.0, -1.0, -1.0), dvec3(54.0, 4.0, 13.0))).into();
    let x = 20.0;
    let s: Shape = s.subtract(&slot(x - 5.0, x + 5.0, 28.0, 3.0, -1.0, 21.0)).into();
    s.clean()
}

#[test]
fn a_contour_passes_a_notch_narrower_than_the_cutter() {
    let (engine, cam) = planned(&stepped(), |_, _| {});
    let op = engine.operations.iter().find(|o| o.kind == OperationKind::ContourMilling).unwrap();
    let d = cam.tools[&op.tool_id.unwrap()].diameter;
    assert!(d > 8.0, "Ø{d}");
    assert!(op.toolpath_id.is_some(), "{:?}", op.strategy_notes);
    // What stays in the notch is said.
    assert!(op.strategy_notes.iter().any(|n| crate::i18n::starts_with_key(n, "toolpath_gen.contour_notch_left")), "{:?}", op.strategy_notes);
}

#[test]
fn a_pocket_below_a_milled_face_needs_its_own_depth_only() {
    // Cutting edges of 16 mm at most: too short from the stock top.
    let shorten = |cam: &mut CamSession, scene: &mut crate::scene::scene::Scene| {
        for t in cam.tool_library.tools.iter_mut().filter(|t| t.diameter <= 6.0) {
            t.flute_length = t.flute_length.min(16.0);
            t.shoulder_length = 0.0;
        }
        cam.sync_tools_from_library(scene).unwrap();
    };
    let (engine, cam) = planned(&stepped(), shorten);
    let op = engine.operations.iter().find(|o| o.kind == OperationKind::PocketMilling).unwrap();
    let t = &cam.tools[&op.tool_id.unwrap()];
    assert!(t.usable_depth() > 12.0 && t.usable_depth() < 20.0, "{} {}", t.name, t.usable_depth());
    assert!(op.toolpath_id.is_some(), "{:?}", op.strategy_notes);
    assert!(!op.strategy_notes.iter().any(|n| crate::i18n::starts_with_key(n, "planning.flute_too_short")));

    // The facing gone: the whole stock stands above the pocket — refused.
    let mut engine = engine;
    let mut cam = cam;
    let mut scene = crate::scene::scene::Scene::default();
    for o in engine.operations.iter_mut().filter(|o| o.kind == OperationKind::FaceMilling) {
        o.enabled = false;
    }
    let _ = cam.generate_planned_toolpaths(&mut engine, &mut scene);
    let op = engine.operations.iter().find(|o| o.kind == OperationKind::PocketMilling).unwrap();
    assert!(op.toolpath_id.is_none(), "{:?}", op.strategy_notes);
}

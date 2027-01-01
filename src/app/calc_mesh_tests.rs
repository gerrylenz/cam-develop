//! The display quality does not decide what a check finds: the calculation
//! mesh of a body is the same whatever the render meshes are.

use super::fail_closed_tests::testdata;
use crate::app::state::AppState;
use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::collision::Obstacle as _;
use crate::cam::heightfield::RemovalProfile;
use crate::cam::part_gouge::PartGougeChecker;
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::ToolpathId;
use glam::{DVec3, dvec3};
use std::path::Path;

/// Coarse, medium and fine display ([`crate::cad::tessellation`]).
const DISPLAY_MM: [f64; 3] = [1.0, 0.1, 0.01];

fn shown_at(path: &Path, tolerance: f64) -> AppState {
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(path, tolerance, None).unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    s.last_path = Some(path.to_path_buf());
    s.apply_import(doc, scene, None);
    s
}

/// A plate with a bore of 60 mm, and round itself (radius 80).
fn round_plate(dir: &Path) -> std::path::PathBuf {
    use opencascade::primitives::Shape;
    let step = dir.join("round.step");
    let bore = Shape::cylinder(dvec3(0.0, 0.0, -1.0), 30.0, DVec3::Z, 30.0);
    let part: Shape = Shape::cylinder(DVec3::ZERO, 80.0, DVec3::Z, 20.0).subtract(&bore).into();
    crate::cad::step_io::write_step(&part, &step).unwrap();
    step
}

/// Round walls to size and 0.4 mm too deep: the check says the same, and the
/// right thing, at every display quality.
#[test]
fn the_part_check_is_the_same_at_every_display_quality() {
    let dir = tempfile::tempdir().unwrap();
    let step = round_plate(dir.path());
    let mut all = Vec::new();
    for mm in DISPLAY_MM {
        let s = shown_at(&step, mm);
        let w = s.scene.world_matrix(s.scene.model_object_ids()[0]).unwrap();
        let o = w.transform_point3(DVec3::ZERO);
        let win = Aabb { min: o - dvec3(90.0, 90.0, 1.0), max: o + dvec3(90.0, 90.0, 25.0) };
        let c = PartGougeChecker::of_parts(&s.scene, s.document.as_ref(), Some(&win), 2.0).unwrap().unwrap();
        let ring = |r: f64| {
            let at = |i: i32| o + dvec3(r * (i as f64).to_radians().cos(), r * (i as f64).to_radians().sin(), 5.0);
            let path = Toolpath::new(ToolpathId(1), "t", (0..=360).map(|i| ToolpathPoint::xyz(at(i), MotionType::Feed)).collect());
            c.check(&path, 5.0, DVec3::Z, RemovalProfile::FlatEnd, 40.0)
        };
        // (tool radius 5: its centre runs 5 mm beside the wall)
        let found = [ring(85.0), ring(84.6), ring(25.0), ring(25.4)];
        assert!(found[0].is_none() && found[2].is_none(), "to size at {mm}: {found:?}");
        assert!(found[1].is_some() && found[3].is_some(), "too deep at {mm}: {found:?}");
        all.push(found);
    }
    assert!(all.iter().all(|f| *f == all[0]), "{all:#?}");
}

/// The mesh itself: the same bit for bit, closed, turned outward, one range
/// of triangles per face; and the display's meshes do differ.
#[test]
fn the_calculation_mesh_does_not_follow_the_display() {
    for rel in ["bolted_flange.step", "feature_gallery.step", "baluster.step"] {
        let made: Vec<_> = DISPLAY_MM
            .iter()
            .map(|mm| {
                let s = shown_at(&testdata(rel), *mm);
                let b = &s.document.as_ref().unwrap().bodies[0];
                let shown = s.scene.render_meshes[&b.mesh_id.unwrap()].indices.len();
                (b.occt_shape.calc_mesh().unwrap(), shown, b.faces.len())
            })
            .collect();
        assert!(made.iter().all(|m| *m.0 == *made[0].0), "{rel}: {:?}", made.iter().map(|m| &m.0).collect::<Vec<_>>());
        assert!(made[0].1 < made[2].1, "{rel}: the display follows its quality");
        let (m, _, faces) = &made[0];
        assert_eq!(m.faces.len(), *faces, "{rel}");
        assert_eq!(m.faces.iter().map(|f| f.len()).sum::<usize>(), m.triangle_count(), "{rel}");
        let volume: f64 = m.triangles(glam::DMat4::IDENTITY).map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum();
        assert!(volume > 0.0, "{rel}: {volume}");
        let (_, open, _) = crate::cam::part_gouge::open_edges(m);
        assert_eq!(open, 0, "{rel}");
    }
}

/// The distance of the tool tip to the part, as the setup window shows it:
/// the same at every display quality, and the true one.
#[test]
fn the_shown_tip_distance_does_not_follow_the_display() {
    let dir = tempfile::tempdir().unwrap();
    let step = round_plate(dir.path());
    let found = DISPLAY_MM.map(|mm| {
        let mut s = shown_at(&step, mm);
        let id = s.scene.model_object_ids()[0];
        s.scene.set_selection(Some(id));
        let o = s.scene.world_matrix(id).unwrap().transform_point3(DVec3::ZERO);
        // 7 mm beside the round outside, at no corner of a coarse mesh.
        let (sin, cos) = 0.123_f64.sin_cos();
        let tip = o + dvec3(87.0 * cos, 87.0 * sin, 10.0);
        let points = [tip, tip + DVec3::Z].map(|p| ToolpathPoint::xyz(p, MotionType::Feed)).to_vec();
        s.cam.toolpaths.insert(ToolpathId(1), Toolpath::new(ToolpathId(1), "t", points));
        s.cam.active_toolpath = Some(ToolpathId(1));
        s.cam.playback.progress = 0.0;
        s.cam.playback.playing = false;
        s.cam.sync_tool_pose(&mut s.scene);
        s.cam.tip_part_distance.expect("a distance")
    });
    assert!(found.iter().all(|d| *d == found[0]), "{found:?}");
    assert!((found[0] - 7.0).abs() < 0.02, "{found:?}");
}

/// What is measured and recognized on a part, the stock made of it, and how it
/// lies: the same at every display quality.
#[test]
fn features_stock_and_place_do_not_follow_the_display() {
    for rel in ["fig8.step", "bolted_flange.step", "feature_gallery.step", "tasche.step", "Sample Plate.step"] {
        let made: Vec<Vec<String>> = DISPLAY_MM
            .iter()
            .map(|mm| {
                let mut s = shown_at(&testdata(rel), *mm);
                let mut out: Vec<String> = s.cam_engine.features.iter().map(|f| format!("{:?} {} {} {:?} {:?} {:?}", f.kind, f.name, f.stable_key, f.position, f.dimensions, f.bounds)).collect();
                out.push(format!("{:?}", s.body_role_records()));
                out.push(format!("{:?}", crate::app::part_pose::rotate_z_pose(&s, 1).unwrap().pose));
                s.scene.selection = s.scene.model_object_ids();
                s.cam.set_stock_from_selection(&mut s.scene, 1.0).unwrap();
                assert!(s.cam.stock_aabb_fallback_reason.is_none(), "{rel}");
                out.push(format!("{:?}", s.cam.stock.as_ref().unwrap()));
                for id in s.scene.model_object_ids() {
                    s.scene.set_body_role(id, crate::scene::object::BodyRole::Fixture);
                }
                // Where a tool would touch the body were it a fixture.
                let bb = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.scene.model_object_ids()).unwrap();
                let shapes = s.cam.fixture_shapes(&s.scene);
                let touches = |i: usize| {
                    let at = bb.min + bb.size() * dvec3((i % 12) as f64 / 11.0, (i / 12 % 12) as f64 / 11.0, (i / 144) as f64 / 3.0);
                    shapes.iter().any(|f| f.cylinder_contact(at, DVec3::Z, 5.0, 2.0).is_some())
                };
                out.push((0..576).map(|i| if touches(i) { '1' } else { '0' }).collect());
                out
            })
            .collect();
        for (m, mm) in made.iter().zip(DISPLAY_MM) {
            assert_eq!(m.len(), made[1].len(), "{rel} at {mm}");
            let other = m.iter().zip(&made[1]).find(|(a, b)| a != b).map(|(a, b)| (a.chars().take(300).collect::<String>(), b.chars().take(300).collect::<String>()));
            assert_eq!(other, None, "{rel} at {mm}");
        }
    }
}

/// A body the kernel cannot mesh is not left out: the part gets no other place
/// from the others alone, the stock is the box of all, a fixture its box.
#[test]
fn a_body_that_cannot_be_meshed_is_not_left_out() {
    let mut s = shown_at(&testdata("tasche.step"), 0.2);
    let ids = s.scene.model_object_ids();
    s.document.as_mut().unwrap().bodies[0].occt_shape.set_calc_mesh(Err("kernel".into()));
    s.cam.part_compare.set_bodies(s.document.as_ref());
    assert!(crate::app::part_pose::rotate_z_pose(&s, 1).is_err());
    assert!(PartGougeChecker::of_parts(&s.scene, s.document.as_ref(), None, 2.0).is_err());
    let bb = crate::cam::CamSession::union_cad_aabb(&s.scene, &ids).unwrap();
    s.scene.selection = ids.clone();
    s.cam.set_stock_from_selection(&mut s.scene, 0.0).unwrap();
    assert!(s.cam.stock_aabb_fallback_reason.is_some());
    let stock = s.cam.stock.as_ref().unwrap().aabb;
    assert!((stock.min - bb.min).length() < 1e-6 && (stock.max - bb.max).length() < 1e-6, "{stock:?} {bb:?}");
    let far = s.cam.workpiece_vertices_world(&s.scene).iter().fold(DVec3::NEG_INFINITY, |a, p| a.max(*p));
    assert!((far - bb.max).length() < 1e-6);
    s.scene.set_body_role(ids[0], crate::scene::object::BodyRole::Fixture);
    assert!(matches!(s.cam.fixture_shapes(&s.scene).last(), Some(crate::cam::collision::FixtureShape::Box(_))));
}

/// The import runs in a process of its own: the mesh comes over with the body.
#[test]
fn the_calculation_mesh_comes_with_the_document() {
    let s = shown_at(&testdata("tasche.step"), 0.2);
    let shape = &s.document.as_ref().unwrap().bodies[0].occt_shape;
    let over: crate::cad::geometry::OcctShapeHandle = bincode::deserialize(&bincode::serialize(shape).unwrap()).unwrap();
    assert!(over.has_calc_mesh());
    assert_eq!(*over.calc_mesh().unwrap(), *shape.calc_mesh().unwrap());
}

/// A B-Rep the kernel cannot mesh gives no mesh, not an empty one.
#[test]
fn a_body_that_cannot_be_meshed_has_no_calculation_mesh() {
    assert!(crate::cad::calc_mesh::of_text("no shape").is_err());
    assert!(crate::cad::calc_mesh::of_text("").is_err());
    assert!(crate::cad::calc_mesh::of_file(Path::new("/nowhere.brep")).is_err());
}

/// A slot is milled along its length however the part lies on the table: its
/// path once ran along X only, across a slot turned by 90°, and was refused;
/// a slot at an angle was taken for a wide pocket.
#[test]
fn slots_are_milled_along_their_length_however_they_lie() {
    use crate::cam::feature::FeatureKind;
    use crate::cam::operations::OperationKind;
    for deg in [0.0_f64, 90.0, 30.0, -45.0, 180.0] {
        let pose = glam::DMat4::from_rotation_z(deg.to_radians());
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&testdata("feature_gallery.step"), 0.1, Some(pose)).unwrap();
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        s.apply_import(doc, scene, Some(pose));
        let block = crate::app::commands::stock_aabb_from_model(&s).unwrap();
        s.cam.set_stock_from_aabb(&mut s.scene, block, 0.0).unwrap();
        s.after_stock_change(None);
        let slots: Vec<_> = s.cam_engine.features.iter().filter(|f| f.kind == FeatureKind::Slot).cloned().collect();
        let mut sizes: Vec<_> = slots.iter().map(|f| [f.dimensions.primary, f.dimensions.secondary, f.dimensions.depth].map(|v| (v * 100.0).round() / 100.0)).collect();
        sizes.sort_by(|a, b| b[0].total_cmp(&a[0]));
        assert_eq!(sizes, [[53.0, 8.0, 6.0], [40.0, 10.0, 6.0]], "{deg}°");
        s.cam_engine.selected_features = slots.iter().map(|f| f.id).collect();
        s.cam_engine.selected_feature = Some(slots[0].id);
        for cmd in ["strat.slot", "plan.toolpaths"] {
            crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut crate::app::commands::NativeDialogs, false));
        }
        let long = pose.transform_vector3(DVec3::X);
        for f in &slots {
            let o = s.cam_engine.operations.iter().find(|o| o.feature_id == f.id && o.kind == OperationKind::SlotMilling).unwrap_or_else(|| panic!("{deg}°: {}", s.status));
            let tp = o.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).unwrap_or_else(|| panic!("{deg}° {}: {:?}", f.name, o.strategy_notes));
            let r = 0.5 * s.cam.tools[&o.tool_id.unwrap()].diameter;
            // Of all feeds, or of those that go down.
            let extent = |d: DVec3, entry: bool| {
                let feeds = tp.points.windows(2).filter(|w| w[1].motion == MotionType::Feed && (!entry || w[1].position.z < w[0].position.z - 1e-6));
                let t = feeds.flatten().map(|p| p.position.dot(d));
                let (lo, hi) = t.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), v| (a.min(v), b.max(v)));
                hi - lo
            };
            // It goes down along the slot and clears it to its walls.
            assert!(extent(long, true) > 5.0 && extent(DVec3::Z.cross(long), true) < 0.01, "{deg}° {}: entry {} × {}", f.name, extent(long, true), extent(DVec3::Z.cross(long), true));
            let cut = [extent(long, false), extent(DVec3::Z.cross(long), false)];
            let want = [f.dimensions.primary, f.dimensions.secondary].map(|v| v - 2.0 * r);
            assert!((cut[0] - want[0]).abs() < 0.05 && (cut[1] - want[1]).abs() < 0.05, "{deg}° {}: {cut:?} for {want:?}", f.name);
        }
    }
}

/// Pockets, slots, faces and the outer contour keep their sizes when the part
/// is turned on the table, and every pocket gets its path.
#[test]
fn sizes_are_the_parts_own_at_every_angle() {
    use crate::cam::feature::FeatureKind;
    let mut straight: Option<Vec<(String, [f64; 3])>> = None;
    for deg in [0.0_f64, 90.0, 30.0, -45.0, 7.0] {
        let pose = glam::DMat4::from_rotation_z(deg.to_radians());
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&testdata("feature_gallery.step"), 0.1, Some(pose)).unwrap();
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        s.apply_import(doc, scene, Some(pose));
        let block = crate::app::commands::stock_aabb_from_model(&s).unwrap();
        s.cam.set_stock_from_aabb(&mut s.scene, block, 0.0).unwrap();
        s.after_stock_change(None);
        let mut sizes: Vec<(String, [f64; 3])> = s
            .cam_engine
            .features
            .iter()
            .map(|f| (format!("{:?}", f.kind), [f.dimensions.primary, f.dimensions.secondary, f.dimensions.depth]))
            .collect();
        sizes.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.iter().zip(&b.1).map(|(x, y)| ((x * 10.0).round()).total_cmp(&(y * 10.0).round())).find(|o| o.is_ne()).unwrap_or(std::cmp::Ordering::Equal)));
        let want = straight.get_or_insert_with(|| sizes.clone());
        assert_eq!(want.len(), sizes.len(), "{deg}°");
        let off: Vec<_> = want.iter().zip(&sizes).filter(|(a, b)| a.0 != b.0 || a.1.iter().zip(&b.1).any(|(x, y)| (x - y).abs() > 0.05)).collect();
        assert!(off.is_empty(), "{deg}°: {off:#?}");
        let pockets: Vec<_> = s.cam_engine.features.iter().filter(|f| f.kind == FeatureKind::Pocket).cloned().collect();
        for [l, w] in [[50.0, 40.0], [40.0, 30.0], [35.0, 20.0], [25.0, 25.0]] {
            assert!(pockets.iter().any(|f| (f.dimensions.primary - l).abs() < 0.05 && (f.dimensions.secondary - w).abs() < 0.05), "{deg}°: {l} × {w}");
        }
        s.cam_engine.selected_features = pockets.iter().map(|f| f.id).collect();
        s.cam_engine.selected_feature = Some(pockets[0].id);
        for cmd in ["plan.auto", "plan.toolpaths"] {
            crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut crate::app::commands::NativeDialogs, false));
        }
        for f in &pockets {
            assert!(s.cam_engine.operations.iter().any(|o| o.feature_id == f.id && o.toolpath_id.is_some()), "{deg}° {}: {}", f.name, s.status);
        }
    }
}

/// The size of an outline is its own at every angle: a rectangle, a short slot
/// with hardly any straight edge, an L with equal legs, a circle; and the
/// opening right through a part.
#[test]
fn outline_sizes_do_not_depend_on_the_angle() {
    use crate::cam::feature_recognition::wire_poly::{outline_box, slot_box};
    let arc = |cx: f64, r: f64, from: f64, to: f64| (0..=24).map(move |i| {
        let a = (from + (to - from) * i as f64 / 24.0).to_radians();
        DVec3::new(cx + r * a.cos(), r * a.sin(), 0.0)
    });
    let corners = |c: &[(f64, f64)]| c.iter().map(|&(x, y)| DVec3::new(x, y, 0.0)).collect::<Vec<_>>();
    let slot: Vec<DVec3> = arc(1.0, 5.0, -90.0, 90.0).chain(arc(-1.0, 5.0, 90.0, 270.0)).collect();
    let shapes = [
        ("rectangle", corners(&[(0.0, 0.0), (50.0, 0.0), (50.0, 40.0), (0.0, 40.0)]), 50.0, 40.0),
        ("short slot", slot, 12.0, 10.0),
        ("L", corners(&[(0.0, 0.0), (60.0, 0.0), (60.0, 10.0), (10.0, 10.0), (10.0, 60.0), (0.0, 60.0)]), 60.0, 60.0),
        ("circle", arc(0.0, 20.0, 0.0, 360.0).collect(), 40.0, 40.0),
    ];
    for (name, mut poly, length, width) in shapes {
        poly.push(poly[0]);
        for deg in [0.0_f64, 7.0, 30.0, 45.0, 90.0, -60.0] {
            let turn = glam::DMat4::from_rotation_z(deg.to_radians());
            let turned: Vec<DVec3> = poly.iter().map(|p| turn.transform_point3(*p)).collect();
            let (_, l, w) = if name == "short slot" { slot_box(&turned, DVec3::Z) } else { outline_box(&turned, DVec3::Z) }.unwrap();
            // A circle of 24 chords is up to 1 % short between its corners.
            let tol = if name == "circle" { 0.4 } else { 0.02 };
            assert!((l - length).abs() < tol && (w - width).abs() < tol, "{name} {deg}°: {l} × {w}");
        }
    }
    for deg in [0.0_f64, 30.0] {
        let pose = glam::DMat4::from_rotation_z(deg.to_radians());
        let (mut doc, _) = StepImporter::new(OcctKernel::new()).import_posed(&testdata("tasche.step"), 0.1, Some(pose)).unwrap();
        let report = crate::cam::feature_recognition::recognize_features(&mut doc, &mut crate::scene::object_id::IdGenerator::new()).unwrap();
        assert!(report.features.iter().any(|f| (f.dimensions.primary - 96.0).abs() < 0.05 && (f.dimensions.secondary - 46.0).abs() < 0.05), "{deg}°");
    }
}

/// Curved and other left-over faces keep their sizes when the part is turned
/// on the table (they were as large as the box round them).
#[test]
fn curved_faces_keep_their_sizes_at_every_angle() {
    use crate::cam::feature::FeatureKind;
    for part in ["fig8.step", "tasche_2.step", "Milling-test.step", "phase8/ellipse_inner.step"] {
        let mut straight: Option<Vec<[f64; 3]>> = None;
        for deg in [0.0_f64, 30.0, -45.0, 100.0] {
            let pose = glam::DMat4::from_rotation_z(deg.to_radians());
            let (mut doc, _) = StepImporter::new(OcctKernel::new()).import_posed(&testdata(part), 0.1, Some(pose)).unwrap();
            let report = crate::cam::feature_recognition::recognize_features(&mut doc, &mut crate::scene::object_id::IdGenerator::new()).unwrap();
            let sizes: Vec<[f64; 3]> = report
                .features
                .iter()
                .filter(|f| matches!(f.kind, FeatureKind::Freeform | FeatureKind::Other))
                .map(|f| [f.dimensions.primary, f.dimensions.secondary, f.dimensions.depth])
                .collect();
            assert!(!sizes.is_empty(), "{part}");
            let want = straight.get_or_insert_with(|| sizes.clone());
            assert_eq!(want.len(), sizes.len(), "{part} {deg}°");
            for (a, b) in want.iter().zip(&sizes) {
                assert!(a.iter().zip(b).all(|(x, y)| (x - y).abs() < 0.1), "{part} {deg}°: {b:?} for {a:?}");
            }
        }
    }
}

/// A pocket open to one side and without a floor keeps its size when the
/// part is turned and is planned: with the outline from the part's edges, and
/// cut through into the plate under it. A corner cut out is no pocket at any
/// angle.
#[test]
fn open_pockets_keep_their_sizes_at_every_angle() {
    use crate::cam::feature::FeatureKind;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let cut = |a: [f64; 3], b: [f64; 3], name: &str| {
        let solid = |a: [f64; 3], b: [f64; 3]| Shape::box_from_corners(DVec3::from_array(a), DVec3::from_array(b));
        let part: Shape = solid([0.0; 3], [100.0, 60.0, 20.0]).subtract(&solid(a, b)).into();
        let file = dir.path().join(name);
        crate::cad::step_io::write_step(&part, &file).unwrap();
        file
    };
    let parts = [
        (cut([20.0, 15.0, -1.0], [101.0, 45.0, 21.0], "c.step"), Some([80.0, 30.0]), DVec3::new(60.0, 30.0, 0.0)),
        (cut([20.0, 15.0, -1.0], [80.0, 61.0, 21.0], "u.step"), Some([60.0, 45.0]), DVec3::new(50.0, 37.5, 0.0)),
        (cut([30.0, 20.0, -1.0], [101.0, 61.0, 21.0], "l.step"), None, DVec3::ZERO),
    ];
    for (file, want, middle) in &parts {
        for deg in [0.0_f64, 20.0, 30.0, 45.0, -60.0, 90.0] {
            let pose = glam::DMat4::from_rotation_z(deg.to_radians());
            let (mut doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(file, 0.1, Some(pose)).unwrap();
            let report = crate::cam::feature_recognition::recognize_features(&mut doc, &mut crate::scene::object_id::IdGenerator::new()).unwrap();
            let pockets: Vec<_> = report.features.iter().filter(|f| f.kind == FeatureKind::Pocket).collect();
            let Some([l, w]) = want else {
                assert!(pockets.is_empty(), "{file:?} {deg}°: {}", pockets[0].name);
                continue;
            };
            assert_eq!(pockets.len(), 1, "{file:?} {deg}°");
            let (d, at) = (&pockets[0].dimensions, pockets[0].position);
            assert!((d.primary - l).abs() < 0.01 && (d.secondary - w).abs() < 0.01, "{file:?} {deg}°: {} × {}", d.primary, d.secondary);
            let there = pose.transform_point3(*middle);
            assert!((at - there).length() < 0.01, "{file:?} {deg}°: {at:?} for {there:?}");
            if ![0.0, 30.0].contains(&deg) {
                continue;
            }
            let mut s = AppState::new();
            s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
            s.apply_import(doc, scene, Some(pose));
            let block = crate::app::commands::stock_aabb_from_model(&s).unwrap();
            s.cam.set_stock_from_aabb(&mut s.scene, block, 0.0).unwrap();
            s.after_stock_change(None);
            s.cam.set_plate(&mut s.scene, Some(Default::default())).unwrap();
            s.seat_on_table();
            for cmd in ["plan.auto", "plan.toolpaths"] {
                crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut crate::app::commands::NativeDialogs, false));
            }
            let place = |kind| s.cam_engine.operation_order.iter().position(|id| s.cam_engine.operation(*id).is_some_and(|o| o.kind == kind));
            let op = s.cam_engine.operations.iter().find(|o| o.kind == crate::cam::OperationKind::PocketMilling).unwrap();
            assert!(op.toolpath_id.is_some(), "{file:?} {deg}°: {:?}", op.strategy_notes.last());
            assert!(place(crate::cam::OperationKind::PocketMilling) < place(crate::cam::OperationKind::ContourMilling), "{file:?} {deg}°");
        }
    }
}

/// The slanted face of the gallery gets its steps and its 3D finishing at
/// every angle: the helix was squeezed too steep at a keep-out, and a row
/// that only grazed a corner of the face plunged there.
#[test]
fn slanted_face_is_finished_at_every_angle() {
    use crate::cam::OperationKind as K;
    for deg in [7.0_f64, 30.0] {
        let pose = glam::DMat4::from_rotation_z(deg.to_radians());
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&testdata("feature_gallery.step"), 0.1, Some(pose)).unwrap();
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        s.apply_import(doc, scene, Some(pose));
        let block = crate::app::commands::stock_aabb_from_model(&s).unwrap();
        s.cam.set_stock_from_aabb(&mut s.scene, block, 0.0).unwrap();
        s.after_stock_change(None);
        for cmd in ["plan.auto", "plan.toolpaths"] {
            crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut crate::app::commands::NativeDialogs, false));
        }
        for kind in [K::StepMilling, K::ThreeDFinishing] {
            let op = s.cam_engine.operations.iter().find(|o| o.kind == kind).unwrap();
            assert!(op.toolpath_id.is_some(), "{deg}° {kind:?}: {:?}", op.strategy_notes.last());
        }
    }
}

/// `nist_stc_10` laid on its side: what is open only downwards or covered is
/// no pocket and no step but reported; the flat counterbores are one stepped
/// bore each, their R0.2 floors no free form.
#[test]
fn a_housing_on_its_side_gets_only_what_the_tool_reaches() {
    use crate::cam::OperationKind as K;
    let pose = glam::DMat4::from_rotation_x(90.0_f64.to_radians());
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&testdata("nist/nist_stc_10_asme1_ap242-e2.stp"), 0.1, Some(pose)).unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    s.apply_import(doc, scene, Some(pose));
    let block = crate::app::commands::stock_aabb_from_model(&s).unwrap();
    s.cam.set_stock_from_aabb(&mut s.scene, block, 0.0).unwrap();
    s.after_stock_change(None);
    let run = |cmd: &str, s: &mut AppState| crate::app::commands::run(cmd, s, &mut crate::app::commands::CommandCtx::new(&mut crate::app::commands::NativeDialogs, false));
    run("plan.auto", &mut s);
    let of = |s: &AppState, name: &str| -> Vec<_> {
        let ids: Vec<_> = s.cam_engine.features.iter().filter(|f| f.name.ends_with(name)).map(|f| f.id).collect();
        s.cam_engine.operations.iter().filter(|o| ids.contains(&o.feature_id)).map(|o| (o.id, o.kind)).collect()
    };
    for face in [" F95", " F215", " F218"] {
        assert!(of(&s, face).is_empty(), "{face}: {:?}", of(&s, face));
        assert!(s.cam_engine.machine_findings.iter().any(|f| f.feature_name.ends_with(face)), "{face} is not reported");
    }
    let count = |k: K| s.cam_engine.operations.iter().filter(|o| o.kind == k).count();
    assert_eq!((count(K::ThreeDFinishing), count(K::ThreeDRoughing)), (0, 0));
    let sunk = s.cam_engine.operations.iter().filter(|o| o.kind == K::PocketMilling && o.name.contains("Ø10.0×2.0")).count();
    assert_eq!(sunk, 4, "counterbores");

    // The paths: a face judged on cells wider than its cutter, one with a
    // wall beside it, and the corners around a large island, too short across
    // for a ramp.
    let wanted: Vec<_> = [" F5", " F9", " F51"].iter().flat_map(|f| of(&s, f)).map(|(id, _)| id).collect();
    // (One of them with Ecken nacharbeiten of the auto plan, 2027-01-01.)
    assert_eq!(wanted.len(), 4);
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = wanted.contains(&o.id);
    }
    run("plan.toolpaths", &mut s);
    for o in s.cam_engine.operations.iter().filter(|o| o.enabled) {
        assert!(o.toolpath_id.is_some(), "{}: {:?}", o.name, o.strategy_notes.last());
    }
}

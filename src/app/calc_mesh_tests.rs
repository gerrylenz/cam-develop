//! The display quality does not decide what a check finds: the calculation
//! mesh of a body is the same whatever the render meshes are.

use super::fail_closed_tests::testdata;
use crate::app::state::AppState;
use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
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

/// A B-Rep the kernel cannot mesh gives no mesh, not an empty one.
#[test]
fn a_body_that_cannot_be_meshed_has_no_calculation_mesh() {
    assert!(crate::cad::calc_mesh::of_text("no shape").is_err());
    assert!(crate::cad::calc_mesh::of_text("").is_err());
    assert!(crate::cad::calc_mesh::of_file(Path::new("/nowhere.brep")).is_err());
}

//! Generate the Fasen (Fall B) test parts:
//! - `testdata/chamfer_plate.step`: a plate whose top outer edges carry a
//!   1 mm × 45° chamfer and a pocket whose rim carries a 0.5 mm × 45° chamfer;
//! - `testdata/chamfer_front.step`: a plate 60×40×10 with a 1 mm × 45°
//!   chamfer on its front top edge only (a wire chamfered in part).
//! Run: cargo run --release --bin gen_chamfer_plate_step

use glam::dvec3;
use opencascade::primitives::Shape;
use std::path::PathBuf;

const PLATE: (f64, f64, f64) = (80.0, 50.0, 10.0);
const POCKET: (f64, f64, f64) = (30.0, 20.0, 5.0);
const OUTER_CHAMFER: f64 = 1.0;
const RIM_CHAMFER: f64 = 0.5;

fn main() {
    let out = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/chamfer_plate.step");
    let plate = Shape::box_with_dimensions(PLATE.0, PLATE.1, PLATE.2);
    let top = PLATE.2;
    let on_top = |e: &opencascade::primitives::Edge| {
        (e.start_point().z - top).abs() < 1e-6 && (e.end_point().z - top).abs() < 1e-6
    };
    let plate = plate.chamfer_edges(OUTER_CHAMFER, plate.edges().filter(|e| on_top(e)).collect::<Vec<_>>());
    let (px, py) = ((PLATE.0 - POCKET.0) * 0.5, (PLATE.1 - POCKET.1) * 0.5);
    let pocket = Shape::box_from_corners(dvec3(px, py, top - POCKET.2), dvec3(px + POCKET.0, py + POCKET.1, top + 1.0));
    let cut: Shape = plate.subtract(&pocket).into();
    let inside = |e: &opencascade::primitives::Edge| {
        on_top(e)
            && [e.start_point(), e.end_point()]
                .iter()
                .all(|p| p.x > px - 1e-6 && p.x < px + POCKET.0 + 1e-6 && p.y > py - 1e-6 && p.y < py + POCKET.1 + 1e-6)
    };
    let solid = cut.chamfer_edges(RIM_CHAMFER, cut.edges().filter(|e| inside(e)).collect::<Vec<_>>());
    solid.write_step(&out).unwrap_or_else(|e| panic!("write STEP {}: {e}", out.display()));
    println!("Wrote {} (plate 80×50×10, top edges 1×45°, pocket 30×20×5 rim 0.5×45°)", out.display());

    let out = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/chamfer_front.step");
    let plate = Shape::box_with_dimensions(60.0, 40.0, 10.0);
    let front = |e: &opencascade::primitives::Edge| {
        [e.start_point(), e.end_point()].iter().all(|p| (p.z - 10.0).abs() < 1e-6 && p.y.abs() < 1e-6)
    };
    let solid = plate.chamfer_edges(OUTER_CHAMFER, plate.edges().filter(|e| front(e)).collect::<Vec<_>>());
    solid.write_step(&out).unwrap_or_else(|e| panic!("write STEP {}: {e}", out.display()));
    println!("Wrote {} (plate 60×40×10, front top edge 1×45°)", out.display());
}

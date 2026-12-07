//! Generate `testdata/phase7_1/lobe_chamfer.step`: a plate 20 mm thick whose
//! outline is a half circle R30 round (0,0) joined to a 60 × 80 rectangle, with
//! through bores Ø20 at (0,0) (coaxial with the outline arc) and Ø16 at (0,50).
//! All top edges carry a 1 mm × 45° chamfer: the bore rims become full cones
//! (countersinks Ø22/Ø20 and Ø18/Ø16), the outline arc becomes a half cone —
//! a contour chamfer that must not be read as a countersink (fig8 case).
//! Run: cargo run --release --bin gen_lobe_chamfer_step

use glam::{DVec3, dvec3};
use opencascade::primitives::Shape;
use std::path::PathBuf;

const H: f64 = 20.0;
const CHAMFER: f64 = 1.0;

fn main() {
    let out = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase7_1/lobe_chamfer.step");
    let lobe = Shape::cylinder(dvec3(0.0, 0.0, 0.0), 30.0, DVec3::Z, H);
    let body = Shape::box_from_corners(dvec3(-30.0, 0.0, 0.0), dvec3(30.0, 80.0, H));
    let mut solid = lobe.union(&body).shape;
    for (x, y, r) in [(0.0, 0.0, 10.0), (0.0, 50.0, 8.0)] {
        let bore = Shape::cylinder(dvec3(x, y, -1.0), r, DVec3::Z, H + 2.0);
        solid = solid.subtract(&bore).shape;
    }
    let on_top = |e: &opencascade::primitives::Edge| {
        (e.start_point().z - H).abs() < 1e-6 && (e.end_point().z - H).abs() < 1e-6
    };
    let solid = solid.chamfer_edges(CHAMFER, solid.edges().filter(|e| on_top(e)).collect::<Vec<_>>());
    solid.write_step(&out).unwrap_or_else(|e| panic!("write STEP {}: {e}", out.display()));
    println!("Wrote {} (lobe plate, bores Ø20/Ø16, top edges 1×45°)", out.display());
}

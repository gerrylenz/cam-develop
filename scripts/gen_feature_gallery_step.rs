//! Generate `testdata/feature_gallery.step` — the feature recognition test
//! plate (all Prompt-8 feature types, see `testdata/feature_gallery.txt`).
//! Run: cargo run --release --bin gen_feature_gallery_step
//!
//! Feature 12 is a true inclined face (a wedge cut, part below it), without
//! undercut or slit through the bottom.

use glam::{dvec3, DVec3};
use opencascade::primitives::{Face, Shape, Wire};
use std::path::PathBuf;

const W: f64 = 220.0;
const D: f64 = 140.0;
const H: f64 = 25.0;

fn bx(x: f64, y: f64, z: f64, dx: f64, dy: f64, dz: f64) -> Shape {
    Shape::box_from_corners(dvec3(x, y, z), dvec3(x + dx, y + dy, z + dz))
}

fn cyl(x: f64, y: f64, z: f64, r: f64, h: f64) -> Shape {
    Shape::cylinder(dvec3(x, y, z), r, DVec3::Z, h)
}

/// Stadium slot along +X centred on (x, y), from z up by `depth`.
fn slot_tool(x: f64, y: f64, z: f64, length: f64, width: f64, depth: f64) -> Shape {
    let r = width / 2.0;
    let core = bx(x - length / 2.0, y - r, z, length, width, depth);
    let c1 = cyl(x - length / 2.0, y, z, r, depth);
    let c2 = cyl(x + length / 2.0, y, z, r, depth);
    core.union(&c1).shape.union(&c2).shape
}

/// D-slot: flat at −X, half round at +X; centre at the rectangle middle.
fn d_slot_tool(x: f64, y: f64, z: f64, length: f64, width: f64, depth: f64) -> Shape {
    let r = width / 2.0;
    let core = bx(x - length / 2.0, y - r, z, length - r, width, depth);
    let end = cyl(x + length / 2.0 - r, y, z, r, depth);
    core.union(&end).shape
}

fn main() {
    let out = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let mut solid = bx(0.0, 0.0, 0.0, W, D, H);
    let mut cut = |tool: Shape| {
        solid = solid.subtract(&tool).shape;
    };
    // 1 rectangular pocket 40×30×8.
    cut(bx(15.0, 90.0, H - 8.0, 40.0, 30.0, 8.0));
    // 2 circular pocket Ø32×6 @ (90, 105).
    cut(cyl(90.0, 105.0, H - 6.0, 16.0, 6.0));
    // 3 pocket 50×40×10 with island Ø16.
    let pocket = bx(130.0, 85.0, H - 10.0, 50.0, 40.0, 10.0);
    let island = cyl(155.0, 105.0, H - 10.0, 8.0, 10.0);
    cut(pocket.subtract(&island).shape);
    // 4 through hole Ø10 @ (30, 50).
    cut(cyl(30.0, 50.0, 0.0, 5.0, H));
    // 5 blind hole Ø8×12 @ (55, 50).
    cut(cyl(55.0, 50.0, H - 12.0, 4.0, 12.0));
    // 6 counterbore: Ø6 through + Ø12×4 @ (80, 50).
    cut(cyl(80.0, 50.0, 0.0, 3.0, H));
    cut(cyl(80.0, 50.0, H - 4.0, 6.0, 4.0));
    // 7 countersink-like: Ø6 through + Ø14×3 @ (105, 50).
    cut(cyl(105.0, 50.0, 0.0, 3.0, H));
    cut(cyl(105.0, 50.0, H - 3.0, 7.0, 3.0));
    // 8 straight slot L 45, B 8, T 6.
    cut(slot_tool(50.0, 22.0, H - 6.0, 45.0, 8.0, 6.0));
    // 9 D-slot L 40, B 10, T 6.
    cut(d_slot_tool(125.0, 22.0, H - 6.0, 40.0, 10.0, 6.0));
    // 10 open pocket on the −Y edge 35×20×8.
    cut(bx(170.0, -1.0, H - 8.0, 35.0, 21.0, 8.0));
    // 11 shallow pocket 25×25×3.
    cut(bx(180.0, 95.0, H - 3.0, 25.0, 25.0, 3.0));
    // 12 inclined face at the (+X, +Y) corner: 28° to the top, from the top
    // at x 200 down to the +X side, y 122 … 140 (clear of pockets 3 and 11).
    let t = 28f64.to_radians().tan();
    let (x0, x1, y0) = (200.0, W + 1.0, 122.0);
    let profile = Wire::from_ordered_points([
        dvec3(x0, y0, H),
        dvec3(x1, y0, H - (x1 - x0) * t),
        dvec3(x1, y0, H + 1.0),
        dvec3(x0, y0, H + 1.0),
    ])
    .expect("wedge profile");
    let wedge: Shape = Face::from_wire(&profile).extrude(dvec3(0.0, D - y0 + 1.0, 0.0)).into();
    cut(wedge);
    let solid = solid.clean();
    solid.write_step(&out).unwrap_or_else(|e| panic!("write STEP {}: {e}", out.display()));
    println!("Wrote {}", out.display());
}

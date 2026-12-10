//! Generate `testdata/wrap_cylinder.step` — a shaft Ø50 × 100 along X with
//! features on its mantle that only 4-axis wrapping cuts in one go: a ring
//! groove all round, a pocket over 120° and a narrow stroke over 200° (floors
//! concentric cylinders, walls radial planes or planes square to the axis).
//! Run: cargo run --release --bin gen_wrap_cylinder_step

use glam::{DVec3, dvec3};
use opencascade::primitives::Shape;
use std::f64::consts::PI;
use std::path::PathBuf;

const R: f64 = 25.0;
const LEN: f64 = 100.0;
const BIG: f64 = 200.0;

/// Shell between the radii `r_in` and `R` from `x0` to `x1` (along X).
fn annulus(x0: f64, x1: f64, r_in: f64) -> Shape {
    let outer = Shape::cylinder(dvec3(x0, 0.0, 0.0), R + 1.0, DVec3::X, x1 - x0);
    let inner = Shape::cylinder(dvec3(x0 - 1.0, 0.0, 0.0), r_in, DVec3::X, x1 - x0 + 2.0);
    outer.subtract(&inner).shape
}

/// Half-space of the directions within ±90° of the direction at `phi` (about
/// +X, from +Y towards +Z), as a large box.
fn half(phi: f64) -> Shape {
    Shape::box_from_corners(dvec3(-BIG, 0.0, -BIG), dvec3(BIG, BIG, BIG)).rotated(DVec3::X, phi)
}

/// Sector of the directions from `a0` to `a1` (≤ 180°, about +X from +Y).
fn sector(a0: f64, a1: f64) -> Shape {
    // half(phi) holds [phi − 90°, phi + 90°] measured from +Y.
    half(a1 - PI / 2.0).intersect(&half(a0 + PI / 2.0)).shape
}

fn main() {
    let out = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/wrap_cylinder.step");
    let mut shaft = Shape::cylinder(dvec3(-LEN / 2.0, 0.0, 0.0), R, DVec3::X, LEN);
    // Ring groove: x −35 … −30, 2 mm deep, all round.
    shaft = shaft.subtract(&annulus(-35.0, -30.0, R - 2.0)).shape;
    // Pocket: x −10 … 10, 1.5 mm deep, 30° … 150° (centred on +Z).
    let pocket = annulus(-10.0, 10.0, R - 1.5).intersect(&sector(30f64.to_radians(), 150f64.to_radians())).shape;
    shaft = shaft.subtract(&pocket).shape;
    // Stroke: x 25 … 28 (3 mm wide), 1 mm deep, over 200° from −10°: two sectors.
    let s1 = annulus(25.0, 28.0, R - 1.0).intersect(&sector(-10f64.to_radians(), 170f64.to_radians())).shape;
    let s2 = annulus(25.0, 28.0, R - 1.0).intersect(&sector(170f64.to_radians(), 190f64.to_radians())).shape;
    shaft = shaft.subtract(&s1).shape.subtract(&s2).shape;
    shaft
        .write_step(&out)
        .unwrap_or_else(|e| panic!("write STEP {}: {e}", out.display()));
    println!("Wrote {}  (shaft Ø{:.0}×{:.0} along X: ring groove, pocket 120°, stroke 200°)", out.display(), 2.0 * R, LEN);
}

//! Generate Phase 7.1 STEP fixtures with real conical countersinks.
//! Run: cargo run --release --bin gen_phase7_1_step
//!
//! Tolerances used by validation tests (documented):
//! - semi-angle: ±0.5°
//! - opening / bore diameter: ±0.15 mm
//! - cone depth: ±0.15 mm

use glam::dvec3;
use opencascade::primitives::Shape;
use std::f64::consts::PI;
use std::path::PathBuf;

const PLATE_X: f64 = 80.0;
const PLATE_Y: f64 = 60.0;
const PLATE_Z: f64 = 20.0;

fn out_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase7_1")
}

/// Countersink cavity: frustum + through bore, subtracted from plate.
/// `included_deg` is the full cone angle (90° or 120°).
fn plate_with_countersink(
    cx: f64,
    cy: f64,
    r_open: f64,
    r_bore: f64,
    cone_h: f64,
    included_deg: f64,
) -> Shape {
    let _ = included_deg; // geometry defined by radii + height → tan(α)=(r_open-r_bore)/cone_h
    let plate = Shape::box_with_dimensions(PLATE_X, PLATE_Y, PLATE_Z);
    // Cone: small radius at bottom of frustum (deeper), large at top (plate surface).
    let cone = Shape::cone()
        .at(dvec3(cx, cy, PLATE_Z - cone_h))
        .bottom_radius(r_bore)
        .top_radius(r_open)
        .height(cone_h)
        .build();
    let bore = Shape::cylinder(
        dvec3(cx, cy, -1.0),
        r_bore,
        dvec3(0.0, 0.0, 1.0),
        PLATE_Z + 2.0,
    );
    let cut = plate.subtract(&cone).shape.subtract(&bore);
    cut.shape
}

fn plate_cone_only_countersink(cx: f64, cy: f64, r_open: f64, r_bottom: f64, cone_h: f64) -> Shape {
    let plate = Shape::box_with_dimensions(PLATE_X, PLATE_Y, PLATE_Z);
    let cone = Shape::cone()
        .at(dvec3(cx, cy, PLATE_Z - cone_h))
        .bottom_radius(r_bottom.max(0.05))
        .top_radius(r_open)
        .height(cone_h)
        .build();
    plate.subtract(&cone).shape
}

fn outer_cone_on_plate() -> Shape {
    let plate = Shape::box_with_dimensions(PLATE_X, PLATE_Y, PLATE_Z);
    let cone = Shape::cone()
        .at(dvec3(PLATE_X * 0.5, PLATE_Y * 0.5, PLATE_Z))
        .bottom_radius(12.0)
        .top_radius(4.0)
        .height(15.0)
        .build();
    plate.union(&cone).shape
}

fn write(name: &str, shape: &Shape) {
    let dir = out_dir();
    std::fs::create_dir_all(&dir).expect("mkdir");
    let path = dir.join(name);
    shape
        .write_step(&path)
        .unwrap_or_else(|e| panic!("write {}: {e}", path.display()));
    println!("Wrote {}", path.display());
}

fn main() {
    // 1) 90° included → semi 45°, (r_open-r_bore)/h = tan(45°)=1
    //    r_open=7, r_bore=3, h=4
    write(
        "countersink_90.step",
        &plate_with_countersink(40.0, 30.0, 7.0, 3.0, 4.0, 90.0),
    );
    // 2) 120° included → semi 60°, tan(60°)=√3
    //    r_open=7, r_bore=3 → Δr=4 → h = 4/√3 ≈ 2.309
    let h120 = 4.0 / (PI / 3.0).tan();
    write(
        "countersink_120.step",
        &plate_with_countersink(40.0, 30.0, 7.0, 3.0, h120, 120.0),
    );
    // 3) Cone cavity without cylindrical continuation
    write(
        "countersink_cone_only.step",
        &plate_cone_only_countersink(40.0, 30.0, 8.0, 1.0, 5.0),
    );
    // 4) Outer cone (negative — not a countersink hole)
    write("outer_cone.step", &outer_cone_on_plate());
    // 5) Same as 90° (orientation checked after import on face normals)
    write(
        "countersink_90_orient.step",
        &plate_with_countersink(40.0, 30.0, 7.0, 3.0, 4.0, 90.0),
    );
    // 6) Known open / depth / bore
    write(
        "countersink_known.step",
        &plate_with_countersink(40.0, 30.0, 7.0, 3.0, 4.0, 90.0),
    );
    println!("Phase 7.1 STEP fixtures ready under testdata/phase7_1/");
    println!("Tolerances: angle ±0.5°, diameters ±0.15 mm, depth ±0.15 mm");
}

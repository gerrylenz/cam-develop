//! Generate `testdata/island_facing.step` — plate + boss for Prompt-9 island facing.
//! Run: cargo run --release --bin gen_island_facing_step

use glam::dvec3;
use opencascade::primitives::Shape;
use std::path::PathBuf;

/// Plate XY × thickness [mm].
const PLATE_X: f64 = 100.0;
const PLATE_Y: f64 = 80.0;
const PLATE_Z: f64 = 15.0;
/// Boss on +Z face (protrudes above Planfläche).
const BOSS_D: f64 = 30.0;
const BOSS_H: f64 = 12.0;

fn main() {
    let out = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/island_facing.step");
    let plate = Shape::box_with_dimensions(PLATE_X, PLATE_Y, PLATE_Z);
    let boss = Shape::cylinder(
        dvec3(PLATE_X * 0.5, PLATE_Y * 0.5, PLATE_Z),
        BOSS_D * 0.5,
        dvec3(0.0, 0.0, 1.0),
        BOSS_H,
    );
    let solid = plate.union(&boss);
    solid
        .shape
        .write_step(&out)
        .unwrap_or_else(|e| panic!("write STEP {}: {e}", out.display()));
    println!(
        "Wrote {}  (plate {:.0}×{:.0}×{:.0}, boss Ø{:.0}×{:.0} on +Z)",
        out.display(),
        PLATE_X,
        PLATE_Y,
        PLATE_Z,
        BOSS_D,
        BOSS_H
    );
    println!(
        "Test: STEP öffnen → Erkennen → Auto-Plan → Bahnen. Planfläche oben um Zapfen; Retract ≥ {BOSS_H} + Clearance."
    );
}

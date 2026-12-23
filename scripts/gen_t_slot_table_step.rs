//! Generate `appdata/fixtures/tisch.step` (600×900×20 T-slot table, dark green, name „Tisch“).
//! Run: cargo run --release --bin gen_t_slot_table_step

use glam::dvec3;
use opencascade::primitives::Shape;
use std::fs;
use std::path::PathBuf;

const X: f64 = 600.0;
const Y: f64 = 900.0;
const Z: f64 = 20.0;
/// Center-to-center pitch of the T-slots (mm).
const PITCH: f64 = 20.0;
/// DIN 650 / T-Nut 10: opening width `a`.
const OPENING: f64 = 10.0;
/// DIN 650 / T-Nut 10: undercut width `e`.
const T_WIDTH: f64 = 16.0;
/// Narrow neck depth from the top (`h −` undercut), total slot depth ≈ 8 mm.
const NECK: f64 = 3.0;
/// T undercut height (remainder of DIN depth `h` ≈ 8 mm).
const T_DEPTH: f64 = 5.0;

/// Dark green RGB (0–1) for STEP presentation + app material.
const GREEN: (f64, f64, f64) = (0.08, 0.32, 0.14);

fn main() {
    let assets = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("appdata/fixtures");
    fs::create_dir_all(&assets).expect("appdata/fixtures/");
    let out = assets.join("tisch.step");

    let table = build_t_slot_table();
    table
        .write_step(&out)
        .unwrap_or_else(|e| panic!("write STEP {}: {e}", out.display()));

    annotate_step(&out).unwrap_or_else(|e| panic!("annotate STEP: {e}"));
    let n = slot_count();
    println!(
        "Wrote {}  ({n}× T-Nut 10, pitch {PITCH} mm, through slots along {Y} mm)",
        out.display()
    );
}

/// Centers from half-pitch to width−half-pitch so slots span the full width.
fn slot_count() -> i32 {
    ((X / PITCH).floor() as i32).max(1)
}

fn build_t_slot_table() -> Shape {
    let mut solid = Shape::box_with_dimensions(X, Y, Z);
    // Overshoot Y so slots break through both ends (open front/back).
    let y0 = -1.0;
    let y1 = Y + 1.0;
    let z_floor = Z - NECK - T_DEPTH;
    let z_neck = Z - NECK;

    let n = slot_count();
    let span = (n - 1) as f64 * PITCH;
    let start = (X - span) * 0.5;

    for i in 0..n {
        let cx = start + i as f64 * PITCH;
        let neck = Shape::box_from_corners(
            dvec3(cx - OPENING * 0.5, y0, z_neck),
            dvec3(cx + OPENING * 0.5, y1, Z + 1.0),
        );
        solid = solid.subtract(&neck).into();
        let under = Shape::box_from_corners(
            dvec3(cx - T_WIDTH * 0.5, y0, z_floor),
            dvec3(cx + T_WIDTH * 0.5, y1, z_neck + 0.01),
        );
        solid = solid.subtract(&under).into();
    }
    solid
}

/// Rename product to „Tisch“ and attach AP214 dark-green surface colour.
fn annotate_step(path: &PathBuf) -> Result<(), String> {
    let mut text = fs::read_to_string(path).map_err(|e| e.to_string())?;

    text = text.replace(
        "FILE_NAME('Open CASCADE Shape Model'",
        "FILE_NAME('tisch.step'",
    );
    text = text.replace(
        "PRODUCT('Open CASCADE STEP translator 7.8 1',\n  'Open CASCADE STEP translator 7.8 1'",
        "PRODUCT('Tisch',\n  'Tisch'",
    );

    // Highest entity id from OCCT write (… #5378 = … before ENDSEC).
    let max_id = text
        .lines()
        .filter_map(|l| {
            let l = l.trim_start();
            if let Some(rest) = l.strip_prefix('#') {
                rest.split_once('=')
                    .and_then(|(n, _)| n.trim().parse::<u64>().ok())
            } else {
                None
            }
        })
        .max()
        .unwrap_or(0);
    let mut id = max_id;

    let (r, g, b) = GREEN;
    id += 1;
    let colour = id;
    id += 1;
    let fill_col = id;
    id += 1;
    let fill = id;
    id += 1;
    let surf_fill = id;
    id += 1;
    let side = id;
    id += 1;
    let usage = id;
    id += 1;
    let assign = id;
    id += 1;
    let styled = id;

    let colour_block = format!(
        "\n\
#{colour} = COLOUR_RGB('Dunkelgruen',{r},{g},{b});\n\
#{fill_col} = FILL_AREA_STYLE_COLOUR('',#{colour});\n\
#{fill} = FILL_AREA_STYLE('',(#{fill_col}));\n\
#{surf_fill} = SURFACE_STYLE_FILL_AREA(#{fill});\n\
#{side} = SURFACE_SIDE_STYLE('',(#{surf_fill}));\n\
#{usage} = SURFACE_STYLE_USAGE(.BOTH.,#{side});\n\
#{assign} = PRESENTATION_STYLE_ASSIGNMENT((#{usage}));\n\
#{styled} = STYLED_ITEM('Tisch',(#{assign}),#15);\n"
    );

    if let Some(pos) = text.rfind("ENDSEC;") {
        text.insert_str(pos, &colour_block);
    } else {
        return Err("ENDSEC not found".into());
    }

    fs::write(path, text).map_err(|e| e.to_string())
}

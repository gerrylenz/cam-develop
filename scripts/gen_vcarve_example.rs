//! Generate the V-carving test of the word "example": the template
//! `testdata/vorlagen/example.svg` (text as paths, curves kept, DejaVu Sans
//! Bold, em 24 mm: about 115 × 24 mm) and the plate
//! `testdata/platte_vcarve.step` (140 × 60 × 10, top at z = 10) to lay it on.
//! The bold strokes are wider than a V-bit reaches at modest depths, so the
//! carve has both: V flanks along the centre lines and flat floors.
//!
//! Run: cargo run --release --bin gen_vcarve_example [-- font.ttf]

use glam::dvec3;
use opencascade::primitives::Shape;
use std::path::PathBuf;

#[path = "text_outline.rs"]
#[allow(dead_code)]
mod text_outline;
use text_outline::SvgPath;

const TEXT: &str = "example";
const EM_MM: f64 = 24.0;
/// Free edge round the text in the SVG [mm].
const MARGIN: f64 = 2.0;

fn main() {
    let font_path = std::env::args().nth(1).unwrap_or_else(|| text_outline::DEFAULT_FONT.into());
    let data = std::fs::read(&font_path).unwrap_or_else(|e| panic!("read font {font_path}: {e}"));
    let face = ttf_parser::Face::parse(&data, 0).expect("parse font");
    let scale = EM_MM / face.units_per_em() as f64;
    let asc = face.ascender() as f64 * scale;
    let desc = -face.descender() as f64 * scale;

    let base = MARGIN + asc;
    let mut paths = Vec::new();
    let mut pen = MARGIN;
    for ch in TEXT.chars() {
        let id = face.glyph_index(ch).unwrap_or_else(|| panic!("no glyph for {ch:?}"));
        let mut sp = SvgPath { d: String::new(), scale, dx: pen, base };
        face.outline_glyph(id, &mut sp);
        paths.push(format!("    <path d=\"{}\"/>", sp.d.trim_end()));
        pen += face.glyph_hor_advance(id).unwrap_or(0) as f64 * scale;
    }
    let (w, h) = (pen + MARGIN, asc + desc + 2.0 * MARGIN);
    let svg = format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{w:.3}mm\" height=\"{h:.3}mm\" viewBox=\"0 0 {w:.3} {h:.3}\">\n  \
         <!-- The word \"{TEXT}\" as paths (DejaVu Sans Bold, em {EM_MM} mm), for V-carving. -->\n  \
         <g fill=\"black\" fill-rule=\"nonzero\">\n{}\n  </g>\n</svg>\n",
        paths.join("\n")
    );
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let svg_out = root.join("testdata/vorlagen/example.svg");
    std::fs::write(&svg_out, svg).unwrap_or_else(|e| panic!("write {}: {e}", svg_out.display()));
    println!("Wrote {}  ({w:.1} × {h:.1} mm)", svg_out.display());

    let plate = Shape::box_from_corners(dvec3(-70.0, -30.0, 0.0), dvec3(70.0, 30.0, 10.0));
    let step_out = root.join("testdata/platte_vcarve.step");
    plate.write_step(&step_out).unwrap_or_else(|e| panic!("write STEP {}: {e}", step_out.display()));
    println!("Wrote {}  (plate 140 × 60 × 10, top z = 10)", step_out.display());
}

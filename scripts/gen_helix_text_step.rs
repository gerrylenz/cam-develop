//! Generate `testdata/rundstab_example_helix.step` — a round bar Ø40 × 120
//! along X with the word "example" engraved 1 mm deep, its baseline a helix
//! round the bar (one turn would rise 40 mm).
//!
//! The text is laid out on the unrolled mantle (arc length × axis), the
//! baseline tilted to the helix angle, and wrapped back on: letters keep their
//! size on the surface, the floor is the cylinder at R − depth and the walls run
//! radially. Each glyph contour is a loft between two planar copies (inside and
//! outside the bar, square to the glyph's middle direction) whose corners lie on
//! the same radial rays, so every wall line is radial.
//!
//! Run: cargo run --release --bin gen_helix_text_step [-- font.ttf]

use glam::{DVec2, DVec3, dvec3};
use opencascade::primitives::{Shape, Solid, Wire};
use std::path::PathBuf;

#[path = "text_outline.rs"]
#[allow(dead_code)]
mod text_outline;
use text_outline::Flatten;

const TEXT: &str = "example";
const R: f64 = 20.0;
const LEN: f64 = 120.0;
const DEPTH: f64 = 1.0;
/// Em size of the font on the surface.
const EM_MM: f64 = 24.0;
/// Rise of the baseline per turn.
const PITCH: f64 = 40.0;
/// Chord length of flattened glyph curves.
const STEP_MM: f64 = 0.3;
/// Distance of the inner and outer planes of a glyph loft from the axis.
const D_IN: f64 = 5.0;
const D_OUT: f64 = R + 4.0;

fn signed_area(ring: &[DVec2]) -> f64 {
    let n = ring.len();
    (0..n).map(|i| ring[i].perp_dot(ring[(i + 1) % n])).sum::<f64>() * 0.5
}

/// Tube between `r_in` and `r_out` over the bar's length.
fn annulus(r_in: f64, r_out: f64) -> Shape {
    let outer = Shape::cylinder(dvec3(-LEN / 2.0 - 1.0, 0.0, 0.0), r_out, DVec3::X, LEN + 2.0);
    let inner = Shape::cylinder(dvec3(-LEN / 2.0 - 2.0, 0.0, 0.0), r_in, DVec3::X, LEN + 4.0);
    outer.subtract(&inner).shape
}

/// Loft of one ring given on the mantle as (arc length, x), with planes
/// square to the direction at angle `theta_c`.
fn ring_solid(ring: &[DVec2], theta_c: f64) -> Solid {
    let at = |p: DVec2, d: f64| {
        let th = p.x / R;
        let c = (th - theta_c).cos();
        assert!(c > 0.3, "glyph too wide for the planar loft");
        let r = d / c;
        dvec3(p.y, r * th.cos(), r * th.sin())
    };
    let inner = Wire::from_ordered_points(ring.iter().map(|&p| at(p, D_IN))).expect("inner wire");
    let outer = Wire::from_ordered_points(ring.iter().map(|&p| at(p, D_OUT))).expect("outer wire");
    Solid::loft([&inner, &outer])
}

fn main() {
    let font_path = std::env::args().nth(1).unwrap_or_else(|| text_outline::DEFAULT_FONT.into());
    let data = std::fs::read(&font_path).unwrap_or_else(|e| panic!("read font {font_path}: {e}"));
    let face = ttf_parser::Face::parse(&data, 0).expect("parse font");
    let scale = EM_MM / face.units_per_em() as f64;

    // Baseline on the unrolled mantle: direction (cos a, sin a) in (s, x).
    let circ = 2.0 * std::f64::consts::PI * R;
    let alpha = (PITCH / circ).atan();
    let (dir, up) = (DVec2::new(alpha.cos(), alpha.sin()), DVec2::new(-alpha.sin(), alpha.cos()));

    // Glyphs as rings in text units (mm, baseline along +x).
    let mut glyphs: Vec<Vec<Vec<DVec2>>> = Vec::new();
    let mut pen = 0.0;
    for ch in TEXT.chars() {
        let id = face.glyph_index(ch).unwrap_or_else(|| panic!("no glyph for {ch:?}"));
        let mut fl = Flatten::new(STEP_MM / scale);
        face.outline_glyph(id, &mut fl);
        fl.close_ring();
        glyphs.push(
            fl.rings.iter().map(|r| r.iter().map(|p| DVec2::new(pen + p.x * scale, p.y * scale)).collect()).collect(),
        );
        pen += face.glyph_hor_advance(id).unwrap_or(0) as f64 * scale;
    }
    // Centre the text on the bar: middle of the advance at s = 0, and the
    // middle of the rise plus half the x-height at x = 0.
    let x_height = face.x_height().unwrap_or(0) as f64 * scale;
    let mid = DVec2::new(pen / 2.0, x_height / 2.0);
    let place = |p: DVec2| {
        let q = p - mid;
        dir * q.x + up * q.y
    };

    let band = annulus(R - DEPTH, R + 5.0);
    let mut bar = Shape::cylinder(dvec3(-LEN / 2.0, 0.0, 0.0), R, DVec3::X, LEN);
    let mut faces = 0;
    for (ch, rings) in TEXT.chars().zip(&glyphs) {
        let rings: Vec<Vec<DVec2>> = rings.iter().map(|r| r.iter().map(|&p| place(p)).collect()).collect();
        let (lo, hi) = rings
            .iter()
            .flatten()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| (l.min(p.x), h.max(p.x)));
        let theta_c = 0.5 * (lo + hi) / R;
        // TrueType: outer contours clockwise, holes counter-clockwise (y up);
        // the placement is a rotation, so the signs keep.
        let (outers, holes): (Vec<_>, Vec<_>) = rings.iter().partition(|r| signed_area(r) < 0.0);
        let mut glyph: Option<Shape> = None;
        for r in outers {
            let s: Shape = ring_solid(r, theta_c).into();
            glyph = Some(match glyph {
                None => s,
                Some(g) => g.union(&s).shape,
            });
        }
        let mut glyph = glyph.unwrap_or_else(|| panic!("glyph {ch:?} has no outline"));
        for r in holes {
            let s: Shape = ring_solid(r, theta_c).into();
            glyph = glyph.subtract(&s).shape;
        }
        let cut = glyph.intersect(&band).shape;
        bar = bar.subtract(&cut).shape;
        faces = bar.faces().count();
        println!("  {ch}: {} rings, faces now {faces}", rings.len());
    }

    let out = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/rundstab_example_helix.step");
    bar.write_step(&out).unwrap_or_else(|e| panic!("write STEP {}: {e}", out.display()));
    println!(
        "Wrote {}  (bar Ø{:.0}×{:.0} along X, \"{TEXT}\" {DEPTH} mm deep, em {EM_MM} mm, \
         helix {:.1}° / pitch {PITCH} mm, text length {:.1} mm = {:.0}° round, {faces} faces)",
        out.display(),
        2.0 * R,
        LEN,
        alpha.to_degrees(),
        pen,
        (pen / R).to_degrees()
    );
}

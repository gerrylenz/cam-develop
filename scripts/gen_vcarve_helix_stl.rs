//! Generate `testdata/stl/rundstab_example_vcarve.stl` — the bar of
//! `gen_helix_text_step` (Ø40 × 120 along X, "example" round it on a helix
//! of pitch 40 mm) with the text as a V-carve would leave it: a 90° V-bit
//! (sharp tip) along the centre lines, the depth at a point its distance to
//! the outline (tan 45° = 1), flat at [`MAX_DEPTH`] where the strokes are
//! wider. For comparing with what the V-carving cuts; the program reads it
//! as a free-form mesh, not as an engraving.
//!
//! A height field on the unrolled mantle (arc length × axis, grid
//! [`GRID_MM`]) wrapped on the bar, the ends closed by fans.
//!
//! Run: cargo run --release --bin gen_vcarve_helix_stl [-- font.ttf]

use glam::{DVec2, DVec3, dvec3};
use std::io::Write;
use std::path::PathBuf;

#[path = "text_outline.rs"]
#[allow(dead_code)]
mod text_outline;
use text_outline::Flatten;

const TEXT: &str = "example";
const R: f64 = 20.0;
const LEN: f64 = 120.0;
const EM_MM: f64 = 24.0;
const PITCH: f64 = 40.0;
/// V-bit half angle (90° bit) and the depth where its floor turns flat.
const HALF_ANGLE_DEG: f64 = 45.0;
const MAX_DEPTH: f64 = 1.5;
const GRID_MM: f64 = 0.25;
const STEP_MM: f64 = 0.05;

struct Glyph {
    rings: Vec<Vec<DVec2>>,
    lo: DVec2,
    hi: DVec2,
}

impl Glyph {
    /// Even-odd inside test.
    fn inside(&self, p: DVec2) -> bool {
        let mut c = false;
        for r in &self.rings {
            let n = r.len();
            for i in 0..n {
                let (a, b) = (r[i], r[(i + 1) % n]);
                if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
                    c = !c;
                }
            }
        }
        c
    }
    fn dist(&self, p: DVec2) -> f64 {
        let mut best = f64::INFINITY;
        for r in &self.rings {
            let n = r.len();
            for i in 0..n {
                let (a, b) = (r[i], r[(i + 1) % n]);
                let ab = b - a;
                let t = ((p - a).dot(ab) / ab.length_squared().max(1e-18)).clamp(0.0, 1.0);
                best = best.min(p.distance_squared(a + ab * t));
            }
        }
        best.sqrt()
    }
}

fn main() {
    let font_path = std::env::args().nth(1).unwrap_or_else(|| text_outline::DEFAULT_FONT.into());
    let data = std::fs::read(&font_path).unwrap_or_else(|e| panic!("read font {font_path}: {e}"));
    let face = ttf_parser::Face::parse(&data, 0).expect("parse font");
    let scale = EM_MM / face.units_per_em() as f64;
    let circ = 2.0 * std::f64::consts::PI * R;
    let alpha = (PITCH / circ).atan();
    let (dir, up) = (DVec2::new(alpha.cos(), alpha.sin()), DVec2::new(-alpha.sin(), alpha.cos()));

    // Same layout as gen_helix_text_step: (s, x) on the mantle at radius R.
    let mut raw: Vec<Vec<Vec<DVec2>>> = Vec::new();
    let mut pen = 0.0;
    for ch in TEXT.chars() {
        let id = face.glyph_index(ch).unwrap_or_else(|| panic!("no glyph for {ch:?}"));
        let mut fl = Flatten::new(STEP_MM / scale);
        face.outline_glyph(id, &mut fl);
        fl.close_ring();
        raw.push(fl.rings.iter().map(|r| r.iter().map(|p| DVec2::new(pen + p.x * scale, p.y * scale)).collect()).collect());
        pen += face.glyph_hor_advance(id).unwrap_or(0) as f64 * scale;
    }
    let x_height = face.x_height().unwrap_or(0) as f64 * scale;
    let mid = DVec2::new(pen / 2.0, x_height / 2.0);
    let glyphs: Vec<Glyph> = raw
        .into_iter()
        .map(|rings| {
            let rings: Vec<Vec<DVec2>> = rings
                .iter()
                .map(|r| r.iter().map(|&p| {
                    let q = p - mid;
                    dir * q.x + up * q.y
                }).collect())
                .collect();
            let (lo, hi) = rings.iter().flatten().fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(l, h), p| (l.min(*p), h.max(*p)));
            Glyph { rings, lo, hi }
        })
        .collect();

    // Grid: ns columns round (periodic), nx rows along the axis.
    let ns = (circ / GRID_MM).round() as usize;
    let nx = (LEN / GRID_MM).round() as usize + 1;
    let (ds, dx) = (circ / ns as f64, LEN / (nx - 1) as f64);
    let k = HALF_ANGLE_DEG.to_radians().tan();
    let mut verts: Vec<DVec3> = Vec::with_capacity(ns * nx + 2);
    let mut deepest: f64 = 0.0;
    for j in 0..nx {
        let x = -LEN / 2.0 + j as f64 * dx;
        for i in 0..ns {
            // s in [−C/2, C/2): the text is centred on s = 0.
            let s = -circ / 2.0 + i as f64 * ds;
            let p = DVec2::new(s, x);
            let depth = glyphs
                .iter()
                .filter(|g| p.cmpge(g.lo).all() && p.cmple(g.hi).all() && g.inside(p))
                .map(|g| (g.dist(p) / k).min(MAX_DEPTH))
                .fold(0.0, f64::max);
            deepest = deepest.max(depth);
            let (r, th) = (R - depth, s / R);
            verts.push(dvec3(x, r * th.cos(), r * th.sin()));
        }
    }
    let at = |i: usize, j: usize| (j * ns + i % ns) as u32;
    let mut tris: Vec<[u32; 3]> = Vec::new();
    // Mantle: s → +θ, x up: (a, b, c) with (b − a) × (c − a) outward.
    for j in 0..nx - 1 {
        for i in 0..ns {
            let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
            tris.push([a, b, c]);
            tris.push([a, c, d]);
        }
    }
    // End fans: −X end looks to −X, +X end to +X.
    let c0 = verts.len() as u32;
    verts.push(dvec3(-LEN / 2.0, 0.0, 0.0));
    let c1 = verts.len() as u32;
    verts.push(dvec3(LEN / 2.0, 0.0, 0.0));
    for i in 0..ns {
        tris.push([c0, at(i + 1, 0), at(i, 0)]);
        tris.push([c1, at(i, nx - 1), at(i + 1, nx - 1)]);
    }

    let out = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/stl/rundstab_example_vcarve.stl");
    let mut buf: Vec<u8> = Vec::with_capacity(84 + tris.len() * 50);
    let mut header = [0u8; 80];
    let title = b"rundstab_example_vcarve (gen_vcarve_helix_stl)";
    header[..title.len()].copy_from_slice(title);
    buf.extend_from_slice(&header);
    buf.extend_from_slice(&(tris.len() as u32).to_le_bytes());
    for t in &tris {
        let (a, b, c) = (verts[t[0] as usize], verts[t[1] as usize], verts[t[2] as usize]);
        let n = (b - a).cross(c - a).normalize_or_zero();
        for v in [n, a, b, c] {
            for x in [v.x, v.y, v.z] {
                buf.extend_from_slice(&(x as f32).to_le_bytes());
            }
        }
        buf.extend_from_slice(&[0, 0]);
    }
    std::fs::File::create(&out).and_then(|mut f| f.write_all(&buf)).unwrap_or_else(|e| panic!("write {}: {e}", out.display()));
    println!(
        "Wrote {}  ({} triangles, grid {GRID_MM} mm, V {:.0}°, deepest {deepest:.2} mm of max {MAX_DEPTH})",
        out.display(),
        tris.len(),
        2.0 * HALF_ANGLE_DEG
    );
}

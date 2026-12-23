//! Jaw chuck (three or four jaws) as own CAD geometry (MIT, accepted 2026-12-06), built
//! like the T-slot table: body, centre bore, bolt circle at the back, the
//! jaw guides on the face and stepped jaws closed onto the clamped
//! part. The collision checks take the displayed chuck (its mesh, jaws
//! opened onto the part by `machine::open_chuck_jaws`).
//!
//! Local coordinates: the axis is +X, the chuck face at X 0, the body
//! behind it (X < 0), the jaws in front (0 … `jaw_len`).

#[cfg(test)]
use glam::DVec3;
#[cfg(test)]
use opencascade::primitives::Shape;

pub const GUIDE_DEPTH: f64 = 3.0;

/// Typical K11-100 measures (assumption until measured): Ø, body length,
/// jaw overhang [mm].
pub const K11_100: (f64, f64, f64) = (100.0, 55.0, 30.0);

/// Chuck measures for the model [mm].
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg(test)]
pub struct ChuckDims {
    pub d: f64,
    pub body_len: f64,
    pub jaw_len: f64,
    /// Ø the jaws are closed onto (the clamped part).
    pub part_d: f64,
    /// Number of jaws, evenly round the axis.
    pub jaws: usize,
    pub jaw_w: f64,
    pub bore_d: f64,
    /// Three mounting holes at the back.
    pub bolt_circle_d: f64,
    pub bolt_d: f64,
}

/// The K11-100 with three jaws.
#[cfg(test)]
impl Default for ChuckDims {
    fn default() -> Self {
        let (d, body_len, jaw_len) = K11_100;
        Self { d, body_len, jaw_len, part_d: 0.0, jaws: 3, jaw_w: 14.0, bore_d: 22.0, bolt_circle_d: 84.0, bolt_d: 8.5 }
    }
}

#[cfg(test)]
const BOLT_DEPTH: f64 = 12.0;

/// The K11 sizes of `appdata/fixtures` (the K11-100 with three jaws is
/// [`ChuckDims::default`]): body length H1, jaw overhang H − H1, bore D3,
/// bolt circle D2 and mounting holes from published tables of the series
/// (makers differ by a few mm); the four-jaw version, sold as K12, has the
/// same. The K11-65 is in none of them: assumed, as all jaw widths are.
#[cfg(test)]
pub fn k11(size: u32, jaws: usize) -> ChuckDims {
    let (body_len, jaw_len, bore_d, bolt_circle_d, bolt_d, jaw_w) = match size {
        65 => (42.0, 16.0, 14.0, 53.0, 6.6, 8.0),
        // The overhang as the three-jaw model's.
        100 => (55.0, K11_100.2, 22.0, 84.0, 8.5, 14.0),
        160 => (65.0, 30.0, 45.0, 142.0, 8.5, 20.0),
        200 => (75.0, 34.0, 65.0, 180.0, 10.5, 24.0),
        250 => (80.0, 40.0, 80.0, 226.0, 13.0, 30.0),
        _ => panic!("K11-{size}"),
    };
    ChuckDims { d: size as f64, body_len, jaw_len, part_d: 0.0, jaws, jaw_w, bore_d, bolt_circle_d, bolt_d }
}

/// The chuck in local coordinates (see module doc).
#[cfg(test)]
pub fn chuck_shape(c: &ChuckDims) -> Result<Shape, String> {
    let r = 0.5 * c.d;
    if !(c.d > c.bore_d + 4.0 && c.jaws >= 2 && c.body_len > BOLT_DEPTH + 1.0 && c.jaw_len > 0.0) {
        return Err(t!(
            "chuck.too_small",
            d = format!("{:.1}", c.d),
            len = format!("{:.1}", c.body_len),
            jaw = format!("{:.1}", c.jaw_len)
        ));
    }
    let mut body = Shape::cylinder(DVec3::new(-c.body_len, 0.0, 0.0), r, DVec3::X, c.body_len);
    // Centre bore through.
    let bore = Shape::cylinder(DVec3::new(-c.body_len - 1.0, 0.0, 0.0), 0.5 * c.bore_d, DVec3::X, c.body_len + 2.0);
    body = body.subtract(&bore).into();
    let jaw_angles: Vec<f64> = (0..c.jaws).map(|k| k as f64 * 360.0 / c.jaws as f64).collect();
    // Bolt circle at the back.
    for a in [60.0_f64, 180.0, 300.0] {
        let t = a.to_radians();
        let rb = 0.5 * c.bolt_circle_d.min(c.d - 1.4 * c.bolt_d);
        let p = DVec3::new(-c.body_len - 1.0, rb * t.cos(), rb * t.sin());
        let hole = Shape::cylinder(p, 0.5 * c.bolt_d, DVec3::X, BOLT_DEPTH + 1.0);
        body = body.subtract(&hole).into();
    }
    // Jaw guides on the face (radial slots).
    let r_in = (0.5 * c.part_d).max(0.5 * c.bore_d);
    for a in &jaw_angles {
        let slot = Shape::box_from_corners(
            DVec3::new(-GUIDE_DEPTH, -0.5 * (c.jaw_w + 2.0), 0.5 * c.bore_d),
            DVec3::new(0.1, 0.5 * (c.jaw_w + 2.0), r + 1.0),
        )
        .rotated(DVec3::X, a.to_radians());
        body = body.subtract(&slot).into();
    }
    // Stepped jaws closed onto the part: three steps outwards, shorter
    // towards the outside.
    let r_out = r - 2.0;
    if r_out - r_in < 3.0 {
        return Err(t!("chuck.part_too_big", part = format!("{:.1}", c.part_d), d = format!("{:.1}", c.d)));
    }
    let s = (r_out - r_in) / 3.0;
    let mut out = body;
    for a in &jaw_angles {
        for k in 0..3 {
            let len = c.jaw_len * (3 - k) as f64 / 3.0;
            let step = Shape::box_from_corners(
                DVec3::new(-GUIDE_DEPTH, -0.5 * c.jaw_w, r_in + s * k as f64),
                DVec3::new(len, 0.5 * c.jaw_w, r_in + s * (k + 1) as f64),
            )
            .rotated(DVec3::X, a.to_radians());
            out = out.union(&step).into();
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    fn bounds(s: &Shape) -> (DVec3, DVec3) {
        let m = s.mesh_with_tolerance(0.2).expect("mesh");
        m.vertices.iter().fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |(lo, hi), v| (lo.min(*v), hi.max(*v)))
    }

    /// Accepted 2026-12-06: the model has the entered Ø and lengths, three
    /// jaws (three bodies in front of the face, one per 120°) and lies inside
    /// the collision envelope (cylinder of Ø d from −body_len to jaw_len);
    /// written as STEP it reads back with the same bounds.
    #[test]
    fn chuck_model_dims_jaws_envelope_and_step() {
        let c = ChuckDims { d: 100.0, body_len: 55.0, jaw_len: 30.0, part_d: 40.0, ..Default::default() };
        let s = chuck_shape(&c).unwrap();
        let (lo, hi) = bounds(&s);
        assert!((lo.x + 55.0).abs() < 1e-6 && (hi.x - 30.0).abs() < 1e-6, "{lo:?} {hi:?}");
        assert!(hi.y <= 50.0 + 1e-6 && lo.y >= -50.0 - 1e-6 && hi.z <= 50.0 + 1e-6 && lo.z >= -50.0 - 1e-6);
        assert!((hi.y - 50.0).abs() < 0.5, "Ø {:.2}", hi.y * 2.0);
        // Three jaws: the slice just in front of the face cuts three bodies.
        let slab = Shape::box_from_corners(DVec3::new(1.0, -60.0, -60.0), DVec3::new(2.0, 60.0, 60.0));
        let cut: Shape = s.intersect(&slab).into();
        let m = cut.mesh_with_tolerance(0.2).unwrap();
        let mut angles: Vec<i64> = m
            .vertices
            .iter()
            .map(|v| (v.z.atan2(v.y).to_degrees().rem_euclid(360.0) / 120.0).round() as i64 % 3)
            .collect();
        angles.sort();
        angles.dedup();
        assert_eq!(angles, vec![0, 1, 2], "jaws at 0/120/240°");
        // Jaws closed onto the part: nothing in front of the face inside Ø40.
        assert!(m.vertices.iter().all(|v| v.y.hypot(v.z) >= 20.0 - 1e-6));
        // STEP round trip.
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("futter.step");
        crate::cad::step_io::write_step(&s, &p).unwrap();
        let back = crate::cad::step_io::read_step(&p).unwrap();
        let (lo2, hi2) = bounds(&back);
        assert!((lo2 - lo).length() < 1e-3 && (hi2 - hi).length() < 1e-3);
    }

    /// Writes `appdata/fixtures/futter_k11_100.step` (typical K11-100 measures,
    /// assumption; own geometry, MIT — see assets/SOURCES.md).
    /// Run: cargo test --release make_chuck_k11_100_step -- --ignored
    #[test]
    #[ignore]
    fn make_chuck_k11_100_step() {
        let s = chuck_shape(&ChuckDims::default()).unwrap();
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/fixtures/futter_k11_100.step");
        crate::cad::step_io::write_step(&s, &p).unwrap();
        eprintln!("written {}", p.display());
    }

    /// The other K11 sizes, three and four jaws: file name and measures.
    fn series() -> Vec<(String, ChuckDims)> {
        let mut v = Vec::new();
        for size in [65, 100, 160, 200, 250] {
            if size != 100 {
                v.push((format!("futter_k11_{size}.step"), k11(size, 3)));
            }
            v.push((format!("futter_k11_{size}_4backen.step"), k11(size, 4)));
        }
        v
    }

    /// Writes the K11 sizes into `appdata/fixtures` (own geometry; then
    /// `bash scripts/appdata-manifest.sh`).
    /// Run: cargo test --release make_chuck_k11_series -- --ignored
    #[test]
    #[ignore]
    fn make_chuck_k11_series() {
        for (name, c) in series() {
            let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/fixtures").join(&name);
            crate::cad::step_io::write_step(&chuck_shape(&c).unwrap(), &p).unwrap();
            eprintln!("written {}", p.display());
        }
    }

    /// The shipped models have their measures, one solid each, and as many
    /// jaws as they should; these all open onto a part.
    #[test]
    fn the_k11_series_has_its_measures_and_jaws() {
        for (name, c) in series() {
            let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/fixtures").join(&name);
            let (d, l, j) = crate::cam::machine::chuck_dims_from_model(&p).unwrap_or_else(|e| panic!("{name}: {e}"));
            assert!((d - c.d).abs() < 0.5 && (l - c.body_len).abs() < 0.05 && (j - c.jaw_len).abs() < 0.05, "{name}: {d} {l} {j}");
            let part = 0.3 * c.d;
            let mut m = crate::cam::machine::chuck_mesh_template(&p).unwrap();
            assert_eq!(crate::cam::machine::open_chuck_jaws(&mut m, part), c.jaws, "{name}");
            // The clamping face of the jaw on +Z.
            let inner = m.vertices.iter().filter(|v| v.x > 0.5 && v.y.abs() < 0.5 * c.jaw_w + 0.01 && v.z > 0.0).map(|v| v.z).fold(f64::INFINITY, f64::min);
            assert!((inner - part).abs() < 0.01, "{name}: jaws at {inner}, part {part}");
        }
    }

    /// A square bar meets all four jaws, but not all of three.
    #[test]
    fn a_square_bar_is_gripped_by_four_jaws() {
        use crate::geometry::bounding_box::Aabb;
        let h = DVec3::new(50.0, 15.0, 15.0);
        let bar = crate::cam::stock::StockBox::from_aabb(Aabb { min: -h, max: h }, 0.0);
        for (jaws, even) in [(3, false), (4, true)] {
            let name = if jaws == 3 { "futter_k11_160.step" } else { "futter_k11_160_4backen.step" };
            let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/fixtures").join(name);
            let mut m = crate::cam::machine::chuck_mesh_template(&p).unwrap();
            let met = std::cell::RefCell::new(Vec::new());
            crate::cam::machine::open_chuck_jaws_onto(&mut m, |d, q, w| {
                let r = bar.reach_at_jaw(DVec3::ZERO, d, q, w);
                met.borrow_mut().push(r);
                r
            });
            let met = met.into_inner();
            let spread = met.iter().copied().fold(0.0, f64::max) - met.iter().copied().fold(f64::INFINITY, f64::min);
            assert_eq!((met.len(), spread < 0.1), (jaws, even), "{met:?}");
        }
    }
}

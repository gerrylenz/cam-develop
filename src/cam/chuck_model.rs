//! Three-jaw chuck as own CAD geometry (MIT, accepted 2026-12-06), built
//! like the T-slot table: body, centre bore, bolt circle at the back, three
//! jaw guides on the face and three stepped jaws closed onto the clamped
//! part. The collision checks take the displayed chuck (its mesh, jaws
//! opened onto the part by `machine::open_chuck_jaws`).
//!
//! Local coordinates: the axis is +X, the chuck face at X 0, the body
//! behind it (X < 0), the jaws in front (0 … `jaw_len`).

#[cfg(test)]
use glam::DVec3;
#[cfg(test)]
use opencascade::primitives::Shape;

/// Fixed details without an input field (assumptions, K11-100 style).
#[cfg(test)]
pub const BORE_D: f64 = 22.0;
#[cfg(test)]
pub const BOLT_CIRCLE_D: f64 = 84.0;
#[cfg(test)]
pub const BOLT_D: f64 = 8.5;
#[cfg(test)]
pub const BOLT_DEPTH: f64 = 12.0;
#[cfg(test)]
pub const JAW_W: f64 = 14.0;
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
}

/// The chuck in local coordinates (see module doc).
#[cfg(test)]
pub fn chuck_shape(c: &ChuckDims) -> Result<Shape, String> {
    let r = 0.5 * c.d;
    if !(c.d > BORE_D + 4.0 && c.body_len > BOLT_DEPTH + 1.0 && c.jaw_len > 0.0) {
        return Err(t!(
            "chuck.too_small",
            d = format!("{:.1}", c.d),
            len = format!("{:.1}", c.body_len),
            jaw = format!("{:.1}", c.jaw_len)
        ));
    }
    let mut body = Shape::cylinder(DVec3::new(-c.body_len, 0.0, 0.0), r, DVec3::X, c.body_len);
    // Centre bore through.
    let bore = Shape::cylinder(DVec3::new(-c.body_len - 1.0, 0.0, 0.0), 0.5 * BORE_D, DVec3::X, c.body_len + 2.0);
    body = body.subtract(&bore).into();
    let jaw_angles = [0.0_f64, 120.0, 240.0];
    // Bolt circle at the back, between the jaws.
    for a in jaw_angles {
        let t = (a + 60.0).to_radians();
        let p = DVec3::new(-c.body_len - 1.0, 0.5 * BOLT_CIRCLE_D.min(c.d - 2.0 * BOLT_D) * t.cos(), 0.5 * BOLT_CIRCLE_D.min(c.d - 2.0 * BOLT_D) * t.sin());
        let hole = Shape::cylinder(p, 0.5 * BOLT_D, DVec3::X, BOLT_DEPTH + 1.0);
        body = body.subtract(&hole).into();
    }
    // Jaw guides on the face (radial slots).
    let r_in = (0.5 * c.part_d).max(0.5 * BORE_D);
    for a in jaw_angles {
        let slot = Shape::box_from_corners(
            DVec3::new(-GUIDE_DEPTH, -0.5 * (JAW_W + 2.0), 0.5 * BORE_D),
            DVec3::new(0.1, 0.5 * (JAW_W + 2.0), r + 1.0),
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
    for a in jaw_angles {
        for k in 0..3 {
            let len = c.jaw_len * (3 - k) as f64 / 3.0;
            let step = Shape::box_from_corners(
                DVec3::new(-GUIDE_DEPTH, -0.5 * JAW_W, r_in + s * k as f64),
                DVec3::new(len, 0.5 * JAW_W, r_in + s * (k + 1) as f64),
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
        let c = ChuckDims { d: 100.0, body_len: 55.0, jaw_len: 30.0, part_d: 40.0 };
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
        let (d, body_len, jaw_len) = K11_100;
        let s = chuck_shape(&ChuckDims { d, body_len, jaw_len, part_d: 0.0 }).unwrap();
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/fixtures/futter_k11_100.step");
        crate::cad::step_io::write_step(&s, &p).unwrap();
        eprintln!("written {}", p.display());
    }
}

//! Mantel abtragen (4-axis simultaneous, accepted 2026-12-10): the stock over
//! the outer cylinders of a shaft on the rotary axis.
//!
//! Each outer cylinder about the axis gives a span: the stretch along the
//! axis round it where nothing of the part stands further out. The largest
//! spans the whole shaft, the smaller ones lie between its shoulders; they
//! are cut from the largest to the smallest. The stretch in the chuck's jaws
//! is left out. Path: [`crate::cam::wrap::mantle_toolpath`].

use glam::DVec3;

/// A point of the part seen from the axis: (position along it, distance).
pub type AxisPoint = (f64, f64);

/// Two radii closer than this are one cylinder [mm].
const SAME_R: f64 = 1e-3;
/// Shorter stretches are no mantle [mm].
const MIN_LEN: f64 = 0.5;

/// One cylinder to cut down to.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Span {
    pub radius: f64,
    /// Stretch along the axis [mm].
    pub from: f64,
    pub to: f64,
    /// The part ends there (the tool may run over it); else a shoulder or
    /// the jaws.
    pub free: (bool, bool),
}

/// Spans of the cylinders `cyl` (radius, position of the face along the
/// axis) of a part given by its triangles, largest radius first. `jaws`: the
/// tool stays above this position (the stock is clamped at its lower end and
/// goes on into them, also where the part begins further out).
pub fn spans(cyl: &[AxisCylinder], tris: &[[AxisPoint; 3]], jaws: Option<f64>) -> Vec<Span> {
    let (lo, hi) = tris.iter().flatten().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
    if !(lo.is_finite() && hi > lo) {
        return Vec::new();
    }
    let mut out: Vec<Span> = Vec::new();
    for c in cyl {
        // A triangle within the radius at its corners is within it all over.
        let higher = tris.iter().filter(|t| t.iter().any(|p| p.1 > c.radius + SAME_R)).map(|t| {
            t.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)))
        });
        let (mut from, mut to, mut inside) = (lo, hi, true);
        for (a, b) in higher {
            if b <= c.at {
                from = from.max(b);
            } else if a >= c.at {
                to = to.min(a);
            } else {
                // The part stands further out beside the face: a bore, a
                // fillet, the floor of a pocket.
                inside = false;
                break;
            }
        }
        if !inside {
            continue;
        }
        let mut free = (from <= lo + 1e-9, to >= hi - 1e-9);
        if let Some(j) = jaws {
            (from, free.0) = (from.max(j), false);
        }
        if to - from < MIN_LEN {
            continue;
        }
        let s = Span { radius: c.radius, from, to, free };
        let same = |o: &Span| (o.radius - s.radius).abs() < SAME_R && (o.from - s.from).abs() < 1e-6 && (o.to - s.to).abs() < 1e-6;
        if !out.iter().any(same) {
            out.push(s);
        }
    }
    out.sort_by(|a, b| b.radius.total_cmp(&a.radius).then(a.from.total_cmp(&b.from)));
    out
}

/// What the path of a Mantel abtragen leaves, kept with the path (about its
/// rotary axis, `Toolpath::rotary`).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MantleStretch {
    pub radius: f64,
    /// Stretch along the axis from its point [mm]; `None`: over a free end,
    /// as far as stock stands there.
    pub from: Option<f64>,
    pub to: Option<f64>,
}

impl MantleStretch {
    /// The mantle `geom` asks for, seen along `axis` (the same line).
    pub fn of(geom: &crate::cam::feature::WrapGeom, axis: &crate::cam::wrap::WrapAxis) -> Option<Self> {
        let free = geom.mantle.filter(|_| geom.profile.is_none() && geom.axis_dir.dot(axis.dir) > 1.0 - 1e-9)?;
        let shift = (geom.axis_point - axis.point).dot(axis.dir);
        let (from, to) = geom.rings.iter().flatten().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
        (to > from).then(|| Self {
            radius: geom.floor_radius,
            from: (!free.0).then_some(from + shift),
            to: (!free.1).then_some(to + shift),
        })
    }
}

/// A mantle an earlier operation cut all round: no material stands further
/// out over its stretch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CutMantle {
    pub axis_point: DVec3,
    /// Unit vector along the axis.
    pub axis_dir: DVec3,
    pub radius: f64,
    /// Stretch along the axis from `axis_point` [mm]; endless over a free end.
    pub from: f64,
    pub to: f64,
}

impl CutMantle {
    /// Highest material on the line through `p` along `z` (as point · `z`);
    /// `half`: the stretch must go on that far beyond `p`. Beside the shaft
    /// up to the axis (what lies under it is not looked at). `None`: the
    /// mantle does not reach there, or `z` is not square to the axis.
    pub fn top_at(&self, p: DVec3, z: DVec3, half: f64) -> Option<f64> {
        if self.axis_dir.dot(z).abs() > 1e-6 {
            return None;
        }
        let d = p - self.axis_point;
        let u = d.dot(self.axis_dir);
        if u - half < self.from || u + half > self.to {
            return None;
        }
        let side = d.dot(self.axis_dir.cross(z));
        Some(self.axis_point.dot(z) + (self.radius * self.radius - side * side).max(0.0).sqrt())
    }

    /// Highest point of the mantle over `b` and `reach` [mm] beyond it.
    pub fn top_over(&self, b: &crate::geometry::bounding_box::Aabb, z: DVec3, reach: f64) -> Option<f64> {
        let corners = (0..8).map(|i| DVec3::select(glam::BVec3::new(i & 1 > 0, i & 2 > 0, i & 4 > 0), b.max, b.min));
        for c in corners {
            self.top_at(c, z, reach)?;
        }
        Some(self.axis_point.dot(z) + self.radius)
    }
}

/// A cylindrical face about the axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AxisCylinder {
    pub radius: f64,
    /// Middle of the face along the axis [mm].
    pub at: f64,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Triangles of a cylinder wall (two per 30°) and of a ring face.
    fn wall(r: f64, a: f64, b: f64) -> Vec<[AxisPoint; 3]> {
        vec![[(a, r), (b, r), (a, r)], [(b, r), (a, r), (b, r)]]
    }
    fn ring(u: f64, r0: f64, r1: f64) -> Vec<[AxisPoint; 3]> {
        vec![[(u, r0), (u, r1), (u, r1)], [(u, r0), (u, r0), (u, r1)]]
    }

    /// Ø50 × 60, a neck Ø30 × 20 and Ø50 × 20 again, bored Ø20: the mantle
    /// over the whole length, the neck between its shoulders, no bore; the
    /// jaws hold the first 25 mm.
    #[test]
    fn stepped_shaft_from_the_largest_to_the_smallest() {
        let tris: Vec<_> = [
            wall(25.0, 0.0, 60.0),
            ring(60.0, 15.0, 25.0),
            wall(15.0, 60.0, 80.0),
            ring(80.0, 15.0, 25.0),
            wall(25.0, 80.0, 100.0),
            ring(0.0, 10.0, 25.0),
            ring(100.0, 10.0, 25.0),
            wall(10.0, 0.0, 100.0),
        ]
        .concat();
        let c = |radius, at| AxisCylinder { radius, at };
        let cyl = [c(25.0, 30.0), c(15.0, 70.0), c(25.0, 90.0), c(10.0, 50.0)];
        let s = spans(&cyl, &tris, None);
        assert_eq!(s, vec![
            Span { radius: 25.0, from: 0.0, to: 100.0, free: (true, true) },
            Span { radius: 15.0, from: 60.0, to: 80.0, free: (false, false) },
        ]);
        let s = spans(&cyl, &tris, Some(26.0));
        assert_eq!(s[0], Span { radius: 25.0, from: 26.0, to: 100.0, free: (false, true) });
        assert_eq!(s[1].from, 60.0);
        // The part begins beside the jaws, its stock goes on into them.
        assert_eq!(spans(&cyl, &tris, Some(-3.0))[0], Span { radius: 25.0, from: 0.0, to: 100.0, free: (false, true) });
        // Nothing left beside the jaws.
        assert!(spans(&cyl[1..2], &tris, Some(79.9)).is_empty());
    }

    /// Ø50 about X cut from x −70 on over the free end: its height across the
    /// axis, nothing known beside the stretch, along the axis or for a line
    /// whose cell reaches over the jaws' end.
    #[test]
    fn a_cut_mantle_limits_the_material_over_its_stretch() {
        let m = CutMantle { axis_point: DVec3::new(0.0, 0.0, 80.0), axis_dir: DVec3::X, radius: 25.0, from: -70.0, to: f64::INFINITY };
        let at = |x: f64, y: f64, half: f64| m.top_at(DVec3::new(x, y, 0.0), DVec3::Z, half);
        assert!((at(0.0, 0.0, 1.0).unwrap() - 105.0).abs() < 1e-9);
        assert!((at(500.0, 15.0, 1.0).unwrap() - 100.0).abs() < 1e-9);
        assert!((at(0.0, 26.0, 1.0).unwrap() - 80.0).abs() < 1e-9);
        assert_eq!((at(-69.5, 0.0, 1.0), at(-80.0, 0.0, 0.0)), (None, None));
        assert_eq!(m.top_at(DVec3::ZERO, DVec3::X, 0.0), None);
        // From the side: the height along Y.
        assert!((m.top_at(DVec3::new(0.0, 0.0, 80.0), DVec3::Y, 1.0).unwrap() - 25.0).abs() < 1e-9);
        let b = |x: f64| crate::geometry::bounding_box::Aabb { min: DVec3::new(x, -3.0, 104.0), max: DVec3::new(x + 10.0, 3.0, 105.0) };
        assert_eq!((m.top_over(&b(0.0), DVec3::Z, 1.5), m.top_over(&b(-69.0), DVec3::Z, 1.5)), (Some(105.0), None));
    }
}

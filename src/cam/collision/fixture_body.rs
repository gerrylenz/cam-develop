//! Obstacles of the collision checks: a box, or a body as it is displayed —
//! its triangle mesh in world (a chuck with its three stepped jaws, not the
//! box around its envelope).
//!
//! A tool cylinder hits a body when a point of the body's surface lies in it
//! (surface sampled at most [`SAMPLE_MM`] apart) or when the cylinder lies
//! inside the body altogether (ray parity of its tip).
//!
//! Safe side: the cylinder is checked grown by the body's margin on every
//! side (radius and both ends) — the mesh's deviation from the real body
//! (`deflection`) plus the largest distance of a surface point from its
//! nearest sample ([`SAMPLE_GAP_MM`]). A real contact is never missed; a
//! tool closer to the body than the margin counts as touching it.

use crate::geometry::bounding_box::Aabb;
use glam::{DMat4, DVec3};
use std::collections::HashMap;
use std::sync::Arc;

/// Largest distance between surface samples [mm].
pub const SAMPLE_MM: f64 = 0.5;
/// Largest distance of a surface point from its nearest sample: within a
/// triangle with no edge longer than `SAMPLE_MM`, a point is at most
/// `SAMPLE_MM / √3` from a corner [mm].
pub const SAMPLE_GAP_MM: f64 = SAMPLE_MM * 0.577_350_269_2;
/// Edge of a grid cell of the sample lookup [mm].
const CELL_MM: f64 = 4.0;
/// Contact slack (as the box test) [mm].
const EPS: f64 = 1e-4;

/// Something a tool cylinder can hit.
pub trait Obstacle: std::fmt::Debug {
    /// Box around the obstacle (world).
    #[cfg(test)]
    fn bounds(&self) -> Aabb;
    /// Where a finite cylinder (flat caps; `origin` its bottom, `axis` up,
    /// `length`, `radius`) touches the obstacle: the box around the contact,
    /// or `None` when it is clear.
    fn cylinder_contact(&self, origin: DVec3, axis: DVec3, length: f64, radius: f64) -> Option<Aabb>;
}

impl Obstacle for Aabb {
    #[cfg(test)]
    fn bounds(&self) -> Aabb {
        *self
    }

    fn cylinder_contact(&self, origin: DVec3, axis: DVec3, length: f64, radius: f64) -> Option<Aabb> {
        super::heuristics::cylinder_hits_aabb(origin, axis, length, radius, self).then_some(*self)
    }
}

/// An obstacle of the checks: a box (also the exact shape of a box jaw) or a
/// displayed body.
#[derive(Debug, Clone)]
pub enum FixtureShape {
    Box(Aabb),
    Body(Arc<FixtureBody>),
}

impl Obstacle for FixtureShape {
    #[cfg(test)]
    fn bounds(&self) -> Aabb {
        match self {
            Self::Box(b) => *b,
            Self::Body(b) => b.bounds,
        }
    }

    fn cylinder_contact(&self, origin: DVec3, axis: DVec3, length: f64, radius: f64) -> Option<Aabb> {
        match self {
            Self::Box(b) => b.cylinder_contact(origin, axis, length, radius),
            Self::Body(b) => b.cylinder_contact(origin, axis, length, radius),
        }
    }
}

impl From<Aabb> for FixtureShape {
    fn from(b: Aabb) -> Self {
        Self::Box(b)
    }
}

/// A displayed body as collision geometry (world).
#[derive(Debug)]
pub struct FixtureBody {
    bounds: Aabb,
    tris: Vec<[DVec3; 3]>,
    cells: HashMap<[i64; 3], Vec<DVec3>>,
    /// Largest deviation of the mesh from the real body [mm].
    deflection: f64,
}

impl Obstacle for FixtureBody {
    #[cfg(test)]
    fn bounds(&self) -> Aabb {
        self.bounds
    }

    fn cylinder_contact(&self, origin: DVec3, axis: DVec3, length: f64, radius: f64) -> Option<Aabb> {
        FixtureBody::cylinder_contact(self, origin, axis, length, radius)
    }
}

impl FixtureBody {
    /// Body of a mesh (`vertices`, triangle `indices`) placed by `world`,
    /// at most `deflection` off the real body (0 for an exact mesh such as a
    /// box). `None` without triangles.
    pub fn from_mesh(vertices: &[DVec3], indices: &[u32], world: DMat4, deflection: f64) -> Option<Self> {
        let w: Vec<DVec3> = vertices.iter().map(|v| world.transform_point3(*v)).collect();
        let tris: Vec<[DVec3; 3]> = indices
            .chunks_exact(3)
            .filter_map(|t| Some([*w.get(t[0] as usize)?, *w.get(t[1] as usize)?, *w.get(t[2] as usize)?]))
            .collect();
        Self::from_triangles(tris, deflection)
    }

    /// Body of triangles in world (see [`Self::from_mesh`]).
    pub fn from_triangles(tris: Vec<[DVec3; 3]>, deflection: f64) -> Option<Self> {
        let first = tris.first()?[0];
        let mut bounds = Aabb { min: first, max: first };
        for p in tris.iter().flatten() {
            bounds.min = bounds.min.min(*p);
            bounds.max = bounds.max.max(*p);
        }
        let mut cells: HashMap<[i64; 3], Vec<DVec3>> = HashMap::new();
        let mut add = |p: DVec3| cells.entry(cell_of(p)).or_default().push(p);
        // Each triangle split at its longest edge until no edge is longer
        // than the sample distance; the corners and centres are the samples.
        let mut stack: Vec<[DVec3; 3]> = Vec::new();
        for t in &tris {
            stack.push(*t);
            while let Some([a, b, c]) = stack.pop() {
                let (ab, bc, ca) = ((b - a).length(), (c - b).length(), (a - c).length());
                let longest = ab.max(bc).max(ca);
                if longest <= SAMPLE_MM {
                    add(a);
                    add(b);
                    add(c);
                    add((a + b + c) / 3.0);
                    continue;
                }
                if ab >= bc && ab >= ca {
                    let m = 0.5 * (a + b);
                    stack.push([a, m, c]);
                    stack.push([m, b, c]);
                } else if bc >= ca {
                    let m = 0.5 * (b + c);
                    stack.push([a, b, m]);
                    stack.push([a, m, c]);
                } else {
                    let m = 0.5 * (c + a);
                    stack.push([a, b, m]);
                    stack.push([m, b, c]);
                }
            }
        }
        Some(Self { bounds, tris, cells, deflection: deflection.max(0.0) })
    }

    pub fn bounds(&self) -> Aabb {
        self.bounds
    }

    /// How much the checked cylinder grows on every side [mm].
    pub fn margin(&self) -> f64 {
        self.deflection + SAMPLE_GAP_MM
    }

    /// The body moved by `f` (a rigid transform, e.g. into a cut frame).
    pub fn mapped(&self, f: impl Fn(DVec3) -> DVec3) -> Option<Self> {
        Self::from_triangles(self.tris.iter().map(|t| t.map(&f)).collect(), self.deflection)
    }

    /// See [`Obstacle::cylinder_contact`].
    pub fn cylinder_contact(&self, origin: DVec3, axis: DVec3, length: f64, radius: f64) -> Option<Aabb> {
        let axis = axis.try_normalize().unwrap_or(DVec3::Z);
        // Grown by the margin on every side (safe side, see module doc).
        let m = self.margin();
        let origin = origin - axis * m;
        let (length, radius) = (length.max(0.0) + 2.0 * m, radius.max(0.0) + m);
        let end = origin + axis * length;
        // Box around the cylinder.
        let ext = DVec3::new(
            radius * (1.0 - axis.x * axis.x).max(0.0).sqrt(),
            radius * (1.0 - axis.y * axis.y).max(0.0).sqrt(),
            radius * (1.0 - axis.z * axis.z).max(0.0).sqrt(),
        );
        let lo = origin.min(end) - ext - DVec3::splat(EPS);
        let hi = origin.max(end) + ext + DVec3::splat(EPS);
        if lo.x > self.bounds.max.x
            || lo.y > self.bounds.max.y
            || lo.z > self.bounds.max.z
            || hi.x < self.bounds.min.x
            || hi.y < self.bounds.min.y
            || hi.z < self.bounds.min.z
        {
            return None;
        }
        let (c0, c1) = (cell_of(lo.max(self.bounds.min)), cell_of(hi.min(self.bounds.max)));
        let mut zone: Option<Aabb> = None;
        for i in c0[0]..=c1[0] {
            for j in c0[1]..=c1[1] {
                for k in c0[2]..=c1[2] {
                    let Some(pts) = self.cells.get(&[i, j, k]) else {
                        continue;
                    };
                    for p in pts {
                        let d = *p - origin;
                        let t = d.dot(axis);
                        if t < -EPS || t > length + EPS || (d - axis * t).length() > radius + EPS {
                            continue;
                        }
                        zone = Some(match zone {
                            None => Aabb { min: *p, max: *p },
                            Some(z) => Aabb { min: z.min.min(*p), max: z.max.max(*p) },
                        });
                    }
                }
            }
        }
        if let Some(z) = zone {
            // At least a visible box around a single sample.
            let pad = DVec3::splat(0.5 * SAMPLE_MM);
            return Some(Aabb { min: z.min - pad, max: z.max + pad });
        }
        // No surface in the cylinder: inside altogether, or clear.
        self.contains(origin).then(|| Aabb { min: lo.max(self.bounds.min), max: hi.min(self.bounds.max) })
    }

    /// `p` inside the (closed) body: parity of the crossings of a ray.
    pub fn contains(&self, p: DVec3) -> bool {
        if (p - p.clamp(self.bounds.min, self.bounds.max)).length_squared() > 0.0 {
            return false;
        }
        // A skew direction: no edge or vertex of an axis-aligned mesh on it.
        let dir = DVec3::new(0.577_215_664_9, 0.312_734_5, 0.754_877_666).normalize();
        let hits = self.tris.iter().filter(|t| ray_hits_triangle(p, dir, t)).count();
        hits % 2 == 1
    }
}

fn cell_of(p: DVec3) -> [i64; 3] {
    [(p.x / CELL_MM).floor() as i64, (p.y / CELL_MM).floor() as i64, (p.z / CELL_MM).floor() as i64]
}

/// Möller–Trumbore, hits in front of the origin only.
fn ray_hits_triangle(o: DVec3, d: DVec3, [a, b, c]: &[DVec3; 3]) -> bool {
    let (e1, e2) = (*b - *a, *c - *a);
    let h = d.cross(e2);
    let det = e1.dot(h);
    if det.abs() < 1e-12 {
        return false;
    }
    let f = 1.0 / det;
    let s = o - *a;
    let u = f * s.dot(h);
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let q = s.cross(e1);
    let v = f * d.dot(q);
    if v < 0.0 || u + v > 1.0 {
        return false;
    }
    f * e2.dot(q) > 1e-9
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;

    /// The 12 triangles of a box.
    fn box_tris(lo: DVec3, hi: DVec3) -> Vec<[DVec3; 3]> {
        let v = |x: bool, y: bool, z: bool| dvec3(if x { hi.x } else { lo.x }, if y { hi.y } else { lo.y }, if z { hi.z } else { lo.z });
        let quad = |a: DVec3, b: DVec3, c: DVec3, d: DVec3| [[a, b, c], [a, c, d]];
        let mut t = Vec::new();
        for (a, b, c, d) in [
            (v(false, false, false), v(true, false, false), v(true, true, false), v(false, true, false)),
            (v(false, false, true), v(false, true, true), v(true, true, true), v(true, false, true)),
            (v(false, false, false), v(false, false, true), v(true, false, true), v(true, false, false)),
            (v(false, true, false), v(true, true, false), v(true, true, true), v(false, true, true)),
            (v(false, false, false), v(false, true, false), v(false, true, true), v(false, false, true)),
            (v(true, false, false), v(true, false, true), v(true, true, true), v(true, true, false)),
        ] {
            t.extend(quad(a, b, c, d));
        }
        t
    }

    /// Two jaws (boxes) with a gap: a tool in the gap is clear, though it is
    /// inside the box around both; touching a jaw is a hit at the jaw.
    #[test]
    fn tool_between_two_jaws_is_clear() {
        let mut tris = box_tris(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 30.0));
        tris.extend(box_tris(dvec3(30.0, 0.0, 0.0), dvec3(40.0, 10.0, 30.0)));
        let body = FixtureBody::from_triangles(tris, 0.0).unwrap();
        let around = body.bounds();
        // Ø10 cutter in the gap, reaching down to z 5.
        assert!(around.cylinder_contact(dvec3(20.0, 5.0, 5.0), DVec3::Z, 40.0, 5.0).is_some(), "the box says hit");
        assert!(body.cylinder_contact(dvec3(20.0, 5.0, 5.0), DVec3::Z, 40.0, 5.0).is_none(), "the jaws leave room");
        // Ø22 at x 18: overlaps the left jaw by 3 mm, misses the right one.
        let z = body.cylinder_contact(dvec3(18.0, 5.0, 5.0), DVec3::Z, 40.0, 11.0).expect("touches the left jaw");
        assert!(z.max.x <= 10.0 + 0.5 && z.min.x >= 7.0 - 0.5, "zone only at the touched jaw: {z:?}");
        // Above the jaws: clear.
        assert!(body.cylinder_contact(dvec3(5.0, 5.0, 31.0), DVec3::Z, 40.0, 5.0).is_none());
        // Inside a jaw entirely (thin tool): hit by parity.
        assert!(body.contains(dvec3(5.0, 5.0, 15.0)));
        assert!(body.cylinder_contact(dvec3(5.0, 5.0, 10.0), DVec3::Z, 5.0, 1.0).is_some());
        assert!(!body.contains(dvec3(20.0, 5.0, 15.0)));
    }

    /// Safe side: a needle that just touches a face anywhere between the
    /// samples is a hit; a tool closer than the margin is a hit, one beyond
    /// it is clear; the margin grows with the mesh's deviation.
    #[test]
    fn contact_between_samples_is_never_missed() {
        let body = FixtureBody::from_triangles(box_tris(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 30.0)), 0.0).unwrap();
        let mut missed = Vec::new();
        for i in 0..=140 {
            for j in 0..=140 {
                let (x, y) = (0.07 * i as f64 + 0.003, 0.07 * j as f64 + 0.005);
                // Needle Ø0.02 reaching 1 µm into the top face.
                if body.cylinder_contact(dvec3(x, y, 30.0 - 1e-3), DVec3::Z, 20.0, 0.01).is_none() {
                    missed.push((x, y));
                }
            }
        }
        assert!(missed.is_empty(), "{} missed, e.g. {:?}", missed.len(), missed.first());
        // Beside the face x 10, gap 0.2 / 0.35 (margin ≈ 0.29).
        assert!((body.margin() - SAMPLE_GAP_MM).abs() < 1e-12);
        assert!(body.cylinder_contact(dvec3(15.2, 5.0, 10.0), DVec3::Z, 5.0, 5.0).is_some());
        assert!(body.cylinder_contact(dvec3(15.35, 5.0, 10.0), DVec3::Z, 5.0, 5.0).is_none());
        let coarse = FixtureBody::from_triangles(box_tris(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 30.0)), 0.2).unwrap();
        assert!(coarse.cylinder_contact(dvec3(15.4, 5.0, 10.0), DVec3::Z, 5.0, 5.0).is_some());
        assert!(coarse.cylinder_contact(dvec3(15.55, 5.0, 10.0), DVec3::Z, 5.0, 5.0).is_none());
    }
}

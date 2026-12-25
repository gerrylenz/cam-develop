//! Part bodies that touch or overlap. Features are found on each body by
//! itself, so a path planned for one of them runs into the other (a floor
//! plate set into a frame: the plate's outline is the frame's wall). The part
//! check refuses such a path; this says why: which bodies touch, and whether a
//! cut lies in the body of the feature or in the one beside it.
//!
//! Touching: a vertex of one body's calculation mesh lies on the other's
//! surface (within [`TOUCH_TOL_MM`]) or inside it. Reliefs take no part.

use crate::cad::geometry::CadDocument;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::BodyId;
use crate::scene::scene::Scene;
use glam::DVec3;
use std::collections::HashMap;

/// A vertex this close to the other body's surface touches it [mm].
pub const TOUCH_TOL_MM: f64 = 0.01;
/// A cut whose point lies this close to a body's surface is in that body [mm]
/// (the part check reports the ray of the grid, ≈ 0.5 mm, at the top of the overlap).
const HIT_TOL_MM: f64 = 1.0;
/// Vertices of one body tested for lying inside the other, at most.
const INSIDE_SAMPLES: usize = 64;

struct Body {
    id: BodyId,
    name: String,
    tris: Vec<[DVec3; 3]>,
    verts: Vec<DVec3>,
    bounds: Aabb,
    grid: TriGrid,
}

/// The part bodies and which of them touch.
#[derive(Default)]
pub struct TouchingBodies {
    bodies: Vec<Body>,
    pairs: Vec<(usize, usize)>,
}

impl TouchingBodies {
    /// The part bodies of `scene` (B-Rep bodies with a calculation mesh, no
    /// reliefs) and the pairs that touch. A body without a mesh is left out:
    /// the part check refuses it on its own.
    pub fn of_parts(scene: &Scene, doc: Option<&CadDocument>) -> Self {
        if crate::cam::part_gouge::part_objects(scene).nth(1).is_none() {
            return Self::default();
        }
        let mut bodies = Vec::new();
        for o in crate::cam::part_gouge::part_objects(scene) {
            let Some(id) = o.cad_body_id else { continue };
            if doc.and_then(|d| d.bodies.iter().find(|b| b.id == id)).is_none_or(|b| b.relief.is_some()) {
                continue;
            }
            let Some(m) = crate::cam::part_gouge::part_mesh(scene, doc, o) else { continue };
            let w = scene.world_matrix(o.id).unwrap_or(glam::DMat4::IDENTITY);
            let tris: Vec<[DVec3; 3]> = m.triangles(w).collect();
            if tris.is_empty() {
                continue;
            }
            let verts: Vec<DVec3> = m.vertices.iter().map(|v| w.transform_point3(*v)).collect();
            let bounds = bounds_of(&tris);
            let grid = TriGrid::new(&tris, &bounds);
            bodies.push(Body { id, name: o.name.clone(), tris, verts, bounds, grid });
        }
        let mut pairs = Vec::new();
        for i in 0..bodies.len() {
            for k in i + 1..bodies.len() {
                if touch(&bodies[i], &bodies[k]) || touch(&bodies[k], &bodies[i]) {
                    pairs.push((i, k));
                }
            }
        }
        Self { bodies, pairs }
    }

    #[cfg(test)]
    pub fn is_empty(&self) -> bool {
        self.pairs.is_empty()
    }

    /// The names of the bodies that touch, pair by pair.
    pub fn pairs(&self) -> Vec<(&str, &str)> {
        self.pairs.iter().map(|&(a, b)| (self.bodies[a].name.as_str(), self.bodies[b].name.as_str())).collect()
    }

    /// A cut at `at` of a path for a feature of body `own`: the name of the
    /// body it lies in and of `own`, when that is another body touching
    /// `own`. `None`: in `own` itself, or in no body touching it.
    pub fn cut_in_neighbour(&self, own: BodyId, at: DVec3) -> Option<(&str, &str)> {
        let me = self.bodies.iter().position(|b| b.id == own)?;
        if self.bodies[me].holds(at) {
            return None;
        }
        self.pairs
            .iter()
            .filter_map(|&(a, b)| if a == me { Some(b) } else if b == me { Some(a) } else { None })
            .find(|&n| self.bodies[n].holds(at))
            .map(|n| (self.bodies[n].name.as_str(), self.bodies[me].name.as_str()))
    }
}

impl Body {
    /// `p` lies on the surface (within [`HIT_TOL_MM`]) or inside.
    fn holds(&self, p: DVec3) -> bool {
        if !inside_box(&grown(&self.bounds, HIT_TOL_MM), p) {
            return false;
        }
        self.surface_distance(p, HIT_TOL_MM) <= HIT_TOL_MM || self.contains(p)
    }

    /// Distance from `p` to the surface, looked for up to `within`.
    fn surface_distance(&self, p: DVec3, within: f64) -> f64 {
        let mut best = f64::INFINITY;
        self.grid.near(p, within, |t| {
            best = best.min((closest_on_triangle(p, &self.tris[t]) - p).length());
        });
        best
    }

    /// `p` inside the closed mesh: crossings of a ray along +X (odd = inside).
    /// The ray is turned off the axes a little, so it meets no edge exactly.
    fn contains(&self, p: DVec3) -> bool {
        let dir = DVec3::new(1.0, 1.0e-3, 2.3e-3).normalize();
        self.tris.iter().filter(|t| ray_hits(p, dir, t)).count() % 2 == 1
    }
}

/// A vertex of `a` lies on or in `b`.
fn touch(a: &Body, b: &Body) -> bool {
    let near = grown(&b.bounds, TOUCH_TOL_MM);
    if !boxes_meet(&grown(&a.bounds, TOUCH_TOL_MM), &b.bounds) {
        return false;
    }
    let close: Vec<DVec3> = a.verts.iter().copied().filter(|v| inside_box(&near, *v)).collect();
    if close.iter().any(|v| b.surface_distance(*v, TOUCH_TOL_MM) <= TOUCH_TOL_MM) {
        return true;
    }
    // Inside without touching: a few of them are enough (each test runs over
    // every triangle of `b`).
    let step = (close.len() / INSIDE_SAMPLES).max(1);
    close.iter().step_by(step).any(|v| b.contains(*v))
}

fn bounds_of(tris: &[[DVec3; 3]]) -> Aabb {
    let mut min = DVec3::splat(f64::INFINITY);
    let mut max = DVec3::splat(f64::NEG_INFINITY);
    for t in tris {
        for p in t {
            min = min.min(*p);
            max = max.max(*p);
        }
    }
    Aabb { min, max }
}

fn grown(b: &Aabb, d: f64) -> Aabb {
    Aabb { min: b.min - DVec3::splat(d), max: b.max + DVec3::splat(d) }
}

fn inside_box(b: &Aabb, p: DVec3) -> bool {
    (0..3).all(|k| b.min[k] <= p[k] && p[k] <= b.max[k])
}

fn boxes_meet(a: &Aabb, b: &Aabb) -> bool {
    (0..3).all(|k| a.min[k] <= b.max[k] && b.min[k] <= a.max[k])
}

/// The triangles of a body in cells: which are near a point.
struct TriGrid {
    origin: DVec3,
    cell: f64,
    cells: HashMap<[i64; 3], Vec<usize>>,
}

impl TriGrid {
    fn new(tris: &[[DVec3; 3]], bounds: &Aabb) -> Self {
        // About 32 cells along the longest side, never under a millimetre.
        let cell = (bounds.size().max_element() / 32.0).max(1.0);
        let mut g = Self { origin: bounds.min, cell, cells: HashMap::new() };
        for (i, t) in tris.iter().enumerate() {
            let b = bounds_of(std::slice::from_ref(t));
            let (lo, hi) = (g.key(b.min), g.key(b.max));
            for x in lo[0]..=hi[0] {
                for y in lo[1]..=hi[1] {
                    for z in lo[2]..=hi[2] {
                        g.cells.entry([x, y, z]).or_default().push(i);
                    }
                }
            }
        }
        g
    }

    fn key(&self, p: DVec3) -> [i64; 3] {
        let q = (p - self.origin) / self.cell;
        [q.x.floor() as i64, q.y.floor() as i64, q.z.floor() as i64]
    }

    /// Every triangle in the cells within `r` of `p` (a triangle may come more than once).
    fn near(&self, p: DVec3, r: f64, mut f: impl FnMut(usize)) {
        let (lo, hi) = (self.key(p - DVec3::splat(r)), self.key(p + DVec3::splat(r)));
        for x in lo[0]..=hi[0] {
            for y in lo[1]..=hi[1] {
                for z in lo[2]..=hi[2] {
                    for &t in self.cells.get(&[x, y, z]).map_or(&[][..], |v| v.as_slice()) {
                        f(t);
                    }
                }
            }
        }
    }
}

/// Closest point of triangle `t` to `p` (Ericson, Real-Time Collision Detection 5.1.5).
fn closest_on_triangle(p: DVec3, t: &[DVec3; 3]) -> DVec3 {
    let (a, b, c) = (t[0], t[1], t[2]);
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return a + ab * (d1 / (d1 - d3));
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return a + ac * (d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let denom = 1.0 / (va + vb + vc);
    a + ab * (vb * denom) + ac * (vc * denom)
}

/// The ray from `o` along `d` meets triangle `t` (Möller–Trumbore, ahead of `o` only).
fn ray_hits(o: DVec3, d: DVec3, t: &[DVec3; 3]) -> bool {
    let (e1, e2) = (t[1] - t[0], t[2] - t[0]);
    let h = d.cross(e2);
    let a = e1.dot(h);
    if a.abs() < 1e-12 {
        return false;
    }
    let f = 1.0 / a;
    let s = o - t[0];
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

    /// The 12 triangles of a box.
    fn cuboid(min: DVec3, max: DVec3) -> Vec<[DVec3; 3]> {
        let p = |x: bool, y: bool, z: bool| DVec3::new(if x { max.x } else { min.x }, if y { max.y } else { min.y }, if z { max.z } else { min.z });
        let quads = [
            [p(false, false, false), p(false, true, false), p(true, true, false), p(true, false, false)],
            [p(false, false, true), p(true, false, true), p(true, true, true), p(false, true, true)],
            [p(false, false, false), p(true, false, false), p(true, false, true), p(false, false, true)],
            [p(false, true, false), p(false, true, true), p(true, true, true), p(true, true, false)],
            [p(false, false, false), p(false, false, true), p(false, true, true), p(false, true, false)],
            [p(true, false, false), p(true, true, false), p(true, true, true), p(true, false, true)],
        ];
        quads.iter().flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]).collect()
    }

    fn body(id: u64, name: &str, tris: Vec<[DVec3; 3]>) -> Body {
        let verts = tris.iter().flatten().copied().collect();
        let bounds = bounds_of(&tris);
        let grid = TriGrid::new(&tris, &bounds);
        Body { id: BodyId(id), name: name.into(), tris, verts, bounds, grid }
    }

    fn set(bodies: Vec<Body>) -> TouchingBodies {
        let mut pairs = Vec::new();
        for i in 0..bodies.len() {
            for k in i + 1..bodies.len() {
                if touch(&bodies[i], &bodies[k]) || touch(&bodies[k], &bodies[i]) {
                    pairs.push((i, k));
                }
            }
        }
        TouchingBodies { bodies, pairs }
    }

    /// A plate set into the opening of a frame (as tasche.step): the frame is
    /// four walls, the plate lies flush against their inner sides.
    fn frame_and_plate() -> TouchingBodies {
        let mut frame = cuboid(DVec3::new(0.0, 0.0, 0.0), DVec3::new(100.0, 2.0, 50.0));
        frame.extend(cuboid(DVec3::new(0.0, 48.0, 0.0), DVec3::new(100.0, 50.0, 50.0)));
        frame.extend(cuboid(DVec3::new(0.0, 2.0, 0.0), DVec3::new(2.0, 48.0, 50.0)));
        frame.extend(cuboid(DVec3::new(98.0, 2.0, 0.0), DVec3::new(100.0, 48.0, 50.0)));
        let plate = cuboid(DVec3::new(2.0, 2.0, 0.0), DVec3::new(98.0, 48.0, 2.0));
        set(vec![body(1, "Body1", frame), body(2, "Body2", plate)])
    }

    #[test]
    fn a_plate_flush_in_a_frame_touches_it() {
        let t = frame_and_plate();
        assert_eq!(t.pairs(), vec![("Body1", "Body2")]);
    }

    #[test]
    fn bodies_apart_do_not_touch() {
        let a = cuboid(DVec3::ZERO, DVec3::splat(10.0));
        let b = cuboid(DVec3::new(10.5, 0.0, 0.0), DVec3::new(20.0, 10.0, 10.0));
        assert!(set(vec![body(1, "A", a), body(2, "B", b)]).is_empty());
    }

    #[test]
    fn a_body_inside_another_touches_it() {
        let a = cuboid(DVec3::ZERO, DVec3::splat(10.0));
        let b = cuboid(DVec3::splat(3.0), DVec3::splat(6.0));
        assert!(!set(vec![body(1, "A", a), body(2, "B", b)]).is_empty());
    }

    /// The plate's path cuts the frame's wall: the cut is in the neighbour;
    /// a cut into the plate itself is not.
    #[test]
    fn a_cut_is_told_by_the_body_it_lies_in() {
        let t = frame_and_plate();
        assert_eq!(t.cut_in_neighbour(BodyId(2), DVec3::new(30.0, 50.0, 50.0)), Some(("Body1", "Body2")));
        assert_eq!(t.cut_in_neighbour(BodyId(2), DVec3::new(30.0, 1.0, 20.0)), Some(("Body1", "Body2")));
        assert_eq!(t.cut_in_neighbour(BodyId(2), DVec3::new(30.0, 20.0, 2.0)), None);
        // From the frame's side: a cut into the plate.
        assert_eq!(t.cut_in_neighbour(BodyId(1), DVec3::new(30.0, 20.0, 1.0)), Some(("Body2", "Body1")));
        // Far from both: no body.
        assert_eq!(t.cut_in_neighbour(BodyId(2), DVec3::new(300.0, 20.0, 1.0)), None);
    }
}

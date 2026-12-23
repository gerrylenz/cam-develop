//! Wrapped features (4-axis simultaneous, accepted 2026-12-09): grooves,
//! pockets and strokes cut into the mantle of a shaft.
//!
//! A floor is a cylindrical face coaxial with a larger cylinder of the same
//! body (the mantle, radius R) whose radius r lies below it by at most
//! [`MAX_DEPTH_MM`]; every neighbour that is no floor of the same radius is
//! a wall meeting it concavely: a plane square to the axis (the end walls)
//! or a plane through the axis (the side walls), rising up to the mantle.
//! A curved wall counts when it is radial (ruled along rays from the axis,
//! as the walls of text wrapped on a shaft, 2026-12-20): unrolled onto the
//! floor radius, its whole outline lies on the floor's outline.
//! Touching floors of one radius form one feature.
//!
//! Feature data in [`CamFeature::wrap`]: axis, radii and the floor outline
//! unrolled to (u, φ); `boundary_polyline` / `inner_boundary_polylines` are
//! the floor's rings in 3D (display).

use std::collections::{BTreeMap, HashMap, HashSet};

use glam::DVec3;

use crate::cad::geometry::{CadBody, CadDocument, CadFace};
use crate::cam::feature::{CamFeature, FeatureDimensions, FeatureKind, WrapGeom};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{FaceId, FeatureId, IdGenerator};

use super::graph::FaceGraph;

/// Deepest cut into a mantle still read as a wrapped feature [mm]
/// (assumption 2026-12-09: deeper is a shaft step or a turned groove).
pub const MAX_DEPTH_MM: f64 = 10.0;

type P = (f64, f64);

#[derive(Clone, Copy)]
struct Axis {
    point: DVec3,
    dir: DVec3,
}

impl Axis {
    fn of(f: &CadFace) -> Option<(Self, f64)> {
        let r = f.cylinder_radius?;
        let d = f.cylinder_axis?.normalize_or_zero();
        (d.length_squared() > 0.5).then_some((Self { point: f.center, dir: d }, r))
    }

    fn same(&self, o: &Axis) -> bool {
        self.dir.cross(o.dir).length() < 1e-6 && self.dist(o.point) < 1e-4
    }

    fn dist(&self, p: DVec3) -> f64 {
        let d = p - self.point;
        (d - self.dir * d.dot(self.dir)).length()
    }

    /// A unit vector square to the axis, as close to world +Z as possible
    /// (else +Y): φ = 0.
    fn e1(&self) -> DVec3 {
        let pick = if self.dir.z.abs() < 0.9 { DVec3::Z } else { DVec3::Y };
        (pick - self.dir * pick.dot(self.dir)).normalize()
    }
}

fn signed_area(r: &[P]) -> f64 {
    let n = r.len();
    (0..n).map(|i| r[i].0 * r[(i + 1) % n].1 - r[(i + 1) % n].0 * r[i].1).sum::<f64>() * 0.5
}

/// A wall of a floor at radius `r` on `axis`: a plane square to the axis or
/// containing it, reaching above the floor.
fn is_wall(w: &CadFace, axis: &Axis, r: f64) -> bool {
    let Some(o) = w.plane_origin else {
        return false;
    };
    let n = w.normal.normalize_or_zero();
    let square = n.cross(axis.dir).length() < 1e-3;
    let through = n.dot(axis.dir).abs() < 1e-3 && (o - axis.point).dot(n).abs() < 1e-3;
    (square || through) && rises_above(w, axis, r)
}

/// A face that may be a radial wall of a floor at radius `r`: no cylinder,
/// reaching above the floor (the radial test needs the face outlines, see
/// [`radial_on_floor`]). Planes count too: a short piece of a radial wall
/// is read as a plane on import.
fn curved_wall(w: &CadFace, axis: &Axis, r: f64) -> bool {
    w.cylinder_radius.is_none() && rises_above(w, axis, r)
}

/// The face reaches more than 0.05 mm above the radius `r`.
fn rises_above(w: &CadFace, axis: &Axis, r: f64) -> bool {
    let Some(b) = w.bounding_box else {
        return false;
    };
    let far = (0..8)
        .map(|i| {
            let c = DVec3::new(
                if i & 1 == 0 { b.min.x } else { b.max.x },
                if i & 2 == 0 { b.min.y } else { b.max.y },
                if i & 4 == 0 { b.min.z } else { b.max.z },
            );
            axis.dist(c)
        })
        .fold(0.0, f64::max);
    far > r + 0.05
}

/// A radial wall stands on the floor's outline: every point of its outline,
/// taken along its ray from the axis down to the floor radius `r`, lies on
/// the floor's outline (`floor`: its rings) within `tol` (arc length at `r`).
fn radial_on_floor(axis: &Axis, r: f64, wall: &[DVec3], floor: &[Vec<DVec3>], tol: f64) -> bool {
    let tau = std::f64::consts::TAU;
    let e1 = axis.e1();
    let e2 = axis.dir.cross(e1);
    let at = |p: &DVec3| {
        let d = *p - axis.point;
        (d.dot(axis.dir), d.dot(e2).atan2(d.dot(e1)))
    };
    let segs: Vec<(P, P)> = floor
        .iter()
        .flat_map(|ring| {
            let uv: Vec<P> = ring.iter().map(at).collect();
            let n = uv.len();
            (0..n).map(move |i| (uv[i], uv[(i + 1) % n]))
        })
        .collect();
    if segs.is_empty() || wall.is_empty() {
        return false;
    }
    wall.iter().all(|p| {
        let q = at(p);
        segs.iter().any(|&(a, b)| {
            // In arc length at r, the point's φ moved into a's turn, b's φ
            // continued from a.
            let pa = (q.1 + ((a.1 - q.1) / tau).round() * tau) * r;
            let pb = (b.1 + ((a.1 - b.1) / tau).round() * tau) * r;
            let (ax, ay, bx, by) = (a.0, a.1 * r, b.0, pb);
            let (dx, dy) = (bx - ax, by - ay);
            let l2 = dx * dx + dy * dy;
            let t = if l2 > 1e-18 { (((q.0 - ax) * dx + (pa - ay) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
            (q.0 - ax - t * dx).hypot(pa - ay - t * dy) <= tol
        })
    })
}

/// The wall's normal points to the floor (into the groove): the floor
/// points nearest to the wall's plane — on the wall's side of the axis for
/// a plane through it — lie in front of it.
fn faces_floor(w: &CadFace, axis: &Axis, floor: &[DVec3]) -> bool {
    let Some(o) = w.plane_origin else {
        return false;
    };
    let n = w.normal.normalize_or_zero();
    let side = {
        let d = w.center - axis.point;
        d - axis.dir * d.dot(axis.dir)
    };
    let through = n.dot(axis.dir).abs() < 1e-3;
    floor
        .iter()
        .filter(|p| !through || (**p - axis.point).dot(side) > 0.0)
        .map(|p| (*p - o).dot(n))
        .filter(|d| d.abs() > 1e-3)
        .min_by(|a, b| a.abs().partial_cmp(&b.abs()).unwrap_or(std::cmp::Ordering::Equal))
        .is_some_and(|d| d > 0.0)
}

/// Wrapped features of every body.
pub fn recognize_wrapped(doc: &CadDocument, ids: &mut IdGenerator, graphs: &[FaceGraph]) -> Vec<CamFeature> {
    let mut out = Vec::new();
    for (body, g) in doc.bodies.iter().zip(graphs) {
        out.extend(recognize_body(body, g, ids));
    }
    out
}

fn recognize_body(body: &CadBody, g: &FaceGraph, ids: &mut IdGenerator) -> Vec<CamFeature> {
    let cyl: Vec<(&CadFace, Axis, f64)> =
        body.faces.iter().filter_map(|f| Axis::of(f).map(|(a, r)| (f, a, r))).collect();
    if cyl.len() < 2 {
        return Vec::new();
    }
    let by_id: HashMap<FaceId, &CadFace> = body.faces.iter().map(|f| (f.id, f)).collect();
    // Floors: below a coaxial mantle, all other neighbours walls.
    let mut cands: Vec<(&CadFace, Axis, f64, f64, Vec<FaceId>)> = Vec::new();
    for &(f, axis, r) in &cyl {
        let Some(outer) = cyl.iter().filter(|c| c.1.same(&axis)).map(|c| c.2).reduce(f64::max) else {
            continue;
        };
        if !(0.05..=MAX_DEPTH_MM + 1e-6).contains(&(outer - r)) {
            continue;
        }
        let Some(nb) = g.neighbors.get(&f.id) else {
            continue;
        };
        let mut walls = Vec::new();
        let ok = !nb.is_empty()
            && nb.iter().all(|id| {
                by_id.get(id).is_some_and(|w| {
                    let same_floor = Axis::of(w).is_some_and(|(a, rw)| a.same(&axis) && (rw - r).abs() < 1e-6);
                    if !same_floor && (is_wall(w, &axis, r) || curved_wall(w, &axis, r)) {
                        walls.push(*id);
                        return true;
                    }
                    same_floor
                })
            });
        if ok {
            cands.push((f, axis, r, outer, walls));
        }
    }
    if cands.is_empty() {
        return Vec::new();
    }
    let Ok(wires) = crate::cad::topology_query::body_face_wires(body, super::wire_poly::DEFAULT_CHORD_TOL_MM) else {
        return Vec::new();
    };
    // Each wall faces the floor (the groove side): the face graph's
    // convexity is not reliable on curved faces, the floor's own outline is.
    // Any other wall instead stands radially on the floor's outline — on
    // the outlines of all floors of that radius, as a floor across the
    // cylinder's seam is two faces under one wall.
    let radial_tol = (4.0 * super::wire_poly::DEFAULT_CHORD_TOL_MM).max(0.05);
    let rings_of = |f: &CadFace| -> Vec<Vec<DVec3>> {
        wires.get(&f.local_index).map(|(o, inner)| std::iter::once(o).chain(inner.iter()).cloned().collect()).unwrap_or_default()
    };
    let all_rings: Vec<(Axis, f64, Vec<Vec<DVec3>>)> = cands.iter().map(|(f, a, r, _, _)| (*a, *r, rings_of(f))).collect();
    let floors: Vec<(&CadFace, Axis, f64, f64)> = cands
        .into_iter()
        .filter(|(f, axis, r, _, walls)| {
            let Some((o, inner)) = wires.get(&f.local_index) else {
                return false;
            };
            let rings: Vec<Vec<DVec3>> = all_rings
                .iter()
                .filter(|(a, rr, _)| a.same(axis) && (rr - r).abs() < 1e-6)
                .flat_map(|(_, _, rs)| rs.iter().cloned())
                .collect();
            let pts: Vec<DVec3> = std::iter::once(o).chain(inner.iter()).flatten().copied().collect();
            walls.iter().all(|id| {
                by_id.get(id).is_some_and(|w| {
                    if is_wall(w, axis, *r) {
                        return faces_floor(w, axis, &pts);
                    }
                    wires.get(&w.local_index).is_some_and(|(wo, wi)| {
                        let wall: Vec<DVec3> = std::iter::once(wo).chain(wi.iter()).flatten().copied().collect();
                        radial_on_floor(axis, *r, &wall, &rings, radial_tol)
                    })
                })
            })
        })
        .map(|(f, a, r, o, _)| (f, a, r, o))
        .collect();
    if floors.is_empty() {
        return Vec::new();
    }
    // Touching floors of one radius: one feature (union-find).
    let idx: HashMap<FaceId, usize> = floors.iter().enumerate().map(|(i, f)| (f.0.id, i)).collect();
    let mut parent: Vec<usize> = (0..floors.len()).collect();
    fn root(p: &mut [usize], mut i: usize) -> usize {
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    for (i, f) in floors.iter().enumerate() {
        for nb in g.neighbors.get(&f.0.id).into_iter().flatten() {
            if let Some(&j) = idx.get(nb) {
                let (a, b) = (root(&mut parent, i), root(&mut parent, j));
                parent[a] = b;
            }
        }
    }
    let mut sets: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..floors.len() {
        let r = root(&mut parent, i);
        sets.entry(r).or_default().push(i);
    }
    let mut out = Vec::new();
    for members in sets.values() {
        let (_, axis, r, outer) = floors[members[0]];
        let fs: Vec<&CadFace> = members.iter().map(|&i| floors[i].0).collect();
        if let Some(f) = feature(body, g, &by_id, &wires, &fs, axis, r, outer, ids) {
            out.push(f);
        }
    }
    out
}

/// Unrolled (u, φ) of a ring, φ continued from point to point.
fn unroll(axis: &Axis, e1: DVec3, e2: DVec3, ring: &[DVec3]) -> Vec<P> {
    let tau = std::f64::consts::TAU;
    let mut out: Vec<P> = Vec::with_capacity(ring.len());
    let mut last: Option<f64> = None;
    for p in ring {
        let d = *p - axis.point;
        let u = d.dot(axis.dir);
        let mut phi = d.dot(e2).atan2(d.dot(e1));
        if let Some(l) = last {
            phi += ((l - phi) / tau).round() * tau;
        }
        last = Some(phi);
        out.push((u, phi));
    }
    if out.len() > 1 {
        let (a, b) = (out[0], out[out.len() - 1]);
        if (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9 {
            out.pop();
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn feature(
    body: &CadBody,
    g: &FaceGraph,
    by_id: &HashMap<FaceId, &CadFace>,
    wires: &HashMap<u32, (Vec<DVec3>, Vec<Vec<DVec3>>)>,
    fs: &[&CadFace],
    axis: Axis,
    r: f64,
    outer: f64,
    ids: &mut IdGenerator,
) -> Option<CamFeature> {
    let tau = std::f64::consts::TAU;
    let e1 = axis.e1();
    let e2 = axis.dir.cross(e1);
    // Rings of every floor face, unrolled; a ring whose φ does not come back
    // to its start runs once round the shaft (a full face without seam).
    let mut rings: Vec<Vec<P>> = Vec::new();
    let mut rings3: Vec<Vec<DVec3>> = Vec::new();
    let mut full_round = false;
    for f in fs {
        let (o, inner) = wires.get(&f.local_index)?;
        for ring in std::iter::once(o).chain(inner.iter()) {
            let uv = unroll(&axis, e1, e2, ring);
            if uv.len() < 3 {
                continue;
            }
            let span = uv.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max)
                - uv.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            if span > tau - 1e-3 {
                full_round = true;
            }
            rings.push(uv);
            rings3.push(ring.clone());
        }
    }
    if rings.is_empty() {
        return None;
    }
    // A closed φ for a feature that does not go round: shift each ring (and
    // so each face's outline) into one turn starting at the widest gap.
    if !full_round {
        let mut phis: Vec<f64> = rings.iter().flatten().map(|p| p.1.rem_euclid(tau)).collect();
        phis.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let n = phis.len();
        let (gap, at) = (0..n)
            .map(|i| {
                let next = if i + 1 < n { phis[i + 1] } else { phis[0] + tau };
                (next - phis[i], 0.5 * (phis[i] + next))
            })
            .fold((f64::NEG_INFINITY, 0.0), |a, b| if b.0 > a.0 { b } else { a });
        if gap <= 1e-6 {
            return None;
        }
        for ring in &mut rings {
            let c = ring.iter().map(|p| p.1).sum::<f64>() / ring.len() as f64;
            let k = ((at + 0.5 * tau - c) / tau).round();
            for p in ring.iter_mut() {
                p.1 += k * tau;
            }
        }
    }
    // Union of the faces' outlines (Clipper, positive fill: each face's
    // outer ring counter-clockwise first).
    let mut all: Vec<Vec<P>> = Vec::new();
    for ring in &rings {
        let mut r2 = ring.clone();
        // Orientation per face: the largest ring of a face is its outer.
        if signed_area(&r2) < 0.0 {
            r2.reverse();
        }
        all.push(r2);
    }
    // Holes: rings inside another ring are reversed back.
    let inside = |p: P, ring: &[P]| {
        let mut c = false;
        let n = ring.len();
        for i in 0..n {
            let (a, b) = (ring[i], ring[(i + 1) % n]);
            if (a.1 > p.1) != (b.1 > p.1) && p.0 < a.0 + (p.1 - a.1) * (b.0 - a.0) / (b.1 - a.1) {
                c = !c;
            }
        }
        c
    };
    let snapshot = all.clone();
    for (i, ring) in all.iter_mut().enumerate() {
        let probe = ring[0];
        let depth = snapshot
            .iter()
            .enumerate()
            .filter(|(j, o)| *j != i && signed_area(o).abs() > signed_area(ring).abs() && inside(probe, o))
            .count();
        if depth % 2 == 1 {
            ring.reverse();
        }
    }
    let merged: Vec<Vec<P>> = crate::cam::toolpath_gen::adaptive::offset(&all, 0.0, true)
        .into_iter()
        .filter(|x| x.len() >= 3 && signed_area(x).abs() > 1e-6)
        .collect();
    if merged.is_empty() {
        return None;
    }
    let u0 = merged.iter().flatten().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let u1 = merged.iter().flatten().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let p0 = merged.iter().flatten().map(|p| p.1).fold(f64::INFINITY, f64::min);
    let p1 = merged.iter().flatten().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
    let depth = outer - r;
    let length = u1 - u0;
    let arc = if full_round { tau } else { p1 - p0 };
    let mid_phi = if full_round { 0.0 } else { 0.5 * (p0 + p1) };
    let radial = e1 * mid_phi.cos() + e2 * mid_phi.sin();
    let um = 0.5 * (u0 + u1);
    let position = axis.point + axis.dir * um + radial * outer;
    // Walls: every neighbour that is no floor.
    let fl: HashSet<FaceId> = fs.iter().map(|f| f.id).collect();
    let mut face_ids: Vec<FaceId> = fs.iter().map(|f| f.id).collect();
    for f in fs {
        for id in g.neighbors.get(&f.id).into_iter().flatten() {
            if !fl.contains(id) && by_id.contains_key(id) {
                face_ids.push(*id);
            }
        }
    }
    face_ids.sort_by_key(|x| x.0);
    face_ids.dedup();
    let bounds = {
        let mut lo = DVec3::splat(f64::INFINITY);
        let mut hi = DVec3::splat(f64::NEG_INFINITY);
        for id in &face_ids {
            if let Some(b) = by_id.get(id).and_then(|f| f.bounding_box) {
                lo = lo.min(b.min);
                hi = hi.max(b.max);
            }
        }
        (lo.x.is_finite()).then_some(Aabb { min: lo, max: hi })
    };
    let mut f = CamFeature::pocket(
        FeatureId(ids.next()),
        "Abgewickelt",
        body.id,
        fs[0].id,
        position,
        radial,
        length,
        arc * r,
        depth,
        bounds,
        0.85,
    );
    f.kind = FeatureKind::Wrapped;
    f.dimensions = FeatureDimensions { primary: length, secondary: arc * r, depth };
    f.name = if full_round {
        t!(
            "recognition.wrapped_ring",
            length = format!("{length:.1}"),
            depth = format!("{depth:.1}"),
            d = format!("{:.1}", 2.0 * outer)
        )
        .to_string()
    } else {
        t!(
            "recognition.wrapped",
            length = format!("{length:.1}"),
            arc = format!("{:.0}", arc.to_degrees()),
            depth = format!("{depth:.1}"),
            d = format!("{:.1}", 2.0 * outer)
        )
        .to_string()
    };
    f.face_ids = face_ids;
    f.boundary_polyline = rings3[0].clone();
    f.inner_boundary_polylines = rings3;
    f.wrap = Some(WrapGeom {
        axis_point: axis.point,
        axis_dir: axis.dir,
        e1,
        floor_radius: r,
        outer_radius: outer,
        full_round,
        rings: merged,
        mantle: None,
        profile: None,
        flanks: false,
        flank_deg: None,
    });
    Some(f)
}

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::feature::FeatureKind;
    use crate::cam::feature_recognition::recognize_features;
    use crate::scene::object_id::IdGenerator;

    /// testdata/wrap_cylinder.step (scripts/gen_wrap_cylinder_step.rs):
    /// shaft Ø50 along X with a ring groove (x −35…−30, 2 deep), a pocket
    /// (x −10…10, 1.5 deep, 120°) and a stroke (x 25…28, 1 deep, 200°).
    #[test]
    fn grooves_pockets_and_strokes_in_a_shaft_are_wrapped() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/wrap_cylinder.step");
        let (mut doc, _) = StepImporter::new(OcctKernel::new()).import(&path, 0.2).expect("import");
        let mut ids = IdGenerator::new();
        let report = recognize_features(&mut doc, &mut ids).unwrap();
        let wrapped: Vec<_> = report.features.iter().filter(|f| f.kind == FeatureKind::Wrapped).collect();
        let summary = report.summary();
        assert_eq!(wrapped.len(), 3, "{summary}");
        let find = |u: f64| {
            wrapped
                .iter()
                .find(|f| {
                    let w = f.wrap.as_ref().unwrap();
                    let us: Vec<f64> = w.rings.iter().flatten().map(|p| p.0 + w.axis_point.dot(w.axis_dir)).collect();
                    us.iter().cloned().fold(f64::INFINITY, f64::min) <= u && u <= us.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
                })
                .unwrap_or_else(|| panic!("nothing at x {u}: {summary}"))
        };
        let ring = find(-32.5).wrap.clone().unwrap();
        assert!(ring.full_round && (ring.floor_radius - 23.0).abs() < 1e-6 && (ring.outer_radius - 25.0).abs() < 1e-6);
        let pocket = find(0.0);
        let w = pocket.wrap.as_ref().unwrap();
        assert!(!w.full_round && (w.floor_radius - 23.5).abs() < 1e-6, "{w:?}");
        assert!((pocket.dimensions.primary - 20.0).abs() < 0.05, "{:?}", pocket.dimensions);
        let arc = pocket.dimensions.secondary / w.floor_radius;
        assert!((arc.to_degrees() - 120.0).abs() < 0.5, "{}", arc.to_degrees());
        let stroke = find(26.5);
        let w = stroke.wrap.as_ref().unwrap();
        assert!(!w.full_round && (w.floor_radius - 24.0).abs() < 1e-6);
        let arc = stroke.dimensions.secondary / w.floor_radius;
        assert!((arc.to_degrees() - 200.0).abs() < 0.5, "{}", arc.to_degrees());
        assert_eq!(w.rings.len(), 1, "one outline across the seam: {:?}", w.rings);
    }
    /// Recognised → wrapped path → G-code (A words, inverse time) that
    /// reads back to the same points, for all three features.
    #[test]
    fn wrapped_features_of_the_shaft_export_as_4_axis_code() {
        use crate::cam::export_fidelity::{PreparedExport, RotaryExport};
        use crate::cam::machine_kinematics::RotaryAxisName;
        use crate::cam::toolpath::{MotionType, Toolpath};
        use crate::cam::wrap::{WrapAxis, WrapCut, wrap_toolpath};
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/wrap_cylinder.step");
        let (mut doc, _) = StepImporter::new(OcctKernel::new()).import(&path, 0.2).expect("import");
        let mut ids = IdGenerator::new();
        let report = recognize_features(&mut doc, &mut ids).unwrap();
        let cut = WrapCut {
            tool_radius: 1.0,
            stepover: 0.8,
            stepdown: 0.5,
            top_radius: 0.0,
            clear_radius: 0.0,
            safe: 5.0,
            feed: 600.0,
            plunge_feed: 200.0,
            ramp_slope: 0.1,
            chord_tol: 0.002,
            phi_window: None,
        };
        let mut n = 0;
        for f in report.features.iter().filter(|f| f.kind == FeatureKind::Wrapped) {
            let g = f.wrap.as_ref().unwrap();
            let w = WrapAxis::new(g.axis_point, g.axis_dir, glam::DVec3::Z).unwrap();
            let mut pts = wrap_toolpath(g, &w, &cut, None).unwrap_or_else(|e| panic!("{}: {e:?}", f.name));
            for p in pts.iter_mut().filter(|p| p.motion == MotionType::Feed) {
                p.spindle_rpm = Some(10000.0);
            }
            let tp = Toolpath::new(crate::scene::object_id::ToolpathId(1), "wrap", pts);
            let rot = RotaryExport {
                name: RotaryAxisName::A,
                axis_machine: g.axis_dir,
                center_wcs: g.axis_point,
                reversed: false,
            };
            let mut prep = PreparedExport::prepare_ex(&tp, &crate::cam::wcs::WcsFrame::default(), Some(rot)).unwrap();
            prep.validate_roundtrip().unwrap_or_else(|e| panic!("{}: {e}", f.name));
            let text = prep.format_gcode();
            assert!(text.contains("G93\n") && text.contains(" A"), "{}", f.name);
            // Every block: the tip on top of the axis (machine Y = 0, Z ≥ floor).
            for p in prep.wcs_points() {
                assert!(p.position.y.abs() < 1e-3 && p.position.z >= g.floor_radius - 1e-3, "{}: {:?}", f.name, p.position);
            }
            n += 1;
        }
        assert_eq!(n, 3);
    }

    /// testdata/rundstab_example_helix.step (scripts/gen_helix_text_step.rs):
    /// "example" 1 mm deep round a Ø40 bar on a helix, its walls curved but
    /// radial: every character a wrapped feature (floor r 19 under the
    /// mantle r 20), the holes of e, a, p, e kept, each cut by the wrapped
    /// path.
    #[test]
    fn text_wrapped_round_a_bar_is_recognised() {
        use crate::cam::wrap::{WrapAxis, WrapCut, wrap_toolpath};
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/rundstab_example_helix.step");
        let (mut doc, _) = StepImporter::new(OcctKernel::new()).import(&path, 0.2).expect("import");
        let mut ids = IdGenerator::new();
        let report = recognize_features(&mut doc, &mut ids).unwrap();
        let summary = report.summary();
        let mut wrapped: Vec<_> = report.features.iter().filter(|f| f.kind == FeatureKind::Wrapped).collect();
        assert_eq!(wrapped.len(), 7, "{summary}");
        // Round the bar from +Y towards +Z, the text centred on +Y.
        let u = |f: &&crate::cam::feature::CamFeature| f.position.z.atan2(f.position.y);
        wrapped.sort_by(|a, b| u(a).partial_cmp(&u(b)).unwrap());
        let rings: Vec<usize> = wrapped.iter().map(|f| f.wrap.as_ref().unwrap().rings.len()).collect();
        // e x a m p l e (the "l" across the cylinder's seam: two floor faces).
        assert_eq!(rings, [2, 1, 2, 1, 2, 1, 2], "{summary}");
        let cut = WrapCut {
            tool_radius: 0.5,
            stepover: 0.4,
            stepdown: 0.5,
            top_radius: 0.0,
            clear_radius: 0.0,
            safe: 5.0,
            feed: 600.0,
            plunge_feed: 200.0,
            ramp_slope: 0.1,
            chord_tol: 0.01,
            phi_window: None,
        };
        for f in &wrapped {
            let w = f.wrap.as_ref().unwrap();
            assert!((w.floor_radius - 19.0).abs() < 1e-6 && (w.outer_radius - 20.0).abs() < 1e-6, "{}: {w:?}", f.name);
            assert!(!w.full_round, "{}", f.name);
            let axis = WrapAxis::new(w.axis_point, w.axis_dir, glam::DVec3::Z).unwrap();
            let pts = wrap_toolpath(w, &axis, &cut, None).unwrap_or_else(|e| panic!("{}: {e:?}", f.name));
            assert!(pts.len() > 10, "{}", f.name);
        }
    }
}

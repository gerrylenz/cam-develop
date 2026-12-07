//! Phase 13.20 — exact cylinder ↔ AABB narrow phase for prismatic machine tables.
//!
//! `Clear` is returned only when the Euclidean distance is proven strictly above
//! the contact tolerance. A sampled axis test is not a proof. Anything that
//! cannot be decided inside the numeric band is `Unknown` (caller must use OCCT
//! or reject the freigabe). Fixtures and non-box solids are not eligible.

use crate::cam::rest_machining::obstacles::{
    CadObstacleGeometry, GeometryQuality, ObstacleKind, point_outside_envelope,
};
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;

/// Off-axis component (squared sum) at or below this snaps to a world axis.
/// Angle is about 1e-12 rad. Larger tilts use the general proof, not the snap.
pub const AXIS_ALIGN_SNAP_RAD_SQ: f64 = 1e-24;

/// Floor of the closed-form uncertainty band, millimetres.
/// Above double rounding at metre scale, below machining tolerances (≥ 1e-4 mm).
pub const CLOSED_FORM_ABS_ERR_MM: f64 = 1e-8;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AnalyticKind {
    Hit,
    Clear,
    Unknown,
}

#[derive(Debug, Clone, Copy)]
pub struct AnalyticVerdict {
    pub kind: AnalyticKind,
    /// Separation when it was computed. Lower bounds are marked `distance_exact = false`.
    pub distance_mm: Option<f64>,
    pub distance_exact: bool,
    pub reason: &'static str,
}

impl AnalyticVerdict {
    fn hit(distance_mm: f64, exact: bool, reason: &'static str) -> Self {
        Self {
            kind: AnalyticKind::Hit,
            distance_mm: Some(distance_mm.max(0.0)),
            distance_exact: exact,
            reason,
        }
    }

    fn clear(distance_mm: f64, exact: bool, reason: &'static str) -> Self {
        Self {
            kind: AnalyticKind::Clear,
            distance_mm: Some(distance_mm.max(0.0)),
            distance_exact: exact,
            reason,
        }
    }

    fn unknown(reason: &'static str) -> Self {
        Self {
            kind: AnalyticKind::Unknown,
            distance_mm: None,
            distance_exact: false,
            reason,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum EnvelopeContainment {
    /// Every pose of the linear fixed-axis cylinder lies in the envelope.
    Inside,
    /// An endpoint of the centerline leaves the shrunk envelope.
    Outside { tip: DVec3 },
    /// Preconditions failed. Must not be treated as Inside.
    Unknown(&'static str),
}

fn finite3(p: DVec3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

fn comp(p: DVec3, i: usize) -> f64 {
    match i {
        0 => p.x,
        1 => p.y,
        _ => p.z,
    }
}

fn set_comp(p: &mut DVec3, i: usize, v: f64) {
    match i {
        0 => p.x = v,
        1 => p.y = v,
        _ => p.z = v,
    }
}

fn abs_max(p: DVec3) -> f64 {
    p.x.abs().max(p.y.abs()).max(p.z.abs())
}

pub fn numeric_abs_err_mm(scale: f64) -> f64 {
    (1e-12 * scale.abs()).max(CLOSED_FORM_ABS_ERR_MM)
}

fn bounds_ok(bb: &Aabb) -> bool {
    finite3(bb.min)
        && finite3(bb.max)
        && bb.min.x <= bb.max.x
        && bb.min.y <= bb.max.y
        && bb.min.z <= bb.max.z
}

/// World-axis index when `axis` is a unit (or non-zero) direction within the snap.
pub fn aligned_world_axis(axis: DVec3) -> Option<usize> {
    let n = axis.length();
    if !(n > 1e-15) || !axis.x.is_finite() || !axis.y.is_finite() || !axis.z.is_finite() {
        return None;
    }
    let u = axis / n;
    let a = [u.x.abs(), u.y.abs(), u.z.abs()];
    let mut best = 0usize;
    if a[1] > a[best] {
        best = 1;
    }
    if a[2] > a[best] {
        best = 2;
    }
    let mut off = 0.0;
    for i in 0..3 {
        if i != best {
            off += a[i] * a[i];
        }
    }
    if off <= AXIS_ALIGN_SNAP_RAD_SQ && a[best] > 0.5 {
        Some(best)
    } else {
        None
    }
}

/// Exact distance from a point to a solid finite right circular cylinder.
/// Zero when the point is inside or on the boundary.
pub fn point_cylinder_distance(
    point: DVec3,
    origin: DVec3,
    axis_unit: DVec3,
    height: f64,
    radius: f64,
) -> f64 {
    let w = point - origin;
    let t = w.dot(axis_unit);
    let rho = (w - axis_unit * t).length();
    if t < 0.0 {
        let axial = -t;
        if rho <= radius {
            return axial;
        }
        let dr = rho - radius;
        return (axial * axial + dr * dr).sqrt();
    }
    if t > height {
        let axial = t - height;
        if rho <= radius {
            return axial;
        }
        let dr = rho - radius;
        return (axial * axial + dr * dr).sqrt();
    }
    if rho <= radius { 0.0 } else { rho - radius }
}

fn point_aabb_distance(p: DVec3, bb: &Aabb) -> f64 {
    let dx = (bb.min.x - p.x).max(p.x - bb.max.x).max(0.0);
    let dy = (bb.min.y - p.y).max(p.y - bb.max.y).max(0.0);
    let dz = (bb.min.z - p.z).max(p.z - bb.max.z).max(0.0);
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn clip_range(origin: f64, delta: f64, min: f64, max: f64, t0: &mut f64, t1: &mut f64) -> bool {
    if delta.abs() < 1e-18 {
        return origin >= min && origin <= max;
    }
    let (a, b) = {
        let inv = 1.0 / delta;
        let mut lo = (min - origin) * inv;
        let mut hi = (max - origin) * inv;
        if lo > hi {
            std::mem::swap(&mut lo, &mut hi);
        }
        (lo, hi)
    };
    *t0 = t0.max(a);
    *t1 = t1.min(b);
    *t0 <= *t1
}

/// Distance from segment `p0→p1` to an axis-aligned rectangle on a constant coordinate.
/// `None` when the segment's projection misses the rectangle (boundary is handled by edges).
fn segment_face_distance(
    p0: DVec3,
    p1: DVec3,
    axis: usize,
    plane: f64,
    u_axis: usize,
    u0: f64,
    u1: f64,
    v_axis: usize,
    v0: f64,
    v1: f64,
) -> Option<f64> {
    let d = p1 - p0;
    let mut t0 = 0.0;
    let mut t1 = 1.0;
    if !clip_range(comp(p0, u_axis), comp(d, u_axis), u0, u1, &mut t0, &mut t1) {
        return None;
    }
    if !clip_range(comp(p0, v_axis), comp(d, v_axis), v0, v1, &mut t0, &mut t1) {
        return None;
    }
    let z0 = comp(p0, axis) + comp(d, axis) * t0;
    let z1 = comp(p0, axis) + comp(d, axis) * t1;
    if (z0 - plane) * (z1 - plane) <= 0.0 {
        return Some(0.0);
    }
    Some((z0 - plane).abs().min((z1 - plane).abs()))
}

fn segment_segment_distance(p0: DVec3, p1: DVec3, q0: DVec3, q1: DVec3) -> f64 {
    let d1 = p1 - p0;
    let d2 = q1 - q0;
    let r = p0 - q0;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);
    let eps = 1e-18;
    let (s, t) = if a <= eps && e <= eps {
        (0.0, 0.0)
    } else if a <= eps {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(r);
        if e <= eps {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s = if denom.abs() > eps {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    (p0 + d1 * s - (q0 + d2 * t)).length()
}

fn segment_intersects_aabb(p0: DVec3, p1: DVec3, bb: &Aabb) -> bool {
    let d = p1 - p0;
    let mut t0 = 0.0;
    let mut t1 = 1.0;
    for i in 0..3 {
        if !clip_range(
            comp(p0, i),
            comp(d, i),
            comp(bb.min, i),
            comp(bb.max, i),
            &mut t0,
            &mut t1,
        ) {
            return false;
        }
    }
    true
}

/// Exact distance from a segment to an AABB. Zero iff they intersect.
pub fn segment_aabb_distance(p0: DVec3, p1: DVec3, bb: &Aabb) -> f64 {
    if segment_intersects_aabb(p0, p1, bb) {
        return 0.0;
    }
    let mut best = point_aabb_distance(p0, bb).min(point_aabb_distance(p1, bb));
    let xs = [bb.min.x, bb.max.x];
    let ys = [bb.min.y, bb.max.y];
    let zs = [bb.min.z, bb.max.z];
    for &y in &ys {
        for &z in &zs {
            best = best.min(segment_segment_distance(
                p0,
                p1,
                DVec3::new(bb.min.x, y, z),
                DVec3::new(bb.max.x, y, z),
            ));
        }
    }
    for &x in &xs {
        for &z in &zs {
            best = best.min(segment_segment_distance(
                p0,
                p1,
                DVec3::new(x, bb.min.y, z),
                DVec3::new(x, bb.max.y, z),
            ));
        }
    }
    for &x in &xs {
        for &y in &ys {
            best = best.min(segment_segment_distance(
                p0,
                p1,
                DVec3::new(x, y, bb.min.z),
                DVec3::new(x, y, bb.max.z),
            ));
        }
    }
    let faces = [
        (2, bb.min.z, 0, bb.min.x, bb.max.x, 1, bb.min.y, bb.max.y),
        (2, bb.max.z, 0, bb.min.x, bb.max.x, 1, bb.min.y, bb.max.y),
        (1, bb.min.y, 0, bb.min.x, bb.max.x, 2, bb.min.z, bb.max.z),
        (1, bb.max.y, 0, bb.min.x, bb.max.x, 2, bb.min.z, bb.max.z),
        (0, bb.min.x, 1, bb.min.y, bb.max.y, 2, bb.min.z, bb.max.z),
        (0, bb.max.x, 1, bb.min.y, bb.max.y, 2, bb.min.z, bb.max.z),
    ];
    for (axis, plane, u, u0, u1, v, v0, v1) in faces {
        if let Some(d) = segment_face_distance(p0, p1, axis, plane, u, u0, u1, v, v0, v1) {
            best = best.min(d);
        }
    }
    best
}

fn point_rect_distance(px: f64, py: f64, xmin: f64, xmax: f64, ymin: f64, ymax: f64) -> f64 {
    let dx = (xmin - px).max(px - xmax).max(0.0);
    let dy = (ymin - py).max(py - ymax).max(0.0);
    (dx * dx + dy * dy).sqrt()
}

fn interval_gap(a0: f64, a1: f64, b0: f64, b1: f64) -> f64 {
    if a1 < b0 {
        b0 - a1
    } else if b1 < a0 {
        a0 - b1
    } else {
        0.0
    }
}

/// Exact cylinder↔AABB distance when the axis is parallel to a world axis.
/// `None` if the axis is not inside the snap tolerance.
pub fn axis_aligned_cylinder_distance(
    origin: DVec3,
    axis: DVec3,
    height: f64,
    radius: f64,
    bb: &Aabb,
) -> Option<f64> {
    let idx = aligned_world_axis(axis)?;
    let n = axis.length();
    let sign = comp(axis / n, idx).signum();
    // Permute so the cylinder axis is local Z.
    let perm = |p: DVec3| match idx {
        0 => DVec3::new(p.y, p.z, p.x),
        1 => DVec3::new(p.z, p.x, p.y),
        _ => p,
    };
    let o = perm(origin);
    let b0 = perm(bb.min);
    let b1 = perm(bb.max);
    let z0 = o.z;
    let z1 = o.z + sign * height;
    let radial = (point_rect_distance(
        o.x,
        o.y,
        b0.x.min(b1.x),
        b0.x.max(b1.x),
        b0.y.min(b1.y),
        b0.y.max(b1.y),
    ) - radius)
        .max(0.0);
    let axial = interval_gap(z0.min(z1), z0.max(z1), b0.z.min(b1.z), b0.z.max(b1.z));
    Some((radial * radial + axial * axial).sqrt())
}

fn from_exact(dist: f64, tol: f64, err: f64, reason: &'static str) -> AnalyticVerdict {
    if dist + err <= tol {
        AnalyticVerdict::hit(dist, true, reason)
    } else if dist - err > tol {
        AnalyticVerdict::clear(dist, true, reason)
    } else {
        AnalyticVerdict::unknown("Abstand liegt in der numerischen Unsicherheit um die Toleranz")
    }
}

struct BbCell {
    bb: Aabb,
    lower: f64,
}

fn half_diag(bb: &Aabb) -> f64 {
    let s = bb.max - bb.min;
    0.5 * (s.x * s.x + s.y * s.y + s.z * s.z).sqrt()
}

/// General orientations: capsule bound, then 1-Lipschitz branch-and-bound.
/// `Clear` only when every sub-box is proven farther than `tol`.
fn decide_general(
    origin: DVec3,
    axis: DVec3,
    height: f64,
    radius: f64,
    bb: &Aabb,
    tol: f64,
    err: f64,
) -> AnalyticVerdict {
    let end = origin + axis * height;
    if segment_intersects_aabb(origin, end, bb) {
        return AnalyticVerdict::hit(0.0, true, "Zylinderachse schneidet den Quader");
    }
    let d_seg = segment_aabb_distance(origin, end, bb);
    // Cylinder ⊂ capsule of radius R around the axis segment.
    if d_seg - radius > tol + err {
        return AnalyticVerdict::clear(
            d_seg - radius,
            false,
            "Kapsel um die Achse liegt außerhalb der Toleranz",
        );
    }
    for corner in aabb_corners(bb) {
        let d = point_cylinder_distance(corner, origin, axis, height, radius);
        if d + err <= tol {
            return AnalyticVerdict::hit(
                d,
                true,
                "Quaderecke liegt im Toleranzbereich des Zylinders",
            );
        }
    }
    let mut cells = vec![BbCell {
        bb: *bb,
        lower: 0.0,
    }];
    let mut steps = 0u32;
    while !cells.is_empty() && steps < 160 {
        let mut best_i = 0usize;
        for i in 1..cells.len() {
            if cells[i].lower < cells[best_i].lower {
                best_i = i;
            }
        }
        let cell = cells.swap_remove(best_i);
        steps += 1;
        let center = cell.bb.center();
        let d = point_cylinder_distance(center, origin, axis, height, radius);
        if d + err <= tol {
            return AnalyticVerdict::hit(
                d,
                true,
                "Punkt im Quader liegt im Toleranzbereich des Zylinders",
            );
        }
        let rho = half_diag(&cell.bb);
        // dist is 1-Lipschitz, so the cell minimum is at least d - rho.
        if d - rho > tol + err {
            continue;
        }
        let c0 = origin;
        let c1 = end;
        let ds = if segment_intersects_aabb(c0, c1, &cell.bb) {
            0.0
        } else {
            segment_aabb_distance(c0, c1, &cell.bb)
        };
        if ds - radius > tol + err {
            continue;
        }
        if rho <= err.max(1e-7) {
            return AnalyticVerdict::unknown(
                "Teilquader unter der numerischen Auflösung, Entscheidung nicht eindeutig",
            );
        }
        let size = cell.bb.max - cell.bb.min;
        let split = if size.x >= size.y && size.x >= size.z {
            0
        } else if size.y >= size.z {
            1
        } else {
            2
        };
        let mid = 0.5 * (comp(cell.bb.min, split) + comp(cell.bb.max, split));
        for second in [false, true] {
            let mut child = cell.bb;
            if second {
                set_comp(&mut child.min, split, mid);
            } else {
                set_comp(&mut child.max, split, mid);
            }
            let cc = child.center();
            let dd = point_cylinder_distance(cc, origin, axis, height, radius);
            let rr = half_diag(&child);
            cells.push(BbCell {
                bb: child,
                lower: (dd - rr).max(0.0),
            });
        }
    }
    if cells.is_empty() {
        AnalyticVerdict {
            kind: AnalyticKind::Clear,
            distance_mm: None,
            distance_exact: false,
            reason: "alle Teilquader liegen bewiesen außerhalb der Toleranz",
        }
    } else {
        AnalyticVerdict::unknown("Branch-and-Bound-Budget ohne Beweis für Clear oder Hit")
    }
}

fn aabb_corners(bb: &Aabb) -> [DVec3; 8] {
    [
        DVec3::new(bb.min.x, bb.min.y, bb.min.z),
        DVec3::new(bb.max.x, bb.min.y, bb.min.z),
        DVec3::new(bb.max.x, bb.max.y, bb.min.z),
        DVec3::new(bb.min.x, bb.max.y, bb.min.z),
        DVec3::new(bb.min.x, bb.min.y, bb.max.z),
        DVec3::new(bb.max.x, bb.min.y, bb.max.z),
        DVec3::new(bb.max.x, bb.max.y, bb.max.z),
        DVec3::new(bb.min.x, bb.max.y, bb.max.z),
    ]
}

/// Analytic cylinder ↔ solid AABB.
///
/// Hit ⇔ proven distance ≤ `contact_tol_mm`.
/// Clear ⇔ proven distance > `contact_tol_mm`.
/// Unknown otherwise (including degenerate input). Never promotes Unknown to Clear.
pub fn cylinder_aabb_analytic(
    origin: DVec3,
    axis: DVec3,
    height: f64,
    radius: f64,
    bb: &Aabb,
    contact_tol_mm: f64,
) -> AnalyticVerdict {
    if !finite3(origin) || !finite3(axis) || !bounds_ok(bb) {
        return AnalyticVerdict::unknown("nicht endliche Zylinder- oder Quaderkoordinaten");
    }
    if !height.is_finite() || !radius.is_finite() || !contact_tol_mm.is_finite() {
        return AnalyticVerdict::unknown("nicht endliche Abmessung oder Toleranz");
    }
    if radius <= 1e-12 {
        return AnalyticVerdict::unknown("Radius nicht positiv — kein Zylinderkörper");
    }
    if height <= 1e-12 {
        return AnalyticVerdict::unknown("Höhe nicht positiv — kein Zylinderkörper");
    }
    let n = axis.length();
    if !(n > 1e-15) {
        return AnalyticVerdict::unknown("Werkzeugachse degeneriert");
    }
    let axis_u = axis / n;
    let tol = contact_tol_mm.max(0.0);
    let scale = abs_max(origin)
        .max(abs_max(bb.min))
        .max(abs_max(bb.max))
        .max(radius)
        .max(height)
        .max(1.0);
    let err = numeric_abs_err_mm(scale);
    if let Some(dist) = axis_aligned_cylinder_distance(origin, axis_u, height, radius, bb) {
        return from_exact(
            dist,
            tol,
            err,
            "geschlossene Form, Achse parallel zu einer Weltachse",
        );
    }
    decide_general(origin, axis_u, height, radius, bb, tol, err)
}

/// True only for the prismatic machine-table solid. Fixtures, T-slot STEP
/// (`prismatic_aabb_solid == false`), and incomplete bounds stay on OCCT.
pub fn machine_table_prismatic_eligible(
    kind: ObstacleKind,
    quality: GeometryQuality,
    parts: &[&CadObstacleGeometry],
) -> bool {
    if kind != ObstacleKind::MachineTable || quality != GeometryQuality::ExactKnown {
        return false;
    }
    if parts.is_empty() {
        return false;
    }
    parts.iter().all(|c| {
        c.prismatic_aabb_solid
            && c.geometry_quality == GeometryQuality::ExactKnown
            && bounds_ok(&c.bounds_world)
            && finite3(c.local_origin_world)
    })
}

/// Stable label for logs: geometry class and the path that will run.
pub fn narrow_dispatch_label(
    legacy_narrow: bool,
    analytic_enabled: bool,
    kind: ObstacleKind,
    quality: GeometryQuality,
    parts: &[&CadObstacleGeometry],
) -> &'static str {
    if kind == ObstacleKind::Fixture {
        return "occt:Fixture";
    }
    if legacy_narrow {
        return "occt:legacy_narrow";
    }
    if !analytic_enabled {
        return "occt:analytic_disabled";
    }
    if machine_table_prismatic_eligible(kind, quality, parts) {
        return "analytic:MachineTable:prismatic_aabb";
    }
    if kind == ObstacleKind::MachineTable {
        if parts.iter().any(|p| !p.prismatic_aabb_solid) {
            return "occt:MachineTable:not_prismatic";
        }
        return "occt:MachineTable:ineligible";
    }
    "occt:other"
}

/// Radial AABB extent of a disk of radius `r` perpendicular to a unit axis.
pub fn tool_disk_shrink(axis_unit: DVec3, radius: f64) -> DVec3 {
    let r = radius.max(0.0);
    DVec3::new(
        r * (1.0 - axis_unit.x * axis_unit.x).max(0.0).sqrt(),
        r * (1.0 - axis_unit.y * axis_unit.y).max(0.0).sqrt(),
        r * (1.0 - axis_unit.z * axis_unit.z).max(0.0).sqrt(),
    )
}

/// Endpoint test for the machine-envelope containment.
///
/// Supported motion: `tip(t) = lerp(tip0, tip1, t)` with one constant unit axis.
/// The centerline is the convex hull of the four endpoints
/// `(tip_i + axis·z_j)`. The allowed set (envelope shrunk by the disk AABB,
/// then expanded by `tol`) is convex, so the endpoints decide the whole segment.
///
/// A circular arc is not this segment. Pass `motion_is_linear_fixed_axis = false`
/// and the result is `Unknown`, never `Inside`.
/// Axis changes are rejected by the caller (`tool_axis_end`) before this runs.
pub fn envelope_endpoint_containment(
    tip0: DVec3,
    tip1: DVec3,
    axis: DVec3,
    z0_mm: f64,
    z1_mm: f64,
    radius_mm: f64,
    env: &Aabb,
    tol_mm: f64,
    motion_is_linear_fixed_axis: bool,
) -> EnvelopeContainment {
    if !motion_is_linear_fixed_axis {
        return EnvelopeContainment::Unknown("Bewegung ist kein lineares Segment mit fester Achse");
    }
    if !finite3(tip0) || !finite3(tip1) || !finite3(axis) || !bounds_ok(env) {
        return EnvelopeContainment::Unknown("nicht endliche Pose oder Hülle");
    }
    if !z0_mm.is_finite() || !z1_mm.is_finite() || !radius_mm.is_finite() || !tol_mm.is_finite() {
        return EnvelopeContainment::Unknown("nicht endliche Segmentparameter");
    }
    if radius_mm < 0.0 {
        return EnvelopeContainment::Unknown("negativer Werkzeugradius");
    }
    let n = axis.length();
    if !(n > 1e-15) {
        return EnvelopeContainment::Unknown("Werkzeugachse degeneriert");
    }
    let ax = axis / n;
    let shrink = tool_disk_shrink(ax, radius_mm);
    let shrunk = Aabb {
        min: env.min + shrink,
        max: env.max - shrink,
    };
    if shrunk.min.x > shrunk.max.x || shrunk.min.y > shrunk.max.y || shrunk.min.z > shrunk.max.z {
        return EnvelopeContainment::Unknown("Arbeitsraum kleiner als Werkzeugquerschnitt");
    }
    let tips = [tip0, tip1];
    let zs = [z0_mm, z1_mm];
    for tip in tips {
        for z in zs {
            let p = tip + ax * z;
            if !finite3(p) {
                return EnvelopeContainment::Unknown("Centerline-Punkt nicht endlich");
            }
            if point_outside_envelope(p, &shrunk, tol_mm) {
                return EnvelopeContainment::Outside { tip };
            }
        }
    }
    EnvelopeContainment::Inside
}

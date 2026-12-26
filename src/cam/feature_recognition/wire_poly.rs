//! Build ordered boundary polylines from CAD edges (lines + circles/arcs).

use crate::cad::geometry::{CadBody, CadCurveType, CadEdge};
use crate::scene::object_id::EdgeId;
use glam::DVec3;
use std::f64::consts::PI;

/// Default max chordal deviation [mm] for circle/arc tessellation: as fine
/// as the toolpaths' own circles, so the export can write the paths along
/// these outlines as arcs (G2/G3).
pub const DEFAULT_CHORD_TOL_MM: f64 = crate::cam::toolpath_gen::CIRCLE_SAGITTA_MM;

/// All closed boundary loops from the given edges (outer + inners), each closed
/// (first≈last). Sorted largest-first by approximate XY area.
pub fn closed_loops_from_edge_ids(
    body: &CadBody,
    edge_ids: &[EdgeId],
    tol: f64,
) -> Vec<Vec<DVec3>> {
    let mut chains: Vec<Vec<DVec3>> = Vec::new();
    for eid in edge_ids {
        let Some(e) = body.edges.iter().find(|e| e.id == *eid) else {
            continue;
        };
        let pts = discretize_edge(e, tol);
        if pts.len() >= 2 {
            chains.push(pts);
        }
    }
    chain_into_closed_loops(&chains)
}

/// Tessellate one edge to polyline points (open chain; full circles/ellipses are closed).
pub fn discretize_edge(edge: &CadEdge, tol: f64) -> Vec<DVec3> {
    let tol = tol.max(1e-6);
    if edge.curve_type == CadCurveType::Circle {
        if let (Some(r), Some(c)) = (edge.circle_radius, edge.circle_center) {
            if r > 1e-9 {
                return discretize_circle_edge(edge, c, r, tol);
            }
        }
    }
    if edge.curve_type == CadCurveType::Ellipse {
        if let (Some(a), Some(b), Some(c)) =
            (edge.ellipse_major, edge.ellipse_minor, edge.circle_center)
        {
            if a > 1e-9 && b > 1e-9 {
                return discretize_ellipse_edge(edge, c, a, b, tol);
            }
        }
    }
    // Line / unknown: endpoints (degenerate zero-length skipped by caller).
    if (edge.start - edge.end).length() < 1e-9 {
        // Closed unknown curve without analytical params — cannot tessellate.
        return Vec::new();
    }
    if let Some(mid) = edge.arc_mid {
        // Mild refinement for non-analytical curves: start–mid–end when mid is off the segment.
        let chord = edge.end - edge.start;
        let t = ((mid - edge.start).dot(chord) / chord.length_squared().max(1e-18)).clamp(0.0, 1.0);
        let on = edge.start + chord * t;
        if (mid - on).length() > tol {
            return vec![edge.start, mid, edge.end];
        }
    }
    vec![edge.start, edge.end]
}

fn discretize_ellipse_edge(
    edge: &CadEdge,
    center: DVec3,
    major: f64,
    minor: f64,
    tol: f64,
) -> Vec<DVec3> {
    let axis = edge
        .circle_axis
        .map(|a| a.normalize_or_zero())
        .filter(|a| a.length_squared() > 1e-12)
        .unwrap_or_else(|| infer_axis(center, edge.start, edge.arc_mid.unwrap_or(edge.end)));
    let (x_hat, y_hat) = if let Some(maj) = edge.ellipse_major_dir {
        let x = maj.normalize_or_zero();
        let y = axis.cross(x).normalize_or_zero();
        if x.length_squared() > 1e-12 && y.length_squared() > 1e-12 {
            (x, y)
        } else {
            plane_basis(axis)
        }
    } else {
        plane_basis(axis)
    };
    let a0 = polar_angle(edge.start - center, x_hat, y_hat);
    let a1 = polar_angle(edge.end - center, x_hat, y_hat);
    let mid = edge.arc_mid.unwrap_or_else(|| {
        let am = a0 + signed_delta_angle(a0, a1) * 0.5;
        center + x_hat * (major * am.cos()) + y_hat * (minor * am.sin())
    });
    let am = polar_angle(mid - center, x_hat, y_hat);
    let closed = (edge.start - edge.end).length() <= (tol * 2.0).max(1e-4);
    let r_ref = major.max(minor);
    if closed {
        let mid_dist = (mid - edge.start).length();
        if mid_dist > r_ref * 0.05 {
            return sample_ellipse(
                center,
                x_hat,
                y_hat,
                major,
                minor,
                a0,
                a0 + 2.0 * PI,
                tol,
                true,
            );
        }
    }
    let span = oriented_span_through_mid(a0, am, a1);
    sample_ellipse(
        center,
        x_hat,
        y_hat,
        major,
        minor,
        a0,
        a0 + span,
        tol,
        false,
    )
}

fn sample_ellipse(
    center: DVec3,
    x_hat: DVec3,
    y_hat: DVec3,
    major: f64,
    minor: f64,
    a0: f64,
    a1: f64,
    tol: f64,
    closed: bool,
) -> Vec<DVec3> {
    let span = (a1 - a0).abs().max(1e-9);
    let r_ref = major.max(minor).max(1e-9);
    let cos_half = (1.0 - tol / r_ref).clamp(-1.0, 1.0);
    let dtheta = (2.0 * cos_half.acos()).max(1e-4);
    let n = ((span / dtheta).ceil() as usize).clamp(3, 720);
    let mut pts = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let t = i as f64 / n as f64;
        let a = a0 + (a1 - a0) * t;
        pts.push(center + x_hat * (major * a.cos()) + y_hat * (minor * a.sin()));
    }
    if closed {
        if let Some(first) = pts.first().copied() {
            if (pts.last().copied().unwrap_or(first) - first).length() > 1e-9 {
                pts.push(first);
            }
        }
    }
    pts
}

fn discretize_circle_edge(edge: &CadEdge, center: DVec3, radius: f64, tol: f64) -> Vec<DVec3> {
    let axis = edge
        .circle_axis
        .map(|a| a.normalize_or_zero())
        .filter(|a| a.length_squared() > 1e-12)
        .unwrap_or_else(|| infer_axis(center, edge.start, edge.arc_mid.unwrap_or(edge.end)));
    let (x_hat, y_hat) = plane_basis(axis);
    let a0 = polar_angle(edge.start - center, x_hat, y_hat);
    let a1 = polar_angle(edge.end - center, x_hat, y_hat);
    let mid = edge.arc_mid.unwrap_or_else(|| {
        // Fallback mid on shorter arc.
        let am = a0 + signed_delta_angle(a0, a1) * 0.5;
        center + x_hat * (radius * am.cos()) + y_hat * (radius * am.sin())
    });
    let am = polar_angle(mid - center, x_hat, y_hat);

    let closed = (edge.start - edge.end).length() <= (tol * 2.0).max(1e-4);
    if closed {
        // Full circle when mid is not near start (otherwise degenerate).
        let mid_dist = (mid - edge.start).length();
        if mid_dist > radius * 0.05 {
            return sample_arc(center, x_hat, y_hat, radius, a0, a0 + 2.0 * PI, tol, true);
        }
    }

    // Oriented arc start → mid → end (possibly wrapping).
    let span = oriented_span_through_mid(a0, am, a1);
    sample_arc(center, x_hat, y_hat, radius, a0, a0 + span, tol, false)
}

/// Angle from `from` to `to` going through `mid` (signed, may exceed ±π up to ±2π).
fn oriented_span_through_mid(from: f64, mid: f64, to: f64) -> f64 {
    let d_fm = signed_delta_angle(from, mid);
    let d_mt = signed_delta_angle(mid, to);
    let mut span = d_fm + d_mt;
    // Normalize to (-2π, 2π]
    while span > 2.0 * PI {
        span -= 2.0 * PI;
    }
    while span <= -2.0 * PI {
        span += 2.0 * PI;
    }
    if span.abs() < 1e-9 {
        // Mid coincides with endpoints — take shorter arc start→end.
        span = signed_delta_angle(from, to);
        if span.abs() < 1e-9 {
            span = 2.0 * PI;
        }
    }
    span
}

fn signed_delta_angle(from: f64, to: f64) -> f64 {
    let mut d = to - from;
    while d > PI {
        d -= 2.0 * PI;
    }
    while d <= -PI {
        d += 2.0 * PI;
    }
    d
}

fn polar_angle(v: DVec3, x_hat: DVec3, y_hat: DVec3) -> f64 {
    let x = v.dot(x_hat);
    let y = v.dot(y_hat);
    y.atan2(x)
}

fn plane_basis(axis: DVec3) -> (DVec3, DVec3) {
    let a = axis.normalize_or_zero();
    let tmp = if a.z.abs() < 0.9 { DVec3::Z } else { DVec3::X };
    let x = a.cross(tmp).normalize_or_zero();
    let y = a.cross(x).normalize_or_zero();
    (x, y)
}

fn infer_axis(center: DVec3, a: DVec3, b: DVec3) -> DVec3 {
    let n = (a - center).cross(b - center).normalize_or_zero();
    if n.length_squared() > 1e-12 {
        n
    } else {
        DVec3::Z
    }
}

/// Sample arc from `a0` to `a0+span`. When `closed`, last point equals first.
pub fn sample_arc(
    center: DVec3,
    x_hat: DVec3,
    y_hat: DVec3,
    radius: f64,
    a0: f64,
    a1: f64,
    tol: f64,
    closed: bool,
) -> Vec<DVec3> {
    let span = a1 - a0;
    let n = circle_segment_count(radius, span.abs(), tol);
    let mut pts = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let t = i as f64 / n as f64;
        let ang = a0 + span * t;
        pts.push(center + x_hat * (radius * ang.cos()) + y_hat * (radius * ang.sin()));
    }
    if closed {
        if let Some(first) = pts.first().copied() {
            if let Some(last) = pts.last_mut() {
                *last = first;
            }
        }
    }
    pts
}

/// Segments so max chord height ≤ `tol`: h = R(1−cos(Δ/2)) ≤ tol.
pub fn circle_segment_count(radius: f64, angle_span: f64, tol: f64) -> usize {
    let r = radius.max(1e-9);
    let tol = tol.max(1e-9).min(r);
    let cos_half = (1.0 - tol / r).clamp(-1.0, 1.0);
    let dtheta = (2.0 * cos_half.acos()).max(1e-4);
    let n = (angle_span.abs() / dtheta).ceil() as usize;
    n.clamp(3, 720)
}

fn loop_xy_area(poly: &[DVec3]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    // Project to best-fit plane via dropping smallest variance axis — use XY of
    // points relative to first (works for Z-up and approximate for tilted).
    let o = poly[0];
    let mut area = 0.0;
    for w in poly.windows(2) {
        let a = w[0] - o;
        let b = w[1] - o;
        area += a.x * b.y - a.y * b.x;
    }
    area.abs() * 0.5
}

fn chain_into_closed_loops(chains: &[Vec<DVec3>]) -> Vec<Vec<DVec3>> {
    if chains.is_empty() {
        return Vec::new();
    }
    let eps = 0.15_f64;
    let mut loops = Vec::new();
    // Pre-closed full circles / closed chains.
    let mut open_segs: Vec<(DVec3, DVec3)> = Vec::new();
    for ch in chains {
        if ch.len() >= 4 && (*ch.last().unwrap() - ch[0]).length() < eps {
            loops.push(ch.clone());
            continue;
        }
        for w in ch.windows(2) {
            if (w[0] - w[1]).length() > 1e-9 {
                open_segs.push((w[0], w[1]));
            }
        }
    }
    while !open_segs.is_empty() {
        let (mut a, mut b) = open_segs.swap_remove(0);
        let mut poly = vec![a, b];
        let mut progressed = true;
        while progressed {
            progressed = false;
            let tip = *poly.last().unwrap();
            if poly.len() >= 4 && (tip - poly[0]).length() < eps {
                poly.push(poly[0]);
                break;
            }
            let mut found = None;
            for (i, (s, e)) in open_segs.iter().enumerate() {
                if (*s - tip).length() < eps {
                    found = Some((i, *e));
                    break;
                }
                if (*e - tip).length() < eps {
                    found = Some((i, *s));
                    break;
                }
            }
            if let Some((i, next)) = found {
                open_segs.swap_remove(i);
                poly.push(next);
                progressed = true;
                let _ = (&mut a, &mut b);
            }
        }
        if poly.len() >= 3 {
            if (*poly.last().unwrap() - poly[0]).length() > eps {
                poly.push(poly[0]);
            }
            if poly.len() >= 4 {
                loops.push(poly);
            }
        }
    }
    loops.sort_by(|a, b| {
        loop_xy_area(b)
            .partial_cmp(&loop_xy_area(a))
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    loops
}

/// Plane normal from a closed (or nearly closed) world-space polyline via Newell's method.
/// Used for slot CutFrame approach when orientation stores the length direction.
pub fn plane_normal_from_polyline(poly: &[DVec3]) -> Option<DVec3> {
    if poly.len() < 3 {
        return None;
    }
    let closed = (poly[0] - poly[poly.len() - 1]).length() < 1e-3;
    let n_pts = if closed { poly.len() - 1 } else { poly.len() };
    if n_pts < 3 {
        return None;
    }
    let mut n = DVec3::ZERO;
    for i in 0..n_pts {
        let p0 = poly[i];
        let p1 = poly[(i + 1) % n_pts];
        n.x += (p0.y - p1.y) * (p0.z + p1.z);
        n.y += (p0.z - p1.z) * (p0.x + p1.x);
        n.z += (p0.x - p1.x) * (p0.y + p1.y);
    }
    let n = n.normalize_or_zero();
    if n.length_squared() < 1e-12 {
        None
    } else {
        Some(n)
    }
}

/// Project polyline into the plane of `normal` → `(extent_u, extent_v, perimeter)`.
/// Used for pocket/slot/contour dimensions — never invent from AABB.
pub fn plane_extents_and_perimeter(poly: &[DVec3], normal: DVec3) -> Option<(f64, f64, f64)> {
    if poly.len() < 3 {
        return None;
    }
    let n = normal.normalize_or_zero();
    if n.length_squared() < 1e-12 {
        return None;
    }
    let x_hat = if n.z.abs() < 0.9 {
        n.cross(DVec3::Z).normalize_or_zero()
    } else {
        n.cross(DVec3::X).normalize_or_zero()
    };
    if x_hat.length_squared() < 1e-12 {
        return None;
    }
    let y_hat = n.cross(x_hat).normalize_or_zero();
    let origin = poly[0];
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    let mut peri = 0.0;
    for w in poly.windows(2) {
        peri += (w[1] - w[0]).length();
    }
    for p in poly {
        let d = *p - origin;
        let u = d.dot(x_hat);
        let v = d.dot(y_hat);
        u_min = u_min.min(u);
        u_max = u_max.max(u);
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }
    if !u_min.is_finite() || peri < 1e-9 {
        return None;
    }
    Some((u_max - u_min, v_max - v_min, peri))
}

/// The narrowest rectangle round a plane outline, however it lies:
/// (unit direction of its length, length, width).
pub fn narrowest_rectangle(poly: &[DVec3], normal: DVec3) -> Option<(DVec3, f64, f64)> {
    let n = normal.normalize_or_zero();
    if poly.len() < 3 || n.length_squared() < 1e-12 {
        return None;
    }
    let extent = |d: DVec3| {
        let (lo, hi) = poly.iter().map(|p| (*p - poly[0]).dot(d)).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), t| (a.min(t), b.max(t)));
        hi - lo
    };
    let mut best: Option<(DVec3, f64, f64)> = None;
    // It lies along one of the outline's edges.
    for w in poly.windows(2) {
        let e = w[1] - w[0];
        let d = (e - n * e.dot(n)).normalize_or_zero();
        if d.length_squared() < 0.5 || e.length() < 1e-6 {
            continue;
        }
        let side = n.cross(d);
        let (along, across) = (extent(d), extent(side));
        let r = if along >= across { (d, along, across) } else { (side, across, along) };
        // Noticeably narrower only: of equal ones the first.
        if best.is_none_or(|b| r.2 < b.2 - 1e-6) {
            best = Some(r);
        }
    }
    best
}

/// Fit a circle to a closed polyline; returns (center, radius) when residuals are small.
pub fn fit_circle_polyline(poly: &[DVec3], relative_tol: f64) -> Option<(DVec3, f64)> {
    if poly.len() < 4 {
        return None;
    }
    let n = if (*poly.last().unwrap() - poly[0]).length() < 1e-6 {
        poly.len() - 1
    } else {
        poly.len()
    };
    if n < 3 {
        return None;
    }
    let mut c = DVec3::ZERO;
    for p in poly.iter().take(n) {
        c += *p;
    }
    c /= n as f64;
    let mut rs = Vec::with_capacity(n);
    for p in poly.iter().take(n) {
        rs.push((*p - c).length());
    }
    let r_mean = rs.iter().sum::<f64>() / n as f64;
    if r_mean < 1e-6 {
        return None;
    }
    let max_dev = rs
        .iter()
        .map(|r| (r - r_mean).abs())
        .fold(0.0_f64, f64::max);
    // Relative residual (samples on circle) — corners of a rectangle also share
    // a circumcircle, so also require polygon area ≈ πR².
    if max_dev > relative_tol * r_mean + 1e-3 {
        return None;
    }
    let area = loop_area_3d(poly);
    let circle_area = std::f64::consts::PI * r_mean * r_mean;
    if circle_area < 1e-6 || (area - circle_area).abs() / circle_area > 0.12 {
        return None;
    }
    Some((c, r_mean))
}

fn loop_area_3d(poly: &[DVec3]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let o = poly[0];
    let mut acc = DVec3::ZERO;
    for w in poly.windows(2) {
        acc += (w[0] - o).cross(w[1] - o);
    }
    acc.length() * 0.5
}

#[cfg(test)]
/// Max chordal deviation of a closed polyline vs fitted circle (0 if not circular).
pub fn max_chordal_deviation(poly: &[DVec3], center: DVec3, radius: f64) -> f64 {
    let mut max_h = 0.0_f64;
    for w in poly.windows(2) {
        let a = w[0];
        let b = w[1];
        if (a - b).length() < 1e-12 {
            continue;
        }
        let mid = (a + b) * 0.5;
        let h = ((mid - center).length() - radius).abs();
        max_h = max_h.max(h);
    }
    max_h
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::geometry::CadCurveType;
    use crate::scene::object_id::{BodyId, EdgeId};

    fn circle_edge(r: f64, axis: DVec3, tol_mid: bool) -> CadEdge {
        let c = DVec3::ZERO;
        let (x, y) = plane_basis(axis);
        let start = c + x * r;
        let mid = c + y * r;
        let end = start;
        CadEdge {
            id: EdgeId(1),
            body_id: BodyId(1),
            local_index: 0,
            start,
            end,
            curve_type: CadCurveType::Circle,
            vertex_ids: vec![],
            circle_radius: Some(r),
            circle_center: Some(c),
            circle_axis: Some(axis.normalize_or_zero()),
            arc_mid: if tol_mid { Some(mid) } else { Some(mid) },
            ellipse_major: Some(r),
            ellipse_minor: Some(r),
            ellipse_major_dir: Some(x),
        }
    }

    #[test]
    fn full_circle_closed_and_near_round() {
        let e = circle_edge(10.0, DVec3::Z, true);
        let poly = discretize_edge(&e, 0.05);
        assert!(poly.len() >= 8);
        assert!((poly[0] - *poly.last().unwrap()).length() < 1e-6);
        let (c, r) = fit_circle_polyline(&poly, 0.02).expect("circle");
        assert!((r - 10.0).abs() < 0.05);
        assert!(c.length() < 0.05);
        assert!(max_chordal_deviation(&poly, c, r) <= 0.05 + 1e-3);
    }

    #[test]
    fn tighter_tol_more_segments() {
        let e = circle_edge(20.0, DVec3::Z, true);
        let n_loose = discretize_edge(&e, 0.2).len();
        let n_tight = discretize_edge(&e, 0.02).len();
        assert!(n_tight > n_loose);
    }

    #[test]
    fn quarter_arc_respects_span() {
        let c = DVec3::new(1.0, 2.0, 3.0);
        let r = 5.0;
        let axis = DVec3::Z;
        let (x, y) = plane_basis(axis);
        let start = c + x * r;
        let mid = c + (x + y).normalize() * r;
        let end = c + y * r;
        let e = CadEdge {
            id: EdgeId(2),
            body_id: BodyId(1),
            local_index: 0,
            start,
            end,
            curve_type: CadCurveType::Circle,
            vertex_ids: vec![],
            circle_radius: Some(r),
            circle_center: Some(c),
            circle_axis: Some(axis),
            arc_mid: Some(mid),
            ellipse_major: Some(r),
            ellipse_minor: Some(r),
            ellipse_major_dir: Some(x),
        };
        let poly = discretize_edge(&e, 0.05);
        assert!(poly.len() >= 3);
        assert!((poly[0] - start).length() < 1e-6);
        assert!((*poly.last().unwrap() - end).length() < 1e-6);
        // Mid sample roughly on 45° — all points near radius.
        for p in &poly {
            assert!(((*p - c).length() - r).abs() < 0.1);
        }
        // Should not go into third quadrant relative to start→end short arc.
        let angles: Vec<f64> = poly.iter().map(|p| polar_angle(*p - c, x, y)).collect();
        for a in &angles {
            assert!(*a >= -0.2 && *a <= PI / 2.0 + 0.2, "angle {a}");
        }
    }

    #[test]
    fn circle_segment_count_scales() {
        let n1 = circle_segment_count(10.0, 2.0 * PI, 0.1);
        let n2 = circle_segment_count(10.0, 2.0 * PI, 0.01);
        assert!(n2 > n1);
        assert!(n1 >= 3);
    }

    #[test]
    fn rectangle_corners_not_classified_as_circle() {
        let poly = vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(40.0, 0.0, 0.0),
            DVec3::new(40.0, 30.0, 0.0),
            DVec3::new(0.0, 30.0, 0.0),
            DVec3::new(0.0, 0.0, 0.0),
        ];
        assert!(fit_circle_polyline(&poly, 0.05).is_none());
    }

    #[test]
    fn mixed_line_circle_chain_closes() {
        // Semicircle + diameter (D-shape).
        let c = DVec3::ZERO;
        let r = 8.0;
        let axis = DVec3::Z;
        let (x, y) = plane_basis(axis);
        let start = c + x * r;
        let mid = c + y * r;
        let end = c - x * r;
        let arc = CadEdge {
            id: EdgeId(1),
            body_id: BodyId(1),
            local_index: 0,
            start,
            end,
            curve_type: CadCurveType::Circle,
            vertex_ids: vec![],
            circle_radius: Some(r),
            circle_center: Some(c),
            circle_axis: Some(axis),
            arc_mid: Some(mid),
            ellipse_major: Some(r),
            ellipse_minor: Some(r),
            ellipse_major_dir: Some(x),
        };
        let line = CadEdge {
            id: EdgeId(2),
            body_id: BodyId(1),
            local_index: 1,
            start: end,
            end: start,
            curve_type: CadCurveType::Line,
            vertex_ids: vec![],
            circle_radius: None,
            circle_center: None,
            circle_axis: None,
            arc_mid: None,
            ellipse_major: None,
            ellipse_minor: None,
            ellipse_major_dir: None,
        };
        let chains = vec![discretize_edge(&arc, 0.05), discretize_edge(&line, 0.05)];
        let loops = chain_into_closed_loops(&chains);
        assert_eq!(loops.len(), 1);
        assert!(loops[0].len() >= 5);
        assert!((*loops[0].last().unwrap() - loops[0][0]).length() < 0.2);
    }

    #[test]
    fn tilted_full_circle_stays_round() {
        let axis = DVec3::new(0.3, 0.0, 1.0).normalize();
        let e = circle_edge(12.0, axis, true);
        let poly = discretize_edge(&e, 0.05);
        let (c, r) = fit_circle_polyline(&poly, 0.05).expect("tilted circle");
        assert!((r - 12.0).abs() < 0.1);
        assert!(c.length() < 0.1);
        assert!(max_chordal_deviation(&poly, c, r) <= 0.08);
    }
}

//! 2D parallel offset for closed polylines (cut-local XY).
//!
//! Raw vertices use angle-bisector miters (with miter limit). For keep-out growth,
//! [`offset_closed_xy_multi`] resolves self-intersections into simple closed rings
//! so concave / pinched contours stay geometrically valid without shrinking the
//! forbidden area.

use crate::geometry::portable::PlaneLength;
use crate::geometry::polygon;

/// Offset a closed XY polyline by `delta` (positive = outward / grow, negative = inward).
/// Input may be open or closed; output is a single closed ring (≥3 pts + repeat of first).
/// Self-intersections are **not** resolved here — prefer [`offset_closed_xy_multi`] for keep-outs.
pub fn offset_closed_xy(poly: &[(f64, f64)], delta: f64) -> Vec<(f64, f64)> {
    let raw = offset_raw_miter(poly, delta);
    if raw.is_empty() {
        return Vec::new();
    }
    close_ring(raw)
}

/// Grow/shrink with self-intersection cleanup. Returns zero or more **simple** closed rings.
///
/// - Positive `delta` (keep-out grow): keeps same-winding rings; drops tiny reverse loops.
/// - Multiple components (e.g. peanut pinch) are returned as separate rings.
/// - Never invents a smaller keep-out than the raw miter envelope: if cleanup yields
///   nothing usable, falls back to the largest raw same-winding ring or the raw ring.
/// - A grown ring that comes closer to the outline than `delta` (a notch narrower
///   than twice `delta`: its loop lies along the ring and crosses nothing) is
///   replaced by the exact offset (Clipper2, round joins).
pub fn offset_closed_xy_multi(poly: &[(f64, f64)], delta: f64) -> Vec<Vec<(f64, f64)>> {
    let raw = offset_raw_miter(poly, delta);
    if raw.len() < 3 {
        return Vec::new();
    }
    let target_sign = polygon::signed_area(&raw).signum();
    let mut rings = extract_simple_rings(&raw);
    rings.retain(|r| {
        let a = polygon::signed_area(r);
        a.abs() > 1e-4 && (target_sign == 0.0 || a.signum() == target_sign)
    });
    if delta > 0.0 && (rings.is_empty() || rings.iter().any(|r| closer_than(r, poly, delta - GROW_TOL_MM))) {
        let exact = grow_exact(poly, delta, target_sign);
        if !exact.is_empty() {
            return exact;
        }
    }
    if rings.is_empty() {
        // Cleanup removed everything — keep raw closed ring (never shrink keep-out).
        return vec![close_ring(raw)];
    }
    rings
        .into_iter()
        .map(|r| close_ring(r))
        .filter(|r| r.len() >= 4)
        .collect()
}

/// A grown ring may come this much closer to its outline than asked [mm]
/// (rounding of the offset, chords of its arcs).
const GROW_TOL_MM: f64 = 1e-3;

/// Does the closed ring `ring` come closer than `d` to the closed `poly`?
/// (Two outlines that do not cross are nearest at a vertex of one of them.)
fn closer_than(ring: &[(f64, f64)], poly: &[(f64, f64)], d: f64) -> bool {
    ring.iter().any(|p| dist_point_to_poly_boundary(p.0, p.1, poly) < d)
        || poly.iter().any(|p| dist_point_to_poly_boundary(p.0, p.1, ring) < d)
}

/// Outward offset by `delta` > 0, exact: every point of it is `delta` away
/// from the outline. Outer rings only (a hole the growth closes belongs to
/// it), wound as `sign` says.
fn grow_exact(poly: &[(f64, f64)], delta: f64, sign: f64) -> Vec<Vec<(f64, f64)>> {
    let mut ring = open_ring(poly);
    if polygon::signed_area(&ring) < 0.0 {
        ring.reverse();
    }
    super::adaptive::offset(&[ring], delta, true)
        .into_iter()
        .filter(|r| r.len() >= 3 && polygon::signed_area(r) > 1e-4)
        .map(|mut r| {
            if sign < 0.0 {
                r.reverse();
            }
            close_ring(r)
        })
        .collect()
}

/// Inward pocket offset (negative `delta`), exact (Clipper2, round joins at
/// reflex corners). Returns **empty** when the outline collapses — never a
/// raw self-intersecting miter.
///
/// Rings whose absolute area is not strictly smaller than the input are rejected.
pub fn offset_closed_xy_inward_multi(poly: &[(f64, f64)], delta: f64) -> Vec<Vec<(f64, f64)>> {
    if delta >= 0.0 {
        return Vec::new();
    }
    let outer_area = polygon::signed_area(poly).abs();
    if outer_area < 1e-6 {
        return Vec::new();
    }
    // Past collapse distance → empty (do not emit inverted/miter garbage).
    let mut x0 = f64::INFINITY;
    let mut x1 = f64::NEG_INFINITY;
    let mut y0 = f64::INFINITY;
    let mut y1 = f64::NEG_INFINITY;
    for &(x, y) in poly {
        x0 = x0.min(x);
        x1 = x1.max(x);
        y0 = y0.min(y);
        y1 = y1.max(y);
    }
    let half_min = ((x1 - x0).min(y1 - y0) * 0.5).max(0.0);
    if (-delta) + 1e-9 >= half_min {
        return Vec::new();
    }
    // Exact inward offset (accepted 2026-12-06): Clipper2 with round joins —
    // every point keeps `|delta|` from every point of the outline. The
    // former vertex miter shot spikes out of reflex corners (wall meeting a
    // bore notch: 3.3 mm past the offset wall, into the part). Convex
    // corners stay sharp (no join on the shrinking side).
    let target_sign = polygon::signed_area(poly).signum();
    let mut ring = open_ring(poly);
    if polygon::signed_area(&ring) < 0.0 {
        ring.reverse();
    }
    let rings = super::adaptive::offset(&[ring], delta, true);
    rings
        .into_iter()
        .map(|mut r| {
            if target_sign != 0.0 && polygon::signed_area(&r).signum() != target_sign {
                r.reverse();
            }
            close_ring(r)
        })
        .filter(|r| {
            r.len() >= 4 && {
                let a = polygon::signed_area(r).abs();
                a > 1e-3 && a < outer_area * 0.999
            }
        })
        .collect()
}

/// The former vertex-miter inward offset — kept for Auto-Plan's reach and
/// helix-room estimates (M45 / M49 thresholds were set with it; 2026-12-06).
/// Paths use the exact [`offset_closed_xy_inward_multi`].
///
/// Inward pocket offset (negative `delta`). Unlike [`offset_closed_xy_multi`], this
/// returns **empty** when self-intersection cleanup removes all rings — never falls
/// back to a raw self-intersecting miter (which can explode into huge inverted loops).
///
/// Rings whose absolute area is not strictly smaller than the input are rejected.
pub fn offset_closed_xy_inward_multi_miter(poly: &[(f64, f64)], delta: f64) -> Vec<Vec<(f64, f64)>> {
    if delta >= 0.0 {
        return Vec::new();
    }
    let outer_area = polygon::signed_area(poly).abs();
    if outer_area < 1e-6 {
        return Vec::new();
    }
    // Past collapse distance → empty (do not emit inverted/miter garbage).
    let mut x0 = f64::INFINITY;
    let mut x1 = f64::NEG_INFINITY;
    let mut y0 = f64::INFINITY;
    let mut y1 = f64::NEG_INFINITY;
    for &(x, y) in poly {
        x0 = x0.min(x);
        x1 = x1.max(x);
        y0 = y0.min(y);
        y1 = y1.max(y);
    }
    let half_min = ((x1 - x0).min(y1 - y0) * 0.5).max(0.0);
    if (-delta) + 1e-9 >= half_min {
        return Vec::new();
    }
    let raw = offset_raw_miter(poly, delta);
    if raw.len() < 3 {
        return Vec::new();
    }
    let target_sign = polygon::signed_area(poly).signum();
    let candidates: Vec<Vec<(f64, f64)>> = if has_self_intersection(&raw) {
        let mut rings = extract_simple_rings(&raw);
        rings.retain(|r| {
            let a = polygon::signed_area(r);
            a.abs() > 1e-3 && (target_sign == 0.0 || a.signum() == target_sign)
        });
        rings.into_iter().map(|r| close_ring(r)).collect()
    } else {
        vec![close_ring(raw)]
    };
    candidates
        .into_iter()
        .filter(|r| {
            r.len() >= 4 && {
                let a = polygon::signed_area(r).abs();
                a > 1e-3 && a < outer_area * 0.999
            }
        })
        .collect()
}

fn offset_raw_miter(poly: &[(f64, f64)], delta: f64) -> Vec<(f64, f64)> {
    let mut pts: Vec<(f64, f64)> = poly.to_vec();
    if pts.len() < 3 {
        return Vec::new();
    }
    if let (Some(&a), Some(&b)) = (pts.first(), pts.last()) {
        if (a.0 - b.0).plane_len(a.1 - b.1) < 1e-6 {
            pts.pop();
        }
    }
    // Drop near-zero edges (short segments destabilize miters).
    pts = collapse_short_edges(&pts, 1e-6);
    if pts.len() < 3 {
        return Vec::new();
    }

    let n = pts.len();
    let area = polygon::signed_area(&pts);
    let sign = if area >= 0.0 { -1.0 } else { 1.0 };
    let miter_limit = 4.0_f64;
    let mut out = Vec::with_capacity(n);

    for i in 0..n {
        let prev = pts[(i + n - 1) % n];
        let cur = pts[i];
        let next = pts[(i + 1) % n];

        let e0 = (cur.0 - prev.0, cur.1 - prev.1);
        let e1 = (next.0 - cur.0, next.1 - cur.1);
        let l0 = e0.0.plane_len(e0.1);
        let l1 = e1.0.plane_len(e1.1);
        if l0 < 1e-9 || l1 < 1e-9 {
            continue;
        }
        let u0 = (e0.0 / l0, e0.1 / l0);
        let u1 = (e1.0 / l1, e1.1 / l1);
        let n0 = (-u0.1 * sign, u0.0 * sign);
        let n1 = (-u1.1 * sign, u1.0 * sign);

        let bis = (n0.0 + n1.0, n0.1 + n1.1);
        let bl = bis.0.plane_len(bis.1);
        let (ox, oy) = if bl < 1e-8 {
            ((n0.0 + n1.0) * 0.5, (n0.1 + n1.1) * 0.5)
        } else {
            let bn = (bis.0 / bl, bis.1 / bl);
            let cos_h = (n0.0 * bn.0 + n0.1 * bn.1).abs().max(1e-6);
            let scale = (1.0 / cos_h).min(miter_limit);
            (bn.0 * scale, bn.1 * scale)
        };
        out.push((cur.0 + ox * delta, cur.1 + oy * delta));
    }
    collapse_short_edges(&out, 1e-7)
}

fn collapse_short_edges(pts: &[(f64, f64)], min_len: f64) -> Vec<(f64, f64)> {
    if pts.is_empty() {
        return Vec::new();
    }
    let mut out = vec![pts[0]];
    for &p in &pts[1..] {
        let last = *out.last().unwrap();
        if (p.0 - last.0).plane_len(p.1 - last.1) >= min_len {
            out.push(p);
        }
    }
    if out.len() >= 2 {
        let first = out[0];
        let last = *out.last().unwrap();
        if (first.0 - last.0).plane_len(first.1 - last.1) < min_len {
            out.pop();
        }
    }
    out
}

fn close_ring(mut pts: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    if pts.len() < 3 {
        return Vec::new();
    }
    let first = pts[0];
    if let Some(&last) = pts.last() {
        if (last.0 - first.0).plane_len(last.1 - first.1) > 1e-9 {
            pts.push(first);
        }
    }
    pts
}

fn open_ring(poly: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut pts = poly.to_vec();
    if pts.len() >= 2 {
        let a = pts[0];
        let b = *pts.last().unwrap();
        if (a.0 - b.0).plane_len(a.1 - b.1) < 1e-9 {
            pts.pop();
        }
    }
    pts
}

/// True when the closed polyline has a proper self-intersection.
pub fn has_self_intersection(poly: &[(f64, f64)]) -> bool {
    let pts = open_ring(poly);
    let n = pts.len();
    if n < 4 {
        return false;
    }
    for i in 0..n {
        let a0 = pts[i];
        let a1 = pts[(i + 1) % n];
        for j in (i + 1)..n {
            // Skip shared vertices / adjacent edges.
            if j == i || (j + 1) % n == i || j == (i + 1) % n {
                continue;
            }
            let b0 = pts[j];
            let b1 = pts[(j + 1) % n];
            if let Some(p) = segment_intersection(a0, a1, b0, b1) {
                // Ignore intersections that land on shared endpoints.
                if near(p, a0) || near(p, a1) || near(p, b0) || near(p, b1) {
                    continue;
                }
                return true;
            }
        }
    }
    false
}

fn near(a: (f64, f64), b: (f64, f64)) -> bool {
    (a.0 - b.0).plane_len(a.1 - b.1) < 1e-7
}

/// Proper intersection of open segments a0→a1 and b0→b1 (excluding pure endpoint touches).
fn segment_intersection(
    a0: (f64, f64),
    a1: (f64, f64),
    b0: (f64, f64),
    b1: (f64, f64),
) -> Option<(f64, f64)> {
    let (ax, ay) = (a1.0 - a0.0, a1.1 - a0.1);
    let (bx, by) = (b1.0 - b0.0, b1.1 - b0.1);
    let den = ax * by - ay * bx;
    if den.abs() < 1e-14 {
        return None; // parallel
    }
    let (dx, dy) = (b0.0 - a0.0, b0.1 - a0.1);
    let t = (dx * by - dy * bx) / den;
    let u = (dx * ay - dy * ax) / den;
    if t > 1e-9 && t < 1.0 - 1e-9 && u > 1e-9 && u < 1.0 - 1e-9 {
        Some((a0.0 + t * ax, a0.1 + t * ay))
    } else {
        None
    }
}

/// Split a closed ring at the first proper self-intersection into two closed rings.
fn split_at_first_crossing(pts: &[(f64, f64)]) -> Option<(Vec<(f64, f64)>, Vec<(f64, f64)>)> {
    let pts = open_ring(pts);
    let n = pts.len();
    if n < 4 {
        return None;
    }
    for i in 0..n {
        let a0 = pts[i];
        let a1 = pts[(i + 1) % n];
        for j in (i + 1)..n {
            if j == i || (j + 1) % n == i || j == (i + 1) % n {
                continue;
            }
            // Also skip if segments share a vertex index wrap.
            if (i + 1) % n == j || (j + 1) % n == i {
                continue;
            }
            let b0 = pts[j];
            let b1 = pts[(j + 1) % n];
            let Some(p) = segment_intersection(a0, a1, b0, b1) else {
                continue;
            };
            if near(p, a0) || near(p, a1) || near(p, b0) || near(p, b1) {
                continue;
            }
            // Loop A: i+1 .. j, then P
            // Path from a1 along to b0, close via P.
            let mut loop_a = vec![p];
            let mut k = (i + 1) % n;
            while k != (j + 1) % n {
                loop_a.push(pts[k]);
                if k == j {
                    break;
                }
                k = (k + 1) % n;
                if loop_a.len() > n + 2 {
                    break;
                }
            }
            // Loop B: j+1 .. i, then P
            let mut loop_b = vec![p];
            let mut k = (j + 1) % n;
            while k != (i + 1) % n {
                loop_b.push(pts[k]);
                if k == i {
                    break;
                }
                k = (k + 1) % n;
                if loop_b.len() > n + 2 {
                    break;
                }
            }
            if loop_a.len() >= 3 && loop_b.len() >= 3 {
                return Some((loop_a, loop_b));
            }
        }
    }
    None
}

fn extract_simple_rings(poly: &[(f64, f64)]) -> Vec<Vec<(f64, f64)>> {
    let pts = open_ring(poly);
    if pts.len() < 3 {
        return Vec::new();
    }
    if !has_self_intersection(&pts) {
        return vec![pts];
    }
    if let Some((a, b)) = split_at_first_crossing(&pts) {
        let mut out = extract_simple_rings(&a);
        out.extend(extract_simple_rings(&b));
        out
    } else {
        // Could not split — return as-is (caller may still use it).
        vec![pts]
    }
}

/// Distance from point to closed polygon boundary (min edge distance).
pub fn dist_point_to_poly_boundary(x: f64, y: f64, poly: &[(f64, f64)]) -> f64 {
    polygon::edge_distance(poly, (x, y))
}

/// True if open segment a→b intersects the interior/boundary of a closed polygon.
pub fn segment_hits_polygon(a: (f64, f64), b: (f64, f64), poly: &[(f64, f64)]) -> bool {
    use super::region::point_in_poly;
    if point_in_poly(a.0, a.1, poly) || point_in_poly(b.0, b.1, poly) {
        return true;
    }
    let pts = open_ring(poly);
    let n = pts.len();
    if n < 3 {
        return false;
    }
    for i in 0..n {
        let c = pts[i];
        let d = pts[(i + 1) % n];
        if segment_intersection(a, b, c, d).is_some() {
            return true;
        }
    }
    // Both outside, no edge hit — still may clip a corner if segment is short; sample mid.
    let mx = 0.5 * (a.0 + b.0);
    let my = 0.5 * (a.1 + b.1);
    point_in_poly(mx, my, poly)
}

/// True if open segment comes within radius `r` of circle centre (or endpoints inside).
pub fn segment_hits_circle(a: (f64, f64), b: (f64, f64), cx: f64, cy: f64, r: f64) -> bool {
    if (a.0 - cx).plane_len(a.1 - cy) < r - 1e-12 || (b.0 - cx).plane_len(b.1 - cy) < r - 1e-12 {
        return true;
    }
    polygon::segment_distance(a, b, (cx, cy)) < r - 1e-12
}

/// Offset an **open** XY polyline by `d` (≥ 0) to its left. Where the
/// polyline turns right the offset side is outside the corner: an arc of
/// radius `d` around the vertex (as a round tool passes it); where it turns
/// left the two offset lines meet (miter). Duplicate points are dropped.
/// Empty for fewer than two distinct points.
pub fn offset_open_left_xy(poly: &[(f64, f64)], d: f64) -> Vec<(f64, f64)> {
    let mut p: Vec<(f64, f64)> = Vec::with_capacity(poly.len());
    for &q in poly {
        if p.last().is_none_or(|l: &(f64, f64)| (l.0 - q.0).plane_len(l.1 - q.1) > 1e-9) {
            p.push(q);
        }
    }
    if p.len() < 2 {
        return Vec::new();
    }
    let left = |a: (f64, f64), b: (f64, f64)| {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l = dx.plane_len(dy);
        (-dy / l, dx / l)
    };
    let mut out = Vec::with_capacity(p.len() + 8);
    let n0 = left(p[0], p[1]);
    out.push((p[0].0 + n0.0 * d, p[0].1 + n0.1 * d));
    for i in 1..p.len() - 1 {
        let (n1, n2) = (left(p[i - 1], p[i]), left(p[i], p[i + 1]));
        let (e1, e2) = ((p[i].0 - p[i - 1].0, p[i].1 - p[i - 1].1), (p[i + 1].0 - p[i].0, p[i + 1].1 - p[i].1));
        let cross = e1.0 * e2.1 - e1.1 * e2.0;
        let dot = (n1.0 * n2.0 + n1.1 * n2.1).clamp(-1.0, 1.0);
        if cross < 0.0 && dot < 1.0 - 1e-12 {
            // Right turn: the normals turn clockwise by the corner angle.
            let a1 = n1.1.atan2(n1.0);
            let sweep = -dot.acos();
            let steps = (sweep.abs() / 10f64.to_radians()).ceil().max(1.0) as usize;
            for k in 0..=steps {
                let a = a1 + sweep * k as f64 / steps as f64;
                out.push((p[i].0 + d * a.cos(), p[i].1 + d * a.sin()));
            }
        } else {
            // Left turn (or straight on): the offset lines meet.
            let k = d / (1.0 + dot).max(0.05);
            out.push((p[i].0 + (n1.0 + n2.0) * k, p[i].1 + (n1.1 + n2.1) * k));
        }
    }
    let m = p.len() - 1;
    let nl = left(p[m - 1], p[m]);
    out.push((p[m].0 + nl.0 * d, p[m].1 + nl.1 * d));
    out
}

/// An open polyline lengthened by `ext` at both ends along its end segments.
pub fn extend_open_xy(poly: &[(f64, f64)], ext: f64) -> Vec<(f64, f64)> {
    if poly.len() < 2 || ext <= 0.0 {
        return poly.to_vec();
    }
    let dir = |a: (f64, f64), b: (f64, f64)| {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l = dx.plane_len(dy).max(1e-12);
        (dx / l, dy / l)
    };
    let m = poly.len() - 1;
    let (t0, t1) = (dir(poly[1], poly[0]), dir(poly[m - 1], poly[m]));
    let mut out = Vec::with_capacity(poly.len() + 2);
    out.push((poly[0].0 + t0.0 * ext, poly[0].1 + t0.1 * ext));
    out.extend_from_slice(poly);
    out.push((poly[m].0 + t1.0 * ext, poly[m].1 + t1.1 * ext));
    out
}

#[cfg(test)]
mod open_tests {
    use super::*;

    /// An L turning right (0,0)→(10,0)→(10,-10): the left offset runs round
    /// the corner on an arc of radius d about (10,0).
    #[test]
    fn right_turn_gets_an_arc() {
        let o = offset_open_left_xy(&[(0.0, 0.0), (10.0, 0.0), (10.0, -10.0)], 1.0);
        assert_eq!(o.first(), Some(&(0.0, 1.0)));
        assert_eq!(o.last(), Some(&(11.0, -10.0)));
        for q in &o[1..o.len() - 1] {
            assert!(((q.0 - 10.0).plane_len(q.1) - 1.0).abs() < 1e-9, "{q:?}");
        }
    }

    /// Turning left the offset lines meet in one point (1 off both edges).
    #[test]
    fn left_turn_gets_a_miter() {
        let o = offset_open_left_xy(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)], 1.0);
        assert_eq!(o.len(), 3);
        assert!((o[1].0 - 9.0).abs() < 1e-9 && (o[1].1 - 1.0).abs() < 1e-9, "{:?}", o[1]);
    }

    #[test]
    fn extension_follows_the_end_segments() {
        let e = extend_open_xy(&[(0.0, 0.0), (10.0, 0.0), (10.0, 5.0)], 2.0);
        assert_eq!(e.first(), Some(&(-2.0, 0.0)));
        assert_eq!(e.last(), Some(&(10.0, 7.0)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn square_grows_outward() {
        let sq = vec![(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)];
        let off = offset_closed_xy(&sq, 2.0);
        assert!(off.len() >= 4);
        let xs: Vec<f64> = off.iter().map(|p| p.0).collect();
        let ys: Vec<f64> = off.iter().map(|p| p.1).collect();
        let xmin = xs.iter().cloned().fold(f64::INFINITY, f64::min);
        let xmax = xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        let ymin = ys.iter().cloned().fold(f64::INFINITY, f64::min);
        let ymax = ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        assert!((xmin + 2.0).abs() < 0.6, "xmin={xmin}");
        assert!((xmax - 12.0).abs() < 0.6, "xmax={xmax}");
        assert!((ymin + 2.0).abs() < 0.6, "ymin={ymin}");
        assert!((ymax - 12.0).abs() < 0.6, "ymax={ymax}");
    }

    #[test]
    fn square_shrinks_inward() {
        let sq = vec![(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 20.0)];
        let off = offset_closed_xy(&sq, -3.0);
        let xs: Vec<f64> = off.iter().map(|p| p.0).collect();
        let xmin = xs.iter().cloned().fold(f64::INFINITY, f64::min);
        let xmax = xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        assert!((xmin - 3.0).abs() < 0.8, "xmin={xmin}");
        assert!((xmax - 17.0).abs() < 0.8, "xmax={xmax}");
    }

    #[test]
    fn bowtie_splits_into_simple_rings() {
        // Self-intersecting input (figure-8 / bowtie).
        let bow = vec![
            (0.0, 0.0),
            (10.0, 10.0),
            (10.0, 0.0),
            (0.0, 10.0),
            (0.0, 0.0),
        ];
        assert!(has_self_intersection(&bow));
        let rings = extract_simple_rings(&bow);
        assert!(rings.len() >= 2, "expected ≥2 rings, got {}", rings.len());
        for r in &rings {
            assert!(
                !has_self_intersection(r),
                "ring still self-intersects: {r:?}"
            );
        }
    }

    #[test]
    fn concave_grow_has_no_self_intersection() {
        let concave = vec![
            (0.0, 0.0),
            (20.0, 0.0),
            (20.0, 8.0),
            (12.0, 8.0),
            (12.0, 12.0),
            (20.0, 12.0),
            (20.0, 20.0),
            (0.0, 20.0),
        ];
        let rings = offset_closed_xy_multi(&concave, 2.0);
        assert!(!rings.is_empty());
        for r in &rings {
            assert!(
                !has_self_intersection(r),
                "offset ring self-intersects: {r:?}"
            );
            assert!(r.len() >= 4);
        }
    }

    /// 100 × 56 plate with a notch 8 wide and 4 deep in both long edges: a
    /// cutter wider than the notch passes it, its centre never closer to the
    /// outline than its radius (the raw miter dipped to 2.83 mm for Ø12).
    #[test]
    fn a_cutter_wider_than_a_notch_stays_out_of_it() {
        let notched = |w: f64| {
            vec![
                (-50.0, -28.0), (-w, -28.0), (-w, -24.0), (w, -24.0), (w, -28.0), (50.0, -28.0),
                (50.0, 28.0), (w, 28.0), (w, 24.0), (-w, 24.0), (-w, 28.0), (-50.0, 28.0),
            ]
        };
        for (w, r) in [(4.0, 6.0), (4.0, 5.0), (4.0, 4.5), (4.0, 8.0), (4.0, 6.3), (5.0, 6.0), (3.0, 6.0), (4.0, 3.0)] {
            for reversed in [false, true] {
                let mut p = notched(w);
                if reversed {
                    p.reverse();
                }
                let rings = offset_closed_xy_multi(&p, r);
                assert_eq!(rings.len(), 1, "notch {w}, r {r}");
                let ring = &rings[0];
                assert_eq!(polygon::signed_area(ring) > 0.0, polygon::signed_area(&p) > 0.0);
                let mut near = f64::INFINITY;
                for s in ring.windows(2) {
                    for k in 0..=100 {
                        let t = k as f64 / 100.0;
                        let q = (s[0].0 + t * (s[1].0 - s[0].0), s[0].1 + t * (s[1].1 - s[0].1));
                        near = near.min(dist_point_to_poly_boundary(q.0, q.1, &p));
                    }
                }
                // The chords of the corner arcs (as for the inward offset).
                assert!((near - r).abs() < super::super::CIRCLE_SAGITTA_MM + 1e-3, "notch {w}, r {r}: {near}");
            }
        }
    }

    #[test]
    fn sharp_corner_miter_limited() {
        // Very sharp V tip.
        let sharp = vec![(0.0, 0.0), (10.0, 0.1), (0.0, 0.2), (0.0, 0.0)];
        let rings = offset_closed_xy_multi(&sharp, 1.0);
        assert!(!rings.is_empty());
        for r in &rings {
            assert!(!has_self_intersection(r));
        }
    }

    #[test]
    fn segment_through_square_detected() {
        let sq = vec![
            (-5.0, -5.0),
            (5.0, -5.0),
            (5.0, 5.0),
            (-5.0, 5.0),
            (-5.0, -5.0),
        ];
        assert!(segment_hits_polygon((-10.0, 0.0), (10.0, 0.0), &sq));
        assert!(!segment_hits_polygon((-10.0, 8.0), (10.0, 8.0), &sq));
    }

    #[test]
    fn segment_through_circle_detected() {
        assert!(segment_hits_circle(
            (-10.0, 0.0),
            (10.0, 0.0),
            0.0,
            0.0,
            3.0
        ));
        assert!(!segment_hits_circle(
            (-10.0, 8.0),
            (10.0, 8.0),
            0.0,
            0.0,
            3.0
        ));
    }
}

#[cfg(test)]
mod exact_inward_tests {
    use super::*;

    fn dist_to_ring(p: (f64, f64), ring: &[(f64, f64)]) -> f64 {
        ring.windows(2)
            .map(|w| {
                let (a, b) = (w[0], w[1]);
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let l2 = dx * dx + dy * dy;
                let t = if l2 < 1e-18 { 0.0 } else { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0) };
                (a.0 + dx * t - p.0).plane_len(a.1 + dy * t - p.1)
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// Accepted 2026-12-06: the pocket wall x = 70 meets a bore notch
    /// (half circle r 3 about (70, 0) bulging inwards) — the old miter shot a
    /// spike to x 66.68; now no point lies beyond the offset wall x 63.4 and
    /// every point keeps the offset from the outline. A rectangle keeps its
    /// sharp corners.
    #[test]
    fn inward_offset_has_no_spike_at_a_notch_and_keeps_square_corners() {
        let mut notch = vec![(70.0, 3.0), (70.0, 25.0), (-70.0, 25.0), (-70.0, -25.0), (70.0, -25.0), (70.0, -3.0)];
        for k in 1..8 {
            let a = -std::f64::consts::FRAC_PI_2 - std::f64::consts::PI * k as f64 / 8.0;
            notch.push((70.0 + 3.0 * a.cos(), 3.0 * a.sin()));
        }
        notch.push((70.0, 3.0));
        let rings = offset_closed_xy_inward_multi(&notch, -6.6);
        assert_eq!(rings.len(), 1);
        let r = &rings[0];
        assert!(r.iter().all(|p| p.0 <= 63.4 + 1e-3), "{r:?}");
        assert!(r.iter().all(|p| dist_to_ring(*p, &notch) >= 6.6 - 0.02), "{r:?}");
        // The arc about the bore centre at the offset wall: y ≈ ±6.97.
        assert!(r.iter().any(|p| (p.0 - 63.4).abs() < 1e-3 && (p.1.abs() - 6.97).abs() < 0.05), "{r:?}");
        let rect = [(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (0.0, 20.0), (0.0, 0.0)];
        let rr = &offset_closed_xy_inward_multi(&rect, -5.0)[0];
        let mut corners: Vec<(i64, i64)> = rr.iter().map(|p| ((p.0 * 1000.0).round() as i64, (p.1 * 1000.0).round() as i64)).collect();
        corners.sort();
        corners.dedup();
        assert_eq!(corners, vec![(5000, 5000), (5000, 15000), (35000, 5000), (35000, 15000)]);
        // Orientation follows the input; past the collapse: empty.
        let cw: Vec<(f64, f64)> = rect.iter().rev().cloned().collect();
        assert!(polygon::signed_area(&offset_closed_xy_inward_multi(&cw, -5.0)[0]) < 0.0);
        assert!(offset_closed_xy_inward_multi(&rect, -10.0).is_empty());
    }
}


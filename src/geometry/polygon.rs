//! Plane rings and segments: the one place for area, inside, distance and
//! hull. A ring is closed by itself; a last point equal to the first does no
//! harm. Points are `(f64, f64)` or `DVec2`.

use crate::geometry::portable::PlaneLength;
/// Signed area of a ring, counter-clockwise positive.
pub fn signed_area<P: Copy + Into<(f64, f64)>>(ring: &[P]) -> f64 {
    let n = ring.len();
    (0..n)
        .map(|i| {
            let (a, b): ((f64, f64), (f64, f64)) = (ring[i].into(), ring[(i + 1) % n].into());
            a.0 * b.1 - b.0 * a.1
        })
        .fold(0.0, |s, v| s + v)
        * 0.5
}

/// Does `p` lie in the ring? Either answer on its edge.
pub fn contains<P: Copy + Into<(f64, f64)>>(ring: &[P], p: impl Into<(f64, f64)>) -> bool {
    let (x, y) = p.into();
    let Some(last) = ring.last() else { return false };
    let mut inside = false;
    let (mut xj, mut yj) = (*last).into();
    for q in ring {
        let (xi, yi) = (*q).into();
        if (yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi {
            inside = !inside;
        }
        (xj, yj) = (xi, yi);
    }
    inside
}

/// Point of the segment `a`–`b` nearest to `p`.
pub fn closest_on_segment(a: (f64, f64), b: (f64, f64), p: (f64, f64)) -> (f64, f64) {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l2 = dx * dx + dy * dy;
    if l2 < 1e-24 {
        return a;
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0);
    (a.0 + t * dx, a.1 + t * dy)
}

/// Distance of `p` from the segment `a`–`b`.
pub fn segment_distance(a: (f64, f64), b: (f64, f64), p: (f64, f64)) -> f64 {
    let c = closest_on_segment(a, b, p);
    (p.0 - c.0).plane_len(p.1 - c.1)
}

/// Distance of `p` from the edge of the ring; infinite without a point.
pub fn edge_distance(ring: &[(f64, f64)], p: (f64, f64)) -> f64 {
    let n = ring.len();
    (0..n).map(|i| segment_distance(ring[i], ring[(i + 1) % n], p)).fold(f64::INFINITY, f64::min)
}

/// Convex hull (monotone chain), counter-clockwise, open; the points
/// themselves where there are fewer than three.
pub fn convex_hull(points: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut p = points.to_vec();
    p.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    p.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-12 && (a.1 - b.1).abs() < 1e-12);
    if p.len() < 3 {
        return p;
    }
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0);
    let half = |points: &mut dyn Iterator<Item = (f64, f64)>| {
        let mut out: Vec<(f64, f64)> = Vec::new();
        for q in points {
            while out.len() >= 2 && cross(out[out.len() - 2], out[out.len() - 1], q) <= 0.0 {
                out.pop();
            }
            out.push(q);
        }
        out.pop();
        out
    };
    let mut hull = half(&mut p.iter().copied());
    hull.extend(half(&mut p.iter().rev().copied()));
    hull
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DVec2, dvec2};

    const L: [(f64, f64); 6] = [(0.0, 0.0), (4.0, 0.0), (4.0, 1.0), (1.0, 1.0), (1.0, 3.0), (0.0, 3.0)];

    #[test]
    fn area_and_inside_of_an_l() {
        assert_eq!(signed_area(&L), 6.0);
        let mut back = L;
        back.reverse();
        assert_eq!(signed_area(&back), -6.0);
        let closed: Vec<DVec2> = L.iter().chain(&L[..1]).map(|p| DVec2::from(*p)).collect();
        assert_eq!(signed_area(&closed), 6.0);
        for ring in [&L.map(DVec2::from)[..], &closed] {
            assert!(contains(ring, dvec2(0.5, 2.0)) && contains(ring, (3.0, 0.5)));
            assert!(!contains(ring, (2.0, 2.0)) && !contains(ring, (-1.0, 0.5)) && !contains(ring, (5.0, 0.5)));
        }
        assert!(!contains::<(f64, f64)>(&[], (0.0, 0.0)));
        assert_eq!(signed_area::<(f64, f64)>(&[]), 0.0);
    }

    #[test]
    fn nearest_on_a_segment() {
        assert_eq!(closest_on_segment((0.0, 0.0), (10.0, 0.0), (4.0, 3.0)), (4.0, 0.0));
        assert_eq!(segment_distance((0.0, 0.0), (10.0, 0.0), (13.0, 4.0)), 5.0);
        assert_eq!(segment_distance((1.0, 1.0), (1.0, 1.0), (4.0, 5.0)), 5.0);
        assert_eq!(edge_distance(&L, (0.5, 2.0)), 0.5);
        // The closing edge too.
        assert_eq!(edge_distance(&L, (-2.0, 1.5)), 2.0);
        assert_eq!(edge_distance(&[], (0.0, 0.0)), f64::INFINITY);
    }

    #[test]
    fn hull_of_an_l() {
        assert_eq!(convex_hull(&L), [(0.0, 0.0), (4.0, 0.0), (4.0, 1.0), (1.0, 3.0), (0.0, 3.0)]);
        assert_eq!(convex_hull(&[(1.0, 0.0), (0.0, 0.0), (1.0, 0.0)]), [(0.0, 0.0), (1.0, 0.0)]);
    }
}

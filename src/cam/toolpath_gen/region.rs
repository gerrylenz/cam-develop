//! Cut-region geometry: projected stock/feature silhouettes (not AABB rectangles).
//!
//! Used by FaceMilling / StockClearing path generation. Scan AABBs are only coarse
//! outer bounds; machining regions are polygons in cut-local XY.

use super::CutFrame;
use super::poly_offset::offset_closed_xy;
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;

/// Project AABB corners into cut XY and return the convex hull (box silhouette).
pub fn stock_silhouette_cut_xy(bb: &Aabb, frame: &CutFrame) -> Vec<(f64, f64)> {
    let corners = [
        DVec3::new(bb.min.x, bb.min.y, bb.min.z),
        DVec3::new(bb.min.x, bb.min.y, bb.max.z),
        DVec3::new(bb.min.x, bb.max.y, bb.min.z),
        DVec3::new(bb.min.x, bb.max.y, bb.max.z),
        DVec3::new(bb.max.x, bb.min.y, bb.min.z),
        DVec3::new(bb.max.x, bb.min.y, bb.max.z),
        DVec3::new(bb.max.x, bb.max.y, bb.min.z),
        DVec3::new(bb.max.x, bb.max.y, bb.max.z),
    ];
    let mut pts: Vec<(f64, f64)> = corners
        .iter()
        .map(|c| {
            let d = *c - frame.origin;
            (d.dot(frame.x), d.dot(frame.y))
        })
        .collect();
    convex_hull_xy(&mut pts)
}

/// Feature region as cut-XY polygon: ordered boundary if ≥3 pts (keeps notches),
/// else AABB silhouette / half-extent rect.
pub fn feature_silhouette_cut_xy(
    bounds: Option<&Aabb>,
    boundary_world: &[DVec3],
    frame: &CutFrame,
    hx: f64,
    hy: f64,
) -> Vec<(f64, f64)> {
    if boundary_world.len() >= 3 {
        let mut pts: Vec<(f64, f64)> = boundary_world
            .iter()
            .map(|c| {
                let d = *c - frame.origin;
                (d.dot(frame.x), d.dot(frame.y))
            })
            .collect();
        pts.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9);
        if pts.len() >= 3 {
            let first = pts[0];
            if pts
                .last()
                .map(|l| (l.0 - first.0).hypot(l.1 - first.1) > 1e-9)
                != Some(false)
            {
                pts.push(first);
            }
            return pts;
        }
    }
    if let Some(bb) = bounds {
        return stock_silhouette_cut_xy(bb, frame);
    }
    vec![(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy), (-hx, -hy)]
}

/// Expand (positive) or shrink polygon for tool-center / lead.
pub fn offset_region(poly: &[(f64, f64)], delta: f64) -> Vec<(f64, f64)> {
    if poly.len() < 3 {
        return Vec::new();
    }
    offset_closed_xy(poly, delta)
}

/// Axis-aligned bbox of a cut-XY polygon (coarse scan range only).
pub fn polygon_aabb(poly: &[(f64, f64)]) -> Option<(f64, f64, f64, f64)> {
    if poly.len() < 2 {
        return None;
    }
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
    if !x0.is_finite() || x1 - x0 < 1e-9 || y1 - y0 < 1e-9 {
        None
    } else {
        Some((x0, x1, y0, y1))
    }
}

/// Monotone-chain convex hull. Output closed (first==last) when ≥1 point.
pub fn convex_hull_xy(pts: &mut [(f64, f64)]) -> Vec<(f64, f64)> {
    if pts.len() < 2 {
        return pts.to_vec();
    }
    let mut pts: Vec<(f64, f64)> = pts.to_vec();
    pts.sort_by(|a, b| {
        a.0.partial_cmp(&b.0)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
    });
    pts.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-12 && (a.1 - b.1).abs() < 1e-12);
    if pts.len() < 2 {
        return pts;
    }
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    let mut lower = Vec::new();
    for &p in pts.iter() {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper = Vec::new();
    for &p in pts.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    if !lower.is_empty() {
        let first = lower[0];
        if lower
            .last()
            .map(|l| (l.0 - first.0).hypot(l.1 - first.1) > 1e-9)
            != Some(false)
        {
            lower.push(first);
        }
    }
    lower
}

/// Clip horizontal line `y = y_const`, x in [x_lo, x_hi], to polygon. Returns (x_start, x_end) segments.
pub fn clip_hline_to_polygon(x_lo: f64, x_hi: f64, y: f64, poly: &[(f64, f64)]) -> Vec<(f64, f64)> {
    if poly.len() < 3 || x_hi < x_lo {
        return Vec::new();
    }
    let mut xs = Vec::new();
    let n = if (poly[0].0 - poly[poly.len() - 1].0).hypot(poly[0].1 - poly[poly.len() - 1].1) < 1e-9
    {
        poly.len() - 1
    } else {
        poly.len()
    };
    if n < 3 {
        return Vec::new();
    }
    for i in 0..n {
        let (x0, y0) = poly[i];
        let (x1, y1) = poly[(i + 1) % n];
        if (y0 - y).abs() < 1e-12 && (y1 - y).abs() < 1e-12 {
            xs.push(x0.min(x1));
            xs.push(x0.max(x1));
            continue;
        }
        if (y0 <= y && y1 > y) || (y1 <= y && y0 > y) {
            let t = (y - y0) / (y1 - y0);
            xs.push(x0 + t * (x1 - x0));
        }
    }
    if xs.is_empty() {
        return Vec::new();
    }
    xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let mut out = Vec::new();
    let mut i = 0;
    while i + 1 < xs.len() {
        let a = xs[i].max(x_lo);
        let b = xs[i + 1].min(x_hi);
        if b - a > 1e-6 {
            let mid = 0.5 * (a + b);
            if point_in_poly(mid, y, poly) {
                out.push((a, b));
            }
        }
        i += 2;
    }
    out
}

pub(crate) fn point_in_poly(x: f64, y: f64, poly: &[(f64, f64)]) -> bool {
    let n = if (poly[0].0 - poly[poly.len() - 1].0).hypot(poly[0].1 - poly[poly.len() - 1].1) < 1e-9
    {
        poly.len() - 1
    } else {
        poly.len()
    };
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = poly[i];
        let (xj, yj) = poly[j];
        if ((yi > y) != (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi + 1e-30) + xi) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;

    #[test]
    fn box_silhouette_not_just_aabb_extremes_when_tilted() {
        let bb = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(10.0, 20.0, 5.0),
        };
        let z = dvec3(0.0, 0.5, 0.866).normalize();
        let frame = CutFrame::from_approach(dvec3(5.0, 10.0, 2.5), z);
        let hull = stock_silhouette_cut_xy(&bb, &frame);
        assert!(hull.len() >= 4, "hull len {}", hull.len());
        let (x0, x1, y0, y1) = polygon_aabb(&hull).unwrap();
        let aabb_area = (x1 - x0) * (y1 - y0);
        let mut area = 0.0;
        for i in 0..hull.len() - 1 {
            area += hull[i].0 * hull[i + 1].1 - hull[i + 1].0 * hull[i].1;
        }
        area = area.abs() * 0.5;
        assert!(
            area <= aabb_area + 1e-6,
            "hull area {area} should be ≤ AABB area {aabb_area}"
        );
    }

    #[test]
    fn hline_clip_square() {
        let poly = [
            (-5.0, -5.0),
            (5.0, -5.0),
            (5.0, 5.0),
            (-5.0, 5.0),
            (-5.0, -5.0),
        ];
        let segs = clip_hline_to_polygon(-10.0, 10.0, 0.0, &poly);
        assert_eq!(segs.len(), 1);
        assert!((segs[0].0 - (-5.0)).abs() < 1e-6);
        assert!((segs[0].1 - 5.0).abs() < 1e-6);
    }

    #[test]
    fn feature_boundary_keeps_l_notch() {
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 0.0), DVec3::Z);
        let boundary = [
            dvec3(0.0, 0.0, 0.0),
            dvec3(30.0, 0.0, 0.0),
            dvec3(30.0, 10.0, 0.0),
            dvec3(10.0, 10.0, 0.0),
            dvec3(10.0, 25.0, 0.0),
            dvec3(0.0, 25.0, 0.0),
        ];
        let poly = feature_silhouette_cut_xy(None, &boundary, &frame, 20.0, 20.0);
        assert!(poly.len() >= 6);
        // Missing corner of L must be outside polygon.
        assert!(!point_in_poly(20.0, 20.0, &poly));
        assert!(point_in_poly(5.0, 5.0, &poly));
    }

    #[test]
    fn tilted_hex_silhouette_tighter_than_aabb_hline() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(40.0, 30.0, 10.0),
        };
        let z = dvec3(0.35, 0.45, 0.82).normalize();
        let frame = CutFrame::from_approach(dvec3(20.0, 15.0, 5.0), z);
        let hull = stock_silhouette_cut_xy(&stock, &frame);
        assert!(
            hull.len() >= 6,
            "expected hex+ silhouette, got {}",
            hull.len()
        );
        let (xa, xb, ya, yb) = polygon_aabb(&hull).unwrap();
        let y_corner = yb - 0.05 * (yb - ya);
        let poly_len: f64 = clip_hline_to_polygon(xa, xb, y_corner, &hull)
            .iter()
            .map(|(a, b)| b - a)
            .sum();
        let rect_len = xb - xa;
        assert!(
            poly_len + 1.0 < rect_len,
            "polygon clip {poly_len} must be tighter than AABB extremes {rect_len}"
        );
    }
}

//! G2/G3 arc tessellation in the XY plane (G17) — Phase 22.
//!
//! Arcs are expanded to chord polylines so playback / height-field stay
//! segment-based. Exact circular motion is not retained after import.

use glam::{DVec3, dvec3};

/// Tessellate a circular arc in XY from `start` to `end`.
///
/// `center` is the arc centre (Z taken from `start` for intermediate points;
/// Z interpolates linearly start→end). `clockwise` = G2.
pub fn tessellate_arc_xy(
    start: DVec3,
    end: DVec3,
    center: DVec3,
    clockwise: bool,
    chord_tol: f64,
) -> Vec<DVec3> {
    let c = dvec3(center.x, center.y, start.z);
    let v0 = dvec3(start.x - c.x, start.y - c.y, 0.0);
    let v1 = dvec3(end.x - c.x, end.y - c.y, 0.0);
    let r0 = v0.length();
    let r1 = v1.length();
    if r0 < 1e-9 || r1 < 1e-9 {
        return vec![end];
    }
    // Use mean radius; slight IJK rounding is common.
    let r = (r0 + r1) * 0.5;
    let a0 = v0.y.atan2(v0.x);
    let a1 = v1.y.atan2(v1.x);
    let tau = std::f64::consts::TAU;
    let mut sweep = a1 - a0;
    if clockwise {
        while sweep >= 0.0 {
            sweep -= tau;
        }
        while sweep < -tau {
            sweep += tau;
        }
    } else {
        while sweep <= 0.0 {
            sweep += tau;
        }
        while sweep > tau {
            sweep -= tau;
        }
    }
    // Full circle if start≈end.
    if (start.x - end.x).abs() < 1e-9 && (start.y - end.y).abs() < 1e-9 && sweep.abs() < 1e-9 {
        sweep = if clockwise { -tau } else { tau };
    }

    let chord_tol = chord_tol.max(1e-4);
    // chord length ≈ 2 r sin(dθ/2) ≤ tol  →  dθ ≤ 2 asin(tol/(2r))
    let max_step = if r > chord_tol {
        (2.0 * (chord_tol / (2.0 * r)).clamp(0.0, 1.0).asin()).max(1e-3)
    } else {
        std::f64::consts::FRAC_PI_8
    };
    let n = ((sweep.abs() / max_step).ceil() as usize).clamp(2, 256);

    let mut out = Vec::with_capacity(n);
    for i in 1..=n {
        let t = i as f64 / n as f64;
        let a = a0 + sweep * t;
        let z = start.z + (end.z - start.z) * t;
        out.push(dvec3(c.x + r * a.cos(), c.y + r * a.sin(), z));
    }
    // Snap last point to programmed end.
    if let Some(last) = out.last_mut() {
        *last = end;
    }
    out
}

/// Resolve arc centre from radius word `R` (XY plane).
/// Negative R selects the long arc (>180°).
pub fn center_from_radius_xy(
    start: DVec3,
    end: DVec3,
    radius: f64,
    clockwise: bool,
) -> Option<DVec3> {
    let dx = end.x - start.x;
    let dy = end.y - start.y;
    let chord = (dx * dx + dy * dy).sqrt();
    if chord < 1e-12 {
        return None;
    }
    let r = radius.abs();
    if r * 2.0 + 1e-9 < chord {
        return None; // impossible
    }
    let mid = dvec3((start.x + end.x) * 0.5, (start.y + end.y) * 0.5, start.z);
    let h = (r * r - (chord * 0.5).powi(2)).max(0.0).sqrt();
    let ux = dx / chord;
    let uy = dy / chord;
    // Perpendicular
    let px = -uy;
    let py = ux;
    // Two possible centres; pick by G2/G3 and R sign.
    let long_arc = radius < 0.0;
    // For CCW (G3) short arc, centre is to the left of start→end.
    let left = dvec3(mid.x + px * h, mid.y + py * h, start.z);
    let right = dvec3(mid.x - px * h, mid.y - py * h, start.z);
    // Perp "left" of start→end (+90°). Short G2 (CW) bulges above for
    // left→right travel → centre below (= right). Short G3 → centre above (= left).
    let use_left = match (clockwise, long_arc) {
        (true, false) => false, // G2 short
        (true, true) => true,   // G2 long
        (false, false) => true, // G3 short
        (false, true) => false, // G3 long
    };
    Some(if use_left { left } else { right })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quarter_circle_ccw() {
        let start = dvec3(10.0, 0.0, 0.0);
        let end = dvec3(0.0, 10.0, 0.0);
        let center = dvec3(0.0, 0.0, 0.0);
        let pts = tessellate_arc_xy(start, end, center, false, 0.05);
        assert!(pts.len() >= 2);
        let last = *pts.last().unwrap();
        assert!((last.x - end.x).abs() < 1e-9);
        assert!((last.y - end.y).abs() < 1e-9);
        // Midpoint should be near 45°
        let mid = pts[pts.len() / 2];
        assert!(mid.x > 0.0 && mid.y > 0.0);
    }

    #[test]
    fn radius_center_short_g3() {
        let start = dvec3(0.0, 0.0, 0.0);
        let end = dvec3(10.0, 0.0, 0.0);
        let c = center_from_radius_xy(start, end, 10.0, false).unwrap();
        // Short G3 left→right bulges above → centre above
        assert!(c.y > 0.0);
        assert!((c.x - 5.0).abs() < 1e-6);
    }
}

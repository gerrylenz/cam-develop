//! Arcs `G2` / `G3` (XY plane, centre `I J`, optional helical Z) in place
//! of runs of feed moves that lie on a circle or a helix.
//!
//! The checked path stays the polyline; an arc replaces a run only when it
//! stays close to it:
//! - every point of the run within [`POINT_TOL_MM`] of the arc (radius and
//!   Z, Z linear in the angle as LinuxCNC moves a helix);
//! - the arc between two neighbouring points within [`SAGITTA_TOL_MM`] of
//!   their chord;
//! so the arc leaves the polyline by less than 0.007 mm, below the path
//! blending the program allows anyway (`G64 P0.01`).
//!
//! The written centre has 4 decimals as every coordinate; start and end
//! radius about it then differ by far less than LinuxCNC accepts
//! (`interp_arc.cc`, `arc_data_ijk`: 0.028 mm by default, at least
//! 0.001 mm); [`RADIUS_DIFF_MM`] is kept. No full circles (no `P` word).

use crate::geometry::portable::PlaneLength;
use glam::DVec3;
use std::f64::consts::TAU;

/// Point of the run ↔ arc (radius, Z) [mm].
pub const POINT_TOL_MM: f64 = 0.002;
/// Arc ↔ chord between two neighbouring points [mm].
pub const SAGITTA_TOL_MM: f64 = 0.005;
/// Start ↔ end radius about the written centre [mm].
pub const RADIUS_DIFF_MM: f64 = 0.0005;
/// Radii outside this range stay lines [mm].
pub const MIN_RADIUS_MM: f64 = 0.05;
pub const MAX_RADIUS_MM: f64 = 2000.0;
/// Largest sweep of one arc [rad] (no full circle).
pub const MAX_SWEEP: f64 = 350.0 / 360.0 * TAU;
/// Fewest moves an arc replaces.
pub const MIN_MOVES: usize = 3;

/// One arc from `start` to `end` about `center` (XY), counter-clockwise
/// (`G3`) or clockwise (`G2`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Arc {
    pub start: DVec3,
    pub end: DVec3,
    pub center: (f64, f64),
    pub ccw: bool,
}

fn round4(v: f64) -> f64 {
    crate::geometry::portable::round_to(v, 4)
}

/// Centre of the circle through three XY points.
fn circle_center(a: DVec3, b: DVec3, c: DVec3) -> Option<(f64, f64)> {
    let d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if d.abs() < 1e-12 {
        return None;
    }
    let (a2, b2, c2) = (a.x * a.x + a.y * a.y, b.x * b.x + b.y * b.y, c.x * c.x + c.y * c.y);
    Some(((a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d, (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d))
}

impl Arc {
    fn angle(&self, p: DVec3) -> f64 {
        (p.y - self.center.1).atan2(p.x - self.center.0)
    }

    fn radius_at(&self, p: DVec3) -> f64 {
        (p.x - self.center.0).plane_len(p.y - self.center.1)
    }

    /// Swept angle from the start [rad, ≥ 0 in the arc's direction] of
    /// the direction to `p`, in (0, 2π].
    fn swept_to(&self, p: DVec3) -> f64 {
        let d = self.angle(p) - self.angle(self.start);
        let d = if self.ccw { d } else { -d };
        let d = d.rem_euclid(TAU);
        if d < 1e-12 { TAU } else { d }
    }

    /// The whole sweep [rad].
    pub fn sweep(&self) -> f64 {
        self.swept_to(self.end)
    }

    /// Does this arc stand for the run `pts` (start … end, the start and
    /// end of the arc exactly)? See the module notes.
    pub fn covers(&self, pts: &[DVec3]) -> bool {
        let (Some(first), Some(last)) = (pts.first(), pts.last()) else {
            return false;
        };
        if pts.len() < MIN_MOVES + 1 || (*first - self.start).length() > 1e-9 || (*last - self.end).length() > 1e-9 {
            return false;
        }
        let r = self.radius_at(self.start);
        if !(MIN_RADIUS_MM..=MAX_RADIUS_MM).contains(&r) || (self.radius_at(self.end) - r).abs() > RADIUS_DIFF_MM {
            return false;
        }
        let total = self.sweep();
        if !(total > 0.0 && total <= MAX_SWEEP) {
            return false;
        }
        let dz = self.end.z - self.start.z;
        let mut prev = 0.0_f64;
        for (k, p) in pts.iter().enumerate() {
            let s = if k == 0 { 0.0 } else if k + 1 == pts.len() { total } else { self.swept_to(*p) };
            // In order along the arc, never back.
            if k > 0 && !(s > prev + 1e-12 && s <= total + 1e-12) {
                return false;
            }
            if (self.radius_at(*p) - r).abs() > POINT_TOL_MM {
                return false;
            }
            if (p.z - (self.start.z + dz * s / total)).abs() > POINT_TOL_MM {
                return false;
            }
            if k > 0 && r * (1.0 - (0.5 * (s - prev)).cos()) > SAGITTA_TOL_MM {
                return false;
            }
            prev = s;
        }
        true
    }

    /// The arc through the run `pts` (from its start, the current
    /// position): centre through start, middle and end point, rounded to
    /// the written 4 decimals. `None` when the run is no such arc.
    pub fn fit(pts: &[DVec3]) -> Option<Self> {
        if pts.len() < MIN_MOVES + 1 {
            return None;
        }
        let (a, b, c) = (pts[0], pts[pts.len() / 2], pts[pts.len() - 1]);
        let (cx, cy) = circle_center(a, b, c)?;
        let center = (round4(cx), round4(cy));
        // Direction: the turn of the first two moves about the centre.
        let cross = (pts[1].x - a.x) * (a.y - center.1) - (pts[1].y - a.y) * (a.x - center.0);
        let arc = Self { start: a, end: c, center, ccw: cross < 0.0 };
        arc.covers(pts).then_some(arc)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn helix(c: (f64, f64), r: f64, a0: f64, a1: f64, z0: f64, z1: f64, n: usize) -> Vec<DVec3> {
        (0..=n)
            .map(|i| {
                let t = i as f64 / n as f64;
                let a = a0 + (a1 - a0) * t;
                DVec3::new(round4(c.0 + r * a.cos()), round4(c.1 + r * a.sin()), round4(z0 + (z1 - z0) * t))
            })
            .collect()
    }

    #[test]
    fn circles_and_helices_become_arcs() {
        // Quarter circle r 10, 40 chords (sagitta 0.0019): CCW.
        let pts = helix((5.0, 2.0), 10.0, 0.0, 0.5 * std::f64::consts::PI, -1.0, -1.0, 40);
        let a = Arc::fit(&pts).expect("arc");
        assert!(a.ccw && (a.center.0 - 5.0).abs() < 1e-3 && (a.center.1 - 2.0).abs() < 1e-3, "{a:?}");
        // Backwards: CW.
        let back: Vec<_> = pts.iter().rev().copied().collect();
        assert!(!Arc::fit(&back).unwrap().ccw);
        // A helix turn of 300° descending 2 mm.
        let h = helix((0.0, 0.0), 4.0, 0.0, 300f64.to_radians(), 0.0, -2.0, 120);
        assert!(Arc::fit(&h).is_some());
    }

    #[test]
    fn other_runs_stay_lines() {
        // Straight.
        let line: Vec<_> = (0..10).map(|i| DVec3::new(i as f64, 0.5 * i as f64, 0.0)).collect();
        assert!(Arc::fit(&line).is_none());
        // Coarse chords (sagitta 0.38 mm).
        assert!(Arc::fit(&helix((0.0, 0.0), 10.0, 0.0, 1.5, 0.0, 0.0, 4)).is_none());
        // A kink: two arcs of different radius.
        let mut two = helix((0.0, 0.0), 10.0, 0.0, 0.6, 0.0, 0.0, 20);
        two.extend(helix((0.0, 0.0), 10.5, 0.62, 1.2, 0.0, 0.0, 20));
        assert!(Arc::fit(&two).is_none());
        // Z not linear along the arc.
        let mut z = helix((0.0, 0.0), 5.0, 0.0, 1.0, 0.0, 0.0, 20);
        z[10].z -= 0.01;
        assert!(Arc::fit(&z).is_none());
        // A full circle and more: never one arc.
        assert!(Arc::fit(&helix((0.0, 0.0), 5.0, 0.0, TAU, 0.0, -1.0, 200)).is_none());
    }
}

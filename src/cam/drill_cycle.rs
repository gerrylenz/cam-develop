//! LinuxCNC drilling cycles `G81` / `G83` (XY plane, `G98`, `G90`): what
//! the control does with one, after LinuxCNC's interpreter
//! (`rs274ngc/interp_cycles.cc`, `convert_cycle_xy` / `convert_cycle_g81` /
//! `convert_cycle_g83`):
//!
//! - preliminary: from the start height (above R) rapid to R;
//! - G81: feed to Z, rapid back to the start height (G98);
//! - G83: depths R − Q, R − 2Q, … while above Z (each the previous less Q):
//!   feed to it, rapid to R, rapid back down to it plus the peck clearance
//!   (`G83_PECK_CLEARANCE` of the machine's INI — not known here); then
//!   feed to Z and rapid back to the start height.
//!
//! The rapid back down is the only move whose height the program does not
//! fix: it is accepted anywhere in the part of the hole already drilled
//! (between the last depth and R), so the INI value must be positive and
//! smaller than Q.

use crate::cam::toolpath::MotionType;
use glam::DVec3;

/// Deviation of a recomputed peck depth from the path's [mm]: the export
/// writes 4 decimals, LinuxCNC subtracts Q in double.
pub const DEPTH_TOL_MM: f64 = 1e-3;

/// One drilling cycle at (x, y).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DrillCycle {
    pub x: f64,
    pub y: f64,
    /// Retract plane R.
    pub r: f64,
    /// Bottom Z.
    pub bottom: f64,
    /// Peck Q (`None`: G81).
    pub q: Option<f64>,
}

/// One move of an expanded cycle. `free`: the height is the control's
/// (rapid back into the hole): any Z in the range is accepted.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CycleMove {
    pub p: DVec3,
    pub motion: MotionType,
    pub free: Option<(f64, f64)>,
}

impl DrillCycle {
    /// The moves LinuxCNC makes, starting at (x, y, `start_z`) above R
    /// (G98: back to `start_z`). `None` when the cycle is not valid there.
    pub fn expand(&self, start_z: f64) -> Option<Vec<CycleMove>> {
        if !(start_z > self.r && self.r > self.bottom) {
            return None;
        }
        let at = |z: f64| DVec3::new(self.x, self.y, z);
        let mv = |z: f64, motion| CycleMove { p: at(z), motion, free: None };
        let mut out = vec![mv(self.r, MotionType::Rapid)];
        if let Some(q) = self.q {
            if q <= 0.0 {
                return None;
            }
            let mut d = self.r - q;
            while d > self.bottom {
                out.push(mv(d, MotionType::Feed));
                out.push(mv(self.r, MotionType::Rapid));
                out.push(CycleMove { p: at(d), motion: MotionType::Rapid, free: Some((d, self.r)) });
                d -= q;
            }
        }
        out.push(mv(self.bottom, MotionType::Feed));
        out.push(mv(start_z, MotionType::Rapid));
        Some(out)
    }

    /// Do `moves` (each the position and motion of a move, starting after
    /// the start point at `start_z`) equal the expansion within
    /// [`DEPTH_TOL_MM`] (free heights within their range)?
    pub fn matches(&self, start_z: f64, moves: &[(DVec3, MotionType)]) -> bool {
        let Some(exp) = self.expand(start_z) else {
            return false;
        };
        exp.len() == moves.len()
            && exp.iter().zip(moves).all(|(e, (p, m))| {
                *m == e.motion
                    && (p.x - e.p.x).abs() <= 1e-9
                    && (p.y - e.p.y).abs() <= 1e-9
                    && match e.free {
                        Some((lo, hi)) => p.z > lo + 1e-9 && p.z <= hi + 1e-9,
                        None => (p.z - e.p.z).abs() <= DEPTH_TOL_MM,
                    }
            })
    }

    /// The cycle a run of moves is (from the start point at `start_z` on
    /// the same axis): rapid to R, feeds down with rapids to R and back
    /// between them, the last feed to the bottom, rapid back to `start_z`.
    /// Q from the depths (rounded to 4 decimals); `None` if the moves are
    /// no such cycle.
    pub fn recognize(x: f64, y: f64, start_z: f64, moves: &[(DVec3, MotionType)]) -> Option<Self> {
        let (first, rest) = moves.split_first()?;
        if first.1 != MotionType::Rapid {
            return None;
        }
        let r = first.0.z;
        let feeds: Vec<f64> = rest.iter().filter(|(_, m)| *m == MotionType::Feed).map(|(p, _)| p.z).collect();
        let bottom = *feeds.last()?;
        let q = match feeds.len() {
            1 => None,
            n => {
                // The pecks before the bottom: R − kQ.
                let q = (r - feeds[n - 2]) / (n - 1) as f64;
                Some((q * 1e4).round() / 1e4)
            }
        };
        let c = Self { x, y, r, bottom, q };
        c.matches(start_z, moves).then_some(c)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn moves(c: &DrillCycle, start: f64, back: f64) -> Vec<(DVec3, MotionType)> {
        c.expand(start)
            .unwrap()
            .iter()
            .map(|m| (if m.free.is_some() { m.p + DVec3::Z * back } else { m.p }, m.motion))
            .collect()
    }

    #[test]
    fn g81_and_g83_round_trip() {
        let g81 = DrillCycle { x: 1.0, y: 2.0, r: 0.5, bottom: -10.0, q: None };
        assert_eq!(g81.expand(5.0).unwrap().len(), 3);
        assert_eq!(DrillCycle::recognize(1.0, 2.0, 5.0, &moves(&g81, 5.0, 0.0)), Some(g81));
        let g83 = DrillCycle { q: Some(3.0), ..g81 };
        // 0.5 − 3k > −10: −2.5, −5.5, −8.5, then −10.
        let m = moves(&g83, 5.0, 0.2);
        assert_eq!(m.iter().filter(|(_, k)| *k == MotionType::Feed).count(), 4);
        assert_eq!(DrillCycle::recognize(1.0, 2.0, 5.0, &m), Some(g83));
        // The control's own back-off: any height in the drilled part.
        assert!(g83.matches(5.0, &moves(&g83, 5.0, 0.5)));
        assert!(!g83.matches(5.0, &moves(&g83, 5.0, -0.1)), "rapid below the drilled depth");
    }

    #[test]
    fn other_moves_are_no_cycle() {
        let g83 = DrillCycle { x: 0.0, y: 0.0, r: 1.0, bottom: -9.0, q: Some(2.5) };
        let mut m = moves(&g83, 5.0, 0.2);
        // A retract only half way up: no G83.
        m[2].0.z -= 0.3;
        assert!(DrillCycle::recognize(0.0, 0.0, 5.0, &m).is_none());
        // Off the axis.
        let mut m = moves(&g83, 5.0, 0.2);
        m[3].0.x += 0.01;
        assert!(DrillCycle::recognize(0.0, 0.0, 5.0, &m).is_none());
        // Back to another height than the start.
        let mut m = moves(&g83, 5.0, 0.2);
        m.last_mut().unwrap().0.z = 4.0;
        assert!(DrillCycle::recognize(0.0, 0.0, 5.0, &m).is_none());
    }
}

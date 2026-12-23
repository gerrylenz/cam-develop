//! Room for the holder when a tool is picked for work about the rotary axis
//! (Mantel abtragen, Abwickeln, Profil drehfräsen): the chuck with its jaws
//! as they stand, and the stock left beside the cut. The pick prefers a tool
//! whose holder passes them; the export's collision check stays the judge.

use crate::cam::tool::{CuttingToolSpec, ToolMount};
use crate::cam::wrap::WrapJob;
use glam::DVec3;

/// Distance kept between holder and obstacle [mm] (the checks' own margin on
/// the chuck's mesh is below it).
const GAP_MM: f64 = 1.0;
/// Length of the steps the chuck is measured in [mm].
const STEP_MM: f64 = 2.0;

/// The chuck and its jaws about the axis: steps (from, to, radius) along
/// `dir` from `origin` (world).
#[derive(Debug, Clone, Default)]
pub struct ChuckOutline {
    pub origin: DVec3,
    pub dir: DVec3,
    pub steps: Vec<(f64, f64, f64)>,
}

impl ChuckOutline {
    /// From the chuck's triangles (world). A triangle counts with its
    /// farthest corner over its whole length.
    pub fn from_triangles(origin: DVec3, dir: DVec3, tris: impl Iterator<Item = [DVec3; 3]>) -> Self {
        let dir = dir.normalize_or_zero();
        let mut steps: std::collections::BTreeMap<i64, f64> = Default::default();
        for t in tris {
            let at = t.map(|p| {
                let d = p - origin;
                let u = d.dot(dir);
                (u, (d - dir * u).length())
            });
            let lo = at.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let hi = at.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            let r = at.iter().map(|p| p.1).fold(0.0, f64::max);
            if !(lo.is_finite() && hi.is_finite() && r.is_finite()) {
                continue;
            }
            for k in (lo / STEP_MM).floor() as i64..=(hi / STEP_MM).floor() as i64 {
                let s = steps.entry(k).or_insert(0.0);
                *s = s.max(r);
            }
        }
        let steps = steps.into_iter().map(|(k, r)| (k as f64 * STEP_MM, (k + 1) as f64 * STEP_MM, r)).collect();
        Self { origin, dir, steps }
    }
}

/// What stands beside the cut, along the axis of a job: (from, to, radius).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Obstacles(pub Vec<(f64, f64, f64)>);

impl Obstacles {
    /// The chuck, and the stock (its ends `span` along the axis) outside the
    /// stretch `cut` the job works on.
    pub fn new(job: &WrapJob, chuck: Option<&ChuckOutline>, span: Option<(f64, f64)>, cut: (f64, f64)) -> Self {
        let mut out = Vec::new();
        if let Some(c) = chuck {
            let s = c.dir.dot(job.axis.dir);
            if (s.abs() - 1.0).abs() < 1e-6 {
                let at = (c.origin - job.axis.point).dot(job.axis.dir);
                out.extend(c.steps.iter().map(|(a, b, r)| ((at + s * a).min(at + s * b), (at + s * a).max(at + s * b), *r)));
            }
        }
        if let Some((a, b)) = span {
            let r = job.clear_radius();
            out.extend([(a, cut.0.min(b), r), (cut.1.max(a), b, r)].into_iter().filter(|o| o.1 - o.0 > 1e-6));
        }
        Self(out)
    }

    /// The holder of `tool` passes everything with the tip at each of `tips`
    /// (place along the axis, distance from it). Without a holder: yes.
    pub fn cleared_by(&self, tool: &CuttingToolSpec, tips: &[(f64, f64)]) -> bool {
        let Some(m) = tool.mount.as_ref() else { return true };
        let mut z = m.holder_z0();
        for s in &m.segments {
            let r = 0.5 * s.lower_diameter.max(s.upper_diameter) + ToolMount::RADIAL_ALLOWANCE_MM + GAP_MM;
            let hit = tips
                .iter()
                .any(|(u, rho)| self.0.iter().any(|(a, b, high)| a - r < *u && *u < b + r && rho + z < high + GAP_MM));
            if hit {
                return false;
            }
            z += s.height;
        }
        true
    }
}

/// Rundum 3D: the lowest distance from the axis the tip of `tool` may take
/// at `u` along it so that its holder passes everything (0: anywhere).
/// Beside an obstacle the bound falls off over [`FALL_MM`] (room for the
/// checks' own margins, no step down the side of the jaws).
pub fn lowest_tip(obstacles: &Obstacles, tool: &CuttingToolSpec, u: f64) -> f64 {
    let Some(m) = tool.mount.as_ref() else { return 0.0 };
    let mut z = m.holder_z0();
    let mut low = 0.0f64;
    for s in &m.segments {
        let r = 0.5 * s.lower_diameter.max(s.upper_diameter) + ToolMount::RADIAL_ALLOWANCE_MM + GAP_MM;
        for (a, b, high) in &obstacles.0 {
            let off = (a - u).max(u - b).max(0.0) - r;
            if off < FALL_MM {
                let need = high + GAP_MM - z;
                low = low.max(if off <= 0.0 { need } else { need * (1.0 - off / FALL_MM) });
            }
        }
        z += s.height;
    }
    low
}

/// Width beside an obstacle over which [`lowest_tip`] falls to nothing [mm].
pub const FALL_MM: f64 = 5.0;

/// Where a job's outline lies along the machine's axis.
pub fn outline_span(job: &WrapJob) -> (f64, f64) {
    let g = &job.geom;
    let (s, at) = (g.axis_dir.dot(job.axis.dir).signum(), (g.axis_point - job.axis.point).dot(job.axis.dir));
    g.rings
        .iter()
        .flatten()
        .map(|p| at + s * p.0)
        .fold((f64::INFINITY, f64::NEG_INFINITY), |x, u| (x.0.min(u), x.1.max(u)))
}

/// Mantel abtragen and Abwickeln: the deepest tips at both ends of the
/// outline (a free end: as far as the stock goes).
pub fn mantle_tips(job: &WrapJob, tool_radius: f64, span: Option<(f64, f64)>) -> Vec<(f64, f64)> {
    let (mut a, mut b) = outline_span(job);
    let free = match job.geom.mantle {
        Some(f) if job.geom.axis_dir.dot(job.axis.dir) < 0.0 => (f.1, f.0),
        Some(f) => f,
        None => (false, false),
    };
    if let Some(s) = span {
        if free.0 {
            a = a.min(s.0);
        }
        if free.1 {
            b = b.max(s.1);
        }
    }
    let rho = job.geom.floor_radius;
    let (lo, hi) = (a + tool_radius, b - tool_radius);
    if lo <= hi { vec![(lo, rho), (hi, rho)] } else { vec![(0.5 * (a + b), rho)] }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::tool::HolderSegment;
    use crate::scene::object_id::ToolId;

    fn tool(stickout: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(1), "EM12", 12.0);
        t.mount = Some(ToolMount {
            holder: "ER20".into(),
            stickout,
            shank_diameter: 12.0,
            segments: vec![
                HolderSegment { height: 35.0, lower_diameter: 35.0, upper_diameter: 35.0 },
                HolderSegment { height: 200.0, lower_diameter: 80.0, upper_diameter: 80.0 },
            ],
        });
        t
    }

    #[test]
    fn holder_beside_the_jaws() {
        // Jaws up to r 75 ending at u 0; the tip at r 36.
        let o = Obstacles(vec![(-30.0, 0.0, 75.0)]);
        assert!(!o.cleared_by(&tool(30.0), &[(10.0, 36.0)]), "35 mm nut over the jaws at r 65");
        assert!(o.cleared_by(&tool(68.0), &[(10.0, 36.0)]));
        assert!(o.cleared_by(&tool(30.0), &[(45.0, 36.0)]), "away from the jaws");
        // The wide housing above the nut reaches farther.
        assert!(!o.cleared_by(&tool(20.0), &[(30.0, 10.0)]));
        let mut bare = tool(30.0);
        bare.mount = None;
        assert!(o.cleared_by(&bare, &[(10.0, 36.0)]));
    }

    #[test]
    fn chuck_outline_from_triangles() {
        let x = |u: f64, r: f64| DVec3::new(u, 0.0, r);
        // One triangle over 10 mm: its farthest corner all along.
        let c = ChuckOutline::from_triangles(DVec3::ZERO, DVec3::X, [[x(-10.0, 20.0), x(-0.5, 70.0), x(-5.0, 30.0)]].into_iter());
        assert_eq!(c.steps.first().map(|s| s.0), Some(-10.0));
        assert_eq!(c.steps.last().map(|s| s.1), Some(0.0));
        assert!(c.steps.iter().all(|s| (s.2 - 70.0).abs() < 1e-9));
    }
}

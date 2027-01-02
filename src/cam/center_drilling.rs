//! Zentrieren (2026-12-22): a hole spotted with a centre drill before it is
//! drilled, so the drill finds its place and does not wander.
//!
//! The centre drill goes in at feed until its cone is as wide as the hole
//! (the narrowest step of a stepped hole: the bore the drill makes), at most
//! as wide as the centre drill itself; a depth set on the operation is taken
//! instead. A centre drill with a pilot goes in with the pilot and only
//! [`COUNTERSINK`] of its cone, never below the hole's depth. Planned as an operation of its own, or for every hole drilled
//! with a drill at once before the drilling (Setup → Machine: „Centre drill
//! before drilling“); holes milled on a helix get none.

use crate::cam::feature::CamFeature;
use crate::cam::operations::CamOperation;
use crate::cam::tool::{CuttingToolSpec, ToolKind};

/// Point angle of a centre drill without one in the table [°].
pub const DEFAULT_TIP_DEG: f64 = 90.0;

/// How much of the cone follows the pilot [mm]. 2027-01-02: it was the whole
/// cone up to the hole's Ø (7.3 mm for Ø8). A short countersink guides the
/// drill; in a wide 60° cone its outer corners would touch first.
pub const COUNTERSINK: f64 = 0.5;

/// The Ø the drill makes in a hole Ø `primary` with these steps: the
/// narrowest step, else the hole Ø.
pub fn bore_of(primary: f64, steps: &[crate::cam::feature::HoleStep]) -> f64 {
    steps.iter().map(|s| s.diameter).filter(|d| *d > 1e-6).fold(primary, f64::min)
}

/// How deep the centre drill goes [mm]: `set` (the operation's depth) when
/// given, else until the cone of point angle `tip` is as wide as `bore`,
/// at most the tool Ø `tool_d`.
pub fn spot_depth(set: f64, tool_d: f64, tip: Option<f64>, bore: f64) -> f64 {
    if set > 1e-6 {
        return set;
    }
    let cone = if bore > 1e-6 { bore.min(tool_d) } else { tool_d };
    let half = (tip.filter(|a| *a > 1.0 && *a < 179.0).unwrap_or(DEFAULT_TIP_DEG) * 0.5).to_radians();
    (cone * 0.5 / half.tan()).max(0.05)
}

/// How deep `tool` goes in a hole of these steps: `set` when given, else
/// until its cone is as wide as the bore; with a pilot no more than
/// [`COUNTERSINK`] of the cone, within the hole's depth `hole`. A hole no
/// wider than the pilot is only marked by its point.
pub fn depth_with(set: f64, tool: &CuttingToolSpec, primary: f64, hole: f64, steps: &[crate::cam::feature::HoleStep]) -> f64 {
    let bore = bore_of(primary, steps);
    let Some(c) = tool.centre.filter(|_| set <= 1e-6) else {
        return spot_depth(set, tool.diameter, tool.tip_angle_deg, bore);
    };
    let wide = if bore > 1e-6 { bore.min(tool.diameter) } else { c.diameter };
    let floor = steps.iter().map(|s| s.depth.abs()).fold(hole.max(0.0), f64::max);
    let depth = c.height_at(wide).min(c.length + COUNTERSINK);
    (if floor > 1e-6 { depth.min(floor) } else { depth.min(c.length) }).max(0.05)
}

/// [`depth_with`] of `op` with `tool` in `feature`.
pub fn depth_of(op: &CamOperation, feature: &CamFeature, tool: &CuttingToolSpec) -> f64 {
    depth_with(op.depth, tool, feature.dimensions.primary, feature.dimensions.depth, &feature.hole_steps)
}

/// Why `tool` cannot spot `feature`, if it cannot.
pub fn tool_problem(feature: &CamFeature, tool: &CuttingToolSpec) -> Option<String> {
    if tool.kind != ToolKind::CenterDrill {
        return Some(t!("validation.not_center_drill", name = tool.name).into());
    }
    if feature.kind != crate::cam::feature::FeatureKind::Hole {
        return Some(t!("validation.center_not_hole").into());
    }
    None
}

/// The centre drill for a hole Ø `bore`: the smallest one at least as wide
/// as the hole (its cone reaches the hole Ø), else the widest; then the
/// lowest id.
pub fn pick(tools: &[CuttingToolSpec], bore: f64) -> Option<&CuttingToolSpec> {
    let centre = || tools.iter().filter(|t| t.kind == ToolKind::CenterDrill);
    centre()
        .filter(|t| t.diameter + 1e-6 >= bore)
        .min_by(|a, b| a.work_fit.cmp(&b.work_fit).then(a.diameter.total_cmp(&b.diameter)).then(a.id.0.cmp(&b.id.0)))
        .or_else(|| centre().max_by(|a, b| a.diameter.total_cmp(&b.diameter).then(b.id.0.cmp(&a.id.0))))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::feature::HoleStep;

    /// 2027-01-02: Ø3.15 on Ø8: the pilot and a short countersink, whatever
    /// the bore; never below the hole, a small hole only marked.
    #[test]
    fn a_pilot_and_a_short_countersink() {
        use crate::cam::tool::CentreForm;
        let (length, body) = CentreForm::usual(3.15);
        assert_eq!((length, body), (3.9, 8.0));
        assert_eq!(CentreForm::usual(3.0).1, 8.0);
        let mut t = CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(1), "c", body);
        t.kind = ToolKind::CenterDrill;
        t.centre = Some(CentreForm { diameter: 3.15, length });
        let d = |bore: f64, hole: f64| depth_with(0.0, &t, bore, hole, &[]);
        for bore in [4.0, 6.0, 8.0, 12.0] {
            assert!((d(bore, 20.0) - 4.4).abs() < 1e-9, "Ø{bore}: {}", d(bore, 20.0));
        }
        assert!(d(3.3, 20.0) > length && d(3.3, 20.0) < 4.1, "the cone no wider than the bore");
        assert_eq!(d(6.0, 3.0), 3.0, "not below the hole");
        assert!(d(2.5, 20.0) < 1.0);
        assert!(d(6.0, 0.0) <= length, "depth of the hole unknown: the pilot only");
        assert_eq!(depth_with(1.2, &t, 6.0, 20.0, &[]), 1.2);
        let steps = [HoleStep { diameter: 12.0, depth: 4.0 }, HoleStep { diameter: 6.0, depth: 21.0 }];
        assert_eq!(depth_with(0.0, &t, 12.0, 4.0, &steps), d(6.0, 20.0));
    }

    #[test]
    fn the_cone_is_as_wide_as_the_hole_at_most_the_tool() {
        // 90°: depth = half the cone Ø.
        assert!((spot_depth(0.0, 6.0, Some(90.0), 4.0) - 2.0).abs() < 1e-9);
        assert!((spot_depth(0.0, 6.0, None, 10.0) - 3.0).abs() < 1e-9, "at most the tool Ø");
        // 120°: tan 60° → shallower.
        assert!((spot_depth(0.0, 6.0, Some(120.0), 4.0) - 2.0 / 3f64.sqrt()).abs() < 1e-9);
        assert_eq!(spot_depth(1.2, 6.0, Some(90.0), 4.0), 1.2, "a set depth wins");
        let steps = [HoleStep { diameter: 12.0, depth: 4.0 }, HoleStep { diameter: 6.0, depth: 20.0 }];
        assert_eq!(bore_of(12.0, &steps), 6.0, "the narrowest step is the drilled bore");
        assert_eq!(bore_of(8.0, &[]), 8.0);
    }
}

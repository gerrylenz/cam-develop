//! Zentrieren (2026-12-22): a hole spotted with a centre drill before it is
//! drilled, so the drill finds its place and does not wander.
//!
//! The centre drill goes in at feed until its cone is as wide as the hole
//! (the narrowest step of a stepped hole: the bore the drill makes), at most
//! as wide as the centre drill itself; a depth set on the operation is taken
//! instead. Planned as an operation of its own, or for every hole drilled
//! with a drill at once before the drilling (Setup → Machine: „Centre drill
//! before drilling“); holes milled on a helix get none.

use crate::cam::feature::CamFeature;
use crate::cam::operations::CamOperation;
use crate::cam::tool::{CuttingToolSpec, ToolKind};

/// Point angle of a centre drill without one in the table [°].
pub const DEFAULT_TIP_DEG: f64 = 90.0;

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

/// [`spot_depth`] of `op` with `tool` in `feature`.
pub fn depth_of(op: &CamOperation, feature: &CamFeature, tool: &CuttingToolSpec) -> f64 {
    spot_depth(op.depth, tool.diameter, tool.tip_angle_deg, bore_of(feature.dimensions.primary, &feature.hole_steps))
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
        .min_by(|a, b| a.diameter.total_cmp(&b.diameter).then(a.id.0.cmp(&b.id.0)))
        .or_else(|| centre().max_by(|a, b| a.diameter.total_cmp(&b.diameter).then(b.id.0.cmp(&a.id.0))))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::feature::HoleStep;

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

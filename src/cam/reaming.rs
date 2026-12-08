//! Reiben: a pre-drilled bore brought to size with a machine reamer.
//!
//! The reamer has the finished Ø and cuts only the allowance left by the
//! drill (a thin ring at its lead chamfer); it must never enter solid
//! material. So a reaming operation needs a drilling operation on the same
//! bore before it, with a drill a little smaller than the reamer — the
//! reaming allowance (on the Ø):
//!
//! | bore Ø       | allowance      |
//! |--------------|----------------|
//! | up to 5 mm   | 0.1 – 0.2 mm   |
//! | up to 20 mm  | 0.2 – 0.3 mm   |
//! | above        | 0.3 – 0.5 mm   |
//!
//! (usual values of the reamer makers; above 0.5 mm the reamer is
//! overloaded, below 0.05 mm it rubs instead of cutting.)

use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::operations::{CamOperation, OperationKind};
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::scene::object_id::OperationId;

/// Reamer Ø vs bore Ø: a reamer makes only its own size [mm].
pub const SIZE_TOL_MM: f64 = 0.02;
/// Least / largest allowance on the Ø [mm].
pub const MIN_ALLOWANCE_MM: f64 = 0.05;
pub const MAX_ALLOWANCE_MM: f64 = 0.5;
/// Cutting values from the drilling start values (assumption): speed share
/// and feed-per-revolution factor.
pub const VC_SHARE_OF_DRILL: f64 = 0.4;
pub const F_REV_FACTOR: f64 = 2.5;

/// Recommended allowance on the Ø (low, high) [mm] for bore Ø `d`.
pub fn recommended_allowance(d: f64) -> (f64, f64) {
    if d <= 5.0 {
        (0.1, 0.2)
    } else if d <= 20.0 {
        (0.2, 0.3)
    } else {
        (0.3, 0.5)
    }
}

/// The reamer `tool` makes bore Ø `bore`.
pub fn reamer_fits(tool: &CuttingToolSpec, bore: f64) -> bool {
    tool.kind == ToolKind::Reamer && bore > 0.0 && (tool.diameter - bore).abs() <= SIZE_TOL_MM + 1e-9
}

/// The reamer for a bore Ø `bore`, `depth` deep: of that size, long enough
/// (flute length); the closest Ø, then the lowest id.
pub fn pick_reamer(tools: &[CuttingToolSpec], bore: f64, depth: f64) -> Option<&CuttingToolSpec> {
    tools
        .iter()
        .filter(|t| reamer_fits(t, bore) && (depth <= 0.0 || t.usable_depth() + 1e-6 >= depth))
        .min_by(|a, b| (a.diameter - bore).abs().total_cmp(&(b.diameter - bore).abs()).then(a.id.0.cmp(&b.id.0)))
}

/// The drill that pre-drills a bore Ø `bore` for reaming: allowance within
/// [`MIN_ALLOWANCE_MM`, `MAX_ALLOWANCE_MM`], long enough; the one nearest
/// the middle of the recommended allowance, then the lowest id.
pub fn pick_predrill(tools: &[CuttingToolSpec], bore: f64, depth: f64) -> Option<&CuttingToolSpec> {
    let (lo, hi) = recommended_allowance(bore);
    let mid = 0.5 * (lo + hi);
    tools
        .iter()
        .filter(|t| t.kind == ToolKind::Drill)
        .filter(|t| {
            let a = bore - t.diameter;
            (MIN_ALLOWANCE_MM - 1e-9..=MAX_ALLOWANCE_MM + 1e-9).contains(&a)
        })
        .filter(|t| depth <= 0.0 || t.usable_depth() + 1e-6 >= depth)
        .min_by(|a, b| {
            let da = ((bore - a.diameter) - mid).abs();
            let db = ((bore - b.diameter) - mid).abs();
            da.total_cmp(&db).then(a.id.0.cmp(&b.id.0))
        })
}

/// Why the reaming operation `op` is not pre-drilled as it must be; `None`
/// when a drilling operation on the same bore before it leaves a fitting
/// allowance as deep as the reaming. `order` is the execution order
/// (empty: the order of `ops`).
pub fn predrill_problem(
    op: &CamOperation,
    feature: &CamFeature,
    ops: &[CamOperation],
    order: &[OperationId],
    tools: &[CuttingToolSpec],
) -> Option<String> {
    if op.kind != OperationKind::Reaming {
        return None;
    }
    let reamer = op.tool_id.and_then(|id| tools.iter().find(|t| t.id == id))?;
    let pos = |id: OperationId| {
        if order.is_empty() {
            ops.iter().position(|o| o.id == id)
        } else {
            order.iter().position(|o| *o == id)
        }
    };
    let me = pos(op.id);
    let depth = op.depth.max(feature.dimensions.depth).max(0.0);
    let drills: Vec<(&CamOperation, f64)> = ops
        .iter()
        // Bohrungsgrund planen mills only the drill point: no pre-drilling.
        .filter(|o| o.kind == OperationKind::Drilling && !o.bore_floor && o.feature_id == op.feature_id && o.id != op.id)
        .filter(|o| match (pos(o.id), me) {
            (Some(a), Some(b)) => a < b,
            _ => true,
        })
        .filter_map(|o| {
            // Helix boring makes the full bore Ø: no allowance left.
            let d = if o.helix_bore {
                feature.dimensions.primary
            } else {
                o.tool_id.and_then(|id| tools.iter().find(|t| t.id == id))?.diameter
            };
            Some((o, d))
        })
        .collect();
    if drills.is_empty() {
        return Some(t!("reaming.not_predrilled", d = format!("{:.2}", reamer.diameter)));
    }
    // The best of them: an allowance in range, deep enough.
    let mut why = None;
    for (o, d) in drills {
        let a = reamer.diameter - d;
        if a < MIN_ALLOWANCE_MM - 1e-9 {
            why = Some(t!("reaming.no_allowance", drill = format!("{d:.2}"), d = format!("{:.2}", reamer.diameter)));
        } else if a > MAX_ALLOWANCE_MM + 1e-9 {
            why = Some(t!(
                "reaming.allowance_too_big",
                a = format!("{a:.2}"),
                max = format!("{MAX_ALLOWANCE_MM:.1}")
            ));
        } else if o.depth.max(feature.dimensions.depth) + 1e-6 < depth {
            why = Some(t!(
                "reaming.predrill_short",
                drilled = format!("{:.2}", o.depth.max(feature.dimensions.depth)),
                depth = format!("{depth:.2}")
            ));
        } else {
            return None;
        }
    }
    why
}

/// The ring a reaming job cuts, for the engagement guard: from the largest
/// allowance inwards to the reamer's Ø about the bore axis. The core inside
/// it is judged as any plunge — not pre-drilled, the path is refused.
pub fn ring_of(job: &crate::cam::toolpath_job::ToolpathJobSpec) -> Option<crate::cam::engagement_guard::ThreadRing> {
    if job.operation_kind != OperationKind::Reaming || job.tool.kind != ToolKind::Reamer {
        return None;
    }
    let r = 0.5 * job.tool.diameter;
    Some(crate::cam::engagement_guard::ThreadRing {
        center_world: crate::cam::toolpath_gen::cut_frame_for_job(job).world(glam::DVec3::ZERO),
        r_in: (r - 0.5 * MAX_ALLOWANCE_MM).max(0.0),
        r_out: r,
    })
}

/// A reaming operation suits this feature: a bore (not a boss).
pub fn suits(feature: &CamFeature) -> bool {
    feature.kind == FeatureKind::Hole
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId, ToolId};
    use glam::DVec3;

    fn tool(id: u64, kind: ToolKind, d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("T{id}"), d);
        t.kind = kind;
        t.flute_length = 40.0;
        t
    }

    #[test]
    fn allowance_bands() {
        assert_eq!(recommended_allowance(4.0), (0.1, 0.2));
        assert_eq!(recommended_allowance(10.0), (0.2, 0.3));
        assert_eq!(recommended_allowance(25.0), (0.3, 0.5));
    }

    #[test]
    fn reamer_only_its_own_size() {
        let r = tool(1, ToolKind::Reamer, 10.0);
        assert!(reamer_fits(&r, 10.0) && reamer_fits(&r, 10.015));
        assert!(!reamer_fits(&r, 10.05));
        assert!(!reamer_fits(&tool(2, ToolKind::Drill, 10.0), 10.0));
    }

    #[test]
    fn predrill_nearest_the_recommended_allowance() {
        let tools = vec![
            tool(1, ToolKind::Drill, 9.0),  // 1.0 — too much
            tool(2, ToolKind::Drill, 9.9),  // 0.1
            tool(3, ToolKind::Drill, 9.75), // 0.25 — middle of 0.2–0.3
            tool(4, ToolKind::Drill, 10.0), // none
            tool(5, ToolKind::Reamer, 9.8),
        ];
        assert_eq!(pick_predrill(&tools, 10.0, 20.0).map(|t| t.id), Some(ToolId(3)));
        assert!(pick_predrill(&tools, 10.0, 50.0).is_none(), "too short");
    }

    #[test]
    fn predrill_problem_cases() {
        let tools = vec![tool(1, ToolKind::Drill, 9.75), tool(2, ToolKind::Reamer, 10.0), tool(3, ToolKind::Drill, 10.0)];
        let mut f = CamFeature::hole(
            FeatureId(7),
            "H7",
            BodyId(1),
            FaceId(7),
            DVec3::ZERO,
            DVec3::Z,
            10.0,
            20.0,
            None,
            crate::cam::feature::HoleKind::Unknown,
            0.95,
        );
        let mk = |id: u64, kind, tool: u64| {
            let mut o = crate::cam::operations::defaults_for_kind(OperationId(id), FeatureId(7), kind);
            o.tool_id = Some(ToolId(tool));
            o.depth = 20.0;
            o
        };
        let drill = mk(1, OperationKind::Drilling, 1);
        let ream = mk(2, OperationKind::Reaming, 2);
        assert!(predrill_problem(&ream, &f, &[drill.clone(), ream.clone()], &[], &tools).is_none());
        // Not drilled at all / only after the reaming.
        assert!(predrill_problem(&ream, &f, &[ream.clone()], &[], &tools).is_some());
        assert!(predrill_problem(&ream, &f, &[ream.clone(), drill.clone()], &[], &tools).is_some());
        // Drilled to size: nothing left to ream.
        let full = mk(3, OperationKind::Drilling, 3);
        assert!(predrill_problem(&ream, &f, &[full, ream.clone()], &[], &tools).is_some());
        // Drilled less deep than reamed.
        let mut short = drill.clone();
        short.depth = 10.0;
        f.dimensions.depth = 10.0;
        let mut deep = ream.clone();
        deep.depth = 20.0;
        assert!(predrill_problem(&deep, &f, &[short, deep.clone()], &[], &tools).is_some());
    }
}

//! A tool that does not fit, wanted all the same (2026-12-21): the user is
//! asked before the paths are made and may accept what the tool cuts instead.
//!
//! Gravieren, V-Carving, Taschen: along the centre line of the outline at the
//! full depth, plus rings where the tool fits; Nuten: along the slot as ever.
//! The part check then lets the wider cut pass there and nowhere else.

use crate::cam::cut_frame::CutFrame;
use crate::cam::engraving_tool::{plan_for, vcarve_depth};
use crate::cam::feature::CamFeature;
use crate::cam::operations::{CamOperation, OperationKind};
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::cam::toolpath_job::ToolpathJobSpec;
use crate::scene::object_id::ToolId;
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// What the user accepted: this tool and the width it cuts. Another tool, or
/// the same one with other measures, is asked about again.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ToolAnyway {
    pub tool_id: ToolId,
    /// Width of the cut at the top [mm].
    pub groove: f64,
}

/// The cut of a tool that does not fit.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AnywayCut {
    /// Width it cuts at the top [mm].
    pub groove: f64,
    /// Width of the feature [mm].
    pub width: f64,
    pub depth: f64,
}

/// Why a tool is refused, and the cut it could make all the same (`None`: it
/// cannot mill this feature at all).
#[derive(Debug, Clone, PartialEq)]
pub struct Refusal {
    pub why: String,
    pub cut: Option<AnywayCut>,
}

/// Radius [mm] the cut of `tool` has at the height `t` above its tip; `None`
/// for a tool that does not mill along a line (drill, tap, torch, …).
pub(crate) fn radius_at(tool: &CuttingToolSpec, t: f64) -> Option<f64> {
    let r = 0.5 * tool.diameter;
    let round = |c: f64| {
        let u = (c - t).clamp(0.0, c);
        (r - c + (c * c - u * u).max(0.0).sqrt()).clamp(0.0, r)
    };
    match tool.kind.normalize(tool.corner_radius) {
        ToolKind::EndMill => Some(r),
        ToolKind::BallMill => Some(round(r)),
        ToolKind::BullNose => Some(round(tool.corner_radius.min(r))),
        ToolKind::ChamferMill | ToolKind::TaperMill => tool.engraving_cone().map(|(tip, tan)| (tip + t * tan).min(r.max(tip))),
        _ => None,
    }
}

/// Depth of an engraving: the operation's, also deeper than the model's;
/// 0: the model's.
pub fn vcarve_wanted(op_depth: f64, model: f64) -> f64 {
    if op_depth > 1e-6 { op_depth } else { model }
}

/// Does `op` refuse `tool` for the size of `feature`? `None`: it fits, or the
/// operation has no such question.
pub fn refusal(op: &CamOperation, feature: &CamFeature, tool: &CuttingToolSpec) -> Option<Refusal> {
    let feature = &*crate::cam::engrave_template::for_op(op, feature);
    let d = &feature.dimensions;
    let (long, narrow) = (d.primary.max(d.secondary), d.primary.min(d.secondary));
    let wider = |w: f64| t!("validation.tool_wider", d = format!("{:.2}", tool.diameter), w = format!("{w:.2}"));
    // `ok`: the feature is long enough to go down along it.
    let (why, width, depth, ok) = match op.kind {
        OperationKind::Engraving => (plan_for(tool, feature.follow_lines, d.secondary, d.depth).err()?, d.secondary, d.depth, !feature.follow_lines),
        OperationKind::VCarving => {
            let want = vcarve_wanted(op.depth, d.depth);
            (vcarve_depth(tool, want).err()?, d.secondary, want, true)
        }
        OperationKind::WrappedEngraving => {
            let g = feature.wrap.as_ref()?;
            let want = vcarve_wanted(op.depth, g.outer_radius - g.floor_radius);
            let why = crate::cam::engraving_tool::wrapped_plan_for(tool, g, feature.follow_lines, want).err()?;
            (why, crate::cam::wrap::stroke_width(g), want, !feature.follow_lines)
        }
        OperationKind::SlotMilling if feature.round_bottom_radius.is_some() => {
            let w = 2.0 * feature.round_bottom_radius.unwrap_or(0.0);
            let why = if tool.kind.normalize(tool.corner_radius) != ToolKind::BallMill {
                t!("validation.round_slot_needs_ball", w = format!("{w:.2}"))
            } else if tool.diameter > w + 1e-6 {
                wider(w)
            } else {
                return None;
            };
            (why, w, op.depth.max(d.depth), d.primary > tool.diameter + 1.0)
        }
        OperationKind::SlotMilling | OperationKind::PocketMilling if narrow > 0.0 && tool.diameter > narrow + 1e-6 => {
            let ok = if op.kind == OperationKind::SlotMilling {
                d.primary > tool.diameter + 1.0
            } else {
                // An island in it leaves no room at all.
                long > 1.5 * narrow && feature.inner_boundary_polylines.is_empty()
            };
            (wider(narrow), narrow, op.depth.max(d.depth), ok)
        }
        _ => return None,
    };
    let cut = radius_at(tool, depth)
        .filter(|r| ok && *r > 1e-6 && width > 1e-6 && depth > 1e-6)
        .map(|r| {
            // Beside a cutter narrower than a slot the walls are cut by rings.
            let rings = op.kind == OperationKind::SlotMilling && tool.kind != ToolKind::BallMill;
            AnywayCut { groove: if rings { (2.0 * r).max(width) } else { 2.0 * r }, width, depth }
        });
    Some(Refusal { why, cut })
}

/// The cut `op` accepted for `tool` ([`CamOperation::tool_anyway`]), while it
/// is still the one the tool makes.
pub fn accepted(op: &CamOperation, feature: &CamFeature, tool: &CuttingToolSpec) -> Option<AnywayCut> {
    let a = op.tool_anyway.filter(|a| a.tool_id == tool.id)?;
    refusal(op, feature, tool)?.cut.filter(|c| (c.groove - a.groove).abs() < 1e-6)
}

/// Note of an operation made with a tool that does not fit.
pub fn note(tool: &CuttingToolSpec, cut: &AnywayCut) -> String {
    t!(
        "tool_anyway.note",
        tool = &tool.name,
        groove = format!("{:.2}", cut.groove),
        width = format!("{:.2}", cut.width)
    )
}

/// Where the part may be cut by a job with [`ToolpathJobSpec::tool_anyway`].
#[derive(Debug, Clone)]
pub struct AnywayZone {
    /// Outlines of the feature (closed, world).
    pub rings: Vec<Vec<DVec3>>,
    /// Frame of the cut, its origin on the feature's floor.
    pub frame: CutFrame,
    pub depth: f64,
    /// How far the tool reaches beyond the outlines [mm].
    pub overhang: f64,
    /// A wrapped feature: its outlines about their axis instead of `rings`,
    /// `depth` down from its mantle.
    pub wrapped: Option<crate::cam::feature::WrapGeom>,
}

/// What an engraving round a bar cuts below the model's floor, down to the
/// depth wanted (`None`: it goes no deeper than the model).
pub fn deeper_zone(job: &ToolpathJobSpec) -> Option<AnywayZone> {
    let g = job.wrap.as_ref()?.geom.clone();
    let model = g.outer_radius - g.floor_radius;
    let depth = vcarve_wanted(job.depth, model);
    let floor = g.outer_radius - depth;
    if floor <= 1e-3 {
        return None;
    }
    if job.feature.laid_on {
        return Some(laid_on_zone(job, g, depth));
    }
    if depth <= model + 1e-6 {
        return None;
    }
    // Nearer to the axis a cutter takes a wider angle than at the model's
    // floor, where its groove fits the outline; a point only gets narrower.
    let overhang = match job.tool.engraving_cone().filter(|c| c.1 > 1e-6) {
        Some(_) => 0.0,
        None => radius_at(&job.tool, depth).unwrap_or(0.0) * (1.0 - floor / g.floor_radius),
    };
    Some(AnywayZone { rings: Vec::new(), frame: crate::cam::toolpath_gen::cut_frame_for_job(job), depth, overhang, wrapped: Some(g) })
}

/// What a drawing wound round a bar takes off, down to `depth`: the areas
/// within its outlines, along its lines only the groove itself.
fn laid_on_zone(job: &ToolpathJobSpec, mut g: crate::cam::feature::WrapGeom, depth: f64) -> AnywayZone {
    let (outer, floor) = (g.outer_radius, g.outer_radius - depth);
    let mut overhang = 0.0;
    if job.feature.follow_lines {
        // As wide at the mantle as the angle it takes at its floor.
        let r = plan_for(&job.tool, true, 0.0, depth).map_or(0.0, |p| p.r_top) * outer / floor;
        // The line itself, not a difference of areas: an outline may cross
        // itself or another.
        let lines: Vec<Vec<(f64, f64)>> = g
            .rings
            .iter()
            .filter(|x| r > 1e-9 && !x.is_empty())
            .map(|x| crate::cam::line_font::along(x).into_iter().map(|p| (p.0, p.1 * outer)).collect())
            .collect();
        let band = crate::cam::toolpath_gen::adaptive::sweep(&lines, r);
        g.rings = band.into_iter().map(|x| x.into_iter().map(|p| (p.0, p.1 / outer)).collect()).collect();
    } else if job.tool.engraving_cone().filter(|c| c.1 > 1e-6).is_none() {
        let model = g.floor_radius;
        overhang = radius_at(&job.tool, depth).unwrap_or(0.0) * (1.0 - floor / model).max(0.0);
    }
    AnywayZone { rings: Vec::new(), frame: crate::cam::toolpath_gen::cut_frame_for_job(job), depth, overhang, wrapped: Some(g) }
}

/// The zone of `job` (`None`: its tool fits).
pub fn zone(job: &ToolpathJobSpec) -> Option<AnywayZone> {
    let cut = job.tool_anyway?;
    let frame = crate::cam::toolpath_gen::cut_frame_for_job(job);
    let r = 0.5 * job.tool.diameter;
    if job.operation_kind == OperationKind::WrappedEngraving {
        let g = job.wrap.as_ref()?.geom.clone();
        let overhang = (r - crate::cam::wrap::anyway_line(&g, cut.groove)).max(0.0);
        return Some(AnywayZone { rings: Vec::new(), frame, depth: cut.depth, overhang, wrapped: Some(g) });
    }
    let frame = crate::cam::toolpath_gen::slot_frame(job, frame);
    let (rings, overhang) = if job.operation_kind == OperationKind::SlotMilling {
        let (hx, hy) = crate::cam::toolpath_gen::half_extents(job, &frame);
        let at = |x: f64, y: f64| frame.world(DVec3::new(x, y, 0.0));
        (vec![vec![at(-hx, -hy), at(hx, -hy), at(hx, hy), at(-hx, hy)]], r - hy)
    } else {
        let line = crate::cam::toolpath_gen::engraving::anyway_line_radius(job, &frame);
        (crate::cam::toolpath_gen::engraving::anyway_rings(job).to_vec(), r - line)
    };
    Some(AnywayZone { rings, frame, depth: job.feature.depth.max(cut.depth), overhang: overhang.max(0.0), wrapped: None })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId, OperationId};

    fn feature(l: f64, w: f64, depth: f64) -> CamFeature {
        CamFeature::pocket(FeatureId(1), "P", BodyId(1), FaceId(1), DVec3::ZERO, DVec3::Z, l, w, depth, None, 1.0)
    }

    fn op(kind: OperationKind) -> CamOperation {
        let mut o = crate::cam::operations::vcarving_defaults(OperationId(1), FeatureId(1));
        o.kind = kind;
        o.depth = 0.0;
        o
    }

    fn tool(kind: ToolKind, d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(3), "W", d);
        t.kind = kind;
        if kind == ToolKind::BallMill {
            t.corner_radius = 0.5 * d;
        }
        t
    }

    /// Which tools are asked about, and how wide each cuts.
    #[test]
    fn refused_tools_and_their_cut() {
        use OperationKind as K;
        let stroke = feature(17.0, 1.0, 0.8);
        let ball = tool(ToolKind::BallMill, 2.0);
        let groove = |k, f: &CamFeature, t: &CuttingToolSpec| refusal(&op(k), f, t).map(|r| r.cut.map(|c| c.groove));
        let g = groove(K::Engraving, &stroke, &ball).unwrap().unwrap();
        assert!((g - 2.0 * 0.96f64.sqrt()).abs() < 1e-9, "{g}");
        assert_eq!(groove(K::VCarving, &stroke, &tool(ToolKind::EndMill, 3.0)), Some(Some(3.0)));
        assert_eq!(groove(K::Engraving, &stroke, &tool(ToolKind::Drill, 3.0)), Some(None), "no milling tool");
        assert_eq!(groove(K::Engraving, &stroke, &tool(ToolKind::EndMill, 1.0)), None, "fits");
        let long = feature(40.0, 6.0, 5.0);
        for k in [K::PocketMilling, K::SlotMilling] {
            assert_eq!(groove(k, &long, &tool(ToolKind::EndMill, 8.0)), Some(Some(8.0)), "{k:?}");
            assert_eq!(groove(k, &long, &tool(ToolKind::EndMill, 5.0)), None, "{k:?} fits");
            // No way down along it.
            assert_eq!(groove(k, &feature(6.0, 6.0, 5.0), &tool(ToolKind::EndMill, 8.0)), Some(None), "{k:?}");
        }
        let mut round = feature(40.0, 8.0, 4.0);
        round.round_bottom_radius = Some(4.0);
        assert_eq!(groove(K::SlotMilling, &round, &tool(ToolKind::EndMill, 6.0)), Some(Some(8.0)));
        assert_eq!(groove(K::SlotMilling, &round, &tool(ToolKind::BallMill, 8.0)), None);
        assert_eq!(groove(K::ContourMilling, &long, &tool(ToolKind::EndMill, 8.0)), None);
    }

    /// Accepted holds for that tool and width only.
    #[test]
    fn acceptance_is_for_one_tool_and_width() {
        let f = feature(40.0, 6.0, 5.0);
        let mut t = tool(ToolKind::EndMill, 8.0);
        let mut o = op(OperationKind::PocketMilling);
        assert!(accepted(&o, &f, &t).is_none());
        o.tool_anyway = Some(ToolAnyway { tool_id: t.id, groove: 8.0 });
        assert!(accepted(&o, &f, &t).is_some());
        t.diameter = 9.0;
        assert!(accepted(&o, &f, &t).is_none(), "ground to another size");
        t.diameter = 8.0;
        t.id = ToolId(4);
        assert!(accepted(&o, &f, &t).is_none(), "another tool");
        t.diameter = 5.0;
        t.id = ToolId(3);
        assert!(accepted(&o, &f, &t).is_none(), "fits: nothing to accept");
    }
}

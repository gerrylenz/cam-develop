//! Which tool engraves a stroke and how (accepted 2026-12-06): a flat end
//! mill Ø ≤ stroke width (model-true, flat floor), a taper mill whose width
//! at the model depth fits (model-true but for 1–5° walls), or an engraving
//! point (chamfer mill) — a V groove along the centre line, its depth
//! limited so the groove is as wide as the stroke at the top.
//!
//! Groove width of a pointed tool at depth t: b(t) = 2·tip_r + 2·t·tan(α/2).

use crate::cam::tool::{CuttingToolSpec, ToolKind};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EngraveKind {
    Flat,
    Taper,
    Point,
}

#[derive(Debug, Clone, PartialEq)]
pub struct EngravePlan {
    pub kind: EngraveKind,
    /// Depth cut below the top of the groove [mm].
    pub depth: f64,
    /// Radius of the tool at the top of its cut: the centre line is cut
    /// back where the outline is nearer; rings start at it.
    pub r_top: f64,
    /// Rings inside the outline needed (tool narrower than the stroke).
    pub rings: bool,
    /// Note for the operation (limited: V floor / slanted walls).
    pub note: Option<String>,
}

/// Auto-Plan takes no tool whose groove along a line is wider [mm]; by hand
/// any may be chosen.
pub const MAX_LINE_GROOVE_MM: f64 = 3.0;

/// How `tool` engraves `f`: its strokes, or the lines of the drawing.
pub fn plan_for(tool: &CuttingToolSpec, follow_lines: bool, width: f64, depth: f64) -> Result<EngravePlan, String> {
    if follow_lines { line_plan(tool, depth) } else { engrave_plan(tool, width, depth) }
}

/// Along a line, the tool's middle on it: the groove is as wide as the tool
/// cuts at `depth` (below its cone a pointed one is as wide as its Ø).
fn line_plan(tool: &CuttingToolSpec, depth: f64) -> Result<EngravePlan, String> {
    let refused = || t!("engraving_tool.not_engraving_tool", tool = &tool.name);
    let kind = tool.kind.normalize(tool.corner_radius);
    if let Some((tip_r, tan)) = tool.engraving_cone() {
        let kind = if kind == ToolKind::TaperMill { EngraveKind::Taper } else { EngraveKind::Point };
        return Ok(EngravePlan { kind, depth, r_top: (tip_r + depth * tan).min(tip_r.max(0.5 * tool.diameter)), rings: false, note: None });
    }
    if !matches!(kind, ToolKind::EndMill | ToolKind::BallMill | ToolKind::BullNose) {
        return Err(refused());
    }
    let r_top = crate::cam::tool_anyway::radius_at(tool, depth).ok_or_else(refused)?;
    Ok(EngravePlan { kind: EngraveKind::Flat, depth, r_top, rings: false, note: None })
}

/// What a tool less suited to the work material loses in a rank: less than
/// the kind of tool counts, more than its tip or angle.
fn unsuited(tool: &CuttingToolSpec, step: f64) -> f64 {
    step * tool.work_fit as u8 as f64
}

/// Auto-Plan rank of `tool` along lines (higher is better): the full depth,
/// a pointed tool, then the finer groove.
pub fn line_rank(tool: &CuttingToolSpec, depth: f64) -> Option<f64> {
    let p = line_plan(tool, depth).ok()?;
    let share = if depth > 1e-9 { (p.depth / depth).min(1.0) } else { 1.0 };
    let pointed = if p.kind == EngraveKind::Flat { 0.0 } else { 100.0 };
    (2.0 * p.r_top <= MAX_LINE_GROOVE_MM).then_some(1000.0 * share + pointed - 2.0 * p.r_top - unsuited(tool, 30.0))
}

/// How `tool` engraves a stroke `width` wide and `depth` deep.
pub fn engrave_plan(tool: &CuttingToolSpec, width: f64, depth: f64) -> Result<EngravePlan, String> {
    let kind = tool.kind.normalize(tool.corner_radius);
    if kind == ToolKind::EndMill {
        let r = 0.5 * tool.diameter;
        if tool.diameter > width + 1e-6 {
            return Err(t!("engraving_tool.tool_wider", d = format!("{:.2}", tool.diameter), width = format!("{width:.2}")));
        }
        return Ok(EngravePlan { kind: EngraveKind::Flat, depth, r_top: r, rings: r < 0.5 * width - 0.02, note: None });
    }
    let Some((tip_r, tan)) = tool.engraving_cone() else {
        return Err(t!("engraving_tool.not_engraving_tool", tool = &tool.name));
    };
    if 2.0 * tip_r > width + 1e-6 {
        return Err(t!("engraving_tool.tip_wider", d = format!("{:.2}", 2.0 * tip_r), width = format!("{width:.2}")));
    }
    // Both pointed tools cut at most as deep as their groove stays within
    // the stroke (wider would cut into the finished walls).
    let fit = (width - 2.0 * tip_r) / (2.0 * tan);
    let d = depth.min(fit);
    if d < MIN_APPROX_DEPTH_MM {
        return Err(t!(
            "engraving_tool.too_shallow",
            tool = &tool.name,
            d = format!("{:.2}", d.max(0.0)),
            width = format!("{width:.2}")
        ));
    }
    let shallow = if d < depth - 1e-6 { t!("engraving_tool.shallower", d = format!("{d:.2}"), depth = format!("{depth:.2}")) } else { String::new() };
    match kind {
        ToolKind::TaperMill => {
            let r_top = tip_r + d * tan;
            Ok(EngravePlan {
                kind: EngraveKind::Taper,
                depth: d,
                r_top,
                rings: r_top < 0.5 * width - 0.02,
                note: Some(t!(
                    "engraving_tool.taper_note",
                    prefix = crate::i18n::tr(APPROX_NOTE_KEY),
                    tool = &tool.name,
                    angle = format!("{:.1}", tan.atan().to_degrees()),
                    shallow = shallow
                )),
            })
        }
        _ => Ok(EngravePlan {
            kind: EngraveKind::Point,
            depth: d,
            r_top: tip_r + d * tan,
            rings: false,
            note: Some(t!(
                "engraving_tool.point_note",
                prefix = crate::i18n::tr(APPROX_NOTE_KEY),
                tool = &tool.name,
                shallow = shallow
            )),
        }),
    }
}

/// Start of the note of every engraving with a pointed tool (V floor or
/// slanted walls, maybe shallower): the model is only approximated.
/// Language key; match with [`crate::i18n::starts_with_key`].
pub const APPROX_NOTE_KEY: &str = "engraving_tool.approx_note";

/// A pointed tool that reaches less than this into the stroke is no
/// engraving tool for it [mm].
pub const MIN_APPROX_DEPTH_MM: f64 = 0.05;

/// Auto-Plan rank of `tool` for a stroke (higher is better): engraving
/// points and taper mills always before end mills (accepted 2026-12-07),
/// among them the one that reaches deepest, a taper before a point at the
/// same depth, then the smaller angle. `None`: the tool cannot engrave it.
pub fn engrave_rank(tool: &CuttingToolSpec, width: f64, depth: f64) -> Option<f64> {
    let p = engrave_plan(tool, width, depth).ok()?;
    let tan = tool.engraving_cone().map_or(0.0, |c| c.1);
    Some(-unsuited(tool, 50.0) + match p.kind {
        EngraveKind::Flat => tool.diameter,
        EngraveKind::Taper | EngraveKind::Point => {
            let share = if depth > 1e-9 { (p.depth / depth).min(1.0) } else { 1.0 };
            let taper = if p.kind == EngraveKind::Taper { 1.0 } else { 0.0 };
            1000.0 + 100.0 * share + 10.0 * taper - tan
        }
    })
}

/// V-Carving (accepted 2026-12-19): how deep `tool` cuts an engraving
/// `depth` deep — a pointed tool (engraving point, taper mill) only, at most
/// as deep as its cone is as wide as the tool.
pub fn vcarve_depth(tool: &CuttingToolSpec, depth: f64) -> Result<f64, String> {
    let Some((tip_r, tan)) = tool.engraving_cone() else {
        return Err(t!("vcarve.need_cone", tool = &tool.name));
    };
    let by_tool = if tan > 1e-9 { ((0.5 * tool.diameter - tip_r) / tan).max(0.0) } else { 0.0 };
    if by_tool < MIN_APPROX_DEPTH_MM {
        return Err(t!("vcarve.need_cone", tool = &tool.name));
    }
    Ok(if depth > 1e-9 { depth.min(by_tool) } else { by_tool })
}

/// Auto-Plan rank of `tool` for V-Carving an engraving `depth` deep
/// (higher is better): the one reaching the full depth, an engraving point
/// before a taper mill, then the finer tip. `None`: no V-Carving tool.
pub fn vcarve_rank(tool: &CuttingToolSpec, depth: f64) -> Option<f64> {
    let d = vcarve_depth(tool, depth).ok()?;
    let (tip_r, _) = tool.engraving_cone()?;
    let share = if depth > 1e-9 { (d / depth).min(1.0) } else { 1.0 };
    let point = if tool.kind.normalize(tool.corner_radius) == ToolKind::ChamferMill { 1.0 } else { 0.0 };
    Some(100.0 * share + 10.0 * point - tip_r - unsuited(tool, 12.0))
}

/// How a tool engraves a wrapped feature (Gravieren abgewickelt, 2026-12-27).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WrappedPlan {
    /// A pointed tool: at `depth`, less where the stroke is narrower than
    /// its cone there (the walls stay whole).
    Point { depth: f64, tip: f64, tan: f64 },
    /// Any other cutter: at `depth` wherever the outline is at least `line`
    /// away, narrower places are left out.
    Line { depth: f64, line: f64 },
}

impl WrappedPlan {
    pub fn depth(&self) -> f64 {
        match *self {
            Self::Point { depth, .. } | Self::Line { depth, .. } => depth,
        }
    }
}

/// [`wrapped_plan`], or along the lines drawn (`follow_lines`): the tool's
/// middle on them, at one depth.
pub fn wrapped_plan_for(tool: &CuttingToolSpec, geom: &crate::cam::feature::WrapGeom, follow_lines: bool, depth: f64) -> Result<WrappedPlan, String> {
    if follow_lines { line_plan(tool, depth).map(|p| WrappedPlan::Line { depth: p.depth, line: p.r_top }) } else { wrapped_plan(tool, geom, depth) }
}

/// The way `tool` engraves `geom` along its centre lines `depth` deep.
/// Err: it does not fit into the strokes, or does not mill along a line.
pub fn wrapped_plan(tool: &CuttingToolSpec, geom: &crate::cam::feature::WrapGeom, depth: f64) -> Result<WrappedPlan, String> {
    let half = 0.5 * crate::cam::wrap::stroke_width(geom);
    let width = format!("{:.2}", 2.0 * half);
    if let Some((tip, tan)) = tool.engraving_cone().filter(|c| c.1 > 1e-6) {
        if tip + MIN_APPROX_DEPTH_MM.min(depth) * tan > half + 1e-6 {
            return Err(t!("engraving_tool.tip_wider", d = format!("{:.2}", 2.0 * tip), width = width));
        }
        return Ok(WrappedPlan::Point { depth: vcarve_depth(tool, depth)?, tip, tan });
    }
    let Some(r) = crate::cam::tool_anyway::radius_at(tool, depth) else {
        return Err(t!("engraving_tool.not_engraving_tool", tool = &tool.name));
    };
    // Sloping walls: the stroke is that much narrower at the depth (their
    // slope unknown: nothing says that it fits).
    let slope = match (geom.flanks, geom.flank_deg) {
        (false, _) => 0.0,
        (true, Some(a)) => (0.5 * a).to_radians().tan(),
        (true, None) => f64::INFINITY,
    };
    // Below the model's floor there is no wall any more.
    let line = r + depth.min(geom.outer_radius - geom.floor_radius) * slope;
    if line > half + 1e-6 {
        return Err(t!("engraving_tool.tool_wider", d = format!("{:.2}", 2.0 * r), width = width));
    }
    Ok(WrappedPlan::Line { depth, line })
}

/// The depth a new Gravieren abgewickelt starts with: the feature's, at most
/// as deep as the groove of `tool` is as wide as the strokes (one even depth
/// nearly everywhere). Err as [`wrapped_plan`].
pub fn wrapped_depth(tool: &CuttingToolSpec, geom: &crate::cam::feature::WrapGeom) -> Result<f64, String> {
    Ok(match wrapped_plan(tool, geom, geom.outer_radius - geom.floor_radius)? {
        WrappedPlan::Point { depth, tip, tan } => depth.min((0.5 * crate::cam::wrap::stroke_width(geom) - tip) / tan),
        WrappedPlan::Line { depth, .. } => depth,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::object_id::ToolId;

    /// V-bits of 120° and 150° are engraving tools (accepted 2026-12-19):
    /// a 120° bit Ø6.35 with a sharp tip V-carves (3.175) / tan 60° = 1.83
    /// deep at most, on a 1.0 × 0.8 stroke it engraves 0.5 / tan 60° = 0.29
    /// deep; beyond 150° it is no engraving tool.
    #[test]
    fn wide_v_bits_engrave_and_v_carve() {
        let mut v120 = point(120.0);
        v120.diameter = 6.35;
        v120.tip_diameter = 0.0;
        let (tip, tan) = v120.engraving_cone().unwrap();
        assert!(tip.abs() < 1e-12 && (tan - 60f64.to_radians().tan()).abs() < 1e-12);
        assert!((vcarve_depth(&v120, 10.0).unwrap() - 3.175 / 60f64.to_radians().tan()).abs() < 1e-9);
        assert!((engrave_plan(&v120, 1.0, 0.8).unwrap().depth - 0.5 / 60f64.to_radians().tan()).abs() < 1e-9);
        assert!(point(150.0).engraving_cone().is_some());
        assert!(point(160.0).engraving_cone().is_none());
        assert!(vcarve_depth(&point(160.0), 1.0).is_err());
    }

    fn point(angle: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(1), "Stichel", 3.175);
        t.kind = ToolKind::ChamferMill;
        t.tip_angle_deg = Some(angle);
        t.tip_diameter = 0.2;
        t
    }

    /// T82 (60°, tip 0.2) on a 1.0 × 0.8 stroke: 0.69 mm deep, as wide as
    /// the stroke at the top; T81 (90°): 0.40; T101 (taper 5°, R0.25):
    /// full depth, 0.64 wide, rings; an end mill wider than the stroke: no.
    #[test]
    fn engraving_tools_on_a_1_by_0_8_stroke() {
        let p = engrave_plan(&point(60.0), 1.0, 0.8).unwrap();
        assert_eq!(p.kind, EngraveKind::Point);
        assert!((p.depth - 0.4 / 30f64.to_radians().tan()).abs() < 1e-9 && (p.depth - 0.693).abs() < 1e-3);
        assert!((2.0 * p.r_top - 1.0).abs() < 1e-9 && !p.rings && p.note.unwrap().contains("V-Grund"));
        assert!((engrave_plan(&point(90.0), 1.0, 0.8).unwrap().depth - 0.4).abs() < 1e-9);
        let mut taper = CuttingToolSpec::end_mill(ToolId(2), "Intarsie", 3.175);
        taper.kind = ToolKind::TaperMill;
        taper.tip_angle_deg = Some(5.0);
        taper.corner_radius = 0.25;
        let t = engrave_plan(&taper, 1.0, 0.8).unwrap();
        assert_eq!(t.kind, EngraveKind::Taper);
        assert!((t.depth - 0.8).abs() < 1e-12 && (2.0 * t.r_top - 0.64).abs() < 0.01 && t.rings);
        assert!(engrave_plan(&CuttingToolSpec::end_mill(ToolId(3), "EM", 3.0), 1.0, 0.8).is_err());
        // Every pointed plan says it only approximates the model.
        assert!(crate::i18n::starts_with_key(t.note.as_ref().unwrap(), APPROX_NOTE_KEY), "{:?}", t.note);
        // A taper too wide at full depth: shallower, not refused.
        taper.tip_angle_deg = Some(20.0);
        let w = engrave_plan(&taper, 1.0, 0.8).unwrap();
        let want = (1.0 - 0.5) / (2.0 * 20f64.to_radians().tan());
        assert!((w.depth - want).abs() < 1e-9 && (2.0 * w.r_top - 1.0).abs() < 1e-9, "{w:?}");
        assert!(w.note.unwrap().contains("statt 0.80"));
        assert!(engrave_plan(&CuttingToolSpec::end_mill(ToolId(4), "EM1", 1.0), 1.0, 0.8).is_ok());
    }

    /// Pointed tools rank before a fitting end mill; among them the deepest.
    #[test]
    fn pointed_tools_rank_first() {
        let em = CuttingToolSpec::end_mill(ToolId(4), "EM1", 1.0);
        let (p60, p90) = (point(60.0), point(90.0));
        let r = |t: &CuttingToolSpec| engrave_rank(t, 1.0, 0.8).unwrap();
        assert!(r(&p90) > r(&em) && r(&p60) > r(&p90));
    }
}

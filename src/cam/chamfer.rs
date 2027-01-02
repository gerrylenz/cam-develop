//! Fasen — geometry of a chamfer cut with a chamfer mill.
//!
//! Tool: included tip angle θ (`tip_angle_deg`), half angle α = θ/2, flat tip
//! of diameter d_t (`tip_diameter`), largest diameter D. Chamfer: horizontal
//! width b, the tool's half angle (model chamfers must match it). With the
//! tip offset e (tip below the chamfer, so its edge does not cut the bottom):
//!
//! - height of the chamfer h = b / tan α
//! - tip depth below the edge z = h + e
//! - tool axis from the edge a = d_t/2 + e · tan α (into the free side)
//! - largest cutting diameter D_cap = d_t + 2 · (h + e) · tan α
//!
//! Derived from the cone geometry (depth = b / tan(θ/2) + e, offset = tip
//! radius + e · tan(θ/2)).
//! Cutting speed at D_cap: Sandvik Coromant, Milling formulas — „the surface
//! speed at the effective diameter (Dcap) … particularly important … with
//! cutters with an entering angle smaller than 90 degrees“.

use crate::cam::feature::ChamferGeom;
use crate::cam::operations::ChamferParams;
use crate::cam::tool::{CuttingToolSpec, ToolKind};

/// Allowed difference between the model chamfer angle and the tool's half
/// angle [deg].
pub const ANGLE_TOL_DEG: f64 = 0.5;

/// Geometry of one chamfer cut.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChamferCut {
    /// Half angle α [deg].
    pub half_angle_deg: f64,
    pub tan_half: f64,
    /// Tip radius d_t / 2 [mm].
    pub tip_r: f64,
    /// Chamfer width b [mm].
    pub width: f64,
    /// Chamfer height h [mm].
    pub height: f64,
    /// Tip offset e [mm].
    pub tip_offset: f64,
    /// Tip depth below the edge z = h + e [mm].
    pub depth: f64,
    /// Tool axis distance from the edge, into the free side a [mm].
    pub offset: f64,
    /// Largest cutting diameter D_cap [mm].
    pub dcap: f64,
}

/// The chamfer cut of `tool` on an edge with `geom` and the operation's
/// `params`, or why it cannot be cut (refused, never shrunk silently).
pub fn chamfer_cut(
    tool: &CuttingToolSpec,
    params: &ChamferParams,
    geom: Option<&ChamferGeom>,
) -> Result<ChamferCut, String> {
    if tool.kind.normalize(tool.corner_radius) != ToolKind::ChamferMill {
        return Err(t!("chamfer.needs_chamfer_mill", tool = tool.kind.label()));
    }
    let theta = tool
        .tip_angle_deg
        .filter(|t| *t > 1.0 && *t < 179.0)
        .ok_or_else(|| t!("chamfer.no_tip_angle").to_string())?;
    let alpha = theta * 0.5;
    let tan_half = alpha.to_radians().tan();
    // Model chamfer: its width and angle; the tool's half angle must match.
    let width = match geom.and_then(|g| g.model_width) {
        Some(w) => {
            if let Some(m) = geom.and_then(|g| g.model_half_angle_deg) {
                if (m - alpha).abs() > ANGLE_TOL_DEG {
                    return Err(t!(
                        "chamfer.angle_mismatch",
                        m = format!("{m:.1}"),
                        alpha = format!("{alpha:.1}"),
                        need = format!("{:.0}", 2.0 * m)
                    ));
                }
            }
            w
        }
        None => params.width,
    };
    if width <= 1e-6 {
        return Err(t!("chamfer.zero_width").into());
    }
    let e = params.tip_offset.max(0.0);
    let tip_r = (tool.tip_diameter * 0.5).max(0.0);
    let height = width / tan_half;
    let depth = height + e;
    let dcap = 2.0 * tip_r + 2.0 * depth * tan_half;
    if tool.flute_length > 1e-6 && depth > tool.flute_length + 1e-9 {
        return Err(t!(
            "chamfer.too_deep",
            depth = format!("{depth:.2}"),
            flute = format!("{:.2}", tool.flute_length)
        ));
    }
    if dcap > tool.diameter + 1e-9 {
        return Err(t!(
            "chamfer.too_wide",
            dcap = format!("{dcap:.2}"),
            dia = format!("{:.2}", tool.diameter)
        ));
    }
    Ok(ChamferCut {
        half_angle_deg: alpha,
        tan_half,
        tip_r,
        width,
        height,
        tip_offset: e,
        depth,
        offset: tip_r + e * tan_half,
        dcap,
    })
}

/// The auto plan's tool for a chamfer: one that cuts it (angle, flute,
/// effective Ø), a real chamfer mill before an engraving point, then the one
/// that suits the work material, then the smallest.
pub fn pick<'a>(tools: &'a [CuttingToolSpec], geom: Option<&ChamferGeom>) -> Option<&'a CuttingToolSpec> {
    let params = ChamferParams::default();
    tools.iter().filter(|t| chamfer_cut(t, &params, geom).is_ok()).min_by(|a, b| {
        (a.engraving_point, a.work_fit).cmp(&(b.engraving_point, b.work_fit)).then(a.diameter.total_cmp(&b.diameter)).then(a.id.0.cmp(&b.id.0))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::object_id::ToolId;

    fn tool(theta: f64, tip_d: f64, d: f64, flute: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(1), "F", d);
        t.kind = ToolKind::ChamferMill;
        t.tip_angle_deg = Some(theta);
        t.tip_diameter = tip_d;
        t.flute_length = flute;
        t
    }

    /// 90° tool, tip Ø 0.3, b 0.5, e 0.5: h 0.5, depth 1.0, a 0.65, D_cap 2.3.
    #[test]
    fn ninety_degree_chamfer_by_hand() {
        let c = chamfer_cut(&tool(90.0, 0.3, 6.0, 6.0), &ChamferParams::default(), None).unwrap();
        assert!((c.height - 0.5).abs() < 1e-12);
        assert!((c.depth - 1.0).abs() < 1e-12);
        assert!((c.offset - 0.65).abs() < 1e-12);
        assert!((c.dcap - 2.3).abs() < 1e-12);
    }

    /// 60° tool (α 30°): h = b / tan 30°.
    #[test]
    fn sixty_degree_chamfer_is_steeper() {
        let c = chamfer_cut(&tool(60.0, 0.0, 6.0, 6.0), &ChamferParams { width: 0.5, tip_offset: 0.2 }, None).unwrap();
        let t = 30f64.to_radians().tan();
        assert!((c.height - 0.5 / t).abs() < 1e-12);
        assert!((c.offset - 0.2 * t).abs() < 1e-12);
    }

    /// 2027-01-02 (the user's table): the Ø3.175 engraving point of 90° was
    /// taken for being the smallest.
    #[test]
    fn a_chamfer_mill_comes_before_an_engraving_point() {
        use crate::cam::tool::WorkFit;
        let of = |id: u64, d: f64, tip: f64, engraving_point: bool, work_fit: WorkFit| CuttingToolSpec {
            id: ToolId(id),
            engraving_point,
            work_fit,
            ..tool(90.0, tip, d, 4.0)
        };
        let point = of(64, 3.175, 0.2, true, WorkFit::General);
        let (d4, d6) = (of(81, 4.0, 0.0, false, WorkFit::General), of(82, 6.0, 0.0, false, WorkFit::General));
        let picked = |tools: &[CuttingToolSpec]| pick(tools, None).map(|t| t.id.0);
        assert_eq!(picked(&[point.clone(), d6.clone(), d4.clone()]), Some(81));
        // Made for the material counts among chamfer mills, not across.
        let meant = CuttingToolSpec { work_fit: WorkFit::Meant, ..d6.clone() };
        assert_eq!(picked(&[point.clone(), d4.clone(), meant]), Some(82));
        let point_meant = CuttingToolSpec { work_fit: WorkFit::Meant, ..point.clone() };
        assert_eq!(picked(&[point_meant, d4.clone()]), Some(81));
        // Only the engraving point, or only it has the angle.
        assert_eq!(picked(&[point.clone()]), Some(64));
        let wrong = CuttingToolSpec { tip_angle_deg: Some(60.0), ..d4 };
        let model = ChamferGeom { model_width: Some(0.5), model_half_angle_deg: Some(45.0), part_inside: true, open: false };
        assert_eq!(pick(&[point, wrong], Some(&model)).map(|t| t.id.0), Some(64));
    }

    /// The tool table says which chamfer mills are engraving points.
    #[test]
    fn the_table_marks_engraving_points() {
        let mut lib = crate::cam::tool_library::ToolLibrary::default();
        let base = lib.tools[0].clone();
        let of = |number: u32, diameter: f64, flutes: u32, engraving: Option<bool>| crate::cam::tool_library::LibraryTool {
            number,
            diameter,
            flutes,
            engraving,
            kind: ToolKind::ChamferMill,
            tip_diameter: 0.2,
            tip_angle_deg: 90.0,
            flute_length: 4.0,
            ..base.clone()
        };
        // One flute is an engraving point, unless the table says otherwise.
        lib.tools = vec![of(64, 3.175, 1, None), of(81, 4.0, 3, None), of(82, 6.0, 1, Some(false)), of(83, 3.0, 3, Some(true))];
        let specs = lib.to_session_tools(crate::cam::work_material::Material::default());
        let points: Vec<u64> = specs.iter().filter(|s| s.engraving_point).map(|s| s.id.0).collect();
        assert_eq!(points, [64, 83]);
        assert_eq!(pick(&specs, None).map(|t| t.id.0), Some(81));
    }

    #[test]
    fn refusals() {
        // Not a chamfer mill.
        let mut em = tool(90.0, 0.0, 6.0, 6.0);
        em.kind = ToolKind::EndMill;
        assert!(chamfer_cut(&em, &ChamferParams::default(), None).is_err());
        // Angle unknown.
        let mut t = tool(90.0, 0.0, 6.0, 6.0);
        t.tip_angle_deg = None;
        assert!(chamfer_cut(&t, &ChamferParams::default(), None).unwrap_err().contains("Spitzenwinkel"));
        // Deeper than the flute.
        assert!(chamfer_cut(&tool(90.0, 0.0, 10.0, 0.8), &ChamferParams::default(), None).unwrap_err().contains("Schneidenlänge"));
        // Wider than the tool.
        let big = ChamferParams { width: 3.0, tip_offset: 0.5 };
        assert!(chamfer_cut(&tool(90.0, 0.0, 4.0, 10.0), &big, None).unwrap_err().contains("wirksamer"));
        // Model chamfer 30° with a 90° tool.
        let g = ChamferGeom { part_inside: true, model_width: Some(1.0), model_half_angle_deg: Some(30.0), open: false };
        assert!(chamfer_cut(&tool(90.0, 0.0, 6.0, 6.0), &ChamferParams::default(), Some(&g)).unwrap_err().contains("60°"));
        // Model width wins over the parameter.
        let g = ChamferGeom { part_inside: true, model_width: Some(1.0), model_half_angle_deg: Some(45.0), open: false };
        let c = chamfer_cut(&tool(90.0, 0.0, 6.0, 6.0), &ChamferParams::default(), Some(&g)).unwrap();
        assert!((c.width - 1.0).abs() < 1e-12);
    }
}

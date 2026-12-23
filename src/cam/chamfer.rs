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

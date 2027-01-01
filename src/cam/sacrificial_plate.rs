//! Sacrificial plate (Opferplatte) under the stock.
//!
//! It lies on the table, the stock lies on it. Cutting may enter it by
//! [`BREAK_THROUGH_MM`], drills by their point length on top; anything deeper,
//! any other tool part and rapids moving sideways in it are refused.

use crate::cam::collision::cylinder_hits_aabb;
use crate::cam::rest_machining::accessibility::ToolAssemblyProfile;
use crate::cam::stock::StockBox;
use crate::cam::tool::CuttingToolSpec;
use crate::cam::toolpath::{MotionType, Toolpath};
use crate::geometry::bounding_box::Aabb;
use glam::{DVec3, dvec3};
use serde::{Deserialize, Serialize};

pub const BREAK_THROUGH_MM: f64 = 0.5;
/// A path this close to the stock underside reaches it [mm].
pub const REACH_TOL_MM: f64 = 0.05;
const EPS_MM: f64 = 0.01;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SacrificialPlate {
    pub thickness: f64,
    /// Overhang beyond the stock all round.
    pub margin: f64,
}

impl Default for SacrificialPlate {
    /// MDF 10 mm, 10 mm overhang.
    fn default() -> Self {
        Self {
            thickness: 10.0,
            margin: 10.0,
        }
    }
}

/// Length of a drill point [mm]: (D/2) / tan(σ/2); 0 for other tools.
pub fn drill_point_length(tool: &CuttingToolSpec) -> f64 {
    if !tool.kind.is_drill() {
        return 0.0;
    }
    if let Some(c) = tool.centre {
        return c.point_height();
    }
    let default = if tool.kind == crate::cam::tool::ToolKind::CenterDrill { 90.0 } else { 118.0 };
    let angle = tool.tip_angle_deg.unwrap_or(default).clamp(30.0, 180.0);
    tool.diameter * 0.5 / (angle.to_radians() * 0.5).tan()
}

/// Depth a cutting edge may go below the stock underside.
pub fn allowed_depth(tool: &CuttingToolSpec) -> f64 {
    BREAK_THROUGH_MM + drill_point_length(tool)
}

impl SacrificialPlate {
    pub fn aabb(&self, stock: &StockBox) -> Aabb {
        let m = self.margin.max(0.0);
        let s = stock.aabb;
        Aabb {
            min: dvec3(s.min.x - m, s.min.y - m, s.min.z - self.thickness),
            max: dvec3(s.max.x + m, s.max.y + m, s.min.z),
        }
    }

    /// First place where `path` uses the plate beyond what is allowed.
    pub fn violation(
        &self,
        stock: &StockBox,
        path: &Toolpath,
        tool: &CuttingToolSpec,
        axis: DVec3,
    ) -> Option<(usize, DVec3, String)> {
        let bb = self.aabb(stock);
        let lowered = |d: f64| Aabb {
            min: bb.min,
            max: dvec3(bb.max.x, bb.max.y, bb.max.z - d - EPS_MM),
        };
        let allowed = allowed_depth(tool);
        let segs = ToolAssemblyProfile::from_tool(tool).segments();
        for (i, w) in path.points.windows(2).enumerate() {
            let (a, b) = (w[0].position, w[1].position);
            let d = b - a;
            let rapid = w[1].motion != MotionType::Feed;
            // Along the axis a rapid only retraces the tool's own hole.
            let sideways = (d - axis * d.dot(axis)).length() > 1e-6;
            for s in &segs {
                let cutting = s.component.is_cutting();
                let depth = if cutting && !(rapid && sideways) { allowed } else { 0.0 };
                let zone = lowered(depth);
                if zone.max.z <= zone.min.z {
                    continue;
                }
                let pitch = (s.radius_mm * 0.25).clamp(0.05, 0.5);
                let n = (d.length() / pitch).ceil().max(1.0) as usize;
                for k in 0..=n {
                    let tip = a.lerp(b, k as f64 / n as f64);
                    if cylinder_hits_aabb(
                        tip + axis * s.z0_mm,
                        axis,
                        s.z1_mm - s.z0_mm,
                        s.radius_mm,
                        &zone,
                    ) {
                        let what = if !cutting {
                            t!("plate.component_in_plate", component = s.component.label_de())
                        } else if rapid && sideways {
                            t!("plate.rapid_sideways").into()
                        } else {
                            t!("plate.cut_too_deep", allowed = format!("{allowed:.2}"))
                        };
                        return Some((
                            i,
                            tip,
                            t!(
                                "plate.at",
                                what = what,
                                x = format!("{:.2}", tip.x),
                                y = format!("{:.2}", tip.y),
                                z = format!("{:.2}", tip.z)
                            ),
                        ));
                    }
                }
            }
        }
        None
    }
}

/// Vertical path that reaches or passes the stock underside while cutting.
pub fn reaches_underside(stock: &StockBox, path: &Toolpath, axis: DVec3) -> bool {
    axis.dot(DVec3::Z) > 0.999_999
        && path.points.iter().any(|p| {
            p.motion == MotionType::Feed && p.position.z <= stock.aabb.min.z + REACH_TOL_MM
        })
}

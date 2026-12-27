//! Surface of a 3D finishing in three levels (2026-12-28): how high the ridges
//! between two rows may stand follows from the workpiece material and the
//! level, the step-over from that and the radius the cutter cuts with; the
//! direction of the rows from the shape of a relief.

use crate::cam::operations::{CamOperation, OperationKind};
use crate::cam::threed_finishing::ThreeDFinishingParams;
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::cam::work_material::{Material, MaterialGroup};
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// How smooth a 3D finishing leaves the surface.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SurfaceLevel {
    Coarse,
    Good,
    Fine,
}

/// Widest step-over as a share of the cutter's Ø.
const MAX_SHARE: f64 = 0.4;
const MIN_STEPOVER_MM: f64 = 0.05;
/// Slopes this much stronger one way than across it turn the rows.
const CLEARLY: f64 = 2.0;
/// Mean square of the slope a flat relief stays below (about 3°).
const FLAT: f64 = 0.003;

impl SurfaceLevel {
    pub const ALL: [Self; 3] = [Self::Coarse, Self::Good, Self::Fine];

    pub fn label(self) -> &'static str {
        match self {
            Self::Coarse => t!("surface_level.coarse"),
            Self::Good => t!("surface_level.good"),
            Self::Fine => t!("surface_level.fine"),
        }
    }

    /// Height of the ridges between two rows on level ground [mm]. Rules of
    /// thumb, no table: wood and tooling board are sanded and their fibres
    /// stand higher than fine ridges; metal shows every one. Not below
    /// 0.01 mm: the path itself is no more exact than that.
    pub fn ridge_mm(self, material: Material) -> f64 {
        let [coarse, good, fine] = match material.data().group {
            MaterialGroup::Wood => [0.10, 0.04, 0.02],
            MaterialGroup::Plastic | MaterialGroup::Composite => [0.06, 0.025, 0.012],
            _ => [0.04, 0.02, 0.01],
        };
        match self {
            Self::Coarse => coarse,
            Self::Good => good,
            Self::Fine => fine,
        }
    }
}

/// Radius that shapes the ridges: a ball's own, the corner of a bull nose.
/// `None`: others leave steps, no ridges of a set height.
fn ridge_radius(tool: &CuttingToolSpec) -> Option<f64> {
    let r = 0.5 * tool.diameter;
    let c = match tool.kind {
        ToolKind::BallMill => r,
        ToolKind::BullNose => tool.corner_radius.min(r),
        _ => return None,
    };
    (c > 1e-6).then_some(c)
}

/// Step-over [mm] for that level; `None`: not with this tool.
pub fn stepover_for(level: SurfaceLevel, tool: &CuttingToolSpec, material: Material) -> Option<f64> {
    let r = ridge_radius(tool)?;
    // (A ridge as high as the radius: only the share of the Ø bounds it.)
    let so = ThreeDFinishingParams::stepover_from_scallop(r, level.ridge_mm(material)).unwrap_or(f64::INFINITY);
    let so = so.min(MAX_SHARE * tool.diameter);
    Some(((so * 100.0 + 1e-9).floor() / 100.0).max(MIN_STEPOVER_MM))
}

/// The step-over of the level chosen in `op`, after its tool or the material
/// changed. A tool that knows no levels ends it.
pub fn follow(op: &mut CamOperation, tool: &CuttingToolSpec, material: Material) {
    let Some(level) = op.surface_level.filter(|_| op.kind == OperationKind::ThreeDFinishing) else { return };
    match stepover_for(level, tool, material) {
        Some(so) => op.stepover = so,
        None => op.surface_level = None,
    }
}

/// Another step-over than the level's was entered: it no longer holds.
pub fn drop_if_changed(op: &mut CamOperation, tool: &CuttingToolSpec, material: Material) {
    if op.surface_level.is_some_and(|l| stepover_for(l, tool, material).is_none_or(|so| (so - op.stepover).abs() > 1e-6)) {
        op.surface_level = None;
    }
}

/// Chooses a level. `relief`: its triangles, tool axis up; there the rows also
/// get the direction that suits its shape and, but for the coarse level and
/// only with a ball, an even distance on the flanks. A rest finishing and
/// other surfaces keep their direction. False: not with this tool.
pub fn choose(op: &mut CamOperation, level: SurfaceLevel, tool: &CuttingToolSpec, material: Material, relief: Option<&[[DVec3; 3]]>) -> bool {
    let Some(so) = stepover_for(level, tool, material) else { return false };
    op.surface_level = Some(level);
    op.stepover = so;
    if let Some(tris) = relief.filter(|_| !op.rest_finish && !op.pencil) {
        op.rows.angle_deg = best_angle(tris);
        op.rows.cross = false;
        op.rows.even = level != SurfaceLevel::Coarse && tool.kind == ToolKind::BallMill;
    }
    true
}

/// Direction of the rows [°, 0..180) that runs up and down most of the slopes:
/// along a flank the rows lie further apart on it. 0 where no direction
/// stands out. Upright walls do not count (no row lies on them).
pub fn best_angle(tris: &[[DVec3; 3]]) -> f64 {
    let (mut xx, mut xy, mut yy, mut area) = (0.0, 0.0, 0.0, 0.0);
    for [a, b, c] in tris {
        let n = (*b - *a).cross(*c - *a);
        let len = n.length();
        if len < 1e-12 || n.z < 0.1 * len {
            continue;
        }
        let (x, y) = (n.x / len, n.y / len);
        xx += len * x * x;
        xy += len * x * y;
        yy += len * y * y;
        area += len;
    }
    let half = 0.5 * (xx + yy);
    let off = (0.25 * (xx - yy).powi(2) + xy * xy).sqrt();
    let (most, least) = (half + off, half - off);
    if area <= 0.0 || most < FLAT * area || most < CLEARLY * least {
        return 0.0;
    }
    let deg = 0.5 * (2.0 * xy).atan2(xx - yy).to_degrees();
    ((deg / 5.0).round() * 5.0).rem_euclid(180.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::object_id::{FeatureId, OperationId, ToolId};

    fn ball(d: f64) -> CuttingToolSpec {
        CuttingToolSpec { kind: ToolKind::BallMill, corner_radius: 0.5 * d, ..CuttingToolSpec::end_mill(ToolId(1), "K", d) }
    }

    fn finishing() -> CamOperation {
        crate::cam::operations::defaults_for_kind(OperationId(1), FeatureId(1), OperationKind::ThreeDFinishing)
    }

    /// The ridge the step-over leaves is no higher than asked; finer levels
    /// and harder materials lie closer; every material has its values.
    #[test]
    fn the_stepover_keeps_the_ridges_low() {
        for d in [0.5, 1.0, 3.0, 6.0, 12.0] {
            let t = ball(d);
            for m in Material::ALL {
                let so = SurfaceLevel::ALL.map(|l| {
                    let so = stepover_for(l, &t, m).unwrap();
                    let (r, half) = (0.5 * d, 0.5 * so);
                    assert!(r - (r * r - half * half).sqrt() <= l.ridge_mm(m) + 1e-9, "Ø{d} {m:?} {l:?}: {so}");
                    assert!(so <= MAX_SHARE * d + 1e-9);
                    so
                });
                assert!(so[0] >= so[1] && so[1] > so[2], "Ø{d} {m:?}: {so:?}");
            }
        }
        let good = |m| stepover_for(SurfaceLevel::Good, &ball(6.0), m).unwrap();
        assert!(good(Material::Wood) > good(Material::Pom) && good(Material::Pom) > good(Material::C45));
        // A flat end mill leaves steps, no ridges.
        assert_eq!(stepover_for(SurfaceLevel::Good, &CuttingToolSpec::end_mill(ToolId(1), "E", 6.0), Material::Wood), None);
    }

    /// Tool and material change the step-over, a value entered by hand ends
    /// the level.
    #[test]
    fn the_level_follows_tool_and_material() {
        let machine = crate::cam::tool_library::ToolLibrary::default().machine;
        let mut op = finishing();
        assert!(choose(&mut op, SurfaceLevel::Good, &ball(6.0), Material::Wood, None));
        let wood = op.stepover;
        crate::cam::cutting_data::change_tool(&mut op, &ball(6.0), &machine, Material::C45);
        assert!(op.stepover < wood && op.surface_level == Some(SurfaceLevel::Good));
        let steel = op.stepover;
        crate::cam::cutting_data::change_tool(&mut op, &ball(3.0), &machine, Material::C45);
        assert!(op.stepover < steel);
        drop_if_changed(&mut op, &ball(3.0), Material::C45);
        assert!(op.surface_level.is_some());
        let saved: CamOperation = serde_json::from_str(&serde_json::to_string(&op).unwrap()).unwrap();
        assert_eq!(saved.surface_level, op.surface_level);
        op.stepover = 0.9;
        drop_if_changed(&mut op, &ball(3.0), Material::C45);
        assert_eq!(op.surface_level, None);
    }

    /// Rows go across a ridge, whichever way it runs; a dome has none.
    #[test]
    fn rows_run_up_and_down_the_slopes() {
        let relief = |h: &dyn Fn(f64, f64) -> f64| {
            let p = |i: i32, j: i32| DVec3::new(i as f64, j as f64, h(i as f64, j as f64));
            let mut out = Vec::new();
            for i in -20..20 {
                for j in -20..20 {
                    out.push([p(i, j), p(i + 1, j), p(i + 1, j + 1)]);
                    out.push([p(i, j), p(i + 1, j + 1), p(i, j + 1)]);
                }
            }
            out
        };
        for along in [0.0_f64, 30.0, 90.0, 135.0] {
            let (s, c) = along.to_radians().sin_cos();
            let a = best_angle(&relief(&|x, y| 5.0 * (-(y * c - x * s).powi(2) / 30.0).exp()));
            let off = (a - along - 90.0).rem_euclid(180.0);
            assert!(off.min(180.0 - off) < 5.1, "ridge at {along}°: rows at {a}°");
        }
        assert_eq!(best_angle(&relief(&|x, y| 5.0 * (-(x * x + y * y) / 60.0).exp())), 0.0);
        assert_eq!(best_angle(&relief(&|_, y| 0.001 * y)), 0.0);
        let mut op = finishing();
        let ridge = relief(&|_, y| 5.0 * (-y * y / 30.0).exp());
        assert!(choose(&mut op, SurfaceLevel::Fine, &ball(6.0), Material::Wood, Some(&ridge)));
        assert!(op.rows.angle_deg == 90.0 && op.rows.even && !op.rows.cross);
    }
}

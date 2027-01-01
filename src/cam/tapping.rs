//! Gewindebohren: an internal thread cut into a drilled core hole with a
//! machine tap.
//!
//! The tap has the thread's nominal Ø and pitch; it advances one pitch per
//! revolution, so the feed is rpm × pitch exactly. At the bottom the
//! spindle reverses and the tap backs out at the same feed. How the
//! machine keeps feed and spindle in step is its profile's setting
//! ([`TappingMode`]):
//! - spindle encoder: rigid tapping, LinuxCNC `G33.1` (the motion follows
//!   the spindle, reversal and return included);
//! - no encoder: a floating (length-compensating) tap holder takes up the
//!   difference — `G1` in at F = S × P, `M4`, `G1` out, `M3`;
//! - not set: tapping is refused (a rigid holder without synchronisation
//!   breaks the tap).
//!
//! The lead chamfer of the tap cuts no full thread: a tap of chamfer form C
//! (DIN 2197, 2–3 threads, for blind and through holes) is assumed, its tip
//! goes [`LEAD_PITCHES`] × P below the last full thread. A tap cuts only
//! the thread ring; the core hole must be drilled before it (Ø about
//! D − P, DIN 336).

use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::operations::{CamOperation, OperationKind};
use crate::cam::thread::{ResolvedThread, ThreadSeries, ThreadSite, ThreadSpec};
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::scene::object_id::OperationId;
use serde::{Deserialize, Serialize};

/// Tap Ø vs nominal Ø [mm].
pub const SIZE_TOL_MM: f64 = 0.05;
/// Tap pitch vs thread pitch [mm].
pub const PITCH_TOL_MM: f64 = 1e-3;
/// Lead chamfer of the tap in pitches (form C: 2–3 threads; the upper end).
pub const LEAD_PITCHES: f64 = 3.0;
/// Start of the tapping move above the material [mm] (R plane): the tap
/// reaches its speed before it touches.
pub const START_ABOVE_MM: f64 = 2.0;
/// Core hole drill vs D − P [mm]: wider leaves too little thread, narrower
/// overloads the tap.
pub const CORE_TOL_MM: f64 = 0.15;
/// Cutting speed of an HSS-E tap [m/min] (assumption: the low end of the
/// usual 5–20 m/min for steel; the setting decides).
pub const VC_M_MIN: f64 = 8.0;
/// Highest cutting speed accepted for tapping [m/min] (HSS-E taps in
/// aluminium reach about 20–30; more than that is a wrong speed, e.g. a
/// router spindle that cannot turn slower).
pub const MAX_VC_M_MIN: f64 = 30.0;

/// How the machine taps (machine profile).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TappingMode {
    /// Not entered: tapping is refused.
    #[default]
    Unset,
    /// Spindle with encoder (index): rigid tapping, `G33.1`.
    Rigid,
    /// No encoder: floating tap holder, `G1` in / `M4` / `G1` out.
    Floating,
}

impl TappingMode {
    pub const ALL: [Self; 3] = [Self::Unset, Self::Rigid, Self::Floating];
    pub fn label(self) -> &'static str {
        match self {
            Self::Unset => t!("tapping.mode.unset"),
            Self::Rigid => t!("tapping.mode.rigid"),
            Self::Floating => t!("tapping.mode.floating"),
        }
    }
}

/// The tap `tool` cuts the thread `nominal` × `pitch`.
pub fn tap_fits(tool: &CuttingToolSpec, nominal: f64, pitch: f64) -> bool {
    tool.kind == ToolKind::Tap
        && nominal > 0.0
        && (tool.diameter - nominal).abs() <= SIZE_TOL_MM + 1e-9
        && (tool.thread_pitch - pitch).abs() <= PITCH_TOL_MM
}

/// Depth of the tap's tip for `length` mm of full thread [mm].
pub fn tip_depth(length: f64, pitch: f64) -> f64 {
    length + LEAD_PITCHES * pitch
}

/// The tap for a thread `nominal` × `pitch` with `length` mm full thread:
/// of that size and pitch, long enough; the lowest id.
pub fn pick_tap(tools: &[CuttingToolSpec], nominal: f64, pitch: f64, length: f64) -> Option<&CuttingToolSpec> {
    tools
        .iter()
        .filter(|t| tap_fits(t, nominal, pitch))
        .filter(|t| length <= 0.0 || t.usable_depth() + 1e-6 >= tip_depth(length, pitch))
        .min_by_key(|t| (t.work_fit, t.id.0))
}

/// The thread a tapping operation cuts in `feature` (`depth` the hole
/// depth): internal, right-hand, not tapered.
pub fn resolve(spec: &ThreadSpec, feature_kind: FeatureKind, primary: f64, depth: f64, hole: crate::cam::feature::HoleKind) -> Result<(ResolvedThread, ThreadSite), String> {
    if feature_kind != FeatureKind::Hole {
        return Err(t!("tapping.not_hole").into());
    }
    let site = crate::cam::thread::site_of(feature_kind, primary, depth, hole);
    let spec = ThreadSpec { internal: true, ..*spec };
    let t = spec.resolve(&site)?;
    if t.series == ThreadSeries::Npt {
        return Err(t!("tapping.no_taper").into());
    }
    if !t.right_hand {
        return Err(t!("tapping.left_hand").into());
    }
    Ok((t, site))
}

/// Why `tool` cannot tap the operation's thread (`None`: it can).
pub fn tool_problem(op: &CamOperation, feature: &CamFeature, tool: &CuttingToolSpec) -> Option<String> {
    if tool.kind != ToolKind::Tap {
        return Some(t!("tapping.not_tap", name = tool.name));
    }
    let depth = op.depth.max(feature.dimensions.depth).max(0.0);
    let (t, _) = match resolve(&op.thread, feature.kind, feature.dimensions.primary, depth, feature.hole_kind) {
        Ok(r) => r,
        Err(e) => return Some(e),
    };
    if !tap_fits(tool, t.nominal, t.pitch) {
        return Some(t!(
            "tapping.tap_size",
            tool = tool.name,
            d = format!("{:.2}", tool.diameter),
            p = format!("{:.3}", tool.thread_pitch),
            des = t.designation()
        ));
    }
    let vc = std::f64::consts::PI * tool.diameter * op.spindle_rpm / 1000.0;
    if vc > MAX_VC_M_MIN + 1e-9 {
        return Some(t!(
            "tapping.too_fast",
            n = format!("{:.0}", op.spindle_rpm),
            vc = format!("{vc:.0}"),
            max = format!("{MAX_VC_M_MIN:.0}")
        ));
    }
    let core = crate::cam::thread::core_drill_d(t.series, t.nominal, t.pitch);
    if (feature.dimensions.primary - core).abs() > CORE_TOL_MM + 1e-9 {
        return Some(t!(
            "tapping.core_mismatch",
            d = format!("{:.2}", feature.dimensions.primary),
            des = t.designation(),
            core = format!("{core:.2}")
        ));
    }
    if tool.usable_depth() + 1e-6 < tip_depth(t.length, t.pitch).min(depth) {
        return Some(t!(
            "tapping.tap_short",
            need = format!("{:.1}", tip_depth(t.length, t.pitch).min(depth)),
            usable = format!("{:.1}", tool.usable_depth())
        ));
    }
    None
}

/// Why the tapping operation `op` is not pre-drilled as it must be; `None`
/// when a drilling operation on the same hole before it makes the core
/// hole. `order` is the execution order (empty: the order of `ops`).
pub fn predrill_problem(
    op: &CamOperation,
    feature: &CamFeature,
    ops: &[CamOperation],
    order: &[OperationId],
    tools: &[CuttingToolSpec],
) -> Option<String> {
    if op.kind != OperationKind::Tapping {
        return None;
    }
    let tap = op.tool_id.and_then(|id| tools.iter().find(|t| t.id == id))?;
    let pos = |id: OperationId| {
        if order.is_empty() {
            ops.iter().position(|o| o.id == id)
        } else {
            order.iter().position(|o| *o == id)
        }
    };
    let me = pos(op.id);
    let drilled = ops
        .iter()
        // Bohrungsgrund planen mills only the drill point: no pre-drilling.
        .filter(|o| o.enabled && o.kind == OperationKind::Drilling && !o.bore_floor && o.feature_id == op.feature_id && o.id != op.id)
        .filter(|o| match (pos(o.id), me) {
            (Some(a), Some(b)) => a < b,
            _ => true,
        })
        .filter_map(|o| {
            if o.helix_bore {
                Some(feature.dimensions.primary)
            } else {
                o.tool_id.and_then(|id| tools.iter().find(|t| t.id == id)).map(|t| t.diameter)
            }
        })
        .collect::<Vec<f64>>();
    if drilled.is_empty() {
        return Some(t!("tapping.not_predrilled", d = format!("{:.2}", feature.dimensions.primary)));
    }
    // A core drill as wide as the tap leaves no thread; one much narrower
    // than the hole overloads the tap.
    if drilled.iter().any(|d| *d < tap.diameter - 1e-6 && *d >= feature.dimensions.primary - CORE_TOL_MM - 1e-6) {
        return None;
    }
    Some(t!(
        "tapping.core_drill_mismatch",
        drill = format!("{:.2}", drilled[0]),
        hole = format!("{:.2}", feature.dimensions.primary)
    ))
}

/// Speed [1/min] of a tap Ø `d` at [`VC_M_MIN`], within the machine's
/// range.
pub fn start_rpm(d: f64, rpm_min: f64, rpm_max: f64) -> f64 {
    let n = VC_M_MIN * 1000.0 / (std::f64::consts::PI * d.max(0.5));
    let n = (n / 10.0).round() * 10.0;
    if rpm_max > rpm_min && rpm_min > 0.0 {
        n.clamp(rpm_min, rpm_max)
    } else {
        n
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::object_id::ToolId;

    fn tap(id: u64, d: f64, p: f64, len: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("M{d}"), d);
        t.kind = ToolKind::Tap;
        t.thread_pitch = p;
        t.flute_length = len;
        t
    }

    #[test]
    fn tap_only_its_own_thread() {
        let t = tap(1, 8.0, 1.25, 30.0);
        assert!(tap_fits(&t, 8.0, 1.25));
        assert!(!tap_fits(&t, 8.0, 1.0), "fine pitch");
        assert!(!tap_fits(&t, 10.0, 1.25));
    }

    #[test]
    fn pick_needs_the_lead_chamfer_too() {
        let tools = vec![tap(1, 8.0, 1.25, 15.0), tap(2, 8.0, 1.25, 30.0)];
        // 12 mm thread + 3 × 1.25 lead = 15.75 > 15.
        assert_eq!(pick_tap(&tools, 8.0, 1.25, 12.0).map(|t| t.id), Some(ToolId(2)));
        assert_eq!(pick_tap(&tools, 8.0, 1.25, 10.0).map(|t| t.id), Some(ToolId(1)));
        assert!(pick_tap(&tools, 8.0, 1.0, 10.0).is_none());
    }

    #[test]
    fn rpm_from_cutting_speed() {
        // 8 m/min on Ø8: 318 → 320.
        assert_eq!(start_rpm(8.0, 0.0, 0.0), 320.0);
        assert_eq!(start_rpm(8.0, 500.0, 24000.0), 500.0);
    }
}

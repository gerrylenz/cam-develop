//! Central machine kinematics: at most 3 + 1 axes.
//!
//! - Three linear axes X, Y, Z.
//! - At most **one** rotary axis: for positioning and then clamped (3+1), or
//!   turning while cutting for the strategies about that axis
//!   ([`AxisRequirement::WRAPPED`]). No second rotary axis.
//! - Angles inside the program are the turn θ of the part, right-handed about
//!   the axis; the control may count the other way ([`RotaryAxis::reversed`]).
//!
//! Nothing about the rotary axis is invented: its direction, limits and the
//! postprocessor's ability to output it are explicit data. Missing data is
//! never a proof of feasibility ([`RotaryConfig::Unconfigured`] ⇒ every
//! orientation that needs the rotary axis is "not provable").
//!
//! Collision (Phase 14.28) and material authority (RestVolume3D) are not
//! touched here; this module only decides which axes / orientations the
//! machine can provide.

use crate::cam::operations::OperationKind;
use glam::{DQuat, DVec3};
use serde::{Deserialize, Serialize};

/// Max deviation [deg] between required tool orientation and the spindle for
/// pure 3-axis cutting (same value as the existing machine check).
pub const MACHINE_PARALLEL_MAX_DEG: f64 = 5.0;

/// Rotary axis name (ISO 841: A about X, B about Y, C about Z).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RotaryAxisName {
    A,
    B,
    C,
}

impl RotaryAxisName {
    pub fn label(self) -> &'static str {
        match self {
            Self::A => "A",
            Self::B => "B",
            Self::C => "C",
        }
    }
}

/// Explicit rotary axis data (machine frame = frame of the base setup).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RotaryAxis {
    pub name: RotaryAxisName,
    /// Rotation axis direction in machine coordinates (unit).
    pub axis_machine: DVec3,
    /// Travel limits [deg] (min, max) as entered: in the control's angle, the
    /// one the program writes. For the turn θ take [`Self::travel_theta`].
    /// `None` = no limits: the axis turns endlessly, every rotary position is
    /// reachable.
    pub limits_deg: Option<(f64, f64)>,
    /// A point on the rotary axis in the coordinates of the base work
    /// offset (G54 of the setup without rotation). Known: one work offset
    /// serves every rotary position (the program turns the coordinates
    /// about the axis); `None`: each positioned setup has its own offset.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub center_wcs: Option<DVec3>,
    /// The control turns the table against the right-hand rule about the
    /// axis direction: the program writes the negated angle.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub reversed: bool,
    /// Three-jaw chuck on the axis and where the axis stands on the table
    /// (accepted 2026-12-06). `None`: not entered — the part is not clamped
    /// on the axis.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chuck: Option<RotaryChuck>,
}

impl RotaryAxis {
    /// The control's angle for the turn θ, and the other way round.
    pub fn program_angle(&self, theta: f64) -> f64 {
        if self.reversed { -theta } else { theta }
    }

    /// The travel in the turn θ (min, max); `None`: endless.
    pub fn travel_theta(&self) -> Option<(f64, f64)> {
        let (a, b) = self.limits_deg?;
        let (a, b) = (self.program_angle(a), self.program_angle(b));
        Some((a.min(b), a.max(b)))
    }
}

/// Three-jaw chuck of the rotary axis, in table coordinates (as the work
/// envelope): the axis at `axis_height` above the table top, `axis_cross`
/// across it in the table plane and the chuck face at `face_pos` along it
/// (both about the table centre). The part sticks out towards +axis.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RotaryChuck {
    pub axis_height: f64,
    pub axis_cross: f64,
    pub face_pos: f64,
    /// Outer Ø of the chuck body (also the jaws' envelope) [mm].
    pub chuck_d: f64,
    /// Length of the chuck body behind its face [mm].
    pub body_len: f64,
    /// How far the jaws stand out in front of the face [mm].
    pub jaw_len: f64,
    /// The chuck stands on the table (ribbon Vorbereiten → Maschine →
    /// Futter); off: not shown, not checked, no clamping. Default: on.
    #[serde(default = "on_table_default")]
    pub on_table: bool,
}

fn on_table_default() -> bool {
    true
}

/// The part clamped in the chuck of the rotary axis: the chuck as it was
/// entered and the axis direction (world) at the time of clamping.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RotaryMount {
    pub chuck: RotaryChuck,
    pub axis: DVec3,
    /// Length of the stock (without one: of the part) inside the jaws [mm].
    pub clamp_len: f64,
    /// Ø of the part across the axis (its box) — the jaws close onto it when
    /// there is no stock.
    #[serde(default)]
    pub part_d: f64,
    /// Middle of the table's top the chuck is measured from (scene); in
    /// older projects the origin.
    #[serde(default)]
    pub base: DVec3,
}

impl RotaryMount {
    /// Where the jaws end, on the axis (world).
    pub fn jaw_end(&self) -> DVec3 {
        self.chuck.face_centre(self.base, self.axis) + self.axis * self.chuck.jaw_len
    }
}

/// Rotary axis direction on the table turned by `steps` × 90° about Z (the
/// chuck's mounting direction). Lying in the table plane, snapped to ±X/±Y.
pub fn axis_turned_90(u: DVec3, steps: i32) -> DVec3 {
    let a = u.y.atan2(u.x) + steps as f64 * std::f64::consts::FRAC_PI_2;
    let v = DVec3::new(a.cos(), a.sin(), 0.0);
    if v.x.abs() >= v.y.abs() { DVec3::X * v.x.signum() } else { DVec3::Y * v.y.signum() }
}

/// Name of the rotary axis along `u`: A about X, B about Y, C about Z.
pub fn axis_name_for(u: DVec3) -> RotaryAxisName {
    let a = u.abs();
    if a.x >= a.y && a.x >= a.z {
        RotaryAxisName::A
    } else if a.y >= a.z {
        RotaryAxisName::B
    } else {
        RotaryAxisName::C
    }
}

/// Shown direction of an axis, e.g. `+X`, `−Y`.
pub fn axis_dir_label(u: DVec3) -> String {
    let n = axis_name_for(u);
    let c = match n {
        RotaryAxisName::A => u.x,
        RotaryAxisName::B => u.y,
        RotaryAxisName::C => u.z,
    };
    format!("{}{}", if c < 0.0 { "−" } else { "+" }, ["X", "Y", "Z"][n as usize])
}

/// Turn of the chuck model (built along +X) onto the axis `u`: in the table
/// plane about Z (−X is +X turned half round about Z, not tipped over).
pub fn chuck_model_turn(u: DVec3) -> DQuat {
    if u.z.abs() < 1e-9 {
        DQuat::from_rotation_z(u.y.atan2(u.x))
    } else {
        DQuat::from_rotation_arc(DVec3::X, u.normalize())
    }
}

impl RotaryChuck {
    /// A chuck with the measures of its model (Ø, body length, jaw
    /// overhang) at the start position: lying on the `table` (its size) at
    /// the −axis edge (body on the table), axis across in the middle.
    pub fn at_start(dims: (f64, f64, f64), u: DVec3, table: DVec3) -> Self {
        let half = (table * 0.5).dot(u.abs());
        let (d, body_len, jaw_len) = dims;
        Self {
            axis_height: 0.5 * d,
            axis_cross: 0.0,
            face_pos: -half + body_len,
            chuck_d: d,
            body_len,
            jaw_len,
            on_table: true,
        }
    }

    pub fn is_valid(&self) -> bool {
        [self.axis_height, self.axis_cross, self.face_pos, self.chuck_d, self.body_len, self.jaw_len]
            .iter()
            .all(|v| v.is_finite())
            && self.axis_height > 0.0
            && self.chuck_d > 0.0
            && self.body_len > 0.0
            && self.jaw_len >= 0.0
    }

    /// Direction across the axis in the table plane (Z × u).
    pub fn cross_dir(u: DVec3) -> DVec3 {
        let c = DVec3::Z.cross(u);
        if c.length_squared() < 1e-12 { DVec3::Y } else { c.normalize() }
    }

    /// The chuck face centre (on the axis) in world, for a table whose top
    /// centre is `table_top_centre` and an axis along `u`.
    pub fn face_centre(&self, table_top_centre: DVec3, u: DVec3) -> DVec3 {
        table_top_centre + u * self.face_pos + Self::cross_dir(u) * self.axis_cross + DVec3::Z * self.axis_height
    }

    /// World boxes of the chuck body and of the jaws' envelope (cylinders of
    /// Ø `chuck_d` about the axis, as their bounding boxes).
    pub fn boxes(&self, table_top_centre: DVec3, u: DVec3) -> [(crate::geometry::bounding_box::Aabb, &'static str); 2] {
        let c = self.face_centre(table_top_centre, u);
        let r = 0.5 * self.chuck_d;
        let cyl = |a: DVec3, b: DVec3| {
            let lo = a.min(b);
            let hi = a.max(b);
            // A cylinder about u: its box grows by r across u.
            let grow = DVec3::splat(r) - u.abs() * r;
            crate::geometry::bounding_box::Aabb { min: lo - grow, max: hi + grow }
        };
        [
            (cyl(c - u * self.body_len, c), t!("kinematics.chuck_body")),
            (cyl(c, c + u * self.jaw_len), t!("kinematics.chuck_jaws")),
        ]
    }
}

/// State of the single rotary axis.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub enum RotaryConfig {
    /// Pure 3-axis machine.
    NotPresent,
    /// A rotary axis exists but its kinematics (direction / limits) are not
    /// configured — positioned 3+1 can never be proven.
    #[default]
    Unconfigured,
    Configured(RotaryAxis),
}

/// Machine capability model (max 3+1, rotary positioning only).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct MachineKinematics {
    pub rotary: RotaryConfig,
    /// The NC postprocessor can output and clamp the rotary position. Unknown
    /// / not implemented = `false` → setups that need a rotary position are
    /// not exportable.
    #[serde(default)]
    pub postprocessor_rotary_output: bool,
    /// The part lies on the table, not in the chuck of the rotary axis (no
    /// „Auf A-Achse spannen“): the axis cannot turn it, so no rotary
    /// position is planned (accepted 2026-12-08). Session state, set by the
    /// app from the mount; not saved with the machine.
    #[serde(skip)]
    pub part_off_axis: bool,
}

impl MachineKinematics {
    /// Linear axes that move simultaneously while cutting.
    pub const SIMULTANEOUS_LINEAR_AXES: u8 = 3;
    /// Maximum number of rotary axes (positioning only).
    pub const MAX_ROTARY_AXES: u8 = 1;

    #[cfg(test)]
    pub fn three_axis_only() -> Self {
        Self {
            rotary: RotaryConfig::NotPresent,
            postprocessor_rotary_output: false,
            part_off_axis: false,
        }
    }

    #[cfg(test)]
    /// Explicitly configured positioned rotary axis (validated).
    pub fn three_plus_one(
        axis: RotaryAxis,
        postprocessor_rotary_output: bool,
    ) -> Result<Self, String> {
        let n = axis.axis_machine.length();
        if !(n.is_finite() && (n - 1.0).abs() < 1e-6) {
            return Err("Rotationsachse: Richtung muss ein Einheitsvektor sein".into());
        }
        if let Some((lo, hi)) = axis.limits_deg {
            if !(lo.is_finite() && hi.is_finite() && lo <= hi) {
                return Err("Rotationsachse: ungültige Verfahrgrenzen".into());
            }
        }
        Ok(Self {
            rotary: RotaryConfig::Configured(axis),
            postprocessor_rotary_output,
            part_off_axis: false,
        })
    }

    pub fn summary_de(&self) -> String {
        let rot = match self.rotary {
            RotaryConfig::NotPresent => t!("kinematics.summary.no_rotary").to_string(),
            RotaryConfig::Unconfigured => t!("kinematics.summary.rotary_unconfigured").into(),
            RotaryConfig::Configured(a) => t!(
                "kinematics.summary.rotary",
                axis = a.name.label(),
                x = format!("{:.3}", a.axis_machine.x),
                y = format!("{:.3}", a.axis_machine.y),
                z = format!("{:.3}", a.axis_machine.z),
                limits = a
                    .limits_deg
                    .map(|(l, h)| format!("{l:.1}°…{h:.1}°"))
                    .unwrap_or_else(|| t!("kinematics.summary.endless").into())
            ),
        };
        t!(
            "kinematics.summary.machine",
            rot = rot,
            post = if self.postprocessor_rotary_output { t!("kinematics.summary.yes") } else { t!("kinematics.summary.no") }
        )
    }
}

/// Axes a strategy needs while it runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AxisRequirement {
    /// Linear axes moving simultaneously.
    pub simultaneous_linear: u8,
    /// Rotary axes the strategy itself drives (beyond the setup orientation).
    pub rotary_axes: u8,
    /// Rotary axis moves while cutting (4/5-axis simultaneous).
    pub rotary_simultaneous: bool,
}

impl AxisRequirement {
    pub const THREE_AXIS: Self = Self {
        simultaneous_linear: 3,
        rotary_axes: 0,
        rotary_simultaneous: false,
    };
    /// 4-axis simultaneous about the one rotary axis (Abwickeln).
    pub const WRAPPED: Self = Self {
        simultaneous_linear: 3,
        rotary_axes: 1,
        rotary_simultaneous: true,
    };
}

impl OperationKind {
    /// Declared axis / motion requirement of each strategy. All current
    /// strategies cut with the tool axis fixed (2.5D / 3-axis XYZ); a tilted
    /// orientation is provided by the setup (positioned rotary), not by the
    /// strategy.
    pub fn axis_requirement(self) -> AxisRequirement {
        match self {
            OperationKind::FaceMilling
            | OperationKind::PocketMilling
            | OperationKind::ContourMilling
            | OperationKind::SlotMilling
            | OperationKind::Drilling
            | OperationKind::StockClearing
            | OperationKind::AdaptiveClearing
            | OperationKind::ThreeDFinishing
            | OperationKind::Chamfering
            | OperationKind::ThreadMilling
            | OperationKind::Engraving
            | OperationKind::VCarving
            | OperationKind::Reaming
            | OperationKind::CenterDrilling
            | OperationKind::Tapping
            | OperationKind::ThreeDRoughing
            | OperationKind::StepMilling
            | OperationKind::SideFacing
            | OperationKind::PlasmaCutting => AxisRequirement::THREE_AXIS,
            // Abwickeln: the rotary axis turns while cutting.
            OperationKind::Wrapping
            | OperationKind::MantleClearing
            | OperationKind::ProfileTurning
            | OperationKind::RotaryMesh
            | OperationKind::TubeEnd
            | OperationKind::WrappedVCarving
            | OperationKind::WrappedEngraving => AxisRequirement::WRAPPED,
        }
    }
}

/// Pre-planning filter: can the machine run a strategy with this requirement?
pub fn check_strategy_axes(req: AxisRequirement, kin: &MachineKinematics) -> Result<(), String> {
    if req.simultaneous_linear > MachineKinematics::SIMULTANEOUS_LINEAR_AXES {
        return Err(t!(
            "kinematics.needs_linear_axes",
            need = req.simultaneous_linear,
            have = MachineKinematics::SIMULTANEOUS_LINEAR_AXES
        ));
    }
    if req.rotary_simultaneous {
        return Err(t!("kinematics.needs_simultaneous_rotary").into());
    }
    if req.rotary_axes > MachineKinematics::MAX_ROTARY_AXES {
        return Err(t!(
            "kinematics.needs_rotary_axes",
            need = req.rotary_axes,
            have = MachineKinematics::MAX_ROTARY_AXES
        ));
    }
    if req.rotary_axes == 1 && matches!(kin.rotary, RotaryConfig::NotPresent) {
        return Err(t!("kinematics.needs_rotary_axis").into());
    }
    Ok(())
}

/// How a required tool orientation can be reached.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum OrientationReach {
    /// Within [`MACHINE_PARALLEL_MAX_DEG`] of the spindle: plain 3-axis.
    ThreeAxis { tilt_deg: f64 },
    /// One rotary position (then clamped) aligns the orientation with the spindle.
    Positioned {
        axis: RotaryAxisName,
        angle_deg: f64,
        tilt_deg: f64,
    },
    /// Rotary present but kinematics / machine frame / limits unknown.
    /// `what`: language key of the missing piece.
    KinematicsMissing { tilt_deg: f64, what: &'static str },
    /// Pure 3-axis machine.
    NoRotaryAxis { tilt_deg: f64 },
    /// Not reachable with one rotary axis (would need a second one).
    NeedsSecondRotary { tilt_deg: f64, residual_deg: f64 },
    /// Reachable only outside the rotary travel limits. Angle and limits as
    /// the control counts them.
    OutOfLimits {
        axis: RotaryAxisName,
        angle_deg: f64,
        limits_deg: (f64, f64),
    },
}

impl OrientationReach {
    #[cfg(test)]
    pub fn is_executable(&self) -> bool {
        matches!(self, Self::ThreeAxis { .. } | Self::Positioned { .. })
    }

    pub fn reason_de(&self) -> String {
        match *self {
            Self::ThreeAxis { tilt_deg } => {
                t!("kinematics.reach.three_axis", tilt = format!("{tilt_deg:.1}"))
            }
            Self::Positioned {
                axis,
                angle_deg,
                tilt_deg,
            } => t!(
                "kinematics.reach.positioned",
                axis = axis.label(),
                angle = format!("{angle_deg:.3}"),
                tilt = format!("{tilt_deg:.1}")
            ),
            Self::KinematicsMissing { tilt_deg, what } => t!(
                "kinematics.reach.kinematics_missing",
                tilt = format!("{tilt_deg:.1}"),
                what = crate::i18n::tr(what)
            ),
            Self::NoRotaryAxis { tilt_deg } => t!("kinematics.reach.no_rotary", tilt = format!("{tilt_deg:.1}")),
            Self::NeedsSecondRotary {
                tilt_deg,
                residual_deg,
            } => t!(
                "kinematics.reach.needs_second_rotary",
                tilt = format!("{tilt_deg:.1}"),
                residual = format!("{residual_deg:.1}")
            ),
            Self::OutOfLimits {
                axis,
                angle_deg,
                limits_deg,
            } => t!(
                "kinematics.reach.out_of_limits",
                axis = axis.label(),
                angle = format!("{angle_deg:.1}"),
                lo = format!("{:.1}", limits_deg.0),
                hi = format!("{:.1}", limits_deg.1)
            ),
        }
    }
}

fn angle_deg(a: DVec3, b: DVec3) -> f64 {
    a.dot(b).clamp(-1.0, 1.0).acos().to_degrees()
}

/// Reachability of `approach` (required tool orientation, world) on a machine
/// whose spindle points along `spindle` (world). `machine_to_world` maps
/// machine axes to world; `None` = machine frame unknown (e.g. tilted base
/// setup without explicit frame) → rotary reach not provable.
///
/// One rotary axis `u` can align `approach` with `spindle` iff their
/// components along `u` agree (within [`MACHINE_PARALLEL_MAX_DEG`]); the
/// required angle is the signed angle between their projections ⟂ `u`.
pub fn orientation_reach(
    approach: DVec3,
    spindle: DVec3,
    machine_to_world: Option<DQuat>,
    kin: &MachineKinematics,
) -> Option<OrientationReach> {
    let a = approach.normalize_or_zero();
    let s = spindle.normalize_or_zero();
    if a.length_squared() < 1e-12 || s.length_squared() < 1e-12 {
        return None;
    }
    let tilt = angle_deg(a, s);
    if tilt <= MACHINE_PARALLEL_MAX_DEG {
        return Some(OrientationReach::ThreeAxis { tilt_deg: tilt });
    }
    let axis = match kin.rotary {
        RotaryConfig::NotPresent => return Some(OrientationReach::NoRotaryAxis { tilt_deg: tilt }),
        RotaryConfig::Unconfigured => {
            return Some(OrientationReach::KinematicsMissing {
                tilt_deg: tilt,
                what: "kinematics.missing.rotary_unconfigured",
            });
        }
        RotaryConfig::Configured(_) if kin.part_off_axis => {
            return Some(OrientationReach::KinematicsMissing {
                tilt_deg: tilt,
                what: "kinematics.missing.not_mounted",
            });
        }
        RotaryConfig::Configured(ax) => ax,
    };
    let Some(m2w) = machine_to_world else {
        return Some(OrientationReach::KinematicsMissing {
            tilt_deg: tilt,
            what: "kinematics.missing.machine_frame",
        });
    };
    let u = (m2w * axis.axis_machine).normalize_or_zero();
    // Rotating the workpiece about u preserves the component of `a` along u.
    let au = a.dot(u);
    let su = s.dot(u);
    let residual = (au.clamp(-1.0, 1.0).acos() - su.clamp(-1.0, 1.0).acos())
        .abs()
        .to_degrees();
    if residual > MACHINE_PARALLEL_MAX_DEG {
        return Some(OrientationReach::NeedsSecondRotary {
            tilt_deg: tilt,
            residual_deg: residual,
        });
    }
    let ap = a - u * au;
    let sp = s - u * su;
    if ap.length_squared() < 1e-12 || sp.length_squared() < 1e-12 {
        // Both along u: rotation changes nothing (tilt already > tolerance).
        return Some(OrientationReach::NeedsSecondRotary {
            tilt_deg: tilt,
            residual_deg: tilt,
        });
    }
    let ap = ap.normalize();
    let sp = sp.normalize();
    // Workpiece rotation R(u, θ) with R·a = s.
    let ang = ap.cross(sp).dot(u).atan2(ap.dot(sp)).to_degrees();
    // No limits: an endless axis reaches every angle (shortest way, ±180°).
    let Some((lo, hi)) = axis.travel_theta() else {
        return Some(OrientationReach::Positioned {
            axis: axis.name,
            angle_deg: ang,
            tilt_deg: tilt,
        });
    };
    // Accept the equivalent angle within the limits (±360°).
    for cand in [ang, ang - 360.0, ang + 360.0] {
        if cand >= lo - 1e-9 && cand <= hi + 1e-9 {
            return Some(OrientationReach::Positioned {
                axis: axis.name,
                angle_deg: cand,
                tilt_deg: tilt,
            });
        }
    }
    Some(OrientationReach::OutOfLimits {
        axis: axis.name,
        angle_deg: axis.program_angle(ang),
        limits_deg: axis.limits_deg.unwrap_or((lo, hi)),
    })
}

/// Rotary position of a positioned 3+1 setup.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RotaryPosition {
    pub axis: RotaryAxisName,
    pub angle_deg: f64,
}

/// Where a setup's part stands on the machine. Paths, stock, rest material
/// and fixtures (on the rotary axis: chuck, tailstock) are kept as modelled;
/// table, work envelope and plate belong to the machine and do not turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MachinePlacement {
    /// No rotary position (3-axis, or the rotary axis at 0°): as modelled.
    Upright,
    /// Turned by the rotary position: `q` maps model to machine directions
    /// (the setup's approach to the spindle), `u` is the rotary axis (world),
    /// `centre` a point on it (world) when known (Setup → Achsmitte).
    Turned { q: DQuat, u: DVec3, centre: Option<DVec3> },
}

impl MachinePlacement {
    /// Placement of a setup at `pos` with the base work offset `base` (G54).
    pub fn of(
        pos: Option<RotaryPosition>,
        kin: &MachineKinematics,
        base: &crate::cam::wcs::WcsFrame,
    ) -> Self {
        let (Some(pos), RotaryConfig::Configured(axis)) = (pos, kin.rotary) else {
            return Self::Upright;
        };
        if pos.angle_deg.abs() < 1e-9 {
            return Self::Upright;
        }
        let u = (base.orientation * axis.axis_machine).normalize();
        Self::Turned {
            // Workpiece rotation R(u, θ): approach → spindle (orientation_reach).
            q: DQuat::from_axis_angle(u, pos.angle_deg.to_radians()),
            u,
            centre: axis.center_wcs.map(|c| base.wcs_to_world(c)),
        }
    }

    /// Model point → machine point; `None` when turned about an unknown centre.
    pub fn to_machine(&self, p: DVec3) -> Option<DVec3> {
        match *self {
            Self::Upright => Some(p),
            Self::Turned { q, centre: Some(c), .. } => Some(c + q * (p - c)),
            Self::Turned { centre: None, .. } => None,
        }
    }

    pub fn is_turned(&self) -> bool {
        matches!(self, Self::Turned { .. })
    }
}

/// Workpiece-side frame orientation (local→world) of a positioned setup: the
/// base frame rotated back by the rotary angle, so its local Z is the required
/// approach. `u_world` = rotary axis in world.
pub fn positioned_setup_orientation(base: DQuat, u_world: DVec3, angle_deg: f64) -> DQuat {
    DQuat::from_axis_angle(u_world.normalize(), -angle_deg.to_radians()) * base
}

/// Machine axes in world for a base setup frame: only when the base spindle is
/// world ±Z within tolerance — then machine X/Y/Z = world X/Y/Z (3-axis table
/// convention of this project). Otherwise unknown.
pub fn machine_frame_for_spindle(spindle_world: DVec3) -> Option<DQuat> {
    let s = spindle_world.normalize_or_zero();
    if angle_deg(s, DVec3::Z) <= 0.01 {
        Some(DQuat::IDENTITY)
    } else {
        None
    }
}

/// One machine-capability finding for a feature (shown in the UI).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MachineFinding {
    pub feature_id: crate::scene::object_id::FeatureId,
    pub feature_name: String,
    pub operation: Option<OperationKind>,
    /// Concrete reason (German).
    pub reason: String,
    /// Executable alternatives found or required data (German).
    pub alternatives: Vec<String>,
    /// `true` = no executable solution was found for this feature.
    pub blocked: bool,
    /// `true` = raised by path generation (not by planning): dropped when the
    /// paths are generated again.
    #[serde(default)]
    pub from_path: bool,
}

impl MachineFinding {
    /// First alternative of entry / engagement guard findings (language key).
    pub const ALT_ENTRY_KEY: &'static str = "kinematics.alt_entry";
    /// First alternative of "bore under an unreleased counterbore" findings
    /// (language key).
    pub const ALT_COUNTERBORE_KEY: &'static str = "kinematics.alt_counterbore";

    /// Raised by path generation. Projects saved before `from_path` existed
    /// are recognised by the fixed first alternative.
    pub fn is_from_path(&self) -> bool {
        self.from_path
            || self
                .alternatives
                .first()
                .is_some_and(|a| {
                    crate::i18n::starts_with_key(a, Self::ALT_ENTRY_KEY)
                        || crate::i18n::starts_with_key(a, Self::ALT_COUNTERBORE_KEY)
                })
    }
}

#[cfg(test)]
mod placement_tests {
    use super::*;
    use crate::cam::wcs::WcsFrame;

    fn kin(center: Option<DVec3>) -> MachineKinematics {
        MachineKinematics {
            rotary: RotaryConfig::Configured(RotaryAxis {
                name: RotaryAxisName::A,
                axis_machine: DVec3::X,
                limits_deg: Some((-180.0, 180.0)),
                center_wcs: center,
                reversed: false,
                chuck: None,
            }),
            ..Default::default()
        }
    }

    /// No position, 0° or no rotary axis: upright; turned: the approach the
    /// planner found reaches the spindle, about the known centre.
    #[test]
    fn placement_turns_the_approach_onto_the_spindle() {
        let base = WcsFrame::default();
        let a90 = RotaryPosition { axis: RotaryAxisName::A, angle_deg: 90.0 };
        assert_eq!(MachinePlacement::of(None, &kin(None), &base), MachinePlacement::Upright);
        assert_eq!(
            MachinePlacement::of(Some(RotaryPosition { angle_deg: 0.0, ..a90 }), &kin(None), &base),
            MachinePlacement::Upright
        );
        assert_eq!(MachinePlacement::of(Some(a90), &MachineKinematics::default(), &base), MachinePlacement::Upright);
        for approach in [DVec3::Y, DVec3::NEG_Y, DVec3::NEG_Z, DVec3::new(0.0, 1.0, 1.0).normalize()] {
            let Some(OrientationReach::Positioned { axis, angle_deg, .. }) =
                orientation_reach(approach, DVec3::Z, Some(DQuat::IDENTITY), &kin(None))
            else {
                panic!("{approach:?} not reachable");
            };
            let pl = MachinePlacement::of(Some(RotaryPosition { axis, angle_deg }), &kin(None), &base);
            let MachinePlacement::Turned { q, centre: None, .. } = pl else { panic!("{pl:?}") };
            assert!((q * approach - DVec3::Z).length() < 1e-9, "{approach:?}: {:?}", q * approach);
            assert_eq!(pl.to_machine(DVec3::ONE), None);
        }
        let c = DVec3::new(0.0, 10.0, 5.0);
        let pl = MachinePlacement::of(Some(a90), &kin(Some(c)), &base);
        assert!((pl.to_machine(c).unwrap() - c).length() < 1e-12);
        // A point 1 mm along +Y of the centre ends 1 mm above it.
        assert!((pl.to_machine(c + DVec3::Y).unwrap() - (c + DVec3::Z)).length() < 1e-9);
    }
}

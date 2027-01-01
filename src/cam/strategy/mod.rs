//! Geometric strategy selection gates (Phase 14 / Prompt 11).
//!
//! Shared by automatic planning, manual Op+, and feasibility validation.
//! Priority: geometric correctness over inventing substitute strategies.

use crate::cam::feasibility::{FeasibilityReport, FeasibilityStatus};
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::geometry_quality::apply_geometry_quality;
use crate::cam::operations::OperationKind;
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Central angular / alignment tolerances (cosine of angle between normals/axes).
#[derive(Debug, Clone, Copy)]
pub struct StrategyTolerances {
    /// Min `|n · tool_axis|` for 2.5D facing / pocket floor vs setup axis (~cos 23°).
    pub axis_align_min: f64,
    /// Soft band: aligned enough for Limited rather than hard reject (contour/slot).
    pub axis_align_soft: f64,
}

impl Default for StrategyTolerances {
    fn default() -> Self {
        Self {
            axis_align_min: 0.92,
            axis_align_soft: 0.75,
        }
    }
}

impl StrategyTolerances {
    pub fn global() -> Self {
        Self::default()
    }
}

/// Strategy suitability (maps onto feasibility vocabulary).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StrategyVerdict {
    /// Geometrically suitable for this op kind.
    Suitable,
    /// Possible with caveats.
    Limited,
    /// Must not be used for this geometry / setup.
    Unsuitable,
    /// Not enough geometric data to decide.
    InsufficientlyChecked,
}

impl StrategyVerdict {
    pub fn to_feasibility(self) -> FeasibilityStatus {
        match self {
            Self::Suitable => FeasibilityStatus::Feasible,
            Self::Limited => FeasibilityStatus::Limited,
            Self::Unsuitable => FeasibilityStatus::Infeasible,
            Self::InsufficientlyChecked => FeasibilityStatus::Unknown,
        }
    }

    fn merge(self, other: Self) -> Self {
        use StrategyVerdict::*;
        match (self, other) {
            (Unsuitable, _) | (_, Unsuitable) => Unsuitable,
            (InsufficientlyChecked, x) | (x, InsufficientlyChecked) => {
                if matches!(x, Unsuitable) {
                    Unsuitable
                } else if matches!(x, InsufficientlyChecked) {
                    InsufficientlyChecked
                } else {
                    InsufficientlyChecked
                }
            }
            (Limited, _) | (_, Limited) => Limited,
            (Suitable, Suitable) => Suitable,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StrategyDecision {
    pub verdict: StrategyVerdict,
    pub messages: Vec<String>,
    /// The messages pushed as `Limited` / `Unsuitable` — why the verdict is
    /// not „suitable“.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub limits: Vec<String>,
    /// Angle [deg] between feature orientation and tool axis (0 = parallel).
    pub tilt_to_axis_deg: Option<f64>,
    /// True when an indexed 3+2 setup along the face normal could enable facing.
    pub indexed_setup_suggested: bool,
    /// Central 3+1 kinematics verdict for the required orientation (machine check only).
    #[serde(skip)]
    pub rotary_reach: Option<crate::cam::machine_kinematics::OrientationReach>,
}

impl StrategyDecision {
    pub fn suitable() -> Self {
        Self {
            verdict: StrategyVerdict::Suitable,
            messages: Vec::new(),
            limits: Vec::new(),
            tilt_to_axis_deg: None,
            indexed_setup_suggested: false,
            rotary_reach: None,
        }
    }

    pub fn push(&mut self, v: StrategyVerdict, msg: impl AsRef<str>) {
        self.verdict = self.verdict.merge(v);
        self.messages.push(msg.as_ref().to_string());
        if matches!(v, StrategyVerdict::Limited | StrategyVerdict::Unsuitable) {
            self.limits.push(msg.as_ref().to_string());
        }
    }

    pub fn allows_auto_create(&self) -> bool {
        !matches!(
            self.verdict,
            StrategyVerdict::Unsuitable | StrategyVerdict::InsufficientlyChecked
        )
    }

    pub fn to_feasibility_report(&self) -> FeasibilityReport {
        let mut r = FeasibilityReport {
            status: self.verdict.to_feasibility(),
            messages: self.messages.clone(),
            limits: self.limits.clone(),
        };
        if r.messages.is_empty() && matches!(self.verdict, StrategyVerdict::Suitable) {
            r = FeasibilityReport::ok();
        }
        r
    }
}

/// Angle in degrees between two directions (0 = parallel, 90 = perpendicular).
pub fn axis_tilt_deg(a: DVec3, b: DVec3) -> Option<f64> {
    let a = a.normalize_or_zero();
    let b = b.normalize_or_zero();
    if a.length_squared() < 1e-12 || b.length_squared() < 1e-12 {
        return None;
    }
    let c = a.dot(b).abs().clamp(0.0, 1.0);
    Some(c.acos().to_degrees())
}

/// Cosine of alignment (signed): positive = same sense as tool axis.
pub fn axis_align_cos(feature_dir: DVec3, tool_axis: DVec3) -> Option<f64> {
    let n = feature_dir.normalize_or_zero();
    let a = tool_axis.normalize_or_zero();
    if n.length_squared() < 1e-12 || a.length_squared() < 1e-12 {
        return None;
    }
    Some(n.dot(a))
}

/// Seitenplanen: the face normal stands within 1° of square to the tool axis
/// (else the flank leaves a step on the face).
pub const SIDE_FACE_MAX_COS: f64 = 0.0175;

/// 3D strategies: a surface that faces up is milled from above up to about
/// 60° of slope (the soft limit of the other strategies, 41°, left out the
/// 45° ones: they were planned with a tilted spindle no 3-axis machine has).
const STEEP_FACE_MIN_COS: f64 = 0.49;

/// 3D strategies: the marked surface faces away from the spindle. A face
/// square to it (end face, side wall) gets the hint to Seitenplanen.
fn away_from_spindle(rough: bool, tilt: Option<f64>, align: f64) -> String {
    let deg = format!("{:.0}", tilt.unwrap_or(90.0));
    let mut m = if rough {
        t!("strategy.rough3d.axis", tilt = deg)
    } else {
        t!("strategy.threed.axis", tilt = deg)
    };
    if align.abs() <= SIDE_FACE_MAX_COS {
        m.push_str(t!("strategy.side_face.hint"));
    }
    m
}

/// Evaluate whether `kind` is geometrically valid for `feature` under `tool_axis`.
pub fn evaluate_strategy(
    feature: &CamFeature,
    kind: OperationKind,
    tool_axis: DVec3,
) -> StrategyDecision {
    evaluate_strategy_with(feature, kind, tool_axis, StrategyTolerances::global())
}

/// [`evaluate_strategy`] of a planned operation. A plasma cut on a tube is
/// bound to any feature of the body (its end face, when it has no openings);
/// where that one looks says nothing about the cut: its contour was read
/// from the B-Rep and the rotary axis turns it up to the torch.
pub fn evaluate_operation(feature: &CamFeature, op: &crate::cam::operations::CamOperation, tool_axis: DVec3) -> StrategyDecision {
    if op.kind == OperationKind::PlasmaCutting && op.plasma_contour.is_some_and(|c| c.tube) {
        let mut d = StrategyDecision::suitable();
        d.push(StrategyVerdict::Suitable, t!("strategy.plasma.tube_ok"));
        return d;
    }
    // The laser round a tube or a bar: the rotary axis turns the drawing up.
    if let Some(w) = feature.wrap.as_ref().filter(|_| op.laser_engrave) {
        let mut d = StrategyDecision::suitable();
        if w.axis_dir.dot(tool_axis.normalize_or_zero()).abs() > SIDE_FACE_MAX_COS {
            d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.axis"));
        } else {
            d.push(StrategyVerdict::Suitable, t!("strategy.plasma.engrave_round"));
        }
        return d;
    }
    evaluate_strategy(feature, op.kind, tool_axis)
}

pub fn evaluate_strategy_with(
    feature: &CamFeature,
    kind: OperationKind,
    tool_axis: DVec3,
    tol: StrategyTolerances,
) -> StrategyDecision {
    let mut d = StrategyDecision::suitable();
    let tilt = axis_tilt_deg(feature.orientation, tool_axis);
    d.tilt_to_axis_deg = tilt;

    let Some(align) = axis_align_cos(feature.orientation, tool_axis) else {
        d.push(
            StrategyVerdict::InsufficientlyChecked,
            t!("strategy.no_axis"),
        );
        return d;
    };

    match kind {
        OperationKind::FaceMilling
        | OperationKind::StockClearing
        | OperationKind::AdaptiveClearing => {
            eval_facing(feature, kind, align, tol, &mut d);
            if matches!(kind, OperationKind::AdaptiveClearing)
                && !matches!(d.verdict, StrategyVerdict::Unsuitable)
                && feature.boundary_polyline.len() < 3
            {
                // Phase 9: Adaptive must use a real contour — no AABB rectangle substitute.
                d.push(
                    StrategyVerdict::Unsuitable,
                    t!("strategy.adaptive_no_wire"),
                );
            }
        }
        OperationKind::PocketMilling => {
            eval_pocket(feature, align, tol, &mut d);
        }
        OperationKind::ThreadMilling => {
            if !matches!(feature.kind, FeatureKind::Hole | FeatureKind::Boss) {
                d.push(
                    StrategyVerdict::Unsuitable,
                    t!("strategy.thread.wrong_feature", kind = feature.kind.label()),
                );
            } else if align.abs() < tol.axis_align_min {
                d.push(StrategyVerdict::Unsuitable, t!("strategy.thread.axis").to_string());
                d.indexed_setup_suggested = true;
            } else {
                d.messages.push(t!("strategy.thread.ok").into());
            }
        }
        OperationKind::Chamfering => {
            if feature.kind != FeatureKind::Chamfer {
                d.push(
                    StrategyVerdict::Unsuitable,
                    t!("strategy.chamfer.wrong_feature", kind = feature.kind.label()),
                );
            } else if align.abs() < tol.axis_align_min {
                d.push(
                    StrategyVerdict::Unsuitable,
                    t!(
                        "strategy.chamfer.tilt",
                        tilt = format!("{:.1}", d.tilt_to_axis_deg.unwrap_or(0.0))
                    ),
                );
                d.indexed_setup_suggested = true;
            } else {
                d.messages.push(t!("strategy.chamfer.ok").into());
            }
        }
        OperationKind::ContourMilling => {
            eval_contour(feature, align, tol, &mut d);
        }
        OperationKind::SlotMilling => {
            eval_slot(feature, align, tol, &mut d);
        }
        OperationKind::Engraving | OperationKind::VCarving => {
            if feature.kind != FeatureKind::Engraving {
                d.push(
                    StrategyVerdict::Unsuitable,
                    t!("strategy.engrave.wrong_feature", kind = feature.kind.label()),
                );
            } else if align.abs() < tol.axis_align_min {
                d.push(StrategyVerdict::Unsuitable, t!("strategy.engrave.axis").to_string());
                d.indexed_setup_suggested = true;
            } else if kind == OperationKind::VCarving && feature.follow_lines {
                d.push(StrategyVerdict::Unsuitable, t!("strategy.engrave.lines_no_vcarve").to_string());
            } else if feature.follow_lines {
                d.messages.push(t!("strategy.engrave.lines_ok").into());
            } else if kind == OperationKind::VCarving {
                d.messages.push(t!("strategy.engrave.vcarve_ok").into());
            } else {
                d.messages.push(t!("strategy.engrave.ok").into());
            }
        }
        // Reiben: a bore along the spindle, as drilling.
        OperationKind::Drilling | OperationKind::CenterDrilling | OperationKind::Reaming | OperationKind::Tapping => {
            eval_drill(feature, align, tol, &mut d);
        }
        // 3D-Schruppen / Stufenfräsen: levels along the spindle axis, as the
        // finishing.
        OperationKind::ThreeDRoughing | OperationKind::StepMilling => {
            if align.abs() < tol.axis_align_soft && align < STEEP_FACE_MIN_COS {
                d.push(StrategyVerdict::Unsuitable, away_from_spindle(true, tilt, align));
                d.indexed_setup_suggested = true;
            } else if feature.bounds.is_none() {
                d.push(StrategyVerdict::InsufficientlyChecked, t!("strategy.rough3d.no_bounds"));
            } else {
                let ok = if crate::cam::feature_recognition::freeform::is_relief(feature) { t!("strategy.rough3d.relief_ok") } else { t!("strategy.rough3d.ok") };
                d.push(StrategyVerdict::Suitable, ok);
            }
        }
        // Seitenplanen: a plane parallel to the tool axis, cut with the flank.
        OperationKind::SideFacing => {
            if feature.kind != FeatureKind::PlanarFace {
                d.push(StrategyVerdict::Unsuitable, t!("strategy.side_face.not_planar", kind = feature.kind.label()));
            } else if align.abs() > SIDE_FACE_MAX_COS {
                d.push(
                    StrategyVerdict::Unsuitable,
                    t!("strategy.side_face.not_parallel", tilt = format!("{:.1}", tilt.unwrap_or(0.0))),
                );
            } else {
                d.push(StrategyVerdict::Suitable, t!("strategy.side_face.ok"));
            }
        }
        // Abwickeln: a wrapped feature whose shaft lies square to the spindle
        // (the rotary axis turns it under the tool).
        OperationKind::Wrapping => match feature.wrap.as_ref() {
            Some(w) if feature.kind == FeatureKind::Wrapped => {
                if feature.follow_lines {
                    d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.lines_only"));
                } else if w.flanks {
                    // Cleared to its floor, the flanks would be cut away.
                    d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.flanks"));
                } else if w.axis_dir.dot(tool_axis.normalize_or_zero()).abs() > SIDE_FACE_MAX_COS {
                    d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.axis"));
                } else {
                    d.push(StrategyVerdict::Suitable, t!("strategy.wrap.ok"));
                }
            }
            _ => d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.wrong_feature", kind = feature.kind.label())),
        },
        // V-Carving abgewickelt: a wrapped feature (V flanks or radial
        // walls) about a shaft square to the spindle, cut with a pointed tool.
        OperationKind::WrappedVCarving => match feature.wrap.as_ref() {
            Some(w) if feature.kind == FeatureKind::Wrapped => {
                if feature.follow_lines {
                    d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.lines_only"));
                } else if w.axis_dir.dot(tool_axis.normalize_or_zero()).abs() > SIDE_FACE_MAX_COS {
                    d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.axis"));
                } else if w.flanks {
                    d.push(StrategyVerdict::Suitable, t!("strategy.wrap_vcarve.ok"));
                } else {
                    d.push(StrategyVerdict::Suitable, t!("strategy.wrap_vcarve.walls"));
                }
            }
            _ => d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.wrong_feature", kind = feature.kind.label())),
        },
        // Gravieren abgewickelt: once along the centre lines, at one depth.
        OperationKind::WrappedEngraving => match feature.wrap.as_ref() {
            Some(w) if feature.kind == FeatureKind::Wrapped => {
                if w.axis_dir.dot(tool_axis.normalize_or_zero()).abs() > SIDE_FACE_MAX_COS {
                    d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.axis"));
                } else {
                    d.push(StrategyVerdict::Suitable, t!("strategy.wrap_engrave.ok"));
                }
            }
            _ => d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.wrong_feature", kind = feature.kind.label())),
        },
        // Mantel abtragen: as Abwickeln, on a mantle.
        OperationKind::MantleClearing => match feature.wrap.as_ref() {
            Some(w) if feature.kind == FeatureKind::Mantle => {
                if w.axis_dir.dot(tool_axis.normalize_or_zero()).abs() > SIDE_FACE_MAX_COS {
                    d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.axis"));
                } else {
                    d.push(StrategyVerdict::Suitable, t!("strategy.mantle.ok"));
                }
            }
            _ => d.push(StrategyVerdict::Unsuitable, t!("strategy.mantle.wrong_feature", kind = feature.kind.label())),
        },
        // Rohrende fräsen: the free end of a tube on the rotary axis.
        OperationKind::TubeEnd => match feature.wrap.as_ref() {
            Some(w) if feature.kind == FeatureKind::TubeEnd => {
                if w.axis_dir.dot(tool_axis.normalize_or_zero()).abs() > SIDE_FACE_MAX_COS {
                    d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.axis"));
                } else {
                    d.push(StrategyVerdict::Suitable, t!("strategy.tube_end.ok"));
                }
            }
            _ => d.push(StrategyVerdict::Unsuitable, t!("strategy.tube_end.wrong_feature", kind = feature.kind.label())),
        },
        // Plasma: the plate seen from above.
        OperationKind::PlasmaCutting => {
            if align.abs() < tol.axis_align_soft {
                d.push(StrategyVerdict::Unsuitable, away_from_spindle(false, tilt, align));
            } else {
                d.push(StrategyVerdict::Suitable, t!("strategy.plasma.ok"));
            }
        }
        // Profil drehfräsen: a turned profile on the rotary axis.
        OperationKind::ProfileTurning => match feature.wrap.as_ref() {
            Some(w) if feature.kind == FeatureKind::Turned && w.profile.is_some() => {
                if w.axis_dir.dot(tool_axis.normalize_or_zero()).abs() > SIDE_FACE_MAX_COS {
                    d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.axis"));
                } else {
                    d.push(StrategyVerdict::Suitable, t!("strategy.turning.ok"));
                }
            }
            _ => d.push(StrategyVerdict::Unsuitable, t!("strategy.turning.wrong_feature", kind = feature.kind.label())),
        },
        // Rundum 3D: a part all round on the rotary axis.
        OperationKind::RotaryMesh => match feature.wrap.as_ref() {
            Some(w) if feature.kind == FeatureKind::RoundMesh => {
                if w.axis_dir.dot(tool_axis.normalize_or_zero()).abs() > SIDE_FACE_MAX_COS {
                    d.push(StrategyVerdict::Unsuitable, t!("strategy.wrap.axis"));
                } else {
                    d.push(StrategyVerdict::Suitable, t!("strategy.round_mesh.ok"));
                }
            }
            _ => d.push(StrategyVerdict::Unsuitable, t!("strategy.round_mesh.wrong_feature", kind = feature.kind.label())),
        },
        OperationKind::ThreeDFinishing => {
            // 3-axis finishing: require spindle-aligned setup; steep walls OK.
            if align.abs() < tol.axis_align_soft && align < STEEP_FACE_MIN_COS {
                d.push(StrategyVerdict::Unsuitable, away_from_spindle(false, tilt, align));
                d.indexed_setup_suggested = true;
            } else if feature.face_ids.is_empty() && feature.boundary_polyline.len() < 3 {
                d.push(
                    StrategyVerdict::InsufficientlyChecked,
                    t!("strategy.threed.no_faces"),
                );
            } else {
                let ok = if crate::cam::feature_recognition::freeform::is_relief(feature) { t!("strategy.threed.relief_ok") } else if crate::cam::feature_recognition::freeform::is_faceted(feature) { t!("strategy.threed.faceted_ok") } else { t!("strategy.threed.ok") };
                d.push(StrategyVerdict::Suitable, ok);
            }
        }
    }

    // Phase 7.1: operation-specific geometry reliability (geometry_uncertain etc.).
    if !matches!(d.verdict, StrategyVerdict::Unsuitable) {
        apply_geometry_quality(feature, kind, &mut d);
    }

    d
}

fn eval_facing(
    feature: &CamFeature,
    kind: OperationKind,
    align: f64,
    tol: StrategyTolerances,
    d: &mut StrategyDecision,
) {
    if feature.kind != FeatureKind::PlanarFace {
        d.push(
            StrategyVerdict::Unsuitable,
            t!(
                "strategy.face.wrong_feature",
                op = kind.label(),
                kind = feature.kind.label()
            ),
        );
        return;
    }

    let tilt = d.tilt_to_axis_deg.unwrap_or(0.0);

    // Phase 6: geometric facing requires the **job approach** (reference axis) to
    // match the feature normal — not the global setup spindle. Machine capability
    // vs setup axis is evaluated separately via [`evaluate_machine_capability`].
    if align.abs() < tol.axis_align_min {
        d.push(
            StrategyVerdict::Unsuitable,
            t!(
                "strategy.face.tilt",
                op = kind.label(),
                tilt = format!("{tilt:.1}"),
                cos = format!("{:.2}", tol.axis_align_min)
            ),
        );
        return;
    }

    // Free side: approach must point along the outward normal (not into the solid).
    if align < tol.axis_align_min {
        d.push(
            StrategyVerdict::Unsuitable,
            t!("strategy.face.free_side", op = kind.label()),
        );
        return;
    }

    d.messages.push(t!("strategy.face.ok", op = kind.label(), tilt = format!("{tilt:.1}")));
}

/// 3-axis machine capability: can the spindle (`setup_axis`) execute `approach`?
///
/// Geometrically planned tilted facing stays Allowed as [`StrategyVerdict::Limited`]
/// (simulation / CutFrame OK). It is **not** unmarked 3+2 executability.
pub fn evaluate_machine_capability(approach: DVec3, setup_axis: DVec3) -> StrategyDecision {
    evaluate_machine_capability_with(approach, setup_axis, StrategyTolerances::global())
}

pub fn evaluate_machine_capability_with(
    approach: DVec3,
    setup_axis: DVec3,
    tol: StrategyTolerances,
) -> StrategyDecision {
    let kin = crate::cam::machine_kinematics::MachineKinematics::default();
    let frame = crate::cam::machine_kinematics::machine_frame_for_spindle(setup_axis);
    evaluate_machine_capability_kin(approach, setup_axis, frame, &kin, tol)
}

/// Machine capability against the central 3+1 kinematics model.
///
/// Verdicts in the current setup are unchanged by the model: approach ≈ spindle
/// → Suitable; tilted → Limited (not 3-axis in this setup); opposite →
/// Unsuitable. The model adds the concrete positioned-3+1 verdict
/// ([`StrategyDecision::rotary_reach`]) used by the planner to search an
/// executable alternative setup. With unknown kinematics nothing becomes
/// feasible.
pub fn evaluate_machine_capability_kin(
    approach: DVec3,
    setup_axis: DVec3,
    machine_frame: Option<glam::DQuat>,
    kin: &crate::cam::machine_kinematics::MachineKinematics,
    tol: StrategyTolerances,
) -> StrategyDecision {
    use crate::cam::machine_kinematics::{MACHINE_PARALLEL_MAX_DEG, orientation_reach};
    let mut d = StrategyDecision::suitable();
    let Some(align) = axis_align_cos(approach, setup_axis) else {
        d.push(
            StrategyVerdict::InsufficientlyChecked,
            t!("strategy.machine.no_axis"),
        );
        return d;
    };
    let tilt = axis_tilt_deg(approach, setup_axis);
    d.tilt_to_axis_deg = tilt;
    let tilt_v = tilt.unwrap_or(0.0);
    let reach = orientation_reach(approach, setup_axis, machine_frame, kin);
    d.rotary_reach = reach;
    let reach_note = reach
        .filter(|r| {
            !matches!(
                r,
                crate::cam::machine_kinematics::OrientationReach::ThreeAxis { .. }
            )
        })
        .map(|r| t!("strategy.machine.kinematics", reason = r.reason_de()));

    if align < -tol.axis_align_min {
        d.push(
            StrategyVerdict::Unsuitable,
            t!("strategy.machine.opposite"),
        );
        if let Some(n) = reach_note {
            d.messages.push(n);
        }
        return d;
    }

    // 3-axis export only when the approach is nearly the setup spindle.
    // 15° already needs an indexed setup; it must not pass as unmarked 3-axis.
    // Geometric 2.5D checks keep `axis_align_min` (~23°) and are unchanged.
    if tilt_v > MACHINE_PARALLEL_MAX_DEG || align < tol.axis_align_min {
        d.push(
            StrategyVerdict::Limited,
            t!("strategy.machine.tilted", tilt = format!("{tilt_v:.1}")),
        );
        if let Some(n) = reach_note {
            d.messages.push(n);
        }
        d.indexed_setup_suggested = true;
        return d;
    }

    d.messages.push(t!("strategy.machine.ok", tilt = format!("{tilt_v:.1}")));
    d
}

fn eval_pocket(
    feature: &CamFeature,
    align: f64,
    tol: StrategyTolerances,
    d: &mut StrategyDecision,
) {
    if feature.kind != FeatureKind::Pocket {
        d.push(
            StrategyVerdict::Unsuitable,
            t!("strategy.pocket.wrong_feature", kind = feature.kind.label()),
        );
        return;
    }

    let abs_a = align.abs();
    let tilt = d.tilt_to_axis_deg.unwrap_or(0.0);

    if abs_a < tol.axis_align_min {
        d.push(
            StrategyVerdict::Unsuitable,
            t!("strategy.pocket.tilt", tilt = format!("{tilt:.1}")),
        );
        d.indexed_setup_suggested = true;
        d.messages.push(
            t!("strategy.pocket.tilted_floor").into(),
        );
        return;
    }

    if feature.face_ids.len() > 1 {
        d.messages.push(t!("strategy.pocket.faces", n = feature.face_ids.len()));
    }
    if !feature.island_face_ids.is_empty() {
        d.messages.push(t!("strategy.pocket.islands", n = feature.island_face_ids.len()));
        d.push(
            StrategyVerdict::Limited,
            t!("strategy.pocket.with_islands"),
        );
    }

    d.messages
        .push(t!("strategy.pocket.ok", tilt = format!("{tilt:.1}")));
}

fn eval_contour(
    feature: &CamFeature,
    align: f64,
    tol: StrategyTolerances,
    d: &mut StrategyDecision,
) {
    if !matches!(
        feature.kind,
        FeatureKind::Contour | FeatureKind::Boss | FeatureKind::Other
    ) && !feature.is_tube_window()
    {
        d.push(
            StrategyVerdict::Limited,
            t!("strategy.contour.unusual", kind = feature.kind.label()),
        );
    }
    let abs_a = align.abs();
    // Geometric Contour: approach must match the feature/carrier normal.
    // Machine capability vs setup spindle is evaluated separately.
    if abs_a < tol.axis_align_min {
        d.push(
            StrategyVerdict::Unsuitable,
            t!("strategy.contour.tilt", tilt = format!("{:.1}", d.tilt_to_axis_deg.unwrap_or(0.0))),
        );
        d.indexed_setup_suggested = true;
        return;
    }
    d.messages.push(t!("strategy.contour.ok", tilt = format!("{:.1}", d.tilt_to_axis_deg.unwrap_or(0.0))));
}

fn eval_slot(feature: &CamFeature, align: f64, tol: StrategyTolerances, d: &mut StrategyDecision) {
    if feature.kind != FeatureKind::Slot {
        d.push(
            StrategyVerdict::Unsuitable,
            t!("strategy.slot.wrong_feature", kind = feature.kind.label()),
        );
        return;
    }
    // Slots store length dir in orientation in some paths; planner overrides approach to Z.
    // Soft check only.
    let abs_a = align.abs();
    if abs_a < tol.axis_align_soft && abs_a > 0.15 {
        // Length nearly horizontal vs Z approach is OK for slots.
        d.messages
            .push(t!("strategy.slot.length_dir").into());
    }
    let _ = tol;
}

fn eval_drill(feature: &CamFeature, align: f64, tol: StrategyTolerances, d: &mut StrategyDecision) {
    if feature.kind != FeatureKind::Hole {
        d.push(
            StrategyVerdict::Unsuitable,
            t!("strategy.drill.wrong_feature", kind = feature.kind.label()),
        );
        return;
    }
    let abs_a = align.abs();
    let tilt = d.tilt_to_axis_deg.unwrap_or(0.0);
    if abs_a < tol.axis_align_min {
        d.push(
            StrategyVerdict::Unsuitable,
            t!("strategy.drill.tilt", tilt = format!("{tilt:.1}")),
        );
        d.indexed_setup_suggested = true;
        return;
    }
    d.messages
        .push(t!("strategy.drill.ok", tilt = format!("{tilt:.1}")));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::feature::CamFeature;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId};
    use glam::dvec3;

    fn planar(normal: DVec3) -> CamFeature {
        CamFeature::planar_face(
            FeatureId(1),
            "Plan",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, 10.0),
            normal,
            100.0,
            None,
            0.95,
        )
    }

    /// Accepted 2026-12-09: an end face square to the spindle is side
    /// facing's; a tilted face is not (facing is), and the 3D strategies
    /// name the face's angle instead of a setup axis that is "not released".
    #[test]
    fn end_face_square_to_the_spindle_is_side_facing() {
        let end = planar(DVec3::X);
        let d = evaluate_strategy(&end, OperationKind::SideFacing, DVec3::Z);
        assert!(matches!(d.verdict, StrategyVerdict::Suitable), "{:?}", d.messages);
        let tilted = planar(dvec3((80f64).to_radians().sin(), 0.0, (80f64).to_radians().cos()));
        let d = evaluate_strategy(&tilted, OperationKind::SideFacing, DVec3::Z);
        assert!(matches!(d.verdict, StrategyVerdict::Unsuitable), "{:?}", d.messages);
        for kind in [OperationKind::ThreeDRoughing, OperationKind::ThreeDFinishing] {
            let d = evaluate_strategy(&end, kind, DVec3::Z);
            assert!(matches!(d.verdict, StrategyVerdict::Unsuitable));
            let m = d.messages.join(" ");
            assert!(m.contains("90"), "{kind:?}: {m}");
            assert!(crate::i18n::contains_key(&m, "strategy.side_face.hint"), "{kind:?}: {m}");
            assert!(!m.contains("3+2"), "{kind:?}: {m}");
        }
        let d = evaluate_strategy(&tilted, OperationKind::ThreeDFinishing, DVec3::Z);
        assert!(!crate::i18n::contains_key(&d.messages.join(" "), "strategy.side_face.hint"));
    }

    #[test]
    fn horizontal_face_allows_facing() {
        let f = planar(DVec3::Z);
        let d = evaluate_strategy(&f, OperationKind::FaceMilling, DVec3::Z);
        assert!(d.allows_auto_create(), "{:?}", d.messages);
        assert!(matches!(d.verdict, StrategyVerdict::Suitable));
    }

    #[test]
    fn tilted_10deg_allows_facing() {
        // ~10° from Z: cos10° ≈ 0.985 — still above 0.92
        let n = dvec3(0.0, (10f64).to_radians().sin(), (10f64).to_radians().cos());
        let f = planar(n);
        let d = evaluate_strategy(&f, OperationKind::FaceMilling, DVec3::Z);
        assert!(
            d.allows_auto_create(),
            "10° should still face: {:?}",
            d.messages
        );
    }

    #[test]
    fn tilted_30deg_rejects_facing_with_world_z_approach() {
        // Wrong approach (setup Z) on a tilted face → geometrically unsuitable job.
        let n = dvec3(0.0, (30f64).to_radians().sin(), (30f64).to_radians().cos());
        let f = planar(n);
        let d = evaluate_strategy(&f, OperationKind::FaceMilling, DVec3::Z);
        assert!(!d.allows_auto_create(), "{:?}", d.messages);
        assert!(matches!(d.verdict, StrategyVerdict::Unsuitable));
    }

    #[test]
    fn tilted_30deg_allows_facing_along_feature_normal() {
        let n = dvec3(0.0, (30f64).to_radians().sin(), (30f64).to_radians().cos());
        let f = planar(n);
        let d = evaluate_strategy(&f, OperationKind::FaceMilling, n);
        assert!(d.allows_auto_create(), "{:?}", d.messages);
        assert!(matches!(d.verdict, StrategyVerdict::Suitable));
        let m = evaluate_machine_capability(n, DVec3::Z);
        assert!(
            matches!(m.verdict, StrategyVerdict::Limited),
            "{:?}",
            m.messages
        );
        assert!(m.indexed_setup_suggested);
    }

    #[test]
    fn vertical_face_rejects_facing_with_z_approach() {
        let f = planar(DVec3::X);
        let d = evaluate_strategy(&f, OperationKind::FaceMilling, DVec3::Z);
        assert!(!d.allows_auto_create());
    }

    #[test]
    fn underside_rejects_facing_with_plus_z_approach() {
        let f = planar(-DVec3::Z);
        let d = evaluate_strategy(&f, OperationKind::FaceMilling, DVec3::Z);
        assert!(!d.allows_auto_create());
    }

    #[test]
    fn machine_capability_aligned_is_suitable() {
        let m = evaluate_machine_capability(DVec3::Z, DVec3::Z);
        assert!(matches!(m.verdict, StrategyVerdict::Suitable));
    }

    #[test]
    fn slanted_pocket_rejects_pocket_milling() {
        let mut f = CamFeature::pocket(
            FeatureId(2),
            "Schräg",
            BodyId(1),
            FaceId(2),
            dvec3(0.0, 0.0, 5.0),
            dvec3(0.0, 0.5, 0.866), // ~30°
            40.0,
            30.0,
            8.0,
            None,
            0.9,
        );
        f.face_ids.push(FaceId(3));
        let d = evaluate_strategy(&f, OperationKind::PocketMilling, DVec3::Z);
        assert!(!d.allows_auto_create(), "{:?}", d.messages);
    }

    #[test]
    fn level_pocket_allows_milling() {
        let mut f = CamFeature::pocket(
            FeatureId(2),
            "Tasche",
            BodyId(1),
            FaceId(2),
            dvec3(0.0, 0.0, 5.0),
            DVec3::Z,
            40.0,
            30.0,
            8.0,
            None,
            0.9,
        );
        // Phase 7.1: wire contour required for Reliable; without wire → Limited but still auto.
        f.boundary_polyline = vec![
            dvec3(-20.0, -15.0, 5.0),
            dvec3(20.0, -15.0, 5.0),
            dvec3(20.0, 15.0, 5.0),
            dvec3(-20.0, 15.0, 5.0),
            dvec3(-20.0, -15.0, 5.0),
        ];
        let d = evaluate_strategy(&f, OperationKind::PocketMilling, DVec3::Z);
        assert!(d.allows_auto_create(), "{:?}", d.messages);
    }
}

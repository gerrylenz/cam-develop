//! 3+1 simulation view (accepted 2026-12-06): in the Simulation tab the part
//! is shown in the machine position of the active path's setup — turned about
//! the rotary axis by its A angle, the tool vertical — with the same rotation
//! as the export checks ([`MachinePlacement`]). Only the view turns (camera
//! `machine_pose`); scene, paths and checks stay in model coordinates. Table and
//! grid are drawn counter-turned (they stay fixed). A change of the angle
//! (◀Op/Op▶, path choice) turns softly in [`TURN_SECS`].
//!
//! Rotary view (accepted 2026-12-07): in every tab the view stands at
//! `AppState::view_a_deg`. It follows the latest selection — the active path
//! in Simulation, an operation or setup (its A position), a feature (the A
//! position it needs, [`orientation_reach`]) — and the chuck turns it by hand:
//! click +90°, Shift+click −90°, drag (5° raster, snaps to the setups'
//! positions), double-click back to 0°. Without a rotary axis nothing turns.
//! On a 4-axis simultaneous path it follows the angle of the playback position
//! at once (no soft turn: the angle changes every frame).
//! With nothing clamped in the chuck only the chuck turns
//! (`Camera::chuck_pose`): a part on the table, stock, paths and WCS stay.

use glam::{DMat4, DQuat, DVec3};

use crate::app::state::{AppState, RibbonTab};
use crate::cam::machine_kinematics::{orientation_reach, OrientationReach, RotaryConfig};
use crate::scene::object_id::{FeatureId, OperationId, SetupId, ToolpathId};

/// Duration of the soft turn between two rotary positions [s].
pub const TURN_SECS: f64 = 0.5;

/// Shown rotary turn (angle and the axis it turns about).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimTurn {
    /// Angle now shown [deg].
    pub shown: f64,
    /// Angle at the start of the running transition [deg].
    pub from: f64,
    /// Target angle [deg] (0 = upright).
    pub to: f64,
    /// Start of the running transition [s, egui time].
    pub t0: f64,
    /// Rotary axis (world, unit) and pivot (axis centre or stock centre).
    pub axis: DVec3,
    pub pivot: DVec3,
    /// The axis centre is not known — the view turns about the stock centre.
    pub pivot_guessed: bool,
}

impl Default for SimTurn {
    fn default() -> Self {
        Self { shown: 0.0, from: 0.0, to: 0.0, t0: 0.0, axis: DVec3::X, pivot: DVec3::ZERO, pivot_guessed: false }
    }
}

/// `T(c)·R(u, θ)·T(−c)`.
pub fn pose_matrix(axis: DVec3, pivot: DVec3, angle_deg: f64) -> DMat4 {
    if angle_deg.abs() < 1e-9 || axis.length_squared() < 1e-18 {
        return DMat4::IDENTITY;
    }
    DMat4::from_translation(pivot)
        * DMat4::from_quat(DQuat::from_axis_angle(axis.normalize(), angle_deg.to_radians()))
        * DMat4::from_translation(-pivot)
}

/// Hand turn per step (click on the chuck) [deg].
pub const CHUCK_STEP_DEG: f64 = 90.0;
/// Drag on the chuck: degrees per screen point, raster, snap distance to a
/// setup's position.
pub const DRAG_DEG_PER_PX: f64 = 0.5;
pub const DRAG_RASTER_DEG: f64 = 5.0;
pub const DRAG_SNAP_DEG: f64 = 4.0;

/// A gesture on the chuck (from the viewport).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ChuckGesture {
    /// Click: +1 (one step), Shift+click: −1.
    Step(i8),
    /// Double-click: back to 0°.
    Reset,
    /// Drag: vertical distance since its start [points, up = +], finished.
    Drag { px: f64, done: bool },
}

/// What the view follows; the latest change wins.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FollowKeys {
    pub path: Option<ToolpathId>,
    pub op: Option<OperationId>,
    pub feature: Option<FeatureId>,
    pub setup: Option<SetupId>,
    /// Angle at the playback position of a simultaneous path [deg].
    pub rotary: Option<f64>,
}

fn follow_keys(state: &AppState) -> FollowKeys {
    let e = &state.cam_engine;
    FollowKeys {
        rotary: (state.ribbon_tab == RibbonTab::Simulation).then(|| playback_angle(state)).flatten(),
        path: (state.ribbon_tab == RibbonTab::Simulation).then(|| state.cam.active_path().map(|p| p.id)).flatten(),
        op: e.selected_operation,
        feature: e.selected_feature,
        setup: e.selected_setup,
    }
}

/// Rotary angle at the playback position of the active path; `None` unless
/// it is a 4-axis simultaneous path.
fn playback_angle(state: &AppState) -> Option<f64> {
    state.cam.current_pose()?.rotary_deg
}

fn setup_angle(state: &AppState, sid: Option<SetupId>) -> f64 {
    sid.and_then(|s| state.cam_engine.setup(s)).and_then(|s| s.rotary_position).map_or(0.0, |p| p.angle_deg)
}

/// Rotary position of an operation: its setup's, else the angle its path
/// starts at (a plasma tube's side: one setup, each side's path at its own
/// angle).
fn op_angle(state: &AppState, op: &crate::cam::operations::CamOperation) -> f64 {
    let e = &state.cam_engine;
    if let Some(p) = op.setup_id.and_then(|s| e.setup(s)).and_then(|s| s.rotary_position) {
        return p.angle_deg;
    }
    op.toolpath_id
        .and_then(|t| state.cam.toolpaths.get(&t))
        .and_then(|tp| tp.points.iter().find_map(|q| q.rotary_deg))
        .unwrap_or(0.0)
}

/// A position of the latest changed selection; `None` keeps the view.
fn follow_angle(state: &AppState, old: FollowKeys, new: FollowKeys) -> Option<f64> {
    let e = &state.cam_engine;
    if new.rotary != old.rotary && new.rotary.is_some() {
        return new.rotary;
    }
    if new.path != old.path {
        // The angle at the playback position (the next path at the same
        // angle as the one before must not turn the view back).
        if new.rotary.is_some() {
            return new.rotary;
        }
        if let Some(pid) = new.path {
            return Some(e.operations.iter().find(|o| o.toolpath_id == Some(pid)).map_or(0.0, |o| op_angle(state, o)));
        }
    }
    if new.op != old.op {
        if let Some(op) = new.op.and_then(|id| e.operation(id)) {
            return Some(op_angle(state, op));
        }
    }
    if new.feature != old.feature {
        if let Some(f) = new.feature.and_then(|id| e.feature(id)) {
            // Planned: its operation's setup; else the position it needs.
            if let Some(op) = e.operations.iter().find(|o| o.feature_id == f.id && o.setup_id.is_some()) {
                return Some(op_angle(state, op));
            }
            return feature_angle(state, f);
        }
    }
    if new.setup != old.setup && new.setup.is_some() {
        return Some(setup_angle(state, new.setup));
    }
    None
}

/// Rotary position a feature needs (spindle world +Z), as the planner finds it.
fn feature_angle(state: &AppState, f: &crate::cam::feature::CamFeature) -> Option<f64> {
    use crate::cam::feature::{FeatureKind, HoleKind};
    if f.kind == FeatureKind::Slot || f.orientation.length_squared() < 1e-12 {
        return None; // slot orientation is its length direction
    }
    let mut a = f.orientation.normalize();
    if f.kind == FeatureKind::Hole && f.hole_kind == HoleKind::Through && a.z < 0.0 {
        a = -a; // open both ends: from the spindle side
    }
    let kin = &state.cam_engine.machine_kinematics;
    match orientation_reach(a, DVec3::Z, crate::cam::machine_kinematics::machine_frame_for_spindle(DVec3::Z), kin)? {
        OrientationReach::ThreeAxis { .. } => Some(0.0),
        OrientationReach::Positioned { angle_deg, .. } => Some(angle_deg),
        _ => None,
    }
}

/// `a` + k·360° nearest `near` (no turn the long way round).
pub fn nearest_turn(a: f64, near: f64) -> f64 {
    a + 360.0 * ((near - a) / 360.0).round()
}

/// Angle in (−180°, 180°] for display.
pub fn wrapped(a: f64) -> f64 {
    let w = a - 360.0 * (a / 360.0).round();
    if w <= -180.0 { w + 360.0 } else { w }
}

/// Nothing clamped and a chuck on the table: a turn by hand turns the chuck
/// alone, about its own axis line.
pub fn chuck_turns_alone(state: &AppState) -> bool {
    let RotaryConfig::Configured(ax) = state.cam_engine.machine_kinematics.rotary else {
        return false;
    };
    state.cam.rotary_mount.is_none() && ax.chuck.is_some_and(|c| c.is_valid() && c.on_table)
}

/// Rotary axis of the view: (axis world, pivot, pivot guessed); `None`
/// without a configured rotary axis.
pub fn view_axis(state: &AppState) -> Option<(DVec3, DVec3, bool)> {
    let RotaryConfig::Configured(ax) = state.cam_engine.machine_kinematics.rotary else {
        return None;
    };
    // Nothing clamped, chuck on the table: the chuck turns about its own axis
    // line (machine data), not about a stock centre or a stale G54.
    if chuck_turns_alone(state) {
        if let Some(c) = ax.chuck {
            let u = ax.axis_machine.normalize();
            let t = crate::cam::machine::default_machine_table_aabb();
            let top = DVec3::new(0.5 * (t.min.x + t.max.x), 0.5 * (t.min.y + t.max.y), t.max.z);
            return Some((u, c.face_centre(top, u), false));
        }
    }
    let base = state.cam_engine.wcs.frame(crate::cam::wcs::WcsSlot::G54);
    // As MachinePlacement::of: R(u, θ) maps the setup's approach to the spindle.
    let u = (base.orientation * ax.axis_machine).normalize();
    Some(match ax.center_wcs {
        Some(c) => (u, base.wcs_to_world(c), false),
        None => (u, state.cam.stock_aabb().map_or(DVec3::ZERO, |b| (b.min + b.max) * 0.5), true),
    })
}

/// Target turn: (angle [deg], axis, pivot, pivot guessed); `None` = upright.
pub fn target(state: &AppState) -> Option<(f64, DVec3, DVec3, bool)> {
    let (u, pivot, guessed) = view_axis(state)?;
    (state.view_a_deg.abs() > 1e-9).then_some((state.view_a_deg, u, pivot, guessed))
}

/// Follow the latest selection change (call once per frame).
pub fn follow(state: &mut AppState) {
    let keys = follow_keys(state);
    if keys == state.view_follow {
        return;
    }
    if let Some(a) = follow_angle(state, state.view_follow, keys) {
        state.view_a_deg = nearest_turn(a, state.view_a_deg);
        // Playback of a simultaneous path: the part turns with the tool. The
        // soft turn is only for the change to another path.
        if keys.rotary.is_some() && keys.path == state.view_follow.path && keys.rotary != state.view_follow.rotary {
            if let Some((u, pivot, _)) = view_axis(state) {
                let t = &mut state.sim_turn;
                if u.abs_diff_eq(t.axis, 1e-9) && pivot.abs_diff_eq(t.pivot, 1e-6) {
                    (t.from, t.shown, t.to) = (state.view_a_deg, state.view_a_deg, state.view_a_deg);
                }
            }
        }
    }
    state.view_follow = keys;
}

/// Positions of the setups (snap targets of a drag).
fn setup_angles(state: &AppState) -> Vec<f64> {
    let mut v: Vec<f64> = state.cam_engine.setups.iter().filter_map(|s| s.rotary_position).map(|p| p.angle_deg).collect();
    v.push(0.0);
    v
}

/// Drag result: snapped to a setup's position within [`DRAG_SNAP_DEG`], else
/// to the [`DRAG_RASTER_DEG`] raster.
pub fn snap_drag(raw: f64, setups: &[f64]) -> f64 {
    let near = setups.iter().map(|&a| nearest_turn(a, raw)).min_by(|a, b| (a - raw).abs().total_cmp(&(b - raw).abs()));
    match near {
        Some(a) if (a - raw).abs() <= DRAG_SNAP_DEG => a,
        _ => (raw / DRAG_RASTER_DEG).round() * DRAG_RASTER_DEG,
    }
}

/// Apply a chuck gesture (no rotary axis: nothing).
pub fn chuck_gesture(state: &mut AppState, g: ChuckGesture) {
    if view_axis(state).is_none() {
        return;
    }
    match g {
        ChuckGesture::Step(s) => {
            state.view_turn_drag = None;
            state.view_a_deg = (state.view_a_deg / CHUCK_STEP_DEG).round() * CHUCK_STEP_DEG + CHUCK_STEP_DEG * s as f64;
        }
        ChuckGesture::Reset => {
            state.view_turn_drag = None;
            state.view_a_deg = nearest_turn(0.0, state.view_a_deg);
        }
        ChuckGesture::Drag { px, done } => {
            let start = *state.view_turn_drag.get_or_insert(state.view_a_deg);
            state.view_a_deg = snap_drag(start + px * DRAG_DEG_PER_PX, &setup_angles(state));
            if done {
                state.view_turn_drag = None;
            }
        }
    }
}

/// Smoothstep of the transition at time `now`.
fn shown_at(t: &SimTurn, now: f64) -> f64 {
    let s = ((now - t.t0) / TURN_SECS).clamp(0.0, 1.0);
    let s = s * s * (3.0 - 2.0 * s);
    t.from + (t.to - t.from) * s
}

/// Advance the shown turn to `now` towards `target`; returns `true` while it
/// is still moving (repaint needed).
pub fn step(turn: &mut SimTurn, target: Option<(f64, DVec3, DVec3, bool)>, now: f64) -> bool {
    let (to, axis, pivot, guessed) = target.unwrap_or((0.0, turn.axis, turn.pivot, turn.pivot_guessed));
    let mut same = axis.abs_diff_eq(turn.axis, 1e-9) && pivot.abs_diff_eq(turn.pivot, 1e-6);
    if !same && turn.shown.abs() < 1e-9 {
        // Upright: take the new axis / pivot.
        (turn.axis, turn.pivot, turn.shown, turn.to) = (axis, pivot, 0.0, 0.0);
        same = true;
    }
    if same {
        turn.pivot_guessed = guessed;
    }
    // Another axis / pivot while turned: back to upright first.
    let goal = if same { to } else { 0.0 };
    if (goal - turn.to).abs() > 1e-9 {
        turn.from = turn.shown;
        turn.to = goal;
        turn.t0 = now;
    }
    turn.shown = shown_at(turn, now);
    if (turn.shown - turn.to).abs() < 1e-6 {
        turn.shown = turn.to;
    }
    turn.shown != turn.to || !same
}

/// Per frame: update the shown turn and set the camera's machine pose.
pub fn frame(state: &mut AppState, now: f64) -> bool {
    follow(state);
    let target = target(state);
    let before = state.sim_turn.to;
    let mut moving = step(&mut state.sim_turn, target, now);
    if state.view_turn_drag.is_some() {
        // Dragged by hand: the view follows the pointer at once.
        let t = &mut state.sim_turn;
        (t.from, t.shown) = (t.to, t.to);
        moving = false;
    }
    if state.sim_turn.to != before {
        if let Some(note) = guessed_note(state) {
            state.status = note;
        }
    }
    let t = state.sim_turn;
    let pose = pose_matrix(t.axis, t.pivot, t.shown);
    // Nothing clamped: only the chuck turns; the part (if any lies on the
    // table), stock, paths and WCS are not in it and stay put.
    let chuck_only = chuck_turns_alone(state);
    let cam = &mut state.viewport.camera;
    if chuck_only {
        (cam.machine_pose, cam.chuck_pose) = (DMat4::IDENTITY, pose);
    } else {
        (cam.machine_pose, cam.chuck_pose) = (pose, DMat4::IDENTITY);
    }
    state.viewport.camera.tool_pose = tool_pose(state);
    moving
}

/// Machine position of the setup the shown tool works in (the active
/// path's; on a simultaneous path its angle at the playback position);
/// identity without a path or rotary axis.
pub fn tool_pose(state: &AppState) -> DMat4 {
    let Some((u, pivot, _)) = view_axis(state) else {
        return DMat4::IDENTITY;
    };
    let Some(pid) = state.cam.active_path().map(|p| p.id) else {
        return DMat4::IDENTITY;
    };
    if let Some(a) = playback_angle(state) {
        return pose_matrix(u, pivot, a);
    }
    let op = state.cam_engine.operations.iter().find(|o| o.toolpath_id == Some(pid));
    pose_matrix(u, pivot, op.map_or(0.0, |o| op_angle(state, o)))
}

/// Label („A 90°“), `None` when upright.
pub fn label(state: &AppState) -> Option<String> {
    let (deg, ..) = target(state)?;
    let deg = wrapped(deg);
    (deg.abs() > 1e-9).then(|| format!("{} {deg:.0}°", axis_letter(state)))
}

/// Status note when the view turns about a guessed pivot.
pub fn guessed_note(state: &AppState) -> Option<String> {
    let (deg, _, _, guessed) = target(state)?;
    guessed.then(|| t!("sim_pose.guessed_pivot", axis = axis_letter(state), deg = format!("{deg:.0}")))
}

fn axis_letter(state: &AppState) -> String {
    match state.cam_engine.machine_kinematics.rotary {
        RotaryConfig::Configured(a) => format!("{:?}", a.name),
        _ => "A".into(),
    }
}

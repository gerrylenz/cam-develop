//! „Futter ausrichten“ (accepted 2026-12-06): the chuck of the rotary axis
//! moved with the 3-axis gizmo; the drag writes the machine data (axis
//! height, position across and along the axis), raster 1 mm, Shift 0.1 mm.
//! On release the data are saved and a clamped part is clamped again at the
//! new place. The ring of the gizmo (2026-12-09) turns the chuck about the
//! centre of its face in 90° steps, so the axis points along ±X or ±Y (A or
//! B); not while a part is clamped. Outside the mode the chuck is fixed like
//! the table.

use glam::DVec3;

use crate::app::state::AppState;
use crate::cam::machine_kinematics::{RotaryChuck, RotaryConfig};

fn chuck_and_axis(state: &AppState) -> Option<(RotaryChuck, DVec3)> {
    match state.cam.tool_library.machine.kinematics.rotary {
        RotaryConfig::Configured(a) => a.chuck.filter(|c| c.is_valid() && c.on_table).map(|c| (c, a.axis_machine.normalize())),
        _ => None,
    }
}

fn table_top_centre() -> DVec3 {
    let t = crate::cam::machine::default_machine_table_aabb();
    DVec3::new(0.5 * (t.min.x + t.max.x), 0.5 * (t.min.y + t.max.y), t.max.z)
}

/// Where the gizmo stands: the chuck face centre while the mode is on.
pub fn gizmo_origin(state: &AppState) -> Option<DVec3> {
    if !state.chuck_align {
        return None;
    }
    chuck_and_axis(state).map(|(c, u)| c.face_centre(table_top_centre(), u))
}

/// The ring is offered: a chuck to turn and no part clamped in it.
pub fn can_turn(state: &AppState) -> bool {
    state.chuck_align && state.cam.rotary_mount.is_none() && chuck_and_axis(state).is_some()
}

/// The chuck turned by `steps` × 90° about world Z through the centre of its
/// face: the new axis direction (±X / ±Y) and the chuck values that keep the
/// face centre where it was (height unchanged).
pub fn turned(start: RotaryChuck, u: DVec3, steps: i32) -> (RotaryChuck, DVec3) {
    let u1 = crate::cam::machine_kinematics::axis_turned_90(u, steps);
    let f = start.face_centre(table_top_centre(), u) - table_top_centre();
    let c = RotaryChuck { face_pos: f.dot(u1), axis_cross: f.dot(RotaryChuck::cross_dir(u1)), ..start };
    (c, u1)
}

/// The chuck after moving `start` by `delta` (world).
pub fn moved(start: RotaryChuck, u: DVec3, delta: DVec3) -> RotaryChuck {
    let v = RotaryChuck::cross_dir(u);
    RotaryChuck {
        face_pos: start.face_pos + delta.dot(u),
        axis_cross: start.axis_cross + delta.dot(v),
        axis_height: start.axis_height + delta.z,
        ..start
    }
}

fn set_chuck(state: &mut AppState, c: RotaryChuck) {
    for kin in [&mut state.cam.tool_library.machine.kinematics, &mut state.cam_engine.machine_kinematics] {
        if let RotaryConfig::Configured(a) = &mut kin.rotary {
            a.chuck = Some(c);
        }
    }
    state.cam.sync_chuck_object(&mut state.scene);
}

/// Chuck and axis direction (name A / B with it); a known axis centre no
/// longer holds once the direction changed.
fn set_chuck_and_axis(state: &mut AppState, c: RotaryChuck, u: DVec3) {
    use crate::cam::machine_kinematics::axis_name_for;
    let mut changed = false;
    for kin in [&mut state.cam.tool_library.machine.kinematics, &mut state.cam_engine.machine_kinematics] {
        if let RotaryConfig::Configured(a) = &mut kin.rotary {
            if (a.axis_machine.normalize() - u).length() > 1e-9 {
                a.axis_machine = u;
                a.name = axis_name_for(u);
                a.center_wcs = None;
                changed = true;
            }
            a.chuck = Some(c);
        }
    }
    if changed {
        state.view_a_deg = 0.0;
        state.meshes_dirty = true;
    }
    state.cam.sync_chuck_object(&mut state.scene);
}

/// Apply this frame's gizmo result (axis, offset since the drag start,
/// finished). `fine`: Shift held (0.1 mm raster).
pub fn apply_gizmo(state: &mut AppState, out: (usize, f64, bool), fine: bool, confirm: impl FnOnce(&str) -> bool) {
    use crate::viewport::move_gizmo as mg;
    let Some(current) = chuck_and_axis(state) else { return };
    let (start, u0) = *state.chuck_drag_start.get_or_insert(current);
    if out.0 == mg::RING {
        if state.cam.rotary_mount.is_some() {
            state.chuck_drag_start = None;
            return;
        }
        let steps = (out.1 / std::f64::consts::FRAC_PI_2).round() as i32;
        let (c, u) = turned(start, u0, steps);
        set_chuck_and_axis(state, c, u);
        state.status = t!(
            "chuck_align.turn_status",
            dir = crate::cam::machine_kinematics::axis_dir_label(u),
            axis = crate::cam::machine_kinematics::axis_name_for(u).label()
        );
    } else {
        let step = if fine { 0.1 } else { 1.0 };
        let off = mg::snap(out.1, step);
        let delta = mg::AXES[out.0] * off;
        let c = moved(start, u0, delta);
        set_chuck(state, c);
        state.status = t!(
            "chuck_align.status",
            height = format!("{:.1}", c.axis_height),
            cross = format!("{:.1}", c.axis_cross),
            face = format!("{:.1}", c.face_pos)
        );
    }
    if !out.2 {
        return;
    }
    state.chuck_drag_start = None;
    crate::ui::setup_window::library_changed(state);
    // A clamped part goes with the chuck: clamped again at the new place.
    if let Some(m) = state.cam.rotary_mount {
        if let Ok((change, mount)) = crate::app::part_pose::mount_on_rotary_pose(state, m.clamp_len, state.mount_flip) {
            if state.request_repose(change, confirm) {
                state.pending_mount = Some(mount);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A move along world Z changes only the axis height; along the axis
    /// (A: X) only the face position; across it only the cross position.
    #[test]
    fn gizmo_moves_one_value_per_axis() {
        let c = RotaryChuck { axis_height: 65.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
        let m = moved(c, DVec3::X, DVec3::Z * 5.0);
        assert_eq!((m.axis_height, m.axis_cross, m.face_pos), (70.0, 0.0, -100.0));
        let m = moved(c, DVec3::X, DVec3::X * -12.5);
        assert_eq!((m.axis_height, m.axis_cross, m.face_pos), (65.0, 0.0, -112.5));
        let m = moved(c, DVec3::X, DVec3::Y * 3.0);
        assert_eq!((m.axis_height, m.axis_cross, m.face_pos), (65.0, 3.0, -100.0));
        // The face centre follows the move exactly.
        let top = table_top_centre();
        let d = DVec3::new(-12.5, 3.0, 5.0);
        assert!((moved(c, DVec3::X, d).face_centre(top, DVec3::X) - (c.face_centre(top, DVec3::X) + d)).length() < 1e-12);
    }

    /// The ring turns in 90° steps about the face centre: the axis goes
    /// +X → +Y → −X → −Y (counter-clockwise from above), the face centre and
    /// the height stay; four steps give the start back.
    #[test]
    fn ring_turns_about_the_face_centre() {
        let c = RotaryChuck { axis_height: 65.0, axis_cross: 12.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
        let top = table_top_centre();
        let f0 = c.face_centre(top, DVec3::X);
        for (steps, want) in [(1, DVec3::Y), (2, -DVec3::X), (-1, -DVec3::Y), (3, -DVec3::Y), (0, DVec3::X)] {
            let (t, u) = turned(c, DVec3::X, steps);
            assert!((u - want).length() < 1e-12, "{steps}: {u}");
            assert!((t.face_centre(top, u) - f0).length() < 1e-9, "{steps}");
            assert_eq!(t.axis_height, c.axis_height);
        }
        let (t4, u4) = turned(c, DVec3::X, 4);
        assert!((u4 - DVec3::X).length() < 1e-12);
        assert!((t4.face_pos - c.face_pos).abs() < 1e-9 && (t4.axis_cross - c.axis_cross).abs() < 1e-9);
    }
}

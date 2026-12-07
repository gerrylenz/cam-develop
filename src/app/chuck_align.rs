//! „Futter ausrichten“ (accepted 2026-12-06): the chuck of the rotary axis
//! moved with the 3-axis gizmo; the drag writes the machine data (axis
//! height, position across and along the axis), raster 1 mm, Shift 0.1 mm.
//! On release the data are saved and a clamped part is clamped again at the
//! new place. Outside the mode the chuck is fixed like the table.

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

/// The chuck after moving `start` by `delta` (world).
pub fn moved(start: RotaryChuck, u: DVec3, delta: DVec3) -> RotaryChuck {
    let v = RotaryChuck::cross_dir(u);
    RotaryChuck {
        face_pos: start.face_pos + delta.dot(u),
        axis_cross: start.axis_cross + delta.dot(v),
        axis_height: start.axis_height + delta.z,
        aligned: true,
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

/// Apply this frame's gizmo result (axis, offset since the drag start,
/// finished). `fine`: Shift held (0.1 mm raster).
pub fn apply_gizmo(state: &mut AppState, out: (usize, f64, bool), fine: bool, confirm: impl FnOnce(&str) -> bool) {
    let Some((current, u)) = chuck_and_axis(state) else { return };
    let start = *state.chuck_drag_start.get_or_insert(current);
    let step = if fine { 0.1 } else { 1.0 };
    let off = crate::viewport::move_gizmo::snap(out.1, step);
    let delta = crate::viewport::move_gizmo::AXES[out.0] * off;
    let c = moved(start, u, delta);
    set_chuck(state, c);
    state.status = t!(
        "chuck_align.status",
        height = format!("{:.1}", c.axis_height),
        cross = format!("{:.1}", c.axis_cross),
        face = format!("{:.1}", c.face_pos)
    );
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
        let c = RotaryChuck { axis_height: 65.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, aligned: true, on_table: true };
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
}

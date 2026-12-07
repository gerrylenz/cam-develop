//! 3+1 simulation view: pose matrix, soft turn, camera fold-in.

use crate::app::sim_machine_pose::{SimTurn, TURN_SECS, pose_matrix, step};
use crate::renderer::camera::Camera;
use glam::{DMat4, DVec3};

const C: DVec3 = DVec3::new(0.0, 0.0, 12.5);

#[test]
fn pose_turns_about_the_pivot() {
    let m = pose_matrix(DVec3::X, C, 90.0);
    // The pivot stays, +Y (approach of a side hole) turns onto +Z.
    assert!(m.transform_point3(C).abs_diff_eq(C, 1e-12));
    assert!(m.transform_vector3(DVec3::Y).abs_diff_eq(DVec3::Z, 1e-12));
    assert_eq!(pose_matrix(DVec3::X, C, 0.0), DMat4::IDENTITY);
}

#[test]
fn soft_turn_reaches_the_target_and_returns_upright() {
    let mut t = SimTurn::default();
    let tgt = Some((90.0, DVec3::X, C, false));
    assert!(step(&mut t, tgt, 10.0));
    assert_eq!(t.shown, 0.0);
    assert!(step(&mut t, tgt, 10.0 + TURN_SECS * 0.5));
    assert!((t.shown - 45.0).abs() < 1e-9, "{t:?}"); // smoothstep midpoint
    assert!(!step(&mut t, tgt, 10.0 + TURN_SECS));
    assert_eq!(t.shown, 90.0);
    // Outside a turned setup: back to upright.
    step(&mut t, None, 20.0);
    assert!(!step(&mut t, None, 20.0 + TURN_SECS));
    assert_eq!(t.shown, 0.0);
}

#[test]
fn other_axis_goes_upright_first() {
    let mut t = SimTurn { shown: 90.0, to: 90.0, from: 90.0, axis: DVec3::X, pivot: C, ..Default::default() };
    let other = Some((45.0, DVec3::Y, C, true));
    step(&mut t, other, 0.0);
    assert_eq!(t.to, 0.0);
    step(&mut t, other, TURN_SECS); // upright: takes the new axis
    step(&mut t, other, TURN_SECS + 0.01);
    assert_eq!((t.axis, t.to, t.pivot_guessed), (DVec3::Y, 45.0, true));
    step(&mut t, other, 2.0 * TURN_SECS + 0.02);
    assert_eq!(t.shown, 45.0);
}

#[test]
fn camera_folds_the_pose_and_machine_objects_stay() {
    let mut cam = Camera::default();
    let plain = cam.view_matrix();
    assert!(!cam.machine_turned());
    cam.machine_pose = pose_matrix(DVec3::X, C, 90.0);
    assert!(cam.machine_turned());
    // The part's +Y looks like the machine's +Z on screen (tool vertical).
    let v = cam.view_matrix().transform_vector3(DVec3::Y);
    assert!(v.abs_diff_eq(plain.transform_vector3(DVec3::Z), 1e-12));
    // Table / grid drawn with the inverse pose: unchanged on screen.
    let fixed = cam.view_matrix() * cam.machine_pose.inverse();
    assert!(fixed.abs_diff_eq(plain, 1e-9));
    // Picking: the inverse view-projection maps back consistently.
    let vp = cam.view_proj(1.5);
    let p = DVec3::new(3.0, -4.0, 7.0);
    assert!(vp.inverse().project_point3(vp.project_point3(p)).abs_diff_eq(p, 1e-6));
    // Eye in the part frame: turned back.
    assert!(cam.machine_pose.transform_point3(cam.eye_in_part()).abs_diff_eq(cam.eye, 1e-9));
}

#[test]
fn spindle_stays_vertical_in_a_turned_view() {
    let mut cam = Camera::default();
    cam.machine_pose = pose_matrix(DVec3::X, C, 90.0);
    cam.tool_pose = cam.machine_pose; // the view stands at the tool's setup
    // Tool at a part point; its model axis may be anything (here +Z of the part).
    let tip = DVec3::new(5.0, 30.0, 12.5);
    let model = DMat4::from_translation(tip);
    let shown = cam.machine_pose * cam.spindle_model(model);
    assert!(shown.transform_point3(DVec3::ZERO).abs_diff_eq(cam.machine_pose.transform_point3(tip), 1e-9));
    assert!(shown.transform_vector3(DVec3::Z).abs_diff_eq(DVec3::Z, 1e-9), "spindle vertical on the machine");
}

#[test]
fn turns_take_the_short_way_and_drags_snap() {
    use crate::app::sim_machine_pose::{nearest_turn, snap_drag, wrapped};
    assert_eq!(nearest_turn(0.0, 350.0), 360.0);
    assert_eq!(nearest_turn(90.0, -200.0), -270.0);
    assert_eq!(wrapped(270.0), -90.0);
    assert_eq!(wrapped(-180.0), 180.0);
    // Within 4° of a setup's position: that position; else the 5° raster.
    assert_eq!(snap_drag(92.0, &[0.0, 90.0]), 90.0);
    assert_eq!(snap_drag(-268.5, &[0.0, 90.0]), -270.0);
    assert_eq!(snap_drag(47.4, &[0.0, 90.0]), 45.0);
    assert_eq!(snap_drag(48.0, &[0.0, 90.0]), 50.0);
}

#[test]
fn spindle_stays_put_when_the_view_is_turned_by_hand() {
    let mut cam = Camera::default();
    // The tool works in an upright setup; the view is turned by hand.
    let tip = DVec3::new(5.0, 30.0, 12.5);
    let model = DMat4::from_translation(tip);
    for deg in [0.0, 45.0, 90.0, -135.0] {
        cam.machine_pose = pose_matrix(DVec3::X, C, deg);
        let shown = cam.machine_pose * cam.spindle_model(model);
        assert!(shown.transform_point3(DVec3::ZERO).abs_diff_eq(tip, 1e-9), "{deg}°: tip stays on the machine");
        assert!(shown.transform_vector3(DVec3::Z).abs_diff_eq(DVec3::Z, 1e-9));
    }
    // A tool of a setup at A 90°: on the machine where that position puts it.
    cam.tool_pose = pose_matrix(DVec3::X, C, 90.0);
    cam.machine_pose = pose_matrix(DVec3::X, C, 30.0);
    let shown = cam.machine_pose * cam.spindle_model(model);
    assert!(shown.transform_point3(DVec3::ZERO).abs_diff_eq(cam.tool_pose.transform_point3(tip), 1e-9));
}

//! The rest material follows the playback in the background and from kept
//! states (2026-12-26): always the same material as carved from the stock.

use super::pose_survey_tests::{NoDialogs, baluster_mounted_with, load};
use super::state::AppState;
use crate::app::commands::{CommandCtx, run};
use crate::scene::object_id::OperationId;
use std::path::Path;

fn planned(mut s: AppState) -> AppState {
    for id in ["plan.auto", "plan.toolpaths"] {
        run(id, &mut s, &mut CommandCtx::new(&mut NoDialogs, false));
    }
    s.cam.show_remaining_mesh = true;
    s
}

fn gallery() -> AppState {
    let mut s = load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step"), None).unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    planned(s)
}

/// Everything the material is read from: cells, display rays, height field.
fn material(s: &AppState) -> (u64, u64, Vec<u64>, u64, usize) {
    use std::hash::{Hash, Hasher};
    let r = s.cam.rest3d.as_ref().expect("rest volume");
    let mut h = std::collections::hash_map::DefaultHasher::new();
    let (nx, ny) = r.dexel_dims();
    for y in 0..ny {
        for x in 0..nx {
            for iv in r.dexel_ray(x, y) {
                (x, y, iv[0].to_bits(), iv[1].to_bits()).hash(&mut h);
            }
        }
    }
    let f = s.cam.heightfield.as_ref().map(|f| f.heights.iter().map(|z| z.to_bits()).collect()).unwrap_or_default();
    (r.occupancy_content_fingerprint(), h.finish(), f, r.removed_volume_mm3().to_bits(), r.carved_cells)
}

/// The frames of the application until the material is there.
fn frames(s: &mut AppState) -> usize {
    let mut n = 0;
    while s.cam.rest_is_behind() {
        let _ = s.cam.sync_heightfield(&mut s.scene);
        std::thread::sleep(std::time::Duration::from_millis(2));
        n += 1;
        assert!(n < 60_000, "never there");
    }
    n
}

fn show(s: &mut AppState, op: OperationId, progress: f64) {
    s.select_operation_gui(op);
    s.cam.playback.progress = progress;
    s.cam.follow_playback(false);
}

fn ops_with_path(s: &AppState) -> Vec<OperationId> {
    crate::ui::process_bar::ordered_ops(s).into_iter().filter(|o| s.cam_engine.operation(*o).is_some_and(|o| o.toolpath_id.is_some())).collect()
}

/// `positions` one after the other, in the background and from kept states,
/// against the rebuild from the stock.
fn same_as_from_the_stock(s: &mut AppState, positions: &[(OperationId, f64)]) {
    let cold: Vec<_> = positions
        .iter()
        .map(|(op, p)| {
            s.cam.background_rest = false;
            s.cam.forget_kept_rest();
            show(s, *op, *p);
            material(s)
        })
        .collect();
    s.cam.forget_kept_rest();
    for round in ["background", "kept"] {
        s.cam.background_rest = round == "background";
        for ((op, p), want) in positions.iter().zip(&cold) {
            show(s, *op, *p);
            assert_eq!(s.cam.rest_material_stale, s.cam.background_rest, "the old material is not taken for the new one");
            frames(s);
            assert!(!s.cam.rest_material_stale);
            assert!(material(s) == *want, "{round}: other material at {op:?} {p}");
        }
    }
}

#[test]
fn the_material_is_the_same_from_kept_states_and_in_the_background() {
    let mut s = gallery();
    let ops = ops_with_path(&s);
    assert!(ops.len() > 10, "{}", ops.len());
    let last = ops.len() - 1;
    same_as_from_the_stock(&mut s, &[(ops[last], 1.0), (ops[2], 0.0), (ops[last / 2], 0.4), (ops[last / 2], 0.7), (ops[0], 1.0), (ops[last], 0.3)]);
    // One path alone.
    s.cam.playback_cumulative = false;
    same_as_from_the_stock(&mut s, &[(ops[2], 0.5), (ops[4], 1.0)]);
}

/// The baluster: two turning paths before the flats (15 s from the stock).
#[test]
fn the_flats_of_the_baluster_start_from_the_turned_part() {
    let mut s = planned(baluster_mounted_with(2.0, 40.0));
    let ops = ops_with_path(&s);
    assert!(ops.len() > 4, "{}", ops.len());
    same_as_from_the_stock(&mut s, &[(ops[3], 1.0)]);
    s.cam.background_rest = true;
    s.cam.warm_rest();
    show(&mut s, ops[4], 0.0);
    frames(&mut s);
    let ms = s.cam.last_rest_carve_ms();
    assert!(ms < 2000.0, "carved {ms:.0} ms again");
}

/// Turning the baluster: the display all round the axis is the same made in
/// the background as cut at once.
#[test]
fn the_display_all_round_is_the_same_in_the_background() {
    let mut s = planned(baluster_mounted_with(2.0, 40.0));
    let ops = ops_with_path(&s);
    let at = [(ops[1], 1.0), (ops[0], 0.5), (ops[1], 0.3), (ops[0], 1.0)];
    let mut seen = Vec::new();
    for background in [false, true] {
        let mut volumes = Vec::new();
        for (op, p) in at {
            s.cam.background_rest = background;
            if !background {
                s.cam.forget_kept_rest();
            }
            show(&mut s, op, p);
            frames(&mut s);
            let _ = s.cam.push_remaining_mesh(&mut s.scene);
            volumes.push(s.cam.radial_volume().expect("shown all round"));
        }
        s.cam.forget_kept_rest();
        seen.push(volumes);
    }
    assert_eq!(seen[0], seen[1]);
    assert!(seen[0].iter().zip(&at).all(|(v, a)| v.1 == a.1), "{seen:?}");
}

/// „Oberfläche messen“ round the rotary axis: the mantle in figures, less
/// standing on it after the second turning path than after the first.
#[test]
fn the_turned_mantle_is_measured_in_figures() {
    let mut s = planned(baluster_mounted_with(2.0, 40.0));
    let ops = ops_with_path(&s);
    let mut seen = Vec::new();
    for op in [ops[0], ops[1]] {
        show(&mut s, op, 1.0);
        frames(&mut s);
        let _ = s.cam.push_remaining_mesh(&mut s.scene);
        assert!(s.cam.radial_volume().is_some());
        s.cam.measure_surface(&mut s.scene, &s.cam_engine).unwrap();
        let r = s.cam.surface.now.clone().unwrap();
        assert_eq!((r.rows.len(), r.rows[0].0.as_str()), (1, t!("session.surface_mantle")));
        eprintln!("{} {:?}", r.after, r.rows[0].1);
        seen.push(r.rows[0].1.clone().unwrap());
    }
    assert!(s.cam.surface.before.is_some());
    assert!(seen[1].most < seen[0].most && seen[1].within[3] > seen[0].within[3], "{seen:?}");
}

/// A path made anew: nothing kept from the old one is taken.
#[test]
fn a_changed_path_or_tool_does_not_keep_the_old_material() {
    let mut s = gallery();
    let ops = ops_with_path(&s);
    let last = *ops.last().unwrap();
    s.cam.background_rest = true;
    show(&mut s, last, 1.0);
    frames(&mut s);
    let old = material(&s);
    let first = s.cam_engine.operation(ops[1]).unwrap().toolpath_id.unwrap();
    for p in &mut s.cam.toolpaths.get_mut(&first).unwrap().points {
        p.position.z -= 1.5;
    }
    show(&mut s, last, 1.0);
    frames(&mut s);
    let new = material(&s);
    assert!(old != new, "the old material");
    s.cam.background_rest = false;
    s.cam.forget_kept_rest();
    show(&mut s, last, 1.0);
    assert!(material(&s) == new);
}

/// While the material is being carved, checks and the export get the one at
/// the playback position, not the old one.
#[test]
fn a_check_waits_for_the_material() {
    let mut s = gallery();
    let last = *ops_with_path(&s).last().unwrap();
    show(&mut s, last, 1.0);
    let want = material(&s);
    s.cam.forget_kept_rest();
    let first = ops_with_path(&s)[0];
    show(&mut s, first, 0.0);
    s.cam.background_rest = true;
    show(&mut s, last, 1.0);
    assert!(s.cam.rest_is_behind());
    s.cam.settle_rest(&mut s.scene);
    assert!(!s.cam.rest_is_behind() && !s.cam.rest_material_stale);
    assert!(material(&s) == want);
}

/// A loaded project does not hold up the window either, and shows the
/// material of its own paths.
#[test]
fn a_loaded_project_gets_its_material_in_the_background() {
    let mut s = gallery();
    let last = *ops_with_path(&s).last().unwrap();
    show(&mut s, last, 1.0);
    let project = s.cam.to_project(None, &s.scene);
    let first = ops_with_path(&s)[0];
    show(&mut s, first, 0.0);
    s.cam.forget_kept_rest();
    s.cam.background_rest = true;
    s.cam.apply_project(&mut s.scene, &project).unwrap();
    assert!(s.cam.rest_is_behind() && s.cam.rest_material_stale);
    frames(&mut s);
    let loaded = material(&s);
    s.cam.background_rest = false;
    s.cam.forget_kept_rest();
    s.cam.rebuild_heightfield(true);
    assert!(material(&s) == loaded);
    assert!(loaded.4 > 0, "nothing carved");
}

/// A workpiece raised onto the sacrificial plate after its rest material was
/// shown: the first playback shows the material where the stock is, not once
/// more as high (2026-12-31: it floated 10 mm over the plate until stopped).
#[test]
fn the_first_playback_on_a_plate_shows_the_material_in_its_place() {
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("frame.step");
    let inner = Shape::box_from_corners(glam::dvec3(10.0, 10.0, -1.0), glam::dvec3(90.0, 50.0, 3.0));
    let frame: Shape = Shape::box_from_corners(glam::DVec3::ZERO, glam::dvec3(100.0, 60.0, 2.0)).subtract(&inner).into();
    Shape::write_all_step(&[frame], &step).unwrap();
    for background in [false, true] {
        let mut s = load(&step, None).unwrap();
        s.cam.test_table_under_stock = false;
        s.cam.put_table_at_zero();
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        s.cam.show_remaining_mesh = true;
        s.cam.background_rest = background;
        let do_ = |s: &mut AppState, id: &str| {
            run(id, s, &mut CommandCtx::new(&mut NoDialogs, false));
        };
        do_(&mut s, "plan.auto");
        do_(&mut s, "plan.toolpaths");
        frames(&mut s);
        let _ = s.cam.push_remaining_mesh(&mut s.scene);
        do_(&mut s, "machine.plate");
        assert!(s.cam.plate().is_some(), "{}", s.status);
        let shown = |s: &AppState| {
            let o = s.scene.get(s.cam.remaining_object_id().expect("rest object")).unwrap();
            let (m, w) = (&s.scene.render_meshes[&o.mesh_id.unwrap()], s.scene.world_matrix(o.id).unwrap());
            let z = m.vertices.iter().map(|v| w.transform_point3(*v).z);
            (z.clone().fold(f64::INFINITY, f64::min), z.fold(f64::NEG_INFINITY, f64::max))
        };
        let check = |s: &AppState, when: &str| {
            let (b, z) = (s.cam.stock.as_ref().unwrap().aabb, shown(s));
            // (Facing takes the top down.)
            assert!((z.0 - b.min.z).abs() < 0.05 && z.1 < b.max.z + 0.05 && z.1 > b.min.z + 1.5, "{when} (background {background}): shown {z:?}, stock {} to {}", b.min.z, b.max.z);
        };
        check(&s, "raised");
        do_(&mut s, "plan.toolpaths");
        check(&s, "planned");
        s.cam.playback.play();
        for k in 1..=40 {
            s.cam.playback.progress = k as f64 * 0.01;
            let _ = s.cam.sync_heightfield(&mut s.scene);
            check(&s, "playing");
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        assert!(s.cam.live_rest_progress().is_some_and(|p| p > 0.0), "nothing played");
        crate::app::commands::pause_playback(&mut s);
        frames(&mut s);
        check(&s, "paused");
    }
}

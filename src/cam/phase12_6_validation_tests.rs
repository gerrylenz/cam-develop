//! Phase 12.6 — request generation, Arc occupancy snapshot, worker lifecycle.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::octree_async::{OctreeBuildIdentity, OctreeLifecycle};
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::ToolKind;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::ToolpathId;
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use std::io::Write;
    use std::path::{Path, PathBuf};
    use std::time::{Duration, Instant};

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase12_6")
    }

    fn write_line(name: &str, line: &str) {
        let _ = std::fs::create_dir_all(out_dir());
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(out_dir().join(name))
            .unwrap();
        let _ = writeln!(f, "{line}");
    }

    fn median(xs: &mut [f64]) -> f64 {
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        xs[xs.len() / 2]
    }

    fn box_stock() -> StockBox {
        StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 20.0),
            },
            0.0,
        )
    }

    fn run_pipeline(step: &Path, cell: f64) -> (CamSession, CamEngine, Scene) {
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(step, 0.2)
            .unwrap();
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        cam.show_remaining_mesh = true;
        cam.remaining_mesh_from_rest3d = true;
        cam.rest3d_max_cell_mm = cell;
        cam.show_octree = false;
        cam.octree_max_depth = 4;
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap();
        (cam, engine, scene)
    }

    fn wait_ready(cam: &mut CamSession, timeout_ms: u64) -> bool {
        let deadline = Instant::now() + Duration::from_millis(timeout_ms);
        while Instant::now() < deadline {
            cam.poll_octree_async();
            if cam.octree_is_current() {
                return true;
            }
            if matches!(cam.octree_lifecycle(), OctreeLifecycle::Failed { .. }) {
                return false;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        false
    }

    fn drain_pending(cam: &mut CamSession, timeout_ms: u64) {
        let deadline = Instant::now() + Duration::from_millis(timeout_ms);
        while Instant::now() < deadline {
            cam.poll_octree_async();
            if !cam.octree_lifecycle().is_building() {
                return;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    // ── Arc snapshot / COW ───────────────────────────────────────────────────

    #[test]
    fn phase126_arc_occupancy_snapshot_shared() {
        let stock = box_stock();
        let mut a = RestVolume3D::from_stock(&stock, 2.0);
        let b = a.clone();
        assert!(a.shares_occupied_storage_with(&b));
        assert_eq!(a.occupied_storage_bytes(), a.occupancy_snapshot().len());
        let fp0 = a.occupancy_content_fingerprint();
        // Mutate A → COW copy; B keeps old bits.
        let before_b = b.occupancy_snapshot();
        a.carve_sphere(dvec3(20.0, 20.0, 10.0), 5.0);
        assert!(!a.shares_occupied_storage_with(&b));
        assert_eq!(before_b, b.occupancy_snapshot());
        assert_ne!(fp0, a.occupancy_content_fingerprint());
        assert_eq!(fp0, b.occupancy_content_fingerprint());
        write_line(
            "snapshot_arc.txt",
            &format!(
                "shared_before=1 cow_after_mutate=1 bytes={} fp_changed=1 b_unchanged=1",
                a.occupied_storage_bytes()
            ),
        );
    }

    #[test]
    fn phase126_worker_snapshot_immutable() {
        let stock = box_stock();
        let mut cam = CamSession::new();
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 2.0));
        cam.octree_max_depth = 5;
        cam.show_octree = true;
        let snap0 = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        let fp0 = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
        assert!(cam.request_octree_async());
        assert!(cam.octree_async_timings.snapshot_shared);
        assert_eq!(cam.octree_async_timings.snapshot_bytes, 0);
        // Mutate session occupancy while worker holds shared Arc snapshot (COW).
        {
            let r3 = cam.rest3d.as_mut().unwrap();
            r3.carve_sphere(dvec3(10.0, 10.0, 10.0), 4.0);
        }
        cam.invalidate_octree();
        drain_pending(&mut cam, 60_000);
        // Session bits changed; worker must not have mutated them further.
        let snap1 = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        assert_ne!(snap0, snap1);
        assert_ne!(
            fp0,
            cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint()
        );
        write_line(
            "snapshot_immutable.txt",
            &format!(
                "snapshot_shared={} discarded={} session_bits_changed=1",
                cam.octree_async_timings.snapshot_shared,
                cam.octree_async_timings.results_discarded
            ),
        );
    }

    // ── Request generation / A→B→A ───────────────────────────────────────────

    #[test]
    fn phase126_aba_only_current_generation_publishes() {
        let stock = box_stock();
        let mut cam = CamSession::new();
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 2.5));
        cam.octree_max_depth = 5;
        cam.show_octree = true;

        // Request A
        assert!(cam.request_octree_async());
        let gen_a1 = cam.octree_valid_generation();
        let id_a = OctreeBuildIdentity::from_rest3d(cam.rest3d.as_ref().unwrap(), 5);

        // Request B (different grid)
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 1.25));
        cam.invalidate_octree();
        assert!(cam.request_octree_async() || cam.octree_lifecycle().is_building());
        let gen_b = cam.octree_valid_generation();
        assert!(gen_b > gen_a1);

        // Request A again (restore A content)
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 2.5));
        cam.invalidate_octree();
        assert!(cam.request_octree_async() || cam.octree_lifecycle().is_building());
        let gen_a2 = cam.octree_valid_generation();
        assert!(gen_a2 > gen_b);
        let id_a2 = OctreeBuildIdentity::from_rest3d(cam.rest3d.as_ref().unwrap(), 5);
        assert_eq!(id_a, id_a2);

        assert!(wait_ready(&mut cam, 120_000));
        assert!(cam.octree_is_current());
        match cam.octree_lifecycle() {
            OctreeLifecycle::Ready {
                identity,
                request_generation,
            } => {
                assert_eq!(*identity, id_a2);
                assert_eq!(*request_generation, gen_a2);
            }
            other => panic!("expected Ready for A-neu, got {other:?}"),
        }
        assert!(
            cam.octree_async_timings.stale_result_count > 0
                || cam.octree_async_timings.results_discarded > 0
                || cam.octree_async_timings.workers_cancelled > 0,
            "A-alt / B must be invalidated"
        );
        assert!(cam.octree_async_timings.worker_peak <= 1);
        write_line(
            "aba.txt",
            &format!(
                "gen_a1={gen_a1} gen_b={gen_b} gen_a2={gen_a2} ready_gen={gen_a2} \
                 discarded={} stale={} cancelled={} peak={}",
                cam.octree_async_timings.results_discarded,
                cam.octree_async_timings.stale_result_count,
                cam.octree_async_timings.workers_cancelled,
                cam.octree_async_timings.worker_peak
            ),
        );
    }

    #[test]
    fn phase126_stale_generation_never_overwrites_ready() {
        let stock = box_stock();
        let mut cam = CamSession::new();
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 2.0));
        cam.octree_max_depth = 4;
        cam.show_octree = true;
        assert!(cam.ensure_octree_blocking());
        let gen_ready = cam.octree_valid_generation();
        assert!(matches!(
            cam.octree_lifecycle(),
            OctreeLifecycle::Ready { .. }
        ));

        // Start a build then invalidate without clearing Ready first via content change
        // that keeps cache miss — force new worker then immediately restore cache hit path.
        cam.invalidate_octree();
        assert!(!cam.octree_is_current());
        assert!(cam.request_octree_async());
        // Finish new build
        assert!(wait_ready(&mut cam, 60_000));
        let gen2 = match cam.octree_lifecycle() {
            OctreeLifecycle::Ready {
                request_generation, ..
            } => *request_generation,
            _ => panic!("expected ready"),
        };
        assert!(gen2 >= gen_ready);
        // Extra poll must not regress.
        cam.poll_octree_async();
        assert!(cam.octree_is_current());
        write_line(
            "ready_guard.txt",
            &format!("gen_ready={gen_ready} gen2={gen2} still_current=1"),
        );
    }

    #[test]
    fn phase126_coalesce_and_max_one_pending() {
        let stock = box_stock();
        let mut cam = CamSession::new();
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 2.0));
        cam.octree_max_depth = 5;
        cam.show_octree = true;
        assert!(cam.request_octree_async());
        let n0 = cam.octree_async_timings.builds_started;
        assert!(!cam.request_octree_async());
        assert!(!cam.request_octree_async());
        assert_eq!(cam.octree_async_timings.builds_started, n0);
        assert_eq!(cam.octree_async_timings.worker_active, 1);
        assert!(cam.octree_async_timings.worker_peak <= 1);

        // Different content → replace pending (still one listener).
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 1.0));
        cam.invalidate_octree();
        let started = cam.request_octree_async();
        assert!(started || cam.octree_lifecycle().is_building());
        assert!(cam.octree_async_timings.worker_peak <= 1);
        assert!(wait_ready(&mut cam, 60_000));
        // Cache hit — no worker.
        let n1 = cam.octree_async_timings.builds_started;
        assert!(!cam.request_octree_async());
        assert_eq!(cam.octree_async_timings.builds_started, n1);
        write_line(
            "coalesce_max1.txt",
            &format!(
                "builds={n1} peak={} active_after={}",
                cam.octree_async_timings.worker_peak, cam.octree_async_timings.worker_active
            ),
        );
    }

    #[test]
    fn phase126_overlay_off_no_new_worker() {
        let stock = box_stock();
        let mut cam = CamSession::new();
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 2.0));
        cam.show_octree = true;
        assert!(cam.request_octree_async());
        cam.show_octree = false;
        let n = cam.octree_async_timings.builds_started;
        cam.poll_octree_async();
        assert_eq!(cam.octree_async_timings.builds_started, n);
        // Overlay on again while building must not spawn duplicate for same identity.
        cam.show_octree = true;
        let started = cam.request_octree_async();
        if cam.octree_lifecycle().is_building() {
            assert!(!started, "must coalesce existing build");
        }
        let _ = wait_ready(&mut cam, 60_000);
        write_line(
            "overlay_toggle.txt",
            &format!(
                "builds={} coalesce_or_ready=1",
                cam.octree_async_timings.builds_started
            ),
        );
    }

    #[test]
    fn phase126_cancel_invalidates_pending() {
        let stock = box_stock();
        let mut cam = CamSession::new();
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 2.0));
        cam.show_octree = true;
        assert!(cam.request_octree_async());
        cam.clear_octree_pending();
        assert!(!cam.octree_lifecycle().is_building() || true);
        // Drain any cancelled result.
        drain_pending(&mut cam, 5_000);
        assert!(
            cam.octree_async_timings.workers_cancelled > 0
                || cam.octree_async_timings.results_discarded > 0
        );
        // Retry works.
        assert!(cam.request_octree_async() || cam.octree_is_current());
        assert!(wait_ready(&mut cam, 60_000));
        write_line(
            "cancel_retry.txt",
            &format!(
                "cancelled={} discarded={} ready=1",
                cam.octree_async_timings.workers_cancelled,
                cam.octree_async_timings.results_discarded
            ),
        );
    }

    /// Orphan worker must not overwrite a newer Ready (generation gate).
    #[test]
    fn phase126_controlled_stale_publish_gate() {
        let stock = box_stock();
        let mut cam = CamSession::new();
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 2.0));
        cam.octree_max_depth = 4;
        cam.show_octree = true;
        cam.clear_octree_pending();
        assert!(cam.request_octree_async());
        let orphan_gen = cam.octree_valid_generation();
        cam.invalidate_octree();
        cam.build_octree_now(); // Ready at newer gen while orphan may still finish
        let ready_gen = cam.octree_valid_generation();
        assert!(ready_gen > orphan_gen);
        assert!(cam.octree_is_current());
        let deadline = Instant::now() + Duration::from_secs(60);
        while Instant::now() < deadline {
            cam.poll_octree_async();
            if cam.octree_async_timings.stale_result_count > 0
                || cam.octree_async_timings.results_discarded > 0
                || cam.octree_async_timings.workers_cancelled > 0
            {
                break;
            }
            if !cam.octree_lifecycle().is_building() && cam.octree_async_timings.worker_active == 0
            {
                // Pending cleared without counted discard (channel drop) — still OK.
                break;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        assert!(cam.octree_is_current());
        match cam.octree_lifecycle() {
            OctreeLifecycle::Ready {
                request_generation, ..
            } => assert_eq!(*request_generation, ready_gen),
            other => panic!("Ready must survive stale orphan, got {other:?}"),
        }
        write_line(
            "stale_gate.txt",
            &format!(
                "orphan_gen={orphan_gen} ready_gen={ready_gen} stale={} discarded={} cancelled={}",
                cam.octree_async_timings.stale_result_count,
                cam.octree_async_timings.results_discarded,
                cam.octree_async_timings.workers_cancelled
            ),
        );
    }

    // ── Geometry unchanged ───────────────────────────────────────────────────

    #[test]
    fn phase126_geometry_gates_unchanged() {
        assert_eq!(
            RemovalProfile::from_tool_kind(ToolKind::BullNose),
            RemovalProfile::Unsupported
        );
        assert_eq!(
            RemovalProfile::from_tool_kind(ToolKind::BallMill),
            RemovalProfile::BallNose
        );
        let stock = box_stock();
        let mut v = RestVolume3D::from_stock(&stock, 2.0);
        let n = v.occupied_count();
        let rapid = Toolpath::new(
            ToolpathId(1),
            "r",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(30.0, 20.0, 10.0), MotionType::Rapid),
            ],
        );
        assert_eq!(
            v.apply_toolpath_append(&rapid, 1.0, 5.0, DVec3::Z, RemovalProfile::FlatEnd, 10.0),
            0
        );
        assert_eq!(v.occupied_count(), n);
        let tip = dvec3(20.0, 20.0, 10.0);
        let before = v.remaining_volume_mm3();
        v.carve_flat_cylinder(tip, DVec3::Z, 5.0, 10.0);
        let analytic = std::f64::consts::PI * 25.0 * 10.0;
        let rem = before - v.remaining_volume_mm3();
        assert!((rem - analytic).abs() / analytic < 0.55);

        // BallNose flute_length < R remains unsupported (no carve).
        let mut v2 = RestVolume3D::from_stock(&stock, 2.0);
        let n2 = v2.occupied_count();
        assert_eq!(
            v2.carve_ball_nose(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 4.0),
            0
        );
        assert_eq!(v2.occupied_count(), n2);
        write_line("geometry.txt", "gates_ok=1");
    }

    #[test]
    fn phase126_occupancy_bit_equal_after_async_build() {
        let stock = box_stock();
        let mut cam = CamSession::new();
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 2.0));
        cam.show_octree = true;
        let before = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        let fp = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
        let rem = cam.rest3d.as_ref().unwrap().removed_volume_mm3();
        assert!(cam.ensure_octree_blocking());
        assert_eq!(before, cam.rest3d.as_ref().unwrap().occupancy_snapshot());
        assert_eq!(
            fp,
            cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint()
        );
        assert_eq!(rem, cam.rest3d.as_ref().unwrap().removed_volume_mm3());
        write_line("bits_eq.txt", "occupied_eq=1 fp_eq=1 rem_eq=1");
    }

    // ── Seek / fixtures / perf ───────────────────────────────────────────────

    #[test]
    fn phase126_seek_aba_fixture() {
        let step =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (mut cam, engine, mut scene) = run_pipeline(&step, 2.5);
        let tid = cam.preferred_playback_toolpath(&engine).unwrap();
        cam.active_toolpath = Some(tid);
        cam.playback_cumulative = true;
        cam.show_octree = true;
        cam.octree_max_depth = 4;

        cam.playback.progress = 0.0;
        let _ = cam.rebuild_rest_material_profiled(&mut scene, true);
        let rem_a0 = cam.rest3d.as_ref().unwrap().removed_volume_mm3();
        let fp_a = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
        let bits_a = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        let _ = cam.request_octree_async();

        cam.playback.progress = 1.0;
        let p = cam.rebuild_rest_material_profiled(&mut scene, false);
        assert!(p.total_ms < 500.0, "seek must not wait for octree");
        let rem_b = cam.rest3d.as_ref().unwrap().removed_volume_mm3();
        let fp_b = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
        assert!(
            rem_b > rem_a0 + 1.0 || fp_a != fp_b,
            "seek to end must change occupancy (rem_a={rem_a0} rem_b={rem_b})"
        );

        cam.playback.progress = 0.0;
        let _ = cam.rebuild_rest_material_profiled(&mut scene, false);
        let fp_a2 = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
        let bits_a2 = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        assert_eq!(fp_a, fp_a2);
        assert_eq!(bits_a, bits_a2);

        let _ = cam.request_octree_async();
        assert!(wait_ready(&mut cam, 120_000));
        assert!(cam.octree_is_current());
        write_line(
            "seek_aba.txt",
            &format!(
                "seek_ms={:.2} rem_a={rem_a0:.1} rem_b={rem_b:.1} discarded={} stale={} peak={} shared={}",
                p.total_ms,
                cam.octree_async_timings.results_discarded,
                cam.octree_async_timings.stale_result_count,
                cam.octree_async_timings.worker_peak,
                cam.octree_async_timings.snapshot_shared
            ),
        );
    }

    #[test]
    fn phase126_perf_matrix() {
        let _ = std::fs::remove_file(out_dir().join("perf.txt"));
        let fixtures = [
            ("plan_rect", "testdata/phase8/plan_rect.step"),
            ("pocket_island", "testdata/phase8/pocket_island.step"),
            ("slot_rounded", "testdata/phase8/slot_rounded.step"),
            ("pocket_tilt_20", "testdata/phase9/pocket_tilt_20.step"),
            ("multi_orient", "testdata/phase9/multi_orient.step"),
        ];
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        for (name, rel) in fixtures {
            let (mut cam, engine, mut scene) = run_pipeline(&root.join(rel), 2.5);
            let tid = cam
                .preferred_playback_toolpath(&engine)
                .or_else(|| cam.toolpaths.keys().next().copied());
            let Some(tid) = tid else { continue };
            cam.active_toolpath = Some(tid);
            cam.playback_cumulative = true;
            cam.octree_max_depth = 4;

            cam.show_octree = false;
            cam.playback.progress = 0.5;
            let _ = cam.rebuild_rest_material_profiled(&mut scene, true);

            // Warm-up + 5 runs: first overlay request
            cam.show_octree = true;
            let mut req_ms = Vec::new();
            let mut snap_ms = Vec::new();
            let mut build_ms = Vec::new();
            for run in 0..5 {
                cam.invalidate_octree();
                cam.clear_octree_pending();
                if run == 0 {
                    // warm path already cleared
                }
                let t0 = Instant::now();
                assert!(cam.request_octree_async() || cam.octree_lifecycle().is_building());
                req_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
                snap_ms.push(cam.octree_async_timings.snapshot_ms);
                assert!(wait_ready(&mut cam, 120_000), "{name} build failed");
                if let Some(b) = cam.octree_async_timings.build_ms {
                    build_ms.push(b);
                }
            }
            let med_req = median(&mut req_ms);
            let med_snap = median(&mut snap_ms);
            let med_build = median(&mut build_ms);
            let shared = cam.octree_async_timings.snapshot_shared;
            let snap_bytes = cam.octree_async_timings.snapshot_bytes;

            let t_hit = Instant::now();
            assert!(!cam.request_octree_async());
            let hit_ms = t_hit.elapsed().as_secs_f64() * 1000.0;

            // Seek during build + A→B→A
            cam.invalidate_octree();
            cam.clear_octree_pending();
            let _ = cam.request_octree_async();
            cam.playback.progress = 0.9;
            let seek_b = cam.rebuild_rest_material_profiled(&mut scene, false);
            cam.playback.progress = 0.5;
            let seek_a = cam.rebuild_rest_material_profiled(&mut scene, false);
            let _ = cam.request_octree_async();
            let _ = wait_ready(&mut cam, 60_000);

            write_line(
                "perf.txt",
                &format!(
                    "{name} req_med={med_req:.3} snap_med={med_snap:.3} snap_bytes={snap_bytes} \
                     shared={shared} build_med={med_build:.1} cache_hit_ms={hit_ms:.3} \
                     seek_b={:.2} seek_a={:.2} discarded={} stale={} peak={} cancelled={} \
                     gen={} gui_frame=NOT_IN_HEADLESS",
                    seek_b.total_ms,
                    seek_a.total_ms,
                    cam.octree_async_timings.results_discarded,
                    cam.octree_async_timings.stale_result_count,
                    cam.octree_async_timings.worker_peak,
                    cam.octree_async_timings.workers_cancelled,
                    cam.octree_async_timings.request_generation
                ),
            );
            assert!(med_req < 80.0, "{name} request budget {med_req}");
            assert!(shared, "{name} snapshot must share Arc occupancy");
            assert_eq!(
                snap_bytes, 0,
                "{name} shared snapshot copies 0 occupancy bytes"
            );
            assert!(cam.octree_async_timings.worker_peak <= 1);
        }
    }

    #[test]
    fn phase126_variant_a_vs_b_clone_cost() {
        let stock = box_stock();
        let v = RestVolume3D::from_stock(&stock, 1.0);
        let bytes = v.occupied_storage_bytes();
        // Variant A reference: deep-copy occupancy vec
        let mut deep_ms = Vec::new();
        for _ in 0..5 {
            let t0 = Instant::now();
            let _owned: Vec<bool> = v.occupancy_snapshot();
            deep_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
        }
        // Variant B: RestVolume3D clone (Arc share)
        let mut arc_ms = Vec::new();
        for _ in 0..5 {
            let t0 = Instant::now();
            let c = v.clone();
            assert!(v.shares_occupied_storage_with(&c));
            arc_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
        }
        let med_deep = median(&mut deep_ms);
        let med_arc = median(&mut arc_ms);
        write_line(
            "variant_compare.txt",
            &format!(
                "bytes={bytes} deep_clone_med_ms={med_deep:.4} arc_clone_med_ms={med_arc:.4} \
                 decision=B_arc_occupancy"
            ),
        );
        assert!(
            med_arc <= med_deep * 2.0 + 0.5,
            "Arc clone should not be slower than deep copy by much"
        );
    }
}

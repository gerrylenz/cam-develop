//! Phase 10.5 — interactive frame sync, world-fixed rest, synthetic refs, offscreen render.

#[cfg(test)]
mod tests {
    use crate::app::state::AppState;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::renderer::camera::Camera;
    use crate::renderer::gpu::CadGpuRenderer;
    use crate::renderer::mesh::triangle_edge_lines;
    use crate::renderer::{MeshGpuUploadPlan, plan_mesh_gpu_upload};
    use crate::scene::object_id::{MeshId, ToolpathId};
    use crate::scene::scene::Scene;
    use crate::viewport::navigation::DisplayMode;
    use glam::{DVec3, dvec3};
    use std::io::Write;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase10_5")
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

    fn box_stock() -> StockBox {
        StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 20.0),
            },
            0.0,
        )
    }

    fn pollster_block_on<F: std::future::Future>(f: F) -> F::Output {
        use std::sync::Arc;
        use std::task::{Context, Poll, Wake, Waker};
        struct Nop;
        impl Wake for Nop {
            fn wake(self: Arc<Self>) {}
        }
        let waker = Waker::from(Arc::new(Nop));
        let mut fut = Box::pin(f);
        let mut cx = Context::from_waker(&waker);
        for _ in 0..30_000 {
            match fut.as_mut().poll(&mut cx) {
                Poll::Ready(v) => return v,
                Poll::Pending => std::thread::sleep(std::time::Duration::from_millis(1)),
            }
        }
        panic!("future did not complete");
    }

    fn try_gpu() -> Option<(CadGpuRenderer, String)> {
        let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor {
            backends: wgpu::Backends::PRIMARY,
            ..Default::default()
        });
        let adapter = pollster_block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::LowPower,
            compatible_surface: None,
            force_fallback_adapter: true,
        }))?;
        let info = adapter.get_info();
        let (device, queue) = pollster_block_on(adapter.request_device(
            &wgpu::DeviceDescriptor {
                label: Some("phase105"),
                required_features: wgpu::Features::empty(),
                required_limits: wgpu::Limits::downlevel_defaults(),
                memory_hints: Default::default(),
            },
            None,
        ))
        .ok()?;
        let gpu = CadGpuRenderer::new(device, queue, wgpu::TextureFormat::Rgba8UnormSrgb);
        Some((
            gpu,
            format!(
                "adapter={} backend={:?} device={}",
                info.name, info.backend, info.device
            ),
        ))
    }

    fn load_multi_orient_app() -> AppState {
        let step =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9/multi_orient.step");
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(&step, 0.2)
            .expect("import multi_orient");
        let mut engine = CamEngine::new();
        engine
            .run_recognition(&mut doc)
            .expect("recognize multi_orient");
        let mut cam = CamSession::new();
        cam.show_remaining_mesh = true;
        cam.remaining_mesh_from_rest3d = true;
        cam.rest3d_max_cell_mm = 2.5;
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .expect("auto-plan");
        let mut app = AppState::new();
        app.document = Some(doc);
        app.scene = scene;
        app.cam = cam;
        app.cam_engine = engine;
        app
    }

    /// Ops with toolpaths that have distinct CutFrame Z axes.
    fn distinct_frame_op_indices(app: &AppState) -> (usize, usize) {
        let order: Vec<_> = if app.cam_engine.operation_order.is_empty() {
            app.cam_engine.operations.iter().map(|o| o.id).collect()
        } else {
            app.cam_engine.operation_order.clone()
        };
        let mut with_frame: Vec<(usize, [f64; 3])> = Vec::new();
        for (i, oid) in order.iter().enumerate() {
            let Some(op) = app.cam_engine.operation(*oid) else {
                continue;
            };
            let Some(tid) = op.toolpath_id else {
                continue;
            };
            let Some(f) = app.cam.toolpath_cut_frame(tid) else {
                continue;
            };
            with_frame.push((i + 1, [f.z.x, f.z.y, f.z.z]));
        }
        assert!(
            with_frame.len() >= 2,
            "need ≥2 framed ops, got {}",
            with_frame.len()
        );
        for i in 0..with_frame.len() {
            for j in (i + 1)..with_frame.len() {
                let a = with_frame[i].1;
                let b = with_frame[j].1;
                let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
                if dot < 0.98 {
                    return (with_frame[i].0, with_frame[j].0);
                }
            }
        }
        // Fallback: first two framed ops (may share approach — still different toolpaths).
        (with_frame[0].0, with_frame[1].0)
    }

    #[test]
    fn phase105_gui_frame_switch_a_b_a() {
        let _ = std::fs::remove_file(out_dir().join("frame_switch.txt"));
        let mut app = load_multi_orient_app();
        let (idx_a, idx_b) = distinct_frame_op_indices(&app);
        write_line(
            "frame_switch.txt",
            &format!(
                "op_indices A={idx_a} B={idx_b} ops={}",
                app.cam_engine.operations.len()
            ),
        );

        let mut snaps = Vec::new();
        for (label, idx) in [
            ("A", idx_a),
            ("B", idx_b),
            ("A2", idx_a),
            ("B2", idx_b),
            ("A3", idx_a),
        ] {
            let t0 = Instant::now();
            let snap = app
                .select_operation_gui_by_index(idx)
                .unwrap_or_else(|| panic!("GUI select {label} idx={idx} failed"));
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            write_line(
                "frame_switch.txt",
                &format!("{label} gui_ms={ms:.3} {}", snap.to_log_line()),
            );
            assert!(
                snap.remaining_mesh_gpu_dirty || snap.mesh_verts > 0 || app.cam.rest3d.is_some(),
                "{label}: session not synced"
            );
            snaps.push((label, snap));
        }

        let a = &snaps[0].1;
        let b = &snaps[1].1;
        let a2 = &snaps[2].1;
        assert_ne!(
            a.toolpath_id, b.toolpath_id,
            "A/B must activate different toolpaths"
        );
        assert_ne!(
            a.cut_frame_z, b.cut_frame_z,
            "A/B CutFrame Z must differ for multi_orient"
        );
        // World stock AABB of RestVolume3D is virgin stock — must stay fixed.
        assert_eq!(a.rest_bounds_min, b.rest_bounds_min);
        assert_eq!(a.rest_bounds_max, b.rest_bounds_max);
        assert_eq!(a.rest_bounds_min, a2.rest_bounds_min);
        assert_eq!(a.toolpath_id, a2.toolpath_id);
        assert_eq!(a.cut_frame_z, a2.cut_frame_z);
        assert!(app.cam.frame_switch_log.len() >= 5);
    }

    #[test]
    fn phase105_rest_world_fixed_across_frames() {
        let _ = std::fs::remove_file(out_dir().join("world_fixed.txt"));
        let mut app = load_multi_orient_app();
        let (idx_a, idx_b) = distinct_frame_op_indices(&app);

        app.cam.playback.progress = 1.0;
        let sa = app.select_operation_gui_by_index(idx_a).expect("A");
        let occ_a = sa.rest_occupied;
        let rm_a = sa.rest_removed_mm3;
        let bb_a = (sa.rest_bounds_min, sa.rest_bounds_max);

        app.cam.playback.progress = 1.0;
        let sb = app.select_operation_gui_by_index(idx_b).expect("B");
        let bb_b = (sb.rest_bounds_min, sb.rest_bounds_max);

        app.cam.playback.progress = 1.0;
        let sa2 = app.select_operation_gui_by_index(idx_a).expect("A2");

        write_line(
            "world_fixed.txt",
            &format!(
                "A occ={occ_a} rm={rm_a:.3} bb={:?} B occ={} rm={:.3} bb={:?} A2 occ={} rm={:.3}",
                bb_a,
                sb.rest_occupied,
                sb.rest_removed_mm3,
                bb_b,
                sa2.rest_occupied,
                sa2.rest_removed_mm3
            ),
        );
        assert_eq!(
            bb_a, bb_b,
            "RestVolume3D world AABB must not move with CutFrame"
        );
        assert_eq!(bb_a, (sa2.rest_bounds_min, sa2.rest_bounds_max));
        // Returning to A with same progress restores material state.
        assert_eq!(sa2.rest_occupied, occ_a);
        assert!((sa2.rest_removed_mm3 - rm_a).abs() < 1e-6);
    }

    #[test]
    fn phase105_synthetic_flatend_geometry() {
        let _ = std::fs::remove_file(out_dir().join("flatend_ref.txt"));
        for cell in [1.25_f64, 0.625] {
            let mut v = RestVolume3D::from_stock(&box_stock(), cell);
            let r = 5.0;
            let tip_z = 10.0;
            let flute = 10.0;
            // Straight + turn (same as demo flat_turn).
            let tp = Toolpath::new(
                ToolpathId(1),
                "flat_turn",
                vec![
                    ToolpathPoint::xyz(dvec3(10.0, 20.0, tip_z), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(20.0, 20.0, tip_z), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(20.0, 30.0, tip_z), MotionType::Feed),
                ],
            );
            let t0 = Instant::now();
            v.apply_toolpath_append(&tp, 1.0, r, DVec3::Z, RemovalProfile::FlatEnd, flute);
            let carve_ms = t0.elapsed().as_secs_f64() * 1000.0;
            let mesh = v.to_render_mesh(MeshId(1));
            let stats = v.mesh_topology_stats(&mesh);
            // U4: FlatEnd cuts from the tip along +axis: the corridor is empty
            // above the tip (tip 10, flute 10 → z 10..20) and the floor at the
            // tip stays material.
            let floor_expect = tip_z;
            let mut carved_samples = 0usize;
            let mut floor_kept = 0usize;
            for x in [10.0_f64, 15.0, 20.0] {
                for y in [20.0_f64, 25.0, 30.0] {
                    // Only near path corridor.
                    let on_leg1 = (y - 20.0).abs() < r * 0.5 && (10.0..=20.0).contains(&x);
                    let on_leg2 = (x - 20.0).abs() < r * 0.5 && (20.0..=30.0).contains(&y);
                    if !(on_leg1 || on_leg2) {
                        continue;
                    }
                    if let Some((ix, iy, iz)) = v.world_to_cell(dvec3(x, y, tip_z + 1.0)) {
                        if !v.is_occupied(ix, iy, iz) {
                            carved_samples += 1;
                        }
                    }
                    if let Some((ix, iy, iz)) = v.world_to_cell(dvec3(x, y, tip_z - 1.0)) {
                        if v.is_occupied(ix, iy, iz) {
                            floor_kept += 1;
                        }
                    }
                    let _ = floor_expect;
                }
            }
            write_line(
                "flatend_ref.txt",
                &format!(
                    "cell={cell} r={r} tip_z={tip_z} flute={flute} removed={:.1} carve_ms={carve_ms:.2} \
                     verts={} tris={} non_manifold={} carved_cells={} corridor_empty={carved_samples}",
                    v.removed_volume_mm3(),
                    mesh.vertices.len(),
                    stats.triangles,
                    stats.non_manifold_edges,
                    v.carved_cells
                ),
            );
            assert!(v.carved_cells > 0);
            assert_eq!(stats.degenerate_tris, 0);
            assert_eq!(stats.non_manifold_edges, 0);
            assert!(carved_samples > 0, "flat cavity not detectable in corridor");
            assert_eq!(
                floor_kept, carved_samples,
                "material below the tip must stay"
            );
            assert!(matches!(
                plan_mesh_gpu_upload(
                    mesh.vertices.len(),
                    mesh.indices.len(),
                    triangle_edge_lines(&mesh.indices).len()
                ),
                MeshGpuUploadPlan::Upload { .. }
            ));
        }
    }

    #[test]
    fn phase105_synthetic_ballnose_geometry() {
        let _ = std::fs::remove_file(out_dir().join("ballnose_ref.txt"));
        for cell in [1.25_f64, 0.625] {
            for (kind, tip, flute) in [
                ("hemi", dvec3(20.0, 20.0, 10.0), 5.0_f64),
                ("flute", dvec3(20.0, 20.0, 5.0), 12.0_f64),
            ] {
                let mut v = RestVolume3D::from_stock(&box_stock(), cell);
                let r = 5.0;
                let t0 = Instant::now();
                v.carve_ball_nose(tip, DVec3::Z, r, flute);
                let carve_ms = t0.elapsed().as_secs_f64() * 1000.0;
                let mesh = v.to_render_mesh(MeshId(2));
                let stats = v.mesh_topology_stats(&mesh);
                // Tip = south pole; sample inside hemisphere toward equator (+axis).
                let inside = tip + DVec3::Z * (r * 0.5);
                let empty = v
                    .world_to_cell(inside)
                    .map(|(ix, iy, iz)| !v.is_occupied(ix, iy, iz))
                    .unwrap_or(false);
                write_line(
                    "ballnose_ref.txt",
                    &format!(
                        "{kind} cell={cell} r={r} flute={flute} tip={tip:?} removed={:.1} \
                         carve_ms={carve_ms:.2} verts={} tris={} centre_empty={empty}",
                        v.removed_volume_mm3(),
                        mesh.vertices.len(),
                        stats.triangles
                    ),
                );
                assert!(empty, "{kind} cavity centre still occupied");
                assert_eq!(stats.non_manifold_edges, 0);
                assert!(v.carved_cells > 0);
            }
            // Lateral + turn
            let mut v = RestVolume3D::from_stock(&box_stock(), cell);
            let tp = Toolpath::new(
                ToolpathId(3),
                "ball_turn",
                vec![
                    ToolpathPoint::xyz(dvec3(14.0, 14.0, 8.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(20.0, 14.0, 8.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(20.0, 26.0, 8.0), MotionType::Feed),
                ],
            );
            v.apply_toolpath_append(&tp, 1.0, 5.0, DVec3::Z, RemovalProfile::BallNose, 12.0);
            write_line(
                "ballnose_ref.txt",
                &format!(
                    "turn cell={cell} removed={:.1} carved={}",
                    v.removed_volume_mm3(),
                    v.carved_cells
                ),
            );
            assert!(v.carved_cells > 0);
        }
    }

    #[test]
    fn phase105_session_demo_api() {
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        for (kind, cell) in [
            ("flat_turn", 1.25),
            ("ball_hemi", 0.625),
            ("ball_flute", 1.25),
        ] {
            let msg = cam
                .load_synthetic_rest_demo(&mut scene, kind, cell)
                .unwrap_or_else(|e| panic!("{kind}: {e}"));
            write_line("demo_api.txt", &format!("{kind} cell={cell} {msg}"));
            assert!(cam.remaining_mesh_gpu_dirty);
            assert!(cam.rest3d.as_ref().unwrap().carved_cells > 0);
        }
    }

    #[test]
    fn phase105_renderer_offscreen_lifecycle() {
        let _ = std::fs::remove_file(out_dir().join("renderer_offscreen.txt"));
        let Some((mut gpu, adapter)) = try_gpu() else {
            write_line(
                "renderer_offscreen.txt",
                "SKIPPED: no wgpu adapter — document as technical limit for this host",
            );
            return;
        };
        write_line("renderer_offscreen.txt", &format!("adapter {adapter}"));

        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        let mut camera = Camera::default();
        camera.target = dvec3(20.0, 20.0, 10.0);
        camera.look_along_feature(dvec3(20.0, 20.0, 8.0), dvec3(0.5, -0.5, 0.7), 50.0);

        let cases = [
            "empty",
            "valid",
            "valid_empty",
            "empty_valid",
            "valid_a_b",
            "forget_empty",
            "seek_push",
            "reset_push",
        ];
        for case in cases {
            match case {
                "empty" => {
                    scene.render_meshes.clear();
                    gpu.clear_meshes();
                }
                "valid" | "empty_valid" | "seek_push" | "reset_push" => {
                    let _ = cam.load_synthetic_rest_demo(&mut scene, "flat_turn", 2.5);
                    let mid = cam.remaining_mesh_id_public().unwrap();
                    gpu.forget_mesh(mid);
                    gpu.sync_meshes(&scene);
                }
                "valid_empty" => {
                    let _ = cam.load_synthetic_rest_demo(&mut scene, "flat_turn", 2.5);
                    let mid = cam.remaining_mesh_id_public().unwrap();
                    gpu.forget_mesh(mid);
                    gpu.sync_meshes(&scene);
                    if let Some(m) = scene.render_meshes.get_mut(&mid) {
                        m.vertices.clear();
                        m.indices.clear();
                    }
                    gpu.forget_mesh(mid);
                    gpu.sync_meshes(&scene);
                }
                "valid_a_b" => {
                    let _ = cam.load_synthetic_rest_demo(&mut scene, "flat_turn", 2.5);
                    let mid = cam.remaining_mesh_id_public().unwrap();
                    gpu.forget_mesh(mid);
                    gpu.sync_meshes(&scene);
                    let _ = cam.load_synthetic_rest_demo(&mut scene, "ball_flute", 2.5);
                    let mid = cam.remaining_mesh_id_public().unwrap();
                    gpu.forget_mesh(mid);
                    gpu.sync_meshes(&scene);
                }
                "forget_empty" => {
                    let _ = cam.load_synthetic_rest_demo(&mut scene, "flat_turn", 2.5);
                    let mid = cam.remaining_mesh_id_public().unwrap();
                    gpu.forget_mesh(mid);
                    gpu.sync_meshes(&scene);
                    gpu.forget_mesh(mid);
                    scene.render_meshes.remove(&mid);
                    gpu.sync_meshes(&scene);
                }
                _ => {}
            }
            let t0 = Instant::now();
            let draws = gpu.render_offscreen(
                &scene,
                &camera,
                DisplayMode::ShadedWithEdges,
                [320, 240],
                320.0 / 240.0,
                false,
            );
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            write_line(
                "renderer_offscreen.txt",
                &format!(
                    "{case} draws={draws} ms={ms:.3} gpu_meshes={} creates={} forgets={} skips={}",
                    gpu.gpu_mesh_count(),
                    gpu.mesh_buffer_creates,
                    gpu.mesh_buffer_forgets,
                    gpu.empty_uploads_skipped
                ),
            );
        }
    }

    #[test]
    fn phase105_perf_frame_switch() {
        let _ = std::fs::remove_file(out_dir().join("perf.txt"));
        let mut app = load_multi_orient_app();
        let (idx_a, idx_b) = distinct_frame_op_indices(&app);
        for (label, from, to) in [("A_to_B", idx_a, idx_b), ("B_to_A", idx_b, idx_a)] {
            let _ = app.select_operation_gui_by_index(from);
            let t0 = Instant::now();
            let _ = app.select_operation_gui_by_index(to);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            write_line(
                "perf.txt",
                &format!("{label} gui_select_rebuild_ms={ms:.3}"),
            );
        }
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        for (kind, cell) in [("flat_turn", 1.25), ("ball_flute", 1.25)] {
            let t0 = Instant::now();
            let _ = cam.load_synthetic_rest_demo(&mut scene, kind, cell);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            write_line("perf.txt", &format!("demo_{kind} cell={cell} ms={ms:.3}"));
        }
    }
}

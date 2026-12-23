//! Phase 10.4 — empty-mesh GPU upload plans, restmesh sync, synthetic refs.

#[cfg(test)]
mod tests {
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::renderer::mesh::triangle_edge_lines;
    use crate::renderer::{MeshGpuUploadPlan, plan_mesh_gpu_upload};
    use crate::scene::object_id::{MeshId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase10_4")
    }

    fn write_line(name: &str, line: &str) {
        let _ = std::fs::create_dir_all(out_dir());
        use std::io::Write;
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

    #[test]
    fn phase104_upload_plan_empty_and_valid() {
        let _ = std::fs::remove_file(out_dir().join("upload_plan.txt"));
        let cases = [
            (0usize, 0usize, 0usize, MeshGpuUploadPlan::SkipEmpty),
            (10, 0, 0, MeshGpuUploadPlan::SkipEmpty),
            (0, 12, 24, MeshGpuUploadPlan::SkipEmpty),
            (
                4,
                6,
                12,
                MeshGpuUploadPlan::Upload {
                    index_count: 6,
                    line_count: 12,
                },
            ),
        ];
        for (v, i, l, expect) in cases {
            let got = plan_mesh_gpu_upload(v, i, l);
            write_line(
                "upload_plan.txt",
                &format!("v={v} i={i} l={l} plan={got:?} expect={expect:?}"),
            );
            assert_eq!(got, expect);
        }
    }

    #[test]
    fn phase104_valid_to_empty_to_valid_plan() {
        // Transition semantics used by sync_meshes: empty → SkipEmpty (drop GPU);
        // non-empty → Upload (create after forget).
        let valid = plan_mesh_gpu_upload(8, 12, triangle_edge_lines(&[0, 1, 2, 0, 2, 3]).len());
        assert!(matches!(valid, MeshGpuUploadPlan::Upload { .. }));
        let empty = plan_mesh_gpu_upload(0, 0, 0);
        assert_eq!(empty, MeshGpuUploadPlan::SkipEmpty);
        let again = plan_mesh_gpu_upload(8, 12, 18);
        assert!(matches!(again, MeshGpuUploadPlan::Upload { .. }));
    }

    #[test]
    fn phase104_restmesh_seek_reset_dirty() {
        let _ = std::fs::remove_file(out_dir().join("seek_sync.txt"));
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        cam.stock = Some(box_stock());
        cam.rest3d_max_cell_mm = 2.5;
        cam.remaining_mesh_from_rest3d = true;
        cam.show_remaining_mesh = true;

        let tp = Toolpath::new(
            ToolpathId(1),
            "sweep",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 20.0, 10.0), MotionType::Feed),
            ],
        );

        for (label, progress) in [
            ("seek0", 0.0),
            ("seek05", 0.5),
            ("seek1", 1.0),
            ("reset", 0.0),
        ] {
            // Simulate seek rebuild: virgin stock + carve up to progress (same as rebuild_rest3d).
            let mut vol = RestVolume3D::from_stock(cam.stock.as_ref().unwrap(), 2.5);
            vol.apply_toolpath_append(&tp, progress, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 10.0);
            cam.rest3d = Some(vol);
            let t0 = Instant::now();
            assert!(cam.push_remaining_mesh(&mut scene));
            let mesh_ms = t0.elapsed().as_secs_f64() * 1000.0;
            assert!(cam.remaining_mesh_gpu_dirty);
            let mid = cam.remaining_mesh_id_public().unwrap();
            let mesh = scene.render_meshes.get(&mid).unwrap();
            let plan = plan_mesh_gpu_upload(
                mesh.vertices.len(),
                mesh.indices.len(),
                triangle_edge_lines(&mesh.indices).len(),
            );
            let removed = cam.rest3d.as_ref().unwrap().removed_volume_mm3();
            write_line(
                "seek_sync.txt",
                &format!(
                    "{label} progress={progress} verts={} idx={} removed={removed:.1} mesh_ms={mesh_ms:.2} plan={plan:?} dirty={}",
                    mesh.vertices.len(),
                    mesh.indices.len(),
                    cam.remaining_mesh_gpu_dirty
                ),
            );
            assert!(
                matches!(plan, MeshGpuUploadPlan::Upload { .. }),
                "{label} unexpected empty restmesh"
            );
            cam.remaining_mesh_gpu_dirty = false;
        }
    }

    #[test]
    fn phase104_synthetic_flat_ball_refs() {
        let _ = std::fs::remove_file(out_dir().join("synthetic_ref.txt"));
        for cell in [1.25_f64, 0.625] {
            for (kind, carve) in [
                ("flat", 0i32),
                ("ball_hemi", 1),
                ("ball_flute", 2),
                ("flat_turn", 3),
                ("ball_turn", 4),
            ] {
                let mut v = RestVolume3D::from_stock(&box_stock(), cell);
                let t0 = Instant::now();
                match carve {
                    0 => {
                        v.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
                    }
                    1 => {
                        v.carve_ball_nose(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 5.0);
                    }
                    2 => {
                        v.carve_ball_nose(dvec3(20.0, 20.0, 5.0), DVec3::Z, 5.0, 12.0);
                    }
                    3 => {
                        let tp = Toolpath::new(
                            ToolpathId(1),
                            "t",
                            vec![
                                ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Feed),
                                ToolpathPoint::xyz(dvec3(20.0, 20.0, 10.0), MotionType::Feed),
                                ToolpathPoint::xyz(dvec3(20.0, 30.0, 10.0), MotionType::Feed),
                            ],
                        );
                        v.apply_toolpath_append(
                            &tp,
                            1.0,
                            5.0,
                            DVec3::Z,
                            RemovalProfile::FlatEnd,
                            10.0,
                        );
                    }
                    _ => {
                        let tp = Toolpath::new(
                            ToolpathId(2),
                            "b",
                            vec![
                                ToolpathPoint::xyz(dvec3(14.0, 14.0, 8.0), MotionType::Feed),
                                ToolpathPoint::xyz(dvec3(20.0, 14.0, 8.0), MotionType::Feed),
                                ToolpathPoint::xyz(dvec3(20.0, 26.0, 8.0), MotionType::Feed),
                            ],
                        );
                        v.apply_toolpath_append(
                            &tp,
                            1.0,
                            5.0,
                            DVec3::Z,
                            RemovalProfile::BallNose,
                            12.0,
                        );
                    }
                }
                let carve_ms = t0.elapsed().as_secs_f64() * 1000.0;
                let t1 = Instant::now();
                let mesh = v.to_render_mesh(MeshId(1));
                let mesh_ms = t1.elapsed().as_secs_f64() * 1000.0;
                let stats = v.mesh_topology_stats(&mesh);
                let plan = plan_mesh_gpu_upload(
                    mesh.vertices.len(),
                    mesh.indices.len(),
                    triangle_edge_lines(&mesh.indices).len(),
                );
                write_line(
                    "synthetic_ref.txt",
                    &format!(
                        "{kind} cell={cell} removed={:.1} carve_ms={carve_ms:.2} mesh_ms={mesh_ms:.2} \
                         verts={} tris={} plan={:?} non_manifold={}",
                        v.removed_volume_mm3(),
                        mesh.vertices.len(),
                        stats.triangles,
                        plan,
                        stats.non_manifold_edges
                    ),
                );
                assert_eq!(stats.degenerate_tris, 0);
                assert_eq!(stats.non_manifold_edges, 0);
                assert!(matches!(plan, MeshGpuUploadPlan::Upload { .. }));
                assert!(v.carved_cells > 0);
            }
        }
    }

    #[test]
    fn phase104_session_synthetic_demo_api() {
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        let msg = cam
            .load_synthetic_rest_demo(&mut scene, "ball_flute", 1.25)
            .expect("demo");
        assert!(msg.contains("BallNose"));
        assert!(cam.rest3d.is_some());
        assert!(cam.remaining_mesh_gpu_dirty);
        let mid = cam.remaining_mesh_id_public().unwrap();
        let mesh = scene.render_meshes.get(&mid).unwrap();
        assert!(!mesh.vertices.is_empty());
        assert!(!mesh.indices.is_empty());
    }

    #[test]
    fn phase104_wgpu_device_optional() {
        // Real GPU buffer create: only if a wgpu adapter is available.
        let _ = std::fs::remove_file(out_dir().join("wgpu_device.txt"));
        assert_eq!(plan_mesh_gpu_upload(0, 0, 0), MeshGpuUploadPlan::SkipEmpty);
        let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor {
            backends: wgpu::Backends::PRIMARY,
            ..Default::default()
        });
        let Some(adapter) =
            pollster_block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::LowPower,
                compatible_surface: None,
                force_fallback_adapter: true,
            }))
        else {
            write_line(
                "wgpu_device.txt",
                "GPU_TEST skipped: no adapter — CPU upload-plan tests only",
            );
            return;
        };
        let Ok((device, _queue)) = pollster_block_on(adapter.request_device(
            &wgpu::DeviceDescriptor {
                label: Some("phase104"),
                required_features: wgpu::Features::empty(),
                required_limits: wgpu::Limits::downlevel_defaults(),
                memory_hints: Default::default(),
            },
            None,
        )) else {
            write_line(
                "wgpu_device.txt",
                "GPU_TEST skipped: request_device failed — CPU upload-plan tests only",
            );
            return;
        };
        use wgpu::util::DeviceExt;
        let data: [u32; 3] = [0, 1, 2];
        let buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("t"),
            contents: bytemuck::cast_slice(&data),
            usage: wgpu::BufferUsages::INDEX,
        });
        assert!(buf.size() > 0);
        // Creating with empty contents would yield size 0 — we must never do that.
        write_line(
            "wgpu_device.txt",
            &format!(
                "GPU_TEST ok backend={:?} empty_plan=SkipEmpty non_empty_buf_size={}",
                adapter.get_info().backend,
                buf.size()
            ),
        );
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
        for _ in 0..20_000 {
            match fut.as_mut().poll(&mut cx) {
                Poll::Ready(v) => return v,
                Poll::Pending => std::thread::sleep(std::time::Duration::from_millis(1)),
            }
        }
        panic!("future did not complete");
    }
}

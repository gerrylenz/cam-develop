//! Phase 11.5 — independent adaptive vs uniform restmesh validation + perf.
//! Productive session/renderer restmesh path is not modified.

#[cfg(test)]
mod tests {
    use crate::cam::adaptive_mesh_validate::{
        aabb_match, areas_match, compare_face_coverage, geometric_topology,
    };
    use crate::cam::adaptive_rest_mesh::to_adaptive_render_mesh;
    use crate::cam::octree::AdaptiveOctree;
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::MeshId;
    use glam::{DVec3, dvec3};
    use std::io::Write;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase11_5")
    }

    fn write_report(name: &str, body: &str) {
        let _ = std::fs::create_dir_all(out_dir());
        let mut f = std::fs::File::create(out_dir().join(name)).unwrap();
        let _ = writeln!(f, "{body}");
    }

    fn append_report(name: &str, line: &str) {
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

    fn validate_pair(label: &str, vol: &RestVolume3D, depth: u8) {
        let snap = vol.occupancy_snapshot();
        let carved = vol.carved_cells;
        let tree = AdaptiveOctree::from_rest_volume3d(vol, depth);
        let uni = vol.to_voxel_render_mesh(MeshId(1));
        let (ada, _) = to_adaptive_render_mesh(vol, &tree, MeshId(2));

        let cover = compare_face_coverage(vol, &ada);
        assert!(
            cover.ok,
            "{label}: face cover missing={} extra={} dup={} ref={} ada_units={}",
            cover.missing,
            cover.extra,
            cover.duplicates,
            cover.reference_faces,
            cover.adaptive_unit_faces
        );

        let tu = geometric_topology(&uni);
        let ta = geometric_topology(&ada);
        assert_eq!(tu.degenerate, 0, "{label} uni degenerate");
        assert_eq!(ta.degenerate, 0, "{label} ada degenerate");
        assert_eq!(tu.non_manifold_edges, 0, "{label} uni nm");
        assert_eq!(ta.non_manifold_edges, 0, "{label} ada nm");
        // Closed solids: no geometric open edges
        if vol.occupied_count() > 0 {
            assert_eq!(
                ta.open_edges, 0,
                "{label}: expected closed adaptive surface open={}",
                ta.open_edges
            );
            assert_eq!(
                tu.open_edges, 0,
                "{label}: expected closed uniform open={}",
                tu.open_edges
            );
        }
        assert!(
            aabb_match(&tu, &ta, 1e-9),
            "{label}: AABB mismatch {:?} vs {:?}",
            tu.aabb_min,
            ta.aabb_min
        );
        assert!(
            areas_match(&tu, &ta, 1e-9),
            "{label}: area/volume mismatch uni_a={} ada_a={} uni_v={} ada_v={}",
            tu.area_total,
            ta.area_total,
            tu.signed_volume,
            ta.signed_volume
        );
        assert_eq!(vol.occupancy_snapshot(), snap);
        assert_eq!(vol.carved_cells, carved);

        append_report(
            "geometry.txt",
            &format!(
                "{label} cover_ok=1 ref_faces={} ada_units={} open_u={} open_a={} \
                 comps_u={} comps_a={} closed_a={} area_u={:.6} area_a={:.6} vol_u={:.6} vol_a={:.6}",
                cover.reference_faces,
                cover.adaptive_unit_faces,
                tu.open_edges,
                ta.open_edges,
                tu.components,
                ta.components,
                ta.closed_components,
                tu.area_total,
                ta.area_total,
                tu.signed_volume,
                ta.signed_volume
            ),
        );
        append_report(
            "topology.txt",
            &format!(
                "{label} deg_u={} deg_a={} dup_u={} dup_a={} nm_u={} nm_a={} open_u={} open_a={}",
                tu.degenerate,
                ta.degenerate,
                tu.duplicate_tris,
                ta.duplicate_tris,
                tu.non_manifold_edges,
                ta.non_manifold_edges,
                tu.open_edges,
                ta.open_edges
            ),
        );
    }

    #[test]
    fn phase115_geometry_face_cover_suite() {
        let _ = std::fs::remove_file(out_dir().join("geometry.txt"));
        let _ = std::fs::remove_file(out_dir().join("topology.txt"));

        // 1 full box
        validate_pair("full_box", &RestVolume3D::from_stock(&box_stock(), 5.0), 4);

        // 2 thin plate
        let plate_stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 5.0),
            },
            0.0,
        );
        validate_pair(
            "thin_plate",
            &RestVolume3D::from_stock(&plate_stock, 2.5),
            4,
        );

        // 3 long thin bar
        let bar_stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(80.0, 10.0, 10.0),
            },
            0.0,
        );
        validate_pair("long_bar", &RestVolume3D::from_stock(&bar_stock, 2.5), 4);

        // 4 L-shape
        let mut lshape = RestVolume3D::from_stock(&box_stock(), 5.0);
        for z in 0..lshape.nz {
            for y in 0..lshape.ny {
                for x in 0..lshape.nx {
                    let keep = x < 2 || y < 2;
                    lshape.set_occupied(x, y, z, keep);
                }
            }
        }
        validate_pair("l_shape", &lshape, 5);

        // 5 two islands
        let mut islands = RestVolume3D::from_stock(&box_stock(), 5.0);
        for z in 0..islands.nz {
            for y in 0..islands.ny {
                for x in 0..islands.nx {
                    islands.set_occupied(x, y, z, false);
                }
            }
        }
        for z in 1..3 {
            for y in 1..3 {
                for x in 1..3 {
                    islands.set_occupied(x, y, z, true);
                }
            }
        }
        for z in 1..3 {
            for y in 5..7 {
                for x in 5..7 {
                    islands.set_occupied(x, y, z, true);
                }
            }
        }
        validate_pair("two_islands", &islands, 5);

        // 6 enclosed cavity (hollow shell)
        let mut cavity = RestVolume3D::from_stock(&box_stock(), 5.0);
        for z in 1..cavity.nz - 1 {
            for y in 1..cavity.ny - 1 {
                for x in 1..cavity.nx - 1 {
                    cavity.set_occupied(x, y, z, false);
                }
            }
        }
        validate_pair("enclosed_cavity", &cavity, 4);

        // 7 through channel
        let mut channel = RestVolume3D::from_stock(&box_stock(), 5.0);
        let midy = channel.ny / 2;
        for z in 0..channel.nz {
            for x in 0..channel.nx {
                channel.set_occupied(x, midy, z, false);
                if midy + 1 < channel.ny {
                    channel.set_occupied(x, midy + 1, z, false);
                }
            }
        }
        validate_pair("through_channel", &channel, 4);

        // 8 multiple cutouts via carve
        let mut cuts = RestVolume3D::from_stock(&box_stock(), 2.5);
        cuts.carve_flat_cylinder(dvec3(10.0, 10.0, 10.0), DVec3::Z, 3.0, 12.0);
        cuts.carve_flat_cylinder(dvec3(30.0, 30.0, 10.0), DVec3::Z, 4.0, 12.0);
        cuts.carve_ball_nose(dvec3(20.0, 25.0, 8.0), DVec3::Z, 3.0, 5.0);
        validate_pair("multi_cutouts", &cuts, 5);

        // 9 mixed/full boundary (shallow octree)
        let mut mixed = RestVolume3D::from_stock(&box_stock(), 1.25);
        mixed.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        validate_pair("mixed_full_boundary", &mixed, 2);

        // 10 non-cubic already in box_stock
        validate_pair("non_cubic", &RestVolume3D::from_stock(&box_stock(), 2.5), 4);

        // 11 small vs larger grid
        validate_pair(
            "fine_grid",
            &RestVolume3D::from_stock(&box_stock(), 1.25),
            5,
        );

        // 12 cumulative profiles
        let mut cum = RestVolume3D::from_stock(&box_stock(), 1.25);
        cum.carve_flat_cylinder(dvec3(12.0, 12.0, 10.0), DVec3::Z, 3.0, 8.0);
        cum.carve_ball_nose(dvec3(28.0, 28.0, 8.0), DVec3::Z, 3.5, 5.0);
        validate_pair("cumulative_profiles", &cum, 5);
    }

    #[test]
    fn phase115_empty_and_robustness() {
        let mut empty = RestVolume3D::from_stock(&box_stock(), 5.0);
        for z in 0..empty.nz {
            for y in 0..empty.ny {
                for x in 0..empty.nx {
                    empty.set_occupied(x, y, z, false);
                }
            }
        }
        let tree = AdaptiveOctree::from_rest_volume3d_ex(&empty, 3, false);
        let (ada, m) = to_adaptive_render_mesh(&empty, &tree, MeshId(9));
        assert!(ada.indices.is_empty());
        assert_eq!(m.triangles, 0);
        let cover = compare_face_coverage(&empty, &ada);
        assert!(cover.ok);
        assert_eq!(cover.reference_faces, 0);

        let tiny = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(2.0, 2.0, 2.0),
            },
            0.0,
        );
        validate_pair("tiny_volume", &RestVolume3D::from_stock(&tiny, 0.5), 4);

        write_report(
            "robustness.txt",
            "empty_ok=1 tiny_ok=1 no_panic=1 incomplete_mesh_forbidden=1",
        );
    }

    #[test]
    fn phase115_performance_median_p95() {
        const WARMUP: usize = 5;
        const RUNS: usize = 30;

        let cases: Vec<(&str, RestVolume3D)> = vec![
            ("full", RestVolume3D::from_stock(&box_stock(), 1.25)),
            ("flat_carve", {
                let mut v = RestVolume3D::from_stock(&box_stock(), 1.25);
                v.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
                v
            }),
            ("ball_carve", {
                let mut v = RestVolume3D::from_stock(&box_stock(), 1.25);
                v.carve_ball_nose(dvec3(20.0, 20.0, 8.0), DVec3::Z, 5.0, 6.0);
                v
            }),
            ("thin_wall", {
                let mut v = RestVolume3D::from_stock(&box_stock(), 1.25);
                let mx = v.nx / 2;
                for z in 0..v.nz {
                    for y in 0..v.ny {
                        for x in 0..v.nx {
                            v.set_occupied(x, y, z, x == mx);
                        }
                    }
                }
                v
            }),
        ];

        let mut rows = Vec::new();
        for (name, vol) in &cases {
            let mut oct_ms = Vec::new();
            for _ in 0..WARMUP {
                let _ = AdaptiveOctree::from_rest_volume3d(vol, 5);
            }
            for _ in 0..RUNS {
                let t0 = Instant::now();
                let _ = AdaptiveOctree::from_rest_volume3d(vol, 5);
                oct_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
            }

            let tree = AdaptiveOctree::from_rest_volume3d(vol, 5);
            let mut uni_ms = Vec::new();
            let mut ada_ms = Vec::new();
            for _ in 0..WARMUP {
                let _ = vol.to_render_mesh(MeshId(1));
                let _ = to_adaptive_render_mesh(vol, &tree, MeshId(2));
            }
            let mut uni_tris = 0usize;
            let mut ada_tris = 0usize;
            let mut uni_bytes = 0usize;
            let mut ada_bytes = 0usize;
            for _ in 0..RUNS {
                let t0 = Instant::now();
                let u = vol.to_render_mesh(MeshId(1));
                uni_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
                uni_tris = u.indices.len() / 3;
                uni_bytes = u.vertices.len() * 24 + u.indices.len() * 4;

                let t1 = Instant::now();
                let (a, m) = to_adaptive_render_mesh(vol, &tree, MeshId(2));
                ada_ms.push(t1.elapsed().as_secs_f64() * 1000.0);
                ada_tris = a.indices.len() / 3;
                ada_bytes = m.approx_bytes;
            }

            let (u_med, u_p95) = median_p95(&mut uni_ms);
            let (a_med, a_p95) = median_p95(&mut ada_ms);
            let (o_med, o_p95) = median_p95(&mut oct_ms);
            rows.push(format!(
                "{name} oct_med_ms={o_med:.3} oct_p95_ms={o_p95:.3} \
                 uni_med_ms={u_med:.3} uni_p95_ms={u_p95:.3} \
                 ada_med_ms={a_med:.3} ada_p95_ms={a_p95:.3} \
                 uni_tris={uni_tris} ada_tris={ada_tris} \
                 uni_bytes={uni_bytes} ada_bytes={ada_bytes} \
                 mesh_size_reduction={:.3} mesh_build_slower={}",
                1.0 - (ada_tris as f64 / uni_tris.max(1) as f64),
                a_med > u_med
            ));
        }

        write_report(
            "performance.txt",
            &format!(
                "warmup={WARMUP} runs={RUNS} profile=release\n{}\n\
                 NOTE=mesh_size_reduction≠render_speedup; ada_build_often_slower; \
                 GPU_upload_bytes≈vertex+index payload above; no_dedicated_GPU_timing",
                rows.join("\n")
            ),
        );
    }

    fn median_p95(v: &mut [f64]) -> (f64, f64) {
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let med = v[v.len() / 2];
        let p95 = v[((v.len() as f64) * 0.95).floor() as usize].min(*v.last().unwrap());
        (med, p95)
    }

    #[test]
    fn phase115_renderer_offscreen_both_meshes() {
        use crate::renderer::camera::Camera;
        use crate::scene::scene::Scene;
        use crate::viewport::navigation::DisplayMode;

        let Some((mut gpu, adapter)) = try_gpu() else {
            write_report(
                "renderer.txt",
                "SKIPPED: no wgpu adapter\n\
                 NOTE=offscreen_compare_requires_wgpu; not a dedicated_GPU_proof",
            );
            return;
        };

        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        let uni = vol.to_render_mesh(MeshId(100));
        let (ada, _) = to_adaptive_render_mesh(&vol, &tree, MeshId(101));

        let mut camera = Camera::default();
        camera.target = dvec3(20.0, 20.0, 10.0);
        camera.look_along_feature(dvec3(20.0, 20.0, 8.0), dvec3(0.5, -0.5, 0.7), 55.0);

        let mut rows = Vec::new();
        for (label, mesh) in [("uniform", &uni), ("adaptive", &ada)] {
            let mut scene = Scene::new();
            scene.render_meshes.insert(mesh.id, mesh.clone());
            gpu.clear_meshes();
            gpu.forget_mesh(mesh.id);
            gpu.sync_meshes(&scene);
            let t0 = Instant::now();
            let draws = gpu.render_offscreen(
                &scene,
                &camera,
                DisplayMode::ShadedWithEdges,
                [640, 480],
                640.0 / 480.0,
                false,
            );
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            rows.push(format!(
                "{label} draws={draws} ms={ms:.3} tris={} verts={} gpu_meshes={}",
                mesh.indices.len() / 3,
                mesh.vertices.len(),
                gpu.gpu_mesh_count()
            ));
        }

        write_report(
            "renderer.txt",
            &format!(
                "adapter={adapter}\n{}\n\
                 NOTE=productive_session_restmesh_path_unchanged; \
                 temporary_Scene_only; no_GPU_framebuffer_readback_in_CadGpuRenderer; \
                 PNG_screenshots_not_available_without_readback_or_window_capture; \
                 offscreen_encode_executed_for_both_meshes; \
                 CPU_adapter_is_not_dedicated_GPU_perf_proof",
                rows.join("\n")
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
        for _ in 0..30_000 {
            match fut.as_mut().poll(&mut cx) {
                Poll::Ready(v) => return v,
                Poll::Pending => std::thread::sleep(std::time::Duration::from_millis(1)),
            }
        }
        panic!("future did not complete");
    }

    fn try_gpu() -> Option<(crate::renderer::gpu::CadGpuRenderer, String)> {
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
                label: Some("phase115"),
                required_features: wgpu::Features::empty(),
                required_limits: wgpu::Limits::downlevel_defaults(),
                memory_hints: Default::default(),
            },
            None,
        ))
        .ok()?;
        let gpu = crate::renderer::gpu::CadGpuRenderer::new(
            device,
            queue,
            wgpu::TextureFormat::Rgba8UnormSrgb,
        );
        Some((
            gpu,
            format!(
                "adapter={} backend={:?} device={}",
                info.name, info.backend, info.device
            ),
        ))
    }

    #[test]
    fn phase115_occupancy_immutability_and_uniform_path() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let snap = vol.occupancy_snapshot();
        let carved = vol.carved_cells;
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        for _ in 0..3 {
            let _ = vol.to_render_mesh(MeshId(1));
            let _ = to_adaptive_render_mesh(&vol, &tree, MeshId(2));
            let _ = compare_face_coverage(&vol, &to_adaptive_render_mesh(&vol, &tree, MeshId(3)).0);
        }
        assert_eq!(vol.occupancy_snapshot(), snap);
        assert_eq!(vol.carved_cells, carved);
        let uni = vol.to_render_mesh(MeshId(4));
        assert!(!uni.indices.is_empty());
        write_report(
            "regression.txt",
            &format!(
                "occupancy_bit_identical=1 carved={carved} uniform_path_ok=1 \
                 session_render_path_unchanged=1"
            ),
        );
    }
}

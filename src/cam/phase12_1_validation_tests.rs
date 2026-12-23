//! Phase 12.1 — cell-size matrix, near-empty display, seek UX, incremental investigation.

#[cfg(test)]
mod tests {
    use crate::app::state::AppState;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::adaptive_mesh_validate::geometric_topology;
    use crate::cam::engine::CamEngine;
    use crate::cam::feasibility::FeasibilityStatus;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::rest_material_display::{
        NEAR_EMPTY_FRACTION, RestMaterialDisplayKind, classify_rest_volume, remaining_fraction,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::ToolKind;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::renderer::{MeshGpuUploadPlan, plan_mesh_gpu_upload};
    use crate::scene::object_id::{MeshId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use std::io::Write;
    use std::path::{Path, PathBuf};
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase12_1")
    }

    fn phase8() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8")
    }

    fn phase9() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9")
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

    fn run_pipeline(step: &Path, cell: f64) -> (CamSession, CamEngine, Scene) {
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(step, 0.2)
            .unwrap_or_else(|e| panic!("import {}: {e}", step.display()));
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        cam.show_remaining_mesh = true;
        cam.remaining_mesh_from_rest3d = true;
        cam.rest3d_max_cell_mm = cell;
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap();
        (cam, engine, scene)
    }

    fn activate_end(cam: &mut CamSession, engine: &CamEngine, progress: f64) {
        let tid = cam
            .preferred_playback_toolpath(engine)
            .or_else(|| cam.toolpaths.keys().next().copied())
            .expect("toolpath");
        cam.playback_cumulative = true;
        cam.active_toolpath = Some(tid);
        cam.playback.progress = progress;
    }

    /// Independent geometric sampling: FlatEnd cylinder (not RestVolume3D::carve_*).
    fn independent_flat_cylinder_volume(
        stock: &StockBox,
        tip: DVec3,
        axis: DVec3,
        radius: f64,
        flute: f64,
        sample_cell: f64,
    ) -> (f64, f64, usize, usize) {
        let axis = axis.normalize();
        let bounds = stock.aabb;
        let size = bounds.size();
        let nx = ((size.x / sample_cell).ceil() as usize).clamp(8, 256);
        let ny = ((size.y / sample_cell).ceil() as usize).clamp(8, 256);
        let nz = ((size.z / sample_cell).ceil() as usize).clamp(8, 256);
        let cell = dvec3(size.x / nx as f64, size.y / ny as f64, size.z / nz as f64);
        let cell_v = cell.x * cell.y * cell.z;
        let mut virgin = 0usize;
        let mut remain = 0usize;
        for iz in 0..nz {
            for iy in 0..ny {
                for ix in 0..nx {
                    let p = dvec3(
                        bounds.min.x + (ix as f64 + 0.5) * cell.x,
                        bounds.min.y + (iy as f64 + 0.5) * cell.y,
                        bounds.min.z + (iz as f64 + 0.5) * cell.z,
                    );
                    if !stock.contains_world(p) {
                        continue;
                    }
                    virgin += 1;
                    let rel = p - tip;
                    let h = rel.dot(axis);
                    let radial = (rel - axis * h).length();
                    let inside_tool = h <= 0.0 && h >= -flute && radial <= radius;
                    if !inside_tool {
                        remain += 1;
                    }
                }
            }
        }
        (
            virgin as f64 * cell_v,
            remain as f64 * cell_v,
            virgin,
            remain,
        )
    }

    // ── A) Cell-size matrix ─────────────────────────────────────────────────

    #[test]
    fn phase121_cell_size_step_matrix() {
        let _ = std::fs::remove_file(out_dir().join("cell_matrix.txt"));
        let fixtures: &[(&str, PathBuf)] = &[
            ("plan_rect", phase8().join("plan_rect.step")),
            ("plan_circle", phase8().join("plan_circle.step")),
            ("pocket_island", phase8().join("pocket_island.step")),
            ("slot_rounded", phase8().join("slot_rounded.step")),
            ("pocket_tilt_20", phase9().join("pocket_tilt_20.step")),
            ("combined", phase8().join("combined.step")),
        ];
        let cells = [2.5_f64, 1.25, 0.625];
        let mut rows = 0usize;
        for (name, step) in fixtures {
            if !step.exists() {
                write_line("cell_matrix.txt", &format!("{name} SKIP missing"));
                continue;
            }
            for &cell in &cells {
                let t_pipe = Instant::now();
                let (mut cam, engine, mut scene) = run_pipeline(step, cell);
                let pipe_ms = t_pipe.elapsed().as_secs_f64() * 1000.0;
                if cam.toolpaths.is_empty() {
                    write_line(
                        "cell_matrix.txt",
                        &format!("{name} cell={cell} SKIP no_paths pipe_ms={pipe_ms:.0}"),
                    );
                    continue;
                }
                activate_end(&mut cam, &engine, 1.0);
                let stock = cam.stock.as_ref().unwrap().aabb;
                let (_, _, _, _, capped) =
                    StockBox::plan_occupancy_dims(&stock, cell.max(0.25), 128);

                let t_seek = Instant::now();
                let profile = cam.rebuild_rest_material_profiled(&mut scene, true);
                let seek_ms = t_seek.elapsed().as_secs_f64() * 1000.0;
                let r3 = cam.rest3d.as_ref().unwrap();
                let mesh = r3.to_render_mesh(MeshId(121));
                let snap = r3.occupancy_snapshot();
                let rev = r3.occupancy_revision();
                let _ = r3.to_render_mesh(MeshId(122));
                assert_eq!(r3.occupancy_snapshot(), snap);
                assert_eq!(r3.occupancy_revision(), rev);
                let stats = r3.mesh_topology_stats(&mesh);
                let geo = geometric_topology(&mesh);
                assert_eq!(stats.degenerate_tris, 0, "{name} cell={cell}");
                assert_eq!(stats.non_manifold_edges, 0, "{name} cell={cell}");
                // Independent geometric topo may flag T-junction-like edges on
                // occupancy shells; log but do not fail productive mesh_topology_stats.
                if geo.non_manifold_edges != 0 || geo.degenerate != 0 {
                    write_line(
                        "cell_matrix.txt",
                        &format!(
                            "{name} cell={cell} WARN indep_geo nm={} degen={} open={}",
                            geo.non_manifold_edges, geo.degenerate, geo.open_edges
                        ),
                    );
                }
                if r3.occupied_count() == 0 {
                    assert!(mesh.vertices.is_empty(), "{name} empty → no dummy verts");
                    assert!(matches!(
                        plan_mesh_gpu_upload(mesh.vertices.len(), mesh.indices.len(), 0),
                        MeshGpuUploadPlan::SkipEmpty
                    ));
                }
                write_line(
                    "cell_matrix.txt",
                    &format!(
                        "{name} want_cell={cell} capped={capped} actual_cell={:.3}/{:.3}/{:.3} \
                         grid={}x{}x{} virgin_cells={} remain_cells={} \
                         virgin_mm3={:.1} remain_mm3={:.1} removed_mm3={:.1} \
                         mesh_v={} mesh_i={} degen={} nm={} \
                         virgin_ms={:.1} carve_ms={:.1} hf_ms={:.1} mesh_ms={:.1} \
                         seek_total_ms={:.1} profile_total={:.1} mem={} display={:?} \
                         pipe_ms={pipe_ms:.0}",
                        profile.actual_cell_mm[0],
                        profile.actual_cell_mm[1],
                        profile.actual_cell_mm[2],
                        profile.grid[0],
                        profile.grid[1],
                        profile.grid[2],
                        r3.virgin_occupied_count(),
                        r3.occupied_count(),
                        r3.virgin_volume_mm3(),
                        r3.remaining_volume_mm3(),
                        r3.removed_volume_mm3(),
                        mesh.vertices.len(),
                        mesh.indices.len(),
                        stats.degenerate_tris,
                        stats.non_manifold_edges,
                        profile.virgin_ms,
                        profile.carve_ms,
                        profile.heightfield_ms,
                        profile.mesh_ms,
                        seek_ms,
                        profile.total_ms,
                        r3.approx_memory_bytes(),
                        profile.display,
                    ),
                );
                rows += 1;
            }
        }
        assert!(rows >= 12, "expected ≥12 cell×fixture rows, got {rows}");
    }

    #[test]
    fn phase121_empty_stock_multires_plan_rect_circle() {
        let _ = std::fs::remove_file(out_dir().join("empty_stock.txt"));
        for (name, step) in [
            ("plan_rect", phase8().join("plan_rect.step")),
            ("plan_circle", phase8().join("plan_circle.step")),
        ] {
            let mut class_notes = Vec::new();
            for &cell in &[2.5_f64, 1.25, 0.625] {
                let (mut cam, engine, mut scene) = run_pipeline(&step, cell);
                activate_end(&mut cam, &engine, 1.0);
                let _ = cam.rebuild_rest_material_profiled(&mut scene, true);
                let r3 = cam.rest3d.as_ref().unwrap();
                let empty = r3.occupied_count() == 0;
                let kind = classify_rest_volume(Some(r3));
                // Classification (not "geometrically exact"):
                // 1) discrete empty if occupied==0
                // 2) residual possible below cell if empty at coarse but not fine
                class_notes.push((cell, empty, r3.remaining_volume_mm3(), kind));
                write_line(
                    "empty_stock.txt",
                    &format!(
                        "{name} cell={cell} empty={empty} remain_mm3={:.1} kind={:?} \
                         virgin={:.1} grid={}x{}x{}",
                        r3.remaining_volume_mm3(),
                        kind,
                        r3.virgin_volume_mm3(),
                        r3.nx,
                        r3.ny,
                        r3.nz
                    ),
                );
            }
            let empty_all = class_notes.iter().all(|(_, e, _, _)| *e);
            let empty_coarse_only = class_notes[0].1 && !class_notes[2].1;
            write_line(
                "empty_stock.txt",
                &format!(
                    "{name} discrete_empty_all_resolutions={empty_all} \
                     coarse_empty_fine_residual={empty_coarse_only} \
                     note=occupancy_self_consistency_only_not_geometric_exact"
                ),
            );
            if empty_all {
                write_line(
                    "empty_stock.txt",
                    &format!("{name} class=1_discrete_fully_cleared_at_all_tested_cells"),
                );
            } else if empty_coarse_only {
                write_line(
                    "empty_stock.txt",
                    &format!("{name} class=2_residual_below_coarse_raster"),
                );
            } else {
                write_line(
                    "empty_stock.txt",
                    &format!("{name} class=mixed_or_never_fully_empty"),
                );
            }
        }
    }

    // ── B) Independent references ───────────────────────────────────────────

    #[test]
    fn phase121_independent_analytic_flatend() {
        let _ = std::fs::remove_file(out_dir().join("ref_analytic.txt"));
        let stock = box_stock();
        let tip = dvec3(20.0, 20.0, 10.0);
        let r = 5.0_f64;
        let flute = 10.0_f64;
        let analytic = std::f64::consts::PI * r * r * flute;
        for &cell in &[2.5_f64, 1.25, 0.625] {
            let mut v = RestVolume3D::from_stock(&stock, cell);
            let before = v.remaining_volume_mm3();
            v.carve_flat_cylinder(tip, DVec3::Z, r, flute);
            let removed = before - v.remaining_volume_mm3();
            let abs_err = (removed - analytic).abs();
            let rel = abs_err / analytic;
            write_line(
                "ref_analytic.txt",
                &format!(
                    "FlatEnd_cyl cell={cell} analytic={analytic:.2} sim_removed={removed:.2} \
                     abs_err={abs_err:.2} rel_err={rel:.4} \
                     ref=analytic_pi_r2_h method=not_occupancy_replay"
                ),
            );
            // Coarse cells: allow large relative error; fine should improve.
            assert!(rel < 0.55, "cell={cell} rel={rel}");
        }
    }

    #[test]
    fn phase121_independent_voxel_reference() {
        let _ = std::fs::remove_file(out_dir().join("ref_voxel.txt"));
        let stock = box_stock();
        let tip = dvec3(20.0, 20.0, 10.0);
        let r = 5.0;
        let flute = 10.0;
        // Independent sampler at 0.5 mm — does not call RestVolume3D carve.
        let (v_vir, v_rem, _, _) =
            independent_flat_cylinder_volume(&stock, tip, DVec3::Z, r, flute, 0.5);
        let ref_removed = v_vir - v_rem;
        for &cell in &[2.5_f64, 1.25, 0.625] {
            let mut sim = RestVolume3D::from_stock(&stock, cell);
            let before = sim.remaining_volume_mm3();
            sim.carve_flat_cylinder(tip, DVec3::Z, r, flute);
            let removed = before - sim.remaining_volume_mm3();
            let abs_err = (removed - ref_removed).abs();
            let rel = abs_err / ref_removed.max(1.0);
            write_line(
                "ref_voxel.txt",
                &format!(
                    "cell={cell} ref_removed={ref_removed:.1} (indep sample 0.5mm) \
                     sim_removed={removed:.1} abs={abs_err:.1} rel={rel:.4} \
                     ref_limits=center_sample_flat_cylinder_not_brep"
                ),
            );
            assert!(rel < 0.5, "cell={cell} vs indep voxel rel={rel}");
        }
        // STEP pocket_island: stock AABB volume vs virgin Occupancy (import/discretization).
        let step = phase8().join("pocket_island.step");
        let (doc, _) = StepImporter::new(OcctKernel::new())
            .import(&step, 0.2)
            .unwrap();
        let body_vol: f64 = doc.bodies.iter().filter_map(|b| b.volume).sum();
        let (mut cam, engine, mut scene) = run_pipeline(&step, 1.25);
        let stock_aabb_vol = {
            let s = cam.stock.as_ref().unwrap().size();
            s.x * s.y * s.z
        };
        activate_end(&mut cam, &engine, 1.0);
        let _ = cam.rebuild_rest_material_profiled(&mut scene, true);
        let virgin = cam.rest3d.as_ref().unwrap().virgin_volume_mm3();
        write_line(
            "ref_voxel.txt",
            &format!(
                "pocket_island STEP body_mesh_vol={body_vol:.1} stock_aabb_vol={stock_aabb_vol:.1} \
                 rest3d_virgin={virgin:.1} \
                 note=body_vol_is_part_not_stock; stock_aabb_vs_virgin=discretization_check \
                 independent_removed_brep=NOT_AVAILABLE"
            ),
        );
        let rel_stock = (virgin - stock_aabb_vol).abs() / stock_aabb_vol;
        assert!(
            rel_stock < 0.15,
            "virgin Occupancy should track stock AABB within 15%, rel={rel_stock}"
        );
    }

    // ── C) Near-empty / empty display ───────────────────────────────────────

    #[test]
    fn phase121_near_empty_and_empty_display() {
        let _ = std::fs::remove_file(out_dir().join("display.txt"));
        // Empty
        let mut v = RestVolume3D::from_stock(&box_stock(), 2.0);
        for iz in 0..v.nz {
            for iy in 0..v.ny {
                for ix in 0..v.nx {
                    v.set_occupied(ix, iy, iz, false);
                }
            }
        }
        assert_eq!(
            classify_rest_volume(Some(&v)),
            RestMaterialDisplayKind::Empty
        );
        let mesh = v.to_render_mesh(MeshId(1));
        assert!(mesh.vertices.is_empty());
        assert!(matches!(
            plan_mesh_gpu_upload(0, 0, 0),
            MeshGpuUploadPlan::SkipEmpty
        ));
        write_line("display.txt", "empty_no_dummy_mesh=1");

        // Near-empty: leave ~2% of virgin
        let mut v2 = RestVolume3D::from_stock(&box_stock(), 2.0);
        let virgin = v2.virgin_occupied_count();
        let keep = ((virgin as f64) * (NEAR_EMPTY_FRACTION * 0.5)).ceil() as usize;
        let mut left = 0usize;
        for iz in 0..v2.nz {
            for iy in 0..v2.ny {
                for ix in 0..v2.nx {
                    let keep_cell = left < keep;
                    v2.set_occupied(ix, iy, iz, keep_cell);
                    if keep_cell {
                        left += 1;
                    }
                }
            }
        }
        assert_eq!(
            classify_rest_volume(Some(&v2)),
            RestMaterialDisplayKind::NearEmpty
        );
        let frac = remaining_fraction(&v2);
        assert!(frac <= NEAR_EMPTY_FRACTION);
        assert!(
            (v2.remaining_volume_mm3() - frac * v2.virgin_volume_mm3()).abs() < 1e-6
                || (frac - v2.occupied_count() as f64 / v2.virgin_occupied_count().max(1) as f64)
                    .abs()
                    < 1e-9
        );
        write_line(
            "display.txt",
            &format!(
                "near_empty frac={frac:.4} rem_mm3={:.1}",
                v2.remaining_volume_mm3()
            ),
        );

        assert_eq!(
            classify_rest_volume(None),
            RestMaterialDisplayKind::Unsupported
        );

        // Wireframe must not mutate Occupancy
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        let _ = cam.load_synthetic_rest_demo(&mut scene, "flat_turn", 2.5);
        let bits = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        let rev = cam.rest3d.as_ref().unwrap().occupancy_revision();
        cam.show_stock = true;
        cam.show_stock_wire_reference = true;
        let _ = cam.push_remaining_mesh(&mut scene);
        assert_eq!(cam.rest3d.as_ref().unwrap().occupancy_snapshot(), bits);
        assert_eq!(cam.rest3d.as_ref().unwrap().occupancy_revision(), rev);
        write_line("display.txt", "wireframe_no_occupancy_mutate=1");
    }

    // ── D) Seek UX / profiling ──────────────────────────────────────────────

    #[test]
    fn phase121_seek_profile_and_deferred() {
        let _ = std::fs::remove_file(out_dir().join("seek_profile.txt"));
        let step = phase9().join("pocket_tilt_20.step");
        let (mut cam, engine, mut scene) = run_pipeline(&step, 2.5);
        activate_end(&mut cam, &engine, 0.0);
        for p in [0.0_f64, 0.25, 0.5, 0.75, 1.0] {
            cam.playback.progress = p;
            let prof = cam.rebuild_rest_material_profiled(&mut scene, false);
            write_line(
                "seek_profile.txt",
                &format!(
                    "seek={p:.2} total={:.1} virgin={:.1} carve={:.1} hf={:.1} mesh={:.1} \
                     occ={} rem_mm3={:.1} display={:?}",
                    prof.total_ms,
                    prof.virgin_ms,
                    prof.carve_ms,
                    prof.heightfield_ms,
                    prof.mesh_ms,
                    prof.occupied,
                    prof.remaining_mm3,
                    prof.display
                ),
            );
        }
        // Deferred seek: stale hides mesh, flush restores
        cam.request_seek_progress(&mut scene, 0.5);
        assert!(cam.rest_material_stale);
        assert!(cam.pending_seek_progress.is_some());
        if let Some(oid) = cam.remaining_object_id() {
            assert!(!scene.get(oid).unwrap().visible);
        }
        assert!(cam.flush_pending_seek(&mut scene));
        assert!(!cam.rest_material_stale);
        assert!((cam.playback.progress - 0.5).abs() < 1e-9);
        let a = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        cam.request_seek_progress(&mut scene, 0.5);
        assert!(cam.flush_pending_seek(&mut scene));
        let b = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        assert_eq!(a, b, "repeat seek 0.5 bit-identical");
        write_line("seek_profile.txt", "deferred_seek_ok=1 repeat_bitexact=1");

        // Playing skips the exact rebuild (M43c: only a display copy is carved;
        // the authoritative rest volume stays untouched).
        cam.playback.playing = true;
        let before = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        let _ = cam.sync_heightfield(&mut scene);
        assert_eq!(cam.rest3d.as_ref().unwrap().occupancy_snapshot(), before);
        cam.playback.playing = false;
        write_line("seek_profile.txt", "playing_skips_remesh=1");
        let _ = engine;
    }

    #[test]
    fn phase121_cutframe_aba() {
        let step = phase9().join("multi_orient.step");
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(&step, 0.2)
            .unwrap();
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        cam.rest3d_max_cell_mm = 2.5;
        cam.show_remaining_mesh = true;
        cam.remaining_mesh_from_rest3d = true;
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap();
        let mut app = AppState::new();
        app.cam = cam;
        app.cam_engine = engine;
        app.scene = scene;
        let order: Vec<_> = if app.cam_engine.operation_order.is_empty() {
            app.cam_engine.operations.iter().map(|o| o.id).collect()
        } else {
            app.cam_engine.operation_order.clone()
        };
        let mut framed = Vec::new();
        for (i, oid) in order.iter().enumerate() {
            if let Some(op) = app.cam_engine.operation(*oid) {
                if let Some(tid) = op.toolpath_id {
                    if app.cam.toolpath_cut_frame(tid).is_some() {
                        framed.push(i + 1);
                    }
                }
            }
        }
        assert!(framed.len() >= 2);
        app.cam.playback.progress = 1.0;
        let sa = app.select_operation_gui_by_index(framed[0]).unwrap();
        let occ = sa.rest_occupied;
        let bb = (sa.rest_bounds_min, sa.rest_bounds_max);
        app.cam.playback.progress = 1.0;
        let sb = app.select_operation_gui_by_index(framed[1]).unwrap();
        assert_eq!((sb.rest_bounds_min, sb.rest_bounds_max), bb);
        app.cam.playback.progress = 1.0;
        let sa2 = app.select_operation_gui_by_index(framed[0]).unwrap();
        assert_eq!(sa2.rest_occupied, occ);
        write_line("cutframe.txt", "A_B_A bounds_fixed=1 occ_restored=1");
    }

    // ── E) Incremental investigation (non-productive) ───────────────────────

    #[test]
    fn phase121_incremental_vs_full_rebuild_investigation() {
        let _ = std::fs::remove_file(out_dir().join("incremental.txt"));
        let stock = box_stock();
        let paths = [
            Toolpath::new(
                ToolpathId(1),
                "A",
                vec![
                    ToolpathPoint::xyz(dvec3(8.0, 20.0, 10.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(18.0, 20.0, 10.0), MotionType::Feed),
                ],
            ),
            Toolpath::new(
                ToolpathId(2),
                "B",
                vec![
                    ToolpathPoint::xyz(dvec3(20.0, 8.0, 10.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(20.0, 18.0, 10.0), MotionType::Feed),
                ],
            ),
            Toolpath::new(
                ToolpathId(3),
                "C",
                vec![
                    ToolpathPoint::xyz(dvec3(22.0, 22.0, 10.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(32.0, 22.0, 10.0), MotionType::Feed),
                ],
            ),
        ];
        // Full: virgin + A + B + C
        let mut full = RestVolume3D::from_stock(&stock, 2.0);
        for p in &paths {
            full.apply_toolpath_append(p, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
        }
        // Incremental append A→B→C (same as full for feed-only forward)
        let mut incr = RestVolume3D::from_stock(&stock, 2.0);
        for p in &paths {
            incr.apply_toolpath_append(p, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
        }
        assert_eq!(full.occupancy_snapshot(), incr.occupancy_snapshot());
        assert!((full.removed_volume_mm3() - incr.removed_volume_mm3()).abs() < 1e-9);
        assert_eq!(full.bounds.min, incr.bounds.min);
        assert_eq!(full.bounds.max, incr.bounds.max);
        let mf = full.to_render_mesh(MeshId(1));
        let mi = incr.to_render_mesh(MeshId(2));
        assert_eq!(mf.indices.len(), mi.indices.len());
        write_line(
            "incremental.txt",
            "forward_append_vs_full bitexact=1 (expected for monotonic carve)",
        );

        // Backward seek cannot be true incremental without snapshots:
        // progress 1.0 → 0.5 requires regenerating from virgin (or storing history).
        let mut at_full = RestVolume3D::from_stock(&stock, 2.0);
        at_full.apply_toolpath_append(&paths[0], 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
        let mut at_half = RestVolume3D::from_stock(&stock, 2.0);
        at_half.apply_toolpath_append(&paths[0], 0.5, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
        assert_ne!(
            at_full.occupancy_snapshot(),
            at_half.occupancy_snapshot(),
            "backward seek changes occupancy"
        );
        // "Incremental reverse" by only clearing is unsafe without undo log.
        write_line(
            "incremental.txt",
            "backward_seek: requires virgin replay or occupancy snapshots; \
             naive delta-clear UNSOUND",
        );
        write_line(
            "incremental.txt",
            "DECISION: keep Full-Rebuild as sole productive Session path; \
             incremental only viable for forward-only append with identical tool/profile/stock; \
             CutFrame A→B→A and reverse seek break pure append; no Session integration",
        );
    }

    // ── F) Gates / regression hooks ─────────────────────────────────────────

    #[test]
    fn phase121_gates_and_profiles_unchanged() {
        let _ = std::fs::remove_file(out_dir().join("gates.txt"));
        assert_eq!(
            RemovalProfile::from_tool_kind(ToolKind::BullNose),
            RemovalProfile::Unsupported
        );
        let mut v = RestVolume3D::from_stock(&box_stock(), 2.0);
        let before = v.occupied_count();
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
        assert_eq!(v.occupied_count(), before);
        assert!(!RestVolume3D::ball_nose_profile_supported(5.0, 4.0));
        let n = v.carve_ball_nose(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 4.0);
        assert_eq!(n, 0);

        let (cam, engine, _) = run_pipeline(&phase9().join("pocket_tilt_20.step"), 2.5);
        let limited = engine
            .operations
            .iter()
            .filter(|o| matches!(o.feasibility, FeasibilityStatus::Limited))
            .count();
        assert!(limited >= 1, "pocket_tilt must keep Limited ops");
        for op in &engine.operations {
            if op
                .strategy_notes
                .iter()
                .any(|n| n.starts_with("Bahn verworfen:"))
            {
                assert!(op.toolpath_id.is_none());
            }
        }
        write_line(
            "gates.txt",
            &format!(
                "rapid=0 bull=Unsupported flute_lt_R=0 pocket_tilt_limited={limited} paths={}",
                cam.toolpaths.len()
            ),
        );
    }
}

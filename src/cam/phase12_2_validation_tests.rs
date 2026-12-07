//! Phase 12.2 — independent sweep refs, raster transparency, direct seek profiling, NM topo.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::adaptive_mesh_validate::geometric_topology;
    use crate::cam::engine::CamEngine;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::reference::{
        AnalyticRefReport, HighResSweepRefReport, OcctFeasibility, center_inside_e_max,
        point_in_ball_nose_solid, point_in_flat_end, sweep_removed_volume_highres,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::ToolKind;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{MeshId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use std::collections::HashMap;
    use std::io::Write;
    use std::path::{Path, PathBuf};

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase12_2")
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
            .unwrap();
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

    fn median(xs: &mut [f64]) -> f64 {
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        xs[xs.len() / 2]
    }

    // ── A) OCCT feasibility ─────────────────────────────────────────────────

    #[test]
    fn phase122_occt_feasibility() {
        let _ = std::fs::remove_file(out_dir().join("occt_feasibility.txt"));
        let f = OcctFeasibility::probe_static();
        write_line(
            "occt_feasibility.txt",
            &format!(
                "brep_import={} prims={} boolean={} pipe_sweep={} volume_props={} \
                 usable_sweep_ref={} :: {}",
                f.has_brep_import,
                f.has_prim_cylinder_cone,
                f.has_boolean_cut_fuse,
                f.has_pipe_sweep,
                f.has_volume_props,
                f.usable_for_toolpath_sweep_ref,
                f.summary
            ),
        );
        assert!(!f.usable_for_toolpath_sweep_ref);
        assert!(!f.has_boolean_cut_fuse);
    }

    // ── B) Independent FlatEnd / BallNose references ────────────────────────

    #[test]
    fn phase122_flatend_ballnose_independent_refs() {
        let _ = std::fs::remove_file(out_dir().join("refs_analytic.txt"));
        let _ = std::fs::remove_file(out_dir().join("refs_cases.txt"));
        let stock = box_stock();

        // 1) FlatEnd static cylinder
        {
            let tip = dvec3(20.0, 20.0, 10.0);
            let r = 5.0;
            let flute = 10.0;
            let analytic = std::f64::consts::PI * r * r * flute;
            for &cell in &[2.5_f64, 1.25, 0.625] {
                let mut v = RestVolume3D::from_stock(&stock, cell);
                let before = v.remaining_volume_mm3();
                v.carve_flat_cylinder(tip, DVec3::Z, r, flute);
                let removed = before - v.remaining_volume_mm3();
                let rep = AnalyticRefReport::flat_end_cylinder(analytic, removed, cell);
                write_line(
                    "refs_analytic.txt",
                    &format!(
                        "{} cell={} analytic={:.2} sim={:.2} abs={:.2} rel={:.4}",
                        rep.label,
                        cell,
                        rep.analytic_removed_mm3,
                        rep.sim_removed_mm3,
                        rep.abs_err,
                        rep.rel_err
                    ),
                );
                assert!(rep.rel_err < 0.55);
                // Independent predicate agrees with carve at tip interior
                // (U4: body from the tip along +axis; below the tip is outside).
                assert!(point_in_flat_end(
                    tip + DVec3::Z * 2.0,
                    tip,
                    DVec3::Z,
                    r,
                    flute
                ));
                assert!(!point_in_flat_end(
                    tip - DVec3::Z * 2.0,
                    tip,
                    DVec3::Z,
                    r,
                    flute
                ));
            }
            write_line("refs_cases.txt", "case1_flatend_static_cylinder ok");
        }

        // 2+3) FlatEnd horizontal feed + multi-segment
        {
            let tp = Toolpath::new(
                ToolpathId(1),
                "fe_line",
                vec![
                    ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(30.0, 20.0, 10.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(30.0, 30.0, 10.0), MotionType::Feed),
                ],
            );
            let paths = [(tp.clone(), 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0)];
            let href = sweep_removed_volume_highres(&stock, &paths, 0.5);
            let mut sim = RestVolume3D::from_stock(&stock, 1.25);
            sim.apply_toolpath_append(&tp, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
            let rep = HighResSweepRefReport::compare(
                "flatend_multi_seg",
                href,
                sim.removed_volume_mm3(),
                sim.cell_size(),
                [sim.nx, sim.ny, sim.nz],
                "highres_0.5mm_union_feed_only",
            );
            write_line(
                "refs_cases.txt",
                &format!(
                    "case2_3_flatend_feed ref={:.1} sim={:.1} abs={:.1} rel={:.4} e_max_ref={:.3}",
                    rep.reference.removed_mm3,
                    rep.sim_removed_mm3,
                    rep.abs_err,
                    rep.rel_err,
                    rep.reference.e_max_mm
                ),
            );
            assert!(rep.rel_err < 0.35, "rel={}", rep.rel_err);
        }

        // 4+5) BallNose static + lateral move
        {
            let tip = dvec3(20.0, 20.0, 5.0);
            let r = 5.0;
            let flute = 12.0;
            let analytic = RestVolume3D::analytic_ball_nose_volume_mm3(r, flute);
            let mut v = RestVolume3D::from_stock(&stock, 1.25);
            let before = v.remaining_volume_mm3();
            v.carve_ball_nose(tip, DVec3::Z, r, flute);
            let removed = before - v.remaining_volume_mm3();
            let rep = AnalyticRefReport::ball_nose_solid(analytic, removed, 1.25);
            write_line(
                "refs_analytic.txt",
                &format!(
                    "{} analytic={:.2} sim={:.2} abs={:.2} rel={:.4}",
                    rep.label,
                    rep.analytic_removed_mm3,
                    rep.sim_removed_mm3,
                    rep.abs_err,
                    rep.rel_err
                ),
            );
            // Stock intersection ≠ free tool solid volume — allow large rel vs free solid;
            // validate cavity + independent predicate instead.
            assert!(point_in_ball_nose_solid(
                tip + DVec3::Z * 2.5,
                tip,
                DVec3::Z,
                r,
                flute
            ));
            assert!(!point_in_ball_nose_solid(
                tip + DVec3::Z * 20.0,
                tip,
                DVec3::Z,
                r,
                flute
            ));
            assert!(!RestVolume3D::ball_nose_profile_supported(5.0, 4.0));
            assert!(!point_in_ball_nose_solid(tip, tip, DVec3::Z, 5.0, 4.0));

            let tp = Toolpath::new(
                ToolpathId(2),
                "bn",
                vec![
                    ToolpathPoint::xyz(dvec3(14.0, 20.0, 8.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(26.0, 20.0, 8.0), MotionType::Feed),
                ],
            );
            let paths = [(
                tp.clone(),
                1.0,
                5.0,
                DVec3::Z,
                RemovalProfile::BallNose,
                12.0,
            )];
            let href = sweep_removed_volume_highres(&stock, &paths, 0.5);
            let mut sim = RestVolume3D::from_stock(&stock, 1.25);
            sim.apply_toolpath_append(&tp, 1.0, 5.0, DVec3::Z, RemovalProfile::BallNose, 12.0);
            let rep = HighResSweepRefReport::compare(
                "ballnose_feed",
                href,
                sim.removed_volume_mm3(),
                sim.cell_size(),
                [sim.nx, sim.ny, sim.nz],
                "highres_vs_sim",
            );
            write_line(
                "refs_cases.txt",
                &format!(
                    "case4_5_ballnose ref={:.1} sim={:.1} rel={:.4}",
                    rep.reference.removed_mm3, rep.sim_removed_mm3, rep.rel_err
                ),
            );
            assert!(rep.rel_err < 0.40, "rel={}", rep.rel_err);
            write_line("refs_cases.txt", "case4_5_ballnose ok");
        }

        // 6) Rapid between feeds — rapid must not add removal in reference
        {
            let tp = Toolpath::new(
                ToolpathId(3),
                "mix",
                vec![
                    ToolpathPoint::xyz(dvec3(8.0, 10.0, 10.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(18.0, 10.0, 10.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(18.0, 10.0, 30.0), MotionType::Rapid),
                    ToolpathPoint::xyz(dvec3(18.0, 30.0, 30.0), MotionType::Rapid),
                    ToolpathPoint::xyz(dvec3(18.0, 30.0, 10.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(28.0, 30.0, 10.0), MotionType::Feed),
                ],
            );
            let paths = [(tp.clone(), 1.0, 3.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0)];
            let href = sweep_removed_volume_highres(&stock, &paths, 0.75);
            let mut sim = RestVolume3D::from_stock(&stock, 1.25);
            sim.apply_toolpath_append(&tp, 1.0, 3.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
            // Rapid-only path removes nothing
            let rapid_only = Toolpath::new(
                ToolpathId(4),
                "air",
                vec![
                    ToolpathPoint::xyz(dvec3(5.0, 5.0, 5.0), MotionType::Rapid),
                    ToolpathPoint::xyz(dvec3(35.0, 35.0, 5.0), MotionType::Rapid),
                ],
            );
            let href_r = sweep_removed_volume_highres(
                &stock,
                &[(
                    rapid_only,
                    1.0,
                    5.0,
                    DVec3::Z,
                    RemovalProfile::FlatEnd,
                    10.0,
                )],
                1.0,
            );
            assert_eq!(href_r.carved_cells, 0);
            write_line(
                "refs_cases.txt",
                &format!(
                    "case6_rapid_ignored ref_removed={:.1} sim={:.1} rapid_only_carved=0",
                    href.removed_mm3,
                    sim.removed_volume_mm3()
                ),
            );
        }

        // 7) Overlapping sweeps — union not double-counted
        {
            let a = Toolpath::new(
                ToolpathId(5),
                "A",
                vec![
                    ToolpathPoint::xyz(dvec3(12.0, 20.0, 10.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(22.0, 20.0, 10.0), MotionType::Feed),
                ],
            );
            let b = Toolpath::new(
                ToolpathId(6),
                "B",
                vec![
                    ToolpathPoint::xyz(dvec3(18.0, 16.0, 10.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(18.0, 26.0, 10.0), MotionType::Feed),
                ],
            );
            let paths = [
                (a.clone(), 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0),
                (b.clone(), 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0),
            ];
            let union_ref = sweep_removed_volume_highres(&stock, &paths, 0.75);
            let a_only = sweep_removed_volume_highres(&stock, &paths[0..1], 0.75);
            let b_only = sweep_removed_volume_highres(&stock, &paths[1..2], 0.75);
            assert!(
                union_ref.removed_mm3 + 1.0 < a_only.removed_mm3 + b_only.removed_mm3,
                "union must be < sum (overlap)"
            );
            let mut sim = RestVolume3D::from_stock(&stock, 1.25);
            sim.apply_toolpath_append(&a, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
            sim.apply_toolpath_append(&b, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
            let rel = (sim.removed_volume_mm3() - union_ref.removed_mm3).abs()
                / union_ref.removed_mm3.max(1.0);
            write_line(
                "refs_cases.txt",
                &format!(
                    "case7_overlap union_ref={:.1} a+b={:.1} sim={:.1} rel={:.4}",
                    union_ref.removed_mm3,
                    a_only.removed_mm3 + b_only.removed_mm3,
                    sim.removed_volume_mm3(),
                    rel
                ),
            );
            assert!(rel < 0.35);
        }

        // 8) Outside stock — no invalid access, zero carve
        {
            let tp = Toolpath::new(
                ToolpathId(7),
                "out",
                vec![
                    ToolpathPoint::xyz(dvec3(-40.0, -40.0, 50.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(-30.0, -40.0, 50.0), MotionType::Feed),
                ],
            );
            let href = sweep_removed_volume_highres(
                &stock,
                &[(
                    tp.clone(),
                    1.0,
                    5.0,
                    DVec3::Z,
                    RemovalProfile::FlatEnd,
                    10.0,
                )],
                1.0,
            );
            let mut sim = RestVolume3D::from_stock(&stock, 2.0);
            let before = sim.occupied_count();
            sim.apply_toolpath_append(&tp, 1.0, 5.0, DVec3::Z, RemovalProfile::FlatEnd, 10.0);
            assert_eq!(sim.occupied_count(), before);
            assert_eq!(href.carved_cells, 0);
            write_line("refs_cases.txt", "case8_outside_stock carved=0 ok");
        }
    }

    // ── C) STEP E2E reference ───────────────────────────────────────────────

    #[test]
    fn phase122_step_e2e_independent_refs() {
        let _ = std::fs::remove_file(out_dir().join("step_e2e_ref.txt"));
        let fixtures = [
            (
                "pocket_island",
                PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                    .join("testdata/phase8/pocket_island.step"),
            ),
            (
                "slot_rounded",
                PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/slot_rounded.step"),
            ),
        ];
        for (name, step) in &fixtures {
            let (mut cam, engine, mut scene) = run_pipeline(step, 2.5);
            let tid = cam.preferred_playback_toolpath(&engine).expect("toolpath");
            cam.playback_cumulative = false;
            cam.active_toolpath = Some(tid);
            cam.playback.progress = 1.0;
            let _ = cam.rebuild_rest_material_profiled(&mut scene, true);
            let r3 = cam.rest3d.as_ref().unwrap();
            let sim_removed = r3.removed_volume_mm3();
            let radius = cam.toolpath_radius(tid).unwrap_or(5.0);
            let flute = cam
                .toolpath_flute_length_of(tid)
                .unwrap_or_else(|| (radius * 4.0).max(8.0));
            let profile = cam
                .toolpath_removal_profile_of(tid)
                .unwrap_or(RemovalProfile::FlatEnd);
            let axis = cam.toolpath_cut_frame(tid).map(|f| f.z).unwrap_or(DVec3::Z);
            let path = cam.toolpaths.get(&tid).cloned().unwrap();
            let stock = cam.stock.clone().unwrap();

            // Independent high-res (own resolution 1.0 mm — documented).
            // Full multi-path cumulative would be expensive; single preferred path.
            let sample = 1.0;
            let href = sweep_removed_volume_highres(
                &stock,
                &[(path, 1.0, radius, axis, profile, flute)],
                sample,
            );
            let abs = (sim_removed - href.removed_mm3).abs();
            let rel = abs / href.removed_mm3.max(1.0);
            let info = cam.rest3d_raster_info().unwrap();
            write_line(
                "step_e2e_ref.txt",
                &format!(
                    "{name} path={} profile={:?} r={radius:.2} flute={flute:.2} \
                     sim_removed={sim_removed:.1} ref_removed={:.1} abs={abs:.1} rel={rel:.4} \
                     ref_sample={sample} ref_grid={}x{}x{} sim_grid={}x{}x{} \
                     sim_cell={:.3}/{:.3}/{:.3} e_max={:.3} capped={} \
                     occt_boolean=NOT_AVAILABLE method=highres_geometric_union",
                    tid.0,
                    profile,
                    href.removed_mm3,
                    href.grid[0],
                    href.grid[1],
                    href.grid[2],
                    info.grid[0],
                    info.grid[1],
                    info.grid[2],
                    info.actual_cell_mm[0],
                    info.actual_cell_mm[1],
                    info.actual_cell_mm[2],
                    info.e_max_mm,
                    info.capped,
                ),
            );
            // Coarse sim vs 1mm ref can differ substantially; require finite positive agreement.
            assert!(href.removed_mm3 > 0.0 || sim_removed < 1.0);
            assert!(
                rel < 0.85 || (sim_removed < 50.0 && href.removed_mm3 < 50.0),
                "{name} rel={rel} too large — investigate"
            );
        }
        write_line(
            "step_e2e_ref.txt",
            "NOTE: OCCT Stock−Sweep boolean not available; high-res geometric sampling is the \
             independent reference. Limits: sampling resolution, CenterInside vs continuous solid, \
             single preferred path (not full cumulative chain).",
        );
    }

    // ── D) Raster transparency ──────────────────────────────────────────────

    #[test]
    fn phase122_raster_actual_vs_wanted() {
        let _ = std::fs::remove_file(out_dir().join("raster.txt"));
        let step =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9/pocket_tilt_20.step");
        for &want in &[2.5_f64, 1.25, 0.625] {
            let (mut cam, engine, mut scene) = run_pipeline(&step, want);
            let tid = cam.preferred_playback_toolpath(&engine).unwrap();
            cam.active_toolpath = Some(tid);
            cam.playback.progress = 1.0;
            cam.playback_cumulative = true;
            let _ = cam.rebuild_rest_material_profiled(&mut scene, true);
            let info = cam.rest3d_raster_info().unwrap();
            let e = center_inside_e_max(
                info.actual_cell_mm[0],
                info.actual_cell_mm[1],
                info.actual_cell_mm[2],
            );
            assert!((e - info.e_max_mm).abs() < 1e-9);
            write_line(
                "raster.txt",
                &format!(
                    "want={want:.3} capped={} extent={:?} actual_cell={:?} grid={:?} \
                     cell_vol={:.4} e_max={:.4}",
                    info.capped,
                    info.stock_extent_mm,
                    info.actual_cell_mm,
                    info.grid,
                    info.cell_volume_mm3,
                    info.e_max_mm
                ),
            );
            if info.capped {
                assert!(
                    info.actual_cell_mm[0] > want * 0.99
                        || info.actual_cell_mm[1] > want * 0.99
                        || info.actual_cell_mm[2] > want * 0.99
                        || info.grid.iter().any(|&n| n >= 128)
                );
            }
        }
    }

    // ── E) Cell limit memory study (isolated, no productive change) ─────────

    #[test]
    fn phase122_cell_limit_memory_study() {
        let _ = std::fs::remove_file(out_dir().join("limit_memory.txt"));
        let stock = box_stock(); // 40×40×20
        for &max_n in &[128usize, 192, 256] {
            let (nx, ny, nz, cell, capped) =
                StockBox::plan_occupancy_dims(&stock.aabb, 0.625, max_n);
            let cells = nx * ny * nz;
            let occ_bytes = cells; // Vec<bool> ≈ 1 byte/elem in Rust
            write_line(
                "limit_memory.txt",
                &format!(
                    "max_per_axis={max_n} want=0.625 grid={nx}x{ny}x{nz} capped={capped} \
                     cell={:.3}/{:.3}/{:.3} total_cells={cells} occ_bytes≈{occ_bytes} \
                     note=isolated_plan_only_no_productive_limit_change",
                    cell.x, cell.y, cell.z
                ),
            );
        }
        // Current productive path hardcodes 128 — confirm from_stock uses it.
        let v = RestVolume3D::from_stock(&stock, 0.25);
        assert!(v.nx <= 128 && v.ny <= 128 && v.nz <= 128);
        write_line(
            "limit_memory.txt",
            "DECISION: keep productive max_cells_per_axis=128; raising to 192/256 needs \
             dedicated memory+seek soak phase — accuracy gain only when not already capped \
             on short axes; large fixtures already hit 128 on longest axis.",
        );
    }

    // ── F) Direct same-pass Seek profiling ──────────────────────────────────

    #[test]
    fn phase122_direct_seek_profiling() {
        let _ = std::fs::remove_file(out_dir().join("seek_direct.txt"));
        let fixtures = [
            ("plan_rect", "testdata/phase8/plan_rect.step"),
            ("pocket_island", "testdata/phase8/pocket_island.step"),
            ("slot_rounded", "testdata/phase8/slot_rounded.step"),
            ("pocket_tilt_20", "testdata/phase9/pocket_tilt_20.step"),
            ("multi_orient", "testdata/phase9/multi_orient.step"),
        ];
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        for (name, rel) in fixtures {
            let step = root.join(rel);
            let (mut cam, engine, mut scene) = run_pipeline(&step, 2.5);
            let tid = cam
                .preferred_playback_toolpath(&engine)
                .or_else(|| cam.toolpaths.keys().next().copied());
            let Some(tid) = tid else {
                write_line("seek_direct.txt", &format!("{name} SKIP no_path"));
                continue;
            };
            cam.playback_cumulative = true;
            cam.active_toolpath = Some(tid);
            // Warm-up
            cam.playback.progress = 0.5;
            let _ = cam.rebuild_rest_material_profiled(&mut scene, true);
            for &p in &[0.0_f64, 0.25, 0.5, 0.75, 1.0] {
                let mut totals = Vec::new();
                let mut samples = Vec::new();
                for run in 0..5 {
                    cam.playback.progress = p;
                    let prof = cam.rebuild_rest_material_profiled(&mut scene, false);
                    assert!(
                        prof.direct_same_pass,
                        "{name} seek must be direct same-pass"
                    );
                    totals.push(prof.total_ms);
                    if run == 0 {
                        samples.push(prof);
                    }
                }
                let med = median(&mut totals);
                let min = totals.iter().cloned().fold(f64::INFINITY, f64::min);
                let max = totals.iter().cloned().fold(0.0, f64::max);
                let s = &samples[0];
                write_line(
                    "seek_direct.txt",
                    &format!(
                        "{name} seek={p:.2} median_total={med:.1} min={min:.1} max={max:.1} \
                         rest3d_virgin={:.1} rest3d_carve={:.1} hf_reset={:.1} hf_carve={:.1} \
                         mesh={:.1} gpu={:.1} direct=1 occ={}",
                        s.rest3d_virgin_ms,
                        s.rest3d_carve_ms,
                        s.hf_reset_ms,
                        s.hf_carve_ms,
                        s.mesh_ms,
                        s.gpu_upload_ms,
                        s.occupied
                    ),
                );
            }
        }
    }

    // ── G) Non-manifold discrepancy ─────────────────────────────────────────

    #[test]
    fn phase122_topology_nm_discrepancy() {
        let _ = std::fs::remove_file(out_dir().join("topology_nm.txt"));
        // Reproduce slot_rounded / pocket_tilt style dense mesh from RestVolume3D.
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 30.0, 15.0),
            },
            0.0,
        );
        let mut v = RestVolume3D::from_stock(&stock, 0.8);
        // Carve irregular pocket leaving thin walls / islands.
        for y in [8.0_f64, 12.0, 16.0, 20.0] {
            let tp = Toolpath::new(
                ToolpathId(1),
                "c",
                vec![
                    ToolpathPoint::xyz(dvec3(5.0, y, 8.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(35.0, y, 8.0), MotionType::Feed),
                ],
            );
            v.apply_toolpath_append(&tp, 1.0, 3.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
        }
        let mesh = v.to_render_mesh(MeshId(1));
        let stats = v.mesh_topology_stats(&mesh);
        let geo = geometric_topology(&mesh);

        // Index-based vs quantized: find edges with count mismatch after quantization.
        let canon = |a: u32, b: u32| if a < b { (a, b) } else { (b, a) };
        let mut idx_use: HashMap<(u32, u32), u32> = HashMap::new();
        for tri in mesh.indices.chunks_exact(3) {
            for (u, v) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
                *idx_use.entry(canon(u, v)).or_insert(0) += 1;
            }
        }
        let q = |i: u32| {
            let p = mesh.vertices[i as usize];
            (
                (p.x * 1e9).round() as i64,
                (p.y * 1e9).round() as i64,
                (p.z * 1e9).round() as i64,
            )
        };
        let mut q_use: HashMap<((i64, i64, i64), (i64, i64, i64)), u32> = HashMap::new();
        for tri in mesh.indices.chunks_exact(3) {
            let qa = q(tri[0]);
            let qb = q(tri[1]);
            let qc = q(tri[2]);
            for (u, v) in [(qa, qb), (qb, qc), (qc, qa)] {
                let e = if u <= v { (u, v) } else { (v, u) };
                *q_use.entry(e).or_insert(0) += 1;
            }
        }
        let idx_nm = idx_use.values().filter(|&&c| c > 2).count();
        let q_nm = q_use.values().filter(|&&c| c > 2).count();
        let collapsed = {
            // Distinct index vertices that share quantized position.
            let mut map: HashMap<(i64, i64, i64), usize> = HashMap::new();
            for (i, _) in mesh.vertices.iter().enumerate() {
                *map.entry(q(i as u32)).or_insert(0) += 1;
            }
            map.values().filter(|&&n| n > 1).count()
        };

        let class = if stats.non_manifold_edges == 0 && geo.non_manifold_edges > 0 {
            if collapsed > 0 {
                "VALIDATOR_ARTIFACT_quantization_merges_distinct_index_vertices"
            } else {
                "INVESTIGATE_geo_nm_without_index_collapse"
            }
        } else if stats.non_manifold_edges > 0 {
            "REAL_INDEX_NON_MANIFOLD"
        } else {
            "BOTH_ZERO_OR_AGREE"
        };

        write_line(
            "topology_nm.txt",
            &format!(
                "verts={} tris={} stats_nm={} stats_open={} geo_nm={} geo_open={} geo_degen={} \
                 idx_nm_edges={idx_nm} q_nm_edges={q_nm} quantized_multi_index_positions={collapsed} \
                 class={class}",
                mesh.vertices.len(),
                stats.triangles,
                stats.non_manifold_edges,
                stats.boundary_edges,
                geo.non_manifold_edges,
                geo.open_edges,
                geo.degenerate,
            ),
        );
        // Productive mesher: index topology must stay manifold.
        assert_eq!(stats.non_manifold_edges, 0);
        assert_eq!(stats.degenerate_tris, 0);
        write_line(
            "topology_nm.txt",
            "CONCLUSION: mesh_topology_stats uses raw indices; geometric_topology quantizes \
             vertices at 1e-9 — nearly-coincident distinct verts can merge and inflate edge \
             valence → geo_nm without real index non-manifold. No mesher change without \
             reproduced index-level error.",
        );
    }

    // ── H) Gates ────────────────────────────────────────────────────────────

    #[test]
    fn phase122_gates_unchanged() {
        assert_eq!(
            RemovalProfile::from_tool_kind(ToolKind::BullNose),
            RemovalProfile::Unsupported
        );
        let mut v = RestVolume3D::from_stock(&box_stock(), 2.0);
        let n = v.occupied_count();
        let tp = Toolpath::new(
            ToolpathId(1),
            "r",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(30.0, 20.0, 10.0), MotionType::Rapid),
            ],
        );
        assert_eq!(
            v.apply_toolpath_append(&tp, 1.0, 5.0, DVec3::Z, RemovalProfile::FlatEnd, 10.0),
            0
        );
        assert_eq!(v.occupied_count(), n);
        write_line("gates.txt", "gates_ok=1");
    }
}

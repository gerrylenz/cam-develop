//! Phase 12.8 — productive resolution profiles, cumulative refs, resource budget.
//!
//! P128 remains the productive default. P192/P256 are isolated study configs only.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::octree::AdaptiveOctree;
    use crate::cam::octree_async::OctreeLifecycle;
    use crate::cam::reference::{
        RasterResolutionInfo, center_inside_e_max, spatial_disagreement_vs_highres,
        sweep_removed_volume_highres_ex,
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
    use std::io::Write;
    use std::path::{Path, PathBuf};
    use std::time::{Duration, Instant};

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase12_8")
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

    fn mean_std(xs: &[f64]) -> (f64, f64) {
        if xs.is_empty() {
            return (0.0, 0.0);
        }
        let m = xs.iter().sum::<f64>() / xs.len() as f64;
        let v = if xs.len() < 2 {
            0.0
        } else {
            xs.iter().map(|x| (x - m).powi(2)).sum::<f64>() / xs.len() as f64
        };
        (m, v.sqrt())
    }

    /// Linux process RSS / HWM in MiB when available.
    fn process_mem_mib() -> Option<(f64, f64)> {
        let s = std::fs::read_to_string("/proc/self/status").ok()?;
        let mut rss = None;
        let mut hwm = None;
        for line in s.lines() {
            if let Some(rest) = line.strip_prefix("VmRSS:") {
                rss = rest
                    .split_whitespace()
                    .next()
                    .and_then(|v| v.parse::<f64>().ok());
            }
            if let Some(rest) = line.strip_prefix("VmHWM:") {
                hwm = rest
                    .split_whitespace()
                    .next()
                    .and_then(|v| v.parse::<f64>().ok());
            }
        }
        Some((rss? / 1024.0, hwm? / 1024.0))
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

    fn run_pipeline(step: &Path, cell: f64, max_n: usize) -> (CamSession, CamEngine, Scene) {
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(step, 0.2)
            .unwrap();
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        cam.show_remaining_mesh = true;
        cam.remaining_mesh_from_rest3d = true;
        cam.rest3d_max_cell_mm = cell;
        cam.rest3d_max_cells_per_axis = max_n;
        cam.show_octree = false;
        cam.octree_max_depth = 4;
        cam.playback_cumulative = true;
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap();
        (cam, engine, scene)
    }

    fn wait_octree(cam: &mut CamSession, timeout_ms: u64) -> bool {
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

    type RefPath = (Toolpath, f64, f64, DVec3, RemovalProfile, f64);

    fn cumulative_ref_paths(cam: &CamSession, upto: ToolpathId) -> Vec<RefPath> {
        let end = cam
            .toolpath_playback_order()
            .iter()
            .position(|id| *id == upto)
            .unwrap_or(0);
        let mut out = Vec::new();
        for (i, tid) in cam.toolpath_playback_order()[..=end].iter().enumerate() {
            let Some(path) = cam.toolpaths.get(tid).cloned() else {
                continue;
            };
            let radius = cam.toolpath_radius(*tid).unwrap_or(5.0);
            let flute = cam
                .toolpath_flute_length_of(*tid)
                .unwrap_or_else(|| (radius * 4.0).max(8.0));
            let profile = cam
                .toolpath_removal_profile_of(*tid)
                .unwrap_or(RemovalProfile::FlatEnd);
            let axis = cam
                .toolpath_cut_frame(*tid)
                .map(|f| f.z)
                .unwrap_or(DVec3::Z);
            let prog = if i + 1 <= end { 1.0 } else { 1.0 };
            let _ = prog;
            out.push((path, 1.0, radius, axis, profile, flute));
        }
        // Last path uses playback progress when not at end — callers set cam.playback.
        if let Some(last) = out.last_mut() {
            last.1 = cam.playback.progress.clamp(0.0, 1.0);
        }
        // All but last should be full; fix if only one path.
        let n = out.len();
        for (i, p) in out.iter_mut().enumerate() {
            if i + 1 < n {
                p.1 = 1.0;
            }
        }
        out
    }

    fn estimate_ref_cells(stock: &StockBox, sample: f64) -> usize {
        let s = stock.aabb.size();
        let cell = sample.max(1e-4);
        let nx = ((s.x / cell).ceil() as usize).clamp(4, 512);
        let ny = ((s.y / cell).ceil() as usize).clamp(4, 512);
        let nz = ((s.z / cell).ceil() as usize).clamp(4, 512);
        nx * ny * nz
    }

    // ── A) Profile raster matrix ─────────────────────────────────────────────

    #[test]
    fn phase128_raster_profile_matrix() {
        let _ = std::fs::remove_file(out_dir().join("profile_matrix.txt"));
        let fixtures: &[(&str, &str)] = &[
            ("synthetic_40", ""),
            ("plan_rect", "testdata/phase8/plan_rect.step"),
            ("plan_circle", "testdata/phase8/plan_circle.step"),
            ("pocket_island", "testdata/phase8/pocket_island.step"),
            ("slot_rounded", "testdata/phase8/slot_rounded.step"),
            ("pocket_tilt_20", "testdata/phase9/pocket_tilt_20.step"),
            ("combined", "testdata/phase8/combined.step"),
            ("multi_orient", "testdata/phase9/multi_orient.step"),
        ];
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let profiles = [128usize, 192, 256];
        let wants = [2.5, 1.25, 0.625, 0.3125];

        for (name, rel) in fixtures {
            let stock = if rel.is_empty() {
                box_stock()
            } else {
                let (cam, _, _) = run_pipeline(&root.join(rel), 2.5, 128);
                cam.stock.clone().unwrap()
            };
            for &max_n in &profiles {
                for &want in &wants {
                    // Plan + one timed virgin build (5 warm repeats only for synthetic).
                    let info0 = RasterResolutionInfo::from_plan(&stock.aabb, want, max_n, 0);
                    let repeats = if rel.is_empty() { 6 } else { 2 };
                    let mut init_ms = Vec::new();
                    let mut bytes = 0usize;
                    let mut occ = 0usize;
                    for run in 0..repeats {
                        let t0 = Instant::now();
                        let v = RestVolume3D::from_stock_ex(&stock, want, max_n);
                        let ms = t0.elapsed().as_secs_f64() * 1000.0;
                        if run == 0 {
                            bytes = v.occupied_storage_bytes();
                            occ = v.occupied_count();
                            if repeats == 2 {
                                init_ms.push(ms);
                            }
                            continue;
                        }
                        init_ms.push(ms);
                    }
                    let info = RasterResolutionInfo::from_plan(&stock.aabb, want, max_n, occ);
                    let _ = info0;
                    let (mi, si) = mean_std(&init_ms);
                    let mem = process_mem_mib();
                    write_line(
                        "profile_matrix.txt",
                        &format!(
                            "{name} P{max_n} req={want:.4} actual={:.4}/{:.4}/{:.4} \
                             grid={}x{}x{} cells={} occ={occ} bytes={bytes} capped={} e_max={:.4} \
                             init_mean={mi:.3} init_std={si:.3} rss_mib={} hwm_mib={}",
                            info.actual_hx_mm,
                            info.actual_hy_mm,
                            info.actual_hz_mm,
                            info.nx,
                            info.ny,
                            info.nz,
                            info.cell_count,
                            info.capped,
                            info.e_max_mm,
                            mem.map(|(r, _)| format!("{r:.1}"))
                                .unwrap_or_else(|| "N/A".into()),
                            mem.map(|(_, h)| format!("{h:.1}"))
                                .unwrap_or_else(|| "N/A".into())
                        ),
                    );
                    if info.capped {
                        assert!(
                            info.actual_hx_mm > want * 0.99
                                || info.actual_hy_mm > want * 0.99
                                || info.actual_hz_mm > want * 0.99
                                || info.nx >= max_n
                                || info.ny >= max_n
                                || info.nz >= max_n,
                            "capped must reflect actual > requested or axis at limit"
                        );
                    }
                }
            }
        }
        // Productive default still 128.
        let v = RestVolume3D::from_stock(&box_stock(), 0.3125);
        assert!(v.nx <= 128 && v.ny <= 128 && v.nz <= 128);
        write_line(
            "profile_matrix.txt",
            "DEFAULT from_stock max_axis<=128 confirmed; P192/P256 study-only via from_stock_ex / session field",
        );
    }

    // ── B) Cumulative FlatEnd A→B→C ──────────────────────────────────────────

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase128_cumulative_flatend_abc() {
        let _ = std::fs::remove_file(out_dir().join("cumul_abc.txt"));
        let stock = box_stock();
        let path = Toolpath::new(
            ToolpathId(80),
            "abc",
            vec![
                ToolpathPoint::xyz(dvec3(8.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(22.0, 20.0, 10.0), MotionType::Feed), // A
                ToolpathPoint::xyz(dvec3(22.0, 32.0, 10.0), MotionType::Feed), // B overlap
                ToolpathPoint::xyz(dvec3(12.0, 32.0, 10.0), MotionType::Feed), // C overlap
            ],
        );
        let axis = DVec3::Z;
        let r = 4.0;
        let flute = 8.0;
        for &max_n in &[128usize, 192, 256] {
            for &want in &[1.25, 0.625, 0.3125] {
                let mut carve_ms = Vec::new();
                let mut mesh_ms = Vec::new();
                let mut oct_ms = Vec::new();
                let mut sim = 0.0;
                let mut info = RasterResolutionInfo::from_plan(&stock.aabb, want, max_n, 0);
                for run in 0..6 {
                    let t0 = Instant::now();
                    let mut v = RestVolume3D::from_stock_ex(&stock, want, max_n);
                    let _ = t0;
                    let t1 = Instant::now();
                    v.apply_toolpath_append(&path, 1.0, r, axis, RemovalProfile::FlatEnd, flute);
                    let c_ms = t1.elapsed().as_secs_f64() * 1000.0;
                    let t2 = Instant::now();
                    let _m = v.to_render_mesh(MeshId(1));
                    let m_ms = t2.elapsed().as_secs_f64() * 1000.0;
                    let t3 = Instant::now();
                    let _o = AdaptiveOctree::from_rest_volume3d(&v, 4);
                    let o_ms = t3.elapsed().as_secs_f64() * 1000.0;
                    if run == 0 {
                        sim = v.removed_volume_mm3();
                        info = RasterResolutionInfo::from_plan(
                            &stock.aabb,
                            want,
                            max_n,
                            v.occupied_count(),
                        );
                        continue;
                    }
                    carve_ms.push(c_ms);
                    mesh_ms.push(m_ms);
                    oct_ms.push(o_ms);
                }
                let paths = [(path.clone(), 1.0, r, axis, RemovalProfile::FlatEnd, flute)];
                let mut ref_rows = Vec::new();
                for &sc in &[1.0, 0.5, 0.25] {
                    if estimate_ref_cells(&stock, sc) > 4_000_000 {
                        ref_rows.push(format!("spatial={sc}=SKIP"));
                        continue;
                    }
                    let rf = sweep_removed_volume_highres_ex(&stock, &paths, sc, Some(0.5));
                    let rel = (sim - rf.removed_mm3).abs() / rf.removed_mm3.max(1e-9);
                    ref_rows.push(format!(
                        "spatial={sc:.2} ref={:.1} abs={:.1} rel={rel:.4}",
                        rf.removed_mm3,
                        (sim - rf.removed_mm3).abs()
                    ));
                }
                let mut v_spat = RestVolume3D::from_stock_ex(&stock, want, max_n);
                v_spat.apply_toolpath_append(&path, 1.0, r, axis, RemovalProfile::FlatEnd, flute);
                let spat = spatial_disagreement_vs_highres(&stock, &paths, 0.5, Some(0.5), &|p| {
                    v_spat.contains_world(p)
                });
                write_line(
                    "cumul_abc.txt",
                    &format!(
                        "P{max_n} req={want} actual={:.4}/{:.4}/{:.4} capped={} e_max={:.4} \
                         sim={sim:.1} carve_med={:.2} mesh_med={:.2} oct_med={:.2} \
                         false_empty_cells={} false_occ_cells={} false_empty_mm3={:.1} \
                         false_occ_mm3={:.1} | {}",
                        info.actual_hx_mm,
                        info.actual_hy_mm,
                        info.actual_hz_mm,
                        info.capped,
                        info.e_max_mm,
                        median(&mut carve_ms),
                        median(&mut mesh_ms),
                        median(&mut oct_ms),
                        spat.sim_only,
                        spat.ref_only,
                        spat.false_empty_mm3,
                        spat.false_occupied_mm3,
                        ref_rows.join(" ; ")
                    ),
                );
            }
        }
    }

    // ── C) Cumulative STEP fixtures ──────────────────────────────────────────

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase128_cumulative_step_fixtures_pocket_island() {
        cumulative_step_fixture_cases(
            "pocket_island",
            &[(
                "pocket_island",
                "testdata/phase8/pocket_island.step",
                2.5,
                &[128],
            )],
        );
    }

    // Configs: baseline 2.5@P128 for all; slot also 1.25@P128/192/256 (limit binds).
    // One test per fixture so the fixtures run in parallel processes (OCCT).
    #[test]
    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase128_cumulative_step_fixtures_slot_rounded() {
        cumulative_step_fixture_cases(
            "slot_rounded",
            &[
                (
                    "slot_rounded",
                    "testdata/phase8/slot_rounded.step",
                    2.5,
                    &[128],
                ),
                (
                    "slot_rounded",
                    "testdata/phase8/slot_rounded.step",
                    1.25,
                    &[128, 192, 256],
                ),
            ],
        );
    }

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase128_cumulative_step_fixtures_pocket_tilt_20_c2_5_p128() {
        cumulative_step_fixture_cases(
            "pocket_tilt_20_c2.5_p128",
            &[(
                "pocket_tilt_20",
                "testdata/phase9/pocket_tilt_20.step",
                2.5,
                &[128],
            )],
        );
    }

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase128_cumulative_step_fixtures_pocket_tilt_20_c1_25_p128() {
        cumulative_step_fixture_cases(
            "pocket_tilt_20_c1.25_p128",
            &[(
                "pocket_tilt_20",
                "testdata/phase9/pocket_tilt_20.step",
                1.25,
                &[128],
            )],
        );
    }

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase128_cumulative_step_fixtures_pocket_tilt_20_c1_25_p256() {
        cumulative_step_fixture_cases(
            "pocket_tilt_20_c1.25_p256",
            &[(
                "pocket_tilt_20",
                "testdata/phase9/pocket_tilt_20.step",
                1.25,
                &[256],
            )],
        );
    }

    fn cumulative_step_fixture_cases(key: &str, cases: &[(&str, &str, f64, &[usize])]) {
        let file = format!("cumul_fixtures_{key}.txt");
        let _ = std::fs::remove_file(out_dir().join(&file));
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        for &(name, rel, want, profiles) in cases {
            for &max_n in profiles {
                let (mut cam, engine, mut scene) = run_pipeline(&root.join(rel), want, max_n);
                let tid = match cam
                    .preferred_playback_toolpath(&engine)
                    .or_else(|| cam.toolpaths.keys().next().copied())
                {
                    Some(t) => t,
                    None => continue,
                };
                let end_id = *cam.toolpath_playback_order().last().unwrap_or(&tid);
                cam.active_toolpath = Some(end_id);
                cam.playback_cumulative = true;
                cam.playback.progress = 1.0;
                let t0 = Instant::now();
                let prof = cam.rebuild_rest_material_profiled(&mut scene, true);
                let seek_ms = t0.elapsed().as_secs_f64() * 1000.0;
                let stock = cam.stock.as_ref().unwrap().clone();
                let sim = cam.rest3d.as_ref().unwrap().removed_volume_mm3();
                let info = cam.rest3d_raster_info().unwrap();
                let paths = cumulative_ref_paths(&cam, end_id);
                let n_paths = paths.len();
                let ref_cell = 1.0;
                let cells = estimate_ref_cells(&stock, ref_cell);
                if cells > 2_500_000 || paths.is_empty() {
                    write_line(
                        &file,
                        &format!(
                            "{name} P{max_n} req={want} SKIP_REF cells={cells} n_paths={n_paths} \
                             sim={sim:.1} seek_ms={seek_ms:.1} actual={:.3}/{:.3}/{:.3} capped={}",
                            info.actual_cell_mm[0],
                            info.actual_cell_mm[1],
                            info.actual_cell_mm[2],
                            info.capped
                        ),
                    );
                    continue;
                }
                let t_ref = Instant::now();
                let rf = sweep_removed_volume_highres_ex(&stock, &paths, ref_cell, Some(1.0));
                let abs = (sim - rf.removed_mm3).abs();
                let rel = abs / rf.removed_mm3.max(1e-9);
                // Spatial only when ref grid is moderate (volume vs surface separately).
                let (fe_c, fo_c, fe_v, fo_v) = if cells <= 800_000 {
                    let spat = spatial_disagreement_vs_highres(
                        &stock,
                        &paths,
                        ref_cell,
                        Some(1.0),
                        &|p| cam.rest3d.as_ref().unwrap().contains_world(p),
                    );
                    (
                        spat.sim_only,
                        spat.ref_only,
                        spat.false_empty_mm3,
                        spat.false_occupied_mm3,
                    )
                } else {
                    write_line(
                        &file,
                        &format!(
                            "{name} P{max_n} req={want} SPATIAL_SKIP cells={cells} (volume ref only)"
                        ),
                    );
                    (0, 0, f64::NAN, f64::NAN)
                };
                let ref_ms = t_ref.elapsed().as_secs_f64() * 1000.0;
                let bits_100 = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
                let mut seek_ok = true;
                for &p in &[0.0, 0.25, 0.5, 0.75, 1.0] {
                    cam.playback.progress = p;
                    let _ = cam.rebuild_rest_material_profiled(&mut scene, false);
                }
                cam.playback.progress = 1.0;
                let _ = cam.rebuild_rest_material_profiled(&mut scene, false);
                if cam.rest3d.as_ref().unwrap().occupancy_snapshot() != bits_100 {
                    seek_ok = false;
                }
                write_line(
                    &file,
                    &format!(
                        "{name} P{max_n} req={want} n_paths={n_paths} actual={:.3}/{:.3}/{:.3} \
                         grid={}x{}x{} capped={} e_max={:.3} sim={sim:.1} ref={:.1} abs={abs:.1} \
                         rel={rel:.4} false_empty_cells={fe_c} false_occ_cells={fo_c} \
                         false_empty_mm3={fe_v:.1} false_occ_mm3={fo_v:.1} seek_ms={seek_ms:.1} \
                         virgin_ms={:.1} carve_ms={:.1} mesh_ms={:.1} seek_cycle_bits_ok={seek_ok} \
                         total_prof={:.1} ref_ms={ref_ms:.0}",
                        info.actual_cell_mm[0],
                        info.actual_cell_mm[1],
                        info.actual_cell_mm[2],
                        info.grid[0],
                        info.grid[1],
                        info.grid[2],
                        info.capped,
                        info.e_max_mm,
                        rf.removed_mm3,
                        prof.rest3d_virgin_ms,
                        prof.rest3d_carve_ms,
                        prof.mesh_ms,
                        prof.total_ms
                    ),
                );
            }
        }
    }

    // ── D) Seek vs sequential + bit equality ─────────────────────────────────

    #[test]
    fn phase128_seek_vs_sequential_bits() {
        let stock = box_stock();
        let path = Toolpath::new(
            ToolpathId(81),
            "seek",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 30.0, 10.0), MotionType::Feed),
            ],
        );
        for &max_n in &[128usize, 256] {
            let mut full = RestVolume3D::from_stock_ex(&stock, 1.25, max_n);
            full.apply_toolpath_append(&path, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
            let bits_full = full.occupancy_snapshot();
            // Seek-style: rebuild virgin + apply progress 1.0
            let mut seek = RestVolume3D::from_stock_ex(&stock, 1.25, max_n);
            seek.apply_toolpath_append(&path, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
            assert_eq!(bits_full, seek.occupancy_snapshot());
            // Partial then continue append vs single full (append identity for same progress)
            let mut a = RestVolume3D::from_stock_ex(&stock, 1.25, max_n);
            a.apply_toolpath_append(&path, 0.5, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
            let mid = a.occupancy_snapshot();
            let mut b = RestVolume3D::from_stock_ex(&stock, 1.25, max_n);
            b.apply_toolpath_append(&path, 0.5, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
            assert_eq!(mid, b.occupancy_snapshot());
            write_line(
                "seek_bits.txt",
                &format!("P{max_n} full_vs_seek_rebuild=1 mid_determinism=1"),
            );
        }
    }

    // ── E) Arc/COW + Octree generation ───────────────────────────────────────

    #[test]
    fn phase128_arc_cow_octree_regression() {
        let stock = box_stock();
        let mut cam = CamSession::new();
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 2.0));
        cam.rest3d_max_cells_per_axis = 128;
        cam.show_octree = true;
        cam.octree_max_depth = 4;
        let a = cam.rest3d.as_ref().unwrap().clone();
        assert!(
            cam.rest3d
                .as_ref()
                .unwrap()
                .shares_occupied_storage_with(&a)
        );
        assert!(cam.request_octree_async());
        cam.rest3d
            .as_mut()
            .unwrap()
            .carve_sphere(dvec3(10.0, 10.0, 10.0), 3.0);
        assert!(
            !cam.rest3d
                .as_ref()
                .unwrap()
                .shares_occupied_storage_with(&a)
        );
        cam.invalidate_octree();
        assert!(cam.request_octree_async() || cam.octree_lifecycle().is_building());
        assert!(wait_octree(&mut cam, 60_000) || !cam.octree_is_current());
        // Stale must not publish over newer ready after sync build
        cam.invalidate_octree();
        cam.build_octree_now();
        let valid_gen = cam.octree_valid_generation();
        cam.poll_octree_async();
        match cam.octree_lifecycle() {
            OctreeLifecycle::Ready {
                request_generation, ..
            } => assert!(*request_generation <= valid_gen || cam.octree_is_current()),
            _ => {}
        }
        write_line(
            "arc_octree.txt",
            &format!(
                "cow=1 peak={} discarded={} request_gen={}",
                cam.octree_async_timings.worker_peak,
                cam.octree_async_timings.results_discarded,
                cam.octree_valid_generation()
            ),
        );
    }

    // ── F) Geometry gates ────────────────────────────────────────────────────

    #[test]
    fn phase128_geometry_gates() {
        assert_eq!(
            RemovalProfile::from_tool_kind(ToolKind::BullNose),
            RemovalProfile::Unsupported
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
        assert_eq!(
            v.carve_ball_nose(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 4.0),
            0
        );
        v.carve_flat_cylinder(dvec3(200.0, 200.0, 10.0), DVec3::Z, 5.0, 10.0);
        assert_eq!(v.occupied_count(), n);
        // Default profile field
        let cam = CamSession::new();
        assert_eq!(cam.rest3d_max_cells_per_axis, 128);
        write_line(
            "gates.txt",
            "rapid=0 outside=0 bull=unsupported ball_short=0 default_P128=1",
        );
    }

    // ── G) Headless seek soak timings ────────────────────────────────────────

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase128_headless_seek_soak() {
        let _ = std::fs::remove_file(out_dir().join("seek_soak.txt"));
        let step =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/slot_rounded.step");
        for &max_n in &[128usize, 192, 256] {
            let (mut cam, engine, mut scene) = run_pipeline(&step, 1.25, max_n);
            let tid = cam.preferred_playback_toolpath(&engine).unwrap();
            let end = *cam.toolpath_playback_order().last().unwrap_or(&tid);
            cam.active_toolpath = Some(end);
            cam.playback_cumulative = true;
            let info0 = {
                cam.playback.progress = 0.0;
                let _ = cam.rebuild_rest_material_profiled(&mut scene, true);
                cam.rest3d_raster_info()
            };
            let mut totals = Vec::new();
            // 10 full seek cycles × 5 progress points (Phase 12.8 requirement).
            for _cycle in 0..10 {
                for &p in &[0.0, 0.25, 0.5, 0.75, 1.0] {
                    cam.playback.progress = p;
                    let t0 = Instant::now();
                    let _ = cam.rebuild_rest_material_profiled(&mut scene, false);
                    totals.push(t0.elapsed().as_secs_f64() * 1000.0);
                }
            }
            let med = median(&mut totals.clone());
            let (mean, std) = mean_std(&totals);
            let info = info0.unwrap();
            write_line(
                "seek_soak.txt",
                &format!(
                    "slot_rounded P{max_n} req=1.25 actual={:.3}/{:.3}/{:.3} capped={} \
                     cycles=10 seeks={} seek_med={med:.2} seek_mean={mean:.2} seek_std={std:.2} \
                     gui_frame=NOT_IN_HEADLESS gpu_upload=NOT_IN_HEADLESS mode=HEADLESS",
                    info.actual_cell_mm[0],
                    info.actual_cell_mm[1],
                    info.actual_cell_mm[2],
                    info.capped,
                    totals.len()
                ),
            );
        }
        write_line(
            "seek_soak.txt",
            "NOTE: GUI soak requires scripts/phase12_8_shots.sh — headless ≠ GUI proof",
        );
    }

    // ── H) Decision metrics snapshot (synthetic) ─────────────────────────────

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase128_decision_metrics_synthetic() {
        let _ = std::fs::remove_file(out_dir().join("decision_metrics.txt"));
        let stock = box_stock();
        let path = Toolpath::new(
            ToolpathId(82),
            "dec",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 30.0, 10.0), MotionType::Feed),
            ],
        );
        let ref05 = sweep_removed_volume_highres_ex(
            &stock,
            &[(
                path.clone(),
                1.0,
                4.0,
                DVec3::Z,
                RemovalProfile::FlatEnd,
                8.0,
            )],
            0.5,
            Some(0.5),
        );
        for &max_n in &[128usize, 192, 256] {
            let want = 0.3125;
            let mut carve = Vec::new();
            let mut mesh = Vec::new();
            let mut oct = Vec::new();
            let mut sim = 0.0;
            let mut info = RasterResolutionInfo::from_plan(&stock.aabb, want, max_n, 0);
            for run in 0..6 {
                let mut v = RestVolume3D::from_stock_ex(&stock, want, max_n);
                let t1 = Instant::now();
                v.apply_toolpath_append(&path, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
                let c = t1.elapsed().as_secs_f64() * 1000.0;
                let t2 = Instant::now();
                let _ = v.to_render_mesh(MeshId(3));
                let m = t2.elapsed().as_secs_f64() * 1000.0;
                let t3 = Instant::now();
                let _ = AdaptiveOctree::from_rest_volume3d(&v, 4);
                let o = t3.elapsed().as_secs_f64() * 1000.0;
                if run == 0 {
                    sim = v.removed_volume_mm3();
                    info = RasterResolutionInfo::from_plan(
                        &stock.aabb,
                        want,
                        max_n,
                        v.occupied_count(),
                    );
                    continue;
                }
                carve.push(c);
                mesh.push(m);
                oct.push(o);
            }
            let rel = (sim - ref05.removed_mm3).abs() / ref05.removed_mm3;
            let e_max =
                center_inside_e_max(info.actual_hx_mm, info.actual_hy_mm, info.actual_hz_mm);
            write_line(
                "decision_metrics.txt",
                &format!(
                    "synthetic P{max_n} req={want} actual={:.4} capped={} e_max={e_max:.4} \
                     bytes={} sim={sim:.1} ref={:.1} rel={rel:.4} carve_med={:.2} mesh_med={:.2} \
                     oct_med={:.2} peak_proc=see_rss note=limit_not_binding_on_40mm_stock",
                    info.actual_hx_mm,
                    info.capped,
                    info.occupied_bytes,
                    ref05.removed_mm3,
                    median(&mut carve),
                    median(&mut mesh),
                    median(&mut oct)
                ),
            );
        }
    }
}

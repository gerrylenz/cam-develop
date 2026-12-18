//! Phase 12.7 — raster resolution, geometric error bounds, reference convergence.
//!
//! Diagnostic / quantification only. Productive carve / CenterInside / axis-128 default unchanged.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::reference::{
        RasterResolutionInfo, center_inside_e_max, flat_end_on_segment_continuous,
        per_segment_flat_end_volumes, point_in_flat_end, spatial_disagreement_flat_end_at_points,
        spatial_disagreement_vs_highres, sweep_removed_volume_highres_ex,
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
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase12_7")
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

    fn feed_segments(path: &Toolpath) -> Vec<(DVec3, DVec3)> {
        path.points
            .windows(2)
            .filter(|w| w[1].motion == MotionType::Feed)
            .map(|w| (w[0].position, w[1].position))
            .collect()
    }

    /// U3 — rigorous bracket of the continuous FlatEnd sweep volume on the grid
    /// of `v` (virgin cells only): `(V_in, V_unc)`. With h = half cell diagonal,
    /// a cell is certainly cut when its centre lies in the sweep of the body
    /// shrunk by h (radius r−h, axial window [h, flute−h] above the tip), and
    /// possibly cut when its centre lies in the sweep grown by h (radius r+h,
    /// window [−h, flute+h]); shrunk⊕B(h) ⊆ body ⊆ grown⊖… so the true volume
    /// and any CenterInside raster of it lie in [V_in, V_in + V_unc].
    /// Exact for axis-parallel / axis-perpendicular segments. M36: oblique
    /// segments (ramp entries) are replaced by tool positions sampled every `s`;
    /// the "certainly cut" side stays a subset of the sweep (bodies at samples),
    /// the "possibly cut" side grows by `s/2` so it still contains the sweep.
    fn flatend_sweep_bracket(
        v: &RestVolume3D,
        segs: &[(DVec3, DVec3)],
        axis: DVec3,
        r: f64,
        flute: f64,
    ) -> (f64, f64) {
        let ax = axis.normalize();
        let h = 0.5 * v.cell_diag();
        let s_step = 0.25 * h;
        let mut exact: Vec<(DVec3, DVec3)> = Vec::new();
        let mut sampled = false;
        for (a, b) in segs {
            let d = *b - *a;
            let along = d.dot(ax).abs();
            let perp = (d - ax * d.dot(ax)).length();
            if along < 1e-9 || perp < 1e-9 {
                exact.push((*a, *b));
            } else {
                sampled = true;
                let n = (d.length() / s_step).ceil().max(1.0) as usize;
                for i in 0..=n {
                    let p = *a + d * (i as f64 / n as f64);
                    exact.push((p, p));
                }
            }
        }
        let segs = exact.as_slice();
        let h_out = if sampled { h + 0.5 * s_step } else { h };
        let cell_v = v.cell_volume_mm3();
        let (mut vin, mut vunc) = (0.0, 0.0);
        let shrunk_ok = r > h && flute > 2.0 * h;
        for iz in 0..v.nz {
            for iy in 0..v.ny {
                for ix in 0..v.nx {
                    if !v.is_occupied(ix, iy, iz) {
                        continue;
                    }
                    let c = v.cell_center(ix, iy, iz);
                    let inside = shrunk_ok
                        && segs.iter().any(|(a, b)| {
                            flat_end_on_segment_continuous(
                                c,
                                *a + ax * h,
                                *b + ax * h,
                                ax,
                                r - h,
                                flute - 2.0 * h,
                            )
                        });
                    if inside {
                        vin += cell_v;
                        continue;
                    }
                    let maybe = segs.iter().any(|(a, b)| {
                        flat_end_on_segment_continuous(
                            c,
                            *a - ax * h_out,
                            *b - ax * h_out,
                            ax,
                            r + h_out,
                            flute + 2.0 * h_out,
                        )
                    });
                    if maybe {
                        vunc += cell_v;
                    }
                }
            }
        }
        (vin, vunc)
    }

    fn multi_seg_path() -> Toolpath {
        Toolpath::new(
            ToolpathId(42),
            "fe_multi",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 30.0, 10.0), MotionType::Feed),
            ],
        )
    }

    // ── A) Raster resolution matrix ──────────────────────────────────────────

    #[test]
    fn phase127_raster_resolution_matrix() {
        let _ = std::fs::remove_file(out_dir().join("raster_matrix.txt"));
        let fixtures: &[(&str, &str)] = &[
            ("plan_rect", "testdata/phase8/plan_rect.step"),
            ("plan_circle", "testdata/phase8/plan_circle.step"),
            ("pocket_island", "testdata/phase8/pocket_island.step"),
            ("slot_rounded", "testdata/phase8/slot_rounded.step"),
            ("pocket_tilt_20", "testdata/phase9/pocket_tilt_20.step"),
            ("combined", "testdata/phase8/combined.step"),
            ("multi_orient", "testdata/phase9/multi_orient.step"),
            ("synthetic_40", ""),
        ];
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let want_cells = [2.5, 1.25, 0.625, 0.3125];

        for (name, rel) in fixtures {
            let stock = if rel.is_empty() {
                box_stock()
            } else {
                let (cam, _, _) = run_pipeline(&root.join(rel), 2.5);
                cam.stock.clone().unwrap()
            };
            let bounds = stock.aabb;
            for &want in &want_cells {
                let mut v = RestVolume3D::from_stock(&stock, want);
                let info = RasterResolutionInfo::from_plan(&bounds, want, 128, v.occupied_count());
                // Cross-check actual volume dims.
                assert_eq!(info.nx, v.nx);
                assert_eq!(info.ny, v.ny);
                assert_eq!(info.nz, v.nz);
                let c = v.cell_size();
                assert!((info.actual_hx_mm - c.x).abs() < 1e-9);
                write_line(
                    "raster_matrix.txt",
                    &format!(
                        "{name} req={want:.4} actual={:.4}/{:.4}/{:.4} grid={}x{}x{} cells={} \
                         occ={} bytes={} max_axis={} e_max={:.4} capped={}",
                        info.actual_hx_mm,
                        info.actual_hy_mm,
                        info.actual_hz_mm,
                        info.nx,
                        info.ny,
                        info.nz,
                        info.cell_count,
                        info.occupied_count,
                        info.occupied_bytes,
                        info.max_axis,
                        info.e_max_mm,
                        info.capped
                    ),
                );
                let _ = &mut v;
            }
        }
    }

    // ── B) Axis-limit study (diagnostic only; productive stays 128) ──────────

    #[test]
    fn phase127_axis_limit_study() {
        let _ = std::fs::remove_file(out_dir().join("axis_limit.txt"));
        let stock = box_stock();
        let path = multi_seg_path();
        let axis = DVec3::Z;
        let r = 4.0;
        let flute = 8.0;
        let want = 0.3125;
        for &max_n in &[128usize, 192, 256] {
            let t0 = Instant::now();
            let mut v = RestVolume3D::from_stock_ex(&stock, want, max_n);
            let init_ms = t0.elapsed().as_secs_f64() * 1000.0;
            let info =
                RasterResolutionInfo::from_plan(&stock.aabb, want, max_n, v.occupied_count());
            let before = v.occupied_count();
            let t1 = Instant::now();
            v.apply_toolpath_append(&path, 1.0, r, axis, RemovalProfile::FlatEnd, flute);
            let carve_ms = t1.elapsed().as_secs_f64() * 1000.0;
            let sim_rem = v.removed_volume_mm3();
            let t2 = Instant::now();
            let mesh = v.to_render_mesh(MeshId(127));
            let mesh_ms = t2.elapsed().as_secs_f64() * 1000.0;
            let t3 = Instant::now();
            let tree = crate::cam::octree::AdaptiveOctree::from_rest_volume3d(&v, 4);
            let oct_ms = t3.elapsed().as_secs_f64() * 1000.0;
            let ref0 = sweep_removed_volume_highres_ex(
                &stock,
                &[(path.clone(), 1.0, r, axis, RemovalProfile::FlatEnd, flute)],
                0.5,
                Some(0.5),
            );
            let rel = (sim_rem - ref0.removed_mm3).abs() / ref0.removed_mm3;
            // Seek-like rebuild timings (5 runs)
            let mut seek_ms = Vec::new();
            for _ in 0..5 {
                let mut vv = RestVolume3D::from_stock_ex(&stock, want, max_n);
                let ts = Instant::now();
                vv.apply_toolpath_append(&path, 0.5, r, axis, RemovalProfile::FlatEnd, flute);
                seek_ms.push(ts.elapsed().as_secs_f64() * 1000.0);
            }
            let med_seek = median(&mut seek_ms);
            write_line(
                "axis_limit.txt",
                &format!(
                    "max_n={max_n} req={want} actual={:.4}/{:.4}/{:.4} grid={}x{}x{} capped={} \
                     e_max={:.4} occ_bytes={} init_ms={init_ms:.2} carve_ms={carve_ms:.2} \
                     mesh_ms={mesh_ms:.2} verts={} oct_ms={oct_ms:.2} nodes={} \
                     sim_mm3={sim_rem:.1} ref_mm3={:.1} rel={rel:.4} seek50_med={med_seek:.2} \
                     before={before} after={}",
                    info.actual_hx_mm,
                    info.actual_hy_mm,
                    info.actual_hz_mm,
                    info.nx,
                    info.ny,
                    info.nz,
                    info.capped,
                    info.e_max_mm,
                    info.occupied_bytes,
                    mesh.vertices.len(),
                    tree.node_count(),
                    ref0.removed_mm3,
                    v.occupied_count()
                ),
            );
            assert!(info.max_axis <= max_n);
        }

        // Large fixture where 128 caps fine requests (slot_rounded AABB).
        let slot_bounds = Aabb {
            min: dvec3(-2.0, -2.0, -2.0),
            max: dvec3(152.0, 62.0, 20.0),
        };
        for &want in &[0.625, 0.3125] {
            for &max_n in &[128usize, 192, 256] {
                let info = RasterResolutionInfo::from_plan(&slot_bounds, want, max_n, 0);
                write_line(
                    "axis_limit.txt",
                    &format!(
                        "slot_plan req={want} max_n={max_n} actual={:.4}/{:.4}/{:.4} \
                         grid={}x{}x{} capped={} e_max={:.4} cells={}",
                        info.actual_hx_mm,
                        info.actual_hy_mm,
                        info.actual_hz_mm,
                        info.nx,
                        info.ny,
                        info.nz,
                        info.capped,
                        info.e_max_mm,
                        info.cell_count
                    ),
                );
            }
        }
    }

    // ── C) Reference convergence ─────────────────────────────────────────────

    #[test]
    fn phase127_reference_convergence() {
        let _ = std::fs::remove_file(out_dir().join("ref_convergence.txt"));
        let stock = box_stock();
        let path = multi_seg_path();
        let paths = [(
            path.clone(),
            1.0,
            4.0,
            DVec3::Z,
            RemovalProfile::FlatEnd,
            8.0,
        )];
        let spatials = [1.0, 0.5, 0.25, 0.125];
        let path_steps = [None, Some(1.0), Some(0.5), Some(0.25)];
        let mut prev: Option<f64> = None;
        for &sc in &spatials {
            let cells = {
                let s = stock.aabb.size();
                let nx = ((s.x / sc).ceil() as usize).clamp(4, 512);
                let ny = ((s.y / sc).ceil() as usize).clamp(4, 512);
                let nz = ((s.z / sc).ceil() as usize).clamp(4, 512);
                nx * ny * nz
            };
            if cells > 4_000_000 {
                write_line(
                    "ref_convergence.txt",
                    &format!("multi_seg spatial={sc} SKIP cells={cells}"),
                );
                continue;
            }
            for &ps in &path_steps {
                let r = sweep_removed_volume_highres_ex(&stock, &paths, sc, ps);
                let delta = prev.map(|p| (r.removed_mm3 - p).abs() / p.max(1e-9));
                write_line(
                    "ref_convergence.txt",
                    &format!(
                        "multi_seg spatial={sc:.3} path_step={:?} removed={:.3} grid={:?} \
                         e_max={:.4} delta_rel={:?}",
                        r.path_step_mm, r.removed_mm3, r.grid, r.e_max_mm, delta
                    ),
                );
                if ps.is_none() {
                    prev = Some(r.removed_mm3);
                }
            }
        }
        // Converged: 1.0→0.5 and 0.5→0.25 within a few percent.
        let a = sweep_removed_volume_highres_ex(&stock, &paths, 1.0, Some(0.5));
        let b = sweep_removed_volume_highres_ex(&stock, &paths, 0.5, Some(0.5));
        let c = sweep_removed_volume_highres_ex(&stock, &paths, 0.25, Some(0.25));
        let d_ab = (a.removed_mm3 - b.removed_mm3).abs() / b.removed_mm3;
        let d_bc = (b.removed_mm3 - c.removed_mm3).abs() / c.removed_mm3;
        write_line(
            "ref_convergence.txt",
            &format!(
                "VERDICT multi_seg converged_1to05={} d={d_ab:.4} converged_05to025={} d={d_bc:.4} \
                 gold_ok={}",
                d_ab < 0.02,
                d_bc < 0.02,
                d_ab < 0.02 && d_bc < 0.02
            ),
        );
        assert!(d_ab < 0.02, "reference must stabilize 1.0→0.5, got {d_ab}");
    }

    #[test]
    fn phase127_slot_rounded_reproduce_and_cause() {
        let _ = std::fs::remove_file(out_dir().join("slot_rounded.txt"));
        let step =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/slot_rounded.step");
        let (mut cam, engine, mut scene) = run_pipeline(&step, 2.5);
        // The slot's own path (the preferred one may be a finishing pass of
        // the slot-end pockets, depending on the tool table).
        let tid = engine
            .operations
            .iter()
            .find(|o| o.kind == crate::cam::operations::OperationKind::SlotMilling)
            .and_then(|o| o.toolpath_id)
            .unwrap();
        cam.active_toolpath = Some(tid);
        // Single preferred path (same as Phase 12.2/12.3) — not full cumulative.
        cam.playback_cumulative = false;
        cam.playback.progress = 1.0;
        let _ = cam.rebuild_rest_material_profiled(&mut scene, true);
        let stock = cam.stock.as_ref().unwrap().clone();
        let path = cam.toolpaths.get(&tid).unwrap().clone();
        let r = cam.toolpath_radius(tid).unwrap_or(2.0);
        let flute = cam.toolpath_flute_length_of(tid).unwrap_or(16.0);
        let axis = cam.toolpath_cut_frame(tid).map(|f| f.z).unwrap_or(DVec3::Z);
        let v = cam.rest3d.as_ref().unwrap();
        let c = v.cell_size();
        let sim = v.removed_volume_mm3();
        let info = RasterResolutionInfo::from_plan(&stock.aabb, 2.5, 128, v.occupied_count());

        let ref1 = sweep_removed_volume_highres_ex(
            &stock,
            &[(path.clone(), 1.0, r, axis, RemovalProfile::FlatEnd, flute)],
            1.0,
            Some(1.0),
        );
        let ref05 = sweep_removed_volume_highres_ex(
            &stock,
            &[(path.clone(), 1.0, r, axis, RemovalProfile::FlatEnd, flute)],
            0.5,
            Some(1.0),
        );
        let rel = (sim - ref1.removed_mm3).abs() / ref1.removed_mm3;

        // U3 — the former fixed expectation (26.8 % ± 5 % against `ref1`) mixed
        // a 1 mm-path-step reference with a value measured against the Phase
        // 12.2 baseline (default path step = R/2 = 2 mm) *and* the pre-U4
        // FlatEnd model (body tip→tip−axis·flute). Three independent proofs
        // replace it:
        //
        // (1) Historic value reproduced with its own configuration: pre-U4
        //     body = U4 body with the axis reversed (tip + (−axis)·flute), on
        //     the 2.5 mm sim grid vs the 2 mm-step baseline reference.
        let mut hist = RestVolume3D::from_stock(&stock, 2.5);
        hist.apply_toolpath_append(&path, 1.0, r, -axis, RemovalProfile::FlatEnd, flute);
        let hist_sim = hist.removed_volume_mm3();
        let hist_ref = sweep_removed_volume_highres_ex(
            &stock,
            &[(path.clone(), 1.0, r, -axis, RemovalProfile::FlatEnd, flute)],
            1.0,
            None,
        );
        assert!(
            (hist_ref.path_step_mm - 0.5 * r).abs() < 1e-9,
            "baseline step = R/2"
        );
        let hist_rel = (hist_sim - hist_ref.removed_mm3).abs() / hist_ref.removed_mm3;
        // The 26.8 % were measured with the Ø8 on the centre line; the slot
        // now takes the next smaller cutter and widens to its walls
        // (2026-12-18), so the historic value holds only for that cutter.
        assert!(
            (r - 4.0).abs() > 1e-9 || (hist_rel - 0.268).abs() < 0.05,
            "historic 26.8 % not reproduced: {:.2} % sim={hist_sim} ref={}",
            hist_rel * 100.0,
            hist_ref.removed_mm3
        );

        // (2) Reference converged in the path step from 1 mm on (U4 body).
        let ref_step = |step: f64| {
            sweep_removed_volume_highres_ex(
                &stock,
                &[(path.clone(), 1.0, r, axis, RemovalProfile::FlatEnd, flute)],
                1.0,
                Some(step),
            )
            .removed_mm3
        };
        let (r2, r05, r025) = (ref_step(2.0), ref_step(0.5), ref_step(0.25));
        let conv = (ref1.removed_mm3 - r05).abs().max((r05 - r025).abs()) / r025;
        assert!(
            conv < 0.005,
            "reference not converged from 1 mm step: 2.0={r2} 1.0={} 0.5={r05} 0.25={r025}",
            ref1.removed_mm3
        );

        // (3) Raster bound: on the 2.5 mm grid the true swept volume V and the
        //     CenterInside sim both lie in [V_in, V_in + V_unc] (cells certainly
        //     inside / possibly cut, see `flatend_sweep_bracket`); the same
        //     bracket on the 1 mm reference grid bounds the reference. Hence
        //     |sim − ref| ≤ V_unc(2.5) + V_unc(1.0).
        let segs_b = feed_segments(&path);
        let b25 = flatend_sweep_bracket(
            &RestVolume3D::from_stock(&stock, 2.5),
            &segs_b,
            axis,
            r,
            flute,
        );
        let b10 = flatend_sweep_bracket(
            &RestVolume3D::from_stock(&stock, 1.0),
            &segs_b,
            axis,
            r,
            flute,
        );
        assert!(
            sim >= b25.0 - 1e-6 && sim <= b25.0 + b25.1 + 1e-6,
            "sim {sim} outside 2.5 mm bracket [{}, {}]",
            b25.0,
            b25.0 + b25.1
        );
        let bound = b25.1 + b10.1;
        assert!(
            (sim - ref1.removed_mm3).abs() <= bound,
            "|sim−ref| = {} exceeds raster bound {bound}",
            (sim - ref1.removed_mm3).abs()
        );
        write_line(
            "slot_rounded.txt",
            &format!(
                "U3 hist_sim={hist_sim:.1} hist_ref={:.1} hist_rel={hist_rel:.4} \
                 ref_step2={r2:.1} ref_step1={:.1} ref_step05={r05:.1} ref_step025={r025:.1} conv={conv:.5} \
                 sim={sim:.1} rel={rel:.4} bracket25=[{:.1},{:.1}] bracket10=[{:.1},{:.1}] bound={bound:.1}",
                hist_ref.removed_mm3,
                ref1.removed_mm3,
                b25.0,
                b25.0 + b25.1,
                b10.0,
                b10.0 + b10.1
            ),
        );

        // Spatial at sim centres vs continuous
        let segs = feed_segments(&path);
        let mut pts = Vec::new();
        let before_snap = {
            // virgin for comparison: rebuild virgin then carve tracking
            let mut virgin = RestVolume3D::from_stock(&stock, 2.5);
            let virgin_occ = virgin.occupancy_snapshot();
            virgin.apply_toolpath_append(&path, 1.0, r, axis, RemovalProfile::FlatEnd, flute);
            for iz in 0..virgin.nz {
                for iy in 0..virgin.ny {
                    for ix in 0..virgin.nx {
                        let i = ix + iy * virgin.nx + iz * virgin.nx * virgin.ny;
                        if !virgin_occ[i] {
                            continue;
                        }
                        let p = virgin.cell_center(ix, iy, iz);
                        let sim_carved = !virgin.is_occupied(ix, iy, iz);
                        pts.push((p, sim_carved));
                    }
                }
            }
            virgin
        };
        let spat = spatial_disagreement_flat_end_at_points(
            &pts,
            &segs,
            axis,
            r,
            flute,
            before_snap.cell_volume_mm3(),
        );

        // Finer highres spatial vs sim occupancy
        let spat_hr = spatial_disagreement_vs_highres(
            &stock,
            &[(path.clone(), 1.0, r, axis, RemovalProfile::FlatEnd, flute)],
            1.0,
            Some(1.0),
            &|p| cam.rest3d.as_ref().unwrap().contains_world(p),
        );

        // Resolution sweep: does finer productive cell reduce volume gap?
        let mut res_rows = Vec::new();
        for &want in &[2.5, 1.25, 0.625] {
            let mut vv = RestVolume3D::from_stock(&stock, want);
            vv.apply_toolpath_append(&path, 1.0, r, axis, RemovalProfile::FlatEnd, flute);
            let ri = RasterResolutionInfo::from_plan(&stock.aabb, want, 128, vv.occupied_count());
            let s = vv.removed_volume_mm3();
            let rel_s = (s - ref05.removed_mm3).abs() / ref05.removed_mm3;
            res_rows.push((want, ri.actual_hx_mm, ri.capped, s, rel_s));
            write_line(
                "slot_rounded.txt",
                &format!(
                    "res_sweep req={want} actual={:.3} capped={} sim={s:.1} rel_vs_ref05={rel_s:.4}",
                    ri.actual_hx_mm, ri.capped
                ),
            );
        }

        write_line(
            "slot_rounded.txt",
            &format!(
                "BASE sim={sim:.1} ref1={:.1} ref05={:.1} rel={rel:.4} \
                 actual={:.3}/{:.3}/{:.3} grid={}x{}x{} e_max={:.3} capped={} \
                 spat_agree={} sim_only={} ref_only={} \
                 hr_false_empty={:.1} hr_false_occ={:.1} hr_sim_only={} hr_ref_only={}",
                ref1.removed_mm3,
                ref05.removed_mm3,
                c.x,
                c.y,
                c.z,
                info.nx,
                info.ny,
                info.nz,
                info.e_max_mm,
                info.capped,
                spat.agree(),
                spat.sim_only,
                spat.ref_only,
                spat_hr.false_empty_mm3,
                spat_hr.false_occupied_mm3,
                spat_hr.sim_only,
                spat_hr.ref_only
            ),
        );
        assert!(
            spat.agree(),
            "sim cell centres must AGREE with continuous FlatEnd (predicate OK)"
        );
        // Cause class: CenterInside / coarse grid — finer cells should reduce gap or hit cap.
        let rel_coarse = res_rows[0].4;
        let rel_fine = res_rows.last().unwrap().4;
        write_line(
            "slot_rounded.txt",
            &format!(
                "CAUSE center_inside_coarse_grid spat_agree=1 finer_helps={} rel_2.5={rel_coarse:.4} \
                 rel_finest={rel_fine:.4}",
                rel_fine + 0.01 < rel_coarse
            ),
        );
    }

    #[test]
    fn phase127_flatend_multiseg_cause() {
        let _ = std::fs::remove_file(out_dir().join("flatend_multiseg.txt"));
        let stock = box_stock();
        let path = multi_seg_path();
        let axis = DVec3::Z;
        let r = 4.0;
        let flute = 8.0;
        let mut v = RestVolume3D::from_stock(&stock, 1.25);
        v.apply_toolpath_append(&path, 1.0, r, axis, RemovalProfile::FlatEnd, flute);
        let sim = v.removed_volume_mm3();
        let ref05 = sweep_removed_volume_highres_ex(
            &stock,
            &[(path.clone(), 1.0, r, axis, RemovalProfile::FlatEnd, flute)],
            0.5,
            Some(0.5),
        );
        let rel = (sim - ref05.removed_mm3).abs() / ref05.removed_mm3;
        assert!(
            (rel - 0.113).abs() < 0.03,
            "multi-seg ~11.3% expected, got {:.2}%",
            rel * 100.0
        );

        let rows = per_segment_flat_end_volumes(&stock, &path, r, axis, flute, 0.5, 0.5);
        assert_eq!(rows.len(), 2);
        let union = rows.last().unwrap().union_mm3;
        let alone_sum: f64 = rows.iter().map(|x| x.alone_mm3).sum();
        let overlap_sum: f64 = rows.iter().map(|x| x.overlap_mm3).sum();
        assert!((union - (alone_sum - overlap_sum)).abs() < 1e-6);
        assert!((union - ref05.removed_mm3).abs() < 1e-6);

        // Spatial at sim centres
        let segs = feed_segments(&path);
        let mut virgin = RestVolume3D::from_stock(&stock, 1.25);
        let snap = virgin.occupancy_snapshot();
        virgin.apply_toolpath_append(&path, 1.0, r, axis, RemovalProfile::FlatEnd, flute);
        let mut pts = Vec::new();
        for iz in 0..virgin.nz {
            for iy in 0..virgin.ny {
                for ix in 0..virgin.nx {
                    let i = ix + iy * virgin.nx + iz * virgin.nx * virgin.ny;
                    if !snap[i] {
                        continue;
                    }
                    pts.push((
                        virgin.cell_center(ix, iy, iz),
                        !virgin.is_occupied(ix, iy, iz),
                    ));
                }
            }
        }
        let spat = spatial_disagreement_flat_end_at_points(
            &pts,
            &segs,
            axis,
            r,
            flute,
            virgin.cell_volume_mm3(),
        );
        assert!(spat.agree());

        let spat_hr = spatial_disagreement_vs_highres(
            &stock,
            &[(path.clone(), 1.0, r, axis, RemovalProfile::FlatEnd, flute)],
            0.5,
            Some(0.5),
            &|p| virgin.contains_world(p),
        );

        // Resolution effect
        for &want in &[2.5, 1.25, 0.625, 0.3125] {
            let mut vv = RestVolume3D::from_stock(&stock, want);
            vv.apply_toolpath_append(&path, 1.0, r, axis, RemovalProfile::FlatEnd, flute);
            let ri = RasterResolutionInfo::from_plan(&stock.aabb, want, 128, vv.occupied_count());
            let s = vv.removed_volume_mm3();
            let rel_s = (s - ref05.removed_mm3).abs() / ref05.removed_mm3;
            write_line(
                "flatend_multiseg.txt",
                &format!(
                    "req={want} actual={:.4} capped={} sim={s:.1} rel={rel_s:.4} e_max={:.4}",
                    ri.actual_hx_mm, ri.capped, ri.e_max_mm
                ),
            );
        }
        // Higher axis limit at fine request
        for &max_n in &[128usize, 192, 256] {
            let mut vv = RestVolume3D::from_stock_ex(&stock, 0.3125, max_n);
            vv.apply_toolpath_append(&path, 1.0, r, axis, RemovalProfile::FlatEnd, flute);
            let ri =
                RasterResolutionInfo::from_plan(&stock.aabb, 0.3125, max_n, vv.occupied_count());
            let s = vv.removed_volume_mm3();
            let rel_s = (s - ref05.removed_mm3).abs() / ref05.removed_mm3;
            write_line(
                "flatend_multiseg.txt",
                &format!(
                    "limit_study max_n={max_n} actual={:.4} capped={} sim={s:.1} rel={rel_s:.4}",
                    ri.actual_hx_mm, ri.capped
                ),
            );
        }

        write_line(
            "flatend_multiseg.txt",
            &format!(
                "BASE sim={sim:.1} ref={:.1} rel={rel:.4} union={union:.1} alone_sum={alone_sum:.1} \
                 overlap_sum={overlap_sum:.1} spat_agree={} hr_false_empty={:.1} hr_false_occ={:.1} \
                 CAUSE=center_inside_coarse_grid",
                ref05.removed_mm3,
                spat.agree(),
                spat_hr.false_empty_mm3,
                spat_hr.false_occupied_mm3
            ),
        );
    }

    // ── D) Fixture geometry matrix ───────────────────────────────────────────

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase127_fixture_geometry_matrix_plan_rect() {
        fixture_geometry_case("plan_rect", "testdata/phase8/plan_rect.step");
    }

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase127_fixture_geometry_matrix_plan_circle() {
        fixture_geometry_case("plan_circle", "testdata/phase8/plan_circle.step");
    }

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase127_fixture_geometry_matrix_pocket_island() {
        fixture_geometry_case("pocket_island", "testdata/phase8/pocket_island.step");
    }

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase127_fixture_geometry_matrix_slot_rounded() {
        fixture_geometry_case("slot_rounded", "testdata/phase8/slot_rounded.step");
    }

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase127_fixture_geometry_matrix_pocket_tilt_20() {
        fixture_geometry_case("pocket_tilt_20", "testdata/phase9/pocket_tilt_20.step");
    }

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase127_fixture_geometry_matrix_combined() {
        fixture_geometry_case("combined", "testdata/phase8/combined.step");
    }

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase127_fixture_geometry_matrix_multi_orient() {
        fixture_geometry_case("multi_orient", "testdata/phase9/multi_orient.step");
    }

    /// One fixture of the geometry matrix (one test per fixture so the
    /// fixtures run in parallel processes; each writes its own report file).
    fn fixture_geometry_case(name: &str, rel: &str) {
        let file = format!("fixture_matrix_{name}.txt");
        let _ = std::fs::remove_file(out_dir().join(&file));
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        {
            let (mut cam, engine, mut scene) = run_pipeline(&root.join(rel), 2.5);
            let tid = match cam
                .preferred_playback_toolpath(&engine)
                .or_else(|| cam.toolpaths.keys().next().copied())
            {
                Some(t) => t,
                None => {
                    write_line(&file, &format!("{name} SKIP no_toolpath"));
                    return;
                }
            };
            cam.active_toolpath = Some(tid);
            cam.playback_cumulative = false;
            cam.playback.progress = 1.0;
            let _ = cam.rebuild_rest_material_profiled(&mut scene, true);
            let stock = cam.stock.as_ref().unwrap();
            let path = cam.toolpaths.get(&tid).unwrap();
            let radius = cam.toolpath_radius(tid).unwrap_or(3.0);
            let flute = cam.toolpath_flute_length_of(tid).unwrap_or(16.0);
            let axis = cam.toolpath_cut_frame(tid).map(|f| f.z).unwrap_or(DVec3::Z);
            let profile = RemovalProfile::FlatEnd;
            let v = cam.rest3d.as_ref().unwrap();
            let c = v.cell_size();
            let sim = v.removed_volume_mm3();
            let occ_before = v.virgin_occupied_count();
            let occ_after = v.occupied_count();
            let feed_n = path
                .points
                .windows(2)
                .filter(|w| w[1].motion == MotionType::Feed)
                .count();
            let size = stock.aabb.size();

            let ref_cell = 1.0;
            let cells_est = {
                let nx = ((size.x / ref_cell).ceil() as usize).clamp(4, 512);
                let ny = ((size.y / ref_cell).ceil() as usize).clamp(4, 512);
                let nz = ((size.z / ref_cell).ceil() as usize).clamp(4, 512);
                nx * ny * nz
            };
            let (ref_mm3, spat) = if cells_est <= 4_000_000 {
                let rf = sweep_removed_volume_highres_ex(
                    stock,
                    &[(path.clone(), 1.0, radius, axis, profile, flute)],
                    ref_cell,
                    Some(1.0),
                );
                let sp = spatial_disagreement_vs_highres(
                    stock,
                    &[(path.clone(), 1.0, radius, axis, profile, flute)],
                    ref_cell,
                    Some(1.0),
                    &|p| v.contains_world(p),
                );
                (rf.removed_mm3, sp)
            } else {
                write_line(&file, &format!("{name} REF_SKIP cells_est={cells_est}"));
                return;
            };
            let abs = (sim - ref_mm3).abs();
            let rel = if ref_mm3 > 1e-9 { abs / ref_mm3 } else { 0.0 };
            write_line(
                &file,
                &format!(
                    "{name} stock={:.1}x{:.1}x{:.1} paths=1 segs={feed_n} tool=FlatEnd r={radius} \
                     flute={flute} actual={:.3}/{:.3}/{:.3} grid={}x{}x{} e_max={:.3} \
                     occ0={occ_before} occ1={occ_after} sim={sim:.1} ref={ref_mm3:.1} \
                     abs={abs:.1} rel={rel:.4} false_empty={:.1} false_occ={:.1} \
                     sim_only={} ref_only={}",
                    size.x,
                    size.y,
                    size.z,
                    c.x,
                    c.y,
                    c.z,
                    v.nx,
                    v.ny,
                    v.nz,
                    center_inside_e_max(c.x, c.y, c.z),
                    spat.false_empty_mm3,
                    spat.false_occupied_mm3,
                    spat.sim_only,
                    spat.ref_only
                ),
            );
        }
    }

    // ── E) Isolated alternative classification (NOT productive) ──────────────

    #[test]
    fn phase127_alt_classification_diagnostic_only() {
        // Corner-any-inside: remove cell if ANY corner is inside tool solid.
        // Diagnostic only — does not change VoxelCarveClass.
        let stock = box_stock();
        let path = multi_seg_path();
        let axis = DVec3::Z;
        let r = 4.0;
        let flute = 8.0;
        let mut center = RestVolume3D::from_stock(&stock, 1.25);
        center.apply_toolpath_append(&path, 1.0, r, axis, RemovalProfile::FlatEnd, flute);
        let sim_c = center.removed_volume_mm3();

        let segs = feed_segments(&path);
        let mut corner_carved = 0usize;
        let virgin = RestVolume3D::from_stock(&stock, 1.25);
        let hx = virgin.cell_size().x;
        let hy = virgin.cell_size().y;
        let hz = virgin.cell_size().z;
        for iz in 0..virgin.nz {
            for iy in 0..virgin.ny {
                for ix in 0..virgin.nx {
                    if !virgin.is_occupied(ix, iy, iz) {
                        continue;
                    }
                    let c0 = virgin.cell_center(ix, iy, iz);
                    let corners = [
                        c0 + dvec3(-hx, -hy, -hz) * 0.5,
                        c0 + dvec3(hx, -hy, -hz) * 0.5,
                        c0 + dvec3(-hx, hy, -hz) * 0.5,
                        c0 + dvec3(hx, hy, -hz) * 0.5,
                        c0 + dvec3(-hx, -hy, hz) * 0.5,
                        c0 + dvec3(hx, -hy, hz) * 0.5,
                        c0 + dvec3(-hx, hy, hz) * 0.5,
                        c0 + dvec3(hx, hy, hz) * 0.5,
                        c0,
                    ];
                    let hit = corners.iter().any(|&p| {
                        segs.iter()
                            .any(|&(a, b)| flat_end_on_segment_continuous(p, a, b, axis, r, flute))
                    });
                    if hit {
                        corner_carved += 1;
                    }
                }
            }
        }
        let corner_mm3 = corner_carved as f64 * virgin.cell_volume_mm3();
        let ref05 = sweep_removed_volume_highres_ex(
            &stock,
            &[(path, 1.0, r, axis, RemovalProfile::FlatEnd, flute)],
            0.5,
            Some(0.5),
        );
        let rel_c = (sim_c - ref05.removed_mm3).abs() / ref05.removed_mm3;
        let rel_corner = (corner_mm3 - ref05.removed_mm3).abs() / ref05.removed_mm3;
        write_line(
            "alt_class.txt",
            &format!(
                "center_inside_mm3={sim_c:.1} rel={rel_c:.4} corner_any_mm3={corner_mm3:.1} \
                 rel={rel_corner:.4} ref={:.1} NOTE=diagnostic_only_no_product_change",
                ref05.removed_mm3
            ),
        );
        // Document only — may overshoot; not adopted.
        assert!(corner_mm3 >= sim_c - 1e-6);
    }

    // ── F) Performance at resolutions ────────────────────────────────────────

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase127_perf_resolution() {
        let _ = std::fs::remove_file(out_dir().join("perf.txt"));
        let stock = box_stock();
        let path = multi_seg_path();
        for &want in &[2.5, 1.25, 0.625, 0.3125] {
            let mut init = Vec::new();
            let mut carve = Vec::new();
            let mut mesh = Vec::new();
            let mut oct = Vec::new();
            let mut snap = Vec::new();
            let mut info_bytes = 0usize;
            for run in 0..6 {
                let t0 = Instant::now();
                let mut v = RestVolume3D::from_stock(&stock, want);
                let i_ms = t0.elapsed().as_secs_f64() * 1000.0;
                info_bytes = v.occupied_storage_bytes();
                let t1 = Instant::now();
                v.apply_toolpath_append(&path, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
                let c_ms = t1.elapsed().as_secs_f64() * 1000.0;
                let t2 = Instant::now();
                let _m = v.to_render_mesh(MeshId(128));
                let m_ms = t2.elapsed().as_secs_f64() * 1000.0;
                let t3 = Instant::now();
                let _o = crate::cam::octree::AdaptiveOctree::from_rest_volume3d(&v, 4);
                let o_ms = t3.elapsed().as_secs_f64() * 1000.0;
                let t4 = Instant::now();
                let _s = std::sync::Arc::new(v.clone());
                let s_ms = t4.elapsed().as_secs_f64() * 1000.0;
                if run == 0 {
                    continue; // warm-up
                }
                init.push(i_ms);
                carve.push(c_ms);
                mesh.push(m_ms);
                oct.push(o_ms);
                snap.push(s_ms);
            }
            let (mi, si) = mean_std(&init);
            let (mc, sc) = mean_std(&carve);
            let ri = RasterResolutionInfo::from_plan(&stock.aabb, want, 128, 0);
            write_line(
                "perf.txt",
                &format!(
                    "req={want} actual={:.4} capped={} bytes={info_bytes} \
                     init_mean={mi:.2} init_std={si:.2} carve_mean={mc:.2} carve_std={sc:.2} \
                     mesh_med={:.2} oct_med={:.2} snap_med={:.2} shared_arc=1 peak_mem=NOT_AVAILABLE",
                    ri.actual_hx_mm,
                    ri.capped,
                    median(&mut mesh),
                    median(&mut oct),
                    median(&mut snap)
                ),
            );
        }
    }

    // ── G) Geometry regressions (gates unchanged) ────────────────────────────

    #[test]
    fn phase127_geometry_regressions() {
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
        // Analytic cylinder
        let mut v2 = RestVolume3D::from_stock(&stock, 1.25);
        let before = v2.remaining_volume_mm3();
        v2.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let analytic = std::f64::consts::PI * 25.0 * 10.0;
        let rem = before - v2.remaining_volume_mm3();
        assert!((rem - analytic).abs() / analytic < 0.55);
        // Outside stock
        let mut v3 = RestVolume3D::from_stock(&stock, 2.0);
        let n3 = v3.occupied_count();
        v3.carve_flat_cylinder(dvec3(200.0, 200.0, 10.0), DVec3::Z, 5.0, 10.0);
        assert_eq!(v3.occupied_count(), n3);
        // U4: shank beyond the flute (tip 10 + flute 8 → z > 18) and material
        // below the tip are outside the cutting body; inside the flute is in.
        assert!(!point_in_flat_end(
            dvec3(20.0, 20.0, 19.0),
            dvec3(20.0, 20.0, 10.0),
            DVec3::Z,
            5.0,
            8.0
        ));
        assert!(!point_in_flat_end(
            dvec3(20.0, 20.0, 5.0),
            dvec3(20.0, 20.0, 10.0),
            DVec3::Z,
            5.0,
            8.0
        ));
        assert!(point_in_flat_end(
            dvec3(20.0, 20.0, 15.0),
            dvec3(20.0, 20.0, 10.0),
            DVec3::Z,
            5.0,
            8.0
        ));
        // A→B→A bit equality
        let mut cam = CamSession::new();
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 2.0));
        let bits_a = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        cam.rest3d
            .as_mut()
            .unwrap()
            .carve_sphere(dvec3(10.0, 10.0, 10.0), 4.0);
        let bits_b = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        assert_ne!(bits_a, bits_b);
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 2.0));
        assert_eq!(bits_a, cam.rest3d.as_ref().unwrap().occupancy_snapshot());
        write_line("regressions.txt", "gates_ok=1 analytic_ok=1 aba_bits=1");
    }

    // ── H) Productive architecture preserved ─────────────────────────────────

    #[test]
    fn phase127_architecture_preserved() {
        // Productive from_stock still uses 128.
        let stock = box_stock();
        let v = RestVolume3D::from_stock(&stock, 0.3125);
        assert!(v.nx <= 128 && v.ny <= 128 && v.nz <= 128);
        // Arc snapshot still shared
        let c = v.clone();
        assert!(v.shares_occupied_storage_with(&c));
        // Octree still derived / async path intact
        let mut cam = CamSession::new();
        cam.stock = Some(stock);
        cam.rest3d = Some(v);
        cam.show_octree = true;
        cam.octree_max_depth = 4;
        assert!(cam.request_octree_async() || cam.octree_lifecycle().is_building());
        write_line(
            "architecture.txt",
            &format!(
                "prod_max_axis=128 arc_shared=1 async_request=1 peak={}",
                cam.octree_async_timings.worker_peak.max(1)
            ),
        );
    }
}

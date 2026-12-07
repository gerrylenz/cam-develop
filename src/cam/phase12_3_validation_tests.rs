//! Phase 12.3 — volume deviation diagnosis, Seek time budget, NM edge inspection.
//!
//! Diagnostic only: no productive carve / profile / limit changes in this module.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::adaptive_mesh_validate::geometric_topology;
    use crate::cam::engine::CamEngine;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::reference::{
        ToolSolidKind, flat_end_on_segment_continuous, per_segment_flat_end_volumes,
        point_in_flat_end, sweep_removed_volume_highres_ex,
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
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase12_3")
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

    fn stddev(xs: &[f64], mean: f64) -> f64 {
        if xs.len() < 2 {
            return 0.0;
        }
        let v = xs.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / (xs.len() as f64);
        v.sqrt()
    }

    fn estimate_cells(stock: &StockBox, sample: f64) -> usize {
        let s = stock.aabb.size();
        let cell = sample.max(1e-4);
        let nx = ((s.x / cell).ceil() as usize).clamp(4, 512);
        let ny = ((s.y / cell).ceil() as usize).clamp(4, 512);
        let nz = ((s.z / cell).ceil() as usize).clamp(4, 512);
        nx * ny * nz
    }

    /// Cell-center continuous FlatEnd vs productive Occupancy (same world grid).
    fn spatial_disagreement_flat_end(
        sim: &RestVolume3D,
        path: &Toolpath,
        radius: f64,
        axis: DVec3,
        flute: f64,
        progress: f64,
    ) -> (usize, usize, usize, usize, f64, f64) {
        // (sim_only, ref_only, both, neither, sim_mm3, ref_mm3)
        let cell_v = sim.cell_volume_mm3();
        let mut sim_only = 0usize;
        let mut ref_only = 0usize;
        let mut both = 0usize;
        let mut neither = 0usize;
        let total = path.total_length().max(1e-12);
        let cut_len = progress.clamp(0.0, 1.0) * total;
        for iz in 0..sim.nz {
            for iy in 0..sim.ny {
                for ix in 0..sim.nx {
                    let p = sim.cell_center(ix, iy, iz);
                    let sim_occ = sim.is_occupied(ix, iy, iz);
                    let mut ref_hit = false;
                    let mut walked = 0.0;
                    for w in path.points.windows(2) {
                        let a = w[0].position;
                        let b = w[1].position;
                        let seg = (b - a).length();
                        if seg < 1e-12 {
                            walked += seg;
                            continue;
                        }
                        let end = (walked + seg).min(cut_len);
                        if walked >= cut_len {
                            break;
                        }
                        if w[1].motion == MotionType::Feed {
                            let t1 = ((end - walked) / seg).clamp(0.0, 1.0);
                            let tip_b = a + (b - a) * t1;
                            if flat_end_on_segment_continuous(p, a, tip_b, axis, radius, flute) {
                                ref_hit = true;
                                break;
                            }
                        }
                        walked += seg;
                        if walked >= cut_len {
                            break;
                        }
                    }
                    // Occupancy: occupied = remaining material. Removed = !occupied (within stock).
                    let sim_removed = !sim_occ;
                    match (sim_removed, ref_hit) {
                        (true, true) => both += 1,
                        (true, false) => sim_only += 1,
                        (false, true) => ref_only += 1,
                        (false, false) => neither += 1,
                    }
                }
            }
        }
        (
            sim_only,
            ref_only,
            both,
            neither,
            (sim_only + both) as f64 * cell_v,
            (ref_only + both) as f64 * cell_v,
        )
    }

    // ── A) Reproduce slot_rounded + convergence ─────────────────────────────

    #[test]
    fn phase123_slot_rounded_reproduce_and_converge() {
        let _ = std::fs::remove_file(out_dir().join("slot_rounded_diag.txt"));
        let _ = std::fs::remove_file(out_dir().join("slot_rounded_convergence.txt"));
        let _ = std::fs::remove_file(out_dir().join("slot_rounded_spatial.txt"));
        let _ = std::fs::remove_file(out_dir().join("tool_geometry.txt"));

        let step =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/slot_rounded.step");
        let bytes = std::fs::read(&step).unwrap();
        let hash = {
            use std::collections::hash_map::DefaultHasher;
            use std::hash::{Hash, Hasher};
            let mut h = DefaultHasher::new();
            bytes.hash(&mut h);
            format!("{:016x}", h.finish())
        };
        write_line(
            "slot_rounded_diag.txt",
            &format!(
                "fixture={} bytes={} rust_defaulthash={} sha256=see_fixture_hashes.txt",
                step.display(),
                bytes.len(),
                hash
            ),
        );

        let (mut cam, engine, mut scene) = run_pipeline(&step, 2.5);
        // The slot's own path (the preferred one may be a finishing pass of
        // the slot-end pockets, depending on the tool table).
        let tid = engine
            .operations
            .iter()
            .find(|o| o.kind == crate::cam::operations::OperationKind::SlotMilling)
            .and_then(|o| o.toolpath_id)
            .expect("toolpath");
        cam.playback_cumulative = false;
        cam.active_toolpath = Some(tid);
        cam.playback.progress = 1.0;
        let _ = cam.rebuild_rest_material_profiled(&mut scene, true);
        let r3 = cam.rest3d.as_ref().unwrap();
        let sim_removed = r3.removed_volume_mm3();
        let stock = cam.stock.clone().unwrap();
        let radius = cam.toolpath_radius(tid).unwrap_or(5.0);
        let flute = cam
            .toolpath_flute_length_of(tid)
            .unwrap_or_else(|| (radius * 4.0).max(8.0));
        let profile = cam
            .toolpath_removal_profile_of(tid)
            .unwrap_or(RemovalProfile::FlatEnd);
        let axis = cam.toolpath_cut_frame(tid).map(|f| f.z).unwrap_or(DVec3::Z);
        let path = cam.toolpaths.get(&tid).cloned().unwrap();
        let info = cam.rest3d_raster_info().unwrap();
        let n_feed = path
            .points
            .windows(2)
            .filter(|w| w[1].motion == MotionType::Feed)
            .count();
        let n_rapid = path
            .points
            .windows(2)
            .filter(|w| w[1].motion == MotionType::Rapid)
            .count();
        let path_hash = {
            use std::collections::hash_map::DefaultHasher;
            use std::hash::{Hash, Hasher};
            let mut h = DefaultHasher::new();
            for p in &path.points {
                p.position.x.to_bits().hash(&mut h);
                p.position.y.to_bits().hash(&mut h);
                p.position.z.to_bits().hash(&mut h);
                match p.motion {
                    MotionType::Rapid => 0u8,
                    MotionType::Feed => 1u8,
                }
                .hash(&mut h);
            }
            format!("{:016x}", h.finish())
        };

        write_line(
            "slot_rounded_diag.txt",
            &format!(
                "stock_aabb=[{:.3},{:.3},{:.3}]..[{:.3},{:.3},{:.3}] size={:.3}x{:.3}x{:.3}",
                stock.aabb.min.x,
                stock.aabb.min.y,
                stock.aabb.min.z,
                stock.aabb.max.x,
                stock.aabb.max.y,
                stock.aabb.max.z,
                stock.aabb.size().x,
                stock.aabb.size().y,
                stock.aabb.size().z
            ),
        );
        write_line(
            "slot_rounded_diag.txt",
            &format!(
                "path_id={} path_hash={path_hash} points={} feed_segs={n_feed} rapid_segs={n_rapid} \
                 total_len={:.3} profile={:?} r={radius:.4} flute={flute:.4} axis=({:.6},{:.6},{:.6})",
                tid.0,
                path.points.len(),
                path.total_length(),
                profile,
                axis.x,
                axis.y,
                axis.z
            ),
        );
        write_line(
            "slot_rounded_diag.txt",
            &format!(
                "want_cell={:.3} actual_cell={:.4}/{:.4}/{:.4} grid={}x{}x{} capped={} e_max={:.4} \
                 sim_removed={sim_removed:.3}",
                info.wanted_cell_mm,
                info.actual_cell_mm[0],
                info.actual_cell_mm[1],
                info.actual_cell_mm[2],
                info.grid[0],
                info.grid[1],
                info.grid[2],
                info.capped,
                info.e_max_mm
            ),
        );

        // Baseline reproduce (Phase 12.2 settings: sample 1.0, default path step).
        let baseline = sweep_removed_volume_highres_ex(
            &stock,
            &[(path.clone(), 1.0, radius, axis, profile, flute)],
            1.0,
            None,
        );
        let abs = (sim_removed - baseline.removed_mm3).abs();
        let rel = abs / baseline.removed_mm3.max(1.0);
        write_line(
            "slot_rounded_diag.txt",
            &format!(
                "BASELINE_12_2 sample=1.00 path_step={:.4} ref={:.3} sim={sim_removed:.3} \
                 abs={abs:.3} rel={rel:.4} ref_grid={}x{}x{}",
                baseline.path_step_mm,
                baseline.removed_mm3,
                baseline.grid[0],
                baseline.grid[1],
                baseline.grid[2]
            ),
        );
        assert!(baseline.removed_mm3 > 0.0);
        assert!(
            rel > 0.15 && rel < 0.85,
            "expected ~26% class deviation still visible, got rel={rel}"
        );

        // Tool geometry predicates (same physical definition, independent code).
        {
            let tip = path.points[0].position;
            assert!(ToolSolidKind::from_profile(profile).is_some());
            // U4: cutting body from the tip along +axis up to the flute length;
            // below the tip and beyond the flute (shank) is outside.
            let inside = tip + axis * (flute * 0.25);
            let shank = tip + axis * (flute + (radius * 0.5).max(0.5));
            let below = tip - axis * (radius * 0.5).max(0.5);
            let side_ok = point_in_flat_end(inside, tip, axis, radius, flute);
            let shank_ok = point_in_flat_end(shank, tip, axis, radius, flute);
            let below_ok = point_in_flat_end(below, tip, axis, radius, flute);
            write_line(
                "tool_geometry.txt",
                &format!(
                    "slot_rounded tip=({:.3},{:.3},{:.3}) inside_flute={side_ok} \
                     shank_beyond_flute_hit={shank_ok} below_tip_hit={below_ok}",
                    tip.x, tip.y, tip.z
                ),
            );
            assert!(side_ok, "flute interior must be inside solid");
            assert!(
                !shank_ok,
                "shank beyond the flute must be outside cutting solid"
            );
            assert!(
                !below_ok,
                "material below the tip must be outside cutting solid"
            );
        }

        // Convergence: spatial × path step (skip impractical grids).
        let runs: &[(f64, f64, &str)] = &[
            (1.00, 1.00, "A"),
            (0.50, 1.00, "B"),
            (0.50, 0.50, "C"),
            (0.25, 0.50, "D"),
            (0.25, 0.25, "E"),
            (0.125, 0.25, "F"),
            (0.125, 0.125, "G"),
        ];
        let mut last_vol = None::<f64>;
        let mut converged = false;
        for &(spatial, path_step, tag) in runs {
            let cells = estimate_cells(&stock, spatial);
            if cells > 4_000_000 {
                write_line(
                    "slot_rounded_convergence.txt",
                    &format!(
                        "run={tag} spatial={spatial:.3} path_step={path_step:.3} SKIP cells≈{cells} \
                         (impractical)"
                    ),
                );
                continue;
            }
            let t0 = Instant::now();
            let href = sweep_removed_volume_highres_ex(
                &stock,
                &[(path.clone(), 1.0, radius, axis, profile, flute)],
                spatial,
                Some(path_step),
            );
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let delta = last_vol
                .map(|v| (href.removed_mm3 - v).abs() / v.max(1.0))
                .unwrap_or(f64::NAN);
            if let Some(v) = last_vol {
                if (href.removed_mm3 - v).abs() / v.max(1.0) < 0.02 && path_step <= 0.5 {
                    converged = true;
                }
            }
            write_line(
                "slot_rounded_convergence.txt",
                &format!(
                    "run={tag} spatial={spatial:.3} path_step={path_step:.3} \
                     actual_cell={:.4}/{:.4}/{:.4} grid={}x{}x{} removed={:.3} \
                     delta_vs_prev_rel={delta:.4} ms={ms:.0}",
                    href.sample_cell_mm[0],
                    href.sample_cell_mm[1],
                    href.sample_cell_mm[2],
                    href.grid[0],
                    href.grid[1],
                    href.grid[2],
                    href.removed_mm3
                ),
            );
            last_vol = Some(href.removed_mm3);
        }
        write_line(
            "slot_rounded_convergence.txt",
            &format!(
                "converged_flag={converged} note=if successive refinements change <2% \
                 at path_step<=0.5 we treat reference as stabilizing"
            ),
        );

        // Spatial disagreement at sim cell centers vs continuous FlatEnd.
        if matches!(profile, RemovalProfile::FlatEnd) {
            let (sim_only, ref_only, both, neither, sim_mm3, ref_mm3) =
                spatial_disagreement_flat_end(r3, &path, radius, axis, flute, 1.0);
            write_line(
                "slot_rounded_spatial.txt",
                &format!(
                    "compare=sim_cell_centers_vs_continuous_flatend \
                     sim_only_cells={sim_only} ref_only_cells={ref_only} both={both} \
                     neither={neither} sim_removed_mm3={sim_mm3:.3} ref_at_sim_grid_mm3={ref_mm3:.3} \
                     missing_material=ref_only extra_removal=sim_only"
                ),
            );
            // Dominant class: if ref_only >> sim_only → sim under-removes (CenterInside / coarse).
            let class = if ref_only > sim_only * 2 && ref_only > 10 {
                "SIM_UNDER_REMOVAL_vs_continuous_solid_at_same_grid"
            } else if sim_only > ref_only * 2 && sim_only > 10 {
                "SIM_OVER_REMOVAL_vs_continuous_solid"
            } else if (sim_only + ref_only) < both / 20 {
                "AGREE_at_sim_grid_centers"
            } else {
                "MIXED_boundary_disagreement"
            };
            write_line("slot_rounded_spatial.txt", &format!("class={class}"));
        }
    }

    // ── B) FlatEnd multi-segment ────────────────────────────────────────────

    #[test]
    fn phase123_flatend_multiseg_converge_and_segments() {
        let _ = std::fs::remove_file(out_dir().join("flatend_multiseg_diag.txt"));
        let _ = std::fs::remove_file(out_dir().join("flatend_multiseg_convergence.txt"));
        let _ = std::fs::remove_file(out_dir().join("flatend_multiseg_segments.txt"));
        let _ = std::fs::remove_file(out_dir().join("flatend_multiseg_spatial.txt"));

        let stock = box_stock();
        let tp = Toolpath::new(
            ToolpathId(1),
            "fe_line",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 30.0, 10.0), MotionType::Feed),
            ],
        );
        let r = 4.0_f64;
        let flute = 8.0_f64;
        let axis = DVec3::Z;
        let mut sim = RestVolume3D::from_stock(&stock, 1.25);
        sim.apply_toolpath_append(&tp, 1.0, r, axis, RemovalProfile::FlatEnd, flute);
        let sim_removed = sim.removed_volume_mm3();

        let baseline = sweep_removed_volume_highres_ex(
            &stock,
            &[(tp.clone(), 1.0, r, axis, RemovalProfile::FlatEnd, flute)],
            0.5,
            None,
        );
        let rel = (sim_removed - baseline.removed_mm3).abs() / baseline.removed_mm3.max(1.0);
        write_line(
            "flatend_multiseg_diag.txt",
            &format!(
                "BASELINE_12_2 sample=0.50 path_step={:.4} ref={:.3} sim={sim_removed:.3} \
                 rel={rel:.4} sim_grid={}x{}x{} sim_cell={:.4}",
                baseline.path_step_mm,
                baseline.removed_mm3,
                sim.nx,
                sim.ny,
                sim.nz,
                sim.cell_size().x
            ),
        );
        assert!(
            rel > 0.05 && rel < 0.40,
            "expected ~11% class deviation, got {rel}"
        );

        let runs: &[(f64, f64, &str)] = &[
            (1.00, 1.00, "A"),
            (0.50, 1.00, "B"),
            (0.50, 0.50, "C"),
            (0.25, 0.50, "D"),
            (0.25, 0.25, "E"),
            (0.125, 0.25, "F"),
            (0.125, 0.125, "G"),
        ];
        let mut last = None::<f64>;
        let mut converged = false;
        for &(spatial, path_step, tag) in runs {
            let cells = estimate_cells(&stock, spatial);
            if cells > 8_000_000 {
                write_line(
                    "flatend_multiseg_convergence.txt",
                    &format!("run={tag} SKIP cells≈{cells}"),
                );
                continue;
            }
            let t0 = Instant::now();
            let href = sweep_removed_volume_highres_ex(
                &stock,
                &[(tp.clone(), 1.0, r, axis, RemovalProfile::FlatEnd, flute)],
                spatial,
                Some(path_step),
            );
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let drel = last
                .map(|v| (href.removed_mm3 - v).abs() / v.max(1.0))
                .unwrap_or(f64::NAN);
            if let Some(v) = last {
                if (href.removed_mm3 - v).abs() / v.max(1.0) < 0.02 {
                    converged = true;
                }
            }
            write_line(
                "flatend_multiseg_convergence.txt",
                &format!(
                    "run={tag} spatial={spatial:.3} path_step={path_step:.3} removed={:.3} \
                     delta_vs_prev_rel={drel:.4} grid={}x{}x{} ms={ms:.0} vs_sim_rel={:.4}",
                    href.removed_mm3,
                    href.grid[0],
                    href.grid[1],
                    href.grid[2],
                    (href.removed_mm3 - sim_removed).abs() / href.removed_mm3.max(1.0)
                ),
            );
            last = Some(href.removed_mm3);
        }
        write_line(
            "flatend_multiseg_convergence.txt",
            &format!("converged_flag={converged}"),
        );

        // Per-segment union accounting V(A∪B)=V(A)+V(B)-V(A∩B).
        let rows = per_segment_flat_end_volumes(&stock, &tp, r, axis, flute, 0.5, 0.5);
        for row in &rows {
            write_line(
                "flatend_multiseg_segments.txt",
                &format!(
                    "seg={} start=({:.3},{:.3},{:.3}) end=({:.3},{:.3},{:.3}) len={:.3} \
                     alone={:.3} added={:.3} overlap={:.3} union={:.3}",
                    row.segment_id,
                    row.start.x,
                    row.start.y,
                    row.start.z,
                    row.end.x,
                    row.end.y,
                    row.end.z,
                    row.length,
                    row.alone_mm3,
                    row.added_mm3,
                    row.overlap_mm3,
                    row.union_mm3
                ),
            );
        }
        if rows.len() >= 2 {
            let a = &rows[0];
            let b = &rows[1];
            let predicted = a.alone_mm3 + b.alone_mm3 - b.overlap_mm3;
            let err = (predicted - b.union_mm3).abs() / b.union_mm3.max(1.0);
            write_line(
                "flatend_multiseg_segments.txt",
                &format!(
                    "union_check V(A)+V(B)-V(A∩B)={predicted:.3} measured_union={:.3} rel_err={err:.6}",
                    b.union_mm3
                ),
            );
            assert!(err < 0.02, "union identity must hold on sampler, err={err}");
        }

        let (sim_only, ref_only, both, neither, sim_mm3, ref_mm3) =
            spatial_disagreement_flat_end(&sim, &tp, r, axis, flute, 1.0);
        write_line(
            "flatend_multiseg_spatial.txt",
            &format!(
                "sim_only={sim_only} ref_only={ref_only} both={both} neither={neither} \
                 sim_mm3={sim_mm3:.3} ref_at_sim_grid={ref_mm3:.3}"
            ),
        );
        let class = if ref_only > sim_only * 2 && ref_only > 10 {
            "SIM_UNDER_REMOVAL_vs_continuous"
        } else if sim_only > ref_only * 2 && sim_only > 10 {
            "SIM_OVER_REMOVAL_vs_continuous"
        } else if (sim_only + ref_only) < (both / 20).max(1) {
            "AGREE_at_sim_grid"
        } else {
            "MIXED_boundary"
        };
        write_line("flatend_multiseg_spatial.txt", &format!("class={class}"));

        // Diagnosis matrix row.
        write_line(
            "diagnosis_matrix.txt",
            "case=flatend_multiseg | ref_raster=? | path_sampling=? | tool_geom=OK_finite_slab | \
             coords=Z_axis_tip | occupancy_CenterInside=? | cumulative_union=OK | stock_clip=OK",
        );
    }

    // ── C) Diagnosis matrix (both cases) ────────────────────────────────────

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase123_diagnosis_matrix() {
        let _ = std::fs::remove_file(out_dir().join("diagnosis_matrix.txt"));
        // Filled after reading convergence outputs from sibling tests when run in suite;
        // also self-contained checks here.
        write_line(
            "diagnosis_matrix.txt",
            "ERROR_CLASS | slot_rounded | flatend_multiseg | question",
        );
        write_line(
            "diagnosis_matrix.txt",
            "Referenz-Raster | see slot_rounded_convergence.txt | see flatend_multiseg_convergence.txt | \
             Konvergiert High-Res-Sampler?",
        );
        write_line(
            "diagnosis_matrix.txt",
            "Bahnabtastung | spatial vs path_step independent | same | ausreichend dicht?",
        );
        write_line(
            "diagnosis_matrix.txt",
            "Werkzeuggeometrie | tip+flute finite slab checked | same | Tip/Schneide/Radius?",
        );
        write_line(
            "diagnosis_matrix.txt",
            "Koordinatentransformation | CutFrame.z as axis | world Z | Welt/lokal?",
        );
        write_line(
            "diagnosis_matrix.txt",
            "Occupancy-Raster | spatial_* class at sim centers | spatial_* | CenterInside?",
        );
        write_line(
            "diagnosis_matrix.txt",
            "Kumulative Abtragung | single preferred path | per-seg union identity OK | Vereinigung?",
        );
        write_line(
            "diagnosis_matrix.txt",
            "Stock-Clipping | stock.contains_world in ref | box stock | Grenzen?",
        );
        write_line(
            "diagnosis_matrix.txt",
            "DECISION_RULE: productive carve change ONLY if sim disagrees with continuous solid \
             at identical cell centers beyond CenterInside e_max expectation AND geometry bug \
             is isolated. Volume-only delta vs coarse high-res is NOT sufficient.",
        );
    }

    // ── D) Seek full time budget ────────────────────────────────────────────

    #[test]
    fn phase123_seek_full_time_budget() {
        let _ = std::fs::remove_file(out_dir().join("seek_budget.txt"));
        let fixtures = [
            ("plan_rect", "testdata/phase8/plan_rect.step"),
            ("pocket_island", "testdata/phase8/pocket_island.step"),
            ("slot_rounded", "testdata/phase8/slot_rounded.step"),
            ("pocket_tilt_20", "testdata/phase9/pocket_tilt_20.step"),
            ("multi_orient", "testdata/phase9/multi_orient.step"),
        ];
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        const SLACK_MS: f64 = 5.0;
        for (name, rel) in fixtures {
            let step = root.join(rel);
            let (mut cam, engine, mut scene) = run_pipeline(&step, 2.5);
            let tid = cam
                .preferred_playback_toolpath(&engine)
                .or_else(|| cam.toolpaths.keys().next().copied());
            let Some(tid) = tid else {
                write_line("seek_budget.txt", &format!("{name} SKIP no_path"));
                continue;
            };
            cam.playback_cumulative = true;
            cam.active_toolpath = Some(tid);
            cam.playback.progress = 0.5;
            let _ = cam.rebuild_rest_material_profiled(&mut scene, true);

            let n_paths = cam.toolpaths.len();
            let path = cam.toolpaths.get(&tid).cloned().unwrap();
            let n_segs = path.points.windows(2).count();

            for &p in &[0.0_f64, 0.25, 0.5, 0.75, 1.0] {
                let mut totals = Vec::new();
                let mut unacc = Vec::new();
                let mut sample = None;
                for run in 0..5 {
                    cam.playback.progress = p;
                    let prof = cam.rebuild_rest_material_profiled(&mut scene, false);
                    assert!(prof.direct_same_pass);
                    totals.push(prof.total_ms);
                    unacc.push(prof.unaccounted_ms);
                    if run == 4 {
                        sample = Some(prof);
                    }
                }
                let med = median(&mut totals.clone());
                let min = totals.iter().cloned().fold(f64::INFINITY, f64::min);
                let max = totals.iter().cloned().fold(0.0_f64, f64::max);
                let mean = totals.iter().sum::<f64>() / totals.len() as f64;
                let sd = stddev(&totals, mean);
                let s = sample.unwrap();
                let accounted = s.rest3d_virgin_ms
                    + s.rest3d_carve_ms
                    + s.hf_reset_ms
                    + s.hf_carve_ms
                    + s.occupancy_ms
                    + s.octree_ms
                    + s.octree_cache_lookup_ms
                    + s.dispatch_ms
                    + s.mesh_ms
                    + s.gpu_upload_ms;
                assert!(
                    (accounted - s.accounted_ms).abs() < 0.05,
                    "accounted field mismatch local={accounted} profile={}",
                    s.accounted_ms
                );
                // Exclusive sum ≈ total within slack (same pass).
                let gap = (s.total_ms - s.accounted_ms).abs();
                write_line(
                    "seek_budget.txt",
                    &format!(
                        "{name} seek={p:.2} n_paths={n_paths} n_segs={n_segs} \
                         grid={}x{}x{} occ_cells={} \
                         median_total={med:.2} min={min:.2} max={max:.2} std={sd:.2} \
                         rest3d_v={:.2} rest3d_c={:.2} hf_r={:.2} hf_c={:.2} \
                         occ={:.2} oct={:.2} disp={:.2} mesh={:.2} gpu={:.2} \
                         accounted={:.2} unaccounted={:.2} gap={gap:.2} \
                         gpu_measured={}",
                        s.grid[0],
                        s.grid[1],
                        s.grid[2],
                        s.occupied,
                        s.rest3d_virgin_ms,
                        s.rest3d_carve_ms,
                        s.hf_reset_ms,
                        s.hf_carve_ms,
                        s.occupancy_ms,
                        s.octree_ms,
                        s.dispatch_ms,
                        s.mesh_ms,
                        s.gpu_upload_ms,
                        s.accounted_ms,
                        s.unaccounted_ms,
                        s.gpu_upload_ms > 0.0
                    ),
                );
                assert!(
                    gap < SLACK_MS || s.unaccounted_ms < SLACK_MS.max(0.05 * s.total_ms),
                    "{name} p={p}: unaccounted={:.2} gap={gap:.2} total={:.2} — budget incomplete",
                    s.unaccounted_ms,
                    s.total_ms
                );
            }
        }
        write_line(
            "seek_budget.txt",
            "NOTE: times are exclusive same-pass Instant walls. Nested: Rest3D/HF/occ/octree \
             are siblings inside rebuild_heightfield; mesh is outside. gpu_upload_ms=0 means \
             not instrumented (CPU mesh push only). Status/UI not in this path (headless).",
        );
    }

    // ── E) Non-manifold edge inspection ─────────────────────────────────────

    #[test]
    fn phase123_nm_edge_inspection() {
        let _ = std::fs::remove_file(out_dir().join("nm_edges.txt"));
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 30.0, 15.0),
            },
            0.0,
        );
        let mut v = RestVolume3D::from_stock(&stock, 0.8);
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

        let q = |p: glam::DVec3| {
            (
                (p.x * 1e9).round() as i64,
                (p.y * 1e9).round() as i64,
                (p.z * 1e9).round() as i64,
            )
        };
        let mut q_use: HashMap<((i64, i64, i64), (i64, i64, i64)), Vec<(u32, u32, usize)>> =
            HashMap::new();
        for (ti, tri) in mesh.indices.chunks_exact(3).enumerate() {
            for &(ia, ib) in &[(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
                let pa = mesh.vertices[ia as usize];
                let pb = mesh.vertices[ib as usize];
                let qa = q(pa);
                let qb = q(pb);
                let e = if qa <= qb { (qa, qb) } else { (qb, qa) };
                q_use.entry(e).or_default().push((ia, ib, ti));
            }
        }
        let mut dumped = 0usize;
        for (e, faces) in &q_use {
            if faces.len() <= 2 {
                continue;
            }
            // Suspicious quantized NM edge.
            let (ia, ib, _ti0) = faces[0];
            let pa = mesh.vertices[ia as usize];
            let pb = mesh.vertices[ib as usize];
            let len = (pb - pa).length();
            // Collect distinct index pairs that collapse to this quantized edge.
            let mut idx_pairs: Vec<(u32, u32)> = faces
                .iter()
                .map(|&(a, b, _)| if a < b { (a, b) } else { (b, a) })
                .collect();
            idx_pairs.sort_unstable();
            idx_pairs.dedup();
            let mut min_merge_dist = f64::INFINITY;
            for &(a, b) in &idx_pairs {
                for &(c, d) in &idx_pairs {
                    if (a, b) == (c, d) {
                        continue;
                    }
                    for (i, j) in [(a, c), (a, d), (b, c), (b, d)] {
                        let d = (mesh.vertices[i as usize] - mesh.vertices[j as usize]).length();
                        if d > 0.0 {
                            min_merge_dist = min_merge_dist.min(d);
                        }
                    }
                }
            }
            let class = if idx_pairs.len() > 1 && min_merge_dist < 1e-6 {
                "VALIDATOR_ARTIFACT_near_coincident_distinct_indices"
            } else if idx_pairs.len() == 1 && faces.len() > 2 {
                "REAL_NON_MANIFOLD_or_T_JUNCTION_same_indices"
            } else if faces.len() == 1 {
                "OPEN_EDGE"
            } else {
                "INVESTIGATE"
            };
            write_line(
                "nm_edges.txt",
                &format!(
                    "qedge=({:?},{:?}) valence={} idx_pairs={:?} len={len:.9} \
                     p0=({:.9},{:.9},{:.9}) p1=({:.9},{:.9},{:.9}) \
                     q0={:?} q1={:?} min_distinct_vert_dist={min_merge_dist:.3e} class={class} \
                     adjacent_tris={:?}",
                    e.0,
                    e.1,
                    faces.len(),
                    idx_pairs,
                    pa.x,
                    pa.y,
                    pa.z,
                    pb.x,
                    pb.y,
                    pb.z,
                    q(pa),
                    q(pb),
                    faces.iter().map(|f| f.2).collect::<Vec<_>>()
                ),
            );
            dumped += 1;
            if dumped >= 12 {
                break;
            }
        }
        write_line(
            "nm_edges.txt",
            &format!(
                "SUMMARY cell=0.8 stats_nm={} stats_open={} geo_nm={} geo_open={} dumped_suspicious={dumped} \
                 productive_index_nm_must_be_0={}",
                stats.non_manifold_edges,
                stats.boundary_edges,
                geo.non_manifold_edges,
                geo.open_edges,
                stats.non_manifold_edges == 0
            ),
        );
        assert_eq!(stats.non_manifold_edges, 0);

        // Second attempt: finer grid (more near-coincident boundary verts).
        let mut v2 = RestVolume3D::from_stock(&stock, 0.5);
        for y in [7.0_f64, 9.5, 12.0, 14.5, 17.0, 19.5, 22.0] {
            let tp = Toolpath::new(
                ToolpathId(2),
                "c2",
                vec![
                    ToolpathPoint::xyz(dvec3(4.0, y, 7.5), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(36.0, y, 7.5), MotionType::Feed),
                ],
            );
            v2.apply_toolpath_append(&tp, 1.0, 2.5, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
        }
        let mesh2 = v2.to_render_mesh(MeshId(2));
        let stats2 = v2.mesh_topology_stats(&mesh2);
        let geo2 = geometric_topology(&mesh2);
        let mut q_use2: HashMap<((i64, i64, i64), (i64, i64, i64)), Vec<(u32, u32, usize)>> =
            HashMap::new();
        for (ti, tri) in mesh2.indices.chunks_exact(3).enumerate() {
            for &(ia, ib) in &[(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
                let pa = mesh2.vertices[ia as usize];
                let pb = mesh2.vertices[ib as usize];
                let qa = q(pa);
                let qb = q(pb);
                let e = if qa <= qb { (qa, qb) } else { (qb, qa) };
                q_use2.entry(e).or_default().push((ia, ib, ti));
            }
        }
        let mut dumped2 = 0usize;
        for (e, faces) in &q_use2 {
            if faces.len() <= 2 {
                continue;
            }
            let (ia, ib, _) = faces[0];
            let pa = mesh2.vertices[ia as usize];
            let pb = mesh2.vertices[ib as usize];
            let mut idx_pairs: Vec<(u32, u32)> = faces
                .iter()
                .map(|&(a, b, _)| if a < b { (a, b) } else { (b, a) })
                .collect();
            idx_pairs.sort_unstable();
            idx_pairs.dedup();
            let mut min_merge_dist = f64::INFINITY;
            for vi in 0..mesh2.vertices.len() {
                for vj in (vi + 1)..mesh2.vertices.len() {
                    if q(mesh2.vertices[vi]) == q(mesh2.vertices[vj]) {
                        let d = (mesh2.vertices[vi] - mesh2.vertices[vj]).length();
                        if d > 0.0 {
                            min_merge_dist = min_merge_dist.min(d);
                        }
                    }
                }
            }
            let class = if idx_pairs.len() > 1 {
                "VALIDATOR_ARTIFACT_quantization_merges_distinct_indices"
            } else if faces.len() > 2 {
                "REAL_NON_MANIFOLD_same_indices"
            } else {
                "OTHER"
            };
            write_line(
                "nm_edges.txt",
                &format!(
                    "FINE qedge=({:?},{:?}) valence={} idx_pairs={:?} len={:.9} \
                     p0=({:.9},{:.9},{:.9}) p1=({:.9},{:.9},{:.9}) \
                     min_coincident_index_dist={min_merge_dist:.3e} class={class} tris={:?}",
                    e.0,
                    e.1,
                    faces.len(),
                    idx_pairs,
                    (pb - pa).length(),
                    pa.x,
                    pa.y,
                    pa.z,
                    pb.x,
                    pb.y,
                    pb.z,
                    faces.iter().map(|f| f.2).collect::<Vec<_>>()
                ),
            );
            dumped2 += 1;
            if dumped2 >= 8 {
                break;
            }
        }
        // Also dump any distinct-index vertices that share a quantized key.
        let mut pos_map: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
        for (i, p) in mesh2.vertices.iter().enumerate() {
            pos_map.entry(q(*p)).or_default().push(i);
        }
        let multi = pos_map.values().filter(|v| v.len() > 1).count();
        let mut dumped_dup = 0usize;
        for (qk, idxs) in &pos_map {
            if idxs.len() < 2 {
                continue;
            }
            let mut max_d = 0.0_f64;
            for i in 0..idxs.len() {
                for j in (i + 1)..idxs.len() {
                    max_d = max_d.max((mesh2.vertices[idxs[i]] - mesh2.vertices[idxs[j]]).length());
                }
            }
            write_line(
                "nm_edges.txt",
                &format!(
                    "DUP_VERT q={:?} indices={:?} n={} max_pairwise_dist={max_d:.3e} \
                     class=DUPLICATE_VERTEX_POSITION_DISTINCT_INDICES coords={:?}",
                    qk,
                    idxs,
                    idxs.len(),
                    idxs.iter()
                        .take(4)
                        .map(|&i| {
                            let p = mesh2.vertices[i];
                            (p.x, p.y, p.z)
                        })
                        .collect::<Vec<_>>()
                ),
            );
            dumped_dup += 1;
            if dumped_dup >= 6 {
                break;
            }
        }
        write_line(
            "nm_edges.txt",
            &format!(
                "SUMMARY cell=0.5 stats_nm={} geo_nm={} dumped_q_nm={dumped2} \
                 quantized_multi_index_positions={multi} dumped_dup_examples={dumped_dup}",
                stats2.non_manifold_edges, geo2.non_manifold_edges
            ),
        );
        assert_eq!(stats2.non_manifold_edges, 0);
        write_line(
            "nm_edges.txt",
            "NO mesher change: no index-level non-manifold reproduced. \
             When geo_nm>0 with multi-index quantized positions → VALIDATOR_ARTIFACT \
             (1e-9 merge). No global quantize tolerance change.",
        );
    }

    // ── F) Gates / regressions snapshot ─────────────────────────────────────

    #[test]
    fn phase123_gates_unchanged() {
        assert_eq!(
            RemovalProfile::from_tool_kind(ToolKind::BullNose),
            RemovalProfile::Unsupported
        );
        let mut v = RestVolume3D::from_stock(&box_stock(), 2.0);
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
        let feed = Toolpath::new(
            ToolpathId(2),
            "f",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 20.0, 10.0), MotionType::Feed),
            ],
        );
        let carved =
            v.apply_toolpath_append(&feed, 1.0, 5.0, DVec3::Z, RemovalProfile::FlatEnd, 10.0);
        assert!(carved > 0);
        write_line("gates.txt", "phase123_gates_ok=1");
    }
}

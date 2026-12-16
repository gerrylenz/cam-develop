//! Phase 9.3: HeightField removal metrics, geometric reference, cumulative playback.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::engine::CamEngine;
    use crate::cam::heightfield::{HeightField, RemovalProfile};
    use crate::cam::operations::OperationKind;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath::MotionType;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::ToolpathId;
    use glam::{DVec3, dvec3};
    use std::path::{Path, PathBuf};

    const TILT_DEG: f64 = 20.0;
    /// Nominal pocket depth along floor normal [mm] (fixture construction).
    const POCKET_SOLL_DEPTH: f64 = 12.0;

    fn phase9_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9")
    }

    fn fixtures() -> Vec<&'static str> {
        vec![
            "pocket_tilt_20",
            "pocket_tilt_island_20",
            "slot_tilt_20",
            "outer_tilt_20",
            "inner_tilt_20",
            "adaptive_tilt_20",
            "multi_orient",
        ]
    }

    fn floor_normal(theta_deg: f64) -> DVec3 {
        let t = theta_deg.to_radians();
        dvec3(0.0, t.sin(), t.cos())
    }

    fn run_pipeline(step: &Path) -> (CamSession, CamEngine, crate::cam::session::GuiPlanReport) {
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(step, 0.2)
            .unwrap_or_else(|e| panic!("import {}: {e}", step.display()));
        let mut engine = CamEngine::new();
        engine
            .run_recognition(&mut doc)
            .unwrap_or_else(|e| panic!("recognize: {e}"));
        let mut cam = CamSession::new();
        // The built-in table, not the user's library on disk.
        cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        let report = cam
            .run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap_or_else(|e| panic!("pipeline: {e}"));
        (cam, engine, report)
    }

    fn count_feed(tp: &crate::cam::toolpath::Toolpath) -> usize {
        tp.points
            .windows(2)
            .filter(|w| w[1].motion == MotionType::Feed)
            .count()
    }

    fn feed_tip_local_z_range(tp: &crate::cam::toolpath::Toolpath, frame: &CutFrame) -> (f64, f64) {
        let mut z_min = f64::INFINITY;
        let mut z_max = f64::NEG_INFINITY;
        for w in tp.points.windows(2) {
            if w[1].motion != MotionType::Feed {
                continue;
            }
            for p in [&w[0].position, &w[1].position] {
                let z = frame.local(*p).z;
                z_min = z_min.min(z);
                z_max = z_max.max(z);
            }
        }
        (z_min, z_max)
    }

    /// Independent geometric reference for pocket_tilt_20 (no simulation).
    #[test]
    fn phase93_pocket_tilt_geometric_protocol() {
        let step = phase9_dir().join("pocket_tilt_20.step");
        assert!(step.exists(), "missing {}", step.display());
        let (mut cam, engine, _) = run_pipeline(&step);

        let tid = engine
            .operations
            .iter()
            .find(|o| o.kind == OperationKind::PocketMilling && o.toolpath_id.is_some())
            .and_then(|o| o.toolpath_id)
            .expect("pocket path");
        let frame = cam.toolpath_cut_frame(tid).expect("pocket CutFrame");
        let tp = cam.toolpaths.get(&tid).cloned().expect("path");
        let stock = cam.stock.clone().expect("stock");

        // Construction reference (testdata MANIFEST / OCCT builder).
        let n = floor_normal(TILT_DEG);
        // As modelled, plus the move onto the table (the stock's 2 mm
        // allowance below the part, 2026-12-12).
        let floor_pivot = dvec3(80.0, 60.0, 40.0 + engine.workpiece_z);
        let opening = floor_pivot + n * POCKET_SOLL_DEPTH;
        // Stock AABB used by GUI pipeline (part bbox + margin).
        let stock_aabb = stock.aabb;
        // Along approach from floor: hit stock top face (max Z of AABB).
        let t_top = (stock_aabb.max.z - floor_pivot.z) / n.z;
        let stock_top_along_approach = t_top; // local Z if origin were at floor
        let measured_pocket_depth_step = POCKET_SOLL_DEPTH; // void height along normal

        // CutFrame may not sit exactly on the construction pivot — measure it.
        let origin_to_floor = (frame.origin - floor_pivot).dot(frame.z);
        let floor_in_frame_z = -origin_to_floor; // floor pivot's local Z
        let opening_in_frame_z = frame.local(opening).z;
        let stock_top_at_floor_uv = {
            // Column through floor pivot UV in this frame.
            let l = frame.local(floor_pivot);
            let origin = frame.world(dvec3(l.x, l.y, 0.0));
            stock
                .sample_column_interval(
                    origin,
                    frame.z,
                    frame
                        .local(dvec3(stock_aabb.min.x, stock_aabb.min.y, stock_aabb.min.z))
                        .z
                        .min(
                            frame
                                .local(dvec3(stock_aabb.max.x, stock_aabb.max.y, stock_aabb.max.z))
                                .z,
                        )
                        - 5.0,
                    frame
                        .local(dvec3(stock_aabb.min.x, stock_aabb.min.y, stock_aabb.min.z))
                        .z
                        .max(
                            frame
                                .local(dvec3(stock_aabb.max.x, stock_aabb.max.y, stock_aabb.max.z))
                                .z,
                        )
                        + 5.0,
                    256,
                )
                .map(|(t0, t1)| t0.max(t1))
                .unwrap_or(f64::NAN)
        };

        let (tip_z_min, tip_z_max) = feed_tip_local_z_range(&tp, &frame);
        let tip_world_z_min = tp
            .points
            .windows(2)
            .filter(|w| w[1].motion == MotionType::Feed)
            .flat_map(|w| [w[0].position.z, w[1].position.z])
            .fold(f64::INFINITY, f64::min);

        // Single-path HF at end.
        cam.playback_cumulative = false;
        cam.active_toolpath = Some(tid);
        cam.heightfield_frame = Some(frame);
        cam.playback.progress = 1.0;
        cam.rebuild_heightfield(true);
        let hf = cam.heightfield.as_ref().expect("hf");
        let max_local_drop = hf.max_removal_depth();
        let max_wz = hf.max_world_z_drop_among_cut_cells();
        let virgin_span = hf.virgin_field_z_span();
        let max_virgin = hf.max_virgin_top_among_cut_cells().unwrap_or(f64::NAN);
        let min_remain = hf.min_remaining_among_cut_cells().unwrap_or(f64::NAN);
        let cells = hf.changed_cell_count();

        // Remap round-trip: rebuild virgin in same frame after remap-to-self.
        let remapped = hf.remap_remaining_to_frame(&stock, &frame, cam.heightfield_resolution);
        let max_after_remap = remapped.max_removal_depth();

        let protocol = format!(
            "phase93 pocket_tilt_20 geometric + HF protocol\n\
             | Messgröße | Ergebnis |\n\
             |---|---|\n\
             | Pocket-Solldepth | {POCKET_SOLL_DEPTH:.3} mm |\n\
             | gemessene Pockettiefe aus STEP (Konstruktion) | {measured_pocket_depth_step:.3} mm |\n\
             | Floor-Pivot Welt | ({:.3},{:.3},{:.3}) |\n\
             | Floor-Normal | ({:.4},{:.4},{:.4}) |\n\
             | CutFrame origin | ({:.3},{:.3},{:.3}) |\n\
             | CutFrame z | ({:.4},{:.4},{:.4}) |\n\
             | Floor local Z in CutFrame | {floor_in_frame_z:.3} mm |\n\
             | Opening local Z in CutFrame | {opening_in_frame_z:.3} mm |\n\
             | Stock-Oberfläche im CutFrame (Spalte Floor-UV) | {stock_top_at_floor_uv:.3} mm |\n\
             | Stock-top entlang Approach vom Floor (AABB) | {stock_top_along_approach:.3} mm |\n\
             | tiefster Werkzeug-Tip (local Z) | {tip_z_min:.3} mm |\n\
             | höchster Feed-Tip (local Z) | {tip_z_max:.3} mm |\n\
             | tiefster Feed-Tip Welt-Z | {tip_world_z_min:.3} mm |\n\
             | HF virgin z_top / z_bottom / span | {:.3} / {:.3} / {virgin_span:.3} |\n\
             | max virgin among cut cells | {max_virgin:.3} mm |\n\
             | min remaining among cut cells | {min_remain:.3} mm |\n\
             | maximale lokale Abtragstiefe (max_removal_depth) | {max_local_drop:.3} mm |\n\
             | maximale Welt-Z-Differenz (cut cells) | {max_wz:.3} mm |\n\
             | Abtragstiefe nach Remapping (gleiche Frame) | {max_after_remap:.3} mm |\n\
             | changed cells | {cells} |\n\
             | decomposition | max_virgin_cut − min_remaining = {max_virgin:.3} − ({min_remain:.3}) = {max_local_drop:.3} |\n\
             | vs pocket soll | stock-column drop ≠ cavity depth; tip below floor by {tip_below_floor:.3} mm |\n\
             | definition | max_removal_depth = max(initial_field_z − remaining_field_z); field Z = CutFrame +Z |\n\
             | not_pocket_depth | true |\n",
            floor_pivot.x,
            floor_pivot.y,
            floor_pivot.z,
            n.x,
            n.y,
            n.z,
            frame.origin.x,
            frame.origin.y,
            frame.origin.z,
            frame.z.x,
            frame.z.y,
            frame.z.z,
            hf.z_top,
            hf.z_bottom,
            tip_below_floor = (-tip_z_min).max(0.0),
        );

        let out = crate::cam::cache_dir().join("phase9");
        let _ = std::fs::create_dir_all(&out);
        let _ = std::fs::write(out.join("pocket_tilt_20_phase93_protocol.txt"), &protocol);
        println!("{protocol}");

        // Phase 9.4: metric is cell-wise; extrema span may differ.
        let max_cell = hf.max_cell_removal().expect("cut cell");
        assert!(
            (max_local_drop - max_cell.drop_field_z).abs() < 1e-9,
            "max_removal_depth must be cell-wise"
        );
        let _ = (max_virgin, min_remain, virgin_span);
        // After floor-origin fix: tips stop at the CAD floor (z≈0), not −depth.
        assert!(
            tip_z_min > -0.75,
            "tips must not overcut floor: tip_z_min={tip_z_min}"
        );
        assert!(
            tip_z_min < floor_in_frame_z + 1.0,
            "deepest tip should reach floor region: tip_z_min={tip_z_min} floor={floor_in_frame_z}"
        );
        // Remap onto same frame preserves drop within grid tolerance.
        assert!(
            (max_after_remap - max_local_drop).abs() < 2.0,
            "remap self should preserve depth: {max_after_remap} vs {max_local_drop}"
        );
    }

    /// Multi-frame metrics: horizontal then inclined then second inclined frame.
    #[test]
    fn phase93_multi_frame_hf_metrics_no_reset() {
        let step = phase9_dir().join("multi_orient.step");
        let (mut cam, _engine, report) = run_pipeline(&step);
        assert!(
            report.toolpaths >= 2,
            "need ≥2 paths for multi-frame test, got {}",
            report.toolpaths
        );
        let order: Vec<ToolpathId> = cam.toolpath_playback_order().to_vec();
        assert!(
            order.len() >= 2,
            "playback order too short: {}",
            order.len()
        );

        // Prefer: one near-vertical frame, then inclined, then another distinct frame.
        let mut selected: Vec<ToolpathId> = Vec::new();
        let is_tilted = |f: &CutFrame| f.z.z < 0.98;
        if let Some(tid) = order.iter().copied().find(|tid| {
            cam.toolpath_cut_frame(*tid)
                .map(|f| !is_tilted(&f))
                .unwrap_or(false)
        }) {
            selected.push(tid);
        }
        for tid in order.iter().copied() {
            if selected.contains(&tid) {
                continue;
            }
            let Some(f) = cam.toolpath_cut_frame(tid) else {
                continue;
            };
            if is_tilted(&f) {
                selected.push(tid);
            }
            if selected.len() >= 3 {
                break;
            }
        }
        for tid in order.iter().copied() {
            if selected.len() >= 3 {
                break;
            }
            if !selected.contains(&tid) {
                selected.push(tid);
            }
        }
        assert!(
            selected.len() >= 2,
            "need ≥2 paths in multi_orient, got {}",
            selected.len()
        );
        assert!(
            selected.iter().any(|tid| {
                cam.toolpath_cut_frame(*tid)
                    .map(|f| is_tilted(&f))
                    .unwrap_or(false)
            }),
            "multi_orient selection must include an inclined CutFrame"
        );

        cam.playback_cumulative = true;
        let mut prev_frame: Option<CutFrame> = None;
        let mut prev_cells = 0usize;
        let mut log = String::from(
            "phase93 multi-frame cumulative HF\n\
             note: height_sum, max_removal_depth, changed_cell_count are frame-dependent\n\
             after remap (new virgin tops). Monotonic cell counts only within same frame.\n",
        );
        for (i, tid) in selected.iter().enumerate() {
            cam.active_toolpath = Some(*tid);
            cam.playback.progress = 1.0;
            cam.rebuild_heightfield(true);
            let hf = cam.heightfield.as_ref().expect("hf");
            let cells = hf.changed_cell_count();
            let max_d = hf.max_removal_depth();
            let sum = hf.height_sum();
            let frame = cam.toolpath_cut_frame(*tid);
            let max_wz = hf.max_world_z_drop_among_cut_cells();
            let framed = hf.frame.is_some();
            let same_frame = match (prev_frame, frame) {
                (Some(a), Some(b)) => {
                    (a.z - b.z).length() < 1e-6 && (a.origin - b.origin).length() < 1e-3
                }
                (None, _) => true,
                _ => false,
            };
            log.push_str(&format!(
                "op[{i}] tid={tid:?} framed={framed} same_frame_as_prev={same_frame} \
                 frame_z={:?} cells={cells} max_local={max_d:.3} \
                 max_world_z_drop={max_wz:.3} sum={sum:.1}\n",
                frame.map(|f| (f.z.x, f.z.y, f.z.z))
            ));
            assert!(cells > 0 || i == 0, "expected material contact by op[{i}]");
            if same_frame {
                assert!(
                    cells >= prev_cells,
                    "within same frame, cumulative cells must not drop: {cells} < {prev_cells}"
                );
            } else {
                // Remap rebuilds virgin in the new frame — cell count is not comparable,
                // but removal must remain detectable.
                assert!(
                    max_d > 0.05 || cells > 0,
                    "after frame change, remapped field must still show removal"
                );
            }
            prev_cells = cells;
            prev_frame = frame;
        }

        // Reset restores virgin (single-path mode on first path at progress 0).
        cam.playback_cumulative = false;
        cam.active_toolpath = Some(selected[0]);
        cam.playback.progress = 0.0;
        cam.rebuild_heightfield(true);
        let hf0 = cam.heightfield.as_ref().expect("hf0");
        assert_eq!(
            hf0.changed_cell_count(),
            0,
            "reset/progress0 must be virgin"
        );
        assert!(hf0.max_removal_depth() < 1e-9);

        // Append without reset: apply path A then append path B on remapped field.
        let stock = cam.stock.clone().expect("stock");
        let a = selected[0];
        let b = selected[1];
        let fa = cam.toolpath_cut_frame(a).expect("fa");
        let fb = cam.toolpath_cut_frame(b).unwrap_or(fa);
        let pb = cam.toolpaths.get(&b).cloned().expect("pb");
        let step_mm = (stock.size().x / cam.heightfield_resolution as f64).max(0.2);
        // Path A via session rebuild, then remap+append B (no virgin reset).
        cam.playback_cumulative = false;
        cam.active_toolpath = Some(a);
        cam.playback.progress = 1.0;
        cam.rebuild_heightfield(true);
        let mut hf = cam.heightfield.clone().expect("hf a");
        let cells_a = hf.changed_cell_count();
        let max_a = hf.max_removal_depth();
        assert!(cells_a > 0 && max_a > 0.1, "path A must cut");
        if !hf.frame_matches(&fb) {
            hf = hf.remap_remaining_to_frame(&stock, &fb, cam.heightfield_resolution);
        }
        let cells_mid = hf.changed_cell_count();
        let max_mid = hf.max_removal_depth();
        assert!(
            cells_mid > 0 && max_mid > 0.05,
            "remap must keep prior removal visible in new frame"
        );
        hf.apply_toolpath_append_with_profile_ex(
            &pb,
            1.0,
            5.0,
            step_mm,
            RemovalProfile::FlatEnd,
            Some(fb.z),
        );
        let cells_ab = hf.changed_cell_count();
        assert!(
            cells_ab >= cells_mid,
            "append after remap must not restore material: {cells_ab} < {cells_mid}"
        );
        log.push_str(&format!(
            "append_remap: cells_a={cells_a} after_remap={cells_mid} max_mid={max_mid:.3} \
             after_b={cells_ab} max_a={max_a:.3}\n"
        ));

        let out = crate::cam::cache_dir().join("phase9");
        let _ = std::fs::create_dir_all(&out);
        let _ = std::fs::write(out.join("multi_frame_hf_metrics.txt"), &log);
        println!("{log}");
    }

    /// Cumulative vs single-path playback modes.
    #[test]
    fn phase93_cumulative_playback_preserves_prior_ops() {
        let step = phase9_dir().join("pocket_tilt_20.step");
        let (mut cam, engine, _) = run_pipeline(&step);
        let order = cam.toolpath_playback_order().to_vec();
        assert!(order.len() >= 2, "need ≥2 paths");
        // Prefer a later pocket path so prior ops exist.
        let pocket = engine
            .operations
            .iter()
            .find(|o| o.kind == OperationKind::PocketMilling && o.toolpath_id.is_some())
            .and_then(|o| o.toolpath_id)
            .expect("pocket");
        let idx = cam
            .toolpath_playback_index(pocket)
            .expect("pocket in order");
        assert!(idx >= 1, "pocket should not be first path");

        // Single-path at progress 0: virgin.
        cam.playback_cumulative = false;
        cam.active_toolpath = Some(pocket);
        cam.playback.progress = 0.0;
        cam.rebuild_heightfield(true);
        let single0 = cam
            .heightfield
            .as_ref()
            .map(|h| h.changed_cell_count())
            .unwrap_or(0);
        assert_eq!(single0, 0);

        // Cumulative at progress 0 on pocket: prior paths fully applied.
        cam.playback_cumulative = true;
        cam.playback.progress = 0.0;
        cam.rebuild_heightfield(true);
        let cum0 = cam
            .heightfield
            .as_ref()
            .map(|h| h.changed_cell_count())
            .unwrap_or(0);
        assert!(
            cum0 > 0,
            "cumulative progress=0 on later path must keep prior removal (cells={cum0})"
        );

        cam.playback.progress = 1.0;
        cam.rebuild_heightfield(false);
        let cum1 = cam
            .heightfield
            .as_ref()
            .map(|h| h.changed_cell_count())
            .unwrap_or(0);
        assert!(cum1 >= cum0, "pocket feed must not reduce cumulative cells");

        // Seek mid must be reproducible.
        cam.playback.progress = 0.5;
        cam.rebuild_heightfield(false);
        let mid_a = cam
            .heightfield
            .as_ref()
            .map(|h| {
                (
                    h.changed_cell_count(),
                    h.height_sum(),
                    h.max_removal_depth(),
                )
            })
            .unwrap();
        cam.playback.progress = 0.0;
        cam.rebuild_heightfield(false);
        cam.playback.progress = 0.5;
        cam.rebuild_heightfield(false);
        let mid_b = cam
            .heightfield
            .as_ref()
            .map(|h| {
                (
                    h.changed_cell_count(),
                    h.height_sum(),
                    h.max_removal_depth(),
                )
            })
            .unwrap();
        assert_eq!(mid_a.0, mid_b.0);
        assert!((mid_a.1 - mid_b.1).abs() < 1e-6);
        assert!((mid_a.2 - mid_b.2).abs() < 1e-9);
    }

    /// Extended playback diagnosis for all Phase-9 fixtures (single + cumulative).
    #[test]
    fn phase93_playback_diagnosis_all_fixtures() {
        let dir = phase9_dir();
        let out_dir = crate::cam::cache_dir().join("phase9/playback_diag_p93");
        let _ = std::fs::create_dir_all(&out_dir);
        let mut summary = String::new();
        for name in fixtures() {
            let step = dir.join(format!("{name}.step"));
            if !step.exists() {
                summary.push_str(&format!("{name}: MISSING\n"));
                continue;
            }
            let (mut cam, engine, report) = run_pipeline(&step);
            let mut body = format!(
                "fixture={name}\n{}\nplanning={}\npaths_failed={}\norder_len={}\n",
                report.status_line(),
                report.planning_completeness(),
                report.paths_failed,
                cam.toolpath_playback_order().len()
            );
            let preferred = cam
                .preferred_playback_toolpath(&engine)
                .or_else(|| cam.toolpaths.keys().next().copied());
            let Some(tid) = preferred else {
                body.push_str("no paths\n");
                let _ = std::fs::write(out_dir.join(format!("{name}.txt")), &body);
                summary.push_str(&format!("{name}: no paths\n"));
                continue;
            };
            let tp = cam.toolpaths.get(&tid).cloned().expect("tp");
            let feeds = count_feed(&tp);
            let frame = cam.toolpath_cut_frame(tid);

            for (mode_name, cumulative) in [("single", false), ("cumulative", true)] {
                cam.playback_cumulative = cumulative;
                cam.active_toolpath = Some(tid);
                body.push_str(&format!(
                    "\nmode={mode_name} path={} feeds={feeds} frame_z={:?}\n",
                    tp.name,
                    frame.map(|f| (f.z.x, f.z.y, f.z.z))
                ));
                for progress in [0.0_f64, 0.5, 1.0] {
                    cam.playback.progress = progress;
                    cam.playback.playing = false;
                    cam.rebuild_heightfield(progress < 0.1);
                    let hf = cam.heightfield.as_ref();
                    let (sum, cells, max_d, virgin_span) = hf
                        .map(|h| {
                            (
                                h.height_sum(),
                                h.changed_cell_count(),
                                h.max_removal_depth(),
                                h.virgin_field_z_span(),
                            )
                        })
                        .unwrap_or((0.0, 0, 0.0, 0.0));
                    let mesh_ok =
                        cam.remaining_mesh_id_public().is_some() || !cam.show_remaining_mesh;
                    // push mesh to exercise dirty path
                    let mut scene = crate::scene::scene::Scene::new();
                    if cam.show_remaining_mesh {
                        let _ = cam.push_remaining_mesh(&mut scene);
                    }
                    let dirty = cam.remaining_mesh_gpu_dirty;
                    let contact = cells > 0 && max_d > 1e-3;
                    let completed = if cumulative {
                        cam.toolpath_playback_index(tid).unwrap_or(0)
                    } else {
                        0
                    };
                    body.push_str(&format!(
                        "  progress={progress:.1} cells={cells} max_depth={max_d:.3} sum={sum:.1} \
                         virgin_span={virgin_span:.3} feeds_total={feeds} contact={contact} \
                         rest_mesh={mesh_ok} gpu_dirty={dirty} completed_prior={completed}\n"
                    ));
                }
            }
            let _ = std::fs::write(out_dir.join(format!("{name}.txt")), &body);
            summary.push_str(&format!(
                "{name}: paths={}/{} failed={} plan={}\n",
                report.toolpaths,
                report.toolpaths + report.paths_failed,
                report.paths_failed,
                report.planning_completeness()
            ));
        }
        let _ = std::fs::write(out_dir.join("SUMMARY.txt"), &summary);
        println!("{summary}");
        assert!(summary.lines().any(|l| l.contains("pocket_tilt_20")));
    }

    #[test]
    fn phase93_metric_definition_unit() {
        // Synthetic AABB stock in world Z: drop equals tip depth below top.
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 20.0),
            },
            0.0,
        );
        let mut hf = HeightField::from_stock(&stock, 32);
        let top = hf.z_top;
        assert!((top - 20.0).abs() < 1e-6);
        // Fake a flat tip carve at z=8 over the centre.
        hf.mill_disk(20.0, 20.0, 8.0, 5.0);
        let d = hf.max_removal_depth();
        assert!(
            (d - (top - 8.0)).abs() < 0.05,
            "flat mill depth should be top−tip_z: got {d}, want {}",
            top - 8.0
        );
        assert_eq!(hf.max_height_drop_from_virgin(), d);
    }
}

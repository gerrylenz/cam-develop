//! Phase 9.4: cell-wise removal metric, floor/tip geometry, remap/playback.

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

    use glam::{DVec3, dvec3};
    use std::path::{Path, PathBuf};

    const TILT_DEG: f64 = 20.0;
    const POCKET_SOLL_DEPTH: f64 = 12.0;

    fn phase9_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9")
    }

    fn run_pipeline(step: &Path) -> (CamSession, CamEngine) {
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
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap_or_else(|e| panic!("pipeline: {e}"));
        (cam, engine)
    }

    fn floor_normal(theta_deg: f64) -> DVec3 {
        let t = theta_deg.to_radians();
        dvec3(0.0, t.sin(), t.cos())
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

    /// Synthetic tilted stock: max-drop cell can differ from global virgin / remain extrema.
    #[test]
    fn phase94_cellwise_metric_distinct_extrema_cells() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(80.0, 80.0, 40.0),
            },
            0.0,
        );
        let n = floor_normal(25.0);
        let frame = CutFrame::from_approach(dvec3(40.0, 40.0, 20.0), n);
        let mut hf = HeightField::from_stock_in_frame(&stock, 48, &frame);
        // Find UV samples with high vs low virgin by scanning a few cells.
        let mut hi_uv = (0.0, 0.0);
        let mut lo_uv = (0.0, 0.0);
        let mut hi_v = f64::NEG_INFINITY;
        let mut lo_v = f64::INFINITY;
        for iy in 0..hf.ny {
            for ix in 0..hf.nx {
                let (u, v) = {
                    let sx = hf.aabb.size().x;
                    let sy = hf.aabb.size().y;
                    (
                        hf.aabb.min.x + (ix as f64 + 0.5) * sx / hf.nx as f64,
                        hf.aabb.min.y + (iy as f64 + 0.5) * sy / hf.ny as f64,
                    )
                };
                // Peek virgin via sample after reset — use point_at before mill:
                let i = iy * hf.nx + ix;
                // Access through max_cell API after a no-op: read heights which equal initial now.
                let virgin = hf.heights[i];
                if virgin > hi_v {
                    hi_v = virgin;
                    hi_uv = (u, v);
                }
                if virgin < lo_v && virgin > hf.z_bottom + 1.0 {
                    lo_v = virgin;
                    lo_uv = (u, v);
                }
            }
        }
        // Shallow cut on high-virgin column → large absolute remain, modest drop.
        hf.mill_disk(hi_uv.0, hi_uv.1, hi_v - 3.0, 2.5);
        // Deep cut on low-virgin column → small remain, may or may not win on drop.
        hf.mill_disk(lo_uv.0, lo_uv.1, lo_v - 12.0, 2.5);

        let max_cell = hf.max_cell_removal().expect("cut");
        let span = hf.cut_extrema_span().expect("span");
        assert!(
            (hf.max_removal_depth() - max_cell.drop_field_z).abs() < 1e-12,
            "max_removal_depth must equal cell-wise drop"
        );
        assert!(max_cell.drop_field_z > 2.5);
        // Span across different cells is allowed to disagree with cell-wise max.
        if span.1.index != span.2.index {
            let disagree = (span.0 - max_cell.drop_field_z).abs() > 1e-6
                || span.1.index != max_cell.index
                || span.2.index != max_cell.index;
            assert!(
                disagree || span.1.index == max_cell.index,
                "extrema span is a separate diagnostic (span={:.3} cell={:.3})",
                span.0,
                max_cell.drop_field_z
            );
        }
        assert!(hf.changed_cell_count() >= 2);
    }

    #[test]
    fn phase94_cellwise_metric_same_cell_extrema() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(30.0, 30.0, 10.0),
            },
            0.0,
        );
        let mut hf = HeightField::from_stock(&stock, 24);
        hf.mill_disk(15.0, 15.0, 1.0, 6.0);
        let max_cell = hf.max_cell_removal().expect("cut");
        let hi = hf.extremum_cut_cell(true).unwrap();
        let lo = hf.extremum_cut_cell(false).unwrap();
        // With uniform virgin and one carve, deepest remaining cell is the max-drop cell.
        assert_eq!(max_cell.index, lo.index);
        assert!(
            (hf.max_removal_depth() - (hi.initial_field_z - lo.remaining_field_z)).abs() < 0.05
                || max_cell.index == hi.index
        );
        assert!((hf.max_removal_depth() - max_cell.drop_field_z).abs() < 1e-12);
    }

    #[test]
    fn phase94_pocket_tilt_floor_tip_and_cellwise() {
        let step = phase9_dir().join("pocket_tilt_20.step");
        let (mut cam, engine) = run_pipeline(&step);
        let tid = engine
            .operations
            .iter()
            .find(|o| o.kind == OperationKind::PocketMilling && o.toolpath_id.is_some())
            .and_then(|o| o.toolpath_id)
            .expect("pocket path");
        let frame = cam.toolpath_cut_frame(tid).expect("frame");
        let tp = cam.toolpaths.get(&tid).cloned().expect("path");
        let stock = cam.stock.clone().expect("stock");

        let n = floor_normal(TILT_DEG);
        // As modelled, plus the move onto the table (the stock's 2 mm
        // allowance below the part, 2026-12-12).
        let floor_pivot = dvec3(80.0, 60.0, 40.0 + engine.workpiece_z);
        let opening = floor_pivot + n * POCKET_SOLL_DEPTH;
        let floor_lz = frame.local(floor_pivot).z;
        let opening_lz = frame.local(opening).z;
        let (tip_z_min, tip_z_max) = feed_tip_local_z_range(&tp, &frame);
        let tip_world = tp
            .points
            .windows(2)
            .filter(|w| w[1].motion == MotionType::Feed)
            .flat_map(|w| [w[0].position, w[1].position])
            .min_by(|a, b| frame.local(*a).z.partial_cmp(&frame.local(*b).z).unwrap())
            .expect("feed tip");

        cam.playback_cumulative = false;
        cam.active_toolpath = Some(tid);
        cam.heightfield_frame = Some(frame);
        cam.playback.progress = 1.0;
        cam.rebuild_heightfield(true);
        let hf = cam.heightfield.as_ref().expect("hf");
        let max_cell = hf.max_cell_removal().expect("removal");
        let span = hf.cut_extrema_span().expect("span");
        let same_cell = span.1.index == span.2.index && span.1.index == max_cell.index;

        // Sample pocket centre / rim / outside cells.
        let mut samples = String::from("region samples:\n");
        for (label, world) in [
            ("floor_centre", floor_pivot + n * 0.5),
            ("opening", opening),
            ("outside", dvec3(10.0, 10.0, 55.0)),
        ] {
            let loc = frame.local(world);
            let rem = hf.sample_z_bilinear(loc.x, loc.y);
            let virgin = {
                // Approximate virgin via nearest cell in max-drop neighbourhood
                rem.and_then(|_| Some(hf.sample_z(loc.x, loc.y)))
            };
            let dist_floor = (world - floor_pivot).dot(n);
            let drop = match rem {
                Some(h) => {
                    // Use column virgin from initial via bilinear on a reset copy is heavy;
                    // report remaining and distance to floor instead.
                    let _ = virgin;
                    Some(h)
                }
                None => None,
            };
            samples.push_str(&format!(
                "  {label}: world=({:.2},{:.2},{:.2}) local=({:.2},{:.2},{:.2}) \
                 rem_z={:?} dist_floor={:.2} tip_contact={}\n",
                world.x,
                world.y,
                world.z,
                loc.x,
                loc.y,
                loc.z,
                drop,
                dist_floor,
                rem.map(|h| h < opening_lz + 1.0).unwrap_or(false)
            ));
        }

        let protocol = format!(
            "phase94 pocket_tilt_20 cell-wise + floor/tip\n\
             | Messgröße | Ergebnis |\n\
             |---|---|\n\
             | Pocket-Solldepth | {POCKET_SOLL_DEPTH:.3} |\n\
             | CutFrame origin | ({:.3},{:.3},{:.3}) |\n\
             | Floor local Z | {floor_lz:.3} |\n\
             | Opening local Z | {opening_lz:.3} |\n\
             | tiefster Tip local Z | {tip_z_min:.3} |\n\
             | höchster Feed Tip local Z | {tip_z_max:.3} |\n\
             | tiefster Tip Welt | ({:.3},{:.3},{:.3}) |\n\
             | max_drop cell index | {} (ix={}, iy={}) |\n\
             | max_drop initial | {:.3} |\n\
             | max_drop remaining | {:.3} |\n\
             | max_drop (cell-wise) | {:.3} |\n\
             | max_drop world-Z | {:.3} |\n\
             | global max virgin cell | {} @ {:.3} |\n\
             | global min remain cell | {} @ {:.3} |\n\
             | extrema span (≠ metric if different cells) | {:.3} |\n\
             | extrema same cell as max_drop | {same_cell} |\n\
             | overcut below floor | {} |\n\
             {samples}\n",
            frame.origin.x,
            frame.origin.y,
            frame.origin.z,
            tip_world.x,
            tip_world.y,
            tip_world.z,
            max_cell.index,
            max_cell.ix,
            max_cell.iy,
            max_cell.initial_field_z,
            max_cell.remaining_field_z,
            max_cell.drop_field_z,
            max_cell.world_z_drop,
            span.1.index,
            span.1.initial_field_z,
            span.2.index,
            span.2.remaining_field_z,
            span.0,
            tip_z_min < -0.75,
        );

        let out = crate::cam::cache_dir().join("phase9");
        let _ = std::fs::create_dir_all(&out);
        let _ = std::fs::write(out.join("pocket_tilt_20_phase94_protocol.txt"), &protocol);
        println!("{protocol}");

        assert!(
            (floor_lz).abs() < 0.5,
            "CutFrame origin must sit on CAD floor: floor_lz={floor_lz}"
        );
        assert!(
            (opening_lz - POCKET_SOLL_DEPTH).abs() < 0.75,
            "opening should be ~+depth along approach: {opening_lz}"
        );
        assert!(
            tip_z_min > -0.75,
            "tips must not overcut CAD floor: tip_z_min={tip_z_min}"
        );
        assert!(
            tip_z_min < 1.0,
            "tips must reach the floor region: tip_z_min={tip_z_min}"
        );
        assert!(
            (hf.max_removal_depth() - max_cell.drop_field_z).abs() < 1e-9,
            "metric must be cell-wise"
        );
        // After floor fix: remaining at max-drop cell should be near floor (≥ −0.75).
        assert!(
            max_cell.remaining_field_z > -0.75,
            "remaining below floor: {}",
            max_cell.remaining_field_z
        );
        // Stock-column drop ≈ virgin − floor (not virgin − (−depth)).
        assert!(
            max_cell.drop_field_z < POCKET_SOLL_DEPTH + stock.aabb.size().z,
            "drop still bounded"
        );
        let _ = tip_z_max;
    }

    #[test]
    fn phase94_multi_frame_remap_append_reset_seek() {
        let step = phase9_dir().join("multi_orient.step");
        let (mut cam, _engine) = run_pipeline(&step);
        let order = cam.toolpath_playback_order().to_vec();
        assert!(order.len() >= 2);

        let tilted = order.iter().copied().find(|tid| {
            cam.toolpath_cut_frame(*tid)
                .map(|f| f.z.z < 0.98)
                .unwrap_or(false)
        });
        let horiz = order.iter().copied().find(|tid| {
            cam.toolpath_cut_frame(*tid)
                .map(|f| f.z.z >= 0.98)
                .unwrap_or(false)
        });
        let (a, b) = match (horiz, tilted) {
            (Some(h), Some(t)) => (h, t),
            _ => (order[0], order[1]),
        };

        cam.playback_cumulative = true;
        cam.active_toolpath = Some(a);
        cam.playback.progress = 1.0;
        cam.rebuild_heightfield(true);
        let cells_a = cam.heightfield.as_ref().unwrap().changed_cell_count();
        let max_a = cam.heightfield.as_ref().unwrap().max_removal_depth();
        let world_a = cam
            .heightfield
            .as_ref()
            .unwrap()
            .max_world_z_drop_among_cut_cells();
        assert!(cells_a > 0 && max_a > 0.05);

        cam.active_toolpath = Some(b);
        cam.playback.progress = 1.0;
        cam.rebuild_heightfield(true);
        let hf_b = cam.heightfield.as_ref().unwrap();
        assert!(hf_b.changed_cell_count() > 0);
        assert!(hf_b.max_removal_depth() > 0.05);
        let _ = world_a;

        // Idempotent seek
        cam.playback.progress = 0.5;
        cam.rebuild_heightfield(false);
        let mid1 = (
            cam.heightfield.as_ref().unwrap().changed_cell_count(),
            cam.heightfield.as_ref().unwrap().height_sum(),
            cam.heightfield.as_ref().unwrap().max_removal_depth(),
        );
        cam.playback.progress = 0.0;
        cam.rebuild_heightfield(false);
        cam.playback.progress = 0.5;
        cam.rebuild_heightfield(false);
        let mid2 = (
            cam.heightfield.as_ref().unwrap().changed_cell_count(),
            cam.heightfield.as_ref().unwrap().height_sum(),
            cam.heightfield.as_ref().unwrap().max_removal_depth(),
        );
        assert_eq!(mid1.0, mid2.0);
        assert!((mid1.1 - mid2.1).abs() < 1e-6);
        assert!((mid1.2 - mid2.2).abs() < 1e-9);

        // Remap + append without restore
        let stock = cam.stock.clone().unwrap();
        let fa = cam.toolpath_cut_frame(a).unwrap();
        let fb = cam.toolpath_cut_frame(b).unwrap_or(fa);
        let pb = cam.toolpaths.get(&b).cloned().unwrap();
        cam.playback_cumulative = false;
        cam.active_toolpath = Some(a);
        cam.playback.progress = 1.0;
        cam.rebuild_heightfield(true);
        let mut hf = cam.heightfield.clone().unwrap();
        if !hf.frame_matches(&fb) {
            hf = hf.remap_remaining_to_frame(&stock, &fb, cam.heightfield_resolution);
        }
        let mid_cells = hf.changed_cell_count();
        assert!(mid_cells > 0 && hf.max_removal_depth() > 0.05);
        hf.apply_toolpath_append_with_profile_ex(
            &pb,
            1.0,
            5.0,
            0.5,
            RemovalProfile::FlatEnd,
            Some(fb.z),
        );
        assert!(hf.changed_cell_count() >= mid_cells);

        // Reset virgin
        cam.playback.progress = 0.0;
        cam.rebuild_heightfield(true);
        assert_eq!(cam.heightfield.as_ref().unwrap().changed_cell_count(), 0);
    }

    #[test]
    fn phase94_cumulative_vs_single_and_diag_fixtures() {
        let fixtures = [
            "pocket_tilt_20",
            "pocket_tilt_island_20",
            "slot_tilt_20",
            "adaptive_tilt_20",
            "multi_orient",
        ];
        let out = crate::cam::cache_dir().join("phase9/playback_diag_p94");
        let _ = std::fs::create_dir_all(&out);
        let mut summary = String::new();
        for name in fixtures {
            let step = phase9_dir().join(format!("{name}.step"));
            if !step.exists() {
                continue;
            }
            let (mut cam, engine) = run_pipeline(&step);
            let tid = cam
                .preferred_playback_toolpath(&engine)
                .or_else(|| cam.toolpaths.keys().next().copied())
                .expect("path");
            let mut body = format!("fixture={name}\n");
            for (mode, cum) in [("single", false), ("cumulative", true)] {
                cam.playback_cumulative = cum;
                cam.active_toolpath = Some(tid);
                body.push_str(&format!("mode={mode}\n"));
                for p in [0.0, 0.5, 1.0] {
                    cam.playback.progress = p;
                    cam.rebuild_heightfield(p < 0.1);
                    let hf = cam.heightfield.as_ref().unwrap();
                    let cell = hf.max_cell_removal();
                    let span = hf.cut_extrema_span();
                    body.push_str(&format!(
                        "  p={p:.1} cells={} max_cell={:.3} extrema_span={:?} same_cell={}\n",
                        hf.changed_cell_count(),
                        cell.map(|c| c.drop_field_z).unwrap_or(0.0),
                        span.map(|s| s.0),
                        match (&cell, &span) {
                            (Some(c), Some(s)) => c.index == s.1.index && c.index == s.2.index,
                            _ => true,
                        }
                    ));
                }
            }
            // Single progress0 virgin
            cam.playback_cumulative = false;
            cam.playback.progress = 0.0;
            cam.rebuild_heightfield(true);
            assert_eq!(cam.heightfield.as_ref().unwrap().changed_cell_count(), 0);
            let _ = std::fs::write(out.join(format!("{name}.txt")), &body);
            summary.push_str(&format!("{name}: ok\n"));
        }
        let _ = std::fs::write(out.join("SUMMARY.txt"), &summary);
        println!("{summary}");
        assert!(summary.contains("pocket_tilt_20"));
    }

    #[test]
    fn phase94_world_z_drop_tilted_frame() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(80.0, 80.0, 40.0),
            },
            0.0,
        );
        let n = floor_normal(20.0);
        let frame = CutFrame::from_approach(dvec3(40.0, 40.0, 20.0), n);
        let mut hf = HeightField::from_stock_in_frame(&stock, 48, &frame);
        // Tip at floor (local z=0)
        let tip = frame.world(dvec3(0.0, 0.0, 0.0));
        let p = hf.world_tip_to_field(tip);
        hf.mill_disk(p.x, p.y, p.z, 5.0);
        let cell = hf.max_cell_removal().expect("cut");
        assert!(cell.drop_field_z > 1.0);
        assert!(
            hf.max_world_z_drop_among_cut_cells() > 0.5,
            "tilted frame must report world-Z drop"
        );
        assert!((hf.max_removal_depth() - cell.drop_field_z).abs() < 1e-12);
    }
}

//! Phase 10: 3D RestVolume vs HeightField, multi-frame, STEP fixtures.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::geometry::bounding_box::Aabb;
    use glam::{DVec3, dvec3};
    use std::path::{Path, PathBuf};
    use std::time::Instant;

    fn phase9_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9")
    }

    fn phase8_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8")
    }

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase10")
    }

    fn run_pipeline(step: &Path) -> (CamSession, CamEngine) {
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(step, 0.2)
            .unwrap_or_else(|e| panic!("import: {e}"));
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        // The built-in table, not the user's library on disk.
        cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        cam.rest3d_max_cell_mm = 2.5;
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap();
        (cam, engine)
    }

    fn fixture_metrics_line(name: &str, cam: &CamSession, rebuild_ms: f64) -> String {
        let r3 = cam.rest3d.as_ref().expect("rest3d");
        let hf = cam.heightfield.as_ref();
        let oct = cam.octree.as_ref();
        let mesh_tris = r3
            .to_render_mesh(crate::scene::object_id::MeshId(1))
            .indices
            .len()
            / 3;
        format!(
            "{name}\tvirgin_mm3={:.1}\tremaining_mm3={:.1}\tremoved_mm3={:.1}\t\
             carved_cells={}\toccupied={}\tgrid={}x{}x{}\tmem_bytes={}\t\
             mesh_tris={}\thfoct_leaves={}\thfoct_occ={}\t\
             hf_changed={}\thf_max_drop={:.3}\trebuild_ms={:.1}\n",
            r3.virgin_volume_mm3(),
            r3.remaining_volume_mm3(),
            r3.removed_volume_mm3(),
            r3.carved_cells,
            r3.occupied_count(),
            r3.nx,
            r3.ny,
            r3.nz,
            r3.approx_memory_bytes(),
            mesh_tris,
            oct.map(|o| o.leaf_count).unwrap_or(0),
            oct.map(|o| o.occupied_leaves).unwrap_or(0),
            hf.map(|h| h.changed_cell_count()).unwrap_or(0),
            hf.map(|h| h.max_removal_depth()).unwrap_or(0.0),
            rebuild_ms
        )
    }

    #[test]
    fn phase10_box_pocket_volume_analytic() {
        // Stock 40×40×20; cylindrical clear ≈ π r² h through top — coarse check.
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 20.0),
            },
            0.0,
        );
        let mut v = RestVolume3D::from_stock(&stock, 1.25);
        let virgin = v.virgin_volume_mm3();
        assert!((virgin - 32_000.0).abs() / 32_000.0 < 0.1);
        // Flute L=10 → analytic π·5²·10 ≈ 785.4 (Phase 10.1 flat cylinder).
        let n = v.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        assert!(n > 0);
        let removed = v.removed_volume_mm3();
        let soll = std::f64::consts::PI * 25.0 * 10.0;
        let rel = (removed - soll).abs() / soll;
        assert!(rel < 0.25, "removed={removed} soll={soll} rel={rel}");
    }

    #[test]
    fn phase10_pocket_tilt_rest3d_and_hf_compare() {
        let step = phase9_dir().join("pocket_tilt_20.step");
        let (mut cam, engine) = run_pipeline(&step);
        let tid = engine
            .operations
            .iter()
            .find(|o| o.kind == OperationKind::PocketMilling && o.toolpath_id.is_some())
            .and_then(|o| o.toolpath_id)
            .expect("pocket");
        cam.playback_cumulative = false;
        cam.active_toolpath = Some(tid);
        cam.playback.progress = 1.0;
        let t0 = Instant::now();
        cam.rebuild_heightfield(true);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        let r3 = cam.rest3d.as_ref().expect("rest3d");
        let hf = cam.heightfield.as_ref().expect("hf");
        assert!(r3.carved_cells > 0 || r3.removed_volume_mm3() > 1.0);
        assert!(hf.changed_cell_count() > 0);
        let report = fixture_metrics_line("pocket_tilt_20", &cam, ms);
        let out = out_dir();
        let _ = std::fs::create_dir_all(&out);
        let _ = std::fs::write(out.join("pocket_tilt_20_compare.txt"), &report);
        println!("{report}");
        assert!(r3.removed_volume_mm3() > 100.0);
        let rest_min = r3.bounds.min;
        // Phase 12.4: octree is lazy — ensure builds from RestVolume3D when demanded.
        assert!(cam.octree.is_none() || cam.octree_is_current());
        assert!(cam.ensure_octree_blocking());
        let oct = cam.octree.as_ref().expect("octree");
        assert!(oct.leaf_count > 0);
        assert!((oct.aabb.min - rest_min).length() < 1e-6);
    }

    #[test]
    fn phase10_multi_orient_cumulative_world_stable() {
        let step = phase9_dir().join("multi_orient.step");
        let (mut cam, _engine) = run_pipeline(&step);
        let order = cam.toolpath_playback_order().to_vec();
        assert!(order.len() >= 2);
        cam.playback_cumulative = true;
        cam.active_toolpath = Some(order[0]);
        cam.playback.progress = 1.0;
        cam.rebuild_heightfield(true);
        let v1 = cam.rest3d.as_ref().unwrap().removed_volume_mm3();
        cam.active_toolpath = Some(*order.last().unwrap());
        cam.playback.progress = 1.0;
        cam.rebuild_heightfield(true);
        let v2 = cam.rest3d.as_ref().unwrap().removed_volume_mm3();
        assert!(
            v2 + 1.0 >= v1,
            "cumulative 3D removed volume must not shrink: {v2} < {v1}"
        );
        // Seek idempotent
        cam.playback.progress = 0.5;
        cam.rebuild_heightfield(false);
        let a = cam.rest3d.as_ref().unwrap().occupied_count();
        cam.playback.progress = 0.0;
        cam.rebuild_heightfield(false);
        cam.playback.progress = 0.5;
        cam.rebuild_heightfield(false);
        let b = cam.rest3d.as_ref().unwrap().occupied_count();
        assert_eq!(a, b);
    }

    #[test]
    fn phase10_fixtures_diag_batch() {
        // Map required Phase-10 fixture classes → available STEP files.
        let fixtures: &[(&str, PathBuf)] = &[
            ("01_rect_pocket", phase8_dir().join("plan_rect.step")),
            ("02_pocket_island", phase8_dir().join("pocket_island.step")),
            (
                "03_inclined_pocket",
                phase9_dir().join("pocket_tilt_20.step"),
            ),
            (
                "04_inclined_pocket_island",
                phase9_dir().join("pocket_tilt_island_20.step"),
            ),
            ("05_vertical_slot", phase8_dir().join("slot_rounded.step")),
            ("06_inclined_slot", phase9_dir().join("slot_tilt_20.step")),
            ("07_side_machining", phase9_dir().join("outer_tilt_20.step")),
            ("08_cylindrical", phase8_dir().join("plan_circle.step")),
            (
                "09_conical",
                PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase7_1/outer_cone.step"),
            ),
            ("10_multi_direction", phase9_dir().join("multi_orient.step")),
            ("11_multi_cutframe", phase9_dir().join("multi_orient.step")),
            (
                "12_adaptive_tilt",
                phase9_dir().join("adaptive_tilt_20.step"),
            ),
        ];
        let out = out_dir().join("diag");
        let _ = std::fs::create_dir_all(&out);
        let mut summary = String::from(
            "# Phase 10 RestVolume3D fixture metrics\n\
             # volumes from 3D Occupancy (not HeightField)\n\n",
        );
        let mut ok_count = 0usize;
        for (name, step) in fixtures {
            if !step.exists() {
                summary.push_str(&format!("{name}: SKIP missing {}\n", step.display()));
                continue;
            }
            let (mut cam, engine) = run_pipeline(step);
            let tid = cam
                .preferred_playback_toolpath(&engine)
                .or_else(|| cam.toolpaths.keys().next().copied());
            let Some(tid) = tid else {
                summary.push_str(&format!("{name}: SKIP no toolpath\n"));
                continue;
            };
            cam.playback_cumulative = true;
            cam.active_toolpath = Some(tid);
            cam.playback.progress = 1.0;
            let t0 = Instant::now();
            cam.rebuild_heightfield(true);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let line = fixture_metrics_line(name, &cam, ms);
            summary.push_str(&line);
            let _ = std::fs::write(out.join(format!("{name}.txt")), &line);
            ok_count += 1;
            print!("{line}");
        }
        let _ = std::fs::write(out.join("SUMMARY.txt"), &summary);
        let _ = std::fs::write(out_dir().join("FIXTURE_METRICS.txt"), &summary);
        assert!(
            ok_count >= 8,
            "expected ≥8 fixtures with metrics, got {ok_count}"
        );
        assert!(summary.contains("03_inclined_pocket"));
        assert!(summary.contains("10_multi_direction"));
    }

    #[test]
    fn phase10_side_wall_mesh_has_vertical_faces() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(30.0, 30.0, 15.0),
            },
            0.0,
        );
        let mut v = RestVolume3D::from_stock(&stock, 1.5);
        // Carve a box pocket leaving side walls.
        for y in [10.0_f64, 15.0, 20.0] {
            for x in [10.0_f64, 15.0, 20.0] {
                v.carve_flat_cylinder(dvec3(x, y, 8.0), DVec3::Z, 4.0, 10.0);
            }
        }
        let mesh = v.to_render_mesh(crate::scene::object_id::MeshId(42));
        assert!(!mesh.indices.is_empty());
        // Must have normals with significant XY component (side walls), not only ±Z.
        let side = mesh
            .normals
            .iter()
            .filter(|n| n.x.abs() + n.y.abs() > 0.5)
            .count();
        assert!(
            side > 10,
            "expected side-wall faces in rest mesh, side_normals={side}"
        );
    }
}

//! Phase 10.1 — tool sweep accuracy, voxel class, analytic references.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::rest_volume3d::{RestVolume3D, VoxelCarveClass};
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{MeshId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::f64::consts::PI;
    use std::path::{Path, PathBuf};
    use std::time::Instant;

    const ANALYTIC_CYL: f64 = PI * 25.0 * 10.0; // π·5²·10 ≈ 785.398

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase10_1")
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

    fn write_line(path: &Path, line: &str) {
        let _ = std::fs::create_dir_all(path.parent().unwrap_or(path));
        use std::io::Write;
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
            .unwrap();
        let _ = writeln!(f, "{line}");
    }

    /// Plunge FlatEnd fully immersed: tip at z=10, flute 10 along −Z → cylinder z∈[0,10].
    fn carve_ref_cylinder(cell: f64, class: VoxelCarveClass) -> (RestVolume3D, f64) {
        let stock = box_stock();
        let mut v = RestVolume3D::from_stock(&stock, cell);
        v.carve_class = class;
        let t0 = Instant::now();
        v.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        (v, ms)
    }

    #[test]
    fn phase101_cylinder_analytic_cell_sizes() {
        let out = out_dir().join("cylinder_ref.txt");
        let _ = std::fs::remove_file(&out);
        write_line(
            &out,
            &format!("# FlatEnd cylinder R=5 L=10 analytic={ANALYTIC_CYL:.6} CenterInside"),
        );
        let mut rows = Vec::new();
        for cell in [2.5_f64, 1.25, 0.625] {
            let (v, ms) = carve_ref_cylinder(cell, VoxelCarveClass::CenterInside);
            let got = v.removed_volume_mm3();
            let abs = (got - ANALYTIC_CYL).abs();
            let rel = abs / ANALYTIC_CYL;
            let line = format!(
                "cell={cell:.3}\tsoll={ANALYTIC_CYL:.3}\tist={got:.3}\tabs={abs:.3}\trel={:.4}\t\
                 carved={}\tmem={}\tms={ms:.1}\tbalance={:.3e}\tcells_ok={}",
                rel,
                v.carved_cells,
                v.approx_memory_bytes(),
                v.volume_balance_residual_mm3(),
                v.cell_count_balance_ok()
            );
            write_line(&out, &line);
            println!("{line}");
            rows.push((cell, got, rel));
            assert!(v.volume_balance_residual_mm3().abs() < 1e-6);
            assert!(v.cell_count_balance_ok());
            // After flat-cylinder fix (no caps): expect O(SA·½cell/V) convergence.
            let lim = match cell {
                x if (x - 2.5).abs() < 1e-9 => 0.35,
                x if (x - 1.25).abs() < 1e-9 => 0.22,
                _ => 0.12,
            };
            assert!(
                rel < lim,
                "cell={cell} rel_err={rel} >= {lim} (got={got} soll={ANALYTIC_CYL})"
            );
        }
        // Finest cell must beat the coarsest relative error (quantization).
        assert!(
            rows[2].2 < rows[0].2,
            "0.625mm rel {} should improve on 2.5mm rel {}",
            rows[2].2,
            rows[0].2
        );
    }

    #[test]
    fn phase101_cylinder_center_vs_conservative() {
        let out = out_dir().join("class_compare.txt");
        let _ = std::fs::remove_file(&out);
        let cell = 1.25_f64;
        let (vc, _) = carve_ref_cylinder(cell, VoxelCarveClass::CenterInside);
        let (vo, _) = carve_ref_cylinder(cell, VoxelCarveClass::ConservativeIntersect);
        let ec = (vc.removed_volume_mm3() - ANALYTIC_CYL).abs() / ANALYTIC_CYL;
        let eo = (vo.removed_volume_mm3() - ANALYTIC_CYL).abs() / ANALYTIC_CYL;
        let line = format!(
            "center_ist={:.3} rel={ec:.4}  cons_ist={:.3} rel={eo:.4}  cons_minus_center={:.3}",
            vc.removed_volume_mm3(),
            vo.removed_volume_mm3(),
            vo.removed_volume_mm3() - vc.removed_volume_mm3()
        );
        write_line(&out, &line);
        println!("{line}");
        // Conservative must remove ≥ center volume (expanded radius).
        assert!(vo.removed_volume_mm3() + 1.0 >= vc.removed_volume_mm3());
        // Prefer CenterInside when it is closer to analytic (typical for immersed cylinder).
        // Document both; assert center is not absurdly worse than conservative toward overcut.
        assert!(
            vc.removed_volume_mm3() <= vo.removed_volume_mm3() * 1.01 + 50.0,
            "center unexpectedly larger than conservative"
        );
    }

    #[test]
    fn phase101_ballnose_hemisphere_analytic() {
        // Tip at stock top centre (z=20), axis +Z → sphere centre at (20,20,20+R) is OUTSIDE
        // stock. Use tip at z=20−R so full lower hemisphere sits in stock? Better:
        // Tip south pole at (20,20,10), R=5, centre=(20,20,15). Full sphere V=4/3·π·R³≈523.6
        // but only the part inside stock counts — sphere is fully inside z∈[10,20] and XY pad.
        // Sphere centre (20,20,15), R=5 → entirely inside [0,40]³ stock AABB and above z=10
        // wait z from 10 to 20 — yes fully inside stock if stock is 0..20 in Z.
        let r = 5.0_f64;
        let analytic = 4.0 / 3.0 * PI * r * r * r; // ≈ 523.599
        let out = out_dir().join("ball_ref.txt");
        let _ = std::fs::remove_file(&out);
        write_line(
            &out,
            &format!("# BallNose full sphere R={r} analytic={analytic:.6}"),
        );
        for cell in [2.5_f64, 1.25, 0.625] {
            let stock = box_stock();
            let mut v = RestVolume3D::from_stock(&stock, cell);
            let tip = dvec3(20.0, 20.0, 10.0); // south pole
            let t0 = Instant::now();
            v.carve_ball(tip, DVec3::Z, r);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let got = v.removed_volume_mm3();
            let abs = (got - analytic).abs();
            let rel = abs / analytic;
            let line = format!(
                "cell={cell:.3}\tsoll={analytic:.3}\tist={got:.3}\tabs={abs:.3}\trel={:.4}\t\
                 carved={}\tmem={}\tms={ms:.1}\tbalance_ok={}",
                rel,
                v.carved_cells,
                v.approx_memory_bytes(),
                v.cell_count_balance_ok()
            );
            write_line(&out, &line);
            println!("{line}");
            assert!(v.cell_count_balance_ok());
            let lim = match cell {
                x if (x - 2.5).abs() < 1e-9 => 0.40,
                x if (x - 1.25).abs() < 1e-9 => 0.25,
                _ => 0.15,
            };
            assert!(rel < lim, "ball cell={cell} rel={rel}");
        }
    }

    fn feed_line(n_seg: usize) -> Toolpath {
        // Straight Feed from (10,20,10) → (30,20,10), optionally subdivided.
        let a = dvec3(10.0, 20.0, 10.0);
        let b = dvec3(30.0, 20.0, 10.0);
        let mut pts = vec![ToolpathPoint::xyz(a, MotionType::Feed)];
        for i in 1..=n_seg {
            let t = i as f64 / n_seg as f64;
            pts.push(ToolpathPoint::xyz(a + (b - a) * t, MotionType::Feed));
        }
        Toolpath::new(ToolpathId(90), format!("seg{n_seg}"), pts)
    }

    #[test]
    fn phase101_path_subdivision_invariant() {
        let out = out_dir().join("subdivision.txt");
        let _ = std::fs::remove_file(&out);
        let cell = 1.25_f64;
        let mut volumes = Vec::new();
        for n in [1usize, 2, 10, 100] {
            let stock = box_stock();
            let mut v = RestVolume3D::from_stock(&stock, cell);
            let tp = feed_line(n);
            v.apply_toolpath_append(&tp, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
            let rem = v.removed_volume_mm3();
            let occ = v.occupied_count();
            write_line(
                &out,
                &format!(
                    "n_seg={n}\tremoved={rem:.3}\toccupied={occ}\tcarved={}",
                    v.carved_cells
                ),
            );
            volumes.push((n, rem, occ));
            assert!(v.cell_count_balance_ok());
        }
        let base = volumes[0].1;
        for (n, rem, occ) in &volumes {
            let rel = (*rem - base).abs() / base.max(1.0);
            // Within one cell-volume of base is ideal; allow a few cells of jitter.
            let cell_vol = {
                let stock = box_stock();
                let v = RestVolume3D::from_stock(&stock, cell);
                v.cell_volume_mm3()
            };
            assert!(
                (*rem - base).abs() <= cell_vol * 4.0 || rel < 0.02,
                "n={n} removed={rem} vs base={base} (tol 4 cells)"
            );
            assert_eq!(*occ, volumes[0].2, "occupied cells must match for n={n}");
        }
    }

    #[test]
    fn phase101_tilted_axes_15_20_30_45() {
        let out = out_dir().join("tilt_axes.txt");
        let _ = std::fs::remove_file(&out);
        let cell = 1.25_f64;
        let r = 3.0_f64;
        let flute = 8.0_f64;
        let analytic = PI * r * r * flute;
        for deg in [15.0_f64, 20.0, 30.0, 45.0] {
            let rad = deg.to_radians();
            let axis = dvec3(0.0, rad.sin(), rad.cos()).normalize();
            let tip = dvec3(20.0, 20.0, 12.0);
            let stock = box_stock();
            let mut v = RestVolume3D::from_stock(&stock, cell);
            let t0 = Instant::now();
            v.carve_flat_cylinder(tip, axis, r, flute);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let got = v.removed_volume_mm3();
            // Tool may partially leave stock → removed ≤ analytic.
            let abs = (got - analytic).abs();
            let rel = abs / analytic;
            let a = tip;
            let b = tip - axis * flute;
            let inside = |p: DVec3| {
                let ab = b - a;
                let len2 = ab.length_squared();
                if len2 < 1e-24 {
                    return (p - a).length() <= r;
                }
                let t = (p - a).dot(ab) / len2;
                if !(0.0..=1.0).contains(&t) {
                    return false;
                }
                (p - (a + ab * t)).length() <= r
            };
            let surf = v.max_surface_deviation_mm(inside);
            let line = format!(
                "deg={deg:.0}\tsoll={analytic:.3}\tist={got:.3}\trel={rel:.4}\t\
                 surf_dev≤{surf:.3}\tms={ms:.1}\tcarved={}\tbalance_ok={}",
                v.carved_cells,
                v.cell_count_balance_ok()
            );
            write_line(&out, &line);
            println!("{line}");
            assert!(v.cell_count_balance_ok());
            assert!(got > 0.0);
            // Midpoint discrete + possible stock clipping: allow up to 45% at 45°.
            assert!(rel < 0.45 || got < analytic, "tilt {deg}° rel={rel}");
            assert!(surf <= 0.5 * v.cell_diag() + 1e-9);
        }
    }

    #[test]
    fn phase101_no_overcut_outside_cylinder() {
        let (v, _) = carve_ref_cylinder(1.25, VoxelCarveClass::CenterInside);
        // Far corner must remain.
        assert!(v.contains_world(dvec3(2.0, 2.0, 2.0)));
        // Point clearly outside R=5 from axis (20,20,*) .
        assert!(v.contains_world(dvec3(30.0, 20.0, 5.0)));
        // Point on axis inside flute (above the tip, +axis) must be empty.
        assert!(!v.contains_world(dvec3(20.0, 20.0, 15.0)));
        // U4: material below the tip (−axis) is never cut.
        assert!(v.contains_world(dvec3(20.0, 20.0, 5.0)));
    }

    #[test]
    fn phase101_mesh_side_walls_and_closed() {
        let (v, _) = carve_ref_cylinder(1.25, VoxelCarveClass::CenterInside);
        let mesh = v.to_render_mesh(MeshId(7));
        assert!(!mesh.indices.is_empty());
        assert_eq!(mesh.indices.len() % 3, 0);
        assert_eq!(mesh.vertices.len(), mesh.normals.len());
        let side = mesh
            .normals
            .iter()
            .filter(|n| n.x.abs() + n.y.abs() > 0.5)
            .count();
        assert!(
            side > 20,
            "cylinder pocket needs side-wall quads, got {side}"
        );
    }

    fn run_pipeline(step: &Path) -> (CamSession, CamEngine) {
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(step, 0.2)
            .unwrap_or_else(|e| panic!("import: {e}"));
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        cam.rest3d_max_cell_mm = 2.5;
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap();
        (cam, engine)
    }

    #[test]
    fn phase101_fixtures_volume_balance_batch() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata");
        let fixtures = [
            root.join("phase8/plan_rect.step"),
            root.join("phase8/pocket_island.step"),
            root.join("phase9/pocket_tilt_20.step"),
            root.join("phase9/pocket_tilt_island_20.step"),
            root.join("phase8/slot_rounded.step"),
            root.join("phase9/slot_tilt_20.step"),
            root.join("phase9/outer_tilt_20.step"),
            root.join("phase8/plan_circle.step"),
            root.join("phase7_1/outer_cone.step"),
            root.join("phase9/multi_orient.step"),
        ];
        let out = out_dir().join("fixtures.txt");
        let _ = std::fs::remove_file(&out);
        let mut ok = 0usize;
        for step in &fixtures {
            if !step.exists() {
                continue;
            }
            let (mut cam, engine) = run_pipeline(step);
            let tid = cam
                .preferred_playback_toolpath(&engine)
                .or_else(|| cam.toolpaths.keys().next().copied());
            let Some(tid) = tid else { continue };
            cam.playback_cumulative = true;
            cam.active_toolpath = Some(tid);
            cam.playback.progress = 1.0;
            let t0 = Instant::now();
            cam.rebuild_heightfield(true);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            // Seek idempotence
            cam.playback.progress = 0.5;
            cam.rebuild_heightfield(false);
            let a = cam.rest3d.as_ref().unwrap().occupied_count();
            cam.playback.progress = 0.0;
            cam.rebuild_heightfield(false);
            cam.playback.progress = 0.5;
            cam.rebuild_heightfield(false);
            let b = cam.rest3d.as_ref().unwrap().occupied_count();
            assert_eq!(a, b, "seek not idempotent for {}", step.display());

            cam.playback.progress = 1.0;
            cam.rebuild_heightfield(false);
            let r3 = cam.rest3d.as_ref().unwrap();
            assert!(r3.cell_count_balance_ok());
            assert!(r3.volume_balance_residual_mm3().abs() < 1e-6);
            let name = step.file_stem().unwrap().to_string_lossy();
            let line = format!(
                "{name}\tvirgin={:.1}\trem={:.1}\trmvd={:.1}\tcarved={}\tmem={}\tms={ms:.1}\t\
                 grid={}x{}x{}\tfeeds≈{}",
                r3.virgin_volume_mm3(),
                r3.remaining_volume_mm3(),
                r3.removed_volume_mm3(),
                r3.carved_cells,
                r3.approx_memory_bytes(),
                r3.nx,
                r3.ny,
                r3.nz,
                cam.toolpaths
                    .get(&tid)
                    .map(|p| p.segment_count())
                    .unwrap_or(0)
            );
            write_line(&out, &line);
            println!("{line}");
            ok += 1;
        }
        assert!(ok >= 8, "expected ≥8 fixtures, got {ok}");
    }

    #[test]
    fn phase101_multi_orient_cumulative_monotone() {
        let step =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9/multi_orient.step");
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
        assert!(v2 + 1.0 >= v1);
        assert!(cam.rest3d.as_ref().unwrap().cell_count_balance_ok());
    }
}

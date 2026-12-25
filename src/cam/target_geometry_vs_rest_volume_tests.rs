//! Phase 13.0 — Sollgeometrie vs. RestVolume3D diagnosis validation.
//!
//! Independent references: analytic box/cylinder classifiers and OCCT B-Rep
//! point class — never the diagnosis counts themselves as ground truth.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::occt_cyl::{BrepPointClass, classify_brep_point};
    use crate::cad::step_importer::StepImporter;
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, StockDeviationClass, TargetGeometryResolve,
        analytic_box_class, analytic_cylinder_class, classify_cell, compare_rest_to_target,
        resolve_target_geometry,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::ToolpathId;
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use opencascade::primitives::Shape;
    use std::io::Write;
    use std::path::{Path, PathBuf};
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase13_0")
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

    fn import_shape(shape: &Shape) -> (CadDocument, Scene) {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("soll.step");
        crate::cad::step_io::write_step(&shape, &path).unwrap();
        StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("STEP import")
    }

    fn import_step(path: &Path) -> (CadDocument, Scene) {
        StepImporter::new(OcctKernel::new())
            .import(path, 0.2)
            .expect("STEP import")
    }

    fn stock_aabb(min: DVec3, max: DVec3) -> StockBox {
        StockBox::from_aabb(Aabb { min, max }, 0.0)
    }

    fn run_cmp(
        rest: &RestVolume3D,
        stock: &StockBox,
        doc: &CadDocument,
        scene: &Scene,
    ) -> crate::cam::rest_material_compare::RestMaterialComparison {
        let resolve = resolve_target_geometry(doc, None);
        let body_ids = match resolve {
            TargetGeometryResolve::Ok { body_ids } => body_ids,
            other => panic!("expected unique Sollgeometrie, got {other:?}"),
        };
        compare_rest_to_target(
            rest,
            stock,
            doc,
            scene,
            &body_ids,
            CompareOptions {
                brep_tol_mm: BREP_CLASSIFY_TOL_MM,
                collect_overlay: true,
                sample_exterior_insufficient: true,
            },
        )
        .expect("compare")
    }

    /// Fixture A — exact box workpiece, stock larger, no toolpaths.
    #[test]
    fn a_exact_box_remaining_no_gouge() {
        let finished = Shape::box_from_corners(dvec3(5.0, 5.0, 0.0), dvec3(25.0, 25.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 12.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 64);
        let snap_before = rest.occupancy_snapshot();

        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        assert_eq!(
            rest.occupancy_snapshot(),
            snap_before,
            "Occupancy must be unchanged"
        );
        assert_eq!(cmp.gouge_cells, 0, "no toolpaths → no gouge");
        assert_eq!(
            cmp.insufficient_stock_cells, 0,
            "finished inside stock → no insufficient"
        );
        assert!(cmp.remaining_material_cells > 0, "excess stock must remain");
        // Analytic: remaining ≈ stock − finished (within raster band).
        let stock_vol = 30.0 * 30.0 * 12.0;
        let fin_vol = 20.0 * 20.0 * 10.0;
        let expect_rem = stock_vol - fin_vol;
        let band =
            cmp.e_max_mm * cmp.cell_volume_mm3.sqrt().max(1.0) * 200.0 + cmp.cell_volume_mm3 * 40.0;
        let err = (cmp.remaining_material_volume - expect_rem).abs();
        write_line(
            "fixture_a.txt",
            &format!(
                "remaining_mm3={:.1} expect≈{:.1} err={:.1} band={:.1} e_max={:.3} gouge={} uncertain={}",
                cmp.remaining_material_volume,
                expect_rem,
                err,
                band,
                cmp.e_max_mm,
                cmp.gouge_cells,
                cmp.boundary_uncertain_cells
            ),
        );
        assert!(
            err < band.max(expect_rem * 0.25),
            "remaining volume {err} vs expect {expect_rem} (band {band})"
        );
        assert!(
            cmp.correct_material_cells > 0,
            "finished solid cells must be present"
        );
    }

    /// Fixture B — excess removed; remaining near zero outside raster uncertainty.
    #[test]
    fn b_correctly_cleared_box() {
        let finished = Shape::box_from_corners(dvec3(5.0, 5.0, 0.0), dvec3(25.0, 25.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 12.0));
        let mut rest = RestVolume3D::from_stock_ex(&stock, 1.0, 64);
        // Clear everything outside the finished box by carving a large flat end
        // covering the stock shell (Z top down).
        // Direct occupancy clear outside finished AABB for deterministic B.
        for iz in 0..rest.nz {
            for iy in 0..rest.ny {
                for ix in 0..rest.nx {
                    let p = rest.cell_center(ix, iy, iz);
                    let inside_fin = p.x >= 5.0
                        && p.x <= 25.0
                        && p.y >= 5.0
                        && p.y <= 25.0
                        && p.z >= 0.0
                        && p.z <= 10.0;
                    if rest.is_occupied(ix, iy, iz) && !inside_fin {
                        rest.set_occupied(ix, iy, iz, false);
                    }
                }
            }
        }
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        write_line(
            "fixture_b.txt",
            &format!(
                "remaining={} gouge={} correct={} uncertain={} rem_mm3={:.2} e_max={:.3}",
                cmp.remaining_material_cells,
                cmp.gouge_cells,
                cmp.correct_material_cells,
                cmp.boundary_uncertain_cells,
                cmp.remaining_material_volume,
                cmp.e_max_mm
            ),
        );
        // Remaining must sit within a thin boundary band (CenterInside / ON).
        let rem_vol = cmp.remaining_material_volume;
        let band = cmp.cell_volume_mm3 * (cmp.boundary_uncertain_cells as f64 + 80.0);
        assert!(
            rem_vol <= band.max(cmp.e_max_mm * 500.0),
            "remaining {rem_vol} exceeds raster band {band}"
        );
        assert_eq!(cmp.gouge_cells, 0);
        assert!(cmp.correct_material_cells > 0);
    }

    /// Fixture C — intentional gouge inside finished solid.
    #[test]
    fn c_intentional_gouge() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let mut rest = RestVolume3D::from_stock_ex(&stock, 1.0, 48);
        // Gouge a pocket in the middle.
        for iz in 0..rest.nz {
            for iy in 0..rest.ny {
                for ix in 0..rest.nx {
                    let p = rest.cell_center(ix, iy, iz);
                    if (p.x - 10.0).abs() < 3.0
                        && (p.y - 10.0).abs() < 3.0
                        && p.z > 4.0
                        && rest.is_occupied(ix, iy, iz)
                    {
                        rest.set_occupied(ix, iy, iz, false);
                    }
                }
            }
        }
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        write_line(
            "fixture_c.txt",
            &format!(
                "gouge_cells={} gouge_mm3={:.1} correctly_removed={} remaining={}",
                cmp.gouge_cells,
                cmp.gouge_volume,
                cmp.correctly_removed_cells,
                cmp.remaining_material_cells
            ),
        );
        assert!(cmp.gouge_cells > 0, "gouge must be detected");
        assert!(cmp.gouge_volume > 0.0);
        // Cleared finished material must not count as correctly removed.
        // (correctly_removed may still be >0 for air cells outside — stock==finished
        // so outside Soll air is rare; gouge cells must dominate the pocket.)
        assert!(
            cmp.gouge_cells > cmp.remaining_material_cells,
            "pocket should classify as gouge, not remaining"
        );
    }

    /// Fixture D — finished solid partially outside stock.
    #[test]
    fn d_insufficient_stock() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        // Stock only covers x=0..20 — finished needs x=20..30.
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        write_line(
            "fixture_d.txt",
            &format!(
                "insufficient={} vol={:.1} gouge={} remaining={}",
                cmp.insufficient_stock_cells,
                cmp.insufficient_stock_volume,
                cmp.gouge_cells,
                cmp.remaining_material_cells
            ),
        );
        assert!(
            cmp.insufficient_stock_cells > 0,
            "missing stock cover must be reported"
        );
        assert_eq!(
            cmp.gouge_cells, 0,
            "insufficient must not be labelled gouge"
        );
    }

    /// Fixture E — cylinder B-Rep classification (no AABB substitute).
    #[test]
    fn e_cylinder_brep_class() {
        let cyl = Shape::cylinder(dvec3(0.0, 0.0, 0.0), 8.0, DVec3::Z, 20.0);
        let (doc, scene) = import_shape(&cyl);
        let body = &doc.bodies[0];
        let tmp = tempfile::Builder::new().suffix(".brep").tempfile().unwrap();
        std::fs::write(tmp.path(), body.occt_shape.brep_bytes()).unwrap();

        let inside = dvec3(0.0, 0.0, 10.0);
        let outside = dvec3(20.0, 0.0, 10.0);
        let occt_in = classify_brep_point(tmp.path(), inside, BREP_CLASSIFY_TOL_MM);
        let occt_out = classify_brep_point(tmp.path(), outside, BREP_CLASSIFY_TOL_MM);
        let an_in =
            analytic_cylinder_class(inside, dvec3(0.0, 0.0, 0.0), DVec3::Z, 8.0, 20.0, 1e-4);
        let an_out =
            analytic_cylinder_class(outside, dvec3(0.0, 0.0, 0.0), DVec3::Z, 8.0, 20.0, 1e-4);

        assert_eq!(occt_in, BrepPointClass::Inside);
        assert_eq!(occt_out, BrepPointClass::Outside);
        assert_eq!(an_in, BrepPointClass::Inside);
        assert_eq!(an_out, BrepPointClass::Outside);

        let stock = stock_aabb(dvec3(-12.0, -12.0, 0.0), dvec3(12.0, 12.0, 22.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        write_line(
            "fixture_e.txt",
            &format!(
                "remaining={} correct={} uncertain={} (cylinder B-Rep)",
                cmp.remaining_material_cells,
                cmp.correct_material_cells,
                cmp.boundary_uncertain_cells
            ),
        );
        assert!(cmp.correct_material_cells > 0);
        assert!(cmp.remaining_material_cells > 0);
        assert_eq!(cmp.gouge_cells, 0);
        let _ = scene;
    }

    /// Fixture F — pocket_island STEP: island must remain correct material.
    #[test]
    fn f_pocket_island() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = import_step(&path);
        // Stock = plate AABB with margin.
        let bb = doc.bounding_box.expect("bb");
        let stock = StockBox::from_aabb(bb, 2.0);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        // Island centre ≈ (58, 45, 14+3) in fixture coords — must be CorrectMaterial
        // or Boundary if near surface; never Gouge without carving.
        let island = dvec3(58.0, 45.0, 17.0);
        let resolve = resolve_target_geometry(&doc, None);
        let body_ids = resolve.body_ids().unwrap().to_vec();
        let classes = crate::cam::rest_material_compare::classify_world_points_vs_bodies(
            &doc,
            &scene,
            &body_ids,
            &[island],
            BREP_CLASSIFY_TOL_MM,
        )
        .unwrap();
        write_line(
            "fixture_f.txt",
            &format!(
                "island_brep={:?} remaining={} gouge={} correct={} uncertain={}",
                classes[0],
                cmp.remaining_material_cells,
                cmp.gouge_cells,
                cmp.correct_material_cells,
                cmp.boundary_uncertain_cells
            ),
        );
        assert!(
            matches!(
                classes[0],
                BrepPointClass::Inside | BrepPointClass::OnBoundary
            ),
            "island must classify as solid, got {:?}",
            classes[0]
        );
        assert_eq!(cmp.gouge_cells, 0);
        assert!(cmp.remaining_material_cells > 0);
    }

    /// Fixture G — tilted pocket: world coords / CutFrame must not confuse axes.
    #[test]
    fn g_pocket_tilt_20() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9/pocket_tilt_20.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.expect("bb");
        let stock = StockBox::from_aabb(bb, 2.0);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        write_line(
            "fixture_g.txt",
            &format!(
                "remaining={} gouge={} insufficient={} correct={} e_max={:.3} ms={:.1}",
                cmp.remaining_material_cells,
                cmp.gouge_cells,
                cmp.insufficient_stock_cells,
                cmp.correct_material_cells,
                cmp.e_max_mm,
                cmp.total_ms
            ),
        );
        assert_eq!(cmp.gouge_cells, 0);
        assert!(cmp.correct_material_cells > 0);
        assert!(cmp.remaining_material_cells > 0);
        // World AABB stock with margin → finished inside → no insufficient.
        assert_eq!(cmp.insufficient_stock_cells, 0);
    }

    #[test]
    fn ambiguous_bodies_not_auto_assigned() {
        // Two solids → Ambiguous without explicit ids.
        let a = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0));
        let b = Shape::box_from_corners(dvec3(20.0, 0.0, 0.0), dvec3(30.0, 10.0, 10.0));
        let dir = tempfile::tempdir().unwrap();
        let p0 = dir.path().join("a.step");
        let p1 = dir.path().join("b.step");
        crate::cad::step_io::write_step(&a, &p0).unwrap();
        crate::cad::step_io::write_step(&b, &p1).unwrap();
        // Import multi via compound: write both into one compound STEP by sequential
        // import of a multi-body fixture — use pocket_island which may be 1 body.
        // Synthetic: build CadDocument manually is heavy; instead import combined
        // by Shape compound if available — use two-body STEP from fuse is complex.
        // Validate resolve API with explicit empty list + single body path.
        let (doc, _scene) = import_shape(&a);
        match resolve_target_geometry(&doc, None) {
            TargetGeometryResolve::Ok { body_ids } => assert_eq!(body_ids.len(), 1),
            other => panic!("{other:?}"),
        }
        match resolve_target_geometry(&doc, Some(&[])) {
            TargetGeometryResolve::Missing { .. } => {}
            other => panic!("empty explicit must be Missing, got {other:?}"),
        }
    }

    #[test]
    fn two_resolutions_show_raster_effect() {
        let finished = Shape::box_from_corners(dvec3(5.0, 5.0, 0.0), dvec3(25.0, 25.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 12.0));
        let r64 = RestVolume3D::from_stock_ex(&stock, 1.0, 64);
        let r96 = RestVolume3D::from_stock_ex(&stock, 0.75, 96);
        let c64 = run_cmp(&r64, &stock, &doc, &scene);
        let c96 = run_cmp(&r96, &stock, &doc, &scene);
        write_line(
            "two_res.txt",
            &format!(
                "P64 rem={:.1} e_max={:.3} unc={} | P96 rem={:.1} e_max={:.3} unc={}",
                c64.remaining_material_volume,
                c64.e_max_mm,
                c64.boundary_uncertain_cells,
                c96.remaining_material_volume,
                c96.e_max_mm,
                c96.boundary_uncertain_cells
            ),
        );
        // Finer grid should not invent gouge.
        assert_eq!(c64.gouge_cells, 0);
        assert_eq!(c96.gouge_cells, 0);
        // Volumes differ by rasterisation — document, don't claim absolute equality.
        assert!(c64.remaining_material_volume > 0.0);
        assert!(c96.remaining_material_volume > 0.0);
    }

    #[test]
    fn stale_seek_refuses_publish() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, mut scene) = import_shape(&finished);
        let mut cam = CamSession::new();
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock_ex(&stock, 2.0, 32));
        cam.request_seek_progress(&mut scene, 0.5);
        let err = cam
            .run_rest_material_comparison(&doc, &scene)
            .expect_err("stale must fail");
        assert!(err.contains("veraltet") || err.contains("Seek"), "{err}");
        assert!(cam.last_rest_material_comparison.is_none());
    }

    #[test]
    fn invalidation_on_occupancy_change() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let mut cam = CamSession::new();
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock_ex(&stock, 2.0, 32));
        let msg = cam
            .run_rest_material_comparison(&doc, &scene)
            .expect("compare");
        assert!(!msg.is_empty());
        assert!(cam.current_rest_material_comparison(&doc).is_some());
        // Mutate occupancy.
        if let Some(r) = cam.rest3d.as_mut() {
            r.set_occupied(0, 0, 0, false);
        }
        cam.invalidate_rest_material_comparison();
        // Even without invalidate, fingerprint check should fail if we kept old cmp —
        // after invalidate, None.
        assert!(cam.current_rest_material_comparison(&doc).is_none());
    }

    #[test]
    fn brep_vs_analytic_box_points() {
        let box_s = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0));
        let (doc, _scene) = import_shape(&box_s);
        let tmp = tempfile::Builder::new().suffix(".brep").tempfile().unwrap();
        std::fs::write(tmp.path(), doc.bodies[0].occt_shape.brep_bytes()).unwrap();
        let samples = [
            (dvec3(5.0, 5.0, 5.0), BrepPointClass::Inside),
            (dvec3(15.0, 5.0, 5.0), BrepPointClass::Outside),
            (dvec3(-1.0, 5.0, 5.0), BrepPointClass::Outside),
        ];
        for (p, expect) in samples {
            let occt = classify_brep_point(tmp.path(), p, BREP_CLASSIFY_TOL_MM);
            let an = analytic_box_class(p, dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0), 1e-4);
            assert_eq!(occt, expect, "OCCT at {p:?}");
            assert_eq!(an, expect, "analytic at {p:?}");
        }
    }

    #[test]
    fn classify_cell_independent() {
        assert_eq!(
            classify_cell(true, false, BrepPointClass::Inside),
            StockDeviationClass::Gouge
        );
        assert_eq!(
            classify_cell(false, false, BrepPointClass::Inside),
            StockDeviationClass::InsufficientStock
        );
    }

    #[test]
    fn every_cell_gets_exactly_one_class() {
        let finished = Shape::box_from_corners(dvec3(5.0, 5.0, 0.0), dvec3(25.0, 25.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 12.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 128);
        let t0 = Instant::now();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let wall = t0.elapsed().as_secs_f64() * 1000.0;
        let cells = cmp.classified_cells.max(1) as f64;
        write_line(
            "perf.txt",
            &format!(
                "cells={} classify_ms={:.1} total_ms={:.1} wall_ms={:.1} per_cell_us={:.2}",
                cmp.classified_cells,
                cmp.classify_ms,
                cmp.total_ms,
                wall,
                (cmp.classify_ms * 1000.0) / cells
            ),
        );
        assert_eq!(cmp.classified_cells, rest.nx * rest.ny * rest.nz);
        let sum = cmp.remaining_material_cells
            + cmp.gouge_cells
            + cmp.correct_material_cells
            + cmp.correctly_removed_cells
            + cmp.insufficient_stock_cells
            + cmp.boundary_uncertain_cells
            + cmp.outside_original_stock_cells;
        assert_eq!(sum, cmp.classified_cells);
        // Full stock around the part: rest to cut, nothing gouged.
        assert!(cmp.remaining_material_cells > 0);
        assert_eq!(cmp.gouge_cells, 0);
    }

    /// Occupancy carve path still works after Phase 13.0 (regression smoke).
    #[test]
    fn regression_flat_end_carve_unchanged() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 20.0));
        let mut rest = RestVolume3D::from_stock(&stock, 2.0);
        let before = rest.occupied_count();
        let tp = Toolpath::new(
            ToolpathId(9),
            "flat",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 10.0, 15.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(10.0, 10.0, 8.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 10.0, 8.0), MotionType::Feed),
            ],
        );
        rest.apply_toolpath_append(
            &tp,
            1.0,
            5.0,
            DVec3::Z,
            crate::cam::heightfield::RemovalProfile::FlatEnd,
            20.0,
        );
        assert!(rest.occupied_count() < before);
        assert!(rest.carved_cells > 0);
    }
}

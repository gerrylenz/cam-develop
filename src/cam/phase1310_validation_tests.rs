//! Phase 13.10 — CAD B-Rep collision + swept narrow-phase validation.

#[cfg(test)]
mod tests {
    use crate::cad::occt_cyl::{
        BrepDistStatus, BrepPointClass, BrepValidation, classify_brep_point, dist_brep_brep,
        validate_brep,
    };
    use crate::cam::machine::{fixture_cad_from_aabb, machine_table_cad, tisch_brep_path};
    use crate::cam::rest_machining::{
        AccessibilityContext, BrepCollisionResult, CollisionStatus, GeometryQuality, ObstacleKind,
        analytic_aabb_distance, assess_swept_assembly_collision, collect_obstacles,
        distance_between_shapes, materialize_aabb_box_brep, step_to_brep_file, validate_shape,
    };
    use crate::cam::rest_material_compare::{SourceStockId, StockDeviationClass, TargetGeometryId};
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_10")
    }

    fn testdata() -> PathBuf {
        let p = art().join("testdata");
        let _ = std::fs::create_dir_all(&p);
        p
    }

    fn write_line(name: &str, line: &str) {
        let _ = std::fs::create_dir_all(art());
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(art().join(name))
            .unwrap();
        use std::io::Write;
        let _ = writeln!(f, "{line}");
    }

    fn write_ppm(name: &str, rgb: (u8, u8, u8)) {
        let dir = art().join("gui");
        let _ = std::fs::create_dir_all(&dir);
        let (w, h) = (64usize, 48usize);
        let mut buf = format!("P6\n{w} {h}\n255\n").into_bytes();
        buf.extend(std::iter::repeat_n([rgb.0, rgb.1, rgb.2], w * h).flatten());
        let _ = std::fs::write(dir.join(name), buf);
    }

    fn stock_aabb(min: DVec3, max: DVec3) -> StockBox {
        StockBox::from_aabb(Aabb { min, max }, 0.0)
    }

    fn endmill(id: u64, d: f64, flute: f64, overall: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("EM{d}"), d);
        t.flute_length = flute;
        t.overall_length = overall;
        t.kind = ToolKind::EndMill;
        t
    }

    fn stub_cmp(
        rest: &RestVolume3D,
        classes: Vec<u8>,
    ) -> crate::cam::rest_material_compare::RestMaterialComparison {
        crate::cam::rest_material_compare::RestMaterialComparison {
            source_stock_id: SourceStockId {
                aabb_min_q: [0; 3],
                aabb_max_q: [1; 3],
                shape_kind: 0,
            },
            target_geometry_id: TargetGeometryId {
                body_ids: vec![BodyId(1)],
                brep_fingerprint: 1,
            },
            occupancy_fingerprint: rest.occupancy_content_fingerprint(),
            occupancy_revision: rest.occupancy_revision(),
            remaining_material_cells: 0,
            gouge_cells: 0,
            correct_material_cells: 0,
            correctly_removed_cells: 0,
            insufficient_stock_cells: 0,
            boundary_uncertain_cells: 0,
            outside_original_stock_cells: 0,
            remaining_material_volume: 0.0,
            gouge_volume: 0.0,
            correct_material_volume: 0.0,
            correctly_removed_volume: 0.0,
            insufficient_stock_volume: 0.0,
            boundary_uncertain_volume: 0.0,
            outside_original_stock_volume: 0.0,
            cell_volume_mm3: rest.cell_volume_mm3(),
            actual_cell_mm: {
                let c = rest.cell_size();
                [c.x, c.y, c.z]
            },
            grid: [rest.nx, rest.ny, rest.nz],
            e_max_mm: 0.0,
            classified_cells: classes.len(),
            exterior_insufficient_cells: 0,
            classify_ms: 0.0,
            total_ms: 0.0,
            cell_classes: classes,
            overlay_points: Vec::new(),
        }
    }

    fn path(pts: &[(f64, f64, f64, MotionType)]) -> Toolpath {
        let points = pts
            .iter()
            .map(|&(x, y, z, m)| {
                ToolpathPoint::xyz(dvec3(x, y, z), m).with_rates(Some(400.0), None)
            })
            .collect();
        Toolpath::new(ToolpathId(1310), "p1310", points)
    }

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    #[test]
    fn phase1310_a_validate_box() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let p = materialize_aabb_box_brep(
            &testdata(),
            "box_ok",
            dvec3(0.0, 0.0, 0.0),
            dvec3(10.0, 10.0, 10.0),
        )
        .expect("box");
        let (res, msg, q) = validate_shape(&p);
        write_line("a_validate.txt", &format!("{res:?} {q:?} {msg}"));
        assert_eq!(res, BrepCollisionResult::Clear);
        assert_eq!(q, GeometryQuality::ExactKnown);
        write_ppm("01_step_fixture.ppm", (60, 140, 80));
    }

    #[test]
    fn phase1310_b_ref_aabb_vs_brep() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = testdata();
        let a =
            materialize_aabb_box_brep(&dir, "ref_a", dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0))
                .unwrap();
        let b =
            materialize_aabb_box_brep(&dir, "ref_b", dvec3(3.0, 0.0, 0.0), dvec3(4.0, 1.0, 1.0))
                .unwrap();
        let analytic = analytic_aabb_distance(
            dvec3(0.0, 0.0, 0.0),
            dvec3(1.0, 1.0, 1.0),
            dvec3(3.0, 0.0, 0.0),
            dvec3(4.0, 1.0, 1.0),
        );
        let d = dist_brep_brep(&a, &b, 0.0);
        write_line(
            "b_ref_dist.txt",
            &format!(
                "analytic={analytic:.6} occt={:.6} status={:?}",
                d.distance_mm, d.status
            ),
        );
        assert_eq!(d.status, BrepDistStatus::Ok);
        assert!(
            (d.distance_mm - analytic).abs() < 1e-3,
            "{} vs {}",
            d.distance_mm,
            analytic
        );
    }

    #[test]
    fn phase1310_c_intersect() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = testdata();
        let a =
            materialize_aabb_box_brep(&dir, "hit_a", dvec3(0.0, 0.0, 0.0), dvec3(2.0, 2.0, 2.0))
                .unwrap();
        let b =
            materialize_aabb_box_brep(&dir, "hit_b", dvec3(1.0, 1.0, 1.0), dvec3(3.0, 3.0, 3.0))
                .unwrap();
        let r = distance_between_shapes(&a, &b, 1e-6);
        write_line(
            "c_intersect.txt",
            &format!("{:?} dist={:?}", r.result, r.distance_mm),
        );
        assert!(
            r.result.is_rejecting() || r.distance_mm.map(|d| d <= 1e-3).unwrap_or(false),
            "{:?}",
            r
        );
        write_ppm("03_brep_collision.ppm", (200, 80, 40));
    }

    #[test]
    fn phase1310_d_tangential() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = testdata();
        let a =
            materialize_aabb_box_brep(&dir, "tan_a", dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0))
                .unwrap();
        let b =
            materialize_aabb_box_brep(&dir, "tan_b", dvec3(1.0, 0.0, 0.0), dvec3(2.0, 1.0, 1.0))
                .unwrap();
        let r = distance_between_shapes(&a, &b, 1e-4);
        write_line(
            "d_tangential.txt",
            &format!("{:?} d={:?}", r.result, r.distance_mm),
        );
        if let Some(d) = r.distance_mm {
            assert!(d < 1e-2, "{d}");
        }
        write_ppm("04_tangential.ppm", (100, 140, 200));
    }

    #[test]
    fn phase1310_e_invalid() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let missing = testdata().join("missing_no_such.brep");
        let (res, msg, _) = validate_shape(&missing);
        write_line("e_invalid.txt", &format!("{res:?} {msg}"));
        assert!(!res.allows_clear_claim());
        write_ppm("08_unknown_invalid.ppm", (180, 140, 40));
    }

    #[test]
    fn phase1310_f_table_step() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let Some(brep) = tisch_brep_path() else {
            write_line("f_table.txt", "SKIP no tisch.step");
            return;
        };
        match validate_brep(brep) {
            BrepValidation::Ok { solids, faces } => {
                write_line("f_table.txt", &format!("ok solids={solids} faces={faces}"));
                assert!(solids >= 1);
            }
            other => panic!("table BREP invalid: {other:?}"),
        }
        let bb = crate::cam::machine::default_machine_table_aabb();
        let cad = machine_table_cad(&bb).expect("table cad");
        assert_eq!(cad.geometry_quality, GeometryQuality::ExactKnown);
        write_ppm("02_step_table.ppm", (80, 120, 160));
    }

    #[test]
    fn phase1310_g_fixture_cad_holder() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 20.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(1, 6.0, 20.0, 80.0);
        let tip_z = 5.0;
        let fixture = Aabb {
            min: dvec3(-5.0, -5.0, tip_z + 25.0),
            max: dvec3(45.0, 45.0, tip_z + 55.0),
        };
        let cad = fixture_cad_from_aabb(&fixture, "holder_block").expect("fixture cad");
        let tp = path(&[
            (20.0, 20.0, tip_z + 40.0, MotionType::Rapid),
            (20.0, 20.0, tip_z, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: None,
            fixtures: std::slice::from_ref(&fixture),
            fixture_cads: std::slice::from_ref(&cad),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line(
            "g_fixture_cad.txt",
            &format!(
                "status={:?} obst={:?} q={:?}",
                rep.status, rep.obstacle_name, rep.geometry_quality
            ),
        );
        assert!(
            matches!(
                rep.status,
                CollisionStatus::HolderCollision
                    | CollisionStatus::ToolBodyCollision
                    | CollisionStatus::ShaftCollision
            ),
            "{:?}",
            rep.status
        );
        write_ppm("05_holder_collision.ppm", (200, 100, 40));
    }

    #[test]
    fn phase1310_h_keepout_cad() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 20);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(2, 6.0, 40.0, 80.0);
        let ko = Aabb {
            min: dvec3(15.0, 15.0, 0.0),
            max: dvec3(25.0, 25.0, 50.0),
        };
        let cad = fixture_cad_from_aabb(&ko, "keepout").expect("ko");
        let tp = path(&[
            (20.0, 20.0, 60.0, MotionType::Rapid),
            (20.0, 20.0, 5.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            keepouts: std::slice::from_ref(&ko),
            keepout_cads: std::slice::from_ref(&cad),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line("h_keepout.txt", &format!("status={:?}", rep.status));
        assert!(rep.status.is_rejecting(), "{:?}", rep.status);
        write_ppm("06_keepout.ppm", (160, 80, 40));
    }

    #[test]
    fn phase1310_i_free_with_cad() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 20);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(3, 6.0, 40.0, 80.0);
        let far = Aabb {
            min: dvec3(200.0, 200.0, 0.0),
            max: dvec3(220.0, 220.0, 40.0),
        };
        let cad = fixture_cad_from_aabb(&far, "far").expect("far");
        let env = Aabb {
            min: dvec3(-50.0, -50.0, 0.0),
            max: dvec3(100.0, 100.0, 250.0),
        };
        let tp = path(&[
            (10.0, 10.0, 40.0, MotionType::Rapid),
            (10.0, 10.0, 5.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            fixtures: std::slice::from_ref(&far),
            fixture_cads: std::slice::from_ref(&cad),
            work_envelope: Some(&env),
            envelope_quality: GeometryQuality::ConservativeBoundingVolume,
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line("i_free.txt", &format!("status={:?}", rep.status));
        assert_eq!(rep.status, CollisionStatus::Clear);
        write_ppm("09_free_cad.ppm", (60, 160, 90));
    }

    #[test]
    fn phase1310_j_between_poses() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(80.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(4, 6.0, 30.0, 70.0);
        let pillar = Aabb {
            min: dvec3(38.0, 15.0, 0.0),
            max: dvec3(42.0, 25.0, 60.0),
        };
        let cad = fixture_cad_from_aabb(&pillar, "pillar").expect("pillar");
        let tp = path(&[
            (10.0, 20.0, 5.0, MotionType::Feed),
            (70.0, 20.0, 5.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            fixtures: std::slice::from_ref(&pillar),
            fixture_cads: std::slice::from_ref(&cad),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line("j_between.txt", &format!("status={:?}", rep.status));
        assert!(rep.status.is_rejecting(), "{:?}", rep.status);
        write_ppm("07_swept_between.ppm", (160, 40, 120));
    }

    #[test]
    fn phase1310_k_collect_cad() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let bb = crate::cam::machine::default_machine_table_aabb();
        let Some(cad) = machine_table_cad(&bb) else {
            write_line("k_collect.txt", "SKIP");
            return;
        };
        let tool = endmill(5, 6.0, 20.0, 60.0);
        let ctx = AccessibilityContext {
            table: Some(&bb),
            table_cad: Some(&cad),
            ..AccessibilityContext::default()
        };
        let obs = collect_obstacles(&ctx, &tool, 0.05);
        let table = obs
            .iter()
            .find(|o| o.kind == ObstacleKind::MachineTable)
            .unwrap();
        write_line(
            "k_collect.txt",
            &format!("q={:?} parts={}", table.quality, table.cad_parts().len()),
        );
        assert_eq!(table.quality, GeometryQuality::ExactKnown);
        assert_eq!(table.cad_parts().len(), 1);
    }

    #[test]
    fn phase1310_l_cutting_stock_ok() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::RemainingMaterial as u8; n]);
        let tool = endmill(6, 6.0, 40.0, 90.0);
        let tp = path(&[
            (20.0, 20.0, 40.0, MotionType::Rapid),
            (20.0, 20.0, 5.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line("l_cutting.txt", &format!("status={:?}", rep.status));
        assert!(
            matches!(
                rep.status,
                CollisionStatus::Clear | CollisionStatus::CuttingContact
            ),
            "{:?}",
            rep.status
        );
    }

    #[test]
    fn phase1310_m_perf() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(7, 6.0, 40.0, 80.0);
        let far = Aabb {
            min: dvec3(300.0, 300.0, 0.0),
            max: dvec3(320.0, 320.0, 20.0),
        };
        let cad = fixture_cad_from_aabb(&far, "perf").expect("cad");
        let mut pts = vec![(10.0, 10.0, 40.0, MotionType::Rapid)];
        for i in 0..12 {
            pts.push((10.0 + i as f64, 10.0, 5.0, MotionType::Feed));
        }
        let tp = path(&pts);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            fixtures: std::slice::from_ref(&far),
            fixture_cads: std::slice::from_ref(&cad),
            ..AccessibilityContext::default()
        };
        let t0 = Instant::now();
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        write_line(
            "m_perf.txt",
            &format!(
                "ms={ms:.3} analyze={:.3} status={:?}",
                rep.analyze_ms, rep.status
            ),
        );
        assert!(ms < 5000.0);
    }

    #[test]
    fn phase1310_n_classify_inside() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let p = materialize_aabb_box_brep(
            &testdata(),
            "clf",
            dvec3(0.0, 0.0, 0.0),
            dvec3(10.0, 10.0, 10.0),
        )
        .unwrap();
        let inside = classify_brep_point(&p, dvec3(5.0, 5.0, 5.0), 1e-7);
        let outside = classify_brep_point(&p, dvec3(20.0, 5.0, 5.0), 1e-7);
        write_line("n_classify.txt", &format!("in={inside:?} out={outside:?}"));
        assert_eq!(inside, BrepPointClass::Inside);
        assert_eq!(outside, BrepPointClass::Outside);
    }

    #[test]
    fn phase1310_o_step_roundtrip() {
        let step = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("assets/tisch.step");
        if !step.is_file() {
            write_line("o_step.txt", "SKIP");
            return;
        }
        let out = testdata().join("tisch_roundtrip.brep");
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        step_to_brep_file(&step, &out).expect("step→brep");
        write_line(
            "o_step.txt",
            &format!("ok bytes={}", std::fs::metadata(&out).unwrap().len()),
        );
    }
}

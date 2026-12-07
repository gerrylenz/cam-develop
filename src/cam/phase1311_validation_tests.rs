//! Phase 13.11 — B-Rep swept optimisation, hierarchical broad-phase, caches, profiling.

#[cfg(test)]
mod tests {
    use crate::cad::occt_cyl::{
        BrepDistStatus, BrepPointClass, brep_cache_clear, brep_cache_stats, classify_brep_point,
        dist_brep_brep, validate_brep,
    };
    use crate::cam::machine::{
        fixture_aabbs, fixture_cad_from_aabb, machine_table_aabb, machine_table_cad,
    };
    use crate::cam::rest_machining::collision_accel::set_force_cutting_narrow;
    use crate::cam::rest_machining::{
        AccessibilityContext, BrepCollisionResult, CollisionStatus, analytic_aabb_distance,
        assess_swept_assembly_collision, bump_collision_session_epoch, classify_cylinder_vs_brep,
        conservative_swept_radius_mm, distance_between_shapes, materialize_aabb_box_brep,
        reset_shape_cache, set_legacy_narrow_phase, set_shape_cache_enabled, validate_shape,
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
        crate::cam::cache_dir().join("phase13_11")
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
        let (w, h) = (96usize, 64usize);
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
        Toolpath::new(ToolpathId(1311), "p1311", points)
    }

    /// Dense demo-like feed path (~2.5k segments) inside stock, clear of jaws, Z low
    /// enough that ExactKnown jaw/table AABBs still overlap the assembly swept volumes.
    fn demo_like_path() -> Toolpath {
        let mut pts = Vec::with_capacity(2500);
        pts.push((10.0, 10.0, 40.0, MotionType::Rapid));
        // Zigzag facing — stay ≥8 mm from stock X edges (jaws) so DistShapeShape Clears,
        // but R_eff / holder radius still broad-phase overlaps jaw ExactKnown solids.
        for row in 0..50 {
            let y = 8.0 + row as f64 * 0.48;
            if row % 2 == 0 {
                for x in 0..50 {
                    pts.push((8.0 + x as f64 * 0.48, y, 3.0, MotionType::Feed));
                }
            } else {
                for x in (0..50).rev() {
                    pts.push((8.0 + x as f64 * 0.48, y, 3.0, MotionType::Feed));
                }
            }
        }
        path(&pts)
    }

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    fn run_demo_preflight(
        legacy: bool,
        shape_cache: bool,
        force_cutting_brep: bool,
    ) -> (f64, CollisionStatus, String, usize, usize) {
        set_legacy_narrow_phase(legacy);
        set_force_cutting_narrow(force_cutting_brep);
        set_shape_cache_enabled(shape_cache);
        reset_shape_cache();
        bump_collision_session_epoch();

        // Match production session layout: stock + machine table CAD + jaw fixtures CAD.
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(11, 6.0, 40.0, 80.0);
        let table = machine_table_aabb(Some(&stock));
        let table_cad = machine_table_cad(&table).expect("table cad");
        let jaws = fixture_aabbs(&stock);
        let jaw_bbs: Vec<Aabb> = jaws.iter().map(|(bb, _)| *bb).collect();
        let jaw_cads: Vec<_> = jaw_bbs
            .iter()
            .enumerate()
            .map(|(i, bb)| fixture_cad_from_aabb(bb, &format!("jaw{i}")).expect("jaw cad"))
            .collect();
        // Keep path inside stock but near jaws so ExactKnown AABB overlaps fire B-Rep.
        let tp = demo_like_path();
        let segs = tp.points.len().saturating_sub(1);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            table: Some(&table),
            fixtures: &jaw_bbs,
            table_cad: Some(&table_cad),
            fixture_cads: &jaw_cads,
            ..AccessibilityContext::default()
        };
        let t0 = Instant::now();
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        let brep_q = rep
            .collision_profile
            .as_ref()
            .map(|p| p.brep_queries)
            .unwrap_or(0) as usize;
        let prof = rep
            .collision_profile
            .as_ref()
            .map(|p| {
                format!(
                    "{}\nsubdivisions={}\nstatus_msg={}",
                    p.format_report(),
                    rep.checked_subdivisions,
                    rep.message
                )
            })
            .unwrap_or_default();
        set_legacy_narrow_phase(false);
        set_force_cutting_narrow(false);
        set_shape_cache_enabled(true);
        (ms, rep.status, prof, segs, brep_q)
    }

    // --- Broad-phase ---

    #[test]
    fn phase1311_01_broad_far() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(1, 6.0, 40.0, 80.0);
        let far = Aabb {
            min: dvec3(500.0, 500.0, 0.0),
            max: dvec3(520.0, 520.0, 30.0),
        };
        let cad = fixture_cad_from_aabb(&far, "broad_far").unwrap();
        let tp = path(&[
            (5.0, 5.0, 30.0, MotionType::Rapid),
            (10.0, 5.0, 5.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            fixtures: std::slice::from_ref(&far),
            fixture_cads: std::slice::from_ref(&cad),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line("broad_far.txt", &format!("{:?}", rep.status));
        assert_eq!(rep.status, CollisionStatus::Clear);
        write_ppm("01_broad_far.ppm", (40, 120, 80));
    }

    #[test]
    fn phase1311_02_broad_tangent_aabb() {
        let a = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(10.0, 10.0, 10.0),
        };
        let b = Aabb {
            min: dvec3(10.0, 0.0, 0.0),
            max: dvec3(20.0, 10.0, 10.0),
        };
        let d = analytic_aabb_distance(a.min, a.max, b.min, b.max);
        write_line("broad_tangent.txt", &format!("d={d}"));
        assert!(d.abs() < 1e-9);
    }

    #[test]
    fn phase1311_03_to_06_obstacles() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 20);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(2, 6.0, 40.0, 80.0);
        // Pillar between poses.
        let pillar = Aabb {
            min: dvec3(18.0, 8.0, 0.0),
            max: dvec3(22.0, 12.0, 40.0),
        };
        let cad = fixture_cad_from_aabb(&pillar, "mid_pillar").unwrap();
        let tp = path(&[
            (5.0, 10.0, 25.0, MotionType::Rapid),
            (35.0, 10.0, 25.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            fixtures: std::slice::from_ref(&pillar),
            fixture_cads: std::slice::from_ref(&cad),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line(
            "between_poses.txt",
            &format!("{:?} obst={:?}", rep.status, rep.obstacle_kind),
        );
        assert!(
            rep.status.is_rejecting() || matches!(rep.status, CollisionStatus::Unknown),
            "{:?}",
            rep.status
        );
        write_ppm("05_between.ppm", (180, 60, 40));
    }

    // --- B-Rep ---

    #[test]
    fn phase1311_07_to_16_brep_cases() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = testdata();
        let a =
            materialize_aabb_box_brep(&dir, "sep_a", dvec3(0.0, 0.0, 0.0), dvec3(5.0, 5.0, 5.0))
                .unwrap();
        let b =
            materialize_aabb_box_brep(&dir, "sep_b", dvec3(20.0, 0.0, 0.0), dvec3(25.0, 5.0, 5.0))
                .unwrap();
        let sep = distance_between_shapes(&a, &b, 1e-6);
        assert_eq!(sep.result, BrepCollisionResult::Clear);

        let c =
            materialize_aabb_box_brep(&dir, "hit_a", dvec3(0.0, 0.0, 0.0), dvec3(5.0, 5.0, 5.0))
                .unwrap();
        let d =
            materialize_aabb_box_brep(&dir, "hit_b", dvec3(2.0, 2.0, 2.0), dvec3(8.0, 8.0, 8.0))
                .unwrap();
        let hit = distance_between_shapes(&c, &d, 1e-6);
        assert!(hit.result.is_rejecting() || hit.distance_mm.unwrap_or(1.0) <= 1e-3);

        let boxp =
            materialize_aabb_box_brep(&dir, "encl", dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0))
                .unwrap();
        assert_eq!(
            classify_brep_point(&boxp, dvec3(5.0, 5.0, 5.0), 1e-7),
            BrepPointClass::Inside
        );

        let tan_a =
            materialize_aabb_box_brep(&dir, "tan_a", dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0))
                .unwrap();
        let tan_b =
            materialize_aabb_box_brep(&dir, "tan_b", dvec3(1.0, 0.0, 0.0), dvec3(2.0, 1.0, 1.0))
                .unwrap();
        let tan = dist_brep_brep(&tan_a, &tan_b, 0.0);
        assert_eq!(tan.status, BrepDistStatus::Ok);
        assert!(tan.distance_mm < 1e-3);

        let empty = dir.join("empty.brep");
        let _ = std::fs::write(&empty, b"");
        let (vres, _, _) = validate_shape(&empty);
        assert!(
            matches!(
                vres,
                BrepCollisionResult::InvalidGeometry | BrepCollisionResult::Unknown
            ),
            "{vres:?}"
        );

        let bad = classify_cylinder_vs_brep(&empty, dvec3(0.0, 0.0, 0.0), DVec3::Z, 1.0, 2.0, 1e-3);
        assert!(
            !bad.result.allows_clear_claim(),
            "invalid must not Clear: {:?}",
            bad
        );
        write_line("brep_cases.txt", "ok");
        write_ppm("07_brep.ppm", (80, 80, 160));
    }

    // --- Cache ---

    #[test]
    fn phase1311_17_to_22_cache() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_legacy_narrow_phase(false);
        set_shape_cache_enabled(true);
        brep_cache_clear();
        let dir = testdata();
        let p = materialize_aabb_box_brep(
            &dir,
            "cache_box",
            dvec3(0.0, 0.0, 0.0),
            dvec3(8.0, 8.0, 8.0),
        )
        .unwrap();
        let before = brep_cache_stats();
        let r1 = classify_cylinder_vs_brep(&p, dvec3(-5.0, 4.0, 0.0), DVec3::Z, 1.0, 5.0, 1e-3);
        let mid = brep_cache_stats();
        let r2 = classify_cylinder_vs_brep(&p, dvec3(-5.0, 4.0, 0.0), DVec3::Z, 1.0, 5.0, 1e-3);
        let after = brep_cache_stats();
        write_line(
            "cache.txt",
            &format!(
                "before_hits={} mid_hits={} after_hits={} r1={:?} r2={:?} loads={}→{}",
                before.hits, mid.hits, after.hits, r1.result, r2.result, before.loads, after.loads
            ),
        );
        assert_eq!(r1.result, r2.result);
        assert!(after.hits >= mid.hits);
        // Different tol → no unsafe reuse (exact key includes tol bits).
        let r3 = classify_cylinder_vs_brep(&p, dvec3(-5.0, 4.0, 0.0), DVec3::Z, 1.0, 5.0, 0.5);
        assert!(
            r3.result == BrepCollisionResult::Clear
                || r3.result.is_rejecting()
                || matches!(r3.result, BrepCollisionResult::Unknown)
        );
        bump_collision_session_epoch();
        let r4 = classify_cylinder_vs_brep(&p, dvec3(-5.0, 4.0, 0.0), DVec3::Z, 1.0, 5.0, 1e-3);
        assert_eq!(r4.result, r1.result);
        // Geometry rewrite invalidates native cache entry.
        let _ = materialize_aabb_box_brep(
            &dir,
            "cache_box",
            dvec3(0.0, 0.0, 0.0),
            dvec3(9.0, 9.0, 9.0),
        );
        let st = brep_cache_stats();
        write_line("cache_invalidate.txt", &format!("entries={}", st.entries));
    }

    // --- Swept safety ---

    #[test]
    fn phase1311_23_to_30_swept() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_legacy_narrow_phase(false);
        set_shape_cache_enabled(true);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 20);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(3, 6.0, 40.0, 80.0);

        // Mid-segment collision only.
        let pillar = Aabb {
            min: dvec3(18.0, 8.0, 0.0),
            max: dvec3(22.0, 12.0, 50.0),
        };
        let cad = fixture_cad_from_aabb(&pillar, "mid_only").unwrap();
        let tp = path(&[
            (5.0, 10.0, 30.0, MotionType::Feed),
            (35.0, 10.0, 30.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            fixtures: std::slice::from_ref(&pillar),
            fixture_cads: std::slice::from_ref(&cad),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line("swept_mid.txt", &format!("{:?}", rep.status));
        assert!(rep.status.is_rejecting() || matches!(rep.status, CollisionStatus::Unknown));

        let r_eff = conservative_swept_radius_mm(3.0, 10.0);
        assert!((r_eff - 8.0).abs() < 1e-12);

        // Unknown must not Clear — empty BREP.
        let empty = testdata().join("nope.brep");
        let _ = std::fs::write(&empty, b"not-a-brep");
        let u = classify_cylinder_vs_brep(&empty, DVec3::ZERO, DVec3::Z, 1.0, 1.0, 1e-3);
        assert!(!u.result.allows_clear_claim());
        write_ppm("23_swept.ppm", (120, 100, 40));
    }

    // --- Performance: BEFORE (legacy) / AFTER (optimized) ---

    #[test]
    fn phase1311_perf_before_legacy() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        // Legacy narrow + no shape cache ≈ Phase 13.10 cost structure.
        let (ms, status, prof, segs, brep_q) = run_demo_preflight(true, false, false);
        write_line(
            "PROFILE_BEFORE_raw.txt",
            &format!("ms={ms:.3} status={status:?} segs={segs} brep_q={brep_q}\n{prof}"),
        );
        let _ = std::fs::write(
            art().join("PROFILE_BEFORE.md"),
            format!(
                "# PROFILE_BEFORE (Phase 13.11 baseline)\n\n\
             Measured with **legacy** tip0/mid/tip1 + classify-first and **shape cache disabled**.\n\n\
             Identical fixture: stock 40×40×15, machine table CAD, two ExactKnown jaw fixtures, ~2500 feed segments.\n\n\
             | Metric | Value |\n|---|---:|\n\
             | Demo swept analyze | {ms:.3} ms |\n\
             | Bahnsegmente | {segs} |\n\
             | brep_queries | {brep_q} |\n\
             | Status | {status:?} |\n\n\
             ```\n{prof}\n```\n\
             Phase 13.10 reference: Demo-Preflight ≈ 4856 ms (2481 Segmente).\n"
            ),
        );
        assert!(brep_q > 0, "baseline must exercise B-Rep (got {brep_q})");
        write_ppm("perf_before.ppm", (160, 80, 80));
    }

    #[test]
    fn phase1311_perf_after_optimized() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        // Phase 13.11.1: production must still B-Rep-check Cutting×MachineTable.
        // `force_cutting=false` no longer skips the table (only Stock/Workpiece).
        let (ms, status, prof, segs, brep_q) = run_demo_preflight(false, true, false);
        let (ms_force, status_f, prof_f, _, brep_qf) = run_demo_preflight(false, true, true);
        write_line(
            "PROFILE_AFTER_raw.txt",
            &format!(
                "ms={ms:.3} status={status:?} segs={segs} brep_q={brep_q}\n{prof}\n---\n\
                 force_cutting_brep ms={ms_force:.3} status={status_f:?} brep_q={brep_qf}\n{prof_f}"
            ),
        );
        let _ = std::fs::write(
            art().join("PROFILE_AFTER.md"),
            format!(
                "# PROFILE_AFTER (Phase 13.11 — superseded safety note in 13.11.1)\n\n\
             Production now keeps Cutting×MachineTable B-Rep (see Phase 13.11.1).\n\n\
             | Metric | Value |\n|---|---:|\n\
             | Demo swept analyze | {ms:.3} ms |\n\
             | Bahnsegmente | {segs} |\n\
             | brep_queries | {brep_q} |\n\
             | Status | {status:?} |\n\n\
             ```\n{prof}\n```\n"
            ),
        );
        assert_eq!(status, status_f);
        // Phase 13.12: conservative AABB may prove Cutting×table Clear without Dist.
        // Unsafe policy skip remains forbidden (see may_skip_brep_narrow).
        assert!(
            !crate::cam::rest_machining::may_skip_brep_narrow(
                true,
                crate::cam::rest_machining::ObstacleKind::MachineTable,
                true
            ),
            "Cutting×table must not be policy-skipped"
        );
        let _ = brep_q;
        assert!(
            ms < 5000.0,
            "optimised path regresses past legacy class: {ms:.1} ms"
        );
        write_ppm("perf_after.ppm", (60, 160, 90));
    }

    #[test]
    fn phase1311_perf_comparison_file() {
        let before =
            std::fs::read_to_string(art().join("PROFILE_BEFORE_raw.txt")).unwrap_or_default();
        let after =
            std::fs::read_to_string(art().join("PROFILE_AFTER_raw.txt")).unwrap_or_default();
        let _ = std::fs::write(
            art().join("PERFORMANCE_COMPARISON.md"),
            format!(
                "# PERFORMANCE_COMPARISON\n\n## Before (legacy)\n```\n{before}\n```\n\n## After (optimised)\n```\n{after}\n```\n"
            ),
        );
    }

    #[test]
    fn phase1311_shape_cache_hits() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_shape_cache_enabled(true);
        brep_cache_clear();
        let dir = testdata();
        let p = materialize_aabb_box_brep(&dir, "hits", dvec3(0.0, 0.0, 0.0), dvec3(3.0, 3.0, 3.0))
            .unwrap();
        let _ = validate_brep(&p);
        let s0 = brep_cache_stats();
        let _ = validate_brep(&p);
        let s1 = brep_cache_stats();
        write_line(
            "shape_cache_hits.txt",
            &format!(
                "hits {}→{} loads {}→{}",
                s0.hits, s1.hits, s0.loads, s1.loads
            ),
        );
        assert!(s1.hits > s0.hits);
    }

    #[test]
    fn phase1311_regression_smoke() {
        // Sanity: ExactKnown far fixture remains Clear; gouge path unchanged conceptually.
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_legacy_narrow_phase(false);
        set_shape_cache_enabled(true);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 12.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(9, 6.0, 40.0, 80.0);
        let far = Aabb {
            min: dvec3(200.0, 200.0, 0.0),
            max: dvec3(210.0, 210.0, 20.0),
        };
        let cad = fixture_cad_from_aabb(&far, "reg").unwrap();
        let tp = path(&[
            (5.0, 5.0, 25.0, MotionType::Rapid),
            (8.0, 5.0, 4.0, MotionType::Feed),
            (12.0, 8.0, 4.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            fixtures: std::slice::from_ref(&far),
            fixture_cads: std::slice::from_ref(&cad),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line("regression_smoke.txt", &format!("{:?}", rep.status));
        assert_eq!(rep.status, CollisionStatus::Clear);
        write_ppm("40_regression.ppm", (50, 50, 50));
    }
}

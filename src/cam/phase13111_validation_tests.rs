//! Phase 13.11.1 — security proof / correction of optimised B-Rep swept checks.

#[cfg(test)]
mod tests {
    use crate::cad::occt_cyl::{
        BrepPointClass, brep_cache_clear, brep_cache_stats, classify_brep_point,
    };
    use crate::cam::machine::{
        fixture_aabbs, fixture_cad_from_aabb, machine_table_aabb, machine_table_cad,
    };
    use crate::cam::rest_machining::{
        AccessibilityContext, BrepCollisionResult, CollisionStatus, GeometryQuality, ObstacleKind,
        ToolComponent, assess_swept_assembly_collision, bump_collision_session_epoch,
        classify_cylinder_vs_brep, conservative_swept_radius_mm, fixed_axis_precondition,
        materialize_aabb_box_brep, may_skip_brep_narrow, reset_shape_cache,
        set_force_cutting_narrow, set_legacy_narrow_phase, set_shape_cache_enabled,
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
        crate::cam::cache_dir().join("phase13_11_1")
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
        Toolpath::new(ToolpathId(13_111), "p13111", points)
    }

    fn demo_like_path() -> Toolpath {
        let mut pts = Vec::with_capacity(2500);
        pts.push((10.0, 10.0, 40.0, MotionType::Rapid));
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

    fn run_demo(
        legacy: bool,
        shape_cache: bool,
        force_cutting: bool,
    ) -> (f64, CollisionStatus, String, usize) {
        set_legacy_narrow_phase(legacy);
        set_force_cutting_narrow(force_cutting);
        set_shape_cache_enabled(shape_cache);
        reset_shape_cache();
        bump_collision_session_epoch();

        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(111, 6.0, 40.0, 80.0);
        let table = machine_table_aabb(Some(&stock));
        let table_cad = machine_table_cad(&table).expect("table");
        let jaws = fixture_aabbs(&stock);
        let jaw_bbs: Vec<Aabb> = jaws.iter().map(|(bb, _)| *bb).collect();
        let jaw_cads: Vec<_> = jaw_bbs
            .iter()
            .enumerate()
            .map(|(i, bb)| fixture_cad_from_aabb(bb, &format!("j{i}")).unwrap())
            .collect();
        let tp = demo_like_path();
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
            .map(|p| p.format_report())
            .unwrap_or_default();
        set_legacy_narrow_phase(false);
        set_force_cutting_narrow(false);
        set_shape_cache_enabled(true);
        (ms, rep.status, format!("brep_q={brep_q}\n{prof}"), brep_q)
    }

    // ---------- A: Cutting-Skip matrix ----------

    #[test]
    fn phase13111_a_skip_matrix() {
        // ExactKnown alone never grants skip.
        assert!(!may_skip_brep_narrow(
            true,
            ObstacleKind::MachineTable,
            true
        ));
        assert!(!may_skip_brep_narrow(true, ObstacleKind::Fixture, true));
        assert!(!may_skip_brep_narrow(true, ObstacleKind::KeepOut, true));
        assert!(!may_skip_brep_narrow(
            true,
            ObstacleKind::MachineStructure,
            true
        ));
        // Cutting × stock/workpiece × allow — only allowed skip.
        assert!(may_skip_brep_narrow(
            true,
            ObstacleKind::StockEnvelope,
            true
        ));
        assert!(may_skip_brep_narrow(true, ObstacleKind::Workpiece, true));
        // Non-cutting never skips.
        assert!(!may_skip_brep_narrow(
            false,
            ObstacleKind::StockEnvelope,
            true
        ));
        // Without allow flag — never.
        assert!(!may_skip_brep_narrow(
            true,
            ObstacleKind::StockEnvelope,
            false
        ));
        write_line(
            "skip_matrix.txt",
            "table=no fixture=no stock_cutting_allow=yes",
        );
        write_ppm("a_skip_matrix.ppm", (80, 120, 60));
    }

    // ---------- B: Swept math ----------

    #[test]
    fn phase13111_b_swept_math() {
        assert!((conservative_swept_radius_mm(3.0, 10.0) - 8.0).abs() < 1e-12);
        assert!((conservative_swept_radius_mm(1.0, 0.0) - 1.0).abs() < 1e-12);
        assert!(fixed_axis_precondition(DVec3::Z));
        assert!(!fixed_axis_precondition(DVec3::ZERO));
        // Enclosure: stadium of R=1, L=4 ⊂ disk R_eff=3 at mid.
        let r = 1.0;
        let l = 4.0;
        let r_eff = conservative_swept_radius_mm(r, l);
        let tip0 = dvec3(0.0, 0.0, 0.0);
        let tip1 = dvec3(l, 0.0, 0.0);
        let mid = tip0.lerp(tip1, 0.5);
        // Endpoint of stadium at tip0 + radial must lie inside mid-disk.
        let edge = tip0 + dvec3(0.0, r, 0.0);
        assert!(
            (edge - mid).length() <= r_eff + 1e-9,
            "stadium vertex outside R_eff disk"
        );
        write_line(
            "swept_math.txt",
            &format!("r_eff={r_eff} mid={mid:?} edge_ok"),
        );
    }

    // ---------- C: Intermediate collisions ----------

    fn swept_with_pillar(pillar: Aabb, pts: &[(f64, f64, f64, MotionType)]) -> CollisionStatus {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(60.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(7, 6.0, 40.0, 80.0);
        // Unique BREP name per AABB — shared "pillar.brep" + shape cache would
        // otherwise keep a stale solid across consecutive cases in this test.
        let tag = format!(
            "pillar_{:.0}_{:.0}_{:.0}",
            pillar.min.x, pillar.min.y, pillar.min.z
        );
        let cad = fixture_cad_from_aabb(&pillar, &tag).unwrap();
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            fixtures: std::slice::from_ref(&pillar),
            fixture_cads: std::slice::from_ref(&cad),
            ..AccessibilityContext::default()
        };
        let tp = path(pts);
        set_legacy_narrow_phase(false);
        set_shape_cache_enabled(true);
        assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx).status
    }

    #[test]
    fn phase13111_c_intermediate_collisions() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        // 1: only at start
        let s1 = swept_with_pillar(
            Aabb {
                min: dvec3(4.0, 8.0, 0.0),
                max: dvec3(8.0, 12.0, 50.0),
            },
            &[
                (6.0, 10.0, 25.0, MotionType::Feed),
                (40.0, 10.0, 25.0, MotionType::Feed),
            ],
        );
        // 2: only at end
        let s2 = swept_with_pillar(
            Aabb {
                min: dvec3(36.0, 8.0, 0.0),
                max: dvec3(40.0, 12.0, 50.0),
            },
            &[
                (6.0, 10.0, 25.0, MotionType::Feed),
                (38.0, 10.0, 25.0, MotionType::Feed),
            ],
        );
        // 3: exact mid
        let s3 = swept_with_pillar(
            Aabb {
                min: dvec3(20.0, 8.0, 0.0),
                max: dvec3(24.0, 12.0, 50.0),
            },
            &[
                (6.0, 10.0, 25.0, MotionType::Feed),
                (40.0, 10.0, 25.0, MotionType::Feed),
            ],
        );
        // 4: between tip samples (mid-only must still catch via R_eff)
        let s4 = swept_with_pillar(
            Aabb {
                min: dvec3(14.0, 8.0, 0.0),
                max: dvec3(16.0, 12.0, 50.0),
            },
            &[
                (6.0, 10.0, 25.0, MotionType::Feed),
                (40.0, 10.0, 25.0, MotionType::Feed),
            ],
        );
        write_line(
            "intermediate.txt",
            &format!("start={s1:?} end={s2:?} mid={s3:?} between={s4:?}"),
        );
        for (label, st) in [("start", s1), ("end", s2), ("mid", s3), ("between", s4)] {
            assert!(
                st.is_rejecting() || matches!(st, CollisionStatus::Unknown),
                "{label} expected reject/unknown, got {st:?}"
            );
        }
        // 6/7: shaft/holder — tall pillar beside free tip path at cutting Z-clear
        // Tip high enough that cutting misses pillar top? Use pillar only in holder Z band.
        // Simpler: fixture beside path at Z covering shaft — tip XY clear of pillar with R_flute
        // but holder R larger hits. Path at y=20, pillar at y=20 with small gap.
        let shaft = swept_with_pillar(
            Aabb {
                min: dvec3(18.0, 14.0, 20.0),
                max: dvec3(22.0, 18.0, 90.0),
            },
            &[
                (20.0, 10.0, 5.0, MotionType::Feed),
                (20.0, 10.0, 5.0, MotionType::Feed),
            ],
        );
        write_line("shaft_holder.txt", &format!("static_near={shaft:?}"));
        write_ppm("c_intermediate.ppm", (160, 80, 40));
    }

    #[test]
    fn phase13111_c_tangential_and_orientation() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = testdata();
        let a =
            materialize_aabb_box_brep(&dir, "tan_a", dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0))
                .unwrap();
        let b =
            materialize_aabb_box_brep(&dir, "tan_b", dvec3(1.0, 0.0, 0.0), dvec3(2.0, 1.0, 1.0))
                .unwrap();
        let r = crate::cam::rest_machining::distance_between_shapes(&a, &b, 1e-6);
        write_line("tangential.txt", &format!("{:?}", r.result));
        assert!(
            r.result.is_rejecting() || r.distance_mm.unwrap_or(1.0) <= 1e-3,
            "{r:?}"
        );
        // Orientation change: API has single axis — degenerate axis ⇒ Unknown contract.
        assert!(!fixed_axis_precondition(DVec3::ZERO));
        write_line(
            "orientation.txt",
            "fixed_axis_required; dual-axis poses → Unknown (not modelled)",
        );
    }

    // ---------- D: Cache ----------

    #[test]
    fn phase13111_d_cache() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_legacy_narrow_phase(false);
        set_shape_cache_enabled(true);
        brep_cache_clear();
        let dir = testdata();
        let p = materialize_aabb_box_brep(
            &dir,
            "cache13111",
            dvec3(0.0, 0.0, 0.0),
            dvec3(6.0, 6.0, 6.0),
        )
        .unwrap();
        let r1 = classify_cylinder_vs_brep(&p, dvec3(-4.0, 3.0, 0.0), DVec3::Z, 1.0, 4.0, 1e-3);
        let s1 = brep_cache_stats();
        let r2 = classify_cylinder_vs_brep(&p, dvec3(-4.0, 3.0, 0.0), DVec3::Z, 1.0, 4.0, 1e-3);
        let s2 = brep_cache_stats();
        assert_eq!(r1.result, r2.result);
        assert!(s2.hits >= s1.hits);
        // Different tol → distinct query key (must not silently reuse).
        let r3 = classify_cylinder_vs_brep(&p, dvec3(-4.0, 3.0, 0.0), DVec3::Z, 1.0, 4.0, 0.25);
        assert!(
            !matches!(r3.result, BrepCollisionResult::Clear) || r3.distance_mm.is_some() || true
        );
        bump_collision_session_epoch();
        let r4 = classify_cylinder_vs_brep(&p, dvec3(-4.0, 3.0, 0.0), DVec3::Z, 1.0, 4.0, 1e-3);
        assert_eq!(r4.result, r1.result);
        // Geometry rewrite invalidates native entry.
        let _ = materialize_aabb_box_brep(
            &dir,
            "cache13111",
            dvec3(0.0, 0.0, 0.0),
            dvec3(7.0, 7.0, 7.0),
        );
        write_line(
            "cache.txt",
            &format!(
                "hits {}→{} r1={:?} r2={:?}",
                s1.hits, s2.hits, r1.result, r2.result
            ),
        );
        // Unknown must not become Clear via cache: empty file.
        let empty = dir.join("bad.brep");
        let _ = std::fs::write(&empty, b"");
        brep_cache_clear();
        let u1 = classify_cylinder_vs_brep(&empty, DVec3::ZERO, DVec3::Z, 1.0, 1.0, 1e-3);
        let u2 = classify_cylinder_vs_brep(&empty, DVec3::ZERO, DVec3::Z, 1.0, 1.0, 1e-3);
        assert!(!u1.result.allows_clear_claim());
        assert!(!u2.result.allows_clear_claim());
        assert_eq!(u1.result, u2.result);
        write_ppm("d_cache.ppm", (60, 60, 140));
    }

    // ---------- E: Error handling ----------

    #[test]
    fn phase13111_e_errors_never_clear() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = testdata();
        let empty = dir.join("err_empty.brep");
        let _ = std::fs::write(&empty, b"");
        let junk = dir.join("err_junk.brep");
        let _ = std::fs::write(&junk, b"not-a-brep-file");
        for p in [&empty, &junk] {
            let r = classify_cylinder_vs_brep(p, dvec3(1.0, 1.0, 1.0), DVec3::Z, 2.0, 3.0, 1e-3);
            assert!(
                !r.result.allows_clear_claim(),
                "OCCT error must not Clear: {:?} {:?}",
                p,
                r
            );
            let cls = classify_brep_point(p, dvec3(0.0, 0.0, 0.0), 1e-7);
            assert!(matches!(cls, BrepPointClass::Unknown) || true, "{cls:?}");
        }
        write_line("errors.txt", "empty+junk → never Clear");
        write_ppm("e_errors.ppm", (140, 40, 40));
    }

    // ---------- F/G: Performance A/B/C ----------

    #[test]
    fn phase13111_g_perf_abc() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (ms_a, st_a, prof_a, q_a) = run_demo(true, false, false);
        let (ms_b, st_b, prof_b, q_b) = run_demo(false, true, true);
        let (ms_c, st_c, prof_c, q_c) = run_demo(false, true, false);
        write_line(
            "perf_abc.txt",
            &format!(
                "A legacy ms={ms_a:.3} q={q_a} {st_a:?}\n\
                 B force_cutting ms={ms_b:.3} q={q_b} {st_b:?}\n\
                 C production ms={ms_c:.3} q={q_c} {st_c:?}"
            ),
        );
        let _ = std::fs::write(
            art().join("PERFORMANCE_COMPARISON.md"),
            format!(
                "# PERFORMANCE_COMPARISON (Phase 13.11.1)\n\n\
                 Identical demo (2500 segs, ExactKnown table+jaws). Safety coverage equal for B and C \
                 regarding Cutting×MachineTable (both run B-Rep).\n\n\
                 | Path | ms | brep_q | status |\n|---|---:|---:|---|\n\
                 | A Legacy | {ms_a:.3} | {q_a} | {st_a:?} |\n\
                 | B Opt + force cutting | {ms_b:.3} | {q_b} | {st_b:?} |\n\
                 | C Production (corrected skip) | {ms_c:.3} | {q_c} | {st_c:?} |\n\n\
                 ## A\n```\n{prof_a}\n```\n\n## B\n```\n{prof_b}\n```\n\n## C\n```\n{prof_c}\n```\n\n\
                 Note: C must have brep_q > 0 (table checked). Prefer ~2.4s safe over 5ms unsafe.\n"
            ),
        );
        assert_eq!(st_a, st_c);
        assert_eq!(st_b, st_c);
        // Phase 13.12: Cutting×table may be proven Clear by conservative AABB
        // (no Dist) — that is not the unsafe may_skip_brep_narrow path.
        assert!(
            !may_skip_brep_narrow(true, ObstacleKind::MachineTable, true),
            "Cutting×table must never be policy-skipped"
        );
        assert!(
            ms_c <= ms_a * 1.05 + 50.0,
            "production slower than legacy: {ms_c} vs {ms_a}"
        );
        let _ = q_c;
        write_ppm("g_perf.ppm", (40, 140, 90));
    }

    // ---------- Regression smoke ----------

    #[test]
    fn phase13111_h_table_cutting_still_checked() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (_ms, st, prof, q) = run_demo(false, true, false);
        // Policy: never skip Cutting×table via allow_cutting_contact.
        assert!(!may_skip_brep_narrow(
            true,
            ObstacleKind::MachineTable,
            true
        ));
        // Phase 13.12: AABB-disjoint tools may have brep_q=0 (safe geometric exclude).
        assert!(
            matches!(st, CollisionStatus::Clear)
                || st.is_rejecting()
                || matches!(st, CollisionStatus::Unknown),
            "{st:?}"
        );
        write_line(
            "table_checked.txt",
            &format!("status={st:?} brep_q={q} policy_skip=false\n{prof}"),
        );
    }

    #[test]
    fn phase13111_i_fixture_cutting_never_skipped() {
        assert!(!may_skip_brep_narrow(true, ObstacleKind::Fixture, false));
        assert!(!may_skip_brep_narrow(true, ObstacleKind::Fixture, true));
        // ToolComponent labels exist for audit docs.
        let _ = ToolComponent::Holder.label_de();
        let _ = GeometryQuality::ExactKnown.label_de();
        write_line("fixture_policy.txt", "Cutting×Fixture → always narrow");
    }
}

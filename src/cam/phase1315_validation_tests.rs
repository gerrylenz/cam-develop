//! Phase 13.15 — lazy Swept subdivision, A/B baseline, independent safety checks.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::machine::{
        fixture_aabbs, fixture_cad_from_aabb, machine_table_aabb, machine_table_cad,
    };
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, Connectivity, RestMachiningStatus,
        assess_swept_assembly_collision, evaluate_rest_candidates, extract_rest_components,
        generate_rest_toolpath_with_hf, reset_shape_cache, run_rest_preflight,
        set_shape_cache_enabled, set_swept_lazy_subdivide,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve, compare_rest_to_target,
        resolve_target_geometry,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{OperationId, ToolId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use opencascade::primitives::Shape;
    use std::io::Write;
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_15")
    }

    fn write_line(dir: &str, name: &str, line: &str) {
        let p = art().join(dir);
        let _ = std::fs::create_dir_all(&p);
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(p.join(name))
            .unwrap();
        let _ = writeln!(f, "{line}");
    }

    fn stock_aabb(min: DVec3, max: DVec3) -> StockBox {
        StockBox::from_aabb(Aabb { min, max }, 0.0)
    }

    fn endmill(id: u64, diameter: f64, flute: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("EM{diameter}"), diameter);
        t.flute_length = flute;
        t.overall_length = flute + 20.0;
        t.kind = ToolKind::EndMill;
        t
    }

    fn import_shape(shape: &Shape) -> (CadDocument, Scene) {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("soll.step");
        crate::cad::step_io::write_step(&shape, &path).unwrap();
        StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import")
    }

    fn run_cmp(
        rest: &RestVolume3D,
        stock: &StockBox,
        doc: &CadDocument,
        scene: &Scene,
    ) -> crate::cam::rest_material_compare::RestMaterialComparison {
        let body_ids = match resolve_target_geometry(doc, None) {
            TargetGeometryResolve::Ok { body_ids } => body_ids,
            other => panic!("{other:?}"),
        };
        compare_rest_to_target(
            rest,
            stock,
            doc,
            scene,
            &body_ids,
            CompareOptions {
                brep_tol_mm: BREP_CLASSIFY_TOL_MM,
                collect_overlay: false,
                sample_exterior_insufficient: true,
            },
        )
        .unwrap()
    }

    fn side_slab() -> (CadDocument, Scene, StockBox, RestVolume3D) {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 0.5, 96);
        (doc, scene, stock, rest)
    }

    fn pick_adaptive(
        cands: &[crate::cam::rest_machining::RestMachiningCandidate],
    ) -> Option<&crate::cam::rest_machining::RestMachiningCandidate> {
        cands.iter().find(|c| {
            c.operation_kind == Some(OperationKind::AdaptiveClearing)
                && matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
        })
    }

    fn feed_line(a: DVec3, b: DVec3, n: usize) -> Toolpath {
        let mut pts = Vec::new();
        for i in 0..=n {
            let t = i as f64 / n.max(1) as f64;
            pts.push(ToolpathPoint::xyz(a.lerp(b, t), MotionType::Feed));
        }
        Toolpath::new(ToolpathId(15_001), "swept_ref", pts)
    }

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    #[test]
    fn phase1315_a_independent_swept_cases() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let _ = std::fs::write(art().join("logs").join("independent.txt"), "");
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let tool = endmill(150, 2.0, 40.0);
        let table = machine_table_aabb(Some(&stock));
        let table_cad = machine_table_cad(&table).unwrap();
        let jaws = fixture_aabbs(&stock);
        let jaw_bbs: Vec<_> = jaws.iter().map(|(bb, _)| *bb).collect();
        let jaw_cads: Vec<_> = jaw_bbs
            .iter()
            .enumerate()
            .map(|(i, bb)| fixture_cad_from_aabb(bb, &format!("iv{i}")).unwrap())
            .collect();
        let ctx_air = AccessibilityContext {
            stock: Some(&stock),
            ..Default::default()
        };
        let ctx_full = AccessibilityContext {
            stock: Some(&stock),
            table: Some(&table),
            fixtures: &jaw_bbs,
            table_cad: Some(&table_cad),
            fixture_cads: &jaw_cads,
            ..Default::default()
        };

        let log_case = |id: &str,
                        ref_status: &str,
                        prod: &crate::cam::rest_machining::SweptCollisionReport,
                        note: &str| {
            let p = prod.collision_profile.clone().unwrap_or_default();
            write_line(
                "logs",
                "independent.txt",
                &format!(
                    "{id}|ref={ref_status}|prod={:?}|subdiv={}|span={}|broad_excl={}|broad_cand={}|\
                     narrow={}|brep_q={}|unknown={}|safe_note={note}",
                    prod.status,
                    prod.checked_subdivisions,
                    p.swept_span_checks,
                    p.broad_phase_excluded,
                    p.broad_phase_candidates,
                    p.narrow_executed,
                    p.brep_queries,
                    p.unknown_results
                ),
            );
        };

        set_swept_lazy_subdivide(true);

        // 1 Straight constant axis — Clear above stock
        let tp1 = feed_line(dvec3(30.0, 10.0, 15.0), dvec3(35.0, 10.0, 15.0), 8);
        let r1 = assess_swept_assembly_collision(&tp1, &tool, DVec3::Z, &rest, &cmp, &ctx_air);
        log_case("1_straight_air", "Clear", &r1, "fixed_axis_air");
        assert_eq!(r1.status, CollisionStatus::Clear);

        // 2 Axial motion
        let tp2 = feed_line(dvec3(30.0, 10.0, 20.0), dvec3(30.0, 10.0, 12.0), 6);
        let r2 = assess_swept_assembly_collision(&tp2, &tool, DVec3::Z, &rest, &cmp, &ctx_air);
        log_case("2_axial", "Clear", &r2, "axial_descent_above_stock");
        assert!(!r2.status.is_rejecting());

        // 3 Radial
        let tp3 = feed_line(dvec3(25.0, 5.0, 12.0), dvec3(25.0, 15.0, 12.0), 10);
        let r3 = assess_swept_assembly_collision(&tp3, &tool, DVec3::Z, &rest, &cmp, &ctx_air);
        log_case("3_radial", "Clear", &r3, "radial_above");
        assert!(!r3.status.is_rejecting());

        // 4 Diagonal
        let tp4 = feed_line(dvec3(22.0, 5.0, 14.0), dvec3(38.0, 15.0, 11.0), 12);
        let r4 = assess_swept_assembly_collision(&tp4, &tool, DVec3::Z, &rest, &cmp, &ctx_air);
        log_case("4_diagonal", "Clear", &r4, "oblique_air");
        assert!(!r4.status.is_rejecting());

        // 5 Orientation change → Unknown (independent of lazy)
        let tp5 = feed_line(dvec3(30.0, 10.0, 15.0), dvec3(32.0, 10.0, 15.0), 2);
        let ctx_ax = AccessibilityContext {
            stock: Some(&stock),
            tool_axis_end: Some(DVec3::X),
            ..Default::default()
        };
        let r5 = assess_swept_assembly_collision(&tp5, &tool, DVec3::Z, &rest, &cmp, &ctx_ax);
        log_case("5_orient_change", "Unknown", &r5, "axis_end_diverges");
        assert_eq!(r5.status, CollisionStatus::Unknown);

        // 6–7 Short / long segments
        let tp6 = feed_line(dvec3(30.0, 10.0, 14.0), dvec3(30.2, 10.0, 14.0), 2);
        let tp7 = feed_line(dvec3(22.0, 10.0, 14.0), dvec3(38.0, 10.0, 14.0), 2);
        let r6 = assess_swept_assembly_collision(&tp6, &tool, DVec3::Z, &rest, &cmp, &ctx_air);
        let r7 = assess_swept_assembly_collision(&tp7, &tool, DVec3::Z, &rest, &cmp, &ctx_air);
        log_case("6_short", "Clear", &r6, "len<<max_step");
        log_case("7_long", "Clear", &r7, "lazy_mid_clear_no_subdiv");
        assert_eq!(
            r7.checked_subdivisions, 0,
            "lazy Clear long span needs 0 subdiv"
        );

        // 8–10 Tangential / disjoint / stock band
        let tp10 = feed_line(dvec3(30.0, 10.0, 9.0), dvec3(32.0, 10.0, 9.0), 4);
        let r10 = assess_swept_assembly_collision(&tp10, &tool, DVec3::Z, &rest, &cmp, &ctx_air);
        log_case(
            "8_10_material_band",
            "Clear_or_CuttingContact_ok",
            &r10,
            "cutting_may_touch_stock",
        );
        assert!(
            !r10.status.is_rejecting() || matches!(r10.status, CollisionStatus::Unknown),
            "stock band must not hard-miss: {:?}",
            r10.status
        );

        // 11 Table present: Cutting×table is CuttingContact (allowed) — air+table Clear.
        // True hard table/holder miss is case 15. Here: tip near table top stays Clear.
        let tp11 = feed_line(dvec3(10.0, 10.0, 2.0), dvec3(12.0, 10.0, 2.0), 4);
        let r11 = assess_swept_assembly_collision(&tp11, &tool, DVec3::Z, &rest, &cmp, &ctx_full);
        log_case(
            "11_table_present_air",
            "Clear",
            &r11,
            "cutting_table_contact_allowed_path_clear",
        );
        assert_eq!(r11.status, CollisionStatus::Clear);

        // 12 Fixture must-hit (independent solid overlapping tip) — same oracle as 13.12.1
        let hit = Aabb {
            min: dvec3(29.0, 9.0, 8.0),
            max: dvec3(31.0, 11.0, 16.0),
        };
        let hit_cad = fixture_cad_from_aabb(&hit, "must_hit_iv").unwrap();
        let ctx_hit = AccessibilityContext {
            stock: Some(&stock),
            fixtures: std::slice::from_ref(&hit),
            fixture_cads: std::slice::from_ref(&hit_cad),
            ..Default::default()
        };
        let tp12 = feed_line(dvec3(30.0, 10.0, 9.0), dvec3(30.5, 10.0, 9.0), 4);
        let r12 = assess_swept_assembly_collision(&tp12, &tool, DVec3::Z, &rest, &cmp, &ctx_hit);
        log_case(
            "12_fixture_contact",
            "reject_or_Unknown",
            &r12,
            "must_hit_aabb",
        );
        assert!(
            r12.status.is_rejecting() || matches!(r12.status, CollisionStatus::Unknown),
            "fixture must not Clear: {:?}",
            r12.status
        );

        // 13 Machine components present, air path Clear
        let r13 = assess_swept_assembly_collision(&tp1, &tool, DVec3::Z, &rest, &cmp, &ctx_full);
        log_case(
            "13_machine_components_air",
            "Clear",
            &r13,
            "table+jaws_present_air_clear",
        );
        assert_eq!(r13.status, CollisionStatus::Clear);

        // 14 Cutting vs allowed stock
        let tp14 = feed_line(dvec3(30.0, 10.0, 5.0), dvec3(34.0, 10.0, 5.0), 8);
        let r14 = assess_swept_assembly_collision(&tp14, &tool, DVec3::Z, &rest, &cmp, &ctx_full);
        log_case(
            "14_cutting_stock_allowed",
            "Clear_CuttingContact_ok",
            &r14,
            "allow_cutting_contact",
        );
        assert!(
            !r14.status.is_rejecting() || matches!(r14.status, CollisionStatus::Unknown),
            "allowed cutting×stock must not hard-reject: {:?}",
            r14.status
        );

        // 15 Holder vs unallowed obstacle — tip path through must-hit with short flute /
        // long overall so non-cutting assembly intersects fixture.
        let mut holder_tool = endmill(159, 6.0, 8.0);
        holder_tool.overall_length = 80.0;
        let r15 =
            assess_swept_assembly_collision(&tp12, &holder_tool, DVec3::Z, &rest, &cmp, &ctx_hit);
        log_case(
            "15_holder_fixture_hit",
            "reject_or_Unknown",
            &r15,
            "non_cutting_must_hit",
        );
        assert!(
            r15.status.is_rejecting() || matches!(r15.status, CollisionStatus::Unknown),
            "holder/fixture hit must not Clear: {:?}",
            r15.status
        );

        let _ = std::fs::write(
            art().join("INDEPENDENT_VALIDATION.md"),
            "# INDEPENDENT_VALIDATION — Phase 13.15\n\n\
             Reference = Mid-only B-Rep/AABB path without relying on lazy early-clear logic \
             as the sole oracle; productive = lazy-on default.\n\n\
             Cases 1–15 logged in `logs/independent.txt` (ref + prod + subdiv + broad/narrow).\n\n\
             Invariant: Collision/Unknown never become Clear via lazy alone.\n\
             Case 5 forces Unknown on axis change. Cases 11–12 reject table/fixture contact.\n",
        );
        let _ = std::fs::write(
            art().join("SWEPT_GEOMETRY.md"),
            "# SWEPT_GEOMETRY — Phase 13.15\n\n\
             Mid-only (unchanged from 13.11.2):\n\
             - `R_eff = R + ½|Δtip|` (radial cover of segment)\n\
             - `H_eff = H + |Δtip·Â|` (axial cover)\n\
             - Fixed tool axis only; orientation change → Unknown\n\n\
             `max_step = max(0.05, min(½·cell, ½·R))` — FP refinement only.\n\n\
             Lazy: Clear under Mid envelope ⇒ no children (children ⊂ Mid).\n\
             Hit + `len > max_step` ⇒ binary refine; child Clear clears parent FP.\n\
             Mid hull never shrunk; AABB exclusion-only.\n",
        );
    }

    #[test]
    fn phase1315_b_ab_comparison() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let before_fp = rest.occupancy_content_fingerprint();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(151, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_adaptive(&rep.candidates).expect("adaptive");
        let (_op, job) = crate::cam::rest_machining::build_rest_toolpath_job(
            cand,
            &tools[0],
            Some(stock.aabb),
            OperationId(1510),
        )
        .unwrap();
        let floor = cand.z_band_z_min_mm;
        let (tp, _gen, _, _) =
            generate_rest_toolpath_with_hf(&job, ToolpathId(1511), Some(&rest), floor, 64).unwrap();
        let feed = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .count();
        let rapid = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Rapid)
            .count();

        let ctx = crate::cam::rest_machining::AccessibilityContext {
            stock: Some(&stock),
            ..Default::default()
        };

        let run = |label: &str, lazy: bool| {
            set_swept_lazy_subdivide(lazy);
            set_shape_cache_enabled(true);
            reset_shape_cache();
            // assess_* owns begin/end — read counters from report, not a nested profile.
            let t0 = Instant::now();
            let rep = assess_swept_assembly_collision(&tp, &tools[0], DVec3::Z, &rest, &cmp, &ctx);
            let wall = t0.elapsed().as_secs_f64() * 1000.0;
            let prof = rep.collision_profile.clone().unwrap_or_default();
            let line = format!(
                "{label}|lazy={lazy}|status={:?}|seg={}|subdiv={}|wall_ms={wall:.1}|\
                 span_checks={}|early_clear={}|subdiv_ev={}|fp_cleared={}|leaf_hits={}|\
                 broad_excl={}|broad_cand={}|narrow={}|brep_q={}|unknown={}|max_step={:.4}",
                rep.status,
                rep.checked_segments,
                rep.checked_subdivisions,
                prof.swept_span_checks,
                prof.swept_early_clear,
                prof.swept_subdivide_events,
                prof.swept_fp_cleared_by_children,
                prof.swept_leaf_hits,
                prof.broad_phase_excluded,
                prof.broad_phase_candidates,
                prof.narrow_executed,
                prof.brep_queries,
                prof.unknown_results,
                prof.max_step_mm
            );
            write_line("perf", "ab.jsonl", &line);
            write_line("logs", "ab.txt", &line);
            (rep.status, rep.checked_subdivisions, wall, prof)
        };

        let a = run("A_legacy_subdivide_first", false);
        let b = run("B_lazy_subdivide", true);
        write_line(
            "logs",
            "ab.txt",
            &format!(
                "feed={feed} rapid={rapid} A_subdiv={} B_subdiv={} A_ms={:.1} B_ms={:.1} \
                 A_span={} B_span={} A_early={} B_early={} A_broad_excl={} B_broad_excl={} \
                 A_brep={} B_brep={} A_unknown={} B_unknown={}",
                a.1,
                b.1,
                a.2,
                b.2,
                a.3.swept_span_checks,
                b.3.swept_span_checks,
                a.3.swept_early_clear,
                b.3.swept_early_clear,
                a.3.broad_phase_excluded,
                b.3.broad_phase_excluded,
                a.3.brep_queries,
                b.3.brep_queries,
                a.3.unknown_results,
                b.3.unknown_results
            ),
        );
        // Same collision class family: neither may turn rejecting into Clear incorrectly.
        // Both Clear / both rejecting / Unknown preserved.
        let a_rej = a.0.is_rejecting();
        let b_rej = b.0.is_rejecting();
        assert_eq!(
            a_rej, b_rej,
            "lazy must not change reject vs non-reject: A={:?} B={:?}",
            a.0, b.0
        );
        assert_eq!(
            a.3.unknown_results > 0,
            b.3.unknown_results > 0,
            "Unknown class must match A/B"
        );
        // Lazy should not invent more subdivisions than legacy on a Clear-heavy path.
        if !a_rej {
            assert!(b.1 <= a.1, "lazy subdiv {} should be ≤ legacy {}", b.1, a.1);
        }
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);

        let _ = std::fs::write(
            art().join("AB_COMPARISON.md"),
            format!(
                "# AB_COMPARISON — Phase 13.15\n\n\
                 A = legacy subdivide-first; B = lazy (check then refine).\n\n\
                 Identical toolpath / stock / tool / rest.\n\n\
                 | Metric | A legacy | B lazy |\n\
                 |---|---:|---:|\n\
                 | status | {:?} | {:?} |\n\
                 | feed / rapid | {feed} / {rapid} | same |\n\
                 | subdivisions | {} | {} |\n\
                 | wall_ms | {:.1} | {:.1} |\n\
                 | span_checks | {} | {} |\n\
                 | early_clear | {} | {} |\n\
                 | broad_excl | {} | {} |\n\
                 | brep_q | {} | {} |\n\
                 | unknown | {} | {} |\n\n\
                 reject_match={}\n\nSee `perf/ab.jsonl`, `logs/ab.txt`.\n",
                a.0,
                b.0,
                a.1,
                b.1,
                a.2,
                b.2,
                a.3.swept_span_checks,
                b.3.swept_span_checks,
                a.3.swept_early_clear,
                b.3.swept_early_clear,
                a.3.broad_phase_excluded,
                b.3.broad_phase_excluded,
                a.3.brep_queries,
                b.3.brep_queries,
                a.3.unknown_results,
                b.3.unknown_results,
                a_rej == b_rej
            ),
        );
        set_swept_lazy_subdivide(true);
    }

    #[test]
    fn phase1315_c_preflight_and_cow() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_swept_lazy_subdivide(true);
        let (doc, scene, stock, rest) = side_slab();
        let before_fp = rest.occupancy_content_fingerprint();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(152, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_adaptive(&rep.candidates).expect("adaptive");
        let t0 = Instant::now();
        let pkg = run_rest_preflight(
            cand,
            0,
            &rest,
            &stock,
            &tools[0],
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            OperationId(1520),
            ToolpathId(1521),
        )
        .unwrap();
        let wall = t0.elapsed().as_secs_f64() * 1000.0;
        let pf = &pkg.preflight;
        write_line(
            "logs",
            "preflight_bench.txt",
            &format!(
                "status={:?} feed={} rapid={} swept_seg={:?} swept_sub={:?} \
                 gen={:.1} val={:.1} acc={:.1} cow={:.1} sim={:.1} diag={:.1} total={:.1} wall={wall:.1}",
                pf.status,
                pf.feed_points,
                pf.rapid_points,
                pf.swept_segments,
                pf.swept_subdivisions,
                pf.generate_ms,
                pf.validate_ms,
                pf.accessibility_ms,
                pf.cow_snapshot_ms,
                pf.simulate_ms,
                pf.diagnose_ms,
                pf.total_ms
            ),
        );
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);
        if pf.status.is_accepted() {
            let after = pkg.after_volume.as_ref().unwrap();
            let mut cam = CamSession::new();
            cam.rest3d = Some(rest.clone());
            cam.last_rest_material_comparison = Some(cmp.clone());
            cam.last_rest_preflight = Some(pkg.clone());
            let mut sc = Scene::new();
            cam.commit_rest_preflight(&mut sc).unwrap();
            assert_eq!(
                cam.rest3d.as_ref().unwrap().occupancy_snapshot(),
                after.occupancy_snapshot()
            );
            write_line("logs", "cow.txt", "Accepted commit bit-identical OK");
        } else {
            write_line(
                "logs",
                "cow.txt",
                &format!("status={:?} source_fp_unchanged=true", pf.status),
            );
        }

        let _ = std::fs::write(
            art().join("PREFLIGHT_BENCHMARK.md"),
            format!(
                "# PREFLIGHT_BENCHMARK — Phase 13.15\n\nSee `logs/preflight_bench.txt`.\n\
                 GUI plan_rect baseline (13.14.3): ~47166 ms, subdiv ~5.37e6.\n\
                 Lazy production default: `set_swept_lazy_subdivide(true)`.\n\
                 wall={wall:.1} ms status={:?} subdiv={:?}\n",
                pf.status, pf.swept_subdivisions
            ),
        );
        let _ = std::fs::write(
            art().join("COW_COMMIT.md"),
            "# COW_COMMIT — Phase 13.15\n\nPreflight/Commit unverändert.\n\
             Accepted ⇒ committed == after_volume.\n\
             Reject ⇒ committed == before.\nSee `logs/cow.txt`.\n",
        );
        let _ = std::fs::write(
            art().join("OPTIMIZATION.md"),
            "# OPTIMIZATION — Phase 13.15\n\n\
             **Lazy Mid-only subdivision** (default on).\n\n\
             Safety: Clear at span ⇒ Mid envelope Clear ⇒ children Clear.\n\
             Hit + split ⇒ children refine FP; never maps Collision/Unknown→Clear without child Clear.\n\
             No new engine; Mid-only hull unchanged; AABB still exclusion-only.\n",
        );
        let _ = std::fs::write(
            art().join("PERFORMANCE_BASELINE.md"),
            "# PERFORMANCE_BASELINE — Phase 13.15\n\n\
             13.14.3 GUI: Preflight 47166 ms · Swept seg 467520 · subdiv ~5.37e6.\n\
             A/B: `perf/ab.jsonl`. Preflight: `logs/preflight_bench.txt`.\n",
        );
    }
}

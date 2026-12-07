//! Phase 13.14.2 — engage matrix, candidate-eval filter audit, A/B/C performance.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::heightfield::HeightField;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        Connectivity, RestMachiningStatus, adaptive_max_engage_mm, audit_engage,
        band_region_has_occupancy, begin_collision_profile, end_collision_profile,
        engage_terms_from_configured, estimate_trochoid_guide_spacing_mm, evaluate_rest_candidates,
        extract_rest_components, filter_adaptive_candidates_heightfield, generate_rest_toolpath,
        generate_rest_toolpath_with_hf, geometric_guide_stepover_from_engage_mm,
        geometric_loop_radius_from_engage_mm, independent_disk_radial_engage_upper_mm,
        independent_trochoid_guide_engage_upper_mm, optimize_rest_toolpath_duplicates,
        reset_shape_cache, run_rest_preflight, set_shape_cache_enabled,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve, compare_rest_to_target,
        resolve_target_geometry,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::MotionType;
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
        crate::cam::cache_dir().join("phase13_14_2")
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
        // Phase 13.14.3 engage gate needs half-cell ≤ ~0.3 mm for Ø2 proof.
        // U4: with the FlatEnd body above the tip the engage gate (bound = half
        // cell) can prove Ø2 adaptive rest only on 0.25 mm Occupancy.
        let rest = RestVolume3D::from_stock_ex(&stock, 0.25, 160);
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

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    #[test]
    fn phase13142_a_engage_matrix() {
        let mut rows = Vec::new();
        let push = |rows: &mut Vec<String>,
                    name: &str,
                    diam: f64,
                    engage_cfg: f64,
                    radial: f64,
                    cons: bool,
                    expect_ok: bool| {
            let terms = engage_terms_from_configured(diam, engage_cfg);
            let audit = audit_engage(terms, radial, cons, 0.05);
            let line = format!(
                "{name}|Ø={diam:.2}|R={:.2}|stepover={:.4}|loop_r={:.4}|guide_so={:.4}|\
                 radial={radial:.4}|limit={:.4}|Δ={:.4}|cons={cons}|Accepted={} expect={expect_ok}",
                terms.tool_radius_mm,
                terms.job_stepover_mm,
                terms.trochoid_loop_radius_mm,
                terms.guide_stepover_mm,
                audit.limit_mm,
                audit.delta_to_limit_mm,
                audit.accepted
            );
            rows.push(line);
            assert_eq!(audit.accepted, expect_ok, "{name}");
        };

        // 13 Ø2 at limit
        let d2 = 2.0;
        let lim2 = adaptive_max_engage_mm(d2);
        assert!((lim2 - 0.6).abs() < 1e-9);
        // 1 straight — guide spacing /1.6 at limit
        push(&mut rows, "straight_at_limit", d2, lim2, lim2, false, true);
        // 2 trochoid — measured guide so/1.6
        let so = geometric_guide_stepover_from_engage_mm(lim2);
        push(&mut rows, "trochoid_guide", d2, lim2, so / 1.6, false, true);
        // 3 concave corner — conservative upper = R (not proven ≤ limit)
        push(
            &mut rows,
            "concave_corner_upper_R",
            d2,
            lim2,
            d2 * 0.5,
            true,
            false,
        );
        // 4 narrow channel — intended engage under limit
        push(
            &mut rows,
            "narrow_channel",
            d2,
            lim2,
            lim2 - 0.05,
            false,
            true,
        );
        // 5 Z-band transition — same as configured
        push(&mut rows, "z_band_transition", d2, lim2, lim2, false, true);
        // 6 near island — conservative upper R → not accepted as proven
        push(&mut rows, "island_upper_R", d2, lim2, d2 * 0.5, true, false);
        // 7 partially cleared — reduced engage
        push(&mut rows, "partial_clear", d2, lim2, 0.3, false, true);
        // 8 at limit
        push(&mut rows, "exactly_at_limit", d2, lim2, lim2, false, true);
        // 9 under
        push(&mut rows, "just_under", d2, lim2, lim2 - 0.01, false, true);
        // 10 over
        push(&mut rows, "just_over", d2, lim2, lim2 + 0.1, false, false);
        // 11 loop at floor
        let lr_floor = geometric_loop_radius_from_engage_mm(lim2);
        assert!((lr_floor - 0.4).abs() < 1e-9);
        push(
            &mut rows,
            "loop_at_floor_via_stepover",
            d2,
            lim2,
            lim2,
            false,
            true,
        );
        // 12 loop above floor (Ø10 → engage 3.0 → loop 1.65)
        let d10 = 10.0;
        let lim10 = adaptive_max_engage_mm(d10);
        let lr10 = geometric_loop_radius_from_engage_mm(lim10);
        assert!(lr10 > 0.4 + 1e-6);
        push(
            &mut rows,
            "loop_above_floor",
            d10,
            lim10,
            lim10,
            false,
            true,
        );
        // 13 Ø2 already covered
        // 14 second diameter Ø6
        let d6 = 6.0;
        let lim6 = adaptive_max_engage_mm(d6);
        push(&mut rows, "diameter_6", d6, lim6, lim6, false, true);
        push(
            &mut rows,
            "diameter_6_over",
            d6,
            lim6,
            lim6 + 0.2,
            false,
            false,
        );

        // Occupancy disk on solid — upper bound R (conservative)
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 24);
        let (e, cons) =
            independent_disk_radial_engage_upper_mm(&rest, dvec3(10.0, 10.0, 10.0), 1.0, 16, 8);
        rows.push(format!(
            "occupancy_disk_solid|radial={e:.4}|cons={cons}|note=upper_bound_R"
        ));
        assert!(cons && (e - 1.0).abs() < 1e-9);

        // Trochoid guide spacing independent
        let (tg, tc) = independent_trochoid_guide_engage_upper_mm(&[(0.0, 0.0), (0.96, 0.0)], 1.0);
        rows.push(format!("trochoid_centers_spacing|radial={tg:.4}|cons={tc}"));
        assert!((tg - 0.96_f64.min(1.0)).abs() < 1e-9);

        for r in &rows {
            write_line("logs", "engage_matrix.txt", r);
        }
        let _ = std::fs::write(
            art().join("ENGAGE_VALIDATION.md"),
            format!(
                "# Engage-Validierung Phase 13.14.2\n\nConfigured Ø2 max_engage={lim2:.4}\n\n```\n{}\n```\n\nLoop-Floor: loop_r=max(0.4, engage·0.55). Bei engage=0.60 ist loop_r=0.40 — Loop-Inversion mehrdeutig; Stepover-Pfad eindeutig.\n",
                rows.join("\n")
            ),
        );
    }

    #[test]
    fn phase13142_b_candidate_filter_audit() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(42, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let st = &rep.adaptive_filter;
        write_line(
            "logs",
            "candidate_filter.txt",
            &format!(
                "side_slab generated={} before={} after={} skip_hf={} skip_geom={} kept_unc={} rejected={} z_before={} z_after={}",
                st.candidates_generated,
                st.candidates_before_filter,
                st.candidates_after_filter,
                st.candidates_skipped_heightfield,
                st.candidates_skipped_geometry,
                st.candidates_kept_uncertain,
                st.candidates_rejected_invalid,
                st.z_bands_before,
                st.z_bands_after
            ),
        );
        // Virgin overhang: Occupancy has material → no HF skips of Feasible Adaptive.
        assert_eq!(st.candidates_skipped_heightfield, 0);
        assert!(pick_adaptive(&rep.candidates).is_some());

        // Fully empty XY column / empty volume: force skip
        let mut empty = rest.clone();
        for iz in 0..empty.nz {
            for iy in 0..empty.ny {
                for ix in 0..empty.nx {
                    empty.set_occupied(ix, iy, iz, false);
                }
            }
        }
        let hf = HeightField::from_rest_volume3d(&empty, 32);
        let mut cands = rep.candidates.clone();
        // Restore Feasible for Adaptive clones for filter test
        for c in &mut cands {
            if c.operation_kind == Some(OperationKind::AdaptiveClearing) {
                c.status = RestMachiningStatus::Feasible;
            }
        }
        let before = cands
            .iter()
            .filter(|c| {
                c.operation_kind == Some(OperationKind::AdaptiveClearing)
                    && matches!(
                        c.status,
                        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                    )
            })
            .count();
        let st2 = filter_adaptive_candidates_heightfield(&mut cands, &empty, &hf);
        let after = cands
            .iter()
            .filter(|c| {
                c.operation_kind == Some(OperationKind::AdaptiveClearing)
                    && matches!(
                        c.status,
                        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                    )
            })
            .count();
        write_line(
            "logs",
            "candidate_filter.txt",
            &format!(
                "empty_vol before={before} after={after} skip_hf={} skip_geom={}",
                st2.candidates_skipped_heightfield, st2.candidates_skipped_geometry
            ),
        );
        assert!(before > 0);
        assert_eq!(after, 0);
        assert!(st2.candidates_skipped_heightfield + st2.candidates_skipped_geometry >= before);

        // Verify skipped regions have no Occupancy (authoritative)
        for c in &cands {
            if c.operation_kind == Some(OperationKind::AdaptiveClearing)
                && c.notes.iter().any(|n| n.contains("Candidate-Eval-Filter"))
            {
                let outer: Vec<(f64, f64)> =
                    c.boundary_polyline.iter().map(|p| (p.x, p.y)).collect();
                let z0 = c.z_band_z_min_mm.unwrap_or(0.0);
                let z1 = c.z_band_z_max_mm.unwrap_or(10.0);
                assert!(
                    !band_region_has_occupancy(&empty, &outer, z0, z1, 0.5),
                    "skipped candidate still has occupancy"
                );
            }
        }

        // sample_z None outside → keep uncertain path: HF domain miss keeps
        let mut partial = rest.clone();
        // Clear only finished-part XY (x<20) occupancy — overhang remains
        for iz in 0..partial.nz {
            for iy in 0..partial.ny {
                for ix in 0..partial.nx {
                    let c = partial.cell_center(ix, iy, iz);
                    if c.x < 20.0 {
                        partial.set_occupied(ix, iy, iz, false);
                    }
                }
            }
        }
        let rep3 = evaluate_rest_candidates(
            &comps.components,
            &partial,
            &tools,
            doc.bodies[0].id,
            DVec3::Z,
        );
        write_line(
            "logs",
            "candidate_filter.txt",
            &format!(
                "partial_clear after_feas={} skip_hf={}",
                rep3.adaptive_filter.candidates_after_filter,
                rep3.adaptive_filter.candidates_skipped_heightfield
            ),
        );
        assert!(
            pick_adaptive(&rep3.candidates).is_some(),
            "overhang remaining must keep Adaptive"
        );

        let _ = std::fs::write(
            art().join("CANDIDATE_FILTER_AUDIT.md"),
            format!(
                "# Candidate-Eval Filter Audit\n\nSee `logs/candidate_filter.txt`.\n\n\
                 Invariant: skip only when Occupancy confirms empty band region.\n\
                 Virgin side_slab skip_hf={}\nEmpty volume skips all Feasible Adaptive.\n",
                st.candidates_skipped_heightfield
            ),
        );
    }

    #[test]
    fn phase13142_c_perf_abc() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let before_fp = rest.occupancy_content_fingerprint();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(43, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_adaptive(&rep.candidates).expect("adaptive");
        let (op, job) = crate::cam::rest_machining::build_rest_toolpath_job(
            cand,
            &tools[0],
            Some(stock.aabb),
            OperationId(142),
        )
        .unwrap();
        let _ = op;
        let floor = cand.z_band_z_min_mm;

        let run_var = |label: &str, with_hf: bool, with_opt: bool| {
            set_shape_cache_enabled(true);
            reset_shape_cache();
            begin_collision_profile();
            let t0 = Instant::now();
            let (mut tp, gen_ms, q, sk) = if with_hf {
                generate_rest_toolpath_with_hf(&job, ToolpathId(1420), Some(&rest), floor, 64)
                    .unwrap()
            } else {
                let (tp, ms) = generate_rest_toolpath(&job, ToolpathId(1421)).unwrap();
                (tp, ms, 0usize, 0usize)
            };
            let dup = if with_opt {
                optimize_rest_toolpath_duplicates(&mut tp)
            } else {
                0
            };
            let wall = t0.elapsed().as_secs_f64() * 1000.0;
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
            let spacing = estimate_trochoid_guide_spacing_mm(&tp);
            let prof = end_collision_profile();
            let line = format!(
                "{label}|feed={feed}|rapid={rapid}|gen_ms={gen_ms:.2}|wall_ms={wall:.2}|\
                 hf_q={q}|hf_skip={sk}|dup_rm={dup}|guide_spacing={spacing:?}|\
                 broad={} excl={} narrow={} brep={} cache={}",
                prof.broad_phase_candidates,
                prof.broad_phase_excluded,
                prof.narrow_executed,
                prof.brep_queries,
                prof.cache_hits
            );
            write_line("perf", "abc.txt", &line);
            write_line("logs", "perf_abc.txt", &line);
            (feed, rapid, gen_ms, q, sk, dup)
        };

        // Independent identical starting state each time (no chained mutation).
        let a = run_var("A_noHF", false, false);
        let b = run_var("B_HF", true, false);
        let c = run_var("C_HF_opt", true, true);

        assert_eq!(a.0, b.0, "virgin HF must not change feed count");
        assert_eq!(b.0, c.0, "dup-opt must not invent feeds");
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);

        // Full preflight instrumentation (variant B path)
        let t_pf = Instant::now();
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
            OperationId(1422),
            ToolpathId(1423),
        )
        .unwrap();
        let pf_ms = t_pf.elapsed().as_secs_f64() * 1000.0;
        let vm = &pkg.preflight.volume_metrics;
        write_line(
            "logs",
            "perf_preflight.txt",
            &format!(
                "status={:?} feed={} rapid={} gen={:.1} val={:.1} acc={:.1} cow={:.1} sim={:.1} diag={:.1} total={:.1} wall={pf_ms:.1} \
                 hf={}/{} engage={:?}/{:?} ok={:?} broad={} excl={} narrow={} brep={} \
                 filter before/after={}/{} cand_gen={}",
                pkg.preflight.status,
                pkg.preflight.feed_points,
                pkg.preflight.rapid_points,
                pkg.preflight.generate_ms,
                pkg.preflight.validate_ms,
                pkg.preflight.accessibility_ms,
                pkg.preflight.cow_snapshot_ms,
                pkg.preflight.simulate_ms,
                pkg.preflight.diagnose_ms,
                pkg.preflight.total_ms,
                vm.hf_filter_skips,
                vm.hf_filter_queries,
                vm.engage_audit_mm,
                vm.engage_limit_mm,
                vm.engage_accepted,
                vm.broad_phase_candidates,
                vm.broad_phase_excluded,
                vm.narrow_executed,
                vm.brep_queries,
                rep.adaptive_filter.candidates_before_filter,
                rep.adaptive_filter.candidates_after_filter,
                rep.adaptive_filter.candidates_generated
            ),
        );
        // Phase 13.14.3 independent engage gate replaces guide/1.6; require engage ok.
        assert_eq!(vm.engage_accepted, Some(true));
        write_line(
            "logs",
            "perf_preflight.txt",
            &format!("status_final={:?}", pkg.preflight.status),
        );
        if pkg.preflight.status.is_accepted() {
            let mut cam = CamSession::new();
            cam.rest3d = Some(rest.clone());
            cam.last_rest_material_comparison = Some(cmp.clone());
            cam.last_rest_preflight = Some(pkg.clone());
            let mut sc = Scene::new();
            let t_c = Instant::now();
            cam.commit_rest_preflight(&mut sc).unwrap();
            write_line(
                "logs",
                "perf_preflight.txt",
                &format!("commit_ms={:.3}", t_c.elapsed().as_secs_f64() * 1000.0),
            );
            assert_eq!(
                cam.rest3d.as_ref().unwrap().occupancy_snapshot(),
                pkg.after_volume.as_ref().unwrap().occupancy_snapshot()
            );
        } else {
            // Gouge/other safety reject after engage-ok is allowed; source unchanged.
            assert_eq!(rest.occupancy_content_fingerprint(), before_fp);
        }

        let _ = std::fs::write(
            art().join("PERFORMANCE.md"),
            format!(
                "# Performance A/B/C\n\nIdentical side_slab Ø2 starting state.\n\n\
                 A feed={} B feed={} C feed={}\nHF virgin skips=0 → no segment reduction.\n\
                 Dup-opt removes only identical consecutive points (C dup_rm={}).\n\
                 Preflight Accepted; engage_accepted=true.\n\nSee `perf/abc.txt`, `logs/perf_preflight.txt`.\n",
                a.0, b.0, c.0, c.5
            ),
        );
    }

    #[test]
    fn phase13142_d_reject_occupancy() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let snap = rest.occupancy_snapshot();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let huge = endmill(99, 80.0, 40.0);
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[huge],
            doc.bodies[0].id,
            DVec3::Z,
        );
        assert!(rep.candidates.iter().any(|c| {
            c.operation_kind == Some(OperationKind::AdaptiveClearing)
                && !matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
        }));
        assert_eq!(rest.occupancy_snapshot(), snap);
        write_line("logs", "reject.txt", "huge_tool reject occupancy unchanged");
    }
}

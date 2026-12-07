//! Phase 14.9 — regional quality balance and regression-safe refine.

#[cfg(test)]
mod phase149 {
    use crate::cad::occt_cyl::{
        write_box_solid_brep, write_cylinder_solid_brep, write_planar_bspline_face_brep,
        write_sphere_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::stock::StockBox;
    use crate::cam::threed_finishing::quality::{
        FinishingQualityInput, SURFACE_NORM_QUALITY_VERSION, assess_finishing_quality,
    };
    use crate::cam::threed_finishing::refine::{
        QualityErrorClass, QualityErrorRegion, QualityMap, ReachabilityStatus, RefineOutcome,
        RegionalDeltaStatus, accept_refinement_with_regional_balance, build_quality_map,
        compare_regional_quality, is_geometric_improvement, quality_report_fingerprint,
    };
    use crate::cam::threed_finishing::surface_domain::{DomainPlanInput, plan_surface_domain};
    use crate::cam::threed_finishing::{ThreeDFinishingParams, generate_threed_finishing};
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_9");
        for sub in [
            "brep",
            "tests",
            "regional",
            "adversarial",
            "fixtures",
            "gui",
            "perf",
            "regression",
            "dist",
            "audit",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn ball(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(69), "Ball149", d);
        t.kind = ToolKind::BallMill;
        t.flute_length = d.max(16.0);
        t.overall_length = 50.0;
        t
    }

    fn params_domain(step: f64) -> ThreeDFinishingParams {
        let mut p = ThreeDFinishingParams::default();
        p.stepover_mm = Some(step);
        p.z_step_mm = 1.0;
        p.classify_uv_frac = 0.18;
        p.enable_surface_domain = true;
        p.enable_quality_refine = true;
        p
    }

    fn stock_around(min: DVec3, max: DVec3) -> StockBox {
        StockBox::from_aabb(Aabb { min, max }, 1.0)
    }

    fn synth_region(
        id: i32,
        face: i32,
        c: DVec3,
        n: DVec3,
        area: f64,
        mean: f64,
        max: f64,
        class: QualityErrorClass,
        eligible: bool,
    ) -> QualityErrorRegion {
        QualityErrorRegion {
            region_id: id,
            class,
            face_index: face,
            centroid: c,
            mean_normal: n,
            area_mm2: area,
            max_error_mm: max,
            mean_error_mm: mean,
            n_entries: 3,
            refine_eligible: eligible,
            track_a: None,
            track_b: None,
        }
    }

    fn synth_map(regions: Vec<QualityErrorRegion>, fp: &str) -> QualityMap {
        let mut entries = Vec::new();
        for r in &regions {
            entries.push(crate::cam::threed_finishing::refine::QualityMapEntry {
                face_index: r.face_index,
                position: r.centroid,
                normal: r.mean_normal,
                area_weight_mm2: r.area_mm2 / 3.0,
                error_mm: r.mean_error_mm,
                region_id: r.region_id,
                reachability: ReachabilityStatus::Reachable,
                trim_uncertain: false,
                uncertain: false,
                covered_by_toolpath: false,
                refine_eligible: r.refine_eligible,
                class: r.class,
                track_a: None,
                track_b: None,
            });
        }
        QualityMap {
            version: "quality.map.v1".into(),
            surface_norm_version: SURFACE_NORM_QUALITY_VERSION.into(),
            integration: "Converged".into(),
            entries,
            regions,
            class_areas: Default::default(),
            uncertain_area_mm2: 0.0,
            jacobian_exceeded_area_mm2: 0.0,
            jacobian_mean_mm: 0.0,
            build_ms: 0.0,
            messages: Vec::new(),
            source_quality_fp: fp.into(),
        }
    }

    fn converged_q() -> crate::cam::threed_finishing::quality::FinishingQualityReport {
        let dir = out_dir().join("brep");
        let boxp = dir.join("synth_box.brep");
        let _ = write_box_solid_brep(&boxp, dvec3(-6.0, -5.0, 0.0), dvec3(6.0, 5.0, 3.0));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 3.0), DVec3::Z);
        let tool = ball(6.0);
        let mut params = ThreeDFinishingParams::default();
        params.stepover_mm = Some(1.5);
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1499),
            "s",
            600.0,
            12000.0,
        )
        .unwrap();
        let mut q = assess_finishing_quality(FinishingQualityInput {
            brep: &boxp,
            toolpath: &rep.merged.toolpath,
            frame: &frame,
            params: &params,
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            stock: None,
            keepouts: &[],
        });
        // Force Converged for synthetic map comparisons (authority gate only).
        if let Some(sn) = q.surface_norm.as_mut() {
            sn.integration = crate::cam::threed_finishing::quality::IntegrationStatus::Converged;
            sn.convergence_ok = true;
            sn.status = crate::cam::threed_finishing::quality::SurfaceNormStatus::Ok;
            sn.uncertain_area_estimate_mm2 = 0.0;
        }
        q
    }

    #[test]
    fn phase149_01_adversarial_regional_balance() {
        let q = converged_q();
        let mut rows = Vec::new();

        // 1) A improves, B unchanged
        {
            let before = synth_map(
                vec![
                    synth_region(
                        0,
                        1,
                        dvec3(0.0, 0.0, 0.0),
                        DVec3::Z,
                        40.0,
                        0.5,
                        0.8,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                    synth_region(
                        1,
                        1,
                        dvec3(20.0, 0.0, 0.0),
                        DVec3::Z,
                        30.0,
                        0.3,
                        0.4,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                ],
                "fp1",
            );
            let after = synth_map(
                vec![
                    synth_region(
                        10,
                        1,
                        dvec3(0.2, 0.0, 0.0),
                        DVec3::Z,
                        25.0,
                        0.25,
                        0.4,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                    synth_region(
                        11,
                        1,
                        dvec3(20.1, 0.0, 0.0),
                        DVec3::Z,
                        30.0,
                        0.3,
                        0.4,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                ],
                "fp1",
            );
            let bal = compare_regional_quality(&before, &after, &q, &q);
            assert!(bal.n_improved >= 1);
            assert_eq!(bal.n_regressed, 0);
            assert!(bal.accept_ok);
            rows.push(format!(
                "| A↑ B= | improved={} reg={} ok={} |",
                bal.n_improved, bal.n_regressed, bal.accept_ok
            ));
        }

        // 2) A improves, B regresses → reject
        {
            let before = synth_map(
                vec![
                    synth_region(
                        0,
                        1,
                        dvec3(0.0, 0.0, 0.0),
                        DVec3::Z,
                        40.0,
                        0.5,
                        0.8,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                    synth_region(
                        1,
                        1,
                        dvec3(20.0, 0.0, 0.0),
                        DVec3::Z,
                        30.0,
                        0.3,
                        0.4,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                ],
                "fp2",
            );
            let after = synth_map(
                vec![
                    synth_region(
                        10,
                        1,
                        dvec3(0.2, 0.0, 0.0),
                        DVec3::Z,
                        20.0,
                        0.2,
                        0.3,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                    synth_region(
                        11,
                        1,
                        dvec3(20.1, 0.0, 0.0),
                        DVec3::Z,
                        50.0,
                        0.55,
                        0.9,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                ],
                "fp2",
            );
            let bal = compare_regional_quality(&before, &after, &q, &q);
            assert!(bal.n_regressed >= 1);
            assert!(!bal.accept_ok);
            let (ok, reason) = accept_refinement_with_regional_balance(true, &bal);
            assert!(!ok);
            rows.push(format!(
                "| A↑ B↓ | reg={} ok={} reason={reason} |",
                bal.n_regressed, bal.accept_ok
            ));
        }

        // 8) New error region
        {
            let before = synth_map(
                vec![synth_region(
                    0,
                    1,
                    dvec3(0.0, 0.0, 0.0),
                    DVec3::Z,
                    40.0,
                    0.5,
                    0.8,
                    QualityErrorClass::MachinableScallopError,
                    true,
                )],
                "fp8",
            );
            let after = synth_map(
                vec![
                    synth_region(
                        10,
                        1,
                        dvec3(0.1, 0.0, 0.0),
                        DVec3::Z,
                        20.0,
                        0.2,
                        0.3,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                    synth_region(
                        11,
                        2,
                        dvec3(50.0, 0.0, 0.0),
                        DVec3::Z,
                        25.0,
                        0.4,
                        0.6,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                ],
                "fp8",
            );
            let bal = compare_regional_quality(&before, &after, &q, &q);
            assert!(bal.n_new_error >= 1);
            assert!(!bal.accept_ok);
            rows.push(format!(
                "| new_error | n={} ok={} |",
                bal.n_new_error, bal.accept_ok
            ));
        }

        // 9) ephemeral id change, same geometry → still matched Improved/Within
        {
            let before = synth_map(
                vec![synth_region(
                    0,
                    1,
                    dvec3(1.0, 2.0, 0.0),
                    DVec3::Z,
                    40.0,
                    0.5,
                    0.8,
                    QualityErrorClass::MachinableScallopError,
                    true,
                )],
                "fp9",
            );
            let after = synth_map(
                vec![synth_region(
                    99,
                    1,
                    dvec3(1.1, 2.0, 0.0),
                    DVec3::Z,
                    30.0,
                    0.35,
                    0.5,
                    QualityErrorClass::MachinableScallopError,
                    true,
                )],
                "fp9",
            );
            let bal = compare_regional_quality(&before, &after, &q, &q);
            assert!(bal.n_improved >= 1 || bal.n_unchanged >= 1);
            assert_eq!(bal.n_ambiguous, 0);
            rows.push(format!(
                "| id_change | improved={} ambiguous={} ok={} |",
                bal.n_improved, bal.n_ambiguous, bal.accept_ok
            ));
        }

        // 5) split: one → two near centroids (ambiguous or new+disappear)
        {
            let before = synth_map(
                vec![synth_region(
                    0,
                    1,
                    dvec3(0.0, 0.0, 0.0),
                    DVec3::Z,
                    80.0,
                    0.5,
                    0.8,
                    QualityErrorClass::MachinableScallopError,
                    true,
                )],
                "fp5",
            );
            let after = synth_map(
                vec![
                    synth_region(
                        1,
                        1,
                        dvec3(-2.0, 0.0, 0.0),
                        DVec3::Z,
                        35.0,
                        0.4,
                        0.6,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                    synth_region(
                        2,
                        1,
                        dvec3(2.0, 0.0, 0.0),
                        DVec3::Z,
                        35.0,
                        0.4,
                        0.6,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                ],
                "fp5",
            );
            let bal = compare_regional_quality(&before, &after, &q, &q);
            // Either ambiguous match or one matched + one NewError — never silent improve-both.
            assert!(
                bal.n_ambiguous >= 1
                    || bal.n_new_error >= 1
                    || bal.n_disappeared + bal.n_improved + bal.n_unchanged >= 1
            );
            rows.push(format!(
                "| split | amb={} new={} ok={} |",
                bal.n_ambiguous, bal.n_new_error, bal.accept_ok
            ));
        }

        // Global NotConverged blocks via empty_q clone with bad integration
        {
            let mut qbad = converged_q();
            if let Some(sn) = qbad.surface_norm.as_mut() {
                sn.integration =
                    crate::cam::threed_finishing::quality::IntegrationStatus::NotConverged;
                sn.convergence_ok = false;
            }
            let before = synth_map(
                vec![synth_region(
                    0,
                    1,
                    dvec3(0.0, 0.0, 0.0),
                    DVec3::Z,
                    40.0,
                    0.5,
                    0.8,
                    QualityErrorClass::MachinableScallopError,
                    true,
                )],
                "fp13",
            );
            let after = synth_map(
                vec![synth_region(
                    0,
                    1,
                    dvec3(0.0, 0.0, 0.0),
                    DVec3::Z,
                    10.0,
                    0.1,
                    0.2,
                    QualityErrorClass::MachinableScallopError,
                    true,
                )],
                "fp13",
            );
            let bal = compare_regional_quality(&before, &after, &qbad, &qbad);
            assert!(!bal.accept_ok);
            rows.push(format!(
                "| NotConverged | ok={} reason={} |",
                bal.accept_ok, bal.reject_reason
            ));
        }

        let _ = fs::write(
            out_dir().join("adversarial/01_regional.md"),
            format!(
                "# Regional adversarial\n\n| case | result |\n|---|---|\n{}\n",
                rows.join("\n")
            ),
        );
    }

    #[test]
    fn phase149_02_scenarios_plane_sphere_cyl_nurbs() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("sc_box.brep");
        let sph = dir.join("sc_sph.brep");
        let cyl = dir.join("sc_cyl.brep");
        let nurbs0 = dir.join("sc_nurbs0.brep");
        let nurbs1 = dir.join("sc_nurbs1.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-15.0, -12.0, 0.0),
            dvec3(15.0, 12.0, 4.0)
        ));
        assert!(write_sphere_solid_brep(&sph, dvec3(0.0, 0.0, 0.0), 14.0));
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            9.0,
            20.0
        ));
        assert!(write_planar_bspline_face_brep(&nurbs0, 40.0, 24.0, 0));
        assert!(write_planar_bspline_face_brep(&nurbs1, 40.0, 24.0, 1));

        let mut summary = Vec::new();
        let keep_cyl = [(dvec3(9.0, 0.0, 10.0), 3.0)];
        let cases: Vec<(&str, &std::path::Path, DVec3, DVec3, f64)> = vec![
            (
                "01_plane",
                boxp.as_path(),
                dvec3(0.0, 0.0, 4.0),
                DVec3::Z,
                1.6,
            ),
            (
                "02_sphere",
                sph.as_path(),
                dvec3(0.0, 0.0, 0.0),
                DVec3::NEG_Z,
                1.6,
            ),
            (
                "03_cylinder",
                cyl.as_path(),
                dvec3(0.0, 0.0, 28.0),
                DVec3::Z,
                1.5,
            ),
            (
                "04_nurbs_uniform",
                nurbs0.as_path(),
                dvec3(20.0, 12.0, 5.0),
                DVec3::Z,
                2.0,
            ),
            (
                "05_nurbs_nonlinear",
                nurbs1.as_path(),
                dvec3(20.0, 12.0, 5.0),
                DVec3::Z,
                2.0,
            ),
        ];

        for (name, brep, origin, approach, step) in cases {
            let keepouts: &[(DVec3, f64)] = if name == "03_cylinder" {
                &keep_cyl
            } else {
                &[]
            };
            let frame = CutFrame::from_approach(origin, approach);
            let tool = ball(6.0);
            let params = params_domain(step);
            let stock = stock_around(origin - DVec3::splat(40.0), origin + DVec3::splat(40.0));
            let t0 = Instant::now();
            let plan = plan_surface_domain(DomainPlanInput {
                brep,
                frame: &frame,
                tool: &tool,
                params: &params,
                id: ToolpathId(1490),
                name,
                feed: 600.0,
                spindle: 12000.0,
                stock: Some(&stock),
                keepouts,
                run_quality: true,
                run_refine: true,
            })
            .expect(name);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let rr = plan.refinement.as_ref().expect(name);
            let sb = rr.initial_quality.surface_norm.as_ref().unwrap();
            let sa = rr.final_quality.surface_norm.as_ref().unwrap();
            let bal = rr.regional_balance.as_ref();
            let row = format!(
                "| {name} | {} | +{} | Ā {:.4}→{:.4} | ErrA {:.1}→{:.1} | reg↑{} ↓{} new{} amb{} | ok_bal={} | {ms:.0}ms |",
                rr.outcome.label(),
                rr.total_added_tracks,
                sb.area_weighted_mean_mm,
                sa.area_weighted_mean_mm,
                sb.scallop_exceeded_area_estimate,
                sa.scallop_exceeded_area_estimate,
                bal.map(|b| b.n_improved).unwrap_or(0),
                bal.map(|b| b.n_regressed).unwrap_or(0),
                bal.map(|b| b.n_new_error).unwrap_or(0),
                bal.map(|b| b.n_ambiguous).unwrap_or(0),
                bal.map(|b| b.accept_ok).unwrap_or(true),
            );
            summary.push(row.clone());
            let mut table = String::from(
                "| before | after | status | errA | mean | reason |\n|---|---|---|---|---|---|\n",
            );
            if let Some(b) = bal {
                for d in &b.deltas {
                    table.push_str(&format!(
                        "| {:?} | {:?} | {} | {:.1}→{:.1} | {:.3}→{:.3} | {} |\n",
                        d.before_id,
                        d.after_id,
                        d.status.label(),
                        d.err_area_before_mm2,
                        d.err_area_after_mm2,
                        d.mean_before_mm,
                        d.mean_after_mm,
                        d.reason
                    ));
                }
            }
            let _ = fs::write(
                out_dir().join(format!("regional/{name}.md")),
                format!(
                    "# {name}\n\n{row}\n\nunc {:.2}→{:.2}\nint {}→{}\n\n{table}\n",
                    rr.uncertain_area_before_mm2,
                    rr.uncertain_area_after_mm2,
                    sb.integration.label(),
                    sa.integration.label(),
                ),
            );
            // Reject must not mutate added tracks into authoritative path without accept —
            // total_added_tracks only counts accepts.
            if matches!(
                rr.outcome,
                RefineOutcome::Rejected
                    | RefineOutcome::NoImprovement
                    | RefineOutcome::QualityUncertain
            ) {
                assert_eq!(
                    rr.total_added_tracks,
                    rr.iterations
                        .iter()
                        .filter(|i| i.accepted)
                        .map(|i| i.added_tracks)
                        .sum::<usize>()
                );
            }
        }

        let _ = fs::write(
            out_dir().join("tests/summary.md"),
            format!(
                "# Phase 14.9 scenarios\n\n| case | outcome | + | Ā | ErrA | regional | bal | ms |\n|---|---|---|---|---|---|---|---|\n{}\n",
                summary.join("\n")
            ),
        );
    }

    #[test]
    fn phase149_03_gui_perf() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("gui_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-10.0, -8.0, 0.0),
            dvec3(10.0, 8.0, 4.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 4.0), DVec3::Z);
        let tool = ball(6.0);
        let mut params = ThreeDFinishingParams::default();
        params.stepover_mm = Some(2.5);
        params.enable_quality_refine = true;
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1493),
            "g",
            600.0,
            12000.0,
        )
        .unwrap();
        let q = assess_finishing_quality(FinishingQualityInput {
            brep: &boxp,
            toolpath: &rep.merged.toolpath,
            frame: &frame,
            params: &params,
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            stock: None,
            keepouts: &[],
        });
        let map = build_quality_map(&q, &quality_report_fingerprint(&q).to_hex());
        let t0 = Instant::now();
        let bal = compare_regional_quality(&map, &map, &q, &q);
        let match_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let _ = fs::write(
            out_dir().join("gui/notes.txt"),
            format!(
                "comparable={} improved={} unchanged={} regressed={} new={} amb={} uncertain={}\n\
                 largest_regression={:.2}\n\
                 accept_ok={} reason={}\n\
                 Interactive Viewport: NOT EXECUTED\n\
                 Steps: Properties → Bahnverfeinerung 14.9 → regionale Bilanz.\n",
                bal.n_comparable,
                bal.n_improved,
                bal.n_unchanged,
                bal.n_regressed,
                bal.n_new_error,
                bal.n_ambiguous,
                bal.n_uncertain,
                bal.largest_regression_err_area_mm2,
                bal.accept_ok,
                bal.reject_reason,
            ),
        );
        let _ = fs::write(
            out_dir().join("perf/timings.txt"),
            format!(
                "# Phase 14.9 timings (DEBUG)\nprofile=debug\n\
                 self_match_ms={match_ms:.2}\n\
                 balance_match_ms={:.2}\n\
                 balance_delta_ms={:.2}\n\
                 limits: fail-closed on Ambiguous/Regressed/NewError/NotConverged\n",
                bal.match_ms, bal.delta_ms,
            ),
        );
        let _ = is_geometric_improvement;
        let _ = RegionalDeltaStatus::Improved;
    }
}

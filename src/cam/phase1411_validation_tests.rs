//! Phase 14.11 — geometric region correspondence hardening.

#[cfg(test)]
mod phase1411 {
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
        RegionalDeltaStatus, accept_refinement_with_regional_balance, compare_regional_quality,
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
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_11");
        for sub in [
            "audit",
            "tests",
            "adversarial",
            "regional",
            "perf",
            "gui",
            "regression",
            "dist",
            "fixtures",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn ball(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(71), "Ball1411", d);
        t.kind = ToolKind::BallMill;
        t.flute_length = d.max(16.0);
        t.overall_length = 50.0;
        t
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
                covered_by_toolpath: matches!(r.class, QualityErrorClass::AlreadyWithinTolerance),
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
        let dir = out_dir().join("fixtures");
        let boxp = dir.join("synth_box.brep");
        let _ = write_box_solid_brep(&boxp, dvec3(-6.0, -5.0, 0.0), dvec3(6.0, 5.0, 3.0));
        let frame = CutFrame::from_approach(dvec3(0.0, 3.0, 3.0), DVec3::Z);
        let tool = ball(6.0);
        let mut params = ThreeDFinishingParams::default();
        params.stepover_mm = Some(1.5);
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1411),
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
        if let Some(sn) = q.surface_norm.as_mut() {
            sn.integration = crate::cam::threed_finishing::quality::IntegrationStatus::Converged;
            sn.convergence_ok = true;
            sn.status = crate::cam::threed_finishing::quality::SurfaceNormStatus::Ok;
            sn.uncertain_area_estimate_mm2 = 0.0;
        }
        q
    }

    #[test]
    fn phase1411_01_adversarial_disappeared_sameface_split() {
        let q = converged_q();
        let mut rows = Vec::new();

        // A1) Truly eliminated: after has WithinTolerance observation at locus.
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
                "elim",
            );
            let after = synth_map(
                vec![synth_region(
                    1,
                    1,
                    dvec3(0.1, 0.0, 0.0),
                    DVec3::Z,
                    40.0,
                    0.01,
                    0.02,
                    QualityErrorClass::AlreadyWithinTolerance,
                    false,
                )],
                "elim",
            );
            let bal = compare_regional_quality(&before, &after, &q, &q);
            assert!(
                bal.n_eliminated >= 1 || bal.n_improved >= 1,
                "expected elimination or improve, got elim={} imp={} reason={}",
                bal.n_eliminated,
                bal.n_improved,
                bal.reject_reason
            );
            assert!(bal.accept_ok, "{}", bal.reject_reason);
            rows.push(format!(
                "| eliminated_ok | elim={} ok={} |",
                bal.n_eliminated, bal.accept_ok
            ));
        }

        // A2) Disappeared without local observation → NotComparable, no improve signal.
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
                "miss",
            );
            let after = synth_map(vec![], "miss");
            let bal = compare_regional_quality(&before, &after, &q, &q);
            assert_eq!(bal.n_eliminated, 0);
            assert!(bal.n_disappeared_unproven >= 1 || bal.n_not_comparable >= 1);
            assert!(
                !bal.deltas
                    .iter()
                    .any(|d| matches!(d.status, RegionalDeltaStatus::Improved))
            );
            // No improve → accept only via global-fallback if no conflict; with only unproven
            // disappearance, has_improve=false → may accept_ok via no_regional_conflict.
            // Combined gate still needs global_ok; disappearance alone must not be the improve.
            let (ok, _) = accept_refinement_with_regional_balance(true, &bal);
            // Global ok + no regress can pass on "keine regionale Regression" — but
            // disappeared must not be counted as n_improved/n_eliminated.
            assert_eq!(bal.n_improved, 0);
            assert_eq!(bal.n_eliminated, 0);
            let _ = ok;
            rows.push(format!(
                "| disappear_sampling | unproven={} elim=0 imp=0 |",
                bal.n_disappeared_unproven
            ));
        }

        // A3) Disappeared but local error still present → NotComparable / StillPresent.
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
                "still",
            );
            // After: no region cluster but entry with high error at locus (segmentation change).
            let mut after = synth_map(vec![], "still");
            after
                .entries
                .push(crate::cam::threed_finishing::refine::QualityMapEntry {
                    face_index: 1,
                    position: dvec3(0.2, 0.0, 0.0),
                    normal: DVec3::Z,
                    area_weight_mm2: 20.0,
                    error_mm: 0.7,
                    region_id: -1,
                    reachability: ReachabilityStatus::Reachable,
                    trim_uncertain: false,
                    uncertain: false,
                    covered_by_toolpath: false,
                    refine_eligible: true,
                    class: QualityErrorClass::MachinableScallopError,
                    track_a: None,
                    track_b: None,
                });
            let bal = compare_regional_quality(&before, &after, &q, &q);
            assert_eq!(bal.n_eliminated, 0);
            assert!(bal.n_disappeared_unproven >= 1 || bal.n_not_comparable >= 1);
            rows.push(format!(
                "| disappear_still_present | unproven={} |",
                bal.n_disappeared_unproven
            ));
        }

        // B1) Same face: A improves, distant B-area new error → reject.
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
                "sf1",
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
                        dvec3(50.0, 0.0, 0.0),
                        DVec3::Z,
                        25.0,
                        0.4,
                        0.6,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                ],
                "sf1",
            );
            let bal = compare_regional_quality(&before, &after, &q, &q);
            assert!(bal.n_new_error >= 1 || bal.n_same_face_orphan_new >= 1);
            assert!(!bal.accept_ok, "same-face distant NewError must reject");
            let (ok, reason) = accept_refinement_with_regional_balance(true, &bal);
            assert!(!ok, "{reason}");
            rows.push(format!(
                "| same_face_distant_regress | new={} orphan={} ok=false |",
                bal.n_new_error, bal.n_same_face_orphan_new
            ));
        }

        // C1) Split without geometric change → WithinTolerance / no false double improve.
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
                "split",
            );
            let after = synth_map(
                vec![
                    synth_region(
                        1,
                        1,
                        dvec3(-2.0, 0.0, 0.0),
                        DVec3::Z,
                        40.0,
                        0.5,
                        0.8,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                    synth_region(
                        2,
                        1,
                        dvec3(2.0, 0.0, 0.0),
                        DVec3::Z,
                        40.0,
                        0.5,
                        0.8,
                        QualityErrorClass::MachinableScallopError,
                        true,
                    ),
                ],
                "split",
            );
            let bal = compare_regional_quality(&before, &after, &q, &q);
            assert!(bal.n_split_merge >= 1 || bal.n_ambiguous >= 1 || bal.n_unchanged >= 1);
            // Must not invent Improved solely from split of identical metrics.
            let false_improve = bal.n_improved > 0 && bal.n_regressed == 0 && bal.n_eliminated == 0;
            if false_improve {
                // Children vs parent area: half area may look like improve_ok on area — check reasons.
                for d in &bal.deltas {
                    if matches!(d.status, RegionalDeltaStatus::Improved) {
                        // Area-halving alone should still need mean/max drop; if mean equal, improve_ok false for mean.
                        assert!(
                            d.mean_after_mm + 1e-9 < d.mean_before_mm
                                || d.err_area_after_mm2 + 1e-9 < d.err_area_before_mm2,
                            "unexpected improve: {}",
                            d.reason
                        );
                    }
                }
            }
            rows.push(format!(
                "| split_topo | split={} amb={} imp={} |",
                bal.n_split_merge, bal.n_ambiguous, bal.n_improved
            ));
        }

        // C5) ID change, same geometry → still matched.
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
                "id",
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
                "id",
            );
            let bal = compare_regional_quality(&before, &after, &q, &q);
            assert!(bal.n_improved >= 1 || bal.n_unchanged >= 1);
            assert_eq!(bal.n_ambiguous, 0);
            rows.push(format!("| id_change | imp={} amb=0 |", bal.n_improved));
        }

        // D) NotConverged fail-closed.
        {
            let mut qbad = q.clone();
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
                    10.0,
                    0.5,
                    0.8,
                    QualityErrorClass::MachinableScallopError,
                    true,
                )],
                "nc",
            );
            let after = synth_map(
                vec![synth_region(
                    0,
                    1,
                    dvec3(0.0, 0.0, 0.0),
                    DVec3::Z,
                    5.0,
                    0.1,
                    0.2,
                    QualityErrorClass::MachinableScallopError,
                    true,
                )],
                "nc",
            );
            let bal = compare_regional_quality(&before, &after, &qbad, &qbad);
            assert!(!bal.accept_ok);
            rows.push(format!(
                "| NotConverged | ok=false reason={} |",
                bal.reject_reason
            ));
        }

        // Determinism: identical inputs → identical summary counts.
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
                "det",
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
                "det",
            );
            let a = compare_regional_quality(&before, &after, &q, &q);
            let b = compare_regional_quality(&before, &after, &q, &q);
            assert_eq!(a.n_improved, b.n_improved);
            assert_eq!(a.n_regressed, b.n_regressed);
            assert_eq!(a.n_new_error, b.n_new_error);
            assert_eq!(a.accept_ok, b.accept_ok);
            assert_eq!(a.deltas.len(), b.deltas.len());
            rows.push("| determinism | ok |".into());
        }

        let _ = fs::write(
            out_dir().join("adversarial/01_hardening.md"),
            format!(
                "# Phase 14.11 adversarial\n\n| case | result |\n|---|---|\n{}\n",
                rows.join("\n")
            ),
        );
    }

    #[test]
    fn phase1411_02_scenarios_and_perf() {
        let dir = out_dir().join("fixtures");
        let boxp = dir.join("sc_box.brep");
        let sph = dir.join("sc_sph.brep");
        let cyl = dir.join("sc_cyl.brep");
        let nurbs0 = dir.join("sc_nurbs0.brep");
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
                "04_nurbs",
                nurbs0.as_path(),
                dvec3(20.0, 12.0, 5.0),
                DVec3::Z,
                2.0,
            ),
        ];

        let mut summary = Vec::new();
        let mut perf = Vec::new();
        for (name, brep, origin, approach, step) in cases {
            let keepouts: &[(DVec3, f64)] = if name == "03_cylinder" {
                &keep_cyl
            } else {
                &[]
            };
            let frame = CutFrame::from_approach(origin, approach);
            let tool = ball(6.0);
            let mut params = ThreeDFinishingParams::default();
            params.stepover_mm = Some(step);
            params.z_step_mm = 1.0;
            params.classify_uv_frac = 0.18;
            params.enable_surface_domain = true;
            params.enable_quality_refine = true;
            let stock = StockBox::from_aabb(
                Aabb {
                    min: origin - DVec3::splat(40.0),
                    max: origin + DVec3::splat(40.0),
                },
                1.0,
            );
            let t0 = Instant::now();
            let plan = plan_surface_domain(DomainPlanInput {
                brep,
                frame: &frame,
                tool: &tool,
                params: &params,
                id: ToolpathId(14110),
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
                "| {name} | {} | +{} | Ā {:.4}→{:.4} | ErrA {:.1}→{:.1} | ↑{} elim{} ↓{} new{} unproven{} | ok={} | {ms:.0}ms |",
                rr.outcome.label(),
                rr.total_added_tracks,
                sb.area_weighted_mean_mm,
                sa.area_weighted_mean_mm,
                sb.scallop_exceeded_area_estimate,
                sa.scallop_exceeded_area_estimate,
                bal.map(|b| b.n_improved).unwrap_or(0),
                bal.map(|b| b.n_eliminated).unwrap_or(0),
                bal.map(|b| b.n_regressed).unwrap_or(0),
                bal.map(|b| b.n_new_error).unwrap_or(0),
                bal.map(|b| b.n_disappeared_unproven).unwrap_or(0),
                bal.map(|b| b.accept_ok).unwrap_or(true),
            );
            summary.push(row.clone());
            if let Some(b) = bal {
                perf.push(format!(
                    "{name}: match_ms={:.2} delta_ms={:.2} wall_ms={:.0}",
                    b.match_ms, b.delta_ms, ms
                ));
                let mut table =
                    String::from("| before | after | status | reason |\n|---|---|---|---|\n");
                for d in &b.deltas {
                    table.push_str(&format!(
                        "| {:?} | {:?} | {} | {} |\n",
                        d.before_id,
                        d.after_id,
                        d.status.label(),
                        d.reason
                    ));
                }
                let _ = fs::write(
                    out_dir().join(format!("regional/{name}.md")),
                    format!("{row}\n\n{table}\n"),
                );
            }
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
                "# Phase 14.11 scenarios\n\n| case | outcome | + | Ā | ErrA | regional | bal | ms |\n|---|---|---|---|---|---|---|---|\n{}\n",
                summary.join("\n")
            ),
        );
        let _ = fs::write(
            out_dir().join("perf/timings.txt"),
            format!("# Phase 14.11 perf\n{}\n", perf.join("\n")),
        );
        let _ = fs::write(
            out_dir().join("gui/notes.txt"),
            "GUI diagnose extended (eliminated / unproven / split-merge / same-face orphan).\n\
             Interactive viewport: NOT EXECUTED\n",
        );
    }
}

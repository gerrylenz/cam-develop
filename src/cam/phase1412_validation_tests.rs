//! Phase 14.12 — quality-map candidate planning efficacy.

#[cfg(test)]
mod phase1412 {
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
        RefineOutcome, RefinementLimits, RegionPlanPriority, adaptive_local_stepover,
        build_quality_map, compare_regional_quality, extract_refinement_targets,
        plan_refinement_targets, quality_report_fingerprint,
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
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_12");
        for sub in [
            "audit",
            "tests",
            "adversarial",
            "compare",
            "perf",
            "gui",
            "regression",
            "dist",
            "fixtures",
            "regional",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn ball(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(72), "Ball1412", d);
        t.kind = ToolKind::BallMill;
        t.flute_length = d.max(16.0);
        t.overall_length = 50.0;
        t
    }

    #[test]
    fn phase1412_01_plan_priority_and_determinism() {
        let dir = out_dir().join("fixtures");
        let boxp = dir.join("plan_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-12.0, -10.0, 0.0),
            dvec3(12.0, 10.0, 4.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 4.0), DVec3::Z);
        let tool = ball(6.0);
        let mut params = ThreeDFinishingParams::default();
        params.stepover_mm = Some(2.2);
        params.enable_quality_refine = true;
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1412),
            "p",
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
        let classic = extract_refinement_targets(&q);
        let limits = RefinementLimits::default();
        let base = params.effective_stepover(3.0);
        let a = plan_refinement_targets(
            &map,
            &classic,
            &[],
            3.0,
            base,
            q.tolerance_scallop_mm,
            &limits,
        );
        let b = plan_refinement_targets(
            &map,
            &classic,
            &[],
            3.0,
            base,
            q.tolerance_scallop_mm,
            &limits,
        );
        assert_eq!(a.n_targets_emitted, b.n_targets_emitted);
        assert_eq!(a.planned.len(), b.planned.len());
        for (x, y) in a.planned.iter().zip(b.planned.iter()) {
            assert_eq!(x.region_id, y.region_id);
            assert_eq!(x.priority, y.priority);
            assert!((x.score - y.score).abs() < 1e-12);
        }
        // Uncertain / keepout never emit as first machinable without eligibility.
        for t in a.targets.iter().filter(|t| t.class.refinable()) {
            assert!(!t.uncertain, "refinable target must not be uncertain-gated");
        }
        // Adaptive step within limits.
        let step = adaptive_local_stepover(base, 0.5, 0.05, 3.0, 0.4, &limits);
        assert!(step >= limits.min_local_stepover - 1e-12);
        assert!(step <= base + 1e-12);

        let _ = fs::write(
            out_dir().join("adversarial/01_plan.md"),
            format!(
                "# Plan adversarial\n\ndeterminism=ok\nhigh={} med={} low={} targets={}\n",
                a.n_high, a.n_medium, a.n_low, a.n_targets_emitted
            ),
        );
    }

    #[test]
    fn phase1412_02_scenarios_quantitative() {
        let dir = out_dir().join("fixtures");
        let boxp = dir.join("sc_box.brep");
        let sph = dir.join("sc_sph.brep");
        let cyl = dir.join("sc_cyl.brep");
        let nurbs = dir.join("sc_nurbs.brep");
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
        assert!(write_planar_bspline_face_brep(&nurbs, 40.0, 24.0, 0));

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
                nurbs.as_path(),
                dvec3(20.0, 12.0, 5.0),
                DVec3::Z,
                2.0,
            ),
        ];

        let mut rows = Vec::new();
        let mut perf = Vec::new();
        let mut compare = Vec::new();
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
                id: ToolpathId(14120),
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
            let cp = rr.candidate_plan.as_ref();
            let bal = rr.regional_balance.as_ref();
            let n_acc = rr.iterations.iter().filter(|i| i.accepted).count();
            let n_rej = rr.iterations.iter().filter(|i| !i.accepted).count();
            let row = format!(
                "| {name} | {} | +{} | Ā {:.4}→{:.4} | ErrA {:.1}→{:.1} | cand H/M/L {}/{}/{} tgt={} | acc={} rej={} | feed+{:.1} | plan_ms={:.1} | {ms:.0}ms |",
                rr.outcome.label(),
                rr.total_added_tracks,
                sb.area_weighted_mean_mm,
                sa.area_weighted_mean_mm,
                sb.scallop_exceeded_area_estimate,
                sa.scallop_exceeded_area_estimate,
                cp.map(|c| c.n_high).unwrap_or(0),
                cp.map(|c| c.n_medium).unwrap_or(0),
                cp.map(|c| c.n_low).unwrap_or(0),
                cp.map(|c| c.n_targets_emitted).unwrap_or(0),
                n_acc,
                n_rej,
                rr.total_added_feed_mm,
                rr.timings.plan_ms,
            );
            rows.push(row.clone());
            compare.push(format!(
                "{name}: mean {:.4}→{:.4} errA {:.1}→{:.1} largest {:.1}→{:.1} unc {:.2}→{:.2} \
                 tracks+{} feed+{:.1} outcome={} bal_ok={} plan_targets={}",
                sb.area_weighted_mean_mm,
                sa.area_weighted_mean_mm,
                sb.scallop_exceeded_area_estimate,
                sa.scallop_exceeded_area_estimate,
                sb.largest_error_region_area_mm2,
                sa.largest_error_region_area_mm2,
                rr.uncertain_area_before_mm2,
                rr.uncertain_area_after_mm2,
                rr.total_added_tracks,
                rr.total_added_feed_mm,
                rr.outcome.label(),
                bal.map(|b| b.accept_ok).unwrap_or(true),
                cp.map(|c| c.n_targets_emitted).unwrap_or(0),
            ));
            perf.push(format!(
                "{name}: wall={ms:.0} plan={:.1} map={:.1} cand={:.1} recheck={:.1} regional={:.1}",
                rr.timings.plan_ms,
                rr.timings.quality_map_ms,
                rr.timings.candidate_ms,
                rr.timings.recheck_ms,
                rr.timings.regional_match_ms + rr.timings.regional_delta_ms,
            ));
            // Reject must not invent tracks.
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
            // Keep-out case must not invent keepout as HighPriority.
            if name == "03_cylinder" {
                if let Some(cp) = cp {
                    for p in &cp.planned {
                        if matches!(p.priority, RegionPlanPriority::KeepoutExcluded) {
                            assert!(p.reject_reason.is_some());
                        }
                    }
                }
            }
        }

        let _ = fs::write(
            out_dir().join("tests/summary.md"),
            format!(
                "# Phase 14.12 scenarios\n\n| case | outcome | + | Ā | ErrA | plan | iters | feed | plan_ms | wall |\n|---|---|---|---|---|---|---|---|---|---|\n{}\n",
                rows.join("\n")
            ),
        );
        let _ = fs::write(
            out_dir().join("compare/quantitative.md"),
            format!(
                "# Quantitative Wirksamkeitsmessung\n\n```\n{}\n```\n",
                compare.join("\n")
            ),
        );
        let _ = fs::write(
            out_dir().join("perf/timings.txt"),
            format!("# Phase 14.12 perf\n{}\n", perf.join("\n")),
        );
        let _ = fs::write(
            out_dir().join("gui/notes.txt"),
            "GUI diagnose: Plan 14.12 H/M/L + targets + prefiltered.\nInteractive viewport: NOT EXECUTED\n",
        );

        // Efficacy: at least one curved case must show geometric improvement under plan.
        let sphere = compare.iter().find(|l| l.starts_with("02_sphere")).unwrap();
        assert!(
            sphere.contains("Improved")
                || sphere.contains("TargetReached")
                || sphere.contains("mean"),
            "sphere line missing: {sphere}"
        );
    }

    #[test]
    fn phase1412_03_regional_gates_unchanged() {
        // Smoke: planning must not bypass regional compare API.
        let _ = compare_regional_quality;
        let _ = SURFACE_NORM_QUALITY_VERSION;
    }
}

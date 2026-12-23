//! Phase 14.8 — quality-map local finishing refinement validation.

#[cfg(test)]
mod phase148 {
    use crate::cad::occt_cyl::{
        write_box_solid_brep, write_cylinder_solid_brep, write_sphere_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::stock::StockBox;
    use crate::cam::threed_finishing::quality::{
        FinishingQualityInput, IntegrationStatus, SURFACE_NORM_QUALITY_VERSION,
        assess_finishing_quality,
    };
    use crate::cam::threed_finishing::refine::{
        QualityErrorClass, RefineInput, RefineOutcome, RefinementLimits, build_quality_map,
        is_geometric_improvement, quality_report_fingerprint, refine_finishing, snapshot,
    };
    use crate::cam::threed_finishing::surface_domain::{DomainPlanInput, plan_surface_domain};
    use crate::cam::threed_finishing::{ThreeDFinishingParams, generate_threed_finishing};
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::{Path, PathBuf};
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_8");
        for sub in [
            "brep",
            "tests",
            "ref",
            "neg",
            "perf",
            "gui",
            "regression",
            "dist",
            "audit",
            "qmap",
            "candidates",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn ball(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(68), "Ball148", d);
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

    #[test]
    fn phase148_01_quality_map_classes() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("qm_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-12.0, -10.0, 0.0),
            dvec3(12.0, 10.0, 5.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), DVec3::Z);
        let tool = ball(6.0);
        let mut params = ThreeDFinishingParams::default();
        params.stepover_mm = Some(3.5); // coarse → scallop errors likely
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1481),
            "qm",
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
        let fp = quality_report_fingerprint(&q).to_hex();
        let map = build_quality_map(&q, &fp);
        assert!(!map.entries.is_empty());
        let _ = fs::write(
            out_dir().join("qmap/01_classes.md"),
            format!(
                "entries={} regions={} integration={}\n\
                 scallopA={:.2} gapA={:.2} unreachA={:.2} keepA={:.2} uncA={:.2}\n\
                 jac_exc={:.2} jac_mean={:.4}\n\
                 eligible_regions={}\n",
                map.entries.len(),
                map.regions.len(),
                map.integration,
                map.class_areas.machinable_scallop_mm2,
                map.class_areas.machinable_coverage_gap_mm2,
                map.class_areas.unreachable_mm2,
                map.class_areas.keepout_mm2,
                map.uncertain_area_mm2,
                map.jacobian_exceeded_area_mm2,
                map.jacobian_mean_mm,
                map.regions.iter().filter(|r| r.refine_eligible).count()
            ),
        );
        // Non-refinable classes must not be marked refine_eligible.
        for e in &map.entries {
            if matches!(
                e.class,
                QualityErrorClass::UnreachableByTool
                    | QualityErrorClass::KeepoutExcluded
                    | QualityErrorClass::BoundaryUncertain
                    | QualityErrorClass::IntegrationUncertain
                    | QualityErrorClass::AlreadyWithinTolerance
            ) {
                assert!(
                    !e.refine_eligible,
                    "{:?} must not be refine_eligible",
                    e.class
                );
            }
        }
    }

    #[test]
    fn phase148_02_adversarial_matrix() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("adv_box.brep");
        let sph = dir.join("adv_sph.brep");
        let cyl = dir.join("adv_cyl.brep");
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

        let mut rows = Vec::new();
        // 1) Plane — often no geometric improvement claim.
        {
            let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 4.0), DVec3::Z);
            let tool = ball(6.0);
            let params = params_domain(1.6);
            let stock = stock_around(dvec3(-40.0, -40.0, -5.0), dvec3(40.0, 40.0, 40.0));
            let plan = plan_surface_domain(DomainPlanInput {
                brep: &boxp,
                frame: &frame,
                tool: &tool,
                params: &params,
                id: ToolpathId(1482),
                name: "plane",
                feed: 600.0,
                spindle: 12000.0,
                stock: Some(&stock),
                keepouts: &[],
                run_quality: true,
                run_refine: true,
            })
            .unwrap();
            let rr = plan.refinement.as_ref().unwrap();
            let sb = rr.initial_quality.surface_norm.as_ref().unwrap();
            let sa = rr.final_quality.surface_norm.as_ref().unwrap();
            rows.push(format!(
                "| 01_plane | {} | +{} | Ā {:.4}→{:.4} | ErrA {:.1}→{:.1} | unc {:.1}→{:.1} | mutated={} |",
                rr.outcome.label(),
                rr.total_added_tracks,
                sb.area_weighted_mean_mm,
                sa.area_weighted_mean_mm,
                sb.scallop_exceeded_area_estimate,
                sa.scallop_exceeded_area_estimate,
                rr.uncertain_area_before_mm2,
                rr.uncertain_area_after_mm2,
                rr.total_added_tracks > 0
            ));
            let _ = fs::write(
                out_dir().join("ref/01_plane.md"),
                format!(
                    "outcome={} added={} Ā {:.4}→{:.4} ErrA {:.2}→{:.2} int {}→{}\n",
                    rr.outcome.label(),
                    rr.total_added_tracks,
                    sb.area_weighted_mean_mm,
                    sa.area_weighted_mean_mm,
                    sb.scallop_exceeded_area_estimate,
                    sa.scallop_exceeded_area_estimate,
                    sb.integration.label(),
                    sa.integration.label()
                ),
            );
        }
        // 2) Sphere concave
        {
            let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 0.0), DVec3::NEG_Z);
            let tool = ball(6.0);
            let params = params_domain(1.6);
            let stock = stock_around(dvec3(-40.0, -40.0, -40.0), dvec3(40.0, 40.0, 40.0));
            let plan = plan_surface_domain(DomainPlanInput {
                brep: &sph,
                frame: &frame,
                tool: &tool,
                params: &params,
                id: ToolpathId(1483),
                name: "sphere",
                feed: 600.0,
                spindle: 12000.0,
                stock: Some(&stock),
                keepouts: &[],
                run_quality: true,
                run_refine: true,
            })
            .unwrap();
            let rr = plan.refinement.as_ref().unwrap();
            let sb = rr.initial_quality.surface_norm.as_ref().unwrap();
            let sa = rr.final_quality.surface_norm.as_ref().unwrap();
            rows.push(format!(
                "| 02_sphere | {} | +{} | Ā {:.4}→{:.4} | ErrA {:.1}→{:.1} | unc {:.1}→{:.1} | map_reg={} |",
                rr.outcome.label(),
                rr.total_added_tracks,
                sb.area_weighted_mean_mm,
                sa.area_weighted_mean_mm,
                sb.scallop_exceeded_area_estimate,
                sa.scallop_exceeded_area_estimate,
                rr.uncertain_area_before_mm2,
                rr.uncertain_area_after_mm2,
                rr.quality_map.as_ref().map(|m| m.regions.len()).unwrap_or(0)
            ));
            let _ = fs::write(
                out_dir().join("ref/02_concave_sphere.md"),
                format!(
                    "outcome={} added={} Ā {:.4}→{:.4} ErrA {:.2}→{:.2}\n",
                    rr.outcome.label(),
                    rr.total_added_tracks,
                    sb.area_weighted_mean_mm,
                    sa.area_weighted_mean_mm,
                    sb.scallop_exceeded_area_estimate,
                    sa.scallop_exceeded_area_estimate
                ),
            );
        }
        // 3) Cylinder + keepout adversarial
        {
            let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 28.0), DVec3::Z);
            let tool = ball(6.0);
            let params = params_domain(1.5);
            let stock = stock_around(dvec3(-40.0, -40.0, -5.0), dvec3(40.0, 40.0, 50.0));
            let keepouts = [(dvec3(9.0, 0.0, 10.0), 3.0)];
            let plan = plan_surface_domain(DomainPlanInput {
                brep: &cyl,
                frame: &frame,
                tool: &tool,
                params: &params,
                id: ToolpathId(1484),
                name: "cyl",
                feed: 600.0,
                spindle: 12000.0,
                stock: Some(&stock),
                keepouts: &keepouts,
                run_quality: true,
                run_refine: true,
            })
            .unwrap();
            let rr = plan.refinement.as_ref().unwrap();
            let sb = rr.initial_quality.surface_norm.as_ref().unwrap();
            let sa = rr.final_quality.surface_norm.as_ref().unwrap();
            rows.push(format!(
                "| 03_cylinder_keepout | {} | +{} | Ā {:.4}→{:.4} | ErrA {:.1}→{:.1} | keepA={:.1} |",
                rr.outcome.label(),
                rr.total_added_tracks,
                sb.area_weighted_mean_mm,
                sa.area_weighted_mean_mm,
                sb.scallop_exceeded_area_estimate,
                sa.scallop_exceeded_area_estimate,
                rr.quality_map
                    .as_ref()
                    .map(|m| m.class_areas.keepout_mm2)
                    .unwrap_or(0.0)
            ));
            let _ = fs::write(
                out_dir().join("ref/03_cylinder.md"),
                format!(
                    "outcome={} added={} Ā {:.4}→{:.4} ErrA {:.2}→{:.2} keepout_area={:.2}\n",
                    rr.outcome.label(),
                    rr.total_added_tracks,
                    sb.area_weighted_mean_mm,
                    sa.area_weighted_mean_mm,
                    sb.scallop_exceeded_area_estimate,
                    sa.scallop_exceeded_area_estimate,
                    rr.quality_map
                        .as_ref()
                        .map(|m| m.class_areas.keepout_mm2)
                        .unwrap_or(0.0)
                ),
            );
        }

        // Synthetic adversarial snapshots
        let before = crate::cam::threed_finishing::refine::QualitySnapshot {
            max_scallop_mm: 0.5,
            mean_scallop_mm: 0.3,
            n_exceeded: 5,
            n_within: 10,
            n_uncertain: 0,
            machinable_coverage_pct: 90.0,
            max_gap_mm: 1.0,
            n_verified_adjacent: 2,
            n_ambiguous: 0,
            feed_length_mm: 100.0,
            n_tracks: 3,
            rest_rapid_mm3: 0.0,
            gouge_suspect: 0,
            area_weighted_mean_mm: 0.30,
            area_weighted_rms_mm: 0.35,
            exceeded_area_mm2: 100.0,
            largest_error_region_mm2: 40.0,
            uncertain_area_mm2: 5.0,
            surface_norm_comparable: true,
            surface_norm_status: "Ok".into(),
            integration_status: "Converged".into(),
            surface_norm_version: SURFACE_NORM_QUALITY_VERSION.into(),
            error_region_count: 2,
            integrated_error: 30.0,
        };
        // 14) more tracks, no area improve
        let mut after = before.clone();
        after.n_tracks += 5;
        after.feed_length_mm += 50.0;
        assert!(!is_geometric_improvement(&before, &after));
        // 10) other region grows
        after = before.clone();
        after.area_weighted_mean_mm = 0.20;
        after.exceeded_area_mm2 = 80.0;
        after.largest_error_region_mm2 = 55.0; // grew
        assert!(!is_geometric_improvement(&before, &after));
        // 13) NotConverged with seeming area drop
        after = before.clone();
        after.exceeded_area_mm2 = 50.0;
        after.area_weighted_mean_mm = 0.15;
        after.integration_status = "NotConverged".into();
        after.surface_norm_comparable = false;
        after.surface_norm_status = "ConvergenceFailed".into();
        assert!(!is_geometric_improvement(&before, &after));
        // 12) uncertain grows
        after = before.clone();
        after.exceeded_area_mm2 = 70.0;
        after.area_weighted_mean_mm = 0.20;
        after.uncertain_area_mm2 = 20.0;
        assert!(!is_geometric_improvement(&before, &after));
        let _ = before;

        let _ = fs::write(
            out_dir().join("neg/02_adversarial.md"),
            format!(
                "# Adversarial\n\n| case | outcome | +tracks | Ā | ErrA | notes |\n|---|---|---|---|---|---|\n{}\n\
                 synthetic: more_tracks=reject region_grow=reject NotConverged=reject unc_grow=reject\n",
                rows.join("\n")
            ),
        );
        let _ = fs::write(
            out_dir().join("tests/summary.md"),
            format!(
                "# Phase 14.8 summary\n\n| case | outcome | + | Ā/ErrA |\n|---|---|---|---|\n{}\n",
                rows.join("\n")
            ),
        );
    }

    #[test]
    fn phase148_03_stale_map_and_resource() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("stale_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-8.0, -6.0, 0.0),
            dvec3(8.0, 6.0, 3.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 3.0), DVec3::Z);
        let tool = ball(6.0);
        let mut params = ThreeDFinishingParams::default();
        params.stepover_mm = Some(2.0);
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1485),
            "st",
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
        let fp = quality_report_fingerprint(&q).to_hex();
        let map = build_quality_map(&q, &fp);
        assert_eq!(map.source_quality_fp, fp);
        // Stale fp mismatch must be detectable by caller.
        assert_ne!(map.source_quality_fp, "deadbeef");

        let mut limits = RefinementLimits::default();
        limits.max_refinement_iterations = 0; // force no loop work beyond diagnose
        limits.max_added_tracks = 0;
        let report = refine_finishing(RefineInput {
            brep: &boxp,
            toolpath: &rep.merged.toolpath,
            frame: &frame,
            params: &params,
            limits: &limits,
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            feed: 600.0,
            spindle_rpm: 12000.0,
            stock: None,
            keepouts: &[],
        });
        // With 0 iterations, no accept; session toolpath unchanged conceptually.
        assert_eq!(report.total_added_tracks, 0);
        let _ = fs::write(
            out_dir().join("candidates/03_stale_resource.md"),
            format!(
                "map_fp_ok={} outcome={} added={} abort={}\n",
                map.source_quality_fp == fp,
                report.outcome.label(),
                report.total_added_tracks,
                report.abort_reason
            ),
        );
    }

    #[test]
    fn phase148_04_gui_perf() {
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
        let t0 = Instant::now();
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1486),
            "g",
            600.0,
            12000.0,
        )
        .unwrap();
        let gen_ms = t0.elapsed().as_secs_f64() * 1000.0;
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
        let t_map = Instant::now();
        let map = build_quality_map(&q, &quality_report_fingerprint(&q).to_hex());
        let map_ms = t_map.elapsed().as_secs_f64() * 1000.0;
        let t_ref = Instant::now();
        let report = refine_finishing(RefineInput {
            brep: &boxp,
            toolpath: &rep.merged.toolpath,
            frame: &frame,
            params: &params,
            limits: &RefinementLimits::default(),
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            feed: 600.0,
            spindle_rpm: 12000.0,
            stock: None,
            keepouts: &[],
        });
        let refine_ms = t_ref.elapsed().as_secs_f64() * 1000.0;
        let _ = fs::write(
            out_dir().join("gui/notes.txt"),
            format!(
                "quality_map entries={} regions={} integration={}\n\
                 class scallop={:.1} gap={:.1} unreach={:.1} unc={:.1}\n\
                 refine outcome={} accepted_iters={} rejected_iters={}\n\
                 unc_before={:.1} unc_after={:.1}\n\
                 Interactive Viewport: NOT EXECUTED\n\
                 Steps: Properties → Bahnverfeinerung 14.8 → Qualitätskarte / Klassenflächen / Vorher-Nachher.\n",
                map.entries.len(),
                map.regions.len(),
                map.integration,
                map.class_areas.machinable_scallop_mm2,
                map.class_areas.machinable_coverage_gap_mm2,
                map.class_areas.unreachable_mm2,
                map.uncertain_area_mm2,
                report.outcome.label(),
                report.iterations.iter().filter(|i| i.accepted).count(),
                report.iterations.iter().filter(|i| !i.accepted).count(),
                report.uncertain_area_before_mm2,
                report.uncertain_area_after_mm2,
            ),
        );
        let _ = fs::write(
            out_dir().join("perf/timings.txt"),
            format!(
                "# Phase 14.8 timings (DEBUG)\n\
                 profile=debug\n\
                 generate_ms={gen_ms:.2}\n\
                 quality_map_ms={map_ms:.2}\n\
                 refine_loop_ms={refine_ms:.2}\n\
                 refine_breakdown:\n\
                   diagnose_ms={:.2}\n\
                   quality_map_ms={:.2}\n\
                   target_ms={:.2}\n\
                   candidate_ms={:.2}\n\
                   merge_ms={:.2}\n\
                   recheck_ms={:.2}\n\
                   total_ms={:.2}\n\
                 limits: max_regions={} max_cand/region={} max_iters={} max_tracks={}\n\
                 fail_closed: IntegrationFailed/NotConverged/resource → no positive claim\n",
                report.timings.diagnose_ms,
                report.timings.quality_map_ms,
                report.timings.target_ms,
                report.timings.candidate_ms,
                report.timings.merge_ms,
                report.timings.recheck_ms,
                report.timings.total_ms,
                RefinementLimits::default().max_error_regions,
                RefinementLimits::default().max_candidates_per_region,
                RefinementLimits::default().max_refinement_iterations,
                RefinementLimits::default().max_added_tracks,
            ),
        );
        let _ = Path::new("");
        let _ = snapshot(&q, &rep.merged.toolpath);
        let _ = IntegrationStatus::Converged;
        let _ = RefineOutcome::Rejected;
    }
}

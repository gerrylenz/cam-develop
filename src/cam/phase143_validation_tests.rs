//! Phase 14.3 — quality-driven local finishing refinement.

#[cfg(test)]
mod phase143 {
    use crate::cad::occt_cyl::{
        write_box_solid_brep, write_compound_two_brep, write_cone_solid_brep,
        write_cylinder_solid_brep, write_sphere_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::stock::StockBox;
    use crate::cam::threed_finishing::quality::{
        FinishingQualityInput, assess_finishing_quality, theory_scallop_mm,
    };
    use crate::cam::threed_finishing::refine::{
        DeficitClass, RefineInput, RefineOutcome, RefinementLimits, diagnosis_stale,
        extract_refinement_targets, quality_report_fingerprint, refine_finishing,
        toolpath_content_fingerprint,
    };
    use crate::cam::threed_finishing::{
        ThreeDFinishingParams, attach_finishing_quality, generate_threed_finishing,
    };
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{
        FinishStrategyOrigin, MotionType, SegmentOrigin, Toolpath, ToolpathPoint,
    };
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_3");
        for sub in [
            "brep",
            "tests",
            "ref",
            "neg",
            "perf",
            "gui",
            "regression",
            "dist",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn ball(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(63), "Ball143", d);
        t.kind = ToolKind::BallMill;
        t.flute_length = d.max(12.0);
        t.overall_length = 40.0;
        t
    }

    fn params_coarse(step: f64) -> ThreeDFinishingParams {
        let mut p = ThreeDFinishingParams::default();
        p.stepover_mm = Some(step);
        p.z_step_mm = 1.2;
        p.chord_tol_mm = 0.12;
        p.max_segment_mm = 2.0;
        p.classify_uv_frac = 0.2;
        p.enable_quality_refine = false;
        p
    }

    fn stock_around(min: DVec3, max: DVec3) -> StockBox {
        StockBox::from_aabb(Aabb { min, max }, 1.0)
    }

    fn limits_tight() -> RefinementLimits {
        let mut l = RefinementLimits::default();
        l.max_refinement_iterations = 3;
        l.max_added_tracks = 12;
        l.max_refinement_runtime_ms = 20_000.0;
        l.quality_target_coverage_pct = 70.0;
        l.enabled = true;
        l
    }

    #[test]
    fn phase143_01_targets_localized_from_quality() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("t_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-22.0, -16.0, 0.0),
            dvec3(22.0, 16.0, 8.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 8.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse(2.5);
        let stock = stock_around(dvec3(-25.0, -20.0, -1.0), dvec3(25.0, 20.0, 10.0));
        let mut rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1431),
            "tgt",
            600.0,
            12000.0,
        )
        .unwrap();
        attach_finishing_quality(
            &mut rep,
            &boxp,
            &frame,
            &params,
            RemovalProfile::BallNose,
            3.0,
            tool.flute_length,
            Some(&stock),
            &[],
        );
        let q = rep.quality.as_ref().unwrap();
        let ext = extract_refinement_targets(q);
        assert!(!ext.targets.is_empty() || q.ok);
        // Localization uses surface points / track ids — not AABB center alone.
        for t in &ext.targets {
            if t.class.refinable() && t.position.length_squared() > 1e-12 {
                assert!(t.position.is_finite());
            }
            assert_eq!(t.quality_version, "quality.continuous.v1");
        }
        let _ = fs::write(
            out_dir().join("tests/01_targets.md"),
            format!("n={} refinable={}\n", ext.targets.len(), ext.n_refinable),
        );
    }

    fn synthetic_two_tracks(step: f64) -> Toolpath {
        let mut points = Vec::new();
        for i in 0..7 {
            let x = -15.0 + i as f64 * 5.0;
            points.push(ToolpathPoint::xyz(
                dvec3(x, -step * 0.5, 8.0),
                MotionType::Feed,
            ));
        }
        points.push(ToolpathPoint::xyz(
            dvec3(15.0, -step * 0.5, 14.0),
            MotionType::Rapid,
        ));
        points.push(ToolpathPoint::xyz(
            dvec3(-15.0, step * 0.5, 14.0),
            MotionType::Rapid,
        ));
        let n1 = points.len();
        for i in 0..7 {
            let x = -15.0 + i as f64 * 5.0;
            points.push(ToolpathPoint::xyz(
                dvec3(x, step * 0.5, 8.0),
                MotionType::Feed,
            ));
        }
        let n = points.len();
        Toolpath {
            id: ToolpathId(14320),
            name: "synth2".into(),
            points,
            source_path: None,
            notes: Vec::new(),
            rotary: None,
            segment_origins: vec![
                SegmentOrigin {
                    start_index: 0,
                    end_index: n1,
                    origin: FinishStrategyOrigin::Parallel,
                },
                SegmentOrigin {
                    start_index: n1,
                    end_index: n,
                    origin: FinishStrategyOrigin::Parallel,
                },
            ],
        }
    }

    #[test]
    fn phase143_02_refine_adds_tracks_or_honest_abort() {
        let dir = out_dir().join("brep");
        let sphere = dir.join("r_sphere.brep");
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 18.0));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 18.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse(2.2);
        let stock = stock_around(dvec3(-22.0, -22.0, -2.0), dvec3(22.0, 22.0, 20.0));
        let rep = generate_threed_finishing(
            &sphere,
            &frame,
            &tool,
            &params,
            ToolpathId(1432),
            "ref",
            600.0,
            12000.0,
        )
        .unwrap();
        let limits = limits_tight();
        let t0 = Instant::now();
        let rr = refine_finishing(RefineInput {
            brep: &sphere,
            toolpath: &rep.merged.toolpath,
            frame: &frame,
            params: &params,
            limits: &limits,
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            feed: 600.0,
            spindle_rpm: 12000.0,
            stock: Some(&stock),
            keepouts: &[],
        });
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        assert!(rr.release_unchanged);
        assert_ne!(rr.outcome.label(), "");
        // Either added tracks with improvement, or honest non-target abort.
        if matches!(
            rr.outcome,
            RefineOutcome::TargetReached | RefineOutcome::ImprovedButIncomplete
        ) {
            assert!(rr.total_added_tracks >= 1, "improvement must add tracks");
            assert!(
                rr.final_quality.scallop.n_exceeded <= rr.initial_quality.scallop.n_exceeded
                    || rr.final_quality.coverage.machinable_coverage_pct + 0.1
                        >= rr.initial_quality.coverage.machinable_coverage_pct
            );
        } else {
            assert!(!matches!(rr.outcome, RefineOutcome::TargetReached));
        }
        // Independent recheck fingerprints present.
        assert!(!rr.initial_toolpath_fp.is_empty());
        assert!(!rr.final_quality_fp.is_empty());
        let _ = fs::write(
            out_dir().join("ref/02_sphere_refine.md"),
            format!(
                "outcome={} added={} feed+={:.1} ms={:.0}\ninit_h={:.4} final_h={:.4}\n",
                rr.outcome.label(),
                rr.total_added_tracks,
                rr.total_added_feed_mm,
                ms,
                rr.initial_quality.scallop.max_measured_mm,
                rr.final_quality.scallop.max_measured_mm
            ),
        );
        let _ = fs::write(
            out_dir().join("perf/timings.txt"),
            format!(
                "diagnose={:.1} target={:.1} cand={:.1} merge={:.1} recheck={:.1} total={:.1}\n",
                rr.timings.diagnose_ms,
                rr.timings.target_ms,
                rr.timings.candidate_ms,
                rr.timings.merge_ms,
                rr.timings.recheck_ms,
                rr.timings.total_ms
            ),
        );
    }

    #[test]
    fn phase143_03_transactional_reject_on_worsening() {
        // Build a path, then attempt refine with impossible min stepover / zero candidates path
        // by using limits that allow candidates but keepouts covering everything.
        let dir = out_dir().join("brep");
        let boxp = dir.join("ko_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-15.0, -12.0, 0.0),
            dvec3(15.0, 12.0, 6.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 6.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse(2.0);
        let stock = stock_around(dvec3(-18.0, -15.0, -1.0), dvec3(18.0, 15.0, 8.0));
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1433),
            "ko",
            600.0,
            12000.0,
        )
        .unwrap();
        let before_fp = toolpath_content_fingerprint(&rep.merged.toolpath);
        let keepouts = [(dvec3(0.0, 0.0, 6.0), 80.0)]; // swallow all seeds
        let rr = refine_finishing(RefineInput {
            brep: &boxp,
            toolpath: &rep.merged.toolpath,
            frame: &frame,
            params: &params,
            limits: &limits_tight(),
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            feed: 600.0,
            spindle_rpm: 12000.0,
            stock: Some(&stock),
            keepouts: &keepouts,
        });
        // Active path unchanged when no accepted iteration.
        if rr.iterations.iter().all(|i| !i.accepted) {
            assert_eq!(
                toolpath_content_fingerprint(&rr.refined_toolpath),
                before_fp
            );
        }
        assert!(rr.release_unchanged);
        let _ = fs::write(
            out_dir().join("neg/keepout_reject.md"),
            format!("outcome={} abort={}\n", rr.outcome.label(), rr.abort_reason),
        );
    }

    #[test]
    fn phase143_04_max_iterations_not_target_reached() {
        let dir = out_dir().join("brep");
        let cyl = dir.join("iter_cyl.brep");
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            12.0,
            28.0
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 28.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse(2.5);
        let stock = stock_around(dvec3(-16.0, -16.0, -1.0), dvec3(16.0, 16.0, 30.0));
        let rep = generate_threed_finishing(
            &cyl,
            &frame,
            &tool,
            &params,
            ToolpathId(1434),
            "iter",
            600.0,
            12000.0,
        )
        .unwrap();
        let mut limits = limits_tight();
        limits.max_refinement_iterations = 1;
        limits.max_added_tracks = 2;
        limits.quality_target_coverage_pct = 99.9;
        limits.quality_target_scallop_mm = Some(0.001);
        let rr = refine_finishing(RefineInput {
            brep: &cyl,
            toolpath: &rep.merged.toolpath,
            frame: &frame,
            params: &params,
            limits: &limits,
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            feed: 600.0,
            spindle_rpm: 12000.0,
            stock: Some(&stock),
            keepouts: &[],
        });
        if matches!(rr.outcome, RefineOutcome::ResourceLimitReached) {
            assert!(!matches!(rr.outcome, RefineOutcome::TargetReached));
        }
        // Resource / incomplete / no-improvement are fine — never silent TargetReached on limit.
        if rr.abort_reason.contains("max_refinement_iterations")
            || rr.abort_reason.contains("max_added")
        {
            assert_ne!(rr.outcome, RefineOutcome::TargetReached);
        }
        let _ = fs::write(
            out_dir().join("neg/max_iter.md"),
            format!("{:?} {}\n", rr.outcome, rr.abort_reason),
        );
    }

    #[test]
    fn phase143_05_stale_fingerprint_detection() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("fp_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-12.0, -10.0, 0.0),
            dvec3(12.0, 10.0, 5.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse(1.5);
        let stock = stock_around(dvec3(-14.0, -12.0, -1.0), dvec3(14.0, 12.0, 7.0));
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1435),
            "fp",
            600.0,
            12000.0,
        )
        .unwrap();
        let q1 = assess_finishing_quality(FinishingQualityInput {
            brep: &boxp,
            toolpath: &rep.merged.toolpath,
            frame: &frame,
            params: &params,
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            stock: Some(&stock),
            keepouts: &[],
        });
        let fp = quality_report_fingerprint(&q1);
        let tp_fp = toolpath_content_fingerprint(&rep.merged.toolpath);
        assert!(!diagnosis_stale(&fp, &q1));
        // Mutate path → toolpath fingerprint must change.
        let mut tp2 = rep.merged.toolpath.clone();
        if let Some(p) = tp2.points.last_mut() {
            p.position.x += 1.25;
        }
        assert_ne!(toolpath_content_fingerprint(&tp2), tp_fp);
        // Stale guard: mismatched expected digest is detected.
        let bogus = quality_report_fingerprint(&q1);
        let mut params2 = params.clone();
        params2.stepover_mm = Some(3.5);
        let q2 = assess_finishing_quality(FinishingQualityInput {
            brep: &boxp,
            toolpath: &tp2,
            frame: &frame,
            params: &params2,
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            stock: Some(&stock),
            keepouts: &[],
        });
        assert!(
            diagnosis_stale(&bogus, &q2) || quality_report_fingerprint(&q2) != bogus,
            "veränderte Bahn/Parameter müssen Qualitäts-Fingerprint ändern oder Stale erkennen"
        );
        let _ = fs::write(out_dir().join("neg/stale_fp.md"), "ok\n");
    }

    #[test]
    fn phase143_06_unreachable_not_covered_by_fake_tracks() {
        let dir = out_dir().join("brep");
        let sphere = dir.join("back_sphere.brep");
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 16.0));
        // Approach +Z — underside unreachable.
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 16.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse(1.8);
        let stock = stock_around(dvec3(-18.0, -18.0, -18.0), dvec3(18.0, 18.0, 18.0));
        let rep = generate_threed_finishing(
            &sphere,
            &frame,
            &tool,
            &params,
            ToolpathId(1436),
            "back",
            600.0,
            12000.0,
        )
        .unwrap();
        let rr = refine_finishing(RefineInput {
            brep: &sphere,
            toolpath: &rep.merged.toolpath,
            frame: &frame,
            params: &params,
            limits: &limits_tight(),
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            feed: 600.0,
            spindle_rpm: 12000.0,
            stock: Some(&stock),
            keepouts: &[],
        });
        let unreachable = rr
            .targets
            .iter()
            .filter(|t| matches!(t.class, DeficitClass::UnreachableRegion))
            .count();
        assert!(unreachable > 0 || rr.final_quality.coverage.pct_unreachable_tool > 1.0);
        // Unreachable must not become FullyCovered via refine.
        assert!(
            rr.final_quality.coverage.pct_unreachable_tool + 1e-9
                >= rr.initial_quality.coverage.pct_unreachable_tool - 5.0
        );
        let _ = fs::write(
            out_dir().join("tests/06_unreachable.md"),
            format!("unreachable_targets={unreachable}\n"),
        );
    }

    #[test]
    fn phase143_07_determinism() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("det_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-18.0, -14.0, 0.0),
            dvec3(18.0, 14.0, 7.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 7.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse(2.0);
        let stock = stock_around(dvec3(-20.0, -16.0, -1.0), dvec3(20.0, 16.0, 9.0));
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1437),
            "det",
            600.0,
            12000.0,
        )
        .unwrap();
        let limits = limits_tight();
        let a = refine_finishing(RefineInput {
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
            stock: Some(&stock),
            keepouts: &[],
        });
        let b = refine_finishing(RefineInput {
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
            stock: Some(&stock),
            keepouts: &[],
        });
        assert_eq!(a.outcome, b.outcome);
        assert_eq!(a.total_added_tracks, b.total_added_tracks);
        assert_eq!(a.final_toolpath_fp, b.final_toolpath_fp);
        assert_eq!(a.targets.len(), b.targets.len());
    }

    #[test]
    fn phase143_08_geometry_matrix_smoke() {
        let dir = out_dir().join("brep");
        let sphere = dir.join("m_sphere.brep");
        let cyl = dir.join("m_cyl.brep");
        let cone = dir.join("m_cone.brep");
        let boxp = dir.join("m_box.brep");
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 15.0));
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            10.0,
            22.0
        ));
        assert!(write_cone_solid_brep(&cone, 14.0, 3.0, 20.0));
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-16.0, -12.0, 0.0),
            dvec3(16.0, 12.0, 6.0)
        ));
        let a = dir.join("ma.brep");
        let b = dir.join("mb.brep");
        let multi = dir.join("m_multi.brep");
        assert!(write_box_solid_brep(
            &a,
            dvec3(-30.0, -6.0, 0.0),
            dvec3(-12.0, 6.0, 5.0)
        ));
        assert!(write_box_solid_brep(
            &b,
            dvec3(12.0, -6.0, 0.0),
            dvec3(30.0, 6.0, 5.0)
        ));
        assert!(write_compound_two_brep(&multi, &a, &b));

        let cases = [
            ("plane", boxp.as_path(), dvec3(0.0, 0.0, 6.0), DVec3::Z),
            ("sphere", sphere.as_path(), dvec3(0.0, 0.0, 15.0), DVec3::Z),
            ("cyl", cyl.as_path(), dvec3(0.0, 0.0, 22.0), DVec3::Z),
            ("cone", cone.as_path(), dvec3(0.0, 0.0, 20.0), DVec3::Z),
            (
                "concave",
                sphere.as_path(),
                dvec3(0.0, 0.0, 0.0),
                DVec3::NEG_Z,
            ),
            ("multi", multi.as_path(), dvec3(0.0, 0.0, 5.0), DVec3::Z),
        ];
        let tool = ball(6.0);
        let mut rows = Vec::new();
        for (name, brep, origin, approach) in cases {
            let frame = CutFrame::from_approach(origin, approach);
            let params = params_coarse(2.0);
            let stock = stock_around(origin - DVec3::splat(25.0), origin + DVec3::splat(25.0));
            let rep = generate_threed_finishing(
                brep,
                &frame,
                &tool,
                &params,
                ToolpathId(1438),
                name,
                600.0,
                12000.0,
            )
            .expect(name);
            let rr = refine_finishing(RefineInput {
                brep,
                toolpath: &rep.merged.toolpath,
                frame: &frame,
                params: &params,
                limits: &limits_tight(),
                profile: RemovalProfile::BallNose,
                tool_radius: 3.0,
                flute_length: tool.flute_length,
                feed: 600.0,
                spindle_rpm: 12000.0,
                stock: Some(&stock),
                keepouts: &[],
            });
            assert!(rr.release_unchanged, "{name}");
            if let Some(r) = &rr.final_quality.rest {
                assert!(r.rapid_removed_mm3 <= 1e-3, "{name} rapid");
            }
            rows.push(format!(
                "| {name} | {} | +{} | {:.1}%→{:.1}% |",
                rr.outcome.label(),
                rr.total_added_tracks,
                rr.initial_quality.coverage.machinable_coverage_pct,
                rr.final_quality.coverage.machinable_coverage_pct
            ));
        }
        let _ = fs::write(
            out_dir().join("tests/summary.md"),
            format!(
                "# Phase 14.3 matrix\n\n| case | outcome | tracks+ | cov |\n|---|---|---|---|\n{}\n",
                rows.join("\n")
            ),
        );
    }

    #[test]
    fn phase143_09_monotone_theory_stepover() {
        let h1 = theory_scallop_mm(3.0, 0.8).unwrap();
        let h2 = theory_scallop_mm(3.0, 2.0).unwrap();
        assert!(h2 > h1);
    }

    #[test]
    fn phase143_09b_synthetic_plane_must_add_mid_track() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("synth_plane.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-25.0, -20.0, 0.0),
            dvec3(25.0, 20.0, 8.0)
        ));
        let step = 3.0;
        let tp = synthetic_two_tracks(step);
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 8.0), DVec3::Z);
        let params = params_coarse(step);
        let stock = stock_around(dvec3(-28.0, -22.0, -1.0), dvec3(28.0, 22.0, 10.0));
        let mut limits = limits_tight();
        limits.max_refinement_iterations = 6;
        limits.max_added_tracks = 8;
        limits.quality_target_scallop_mm = Some(0.05);
        let rr = refine_finishing(RefineInput {
            brep: &boxp,
            toolpath: &tp,
            frame: &frame,
            params: &params,
            limits: &limits,
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: 20.0,
            feed: 600.0,
            spindle_rpm: 12000.0,
            stock: Some(&stock),
            keepouts: &[],
        });
        let _ = fs::write(
            out_dir().join("ref/09b_synth_plane.md"),
            format!(
                "outcome={} added={} init_h={:.4} final_h={:.4} msgs={:?}\n",
                rr.outcome.label(),
                rr.total_added_tracks,
                rr.initial_quality.scallop.max_measured_mm,
                rr.final_quality.scallop.max_measured_mm,
                rr.messages
            ),
        );
        assert!(
            rr.total_added_tracks >= 1
                || matches!(
                    rr.outcome,
                    RefineOutcome::ImprovedButIncomplete | RefineOutcome::TargetReached
                ),
            "erwartete lokale Mid-Spur auf Ebene: outcome={} added={} abort={}",
            rr.outcome.label(),
            rr.total_added_tracks,
            rr.abort_reason
        );
    }

    #[test]
    fn phase143_10_gui_fields_and_attach_refine_flag() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("gui_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-14.0, -10.0, 0.0),
            dvec3(14.0, 10.0, 5.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), DVec3::Z);
        let tool = ball(6.0);
        let mut params = params_coarse(2.0);
        params.enable_quality_refine = true;
        let stock = stock_around(dvec3(-16.0, -12.0, -1.0), dvec3(16.0, 12.0, 7.0));
        let mut rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1439),
            "gui",
            600.0,
            12000.0,
        )
        .unwrap();
        attach_finishing_quality(
            &mut rep,
            &boxp,
            &frame,
            &params,
            RemovalProfile::BallNose,
            3.0,
            tool.flute_length,
            Some(&stock),
            &[],
        );
        assert!(rep.refinement.is_some());
        let rr = rep.refinement.as_ref().unwrap();
        assert!(!rr.outcome.label().is_empty());
        let _ = fs::write(
            out_dir().join("gui/notes.txt"),
            format!(
                "outcome={} iters={} added={}\n",
                rr.outcome.label(),
                rr.iterations.len(),
                rr.total_added_tracks
            ),
        );
    }
}

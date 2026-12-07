//! Phase 14.20 — error-region-guided adaptive BallNose candidate generation.

#[cfg(test)]
mod phase1420 {
    use crate::cad::occt_cyl::{
        write_box_solid_brep, write_box_with_cyl_hole_brep, write_compound_two_brep,
        write_cylinder_solid_brep, write_planar_bspline_face_brep, write_sphere_solid_brep,
        write_torus_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::threed_finishing::ThreeDFinishingParams;
    use crate::cam::threed_finishing::refine::{
        ADAPTIVE_PATH_VERSION, AdaptivePathMode, ERROR_REGION_GUIDE_VERSION, ErrorAreaBreakdown,
        ParetoMetricStatus, RefinementLimits, analyze_error_regions, breakdown_with_map,
        compare_metric_pareto, evaluate_candidate_multidim, plan_adaptive_ballnose_path,
    };
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::scene::object_id::{ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::collections::HashSet;
    use std::fs;
    use std::path::PathBuf;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_20");
        for sub in [
            "audit",
            "compare",
            "geometry",
            "metrics",
            "regions",
            "candidates",
            "tests",
            "adversarial",
            "perf",
            "fixtures",
            "regression",
            "dist",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn ball(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(820), "Ball1420", d);
        t.kind = ToolKind::BallMill;
        t.flute_length = d.max(20.0);
        t.overall_length = 60.0;
        t
    }

    fn params_coarse() -> ThreeDFinishingParams {
        let mut p = ThreeDFinishingParams::default();
        p.stepover_mm = Some(2.5);
        p.scallop_mm = Some(0.08);
        p.max_segment_mm = 2.0;
        p.classify_uv_frac = 0.18;
        p.enable_quality_refine = false;
        p.enable_surface_domain = false;
        p
    }

    fn grow_ok(before: f64, after: f64, abs_tol: f64, rel: f64) -> bool {
        after <= before * (1.0 + rel) + abs_tol
    }

    fn row(geom: &str, r: &crate::cam::threed_finishing::refine::AdaptivePathResult) -> String {
        let m = &r.metrics;
        let bd = &r.breakdown;
        format!(
            "| {geom} | {} | {} | {:.4} | {:.4} | {:.4} | {:.2} | {:.2} | {:.2} | {} | {}/{} | {} |\n",
            m.mode,
            m.n_feed_segments,
            m.mean_error_mm,
            m.rms_error_mm,
            m.max_error_mm,
            m.error_area_mm2,
            m.uncertain_area_mm2,
            bd.coverage_gap_area_mm2,
            m.candidates_proposed,
            m.candidates_accepted,
            m.candidates_rejected,
            bd.n_error_regions,
        )
    }

    #[test]
    fn phase1420_01_region_analysis_and_identity() {
        let dir = out_dir().join("fixtures");
        let sph = dir.join("sphere_regions.brep");
        assert!(write_sphere_solid_brep(&sph, dvec3(0.0, 0.0, 0.0), 16.0));
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse();
        let limits = RefinementLimits::default();

        let b = plan_adaptive_ballnose_path(
            &sph,
            &frame,
            &tool,
            &params,
            AdaptivePathMode::BrepAdaptiveB,
            ToolpathId(1),
            "sphere_b",
            800.0,
            12_000.0,
            &limits,
            &[],
        )
        .expect("plan B");
        let (map, _) = breakdown_with_map(&b.quality);
        let analysis = analyze_error_regions(
            &map,
            &b.toolpath,
            &frame,
            tool.diameter * 0.5,
            params.max_segment_mm,
            Some(&sph),
        );

        // Unique region identities.
        let mut ids = HashSet::new();
        for r in &analysis.regions {
            assert!(
                ids.insert(r.identity.region_id),
                "region_id must be unique: {}",
                r.identity.region_id
            );
            assert!(!r.identity.class.is_empty());
        }

        // Face-aware: distinct faces must not share a single merged identity when both known.
        let face_pairs: Vec<_> = analysis
            .regions
            .iter()
            .filter(|r| r.identity.face_index >= 0)
            .map(|r| (r.identity.region_id, r.identity.face_index))
            .collect();
        for (i, (ida, fa)) in face_pairs.iter().enumerate() {
            for (idb, fb) in face_pairs.iter().skip(i + 1) {
                if fa != fb {
                    assert_ne!(ida, idb, "different faces must not share region_id");
                }
            }
        }

        let json = serde_json::to_string_pretty(&analysis).unwrap_or_default();
        let _ = fs::write(out_dir().join("regions/sphere_analysis.json"), &json);
        let mut md = String::from("# Error region analysis (sphere B baseline)\n\n");
        md.push_str(&format!(
            "version={} scallop={} gap={} unc={} eligible={} ms={:.1}\n\n",
            analysis.version,
            analysis.n_scallop_regions,
            analysis.n_coverage_gap_regions,
            analysis.n_uncertain_regions,
            analysis.n_refine_eligible,
            analysis.analyze_ms
        ));
        md.push_str(
            "| id | face | class | area | mean | rms | max | track_d | prio | reachable |\n\
             |---|---|---|---|---|---|---|---|---|---|\n",
        );
        for r in &analysis.regions {
            md.push_str(&format!(
                "| {} | {} | {} | {:.2} | {:.4} | {:.4} | {:.4} | {:.2} | {:.2} | {} |\n",
                r.identity.region_id,
                r.identity.face_index,
                r.identity.class,
                r.area_mm2,
                r.mean_error_mm,
                r.rms_error_mm,
                r.max_error_mm,
                r.nearest_track_dist_mm,
                r.priority_score,
                r.reachable,
            ));
        }
        let _ = fs::write(out_dir().join("regions/sphere_analysis.md"), &md);
        assert_eq!(analysis.version, ERROR_REGION_GUIDE_VERSION);
    }

    #[test]
    fn phase1420_02_abcd_d2_plane_sphere_compare() {
        let dir = out_dir().join("fixtures");
        let plane = dir.join("plane.brep");
        let sph = dir.join("sphere.brep");
        assert!(write_box_solid_brep(
            &plane,
            dvec3(-25.0, -25.0, -2.0),
            dvec3(25.0, 25.0, 0.0)
        ));
        assert!(write_sphere_solid_brep(&sph, dvec3(0.0, 0.0, 0.0), 16.0));

        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse();
        let limits = RefinementLimits::default();

        let mut table = String::from(
            "# A/B/C/D/D2 compare\n\n\
             | Geom | Mode | segs | mean | rms | max | err_area | unc | cov_gap | proposed | +/− | regions |\n\
             |---|---|---|---|---|---|---|---|---|---|---|---|\n",
        );

        let modes = [
            AdaptivePathMode::BaselineA,
            AdaptivePathMode::BrepAdaptiveB,
            AdaptivePathMode::BrepAdaptiveEnvelopeC,
            AdaptivePathMode::ErrorAreaConformantD,
            AdaptivePathMode::ErrorRegionGuidedD,
        ];

        let mut sph_rows = Vec::new();
        let mut plane_d2 = None;
        for (geom, path) in [("plane", &plane), ("sphere", &sph)] {
            for (mi, mode) in modes.iter().enumerate() {
                let r = plan_adaptive_ballnose_path(
                    path,
                    &frame,
                    &tool,
                    &params,
                    *mode,
                    ToolpathId(14200 + mi as u64),
                    &format!("{geom}_{}", mode.label()),
                    800.0,
                    12_000.0,
                    &limits,
                    &[],
                )
                .expect("plan");
                // ErrorArea ≡ scallop breakdown.
                assert!(
                    (r.metrics.error_area_mm2 - r.breakdown.scallop_error_area_mm2).abs() < 1e-6
                        || (!r.metrics.error_area_mm2.is_finite()
                            && !r.breakdown.scallop_error_area_mm2.is_finite())
                );
                table.push_str(&row(geom, &r));
                if geom == "sphere" {
                    sph_rows.push((*mode, r));
                } else if matches!(mode, AdaptivePathMode::ErrorRegionGuidedD) {
                    plane_d2 = Some(r);
                }
            }
        }

        assert_eq!(sph_rows.len(), 5);
        let d = &sph_rows[3].1;
        let d2 = &sph_rows[4].1;

        // D2 prognoses never authoritative.
        for p in &d2.candidate_prognoses {
            assert!(!p.authoritative);
        }

        // D2 must use ErrorArea gate (notes).
        let d2_notes = d2.metrics.notes.join(" ");
        assert!(
            d2_notes.contains("ErrorArea-conformant")
                || d2_notes.contains("NoImprovement")
                || d2_notes.contains("error-region-guided"),
            "D2 must document gate: {d2_notes}"
        );

        // If D2 accepts, ErrorArea must not freely grow vs B beyond gate.
        let b = &sph_rows[1].1;
        if d2.metrics.candidates_accepted > 0 {
            assert!(
                grow_ok(
                    b.metrics.error_area_mm2,
                    d2.metrics.error_area_mm2,
                    1e-3,
                    0.05
                ),
                "D2 accepted but ErrorArea grew beyond gate vs B"
            );
        }

        // Regional assignment for proposed candidates when analysis present.
        if let Some(an) = &d2.error_region_analysis {
            let _ = fs::write(
                out_dir().join("regions/sphere_d2_analysis.json"),
                serde_json::to_string_pretty(an).unwrap_or_default(),
            );
        }
        let cand_md = format!(
            "# Sphere D2 candidates\n\nproposed={} accepted={} rejected={}\n\
             prognoses={}\nnotes={:?}\npareto={:?}\n",
            d2.metrics.candidates_proposed,
            d2.metrics.candidates_accepted,
            d2.metrics.candidates_rejected,
            d2.candidate_prognoses.len(),
            d2.metrics.notes,
            d2.metrics.pareto_accept_notes,
        );
        let _ = fs::write(out_dir().join("candidates/sphere_d2.md"), &cand_md);

        let mut compare = table.clone();
        compare.push_str("\n## Sphere D vs D2\n\n");
        compare.push_str(&format!(
            "| Mode | mean | err_area | unc | proposed | +/− |\n|---|---|---|---|---|---|\n\
             | D | {:.4} | {:.2} | {:.2} | {} | {}/{} |\n\
             | D2 | {:.4} | {:.2} | {:.2} | {} | {}/{} |\n",
            d.metrics.mean_error_mm,
            d.metrics.error_area_mm2,
            d.metrics.uncertain_area_mm2,
            d.metrics.candidates_proposed,
            d.metrics.candidates_accepted,
            d.metrics.candidates_rejected,
            d2.metrics.mean_error_mm,
            d2.metrics.error_area_mm2,
            d2.metrics.uncertain_area_mm2,
            d2.metrics.candidates_proposed,
            d2.metrics.candidates_accepted,
            d2.metrics.candidates_rejected,
        ));
        if let Some(p) = &plane_d2 {
            compare.push_str(&format!(
                "\n## Plane D2 control\n\nmean={:.4} err_area={:.2} proposed={} +/−={}/{}\n",
                p.metrics.mean_error_mm,
                p.metrics.error_area_mm2,
                p.metrics.candidates_proposed,
                p.metrics.candidates_accepted,
                p.metrics.candidates_rejected,
            ));
        }
        let _ = fs::write(out_dir().join("compare/abcd_d2.md"), &compare);
        let _ = fs::write(out_dir().join("metrics/sphere_modes.md"), &table);
        let _ = ADAPTIVE_PATH_VERSION;
    }

    #[test]
    fn phase1420_03_geometry_matrix_d2() {
        let dir = out_dir().join("fixtures");
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse();
        let limits = RefinementLimits::default();

        let cyl = dir.join("cyl.brep");
        let hole = dir.join("hole.brep");
        let torus = dir.join("torus.brep");
        let nurbs = dir.join("nurbs.brep");
        let a = dir.join("ms_a.brep");
        let b = dir.join("ms_b.brep");
        let multi = dir.join("multi.brep");
        let sphere = dir.join("sphere_mx.brep");
        let plane = dir.join("plane_mx.brep");
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, -8.0),
            DVec3::Z,
            10.0,
            16.0
        ));
        assert!(write_box_with_cyl_hole_brep(
            &hole,
            dvec3(-18.0, -18.0, 0.0),
            dvec3(18.0, 18.0, 12.0),
            6.0
        ));
        assert!(write_torus_solid_brep(
            &torus,
            dvec3(0.0, 0.0, 0.0),
            14.0,
            4.0
        ));
        assert!(write_planar_bspline_face_brep(&nurbs, 40.0, 24.0, 0));
        assert!(write_sphere_solid_brep(&a, dvec3(-20.0, 0.0, 0.0), 7.0));
        assert!(write_sphere_solid_brep(&b, dvec3(20.0, 0.0, 0.0), 7.0));
        assert!(write_compound_two_brep(&multi, &a, &b));
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 16.0));
        assert!(write_box_solid_brep(
            &plane,
            dvec3(-25.0, -25.0, -2.0),
            dvec3(25.0, 25.0, 0.0)
        ));

        let mut rows = String::from(
            "# Geometry matrix (mode D2)\n\n\
             | Geom | status | mean | err_area | unc | proposed | +/− | notes |\n\
             |---|---|---|---|---|---|---|---|\n",
        );
        for (name, path) in [
            ("sphere", &sphere),
            ("plane", &plane),
            ("cylinder", &cyl),
            ("bore", &hole),
            ("torus", &torus),
            ("nurbs_shell", &nurbs),
            ("multi_solid", &multi),
        ] {
            match plan_adaptive_ballnose_path(
                path,
                &frame,
                &tool,
                &params,
                AdaptivePathMode::ErrorRegionGuidedD,
                ToolpathId(300),
                name,
                800.0,
                12_000.0,
                &limits,
                &[],
            ) {
                Ok(r) => {
                    rows.push_str(&format!(
                        "| {name} | ok | {:.4} | {:.2} | {:.2} | {} | {}/{} | {} |\n",
                        r.metrics.mean_error_mm,
                        r.metrics.error_area_mm2,
                        r.metrics.uncertain_area_mm2,
                        r.metrics.candidates_proposed,
                        r.metrics.candidates_accepted,
                        r.metrics.candidates_rejected,
                        r.metrics.surface_norm_status,
                    ));
                }
                Err(e) => {
                    rows.push_str(&format!(
                        "| {name} | fail-closed | — | — | — | — | — | {e} |\n"
                    ));
                }
            }
        }

        // Keep-out / flute < R
        let sph = dir.join("sphere_ko.brep");
        assert!(write_sphere_solid_brep(&sph, dvec3(0.0, 0.0, 0.0), 16.0));
        let ko = vec![(dvec3(0.0, 0.0, 16.0), 8.0)];
        let r_ko = plan_adaptive_ballnose_path(
            &sph,
            &frame,
            &tool,
            &params,
            AdaptivePathMode::ErrorRegionGuidedD,
            ToolpathId(301),
            "sphere_ko",
            800.0,
            12_000.0,
            &limits,
            &ko,
        );
        assert!(r_ko.is_ok());
        rows.push_str(&format!(
            "| sphere_keepout | ok | proposed={} rej={} |\n",
            r_ko.as_ref().unwrap().metrics.candidates_proposed,
            r_ko.as_ref().unwrap().metrics.candidates_rejected
        ));

        let mut bad = ball(6.0);
        bad.flute_length = 1.0;
        let err = plan_adaptive_ballnose_path(
            &sph,
            &frame,
            &bad,
            &params,
            AdaptivePathMode::ErrorRegionGuidedD,
            ToolpathId(302),
            "bad_flute",
            800.0,
            12_000.0,
            &limits,
            &[],
        );
        assert!(err.is_err());
        rows.push_str(&format!(
            "| flute_lt_R | Unsupported | {} |\n",
            err.unwrap_err()
        ));

        let _ = fs::write(out_dir().join("geometry/matrix.md"), &rows);
    }

    #[test]
    fn phase1420_04_accept_reject_invariants() {
        let dir = out_dir().join("fixtures");
        let sph = dir.join("sphere_reject.brep");
        assert!(write_sphere_solid_brep(&sph, dvec3(0.0, 0.0, 0.0), 16.0));
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse();
        let limits = RefinementLimits {
            max_added_tracks: 2,
            ..RefinementLimits::default()
        };

        let before = plan_adaptive_ballnose_path(
            &sph,
            &frame,
            &tool,
            &params,
            AdaptivePathMode::BrepAdaptiveB,
            ToolpathId(1),
            "before",
            800.0,
            12_000.0,
            &limits,
            &[],
        )
        .unwrap();
        let d2 = plan_adaptive_ballnose_path(
            &sph,
            &frame,
            &tool,
            &params,
            AdaptivePathMode::ErrorRegionGuidedD,
            ToolpathId(2),
            "d2",
            800.0,
            12_000.0,
            &limits,
            &[],
        )
        .unwrap();

        // NoImprovement → same base planning density as B (D2 starts from B-like parallel).
        if d2.metrics.candidates_accepted == 0 {
            assert_eq!(
                before.toolpath.points.len(),
                d2.toolpath.points.len(),
                "reject/NoImprovement must not mutate vs B base"
            );
        }
        if d2.metrics.candidates_rejected > 0 {
            let joined = d2.metrics.pareto_accept_notes.join(" ");
            assert!(
                joined.contains("REJECT") || d2.metrics.notes.iter().any(|n| n.contains("REJECT")),
                "rejects must be documented"
            );
        }

        // Prognosis vs measured: if accepted, document both.
        let mut cmp = String::from("# Prognosis vs measured (diagnostic)\n\n");
        for p in &d2.candidate_prognoses {
            cmp.push_str(&format!(
                "- cand[{}] expect_area≈{:.2} mean_delta≈{:.4} auth={} regions={:?}\n",
                p.candidate_index,
                p.expected_affected_error_area_mm2,
                p.expected_local_mean_delta_mm,
                p.authoritative,
                p.assigned_region_ids
            ));
        }
        cmp.push_str(&format!(
            "\nmeasured D2: mean={:.4} err_area={:.2} accepted={}\n",
            d2.metrics.mean_error_mm, d2.metrics.error_area_mm2, d2.metrics.candidates_accepted
        ));
        let _ = fs::write(out_dir().join("compare/prognosis_vs_measured.md"), &cmp);
        let _ = fs::write(
            out_dir().join("tests/reject_no_mutation.md"),
            format!(
                "B points={} D2 points={} cand+={} cand-={} proposed={}\n",
                before.toolpath.points.len(),
                d2.toolpath.points.len(),
                d2.metrics.candidates_accepted,
                d2.metrics.candidates_rejected,
                d2.metrics.candidates_proposed,
            ),
        );

        // Determinism: second run identical counts.
        let d2b = plan_adaptive_ballnose_path(
            &sph,
            &frame,
            &tool,
            &params,
            AdaptivePathMode::ErrorRegionGuidedD,
            ToolpathId(3),
            "d2b",
            800.0,
            12_000.0,
            &limits,
            &[],
        )
        .unwrap();
        assert_eq!(
            d2.metrics.candidates_proposed,
            d2b.metrics.candidates_proposed
        );
        assert_eq!(
            d2.metrics.candidates_accepted,
            d2b.metrics.candidates_accepted
        );
        assert!(
            (d2.metrics.error_area_mm2 - d2b.metrics.error_area_mm2).abs() < 1e-6
                || (!d2.metrics.error_area_mm2.is_finite()
                    && !d2b.metrics.error_area_mm2.is_finite())
        );
        let _ = fs::write(
            out_dir().join("tests/determinism.md"),
            format!(
                "run1 proposed={} +={} area={:.4}\nrun2 proposed={} +={} area={:.4}\n",
                d2.metrics.candidates_proposed,
                d2.metrics.candidates_accepted,
                d2.metrics.error_area_mm2,
                d2b.metrics.candidates_proposed,
                d2b.metrics.candidates_accepted,
                d2b.metrics.error_area_mm2,
            ),
        );
    }

    #[test]
    fn phase1420_05_adversarial_and_pareto() {
        let dir = out_dir().join("fixtures");
        let sph = dir.join("sphere_adv.brep");
        assert!(write_sphere_solid_brep(&sph, dvec3(0.0, 0.0, 0.0), 16.0));
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse();
        let limits = RefinementLimits::default();

        let b = plan_adaptive_ballnose_path(
            &sph,
            &frame,
            &tool,
            &params,
            AdaptivePathMode::BrepAdaptiveB,
            ToolpathId(1),
            "b",
            800.0,
            12_000.0,
            &limits,
            &[],
        )
        .unwrap();
        let c = plan_adaptive_ballnose_path(
            &sph,
            &frame,
            &tool,
            &params,
            AdaptivePathMode::BrepAdaptiveEnvelopeC,
            ToolpathId(2),
            "c",
            800.0,
            12_000.0,
            &limits,
            &[],
        )
        .unwrap();

        let (_mb, _mc, pareto, _reg) = evaluate_candidate_multidim(
            &b.quality,
            &c.quality,
            Some(&b.envelope),
            Some(&c.envelope),
        );

        let mut adv = String::from("# Adversarial Phase 14.20\n\n");
        adv.push_str(&format!(
            "## Mean↓ ErrorArea↑ (B→C)\n\nB mean={:.4} area={:.2}\nC mean={:.4} area={:.2}\n\
             pareto.accept={} reason={}\n",
            b.metrics.mean_error_mm,
            b.metrics.error_area_mm2,
            c.metrics.mean_error_mm,
            c.metrics.error_area_mm2,
            pareto.accept_candidate,
            pareto.reject_reason,
        ));
        if !grow_ok(
            b.metrics.error_area_mm2,
            c.metrics.error_area_mm2,
            1e-3,
            0.05,
        ) {
            assert!(!pareto.accept_candidate);
            assert!(
                pareto.reject_reason.contains("ErrorArea")
                    || matches!(pareto.error_area, ParetoMetricStatus::Regressed)
            );
        }

        // Synthetic Mean↓ + ErrorArea↑ must reject.
        let mut fake = c.breakdown.clone();
        fake.scallop_error_area_mm2 = b.breakdown.scallop_error_area_mm2 * 1.20 + 2.0;
        fake.mean_error_mm = b.breakdown.mean_error_mm * 0.5;
        let syn = compare_metric_pareto(
            &b.quality,
            &c.quality,
            &b.breakdown,
            &fake,
            Some(&b.envelope),
            Some(&c.envelope),
            None,
        );
        assert!(!syn.accept_candidate);
        adv.push_str(&format!(
            "\nsynthetic Mean↓+ErrorArea↑ accept={} reason={}\n",
            syn.accept_candidate, syn.reject_reason
        ));

        // Overlapping / multi-region documentation from D2 analysis.
        let d2 = plan_adaptive_ballnose_path(
            &sph,
            &frame,
            &tool,
            &params,
            AdaptivePathMode::ErrorRegionGuidedD,
            ToolpathId(3),
            "d2",
            800.0,
            12_000.0,
            &limits,
            &[],
        )
        .unwrap();
        if let Some(an) = &d2.error_region_analysis {
            let high_intensity = an
                .regions
                .iter()
                .filter(|r| r.identity.class == "MachinableScallopError" && r.max_error_mm > 0.2)
                .count();
            let large_mild = an
                .regions
                .iter()
                .filter(|r| {
                    r.identity.class == "MachinableScallopError"
                        && r.area_mm2 > 50.0
                        && r.mean_error_mm < 0.15
                })
                .count();
            adv.push_str(&format!(
                "\n## Region intensity classes (heuristic)\n\n\
                 high_intensity_smallish≈{high_intensity}\nlarge_mild≈{large_mild}\n\
                 n_regions={}\n",
                an.regions.len()
            ));
        }
        adv.push_str(&format!(
            "\nD2 proposed={} accepted={} rejected={}\n",
            d2.metrics.candidates_proposed,
            d2.metrics.candidates_accepted,
            d2.metrics.candidates_rejected
        ));
        let _ = fs::write(out_dir().join("adversarial/cases.md"), &adv);

        let _ = ErrorAreaBreakdown::default();
        let _ = fs::write(
            out_dir().join("audit/contracts.md"),
            format!(
                "# Phase 14.20 contracts\n\n\
                 - quality authority: quality.surface_norm.v2\n\
                 - adaptive: {ADAPTIVE_PATH_VERSION}\n\
                 - guide: {ERROR_REGION_GUIDE_VERSION}\n\
                 - Accept gate: evaluate_candidate_multidim (14.19) unchanged\n\
                 - Prognosis: diagnostic only (authoritative=false)\n\
                 - Mode D (envelope) preserved as ErrorAreaConformantD\n\
                 - Mode D2: ErrorRegionGuidedD\n\
                 - Occupancy / ExportSafety / 3-axis: unchanged\n"
            ),
        );
    }
}

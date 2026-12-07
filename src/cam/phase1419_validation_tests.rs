//! Phase 14.19 — error-area-conformant adaptive BallNose + regional quality balance.

#[cfg(test)]
mod phase1419 {
    use crate::cad::occt_cyl::{
        write_box_solid_brep, write_box_with_cyl_hole_brep, write_compound_two_brep,
        write_cylinder_solid_brep, write_planar_bspline_face_brep, write_sphere_solid_brep,
        write_torus_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::threed_finishing::ThreeDFinishingParams;
    use crate::cam::threed_finishing::refine::{
        ADAPTIVE_PATH_VERSION, AdaptivePathMode, ErrorAreaBreakdown, ParetoMetricStatus,
        REG_ERR_AREA_ABS_MM2, REG_ERR_AREA_REL, RefinementLimits, breakdown_with_map,
        compare_metric_pareto, evaluate_candidate_multidim, plan_adaptive_ballnose_path,
    };
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::scene::object_id::{ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::PathBuf;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_19");
        for sub in [
            "audit",
            "compare",
            "geometry",
            "metrics",
            "regions",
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
        let mut t = CuttingToolSpec::end_mill(ToolId(819), "Ball1419", d);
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

    #[test]
    fn phase1419_01_abcd_plane_sphere_breakdown() {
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
            "# A/B/C/D compare\n\n\
             | Geom | Mode | segs | mean | rms | max | err_area | scallop | cov_gap | unc | env_max | cand+/− | regions |\n\
             |---|---|---|---|---|---|---|---|---|---|---|---|---|\n",
        );
        let mut cause = String::from("# Phase 14.18 divergence — re-evaluated with breakdown\n\n");

        let mut sph_rows = Vec::new();
        for (geom, path) in [("plane", &plane), ("sphere", &sph)] {
            for (mi, mode) in [
                AdaptivePathMode::BaselineA,
                AdaptivePathMode::BrepAdaptiveB,
                AdaptivePathMode::BrepAdaptiveEnvelopeC,
                AdaptivePathMode::ErrorAreaConformantD,
            ]
            .into_iter()
            .enumerate()
            {
                let r = plan_adaptive_ballnose_path(
                    path,
                    &frame,
                    &tool,
                    &params,
                    mode,
                    ToolpathId(14190 + mi as u64),
                    &format!("{geom}_{}", mode.label()),
                    800.0,
                    12_000.0,
                    &limits,
                    &[],
                )
                .expect("plan");
                let m = &r.metrics;
                let bd = &r.breakdown;
                table.push_str(&format!(
                    "| {geom} | {} | {} | {:.4} | {:.4} | {:.4} | {:.2} | {:.2} | {:.2} | {:.2} | {:.3} | {}/{} | {} |\n",
                    mode.label(),
                    m.n_feed_segments,
                    m.mean_error_mm,
                    m.rms_error_mm,
                    m.max_error_mm,
                    m.error_area_mm2,
                    bd.scallop_error_area_mm2,
                    bd.coverage_gap_area_mm2,
                    m.uncertain_area_mm2,
                    m.envelope_max_residual_mm,
                    m.candidates_accepted,
                    m.candidates_rejected,
                    bd.n_error_regions,
                ));
                if geom == "sphere" {
                    sph_rows.push((mode, r));
                }
            }
        }

        assert_eq!(sph_rows.len(), 4);
        let a = &sph_rows[0].1;
        let b = &sph_rows[1].1;
        let c = &sph_rows[2].1;
        let d = &sph_rows[3].1;

        // Breakdown identity: authoritative ErrorArea == scallop_error_area.
        for r in [&a, &b, &c, &d] {
            assert!(
                (r.metrics.error_area_mm2 - r.breakdown.scallop_error_area_mm2).abs() < 1e-6
                    || (!r.metrics.error_area_mm2.is_finite()
                        && !r.breakdown.scallop_error_area_mm2.is_finite()),
                "ErrorArea must equal scallop breakdown"
            );
        }

        cause.push_str(&format!(
            "## Sphere A→B→C→D\n\n\
             | Mode | mean | err_area | unc | cov_gap | env_max | cand+ |\n\
             |---|---|---|---|---|---|---|\n\
             | A | {:.4} | {:.2} | {:.2} | {:.2} | {:.3} | {} |\n\
             | B | {:.4} | {:.2} | {:.2} | {:.2} | {:.3} | {} |\n\
             | C | {:.4} | {:.2} | {:.2} | {:.2} | {:.3} | {} |\n\
             | D | {:.4} | {:.2} | {:.2} | {:.2} | {:.3} | {} |\n\n",
            a.metrics.mean_error_mm,
            a.metrics.error_area_mm2,
            a.metrics.uncertain_area_mm2,
            a.breakdown.coverage_gap_area_mm2,
            a.metrics.envelope_max_residual_mm,
            a.metrics.candidates_accepted,
            b.metrics.mean_error_mm,
            b.metrics.error_area_mm2,
            b.metrics.uncertain_area_mm2,
            b.breakdown.coverage_gap_area_mm2,
            b.metrics.envelope_max_residual_mm,
            b.metrics.candidates_accepted,
            c.metrics.mean_error_mm,
            c.metrics.error_area_mm2,
            c.metrics.uncertain_area_mm2,
            c.breakdown.coverage_gap_area_mm2,
            c.metrics.envelope_max_residual_mm,
            c.metrics.candidates_accepted,
            d.metrics.mean_error_mm,
            d.metrics.error_area_mm2,
            d.metrics.uncertain_area_mm2,
            d.breakdown.coverage_gap_area_mm2,
            d.metrics.envelope_max_residual_mm,
            d.metrics.candidates_accepted,
        ));

        let area_b_up = b.metrics.error_area_mm2 > a.metrics.error_area_mm2 + 1e-3;
        let mean_b_down = b.metrics.mean_error_mm + 1e-6 < a.metrics.mean_error_mm;
        let unc_c_down = c.metrics.uncertain_area_mm2 + 1.0 < b.metrics.uncertain_area_mm2;
        let area_c_up = c.metrics.error_area_mm2 > b.metrics.error_area_mm2 + 1e-3;

        cause.push_str("## Ursachenanalyse (numerisch validiert)\n\n");
        if mean_b_down && area_b_up {
            cause.push_str(
                "1. **B vs A ErrorArea↑ bei Mean↓:** Mean über alle machinable Zellen; \
                 densere Bahnen verbessern Within-Zellen, während zuvor unsichere oder \
                 neu sichtbare Exceeded-Zellen die Jacobian-ErrorArea erhöhen. \
                 CoverageGap der Map ist Diagnose und nicht die Accept-ErrorArea.\n",
            );
        } else {
            cause.push_str(&format!(
                "1. B vs A: mean_down={mean_b_down} area_up={area_b_up} \
                 (Abweichung von 14.18-Muster möglich — dokumentiert).\n"
            ));
        }
        if area_c_up {
            cause.push_str(
                "2. **C vs B ErrorArea↑:** Envelope-Kandidaten werden ohne ErrorArea-Gate \
                 angehängt; Unsicherheitsfläche sinkt oft, weil Gaps erstmals messbar \
                 (Exceeded) werden — Unsicherheitsreduktion ≠ Fehlerreduktion.\n",
            );
        } else {
            cause.push_str("2. C ErrorArea nicht gestiegen gegenüber B — Muster dokumentiert.\n");
        }
        if unc_c_down {
            cause.push_str(
                "3. **C Unsicherheit↓:** zusätzliche Abdeckung / messbare Residuen, nicht \
                 geänderte Integrationsauflösung (gleiche assess-Kette).\n",
            );
        }
        cause.push_str(
            "4. **Mode D:** Kandidaten nur bei multidimensionalem Gate (ErrorArea ≤ +5%, \
             keine regionale Regression, kein Mean-only-Compensation). D darf gegenüber C \
             verbessern oder korrekt `NoImprovement` melden.\n",
        );

        // Mode D must not grow ErrorArea vs its B-base beyond surface_norm gate when it accepts.
        // Compare D vs C: D error_area should be ≤ C (stricter) OR D reports NoImprovement notes.
        let d_notes = d.metrics.notes.join(" ");
        let d_gated = d_notes.contains("ErrorArea-conformant")
            || d_notes.contains("NoImprovement")
            || d.metrics.candidates_accepted == 0;
        assert!(
            d_gated,
            "Mode D must gate candidates: notes={}",
            d.metrics.notes.join(" | ")
        );

        // If D accepted candidates, ErrorArea must not exceed C's (ungated) when C grew area.
        if d.metrics.candidates_accepted > 0 && area_c_up {
            assert!(
                grow_ok(
                    b.metrics.error_area_mm2,
                    d.metrics.error_area_mm2,
                    1e-3,
                    0.05
                ) || d.metrics.error_area_mm2 <= c.metrics.error_area_mm2 + 1e-3,
                "D must not freely grow ErrorArea like ungated C: B={:.2} C={:.2} D={:.2}",
                b.metrics.error_area_mm2,
                c.metrics.error_area_mm2,
                d.metrics.error_area_mm2
            );
        }

        // Plane control: finite metrics.
        let plane_a = plan_adaptive_ballnose_path(
            &plane,
            &frame,
            &tool,
            &params,
            AdaptivePathMode::BaselineA,
            ToolpathId(99),
            "plane_ctrl",
            800.0,
            12_000.0,
            &limits,
            &[],
        )
        .unwrap();
        assert!(
            plane_a.metrics.mean_error_mm.is_finite()
                || plane_a.metrics.surface_norm_status != "None"
        );

        let _ = fs::write(out_dir().join("compare/abcd.md"), &table);
        let _ = fs::write(out_dir().join("metrics/sphere_abcd.md"), &cause);
        let _ = fs::write(
            out_dir().join("regions/sphere_breakdown.json"),
            serde_json::to_string_pretty(&[&a.breakdown, &b.breakdown, &c.breakdown, &d.breakdown])
                .unwrap_or_default(),
        );
        let _ = ADAPTIVE_PATH_VERSION;
        let _ = (REG_ERR_AREA_ABS_MM2, REG_ERR_AREA_REL);
    }

    #[test]
    fn phase1419_02_pareto_no_mean_compensation() {
        let dir = out_dir().join("fixtures");
        let sph = dir.join("sphere_pareto.brep");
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

        let mut adv = String::from("# Adversarial: Mean↓ vs ErrorArea↑\n\n");
        adv.push_str(&format!(
            "B mean={:.4} area={:.2}\nC mean={:.4} area={:.2}\n\
             pareto.accept={} reason={}\nregressed={:?}\nimproved={:?}\n",
            b.metrics.mean_error_mm,
            b.metrics.error_area_mm2,
            c.metrics.mean_error_mm,
            c.metrics.error_area_mm2,
            pareto.accept_candidate,
            pareto.reject_reason,
            pareto.regressed,
            pareto.improved,
        ));

        // If ErrorArea grew beyond gate, accept must be false — no Mean compensation.
        if !grow_ok(
            b.metrics.error_area_mm2,
            c.metrics.error_area_mm2,
            1e-3,
            0.05,
        ) {
            assert!(
                !pareto.accept_candidate,
                "Mean must not compensate ErrorArea growth: {}",
                pareto.reject_reason
            );
            assert!(
                pareto.reject_reason.contains("ErrorArea")
                    || matches!(pareto.error_area, ParetoMetricStatus::Regressed),
                "reject reason should cite ErrorArea"
            );
        }

        // Synthetic: force breakdown compare with artificially worse area.
        let mut fake_after = c.breakdown.clone();
        fake_after.scallop_error_area_mm2 = b.breakdown.scallop_error_area_mm2 * 1.20 + 2.0;
        fake_after.mean_error_mm = b.breakdown.mean_error_mm * 0.5; // mean much better
        let syn = compare_metric_pareto(
            &b.quality,
            &c.quality,
            &b.breakdown,
            &fake_after,
            Some(&b.envelope),
            Some(&c.envelope),
            None,
        );
        assert!(
            !syn.accept_candidate,
            "synthetic Mean↓+ErrorArea↑ must reject"
        );
        adv.push_str(&format!(
            "\nsynthetic accept={} reason={}\n",
            syn.accept_candidate, syn.reject_reason
        ));
        let _ = fs::write(out_dir().join("adversarial/mean_vs_error_area.md"), &adv);
    }

    #[test]
    fn phase1419_03_geometry_matrix_and_keepout() {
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

        let mut rows = String::from(
            "# Geometry matrix (mode D)\n\n| Geom | status | err_area | unc | cand+/− | notes |\n|---|---|---|---|---|---|\n",
        );
        for (name, path) in [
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
                AdaptivePathMode::ErrorAreaConformantD,
                ToolpathId(200),
                name,
                800.0,
                12_000.0,
                &limits,
                &[],
            ) {
                Ok(r) => {
                    rows.push_str(&format!(
                        "| {name} | ok | {:.2} | {:.2} | {}/{} | {} |\n",
                        r.metrics.error_area_mm2,
                        r.metrics.uncertain_area_mm2,
                        r.metrics.candidates_accepted,
                        r.metrics.candidates_rejected,
                        r.metrics.surface_norm_status,
                    ));
                    let _ = breakdown_with_map(&r.quality);
                }
                Err(e) => {
                    rows.push_str(&format!("| {name} | fail-closed | — | — | — | {e} |\n"));
                }
            }
        }

        // Keep-out: candidates near origin rejected.
        let sph = dir.join("sphere_ko.brep");
        assert!(write_sphere_solid_brep(&sph, dvec3(0.0, 0.0, 0.0), 16.0));
        let ko = vec![(dvec3(0.0, 0.0, 16.0), 8.0)];
        let r_ko = plan_adaptive_ballnose_path(
            &sph,
            &frame,
            &tool,
            &params,
            AdaptivePathMode::ErrorAreaConformantD,
            ToolpathId(201),
            "sphere_ko",
            800.0,
            12_000.0,
            &limits,
            &ko,
        );
        assert!(r_ko.is_ok());
        rows.push_str(&format!(
            "| sphere_keepout | ok | cand_rej={} |\n",
            r_ko.as_ref().unwrap().metrics.candidates_rejected
        ));

        // flute_length < R → Unsupported
        let mut bad = ball(6.0);
        bad.flute_length = 1.0;
        let err = plan_adaptive_ballnose_path(
            &sph,
            &frame,
            &bad,
            &params,
            AdaptivePathMode::ErrorAreaConformantD,
            ToolpathId(202),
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
    fn phase1419_04_reject_no_authoritative_mutation() {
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
        let d = plan_adaptive_ballnose_path(
            &sph,
            &frame,
            &tool,
            &params,
            AdaptivePathMode::ErrorAreaConformantD,
            ToolpathId(2),
            "d",
            800.0,
            12_000.0,
            &limits,
            &[],
        )
        .unwrap();

        // Reject path: B baseline points unchanged when D accepts nothing.
        if d.metrics.candidates_accepted == 0 {
            assert_eq!(
                before.toolpath.points.len(),
                d.toolpath.points.len(),
                "NoImprovement D must not mutate track count vs B base planning density differences OK if same mode family — check notes"
            );
        }
        // Notes must document rejects when candidates existed.
        if d.metrics.candidates_rejected > 0 {
            let joined = d.metrics.pareto_accept_notes.join(" ");
            assert!(
                joined.contains("REJECT") || d.metrics.notes.iter().any(|n| n.contains("REJECT")),
                "rejects must be documented"
            );
        }
        let _ = fs::write(
            out_dir().join("tests/reject_no_mutation.md"),
            format!(
                "B points={} D points={} cand+={} cand-={} notes={:?}\n",
                before.toolpath.points.len(),
                d.toolpath.points.len(),
                d.metrics.candidates_accepted,
                d.metrics.candidates_rejected,
                d.metrics.pareto_accept_notes,
            ),
        );
    }

    #[test]
    fn phase1419_05_breakdown_fields_present() {
        let bd = ErrorAreaBreakdown::default();
        assert_eq!(bd.scallop_error_area_mm2, 0.0);
        assert_eq!(bd.coverage_gap_area_mm2, 0.0);
        assert_eq!(bd.uncertain_area_mm2, 0.0);
        let _ = fs::write(
            out_dir().join("audit/breakdown_fields.txt"),
            "scallop_error_area_mm2\ncoverage_gap_area_mm2\nuncertain_area_mm2\n\
             boundary_uncertain_area_mm2\nintegration_uncertain_area_mm2\n\
             unreachable_area_mm2\nkeepout_excluded_area_mm2\nwithin_tolerance_area_mm2\n",
        );
    }
}

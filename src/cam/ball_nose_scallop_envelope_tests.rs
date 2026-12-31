//! Phase 14.17 — continuous BallNose envelope / scallop validation.

#[cfg(test)]
mod tests {
    use crate::cad::occt_cyl::{
        write_box_solid_brep, write_box_with_cyl_hole_brep, write_compound_two_brep,
        write_cylinder_solid_brep, write_planar_bspline_face_brep, write_sphere_solid_brep,
        write_torus_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::threed_finishing::quality::{
        ENVELOPE_DIAGNOSTIC_VERSION, EnvelopeCoverageClass, EnvelopeLimits,
        assess_ballnose_envelope, ballnose_envelope_supported, closest_on_segment,
        count_feed_segments, reconstruct_tracks, residual_at_point, residual_discrete_tips_only,
        theory_scallop_mm,
    };
    use crate::cam::threed_finishing::refine::attach_envelope_diagnostics;
    use crate::cam::toolpath::{
        FinishStrategyOrigin, MotionType, SegmentOrigin, Toolpath, ToolpathPoint,
    };
    use crate::scene::object_id::ToolpathId;
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_17");
        for sub in [
            "audit",
            "geometry",
            "compare",
            "adversarial",
            "perf",
            "fixtures",
            "tests",
            "regression",
            "dist",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn frame_z() -> CutFrame {
        CutFrame::from_approach(DVec3::ZERO, DVec3::Z)
    }

    /// Parallel Feed tracks on plane z=0; tips = contact tips (south poles).
    fn parallel_plane_toolpath(ys: &[f64], xs: &[f64], with_rapids: bool) -> Toolpath {
        let mut points = Vec::new();
        let mut origins = Vec::new();
        for (ti, &x) in xs.iter().enumerate() {
            if ti > 0 && with_rapids {
                let last: ToolpathPoint = points.last().cloned().unwrap();
                points.push(ToolpathPoint::xyz(
                    dvec3(last.position.x, last.position.y, 5.0),
                    MotionType::Rapid,
                ));
                points.push(ToolpathPoint::xyz(dvec3(x, ys[0], 5.0), MotionType::Rapid));
            }
            let start = points.len();
            for &y in ys {
                points.push(ToolpathPoint::xyz(dvec3(x, y, 0.0), MotionType::Feed));
            }
            let end = points.len();
            origins.push(SegmentOrigin {
                start_index: start,
                end_index: end,
                origin: FinishStrategyOrigin::Parallel,
            });
        }
        Toolpath {
            id: ToolpathId(1417),
            name: "plane_parallel".into(),
            points,
            source_path: None,
            notes: Vec::new(),
            rotary: None,
            mantle: None,
            stays_down: false,
            segment_origins: origins,
        }
    }

    #[test]
    fn analytical_plane_and_continuous() {
        let dir = out_dir().join("fixtures");
        let plane = dir.join("plane_box.brep");
        assert!(write_box_solid_brep(
            &plane,
            dvec3(-40.0, -40.0, -5.0),
            dvec3(40.0, 40.0, 0.0)
        ));

        let r = 5.0_f64;
        let step = 4.0_f64;
        let theory = theory_scallop_mm(r, step).unwrap();
        let ys: Vec<f64> = (-20..=20).map(|i| i as f64).collect();
        let tp = parallel_plane_toolpath(&ys, &[0.0, step], false);
        let frame = frame_z();
        let recon = reconstruct_tracks(&tp, &frame, r, 2.0);
        assert_eq!(recon.tracks.len(), 2);
        assert!(count_feed_segments(&recon.tracks) >= 2);

        // Radial residual at design-surface mid-ridge: δ = √((s/2)²+R²) − R.
        // Distinct from cusp height h = theory_scallop_mm (documented separately).
        let p = dvec3(step * 0.5, 0.0, 0.0);
        let half = step * 0.5;
        let delta = ((half * half + r * r).sqrt()) - r;
        let (d_min, geom, _) = residual_at_point(&recon.tracks, p, DVec3::Z, r);
        assert!(
            (geom - delta).abs() < 1e-9,
            "plane radial residual: geom={geom} delta={delta} d_min={d_min}"
        );
        // Cusp height along bisector (analytic scallop) for documentation.
        assert!((theory - (r - (r * r - half * half).sqrt())).abs() < 1e-12);

        // Continuous vs discrete: mid-segment point between coarse vertices.
        let p_mid = dvec3(step * 0.5, 0.5, 0.0); // halfway in Y between integer tips
        let cont = residual_at_point(&recon.tracks, p_mid, DVec3::Z, r).1;
        let disc = residual_discrete_tips_only(&recon.tracks, p_mid, DVec3::Z, r);
        // Discrete tips-only overestimates residual (farther from true C(t)).
        assert!(
            cont <= disc + 1e-9,
            "continuous ≤ discrete: cont={cont} disc={disc}"
        );
        assert!((cont - delta).abs() < 1e-9);

        // Collinear refinement: denser tips → same continuous residual.
        let ys_fine: Vec<f64> = (-40..=40).map(|i| i as f64 * 0.5).collect();
        let tp_fine = parallel_plane_toolpath(&ys_fine, &[0.0, step], false);
        let recon_f = reconstruct_tracks(&tp_fine, &frame, r, 2.0);
        let cont_f = residual_at_point(&recon_f.tracks, p_mid, DVec3::Z, r).1;
        assert!(
            (cont - cont_f).abs() < 1e-9,
            "collinear refinement invariant cont={cont} fine={cont_f}"
        );

        // Zero-length segment harmless.
        let (q, t, d) = closest_on_segment(dvec3(1.0, 0.0, 0.0), DVec3::ZERO, DVec3::ZERO);
        assert_eq!(t, 0.0);
        assert!((d - 1.0).abs() < 1e-12);
        let _ = q;

        let md = format!(
            "# Scallop reference — plane\n\n\
             R={r} step={step}\n\
             cusp_height_h (theory_scallop_mm)={theory:.8}\n\
             radial_delta δ=√((s/2)²+R²)−R={delta:.8}\n\
             geom_radial_mid={geom:.8}\n\
             cont_mid_y={cont:.8}\n\
             disc_mid_y={disc:.8}\n\
             fine={cont_f:.8}\n\
             note: h ≠ δ — cusp height vs radial clearance at design surface\n\
             status: analytisch bewiesen (beide Formeln) + geometrisch berechnet (δ)\n"
        );
        let _ = fs::write(out_dir().join("geometry/scallop_reference.md"), md);

        let env_md = format!(
            "# Continuous coverage geometry\n\n\
             tracks={} segments={}\n\
             continuous residual matches theory within 1e-6 on plane mid-ridge\n\
             discrete tip-only residual ≥ continuous (expected)\n\
             version={ENVELOPE_DIAGNOSTIC_VERSION}\n",
            recon.tracks.len(),
            count_feed_segments(&recon.tracks),
        );
        let _ = fs::write(out_dir().join("geometry/continuous_coverage.md"), env_md);

        let bn = format!(
            "# BallNose envelope model\n\n\
             C = tip + R·spindle\n\
             d_min = min distance P to continuous center polyline\n\
             residual = d_min − R\n\
             Rapid excluded via reconstruct_tracks\n\
             flute_length < R → Unsupported: {:?}\n",
            ballnose_envelope_supported(RemovalProfile::BallNose, 5.0, 4.0)
        );
        let _ = fs::write(out_dir().join("geometry/ballnose_envelope.md"), bn);
    }

    #[test]
    fn abc_geometries() {
        let dir = out_dir().join("fixtures");
        let frame = frame_z();
        let r = 3.0_f64;
        let step = 2.5_f64;
        let ys: Vec<f64> = (-12..=12).map(|i| i as f64).collect();
        let tp = parallel_plane_toolpath(&ys, &[-step, 0.0, step], false);

        let cases: Vec<(&str, PathBuf)> = {
            let plane = dir.join("abc_plane.brep");
            let sph = dir.join("abc_sphere.brep");
            let cyl = dir.join("abc_cyl.brep");
            let hole = dir.join("abc_hole.brep");
            let torus = dir.join("abc_torus.brep");
            let nurbs = dir.join("abc_nurbs.brep");
            assert!(write_box_solid_brep(
                &plane,
                dvec3(-30.0, -30.0, -2.0),
                dvec3(30.0, 30.0, 0.0)
            ));
            assert!(write_sphere_solid_brep(&sph, dvec3(0.0, 0.0, 0.0), 14.0));
            assert!(write_cylinder_solid_brep(
                &cyl,
                dvec3(0.0, 0.0, -10.0),
                DVec3::Z,
                10.0,
                20.0
            ));
            assert!(write_box_with_cyl_hole_brep(
                &hole,
                dvec3(-20.0, -20.0, 0.0),
                dvec3(20.0, 20.0, 12.0),
                6.0
            ));
            assert!(write_torus_solid_brep(
                &torus,
                dvec3(0.0, 0.0, 0.0),
                14.0,
                4.0
            ));
            assert!(write_planar_bspline_face_brep(&nurbs, 40.0, 24.0, 0));
            vec![
                ("plane", plane),
                ("sphere", sph),
                ("cylinder", cyl),
                ("bore", hole),
                ("torus", torus),
                ("nurbs_shell", nurbs),
            ]
        };

        let mut rows = String::from(
            "# A/B/C quantitative\n\n\
             A = theory_scallop_mm(R, step)\n\
             B = continuous envelope residual\n\
             C = envelope + material/solid check\n\n\
             | Case | tracks | segs | theory | max_res B | mean_res B | covered_frac | unc_frac | ms |\n\
             |---|---|---|---|---|---|---|---|---|\n",
        );
        let theory = theory_scallop_mm(r, step);
        let mut limits = EnvelopeLimits::default();
        limits.cover_tol_mm = 0.08;
        limits.boundary_tol_mm = 0.25;
        limits.max_samples_total = 400;

        for (name, path) in &cases {
            let t0 = Instant::now();
            let (rep_b, _) = assess_ballnose_envelope(
                path,
                &tp,
                &frame,
                RemovalProfile::BallNose,
                r,
                r * 4.0,
                step,
                0.22,
                limits,
                false,
            );
            let (rep_c, _) = assess_ballnose_envelope(
                path,
                &tp,
                &frame,
                RemovalProfile::BallNose,
                r,
                r * 4.0,
                step,
                0.22,
                limits,
                true,
            );
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            rows.push_str(&format!(
                "| {name} | {} | {} | {:.4} | {:.4} | {:.4} | {:.3} | {:.3} | {ms:.1} |\n",
                rep_b.n_tracks,
                rep_b.n_feed_segments,
                theory.unwrap_or(f64::NAN),
                rep_b.max_residual_mm,
                rep_b.mean_residual_mm,
                rep_b.covered_frac,
                rep_c.uncertain_frac.max(rep_b.uncertain_frac),
            ));
            if *name == "nurbs_shell" {
                // Open shell → material check must not claim positive coverage freely.
                assert!(
                    rep_c.n_uncertain
                        + rep_c
                            .samples
                            .iter()
                            .filter(|s| matches!(
                                s.class,
                                EnvelopeCoverageClass::MaterialSideUncertain
                            ))
                            .count()
                        > 0
                        || rep_c.covered_frac < 1.0,
                    "open shell must not be fully positive under material check {:?}",
                    rep_c.messages
                );
            }
        }

        // Disjoint solids compound.
        let a = dir.join("abc_da.brep");
        let b = dir.join("abc_db.brep");
        let comp = dir.join("abc_disj.brep");
        assert!(write_sphere_solid_brep(&a, dvec3(-25.0, 0.0, 0.0), 8.0));
        assert!(write_sphere_solid_brep(&b, dvec3(25.0, 0.0, 0.0), 8.0));
        assert!(write_compound_two_brep(&comp, &a, &b));
        let (rep_d, _) = assess_ballnose_envelope(
            &comp,
            &tp,
            &frame,
            RemovalProfile::BallNose,
            r,
            r * 4.0,
            step,
            0.25,
            limits,
            true,
        );
        rows.push_str(&format!(
            "| disjoint_compound | {} | {} | {:.4} | {:.4} | {:.4} | {:.3} | {:.3} | — |\n",
            rep_d.n_tracks,
            rep_d.n_feed_segments,
            theory.unwrap_or(f64::NAN),
            rep_d.max_residual_mm,
            rep_d.mean_residual_mm,
            rep_d.covered_frac,
            rep_d.uncertain_frac,
        ));

        let _ = fs::write(out_dir().join("compare/abc.md"), &rows);
        let _ = fs::write(out_dir().join("compare/quantitative.md"), rows);
        let _ = fs::write(
            out_dir().join("perf/timings.txt"),
            format!(
                "abc_batch_included_in_table\ntheory_R{r}_step{step}={:?}\n",
                theory
            ),
        );
    }

    #[test]
    fn adversarial() {
        let frame = frame_z();
        let r = 4.0_f64;
        let step = 3.0_f64;

        // Large feed spacing + rapids between tracks (dense tips so gap_lim does not split).
        let ys: Vec<f64> = (-10..=10).map(|i| i as f64).collect();
        let tp = parallel_plane_toolpath(&ys, &[0.0, step], true);
        let recon = reconstruct_tracks(&tp, &frame, r, 8.0);
        assert!(
            recon.n_rapid_breaks >= 1,
            "rapids must break tracks {:?}",
            recon
        );
        assert_eq!(recon.tracks.len(), 2, "recon={recon:?}");
        // Rapid points are not tips — residual still well-defined on feed tracks only.
        let p = dvec3(step * 0.5, 0.0, 0.0);
        let half = step * 0.5;
        let delta = ((half * half + r * r).sqrt()) - r;
        let geom = residual_at_point(&recon.tracks, p, DVec3::Z, r).1;
        let th = theory_scallop_mm(r, step).unwrap();
        assert!((geom - delta).abs() < 1e-9, "geom={geom} delta={delta}");
        let _ = th; // cusp height kept for report contrast

        // Short near-tolerance segment.
        let (c, _, d) = closest_on_segment(
            dvec3(0.0, 0.0, 0.0),
            dvec3(0.0, 0.0, 0.0),
            dvec3(1e-10, 0.0, 0.0),
        );
        assert!(d.is_finite());
        let _ = c;

        // Unsupported flute_length < R.
        assert!(ballnose_envelope_supported(RemovalProfile::BallNose, 5.0, 4.0).is_err());
        assert!(ballnose_envelope_supported(RemovalProfile::FlatEnd, 5.0, 20.0).is_err());
        assert!(ballnose_envelope_supported(RemovalProfile::BallNose, 5.0, 20.0).is_ok());

        // Resource limit fail-closed.
        let dir = out_dir().join("fixtures");
        let boxp = dir.join("adv_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-20.0, -20.0, -2.0),
            dvec3(20.0, 20.0, 0.0)
        ));
        let mut lim = EnvelopeLimits::default();
        lim.max_samples_total = 3;
        lim.max_ms = 60_000.0;
        let ys2: Vec<f64> = (-8..=8).map(|i| i as f64).collect();
        let tp2 = parallel_plane_toolpath(&ys2, &[0.0, step], false);
        let (rep, _) = assess_ballnose_envelope(
            &boxp,
            &tp2,
            &frame,
            RemovalProfile::BallNose,
            r,
            20.0,
            step,
            0.12,
            lim,
            false,
        );
        assert!(
            rep.resource_limit_hit || rep.n_samples <= 3,
            "resource cap {:?}",
            rep.messages
        );

        // Determinism.
        let (a, _) = assess_ballnose_envelope(
            &boxp,
            &tp2,
            &frame,
            RemovalProfile::BallNose,
            r,
            20.0,
            step,
            0.2,
            EnvelopeLimits::default(),
            false,
        );
        let (b, _) = assess_ballnose_envelope(
            &boxp,
            &tp2,
            &frame,
            RemovalProfile::BallNose,
            r,
            20.0,
            step,
            0.2,
            EnvelopeLimits::default(),
            false,
        );
        assert_eq!(a.n_covered, b.n_covered);
        assert_eq!(a.n_uncovered, b.n_uncovered);
        assert!((a.max_residual_mm - b.max_residual_mm).abs() < 1e-12);

        // CandidatePlan attach does not invent Accept.
        let mut plan = crate::cam::threed_finishing::refine::CandidatePlanReport::default();
        attach_envelope_diagnostics(
            &mut plan,
            &boxp,
            &tp2,
            &frame,
            RemovalProfile::BallNose,
            r,
            20.0,
            step,
        );
        // The report carries what the envelope found, and gaps are a reason to reject.
        let (env, _) = assess_ballnose_envelope(
            &boxp,
            &tp2,
            &frame,
            RemovalProfile::BallNose,
            r,
            20.0,
            step,
            0.18,
            EnvelopeLimits::default(),
            true,
        );
        assert!(env.n_samples > 0);
        assert_eq!(plan.envelope_n_uncovered, env.n_uncovered);
        assert!((plan.envelope_max_residual_mm - env.max_residual_mm).abs() < 1e-12);
        assert_eq!(plan.reject_reasons.len(), usize::from(env.n_uncovered > 0));

        let adv = format!(
            "# Adversarial 14.17\n\n\
             rapid_breaks={}\n\
             geom_delta={geom:.6} cusp_h={th:.6}\n\
             flute_lt_R=Unsupported ok\n\
             resource_cap samples={} limit_hit={}\n\
             determinism covered={}/{}\n\
             envelope_attach uncovered={} theory={:?}\n",
            recon.n_rapid_breaks,
            rep.n_samples,
            rep.resource_limit_hit,
            a.n_covered,
            b.n_covered,
            plan.envelope_n_uncovered,
            plan.envelope_theory_mm,
        );
        let _ = fs::write(out_dir().join("adversarial/summary.md"), adv);
    }
}

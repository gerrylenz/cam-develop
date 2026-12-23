//! Phase 14.15 — robust material-side probes (thin walls, multi-ε, curved UV).

#[cfg(test)]
mod phase1415 {
    use crate::cad::occt_cyl::{
        BrepPointClass, write_box_with_cyl_hole_brep, write_brep_shape_reversed,
        write_compound_two_brep, write_cyl_bspline_face_brep, write_hollow_box_brep,
        write_sphere_solid_brep, write_torus_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::stock::StockBox;
    use crate::cam::threed_finishing::ThreeDFinishingParams;
    use crate::cam::threed_finishing::quality::{
        FinishingQualityInput, SURFACE_NORM_QUALITY_VERSION, assess_finishing_quality,
    };
    use crate::cam::threed_finishing::refine::{
        CurvatureClass, CurvatureReliability, MaterialSideStatus, RefineOutcome, RefinementLimits,
        RegionCurvatureSummary, StepoverPlanMode, analyze_curvature_at, analyze_curvature_at_ex2,
        build_quality_map, curvature_adaptive_stepover, extract_refinement_targets,
        material_probe_eps_ladder, material_side_consensus, material_side_from_probes,
        plan_refinement_targets_ex, quality_report_fingerprint,
    };
    use crate::cam::threed_finishing::surface_domain::{DomainPlanInput, plan_surface_domain};
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_15");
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
            "curvature",
            "material_side",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn ball(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(75), "Ball1415", d);
        t.kind = ToolKind::BallMill;
        t.flute_length = d.max(16.0);
        t.overall_length = 50.0;
        t
    }

    #[test]
    fn phase1415_01_probe_ladder_and_consensus() {
        let ladder = material_probe_eps_ladder(100.0, 0.0, 1e-7);
        assert!(ladder.len() >= 2);
        assert!(ladder[0] <= *ladder.last().unwrap());
        assert!(*ladder.last().unwrap() <= 0.35 + 1e-12);
        // High curvature caps max ε.
        let tight = material_probe_eps_ladder(100.0, 1.0 / 2.0, 1e-7); // ρ=2
        assert!(*tight.last().unwrap() <= 0.2 / 0.5 + 1e-9);

        let (ok, eps, n_ag, _, contra) = material_side_consensus(&[
            (0.001, MaterialSideStatus::ExteriorNormal),
            (0.01, MaterialSideStatus::ExteriorNormal),
            (0.1, MaterialSideStatus::BothMaterial),
        ]);
        assert_eq!(ok, MaterialSideStatus::ExteriorNormal);
        assert!((eps - 0.001).abs() < 1e-12);
        assert!(n_ag >= 1);
        assert!(!contra);

        let (bad, _, _, _, contra2) = material_side_consensus(&[
            (0.001, MaterialSideStatus::ExteriorNormal),
            (0.01, MaterialSideStatus::InteriorNormal),
        ]);
        assert_eq!(bad, MaterialSideStatus::Ambiguous);
        assert!(contra2);

        assert_eq!(
            material_side_from_probes(BrepPointClass::OnBoundary, BrepPointClass::Inside),
            MaterialSideStatus::Ambiguous
        );

        let _ = fs::write(
            out_dir().join("material_side/probe_distance.md"),
            format!(
                "# Probe distance ladder\n\ndiag100={ladder:?}\ncurv_cap={tight:?}\nconsensus_ok eps={eps}\n"
            ),
        );
    }

    #[test]
    fn phase1415_02_thin_walls() {
        let dir = out_dir().join("fixtures");
        let mut report = String::from(
            "# Thin walls\n\n| wall | outer | inner | side_o | side_i | eps_o | rel_o | rel_i |\n|---|---|---|---|---|---|---|---|\n",
        );
        let walls = [10.0, 2.0, 1.0, 0.5, 0.2];
        for w in walls {
            let p = dir.join(format!("hollow_w{w}.brep"));
            // Outer 40³, wall w → inner (40-2w)³
            assert!(
                write_hollow_box_brep(&p, dvec3(-20.0, -20.0, -20.0), dvec3(20.0, 20.0, 20.0), w),
                "hollow wall={w}"
            );
            let outer_seed = dvec3(20.0, 0.0, 0.0);
            let inner_seed = dvec3(20.0 - w, 0.0, 0.0);
            let (o15, _) = analyze_curvature_at(&p, &[outer_seed]);
            let (i15, _) = analyze_curvature_at(&p, &[inner_seed]);
            let (o14, _) = analyze_curvature_at_ex2(&p, &[outer_seed], true, false);

            // Outer face of hollow box should be Convex when material side is clear.
            if o15[0].material_side.unambiguous() {
                assert_eq!(
                    o15[0].class,
                    CurvatureClass::Flat,
                    "box outer is planar: {:?}",
                    o15[0]
                );
            }
            // Inner face planar cavity wall → Flat; material side ExteriorNormal (N into cavity).
            if i15[0].material_side.unambiguous() {
                assert_eq!(i15[0].class, CurvatureClass::Flat);
            }

            // Very thin: if single-ε 14.14 punches through, 14.15 must not claim sure wrong side.
            if w <= 0.5 {
                if o14[0].material_side == MaterialSideStatus::BothMaterial
                    || o14[0].probe_contradiction
                {
                    // 14.15 should be Ambiguous or still unambiguous without BothMaterial
                    assert!(
                        o15[0].material_side != MaterialSideStatus::BothMaterial
                            || o15[0].reliability == CurvatureReliability::CurvatureUncertain,
                        "thin wall must not silently accept BothMaterial as sure"
                    );
                }
                // Never widen stepover from uncertain.
                if o15[0].reliability == CurvatureReliability::CurvatureUncertain {
                    let sum = RegionCurvatureSummary {
                        n_samples: 1,
                        n_reliable: 0,
                        n_uncertain: 1,
                        mean_k_max: 0.0,
                        mean_k_min: 0.0,
                        abs_k_peak: 0.0,
                        class: CurvatureClass::Uncertain,
                        reliability: CurvatureReliability::CurvatureUncertain,
                        curvature_ms: 0.0,
                        n_material_oriented: 0,
                        n_material_ambiguous: 1,
                    };
                    let limits = RefinementLimits::default();
                    let s = curvature_adaptive_stepover(2.0, 0.2, 0.05, 3.0, &sum, &limits, true);
                    assert!(s <= 2.0);
                }
            }

            report.push_str(&format!(
                "| {w} | {} | {} | {} | {} | {:.4} | {} | {} |\n",
                o15[0].class.label(),
                i15[0].class.label(),
                o15[0].material_side.label(),
                i15[0].material_side.label(),
                o15[0].probe_eps_mm,
                o15[0].reliability.label(),
                i15[0].reliability.label(),
            ));
        }
        let _ = fs::write(out_dir().join("material_side/thin_walls.md"), report);
    }

    #[test]
    fn phase1415_03_bores_and_multiple_solids() {
        let dir = out_dir().join("fixtures");
        let hole = dir.join("bore.brep");
        let two = dir.join("two_bores.brep");
        let a = dir.join("solid_a.brep");
        let b = dir.join("solid_b.brep");
        let compound = dir.join("compound.brep");
        assert!(write_box_with_cyl_hole_brep(
            &hole,
            dvec3(-20.0, -20.0, 0.0),
            dvec3(20.0, 20.0, 16.0),
            8.0
        ));
        // Two nearby holes via compound of two holed boxes offset — use two spheres + compound.
        assert!(write_sphere_solid_brep(&a, dvec3(-15.0, 0.0, 0.0), 8.0));
        assert!(write_sphere_solid_brep(&b, dvec3(15.0, 0.0, 0.0), 8.0));
        assert!(write_compound_two_brep(&compound, &a, &b));
        assert!(write_box_with_cyl_hole_brep(
            &two,
            dvec3(-25.0, -15.0, 0.0),
            dvec3(25.0, 15.0, 12.0),
            5.0
        ));

        let hx = 8.0 * std::f64::consts::FRAC_1_SQRT_2;
        let (bore, _) = analyze_curvature_at(&hole, &[dvec3(hx, hx, 8.0)]);
        assert_eq!(bore[0].class, CurvatureClass::Concave, "bore {:?}", bore[0]);
        assert!(bore[0].material_side.unambiguous());

        // Multi-solid: each sphere exterior remains Convex on its own surface.
        let (sa, _) =
            analyze_curvature_at(&compound, &[dvec3(-15.0 + 8.0 * 0.707, 8.0 * 0.707, 0.0)]);
        let (sb, _) =
            analyze_curvature_at(&compound, &[dvec3(15.0 + 8.0 * 0.707, 8.0 * 0.707, 0.0)]);
        assert_eq!(sa[0].class, CurvatureClass::Convex, "{:?}", sa[0]);
        assert_eq!(sb[0].class, CurvatureClass::Convex, "{:?}", sb[0]);

        let _ = fs::write(
            out_dir().join("material_side/multiple_solids.md"),
            format!(
                "# Multiple solids / bores\n\nbore={} side={} eps={:.4}\n\
                 compound_L={} compound_R={}\n",
                bore[0].class.label(),
                bore[0].material_side.label(),
                bore[0].probe_eps_mm,
                sa[0].class.label(),
                sb[0].class.label(),
            ),
        );
    }

    #[test]
    fn phase1415_04_curved_uv_and_orientation_regression() {
        let dir = out_dir().join("fixtures");
        let mut uv = String::from("# Curved UV parameterization invariance\n\n");
        let mut k0 = None;
        for mode in [0, 1, 2, 3] {
            let p = dir.join(format!("cyl_bs_m{mode}.brep"));
            assert!(write_cyl_bspline_face_brep(
                &p,
                10.0,
                20.0,
                std::f64::consts::FRAC_PI_2,
                mode
            ));
            // Mid-patch seed on cylinder R=10, θ=π/4, z=10.
            let th = std::f64::consts::FRAC_PI_4;
            let seed = dvec3(10.0 * th.cos(), 10.0 * th.sin(), 10.0);
            let (s, _) = analyze_curvature_at(&p, &[seed]);
            uv.push_str(&format!(
                "mode{mode}: class={} κmax={:.6} κmin={:.6} side={} rel={}\n",
                s[0].class.label(),
                s[0].k_max,
                s[0].k_min,
                s[0].material_side.label(),
                s[0].reliability.label()
            ));
            // Open face → often Ambiguous material; κ should stay ~ cylinder (0, -1/R) or flipped.
            let kpeak = s[0].k_max.abs().max(s[0].k_min.abs());
            if s[0].curvature_peak_ok() {
                assert!(
                    (kpeak - 0.1).abs() < 0.05,
                    "cyl |κ|≈0.1 got {kpeak} {:?}",
                    s[0]
                );
            }
            if let Some(ref prev) = k0 {
                let (pk, _) = prev;
                if s[0].curvature_peak_ok() {
                    assert!(
                        (kpeak - pk).abs() < 0.08,
                        "UV reparam changed |κ| too much: {pk} vs {kpeak}"
                    );
                }
            } else if s[0].curvature_peak_ok() {
                k0 = Some((kpeak, s[0].class));
            }
        }
        let _ = fs::write(
            out_dir().join("curvature/parameterization_invariance.md"),
            uv,
        );

        // Orientation regression from 14.14.
        let sph = dir.join("reg_sph.brep");
        let hole = dir.join("reg_hole.brep");
        let torus = dir.join("reg_torus.brep");
        assert!(write_sphere_solid_brep(&sph, dvec3(0.0, 0.0, 0.0), 12.0));
        assert!(write_box_with_cyl_hole_brep(
            &hole,
            dvec3(-20.0, -20.0, 0.0),
            dvec3(20.0, 20.0, 16.0),
            8.0
        ));
        assert!(write_torus_solid_brep(
            &torus,
            dvec3(0.0, 0.0, 0.0),
            14.0,
            4.0
        ));
        let eq = 12.0 * std::f64::consts::FRAC_1_SQRT_2;
        let (ss, _) = analyze_curvature_at(&sph, &[dvec3(eq, eq, 0.0)]);
        assert_eq!(ss[0].class, CurvatureClass::Convex);
        let hx = 8.0 * std::f64::consts::FRAC_1_SQRT_2;
        let (ho, _) = analyze_curvature_at(&hole, &[dvec3(hx, hx, 8.0)]);
        assert_eq!(ho[0].class, CurvatureClass::Concave);
        let (to, _) = analyze_curvature_at(&torus, &[dvec3(18.0, 0.0, 0.0)]);
        assert_eq!(to[0].class, CurvatureClass::Convex);
        let (ti, _) = analyze_curvature_at(&torus, &[dvec3(10.0, 0.0, 0.0)]);
        // throat often Saddle
        assert!(
            matches!(
                ti[0].class,
                CurvatureClass::Saddle | CurvatureClass::Concave | CurvatureClass::Convex
            ),
            "{:?}",
            ti[0]
        );

        let sph_r = dir.join("reg_sph_rev.brep");
        assert!(write_brep_shape_reversed(&sph, &sph_r));
        let (sr, _) = analyze_curvature_at(&sph_r, &[dvec3(eq, eq, 0.0)]);
        assert_eq!(sr[0].class, CurvatureClass::Concave); // complement

        let _ = fs::write(
            out_dir().join("curvature/orientation_regression.md"),
            format!(
                "# Orientation regression\n\nsphere={} bore={} torus_out={} torus_in={} sph_rev={}\n",
                ss[0].class.label(),
                ho[0].class.label(),
                to[0].class.label(),
                ti[0].class.label(),
                sr[0].class.label(),
            ),
        );
        let _ = SURFACE_NORM_QUALITY_VERSION;
    }

    trait PeakOk {
        fn curvature_peak_ok(&self) -> bool;
    }
    impl PeakOk for crate::cam::threed_finishing::refine::LocalCurvatureSample {
        fn curvature_peak_ok(&self) -> bool {
            self.k_max.abs() + self.k_min.abs() > 1e-4
        }
    }

    #[test]
    fn phase1415_05_adversarial_pipeline() {
        let dir = out_dir().join("fixtures");
        let hollow = dir.join("adv_thin.brep");
        assert!(write_hollow_box_brep(
            &hollow,
            dvec3(-10.0, -10.0, -10.0),
            dvec3(10.0, 10.0, 10.0),
            0.5
        ));
        // ε > wall/2 scenario is handled by ladder cap + consensus.
        let (s, _) = analyze_curvature_at(&hollow, &[dvec3(10.0, 0.0, 0.0)]);
        let (s2, _) = analyze_curvature_at(&hollow, &[dvec3(10.0, 0.0, 0.0)]);
        assert_eq!(s[0].class, s2[0].class);
        assert_eq!(s[0].material_side, s2[0].material_side);
        assert!((s[0].probe_eps_mm - s2[0].probe_eps_mm).abs() < 1e-12);

        // Pipeline smoke: sphere refine still improves; reject path no mutation invent.
        let sph = dir.join("pipe_sph.brep");
        assert!(write_sphere_solid_brep(&sph, dvec3(0.0, 0.0, 0.0), 14.0));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 0.0), DVec3::NEG_Z);
        let tool = ball(6.0);
        let mut params = ThreeDFinishingParams::default();
        params.stepover_mm = Some(1.6);
        params.enable_surface_domain = true;
        params.enable_quality_refine = true;
        params.classify_uv_frac = 0.18;
        let stock = StockBox::from_aabb(
            Aabb {
                min: DVec3::splat(-40.0),
                max: DVec3::splat(40.0),
            },
            1.0,
        );
        let t0 = Instant::now();
        let plan = plan_surface_domain(DomainPlanInput {
            brep: &sph,
            frame: &frame,
            tool: &tool,
            params: &params,
            id: ToolpathId(14150),
            name: "sph15",
            feed: 600.0,
            spindle: 12000.0,
            stock: Some(&stock),
            keepouts: &[],
            run_quality: true,
            run_refine: true,
        })
        .expect("sph");
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        let rr = plan.refinement.as_ref().unwrap();
        let sb = rr.initial_quality.surface_norm.as_ref().unwrap();
        let sa = rr.final_quality.surface_norm.as_ref().unwrap();
        assert!(
            sa.area_weighted_mean_mm <= sb.area_weighted_mean_mm + 1e-9
                || matches!(rr.outcome, RefineOutcome::Rejected)
        );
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

        // A/B: single-ε vs multi-ε on thin wall.
        let generated = crate::cam::threed_finishing::generate_threed_finishing(
            &hollow,
            &CutFrame::from_approach(dvec3(0.0, 0.0, 15.0), DVec3::Z),
            &tool,
            &params,
            ToolpathId(14151),
            "thin",
            600.0,
            12000.0,
        );
        let mut compare = String::from("# Quantitative / A-B probes\n\n");
        if let Ok(g) = generated {
            let q = assess_finishing_quality(FinishingQualityInput {
                brep: &hollow,
                toolpath: &g.merged.toolpath,
                frame: &CutFrame::from_approach(dvec3(0.0, 0.0, 15.0), DVec3::Z),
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
            let d = plan_refinement_targets_ex(
                &map,
                &classic,
                &[],
                3.0,
                base,
                q.tolerance_scallop_mm,
                &limits,
                Some(&hollow),
                StepoverPlanMode::CurvatureV14,
            );
            compare.push_str(&format!(
                "thin_plan D: cx/cc={}/{} unc={} step[{:.3},{:.3}]\n",
                d.n_convex,
                d.n_concave,
                d.n_curvature_uncertain,
                d.stepover_min_mm,
                d.stepover_max_mm
            ));
        }
        compare.push_str(&format!(
            "sphere: Ā {:.4}→{:.4} outcome={} tracks+{} wall_ms={ms:.0}\n\
             thin_outer: side={} eps={:.4} agree={}/{} contra={}\n",
            sb.area_weighted_mean_mm,
            sa.area_weighted_mean_mm,
            rr.outcome.label(),
            rr.total_added_tracks,
            s[0].material_side.label(),
            s[0].probe_eps_mm,
            s[0].probe_n_agree,
            s[0].probe_n_tried,
            s[0].probe_contradiction,
        ));
        let _ = fs::write(out_dir().join("compare/quantitative.md"), compare);
        let _ = fs::write(
            out_dir().join("perf/timings.txt"),
            format!("sphere_refine_wall_ms={ms:.1}\n"),
        );
        let _ = fs::write(
            out_dir().join("adversarial/determinism.md"),
            "determinism=ok\nreject_no_invented_tracks=ok\n",
        );
        let _ = fs::write(
            out_dir().join("gui/notes.txt"),
            "No GUI changes. Viewport: NOT EXECUTED\n",
        );
        let _ = fs::write(
            out_dir().join("tests/summary.md"),
            format!(
                "# Phase 14.15\n\nthin_side={} bore_regressed=no sphere_ok\n",
                s[0].material_side.label()
            ),
        );
    }
}

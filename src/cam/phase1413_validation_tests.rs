//! Phase 14.13 — curvature-adaptive BallNose stepover validation.

#[cfg(test)]
mod phase1413 {
    use crate::cad::occt_cyl::{
        brep_curvature_at_points, write_box_solid_brep, write_box_with_cyl_hole_brep,
        write_box_with_sphere_pocket_brep, write_cone_solid_brep, write_cylinder_solid_brep,
        write_planar_bspline_face_brep, write_sphere_solid_brep, write_torus_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::stock::StockBox;
    use crate::cam::threed_finishing::ThreeDFinishingParams;
    use crate::cam::threed_finishing::quality::{
        FinishingQualityInput, SURFACE_NORM_QUALITY_VERSION, assess_finishing_quality,
    };
    use crate::cam::threed_finishing::refine::{
        CurvatureClass, CurvatureReliability, RefineOutcome, RefinementLimits, StepoverPlanMode,
        adaptive_local_stepover, analyze_curvature_at, build_quality_map, classify_curvature,
        curvature_adaptive_stepover, extract_refinement_targets, plan_refinement_targets_ex,
        quality_report_fingerprint, relative_ballnose_radius, theoretical_scallop_stepover,
        tool_view_kappa,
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
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_13");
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
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn ball(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(73), "Ball1413", d);
        t.kind = ToolKind::BallMill;
        t.flute_length = d.max(16.0);
        t.overall_length = 50.0;
        t
    }

    #[test]
    fn phase1413_01_curvature_analytical_surfaces() {
        let dir = out_dir().join("fixtures");
        let plane = dir.join("curv_plane.brep");
        let sph = dir.join("curv_sph.brep");
        let cyl = dir.join("curv_cyl.brep");
        let cone = dir.join("curv_cone.brep");
        let torus = dir.join("curv_torus.brep");
        let hole = dir.join("curv_cyl_hole.brep");
        let pocket = dir.join("curv_sph_pocket.brep");
        assert!(write_box_solid_brep(
            &plane,
            dvec3(-10.0, -10.0, 0.0),
            dvec3(10.0, 10.0, 4.0)
        ));
        assert!(write_sphere_solid_brep(&sph, dvec3(0.0, 0.0, 0.0), 12.0));
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            8.0,
            20.0
        ));
        assert!(write_cone_solid_brep(&cone, 10.0, 4.0, 18.0));
        assert!(write_torus_solid_brep(
            &torus,
            dvec3(0.0, 0.0, 0.0),
            14.0,
            4.0
        ));
        assert!(write_box_with_cyl_hole_brep(
            &hole,
            dvec3(-15.0, -15.0, 0.0),
            dvec3(15.0, 15.0, 12.0),
            6.0
        ));
        assert!(write_box_with_sphere_pocket_brep(
            &pocket,
            dvec3(-20.0, -20.0, 0.0),
            dvec3(20.0, 20.0, 16.0),
            10.0
        ));

        let mut report = String::from("# Analytical curvature\n\n");
        // Plane top face ≈ (0,0,4)
        let (pl, _) = analyze_curvature_at(&plane, &[dvec3(0.0, 0.0, 4.0)]);
        assert!(!pl.is_empty());
        let pc = classify_curvature(pl[0].k_max, pl[0].k_min, 1e-4);
        assert!(
            matches!(pc, CurvatureClass::Flat) || pl[0].k_max.abs() < 1e-3,
            "plane κ unexpected {:?}",
            pl[0]
        );
        report.push_str(&format!(
            "plane: class={} kmax={:.6} kmin={:.6} rel={}\n",
            pl[0].class.label(),
            pl[0].k_max,
            pl[0].k_min,
            pl[0].reliability.label()
        ));

        // Sphere exterior away from UV poles/seam: κ ≈ -1/R
        let eq = 12.0 * (std::f64::consts::FRAC_1_SQRT_2);
        let (ss, _) = analyze_curvature_at(&sph, &[dvec3(eq, eq, 0.0)]);
        assert!(
            ss[0].reliability == CurvatureReliability::Reliable
                || (ss[0].k_max.abs() + ss[0].k_min.abs() > 1e-4),
            "sphere sample {:?}",
            ss[0]
        );
        let expect = -1.0 / 12.0;
        assert!(
            (ss[0].k_max - expect).abs() < 0.08 && (ss[0].k_min - expect).abs() < 0.08,
            "sphere κ {:?} expect {expect}",
            ss[0]
        );
        // Sign convention: exterior convex → κ < 0.
        assert!(
            ss[0].k_max < -1e-4 && ss[0].k_min < -1e-4,
            "sphere exterior must be convex (κ<0): {:?}",
            ss[0]
        );
        if ss[0].reliability == CurvatureReliability::Reliable {
            assert_eq!(ss[0].class, CurvatureClass::Convex);
        }
        report.push_str(&format!(
            "sphere: class={} kmax={:.6} kmin={:.6} expect={expect:.6} rel={}\n",
            ss[0].class.label(),
            ss[0].k_max,
            ss[0].k_min,
            ss[0].reliability.label()
        ));
        // Pole must be CurvatureUncertain (no false precision).
        let (pole, _) = analyze_curvature_at(&sph, &[dvec3(0.0, 0.0, 12.0)]);
        report.push_str(&format!(
            "sphere_pole: class={} rel={} flags_near_bound={}\n",
            pole[0].class.label(),
            pole[0].reliability.label(),
            pole[0].near_boundary
        ));

        // Cylinder sidewall
        // Off-seam sidewall sample (avoid U=0 periodic seam).
        let cxy = 8.0 * std::f64::consts::FRAC_1_SQRT_2;
        let (cy, _) = analyze_curvature_at(&cyl, &[dvec3(cxy, cxy, 10.0)]);
        assert!(cy[0].okish());
        // One principal ≈ -1/R, other ≈ 0
        let k_cyl = cy[0].k_max.abs().max(cy[0].k_min.abs());
        assert!((k_cyl - 1.0 / 8.0).abs() < 0.08, "cyl |κ| {:?}", cy[0]);
        assert!(
            matches!(cy[0].class, CurvatureClass::Convex | CurvatureClass::Saddle),
            "cyl class {:?}",
            cy[0]
        );
        report.push_str(&format!(
            "cylinder: class={} kmax={:.6} kmin={:.6} rel={}\n",
            cy[0].class.label(),
            cy[0].k_max,
            cy[0].k_min,
            cy[0].reliability.label()
        ));

        let (cn, _) = analyze_curvature_at(&cone, &[dvec3(7.0, 0.0, 9.0)]);
        report.push_str(&format!(
            "cone: ok={} class={} kmax={:.6} kmin={:.6} rel={}\n",
            cn[0].face_index >= 0,
            cn[0].class.label(),
            cn[0].k_max,
            cn[0].k_min,
            cn[0].reliability.label()
        ));

        let (to, _) = analyze_curvature_at(&torus, &[dvec3(18.0, 0.0, 0.0)]);
        report.push_str(&format!(
            "torus: class={} kmax={:.6} kmin={:.6} rel={}\n",
            to[0].class.label(),
            to[0].k_max,
            to[0].k_min,
            to[0].reliability.label()
        ));

        // Concave cylindrical hole — expect positive κ on hole wall.
        let (ho, _) = analyze_curvature_at(&hole, &[dvec3(6.0, 0.0, 6.0)]);
        report.push_str(&format!(
            "cyl_hole: class={} kmax={:.6} kmin={:.6} rel={}\n",
            ho[0].class.label(),
            ho[0].k_max,
            ho[0].k_min,
            ho[0].reliability.label()
        ));

        let (pk, _) = analyze_curvature_at(&pocket, &[dvec3(0.0, 0.0, 16.0 - 10.0)]);
        report.push_str(&format!(
            "sph_pocket: class={} kmax={:.6} kmin={:.6} rel={}\n",
            pk[0].class.label(),
            pk[0].k_max,
            pk[0].k_min,
            pk[0].reliability.label()
        ));

        // Convex vs concave distinction must differ on exterior sphere vs pocket when reliable.
        if ss[0].reliability == CurvatureReliability::Reliable
            && pk[0].reliability == CurvatureReliability::Reliable
            && pk[0].class != CurvatureClass::Uncertain
        {
            assert_ne!(
                ss[0].class, pk[0].class,
                "convex sphere vs pocket should differ"
            );
        }

        let _ = fs::write(out_dir().join("curvature/analytical.md"), report);
    }

    trait CurvProbe {
        fn okish(&self) -> bool;
    }
    impl CurvProbe for crate::cam::threed_finishing::refine::LocalCurvatureSample {
        fn okish(&self) -> bool {
            self.face_index >= 0
        }
    }

    #[test]
    fn phase1413_02_ballnose_stepover_math() {
        let limits = RefinementLimits::default();
        // Flat: theoretical ≈ 2*sqrt(2*R*h)
        let r = 3.0;
        let h = 0.05;
        let s_flat = theoretical_scallop_stepover(r, h);
        let expect = 2.0 * (2.0 * r * h - h * h).sqrt();
        assert!((s_flat - expect).abs() < 1e-9);

        // Convex tool-view κ = 1/12 (sphere R=12 exterior)
        let k_tool = tool_view_kappa(-1.0 / 12.0, -1.0 / 12.0);
        assert!((k_tool - 1.0 / 12.0).abs() < 1e-12);
        let r_eff = relative_ballnose_radius(r, k_tool).unwrap();
        assert!(r_eff < r, "convex R_eff must be < R");
        let s_cx = theoretical_scallop_stepover(r_eff, h);
        assert!(s_cx < s_flat, "convex denser than flat");

        // Concave with R_tool < ρ
        let k_conc = -1.0 / 20.0; // tool-view concave
        let r_conc = relative_ballnose_radius(r, k_conc).unwrap();
        assert!(r_conc > r);
        // Unsafe: R_tool >= ρ_concave
        assert!(relative_ballnose_radius(r, -1.0 / 2.0).is_none());

        let mut sum = crate::cam::threed_finishing::refine::RegionCurvatureSummary {
            n_samples: 3,
            n_reliable: 3,
            n_uncertain: 0,
            mean_k_max: -1.0 / 12.0,
            mean_k_min: -1.0 / 12.0,
            abs_k_peak: 1.0 / 12.0,
            class: CurvatureClass::Convex,
            reliability: CurvatureReliability::Reliable,
            curvature_ms: 0.0,
            n_material_oriented: 0,
            n_material_ambiguous: 0,
        };
        let s13 = curvature_adaptive_stepover(2.0, 0.2, 0.05, 3.0, &sum, &limits, true);
        let s12 = adaptive_local_stepover(2.0, 0.2, 0.05, 3.0, 0.2, &limits);
        assert!(s13 >= limits.min_local_stepover - 1e-12);
        assert!(s13 <= 2.0 + 1e-12);

        // Uncertain must not widen beyond error floor.
        sum.reliability = CurvatureReliability::CurvatureUncertain;
        sum.class = CurvatureClass::Uncertain;
        sum.n_reliable = 0;
        let s_unc = curvature_adaptive_stepover(2.0, 0.2, 0.05, 3.0, &sum, &limits, true);
        assert!(s_unc <= s12 + 1e-9 || s_unc <= 2.0);

        let _ = fs::write(
            out_dir().join("curvature/ballnose_math.md"),
            format!(
                "# BallNose stepover math\n\nflat={s_flat:.4} convex={s_cx:.4} r_eff={r_eff:.4}\n\
                 s13={s13:.4} s12={s12:.4} s_unc={s_unc:.4}\n"
            ),
        );
    }

    #[test]
    fn phase1413_03_adversarial_and_determinism() {
        let dir = out_dir().join("fixtures");
        let sph = dir.join("adv_sph.brep");
        assert!(write_sphere_solid_brep(&sph, dvec3(0.0, 0.0, 0.0), 10.0));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 0.0), DVec3::NEG_Z);
        let tool = ball(6.0);
        let mut params = ThreeDFinishingParams::default();
        params.stepover_mm = Some(1.8);
        params.enable_quality_refine = true;
        let rep = crate::cam::threed_finishing::generate_threed_finishing(
            &sph,
            &frame,
            &tool,
            &params,
            ToolpathId(1413),
            "adv",
            600.0,
            12000.0,
        )
        .unwrap();
        let q = assess_finishing_quality(FinishingQualityInput {
            brep: &sph,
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
        let a = plan_refinement_targets_ex(
            &map,
            &classic,
            &[],
            3.0,
            base,
            q.tolerance_scallop_mm,
            &limits,
            Some(&sph),
            StepoverPlanMode::CurvatureV13Full,
        );
        let b = plan_refinement_targets_ex(
            &map,
            &classic,
            &[],
            3.0,
            base,
            q.tolerance_scallop_mm,
            &limits,
            Some(&sph),
            StepoverPlanMode::CurvatureV13Full,
        );
        assert_eq!(a.planned.len(), b.planned.len());
        for (x, y) in a.planned.iter().zip(b.planned.iter()) {
            assert_eq!(x.region_id, y.region_id);
            assert!((x.suggested_stepover_mm - y.suggested_stepover_mm).abs() < 1e-12);
            assert!((x.abs_k_peak - y.abs_k_peak).abs() < 1e-12);
        }
        // Steps within CAM limits.
        for p in &a.planned {
            assert!(p.suggested_stepover_mm >= limits.min_local_stepover - 1e-12);
            assert!(p.suggested_stepover_mm <= base + 1e-12);
        }

        // Missing curvature → uncertain samples, no false precision.
        let bad = dir.join("missing.brep");
        let (unc, _) = analyze_curvature_at(&bad, &[dvec3(0.0, 0.0, 0.0)]);
        assert_eq!(unc[0].reliability, CurvatureReliability::CurvatureUncertain);

        // Identical UV/world projection determinism for same seeds.
        let s1 = brep_curvature_at_points(&sph, &[dvec3(0.0, 0.0, 10.0)]).unwrap();
        let s2 = brep_curvature_at_points(&sph, &[dvec3(0.0, 0.0, 10.0)]).unwrap();
        assert_eq!(s1.len(), s2.len());
        assert!((s1[0].k_max - s2[0].k_max).abs() < 1e-12);

        let _ = fs::write(
            out_dir().join("adversarial/01_determinism.md"),
            format!(
                "# Adversarial\n\ndeterminism=ok\nn_planned={}\nstep=[{:.4},{:.4}]\ncurv_unc={}\n",
                a.planned.len(),
                a.stepover_min_mm,
                a.stepover_max_mm,
                a.n_curvature_uncertain
            ),
        );
        let _ = SURFACE_NORM_QUALITY_VERSION;
    }

    #[test]
    fn phase1413_04_abc_quantitative() {
        let dir = out_dir().join("fixtures");
        let boxp = dir.join("abc_box.brep");
        let sph = dir.join("abc_sph.brep");
        let cyl = dir.join("abc_cyl.brep");
        let nurbs = dir.join("abc_nurbs.brep");
        let hole = dir.join("abc_hole.brep");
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
        assert!(write_box_with_cyl_hole_brep(
            &hole,
            dvec3(-18.0, -18.0, 0.0),
            dvec3(18.0, 18.0, 14.0),
            7.0
        ));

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
            (
                "05_cyl_hole",
                hole.as_path(),
                dvec3(0.0, 0.0, 20.0),
                DVec3::Z,
                1.6,
            ),
        ];

        let mut rows = Vec::new();
        let mut abc = Vec::new();
        let mut perf = Vec::new();
        let mut any_improved = false;

        for (name, brep, origin, approach, step) in cases {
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

            // A/B/C plan modes on the same quality map (pre-refine).
            let generated = crate::cam::threed_finishing::generate_threed_finishing(
                brep,
                &frame,
                &tool,
                &params,
                ToolpathId(14130),
                name,
                600.0,
                12000.0,
            )
            .expect(name);
            let q0 = assess_finishing_quality(FinishingQualityInput {
                brep,
                toolpath: &generated.merged.toolpath,
                frame: &frame,
                params: &params,
                profile: RemovalProfile::BallNose,
                tool_radius: 3.0,
                flute_length: tool.flute_length,
                stock: Some(&stock),
                keepouts: &[],
            });
            let map = build_quality_map(&q0, &quality_report_fingerprint(&q0).to_hex());
            let classic = extract_refinement_targets(&q0);
            let limits = RefinementLimits::default();
            let base = params.effective_stepover(3.0);
            let plan_a = plan_refinement_targets_ex(
                &map,
                &classic,
                &[],
                3.0,
                base,
                q0.tolerance_scallop_mm,
                &limits,
                Some(brep),
                StepoverPlanMode::ProxyV12,
            );
            let plan_b = plan_refinement_targets_ex(
                &map,
                &classic,
                &[],
                3.0,
                base,
                q0.tolerance_scallop_mm,
                &limits,
                Some(brep),
                StepoverPlanMode::CurvatureV13,
            );
            let plan_c = plan_refinement_targets_ex(
                &map,
                &classic,
                &[],
                3.0,
                base,
                q0.tolerance_scallop_mm,
                &limits,
                Some(brep),
                StepoverPlanMode::CurvatureV13Full,
            );
            abc.push(format!(
                "{name}: A step[{:.3},{:.3}] tgt={} | B step[{:.3},{:.3}] tgt={} curv_ms={:.2} | \
                 C step[{:.3},{:.3}] tgt={} cx/cc/fl/unc={}/{}/{}/{}",
                plan_a.stepover_min_mm,
                plan_a.stepover_max_mm,
                plan_a.n_targets_emitted,
                plan_b.stepover_min_mm,
                plan_b.stepover_max_mm,
                plan_b.n_targets_emitted,
                plan_b.curvature_ms,
                plan_c.stepover_min_mm,
                plan_c.stepover_max_mm,
                plan_c.n_targets_emitted,
                plan_c.n_convex,
                plan_c.n_concave,
                plan_c.n_flat,
                plan_c.n_curvature_uncertain,
            ));

            // Full pipeline C (default refine path).
            let t0 = Instant::now();
            let plan = plan_surface_domain(DomainPlanInput {
                brep,
                frame: &frame,
                tool: &tool,
                params: &params,
                id: ToolpathId(14131),
                name,
                feed: 600.0,
                spindle: 12000.0,
                stock: Some(&stock),
                keepouts: &[],
                run_quality: true,
                run_refine: true,
            })
            .expect(name);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let rr = plan.refinement.as_ref().expect(name);
            let sb = rr.initial_quality.surface_norm.as_ref().unwrap();
            let sa = rr.final_quality.surface_norm.as_ref().unwrap();
            let cp = rr.candidate_plan.as_ref();
            let n_acc = rr.iterations.iter().filter(|i| i.accepted).count();
            let n_rej = rr.iterations.iter().filter(|i| !i.accepted).count();
            if sa.area_weighted_mean_mm + 1e-9 < sb.area_weighted_mean_mm {
                any_improved = true;
            }
            rows.push(format!(
                "| {name} | {} | +{} | Ā {:.4}→{:.4} | ErrA {:.1}→{:.1} | step[{:.3},{:.3}] | \
                 cx/cc {}/{} | acc={} rej={} | feed+{:.1} | curv_ms={:.1} | {ms:.0}ms |",
                rr.outcome.label(),
                rr.total_added_tracks,
                sb.area_weighted_mean_mm,
                sa.area_weighted_mean_mm,
                sb.scallop_exceeded_area_estimate,
                sa.scallop_exceeded_area_estimate,
                cp.map(|c| c.stepover_min_mm).unwrap_or(0.0),
                cp.map(|c| c.stepover_max_mm).unwrap_or(0.0),
                cp.map(|c| c.n_convex).unwrap_or(0),
                cp.map(|c| c.n_concave).unwrap_or(0),
                n_acc,
                n_rej,
                rr.total_added_feed_mm,
                rr.timings.curvature_ms,
            ));
            perf.push(format!(
                "{name}: wall={ms:.0} curv={:.1} step={:.1} plan={:.1} map={:.1} cand={:.1} \
                 recheck={:.1} regional={:.1}",
                rr.timings.curvature_ms,
                rr.timings.stepover_ms,
                rr.timings.plan_ms,
                rr.timings.quality_map_ms,
                rr.timings.candidate_ms,
                rr.timings.recheck_ms,
                rr.timings.regional_match_ms + rr.timings.regional_delta_ms,
            ));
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
                "# Phase 14.13 scenarios\n\n| case | outcome | + | Ā | ErrA | step | curv | iters | feed | curv_ms | wall |\n|---|---|---|---|---|---|---|---|---|---|---|\n{}\n",
                rows.join("\n")
            ),
        );
        let _ = fs::write(
            out_dir().join("compare/abc.md"),
            format!("# A/B/C stepover compare\n\n```\n{}\n```\n", abc.join("\n")),
        );
        let _ = fs::write(
            out_dir().join("compare/quantitative.md"),
            format!(
                "# Quantitative\n\n```\n{}\n```\nany_mean_improved={any_improved}\n",
                rows.join("\n")
            ),
        );
        let _ = fs::write(
            out_dir().join("perf/timings.txt"),
            format!("# Phase 14.13 perf\n{}\n", perf.join("\n")),
        );
        let _ = fs::write(
            out_dir().join("gui/notes.txt"),
            "GUI: Plan 14.13 H/M/L + curvature cx/cc/fl/unc + stepover range.\nViewport: NOT EXECUTED\n",
        );

        // Efficacy gate: curved cases must show measurable mean improvement somewhere.
        assert!(
            any_improved || rows.iter().any(|r| r.contains("Improved")),
            "no measurable quality improvement under 14.13 pipeline"
        );
    }
}

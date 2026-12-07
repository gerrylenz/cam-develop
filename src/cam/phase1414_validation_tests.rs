//! Phase 14.14 — material-side orientation-invariant curvature classification.

#[cfg(test)]
mod phase1414 {
    use crate::cad::occt_cyl::BrepPointClass;
    use crate::cad::occt_cyl::{
        write_box_solid_brep, write_box_with_cyl_hole_brep, write_box_with_sphere_pocket_brep,
        write_brep_shape_reversed, write_cone_solid_brep, write_cylinder_solid_brep,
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
        CurvatureClass, CurvatureReliability, MaterialSideStatus, RefineOutcome, RefinementLimits,
        StepoverPlanMode, analyze_curvature_at, analyze_curvature_at_ex, build_quality_map,
        classify_curvature, extract_refinement_targets, material_side_from_probes,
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
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_14");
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
        let mut t = CuttingToolSpec::end_mill(ToolId(74), "Ball1414", d);
        t.kind = ToolKind::BallMill;
        t.flute_length = d.max(16.0);
        t.overall_length = 50.0;
        t
    }

    #[test]
    fn phase1414_01_material_side_and_analytical() {
        let dir = out_dir().join("fixtures");
        let plane = dir.join("pl.brep");
        let sph = dir.join("sph.brep");
        let cyl = dir.join("cyl.brep");
        let hole = dir.join("hole.brep");
        let pocket = dir.join("pocket.brep");
        let cone = dir.join("cone.brep");
        let torus = dir.join("torus.brep");
        let shell = dir.join("shell.brep");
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
        assert!(write_box_with_cyl_hole_brep(
            &hole,
            dvec3(-20.0, -20.0, 0.0),
            dvec3(20.0, 20.0, 16.0),
            8.0
        ));
        assert!(write_box_with_sphere_pocket_brep(
            &pocket,
            dvec3(-25.0, -25.0, 0.0),
            dvec3(25.0, 25.0, 20.0),
            12.0
        ));
        assert!(write_cone_solid_brep(&cone, 10.0, 4.0, 18.0));
        assert!(write_torus_solid_brep(
            &torus,
            dvec3(0.0, 0.0, 0.0),
            14.0,
            4.0
        ));
        assert!(write_planar_bspline_face_brep(&shell, 30.0, 20.0, 0));

        assert_eq!(
            material_side_from_probes(BrepPointClass::Outside, BrepPointClass::Inside),
            MaterialSideStatus::ExteriorNormal
        );
        assert_eq!(
            material_side_from_probes(BrepPointClass::Inside, BrepPointClass::Outside),
            MaterialSideStatus::InteriorNormal
        );

        let mut report = String::from("# Analytical + material-side\n\n");
        let (pl, _) = analyze_curvature_at(&plane, &[dvec3(0.0, 0.0, 4.0)]);
        assert_eq!(pl[0].class, CurvatureClass::Flat);
        report.push_str(&format!(
            "plane: {} side={} oriented={}\n",
            pl[0].class.label(),
            pl[0].material_side.label(),
            pl[0].oriented_to_material
        ));

        let eq = 12.0 * std::f64::consts::FRAC_1_SQRT_2;
        let (ss, _) = analyze_curvature_at(&sph, &[dvec3(eq, eq, 0.0)]);
        assert_eq!(ss[0].class, CurvatureClass::Convex);
        assert!((ss[0].k_max + 1.0 / 12.0).abs() < 0.08);
        assert!(ss[0].material_side.unambiguous());
        report.push_str(&format!(
            "sphere_out: {} κ≈{:.5} side={} oriented={}\n",
            ss[0].class.label(),
            ss[0].k_max,
            ss[0].material_side.label(),
            ss[0].oriented_to_material
        ));

        let (pole, _) = analyze_curvature_at(&sph, &[dvec3(0.0, 0.0, 12.0)]);
        assert!(
            pole[0].reliability == CurvatureReliability::CurvatureUncertain
                || pole[0].class == CurvatureClass::Uncertain
        );
        report.push_str(&format!(
            "sphere_pole: {} rel={}\n",
            pole[0].class.label(),
            pole[0].reliability.label()
        ));

        let cxy = 8.0 * std::f64::consts::FRAC_1_SQRT_2;
        let (cy, _) = analyze_curvature_at(&cyl, &[dvec3(cxy, cxy, 10.0)]);
        assert_eq!(cy[0].class, CurvatureClass::Convex);
        report.push_str(&format!(
            "cyl_out: {} κmin={:.5} side={}\n",
            cy[0].class.label(),
            cy[0].k_min,
            cy[0].material_side.label()
        ));

        // Bore wall R=8 — must be Concave w.r.t. material.
        let hxy = 8.0 * std::f64::consts::FRAC_1_SQRT_2;
        let (ho, _) = analyze_curvature_at(&hole, &[dvec3(hxy, hxy, 8.0)]);
        assert_eq!(
            ho[0].class,
            CurvatureClass::Concave,
            "bore wall must be Concave: {:?}",
            ho[0]
        );
        assert!(
            ho[0].k_max > 1e-4 || ho[0].k_min > 1e-4,
            "bore κ should be positive: {:?}",
            ho[0]
        );
        report.push_str(&format!(
            "bore: {} κmax={:.5} κmin={:.5} side={} oriented={}\n",
            ho[0].class.label(),
            ho[0].k_max,
            ho[0].k_min,
            ho[0].material_side.label(),
            ho[0].oriented_to_material
        ));

        // Spherical pocket interior — sample below top face into pocket.
        let (pk, _) = analyze_curvature_at(&pocket, &[dvec3(0.0, 0.0, 8.0)]);
        report.push_str(&format!(
            "sph_pocket: {} κmax={:.5} κmin={:.5} side={} oriented={} rel={}\n",
            pk[0].class.label(),
            pk[0].k_max,
            pk[0].k_min,
            pk[0].material_side.label(),
            pk[0].oriented_to_material,
            pk[0].reliability.label()
        ));
        if pk[0].material_side.unambiguous() && pk[0].curvature_ok() {
            assert_eq!(
                pk[0].class,
                CurvatureClass::Concave,
                "inner sphere pocket: {:?}",
                pk[0]
            );
        }

        let (cn, _) = analyze_curvature_at(&cone, &[dvec3(7.0, 0.0, 9.0)]);
        report.push_str(&format!(
            "cone_out: {} side={}\n",
            cn[0].class.label(),
            cn[0].material_side.label()
        ));

        let (to, _) = analyze_curvature_at(&torus, &[dvec3(18.0, 0.0, 0.0)]);
        report.push_str(&format!(
            "torus_outer: {} κmax={:.5} κmin={:.5} side={}\n",
            to[0].class.label(),
            to[0].k_max,
            to[0].k_min,
            to[0].material_side.label()
        ));
        // Inner torus throat (toward center): often saddle or concave region.
        let (ti, _) = analyze_curvature_at(&torus, &[dvec3(10.0, 0.0, 0.0)]);
        report.push_str(&format!(
            "torus_inner: {} κmax={:.5} κmin={:.5} side={}\n",
            ti[0].class.label(),
            ti[0].k_max,
            ti[0].k_min,
            ti[0].material_side.label()
        ));

        // Open shell — no solid → Ambiguous / Uncertain.
        let (sh, _) = analyze_curvature_at(&shell, &[dvec3(15.0, 10.0, 0.0)]);
        assert!(
            !sh[0].material_side.unambiguous()
                || sh[0].reliability == CurvatureReliability::CurvatureUncertain,
            "open shell must not invent material side: {:?}",
            sh[0]
        );
        report.push_str(&format!(
            "open_shell: {} side={} rel={}\n",
            sh[0].class.label(),
            sh[0].material_side.label(),
            sh[0].reliability.label()
        ));

        // Saddle classification unit.
        assert_eq!(classify_curvature(0.1, -0.2, 1e-5), CurvatureClass::Saddle);

        let _ = fs::write(out_dir().join("curvature/analytical.md"), report);
    }

    trait SampOk {
        fn curvature_ok(&self) -> bool;
    }
    impl SampOk for crate::cam::threed_finishing::refine::LocalCurvatureSample {
        fn curvature_ok(&self) -> bool {
            self.k_max.abs() + self.k_min.abs() > 1e-6
        }
    }

    #[test]
    fn phase1414_02_orientation_invariance() {
        use crate::cam::threed_finishing::refine::{classify_curvature, orient_sample_to_material};
        let dir = out_dir().join("fixtures");
        let sph = dir.join("inv_sph.brep");
        let sph_r = dir.join("inv_sph_rev.brep");
        let hole = dir.join("inv_hole.brep");
        let hole_r = dir.join("inv_hole_rev.brep");
        assert!(write_sphere_solid_brep(&sph, dvec3(0.0, 0.0, 0.0), 10.0));
        assert!(write_brep_shape_reversed(&sph, &sph_r));
        assert!(write_box_with_cyl_hole_brep(
            &hole,
            dvec3(-18.0, -18.0, 0.0),
            dvec3(18.0, 18.0, 14.0),
            7.0
        ));
        assert!(write_brep_shape_reversed(&hole, &hole_r));

        let eq = 10.0 * std::f64::consts::FRAC_1_SQRT_2;
        let seed_s = dvec3(eq, eq, 0.0);
        let (a, _) = analyze_curvature_at(&sph, &[seed_s]);
        assert_eq!(a[0].class, CurvatureClass::Convex);
        assert_eq!(a[0].material_side, MaterialSideStatus::ExteriorNormal);

        // Forced InteriorNormal flip must invert Convex↔Concave (sign convention).
        let (n2, k1, k2, _m, _g, flipped) = orient_sample_to_material(
            a[0].point,
            a[0].normal,
            a[0].k_max,
            a[0].k_min,
            a[0].mean,
            a[0].gauss,
            MaterialSideStatus::InteriorNormal,
        );
        assert!(flipped);
        assert!(n2.dot(a[0].normal) < 0.0);
        assert_eq!(classify_curvature(k1, k2, 1e-5), CurvatureClass::Concave);

        // Whole-shape Reverse inverts material (complement): outer sphere → cavity of
        // the complement → Concave. That is geometrically correct, not a face-only flip.
        let (b, _) = analyze_curvature_at(&sph_r, &[seed_s]);
        assert_eq!(
            b[0].class,
            CurvatureClass::Concave,
            "reversed solid complement: {:?}",
            b[0]
        );

        let hx = 7.0 * std::f64::consts::FRAC_1_SQRT_2;
        let seed_h = dvec3(hx, hx, 7.0);
        let (ha, _) = analyze_curvature_at(&hole, &[seed_h]);
        let (hb, _) = analyze_curvature_at(&hole, &[seed_h]); // determinism
        assert_eq!(ha[0].class, CurvatureClass::Concave, "bore {:?}", ha[0]);
        assert_eq!(ha[0].class, hb[0].class);
        assert!((ha[0].k_max - hb[0].k_max).abs() < 1e-12);

        // 14.13 raw (no material orient) often mislabels bore as Convex.
        let (raw_a, _) = analyze_curvature_at_ex(&hole, &[seed_h], false);
        let (rev_bore, _) = analyze_curvature_at(&hole_r, &[seed_h]);
        let _ = fs::write(
            out_dir().join("curvature/orientation_invariance.md"),
            format!(
                "# Orientation invariance\n\n\
                 sphere_v14: {} side={}\n\
                 sphere_solid_reversed: {} (complement → cavity)\n\
                 forced_InteriorNormal_flip: Convex→{}\n\
                 bore_v14: {} oriented={} (determinism ok)\n\
                 bore_v13_raw: {}\n\
                 bore_solid_reversed: {}\n",
                a[0].class.label(),
                a[0].material_side.label(),
                b[0].class.label(),
                classify_curvature(k1, k2, 1e-5).label(),
                ha[0].class.label(),
                ha[0].oriented_to_material,
                raw_a[0].class.label(),
                rev_bore[0].class.label(),
            ),
        );
        // Material-side fix: raw may be Convex, oriented must be Concave.
        if raw_a[0].class == CurvatureClass::Convex {
            assert_eq!(ha[0].class, CurvatureClass::Concave);
        }
        let _ = SURFACE_NORM_QUALITY_VERSION;
    }

    #[test]
    fn phase1414_03_parameterization_invariance() {
        let dir = out_dir().join("fixtures");
        let mut lines = String::from("# UV parameterization invariance (planar BSpline)\n\n");
        for mode in [0, 1, 2, 3] {
            let p = dir.join(format!("nurbs_m{mode}.brep"));
            assert!(write_planar_bspline_face_brep(&p, 40.0, 24.0, mode));
            let (s, _) = analyze_curvature_at(&p, &[dvec3(20.0, 12.0, 0.0)]);
            lines.push_str(&format!(
                "mode{mode}: class={} κmax={:.6} κmin={:.6} side={} rel={}\n",
                s[0].class.label(),
                s[0].k_max,
                s[0].k_min,
                s[0].material_side.label(),
                s[0].reliability.label()
            ));
            // Geometry is a plane — class Flat or Uncertain (open shell), never Convex/Concave.
            assert!(
                matches!(s[0].class, CurvatureClass::Flat | CurvatureClass::Uncertain),
                "mode {mode}: {:?}",
                s[0]
            );
        }
        let _ = fs::write(
            out_dir().join("curvature/parameterization_invariance.md"),
            lines,
        );
    }

    #[test]
    fn phase1414_04_abcd_quantitative() {
        let dir = out_dir().join("fixtures");
        let boxp = dir.join("q_box.brep");
        let sph = dir.join("q_sph.brep");
        let cyl = dir.join("q_cyl.brep");
        let nurbs = dir.join("q_nurbs.brep");
        let hole = dir.join("q_hole.brep");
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
                "05_bore",
                hole.as_path(),
                dvec3(0.0, 0.0, 20.0),
                DVec3::Z,
                1.6,
            ),
        ];

        let mut abc = Vec::new();
        let mut rows = Vec::new();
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
            let generated = crate::cam::threed_finishing::generate_threed_finishing(
                brep,
                &frame,
                &tool,
                &params,
                ToolpathId(14140),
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
            let modes = [
                ("A", StepoverPlanMode::ProxyV12),
                ("B", StepoverPlanMode::CurvatureV13),
                ("C", StepoverPlanMode::CurvatureV13Full),
                ("D", StepoverPlanMode::CurvatureV14),
            ];
            let mut line = format!("{name}:");
            for (tag, mode) in modes {
                let p = plan_refinement_targets_ex(
                    &map,
                    &classic,
                    &[],
                    3.0,
                    base,
                    q0.tolerance_scallop_mm,
                    &limits,
                    Some(brep),
                    mode,
                );
                line.push_str(&format!(
                    " {tag} step[{:.3},{:.3}] cx/cc={}/{} unc_κ={}",
                    p.stepover_min_mm,
                    p.stepover_max_mm,
                    p.n_convex,
                    p.n_concave,
                    p.n_curvature_uncertain
                ));
            }
            abc.push(line);

            let t0 = Instant::now();
            let plan = plan_surface_domain(DomainPlanInput {
                brep,
                frame: &frame,
                tool: &tool,
                params: &params,
                id: ToolpathId(14141),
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
            if sa.area_weighted_mean_mm + 1e-9 < sb.area_weighted_mean_mm {
                any_improved = true;
            }
            rows.push(format!(
                "| {name} | {} | +{} | Ā {:.4}→{:.4} | ErrA {:.1}→{:.1} | cx/cc {}/{} | step[{:.3},{:.3}] | {ms:.0}ms |",
                rr.outcome.label(),
                rr.total_added_tracks,
                sb.area_weighted_mean_mm,
                sa.area_weighted_mean_mm,
                sb.scallop_exceeded_area_estimate,
                sa.scallop_exceeded_area_estimate,
                cp.map(|c| c.n_convex).unwrap_or(0),
                cp.map(|c| c.n_concave).unwrap_or(0),
                cp.map(|c| c.stepover_min_mm).unwrap_or(0.0),
                cp.map(|c| c.stepover_max_mm).unwrap_or(0.0),
            ));
            perf.push(format!(
                "{name}: wall={ms:.0} curv={:.1} step={:.1} plan={:.1}",
                rr.timings.curvature_ms, rr.timings.stepover_ms, rr.timings.plan_ms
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

        // Determinism on bore classification.
        let hx = 7.0 * std::f64::consts::FRAC_1_SQRT_2;
        let (d1, _) = analyze_curvature_at(&hole, &[dvec3(hx, hx, 7.0)]);
        let (d2, _) = analyze_curvature_at(&hole, &[dvec3(hx, hx, 7.0)]);
        assert_eq!(d1[0].class, d2[0].class);
        assert!((d1[0].k_max - d2[0].k_max).abs() < 1e-12);

        let _ = fs::write(
            out_dir().join("compare/abc.md"),
            format!("# A/B/C/D\n\n```\n{}\n```\n", abc.join("\n")),
        );
        let _ = fs::write(
            out_dir().join("compare/quantitative.md"),
            format!(
                "# Quantitative\n\n```\n{}\n```\nany_mean_improved={any_improved}\n",
                rows.join("\n")
            ),
        );
        let _ = fs::write(
            out_dir().join("tests/summary.md"),
            format!("# Phase 14.14\n\n{}\n", rows.join("\n")),
        );
        let _ = fs::write(
            out_dir().join("perf/timings.txt"),
            format!("# Phase 14.14 perf\n{}\n", perf.join("\n")),
        );
        let _ = fs::write(
            out_dir().join("gui/notes.txt"),
            "GUI: Plan 14.14 + curvature cx/cc. Viewport: NOT EXECUTED\n",
        );
        let _ = fs::write(
            out_dir().join("adversarial/determinism.md"),
            format!("bore class={} determinism=ok\n", d1[0].class.label()),
        );

        assert!(
            any_improved || rows.iter().any(|r| r.contains("Improved")),
            "expected measurable improvement on curved cases"
        );
    }
}

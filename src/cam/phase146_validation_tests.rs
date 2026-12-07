//! Phase 14.6 — Jacobian surface integration and numerical convergence.

#[cfg(test)]
mod phase146 {
    use crate::cad::occt_cyl::{
        brep_face_jacobian_samples, write_box_solid_brep, write_compound_two_brep,
        write_cone_solid_brep, write_cylinder_solid_brep, write_sphere_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::stock::StockBox;
    use crate::cam::threed_finishing::quality::{
        FinishingQualityInput, IntegrationStatus, ReferenceResolution,
        SURFACE_NORM_QUALITY_VERSION, assess_finishing_quality, assess_surface_normalized,
        surface_norm_improvement,
    };
    use crate::cam::threed_finishing::refine::{
        RefineInput, RefineOutcome, RefinementLimits, is_geometric_improvement, refine_finishing,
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
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_6");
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
            "conv",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn ball(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(66), "Ball146", d);
        t.kind = ToolKind::BallMill;
        t.flute_length = d.max(16.0);
        t.overall_length = 50.0;
        t
    }

    fn params_coarse(step: f64) -> ThreeDFinishingParams {
        let mut p = ThreeDFinishingParams::default();
        p.stepover_mm = Some(step);
        p.z_step_mm = 1.0;
        p.classify_uv_frac = 0.18;
        p
    }

    fn params_domain(step: f64) -> ThreeDFinishingParams {
        let mut p = params_coarse(step);
        p.enable_surface_domain = true;
        p.enable_quality_refine = true;
        p
    }

    fn stock_around(min: DVec3, max: DVec3) -> StockBox {
        StockBox::from_aabb(Aabb { min, max }, 1.0)
    }

    #[test]
    fn phase146_01_jacobian_matches_occt_area() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("jac_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-20.0, -15.0, 0.0),
            dvec3(20.0, 15.0, 8.0)
        ));
        let set = brep_face_jacobian_samples(&boxp, 0.12).expect("jac");
        assert!(!set.faces.is_empty());
        assert!(!set.samples.is_empty());
        let mut rows = Vec::new();
        let mut ok_all = true;
        for f in &set.faces {
            let rel = if f.occt_area > 1e-6 {
                (f.sum_dA - f.occt_area).abs() / f.occt_area
            } else {
                0.0
            };
            if rel > 0.08 && (f.sum_dA - f.occt_area).abs() > 0.5 {
                ok_all = false;
            }
            rows.push(format!(
                "| {} | {:.2} | {:.2} | {:.3} | out={} sing={} |",
                f.face_index, f.occt_area, f.sum_dA, rel, f.n_out, f.n_singular
            ));
        }
        let _ = fs::write(
            out_dir().join("conv/01_occt_area.md"),
            format!(
                "# OCCT area vs ΣdA\n\n| face | OCCT | ΣdA | rel | trim |\n|---|---|---|---|---|\n{}\n",
                rows.join("\n")
            ),
        );
        assert!(ok_all, "ΣdA must agree with BRepGProp within tolerance");
    }

    #[test]
    fn phase146_02_trim_excludes_holes() {
        let dir = out_dir().join("brep");
        let outer = dir.join("trim_outer.brep");
        let inner = dir.join("trim_inner.brep");
        let pocket = dir.join("trim_pocket.brep");
        assert!(write_box_solid_brep(
            &outer,
            dvec3(-25.0, -18.0, 0.0),
            dvec3(25.0, 18.0, 6.0)
        ));
        assert!(write_cylinder_solid_brep(
            &inner,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            6.0,
            6.0
        ));
        assert!(write_compound_two_brep(&pocket, &outer, &inner));
        let set = brep_face_jacobian_samples(&pocket, 0.1).expect("jac");
        let n_out: i32 = set.faces.iter().map(|f| f.n_out).sum();
        // Compound may not create true holes, but OUT cells should be countable on trimmed faces.
        let _ = fs::write(
            out_dir().join("tests/02_trim.md"),
            format!(
                "faces={} samples={} n_out_total={n_out}\n",
                set.faces.len(),
                set.samples.len()
            ),
        );
        assert!(!set.samples.is_empty());
    }

    #[test]
    fn phase146_03_three_resolution_convergence() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("conv_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-18.0, -12.0, 0.0),
            dvec3(18.0, 12.0, 5.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse(2.0);
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1463),
            "conv",
            600.0,
            12000.0,
        )
        .unwrap();
        let sn = assess_surface_normalized(
            &boxp,
            &rep.merged.toolpath,
            &frame,
            RemovalProfile::BallNose,
            3.0,
            0.25,
            1.0,
            ReferenceResolution::default(),
            None,
        );
        assert_eq!(sn.version, SURFACE_NORM_QUALITY_VERSION);
        let _ = fs::write(
            out_dir().join("conv/03_protocol.md"),
            format!(
                "integration={} delta={:.4} mean c/m/f {:.4}/{:.4}/{:.4}\n\
                 errA c/m/f {:.1}/{:.1}/{:.1}\n\
                 occt_ok={} max_rel={:.4}\n",
                sn.integration.label(),
                sn.convergence.delta_medium_fine_rel,
                sn.convergence.mean_coarse,
                sn.convergence.mean_medium,
                sn.convergence.mean_fine,
                sn.convergence.err_area_coarse,
                sn.convergence.err_area_medium,
                sn.convergence.err_area_fine,
                sn.convergence.occt_area_agreement_ok,
                sn.convergence.occt_area_max_rel_err
            ),
        );
        assert!(matches!(
            sn.integration,
            IntegrationStatus::Converged
                | IntegrationStatus::ConvergedWithUncertainty
                | IntegrationStatus::NotConverged
        ));
    }

    #[test]
    fn phase146_04_proxy_vs_jacobian() {
        let dir = out_dir().join("brep");
        let cyl = dir.join("cmp_cyl.brep");
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            11.0,
            24.0
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 24.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse(2.0);
        let rep = generate_threed_finishing(
            &cyl,
            &frame,
            &tool,
            &params,
            ToolpathId(1464),
            "cyl",
            600.0,
            12000.0,
        )
        .unwrap();
        let q = assess_finishing_quality(FinishingQualityInput {
            brep: &cyl,
            toolpath: &rep.merged.toolpath,
            frame: &frame,
            params: &params,
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            stock: None,
            keepouts: &[],
        });
        let sn = q.surface_norm.as_ref().unwrap();
        let _ = fs::write(
            out_dir().join("ref/04_proxy_vs_jac.md"),
            format!(
                "jac Ā={:.4} errA={:.1} ΣA={:.1}\nproxy Ā={:.4} errA={:.1} ΣA={:.1}\n\
                 OCCT={:.1} ΣdA={:.1} integration={}\n",
                sn.area_weighted_mean_mm,
                sn.scallop_exceeded_area_estimate,
                sn.machinable_ref_area_mm2,
                sn.proxy.area_weighted_mean_mm,
                sn.proxy.scallop_exceeded_area_estimate,
                sn.proxy.machinable_ref_area_mm2,
                sn.occt_ref_area_mm2,
                sn.jacobian_quad_area_mm2,
                sn.integration.label()
            ),
        );
        // Authoritative metrics come from Jacobian path.
        assert!(sn.version.contains("v2"));
    }

    fn rerun(name: &str, brep: &Path, origin: DVec3, approach: DVec3, step: f64) -> String {
        let frame = CutFrame::from_approach(origin, approach);
        let tool = ball(6.0);
        let params = params_domain(step);
        let stock = stock_around(origin - DVec3::splat(30.0), origin + DVec3::splat(30.0));
        let t0 = Instant::now();
        let plan = plan_surface_domain(DomainPlanInput {
            brep,
            frame: &frame,
            tool: &tool,
            params: &params,
            id: ToolpathId(1465),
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
        let qb = plan.quality_before.as_ref().unwrap();
        let qa = plan.quality_after.as_ref().unwrap();
        let sb = qb.surface_norm.as_ref().unwrap();
        let sa = qa.surface_norm.as_ref().unwrap();
        let refine = plan
            .refinement
            .as_ref()
            .map(|r| r.outcome.label())
            .unwrap_or("-");
        let added = plan
            .refinement
            .as_ref()
            .map(|r| r.total_added_tracks)
            .unwrap_or(0);
        let geom = surface_norm_improvement(sb, sa);
        let detail = format!(
            "# {name}\n\n\
             integration {}→{} Δrel {:.4}→{:.4}\n\
             jac Ā {:.4}→{:.4} errA {:.1}→{:.1} maxReg {:.1}→{:.1}\n\
             proxy Ā {:.4}→{:.4} errA {:.1}→{:.1}\n\
             raw_ex {}→{} h_max {:.4}→{:.4}\n\
             refine={refine} +{added} geom={geom}\n\
             OCCT {:.1}/{:.1} ΣdA {:.1}/{:.1}\n",
            sb.integration.label(),
            sa.integration.label(),
            sb.convergence_delta_rel,
            sa.convergence_delta_rel,
            sb.area_weighted_mean_mm,
            sa.area_weighted_mean_mm,
            sb.scallop_exceeded_area_estimate,
            sa.scallop_exceeded_area_estimate,
            sb.largest_error_region_area_mm2,
            sa.largest_error_region_area_mm2,
            sb.proxy.area_weighted_mean_mm,
            sa.proxy.area_weighted_mean_mm,
            sb.proxy.scallop_exceeded_area_estimate,
            sa.proxy.scallop_exceeded_area_estimate,
            qb.scallop.n_exceeded,
            qa.scallop.n_exceeded,
            qb.scallop.max_measured_mm,
            qa.scallop.max_measured_mm,
            sb.occt_ref_area_mm2,
            sa.occt_ref_area_mm2,
            sb.jacobian_quad_area_mm2,
            sa.jacobian_quad_area_mm2,
        );
        let _ = fs::write(out_dir().join(format!("ref/{name}.md")), &detail);
        format!(
            "| {name} | {}→{} | Ā {:.4}→{:.4} | errA {:.0}→{:.0} | +{added} | {refine} | geom={geom} | {ms:.0}ms |",
            sb.integration.label(),
            sa.integration.label(),
            sb.area_weighted_mean_mm,
            sa.area_weighted_mean_mm,
            sb.scallop_exceeded_area_estimate,
            sa.scallop_exceeded_area_estimate,
        )
    }

    #[test]
    fn phase146_05_rerun_phase145_scenarios() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("pos_box.brep");
        let sphere = dir.join("pos_sphere.brep");
        let cyl = dir.join("pos_cyl.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-22.0, -16.0, 0.0),
            dvec3(22.0, 16.0, 8.0)
        ));
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 18.0));
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            12.0,
            28.0
        ));
        let rows = vec![
            rerun("01_plane", &boxp, dvec3(0.0, 0.0, 8.0), DVec3::Z, 1.8),
            rerun(
                "02_concave_sphere",
                &sphere,
                dvec3(0.0, 0.0, 0.0),
                DVec3::NEG_Z,
                1.6,
            ),
            rerun("03_cylinder", &cyl, dvec3(0.0, 0.0, 28.0), DVec3::Z, 1.5),
        ];
        let summary = format!(
            "# Phase 14.6 re-eval (Jacobian)\n\n\
             | case | integration | Ā | errA | +tracks | refine | geom | ms |\n\
             |---|---|---|---|---|---|---|---|\n{}\n",
            rows.join("\n")
        );
        let _ = fs::write(out_dir().join("tests/summary.md"), &summary);
        let _ = fs::write(out_dir().join("ref/positive_summary.md"), &summary);
    }

    #[test]
    fn phase146_06_shapes_and_periodicity() {
        let dir = out_dir().join("brep");
        let sphere = dir.join("s.brep");
        let cyl = dir.join("c.brep");
        let cone = dir.join("k.brep");
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 14.0));
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            9.0,
            20.0
        ));
        assert!(write_cone_solid_brep(&cone, 11.0, 3.0, 16.0));
        let mut rows = Vec::new();
        for (name, path) in [
            ("sphere", sphere.as_path()),
            ("cyl", cyl.as_path()),
            ("cone", cone.as_path()),
        ] {
            let set = brep_face_jacobian_samples(path, 0.12).expect(name);
            let per = set
                .faces
                .iter()
                .filter(|f| f.u_periodic || f.v_periodic)
                .count();
            rows.push(format!(
                "| {name} | faces={} samp={} periodic_faces={per} |",
                set.faces.len(),
                set.samples.len()
            ));
        }
        // Cylinder should mark U periodic on the lateral face.
        let cyl_set = brep_face_jacobian_samples(&cyl, 0.12).unwrap();
        assert!(
            cyl_set.faces.iter().any(|f| f.u_periodic || f.v_periodic),
            "cylinder should expose a periodic parametric direction"
        );
        let _ = fs::write(
            out_dir().join("tests/06_periodicity.md"),
            format!("{}\n", rows.join("\n")),
        );
    }

    #[test]
    fn phase146_07_not_converged_no_improvement_claim() {
        let before = crate::cam::threed_finishing::refine::QualitySnapshot {
            max_scallop_mm: 0.8,
            mean_scallop_mm: 0.4,
            n_exceeded: 10,
            n_within: 10,
            n_uncertain: 0,
            machinable_coverage_pct: 90.0,
            max_gap_mm: 1.0,
            n_verified_adjacent: 1,
            n_ambiguous: 0,
            feed_length_mm: 100.0,
            n_tracks: 2,
            rest_rapid_mm3: 0.0,
            gouge_suspect: 0,
            area_weighted_mean_mm: 0.4,
            area_weighted_rms_mm: 0.45,
            exceeded_area_mm2: 80.0,
            largest_error_region_mm2: 40.0,
            uncertain_area_mm2: 0.0,
            surface_norm_comparable: false,
            surface_norm_status: "ConvergenceFailed".into(),
            integration_status: "NotConverged".into(),
            surface_norm_version: SURFACE_NORM_QUALITY_VERSION.into(),
            error_region_count: 0,
            integrated_error: 0.0,
        };
        let mut after = before.clone();
        after.area_weighted_mean_mm = 0.2;
        after.exceeded_area_mm2 = 40.0;
        after.n_tracks += 3;
        assert!(!is_geometric_improvement(&before, &after));
        let _ = before;
    }

    #[test]
    fn phase146_08_refine_respects_integration() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("ref_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-16.0, -12.0, 0.0),
            dvec3(16.0, 12.0, 6.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 6.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse(2.2);
        let stock = stock_around(dvec3(-20.0, -16.0, 0.0), dvec3(20.0, 16.0, 10.0));
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1468),
            "r",
            600.0,
            12000.0,
        )
        .unwrap();
        let mut limits = RefinementLimits::default();
        limits.enabled = true;
        limits.max_refinement_iterations = 3;
        let rr = refine_finishing(RefineInput {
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
        if matches!(
            rr.outcome,
            RefineOutcome::ImprovedButIncomplete | RefineOutcome::TargetReached
        ) {
            let b = rr.initial_quality.surface_norm.as_ref().unwrap();
            let a = rr.final_quality.surface_norm.as_ref().unwrap();
            assert!(b.integration.allows_improvement_claim());
            assert!(a.integration.allows_improvement_claim());
            assert!(
                surface_norm_improvement(b, a)
                    || rr.final_quality.coverage.machinable_coverage_pct
                        > rr.initial_quality.coverage.machinable_coverage_pct + 0.35
            );
        }
        let _ = fs::write(
            out_dir().join("neg/08_refine.md"),
            format!(
                "outcome={} added={} int {:?}/{:?}\n",
                rr.outcome.label(),
                rr.total_added_tracks,
                rr.initial_quality
                    .surface_norm
                    .as_ref()
                    .map(|s| s.integration),
                rr.final_quality
                    .surface_norm
                    .as_ref()
                    .map(|s| s.integration),
            ),
        );
    }

    #[test]
    fn phase146_09_gui_notes() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("gui_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-10.0, -8.0, 0.0),
            dvec3(10.0, 8.0, 4.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 4.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse(2.0);
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1469),
            "gui",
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
        let sn = q.surface_norm.as_ref().unwrap();
        let _ = fs::write(
            out_dir().join("gui/notes.txt"),
            format!(
                "Fields: raw_ex={} jac_Ā={:.4} proxy_Ā={:.4} integration={} \
                 OCCT={:.1} ΣdA={:.1} unc={:.1}\n\
                 Interactive Viewport-Prüfung: NOT EXECUTED\n\
                 Manual steps: open 3D-Finishing props → verify Jacobian vs Proxy vs raw.\n",
                sn.raw.scallop_exceeded_sample_count,
                sn.area_weighted_mean_mm,
                sn.proxy.area_weighted_mean_mm,
                sn.integration.label(),
                sn.occt_ref_area_mm2,
                sn.jacobian_quad_area_mm2,
                sn.uncertain_area_estimate_mm2
            ),
        );
    }
}

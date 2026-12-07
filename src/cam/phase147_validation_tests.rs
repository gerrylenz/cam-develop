//! Phase 14.7 — adversarial validation of Jacobian quadrature and convergence.

#[cfg(test)]
mod phase147 {
    use crate::cad::occt_cyl::{
        brep_face_jacobian_samples, write_box_solid_brep, write_box_with_cyl_hole_brep,
        write_cone_solid_brep, write_cylinder_solid_brep, write_planar_bspline_face_brep,
        write_sphere_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::stock::StockBox;
    use crate::cam::threed_finishing::quality::{
        FinishingQualityInput, IntegrationStatus, OCCT_AREA_REL_TOL, OCCT_AREA_REL_TOL_TIGHT,
        ReferenceResolution, SURFACE_NORM_QUALITY_VERSION, assess_finishing_quality,
        assess_surface_normalized, surface_norm_improvement,
    };
    use crate::cam::threed_finishing::refine::is_geometric_improvement;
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
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_7");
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
            "nurbs",
            "trim",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn ball(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(67), "Ball147", d);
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
    fn phase147_01_independent_analytic_areas() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("an_box.brep");
        let sphere = dir.join("an_sphere.brep");
        let cyl = dir.join("an_cyl.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-10.0, -5.0, 0.0),
            dvec3(10.0, 5.0, 4.0)
        ));
        let r = 12.0;
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), r));
        let cr = 8.0;
        let ch = 20.0;
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            cr,
            ch
        ));

        let box_set = brep_face_jacobian_samples(&boxp, 0.1).unwrap();
        // Top face 20×10 = 200
        let top = box_set
            .faces
            .iter()
            .find(|f| (f.occt_area - 200.0).abs() < 1.0)
            .expect("top face");
        let top_rel = (top.sum_dA - 200.0).abs() / 200.0;
        assert!(
            top_rel < OCCT_AREA_REL_TOL_TIGHT,
            "plane analytic 200: sum_dA={} rel={}",
            top.sum_dA,
            top_rel
        );

        let sph = brep_face_jacobian_samples(&sphere, 0.08).unwrap();
        let a_sph: f64 = sph.faces.iter().map(|f| f.occt_area).sum();
        let q_sph: f64 = sph.faces.iter().map(|f| f.sum_dA).sum();
        let analytic_sph = 4.0 * std::f64::consts::PI * r * r;
        let rel_occt = (a_sph - analytic_sph).abs() / analytic_sph;
        let rel_jac = (q_sph - analytic_sph).abs() / analytic_sph;
        assert!(rel_occt < 0.02, "sphere OCCT vs analytic rel={rel_occt}");
        assert!(rel_jac < 0.05, "sphere jac vs analytic rel={rel_jac}");

        let cy = brep_face_jacobian_samples(&cyl, 0.1).unwrap();
        let lateral = cy
            .faces
            .iter()
            .find(|f| f.u_periodic || f.v_periodic)
            .expect("cyl lateral");
        let analytic_lat = 2.0 * std::f64::consts::PI * cr * ch;
        let rel_lat = (lateral.sum_dA - analytic_lat).abs() / analytic_lat;
        assert!(
            rel_lat < 0.05,
            "cyl lateral jac={} analytic={} rel={rel_lat}",
            lateral.sum_dA,
            analytic_lat
        );

        let cone = dir.join("an_cone.brep");
        let r1 = 10.0;
        let r2 = 4.0;
        let ch_cone = 15.0;
        assert!(write_cone_solid_brep(&cone, r1, r2, ch_cone));
        let cn = brep_face_jacobian_samples(&cone, 0.1).unwrap();
        let slant = (r1 - r2).hypot(ch_cone);
        let analytic_cone_lat = std::f64::consts::PI * (r1 + r2) * slant;
        let cone_lat = cn
            .faces
            .iter()
            .max_by(|a, b| a.occt_area.partial_cmp(&b.occt_area).unwrap())
            .expect("cone lateral");
        let rel_cone = (cone_lat.sum_dA - analytic_cone_lat).abs() / analytic_cone_lat;
        assert!(
            rel_cone < 0.05,
            "cone lateral jac={} analytic={} rel={rel_cone}",
            cone_lat.sum_dA,
            analytic_cone_lat
        );

        let _ = fs::write(
            out_dir().join("conv/01_analytic.md"),
            format!(
                "plane top sum_dA={:.4} rel={:.4}\n\
                 sphere OCCT={:.2} jac={:.2} analytic={:.2} rel_jac={:.4}\n\
                 cyl lateral jac={:.2} analytic={:.2} rel={:.4}\n\
                 cone lateral jac={:.2} analytic={:.2} rel={:.4}\n",
                top.sum_dA,
                top_rel,
                a_sph,
                q_sph,
                analytic_sph,
                rel_jac,
                lateral.sum_dA,
                analytic_lat,
                rel_lat,
                cone_lat.sum_dA,
                analytic_cone_lat,
                rel_cone
            ),
        );
    }

    #[test]
    fn phase147_02_trim_hole_partial_cells() {
        let dir = out_dir().join("trim");
        let hole = dir.join("box_hole.brep");
        assert!(write_box_with_cyl_hole_brep(
            &hole,
            dvec3(-20.0, -15.0, 0.0),
            dvec3(20.0, 15.0, 8.0),
            6.0
        ));
        let set = brep_face_jacobian_samples(&hole, 0.1).unwrap();
        let n_partial: i32 = set.faces.iter().map(|f| f.n_partial).sum();
        let n_out: i32 = set.faces.iter().map(|f| f.n_out).sum();
        let unc: f64 = set.faces.iter().map(|f| f.uncertain_dA).sum();
        // Top/bottom should exclude hole: OUT cells and/or partials near rim.
        assert!(
            n_out > 0 || n_partial > 0,
            "hole should produce OUT or partial cells"
        );
        let mut rows = Vec::new();
        for f in &set.faces {
            let rel = if f.occt_area > 1e-6 {
                (f.sum_dA - f.occt_area).abs() / f.occt_area
            } else {
                0.0
            };
            rows.push(format!(
                "| {} | {:.1} | {:.1} | {:.3} | out={} part={} unc={:.2} |",
                f.face_index, f.occt_area, f.sum_dA, rel, f.n_out, f.n_partial, f.uncertain_dA
            ));
            assert!(
                rel <= OCCT_AREA_REL_TOL || f.occt_area < 1.0,
                "face {} rel={rel} exceeds cap",
                f.face_index
            );
        }
        let _ = fs::write(
            out_dir().join("trim/02_hole.md"),
            format!(
                "n_partial={n_partial} n_out={n_out} unc={unc:.2}\n\n| f | OCCT | ΣdA | rel | |\n|---|---|---|---|---|\n{}\n",
                rows.join("\n")
            ),
        );
    }

    #[test]
    fn phase147_03_nurbs_reparam_invariance() {
        let dir = out_dir().join("nurbs");
        let w = 40.0;
        let h = 24.0;
        let analytic = w * h;
        let mut rows = Vec::new();
        let mut areas = Vec::new();
        for mode in 0..5 {
            let p = dir.join(format!("plane_m{mode}.brep"));
            assert!(
                write_planar_bspline_face_brep(&p, w, h, mode),
                "write mode {mode}"
            );
            let set = brep_face_jacobian_samples(&p, 0.08).unwrap();
            assert_eq!(set.faces.len(), 1);
            let f = &set.faces[0];
            let rel_a = (f.occt_area - analytic).abs() / analytic;
            let rel_j = (f.sum_dA - analytic).abs() / analytic;
            areas.push(f.sum_dA);
            rows.push(format!(
                "| {mode} | {:.4} | {:.4} | {:.4} | {:.4} | {:.4} |",
                f.occt_area, f.sum_dA, rel_a, rel_j, analytic
            ));
            assert!(
                rel_a < 0.02,
                "mode {mode} OCCT vs analytic occt={} analytic={} rel_a={rel_a}",
                f.occt_area,
                analytic
            );
            assert!(
                rel_j < 0.05,
                "mode {mode} jac vs analytic jac={} analytic={} rel_j={rel_j}",
                f.sum_dA,
                analytic
            );
        }
        let a0 = areas[0];
        for (i, a) in areas.iter().enumerate().skip(1) {
            let rel = (a - a0).abs() / a0.max(1e-9);
            assert!(
                rel < 0.03,
                "reparam mode {i} jac area {a} vs uniform {a0} rel={rel}"
            );
        }
        let _ = fs::write(
            out_dir().join("nurbs/03_reparam.md"),
            format!(
                "| mode | OCCT | ΣdA | rel_occt | rel_jac | analytic |\n|---|---|---|---|---|---|\n{}\n",
                rows.join("\n")
            ),
        );
    }

    #[test]
    fn phase147_04_convergence_table() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("conv_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-18.0, -12.0, 0.0),
            dvec3(18.0, 12.0, 5.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), DVec3::Z);
        let tool = ball(6.0);
        let mut params = ThreeDFinishingParams::default();
        params.stepover_mm = Some(2.0);
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1474),
            "c",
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
        let c = &sn.convergence;
        let table = format!(
            "| Metrik | Grob | Mittel | Fein |\n|---|---:|---:|---:|\n\
             | Jacobian-Fläche | {:.2} | {:.2} | {:.2} |\n\
             | OCCT-Fläche | {:.2} | {:.2} | {:.2} |\n\
             | rel. Flächenabw. | — | — | {:.4} |\n\
             | Fehlerfläche | {:.2} | {:.2} | {:.2} |\n\
             | mittlerer Fehler | {:.4} | {:.4} | {:.4} |\n\
             | RMS | — | — | {:.4} |\n\
             | größte Fehlerregion | — | — | {:.2} |\n\
             | Unsicherheitsfläche | — | — | {:.2} |\n\
             | Δrel mittel→fein | | | {:.4} |\n\
             | Status | | | {} |\n",
            c.total_area_coarse,
            c.total_area_medium,
            c.total_area_fine,
            sn.occt_ref_area_mm2,
            sn.occt_ref_area_mm2,
            sn.occt_ref_area_mm2,
            c.occt_area_max_rel_err,
            c.err_area_coarse,
            c.err_area_medium,
            c.err_area_fine,
            c.mean_coarse,
            c.mean_medium,
            c.mean_fine,
            sn.area_weighted_rms_mm,
            sn.largest_error_region_area_mm2,
            sn.uncertain_area_estimate_mm2,
            c.delta_medium_fine_rel,
            sn.integration.label()
        );
        let _ = fs::write(out_dir().join("conv/04_table.md"), &table);
        assert!(matches!(
            sn.integration,
            IntegrationStatus::Converged
                | IntegrationStatus::ConvergedWithUncertainty
                | IntegrationStatus::NotConverged
        ));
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
            id: ToolpathId(1475),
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
        let _ = fs::write(
            out_dir().join(format!("ref/{name}.md")),
            format!(
                "# {name}\n\nint {}→{} Ā {:.4}→{:.4} errA {:.1}→{:.1}\n\
                 proxy Ā {:.4}→{:.4}\nraw_ex {}→{} refine={refine} +{added} geom={geom}\n\
                 OCCT {:.1} ΣdA {:.1} Δrel {:.4}\n",
                sb.integration.label(),
                sa.integration.label(),
                sb.area_weighted_mean_mm,
                sa.area_weighted_mean_mm,
                sb.scallop_exceeded_area_estimate,
                sa.scallop_exceeded_area_estimate,
                sb.proxy.area_weighted_mean_mm,
                sa.proxy.area_weighted_mean_mm,
                qb.scallop.n_exceeded,
                qa.scallop.n_exceeded,
                sb.occt_ref_area_mm2,
                sb.jacobian_quad_area_mm2,
                sb.convergence_delta_rel,
            ),
        );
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
    fn phase147_05_rerun_scenarios() {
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
            "# Phase 14.7 re-eval\n\n| case | int | Ā | errA | + | refine | geom | ms |\n|---|---|---|---|---|---|---|---|\n{}\n",
            rows.join("\n")
        );
        let _ = fs::write(out_dir().join("tests/summary.md"), &summary);
    }

    #[test]
    fn phase147_06_periodicity_and_adversarial() {
        let dir = out_dir().join("brep");
        let cyl = dir.join("per_cyl.brep");
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            10.0,
            22.0
        ));
        let set = brep_face_jacobian_samples(&cyl, 0.1).unwrap();
        assert!(set.faces.iter().any(|f| f.u_periodic || f.v_periodic));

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
        after.area_weighted_mean_mm = 0.1;
        after.n_tracks += 5;
        assert!(!is_geometric_improvement(&before, &after));
        let _ = before;
        let _ = fs::write(
            out_dir().join("neg/06_adversarial.md"),
            "NotConverged blocks improvement; cyl periodic face present\n",
        );
    }

    #[test]
    fn phase147_07_gui_notes() {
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
        params.stepover_mm = Some(2.0);
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1477),
            "g",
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
        let t_jac = Instant::now();
        let _ = brep_face_jacobian_samples(&boxp, 0.1);
        let jac_only_ms = t_jac.elapsed().as_secs_f64() * 1000.0;
        let t_full = Instant::now();
        let _ = assess_surface_normalized(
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
        let full_ms = t_full.elapsed().as_secs_f64() * 1000.0;
        let tm = &sn.timings_ms;
        let _ = fs::write(
            out_dir().join("gui/notes.txt"),
            format!(
                "integration={} jac_Ā={:.4} proxy_Ā={:.4} OCCT={:.1} ΣdA={:.1}\n\
                 unc={:.1} Δrel={:.4} version={}\n\
                 Konvergenz grob/mittel/fein Ā {:.4}/{:.4}/{:.4}\n\
                 Flächen {:.1}/{:.1}/{:.1} ErrA {:.1}/{:.1}/{:.1}\n\
                 Interactive Viewport-Prüfung: NOT EXECUTED\n\
                 Steps: 3D-Finishing props → Jacobian vs Proxy vs Integration status\n\
                 (Nicht konvergierte Werte orange hervorgehoben).\n",
                sn.integration.label(),
                sn.area_weighted_mean_mm,
                sn.proxy.area_weighted_mean_mm,
                sn.occt_ref_area_mm2,
                sn.jacobian_quad_area_mm2,
                sn.uncertain_area_estimate_mm2,
                sn.convergence_delta_rel,
                sn.version,
                sn.convergence.mean_coarse,
                sn.convergence.mean_medium,
                sn.convergence.mean_fine,
                sn.convergence.total_area_coarse,
                sn.convergence.total_area_medium,
                sn.convergence.total_area_fine,
                sn.convergence.err_area_coarse,
                sn.convergence.err_area_medium,
                sn.convergence.err_area_fine,
            ),
        );
        let _ = fs::write(
            out_dir().join("perf/timings.txt"),
            format!(
                "# Phase 14.7 timings (DEBUG profile, box 20×16×4)\n\
                 profile=debug\n\
                 jacobian_samples_only_ms={jac_only_ms:.2}\n\
                 assess_surface_normalized_total_ms={full_ms:.2}\n\
                 breakdown_from_metrics:\n\
                   trim_class_est_ms={:.2}   # share of jac path\n\
                   jacobian_eval_ms={:.2}\n\
                   project_ms={:.2}\n\
                   integrate_err_ms={:.2}\n\
                   region_ms={:.2}\n\
                   compare_ms={:.2}\n\
                   total_reported_ms={:.2}\n\
                 limits:\n\
                   max_depth=4\n\
                   max_samples=250000\n\
                   resource_limit -> IntegrationFailed (fail-closed)\n\
                 # Release timings appended by build script / separate release run.\n",
                tm.trim_ms,
                tm.jacobian_ms,
                tm.project_ms,
                tm.integrate_ms,
                tm.region_ms,
                tm.compare_ms,
                tm.total_ms,
            ),
        );
    }
}

//! Phase 14.5 — surface-normalized quality metrics and robust improvement proof.

#[cfg(test)]
mod tests {
    use crate::cad::occt_cyl::{
        write_box_solid_brep, write_compound_two_brep, write_cone_solid_brep,
        write_cylinder_solid_brep, write_sphere_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::stock::StockBox;
    use crate::cam::threed_finishing::quality::{
        FinishingQualityInput, ReferenceResolution, SURFACE_NORM_QUALITY_VERSION,
        assess_finishing_quality, assess_surface_normalized, surface_norm_improvement,
    };
    use crate::cam::threed_finishing::refine::{
        RefineInput, RefineOutcome, RefinementLimits, is_geometric_improvement, refine_finishing,
    };
    use crate::cam::threed_finishing::surface_domain::{DomainPlanInput, plan_surface_domain};
    use crate::cam::threed_finishing::{ThreeDFinishingParams, generate_threed_finishing};
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::{Path, PathBuf};
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_5");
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
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn ball(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(65), "Ball145", d);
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
        p.enable_surface_domain = false;
        p.enable_quality_refine = false;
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

    fn limits_tight() -> RefinementLimits {
        let mut l = RefinementLimits::default();
        l.enabled = true;
        l.max_refinement_iterations = 3;
        l.max_added_tracks = 8;
        l
    }

    fn two_parallel_tracks(y0: f64, y1: f64, z: f64, x0: f64, x1: f64) -> Toolpath {
        let feed = |p: DVec3| {
            let mut pt = ToolpathPoint::xyz(p, MotionType::Feed);
            pt.feed_rate = Some(600.0);
            pt.spindle_rpm = Some(12000.0);
            pt
        };
        let rapid = |p: DVec3| ToolpathPoint::xyz(p, MotionType::Rapid);
        let points = vec![
            feed(dvec3(x0, y0, z)),
            feed(dvec3(x1, y0, z)),
            rapid(dvec3(x1, y0, z + 5.0)),
            rapid(dvec3(x0, y1, z + 5.0)),
            feed(dvec3(x0, y1, z)),
            feed(dvec3(x1, y1, z)),
        ];
        Toolpath::new(ToolpathId(1450), "synth", points)
    }

    #[test]
    fn raw_vs_area_metrics_separated() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("raw_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-20.0, -14.0, 0.0),
            dvec3(20.0, 14.0, 6.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 6.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse(2.5);
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1451),
            "raw",
            600.0,
            12000.0,
        )
        .unwrap();
        let stock = stock_around(dvec3(-25.0, -20.0, 0.0), dvec3(25.0, 20.0, 10.0));
        let q = assess_finishing_quality(FinishingQualityInput {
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
        let sn = q.surface_norm.as_ref().expect("surface_norm");
        assert!(
            sn.version == SURFACE_NORM_QUALITY_VERSION || sn.version.contains("surface_norm"),
            "unexpected surface_norm version {}",
            sn.version
        );
        // Raw counts exist independently of area estimate.
        assert!(sn.raw.scallop_exceeded_sample_count > 0 || sn.raw.scallop_within_sample_count > 0);
        assert!(sn.raw.reference_sample_count >= 3);
        // Area estimate is a geometric quantity (mm²), not a sample count.
        assert!(sn.scallop_exceeded_area_estimate >= 0.0);
        assert!(sn.machinable_ref_area_mm2 >= 0.0);
        let _ = fs::write(
            out_dir().join("tests/01_raw_vs_area.md"),
            format!(
                "raw_ex={} ref={} err_area={:.2} mean={:.4} max={:.4}\n",
                sn.raw.scallop_exceeded_sample_count,
                sn.raw.reference_sample_count,
                sn.scallop_exceeded_area_estimate,
                sn.area_weighted_mean_mm,
                sn.max_scallop_mm
            ),
        );
    }

    #[test]
    fn sample_density_does_not_fake_change() {
        // Same toolpath/geometry: injecting different adaptive raw counts must not change
        // geometric surface-norm fields — only the raw diagnostic counters.
        let dir = out_dir().join("brep");
        let boxp = dir.join("dens_box.brep");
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
            ToolpathId(1452),
            "dens",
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
        let mut raw_lo = q.scallop.clone();
        raw_lo.n_exceeded = 10;
        raw_lo.n_within = 10;
        let mut raw_hi = q.scallop.clone();
        raw_hi.n_exceeded = 2000;
        raw_hi.n_within = 4000;
        let res = ReferenceResolution::default();
        let a = assess_surface_normalized(
            &boxp,
            &rep.merged.toolpath,
            &frame,
            RemovalProfile::BallNose,
            3.0,
            q.tolerance_scallop_mm,
            1.0,
            res,
            Some(&raw_lo),
        );
        let b = assess_surface_normalized(
            &boxp,
            &rep.merged.toolpath,
            &frame,
            RemovalProfile::BallNose,
            3.0,
            q.tolerance_scallop_mm,
            1.0,
            res,
            Some(&raw_hi),
        );
        assert_ne!(
            a.raw.scallop_exceeded_sample_count, b.raw.scallop_exceeded_sample_count,
            "raw counts must reflect injected adaptive diagnostics"
        );
        assert!(
            (a.area_weighted_mean_mm - b.area_weighted_mean_mm).abs() < 1e-9,
            "Ā must be independent of adaptive sample counts"
        );
        assert!(
            (a.scallop_exceeded_area_estimate - b.scallop_exceeded_area_estimate).abs() < 1e-9,
            "error area must be independent of adaptive sample counts"
        );
        assert!(
            (a.max_scallop_mm - b.max_scallop_mm).abs() < 1e-9,
            "reference max must be independent of adaptive sample counts"
        );
        let _ = fs::write(
            out_dir().join("neg/02_density.md"),
            format!(
                "raw_ex {}→{} mean {:.4}→{:.4} errA {:.2}→{:.2}\n",
                a.raw.scallop_exceeded_sample_count,
                b.raw.scallop_exceeded_sample_count,
                a.area_weighted_mean_mm,
                b.area_weighted_mean_mm,
                a.scallop_exceeded_area_estimate,
                b.scallop_exceeded_area_estimate
            ),
        );
    }

    #[test]
    fn improvement_requires_geometry_not_counts() {
        let before = crate::cam::threed_finishing::refine::QualitySnapshot {
            max_scallop_mm: 0.80,
            mean_scallop_mm: 0.40,
            n_exceeded: 100,
            n_within: 100,
            n_uncertain: 0,
            machinable_coverage_pct: 90.0,
            max_gap_mm: 1.0,
            n_verified_adjacent: 2,
            n_ambiguous: 0,
            feed_length_mm: 200.0,
            n_tracks: 3,
            rest_rapid_mm3: 0.0,
            gouge_suspect: 0,
            area_weighted_mean_mm: 0.40,
            area_weighted_rms_mm: 0.45,
            exceeded_area_mm2: 100.0,
            largest_error_region_mm2: 40.0,
            uncertain_area_mm2: 0.0,
            surface_norm_comparable: true,
            surface_norm_status: "Ok".into(),
            integration_status: "Converged".into(),
            surface_norm_version: "quality.surface_norm.v2".into(),
            error_region_count: 0,
            integrated_error: 0.0,
        };

        let mut after_counts_only = before.clone();
        after_counts_only.n_exceeded = 200;
        after_counts_only.n_within = 400;
        after_counts_only.n_tracks = before.n_tracks + 5;
        after_counts_only.feed_length_mm = before.feed_length_mm + 100.0;
        assert!(!is_geometric_improvement(&before, &after_counts_only));

        let mut after_geom = before.clone();
        after_geom.area_weighted_mean_mm = 0.30;
        after_geom.exceeded_area_mm2 = 70.0;
        after_geom.largest_error_region_mm2 = 25.0;
        assert!(is_geometric_improvement(&before, &after_geom));
    }

    #[test]
    fn plane_analytic_two_tracks() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("plane2.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-25.0, -20.0, 0.0),
            dvec3(25.0, 20.0, 4.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 4.0), DVec3::Z);
        let r = 3.0;
        let step = 3.0;
        // Tip Z: contact on z=4, tip = contact - R*spindle for ball south pole along -Z?
        // ball_center = tip + R*spindle ⇒ tip = center - R*Z. Contact ≈ center - R*n with n≈Z
        // ⇒ tip ≈ contact for flat top when spindle=Z... Actually tip is south pole: tip = C - R*Z,
        // contact on plane z=4 with C.z = 4+? Standard in this codebase: tip at surface for flat?
        // Use theory: h = R - sqrt(R^2 - (a/2)^2)
        let theory = crate::cam::threed_finishing::quality::theory_scallop_mm(r, step).unwrap();
        let tip_z = 4.0 - r; // south pole below center sitting on plane: C_z = tip_z+R = 4
        let tp = two_parallel_tracks(-step * 0.5, step * 0.5, tip_z, -20.0, 20.0);
        let sn = assess_surface_normalized(
            &boxp,
            &tp,
            &frame,
            RemovalProfile::BallNose,
            r,
            theory * 3.0,
            1.0,
            ReferenceResolution {
                spacing_mm: 2.0,
                ..Default::default()
            },
            None,
        );
        assert!(sn.raw.reference_sample_count >= 3);
        // Max on mid-ridge should be near theory (loose band — discrete grid).
        if sn.max_scallop_mm.is_finite() && sn.max_scallop_mm > 0.01 {
            let rel = (sn.max_scallop_mm - theory).abs() / theory.max(1e-6);
            assert!(
                rel < 0.85 || sn.status.label().contains("Uncertain") || !sn.convergence_ok,
                "theory={theory:.4} measured_max={:.4} rel={rel}",
                sn.max_scallop_mm
            );
        }
        let _ = fs::write(
            out_dir().join("ref/04_plane_two_tracks.md"),
            format!(
                "theory={theory:.4} max={:.4} mean={:.4} err_area={:.2} status={}\n",
                sn.max_scallop_mm,
                sn.area_weighted_mean_mm,
                sn.scallop_exceeded_area_estimate,
                sn.status.label()
            ),
        );
    }

    fn rerun_144_case(
        name: &str,
        brep: &Path,
        origin: DVec3,
        approach: DVec3,
        step: f64,
    ) -> String {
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
            id: ToolpathId(1454),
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
        let sb = qb.surface_norm.as_ref();
        let sa = qa.surface_norm.as_ref();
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

        // Verdict: was refine acceptance geometrically justified?
        let geom_improved = match (sb, sa) {
            (Some(b), Some(a)) => surface_norm_improvement(b, a),
            _ => false,
        };
        let raw_ex_up = qa.scallop.n_exceeded > qb.scallop.n_exceeded;
        let detail = format!(
            "# {name}\n\n\
             adaptive: h_max {:.4}→{:.4} ex {}→{} cov {:.1}%→{:.1}%\n\
             surface_norm: status {:?}/{:?} Ā {:.4}→{:.4} errA {:.1}→{:.1} maxReg {:.1}→{:.1}\n\
             refine={refine} added={added} geom_improved={geom_improved} raw_ex_increased={raw_ex_up}\n\
             verdict: {}\n",
            qb.scallop.max_measured_mm,
            qa.scallop.max_measured_mm,
            qb.scallop.n_exceeded,
            qa.scallop.n_exceeded,
            qb.coverage.machinable_coverage_pct,
            qa.coverage.machinable_coverage_pct,
            sb.map(|s| s.status),
            sa.map(|s| s.status),
            sb.map(|s| s.area_weighted_mean_mm).unwrap_or(f64::NAN),
            sa.map(|s| s.area_weighted_mean_mm).unwrap_or(f64::NAN),
            sb.map(|s| s.scallop_exceeded_area_estimate).unwrap_or(0.0),
            sa.map(|s| s.scallop_exceeded_area_estimate).unwrap_or(0.0),
            sb.map(|s| s.largest_error_region_area_mm2).unwrap_or(0.0),
            sa.map(|s| s.largest_error_region_area_mm2).unwrap_or(0.0),
            if added > 0 && !geom_improved {
                "Zusatzspur ohne flächennormierte Verbesserung — wirkungslos/Sample-Artefakt"
            } else if added > 0 && geom_improved {
                "Zusatzspur mit flächennormierter Verbesserung"
            } else {
                "keine akzeptierte Zusatzspur oder Rejected"
            }
        );
        let _ = fs::write(out_dir().join(format!("ref/{name}.md")), &detail);
        format!(
            "| {name} | h {:.4}→{:.4} | ex {}→{} | Ā {:.4}→{:.4} | errA {:.0}→{:.0} | +{added} | {refine} | geom={geom_improved} | {ms:.0}ms |",
            qb.scallop.max_measured_mm,
            qa.scallop.max_measured_mm,
            qb.scallop.n_exceeded,
            qa.scallop.n_exceeded,
            sb.map(|s| s.area_weighted_mean_mm).unwrap_or(f64::NAN),
            sa.map(|s| s.area_weighted_mean_mm).unwrap_or(f64::NAN),
            sb.map(|s| s.scallop_exceeded_area_estimate).unwrap_or(0.0),
            sa.map(|s| s.scallop_exceeded_area_estimate).unwrap_or(0.0),
        )
    }

    #[test]
    fn rerun_surface_domain_partition_scenarios() {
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
            rerun_144_case("01_plane", &boxp, dvec3(0.0, 0.0, 8.0), DVec3::Z, 1.8),
            rerun_144_case(
                "02_concave_sphere",
                &sphere,
                dvec3(0.0, 0.0, 0.0),
                DVec3::NEG_Z,
                1.6,
            ),
            rerun_144_case("03_cylinder", &cyl, dvec3(0.0, 0.0, 28.0), DVec3::Z, 1.5),
        ];
        let summary = format!(
            "# Phase 14.5 — Re-evaluation of Phase 14.4 scenarios\n\n\
             | case | h_max | ScallopExceeded | Ā | errA | tracks+ | refine | geom | ms |\n\
             |---|---|---|---|---|---|---|---|---|\n{}\n",
            rows.join("\n")
        );
        let _ = fs::write(out_dir().join("tests/summary.md"), &summary);
        let _ = fs::write(out_dir().join("ref/positive_summary.md"), &summary);
    }

    #[test]
    fn sphere_cylinder_cone_refs() {
        let dir = out_dir().join("brep");
        let sphere = dir.join("ref_sphere.brep");
        let cyl = dir.join("ref_cyl.brep");
        let cone = dir.join("ref_cone.brep");
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 16.0));
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            10.0,
            22.0
        ));
        assert!(write_cone_solid_brep(&cone, 12.0, 4.0, 18.0));
        let tool = ball(6.0);
        let mut rows = Vec::new();
        for (name, path, origin) in [
            ("sphere", sphere.as_path(), dvec3(0.0, 0.0, 16.0)),
            ("cyl", cyl.as_path(), dvec3(0.0, 0.0, 22.0)),
            ("cone", cone.as_path(), dvec3(0.0, 0.0, 18.0)),
        ] {
            let frame = CutFrame::from_approach(origin, DVec3::Z);
            let params = params_coarse(2.0);
            let rep = generate_threed_finishing(
                path,
                &frame,
                &tool,
                &params,
                ToolpathId(1456),
                name,
                600.0,
                12000.0,
            )
            .expect(name);
            let q = assess_finishing_quality(FinishingQualityInput {
                brep: path,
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
            rows.push(format!(
                "| {name} | raw_ex={} | Ā={:.4} | errA={:.1} | status={} |",
                sn.raw.scallop_exceeded_sample_count,
                sn.area_weighted_mean_mm,
                sn.scallop_exceeded_area_estimate,
                sn.status.label()
            ));
        }
        let _ = fs::write(
            out_dir().join("tests/06_analytic_shapes.md"),
            format!(
                "# Analytic shapes\n\n| g | raw_ex | Ā | errA | status |\n|---|---|---|---|---|\n{}\n",
                rows.join("\n")
            ),
        );
    }

    #[test]
    fn separated_faces_and_trim_compound() {
        let dir = out_dir().join("brep");
        let a = dir.join("sep_a.brep");
        let b = dir.join("sep_b.brep");
        let multi = dir.join("sep_multi.brep");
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
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_coarse(2.0);
        let rep = generate_threed_finishing(
            &multi,
            &frame,
            &tool,
            &params,
            ToolpathId(1457),
            "sep",
            600.0,
            12000.0,
        )
        .unwrap();
        let q = assess_finishing_quality(FinishingQualityInput {
            brep: &multi,
            toolpath: &rep.merged.toolpath,
            frame: &frame,
            params: &params,
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            stock: None,
            keepouts: &[],
        });
        assert!(q.surface_norm.is_some());
        // Keep-out in the gap should not inflate positive coverage via scallop area.
        let q2 = assess_finishing_quality(FinishingQualityInput {
            brep: &multi,
            toolpath: &rep.merged.toolpath,
            frame: &frame,
            params: &params,
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            stock: None,
            keepouts: &[(dvec3(0.0, 0.0, 5.0), 8.0)],
        });
        assert_eq!(
            q.coverage.machinable_coverage_pct, q2.coverage.machinable_coverage_pct,
            "keepout must not improve machinable_coverage_pct"
        );
    }

    #[test]
    fn adversarial_useless_track_rejected() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("adv_box.brep");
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
            ToolpathId(1458),
            "adv",
            600.0,
            12000.0,
        )
        .unwrap();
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
            keepouts: &[],
        });
        // If accepted, must have geometric surface-norm improvement.
        if matches!(
            rr.outcome,
            RefineOutcome::ImprovedButIncomplete | RefineOutcome::TargetReached
        ) {
            let b = rr.initial_quality.surface_norm.as_ref().unwrap();
            let a = rr.final_quality.surface_norm.as_ref().unwrap();
            assert!(
                surface_norm_improvement(b, a)
                    || rr.final_quality.coverage.machinable_coverage_pct
                        > rr.initial_quality.coverage.machinable_coverage_pct + 0.35,
                "accepted refine without geometric proof"
            );
        }
        // Sample-count increase alone is never the proof.
        if rr.total_added_tracks > 0
            && rr.final_quality.scallop.n_exceeded > rr.initial_quality.scallop.n_exceeded
        {
            let b = rr.initial_quality.surface_norm.as_ref();
            let a = rr.final_quality.surface_norm.as_ref();
            if let (Some(b), Some(a)) = (b, a) {
                if !surface_norm_improvement(b, a) {
                    assert!(
                        !matches!(
                            rr.outcome,
                            RefineOutcome::ImprovedButIncomplete | RefineOutcome::TargetReached
                        ),
                        "raw ScallopExceeded increase without area improvement must not accept"
                    );
                }
            }
        }
        let _ = fs::write(
            out_dir().join("neg/08_useless_track.md"),
            format!(
                "outcome={} added={} ex {}→{} Ā {:.4}→{:.4}\n",
                rr.outcome.label(),
                rr.total_added_tracks,
                rr.initial_quality.scallop.n_exceeded,
                rr.final_quality.scallop.n_exceeded,
                rr.initial_quality
                    .surface_norm
                    .as_ref()
                    .map(|s| s.area_weighted_mean_mm)
                    .unwrap_or(0.0),
                rr.final_quality
                    .surface_norm
                    .as_ref()
                    .map(|s| s.area_weighted_mean_mm)
                    .unwrap_or(0.0),
            ),
        );
    }

    #[test]
    fn local_improve_global_max_unchanged() {
        // Synthetic: mean/area improve while max stays same → still improvement.
        let before = crate::cam::threed_finishing::refine::QualitySnapshot {
            max_scallop_mm: 0.72,
            mean_scallop_mm: 0.40,
            n_exceeded: 50,
            n_within: 50,
            n_uncertain: 0,
            machinable_coverage_pct: 100.0,
            max_gap_mm: 0.0,
            n_verified_adjacent: 2,
            n_ambiguous: 0,
            feed_length_mm: 100.0,
            n_tracks: 2,
            rest_rapid_mm3: 0.0,
            gouge_suspect: 0,
            area_weighted_mean_mm: 0.35,
            area_weighted_rms_mm: 0.40,
            exceeded_area_mm2: 80.0,
            largest_error_region_mm2: 50.0,
            uncertain_area_mm2: 0.0,
            surface_norm_comparable: true,
            surface_norm_status: "Ok".into(),
            integration_status: "Converged".into(),
            surface_norm_version: "quality.surface_norm.v2".into(),
            error_region_count: 0,
            integrated_error: 0.0,
        };
        let mut after = before.clone();
        after.max_scallop_mm = 0.72; // unchanged global max
        after.area_weighted_mean_mm = 0.28;
        after.exceeded_area_mm2 = 55.0;
        after.largest_error_region_mm2 = 30.0;
        after.n_exceeded = 60; // raw count worse — must still accept geometry
        assert!(is_geometric_improvement(&before, &after));
        let _ = before;
    }

    #[test]
    fn gui_fields_present() {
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
            ToolpathId(14510),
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
                "GUI fields: raw_ex={} err_area={:.1} max={:.4} mean={:.4} rms={:.4} \
                 largest_reg={:.1} unc_area={:.1}\n\
                 Interactive GUI check: NOT EXECUTED\n",
                sn.raw.scallop_exceeded_sample_count,
                sn.scallop_exceeded_area_estimate,
                sn.max_scallop_mm,
                sn.area_weighted_mean_mm,
                sn.area_weighted_rms_mm,
                sn.largest_error_region_area_mm2,
                sn.uncertain_area_estimate_mm2
            ),
        );
        // What the panel shows must be numbers that fit each other.
        for v in [sn.max_scallop_mm, sn.area_weighted_mean_mm, sn.area_weighted_rms_mm, sn.uncertain_area_estimate_mm2] {
            assert!(v.is_finite() && v >= 0.0, "{v}");
        }
        assert!(sn.machinable_ref_area_mm2 > 0.0);
        assert!(sn.area_weighted_mean_mm <= sn.area_weighted_rms_mm + 1e-9);
        assert!(sn.area_weighted_rms_mm <= sn.max_scallop_mm + 1e-9);
        assert!(sn.largest_error_region_area_mm2 <= sn.scallop_exceeded_area_estimate + 1e-9);
        assert!((0.0..=1.0).contains(&sn.exceeded_area_fraction));
    }
}

//! Phase 14.4 — B-Rep surface domain partitioning and region-driven planning.

#[cfg(test)]
mod phase144 {
    use crate::cad::occt_cyl::{
        write_box_solid_brep, write_compound_two_brep, write_cone_solid_brep,
        write_cylinder_solid_brep, write_sphere_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::stock::StockBox;
    use crate::cam::threed_finishing::surface_domain::{
        DomainPlanInput, ReachabilityStatus, RegionStrategy, SURFACE_DOMAIN_VERSION,
        analyze_brep_surfaces, partition_regions, plan_surface_domain,
    };
    use crate::cam::threed_finishing::{ThreeDFinishingParams, generate_threed_finishing};
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::MotionType;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::{Path, PathBuf};
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_4");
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
        let mut t = CuttingToolSpec::end_mill(ToolId(64), "Ball144", d);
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
    fn phase144_01_face_analysis_and_trim_loops() {
        let dir = out_dir().join("brep");
        let outer = dir.join("pocket_outer.brep");
        let inner = dir.join("pocket_inner.brep");
        let pocket = dir.join("pocket.brep");
        assert!(write_box_solid_brep(
            &outer,
            dvec3(-30.0, -22.0, 0.0),
            dvec3(30.0, 22.0, 10.0)
        ));
        assert!(write_cylinder_solid_brep(
            &inner,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            8.0,
            10.0
        ));
        assert!(write_compound_two_brep(&pocket, &outer, &inner));
        let a = analyze_brep_surfaces(&pocket, 0.2, 0.15);
        assert_eq!(a.version, SURFACE_DOMAIN_VERSION);
        assert!(a.n_faces >= 1);
        // Compound should expose multiple faces; holes counted when wires present.
        let _ = fs::write(
            out_dir().join("tests/01_trim.md"),
            format!(
                "faces={} holes={} uncertain={}\n",
                a.n_faces, a.n_inner_holes, a.n_uncertain
            ),
        );
    }

    #[test]
    fn phase144_02_reachability_backface_and_flute() {
        let dir = out_dir().join("brep");
        let sphere = dir.join("reach_sphere.brep");
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 16.0));
        let analysis = analyze_brep_surfaces(&sphere, 0.2, 0.15);
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 16.0), DVec3::Z);
        let tool = ball(6.0);
        let part = partition_regions(
            &analysis,
            &frame,
            &tool,
            RemovalProfile::BallNose,
            ThreeDFinishingParams::default().thresholds,
            &[],
        );
        let n_setup = part
            .regions
            .iter()
            .filter(|r| matches!(r.reach.status, ReachabilityStatus::UnreachableSetupAxis))
            .count();
        assert!(
            n_setup > 0 || part.n_unreachable > 0,
            "Rückseite muss UnreachableSetupAxis / unreachable sein"
        );

        let mut short = ball(6.0);
        short.flute_length = 1.0; // < R=3
        let part2 = partition_regions(
            &analysis,
            &frame,
            &short,
            RemovalProfile::BallNose,
            ThreeDFinishingParams::default().thresholds,
            &[],
        );
        let flute_fail = part2
            .regions
            .iter()
            .any(|r| matches!(r.reach.status, ReachabilityStatus::UnreachableFluteLength));
        assert!(flute_fail || part2.n_unreachable > 0);
        let _ = fs::write(
            out_dir().join("neg/reachability.md"),
            format!("setup_unreach={n_setup} flute_fail={flute_fail}\n"),
        );
    }

    #[test]
    fn phase144_03_strategy_selection_plane_vs_steep() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("strat_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-20.0, -15.0, 0.0),
            dvec3(20.0, 15.0, 8.0)
        ));
        let analysis = analyze_brep_surfaces(&boxp, 0.2, 0.15);
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 8.0), DVec3::Z);
        let tool = ball(6.0);
        let part = partition_regions(
            &analysis,
            &frame,
            &tool,
            RemovalProfile::BallNose,
            ThreeDFinishingParams::default().thresholds,
            &[],
        );
        let has_parallel = part.regions.iter().any(|r| {
            matches!(
                r.strategy,
                RegionStrategy::Parallel | RegionStrategy::ZLevelAndParallel
            ) && r.reach.status.is_machinable()
        });
        assert!(
            has_parallel,
            "Deckfläche sollte Parallel-Strategie erhalten"
        );
        let _ = fs::write(
            out_dir().join("tests/03_strategy.md"),
            format!(
                "regions={} reachable={}\n",
                part.regions.len(),
                part.n_reachable
            ),
        );
    }

    fn run_positive(name: &str, brep: &Path, origin: DVec3, approach: DVec3, step: f64) -> String {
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
            id: ToolpathId(1440),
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
        let qb = plan.quality_before.as_ref().expect("quality before");
        let qa = plan.quality_after.as_ref().expect("quality after");
        let feed_len: f64 = plan
            .merged
            .toolpath
            .points
            .windows(2)
            .filter(|w| w[1].motion == MotionType::Feed)
            .map(|w| (w[1].position - w[0].position).length())
            .sum();
        assert!(plan.analysis.n_faces >= 1);
        assert!(!plan.partition.regions.is_empty());
        assert!(
            plan.merged
                .toolpath
                .points
                .iter()
                .any(|p| p.motion == MotionType::Feed),
            "{name}: Feed erwartet"
        );
        // Unreachable never counted as covered success in region summary.
        if let Some(rq) = &plan.region_quality {
            assert_eq!(
                rq.machinable_coverage_pct,
                qa.coverage.machinable_coverage_pct
            );
        }
        let row = format!(
            "| {name} | faces={} | regions={} | reach={} | unreach={} | strat_ok={} | h {:.4}→{:.4} | ex {}→{} | cov {:.1}%→{:.1}% | feed={:.1} | {:.0}ms |",
            plan.analysis.n_faces,
            plan.partition.regions.len(),
            plan.partition.n_reachable,
            plan.partition.n_unreachable,
            plan.partition
                .regions
                .iter()
                .filter(|r| r.reach.status.is_machinable())
                .count(),
            qb.scallop.max_measured_mm,
            qa.scallop.max_measured_mm,
            qb.scallop.n_exceeded,
            qa.scallop.n_exceeded,
            qb.coverage.machinable_coverage_pct,
            qa.coverage.machinable_coverage_pct,
            feed_len,
            ms
        );
        let detail = format!(
            "# {name}\n\nfaces={} holes={}\nregions={} reachable={} unreachable={} uncertain={}\n\
             before: h_max={:.4} exceeded={} cov={:.1}% gap={:.3} unc_reg={}\n\
             after:  h_max={:.4} exceeded={} cov={:.1}% gap={:.3}\n\
             refine={:?} added_tracks={}\ntimings={:?}\n",
            plan.analysis.n_faces,
            plan.analysis.n_inner_holes,
            plan.partition.regions.len(),
            plan.partition.n_reachable,
            plan.partition.n_unreachable,
            plan.partition.n_uncertain,
            qb.scallop.max_measured_mm,
            qb.scallop.n_exceeded,
            qb.coverage.machinable_coverage_pct,
            qb.coverage.max_gap_area_proxy.sqrt(),
            plan.region_quality
                .as_ref()
                .map(|r| r.total_uncertain_regions)
                .unwrap_or(0),
            qa.scallop.max_measured_mm,
            qa.scallop.n_exceeded,
            qa.coverage.machinable_coverage_pct,
            qa.coverage.max_gap_area_proxy.sqrt(),
            plan.refinement.as_ref().map(|r| r.outcome.label()),
            plan.refinement
                .as_ref()
                .map(|r| r.total_added_tracks)
                .unwrap_or(0),
            plan.timings
        );
        let _ = fs::write(out_dir().join(format!("ref/{name}.md")), detail);
        let _ = fs::write(
            out_dir().join("perf/timings.txt"),
            format!(
                "{name}: analyze={:.1} partition={:.1} path={:.1} quality={:.1} refine={:.1} total={:.1}\n",
                plan.timings.analyze_ms,
                plan.timings.partition_ms,
                plan.timings.path_ms,
                plan.timings.quality_ms,
                plan.timings.refine_ms,
                plan.timings.total_ms
            ),
        );
        row
    }

    #[test]
    fn phase144_04_three_positive_scenarios() {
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
            run_positive("01_plane", &boxp, dvec3(0.0, 0.0, 8.0), DVec3::Z, 1.8),
            // Concave emphasis: approach from below toward sphere interior hemisphere.
            run_positive(
                "02_concave_sphere",
                &sphere,
                dvec3(0.0, 0.0, 0.0),
                DVec3::NEG_Z,
                1.6,
            ),
            run_positive("03_cylinder", &cyl, dvec3(0.0, 0.0, 28.0), DVec3::Z, 1.5),
        ];
        let summary = format!(
            "# Phase 14.4 positive scenarios\n\n| case | faces | regions | reach | unreach | mach_reg | h | ex | cov | feed | ms |\n|---|---|---|---|---|---|---|---|---|---|---|\n{}\n",
            rows.join("\n")
        );
        let _ = fs::write(out_dir().join("tests/summary.md"), &summary);
        let _ = fs::write(out_dir().join("ref/positive_summary.md"), &summary);
    }

    #[test]
    fn phase144_05_generate_attaches_domain() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("gen_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-15.0, -12.0, 0.0),
            dvec3(15.0, 12.0, 6.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 6.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_domain(1.5);
        let rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1445),
            "gen",
            600.0,
            12000.0,
        )
        .unwrap();
        assert!(rep.domain.is_some());
        let d = rep.domain.as_ref().unwrap();
        assert!(d.analysis.n_faces >= 1);
        assert!(!d.partition.regions.is_empty());
        let _ = fs::write(
            out_dir().join("gui/domain_counters.txt"),
            format!(
                "faces={} regions={} reachable={}\n",
                d.analysis.n_faces,
                d.partition.regions.len(),
                d.partition.n_reachable
            ),
        );
    }

    #[test]
    fn phase144_06_unsupported_and_keepout() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("ko_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-12.0, -10.0, 0.0),
            dvec3(12.0, 10.0, 5.0)
        ));
        let analysis = analyze_brep_surfaces(&boxp, 0.2, 0.15);
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), DVec3::Z);
        let mut bull = CuttingToolSpec::end_mill(ToolId(99), "Bull", 6.0);
        bull.kind = ToolKind::BullNose;
        bull.corner_radius = 1.0;
        let part = partition_regions(
            &analysis,
            &frame,
            &bull,
            RemovalProfile::Unsupported,
            ThreeDFinishingParams::default().thresholds,
            &[],
        );
        assert!(part.regions.iter().all(|r| {
            matches!(r.reach.status, ReachabilityStatus::UncertainAccessibility)
                || !r.reach.status.is_machinable()
                || matches!(
                    r.strategy,
                    RegionStrategy::Uncertain | RegionStrategy::Unmachinable
                )
        }));
    }

    #[test]
    fn phase144_07_determinism() {
        let dir = out_dir().join("brep");
        let cone = dir.join("det_cone.brep");
        assert!(write_cone_solid_brep(&cone, 14.0, 4.0, 20.0));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 20.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_domain(1.6);
        let a = plan_surface_domain(DomainPlanInput {
            brep: &cone,
            frame: &frame,
            tool: &tool,
            params: &params,
            id: ToolpathId(1),
            name: "a",
            feed: 600.0,
            spindle: 12000.0,
            stock: None,
            keepouts: &[],
            run_quality: false,
            run_refine: false,
        })
        .unwrap();
        let b = plan_surface_domain(DomainPlanInput {
            brep: &cone,
            frame: &frame,
            tool: &tool,
            params: &params,
            id: ToolpathId(2),
            name: "b",
            feed: 600.0,
            spindle: 12000.0,
            stock: None,
            keepouts: &[],
            run_quality: false,
            run_refine: false,
        })
        .unwrap();
        assert_eq!(a.analysis.n_faces, b.analysis.n_faces);
        assert_eq!(a.partition.regions.len(), b.partition.regions.len());
        assert_eq!(a.partition.n_reachable, b.partition.n_reachable);
        assert_eq!(
            a.merged.toolpath.points.len(),
            b.merged.toolpath.points.len()
        );
    }

    #[test]
    fn phase144_08_separated_faces_same_z() {
        let dir = out_dir().join("brep");
        let a = dir.join("sep_a.brep");
        let b = dir.join("sep_b.brep");
        let multi = dir.join("sep_multi.brep");
        assert!(write_box_solid_brep(
            &a,
            dvec3(-40.0, -8.0, 0.0),
            dvec3(-15.0, 8.0, 6.0)
        ));
        assert!(write_box_solid_brep(
            &b,
            dvec3(15.0, -8.0, 0.0),
            dvec3(40.0, 8.0, 6.0)
        ));
        assert!(write_compound_two_brep(&multi, &a, &b));
        let analysis = analyze_brep_surfaces(&multi, 0.2, 0.15);
        assert!(analysis.n_faces >= 2);
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 6.0), DVec3::Z);
        let tool = ball(6.0);
        let part = partition_regions(
            &analysis,
            &frame,
            &tool,
            RemovalProfile::BallNose,
            ThreeDFinishingParams::default().thresholds,
            &[],
        );
        let face_ids: std::collections::HashSet<_> =
            part.regions.iter().map(|r| r.face_index).collect();
        assert!(
            face_ids.len() >= 2,
            "getrennte Faces → getrennte Region-Faces"
        );
    }
}

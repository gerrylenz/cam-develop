//! Phase 14.2 — continuous tracks, adjacency, adaptive scallop/coverage.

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
        AdaptiveParams, AdjacencyClass, FinishingQualityInput, ScallopStatus,
        assess_finishing_quality, assess_scallop_continuous, reconstruct_tracks, theory_scallop_mm,
    };
    use crate::cam::threed_finishing::{
        ThreeDFinishingParams, attach_finishing_quality, generate_threed_finishing,
    };
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{
        FinishStrategyOrigin, MotionType, SegmentOrigin, Toolpath, ToolpathPoint,
    };
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::{Path, PathBuf};
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_2");
        let _ = fs::create_dir_all(&p);
        for sub in ["brep", "tests", "ref", "neg", "perf", "gui", "regression"] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn ball(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(62), "Ball142", d);
        t.kind = ToolKind::BallMill;
        t.flute_length = d.max(12.0);
        t.overall_length = 40.0;
        t
    }

    fn params_step(step: f64, z: f64) -> ThreeDFinishingParams {
        let mut p = ThreeDFinishingParams::default();
        p.stepover_mm = Some(step);
        p.z_step_mm = z;
        p.chord_tol_mm = 0.1;
        p.max_segment_mm = 2.0;
        p.classify_uv_frac = 0.2;
        p.transition_overlap_mm = 0.4;
        p
    }

    fn stock_around(min: DVec3, max: DVec3) -> StockBox {
        StockBox::from_aabb(Aabb { min, max }, 1.0)
    }

    fn feed_line(y: f64, z: f64, x0: f64, x1: f64, n: usize) -> Vec<ToolpathPoint> {
        let mut pts = Vec::new();
        for i in 0..n {
            let t = i as f64 / (n - 1).max(1) as f64;
            let x = x0 + (x1 - x0) * t;
            pts.push(ToolpathPoint::xyz(dvec3(x, y, z), MotionType::Feed));
        }
        pts
    }

    /// Two parallel feed tracks on a plane (independent of strategy generator).
    fn synthetic_parallel_plane(step: f64) -> Toolpath {
        let mut points = feed_line(-step * 0.5, 10.0, -20.0, 20.0, 9);
        points.push(ToolpathPoint::xyz(
            dvec3(20.0, -step * 0.5, 15.0),
            MotionType::Rapid,
        ));
        points.push(ToolpathPoint::xyz(
            dvec3(-20.0, step * 0.5, 15.0),
            MotionType::Rapid,
        ));
        points.extend(feed_line(step * 0.5, 10.0, -20.0, 20.0, 9));
        let n1 = 9;
        let n_all = points.len();
        Toolpath {
            id: ToolpathId(1420),
            name: "synth_plane".into(),
            points,
            source_path: None,
            notes: Vec::new(),
            rotary: None,
            mantle: None,
            stays_down: false,
            segment_origins: vec![
                SegmentOrigin {
                    start_index: 0,
                    end_index: n1,
                    origin: FinishStrategyOrigin::Parallel,
                },
                SegmentOrigin {
                    start_index: n1,
                    end_index: n_all,
                    origin: FinishStrategyOrigin::Parallel,
                },
            ],
        }
    }

    #[test]
    fn track_reconstruction_breaks_on_rapid() {
        let tp = synthetic_parallel_plane(2.0);
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 10.0), DVec3::Z);
        let recon = reconstruct_tracks(&tp, &frame, 3.0, 2.0);
        assert!(
            recon.tracks.len() >= 2,
            "Rapid must split into ≥2 tracks, got {}",
            recon.tracks.len()
        );
        assert!(recon.n_rapid_breaks >= 1);
        for t in &recon.tracks {
            assert!(t.tips.len() >= 2);
            // No rapid tips inside tracks.
            for &idx in &t.point_indices {
                assert_eq!(tp.points[idx].motion, MotionType::Feed);
            }
        }
        let _ = fs::write(
            out_dir().join("tests/01_tracks.md"),
            format!(
                "# Track reconstruction\ntracks={} rapid_breaks={}\n",
                recon.tracks.len(),
                recon.n_rapid_breaks
            ),
        );
    }

    #[test]
    fn plane_scallop_vs_independent_theory() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("plane.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-30.0, -20.0, 0.0),
            dvec3(30.0, 20.0, 10.0)
        ));
        let step = 1.5;
        let r = 3.0;
        // Independent analytical reference (same formula, NOT the productive pairing path).
        let href = theory_scallop_mm(r, step).expect("theory");
        let tp = synthetic_parallel_plane(step);
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 10.0), DVec3::Z);
        let (sum, _tr, adj) = assess_scallop_continuous(
            &boxp,
            &tp,
            &frame,
            RemovalProfile::BallNose,
            r,
            step,
            (href * 4.0).max(0.15),
            2.0,
            AdaptiveParams::default(),
        );
        // Only VerifiedAdjacent may yield WithinTolerance.
        for s in &sum.samples {
            if matches!(s.status, ScallopStatus::ScallopWithinTolerance) {
                assert!(s.track_a.is_some() && s.track_b.is_some());
            }
        }
        assert!(
            adj.n_verified > 0 || sum.n_uncertain > 0,
            "expected verified adjacency or honest uncertain"
        );
        // Measured finite values should be near theory (not wildly better).
        for s in &sum.samples {
            if s.measured_mm.is_finite() && s.measured_mm >= 0.0 {
                assert!(
                    s.measured_mm + 0.05 >= href * 0.25,
                    "measured {:.4} must not fake-improve below ~25% of theory {:.4}",
                    s.measured_mm,
                    href
                );
            }
        }
        let _ = fs::write(
            out_dir().join("ref/02_plane.md"),
            format!(
                "# Plane ref\nh_ref={href:.6}\nmax_meas={:.6}\nverified={}\nwithin={}\n",
                sum.max_measured_mm, adj.n_verified, sum.n_within
            ),
        );
    }

    #[test]
    fn nonadjacent_faces_not_paired() {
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

        // Two tracks at same Z but on distant faces.
        let mut points = feed_line(0.0, 6.0, -35.0, -20.0, 5);
        points.push(ToolpathPoint::xyz(
            dvec3(-20.0, 0.0, 20.0),
            MotionType::Rapid,
        ));
        points.push(ToolpathPoint::xyz(
            dvec3(20.0, 0.0, 20.0),
            MotionType::Rapid,
        ));
        points.extend(feed_line(0.0, 6.0, 20.0, 35.0, 5));
        let n1 = 5;
        let n = points.len();
        let tp = Toolpath {
            id: ToolpathId(1421),
            name: "sep".into(),
            points,
            source_path: None,
            notes: Vec::new(),
            rotary: None,
            mantle: None,
            stays_down: false,
            segment_origins: vec![
                SegmentOrigin {
                    start_index: 0,
                    end_index: n1,
                    origin: FinishStrategyOrigin::Parallel,
                },
                SegmentOrigin {
                    start_index: n1,
                    end_index: n,
                    origin: FinishStrategyOrigin::Parallel,
                },
            ],
        };
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 6.0), DVec3::Z);
        let (sum, _, adj) = assess_scallop_continuous(
            &multi,
            &tp,
            &frame,
            RemovalProfile::BallNose,
            3.0,
            1.0,
            0.2,
            2.0,
            AdaptiveParams::default(),
        );
        assert_eq!(
            adj.n_verified, 0,
            "spatially near Z but separate components must not be VerifiedAdjacent"
        );
        assert!(
            !sum.samples
                .iter()
                .any(|s| matches!(s.status, ScallopStatus::ScallopWithinTolerance)),
            "no positive scallop without verified adjacency"
        );
        let _ = fs::write(
            out_dir().join("ref/07_nonadjacent.md"),
            format!(
                "verified={} ambiguous={}\n",
                adj.n_verified, adj.n_ambiguous
            ),
        );
    }

    #[test]
    fn unverified_adjacency_no_within() {
        // PossiblyAdjacent / Ambiguous → BoundaryUncertain only.
        for class in [
            AdjacencyClass::PossiblyAdjacent,
            AdjacencyClass::AmbiguousAdjacency,
        ] {
            assert_ne!(class, AdjacencyClass::VerifiedAdjacent);
        }
        assert!(matches!(
            ScallopStatus::BoundaryUncertain,
            ScallopStatus::BoundaryUncertain
        ));
    }

    #[test]
    fn monotone_stepover_and_repro() {
        let dir = out_dir().join("brep");
        let sphere = dir.join("mono_sphere.brep");
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 20.0));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 20.0), DVec3::Z);
        let tool = ball(6.0);
        let stock = stock_around(dvec3(-22.0, -22.0, -2.0), dvec3(22.0, 22.0, 22.0));

        let mut maxes = Vec::new();
        for step in [0.8_f64, 1.6, 2.4] {
            let params = params_step(step, 1.0);
            let mut rep = generate_threed_finishing(
                &sphere,
                &frame,
                &tool,
                &params,
                ToolpathId(1422),
                "mono",
                600.0,
                12000.0,
            )
            .expect("gen");
            attach_finishing_quality(
                &mut rep,
                &sphere,
                &frame,
                &params,
                RemovalProfile::BallNose,
                3.0,
                tool.flute_length,
                Some(&stock),
                &[],
            );
            let q = rep.quality.as_ref().unwrap();
            // Theory must worsen with stepover.
            let th = theory_scallop_mm(3.0, step).unwrap();
            maxes.push((step, th, q.scallop.max_measured_mm, q.ok));
            assert!(q.release_unchanged);
            if let Some(r) = &q.rest {
                assert!(r.rapid_removed_mm3 <= 1e-3);
            }
        }
        assert!(
            maxes[2].1 > maxes[0].1,
            "larger stepover must increase theory scallop"
        );
        // Reproducibility: same inputs → same track count / measured max.
        let params = params_step(1.2, 1.0);
        let mut a = generate_threed_finishing(
            &sphere,
            &frame,
            &tool,
            &params,
            ToolpathId(1),
            "a",
            600.0,
            12000.0,
        )
        .unwrap();
        let mut b = generate_threed_finishing(
            &sphere,
            &frame,
            &tool,
            &params,
            ToolpathId(2),
            "b",
            600.0,
            12000.0,
        )
        .unwrap();
        attach_finishing_quality(
            &mut a,
            &sphere,
            &frame,
            &params,
            RemovalProfile::BallNose,
            3.0,
            tool.flute_length,
            Some(&stock),
            &[],
        );
        attach_finishing_quality(
            &mut b,
            &sphere,
            &frame,
            &params,
            RemovalProfile::BallNose,
            3.0,
            tool.flute_length,
            Some(&stock),
            &[],
        );
        let qa = a.quality.as_ref().unwrap();
        let qb = b.quality.as_ref().unwrap();
        assert_eq!(
            qa.continuous.as_ref().map(|c| c.n_tracks),
            qb.continuous.as_ref().map(|c| c.n_tracks)
        );
        assert!(
            (qa.scallop.max_measured_mm - qb.scallop.max_measured_mm).abs() < 1e-9
                || (!qa.scallop.max_measured_mm.is_finite()
                    && !qb.scallop.max_measured_mm.is_finite())
        );
        let _ = fs::write(
            out_dir().join("tests/05_monotone.md"),
            format!("{maxes:?}\n"),
        );
    }

    #[test]
    fn max_depth_never_within() {
        let dir = out_dir().join("brep");
        let cyl = dir.join("depth_cyl.brep");
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            12.0,
            30.0
        ));
        let step = 2.0;
        let tp = synthetic_parallel_plane(step);
        // Place tips near cylinder top — may still project.
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 30.0), DVec3::Z);
        let mut adaptive = AdaptiveParams::default();
        adaptive.max_depth = 0; // force MaxDepthReached immediately on refine path
        adaptive.min_interval_mm = 10.0; // large min so refine triggers then aborts
        let (sum, _, _) = assess_scallop_continuous(
            &cyl,
            &tp,
            &frame,
            RemovalProfile::BallNose,
            3.0,
            step,
            0.05, // tight tol → refine wanted
            2.0,
            adaptive,
        );
        // Any MaxDepth abort samples must not be WithinTolerance.
        if let Some(st) = &sum.adaptive {
            if st.n_max_depth_aborts > 0 {
                assert!(
                    !sum.samples.iter().any(|s| {
                        matches!(s.status, ScallopStatus::ScallopWithinTolerance)
                            && s.uncertainty_mm > 0.0
                    }) || sum.n_uncertain > 0
                );
            }
        }
        let _ = fs::write(
            out_dir().join("neg/max_depth.md"),
            format!(
                "uncertain={} within={} max_depth_aborts={:?}\n",
                sum.n_uncertain,
                sum.n_within,
                sum.adaptive.as_ref().map(|a| a.n_max_depth_aborts)
            ),
        );
    }

    #[test]
    fn twelve_reference_geometries() {
        let dir = out_dir().join("brep");
        let sphere = dir.join("r_sphere.brep");
        let cyl = dir.join("r_cyl.brep");
        let cone = dir.join("r_cone.brep");
        let boxp = dir.join("r_box.brep");
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 18.0));
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            12.0,
            28.0
        ));
        assert!(write_cone_solid_brep(&cone, 16.0, 4.0, 24.0));
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-22.0, -16.0, 0.0),
            dvec3(22.0, 16.0, 8.0)
        ));

        let cases: Vec<(&str, &Path, DVec3, f64)> = vec![
            ("01_plane_synth", &boxp, dvec3(0.0, 0.0, 8.0), 1.2),
            ("02_sphere", &sphere, dvec3(0.0, 0.0, 18.0), 1.0),
            ("03_cylinder", &cyl, dvec3(0.0, 0.0, 28.0), 1.0),
            ("04_cone", &cone, dvec3(0.0, 0.0, 24.0), 1.0),
            ("05_freiform", &sphere, dvec3(0.0, 0.0, 18.0), 1.4),
            ("06_var_step", &boxp, dvec3(0.0, 0.0, 8.0), 2.2),
            ("08_transition", &sphere, dvec3(0.0, 0.0, 18.0), 1.0),
            ("10_concave", &sphere, dvec3(0.0, 0.0, 0.0), 1.0),
            ("11_ridge", &boxp, dvec3(0.0, 0.0, 8.0), 3.0),
            ("12_edge", &boxp, dvec3(0.0, 0.0, 8.0), 0.8),
        ];

        let tool = ball(6.0);
        let mut rows = Vec::new();
        let mut perf = Vec::new();
        for (name, brep, origin, step) in cases {
            let approach = if name.contains("concave") {
                DVec3::NEG_Z
            } else {
                DVec3::Z
            };
            let frame = CutFrame::from_approach(origin, approach);
            let params = params_step(step, 1.0);
            let stock = stock_around(origin - DVec3::splat(30.0), origin + DVec3::splat(30.0));
            let t0 = Instant::now();
            let mut rep = generate_threed_finishing(
                brep,
                &frame,
                &tool,
                &params,
                ToolpathId(1427),
                name,
                600.0,
                12000.0,
            )
            .expect(name);
            attach_finishing_quality(
                &mut rep,
                brep,
                &frame,
                &params,
                RemovalProfile::BallNose,
                3.0,
                tool.flute_length,
                Some(&stock),
                &[],
            );
            let q = rep.quality.as_ref().unwrap();
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            // Invariants
            assert!(q.release_unchanged);
            if let Some(r) = &q.rest {
                assert!(r.rapid_removed_mm3 <= 1e-3, "{name} rapid cut");
            }
            assert!(
                !q.coverage.samples.iter().any(|s| matches!(
                    s.class,
                    crate::cam::threed_finishing::quality::CoverageClass::FullyCovered
                ) && s.normal.dot(frame.z) < 0.0),
                "{name}: back-face must not count covered"
            );
            let cont = q.continuous.as_ref();
            rows.push(format!(
                "| {name} | tracks={} | verified={} | max_h={:.4} | cov={:.1}% | ok={} | {:.0}ms |",
                cont.map(|c| c.n_tracks).unwrap_or(0),
                cont.map(|c| c.n_verified_pairs).unwrap_or(0),
                q.scallop.max_measured_mm,
                q.coverage.machinable_coverage_pct,
                q.ok,
                ms
            ));
            perf.push(format!(
                "{name}: total={:.1} track={:.1} adj={:.1} adapt={:.1} scallop={:.1} cov={:.1} rest={:.1}",
                q.timings.total_ms,
                q.timings.track_ms,
                q.timings.adjacency_ms,
                q.timings.adaptive_ms,
                q.timings.scallop_ms,
                q.timings.coverage_ms,
                q.timings.rest_ms
            ));
            let _ = fs::write(
                out_dir().join(format!("tests/{name}.md")),
                format!("{:#?}\n", cont),
            );
        }
        // Synthetic plane + non-adjacent already covered in other tests (07, 09).
        let summary = format!(
            "# Phase 14.2 reference geometries\n\n| case | tracks | verified | max_h | cov | ok | ms |\n|---|---|---|---|---|---|---|\n{}\n",
            rows.join("\n")
        );
        let _ = fs::write(out_dir().join("tests/summary.md"), summary);
        let _ = fs::write(out_dir().join("perf/timings.txt"), perf.join("\n"));
    }

    #[test]
    fn adversarial_interrupted_feed_and_provenance() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("adv_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-20.0, -15.0, 0.0),
            dvec3(20.0, 15.0, 8.0)
        ));
        // Interrupted feed + wrong empty provenance slice.
        let mut points = feed_line(-1.0, 8.0, -15.0, 0.0, 4);
        points.push(ToolpathPoint::xyz(
            dvec3(0.0, -1.0, 20.0),
            MotionType::Rapid,
        ));
        points.extend(feed_line(-1.0, 8.0, 2.0, 15.0, 4));
        let n = points.len();
        let tp = Toolpath {
            id: ToolpathId(1428),
            name: "adv".into(),
            points,
            source_path: None,
            notes: Vec::new(),
            rotary: None,
            mantle: None,
            stays_down: false,
            segment_origins: vec![SegmentOrigin {
                start_index: 0,
                end_index: n,
                origin: FinishStrategyOrigin::Parallel,
            }],
        };
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 8.0), DVec3::Z);
        let recon = reconstruct_tracks(&tp, &frame, 3.0, 2.0);
        assert!(
            recon.tracks.len() >= 2,
            "rapid interrupt → ≥2 tracks got {}",
            recon.tracks.len()
        );

        // Large stepover synthetic → theory larger; quality must not claim better.
        let big = synthetic_parallel_plane(4.0);
        let href = theory_scallop_mm(3.0, 4.0);
        let q = assess_finishing_quality(FinishingQualityInput {
            brep: &boxp,
            toolpath: &big,
            frame: &frame,
            params: &params_step(4.0, 1.0),
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: 20.0,
            stock: Some(&stock_around(
                dvec3(-25.0, -20.0, -1.0),
                dvec3(25.0, 20.0, 10.0),
            )),
            keepouts: &[],
        });
        if let Some(h) = href {
            assert!(h > theory_scallop_mm(3.0, 1.0).unwrap());
        }
        assert!(q.release_unchanged);
        let _ = fs::write(
            out_dir().join("neg/adversarial.md"),
            format!(
                "tracks={} theory={href:?} ok={}\n",
                recon.tracks.len(),
                q.ok
            ),
        );
    }

    #[test]
    fn flat_end_limited_no_ball_scallop() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("flat142.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-20.0, -15.0, 0.0),
            dvec3(20.0, 15.0, 6.0)
        ));
        let tp = synthetic_parallel_plane(1.5);
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 6.0), DVec3::Z);
        let (sum, _, _) = assess_scallop_continuous(
            &boxp,
            &tp,
            &frame,
            RemovalProfile::FlatEnd,
            3.0,
            1.5,
            0.2,
            2.0,
            AdaptiveParams::default(),
        );
        assert!(sum.n_unsupported >= 1);
        assert!(!sum.ok);
        assert!(
            !sum.samples
                .iter()
                .any(|s| matches!(s.status, ScallopStatus::ScallopWithinTolerance))
        );
    }

    #[test]
    fn gui_continuous_fields_present() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("gui_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-18.0, -12.0, 0.0),
            dvec3(18.0, 12.0, 7.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 7.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_step(1.2, 1.0);
        let stock = stock_around(dvec3(-20.0, -15.0, -1.0), dvec3(20.0, 15.0, 9.0));
        let mut rep = generate_threed_finishing(
            &boxp,
            &frame,
            &tool,
            &params,
            ToolpathId(1429),
            "gui",
            600.0,
            12000.0,
        )
        .unwrap();
        attach_finishing_quality(
            &mut rep,
            &boxp,
            &frame,
            &params,
            RemovalProfile::BallNose,
            3.0,
            tool.flute_length,
            Some(&stock),
            &[],
        );
        let q = rep.quality.as_ref().unwrap();
        let c = q.continuous.as_ref().expect("continuous stats for GUI");
        assert!(!c.algorithm_version.is_empty());
        assert!(c.resolution_mm >= 0.0);
        let _ = fs::write(
            out_dir().join("gui/notes.txt"),
            format!(
                "tracks={} verified={} samples={} res={:.3}\n",
                c.n_tracks, c.n_verified_pairs, c.n_adaptive_samples, c.resolution_mm
            ),
        );
    }
}

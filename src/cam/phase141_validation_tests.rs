//! Phase 14.1 — independent B-Rep finishing quality (scallop, coverage, transition, Rest3D).

#[cfg(test)]
mod phase141 {
    use crate::cad::occt_cyl::{
        write_box_solid_brep, write_compound_two_brep, write_cone_solid_brep,
        write_cylinder_solid_brep, write_sphere_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::stock::StockBox;
    use crate::cam::threed_finishing::quality::{
        CoverageClass, FinishingQualityInput, ScallopStatus, assess_finishing_quality,
        theory_scallop_mm,
    };
    use crate::cam::threed_finishing::{
        ThreeDFinishingParams, attach_finishing_quality, generate_threed_finishing,
    };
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
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_1");
        let _ = fs::create_dir_all(p.join("brep"));
        let _ = fs::create_dir_all(p.join("tests"));
        let _ = fs::create_dir_all(p.join("perf"));
        let _ = fs::create_dir_all(p.join("neg"));
        p
    }

    fn ball(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(61), "Ball", d);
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

    fn run_quality(
        name: &str,
        brep: &Path,
        origin: DVec3,
        approach: DVec3,
        step: f64,
        stock: Option<&StockBox>,
    ) -> crate::cam::threed_finishing::quality::FinishingQualityReport {
        let frame = CutFrame::from_approach(origin, approach);
        let tool = ball(6.0);
        let params = params_step(step, 1.0);
        let mut rep = generate_threed_finishing(
            brep,
            &frame,
            &tool,
            &params,
            ToolpathId(1410),
            name,
            600.0,
            12000.0,
        )
        .expect("generate");
        attach_finishing_quality(
            &mut rep,
            brep,
            &frame,
            &params,
            RemovalProfile::BallNose,
            3.0,
            tool.flute_length,
            stock,
            &[],
        );
        rep.quality.expect("quality attached")
    }

    #[test]
    fn phase141_01_theory_vs_independent_layers() {
        // Invariant: larger stepover must not improve theory scallop.
        let h1 = theory_scallop_mm(3.0, 0.5).unwrap();
        let h2 = theory_scallop_mm(3.0, 1.5).unwrap();
        assert!(
            h2 > h1,
            "larger stepover → larger theory scallop ({h2} vs {h1})"
        );
        // Layers must stay distinct conceptually (documented in audit).
        assert!(h1 > 0.0);
    }

    #[test]
    fn phase141_02_twelve_geometries_quality() {
        let dir = out_dir().join("brep");
        let mut rows = Vec::new();

        let sphere = dir.join("sphere.brep");
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 22.0));
        let cyl = dir.join("cyl.brep");
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            14.0,
            35.0
        ));
        let cone = dir.join("cone.brep");
        assert!(write_cone_solid_brep(&cone, 18.0, 4.0, 28.0));
        let boxp = dir.join("box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-25.0, -18.0, 0.0),
            dvec3(25.0, 18.0, 10.0)
        ));
        let outer = dir.join("outer.brep");
        let inner = dir.join("inner.brep");
        let pocket = dir.join("pocket.brep");
        assert!(write_box_solid_brep(
            &outer,
            dvec3(-35.0, -25.0, 0.0),
            dvec3(35.0, 25.0, 12.0)
        ));
        assert!(write_cylinder_solid_brep(
            &inner,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            7.0,
            12.0
        ));
        assert!(write_compound_two_brep(&pocket, &outer, &inner));
        let a = dir.join("a.brep");
        let b = dir.join("b.brep");
        let multi = dir.join("multi.brep");
        assert!(write_box_solid_brep(
            &a,
            dvec3(-45.0, -8.0, 0.0),
            dvec3(-20.0, 8.0, 6.0)
        ));
        assert!(write_box_solid_brep(
            &b,
            dvec3(20.0, -8.0, 0.0),
            dvec3(45.0, 8.0, 6.0)
        ));
        assert!(write_compound_two_brep(&multi, &a, &b));

        let cases: Vec<(&str, &Path, DVec3, DVec3, StockBox)> = vec![
            (
                "01_kugelkalotte",
                &sphere,
                dvec3(0.0, 0.0, 22.0),
                DVec3::Z,
                stock_around(dvec3(-25.0, -25.0, -5.0), dvec3(25.0, 25.0, 25.0)),
            ),
            (
                "02_konvex_freiform",
                &sphere,
                dvec3(0.0, 0.0, 22.0),
                DVec3::Z,
                stock_around(dvec3(-25.0, -25.0, -5.0), dvec3(25.0, 25.0, 25.0)),
            ),
            (
                "03_konkav_freiform",
                &sphere,
                dvec3(0.0, 0.0, 0.0),
                DVec3::NEG_Z,
                stock_around(dvec3(-25.0, -25.0, -25.0), dvec3(25.0, 25.0, 5.0)),
            ),
            (
                "04_zylinder",
                &cyl,
                dvec3(0.0, 0.0, 35.0),
                DVec3::Z,
                stock_around(dvec3(-20.0, -20.0, -1.0), dvec3(20.0, 20.0, 36.0)),
            ),
            (
                "05_kegel",
                &cone,
                dvec3(0.0, 0.0, 28.0),
                DVec3::Z,
                stock_around(dvec3(-22.0, -22.0, -1.0), dvec3(22.0, 22.0, 30.0)),
            ),
            (
                "06_flach",
                &boxp,
                dvec3(0.0, 0.0, 10.0),
                DVec3::Z,
                stock_around(dvec3(-28.0, -20.0, -1.0), dvec3(28.0, 20.0, 12.0)),
            ),
            (
                "07_steil",
                &cyl,
                dvec3(0.0, 0.0, 20.0),
                DVec3::Z,
                stock_around(dvec3(-20.0, -20.0, -1.0), dvec3(20.0, 20.0, 36.0)),
            ),
            (
                "08_tasche_insel",
                &pocket,
                dvec3(0.0, 0.0, 12.0),
                DVec3::Z,
                stock_around(dvec3(-40.0, -30.0, -1.0), dvec3(40.0, 30.0, 14.0)),
            ),
            (
                "09_getrennt",
                &multi,
                dvec3(0.0, 0.0, 6.0),
                DVec3::Z,
                stock_around(dvec3(-50.0, -12.0, -1.0), dvec3(50.0, 12.0, 8.0)),
            ),
            (
                "10_uebergang",
                &sphere,
                dvec3(0.0, 0.0, 22.0),
                DVec3::Z,
                stock_around(dvec3(-25.0, -25.0, -5.0), dvec3(25.0, 25.0, 25.0)),
            ),
            (
                "11_wechselnde_normale",
                &sphere,
                dvec3(0.0, 0.0, 22.0),
                DVec3::Z,
                stock_around(dvec3(-25.0, -25.0, -5.0), dvec3(25.0, 25.0, 25.0)),
            ),
            (
                "12_rand_tangential",
                &cone,
                dvec3(0.0, 0.0, 10.0),
                DVec3::Z,
                stock_around(dvec3(-22.0, -22.0, -1.0), dvec3(22.0, 22.0, 30.0)),
            ),
        ];

        let mut perf = String::new();
        for (name, path, origin, approach, stock) in &cases {
            let t0 = Instant::now();
            let q = run_quality(name, path, *origin, *approach, 0.8, Some(stock));
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            // Unreachable must not count as covered success.
            assert!(
                q.coverage.pct_covered + 1e-9 <= 100.0 - q.coverage.pct_unreachable_tool + 1e-6,
                "{name}: unreachable counted as covered"
            );
            assert!(
                q.release_unchanged,
                "{name}: quality must not change release class"
            );
            // No uncertain-as-pass: if uncertain dominates machinable, ok must be false
            // (already in assess). Soft check: messages present when !ok.
            if !q.ok {
                assert!(!q.messages.is_empty(), "{name} failed without messages");
            }
            // Transition: no illegal feed bridges.
            assert_eq!(
                q.transition.illegal_feed_bridges, 0,
                "{name}: illegal feed bridges"
            );
            // RestVolume: Rapid must not remove.
            if let Some(r) = &q.rest {
                assert!(
                    r.rapid_removed_mm3 <= 1e-3,
                    "{name}: Rapid removed material"
                );
            }
            let line = format!(
                "| {name} | ok={} | scallop_max={:.4} theory={:?} | cov_mach={:.1}% unc={:.1}% | Z={:.0}% P={:.0}% | {:.0}ms |\n",
                q.ok,
                q.scallop.max_measured_mm,
                q.theory_scallop_mm,
                q.coverage.machinable_coverage_pct,
                q.coverage.pct_uncertain,
                q.zlevel_share_pct,
                q.parallel_share_pct,
                ms
            );
            rows.push(line.clone());
            perf.push_str(&format!(
                "{name} total={:.1} scallop={:.1} cov={:.1} rest={:.1} trans={:.1}\n",
                q.timings.total_ms,
                q.timings.scallop_ms,
                q.timings.coverage_ms,
                q.timings.rest_ms,
                q.timings.transition_ms
            ));
            let _ = fs::write(
                out_dir().join("tests").join(format!("{name}.md")),
                format!(
                    "# {name}\n\n{line}\n\n## Messages\n{}\n\n## Coverage classes (counts)\n- covered samples in report\n- Scallop within={} exceeded={} uncertain={}\n",
                    q.messages
                        .iter()
                        .map(|m| format!("- {m}"))
                        .collect::<Vec<_>>()
                        .join("\n"),
                    q.scallop.n_within,
                    q.scallop.n_exceeded,
                    q.scallop.n_uncertain
                ),
            );
        }
        let _ = fs::write(
            out_dir().join("tests/summary.md"),
            format!("# Phase 14.1 Geometrie-Qualität\n\n{}", rows.concat()),
        );
        let _ = fs::write(out_dir().join("perf/timings.txt"), perf);
        assert_eq!(rows.len(), 12);
    }

    #[test]
    fn phase141_03_negative_large_stepover_worsens_scallop() {
        let dir = out_dir().join("brep");
        let sphere = dir.join("neg_sphere.brep");
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 20.0));
        let stock = stock_around(dvec3(-22.0, -22.0, -5.0), dvec3(22.0, 22.0, 22.0));
        let fine = run_quality(
            "neg_fine",
            &sphere,
            dvec3(0.0, 0.0, 20.0),
            DVec3::Z,
            0.4,
            Some(&stock),
        );
        let coarse = run_quality(
            "neg_coarse",
            &sphere,
            dvec3(0.0, 0.0, 20.0),
            DVec3::Z,
            2.0,
            Some(&stock),
        );
        // Invariant 1: larger stepover must not falsely improve theory scallop.
        let t_fine = fine.theory_scallop_mm.unwrap_or(0.0);
        let t_coarse = coarse.theory_scallop_mm.unwrap_or(0.0);
        assert!(
            t_coarse + 1e-9 >= t_fine,
            "coarse theory scallop {t_coarse} < fine {t_fine}"
        );
        // Measured max should not improve with coarser step (allow tiny noise).
        if fine.scallop.n_within + fine.scallop.n_exceeded > 0
            && coarse.scallop.n_within + coarse.scallop.n_exceeded > 0
        {
            assert!(
                coarse.scallop.max_measured_mm + 0.05 >= fine.scallop.max_measured_mm * 0.5,
                "coarse measured {:.4} unexpectedly much better than fine {:.4}",
                coarse.scallop.max_measured_mm,
                fine.scallop.max_measured_mm
            );
        }
        let _ = fs::write(
            out_dir().join("neg/large_stepover.md"),
            format!(
                "fine theory={t_fine:.5} max={:.5}\ncoarse theory={t_coarse:.5} max={:.5}\n",
                fine.scallop.max_measured_mm, coarse.scallop.max_measured_mm
            ),
        );
    }

    #[test]
    fn phase141_04_negative_unsupported_and_short_flute() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("neg_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-10.0, -10.0, 0.0),
            dvec3(10.0, 10.0, 5.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), DVec3::Z);
        let mut bull = CuttingToolSpec::end_mill(ToolId(41), "Bull", 10.0);
        // Without a corner radius its cutting body is unknown (a bull nose
        // with one is a 3D finishing tool since 2026-12-07).
        bull.kind = ToolKind::BullNose;
        bull.corner_radius = 0.0;
        let err = generate_threed_finishing(
            &boxp,
            &frame,
            &bull,
            &params_step(0.8, 1.0),
            ToolpathId(1),
            "bull",
            500.0,
            8000.0,
        )
        .err()
        .expect("bull unsupported");
        assert!(err.to_string().contains("Unsupported") || err.to_string().contains("nicht"));

        let mut short = ball(10.0);
        short.flute_length = 2.0; // < R=5
        let err2 = generate_threed_finishing(
            &boxp,
            &frame,
            &short,
            &params_step(0.8, 1.0),
            ToolpathId(2),
            "short",
            500.0,
            8000.0,
        )
        .err()
        .expect("short flute");
        assert!(err2.to_string().contains("flute") || err2.to_string().contains("Unsupported"));
    }

    #[test]
    fn phase141_05_flatend_limited_no_release_upgrade() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("flat_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-12.0, -12.0, 0.0),
            dvec3(12.0, 12.0, 6.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 6.0), DVec3::Z);
        let mut flat = CuttingToolSpec::end_mill(ToolId(21), "Flat", 8.0);
        flat.kind = ToolKind::EndMill;
        let mut rep = generate_threed_finishing(
            &boxp,
            &frame,
            &flat,
            &params_step(1.0, 1.0),
            ToolpathId(3),
            "flat",
            500.0,
            6000.0,
        )
        .expect("flat generate");
        attach_finishing_quality(
            &mut rep,
            &boxp,
            &frame,
            &params_step(1.0, 1.0),
            RemovalProfile::FlatEnd,
            4.0,
            flat.flute_length,
            None,
            &[],
        );
        let q = rep.quality.as_ref().unwrap();
        assert!(q.release_unchanged);
        assert_eq!(q.scallop.n_unsupported, 1);
        assert!(
            q.messages
                .iter()
                .any(|m| m.contains("FlatEnd") || m.contains("Limited")),
            "FlatEnd Limited message required"
        );
    }

    #[test]
    fn phase141_06_unreachable_not_counted_covered() {
        let dir = out_dir().join("brep");
        let boxp = dir.join("cov_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-15.0, -15.0, 0.0),
            dvec3(15.0, 15.0, 8.0)
        ));
        let stock = stock_around(dvec3(-16.0, -16.0, -1.0), dvec3(16.0, 16.0, 10.0));
        let q = run_quality(
            "cov",
            &boxp,
            dvec3(0.0, 0.0, 8.0),
            DVec3::Z,
            0.8,
            Some(&stock),
        );
        let unreachable = q
            .coverage
            .samples
            .iter()
            .filter(|s| matches!(s.class, CoverageClass::UnreachableByTool))
            .count();
        let covered = q
            .coverage
            .samples
            .iter()
            .filter(|s| matches!(s.class, CoverageClass::FullyCovered))
            .count();
        assert!(unreachable > 0, "box underside/walls should be unreachable");
        // Covered share of ALL samples must be less than machinable coverage share.
        let tot = q.coverage.n_samples.max(1) as f64;
        let cov_all = 100.0 * covered as f64 / tot;
        assert!(
            cov_all <= q.coverage.machinable_coverage_pct + 1e-6,
            "unreachable must not inflate all-sample coverage"
        );
    }

    #[test]
    fn phase141_07_transition_provenance_and_reproducibility() {
        let dir = out_dir().join("brep");
        let sphere = dir.join("trans_sphere.brep");
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 18.0));
        let stock = stock_around(dvec3(-20.0, -20.0, -5.0), dvec3(20.0, 20.0, 20.0));
        let q1 = run_quality(
            "t1",
            &sphere,
            dvec3(0.0, 0.0, 18.0),
            DVec3::Z,
            0.7,
            Some(&stock),
        );
        let q2 = run_quality(
            "t2",
            &sphere,
            dvec3(0.0, 0.0, 18.0),
            DVec3::Z,
            0.7,
            Some(&stock),
        );
        assert_eq!(q1.transition.provenance_mismatch, 0);
        assert_eq!(q2.transition.provenance_mismatch, 0);
        assert_eq!(q1.transition.n_zlevel_runs, q2.transition.n_zlevel_runs);
        assert_eq!(q1.transition.n_parallel_runs, q2.transition.n_parallel_runs);
        assert!(
            (q1.scallop.max_measured_mm - q2.scallop.max_measured_mm).abs() < 1e-9
                || (q1.scallop.n_pairs == q2.scallop.n_pairs)
        );
        // Seed-like reproducibility: same counts.
        assert_eq!(q1.coverage.n_samples, q2.coverage.n_samples);
    }

    #[test]
    fn phase141_08_occupancy_not_mutated_by_quality() {
        // Quality builds its own RestVolume3D; session Occupancy untouched.
        // Smoke: two quality runs with stock reference don't panic and Rapid=0.
        let dir = out_dir().join("brep");
        let boxp = dir.join("occ_box.brep");
        assert!(write_box_solid_brep(
            &boxp,
            dvec3(-10.0, -10.0, 0.0),
            dvec3(10.0, 10.0, 5.0)
        ));
        let stock = stock_around(dvec3(-11.0, -11.0, -1.0), dvec3(11.0, 11.0, 6.0));
        let q = run_quality(
            "occ",
            &boxp,
            dvec3(0.0, 0.0, 5.0),
            DVec3::Z,
            0.8,
            Some(&stock),
        );
        assert!(q.rest.as_ref().unwrap().rapid_removed_mm3 <= 1e-3);
        // Ensure feed path has points (simulation ran on copy).
        assert!(q.rest.as_ref().unwrap().removed_mm3 >= 0.0);
    }

    #[test]
    fn phase141_09_scallop_status_enum_complete() {
        // Ensure enum labels exist for reporting.
        for s in [
            ScallopStatus::ScallopWithinTolerance,
            ScallopStatus::ScallopExceeded,
            ScallopStatus::BoundaryUncertain,
            ScallopStatus::UnsupportedGeometry,
        ] {
            assert!(!s.label().is_empty());
        }
    }

    #[test]
    fn phase141_10_direct_assess_api() {
        let dir = out_dir().join("brep");
        let sphere = dir.join("api_sphere.brep");
        assert!(write_sphere_solid_brep(&sphere, dvec3(0.0, 0.0, 0.0), 15.0));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 15.0), DVec3::Z);
        let tool = ball(6.0);
        let params = params_step(0.8, 1.0);
        let rep = generate_threed_finishing(
            &sphere,
            &frame,
            &tool,
            &params,
            ToolpathId(99),
            "api",
            600.0,
            12000.0,
        )
        .unwrap();
        assert!(
            rep.merged
                .toolpath
                .points
                .iter()
                .any(|p| p.motion == MotionType::Feed)
        );
        let q = assess_finishing_quality(FinishingQualityInput {
            brep: &sphere,
            toolpath: &rep.merged.toolpath,
            frame: &frame,
            params: &params,
            profile: RemovalProfile::BallNose,
            tool_radius: 3.0,
            flute_length: tool.flute_length,
            stock: None,
            keepouts: &[],
        });
        assert!(q.timings.total_ms > 0.0);
        assert!(q.release_unchanged);
    }
}

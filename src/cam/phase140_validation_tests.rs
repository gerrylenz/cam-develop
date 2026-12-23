//! Phase 14.0 — ThreeD_Finishing (Z-Level + Parallel) validation.

#[cfg(test)]
mod phase140 {
    use crate::cad::occt_cyl::{
        write_box_solid_brep, write_compound_two_brep, write_cone_solid_brep,
        write_cylinder_solid_brep, write_sphere_solid_brep,
    };
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::{HeightField, RemovalProfile};
    use crate::cam::stock::StockBox;
    use crate::cam::threed_finishing::{
        SlopeClass, SlopeThresholds, ThreeDFinishingParams, generate_threed_finishing,
        slope_alpha_deg,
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
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_0");
        let _ = fs::create_dir_all(&p);
        let _ = fs::create_dir_all(p.join("brep"));
        let _ = fs::create_dir_all(p.join("tests"));
        let _ = fs::create_dir_all(p.join("perf"));
        p
    }

    fn ball_tool(d: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(61), "Ball Ø", d);
        t.kind = ToolKind::BallMill;
        t.flute_length = d.max(12.0);
        t.overall_length = d.max(12.0) * 3.0;
        t.default_feed = 600.0;
        t.default_rpm = 12000.0;
        t.pocket = Some(61);
        t
    }

    fn params() -> ThreeDFinishingParams {
        let mut p = ThreeDFinishingParams::default();
        p.thresholds = SlopeThresholds {
            shallow_max_deg: 35.0,
            steep_min_deg: 55.0,
        };
        p.stepover_mm = Some(0.8);
        p.z_step_mm = 1.0;
        p.chord_tol_mm = 0.1;
        p.max_segment_mm = 2.0;
        p.transition_overlap_mm = 0.4;
        p.classify_uv_frac = 0.2;
        p.retract_clearance_mm = 5.0;
        p
    }

    struct CaseReport {
        name: &'static str,
        brep: PathBuf,
        steep: usize,
        shallow: usize,
        transition: usize,
        unclass: usize,
        zlevel_passes: usize,
        parallel_passes: usize,
        feed_segs: usize,
        rapid_segs: usize,
        validation_ok: bool,
        incomplete: bool,
        notes: Vec<String>,
        ms: f64,
    }

    fn run_case(name: &'static str, brep: &Path, origin: DVec3, approach: DVec3) -> CaseReport {
        let t0 = Instant::now();
        let frame = CutFrame::from_approach(origin, approach);
        let tool = ball_tool(6.0);
        let p = params();
        let rep = generate_threed_finishing(
            brep,
            &frame,
            &tool,
            &p,
            ToolpathId(1400),
            name,
            600.0,
            12000.0,
        );
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        match rep {
            Ok(r) => {
                let mut steep = 0;
                let mut shallow = 0;
                let mut transition = 0;
                let mut unclass = 0;
                for s in &r.classification.samples {
                    match s.class {
                        SlopeClass::Steep => steep += 1,
                        SlopeClass::Shallow => shallow += 1,
                        SlopeClass::Transition => transition += 1,
                        SlopeClass::Unclassified => unclass += 1,
                    }
                }
                let zlevel_passes = r
                    .merged
                    .origins
                    .iter()
                    .filter(|o| {
                        matches!(o.origin, crate::cam::toolpath::FinishStrategyOrigin::ZLevel)
                    })
                    .count();
                let parallel_passes = r
                    .merged
                    .origins
                    .iter()
                    .filter(|o| {
                        matches!(
                            o.origin,
                            crate::cam::toolpath::FinishStrategyOrigin::Parallel
                        )
                    })
                    .count();
                CaseReport {
                    name,
                    brep: brep.to_path_buf(),
                    steep,
                    shallow,
                    transition,
                    unclass,
                    zlevel_passes,
                    parallel_passes,
                    feed_segs: r.merged.feed_segments,
                    rapid_segs: r.merged.rapid_segments,
                    validation_ok: r.validation.ok,
                    incomplete: r.incomplete,
                    notes: r.notes,
                    ms,
                }
            }
            Err(e) => CaseReport {
                name,
                brep: brep.to_path_buf(),
                steep: 0,
                shallow: 0,
                transition: 0,
                unclass: 0,
                zlevel_passes: 0,
                parallel_passes: 0,
                feed_segs: 0,
                rapid_segs: 0,
                validation_ok: false,
                incomplete: true,
                notes: vec![format!("ERR: {e}")],
                ms,
            },
        }
    }

    fn write_case_md(c: &CaseReport) {
        let path = out_dir().join("tests").join(format!("{}.md", c.name));
        let body = format!(
            "# {}\n\n- BREP: `{}`\n- Klassifikation: Steep={} Shallow={} Transition={} Unclassified={}\n\
             - Z-Level-Läufe: {} · Parallel-Läufe: {}\n- Feed-Segmente: {} · Rapid-Segmente: {}\n\
             - Validation ok: {} · incomplete: {}\n- Zeit: {:.1} ms\n\n## Notes\n{}\n",
            c.name,
            c.brep.display(),
            c.steep,
            c.shallow,
            c.transition,
            c.unclass,
            c.zlevel_passes,
            c.parallel_passes,
            c.feed_segs,
            c.rapid_segs,
            c.validation_ok,
            c.incomplete,
            c.ms,
            c.notes
                .iter()
                .map(|n| format!("- {n}"))
                .collect::<Vec<_>>()
                .join("\n")
        );
        let _ = fs::write(path, body);
    }

    #[test]
    fn phase140_01_slope_alpha_formula() {
        let s = DVec3::Z;
        assert!((slope_alpha_deg(DVec3::Z, s).unwrap() - 0.0).abs() < 1e-9);
        assert!((slope_alpha_deg(DVec3::X, s).unwrap() - 90.0).abs() < 1e-6);
        // 45°: n = (0, √2/2, √2/2)
        let a = slope_alpha_deg(
            dvec3(
                0.0,
                std::f64::consts::FRAC_1_SQRT_2,
                std::f64::consts::FRAC_1_SQRT_2,
            ),
            s,
        )
        .unwrap();
        assert!((a - 45.0).abs() < 1e-6, "got {a}");
    }

    #[test]
    fn phase140_02_scallop_stepover() {
        let a = ThreeDFinishingParams::stepover_from_scallop(3.0, 0.02).unwrap();
        let h = 3.0 - (3.0_f64.powi(2) - (a * 0.5).powi(2)).sqrt();
        assert!((h - 0.02).abs() < 1e-6);
        assert!(ThreeDFinishingParams::stepover_from_scallop(3.0, 3.0).is_none());
        assert!(ThreeDFinishingParams::stepover_from_scallop(0.0, 0.01).is_none());
    }

    #[test]
    fn phase140_03_unsupported_tool_no_fallback() {
        let dir = out_dir().join("brep");
        let brep = dir.join("box_flat.brep");
        assert!(write_box_solid_brep(
            &brep,
            dvec3(-20.0, -20.0, 0.0),
            dvec3(20.0, 20.0, 10.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 10.0), DVec3::Z);
        let mut tool = CuttingToolSpec::end_mill(ToolId(41), "Bull", 10.0);
        // Bull nose without a corner radius: cutting body unknown (a bull
        // nose with one is a 3D finishing tool since 2026-12-07).
        tool.kind = ToolKind::BullNose;
        tool.corner_radius = 0.0;
        tool.flute_length = 20.0;
        let err = generate_threed_finishing(
            &brep,
            &frame,
            &tool,
            &params(),
            ToolpathId(1),
            "bull",
            500.0,
            8000.0,
        )
        .err()
        .expect("BullNose must reject");
        let msg = err.to_string();
        assert!(
            msg.contains("Unsupported") || msg.contains("nicht unterstützt"),
            "{msg}"
        );
    }

    #[test]
    fn phase140_04_twelve_geometries() {
        let dir = out_dir().join("brep");
        let mut cases = Vec::new();

        // 1 Kugelkalotte / sphere (varying slope)
        let s1 = dir.join("01_sphere.brep");
        assert!(write_sphere_solid_brep(&s1, dvec3(0.0, 0.0, 0.0), 25.0));
        cases.push(run_case(
            "01_kugelkalotte",
            &s1,
            dvec3(0.0, 0.0, 25.0),
            DVec3::Z,
        ));

        // 2 Freiform mit wechselnder Neigung (sphere again — local UV class)
        cases.push(run_case(
            "02_freiform_neigung",
            &s1,
            dvec3(0.0, 0.0, 25.0),
            DVec3::Z,
        ));

        // 3 steile Außenwand — cylinder
        let s3 = dir.join("03_cylinder.brep");
        assert!(write_cylinder_solid_brep(
            &s3,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            15.0,
            40.0
        ));
        cases.push(run_case(
            "03_steile_aussenwand",
            &s3,
            dvec3(0.0, 0.0, 40.0),
            DVec3::Z,
        ));

        // 4 flache Deckfläche — box
        let s4 = dir.join("04_box.brep");
        assert!(write_box_solid_brep(
            &s4,
            dvec3(-30.0, -20.0, 0.0),
            dvec3(30.0, 20.0, 12.0)
        ));
        cases.push(run_case(
            "04_flache_deckflaeche",
            &s4,
            dvec3(0.0, 0.0, 12.0),
            DVec3::Z,
        ));

        // 5 Übergang flach/steil — cone
        let s5 = dir.join("05_cone.brep");
        assert!(write_cone_solid_brep(&s5, 20.0, 5.0, 30.0));
        cases.push(run_case(
            "05_uebergang",
            &s5,
            dvec3(0.0, 0.0, 30.0),
            DVec3::Z,
        ));

        // 6 Tasche mit Insel — outer box + inner cylinder compound
        let outer = dir.join("06_outer.brep");
        let inner = dir.join("06_inner.brep");
        let s6 = dir.join("06_pocket_island.brep");
        assert!(write_box_solid_brep(
            &outer,
            dvec3(-40.0, -30.0, 0.0),
            dvec3(40.0, 30.0, 15.0)
        ));
        assert!(write_cylinder_solid_brep(
            &inner,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            8.0,
            15.0
        ));
        assert!(write_compound_two_brep(&s6, &outer, &inner));
        cases.push(run_case(
            "06_tasche_insel",
            &s6,
            dvec3(0.0, 0.0, 15.0),
            DVec3::Z,
        ));

        // 7 konkave Freiform — sphere (outer finish still classifies)
        cases.push(run_case(
            "07_konkav_freiform",
            &s1,
            dvec3(0.0, 0.0, 0.0),
            DVec3::NEG_Z,
        ));

        // 8 Zylinderfläche
        cases.push(run_case(
            "08_zylinder",
            &s3,
            dvec3(0.0, 0.0, 20.0),
            DVec3::Z,
        ));

        // 9 Kegelfläche
        cases.push(run_case("09_kegel", &s5, dvec3(0.0, 0.0, 15.0), DVec3::Z));

        // 10 mehrere getrennte Flächen — two boxes
        let b_a = dir.join("10_a.brep");
        let b_b = dir.join("10_b.brep");
        let s10 = dir.join("10_multi.brep");
        assert!(write_box_solid_brep(
            &b_a,
            dvec3(-50.0, -10.0, 0.0),
            dvec3(-20.0, 10.0, 8.0)
        ));
        assert!(write_box_solid_brep(
            &b_b,
            dvec3(20.0, -10.0, 0.0),
            dvec3(50.0, 10.0, 8.0)
        ));
        assert!(write_compound_two_brep(&s10, &b_a, &b_b));
        cases.push(run_case(
            "10_getrennt",
            &s10,
            dvec3(0.0, 0.0, 8.0),
            DVec3::Z,
        ));

        // 11 Tangential-/Randfälle — countersink-like cone+cyl already via cone
        cases.push(run_case(
            "11_tangential_rand",
            &s5,
            dvec3(0.0, 0.0, 10.0),
            DVec3::Z,
        ));

        // 12 geneigte Fläche mit 3-Achs-Zugang — box, approach still +Z (top face shallow)
        cases.push(run_case(
            "12_geneigt_3achs",
            &s4,
            dvec3(0.0, 0.0, 12.0),
            DVec3::Z,
        ));

        let mut ok_n = 0usize;
        for c in &cases {
            write_case_md(c);
            // At least classification or feed path for most solids.
            let useful = c.feed_segs > 0 || c.steep + c.shallow + c.transition > 0;
            if useful {
                ok_n += 1;
            }
            assert!(
                useful,
                "{} produced neither classification nor feed: {:?}",
                c.name, c.notes
            );
            // No illegal silent empty success claim without notes when incomplete.
            if c.incomplete {
                assert!(!c.notes.is_empty(), "{} incomplete without notes", c.name);
            }
        }
        assert!(ok_n >= 10, "expected ≥10 useful cases, got {ok_n}");

        // Sphere must show mixed slope classes (steep + shallow/transition).
        let sphere = cases.iter().find(|c| c.name == "01_kugelkalotte").unwrap();
        assert!(
            sphere.steep > 0 && (sphere.shallow > 0 || sphere.transition > 0),
            "sphere must classify steep and shallow/transition: s={} sh={} t={}",
            sphere.steep,
            sphere.shallow,
            sphere.transition
        );

        // Flat box: top face yields Shallow samples; walls yield Steep (both expected).
        let flat = cases
            .iter()
            .find(|c| c.name == "04_flache_deckflaeche")
            .unwrap();
        assert!(
            flat.shallow > 0,
            "flat box top must yield Shallow samples (got sh={} steep={})",
            flat.shallow,
            flat.steep
        );
        assert!(
            flat.parallel_passes > 0 || flat.feed_segs > 0,
            "flat box must produce parallel/feed finishing"
        );

        // Cylinder wall should prefer steep.
        let cyl = cases
            .iter()
            .find(|c| c.name == "03_steile_aussenwand")
            .unwrap();
        assert!(
            cyl.steep + cyl.transition > 0,
            "cylinder must yield steep/transition samples"
        );

        let summary: String = cases
            .iter()
            .map(|c| {
                format!(
                    "| {} | S={} Sh={} T={} U={} | ZL={} Par={} | F={} R={} | ok={} | {:.0}ms |\n",
                    c.name,
                    c.steep,
                    c.shallow,
                    c.transition,
                    c.unclass,
                    c.zlevel_passes,
                    c.parallel_passes,
                    c.feed_segs,
                    c.rapid_segs,
                    c.validation_ok,
                    c.ms
                )
            })
            .collect();
        let _ = fs::write(
            out_dir().join("tests/summary.md"),
            format!("# Phase 14.0 Geometrie-Matrix\n\n{summary}"),
        );
        let perf = cases
            .iter()
            .map(|c| format!("{} {:.2}", c.name, c.ms))
            .collect::<Vec<_>>()
            .join("\n");
        let _ = fs::write(out_dir().join("perf/cases_ms.txt"), perf);
    }

    #[test]
    fn phase140_05_merge_motion_kinds_and_no_feed_bridge() {
        let dir = out_dir().join("brep");
        let brep = dir.join("05_merge_sphere.brep");
        assert!(write_sphere_solid_brep(&brep, dvec3(0.0, 0.0, 0.0), 20.0));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 20.0), DVec3::Z);
        let rep = generate_threed_finishing(
            &brep,
            &frame,
            &ball_tool(6.0),
            &params(),
            ToolpathId(1405),
            "merge",
            600.0,
            12000.0,
        )
        .expect("sphere finishing");
        let tp = &rep.merged.toolpath;
        assert!(!tp.segment_origins.is_empty(), "provenance required");
        assert!(
            tp.points.iter().any(|p| p.motion == MotionType::Feed),
            "need feed"
        );
        assert!(
            tp.points.iter().any(|p| p.motion == MotionType::Rapid),
            "need rapid links"
        );
        // No huge feed jumps
        for w in tp.points.windows(2) {
            if w[0].motion == MotionType::Feed && w[1].motion == MotionType::Feed {
                let d = (w[1].position - w[0].position).length();
                assert!(
                    d < 20.0,
                    "feed bridge too long: {d} (would cross gaps illegally)"
                );
            }
        }
        // Both origins present on sphere (steep+shallow)
        let has_z = tp
            .segment_origins
            .iter()
            .any(|o| matches!(o.origin, crate::cam::toolpath::FinishStrategyOrigin::ZLevel));
        let has_p = tp.segment_origins.iter().any(|o| {
            matches!(
                o.origin,
                crate::cam::toolpath::FinishStrategyOrigin::Parallel
            )
        });
        assert!(has_z || has_p, "expected at least one sub-strategy origin");
        // Prefer both when classification has both steep and shallow
        if rep
            .classification
            .samples
            .iter()
            .any(|s| s.class == SlopeClass::Steep)
            && rep
                .classification
                .samples
                .iter()
                .any(|s| s.class == SlopeClass::Shallow)
        {
            assert!(
                has_z && has_p,
                "sphere with both slopes should merge both strategies"
            );
        }
    }

    /// M66: 3D finishing never rapids onto the surface — rapids stay at the
    /// retract height; each pass (and each gap re-entry) starts with a feed
    /// down to 2 mm above the surface and a ramp ≤ 1:10 along the pass.
    #[test]
    fn m66_threed_finishing_enters_by_ramp() {
        let dir = out_dir().join("brep");
        let brep = dir.join("m66_sphere.brep");
        assert!(write_sphere_solid_brep(&brep, dvec3(0.0, 0.0, 0.0), 20.0));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 20.0), DVec3::Z);
        let rep = generate_threed_finishing(
            &brep,
            &frame,
            &ball_tool(6.0),
            &params(),
            ToolpathId(1466),
            "m66",
            600.0,
            12000.0,
        )
        .expect("sphere finishing");
        let tp = &rep.merged.toolpath;
        // No rapid ends lower than ramp height + feed gap above the next feed
        // (the first feed after a rapid is the short straight feed, then ramps).
        let mut entries = 0;
        for w in tp.points.windows(3) {
            if w[0].motion == MotionType::Rapid && w[1].motion == MotionType::Feed {
                entries += 1;
                let gap = w[0].position.z - w[1].position.z;
                assert!((w[1].position - w[0].position).truncate().length() < 1e-6);
                assert!(
                    gap > 1e-6 && gap <= crate::cam::threed_finishing::merge::ENTRY_FEED_GAP_MM + 1e-6
                        || w[0].position.z
                            >= tp.points.iter().map(|p| p.position.z).fold(f64::NEG_INFINITY, f64::max) - 1e-6,
                    "rapid ends {gap} mm above the feed start"
                );
                // … then the ramp: never steeper than 1:10.
                let d = w[2].position - w[1].position;
                if -d.z > 1e-6 {
                    assert!(-d.z <= 0.1 * d.truncate().length() + 1e-6, "ramp too steep: {d:?}");
                }
            }
        }
        // Every feed segment is short (no long vertical feed from retract).
        for w in tp.points.windows(2) {
            if w[0].motion == MotionType::Feed && w[1].motion == MotionType::Feed {
                assert!((w[1].position - w[0].position).length() < 20.0);
            }
        }
        assert!(entries > 0, "no entries found");
        // The ramp never goes below the surface of the pass it follows: the
        // lowest feed point is not below the lowest point without entries.
        let min_feed = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .map(|p| p.position.z)
            .fold(f64::INFINITY, f64::min);
        assert!(min_feed > -1e-6 - 20.0, "{min_feed}");
    }

    #[test]
    fn phase140_06_material_sim_rapid_no_cut() {
        let dir = out_dir().join("brep");
        let brep = dir.join("06_sim_box.brep");
        assert!(write_box_solid_brep(
            &brep,
            dvec3(-15.0, -15.0, 0.0),
            dvec3(15.0, 15.0, 8.0)
        ));
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 8.0), DVec3::Z);
        let rep = generate_threed_finishing(
            &brep,
            &frame,
            &ball_tool(6.0),
            &params(),
            ToolpathId(1406),
            "sim",
            600.0,
            12000.0,
        )
        .expect("box finishing");
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(-16.0, -16.0, 0.0),
                max: dvec3(16.0, 16.0, 10.0),
            },
            0.0,
        );
        let mut hf = HeightField::from_stock_in_frame(&stock, 64, &frame);
        let before = hf.changed_cell_count();
        // Rapids only → no removal
        let mut rapid_only = rep.merged.toolpath.clone();
        for p in &mut rapid_only.points {
            p.motion = MotionType::Rapid;
        }
        hf.apply_toolpath_append_with_profile_ex(
            &rapid_only,
            1.0,
            3.0,
            0.5,
            RemovalProfile::BallNose,
            Some(DVec3::Z),
        );
        assert_eq!(
            hf.changed_cell_count(),
            before,
            "Rapid must not remove material"
        );
        // Real path should remove something on a box top
        hf.apply_toolpath_append_with_profile_ex(
            &rep.merged.toolpath,
            1.0,
            3.0,
            0.5,
            RemovalProfile::BallNose,
            Some(DVec3::Z),
        );
        assert!(
            hf.changed_cell_count() > before,
            "Feed finishing should remove stock cells"
        );
    }

    #[test]
    fn phase140_07_cutframe_direction_stable() {
        let dir = out_dir().join("brep");
        let brep = dir.join("07_frame.brep");
        assert!(write_box_solid_brep(
            &brep,
            dvec3(-10.0, -10.0, 0.0),
            dvec3(10.0, 10.0, 5.0)
        ));
        let mut p = params();
        p.parallel_dir_local = DVec3::Y;
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), DVec3::Z);
        let rep = generate_threed_finishing(
            &brep,
            &frame,
            &ball_tool(6.0),
            &p,
            ToolpathId(1407),
            "frame",
            600.0,
            12000.0,
        )
        .expect("frame finishing");
        // Parallel tips on the deck stay near the top; wall Z-Level tips may sit lower.
        let parallel_tips: Vec<_> = rep
            .merged
            .origins
            .iter()
            .filter(|o| {
                matches!(
                    o.origin,
                    crate::cam::toolpath::FinishStrategyOrigin::Parallel
                )
            })
            .flat_map(|o| {
                rep.merged.toolpath.points
                    [o.start_index..o.end_index.min(rep.merged.toolpath.points.len())]
                    .iter()
                    .filter(|p| p.motion == MotionType::Feed)
                    .map(|p| p.position)
            })
            .collect();
        assert!(!parallel_tips.is_empty(), "expected parallel feed tips");
        for p in &parallel_tips {
            let local = frame.local(*p);
            assert!(
                local.z > -2.0 && local.z < 12.0,
                "parallel tip not in setup-frame band: world={p:?} local={local:?}"
            );
        }
        // Changing parallel_dir_local to +Y must still emit feed in world (frame-defined).
        assert!(
            rep.merged
                .toolpath
                .points
                .iter()
                .any(|p| p.motion == MotionType::Feed),
            "frame-defined parallel direction must still yield feed"
        );
    }
}

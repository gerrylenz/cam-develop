//! Phase 13.22 — G-code export fidelity. Seed 132200.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::export_fidelity::{
        EXPORT_XYZ_DECIMALS, compare_export_roundtrip, export_max_point_error_mm,
        export_text_has_forbidden_motion, parse_cam_develop_export, quantize_mm,
        quantize_point_xyz, quantize_toolpath,
    };
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, Connectivity, RestMachiningStatus,
        assess_swept_assembly_collision, evaluate_rest_candidates, extract_rest_components,
        run_rest_preflight_ex, set_envelope_endpoint_check, set_prismatic_analytic_narrow,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve, set_incremental_diagnose,
    };
    use crate::cam::rest_volume3d::{
        RestVolume3D, set_stamp_make_mut_once, set_stamp_tight_candidates,
    };
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::cam::toolpath_export::{
        assert_machine_executable_for_export, format_toolpath_gcode,
        format_toolpath_gcode_with_origin,
    };
    use crate::cam::wcs::WcsFrame;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{OperationId, ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::path::PathBuf;
    use std::time::Instant;

    const SEED: u64 = 132_200;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_22")
    }

    fn tp(name: &str, pts: Vec<ToolpathPoint>) -> Toolpath {
        Toolpath::new(ToolpathId(SEED), name, pts)
    }

    fn strip_comment_line(line: &str) -> String {
        let mut s = line.to_string();
        while let (Some(a), Some(b)) = (s.find('('), s.find(')')) {
            if b > a {
                s.replace_range(a..=b, " ");
            } else {
                break;
            }
        }
        s
    }

    #[test]
    fn phase1322_quantization_bounds() {
        assert_eq!(EXPORT_XYZ_DECIMALS, 4);
        let eps = 0.5 * 10f64.powi(-(EXPORT_XYZ_DECIMALS as i32));
        assert!((eps - 5e-5).abs() < 1e-18);
        assert!((export_max_point_error_mm() - 3.0_f64.sqrt() * eps).abs() < 1e-15);
        // Half-unit rounding: 1.23455 → 1.2346 or 1.2345 depending on banker's; use clear case.
        assert_eq!(quantize_mm(1.23454, 4), 1.2345);
        assert_eq!(quantize_mm(1.23456, 4), 1.2346);
        let p = quantize_point_xyz(dvec3(1.234567, -9.876543, 0.000049));
        assert_eq!(p, dvec3(1.2346, -9.8765, 0.0000));
    }

    #[test]
    fn phase1322_export_matrix_roundtrip() {
        let mut log = vec![format!("seed={SEED}")];
        let cases: Vec<(&str, Toolpath)> = vec![
            (
                "A_simple",
                tp(
                    "A",
                    vec![
                        ToolpathPoint::xyz(dvec3(0.0, 0.0, 20.0), MotionType::Rapid),
                        ToolpathPoint::xyz(dvec3(0.0, 0.0, 2.0), MotionType::Feed)
                            .with_rates(Some(200.0), Some(3000.0)),
                        ToolpathPoint::xyz(dvec3(10.0, 0.0, 2.0), MotionType::Feed)
                            .with_rates(Some(200.0), Some(3000.0)),
                    ],
                ),
            ),
            (
                "B_many_feed",
                tp(
                    "B",
                    (0..20)
                        .map(|i| {
                            ToolpathPoint::xyz(
                                dvec3(i as f64, 0.0, 1.0),
                                if i == 0 {
                                    MotionType::Rapid
                                } else {
                                    MotionType::Feed
                                },
                            )
                            .with_rates(Some(150.0), None)
                        })
                        .collect(),
                ),
            ),
            (
                "C_rapid_feed_rapid",
                tp(
                    "C",
                    vec![
                        ToolpathPoint::xyz(dvec3(0.0, 0.0, 30.0), MotionType::Rapid),
                        ToolpathPoint::xyz(dvec3(0.0, 0.0, 1.0), MotionType::Rapid),
                        ToolpathPoint::xyz(dvec3(5.0, 0.0, 1.0), MotionType::Feed)
                            .with_rates(Some(100.0), None),
                        ToolpathPoint::xyz(dvec3(5.0, 0.0, 30.0), MotionType::Rapid),
                    ],
                ),
            ),
            (
                "D_short",
                tp(
                    "D",
                    vec![
                        ToolpathPoint::xyz(dvec3(0.0, 0.0, 1.0), MotionType::Feed)
                            .with_rates(Some(50.0), None),
                        ToolpathPoint::xyz(dvec3(1e-4, 0.0, 1.0), MotionType::Feed)
                            .with_rates(Some(50.0), None),
                    ],
                ),
            ),
            (
                "E_large",
                tp(
                    "E",
                    vec![
                        ToolpathPoint::xyz(dvec3(1.0e5, -2.0e4, 1.0e3), MotionType::Rapid),
                        ToolpathPoint::xyz(
                            dvec3(1.0e5 + 12.34567, -2.0e4, 1.0e3),
                            MotionType::Feed,
                        )
                        .with_rates(Some(80.0), None),
                    ],
                ),
            ),
            (
                "F_negative",
                tp(
                    "F",
                    vec![
                        ToolpathPoint::xyz(dvec3(-12.5, -0.25, -3.0), MotionType::Feed)
                            .with_rates(Some(90.0), None),
                        ToolpathPoint::xyz(dvec3(-13.0, -1.0, -3.0), MotionType::Feed)
                            .with_rates(Some(90.0), None),
                    ],
                ),
            ),
            (
                "G_near_zero",
                tp(
                    "G",
                    vec![
                        ToolpathPoint::xyz(dvec3(1e-7, -1e-7, 0.0), MotionType::Rapid),
                        ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Feed)
                            .with_rates(Some(10.0), None),
                    ],
                ),
            ),
            (
                "H_extra_decimals",
                tp(
                    "H",
                    vec![
                        ToolpathPoint::xyz(
                            dvec3(1.23456789, 2.34567891, 3.45678912),
                            MotionType::Feed,
                        )
                        .with_rates(Some(123.456789), None),
                        ToolpathPoint::xyz(
                            dvec3(1.23456789 + 1.0, 2.34567891, 3.45678912),
                            MotionType::Feed,
                        )
                        .with_rates(Some(123.456789), None),
                    ],
                ),
            ),
            (
                "I_same_xyz_diff_motion",
                tp(
                    "I",
                    vec![
                        ToolpathPoint::xyz(dvec3(1.0, 2.0, 3.0), MotionType::Rapid),
                        ToolpathPoint::xyz(dvec3(1.0, 2.0, 3.0), MotionType::Feed)
                            .with_rates(Some(40.0), None),
                        ToolpathPoint::xyz(dvec3(2.0, 2.0, 3.0), MotionType::Feed)
                            .with_rates(Some(40.0), None),
                    ],
                ),
            ),
            (
                "J_feeds",
                tp(
                    "J",
                    vec![
                        ToolpathPoint::xyz(dvec3(0.0, 0.0, 1.0), MotionType::Feed)
                            .with_rates(Some(0.01), None),
                        ToolpathPoint::xyz(dvec3(1.0, 0.0, 1.0), MotionType::Feed)
                            .with_rates(Some(99999.999), None),
                    ],
                ),
            ),
        ];

        for (name, path) in &cases {
            let frame = WcsFrame::default();
            let q = quantize_toolpath(path, &frame);
            let text = format_toolpath_gcode(&q).unwrap();
            assert!(
                export_text_has_forbidden_motion(&text).is_empty(),
                "{name} forbidden {:?}",
                export_text_has_forbidden_motion(&text)
            );
            let parsed = parse_cam_develop_export(&text).unwrap();
            let rep = compare_export_roundtrip(&q, &parsed).unwrap();
            assert!(rep.identical_motion_kinds, "{name}");
            assert!(rep.identical_count, "{name}");
            assert!(
                rep.max_position_error_mm <= export_max_point_error_mm() + 1e-12,
                "{name} err {}",
                rep.max_position_error_mm
            );
            // Rapid/Feed kinds preserved vs original (before extra quantization of already-q).
            for (a, b) in path.points.iter().zip(parsed.iter()) {
                assert_eq!(a.motion, b.motion, "{name}");
            }
            log.push(format!(
                "{name} points={} max_err={:.9} rapid={} feed={}",
                rep.point_count, rep.max_position_error_mm, rep.rapid_count, rep.feed_count
            ));
        }

        // K — G20/G21: export is G21 only; G20 must fail the contract parser.
        let g20 = "G20\nG90\nG0 X1 Y0 Z0\n";
        assert!(parse_cam_develop_export(g20).is_err());
        log.push("K_g20 rejected=true".into());

        // L — G91 rejected.
        let g91 = "G21\nG91\nG0 X1 Y0 Z0\n";
        assert!(parse_cam_develop_export(g91).is_err());
        log.push("L_g91 rejected=true".into());

        // M — WCS origin: coordinates already transformed; roundtrip in local.
        let world = tp(
            "M",
            vec![
                ToolpathPoint::xyz(dvec3(100.0, 50.0, 20.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(110.0, 50.0, 2.0), MotionType::Feed)
                    .with_rates(Some(200.0), None),
            ],
        );
        let origin = dvec3(100.0, 50.0, 0.0);
        let text = format_toolpath_gcode_with_origin(&world, origin).unwrap();
        let parsed = parse_cam_develop_export(&text).unwrap();
        assert!((parsed[0].position - dvec3(0.0, 0.0, 20.0)).length() < 1e-9);
        assert!((parsed[1].position - dvec3(10.0, 0.0, 2.0)).length() < 1e-9);
        log.push("M_wcs_origin local_roundtrip=ok".into());

        // N — tool length compensation not emitted as a motion word.
        let plain = format_toolpath_gcode(&cases[0].1).unwrap();
        assert!(export_text_has_forbidden_motion(&plain).is_empty());
        let code_only: String = plain
            .lines()
            .map(strip_comment_line)
            .collect::<Vec<_>>()
            .join("\n");
        assert!(!code_only.split_whitespace().any(|t| {
            matches!(
                t.to_ascii_uppercase().as_str(),
                "G43" | "G41" | "G42" | "G44"
            )
        }));
        log.push("N_no_g43=true".into());

        // O — unsupported path modes rejected.
        for bad in [
            "G21\nG90\nG64\nG0 X0 Y0 Z0\n",
            "G21\nG90\nG2 X1 Y0 I0.5 J0\n",
        ] {
            assert!(parse_cam_develop_export(bad).is_err());
        }
        log.push("O_g64_g2_rejected=true".into());

        // P — circular source is already linear in the toolpath (12 chords).
        let mut circ = Vec::new();
        let r = 5.0;
        for i in 0..=12 {
            let a = std::f64::consts::TAU * (i as f64) / 12.0;
            circ.push(
                ToolpathPoint::xyz(dvec3(r * a.cos(), r * a.sin(), 1.0), MotionType::Feed)
                    .with_rates(Some(100.0), None),
            );
        }
        let cpath = tp("P", circ);
        let text = format_toolpath_gcode(&quantize_toolpath(&cpath, &WcsFrame::default())).unwrap();
        assert!(export_text_has_forbidden_motion(&text).is_empty());
        let parsed = parse_cam_develop_export(&text).unwrap();
        assert_eq!(parsed.len(), 13);
        log.push("P_circle_source_linear_export=ok".into());

        // Q — 3-axis export guard.
        assert!(assert_machine_executable_for_export(DVec3::Z, DVec3::Z).is_ok());
        assert!(assert_machine_executable_for_export(DVec3::X, DVec3::Z).is_err());
        log.push("Q_tilt_export_blocked=true".into());

        // R — no optional path compression exists; export point count = toolpath count.
        let text = format_toolpath_gcode(&cases[1].1).unwrap();
        let n_moves = text
            .lines()
            .filter(|l| {
                let u = strip_comment_line(l).trim().to_ascii_uppercase();
                matches!(
                    u.split_whitespace().next(),
                    Some("G0") | Some("G00") | Some("G1") | Some("G01")
                )
            })
            .count();
        assert_eq!(n_moves, cases[1].1.points.len());
        log.push("R_no_compression=true".into());

        let _ = std::fs::create_dir_all(art().join("logs"));
        let _ = std::fs::write(art().join("logs/differential.txt"), log.join("\n") + "\n");
    }

    #[test]
    fn phase1322_export_collision_matches_quantized() {
        set_incremental_diagnose(true);
        set_stamp_make_mut_once(true);
        set_stamp_tight_candidates(true);
        set_envelope_endpoint_check(true);
        set_prismatic_analytic_narrow(true);
        let (doc, scene) = StepImporter::new(OcctKernel::new())
            .import(
                std::path::Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/phase8/plan_rect.step")),
                0.2,
            )
            .expect("import");
        let finished = doc.bounding_box.expect("bb");
        let stock = StockBox::from_aabb(
            Aabb {
                min: finished.min,
                max: dvec3(finished.max.x + 20.0, finished.max.y, finished.max.z),
            },
            0.0,
        );
        // U4: the engage gate (bound = half cell) proves Ø2 adaptive rest only on
        // 0.25 mm Occupancy (the former 0.5/96 grid was capped to 1.25 mm cells).
        let rest = RestVolume3D::from_stock_ex(&stock, 0.25, 480);
        let before_fp = rest.occupancy_content_fingerprint();
        let body_ids = match crate::cam::rest_material_compare::resolve_target_geometry(&doc, None)
        {
            TargetGeometryResolve::Ok { body_ids } => body_ids,
            other => panic!("{other:?}"),
        };
        let cmp = crate::cam::rest_material_compare::compare_rest_to_target(
            &rest,
            &stock,
            &doc,
            &scene,
            &body_ids,
            CompareOptions {
                brep_tol_mm: BREP_CLASSIFY_TOL_MM,
                collect_overlay: false,
                sample_exterior_insufficient: true,
            },
        )
        .unwrap();
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let mut tool = CuttingToolSpec::end_mill(ToolId(1322), "Demo-EM2", 2.0);
        tool.flute_length = 80.0;
        tool.overall_length = 100.0;
        tool.kind = ToolKind::EndMill;
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[tool.clone()],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let cand = rep
            .candidates
            .iter()
            .find(|c| {
                c.operation_kind == Some(OperationKind::AdaptiveClearing)
                    && c.tool_name.as_deref() == Some("Demo-EM2")
                    && matches!(
                        c.status,
                        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                    )
            })
            .expect("adaptive");
        let m = 20.0;
        let env = Aabb {
            min: dvec3(
                stock.aabb.min.x - m,
                stock.aabb.min.y - m,
                stock.aabb.min.z - m,
            ),
            max: dvec3(
                stock.aabb.max.x + m,
                stock.aabb.max.y + m,
                stock.aabb.max.z + m,
            ),
        };
        let table_bb = crate::cam::machine::machine_table_aabb(Some(&stock));
        let table_cad = crate::cam::machine::machine_table_cad(&table_bb);
        let access_ctx = AccessibilityContext {
            stock: Some(&stock),
            table: Some(&table_bb),
            table_cad: table_cad.as_ref(),
            work_envelope: Some(&env),
            envelope_quality:
                crate::cam::rest_machining::GeometryQuality::ConservativeBoundingVolume,
            sample_count: 96,
            ..AccessibilityContext::default()
        };

        let mut perf = Vec::new();
        let t0 = Instant::now();
        let pkg = run_rest_preflight_ex(
            cand,
            0,
            &rest,
            &stock,
            &tool,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            OperationId(3220),
            ToolpathId(3320),
            Some(&access_ctx),
        )
        .unwrap();
        let preflight_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let checked = pkg.toolpath.as_ref().expect("toolpath");
        // Tips are already on the export grid (preflight approach A).
        for p in &checked.points {
            let q = quantize_point_xyz(p.position);
            assert!(
                (q - p.position).length() < 1e-12,
                "preflight tip not quantized"
            );
        }

        let t_exp = Instant::now();
        let text = format_toolpath_gcode(checked).unwrap();
        let export_ms = t_exp.elapsed().as_secs_f64() * 1000.0;
        let export_path = art().join("gui/adaptive_export_test.nc");
        let _ = std::fs::create_dir_all(export_path.parent().unwrap());
        std::fs::write(&export_path, &text).unwrap();

        let t_parse = Instant::now();
        let parsed = parse_cam_develop_export(&text).unwrap();
        let parse_ms = t_parse.elapsed().as_secs_f64() * 1000.0;
        let t_cmp = Instant::now();
        let rep = compare_export_roundtrip(checked, &parsed).unwrap();
        let cmp_ms = t_cmp.elapsed().as_secs_f64() * 1000.0;
        assert!(rep.identical_motion_kinds);
        assert_eq!(rep.point_count, checked.points.len());

        // Collision on the reconstructed polyline (world = export coords for identity WCS).
        let recon = Toolpath::new(ToolpathId(3321), "recon", parsed);
        let t_col = Instant::now();
        let swept =
            assess_swept_assembly_collision(&recon, &tool, DVec3::Z, &rest, &cmp, &access_ctx);
        let coll_ms = t_col.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(swept.status, CollisionStatus::Clear);
        assert_eq!(Some(swept.status), pkg.preflight.collision_status);
        assert_eq!(Some(swept.checked_segments), pkg.preflight.swept_segments);
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);

        perf.push(format!(
            "preflight_ms={preflight_ms:.3} export_ms={export_ms:.3} parse_ms={parse_ms:.3} \
             compare_ms={cmp_ms:.3} recon_collision_ms={coll_ms:.3} points={} \
             max_err={:.9} status={:?} collision={:?} segments={}",
            checked.points.len(),
            rep.max_position_error_mm,
            pkg.preflight.status,
            pkg.preflight.collision_status,
            swept.checked_segments
        ));
        for (label, n) in [("small", 10usize), ("medium", 500usize)] {
            let pts: Vec<_> = (0..=n)
                .map(|i| {
                    ToolpathPoint::xyz(dvec3(i as f64 * 0.1, 0.0, 1.0), MotionType::Feed)
                        .with_rates(Some(100.0), None)
                })
                .collect();
            let path = quantize_toolpath(&tp("perf", pts), &WcsFrame::default());
            let t1 = Instant::now();
            let text = format_toolpath_gcode(&path).unwrap();
            let e = t1.elapsed().as_secs_f64() * 1000.0;
            let t2 = Instant::now();
            let p = parse_cam_develop_export(&text).unwrap();
            let pr = t2.elapsed().as_secs_f64() * 1000.0;
            let _ = compare_export_roundtrip(&path, &p).unwrap();
            perf.push(format!(
                "{label}_points={} export_ms={e:.3} parse_ms={pr:.3}",
                path.points.len()
            ));
        }
        let _ = std::fs::create_dir_all(art().join("perf"));
        let _ = std::fs::write(art().join("perf/export_perf.txt"), perf.join("\n") + "\n");
        let _ = std::fs::write(art().join("logs/export_perf.txt"), perf.join("\n") + "\n");
    }
}

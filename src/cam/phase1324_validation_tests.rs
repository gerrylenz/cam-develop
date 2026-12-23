//! Phase 13.24 — unified PreparedExport for Preflight and Toolbar. Seed 132400.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::export_fidelity::{
        EXPORT_XYZ_DECIMALS, FeedContractError, PreparedExport, apply_feed_contract_in_place,
        back_transform_parsed_to_world, export_source_fingerprint, parse_cam_develop_export,
        prepare_authoritative_export_path, quantize_point_xyz, rigid_local_to_world,
        rigid_world_to_local, wcs_frames_equivalent,
    };
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, Connectivity, RestMachiningStatus,
        assess_swept_assembly_collision, evaluate_rest_candidates, extract_rest_components,
        run_rest_preflight_with_export_wcs, set_envelope_endpoint_check,
        set_prismatic_analytic_narrow,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve, set_incremental_diagnose,
    };
    use crate::cam::rest_volume3d::{
        RestVolume3D, set_stamp_make_mut_once, set_stamp_tight_candidates,
    };
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{DEFAULT_FEED_RATE, MotionType, Toolpath, ToolpathPoint};
    use crate::cam::toolpath_export::{format_prepared_export, format_toolpath_gcode_with_frame};
    use crate::cam::wcs::WcsFrame;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{OperationId, ToolId, ToolpathId};
    use glam::{DMat3, DQuat, DVec3, dvec3};
    use std::f64::consts::FRAC_PI_4;
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    const SEED: u64 = 132_400;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_24")
    }

    fn write_line(rel: &str, body: &str) {
        let p = art().join(rel);
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let _ = fs::write(p, body);
    }

    fn tp(name: &str, pts: Vec<ToolpathPoint>) -> Toolpath {
        Toolpath::new(ToolpathId(SEED), name, pts)
    }

    fn sample() -> Toolpath {
        tp(
            "p1324",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 20.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 2.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(10.0, 0.0, 2.0), MotionType::Feed)
                    .with_rates(Some(250.0), Some(3000.0)),
                ToolpathPoint::xyz(dvec3(10.0, 5.0, 2.0), MotionType::Feed)
                    .with_rates(Some(180.0), Some(3000.0)),
                ToolpathPoint::xyz(dvec3(10.0, 5.0, 20.0), MotionType::Rapid),
            ],
        )
    }

    #[test]
    fn phase1324_prepare_idempotent_same_frame() {
        let world = sample();
        let frame =
            WcsFrame::try_from_origin_matrix(dvec3(1.0, -2.0, 0.5), DMat3::from_rotation_z(0.2))
                .unwrap();
        let a = PreparedExport::prepare(&world, &frame).unwrap();
        let b = PreparedExport::prepare(a.world_toolpath(), &frame).unwrap();
        assert_eq!(a.wcs_points().len(), b.wcs_points().len());
        for (p, q) in a.wcs_points().iter().zip(b.wcs_points().iter()) {
            assert!((p.position - q.position).length() < 1e-12);
            assert_eq!(p.motion, q.motion);
            assert_eq!(p.feed_rate, q.feed_rate);
        }
        for (p, q) in a
            .world_toolpath()
            .points
            .iter()
            .zip(b.world_toolpath().points.iter())
        {
            assert!((p.position - q.position).length() < 1e-12);
        }
        let g1 = a.format_gcode();
        let g2 = PreparedExport::prepare(&world, &frame)
            .unwrap()
            .format_gcode();
        assert_eq!(g1, g2, "repeated prepare+emit must be bit-identical");
    }

    #[test]
    fn phase1324_differential_a_to_o() {
        let mut log = vec![format!("seed={SEED}")];
        let cases: Vec<(&str, WcsFrame, DMat3, DVec3)> = vec![
            (
                "A_identity",
                WcsFrame::default(),
                DMat3::IDENTITY,
                DVec3::ZERO,
            ),
            (
                "B_translation",
                WcsFrame {
                    origin: dvec3(12.5, -3.25, 1.0),
                    orientation: DQuat::IDENTITY,
                },
                DMat3::IDENTITY,
                dvec3(12.5, -3.25, 1.0),
            ),
            (
                "C_rot_x",
                WcsFrame::try_from_origin_matrix(DVec3::ZERO, DMat3::from_rotation_x(0.15))
                    .unwrap(),
                DMat3::from_rotation_x(0.15),
                DVec3::ZERO,
            ),
            (
                "D_rot_y",
                WcsFrame::try_from_origin_matrix(DVec3::ZERO, DMat3::from_rotation_y(-0.2))
                    .unwrap(),
                DMat3::from_rotation_y(-0.2),
                DVec3::ZERO,
            ),
            (
                "E_rot_z",
                WcsFrame::try_from_origin_matrix(DVec3::ZERO, DMat3::from_rotation_z(FRAC_PI_4))
                    .unwrap(),
                DMat3::from_rotation_z(FRAC_PI_4),
                DVec3::ZERO,
            ),
            (
                "F_combo",
                WcsFrame::try_from_origin_matrix(
                    dvec3(5.0, 2.0, -1.0),
                    DMat3::from_rotation_z(0.3),
                )
                .unwrap(),
                DMat3::from_rotation_z(0.3),
                dvec3(5.0, 2.0, -1.0),
            ),
            (
                "G_neg_large",
                WcsFrame {
                    origin: dvec3(-1.0e4, 2.0e4, -50.0),
                    orientation: DQuat::IDENTITY,
                },
                DMat3::IDENTITY,
                dvec3(-1.0e4, 2.0e4, -50.0),
            ),
        ];

        for (name, frame, indep_r, indep_o) in &cases {
            let world = if *name == "G_neg_large" {
                tp(
                    "G",
                    vec![
                        ToolpathPoint::xyz(dvec3(1.0e4, -2.0e4, 100.0), MotionType::Rapid),
                        ToolpathPoint::xyz(dvec3(1.0001e4, -2.0e4, 1.0), MotionType::Feed)
                            .with_rates(Some(200.0), None),
                    ],
                )
            } else {
                sample()
            };
            let mut prep = PreparedExport::prepare(&world, frame).unwrap();
            prep.validate_roundtrip().unwrap();
            // Independent forward
            let mut max_fwd = 0.0_f64;
            for (i, p) in world.points.iter().enumerate() {
                let local = rigid_world_to_local(*indep_o, *indep_r, p.position);
                let q = quantize_point_xyz(local);
                max_fwd = max_fwd.max((prep.wcs_points()[i].position - q).length());
                let world_q = rigid_local_to_world(*indep_o, *indep_r, q);
                max_fwd =
                    max_fwd.max((prep.world_toolpath().points[i].position - world_q).length());
            }
            let parsed = parse_cam_develop_export(&prep.format_gcode()).unwrap();
            let back = back_transform_parsed_to_world(&parsed, *indep_o, *indep_r);
            let mut max_back = 0.0_f64;
            for (a, b) in prep.world_toolpath().points.iter().zip(back.iter()) {
                assert_eq!(a.motion, b.motion);
                max_back = max_back.max((a.position - b.position).length());
            }
            assert!(max_fwd < 1e-9, "{name} fwd {max_fwd}");
            assert!(max_back < 1e-9, "{name} back {max_back}");
            assert_eq!(
                prep.source_fingerprint(),
                export_source_fingerprint(&world, frame)
            );
            log.push(format!(
                "{name} OK fwd={max_fwd:.3e} back={max_back:.3e} fp={}",
                prep.source_fingerprint()
            ));
        }

        // H — quantization boundary
        let p = dvec3(1.23455, 2.34565, 3.45675);
        let id = WcsFrame::default();
        let prep = PreparedExport::prepare(
            &tp(
                "H",
                vec![ToolpathPoint::xyz(p, MotionType::Feed).with_rates(Some(200.0), None)],
            ),
            &id,
        )
        .unwrap();
        assert_eq!(prep.wcs_points()[0].position, quantize_point_xyz(p));
        log.push("H_quant_boundary OK".into());

        // I — rapid/feed
        let prep = PreparedExport::prepare(&sample(), &WcsFrame::default()).unwrap();
        assert_eq!(prep.wcs_points()[0].motion, MotionType::Rapid);
        assert_eq!(prep.wcs_points()[1].motion, MotionType::Feed);
        log.push("I_rapid_feed OK".into());

        // J — missing feed → default
        let miss = sample();
        assert!(miss.points[1].feed_rate.is_none());
        let prep = PreparedExport::prepare(&miss, &WcsFrame::default()).unwrap();
        assert_eq!(prep.wcs_points()[1].feed_rate, Some(DEFAULT_FEED_RATE));
        log.push("J_missing_feed OK".into());

        // K — invalid feed
        let bad = tp(
            "K",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Feed)
                    .with_rates(Some(0.0), None),
            ],
        );
        assert!(PreparedExport::prepare(&bad, &WcsFrame::default()).is_err());
        log.push("K_invalid_feed REJECTED".into());

        // L — invalid WCS
        let mut bad_f = WcsFrame::default();
        bad_f.origin = dvec3(f64::NAN, 0.0, 0.0);
        assert!(PreparedExport::prepare(&sample(), &bad_f).is_err());
        log.push("L_invalid_wcs REJECTED".into());

        // M — short segments
        let mut short = Vec::new();
        for i in 0..30 {
            short.push(
                ToolpathPoint::xyz(dvec3(i as f64 * 0.01, 0.0, 1.0), MotionType::Feed)
                    .with_rates(Some(200.0), None),
            );
        }
        let prep = PreparedExport::prepare(&tp("M", short), &WcsFrame::default()).unwrap();
        assert_eq!(prep.wcs_points().len(), 30);
        log.push("M_short_seg OK".into());

        // N — tool axis via frame (3-axis Z preserved under Z rotation)
        let rz =
            WcsFrame::try_from_origin_matrix(DVec3::ZERO, DMat3::from_rotation_z(0.4)).unwrap();
        assert!((rz.tool_axis() - DVec3::Z).length() < 1e-12);
        log.push("N_tool_axis_z_rot OK".into());

        // O — non-rigid
        assert!(
            WcsFrame::try_from_origin_matrix(
                DVec3::ZERO,
                DMat3::from_diagonal(dvec3(1.1, 1.0, 1.0))
            )
            .is_err()
        );
        log.push("O_non_rigid REJECTED".into());

        write_line("logs/differential.txt", &log.join("\n"));
        write_line(
            "EXPORT_PREPARATION_DIFFERENTIAL.md",
            &format!(
                "# Export Preparation Differential\n\nSeed {SEED}.\n\n```\n{}\n```\n",
                log.join("\n")
            ),
        );
    }

    #[test]
    fn phase1324_preflight_toolbar_parity() {
        set_incremental_diagnose(true);
        set_stamp_make_mut_once(true);
        set_stamp_tight_candidates(true);
        set_prismatic_analytic_narrow(true);
        set_envelope_endpoint_check(true);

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
        let mut tool = CuttingToolSpec::end_mill(ToolId(1324), "Demo-EM2", 2.0);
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
            .expect("adaptive")
            .clone();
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
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            table: Some(&table_bb),
            table_cad: table_cad.as_ref(),
            work_envelope: Some(&env),
            envelope_quality:
                crate::cam::rest_machining::GeometryQuality::ConservativeBoundingVolume,
            sample_count: 96,
            ..AccessibilityContext::default()
        };

        let frames: Vec<(&str, WcsFrame)> = vec![
            ("identity", WcsFrame::default()),
            (
                "translation",
                WcsFrame {
                    origin: dvec3(3.0, -2.0, 0.5),
                    orientation: DQuat::IDENTITY,
                },
            ),
            (
                "rotation",
                WcsFrame::try_from_origin_matrix(DVec3::ZERO, DMat3::from_rotation_z(0.12))
                    .unwrap(),
            ),
            (
                "combo",
                WcsFrame::try_from_origin_matrix(
                    dvec3(1.5, 0.5, 0.0),
                    DMat3::from_rotation_z(-0.08),
                )
                .unwrap(),
            ),
        ];

        let mut rows = Vec::new();
        let mut perf = Vec::new();
        for (name, frame) in &frames {
            let t0 = Instant::now();
            let pkg = run_rest_preflight_with_export_wcs(
                &cand,
                0,
                &rest,
                &stock,
                &tool,
                &doc,
                &scene,
                &cmp.target_geometry_id.body_ids,
                &cmp,
                OperationId(SEED),
                ToolpathId(SEED + 1),
                Some(&ctx),
                *frame,
            )
            .unwrap();
            let pre_ms = t0.elapsed().as_secs_f64() * 1000.0;
            assert!(pkg.preflight.status.is_accepted(), "{name}");
            let prep = pkg.prepared_export.as_ref().expect("prepared");
            assert!(prep.is_validated());
            assert!(prep.matches_frame(frame));
            assert!(wcs_frames_equivalent(&pkg.export_wcs, frame));

            // Toolbar path: emit from the same PreparedExport (no re-prepare).
            let t_ex = Instant::now();
            let g_toolbar = format_prepared_export(prep).unwrap();
            let export_ms = t_ex.elapsed().as_secs_f64() * 1000.0;
            let g_again = prep.format_gcode();
            assert_eq!(g_toolbar, g_again);

            let t_p = Instant::now();
            let parsed = parse_cam_develop_export(&g_toolbar).unwrap();
            let parse_ms = t_p.elapsed().as_secs_f64() * 1000.0;
            assert_eq!(parsed.len(), prep.wcs_points().len());
            for (a, b) in prep.wcs_points().iter().zip(parsed.iter()) {
                assert_eq!(a.motion, b.motion);
                assert!((a.position - b.position).length() < 1e-12);
            }

            let t_col = Instant::now();
            let swept = assess_swept_assembly_collision(
                prep.world_toolpath(),
                &tool,
                DVec3::Z,
                &rest,
                &cmp,
                &ctx,
            );
            let col_ms = t_col.elapsed().as_secs_f64() * 1000.0;
            assert_eq!(swept.status, CollisionStatus::Clear);
            assert_eq!(Some(swept.checked_segments), pkg.preflight.swept_segments);

            let path = art().join(format!("gui/{name}.nc"));
            let _ = fs::create_dir_all(path.parent().unwrap());
            fs::write(&path, &g_toolbar).unwrap();

            rows.push(format!(
                "{name}: parity OK points={} segs={} fp={} pre_ms={pre_ms:.1}",
                prep.wcs_points().len(),
                swept.checked_segments,
                prep.source_fingerprint()
            ));
            perf.push(format!(
                "{name}: n={} preflight_ms={pre_ms:.1} export_ms={export_ms:.3} parse_ms={parse_ms:.3} \
                 collision_ms={col_ms:.1}",
                prep.wcs_points().len()
            ));
        }

        write_line("logs/gui_parity.txt", &rows.join("\n"));
        write_line(
            "EXPORT_GUI_PARITY.md",
            &format!(
                "# Export GUI Parity\n\nPreflight `PreparedExport` ≡ Toolbar `format_prepared_export`.\n\n```\n{}\n```\n",
                rows.join("\n")
            ),
        );
        write_line("perf/export_perf.txt", &perf.join("\n"));
        write_line(
            "EXPORT_PERFORMANCE.md",
            &format!(
                "# Export Performance (Phase 13.24)\n\nFive-run adaptive wall times remain in phase1323; \
                 this table is single-run prep+export+parse+collision per WCS.\n\n```\n{}\n```\n\n\
                 Phase 13.23 identity preflight ≈ 2074 ms. Validation roundtrip adds ~export+parse once at prepare.\n",
                perf.join("\n")
            ),
        );
    }

    #[test]
    fn phase1324_wrapper_matches_prepared() {
        let world = sample();
        let frame =
            WcsFrame::try_from_origin_matrix(dvec3(2.0, 0.0, 0.0), DMat3::from_rotation_z(0.1))
                .unwrap();
        let prep = PreparedExport::prepare(&world, &frame).unwrap();
        let via_legacy = format_toolpath_gcode_with_frame(&world, &frame).unwrap();
        assert_eq!(via_legacy, prep.format_gcode());

        let mut tp2 = world.clone();
        prepare_authoritative_export_path(&mut tp2, &frame).unwrap();
        for (a, b) in tp2.points.iter().zip(prep.world_toolpath().points.iter()) {
            assert!((a.position - b.position).length() < 1e-12);
        }
    }

    #[test]
    fn phase1324_feed_contract_still_rejects_zero() {
        let mut t = tp(
            "z",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Feed)
                    .with_rates(Some(0.0), None),
            ],
        );
        assert_eq!(
            apply_feed_contract_in_place(&mut t),
            Err(FeedContractError::Zero)
        );
        assert_eq!(EXPORT_XYZ_DECIMALS, 4);
    }
}

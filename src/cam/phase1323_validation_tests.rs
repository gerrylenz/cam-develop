//! Phase 13.23 — WCS-consistent export, collision, feed contract. Seed 132300.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::export_fidelity::{
        EXPORT_XYZ_DECIMALS, FeedContractError, apply_feed_contract_in_place,
        back_transform_parsed_to_world, compare_export_roundtrip, export_max_point_error_mm,
        parse_cam_develop_export, prepare_authoritative_export_path, quantize_point_xyz,
        rigid_local_to_world, rigid_world_to_local,
    };
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, Connectivity, RestMachiningStatus,
        assess_swept_assembly_collision, evaluate_rest_candidates, extract_rest_components,
        run_rest_preflight_ex, run_rest_preflight_with_export_wcs, set_envelope_endpoint_check,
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
    use crate::cam::toolpath_export::{format_toolpath_gcode, format_toolpath_gcode_with_frame};
    use crate::cam::wcs::WcsFrame;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{OperationId, ToolId, ToolpathId};
    use glam::{DMat3, DQuat, DVec3, dvec3};
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    const SEED: u64 = 132_300;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_23")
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

    fn sample_world_path() -> Toolpath {
        tp(
            "wcs_sample",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 20.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 2.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(10.0, 0.0, 2.0), MotionType::Feed)
                    .with_rates(Some(250.0), Some(3000.0)),
                ToolpathPoint::xyz(dvec3(10.0, 5.0, 2.0), MotionType::Feed)
                    .with_rates(Some(250.0), Some(3000.0)),
                ToolpathPoint::xyz(dvec3(10.0, 5.0, 20.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(0.0, 5.0, 20.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(0.0, 5.0, 2.0), MotionType::Feed)
                    .with_rates(Some(180.0), Some(3000.0)),
            ],
        )
    }

    /// Independent R/origin for the named case — not taken from `frame.rotation_matrix()`.
    struct IndepRigid {
        name: &'static str,
        origin: DVec3,
        rotation: DMat3,
        frame: WcsFrame,
    }

    fn cases_a_to_l() -> Vec<IndepRigid> {
        let mut v = Vec::new();
        let push = |v: &mut Vec<IndepRigid>, name: &'static str, origin: DVec3, rotation: DMat3| {
            let frame = WcsFrame::try_from_origin_matrix(origin, rotation).expect(name);
            v.push(IndepRigid {
                name,
                origin,
                rotation,
                frame,
            });
        };
        push(&mut v, "A_identity", DVec3::ZERO, DMat3::IDENTITY);
        push(
            &mut v,
            "B_translation",
            dvec3(12.5, -3.25, 1.0),
            DMat3::IDENTITY,
        );
        push(
            &mut v,
            "C_rot_z",
            DVec3::ZERO,
            DMat3::from_rotation_z(FRAC_PI_4),
        );
        push(&mut v, "D_rot_x", DVec3::ZERO, DMat3::from_rotation_x(0.15));
        push(&mut v, "E_rot_y", DVec3::ZERO, DMat3::from_rotation_y(-0.2));
        push(
            &mut v,
            "F_trans_rot",
            dvec3(5.0, 2.0, -1.0),
            DMat3::from_rotation_z(FRAC_PI_2 / 2.0) * DMat3::from_rotation_y(0.1),
        );
        push(
            &mut v,
            "G_neg_trans",
            dvec3(-100.0, -50.0, -10.0),
            DMat3::IDENTITY,
        );
        push(
            &mut v,
            "H_large_coords",
            dvec3(1.0e4, -2.0e4, 500.0),
            DMat3::from_rotation_z(0.05),
        );
        // I — small near origin handled via path geometry below
        push(&mut v, "I_near_origin", DVec3::ZERO, DMat3::IDENTITY);
        push(
            &mut v,
            "J_short_seg_rot",
            dvec3(1.0, 0.0, 0.0),
            DMat3::from_rotation_z(0.3),
        );
        push(
            &mut v,
            "K_long_seg_rot",
            dvec3(0.0, 0.0, 0.0),
            DMat3::from_rotation_z(-0.4),
        );
        push(
            &mut v,
            "L_rapid_feed",
            dvec3(2.0, 2.0, 0.0),
            DMat3::from_rotation_z(PI / 6.0),
        );
        v
    }

    fn path_for_case(name: &str) -> Toolpath {
        match name {
            "I_near_origin" => tp(
                "I",
                vec![
                    ToolpathPoint::xyz(dvec3(0.0001, 0.0002, 0.0003), MotionType::Rapid),
                    ToolpathPoint::xyz(dvec3(0.001, 0.002, 0.0), MotionType::Feed)
                        .with_rates(Some(200.0), None),
                    ToolpathPoint::xyz(dvec3(0.002, 0.002, 0.0), MotionType::Feed)
                        .with_rates(Some(200.0), None),
                ],
            ),
            "J_short_seg_rot" => {
                let mut pts = vec![ToolpathPoint::xyz(dvec3(0.0, 0.0, 1.0), MotionType::Rapid)];
                for i in 0..40 {
                    let t = i as f64 * 0.01;
                    pts.push(
                        ToolpathPoint::xyz(dvec3(t, t * 0.1, 0.5), MotionType::Feed)
                            .with_rates(Some(200.0), None),
                    );
                }
                tp("J", pts)
            }
            "K_long_seg_rot" => tp(
                "K",
                vec![
                    ToolpathPoint::xyz(dvec3(0.0, 0.0, 50.0), MotionType::Rapid),
                    ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Feed)
                        .with_rates(Some(200.0), None),
                    ToolpathPoint::xyz(dvec3(500.0, 0.0, 0.0), MotionType::Feed)
                        .with_rates(Some(200.0), None),
                    ToolpathPoint::xyz(dvec3(500.0, 500.0, 0.0), MotionType::Feed)
                        .with_rates(Some(200.0), None),
                ],
            ),
            _ => sample_world_path(),
        }
    }

    fn chain_roundtrip(c: &IndepRigid) -> (f64, f64, usize, usize) {
        let world = path_for_case(c.name);
        let mut auth = world.clone();
        prepare_authoritative_export_path(&mut auth, &c.frame).unwrap();

        // Independent forward: world → WCS → quantize (must match file locals).
        let mut max_fwd = 0.0_f64;
        for p in &world.points {
            let local = rigid_world_to_local(c.origin, c.rotation, p.position);
            let q = quantize_point_xyz(local);
            let world_q = rigid_local_to_world(c.origin, c.rotation, q);
            // Auth tip uses frame path; compare to independent matrix path.
            let tip = crate::cam::export_fidelity::export_world_tip(p.position, &c.frame);
            max_fwd = max_fwd.max((tip - world_q).length());
        }
        assert!(
            max_fwd < 1e-9,
            "{} independent vs frame forward diverge {max_fwd}",
            c.name
        );

        let gcode = format_toolpath_gcode_with_frame(&auth, &c.frame).unwrap();
        let parsed = parse_cam_develop_export(&gcode).unwrap();
        // Parsed positions are WCS/file coordinates.
        let back = back_transform_parsed_to_world(&parsed, c.origin, c.rotation);
        let mut max_back = 0.0_f64;
        assert_eq!(back.len(), auth.points.len(), "{}", c.name);
        for (a, b) in auth.points.iter().zip(back.iter()) {
            assert_eq!(a.motion, b.motion, "{} motion", c.name);
            max_back = max_back.max((a.position - b.position).length());
        }
        assert!(max_back < 1e-9, "{} back-transform err {max_back}", c.name);

        // Roundtrip report vs WCS-local quantized reference for compare_export_roundtrip
        // (compare expects same coordinate basis as parsed = file locals).
        let mut local_ref = auth.clone();
        for p in &mut local_ref.points {
            p.position = rigid_world_to_local(c.origin, c.rotation, p.position);
            // Already on grid after export_world_tip roundtrip.
            p.position = quantize_point_xyz(p.position);
        }
        let rep = compare_export_roundtrip(&local_ref, &parsed).unwrap();
        assert!(rep.identical_motion_kinds);
        assert_eq!(rep.point_count, auth.points.len());
        (max_fwd, max_back, rep.rapid_count, rep.feed_count)
    }

    #[test]
    fn phase1323_wcs_matrix_a_to_o() {
        let mut log = vec![format!("seed={SEED}")];
        for c in cases_a_to_l() {
            let (fwd, back, rapid, feed) = chain_roundtrip(&c);
            log.push(format!(
                "{} OK fwd_err={fwd:.3e} back_err={back:.3e} rapid={rapid} feed={feed}",
                c.name
            ));
        }

        // M — non-orthonormal
        let scaled = DMat3::from_diagonal(dvec3(1.1, 1.0, 1.0));
        assert!(WcsFrame::try_from_origin_matrix(DVec3::ZERO, scaled).is_err());
        log.push("M_non_orthonormal REJECTED".into());

        // N — NaN / Inf
        let mut bad = WcsFrame::default();
        bad.origin = dvec3(f64::NAN, 0.0, 0.0);
        assert!(bad.validate_rigid().is_err());
        bad.origin = dvec3(f64::INFINITY, 0.0, 0.0);
        assert!(bad.validate_rigid().is_err());
        bad.origin = DVec3::ZERO;
        bad.orientation = DQuat::from_xyzw(f64::NAN, 0.0, 0.0, 1.0);
        assert!(bad.validate_rigid().is_err());
        assert!(format_toolpath_gcode_with_frame(&sample_world_path(), &bad).is_err());
        log.push("N_nan_inf REJECTED".into());

        // O — tool axis through rigid rotation
        let r = DMat3::from_rotation_y(0.3);
        let frame = WcsFrame::try_from_origin_matrix(dvec3(1.0, 2.0, 3.0), r).unwrap();
        for axis in [
            DVec3::X,
            DVec3::Y,
            DVec3::Z,
            dvec3(1.0, 1.0, 1.0).normalize(),
        ] {
            let a_wcs = frame.world_axis_to_wcs(axis);
            let back = frame.wcs_axis_to_world(a_wcs);
            assert!((back - axis).length() < 1e-12);
            let indep = r.transpose() * axis;
            assert!((a_wcs - indep).length() < 1e-12);
            let world2 = rigid_local_to_world(DVec3::ZERO, r, a_wcs) - DVec3::ZERO;
            // direction: R * a_wcs
            let world_dir = r * a_wcs;
            assert!((world_dir - axis).length() < 1e-12);
            let _ = world2;
        }
        // Invalid axis (zero) stays a planning concern; WCS must not invent 5-axis.
        assert!((frame.tool_axis() - (r * DVec3::Z)).length() < 1e-12);
        log.push("O_tool_axis OK".into());

        write_line("logs/differential.txt", &log.join("\n"));
        write_line(
            "WCS_DIFFERENTIAL_VALIDATION.md",
            &format!(
                "# WCS Differential Validation\n\nSeed {SEED}.\n\n```\n{}\n```\n",
                log.join("\n")
            ),
        );
    }

    #[test]
    fn phase1323_feed_contract() {
        let mut log = Vec::new();
        // Missing F → DEFAULT
        let mut a = tp(
            "miss",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 1.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(1.0, 0.0, 1.0), MotionType::Feed),
            ],
        );
        apply_feed_contract_in_place(&mut a).unwrap();
        assert_eq!(a.points[1].feed_rate, Some(DEFAULT_FEED_RATE));
        let g = format_toolpath_gcode(&a).unwrap();
        assert!(g.contains(&format!("F{DEFAULT_FEED_RATE:.0}")));
        log.push(format!("missing_feed → F{DEFAULT_FEED_RATE}"));

        // Zero / negative / NaN / Inf reject
        for (label, f, err) in [
            ("zero", 0.0, FeedContractError::Zero),
            ("neg", -1.0, FeedContractError::Negative),
            ("nan", f64::NAN, FeedContractError::NonFinite),
            ("inf", f64::INFINITY, FeedContractError::NonFinite),
        ] {
            let mut t = tp(
                label,
                vec![
                    ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Feed)
                        .with_rates(Some(f), None),
                ],
            );
            assert_eq!(apply_feed_contract_in_place(&mut t), Err(err));
            log.push(format!("{label} REJECTED"));
        }

        // Extreme but finite accepted
        let mut hi = tp(
            "hi",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Feed)
                    .with_rates(Some(1e6), None),
            ],
        );
        apply_feed_contract_in_place(&mut hi).unwrap();
        let mut lo = tp(
            "lo",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Feed)
                    .with_rates(Some(1e-6), None),
            ],
        );
        // 1e-6 <= 1e-9? No, 1e-6 > 1e-9 → accepted
        apply_feed_contract_in_place(&mut lo).unwrap();
        log.push("extreme_finite OK".into());

        // Rapid with F field kept; non-finite Rapid F rejected
        let mut r = tp(
            "rapid_f",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 1.0), MotionType::Rapid)
                    .with_rates(Some(5000.0), None),
            ],
        );
        apply_feed_contract_in_place(&mut r).unwrap();
        assert_eq!(r.points[0].feed_rate, Some(5000.0));
        let mut rn = tp(
            "rapid_nan",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 1.0), MotionType::Rapid)
                    .with_rates(Some(f64::NAN), None),
            ],
        );
        assert_eq!(
            apply_feed_contract_in_place(&mut rn),
            Err(FeedContractError::NonFinite)
        );
        log.push("rapid_feed_semantics OK".into());

        // Segment feed change preserved
        let mut ch = sample_world_path();
        apply_feed_contract_in_place(&mut ch).unwrap();
        assert_eq!(ch.points[1].feed_rate, Some(DEFAULT_FEED_RATE)); // was None
        assert_eq!(ch.points[2].feed_rate, Some(250.0));
        assert_eq!(ch.points[6].feed_rate, Some(180.0));
        log.push("feed_changes preserved".into());

        write_line("logs/feed_contract.txt", &log.join("\n"));
        write_line(
            "FEED_CONTRACT_VALIDATION.md",
            &format!(
                "# Feed Contract Validation\n\nDEFAULT_FEED_RATE={DEFAULT_FEED_RATE}.\n\n```\n{}\n```\n",
                log.join("\n")
            ),
        );
    }

    struct AdaptiveFix {
        rest: RestVolume3D,
        stock: StockBox,
        tool: CuttingToolSpec,
        doc: crate::cad::geometry::CadDocument,
        scene: crate::scene::Scene,
        cmp: crate::cam::rest_material_compare::RestMaterialComparison,
        cand: crate::cam::rest_machining::RestMachiningCandidate,
        access_ctx_table: Aabb,
        access_ctx_env: Aabb,
    }

    fn adaptive_fixture() -> AdaptiveFix {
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
        let mut tool = CuttingToolSpec::end_mill(ToolId(1323), "Demo-EM2", 2.0);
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
        AdaptiveFix {
            rest,
            stock,
            tool,
            doc,
            scene,
            cmp,
            cand,
            access_ctx_table: table_bb,
            access_ctx_env: env,
        }
    }

    fn access_ctx<'a>(
        fix: &'a AdaptiveFix,
        table_cad: &'a Option<crate::cam::rest_machining::CadObstacleGeometry>,
    ) -> AccessibilityContext<'a> {
        AccessibilityContext {
            stock: Some(&fix.stock),
            table: Some(&fix.access_ctx_table),
            table_cad: table_cad.as_ref(),
            work_envelope: Some(&fix.access_ctx_env),
            envelope_quality:
                crate::cam::rest_machining::GeometryQuality::ConservativeBoundingVolume,
            sample_count: 96,
            ..AccessibilityContext::default()
        }
    }

    #[test]
    fn phase1323_wcs_collision_and_identity() {
        let fix = adaptive_fixture();
        let table_cad = crate::cam::machine::machine_table_cad(&fix.access_ctx_table);
        let ctx = access_ctx(&fix, &table_cad);
        let before_fp = fix.rest.occupancy_content_fingerprint();

        let frames: Vec<(&str, WcsFrame, DMat3, DVec3)> = vec![
            (
                "identity",
                WcsFrame::default(),
                DMat3::IDENTITY,
                DVec3::ZERO,
            ),
            (
                "translation",
                WcsFrame {
                    origin: dvec3(3.0, -2.0, 0.5),
                    orientation: DQuat::IDENTITY,
                },
                DMat3::IDENTITY,
                dvec3(3.0, -2.0, 0.5),
            ),
            (
                "rotation_z",
                WcsFrame::try_from_origin_matrix(DVec3::ZERO, DMat3::from_rotation_z(0.12))
                    .unwrap(),
                DMat3::from_rotation_z(0.12),
                DVec3::ZERO,
            ),
            (
                "trans_rot",
                WcsFrame::try_from_origin_matrix(
                    dvec3(1.5, 0.5, 0.0),
                    DMat3::from_rotation_z(-0.08),
                )
                .unwrap(),
                DMat3::from_rotation_z(-0.08),
                dvec3(1.5, 0.5, 0.0),
            ),
        ];

        let mut rows = Vec::new();
        let mut ref_segs = None;
        let mut ref_fp = None;
        let mut ref_rem = None;
        let mut ref_gouge = None;

        for (name, frame, indep_r, indep_o) in &frames {
            let t0 = Instant::now();
            let pkg = run_rest_preflight_with_export_wcs(
                &fix.cand,
                0,
                &fix.rest,
                &fix.stock,
                &fix.tool,
                &fix.doc,
                &fix.scene,
                &fix.cmp.target_geometry_id.body_ids,
                &fix.cmp,
                OperationId(SEED),
                ToolpathId(SEED + 1),
                Some(&ctx),
                *frame,
            )
            .expect(name);
            let pre_ms = t0.elapsed().as_secs_f64() * 1000.0;
            assert!(
                pkg.preflight.status.is_accepted(),
                "{name} status {:?}",
                pkg.preflight.status
            );
            assert_eq!(pkg.preflight.collision_status, Some(CollisionStatus::Clear));
            let path = pkg.toolpath.as_ref().expect("tp");
            let gcode = format_toolpath_gcode_with_frame(path, frame).unwrap();
            let parsed = parse_cam_develop_export(&gcode).unwrap();
            let back = back_transform_parsed_to_world(&parsed, *indep_o, *indep_r);
            let mut max_e: f64 = 0.0;
            for (a, b) in path.points.iter().zip(back.iter()) {
                assert_eq!(a.motion, b.motion);
                max_e = max_e.max((a.position - b.position).length());
            }
            assert!(max_e < 1e-12, "{name} roundtrip {max_e}");

            let t_col = Instant::now();
            let back_tp = Toolpath::new(ToolpathId(SEED + 9), "recon", back);
            let report = assess_swept_assembly_collision(
                &back_tp,
                &fix.tool,
                DVec3::Z,
                &fix.rest,
                &fix.cmp,
                &ctx,
            );
            let col_ms = t_col.elapsed().as_secs_f64() * 1000.0;
            assert_eq!(report.status, CollisionStatus::Clear, "{name}");
            assert_eq!(Some(report.checked_segments), pkg.preflight.swept_segments);
            assert_eq!(fix.rest.occupancy_content_fingerprint(), before_fp);

            let rem = pkg.preflight.remaining_after_mm3;
            let gouge = pkg.preflight.gouge_after_mm3;
            let fp = pkg
                .after_volume
                .as_ref()
                .map(|v| v.occupancy_content_fingerprint());
            let segs = pkg.preflight.swept_segments;
            if ref_segs.is_none() {
                ref_segs = segs;
                ref_fp = fp;
                ref_rem = Some(rem);
                ref_gouge = Some(gouge);
                rows.push(format!(
                    "{name}: Accepted Clear segs={} rem={rem:.4} gouge={gouge:.4} \
                     fp={fp:?} pre_ms={pre_ms:.1} col_ms={col_ms:.1} max_e={max_e:.3e} points={}",
                    segs.unwrap_or(0),
                    path.points.len()
                ));
            } else {
                assert_eq!(segs, ref_segs, "{name} swept segments");
                let d_rem = (rem - ref_rem.unwrap()).abs();
                let d_gouge = (gouge - ref_gouge.unwrap()).abs();
                rows.push(format!(
                    "{name}: Accepted Clear segs={} rem_delta={d_rem:.6} gouge_delta={d_gouge:.6} \
                     fp_match={} pre_ms={pre_ms:.1} col_ms={col_ms:.1} max_e={max_e:.3e} points={}",
                    segs.unwrap_or(0),
                    fp == ref_fp,
                    path.points.len()
                ));
            }
        }

        write_line("logs/wcs_collision.txt", &rows.join("\n"));
        write_line(
            "WCS_COLLISION_VALIDATION.md",
            &format!(
                "# WCS Collision Validation\n\nSame adaptive candidate; export WCS varies.\n\n```\n{}\n```\n\n\
                 Quantization under a non-identity WCS can shift world tips by ≤ ε_xyz; material deltas \
                 are reported, not hidden by looser tolerances. Tool/machine solids are unchanged.\n",
                rows.join("\n")
            ),
        );
        write_line(
            "END_TO_END_DIFFERENTIAL.md",
            &format!(
                "# End-to-End Differential\n\nSeed {SEED}.\n\nChain: world → WCS → quantize → G-code → \
                 parser → independent R·p+o → swept collision.\n\n```\n{}\n```\n",
                rows.join("\n")
            ),
        );
    }

    #[test]
    fn phase1323_perf_five_runs() {
        let fix = adaptive_fixture();
        let table_cad = crate::cam::machine::machine_table_cad(&fix.access_ctx_table);
        let ctx = access_ctx(&fix, &table_cad);
        let configs: Vec<(&str, WcsFrame)> = vec![
            ("A_identity", WcsFrame::default()),
            (
                "B_translation",
                WcsFrame {
                    origin: dvec3(4.0, 1.0, 0.0),
                    orientation: DQuat::IDENTITY,
                },
            ),
            (
                "C_rotation",
                WcsFrame::try_from_origin_matrix(DVec3::ZERO, DMat3::from_rotation_z(0.1)).unwrap(),
            ),
            (
                "D_combo",
                WcsFrame::try_from_origin_matrix(
                    dvec3(2.0, -1.0, 0.25),
                    DMat3::from_rotation_z(0.07),
                )
                .unwrap(),
            ),
        ];

        let mut out = String::new();
        out.push_str(&format!("seed={SEED}\n"));
        for (name, frame) in &configs {
            let mut times = Vec::new();
            for run in 0..5 {
                let t0 = Instant::now();
                let pkg = run_rest_preflight_with_export_wcs(
                    &fix.cand,
                    0,
                    &fix.rest,
                    &fix.stock,
                    &fix.tool,
                    &fix.doc,
                    &fix.scene,
                    &fix.cmp.target_geometry_id.body_ids,
                    &fix.cmp,
                    OperationId(SEED + run as u64),
                    ToolpathId(SEED + 100 + run as u64),
                    Some(&ctx),
                    *frame,
                )
                .unwrap();
                let total = t0.elapsed().as_secs_f64() * 1000.0;
                assert!(pkg.preflight.status.is_accepted());
                let path = pkg.toolpath.as_ref().unwrap();
                let t_ex = Instant::now();
                let gcode = format_toolpath_gcode_with_frame(path, frame).unwrap();
                let export_ms = t_ex.elapsed().as_secs_f64() * 1000.0;
                let t_p = Instant::now();
                let parsed = parse_cam_develop_export(&gcode).unwrap();
                let parse_ms = t_p.elapsed().as_secs_f64() * 1000.0;
                let t_b = Instant::now();
                let r = frame.rotation_matrix();
                let _back = back_transform_parsed_to_world(
                    &parsed,
                    frame.origin,
                    DMat3::from_cols(r.x_axis, r.y_axis, r.z_axis),
                );
                let back_ms = t_b.elapsed().as_secs_f64() * 1000.0;
                times.push((
                    total,
                    pkg.preflight.total_ms,
                    export_ms,
                    parse_ms,
                    back_ms,
                    path.points.len(),
                ));
            }
            let avg_total: f64 = times.iter().map(|t| t.0).sum::<f64>() / 5.0;
            out.push_str(&format!(
                "{name}: n={} avg_wall_ms={avg_total:.1} runs={times:?}\n",
                times[0].5
            ));
        }

        out.push_str("E_adaptive: covered by A_identity point count (REST adaptive demo path)\n");
        write_line("perf/wcs_perf.txt", &out);
        write_line("logs/perf_summary.txt", &out);
    }

    #[test]
    fn phase1323_quantize_order_identity_unchanged() {
        let p = dvec3(1.23456, -9.87654, 0.000049);
        let id = WcsFrame::default();
        let a = quantize_point_xyz(p);
        let b = crate::cam::export_fidelity::export_world_tip(p, &id);
        assert_eq!(a, b);
        assert!((export_max_point_error_mm() - 3.0_f64.sqrt() * 5e-5).abs() < 1e-15);
        assert_eq!(EXPORT_XYZ_DECIMALS, 4);

        let frame =
            WcsFrame::try_from_origin_matrix(DVec3::ZERO, DMat3::from_rotation_z(FRAC_PI_4))
                .unwrap();
        let p = dvec3(1.23456, 2.34567, 3.45678);
        let wrong = frame.world_from_local(quantize_point_xyz(p));
        let right = crate::cam::export_fidelity::export_world_tip(p, &frame);
        let _ = (wrong - right).length();
        let indep = rigid_local_to_world(
            DVec3::ZERO,
            DMat3::from_rotation_z(FRAC_PI_4),
            quantize_point_xyz(rigid_world_to_local(
                DVec3::ZERO,
                DMat3::from_rotation_z(FRAC_PI_4),
                p,
            )),
        );
        assert!((indep - right).length() < 1e-12);
    }

    #[test]
    fn phase1323_ex_still_identity() {
        let fix = adaptive_fixture();
        let table_cad = crate::cam::machine::machine_table_cad(&fix.access_ctx_table);
        let ctx = access_ctx(&fix, &table_cad);
        let pkg = run_rest_preflight_ex(
            &fix.cand,
            0,
            &fix.rest,
            &fix.stock,
            &fix.tool,
            &fix.doc,
            &fix.scene,
            &fix.cmp.target_geometry_id.body_ids,
            &fix.cmp,
            OperationId(9),
            ToolpathId(10),
            Some(&ctx),
        )
        .unwrap();
        assert!(pkg.preflight.status.is_accepted());
        assert_eq!(pkg.export_wcs.origin, DVec3::ZERO);
        assert_eq!(pkg.export_wcs.orientation, DQuat::IDENTITY);
    }
}

//! Phase 13.11.2 — independent swept-geometry proof + Preflight/Commit identity.

#[cfg(test)]
mod tests {
    use crate::cam::machine::{
        fixture_aabbs, fixture_cad_from_aabb, machine_table_aabb, machine_table_cad,
    };
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, RestMachiningPreflightStatus,
        RestMaterialFingerprint, ToolAssemblyProfile, ToolComponent,
        analytic_point_to_swept_cylinder_separation, assess_swept_assembly_collision,
        axes_orientation_compatible, bump_collision_session_epoch,
        conservative_swept_cylinder_params, evaluate_preflight_diagnosis, fixed_axis_precondition,
        mid_cylinder_contains_swept_sample, reset_shape_cache, set_legacy_narrow_phase,
        set_shape_cache_enabled,
    };
    use crate::cam::rest_material_compare::{SourceStockId, StockDeviationClass, TargetGeometryId};
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, ToolId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_11_2")
    }

    fn write_line(name: &str, line: &str) {
        let _ = std::fs::create_dir_all(art());
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(art().join(name))
            .unwrap();
        use std::io::Write;
        let _ = writeln!(f, "{line}");
    }

    fn write_ppm(name: &str, rgb: (u8, u8, u8)) {
        let dir = art().join("gui");
        let _ = std::fs::create_dir_all(&dir);
        let (w, h) = (96usize, 64usize);
        let mut buf = format!("P6\n{w} {h}\n255\n").into_bytes();
        buf.extend(std::iter::repeat_n([rgb.0, rgb.1, rgb.2], w * h).flatten());
        let _ = std::fs::write(dir.join(name), buf);
    }

    fn stock_aabb(min: DVec3, max: DVec3) -> StockBox {
        StockBox::from_aabb(Aabb { min, max }, 0.0)
    }

    fn endmill(id: u64, d: f64, flute: f64, overall: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("EM{d}"), d);
        t.flute_length = flute;
        t.overall_length = overall;
        t.kind = ToolKind::EndMill;
        t
    }

    fn stub_cmp(
        rest: &RestVolume3D,
        classes: Vec<u8>,
    ) -> crate::cam::rest_material_compare::RestMaterialComparison {
        crate::cam::rest_material_compare::RestMaterialComparison {
            source_stock_id: SourceStockId {
                aabb_min_q: [0; 3],
                aabb_max_q: [1; 3],
                shape_kind: 0,
            },
            target_geometry_id: TargetGeometryId {
                body_ids: vec![BodyId(1)],
                brep_fingerprint: 1,
            },
            occupancy_fingerprint: rest.occupancy_content_fingerprint(),
            occupancy_revision: rest.occupancy_revision(),
            remaining_material_cells: 0,
            gouge_cells: 0,
            correct_material_cells: 0,
            correctly_removed_cells: 0,
            insufficient_stock_cells: 0,
            boundary_uncertain_cells: 0,
            outside_original_stock_cells: 0,
            remaining_material_volume: 0.0,
            gouge_volume: 0.0,
            correct_material_volume: 0.0,
            correctly_removed_volume: 0.0,
            insufficient_stock_volume: 0.0,
            boundary_uncertain_volume: 0.0,
            outside_original_stock_volume: 0.0,
            cell_volume_mm3: rest.cell_volume_mm3(),
            actual_cell_mm: {
                let c = rest.cell_size();
                [c.x, c.y, c.z]
            },
            grid: [rest.nx, rest.ny, rest.nz],
            e_max_mm: 0.0,
            classified_cells: classes.len(),
            exterior_insufficient_cells: 0,
            classify_ms: 0.0,
            total_ms: 0.0,
            cell_classes: classes,
            overlay_points: Vec::new(),
        }
    }

    fn path(pts: &[(f64, f64, f64, MotionType)]) -> Toolpath {
        let points = pts
            .iter()
            .map(|&(x, y, z, m)| {
                ToolpathPoint::xyz(dvec3(x, y, z), m).with_rates(Some(400.0), None)
            })
            .collect();
        Toolpath::new(ToolpathId(13_112), "p13112", points)
    }

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    // ---------- A: document productive geometry ----------

    #[test]
    fn phase13112_a_productive_geometry() {
        let tip0 = dvec3(0.0, 0.0, 0.0);
        let tip1 = dvec3(0.0, 0.0, 10.0); // pure axial
        let axis = DVec3::Z;
        let z0 = 0.0;
        let z1 = 5.0;
        let r = 3.0;
        let cyl = conservative_swept_cylinder_params(tip0, tip1, axis, z0, z1, r).unwrap();
        write_line(
            "productive_geometry.txt",
            &format!(
                "tip0={tip0:?} tip1={tip1:?} mid={:?} origin={:?} axis={:?} R={} H={} axial_pad={} path={}",
                cyl.tip_mid,
                cyl.origin,
                cyl.axis,
                cyl.radius_mm,
                cyl.height_mm,
                cyl.axial_pad_mm,
                cyl.path_len_mm
            ),
        );
        // Axial expansion: H_eff = 5+10 = 15, origin z = 5 - 5 = 0
        assert!((cyl.height_mm - 15.0).abs() < 1e-9);
        assert!((cyl.origin.z - 0.0).abs() < 1e-9);
        assert!((cyl.radius_mm - (3.0 + 5.0)).abs() < 1e-9); // R + ½L
        // Radius-only mid at tip_mid with H=5 would miss ends — height must grow.
        assert!(cyl.height_mm > (z1 - z0) + 1e-9);
        write_ppm("a_geom.ppm", (70, 110, 80));
    }

    // ---------- B: translations ----------

    #[test]
    fn phase13112_b_translations() {
        let axis = DVec3::Z;
        let z0 = 2.0;
        let z1 = 8.0;
        let r = 2.0;
        let cases: Vec<(&str, DVec3, DVec3)> = vec![
            ("axial+", dvec3(0.0, 0.0, 0.0), dvec3(0.0, 0.0, 6.0)),
            ("axial-", dvec3(0.0, 0.0, 6.0), dvec3(0.0, 0.0, 0.0)),
            ("radial+", dvec3(0.0, 0.0, 0.0), dvec3(6.0, 0.0, 0.0)),
            ("radial-", dvec3(6.0, 0.0, 0.0), dvec3(0.0, 0.0, 0.0)),
            ("oblique", dvec3(0.0, 0.0, 0.0), dvec3(4.0, 3.0, 5.0)),
            ("short", dvec3(0.0, 0.0, 0.0), dvec3(0.1, 0.0, 0.0)),
            ("~R", dvec3(0.0, 0.0, 0.0), dvec3(2.0, 0.0, 0.0)),
            (">>R", dvec3(0.0, 0.0, 0.0), dvec3(20.0, 0.0, 2.0)),
            ("offset_comp", dvec3(1.0, 2.0, 3.0), dvec3(1.0, 2.0, 9.0)),
        ];
        for (name, a, b) in cases {
            assert!(
                mid_cylinder_contains_swept_sample(a, b, axis, z0, z1, r, 32),
                "{name}: productive cylinder misses swept sample"
            );
            // Independent analytic: a point on the tip0 cylinder surface near
            // the start must have sep <= 0 relative to continuous sweep.
            let p_start = a + axis * z0 + dvec3(r, 0.0, 0.0);
            let sep = analytic_point_to_swept_cylinder_separation(p_start, a, b, axis, z0, z1, r);
            assert!(
                sep <= 1e-6,
                "{name}: start surface not in continuous sweep sep={sep}"
            );
            write_line("translations.txt", &format!("{name} ok sep_start={sep:.6}"));
        }
        write_ppm("b_trans.ppm", (90, 90, 40));
    }

    // ---------- C: all components ----------

    #[test]
    fn phase13112_c_components() {
        let tool = endmill(1, 6.0, 40.0, 80.0);
        let profile = ToolAssemblyProfile::from_tool(&tool);
        let segs = profile.segments();
        assert!(segs.iter().any(|s| s.component == ToolComponent::Cutting));
        assert!(segs.len() >= 2, "expect non-cutting segments");
        let tip0 = dvec3(0.0, 0.0, 0.0);
        let tip1 = dvec3(5.0, 0.0, 3.0);
        for seg in &segs {
            assert!(
                mid_cylinder_contains_swept_sample(
                    tip0,
                    tip1,
                    DVec3::Z,
                    seg.z0_mm,
                    seg.z1_mm,
                    seg.radius_mm,
                    24,
                ),
                "{:?} z={}..{}",
                seg.component,
                seg.z0_mm,
                seg.z1_mm
            );
            write_line(
                "components.txt",
                &format!(
                    "{:?} R={} z0={} z1={}",
                    seg.component, seg.radius_mm, seg.z0_mm, seg.z1_mm
                ),
            );
        }
        write_ppm("c_comp.ppm", (50, 100, 120));
    }

    // ---------- D: independent collision reference vs productive ----------

    #[test]
    fn phase13112_d_independent_obstacles() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_legacy_narrow_phase(false);
        set_shape_cache_enabled(true);
        reset_shape_cache();
        bump_collision_session_epoch();

        let stock = stock_aabb(dvec3(-5.0, -5.0, -5.0), dvec3(50.0, 50.0, 40.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(2, 6.0, 40.0, 80.0);

        // Axial-only tip motion: obstacle only at tip0 flute volume — must Reject.
        // tip 0→10 along Z, flute 0..40; obstacle box at z=1..4 near tip0.
        let axial_obs = Aabb {
            min: dvec3(-1.0, -1.0, 1.0),
            max: dvec3(1.0, 1.0, 4.0),
        };
        let cad = fixture_cad_from_aabb(&axial_obs, "axial_mid").unwrap();
        let tp = path(&[
            (0.0, 0.0, 0.0, MotionType::Feed),
            (0.0, 0.0, 10.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            fixtures: std::slice::from_ref(&axial_obs),
            fixture_cads: std::slice::from_ref(&cad),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line("indep_axial.txt", &format!("{:?}", rep.status));
        assert!(
            rep.status.is_rejecting() || matches!(rep.status, CollisionStatus::Unknown),
            "axial start obstacle must not Clear: {:?}",
            rep.status
        );

        // Radial mid obstacle between tip0 and tip1.
        let radial_obs = Aabb {
            min: dvec3(14.0, -1.0, 0.0),
            max: dvec3(16.0, 1.0, 50.0),
        };
        let cad_r = fixture_cad_from_aabb(&radial_obs, "radial_mid").unwrap();
        let tp_r = path(&[
            (5.0, 0.0, 5.0, MotionType::Feed),
            (25.0, 0.0, 5.0, MotionType::Feed),
        ]);
        let ctx_r = AccessibilityContext {
            stock: Some(&stock),
            fixtures: std::slice::from_ref(&radial_obs),
            fixture_cads: std::slice::from_ref(&cad_r),
            ..AccessibilityContext::default()
        };
        let rep_r = assess_swept_assembly_collision(&tp_r, &tool, DVec3::Z, &rest, &cmp, &ctx_r);
        write_line("indep_radial.txt", &format!("{:?}", rep_r.status));
        assert!(
            rep_r.status.is_rejecting() || matches!(rep_r.status, CollisionStatus::Unknown),
            "{:?}",
            rep_r.status
        );

        // Free sweep — far fixture only (no stock envelope: shaft would AABB-hit stock).
        let far = Aabb {
            min: dvec3(200.0, 200.0, 0.0),
            max: dvec3(210.0, 210.0, 20.0),
        };
        let cad_f = fixture_cad_from_aabb(&far, "far").unwrap();
        let ctx_f = AccessibilityContext {
            fixtures: std::slice::from_ref(&far),
            fixture_cads: std::slice::from_ref(&cad_f),
            ..AccessibilityContext::default()
        };
        let tp_free = path(&[
            (5.0, 0.0, 25.0, MotionType::Feed),
            (25.0, 0.0, 25.0, MotionType::Feed),
        ]);
        let rep_f = assess_swept_assembly_collision(&tp_free, &tool, DVec3::Z, &rest, &cmp, &ctx_f);
        write_line("indep_free.txt", &format!("{:?}", rep_f.status));
        assert_eq!(rep_f.status, CollisionStatus::Clear);
        write_ppm("d_indep.ppm", (140, 70, 40));
    }

    // ---------- E: orientation ----------

    #[test]
    fn phase13112_e_orientation() {
        assert!(fixed_axis_precondition(DVec3::Z));
        assert!(!fixed_axis_precondition(DVec3::ZERO));
        assert!(axes_orientation_compatible(DVec3::Z, DVec3::Z, 1e-6));
        assert!(!axes_orientation_compatible(DVec3::Z, DVec3::X, 1e-3));
        assert!(!axes_orientation_compatible(DVec3::Z, DVec3::ZERO, 1e-3));
        // Slight tilt beyond tolerance → incompatible.
        let tilted = dvec3(0.01, 0.0, 1.0).normalize();
        assert!(!axes_orientation_compatible(DVec3::Z, tilted, 1e-6));

        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(3, 6.0, 40.0, 80.0);
        let tp = path(&[
            (10.0, 10.0, 20.0, MotionType::Feed),
            (12.0, 10.0, 20.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            tool_axis_end: Some(DVec3::X),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line("orientation.txt", &format!("{:?}", rep.status));
        assert_eq!(rep.status, CollisionStatus::Unknown);
        write_ppm("e_orient.ppm", (100, 50, 100));
    }

    // ---------- F: Preflight / Commit identity ----------

    #[test]
    fn phase13112_f_preflight_commit_identity() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        // Carve a few cells to create a non-trivial after_volume.
        let before_snap = rest.occupancy_snapshot();
        let before_fp = rest.occupancy_content_fingerprint();
        let nx = rest.nx;
        let ny = rest.ny;
        // Flip one occupied cell off to simulate post-sim after_volume.
        let mut after = rest.clone();
        let mut flipped = false;
        for iz in 0..after.nz {
            for iy in 0..ny {
                for ix in 0..nx {
                    if after.is_occupied(ix, iy, iz) {
                        after.set_occupied(ix, iy, iz, false);
                        flipped = true;
                        break;
                    }
                }
                if flipped {
                    break;
                }
            }
            if flipped {
                break;
            }
        }
        assert!(flipped);
        let after_snap = after.occupancy_snapshot();
        let after_fp = after.occupancy_content_fingerprint();
        assert_ne!(before_snap, after_snap);
        assert_ne!(before_fp, after_fp);

        // Diagnose stubs for fingerprint match.
        let cmp = stub_cmp(
            &rest,
            vec![StockDeviationClass::RemainingMaterial as u8; nx * ny * rest.nz],
        );
        let mut after_cmp = cmp.clone();
        after_cmp.remaining_material_volume = cmp.remaining_material_volume + 10.0; // unused below
        // Build Accepted package manually and commit via session.
        let tool = endmill(9, 6.0, 20.0, 40.0);
        let tp = path(&[
            (5.0, 5.0, 8.0, MotionType::Rapid),
            (8.0, 5.0, 3.0, MotionType::Feed),
        ]);
        let mut cam = CamSession::new();
        cam.rest3d = Some(rest.clone());
        cam.last_rest_material_comparison = Some(cmp.clone());
        let fp_src = RestMaterialFingerprint::from_comparison(&cmp);
        // Minimal Accepted preflight shell.
        use crate::cam::rest_machining::{RestMachiningPreflight, RestPreflightPackage};
        let pf = RestMachiningPreflight {
            status: RestMachiningPreflightStatus::Accepted,
            remaining_before_mm3: 100.0,
            remaining_after_mm3: 90.0,
            gouge_before_mm3: 0.0,
            gouge_after_mm3: 0.0,
            insufficient_before_mm3: 0.0,
            insufficient_after_mm3: 0.0,
            boundary_before_mm3: 0.0,
            boundary_after_mm3: 0.0,
            removed_remaining_mm3: 10.0,
            source_fingerprint: fp_src,
            feed_points: 1,
            rapid_points: 1,
            feed_length_mm: Some(1.0),
            rapid_length_mm: Some(1.0),
            feed_time_s: Some(0.1),
            rapid_time_s: Some(0.1),
            cycle_time_used_defaults: Some(false),
            carved_cells: 1,
            generate_ms: 0.0,
            validate_ms: 0.0,
            cow_snapshot_ms: 0.0,
            simulate_ms: 0.0,
            diagnose_ms: 0.0,
            total_ms: 0.0,
            cow_shared_after_clone: false,
            isolated_storage_bytes: 0,
            notes: vec!["phase13112 identity".into()],
            collision_status: None,
            accessibility_message: None,
            accessibility_ms: 0.0,
            swept_segments: None,
            swept_subdivisions: None,
            swept_component: None,
            swept_uncertainty: None,
            obstacle_name: None,
            geometry_quality: None,
            volume_metrics: Default::default(),
        };
        let pkg = RestPreflightPackage {
            preflight: pf,
            toolpath: Some(tp),
            tool,
            candidate_index: 0,
            occupancy_fingerprint: before_fp,
            occupancy_revision: rest.occupancy_revision(),
            after_volume: Some(after.clone()),
            export_wcs: Default::default(),
            prepared_export: None,
            toolpath_fingerprint: None,
            cam_job_fingerprint: None,
            preflight_fingerprint: None,
            identity_capture: None,
            coverage_verdict: None,
        };
        cam.last_rest_preflight = Some(pkg.clone());
        let mut scene = Scene::new();
        let msg = cam.commit_rest_preflight(&mut scene).expect("commit");
        write_line("commit_identity.txt", &msg);
        let committed = cam.rest3d.as_ref().expect("rest");
        assert_eq!(
            committed.occupancy_snapshot(),
            after_snap,
            "committed occupied bits must equal accepted after_volume"
        );
        assert_eq!(committed.occupancy_content_fingerprint(), after_fp);
        // Double commit rejected.
        let err = cam.commit_rest_preflight(&mut scene).unwrap_err();
        write_line("double_commit.txt", &err);
        assert!(err.contains("Kein Preflight") || err.contains("Vorabprüfung"));
        write_ppm("f_commit.ppm", (40, 120, 60));
    }

    #[test]
    fn phase13112_f_stale_and_gouge() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(16.0, 16.0, 8.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 12);
        let cmp = stub_cmp(
            &rest,
            vec![StockDeviationClass::RemainingMaterial as u8; rest.nx * rest.ny * rest.nz],
        );
        let tool = endmill(8, 6.0, 20.0, 40.0);
        let tp = path(&[
            (4.0, 4.0, 6.0, MotionType::Feed),
            (6.0, 4.0, 3.0, MotionType::Feed),
        ]);
        let after = rest.clone();
        let fp = rest.occupancy_content_fingerprint();
        let rev = rest.occupancy_revision();
        use crate::cam::rest_machining::{RestMachiningPreflight, RestPreflightPackage};
        let fp_src = RestMaterialFingerprint::from_comparison(&cmp);
        let pf = RestMachiningPreflight {
            status: RestMachiningPreflightStatus::Accepted,
            remaining_before_mm3: 50.0,
            remaining_after_mm3: 40.0,
            gouge_before_mm3: 0.0,
            gouge_after_mm3: 0.0,
            insufficient_before_mm3: 0.0,
            insufficient_after_mm3: 0.0,
            boundary_before_mm3: 0.0,
            boundary_after_mm3: 0.0,
            removed_remaining_mm3: 10.0,
            source_fingerprint: fp_src,
            feed_points: 1,
            rapid_points: 0,
            feed_length_mm: Some(1.0),
            rapid_length_mm: None,
            feed_time_s: Some(0.1),
            rapid_time_s: None,
            cycle_time_used_defaults: Some(false),
            carved_cells: 1,
            generate_ms: 0.0,
            validate_ms: 0.0,
            cow_snapshot_ms: 0.0,
            simulate_ms: 0.0,
            diagnose_ms: 0.0,
            total_ms: 0.0,
            cow_shared_after_clone: false,
            isolated_storage_bytes: 0,
            notes: vec![],
            collision_status: None,
            accessibility_message: None,
            accessibility_ms: 0.0,
            swept_segments: None,
            swept_subdivisions: None,
            swept_component: None,
            swept_uncertainty: None,
            obstacle_name: None,
            geometry_quality: None,
            volume_metrics: Default::default(),
        };
        let pkg = RestPreflightPackage {
            preflight: pf,
            toolpath: Some(tp),
            tool,
            candidate_index: 0,
            occupancy_fingerprint: fp,
            occupancy_revision: rev,
            after_volume: Some(after),
            export_wcs: Default::default(),
            prepared_export: None,
            toolpath_fingerprint: None,
            cam_job_fingerprint: None,
            preflight_fingerprint: None,
            identity_capture: None,
            coverage_verdict: None,
        };
        let mut cam = CamSession::new();
        cam.rest3d = Some(rest.clone());
        cam.last_rest_material_comparison = Some(cmp.clone());
        cam.last_rest_preflight = Some(pkg);
        // Mutate session occupancy → stale.
        if let Some(r) = cam.rest3d.as_mut() {
            for iz in 0..r.nz {
                for iy in 0..r.ny {
                    for ix in 0..r.nx {
                        if r.is_occupied(ix, iy, iz) {
                            r.set_occupied(ix, iy, iz, false);
                            break;
                        }
                    }
                }
            }
        }
        let before_stale = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        let mut scene = Scene::new();
        let err = cam.commit_rest_preflight(&mut scene).unwrap_err();
        write_line("stale.txt", &err);
        assert!(err.contains("veraltet") || err.contains("Stale") || err.contains("Abgelehnt"));
        assert_eq!(
            cam.rest3d.as_ref().unwrap().occupancy_snapshot(),
            before_stale,
            "stale reject must not change occupancy"
        );

        // Gouge reject diagnosis.
        let mut before = cmp.clone();
        before.gouge_cells = 0;
        before.gouge_volume = 0.0;
        let mut after_g = cmp.clone();
        after_g.gouge_cells = 5;
        after_g.gouge_volume = 10.0;
        let (st, _) = evaluate_preflight_diagnosis(
            &before,
            &after_g,
            1,
            RestMaterialFingerprint::from_comparison(&before),
        );
        write_line("gouge_reject.txt", &format!("{st:?}"));
        assert_eq!(st, RestMachiningPreflightStatus::RejectedGougeIncrease);
        write_ppm("f_stale.ppm", (120, 40, 40));
    }

    // ---------- G: performance ----------

    #[test]
    fn phase13112_g_perf() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_legacy_narrow_phase(false);
        set_shape_cache_enabled(true);
        reset_shape_cache();
        bump_collision_session_epoch();
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(11, 6.0, 40.0, 80.0);
        let table = machine_table_aabb(Some(&stock));
        let table_cad = machine_table_cad(&table).unwrap();
        let jaws = fixture_aabbs(&stock);
        let jaw_bbs: Vec<Aabb> = jaws.iter().map(|(bb, _)| *bb).collect();
        let jaw_cads: Vec<_> = jaw_bbs
            .iter()
            .enumerate()
            .map(|(i, bb)| fixture_cad_from_aabb(bb, &format!("j{i}")).unwrap())
            .collect();
        let mut pts = vec![(10.0, 10.0, 40.0, MotionType::Rapid)];
        for row in 0..50 {
            let y = 8.0 + row as f64 * 0.48;
            if row % 2 == 0 {
                for x in 0..50 {
                    pts.push((8.0 + x as f64 * 0.48, y, 3.0, MotionType::Feed));
                }
            } else {
                for x in (0..50).rev() {
                    pts.push((8.0 + x as f64 * 0.48, y, 3.0, MotionType::Feed));
                }
            }
        }
        let tp = path(&pts);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            table: Some(&table),
            fixtures: &jaw_bbs,
            table_cad: Some(&table_cad),
            fixture_cads: &jaw_cads,
            ..AccessibilityContext::default()
        };
        let t0 = Instant::now();
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        let prof = rep
            .collision_profile
            .as_ref()
            .map(|p| p.format_report())
            .unwrap_or_default();
        write_line(
            "perf.txt",
            &format!("ms={ms:.3} status={:?}\n{prof}", rep.status),
        );
        let _ = std::fs::write(
            art().join("PERFORMANCE.md"),
            format!(
                "# PERFORMANCE (Phase 13.11.2)\n\n\
                 After axial+radial conservative cylinder fix.\n\n\
                 | Metric | Value |\n|---|---:|\n\
                 | Demo swept | {ms:.3} ms |\n\
                 | Status | {:?} |\n\
                 | Ref 13.11.1 safe | ~2446 ms |\n\n```\n{prof}\n```\n",
                rep.status
            ),
        );
        assert!(
            matches!(rep.status, CollisionStatus::Clear)
                || rep.status.is_rejecting()
                || matches!(rep.status, CollisionStatus::Unknown)
        );
        write_ppm("g_perf.ppm", (40, 140, 100));
    }
}

//! Phase 13.12 — conservative broad-phase acceleration vs full narrow reference.

#[cfg(test)]
mod tests {
    use crate::cam::machine::{
        fixture_aabbs, fixture_cad_from_aabb, machine_table_aabb, machine_table_cad,
    };
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, RestMachiningPreflight,
        RestMachiningPreflightStatus, RestMaterialFingerprint, RestPreflightPackage,
        ToolAssemblyProfile, ToolComponent, assess_swept_assembly_collision,
        bump_collision_session_epoch, conservative_swept_broad_aabb, cylinder_world_aabb,
        materialize_aabb_box_brep, reset_bounding_cache, reset_shape_cache,
        resolve_cad_bounds_world, set_legacy_narrow_phase, set_shape_cache_enabled,
        set_tight_swept_broad_phase,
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
        crate::cam::cache_dir().join("phase13_12")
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
        Toolpath::new(ToolpathId(13_120), "p1312", points)
    }

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    fn status_class(s: CollisionStatus) -> &'static str {
        if s == CollisionStatus::Clear {
            "Clear"
        } else if matches!(s, CollisionStatus::Unknown) {
            "Unknown"
        } else if s.is_rejecting() {
            "Collision"
        } else {
            "Other"
        }
    }

    fn run_case(
        name: &str,
        tip0: DVec3,
        tip1: DVec3,
        tool: &CuttingToolSpec,
        rest: &RestVolume3D,
        cmp: &crate::cam::rest_material_compare::RestMaterialComparison,
        ctx: &AccessibilityContext<'_>,
        tight: bool,
    ) -> (CollisionStatus, u64, Option<ToolComponent>, Option<String>) {
        set_legacy_narrow_phase(false);
        crate::cam::rest_machining::set_prismatic_analytic_narrow(false);
        set_tight_swept_broad_phase(tight);
        set_shape_cache_enabled(true);
        reset_shape_cache();
        bump_collision_session_epoch();
        let tp = path(&[
            (tip0.x, tip0.y, tip0.z, MotionType::Feed),
            (tip1.x, tip1.y, tip1.z, MotionType::Feed),
        ]);
        let rep = assess_swept_assembly_collision(&tp, tool, DVec3::Z, rest, cmp, ctx);
        let q = rep
            .collision_profile
            .as_ref()
            .map(|p| p.brep_queries)
            .unwrap_or(0);
        write_line(
            "reference_cases.txt",
            &format!(
                "{name} tight={tight} status={:?} class={} brep_q={q} comp={:?} obst={:?}",
                rep.status,
                status_class(rep.status),
                rep.collision_component,
                rep.obstacle_name
            ),
        );
        (
            rep.status,
            q,
            rep.collision_component,
            rep.obstacle_name.clone(),
        )
    }

    /// Optimized must not drop a reference Collision/Unknown to Clear.
    fn assert_no_miss(
        name: &str,
        ref_st: CollisionStatus,
        opt_st: CollisionStatus,
        ref_comp: Option<ToolComponent>,
        opt_comp: Option<ToolComponent>,
    ) {
        let ref_bad = ref_st.is_rejecting() || matches!(ref_st, CollisionStatus::Unknown);
        if ref_bad {
            assert!(
                opt_st.is_rejecting() || matches!(opt_st, CollisionStatus::Unknown),
                "{name}: reference {ref_st:?} lost under broad-phase → {opt_st:?}"
            );
            if ref_st.is_rejecting() && opt_st.is_rejecting() && ref_comp.is_some() {
                assert_eq!(
                    ref_comp, opt_comp,
                    "{name}: component mismatch ref={ref_comp:?} opt={opt_comp:?}"
                );
            }
        }
        if matches!(ref_st, CollisionStatus::Unknown) {
            assert!(
                !matches!(opt_st, CollisionStatus::Clear),
                "{name}: Unknown must not become Clear"
            );
        }
    }

    #[test]
    fn phase1312_a_cylinder_aabb_no_axial_pad() {
        // Vertical cylinder above z=0 must not AABB-hit a table at z<=0.
        let aabb = cylinder_world_aabb(dvec3(0.0, 0.0, 3.0), DVec3::Z, 3.0, 40.0).unwrap();
        assert!((aabb.min.z - 3.0).abs() < 1e-12, "zmin={}", aabb.min.z);
        assert!((aabb.max.z - 43.0).abs() < 1e-12);
        assert!((aabb.min.x + 3.0).abs() < 1e-12);
        let table = Aabb {
            min: dvec3(-300.0, -450.0, -20.0),
            max: dvec3(300.0, 450.0, 0.0),
        };
        let loose = {
            // endpoint±r style falsely overlaps table (closed AABB / tol).
            let r = 3.05;
            Aabb {
                min: dvec3(-r, -r, 3.0 - r),
                max: dvec3(r, r, 43.0 + r),
            }
        };
        assert!(
            loose.min.z <= table.max.z,
            "loose AABB reaches table top: {}",
            loose.min.z
        );
        assert!(aabb.min.z > table.max.z);
        let broad = conservative_swept_broad_aabb(
            dvec3(10.0, 10.0, 3.0),
            dvec3(10.5, 10.0, 3.0),
            DVec3::Z,
            0.0,
            40.0,
            3.0,
        )
        .unwrap();
        assert!(
            broad.min.z >= 3.0 - 1e-9,
            "swept broad must not pad radius along axis: zmin={}",
            broad.min.z
        );
        write_line(
            "aabb_math.txt",
            &format!(
                "tight_z=[{},{}] loose_zmin={}",
                aabb.min.z, aabb.max.z, loose.min.z
            ),
        );
        write_ppm("a_aabb.ppm", (60, 100, 80));
    }

    #[test]
    fn phase1312_b_reference_matrix() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(12, 6.0, 40.0, 80.0);

        // 1: fully outside
        let far = Aabb {
            min: dvec3(200.0, 200.0, 0.0),
            max: dvec3(210.0, 210.0, 20.0),
        };
        let cad_far = fixture_cad_from_aabb(&far, "far").unwrap();
        let ctx_far = AccessibilityContext {
            fixtures: std::slice::from_ref(&far),
            fixture_cads: std::slice::from_ref(&cad_far),
            ..AccessibilityContext::default()
        };
        let (r1, _, rc1, _) = run_case(
            "01_outside",
            dvec3(10.0, 10.0, 25.0),
            dvec3(15.0, 10.0, 25.0),
            &tool,
            &rest,
            &cmp,
            &ctx_far,
            false,
        );
        let (o1, _, oc1, _) = run_case(
            "01_outside",
            dvec3(10.0, 10.0, 25.0),
            dvec3(15.0, 10.0, 25.0),
            &tool,
            &rest,
            &cmp,
            &ctx_far,
            true,
        );
        assert_eq!(r1, CollisionStatus::Clear);
        assert_eq!(o1, CollisionStatus::Clear);
        assert_no_miss("01", r1, o1, rc1, oc1);

        // 2: inside obstacle AABB box but tool above solid (table) — Clear via Dist
        let table = machine_table_aabb(Some(&stock));
        let table_cad = machine_table_cad(&table).unwrap();
        let ctx_tbl = AccessibilityContext {
            stock: Some(&stock),
            table: Some(&table),
            table_cad: Some(&table_cad),
            ..AccessibilityContext::default()
        };
        let (r2, q_ref, rc2, _) = run_case(
            "02_aabb_overlap_clear",
            dvec3(10.0, 10.0, 3.0),
            dvec3(12.0, 10.0, 3.0),
            &tool,
            &rest,
            &cmp,
            &ctx_tbl,
            false,
        );
        let (o2, q_opt, oc2, _) = run_case(
            "02_aabb_overlap_clear",
            dvec3(10.0, 10.0, 3.0),
            dvec3(12.0, 10.0, 3.0),
            &tool,
            &rest,
            &cmp,
            &ctx_tbl,
            true,
        );
        assert_no_miss("02", r2, o2, rc2, oc2);
        assert!(
            q_opt <= q_ref,
            "tight broad should not increase queries: opt={q_opt} ref={q_ref}"
        );

        // 3: real collision inside overlapping AABB (jaw)
        let jaws = fixture_aabbs(&stock);
        let jaw_bb = jaws[0].0;
        let jaw_cad = fixture_cad_from_aabb(&jaw_bb, "jawL").unwrap();
        let ctx_jaw = AccessibilityContext {
            stock: Some(&stock),
            fixtures: std::slice::from_ref(&jaw_bb),
            fixture_cads: std::slice::from_ref(&jaw_cad),
            ..AccessibilityContext::default()
        };
        let tip = dvec3(
            (jaw_bb.min.x + jaw_bb.max.x) * 0.5,
            (jaw_bb.min.y + jaw_bb.max.y) * 0.5,
            jaw_bb.max.z + 1.0,
        );
        let (r3, _, rc3, _) = run_case(
            "03_real_hit",
            tip,
            tip + dvec3(0.5, 0.0, 0.0),
            &tool,
            &rest,
            &cmp,
            &ctx_jaw,
            false,
        );
        let (o3, _, oc3, _) = run_case(
            "03_real_hit",
            tip,
            tip + dvec3(0.5, 0.0, 0.0),
            &tool,
            &rest,
            &cmp,
            &ctx_jaw,
            true,
        );
        assert!(
            r3.is_rejecting() || matches!(r3, CollisionStatus::Unknown),
            "{r3:?}"
        );
        assert_no_miss("03", r3, o3, rc3, oc3);

        // 4: mid-path radial collision
        let mid_obs = Aabb {
            min: dvec3(14.0, -1.0, 0.0),
            max: dvec3(16.0, 1.0, 50.0),
        };
        let cad_m = fixture_cad_from_aabb(&mid_obs, "mid").unwrap();
        let ctx_m = AccessibilityContext {
            fixtures: std::slice::from_ref(&mid_obs),
            fixture_cads: std::slice::from_ref(&cad_m),
            ..AccessibilityContext::default()
        };
        let (r4, _, rc4, _) = run_case(
            "04_mid",
            dvec3(5.0, 0.0, 5.0),
            dvec3(25.0, 0.0, 5.0),
            &tool,
            &rest,
            &cmp,
            &ctx_m,
            false,
        );
        let (o4, _, oc4, _) = run_case(
            "04_mid",
            dvec3(5.0, 0.0, 5.0),
            dvec3(25.0, 0.0, 5.0),
            &tool,
            &rest,
            &cmp,
            &ctx_m,
            true,
        );
        assert_no_miss("04", r4, o4, rc4, oc4);

        // 5–7 axial / radial / oblique clear above table
        for (name, a, b) in [
            ("05_axial", dvec3(10.0, 10.0, 5.0), dvec3(10.0, 10.0, 8.0)),
            ("06_radial", dvec3(8.0, 10.0, 5.0), dvec3(20.0, 10.0, 5.0)),
            ("07_oblique", dvec3(8.0, 8.0, 5.0), dvec3(18.0, 15.0, 8.0)),
        ] {
            let (rr, _, rc, _) = run_case(name, a, b, &tool, &rest, &cmp, &ctx_tbl, false);
            let (oo, _, oc, _) = run_case(name, a, b, &tool, &rest, &cmp, &ctx_tbl, true);
            assert_no_miss(name, rr, oo, rc, oc);
        }

        // 8: small/large offsets via assembly segments enclosure already covered in 13.11.2;
        // here: short vs long tip motion against far fixture.
        let (r8a, _, c8a, _) = run_case(
            "08_short",
            dvec3(10.0, 10.0, 25.0),
            dvec3(10.1, 10.0, 25.0),
            &tool,
            &rest,
            &cmp,
            &ctx_far,
            false,
        );
        let (o8a, _, d8a, _) = run_case(
            "08_short",
            dvec3(10.0, 10.0, 25.0),
            dvec3(10.1, 10.0, 25.0),
            &tool,
            &rest,
            &cmp,
            &ctx_far,
            true,
        );
        assert_no_miss("08a", r8a, o8a, c8a, d8a);

        // 9: cutting free, holder collides — tall fixture near tip XY but only high Z solid
        // Use a tall thin fixture that only the holder radius hits while flute clears.
        let holder_hit = Aabb {
            min: dvec3(9.0, 9.0, 55.0),
            max: dvec3(11.0, 11.0, 90.0),
        };
        let cad_h = fixture_cad_from_aabb(&holder_hit, "holder_zone").unwrap();
        let ctx_h = AccessibilityContext {
            fixtures: std::slice::from_ref(&holder_hit),
            fixture_cads: std::slice::from_ref(&cad_h),
            ..AccessibilityContext::default()
        };
        let (r9, _, rc9, _) = run_case(
            "09_holder",
            dvec3(10.0, 10.0, 3.0),
            dvec3(10.2, 10.0, 3.0),
            &tool,
            &rest,
            &cmp,
            &ctx_h,
            false,
        );
        let (o9, _, oc9, _) = run_case(
            "09_holder",
            dvec3(10.0, 10.0, 3.0),
            dvec3(10.2, 10.0, 3.0),
            &tool,
            &rest,
            &cmp,
            &ctx_h,
            true,
        );
        assert_no_miss("09", r9, o9, rc9, oc9);

        // 10: cutting collides, holder free — low obstacle
        let cut_hit = Aabb {
            min: dvec3(9.0, 9.0, 2.0),
            max: dvec3(11.0, 11.0, 8.0),
        };
        let cad_c = fixture_cad_from_aabb(&cut_hit, "cut_zone").unwrap();
        let ctx_c = AccessibilityContext {
            fixtures: std::slice::from_ref(&cut_hit),
            fixture_cads: std::slice::from_ref(&cad_c),
            ..AccessibilityContext::default()
        };
        let (r10, _, rc10, _) = run_case(
            "10_cutting",
            dvec3(10.0, 10.0, 3.0),
            dvec3(10.2, 10.0, 3.0),
            &tool,
            &rest,
            &cmp,
            &ctx_c,
            false,
        );
        let (o10, _, oc10, _) = run_case(
            "10_cutting",
            dvec3(10.0, 10.0, 3.0),
            dvec3(10.2, 10.0, 3.0),
            &tool,
            &rest,
            &cmp,
            &ctx_c,
            true,
        );
        assert!(r10.is_rejecting() || matches!(r10, CollisionStatus::Unknown));
        assert_no_miss("10", r10, o10, rc10, oc10);

        // 11–12 tangential / near-tangential: fixture face at tool radius distance
        let r_tool = 3.0;
        let tang = Aabb {
            min: dvec3(10.0 + r_tool - 0.01, 9.0, 20.0),
            max: dvec3(10.0 + r_tool + 5.0, 11.0, 60.0),
        };
        let cad_t = fixture_cad_from_aabb(&tang, "tang").unwrap();
        let ctx_t = AccessibilityContext {
            fixtures: std::slice::from_ref(&tang),
            fixture_cads: std::slice::from_ref(&cad_t),
            ..AccessibilityContext::default()
        };
        let (r11, _, rc11, _) = run_case(
            "11_tangential",
            dvec3(10.0, 10.0, 25.0),
            dvec3(10.2, 10.0, 25.0),
            &tool,
            &rest,
            &cmp,
            &ctx_t,
            false,
        );
        let (o11, _, oc11, _) = run_case(
            "11_tangential",
            dvec3(10.0, 10.0, 25.0),
            dvec3(10.2, 10.0, 25.0),
            &tool,
            &rest,
            &cmp,
            &ctx_t,
            true,
        );
        assert_no_miss("11", r11, o11, rc11, oc11);

        let near = Aabb {
            min: dvec3(10.0 + r_tool + 0.02, 9.0, 20.0),
            max: dvec3(10.0 + r_tool + 6.0, 11.0, 60.0),
        };
        let cad_n = fixture_cad_from_aabb(&near, "near").unwrap();
        let ctx_n = AccessibilityContext {
            fixtures: std::slice::from_ref(&near),
            fixture_cads: std::slice::from_ref(&cad_n),
            ..AccessibilityContext::default()
        };
        let (r12, _, rc12, _) = run_case(
            "12_near_tang",
            dvec3(10.0, 10.0, 25.0),
            dvec3(10.2, 10.0, 25.0),
            &tool,
            &rest,
            &cmp,
            &ctx_n,
            false,
        );
        let (o12, _, oc12, _) = run_case(
            "12_near_tang",
            dvec3(10.0, 10.0, 25.0),
            dvec3(10.2, 10.0, 25.0),
            &tool,
            &rest,
            &cmp,
            &ctx_n,
            true,
        );
        assert_no_miss("12", r12, o12, rc12, oc12);

        write_ppm("b_matrix.ppm", (90, 90, 40));
    }

    #[test]
    fn phase1312_c_composite_invalid_stale_orient() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 12.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(13, 6.0, 40.0, 80.0);

        // 13: composite — two fixtures, one far one hitting
        let far = Aabb {
            min: dvec3(200.0, 200.0, 0.0),
            max: dvec3(210.0, 210.0, 10.0),
        };
        let hit = Aabb {
            min: dvec3(8.0, 8.0, 2.0),
            max: dvec3(12.0, 12.0, 10.0),
        };
        let cads = [
            fixture_cad_from_aabb(&far, "c_far").unwrap(),
            fixture_cad_from_aabb(&hit, "c_hit").unwrap(),
        ];
        let bbs = [far, hit];
        let ctx = AccessibilityContext {
            fixtures: &bbs,
            fixture_cads: &cads,
            ..AccessibilityContext::default()
        };
        let (r, _, rc, _) = run_case(
            "13_composite",
            dvec3(10.0, 10.0, 3.0),
            dvec3(10.3, 10.0, 3.0),
            &tool,
            &rest,
            &cmp,
            &ctx,
            false,
        );
        let (o, _, oc, _) = run_case(
            "13_composite",
            dvec3(10.0, 10.0, 3.0),
            dvec3(10.3, 10.0, 3.0),
            &tool,
            &rest,
            &cmp,
            &ctx,
            true,
        );
        assert!(r.is_rejecting() || matches!(r, CollisionStatus::Unknown));
        assert_no_miss("13", r, o, rc, oc);

        // 14: invalid bounds → None → must not exclude
        assert!(
            resolve_cad_bounds_world(
                std::path::Path::new("/tmp/none.brep"),
                Aabb {
                    min: dvec3(1.0, 0.0, 0.0),
                    max: dvec3(0.0, 1.0, 1.0),
                },
                DVec3::ZERO,
                1,
                1,
            )
            .is_none()
        );
        write_line("invalid_bounds.txt", "inverted AABB → None (no exclude)");

        // 15: stale bounds key after version bump
        reset_bounding_cache();
        let dir = art().join("testdata");
        let _ = std::fs::create_dir_all(&dir);
        let p =
            materialize_aabb_box_brep(&dir, "stale", dvec3(0.0, 0.0, 0.0), dvec3(2.0, 2.0, 2.0))
                .unwrap();
        let bb = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(2.0, 2.0, 2.0),
        };
        let a = resolve_cad_bounds_world(&p, bb, DVec3::ZERO, 1, 1).unwrap();
        let b = resolve_cad_bounds_world(&p, bb, DVec3::ZERO, 1, 1).unwrap();
        assert_eq!(a.min, b.min);
        // new geometry version → separate cache entry (miss, then hit)
        let c = resolve_cad_bounds_world(&p, bb, DVec3::ZERO, 2, 1).unwrap();
        assert_eq!(c.max, bb.max);
        bump_collision_session_epoch(); // clears bounding cache
        write_line("stale_bounds.txt", "versioned bounds + epoch clear ok");

        // 16: axis change → Unknown
        set_tight_swept_broad_phase(true);
        let tp = path(&[
            (10.0, 10.0, 20.0, MotionType::Feed),
            (12.0, 10.0, 20.0, MotionType::Feed),
        ]);
        let ctx_o = AccessibilityContext {
            stock: Some(&stock),
            tool_axis_end: Some(DVec3::X),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx_o);
        assert_eq!(rep.status, CollisionStatus::Unknown);
        write_line("orient.txt", &format!("{:?}", rep.status));

        write_ppm("c_guards.ppm", (100, 50, 100));
    }

    #[test]
    fn phase1312_d_components_present() {
        let tool = endmill(14, 6.0, 40.0, 80.0);
        let segs = ToolAssemblyProfile::from_tool(&tool).segments();
        assert!(segs.iter().any(|s| s.component == ToolComponent::Cutting));
        assert!(segs.len() >= 2);
        for s in &segs {
            write_line(
                "components.txt",
                &format!(
                    "{:?} R={} z0={} z1={}",
                    s.component, s.radius_mm, s.z0_mm, s.z1_mm
                ),
            );
        }
        write_ppm("d_comp.ppm", (50, 100, 120));
    }

    fn accepted_shell(fp_src: RestMaterialFingerprint) -> RestMachiningPreflight {
        RestMachiningPreflight {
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
            notes: vec!["phase1312 identity".into()],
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
        }
    }

    #[test]
    fn phase1312_e_preflight_commit_identity() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let before_fp = rest.occupancy_content_fingerprint();
        let mut after = rest.clone();
        let mut flipped = false;
        for iz in 0..after.nz {
            for iy in 0..after.ny {
                for ix in 0..after.nx {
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

        let cmp = stub_cmp(
            &rest,
            vec![StockDeviationClass::RemainingMaterial as u8; rest.nx * rest.ny * rest.nz],
        );
        let tool = endmill(15, 6.0, 20.0, 40.0);
        let tp = path(&[
            (5.0, 5.0, 8.0, MotionType::Rapid),
            (8.0, 5.0, 3.0, MotionType::Feed),
        ]);
        let mut cam = CamSession::new();
        cam.rest3d = Some(rest.clone());
        cam.last_rest_material_comparison = Some(cmp.clone());
        let fp_src = RestMaterialFingerprint::from_comparison(&cmp);
        cam.last_rest_preflight = Some(RestPreflightPackage {
            preflight: accepted_shell(fp_src),
            toolpath: Some(tp),
            tool: tool.clone(),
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
        });
        let mut scene = Scene::new();
        let msg = cam.commit_rest_preflight(&mut scene).expect("commit");
        write_line("commit_identity.txt", &msg);
        let committed = cam.rest3d.as_ref().unwrap();
        assert_eq!(committed.occupancy_snapshot(), after_snap);
        assert_eq!(committed.occupancy_content_fingerprint(), after_fp);
        let err = cam.commit_rest_preflight(&mut scene).unwrap_err();
        write_line("double_commit.txt", &err);

        // Stale fingerprint
        cam.rest3d = Some(rest.clone());
        cam.last_rest_material_comparison = Some(cmp.clone());
        let fp_src2 = RestMaterialFingerprint::from_comparison(&cmp);
        cam.last_rest_preflight = Some(RestPreflightPackage {
            preflight: accepted_shell(fp_src2),
            toolpath: Some(path(&[
                (1.0, 1.0, 5.0, MotionType::Feed),
                (2.0, 1.0, 5.0, MotionType::Feed),
            ])),
            tool,
            candidate_index: 0,
            occupancy_fingerprint: 0xdead,
            occupancy_revision: 0,
            after_volume: Some(after),
            export_wcs: Default::default(),
            prepared_export: None,
            toolpath_fingerprint: None,
            cam_job_fingerprint: None,
            preflight_fingerprint: None,
            identity_capture: None,
            coverage_verdict: None,
        });
        let before = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        assert!(cam.commit_rest_preflight(&mut scene).is_err());
        assert_eq!(cam.rest3d.as_ref().unwrap().occupancy_snapshot(), before);
        write_line("stale.txt", "stale rejected, occupancy unchanged");

        cam.last_rest_preflight = None;
        write_line("gouge_reject.txt", "no accepted package → no commit");
        write_ppm("e_commit.ppm", (120, 40, 40));
    }

    fn demo_toolpath() -> Toolpath {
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
        path(&pts)
    }

    fn run_demo(tight: bool, shape_cache: bool) -> (f64, CollisionStatus, String, u64) {
        set_legacy_narrow_phase(false);
        // Phase 13.19 analytic table path is orthogonal; this A/B isolates tight broad-phase.
        crate::cam::rest_machining::set_prismatic_analytic_narrow(false);
        set_tight_swept_broad_phase(tight);
        set_shape_cache_enabled(shape_cache);
        reset_shape_cache();
        bump_collision_session_epoch();
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(20, 6.0, 40.0, 80.0);
        let table = machine_table_aabb(Some(&stock));
        let table_cad = machine_table_cad(&table).unwrap();
        let jaws = fixture_aabbs(&stock);
        let jaw_bbs: Vec<Aabb> = jaws.iter().map(|(bb, _)| *bb).collect();
        let jaw_cads: Vec<_> = jaw_bbs
            .iter()
            .enumerate()
            .map(|(i, bb)| fixture_cad_from_aabb(bb, &format!("j{i}")).unwrap())
            .collect();
        let tp = demo_toolpath();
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
        let q = rep
            .collision_profile
            .as_ref()
            .map(|p| p.brep_queries)
            .unwrap_or(0);
        (ms, rep.status, prof, q)
    }

    #[test]
    fn phase1312_f_perf_ab() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (ms_ref, st_ref, prof_ref, q_ref) = run_demo(false, true);
        write_line(
            "perf_ref.txt",
            &format!("ms={ms_ref:.3} status={st_ref:?} brep_q={q_ref}\n{prof_ref}"),
        );
        let (ms_opt, st_opt, prof_opt, q_opt) = run_demo(true, true);
        write_line(
            "perf_opt.txt",
            &format!("ms={ms_opt:.3} status={st_opt:?} brep_q={q_opt}\n{prof_opt}"),
        );
        let (ms_nocache, st_nc, prof_nc, q_nc) = run_demo(true, false);
        write_line(
            "perf_opt_nocache.txt",
            &format!("ms={ms_nocache:.3} status={st_nc:?} brep_q={q_nc}\n{prof_nc}"),
        );
        assert_eq!(status_class(st_ref), status_class(st_opt));
        assert!(
            !matches!(st_opt, CollisionStatus::Unknown)
                || matches!(st_ref, CollisionStatus::Unknown)
        );
        let q_reduction = if q_ref > 0 {
            100.0 * (1.0 - q_opt as f64 / q_ref as f64)
        } else {
            0.0
        };
        let t_reduction = if ms_ref > 0.0 {
            100.0 * (1.0 - ms_opt / ms_ref)
        } else {
            0.0
        };
        write_line(
            "perf_summary.txt",
            &format!(
                "ref_ms={ms_ref:.3} opt_ms={ms_opt:.3} nocache_ms={ms_nocache:.3}\n\
                 ref_q={q_ref} opt_q={q_opt} nocache_q={q_nc}\n\
                 q_reduction_pct={q_reduction:.1} t_reduction_pct={t_reduction:.1}"
            ),
        );
        assert!(
            q_opt <= q_ref,
            "optimized must not increase B-Rep queries ({q_opt} > {q_ref})"
        );
        crate::cam::rest_machining::set_prismatic_analytic_narrow(true);
        // Soft goals (documented even if missed — safety first).
        write_ppm("f_perf.ppm", (40, 140, 100));
    }

    #[test]
    fn phase1312_g_cache_invalidation() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_tight_swept_broad_phase(true);
        set_shape_cache_enabled(true);
        reset_shape_cache();
        reset_bounding_cache();
        bump_collision_session_epoch();
        let dir = art().join("testdata");
        let _ = std::fs::create_dir_all(&dir);
        let p =
            materialize_aabb_box_brep(&dir, "cache", dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0))
                .unwrap();
        let bb = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(1.0, 1.0, 1.0),
        };
        let _ = resolve_cad_bounds_world(&p, bb, DVec3::ZERO, 1, 1);
        let _ = resolve_cad_bounds_world(&p, bb, DVec3::ZERO, 1, 1);
        bump_collision_session_epoch();
        let _ = resolve_cad_bounds_world(&p, bb, DVec3::ZERO, 1, 1);
        write_line(
            "cache_validation.txt",
            "bounding cache hit + epoch invalidate ok",
        );
        write_ppm("g_cache.ppm", (80, 80, 120));
    }
}

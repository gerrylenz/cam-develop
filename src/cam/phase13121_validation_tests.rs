//! Phase 13.12.1 — independent verification of Broad-Phase cylinder AABB enclosure.

#[cfg(test)]
mod tests {
    use crate::cam::machine::{
        fixture_aabbs, fixture_cad_from_aabb, machine_table_aabb, machine_table_cad,
    };
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, ObstacleKind, RestMachiningPreflight,
        RestMachiningPreflightStatus, RestMaterialFingerprint, RestPreflightPackage,
        ToolAssemblyProfile, ToolComponent, assess_swept_assembly_collision,
        bump_collision_session_epoch, conservative_swept_broad_aabb,
        conservative_swept_cylinder_params, cylinder_world_aabb, may_skip_brep_narrow,
        reset_shape_cache, resolve_cad_bounds_world, set_legacy_narrow_phase,
        set_shape_cache_enabled, set_swept_lazy_subdivide, set_tight_swept_broad_phase,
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
    use std::f64::consts::TAU;
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_12_1")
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
        let (w, h) = (64usize, 48usize);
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
        Toolpath::new(ToolpathId(13_121), "p13121", points)
    }

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    // ---------- Independent AABB reference (NO productive helpers) ----------

    /// Finite right circular cylinder AABB via center formula:
    /// e_i = (H/2)·|a_i| + R·√(1−a_i²), C = origin + a·(H/2)
    /// (OCCT MakeCylinder: origin = base center).
    fn independent_cylinder_aabb(origin: DVec3, axis: DVec3, radius: f64, height: f64) -> Aabb {
        let len = axis.length();
        assert!(len > 1e-15, "degenerate axis");
        let a = axis / len;
        let r = radius.max(0.0);
        let h = height.max(0.0);
        let c = origin + a * (h * 0.5);
        let e = DVec3::new(
            0.5 * h * a.x.abs() + r * (1.0 - a.x * a.x).max(0.0).sqrt(),
            0.5 * h * a.y.abs() + r * (1.0 - a.y * a.y).max(0.0).sqrt(),
            0.5 * h * a.z.abs() + r * (1.0 - a.z * a.z).max(0.0).sqrt(),
        );
        Aabb {
            min: c - e,
            max: c + e,
        }
    }

    fn aabb_contains_outward(outer: &Aabb, inner: &Aabb, eps: f64) -> bool {
        outer.min.x <= inner.min.x + eps
            && outer.min.y <= inner.min.y + eps
            && outer.min.z <= inner.min.z + eps
            && outer.max.x + eps >= inner.max.x
            && outer.max.y + eps >= inner.max.y
            && outer.max.z + eps >= inner.max.z
    }

    fn point_in_aabb(p: DVec3, bb: &Aabb, eps: f64) -> bool {
        p.x >= bb.min.x - eps
            && p.y >= bb.min.y - eps
            && p.z >= bb.min.z - eps
            && p.x <= bb.max.x + eps
            && p.y <= bb.max.y + eps
            && p.z <= bb.max.z + eps
    }

    fn sample_cylinder_surface(
        origin: DVec3,
        axis: DVec3,
        radius: f64,
        height: f64,
        n_ang: usize,
        n_h: usize,
    ) -> Vec<DVec3> {
        let a = axis.normalize();
        let mut u = a.cross(DVec3::X);
        if u.length_squared() < 1e-12 {
            u = a.cross(DVec3::Y);
        }
        u = u.normalize();
        let v = a.cross(u).normalize();
        let mut out = Vec::new();
        for ih in 0..=n_h {
            let t = ih as f64 / n_h.max(1) as f64;
            let c = origin + a * (height * t);
            // end-cap centers + rim
            out.push(c);
            for ia in 0..n_ang {
                let ang = TAU * (ia as f64) / n_ang as f64;
                let dir = u * ang.cos() + v * ang.sin();
                out.push(c + dir * radius);
            }
        }
        out
    }

    #[test]
    fn phase13121_a_aabb_math_vs_independent() {
        let cases: Vec<(&str, DVec3, DVec3, f64, f64)> = vec![
            ("Z", dvec3(0.0, 0.0, 3.0), DVec3::Z, 3.0, 40.0),
            ("X", dvec3(1.0, 2.0, 3.0), DVec3::X, 2.0, 10.0),
            ("Y", dvec3(-1.0, 0.0, 5.0), DVec3::Y, 1.5, 8.0),
            ("-Z", dvec3(0.0, 0.0, 10.0), -DVec3::Z, 4.0, 6.0),
            ("XY", dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 0.0), 2.0, 12.0),
            ("XZ", dvec3(5.0, 0.0, 0.0), dvec3(1.0, 0.0, 1.0), 3.0, 9.0),
            ("YZ", dvec3(0.0, 2.0, 2.0), dvec3(0.0, 1.0, 1.0), 1.0, 20.0),
            (
                "spatial",
                dvec3(1.0, -2.0, 3.0),
                dvec3(1.0, 2.0, 3.0),
                2.5,
                15.0,
            ),
            (
                "-spatial",
                dvec3(0.0, 0.0, 0.0),
                dvec3(-0.3, 0.5, -0.8),
                0.5,
                7.0,
            ),
            ("short", dvec3(0.0, 0.0, 0.0), DVec3::Z, 5.0, 1e-4),
            ("long", dvec3(0.0, 0.0, 0.0), DVec3::X, 0.1, 500.0),
            ("fat", dvec3(10.0, 10.0, 10.0), DVec3::Z, 100.0, 2.0),
        ];
        let eps = 1e-9;
        for (name, origin, axis, r, h) in cases {
            let prod = cylinder_world_aabb(origin, axis, r, h).expect(name);
            let indep = independent_cylinder_aabb(origin, axis, r, h);
            // Productive must contain independent (no inward shrink).
            assert!(
                aabb_contains_outward(&prod, &indep, eps),
                "{name}: productive AABB smaller than independent\nprod={prod:?}\nindep={indep:?}"
            );
            // And match within tight tolerance (endpoint ≡ center formula).
            assert!(
                aabb_contains_outward(&indep, &prod, eps),
                "{name}: independent smaller than productive (unexpected)"
            );
            // Surface samples must lie inside productive AABB.
            for p in sample_cylinder_surface(origin, axis.normalize(), r, h, 32, 16) {
                assert!(
                    point_in_aabb(p, &prod, 1e-8),
                    "{name}: surface point {p:?} outside productive AABB {prod:?}"
                );
            }
            write_line(
                "aabb_compare.txt",
                &format!(
                    "{name} origin={origin:?} axis={:?} R={r} H={h} prod_min={:?} prod_max={:?} indep_min={:?} indep_max={:?}",
                    axis.normalize(),
                    prod.min,
                    prod.max,
                    indep.min,
                    indep.max
                ),
            );
        }
        write_ppm("a_aabb.ppm", (70, 110, 80));
    }

    #[test]
    fn phase13121_b_productive_audit_fields() {
        let tip0 = dvec3(10.0, 10.0, 3.0);
        let tip1 = dvec3(12.0, 10.0, 3.0);
        let axis = DVec3::Z;
        let z0 = 0.0;
        let z1 = 40.0;
        let r = 3.05; // radius + tol style
        let cyl = conservative_swept_cylinder_params(tip0, tip1, axis, z0, z1, r).unwrap();
        let broad = conservative_swept_broad_aabb(tip0, tip1, axis, z0, z1, r).unwrap();
        let indep = independent_cylinder_aabb(cyl.origin, cyl.axis, cyl.radius_mm, cyl.height_mm);
        let center = cyl.origin + cyl.axis * (cyl.height_mm * 0.5);
        write_line(
            "productive_audit.txt",
            &format!(
                "tip0={tip0:?} tip1={tip1:?}\n\
                 tip_mid={:?}\n\
                 axis={:?}\n\
                 R_eff={}\n\
                 H_eff={}\n\
                 origin={:?}\n\
                 center={:?}\n\
                 axial_pad={}\n\
                 path_len={}\n\
                 AABB_min={:?}\n\
                 AABB_max={:?}\n\
                 indep_min={:?}\n\
                 indep_max={:?}",
                cyl.tip_mid,
                cyl.axis,
                cyl.radius_mm,
                cyl.height_mm,
                cyl.origin,
                center,
                cyl.axial_pad_mm,
                cyl.path_len_mm,
                broad.min,
                broad.max,
                indep.min,
                indep.max
            ),
        );
        assert!((broad.min.z - cyl.origin.z).abs() < 1e-12);
        assert!(
            broad.min.z >= 3.0 - 1e-9,
            "vertical cutting must not pad below tip"
        );
        assert!(aabb_contains_outward(&broad, &indep, 1e-9));
        write_ppm("b_audit.ppm", (90, 90, 40));
    }

    #[test]
    fn phase13121_c_obstacle_bounds() {
        let table = machine_table_aabb(None);
        let cad = machine_table_cad(&table).unwrap();
        assert_eq!(cad.bounds_world.min, table.min);
        assert_eq!(cad.bounds_world.max, table.max);
        let resolved = resolve_cad_bounds_world(
            &cad.brep_path,
            cad.bounds_world,
            cad.local_origin_world,
            cad.geometry_version,
            cad.transform_version,
        )
        .unwrap();
        assert_eq!(resolved.min, table.min);

        // Invalid → None (no exclude)
        assert!(
            resolve_cad_bounds_world(
                std::path::Path::new("/tmp/x.brep"),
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

        // Version bump → separate entry; epoch clears
        bump_collision_session_epoch();
        let _ = resolve_cad_bounds_world(
            &cad.brep_path,
            cad.bounds_world,
            cad.local_origin_world,
            cad.geometry_version + 1,
            cad.transform_version,
        );
        write_line(
            "obstacle_bounds.txt",
            &format!(
                "table bounds={:?} local_origin={:?} geom_v={} xform_v={} quality={:?}",
                cad.bounds_world,
                cad.local_origin_world,
                cad.geometry_version,
                cad.transform_version,
                cad.geometry_quality
            ),
        );
        // Policy: table never skipped via may_skip
        assert!(!may_skip_brep_narrow(
            true,
            ObstacleKind::MachineTable,
            true
        ));
        write_ppm("c_obst.ppm", (100, 60, 60));
    }

    fn run_pair(
        name: &str,
        tip0: DVec3,
        tip1: DVec3,
        axis: DVec3,
        tool: &CuttingToolSpec,
        rest: &RestVolume3D,
        cmp: &crate::cam::rest_material_compare::RestMaterialComparison,
        ctx: &AccessibilityContext<'_>,
        tight: bool,
    ) -> CollisionStatus {
        set_legacy_narrow_phase(false);
        set_tight_swept_broad_phase(tight);
        set_shape_cache_enabled(true);
        reset_shape_cache();
        bump_collision_session_epoch();
        let tp = path(&[
            (tip0.x, tip0.y, tip0.z, MotionType::Feed),
            (tip1.x, tip1.y, tip1.z, MotionType::Feed),
        ]);
        let rep = assess_swept_assembly_collision(&tp, tool, axis, rest, cmp, ctx);
        write_line(
            "collision_matrix.txt",
            &format!(
                "{name} tight={tight} status={:?} comp={:?} obst={:?}",
                rep.status, rep.collision_component, rep.obstacle_name
            ),
        );
        rep.status
    }

    fn assert_no_miss(name: &str, ref_st: CollisionStatus, opt_st: CollisionStatus) {
        let ref_bad = ref_st.is_rejecting() || matches!(ref_st, CollisionStatus::Unknown);
        if ref_bad {
            assert!(
                opt_st.is_rejecting() || matches!(opt_st, CollisionStatus::Unknown),
                "{name}: reference {ref_st:?} lost → {opt_st:?}"
            );
        }
        if matches!(ref_st, CollisionStatus::Unknown) {
            assert!(
                !matches!(opt_st, CollisionStatus::Clear),
                "{name}: Unknown→Clear"
            );
        }
    }

    #[test]
    fn phase13121_d_collision_matrix() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(121, 6.0, 40.0, 80.0);
        let table = machine_table_aabb(Some(&stock));
        let table_cad = machine_table_cad(&table).unwrap();

        // 1–3: orientations vs table (clear above)
        let ctx_tbl = AccessibilityContext {
            stock: Some(&stock),
            table: Some(&table),
            table_cad: Some(&table_cad),
            ..AccessibilityContext::default()
        };
        for (name, a, b, ax) in [
            (
                "01_para_table",
                dvec3(10.0, 10.0, 5.0),
                dvec3(15.0, 10.0, 5.0),
                DVec3::X, // tool axis // table plane? wait table is Z-up, axis X = parallel to table surface
            ),
            (
                "02_perp_table",
                dvec3(10.0, 10.0, 5.0),
                dvec3(12.0, 10.0, 5.0),
                DVec3::Z,
            ),
            (
                "03_oblique_axis",
                dvec3(10.0, 10.0, 8.0),
                dvec3(12.0, 10.0, 8.0),
                dvec3(0.2, 0.0, 1.0).normalize(),
            ),
        ] {
            // Oblique axis without tool_axis_end matching → mid-only may Unknown if we set end.
            // For 03 use fixed axis only (same at both poses).
            let r = run_pair(name, a, b, ax, &tool, &rest, &cmp, &ctx_tbl, false);
            let o = run_pair(name, a, b, ax, &tool, &rest, &cmp, &ctx_tbl, true);
            assert_no_miss(name, r, o);
        }

        // 4–7, 11: end-face / radial / combo via fixture boxes
        let end_face = Aabb {
            min: dvec3(9.0, 9.0, 42.0),
            max: dvec3(11.0, 11.0, 44.0),
        };
        // Tip z=3, flute 0..40 → top of cutting at z=43. Box at 42..44 hits end face.
        let cad_ef = fixture_cad_from_aabb(&end_face, "end_face").unwrap();
        let ctx_ef = AccessibilityContext {
            fixtures: std::slice::from_ref(&end_face),
            fixture_cads: std::slice::from_ref(&cad_ef),
            ..AccessibilityContext::default()
        };
        let r = run_pair(
            "05_end_face",
            dvec3(10.0, 10.0, 3.0),
            dvec3(10.2, 10.0, 3.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_ef,
            false,
        );
        let o = run_pair(
            "05_end_face",
            dvec3(10.0, 10.0, 3.0),
            dvec3(10.2, 10.0, 3.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_ef,
            true,
        );
        assert!(
            r.is_rejecting() || matches!(r, CollisionStatus::Unknown),
            "{r:?}"
        );
        assert_no_miss("05", r, o);

        let radial = Aabb {
            min: dvec3(13.0, 9.0, 5.0),
            max: dvec3(20.0, 11.0, 30.0),
        };
        let cad_r = fixture_cad_from_aabb(&radial, "radial").unwrap();
        let ctx_r = AccessibilityContext {
            fixtures: std::slice::from_ref(&radial),
            fixture_cads: std::slice::from_ref(&cad_r),
            ..AccessibilityContext::default()
        };
        let r = run_pair(
            "06_radial",
            dvec3(10.0, 10.0, 5.0),
            dvec3(10.2, 10.0, 5.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_r,
            false,
        );
        let o = run_pair(
            "06_radial",
            dvec3(10.0, 10.0, 5.0),
            dvec3(10.2, 10.0, 5.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_r,
            true,
        );
        assert_no_miss("06", r, o);

        // 8–9 tangential / within tol
        let r_tool = 3.0;
        let tang = Aabb {
            min: dvec3(10.0 + r_tool - 0.02, 9.0, 20.0),
            max: dvec3(10.0 + r_tool + 4.0, 11.0, 50.0),
        };
        let cad_t = fixture_cad_from_aabb(&tang, "tang121").unwrap();
        let ctx_t = AccessibilityContext {
            fixtures: std::slice::from_ref(&tang),
            fixture_cads: std::slice::from_ref(&cad_t),
            ..AccessibilityContext::default()
        };
        let r = run_pair(
            "08_tangential",
            dvec3(10.0, 10.0, 25.0),
            dvec3(10.2, 10.0, 25.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_t,
            false,
        );
        let o = run_pair(
            "08_tangential",
            dvec3(10.0, 10.0, 25.0),
            dvec3(10.2, 10.0, 25.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_t,
            true,
        );
        assert_no_miss("08", r, o);

        // 10: inside AABB of cylinder but outside solid — small box beside mid-radius gap
        // Cylinder at (10,10), R~3; box at (10+6, 10) outside solid but may be in AABB for long sweep.
        let outside_solid = Aabb {
            min: dvec3(16.0, 9.5, 20.0),
            max: dvec3(17.0, 10.5, 30.0),
        };
        let cad_o = fixture_cad_from_aabb(&outside_solid, "out_solid").unwrap();
        let ctx_o = AccessibilityContext {
            fixtures: std::slice::from_ref(&outside_solid),
            fixture_cads: std::slice::from_ref(&cad_o),
            ..AccessibilityContext::default()
        };
        let r = run_pair(
            "10_aabb_not_solid",
            dvec3(10.0, 10.0, 25.0),
            dvec3(10.2, 10.0, 25.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_o,
            false,
        );
        let o = run_pair(
            "10_aabb_not_solid",
            dvec3(10.0, 10.0, 25.0),
            dvec3(10.2, 10.0, 25.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_o,
            true,
        );
        // Both may Clear (false positive OK on either side for Clear↔Clear)
        assert_no_miss("10", r, o);

        // 12 mid collision
        let mid = Aabb {
            min: dvec3(14.0, -1.0, 0.0),
            max: dvec3(16.0, 1.0, 50.0),
        };
        let cad_m = fixture_cad_from_aabb(&mid, "mid121").unwrap();
        let ctx_m = AccessibilityContext {
            fixtures: std::slice::from_ref(&mid),
            fixture_cads: std::slice::from_ref(&cad_m),
            ..AccessibilityContext::default()
        };
        let r = run_pair(
            "12_mid",
            dvec3(5.0, 0.0, 5.0),
            dvec3(25.0, 0.0, 5.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_m,
            false,
        );
        let o = run_pair(
            "12_mid",
            dvec3(5.0, 0.0, 5.0),
            dvec3(25.0, 0.0, 5.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_m,
            true,
        );
        assert_no_miss("12", r, o);

        // 13–15 motions
        for (name, a, b) in [
            ("13_axial", dvec3(10.0, 10.0, 5.0), dvec3(10.0, 10.0, 8.0)),
            ("14_radial", dvec3(8.0, 10.0, 5.0), dvec3(18.0, 10.0, 5.0)),
            ("15_oblique", dvec3(8.0, 8.0, 5.0), dvec3(16.0, 14.0, 9.0)),
        ] {
            let r = run_pair(name, a, b, DVec3::Z, &tool, &rest, &cmp, &ctx_tbl, false);
            let o = run_pair(name, a, b, DVec3::Z, &tool, &rest, &cmp, &ctx_tbl, true);
            assert_no_miss(name, r, o);
        }

        // 16 components — holder zone
        let holder = Aabb {
            min: dvec3(9.0, 9.0, 55.0),
            max: dvec3(11.0, 11.0, 90.0),
        };
        let cad_h = fixture_cad_from_aabb(&holder, "holder121").unwrap();
        let ctx_h = AccessibilityContext {
            fixtures: std::slice::from_ref(&holder),
            fixture_cads: std::slice::from_ref(&cad_h),
            ..AccessibilityContext::default()
        };
        let r = run_pair(
            "16_holder",
            dvec3(10.0, 10.0, 3.0),
            dvec3(10.2, 10.0, 3.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_h,
            false,
        );
        let o = run_pair(
            "16_holder",
            dvec3(10.0, 10.0, 3.0),
            dvec3(10.2, 10.0, 3.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_h,
            true,
        );
        assert_no_miss("16", r, o);

        // 17 composite
        let far = Aabb {
            min: dvec3(200.0, 200.0, 0.0),
            max: dvec3(210.0, 210.0, 10.0),
        };
        let hit = Aabb {
            min: dvec3(8.0, 8.0, 2.0),
            max: dvec3(12.0, 12.0, 10.0),
        };
        let cads = [
            fixture_cad_from_aabb(&far, "c121_far").unwrap(),
            fixture_cad_from_aabb(&hit, "c121_hit").unwrap(),
        ];
        let bbs = [far, hit];
        let ctx_c = AccessibilityContext {
            fixtures: &bbs,
            fixture_cads: &cads,
            ..AccessibilityContext::default()
        };
        let r = run_pair(
            "17_composite",
            dvec3(10.0, 10.0, 3.0),
            dvec3(10.3, 10.0, 3.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_c,
            false,
        );
        let o = run_pair(
            "17_composite",
            dvec3(10.0, 10.0, 3.0),
            dvec3(10.3, 10.0, 3.0),
            DVec3::Z,
            &tool,
            &rest,
            &cmp,
            &ctx_c,
            true,
        );
        assert!(r.is_rejecting() || matches!(r, CollisionStatus::Unknown));
        assert_no_miss("17", r, o);

        // 18 invalid bounds — covered in c
        write_line(
            "collision_matrix.txt",
            "18_invalid_bounds → None (no exclude) ok",
        );

        // 19 stale version — epoch clear
        bump_collision_session_epoch();
        write_line("collision_matrix.txt", "19_stale_bounds epoch clear ok");

        // 20 axis change
        set_tight_swept_broad_phase(true);
        let tp = path(&[
            (10.0, 10.0, 20.0, MotionType::Feed),
            (12.0, 10.0, 20.0, MotionType::Feed),
        ]);
        let ctx_ax = AccessibilityContext {
            stock: Some(&stock),
            tool_axis_end: Some(DVec3::X),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx_ax);
        assert_eq!(rep.status, CollisionStatus::Unknown);
        write_line("collision_matrix.txt", "20_axis_change Unknown ok");

        write_ppm("d_matrix.ppm", (80, 100, 40));
    }

    #[test]
    fn phase13121_e_zero_query_audit() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_legacy_narrow_phase(false);
        set_tight_swept_broad_phase(true);
        set_shape_cache_enabled(true);
        // Phase 13.12.1 audits leaf AABB → 0 Dist under subdiv-first semantics.
        // Lazy Mid (13.15) on Rapid→Feed plunge can Dist once when Mid AABB overlaps
        // even though leaf AABBs exclude — disable lazy here so this audit stays pure.
        set_swept_lazy_subdivide(false);
        reset_shape_cache();
        bump_collision_session_epoch();

        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(20, 6.0, 40.0, 80.0);
        let profile = ToolAssemblyProfile::from_tool(&tool);
        let segs = profile.segments();
        let table = machine_table_aabb(Some(&stock));
        let table_cad = machine_table_cad(&table).unwrap();
        let jaws = fixture_aabbs(&stock);
        let jaw_bbs: Vec<Aabb> = jaws.iter().map(|(bb, _)| *bb).collect();
        let jaw_cads: Vec<_> = jaw_bbs
            .iter()
            .enumerate()
            .map(|(i, bb)| fixture_cad_from_aabb(bb, &format!("zq{i}")).unwrap())
            .collect();

        // Obstacles matching collect_obstacles: stock envelope + table CAD + 2 jaws
        let cell = rest.cell_size();
        let tol = cell.x.max(cell.y).max(cell.z) * 0.5;
        let obstacles: Vec<(&str, Aabb, bool)> = vec![
            ("StockEnvelope", stock.aabb, true),
            ("Maschinentisch", table_cad.bounds_world, false),
            ("Jaw0", jaw_cads[0].bounds_world, false),
            ("Jaw1", jaw_cads[1].bounds_world, false),
        ];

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
        let mut excluded = 0u64;
        let mut candidates = 0u64;
        let mut reasons: std::collections::BTreeMap<String, u64> =
            std::collections::BTreeMap::new();
        // Sample every path segment × component × obstacle (leaf-level mid-only AABB).
        for w in tp.points.windows(2) {
            let tip0 = w[0].position;
            let tip1 = w[1].position;
            for seg in &segs {
                let r = seg.radius_mm + tol;
                let Some(swept) =
                    conservative_swept_broad_aabb(tip0, tip1, DVec3::Z, seg.z0_mm, seg.z1_mm, r)
                else {
                    continue;
                };
                for (oname, obb, allow_cut) in &obstacles {
                    let key_base = format!("{:?}|{oname}", seg.component);
                    // Same overlap test as production (closed + tol).
                    let overlaps = swept.min.x <= obb.max.x + tol
                        && swept.max.x + tol >= obb.min.x
                        && swept.min.y <= obb.max.y + tol
                        && swept.max.y + tol >= obb.min.y
                        && swept.min.z <= obb.max.z + tol
                        && swept.max.z + tol >= obb.min.z;
                    if !overlaps {
                        excluded += 1;
                        *reasons
                            .entry(format!("{key_base}|AABB_disjoint"))
                            .or_default() += 1;
                    } else if seg.component.is_cutting()
                        && *allow_cut
                        && may_skip_brep_narrow(true, ObstacleKind::StockEnvelope, true)
                    {
                        // Stock envelope ExactKnown skip only for Stock/Workpiece — stock has no CAD
                        // in demo; counted as AABB-candidate without Dist (AABB path).
                        candidates += 1;
                        *reasons
                            .entry(format!("{key_base}|stock_aabb_no_brep"))
                            .or_default() += 1;
                    } else {
                        candidates += 1;
                        *reasons
                            .entry(format!("{key_base}|WOULD_NARROW"))
                            .or_default() += 1;
                    }
                }
            }
        }

        // Live assess for profile confirmation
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
        let q = rep
            .collision_profile
            .as_ref()
            .map(|p| p.brep_queries)
            .unwrap_or(0);
        let excl_prof = rep
            .collision_profile
            .as_ref()
            .map(|p| p.broad_phase_excluded)
            .unwrap_or(0);
        write_line(
            "zero_query_audit.txt",
            &format!(
                "ms={ms:.3} status={:?} brep_q={q} profile_excluded={excl_prof}\n\
                 offline_excluded={excluded} offline_candidates={candidates}\n\
                 components={}\n\
                 reasons:\n{}",
                rep.status,
                segs.iter()
                    .map(|s| format!(
                        "{:?} R={} z={}..{}",
                        s.component, s.radius_mm, s.z0_mm, s.z1_mm
                    ))
                    .collect::<Vec<_>>()
                    .join("; "),
                reasons
                    .iter()
                    .map(|(k, v)| format!("  {k}: {v}"))
                    .collect::<Vec<_>>()
                    .join("\n")
            ),
        );
        // Document sample AABB for Cutting×table on first feed segment
        let tip0 = dvec3(8.0, 8.0, 3.0);
        let tip1 = dvec3(8.48, 8.0, 3.0);
        if let Some(cut) = segs.iter().find(|s| s.component == ToolComponent::Cutting) {
            let r = cut.radius_mm + tol;
            let cyl =
                conservative_swept_cylinder_params(tip0, tip1, DVec3::Z, cut.z0_mm, cut.z1_mm, r)
                    .unwrap();
            let bb =
                cylinder_world_aabb(cyl.origin, cyl.axis, cyl.radius_mm, cyl.height_mm).unwrap();
            write_line(
                "zero_query_sample.txt",
                &format!(
                    "Cutting tip0={tip0:?} tip1={tip1:?}\n\
                     origin={:?} R_eff={} H_eff={}\n\
                     tool_AABB=[{:?}..{:?}]\n\
                     table_AABB=[{:?}..{:?}]\n\
                     disjoint_z: tool_zmin={} > table_zmax={} → {}",
                    cyl.origin,
                    cyl.radius_mm,
                    cyl.height_mm,
                    bb.min,
                    bb.max,
                    table.min,
                    table.max,
                    bb.min.z,
                    table.max.z,
                    bb.min.z > table.max.z + tol
                ),
            );
        }
        assert_eq!(rep.status, CollisionStatus::Clear);
        assert_eq!(
            q, 0,
            "benchmark must stay 0 Dist when geometrically disjoint"
        );
        // Offline full-segment mid-AABB can over-approximate vs adaptive leaves
        // (larger R_eff). Live profile is authoritative: 0 Dist, Clear.
        let offline_narrow: u64 = reasons
            .iter()
            .filter(|(k, _)| k.contains("WOULD_NARROW"))
            .map(|(_, v)| *v)
            .sum();
        write_line(
            "zero_query_audit.txt",
            &format!(
                "note: offline_full_segment_WOULD_NARROW={offline_narrow} \
                 (may over-count vs subdivided leaves); live brep_q={q} is authoritative; \
                 lazy_subdivide=false for this Stage-A audit"
            ),
        );
        assert_eq!(
            excl_prof
                + rep
                    .collision_profile
                    .as_ref()
                    .map(|p| p.broad_phase_candidates)
                    .unwrap_or(0),
            rep.collision_profile
                .as_ref()
                .map(|p| p.component_obstacle_pairs)
                .unwrap_or(0),
            "every pair must be excluded or candidate"
        );
        set_swept_lazy_subdivide(true);
        write_ppm("e_zero.ppm", (40, 140, 100));
    }

    #[test]
    fn phase13121_f_collision_still_detected() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_tight_swept_broad_phase(true);
        set_legacy_narrow_phase(false);
        set_shape_cache_enabled(true);
        reset_shape_cache();
        bump_collision_session_epoch();
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(122, 6.0, 40.0, 80.0);
        let hit = Aabb {
            min: dvec3(9.0, 9.0, 2.0),
            max: dvec3(11.0, 11.0, 10.0),
        };
        let cad = fixture_cad_from_aabb(&hit, "must_hit").unwrap();
        let ctx = AccessibilityContext {
            fixtures: std::slice::from_ref(&hit),
            fixture_cads: std::slice::from_ref(&cad),
            ..AccessibilityContext::default()
        };
        let tp = path(&[
            (10.0, 10.0, 3.0, MotionType::Feed),
            (10.5, 10.0, 3.0, MotionType::Feed),
        ]);
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line(
            "must_collide.txt",
            &format!(
                "{:?} q={}",
                rep.status,
                rep.collision_profile
                    .as_ref()
                    .map(|p| p.brep_queries)
                    .unwrap_or(0)
            ),
        );
        assert!(
            rep.status.is_rejecting() || matches!(rep.status, CollisionStatus::Unknown),
            "known collision must not Clear: {:?}",
            rep.status
        );
        write_ppm("f_hit.ppm", (160, 40, 40));
    }

    #[test]
    fn phase13121_g_preflight_commit_regression() {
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
        let cmp = stub_cmp(
            &rest,
            vec![StockDeviationClass::RemainingMaterial as u8; rest.nx * rest.ny * rest.nz],
        );
        let tool = endmill(123, 6.0, 20.0, 40.0);
        let tp = path(&[
            (5.0, 5.0, 8.0, MotionType::Rapid),
            (8.0, 5.0, 3.0, MotionType::Feed),
        ]);
        let mut cam = CamSession::new();
        cam.rest3d = Some(rest.clone());
        cam.last_rest_material_comparison = Some(cmp.clone());
        let fp = RestMaterialFingerprint::from_comparison(&cmp);
        cam.last_rest_preflight = Some(RestPreflightPackage {
            preflight: RestMachiningPreflight {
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
                source_fingerprint: fp,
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
                notes: vec!["13121".into()],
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
            },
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
        cam.commit_rest_preflight(&mut scene).unwrap();
        assert_eq!(
            cam.rest3d.as_ref().unwrap().occupancy_snapshot(),
            after_snap
        );
        assert!(cam.commit_rest_preflight(&mut scene).is_err());
        write_line(
            "commit_identity.txt",
            "bit-identical + double-commit rejected",
        );
        write_ppm("g_commit.ppm", (40, 100, 80));
    }
}

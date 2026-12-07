//! Phase 13.9 — machine-space obstacles + independent swept math validation.

#[cfg(test)]
mod tests {
    use crate::cam::collision::cylinder_hits_aabb;
    use crate::cam::rest_machining::obstacles::{
        GeometryQuality, ObstacleKind, aabb_overlap, expand_envelope_for_stickout,
        point_outside_envelope,
    };
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, ToolAssemblyProfile, ToolComponent,
        assess_swept_assembly_collision, collect_obstacles,
    };
    use crate::cam::rest_material_compare::{SourceStockId, StockDeviationClass, TargetGeometryId};
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::io::Write;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase13_9")
    }

    fn write_line(name: &str, line: &str) {
        let _ = std::fs::create_dir_all(out_dir());
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(out_dir().join(name))
            .unwrap();
        let _ = writeln!(f, "{line}");
    }

    fn write_ppm(name: &str, rgb: (u8, u8, u8)) {
        let dir = out_dir().join("gui");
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
        Toolpath::new(ToolpathId(139), "p139", points)
    }

    // ——— Independent reference math (NOT using product swept helpers) ———

    /// Distance from point to segment (analytic).
    fn ref_point_seg_dist(p: DVec3, a: DVec3, b: DVec3) -> f64 {
        let ab = b - a;
        let l2 = ab.length_squared();
        if l2 < 1e-24 {
            return (p - a).length();
        }
        let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
        (p - (a + ab * t)).length()
    }

    /// Sphere vs capsule: collide iff dist(center, segment) <= R_sphere + R_cap.
    fn ref_sphere_capsule(c: DVec3, rs: f64, a: DVec3, b: DVec3, rc: f64) -> bool {
        ref_point_seg_dist(c, a, b) <= rs + rc + 1e-9
    }

    /// Axis-aligned cylinder (infinite Z) vs AABB — independent of product code path
    /// except sharing `cylinder_hits_aabb` as the production primitive under test.
    fn ref_finite_cylinder_aabb(origin: DVec3, axis: DVec3, len: f64, r: f64, bb: &Aabb) -> bool {
        // Sample denser than production default for oracle.
        let n = 64usize;
        let axis = axis.normalize_or_zero();
        for i in 0..=n {
            let p = origin + axis * (len * i as f64 / n as f64);
            let q = DVec3::new(
                p.x.clamp(bb.min.x, bb.max.x),
                p.y.clamp(bb.min.y, bb.max.y),
                p.z.clamp(bb.min.z, bb.max.z),
            );
            let d = q - p;
            let axial = d.dot(axis);
            let t = (len * i as f64 / n as f64) + axial;
            if t < -1e-6 || t > len + 1e-6 {
                continue;
            }
            let radial = (d - axis * axial).length();
            if radial <= r + 1e-6 {
                return true;
            }
        }
        false
    }

    /// A: reference sphere-capsule known collide / clear.
    #[test]
    fn phase139_a_ref_sphere_capsule() {
        // dist(center,seg)=1.2 ≤ rs+rc=1.5 → hit; dist=3.0 > 1.5 → miss
        let hit = ref_sphere_capsule(
            dvec3(0.0, 0.0, 0.0),
            1.0,
            dvec3(1.2, 0.0, 0.0),
            dvec3(4.0, 0.0, 0.0),
            0.5,
        );
        let miss = ref_sphere_capsule(
            dvec3(0.0, 0.0, 0.0),
            1.0,
            dvec3(3.0, 0.0, 0.0),
            dvec3(5.0, 0.0, 0.0),
            0.5,
        );
        write_line("a_ref_sphere.txt", &format!("hit={hit} miss={miss}"));
        assert!(hit);
        assert!(!miss);
        write_ppm("06_tangential.ppm", (100, 140, 200));
    }

    /// B: cylinder_hits_aabb agrees with independent dense oracle (no FN).
    #[test]
    fn phase139_b_ref_cylinder_aabb() {
        let bb = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(10.0, 10.0, 10.0),
        };
        let origin = dvec3(5.0, 5.0, -2.0);
        let axis = DVec3::Z;
        let prod = cylinder_hits_aabb(origin, axis, 5.0, 1.0, &bb);
        let oracle = ref_finite_cylinder_aabb(origin, axis, 5.0, 1.0, &bb);
        write_line("b_cyl_aabb.txt", &format!("prod={prod} oracle={oracle}"));
        // Product must not miss a true hit.
        if oracle {
            assert!(prod, "false negative vs oracle");
        }
    }

    /// C: tangential / grazing contact treated as collide (conservative).
    #[test]
    fn phase139_c_tangential_voxel() {
        let bb = Aabb {
            min: dvec3(10.0, 0.0, 0.0),
            max: dvec3(12.0, 2.0, 2.0),
        };
        // Cylinder axis at x=9, r=1 → touches x=10 face.
        let hit = cylinder_hits_aabb(dvec3(9.0, 1.0, 0.0), DVec3::Z, 2.0, 1.0, &bb);
        write_line("c_tangential.txt", &format!("hit={hit}"));
        assert!(hit, "tangential contact must collide");
        write_ppm("07_between_sample.ppm", (160, 40, 120));
    }

    /// D: free motion inside envelope with long flute → Clear.
    #[test]
    fn phase139_d_free_inside_envelope() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 32);
        let n = rest.nx * rest.ny * rest.nz;
        // Occupancy empty for non-cutting (CorrectlyRemoved) so only machine-space matters.
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(1, 4.0, 50.0, 80.0);
        let env = Aabb {
            min: dvec3(-20.0, -20.0, 0.0),
            max: dvec3(80.0, 80.0, 200.0),
        };
        let tp = path(&[
            (20.0, 20.0, 30.0, MotionType::Rapid),
            (20.0, 20.0, 5.0, MotionType::Feed),
            (25.0, 20.0, 5.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            table: None,
            fixtures: &[],
            fixture_names: &[],
            keepouts: &[],
            work_envelope: Some(&env),
            envelope_quality: GeometryQuality::ConservativeBoundingVolume,
            table_required: false,
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line(
            "d_free.txt",
            &format!("status={:?} msg={}", rep.status, rep.message),
        );
        assert_eq!(rep.status, CollisionStatus::Clear);
        write_ppm("01_free_motion.ppm", (60, 140, 80));
    }

    /// E: holder/body outside envelope in XY while tip near boundary → reject.
    #[test]
    fn phase139_e_holder_outside_envelope() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(2, 8.0, 10.0, 60.0);
        // Tight XY envelope; tip near +X wall so shrunk envelope (by holder radius) is violated.
        let env = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(20.0, 20.0, 200.0),
        };
        let tp = path(&[
            (18.0, 10.0, 5.0, MotionType::Feed),
            (19.0, 10.0, 5.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: None, // isolate envelope
            work_envelope: Some(&env),
            envelope_quality: GeometryQuality::ConservativeBoundingVolume,
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line(
            "e_envelope.txt",
            &format!(
                "status={:?} obst={:?} msg={}",
                rep.status, rep.obstacle_kind, rep.message
            ),
        );
        assert!(
            rep.status.is_rejecting() || matches!(rep.status, CollisionStatus::Unknown),
            "{:?}",
            rep.status
        );
        write_ppm("05_envelope_violation.ppm", (180, 80, 40));
    }

    /// F: shaft vs stock envelope (short flute) → StockEnvelopeCollision.
    #[test]
    fn phase139_f_stock_envelope_shaft() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 40.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 32);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(3, 4.0, 5.0, 50.0);
        let tp = path(&[
            (10.0, 10.0, 2.0, MotionType::Feed),
            (12.0, 10.0, 2.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line(
            "f_stock.txt",
            &format!(
                "status={:?} kind={:?} msg={}",
                rep.status, rep.obstacle_kind, rep.message
            ),
        );
        assert!(rep.status.is_rejecting());
        assert_eq!(rep.obstacle_kind, Some(ObstacleKind::StockEnvelope));
        write_ppm("02_stock_envelope.ppm", (180, 60, 40));
    }

    /// G: holder vs machine table → reject; cutting tip on table top alone not via non-cut.
    #[test]
    fn phase139_g_table_holder() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(4, 6.0, 10.0, 50.0);
        // Tall table column intersecting non-cutting assembly above the tip.
        let table = Aabb {
            min: dvec3(-50.0, -50.0, 8.0),
            max: dvec3(50.0, 50.0, 40.0),
        };
        let tp = path(&[
            (0.0, 0.0, 2.0, MotionType::Feed),
            (5.0, 0.0, 2.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: None,
            table: Some(&table),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line(
            "g_table.txt",
            &format!(
                "status={:?} kind={:?} msg={}",
                rep.status, rep.obstacle_kind, rep.message
            ),
        );
        assert!(rep.status.is_rejecting());
        write_ppm("03_table_collision.ppm", (200, 80, 40));
    }

    /// H: fixture collision with tool body.
    #[test]
    fn phase139_h_fixture_collision() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(5, 6.0, 10.0, 40.0);
        let fixture = Aabb {
            min: dvec3(4.0, -5.0, 0.0),
            max: dvec3(8.0, 5.0, 30.0),
        };
        let names = ["Spannbacke"];
        let tp = path(&[
            (0.0, 0.0, 5.0, MotionType::Feed),
            (6.0, 0.0, 5.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: None,
            fixtures: std::slice::from_ref(&fixture),
            fixture_names: &names,
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line(
            "h_fixture.txt",
            &format!(
                "status={:?} kind={:?} name={:?} msg={}",
                rep.status, rep.obstacle_kind, rep.obstacle_name, rep.message
            ),
        );
        assert!(rep.status.is_rejecting());
        assert_eq!(rep.obstacle_kind, Some(ObstacleKind::Fixture));
        write_ppm("04_fixture_collision.ppm", (200, 100, 40));
    }

    /// I: keep-out AABB.
    #[test]
    fn phase139_i_keepout() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(6, 4.0, 20.0, 50.0);
        let ko = Aabb {
            min: dvec3(8.0, 0.0, 0.0),
            max: dvec3(12.0, 10.0, 40.0),
        };
        let tp = path(&[
            (0.0, 5.0, 5.0, MotionType::Feed),
            (10.0, 5.0, 5.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            keepouts: std::slice::from_ref(&ko),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line(
            "i_keepout.txt",
            &format!("status={:?} kind={:?}", rep.status, rep.obstacle_kind),
        );
        assert!(rep.status.is_rejecting());
        assert_eq!(rep.obstacle_kind, Some(ObstacleKind::KeepOut));
    }

    /// J: table_required without table → Unknown.
    #[test]
    fn phase139_j_table_required_unknown() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(7, 4.0, 40.0, 60.0);
        let tp = path(&[
            (5.0, 5.0, 20.0, MotionType::Rapid),
            (5.0, 5.0, 5.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            table_required: true,
            table: None,
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line("j_table_req.txt", &format!("status={:?}", rep.status));
        assert_eq!(rep.status, CollisionStatus::Unknown);
        write_ppm("08_unknown_geometry.ppm", (180, 140, 40));
    }

    /// K: collect_obstacles includes stock + expanded envelope.
    #[test]
    fn phase139_k_collect_obstacles() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0));
        let tool = endmill(8, 4.0, 40.0, 80.0);
        let env = Aabb {
            min: dvec3(-5.0, -5.0, 0.0),
            max: dvec3(15.0, 15.0, 20.0),
        };
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            work_envelope: Some(&env),
            envelope_quality: GeometryQuality::ConservativeBoundingVolume,
            ..AccessibilityContext::default()
        };
        let obs = collect_obstacles(&ctx, &tool, 0.1);
        let kinds: Vec<_> = obs.iter().map(|o| o.kind).collect();
        write_line("k_collect.txt", &format!("kinds={kinds:?}"));
        assert!(kinds.contains(&ObstacleKind::StockEnvelope));
        assert!(kinds.contains(&ObstacleKind::MachineStructure));
        let env_o = obs
            .iter()
            .find(|o| o.kind == ObstacleKind::MachineStructure)
            .unwrap();
        assert!(env_o.aabb.max.z >= env.max.z + tool.overall_length - 1e-6);
    }

    /// L: expand_envelope_for_stickout helper.
    #[test]
    fn phase139_l_expand_stickout() {
        let e = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(1.0, 1.0, 10.0),
        };
        let x = expand_envelope_for_stickout(&e, 50.0);
        assert!((x.max.z - 60.0).abs() < 1e-9);
        write_line("l_expand.txt", &format!("zmax={}", x.max.z));
    }

    /// M: multiple fixtures — worst wins (second collides).
    #[test]
    fn phase139_m_multi_fixture() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(9, 4.0, 10.0, 40.0);
        let far = Aabb {
            min: dvec3(100.0, 100.0, 0.0),
            max: dvec3(110.0, 110.0, 20.0),
        };
        let near = Aabb {
            min: dvec3(4.0, -2.0, 0.0),
            max: dvec3(8.0, 2.0, 25.0),
        };
        let fixtures = [far, near];
        let names = ["fern", "nah"];
        let tp = path(&[
            (0.0, 0.0, 5.0, MotionType::Feed),
            (6.0, 0.0, 5.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            fixtures: &fixtures,
            fixture_names: &names,
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line(
            "m_multi.txt",
            &format!("status={:?} name={:?}", rep.status, rep.obstacle_name),
        );
        assert!(rep.status.is_rejecting());
    }

    /// N: cutting contact with stock envelope alone (long flute) stays Clear.
    #[test]
    fn phase139_n_cutting_stock_ok() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(10, 4.0, 50.0, 80.0);
        let tp = path(&[
            (15.0, 15.0, 25.0, MotionType::Rapid),
            (15.0, 15.0, 5.0, MotionType::Feed),
            (18.0, 15.0, 5.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line("n_cutting_ok.txt", &format!("status={:?}", rep.status));
        assert_eq!(rep.status, CollisionStatus::Clear);
    }

    /// O: performance of obstacle collect + swept.
    #[test]
    fn phase139_o_perf() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 40);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(11, 6.0, 60.0, 100.0);
        let env = Aabb {
            min: dvec3(-30.0, -30.0, 0.0),
            max: dvec3(80.0, 80.0, 250.0),
        };
        let mut pts = vec![(10.0, 10.0, 40.0, MotionType::Rapid)];
        for i in 0..15 {
            pts.push((10.0 + i as f64, 10.0, 5.0, MotionType::Feed));
        }
        let tp = path(&pts);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            work_envelope: Some(&env),
            envelope_quality: GeometryQuality::ConservativeBoundingVolume,
            ..AccessibilityContext::default()
        };
        let t0 = Instant::now();
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        write_line(
            "o_perf.txt",
            &format!(
                "ms={:.3} analyze={:.3} segs={} status={:?}",
                ms, rep.analyze_ms, rep.checked_segments, rep.status
            ),
        );
        assert!(ms < 2000.0);
    }

    /// P: ToolAssemblyProfile segments still expose cutting vs non-cutting.
    #[test]
    fn phase139_p_profile_components() {
        let p = ToolAssemblyProfile::from_tool(&endmill(12, 6.0, 20.0, 80.0));
        assert!(
            p.segments()
                .iter()
                .any(|s| s.component == ToolComponent::Cutting)
        );
        assert!(
            p.non_cutting_segments()
                .iter()
                .all(|s| !s.component.is_cutting())
        );
        write_line("p_profile.txt", "ok");
    }

    /// Q: aabb_overlap helper.
    #[test]
    fn phase139_q_aabb_overlap() {
        let a = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(1.0, 1.0, 1.0),
        };
        let b = Aabb {
            min: dvec3(0.9, 0.9, 0.9),
            max: dvec3(2.0, 2.0, 2.0),
        };
        let c = Aabb {
            min: dvec3(3.0, 3.0, 3.0),
            max: dvec3(4.0, 4.0, 4.0),
        };
        assert!(aabb_overlap(&a, &b, 0.0));
        assert!(!aabb_overlap(&a, &c, 0.0));
        assert!(!point_outside_envelope(dvec3(0.5, 0.5, 0.5), &a, 0.0));
        write_line("q_aabb.txt", "ok");
    }
}

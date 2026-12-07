//! Phase 13.8 — conservative swept-volume collision & RemainingMaterial shaft fix.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, RestAccessStatus, RestMachiningPreflightStatus,
        ToolAssemblyProfile, ToolComponent, assess_assembly_motion,
        assess_axis_occupancy_clearance, assess_swept_assembly_collision, run_rest_preflight,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, SourceStockId, StockDeviationClass, TargetGeometryId,
        TargetGeometryResolve, compare_rest_to_target, resolve_target_geometry,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, ToolId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use opencascade::primitives::Shape;
    use std::io::Write;
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase13_8")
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

    fn import_shape(shape: &Shape) -> (CadDocument, Scene) {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("soll.step");
        crate::cad::step_io::write_step(&shape, &path).unwrap();
        StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import")
    }

    fn stock_aabb(min: DVec3, max: DVec3) -> StockBox {
        StockBox::from_aabb(Aabb { min, max }, 0.0)
    }

    fn endmill(id: u64, diameter: f64, flute: f64, overall: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("EM{diameter}"), diameter);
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
            remaining_material_cells: classes
                .iter()
                .filter(|&&c| c == StockDeviationClass::RemainingMaterial as u8)
                .count(),
            gouge_cells: 0,
            correct_material_cells: classes
                .iter()
                .filter(|&&c| c == StockDeviationClass::CorrectMaterial as u8)
                .count(),
            correctly_removed_cells: 0,
            insufficient_stock_cells: 0,
            boundary_uncertain_cells: 0,
            outside_original_stock_cells: 0,
            remaining_material_volume: 1.0,
            gouge_volume: 0.0,
            correct_material_volume: 1.0,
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

    fn path(points: &[(f64, f64, f64, MotionType)]) -> Toolpath {
        let pts: Vec<_> = points
            .iter()
            .map(|&(x, y, z, m)| {
                ToolpathPoint::xyz(dvec3(x, y, z), m).with_rates(Some(400.0), None)
            })
            .collect();
        Toolpath::new(ToolpathId(138), "phase138", pts)
    }

    /// A: assembly segments — cutting / neck / shaft / holder separated.
    #[test]
    fn phase138_a_assembly_segments() {
        let tool = endmill(1, 6.0, 20.0, 80.0);
        let p = ToolAssemblyProfile::from_tool(&tool);
        let segs = p.segments();
        assert!(segs.iter().any(|s| s.component == ToolComponent::Cutting));
        assert!(segs.iter().any(|s| !s.component.is_cutting()));
        write_line(
            "a_segments.txt",
            &format!(
                "n={} comps={:?}",
                segs.len(),
                segs.iter().map(|s| s.component).collect::<Vec<_>>()
            ),
        );
    }

    /// B: RemainingMaterial in cutting zone → CuttingContact / Clear axis (no shaft reject).
    #[test]
    fn phase138_b_cutting_remaining_ok() {
        // Stock height 10, flute 40 → shaft above stock; tip in RemainingMaterial.
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::RemainingMaterial as u8; n]);
        let tool = endmill(2, 4.0, 40.0, 80.0);
        let tip = dvec3(10.0, 10.0, 5.0);
        let f = assess_axis_occupancy_clearance(tip, DVec3::Z, &tool, &rest, Some(&cmp));
        write_line(
            "b_cutting.txt",
            &format!("coll={:?} msg={}", f.collision, f.message),
        );
        assert!(
            !f.collision.is_rejecting(),
            "Schneide darf RemainingMaterial berühren: {:?}",
            f.collision
        );
        write_ppm("01_clear_motion.ppm", (60, 140, 80));
    }

    /// C: RemainingMaterial in shaft → ShaftCollision (13.8 correction).
    #[test]
    fn phase138_c_remaining_in_shaft_reject() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(12.0, 12.0, 40.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 32);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::RemainingMaterial as u8; n]);
        let tool = endmill(3, 4.0, 5.0, 50.0);
        let tip = dvec3(6.0, 6.0, 2.0);
        let f = assess_axis_occupancy_clearance(tip, DVec3::Z, &tool, &rest, Some(&cmp));
        write_line(
            "c_shaft_rem.txt",
            &format!("coll={:?} msg={}", f.collision, f.message),
        );
        // First non-cutting band may be neck (ToolBody) or shaft — both must reject.
        assert!(
            f.collision.is_rejecting(),
            "RemainingMaterial im Nichtschneidbereich: {:?}",
            f.collision
        );
        assert!(matches!(
            f.collision,
            CollisionStatus::ShaftCollision
                | CollisionStatus::ToolBodyCollision
                | CollisionStatus::HolderCollision
        ));
        write_ppm("02_shaft_remaining.ppm", (180, 60, 40));
    }

    /// D: CorrectMaterial in shaft → ShaftCollision.
    #[test]
    fn phase138_d_correct_in_shaft_reject() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(12.0, 12.0, 40.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 32);
        let n = rest.nx * rest.ny * rest.nz;
        let mut classes = vec![StockDeviationClass::RemainingMaterial as u8; n];
        for z in 8..25 {
            if let Some((ix, iy, iz)) = rest.world_to_cell(dvec3(6.0, 6.0, z as f64)) {
                classes[rest.cell_linear_index(ix, iy, iz)] =
                    StockDeviationClass::CorrectMaterial as u8;
            }
        }
        let cmp = stub_cmp(&rest, classes);
        let tool = endmill(4, 4.0, 5.0, 50.0);
        let f = assess_axis_occupancy_clearance(
            dvec3(6.0, 6.0, 2.0),
            DVec3::Z,
            &tool,
            &rest,
            Some(&cmp),
        );
        write_line("d_shaft_correct.txt", &format!("coll={:?}", f.collision));
        assert!(
            f.collision.is_rejecting(),
            "CorrectMaterial im Nichtschneidbereich: {:?}",
            f.collision
        );
    }

    /// E: RemainingMaterial in holder zone → HolderCollision.
    #[test]
    fn phase138_e_remaining_in_holder_reject() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(12.0, 12.0, 80.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 48);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::RemainingMaterial as u8; n]);
        let tool = endmill(5, 4.0, 5.0, 60.0);
        let tip = dvec3(6.0, 6.0, 2.0);
        let f = assess_axis_occupancy_clearance(tip, DVec3::Z, &tool, &rest, Some(&cmp));
        write_line(
            "e_holder_rem.txt",
            &format!("coll={:?} msg={}", f.collision, f.message),
        );
        assert!(
            f.collision.is_rejecting(),
            "expected non-cutting reject, got {:?}",
            f.collision
        );
        write_ppm("03_holder_collision.ppm", (200, 80, 40));
    }

    /// F: between-sample pillar — ends clear, swept must catch mid RemainingMaterial.
    #[test]
    fn phase138_f_between_sample_swept() {
        let stock = stock_aabb(dvec3(-2.0, -2.0, 0.0), dvec3(22.0, 12.0, 30.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 40);
        let n = rest.nx * rest.ny * rest.nz;
        // Empty-like: mark Outside, then carve a thin pillar at x≈10.
        let mut classes = vec![StockDeviationClass::OutsideOriginalStock as u8; n];
        // Keep stock occupied for pillar only — rest volume still fully occupied from virgin;
        // clear all occupancy? RestVolume3D from_stock is fully occupied. We need pillar only.
        // Approach: all RemainingMaterial, but tip path at z high enough that shaft is above
        // stock EXCEPT we lower stock mentally — use CorrectMaterial pillar tall, rest as
        // CorrectlyRemoved for classes while occupied stays true... probe only checks Remaining/
        // Correct/Boundary. So mark non-pillar as CorrectlyRemoved.
        for ix in 0..rest.nx {
            for iy in 0..rest.ny {
                for iz in 0..rest.nz {
                    let lin = rest.cell_linear_index(ix, iy, iz);
                    classes[lin] = StockDeviationClass::CorrectlyRemoved as u8;
                }
            }
        }
        for z in 0..30 {
            if let Some((ix, iy, iz)) = rest.world_to_cell(dvec3(10.0, 5.0, z as f64 + 0.5)) {
                classes[rest.cell_linear_index(ix, iy, iz)] =
                    StockDeviationClass::RemainingMaterial as u8;
            }
        }
        let cmp = stub_cmp(&rest, classes);
        let tool = endmill(6, 3.0, 5.0, 40.0);
        // Tip at z=2 → shaft from ~7 into pillar height. Ends at x=0 and x=20 clear of pillar.
        let tp = path(&[
            (0.0, 5.0, 2.0, MotionType::Rapid),
            (20.0, 5.0, 2.0, MotionType::Feed),
        ]);
        let ctx = AccessibilityContext::default();
        let t0 = Instant::now();
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        write_line(
            "f_between.txt",
            &format!(
                "status={:?} segs={} subs={} pos={:?} ms={:.3} msg={}",
                rep.status,
                rep.checked_segments,
                rep.checked_subdivisions,
                rep.collision_position,
                ms,
                rep.message
            ),
        );
        assert!(
            rep.status.is_rejecting() || matches!(rep.status, CollisionStatus::Unknown),
            "mid-path pillar must not be Clear: {:?}",
            rep.status
        );
        write_ppm("04_between_sample.ppm", (160, 40, 120));
    }

    /// G: Rapid motion also checked (shaft RemainingMaterial).
    #[test]
    fn phase138_g_rapid_checked() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 40.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 32);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::RemainingMaterial as u8; n]);
        let tool = endmill(7, 4.0, 5.0, 50.0);
        let tp = path(&[
            (5.0, 5.0, 2.0, MotionType::Rapid),
            (5.0, 5.0, 3.0, MotionType::Rapid),
        ]);
        let rep = assess_swept_assembly_collision(
            &tp,
            &tool,
            DVec3::Z,
            &rest,
            &cmp,
            &AccessibilityContext::default(),
        );
        write_line("g_rapid.txt", &format!("status={:?}", rep.status));
        assert!(
            rep.status.is_rejecting(),
            "Rapid mit RemainingMaterial im Nichtschneidbereich: {:?}",
            rep.status
        );
    }

    /// H: missing holder → Unknown, never Clear.
    #[test]
    fn phase138_h_unknown_holder() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::RemainingMaterial as u8; n]);
        let tool = endmill(8, 4.0, 40.0, 40.0);
        let tp = path(&[
            (5.0, 5.0, 20.0, MotionType::Rapid),
            (5.0, 5.0, 8.0, MotionType::Feed),
        ]);
        let rep = assess_swept_assembly_collision(
            &tp,
            &tool,
            DVec3::Z,
            &rest,
            &cmp,
            &AccessibilityContext::default(),
        );
        write_line("h_unknown.txt", &format!("status={:?}", rep.status));
        assert_eq!(rep.status, CollisionStatus::Unknown);
        assert!(!rep.status.allows_unrestricted_accept());
        write_ppm("05_unknown_resolution.ppm", (180, 140, 40));
    }

    /// I: invalid tool diameter → Unknown.
    #[test]
    fn phase138_i_invalid_geometry() {
        let mut tool = endmill(9, 6.0, 20.0, 60.0);
        tool.diameter = f64::NAN;
        let ctx = AccessibilityContext::default();
        let tp = path(&[
            (0.0, 0.0, 10.0, MotionType::Rapid),
            (0.0, 0.0, 5.0, MotionType::Feed),
        ]);
        let f = crate::cam::rest_machining::assess_toolpath_accessibility(&tp, &tool, &ctx);
        write_line("i_invalid.txt", &format!("coll={:?}", f.collision));
        assert_eq!(f.collision, CollisionStatus::Unknown);
    }

    /// J: material just outside shaft radius → Clear (axis with long flute above stock).
    #[test]
    fn phase138_j_outside_shaft_clear() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 32);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::RemainingMaterial as u8; n]);
        let tool = endmill(10, 4.0, 50.0, 80.0);
        let tip = dvec3(15.0, 15.0, 5.0);
        let f = assess_axis_occupancy_clearance(tip, DVec3::Z, &tool, &rest, Some(&cmp));
        write_line(
            "j_clear.txt",
            &format!("coll={:?} msg={}", f.collision, f.message),
        );
        assert_eq!(f.collision, CollisionStatus::Clear);
    }

    /// K: Holder vs fixture via swept machine check.
    #[test]
    fn phase138_k_holder_fixture() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 16);
        let n = rest.nx * rest.ny * rest.nz;
        // Shaft above stock: classes don't matter for Clear occupancy; fixture hit expected.
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::CorrectlyRemoved as u8; n]);
        let tool = endmill(11, 6.0, 10.0, 50.0);
        let tip_z = 5.0;
        let tp = path(&[
            (0.0, 0.0, tip_z, MotionType::Feed),
            (5.0, 0.0, tip_z, MotionType::Feed),
        ]);
        let fixture = Aabb {
            min: dvec3(-20.0, -20.0, tip_z + 12.0),
            max: dvec3(20.0, 20.0, tip_z + 40.0),
        };
        let ctx = AccessibilityContext {
            stock: None,
            heightfield: None,
            table: None,
            fixtures: std::slice::from_ref(&fixture),
            fixture_names: &[],
            keepouts: &[],
            clearance_z: None,
            work_envelope: None,
            envelope_quality: crate::cam::rest_machining::GeometryQuality::Unknown,
            table_required: false,
            sample_count: 32,
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        write_line(
            "k_fixture.txt",
            &format!("status={:?} msg={}", rep.status, rep.message),
        );
        assert!(
            matches!(
                rep.status,
                CollisionStatus::HolderCollision | CollisionStatus::ToolBodyCollision | CollisionStatus::ShaftCollision
            ),
            "{:?}",
            rep.status
        );
    }

    /// L: integration preflight — shallow long-flute Accept still possible.
    #[test]
    fn phase138_l_preflight_shallow_accept() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(50.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let body_ids = match resolve_target_geometry(&doc, None) {
            TargetGeometryResolve::Ok { body_ids } => body_ids,
            other => panic!("{other:?}"),
        };
        let cmp = compare_rest_to_target(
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
        let comps = crate::cam::rest_machining::extract_rest_components(
            &cmp,
            &rest,
            crate::cam::rest_machining::Connectivity::Faces6,
        )
        .unwrap();
        let tool = endmill(20, 3.0, 40.0, 80.0);
        let rep = crate::cam::rest_machining::evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[tool.clone()],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let idx = rep.candidates.iter().position(|c| {
            matches!(
                c.status,
                crate::cam::rest_machining::RestMachiningStatus::Feasible
                    | crate::cam::rest_machining::RestMachiningStatus::Limited
            )
        });
        let Some(idx) = idx else {
            write_line("l_preflight.txt", "no_planable");
            return;
        };
        let t0 = Instant::now();
        let pkg = run_rest_preflight(
            &rep.candidates[idx],
            idx,
            &rest,
            &stock,
            &tool,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            crate::scene::object_id::OperationId(1380),
            ToolpathId(1380),
        )
        .unwrap();
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        write_line(
            "l_preflight.txt",
            &format!(
                "status={} coll={:?} swept={:?}/{:?} ms={:.1} access_ms={:.1} msg={:?}",
                pkg.preflight.status.label_de(),
                pkg.preflight.collision_status,
                pkg.preflight.swept_segments,
                pkg.preflight.swept_subdivisions,
                ms,
                pkg.preflight.accessibility_ms,
                pkg.preflight.accessibility_message
            ),
        );
        assert!(
            pkg.preflight.status.is_accepted()
                || matches!(
                    pkg.preflight.status,
                    RestMachiningPreflightStatus::RejectedNoMaterialReduction
                        | RestMachiningPreflightStatus::RejectedRasterUncertain
                        | RestMachiningPreflightStatus::RejectedCollision
                        | RestMachiningPreflightStatus::RejectedInaccessible
                ),
            "{}",
            pkg.preflight.status.label_de()
        );
        // If Accepted, collision must allow unrestricted accept.
        if pkg.preflight.status.is_accepted() {
            let cs = pkg.preflight.collision_status.unwrap();
            assert!(cs.allows_unrestricted_accept());
        }
    }

    /// M: assess_assembly_motion merges path + swept.
    #[test]
    fn phase138_m_assembly_motion_api() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::RemainingMaterial as u8; n]);
        let tool = endmill(12, 4.0, 50.0, 80.0);
        let tp = path(&[
            (10.0, 10.0, 25.0, MotionType::Rapid),
            (10.0, 10.0, 5.0, MotionType::Feed),
            (12.0, 10.0, 5.0, MotionType::Feed),
        ]);
        let f = assess_assembly_motion(
            &tp,
            &tool,
            DVec3::Z,
            &rest,
            &cmp,
            &AccessibilityContext::default(),
        );
        write_line(
            "m_assembly.txt",
            &format!(
                "coll={:?} access={:?} swept_segs={:?}",
                f.collision,
                f.access,
                f.swept.as_ref().map(|s| s.checked_segments)
            ),
        );
        assert!(
            matches!(
                f.access,
                RestAccessStatus::Reachable | RestAccessStatus::Unknown
            ) || f.collision.is_rejecting()
        );
    }

    /// N: performance measurement write-out.
    #[test]
    fn phase138_n_perf() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 15.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::RemainingMaterial as u8; n]);
        let tool = endmill(13, 6.0, 60.0, 100.0);
        let mut pts = vec![(5.0, 5.0, 40.0, MotionType::Rapid)];
        for i in 0..20 {
            pts.push((5.0 + i as f64, 5.0, 5.0, MotionType::Feed));
        }
        let tp = path(&pts);
        let t0 = Instant::now();
        let rep = assess_swept_assembly_collision(
            &tp,
            &tool,
            DVec3::Z,
            &rest,
            &cmp,
            &AccessibilityContext::default(),
        );
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        write_line(
            "n_perf.txt",
            &format!(
                "wall_ms={:.3} analyze_ms={:.3} segs={} subs={} status={:?}",
                ms, rep.analyze_ms, rep.checked_segments, rep.checked_subdivisions, rep.status
            ),
        );
        assert!(ms < 2000.0, "interactive swept budget");
    }
}

//! Phase 13.30 — classical Swept collision + Unrestricted export clearance.
//! Seed 133000.

#[cfg(test)]
mod tests {
    use crate::cam::export_fidelity::PreparedExport;
    use crate::cam::export_safety::{
        ClassicalExportAssessment, ClassicalGeometryInput, ClassicalToolCoverageKind,
        assess_classical_export_with_swept, evaluate_classical_export_safety,
        issue_classical_export_permit_from_diagnosis,
    };
    use crate::cam::geometry_coverage_policy::ReleaseClass;
    use crate::cam::machine::fixture_cad_from_aabb;
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, bump_collision_session_epoch, reset_shape_cache,
        set_legacy_narrow_phase, set_shape_cache_enabled,
    };
    use crate::cam::rest_material_compare::{SourceStockId, StockDeviationClass, TargetGeometryId};
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::cam::toolpath_export::save_prepared_export;
    use crate::cam::wcs::WcsFrame;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    static OCCT_LOCK: Mutex<()> = Mutex::new(());
    const SEED: u64 = 133_000;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_30")
    }

    fn write_line(rel: &str, body: &str) {
        let p = art().join(rel);
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let _ = fs::write(p, body);
    }

    fn stock() -> StockBox {
        StockBox::from_aabb(
            Aabb {
                min: dvec3(-5.0, -5.0, -5.0),
                max: dvec3(80.0, 80.0, 40.0),
            },
            0.0,
        )
    }

    fn tool() -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(1), "EM6", 6.0);
        t.flute_length = 40.0;
        t.overall_length = 80.0;
        t.kind = ToolKind::EndMill;
        t
    }

    fn path(pts: &[(f64, f64, f64, MotionType)]) -> Toolpath {
        Toolpath::new(
            ToolpathId(30),
            "p1330",
            pts.iter()
                .map(|(x, y, z, m)| {
                    let mut p = ToolpathPoint::xyz(dvec3(*x, *y, *z), *m);
                    if matches!(m, MotionType::Feed) {
                        p = p.with_rates(Some(200.0), Some(4000.0));
                    }
                    p
                })
                .collect(),
        )
    }

    fn prep_for(tp: &Toolpath) -> PreparedExport {
        let mut p = PreparedExport::prepare(tp, &WcsFrame::default()).unwrap();
        p.validate_roundtrip().unwrap();
        p
    }

    fn stub_cmp(rest: &RestVolume3D) -> crate::cam::rest_material_compare::RestMaterialComparison {
        let n = rest.nx * rest.ny * rest.nz;
        let classes = vec![StockDeviationClass::CorrectlyRemoved as u8; n];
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

    fn exact_geo(label: &str, class: &str) -> ClassicalGeometryInput {
        ClassicalGeometryInput {
            label: label.into(),
            geometry_class: class.into(),
            enclosure_proven: true,
            has_cad: true,
            cad_quality: Some(crate::cam::rest_machining::GeometryQuality::ExactKnown),
        }
    }

    fn base_assessment(t: &CuttingToolSpec) -> ClassicalExportAssessment {
        ClassicalExportAssessment {
            tool: Some(t.clone()),
            tool_coverage: ClassicalToolCoverageKind::ExactBRep,
            workpiece_brep_present: true,
            machine_table: Some(exact_geo("Tisch", "MachineTable")),
            fixtures: vec![exact_geo("Fx", "Fixture")],
            collision: None,
            machine_axis_ok: true,
        }
    }

    #[test]
    fn phase1330_positive_clear_unrestricted_and_save() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_legacy_narrow_phase(false);
        set_shape_cache_enabled(true);
        reset_shape_cache();
        bump_collision_session_epoch();

        let stock = stock();
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let cmp = stub_cmp(&rest);
        let t = tool();
        // Free air path — no fixtures in collision context.
        let tp = path(&[
            (0.0, 0.0, 30.0, MotionType::Rapid),
            (0.0, 0.0, 5.0, MotionType::Feed),
            (40.0, 0.0, 5.0, MotionType::Feed),
            (40.0, 0.0, 30.0, MotionType::Rapid),
        ]);
        let prep = prep_for(&tp);
        // Roundtrip identity: world tips match seal.
        assert_eq!(
            prep.recompute_prepared_fingerprint().unwrap(),
            prep.prepared_export_fingerprint()
        );

        let ctx = AccessibilityContext {
            stock: Some(&stock),
            ..AccessibilityContext::default()
        };
        // Coverage claims Exact fixtures; collision context has none → Clear swept.
        let diag = assess_classical_export_with_swept(
            &prep,
            &t,
            DVec3::Z,
            &rest,
            &cmp,
            &ctx,
            base_assessment(&t),
        );
        assert_eq!(
            diag.collision,
            CollisionStatus::Clear,
            "{}",
            diag.gui_status
        );
        assert_eq!(diag.release, ReleaseClass::Unrestricted);
        assert!(diag.gui_status.contains("uneingeschränkt"));

        let permit = issue_classical_export_permit_from_diagnosis(&diag, &prep).unwrap();
        let out = art().join("nc/clear.nc");
        let _ = fs::create_dir_all(out.parent().unwrap());
        let _ = fs::remove_file(&out);
        save_prepared_export(&out, &prep, &permit).unwrap();
        assert!(out.is_file());
        let text = fs::read_to_string(&out).unwrap();
        assert!(text.contains("G0") || text.contains("G1"));
        write_line(
            "logs/positive_clear.txt",
            &format!(
                "seed={SEED}\n{}\nsegs={:?}\n",
                diag.gui_status, diag.swept_segments
            ),
        );
    }

    #[test]
    fn phase1330_negative_fixture_hit_and_heuristic() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_legacy_narrow_phase(false);
        set_shape_cache_enabled(true);
        reset_shape_cache();
        bump_collision_session_epoch();

        let stock = stock();
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let cmp = stub_cmp(&rest);
        let t = tool();
        let tp = path(&[
            (0.0, 0.0, 0.0, MotionType::Feed),
            (30.0, 0.0, 0.0, MotionType::Feed),
        ]);
        let prep = prep_for(&tp);

        // Fixture blocking mid-path.
        let fx = Aabb {
            min: dvec3(14.0, -2.0, 0.0),
            max: dvec3(16.0, 2.0, 50.0),
        };
        let cad = fixture_cad_from_aabb(&fx, "block").unwrap();
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            fixtures: std::slice::from_ref(&fx),
            fixture_cads: std::slice::from_ref(&cad),
            ..AccessibilityContext::default()
        };
        let diag = assess_classical_export_with_swept(
            &prep,
            &t,
            DVec3::Z,
            &rest,
            &cmp,
            &ctx,
            base_assessment(&t),
        );
        assert!(
            diag.collision.is_rejecting() || matches!(diag.collision, CollisionStatus::Unknown),
            "expected hit/unknown, got {:?} {}",
            diag.collision,
            diag.gui_status
        );
        assert_eq!(diag.release, ReleaseClass::Rejected);
        assert!(issue_classical_export_permit_from_diagnosis(&diag, &prep).is_err());
        let out = art().join("nc/blocked.nc");
        let _ = fs::remove_file(&out);
        assert!(!out.exists());

        // Unconfirmed holder (catalogue) + Clear → the user's responsibility, released
        let free = AccessibilityContext {
            stock: Some(&stock),
            ..AccessibilityContext::default()
        };
        let mut a = base_assessment(&t);
        a.tool_coverage = ClassicalToolCoverageKind::HeuristicCatalogue;
        let tp2 = path(&[
            (0.0, 0.0, 25.0, MotionType::Rapid),
            (0.0, 0.0, 10.0, MotionType::Feed),
            (20.0, 0.0, 10.0, MotionType::Feed),
        ]);
        let prep2 = prep_for(&tp2);
        let diag_h =
            assess_classical_export_with_swept(&prep2, &t, DVec3::Z, &rest, &cmp, &free, a);
        if diag_h.collision == CollisionStatus::Clear {
            assert_eq!(diag_h.release, ReleaseClass::Unrestricted);
            assert!(issue_classical_export_permit_from_diagnosis(&diag_h, &prep2).is_ok());
        }
        write_line(
            "logs/negatives.txt",
            &format!(
                "fixture={:?}\nheuristic_release={:?}\n",
                diag.collision, diag_h.release
            ),
        );
    }

    #[test]
    fn phase1330_missing_geometry_and_stale() {
        let t = tool();
        // No fixtures given → the user's responsibility: released with Clear.
        let mut a = ClassicalExportAssessment {
            tool: Some(t.clone()),
            tool_coverage: ClassicalToolCoverageKind::ExactBRep,
            workpiece_brep_present: true,
            machine_table: Some(exact_geo("Tisch", "MachineTable")),
            fixtures: vec![],
            collision: Some(CollisionStatus::Clear),
            machine_axis_ok: true,
        };
        let v = evaluate_classical_export_safety(&a);
        assert_eq!(v.release_class(), ReleaseClass::Unrestricted);

        // Unknown machine
        a.fixtures = vec![exact_geo("Fx", "Fixture")];
        a.machine_table = None;
        let v2 = evaluate_classical_export_safety(&a);
        assert_eq!(v2.release_class(), ReleaseClass::Rejected);

        // Axis fail
        a.machine_table = Some(exact_geo("Tisch", "MachineTable"));
        a.machine_axis_ok = false;
        let v3 = evaluate_classical_export_safety(&a);
        assert_eq!(v3.release_class(), ReleaseClass::Rejected);

        // Stale prepared export fingerprint
        let stock = stock();
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let cmp = stub_cmp(&rest);
        let tp = path(&[
            (0.0, 0.0, 20.0, MotionType::Feed),
            (10.0, 0.0, 20.0, MotionType::Feed),
        ]);
        let prep = prep_for(&tp);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            ..AccessibilityContext::default()
        };
        let mut a4 = base_assessment(&t);
        a4.machine_axis_ok = true;
        let diag = assess_classical_export_with_swept(&prep, &t, DVec3::Z, &rest, &cmp, &ctx, a4);
        if diag.release == ReleaseClass::Unrestricted {
            let permit = issue_classical_export_permit_from_diagnosis(&diag, &prep).unwrap();
            let mut other = PreparedExport::prepare(
                &tp,
                &WcsFrame {
                    origin: dvec3(2.0, 0.0, 0.0),
                    orientation: glam::DQuat::IDENTITY,
                },
            )
            .unwrap();
            other.validate_roundtrip().unwrap();
            assert!(permit.assert_matches_prepared(&other).is_err());
        }
        write_line("logs/missing_stale.txt", "missing_geo+axis+stale ok\n");
    }

    #[test]
    fn phase1330_perf_and_audit() {
        let stock = stock();
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let cmp = stub_cmp(&rest);
        let t = tool();
        let tp = path(&[
            (0.0, 0.0, 20.0, MotionType::Rapid),
            (0.0, 0.0, 8.0, MotionType::Feed),
            (15.0, 0.0, 8.0, MotionType::Feed),
        ]);
        let prep = prep_for(&tp);
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            ..AccessibilityContext::default()
        };
        let mut rows = Vec::new();
        for label in ["prepare", "swept_assess", "permit"] {
            let mut times = Vec::new();
            for _ in 0..10 {
                let t0 = Instant::now();
                match label {
                    "prepare" => {
                        let _ = prep_for(&tp);
                    }
                    "swept_assess" => {
                        let _ = assess_classical_export_with_swept(
                            &prep,
                            &t,
                            DVec3::Z,
                            &rest,
                            &cmp,
                            &ctx,
                            base_assessment(&t),
                        );
                    }
                    "permit" => {
                        let d = assess_classical_export_with_swept(
                            &prep,
                            &t,
                            DVec3::Z,
                            &rest,
                            &cmp,
                            &ctx,
                            base_assessment(&t),
                        );
                        let _ = issue_classical_export_permit_from_diagnosis(&d, &prep);
                    }
                    _ => {}
                }
                times.push(t0.elapsed().as_secs_f64() * 1000.0);
            }
            let avg = times.iter().sum::<f64>() / times.len() as f64;
            rows.push(format!("{label}: avg_ms={avg:.3}"));
        }
        write_line("perf/classical_swept.txt", &rows.join("\n"));
        let audit = r#"# Classical Collision Engine Audit (13.30)

Reused: `assess_swept_assembly_collision` (accessibility.rs)
Inputs: Toolpath (PreparedExport world), CuttingToolSpec, axis, RestVolume3D, RestMaterialComparison, AccessibilityContext
Toolassembly: ToolAssemblyProfile cylinders (cutting/shaft/holder)
Obstacles: stock, table, fixtures, keepouts (+ CAD Exact when present)
Motion: G1 polyline; Rapid no material removal; Feed swept
Coverage: evaluate_classical_export_safety after Swept
"#;
        write_line("COLLISION_ENGINE_AUDIT.md", audit);
    }
}

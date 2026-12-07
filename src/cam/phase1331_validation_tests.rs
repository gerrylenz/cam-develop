//! Phase 13.31 — CAD tool assembly coverage + stock fail-closed.
//! Seed 133100.

#[cfg(test)]
mod tests {
    use crate::cam::export_fidelity::PreparedExport;
    use crate::cam::export_safety::{
        ClassicalExportAssessment, ClassicalGeometryInput, ClassicalToolCoverageKind,
        assess_classical_export_with_swept, evaluate_classical_export_safety,
        issue_classical_export_permit_from_diagnosis,
    };
    use crate::cam::geometry_coverage_policy::{
        CoveragePolicyClass, ReleaseClass, evaluate_coverage_policy, tool_assembly_coverage_entry,
    };
    use crate::cam::job_identity::{GeometryCoverage, hash_cutting_tool_digest};
    use crate::cam::machine::fixture_cad_from_aabb;
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, ToolAssemblyProfile,
        assess_swept_assembly_collision, bump_collision_session_epoch, reset_shape_cache,
        set_legacy_narrow_phase, set_shape_cache_enabled,
    };
    use crate::cam::rest_material_compare::{SourceStockId, StockDeviationClass, TargetGeometryId};
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::tool_assembly_cad::{
        ToolAssemblyCadKind, assemble_tool_cad, attach_verified_cad_cylinder_assembly,
        materialize_cylinder_component, tool_assembly_cad_cache_dir, validate_tip_axis,
    };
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
    const SEED: u64 = 133_100;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_31")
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

    fn catalogue_tool() -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(1), "EM6", 6.0);
        t.flute_length = 40.0;
        t.overall_length = 80.0;
        t.kind = ToolKind::EndMill;
        t
    }

    fn cad_tool() -> CuttingToolSpec {
        // Caller must hold OCCT_LOCK (Mutex is not reentrant).
        let dir = tool_assembly_cad_cache_dir().join("tests");
        let mut t = catalogue_tool();
        attach_verified_cad_cylinder_assembly(&mut t, &dir).expect("CAD assembly");
        t
    }

    fn path(pts: &[(f64, f64, f64, MotionType)]) -> Toolpath {
        Toolpath::new(
            ToolpathId(31),
            "p1331",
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

    fn clear_path() -> Toolpath {
        path(&[
            (10.0, 10.0, 50.0, MotionType::Rapid),
            (10.0, 10.0, 35.0, MotionType::Rapid),
            (40.0, 10.0, 35.0, MotionType::Feed),
            (40.0, 40.0, 35.0, MotionType::Feed),
        ])
    }

    fn exact_machine_assessment(tool: CuttingToolSpec) -> ClassicalExportAssessment {
        ClassicalExportAssessment {
            tool: Some(tool),
            tool_coverage: ClassicalToolCoverageKind::ExactBRep,
            workpiece_brep_present: true,
            machine_table: Some(ClassicalGeometryInput {
                label: "Maschinentisch".into(),
                geometry_class: "MachineTable".into(),
                enclosure_proven: true,
                has_cad: true,
                cad_quality: Some(crate::cam::rest_machining::GeometryQuality::ExactKnown),
            }),
            fixtures: vec![ClassicalGeometryInput {
                label: "Fixture-0".into(),
                geometry_class: "Fixture".into(),
                enclosure_proven: true,
                has_cad: true,
                cad_quality: Some(crate::cam::rest_machining::GeometryQuality::ExactKnown),
            }],
            collision: None,
            machine_axis_ok: true,
        }
    }

    #[test]
    fn phase1331_positive_exact_cad_clear_unrestricted() {
        let _g = OCCT_LOCK.lock().unwrap();
        bump_collision_session_epoch();
        reset_shape_cache();
        set_shape_cache_enabled(true);
        set_legacy_narrow_phase(false);

        let tool = cad_tool();
        let entry = tool_assembly_coverage_entry(&tool);
        assert_eq!(entry.policy_class, CoveragePolicyClass::ExactBRep);
        assert_eq!(entry.coverage, GeometryCoverage::ExactBrepContent);

        let stock = stock();
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let cmp = stub_cmp(&rest);
        let fx = Aabb {
            min: dvec3(200.0, 200.0, -2.0),
            max: dvec3(220.0, 220.0, 20.0),
        };
        let cad = fixture_cad_from_aabb(&fx, "far").unwrap();
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            stock_required: true,
            fixtures: std::slice::from_ref(&fx),
            fixture_cads: std::slice::from_ref(&cad),
            sample_count: 32,
            ..AccessibilityContext::default()
        };
        let tp = clear_path();
        let prep = prep_for(&tp);
        let t0 = Instant::now();
        let diag = assess_classical_export_with_swept(
            &prep,
            &tool,
            DVec3::Z,
            &rest,
            &cmp,
            &ctx,
            exact_machine_assessment(tool.clone()),
        );
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(
            diag.collision,
            CollisionStatus::Clear,
            "{}",
            diag.gui_status
        );
        assert_eq!(diag.release, ReleaseClass::Unrestricted);

        let permit = issue_classical_export_permit_from_diagnosis(&diag, &prep).unwrap();
        let out = art().join("exports/exact_cad_clear.nc");
        if let Some(p) = out.parent() {
            let _ = fs::create_dir_all(p);
        }
        save_prepared_export(&out, &prep, &permit).unwrap();
        assert!(out.is_file());

        write_line(
            "perf/positive_exact.txt",
            &format!(
                "seed={SEED}\nassess_ms={ms:.3}\nrelease={:?}\n",
                diag.release
            ),
        );
    }

    #[test]
    fn phase1331_negative_missing_stock_and_components() {
        let _g = OCCT_LOCK.lock().unwrap();
        bump_collision_session_epoch();
        reset_shape_cache();

        // Missing stock → Unknown, no permit.
        let tool = cad_tool();
        let stock = stock();
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let cmp = stub_cmp(&rest);
        let tp = clear_path();
        let prep = prep_for(&tp);
        let ctx_no_stock = AccessibilityContext {
            stock: None,
            stock_required: true,
            sample_count: 16,
            ..AccessibilityContext::default()
        };
        let diag = assess_classical_export_with_swept(
            &prep,
            &tool,
            DVec3::Z,
            &rest,
            &cmp,
            &ctx_no_stock,
            exact_machine_assessment(tool.clone()),
        );
        assert_eq!(diag.collision, CollisionStatus::Unknown);
        assert_ne!(diag.release, ReleaseClass::Unrestricted);
        assert!(issue_classical_export_permit_from_diagnosis(&diag, &prep).is_err());

        // Missing holder CAD → PartialCoverage (not Exact).
        let dir = tool_assembly_cad_cache_dir().join("partial");
        let cutting = materialize_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Cutting,
            "cut_only",
            0.0,
            20.0,
            3.0,
            1,
        )
        .unwrap();
        let shaft = materialize_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Shaft,
            "shaft_only",
            20.0,
            40.0,
            4.0,
            1,
        )
        .unwrap();
        let asm = assemble_tool_cad(vec![cutting, shaft], false).unwrap();
        let mut partial = catalogue_tool();
        partial.assembly_cad = Some(asm);
        let e = tool_assembly_coverage_entry(&partial);
        assert_eq!(e.coverage, GeometryCoverage::PartialCoverage);
        assert_ne!(e.policy_class, CoveragePolicyClass::ExactBRep);

        // Invalid axis → error.
        assert!(validate_tip_axis(dvec3(1.0, 0.0, 0.0), 1e-6).is_err());

        // Catalogue remains heuristic (no silent upgrade).
        let cat = catalogue_tool();
        let ce = tool_assembly_coverage_entry(&cat);
        assert_eq!(ce.coverage, GeometryCoverage::HeuristicToolAssembly);
        assert_eq!(ce.policy_class, CoveragePolicyClass::HeuristicApproximation);

        write_line(
            "negatives/stock_partial.txt",
            "missing_stock=Unknown\nmissing_holder=PartialCoverage\ncatalogue=Heuristic\n",
        );
    }

    #[test]
    fn phase1331_fingerprint_stale_and_transform() {
        let _g = OCCT_LOCK.lock().unwrap();
        let mut a = cad_tool();
        let d0 = hash_cutting_tool_digest(&a).unwrap();
        // Transform bump → new digest.
        if let Some(asm) = a.assembly_cad.as_mut() {
            asm.components[2].transform_version += 1;
            asm.components[2].tip_origin = dvec3(0.0, 0.0, 0.5);
            asm.assembly_digest =
                crate::cam::tool_assembly_cad::digest_tool_assembly_cad(asm).unwrap();
        }
        let d1 = hash_cutting_tool_digest(&a).unwrap();
        assert_ne!(d0, d1, "transform change must stale tool digest");

        // Component swap (drop holder) → not Exact + digest change.
        let dir = tool_assembly_cad_cache_dir().join("stale");
        let cutting = materialize_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Cutting,
            "c2",
            0.0,
            20.0,
            3.0,
            2,
        )
        .unwrap();
        let shaft = materialize_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Shaft,
            "s2",
            20.0,
            40.0,
            4.0,
            2,
        )
        .unwrap();
        a.assembly_cad = Some(assemble_tool_cad(vec![cutting, shaft], false).unwrap());
        let d2 = hash_cutting_tool_digest(&a).unwrap();
        assert_ne!(d1, d2);

        // Profile from CAD uses enclosing cylinders.
        let p = ToolAssemblyProfile::from_tool(&cad_tool());
        assert!(p.holder_geometry_known);
        assert!(p.shaft_radius_mm.is_some());

        write_line(
            "stale/fingerprint.txt",
            &format!(
                "d0={}\nd1={}\nd2={}\n",
                d0.to_hex(),
                d1.to_hex(),
                d2.to_hex()
            ),
        );
    }

    #[test]
    fn phase1331_holder_collision_and_audit() {
        let _g = OCCT_LOCK.lock().unwrap();
        bump_collision_session_epoch();
        reset_shape_cache();
        set_shape_cache_enabled(true);
        set_legacy_narrow_phase(false);

        let tool = cad_tool();
        let stock = stock();
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let cmp = stub_cmp(&rest);
        // Fixture high enough to hit holder stack.
        let profile = ToolAssemblyProfile::from_tool(&tool);
        let holder_z0 = profile.flute_length_mm
            + profile.neck_length_mm.unwrap_or(0.0)
            + profile.shaft_length_mm.unwrap_or(0.0);
        let fx = Aabb {
            min: dvec3(5.0, 5.0, holder_z0 + 5.0),
            max: dvec3(15.0, 15.0, holder_z0 + 40.0),
        };
        let cad = fixture_cad_from_aabb(&fx, "holder_hit").unwrap();
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            stock_required: true,
            fixtures: std::slice::from_ref(&fx),
            fixture_cads: std::slice::from_ref(&cad),
            sample_count: 48,
            ..AccessibilityContext::default()
        };
        let tp = path(&[
            (10.0, 10.0, 80.0, MotionType::Rapid),
            (10.0, 10.0, 0.0, MotionType::Feed),
        ]);
        let prep = prep_for(&tp);
        let world = prep.world_toolpath();
        let swept = assess_swept_assembly_collision(world, &tool, DVec3::Z, &rest, &cmp, &ctx);
        assert!(
            swept.status.is_rejecting() || swept.status == CollisionStatus::Unknown,
            "expected holder/fixture reject, got {:?}",
            swept.status
        );
        let mut assessment = exact_machine_assessment(tool.clone());
        assessment.collision = Some(swept.status);
        let verdict = evaluate_classical_export_safety(&assessment);
        assert_ne!(verdict.release_class(), ReleaseClass::Unrestricted);

        // Coverage policy does not upgrade after Clear on heuristic.
        let cat = catalogue_tool();
        let v = evaluate_coverage_policy(
            vec![tool_assembly_coverage_entry(&cat)],
            CollisionStatus::Clear,
        );
        assert_eq!(v.release_class(), ReleaseClass::AcceptedLimitedCoverage);

        let audit = format!(
            "Phase 13.31 ToolAssembly audit\n\
             Schneide: CAD cylinder BREP / tip frame / ExactBRep when present\n\
             Schaft: CAD cylinder BREP / tip frame / ExactBRep when present\n\
             Halter: CAD cylinder or STEP BREP / tip frame / Exact or Conservative\n\
             Aufnahme: optional ToolHolder / non-cutting / Partial if required&missing\n\
             Engine: assess_swept_assembly_collision + ToolAssemblyProfile from CAD\n\
             Stock fail-closed: stock_required && stock=None → Unknown\n\
             Fingerprint: BLAKE3 hash_cutting_tool_digest includes assembly_digest\n\
             seed={SEED}\n"
        );
        write_line("audit/tool_assembly.txt", &audit);
        write_line(
            "perf/holder_hit.txt",
            &format!(
                "swept_ms={:.3}\nstatus={:?}\n",
                swept.analyze_ms, swept.status
            ),
        );
    }
}

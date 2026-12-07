//! Phase 13.36 — coverage provenance + productive export API hardening.
//! Seed 133600.

#[cfg(test)]
mod tests {
    use crate::cam::export_fidelity::{
        PreparedExport, compare_export_roundtrip, export_text_has_forbidden_motion,
        parse_cam_develop_export,
    };
    use crate::cam::export_safety::{
        ClassicalExportAssessment, ClassicalGeometryInput, ClassicalToolCoverageKind,
        assess_classical_export_with_swept, evaluate_classical_export_safety,
        issue_classical_export_permit_from_diagnosis,
    };
    use crate::cam::geometry_coverage_policy::{
        CoveragePolicyClass, ReleaseClass, evaluate_coverage_policy, tool_assembly_coverage_entry,
    };
    use crate::cam::job_identity::hash_cutting_tool_digest;
    use crate::cam::machine::fixture_cad_from_aabb;
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, GeometryQuality, bump_collision_session_epoch,
        reset_shape_cache, set_legacy_narrow_phase, set_shape_cache_enabled,
    };
    use crate::cam::rest_material_compare::{SourceStockId, StockDeviationClass, TargetGeometryId};
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::tool_assembly_cad::{
        CheckedCollisionGeometry, ENCLOSURE_ALGO_VERSION, GeometryProvenance, ToolAssemblyCadKind,
        assemble_tool_cad, attach_exact_cylinder_assembly, attach_verified_cad_cylinder_assembly,
        bind_brep_certified_envelope, digest_tool_assembly_cad,
        materialize_box_component_conservative, materialize_cylinder_component,
        materialize_verified_cad_cylinder_component, tool_assembly_cad_cache_dir,
        verify_component_certificate,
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

    static OCCT_LOCK: Mutex<()> = Mutex::new(());
    const SEED: u64 = 133_600;

    fn occt_guard() -> std::sync::MutexGuard<'static, ()> {
        OCCT_LOCK
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_36")
    }

    fn write_line(rel: &str, body: &str) {
        let p = art().join(rel);
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let _ = fs::write(p, body);
    }

    fn append_line(rel: &str, body: &str) {
        let p = art().join(rel);
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        use std::io::Write;
        let mut f = fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(p)
            .unwrap();
        let _ = writeln!(f, "{body}");
    }

    fn stock() -> StockBox {
        StockBox::from_aabb(
            Aabb {
                min: dvec3(-5.0, -5.0, -5.0),
                max: dvec3(100.0, 100.0, 40.0),
            },
            0.0,
        )
    }

    fn catalogue_tool() -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(36), "EM6", 6.0);
        t.flute_length = 40.0;
        t.overall_length = 80.0;
        t.kind = ToolKind::EndMill;
        t
    }

    fn path(pts: &[(f64, f64, f64, MotionType)]) -> Toolpath {
        Toolpath::new(
            ToolpathId(3601),
            "p1336",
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

    fn clear_path() -> Toolpath {
        path(&[
            (10.0, 10.0, 50.0, MotionType::Rapid),
            (10.0, 10.0, 35.0, MotionType::Rapid),
            (40.0, 10.0, 35.0, MotionType::Feed),
            (40.0, 40.0, 35.0, MotionType::Feed),
        ])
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
            cad_quality: Some(GeometryQuality::ExactKnown),
        }
    }

    fn exact_machine(tool: CuttingToolSpec) -> ClassicalExportAssessment {
        ClassicalExportAssessment {
            tool: Some(tool),
            tool_coverage: ClassicalToolCoverageKind::ExactBRep,
            workpiece_brep_present: true,
            machine_table: Some(exact_geo("Tisch", "MachineTable")),
            fixtures: vec![exact_geo("Fx", "Fixture")],
            collision: None,
            machine_axis_ok: true,
        }
    }

    #[test]
    fn phase1336_audit_and_api_hardening() {
        let _g = occt_guard();
        assert_eq!(ENCLOSURE_ALGO_VERSION, 4);

        write_line(
            "audit/export_writers.txt",
            "seed=133600\n\
             PRODUCTIVE:\n\
             - save_prepared_export(path, PreparedExport, ExportSafetyPermit)\n\
               callers: ui/toolbar.rs export_toolpath; app/application.rs Rest demos\n\
               gate: require_gcode_export + assert_matches_prepared BEFORE write_gcode_atomic\n\
             \n\
             TEST-ONLY (cfg(test)):\n\
             - save_toolpath_file* — permit only, no PreparedExport bind; not in release API\n\
             - save_prepared_export_diagnostic_unchecked\n\
             \n\
             NON-WRITING:\n\
             - format_toolpath_gcode* / format_prepared_export / PreparedExport::format_gcode\n\
             \n\
             DIALOG ONLY (path picker, not writer):\n\
             - ui/dialogs::save_toolpath_file() → Option<PathBuf>\n",
        );
        write_line(
            "audit/permit_binding.txt",
            "issue_classical_export_permit / issue_classical_export_permit_from_diagnosis\n\
             issue_rest_export_permit\n\
             ExportSafetyPermit.assert_matches_prepared binds toolpath_id + prepared_export_fp + seal\n\
             Stale/mismatched prep → Err before any file write\n\
             Limited/Rejected → require_gcode_export fails\n\
             save_toolpath_file* removed from productive pub API (cfg(test) only, Phase 13.36)\n",
        );
        write_line(
            "audit/coverage_provenance.txt",
            "GeometryProvenance:\n\
             CatalogueSynthetic → HeuristicApproximation (never ExactBRep)\n\
             VerifiedCadSolid + ExactIdenticalCylinder → ExactBRep\n\
             CertifiedConservativeCad → ConservativeEnvelope\n\
             UnprovenSource → Unknown/Unsupported\n\
             Mix with any CatalogueSynthetic → HeuristicApproximation\n\
             Swept checks ToolAssemblyProfile enclosing cylinders derived from components\n",
        );

        // cfg(test) helpers still callable from tests
        let tp = clear_path();
        let prep = prep_for(&tp);
        let limited = evaluate_coverage_policy(
            vec![tool_assembly_coverage_entry(&catalogue_tool())],
            CollisionStatus::Clear,
        );
        let fake = crate::cam::export_safety::ExportSafetyPermit {
            release: ReleaseClass::AcceptedLimitedCoverage,
            source: crate::cam::export_safety::ExportSafetySource::ClassicalAssessment,
            coverage_digest: limited.digest,
            assessment: limited.assessment,
            collision_status: CollisionStatus::Clear,
            toolpath_id: Some(prep.path_id()),
            prepared_export_fp: Some(prep.prepared_export_fingerprint()),
            notes: vec![],
        };
        let out = art().join("exports/must_not_write.nc");
        let _ = fs::remove_file(&out);
        let err = crate::cam::toolpath_export::save_toolpath_file(&out, &tp, &fake).unwrap_err();
        assert!(!out.exists(), "{err}");
        append_line(
            "audit/export_writers.txt",
            &format!("test_only_save_toolpath_limited_blocked={err}"),
        );
    }

    #[test]
    fn phase1336_coverage_matrix_corrected() {
        let _g = occt_guard();
        let dir = tool_assembly_cad_cache_dir().join("p1336_cov");
        write_line(
            "coverage/tool_matrix_corrected.txt",
            &format!("seed={SEED}\n"),
        );
        write_line("coverage/provenance_cases.txt", &format!("seed={SEED}\n"));

        // Catalogue stack → Heuristic
        let mut cat_stack = catalogue_tool();
        attach_exact_cylinder_assembly(&mut cat_stack, &dir.join("cat")).unwrap();
        let e_cat = tool_assembly_coverage_entry(&cat_stack);
        assert_eq!(
            e_cat.policy_class,
            CoveragePolicyClass::HeuristicApproximation
        );
        assert_eq!(
            cat_stack.assembly_cad.as_ref().unwrap().components[0].geometry_provenance,
            GeometryProvenance::CatalogueSynthetic
        );
        append_line(
            "coverage/tool_matrix_corrected.txt",
            &format!(
                "catalogue_stack|{:?}|{:?}",
                e_cat.coverage, e_cat.policy_class
            ),
        );

        // CAD cut/shaft (verified) + catalogue holder → Heuristic (13.35 config 2 corrected)
        let cutting = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Cutting,
            "c",
            0.0,
            40.0,
            3.0,
            1,
        )
        .unwrap();
        let shaft = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Shaft,
            "s",
            40.0,
            56.0,
            3.5,
            1,
        )
        .unwrap();
        let holder_cat = materialize_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Holder,
            "h_cat",
            56.0,
            80.0,
            5.4,
            1,
        )
        .unwrap();
        assert_eq!(
            holder_cat.geometry_provenance,
            GeometryProvenance::CatalogueSynthetic
        );
        let mut mix = catalogue_tool();
        mix.assembly_cad = Some(
            assemble_tool_cad(vec![cutting.clone(), shaft.clone(), holder_cat], false).unwrap(),
        );
        let e_mix = tool_assembly_coverage_entry(&mix);
        assert_eq!(
            e_mix.policy_class,
            CoveragePolicyClass::HeuristicApproximation
        );
        append_line(
            "coverage/tool_matrix_corrected.txt",
            &format!(
                "cad_cut_shaft_catalogue_holder|{:?}|{:?}",
                e_mix.coverage, e_mix.policy_class
            ),
        );
        append_line(
            "coverage/provenance_cases.txt",
            "cad_cut_shaft_catalogue_holder → HeuristicApproximation (catalogue holder dims)",
        );

        // Verified CAD holder stack → ExactBRep
        let mut ver = catalogue_tool();
        attach_verified_cad_cylinder_assembly(&mut ver, &dir.join("ver")).unwrap();
        let e_ver = tool_assembly_coverage_entry(&ver);
        assert_eq!(e_ver.policy_class, CoveragePolicyClass::ExactBRep);
        append_line(
            "coverage/tool_matrix_corrected.txt",
            &format!(
                "verified_cad_stack|{:?}|{:?}",
                e_ver.coverage, e_ver.policy_class
            ),
        );
        append_line(
            "coverage/provenance_cases.txt",
            "verified_cad_stack → ExactBRep (VerifiedCadSolid + ExactIdenticalCylinder)",
        );

        // Verified cut/shaft + certified box holder → Conservative
        let holder_box = materialize_box_component_conservative(
            &dir,
            ToolAssemblyCadKind::Holder,
            "h_box",
            dvec3(-6.0, -6.0, 56.0),
            dvec3(6.0, 6.0, 80.0),
            56.0,
            80.0,
            9.0,
            1,
        )
        .unwrap();
        assert_eq!(
            holder_box.checked_geometry,
            CheckedCollisionGeometry::ConservativeEnclosingCylinder
        );
        let mut cons = catalogue_tool();
        cons.assembly_cad =
            Some(assemble_tool_cad(vec![cutting, shaft, holder_box], false).unwrap());
        let e_cons = tool_assembly_coverage_entry(&cons);
        assert_eq!(
            e_cons.policy_class,
            CoveragePolicyClass::ConservativeEnvelope
        );
        append_line(
            "coverage/tool_matrix_corrected.txt",
            &format!(
                "verified_plus_box_holder|{:?}|{:?}",
                e_cons.coverage, e_cons.policy_class
            ),
        );

        // Pure catalogue tool (no assembly) → Heuristic
        let e0 = tool_assembly_coverage_entry(&catalogue_tool());
        assert_eq!(e0.policy_class, CoveragePolicyClass::HeuristicApproximation);

        // Clear + heuristic → Limited never Unrestricted
        let v = evaluate_coverage_policy(vec![e_mix], CollisionStatus::Clear);
        assert_eq!(v.release_class(), ReleaseClass::AcceptedLimitedCoverage);
        append_line(
            "coverage/provenance_cases.txt",
            &format!("heuristic_clear_release={:?}", v.release_class()),
        );
    }

    #[test]
    fn phase1336_adversarial_permit_and_stale() {
        let _g = occt_guard();
        bump_collision_session_epoch();
        reset_shape_cache();
        set_shape_cache_enabled(true);
        set_legacy_narrow_phase(false);

        let dir = tool_assembly_cad_cache_dir().join("p1336_adv");
        let mut tool = catalogue_tool();
        attach_verified_cad_cylinder_assembly(&mut tool, &dir).unwrap();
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
        let tp_a = clear_path();
        let prep_a = prep_for(&tp_a);
        let diag = assess_classical_export_with_swept(
            &prep_a,
            &tool,
            DVec3::Z,
            &rest,
            &cmp,
            &ctx,
            exact_machine(tool.clone()),
        );
        assert_eq!(diag.release, ReleaseClass::Unrestricted);
        let permit = issue_classical_export_permit_from_diagnosis(&diag, &prep_a).unwrap();

        // Permit A vs PreparedExport B (mutated path)
        let mut tp_b = clear_path();
        tp_b.points[2].position.x += 1.0;
        let prep_b = prep_for(&tp_b);
        assert!(permit.assert_matches_prepared(&prep_b).is_err());
        let out_b = art().join("exports/reject_mismatch.nc");
        let _ = fs::write(&out_b, b"SENTINEL_DO_NOT_TOUCH");
        let err = save_prepared_export(&out_b, &prep_b, &permit).unwrap_err();
        let after = fs::read(&out_b).unwrap();
        assert_eq!(
            after, b"SENTINEL_DO_NOT_TOUCH",
            "target unchanged on reject: {err}"
        );
        append_line(
            "stale/attacks.txt",
            &format!("permit_a_prep_b_reject={err}"),
        );

        // WCS change → new prep fingerprint
        let mut prep_wcs = PreparedExport::prepare(
            &tp_a,
            &WcsFrame {
                origin: dvec3(1.0, 0.0, 0.0),
                orientation: glam::DQuat::IDENTITY,
            },
        )
        .unwrap();
        prep_wcs.validate_roundtrip().unwrap();
        assert!(permit.assert_matches_prepared(&prep_wcs).is_err());

        // Successful write + independent parse
        let out_ok = art().join("exports/ok_facing.nc");
        if let Some(p) = out_ok.parent() {
            let _ = fs::create_dir_all(p);
        }
        save_prepared_export(&out_ok, &prep_a, &permit).unwrap();
        let text = fs::read_to_string(&out_ok).unwrap();
        assert!(export_text_has_forbidden_motion(&text).is_empty());
        let parsed = parse_cam_develop_export(&text).unwrap();
        let ref_tp = Toolpath::new(
            prep_a.path_id(),
            prep_a.name(),
            prep_a.wcs_points().to_vec(),
        );
        compare_export_roundtrip(&ref_tp, &parsed).unwrap();

        // CAD replaced at path → verify fails; digest changes
        let c0 = tool.assembly_cad.as_ref().unwrap().components[0].clone();
        assert!(crate::cad::occt_cyl::write_cylinder_solid_brep(
            &c0.brep_path,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            c0.enclosing_radius_mm + 1.5,
            (c0.enclosing_z1_mm - c0.enclosing_z0_mm).max(1.0),
        ));
        assert!(verify_component_certificate(&c0).is_err());
        append_line("stale/attacks.txt", "cad_replaced_same_path=verify_err");

        // Enclosure / certificate field mutation → digest change
        let d0 = hash_cutting_tool_digest(&tool).unwrap();
        let mut tool2 = tool.clone();
        if let Some(asm) = tool2.assembly_cad.as_mut() {
            asm.components[2].enclosing_radius_mm += 0.25;
            asm.assembly_digest = digest_tool_assembly_cad(asm).unwrap();
        }
        assert_ne!(d0, hash_cutting_tool_digest(&tool2).unwrap());
        append_line("stale/attacks.txt", "enclosure_radius_digest_changed=yes");

        // Missing CAD component with catalogue still present → Heuristic catalogue tool
        let e = tool_assembly_coverage_entry(&catalogue_tool());
        assert_eq!(e.policy_class, CoveragePolicyClass::HeuristicApproximation);

        // GUI protocol
        let lines = tool.assembly_cad.as_ref().unwrap().gui_lines();
        write_line(
            "gui/protocol.txt",
            &format!(
                "seed={SEED}\npositive_release={:?}\ngui0={}\nreject_sentinel_unchanged=yes\n",
                diag.release,
                lines.first().cloned().unwrap_or_default()
            ),
        );

        // Rejected collision → no Unrestricted / no permit
        let hit = evaluate_classical_export_safety(&ClassicalExportAssessment {
            tool: Some(tool.clone()),
            tool_coverage: ClassicalToolCoverageKind::ExactBRep,
            workpiece_brep_present: true,
            machine_table: Some(exact_geo("Tisch", "MachineTable")),
            fixtures: vec![exact_geo("Fx", "Fixture")],
            collision: Some(CollisionStatus::HolderCollision),
            machine_axis_ok: true,
        });
        assert_eq!(hit.release_class(), ReleaseClass::Rejected);
        assert!(
            crate::cam::export_safety::issue_classical_export_permit(&hit, Some(&prep_a)).is_err()
        );
    }

    #[test]
    fn phase1336_bind_certified_larger_smaller_catalogue() {
        let _g = occt_guard();
        let dir = tool_assembly_cad_cache_dir().join("p1336_size");
        let _ = fs::create_dir_all(&dir);
        // Larger actual box than a tiny catalogue-style claim → Unproven under-claim
        let boxp = crate::cam::rest_machining::brep_collision::materialize_aabb_box_brep(
            &dir,
            "big",
            dvec3(-8.0, -8.0, 56.0),
            dvec3(8.0, 8.0, 80.0),
        )
        .expect("box BREP");
        let under = crate::cam::tool_assembly_cad::bind_brep_with_enclosing_cylinder(
            &boxp,
            ToolAssemblyCadKind::Holder,
            DVec3::ZERO,
            DVec3::Z,
            56.0,
            80.0,
            2.0,
            None,
            1,
            1,
            false,
        )
        .unwrap();
        assert_eq!(under.checked_geometry, CheckedCollisionGeometry::Unproven);
        // Certified envelope for same solid → Conservative
        let ok = bind_brep_certified_envelope(
            &boxp,
            ToolAssemblyCadKind::Holder,
            DVec3::ZERO,
            DVec3::Z,
            None,
            1,
            1,
        )
        .unwrap();
        assert_eq!(
            ok.checked_geometry,
            CheckedCollisionGeometry::ConservativeEnclosingCylinder
        );
        assert!(ok.enclosing_radius_mm > 2.0);
        append_line(
            "coverage/provenance_cases.txt",
            &format!(
                "under_claim_unproven|cert_r={}|under_r=2",
                ok.enclosing_radius_mm
            ),
        );
    }
}

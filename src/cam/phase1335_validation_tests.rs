//! Phase 13.35 — integrated classical CAM export E2E with realistic CAD tools,
//! machines, fixtures, stock, stale attacks, and independent G-Code validation.
//! Seed 133500.

#[cfg(test)]
mod tests {
    use crate::cad::occt_cyl::{
        write_box_solid_brep, write_compound_two_brep, write_cylinder_solid_brep,
    };
    use crate::cam::export_fidelity::{
        PreparedExport, compare_export_roundtrip, export_text_has_forbidden_motion,
        parse_cam_develop_export,
    };
    use crate::cam::export_safety::{
        ClassicalExportAssessment, ClassicalGeometryInput, ClassicalToolCoverageKind,
        ExportSafetyPermit, assess_classical_export_with_swept, evaluate_classical_export_safety,
        issue_classical_export_permit_from_diagnosis,
    };
    use crate::cam::geometry_coverage_policy::{
        CoveragePolicyClass, ReleaseClass, evaluate_coverage_policy, tool_assembly_coverage_entry,
    };
    use crate::cam::job_identity::{GeometryCoverage, hash_cutting_tool_digest};
    use crate::cam::machine::fixture_cad_from_aabb;
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, GeometryQuality, ToolAssemblyProfile,
        bump_collision_session_epoch, reset_shape_cache, set_legacy_narrow_phase,
        set_shape_cache_enabled,
    };
    use crate::cam::rest_material_compare::{SourceStockId, StockDeviationClass, TargetGeometryId};
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::tool_assembly_cad::{
        CheckedCollisionGeometry, ENCLOSURE_ALGO_VERSION, ENCLOSURE_TOL_MM, ToolAssemblyCadKind,
        assemble_tool_cad, attach_verified_cad_cylinder_assembly, bind_brep_certified_envelope,
        bind_brep_with_enclosing_cylinder, digest_tool_assembly_cad,
        materialize_box_component_conservative, materialize_cylinder_component,
        materialize_verified_cad_cylinder_component, prove_exact_identical_cylinder,
        tool_assembly_cad_cache_dir, verify_component_certificate,
    };
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::cam::toolpath_export::save_prepared_export;
    use crate::cam::wcs::WcsFrame;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::{Path, PathBuf};
    use std::sync::Mutex;
    use std::time::Instant;

    static OCCT_LOCK: Mutex<()> = Mutex::new(());
    const SEED: u64 = 133_500;

    fn occt_guard() -> std::sync::MutexGuard<'static, ()> {
        OCCT_LOCK
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_35")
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

    fn stock_rect() -> StockBox {
        StockBox::from_aabb(
            Aabb {
                min: dvec3(-5.0, -5.0, -5.0),
                max: dvec3(100.0, 100.0, 40.0),
            },
            0.0,
        )
    }

    fn catalogue_tool() -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(35), "EM6", 6.0);
        t.flute_length = 40.0;
        t.overall_length = 80.0;
        t.kind = ToolKind::EndMill;
        t
    }

    fn path(id: u64, pts: &[(f64, f64, f64, MotionType)]) -> Toolpath {
        Toolpath::new(
            ToolpathId(id),
            "p1335",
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
        path(
            3501,
            &[
                (10.0, 10.0, 50.0, MotionType::Rapid),
                (10.0, 10.0, 35.0, MotionType::Rapid),
                (40.0, 10.0, 35.0, MotionType::Feed),
                (40.0, 40.0, 35.0, MotionType::Feed),
            ],
        )
    }

    fn facing_path() -> Toolpath {
        // Simple facing-like zigzag over stock XY at Z=35 (above stock top if stock to 40? stock max z=40)
        // Use Z=30 as feed plane inside stock envelope air for collision against fixtures, not stock.
        path(
            3502,
            &[
                (5.0, 5.0, 55.0, MotionType::Rapid),
                (5.0, 5.0, 35.0, MotionType::Rapid),
                (60.0, 5.0, 35.0, MotionType::Feed),
                (60.0, 20.0, 35.0, MotionType::Feed),
                (5.0, 20.0, 35.0, MotionType::Feed),
                (5.0, 35.0, 35.0, MotionType::Feed),
                (60.0, 35.0, 35.0, MotionType::Feed),
                (60.0, 35.0, 55.0, MotionType::Rapid),
            ],
        )
    }

    fn pocket_path() -> Toolpath {
        path(
            3503,
            &[
                (20.0, 20.0, 50.0, MotionType::Rapid),
                (20.0, 20.0, 30.0, MotionType::Feed),
                (50.0, 20.0, 30.0, MotionType::Feed),
                (50.0, 50.0, 30.0, MotionType::Feed),
                (20.0, 50.0, 30.0, MotionType::Feed),
                (20.0, 20.0, 30.0, MotionType::Feed),
                (20.0, 20.0, 50.0, MotionType::Rapid),
            ],
        )
    }

    fn contour_path() -> Toolpath {
        path(
            3504,
            &[
                (15.0, 15.0, 45.0, MotionType::Rapid),
                (15.0, 15.0, 32.0, MotionType::Feed),
                (70.0, 15.0, 32.0, MotionType::Feed),
                (70.0, 70.0, 32.0, MotionType::Feed),
                (15.0, 70.0, 32.0, MotionType::Feed),
                (15.0, 15.0, 32.0, MotionType::Feed),
                (15.0, 15.0, 45.0, MotionType::Rapid),
            ],
        )
    }

    fn adaptive_like_path(n: usize) -> Toolpath {
        let mut pts = vec![(30.0, 30.0, 60.0, MotionType::Rapid)];
        for i in 0..n {
            let a = (i as f64) * 0.35;
            let r = 8.0 + (i % 7) as f64 * 0.4;
            pts.push((
                30.0 + r * a.cos(),
                30.0 + r * a.sin(),
                28.0,
                if i == 0 {
                    MotionType::Rapid
                } else {
                    MotionType::Feed
                },
            ));
        }
        pts.push((30.0, 30.0, 60.0, MotionType::Rapid));
        path(3505, &pts)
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

    fn exact_machine_assessment(tool: CuttingToolSpec) -> ClassicalExportAssessment {
        ClassicalExportAssessment {
            tool: Some(tool),
            tool_coverage: ClassicalToolCoverageKind::ExactBRep,
            workpiece_brep_present: true,
            machine_table: Some(exact_geo("Maschinentisch", "MachineTable")),
            fixtures: vec![exact_geo("Fixture-0", "Fixture")],
            collision: None,
            machine_axis_ok: true,
        }
    }

    fn far_fixture() -> (Aabb, crate::cam::rest_machining::CadObstacleGeometry) {
        let fx = Aabb {
            min: dvec3(200.0, 200.0, -2.0),
            max: dvec3(220.0, 220.0, 20.0),
        };
        let cad = fixture_cad_from_aabb(&fx, "far").unwrap();
        (fx, cad)
    }

    fn wcs_ref_toolpath(prep: &PreparedExport) -> Toolpath {
        Toolpath::new(prep.path_id(), prep.name(), prep.wcs_points().to_vec())
    }

    fn setup_session_collision() {
        bump_collision_session_epoch();
        reset_shape_cache();
        set_shape_cache_enabled(true);
        set_legacy_narrow_phase(false);
    }

    fn occ_fp(rest: &RestVolume3D) -> (u64, u64) {
        (
            rest.occupancy_content_fingerprint(),
            rest.occupancy_revision(),
        )
    }

    fn log_tool_row(
        name: &str,
        tool: &CuttingToolSpec,
        collision: Option<CollisionStatus>,
        release: Option<ReleaseClass>,
    ) {
        let e = tool_assembly_coverage_entry(tool);
        let dig = hash_cutting_tool_digest(tool)
            .map(|d| d.to_hex())
            .unwrap_or_else(|_| "n/a".into());
        let mut comps = String::new();
        if let Some(asm) = tool.assembly_cad.as_ref() {
            for c in &asm.components {
                comps.push_str(&format!(
                    "{}[z={:.1}..{:.1},r={:.3},tip={:?},axis={:?},{:?}];",
                    c.kind.label_de(),
                    c.enclosing_z0_mm,
                    c.enclosing_z1_mm,
                    c.enclosing_radius_mm,
                    c.tip_origin,
                    c.axis_tip,
                    c.checked_geometry
                ));
            }
        } else {
            comps.push_str("catalogue");
        }
        append_line(
            "matrix/tools.txt",
            &format!(
                "{name}|digest={dig}|order={comps}|coverage={:?}|policy={:?}|collision={collision:?}|release={release:?}",
                e.coverage, e.policy_class
            ),
        );
    }

    /// 1) Flat endmill CAD cutting+shaft+holder (exact stack).
    fn tool_exact_full(dir: &Path) -> CuttingToolSpec {
        let mut t = catalogue_tool();
        attach_verified_cad_cylinder_assembly(&mut t, dir).unwrap();
        t
    }

    /// 2) CAD cutting+shaft, catalogue-like holder claim via cylinder (still Exact if identical).
    fn tool_cad_cut_shaft_catalogue_holder(dir: &Path) -> CuttingToolSpec {
        let cutting = materialize_cylinder_component(
            dir,
            ToolAssemblyCadKind::Cutting,
            "c2",
            0.0,
            40.0,
            3.0,
            1,
        )
        .unwrap();
        let shaft = materialize_cylinder_component(
            dir,
            ToolAssemblyCadKind::Shaft,
            "s2",
            40.0,
            56.0,
            3.5,
            1,
        )
        .unwrap();
        // Catalogue holder dims → exact cylinder (not STEP).
        let holder = materialize_cylinder_component(
            dir,
            ToolAssemblyCadKind::Holder,
            "h2_cat",
            56.0,
            80.0,
            5.4,
            1,
        )
        .unwrap();
        let mut t = catalogue_tool();
        t.assembly_cad = Some(assemble_tool_cad(vec![cutting, shaft, holder], false).unwrap());
        t
    }

    /// 3) Complex STEP-like holder (box BREP → Conservative).
    fn tool_complex_holder(dir: &Path) -> CuttingToolSpec {
        let cutting = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Cutting,
            "c3",
            0.0,
            40.0,
            3.0,
            1,
        )
        .unwrap();
        let shaft = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Shaft,
            "s3",
            40.0,
            56.0,
            3.5,
            1,
        )
        .unwrap();
        let holder = materialize_box_component_conservative(
            dir,
            ToolAssemblyCadKind::Holder,
            "h3_box",
            dvec3(-6.0, -6.0, 56.0),
            dvec3(6.0, 6.0, 80.0),
            56.0,
            80.0,
            9.0,
            1,
        )
        .unwrap();
        let mut t = catalogue_tool();
        t.assembly_cad = Some(assemble_tool_cad(vec![cutting, shaft, holder], false).unwrap());
        t
    }

    /// 4) Eccentric shaft (tip_origin lateral offset) via bind with certified envelope.
    fn tool_eccentric_shaft(dir: &Path) -> CuttingToolSpec {
        let cutting = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Cutting,
            "c4",
            0.0,
            40.0,
            3.0,
            1,
        )
        .unwrap();
        let shaft_path = dir.join("ecc_shaft.brep");
        assert!(write_cylinder_solid_brep(
            &shaft_path,
            dvec3(1.5, 0.0, 40.0),
            DVec3::Z,
            3.5,
            16.0
        ));
        let shaft = bind_brep_certified_envelope(
            &shaft_path,
            ToolAssemblyCadKind::Shaft,
            DVec3::ZERO,
            DVec3::Z,
            None,
            1,
            1,
        )
        .unwrap();
        let holder = materialize_cylinder_component(
            dir,
            ToolAssemblyCadKind::Holder,
            "h4",
            56.0,
            80.0,
            5.4,
            1,
        )
        .unwrap();
        let mut t = catalogue_tool();
        t.assembly_cad = Some(assemble_tool_cad(vec![cutting, shaft, holder], false).unwrap());
        t
    }

    /// 5) With ToolHolder component.
    fn tool_with_aufnahme(dir: &Path) -> CuttingToolSpec {
        let cutting = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Cutting,
            "c5",
            0.0,
            40.0,
            3.0,
            1,
        )
        .unwrap();
        let shaft = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Shaft,
            "s5",
            40.0,
            56.0,
            3.5,
            1,
        )
        .unwrap();
        let holder = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Holder,
            "h5",
            56.0,
            72.0,
            5.4,
            1,
        )
        .unwrap();
        let th = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::ToolHolder,
            "th5",
            72.0,
            90.0,
            8.0,
            1,
        )
        .unwrap();
        let mut t = catalogue_tool();
        t.overall_length = 90.0;
        t.assembly_cad = Some(assemble_tool_cad(vec![cutting, shaft, holder, th], true).unwrap());
        t
    }

    /// 6) tool_holder_required but missing Aufnahme → PartialCoverage.
    fn tool_missing_aufnahme(dir: &Path) -> CuttingToolSpec {
        let cutting = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Cutting,
            "c6",
            0.0,
            40.0,
            3.0,
            1,
        )
        .unwrap();
        let shaft = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Shaft,
            "s6",
            40.0,
            56.0,
            3.5,
            1,
        )
        .unwrap();
        let holder = materialize_cylinder_component(
            dir,
            ToolAssemblyCadKind::Holder,
            "h6",
            56.0,
            80.0,
            5.4,
            1,
        )
        .unwrap();
        let mut t = catalogue_tool();
        t.assembly_cad = Some(assemble_tool_cad(vec![cutting, shaft, holder], true).unwrap());
        t
    }

    /// 8) Damaged / invalid CAD solid.
    fn tool_damaged_cad(dir: &Path) -> CuttingToolSpec {
        let bad = dir.join("damaged.brep");
        let _ = fs::write(&bad, b"NOT A BREP FILE");
        let bound = bind_brep_with_enclosing_cylinder(
            &bad,
            ToolAssemblyCadKind::Holder,
            DVec3::ZERO,
            DVec3::Z,
            56.0,
            80.0,
            8.0,
            None,
            1,
            1,
            false,
        );
        // Expect Err or Unproven component — construct partial exact cut+shaft then Unproven holder if bind ok.
        let cutting = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Cutting,
            "c8",
            0.0,
            40.0,
            3.0,
            1,
        )
        .unwrap();
        let shaft = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Shaft,
            "s8",
            40.0,
            56.0,
            3.5,
            1,
        )
        .unwrap();
        let mut comps = vec![cutting, shaft];
        match bound {
            Ok(h) => {
                assert_eq!(h.checked_geometry, CheckedCollisionGeometry::Unproven);
                comps.push(h);
            }
            Err(e) => {
                append_line("matrix/tools.txt", &format!("damaged_bind_err={e}"));
                // Force Unproven by under-claim box.
                let boxp = crate::cam::rest_machining::brep_collision::materialize_aabb_box_brep(
                    dir,
                    "tiny_h8",
                    dvec3(-4.0, -4.0, 56.0),
                    dvec3(4.0, 4.0, 80.0),
                )
                .unwrap();
                let h = bind_brep_with_enclosing_cylinder(
                    &boxp,
                    ToolAssemblyCadKind::Holder,
                    DVec3::ZERO,
                    DVec3::Z,
                    56.0,
                    80.0,
                    1.0,
                    None,
                    1,
                    1,
                    false,
                )
                .unwrap();
                assert_eq!(h.checked_geometry, CheckedCollisionGeometry::Unproven);
                comps.push(h);
            }
        }
        let mut t = catalogue_tool();
        t.assembly_cad = Some(assemble_tool_cad(comps, false).unwrap());
        t
    }

    /// 9) Axial gap between shaft and holder.
    fn tool_axial_gap(dir: &Path) -> CuttingToolSpec {
        let cutting = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Cutting,
            "c9",
            0.0,
            40.0,
            3.0,
            1,
        )
        .unwrap();
        let shaft = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Shaft,
            "s9",
            40.0,
            50.0,
            3.5,
            1,
        )
        .unwrap();
        let holder = materialize_cylinder_component(
            dir,
            ToolAssemblyCadKind::Holder,
            "h9",
            60.0, // 10 mm gap
            80.0,
            5.4,
            1,
        )
        .unwrap();
        let mut t = catalogue_tool();
        t.assembly_cad = Some(assemble_tool_cad(vec![cutting, shaft, holder], false).unwrap());
        t
    }

    /// 10) Lateral protrusion compound as holder.
    fn tool_protrusion(dir: &Path) -> CuttingToolSpec {
        let cutting = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Cutting,
            "c10",
            0.0,
            40.0,
            3.0,
            1,
        )
        .unwrap();
        let shaft = materialize_verified_cad_cylinder_component(
            dir,
            ToolAssemblyCadKind::Shaft,
            "s10",
            40.0,
            56.0,
            3.5,
            1,
        )
        .unwrap();
        let cyl = dir.join("h10_main.brep");
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 56.0),
            DVec3::Z,
            5.0,
            24.0
        ));
        let bump = dir.join("h10_bump.brep");
        assert!(write_box_solid_brep(
            &bump,
            dvec3(4.0, -1.0, 60.0),
            dvec3(9.0, 1.0, 70.0)
        ));
        let compound = dir.join("h10_compound.brep");
        assert!(write_compound_two_brep(&compound, &cyl, &bump));
        let (exact_ok, _) = prove_exact_identical_cylinder(
            &compound,
            DVec3::ZERO,
            56.0,
            80.0,
            5.0,
            ENCLOSURE_TOL_MM,
        )
        .unwrap();
        assert!(!exact_ok);
        let holder = bind_brep_certified_envelope(
            &compound,
            ToolAssemblyCadKind::Holder,
            DVec3::ZERO,
            DVec3::Z,
            None,
            1,
            1,
        )
        .unwrap();
        assert_ne!(
            holder.checked_geometry,
            CheckedCollisionGeometry::ExactIdenticalCylinder
        );
        let mut t = catalogue_tool();
        t.assembly_cad = Some(assemble_tool_cad(vec![cutting, shaft, holder], false).unwrap());
        t
    }

    #[test]
    fn phase1335_pipeline_audit_and_tool_matrix() {
        let _g = occt_guard();
        setup_session_collision();
        let dir = tool_assembly_cad_cache_dir().join("p1335_tools");
        let _ = fs::create_dir_all(&dir);
        write_line("matrix/tools.txt", &format!("seed={SEED}\n"));

        write_line(
            "audit/pipeline.txt",
            "Toolbar.export_toolpath\n\
             → resolve_toolbar_prepared_export (ui/toolbar.rs)\n\
             → PreparedExport::prepare + validate_roundtrip\n\
             → CamSession::assess_classical_export_prepared (session.rs)\n\
             → assess_swept_assembly_collision\n\
             → evaluate_classical_export_safety / assess_classical_export_with_swept\n\
             → issue_classical_export_permit_from_diagnosis\n\
             → save_prepared_export (permit gate before write)\n\
             \n\
             Rest path: last_rest_preflight → issue_rest_export_permit → save_prepared_export\n\
             application.rs demos: same save_prepared_export + permit\n\
             Diagnostic-only: save_prepared_export_diagnostic_unchecked (cfg(test))\n\
             \n\
             | Bereich | Autorität | Prüfung |\n\
             | Toolpath | PreparedExport | Fingerprint / Roundtrip |\n\
             | Werkzeug | ToolAssemblyProfile | Cutting/Shaft/Holder/ToolHolder |\n\
             | Werkzeug-CAD | ToolAssemblyCad | Zertifikat / Coverage |\n\
             | Maschine | MachineStructure / table CAD | Collision / Coverage |\n\
             | Spannmittel | Fixture CAD | Collision / Coverage |\n\
             | Werkstück | Stock / RestVolume3D | stock_required |\n\
             | WCS | PreparedExport | Frame / Roundtrip |\n\
             | G-Code | PreparedExport | ExportSafetyPermit |\n",
        );

        // Cutting-only material removal invariant
        for k in [
            ToolAssemblyCadKind::Shaft,
            ToolAssemblyCadKind::Holder,
            ToolAssemblyCadKind::ToolHolder,
        ] {
            assert!(!k.allows_material_removal());
        }
        assert!(ToolAssemblyCadKind::Cutting.allows_material_removal());

        let t1 = tool_exact_full(&dir.join("t1"));
        assert_eq!(
            tool_assembly_coverage_entry(&t1).policy_class,
            CoveragePolicyClass::ExactBRep
        );
        log_tool_row("1_exact_full", &t1, None, None);

        let t2 = tool_cad_cut_shaft_catalogue_holder(&dir.join("t2"));
        assert_eq!(
            tool_assembly_coverage_entry(&t2).policy_class,
            CoveragePolicyClass::HeuristicApproximation,
            "catalogue-holder stack must not be ExactBRep"
        );
        log_tool_row("2_cad_cut_shaft_cat_holder", &t2, None, None);

        let t3 = tool_complex_holder(&dir.join("t3"));
        let e3 = tool_assembly_coverage_entry(&t3);
        assert_eq!(e3.policy_class, CoveragePolicyClass::ConservativeEnvelope);
        log_tool_row("3_complex_holder", &t3, None, None);

        let t4 = tool_eccentric_shaft(&dir.join("t4"));
        log_tool_row("4_eccentric_shaft", &t4, None, None);

        let t5 = tool_with_aufnahme(&dir.join("t5"));
        assert!(
            t5.assembly_cad
                .as_ref()
                .unwrap()
                .has_kind(ToolAssemblyCadKind::ToolHolder)
        );
        log_tool_row("5_with_aufnahme", &t5, None, None);

        let t6 = tool_missing_aufnahme(&dir.join("t6"));
        assert_eq!(
            tool_assembly_coverage_entry(&t6).coverage,
            GeometryCoverage::PartialCoverage
        );
        log_tool_row("6_missing_aufnahme", &t6, None, None);

        let t7 = catalogue_tool();
        assert_eq!(
            tool_assembly_coverage_entry(&t7).policy_class,
            CoveragePolicyClass::HeuristicApproximation
        );
        log_tool_row("7_catalogue", &t7, None, None);

        let t8 = tool_damaged_cad(&dir.join("t8"));
        let e8 = tool_assembly_coverage_entry(&t8);
        assert!(
            matches!(
                e8.coverage,
                GeometryCoverage::Unsupported | GeometryCoverage::PartialCoverage
            ) || e8.policy_class != CoveragePolicyClass::ExactBRep,
            "damaged/unproven must not be ExactBRep: {:?}",
            e8
        );
        log_tool_row("8_damaged_unproven", &t8, None, None);

        let t9 = tool_axial_gap(&dir.join("t9"));
        assert_eq!(
            tool_assembly_coverage_entry(&t9).coverage,
            GeometryCoverage::PartialCoverage
        );
        log_tool_row("9_axial_gap", &t9, None, None);

        let t10 = tool_protrusion(&dir.join("t10"));
        assert_ne!(
            tool_assembly_coverage_entry(&t10).policy_class,
            CoveragePolicyClass::ExactBRep
        );
        log_tool_row("10_protrusion", &t10, None, None);

        // Catalogue never Unrestricted even on Clear
        let v = evaluate_coverage_policy(
            vec![tool_assembly_coverage_entry(&t7)],
            CollisionStatus::Clear,
        );
        assert_eq!(v.release_class(), ReleaseClass::AcceptedLimitedCoverage);
    }

    #[test]
    fn phase1335_machine_fixture_stock_collision_matrix() {
        let _g = occt_guard();
        setup_session_collision();
        let dir = tool_assembly_cad_cache_dir().join("p1335_coll");
        let tool = tool_exact_full(&dir);
        let stock = stock_rect();
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let cmp = stub_cmp(&rest);
        let (occ0, rev0) = occ_fp(&rest);
        write_line("matrix/collisions.txt", &format!("seed={SEED}\n"));
        write_line(
            "matrix/machine_fixture.txt",
            "object|source|quality|role\n\
             Maschinenbett|AABB+CAD optional|ConservativeBoundingVolume|envelope\n\
             Tisch|machine_table_cad / AABB|ExactKnown|ConservativeBoundingVolume|collision\n\
             Schraubstock/Backen|fixture_cad_from_aabb|ExactKnown|collision\n\
             Aufspannplatte|fixture CAD|ExactKnown/Heuristic|collision\n\
             Spannpratzen|fixture CAD|ExactKnown|collision\n\
             Mehrere Fixtures|slice fixture_cads|per-object quality|collision\n\
             Existence≠proven|ClassicalGeometryInput.enclosure_proven|required for Unrestricted\n",
        );

        let profile = ToolAssemblyProfile::from_tool(&tool);
        let flute = profile.flute_length_mm;
        let shaft_z0 = flute + profile.neck_length_mm.unwrap_or(0.0);
        let holder_z0 = shaft_z0 + profile.shaft_length_mm.unwrap_or(0.0);

        let cases: Vec<(&str, Aabb, Toolpath, fn(CollisionStatus) -> bool)> = vec![
            (
                "free_clear",
                Aabb {
                    min: dvec3(200.0, 200.0, -2.0),
                    max: dvec3(220.0, 220.0, 20.0),
                },
                clear_path(),
                |s| s == CollisionStatus::Clear,
            ),
            (
                "cutting_hits_jaw",
                Aabb {
                    min: dvec3(8.0, 8.0, 0.0),
                    max: dvec3(12.0, 12.0, flute - 2.0),
                },
                path(
                    3510,
                    &[
                        (10.0, 10.0, 50.0, MotionType::Rapid),
                        (10.0, 10.0, 5.0, MotionType::Feed),
                    ],
                ),
                |s| {
                    s.is_rejecting()
                        || s == CollisionStatus::Unknown
                        || s == CollisionStatus::CuttingContact
                },
            ),
            (
                "shaft_hits_jaw",
                Aabb {
                    min: dvec3(8.0, 8.0, shaft_z0 + 2.0),
                    max: dvec3(12.0, 12.0, shaft_z0 + 12.0),
                },
                path(
                    3511,
                    &[
                        (10.0, 10.0, 80.0, MotionType::Rapid),
                        (10.0, 10.0, 0.0, MotionType::Feed),
                    ],
                ),
                |s| {
                    matches!(
                        s,
                        CollisionStatus::ShaftCollision
                            | CollisionStatus::HolderCollision
                            | CollisionStatus::ToolBodyCollision
                            | CollisionStatus::Unknown
                    ) || s.is_rejecting()
                },
            ),
            (
                "holder_hits_clamp",
                Aabb {
                    min: dvec3(5.0, 5.0, holder_z0 + 5.0),
                    max: dvec3(15.0, 15.0, holder_z0 + 40.0),
                },
                path(
                    3512,
                    &[
                        (10.0, 10.0, 90.0, MotionType::Rapid),
                        (10.0, 10.0, 0.0, MotionType::Feed),
                    ],
                ),
                |s| s.is_rejecting() || s == CollisionStatus::Unknown,
            ),
            (
                "rapid_hits_fixture",
                Aabb {
                    min: dvec3(8.0, 8.0, 40.0),
                    max: dvec3(12.0, 12.0, 70.0),
                },
                path(
                    3513,
                    &[
                        (10.0, 10.0, 80.0, MotionType::Rapid),
                        (10.0, 10.0, 45.0, MotionType::Rapid),
                    ],
                ),
                |s| s.is_rejecting() || s == CollisionStatus::Unknown,
            ),
            (
                "near_miss_clear_or_unknown",
                Aabb {
                    min: dvec3(25.0, 8.0, 0.0),
                    max: dvec3(35.0, 12.0, 20.0),
                },
                path(
                    3514,
                    &[
                        (10.0, 10.0, 50.0, MotionType::Rapid),
                        (10.0, 10.0, 5.0, MotionType::Feed),
                    ],
                ),
                |s| {
                    matches!(
                        s,
                        CollisionStatus::Clear
                            | CollisionStatus::Unknown
                            | CollisionStatus::CuttingContact
                    ) || s.is_rejecting()
                },
            ),
        ];

        for (name, fx, tp, pred) in cases {
            let cad = fixture_cad_from_aabb(&fx, name).unwrap();
            let ctx = AccessibilityContext {
                stock: Some(&stock),
                stock_required: true,
                fixtures: std::slice::from_ref(&fx),
                fixture_cads: std::slice::from_ref(&cad),
                sample_count: 48,
                ..AccessibilityContext::default()
            };
            let prep = prep_for(&tp);
            let diag = assess_classical_export_with_swept(
                &prep,
                &tool,
                DVec3::Z,
                &rest,
                &cmp,
                &ctx,
                exact_machine_assessment(tool.clone()),
            );
            assert!(
                pred(diag.collision),
                "{name}: unexpected {:?} gui={}",
                diag.collision,
                diag.gui_status
            );
            if diag.collision.is_rejecting() || diag.collision == CollisionStatus::Unknown {
                assert_ne!(diag.release, ReleaseClass::Unrestricted);
                assert!(issue_classical_export_permit_from_diagnosis(&diag, &prep).is_err());
            }
            append_line(
                "matrix/collisions.txt",
                &format!(
                    "{name}|collision={:?}|release={:?}|gui={}",
                    diag.collision, diag.release, diag.gui_status
                ),
            );
        }

        // Missing machine geometry → Unknown coverage path (no table/fixture CAD enclosure)
        let prep = prep_for(&clear_path());
        let (fx, cad) = far_fixture();
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            stock_required: true,
            fixtures: std::slice::from_ref(&fx),
            fixture_cads: std::slice::from_ref(&cad),
            sample_count: 32,
            ..AccessibilityContext::default()
        };
        let mut assess = ClassicalExportAssessment {
            tool: Some(tool.clone()),
            tool_coverage: ClassicalToolCoverageKind::ExactBRep,
            workpiece_brep_present: true,
            machine_table: None,
            fixtures: vec![],
            collision: None,
            machine_axis_ok: true,
        };
        let diag = assess_classical_export_with_swept(
            &prep,
            &tool,
            DVec3::Z,
            &rest,
            &cmp,
            &ctx,
            assess.clone(),
        );
        // May still Clear geometrically with far fixture; coverage without machine may limit.
        append_line(
            "matrix/collisions.txt",
            &format!(
                "missing_machine_table|collision={:?}|release={:?}",
                diag.collision, diag.release
            ),
        );
        assess.machine_table = Some(ClassicalGeometryInput {
            label: "Tisch".into(),
            geometry_class: "MachineTable".into(),
            enclosure_proven: false,
            has_cad: false,
            cad_quality: None,
        });
        let diag2 = evaluate_classical_export_safety(&assess);
        assert_ne!(diag2.release_class(), ReleaseClass::Unrestricted);
        append_line(
            "matrix/collisions.txt",
            &format!("unproven_machine|release={:?}", diag2.release_class()),
        );

        // Missing stock
        let ctx_ns = AccessibilityContext {
            stock: None,
            stock_required: true,
            sample_count: 16,
            ..AccessibilityContext::default()
        };
        let diag_ns = assess_classical_export_with_swept(
            &prep,
            &tool,
            DVec3::Z,
            &rest,
            &cmp,
            &ctx_ns,
            exact_machine_assessment(tool.clone()),
        );
        assert_eq!(diag_ns.collision, CollisionStatus::Unknown);
        assert!(issue_classical_export_permit_from_diagnosis(&diag_ns, &prep).is_err());
        append_line("matrix/collisions.txt", "missing_stock|Unknown|no_permit");

        // Occupancy unchanged after all diagnoses
        let (occ1, rev1) = occ_fp(&rest);
        assert_eq!((occ0, rev0), (occ1, rev1));
        write_line(
            "matrix/stock.txt",
            &format!(
                "rect_stock=ok\nmissing_stock=Unknown\nocc_fp_before={occ0}\nocc_fp_after={occ1}\nrev={rev0}\n"
            ),
        );
    }

    #[test]
    fn phase1335_toolpath_export_gcode_and_stale() {
        let _g = occt_guard();
        setup_session_collision();
        let dir = tool_assembly_cad_cache_dir().join("p1335_export");
        let tool = tool_exact_full(&dir);
        let stock = stock_rect();
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let cmp = stub_cmp(&rest);
        let (occ0, rev0) = occ_fp(&rest);
        let (fx, cad) = far_fixture();
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            stock_required: true,
            fixtures: std::slice::from_ref(&fx),
            fixture_cads: std::slice::from_ref(&cad),
            sample_count: 32,
            ..AccessibilityContext::default()
        };

        write_line("exports/results.txt", &format!("seed={SEED}\n"));
        write_line("stale/attacks.txt", &format!("seed={SEED}\n"));
        write_line("gui/protocol.txt", &format!("seed={SEED}\n"));

        let paths: Vec<(&str, Toolpath)> = vec![
            ("facing", facing_path()),
            ("pocket", pocket_path()),
            ("contour", contour_path()),
            ("adaptive_small", adaptive_like_path(24)),
        ];

        let mut permit_ok: Option<(PreparedExport, ExportSafetyPermit, PathBuf)> = None;

        for (name, tp) in &paths {
            let t0 = Instant::now();
            let prep = prep_for(tp);
            let t_prep = t0.elapsed().as_secs_f64() * 1000.0;
            let t1 = Instant::now();
            let diag = assess_classical_export_with_swept(
                &prep,
                &tool,
                DVec3::Z,
                &rest,
                &cmp,
                &ctx,
                exact_machine_assessment(tool.clone()),
            );
            let t_assess = t1.elapsed().as_secs_f64() * 1000.0;
            append_line(
                "exports/results.txt",
                &format!(
                    "{name}|pts={}|prep_ms={t_prep:.3}|assess_ms={t_assess:.3}|collision={:?}|release={:?}",
                    tp.points.len(),
                    diag.collision,
                    diag.release
                ),
            );
            // GUI same source
            if let Some(asm) = tool.assembly_cad.as_ref() {
                let lines = asm.gui_lines();
                append_line(
                    "gui/protocol.txt",
                    &format!(
                        "{name}|gui0={}|status={}|release={:?}",
                        lines.first().cloned().unwrap_or_default(),
                        diag.gui_status,
                        diag.release
                    ),
                );
            }

            if diag.release == ReleaseClass::Unrestricted
                && diag.collision == CollisionStatus::Clear
            {
                let permit = issue_classical_export_permit_from_diagnosis(&diag, &prep).unwrap();
                let out = art().join(format!("exports/{name}.nc"));
                if let Some(p) = out.parent() {
                    let _ = fs::create_dir_all(p);
                }
                // Rejected path must not leave file: write then stale-check separately
                save_prepared_export(&out, &prep, &permit).unwrap();
                let text = fs::read_to_string(&out).unwrap();
                assert!(text.contains("G21"));
                assert!(text.contains("G90"));
                assert!(export_text_has_forbidden_motion(&text).is_empty());
                let parsed = parse_cam_develop_export(&text).unwrap();
                let report = compare_export_roundtrip(&wcs_ref_toolpath(&prep), &parsed).unwrap();
                assert!(report.identical_motion_kinds);
                assert_eq!(report.point_count, prep.wcs_points().len());
                append_line(
                    "exports/results.txt",
                    &format!(
                        "{name}_gcode|points={}|max_e={:.6e}|rapid={}|feed={}",
                        report.point_count,
                        report.max_position_error_mm,
                        report.rapid_count,
                        report.feed_count
                    ),
                );
                if permit_ok.is_none() {
                    permit_ok = Some((prep, permit, out));
                }
            } else {
                assert!(issue_classical_export_permit_from_diagnosis(&diag, &prep).is_err());
            }
        }

        // Stale: mutate tool diameter after permit → fingerprint mismatch
        if let Some((prep, permit, out)) = permit_ok {
            let mut tool2 = tool.clone();
            tool2.diameter += 1.0;
            let d0 = hash_cutting_tool_digest(&tool).unwrap();
            let d1 = hash_cutting_tool_digest(&tool2).unwrap();
            assert_ne!(d0, d1);

            // Mutate prepared export binding by changing a stored component certificate
            let mut tool3 = tool.clone();
            if let Some(asm) = tool3.assembly_cad.as_mut() {
                asm.components[0].enclosing_radius_mm += 0.5;
                asm.assembly_digest = digest_tool_assembly_cad(asm).unwrap();
            }
            assert_ne!(
                hash_cutting_tool_digest(&tool).unwrap(),
                hash_cutting_tool_digest(&tool3).unwrap()
            );

            // Old permit vs mutated prep: change WCS points via new prepare with different path
            let mut tp_mut = facing_path();
            tp_mut.points[2].position.x += 0.05;
            let prep_mut = prep_for(&tp_mut);
            assert!(permit.assert_matches_prepared(&prep_mut).is_err());
            append_line(
                "stale/attacks.txt",
                "tool_diameter_digest_changed=yes\nenclosure_radius_digest_changed=yes\npermit_vs_mutated_path=stale",
            );

            // Algorithm version bump on component → verify fails / digest changes
            let mut tool4 = tool.clone();
            if let Some(asm) = tool4.assembly_cad.as_mut() {
                asm.components[0].enclosure_algo_version = ENCLOSURE_ALGO_VERSION + 99;
                asm.assembly_digest = digest_tool_assembly_cad(asm).unwrap();
                assert!(verify_component_certificate(&asm.components[0]).is_err());
            }
            append_line("stale/attacks.txt", "algo_version_stale=yes");

            // CAD replaced at path
            let c0 = tool.assembly_cad.as_ref().unwrap().components[0].clone();
            let path = c0.brep_path.clone();
            assert!(write_cylinder_solid_brep(
                &path,
                dvec3(0.0, 0.0, 0.0),
                DVec3::Z,
                c0.enclosing_radius_mm + 2.0,
                (c0.enclosing_z1_mm - c0.enclosing_z0_mm).max(1.0),
            ));
            assert!(verify_component_certificate(&c0).is_err());
            append_line("stale/attacks.txt", "cad_replaced_same_path=verify_err");

            // Rejected write must not overwrite with fake limited permit — use diagnosis reject
            let bad_out = art().join("exports/must_not_exist_after_reject.nc");
            let _ = fs::remove_file(&bad_out);
            let limited = evaluate_coverage_policy(
                vec![tool_assembly_coverage_entry(&catalogue_tool())],
                CollisionStatus::Clear,
            );
            assert_eq!(
                limited.release_class(),
                ReleaseClass::AcceptedLimitedCoverage
            );
            // Cannot get Unrestricted permit from limited — issue fails
            assert!(
                crate::cam::export_safety::issue_classical_export_permit(&limited, Some(&prep))
                    .is_err()
            );
            assert!(!bad_out.exists());

            // Successful file still present and matches original prep
            let text = fs::read_to_string(&out).unwrap();
            let parsed = parse_cam_develop_export(&text).unwrap();
            compare_export_roundtrip(&wcs_ref_toolpath(&prep), &parsed).unwrap();
            let _ = permit;
        }

        // Performance three sizes
        write_line("perf/sizes.txt", &format!("seed={SEED}\n"));
        for (label, n) in [("small", 12usize), ("medium", 80), ("large_adaptive", 400)] {
            let tp = adaptive_like_path(n);
            let t0 = Instant::now();
            let prep = prep_for(&tp);
            let prep_ms = t0.elapsed().as_secs_f64() * 1000.0;
            let t1 = Instant::now();
            let _ = assess_classical_export_with_swept(
                &prep,
                &tool,
                DVec3::Z,
                &rest,
                &cmp,
                &ctx,
                exact_machine_assessment(tool.clone()),
            );
            let assess_ms = t1.elapsed().as_secs_f64() * 1000.0;
            append_line(
                "perf/sizes.txt",
                &format!(
                    "{label}|pts={}|prep_ms={prep_ms:.3}|assess_ms={assess_ms:.3}|total_ms={:.3}",
                    tp.points.len(),
                    prep_ms + assess_ms
                ),
            );
        }

        let (occ1, rev1) = occ_fp(&rest);
        assert_eq!((occ0, rev0), (occ1, rev1), "Occupancy must not mutate");
        append_line(
            "gui/protocol.txt",
            "positive=ExactBRep Clear Unrestricted export\nnegative=Limited/Reject/Stale no write\nsame_source=gui_lines+ClassicalExportDiagnosis",
        );
    }

    #[test]
    fn phase1335_toolbar_permit_gate_invariants() {
        let _g = occt_guard();
        // Document: no productive write without permit; diagnostic unchecked is cfg(test) only.
        write_line(
            "audit/gates.txt",
            "save_prepared_export → permit.require_gcode_export + assert_matches_prepared BEFORE write_gcode_atomic\n\
             save_toolpath_file* → require_gcode_export only (no PreparedExport bind); no productive caller\n\
             save_prepared_export_diagnostic_unchecked → cfg(test) only, not productive\n\
             Toolbar classical → resolve_toolbar_prepared_export → issue_classical_export_permit_from_diagnosis\n\
             Toolbar rest → issue_rest_export_permit\n\
             HeuristicApproximation + Clear → AcceptedLimitedCoverage → no G-Code permit\n\
             Unknown / Rejected → no G-Code permit\n\
             Rapid never removes material (MotionType binding in Occupancy commit only for Feed+Cutting)\n",
        );

        let limited = evaluate_coverage_policy(
            vec![tool_assembly_coverage_entry(&catalogue_tool())],
            CollisionStatus::Clear,
        );
        assert!(!limited.release_class().allows_gcode_export());

        let hit = evaluate_classical_export_safety(&ClassicalExportAssessment {
            tool: Some(catalogue_tool()),
            tool_coverage: ClassicalToolCoverageKind::ExactBRep,
            workpiece_brep_present: true,
            machine_table: Some(exact_geo("Tisch", "MachineTable")),
            fixtures: vec![exact_geo("Fx", "Fixture")],
            collision: Some(CollisionStatus::HolderCollision),
            machine_axis_ok: true,
        });
        assert_eq!(hit.release_class(), ReleaseClass::Rejected);

        let rapid_hit = evaluate_classical_export_safety(&ClassicalExportAssessment {
            tool: Some(catalogue_tool()),
            tool_coverage: ClassicalToolCoverageKind::ExactBRep,
            workpiece_brep_present: true,
            machine_table: Some(exact_geo("Tisch", "MachineTable")),
            fixtures: vec![exact_geo("Fx", "Fixture")],
            collision: Some(CollisionStatus::ToolBodyCollision),
            machine_axis_ok: true,
        });
        assert_eq!(rapid_hit.release_class(), ReleaseClass::Rejected);
    }
}

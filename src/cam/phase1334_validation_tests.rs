//! Phase 13.34 — end-to-end certificate + adversarial release validation.
//! Seed 133400.

#[cfg(test)]
mod tests {
    use crate::cad::occt_cyl::{
        write_box_solid_brep, write_compound_two_brep, write_cylinder_solid_brep,
    };
    use crate::cam::export_safety::{
        ClassicalExportAssessment, ClassicalGeometryInput, ClassicalToolCoverageKind,
        evaluate_classical_export_safety,
    };
    use crate::cam::geometry_coverage_policy::{
        CoveragePolicyClass, ReleaseClass, evaluate_coverage_policy, tool_assembly_coverage_entry,
    };
    use crate::cam::job_identity::hash_cutting_tool_digest;
    use crate::cam::rest_machining::CollisionStatus;
    use crate::cam::rest_machining::brep_collision::materialize_aabb_box_brep;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::tool_assembly_cad::{
        CheckedCollisionGeometry, ENCLOSURE_ALGO_VERSION, ENCLOSURE_GAP_INCLUDED_IN_GET,
        ENCLOSURE_OCCT_VERSION, ENCLOSURE_TOL_MM, ToolAssemblyCadKind,
        application_enclosure_margin, attach_verified_cad_cylinder_assembly,
        bind_brep_certified_envelope, certify_enclosing_cylinder, cylinder_from_certified_aabb,
        materialize_cylinder_component, prove_exact_identical_cylinder,
        tool_assembly_cad_cache_dir, verify_component_certificate,
    };
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::ToolId;
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    static OCCT_LOCK: Mutex<()> = Mutex::new(());
    const SEED: u64 = 133_400;

    fn occt_guard() -> std::sync::MutexGuard<'static, ()> {
        OCCT_LOCK
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_34")
    }

    fn write_line(rel: &str, body: &str) {
        let p = art().join(rel);
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let _ = fs::write(p, body);
    }

    fn catalogue_tool() -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(34), "EM6", 6.0);
        t.flute_length = 40.0;
        t.overall_length = 80.0;
        t.kind = ToolKind::EndMill;
        t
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

    #[test]
    fn phase1334_gap_margin_and_radial_math() {
        let _g = occt_guard();
        assert!(ENCLOSURE_GAP_INCLUDED_IN_GET);
        assert_eq!(ENCLOSURE_ALGO_VERSION, 4);
        assert_eq!(ENCLOSURE_OCCT_VERSION, env!("CAM_OCCT_VERSION"));

        // Gap not re-added: application margin == app tol only.
        assert_eq!(application_enclosure_margin(1e-3, 0.5).unwrap(), 1e-3);
        assert!(application_enclosure_margin(1e-3, f64::NAN).is_err());
        assert!(application_enclosure_margin(1e-3, -0.1).is_err());
        assert!(application_enclosure_margin(f64::INFINITY, 0.0).is_err());

        // Asymmetric box: full radial √(max|x|²+max|y|²)
        let bb = Aabb {
            min: dvec3(-1.0, -7.0, 0.0),
            max: dvec3(3.0, 2.0, 5.0),
        };
        let (r, z0, z1) = cylinder_from_certified_aabb(&bb, 0.0);
        assert!((r - (3.0_f64.hypot(7.0))).abs() < 1e-12);
        assert_eq!(z0, 0.0);
        assert_eq!(z1, 5.0);

        // Live certify: gap reported, margin = ENCLOSURE_TOL only
        let dir = art().join("gap");
        let _ = fs::create_dir_all(&dir);
        let p =
            materialize_aabb_box_brep(&dir, "sym", dvec3(-2.0, -2.0, 0.0), dvec3(2.0, 2.0, 4.0))
                .unwrap();
        let (_bb, cert_r, _z0, _z1, gap, msg) =
            certify_enclosing_cylinder(&p, DVec3::ZERO, ENCLOSURE_TOL_MM).unwrap();
        let expect = 2.0_f64.hypot(2.0) + ENCLOSURE_TOL_MM;
        assert!(
            (cert_r - expect).abs() < 1e-4,
            "cert_r={cert_r} expect≈{expect} gap={gap} {msg}"
        );

        write_line(
            "audit/gap_margin.txt",
            &format!(
                "GetIncludesGap={ENCLOSURE_GAP_INCLUDED_IN_GET}\napp_tol={ENCLOSURE_TOL_MM}\ngap={gap}\ncert_r={cert_r}\nmsg={msg}\n"
            ),
        );
    }

    #[test]
    fn phase1334_exact_rejects_protrusion_compound() {
        let _g = occt_guard();
        let dir = art().join("protrusion");
        let _ = fs::create_dir_all(&dir);

        let cyl = dir.join("main.brep");
        assert!(write_cylinder_solid_brep(
            &cyl,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            3.0,
            20.0
        ));
        let bump = dir.join("bump.brep");
        assert!(write_box_solid_brep(
            &bump,
            dvec3(2.5, -0.5, 8.0),
            dvec3(5.0, 0.5, 12.0)
        ));
        let compound = dir.join("cyl_plus_bump.brep");
        assert!(write_compound_two_brep(&compound, &cyl, &bump));

        // ExactIdentical must fail (2 solids / AABB overhang).
        let (ok, reason) = prove_exact_identical_cylinder(
            &compound,
            DVec3::ZERO,
            0.0,
            20.0,
            3.0,
            ENCLOSURE_TOL_MM,
        )
        .unwrap();
        assert!(!ok, "protrusion must not be ExactIdentical: {reason}");

        // Conservative certified envelope still possible.
        let cons = bind_brep_certified_envelope(
            &compound,
            ToolAssemblyCadKind::Holder,
            DVec3::ZERO,
            DVec3::Z,
            None,
            1,
            1,
        )
        .unwrap();
        assert_eq!(
            cons.checked_geometry,
            CheckedCollisionGeometry::ConservativeEnclosingCylinder
        );
        assert!(cons.enclosure_proven);
        assert!(cons.enclosing_radius_mm > 3.0);

        write_line(
            "adversarial/protrusion.txt",
            &format!(
                "exact_ok={ok}\nreason={reason}\ncons_r={}\n",
                cons.enclosing_radius_mm
            ),
        );
    }

    #[test]
    fn phase1334_adversarial_stale_and_transform() {
        let _g = occt_guard();
        let dir = tool_assembly_cad_cache_dir().join("adv");
        let t0 = Instant::now();

        let mut tool = catalogue_tool();
        attach_verified_cad_cylinder_assembly(&mut tool, &dir).unwrap();
        let d0 = hash_cutting_tool_digest(&tool).unwrap();
        let c0 = tool.assembly_cad.as_ref().unwrap().components[0].clone();
        verify_component_certificate(&c0).unwrap();

        // Replace BREP at same path with a larger solid → certificate must not verify.
        let path = c0.brep_path.clone();
        assert!(write_cylinder_solid_brep(
            &path,
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            c0.enclosing_radius_mm + 2.0,
            (c0.enclosing_z1_mm - c0.enclosing_z0_mm).max(1.0),
        ));
        assert!(
            verify_component_certificate(&c0).is_err(),
            "replaced CAD at same path must invalidate certificate"
        );

        // Fresh attach with different diameter → new digest
        let mut tool2 = catalogue_tool();
        tool2.diameter = 8.0;
        tool2.flute_length = 45.0;
        tool2.overall_length = 90.0;
        attach_verified_cad_cylinder_assembly(&mut tool2, &dir.join("fresh")).unwrap();
        let d1 = hash_cutting_tool_digest(&tool2).unwrap();
        assert_ne!(d0, d1);

        // Tip-origin shift changes certificate
        let solid =
            materialize_aabb_box_brep(&dir, "tipbox", dvec3(-1.0, -1.0, 0.0), dvec3(1.0, 1.0, 2.0))
                .unwrap();
        let (_a, r0, _, _, _, _) =
            certify_enclosing_cylinder(&solid, DVec3::ZERO, ENCLOSURE_TOL_MM).unwrap();
        let (_b, r1, z0, _, _, _) =
            certify_enclosing_cylinder(&solid, dvec3(0.0, 0.0, 5.0), ENCLOSURE_TOL_MM).unwrap();
        assert!((r0 - r1).abs() < 1e-6);
        assert!(z0 > 4.0);

        // Invalid tip / axis
        assert!(
            certify_enclosing_cylinder(&solid, dvec3(f64::NAN, 0.0, 0.0), ENCLOSURE_TOL_MM)
                .is_err()
        );
        assert!(
            crate::cam::tool_assembly_cad::validate_tip_axis(dvec3(1.0, 0.0, 0.0), 1e-6).is_err()
        );

        // Manipulated stored certificate fields → digest change
        if let Some(asm) = tool2.assembly_cad.as_mut() {
            asm.components[0].enclosing_radius_mm += 1.0;
            asm.components[0].checked_geometry = CheckedCollisionGeometry::Unproven;
            asm.assembly_digest =
                crate::cam::tool_assembly_cad::digest_tool_assembly_cad(asm).unwrap();
        }
        let d2 = hash_cutting_tool_digest(&tool2).unwrap();
        assert_ne!(d1, d2);

        write_line(
            "adversarial/stale.txt",
            &format!(
                "seed={SEED}\nms={:.3}\nd0={d0}\nd1={d1}\nd2={d2}\n",
                t0.elapsed().as_secs_f64() * 1000.0
            ),
        );
    }

    #[test]
    fn phase1334_e2e_release_chain_and_gui() {
        let _g = occt_guard();
        let dir = tool_assembly_cad_cache_dir().join("e2e");

        // Exact + Clear → Unrestricted
        let mut exact = catalogue_tool();
        attach_verified_cad_cylinder_assembly(&mut exact, &dir).unwrap();
        let e = tool_assembly_coverage_entry(&exact);
        assert_eq!(e.policy_class, CoveragePolicyClass::ExactBRep);
        let verdict = evaluate_classical_export_safety(&ClassicalExportAssessment {
            tool: Some(exact.clone()),
            tool_coverage: ClassicalToolCoverageKind::ExactBRep,
            workpiece_brep_present: true,
            machine_table: Some(exact_geo("Tisch", "MachineTable")),
            fixtures: vec![exact_geo("Fx", "Fixture")],
            collision: Some(CollisionStatus::Clear),
            machine_axis_ok: true,
        });
        assert_eq!(verdict.release_class(), ReleaseClass::Unrestricted);

        // Heuristic + Clear → Limited
        let v = evaluate_coverage_policy(
            vec![tool_assembly_coverage_entry(&catalogue_tool())],
            CollisionStatus::Clear,
        );
        assert_eq!(v.release_class(), ReleaseClass::AcceptedLimitedCoverage);

        // Collision → Rejected
        let hit = evaluate_classical_export_safety(&ClassicalExportAssessment {
            tool: Some(exact.clone()),
            tool_coverage: ClassicalToolCoverageKind::ExactBRep,
            workpiece_brep_present: true,
            machine_table: Some(exact_geo("Tisch", "MachineTable")),
            fixtures: vec![exact_geo("Fx", "Fixture")],
            collision: Some(CollisionStatus::HolderCollision),
            machine_axis_ok: true,
        });
        assert_eq!(hit.release_class(), ReleaseClass::Rejected);

        // GUI shows OCCT version + digest + GetIncludesGap
        let lines = exact.assembly_cad.as_ref().unwrap().gui_lines();
        assert!(
            lines.iter().any(|l| l.contains(ENCLOSURE_OCCT_VERSION)),
            "{lines:?}"
        );
        assert!(
            lines.iter().any(|l| l.contains("Zertifikat-Digest")),
            "{lines:?}"
        );
        assert!(
            lines.iter().any(|l| l.contains("GetIncludesGap=true")),
            "{lines:?}"
        );

        // Cutting-only component with tip_origin ≠ 0 still certifies
        let cut = materialize_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Cutting,
            "cut_tip",
            0.0,
            10.0,
            3.0,
            1,
        )
        .unwrap();
        verify_component_certificate(&cut).unwrap();

        let log = format!(
            "cad_digest={}\nassembly={}\ncoverage={:?}\nrelease={:?}\ncollision_clear_unrestricted=yes\nheuristic_limited=yes\nholder_hit_rejected=yes\n",
            hash_cutting_tool_digest(&exact).unwrap(),
            exact.assembly_cad.as_ref().unwrap().assembly_digest,
            e.policy_class,
            verdict.release_class()
        );
        write_line("e2e/chain.txt", &log);
        write_line("gui/lines.txt", &lines.join("\n"));
    }
}

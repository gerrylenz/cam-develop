//! Phase 13.32 — ExactBRep vs conservative tool envelopes; geometric release proof.
//! Seed 133200.

#[cfg(test)]
mod tests {
    use crate::cad::occt_cyl::{
        BrepDistStatus, dist_brep_brep, dist_cylinder_brep, write_cone_solid_brep,
        write_cylinder_solid_brep,
    };
    use crate::cam::export_safety::{
        ClassicalExportAssessment, ClassicalGeometryInput, ClassicalToolCoverageKind,
        evaluate_classical_export_safety,
    };
    use crate::cam::geometry_coverage_policy::{
        CoveragePolicyClass, ReleaseClass, evaluate_coverage_policy, tool_assembly_coverage_entry,
    };
    use crate::cam::job_identity::{GeometryCoverage, hash_cutting_tool_digest};
    use crate::cam::rest_machining::brep_collision::{
        materialize_aabb_box_brep, materialize_cylinder_brep,
    };
    use crate::cam::rest_machining::{AccessibilityContext, CollisionStatus};
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::tool_assembly_cad::{
        CheckedCollisionGeometry, ENCLOSURE_ALGO_VERSION, ENCLOSURE_TOL_MM, ToolAssemblyCadKind,
        assemble_tool_cad, attach_verified_cad_cylinder_assembly,
        bind_brep_with_enclosing_cylinder, materialize_box_component_conservative,
        materialize_verified_cad_cylinder_component, prove_enclosure_surface_samples,
        tool_assembly_cad_cache_dir,
    };

    use crate::scene::object_id::ToolId;
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    static OCCT_LOCK: Mutex<()> = Mutex::new(());
    const SEED: u64 = 133_200;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_32")
    }

    fn write_line(rel: &str, body: &str) {
        let p = art().join(rel);
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let _ = fs::write(p, body);
    }

    fn catalogue_tool() -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(32), "EM6", 6.0);
        t.flute_length = 40.0;
        t.overall_length = 80.0;
        t.kind = ToolKind::EndMill;
        t
    }

    /// Independent B-Rep vs envelope classification at a fixed pose (not Swept engine).
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum HitClass {
        Clear,
        Hit,
        Unknown,
    }

    fn class_from_dist(status: BrepDistStatus, dist: f64, tol: f64) -> HitClass {
        match status {
            BrepDistStatus::Ok => {
                if dist <= tol {
                    HitClass::Hit
                } else {
                    HitClass::Clear
                }
            }
            _ => HitClass::Unknown,
        }
    }

    /// Invariant: BRepHit ⇒ EnvelopeHit || EnvelopeUnknown
    fn assert_envelope_safe(brep: HitClass, envelope: HitClass, label: &str) {
        if brep == HitClass::Hit {
            assert!(
                matches!(envelope, HitClass::Hit | HitClass::Unknown),
                "{label}: BRepHit but EnvelopeClear (unsafe)"
            );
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

    #[test]
    fn phase1332_exact_cylinder_vs_complex_conservative() {
        let _g = OCCT_LOCK.lock().unwrap();
        let dir = tool_assembly_cad_cache_dir().join("cov");
        let t0 = Instant::now();

        // Exact identical cylinders → ExactBRep
        let mut exact = catalogue_tool();
        attach_verified_cad_cylinder_assembly(&mut exact, &dir.join("exact")).unwrap();
        let e = tool_assembly_coverage_entry(&exact);
        assert_eq!(e.policy_class, CoveragePolicyClass::ExactBRep);
        assert_eq!(e.coverage, GeometryCoverage::ExactBrepContent);
        assert!(
            exact
                .assembly_cad
                .as_ref()
                .unwrap()
                .components
                .iter()
                .all(|c| {
                    matches!(
                        c.checked_geometry,
                        CheckedCollisionGeometry::ExactIdenticalCylinder
                    )
                })
        );

        // Box holder with proven enclosing cylinder → Conservative (not Exact)
        let cutting = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Cutting,
            "c_cons",
            0.0,
            20.0,
            3.0,
            1,
        )
        .unwrap();
        let shaft = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Shaft,
            "s_cons",
            20.0,
            40.0,
            4.0,
            1,
        )
        .unwrap();
        // Box 8×8×20 centered on axis → needs r≥√(32)≈5.66; use r=6
        let holder = materialize_box_component_conservative(
            &dir,
            ToolAssemblyCadKind::Holder,
            "h_box",
            dvec3(-4.0, -4.0, 40.0),
            dvec3(4.0, 4.0, 60.0),
            40.0,
            60.0,
            6.0,
            1,
        )
        .unwrap();
        assert_eq!(
            holder.checked_geometry,
            CheckedCollisionGeometry::ConservativeEnclosingCylinder
        );
        assert!(holder.enclosure_proven);
        let mut cons = catalogue_tool();
        cons.assembly_cad = Some(assemble_tool_cad(vec![cutting, shaft, holder], false).unwrap());
        let ce = tool_assembly_coverage_entry(&cons);
        assert_eq!(ce.policy_class, CoveragePolicyClass::ConservativeEnvelope);
        assert_ne!(ce.policy_class, CoveragePolicyClass::ExactBRep);

        // Explicit too-small claim → Unproven (helper may upgrade to certified envelope).
        let tiny_path = crate::cam::rest_machining::brep_collision::materialize_aabb_box_brep(
            &dir,
            "h_tiny",
            dvec3(-4.0, -4.0, 40.0),
            dvec3(4.0, 4.0, 60.0),
        )
        .unwrap();
        let tiny = bind_brep_with_enclosing_cylinder(
            &tiny_path,
            ToolAssemblyCadKind::Holder,
            DVec3::ZERO,
            DVec3::Z,
            40.0,
            60.0,
            2.0,
            None,
            1,
            1,
            false,
        )
        .unwrap();
        assert_eq!(tiny.checked_geometry, CheckedCollisionGeometry::Unproven);
        assert!(!tiny.enclosure_proven);

        write_line(
            "perf/coverage_class.txt",
            &format!(
                "seed={SEED}\nms={:.3}\nexact={:?}\ncons={:?}\n",
                t0.elapsed().as_secs_f64() * 1000.0,
                e.policy_class,
                ce.policy_class
            ),
        );
    }

    #[test]
    fn phase1332_differential_brep_vs_envelope_invariant() {
        let _g = OCCT_LOCK.lock().unwrap();
        let dir = art().join("diff");
        let _ = fs::create_dir_all(&dir);
        let tol = 1e-3;
        let mut rows = String::from("geometry,brep,envelope,fp_ok,note\n");

        // Obstacle: box at x=10..20
        let obst = materialize_aabb_box_brep(
            &dir,
            "obst",
            dvec3(10.0, -5.0, -5.0),
            dvec3(20.0, 5.0, 30.0),
        )
        .unwrap();

        let cases: Vec<(&str, PathBuf, f64, f64, f64, DVec3)> = {
            let mut v = Vec::new();
            // 1 Exact cylinder r=3 at origin — clear of obst
            let p1 = dir.join("cyl_exact.brep");
            assert!(write_cylinder_solid_brep(
                &p1,
                dvec3(0.0, 0.0, 0.0),
                DVec3::Z,
                3.0,
                20.0
            ));
            v.push(("exact_cyl_clear", p1, 0.0, 20.0, 3.0, DVec3::ZERO));

            // 2 Larger radius that hits obst (r=12 reaches x=12)
            let p2 = dir.join("cyl_fat.brep");
            assert!(write_cylinder_solid_brep(
                &p2,
                dvec3(0.0, 0.0, 0.0),
                DVec3::Z,
                12.0,
                20.0
            ));
            v.push(("cyl_radius_hit", p2, 0.0, 20.0, 12.0, DVec3::ZERO));

            // 3 Cone — use enclosing r = max base
            let p3 = dir.join("cone.brep");
            assert!(write_cone_solid_brep(&p3, 2.0, 8.0, 20.0));
            v.push(("cone_enclosing", p3, 0.0, 20.0, 8.0, DVec3::ZERO));

            // 4 Stepped: box wider at top (lateral overhang) — enclosing must cover corner
            let p4 = materialize_aabb_box_brep(
                &dir,
                "step",
                dvec3(-6.0, -6.0, 0.0),
                dvec3(6.0, 6.0, 20.0),
            )
            .unwrap();
            v.push(("stepped_box", p4, 0.0, 20.0, 9.0, DVec3::ZERO));

            // 5 Eccentric box (offset) — small centered envelope fails proof separately;
            //    differential uses oversized envelope that still may FP.
            let p5 = materialize_aabb_box_brep(
                &dir,
                "ecc",
                dvec3(2.0, -2.0, 0.0),
                dvec3(8.0, 2.0, 20.0),
            )
            .unwrap();
            v.push(("eccentric", p5, 0.0, 20.0, 12.0, DVec3::ZERO));

            // 6 Axial offset solid
            let p6 = materialize_aabb_box_brep(
                &dir,
                "axial",
                dvec3(-3.0, -3.0, 5.0),
                dvec3(3.0, 3.0, 25.0),
            )
            .unwrap();
            v.push(("axial_offset", p6, 5.0, 25.0, 5.0, DVec3::ZERO));

            v
        };

        for (name, solid, z0, z1, r, origin) in cases {
            let height = z1 - z0;
            let cyl_origin = dvec3(origin.x, origin.y, z0);
            let d_brep = dist_brep_brep(&solid, &obst, 0.0);
            let d_env = dist_cylinder_brep(&obst, cyl_origin, DVec3::Z, r, height, 0.0);
            let brep_c = class_from_dist(d_brep.status, d_brep.distance_mm, tol);
            let env_c = class_from_dist(d_env.status, d_env.distance_mm, tol);
            assert_envelope_safe(brep_c, env_c, name);
            let fp = matches!(brep_c, HitClass::Clear) && matches!(env_c, HitClass::Hit);
            rows.push_str(&format!(
                "{name},{brep_c:?},{env_c:?},{fp},brep_d={:.4} env_d={:.4}\n",
                d_brep.distance_mm, d_env.distance_mm
            ));
        }

        // Undersized envelope must not prove enclosure when solid sticks out.
        let (ok, _, msg) = prove_enclosure_surface_samples(
            &dir.join("step.brep"),
            DVec3::ZERO,
            0.0,
            20.0,
            2.0,
            ENCLOSURE_TOL_MM,
        )
        .unwrap();
        assert!(!ok, "undersized envelope must fail proof: {msg}");

        // Invalid / empty solid path → Unknown class path
        let bad = dir.join("missing.brep");
        let d_bad = dist_brep_brep(&bad, &obst, 0.0);
        assert_ne!(d_bad.status, BrepDistStatus::Ok);

        write_line("diff/results.csv", &rows);
        write_line(
            "diff/invariant.txt",
            "BRepHit => EnvelopeHit || EnvelopeUnknown\nEnvelopeHit + BRepClear = conservative FP (allowed)\n",
        );
    }

    #[test]
    fn phase1332_release_chain_and_stale() {
        let _g = OCCT_LOCK.lock().unwrap();
        let dir = tool_assembly_cad_cache_dir().join("release");

        // Heuristic + Clear → Limited
        let cat = catalogue_tool();
        let v = evaluate_coverage_policy(
            vec![tool_assembly_coverage_entry(&cat)],
            CollisionStatus::Clear,
        );
        assert_eq!(v.release_class(), ReleaseClass::AcceptedLimitedCoverage);

        // Exact CAD + Clear + machine Exact → Unrestricted via classical
        let mut exact = catalogue_tool();
        attach_verified_cad_cylinder_assembly(&mut exact, &dir).unwrap();
        let assessment = ClassicalExportAssessment {
            tool: Some(exact.clone()),
            tool_coverage: ClassicalToolCoverageKind::ExactBRep,
            workpiece_brep_present: true,
            machine_table: Some(exact_geo("Tisch", "MachineTable")),
            fixtures: vec![exact_geo("Fx", "Fixture")],
            collision: Some(CollisionStatus::Clear),
            machine_axis_ok: true,
        };
        let verdict = evaluate_classical_export_safety(&assessment);
        assert_eq!(verdict.release_class(), ReleaseClass::Unrestricted);

        // Conservative + Clear → Unrestricted allowed (ConservativelyCleared)
        let mut cons = catalogue_tool();
        let c = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Cutting,
            "rc",
            0.0,
            20.0,
            3.0,
            1,
        )
        .unwrap();
        let s = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Shaft,
            "rs",
            20.0,
            40.0,
            4.0,
            1,
        )
        .unwrap();
        let h = materialize_box_component_conservative(
            &dir,
            ToolAssemblyCadKind::Holder,
            "rh",
            dvec3(-4.0, -4.0, 40.0),
            dvec3(4.0, 4.0, 60.0),
            40.0,
            60.0,
            6.0,
            1,
        )
        .unwrap();
        cons.assembly_cad = Some(assemble_tool_cad(vec![c, s, h], false).unwrap());
        assert_eq!(
            cons.assembly_cad
                .as_ref()
                .unwrap()
                .classical_coverage_kind(),
            ClassicalToolCoverageKind::ConservativeEnclosureProven
        );
        let assessment_c = ClassicalExportAssessment {
            tool: Some(cons.clone()),
            tool_coverage: ClassicalToolCoverageKind::ConservativeEnclosureProven,
            workpiece_brep_present: true,
            machine_table: Some(exact_geo("Tisch", "MachineTable")),
            fixtures: vec![exact_geo("Fx", "Fixture")],
            collision: Some(CollisionStatus::Clear),
            machine_axis_ok: true,
        };
        let vc = evaluate_classical_export_safety(&assessment_c);
        assert_eq!(vc.release_class(), ReleaseClass::Unrestricted);
        // Must not silently become ExactBRep entry
        assert!(
            vc.entries
                .iter()
                .any(|e| e.policy_class == CoveragePolicyClass::ConservativeEnvelope)
        );

        // Unproven holder → Missing classical → Rejected
        let cyl =
            materialize_cylinder_brep(&dir, "u_holder", dvec3(0.0, 0.0, 40.0), DVec3::Z, 8.0, 20.0)
                .unwrap();
        // Bind with tiny radius → unproven
        let uh = bind_brep_with_enclosing_cylinder(
            &cyl,
            ToolAssemblyCadKind::Holder,
            DVec3::ZERO,
            DVec3::Z,
            40.0,
            60.0,
            0.5,
            None,
            1,
            1,
            false,
        )
        .unwrap();
        let mut unk = catalogue_tool();
        let c2 = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Cutting,
            "uc",
            0.0,
            20.0,
            3.0,
            1,
        )
        .unwrap();
        let s2 = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Shaft,
            "us",
            20.0,
            40.0,
            4.0,
            1,
        )
        .unwrap();
        unk.assembly_cad = Some(assemble_tool_cad(vec![c2, s2, uh], false).unwrap());
        let (cov, proven, _) = unk.assembly_cad.as_ref().unwrap().overall_coverage();
        assert!(!proven);
        assert_eq!(cov, GeometryCoverage::Unsupported);

        // Stale: change checked mode / envelope → digest changes
        let d0 = hash_cutting_tool_digest(&exact).unwrap();
        if let Some(asm) = exact.assembly_cad.as_mut() {
            asm.components[0].enclosing_radius_mm += 0.1;
            asm.components[0].checked_geometry =
                CheckedCollisionGeometry::ConservativeEnclosingCylinder;
            asm.assembly_digest =
                crate::cam::tool_assembly_cad::digest_tool_assembly_cad(asm).unwrap();
        }
        let d1 = hash_cutting_tool_digest(&exact).unwrap();
        assert_ne!(d0, d1);
        let _ = ENCLOSURE_ALGO_VERSION;
        let _ = AccessibilityContext::default();

        write_line(
            "stale/digest.txt",
            &format!("d0={}\nd1={}\nalgo_enc={ENCLOSURE_ALGO_VERSION}\n", d0, d1),
        );
    }

    #[test]
    fn phase1332_partial_missing_holder_and_gui_labels() {
        let _g = OCCT_LOCK.lock().unwrap();
        let dir = tool_assembly_cad_cache_dir().join("partial");
        let cutting = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Cutting,
            "pc",
            0.0,
            20.0,
            3.0,
            1,
        )
        .unwrap();
        let shaft = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Shaft,
            "ps",
            20.0,
            40.0,
            4.0,
            1,
        )
        .unwrap();
        let asm = assemble_tool_cad(vec![cutting, shaft], false).unwrap();
        let lines = asm.gui_lines();
        assert!(
            lines[0].contains("PartialCoverage") || lines.iter().any(|l| l.contains("fehlt")),
            "{lines:?}"
        );
        let mut t = catalogue_tool();
        t.assembly_cad = Some(asm);
        let e = tool_assembly_coverage_entry(&t);
        assert_eq!(e.policy_class, CoveragePolicyClass::PartialCoverage);

        // Catalogue GUI string path
        let cat = tool_assembly_coverage_entry(&catalogue_tool());
        assert_eq!(
            cat.policy_class,
            CoveragePolicyClass::HeuristicApproximation
        );

        write_line("gui/labels.txt", &lines.join("\n"));
    }
}

//! Phase 13.33 — certified CAD enclosure (AddOptimal), no sample-only Freigabe.
//! Seed 133300.

#[cfg(test)]
mod tests {
    use crate::cad::occt_cyl::brep_optimal_aabb_tip;
    use crate::cam::geometry_coverage_policy::{
        CoveragePolicyClass, evaluate_coverage_policy, tool_assembly_coverage_entry,
    };
    use crate::cam::job_identity::{GeometryCoverage, hash_cutting_tool_digest};
    use crate::cam::rest_machining::CollisionStatus;
    use crate::cam::rest_machining::brep_collision::materialize_aabb_box_brep;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::tool_assembly_cad::{
        CheckedCollisionGeometry, ENCLOSURE_ALGO_VERSION, ENCLOSURE_TOL_MM,
        ENCLOSURE_USES_SHAPE_TOLERANCE, ENCLOSURE_USES_TRIANGULATION, ToolAssemblyCadKind,
        assemble_tool_cad, attach_verified_cad_cylinder_assembly,
        bind_brep_with_enclosing_cylinder, certify_enclosing_cylinder, claimed_covers_certified,
        cylinder_from_certified_aabb, materialize_box_component_conservative,
        materialize_verified_cad_cylinder_component, prove_enclosure_surface_samples,
        tool_assembly_cad_cache_dir,
    };
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::ToolId;
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    static OCCT_LOCK: Mutex<()> = Mutex::new(());
    const SEED: u64 = 133_300;

    fn occt_lock() -> std::sync::MutexGuard<'static, ()> {
        OCCT_LOCK
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_33")
    }

    fn write_line(rel: &str, body: &str) {
        let p = art().join(rel);
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let _ = fs::write(p, body);
    }

    fn catalogue_tool() -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(33), "EM6", 6.0);
        t.flute_length = 40.0;
        t.overall_length = 80.0;
        t.kind = ToolKind::EndMill;
        t
    }

    #[test]
    fn phase1333_certified_exact_and_conservative() {
        let _g = occt_lock();
        let dir = tool_assembly_cad_cache_dir().join("cov");
        let t0 = Instant::now();

        let mut exact = catalogue_tool();
        attach_verified_cad_cylinder_assembly(&mut exact, &dir.join("exact")).unwrap();
        let e = tool_assembly_coverage_entry(&exact);
        assert_eq!(e.policy_class, CoveragePolicyClass::ExactBRep);
        assert!(ENCLOSURE_ALGO_VERSION >= 2);
        assert!(!ENCLOSURE_USES_TRIANGULATION);
        assert!(ENCLOSURE_USES_SHAPE_TOLERANCE);

        // Box holder with claim covering certified AABB → Conservative
        let cutting = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Cutting,
            "c",
            0.0,
            20.0,
            3.0,
            1,
        )
        .unwrap();
        let shaft = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Shaft,
            "s",
            20.0,
            40.0,
            4.0,
            1,
        )
        .unwrap();
        let holder = materialize_box_component_conservative(
            &dir,
            ToolAssemblyCadKind::Holder,
            "h",
            dvec3(-4.0, -4.0, 40.0),
            dvec3(4.0, 4.0, 60.0),
            40.0,
            60.0,
            8.0, // > √(32)≈5.66 + margin
            1,
        )
        .unwrap();
        assert_eq!(
            holder.checked_geometry,
            CheckedCollisionGeometry::ConservativeEnclosingCylinder
        );
        assert!(holder.enclosure_proven);
        assert!(holder.certified_aabb.is_some());
        assert_eq!(holder.enclosure_algo_version, ENCLOSURE_ALGO_VERSION);

        let mut cons = catalogue_tool();
        cons.assembly_cad = Some(assemble_tool_cad(vec![cutting, shaft, holder], false).unwrap());
        let ce = tool_assembly_coverage_entry(&cons);
        assert_eq!(ce.policy_class, CoveragePolicyClass::ConservativeEnvelope);

        // Explicit too-small claim on an existing solid → Unproven (no silent under-envelope).
        let box_path = crate::cam::rest_machining::brep_collision::materialize_aabb_box_brep(
            &dir,
            "tinybox",
            dvec3(-4.0, -4.0, 40.0),
            dvec3(4.0, 4.0, 60.0),
        )
        .unwrap();
        let tiny = bind_brep_with_enclosing_cylinder(
            &box_path,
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

        write_line(
            "perf/cert.txt",
            &format!(
                "seed={SEED}\nms={:.3}\nexact={:?}\ncons={:?}\n",
                t0.elapsed().as_secs_f64() * 1000.0,
                e.policy_class,
                ce.policy_class
            ),
        );
    }

    #[test]
    fn phase1333_sampling_counterexample_not_freigabe() {
        let _g = occt_lock();
        let dir = art().join("counter");
        let _ = fs::create_dir_all(&dir);

        // Solid: wide box. Certified envelope needs r ≥ √(2*5²)=√50≈7.07.
        let solid =
            materialize_aabb_box_brep(&dir, "wide", dvec3(-5.0, -5.0, 0.0), dvec3(5.0, 5.0, 10.0))
                .unwrap();

        let (bb, cert_r, cert_z0, cert_z1, gap, msg) =
            certify_enclosing_cylinder(&solid, DVec3::ZERO, ENCLOSURE_TOL_MM).unwrap();
        assert!(
            cert_r >= 7.0,
            "certified r should cover box corners: r={cert_r} bb={bb:?} {msg}"
        );

        // Under-claim that still passes *some* wire samples near origin-ish faces
        // but does NOT cover the certified envelope.
        let under_r = 3.0;
        assert!(!claimed_covers_certified(
            under_r,
            cert_z0,
            cert_z1,
            cert_r,
            cert_z0,
            cert_z1,
            ENCLOSURE_TOL_MM
        ));

        // Diagnostic sampling may or may not catch corners depending on wire density;
        // Freigabe must use certificate only.
        let (_sample_ok, n, sample_msg) = prove_enclosure_surface_samples(
            &solid,
            DVec3::ZERO,
            0.0,
            10.0,
            under_r,
            ENCLOSURE_TOL_MM,
        )
        .unwrap();
        let _ = (n, sample_msg);

        let bound = bind_brep_with_enclosing_cylinder(
            &solid,
            ToolAssemblyCadKind::Holder,
            DVec3::ZERO,
            DVec3::Z,
            0.0,
            10.0,
            under_r,
            None,
            1,
            1,
            false,
        )
        .unwrap();
        assert_eq!(
            bound.checked_geometry,
            CheckedCollisionGeometry::Unproven,
            "under-claim must not become ConservativeEnvelope"
        );
        assert!(!bound.enclosure_proven);

        // Adequate claim → Conservative
        let ok = bind_brep_with_enclosing_cylinder(
            &solid,
            ToolAssemblyCadKind::Holder,
            DVec3::ZERO,
            DVec3::Z,
            cert_z0,
            cert_z1,
            cert_r,
            None,
            1,
            1,
            false,
        )
        .unwrap();
        assert_eq!(
            ok.checked_geometry,
            CheckedCollisionGeometry::ConservativeEnclosingCylinder
        );

        // Synthetic “samples all inside, surface outside certificate”:
        // pick under_r that covers only a subset of face-wire points near axes.
        // Certificate still rejects.
        write_line(
            "counter/sampling.txt",
            &format!(
                "cert_r={cert_r:.6}\nunder_r={under_r}\ngap={gap:.6}\nbound={:?}\nok={:?}\n",
                bound.checked_geometry, ok.checked_geometry
            ),
        );
    }

    #[test]
    fn phase1333_aabb_math_and_fingerprint() {
        let _g = occt_lock();
        let dir = art().join("math");
        let _ = fs::create_dir_all(&dir);

        // Analytic box [-3,-4,1]..[5,2,9]
        let bb = Aabb {
            min: dvec3(-3.0, -4.0, 1.0),
            max: dvec3(5.0, 2.0, 9.0),
        };
        let (r, z0, z1) = cylinder_from_certified_aabb(&bb, 0.0);
        let expect_r = 5.0_f64.hypot(4.0); // max(|x|)=5, max(|y|)=4
        assert!((r - expect_r).abs() < 1e-9);
        assert!((z0 - 1.0).abs() < 1e-12);
        assert!((z1 - 9.0).abs() < 1e-12);

        let path = materialize_aabb_box_brep(&dir, "anal", bb.min, bb.max).unwrap();
        let aabb = brep_optimal_aabb_tip(&path, DVec3::ZERO, false, true);
        assert!(aabb.ok);
        assert!(!aabb.used_triangulation);
        assert!(aabb.used_shape_tolerance);

        let mut a = catalogue_tool();
        attach_verified_cad_cylinder_assembly(&mut a, &dir.join("fp")).unwrap();
        let d0 = hash_cutting_tool_digest(&a).unwrap();
        if let Some(asm) = a.assembly_cad.as_mut() {
            asm.components[0].enclosure_algo_version = 99;
            asm.assembly_digest =
                crate::cam::tool_assembly_cad::digest_tool_assembly_cad(asm).unwrap();
        }
        let d1 = hash_cutting_tool_digest(&a).unwrap();
        assert_ne!(d0, d1, "algo version must stale digest");

        // Heuristic + Clear remains Limited
        let v = evaluate_coverage_policy(
            vec![tool_assembly_coverage_entry(&catalogue_tool())],
            CollisionStatus::Clear,
        );
        assert_eq!(
            v.release_class(),
            crate::cam::geometry_coverage_policy::ReleaseClass::AcceptedLimitedCoverage
        );

        write_line(
            "math/aabb.txt",
            &format!("r={r}\nz0={z0}\nz1={z1}\nd0={d0}\nd1={d1}\n"),
        );
    }

    #[test]
    fn phase1333_gui_and_partial() {
        let _g = occt_lock();
        let dir = tool_assembly_cad_cache_dir().join("gui");
        let c = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Cutting,
            "gc",
            0.0,
            20.0,
            3.0,
            1,
        )
        .unwrap();
        let s = materialize_verified_cad_cylinder_component(
            &dir,
            ToolAssemblyCadKind::Shaft,
            "gs",
            20.0,
            40.0,
            4.0,
            1,
        )
        .unwrap();
        let asm = assemble_tool_cad(vec![c, s], false).unwrap();
        let lines = asm.gui_lines();
        assert!(
            lines
                .iter()
                .any(|l| l.contains("PartialCoverage") || l.contains("fehlt")),
            "{lines:?}"
        );
        let mut t = catalogue_tool();
        t.assembly_cad = Some(asm);
        assert_eq!(
            tool_assembly_coverage_entry(&t).coverage,
            GeometryCoverage::PartialCoverage
        );

        // Exact GUI wording
        let mut ex = catalogue_tool();
        attach_verified_cad_cylinder_assembly(&mut ex, &dir.join("ex")).unwrap();
        let gl = ex.assembly_cad.as_ref().unwrap().gui_lines();
        assert!(
            gl[0].contains("ExactBRep") || gl[0].contains("identisch"),
            "{gl:?}"
        );
        write_line("gui/lines.txt", &gl.join("\n"));
    }
}

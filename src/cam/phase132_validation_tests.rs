//! Phase 13.2 — transactional preflight, tool-size gates, stale/gouge safety.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::rest_machining::{
        Connectivity, RestCandidateReject, RestMachiningPreflightStatus, RestMachiningStatus,
        evaluate_rest_candidates, extract_rest_components, preflight_existing_toolpath,
        run_rest_preflight, safe_erode_mm,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve, compare_rest_to_target,
        resolve_target_geometry,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{OperationId, ToolId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use opencascade::primitives::Shape;
    use std::io::Write;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase13_2")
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

    fn import_shape(shape: &Shape) -> (CadDocument, Scene) {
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

    fn run_cmp(
        rest: &RestVolume3D,
        stock: &StockBox,
        doc: &CadDocument,
        scene: &Scene,
    ) -> crate::cam::rest_material_compare::RestMaterialComparison {
        let body_ids = match resolve_target_geometry(doc, None) {
            TargetGeometryResolve::Ok { body_ids } => body_ids,
            other => panic!("{other:?}"),
        };
        compare_rest_to_target(
            rest,
            stock,
            doc,
            scene,
            &body_ids,
            CompareOptions {
                brep_tol_mm: BREP_CLASSIFY_TOL_MM,
                collect_overlay: false,
                sample_exterior_insufficient: true,
            },
        )
        .unwrap()
    }

    fn endmill(id: u64, diameter: f64, flute: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("EM{diameter}"), diameter);
        t.flute_length = flute;
        t.overall_length = flute + 20.0;
        t.kind = ToolKind::EndMill;
        t
    }

    /// Side-slab rest fixture (finished 0–20×20×10, stock 0–30×20×10).
    fn side_slab() -> (CadDocument, Scene, StockBox, RestVolume3D) {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        (doc, scene, stock, rest)
    }

    /// Narrow strip rest (~4 mm wide) — large tools must fail.
    fn narrow_strip() -> (CadDocument, Scene, StockBox, RestVolume3D) {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(26.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 48);
        (doc, scene, stock, rest)
    }

    #[test]
    fn phase132_safe_erode_is_two_r_plus_pad() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let cell = rest.cell_size();
        let pad = 0.5 * cell.x.max(cell.y);
        for d in [2.0, 4.0, 6.0, 10.0] {
            let e = safe_erode_mm(d, &rest);
            assert!(
                (e - (d + pad)).abs() < 1e-9,
                "Ø{d}: erode={e} expected {}",
                d + pad
            );
        }
        write_line(
            "erode_audit.txt",
            &format!("pad={pad:.4} cell={:?} ok", cell),
        );
    }

    #[test]
    fn phase132_tool_diameters_2_4_6_10() {
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools: Vec<_> = [2.0, 4.0, 6.0, 10.0]
            .iter()
            .enumerate()
            .map(|(i, &d)| endmill(100 + i as u64, d, 25.0))
            .collect();
        let body = doc.bodies[0].id;
        let rep = evaluate_rest_candidates(&comps.components, &rest, &tools, body, DVec3::Z);
        for d in [2.0, 4.0, 6.0, 10.0] {
            let c = rep
                .candidates
                .iter()
                .find(|c| c.tool_diameter_mm == Some(d))
                .expect("candidate for diameter");
            write_line(
                "tool_sizes.txt",
                &format!(
                    "d={d} status={:?} reject={:?} erode={:?}",
                    c.status, c.reject, c.erode_mm
                ),
            );
            // Rest width ≈ 10 mm; erode(10)=10+pad ≈ 10.75 → 2*erode > width → ToolTooLarge.
            if d >= 10.0 {
                assert!(
                    matches!(
                        c.status,
                        RestMachiningStatus::ToolTooLarge
                            | RestMachiningStatus::InsufficientSafeRegion
                    ),
                    "Ø{d} must be rejected for ~10mm slab, got {:?}",
                    c.status
                );
            }
        }
        // At least Ø2 must be feasible on the wide slab.
        assert!(
            rep.candidates.iter().any(|c| {
                c.tool_diameter_mm == Some(2.0)
                    && matches!(
                        c.status,
                        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                    )
            }),
            "Ø2 must be feasible"
        );
    }

    #[test]
    fn phase132_a_accepted_commit_reduces_remaining() {
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(2, 2.0, 25.0)];
        let body = doc.bodies[0].id;
        let rep = evaluate_rest_candidates(&comps.components, &rest, &tools, body, DVec3::Z);
        let cand = rep
            .candidates
            .iter()
            .find(|c| {
                matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
            })
            .expect("feasible");
        let t0 = Instant::now();
        let pkg = run_rest_preflight(
            cand,
            0,
            &rest,
            &stock,
            &tools[0],
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            OperationId(13201),
            ToolpathId(13202),
        )
        .unwrap();
        write_line(
            "a_accept.txt",
            &format!(
                "status={:?} rem {:.1}→{:.1} gouge {:.1}→{:.1} feed={} total_ms={:.1} cow={}",
                pkg.preflight.status,
                pkg.preflight.remaining_before_mm3,
                pkg.preflight.remaining_after_mm3,
                pkg.preflight.gouge_before_mm3,
                pkg.preflight.gouge_after_mm3,
                pkg.preflight.feed_points,
                pkg.preflight.total_ms,
                pkg.preflight.cow_shared_after_clone
            ),
        );
        assert!(
            pkg.preflight.status.is_accepted(),
            "expected accepted, got {:?}",
            pkg.preflight.status
        );
        assert!(pkg.preflight.removed_remaining_mm3 > rest.cell_volume_mm3() * 0.5);
        assert!(pkg.preflight.gouge_after_mm3 <= pkg.preflight.gouge_before_mm3 + 1e-9);
        // Active Occupancy unchanged until commit.
        assert_eq!(
            rest.occupancy_content_fingerprint(),
            pkg.occupancy_fingerprint
        );
        // Commit simulation: apply on clone and match preflight remaining class reduction.
        let tp = pkg.toolpath.as_ref().unwrap();
        let (after, _, _) =
            crate::cam::rest_machining::simulate_rest_toolpath(&rest, tp, &tools[0]);
        let cmp_after = run_cmp(&after, &stock, &doc, &scene);
        assert!(
            (cmp_after.remaining_material_volume - pkg.preflight.remaining_after_mm3).abs() < 1.0
        );
        assert!(cmp_after.gouge_cells <= cmp.gouge_cells);
        let _ = t0;
    }

    #[test]
    fn phase132_b_gouge_path_rejected_occupancy_unchanged() {
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let before_bits = rest.occupancy_snapshot();
        let before_fp = rest.occupancy_content_fingerprint();
        let before_rev = rest.occupancy_revision();
        let tool = endmill(9, 6.0, 25.0);
        // Intentional path straight through the finished solid (Soll).
        let tp = Toolpath::new(
            ToolpathId(13210),
            "gouge",
            vec![
                ToolpathPoint::xyz(dvec3(5.0, 10.0, 15.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(5.0, 10.0, 5.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(15.0, 10.0, 5.0), MotionType::Feed),
            ],
        );
        let pf = preflight_existing_toolpath(
            &rest,
            &stock,
            &tool,
            &tp,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
        )
        .unwrap();
        write_line(
            "b_gouge.txt",
            &format!(
                "status={:?} gouge {:.1}→{:.1} rem {:.1}→{:.1}",
                pf.status,
                pf.gouge_before_mm3,
                pf.gouge_after_mm3,
                pf.remaining_before_mm3,
                pf.remaining_after_mm3
            ),
        );
        assert_eq!(
            pf.status,
            RestMachiningPreflightStatus::RejectedGougeIncrease
        );
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);
        assert_eq!(rest.occupancy_revision(), before_rev);
        assert_eq!(rest.occupancy_snapshot(), before_bits);
    }

    #[test]
    fn phase132_c_no_material_reduction() {
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let tool = endmill(3, 2.0, 25.0);
        // Rapid-only / air above stock — no carve of RemainingMaterial.
        let tp = Toolpath::new(
            ToolpathId(13211),
            "air",
            vec![
                ToolpathPoint::xyz(dvec3(25.0, 10.0, 50.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(28.0, 10.0, 50.0), MotionType::Rapid),
            ],
        );
        let pf = preflight_existing_toolpath(
            &rest,
            &stock,
            &tool,
            &tp,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
        )
        .unwrap();
        write_line("c_noreduce.txt", &format!("status={:?}", pf.status));
        assert!(matches!(
            pf.status,
            RestMachiningPreflightStatus::RejectedInvalidToolpath
                | RestMachiningPreflightStatus::RejectedNoMaterialReduction
        ));
    }

    #[test]
    fn phase132_d_tool_too_large_narrow() {
        let (doc, scene, stock, rest) = narrow_strip();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        assert!(!comps.components.is_empty());
        let tools = vec![endmill(4, 2.0, 25.0), endmill(5, 10.0, 25.0)];
        let body = doc.bodies[0].id;
        let rep = evaluate_rest_candidates(&comps.components, &rest, &tools, body, DVec3::Z);
        let big = rep
            .candidates
            .iter()
            .find(|c| c.tool_diameter_mm == Some(10.0))
            .unwrap();
        write_line(
            "d_tool_large.txt",
            &format!("status={:?} reject={:?}", big.status, big.reject),
        );
        assert!(
            matches!(
                big.status,
                RestMachiningStatus::ToolTooLarge | RestMachiningStatus::InsufficientSafeRegion
            ) || matches!(
                big.reject,
                Some(RestCandidateReject::ToolTooLarge { .. })
                    | Some(RestCandidateReject::InsufficientSafeRegion { .. })
            ),
            "Ø10 on ~4mm strip must fail"
        );
        // Smaller tool may or may not be feasible depending on pad — must not invent path for Ø10.
        assert!(!matches!(big.status, RestMachiningStatus::Feasible));
    }

    #[test]
    fn phase132_e_stale_input_rejected() {
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(6, 2.0, 25.0)];
        let body = doc.bodies[0].id;
        let rep = evaluate_rest_candidates(&comps.components, &rest, &tools, body, DVec3::Z);
        let mut cand = rep.candidates[0].clone();
        // Corrupt fingerprint → stale.
        cand.source_fingerprint.occupancy_revision =
            cand.source_fingerprint.occupancy_revision.wrapping_add(99);
        let pkg = run_rest_preflight(
            &cand,
            0,
            &rest,
            &stock,
            &tools[0],
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            OperationId(13220),
            ToolpathId(13221),
        )
        .unwrap();
        write_line("e_stale.txt", &format!("status={:?}", pkg.preflight.status));
        assert_eq!(
            pkg.preflight.status,
            RestMachiningPreflightStatus::RejectedStaleInput
        );
        assert!(pkg.toolpath.is_none());
    }

    #[test]
    fn phase132_f_boundary_uncertain_not_silent() {
        // When after diagnosis raises BoundaryUncertain without clear rem reduction → reject.
        let (doc, scene, stock, rest) = side_slab();
        let before = run_cmp(&rest, &stock, &doc, &scene);
        let mut after = before.clone();
        after.boundary_uncertain_cells = before.boundary_uncertain_cells + 10;
        after.boundary_uncertain_volume =
            after.boundary_uncertain_cells as f64 * after.cell_volume_mm3;
        // No rem reduction.
        after.remaining_material_volume = before.remaining_material_volume;
        after.remaining_material_cells = before.remaining_material_cells;
        let fp = crate::cam::rest_machining::RestMaterialFingerprint::from_comparison(&before);
        let (status, notes) =
            crate::cam::rest_machining::evaluate_preflight_diagnosis(&before, &after, 0, fp);
        write_line(
            "f_boundary.txt",
            &format!("status={:?} notes={notes:?}", status),
        );
        assert_eq!(
            status,
            RestMachiningPreflightStatus::RejectedBoundaryUncertain
        );
        let _ = (doc, scene, stock, rest, before);
    }

    #[test]
    fn phase132_g_aba_fingerprint_gate() {
        let (doc, scene, stock, mut rest_a) = side_slab();
        let cmp_a = run_cmp(&rest_a, &stock, &doc, &scene);
        let fp_a = rest_a.occupancy_content_fingerprint();
        let rev_a = rest_a.occupancy_revision();
        // Mutate to B.
        let tool = endmill(7, 2.0, 25.0);
        let tp = Toolpath::new(
            ToolpathId(13230),
            "b",
            vec![
                ToolpathPoint::xyz(dvec3(25.0, 10.0, 12.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(25.0, 10.0, 5.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(28.0, 10.0, 5.0), MotionType::Feed),
            ],
        );
        let _ = rest_a.apply_toolpath_append(
            &tp,
            1.0,
            1.0,
            DVec3::Z,
            crate::cam::heightfield::RemovalProfile::from_tool(&tool),
            tool.flute_length,
        );
        let fp_b = rest_a.occupancy_content_fingerprint();
        assert_ne!(fp_a, fp_b);
        // Preflight package captured under A must not apply to B.
        assert!(fp_b != fp_a || rest_a.occupancy_revision() != rev_a);
        let comps = extract_rest_components(&cmp_a, &rest_a, Connectivity::Faces6);
        // Diagnosis A vs Occupancy B → component extract may fail grid match or FP.
        // Stale gate: fingerprint from cmp_a must not match current rest.
        assert_ne!(cmp_a.occupancy_fingerprint, fp_b);
        write_line(
            "g_aba.txt",
            &format!(
                "fp_a={fp_a:#x} fp_b={fp_b:#x} extract_err={}",
                comps.is_err()
            ),
        );
        let _ = (doc, scene, stock);
    }

    #[test]
    fn phase132_perf_preflight_breakdown() {
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(8, 2.0, 25.0)];
        let t_cand = Instant::now();
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand_ms = t_cand.elapsed().as_secs_f64() * 1000.0;
        let cand = rep
            .candidates
            .iter()
            .find(|c| {
                matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
            })
            .expect("feasible");
        let pkg = run_rest_preflight(
            cand,
            0,
            &rest,
            &stock,
            &tools[0],
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            OperationId(13240),
            ToolpathId(13241),
        )
        .unwrap();
        write_line(
            "perf.txt",
            &format!(
                "cand_ms={cand_ms:.2} gen={:.2} val={:.2} cow={:.2} sim={:.2} diag={:.2} \
                 total={:.2} isolated_bytes={} cow_shared={}",
                pkg.preflight.generate_ms,
                pkg.preflight.validate_ms,
                pkg.preflight.cow_snapshot_ms,
                pkg.preflight.simulate_ms,
                pkg.preflight.diagnose_ms,
                pkg.preflight.total_ms,
                pkg.preflight.isolated_storage_bytes,
                pkg.preflight.cow_shared_after_clone
            ),
        );
        assert!(pkg.preflight.cow_shared_after_clone);
    }
}

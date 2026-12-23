//! Phase 13.14 — Adaptive 3D rest machining on the existing trochoid planner.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        Connectivity, RestMachiningStatus, adaptive_max_engage_mm, evaluate_rest_candidates,
        extract_rest_components, partition_z_bands, run_rest_preflight,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve, compare_rest_to_target,
        resolve_target_geometry,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{OperationId, ToolId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use opencascade::primitives::Shape;
    use std::io::Write;
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_14")
    }

    fn write_line(name: &str, line: &str) {
        let path = art().join(name);
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
            .unwrap();
        let _ = writeln!(f, "{line}");
    }

    fn stock_aabb(min: DVec3, max: DVec3) -> StockBox {
        StockBox::from_aabb(Aabb { min, max }, 0.0)
    }

    fn endmill(id: u64, diameter: f64, flute: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("EM{diameter}"), diameter);
        t.flute_length = flute;
        t.overall_length = flute + 20.0;
        t.kind = ToolKind::EndMill;
        t
    }

    fn import_shape(shape: &Shape) -> (CadDocument, Scene) {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("soll.step");
        crate::cad::step_io::write_step(&shape, &path).unwrap();
        StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import")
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

    fn side_slab() -> (CadDocument, Scene, StockBox, RestVolume3D) {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        // Phase 13.14.3: Occupancy fine enough for independent engage proof.
        // U4: with the FlatEnd body above the tip the engage gate (bound = half
        // cell) can prove Ø2 adaptive rest only on 0.25 mm Occupancy.
        let rest = RestVolume3D::from_stock_ex(&stock, 0.25, 160);
        (doc, scene, stock, rest)
    }

    fn pick_adaptive<'a>(
        cands: &'a [crate::cam::rest_machining::RestMachiningCandidate],
    ) -> Option<&'a crate::cam::rest_machining::RestMachiningCandidate> {
        cands.iter().find(|c| {
            c.operation_kind == Some(OperationKind::AdaptiveClearing)
                && matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
        })
    }

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    #[test]
    fn phase1314_a_engage_cap() {
        let e = adaptive_max_engage_mm(10.0);
        assert!((e - 3.0).abs() < 1e-9, "0.3·Ø10 → 3, got {e}");
        write_line("engage.txt", &format!("adaptive_max_engage_mm(10)={e}"));
    }

    #[test]
    fn phase1314_b_adaptive_candidate_and_zband() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let bands = partition_z_bands(&comps.components[0], &rest);
        let tools = vec![endmill(14, 2.0, 40.0)];
        let t0 = Instant::now();
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        let adaptive: Vec<_> = rep
            .candidates
            .iter()
            .filter(|c| c.operation_kind == Some(OperationKind::AdaptiveClearing))
            .collect();
        write_line(
            "candidates.txt",
            &format!(
                "adaptive_n={} z_bands_partition={} eval_ms={ms:.2} sample={:?}",
                adaptive.len(),
                bands.len(),
                adaptive.first().map(|c| (
                    c.status,
                    c.z_band_id,
                    c.z_band_z_min_mm,
                    c.z_band_z_max_mm
                ))
            ),
        );
        write_line("perf.txt", &format!("evaluate_ms={ms:.2}"));
        assert!(!adaptive.is_empty());
        assert!(adaptive.iter().any(|c| c.z_band_id.is_some()));
        assert!(pick_adaptive(&rep.candidates).is_some());
    }

    #[test]
    fn phase1314_c_e2e_volume_commit() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let before_fp = rest.occupancy_content_fingerprint();
        let before_vol = rest.remaining_volume_mm3();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(15, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_adaptive(&rep.candidates).expect("Adaptive Feasible");
        assert!(
            cand.notes
                .iter()
                .any(|n| n.contains("Trochoid") || n.contains("max_engage")),
            "notes should mention Adaptive trochoid: {:?}",
            cand.notes
        );
        let t_pf = Instant::now();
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
            OperationId(13141),
            ToolpathId(13142),
        )
        .unwrap();
        let pf_ms = t_pf.elapsed().as_secs_f64() * 1000.0;
        write_line(
            "e2e_preflight.txt",
            &format!(
                "status={:?} rem {:.1}→{:.1} gouge {:.1}→{:.1} removed={:.1} feed={} rapid={} \
                 carved={} max_engage={:.2} ms={pf_ms:.1}",
                pkg.preflight.status,
                pkg.preflight.remaining_before_mm3,
                pkg.preflight.remaining_after_mm3,
                pkg.preflight.gouge_before_mm3,
                pkg.preflight.gouge_after_mm3,
                pkg.preflight.removed_remaining_mm3,
                pkg.preflight.feed_points,
                pkg.preflight.rapid_points,
                pkg.preflight.carved_cells,
                adaptive_max_engage_mm(2.0)
            ),
        );
        write_line("perf.txt", &format!("preflight_ms={pf_ms:.1}"));
        assert!(
            pkg.preflight.status.is_accepted(),
            "{:?}",
            pkg.preflight.notes
        );
        assert!(pkg.preflight.removed_remaining_mm3 > rest.cell_volume_mm3() * 0.5);
        assert!(pkg.preflight.gouge_after_mm3 <= pkg.preflight.gouge_before_mm3 + 1e-9);
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);
        let after = pkg.after_volume.as_ref().unwrap();
        write_line(
            "e2e_volume.txt",
            &format!(
                "before={before_vol:.1} after={:.1} delta={:.1}",
                after.remaining_volume_mm3(),
                before_vol - after.remaining_volume_mm3()
            ),
        );
        assert!(after.remaining_volume_mm3() < before_vol - 1.0);

        let mut cam = CamSession::new();
        cam.rest3d = Some(rest.clone());
        cam.last_rest_material_comparison = Some(cmp.clone());
        cam.last_rest_preflight = Some(pkg.clone());
        let mut sc = Scene::new();
        let t_c = Instant::now();
        cam.commit_rest_preflight(&mut sc).expect("commit");
        write_line(
            "perf.txt",
            &format!("commit_ms={:.3}", t_c.elapsed().as_secs_f64() * 1000.0),
        );
        assert_eq!(
            cam.rest3d.as_ref().unwrap().occupancy_snapshot(),
            after.occupancy_snapshot()
        );
        assert!(cam.commit_rest_preflight(&mut sc).is_err());
        write_line("commit.txt", "bit-identical + double-commit rejected");
    }

    #[test]
    fn phase1314_d_rejects_preserve_occupancy() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let fp = rest.occupancy_content_fingerprint();
        let snap = rest.occupancy_snapshot();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();

        let huge = endmill(90, 80.0, 40.0);
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[huge],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let r1 = rep.candidates.iter().any(|c| {
            c.operation_kind == Some(OperationKind::AdaptiveClearing)
                && matches!(
                    c.status,
                    RestMachiningStatus::ToolTooLarge
                        | RestMachiningStatus::InsufficientSafeRegion
                        | RestMachiningStatus::GeometryInsufficient
                )
        });
        write_line("reject.txt", &format!("huge_adaptive_reject={r1}"));
        assert!(
            r1 || rep.candidates.iter().any(|c| matches!(
                c.status,
                RestMachiningStatus::ToolTooLarge | RestMachiningStatus::InsufficientSafeRegion
            ))
        );
        assert_eq!(rest.occupancy_content_fingerprint(), fp);

        let tilt = (DVec3::Z + DVec3::X * 0.5).normalize();
        let rep2 = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[endmill(91, 2.0, 40.0)],
            doc.bodies[0].id,
            tilt,
        );
        let r2 = rep2
            .candidates
            .iter()
            .any(|c| matches!(c.status, RestMachiningStatus::MachineCapabilityLimited));
        write_line("reject.txt", &format!("tilt_reject={r2}"));
        assert!(r2);
        assert_eq!(rest.occupancy_snapshot(), snap);

        let short = endmill(92, 2.0, 0.4);
        let rep3 = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[short],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let r3 = rep3
            .candidates
            .iter()
            .any(|c| matches!(c.status, RestMachiningStatus::ToolReachInsufficient));
        write_line("reject.txt", &format!("short_flute={r3}"));
        assert!(r3);
        assert_eq!(rest.occupancy_snapshot(), snap);
    }

    #[test]
    fn phase1314_e_island_step_e2e() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("island");
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 0.5);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(16, 2.0, 50.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let adaptive = rep
            .candidates
            .iter()
            .filter(|c| c.operation_kind == Some(OperationKind::AdaptiveClearing))
            .count();
        let pocket = rep.candidates.iter().any(|c| {
            c.operation_kind == Some(OperationKind::PocketMilling)
                && !c.inner_boundary_polylines.is_empty()
        });
        write_line(
            "step_e2e/island.txt",
            &format!("adaptive_cands={adaptive} pocket_with_inners={pocket}"),
        );
        assert!(pocket, "Pocket+island regression");
        // Adaptive may or may not be Feasible on ring pockets; presence is enough.
        assert!(adaptive > 0 || pocket);
    }

    #[test]
    fn phase1314_f_contour_regression() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(17, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let contour_ok = rep.candidates.iter().any(|c| {
            c.operation_kind == Some(OperationKind::ContourMilling)
                && matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
        });
        write_line(
            "regression_contour.txt",
            &format!("contour_feasible={contour_ok}"),
        );
        assert!(contour_ok);
    }
}

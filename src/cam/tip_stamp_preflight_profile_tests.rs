//! Phase 13.17 — tip-stamp make_mut-once A/B, preflight stage profile.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        Connectivity, RestMachiningStatus, evaluate_rest_candidates, extract_rest_components,
        generate_rest_toolpath_with_hf, run_rest_preflight, simulate_rest_toolpath_profiled,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve, compare_rest_to_target,
        set_incremental_diagnose,
    };
    use crate::cam::rest_volume3d::{
        RestVolume3D, set_stamp_make_mut_once, set_stamp_tight_candidates,
    };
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
        crate::cam::cache_dir().join("phase13_17")
    }

    fn write_line(dir: &str, name: &str, line: &str) {
        let p = art().join(dir);
        let _ = std::fs::create_dir_all(&p);
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(p.join(name))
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
        let body_ids = match crate::cam::rest_material_compare::resolve_target_geometry(doc, None) {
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
        let rest = RestVolume3D::from_stock_ex(&stock, 0.5, 96);
        (doc, scene, stock, rest)
    }

    fn pick_adaptive(
        cands: &[crate::cam::rest_machining::RestMachiningCandidate],
    ) -> Option<&crate::cam::rest_machining::RestMachiningCandidate> {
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
    fn a_stamp_ab_bit_identical() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_incremental_diagnose(true);
        let (doc, scene, stock, rest) = side_slab();
        let before_fp = rest.occupancy_content_fingerprint();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(170, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_adaptive(&rep.candidates).expect("adaptive");
        let (_op, job) = crate::cam::rest_machining::build_rest_toolpath_job(
            cand,
            &tools[0],
            Some(stock.aabb),
            OperationId(1700),
        )
        .unwrap();
        let floor = cand.z_band_z_min_mm;
        let (tp, _gen, _, _) =
            generate_rest_toolpath_with_hf(&job, ToolpathId(1701), Some(&rest), floor, 64).unwrap();

        set_stamp_make_mut_once(false);
        let t0 = Instant::now();
        let (a_vol, a_ms, a_carved, a_prof) =
            simulate_rest_toolpath_profiled(&rest, &tp, &tools[0]);
        let a_wall = t0.elapsed().as_secs_f64() * 1000.0;

        set_stamp_make_mut_once(true);
        let t1 = Instant::now();
        let (b_vol, b_ms, b_carved, b_prof) =
            simulate_rest_toolpath_profiled(&rest, &tp, &tools[0]);
        let b_wall = t1.elapsed().as_secs_f64() * 1000.0;

        assert_eq!(a_carved, b_carved);
        assert_eq!(
            a_vol.occupancy_snapshot(),
            b_vol.occupancy_snapshot(),
            "occupied[] must be element-wise identical"
        );
        assert_eq!(
            a_vol.occupancy_content_fingerprint(),
            b_vol.occupancy_content_fingerprint()
        );
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);

        // Diagnose classes identical on both after volumes
        let body_ids = &cmp.target_geometry_id.body_ids;
        let opts = CompareOptions {
            brep_tol_mm: BREP_CLASSIFY_TOL_MM,
            collect_overlay: false,
            sample_exterior_insufficient: true,
        };
        let ca = crate::cam::rest_material_compare::compare_rest_to_target_reuse_prior(
            &cmp, &a_vol, &stock, &doc, body_ids, opts,
        )
        .unwrap();
        let cb = crate::cam::rest_material_compare::compare_rest_to_target_reuse_prior(
            &cmp, &b_vol, &stock, &doc, body_ids, opts,
        )
        .unwrap();
        assert_eq!(ca.cell_classes, cb.cell_classes);

        write_line(
            "logs",
            "ab_stamp.txt",
            &format!(
                "A_legacy make_mut_once=false carved={a_carved} sim_ms={a_ms:.1} wall={a_wall:.1} {}\n\
                 B_opt make_mut_once=true carved={b_carved} sim_ms={b_ms:.1} wall={b_wall:.1} {}\n\
                 snap_eq=true classes_eq=true",
                a_prof.format_line(),
                b_prof.format_line()
            ),
        );
        set_stamp_make_mut_once(true);
    }

    /// The same check on a coarse 0.5 mm grid (the fine one:
    /// occupancy_remaining_balance_tests).
    #[test]
    fn b_coarse_preflight_and_commit() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_incremental_diagnose(true);
        set_stamp_make_mut_once(true);
        set_stamp_tight_candidates(true);
        let (doc, scene, stock, rest) = side_slab();
        let before_fp = rest.occupancy_content_fingerprint();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(171, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_adaptive(&rep.candidates).expect("adaptive");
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
            OperationId(1710),
            ToolpathId(1711),
        )
        .unwrap();
        assert!(
            pkg.preflight.status.is_accepted(),
            "{:?}",
            pkg.preflight.notes
        );
        assert!(pkg.preflight.volume_metrics.sim_make_mut_calls > 0);
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);

        let mut cam = CamSession::new();
        cam.rest3d = Some(rest.clone());
        cam.last_rest_material_comparison = Some(cmp.clone());
        cam.last_rest_preflight = Some(pkg.clone());
        cam.commit_rest_preflight(&mut Scene::new()).unwrap();
        assert_eq!(
            cam.rest3d.as_ref().unwrap().occupancy_snapshot(),
            pkg.after_volume.as_ref().unwrap().occupancy_snapshot()
        );
    }
}

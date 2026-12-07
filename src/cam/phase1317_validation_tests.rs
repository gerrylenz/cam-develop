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
    use crate::cam::rest_volume3d::{RestVolume3D, set_stamp_make_mut_once};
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
    fn phase1317_a_stamp_ab_bit_identical() {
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

    #[test]
    fn phase1317_b_preflight_profile_and_cow() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_incremental_diagnose(true);
        set_stamp_make_mut_once(true);
        let (doc, scene, stock, rest) = side_slab();
        let before_fp = rest.occupancy_content_fingerprint();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(171, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_adaptive(&rep.candidates).expect("adaptive");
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
            OperationId(1710),
            ToolpathId(1711),
        )
        .unwrap();
        let wall = t0.elapsed().as_secs_f64() * 1000.0;
        let pf = &pkg.preflight;
        let vm = &pf.volume_metrics;
        write_line(
            "logs",
            "preflight_profile.txt",
            &format!(
                "status={:?} wall={wall:.1} gen={:.1} val={:.1} engage_ref={:.1} access={:.1} \
                 cow={:.1} sim={:.1} diag={:.1} total={:.1} mode={:?} \
                 tips={} visited={} cleared={} make_mut={} carve_geom={:.1} \
                 feed={} rapid={} carved={} subdiv={:?} sdf=not_in_path octree=not_in_path",
                pf.status,
                pf.generate_ms,
                pf.validate_ms,
                vm.engage_ref_ms,
                pf.accessibility_ms,
                pf.cow_snapshot_ms,
                pf.simulate_ms,
                pf.diagnose_ms,
                pf.total_ms,
                vm.diagnose_mode,
                vm.sim_tip_stamps,
                vm.sim_cells_visited,
                vm.sim_cells_cleared,
                vm.sim_make_mut_calls,
                vm.sim_carve_geom_ms,
                pf.feed_points,
                pf.rapid_points,
                pf.carved_cells,
                pf.swept_subdivisions
            ),
        );
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);

        if pf.status.is_accepted() {
            let mut cam = CamSession::new();
            cam.rest3d = Some(rest.clone());
            cam.last_rest_material_comparison = Some(cmp.clone());
            cam.last_rest_preflight = Some(pkg.clone());
            let mut sc = Scene::new();
            cam.commit_rest_preflight(&mut sc).unwrap();
            assert_eq!(
                cam.rest3d.as_ref().unwrap().occupancy_snapshot(),
                pkg.after_volume.as_ref().unwrap().occupancy_snapshot()
            );
            write_line("logs", "cow.txt", "Accepted commit bit-identical OK");
        }

        let _ = std::fs::write(
            art().join("PERFORMANCE_PROFILE.md"),
            format!(
                "# PERFORMANCE_PROFILE — Phase 13.16/17 debug side_slab\n\n\
                 See `logs/preflight_profile.txt`.\n\n\
                 wall={wall:.1} ms status={:?}\n\
                 generate={:.1} engage_ref={:.1} accessibility={:.1} simulate={:.1} diagnose={:.1}\n\
                 tips={} visited={} cleared={} make_mut={}\n\
                 SDF/Octree: not_in_path\n",
                pf.status,
                pf.generate_ms,
                vm.engage_ref_ms,
                pf.accessibility_ms,
                pf.simulate_ms,
                pf.diagnose_ms,
                vm.sim_tip_stamps,
                vm.sim_cells_visited,
                vm.sim_cells_cleared,
                vm.sim_make_mut_calls
            ),
        );
    }

    #[test]
    fn phase1317_c_write_audits() {
        let _ = std::fs::write(
            art().join("ARCHITECTURE_AUDIT.md"),
            "# ARCHITECTURE_AUDIT — Phase 13.17\n\n\
             Preflight: generate → engage-ref (Adaptive) → validate → accessibility → \
             COW probe → simulate Tip-Stamps → incremental diagnose → gate.\n\n\
             Occupancy updates: FlatEnd tip stamps via `carve_flat_cylinder` → \
             `carve_finite_cylinder_segment` (CenterInside, finite cylinder).\n\
             Rapid: no carve. Shaft/holder: not in carve path.\n\
             SDF/Octree: not_in_path.\n",
        );
        let _ = std::fs::write(
            art().join("STAMP_AUDIT.md"),
            "# STAMP_AUDIT — Phase 13.17\n\n\
             Tip-Stamp = FlatEnd finite cylinder tip→tip−flute·axis, R = tool radius \
             (CenterInside: cell center test).\n\
             Feed sampling: step = min(½·cell, max(0.2·R, 0.15)).\n\
             Per stamp: AABB pad = R+cell_max; skip empty cells; clear on hit.\n\
             Union of clears is order-independent for final occupied[].\n\
             Optimization: one `Arc::make_mut` per stamp AABB walk (not per cleared cell).\n\
             No merging of neighbouring stamps without geometric identity proof.\n",
        );
        let _ = std::fs::write(
            art().join("OCCUPANCY_AUDIT.md"),
            "# OCCUPANCY_AUDIT — Phase 13.17\n\n\
             Authoritative: occupied[]. Writes only on COW copy during preflight.\n\
             make_mut-once changes borrow organisation only — A/B snapshot identical.\n",
        );
        let _ = std::fs::write(
            art().join("OPTIMIZATION.md"),
            "# OPTIMIZATION — Phase 13.17\n\n\
             **Implemented:** stamp `Arc::make_mut` once per AABB walk (`set_stamp_make_mut_once`).\n\
             **Not implemented:** multi-tip batch merge (no identity proof without O(tips×cells) risk).\n\
             Diagnose reuse from 13.16 retained.\n",
        );
    }
}

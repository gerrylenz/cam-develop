//! Phase 13.18 — tight CenterInside candidates + Z scanline A/B.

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
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve,
        compare_rest_to_target_reuse_prior, set_incremental_diagnose,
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
        crate::cam::cache_dir().join("phase13_18")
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
        crate::cam::rest_material_compare::compare_rest_to_target(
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
    fn phase1318_a_tight_candidates_ab() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_incremental_diagnose(true);
        set_stamp_make_mut_once(true);
        let (doc, scene, stock, rest) = side_slab();
        let before_fp = rest.occupancy_content_fingerprint();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(180, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_adaptive(&rep.candidates).expect("adaptive");
        let (_op, job) = crate::cam::rest_machining::build_rest_toolpath_job(
            cand,
            &tools[0],
            Some(stock.aabb),
            OperationId(1800),
        )
        .unwrap();
        let floor = cand.z_band_z_min_mm;
        let (tp, _, _, _) =
            generate_rest_toolpath_with_hf(&job, ToolpathId(1801), Some(&rest), floor, 64).unwrap();

        let mut times_a = Vec::new();
        let mut times_b = Vec::new();
        let mut last_a = None;
        let mut last_b = None;

        for trial in 0..3 {
            set_stamp_tight_candidates(false);
            let t0 = Instant::now();
            let (a_vol, a_ms, a_carved, a_prof) =
                simulate_rest_toolpath_profiled(&rest, &tp, &tools[0]);
            times_a.push(t0.elapsed().as_secs_f64() * 1000.0);
            write_line(
                "logs",
                "ab_candidates.txt",
                &format!(
                    "trial={trial} A_legacy_pad tight=false carved={a_carved} sim_ms={a_ms:.1} {}",
                    a_prof.format_line()
                ),
            );

            set_stamp_tight_candidates(true);
            let t1 = Instant::now();
            let (b_vol, b_ms, b_carved, b_prof) =
                simulate_rest_toolpath_profiled(&rest, &tp, &tools[0]);
            times_b.push(t1.elapsed().as_secs_f64() * 1000.0);
            write_line(
                "logs",
                "ab_candidates.txt",
                &format!(
                    "trial={trial} B_tight_scan tight=true carved={b_carved} sim_ms={b_ms:.1} {}",
                    b_prof.format_line()
                ),
            );

            assert_eq!(a_carved, b_carved);
            assert_eq!(a_vol.occupancy_snapshot(), b_vol.occupancy_snapshot());
            assert_eq!(
                a_vol.occupancy_content_fingerprint(),
                b_vol.occupancy_content_fingerprint()
            );
            assert!(
                b_prof.cells_visited <= a_prof.cells_visited,
                "tight must not visit more cells"
            );
            last_a = Some((a_vol, a_prof, a_ms));
            last_b = Some((b_vol, b_prof, b_ms));
        }

        let (a_vol, a_prof, _) = last_a.unwrap();
        let (b_vol, b_prof, _) = last_b.unwrap();
        let body_ids = &cmp.target_geometry_id.body_ids;
        let opts = CompareOptions {
            brep_tol_mm: BREP_CLASSIFY_TOL_MM,
            collect_overlay: false,
            sample_exterior_insufficient: true,
        };
        let ca =
            compare_rest_to_target_reuse_prior(&cmp, &a_vol, &stock, &doc, body_ids, opts).unwrap();
        let cb =
            compare_rest_to_target_reuse_prior(&cmp, &b_vol, &stock, &doc, body_ids, opts).unwrap();
        assert_eq!(ca.cell_classes, cb.cell_classes);
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);

        times_a.sort_by(|x, y| x.partial_cmp(y).unwrap());
        times_b.sort_by(|x, y| x.partial_cmp(y).unwrap());
        write_line(
            "logs",
            "ab_candidates.txt",
            &format!(
                "median_A={:.1} median_B={:.1} visited_A={} visited_B={} omitted_B={} geom_A={} geom_B={}",
                times_a[1],
                times_b[1],
                a_prof.cells_visited,
                b_prof.cells_visited,
                b_prof.candidates_omitted,
                a_prof.cells_tested_geom,
                b_prof.cells_tested_geom
            ),
        );

        let _ = std::fs::write(
            art().join("AB_VALIDATION.md"),
            format!(
                "# AB_VALIDATION — Phase 13.18\n\n\
                 A = legacy pad R+cell; B = tight R+ε + Z scanline.\n\n\
                 occupied[] identical · classes identical · carved identical.\n\
                 median sim wall A={:.1} ms B={:.1} ms\n\
                 visited A={} B={} (omitted≈{})\n\
                 See `logs/ab_candidates.txt`.\n",
                times_a[1],
                times_b[1],
                a_prof.cells_visited,
                b_prof.cells_visited,
                b_prof.candidates_omitted
            ),
        );
        set_stamp_tight_candidates(true);
    }

    #[test]
    fn phase1318_b_preflight_profile_cow() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_incremental_diagnose(true);
        set_stamp_tight_candidates(true);
        set_stamp_make_mut_once(true);
        let (doc, scene, stock, rest) = side_slab();
        let before_fp = rest.occupancy_content_fingerprint();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(181, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_adaptive(&rep.candidates).expect("adaptive");
        let mut walls = Vec::new();
        let mut last = None;
        for trial in 0..3 {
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
                OperationId(1810 + trial),
                ToolpathId(1811 + trial),
            )
            .unwrap();
            let wall = t0.elapsed().as_secs_f64() * 1000.0;
            walls.push(wall);
            let pf = &pkg.preflight;
            write_line(
                "logs",
                "preflight_profile.txt",
                &format!(
                    "trial={trial} status={:?} wall={wall:.1} engage={:.1} access={:.1} sim={:.1} \
                     diag={:.1} tips={} visited={} cleared={} make_mut={} carve_geom={:.1}",
                    pf.status,
                    pf.volume_metrics.engage_ref_ms,
                    pf.accessibility_ms,
                    pf.simulate_ms,
                    pf.diagnose_ms,
                    pf.volume_metrics.sim_tip_stamps,
                    pf.volume_metrics.sim_cells_visited,
                    pf.volume_metrics.sim_cells_cleared,
                    pf.volume_metrics.sim_make_mut_calls,
                    pf.volume_metrics.sim_carve_geom_ms
                ),
            );
            last = Some(pkg);
        }
        walls.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let pkg = last.unwrap();
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);
        if pkg.preflight.status.is_accepted() {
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
        write_line(
            "logs",
            "preflight_profile.txt",
            &format!("median_wall={:.1} walls={walls:?}", walls[1]),
        );
        let _ = std::fs::write(
            art().join("PERFORMANCE_PROFILE.md"),
            format!(
                "# PERFORMANCE_PROFILE — Phase 13.18\n\n\
                 Debug side_slab median preflight wall={:.1} ms (3 trials).\n\
                 See `logs/preflight_profile.txt`, `logs/ab_candidates.txt`.\n\
                 Engage measured separately; not modified.\n\
                 SDF/Octree: not_in_path.\n",
                walls[1]
            ),
        );
    }

    #[test]
    fn phase1318_c_docs() {
        // Do not clobber fuller hand-written artefacts if already present.
        for (name, body) in [
            (
                "STAMP_GEOMETRY.md",
                "# STAMP_GEOMETRY — Phase 13.18\n\n\
                 FlatEnd: finite cylinder tip→tip−flute·Â, CenterInside on cell centres.\n\
                 Predicate: `point_in_finite_cylinder` (`rest_volume3d.rs`).\n\
                 Legacy search pad: R+cell_max. Tight: R+1e-9 (centres ⊆ segment⊕ball).\n\
                 Z-aligned: XY circle scanline on centres; still runs exact predicate.\n\
                 See full audit in this file if expanded by the phase run.\n",
            ),
            (
                "CANDIDATE_GENERATION.md",
                "# CANDIDATE_GENERATION — Phase 13.18\n\n\
                 Proof: centre ∈ cylinder ⇒ centre ∈ AABB(a,b) expanded by R.\n\
                 `cell_range_for_aabb` inclusive + monotonic ⇒ no missed centres.\n\
                 Z-scan: omit iy/ix only when centre radial² > R²(+ulp).\n\
                 Flag: `set_stamp_tight_candidates`.\n",
            ),
            (
                "ARCHITECTURE_AUDIT.md",
                "# ARCHITECTURE_AUDIT — Phase 13.18\n\n\
                 Only candidate generation for FlatEnd finite-cylinder stamps changed.\n\
                 Engage decision unchanged. Diagnose 13.16 unchanged. SDF/Octree not_in_path.\n",
            ),
        ] {
            let p = art().join(name);
            if p.exists() {
                continue;
            }
            let _ = std::fs::write(p, body);
        }
    }
}

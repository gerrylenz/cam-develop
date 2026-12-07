//! Phase 13.16 — incremental diagnose, A/B occupancy identity, preflight instrumentation.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        Connectivity, RestMachiningStatus, evaluate_rest_candidates, extract_rest_components,
        run_rest_preflight,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve, compare_rest_to_target,
        compare_rest_to_target_reuse_prior, prior_diagnose_reusable, set_incremental_diagnose,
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
        crate::cam::cache_dir().join("phase13_16")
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
        let body_ids = match resolve_bodies(doc) {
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

    fn resolve_bodies(doc: &CadDocument) -> TargetGeometryResolve {
        crate::cam::rest_material_compare::resolve_target_geometry(doc, None)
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
    fn phase1316_a_incremental_bit_identical() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let before = run_cmp(&rest, &stock, &doc, &scene);
        let body_ids = before.target_geometry_id.body_ids.clone();
        assert!(prior_diagnose_reusable(
            &before, &rest, &stock, &body_ids, &doc
        ));

        // Synthetic carve a few remaining cells (x>20 overhang).
        let mut after = rest.clone();
        let mut carved = 0usize;
        for iz in 0..after.nz {
            for iy in 0..after.ny {
                for ix in 0..after.nx {
                    let c = after.cell_center(ix, iy, iz);
                    if c.x > 22.0 && c.x < 28.0 && after.is_occupied(ix, iy, iz) {
                        after.set_occupied(ix, iy, iz, false);
                        carved += 1;
                    }
                }
            }
        }
        assert!(carved > 0);

        let opts = CompareOptions {
            brep_tol_mm: BREP_CLASSIFY_TOL_MM,
            collect_overlay: false,
            sample_exterior_insufficient: true,
        };
        set_incremental_diagnose(false);
        let t0 = Instant::now();
        let full = compare_rest_to_target(&after, &stock, &doc, &scene, &body_ids, opts).unwrap();
        let full_ms = t0.elapsed().as_secs_f64() * 1000.0;

        set_incremental_diagnose(true);
        let t1 = Instant::now();
        let incr =
            compare_rest_to_target_reuse_prior(&before, &after, &stock, &doc, &body_ids, opts)
                .unwrap();
        let incr_ms = t1.elapsed().as_secs_f64() * 1000.0;

        assert_eq!(full.cell_classes, incr.cell_classes);
        assert_eq!(full.remaining_material_cells, incr.remaining_material_cells);
        assert_eq!(full.gouge_cells, incr.gouge_cells);
        assert_eq!(full.insufficient_stock_cells, incr.insufficient_stock_cells);
        assert_eq!(full.boundary_uncertain_cells, incr.boundary_uncertain_cells);
        assert_eq!(
            full.outside_original_stock_cells,
            incr.outside_original_stock_cells
        );
        assert_eq!(
            full.exterior_insufficient_cells,
            incr.exterior_insufficient_cells
        );
        assert_eq!(
            after.occupancy_content_fingerprint(),
            incr.occupancy_fingerprint
        );

        write_line(
            "logs",
            "ab_diagnose.txt",
            &format!(
                "carved={carved} full_ms={full_ms:.1} incr_ms={incr_ms:.1} \
                 classify_full={:.1} classify_incr={:.1} classes_eq=true rem={} gouge={}",
                full.classify_ms, incr.classify_ms, full.remaining_material_cells, full.gouge_cells
            ),
        );
        let _ = std::fs::write(
            art().join("REST_COMPARISON_AUDIT.md"),
            format!(
                "# REST_COMPARISON_AUDIT — Phase 13.16\n\n\
                 Classification is per-cell (virgin, current, brep) — no neighbour dependency.\n\
                 Incremental reuses implied B-Rep from prior classes + exterior from prior.\n\n\
                 A/B synthetic carve: classes **identical**.\n\
                 full_ms={full_ms:.1} incr_ms={incr_ms:.1}\n\
                 See `logs/ab_diagnose.txt`.\n"
            ),
        );
        set_incremental_diagnose(true);
    }

    #[test]
    fn phase1316_b_ab_preflight_occupancy() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let before_fp = rest.occupancy_content_fingerprint();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(160, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_adaptive(&rep.candidates).expect("adaptive");

        let run = |lazy_diag: bool, label: &str| {
            set_incremental_diagnose(lazy_diag);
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
                OperationId(1600),
                ToolpathId(1601),
            )
            .unwrap();
            let wall = t0.elapsed().as_secs_f64() * 1000.0;
            let pf = &pkg.preflight;
            let after_fp = pkg
                .after_volume
                .as_ref()
                .map(|v| v.occupancy_content_fingerprint());
            let after_snap = pkg.after_volume.as_ref().map(|v| v.occupancy_snapshot());
            write_line(
                "logs",
                "ab_preflight.txt",
                &format!(
                    "{label}|incr_diag={lazy_diag}|status={:?}|sim={:.1}|diag={:.1}|total={:.1}|wall={wall:.1}|\
                     mode={:?}|classify={:.1}|carved={}|rem_after={:.1}|gouge_after={:.1}|after_fp={after_fp:?}",
                    pf.status,
                    pf.simulate_ms,
                    pf.diagnose_ms,
                    pf.total_ms,
                    pf.volume_metrics.diagnose_mode,
                    pf.volume_metrics.diagnose_classify_ms,
                    pf.carved_cells,
                    pf.remaining_after_mm3,
                    pf.gouge_after_mm3
                ),
            );
            (
                pf.status,
                after_fp,
                after_snap,
                pf.remaining_after_mm3,
                pf.gouge_after_mm3,
                pf.insufficient_after_mm3,
                pf.boundary_after_mm3,
                pf.simulate_ms,
                pf.diagnose_ms,
                pf.total_ms,
                pf.volume_metrics.diagnose_mode.clone(),
            )
        };

        let a = run(false, "A_full_diagnose");
        let b = run(true, "B_incremental_diagnose");
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);
        assert_eq!(a.0, b.0, "status must match");
        assert_eq!(a.1, b.1, "after occupancy fingerprint must match");
        assert_eq!(a.2, b.2, "after occupancy snapshot must match");
        assert!((a.3 - b.3).abs() < 1e-9);
        assert!((a.4 - b.4).abs() < 1e-9);
        assert!((a.5 - b.5).abs() < 1e-9);
        assert!((a.6 - b.6).abs() < 1e-9);

        if a.0.is_accepted() {
            let mut cam = CamSession::new();
            cam.rest3d = Some(rest.clone());
            cam.last_rest_material_comparison = Some(cmp.clone());
            set_incremental_diagnose(true);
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
                OperationId(1602),
                ToolpathId(1603),
            )
            .unwrap();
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
            art().join("AB_VALIDATION.md"),
            format!(
                "# AB_VALIDATION — Phase 13.16\n\n\
                 A = full B-Rep diagnose; B = incremental reuse.\n\n\
                 | Metric | A | B |\n|---|---:|---:|\n\
                 | status | {:?} | {:?} |\n\
                 | simulate_ms | {:.1} | {:.1} |\n\
                 | diagnose_ms | {:.1} | {:.1} |\n\
                 | total_ms | {:.1} | {:.1} |\n\
                 | mode | {:?} | {:?} |\n\
                 | occupancy_fp | match | match |\n\
                 | volumes | match | match |\n\n\
                 See `logs/ab_preflight.txt`.\n",
                a.0, b.0, a.7, b.7, a.8, b.8, a.9, b.9, a.10, b.10
            ),
        );
        let _ = std::fs::write(
            art().join("COW_COMMIT.md"),
            "# COW_COMMIT — Phase 13.16\n\nPreflight/Commit unverändert.\n\
             Source-Fingerprint während Preflight unverändert.\n\
             Accepted ⇒ committed == after_volume.\nSee `logs/cow.txt`.\n",
        );
        set_incremental_diagnose(true);
    }

    #[test]
    fn phase1316_c_write_audits() {
        let _ = std::fs::write(
            art().join("OCCUPANCY_AUDIT.md"),
            "# OCCUPANCY_AUDIT — Phase 13.16\n\n\
             Sim: `apply_toolpath_append` → lokale AABB Tip-Stamps (Cutting only).\n\
             Source Occupancy unverändert; Mutation nur auf COW-Kopie.\n\
             SDF/Octree: **not_in_path**.\n\
             Inkrementelle Sim-Hülle: bereits lokal; keine weitere Verkleinerung ohne Beweis.\n",
        );
        let _ = std::fs::write(
            art().join("SIMULATION_AUDIT.md"),
            "# SIMULATION_AUDIT — Phase 13.16\n\n\
             FlatEnd flute capped to ½·cell_z (`rest_simulation_flute_mm`).\n\
             Tip sampling step ≤ ½·cell. Overlapping AABB walks — correct, redundant work OK.\n\
             Engage-Carve (Adaptive) ist separat und nicht bit-identisch zur Sim-Flute.\n\
             Optimierung Schwerpunkt: Diagnose-Reuse, nicht Stamp-Semantik ändern.\n",
        );
        let _ = std::fs::write(
            art().join("OPTIMIZATION.md"),
            "# OPTIMIZATION — Phase 13.16\n\n\
             **Inkrementelle RestMaterialComparison** (Default on):\n\
             - B-Rep aus Prior-Klassen rekonstruiert (`brep_class_implied_by_deviation`)\n\
             - Exterior-Insufficient aus Prior\n\
             - Zelllokale `classify_cell` mit neuer Occupancy\n\n\
             Invariant: `cell_classes` und Occupancy bit-identisch zu Full-Diagnose.\n\
             SDF/Octree unberührt (`not_in_path`).\n",
        );
        let _ = std::fs::write(
            art().join("PERFORMANCE_BASELINE.md"),
            "# PERFORMANCE_BASELINE — Phase 13.16\n\n\
             13.15 GUI: Preflight 33366 ms · subdiv 0.\n\
             13.14.3 GUI: 47166 ms · subdiv 5.37e6.\n\
             Kosten nach 13.15: Simulation + Diagnose + Accessibility.\n\
             Messwerte: `logs/ab_preflight.txt`, GUI sync.\n",
        );
    }
}

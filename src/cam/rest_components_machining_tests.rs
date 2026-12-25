//! Phase 13.1 — Restmaterial components + rest machining via existing CAM engine.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::rest_machining::{
        Connectivity, RestMachiningStatus, build_rest_toolpath_job, evaluate_rest_candidates,
        extract_rest_components, generate_rest_toolpath, simulate_rest_toolpath,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, StockDeviationClass, TargetGeometryResolve,
        classify_cell, compare_rest_to_target, resolve_target_geometry,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};

    use crate::cad::occt_cyl::BrepPointClass;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, OperationId, ToolId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use opencascade::primitives::Shape;
    use std::io::Write;
    use std::path::{Path, PathBuf};
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase13_1")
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

    fn import_step(path: &Path) -> (CadDocument, Scene) {
        StepImporter::new(OcctKernel::new())
            .import(path, 0.2)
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

    fn endmill(diameter: f64, flute: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(42), "EM", diameter);
        t.flute_length = flute;
        t.overall_length = flute + 20.0;
        t.kind = ToolKind::EndMill;
        t
    }

    /// Fixture A — one clear remaining region.
    #[test]
    fn a_single_component() {
        let finished = Shape::box_from_corners(dvec3(5.0, 5.0, 0.0), dvec3(25.0, 25.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 12.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let rep = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        write_line(
            "fixture_a.txt",
            &format!(
                "n={} cells={} vol={:.1} centroid={:?} ms={:.2}",
                rep.components.len(),
                rep.components.first().map(|c| c.cell_count).unwrap_or(0),
                rep.components.first().map(|c| c.volume_mm3).unwrap_or(0.0),
                rep.components.first().map(|c| c.centroid),
                rep.extract_ms
            ),
        );
        assert_eq!(
            rep.components.len(),
            1,
            "frame of rest is one 6-connected solid"
        );
        let c = &rep.components[0];
        assert_eq!(c.cell_count, cmp.remaining_material_cells);
        assert!((c.volume_mm3 - cmp.remaining_material_volume).abs() < 1e-6);
        assert!(c.centroid.x > 10.0 && c.centroid.x < 20.0);
    }

    /// Fixture B — two separated rest blobs.
    #[test]
    fn b_two_components() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 10.0, 4.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 32);
        let mut classes =
            vec![StockDeviationClass::OutsideOriginalStock as u8; rest.nx * rest.ny * rest.nz];
        // Blob A at low X, blob B at high X — gap of empty cells.
        for iz in 0..rest.nz {
            for iy in 0..rest.ny.min(4) {
                for ix in 0..3 {
                    let i = rest.cell_linear_index(ix, iy, iz);
                    classes[i] = StockDeviationClass::RemainingMaterial as u8;
                }
                for ix in (rest.nx - 3)..rest.nx {
                    let i = rest.cell_linear_index(ix, iy, iz);
                    classes[i] = StockDeviationClass::RemainingMaterial as u8;
                }
            }
        }
        let mut cmp = run_cmp(
            &rest,
            &stock,
            &import_shape(&Shape::box_from_corners(
                dvec3(0.0, 0.0, 0.0),
                dvec3(1.0, 1.0, 1.0),
            ))
            .0,
            &Scene::new(),
        );
        // Override with synthetic classes for connectivity (grid already matches).
        let n_rem = classes
            .iter()
            .filter(|&&c| c == StockDeviationClass::RemainingMaterial as u8)
            .count();
        cmp.cell_classes = classes;
        cmp.remaining_material_cells = n_rem;
        cmp.grid = [rest.nx, rest.ny, rest.nz];
        cmp.cell_volume_mm3 = rest.cell_volume_mm3();
        cmp.occupancy_fingerprint = rest.occupancy_content_fingerprint();
        cmp.occupancy_revision = rest.occupancy_revision();
        let rep = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        write_line(
            "fixture_b.txt",
            &format!(
                "n={} cells={:?}",
                rep.components.len(),
                rep.components
                    .iter()
                    .map(|c| c.cell_count)
                    .collect::<Vec<_>>()
            ),
        );
        assert_eq!(rep.components.len(), 2);
    }

    /// Fixture C — diagonal only → two components under Faces6.
    #[test]
    fn c_diagonal_two_components() {
        // Covered by unit test in components.rs; repeat for phase131 suite.
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(6.0, 6.0, 2.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 16);
        let mut classes =
            vec![StockDeviationClass::OutsideOriginalStock as u8; rest.nx * rest.ny * rest.nz];
        classes[rest.cell_linear_index(1, 1, 0)] = StockDeviationClass::RemainingMaterial as u8;
        classes[rest.cell_linear_index(2, 2, 0)] = StockDeviationClass::RemainingMaterial as u8;
        let mut cmp = crate::cam::rest_material_compare::RestMaterialComparison {
            source_stock_id: cmp_stock_id(),
            target_geometry_id: crate::cam::rest_material_compare::TargetGeometryId {
                body_ids: vec![BodyId(1)],
                brep_fingerprint: 1,
            },
            occupancy_fingerprint: rest.occupancy_content_fingerprint(),
            occupancy_revision: rest.occupancy_revision(),
            remaining_material_cells: 2,
            gouge_cells: 0,
            correct_material_cells: 0,
            correctly_removed_cells: 0,
            insufficient_stock_cells: 0,
            boundary_uncertain_cells: 0,
            outside_original_stock_cells: 0,
            remaining_material_volume: 2.0 * rest.cell_volume_mm3(),
            gouge_volume: 0.0,
            insufficient_stock_volume: 0.0,
            boundary_uncertain_volume: 0.0,
            cell_volume_mm3: rest.cell_volume_mm3(),
            grid: [rest.nx, rest.ny, rest.nz],
            e_max_mm: 0.0,
            classified_cells: classes.len(),
            exterior_insufficient_cells: 0,
            classify_ms: 0.0,
            total_ms: 0.0,
            cell_classes: classes,
            overlay_points: Vec::new(),
        };
        let _ = &mut cmp;
        let rep = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        write_line("fixture_c.txt", &format!("n={}", rep.components.len()));
        assert_eq!(rep.components.len(), 2);
    }

    fn cmp_stock_id() -> crate::cam::rest_material_compare::SourceStockId {
        crate::cam::rest_material_compare::SourceStockId {
            aabb_min_q: [0; 3],
            aabb_max_q: [1; 3],
            shape_kind: 0,
        }
    }

    /// Fixture D — pocket_island: rest components without bridging via AABB.
    #[test]
    fn d_pocket_island_components() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 2.0);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let rep = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        write_line(
            "fixture_d.txt",
            &format!(
                "n={} rem_cells={} gouge={}",
                rep.components.len(),
                cmp.remaining_material_cells,
                cmp.gouge_cells
            ),
        );
        assert!(cmp.remaining_material_cells > 0);
        assert_eq!(cmp.gouge_cells, 0);
        let total: usize = rep.components.iter().map(|c| c.cell_count).sum();
        assert_eq!(total, cmp.remaining_material_cells);
        // No component may list gouge/insufficient classes (by construction).
        for c in &rep.components {
            for &lin in &c.cell_indices {
                let cl = StockDeviationClass::from_u8(cmp.cell_classes[lin]).unwrap();
                assert!(cl.is_rest_machining_source());
            }
        }
    }

    /// Fixture E — tilted pocket: 3-axis only, no 3+2 unlock.
    #[test]
    fn e_tilt_no_3plus2() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9/pocket_tilt_20.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 2.0);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let rep = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(8.0, 30.0)];
        let body = doc.bodies[0].id;
        let cands = evaluate_rest_candidates(&rep.components, &rest, &tools, body, DVec3::Z);
        write_line(
            "fixture_e.txt",
            &format!(
                "comps={} cands={} statuses={:?}",
                rep.components.len(),
                cands.candidates.len(),
                cands
                    .candidates
                    .iter()
                    .map(|c| c.status)
                    .collect::<Vec<_>>()
            ),
        );
        // Approach is forced +Z — must not invent indexed setups as executable.
        for c in &cands.candidates {
            if let Some(
                crate::cam::rest_machining::RestCandidateReject::MachineCapabilityLimited {
                    ..
                },
            ) = &c.reject
            {
                // ok
            }
            assert!(
                !matches!(c.status, RestMachiningStatus::Feasible)
                    || c.approach.dot(DVec3::Z) > 0.9,
                "feasible candidate must use +Z spindle"
            );
        }
    }

    /// Fixture F — no remaining material.
    #[test]
    fn f_no_rest_components() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 32);
        // Clear everything outside finished (identical → clear nothing needed);
        // mark all remaining outside soll as cleared analytically.
        for iz in 0..rest.nz {
            for iy in 0..rest.ny {
                for ix in 0..rest.nx {
                    // finished fills stock — leave occupied.
                    let _ = (ix, iy, iz);
                }
            }
        }
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        // With identical stock==finished, remaining should be ~0 (boundary maybe).
        let rep = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        write_line(
            "fixture_f.txt",
            &format!(
                "rem_cells={} comps={} uncertain={}",
                cmp.remaining_material_cells,
                rep.components.len(),
                cmp.boundary_uncertain_cells
            ),
        );
        assert_eq!(rep.components.len(), 0, "no remaining → no rest ops");
        let _ = rest;
    }

    /// Fixture G — gouge / insufficient never enter rest components.
    #[test]
    fn g_gouge_and_insufficient_excluded() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 4.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 16);
        let mut classes =
            vec![StockDeviationClass::OutsideOriginalStock as u8; rest.nx * rest.ny * rest.nz];
        // One remaining, one gouge, one insufficient.
        classes[rest.cell_linear_index(1, 1, 0)] = StockDeviationClass::RemainingMaterial as u8;
        classes[rest.cell_linear_index(2, 1, 0)] = StockDeviationClass::Gouge as u8;
        classes[rest.cell_linear_index(3, 1, 0)] = StockDeviationClass::InsufficientStock as u8;
        classes[rest.cell_linear_index(4, 1, 0)] = StockDeviationClass::BoundaryUncertain as u8;
        let cmp = crate::cam::rest_material_compare::RestMaterialComparison {
            source_stock_id: cmp_stock_id(),
            target_geometry_id: crate::cam::rest_material_compare::TargetGeometryId {
                body_ids: vec![BodyId(1)],
                brep_fingerprint: 1,
            },
            occupancy_fingerprint: rest.occupancy_content_fingerprint(),
            occupancy_revision: rest.occupancy_revision(),
            remaining_material_cells: 1,
            gouge_cells: 1,
            correct_material_cells: 0,
            correctly_removed_cells: 0,
            insufficient_stock_cells: 1,
            boundary_uncertain_cells: 1,
            outside_original_stock_cells: 0,
            remaining_material_volume: rest.cell_volume_mm3(),
            gouge_volume: rest.cell_volume_mm3(),
            insufficient_stock_volume: rest.cell_volume_mm3(),
            boundary_uncertain_volume: rest.cell_volume_mm3(),
            cell_volume_mm3: rest.cell_volume_mm3(),
            grid: [rest.nx, rest.ny, rest.nz],
            e_max_mm: 0.0,
            classified_cells: classes.len(),
            exterior_insufficient_cells: 0,
            classify_ms: 0.0,
            total_ms: 0.0,
            cell_classes: classes,
            overlay_points: Vec::new(),
        };
        let rep = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        write_line(
            "fixture_g.txt",
            &format!(
                "comps={} cells={}",
                rep.components.len(),
                rep.components[0].cell_count
            ),
        );
        assert_eq!(rep.components.len(), 1);
        assert_eq!(rep.components[0].cell_count, 1);
    }

    #[test]
    fn outside_original_stock_not_correctly_removed() {
        assert_eq!(
            classify_cell(false, false, BrepPointClass::Outside),
            StockDeviationClass::OutsideOriginalStock
        );
        assert_eq!(
            classify_cell(true, false, BrepPointClass::Outside),
            StockDeviationClass::CorrectlyRemoved
        );
    }

    /// Functional rest machining: generate path with existing StockClearing, simulate, reduce rest.
    ///
    /// One-sided overhang (not a ring) so the feature-bound silhouette does not
    /// enclose the finished solid — otherwise StockClearing would gouge the Soll.
    #[test]
    fn e2e_rest_stock_clear_reduces_remaining() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        // Overhang only in +X, same height as finished — no rest layer on top of Soll.
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let cmp_before = run_cmp(&rest, &stock, &doc, &scene);
        let rem_before = cmp_before.remaining_material_volume;
        let gouge_before = cmp_before.gouge_cells;
        assert!(rem_before > 0.0);

        let rep = extract_rest_components(&cmp_before, &rest, Connectivity::Faces6).unwrap();
        assert!(!rep.components.is_empty());
        // Small flat end mill — StockClearing grows silhouette by +R; a large
        // library FaceMill would still reach into Soll despite erosion.
        let tools = vec![endmill(2.0, 25.0)];
        let body = doc.bodies[0].id;
        let cands = evaluate_rest_candidates(&rep.components, &rest, &tools, body, DVec3::Z);
        let feasible = cands.candidates.iter().find(|c| {
            matches!(
                c.status,
                RestMachiningStatus::Feasible | RestMachiningStatus::Limited
            )
        });
        let Some(cand) = feasible else {
            write_line(
                "e2e.txt",
                &format!(
                    "NO_FEASIBLE statuses={:?}",
                    cands
                        .candidates
                        .iter()
                        .map(|c| (c.status, c.reject.clone()))
                        .collect::<Vec<_>>()
                ),
            );
            panic!(
                "documented gap if strategies reject: {:?}",
                cands
                    .candidates
                    .iter()
                    .map(|c| c.reject.clone())
                    .collect::<Vec<_>>()
            );
        };

        let tool = tools
            .iter()
            .find(|t| Some(t.id) == cand.tool_id)
            .cloned()
            .unwrap_or_else(|| endmill(10.0, 40.0));
        let t0 = Instant::now();
        let (_op, job) =
            build_rest_toolpath_job(cand, &tool, Some(stock.aabb), OperationId(9001)).unwrap();
        // B6: a boss of the part standing in the rest is an obstacle.
        let f = cand.feature.as_ref().unwrap();
        let up = f.position + cand.approach.normalize() * 5.0;
        let boss = crate::cam::feature::CamFeature::boss(
            crate::scene::object_id::FeatureId(77),
            "Zapfen",
            f.body_id,
            vec![],
            up,
            cand.approach,
            4.0,
            4.0,
            10.0,
            Some(Aabb { min: up - DVec3::new(2.0, 2.0, 5.0), max: up + DVec3::new(2.0, 2.0, 5.0) }),
            0.9,
        );
        let (_, with_boss) = crate::cam::rest_machining::execute::build_rest_toolpath_job_ex(cand, &tool, Some(stock.aabb), OperationId(9001), &[boss]).unwrap();
        assert!(with_boss.islands.iter().any(|i| i.name.contains("Zapfen")), "{:?}", with_boss.islands);
        assert!(!job.islands.iter().any(|i| i.name.contains("Zapfen")));
        let (tp, gen_ms) = generate_rest_toolpath(&job, ToolpathId(9002)).unwrap();
        assert!(
            tp.points
                .iter()
                .any(|p| matches!(p.motion, crate::cam::toolpath::MotionType::Feed)),
            "must produce feed moves"
        );
        let (after, sim_ms, carved) = simulate_rest_toolpath(&rest, &tp, &tool);
        assert!(carved > 0, "must carve some cells");

        // Re-diagnose after carve.
        let cmp_after = run_cmp(&after, &stock, &doc, &scene);
        let rem_after = cmp_after.remaining_material_volume;
        write_line(
            "e2e.txt",
            &format!(
                "rem_before={:.1} rem_after={:.1} delta={:.1} gouge_before={} gouge_after={} \
                 carved={} gen_ms={:.1} sim_ms={:.1} wall_ms={:.1} feed_pts={}",
                rem_before,
                rem_after,
                rem_before - rem_after,
                gouge_before,
                cmp_after.gouge_cells,
                carved,
                gen_ms,
                sim_ms,
                t0.elapsed().as_secs_f64() * 1000.0,
                tp.points
                    .iter()
                    .filter(|p| matches!(p.motion, crate::cam::toolpath::MotionType::Feed))
                    .count()
            ),
        );
        assert!(
            rem_after < rem_before - rest.cell_volume_mm3() * 0.5,
            "remaining must decrease: {rem_before} → {rem_after}"
        );
        assert!(
            cmp_after.gouge_cells <= gouge_before,
            "gouge must not increase: {} → {}",
            gouge_before,
            cmp_after.gouge_cells
        );
        // Rapid-only paths would not carve — already asserted carved > 0.
        let _ = scene;
    }

    #[test]
    fn component_cells_are_the_remaining_cells() {
        let finished = Shape::box_from_corners(dvec3(5.0, 5.0, 0.0), dvec3(25.0, 25.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 12.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 128);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let rep = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        write_line(
            "perf.txt",
            &format!(
                "cells={} comps={} extract_ms={:.2} list_bytes={}",
                cmp.remaining_material_cells,
                rep.components.len(),
                rep.extract_ms,
                rep.cell_list_bytes
            ),
        );
        // The part stands on the stock's floor: one shell of rest around it.
        assert_eq!(rep.components.len(), 1);
        let mut cells = rep.components[0].cell_indices.clone();
        cells.sort_unstable();
        cells.dedup();
        assert_eq!(cells.len(), cmp.remaining_material_cells);
        assert_eq!(rep.components[0].cell_count, cells.len());
    }
}

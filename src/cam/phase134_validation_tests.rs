//! Phase 13.4 — Contour rest machining + strategy selection + flute audit.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        Connectivity, RestMachiningPreflightStatus, RestMachiningStatus, contour_erode_mm,
        evaluate_rest_candidates, extract_rest_components, extract_rest_region, pocket_erode_mm,
        preflight_existing_toolpath, rest_simulation_flute_mm, run_rest_preflight, safe_erode_mm,
        simulate_rest_toolpath,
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
    use std::path::{Path, PathBuf};
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase13_4")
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

    fn endmill(id: u64, diameter: f64, flute: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("EM{diameter}"), diameter);
        t.flute_length = flute;
        t.overall_length = flute + 20.0;
        t.kind = ToolKind::EndMill;
        t
    }

    /// Finished 0–20×20×10, stock 0–40×20×10 → elongated ~20 mm side slab.
    fn side_slab() -> (CadDocument, Scene, StockBox, RestVolume3D) {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        (doc, scene, stock, rest)
    }

    fn pick_feasible<'a>(
        cands: &'a [crate::cam::rest_machining::RestMachiningCandidate],
        kind: OperationKind,
    ) -> Option<&'a crate::cam::rest_machining::RestMachiningCandidate> {
        cands.iter().find(|c| {
            c.operation_kind == Some(kind)
                && matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
        })
    }

    #[test]
    fn phase134_a_elongated_contour_candidate() {
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(1, 2.0, 40.0), endmill(2, 6.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let contour_ok = pick_feasible(&rep.candidates, OperationKind::ContourMilling);
        write_line(
            "a_elongated.txt",
            &format!(
                "comps={} contour_feas={} notes={:?}",
                comps.components.len(),
                contour_ok.is_some(),
                contour_ok.map(|c| c.notes.clone())
            ),
        );
        assert!(
            contour_ok.is_some(),
            "elongated slab must yield Contour candidate"
        );
        let c = contour_ok.unwrap();
        assert!(c.boundary_polyline.len() >= 4);
        assert!(c.erode_mm.unwrap() > 0.0);
        // Varying Ø: larger tool may be ToolTooLarge for Contour inset.
        let big = rep.candidates.iter().find(|c| {
            c.operation_kind == Some(OperationKind::ContourMilling)
                && c.tool_diameter_mm == Some(6.0)
        });
        write_line(
            "a_elongated.txt",
            &format!("d6_status={:?}", big.map(|c| c.status)),
        );
    }

    #[test]
    fn phase134_b_lform_no_aabb() {
        // L-rest: finished is missing an L-shaped pocket of stock — use two-box stock overhang.
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        // Stock extends in +X and +Y creating an L of remaining outside the square.
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(45.0, 45.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let largest = comps
            .components
            .iter()
            .max_by_key(|c| c.cell_count)
            .unwrap();
        let origin = DVec3::new(largest.centroid.x, largest.centroid.y, largest.z_min);
        let region =
            extract_rest_region(largest, &rest, &CutFrame::from_approach(origin, DVec3::Z));
        write_line(
            "b_lform.txt",
            &format!(
                "status={:?} concave={} outer_pts={} aabb_replaced=false",
                region.status,
                region.concave,
                region.outer.len()
            ),
        );
        assert!(region.status.is_valid() || region.outer.len() >= 4);
        // Must not be a 4-corner AABB substitute for a real silhouette.
        if region.concave {
            assert!(region.outer.len() > 5, "concave L must keep real contour");
        }
    }

    #[test]
    fn phase134_c_separate_components() {
        let finished = Shape::box_from_corners(dvec3(10.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        // Two side slabs: stock wider on both −X and +X.
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        write_line("c_multi.txt", &format!("n={}", comps.components.len()));
        assert!(
            comps.components.len() >= 2,
            "two separated rest slabs expected"
        );
        let tools = vec![endmill(3, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let ids: Vec<_> = rep
            .candidates
            .iter()
            .filter(|c| {
                matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
            })
            .map(|c| c.component_id.0)
            .collect();
        write_line("c_multi.txt", &format!("feasible_comp_ids={ids:?}"));
        assert!(
            ids.iter()
                .copied()
                .collect::<std::collections::HashSet<_>>()
                .len()
                >= 2
        );
    }

    #[test]
    fn phase134_d_ring_pocket_not_regress() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 0.5);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(4, 2.0, 50.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let pocket = rep.candidates.iter().any(|c| {
            c.operation_kind == Some(OperationKind::PocketMilling)
                && !c.inner_boundary_polylines.is_empty()
        });
        write_line("d_ring.txt", &format!("pocket_with_inners={pocket}"));
        assert!(pocket, "Pocket+island must still be offered");
    }

    #[test]
    fn phase134_e_tool_too_large() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(28.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(5, 12.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let contour = rep
            .candidates
            .iter()
            .find(|c| c.operation_kind == Some(OperationKind::ContourMilling));
        write_line(
            "e_tool.txt",
            &format!(
                "status={:?} reject={:?}",
                contour.map(|c| c.status),
                contour.and_then(|c| c.reject.as_ref().map(|r| r.label_de()))
            ),
        );
        assert!(
            contour.is_some_and(|c| matches!(
                c.status,
                RestMachiningStatus::ToolTooLarge | RestMachiningStatus::InsufficientSafeRegion
            )),
            "Ø12 on ~2mm strip must reject Contour"
        );
    }

    #[test]
    fn phase134_f_invalid_contour_no_accept() {
        // Degenerate: empty components → no Contour Accepted.
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 32);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        write_line(
            "f_invalid.txt",
            &format!(
                "comps={} rem={}",
                comps.components.len(),
                cmp.remaining_material_cells
            ),
        );
        assert!(comps.components.is_empty());
    }

    #[test]
    fn phase134_g_tilt_no_3plus2() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_tilt_20.step");
        if !path.exists() {
            write_line("g_tilt.txt", "skip missing fixture");
            return;
        }
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 1.0);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(6, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        for c in &rep.candidates {
            if matches!(c.status, RestMachiningStatus::Feasible) {
                assert!(c.approach.dot(DVec3::Z) > 0.9);
            }
        }
        write_line(
            "g_tilt.txt",
            &format!(
                "statuses={:?}",
                rep.candidates.iter().map(|c| c.status).collect::<Vec<_>>()
            ),
        );
    }

    #[test]
    fn phase134_h_gouge_rejected() {
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let before = rest.occupancy_snapshot();
        let tool = endmill(7, 4.0, 40.0);
        let c = stock.aabb.center();
        let tp = Toolpath::new(
            ToolpathId(13410),
            "gouge",
            vec![
                ToolpathPoint::xyz(dvec3(c.x, c.y, c.z + 20.0), MotionType::Rapid),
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
        write_line("h_gouge.txt", &format!("status={:?}", pf.status));
        assert_eq!(
            pf.status,
            RestMachiningPreflightStatus::RejectedGougeIncrease
        );
        assert_eq!(rest.occupancy_snapshot(), before);
    }

    #[test]
    fn phase134_i_no_rest() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 32);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        write_line(
            "i_none.txt",
            &format!(
                "rem={} comps={}",
                cmp.remaining_material_cells,
                comps.components.len()
            ),
        );
        assert_eq!(comps.components.len(), 0);
    }

    #[test]
    fn phase134_j_pocket_island_regression() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.expect("bb");
        let stock = StockBox::from_aabb(bb, 0.2);
        let rest = RestVolume3D::from_stock_ex(&stock, 0.8, 96);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let mut regions = Vec::new();
        for c in &comps.components {
            let origin = DVec3::new(c.centroid.x, c.centroid.y, c.z_min);
            let region = extract_rest_region(c, &rest, &CutFrame::from_approach(origin, DVec3::Z));
            regions.push((c, region));
        }
        regions.sort_by(|a, b| b.1.inners.len().cmp(&a.1.inners.len()));
        let (best, reg) = regions.into_iter().next().unwrap();
        assert!(!reg.inners.is_empty(), "island inner required");
        let tools = vec![endmill(8, 2.0, 50.0)];
        let rep = evaluate_rest_candidates(
            std::slice::from_ref(best),
            &rest,
            &tools,
            doc.bodies[0].id,
            DVec3::Z,
        );
        let cand =
            pick_feasible(&rep.candidates, OperationKind::PocketMilling).expect("Pocket feasible");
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
            OperationId(13401),
            ToolpathId(13402),
        )
        .unwrap();
        write_line(
            "j_pocket_reg.txt",
            &format!(
                "status={:?} rem {:.1}→{:.1} gouge {:.1}→{:.1}",
                pkg.preflight.status,
                pkg.preflight.remaining_before_mm3,
                pkg.preflight.remaining_after_mm3,
                pkg.preflight.gouge_before_mm3,
                pkg.preflight.gouge_after_mm3
            ),
        );
        assert!(
            pkg.preflight.status.is_accepted(),
            "{:?}",
            pkg.preflight.notes
        );
    }

    #[test]
    fn phase134_e2e_contour_side_slab() {
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        assert!(!comps.components.is_empty());
        let tools = vec![endmill(9, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_feasible(&rep.candidates, OperationKind::ContourMilling)
            .expect("Contour feasible on side slab");
        assert_eq!(cand.operation_kind, Some(OperationKind::ContourMilling));
        assert!(cand.boundary_polyline.len() >= 4);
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
            OperationId(13411),
            ToolpathId(13412),
        )
        .unwrap();
        write_line(
            "e2e_contour.txt",
            &format!(
                "status={:?} rem {:.1}→{:.1} gouge {:.1}→{:.1} insuff {:.1}→{:.1} \
                 boundary_cells_before={} feed={} rapid={} carved={} gen={:.2} sim={:.2} \
                 diag={:.2} total={:.1} erode={:?} kind={:?}",
                pkg.preflight.status,
                pkg.preflight.remaining_before_mm3,
                pkg.preflight.remaining_after_mm3,
                pkg.preflight.gouge_before_mm3,
                pkg.preflight.gouge_after_mm3,
                pkg.preflight.insufficient_before_mm3,
                pkg.preflight.insufficient_after_mm3,
                cmp.boundary_uncertain_cells,
                pkg.preflight.feed_points,
                pkg.preflight.rapid_points,
                pkg.preflight.carved_cells,
                pkg.preflight.generate_ms,
                pkg.preflight.simulate_ms,
                pkg.preflight.diagnose_ms,
                t0.elapsed().as_secs_f64() * 1000.0,
                cand.erode_mm,
                cand.operation_kind
            ),
        );
        assert!(
            pkg.preflight.status.is_accepted(),
            "{:?}",
            pkg.preflight.notes
        );
        assert!(pkg.preflight.removed_remaining_mm3 > rest.cell_volume_mm3() * 0.5);
        assert!(pkg.preflight.gouge_after_mm3 <= pkg.preflight.gouge_before_mm3 + 1e-9);
        assert_eq!(
            rest.occupancy_content_fingerprint(),
            pkg.occupancy_fingerprint
        );
    }

    #[test]
    fn phase134_flute_cap_audit() {
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let mut tool = endmill(10, 2.0, 80.0);
        tool.kind = ToolKind::EndMill;
        let capped = rest_simulation_flute_mm(&rest, &tool);
        let cell_z = rest.cell_size().z;
        write_line(
            "flute_audit.txt",
            &format!(
                "catalogue_flute={:.3} capped={:.3} half_cell_z={:.3} profile={:?}",
                tool.flute_length,
                capped,
                0.5 * cell_z,
                RemovalProfile::from_tool(&tool)
            ),
        );
        // U4: the FlatEnd body runs from the tip along +axis, so the rest
        // simulation uses the catalogue flute (the former ½·cell_z cap was a
        // workaround against the tip→tip−flute model punching through floors).
        assert!(
            (capped - tool.flute_length).abs() < 1e-12,
            "FlatEnd rest flute must be the catalogue flute"
        );

        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[tool.clone()],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let cand = pick_feasible(&rep.candidates, OperationKind::ContourMilling)
            .or_else(|| pick_feasible(&rep.candidates, OperationKind::StockClearing))
            .expect("feasible");
        let (op, job) = crate::cam::rest_machining::build_rest_toolpath_job(
            cand,
            &tool,
            Some(stock.aabb),
            OperationId(13420),
        )
        .unwrap();
        let (tp, _) =
            crate::cam::rest_machining::generate_rest_toolpath(&job, ToolpathId(13421)).unwrap();
        let _ = op;

        // U4: productive simulation (catalogue flute, body above the tip) vs the
        // pre-U4 body (same flute, axis reversed = tip→tip−flute·axis).
        let (after_cap, _, carved_cap) = simulate_rest_toolpath(&rest, &tp, &tool);
        let mut uncapped = rest.clone();
        let radius = tool.diameter * 0.5;
        let carved_full = uncapped.apply_toolpath_append(
            &tp,
            1.0,
            radius,
            -DVec3::Z,
            RemovalProfile::FlatEnd,
            tool.flute_length,
        );
        let cmp_cap = compare_rest_to_target(
            &after_cap,
            &stock,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            CompareOptions {
                brep_tol_mm: BREP_CLASSIFY_TOL_MM,
                collect_overlay: false,
                sample_exterior_insufficient: true,
            },
        )
        .unwrap();
        let cmp_full = compare_rest_to_target(
            &uncapped,
            &stock,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            CompareOptions {
                brep_tol_mm: BREP_CLASSIFY_TOL_MM,
                collect_overlay: false,
                sample_exterior_insufficient: true,
            },
        )
        .unwrap();
        write_line(
            "flute_audit.txt",
            &format!(
                "u4_body_above_tip: rem={:.1} gouge={:.1} carved={} | pre_u4_body_below_tip: rem={:.1} gouge={:.1} carved={}",
                cmp_cap.remaining_material_volume,
                cmp_cap.gouge_volume,
                carved_cap,
                cmp_full.remaining_material_volume,
                cmp_full.gouge_volume,
                carved_full
            ),
        );
        // The corrected body never gouges more than the old punch-through body.
        assert!(
            cmp_full.gouge_volume + 1e-6 >= cmp_cap.gouge_volume,
            "U4 body must not gouge more than the pre-U4 body below the tip"
        );
    }

    #[test]
    fn phase134_erode_chains_distinct() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let d = 6.0;
        let face = safe_erode_mm(d, &rest);
        let pocket = pocket_erode_mm(d, &rest);
        let contour = contour_erode_mm(d, &rest);
        write_line(
            "erode_audit.txt",
            &format!("d={d} face={face:.3} pocket={pocket:.3} contour={contour:.3}"),
        );
        assert!(pocket < face, "Pocket R+cell < StockClear 2R+½cell");
        // Contour inset equals StockClear numerically (same 2R+½cell) but different chain reason.
        assert!((contour - face).abs() < 1e-9);
        assert!((contour - pocket).abs() > 0.5);
    }

    #[test]
    fn phase134_perf() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 1.0);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let t0 = Instant::now();
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let extract_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let tools = vec![endmill(11, 2.0, 50.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        write_line(
            "perf.txt",
            &format!(
                "comp_ms={extract_ms:.2} contour_ms={:.2} eval_ms={:.2} cands={}",
                rep.contour_extract_ms,
                rep.eval_ms,
                rep.candidates.len()
            ),
        );
        // Prefer a Pocket with reconstructed inners (same geometry family as 13.3 E2E).
        let pocket = rep.candidates.iter().find(|c| {
            c.operation_kind == Some(OperationKind::PocketMilling)
                && !c.inner_boundary_polylines.is_empty()
                && matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
        });
        if let Some(pocket) = pocket {
            let t1 = Instant::now();
            match run_rest_preflight(
                pocket,
                0,
                &rest,
                &stock,
                &tools[0],
                &doc,
                &scene,
                &cmp.target_geometry_id.body_ids,
                &cmp,
                OperationId(13430),
                ToolpathId(13431),
            ) {
                Ok(pkg) => write_line(
                    "perf.txt",
                    &format!(
                        "pocket_preflight status={:?} gen={:.2} sim={:.2} diag={:.2} total={:.1} wall={:.1}",
                        pkg.preflight.status,
                        pkg.preflight.generate_ms,
                        pkg.preflight.simulate_ms,
                        pkg.preflight.diagnose_ms,
                        pkg.preflight.total_ms,
                        t1.elapsed().as_secs_f64() * 1000.0
                    ),
                ),
                Err(e) => write_line("perf.txt", &format!("pocket_preflight_err={e}")),
            }
        } else {
            write_line(
                "perf.txt",
                "pocket_preflight=skipped (no feasible Pocket+inners)",
            );
        }
    }
}

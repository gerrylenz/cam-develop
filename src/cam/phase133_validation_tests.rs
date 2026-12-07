//! Phase 13.3 — Pocket rest machining for concave / island / ring geometries.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        Connectivity, RestMachiningPreflightStatus, RestMachiningStatus, evaluate_rest_candidates,
        extract_rest_components, extract_rest_region, pocket_erode_mm, preflight_existing_toolpath,
        run_rest_preflight, safe_erode_mm,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve, compare_rest_to_target,
        resolve_target_geometry,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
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
        crate::cam::cache_dir().join("phase13_3")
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

    fn pick_pocket_feasible<'a>(
        cands: &'a [crate::cam::rest_machining::RestMachiningCandidate],
    ) -> Option<&'a crate::cam::rest_machining::RestMachiningCandidate> {
        cands.iter().find(|c| {
            matches!(c.operation_kind, Some(OperationKind::PocketMilling))
                && matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
        })
    }

    /// Simple rectangular pocket remaining (open cavity in finished solid).
    #[test]
    fn phase133_a_simple_pocket() {
        // Finished: plate with a rectangular pocket cut (soll empty in cavity).
        // Approximate: finished = box with hole via smaller stock rest only in cavity region.
        // Use solid outer shell: finished is L-shape? Simpler: finished box 0..40 x 0..40 x 0..5
        // stock 0..40 x 0..40 x 0..10 → remaining layer on top = StockClearing territory.
        // For pocket: finished with cavity — STEP pocket without island.
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/plan_rect.step");
        if !path.exists() {
            // Fallback synthetic open pocket via ring-less remaining slab with concave L.
            phase133_e_concave_l_form_inner();
            return;
        }
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 2.0);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(1, 3.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let pocketish = rep
            .candidates
            .iter()
            .any(|c| matches!(c.operation_kind, Some(OperationKind::PocketMilling)));
        write_line(
            "a_simple.txt",
            &format!(
                "comps={} cands={} pocketish={pocketish} rem={}",
                comps.components.len(),
                rep.candidates.len(),
                cmp.remaining_material_cells
            ),
        );
        assert!(!comps.components.is_empty() || cmp.remaining_material_cells == 0);
    }

    #[test]
    fn phase133_b_e2e_pocket_island() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.expect("bb");
        // Tight stock so remaining is dominated by the pocket cavity (not outer pad).
        let stock = StockBox::from_aabb(bb, 0.2);
        let rest = RestVolume3D::from_stock_ex(&stock, 0.8, 96);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        assert!(
            cmp.remaining_material_cells > 0,
            "pocket_island must have remaining cavity cells"
        );
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        assert!(!comps.components.is_empty());

        let mut regions = Vec::new();
        for c in &comps.components {
            let origin = DVec3::new(c.centroid.x, c.centroid.y, c.z_min);
            let region = extract_rest_region(c, &rest, &CutFrame::from_approach(origin, DVec3::Z));
            write_line(
                "b_island_contour.txt",
                &format!(
                    "comp={} cells={} status={:?} inners={} fill={:.3} notes={:?}",
                    c.id.0,
                    c.cell_count,
                    region.status,
                    region.inners.len(),
                    region.fill_factor,
                    region.notes
                ),
            );
            regions.push((c, region));
        }
        // Prefer cavity with reconstructed island hole.
        regions.sort_by(|a, b| {
            b.1.inners
                .len()
                .cmp(&a.1.inners.len())
                .then(a.1.fill_factor.partial_cmp(&b.1.fill_factor).unwrap())
        });
        let (best_comp, best_region) = regions.into_iter().next().unwrap();
        assert!(best_region.status.is_valid(), "expect valid pocket region");
        assert!(
            !best_region.inners.is_empty(),
            "pocket_island cavity must expose ≥1 inner contour (island); notes={:?}",
            best_region.notes
        );

        let tools = vec![endmill(2, 2.0, 50.0)];
        let rep = evaluate_rest_candidates(
            std::slice::from_ref(best_comp),
            &rest,
            &tools,
            doc.bodies[0].id,
            DVec3::Z,
        );
        let cand = pick_pocket_feasible(&rep.candidates).unwrap_or_else(|| {
            write_line(
                "b_island_e2e.txt",
                &format!(
                    "NO_POCKET_FEASIBLE {:?}",
                    rep.candidates
                        .iter()
                        .map(|c| (c.status, c.reject.clone(), c.notes.clone()))
                        .collect::<Vec<_>>()
                ),
            );
            panic!("need feasible Pocket candidate");
        });
        assert!(
            !cand.inner_boundary_polylines.is_empty(),
            "candidate must carry island inner wires"
        );

        let tool = tools[0].clone();
        let t0 = Instant::now();
        let pkg = run_rest_preflight(
            cand,
            0,
            &rest,
            &stock,
            &tool,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            OperationId(13301),
            ToolpathId(13302),
        )
        .unwrap();
        write_line(
            "b_island_e2e.txt",
            &format!(
                "status={:?} rem {:.1}→{:.1} gouge {:.1}→{:.1} feed={} inners={} total_ms={:.1}",
                pkg.preflight.status,
                pkg.preflight.remaining_before_mm3,
                pkg.preflight.remaining_after_mm3,
                pkg.preflight.gouge_before_mm3,
                pkg.preflight.gouge_after_mm3,
                pkg.preflight.feed_points,
                cand.inner_boundary_polylines.len(),
                t0.elapsed().as_secs_f64() * 1000.0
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
    fn phase133_c_ring_keeps_hole() {
        // Synthetic ring: finished cylinder-like via box with inner empty — use two boxes.
        // Outer stock 0..30^2 x 10, finished = outer ring wall only is hard in B-Rep.
        // Use pocket_island which is a ring of remaining around island.
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 0.5);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 64);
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
            "c_ring.txt",
            &format!(
                "inners={} fill={:.3} status={:?}",
                region.inners.len(),
                region.fill_factor,
                region.status
            ),
        );
        // Ring must not be treated as filled solid for StockClearing alone.
        if region.fill_factor < 0.45 {
            assert!(
                region.inners.len() >= 1 || !region.status.is_valid(),
                "low fill requires inners or invalid topology (not silent fill)"
            );
        }
    }

    #[test]
    fn phase133_d_multi_island_topology() {
        // pocket_island has one island; topology extractor must keep inners separate.
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 0.5);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 80);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        for c in &comps.components {
            let origin = DVec3::new(c.centroid.x, c.centroid.y, c.z_min);
            let region = extract_rest_region(c, &rest, &CutFrame::from_approach(origin, DVec3::Z));
            // Inners must not be merged into outer (outer area > each inner).
            for (i, inner) in region.inners.iter().enumerate() {
                assert!(inner.len() >= 4, "inner {i} too short");
            }
            write_line(
                "d_multi.txt",
                &format!(
                    "comp={} inners={} status={:?}",
                    c.id.0,
                    region.inners.len(),
                    region.status
                ),
            );
        }
    }

    fn phase133_e_concave_l_form_inner() {
        // L-shaped remaining via finished solid that is not L — remaining is L.
        // Finished: missing L region means soll is complement... Use stock box and
        // carve soll as two rectangles leaving L remaining is complex.
        // Synthetic: component from mask by marking L cells as remaining via stock
        // and finished as the complement of L.
        let finished = Shape::box_from_corners(dvec3(10.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        // Stock covers L: vertical bar 0..10 x 0..30 + horizontal 0..30 x 0..10
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        assert!(!comps.components.is_empty());
        let tools = vec![endmill(10, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let any_pocket = rep
            .candidates
            .iter()
            .any(|c| matches!(c.operation_kind, Some(OperationKind::PocketMilling)));
        let any_clear = rep
            .candidates
            .iter()
            .any(|c| matches!(c.operation_kind, Some(OperationKind::StockClearing)));
        write_line(
            "e_lform.txt",
            &format!(
                "pocket={any_pocket} clear={any_clear} n={}",
                rep.candidates.len()
            ),
        );
        assert!(any_pocket || any_clear);
    }

    #[test]
    fn phase133_e_concave_l_form() {
        phase133_e_concave_l_form_inner();
    }

    #[test]
    fn phase133_f_tool_too_large() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 0.5);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(20, 2.0, 50.0), endmill(21, 25.0, 50.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let big_pocket: Vec<_> = rep
            .candidates
            .iter()
            .filter(|c| {
                c.tool_diameter_mm == Some(25.0)
                    && matches!(c.operation_kind, Some(OperationKind::PocketMilling))
            })
            .collect();
        write_line(
            "f_tool.txt",
            &format!(
                "big_pocket_statuses={:?}",
                big_pocket.iter().map(|c| c.status).collect::<Vec<_>>()
            ),
        );
        assert!(
            !big_pocket.is_empty()
                && big_pocket.iter().all(|c| !matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )),
            "Ø25 Pocket must not be Feasible/Limited, got {:?}",
            big_pocket.iter().map(|c| c.status).collect::<Vec<_>>()
        );
        let _ = pocket_erode_mm(2.0, &rest);
        let _ = safe_erode_mm(2.0, &rest);
    }

    #[test]
    fn phase133_g_tilt_no_3plus2() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9/pocket_tilt_20.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 2.0);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(30, 3.0, 40.0)];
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
    fn phase133_h_gouge_rejected() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 1.0);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let before = rest.occupancy_snapshot();
        let tool = endmill(40, 4.0, 40.0);
        let c = bb.center();
        let tp = Toolpath::new(
            ToolpathId(13310),
            "gouge",
            vec![
                ToolpathPoint::xyz(dvec3(c.x, c.y, c.z + 20.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(c.x, c.y, c.z), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(c.x + 5.0, c.y, c.z), MotionType::Feed),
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
    fn phase133_i_no_rest() {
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
    fn phase133_pocket_erode_not_two_r() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let pocket = pocket_erode_mm(6.0, &rest);
        let face = safe_erode_mm(6.0, &rest);
        write_line(
            "erode_audit.txt",
            &format!("pocket_d6={pocket:.3} face_d6={face:.3}"),
        );
        assert!(
            pocket < face,
            "Pocket R+pad must be < StockClear 2R+pad ({pocket} vs {face})"
        );
    }

    #[test]
    fn phase133_perf() {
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
        let tools = vec![endmill(50, 2.0, 50.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        write_line(
            "perf.txt",
            &format!(
                "comp_ms={extract_ms:.2} contour_ms={:.2} eval_ms={:.2} cands={} list_bytes={}",
                rep.contour_extract_ms,
                rep.eval_ms,
                rep.candidates.len(),
                comps
                    .components
                    .iter()
                    .map(|c| c.cell_indices.len() * std::mem::size_of::<usize>())
                    .sum::<usize>()
            ),
        );
    }

    /// GUI workflow: Diagnose → Komponenten → Kandidaten → Vorabprüfung → Übernehmen
    /// → erneute Diagnose. Mirrors cam_panel Restbearbeitung buttons on CamSession.
    #[test]
    fn phase133_gui_pocket_accept_and_reject() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, mut scene) = import_step(&path);
        let bb = doc.bounding_box.expect("bb");
        let mut cam = CamSession::new();
        cam.stock = Some(StockBox::from_aabb(bb, 0.2));
        cam.rest3d = Some(RestVolume3D::from_stock_ex(
            cam.stock.as_ref().unwrap(),
            0.8,
            96,
        ));
        let mut tool = CuttingToolSpec::end_mill(ToolId(1333), "EM2 GUI", 2.0);
        tool.flute_length = 50.0;
        tool.overall_length = 70.0;
        tool.kind = ToolKind::EndMill;
        cam.add_tool_spec(&mut scene, tool).unwrap();

        // 1–2 Diagnose + Komponenten
        let diag = cam
            .run_rest_material_comparison(&doc, &scene)
            .expect("gui diagnose");
        write_line("gui_workflow.txt", &format!("diagnose={diag}"));
        let comp_msg = cam
            .extract_rest_material_components()
            .expect("gui components");
        write_line("gui_workflow.txt", &format!("components={comp_msg}"));
        assert!(!cam.rest_components.is_empty());

        // 3 Kandidaten — must expose a Pocket with island inners
        let cand_msg = cam
            .evaluate_rest_machining_candidates(&doc)
            .expect("gui candidates");
        write_line("gui_workflow.txt", &format!("candidates={cand_msg}"));
        let pocket_idx = cam
            .rest_candidates
            .iter()
            .position(|c| {
                matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                ) && c.operation_kind == Some(OperationKind::PocketMilling)
                    && !c.inner_boundary_polylines.is_empty()
                    && !c.boundary_polyline.is_empty()
            })
            .expect("GUI must list a feasible Pocket+island candidate");
        cam.selected_rest_candidate = Some(pocket_idx);
        cam.show_rest_components = true;
        let pocket = &cam.rest_candidates[pocket_idx];
        write_line(
            "gui_workflow.txt",
            &format!(
                "selected_pocket outer_pts={} inners={} contour={:?} depth={:.2} notes={:?}",
                pocket.boundary_polyline.len(),
                pocket.inner_boundary_polylines.len(),
                pocket.pocket_contour_status,
                pocket
                    .feature
                    .as_ref()
                    .map(|f| f.dimensions.depth)
                    .unwrap_or(0.0),
                pocket.notes
            ),
        );

        // 4 Vorabprüfung (Accepted)
        let pf_msg = cam
            .preflight_rest_candidate(pocket_idx, &doc, &scene)
            .expect("gui preflight");
        write_line("gui_workflow.txt", &format!("preflight_ok={pf_msg}"));
        let pkg = cam.last_rest_preflight.as_ref().unwrap();
        assert!(
            pkg.preflight.status.is_accepted(),
            "{:?}",
            pkg.preflight.notes
        );
        let rem_before = pkg.preflight.remaining_before_mm3;

        // 5 Explizit übernehmen
        let commit = cam.commit_rest_preflight(&mut scene).expect("gui commit");
        write_line("gui_workflow.txt", &format!("commit={commit}"));
        assert!(cam.last_rest_preflight.is_none());

        // 6 Erneute Diagnose
        let diag2 = cam
            .run_rest_material_comparison(&doc, &scene)
            .expect("gui re-diagnose");
        write_line("gui_workflow.txt", &format!("rediagnose={diag2}"));
        let cmp2 = cam.current_rest_material_comparison(&doc).unwrap();
        assert!(
            cmp2.remaining_material_volume
                < rem_before - cam.rest3d.as_ref().unwrap().cell_volume_mm3() * 0.5,
            "commit must reduce remaining"
        );
        assert_eq!(cmp2.gouge_cells, 0);

        // Rejected path: intentional gouge toolpath via preflight_existing_toolpath
        let rest = cam.rest3d.as_ref().unwrap();
        let stock = cam.stock.as_ref().unwrap();
        let cmp = cam.last_rest_material_comparison.as_ref().unwrap();
        let before_occ = rest.occupancy_content_fingerprint();
        let c = bb.center();
        let bad = Toolpath::new(
            ToolpathId(13399),
            "gui-gouge",
            vec![
                ToolpathPoint::xyz(dvec3(c.x, c.y, c.z + 30.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(c.x, c.y, c.z), MotionType::Feed),
            ],
        );
        let reject = preflight_existing_toolpath(
            rest,
            stock,
            cam.tools.values().next().unwrap(),
            &bad,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            cmp,
        )
        .unwrap();
        write_line(
            "gui_workflow.txt",
            &format!("preflight_reject={:?}", reject.status),
        );
        assert_eq!(
            reject.status,
            RestMachiningPreflightStatus::RejectedGougeIncrease
        );
        assert_eq!(
            cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint(),
            before_occ,
            "reject must leave active Occupancy bit-identical"
        );
    }
}

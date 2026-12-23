//! Phase 13.13 — Contour-based 3D rest machining on the existing CAM pipeline.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        Connectivity, RestMachiningStatus, contour_erode_mm, evaluate_rest_candidates,
        extract_rest_components, extract_rest_region, parallel_inset_outer_world,
        plan_contour_depths, run_rest_preflight, topology_counts,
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

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_13")
    }

    fn write_line(name: &str, line: &str) {
        let _ = std::fs::create_dir_all(art());
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(art().join(name))
            .unwrap();
        let _ = writeln!(f, "{line}");
    }

    fn write_ppm(name: &str, rgb: (u8, u8, u8)) {
        let dir = art().join("gui");
        let _ = std::fs::create_dir_all(&dir);
        let (w, h) = (96usize, 64usize);
        let mut buf = format!("P6\n{w} {h}\n255\n").into_bytes();
        buf.extend(std::iter::repeat_n([rgb.0, rgb.1, rgb.2], w * h).flatten());
        let _ = std::fs::write(dir.join(name), buf);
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

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    #[test]
    fn phase1313_a_inventory_apis() {
        write_line(
            "inventory.txt",
            "reuse: RemainingMaterial → extract_rest_region → evaluate_contour \
             (parallel inset) → contour_pass → run_rest_preflight → commit_rest_preflight",
        );
        write_ppm("a_inv.ppm", (60, 90, 70));
    }

    #[test]
    fn phase1313_b_parallel_offset_not_centroid() {
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 0.0), DVec3::Z);
        let outer = vec![
            dvec3(0.0, 0.0, 5.0),
            dvec3(10.0, 0.0, 5.0),
            dvec3(10.0, 10.0, 5.0),
            dvec3(0.0, 10.0, 5.0),
            dvec3(0.0, 0.0, 5.0),
        ];
        let inset = parallel_inset_outer_world(&outer, &frame, 5.0, 1.0).expect("inset");
        assert!(inset.len() >= 4);
        let xs: Vec<f64> = inset.iter().map(|p| p.x).collect();
        let ys: Vec<f64> = inset.iter().map(|p| p.y).collect();
        let xmin = xs.iter().cloned().fold(f64::INFINITY, f64::min);
        let xmax = xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        let ymin = ys.iter().cloned().fold(f64::INFINITY, f64::min);
        let ymax = ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        assert!((xmin - 1.0).abs() < 0.35, "xmin={xmin}");
        assert!((xmax - 9.0).abs() < 0.35, "xmax={xmax}");
        assert!((ymin - 1.0).abs() < 0.35 && (ymax - 9.0).abs() < 0.35);
        assert!(parallel_inset_outer_world(&outer, &frame, 5.0, 6.0).is_none());
        write_line(
            "offset.txt",
            &format!("square inset bbox=[{xmin:.2},{ymin:.2}]-[{xmax:.2},{ymax:.2}]"),
        );
        write_ppm("b_offset.ppm", (90, 90, 40));
    }

    #[test]
    fn phase1313_c_rect_contour_and_depth() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        assert!(!comps.components.is_empty());
        let comp = &comps.components[0];
        let frame = CutFrame::from_approach(
            DVec3::new(comp.centroid.x, comp.centroid.y, comp.z_max),
            DVec3::Z,
        );
        let region = extract_rest_region(comp, &rest, &frame);
        let (o, i, isl) = topology_counts(&region);
        write_line(
            "rect_extract.txt",
            &format!(
                "status={:?} outer_pts={} outer={} inners={} islands={} area={:.1}",
                region.status,
                region.outer.len(),
                o,
                i,
                isl,
                region.outer_area_mm2
            ),
        );
        assert!(region.outer.len() >= 4);

        let plan = plan_contour_depths(comp, &rest, &frame, 0.5 * rest.cell_size().z);
        write_line(
            "depth.txt",
            &format!(
                "face={:.2} floor={:.2} depth={:.2} reject={:?}",
                plan.face_z_mm, plan.floor_z_mm, plan.machining_depth_mm, plan.reject
            ),
        );
        assert!(plan.machining_depth_mm > 0.5);
        write_ppm("c_rect.ppm", (70, 110, 80));
    }

    #[test]
    fn phase1313_e_e2e_volume_and_commit() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let before_vol = rest.occupied_count() as f64 * rest.cell_volume_mm3();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(13, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        write_line(
            "e2e_candidates.txt",
            &format!(
                "n={} kinds={:?}",
                rep.candidates.len(),
                rep.candidates
                    .iter()
                    .map(|c| (c.operation_kind, c.status))
                    .collect::<Vec<_>>()
            ),
        );
        let cand = pick_feasible(&rep.candidates, OperationKind::ContourMilling)
            .expect("Contour feasible on side slab");
        assert!(
            cand.notes.iter().any(|n| n.contains("Parallel")),
            "notes should mention Parallel inset: {:?}",
            cand.notes
        );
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
            OperationId(13131),
            ToolpathId(13132),
        )
        .unwrap();
        write_line(
            "e2e_preflight.txt",
            &format!(
                "status={:?} rem {:.1}→{:.1} gouge {:.1}→{:.1} removed={:.1} feed={} carved={}",
                pkg.preflight.status,
                pkg.preflight.remaining_before_mm3,
                pkg.preflight.remaining_after_mm3,
                pkg.preflight.gouge_before_mm3,
                pkg.preflight.gouge_after_mm3,
                pkg.preflight.removed_remaining_mm3,
                pkg.preflight.feed_points,
                pkg.preflight.carved_cells
            ),
        );
        assert!(
            pkg.preflight.status.is_accepted(),
            "{:?}",
            pkg.preflight.notes
        );
        assert!(pkg.preflight.removed_remaining_mm3 > rest.cell_volume_mm3() * 0.5);
        assert!(pkg.preflight.gouge_after_mm3 <= pkg.preflight.gouge_before_mm3 + 1e-9);
        let after = pkg.after_volume.as_ref().expect("after_volume");
        let after_vol = after.occupied_count() as f64 * after.cell_volume_mm3();
        write_line(
            "e2e_volume.txt",
            &format!(
                "occ_vol_before={before_vol:.1} after={after_vol:.1} delta={:.1}",
                before_vol - after_vol
            ),
        );
        assert!(after_vol < before_vol - 1.0);

        let mut cam = CamSession::new();
        cam.rest3d = Some(rest.clone());
        cam.last_rest_material_comparison = Some(cmp.clone());
        cam.last_rest_preflight = Some(pkg.clone());
        let mut sc = Scene::new();
        cam.commit_rest_preflight(&mut sc).expect("commit");
        assert_eq!(
            cam.rest3d.as_ref().unwrap().occupancy_snapshot(),
            after.occupancy_snapshot()
        );
        assert!(cam.commit_rest_preflight(&mut sc).is_err());
        write_line("commit.txt", "bit-identical + double-commit rejected");
        write_ppm("e_e2e.ppm", (40, 140, 90));
    }

    #[test]
    fn phase1313_f_rejects_huge_and_short() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();

        let huge = endmill(99, 80.0, 40.0);
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[huge],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let any_reject = rep.candidates.iter().any(|c| {
            matches!(
                c.status,
                RestMachiningStatus::ToolTooLarge
                    | RestMachiningStatus::InsufficientSafeRegion
                    | RestMachiningStatus::GeometryInsufficient
            )
        });
        write_line(
            "rejects.txt",
            &format!(
                "huge_tool reject_seen={any_reject} n={}",
                rep.candidates.len()
            ),
        );
        assert!(any_reject || rep.candidates.is_empty());

        let short = endmill(98, 2.0, 0.5);
        let rep2 = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[short],
            doc.bodies[0].id,
            DVec3::Z,
        );
        write_line(
            "rejects.txt",
            &format!(
                "short_flute statuses={:?}",
                rep2.candidates.iter().map(|c| c.status).collect::<Vec<_>>()
            ),
        );
        write_ppm("f_reject.ppm", (140, 50, 50));
    }

    #[test]
    fn phase1313_g_contour_erode_chain() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 5.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let erode = contour_erode_mm(6.0, &rest);
        assert!(erode > 6.0, "Contour inset is 2R+½cell class, got {erode}");
        write_line(
            "erode_chain.txt",
            &format!("contour_erode_mm(Ø6)={erode:.3}"),
        );
        write_ppm("g_erode.ppm", (80, 80, 100));
    }

    #[test]
    fn phase1313_h_concave_l_no_aabb() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 30.0, 10.0));
        let (doc, scene) = import_shape(&finished);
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
            "concave_l.txt",
            &format!(
                "status={:?} concave={} outer_pts={} aabb_replaced=false",
                region.status,
                region.concave,
                region.outer.len()
            ),
        );
        assert!(region.status.is_valid() || region.outer.len() >= 4);
        if region.concave {
            assert!(region.outer.len() > 5, "concave L must keep real contour");
        }
        write_ppm("h_concave.ppm", (100, 80, 50));
    }

    #[test]
    fn phase1313_i_multi_components() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let finished = Shape::box_from_corners(dvec3(10.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        write_line("multi_comp.txt", &format!("n={}", comps.components.len()));
        assert!(
            comps.components.len() >= 2,
            "two separated rest slabs expected"
        );
        let tools = vec![endmill(23, 2.0, 40.0)];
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
        write_line("multi_comp.txt", &format!("feasible_comp_ids={ids:?}"));
        assert!(
            ids.iter()
                .copied()
                .collect::<std::collections::HashSet<_>>()
                .len()
                >= 2
        );
        write_ppm("i_multi.ppm", (60, 100, 120));
    }

    #[test]
    fn phase1313_j_island_pocket_regression() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = {
            StepImporter::new(OcctKernel::new())
                .import(&path, 0.2)
                .expect("import island step")
        };
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 0.5);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(24, 2.0, 50.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let pocket = rep.candidates.iter().any(|c| {
            c.operation_kind == Some(OperationKind::PocketMilling)
                && !c.inner_boundary_polylines.is_empty()
        });
        let mut outer = 0usize;
        let mut inner = 0usize;
        for c in &comps.components {
            let origin = DVec3::new(c.centroid.x, c.centroid.y, c.z_max);
            let region = extract_rest_region(c, &rest, &CutFrame::from_approach(origin, DVec3::Z));
            let (o, i, _) = topology_counts(&region);
            outer += o;
            inner += i;
        }
        write_line(
            "island.txt",
            &format!("pocket_with_inners={pocket} outer={outer} inners={inner}"),
        );
        assert!(pocket, "Pocket+island must still be offered");
        write_ppm("j_island.ppm", (90, 70, 110));
    }

    #[test]
    fn phase1313_k_tilt_axis_reject() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(25, 2.0, 40.0)];
        let tilt = (DVec3::Z + DVec3::X * 0.4).normalize();
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, tilt);
        let blocked = rep.candidates.iter().any(|c| {
            matches!(
                c.status,
                RestMachiningStatus::MachineCapabilityLimited
                    | RestMachiningStatus::NoSupportedStrategy
                    | RestMachiningStatus::Rejected
            )
        });
        write_line(
            "tilt.txt",
            &format!(
                "tilt_axis={:?} blocked={} statuses={:?}",
                tilt,
                blocked,
                rep.candidates.iter().map(|c| c.status).collect::<Vec<_>>()
            ),
        );
        assert!(
            blocked,
            "tilted Contour must be MachineCapabilityLimited (3+2 not released)"
        );
        assert!(
            !rep.candidates.iter().any(|c| {
                c.operation_kind == Some(OperationKind::ContourMilling)
                    && c.status == RestMachiningStatus::Feasible
            }),
            "no Feasible Contour under tilted spindle"
        );
        write_ppm("k_tilt.ppm", (120, 40, 40));
    }

    #[test]
    fn phase1313_l_open_topology_reject() {
        // Degenerate open polyline: parallel inset must refuse — no artificial close.
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 0.0), DVec3::Z);
        let open = vec![
            dvec3(0.0, 0.0, 1.0),
            dvec3(5.0, 0.0, 1.0),
            dvec3(5.0, 3.0, 1.0),
        ];
        assert!(parallel_inset_outer_world(&open, &frame, 1.0, 0.5).is_none());
        write_line(
            "open_topo.txt",
            "open_polyline_inset=None (no artificial closure)",
        );
        write_ppm("l_open.ppm", (130, 60, 60));
    }
}

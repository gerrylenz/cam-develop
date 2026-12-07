//! Phase 13.13.1 — Multi-band Z contour rest + transaction proofs.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        Connectivity, RestMachiningStatus, Z_BAND_MERGE_IOU, evaluate_rest_candidates,
        extract_rest_components, parallel_inset_outer_world, partition_z_bands,
        plan_contour_depths, run_rest_preflight, topology_counts,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, RestMaterialComparison, SourceStockId,
        StockDeviationClass, TargetGeometryId, TargetGeometryResolve, compare_rest_to_target,
        resolve_target_geometry,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, OperationId, ToolId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use opencascade::primitives::Shape;
    use std::io::Write;
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_13_1")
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

    fn dummy_cmp(rest: &RestVolume3D, classes: Vec<u8>) -> RestMaterialComparison {
        let cell = rest.cell_size();
        let n_rem = classes
            .iter()
            .filter(|&&c| c == StockDeviationClass::RemainingMaterial as u8)
            .count();
        RestMaterialComparison {
            source_stock_id: SourceStockId {
                aabb_min_q: [0; 3],
                aabb_max_q: [1; 3],
                shape_kind: 0,
            },
            target_geometry_id: TargetGeometryId {
                body_ids: vec![BodyId(1)],
                brep_fingerprint: 1,
            },
            occupancy_fingerprint: rest.occupancy_content_fingerprint(),
            occupancy_revision: rest.occupancy_revision(),
            remaining_material_cells: n_rem,
            gouge_cells: 0,
            correct_material_cells: 0,
            correctly_removed_cells: 0,
            insufficient_stock_cells: 0,
            boundary_uncertain_cells: 0,
            outside_original_stock_cells: 0,
            remaining_material_volume: n_rem as f64 * rest.cell_volume_mm3(),
            gouge_volume: 0.0,
            correct_material_volume: 0.0,
            correctly_removed_volume: 0.0,
            insufficient_stock_volume: 0.0,
            boundary_uncertain_volume: 0.0,
            outside_original_stock_volume: 0.0,
            cell_volume_mm3: rest.cell_volume_mm3(),
            actual_cell_mm: [cell.x, cell.y, cell.z],
            grid: [rest.nx, rest.ny, rest.nz],
            e_max_mm: 0.0,
            classified_cells: classes.len(),
            exterior_insufficient_cells: 0,
            classify_ms: 0.0,
            total_ms: 0.0,
            cell_classes: classes,
            overlay_points: Vec::new(),
        }
    }

    fn remaining_everywhere(rest: &RestVolume3D) -> RestMaterialComparison {
        let n = rest.nx * rest.ny * rest.nz;
        let mut classes = vec![StockDeviationClass::OutsideOriginalStock as u8; n];
        for iz in 0..rest.nz {
            for iy in 0..rest.ny {
                for ix in 0..rest.nx {
                    if rest.is_occupied(ix, iy, iz) {
                        classes[rest.cell_linear_index(ix, iy, iz)] =
                            StockDeviationClass::RemainingMaterial as u8;
                    }
                }
            }
        }
        dummy_cmp(rest, classes)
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
    ) -> RestMaterialComparison {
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

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    #[test]
    fn phase13131_a_single_contiguous_band() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(12.0, 12.0, 8.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let cmp = remaining_everywhere(&rest);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        assert_eq!(comps.components.len(), 1);
        let t0 = Instant::now();
        let bands = partition_z_bands(&comps.components[0], &rest);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        write_line(
            "zband_a.txt",
            &format!("n={} merge_iou={Z_BAND_MERGE_IOU} ms={ms:.3}", bands.len()),
        );
        write_line("perf.txt", &format!("partition_single_ms={ms:.3}"));
        assert_eq!(bands.len(), 1, "uniform stock → one Z-band");
    }

    #[test]
    fn phase13131_b_two_bands_z_gap() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(12.0, 12.0, 12.0));
        let mut rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        // Clear middle third of Z → gap between lower and upper slabs.
        let z_lo = rest.nz / 3;
        let z_hi = (2 * rest.nz) / 3;
        for iz in z_lo..z_hi {
            for iy in 0..rest.ny {
                for ix in 0..rest.nx {
                    rest.set_occupied(ix, iy, iz, false);
                }
            }
        }
        let cmp = remaining_everywhere(&rest);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        // Gap may yield 1 or 2 components depending on connectivity; partition per component.
        let mut total_bands = 0usize;
        for c in &comps.components {
            let bands = partition_z_bands(c, &rest);
            total_bands += bands.len();
            write_line(
                "zband_b.txt",
                &format!(
                    "comp={} bands={} ranges={:?}",
                    c.id.0,
                    bands.len(),
                    bands
                        .iter()
                        .map(|b| (b.band_id, b.iz_lo, b.iz_hi))
                        .collect::<Vec<_>>()
                ),
            );
        }
        assert!(
            total_bands >= 2 || comps.components.len() >= 2,
            "Z-gap must yield ≥2 bands or components"
        );
    }

    #[test]
    fn phase13131_c_footprint_split_no_gap() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 10.0, 10.0));
        let mut rest = RestVolume3D::from_stock_ex(&stock, 2.0, 20);
        // Lower half Z: left XY; upper half Z: right XY → low IoU → split.
        let mid_z = rest.nz / 2;
        let mid_x = rest.nx / 2;
        for iz in 0..rest.nz {
            for iy in 0..rest.ny {
                for ix in 0..rest.nx {
                    let keep = if iz < mid_z { ix < mid_x } else { ix >= mid_x };
                    rest.set_occupied(ix, iy, iz, keep);
                }
            }
        }
        let cmp = remaining_everywhere(&rest);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        // May be 2 components (disconnected in XY) or 1 with footprint split.
        let mut max_bands = 0usize;
        for c in &comps.components {
            let bands = partition_z_bands(c, &rest);
            max_bands = max_bands.max(bands.len());
            write_line(
                "zband_c.txt",
                &format!("comp={} n_bands={}", c.id.0, bands.len()),
            );
        }
        assert!(
            max_bands >= 2 || comps.components.len() >= 2,
            "different footprints must not collapse to one silent band"
        );
    }

    #[test]
    fn phase13131_d_identical_xy_different_z_merged() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let cmp = remaining_everywhere(&rest);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let bands = partition_z_bands(&comps.components[0], &rest);
        write_line(
            "zband_d.txt",
            &format!("identical_xy bands={} (expect 1)", bands.len()),
        );
        assert_eq!(bands.len(), 1);
    }

    #[test]
    fn phase13131_e_plan_multiband_and_topology() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(12.0, 12.0, 12.0));
        let mut rest = RestVolume3D::from_stock_ex(&stock, 2.0, 16);
        let z_lo = rest.nz / 3;
        let z_hi = (2 * rest.nz) / 3;
        for iz in z_lo..z_hi {
            for iy in 0..rest.ny {
                for ix in 0..rest.nx {
                    rest.set_occupied(ix, iy, iz, false);
                }
            }
        }
        let cmp = remaining_everywhere(&rest);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let mut plans = 0usize;
        for c in &comps.components {
            let frame =
                CutFrame::from_approach(DVec3::new(c.centroid.x, c.centroid.y, c.z_max), DVec3::Z);
            let t0 = Instant::now();
            let plan = plan_contour_depths(c, &rest, &frame, 0.5 * rest.cell_size().z);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            plans += plan.bands.len();
            for b in &plan.bands {
                let (o, i, _) = topology_counts(&b.region);
                write_line(
                    "topology.txt",
                    &format!(
                        "band={} valid={} outer={} inners={} cells={}",
                        b.band_id,
                        b.region.status.is_valid(),
                        o,
                        i,
                        b.cell_count
                    ),
                );
            }
            write_line(
                "perf.txt",
                &format!("plan_contour_depths_ms={ms:.3} bands={}", plan.bands.len()),
            );
        }
        assert!(plans >= 1);
    }

    #[test]
    fn phase13131_f_open_band_rejected() {
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 0.0), DVec3::Z);
        let open = vec![
            dvec3(0.0, 0.0, 1.0),
            dvec3(5.0, 0.0, 1.0),
            dvec3(5.0, 3.0, 1.0),
        ];
        assert!(parallel_inset_outer_world(&open, &frame, 1.0, 0.5).is_none());
        write_line("open_reject.txt", "open_band_inset=None");
    }

    #[test]
    fn phase13131_g_e2e_multiband_preflight_commit() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        // Side slab Contour remains the reliable Accept path; multi-band provenance asserted.
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let before_fp = rest.occupancy_content_fingerprint();
        let before_vol = rest.remaining_volume_mm3();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(131, 2.0, 40.0)];
        let t0 = Instant::now();
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let eval_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let contour: Vec<_> = rep
            .candidates
            .iter()
            .filter(|c| c.operation_kind == Some(OperationKind::ContourMilling))
            .collect();
        write_line(
            "e2e_candidates.txt",
            &format!(
                "contour_n={} z_bands={:?} eval_ms={eval_ms:.2}",
                contour.len(),
                contour
                    .iter()
                    .map(|c| (c.z_band_id, c.z_band_z_min_mm, c.z_band_z_max_mm, c.status))
                    .collect::<Vec<_>>()
            ),
        );
        write_line("perf.txt", &format!("evaluate_candidates_ms={eval_ms:.2}"));
        assert!(contour.iter().any(|c| c.z_band_id.is_some()));
        let cand = contour
            .iter()
            .find(|c| {
                matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
            })
            .expect("feasible Contour band");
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
            OperationId(131311),
            ToolpathId(131312),
        )
        .unwrap();
        let pf_ms = t_pf.elapsed().as_secs_f64() * 1000.0;
        write_line(
            "e2e_preflight.txt",
            &format!(
                "status={:?} rem {:.1}→{:.1} gouge {:.1}→{:.1} removed={:.1} feed={} carved={} ms={pf_ms:.1}",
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
        write_line("perf.txt", &format!("preflight_ms={pf_ms:.1}"));
        assert!(
            pkg.preflight.status.is_accepted(),
            "expected accepted, got {:?}",
            pkg.preflight.status
        );
        assert!(pkg.preflight.removed_remaining_mm3 > rest.cell_volume_mm3() * 0.5);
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

        let mut cam = CamSession::new();
        cam.rest3d = Some(rest.clone());
        cam.last_rest_material_comparison = Some(cmp.clone());
        cam.last_rest_preflight = Some(pkg.clone());
        let mut sc = Scene::new();
        let t_c = Instant::now();
        cam.commit_rest_preflight(&mut sc).expect("commit");
        let commit_ms = t_c.elapsed().as_secs_f64() * 1000.0;
        write_line("perf.txt", &format!("commit_ms={commit_ms:.3}"));
        assert_eq!(
            cam.rest3d.as_ref().unwrap().occupancy_snapshot(),
            after.occupancy_snapshot()
        );
        assert!(cam.commit_rest_preflight(&mut sc).is_err());
        write_line("commit.txt", "bit-identical + double-commit rejected");
    }

    #[test]
    fn phase13131_h_reject_preserves_occupancy() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let fp = rest.occupancy_content_fingerprint();
        let snap = rest.occupancy_snapshot();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();

        // Reject 1: tool too large
        let huge = endmill(199, 80.0, 40.0);
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[huge],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let r1 = rep.candidates.iter().any(|c| {
            matches!(
                c.status,
                RestMachiningStatus::ToolTooLarge
                    | RestMachiningStatus::InsufficientSafeRegion
                    | RestMachiningStatus::GeometryInsufficient
            )
        });
        write_line("reject.txt", &format!("huge_tool reject={r1}"));
        assert!(r1);
        assert_eq!(rest.occupancy_content_fingerprint(), fp);

        // Reject 2: tilted axis
        let tilt = (DVec3::Z + DVec3::X * 0.5).normalize();
        let rep2 = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[endmill(198, 2.0, 40.0)],
            doc.bodies[0].id,
            tilt,
        );
        let r2 = rep2
            .candidates
            .iter()
            .any(|c| matches!(c.status, RestMachiningStatus::MachineCapabilityLimited));
        write_line("reject.txt", &format!("tilt reject={r2}"));
        assert!(r2);
        assert_eq!(rest.occupancy_snapshot(), snap);
        write_line("reject.txt", "productive occupancy unchanged after rejects");
    }

    #[test]
    fn phase13131_i_island_step_regression() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("island step");
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 0.5);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(140, 2.0, 50.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let pocket = rep.candidates.iter().any(|c| {
            c.operation_kind == Some(OperationKind::PocketMilling)
                && !c.inner_boundary_polylines.is_empty()
        });
        write_line(
            "step_e2e/island.txt",
            &format!("pocket_with_inners={pocket}"),
        );
        assert!(pocket);
    }

    #[test]
    fn phase13131_j_short_flute_reject() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let short = endmill(141, 2.0, 0.4);
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[short],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let hit = rep
            .candidates
            .iter()
            .any(|c| matches!(c.status, RestMachiningStatus::ToolReachInsufficient));
        write_line("reject.txt", &format!("short_flute={hit}"));
        assert!(hit);
    }
}

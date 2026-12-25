//! Phase 13.19 — exclusive GUI-preflight stage profile + bottleneck A/B.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::preflight::write_preflight_stage_profile;
    use crate::cam::rest_machining::{
        AccessibilityContext, Connectivity, RestMachiningStatus, evaluate_rest_candidates,
        extract_rest_components, run_rest_preflight_ex,
        set_envelope_endpoint_check, set_prismatic_analytic_narrow,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve, set_incremental_diagnose,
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
    use std::io::Write;
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_19")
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

    fn endmill(id: u64, diameter: f64, flute: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("EM{diameter}"), diameter);
        t.flute_length = flute;
        t.overall_length = flute + 20.0;
        t.kind = ToolKind::EndMill;
        t
    }

    fn import_step(path: &str) -> (CadDocument, Scene) {
        StepImporter::new(OcctKernel::new())
            .import(std::path::Path::new(path), 0.2)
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

    /// Same stock setup as REST_ADAPTIVE_DEMO (finished BB + 20 mm X pad).
    fn plan_rect_gui_fixture() -> (CadDocument, Scene, StockBox, RestVolume3D) {
        let (doc, scene) = import_step(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/phase8/plan_rect.step"));
        let finished = doc.bounding_box.expect("bb");
        let stock = StockBox::from_aabb(
            Aabb {
                min: finished.min,
                max: dvec3(finished.max.x + 20.0, finished.max.y, finished.max.z),
            },
            0.0,
        );
        // U4: the engage gate (bound = half cell) proves Ø2 adaptive rest only on
        // 0.25 mm Occupancy (the former 0.5/96 grid was capped to 1.25 mm cells).
        let rest = RestVolume3D::from_stock_ex(&stock, 0.25, 480);
        (doc, scene, stock, rest)
    }

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    /// One end-to-end run on plan_rect with table and work envelope, once with the
    /// table as B-Rep (OCCT) and once analytically: same verdict and same material,
    /// the source stays untouched, and the commit takes over exactly the simulation.
    #[test]
    fn table_brep_and_analytic_agree_and_commit_matches() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_incremental_diagnose(true);
        set_stamp_make_mut_once(true);
        set_stamp_tight_candidates(true);
        let (doc, scene, stock, rest) = plan_rect_gui_fixture();
        let before_fp = rest.occupancy_content_fingerprint();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let mut tools = vec![endmill(191, 2.0, 80.0)];
        tools[0].name = "Demo-EM2".into();
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = rep
            .candidates
            .iter()
            .find(|c| {
                c.operation_kind == Some(OperationKind::AdaptiveClearing)
                    && matches!(
                        c.status,
                        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                    )
            })
            .expect("adaptive");
        // GUI-equivalent obstacles: work envelope + prismatic ExactKnown table CAD.
        let m = 20.0;
        let env = Aabb {
            min: dvec3(
                stock.aabb.min.x - m,
                stock.aabb.min.y - m,
                stock.aabb.min.z - m,
            ),
            max: dvec3(
                stock.aabb.max.x + m,
                stock.aabb.max.y + m,
                stock.aabb.max.z + m,
            ),
        };
        let table_bb = crate::cam::machine::machine_table_aabb(Some(&stock));
        let table_cad = crate::cam::machine::machine_table_cad(&table_bb);
        let access_ctx = AccessibilityContext {
            stock: Some(&stock),
            table: Some(&table_bb),
            table_cad: table_cad.as_ref(),
            work_envelope: Some(&env),
            envelope_quality:
                crate::cam::rest_machining::GeometryQuality::ConservativeBoundingVolume,
            sample_count: 96,
            ..AccessibilityContext::default()
        };

        set_envelope_endpoint_check(true);
        // A = DistShapeShape on prismatic box BREP (reference)
        set_prismatic_analytic_narrow(false);
        let t0 = Instant::now();
        let a = run_rest_preflight_ex(
            cand,
            0,
            &rest,
            &stock,
            &tools[0],
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            OperationId(1910),
            ToolpathId(1911),
            Some(&access_ctx),
        )
        .unwrap();
        let a_ms = t0.elapsed().as_secs_f64() * 1000.0;

        // B = analytic cylinder↔AABB (production)
        set_prismatic_analytic_narrow(true);
        let t1 = Instant::now();
        let b = run_rest_preflight_ex(
            cand,
            0,
            &rest,
            &stock,
            &tools[0],
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            OperationId(1912),
            ToolpathId(1913),
            Some(&access_ctx),
        )
        .unwrap();
        let b_ms = t1.elapsed().as_secs_f64() * 1000.0;

        assert!(
            b.preflight.status.is_accepted(),
            "expected Accepted, got {:?}",
            b.preflight.status
        );
        assert_eq!(a.preflight.status, b.preflight.status);
        assert_eq!(a.preflight.collision_status, b.preflight.collision_status);
        assert_eq!(a.preflight.swept_segments, b.preflight.swept_segments);
        assert_eq!(
            a.preflight.swept_subdivisions,
            b.preflight.swept_subdivisions
        );
        assert_eq!(
            a.after_volume.as_ref().map(|v| v.occupancy_snapshot()),
            b.after_volume.as_ref().map(|v| v.occupancy_snapshot())
        );
        assert_eq!(
            a.after_volume
                .as_ref()
                .map(|v| v.occupancy_content_fingerprint()),
            b.after_volume
                .as_ref()
                .map(|v| v.occupancy_content_fingerprint())
        );
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);
        write_preflight_stage_profile(&a.preflight, "ab_table_brep");
        write_preflight_stage_profile(&b.preflight, "ab_table_analytic");
        write_line(
            "logs",
            "ab_envelope.txt",
            &format!(
                "A_prismatic_BREP access={:.1} total={:.1} status={:?}\n\
                 B_prismatic_analytic access={:.1} total={:.1} status={:?}\n\
                 occupied_identical=true swept_seg={:?} subdiv={:?}",
                a.preflight.accessibility_ms,
                a_ms,
                a.preflight.status,
                b.preflight.accessibility_ms,
                b_ms,
                b.preflight.status,
                a.preflight.swept_segments,
                a.preflight.swept_subdivisions
            ),
        );
        let _ = std::fs::write(
            art().join("AB_VALIDATION.md"),
            format!(
                "# AB_VALIDATION — Phase 13.19\n\n\
                 A = DistShapeShape on ExactKnown prismatic table box BREP.\n\
                 B = analytic cylinder↔AABB (≡ box solid) + envelope endpoints.\n\n\
                 status/collision/swept/occupied[] identical.\n\
                 A access={:.1} ms total={:.1}\n\
                 B access={:.1} ms total={:.1}\n",
                a.preflight.accessibility_ms, a_ms, b.preflight.accessibility_ms, b_ms
            ),
        );
        set_prismatic_analytic_narrow(true);
        set_envelope_endpoint_check(true);

        let mut cam = CamSession::new();
        cam.rest3d = Some(rest.clone());
        cam.last_rest_material_comparison = Some(cmp.clone());
        cam.last_rest_preflight = Some(b.clone());
        cam.commit_rest_preflight(&mut Scene::new()).unwrap();
        assert_eq!(
            cam.rest3d.as_ref().unwrap().occupancy_snapshot(),
            b.after_volume.as_ref().unwrap().occupancy_snapshot()
        );

        let vm = &b.preflight.volume_metrics;
        let occt = &a.preflight.volume_metrics;
        assert!(vm.analytic_narrow_calls > 0 && occt.brep_queries > 0);
        assert_eq!(
            vm.analytic_unknown, 0,
            "analytic Unknown on the GUI path would fall back to OCCT"
        );
        // Judged per query and against OCCT measured in the same run: the total
        // grows with the path (0.05 µs × 300 000 queries ≈ 15 ms), so a limit on
        // the sum is a limit on the path length.
        let per_query_us = vm.analytic_narrow_ms * 1000.0 / vm.analytic_narrow_calls as f64;
        let occt_us = occt.brep_distance_ms * 1000.0 / occt.brep_queries as f64;
        assert!(
            per_query_us < 0.5 && per_query_us < 0.01 * occt_us,
            "analytic narrow {per_query_us:.4} µs per query lost the gain over OCCT ({occt_us:.1} µs)"
        );
        assert!(
            b.preflight.accessibility_ms + 50.0 < a.preflight.accessibility_ms
                || b_ms + 50.0 < a_ms,
            "analytic path must be faster on GUI-like context"
        );
    }
}

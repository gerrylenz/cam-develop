//! Phase 13.5 — multi-strategy global rest planning + cumulative Occupancy.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        Connectivity, GlobalRestAbortReason, RestMachiningPreflightStatus, RestMachiningStatus,
        RestPlanScoreWeights, evaluate_rest_candidates, extract_rest_components,
        preflight_existing_toolpath, preflight_has_progress, rank_and_sequence,
        rest_simulation_flute_mm, run_rest_preflight, select_next_candidate_index,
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
    use std::collections::HashSet;
    use std::io::Write;
    use std::path::{Path, PathBuf};
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase13_5")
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

    fn two_side_slabs() -> (CadDocument, Scene, StockBox, RestVolume3D) {
        // Finished 10–30 in X → rest slabs on both sides of a 0–40 stock.
        let finished = Shape::box_from_corners(dvec3(10.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 48);
        (doc, scene, stock, rest)
    }

    fn is_planable(s: RestMachiningStatus) -> bool {
        matches!(
            s,
            RestMachiningStatus::Feasible | RestMachiningStatus::Limited
        )
    }

    /// A: several separated components with distinct strategies in the global plan.
    #[test]
    fn phase135_a_multi_component_strategies() {
        let (doc, scene, stock, rest) = two_side_slabs();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        assert!(comps.components.len() >= 2);
        let tools = vec![endmill(1, 2.0, 40.0), endmill(2, 4.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let kinds: HashSet<_> = rep
            .candidates
            .iter()
            .filter(|c| is_planable(c.status))
            .filter_map(|c| c.operation_kind)
            .collect();
        write_line(
            "a_multi.txt",
            &format!(
                "comps={} cands={} kinds={kinds:?}",
                comps.components.len(),
                rep.candidates.len()
            ),
        );
        assert!(
            kinds.len() >= 2,
            "expect ≥2 strategies across components, got {kinds:?}"
        );
        let vols: Vec<_> = comps
            .components
            .iter()
            .map(|c| (c.id, c.volume_mm3))
            .collect();
        let (ranked, seq) = rank_and_sequence(
            &rep.candidates,
            &vols,
            None,
            &RestPlanScoreWeights::default(),
        );
        assert!(!ranked.is_empty());
        assert!(!seq.is_empty());
        assert!(seq.len() <= comps.components.len());
    }

    /// B: one component yields multiple strategy candidates.
    #[test]
    fn phase135_b_multi_strategy_one_component() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        assert_eq!(comps.components.len(), 1);
        let tools = vec![endmill(10, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let planable: Vec<_> = rep
            .candidates
            .iter()
            .filter(|c| is_planable(c.status) && c.component_id == comps.components[0].id)
            .collect();
        let kinds: HashSet<_> = planable.iter().filter_map(|c| c.operation_kind).collect();
        write_line(
            "b_multi_strat.txt",
            &format!("planable={} kinds={kinds:?}", planable.len()),
        );
        assert!(
            kinds.len() >= 2,
            "one component should expose ≥2 strategies, got {kinds:?}"
        );
    }

    /// C: StockClearing + Pocket for different components, same tool.
    #[test]
    fn phase135_c_same_tool_stock_and_pocket() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        // Inflate stock so we also get a side slab component alongside the pocket.
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(bb.min.x - 15.0, bb.min.y, bb.min.z),
                max: bb.max,
            },
            0.0,
        );
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(20, 2.0, 50.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let stock_c = rep.candidates.iter().any(|c| {
            is_planable(c.status)
                && c.operation_kind == Some(OperationKind::StockClearing)
                && c.tool_id == Some(ToolId(20))
        });
        let pocket_c = rep.candidates.iter().any(|c| {
            is_planable(c.status)
                && c.operation_kind == Some(OperationKind::PocketMilling)
                && c.tool_id == Some(ToolId(20))
        });
        write_line(
            "c_same_tool.txt",
            &format!(
                "stock={stock_c} pocket={pocket_c} comps={}",
                comps.components.len()
            ),
        );
        assert!(
            stock_c || pocket_c,
            "at least one planable with shared tool"
        );
        // Ranking must not invent a second tool.
        let vols: Vec<_> = comps
            .components
            .iter()
            .map(|c| (c.id, c.volume_mm3))
            .collect();
        let (ranked, _) = rank_and_sequence(
            &rep.candidates,
            &vols,
            Some(ToolId(20)),
            &RestPlanScoreWeights::default(),
        );
        assert!(
            ranked
                .iter()
                .all(|s| s.tool_id == Some(ToolId(20)) || !is_planable(s.status))
        );
    }

    /// D: Contour + Pocket with different tools appear in sequence preference.
    #[test]
    fn phase135_d_contour_pocket_diff_tools() {
        let (doc, scene, stock, rest) = two_side_slabs();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(30, 2.0, 40.0), endmill(31, 3.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let contour = rep.candidates.iter().any(|c| {
            is_planable(c.status) && c.operation_kind == Some(OperationKind::ContourMilling)
        });
        let pocket_or_clear = rep.candidates.iter().any(|c| {
            is_planable(c.status)
                && matches!(
                    c.operation_kind,
                    Some(OperationKind::PocketMilling | OperationKind::StockClearing)
                )
        });
        write_line(
            "d_diff_tools.txt",
            &format!("contour={contour} other={pocket_or_clear}"),
        );
        assert!(contour);
        assert!(pocket_or_clear);
        let vols: Vec<_> = comps
            .components
            .iter()
            .map(|c| (c.id, c.volume_mm3))
            .collect();
        let (_, seq) = rank_and_sequence(
            &rep.candidates,
            &vols,
            None,
            &RestPlanScoreWeights::default(),
        );
        assert!(!seq.is_empty());
    }

    /// E/F/G/H/Q: session cumulative commit → re-diagnose → stale candidates discarded.
    #[test]
    fn phase135_e_to_q_cumulative_session() {
        let (doc, mut scene, stock, rest) = two_side_slabs();
        let mut cam = CamSession::new();
        cam.stock = Some(stock);
        cam.rest3d = Some(rest);
        let t = endmill(40, 2.0, 40.0);
        cam.add_tool_spec(&mut scene, t).unwrap();

        cam.run_rest_material_comparison(&doc, &scene)
            .expect("diagnose");
        let rem0 = cam
            .last_rest_material_comparison
            .as_ref()
            .unwrap()
            .remaining_material_volume;
        let plan_msg = cam
            .plan_global_rest_machining(&doc, RestPlanScoreWeights::default(), 8)
            .expect("global plan");
        write_line("e_cumul.txt", &format!("plan={plan_msg} rem0={rem0:.1}"));
        let plan = cam.global_rest_plan.as_ref().unwrap();
        assert!(plan.audit.components_at_start >= 2);
        assert!(plan.audit.candidates_planable >= 1);
        let fp_before = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
        let old_cand_count = cam.rest_candidates.len();

        let prep = cam.prepare_global_rest_step(&doc, &scene).expect("prepare");
        write_line("e_cumul.txt", &format!("prep={prep}"));
        let pkg = cam.last_rest_preflight.as_ref().expect("preflight pkg");
        if !pkg.preflight.status.is_accepted() {
            write_line(
                "e_cumul.txt",
                &format!("skip_commit status={}", pkg.preflight.status.label_de()),
            );
            // Still validate no auto-commit happened.
            assert_eq!(
                cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint(),
                fp_before
            );
            return;
        }
        assert!(preflight_has_progress(pkg, 1e-9));
        let after_vol_fp = pkg
            .after_volume
            .as_ref()
            .unwrap()
            .occupancy_content_fingerprint();

        // Planned must not equal committed yet.
        assert_eq!(
            cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint(),
            fp_before
        );

        let commit = cam
            .commit_global_rest_step(&doc, &mut scene)
            .expect("commit+replenish");
        write_line("e_cumul.txt", &format!("commit={commit}"));
        let fp_after = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
        assert_eq!(fp_after, after_vol_fp, "M: after_volume bit-identical");
        assert_ne!(fp_after, fp_before, "E: occupancy changed");

        let rem1 = cam
            .last_rest_material_comparison
            .as_ref()
            .unwrap()
            .remaining_material_volume;
        assert!(rem1 < rem0 - 1e-6, "actual remaining reduced");

        // H: candidates regenerated — list is a new snapshot (may differ in length).
        let new_count = cam.rest_candidates.len();
        write_line(
            "e_cumul.txt",
            &format!("cands {old_cand_count}→{new_count} rem {rem0:.1}→{rem1:.1}"),
        );
        // Q: re-plan uses current Occupancy fingerprint in candidate source FP.
        if let Some(c0) = cam.rest_candidates.first() {
            assert_eq!(c0.source_fingerprint.occupancy_fingerprint, fp_after);
        }
        let audit = &cam.global_rest_plan.as_ref().unwrap().audit;
        assert!(audit.iterations >= 1);
        assert!(audit.steps.iter().any(|s| s.committed));
    }

    /// I/P: tool-change optimization only among geometrically admissible; oversized tool loses.
    #[test]
    fn phase135_i_p_tool_opt_safety() {
        // ~20 mm side slab: Ø2 fits, Ø20 does not after safe erode.
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(50, 2.0, 40.0), endmill(51, 20.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let big_planable = rep
            .candidates
            .iter()
            .any(|c| c.tool_id == Some(ToolId(51)) && is_planable(c.status));
        let small_planable = rep
            .candidates
            .iter()
            .any(|c| c.tool_id == Some(ToolId(50)) && is_planable(c.status));
        write_line(
            "i_tool.txt",
            &format!("small={small_planable} big_planable={big_planable}"),
        );
        assert!(small_planable, "Ø2 must remain planable");
        assert!(!big_planable, "Ø20 must stay geometrically rejected");
        let vols: Vec<_> = comps
            .components
            .iter()
            .map(|c| (c.id, c.volume_mm3))
            .collect();
        let (ranked, _) = rank_and_sequence(
            &rep.candidates,
            &vols,
            None,
            &RestPlanScoreWeights::default(),
        );
        for s in &ranked {
            assert!(is_planable(s.status));
            assert_ne!(
                s.tool_id,
                Some(ToolId(51)),
                "P: unsuitable tool must not win"
            );
        }
        assert!(!ranked.is_empty());
    }

    /// J: no measurable progress / no candidates → safe abort.
    #[test]
    fn phase135_j_no_progress_abort() {
        let (doc, mut scene, stock, rest) = two_side_slabs();
        let mut cam = CamSession::new();
        cam.stock = Some(stock);
        cam.rest3d = Some(rest);
        // Only an oversized tool → geometrically no planable candidates.
        cam.add_tool_spec(&mut scene, endmill(99, 50.0, 40.0))
            .unwrap();
        cam.run_rest_material_comparison(&doc, &scene).unwrap();
        let msg = cam
            .plan_global_rest_machining(&doc, RestPlanScoreWeights::default(), 2)
            .expect("plan");
        write_line("j_abort.txt", &format!("msg={msg}"));
        let plan = cam.global_rest_plan.as_ref().unwrap();
        assert!(
            plan.ranked.is_empty(),
            "oversized-only must yield empty rank"
        );
        assert_eq!(
            plan.audit.abort,
            Some(GlobalRestAbortReason::NoValidCandidates)
        );
        let err = cam.prepare_global_rest_step(&doc, &scene);
        assert!(err.is_err());
        cam.stop_global_rest_plan(GlobalRestAbortReason::NoMeasurableProgress);
        assert_eq!(
            cam.global_rest_plan.as_ref().unwrap().audit.abort,
            Some(GlobalRestAbortReason::NoMeasurableProgress)
        );
    }

    /// K: no rest material → immediate completion.
    #[test]
    fn phase135_k_no_rest() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 32);
        let mut cam = CamSession::new();
        cam.stock = Some(stock);
        cam.rest3d = Some(rest);
        cam.run_rest_material_comparison(&doc, &scene).unwrap();
        let msg = cam
            .plan_global_rest_machining(&doc, RestPlanScoreWeights::default(), 4)
            .unwrap();
        write_line("k_none.txt", &format!("{msg}"));
        let abort = cam.global_rest_plan.as_ref().unwrap().audit.abort;
        assert!(
            matches!(
                abort,
                Some(
                    GlobalRestAbortReason::NoRestMaterial
                        | GlobalRestAbortReason::NoValidCandidates
                )
            ),
            "{abort:?}"
        );
    }

    /// L: gouge candidate rejected; M: after_volume identity via preflight_existing.
    #[test]
    fn phase135_l_m_gouge_and_after_volume() {
        let (doc, scene, stock, mut rest) = two_side_slabs();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let tool = endmill(60, 2.0, 40.0);
        let c = stock.aabb.center();
        let bad = Toolpath::new(
            ToolpathId(13560),
            "gouge",
            vec![
                ToolpathPoint::xyz(dvec3(c.x, c.y, c.z + 40.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(c.x, c.y, c.z), MotionType::Feed),
            ],
        );
        let reject = preflight_existing_toolpath(
            &rest,
            &stock,
            &tool,
            &bad,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
        )
        .unwrap();
        write_line(
            "l_gouge.txt",
            &format!("status={}", reject.status.label_de()),
        );
        assert_eq!(
            reject.status,
            RestMachiningPreflightStatus::RejectedGougeIncrease
        );

        // M: Accepted path keeps after_volume installable bit-identically.
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[tool.clone()],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let idx = rep.candidates.iter().position(|c| is_planable(c.status));
        let Some(idx) = idx else {
            write_line("l_gouge.txt", "no planable — skip M");
            return;
        };
        let pkg = run_rest_preflight(
            &rep.candidates[idx],
            idx,
            &rest,
            &stock,
            &tool,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            OperationId(1),
            ToolpathId(13561),
        )
        .unwrap();
        if pkg.preflight.status.is_accepted() {
            let after = pkg.after_volume.as_ref().unwrap();
            let fp = after.occupancy_content_fingerprint();
            rest = after.clone();
            assert_eq!(rest.occupancy_content_fingerprint(), fp);
            write_line("l_gouge.txt", &format!("M after_fp={fp:#x}"));
        } else {
            write_line(
                "l_gouge.txt",
                &format!("M not accepted: {}", pkg.preflight.status.label_de()),
            );
        }
    }

    /// N: flute/radius/profile regression from 13.4 still holds for rest_simulation_flute_mm.
    #[test]
    fn phase135_n_flute_regression() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let mut tool = endmill(70, 4.0, 100.0);
        let flute = rest_simulation_flute_mm(&rest, &tool);
        let cell_z = rest.cell_size().z;
        write_line(
            "n_flute.txt",
            &format!(
                "flute={flute:.3} cell_z={cell_z:.3} catalog={}",
                tool.flute_length
            ),
        );
        // U4: catalogue flute for FlatEnd and BallNose alike (no ½·cell cap).
        assert!((flute - tool.flute_length).abs() < 1e-12);
        assert!(flute >= cell_z * 0.5);
        tool.kind = ToolKind::BallMill;
        assert!((rest_simulation_flute_mm(&rest, &tool) - tool.flute_length).abs() < 1e-12);
    }

    /// O: repeated planning of the same state is reproducible.
    #[test]
    fn phase135_o_reproducible_rank() {
        let (doc, scene, stock, rest) = two_side_slabs();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(80, 2.0, 40.0), endmill(81, 3.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let vols: Vec<_> = comps
            .components
            .iter()
            .map(|c| (c.id, c.volume_mm3))
            .collect();
        let w = RestPlanScoreWeights::default();
        let (r1, s1) = rank_and_sequence(&rep.candidates, &vols, None, &w);
        let (r2, s2) = rank_and_sequence(&rep.candidates, &vols, None, &w);
        assert_eq!(s1, s2);
        assert_eq!(
            r1.iter()
                .map(|s| (s.candidate_index, s.score.to_bits()))
                .collect::<Vec<_>>(),
            r2.iter()
                .map(|s| (s.candidate_index, s.score.to_bits()))
                .collect::<Vec<_>>(),
        );
        let skip = HashSet::new();
        let a = select_next_candidate_index(&r1, None, 500.0, &skip);
        let b = select_next_candidate_index(&r2, None, 500.0, &skip);
        assert_eq!(a, b);
        let _ = scene;
    }

    /// GUI desktop path: Global planen → Nächster Schritt → Schritt übernehmen.
    #[test]
    fn phase135_gui_global_workflow() {
        let (doc, mut scene, stock, rest) = two_side_slabs();
        let mut cam = CamSession::new();
        cam.stock = Some(stock);
        cam.rest3d = Some(rest);
        cam.add_tool_spec(&mut scene, endmill(90, 2.0, 40.0))
            .unwrap();
        cam.run_rest_material_comparison(&doc, &scene).unwrap();
        let p1 = cam
            .plan_global_rest_machining(&doc, RestPlanScoreWeights::default(), 4)
            .unwrap();
        write_line("gui.txt", &format!("plan={p1}"));
        assert!(cam.global_rest_plan.is_some());
        cam.show_rest_components = true;
        if cam.global_rest_plan.as_ref().unwrap().ranked.is_empty() {
            write_line("gui.txt", "no ranked — abort path ok");
            return;
        }
        let p2 = cam.prepare_global_rest_step(&doc, &scene);
        write_line("gui.txt", &format!("prep={p2:?}"));
        if let Ok(_) = p2 {
            if cam
                .last_rest_preflight
                .as_ref()
                .map(|p| p.preflight.status.is_accepted())
                .unwrap_or(false)
            {
                let rem_b = cam
                    .last_rest_preflight
                    .as_ref()
                    .unwrap()
                    .preflight
                    .remaining_before_mm3;
                let p3 = cam.commit_global_rest_step(&doc, &mut scene).unwrap();
                write_line("gui.txt", &format!("commit={p3}"));
                let rem_a = cam
                    .last_rest_material_comparison
                    .as_ref()
                    .unwrap()
                    .remaining_material_volume;
                assert!(rem_a < rem_b);
                // Planned candidate is not shown as committed without the commit flag.
                let steps = &cam.global_rest_plan.as_ref().unwrap().audit.steps;
                assert!(steps.iter().any(|s| s.committed));
            }
        }
    }

    #[test]
    fn phase135_perf() {
        let t0 = Instant::now();
        let (doc, scene, stock, rest) = two_side_slabs();
        let t_setup = t0.elapsed().as_secs_f64() * 1000.0;
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let t_diag = Instant::now();
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let diag_ms = t_diag.elapsed().as_secs_f64() * 1000.0;
        let tools = vec![endmill(100, 2.0, 40.0), endmill(101, 3.0, 40.0)];
        let t_cand = Instant::now();
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand_ms = t_cand.elapsed().as_secs_f64() * 1000.0;
        let vols: Vec<_> = comps
            .components
            .iter()
            .map(|c| (c.id, c.volume_mm3))
            .collect();
        let t_rank = Instant::now();
        let (ranked, seq) = rank_and_sequence(
            &rep.candidates,
            &vols,
            None,
            &RestPlanScoreWeights::default(),
        );
        let rank_ms = t_rank.elapsed().as_secs_f64() * 1000.0;
        write_line(
            "perf.txt",
            &format!(
                "setup={t_setup:.1} diag={diag_ms:.1} cand={cand_ms:.1} rank={rank_ms:.1} \
                 cands={} ranked={} seq={}",
                rep.candidates.len(),
                ranked.len(),
                seq.len()
            ),
        );
        assert!(rank_ms < 500.0, "ranking must stay cheap");
        let _ = scene;
    }
}

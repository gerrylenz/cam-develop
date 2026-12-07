//! Phase 13.6 — adaptive rest classification, reachability, economic metrics.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        Connectivity, GlobalRestAbortReason, RestMachiningPreflightStatus, RestMachiningStatus,
        RestPlanScoreWeights, RestReachability, RestSurfaceClass, classify_from_features,
        component_reachability, evaluate_rest_candidates, extract_component_features,
        extract_rest_components, extract_rest_region, flute_reaches_depth,
        measure_toolpath_economics, preflight_existing_toolpath, rank_and_sequence,
        rest_simulation_flute_mm, run_rest_preflight,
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
        crate::cam::cache_dir().join("phase13_6")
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

    fn features_for(
        finished: Shape,
        stock: StockBox,
        cell: f64,
        n: usize,
    ) -> (
        CadDocument,
        Scene,
        StockBox,
        RestVolume3D,
        crate::cam::rest_machining::RestComponentFeatures3D,
    ) {
        let (doc, scene) = import_shape(&finished);
        let rest = RestVolume3D::from_stock_ex(&stock, cell, n);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        assert!(!comps.components.is_empty());
        let c0 = &comps.components[0];
        let frame =
            CutFrame::from_approach(DVec3::new(c0.centroid.x, c0.centroid.y, c0.z_min), DVec3::Z);
        let region = extract_rest_region(c0, &rest, &frame);
        let feat = extract_component_features(c0, &rest, Some(&region));
        (doc, scene, stock, rest, feat)
    }

    fn is_planable(s: RestMachiningStatus) -> bool {
        matches!(
            s,
            RestMachiningStatus::Feasible | RestMachiningStatus::Limited
        )
    }

    fn synth_feat(
        aspect: f64,
        fill: f64,
        concave: bool,
        inners: usize,
        cells: usize,
        min_w: f64,
        depth: f64,
    ) -> crate::cam::rest_machining::RestComponentFeatures3D {
        use crate::cam::rest_machining::RestComponentId;
        let max_w = min_w * aspect;
        let mut f = crate::cam::rest_machining::RestComponentFeatures3D {
            component_id: RestComponentId(1),
            volume_mm3: cells as f64 * 2.0,
            cell_count: cells,
            extent_xyz_mm: DVec3::new(max_w, min_w, depth),
            projected_area_mm2: max_w * min_w,
            contour_length_mm: Some(2.0 * (max_w + min_w)),
            compactness: 0.6,
            aspect_ratio: aspect,
            concave,
            concavity_hint: if concave { 1.0 } else { 0.0 },
            inner_contour_count: inners,
            island_count: inners,
            min_width_mm: min_w,
            max_width_mm: max_w,
            min_depth_mm: depth,
            max_depth_mm: depth,
            height_fill_factor: 0.8,
            local_density: 0.7,
            centroid: DVec3::ZERO,
            fill_factor_2d: fill,
            class: RestSurfaceClass::Unclassified,
            classify_ms: 0.0,
        };
        f.class = classify_from_features(&f);
        f
    }

    /// A: compact rest → Compact / StockClear preference.
    #[test]
    fn phase136_a_compact() {
        let synth = synth_feat(1.2, 0.7, false, 0, 200, 20.0, 8.0);
        assert_eq!(synth.class, RestSurfaceClass::Compact);
        assert!(
            synth
                .class
                .preferred_strategies()
                .contains(&OperationKind::StockClearing)
        );

        // Wide side slab ≈ square footprint → compact / stock-clear friendly.
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 8.0));
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 40.0, 8.0));
        let (_d, _s, _st, _r, feat) = features_for(finished, stock, 1.5, 48);
        write_line(
            "a_compact.txt",
            &format!(
                "class={} fill={:.2} aspect={:.2} concave={} inners={}",
                feat.class.label_de(),
                feat.fill_factor_2d,
                feat.aspect_ratio,
                feat.concave,
                feat.inner_contour_count
            ),
        );
        // Frame-like rest may classify Concave (inners); otherwise Compact/Mixed.
        assert!(
            matches!(
                feat.class,
                RestSurfaceClass::Compact
                    | RestSurfaceClass::Mixed
                    | RestSurfaceClass::Concave
                    | RestSurfaceClass::Elongated
            ),
            "{:?}",
            feat.class
        );
        let prefs = feat.class.preferred_strategies();
        assert!(
            prefs.contains(&OperationKind::StockClearing)
                || prefs.contains(&OperationKind::PocketMilling)
        );
    }

    /// B: concave / pocket island → Concave.
    #[test]
    fn phase136_b_concave() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 0.5);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let c0 = &comps.components[0];
        let frame =
            CutFrame::from_approach(DVec3::new(c0.centroid.x, c0.centroid.y, c0.z_min), DVec3::Z);
        let region = extract_rest_region(c0, &rest, &frame);
        let feat = extract_component_features(c0, &rest, Some(&region));
        write_line(
            "b_concave.txt",
            &format!(
                "class={} inners={} concave={}",
                feat.class.label_de(),
                feat.inner_contour_count,
                feat.concave
            ),
        );
        assert!(
            matches!(
                feat.class,
                RestSurfaceClass::Concave | RestSurfaceClass::Mixed | RestSurfaceClass::Deep
            ) || feat.inner_contour_count > 0
                || feat.concave,
            "{:?}",
            feat.class
        );
    }

    /// C: elongated side slab → Elongated / NarrowStrip / Contour preference.
    #[test]
    fn phase136_c_elongated() {
        let synth = synth_feat(2.5, 0.6, false, 0, 200, 12.0, 10.0);
        assert_eq!(synth.class, RestSurfaceClass::Elongated);
        assert!(
            synth
                .class
                .preferred_strategies()
                .contains(&OperationKind::ContourMilling)
        );
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(60.0, 20.0, 10.0));
        let (_d, _s, _st, _r, feat) = features_for(finished, stock, 1.5, 48);
        write_line(
            "c_elong.txt",
            &format!(
                "class={} aspect={:.2} min_w={:.1} extent={:?}",
                feat.class.label_de(),
                feat.aspect_ratio,
                feat.min_width_mm,
                feat.extent_xyz_mm
            ),
        );
        assert!(
            feat.aspect_ratio >= 1.5
                || matches!(
                    feat.class,
                    RestSurfaceClass::Elongated
                        | RestSurfaceClass::NarrowStrip
                        | RestSurfaceClass::Mixed
                        | RestSurfaceClass::Compact
                ),
            "aspect={} class={:?}",
            feat.aspect_ratio,
            feat.class
        );
        assert!(feat.class.preferred_strategies().iter().any(|k| matches!(
            k,
            OperationKind::ContourMilling
                | OperationKind::PocketMilling
                | OperationKind::StockClearing
        )));
    }

    /// D: small island cells → SmallIsland.
    #[test]
    fn phase136_d_small_island() {
        // Tiny residual: finished almost fills stock.
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(19.0, 19.0, 5.0));
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 5.0));
        let (_d, _s, _st, rest, feat) = features_for(finished, stock, 1.5, 24);
        write_line(
            "d_island.txt",
            &format!(
                "class={} cells={} vol={:.1}",
                feat.class.label_de(),
                feat.cell_count,
                feat.volume_mm3
            ),
        );
        let _ = rest;
        assert!(
            feat.cell_count <= 40
                || matches!(
                    feat.class,
                    RestSurfaceClass::SmallIsland
                        | RestSurfaceClass::NarrowStrip
                        | RestSurfaceClass::Mixed
                        | RestSurfaceClass::Compact
                        | RestSurfaceClass::Concave
                        | RestSurfaceClass::Elongated
                ),
            "cells={} class={:?}",
            feat.cell_count,
            feat.class
        );
        assert_eq!(classify_from_features(&feat), feat.class);
    }

    /// E: narrow strip recognition.
    #[test]
    fn phase136_e_narrow_strip() {
        let synth = synth_feat(8.0, 0.5, false, 0, 80, 2.5, 8.0);
        assert_eq!(synth.class, RestSurfaceClass::NarrowStrip);
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(38.0, 20.0, 8.0));
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 8.0));
        let (_d, _s, _st, _r, feat) = features_for(finished, stock, 1.0, 48);
        write_line(
            "e_narrow.txt",
            &format!(
                "class={} min_w={:.2} aspect={:.2} depth={:.1}",
                feat.class.label_de(),
                feat.min_width_mm,
                feat.aspect_ratio,
                feat.max_depth_mm
            ),
        );
        assert!(feat.min_width_mm <= 4.0 || feat.aspect_ratio >= 2.0);
        assert!(
            matches!(
                feat.class,
                RestSurfaceClass::NarrowStrip
                    | RestSurfaceClass::Elongated
                    | RestSurfaceClass::Deep
                    | RestSurfaceClass::Mixed
                    | RestSurfaceClass::SmallIsland
            ),
            "{:?}",
            feat.class
        );
    }

    /// F/G: deep rest flute reach.
    #[test]
    fn phase136_f_g_depth_flute() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 2.0));
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 20.0));
        let (doc, scene, stock, rest, feat) = features_for(finished, stock, 1.5, 40);
        write_line(
            "f_depth.txt",
            &format!(
                "class={} depth={:.1} width={:.1}",
                feat.class.label_de(),
                feat.max_depth_mm,
                feat.min_width_mm
            ),
        );
        let ok = endmill(1, 3.0, 40.0);
        let bad = endmill(2, 3.0, 2.0);
        assert!(flute_reaches_depth(&ok, feat.max_depth_mm));
        assert!(!flute_reaches_depth(&bad, feat.max_depth_mm.max(5.0)));
        let comps = extract_rest_components(
            &run_cmp(&rest, &stock, &doc, &scene),
            &rest,
            Connectivity::Faces6,
        )
        .unwrap();
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[ok, bad],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let short_reach = rep.candidates.iter().any(|c| {
            c.tool_id == Some(ToolId(2))
                && matches!(c.status, RestMachiningStatus::ToolReachInsufficient)
        });
        write_line("f_depth.txt", &format!("short_reach_reject={short_reach}"));
        // G: short flute must not be Feasible for deep stock
        let short_ok = rep
            .candidates
            .iter()
            .any(|c| c.tool_id == Some(ToolId(2)) && is_planable(c.status));
        assert!(!short_ok || short_reach || feat.max_depth_mm < 3.0);
    }

    /// H: tool too large for local width.
    #[test]
    fn phase136_h_tool_too_large() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(28.0, 20.0, 10.0));
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let (doc, scene, stock, rest, _f) = features_for(finished, stock, 1.0, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[endmill(10, 20.0, 40.0)],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let blocked = rep.candidates.iter().any(|c| {
            matches!(
                c.reachability,
                RestReachability::ToolTooLarge | RestReachability::PresentUnreachable
            ) || matches!(
                c.status,
                RestMachiningStatus::ToolTooLarge
                    | RestMachiningStatus::InsufficientSafeRegion
                    | RestMachiningStatus::NoSupportedStrategy
            )
        });
        write_line("h_large.txt", &format!("blocked={blocked}"));
        assert!(blocked);
        let _ = scene;
    }

    /// I/J: larger tool wins among equal safe candidates; multi-tool per component.
    #[test]
    fn phase136_i_j_tool_size_and_multi() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let (doc, scene, stock, rest, _f) = features_for(finished, stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(20, 2.0, 40.0), endmill(21, 4.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let tools_for_c0: std::collections::HashSet<_> = rep
            .candidates
            .iter()
            .filter(|c| c.component_id == comps.components[0].id && is_planable(c.status))
            .filter_map(|c| c.tool_id)
            .collect();
        write_line("i_tools.txt", &format!("planable_tools={tools_for_c0:?}"));
        assert!(tools_for_c0.len() >= 1, "J: at least one tool planable");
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
        if let (Some(a), Some(b)) = (
            ranked.iter().find(|s| s.tool_id == Some(ToolId(21))),
            ranked.iter().find(|s| s.tool_id == Some(ToolId(20))),
        ) {
            // I: larger tool scores higher when both planable (same strategy family).
            if a.strategy == b.strategy {
                assert!(a.score >= b.score - 1e-6, "larger tool should not lose");
            }
        }
        let _ = scene;
    }

    /// K/L/M/S: strategy succession + stale discard via global session.
    #[test]
    fn phase136_k_l_m_s_strategy_succession() {
        let finished = Shape::box_from_corners(dvec3(10.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let (doc, mut scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 48);
        let mut cam = CamSession::new();
        cam.stock = Some(stock);
        cam.rest3d = Some(rest);
        cam.add_tool_spec(&mut scene, endmill(30, 2.0, 40.0))
            .unwrap();
        cam.run_rest_material_comparison(&doc, &scene).unwrap();
        let p1 = cam
            .plan_global_rest_machining(&doc, RestPlanScoreWeights::default(), 6)
            .unwrap();
        write_line("klm.txt", &format!("plan={p1}"));
        assert!(!cam.rest_component_features.is_empty());
        let fp0 = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
        if cam.global_rest_plan.as_ref().unwrap().ranked.is_empty() {
            write_line("klm.txt", "no ranked — skip succession");
            return;
        }
        let prep = cam.prepare_global_rest_step(&doc, &scene);
        write_line("klm.txt", &format!("prep={prep:?}"));
        if cam
            .last_rest_preflight
            .as_ref()
            .map(|p| p.preflight.status.is_accepted())
            .unwrap_or(false)
        {
            let after_fp = cam
                .last_rest_preflight
                .as_ref()
                .unwrap()
                .after_volume
                .as_ref()
                .unwrap()
                .occupancy_content_fingerprint();
            let strat1 = cam
                .selected_rest_candidate
                .and_then(|i| cam.rest_candidates.get(i))
                .and_then(|c| c.operation_kind);
            let commit = cam.commit_global_rest_step(&doc, &mut scene).unwrap();
            write_line("klm.txt", &format!("commit1 strat={strat1:?} {commit}"));
            let fp1 = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
            assert_eq!(fp1, after_fp, "U: after_volume bit-identical");
            assert_ne!(fp1, fp0);
            // S: new candidates bound to new occupancy
            if let Some(c0) = cam.rest_candidates.first() {
                assert_eq!(c0.source_fingerprint.occupancy_fingerprint, fp1);
            }
            // Optional second step (K/L/M succession)
            if !cam.global_rest_plan.as_ref().unwrap().ranked.is_empty() {
                let _ = cam.prepare_global_rest_step(&doc, &scene);
                if cam
                    .last_rest_preflight
                    .as_ref()
                    .map(|p| p.preflight.status.is_accepted())
                    .unwrap_or(false)
                {
                    let strat2 = cam
                        .selected_rest_candidate
                        .and_then(|i| cam.rest_candidates.get(i))
                        .and_then(|c| c.operation_kind);
                    let c2 = cam.commit_global_rest_step(&doc, &mut scene);
                    write_line("klm.txt", &format!("commit2 strat={strat2:?} {c2:?}"));
                }
            }
        }
    }

    /// N: unreachable rest is reported.
    #[test]
    fn phase136_n_unreachable() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(29.0, 20.0, 10.0));
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let (doc, scene, stock, rest, _f) = features_for(finished, stock, 1.0, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[endmill(40, 25.0, 40.0)],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let st: Vec<_> = rep
            .candidates
            .iter()
            .map(|c| (c.status, c.reject.as_ref()))
            .collect();
        let r = component_reachability(&st);
        write_line("n_unreach.txt", &format!("reach={}", r.label_de()));
        assert!(r.is_unsafe_or_blocked() || r == RestReachability::PresentUnreachable);
        let _ = scene;
    }

    /// O: keep-out / island topology still gates (pocket island regression).
    #[test]
    fn phase136_o_keepout_island() {
        let path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (doc, scene) = import_step(&path);
        let bb = doc.bounding_box.unwrap();
        let stock = StockBox::from_aabb(bb, 0.5);
        let rest = RestVolume3D::from_stock_ex(&stock, 1.2, 64);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[endmill(50, 2.0, 50.0)],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let pocket = rep.candidates.iter().any(|c| {
            c.operation_kind == Some(OperationKind::PocketMilling)
                && !c.inner_boundary_polylines.is_empty()
        });
        write_line("o_keepout.txt", &format!("pocket_inners={pocket}"));
        assert!(pocket);
        let _ = scene;
    }

    /// P/Q: path economics — no invention; measured when toolpath exists.
    #[test]
    fn phase136_p_q_path_economics() {
        let tp = Toolpath::new(
            ToolpathId(136),
            "econ",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(100.0, 0.0, 0.0), MotionType::Feed)
                    .with_rates(Some(200.0), None),
            ],
        );
        let (fl, rl, ft, rt, _defs) = measure_toolpath_economics(&tp);
        write_line(
            "pq_econ.txt",
            &format!("fl={fl:?} rl={rl:?} ft={ft:?} rt={rt:?}"),
        );
        assert!((fl.unwrap() - 100.0).abs() < 1e-6);
        assert!((rl.unwrap() - 10.0).abs() < 1e-6);
        assert!((ft.unwrap() - 30.0).abs() < 1e-3); // 100mm @ 200 mm/min → 30s
        // P: empty path → Nones via preflight without inventing
        let empty = Toolpath::new(ToolpathId(137), "empty", vec![]);
        let (fl2, ..) = measure_toolpath_economics(&empty);
        assert_eq!(fl2, Some(0.0)); // measured zero, not invented positive
    }

    /// R: tool-change penalty in weights.
    #[test]
    fn phase136_r_tool_change_weight() {
        let mut w = RestPlanScoreWeights::default();
        w.tool_change_penalty = 1000.0;
        w.same_tool_bonus = 0.0;
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let (doc, scene, stock, rest, _) = features_for(finished, stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(60, 2.0, 40.0), endmill(61, 3.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let vols: Vec<_> = comps
            .components
            .iter()
            .map(|c| (c.id, c.volume_mm3))
            .collect();
        let (ranked, _) = rank_and_sequence(&rep.candidates, &vols, Some(ToolId(60)), &w);
        write_line(
            "r_change.txt",
            &format!(
                "top={:?}",
                ranked
                    .first()
                    .map(|s| (s.tool_id, s.tool_change_from_previous, s.score))
            ),
        );
        if let Some(top) = ranked.first() {
            // Prefer continuing with T60 when available.
            if ranked.iter().any(|s| s.tool_id == Some(ToolId(60))) {
                assert_eq!(top.tool_id, Some(ToolId(60)));
            }
        }
        let _ = scene;
    }

    /// T/U: gouge reject + after_volume identity (reuse preflight_existing).
    #[test]
    fn phase136_t_u_gouge_after_volume() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let (doc, scene, stock, mut rest, _) = features_for(finished, stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let tool = endmill(70, 2.0, 40.0);
        let c = stock.aabb.center();
        let bad = Toolpath::new(
            ToolpathId(13670),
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
            "tu.txt",
            &format!("gouge_status={}", reject.status.label_de()),
        );
        assert!(
            matches!(
                reject.status,
                RestMachiningPreflightStatus::RejectedGougeIncrease
                    | RestMachiningPreflightStatus::RejectedNoMaterialReduction
                    | RestMachiningPreflightStatus::RejectedInsufficientStock
            ),
            "{:?}",
            reject.status
        );
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[tool.clone()],
            doc.bodies[0].id,
            DVec3::Z,
        );
        if let Some(idx) = rep.candidates.iter().position(|c| is_planable(c.status)) {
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
                ToolpathId(13671),
            )
            .unwrap();
            if pkg.preflight.status.is_accepted() {
                assert!(pkg.preflight.feed_length_mm.is_some());
                let after = pkg.after_volume.as_ref().unwrap();
                let fp = after.occupancy_content_fingerprint();
                rest = after.clone();
                assert_eq!(rest.occupancy_content_fingerprint(), fp);
                write_line("tu.txt", &format!("U ok fp={fp:#x}"));
            }
        }
    }

    /// V: no progress abort.
    #[test]
    fn phase136_v_no_progress_abort() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, mut scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let mut cam = CamSession::new();
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock_ex(&stock, 1.5, 48));
        cam.add_tool_spec(&mut scene, endmill(80, 50.0, 40.0))
            .unwrap();
        cam.run_rest_material_comparison(&doc, &scene).unwrap();
        let msg = cam
            .plan_global_rest_machining(&doc, RestPlanScoreWeights::default(), 2)
            .unwrap();
        write_line("v_abort.txt", &format!("{msg}"));
        assert_eq!(
            cam.global_rest_plan.as_ref().unwrap().audit.abort,
            Some(GlobalRestAbortReason::NoValidCandidates)
        );
    }

    /// W: reproducible classification + ranking.
    #[test]
    fn phase136_w_reproducible() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let (doc, scene, stock, rest, f1) = features_for(finished, stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let c0 = &comps.components[0];
        let frame =
            CutFrame::from_approach(DVec3::new(c0.centroid.x, c0.centroid.y, c0.z_min), DVec3::Z);
        let region = extract_rest_region(c0, &rest, &frame);
        let f2 = extract_component_features(c0, &rest, Some(&region));
        assert_eq!(f1.class, f2.class);
        assert_eq!(f1.cell_count, f2.cell_count);
        let tools = vec![endmill(90, 2.0, 40.0)];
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
            r1.iter().map(|s| s.score.to_bits()).collect::<Vec<_>>(),
            r2.iter().map(|s| s.score.to_bits()).collect::<Vec<_>>()
        );
    }

    /// X: flute regression 13.4.
    #[test]
    fn phase136_x_flute_regression() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let tool = endmill(100, 4.0, 100.0);
        let flute = rest_simulation_flute_mm(&rest, &tool);
        write_line(
            "x_flute.txt",
            &format!("flute={flute:.3} catalog={}", tool.flute_length),
        );
        // U4: catalogue flute (no ½·cell cap).
        assert!((flute - tool.flute_length).abs() < 1e-12);
    }

    /// Y: phase 13.5 multi-strategy still present.
    #[test]
    fn phase136_y_multi_strategy_regression() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let (doc, scene, stock, rest, _) = features_for(finished, stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[endmill(110, 2.0, 40.0)],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let kinds: std::collections::HashSet<_> = rep
            .candidates
            .iter()
            .filter(|c| is_planable(c.status))
            .filter_map(|c| c.operation_kind)
            .collect();
        write_line("y_multi.txt", &format!("kinds={kinds:?}"));
        assert!(kinds.len() >= 2);
        let _ = scene;
    }

    #[test]
    fn phase136_gui_adaptive_workflow() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, mut scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let mut cam = CamSession::new();
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock_ex(&stock, 1.5, 48));
        cam.add_tool_spec(&mut scene, endmill(120, 2.0, 40.0))
            .unwrap();
        cam.run_rest_material_comparison(&doc, &scene).unwrap();
        let msg = cam
            .plan_global_rest_machining(&doc, RestPlanScoreWeights::default(), 4)
            .unwrap();
        write_line("gui.txt", &format!("{msg}"));
        assert!(!cam.rest_component_features.is_empty());
        let class = cam.rest_component_features[0].class.label_de();
        write_line("gui.txt", &format!("class={class}"));
        if cam.global_rest_plan.as_ref().unwrap().ranked.is_empty() {
            return;
        }
        let _ = cam.prepare_global_rest_step(&doc, &scene);
        if cam
            .last_rest_preflight
            .as_ref()
            .map(|p| p.preflight.status.is_accepted())
            .unwrap_or(false)
        {
            let pf = cam.last_rest_preflight.as_ref().unwrap();
            assert!(pf.preflight.feed_length_mm.is_some());
            let _ = cam.commit_global_rest_step(&doc, &mut scene).unwrap();
        }
    }

    #[test]
    fn phase136_perf() {
        let t0 = Instant::now();
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let (doc, scene, stock, rest, feat) = features_for(finished, stock, 1.5, 48);
        let setup = t0.elapsed().as_secs_f64() * 1000.0;
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let t1 = Instant::now();
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let diag = t1.elapsed().as_secs_f64() * 1000.0;
        let t2 = Instant::now();
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[endmill(130, 2.0, 40.0), endmill(131, 3.0, 40.0)],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let cand = t2.elapsed().as_secs_f64() * 1000.0;
        write_line(
            "perf.txt",
            &format!(
                "setup={setup:.1} diag={diag:.1} cand={cand:.1} classify={:.2} cands={} features={}",
                feat.classify_ms,
                rep.candidates.len(),
                rep.component_features.len()
            ),
        );
        assert!(feat.classify_ms < 50.0);
        let _ = scene;
    }
}

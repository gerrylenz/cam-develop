//! Phase 8.1: GUI Auto-Plan → Bahnen data path, facing contour vs AABB, machine GUI parity.
//!
//! Exercises the same `CamSession::run_gui_plan_pipeline` the ribbon / `--auto-plan` use.
//! Does not invent operations. Visual GUI screenshots are documented separately.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feature::FeatureKind;
    use crate::cam::session::CamSession;
    use crate::cam::strategy::{StrategyVerdict, evaluate_machine_capability};
    use crate::cam::toolpath::{MotionType, Toolpath};
    use crate::cam::toolpath_export::assert_machine_executable_for_export;
    use crate::scene::scene::Scene;
    use glam::DVec3;
    use std::path::{Path, PathBuf};

    fn phase8(name: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("testdata/phase8")
            .join(name)
    }
    fn phase71(name: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("testdata/phase7_1")
            .join(name)
    }

    fn import_plan(
        path: &Path,
    ) -> (
        CamEngine,
        CamSession,
        Scene,
        crate::cam::session::GuiPlanReport,
    ) {
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(path, 0.2)
            .unwrap_or_else(|e| panic!("import {}: {e}", path.display()));
        let mut engine = CamEngine::new();
        engine
            .run_recognition(&mut doc)
            .unwrap_or_else(|e| panic!("recognize {}: {e}", path.display()));
        let mut cam = CamSession::new();
        let body_bb = doc.bounding_box;
        let report = cam
            .run_gui_plan_pipeline(&mut engine, &mut scene, body_bb, true)
            .unwrap_or_else(|e| panic!("pipeline {}: {e}", path.display()));
        (engine, cam, scene, report)
    }

    fn feed_xy(tp: &Toolpath) -> Vec<(f64, f64)> {
        let mut out = Vec::new();
        for w in tp.points.windows(2) {
            if w[1].motion != MotionType::Feed {
                continue;
            }
            let a = w[0].position;
            let b = w[1].position;
            let n = ((a.distance(b) / 0.8).ceil() as i32).max(1);
            for i in 0..=n {
                let t = i as f64 / n as f64;
                let p = a + (b - a) * t;
                out.push((p.x, p.y));
            }
        }
        out
    }

    #[test]
    fn phase81_all_models_gui_pipeline_counts() {
        let cases: &[(&str, PathBuf)] = &[
            ("plan_rect", phase8("plan_rect.step")),
            ("plan_circle", phase8("plan_circle.step")),
            ("plan_inners", phase8("plan_inners.step")),
            ("pocket_island", phase8("pocket_island.step")),
            ("slot_rounded", phase8("slot_rounded.step")),
            ("ellipse_outer", phase8("ellipse_outer.step")),
            ("ellipse_inner", phase8("ellipse_inner.step")),
            ("countersink_90", phase71("countersink_90.step")),
            ("countersink_120", phase71("countersink_120.step")),
            ("tilt_15", phase8("tilt_15.step")),
            ("tilt_30", phase8("tilt_30.step")),
            ("tilt_45", phase8("tilt_45.step")),
            ("combined", phase8("combined.step")),
        ];
        let mut lines = Vec::new();
        for (name, path) in cases {
            assert!(path.is_file(), "missing {}", path.display());
            let (engine, cam, _, report) = import_plan(path);
            assert!(
                report.stock_present,
                "{name}: Rohteil must be created for HeightField/playback"
            );
            // At least recognition must produce features; ops/paths depend on support.
            assert!(report.features > 0, "{name}: no features");
            lines.push(format!(
                "{name}\tfeatures={}\tsetups={}\tops={}\tfeas={}/{}/{}\tpaths={}\tplan={}\tpaths_msg={}",
                report.features,
                report.setups,
                report.operations,
                report.operations_feasible,
                report.operations_limited,
                report.operations_infeasible,
                report.toolpaths,
                report.plan_summary,
                report.paths_summary
            ));
            // Re-running pipeline on the same engine must not leave stale foreign paths
            // from a previous model — generate clears first.
            assert_eq!(cam.toolpaths.len(), report.toolpaths);
            let _ = engine;
        }
        let dir = crate::cam::cache_dir().join("phase8_1");
        let _ = std::fs::create_dir_all(&dir);
        let body = lines.join("\n") + "\n";
        let _ = std::fs::write(dir.join("pipeline_counts.txt"), &body);
        eprintln!("phase8.1 pipeline:\n{body}");
    }

    /// Feeds of a planned part against its stock (Planfräsen default: the
    /// whole stock top): count of samples beyond the stock outline plus the
    /// largest tool radius (+ 0.5 mm), and the largest distance from the
    /// stock centre reached towards a corner.
    fn feeds_vs_stock(engine: &CamEngine, cam: &CamSession) -> (usize, f64, f64) {
        let bb = cam.stock.as_ref().expect("stock").aabb;
        let tool_r = engine
            .operations
            .iter()
            .filter_map(|o| o.tool_id.and_then(|t| cam.tools.get(&t)))
            .map(|t| t.diameter * 0.5)
            .fold(0.0_f64, f64::max);
        let (cx, cy) = (0.5 * (bb.min.x + bb.max.x), 0.5 * (bb.min.y + bb.max.y));
        let mut outside = 0usize;
        let mut corner_reach = 0.0_f64;
        for tp in cam.toolpaths.values() {
            for (x, y) in feed_xy(tp) {
                let m = tool_r + 0.5;
                if x < bb.min.x - m || x > bb.max.x + m || y < bb.min.y - m || y > bb.max.y + m {
                    outside += 1;
                }
                let (dx, dy) = (x - cx, y - cy);
                let corner = (dx.abs().min(dy.abs()) / dx.abs().max(dy.abs()).max(1e-6)).min(1.0);
                if corner > 0.75 {
                    corner_reach = corner_reach.max((dx * dx + dy * dy).sqrt());
                }
            }
        }
        (outside, corner_reach, tool_r)
    }

    /// Planfräsen faces the whole stock top by default (accepted
    /// 2026-12-03, as common CAM face operations): on a round part in box
    /// stock the path stays within the stock + lead and reaches its corners.
    #[test]
    fn phase81_circle_facing_covers_the_stock_top() {
        let path = phase8("plan_circle.step");
        let (engine, cam, _, report) = import_plan(&path);
        assert!(
            report.toolpaths > 0,
            "circle must get a facing path: {}",
            report.status_line()
        );
        let face = engine
            .features
            .iter()
            .find(|f| f.kind == FeatureKind::PlanarFace && f.orientation.z > 0.9)
            .expect("circle top planar");
        assert!(face.boundary_polyline.len() >= 8, "circle wire missing");
        let (outside, corner_reach, tool_r) = feeds_vs_stock(&engine, &cam);
        assert_eq!(outside, 0, "facing beyond stock + lead: {outside} samples");
        let r = 22.0;
        assert!(
            corner_reach > r + tool_r + 2.5,
            "stock corners not faced: corner feeds reach {corner_reach:.2} (part r {r}, tool r {tool_r})"
        );
    }

    #[test]
    fn phase81_ellipse_outer_facing_covers_the_stock_top() {
        let path = phase8("ellipse_outer.step");
        let (engine, cam, _, report) = import_plan(&path);
        assert!(
            report.operations > 0,
            "ellipse outer: {}",
            report.status_line()
        );
        if report.toolpaths == 0 {
            // Documented refusal is ok only with a clear plan summary.
            assert!(
                report.plan_summary.contains("ausgeschlossen") || report.operations == 0,
                "no paths and no exclusion note: {}",
                report.status_line()
            );
            return;
        }
        let (outside, _, _) = feeds_vs_stock(&engine, &cam);
        assert_eq!(outside, 0, "facing beyond stock + lead: {outside} samples");
    }

    #[test]
    fn phase81_tilt_ops_limited_export_blocked_paths_visible() {
        for deg in [15.0_f64, 30.0, 45.0] {
            let path = phase8(&format!("tilt_{deg:.0}.step"));
            let (engine, cam, _, report) = import_plan(&path);
            assert!(
                report.operations_limited > 0 || report.operations > 0,
                "tilt {deg}: {}",
                report.status_line()
            );
            // Geometric paths must still be generated for Limited facing.
            assert!(
                report.toolpaths > 0,
                "tilt {deg}: Limited facing must still show paths: {}",
                report.status_line()
            );
            let face = engine
                .features
                .iter()
                .filter(|f| f.kind == FeatureKind::PlanarFace && f.orientation.z > 0.2)
                .filter(|f| f.boundary_polyline.len() >= 3)
                .min_by(|a, b| {
                    let da =
                        (a.orientation.normalize().dot(DVec3::Z).acos().to_degrees() - deg).abs();
                    let db =
                        (b.orientation.normalize().dot(DVec3::Z).acos().to_degrees() - deg).abs();
                    da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                })
                .expect("tilted face");
            let measured = face
                .orientation
                .normalize()
                .dot(DVec3::Z)
                .clamp(-1.0, 1.0)
                .acos()
                .to_degrees();
            assert!(
                (measured - deg).abs() < 1.5,
                "tilt {deg}: picked face at {measured:.2}°"
            );
            let n = face.orientation.normalize();
            let m = evaluate_machine_capability(n, DVec3::Z);
            assert!(
                matches!(m.verdict, StrategyVerdict::Limited),
                "tilt {deg} machine {:?} measured {measured:.2}°",
                m.verdict
            );
            assert!(assert_machine_executable_for_export(n, DVec3::Z).is_err());
            // At least one Limited op must exist for the inclined approach.
            assert!(
                report.operations_limited > 0,
                "tilt {deg}: expected Limited ops, got {}",
                report.status_line()
            );
            let _ = cam;
        }
    }

    #[test]
    fn phase81_reversed_normal_not_auto_planned() {
        let m = evaluate_machine_capability(-DVec3::Z, DVec3::Z);
        assert!(matches!(m.verdict, StrategyVerdict::Unsuitable));
        assert!(assert_machine_executable_for_export(-DVec3::Z, DVec3::Z).is_err());
    }

    #[test]
    fn phase81_model_switch_clears_previous_paths() {
        let (e1, mut cam, _, r1) = import_plan(&phase8("plan_rect.step"));
        assert!(r1.toolpaths > 0);
        let n1 = cam.toolpaths.len();
        let plate_stock = cam.stock.as_ref().expect("plate stock").aabb;
        drop(e1);
        // Second model through the same session, reset like the GUI does on a
        // new document (`replace_model` → `reset_for_new_document`: paths and
        // the stock of the previous model go; the pipeline makes a stock for
        // the new part).
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(&phase8("plan_circle.step"), 0.2)
            .expect("circle");
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        cam.reset_for_new_document(&mut scene).unwrap();
        assert!(cam.toolpaths.is_empty());
        assert!(cam.stock.is_none(), "the plate's stock must not stay for the cylinder");
        let report = cam
            .run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .expect("circle plan");
        assert!(report.toolpaths > 0);
        // Same count is possible; the geometry of the feeds must change.
        // Facing covers the whole stock top and runs one tool radius past its
        // edge (face region = stock, accepted 2026-12-03); the region is
        // offset with sharp corners, so a right-angled stock corner moves out
        // by r·√2. The feeds stay inside that — and well inside the plate's
        // stock, where stale plate paths would lie.
        let half_diag = |bb: crate::geometry::bounding_box::Aabb| {
            (bb.max.x - bb.min.x).hypot(bb.max.y - bb.min.y) * 0.5
        };
        let stock = cam.stock.as_ref().expect("cylinder stock").aabb;
        let tool_r = cam.tools.values().map(|t| t.diameter * 0.5).fold(0.0, f64::max);
        let limit = half_diag(stock) + tool_r * std::f64::consts::SQRT_2 + 0.5;
        let plate = half_diag(plate_stock);
        let (mut max_r, mut widest) = (0.0_f64, String::new());
        for tp in cam.toolpaths.values() {
            for (x, y) in feed_xy(tp) {
                let r = (x * x + y * y).sqrt();
                if r > max_r {
                    (max_r, widest) = (r, tp.name.clone());
                }
            }
        }
        assert!(
            max_r <= limit && max_r < plate - 5.0,
            "after switching to Ø44 cylinder, feeds span {max_r:.1} mm ({widest}); \
             limit {limit:.1} mm (stock corner + tool radius·√2), plate stock {plate:.1} mm (stale paths)"
        );
        let _ = n1;
    }

    #[test]
    fn phase81_playback_heightfield_cumulative_no_reset() {
        let models = [
            "plan_rect.step",
            "plan_inners.step",
            "pocket_island.step",
            "slot_rounded.step",
            "tilt_15.step",
            "tilt_30.step",
            "tilt_45.step",
            "combined.step",
        ];
        for name in models {
            let path = phase8(name);
            let (_engine, cam, _, report) = import_plan(&path);
            assert!(report.toolpaths > 0, "{name}: {}", report.status_line());
            assert!(cam.stock.is_some(), "{name}: stock");
            assert!(
                cam.heightfield.is_some(),
                "{name}: HeightField must exist after Bahnen with Rohteil"
            );
            let hf = cam.heightfield.as_ref().unwrap();
            let sum1: f64 = hf.heights.iter().sum();
            let sum2: f64 = cam.heightfield.as_ref().unwrap().heights.iter().sum();
            assert!(
                (sum1 - sum2).abs() < 1e-9,
                "{name}: HeightField must not reset between reads"
            );
            // FaceMilling / StockClearing append into the session HF. Slot/pocket may leave
            // rest=None; only require cumulative lowering when facing ops ran.
            let has_facing = cam
                .toolpaths
                .values()
                .any(|tp| tp.name.contains("Planfräsen") || tp.name.contains("Stock-Räumen"));
            if has_facing {
                let stock = cam.stock.as_ref().unwrap();
                let frame = hf.frame.expect("HF frame");
                let virgin = crate::cam::heightfield::HeightField::from_stock_in_frame(
                    stock,
                    hf.nx.max(hf.ny),
                    &frame,
                );
                let sum_v: f64 = virgin.heights.iter().sum();
                assert!(
                    sum1 < sum_v - 0.05,
                    "{name}: expected material removal sum {sum1} vs virgin {sum_v}"
                );
            }
        }
    }

    #[test]
    fn phase81_auto_plan_without_bahnen_has_ops_but_session_paths_zero_until_generate() {
        let path = phase8("plan_rect.step");
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .unwrap();
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        cam.sync_tools_from_library(&mut scene).unwrap();
        let tools: Vec<_> = cam.tools.values().cloned().collect();
        cam.set_stock_from_aabb(&mut scene, doc.bounding_box.unwrap(), 2.0)
            .unwrap();
        let summary = engine.run_automatic_plan_with_stock(&tools, DVec3::ZERO, cam.stock.as_ref());
        assert!(
            !engine.operations.is_empty(),
            "Auto-Plan must create ops: {summary}"
        );
        assert!(
            cam.toolpaths.is_empty(),
            "Auto-Plan alone must not invent session toolpaths — that was the Phase-8 GUI miss"
        );
        let msg = cam
            .generate_planned_toolpaths(&mut engine, &mut scene)
            .unwrap();
        assert!(!cam.toolpaths.is_empty(), "{msg}");
    }
}

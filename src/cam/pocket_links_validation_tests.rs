//! Safe pocket link moves (Variant A) — regression + collision evidence.
//!
//! Every accepted pocket path is re-checked here with the **unchanged** Phase
//! 14.28 authority (`check_toolpath_3d`, raw stock AABB, full tool assembly
//! incl. holder). Rapids must stay outside the stock; links / retracts /
//! plunges are feeds with explicit [`MoveRole`]s.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::collision::{
        CollisionGeometry, CollisionTolerances, CollisionVerdict, ToolAssembly,
        ToolpathCollisionOptions, check_toolpath_3d,
    };
    use crate::cam::engine::CamEngine;
    use crate::cam::operations::OperationKind;
    use crate::cam::session::CamSession;
    use crate::cam::toolpath::{MotionType, MoveRole, Toolpath};
    use crate::scene::scene::Scene;
    use glam::DVec3;
    use std::collections::BTreeMap;
    use std::path::{Path, PathBuf};

    fn testdata(rel: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("testdata")
            .join(rel)
    }

    fn out_dir() -> PathBuf {
        let d = std::env::var_os("XDG_CACHE_HOME")
            .map(PathBuf::from)
            .unwrap_or_else(|| {
                PathBuf::from(std::env::var("HOME").unwrap_or_default()).join(".cache")
            })
            .join("cam-develop/pocket_links_A/evidence");
        let _ = std::fs::create_dir_all(&d);
        d
    }

    fn plan(path: &Path) -> (CamEngine, CamSession, Scene) {
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(path, 0.2)
            .unwrap_or_else(|e| panic!("import {}: {e}", path.display()));
        let mut engine = CamEngine::new();
        engine
            .run_recognition(&mut doc)
            .unwrap_or_else(|e| panic!("recognize {}: {e}", path.display()));
        let mut cam = CamSession::new();
        // The built-in table, not the user's library on disk.
        cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        let body_bb = doc.bounding_box;
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, body_bb, true)
            .unwrap_or_else(|e| panic!("pipeline {}: {e}", path.display()));
        (engine, cam, scene)
    }

    struct PocketEvidence {
        label: String,
        verdict: CollisionVerdict,
        roles: BTreeMap<String, (usize, f64)>,
        rapids_total: usize,
        sample: Vec<String>,
    }

    /// Re-check every pocket path of a planned fixture with 14.28 and collect roles.
    fn pocket_evidence(rel: &str) -> Vec<PocketEvidence> {
        let (engine, cam, _scene) = plan(&testdata(rel));
        let stock = cam.stock.clone().expect("stock");
        let geom = CollisionGeometry::new().with_stock(&stock);
        let mut out = Vec::new();
        for op in engine
            .operations
            .iter()
            .filter(|o| o.kind == OperationKind::PocketMilling)
        {
            let Some(tid) = op.toolpath_id else {
                let why = op
                    .strategy_notes
                    .iter()
                    .filter(|n| {
                        n.contains("Pocket")
                            || n.contains("14.36")
                            || n.contains("Bahn")
                            || n.contains("Uncertain")
                            || n.contains("Kollision")
                    })
                    .cloned()
                    .collect::<Vec<_>>()
                    .join(" | ");
                out.push(PocketEvidence {
                    label: format!("{rel} op={} NO PATH", op.id.0),
                    verdict: CollisionVerdict::Unsupported,
                    roles: BTreeMap::new(),
                    rapids_total: 0,
                    sample: vec![why],
                });
                continue;
            };
            let tp: &Toolpath = cam.toolpaths.get(&tid).expect("path");
            let tool = op
                .tool_id
                .and_then(|t| cam.tools.get(&t))
                .expect("pocket tool");
            let axis = cam.toolpath_cut_frame(tid).map(|f| f.z).unwrap_or(DVec3::Z);
            let opts = ToolpathCollisionOptions {
                tolerances: CollisionTolerances::default(),
                default_axis: axis,
                allow_cutting_engagement: true,
            };
            let col = check_toolpath_3d(tp, &ToolAssembly::from_tool(tool), &geom, &opts);
            let mut roles: BTreeMap<String, (usize, f64)> = BTreeMap::new();
            let mut rapids_total = 0usize;
            for w in tp.points.windows(2) {
                let e = roles
                    .entry(format!("{:?}/{:?}", w[1].motion, w[1].role))
                    .or_default();
                e.0 += 1;
                e.1 += (w[1].position - w[0].position).length();
                if w[1].motion == MotionType::Rapid {
                    rapids_total += 1;
                }
            }
            // Movement example: first link sequence (retract → link → plunge).
            let mut sample = Vec::new();
            if let Some(i) = tp.points.iter().position(|p| p.role == MoveRole::Link) {
                for p in &tp.points[i.saturating_sub(2)..(i + 3).min(tp.points.len())] {
                    sample.push(format!(
                        "{:?}/{:?} ({:.3}, {:.3}, {:.3})",
                        p.motion, p.role, p.position.x, p.position.y, p.position.z
                    ));
                }
            }
            if let Some(i) = tp.points.iter().position(|p| p.role == MoveRole::Approach) {
                for p in &tp.points[i.saturating_sub(2)..(i + 2).min(tp.points.len())] {
                    sample.push(format!(
                        "{:?}/{:?} ({:.3}, {:.3}, {:.3})",
                        p.motion, p.role, p.position.x, p.position.y, p.position.z
                    ));
                }
            }
            for n in op.strategy_notes.iter().filter(|n| n.contains("14.36")) {
                sample.insert(0, n.clone());
            }
            if let Some(d) = cam.pocket_diagnoses.get(&op.id) {
                sample.insert(
                    0,
                    format!(
                        "diagnosis: verdict={:?} exportable={} coverage={:?} regions planned/partial={}/{}",
                        d.verdict, d.exportable, d.coverage_ratio, d.regions_planned, d.regions_partial
                    ),
                );
            }
            out.push(PocketEvidence {
                label: format!("{rel} op={} tool=Ø{:.1}", op.id.0, tool.diameter),
                verdict: col.verdict,
                roles,
                rapids_total,
                sample,
            });
        }
        out
    }

    fn report(name: &str, ev: &[PocketEvidence]) {
        let mut s = String::new();
        for e in ev {
            s.push_str(&format!(
                "{} verdict={:?} rapids={}\n  roles={:?}\n",
                e.label, e.verdict, e.rapids_total, e.roles
            ));
            for l in &e.sample {
                s.push_str(&format!("    {l}\n"));
            }
        }
        let _ = std::fs::write(out_dir().join(format!("{name}.txt")), s);
    }

    fn with_path(ev: &[PocketEvidence]) -> Vec<&PocketEvidence> {
        ev.iter()
            .filter(|e| !e.label.ends_with("NO PATH"))
            .collect()
    }

    fn assert_clear(ev: &[PocketEvidence], want_paths: usize) {
        let ev = with_path(ev);
        assert!(
            ev.len() >= want_paths,
            "expected ≥{want_paths} pocket paths, got {}",
            ev.len()
        );
        for e in ev {
            assert!(
                matches!(
                    e.verdict,
                    CollisionVerdict::Clear | CollisionVerdict::AllowedCut
                ),
                "{}: 14.28 verdict {:?}",
                e.label,
                e.verdict
            );
            // Cut + plunge + controlled retract are present and typed.
            for role in ["Feed/Cut", "Feed/Plunge", "Feed/Retract"] {
                assert!(e.roles.contains_key(role), "{}: missing {role}", e.label);
            }
        }
    }

    #[test]
    fn pocket_links_horizontal_multi_orient_and_island_clear_14_28() {
        // multi_orient: horizontal pocket (and inclined one) on one part.
        let ev = pocket_evidence("phase9/multi_orient.step");
        report("multi_orient", &ev);
        assert_clear(&ev, 2);
    }

    #[test]
    fn pocket_links_inclined_pockets_clear_14_28() {
        for (rel, name) in [
            ("phase9/pocket_tilt_20.step", "pocket_tilt_20"),
            ("phase9/pocket_tilt_island_20.step", "pocket_tilt_island_20"),
        ] {
            let ev = pocket_evidence(rel);
            report(name, &ev);
            assert_clear(&ev, 1);
        }
    }

    #[test]
    fn pocket_links_feature_gallery_pockets_clear_14_28() {
        let path = testdata("feature_gallery.step");
        let bytes = std::fs::read(&path).expect("gallery");
        assert_eq!(bytes.len(), 142999, "primary fixture size");
        let ev = pocket_evidence("feature_gallery.step");
        report("feature_gallery", &ev);
        for e in with_path(&ev) {
            assert!(
                matches!(
                    e.verdict,
                    CollisionVerdict::Clear | CollisionVerdict::AllowedCut
                ),
                "{}: 14.28 verdict {:?}",
                e.label,
                e.verdict
            );
        }
    }

    #[test]
    fn pocket_links_pocket_island_regression_clear_14_28() {
        // phase8 pocket_island: island Ø16 leaves 12 mm gaps — tool must fit them.
        let ev = pocket_evidence("phase8/pocket_island.step");
        report("pocket_island", &ev);
        assert_clear(&ev, 1);
    }

    #[test]
    fn pocket_round_gallery_pocket_never_cuts_into_its_wall() {
        // Regression (14.36.1): the regional sub-job replaced the outline by a
        // rectangle; the Ø32 round pocket was cut 2.8 mm into its wall.
        let (engine, cam, _scene) = plan(&testdata("feature_gallery.step"));
        let mut checked = 0usize;
        for op in engine
            .operations
            .iter()
            .filter(|o| o.kind == OperationKind::PocketMilling)
        {
            let Some(f) = engine.features.iter().find(|f| f.id == op.feature_id) else {
                continue;
            };
            if !f.name.starts_with("Rundtasche") {
                continue;
            }
            let Some(tid) = op.toolpath_id else { continue };
            let tp = cam.toolpaths.get(&tid).expect("path");
            let tool = op.tool_id.and_then(|t| cam.tools.get(&t)).expect("tool");
            let c = f.bounds.expect("bounds").center();
            let rad = f.dimensions.primary * 0.5;
            for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
                let d = (p.position.x - c.x).hypot(p.position.y - c.y);
                assert!(
                    d + tool.diameter * 0.5 <= rad + 0.05,
                    "{}: feed at r={d:.2} + tool r {:.2} > pocket R {rad:.2}",
                    op.name,
                    tool.diameter * 0.5
                );
            }
            checked += 1;
        }
        assert!(checked >= 1, "round pocket path not found");
    }

    /// Pocket ops of a fixture: (op name, verdict, exportable, coverage, rapids, floor feed bbox, outline bbox, tool r).
    fn pocket_outcomes(
        rel: &str,
    ) -> Vec<(
        String,
        String,
        bool,
        Option<f64>,
        usize,
        (f64, f64, f64, f64),
        (f64, f64, f64, f64),
        f64,
    )> {
        let (engine, cam, _scene) = plan(&testdata(rel));
        let mut out = Vec::new();
        for op in engine
            .operations
            .iter()
            .filter(|o| o.kind == OperationKind::PocketMilling)
        {
            let (Some(tid), Some(d)) = (op.toolpath_id, cam.pocket_diagnoses.get(&op.id)) else {
                continue;
            };
            let tp = cam.toolpaths.get(&tid).expect("path");
            let f = engine
                .features
                .iter()
                .find(|f| f.id == op.feature_id)
                .expect("feature");
            let tool = op.tool_id.and_then(|t| cam.tools.get(&t)).expect("tool");
            let floor = f
                .boundary_polyline
                .iter()
                .map(|p| p.z)
                .fold(f64::NEG_INFINITY, f64::max);
            let bb = |pts: &mut dyn Iterator<Item = (f64, f64)>| {
                pts.fold(
                    (
                        f64::INFINITY,
                        f64::NEG_INFINITY,
                        f64::INFINITY,
                        f64::NEG_INFINITY,
                    ),
                    |a, p| (a.0.min(p.0), a.1.max(p.0), a.2.min(p.1), a.3.max(p.1)),
                )
            };
            let feed_bb = bb(&mut tp
                .points
                .iter()
                .filter(|p| p.motion == MotionType::Feed && (p.position.z - floor).abs() < 0.05)
                .map(|p| (p.position.x, p.position.y)));
            let outline_bb = bb(&mut f.boundary_polyline.iter().map(|p| (p.x, p.y)));
            let rapids = tp
                .points
                .iter()
                .filter(|p| p.motion == MotionType::Rapid)
                .count();
            out.push((
                op.name.clone(),
                format!("{:?}", d.verdict),
                d.exportable,
                d.coverage_ratio,
                rapids,
                feed_bb,
                outline_bb,
                tool.diameter * 0.5,
            ));
        }
        out
    }

    #[test]
    fn pocket_gallery_and_island_pockets_fully_machined_and_exportable() {
        // 14.36.1/14.36.2: every horizontal pocket op of the primary fixture and of
        // pocket_island is FullyMachined (reachable volume ≥ 85 %) and exportable.
        for rel in ["feature_gallery.step", "phase8/pocket_island.step"] {
            let res = pocket_outcomes(rel);
            assert!(!res.is_empty(), "{rel}: no pocket ops");
            for (name, verdict, exportable, cov, ..) in &res {
                assert_eq!(verdict, "FullyMachined", "{rel} {name}: cov={cov:?}");
                assert!(*exportable, "{rel} {name}");
            }
        }
    }

    #[test]
    fn pocket_island_links_follow_the_island_not_retracts() {
        // Rows split by the island are linked along the island arc: few retracts.
        for (name, _, _, _, rapids, ..) in pocket_outcomes("phase8/pocket_island.step") {
            assert!(
                rapids < 400,
                "{name}: {rapids} rapids (was > 1000 before 14.36.2)"
            );
        }
    }

    #[test]
    fn pocket_zigzag_reaches_all_four_walls() {
        // Outer rows used to be dropped (scan line on the region edge): the floor
        // feeds must reach every wall up to the tool radius (+ rough wall stock).
        let mut checked = 0usize;
        for rel in ["phase9/multi_orient.step", "phase8/pocket_island.step"] {
            let (engine, _, _) = plan(&testdata(rel));
            let inclined: Vec<String> = engine
                .operations
                .iter()
                .filter(|o| {
                    engine
                        .features
                        .iter()
                        .find(|f| f.id == o.feature_id)
                        .is_some_and(|f| f.orientation.normalize_or_zero().z < 0.999)
                })
                .map(|o| o.name.clone())
                .collect();
            for (name, _, _, _, _, fb, ob, r) in pocket_outcomes(rel) {
                // Horizontal pockets only: an inclined floor is not a constant-z plane.
                if !fb.0.is_finite() || inclined.contains(&name) {
                    continue;
                }
                checked += 1;
                let tol = r + 0.3 + 0.05;
                assert!(
                    fb.0 - ob.0 <= tol && ob.1 - fb.1 <= tol,
                    "{name}: x feeds {fb:?} outline {ob:?}"
                );
                assert!(
                    fb.2 - ob.2 <= tol && ob.3 - fb.3 <= tol,
                    "{name}: y feeds {fb:?} outline {ob:?}"
                );
            }
        }
        // One Taschenfräsen per pocket (was rough + finish each).
        assert!(
            checked >= 2,
            "too few horizontal pockets checked: {checked}"
        );
    }
}

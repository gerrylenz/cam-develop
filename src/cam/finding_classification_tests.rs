//! M32 — finding classification (face orientation, counterbore vs countersink).

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feature::{CamFeature, FeatureKind, HoleKind, HoleStep};
    use crate::cam::finding_classification::{Counterbore, FaceOrientationClass as C};
    use crate::cam::geometry_quality::evaluate_geometry_for_operation;
    use crate::cam::operations::OperationKind;
    use crate::cam::session::CamSession;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId};
    use glam::DVec3;
    use std::path::Path;

    fn dir(tilt_deg: f64) -> DVec3 {
        let t = tilt_deg.to_radians();
        DVec3::new(t.sin(), 0.0, t.cos())
    }

    #[test]
    fn m32_face_classes_are_distinct_at_boundaries() {
        let k = |t| C::classify(dir(t), DVec3::Z).unwrap();
        assert!(matches!(k(0.0), C::Top { .. }));
        assert!(matches!(k(5.0), C::Top { .. }));
        assert!(matches!(k(5.1), C::Inclined { .. }));
        assert!(matches!(k(28.0), C::Inclined { .. }));
        assert!(matches!(k(62.0), C::Inclined { .. }));
        assert!(matches!(k(84.9), C::Inclined { .. }));
        assert!(matches!(k(85.0), C::Side { .. }));
        assert!(matches!(k(90.0), C::Side { .. }));
        assert!(matches!(k(95.0), C::Side { .. }));
        assert!(matches!(k(95.1), C::Overhang { .. }));
        assert!(matches!(k(152.0), C::Overhang { .. }));
        assert!(matches!(k(175.0), C::Underside { .. }));
        assert!(matches!(k(180.0), C::Underside { .. }));
        assert!((k(62.0).tilt_deg() - 62.0).abs() < 1e-9);
        // Side faces are never worded as underside.
        assert!(!k(90.0).label_de().contains("Unterseite"));
        assert!(k(90.0).label_de().starts_with("Seitenfläche"));
        // Unknown direction is not classified.
        assert!(C::classify(DVec3::ZERO, DVec3::Z).is_none());
        assert!(C::classify(DVec3::Z, DVec3::ZERO).is_none());
    }

    #[test]
    fn m32_alternatives_stay_within_3plus1() {
        for t in [10.0, 62.0, 90.0, 152.0, 180.0] {
            let c = C::classify(dir(t), DVec3::Z).unwrap();
            let alts = c.alternatives_de();
            assert!(!alts.is_empty(), "{t}");
            assert!(
                alts.iter()
                    .all(|a| !a.contains("3+2") && !a.contains("5-Achs"))
            );
        }
    }

    fn stepped_hole(steps: &[(f64, f64)], taper: Option<f64>) -> CamFeature {
        let mut f = CamFeature::hole(
            FeatureId(1),
            "Flachsenkung",
            BodyId(1),
            FaceId(1),
            DVec3::ZERO,
            DVec3::Z,
            6.0,
            21.0,
            None,
            HoleKind::Through,
            0.9,
        );
        f.hole_steps = steps
            .iter()
            .map(|&(diameter, depth)| HoleStep { diameter, depth })
            .collect();
        f.taper_angle_deg = taper;
        f
    }

    #[test]
    fn m32_counterbore_only_from_measured_steps() {
        let cb = Counterbore::from_feature(&stepped_hole(&[(12.0, 4.0), (6.0, 21.0)], None))
            .expect("counterbore");
        assert_eq!(
            (cb.sink_diameter, cb.sink_depth, cb.bore_diameter),
            (12.0, 4.0, 6.0)
        );
        // Analytical cone → conical countersink, not a counterbore.
        assert!(
            Counterbore::from_feature(&stepped_hole(&[(12.0, 4.0), (6.0, 21.0)], Some(45.0)))
                .is_none()
        );
        // Single step, missing depth, equal Ø, deep step: not proven.
        assert!(Counterbore::from_feature(&stepped_hole(&[(6.0, 21.0)], None)).is_none());
        assert!(
            Counterbore::from_feature(&stepped_hole(&[(12.0, 0.0), (6.0, 21.0)], None)).is_none()
        );
        assert!(
            Counterbore::from_feature(&stepped_hole(&[(6.2, 4.0), (6.0, 21.0)], None)).is_none()
        );
        assert!(
            Counterbore::from_feature(&stepped_hole(&[(12.0, 21.0), (6.0, 4.0)], None)).is_none()
        );
    }

    #[test]
    fn m32_counterbore_blocked_with_correct_reason_not_cone_angle() {
        let mut f = stepped_hole(&[(12.0, 4.0), (6.0, 21.0)], None);
        f.name = "Flachsenkung Ø12.0×4.0 / Bohrung Ø6.0 Durchgang".into();
        let r = evaluate_geometry_for_operation(&f, OperationKind::Drilling);
        assert!(r.blocks_auto(), "{r:?}");
        let reasons = r.reasons();
        assert!(
            reasons.iter().any(|s| s.contains("Flachsenkung Ø12.0×4.0")),
            "{reasons:?}"
        );
        assert!(
            !reasons.iter().any(|s| s.contains("Kegelwinkel fehlt")),
            "{reasons:?}"
        );
        // A conical countersink without angle still reports the missing angle.
        let mut c = stepped_hole(&[], None);
        c.name = "Senkung Ø14".into();
        let r = evaluate_geometry_for_operation(&c, OperationKind::Drilling);
        assert!(r.blocks_auto());
        assert!(r.reasons().iter().any(|s| s.contains("Kegelwinkel fehlt")));
    }

    fn gallery() -> (CamEngine, CamSession) {
        let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        // The built-in table, not the user's library on disk.
        cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap();
        (engine, cam)
    }

    #[test]
    fn m32_gallery_findings_classified_and_complete() {
        let (engine, cam) = gallery();
        // M33: +2 bores, +2×2 Senkstufe pocket ops; the annular step floors are
        // no longer planned as planar faces (−2×2). Paths: Ø14 step rough/finish + its bore.
        // M38: duplicate "Innenkontur 26" (pocket F10 floor) is no feature any more.
        // Planfräsen roughs to size itself (no Stock-Räumen ahead of it) and
        // the gallery's corner is one inclined face F12 (no undercut): 24.
        // Taschenfräsen in one operation (no separate finishing): 17.
        // The Ø8 blind hole owns its floor (2026-12-05): no Planfräsen for it — 16.
        // Its flat floor is milled after the drilling (2026-12-08) — 17.
        // The stairs of the Stufenfräsen on F12 are finished (2026-12-23) — 18.
        // The corners of four pockets are reworked (2027-01-01) — 22.
        assert_eq!(engine.operations.len(), 22);
        // M36: Innenkontur 26 rejected by the engagement guard — 22 → 21 paths.
        // M57: the Ø6 bore under the Ø14 step no longer plunges an end mill
        // that is not marked centre cutting (closest drill Ø8 → Infeasible) — 20.
        // M70: +1 — the Ø10×25 bore is helix bored with an end mill — 21.
        // Without a holder a milling cutter has no length limit: the Ø6 bore
        // under the Ø14 step is helix bored (or drilled to size) — 22.
        // The Ø12×4 step (one occupancy column) is no "unsichere Geometrie"
        // any more: its rough + finish and the bore under it — 25.
        // No Stock-Räumen ahead of Planfräsen; the outer contour is cut to the
        // bottom (its path is no longer refused); Planfräsen F5, F12 — 23.
        // Taschenfräsen in one operation: 7 finishing paths fewer — 16.
        // Bohrungsgrund planen of the Ø8 blind hole (2026-12-08) — 17.
        // The slanted F12 is step milled (2026-12-18); that needs the B-Rep,
        // which this headless pipeline has not: no path for it — 16.
        // Ecken nacharbeiten of four pockets (2027-01-01) — 20.
        assert_eq!(cam.toolpaths.len(), 20);
        let fs = &engine.machine_findings;
        // M38: the duplicate Innenkontur and its guard finding are gone (M36: 12).
        // M57: 10 — the Ø12-step bore is Infeasible already (closest axially
        // cutting tool Drill 8 > Ø6), so the step gate is not reached any more.
        // Without a holder Drill 6 has no length limit, and the Ø12×4 step
        // has a released path: the bore under it is drilled — 10 again.
        // New gallery corner: F12 inclined, F13 its side wall (was F12
        // overhang, F20/F39 walls, F37/F38 inclined) — 7.
        // The outer contour's walls F3/F4/F6/F8 are cut by Konturfräsen: no
        // „Seitenfläche“ finding for them any more (accepted 2026-12-03) — 3.
        // The inclined F12 is step milled (2026-12-18): its finding goes — 2.
        assert_eq!(fs.len(), 2, "{fs:#?}");
        assert!(
            !fs.iter().any(|f| f.feature_name.starts_with("Innenkontur")),
            "{fs:#?}"
        );
        for f in fs {
            assert!(!f.feature_name.is_empty(), "{f:?}");
            assert!(!f.reason.is_empty(), "{f:?}");
            assert!(!f.alternatives.is_empty(), "no alternative: {f:?}");
            assert!(f.alternatives.iter().all(|a| !a.contains("3+2")), "{f:?}");
            assert!(!f.reason.contains("Kegelwinkel fehlt"), "{f:?}");
        }
        let by = |name: &str| {
            fs.iter()
                .find(|f| f.feature_name.ends_with(name))
                .unwrap_or_else(|| panic!("finding {name}"))
        };
        for n in ["F3", "F4", "F6", "F8"] {
            assert!(!fs.iter().any(|f| f.feature_name.ends_with(n)), "{n}: {fs:#?}");
        }
        // F13 lies on no outline: it stays a side-wall finding.
        assert!(by("F13").reason.starts_with("Seitenfläche"), "{}", by("F13").reason);
        assert!(
            by("F7").reason.starts_with("Unterseite"),
            "{}",
            by("F7").reason
        );
        assert!(!fs.iter().any(|f| f.feature_name.ends_with("F12")), "{fs:#?}");
        // Without a holder Drill 6 has no length limit. A bore is drilled only
        // after its Senkstufe has a released path — both steps have one, so
        // both bores get a path and neither is reported as blocked.
        for step in ["unter Senkstufe Ø12.0×4.0", "unter Senkstufe Ø14.0×3.0"] {
            let bore = engine
                .operations
                .iter()
                .find(|o| {
                    o.kind == OperationKind::Drilling
                        && engine.feature(o.feature_id).is_some_and(|f| f.name.contains(step))
                })
                .unwrap_or_else(|| panic!("bore {step}"));
            assert!(bore.toolpath_id.is_some(), "{step}: {:?}", bore.strategy_notes);
            assert!(!fs.iter().any(|f| f.feature_name.contains(step)), "{fs:#?}");
        }
    }

    #[test]
    fn m33_gallery_counterbores_split_from_exact_brep() {
        let (engine, _cam) = gallery();
        // The stock (2 mm allowance) is laid onto the table at Z 0: the part
        // stands that much higher than in the file (2026-12-12).
        let dz = engine.workpiece_z;
        assert!((dz - 2.0).abs() < 1e-6, "part moved by {dz}");
        for (x, sink_d, sink_t, bore_top) in [(80.0, 12.0, 4.0, 21.0), (105.0, 14.0, 3.0, 22.0)] {
            let hole = engine
                .features
                .iter()
                .find(|f| f.kind == FeatureKind::Hole && (f.position.x - x).abs() < 1e-6)
                .expect("bore");
            assert!((hole.dimensions.primary - 6.0).abs() < 1e-9);
            assert!(
                (hole.dimensions.depth - bore_top).abs() < 1e-6,
                "{}",
                hole.dimensions.depth
            );
            let bb = hole.bounds.unwrap();
            assert!(
                (bb.min.z - dz).abs() < 1e-6 && (bb.max.z - bore_top - dz).abs() < 1e-6,
                "{bb:?}"
            );
            assert_eq!(hole.hole_steps.len(), 1);
            assert!(hole.taper_angle_deg.is_none());
            assert!(!hole.name.contains("Senkung"), "{}", hole.name);
            let step = engine
                .features
                .iter()
                .find(|f| Some(f.id) == hole.counterbore_step)
                .expect("linked Senkstufe");
            assert_eq!(step.kind, FeatureKind::Pocket);
            assert!((step.dimensions.primary - sink_d).abs() < 1e-9);
            assert!((step.dimensions.depth - sink_t).abs() < 1e-6);
            assert!((step.position.z - bore_top - dz).abs() < 1e-6);
            assert!(step.inner_boundary_polylines.is_empty());
            assert!(step.boundary_polyline.len() >= 3);
            for p in &step.boundary_polyline {
                let r = ((p.x - x).powi(2) + (p.y - 50.0).powi(2)).sqrt();
                assert!((r - sink_d * 0.5).abs() < 0.05, "r={r}");
                assert!((p.z - bore_top - dz).abs() < 1e-6);
            }
            // The annular floor is no planar-face facing target any more.
            assert!(
                !engine
                    .features
                    .iter()
                    .any(|f| f.kind == FeatureKind::PlanarFace
                        && f.face_ids.iter().any(|id| step.face_ids.contains(id)))
            );
        }
    }

    /// M57: gallery plus a Ø6×30 drill on both counterbore bores (the library
    /// Drill 6 reaches 18 mm only), paths regenerated — keeps the M33 order check.
    fn gallery_with_long_drill6() -> (CamEngine, CamSession) {
        let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        // The built-in table, not the user's library on disk.
        cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap();
        let mut drill = crate::cam::tool::CuttingToolSpec::end_mill(
            crate::scene::object_id::ToolId(9_006),
            "Drill 6×30 (Test)",
            6.0,
        );
        drill.kind = crate::cam::tool::ToolKind::Drill;
        drill.flute_length = 30.0;
        drill.overall_length = 70.0;
        drill.tip_angle_deg = Some(118.0);
        cam.tools.insert(drill.id, drill.clone());
        let bores: Vec<_> = engine
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::Hole && f.counterbore_step.is_some())
            .map(|f| f.id)
            .collect();
        for op in engine.operations.iter_mut().filter(|o| bores.contains(&o.feature_id)) {
            op.tool_id = Some(drill.id);
        }
        let tools: Vec<_> = cam.tools.values().cloned().collect();
        engine.validate_all(&tools, cam.stock.as_ref(), doc.bounding_box.as_ref());
        cam.generate_planned_toolpaths(&mut engine, &mut scene).unwrap();
        (engine, cam)
    }

    #[test]
    fn m33_bore_drilled_only_after_its_released_senkstufe() {
        let (engine, cam) = gallery_with_long_drill6();
        let order = &engine.operation_order;
        // The Ø12×4 step (X 80) has a path too since a pocket on a single
        // occupancy column is no longer "unsichere Geometrie".
        for (x, expect_path) in [(80.0, true), (105.0, true)] {
            let hole = engine
                .features
                .iter()
                .find(|f| f.kind == FeatureKind::Hole && (f.position.x - x).abs() < 1e-6)
                .unwrap();
            let drill = engine
                .operations
                .iter()
                .find(|o| o.feature_id == hole.id)
                .unwrap();
            let step_ops: Vec<_> = engine
                .operations
                .iter()
                .filter(|o| Some(o.feature_id) == hole.counterbore_step)
                .collect();
            // Taschenfräsen: one operation per Senkstufe.
            assert_eq!(step_ops.len(), 1);
            assert_eq!(
                drill.toolpath_id.is_some(),
                expect_path,
                "{:?}",
                drill.strategy_notes
            );
            if expect_path {
                assert!(step_ops.iter().all(|o| o.toolpath_id.is_some()));
                let pos = |id| order.iter().position(|o| *o == id).unwrap();
                assert!(step_ops.iter().all(|o| pos(o.id) < pos(drill.id)));
                // Drill starts at the milled step floor and goes through z=0
                // (the part's underside) by its point and break-through, at
                // most down to the stock's underside.
                let tp = cam.toolpaths.get(&drill.toolpath_id.unwrap()).unwrap();
                let zmin = tp
                    .points
                    .iter()
                    .map(|p| p.position.z)
                    .fold(f64::INFINITY, f64::min);
                let stock_min = cam.stock.as_ref().unwrap().aabb.min.z;
                let tool = &cam.tools[&drill.tool_id.unwrap()];
                let want = (-crate::cam::sacrificial_plate::allowed_depth(tool)).max(stock_min);
                assert!((zmin - want).abs() < 1e-6, "zmin={zmin}, want {want}");
            } else {
                assert!(step_ops.iter().all(|o| o.toolpath_id.is_none()));
                assert!(
                    drill
                        .strategy_notes
                        .iter()
                        .any(|n| n.contains("Bohren gesperrt")),
                    "{:?}",
                    drill.strategy_notes
                );
            }
        }
    }

    /// Refused path → cause removed → regenerated: the path finding and the
    /// downgrade are gone, planner findings stay.
    #[test]
    fn path_findings_disappear_when_the_cause_is_fixed() {
        use crate::cam::feasibility::FeasibilityStatus as F;
        use crate::cam::machine_kinematics::MachineFinding;
        let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        // The built-in table, not the user's library on disk.
        cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap();
        // An operation that has an accepted, unrestricted axial drill path.
        let (id, fid, tool) = engine
            .operations
            .iter()
            .find(|o| {
                o.kind == OperationKind::Drilling
                    && !o.helix_bore
                    && o.toolpath_id.is_some()
                    && o.feasibility != F::Limited
            })
            .map(|o| (o.id, o.feature_id, o.tool_id.unwrap()))
            .expect("drill with path");
        let before = engine.operation(id).unwrap().feasibility;
        let planner = MachineFinding {
            feature_id: fid,
            feature_name: "Planung".into(),
            operation: None,
            reason: "Planungsbefund (Test)".into(),
            alternatives: vec!["-".into()],
            blocked: true,
            from_path: false,
        };
        engine.machine_findings.push(planner.clone());
        let path_finding = |e: &CamEngine| {
            e.machine_findings
                .iter()
                .any(|f| f.feature_id == fid && f.is_from_path())
        };
        assert!(!path_finding(&engine));

        // Cause: a cutter that does not cut over centre may not drill.
        let good = cam.tools[&tool].clone();
        let mut bad = good.clone();
        bad.kind = crate::cam::tool::ToolKind::EndMill;
        bad.center_cutting = false;
        cam.tools.insert(tool, bad);
        for _ in 0..2 {
            cam.generate_planned_toolpaths(&mut engine, &mut scene).unwrap();
            let op = engine.operation(id).unwrap();
            assert!(op.toolpath_id.is_none());
            assert_eq!(op.feasibility, F::Limited);
            assert!(path_finding(&engine));
        }

        // Fixed.
        cam.tools.insert(tool, good);
        cam.generate_planned_toolpaths(&mut engine, &mut scene).unwrap();
        let op = engine.operation(id).unwrap();
        assert!(op.toolpath_id.is_some(), "{:?}", op.strategy_notes);
        assert_eq!(op.feasibility, before);
        assert!(!path_finding(&engine), "{:?}", engine.machine_findings);
        assert!(engine.machine_findings.contains(&planner));
    }

    /// Projects saved before `from_path`: old path findings are recognised.
    #[test]
    fn legacy_path_findings_are_recognised() {
        use crate::cam::machine_kinematics::MachineFinding;
        let f: MachineFinding = serde_json::from_value(serde_json::json!({
            "feature_id": FeatureId(1), "feature_name": "x", "operation": null,
            "reason": "y", "alternatives": [crate::i18n::tr(MachineFinding::ALT_ENTRY_KEY)], "blocked": true
        }))
        .unwrap();
        assert!(!f.from_path && f.is_from_path());
    }
}

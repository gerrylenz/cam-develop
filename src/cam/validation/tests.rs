#[cfg(test)]
mod tests {
    use crate::cam::feasibility::FeasibilityStatus;
    use crate::cam::feature::{CamFeature, FeatureKind, HoleKind};
    use crate::cam::operations::{CamOperation, OperationKind};
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::validation::{check_geometry, check_tool};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId, OperationId, ToolId};
    use glam::dvec3;

    fn pocket_feat(width: f64, depth: f64) -> CamFeature {
        CamFeature::pocket(
            FeatureId(1),
            "T",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, 0.0),
            dvec3(0.0, 0.0, 1.0),
            40.0,
            width,
            depth,
            Some(Aabb {
                min: dvec3(-20.0, -width * 0.5, -depth),
                max: dvec3(20.0, width * 0.5, 0.0),
            }),
            0.9,
        )
    }

    #[test]
    fn tilted_planar_facing_is_infeasible() {
        let n = dvec3(0.0, 0.5, 0.866); // ~30°
        let feat = CamFeature::planar_face(
            FeatureId(9),
            "Schräg",
            BodyId(1),
            FaceId(9),
            dvec3(0.0, 0.0, 10.0),
            n,
            500.0,
            None,
            0.9,
        );
        let mut op = CamOperation::base(
            OperationId(9),
            OperationKind::FaceMilling,
            "Plan",
            FeatureId(9),
        );
        op.approach = dvec3(0.0, 0.0, 1.0);
        let r = check_geometry(&feat, &op);
        assert_eq!(r.status, FeasibilityStatus::Infeasible, "{:?}", r.messages);
    }

    #[test]
    fn tool_too_wide_is_infeasible() {
        let feat = pocket_feat(6.0, 10.0);
        let op = CamOperation::base(
            OperationId(1),
            OperationKind::PocketMilling,
            "P",
            FeatureId(1),
        );
        let tool = CuttingToolSpec::end_mill(ToolId(1), "Ø10", 10.0);
        let r = check_tool(&feat, &op, Some(&tool));
        assert_eq!(r.status, FeasibilityStatus::Infeasible);
    }

    #[test]
    fn tool_fits_pocket() {
        let feat = pocket_feat(20.0, 5.0);
        let mut op = CamOperation::base(
            OperationId(1),
            OperationKind::PocketMilling,
            "P",
            FeatureId(1),
        );
        op.depth = 5.0;
        let tool = CuttingToolSpec::end_mill(ToolId(1), "Ø6", 6.0);
        let r = check_tool(&feat, &op, Some(&tool));
        assert!(
            matches!(
                r.status,
                FeasibilityStatus::Feasible | FeasibilityStatus::Limited
            ),
            "{:?}",
            r
        );
    }

    #[test]
    fn missing_tool_is_unknown() {
        let feat = CamFeature::hole(
            FeatureId(1),
            "H",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, 0.0),
            dvec3(0.0, 0.0, 1.0),
            8.0,
            20.0,
            None,
            HoleKind::Blind,
            0.9,
        );
        let op = CamOperation::base(OperationId(1), OperationKind::Drilling, "D", FeatureId(1));
        let r = check_tool(&feat, &op, None);
        assert_eq!(r.status, FeasibilityStatus::Unknown);
        let _ = FeatureKind::Hole;
    }

    #[test]
    fn bolted_flange_feasibility_with_matching_tools() {
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        use crate::cam::engine::CamEngine;
        use crate::cam::operations::OperationKind;
        use crate::cam::tool::CuttingToolSpec;
        use crate::scene::object_id::ToolId;
        use glam::DVec3;

        let path =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        if !path.exists() {
            return;
        }
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut engine = CamEngine::new();
        let _ = engine.run_recognition(&mut doc).unwrap();
        let tools = vec![
            CuttingToolSpec::end_mill(ToolId(1), "EM10", 10.0),
            CuttingToolSpec::drill(ToolId(2), "D9", 9.0),
            CuttingToolSpec::drill(ToolId(3), "D24", 24.0),
            CuttingToolSpec::face_mill(ToolId(4), "FM50", 50.0),
        ];
        let _ = engine.run_automatic_plan(&tools, DVec3::ZERO);
        engine.validate_all(&tools, None, doc.bounding_box.as_ref());

        // Auto-Plan: primary +Z only — underside facing is opt-in (Umspannen).
        assert!(
            engine.setups.iter().any(|s| s.tool_axis().z > 0.5),
            "expected +Z setup, got {:?}",
            engine
                .setups
                .iter()
                .map(|s| s.tool_axis())
                .collect::<Vec<_>>()
        );
        assert!(
            engine
                .operations
                .iter()
                .filter(|o| o.kind == OperationKind::FaceMilling)
                .all(|o| o.approach.z > -0.5),
            "auto-plan must not face the underside from above"
        );
        // Multi-Setup §16: indexed −Z setup can still be added manually.
        let z_down = crate::cam::WcsFrame::from_origin_z(DVec3::ZERO, -DVec3::Z);
        let _ = engine.add_setup("Umspannen −Z", z_down);
        assert!(
            engine.setups.len() >= 2,
            "manual −Z setup should yield multi-setup"
        );

        for op in &engine.operations {
            if op.kind != OperationKind::Drilling {
                continue;
            }
            assert!(op.tool_id.is_some(), "drill op {} needs a tool", op.name);
            assert_eq!(
                op.feasibility,
                FeasibilityStatus::Feasible,
                "drill {} should be feasible with matching tools: {:?}",
                op.name,
                op.feasibility
            );
        }
        // Flange top facing must not be plain Feasible — hub boss is in the way.
        let facing: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| o.kind == OperationKind::FaceMilling)
            .collect();
        assert!(!facing.is_empty());
        assert!(
            facing
                .iter()
                .any(|o| o.feasibility == FeasibilityStatus::Limited),
            "plan face around hub must be Limited, got {:?}",
            facing
                .iter()
                .map(|o| (o.name.as_str(), o.feasibility))
                .collect::<Vec<_>>()
        );
    }

    #[test]
    fn facing_marks_material_above_plane() {
        use crate::cam::feature::CamFeature;
        use crate::cam::operations::{CamOperation, OperationKind};
        use crate::cam::stock::StockBox;
        use crate::cam::validation::check_material_above_face;
        use crate::geometry::bounding_box::Aabb;
        use crate::scene::object_id::{BodyId, FaceId, FeatureId, OperationId};
        use glam::dvec3;

        let face = CamFeature::planar_face(
            FeatureId(1),
            "Plan",
            BodyId(1),
            FaceId(1),
            dvec3(50.0, 50.0, 10.0),
            dvec3(0.0, 0.0, 1.0),
            5_000.0,
            Some(Aabb {
                min: dvec3(0.0, 0.0, 9.9),
                max: dvec3(100.0, 100.0, 10.1),
            }),
            0.95,
        );
        let mut op = CamOperation::base(
            OperationId(1),
            OperationKind::FaceMilling,
            "Plan",
            FeatureId(1),
        );
        op.approach = dvec3(0.0, 0.0, 1.0);
        op.depth = 0.5;
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(100.0, 100.0, 26.0),
            },
            0.0,
        );
        // Short flute cannot clear ~16 mm overhang → Limited.
        let short = {
            let mut t = crate::cam::tool::CuttingToolSpec::face_mill(
                crate::scene::object_id::ToolId(1),
                "FM",
                50.0,
            );
            t.flute_length = 5.0;
            t
        };
        let r = check_material_above_face(&face, &op, Some(&stock), None, Some(&short));
        assert_eq!(r.status, FeasibilityStatus::Limited, "{:?}", r.messages);
        assert!(
            r.messages
                .iter()
                .any(|m| m.contains("ragt") && m.contains("Planfläche")),
            "{:?}",
            r.messages
        );
        // Long flute: stock-aware facing clears → OK.
        let long = {
            let mut t = crate::cam::tool::CuttingToolSpec::face_mill(
                crate::scene::object_id::ToolId(2),
                "FM-L",
                50.0,
            );
            t.flute_length = 40.0;
            t
        };
        let ok = check_material_above_face(&face, &op, Some(&stock), None, Some(&long));
        assert_eq!(ok.status, FeasibilityStatus::Feasible, "{:?}", ok.messages);
    }

    #[test]
    fn bolted_flange_em10_only_marks_wrong_drills() {
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        use crate::cam::engine::CamEngine;
        use crate::cam::operations::OperationKind;
        use crate::cam::tool::CuttingToolSpec;
        use crate::scene::object_id::ToolId;
        use glam::DVec3;

        let path =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        if !path.exists() {
            return;
        }
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut engine = CamEngine::new();
        let _ = engine.run_recognition(&mut doc).unwrap();
        // M57: an end mill may only drill when marked as cutting over centre.
        let mut em10 = CuttingToolSpec::end_mill(ToolId(1), "EM10", 10.0);
        em10.center_cutting = true;
        let tools = vec![em10];
        let _ = engine.run_automatic_plan(&tools, DVec3::ZERO);
        engine.validate_all(&tools, None, doc.bounding_box.as_ref());

        let drills: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| o.kind == OperationKind::Drilling)
            .collect();
        assert!(!drills.is_empty());
        // Every hole gets a tool assignment (closest Ø), not a blank Unknown.
        assert!(drills.iter().all(|o| o.tool_id.is_some()));
        // Ø9 holes: EM10 oversized → Infeasible (no helix either: tool > hole).
        // M70: Ø24 — EM10 is no fitting drill, so the hole is helix bored with
        // it (helix ring 7 mm) → a proper milling operation, Feasible.
        let mut saw_infeasible = false;
        let mut saw_helix = false;
        for op in drills {
            if op.helix_bore {
                assert!(op.name.starts_with("Helixbohren"), "{}", op.name);
                assert_eq!(op.feasibility, FeasibilityStatus::Feasible, "{}", op.name);
                saw_helix = true;
                continue;
            }
            match op.feasibility {
                FeasibilityStatus::Infeasible => saw_infeasible = true,
                other => panic!("unexpected {:?} for {}", other, op.name),
            }
        }
        assert!(saw_infeasible, "Ø9 vs EM10 must be Infeasible");
        assert!(saw_helix, "Ø24 must be helix bored with EM10");
    }
}

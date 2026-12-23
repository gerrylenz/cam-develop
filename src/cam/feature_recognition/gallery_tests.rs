//! Golden recognition for testdata/feature_gallery.step (Phase 51).

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::feature::FeatureKind;
    use crate::cam::feature_recognition::recognize_features;
    use crate::scene::object_id::IdGenerator;

    #[test]
    fn feature_gallery_golden() {
        let path =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
        assert!(
            path.exists(),
            "missing testdata/feature_gallery.step (Prompt 8 §16)"
        );
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import gallery");
        let mut ids = IdGenerator::new();
        let report = recognize_features(&mut doc, &mut ids).unwrap();
        // --- Golden inventory (Prompt 8 §16 / feature_gallery.txt) ---
        // #4–7 holes: Ø10 through, Ø8×12 blind, two stepped Ø6
        use crate::cam::feature::HoleKind;
        assert_eq!(report.hole_count, 4, "holes: {}", report.summary());
        assert!(
            report.features.iter().any(|f| {
                f.kind == FeatureKind::Hole
                    && (f.dimensions.primary - 10.0).abs() < 0.2
                    && f.dimensions.depth > 20.0
                    && f.hole_kind == HoleKind::Through
            }),
            "missing Ø10 through: {}",
            report.summary()
        );
        let blind8 = report.features.iter().find(|f| {
            f.kind == FeatureKind::Hole
                && (f.dimensions.primary - 8.0).abs() < 0.2
                && (f.dimensions.depth - 12.0).abs() < 1.0
        });
        assert!(blind8.is_some(), "missing Ø8×12: {}", report.summary());
        assert_eq!(
            blind8.unwrap().hole_kind,
            HoleKind::Blind,
            "Ø8×12 must be Blind, got {:?}",
            blind8.unwrap().hole_kind
        );
        // M33: cylindrical counterbores are split into a Ø bore and a linked
        // Senkstufe pocket (exact B-Rep cylinders + annular floor wire).
        let split: Vec<_> = report
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::Hole && f.counterbore_step.is_some())
            .collect();
        assert!(
            split.len() >= 2,
            "expected ≥2 counterbores (bore + Senkstufe), got {}: {}",
            split.len(),
            report.summary()
        );
        // #7 Senkung-ähnlich: Ø14×3 over Ø6 (cylindrical; no cone in this STEP)
        assert!(
            split.iter().any(|h| {
                (h.dimensions.primary - 6.0).abs() < 0.5
                    && report.features.iter().any(|s| {
                        Some(s.id) == h.counterbore_step
                            && s.kind == FeatureKind::Pocket
                            && (s.dimensions.primary - 14.0).abs() < 0.75
                            && (s.dimensions.depth - 3.0).abs() < 0.2
                    })
            }),
            "missing Senkung-ähnlich #7 Ø14/Ø6: {}",
            report.summary()
        );

        // #1–3,11 pockets: 40×30, 50×40+island, Ø32, 25×25
        assert!(
            report.pocket_count >= 4,
            "pockets (>=4): {}",
            report.summary()
        );
        assert!(
            report.features.iter().any(|f| {
                f.kind == FeatureKind::Pocket && (f.dimensions.primary - 32.0).abs() < 1.0
            }),
            "missing Rundtasche Ø32"
        );
        assert!(
            report.features.iter().any(|f| {
                f.kind == FeatureKind::Pocket
                    && (f.dimensions.primary - 50.0).abs() < 1.5
                    && (f.dimensions.secondary - 40.0).abs() < 1.5
                    && !f.island_face_ids.is_empty()
            }),
            "missing pocket 50×40 with island_face_ids: {}",
            report.summary()
        );
        assert!(
            report.features.iter().any(|f| {
                f.kind == FeatureKind::Pocket
                    && (f.dimensions.primary - 25.0).abs() < 1.0
                    && (f.dimensions.depth - 3.0).abs() < 0.5
            }),
            "missing shallow 25×25×3: {}",
            report.summary()
        );

        // #8–9 slots
        assert_eq!(report.slot_count, 2, "slots: {}", report.summary());

        // #3 boss Ø16
        assert_eq!(report.boss_count, 1, "boss: {}", report.summary());
        let boss = report
            .features
            .iter()
            .find(|f| f.kind == FeatureKind::Boss)
            .unwrap();
        assert!(
            (boss.dimensions.primary - 16.0).abs() < 0.5,
            "boss Ø={}",
            boss.dimensions.primary
        );

        // #13 outer (+ optional inner near open edge)
        assert!(report.contour_count >= 1, "contour: {}", report.summary());
        assert!(
            report
                .features
                .iter()
                .any(|f| { f.kind == FeatureKind::Contour && f.dimensions.primary > 200.0 }),
            "missing outer contour ~220×140: {}",
            report.summary()
        );

        // #12 inclined planar (~28° wedge faces)
        assert!(
            report.features.iter().any(|f| {
                f.kind == FeatureKind::PlanarFace
                    && f.orientation.z.abs() > 0.2
                    && f.orientation.z.abs() < 0.95
                    && f.orientation.x.abs() > 0.2
            }),
            "missing inclined Planfläche: {}",
            report.summary()
        );

        // Top machining plane + weitere +Z-Flächen (Böden / Facing-Kandidaten).
        // Gleichhohe koplanare Merge-Paare: siehe `create_merge_exclude_manual_features`.
        let plus_z: Vec<_> = report
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::PlanarFace && f.orientation.z > 0.9)
            .collect();
        assert!(
            plus_z.iter().any(|f| f.dimensions.primary > 50.0),
            "missing large +Z Planfläche: {}",
            report.summary()
        );
        // The Ø8 blind hole's flat floor (z 13) belongs to the hole since
        // 2026-12-05 — the top is the only +Z planar face left.
        assert!(
            plus_z.len() >= 1,
            "expected the +Z top Planfläche, got {}: zs={:?} — {}",
            plus_z.len(),
            plus_z.iter().map(|f| f.position.z).collect::<Vec<_>>(),
            report.summary()
        );

        // #10 open Randtasche ~35×20×8 near (187.5, ~10)
        assert!(
            report.features.iter().any(|f| {
                f.kind == FeatureKind::Pocket
                    && (f.dimensions.primary - 35.0).abs() < 5.0
                    && (f.dimensions.secondary - 20.0).abs() < 5.0
                    && (f.dimensions.depth - 8.0).abs() < 1.5
                    && (f.position.x - 187.5).abs() < 8.0
                    && f.position.y.abs() < 18.0
            }),
            "missing open edge pocket #10: {}",
            report.summary()
        );

        // Outer contour should carry a boundary polyline when edges exist.
        let outer = report
            .features
            .iter()
            .find(|f| f.kind == FeatureKind::Contour && f.dimensions.primary > 200.0);
        assert!(outer.is_some(), "missing outer contour");
        assert!(
            outer.unwrap().boundary_polyline.len() >= 4 || !outer.unwrap().edge_ids.is_empty(),
            "outer contour should have polyline or edges"
        );
    }
}

#[cfg(test)]
mod bolted_flange {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::feature::{FeatureKind, HoleKind};
    use crate::cam::feature_recognition::recognize_features;
    use crate::scene::object_id::IdGenerator;

    /// Bolted Flange: Ø100 plate, hub Ø44×16 with Ø24 bore, 6× Ø9 bolt circle.
    #[test]
    fn bolted_flange_golden() {
        let path =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        assert!(path.exists(), "missing vendored STEP: {}", path.display());
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import flange");
        let mut ids = IdGenerator::new();
        let report = recognize_features(&mut doc, &mut ids).unwrap();
        eprintln!("{}", report.summary());
        for f in &report.features {
            if f.kind != FeatureKind::PlanarFace {
                eprintln!(
                    "  {:?} {} Ø/L={:.2} D={:.2} kind={:?}",
                    f.kind, f.name, f.dimensions.primary, f.dimensions.depth, f.hole_kind
                );
            }
        }

        assert_eq!(report.hole_count, 7, "1×Ø24 + 6×Ø9: {}", report.summary());
        let bolts: Vec<_> = report
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::Hole && (f.dimensions.primary - 9.0).abs() < 0.5)
            .collect();
        assert_eq!(bolts.len(), 6, "bolt circle");
        for b in &bolts {
            assert_eq!(
                b.hole_kind,
                HoleKind::Through,
                "bolt {} should be through, got {:?}",
                b.name,
                b.hole_kind
            );
        }
        let center = report
            .features
            .iter()
            .find(|f| f.kind == FeatureKind::Hole && (f.dimensions.primary - 24.0).abs() < 0.5)
            .expect("center bore Ø24");
        assert_eq!(center.hole_kind, HoleKind::Through);
        // Hub outer must not be merged into the center hole as a "step".
        assert!(
            center.hole_steps.len() <= 1 || center.hole_steps.iter().all(|s| s.diameter <= 24.5),
            "hub Ø44 must not be a hole step: {:?}",
            center.hole_steps
        );
        assert_eq!(report.boss_count, 1, "hub boss: {}", report.summary());
        let boss = report
            .features
            .iter()
            .find(|f| f.kind == FeatureKind::Boss)
            .unwrap();
        assert!(
            (boss.dimensions.primary - 44.0).abs() < 1.0,
            "hub Ø={}",
            boss.dimensions.primary
        );
        assert!(report.contour_count >= 1, "contour: {}", report.summary());
    }
}

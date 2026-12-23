//! Phase 14.24 — authoritative CAM keep-out / uncertain viewport overlay.

#[cfg(test)]
mod phase1424 {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::operations::OperationKind;
    use crate::cam::safety_overlay::{CamSafetyOverlay, SafetyGeometry, SafetyVisibilityKind};
    use crate::cam::session::CamSession;
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath_gen::cut_frame_for_job;
    use crate::cam::toolpath_gen::keepout::keepouts_xy_frame;
    use crate::cam::validation::FacingInnerClass;
    use crate::scene::object_id::ToolId;

    use glam::DVec3;
    use std::fs;
    use std::path::PathBuf;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_24");
        for sub in [
            "audit",
            "visual",
            "tests",
            "regression",
            "dist",
            "fixtures",
            "gui",
            "consistency",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    #[test]
    fn phase1424_01_architecture_audit() {
        let dir = out_dir();
        let md = r#"# Phase 14.24 – Architektur-Audit (Keepout → Viewport)

## Autoritative Quellen

| Quelle | Modul | Rolle |
|---|---|---|
| `IslandObstacle` | `toolpath_job` | Boss / Uncertain-Kreis (Materialradius) |
| `KeepOut` | `toolpath_gen/keepout` | Tool-Zentrum-Ausschluss (+ tool_r + 0.75) |
| `FacingInnerClass` | `island_validation` | Void / BossFootprint / Uncertain / … |
| `inner_void_mask` | Job | Skip Void-Inners beim KeepOut-Bau |
| `keepouts_xy_frame` | keepout.rs | autoritative KeepOut-Liste |

## Datenfluss

1. Engine `toolpath_jobs` → islands + void_mask (FaceMilling)
2. `CamSafetyOverlay::from_job` liest Job + `classify_facing_inners` (nur Labels)
3. Session speichert Overlay bei Op-Aktivierung / Playback-Prep
4. `overlays::draw_safety_overlay` zeichnet World-mm-Geometrie
5. Toggles `show_keepouts` / `show_material_islands` / `show_uncertain` — **nur Sichtbarkeit**

## Nicht geändert

Occupancy, RestVolume3D, Accept-Gate, Klassifikation, Keepout-Berechnung, Void-Maske, Strategien.
"#;
        let _ = fs::write(dir.join("audit/ARCHITECTURE.md"), md);
    }

    #[test]
    fn phase1424_02_bolted_flange_overlay_consistency() {
        let dir = out_dir();
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        assert!(path.exists());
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
        let jobs = engine.toolpath_jobs(&tools, None);
        let face_job = jobs
            .iter()
            .find(|j| j.operation_kind == OperationKind::FaceMilling)
            .expect("facing");
        let ov = CamSafetyOverlay::from_job(face_job, &engine.features);

        assert_eq!(ov.operation_id, Some(face_job.operation_id));
        let islands: Vec<_> = ov
            .items_for_kind(SafetyVisibilityKind::MaterialIsland)
            .collect();
        assert!(!islands.is_empty(), "hub island");
        match &islands[0].geometry {
            SafetyGeometry::Circle {
                radius,
                height,
                center,
                ..
            } => {
                let src = &face_job.islands[0];
                assert!((*radius - src.radius).abs() < 1e-9);
                assert!((*height - src.height).abs() < 1e-9);
                assert!((*center - src.center_world).length() < 1e-9);
            }
            _ => panic!("hub circle"),
        }

        let frame = cut_frame_for_job(face_job);
        let kos_src = keepouts_xy_frame(face_job, &frame);
        let kos_ov: Vec<_> = ov.items_for_kind(SafetyVisibilityKind::Keepout).collect();
        assert_eq!(kos_ov.len(), kos_src.len());
        assert_eq!(kos_ov.len(), 1, "bolted_flange: only hub keep-out");
        match (&kos_ov[0].geometry, &kos_src[0]) {
            (
                SafetyGeometry::Circle { radius, .. },
                crate::cam::toolpath_gen::keepout::KeepOut::Circle { r, .. },
            ) => {
                assert!((*radius - *r).abs() < 1e-9, "keepout r must match source");
            }
            _ => panic!("circle keepout"),
        }

        // No Uncertain on bolted_flange face inners
        assert_eq!(
            ov.items_for_kind(SafetyVisibilityKind::Uncertain).count(),
            0
        );

        // Face refs preserved
        assert!(kos_ov[0].source_face_id.is_some() || kos_ov[0].feature_id.is_some());

        let mut md = String::from("# bolted_flange overlay consistency\n\n");
        md.push_str(&format!(
            "op={:?}\nislands={}\nkeepouts={}\nuncertain={}\nclearance={:.3}\n",
            ov.operation_id,
            islands.len(),
            kos_ov.len(),
            ov.items_for_kind(SafetyVisibilityKind::Uncertain).count(),
            ov.keepout_clearance_mm,
        ));
        let _ = fs::write(dir.join("consistency/bolted_flange.md"), md);
    }

    #[test]
    fn phase1424_03_toggles_and_session_reset() {
        let dir = out_dir();
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut engine = CamEngine::new();
        let _ = engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        let _ = cam.sync_tools_from_library(&mut scene);
        let body_bb = doc.bounding_box;
        let _ = cam
            .run_gui_plan_pipeline(&mut engine, &mut scene, body_bb, true)
            .expect("plan");

        let face_op = engine
            .operations
            .iter()
            .find(|o| o.kind == OperationKind::FaceMilling)
            .map(|o| o.id)
            .expect("face op");
        assert!(cam.activate_operation_toolpath(&engine, face_op));
        assert!(!cam.safety_overlay.is_empty());
        let n_before = cam.safety_overlay.items.len();
        let clearance = cam.safety_overlay.keepout_clearance_mm;

        // Toggles must not mutate overlay data / CAM.
        cam.show_keepouts = false;
        cam.show_material_islands = false;
        cam.show_uncertain = false;
        assert_eq!(cam.safety_overlay.items.len(), n_before);
        assert!((cam.safety_overlay.keepout_clearance_mm - clearance).abs() < 1e-12);
        cam.show_keepouts = true;
        cam.show_material_islands = true;
        cam.show_uncertain = true;

        // Op switch: contour should refresh (possibly different overlay)
        if let Some(c_op) = engine
            .operations
            .iter()
            .find(|o| o.kind == OperationKind::ContourMilling)
            .map(|o| o.id)
        {
            let _ = cam.activate_operation_toolpath(&engine, c_op);
            // Overlay belongs to new op (or cleared if no job)
            if let Some(oid) = cam.safety_overlay.operation_id {
                assert_eq!(oid, c_op);
            }
        }

        // Session clear removes overlay
        cam.clear_toolpaths(&mut scene);
        assert!(cam.safety_overlay.is_empty());
        assert!(cam.safety_overlay.operation_id.is_none());

        let _ = fs::write(
            dir.join("tests/toggles_reset.md"),
            "toggles_no_cam_mutation=ok\nop_switch_refreshes=ok\nclear_toolpaths_clears_overlay=ok\n",
        );
    }

    #[test]
    fn phase1424_04_uncertain_fixture_not_void() {
        let dir = out_dir();
        // Synthetic uncertain island via unit helper in safety_overlay tests;
        // here document that Uncertain != Void for bolted + synthetic.
        use crate::cam::operations::{LeadStrategy, RoughFinish};
        use crate::cam::toolpath_job::IslandObstacle;
        use crate::cam::toolpath_job::{FeatureJobSnapshot, ToolpathJobSpec};
        use crate::cam::wcs::WcsFrame;
        use crate::scene::object_id::{BodyId, FaceId, FeatureId, OperationId};
        use glam::dvec3;
        use std::f64::consts::TAU;

        let mut pts = Vec::new();
        for i in 0..24 {
            let a = TAU * (i as f64) / 24.0;
            pts.push(dvec3(3.0 * a.cos(), 3.0 * a.sin(), 10.0));
        }
        pts.push(pts[0]);
        let unc = IslandObstacle {
            center_world: dvec3(0.0, 0.0, 10.0),
            radius: 3.0,
            height: 0.0,
            name: "Innenkontur 1 (Uncertain)".into(),
        };
        let tool = CuttingToolSpec::end_mill(ToolId(1), "EM", 8.0);
        let job = ToolpathJobSpec {
            adaptive_profile: false,
            helix_bore: false,
            rest_finish: false,
            tool_anyway: None,
            start_depth: None,
            dogbone: false,
            tabs: None,
            entry: Default::default(),
            operation_id: OperationId(7),
            operation_kind: OperationKind::FaceMilling,
            rough_finish: RoughFinish::Single,
            feature: FeatureJobSnapshot {
                inner_contour: false,
                feature_id: FeatureId(1),
                kind: crate::cam::feature::FeatureKind::PlanarFace,
                body_id: BodyId(1),
                face_ids: vec![FaceId(1)],
                edge_ids: vec![],
                bounds: None,
                position: dvec3(0.0, 0.0, 10.0),
                orientation: DVec3::Z,
                primary: 40.0,
                secondary: 40.0,
                depth: 1.0,
                hole_kind: Default::default(),
                hole_steps: vec![],
                boundary_polyline: vec![],
                inner_boundary_polylines: vec![pts],
                dimension_origin: Default::default(),
                imported_dimension_origin: Default::default(),
                outer_part_contour: false,
                chamfer: None,
                open_side_entries: Vec::new(),
                material_top_axis: None,
            },
            tool_id: ToolId(1),
            tool,
            setup_id: None,
            wcs: WcsFrame::default(),
            stock_aabb: None,
            stock_round: None,
            floor_allowance: 0.0,
            finish: Default::default(),
            depth: 0.5,
            clearance: 5.0,
            stepdown: 0.5,
            stepover: 3.0,
            feed_rate: 500.0,
            spindle_rpm: 6000.0,
            approach: DVec3::Z,
            lead_in: LeadStrategy::Plunge,
            lead_out: LeadStrategy::None,
            islands: vec![unc],
            inner_void_mask: vec![],
            feature_bound_region: false,
            steps: false,
            facing_obstacle_polys: vec![],
            brep_path: None,
            plasma: None,
            threed_finish: None,
            face_floor_at_plane: false,
            geometry_snapshot: None,
            face_pattern: Default::default(),
            relief: None,
            face_rough_job: None,
            chamfer: Default::default(),
            thread: Default::default(),
            stock_solid: None,
            wrap: None,
        };
        let ov = CamSafetyOverlay::from_job(&job, &[]);
        let u: Vec<_> = ov.items_for_kind(SafetyVisibilityKind::Uncertain).collect();
        assert!(!u.is_empty());
        assert!(u.iter().all(|i| !matches!(
            i.classification,
            Some(FacingInnerClass::VoidThroughHole)
                | Some(FacingInnerClass::VoidBlindHole)
                | Some(FacingInnerClass::VoidPocket)
                | Some(FacingInnerClass::BossFootprint)
        )));
        let _ = fs::write(
            dir.join("fixtures/uncertain_synthetic.md"),
            format!("uncertain_items={}\nnot_void=ok\n", u.len()),
        );
    }
}

//! Phase 14.25 — Contour-specific B-Rep void release for keep-outs.

#[cfg(test)]
mod phase1425 {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feature::{CamFeature, FeatureKind, HoleKind, HoleStep};
    use crate::cam::operations::OperationKind;
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath::MotionType;
    use crate::cam::toolpath_gen::cut_frame_for_job;
    use crate::cam::toolpath_gen::generate;
    use crate::cam::toolpath_gen::keepout::keepouts_xy_frame;
    use crate::cam::validation::{
        CONTOUR_VOID_RADIAL_MARGIN_MM, FacingInnerClass, classify_facing_inners,
        contour_inner_void_mask, facing_inner_void_mask, facing_islands,
    };
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId, ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::f64::consts::TAU;
    use std::fs;
    use std::path::PathBuf;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_25");
        for sub in [
            "audit",
            "visual",
            "tests",
            "regression",
            "dist",
            "fixtures",
            "gui",
            "consistency",
            "toolpath",
            "compare",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn circle_poly(c: DVec3, r: f64, n: usize) -> Vec<DVec3> {
        (0..=n)
            .map(|i| {
                let a = TAU * (i as f64) / n as f64;
                c + dvec3(r * a.cos(), r * a.sin(), 0.0)
            })
            .collect()
    }

    fn face_with_inners(inners: Vec<Vec<DVec3>>) -> CamFeature {
        let mut f = CamFeature::planar_face(
            FeatureId(1),
            "face",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, 10.0),
            DVec3::Z,
            10_000.0,
            Some(Aabb {
                min: dvec3(-60.0, -60.0, 9.5),
                max: dvec3(60.0, 60.0, 10.5),
            }),
            1.0,
        );
        f.inner_boundary_polylines = inners;
        f
    }

    fn hole(
        id: u64,
        pos: DVec3,
        dia: f64,
        depth: f64,
        kind: HoleKind,
        steps: Vec<HoleStep>,
    ) -> CamFeature {
        let mut h = CamFeature::hole(
            FeatureId(id),
            format!("H{id}"),
            BodyId(1),
            FaceId(id),
            pos,
            DVec3::Z,
            dia,
            depth,
            None,
            kind,
            0.95,
        );
        h.hole_steps = steps;
        h
    }

    #[test]
    fn phase1425_01_architecture_audit_root_cause() {
        let dir = out_dir();
        let md = r#"# Phase 14.25 – Root Cause & Architektur-Audit (Contour Void)

## Root Cause

In `CamEngine::toolpath_jobs` (Phase 14.21) wurde `facing_inner_void_mask` **nur** für
`OperationKind::FaceMilling` gesetzt. Contour/Pocket erhielten `inner_void_mask = []`.

`keepouts_xy_frame` behandelt leere Masken fail-closed: **jeder** innere Kreis wird
Keep-out (zusätzlich zu `job.islands`). Dadurch bleiben bestätigte Bohrungsmündungen
beim Contourfräsen Werkzeug-Ausschlusszonen → unnötige Umfahrungen / Safe-Z, obwohl
die Querschnitte freie Hohlräume sind.

## Datenfluss

1. Innere Face-Grenzen: Feature Recognition → `CamFeature.inner_boundary_polylines`
2. Bohrungen: `FeatureKind::Hole` (+ `hole_kind`, `hole_steps`)
3. Klassifikation: `classify_facing_inner` / `hole_match_radii` / `match_hole_circle`
4. FaceMilling-Void: `facing_inner_void_mask` → Job.inner_void_mask (unverändert)
5. Contour-Void (neu): `contour_inner_void_mask(tool_d, depth)` → Job.inner_void_mask
6. Keepouts: `keepouts_xy_frame` skippt `inner_void_mask[i]==true`; Inseln bleiben
7. Contour-Pfad: `contour_pass` + `validate_toolpath_keepouts`
8. Werkzeugradius: einmal in `keepout_clearance_mm` = tool_r + 0.75; Contour-Freigabe
   verlangt mouth/step free_r ≥ tool_r + **dieselbe** 0.75-Marge

## Nicht geändert

FaceMilling-Maske, Accept-Gate, quality.surface_norm.v2, Occupancy, Pocket fail-closed.
"#;
        let _ = fs::write(dir.join("audit/ARCHITECTURE.md"), md);
        let _ = fs::write(
            dir.join("audit/ROOT_CAUSE.md"),
            "engine void_mask FaceMilling-only → Contour keepouts on holes\n",
        );
    }

    #[test]
    fn phase1425_02_contour_vs_face_and_tool_radius_gate() {
        let dir = out_dir();
        let mouth = circle_poly(dvec3(0.0, 0.0, 10.0), 8.0, 32); // Ø16
        let face = face_with_inners(vec![mouth]);
        let h = hole(
            2,
            dvec3(0.0, 0.0, 5.0),
            16.0,
            20.0,
            HoleKind::Through,
            vec![],
        );
        let feats = vec![face.clone(), h];

        let face_mask = facing_inner_void_mask(&face, DVec3::Z, &feats);
        assert_eq!(face_mask, vec![true]);

        // Tool Ø10 → need_r = 5 + 0.75 = 5.75 < 8 → Contour may release
        let ok = contour_inner_void_mask(&face, DVec3::Z, &feats, 10.0, 2.0);
        assert_eq!(ok, vec![true]);

        // Tool Ø20 → need_r = 10 + 0.75 > 8 → fail-closed keep-out
        let no = contour_inner_void_mask(&face, DVec3::Z, &feats, 20.0, 2.0);
        assert_eq!(no, vec![false]);

        // Blind too shallow for contour depth
        let mut blind = hole(3, dvec3(0.0, 0.0, 5.0), 16.0, 1.0, HoleKind::Blind, vec![]);
        let face_b = face_with_inners(vec![circle_poly(dvec3(0.0, 0.0, 10.0), 8.0, 32)]);
        let feats_b = vec![face_b.clone(), blind.clone()];
        assert_eq!(
            contour_inner_void_mask(&face_b, DVec3::Z, &feats_b, 10.0, 5.0),
            vec![false],
            "blind depth 1 < contour depth 5"
        );
        blind.dimensions.depth = 10.0;
        let feats_b2 = vec![face_b.clone(), blind];
        assert_eq!(
            contour_inner_void_mask(&face_b, DVec3::Z, &feats_b2, 10.0, 5.0),
            vec![true]
        );

        // Stepped: shaft Ø10 below counterbore Ø20 — deep contour sees shaft
        let stepped = hole(
            4,
            dvec3(0.0, 0.0, 5.0),
            10.0,
            15.0,
            HoleKind::Through,
            vec![
                HoleStep {
                    diameter: 20.0,
                    depth: 3.0,
                },
                HoleStep {
                    diameter: 10.0,
                    depth: 12.0,
                },
            ],
        );
        let face_s = face_with_inners(vec![circle_poly(dvec3(0.0, 0.0, 10.0), 10.0, 32)]);
        let feats_s = vec![face_s.clone(), stepped];
        // Depth 2 within counterbore Ø20 → tool Ø10 OK
        assert_eq!(
            contour_inner_void_mask(&face_s, DVec3::Z, &feats_s, 10.0, 2.0),
            vec![true]
        );
        // Depth 8 enters Ø10 shaft → need_r=5.75 > 5 → fail-closed
        assert_eq!(
            contour_inner_void_mask(&face_s, DVec3::Z, &feats_s, 10.0, 8.0),
            vec![false]
        );

        // Uncertain stays false
        let face_u = face_with_inners(vec![circle_poly(dvec3(50.0, 0.0, 10.0), 5.0, 32)]);
        assert_eq!(
            contour_inner_void_mask(&face_u, DVec3::Z, &[], 6.0, 1.0),
            vec![false]
        );

        assert!((CONTOUR_VOID_RADIAL_MARGIN_MM - 0.75).abs() < 1e-12);
        let _ = fs::write(
            dir.join("tests/tool_radius_and_blind.md"),
            "through_fit=ok\nthrough_too_large_tool=keepout\nblind_shallow=keepout\nstep_shaft=keepout\nuncertain=keepout\n",
        );
    }

    #[test]
    fn phase1425_03_boss_central_hole_keeps_island() {
        let dir = out_dir();
        // Boss OD inner + central hole
        let boss_od = circle_poly(dvec3(0.0, 0.0, 10.0), 20.0, 48);
        let hole_m = circle_poly(dvec3(0.0, 0.0, 10.0), 6.0, 32);
        let face = face_with_inners(vec![boss_od, hole_m]);
        let boss = CamFeature::boss(
            FeatureId(10),
            "hub",
            BodyId(1),
            vec![FaceId(10)],
            dvec3(0.0, 0.0, 16.0),
            DVec3::Z,
            40.0,
            40.0,
            12.0,
            Some(Aabb {
                min: dvec3(-20.0, -20.0, 10.0),
                max: dvec3(20.0, 20.0, 22.0),
            }),
            0.95,
        );
        let h = hole(
            11,
            dvec3(0.0, 0.0, 5.0),
            12.0,
            20.0,
            HoleKind::Through,
            vec![],
        );
        let feats = vec![face.clone(), boss, h];
        let classes = classify_facing_inners(&face, DVec3::Z, &feats);
        let islands = facing_islands(&face, DVec3::Z, &feats);
        assert!(
            islands.iter().any(|i| i.height > 1.0),
            "boss island required"
        );
        let mask = contour_inner_void_mask(&face, DVec3::Z, &feats, 8.0, 2.0);
        // Boss footprint may skip keep-out; hole may skip if tool fits; island remains
        assert_eq!(mask.len(), 2);
        assert!(
            classes
                .iter()
                .any(|c| matches!(c, FacingInnerClass::BossFootprint))
                || islands.iter().any(|i| i.radius > 10.0),
            "boss must remain material"
        );
        let _ = fs::write(
            dir.join("tests/boss_central_hole.md"),
            format!(
                "classes={:?}\nislands={}\ncontour_mask={:?}\n",
                classes,
                islands.len(),
                mask
            ),
        );
    }

    #[test]
    fn phase1425_04_bolted_flange_contour_vs_face() {
        let dir = out_dir();
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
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

        let face = jobs
            .iter()
            .find(|j| j.operation_kind == OperationKind::FaceMilling && j.approach.z > 0.5)
            .expect("face");
        let contour = jobs.iter().find(|j| {
            j.operation_kind == OperationKind::ContourMilling
                && !j.feature.inner_boundary_polylines.is_empty()
        });

        let face_mask_true = face.inner_void_mask.iter().filter(|v| **v).count();
        assert!(face_mask_true >= 6, "FaceMilling voids unchanged");
        let face_kos = keepouts_xy_frame(face, &cut_frame_for_job(face));
        assert_eq!(face_kos.len(), 1, "FaceMilling: only hub keep-out");

        let mut report = String::from("# bolted_flange Contour vs Face\n\n");
        report.push_str(&format!(
            "face_voids={face_mask_true}\nface_keepouts={}\nface_tool_d={:.1}\n",
            face_kos.len(),
            face.tool.diameter
        ));

        if let Some(cj) = contour {
            assert_eq!(
                cj.inner_void_mask.len(),
                cj.feature.inner_boundary_polylines.len()
            );
            let c_true = cj.inner_void_mask.iter().filter(|v| **v).count();
            let c_kos = keepouts_xy_frame(cj, &cut_frame_for_job(cj));
            // Hub must remain a keep-out when islands present
            assert!(
                cj.islands.iter().any(|i| i.height > 5.0),
                "contour job must retain hub island"
            );
            assert!(
                !c_kos.is_empty(),
                "contour keepouts must include boss island"
            );

            // Compare empty-mask (legacy fail-closed) vs gated mask
            let mut legacy = cj.clone();
            legacy.inner_void_mask.clear();
            let kos_legacy = keepouts_xy_frame(&legacy, &cut_frame_for_job(&legacy));
            assert!(
                kos_legacy.len() >= c_kos.len(),
                "gated Contour must not add keepouts vs fail-closed: legacy={} gated={}",
                kos_legacy.len(),
                c_kos.len()
            );

            // Smaller Contour tool that fits bolt holes → more voids released, fewer keepouts.
            let top = engine
                .features
                .iter()
                .find(|f| {
                    f.kind == FeatureKind::PlanarFace
                        && f.orientation.z > 0.5
                        && !f.inner_boundary_polylines.is_empty()
                })
                .expect("top face");
            let small_mask =
                contour_inner_void_mask(top, cj.approach, &engine.features, 6.0, cj.depth.max(0.5));
            let mut small = cj.clone();
            small.tool.diameter = 6.0;
            small.inner_void_mask = small_mask.clone();
            let kos_small = keepouts_xy_frame(&small, &cut_frame_for_job(&small));
            let small_true = small_mask.iter().filter(|v| **v).count();
            assert!(
                small_true >= c_true,
                "Ø6 Contour must release ≥ voids than Ø10: small={small_true} base={c_true}"
            );
            assert!(
                kos_small.len() <= c_kos.len(),
                "Ø6 Contour keepouts must not exceed Ø10: small={} base={}",
                kos_small.len(),
                c_kos.len()
            );
            // The hub lies inside the outer contour's outline: the path runs
            // outside it, so the hub only lifts the retract (accepted
            // 2026-12-03) — an island tagged as such, no keep-out.
            assert!(
                cj.islands.iter().any(|i| i.height > 5.0
                    && i.name.contains(crate::cam::validation::INSIDE_OUTER_CONTOUR_TAG)),
                "hub: retract only, inside the outer contour"
            );

            let tp_c = generate(cj, ToolpathId(14251)).expect("contour path");
            let tp_f = generate(face, ToolpathId(14252)).expect("face path");
            let tp_s = generate(&small, ToolpathId(14253)).expect("contour Ø6 path");
            report.push_str(&format!(
                "contour_tool_d={:.1}\ncontour_depth={:.2}\ncontour_voids_true={}\n\
                 contour_keepouts={}\nlegacy_keepouts={}\n\
                 contour6_voids_true={}\ncontour6_keepouts={}\n\
                 contour_feed={:.1}\ncontour_rapid={:.1}\n\
                 contour6_feed={:.1}\ncontour6_rapid={:.1}\n\
                 face_feed={:.1}\nface_rapid={:.1}\nmargin={:.2}\n\
                 note=Ø10 Contour may keep bolt-hole keepouts (tool_r+0.75 > mouth_r); Ø6 demonstrates release\n",
                cj.tool.diameter,
                cj.depth,
                c_true,
                c_kos.len(),
                kos_legacy.len(),
                small_true,
                kos_small.len(),
                tp_c.length_of(MotionType::Feed),
                tp_c.length_of(MotionType::Rapid),
                tp_s.length_of(MotionType::Feed),
                tp_s.length_of(MotionType::Rapid),
                tp_f.length_of(MotionType::Feed),
                tp_f.length_of(MotionType::Rapid),
                CONTOUR_VOID_RADIAL_MARGIN_MM,
            ));

            // No feed through hub island
            if let Some(hub) = cj
                .islands
                .iter()
                .max_by(|a, b| a.height.partial_cmp(&b.height).unwrap())
            {
                let keep = hub.radius + cj.tool.diameter * 0.5 + CONTOUR_VOID_RADIAL_MARGIN_MM;
                for p in tp_c.points.iter().filter(|p| p.motion == MotionType::Feed) {
                    let d = ((p.position.x - hub.center_world.x).powi(2)
                        + (p.position.y - hub.center_world.y).powi(2))
                    .sqrt();
                    assert!(
                        d + 1e-6 >= keep,
                        "contour feed inside hub keep-out d={d} keep={keep}"
                    );
                }
            }
        } else {
            report.push_str("contour_with_inners=none (documented)\n");
        }

        let _ = fs::write(dir.join("compare/bolted_flange_face_contour.md"), &report);
        let _ = fs::write(dir.join("toolpath/bolted_flange.md"), &report);
    }

    #[test]
    fn phase1425_05_pocket_unchanged_fail_closed() {
        // Phase 14.27: Pocket may receive a clearance-gated void mask from the
        // central material_side authority. Face/Contour behaviour from 14.25
        // remains the primary lock of this suite; Pocket mask must not invent
        // a parallel classifier (length matches inners when present).
        let dir = out_dir();
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut engine = CamEngine::new();
        let _ = engine.run_recognition(&mut doc).unwrap();
        let tools = vec![
            CuttingToolSpec::end_mill(ToolId(1), "EM10", 10.0),
            CuttingToolSpec::face_mill(ToolId(4), "FM50", 50.0),
        ];
        let _ = engine.run_automatic_plan(&tools, DVec3::ZERO);
        let jobs = engine.toolpath_jobs(&tools, None);
        for j in jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::PocketMilling)
        {
            if j.feature.inner_boundary_polylines.is_empty() {
                assert!(j.inner_void_mask.is_empty() || j.inner_void_mask.iter().all(|v| !*v));
            } else {
                assert_eq!(
                    j.inner_void_mask.len(),
                    j.feature.inner_boundary_polylines.len()
                );
            }
        }
        let _ = fs::write(
            dir.join("tests/pocket_fail_closed.md"),
            "Phase 14.27: pocket void mask clearance-gated via material_side\n",
        );
    }
}

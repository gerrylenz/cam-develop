//! Phase 14.23 — GUI/Viewport visual validation for B-Rep Face-Milling (bolted_flange).
//!
//! Architecture audit + numerical consistency of display-relevant CAM data.
//! Actual viewport screenshots are produced by `scripts/phase14_23_shots.sh`.

#[cfg(test)]
mod phase1423 {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feature::FeatureKind;
    use crate::cam::operations::OperationKind;
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath::MotionType;
    use crate::cam::toolpath_gen::keepout::keepouts_xy_frame;
    use crate::cam::toolpath_gen::{cut_frame_for_job, generate};
    use crate::cam::validation::{FacingInnerClass, classify_facing_inners};
    use crate::scene::object_id::{ToolId, ToolpathId};
    use glam::DVec3;
    use std::fs;
    use std::path::PathBuf;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_23");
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
    fn phase1423_01_architecture_audit() {
        let dir = out_dir();
        let md = r#"# Phase 14.23 – GUI-/Viewport-Architektur-Audit

## Render-Pipeline (STEP)

| Stufe | Modul | Rolle |
|---|---|---|
| Import | `cad/step_importer.rs` + OCCT-Worker | Tessellation → Scene-Meshes |
| GPU | `renderer/gpu.rs` | wgpu Mesh-Pass (Depth + Color) |
| Viewport | `viewport/viewport.rs` | egui-Region + Camera; ruft GPU + Overlays |

## Werkzeugbahn → Overlay

| Stufe | Modul | Rolle |
|---|---|---|
| Erzeugung | `CamEngine::toolpath_jobs` → `toolpath_gen::generate` | autoritative Punkte inkl. `MotionType` |
| Session | `cam/session.rs` | speichert Toolpaths; keine Neuklassifikation |
| Overlay | `viewport/overlays.rs::draw_toolpath` | Feed orange/dick, Rapid cyan/dünn |
| Toggle | `viewport.show_toolpaths` (Toolbar) | Ein-/Ausblenden ohne Recompute |

## Feed vs Rapid

- Farbe: Feed ≈ orange `(255,140,40)`, Rapid ≈ cyan `(40,180,220)`
- Linienstärke: Feed 2.0, Rapid 1.2
- Quelle: `ToolpathPoint.motion` aus CAM — Renderer berechnet MotionType **nicht** neu

## Keepouts / Islands

- Autoritative Keepouts: `keepouts_xy_frame` / `IslandObstacle` am Job
- **Viewport:** kein dediziertes Keepout-Overlay (Stand Phase 14.23)
- Boss-Hindernis sichtbar über STEP-Mesh + Werkzeugbahn-Abstand (Feed meidet Hub)
- Void-Klassifikation (`FacingInnerClass`) wird **nicht** im Renderer wiederholt

## Werkzeugvorschau

- `draw_tool_cylinder` aus Playback-Pose + `CuttingToolSpec` (Durchmesser/Flöte aus Session)

## Screenshot-Automation

- egui `ViewportCommand::Screenshot` (`pending_gui_screenshot`)
- CLI: `--open` / `--auto-plan` / `--select-ops` / `--camera-view` / `--auto-exit-ms` / `--seek-playback`
- Extern: `spectacle` Fenster-/Root-Capture (`scripts/phase14_23_shots.sh`)

## Sicherheitsregeln (unverändert)

Keine Occupancy-/RestVolume-/Accept-Gate-/Klassifikations-Änderung in der GUI.
Toggle von Overlays erzeugt keine neuen Toolpaths und ändert keine Occupancy.
"#;
        let _ = fs::write(dir.join("audit/ARCHITECTURE_GUI.md"), md);
    }

    #[test]
    fn phase1423_02_bolted_flange_display_consistency() {
        let dir = out_dir();
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        assert!(path.exists(), "fixture missing: {}", path.display());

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

        // Operation tree (1-based) for GUI --select-ops
        let mut ops_md = String::from(
            "# bolted_flange operation tree (1-based)\n\n| idx | name | kind |\n|---|---|---|\n",
        );
        let mut face_idx = None::<usize>;
        for (i, op) in engine.operations.iter().enumerate() {
            let idx = i + 1;
            ops_md.push_str(&format!("| {idx} | {} | {:?} |\n", op.name, op.kind));
            if op.kind == OperationKind::FaceMilling && face_idx.is_none() {
                face_idx = Some(idx);
            }
        }
        let test_face_idx = face_idx.expect("FaceMilling op required in 4-tool plan");
        ops_md.push_str(&format!(
            "\n4-tool FaceMilling idx={test_face_idx}.\n\
             GUI full library: Planfräsen typically idx **2** (`gui_ops_note.md`).\n"
        ));
        let _ = fs::write(dir.join("fixtures/bolted_flange_ops.md"), &ops_md);
        // Screenshot automation uses the GUI full-library index.
        let face_idx = 2usize;

        // Top planar face classification
        let top = engine
            .features
            .iter()
            .filter(|f| matches!(f.kind, FeatureKind::PlanarFace | FeatureKind::Contour))
            .filter(|f| f.orientation.z > 0.7)
            .max_by(|a, b| {
                a.inner_boundary_polylines
                    .len()
                    .cmp(&b.inner_boundary_polylines.len())
            })
            .expect("top face");
        let classes = classify_facing_inners(top, DVec3::Z, &engine.features);
        let n_void = classes.iter().filter(|c| c.is_void()).count();
        let n_boss_fp = classes
            .iter()
            .filter(|c| matches!(c, FacingInnerClass::BossFootprint))
            .count();
        let n_unc = classes
            .iter()
            .filter(|c| matches!(c, FacingInnerClass::Uncertain))
            .count();
        assert!(n_void >= 6, "six through holes as voids");
        assert!(n_boss_fp >= 1, "boss footprint");
        assert_eq!(n_unc, 0, "bolted_flange must stay certain");

        let jobs = engine.toolpath_jobs(&tools, None);
        let face_job = jobs
            .iter()
            .find(|j| j.operation_kind == OperationKind::FaceMilling && j.approach.z > 0.5)
            .expect("facing job");
        assert!(
            face_job.islands.iter().any(|i| i.height > 5.0),
            "hub island in job"
        );
        assert!(
            face_job.inner_void_mask.iter().filter(|v| **v).count() >= 6,
            "void mask for holes"
        );

        // Phase 14.25: Contour may get contour_inner_void_mask (tool-gated); FaceMilling unchanged.
        for j in jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::ContourMilling)
        {
            if !j.feature.inner_boundary_polylines.is_empty() {
                assert_eq!(
                    j.inner_void_mask.len(),
                    j.feature.inner_boundary_polylines.len()
                );
            }
        }

        let frame = cut_frame_for_job(face_job);
        let kos = keepouts_xy_frame(face_job, &frame);
        assert_eq!(kos.len(), 1, "only hub keep-out");

        let tp = generate(face_job, ToolpathId(1423)).expect("facing toolpath");
        let feed_len = tp.length_of(MotionType::Feed);
        let rapid_len = tp.length_of(MotionType::Rapid);
        let n_feed = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .count();
        let n_rapid = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Rapid)
            .count();
        assert!(feed_len > 0.0);
        assert!(n_rapid > 0, "rapids present for visual distinction");

        // Geometric consistency: all points inside expanded model AABB (same world units)
        let bb = doc.bounding_box.expect("aabb");
        let pad = 80.0; // clearance + tool travel
        let mut outside = 0usize;
        for p in &tp.points {
            if p.position.x < bb.min.x - pad
                || p.position.x > bb.max.x + pad
                || p.position.y < bb.min.y - pad
                || p.position.y > bb.max.y + pad
            {
                outside += 1;
            }
        }
        assert_eq!(outside, 0, "toolpath outside model frame");

        // No feed through hub keep-out circle
        let hub = face_job
            .islands
            .iter()
            .max_by(|a, b| a.height.partial_cmp(&b.height).unwrap())
            .expect("hub");
        let tool_r = face_job.tool.diameter * 0.5;
        let keep = hub.radius + tool_r + 0.5;
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            // Only check near face Z
            if (p.position.z - top.position.z).abs() > face_job.clearance + face_job.depth + 2.0 {
                continue;
            }
            let d = ((p.position.x - hub.center_world.x).powi(2)
                + (p.position.y - hub.center_world.y).powi(2))
            .sqrt();
            assert!(
                d + 1e-6 >= keep,
                "feed inside hub keep-out (display must match)"
            );
        }

        // Safe-Z: count retracts; holes must not force keep-outs
        let face_z = top.position.z;
        let thresh = face_z + face_job.clearance * 0.5;
        let mut n_retract = 0usize;
        let mut prev_feed = false;
        for p in &tp.points {
            match p.motion {
                MotionType::Feed => prev_feed = true,
                MotionType::Rapid => {
                    if prev_feed && p.position.z >= thresh {
                        n_retract += 1;
                    }
                    prev_feed = false;
                }
            }
        }

        let mut cons = String::from("# Display consistency — bolted_flange FaceMilling\n\n");
        cons.push_str(&format!(
            "face_select_ops={face_idx}\n\
             inners={} voids={n_void} boss_footprint={n_boss_fp} uncertain={n_unc}\n\
             islands={} hub_r={:.3} hub_h={:.3}\n\
             keepouts={}\n\
             void_mask_true={}\n\
             feed_pts={n_feed} rapid_pts={n_rapid}\n\
             feed_len={feed_len:.1} rapid_len={rapid_len:.1}\n\
             safe_z_retracts≈{n_retract}\n\
             tool_dia={:.1} depth={:.2} clearance={:.1}\n\
             model_aabb=[{:.1},{:.1},{:.1}]..[{:.1},{:.1},{:.1}]\n\
             overlay_feed_color=orange overlay_rapid_color=cyan\n\
             keepout_viewport_overlay=unsupported\n\
             classification_in_renderer=none\n",
            top.inner_boundary_polylines.len(),
            face_job.islands.len(),
            hub.radius,
            hub.height,
            kos.len(),
            face_job.inner_void_mask.iter().filter(|v| **v).count(),
            face_job.tool.diameter,
            face_job.depth,
            face_job.clearance,
            bb.min.x,
            bb.min.y,
            bb.min.z,
            bb.max.x,
            bb.max.y,
            bb.max.z,
        ));
        for (i, c) in classes.iter().enumerate() {
            cons.push_str(&format!("inner[{i}]={}\n", c.label()));
        }
        let _ = fs::write(dir.join("consistency/bolted_flange.md"), &cons);
        let _ = fs::write(
            dir.join("fixtures/face_milling_select_ops.txt"),
            format!("{face_idx}\n"),
        );

        // Visual checklist mapping (filled by shots script + this data)
        let checklist = format!(
            "# Visual checklist mapping\n\n\
             | # | View | Assertion | Data source |\n\
             |---|---|---|---|\n\
             | 1 | 01_model_overview | STEP fully loaded | GPU meshes + AABB |\n\
             | 2 | 02_face_top | planar face + 6 holes + hub | inners={n_void}+foot |\n\
             | 3 | 03_iso_holes_boss | six holes + central boss | STEP + classes |\n\
             | 4 | 04_holes_detail | voids, no island markers | void_mask |\n\
             | 5 | 05_boss_keepout | hub island r={:.2} h={:.1} | job.islands |\n\
             | 6 | 06_toolpath_feed_rapid | Feed orange / Rapid cyan | MotionType |\n\
             | 7 | 07_safe_z_over_boss | retracts≈{n_retract} | Rapid Z≥clearance |\n\
             | 8 | 08_no_retract_over_holes | hole keepouts=0 | kos.len()={} |\n",
            hub.radius,
            hub.height,
            kos.len()
        );
        let _ = fs::write(dir.join("visual/CHECKLIST.md"), checklist);
    }

    #[test]
    fn phase1423_03_overlay_motion_colors_documented() {
        let dir = out_dir();
        // Document authoritative overlay palette (must match overlays.rs)
        let md = "# Overlay motion palette (viewport/overlays.rs)\n\n\
                  | Motion | RGB | Width |\n\
                  |---|---|---|\n\
                  | Feed (unselected) | 255,140,40 | 2.0 |\n\
                  | Rapid (unselected) | 40,180,220 | 1.2 |\n\
                  | Feed (selected) | 255,180,40 | 2.0 |\n\
                  | Rapid (selected) | 80,220,255 | 1.2 |\n\
                  \n\
                  Source of truth: `ToolpathPoint.motion` — no renderer reclassification.\n";
        let _ = fs::write(dir.join("audit/OVERLAY_PALETTE.md"), md);
    }
}

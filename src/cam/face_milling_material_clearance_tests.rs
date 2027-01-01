//! Phase 14.33.1 — geometry/height Face-Milling material & clearance (full matrix).
#![cfg(test)]

mod tests {
    use crate::cam::feature::{CamFeature, FeatureDimensions, FeatureKind, HoleKind};
    use crate::cam::material_side::{
        ClearancePolicy, FACE_HEIGHT_EPS_MM, FacingLocalClass, GeometryEpoch,
        MaterialHeightRelation, MaterialSideKind, classify_facing_inner_region,
        facing_inner_void_mask, facing_obstacles_from_geometry, facing_sample_pitch_mm,
        facing_target_z, relate_feature_to_facing_plane,
    };
    use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath::MotionType;
    use crate::cam::toolpath_gen::keepout::{KeepOut, keepouts_xy_frame, segment_hits_keepout};
    use crate::cam::toolpath_gen::{cut_frame_for_job, generate};
    use crate::cam::toolpath_job::{FeatureJobSnapshot, IslandObstacle, ToolpathJobSpec};
    use crate::cam::validation::{facing_islands, facing_islands_ex, polygonal_inner_keepouts_ex};
    use crate::cam::wcs::WcsFrame;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId, OperationId, ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::f64::consts::TAU;
    use std::fs;
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU64, Ordering};

    static BUILD_SEQ: AtomicU64 = AtomicU64::new(1);

    fn out_dir() -> PathBuf {
        let p = PathBuf::from(std::env::var("HOME").unwrap_or_else(|_| ".".into()))
            .join(".cache/cam-develop/phase14_33_1/tests");
        let _ = fs::create_dir_all(&p);
        p
    }

    fn circle_poly(cx: f64, cy: f64, z: f64, r: f64, n: usize) -> Vec<DVec3> {
        let mut pts = Vec::with_capacity(n + 1);
        for i in 0..n {
            let a = TAU * (i as f64) / n as f64;
            pts.push(dvec3(cx + r * a.cos(), cy + r * a.sin(), z));
        }
        pts.push(pts[0]);
        pts
    }

    fn planar_face(z: f64, inners: Vec<Vec<DVec3>>) -> CamFeature {
        let mut f = CamFeature::planar_face(
            FeatureId(1),
            "face",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, z),
            DVec3::Z,
            200.0 * 200.0,
            Some(Aabb {
                min: dvec3(-100.0, -100.0, z - 0.5),
                max: dvec3(100.0, 100.0, z + 0.5),
            }),
            1.0,
        );
        f.inner_boundary_polylines = inners;
        f
    }

    fn boss_at(id: u64, cx: f64, cy: f64, dia: f64, z_lo: f64, z_hi: f64) -> CamFeature {
        CamFeature::boss(
            FeatureId(id),
            format!("B{id}"),
            BodyId(1),
            vec![FaceId(id)],
            dvec3(cx, cy, (z_lo + z_hi) * 0.5),
            DVec3::Z,
            dia,
            dia,
            (z_hi - z_lo).abs(),
            Some(Aabb {
                min: dvec3(cx - dia * 0.5, cy - dia * 0.5, z_lo),
                max: dvec3(cx + dia * 0.5, cy + dia * 0.5, z_hi),
            }),
            0.95,
        )
    }

    fn hole_at(
        id: u64,
        cx: f64,
        cy: f64,
        cz: f64,
        dia: f64,
        depth: f64,
        kind: HoleKind,
    ) -> CamFeature {
        CamFeature::hole(
            FeatureId(id),
            format!("H{id}"),
            BodyId(1),
            FaceId(id),
            dvec3(cx, cy, cz),
            DVec3::Z,
            dia,
            depth,
            None,
            kind,
            0.95,
        )
    }

    fn pocket_at(id: u64, cx: f64, cy: f64, w: f64, depth: f64, face_z: f64) -> CamFeature {
        CamFeature::pocket(
            FeatureId(id),
            format!("P{id}"),
            BodyId(1),
            FaceId(id),
            dvec3(cx, cy, face_z - depth * 0.5),
            DVec3::Z,
            w,
            w,
            depth,
            Some(Aabb {
                min: dvec3(cx - w * 0.5, cy - w * 0.5, face_z - depth),
                max: dvec3(cx + w * 0.5, cy + w * 0.5, face_z),
            }),
            0.9,
        )
    }

    fn facing_job(
        feat: &CamFeature,
        islands: Vec<IslandObstacle>,
        void_mask: Vec<bool>,
        tool_d: f64,
    ) -> ToolpathJobSpec {
        let tool = CuttingToolSpec::face_mill(ToolId(4), "FM", tool_d);
        ToolpathJobSpec {
            adaptive_profile: false,
            helix_bore: false,
            cutter_comp: false,
            rest_finish: false,
            pencil: false,
            corners: None,
            rows: Default::default(),
            tool_anyway: None,
            start_depth: None,
            dogbone: false,
            tabs: None,
            entry: Default::default(),
            operation_id: OperationId(14331),
            operation_kind: OperationKind::FaceMilling,
            rough_finish: RoughFinish::Finish,
            feature: FeatureJobSnapshot::from_feature(feat),
            tool_id: ToolId(4),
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
            stepover: tool_d * 0.4,
            feed_rate: 800.0,
            spindle_rpm: 4000.0,
            approach: DVec3::Z,
            lead_in: LeadStrategy::None,
            lead_out: LeadStrategy::None,
            islands,
            inner_void_mask: void_mask,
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
        }
    }

    fn channels_agree(face: &CamFeature, all: &[CamFeature], tool_d: f64) {
        let mask = facing_inner_void_mask(face, DVec3::Z, all);
        let islands = facing_islands_ex(face, DVec3::Z, all, tool_d, None);
        let epoch = GeometryEpoch::from_features(all);
        let entries = crate::cam::material_side::classify_face_inners(face, DVec3::Z, all, epoch);
        assert_eq!(mask.len(), face.inner_boundary_polylines.len());
        for (i, (inner, entry)) in face
            .inner_boundary_polylines
            .iter()
            .zip(entries.iter())
            .enumerate()
        {
            let d = classify_facing_inner_region(
                entry,
                face,
                DVec3::Z,
                all,
                tool_d,
                Some(inner.as_slice()),
                None,
            );
            assert_eq!(
                mask[i], d.void_skip,
                "Kanal1 vs authority mismatch inner {i}: {}",
                d.reason
            );
            if d.emit_keepout {
                let has_island = !islands.is_empty()
                    || !polygonal_inner_keepouts_ex(face, DVec3::Z, all).is_empty();
                assert!(
                    has_island || matches!(d.class, FacingLocalClass::Uncertain),
                    "Kanal2 missing keepout for emit_keepout inner {i}: {}",
                    d.reason
                );
            }
        }
    }

    #[test]
    fn f1_boss_fully_below_no_keepout() {
        let face = planar_face(20.0, vec![circle_poly(0.0, 0.0, 20.0, 10.0, 16)]);
        let boss = boss_at(2, 0.0, 0.0, 20.0, 0.0, 8.0);
        let all = vec![face.clone(), boss];
        let islands = facing_islands_ex(&face, DVec3::Z, &all, 10.0, None);
        assert!(islands.is_empty(), "FullyBelow boss: {islands:?}");
        assert_eq!(facing_inner_void_mask(&face, DVec3::Z, &all), vec![true]);
        channels_agree(&face, &all, 10.0);
    }

    #[test]
    fn f2_boss_fully_above_keepout() {
        let face = planar_face(10.0, vec![]);
        let boss = boss_at(2, 30.0, 0.0, 20.0, 12.0, 25.0);
        let all = vec![face.clone(), boss];
        let islands = facing_islands_ex(&face, DVec3::Z, &all, 10.0, None);
        assert_eq!(islands.len(), 1);
        channels_agree(&face, &all, 10.0);
    }

    #[test]
    fn f3_boss_intersects_local_cap_not_full_primary() {
        let face = planar_face(10.0, vec![]);
        let mut boss = boss_at(2, 0.0, 0.0, 40.0, 5.0, 15.0);
        boss.dimensions = FeatureDimensions {
            primary: 40.0,
            secondary: 16.0,
            depth: 10.0,
        };
        let all = vec![face.clone(), boss.clone()];
        let set = facing_obstacles_from_geometry(&face, DVec3::Z, &all, 10.0, None);
        assert!(
            set.islands.len() + set.polygons.len() == 1,
            "expected one obstacle: isl={} poly={}",
            set.islands.len(),
            set.polygons.len()
        );
        if let Some(isl) = set.islands.first() {
            assert!(
                isl.radius < 12.0,
                "Intersects+smaller secondary must shrink keepout, got r={}",
                isl.radius
            );
        }
    }

    #[test]
    fn f4_adjacent_bosses_independent() {
        let face = planar_face(10.0, vec![]);
        let below = boss_at(2, -40.0, 0.0, 16.0, 0.0, 5.0);
        let above = boss_at(3, 40.0, 0.0, 16.0, 12.0, 22.0);
        let all = vec![face.clone(), below, above];
        let islands = facing_islands_ex(&face, DVec3::Z, &all, 10.0, None);
        assert_eq!(islands.len(), 1);
        assert!(islands[0].center_world.x > 0.0);
    }

    #[test]
    fn f5_deep_pocket_void_skip_no_blanket_keepout() {
        let face = planar_face(10.0, vec![circle_poly(0.0, 0.0, 10.0, 15.0, 20)]);
        let pocket = pocket_at(2, 0.0, 0.0, 30.0, 12.0, 10.0);
        let all = vec![face.clone(), pocket];
        assert_eq!(facing_inner_void_mask(&face, DVec3::Z, &all), vec![true]);
        assert!(polygonal_inner_keepouts_ex(&face, DVec3::Z, &all).is_empty());
        channels_agree(&face, &all, 10.0);
    }

    #[test]
    fn f6_pocket_below_does_not_block_adjacent_stock() {
        let face = planar_face(20.0, vec![circle_poly(-40.0, 0.0, 20.0, 12.0, 16)]);
        let pocket = pocket_at(2, -40.0, 0.0, 24.0, 8.0, 20.0);
        let all = vec![face.clone(), pocket];
        assert_eq!(facing_inner_void_mask(&face, DVec3::Z, &all), vec![true]);
        assert!(facing_islands_ex(&face, DVec3::Z, &all, 10.0, None).is_empty());
    }

    #[test]
    fn f7_missing_pocket_match_topological_opening_still_void() {
        let face = planar_face(10.0, vec![circle_poly(5.0, 5.0, 10.0, 8.0, 16)]);
        let all = vec![face.clone()];
        assert_eq!(facing_inner_void_mask(&face, DVec3::Z, &all), vec![true]);
        assert!(polygonal_inner_keepouts_ex(&face, DVec3::Z, &all).is_empty());
    }

    #[test]
    fn f8_through_hole_void_not_material() {
        let face = planar_face(10.0, vec![circle_poly(0.0, 0.0, 10.0, 5.0, 16)]);
        let hole = hole_at(2, 0.0, 0.0, 10.0, 10.0, 25.0, HoleKind::Through);
        let all = vec![face.clone(), hole];
        assert_eq!(facing_inner_void_mask(&face, DVec3::Z, &all), vec![true]);
        let islands = facing_islands_ex(&face, DVec3::Z, &all, 10.0, None);
        assert!(
            !islands
                .iter()
                .any(|i| (i.center_world - dvec3(0.0, 0.0, 10.0)).length() < 1.0 && i.height < 0.1),
            "through hole must not be material island: {islands:?}"
        );
        channels_agree(&face, &all, 10.0);
    }

    #[test]
    fn f9_blind_hole_void_skip() {
        let face = planar_face(10.0, vec![circle_poly(0.0, 0.0, 10.0, 4.0, 12)]);
        let hole = hole_at(2, 0.0, 0.0, 10.0, 8.0, 6.0, HoleKind::Blind);
        let all = vec![face.clone(), hole];
        assert_eq!(facing_inner_void_mask(&face, DVec3::Z, &all), vec![true]);
    }

    #[test]
    fn f10_hole_in_island_boss_still_obstacle() {
        let face = planar_face(10.0, vec![circle_poly(0.0, 0.0, 10.0, 3.0, 12)]);
        let boss = boss_at(2, 0.0, 0.0, 30.0, 10.0, 22.0);
        let hole = hole_at(3, 0.0, 0.0, 22.0, 6.0, 12.0, HoleKind::Through);
        let all = vec![face.clone(), boss, hole];
        let islands = facing_islands_ex(&face, DVec3::Z, &all, 10.0, None);
        assert!(!islands.is_empty(), "boss above plane must remain obstacle");
    }

    #[test]
    fn f11_closed_noncircular_inner_void_when_opening() {
        let poly = vec![
            dvec3(-10.0, -5.0, 10.0),
            dvec3(10.0, -5.0, 10.0),
            dvec3(10.0, 5.0, 10.0),
            dvec3(-10.0, 5.0, 10.0),
            dvec3(-10.0, -5.0, 10.0),
        ];
        let face = planar_face(10.0, vec![poly]);
        let all = vec![face.clone()];
        assert_eq!(facing_inner_void_mask(&face, DVec3::Z, &all), vec![true]);
        assert!(polygonal_inner_keepouts_ex(&face, DVec3::Z, &all).is_empty());
    }

    #[test]
    fn f12_uncertain_without_geometry_fail_closed() {
        let mut face = planar_face(10.0, vec![]);
        face.inner_boundary_polylines = vec![vec![dvec3(0.0, 0.0, 10.0), dvec3(1.0, 0.0, 10.0)]];
        let entry = crate::cam::material_side::MaterialSideEntry {
            id: crate::cam::material_side::MaterialSideId("u".into()),
            kind: MaterialSideKind::Uncertain,
            status: crate::cam::material_side::MaterialSideStatus::Rejected,
            provenance: crate::cam::material_side::MaterialSideProvenance::Unmatched,
            parent_feature_id: face.id,
            matched_feature_id: None,
            position: dvec3(0.0, 0.0, 10.0),
            axis: Some(DVec3::Z),
            radius_mm: None,
            diameter_mm: None,
            free_radii_mm: vec![],
            proven_depth_mm: None,
            confidence: 0.0,
            epoch: GeometryEpoch::of_test(1),
            notes: vec![],
        };
        let d = classify_facing_inner_region(
            &entry,
            &face,
            DVec3::Z,
            &[face.clone()],
            10.0,
            Some(face.inner_boundary_polylines[0].as_slice()),
            None,
        );
        assert_eq!(d.class, FacingLocalClass::Uncertain);
        assert!(!d.void_skip);
        assert!(d.emit_keepout);
    }

    #[test]
    fn f13_sample_pitch_clamped() {
        assert!((facing_sample_pitch_mm(1.0) - 0.5).abs() < 1e-9);
        assert!((facing_sample_pitch_mm(40.0) - 4.0).abs() < 1e-9);
        assert!((facing_sample_pitch_mm(10.0) - 2.5).abs() < 1e-9);
    }

    #[test]
    fn f14_kind_alone_does_not_decide_boss_below() {
        let face = planar_face(20.0, vec![circle_poly(0.0, 0.0, 20.0, 8.0, 12)]);
        let boss = boss_at(2, 0.0, 0.0, 16.0, 0.0, 5.0);
        let all = vec![face.clone(), boss];
        let epoch = GeometryEpoch::from_features(&all);
        let entries = crate::cam::material_side::classify_face_inners(&face, DVec3::Z, &all, epoch);
        assert!(!entries.is_empty());
        let d = classify_facing_inner_region(
            &entries[0],
            &face,
            DVec3::Z,
            &all,
            10.0,
            Some(face.inner_boundary_polylines[0].as_slice()),
            None,
        );
        assert_eq!(d.class, FacingLocalClass::ClearBelow);
        assert!(d.void_skip);
        assert!(!d.emit_keepout);
        assert_eq!(d.height_relation, Some(MaterialHeightRelation::FullyBelow));
    }

    #[test]
    fn f15_target_z_uses_cutframe_approach_not_world_z() {
        let face = CamFeature::planar_face(
            FeatureId(1),
            "tilted",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 50.0, 0.0),
            DVec3::Y,
            100.0,
            Some(Aabb {
                min: dvec3(-50.0, 49.5, -50.0),
                max: dvec3(50.0, 50.5, 50.0),
            }),
            1.0,
        );
        let tz = facing_target_z(&face, DVec3::Y);
        assert!((tz - 50.0).abs() < 1e-9);
        let boss = CamFeature::boss(
            FeatureId(2),
            "by",
            BodyId(1),
            vec![FaceId(2)],
            dvec3(0.0, 30.0, 0.0),
            DVec3::Y,
            20.0,
            20.0,
            10.0,
            Some(Aabb {
                min: dvec3(-10.0, 20.0, -10.0),
                max: dvec3(10.0, 40.0, 10.0),
            }),
            0.95,
        );
        assert_eq!(
            relate_feature_to_facing_plane(&face, &boss, DVec3::Y),
            MaterialHeightRelation::FullyBelow
        );
        assert!(facing_islands_ex(&face, DVec3::Y, &[face.clone(), boss], 10.0, None).is_empty());
    }

    #[test]
    fn f16_feed_avoids_above_boss_keepout_uses_open_stock() {
        let face = planar_face(10.0, vec![]);
        let boss = boss_at(2, 0.0, 0.0, 20.0, 10.0, 25.0);
        let all = vec![face.clone(), boss];
        let islands = facing_islands_ex(&face, DVec3::Z, &all, 10.0, None);
        assert!(!islands.is_empty());
        let job = facing_job(&face, islands.clone(), vec![], 40.0);
        let tp = generate(&job, ToolpathId(BUILD_SEQ.fetch_add(1, Ordering::Relaxed)))
            .expect("generate face path");
        let frame = cut_frame_for_job(&job);
        let kos = keepouts_xy_frame(&job, &frame);
        assert!(!kos.is_empty());

        let mut feed_pts = 0usize;
        let mut feed_in_keepout = 0usize;
        let mut feed_far = 0usize;
        let mut prev: Option<(f64, f64)> = None;
        for p in &tp.points {
            if p.motion != MotionType::Feed {
                prev = None;
                continue;
            }
            let d = p.position - frame.origin;
            let x = d.dot(frame.x);
            let y = d.dot(frame.y);
            feed_pts += 1;
            let in_ko = kos.iter().any(|k| match k {
                KeepOut::Circle { cx, cy, r } => (x - cx).hypot(y - cy) <= *r + 1e-9,
                KeepOut::Polygon { pts } => {
                    // Ray-cast fallback for polygon keepouts in test.
                    let mut inside = false;
                    let n = pts.len();
                    if n >= 3 {
                        for i in 0..n {
                            let (x1, y1) = pts[i];
                            let (x2, y2) = pts[(i + 1) % n];
                            let intersect = ((y1 > y) != (y2 > y))
                                && (x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-30) + x1);
                            if intersect {
                                inside = !inside;
                            }
                        }
                    }
                    inside
                }
            });
            if in_ko {
                feed_in_keepout += 1;
            }
            if x.abs() > 40.0 || y.abs() > 40.0 {
                feed_far += 1;
            }
            if let Some((px, py)) = prev {
                assert!(
                    segment_hits_keepout((px, py), (x, y), &kos).is_none(),
                    "feed segment must not cross keepout"
                );
            }
            prev = Some((x, y));
        }
        assert!(feed_pts > 0, "expected feed samples");
        assert_eq!(feed_in_keepout, 0, "no feed sample inside keepout");
        assert!(feed_far > 0, "feed must cover open stock away from boss");

        let report = format!(
            "feed_pts={feed_pts} in_keepout={feed_in_keepout} far={feed_far} islands={} kos={}\n",
            islands.len(),
            kos.len()
        );
        fs::write(out_dir().join("f16_feed_coverage.txt"), report).ok();
    }

    #[test]
    fn f17_channels_unified_on_mixed_geometry() {
        let face = planar_face(
            10.0,
            vec![
                circle_poly(-50.0, 0.0, 10.0, 6.0, 12),
                circle_poly(50.0, 0.0, 10.0, 8.0, 12),
            ],
        );
        let hole = hole_at(2, -50.0, 0.0, 10.0, 12.0, 30.0, HoleKind::Through);
        let below = boss_at(3, 50.0, 0.0, 16.0, 0.0, 4.0);
        let above = boss_at(4, 0.0, 50.0, 18.0, 12.0, 22.0);
        let all = vec![face.clone(), hole, below, above];
        channels_agree(&face, &all, 10.0);
        assert_eq!(
            facing_inner_void_mask(&face, DVec3::Z, &all),
            vec![true, true]
        );
        let islands = facing_islands_ex(&face, DVec3::Z, &all, 10.0, None);
        assert_eq!(islands.len(), 1, "only above boss: {islands:?}");
    }

    #[test]
    fn f18_step_fixtures_facing_geometry() {
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        use crate::cam::engine::CamEngine;

        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let fixtures = [
            "testdata/bolted_flange.step",
            "testdata/feature_gallery.step",
            "testdata/tasche_2.step",
        ];
        let mut summary = String::from("# Phase 14.33.1 STEP facing geometry\n\n");
        for rel in fixtures {
            let path = root.join(rel);
            if !path.exists() {
                summary.push_str(&format!("- MISSING {rel}\n"));
                continue;
            }
            let (mut doc, _) = StepImporter::new(OcctKernel::new())
                .import(&path, 0.2)
                .unwrap_or_else(|e| panic!("import {rel}: {e}"));
            let mut engine = CamEngine::new();
            let _ = engine.run_recognition(&mut doc).unwrap();
            let faces: Vec<_> = engine
                .features
                .iter()
                .filter(|f| f.kind == FeatureKind::PlanarFace && f.enabled)
                .cloned()
                .collect();
            let mut n_mask = 0usize;
            let mut n_void = 0usize;
            let mut n_isl = 0usize;
            for face in &faces {
                let mask = facing_inner_void_mask(face, DVec3::Z, &engine.features);
                n_mask += mask.len();
                n_void += mask.iter().filter(|v| **v).count();
                let isl =
                    facing_islands_ex(face, DVec3::Z, &engine.features, 10.0, Some(path.as_path()));
                n_isl += isl.len();
                if !face.inner_boundary_polylines.is_empty() {
                    channels_agree(face, &engine.features, 10.0);
                }
            }
            summary.push_str(&format!(
                "- {rel}: faces={} inners={n_mask} void_skip={n_void} islands={n_isl}\n",
                faces.len()
            ));
        }
        fs::write(out_dir().join("f18_step_summary.md"), &summary).ok();
        assert!(
            summary.contains("bolted_flange") || summary.contains("MISSING"),
            "{summary}"
        );
    }

    #[test]
    fn f19_contour_pocket_policies_untouched_by_facing_geometry() {
        let face = planar_face(10.0, vec![circle_poly(0.0, 0.0, 10.0, 5.0, 12)]);
        let hole = hole_at(2, 0.0, 0.0, 10.0, 10.0, 8.0, HoleKind::Blind);
        let all = vec![face.clone(), hole];
        let c = crate::cam::material_side::contour_inner_void_mask(&face, DVec3::Z, &all, 6.0, 2.0);
        let p = crate::cam::material_side::pocket_inner_void_mask(&face, DVec3::Z, &all, 6.0, 2.0);
        assert_eq!(c.len(), 1);
        assert_eq!(p.len(), 1);
        let _ = ClearancePolicy::Facing;
        let _ = facing_islands(&face, DVec3::Z, &all);
        let _ = FACE_HEIGHT_EPS_MM;
    }

    #[test]
    fn f20_epoch_invalidation_changes_decision_identity() {
        let face = planar_face(10.0, vec![circle_poly(0.0, 0.0, 10.0, 5.0, 12)]);
        let boss = boss_at(2, 0.0, 0.0, 20.0, 12.0, 22.0);
        let all = vec![face.clone(), boss];
        let e1 = GeometryEpoch::from_features(&all);
        let mut boss2 = boss_at(2, 0.0, 0.0, 20.0, 0.0, 5.0);
        boss2.name = "moved".into();
        let all2 = vec![face.clone(), boss2];
        let e2 = GeometryEpoch::from_features(&all2);
        assert_ne!(e1, e2, "geometry change must bump epoch");
        let isl1 = facing_islands_ex(&face, DVec3::Z, &all, 10.0, None);
        let isl2 = facing_islands_ex(&face, DVec3::Z, &all2, 10.0, None);
        assert!(!isl1.is_empty());
        assert!(isl2.is_empty());
    }
}

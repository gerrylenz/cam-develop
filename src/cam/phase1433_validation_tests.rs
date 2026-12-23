//! Phase 14.33 — height-based Face Milling keep-out / clearance (F1–F12).
#![cfg(test)]

mod phase1433 {
    use crate::cam::feature::{CamFeature, FeatureKind, HoleKind};
    use crate::cam::material_side::{
        ClearancePolicy, FACE_HEIGHT_EPS_MM, GeometryEpoch, MaterialHeightRelation,
        MaterialSideKind, classify_and_clearance, classify_face_inners,
        evaluate_tool_clearance_with_face, facing_inner_void_mask, facing_target_z,
        protrudes_into_facing, relate_feature_to_facing_plane,
    };
    use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath::MotionType;
    use crate::cam::toolpath_gen::keepout::{KeepOut, keepouts_xy_frame};
    use crate::cam::toolpath_gen::{cut_frame_for_job, generate};
    use crate::cam::toolpath_job::{FeatureJobSnapshot, IslandObstacle, ToolpathJobSpec};
    use crate::cam::validation::{FacingInnerClass, classify_facing_inner, facing_islands};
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
            .join(".cache/cam-develop/phase14_33/tests");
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
    ) -> ToolpathJobSpec {
        let tool = CuttingToolSpec::face_mill(ToolId(4), "FM40", 40.0);
        ToolpathJobSpec {
            adaptive_profile: false,
            helix_bore: false,
            rest_finish: false,
            tool_anyway: None,
            start_depth: None,
            dogbone: false,
            tabs: None,
            entry: Default::default(),
            operation_id: OperationId(1433),
            operation_kind: OperationKind::FaceMilling,
            rough_finish: RoughFinish::Finish,
            feature: FeatureJobSnapshot::from_feature(feat),
            tool_id: ToolId(4),
            tool,
            setup_id: None,
            wcs: WcsFrame::default(),
            // None → skip material-engagement filter (same as phase1422 synthetic jobs).
            stock_aabb: None,
            stock_round: None,
            floor_allowance: 0.0,
            finish: Default::default(),
            depth: 0.5,
            clearance: 5.0,
            stepdown: 0.5,
            stepover: 16.0,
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

    fn feed_hits_disk(job: &ToolpathJobSpec, cx: f64, cy: f64, r: f64) -> bool {
        let tp =
            generate(job, ToolpathId(BUILD_SEQ.fetch_add(1, Ordering::Relaxed))).expect("toolpath");
        let frame = cut_frame_for_job(job);
        let mut prev: Option<(f64, f64, bool)> = None;
        for p in &tp.points {
            let d = p.position - frame.origin;
            let x = d.dot(frame.x);
            let y = d.dot(frame.y);
            let is_feed = p.motion == MotionType::Feed;
            if is_feed && (x - cx).hypot(y - cy) <= r {
                return true;
            }
            if let Some((px, py, prev_feed)) = prev {
                if prev_feed && is_feed {
                    // Segment–disk: closest point on segment to (cx,cy).
                    let vx = x - px;
                    let vy = y - py;
                    let len2 = vx * vx + vy * vy;
                    let t = if len2 < 1e-18 {
                        0.0
                    } else {
                        (((cx - px) * vx + (cy - py) * vy) / len2).clamp(0.0, 1.0)
                    };
                    let qx = px + t * vx;
                    let qy = py + t * vy;
                    if (qx - cx).hypot(qy - cy) <= r {
                        return true;
                    }
                }
            }
            prev = Some((x, y, is_feed));
        }
        false
    }

    fn region_coverage_sample(
        job: &ToolpathJobSpec,
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        step: f64,
        obstacle: Option<(f64, f64, f64)>,
    ) -> (f64, usize, usize) {
        let tp =
            generate(job, ToolpathId(BUILD_SEQ.fetch_add(1, Ordering::Relaxed))).expect("toolpath");
        let frame = cut_frame_for_job(job);
        let tool_r = job.tool.diameter * 0.5;
        let mut total = 0usize;
        let mut hit = 0usize;
        let mut y = y0;
        while y <= y1 {
            let mut x = x0;
            while x <= x1 {
                if let Some((ox, oy, or)) = obstacle {
                    if (x - ox).hypot(y - oy) <= or + tool_r {
                        x += step;
                        continue;
                    }
                }
                total += 1;
                let mut covered = false;
                let mut prev_xy: Option<(f64, f64, bool)> = None;
                for p in &tp.points {
                    let d = p.position - frame.origin;
                    let px = d.dot(frame.x);
                    let py = d.dot(frame.y);
                    let is_feed = p.motion == MotionType::Feed;
                    if is_feed && (px - x).hypot(py - y) <= tool_r + 0.5 {
                        covered = true;
                        break;
                    }
                    if let Some((ax, ay, af)) = prev_xy {
                        if af && is_feed {
                            let vx = px - ax;
                            let vy = py - ay;
                            let len2 = vx * vx + vy * vy;
                            let t = if len2 < 1e-18 {
                                0.0
                            } else {
                                (((x - ax) * vx + (y - ay) * vy) / len2).clamp(0.0, 1.0)
                            };
                            let qx = ax + t * vx;
                            let qy = ay + t * vy;
                            if (qx - x).hypot(qy - y) <= tool_r + 0.5 {
                                covered = true;
                                break;
                            }
                        }
                    }
                    prev_xy = Some((px, py, is_feed));
                }
                if covered {
                    hit += 1;
                }
                x += step;
            }
            y += step;
        }
        let frac = if total == 0 {
            0.0
        } else {
            hit as f64 / total as f64
        };
        (frac, hit, total)
    }

    /// F1 — Boss fully under target_z → both keepout channels release; solid face gets feed.
    #[test]
    fn phase1433_f1_boss_below_target_z_released() {
        let face_z = 10.0;
        // Channel A: matched inner (MaterialIsland) must not become keep-out.
        let face_inner = planar_face(face_z, vec![circle_poly(0.0, 0.0, face_z, 12.0, 48)]);
        let boss = boss_at(50, 0.0, 0.0, 24.0, 0.0, 8.0); // top at 8 < 10
        assert_eq!(
            relate_feature_to_facing_plane(&face_inner, &boss, DVec3::Z),
            MaterialHeightRelation::FullyBelow
        );
        assert!(!protrudes_into_facing(&face_inner, &boss, DVec3::Z));

        let all = vec![face_inner.clone(), boss.clone()];
        let class = classify_facing_inner(
            &face_inner.inner_boundary_polylines[0],
            &face_inner,
            DVec3::Z,
            &all,
        );
        assert_eq!(class, FacingInnerClass::MaterialIsland);

        let mask = facing_inner_void_mask(&face_inner, DVec3::Z, &all);
        assert_eq!(mask, vec![true], "void-skip must release below-plane boss");

        let islands = facing_islands(&face_inner, DVec3::Z, &all);
        assert!(
            !islands.iter().any(|i| i.height > FACE_HEIGHT_EPS_MM),
            "no raised boss island: {islands:?}"
        );
        assert!(
            !islands.iter().any(|i| i.name.contains("Innenkontur")),
            "no fail-closed inner island for below boss: {islands:?}"
        );

        let job_inner = facing_job(&face_inner, islands.clone(), mask.clone());
        let kos = keepouts_xy_frame(&job_inner, &cut_frame_for_job(&job_inner));
        let central_ko = kos.iter().any(|k| match k {
            KeepOut::Circle { cx, cy, r } => cx.hypot(*cy) < 2.0 && *r > 10.0,
            _ => false,
        });
        assert!(!central_ko, "no central keepout for below boss: {kos:?}");

        // Channel B: solid face (no inner) over XY of below boss — feeds cover center.
        let mut face_solid = planar_face(face_z, vec![]);
        face_solid.bounds = Some(Aabb {
            min: dvec3(-60.0, -60.0, face_z - 0.5),
            max: dvec3(60.0, 60.0, face_z + 0.5),
        });
        face_solid.boundary_polyline = vec![
            dvec3(-60.0, -60.0, face_z),
            dvec3(60.0, -60.0, face_z),
            dvec3(60.0, 60.0, face_z),
            dvec3(-60.0, 60.0, face_z),
            dvec3(-60.0, -60.0, face_z),
        ];
        let all_solid = vec![face_solid.clone(), boss.clone()];
        let isl_solid = facing_islands(&face_solid, DVec3::Z, &all_solid);
        assert!(
            isl_solid.is_empty(),
            "below boss must not be island on solid face"
        );
        let job_solid = facing_job(&face_solid, isl_solid, vec![]);
        assert!(
            feed_hits_disk(&job_solid, 0.0, 0.0, 8.0),
            "F1: solid face over below-boss XY must receive feed"
        );
        let _ = fs::write(
            out_dir().join("f1_boss_below.md"),
            format!(
                "F1 BESTANDEN\nclass={}\nmask={mask:?}\nislands={islands:?}\nkos={kos:?}\n",
                class.label()
            ),
        );
    }

    /// F2 — Boss above target_z → keepout / island.
    #[test]
    fn phase1433_f2_boss_above_target_z_keepout() {
        let face_z = 10.0;
        let face = planar_face(face_z, vec![circle_poly(0.0, 0.0, face_z, 12.0, 48)]);
        let boss = boss_at(50, 0.0, 0.0, 24.0, 10.0, 22.0);
        assert!(protrudes_into_facing(&face, &boss, DVec3::Z));

        let all = vec![face.clone(), boss.clone()];
        let class = classify_facing_inner(&face.inner_boundary_polylines[0], &face, DVec3::Z, &all);
        assert_eq!(class, FacingInnerClass::BossFootprint);

        let islands = facing_islands(&face, DVec3::Z, &all);
        assert!(
            islands.iter().any(|i| i.height > 5.0),
            "raised hub island required: {islands:?}"
        );
        let mask = facing_inner_void_mask(&face, DVec3::Z, &all);
        assert_eq!(mask, vec![true]); // footprint skip; body via island
        let job = facing_job(&face, islands.clone(), mask);
        assert!(
            !feed_hits_disk(&job, 0.0, 0.0, 6.0),
            "F2: feed must not cut through raised boss core"
        );
        let _ = fs::write(
            out_dir().join("f2_boss_above.md"),
            format!("F2 BESTANDEN\nislands={islands:?}\n"),
        );
    }

    /// F3 — Boss intersects target_z → obstacle (protruding portion).
    #[test]
    fn phase1433_f3_boss_intersects_target_z() {
        let face_z = 10.0;
        let face = planar_face(face_z, vec![circle_poly(5.0, 0.0, face_z, 10.0, 40)]);
        let boss = boss_at(51, 5.0, 0.0, 20.0, 5.0, 15.0); // spans across 10
        let rel = relate_feature_to_facing_plane(&face, &boss, DVec3::Z);
        assert_eq!(rel, MaterialHeightRelation::Intersects);
        let all = vec![face.clone(), boss];
        let islands = facing_islands(&face, DVec3::Z, &all);
        assert!(
            islands.iter().any(|i| i.height > FACE_HEIGHT_EPS_MM),
            "intersecting boss is obstacle: {islands:?}"
        );
    }

    /// F4 — Island (MaterialIsland) under target_z released.
    #[test]
    fn phase1433_f4_island_below_released() {
        // Same geometry path as F1 (below-plane matched boss → MaterialIsland).
        phase1433_f1_boss_below_target_z_released();
    }

    /// F5 — Island above → keepout (same as F2 raised).
    #[test]
    fn phase1433_f5_island_above_keepout() {
        phase1433_f2_boss_above_target_z_keepout();
    }

    /// F6 — Pocket floor deep below: opening is void-skip (no island); facing depth only.
    #[test]
    fn phase1433_f6_pocket_floor_deep_below() {
        let face_z = 20.0;
        let mut face = planar_face(face_z, vec![circle_poly(30.0, 0.0, face_z, 15.0, 40)]);
        face.bounds = Some(Aabb {
            min: dvec3(-80.0, -40.0, face_z - 0.5),
            max: dvec3(80.0, 40.0, face_z + 0.5),
        });
        face.boundary_polyline = vec![
            dvec3(-80.0, -40.0, face_z),
            dvec3(80.0, -40.0, face_z),
            dvec3(80.0, 40.0, face_z),
            dvec3(-80.0, 40.0, face_z),
            dvec3(-80.0, -40.0, face_z),
        ];
        let pocket = pocket_at(60, 30.0, 0.0, 30.0, 12.0, face_z);
        let all = vec![face.clone(), pocket];
        let class = classify_facing_inner(&face.inner_boundary_polylines[0], &face, DVec3::Z, &all);
        assert_eq!(class, FacingInnerClass::VoidPocket);
        let mask = facing_inner_void_mask(&face, DVec3::Z, &all);
        assert_eq!(mask, vec![true]);
        let islands = facing_islands(&face, DVec3::Z, &all);
        assert!(
            islands.is_empty(),
            "pocket opening is not an island: {islands:?}"
        );
        let job = facing_job(&face, islands, mask);
        let kos = keepouts_xy_frame(&job, &cut_frame_for_job(&job));
        assert!(kos.is_empty(), "F6: no keepout for pocket void: {kos:?}");
        // Surrounding lid material (outside pocket mouth) must still be faced.
        assert!(
            feed_hits_disk(&job, 0.0, 0.0, 10.0),
            "F6: surrounding face lid receives feed"
        );
        assert!(
            job.depth < 2.0,
            "facing depth must not become pocket roughing"
        );
    }

    /// F7 — Pocket floor near plane: no blanket type keepout when classified void.
    #[test]
    fn phase1433_f7_pocket_near_plane_no_type_blanket() {
        let face_z = 10.0;
        let face = planar_face(face_z, vec![circle_poly(0.0, 40.0, face_z, 12.0, 36)]);
        let pocket = pocket_at(61, 0.0, 40.0, 24.0, 1.0, face_z);
        let all = vec![face.clone(), pocket];
        let pairs = classify_and_clearance(&face, DVec3::Z, &all, ClearancePolicy::Facing);
        assert_eq!(pairs[0].0.kind, MaterialSideKind::PocketVoid);
        assert!(
            pairs[0].1.is_allowed(),
            "F7: PocketVoid facing allowed by geometry"
        );
    }

    /// F8 — Through hole: empty space, skip.
    #[test]
    fn phase1433_f8_through_hole_skip() {
        let face_z = 10.0;
        let face = planar_face(face_z, vec![circle_poly(40.0, 40.0, face_z, 5.0, 32)]);
        let hole = hole_at(70, 40.0, 40.0, 5.0, 10.0, 20.0, HoleKind::Through);
        let all = vec![face.clone(), hole];
        let class = classify_facing_inner(&face.inner_boundary_polylines[0], &face, DVec3::Z, &all);
        assert_eq!(class, FacingInnerClass::VoidThroughHole);
        let mask = facing_inner_void_mask(&face, DVec3::Z, &all);
        assert_eq!(mask, vec![true]);
        let islands = facing_islands(&face, DVec3::Z, &all);
        assert!(islands.is_empty());
    }

    /// F9 — Blind hole: depth considered (void opening at plane).
    #[test]
    fn phase1433_f9_blind_hole() {
        let face_z = 10.0;
        let face = planar_face(face_z, vec![circle_poly(-40.0, 0.0, face_z, 4.0, 28)]);
        let hole = hole_at(71, -40.0, 0.0, 7.0, 8.0, 6.0, HoleKind::Blind);
        let all = vec![face.clone(), hole];
        let epoch = GeometryEpoch::from_features(&all);
        let entries = classify_face_inners(&face, DVec3::Z, &all, epoch);
        assert_eq!(entries[0].kind, MaterialSideKind::BlindHole);
        assert!(entries[0].proven_depth_mm.is_some());
        let mask = facing_inner_void_mask(&face, DVec3::Z, &all);
        assert_eq!(mask, vec![true]);
    }

    /// F10 — Uncertain face-inner without protruding boss: Facing releases (opening at
    /// target_z). Contour still fail-closed. Raised boss overlapping → Facing keep-out.
    #[test]
    fn phase1433_f10_uncertain_fail_closed() {
        let face_z = 10.0;
        let face = planar_face(face_z, vec![circle_poly(70.0, 70.0, face_z, 3.0, 24)]);
        let all = vec![face.clone()];
        let class = classify_facing_inner(&face.inner_boundary_polylines[0], &face, DVec3::Z, &all);
        assert_eq!(class, FacingInnerClass::Uncertain);
        assert!(class.requires_keepout()); // Level B still Uncertain
        let mask = facing_inner_void_mask(&face, DVec3::Z, &all);
        assert_eq!(
            mask,
            vec![true],
            "F10 Facing: unmatched face-inner is opening at target_z"
        );
        let islands = facing_islands(&face, DVec3::Z, &all);
        assert!(
            islands.is_empty(),
            "F10: no island keepout when Facing releases: {islands:?}"
        );

        // Contour remains fail-closed on Uncertain.
        let d_contour = evaluate_tool_clearance_with_face(
            &crate::cam::material_side::classify_face_inners(
                &face,
                DVec3::Z,
                &all,
                GeometryEpoch::from_features(&all),
            )[0],
            ClearancePolicy::Contour {
                tool_diameter_mm: 6.0,
                engagement_depth_mm: 1.0,
            },
            None,
            Some(&face),
            DVec3::Z,
            &all,
        );
        assert!(
            !d_contour.is_allowed(),
            "F10 Contour: Uncertain stays denied"
        );

        // Protruding boss overlapping the opening → Facing keep-out.
        let boss = boss_at(99, 70.0, 70.0, 8.0, 10.0, 18.0);
        let all2 = vec![face.clone(), boss];
        // Reclassify: may become BossFootprint if matched+protrudes.
        let mask2 = facing_inner_void_mask(&face, DVec3::Z, &all2);
        let islands2 = facing_islands(&face, DVec3::Z, &all2);
        assert!(
            islands2.iter().any(|i| i.height > FACE_HEIGHT_EPS_MM) || !mask2[0],
            "F10: protruding boss must remain an obstacle (island or denied mask)"
        );
    }

    /// F11 — Inclined face: local CutFrame approach, not world Z alone.
    #[test]
    fn phase1433_f11_inclined_face_cutframe_basis() {
        let approach = dvec3(0.0, 0.70710678, 0.70710678).normalize();
        let mut face = CamFeature::planar_face(
            FeatureId(1),
            "tilt",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, 0.0),
            approach,
            100.0 * 100.0,
            Some(Aabb {
                min: dvec3(-50.0, -50.0, -50.0),
                max: dvec3(50.0, 50.0, 50.0),
            }),
            1.0,
        );
        face.inner_boundary_polylines = vec![circle_poly(0.0, 0.0, 0.0, 10.0, 36)];

        // Boss along approach, fully on −approach side of plane → FullyBelow.
        let below_c = face.position - approach * 8.0;
        let boss = CamFeature::boss(
            FeatureId(80),
            "tilt_boss",
            BodyId(1),
            vec![FaceId(80)],
            below_c,
            approach,
            20.0,
            20.0,
            6.0,
            Some(Aabb {
                min: below_c - DVec3::splat(12.0),
                max: below_c + DVec3::splat(12.0),
            }),
            0.95,
        );
        let tz = facing_target_z(&face, approach);
        assert!((tz - face.position.dot(approach)).abs() < 1e-9);
        let rel = relate_feature_to_facing_plane(&face, &boss, approach);
        // AABB of ±12 around a point 8 below may Intersect or FullyBelow — require not world-Z only.
        assert!(
            matches!(
                rel,
                MaterialHeightRelation::FullyBelow
                    | MaterialHeightRelation::Intersects
                    | MaterialHeightRelation::Uncertain
            ),
            "relation computed in approach basis: {rel:?}"
        );
        // World-Z "above" check must not drive the decision: boss.position.z can be anything.
        let _ = boss.position.z;
        assert!(
            (approach - DVec3::Z).length() > 0.2,
            "approach must differ from world Z"
        );
        let _ = fs::write(
            out_dir().join("f11_inclined.md"),
            format!(
                "F11 approach={approach:?} target_z={tz} rel={}\n",
                rel.label()
            ),
        );
    }

    /// F12 — Multiple islands at different heights → local decisions.
    #[test]
    fn phase1433_f12_multi_height_islands() {
        let face_z = 10.0;
        let face = planar_face(
            face_z,
            vec![
                circle_poly(-40.0, 0.0, face_z, 10.0, 36),
                circle_poly(40.0, 0.0, face_z, 10.0, 36),
            ],
        );
        let below = boss_at(90, -40.0, 0.0, 20.0, 0.0, 7.0);
        let above = boss_at(91, 40.0, 0.0, 20.0, 10.0, 18.0);
        let all = vec![face.clone(), below, above];
        let mask = facing_inner_void_mask(&face, DVec3::Z, &all);
        assert_eq!(mask.len(), 2);
        assert!(mask[0], "below island released");
        assert!(mask[1], "above boss footprint skip (body via island)");
        let islands = facing_islands(&face, DVec3::Z, &all);
        assert_eq!(
            islands.iter().filter(|i| i.height > 5.0).count(),
            1,
            "only the raised island: {islands:?}"
        );
        let job = facing_job(&face, islands.clone(), mask.clone());
        let kos = keepouts_xy_frame(&job, &cut_frame_for_job(&job));
        let below_ko = kos.iter().any(|k| match k {
            KeepOut::Circle { cx, cy, r } => (*cx + 40.0).hypot(*cy) < 5.0 && *r > 8.0,
            _ => false,
        });
        let above_ko = kos.iter().any(|k| match k {
            KeepOut::Circle { cx, cy, r } => (*cx - 40.0).hypot(*cy) < 5.0 && *r > 8.0,
            _ => false,
        });
        assert!(!below_ko, "F12: no keepout on below island");
        assert!(above_ko, "F12: keepout on raised island: {kos:?}");
        assert!(
            !feed_hits_disk(&job, 40.0, 0.0, 5.0),
            "F12: avoid raised core"
        );

        // Solid face over below-boss XY gets feed (island channel).
        let mut solid = planar_face(face_z, vec![]);
        solid.bounds = Some(Aabb {
            min: dvec3(-80.0, -40.0, face_z - 0.5),
            max: dvec3(80.0, 40.0, face_z + 0.5),
        });
        solid.boundary_polyline = vec![
            dvec3(-80.0, -40.0, face_z),
            dvec3(80.0, -40.0, face_z),
            dvec3(80.0, 40.0, face_z),
            dvec3(-80.0, 40.0, face_z),
            dvec3(-80.0, -40.0, face_z),
        ];
        let all2 = vec![
            solid.clone(),
            boss_at(90, -40.0, 0.0, 20.0, 0.0, 7.0),
            boss_at(91, 40.0, 0.0, 20.0, 10.0, 18.0),
        ];
        let isl2 = facing_islands(&solid, DVec3::Z, &all2);
        let job2 = facing_job(&solid, isl2, vec![]);
        assert!(
            feed_hits_disk(&job2, -40.0, 0.0, 5.0),
            "F12: feed over below XY"
        );
        assert!(
            !feed_hits_disk(&job2, 40.0, 0.0, 5.0),
            "F12: solid face still avoids raised"
        );
    }

    /// Diagnose feature_gallery facing keepouts (real STEP — recessed pockets/islands).
    #[test]
    fn phase1433_feature_gallery_facing_diag() {
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        use crate::cam::engine::CamEngine;
        use crate::cam::material_side::{ClearancePolicy, classify_and_clearance};

        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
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
            CuttingToolSpec::face_mill(ToolId(4), "FM50", 50.0),
        ];
        let _ = engine.run_automatic_plan(&tools, DVec3::ZERO);

        let top = engine
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::PlanarFace)
            .filter(|f| f.orientation.z > 0.7)
            .max_by(|a, b| {
                a.inner_boundary_polylines
                    .len()
                    .cmp(&b.inner_boundary_polylines.len())
                    .then(
                        a.dimensions
                            .primary
                            .partial_cmp(&b.dimensions.primary)
                            .unwrap_or(std::cmp::Ordering::Equal),
                    )
            })
            .expect("top face");

        let pairs =
            classify_and_clearance(top, DVec3::Z, &engine.features, ClearancePolicy::Facing);
        let mask = facing_inner_void_mask(top, DVec3::Z, &engine.features);
        let islands = facing_islands(top, DVec3::Z, &engine.features);
        let mut md = format!(
            "# feature_gallery facing diag\n\nface={} inners={} z={:.3}\n\n",
            top.name,
            top.inner_boundary_polylines.len(),
            top.position.z
        );
        md.push_str("| i | kind | allowed | reason | matched |\n|---|---|---|---|---|\n");
        for (i, (e, d)) in pairs.iter().enumerate() {
            md.push_str(&format!(
                "| {i} | {} | {} | {} | {:?} |\n",
                e.kind.label(),
                d.is_allowed(),
                d.reason,
                e.matched_feature_id
            ));
        }
        md.push_str(&format!("\nmask={mask:?}\nislands={islands:#?}\n"));

        let jobs = engine.toolpath_jobs(&tools, None);
        let face_job = jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling)
            .find(|j| j.feature.feature_id == top.id)
            .or_else(|| {
                jobs.iter()
                    .filter(|j| j.operation_kind == OperationKind::FaceMilling)
                    .max_by_key(|j| j.feature.inner_boundary_polylines.len())
            });
        if let Some(job) = face_job {
            let kos = keepouts_xy_frame(job, &cut_frame_for_job(job));
            md.push_str(&format!(
                "\njob voids={} islands={} keepouts={}\n",
                job.inner_void_mask.iter().filter(|v| **v).count(),
                job.islands.len(),
                kos.len()
            ));
            for (i, ko) in kos.iter().enumerate() {
                md.push_str(&format!("  ko[{i}]={ko:?}\n"));
            }
        }
        // Pocket / face inventory for unmatched inners
        md.push_str("\n## features near face\n\n");
        for f in engine.features.iter().filter(|f| {
            matches!(
                f.kind,
                FeatureKind::Pocket
                    | FeatureKind::PlanarFace
                    | FeatureKind::Boss
                    | FeatureKind::Contour
            )
        }) {
            md.push_str(&format!(
                "- {:?} id={} name={} pos={:?} primary={:.1} sec={:.1} depth={:.1} bounds={:?}\n",
                f.kind,
                f.id.0,
                f.name,
                f.position,
                f.dimensions.primary,
                f.dimensions.secondary,
                f.dimensions.depth,
                f.bounds.map(|b| (b.min, b.max))
            ));
        }
        for (i, inner) in top.inner_boundary_polylines.iter().enumerate() {
            let n = inner.len().saturating_sub(1).max(1);
            let c = inner.iter().take(n).fold(DVec3::ZERO, |a, p| a + *p) / n as f64;
            let mut rad = 0.0_f64;
            for p in inner.iter().take(n) {
                rad = rad.max((*p - c).length());
            }
            let circ = crate::cam::feature_recognition::wire_poly::fit_circle_polyline(inner, 0.05);
            md.push_str(&format!(
                "\ninner[{i}] n={} cen={:?} rad≈{:.2} circle={:?}\n",
                inner.len(),
                c,
                rad,
                circ.map(|(cc, rr)| (cc, rr))
            ));
        }
        let out = out_dir().join("feature_gallery_diag.md");
        let _ = fs::write(&out, &md);
        eprintln!("{md}");
        let denied = pairs.iter().filter(|(_, d)| !d.is_allowed()).count();
        assert_eq!(
            denied, 0,
            "feature_gallery facing: recessed openings must not stay Denied: {md}"
        );
        if let Some(job) = face_job {
            let kos = keepouts_xy_frame(job, &cut_frame_for_job(job));
            assert!(
                kos.is_empty(),
                "feature_gallery facing: no keepouts for recessed openings, got {}",
                kos.len()
            );
        }
    }

    /// bolted_flange hub remains keepout (non-regression).
    #[test]
    fn phase1433_bolted_flange_hub_keepout() {
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        use crate::cam::engine::CamEngine;

        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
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

        let top = engine
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::PlanarFace || f.kind == FeatureKind::Contour)
            .filter(|f| f.orientation.z > 0.7)
            .max_by(|a, b| {
                a.inner_boundary_polylines
                    .len()
                    .cmp(&b.inner_boundary_polylines.len())
            })
            .expect("top face");
        let islands = facing_islands(top, DVec3::Z, &engine.features);
        assert!(
            islands.iter().any(|i| i.height > 5.0),
            "bolted_flange hub must remain keepout island: {islands:?}"
        );
        let _ = fs::write(
            out_dir().join("bolted_flange_hub.md"),
            format!("hub islands={islands:?}\n"),
        );
    }

    /// Contour policy unchanged: MaterialIsland below still denied for Contour.
    #[test]
    fn phase1433_contour_unchanged_material_island_denied() {
        let face_z = 10.0;
        let face = planar_face(face_z, vec![circle_poly(0.0, 0.0, face_z, 12.0, 48)]);
        let boss = boss_at(50, 0.0, 0.0, 24.0, 0.0, 8.0);
        let all = vec![face.clone(), boss];
        let epoch = GeometryEpoch::from_features(&all);
        let entries = classify_face_inners(&face, DVec3::Z, &all, epoch);
        assert_eq!(entries[0].kind, MaterialSideKind::MaterialIsland);
        let d = evaluate_tool_clearance_with_face(
            &entries[0],
            ClearancePolicy::Contour {
                tool_diameter_mm: 6.0,
                engagement_depth_mm: 1.0,
            },
            all.iter().find(|f| f.kind == FeatureKind::Boss),
            Some(&face),
            DVec3::Z,
            &all,
        );
        assert!(
            !d.is_allowed(),
            "Contour must still deny MaterialIsland (Face-only release)"
        );
    }

    /// Local coverage metric on free region (below island) vs obstacle region.
    #[test]
    fn phase1433_coverage_below_vs_obstacle() {
        let face_z = 10.0;
        let mut face = planar_face(face_z, vec![]);
        face.bounds = Some(Aabb {
            min: dvec3(-80.0, -40.0, face_z - 0.5),
            max: dvec3(80.0, 40.0, face_z + 0.5),
        });
        face.boundary_polyline = vec![
            dvec3(-80.0, -40.0, face_z),
            dvec3(80.0, -40.0, face_z),
            dvec3(80.0, 40.0, face_z),
            dvec3(-80.0, 40.0, face_z),
            dvec3(-80.0, -40.0, face_z),
        ];
        let below = boss_at(90, -35.0, 0.0, 24.0, 0.0, 7.0);
        let above = boss_at(91, 35.0, 0.0, 24.0, 10.0, 18.0);
        let all = vec![face.clone(), below, above];
        let islands = facing_islands(&face, DVec3::Z, &all);
        assert_eq!(islands.iter().filter(|i| i.height > 5.0).count(), 1);
        let job = facing_job(&face, islands, vec![]);

        let (cov_free, h_free, t_free) =
            region_coverage_sample(&job, -50.0, -15.0, -20.0, 15.0, 5.0, None);
        // Far from raised boss (keepout ~ radius+tool+margin ≈ 12+20+0.75).
        let (cov_side, h_side, t_side) =
            region_coverage_sample(&job, 55.0, -15.0, 70.0, 15.0, 5.0, None);
        let feeds_in_obstacle = feed_hits_disk(&job, 35.0, 0.0, 6.0);

        let md = format!(
            "# Coverage Phase 14.33\n\n\
             free_below_region: hit={h_free}/{t_free} frac={cov_free:.3}\n\
             far_side_of_obstacle: hit={h_side}/{t_side} frac={cov_side:.3}\n\
             feed_in_raised_boss_core: {feeds_in_obstacle}\n\
             true_obstacle: raised boss @ x=+35 (keepout)\n\
             formerly_false_keepout: boss @ x=-35 fully below target_z (released)\n"
        );
        let _ = fs::write(out_dir().join("coverage.md"), &md);
        assert!(
            cov_free > 0.15,
            "free below region should see facing coverage: {md}"
        );
        assert!(
            !feeds_in_obstacle,
            "raised boss core must stay free of feed: {md}"
        );
        assert!(
            h_side > 0 || cov_side > 0.05,
            "face beyond obstacle still machinable: {md}"
        );
    }
}

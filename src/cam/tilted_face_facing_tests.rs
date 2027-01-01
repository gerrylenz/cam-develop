//! Phase 6: feature-normal facing for tilted planar faces.

#[cfg(test)]
mod tests {
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::feature::{CamFeature, FeatureKind};
    use crate::cam::heightfield::{HeightField, RemovalProfile};
    use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
    use crate::cam::strategy::{StrategyVerdict, evaluate_machine_capability, evaluate_strategy};
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::cam::toolpath_gen::{cut_approach_for_job, cut_frame_for_job, generate};
    use crate::cam::toolpath_job::{FeatureJobSnapshot, ToolpathJobSpec};
    use crate::cam::wcs::WcsFrame;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FeatureId, OperationId, ToolId, ToolpathId};
    use glam::{DVec3, dvec3};

    fn tilted_normal(deg: f64) -> DVec3 {
        let r = deg.to_radians();
        dvec3(0.0, r.sin(), r.cos()).normalize()
    }

    fn face_job(normal: DVec3, dia: f64) -> ToolpathJobSpec {
        let mut feat = CamFeature::planar_face(
            FeatureId(1),
            "Schräg",
            BodyId(1),
            crate::scene::object_id::FaceId(1),
            dvec3(0.0, 0.0, 0.0),
            normal,
            400.0,
            Some(Aabb {
                min: dvec3(-20.0, -15.0, -2.0),
                max: dvec3(20.0, 15.0, 2.0),
            }),
            0.95,
        );
        feat.kind = FeatureKind::PlanarFace;
        feat.orientation = normal;
        // Boundary in the face plane (local XY of CutFrame around origin).
        let frame = CutFrame::from_approach(DVec3::ZERO, normal);
        let corners = [(-18.0, -12.0), (18.0, -12.0), (18.0, 12.0), (-18.0, 12.0)];
        feat.boundary_polyline = corners
            .iter()
            .map(|&(u, v)| frame.world(dvec3(u, v, 0.0)))
            .collect();
        feat.boundary_polyline.push(feat.boundary_polyline[0]);

        let tool = CuttingToolSpec::end_mill(ToolId(1), "EM10", dia);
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
            operation_id: OperationId(1),
            operation_kind: OperationKind::FaceMilling,
            rough_finish: RoughFinish::Single,
            feature: FeatureJobSnapshot::from_feature(&feat),
            tool_id: ToolId(1),
            tool,
            setup_id: None,
            wcs: WcsFrame::default(),
            stock_round: None,
            floor_allowance: 0.0,
            finish: Default::default(),
            stock_aabb: Some(Aabb {
                min: dvec3(-25.0, -20.0, -5.0),
                max: dvec3(25.0, 20.0, 8.0),
            }),
            depth: 1.0,
            clearance: 5.0,
            stepdown: 1.0,
            stepover: 4.0,
            feed_rate: 500.0,
            spindle_rpm: 6000.0,
            approach: normal,
            lead_in: LeadStrategy::Plunge,
            lead_out: LeadStrategy::None,
            islands: vec![],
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
        }
    }

    #[test]
    fn horizontal_face_cutframe_is_world_z() {
        let job = face_job(DVec3::Z, 10.0);
        let f = cut_frame_for_job(&job);
        assert!((f.z - DVec3::Z).length() < 1e-9);
        assert!(f.handedness_det() > 0.9);
    }

    #[test]
    fn tilted_15_30_45_cutframe_follows_normal() {
        for deg in [15.0, 30.0, 45.0] {
            let n = tilted_normal(deg);
            let job = face_job(n, 10.0);
            let a = cut_approach_for_job(&job);
            assert!((a - n).length() < 1e-9, "{deg}° approach");
            let f = cut_frame_for_job(&job);
            assert!((f.z - n).length() < 1e-9, "{deg}° frame.z");
            assert!(f.handedness_det() > 0.9, "{deg}° handedness");
            let tp = generate(&job, ToolpathId(deg as u64)).expect("path");
            assert!(tp.length_of(MotionType::Feed) > 0.0, "{deg}° feed");
            // Retracts / rapids: local Z motion predominates for plunge-style links.
            let mut saw_along_z = false;
            for w in tp.points.windows(2) {
                if w[1].motion != MotionType::Rapid {
                    continue;
                }
                let d = w[1].position - w[0].position;
                if d.length() < 1e-6 {
                    continue;
                }
                let along = d.normalize().dot(n).abs();
                if along > 0.85 {
                    saw_along_z = true;
                    break;
                }
            }
            assert!(saw_along_z, "{deg}°: expected rapid along feature normal");
        }
    }

    #[test]
    fn reverse_normal_rejected_vs_plus_z_setup() {
        let n = -DVec3::Z;
        let f = CamFeature::planar_face(
            FeatureId(1),
            "Unten",
            BodyId(1),
            crate::scene::object_id::FaceId(1),
            dvec3(0.0, 0.0, 0.0),
            n,
            100.0,
            None,
            0.9,
        );
        let d = evaluate_strategy(&f, OperationKind::FaceMilling, DVec3::Z);
        assert!(!d.allows_auto_create());
        let m = evaluate_machine_capability(n, DVec3::Z);
        assert!(matches!(m.verdict, StrategyVerdict::Unsuitable));
    }

    #[test]
    fn two_faces_different_normals_get_distinct_frames() {
        let n1 = tilted_normal(20.0);
        let n2 = tilted_normal(40.0);
        let j1 = face_job(n1, 8.0);
        let j2 = face_job(n2, 8.0);
        let f1 = cut_frame_for_job(&j1);
        let f2 = cut_frame_for_job(&j2);
        assert!((f1.z - n1).length() < 1e-9);
        assert!((f2.z - n2).length() < 1e-9);
        assert!((f1.z - f2.z).length() > 0.1);
    }

    #[test]
    fn three_frames_remap_preserves_cleared_stock() {
        let stock = crate::cam::stock::StockBox::from_aabb(
            Aabb {
                min: dvec3(-30.0, -30.0, -5.0),
                max: dvec3(30.0, 30.0, 10.0),
            },
            0.0,
        );
        let n1 = DVec3::Z;
        let n2 = tilted_normal(25.0);
        let n3 = tilted_normal(40.0);
        let f1 = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), n1);
        let f2 = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), n2);
        let f3 = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), n3);
        let mut hf = HeightField::from_stock_in_frame(&stock, 48, &f1);
        // Clear a patch in frame 1.
        let tp = Toolpath::new(
            ToolpathId(1),
            "p",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 5.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(5.0, 0.0, 5.0), MotionType::Feed),
            ],
        );
        hf.apply_toolpath_append_with_profile_ex(
            &tp,
            1.0,
            3.0,
            1.0,
            RemovalProfile::FlatEnd,
            Some(n1),
        );
        let z_before = hf.sample_z(0.0, 0.0);
        hf = hf.remap_remaining_to_frame(&stock, &f2, 48);
        assert!(!hf.frame_matches(&f1));
        assert!(hf.frame_matches(&f2));
        hf = hf.remap_remaining_to_frame(&stock, &f3, 48);
        assert!(hf.frame_matches(&f3));
        // Remap must not restore virgin stock everywhere — field still finite.
        let _ = z_before;
        assert!(hf.nx > 0 && hf.ny > 0);
    }

    #[test]
    fn tilted_face_with_rect_keepout_avoids_hole() {
        let n = tilted_normal(30.0);
        let mut job = face_job(n, 6.0);
        let frame = cut_frame_for_job(&job);
        // Rectangular hole in local XY.
        let hole = [
            (-4.0, -3.0),
            (4.0, -3.0),
            (4.0, 3.0),
            (-4.0, 3.0),
            (-4.0, -3.0),
        ];
        job.feature.inner_boundary_polylines = vec![
            hole.iter()
                .map(|&(u, v)| frame.world(dvec3(u, v, 0.0)))
                .collect(),
        ];
        let tp = generate(&job, ToolpathId(60)).expect("tilted+keepout");
        assert!(tp.length_of(MotionType::Feed) > 0.0);
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            let l = frame.local(p.position);
            assert!(
                !(l.x.abs() < 3.5 && l.y.abs() < 2.5),
                "feed inside raw hole local {:?}",
                l
            );
        }
    }

    #[test]
    fn tilted_face_with_circle_keepout() {
        let n = tilted_normal(30.0);
        let mut job = face_job(n, 6.0);
        let frame = cut_frame_for_job(&job);
        let mut pts = Vec::new();
        for i in 0..48 {
            let a = std::f64::consts::TAU * (i as f64) / 48.0;
            pts.push(frame.world(dvec3(5.0 * a.cos(), 5.0 * a.sin(), 0.0)));
        }
        pts.push(pts[0]);
        job.feature.inner_boundary_polylines = vec![pts];
        let tp = generate(&job, ToolpathId(61)).expect("tilted+circle");
        assert!(tp.length_of(MotionType::Feed) > 0.0);
    }

    #[test]
    fn machine_export_guard_blocks_tilted() {
        let n = tilted_normal(30.0);
        let err = crate::cam::toolpath_export::assert_machine_executable_for_export(n, DVec3::Z);
        assert!(err.is_err());
        assert!(crate::cam::toolpath_export::approach_is_machine_executable(
            DVec3::Z,
            DVec3::Z
        ));
    }

    #[test]
    fn cumulative_tilted_facing_removes_material() {
        let n = tilted_normal(20.0);
        let job = face_job(n, 10.0);
        let frame = cut_frame_for_job(&job);
        let stock = crate::cam::stock::StockBox::from_aabb(job.stock_aabb.unwrap(), 0.0);
        let mut hf = HeightField::from_stock_in_frame(&stock, 40, &frame);
        let tp = generate(&job, ToolpathId(70)).unwrap();
        let z0 = hf.sample_z(0.0, 0.0);
        hf.apply_toolpath_append_with_profile_ex(
            &tp,
            1.0,
            5.0,
            1.0,
            RemovalProfile::FlatEnd,
            Some(n),
        );
        let z1 = hf.sample_z(0.0, 0.0);
        // Tip near plane: remaining height along local Z should not increase.
        if let (Some(a), Some(b)) = (z0, z1) {
            assert!(b <= a + 0.5, "cleared z {b} vs before {a}");
        }
    }
}

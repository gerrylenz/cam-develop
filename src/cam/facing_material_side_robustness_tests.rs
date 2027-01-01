//! Phase 14.22 — B-Rep robustness matrix for facing material-side classification.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feature::{CamFeature, FeatureKind, HoleKind, HoleStep};
    use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath::MotionType;
    use crate::cam::toolpath_gen::keepout::keepouts_xy_frame;
    use crate::cam::toolpath_gen::{cut_frame_for_job, generate};
    use crate::cam::toolpath_job::{FeatureJobSnapshot, IslandObstacle, ToolpathJobSpec};
    use crate::cam::validation::{
        FacingInnerClass, classify_facing_inner, classify_facing_inners, facing_inner_void_mask,
        facing_islands,
    };
    use crate::cam::wcs::WcsFrame;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId, OperationId, ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::f64::consts::TAU;
    use std::fs;
    use std::path::PathBuf;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_22");
        for sub in [
            "audit",
            "geometry",
            "classification",
            "toolpath",
            "safe_z",
            "tests",
            "regression",
            "dist",
            "fixtures",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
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

    fn rect_poly(cx: f64, cy: f64, z: f64, hx: f64, hy: f64) -> Vec<DVec3> {
        vec![
            dvec3(cx - hx, cy - hy, z),
            dvec3(cx + hx, cy - hy, z),
            dvec3(cx + hx, cy + hy, z),
            dvec3(cx - hx, cy + hy, z),
            dvec3(cx - hx, cy - hy, z),
        ]
    }

    fn planar_face(id: u64, z: f64, normal: DVec3, inners: Vec<Vec<DVec3>>) -> CamFeature {
        let mut f = CamFeature::planar_face(
            FeatureId(id),
            format!("face{id}"),
            BodyId(1),
            FaceId(id),
            dvec3(0.0, 0.0, z),
            normal,
            100.0,
            Some(Aabb {
                min: dvec3(-60.0, -60.0, z - 0.5),
                max: dvec3(60.0, 60.0, z + 0.5),
            }),
            1.0,
        );
        f.inner_boundary_polylines = inners;
        f
    }

    fn hole(
        id: u64,
        cx: f64,
        cy: f64,
        cz: f64,
        dia: f64,
        axis: DVec3,
        kind: HoleKind,
    ) -> CamFeature {
        CamFeature::hole(
            FeatureId(id),
            format!("H{id}"),
            BodyId(1),
            FaceId(id),
            dvec3(cx, cy, cz),
            axis,
            dia,
            12.0,
            None,
            kind,
            0.95,
        )
    }

    fn boss(id: u64, cx: f64, cy: f64, dia: f64, height: f64, face_z: f64) -> CamFeature {
        CamFeature::boss(
            FeatureId(id),
            format!("B{id}"),
            BodyId(1),
            vec![FaceId(id)],
            dvec3(cx, cy, face_z + height * 0.5),
            DVec3::Z,
            dia,
            dia,
            height,
            Some(Aabb {
                min: dvec3(cx - dia * 0.5, cy - dia * 0.5, face_z),
                max: dvec3(cx + dia * 0.5, cy + dia * 0.5, face_z + height),
            }),
            0.95,
        )
    }

    fn pocket(id: u64, cx: f64, cy: f64, w: f64, d: f64, face_z: f64) -> CamFeature {
        CamFeature::pocket(
            FeatureId(id),
            format!("P{id}"),
            BodyId(1),
            FaceId(id),
            dvec3(cx, cy, face_z - d * 0.5),
            DVec3::Z,
            w,
            w,
            d,
            Some(Aabb {
                min: dvec3(cx - w * 0.5, cy - w * 0.5, face_z - d),
                max: dvec3(cx + w * 0.5, cy + w * 0.5, face_z),
            }),
            0.9,
        )
    }

    fn append_row(md: &mut String, name: &str, class: FacingInnerClass, note: &str) {
        md.push_str(&format!(
            "| {name} | {} | {} | {} | {note} |\n",
            class.label(),
            class.is_void(),
            class.requires_keepout()
        ));
    }

    fn facing_job(
        feat: &CamFeature,
        islands: Vec<IslandObstacle>,
        void_mask: Vec<bool>,
        dia: f64,
    ) -> ToolpathJobSpec {
        let tool = {
            let mut t = CuttingToolSpec::end_mill(ToolId(1), "EM8", dia);
            t.flute_length = 40.0;
            t.overall_length = 80.0;
            t
        };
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
            feature: FeatureJobSnapshot::from_feature(feat),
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
            approach: feat.orientation.normalize_or_zero(),
            lead_in: LeadStrategy::Plunge,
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

    fn count_safe_z(tp: &crate::cam::toolpath::Toolpath, face_z: f64, clear: f64) -> usize {
        let thresh = face_z + clear * 0.5;
        let mut n = 0usize;
        let mut prev_feed = false;
        for p in &tp.points {
            match p.motion {
                MotionType::Feed => prev_feed = true,
                MotionType::Rapid => {
                    if prev_feed && p.position.z >= thresh {
                        n += 1;
                    }
                    prev_feed = false;
                }
            }
        }
        n
    }

    #[test]
    fn hole_void_matrix() {
        let dir = out_dir();
        let mut md = String::from(
            "# Hole / void classification matrix\n\n\
             | Case | class | void | keepout | note |\n|---|---|---|---|---|\n",
        );

        // 1. Single through
        let f = planar_face(
            1,
            10.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 5.0, 32)],
        );
        let h = hole(10, 0.0, 0.0, 5.0, 10.0, DVec3::Z, HoleKind::Through);
        let c = classify_facing_inner(&f.inner_boundary_polylines[0], &f, DVec3::Z, &[h]);
        assert_eq!(c, FacingInnerClass::VoidThroughHole);
        append_row(&mut md, "single_through", c, "ok");

        // 2. Multiple through
        let mut inners = Vec::new();
        let mut holes = Vec::new();
        for i in 0..5 {
            let a = TAU * (i as f64) / 5.0;
            let cx = 20.0 * a.cos();
            let cy = 20.0 * a.sin();
            inners.push(circle_poly(cx, cy, 10.0, 3.0, 24));
            holes.push(hole(
                20 + i as u64,
                cx,
                cy,
                5.0,
                6.0,
                DVec3::Z,
                HoleKind::Through,
            ));
        }
        let f2 = planar_face(2, 10.0, DVec3::Z, inners);
        let cs = classify_facing_inners(&f2, DVec3::Z, &holes);
        assert!(cs.iter().all(|x| *x == FacingInnerClass::VoidThroughHole));
        append_row(&mut md, "multi_through_5", cs[0], "all void");

        // 3. Blind
        let fb = planar_face(
            3,
            10.0,
            DVec3::Z,
            vec![circle_poly(5.0, 0.0, 10.0, 4.0, 28)],
        );
        let hb = hole(30, 5.0, 0.0, 6.0, 8.0, DVec3::Z, HoleKind::Blind);
        let cb = classify_facing_inner(&fb.inner_boundary_polylines[0], &fb, DVec3::Z, &[hb]);
        assert_eq!(cb, FacingInnerClass::VoidBlindHole);
        append_row(&mut md, "blind", cb, "ok");

        // 4. Stepped / counterbore — match larger step diameter
        let mut hs = hole(40, 0.0, 0.0, 5.0, 6.0, DVec3::Z, HoleKind::Through);
        hs.hole_steps = vec![
            HoleStep {
                diameter: 12.0,
                depth: 3.0,
            },
            HoleStep {
                diameter: 6.0,
                depth: 10.0,
            },
        ];
        let fs = planar_face(
            4,
            10.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 6.0, 32)],
        );
        let cs_step = classify_facing_inner(&fs.inner_boundary_polylines[0], &fs, DVec3::Z, &[hs]);
        assert!(
            cs_step.is_void(),
            "counterbore mouth must match hole_steps: got {}",
            cs_step.label()
        );
        append_row(&mut md, "stepped_counterbore", cs_step, "via hole_steps");

        // 5. Different diameters
        let fd = planar_face(
            5,
            10.0,
            DVec3::Z,
            vec![
                circle_poly(-15.0, 0.0, 10.0, 2.0, 20),
                circle_poly(15.0, 0.0, 10.0, 8.0, 36),
            ],
        );
        let hd = vec![
            hole(50, -15.0, 0.0, 5.0, 4.0, DVec3::Z, HoleKind::Through),
            hole(51, 15.0, 0.0, 5.0, 16.0, DVec3::Z, HoleKind::Through),
        ];
        let cd = classify_facing_inners(&fd, DVec3::Z, &hd);
        assert_eq!(cd[0], FacingInnerClass::VoidThroughHole);
        assert_eq!(cd[1], FacingInnerClass::VoidThroughHole);
        append_row(&mut md, "diff_diameters", cd[0], "both void");

        // 6. Conical — no dedicated FR type; axis-parallel hole with primary dia → void or Uncertain
        let fc = planar_face(
            6,
            10.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 5.0, 32)],
        );
        let mut hc = hole(60, 0.0, 0.0, 5.0, 10.0, DVec3::Z, HoleKind::Through);
        hc.taper_angle_deg = Some(5.0);
        let cc = classify_facing_inner(&fc.inner_boundary_polylines[0], &fc, DVec3::Z, &[hc]);
        assert!(cc.is_void() || matches!(cc, FacingInnerClass::Uncertain));
        append_row(
            &mut md,
            "conical_proxy",
            cc,
            "primary-dia match or Uncertain",
        );

        // 7. Concentric holes — two radii, two hole features
        let fcon = planar_face(
            7,
            10.0,
            DVec3::Z,
            vec![
                circle_poly(0.0, 0.0, 10.0, 4.0, 28),
                circle_poly(0.0, 0.0, 10.0, 10.0, 40),
            ],
        );
        let hcon = vec![
            hole(70, 0.0, 0.0, 5.0, 8.0, DVec3::Z, HoleKind::Through),
            hole(71, 0.0, 0.0, 5.0, 20.0, DVec3::Z, HoleKind::Through),
        ];
        let ccon = classify_facing_inners(&fcon, DVec3::Z, &hcon);
        assert!(ccon.iter().all(|c| c.is_void()));
        append_row(&mut md, "concentric_two", ccon[0], "both void");

        // 8. Eccentric
        let fe = planar_face(
            8,
            10.0,
            DVec3::Z,
            vec![circle_poly(12.0, -8.0, 10.0, 3.5, 24)],
        );
        let he = hole(80, 12.0, -8.0, 5.0, 7.0, DVec3::Z, HoleKind::Through);
        let ce = classify_facing_inner(&fe.inner_boundary_polylines[0], &fe, DVec3::Z, &[he]);
        assert_eq!(ce, FacingInnerClass::VoidThroughHole);
        append_row(&mut md, "eccentric", ce, "ok");

        // 9. Closely spaced
        let fcl = planar_face(
            9,
            10.0,
            DVec3::Z,
            vec![
                circle_poly(-4.0, 0.0, 10.0, 2.5, 20),
                circle_poly(4.0, 0.0, 10.0, 2.5, 20),
            ],
        );
        let hcl = vec![
            hole(90, -4.0, 0.0, 5.0, 5.0, DVec3::Z, HoleKind::Through),
            hole(91, 4.0, 0.0, 5.0, 5.0, DVec3::Z, HoleKind::Through),
        ];
        let ccl = classify_facing_inners(&fcl, DVec3::Z, &hcl);
        assert_eq!(ccl.len(), 2);
        assert!(ccl.iter().all(|c| c.is_void()));
        append_row(&mut md, "close_pair", ccl[0], "both void, no merge");

        // 10. Overlapping / intersecting inners — still classify independently
        let fov = planar_face(
            10,
            10.0,
            DVec3::Z,
            vec![
                circle_poly(-2.0, 0.0, 10.0, 5.0, 28),
                circle_poly(2.0, 0.0, 10.0, 5.0, 28),
            ],
        );
        let hov = vec![
            hole(100, -2.0, 0.0, 5.0, 10.0, DVec3::Z, HoleKind::Through),
            hole(101, 2.0, 0.0, 5.0, 10.0, DVec3::Z, HoleKind::Through),
        ];
        let cov = classify_facing_inners(&fov, DVec3::Z, &hov);
        assert!(cov.iter().all(|c| c.is_void()));
        append_row(&mut md, "overlapping_inners", cov[0], "independent match");

        // 11. Opposite entry/exit axis — hole axis anti-parallel still ok (abs dot)
        let fop = planar_face(
            11,
            10.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 4.0, 24)],
        );
        let hop = hole(110, 0.0, 0.0, 5.0, 8.0, -DVec3::Z, HoleKind::Through);
        let cop = classify_facing_inner(&fop.inner_boundary_polylines[0], &fop, DVec3::Z, &[hop]);
        assert_eq!(cop, FacingInnerClass::VoidThroughHole);
        append_row(&mut md, "anti_parallel_axis", cop, "abs(dot)≥0.75");

        // 12. Hole on boss top — boss face + hole
        let boss_top = planar_face(
            12,
            22.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 22.0, 6.0, 28)],
        );
        let b12 = boss(120, 0.0, 0.0, 30.0, 12.0, 10.0);
        let h12 = hole(121, 0.0, 0.0, 16.0, 12.0, DVec3::Z, HoleKind::Through);
        let c12 = classify_facing_inner(
            &boss_top.inner_boundary_polylines[0],
            &boss_top,
            DVec3::Z,
            &[b12, h12],
        );
        assert!(
            c12.is_void(),
            "hole on boss top must be void, got {}",
            c12.label()
        );
        append_row(&mut md, "hole_on_boss_top", c12, "void not MaterialIsland");

        let _ = fs::write(dir.join("classification/holes.md"), &md);
    }

    #[test]
    fn boss_island_matrix() {
        let dir = out_dir();
        let mut md =
            String::from("# Boss / island matrix\n\n| Case | result | note |\n|---|---|---|\n");

        // 1. Single cylindrical boss
        let f1 = planar_face(
            1,
            10.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 15.0, 40)],
        );
        let b1 = boss(10, 0.0, 0.0, 30.0, 12.0, 10.0);
        let c1 = classify_facing_inner(
            &f1.inner_boundary_polylines[0],
            &f1,
            DVec3::Z,
            &[b1.clone()],
        );
        assert_eq!(c1, FacingInnerClass::BossFootprint);
        let isl1 = facing_islands(&f1, DVec3::Z, &[b1]);
        assert!(isl1.iter().any(|i| i.height > 5.0));
        md.push_str("| single_boss | BossFootprint + raised island | ok |\n");

        // 2. Multiple bosses
        let f2 = planar_face(
            2,
            10.0,
            DVec3::Z,
            vec![
                circle_poly(-25.0, 0.0, 10.0, 8.0, 28),
                circle_poly(25.0, 0.0, 10.0, 8.0, 28),
            ],
        );
        let b2 = vec![
            boss(20, -25.0, 0.0, 16.0, 8.0, 10.0),
            boss(21, 25.0, 0.0, 16.0, 10.0, 10.0),
        ];
        let c2 = classify_facing_inners(&f2, DVec3::Z, &b2);
        assert!(c2.iter().all(|c| *c == FacingInnerClass::BossFootprint));
        let isl2 = facing_islands(&f2, DVec3::Z, &b2);
        assert_eq!(isl2.iter().filter(|i| i.height > 5.0).count(), 2);
        md.push_str("| multi_boss | 2 footprints + 2 islands | ok |\n");

        // 3. Boss with central hole
        let f3 = planar_face(
            3,
            10.0,
            DVec3::Z,
            vec![
                circle_poly(0.0, 0.0, 10.0, 20.0, 48),
                circle_poly(0.0, 0.0, 10.0, 5.0, 28),
            ],
        );
        let b3 = boss(30, 0.0, 0.0, 40.0, 12.0, 10.0);
        let h3 = hole(31, 0.0, 0.0, 5.0, 10.0, DVec3::Z, HoleKind::Through);
        let c3 = classify_facing_inners(&f3, DVec3::Z, &[b3.clone(), h3.clone()]);
        assert_eq!(c3[0], FacingInnerClass::BossFootprint);
        assert!(c3[1].is_void() && !matches!(c3[1], FacingInnerClass::BossFootprint));
        let isl3 = facing_islands(&f3, DVec3::Z, &[b3, h3]);
        assert!(isl3.iter().any(|i| i.height > 5.0));
        assert!(
            !isl3
                .iter()
                .any(|i| i.height < 0.5 && (i.radius - 5.0).abs() < 0.5),
            "hole mouth must not become height-0 island when Hole FR present: {isl3:?}"
        );
        md.push_str("| boss_central_hole | foot+void; island kept | ok |\n");

        // 4. Boss with surrounding holes
        let mut inners4 = vec![circle_poly(0.0, 0.0, 10.0, 18.0, 40)];
        let mut feats4 = vec![boss(40, 0.0, 0.0, 36.0, 10.0, 10.0)];
        for i in 0..4 {
            let a = TAU * (i as f64) / 4.0;
            let cx = 35.0 * a.cos();
            let cy = 35.0 * a.sin();
            inners4.push(circle_poly(cx, cy, 10.0, 3.0, 20));
            feats4.push(hole(
                41 + i as u64,
                cx,
                cy,
                5.0,
                6.0,
                DVec3::Z,
                HoleKind::Through,
            ));
        }
        let f4 = planar_face(4, 10.0, DVec3::Z, inners4);
        let c4 = classify_facing_inners(&f4, DVec3::Z, &feats4);
        assert_eq!(c4[0], FacingInnerClass::BossFootprint);
        assert!(c4[1..].iter().all(|c| c.is_void()));
        md.push_str("| boss_surrounding_holes | 1 foot + 4 voids | ok |\n");

        // 5–6. Concentric / eccentric bosses
        let f5 = planar_face(
            5,
            10.0,
            DVec3::Z,
            vec![circle_poly(8.0, 0.0, 10.0, 10.0, 32)],
        );
        let b5 = boss(50, 8.0, 0.0, 20.0, 7.0, 10.0);
        assert_eq!(
            classify_facing_inner(&f5.inner_boundary_polylines[0], &f5, DVec3::Z, &[b5]),
            FacingInnerClass::BossFootprint
        );
        md.push_str("| eccentric_boss | BossFootprint | ok |\n");

        // 7. Different heights — both raised islands
        let f7 = planar_face(
            7,
            10.0,
            DVec3::Z,
            vec![
                circle_poly(-20.0, 0.0, 10.0, 6.0, 24),
                circle_poly(20.0, 0.0, 10.0, 6.0, 24),
            ],
        );
        let b7 = vec![
            boss(70, -20.0, 0.0, 12.0, 4.0, 10.0),
            boss(71, 20.0, 0.0, 12.0, 20.0, 10.0),
        ];
        let isl7 = facing_islands(&f7, DVec3::Z, &b7);
        assert!(isl7.iter().any(|i| (i.height - 4.0).abs() < 1.0));
        assert!(isl7.iter().any(|i| i.height > 15.0));
        md.push_str("| different_heights | both islands | ok |\n");

        // 8. Draft walls flag — still BossFootprint if radius matches (no optimistic void)
        let mut b8 = boss(80, 0.0, 0.0, 24.0, 10.0, 10.0);
        b8.has_draft_walls = true;
        b8.taper_angle_deg = Some(3.0);
        let f8 = planar_face(
            8,
            10.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 12.0, 32)],
        );
        let c8 = classify_facing_inner(&f8.inner_boundary_polylines[0], &f8, DVec3::Z, &[b8]);
        assert_eq!(c8, FacingInnerClass::BossFootprint);
        md.push_str("| drafted_boss | BossFootprint | no void promotion |\n");

        // 9. Non-cylindrical boss footprint (rect) → Uncertain fail-closed (not void)
        let f9 = planar_face(
            9,
            10.0,
            DVec3::Z,
            vec![rect_poly(0.0, 0.0, 10.0, 12.0, 8.0)],
        );
        let b9 = boss(90, 0.0, 0.0, 24.0, 10.0, 10.0);
        let c9 = classify_facing_inner(
            &f9.inner_boundary_polylines[0],
            &f9,
            DVec3::Z,
            &[b9.clone()],
        );
        assert_eq!(c9, FacingInnerClass::Uncertain);
        assert!(c9.requires_keepout());
        // Boss still appears as island from FeatureKind::Boss
        let isl9 = facing_islands(&f9, DVec3::Z, &[b9]);
        assert!(isl9.iter().any(|i| i.height > 5.0));
        md.push_str("| noncyl_footprint | Uncertain + boss island | fail-closed |\n");

        // 10–11. Free island / island with void — Uncertain circle without FR → keepout
        let f10 = planar_face(
            10,
            10.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 7.0, 28)],
        );
        let c10 = classify_facing_inner(&f10.inner_boundary_polylines[0], &f10, DVec3::Z, &[]);
        assert_eq!(c10, FacingInnerClass::Uncertain);
        assert!(!c10.is_void() || c10.requires_keepout());
        md.push_str("| free_island_no_fr | Uncertain | fail-closed |\n");

        // 12. Nested material+void: boss foot + hole
        md.push_str("| nested_boss_void | covered in boss_central_hole | ok |\n");

        let _ = fs::write(dir.join("classification/bosses.md"), &md);
    }

    #[test]
    fn orientation_topology_uncertain() {
        let dir = out_dir();
        let mut md = String::from(
            "# Orientation / topology / uncertain\n\n| Case | class | note |\n|---|---|---|\n",
        );

        // Reversed face normal — approach +Z, face −Z → still match holes with approach
        let f_rev = planar_face(
            1,
            10.0,
            -DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 4.0, 24)],
        );
        let h_rev = hole(10, 0.0, 0.0, 5.0, 8.0, DVec3::Z, HoleKind::Through);
        let c_rev = classify_facing_inner(
            &f_rev.inner_boundary_polylines[0],
            &f_rev,
            DVec3::Z, // tool approach
            &[h_rev],
        );
        assert_eq!(c_rev, FacingInnerClass::VoidThroughHole);
        md.push_str(&format!(
            "| reversed_face_normal | {} | approach governs |\n",
            c_rev.label()
        ));

        // Inclined approach — circle in face plane; hole centre on the same axis
        // (world-Z offset alone is not coaxial with a tilted approach).
        let approach = dvec3(0.0, 0.342, 0.940).normalize(); // ~20°
        let mut x_axis = approach.cross(DVec3::X);
        if x_axis.length_squared() < 1e-12 {
            x_axis = approach.cross(DVec3::Y);
        }
        x_axis = x_axis.normalize_or_zero();
        let y_axis = approach.cross(x_axis).normalize_or_zero();
        let center = dvec3(0.0, 0.0, 10.0);
        let mut tilt_circle = Vec::with_capacity(25);
        for i in 0..24 {
            let a = TAU * (i as f64) / 24.0;
            tilt_circle.push(center + x_axis * (4.0 * a.cos()) + y_axis * (4.0 * a.sin()));
        }
        tilt_circle.push(tilt_circle[0]);
        let mut f_tilt = planar_face(2, 10.0, approach, vec![tilt_circle]);
        f_tilt.position = center;
        let hole_pos = center - approach * 5.0;
        let h_tilt = hole(
            20,
            hole_pos.x,
            hole_pos.y,
            hole_pos.z,
            8.0,
            approach,
            HoleKind::Through,
        );
        let c_tilt = classify_facing_inner(
            &f_tilt.inner_boundary_polylines[0],
            &f_tilt,
            approach,
            &[h_tilt],
        );
        assert_eq!(c_tilt, FacingInnerClass::VoidThroughHole);
        md.push_str(&format!(
            "| inclined_planar | {} | coaxial on approach |\n",
            c_tilt.label()
        ));

        // Hole axis orthogonal to approach → Uncertain (not void)
        let f_orth = planar_face(
            3,
            10.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 4.0, 24)],
        );
        let h_orth = hole(30, 0.0, 0.0, 5.0, 8.0, DVec3::X, HoleKind::Through);
        let c_orth = classify_facing_inner(
            &f_orth.inner_boundary_polylines[0],
            &f_orth,
            DVec3::Z,
            &[h_orth],
        );
        assert_eq!(c_orth, FacingInnerClass::Uncertain);
        md.push_str("| orthogonal_hole_axis | Uncertain | no optimistic void |\n");

        // Near-identical radii — correct assignment by centre
        let f_nr = planar_face(
            4,
            10.0,
            DVec3::Z,
            vec![
                circle_poly(-10.0, 0.0, 10.0, 5.0, 28),
                circle_poly(10.0, 0.0, 10.0, 5.05, 28),
            ],
        );
        let h_nr = vec![
            hole(40, -10.0, 0.0, 5.0, 10.0, DVec3::Z, HoleKind::Through),
            hole(41, 10.0, 0.0, 5.0, 10.1, DVec3::Z, HoleKind::Blind),
        ];
        let c_nr = classify_facing_inners(&f_nr, DVec3::Z, &h_nr);
        assert_eq!(c_nr[0], FacingInnerClass::VoidThroughHole);
        assert_eq!(c_nr[1], FacingInnerClass::VoidBlindHole);
        md.push_str("| near_identical_radii | Through+Blind | centre disambiguates |\n");

        // Very small hole
        let f_sm = planar_face(
            5,
            10.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 0.6, 16)],
        );
        let h_sm = hole(50, 0.0, 0.0, 5.0, 1.2, DVec3::Z, HoleKind::Through);
        let c_sm =
            classify_facing_inner(&f_sm.inner_boundary_polylines[0], &f_sm, DVec3::Z, &[h_sm]);
        assert!(c_sm.is_void() || matches!(c_sm, FacingInnerClass::Uncertain));
        md.push_str(&format!(
            "| tiny_hole | {} | void or Uncertain |\n",
            c_sm.label()
        ));

        // Missing FR → Uncertain
        let f_miss = planar_face(
            6,
            10.0,
            DVec3::Z,
            vec![circle_poly(3.0, 4.0, 10.0, 3.0, 20)],
        );
        let c_miss =
            classify_facing_inner(&f_miss.inner_boundary_polylines[0], &f_miss, DVec3::Z, &[]);
        assert_eq!(c_miss, FacingInnerClass::Uncertain);
        assert!(c_miss.requires_keepout());
        md.push_str("| missing_fr | Uncertain | fail-closed |\n");

        // Contradictory: circle matches neither (wrong radius) → Uncertain
        let f_bad = planar_face(
            7,
            10.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 9.0, 32)],
        );
        let h_bad = hole(70, 0.0, 0.0, 5.0, 4.0, DVec3::Z, HoleKind::Through);
        let c_bad = classify_facing_inner(
            &f_bad.inner_boundary_polylines[0],
            &f_bad,
            DVec3::Z,
            &[h_bad],
        );
        assert_eq!(c_bad, FacingInnerClass::Uncertain);
        md.push_str("| radius_mismatch | Uncertain | no forced void |\n");

        // Pocket depression → VoidPocket
        let f_pk = planar_face(
            8,
            10.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 12.0, 36)],
        );
        let p_pk = pocket(80, 0.0, 0.0, 24.0, 6.0, 10.0);
        let c_pk =
            classify_facing_inner(&f_pk.inner_boundary_polylines[0], &f_pk, DVec3::Z, &[p_pk]);
        assert_eq!(c_pk, FacingInnerClass::VoidPocket);
        md.push_str("| pocket_depression | VoidPocket | ok |\n");

        // Degenerate inner (<3 pts)
        let f_deg = planar_face(9, 10.0, DVec3::Z, vec![vec![dvec3(0.0, 0.0, 10.0)]]);
        let c_deg =
            classify_facing_inner(&f_deg.inner_boundary_polylines[0], &f_deg, DVec3::Z, &[]);
        assert_eq!(c_deg, FacingInnerClass::Uncertain);
        md.push_str("| degenerate_inner | Uncertain | ok |\n");

        // Zero approach → Uncertain
        let f_za = planar_face(
            10,
            10.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 4.0, 20)],
        );
        let c_za =
            classify_facing_inner(&f_za.inner_boundary_polylines[0], &f_za, DVec3::ZERO, &[]);
        assert_eq!(c_za, FacingInnerClass::Uncertain);
        md.push_str("| zero_approach | Uncertain | ok |\n");

        let _ = fs::write(dir.join("classification/orientation_uncertain.md"), &md);
    }

    #[test]
    fn face_milling_keepouts_and_strategy_split() {
        let dir = out_dir();
        // Synthetic face: hub + 4 holes
        let mut inners = vec![circle_poly(0.0, 0.0, 10.0, 15.0, 40)];
        let mut feats = vec![boss(1, 0.0, 0.0, 30.0, 12.0, 10.0)];
        for i in 0..4 {
            let a = TAU * (i as f64) / 4.0;
            let cx = 35.0 * a.cos();
            let cy = 35.0 * a.sin();
            inners.push(circle_poly(cx, cy, 10.0, 4.0, 24));
            feats.push(hole(
                10 + i as u64,
                cx,
                cy,
                5.0,
                8.0,
                DVec3::Z,
                HoleKind::Through,
            ));
        }
        let face = planar_face(100, 10.0, DVec3::Z, inners);
        let classes = classify_facing_inners(&face, DVec3::Z, &feats);
        assert_eq!(classes[0], FacingInnerClass::BossFootprint);
        assert!(classes[1..].iter().all(|c| c.is_void()));

        let islands = facing_islands(&face, DVec3::Z, &feats);
        let mask = facing_inner_void_mask(&face, DVec3::Z, &feats);
        assert!(mask.iter().all(|v| *v));
        assert!(islands.iter().any(|i| i.height > 5.0));

        let job = facing_job(&face, islands.clone(), mask.clone(), 8.0);
        let frame = cut_frame_for_job(&job);
        let kos = keepouts_xy_frame(&job, &frame);
        assert_eq!(
            kos.len(),
            1,
            "only hub keep-out expected, got {}",
            kos.len()
        );

        let tp = generate(&job, ToolpathId(1422)).expect("facing path");
        assert!(tp.length_of(MotionType::Feed) > 0.0);
        let hub = islands
            .iter()
            .max_by(|a, b| a.height.partial_cmp(&b.height).unwrap())
            .unwrap();
        let keep = hub.radius + 4.0 + 0.5;
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            let d = ((p.position.x - hub.center_world.x).powi(2)
                + (p.position.y - hub.center_world.y).powi(2))
            .sqrt();
            assert!(d + 1e-6 >= keep, "feed inside hub");
        }
        let n_retract = count_safe_z(&tp, 10.0, 5.0);

        // Contour job: empty void mask → hole mouths still keep-outs (fail-closed)
        let mut contour = job.clone();
        contour.operation_kind = OperationKind::ContourMilling;
        contour.inner_void_mask = vec![];
        let kos_c = keepouts_xy_frame(&contour, &frame);
        assert!(
            kos_c.len() > kos.len(),
            "Contour without void mask must keep hole keep-outs: face={} contour={}",
            kos.len(),
            kos_c.len()
        );

        let mut report = String::from("# Face-milling integration\n\n");
        report.push_str(&format!(
            "classes={:?}\nislands={}\nvoid_mask_true={}\nkeepouts_face={}\nkeepouts_contour={}\n\
             feed_len={:.1}\nrapids={}\nsafe_z≈{}\n",
            classes.iter().map(|c| c.label()).collect::<Vec<_>>(),
            islands.len(),
            mask.iter().filter(|v| **v).count(),
            kos.len(),
            kos_c.len(),
            tp.length_of(MotionType::Feed),
            tp.points
                .iter()
                .filter(|p| p.motion == MotionType::Rapid)
                .count(),
            n_retract,
        ));
        let _ = fs::write(dir.join("toolpath/face_milling_split.md"), &report);
        let _ = fs::write(
            dir.join("safe_z/face_hub_holes.md"),
            format!("safe_z≈{n_retract}\nhub_keepout=1\nhole_keepouts_face=0\n"),
        );
        let _ = fs::write(
            dir.join("tests/strategy_split.md"),
            "FaceMilling: void_mask skips holes\nContour: empty mask → fail-closed hole keep-outs\n",
        );
    }

    #[test]
    fn bolted_flange_and_step_gallery() {
        let dir = out_dir();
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
        engine.validate_all(&tools, None, doc.bounding_box.as_ref());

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
            .expect("top");
        let classes = classify_facing_inners(top, DVec3::Z, &engine.features);
        let n_void = classes.iter().filter(|c| c.is_void()).count();
        let n_unc = classes
            .iter()
            .filter(|c| matches!(c, FacingInnerClass::Uncertain))
            .count();
        assert!(n_void >= 6, "bolted_flange void regression: {n_void}");
        assert!(
            classes
                .iter()
                .any(|c| matches!(c, FacingInnerClass::BossFootprint)),
            "boss footprint required"
        );
        let jobs = engine.toolpath_jobs(&tools, None);
        let face_job = jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling && j.approach.z > 0.5)
            .find(|j| !j.inner_void_mask.is_empty() || !j.islands.is_empty())
            .expect("facing");
        assert!(
            face_job.islands.iter().any(|i| i.height > 5.0),
            "hub island"
        );
        assert!(face_job.inner_void_mask.iter().filter(|v| **v).count() >= 6);
        // Phase 14.25: Contour may carry a geometrically gated void mask (not FaceMilling’s).
        // Hub island keep-out must remain; FaceMilling mask stays authoritative for facing.
        for j in jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::ContourMilling)
        {
            if j.feature.inner_boundary_polylines.is_empty() {
                continue;
            }
            assert_eq!(
                j.inner_void_mask.len(),
                j.feature.inner_boundary_polylines.len(),
                "Contour void mask must be parallel to inners"
            );
            let kos_c = keepouts_xy_frame(j, &cut_frame_for_job(j));
            assert!(
                !kos_c.is_empty() || j.islands.is_empty(),
                "Contour with islands must keep hub keep-out"
            );
        }
        let frame = cut_frame_for_job(face_job);
        let kos = keepouts_xy_frame(face_job, &frame);
        let tp = generate(face_job, ToolpathId(14225)).expect("tp");
        let mut md = String::from("# bolted_flange regression 14.22\n\n");
        md.push_str(&format!(
            "inners={} voids={} uncertain={} islands={} keepouts={} feed={:.1} rapids={}\n",
            top.inner_boundary_polylines.len(),
            n_void,
            n_unc,
            face_job.islands.len(),
            kos.len(),
            tp.length_of(MotionType::Feed),
            tp.points
                .iter()
                .filter(|p| p.motion == MotionType::Rapid)
                .count(),
        ));
        for (i, c) in classes.iter().enumerate() {
            md.push_str(&format!("- inner[{i}] {}\n", c.label()));
        }
        let _ = fs::write(dir.join("classification/bolted_flange.md"), &md);
        let _ = fs::write(
            dir.join("toolpath/bolted_flange.md"),
            format!(
                "keepouts={} feed={:.1}\n",
                kos.len(),
                tp.length_of(MotionType::Feed)
            ),
        );

        // Optional gallery / box / phase9 if present — document classification counts
        let mut gallery = String::from(
            "# STEP gallery classification snapshot\n\n| Fixture | Result |\n|---|---|\n",
        );
        for rel in [
            "testdata/box.step",
            "testdata/feature_gallery.step",
            "testdata/phase9/multi_orient.step",
            "testdata/phase9/inner_tilt_20.step",
        ] {
            let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(rel);
            if !p.exists() {
                gallery.push_str(&format!("| {rel} | missing |\n"));
                continue;
            }
            let (mut d, _) = StepImporter::new(OcctKernel::new())
                .import(&p, 0.3)
                .expect("import");
            let mut eng = CamEngine::new();
            if eng.run_recognition(&mut d).is_err() {
                gallery.push_str(&format!("| {rel} | recognize_failed |\n"));
                continue;
            }
            let mut n_v = 0usize;
            let mut n_u = 0usize;
            let mut n_faces = 0usize;
            for f in eng.features.iter().filter(|f| {
                matches!(f.kind, FeatureKind::PlanarFace) && !f.inner_boundary_polylines.is_empty()
            }) {
                n_faces += 1;
                let ap = if f.orientation.length_squared() > 1e-12 {
                    f.orientation.normalize_or_zero()
                } else {
                    DVec3::Z
                };
                for c in classify_facing_inners(f, ap, &eng.features) {
                    if c.is_void() {
                        n_v += 1;
                    }
                    if matches!(c, FacingInnerClass::Uncertain) {
                        n_u += 1;
                    }
                }
            }
            gallery.push_str(&format!(
                "| {rel} | planar_with_inners={n_faces} voids={n_v} uncertain={n_u} |\n"
            ));
        }
        let _ = fs::write(dir.join("geometry/step_gallery.md"), &gallery);
    }

    #[test]
    fn stats_and_invariants() {
        let dir = out_dir();
        let f = planar_face(
            1,
            10.0,
            DVec3::Z,
            vec![circle_poly(1.0, 2.0, 10.0, 4.0, 24)],
        );
        let h = hole(2, 1.0, 2.0, 5.0, 8.0, DVec3::Z, HoleKind::Through);
        let a = classify_facing_inners(&f, DVec3::Z, &[h.clone()]);
        let b = classify_facing_inners(&f, DVec3::Z, &[h]);
        assert_eq!(a, b);
        assert_ne!(a[0], FacingInnerClass::MaterialIsland);
        assert!(a[0].is_void());

        let f_u = planar_face(
            3,
            10.0,
            DVec3::Z,
            vec![circle_poly(0.0, 0.0, 10.0, 3.0, 16)],
        );
        let u = classify_facing_inner(&f_u.inner_boundary_polylines[0], &f_u, DVec3::Z, &[]);
        assert!(u.requires_keepout());

        let _ = fs::write(
            dir.join("tests/invariants.md"),
            "# Invariants\n\ndeterminism=ok\nvoid≠MaterialIsland\nuncertain=keepout\nhole_steps_match=enabled\n",
        );
        let _ = fs::write(
            dir.join("classification/summary.md"),
            "# Phase 14.22 classification summary\n\nSee holes.md, bosses.md, orientation_uncertain.md, bolted_flange.md\n",
        );
    }
}

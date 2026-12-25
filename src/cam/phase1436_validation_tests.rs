//! Phase 14.36 — pocket topology: island assignment (A), real passages (B),
//! clearance-based tool choice (C). Phase 14.28 is not touched here.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::geometry_snapshot::SessionDerivationSeq;
    use crate::cam::feature::{CamFeature, FeatureKind};
    use crate::cam::feature_recognition::recognize_features;
    use crate::cam::planning::pick_pocket_tool_by_clearance;
    use crate::cam::pocket_strategy::{
        AccessClass, PocketRegion, evaluate_cluster_clearance, required_free_width_mm,
    };
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath_job::IslandObstacle;
    use crate::cam::validation::facing_islands;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId, IdGenerator, ToolId};
    use glam::{DVec3, dvec3};
    use std::path::PathBuf;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> Vec<DVec3> {
        vec![
            dvec3(x0, y0, z),
            dvec3(x1, y0, z),
            dvec3(x1, y1, z),
            dvec3(x0, y1, z),
            dvec3(x0, y0, z),
        ]
    }

    fn pocket_feature(poly: Vec<DVec3>, depth: f64) -> CamFeature {
        let (mut min, mut max) = (poly[0], poly[0]);
        for p in &poly {
            min = min.min(*p);
            max = max.max(*p);
        }
        let mut f = CamFeature::pocket(
            FeatureId(1),
            "P",
            BodyId(1),
            FaceId(1),
            (min + max) * 0.5,
            DVec3::Z,
            max.x - min.x,
            max.y - min.y,
            depth,
            Some(Aabb { min, max }),
            0.9,
        );
        f.boundary_polyline = poly;
        f
    }

    fn boss(id: u64, x: f64, y: f64, r: f64, z0: f64, h: f64) -> CamFeature {
        CamFeature::boss(
            FeatureId(id),
            format!("Zapfen{id}"),
            BodyId(1),
            vec![FaceId(id)],
            dvec3(x, y, z0 + h * 0.5),
            DVec3::Z,
            2.0 * r,
            2.0 * r,
            h,
            Some(Aabb {
                min: dvec3(x - r, y - r, z0),
                max: dvec3(x + r, y + r, z0 + h),
            }),
            0.95,
        )
    }

    fn region(poly: Vec<DVec3>, islands: &[(f64, f64, f64)]) -> PocketRegion {
        let f = pocket_feature(poly, 10.0);
        let isl: Vec<IslandObstacle> = islands
            .iter()
            .map(|&(x, y, r)| IslandObstacle {
                center_world: dvec3(x, y, 0.0),
                radius: r,
                height: 6.0,
                name: "I".into(),
            })
            .collect();
        PocketRegion::from_feature(&f, &isl, &[], DVec3::Z)
    }

    fn eval(r: &PocketRegion, d: f64) -> crate::cam::pocket_strategy::clearance::ClearanceEval {
        evaluate_cluster_clearance(r, &r.broadphase_aabb, d)
    }

    fn tools(ds: &[f64]) -> Vec<CuttingToolSpec> {
        ds.iter()
            .enumerate()
            .map(|(i, &d)| CuttingToolSpec::end_mill(ToolId(i as u64 + 1), format!("EM{d}"), d))
            .collect()
    }

    // ── A: island assignment ───────────────────────────────────────────────

    #[test]
    fn a_boss_outside_pocket_is_not_an_island() {
        let p = pocket_feature(rect(0.0, 0.0, 40.0, 30.0, 10.0), 10.0);
        let far = boss(2, 100.0, 15.0, 8.0, 10.0, 6.0);
        let inside = boss(3, 20.0, 15.0, 5.0, 10.0, 6.0);
        let all = vec![p.clone(), far.clone(), inside.clone()];
        let isl = facing_islands(&p, DVec3::Z, &all);
        assert!(isl.iter().any(|i| i.name.starts_with("Zapfen3")), "{isl:?}");
        assert!(
            !isl.iter().any(|i| i.name.starts_with("Zapfen2")),
            "{isl:?}"
        );
        // Without the inside boss the pocket has no island at all.
        let isl2 = facing_islands(&p, DVec3::Z, &[p.clone(), far]);
        assert!(isl2.is_empty(), "{isl2:?}");
    }

    // ── B: real passages vs. harmless corners ──────────────────────────────

    #[test]
    fn b_corners_with_wide_ring_are_harmless() {
        // 60×50 pocket, Ø10 island in the middle: ring ≥ 20 mm everywhere.
        // Corners of the outer wire must not count as a passage.
        let r = region(rect(0.0, 0.0, 60.0, 50.0, 10.0), &[(30.0, 25.0, 5.0)]);
        let c = eval(&r, 12.0);
        assert_eq!(c.access, AccessClass::Accessible, "{:?}", c.notes);
        assert!(c.passages.is_empty(), "{:?}", c.passages);
        assert!(c.clearance_lower_bound_mm >= required_free_width_mm(12.0));
    }

    #[test]
    fn b_pocket_without_island_is_accessible() {
        let r = region(rect(0.0, 0.0, 40.0, 30.0, 10.0), &[]);
        let c = eval(&r, 12.0);
        assert_eq!(c.access, AccessClass::Accessible, "{:?}", c.notes);
        assert!(c.passages.is_empty());
    }

    #[test]
    fn b_real_narrow_passage_is_detected_and_located() {
        // Dumbbell: two 30×30 rooms joined by an 8 mm wide, 20 mm long channel.
        let poly = vec![
            dvec3(0.0, 0.0, 10.0),
            dvec3(30.0, 0.0, 10.0),
            dvec3(30.0, 11.0, 10.0),
            dvec3(50.0, 11.0, 10.0),
            dvec3(50.0, 0.0, 10.0),
            dvec3(80.0, 0.0, 10.0),
            dvec3(80.0, 30.0, 10.0),
            dvec3(50.0, 30.0, 10.0),
            dvec3(50.0, 19.0, 10.0),
            dvec3(30.0, 19.0, 10.0),
            dvec3(30.0, 30.0, 10.0),
            dvec3(0.0, 30.0, 10.0),
            dvec3(0.0, 0.0, 10.0),
        ];
        let r = region(poly, &[]);
        let c = eval(&r, 12.0);
        // Both rooms are machinable, the channel is not: Restricted, not rejected.
        assert_eq!(c.access, AccessClass::Restricted, "{:?}", c.notes);
        assert!(!c.passages.is_empty());
        let p = &c.passages[0];
        assert!(
            p.x > 29.0 && p.x < 51.0 && p.y > 10.0 && p.y < 20.0,
            "{p:?}"
        );
        assert!(p.free_width_mm <= 8.0 + 0.5, "{p:?}");
        assert!(
            c.notes.iter().any(|n| n.contains("Restmaterial")),
            "{:?}",
            c.notes
        );
    }

    #[test]
    fn b_gap_12mm_with_d12_is_not_accessible() {
        // 56×40 pocket, island r=8 at centre: 12 mm gaps above/below the island.
        let r = region(rect(30.0, 25.0, 86.0, 65.0, 14.0), &[(58.0, 45.0, 8.0)]);
        let c12 = eval(&r, 12.0);
        assert_ne!(c12.access, AccessClass::Accessible, "{:?}", c12.notes);
        assert!(
            c12.passages
                .iter()
                .all(|p| p.free_width_mm < required_free_width_mm(12.0))
        );
        // Ø8 (needs 9.5 mm) passes the 12 mm gaps.
        let c8 = eval(&r, 8.0);
        assert_eq!(c8.access, AccessClass::Accessible, "{:?}", c8.notes);
    }

    #[test]
    fn b_tool_larger_than_pocket_is_inaccessible() {
        let r = region(rect(0.0, 0.0, 20.0, 8.0, 10.0), &[]);
        assert_eq!(eval(&r, 10.0).access, AccessClass::Inaccessible);
    }

    // ── C: clearance-based tool choice ─────────────────────────────────────

    #[test]
    fn c_picks_largest_tool_that_fits_real_passages() {
        let p = pocket_feature(rect(30.0, 25.0, 86.0, 65.0, 14.0), 10.0);
        let zapfen = boss(2, 58.0, 45.0, 8.0, 14.0, 6.0);
        let all = vec![p.clone(), zapfen];
        let lib = tools(&[16.0, 12.0, 10.0, 8.0, 6.0]);
        let ch = pick_pocket_tool_by_clearance(&lib, &p, DVec3::Z, &all, None, None).expect("choice");
        // Ø12 needs 13.5 mm > 12 mm gap → not chosen; largest accessible wins.
        assert!(ch.diameter < 12.0, "{ch:?}");
        assert!(required_free_width_mm(ch.diameter) <= 12.0, "{ch:?}");
        assert_eq!(ch.access, AccessClass::Accessible, "{ch:?}");
        assert!(ch.note.contains("14.36"));
    }

    #[test]
    fn c_wide_pocket_keeps_large_tool() {
        let p = pocket_feature(rect(0.0, 0.0, 60.0, 50.0, 10.0), 10.0);
        let lib = tools(&[16.0, 12.0, 8.0]);
        let ch = pick_pocket_tool_by_clearance(&lib, &p, DVec3::Z, &[p.clone()], None, None).expect("choice");
        assert_eq!(ch.diameter, 16.0, "{ch:?}");
        assert_eq!(ch.access, AccessClass::Accessible);
    }

    #[test]
    fn c_only_restricted_tool_marks_rest_material() {
        // Dumbbell with 8 mm channel and only large tools: largest Restricted is
        // taken (rooms machined), channel stays rest material — never "Accessible".
        let poly = vec![
            dvec3(0.0, 0.0, 10.0),
            dvec3(30.0, 0.0, 10.0),
            dvec3(30.0, 11.0, 10.0),
            dvec3(50.0, 11.0, 10.0),
            dvec3(50.0, 0.0, 10.0),
            dvec3(80.0, 0.0, 10.0),
            dvec3(80.0, 30.0, 10.0),
            dvec3(50.0, 30.0, 10.0),
            dvec3(50.0, 19.0, 10.0),
            dvec3(30.0, 19.0, 10.0),
            dvec3(30.0, 30.0, 10.0),
            dvec3(0.0, 30.0, 10.0),
            dvec3(0.0, 0.0, 10.0),
        ];
        let p = pocket_feature(poly, 10.0);
        let lib = tools(&[12.0, 10.0]);
        let ch = pick_pocket_tool_by_clearance(&lib, &p, DVec3::Z, &[p.clone()], None, None).expect("choice");
        assert_eq!(ch.access, AccessClass::Restricted, "{ch:?}");
        assert_eq!(ch.diameter, 12.0);
        assert!(ch.note.contains("Restmaterial"), "{}", ch.note);
    }

    /// W1.3 (accepted 2026-12-04): a tilted pocket is seen along its axis —
    /// the dumbbell with an 8 mm channel, tilted 20°, gives the same choice as
    /// lying flat (formerly: no clearance choice at all for a tilted axis).
    #[test]
    fn c_inclined_pocket_same_choice_as_flat() {
        let poly = vec![
            dvec3(0.0, 0.0, 10.0),
            dvec3(30.0, 0.0, 10.0),
            dvec3(30.0, 11.0, 10.0),
            dvec3(50.0, 11.0, 10.0),
            dvec3(50.0, 0.0, 10.0),
            dvec3(80.0, 0.0, 10.0),
            dvec3(80.0, 30.0, 10.0),
            dvec3(50.0, 30.0, 10.0),
            dvec3(50.0, 19.0, 10.0),
            dvec3(30.0, 19.0, 10.0),
            dvec3(30.0, 30.0, 10.0),
            dvec3(0.0, 30.0, 10.0),
            dvec3(0.0, 0.0, 10.0),
        ];
        let lib = tools(&[12.0, 8.0, 6.0]);
        let flat = pocket_feature(poly.clone(), 10.0);
        let f = pick_pocket_tool_by_clearance(&lib, &flat, DVec3::Z, &[flat.clone()], None, None).expect("flat choice");
        let axis = dvec3(0.0, 0.342, 0.94).normalize();
        let q = glam::DQuat::from_rotation_arc(DVec3::Z, axis);
        let c = flat.position;
        let tilted_poly: Vec<DVec3> = poly.iter().map(|&p| c + q * (p - c)).collect();
        let mut tilted = pocket_feature(tilted_poly, 10.0);
        tilted.position = c;
        tilted.orientation = axis;
        let t = pick_pocket_tool_by_clearance(&lib, &tilted, axis, &[tilted.clone()], None, None).expect("tilted choice");
        assert_eq!((t.diameter, t.access), (f.diameter, f.access), "{t:?} vs {f:?}");
        // No tool passes the channel: the largest restricted one, as flat.
        assert_eq!(t.access, AccessClass::Restricted, "{t:?}");
    }

    // ── Gallery: per pocket ────────────────────────────────────────────────

    fn gallery_features() -> Vec<CamFeature> {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
        assert_eq!(std::fs::metadata(&path).expect("gallery").len(), 142999);
        let (mut doc, _scene) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import gallery");
        let mut ids = IdGenerator::new();
        recognize_features(&mut doc, &mut ids)
            .expect("recognize")
            .features
    }

    #[test]
    fn gallery_island_assignment_and_tool_choice_per_pocket() {
        let feats = gallery_features();
        let pockets: Vec<&CamFeature> = feats
            .iter()
            .filter(|f| f.kind == FeatureKind::Pocket)
            .collect();
        // M33: +2 Senkstufe pockets from the cylindrical counterbores (was 5).
        assert_eq!(pockets.len(), 7);
        let bosses: Vec<&CamFeature> = feats
            .iter()
            .filter(|f| f.kind == FeatureKind::Boss)
            .collect();
        // Same tool set the GUI pipeline uses (session library).
        let lib: Vec<CuttingToolSpec> = {
            let cam = crate::cam::session::CamSession::new();
            cam.tool_library.to_session_tools(cam.library_material)
        };
        assert!(!lib.is_empty(), "session tool library empty");
        let mut report = String::new();
        for p in &pockets {
            let isl = facing_islands(p, DVec3::Z, &feats);
            let boss_isl: Vec<_> = isl.iter().filter(|i| i.name.contains("Zapfen")).collect();
            // A: a boss island only where a boss lies inside the pocket footprint.
            let bb = p.bounds.expect("pocket bounds");
            let boss_inside = bosses.iter().any(|b| {
                let c = b.position;
                c.x > bb.min.x && c.x < bb.max.x && c.y > bb.min.y && c.y < bb.max.y
            });
            assert_eq!(
                !boss_isl.is_empty(),
                boss_inside,
                "{}: islands {isl:?}",
                p.name
            );
            // C: chosen tool never needs more than the pocket offers.
            let ch = pick_pocket_tool_by_clearance(&lib, p, DVec3::Z, &feats, None, None).expect("tool choice");
            let region = PocketRegion::from_feature(p, &isl, &[], DVec3::Z);
            let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, ch.diameter);
            assert_eq!(clr.access, ch.access);
            assert_ne!(ch.access, AccessClass::Inaccessible);
            if ch.access == AccessClass::Accessible {
                assert!(clr.clearance_lower_bound_mm + 1e-9 >= required_free_width_mm(ch.diameter));
            }
            report.push_str(&format!(
                "{} bounds=[{:.1},{:.1}]x[{:.1},{:.1}] islands={} tool=Ø{:.1} access={:?} lower={:.2} passages={}\n",
                p.name,
                bb.min.x,
                bb.max.x,
                bb.min.y,
                bb.max.y,
                isl.iter().map(|i| i.name.clone()).collect::<Vec<_>>().join("+"),
                ch.diameter,
                ch.access,
                clr.clearance_lower_bound_mm,
                clr.passages.len()
            ));
        }
        let out = PathBuf::from(std::env::var("HOME").unwrap_or_default())
            .join(".cache/cam-develop/phase14_36");
        let _ = std::fs::create_dir_all(&out);
        let _ = std::fs::write(out.join("gallery_pockets.txt"), report);
    }

    // ── 14.36.1: coverage = HeightField volume above the floor ─────────────

    use crate::cam::pocket_strategy::{
        CoverageBasis, PocketBudget, PocketStockModel, PocketVolumeSample,
    };
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::scene::object_id::ToolpathId;

    /// Stock 0..100 × 0..80 × 0..30; pocket floor z=20 (depth 10), 40×30 at (30..70, 25..55).
    fn stock_and_region(islands: &[(f64, f64, f64)]) -> (PocketStockModel, PocketRegion) {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(100.0, 80.0, 30.0),
            },
            0.0,
        );
        let model = PocketStockModel::from_stock_box(&stock, SessionDerivationSeq(1), 100, 16);
        (model, region(rect(30.0, 25.0, 70.0, 55.0, 20.0), islands))
    }

    /// Feed raster at z over x∈[xa,xb], y rows from y0 to y1 with `step`.
    fn raster(xa: f64, xb: f64, y0: f64, y1: f64, step: f64, z: f64) -> Toolpath {
        let mut pts = vec![ToolpathPoint::xyz(dvec3(xa, y0, 40.0), MotionType::Rapid)];
        let mut y = y0;
        let mut l2r = true;
        while y <= y1 + 1e-9 {
            let (a, b) = if l2r { (xa, xb) } else { (xb, xa) };
            pts.push(ToolpathPoint::xyz(dvec3(a, y, z), MotionType::Feed));
            pts.push(ToolpathPoint::xyz(dvec3(b, y, z), MotionType::Feed));
            l2r = !l2r;
            y += step;
        }
        Toolpath::new(ToolpathId(1), "raster", pts)
    }

    #[test]
    fn v1_volume_excludes_material_below_floor() {
        let (model, r) = stock_and_region(&[]);
        let v = model.pocket_volume_above_floor(&r).expect("volume");
        // 40×30×10 = 12000 mm³ above the floor; the 20 mm below must not count.
        assert!(v.resolution_sufficient());
        assert!((v.volume_mm3 - 12_000.0).abs() < 0.12 * 12_000.0, "{v:?}");
        assert!(v.volume_mm3 < 0.5 * 40.0 * 30.0 * 30.0, "{v:?}");
    }

    #[test]
    fn v2_volume_excludes_islands() {
        let (model, r0) = stock_and_region(&[]);
        let (_, r1) = stock_and_region(&[(50.0, 40.0, 8.0)]);
        let v0 = model.pocket_volume_above_floor(&r0).unwrap().volume_mm3;
        let v1 = model.pocket_volume_above_floor(&r1).unwrap().volume_mm3;
        let island = std::f64::consts::PI * 64.0 * 10.0;
        assert!(
            ((v0 - v1) - island).abs() < 0.35 * island,
            "v0={v0} v1={v1}"
        );
    }

    #[test]
    fn v3_full_carve_is_fully_machined() {
        let (mut model, r) = stock_and_region(&[]);
        let tool = CuttingToolSpec::end_mill(ToolId(1), "EM8", 8.0);
        // Tool centre stays 4 mm (radius) inside the walls, stepover 4 mm.
        let tp = raster(34.0, 66.0, 29.0, 51.0, 4.0, 20.0);
        let cov = model
            .apply_validated_carve(
                &tp,
                &tool,
                DVec3::Z,
                &r,
                &PocketBudget::default(),
                SessionDerivationSeq(1),
            )
            .expect("carve");
        assert_eq!(cov.basis, CoverageBasis::VolumeAboveFloor);
        assert!(cov.meets_full_tolerance(), "{cov:?}");
        assert!(!cov.already_cleared);
    }

    #[test]
    fn v4_half_carve_is_not_fully_machined() {
        let (mut model, r) = stock_and_region(&[]);
        let tool = CuttingToolSpec::end_mill(ToolId(1), "EM8", 8.0);
        let tp = raster(34.0, 66.0, 29.0, 37.0, 4.0, 20.0);
        let cov = model
            .apply_validated_carve(
                &tp,
                &tool,
                DVec3::Z,
                &r,
                &PocketBudget::default(),
                SessionDerivationSeq(1),
            )
            .expect("carve");
        assert!(!cov.meets_full_tolerance(), "{cov:?}");
        assert!(
            cov.coverage_ratio > 0.1 && cov.coverage_ratio < 0.8,
            "{cov:?}"
        );
    }

    #[test]
    fn v5_second_pass_reports_already_cleared_explicitly() {
        let (mut model, r) = stock_and_region(&[]);
        let tool = CuttingToolSpec::end_mill(ToolId(1), "EM8", 8.0);
        // Overlapping raster reaching the walls → nothing left above the floor.
        let tp = raster(34.0, 66.0, 29.0, 51.0, 2.0, 20.0);
        let b = PocketBudget::default();
        let _ = model
            .apply_validated_carve(&tp, &tool, DVec3::Z, &r, &b, SessionDerivationSeq(1))
            .unwrap();
        // Reachable material for the Ø8 tool (inner corners < r are rest, not "left").
        let v = model
            .pocket_volume_above_floor_reach(&r, Some(4.0))
            .unwrap();
        let second = model
            .apply_validated_carve(&tp, &tool, DVec3::Z, &r, &b, SessionDerivationSeq(1))
            .unwrap();
        if v.occupied_samples == 0 {
            assert!(second.already_cleared, "{second:?}");
            assert_eq!(second.coverage_ratio, 1.0);
        } else {
            // Corner rest remains: then it is a real (partial) measurement, not "cleared".
            assert!(!second.already_cleared);
        }
    }

    #[test]
    fn v6_too_coarse_grid_makes_no_claim() {
        // HF resolution 8 over 100 mm → 12.5 mm cells; a 6×6 pocket has < 8 cells.
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(100.0, 80.0, 30.0),
            },
            0.0,
        );
        let mut model = PocketStockModel::from_stock_box(&stock, SessionDerivationSeq(1), 8, 16);
        let r = region(rect(47.0, 37.0, 53.0, 43.0, 20.0), &[]);
        let v = model.pocket_volume_above_floor(&r).expect("attempted");
        assert!(!v.resolution_sufficient(), "{v:?}");
        let tool = CuttingToolSpec::end_mill(ToolId(1), "EM2", 2.0);
        let tp = raster(48.0, 52.0, 38.0, 42.0, 1.0, 20.0);
        let cov = model
            .apply_validated_carve(
                &tp,
                &tool,
                DVec3::Z,
                &r,
                &PocketBudget::default(),
                SessionDerivationSeq(1),
            )
            .unwrap();
        assert_eq!(cov.basis, CoverageBasis::VolumeAboveFloorInsufficient);
        assert!(
            !cov.meets_full_tolerance(),
            "never a vacuous 100 %: {cov:?}"
        );
        assert!(!cov.already_cleared);
    }

    #[test]
    fn v7_inclined_region_uses_fallback() {
        let (model, mut r) = stock_and_region(&[]);
        r.approach = dvec3(0.0, 0.342, 0.94).normalize();
        assert!(model.pocket_volume_above_floor(&r).is_none());
        let _ = PocketVolumeSample::MIN_SAMPLES;
    }

    #[test]
    fn v8_corner_rest_is_not_counted_against_coverage() {
        let (mut model, r) = stock_and_region(&[]);
        let tool = CuttingToolSpec::end_mill(ToolId(1), "EM8", 8.0);
        let tp = raster(34.0, 66.0, 29.0, 51.0, 2.0, 20.0);
        let b = PocketBudget::default();
        let cov = model
            .apply_validated_carve(&tp, &tool, DVec3::Z, &r, &b, SessionDerivationSeq(1))
            .unwrap();
        // Only the four r=4 inner corners stay: reachable material is cleared.
        assert!(cov.coverage_ratio >= 0.95, "{cov:?}");
        let v = model
            .pocket_volume_above_floor_reach(&r, Some(4.0))
            .unwrap();
        let all = model.pocket_volume_above_floor(&r).unwrap();
        // Corner rest exists in the unrestricted view, but is classified unreachable.
        assert!(all.volume_mm3 >= v.volume_mm3);
        assert!(v.unreachable_mm3 <= 4.0 * 4.0 * 4.0 * 10.0, "{v:?}");
    }

    #[test]
    fn v9_too_narrow_arm_is_rest_material_not_machined() {
        // L-pocket: 40×30 room plus a 4 mm wide, 20 mm long arm; tool Ø8 cannot enter.
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(100.0, 80.0, 30.0),
            },
            0.0,
        );
        let mut model = PocketStockModel::from_stock_box(&stock, SessionDerivationSeq(1), 100, 16);
        let poly = vec![
            dvec3(30.0, 25.0, 20.0),
            dvec3(70.0, 25.0, 20.0),
            dvec3(70.0, 38.0, 20.0),
            dvec3(90.0, 38.0, 20.0),
            dvec3(90.0, 42.0, 20.0),
            dvec3(70.0, 42.0, 20.0),
            dvec3(70.0, 55.0, 20.0),
            dvec3(30.0, 55.0, 20.0),
            dvec3(30.0, 25.0, 20.0),
        ];
        let r = region(poly, &[]);
        let tool = CuttingToolSpec::end_mill(ToolId(1), "EM8", 8.0);
        let tp = raster(34.0, 66.0, 29.0, 51.0, 2.0, 20.0);
        let cov = model
            .apply_validated_carve(
                &tp,
                &tool,
                DVec3::Z,
                &r,
                &PocketBudget::default(),
                SessionDerivationSeq(1),
            )
            .unwrap();
        // The arm (~20×4×10 = 800 mm³) is reported as unreachable rest material.
        assert!(cov.rest_unreachable_mm3 > 400.0, "{cov:?}");
        assert!(cov.rest_unreachable_mm3 < 1600.0, "{cov:?}");
    }
}

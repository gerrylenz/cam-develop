//! W1.2 — pocket export release on the productive material authority
//! (`RestVolume3D.occupied[]`). The pocket HeightField is planning-only.
//!
//! Synthetic voxel cases (full / partial / island / floor / corners / coarse /
//! tilted) plus session evidence: the release balance of every pocket op is
//! reproduced bit-identically by the productive `rebuild_rest3d_timed` chain.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feature::CamFeature;
    use crate::cam::operations::OperationKind;
    use crate::cam::pocket_strategy::{
        CoverageBasis, PocketBudget, PocketMachiningVerdict, PocketMaterialBalance, PocketRegion,
        pocket_volume_above_floor_rest3d, release_verdict,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath_job::IslandObstacle;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use std::path::{Path, PathBuf};

    const TOL: f64 = 0.85;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> Vec<DVec3> {
        vec![
            dvec3(x0, y0, z),
            dvec3(x1, y0, z),
            dvec3(x1, y1, z),
            dvec3(x0, y1, z),
            dvec3(x0, y0, z),
        ]
    }

    fn region_with(poly: Vec<DVec3>, islands: &[(f64, f64, f64)], approach: DVec3) -> PocketRegion {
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
            8.0,
            Some(Aabb { min, max }),
            0.9,
        );
        f.boundary_polyline = poly;
        let isl: Vec<IslandObstacle> = islands
            .iter()
            .map(|&(x, y, r)| IslandObstacle {
                center_world: dvec3(x, y, 0.0),
                radius: r,
                height: 8.0,
                name: "I".into(),
            })
            .collect();
        PocketRegion::from_feature(&f, &isl, &[], approach)
    }

    /// Stock 0..60 × 0..40 × 0..20, 1 mm voxels.
    fn stock_vol() -> RestVolume3D {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(60.0, 40.0, 20.0),
            },
            0.0,
        );
        RestVolume3D::from_stock_ex(&stock, 1.0, 128)
    }

    /// Clear every voxel whose centre satisfies `pred` (ideal machining).
    fn clear_where(vol: &mut RestVolume3D, pred: impl Fn(DVec3) -> bool) {
        for iz in 0..vol.nz {
            for iy in 0..vol.ny {
                for ix in 0..vol.nx {
                    if pred(vol.cell_center(ix, iy, iz)) {
                        vol.set_occupied(ix, iy, iz, false);
                    }
                }
            }
        }
    }

    fn balance(
        vol_before: &RestVolume3D,
        vol_after: &RestVolume3D,
        r: &PocketRegion,
        reach: f64,
    ) -> PocketMaterialBalance {
        let b = pocket_volume_above_floor_rest3d(vol_before, r, Some(reach)).expect("before");
        let a = pocket_volume_above_floor_rest3d(vol_after, r, Some(reach)).expect("after");
        let cs = vol_after.cell_size();
        PocketMaterialBalance::from_samples(b, a, TOL, [cs.x, cs.y, cs.z])
    }

    fn inside_rect(p: DVec3, x0: f64, y0: f64, x1: f64, y1: f64) -> bool {
        p.x > x0 && p.x < x1 && p.y > y0 && p.y < y1
    }

    #[test]
    fn w12_full_clear_is_released_and_material_below_floor_is_ignored() {
        let r = region_with(rect(10.0, 10.0, 50.0, 30.0, 12.0), &[], DVec3::Z);
        let v0 = stock_vol();
        let mut v1 = v0.clone();
        clear_where(&mut v1, |p| {
            inside_rect(p, 10.0, 10.0, 50.0, 30.0) && p.z > 12.0
        });
        let b = balance(&v0, &v1, &r, 3.0);
        // 40 × 20 × 8 mm above the floor, reachable + unreachable (corners).
        let total = b.before.volume_mm3 + b.before.unreachable_mm3;
        assert!((total - 6400.0).abs() < 1e-6, "before total {total}");
        assert!(
            b.before.unreachable_mm3 > 0.0,
            "corners < r are rest material"
        );
        assert_eq!(b.after.volume_mm3, 0.0);
        assert_eq!(b.coverage.basis, CoverageBasis::VolumeAboveFloor);
        assert!((b.coverage.coverage_ratio - 1.0).abs() < 1e-12);
        // Material below the floor stays in the stock and is never counted.
        assert!(v1.remaining_volume_mm3() > 40.0 * 20.0 * 12.0 - 1e-6);
        let (v, e) = release_verdict(true, PocketMachiningVerdict::FullyMachined, Some(&b));
        assert_eq!(v, PocketMachiningVerdict::FullyMachined);
        assert!(e);
    }

    #[test]
    fn w12_half_cleared_pocket_is_locked_even_if_engine_claims_full() {
        let r = region_with(rect(10.0, 10.0, 50.0, 30.0, 12.0), &[], DVec3::Z);
        let v0 = stock_vol();
        let mut v1 = v0.clone();
        clear_where(&mut v1, |p| {
            inside_rect(p, 10.0, 10.0, 30.0, 30.0) && p.z > 12.0
        });
        let b = balance(&v0, &v1, &r, 3.0);
        assert!(
            (b.coverage.coverage_ratio - 0.5).abs() < 0.05,
            "coverage {}",
            b.coverage.coverage_ratio
        );
        // The planning HeightField verdict must not release the export.
        let (v, e) = release_verdict(true, PocketMachiningVerdict::FullyMachined, Some(&b));
        assert_eq!(v, PocketMachiningVerdict::PartiallyMachined);
        assert!(!e);
    }

    #[test]
    fn w12_floor_left_standing_is_residual() {
        // Cleared only down to 1 mm above the floor: one voxel layer remains.
        let r = region_with(rect(10.0, 10.0, 50.0, 30.0, 12.0), &[], DVec3::Z);
        let v0 = stock_vol();
        let mut v1 = v0.clone();
        clear_where(&mut v1, |p| {
            inside_rect(p, 10.0, 10.0, 50.0, 30.0) && p.z > 13.0
        });
        let b = balance(&v0, &v1, &r, 3.0);
        assert!(
            (b.coverage.coverage_ratio - 7.0 / 8.0).abs() < 1e-9,
            "coverage {}",
            b.coverage.coverage_ratio
        );
        // 2 mm left: below tolerance.
        let mut v2 = v0.clone();
        clear_where(&mut v2, |p| {
            inside_rect(p, 10.0, 10.0, 50.0, 30.0) && p.z > 14.0
        });
        let b2 = balance(&v0, &v2, &r, 3.0);
        assert!(!b2.coverage.meets_full_tolerance());
        assert!(!release_verdict(true, PocketMachiningVerdict::FullyMachined, Some(&b2)).1);
    }

    #[test]
    fn w12_island_material_is_not_pocket_material() {
        let poly = rect(10.0, 10.0, 50.0, 30.0, 12.0);
        let plain = region_with(poly.clone(), &[], DVec3::Z);
        let isl = region_with(poly, &[(30.0, 20.0, 5.0)], DVec3::Z);
        let v0 = stock_vol();
        let mut v1 = v0.clone();
        // Ideal machining leaves the island standing.
        clear_where(&mut v1, |p| {
            inside_rect(p, 10.0, 10.0, 50.0, 30.0)
                && p.z > 12.0
                && (p.x - 30.0).hypot(p.y - 20.0) > 5.0
        });
        let with_island = balance(&v0, &v1, &isl, 3.0);
        assert!((with_island.coverage.coverage_ratio - 1.0).abs() < 1e-12);
        assert!(with_island.coverage.meets_full_tolerance());
        // Without the island model the standing island would be residual.
        let without = balance(&v0, &v1, &plain, 3.0);
        assert!(without.after.volume_mm3 + without.after.unreachable_mm3 > 500.0);
        assert!(without.before.samples > with_island.before.samples);
    }

    #[test]
    fn w12_corners_smaller_than_tool_radius_are_reported_rest() {
        let r = region_with(rect(10.0, 10.0, 50.0, 30.0, 12.0), &[], DVec3::Z);
        let v0 = stock_vol();
        // Tool r = 3 clears everything except what it cannot reach.
        let mut v1 = v0.clone();
        clear_where(&mut v1, |p| {
            inside_rect(p, 13.0, 13.0, 47.0, 27.0) && p.z > 12.0
        });
        clear_where(&mut v1, |p| {
            inside_rect(p, 10.0, 13.0, 50.0, 27.0) && p.z > 12.0
        });
        clear_where(&mut v1, |p| {
            inside_rect(p, 13.0, 10.0, 47.0, 30.0) && p.z > 12.0
        });
        clear_where(&mut v1, |p| {
            p.z > 12.0
                && [(13.0, 13.0), (47.0, 13.0), (47.0, 27.0), (13.0, 27.0)]
                    .iter()
                    .any(|&(cx, cy)| (p.x - cx).hypot(p.y - cy) <= 3.0)
        });
        let b = balance(&v0, &v1, &r, 3.0);
        assert!((b.coverage.coverage_ratio - 1.0).abs() < 1e-12);
        assert!(b.after.unreachable_mm3 > 0.0, "corner rest reported");
        assert_eq!(b.coverage.rest_unreachable_mm3, b.after.unreachable_mm3);
        // Without the reach rule the same corners would count as residual.
        let b0 = pocket_volume_above_floor_rest3d(&v1, &r, None).unwrap();
        assert!(b0.volume_mm3 > 0.0 && b0.unreachable_mm3 == 0.0);
    }

    #[test]
    fn w12_too_coarse_or_unprovable_is_uncertain_never_exportable() {
        // 1.5 × 1.5 mm pocket on 1 mm voxels: < MIN_SAMPLES columns.
        let r = region_with(rect(20.0, 20.0, 21.5, 21.5, 12.0), &[], DVec3::Z);
        let v0 = stock_vol();
        let mut v1 = v0.clone();
        clear_where(&mut v1, |p| {
            inside_rect(p, 20.0, 20.0, 21.5, 21.5) && p.z > 12.0
        });
        let b = balance(&v0, &v1, &r, 0.5);
        assert_eq!(
            b.coverage.basis,
            CoverageBasis::VolumeAboveFloorInsufficient
        );
        let (v, e) = release_verdict(true, PocketMachiningVerdict::FullyMachined, Some(&b));
        assert_eq!(v, PocketMachiningVerdict::Uncertain);
        assert!(!e);
        // No balance at all (no RestVolume3D / no outline) → Uncertain.
        let (v, e) = release_verdict(true, PocketMachiningVerdict::FullyMachined, None);
        assert_eq!(v, PocketMachiningVerdict::Uncertain);
        assert!(!e);
    }

    #[test]
    fn w12_failed_engine_preconditions_are_never_released_by_material() {
        let r = region_with(rect(10.0, 10.0, 50.0, 30.0, 12.0), &[], DVec3::Z);
        let v0 = stock_vol();
        let mut v1 = v0.clone();
        clear_where(&mut v1, |p| {
            inside_rect(p, 10.0, 10.0, 50.0, 30.0) && p.z > 12.0
        });
        let b = balance(&v0, &v1, &r, 3.0);
        assert!(b.coverage.meets_full_tolerance());
        for ev in [
            PocketMachiningVerdict::PartiallyMachined,
            PocketMachiningVerdict::Uncertain,
            PocketMachiningVerdict::Unmachined,
        ] {
            let (v, e) = release_verdict(false, ev, Some(&b));
            assert_eq!(v, ev);
            assert!(!e, "{ev:?} must stay locked");
        }
    }

    #[test]
    fn w12_tilted_or_outline_less_pocket_has_no_balance() {
        let tilted = region_with(
            rect(10.0, 10.0, 50.0, 30.0, 12.0),
            &[],
            dvec3(0.0, 1.0, 1.0).normalize(),
        );
        assert!(pocket_volume_above_floor_rest3d(&stock_vol(), &tilted, None).is_none());
        let mut no_wire = region_with(rect(10.0, 10.0, 50.0, 30.0, 12.0), &[], DVec3::Z);
        no_wire.boundary_from_polyline = false;
        assert!(pocket_volume_above_floor_rest3d(&stock_vol(), &no_wire, None).is_none());
    }

    // ---- Session evidence -------------------------------------------------

    fn testdata(rel: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("testdata")
            .join(rel)
    }

    fn plan(path: &Path) -> (CamEngine, CamSession, Scene) {
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(path, 0.2)
            .unwrap_or_else(|e| panic!("import {}: {e}", path.display()));
        let mut engine = CamEngine::new();
        engine
            .run_recognition(&mut doc)
            .unwrap_or_else(|e| panic!("recognize {}: {e}", path.display()));
        let mut cam = CamSession::new();
        let body_bb = doc.bounding_box;
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, body_bb, true)
            .unwrap_or_else(|e| panic!("pipeline {}: {e}", path.display()));
        (engine, cam, scene)
    }

    /// Every accepted pocket op: release follows the RestVolume3D balance, and
    /// that balance is reproduced exactly by the productive cumulative
    /// `rebuild_rest3d_timed` (same grid, carve, order).
    fn check_release_matches_productive_rest3d(rel: &str) -> usize {
        let (engine, mut cam, _scene) = plan(&testdata(rel));
        let tol = PocketBudget::default().coverage_tolerance;
        let mut checked = 0usize;
        let ops: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| o.kind == OperationKind::PocketMilling)
            .filter_map(|o| o.toolpath_id.map(|t| (o.id, o.name.clone(), t)))
            .collect();
        for (op_id, name, tid) in ops {
            let d = cam.pocket_diagnoses.get(&op_id).expect("diagnosis").clone();
            let Some(b) = d.material_balance else {
                assert!(!d.exportable, "{rel} {name}: no balance but exportable");
                continue;
            };
            let full = b.coverage.basis == CoverageBasis::VolumeAboveFloor
                && b.coverage.coverage_ratio + 1e-12 >= tol;
            assert_eq!(
                d.exportable,
                d.release_preconditions_ok && full,
                "{rel} {name}: exportable must follow the RestVolume3D balance"
            );
            assert_eq!(cam.pocket_export_ok.get(&tid).copied(), Some(d.exportable));
            assert_eq!(
                cam.assert_pocket_export_allowed(tid, Some(&engine)).is_ok(),
                d.exportable,
                "{rel} {name}: export gate"
            );
            assert!(
                d.lines_de()
                    .iter()
                    .any(|l| l.starts_with("Materialbilanz (RestVolume3D")),
                "{rel} {name}: balance reported"
            );
            // Independent reproduction via the productive rest3d chain.
            cam.playback_cumulative = true;
            cam.active_toolpath = Some(tid);
            cam.playback.progress = 1.0;
            cam.rebuild_rest3d_timed();
            let vol = cam.rest3d.as_ref().expect("rest3d");
            let region = d.material_region.as_ref().expect("region");
            let after =
                pocket_volume_above_floor_rest3d(vol, region, Some(d.material_reach_radius_mm))
                    .expect("after");
            if engine.operations.iter().any(|o| o.toolpath_id == Some(tid) && o.corners) {
                // Ecken nacharbeiten is balanced on a fine grid of its own.
                assert_eq!((after.volume_mm3, b.after.volume_mm3), (0.0, 0.0), "{rel} {name}");
            } else {
                assert_eq!(
                    after, b.after,
                    "{rel} {name}: balance ≠ productive RestVolume3D"
                );
            }
            checked += 1;
        }
        checked
    }

    #[test]
    fn w12_pocket_island_release_matches_productive_rest3d() {
        assert!(check_release_matches_productive_rest3d("phase8/pocket_island.step") >= 1);
    }

    #[test]
    fn w12_gallery_release_matches_productive_rest3d() {
        assert!(check_release_matches_productive_rest3d("feature_gallery.step") >= 7);
    }

    #[test]
    fn w12_export_gate_follows_tampered_balance() {
        // A pocket released by the planning HeightField is locked as soon as the
        // material balance shows residual material.
        let (engine, mut cam, _scene) = plan(&testdata("phase8/pocket_island.step"));
        let (op_id, tid) = engine
            .operations
            .iter()
            .find(|o| o.kind == OperationKind::PocketMilling && o.toolpath_id.is_some())
            .map(|o| (o.id, o.toolpath_id.unwrap()))
            .expect("pocket op");
        let mut d = cam.pocket_diagnoses.get(&op_id).unwrap().clone();
        assert!(d.exportable, "fixture must start released");
        let mut b = d.material_balance.expect("balance");
        let mut after = b.before;
        after.volume_mm3 = b.before.volume_mm3 * 0.5;
        b = PocketMaterialBalance::from_samples(b.before, after, TOL, b.cell_mm);
        d.apply_material_balance(Some(b));
        assert_eq!(d.verdict, PocketMachiningVerdict::PartiallyMachined);
        assert_eq!(d.engine_verdict, PocketMachiningVerdict::FullyMachined);
        cam.pocket_export_ok.insert(tid, d.exportable);
        cam.pocket_diagnoses.insert(op_id, d);
        assert!(
            cam.assert_pocket_export_allowed(tid, Some(&engine))
                .is_err()
        );
    }
}

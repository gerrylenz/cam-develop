//! Phase 14.24 — read-only CAM safety overlay for the 3D viewport.
//!
//! Builds display geometry **only** from authoritative CAM sources
//! (`IslandObstacle`, `KeepOut` via `keepouts_xy_frame`, `FacingInnerClass`).
//! The renderer must not reclassify voids / bosses / uncertain regions.

use crate::cam::cut_frame::CutFrame;
use crate::cam::feature::CamFeature;
use crate::cam::toolpath_gen::cut_frame_for_job;
use crate::cam::toolpath_gen::keepout::{
    KeepOut, keepout_clearance_mm, keepouts_xy_frame, operation_uses_keepouts,
};
use crate::cam::toolpath_job::{IslandObstacle, ToolpathJobSpec};
use crate::cam::validation::{FacingInnerClass, classify_facing_inners};
use crate::scene::object_id::{FaceId, FeatureId, OperationId};
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Which toggle controls visibility of an overlay item.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SafetyVisibilityKind {
    Keepout,
    MaterialIsland,
    Uncertain,
    /// Phase 14.28 — collision markers copied from CamCollisionDiagnostic (read-only).
    Collision,
    /// Phase 14.28 — uncertain / unsupported path segments (read-only).
    CollisionUncertain,
    /// Phase 14.29 — original collision locus (preserved after repair).
    RepairOriginal,
    /// Phase 14.29 — proposed / rejected repair candidate (visual only).
    RepairProposed,
    /// Phase 14.29 — fully revalidated repaired path marker.
    RepairValidated,
    /// Phase 14.30 — feed collision region / residual (read-only).
    ReplanRegion,
    /// Phase 14.30 — validated replanned cutting path marker.
    ReplanValidated,
    /// Phase 14.30 — residual / not covered machining (read-only).
    ReplanResidual,
    /// Phase 14.31 — pocket region / residual stock (read-only).
    PocketRegion,
    /// Phase 14.31 — occupancy residual after validated carve.
    PocketResidual,
}

/// World-mm geometry copied from CAM (no re-fit / re-classify).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum SafetyGeometry {
    /// Circle in the cut plane; `height` is boss protrusion along approach (0 for flat).
    Circle {
        center: DVec3,
        radius: f64,
        height: f64,
        /// Unit approach (tool +Z); ring drawn in this plane.
        normal: DVec3,
    },
    /// Closed polyline in world mm (first≈last optional).
    Polygon { points: Vec<DVec3> },
}

/// One safety visual element for a single operation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SafetyOverlayItem {
    pub operation_id: OperationId,
    pub source_face_id: Option<FaceId>,
    pub feature_id: Option<FeatureId>,
    /// Classification label when the item comes from an inner contour; None for pure keep-outs.
    pub classification: Option<FacingInnerClass>,
    pub geometry: SafetyGeometry,
    pub kind: SafetyVisibilityKind,
    pub label: String,
}

/// Snapshot of safety visuals for the active CAM operation (read-only).
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CamSafetyOverlay {
    pub operation_id: Option<OperationId>,
    pub items: Vec<SafetyOverlayItem>,
    /// Tool-centre clearance baked into KeepOut circles/polygons [mm].
    pub keepout_clearance_mm: f64,
}

impl CamSafetyOverlay {
    pub fn clear(&mut self) {
        self.operation_id = None;
        self.items.clear();
        self.keepout_clearance_mm = 0.0;
    }

    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    /// Build from an authoritative toolpath job + feature list (classification only).
    pub fn from_job(job: &ToolpathJobSpec, all: &[CamFeature]) -> Self {
        let frame = cut_frame_for_job(job);
        let approach = frame.z;
        let face_id = job.feature.face_ids.first().copied();
        let feature_id = Some(job.feature.feature_id);
        let grow = keepout_clearance_mm(job);
        // Keep-outs / islands are only shown for operations whose paths are
        // validated against them (same rule as the generator). For drilling,
        // slots etc. they would suggest a restriction that does not apply.
        if !operation_uses_keepouts(job.operation_kind) {
            return Self {
                operation_id: Some(job.operation_id),
                items: Vec::new(),
                keepout_clearance_mm: 0.0,
            };
        }

        let classes = if all.is_empty() {
            vec![FacingInnerClass::Uncertain; job.feature.inner_boundary_polylines.len()]
        } else if let Some(feat) = all.iter().find(|f| f.id == job.feature.feature_id) {
            classify_facing_inners(feat, job.approach, all)
        } else {
            // Snapshot-only: fail-closed classes for unmatched inners with keep-outs.
            job.feature
                .inner_boundary_polylines
                .iter()
                .enumerate()
                .map(|(i, _)| {
                    if job.inner_void_mask.get(i).copied().unwrap_or(false) {
                        FacingInnerClass::VoidThroughHole
                    } else {
                        FacingInnerClass::Uncertain
                    }
                })
                .collect()
        };

        let mut items = Vec::new();

        // 1) Material islands / bosses from job.islands (authoritative IslandObstacle).
        for isl in job
            .islands
            .iter()
            .filter(|i| !crate::cam::validation::has_inside_outer_contour_tag(&i.name))
        {
            let kind = island_visibility_kind(isl);
            let class = class_from_island_name(isl);
            items.push(SafetyOverlayItem {
                operation_id: job.operation_id,
                source_face_id: face_id,
                feature_id,
                classification: class,
                geometry: SafetyGeometry::Circle {
                    center: isl.center_world,
                    radius: isl.radius,
                    height: isl.height,
                    normal: approach,
                },
                kind,
                label: isl.name.clone(),
            });
        }

        // 2) Uncertain inners that are non-circular (polygon warn contour = source wire).
        for (i, (inner, class)) in job
            .feature
            .inner_boundary_polylines
            .iter()
            .zip(classes.iter())
            .enumerate()
        {
            if !matches!(class, FacingInnerClass::Uncertain) {
                continue;
            }
            if inner.len() < 3 {
                continue;
            }
            // Circular Uncertain already appears as IslandObstacle (height 0).
            if crate::cam::feature_recognition::wire_poly::fit_circle_polyline(inner, 0.05)
                .is_some()
            {
                continue;
            }
            items.push(SafetyOverlayItem {
                operation_id: job.operation_id,
                source_face_id: face_id,
                feature_id,
                classification: Some(FacingInnerClass::Uncertain),
                geometry: SafetyGeometry::Polygon {
                    points: inner.clone(),
                },
                kind: SafetyVisibilityKind::Uncertain,
                label: t!("validation.inner_contour", n = i + 1, class = "Uncertain"),
            });
        }

        // 3) Authoritative KeepOut (tool-centre exclusion) → world mm.
        let kos = keepouts_xy_frame(job, &frame);
        for (ki, ko) in kos.into_iter().enumerate() {
            let geom = keepout_to_world(&ko, &frame);
            items.push(SafetyOverlayItem {
                operation_id: job.operation_id,
                source_face_id: face_id,
                feature_id,
                classification: None,
                geometry: geom,
                kind: SafetyVisibilityKind::Keepout,
                label: format!("KeepOut {}", ki + 1),
            });
        }

        Self {
            operation_id: Some(job.operation_id),
            items,
            keepout_clearance_mm: grow,
        }
    }

    #[cfg(test)]
    pub fn items_for_kind(
        &self,
        kind: SafetyVisibilityKind,
    ) -> impl Iterator<Item = &SafetyOverlayItem> {
        self.items.iter().filter(move |i| i.kind == kind)
    }

    /// Phase 14.28 — attach collision / uncertain markers from an authoritative
    /// [`CamCollisionDiagnostic`]. Does **not** re-run collision; visibility toggles
    /// only filter display. Removes previous Collision/CollisionUncertain items first.
    pub fn attach_collision_diagnostic(
        &mut self,
        diag: &crate::cam::collision_diagnostic::CamCollisionDiagnostic,
    ) {
        self.items.retain(|i| {
            !matches!(
                i.kind,
                SafetyVisibilityKind::Collision | SafetyVisibilityKind::CollisionUncertain
            )
        });
        if let Some(op) = diag.operation_id {
            self.operation_id = Some(op);
        }
        for item in &diag.items {
            let kind = match item.severity {
                crate::cam::collision_diagnostic::CollisionSeverity::ConfirmedCollision => {
                    SafetyVisibilityKind::Collision
                }
                crate::cam::collision_diagnostic::CollisionSeverity::Uncertain => {
                    SafetyVisibilityKind::CollisionUncertain
                }
                crate::cam::collision_diagnostic::CollisionSeverity::NearMissClearance => {
                    continue; // not a hard collision marker
                }
            };
            let Some(pos) = item.position.map(|p| p.world_mm) else {
                continue;
            };
            self.items.push(SafetyOverlayItem {
                operation_id: diag.operation_id.unwrap_or(OperationId(0)),
                source_face_id: None,
                feature_id: None,
                classification: None,
                geometry: SafetyGeometry::Circle {
                    center: pos,
                    radius: 1.0,
                    height: 0.0,
                    normal: DVec3::Z,
                },
                kind,
                label: item.message.clone(),
            });
        }
    }
}

fn island_visibility_kind(isl: &IslandObstacle) -> SafetyVisibilityKind {
    if isl.name.contains("Uncertain") {
        SafetyVisibilityKind::Uncertain
    } else {
        SafetyVisibilityKind::MaterialIsland
    }
}

fn class_from_island_name(isl: &IslandObstacle) -> Option<FacingInnerClass> {
    if isl.name.contains("Uncertain") {
        Some(FacingInnerClass::Uncertain)
    } else if isl.name.contains("MaterialIsland") {
        Some(FacingInnerClass::MaterialIsland)
    } else {
        None // raised boss / unnamed island — geometry from IslandObstacle only
    }
}

fn keepout_to_world(ko: &KeepOut, frame: &CutFrame) -> SafetyGeometry {
    match ko {
        KeepOut::Circle { cx, cy, r } => SafetyGeometry::Circle {
            center: frame.world(DVec3::new(*cx, *cy, 0.0)),
            radius: *r,
            height: 0.0,
            normal: frame.z,
        },
        KeepOut::Polygon { pts } => {
            let mut points: Vec<DVec3> = pts
                .iter()
                .map(|&(x, y)| frame.world(DVec3::new(x, y, 0.0)))
                .collect();
            if let (Some(first), Some(last)) = (points.first().copied(), points.last().copied()) {
                if (first - last).length() > 1e-6 {
                    points.push(first);
                }
            }
            SafetyGeometry::Polygon { points }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::feature::HoleKind;
    use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath_job::{FeatureJobSnapshot, IslandObstacle};
    use crate::cam::validation::FacingInnerClass;
    use crate::cam::wcs::WcsFrame;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId, OperationId, ToolId};
    use glam::dvec3;
    use std::f64::consts::TAU;

    fn circle_poly(cx: f64, cy: f64, z: f64, r: f64, n: usize) -> Vec<DVec3> {
        let mut pts = Vec::with_capacity(n + 1);
        for i in 0..n {
            let a = TAU * (i as f64) / n as f64;
            pts.push(dvec3(cx + r * a.cos(), cy + r * a.sin(), z));
        }
        pts.push(pts[0]);
        pts
    }

    fn facing_job(
        islands: Vec<IslandObstacle>,
        inners: Vec<Vec<DVec3>>,
        void_mask: Vec<bool>,
        dia: f64,
    ) -> ToolpathJobSpec {
        let tool = {
            let mut t = CuttingToolSpec::end_mill(ToolId(1), "EM8", dia);
            t.flute_length = 40.0;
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
            operation_id: OperationId(42),
            operation_kind: OperationKind::FaceMilling,
            rough_finish: RoughFinish::Single,
            feature: FeatureJobSnapshot {
                follow_lines: false,
                laid_on: false,
                cut_region: None,
                inner_contour: false,
                feature_id: FeatureId(1),
                kind: crate::cam::feature::FeatureKind::PlanarFace,
                body_id: BodyId(1),
                face_ids: vec![FaceId(4)],
                edge_ids: vec![],
                bounds: Some(Aabb {
                    min: dvec3(-60.0, -60.0, 9.5),
                    max: dvec3(60.0, 60.0, 10.5),
                }),
                position: dvec3(0.0, 0.0, 10.0),
                orientation: DVec3::Z,
                primary: 100.0,
                secondary: 100.0,
                depth: 1.0,
                hole_kind: HoleKind::Unknown,
                hole_steps: vec![],
                boundary_polyline: circle_poly(0.0, 0.0, 10.0, 50.0, 48),
                inner_boundary_polylines: inners,
                dimension_origin: Default::default(),
                imported_dimension_origin: Default::default(),
                outer_part_contour: false,
                chamfer: None,
                open_side_entries: Vec::new(),
                material_top_axis: None,
                cleared_top_axis: None,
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

    #[test]
    fn m50_drilling_and_slot_show_no_keepouts() {
        let hub = IslandObstacle {
            center_world: dvec3(0.0, 0.0, 18.0),
            radius: 22.0,
            height: 16.0,
            name: "Boss Hub".into(),
        };
        for kind in [OperationKind::Drilling, OperationKind::SlotMilling] {
            let mut job = facing_job(vec![hub.clone()], vec![], vec![], 10.0);
            job.operation_kind = kind;
            let ov = CamSafetyOverlay::from_job(&job, &[]);
            assert!(ov.is_empty(), "{kind:?}: keep-outs shown for non-keepout op");
            assert_eq!(ov.operation_id, Some(OperationId(42)));
        }
        let job = facing_job(vec![hub], vec![], vec![], 10.0);
        assert!(CamSafetyOverlay::from_job(&job, &[])
            .items_for_kind(SafetyVisibilityKind::Keepout)
            .next()
            .is_some());
    }

    #[test]
    fn overlay_copies_island_radius_and_keepout_growth() {
        let hub = IslandObstacle {
            center_world: dvec3(0.0, 0.0, 18.0),
            radius: 22.0,
            height: 16.0,
            name: "Boss Hub".into(),
        };
        let job = facing_job(vec![hub], vec![], vec![], 10.0);
        let ov = CamSafetyOverlay::from_job(&job, &[]);
        assert_eq!(ov.operation_id, Some(OperationId(42)));
        let islands: Vec<_> = ov
            .items_for_kind(SafetyVisibilityKind::MaterialIsland)
            .collect();
        assert_eq!(islands.len(), 1);
        match &islands[0].geometry {
            SafetyGeometry::Circle { radius, height, .. } => {
                assert!((*radius - 22.0).abs() < 1e-9);
                assert!((*height - 16.0).abs() < 1e-9);
            }
            _ => panic!("expected circle"),
        }
        let kos: Vec<_> = ov.items_for_kind(SafetyVisibilityKind::Keepout).collect();
        assert_eq!(kos.len(), 1);
        match &kos[0].geometry {
            SafetyGeometry::Circle { radius, center, .. } => {
                let expect = 22.0 + 5.0 + 0.75; // hub + tool_r + margin
                assert!(
                    (*radius - expect).abs() < 1e-6,
                    "r={radius} expect={expect}"
                );
                assert!(center.x.abs() < 1e-6 && center.y.abs() < 1e-6);
            }
            _ => panic!("expected keepout circle"),
        }
        // Toggles must not be encoded into data — items stay put.
        assert!(!ov.is_empty());
    }

    #[test]
    fn uncertain_not_void_and_has_warn_kind() {
        let unc = IslandObstacle {
            center_world: dvec3(5.0, 0.0, 10.0),
            radius: 4.0,
            height: 0.0,
            name: "Innenkontur 1 (Uncertain)".into(),
        };
        let inner = circle_poly(5.0, 0.0, 10.0, 4.0, 24);
        // void_mask empty → fail-closed; island already marks Uncertain
        let job = facing_job(vec![unc], vec![inner], vec![], 8.0);
        let ov = CamSafetyOverlay::from_job(&job, &[]);
        let unc_items: Vec<_> = ov.items_for_kind(SafetyVisibilityKind::Uncertain).collect();
        assert!(!unc_items.is_empty());
        for u in &unc_items {
            assert!(!matches!(
                u.classification,
                Some(FacingInnerClass::VoidThroughHole)
                    | Some(FacingInnerClass::VoidBlindHole)
                    | Some(FacingInnerClass::VoidPocket)
            ));
            assert_eq!(u.kind, SafetyVisibilityKind::Uncertain);
        }
        // Keepout still present (fail-closed)
        assert!(ov.items_for_kind(SafetyVisibilityKind::Keepout).count() >= 1);
    }

    #[test]
    fn polygon_keepout_points_match_world_transform() {
        let rect = vec![
            dvec3(-10.0, -5.0, 10.0),
            dvec3(10.0, -5.0, 10.0),
            dvec3(10.0, 5.0, 10.0),
            dvec3(-10.0, 5.0, 10.0),
            dvec3(-10.0, -5.0, 10.0),
        ];
        // No void mask → polygonal inner becomes keep-out (fail-closed).
        let job = facing_job(vec![], vec![rect.clone()], vec![], 6.0);
        let ov = CamSafetyOverlay::from_job(&job, &[]);
        let polys: Vec<_> = ov
            .items_for_kind(SafetyVisibilityKind::Keepout)
            .filter(|i| matches!(i.geometry, SafetyGeometry::Polygon { .. }))
            .collect();
        assert!(!polys.is_empty(), "polygon keepout expected");
        if let SafetyGeometry::Polygon { points } = &polys[0].geometry {
            assert!(points.len() >= 3);
            // All points near z=10 plane
            for p in points {
                assert!((p.z - 10.0).abs() < 2.0, "z drift {}", p.z);
            }
        }
    }

    #[test]
    fn void_mask_skips_hole_keepout() {
        let hole = circle_poly(20.0, 0.0, 10.0, 5.0, 24);
        let hub = IslandObstacle {
            center_world: dvec3(0.0, 0.0, 18.0),
            radius: 15.0,
            height: 12.0,
            name: "Boss".into(),
        };
        let job = facing_job(vec![hub], vec![hole], vec![true], 8.0);
        let ov = CamSafetyOverlay::from_job(&job, &[]);
        // Only hub keep-out (1), hole masked
        assert_eq!(ov.items_for_kind(SafetyVisibilityKind::Keepout).count(), 1);
        assert_eq!(
            ov.items_for_kind(SafetyVisibilityKind::MaterialIsland)
                .count(),
            1
        );
    }

    #[test]
    fn clear_removes_all() {
        let hub = IslandObstacle {
            center_world: DVec3::ZERO,
            radius: 10.0,
            height: 5.0,
            name: "B".into(),
        };
        let mut ov = CamSafetyOverlay::from_job(&facing_job(vec![hub], vec![], vec![], 8.0), &[]);
        assert!(!ov.is_empty());
        ov.clear();
        assert!(ov.is_empty());
        assert!(ov.operation_id.is_none());
    }
}

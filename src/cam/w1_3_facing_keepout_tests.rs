//! W1.3 — precise facing keep-outs: planar obstacle faces are kept out by their
//! material footprint above the facing plane (clipped, projected along the tool
//! axis) instead of AABB circles. U2 sizing (circles + central flags) unchanged.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feature::{CamFeature, FeatureKind};
    use crate::cam::material_side::IslandKeepout;
    use crate::cam::material_side::facing_geometry::{PlanarFootprint, planar_obstacle_footprint};
    use crate::cam::operations::OperationKind;
    use crate::cam::session::CamSession;
    use crate::cam::toolpath::MotionType;
    use crate::cam::toolpath_gen::cut_frame_for_job;
    use crate::cam::toolpath_gen::keepout::{inside_keepout, keepouts_xy_frame};
    use crate::cam::validation::facing_obstacle_set_ex;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId};
    use glam::{DVec3, dvec3};
    use std::path::Path;

    fn planar(id: u64, name: &str, poly: Vec<DVec3>, normal: DVec3) -> CamFeature {
        let (mut min, mut max) = (poly[0], poly[0]);
        for p in &poly {
            min = min.min(*p);
            max = max.max(*p);
        }
        let s = max - min;
        let area = (s.x * s.y).max(s.x * s.z).max(s.y * s.z).max(1.0);
        let mut f = CamFeature::planar_face(
            FeatureId(id),
            name,
            BodyId(1),
            FaceId(id),
            (min + max) * 0.5,
            normal,
            area,
            Some(Aabb { min, max }),
            1.0,
        );
        f.boundary_polyline = poly;
        f
    }

    fn rect_z(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> Vec<DVec3> {
        vec![
            dvec3(x0, y0, z),
            dvec3(x1, y0, z),
            dvec3(x1, y1, z),
            dvec3(x0, y1, z),
            dvec3(x0, y0, z),
        ]
    }

    fn target() -> CamFeature {
        planar(1, "Ziel", rect_z(0.0, 0.0, 60.0, 40.0, 10.0), DVec3::Z)
    }

    fn xy_bounds(pts: &[DVec3]) -> (f64, f64, f64, f64) {
        pts.iter().fold(
            (
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
            ),
            |a, p| (a.0.min(p.x), a.1.max(p.x), a.2.min(p.y), a.3.max(p.y)),
        )
    }

    // ---- Footprint geometry ----------------------------------------------

    #[test]
    fn w13_edge_on_wall_becomes_thin_strip_on_the_outline() {
        let wall = planar(
            2,
            "Randwand",
            vec![
                dvec3(0.0, 0.0, 10.0),
                dvec3(0.0, 40.0, 10.0),
                dvec3(0.0, 40.0, 30.0),
                dvec3(0.0, 0.0, 30.0),
                dvec3(0.0, 0.0, 10.0),
            ],
            DVec3::X,
        );
        match planar_obstacle_footprint(&target(), &wall, DVec3::Z) {
            PlanarFootprint::Polygon {
                points_world,
                height,
            } => {
                let (x0, x1, y0, y1) = xy_bounds(&points_world);
                assert!(x0 >= -0.051 && x1 <= 0.051, "strip on x=0: {x0}..{x1}");
                assert!(y0 <= 0.35 && y1 >= 39.65, "full wall length: {y0}..{y1}");
                assert!((height - 20.0).abs() < 1e-9, "h={height}");
            }
            other => panic!("expected polygon, got {other:?}"),
        }
    }

    #[test]
    fn w13_only_the_part_above_the_plane_is_kept_out() {
        // Inclined face crossing the plane z=10 at x=20: only x>20 (+eps) is
        // material above the facing plane.
        let inclined = planar(
            3,
            "Schraege",
            vec![
                dvec3(0.0, 0.0, 0.0),
                dvec3(40.0, 0.0, 20.0),
                dvec3(40.0, 10.0, 20.0),
                dvec3(0.0, 10.0, 0.0),
                dvec3(0.0, 0.0, 0.0),
            ],
            dvec3(-1.0, 0.0, 2.0).normalize(),
        );
        match planar_obstacle_footprint(&target(), &inclined, DVec3::Z) {
            PlanarFootprint::Polygon { points_world, .. } => {
                let (x0, x1, y0, y1) = xy_bounds(&points_world);
                assert!((x0 - 20.1).abs() < 1e-6, "clip at z=10.05 ⇒ x=20.1: {x0}");
                assert!((x1 - 40.0).abs() < 1e-9 && y0.abs() < 1e-9 && (y1 - 10.0).abs() < 1e-9);
            }
            other => panic!("expected polygon, got {other:?}"),
        }
    }

    #[test]
    fn w13_concave_face_keeps_its_exact_shape() {
        // L-shaped raised face: no convex-hull inflation for a simple ring.
        let l = planar(
            4,
            "L",
            vec![
                dvec3(10.0, 10.0, 20.0),
                dvec3(30.0, 10.0, 20.0),
                dvec3(30.0, 15.0, 20.0),
                dvec3(15.0, 15.0, 20.0),
                dvec3(15.0, 30.0, 20.0),
                dvec3(10.0, 30.0, 20.0),
                dvec3(10.0, 10.0, 20.0),
            ],
            DVec3::Z,
        );
        match planar_obstacle_footprint(&target(), &l, DVec3::Z) {
            PlanarFootprint::Polygon {
                points_world,
                height,
            } => {
                assert_eq!(points_world.len(), 6, "{points_world:?}");
                assert!(
                    points_world.contains(&dvec3(15.0, 15.0, 20.0)),
                    "reflex vertex kept"
                );
                assert!((height - 10.0).abs() < 1e-9);
            }
            other => panic!("expected polygon, got {other:?}"),
        }
    }

    #[test]
    fn w13_face_at_or_below_plane_has_no_keepout() {
        let below = planar(5, "unten", rect_z(-10.0, -10.0, 70.0, 50.0, 0.0), DVec3::Z);
        assert!(matches!(
            planar_obstacle_footprint(&target(), &below, DVec3::Z),
            PlanarFootprint::NotAbove
        ));
        // Within FACE_HEIGHT_EPS_MM of the plane: still no obstacle.
        let flush = planar(6, "buendig", rect_z(60.0, 0.0, 80.0, 40.0, 10.04), DVec3::Z);
        assert!(matches!(
            planar_obstacle_footprint(&target(), &flush, DVec3::Z),
            PlanarFootprint::NotAbove
        ));
    }

    #[test]
    fn w13_unprovable_face_keeps_conservative_circle() {
        let face = target();
        let mut top = planar(7, "Block", rect_z(-10.0, 0.0, 0.0, 40.0, 30.0), DVec3::Z);
        top.boundary_polyline.clear();
        assert!(matches!(
            planar_obstacle_footprint(&face, &top, DVec3::Z),
            PlanarFootprint::Unknown
        ));
        let set = facing_obstacle_set_ex(&face, DVec3::Z, &[face.clone(), top], 10.0, None);
        assert_eq!(set.islands.len(), 1);
        assert!(matches!(set.island_keepout[0], IslandKeepout::Circle));
        let (circles, polys) = set.path_keepouts();
        assert_eq!(circles.len(), 1, "fail-closed circle stays a path keep-out");
        assert!(polys.is_empty());
    }

    #[test]
    fn w13_central_pad_and_boss_stay_kept_out_edge_wall_is_not_central() {
        let face = target();
        let pad = planar(4, "Absatz", rect_z(25.0, 15.0, 35.0, 25.0, 15.0), DVec3::Z);
        let wall_top = planar(
            3,
            "Randblock oben",
            rect_z(-10.0, 0.0, 0.0, 40.0, 30.0),
            DVec3::Z,
        );
        let boss = CamFeature::boss(
            FeatureId(9),
            "Zapfen",
            BodyId(1),
            vec![FaceId(9)],
            dvec3(48.0, 20.0, 13.0),
            DVec3::Z,
            8.0,
            8.0,
            6.0,
            Some(Aabb {
                min: dvec3(44.0, 16.0, 10.0),
                max: dvec3(52.0, 24.0, 16.0),
            }),
            0.95,
        );
        let all = vec![face.clone(), pad, wall_top, boss];
        let set = facing_obstacle_set_ex(&face, DVec3::Z, &all, 10.0, None);
        // U2 model unchanged: islands + central flags.
        assert_eq!(set.islands.len(), 3);
        let by = |n: &str| {
            set.islands
                .iter()
                .position(|i| i.name.starts_with(n))
                .unwrap()
        };
        assert!(set.island_central[by("Absatz")]);
        assert!(!set.island_central[by("Randblock")]);
        assert!(set.island_central[by("Zapfen")]);
        // Path keep-outs: pad + wall as exact polygons, boss keeps its circle.
        let (circles, polys) = set.path_keepouts();
        assert_eq!(circles.len(), 1);
        assert!(circles[0].name.starts_with("Zapfen"));
        let pad_poly = polys
            .iter()
            .find(|p| p.name.starts_with("Absatz"))
            .expect("pad");
        assert_eq!(xy_bounds(&pad_poly.points_world), (25.0, 35.0, 15.0, 25.0));
        let wall = polys
            .iter()
            .find(|p| p.name.starts_with("Randblock"))
            .expect("wall");
        assert_eq!(xy_bounds(&wall.points_world), (-10.0, 0.0, 0.0, 40.0));
    }

    // ---- Fixtures ------------------------------------------------------------

    fn plan(path: &Path) -> (CamEngine, CamSession, crate::cam::session::GuiPlanReport) {
        plan_with(path, false)
    }

    fn plan_with(path: &Path, keep_tilted: bool) -> (CamEngine, CamSession, crate::cam::session::GuiPlanReport) {
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(path, 0.2)
            .unwrap_or_else(|e| panic!("import {}: {e}", path.display()));
        let mut engine = CamEngine::new();
        engine.keep_tilted = keep_tilted;
        engine.run_recognition(&mut doc).expect("recognize");
        let mut cam = CamSession::new();
        let report = cam
            .run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .expect("pipeline");
        (engine, cam, report)
    }

    /// Feed points of the op's path in cut-local XY, and whether any lies in a
    /// W1.3 keep-out (independent rebuild of the job keep-outs).
    fn feeds_and_violations(
        engine: &CamEngine,
        cam: &CamSession,
        op_id: crate::scene::object_id::OperationId,
    ) -> (Vec<(f64, f64)>, usize) {
        let op = engine.operation(op_id).unwrap();
        let tid = op.toolpath_id.expect("path");
        let tools: Vec<_> = cam.tools.values().cloned().collect();
        let job = engine
            .toolpath_jobs(&tools, cam.stock.as_ref())
            .into_iter()
            .find(|j| j.operation_id == op_id)
            .expect("job");
        let frame = cut_frame_for_job(&job);
        // Clearing with the adaptive core passes over an island above its
        // top (obstacle height) — also the roughing layers of a Planfräsen;
        // everything else keeps every keep-out.
        let face_roughing = job.operation_kind == OperationKind::FaceMilling && job.face_rough_job.is_some();
        let kos: Vec<(crate::cam::toolpath_gen::keepout::KeepOut, f64)> =
            if crate::cam::toolpath_gen::keepout::clears_over_island_tops(&job) || face_roughing {
                crate::cam::toolpath_gen::keepout::keepouts_xy_frame_heights(&job, &frame)
            } else {
                keepouts_xy_frame(&job, &frame).into_iter().map(|k| (k, f64::INFINITY)).collect()
            };
        let tp = &cam.toolpaths[&tid];
        let local: Vec<(f64, f64, f64)> = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .map(|p| {
                let d = p.position - frame.origin;
                (d.dot(frame.x), d.dot(frame.y), d.dot(frame.z))
            })
            .collect();
        let bad = local
            .iter()
            .filter(|&&(x, y, z)| {
                kos.iter().any(|(k, h)| z < h - 1e-6 && inside_keepout(x, y, std::slice::from_ref(k)))
            })
            .count();
        (local.iter().map(|&(x, y, _)| (x, y)).collect(), bad)
    }

    fn tilted_f10(deg: u32) {
        let p =
            Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("testdata/phase8/tilt_{deg}.step"));
        let (engine, cam, _r) = plan_with(&p, true);
        let face = engine
            .features
            .iter()
            .find(|f| f.kind == FeatureKind::PlanarFace && f.name.ends_with("F10"))
            .expect("F10");
        let op = engine
            .operations
            .iter()
            .find(|o| o.feature_id == face.id && o.kind == OperationKind::FaceMilling)
            .expect("facing op");
        let tool = cam.tools[&op.tool_id.expect("tool")].clone();
        let tp = &cam.toolpaths[&op.toolpath_id.expect("path")];
        let wall_gap =
            10.0 + tool.diameter * 0.5 + crate::cam::material_side::VOID_RADIAL_MARGIN_MM;
        // The layer on the face plane within the face's own tool-centre
        // region (the roughing layers above it clear the stock over the wall
        // top; the adaptive core moves along the stock edge on the extended
        // plane, above the part — checked by the keep-outs and 14.28).
        let tools: Vec<_> = cam.tools.values().cloned().collect();
        let job = engine
            .toolpath_jobs(&tools, cam.stock.as_ref())
            .into_iter()
            .find(|j| j.operation_id == op.id)
            .expect("job");
        let frame = cut_frame_for_job(&job);
        let region = crate::cam::toolpath_gen::face_region_polygon(&job, &frame);
        let in_poly = |x: f64, y: f64, poly: &[(f64, f64)]| {
            let mut inside = false;
            for i in 0..poly.len() {
                let (a, c) = (poly[i], poly[(i + 1) % poly.len()]);
                if (a.1 > y) != (c.1 > y) && x < a.0 + (y - a.1) * (c.0 - a.0) / (c.1 - a.1) {
                    inside = !inside;
                }
            }
            inside
        };
        let feed_x: Vec<f64> = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed && (p.position - frame.origin).dot(frame.z).abs() < 1e-3)
            .filter(|p| {
                let d = p.position - frame.origin;
                in_poly(d.dot(frame.x), d.dot(frame.y), &region)
            })
            .map(|p| p.position.x)
            .collect();
        let xmin = feed_x.iter().copied().fold(f64::INFINITY, f64::min);
        // Wall F9 at x=10 stays kept out (tool centre ≥ r + margin) …
        assert!(
            xmin >= wall_gap - 1e-6,
            "tilt {deg}: xmin {xmin} < {wall_gap}"
        );
        // … and the free face next to it is machined (not blocked by a 35 mm disk).
        assert!(
            xmin <= wall_gap + 1.0,
            "tilt {deg}: free area left out, xmin {xmin}"
        );
        let (_, bad) = feeds_and_violations(&engine, &cam, op.id);
        assert_eq!(bad, 0, "tilt {deg}: feed inside keep-out");
    }

    #[test]
    fn w13_tilt_45_f10_free_area_machined_wall_kept_out() {
        tilted_f10(45);
    }

    /// F10 of the part tilted by 30° or 45° is slanted to the 3-axis spindle:
    /// it is step milled with a vertical spindle (2026-12-18), not faced along
    /// its normal.
    #[test]
    fn w13_tilted_f10_is_step_milled() {
        for deg in [30, 45] {
            step_milled_f10(deg);
        }
    }

    fn step_milled_f10(deg: u32) {
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("testdata/phase8/tilt_{deg}.step"));
        let (engine, _cam, _r) = plan(&p);
        let face = engine
            .features
            .iter()
            .find(|f| f.kind == FeatureKind::PlanarFace && f.name.ends_with("F10"))
            .expect("F10");
        let ops: Vec<_> = engine.operations.iter().filter(|o| o.feature_id == face.id).collect();
        // And a 3D finishing of its stairs after it (2026-12-23).
        assert_eq!(ops.iter().map(|o| o.kind).collect::<Vec<_>>(), [OperationKind::StepMilling, OperationKind::ThreeDFinishing]);
        assert!((ops[0].approach - DVec3::Z).length() < 1e-9, "{:?}", ops[0].approach);
    }

    #[test]
    fn w13_gallery_inclined_face_is_step_milled() {
        let (engine, _cam, report) = plan(Path::new(
            concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"),
        ));
        // The 28° corner face F12 (was the 62° face F37 of the old corner).
        let f37 = engine
            .features
            .iter()
            .find(|f| f.name.ends_with("F12"))
            .expect("F12");
        let ops: Vec<_> = engine.operations.iter().filter(|o| o.feature_id == f37.id).collect();
        // 28° to the 3-axis spindle: step milled with a vertical spindle
        // (2026-12-18) instead of faced along its normal (export refused),
        // no Stock-Räumen ahead of it.
        // And a 3D finishing of its stairs after it (2026-12-23).
        assert_eq!(ops.iter().map(|o| o.kind).collect::<Vec<_>>(), [OperationKind::StepMilling, OperationKind::ThreeDFinishing]);
        assert!((ops[0].approach - DVec3::Z).length() < 1e-9, "{:?}", ops[0].approach);
        // M33: +Senkstufe Ø14 rough/finish + its bore (was 19).
        // M36: −Innenkontur 26 (rejected by the engagement guard: wall cut).
        // M57: no end-mill plunge for the Ø6 bore under the Ø14 step — 20.
        // M70: +1 — the Ø10×25 bore is helix bored with an end mill — 21.
        // The facing of F5 had nothing left behind the clearing — 20; with the
        // finishing allowance (0.3 mm) it takes the rest the clearing leaves — 21.
        // Without a holder a milling cutter has no length limit: the Ø6 bore
        // under the Ø14 step is helix bored (or drilled to size) — 22.
        // The Ø12×4 step (one occupancy column) is no "unsichere Geometrie"
        // any more: its rough + finish and the bore under it — 25.
        // Planfräsen roughs its overhang itself: no Stock-Räumen ahead of
        // F5 and F37 (the two with a path) — 23.
        // Taschenfräsen in one operation: 7 finishing paths fewer — 16.
        // Bohrungsgrund planen of the Ø8 blind hole (2026-12-08) — 17.
        // Step milling F12 needs the B-Rep, which this headless pipeline has
        // not: no path for it — 16.
        // Ecken nacharbeiten of four pockets (2027-01-01) — 20.
        assert_eq!(report.toolpaths, 20, "{}", report.status_line());
    }
}

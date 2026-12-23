//! Planar face features from B-Rep surface classification.

use crate::cad::geometry::CadDocument;
use crate::cad::surface_query::classify_document_surfaces;
use crate::cad::topology_query::face_wire_polylines;
use crate::cam::feature::CamFeature;
use crate::cam::feature_recognition::wire_poly::{DEFAULT_CHORD_TOL_MM, fit_circle_polyline};
use crate::scene::object_id::{FeatureId, IdGenerator};
use glam::DVec3;

/// Project polyline into the face plane and return (extent_u, extent_v) from real points.
fn polyline_plane_extents(poly: &[DVec3], normal: DVec3) -> Option<(f64, f64)> {
    if poly.len() < 3 {
        return None;
    }
    let n = normal.normalize_or_zero();
    if n.length_squared() < 1e-12 {
        return None;
    }
    let origin = poly[0];
    let mut x_hat = if n.z.abs() < 0.9 {
        n.cross(DVec3::Z).normalize_or_zero()
    } else {
        n.cross(DVec3::X).normalize_or_zero()
    };
    if x_hat.length_squared() < 1e-12 {
        return None;
    }
    let y_hat = n.cross(x_hat).normalize_or_zero();
    if y_hat.length_squared() < 1e-12 {
        x_hat = n.cross(DVec3::Y).normalize_or_zero();
        if x_hat.length_squared() < 1e-12 {
            return None;
        }
    }
    let y_hat = n.cross(x_hat).normalize_or_zero();
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    for p in poly {
        let d = *p - origin;
        let u = d.dot(x_hat);
        let v = d.dot(y_hat);
        u_min = u_min.min(u);
        u_max = u_max.max(u);
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }
    if !u_min.is_finite() || !v_min.is_finite() {
        return None;
    }
    Some((u_max - u_min, v_max - v_min))
}

/// Classify surfaces and emit one planar-face feature per planar B-Rep face.
pub fn recognize_planar_faces(
    doc: &mut CadDocument,
    ids: &mut IdGenerator,
) -> Result<Vec<CamFeature>, String> {
    let (_classified, _planar) = classify_document_surfaces(doc).map_err(|e| e.to_string())?;

    let mut features = Vec::new();
    for body in &doc.bodies {
        for face in &body.faces {
            if !face.surface_kind.is_planar() {
                continue;
            }
            let id = FeatureId(ids.next());
            let name = t!("recognition.planar", face = face.id.0);
            let confidence = if face.plane_origin.is_some() {
                0.95
            } else {
                0.75
            };
            let mut feat = CamFeature::planar_face(
                id,
                name,
                body.id,
                face.id,
                face.center,
                face.normal,
                face.area.max(0.0),
                face.bounding_box,
                confidence,
            );
            feat.edge_ids = face.edge_ids.clone();
            feat.covered_above = super::graph::covered_from_above(face, body);

            // Prefer OCCT wire tessellation (correct outer/inner order) over
            // CadEdge index chaining, which can disagree with Shape::edges() order.
            if let Ok((outer, inners)) =
                face_wire_polylines(body, face.local_index, DEFAULT_CHORD_TOL_MM)
            {
                if outer.len() >= 3 {
                    feat.boundary_polyline = outer;
                    feat.inner_boundary_polylines = inners;
                }
            }

            if feat.boundary_polyline.len() >= 3 {
                if let Some((_c, r)) = fit_circle_polyline(&feat.boundary_polyline, 0.03) {
                    if feat.inner_boundary_polylines.is_empty() {
                        let d = 2.0 * r;
                        feat.dimensions.primary = d;
                        feat.dimensions.secondary = d;
                    } else if let Some((_ic, ir)) =
                        fit_circle_polyline(&feat.inner_boundary_polylines[0], 0.03)
                    {
                        feat.dimensions.primary = 2.0 * r;
                        feat.dimensions.secondary = 2.0 * ir;
                    } else {
                        feat.dimensions.primary = 2.0 * r;
                        feat.dimensions.secondary = 2.0 * r;
                    }
                } else if let Some((a, b)) =
                    polyline_plane_extents(&feat.boundary_polyline, face.normal)
                {
                    // Extents from actual wire geometry — not face AABB (Phase 7 / F8).
                    feat.dimensions.primary = a.max(b);
                    feat.dimensions.secondary = a.min(b);
                } else {
                    feat.geometry_uncertain = true;
                }
            }
            features.push(feat);
        }
    }
    Ok(features)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::feature::FeatureKind;
    use crate::cam::feature_recognition::wire_poly::{fit_circle_polyline, max_chordal_deviation};
    use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath_gen::{CutFrame, face_region_polygon};
    use crate::cam::toolpath_job::{FeatureJobSnapshot, ToolpathJobSpec};
    use crate::cam::wcs::WcsFrame;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{OperationId, ToolId};
    use glam::{DVec3, dvec3};
    use std::path::PathBuf;

    #[test]
    fn box_step_yields_six_planar_features() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/box.step");
        assert!(path.exists(), "missing vendored STEP: {}", path.display());
        let importer = StepImporter::new(OcctKernel::new());
        let (mut doc, _scene) = importer.import(&path, 0.5).expect("import");
        let _ = crate::cad::topology_query::enrich_document_topology(&mut doc);
        let mut ids = IdGenerator::new();
        let feats = recognize_planar_faces(&mut doc, &mut ids).expect("recognize");
        assert_eq!(
            feats.len(),
            6,
            "expected 6 planar faces, got {}",
            feats.len()
        );
        assert!(feats.iter().all(|f| f.kind == FeatureKind::PlanarFace));
        assert!(feats.iter().all(|f| f.confidence >= 0.9));
        for f in &feats {
            assert!(
                f.boundary_polyline.len() >= 4,
                "{} missing boundary (len={})",
                f.name,
                f.boundary_polyline.len()
            );
            // Box faces are rectangular: circle fit with tight residual must fail.
            assert!(
                fit_circle_polyline(&f.boundary_polyline, 0.01).is_none(),
                "{} unexpectedly circular (primary={})",
                f.name,
                f.dimensions.primary
            );
        }
    }

    #[test]
    fn bolted_flange_top_is_circular_not_aabb() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut ids = IdGenerator::new();
        let report = crate::cam::feature_recognition::recognize_features(&mut doc, &mut ids)
            .expect("recognize");
        let top = report
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::PlanarFace && f.orientation.z > 0.9)
            .max_by(|a, b| {
                a.dimensions
                    .primary
                    .partial_cmp(&b.dimensions.primary)
                    .unwrap()
            })
            .expect("top planar");
        assert!(
            top.boundary_polyline.len() >= 8,
            "circular face must have tessellated contour, got {}",
            top.boundary_polyline.len()
        );
        let (c, r) = fit_circle_polyline(&top.boundary_polyline, 0.05).expect("outer circle");
        assert!((r - 50.0).abs() < 1.0, "flange outer R≈50, got {r}");
        assert!((top.dimensions.primary - 100.0).abs() < 2.0, "Ø from 2R");
        let chord = max_chordal_deviation(&top.boundary_polyline, c, r);
        assert!(chord <= 0.15, "chordal {chord}");

        let job = ToolpathJobSpec {
            adaptive_profile: false,
            helix_bore: false,
            rest_finish: false,
            tool_anyway: None,
            start_depth: None,
            dogbone: false,
            tabs: None,
            entry: Default::default(),
            operation_id: OperationId(1),
            operation_kind: OperationKind::FaceMilling,
            rough_finish: RoughFinish::Rough,
            feature: FeatureJobSnapshot::from_feature(top),
            tool_id: ToolId(1),
            tool: CuttingToolSpec::end_mill(ToolId(1), "EM6", 6.0),
            setup_id: None,
            wcs: WcsFrame::default(),
            stock_aabb: Some(Aabb {
                min: dvec3(-80.0, -80.0, -5.0),
                max: dvec3(80.0, 80.0, 20.0),
            }),
            stock_round: None,
            floor_allowance: 0.0,
            finish: Default::default(),
            depth: 0.5,
            clearance: 5.0,
            stepdown: 1.0,
            stepover: 3.0,
            feed_rate: 500.0,
            spindle_rpm: 6000.0,
            approach: DVec3::Z,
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
        };
        let frame = CutFrame::from_approach(job.feature.position, job.approach);
        let region = face_region_polygon(&job, &frame);
        let lead = job.tool.diameter * 0.5 + 0.5;
        let corner_r = 50.0_f64 * std::f64::consts::SQRT_2;
        let mut max_reg_r = 0.0_f64;
        for &(x, y) in &region {
            max_reg_r = max_reg_r.max((x * x + y * y).sqrt());
        }
        assert!(
            max_reg_r < corner_r - 1.0,
            "region must be circular not AABB corner, max_r={max_reg_r}"
        );
        assert!(max_reg_r < 50.0 + lead + 2.0);
    }

    #[test]
    fn cylinder_hole_recognition_unchanged() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut ids = IdGenerator::new();
        let report = crate::cam::feature_recognition::recognize_features(&mut doc, &mut ids)
            .expect("recognize");
        assert_eq!(report.hole_count, 7);
        let center = report
            .features
            .iter()
            .find(|f| f.kind == FeatureKind::Hole && (f.dimensions.primary - 24.0).abs() < 1.0)
            .expect("Ø24 bore");
        assert!((center.dimensions.primary - 24.0).abs() < 0.5);
    }

    #[test]
    fn flange_plate_has_inner_wires_separated() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut ids = IdGenerator::new();
        let report =
            crate::cam::feature_recognition::recognize_features(&mut doc, &mut ids).unwrap();
        let top = report
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::PlanarFace && f.orientation.z > 0.9)
            .max_by(|a, b| {
                a.boundary_polyline
                    .len()
                    .cmp(&b.boundary_polyline.len())
                    .then(
                        a.dimensions
                            .primary
                            .partial_cmp(&b.dimensions.primary)
                            .unwrap(),
                    )
            })
            .expect("plate");
        let (oc, or) = fit_circle_polyline(&top.boundary_polyline, 0.05).expect("outer");
        assert!((or - 50.0).abs() < 1.5);
        // Plate face includes hub bore / bolt openings as inner wires.
        assert!(
            !top.inner_boundary_polylines.is_empty(),
            "ring/plate must keep inner wires separate from outer"
        );
        for inner in &top.inner_boundary_polylines {
            if let Some((ic, ir)) = fit_circle_polyline(inner, 0.05) {
                assert!(ir < or - 1.0, "inner R={ir} must be inside outer R={or}");
                assert!((ic - oc).length() < or);
            }
        }
    }
}

//! Stable material-side identities and geometry epochs (Phase 14.26 / 14.26.1).
//!
//! Separation of concerns:
//! - [`CamFeature::stable_key`] — feature **identity** (topology / face locals)
//! - [`MaterialSideId`] — identity of one material-side / inner region
//! - [`GeometryEpoch`] — **version** of geometric state used for cache invalidation

use crate::cam::feature::{CamFeature, ChamferGeom, FeatureDimensions, FeatureThread, HoleStep, WrapGeom};
use crate::cam::turning::TurnProfile;
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};

/// Version of the feature set, by its content: any change of a feature gives
/// another one. Only [`Self::from_features`] makes it, so that no counter can
/// stand in for it (those are
/// [`crate::cam::geometry_snapshot::SessionDerivationSeq`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub struct GeometryEpoch(u64);

impl GeometryEpoch {
    /// Deterministic fingerprint of the feature set (order-independent): all
    /// that recognition or the user set, unrounded. Not in it: the machining
    /// status and the evaluated tilt, which planning writes back.
    pub fn from_features(features: &[CamFeature]) -> Self {
        let mut rows: Vec<(String, u64, usize)> = features
            .iter()
            .enumerate()
            .map(|(i, f)| (feature_sort_key(f), f.id.0, i))
            .collect();
        rows.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));

        let mut h = DefaultHasher::new();
        "GeometryEpoch.v3".hash(&mut h);
        rows.len().hash(&mut h);
        for (_, _, idx) in &rows {
            let f = &features[*idx];
            hash_feature(&mut h, f);
            f.enabled.hash(&mut h);
            std::mem::discriminant(&f.recognition).hash(&mut h);
        }
        Self(h.finish())
    }

    /// The same of one feature, without whether it is switched on: what a
    /// path was made from is compared with (`CamSession::path_features`).
    pub fn of_feature(feature: &CamFeature) -> Self {
        let mut h = DefaultHasher::new();
        hash_feature(&mut h, feature);
        Self(h.finish())
    }

    #[cfg(test)]
    pub fn is_compatible(self, other: Self) -> bool {
        self.0 == other.0
    }

    #[cfg(test)]
    pub fn of_test(v: u64) -> Self {
        Self(v)
    }

    #[cfg(test)]
    pub fn value(self) -> u64 {
        self.0
    }
}

fn feature_sort_key(f: &CamFeature) -> String {
    if f.stable_key.is_empty() {
        format!("id:{}", f.id.0)
    } else {
        f.stable_key.clone()
    }
}

/// Every field of the feature, bit by bit, but its status. All structs are taken apart without
/// `..`: a new field does not compile until it is hashed here, or named as one
/// that is not geometry.
fn hash_feature<H: Hasher>(h: &mut H, f: &CamFeature) {
    let CamFeature {
        id,
        kind,
        name,
        body_id,
        face_ids,
        edge_ids,
        bounds,
        position,
        orientation,
        dimensions,
        confidence,
        // The status: excluding a feature sets both. `from_features` adds them.
        recognition: _,
        enabled: _,
        // Written by planning, not read back as geometry.
        machining: _,
        hole_kind,
        stable_key,
        hole_steps,
        island_face_ids,
        boundary_polyline,
        inner_boundary_polylines,
        // As `machining`: follows from `orientation` and the tool axis.
        tilt_to_axis_deg: _,
        has_draft_walls,
        taper_angle_deg,
        counterbore_step,
        geometry_uncertain,
        covered_above,
        follow_lines,
        dimension_origin,
        imported_dimension_origin,
        imported_dimensions,
        chamfer,
        step_thread,
        round_bottom_radius,
        flat_floor,
        wrap,
        inner_contour,
        // Where the browser lists it.
        picked: _,
        // How the outlines hashed above were drawn.
        drawn: _,
    } = f;
    id.0.hash(h);
    body_id.0.hash(h);
    stable_key.hash(h);
    // Names carry meaning (outer contour, islands).
    name.hash(h);
    std::mem::discriminant(kind).hash(h);
    std::mem::discriminant(hole_kind).hash(h);
    std::mem::discriminant(dimension_origin).hash(h);
    std::mem::discriminant(imported_dimension_origin).hash(h);
    (geometry_uncertain, has_draft_walls, covered_above, follow_lines, flat_floor, inner_contour).hash(h);
    face_ids.hash(h);
    edge_ids.hash(h);
    island_face_ids.hash(h);
    counterbore_step.hash(h);

    hash_vec3(h, *position);
    hash_vec3(h, *orientation);
    hash_dimensions(h, dimensions);
    hash_f64(h, *confidence);
    hash_opt(h, bounds, |h, bb| {
        hash_vec3(h, bb.min);
        hash_vec3(h, bb.max);
    });
    hash_opt(h, taper_angle_deg, |h, v| hash_f64(h, *v));
    hash_opt(h, round_bottom_radius, |h, v| hash_f64(h, *v));
    hash_opt(h, imported_dimensions, hash_dimensions);
    // Steps in stored order (authoritative largest-first).
    hash_all(h, hole_steps, |h, HoleStep { diameter, depth }| {
        hash_f64(h, *diameter);
        hash_f64(h, *depth);
    });
    hash_all(h, boundary_polyline, |h, p| hash_vec3(h, *p));
    hash_all(h, inner_boundary_polylines, |h, inner| hash_all(h, inner, |h, p| hash_vec3(h, *p)));
    hash_opt(h, chamfer, |h, c| {
        let ChamferGeom { part_inside, model_width, model_half_angle_deg, open } = c;
        (part_inside, open).hash(h);
        hash_opt(h, model_width, |h, v| hash_f64(h, *v));
        hash_opt(h, model_half_angle_deg, |h, v| hash_f64(h, *v));
    });
    hash_opt(h, step_thread, |h, t| {
        let FeatureThread { series, nominal_d, pitch, pitch_assumed, internal, length, text, class, modeled_d, right_hand } = t;
        std::mem::discriminant(series).hash(h);
        (pitch_assumed, internal, text, class).hash(h);
        hash_f64(h, *nominal_d);
        hash_f64(h, *pitch);
        hash_f64(h, *length);
        hash_opt(h, modeled_d, |h, v| hash_f64(h, *v));
        // Only where it differs: the identity of all others stays.
        if !right_hand {
            right_hand.hash(h);
        }
    });
    hash_opt(h, wrap, |h, w| {
        let WrapGeom { axis_point, axis_dir, e1, floor_radius, outer_radius, full_round, rings, mantle, profile, flanks, flank_deg, tube_end } = w;
        hash_vec3(h, *axis_point);
        hash_vec3(h, *axis_dir);
        hash_vec3(h, *e1);
        hash_f64(h, *floor_radius);
        hash_f64(h, *outer_radius);
        (full_round, mantle, flanks).hash(h);
        hash_opt(h, flank_deg, |h, v| hash_f64(h, *v));
        hash_all(h, rings, |h, ring| hash_all(h, ring, hash_pair));
        hash_opt(h, profile, |h, p| {
            let TurnProfile { pts, round } = p;
            hash_all(h, pts, hash_pair);
            hash_all(h, round, hash_pair);
        });
        // Only where there is one: the identity of all others stays.
        if !tube_end.is_empty() {
            hash_all(h, tube_end, |h, e| {
                let crate::cam::tube_end::TubeEdge { radius, points } = e;
                hash_f64(h, *radius);
                hash_all(h, points, hash_pair);
            });
        }
    });
}

fn hash_dimensions<H: Hasher>(h: &mut H, d: &FeatureDimensions) {
    let FeatureDimensions { primary, secondary, depth } = d;
    hash_f64(h, *primary);
    hash_f64(h, *secondary);
    hash_f64(h, *depth);
}

/// The number of items, then the items.
fn hash_all<H: Hasher, T>(h: &mut H, items: &[T], one: impl Fn(&mut H, &T)) {
    items.len().hash(h);
    for x in items {
        one(h, x);
    }
}

fn hash_opt<H: Hasher, T>(h: &mut H, v: &Option<T>, one: impl Fn(&mut H, &T)) {
    v.is_some().hash(h);
    if let Some(x) = v {
        one(h, x);
    }
}

fn hash_pair<H: Hasher>(h: &mut H, p: &(f64, f64)) {
    hash_f64(h, p.0);
    hash_f64(h, p.1);
}

fn hash_vec3<H: Hasher>(h: &mut H, v: DVec3) {
    hash_f64(h, v.x);
    hash_f64(h, v.y);
    hash_f64(h, v.z);
}

/// The value itself, unrounded; −0 and 0 are the same number.
fn hash_f64<H: Hasher>(h: &mut H, v: f64) {
    (if v == 0.0 { 0.0 } else { v }).to_bits().hash(h);
}

/// Stable identity for a classified material-side region (inner / boss / hole mouth).
///
/// Bound to parent feature `stable_key` (or FeatureId fallback) and a quantized
/// geometric fingerprint — **not** to OCCT exploration order alone.
///
/// This is an **identity**, not a geometry version. Geometry changes that keep
/// the same centre/radius quanta may keep the same id; [`GeometryEpoch`] still
/// invalidates caches when other parameters (depth, axis, steps, …) change.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct MaterialSideId(pub String);

impl MaterialSideId {
    #[cfg(test)]
    pub fn as_str(&self) -> &str {
        &self.0
    }

    /// Build from parent feature + optional circle fit + inner index (tie-break only).
    pub fn from_inner(
        parent: &CamFeature,
        center: Option<DVec3>,
        radius: Option<f64>,
        inner_index: usize,
    ) -> Self {
        let parent_key = if parent.stable_key.is_empty() {
            format!("fid:{}", parent.id.0)
        } else {
            parent.stable_key.clone()
        };
        let geo = match (center, radius) {
            (Some(c), Some(r)) => format!(
                "c{:.3},{:.3},{:.3}:r{:.3}",
                quantize_mm(c.x),
                quantize_mm(c.y),
                quantize_mm(c.z),
                quantize_mm(r)
            ),
            _ => format!("poly#{inner_index}"),
        };
        Self(format!("ms:{parent_key}:{geo}"))
    }
}

fn quantize_mm(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::feature::{CamFeature, FeatureKind, HoleKind, HoleStep};
    use crate::cam::material_side::MaterialSideIndex;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId};
    use glam::dvec3;

    fn face(id: u64, key: &str, inners: usize) -> CamFeature {
        let mut f = CamFeature::planar_face(
            FeatureId(id),
            "f",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            100.0,
            None,
            1.0,
        );
        f.stable_key = key.into();
        f.kind = FeatureKind::PlanarFace;
        f.hole_kind = HoleKind::Unknown;
        for i in 0..inners {
            let c = dvec3(i as f64 * 10.0, 0.0, 0.0);
            f.inner_boundary_polylines.push(circle_poly(c, 5.0));
        }
        f
    }

    fn circle_poly(c: DVec3, r: f64) -> Vec<DVec3> {
        (0..16)
            .map(|i| {
                let a = (i as f64) * std::f64::consts::TAU / 16.0;
                c + dvec3(a.cos() * r, a.sin() * r, 0.0)
            })
            .collect()
    }

    fn hole_feat(id: u64, c: DVec3, d: f64, depth: f64, axis: DVec3) -> CamFeature {
        let mut h = CamFeature::hole(
            FeatureId(id),
            "h",
            BodyId(1),
            FaceId(id),
            c,
            axis,
            d,
            depth,
            None,
            HoleKind::Through,
            0.9,
        );
        h.stable_key = format!("b1.hole{{{id}}}");
        h
    }

    #[test]
    fn epoch_order_independent() {
        let a = vec![face(1, "b1.f{0}", 2), face(2, "b1.f{1}", 0)];
        let b = vec![face(2, "b1.f{1}", 0), face(1, "b1.f{0}", 2)];
        assert_eq!(
            GeometryEpoch::from_features(&a),
            GeometryEpoch::from_features(&b)
        );
    }

    #[test]
    fn epoch_invalidates_on_inner_count() {
        let a = vec![face(1, "b1.f{0}", 1)];
        let b = vec![face(1, "b1.f{0}", 2)];
        assert_ne!(
            GeometryEpoch::from_features(&a),
            GeometryEpoch::from_features(&b)
        );
    }

    #[test]
    fn epoch_invalidates_radius_same_counts() {
        let mut a = vec![
            face(1, "b1.f{0}", 1),
            hole_feat(2, dvec3(0.0, 0.0, 0.0), 10.0, 20.0, DVec3::Z),
        ];
        a[0].inner_boundary_polylines = vec![circle_poly(dvec3(0.0, 0.0, 0.0), 5.0)];
        let mut b = a.clone();
        b[1].dimensions.primary = 12.0; // diameter change, counts unchanged
        assert_eq!(
            a[0].inner_boundary_polylines.len(),
            b[0].inner_boundary_polylines.len()
        );
        assert_eq!(a[1].hole_steps.len(), b[1].hole_steps.len());
        assert_ne!(
            GeometryEpoch::from_features(&a),
            GeometryEpoch::from_features(&b)
        );
    }

    #[test]
    fn epoch_stable_when_unchanged() {
        let a = vec![
            face(1, "b1.f{0}", 1),
            hole_feat(2, dvec3(0.0, 0.0, 0.0), 10.0, 20.0, DVec3::Z),
        ];
        assert_eq!(
            GeometryEpoch::from_features(&a),
            GeometryEpoch::from_features(&a)
        );
    }

    #[test]
    fn cache_cleared_after_geometry_change_same_counts() {
        let mut feats = vec![
            face(1, "b1.f{0}", 1),
            hole_feat(2, dvec3(0.0, 0.0, 0.0), 10.0, 20.0, DVec3::Z),
        ];
        feats[0].inner_boundary_polylines = vec![circle_poly(dvec3(0.0, 0.0, 0.0), 5.0)];
        let mut idx = MaterialSideIndex::from_features(&feats);
        let before = idx.classify_face_owned(&feats[0], DVec3::Z, &feats);
        assert!(!before.is_empty());
        let epoch_before = idx.epoch;

        // Same face/inner/step counts; change hole depth only.
        feats[1].dimensions.depth = 8.0;
        assert!(!idx.is_valid_for(&feats));
        idx.ensure_epoch(&feats);
        assert_ne!(idx.epoch, epoch_before);
        assert!(
            idx.entries_for_parent(feats[0].id).is_empty(),
            "stale cache entries must be gone after ensure_epoch"
        );
        let after = idx.classify_face_owned(&feats[0], DVec3::Z, &feats);
        assert_eq!(after.len(), before.len());
        assert_eq!(after[0].epoch, idx.epoch);
        assert_ne!(after[0].epoch, epoch_before);
    }

    #[test]
    fn material_side_id_stable_for_same_circle() {
        let f = face(1, "b1.f{0}", 0);
        let id1 = MaterialSideId::from_inner(&f, Some(dvec3(1.0, 2.0, 3.0)), Some(5.0), 0);
        let id2 = MaterialSideId::from_inner(&f, Some(dvec3(1.0, 2.0, 3.0)), Some(5.0), 99);
        assert_eq!(id1, id2);
    }

    #[test]
    fn epoch_invalidates_step_radius_same_step_count() {
        let mut a = hole_feat(2, dvec3(0.0, 0.0, 0.0), 8.0, 15.0, DVec3::Z);
        a.hole_steps = vec![HoleStep {
            diameter: 16.0,
            depth: 3.0,
        }];
        let mut b = a.clone();
        b.hole_steps[0].diameter = 18.0;
        assert_eq!(a.hole_steps.len(), b.hole_steps.len());
        assert_ne!(
            GeometryEpoch::from_features(&[a]),
            GeometryEpoch::from_features(&[b])
        );
    }

    /// A feature with every field set to something.
    fn full_feature() -> CamFeature {
        use crate::cam::feature::{ChamferGeom, FeatureDimensions, FeatureThread, WrapGeom};
        use crate::cam::turning::TurnProfile;
        use crate::scene::object_id::EdgeId;
        let mut f = face(7, "b1.f1", 2);
        f.edge_ids = vec![EdgeId(3), EdgeId(4)];
        f.bounds = Some(crate::geometry::bounding_box::Aabb { min: dvec3(-1.0, -2.0, -3.0), max: dvec3(1.0, 2.0, 3.0) });
        f.hole_steps = vec![HoleStep { diameter: 9.0, depth: 4.0 }, HoleStep { diameter: 5.0, depth: 12.0 }];
        f.island_face_ids = vec![FaceId(8)];
        f.boundary_polyline = circle_poly(dvec3(1.0, 2.0, 3.0), 20.0);
        f.tilt_to_axis_deg = Some(5.0);
        f.has_draft_walls = true;
        f.taper_angle_deg = Some(7.0);
        f.counterbore_step = Some(FeatureId(9));
        f.geometry_uncertain = true;
        f.covered_above = true;
        f.imported_dimensions = Some(FeatureDimensions { primary: 1.0, secondary: 2.0, depth: 3.0 });
        f.chamfer = Some(ChamferGeom { part_inside: true, model_width: Some(1.5), model_half_angle_deg: Some(45.0), open: true });
        f.step_thread = Some(FeatureThread {
            series: crate::cam::thread::ThreadSeries::default(),
            nominal_d: 8.0,
            pitch: 1.25,
            pitch_assumed: true,
            internal: true,
            length: 10.0,
            text: "M8".into(),
            class: "6H".into(),
            modeled_d: Some(8.0),
            right_hand: false,
        });
        f.round_bottom_radius = Some(3.0);
        f.flat_floor = true;
        f.wrap = Some(WrapGeom {
            axis_point: dvec3(1.0, 2.0, 3.0),
            axis_dir: DVec3::X,
            e1: DVec3::Y,
            floor_radius: 10.0,
            outer_radius: 12.0,
            full_round: true,
            rings: vec![vec![(1.0, 0.1), (2.0, 0.1), (2.0, 0.2)]],
            mantle: Some((true, false)),
            profile: Some(TurnProfile { pts: vec![(0.0, 5.0), (9.0, 6.0)], round: vec![(1.0, 2.0)] }),
            flanks: true,
            flank_deg: Some(60.0),
            tube_end: vec![crate::cam::tube_end::TubeEdge { radius: 9.0, points: vec![(1.0, 0.5), (2.0, 3.0)] }],
        });
        f.inner_contour = true;
        f
    }

    /// Phase 6: whatever changes in a feature changes the epoch — every value
    /// of its document form, one after the other, however small the change.
    #[test]
    fn every_change_of_a_feature_changes_the_epoch() {
        use serde_json::Value;
        /// Paths to all values (also the lists and optional parts themselves).
        fn paths(v: &Value, at: &str, out: &mut Vec<String>) {
            if !at.is_empty() {
                out.push(at.into());
            }
            match v {
                Value::Object(m) => m.iter().for_each(|(k, x)| paths(x, &format!("{at}/{k}"), out)),
                Value::Array(a) => a.iter().enumerate().for_each(|(k, x)| paths(x, &format!("{at}/{k}"), out)),
                _ => {}
            }
        }
        /// Other values to try in place of `v`; the first the type takes counts.
        fn others(v: &Value) -> Vec<Value> {
            match v {
                Value::Bool(b) => vec![(!b).into()],
                Value::Number(n) if n.is_u64() => vec![(n.as_u64().unwrap() + 1).into()],
                // Far below the micrometre the epoch once rounded to.
                Value::Number(n) => vec![(n.as_f64().unwrap() + 1e-7).into()],
                Value::String(s) => ["Slot", "Through", "Manual", "Planned", "Wire", "Unc"]
                    .iter()
                    .filter(|x| *x != s)
                    .map(|x| Value::from(*x))
                    .collect(),
                Value::Array(a) => vec![Value::from(a[..a.len().saturating_sub(1)].to_vec()), Value::Null],
                Value::Object(_) | Value::Null => vec![Value::Null],
            }
        }
        // Planning writes these back (see `hash_feature`).
        const WRITTEN_BACK: [&str; 2] = ["/machining", "/tilt_to_axis_deg"];
        let doc = serde_json::to_value(full_feature()).unwrap();
        let of = |v: &Value| serde_json::from_value::<CamFeature>(v.clone()).ok().map(|f| GeometryEpoch::from_features(&[f]));
        let e0 = of(&doc).unwrap();
        assert_eq!(e0, GeometryEpoch::from_features(&[full_feature()]));
        let mut all = Vec::new();
        paths(&doc, "", &mut all);
        let (mut changed, mut not_optional) = (0usize, Vec::new());
        for p in &all {
            let tried = others(doc.pointer(p).unwrap()).into_iter().find_map(|v| {
                let mut other = doc.clone();
                *other.pointer_mut(p).unwrap() = v;
                of(&other)
            });
            let Some(e) = tried else {
                not_optional.push(p.as_str());
                continue;
            };
            assert_eq!(e == e0, WRITTEN_BACK.contains(&p.as_str()), "{p}");
            changed += 1;
        }
        // Left over: fixed-size parts (their values were changed one by one).
        for p in &not_optional {
            assert!(!doc.pointer(p).unwrap().is_string(), "no other value tried for {p}");
        }
        assert!(changed > 100, "{changed}: {not_optional:?}");
    }

    /// An outline close to a circle is hashed as it is: a notch below the
    /// tolerance of the circle fit still gives another epoch.
    #[test]
    fn a_nearly_round_outline_is_not_hashed_as_a_circle() {
        let a = full_feature();
        let mut b = a.clone();
        b.boundary_polyline[3].x += 0.01;
        assert_ne!(GeometryEpoch::from_features(&[a]), GeometryEpoch::from_features(&[b]));
    }
}

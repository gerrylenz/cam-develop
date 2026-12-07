//! Stable material-side identities and geometry epochs (Phase 14.26 / 14.26.1).
//!
//! Separation of concerns:
//! - [`CamFeature::stable_key`] — feature **identity** (topology / face locals)
//! - [`MaterialSideId`] — identity of one material-side / inner region
//! - [`GeometryEpoch`] — **version** of geometric state used for cache invalidation

use crate::cam::feature::CamFeature;
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};

/// Document-/geometry-bound epoch. Changes when any classification-relevant
/// geometric input changes — not merely topology counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub struct GeometryEpoch(pub u64);

impl GeometryEpoch {
    /// Deterministic fingerprint of the feature set (order-independent).
    ///
    /// Includes geometric parameters that affect material-side classification
    /// (radii, centres, axes, depths, steps, polylines, bounds). A change that
    /// leaves face/inner/step **counts** unchanged still yields a new epoch.
    pub fn from_features(features: &[CamFeature]) -> Self {
        let mut rows: Vec<(String, u64, usize)> = features
            .iter()
            .enumerate()
            .map(|(i, f)| (feature_sort_key(f), f.id.0, i))
            .collect();
        rows.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));

        let mut h = DefaultHasher::new();
        "GeometryEpoch.v2".hash(&mut h);
        rows.len().hash(&mut h);
        for (_, _, idx) in &rows {
            hash_feature_geometry(&mut h, &features[*idx]);
        }
        Self(h.finish())
    }

    pub fn is_compatible(self, other: Self) -> bool {
        self.0 == other.0
    }
}

fn feature_sort_key(f: &CamFeature) -> String {
    if f.stable_key.is_empty() {
        format!("id:{}", f.id.0)
    } else {
        f.stable_key.clone()
    }
}

fn hash_feature_geometry<H: Hasher>(h: &mut H, f: &CamFeature) {
    feature_sort_key(f).hash(h);
    f.id.0.hash(h);
    f.kind.label().hash(h);
    f.hole_kind.label().hash(h);
    f.enabled.hash(h);
    f.geometry_uncertain.hash(h);
    f.body_id.0.hash(h);

    hash_vec3(h, f.position);
    hash_vec3(h, f.orientation);
    hash_f64(h, f.dimensions.primary);
    hash_f64(h, f.dimensions.secondary);
    hash_f64(h, f.dimensions.depth);

    match f.bounds {
        Some(bb) => {
            1u8.hash(h);
            hash_vec3(h, bb.min);
            hash_vec3(h, bb.max);
        }
        None => 0u8.hash(h),
    }

    f.hole_steps.len().hash(h);
    // Steps hashed in stored order (authoritative largest-first); content matters.
    for step in &f.hole_steps {
        hash_f64(h, step.diameter);
        hash_f64(h, step.depth);
    }

    f.inner_boundary_polylines.len().hash(h);
    for inner in &f.inner_boundary_polylines {
        hash_polyline(h, inner);
    }

    hash_polyline(h, &f.boundary_polyline);
}

fn hash_polyline<H: Hasher>(h: &mut H, poly: &[DVec3]) {
    if poly.len() < 3 {
        poly.len().hash(h);
        for p in poly {
            hash_vec3(h, *p);
        }
        return;
    }
    if let Some((c, r)) =
        crate::cam::feature_recognition::wire_poly::fit_circle_polyline(poly, 0.05)
    {
        b"circ".hash(h);
        hash_vec3(h, c);
        hash_f64(h, r);
        // Point count still matters (degenerate vs dense) without double-counting noise.
        poly.len().hash(h);
    } else {
        b"poly".hash(h);
        poly.len().hash(h);
        for p in poly {
            hash_vec3(h, *p);
        }
    }
}

fn hash_vec3<H: Hasher>(h: &mut H, v: DVec3) {
    hash_f64(h, v.x);
    hash_f64(h, v.y);
    hash_f64(h, v.z);
}

fn hash_f64<H: Hasher>(h: &mut H, v: f64) {
    if !v.is_finite() {
        // Fail-closed distinct sentinel — never silently treat as 0.
        "nonfinite".hash(h);
        v.to_bits().hash(h);
        return;
    }
    quantize_mm(v).to_bits().hash(h);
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
}

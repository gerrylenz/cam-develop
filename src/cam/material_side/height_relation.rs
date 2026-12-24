//! Height relation of material vs. Face-Milling target plane (Phase 14.33).
//!
//! Axial basis = CutFrame approach (plan-face normal), **not** unchecked world Z.
//! AABB axial spans are broadphase only — when evidence is missing → [`MaterialHeightRelation::Uncertain`].

use crate::cam::feature::CamFeature;
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Axial clearance / protrusion tolerance [mm] relative to `target_z`.
pub const FACE_HEIGHT_EPS_MM: f64 = 0.35;

/// Where material sits relative to the facing cut plane (`target_z`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MaterialHeightRelation {
    /// Entire axial extent strictly below the plane (toward −approach).
    FullyBelow,
    /// Axial extent crosses the plane.
    Intersects,
    /// Entire axial extent strictly above the plane (toward +approach / tool).
    FullyAbove,
    /// No solid at the plane (through void / empty).
    EmptySpace,
    /// Not proven — fail-closed for facing keep-out decisions.
    Uncertain,
}

impl MaterialHeightRelation {
    pub fn label(self) -> &'static str {
        match self {
            Self::FullyBelow => "FullyBelow",
            Self::Intersects => "Intersects",
            Self::FullyAbove => "FullyAbove",
            Self::EmptySpace => "EmptySpace",
            Self::Uncertain => "Uncertain",
        }
    }

    /// True when geometry is an obstacle at the facing plane, or not proven
    /// to be none.
    pub fn facing_is_obstacle(self) -> bool {
        matches!(self, Self::FullyAbove | Self::Intersects | Self::Uncertain)
    }
}

/// Facing target height in the approach basis: `face.position · â`.
pub fn facing_target_z(face: &CamFeature, approach: DVec3) -> f64 {
    let axis = approach.normalize_or_zero();
    face.position.dot(axis)
}

/// Relate an axial `[lo, hi]` span (projection on unit approach) to `target_z`.
pub fn relate_axial_span(lo: f64, hi: f64, target_z: f64, eps: f64) -> MaterialHeightRelation {
    if !lo.is_finite() || !hi.is_finite() || !target_z.is_finite() {
        return MaterialHeightRelation::Uncertain;
    }
    let (lo, hi) = if lo <= hi { (lo, hi) } else { (hi, lo) };
    if hi <= target_z + eps {
        return MaterialHeightRelation::FullyBelow;
    }
    if lo >= target_z - eps {
        return MaterialHeightRelation::FullyAbove;
    }
    MaterialHeightRelation::Intersects
}

/// Axial min/max of a feature along `approach`: its AABB (broadphase), for a
/// planar face without one its outline or, level, its position; else its
/// depth about its position.
/// `None`: unknown (nothing there, or no numbers).
pub fn feature_axial_span(f: &CamFeature, approach: DVec3) -> Option<(f64, f64)> {
    let axis = approach.normalize_or_zero();
    if axis.length_squared() < 1e-12 {
        return None;
    }
    if !f.position.is_finite() && f.bounds.is_none() {
        return None;
    }
    if let Some(bb) = f.bounds.filter(|b| b.min.is_finite() && b.max.is_finite()) {
        let c = bb.center();
        let h = bb.size() * 0.5;
        let mid = c.dot(axis);
        let ext = h.x * axis.x.abs() + h.y * axis.y.abs() + h.z * axis.z.abs();
        Some((mid - ext, mid + ext))
    } else if f.kind == crate::cam::feature::FeatureKind::PlanarFace
        && f.boundary_polyline.len() >= 3
        && f.boundary_polyline.iter().all(|p| p.is_finite())
    {
        Some(f.boundary_polyline.iter().map(|p| p.dot(axis)).fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(v), h.max(v))))
    } else if f.kind == crate::cam::feature::FeatureKind::PlanarFace
        && f.position.is_finite()
        && f.orientation.normalize_or_zero().dot(axis).abs() > 1.0 - 1e-9
    {
        // Square to the axis: level, as high as its position.
        let c = f.position.dot(axis);
        Some((c, c))
    } else if f.position.is_finite() && f.dimensions.depth.is_finite() && f.dimensions.depth > 1e-9 {
        let c = f.position.dot(axis);
        let half = f.dimensions.depth.max(0.0) * 0.5;
        Some((c - half, c + half))
    } else {
        None
    }
}

/// Relate solid feature geometry to the facing plane of `face`.
///
/// Uses axial span as broadphase evidence. Missing span → [`Uncertain`].
pub fn relate_feature_to_facing_plane(
    face: &CamFeature,
    solid: &CamFeature,
    approach: DVec3,
) -> MaterialHeightRelation {
    let axis = approach.normalize_or_zero();
    if axis.length_squared() < 1e-12 {
        return MaterialHeightRelation::Uncertain;
    }
    let target_z = facing_target_z(face, axis);
    match feature_axial_span(solid, axis) {
        Some((lo, hi)) => relate_axial_span(lo, hi, target_z, FACE_HEIGHT_EPS_MM),
        None => MaterialHeightRelation::Uncertain,
    }
}

/// Protrusion height above the facing plane toward +approach [mm], 0 if none;
/// `None`: unknown.
pub fn protrusion_height_mm(face: &CamFeature, solid: &CamFeature, approach: DVec3) -> Option<f64> {
    let axis = approach.normalize_or_zero();
    let target_z = facing_target_z(face, axis);
    feature_axial_span(solid, axis).map(|(_lo, hi)| (hi - target_z).max(0.0)).filter(|h| h.is_finite())
}

/// Whether solid protrudes into the tool side of the facing plane (obstacle),
/// or its height is unknown.
pub fn protrudes_into_facing(face: &CamFeature, solid: &CamFeature, approach: DVec3) -> bool {
    relate_feature_to_facing_plane(face, solid, approach).facing_is_obstacle()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId};
    use glam::dvec3;

    fn face_at_z(z: f64) -> CamFeature {
        CamFeature::planar_face(
            FeatureId(1),
            "face",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, z),
            DVec3::Z,
            100.0,
            Some(Aabb {
                min: dvec3(-50.0, -50.0, z - 0.5),
                max: dvec3(50.0, 50.0, z + 0.5),
            }),
            1.0,
        )
    }

    fn solid_span(z_lo: f64, z_hi: f64) -> CamFeature {
        let h = (z_hi - z_lo).abs();
        CamFeature::boss(
            FeatureId(2),
            "solid",
            BodyId(1),
            vec![FaceId(2)],
            dvec3(0.0, 0.0, (z_lo + z_hi) * 0.5),
            DVec3::Z,
            20.0,
            20.0,
            h,
            Some(Aabb {
                min: dvec3(-10.0, -10.0, z_lo),
                max: dvec3(10.0, 10.0, z_hi),
            }),
            0.95,
        )
    }

    #[test]
    fn relate_span_fully_below_above_intersect() {
        assert_eq!(
            relate_axial_span(0.0, 5.0, 10.0, 0.35),
            MaterialHeightRelation::FullyBelow
        );
        assert_eq!(
            relate_axial_span(12.0, 20.0, 10.0, 0.35),
            MaterialHeightRelation::FullyAbove
        );
        assert_eq!(
            relate_axial_span(5.0, 15.0, 10.0, 0.35),
            MaterialHeightRelation::Intersects
        );
    }

    #[test]
    fn feature_to_facing_plane_boss_below_and_above() {
        let face = face_at_z(10.0);
        let below = solid_span(0.0, 8.0);
        let above = solid_span(10.0, 22.0);
        assert_eq!(
            relate_feature_to_facing_plane(&face, &below, DVec3::Z),
            MaterialHeightRelation::FullyBelow
        );
        assert!(relate_feature_to_facing_plane(&face, &above, DVec3::Z).facing_is_obstacle());
        assert!(protrudes_into_facing(&face, &above, DVec3::Z));
        assert!(!protrudes_into_facing(&face, &below, DVec3::Z));
    }
}

use crate::geometry::geometry_types::Pose;
use glam::{DMat4, DQuat, DVec3};

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Transform3 {
    pub pose: Pose,
}

impl Transform3 {
    pub fn identity() -> Self {
        Self {
            pose: Pose::default(),
        }
    }

    pub fn from_translation(translation: DVec3) -> Self {
        Self {
            pose: Pose {
                translation,
                ..Pose::default()
            },
        }
    }

    pub fn from_trs(translation: DVec3, rotation: DQuat, scale: DVec3) -> Self {
        Self {
            pose: Pose {
                translation,
                rotation,
                scale,
            },
        }
    }

    pub fn matrix(&self) -> DMat4 {
        self.pose.matrix()
    }

    pub fn translation(&self) -> DVec3 {
        self.pose.translation
    }

    pub fn rotation(&self) -> DQuat {
        self.pose.rotation
    }

    pub fn scale(&self) -> DVec3 {
        self.pose.scale
    }

    /// Local ∘ child  →  parent-space child transform.
    pub fn mul(&self, child: &Transform3) -> Transform3 {
        let m = self.matrix() * child.matrix();
        let (scale, rotation, translation) = m.to_scale_rotation_translation();
        Transform3::from_trs(translation, rotation, scale)
    }

    #[cfg(test)]
    pub fn transform_point(&self, p: DVec3) -> DVec3 {
        self.matrix().transform_point3(p)
    }
}

impl Default for Transform3 {
    fn default() -> Self {
        Self::identity()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;

    #[test]
    fn identity_matrix() {
        let t = Transform3::identity();
        assert_eq!(t.matrix(), DMat4::IDENTITY);
    }

    #[test]
    fn compose_translations() {
        let a = Transform3::from_translation(dvec3(1.0, 0.0, 0.0));
        let b = Transform3::from_translation(dvec3(0.0, 2.0, 0.0));
        let c = a.mul(&b);
        let p = c.transform_point(dvec3(0.0, 0.0, 0.0));
        assert!((p - dvec3(1.0, 2.0, 0.0)).length() < 1e-9);
    }
}

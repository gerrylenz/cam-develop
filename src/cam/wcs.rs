//! Workpiece coordinate systems G54–G59 (3+2 indexed frames).
//!
//! Phase 13.23 — a valid frame is a rigid transform only:
//! `p_world = origin + R * p_wcs`, with `R` orthonormal and `det(R) = +1`.
//! Scaling or shear is rejected. Tool solid geometry is never scaled by a WCS.

use glam::{DMat3, DQuat, DVec3};
use serde::{Deserialize, Serialize};

/// CNC work-offset slot (ISO G54–G59).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum WcsSlot {
    G54,
    G55,
    G56,
    G57,
    G58,
    G59,
}

impl WcsSlot {
    pub const ALL: [WcsSlot; 6] = [
        WcsSlot::G54,
        WcsSlot::G55,
        WcsSlot::G56,
        WcsSlot::G57,
        WcsSlot::G58,
        WcsSlot::G59,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::G54 => "G54",
            Self::G55 => "G55",
            Self::G56 => "G56",
            Self::G57 => "G57",
            Self::G58 => "G58",
            Self::G59 => "G59",
        }
    }

    pub fn index(self) -> usize {
        match self {
            Self::G54 => 0,
            Self::G55 => 1,
            Self::G56 => 2,
            Self::G57 => 3,
            Self::G58 => 4,
            Self::G59 => 5,
        }
    }

    pub fn from_index(i: usize) -> Option<Self> {
        Self::ALL.get(i).copied()
    }
}

impl Default for WcsSlot {
    fn default() -> Self {
        Self::G54
    }
}

/// Explicit workpiece frame: origin + orthonormal basis in CAD world [mm].
///
/// Tool Z for indexed 3+2 equals `orientation * Z` (third column / local Z).
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct WcsFrame {
    pub origin: DVec3,
    /// Rotation taking local (X,Y,Z) into world. Local +Z = tool approach.
    pub orientation: DQuat,
}

impl Default for WcsFrame {
    fn default() -> Self {
        Self {
            origin: DVec3::ZERO,
            orientation: DQuat::IDENTITY,
        }
    }
}

impl WcsFrame {
    /// Rotation matrix whose columns are the local X/Y/Z axes in world.
    pub fn rotation_matrix(&self) -> DMat3 {
        DMat3::from_quat(self.orientation)
    }

    /// `p_wcs = Rᵀ · (p_world − origin)` for a rigid frame.
    pub fn world_to_wcs(&self, world: DVec3) -> DVec3 {
        self.local_from_world(world)
    }

    /// `p_world = origin + R · p_wcs`.
    pub fn wcs_to_world(&self, local: DVec3) -> DVec3 {
        self.world_from_local(local)
    }

    #[cfg(test)]
    /// Direction only: `a_wcs = Rᵀ · a_world`.
    pub fn world_axis_to_wcs(&self, axis: DVec3) -> DVec3 {
        self.orientation.inverse() * axis
    }

    #[cfg(test)]
    /// Direction only: `a_world = R · a_wcs`.
    pub fn wcs_axis_to_world(&self, axis: DVec3) -> DVec3 {
        self.orientation * axis
    }

    /// True when origin is finite and `R` is orthonormal with positive determinant.
    pub fn validate_rigid(&self) -> Result<(), String> {
        if !self.origin.x.is_finite() || !self.origin.y.is_finite() || !self.origin.z.is_finite() {
            return Err("WCS-Ursprung nicht endlich".into());
        }
        if !self.orientation.is_finite() {
            return Err("WCS-Rotation nicht endlich".into());
        }
        let r = self.rotation_matrix();
        let cols = [r.x_axis, r.y_axis, r.z_axis];
        for (i, c) in cols.iter().enumerate() {
            if !c.x.is_finite() || !c.y.is_finite() || !c.z.is_finite() {
                return Err(format!("WCS-Rotationsspalte {i} nicht endlich"));
            }
            let len = c.length();
            if (len - 1.0).abs() > 1e-6 {
                return Err(format!(
                    "WCS-Rotation nicht orthonormal: Spalte {i} hat Länge {len}"
                ));
            }
        }
        if cols[0].dot(cols[1]).abs() > 1e-6
            || cols[0].dot(cols[2]).abs() > 1e-6
            || cols[1].dot(cols[2]).abs() > 1e-6
        {
            return Err("WCS-Rotation enthält Scherung (Spalten nicht orthogonal)".into());
        }
        let det = r.determinant();
        if (det - 1.0).abs() > 1e-6 {
            return Err(format!(
                "WCS-Rotation ist keine eigentliche Drehung (det={det})"
            ));
        }
        Ok(())
    }

    /// Build a frame from an explicit rotation matrix; rejects scale/shear/reflection.
    pub fn try_from_origin_matrix(origin: DVec3, rotation: DMat3) -> Result<Self, String> {
        let probe = Self {
            origin,
            orientation: DQuat::from_mat3(&rotation),
        };
        // Validate the *input* matrix, not only the quat-reconstituted one.
        let cols = [rotation.x_axis, rotation.y_axis, rotation.z_axis];
        for (i, c) in cols.iter().enumerate() {
            if !c.x.is_finite() || !c.y.is_finite() || !c.z.is_finite() {
                return Err(format!("WCS-Rotationsspalte {i} nicht endlich"));
            }
            let len = c.length();
            if (len - 1.0).abs() > 1e-6 {
                return Err(format!(
                    "WCS-Rotation nicht orthonormal: Spalte {i} hat Länge {len}"
                ));
            }
        }
        if cols[0].dot(cols[1]).abs() > 1e-6
            || cols[0].dot(cols[2]).abs() > 1e-6
            || cols[1].dot(cols[2]).abs() > 1e-6
        {
            return Err("WCS-Rotation enthält Scherung (Spalten nicht orthogonal)".into());
        }
        let det = rotation.determinant();
        if (det - 1.0).abs() > 1e-6 {
            return Err(format!(
                "WCS-Rotation ist keine eigentliche Drehung (det={det})"
            ));
        }
        if !origin.x.is_finite() || !origin.y.is_finite() || !origin.z.is_finite() {
            return Err("WCS-Ursprung nicht endlich".into());
        }
        probe.validate_rigid()?;
        Ok(probe)
    }

    pub fn from_origin_z(origin: DVec3, tool_z: DVec3) -> Self {
        let z = tool_z.normalize_or_zero();
        if z.length_squared() < 1e-12 {
            return Self {
                origin,
                orientation: DQuat::IDENTITY,
            };
        }
        let z = if z.z < 0.0 && (z.x.abs() + z.y.abs()) < 1e-9 {
            // Prefer +Z when nearly world -Z for facing from above after flip.
            z
        } else {
            z
        };
        let ref_x = if z.dot(DVec3::X).abs() < 0.9 {
            DVec3::X
        } else {
            DVec3::Y
        };
        let y = z.cross(ref_x).normalize_or_zero();
        let x = y.cross(z).normalize_or_zero();
        let mat = DMat3::from_cols(x, y, z);
        Self {
            origin,
            orientation: DQuat::from_mat3(&mat),
        }
    }

    pub fn tool_axis(&self) -> DVec3 {
        self.orientation * DVec3::Z
    }

    pub fn world_from_local(&self, local: DVec3) -> DVec3 {
        self.origin + self.orientation * local
    }

    pub fn local_from_world(&self, world: DVec3) -> DVec3 {
        self.orientation.inverse() * (world - self.origin)
    }
}

/// Table of six work offsets. Inactive slots keep identity frames.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WcsTable {
    pub frames: [WcsFrame; 6],
    pub active: WcsSlot,
}

impl Default for WcsTable {
    fn default() -> Self {
        Self {
            frames: [WcsFrame::default(); 6],
            active: WcsSlot::G54,
        }
    }
}

impl WcsTable {
    pub fn frame(&self, slot: WcsSlot) -> &WcsFrame {
        &self.frames[slot.index()]
    }

    pub fn frame_mut(&mut self, slot: WcsSlot) -> &mut WcsFrame {
        &mut self.frames[slot.index()]
    }

    pub fn active_frame(&self) -> &WcsFrame {
        self.frame(self.active)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frame_from_z_preserves_axis() {
        let f = WcsFrame::from_origin_z(DVec3::new(1.0, 2.0, 3.0), DVec3::Z);
        let ax = f.tool_axis();
        assert!((ax - DVec3::Z).length() < 1e-9);
        assert_eq!(f.origin, DVec3::new(1.0, 2.0, 3.0));
    }

    #[test]
    fn slot_roundtrip() {
        for s in WcsSlot::ALL {
            assert_eq!(WcsSlot::from_index(s.index()), Some(s));
        }
    }

    #[test]
    fn reject_scaled_and_sheared_matrix() {
        let scaled = DMat3::from_diagonal(DVec3::new(2.0, 1.0, 1.0));
        assert!(WcsFrame::try_from_origin_matrix(DVec3::ZERO, scaled).is_err());
        let shear = DMat3::from_cols(DVec3::X, DVec3::new(0.5, 1.0, 0.0), DVec3::Z);
        assert!(WcsFrame::try_from_origin_matrix(DVec3::ZERO, shear).is_err());
        let ok = DMat3::from_rotation_z(std::f64::consts::FRAC_PI_4);
        assert!(WcsFrame::try_from_origin_matrix(DVec3::new(1.0, 0.0, 0.0), ok).is_ok());
    }
}

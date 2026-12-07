//! Right-handed machining frame: local +Z = tool approach (out of material).
//!
//! Shared by toolpath generation and CutFrame-oriented HeightField (F4).
//! - **Points:** rotation + translation (`world` / [`Self::local`]).
//! - **Directions:** rotation only (`world_dir` / [`Self::local_dir`]).

use glam::DVec3;

/// Local machining frame: origin typically at feature top-center, +Z = approach.
///
/// Orthonormal right-handed basis: `x × y = z`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CutFrame {
    pub origin: DVec3,
    pub x: DVec3,
    pub y: DVec3,
    pub z: DVec3,
}

impl CutFrame {
    pub fn from_approach(origin: DVec3, approach: DVec3) -> Self {
        let z = {
            let n = approach.normalize_or_zero();
            if n.length_squared() < 1e-12 {
                DVec3::Z
            } else {
                n
            }
        };
        let ref_x = if z.dot(DVec3::X).abs() < 0.9 {
            DVec3::X
        } else {
            DVec3::Y
        };
        let y = z.cross(ref_x).normalize_or_zero();
        let x = y.cross(z).normalize_or_zero();
        Self { origin, x, y, z }
    }

    /// CutFrame → world (point).
    pub fn world(&self, local: DVec3) -> DVec3 {
        self.origin + self.x * local.x + self.y * local.y + self.z * local.z
    }

    /// World → CutFrame (point).
    pub fn local(&self, world: DVec3) -> DVec3 {
        let d = world - self.origin;
        DVec3::new(d.dot(self.x), d.dot(self.y), d.dot(self.z))
    }

    /// CutFrame → world (direction / axis; no translation).
    pub fn world_dir(&self, local_dir: DVec3) -> DVec3 {
        self.x * local_dir.x + self.y * local_dir.y + self.z * local_dir.z
    }

    /// World → CutFrame (direction / axis; no translation).
    pub fn local_dir(&self, world_dir: DVec3) -> DVec3 {
        DVec3::new(
            world_dir.dot(self.x),
            world_dir.dot(self.y),
            world_dir.dot(self.z),
        )
    }

    /// Project world point to cut-local XY.
    pub fn local_xy(&self, world: DVec3) -> (f64, f64) {
        let l = self.local(world);
        (l.x, l.y)
    }

    #[cfg(test)]
    /// Det of basis ≈ ±1 for orthonormal right-handed frame.
    pub fn handedness_det(&self) -> f64 {
        self.x.dot(self.y.cross(self.z))
    }
}

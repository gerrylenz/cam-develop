//! Geometric tolerances for CAM analysis (internal units: millimetres).

/// Angular tolerance [degrees] for coplanar / coaxial checks.
pub const ANGULAR_TOL_DEG: f64 = 1.0;

/// Cosine of angular tolerance (precomputed for normal comparisons).
pub fn angular_cos_tol() -> f64 {
    ANGULAR_TOL_DEG.to_radians().cos()
}

/// True if two unit directions point the same way (not flipped 180°).
/// Use for setup grouping: +Z and −Z need distinct indexed setups.
pub fn dirs_codirectional(a: glam::DVec3, b: glam::DVec3) -> bool {
    let a = a.normalize_or_zero();
    let b = b.normalize_or_zero();
    if a.length_squared() < 1e-12 || b.length_squared() < 1e-12 {
        return false;
    }
    a.dot(b) >= angular_cos_tol()
}

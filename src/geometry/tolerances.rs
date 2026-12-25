//! The tolerances several modules share or a release is decided by, in one
//! place. The modules they come from name them again (`pub use`); no second
//! value may be written down there.
//!
//! Not here: numerical limits of a single algorithm (joining points, chords
//! of one strategy) — they stay beside it.

/// Declares the constants and [`ALL`], from which the identity of the
/// tolerance profile is made: none can be left out of it.
macro_rules! tolerances {
    ($($(#[$doc:meta])* $name:ident = $value:expr;)+) => {
        $($(#[$doc])* pub const $name: f64 = $value;)+
        /// Every tolerance of this module with its name.
        pub const ALL: &[(&str, f64)] = &[$((stringify!($name), $name)),+];
    };
}

tolerances! {
    // ── Calculation mesh ────────────────────────────────────────────────
    /// Largest distance of a chord from the surface [mm].
    CALC_DEFLECTION_MM = 0.01;
    /// Largest angle between neighbouring chords [rad].
    CALC_ANGLE_RAD = 0.1;

    // ── Obstacles ───────────────────────────────────────────────────────
    /// Radial safety margin beyond the tool radius [mm]: contour voids and
    /// keep-outs use this one value, once per decision.
    VOID_RADIAL_MARGIN_MM = 0.75;
    /// Axial clearance / protrusion tolerance [mm] relative to the plane of a
    /// face: what stands out less is no obstacle of its path. The value of the
    /// check against the finished part: with a larger one paths were planned
    /// through what that check does not let them cut (0.35 until 2026-12-25).
    FACE_HEIGHT_EPS_MM = PART_AXIAL_TOL_MM;
    /// Free room beside the cutter inside an opening, each side [mm].
    INNER_CONTOUR_CLEARANCE_MM = 0.75;

    // ── Check against the finished part ─────────────────────────────────
    /// Lateral [mm]: half a ray spacing; the chord error of the part's mesh
    /// ([`CALC_DEFLECTION_MM`]) lies well within it.
    PART_LATERAL_TOL_MM = 0.25;
    /// Axial [mm] (as the target/actual comparison).
    PART_AXIAL_TOL_MM = 0.05;
    /// Ray grid spacing [mm].
    PART_RAY_SPACING_MM = 0.5;

    // ── Collision ───────────────────────────────────────────────────────
    /// B-Rep / model numeric tolerance [mm].
    MODEL_TOL_MM = 1e-3;
    /// Collision computation epsilon [mm].
    COLLISION_TOL_MM = 1e-4;
    /// Tool geometry uncertainty [mm].
    TOOL_GEOM_TOL_MM = 1e-3;
    /// Tessellation of the chuck model: its mesh is at most this far off the
    /// real chuck (the collision checks add it to their margin) [mm].
    CHUCK_MESH_TOL_MM = 0.2;

    // ── Engagement and remaining material ───────────────────────────────
    /// A feed point this deep in the stock engages it [mm].
    ENGAGE_EPS_MM = 0.05;
    /// Height tolerance of the engagement guard [mm] (numerical slack of the
    /// continuous field height).
    ENGAGE_DEPTH_TOL_MM = 0.1;
    /// Tolerance of the preflight engage gate [mm].
    ADAPTIVE_ENGAGE_GATE_TOL_MM = 0.05;
    /// Material thickness over a pocket floor that counts as present [mm].
    POCKET_MATERIAL_EPS_MM = 0.05;
}

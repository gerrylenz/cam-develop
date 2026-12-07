//! Phase 13.21 — which centerline the swept check actually covers.
//!
//! `Toolpath` stores only `Rapid` and `Feed` segments. Both are straight
//! tip motions in world millimetres with one tool axis for the whole check.
//! A circular centerline is not that segment. Clearing the chord does not
//! clear the arc.

#[cfg(test)]
/// Adaptive trochoid in `adaptive_clear_trochoid_ex`: one full turn, this many chords.
pub const ADAPTIVE_TROCHOID_CHORD_COUNT: usize = 12;

#[cfg(test)]
/// G2/G3 import chord-length target before the segment-count clamp [mm].
pub const IMPORT_ARC_CHORD_TOL_MM: f64 = 0.1;

#[cfg(test)]
/// Maximum chords `tessellate_arc_xy` will emit for one source arc.
pub const IMPORT_ARC_CHORD_CLAMP: usize = 256;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CenterlineCoverage {
    /// The centerline is the straight segment. The existing swept cylinder applies.
    LinearSegment,
    /// The circular centerline leaves the chord. Chord `Clear` is not arc `Clear`.
    ArcNotCovered { sagitta_mm: f64 },
    /// Inputs are not a finite circle. Must not be treated as `LinearSegment`.
    Unknown(&'static str),
}

#[cfg(test)]
/// Sagitta of a circular arc: `e = R * (1 - cos(Δθ / 2))` millimetres.
///
/// This is the distance from the arc midpoint to the chord line when
/// `Δθ ≤ π`. For `Δθ > π`, `cos(Δθ/2)` is negative and `e > R`; the midpoint
/// lies on the far side of the chord. Either way `e > 0` means the arc is
/// not the chord.
pub fn sagitta_mm(radius_mm: f64, delta_theta_rad: f64) -> Option<f64> {
    if !radius_mm.is_finite() || radius_mm < 0.0 || !delta_theta_rad.is_finite() {
        return None;
    }
    let half = delta_theta_rad.abs() * 0.5;
    if !half.is_finite() {
        return None;
    }
    Some(radius_mm * (1.0 - half.cos()))
}

#[cfg(test)]
/// Coverage of a circular centerline by the single chord of `delta_theta_rad`.
///
/// A positive sagitta is `ArcNotCovered`. Zero sagitta (zero angle, positive
/// radius) is the straight segment. A non-positive radius is `Unknown`.
pub fn circular_centerline_coverage(radius_mm: f64, delta_theta_rad: f64) -> CenterlineCoverage {
    if !radius_mm.is_finite() || !delta_theta_rad.is_finite() {
        return CenterlineCoverage::Unknown("Radius oder Winkel nicht endlich");
    }
    if radius_mm <= 0.0 {
        return CenterlineCoverage::Unknown("kein positiver Bogenradius");
    }
    let Some(e) = sagitta_mm(radius_mm, delta_theta_rad) else {
        return CenterlineCoverage::Unknown("Stichhöhe nicht berechenbar");
    };
    if e > 0.0 {
        CenterlineCoverage::ArcNotCovered { sagitta_mm: e }
    } else {
        CenterlineCoverage::LinearSegment
    }
}

#[cfg(test)]
/// Sagitta of one adaptive trochoid chord (`2π / ADAPTIVE_TROCHOID_CHORD_COUNT`).
pub fn adaptive_trochoid_chord_sagitta_mm(loop_radius_mm: f64) -> Option<f64> {
    let dtheta = std::f64::consts::TAU / ADAPTIVE_TROCHOID_CHORD_COUNT as f64;
    sagitta_mm(loop_radius_mm, dtheta)
}

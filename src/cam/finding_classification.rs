//! M32 — classification for planner findings (wording only).
//!
//! Pure classification of what a finding is about: face orientation vs the
//! machine spindle, and cylindrical counterbores vs conical countersinks.
//! This module never decides executability — the M31 kinematics
//! (`machine_kinematics`), the planner exclusion rules and all safety
//! checks stay authoritative. Unknown geometry is reported, never estimated.

use crate::cam::feature::CamFeature;
use crate::cam::machine_kinematics::MACHINE_PARALLEL_MAX_DEG;
use glam::DVec3;

/// Orientation of a face's tool approach relative to the machine spindle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FaceOrientationClass {
    /// Approach ≈ spindle (≤ 5°).
    Top { tilt_deg: f64 },
    /// Tilted but facing the spindle side (5° < θ < 85°).
    Inclined { tilt_deg: f64 },
    /// Vertical wall: approach ⟂ spindle (|θ − 90°| ≤ 5°).
    Side { tilt_deg: f64 },
    /// Tilted away from the spindle side (95° < θ < 175°): undercut / overhang.
    Overhang { tilt_deg: f64 },
    /// Approach ≈ −spindle (≥ 175°): table side.
    Underside { tilt_deg: f64 },
}

impl FaceOrientationClass {
    /// `None` when either direction is degenerate (unknown is not classified).
    pub fn classify(approach: DVec3, spindle: DVec3) -> Option<Self> {
        let a = approach.normalize_or_zero();
        let s = spindle.normalize_or_zero();
        if a.length_squared() < 0.5 || s.length_squared() < 0.5 {
            return None;
        }
        let t = a.dot(s).clamp(-1.0, 1.0).acos().to_degrees();
        let tol = MACHINE_PARALLEL_MAX_DEG;
        Some(if t <= tol {
            Self::Top { tilt_deg: t }
        } else if t < 90.0 - tol {
            Self::Inclined { tilt_deg: t }
        } else if t <= 90.0 + tol {
            Self::Side { tilt_deg: t }
        } else if t < 180.0 - tol {
            Self::Overhang { tilt_deg: t }
        } else {
            Self::Underside { tilt_deg: t }
        })
    }

    #[cfg(test)]
    pub fn tilt_deg(self) -> f64 {
        match self {
            Self::Top { tilt_deg }
            | Self::Inclined { tilt_deg }
            | Self::Side { tilt_deg }
            | Self::Overhang { tilt_deg }
            | Self::Underside { tilt_deg } => tilt_deg,
        }
    }

    pub fn label_de(self) -> String {
        match self {
            Self::Top { tilt_deg } => {
                format!("Oberseite (Neigung {tilt_deg:.1}° zur Spindel)")
            }
            Self::Inclined { tilt_deg } => format!(
                "geneigte Fläche (Neigung {tilt_deg:.1}° zur Spindel, der Spindelseite zugewandt)"
            ),
            Self::Side { tilt_deg } => {
                format!("Seitenfläche (senkrechte Wand, Normale {tilt_deg:.1}° zur Spindel)")
            }
            Self::Overhang { tilt_deg } => format!(
                "überhängende Fläche (Neigung {tilt_deg:.1}°, von der Spindel abgewandt / Hinterschnitt)"
            ),
            Self::Underside { tilt_deg } => {
                format!("Unterseite (Tischseite, Normale {tilt_deg:.1}° zur Spindel)")
            }
        }
    }

    /// Orientation-specific alternatives (manual — none is planned automatically).
    pub fn alternatives_de(self) -> Vec<String> {
        match self {
            Self::Top { .. } => Vec::new(),
            Self::Inclined { .. } => vec![
                "Umspannen: manuelle Aufspannung mit Flächennormale als Spindelachse (3-Achs, ohne Rotationsachse)".into(),
            ],
            Self::Side { .. } => vec![
                "Umspannen auf die Seite (Flächennormale als Spindelachse)".into(),
                "manuell prüfen: Seitenschlichten mit dem Werkzeugumfang (Konturfräsen, 3-Achs) — nicht automatisch geplant".into(),
            ],
            Self::Overhang { .. } => vec![
                "Umspannen/Wenden (Aufspannung von der abgewandten Seite)".into(),
                "Hinterschnitt: 3-Achs von oben nicht erreichbar — Sonderwerkzeug nur nach manueller Prüfung".into(),
            ],
            Self::Underside { .. } => {
                vec!["Wenden: zweite Aufspannung von der Tischseite".into()]
            }
        }
    }
}

/// Cylindrical counterbore (Flachsenkung) derived from B-Rep hole steps:
/// no cone angle, ≥ 2 coaxial cylinders, wide shallow step over the bore.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Counterbore {
    pub sink_diameter: f64,
    pub sink_depth: f64,
    pub bore_diameter: f64,
}

impl Counterbore {
    /// Only from measured steps; `None` when the data does not prove a counterbore.
    pub fn from_feature(f: &CamFeature) -> Option<Self> {
        if f.taper_angle_deg.is_some() || f.hole_steps.len() < 2 {
            return None;
        }
        let valid = |x: f64| x.is_finite() && x > 1e-9;
        if f.hole_steps
            .iter()
            .any(|s| !valid(s.diameter) || !valid(s.depth))
        {
            return None;
        }
        let sink = f
            .hole_steps
            .iter()
            .max_by(|a, b| a.diameter.total_cmp(&b.diameter))?;
        let bore = f
            .hole_steps
            .iter()
            .min_by(|a, b| a.diameter.total_cmp(&b.diameter))?;
        if sink.diameter <= bore.diameter + 0.5 || sink.depth >= bore.depth {
            return None;
        }
        Some(Self {
            sink_diameter: sink.diameter,
            sink_depth: sink.depth,
            bore_diameter: bore.diameter,
        })
    }

    pub fn label_de(self) -> String {
        format!(
            "Flachsenkung Ø{:.1}×{:.1} über Bohrung Ø{:.1}",
            self.sink_diameter, self.sink_depth, self.bore_diameter
        )
    }
}

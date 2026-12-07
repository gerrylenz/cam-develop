//! Tool- and setup-bound 3-axis reachability (Phase 14.4).

use super::analyze::FaceDomain;
use crate::cam::cut_frame::CutFrame;
use crate::cam::heightfield::RemovalProfile;
use crate::cam::tool::CuttingToolSpec;
use glam::DVec3;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ReachabilityStatus {
    Reachable,
    ReachableWithRestriction,
    UnreachableToolRadius,
    UnreachableFluteLength,
    UnreachableHolderCollision,
    UnreachableSetupAxis,
    UncertainAccessibility,
}

impl ReachabilityStatus {
    pub fn label(self) -> &'static str {
        match self {
            Self::Reachable => "Reachable",
            Self::ReachableWithRestriction => "ReachableWithRestriction",
            Self::UnreachableToolRadius => "UnreachableToolRadius",
            Self::UnreachableFluteLength => "UnreachableFluteLength",
            Self::UnreachableHolderCollision => "UnreachableHolderCollision",
            Self::UnreachableSetupAxis => "UnreachableSetupAxis",
            Self::UncertainAccessibility => "UncertainAccessibility",
        }
    }

    pub fn is_machinable(self) -> bool {
        matches!(self, Self::Reachable | Self::ReachableWithRestriction)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReachabilityAssessment {
    pub status: ReachabilityStatus,
    pub alpha_deg: f64,
    pub min_concave_radius_mm: Option<f64>,
    pub notes: Vec<String>,
}

/// Geometric reachability — not normal·axis alone.
pub fn assess_face_reachability(
    face: &FaceDomain,
    frame: &CutFrame,
    tool: &CuttingToolSpec,
    profile: RemovalProfile,
    keepouts: &[(DVec3, f64)],
) -> ReachabilityAssessment {
    let mut notes = Vec::new();
    let spindle = frame.z.normalize_or_zero();
    let radius = (tool.diameter * 0.5).max(0.05);
    let flute = tool.flute_length.max(0.0);
    let overall = tool.overall_length.max(flute);

    if matches!(profile, RemovalProfile::Unsupported) {
        return ReachabilityAssessment {
            status: ReachabilityStatus::UncertainAccessibility,
            alpha_deg: f64::NAN,
            min_concave_radius_mm: None,
            notes: vec!["Unsupported RemovalProfile".into()],
        };
    }

    if face.uncertain {
        return ReachabilityAssessment {
            status: ReachabilityStatus::UncertainAccessibility,
            alpha_deg: f64::NAN,
            min_concave_radius_mm: None,
            notes: vec![
                face.uncertainty_note
                    .clone()
                    .unwrap_or_else(|| "Fläche unsicher".into()),
            ],
        };
    }

    // Sample-based facing (not mean_normal alone — closed spheres cancel to ~0).
    let facing_thresh = 0.05_f64;
    let mut n_facing = 0usize;
    let mut n_back = 0usize;
    let mut facing_sum = DVec3::ZERO;
    for n_s in &face.sample_normals {
        let n = n_s.normalize_or_zero();
        if n.length_squared() < 1e-12 {
            continue;
        }
        let d = n.dot(spindle);
        if d >= facing_thresh {
            n_facing += 1;
            facing_sum += n;
        } else {
            n_back += 1;
        }
    }
    let n = if facing_sum.length_squared() > 1e-12 {
        facing_sum.normalize_or_zero()
    } else {
        face.mean_normal.normalize_or_zero()
    };
    let alpha = if n.length_squared() > 1e-12 && spindle.length_squared() > 1e-12 {
        n.dot(spindle).abs().clamp(0.0, 1.0).acos().to_degrees()
    } else {
        f64::NAN
    };

    // Setup axis: only when no sample faces the spindle (true back-face / undercut).
    if n_facing == 0 && (n_back > 0 || n.dot(spindle) < facing_thresh) {
        return ReachabilityAssessment {
            status: ReachabilityStatus::UnreachableSetupAxis,
            alpha_deg: alpha,
            min_concave_radius_mm: None,
            notes: vec!["keine Sample-Normale zeigt zur Spindel (3-Achs)".into()],
        };
    }
    if n_back > 0 && n_facing > 0 {
        notes.push(format!(
            "teilweise spindelfern ({n_back}/{n_facing} back/face) — Restriction"
        ));
    }

    // Flute length vs engagement depth proxy (sample span along spindle).
    if !face.sample_points.is_empty() {
        let zs: Vec<f64> = face
            .sample_points
            .iter()
            .map(|p| frame.local(*p).z)
            .collect();
        let zspan = zs.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
            - zs.iter().cloned().fold(f64::INFINITY, f64::min);
        if flute + 1e-9 < radius {
            return ReachabilityAssessment {
                status: ReachabilityStatus::UnreachableFluteLength,
                alpha_deg: alpha,
                min_concave_radius_mm: None,
                notes: vec![format!("flute_length {flute:.3} < R {radius:.3}")],
            };
        }
        if zspan > flute * 0.95 && matches!(profile, RemovalProfile::BallNose) {
            notes.push(format!(
                "Z-Spannweite {zspan:.2} nahe flute {flute:.2} — Restriction"
            ));
        }
        // Holder / overall length crude: deep faces need overall clearance.
        if zspan > overall * 0.9 {
            return ReachabilityAssessment {
                status: ReachabilityStatus::UnreachableHolderCollision,
                alpha_deg: alpha,
                min_concave_radius_mm: None,
                notes: vec![format!(
                    "Z-Spannweite {zspan:.2} vs overall_length {overall:.2}"
                )],
            };
        }
    }

    // Concave tool-radius: cylinder/sphere concave relative to tool.
    let mut min_concave = None;
    if let Some(r) = face.cylinder_radius {
        // Inside cylinder machining needs tool R < face R.
        if face.curvature_proxy_deg > 15.0 && n.dot(spindle) > 0.2 {
            min_concave = Some(r);
            if radius + 1e-6 >= r {
                return ReachabilityAssessment {
                    status: ReachabilityStatus::UnreachableToolRadius,
                    alpha_deg: alpha,
                    min_concave_radius_mm: Some(r),
                    notes: vec![format!("Werkzeugradius {radius:.3} ≥ Flächenradius {r:.3}")],
                };
            }
        }
    }
    // High curvature + BallNose: concave pocket proxy when normals converge toward axis.
    if face.curvature_proxy_deg > 55.0 && matches!(profile, RemovalProfile::BallNose) {
        let est_r = radius / (face.curvature_proxy_deg / 90.0).clamp(0.2, 1.0);
        min_concave = Some(est_r);
        if est_r < radius * 1.05 {
            notes.push("enge Krümmung — ReachableWithRestriction".into());
        }
    }

    // Keep-out proximity on samples.
    for p in &face.sample_points {
        if keepouts.iter().any(|(c, r)| (*c - *p).length() <= *r) {
            notes.push("Sample in Keep-out — Restriction".into());
            return ReachabilityAssessment {
                status: ReachabilityStatus::ReachableWithRestriction,
                alpha_deg: alpha,
                min_concave_radius_mm: min_concave,
                notes,
            };
        }
    }

    // FlatEnd: only near-planar.
    if matches!(profile, RemovalProfile::FlatEnd) && alpha > 15.0 {
        return ReachabilityAssessment {
            status: ReachabilityStatus::ReachableWithRestriction,
            alpha_deg: alpha,
            min_concave_radius_mm: min_concave,
            notes: {
                notes.push("FlatEnd Limited — nur flache Bereiche".into());
                notes
            },
        };
    }

    let status =
        if notes.iter().any(|n| n.contains("Restriction")) || face.curvature_proxy_deg > 55.0 {
            ReachabilityStatus::ReachableWithRestriction
        } else if !alpha.is_finite() {
            ReachabilityStatus::UncertainAccessibility
        } else {
            ReachabilityStatus::Reachable
        };

    ReachabilityAssessment {
        status,
        alpha_deg: alpha,
        min_concave_radius_mm: min_concave,
        notes,
    }
}

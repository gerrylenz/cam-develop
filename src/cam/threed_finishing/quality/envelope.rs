//! Phase 14.17 — continuous BallNose center-envelope coverage on B-Rep samples.
//!
//! Diagnostic / planning aid only. Does **not** replace `quality.surface_norm.v2`
//! and does **not** grant Accept. Rapid segments never contribute coverage.
//!
//! Geometric residual at surface point P:
//!   d_min = min_t ‖P − C(t)‖ over continuous center polylines
//!   residual = d_min − R   (≈ scallop leftover; >0 uncovered, ≈0 contact)

#[cfg(test)]
use super::scallop::theory_scallop_mm;
#[cfg(test)]
use super::scallop::ball_center_from_tip;
#[cfg(test)]
use super::tracks::{ToolTrack, TrackReconstruction, reconstruct_tracks};
#[cfg(test)]
use super::tracks::{count_feed_segments, min_dist_to_all_ball_centers};
#[cfg(test)]
use crate::cad::occt_cyl::{brep_face_normal_samples, brep_face_solid_map};
#[cfg(test)]
use crate::cam::cut_frame::CutFrame;
#[cfg(test)]
use crate::cam::heightfield::RemovalProfile;
#[cfg(test)]
use crate::cam::toolpath::Toolpath;
#[cfg(test)]
use glam::DVec3;
#[cfg(test)]
use serde::{Deserialize, Serialize};
#[cfg(test)]
use std::path::Path;
#[cfg(test)]
use std::time::Instant;

/// Algorithm tag for provenance (not a quality authority).
#[cfg(test)]
pub const ENVELOPE_DIAGNOSTIC_VERSION: &str = "finishing.envelope.v1";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[cfg(test)]
pub enum EnvelopeCoverageClass {
    Covered,
    BoundaryCovered,
    Uncovered,
    BoundaryUncertain,
    CurvatureUncertain,
    MaterialSideUncertain,
    Unsupported,
    ResourceLimitReached,
}

#[cfg(test)]
impl EnvelopeCoverageClass {}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[cfg(test)]
pub struct EnvelopeLimits {
    pub max_samples_total: usize,
    pub max_samples_per_face: usize,
    pub max_segments: usize,
    pub max_ms: f64,
    /// Contact band [mm]: |d_min − R| ≤ band → Covered.
    pub cover_tol_mm: f64,
    /// Soft band for BoundaryCovered.
    pub boundary_tol_mm: f64,
}

#[cfg(test)]
impl Default for EnvelopeLimits {
    fn default() -> Self {
        Self {
            max_samples_total: 8_000,
            max_samples_per_face: 2_000,
            max_segments: 50_000,
            max_ms: 5_000.0,
            cover_tol_mm: 0.05,
            boundary_tol_mm: 0.15,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg(test)]
pub struct EnvelopeSample {
    pub point: DVec3,
    pub normal: DVec3,
    pub face_index: i32,
    pub d_min_mm: f64,
    /// Geometric residual d_min − R (scallop leftover proxy).
    pub residual_mm: f64,
    pub theory_mm: Option<f64>,
    pub class: EnvelopeCoverageClass,
    pub track_id: Option<u64>,
    pub material_side: String,
    pub curvature_reliability: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
#[cfg(test)]
pub struct EnvelopeReport {
    pub version: String,
    pub n_tracks: usize,
    pub n_feed_segments: usize,
    pub n_samples: usize,
    pub n_covered: usize,
    pub n_boundary_covered: usize,
    pub n_uncovered: usize,
    pub n_uncertain: usize,
    pub n_unsupported: usize,
    pub n_resource_limit: usize,
    pub max_residual_mm: f64,
    pub mean_residual_mm: f64,
    pub mean_positive_residual_mm: f64,
    pub theory_ref_mm: Option<f64>,
    pub covered_frac: f64,
    pub uncertain_frac: f64,
    pub analyze_ms: f64,
    pub resource_limit_hit: bool,
    pub ok_ballnose: bool,
    pub samples: Vec<EnvelopeSample>,
    pub messages: Vec<String>,
    pub gap_seeds: Vec<DVec3>,
}

/// Continuous geometric residual: d_min − R.
#[cfg(test)]
pub fn geometric_residual_mm(d_min: f64, radius: f64) -> f64 {
    if !(d_min.is_finite() && radius.is_finite()) {
        return f64::NAN;
    }
    d_min - radius
}

/// Validate BallNose profile for envelope analysis.
#[cfg(test)]
pub fn ballnose_envelope_supported(
    profile: RemovalProfile,
    radius: f64,
    flute_length: f64,
) -> Result<(), &'static str> {
    if !matches!(profile, RemovalProfile::BallNose) {
        return Err("only BallNose supported for envelope analysis");
    }
    if !(radius.is_finite() && radius > 1e-9) {
        return Err("invalid BallNose radius");
    }
    if flute_length.is_finite() && flute_length > 0.0 && flute_length + 1e-9 < radius {
        return Err("flute_length < R — Unsupported contact volume");
    }
    Ok(())
}

#[cfg(test)]
fn classify_residual(
    residual: f64,
    limits: &EnvelopeLimits,
    material_ok: bool,
    curv_ok: bool,
) -> EnvelopeCoverageClass {
    if !material_ok {
        return EnvelopeCoverageClass::MaterialSideUncertain;
    }
    if !curv_ok {
        return EnvelopeCoverageClass::CurvatureUncertain;
    }
    if !residual.is_finite() {
        return EnvelopeCoverageClass::BoundaryUncertain;
    }
    if residual <= limits.cover_tol_mm {
        EnvelopeCoverageClass::Covered
    } else if residual <= limits.boundary_tol_mm {
        EnvelopeCoverageClass::BoundaryCovered
    } else {
        EnvelopeCoverageClass::Uncovered
    }
}

/// Min distance / residual for one surface point against all feed-track center paths.
#[cfg(test)]
pub fn residual_at_point(
    tracks: &[ToolTrack],
    point: DVec3,
    spindle: DVec3,
    radius: f64,
) -> (f64, f64, Option<u64>) {
    let (_c, d_min, tid) = min_dist_to_all_ball_centers(tracks, point, spindle, radius);
    (
        d_min,
        geometric_residual_mm(d_min, radius),
        tid.map(|t| t.0),
    )
}

/// Continuous envelope coverage on B-Rep face normal samples.
///
/// `stepover_nominal` only seeds the theoretical comparison value — not Accept.
#[cfg(test)]
pub fn assess_ballnose_envelope(
    brep: &Path,
    toolpath: &Toolpath,
    frame: &CutFrame,
    profile: RemovalProfile,
    radius: f64,
    flute_length: f64,
    stepover_nominal: f64,
    uv_frac: f64,
    limits: EnvelopeLimits,
    check_material_side: bool,
) -> (EnvelopeReport, TrackReconstruction) {
    let t0 = Instant::now();
    let mut report = EnvelopeReport {
        version: ENVELOPE_DIAGNOSTIC_VERSION.into(),
        theory_ref_mm: theory_scallop_mm(radius, stepover_nominal),
        ..Default::default()
    };
    let spindle = frame.z.normalize_or_zero();
    let recon = reconstruct_tracks(toolpath, frame, radius, stepover_nominal.max(2.0));
    report.n_tracks = recon.tracks.len();
    report.n_feed_segments = count_feed_segments(&recon.tracks);
    report.messages.extend(recon.messages.iter().cloned());

    if let Err(msg) = ballnose_envelope_supported(profile, radius, flute_length) {
        report.n_unsupported = 1;
        report.messages.push(msg.into());
        report.ok_ballnose = false;
        report.analyze_ms = t0.elapsed().as_secs_f64() * 1000.0;
        return (report, recon);
    }
    report.ok_ballnose = true;

    if report.n_feed_segments > limits.max_segments {
        report.resource_limit_hit = true;
        report.n_resource_limit = 1;
        report.messages.push(format!(
            "ResourceLimitReached: segments {} > {}",
            report.n_feed_segments, limits.max_segments
        ));
        report.analyze_ms = t0.elapsed().as_secs_f64() * 1000.0;
        return (report, recon);
    }

    let frac = uv_frac.clamp(0.05, 0.4);
    let raw = match brep_face_normal_samples(brep, frac) {
        Ok(s) => s,
        Err(e) => {
            report.messages.push(format!("face samples failed: {e:?}"));
            report.n_uncertain = 1;
            report.analyze_ms = t0.elapsed().as_secs_f64() * 1000.0;
            return (report, recon);
        }
    };

    // Cap samples (fail-closed → ResourceLimitReached, no positive claim).
    let mut by_face: std::collections::HashMap<i32, usize> = std::collections::HashMap::new();
    let mut selected = Vec::new();
    for s in &raw {
        if selected.len() >= limits.max_samples_total {
            report.resource_limit_hit = true;
            break;
        }
        let c = by_face.entry(s.face_index).or_insert(0);
        if *c >= limits.max_samples_per_face {
            report.resource_limit_hit = true;
            continue;
        }
        *c += 1;
        selected.push(s);
    }
    if report.resource_limit_hit {
        report
            .messages
            .push("ResourceLimitReached on sample cap".into());
    }

    // Solid ownership only (no refine/curvature import — avoids module cycle).
    // Faces without a solid → MaterialSideUncertain when check enabled.
    let fmap = if check_material_side {
        Some(brep_face_solid_map(brep))
    } else {
        None
    };

    let mut sum_res = 0.0;
    let mut sum_pos = 0.0;
    let mut n_pos = 0usize;
    let mut n_res = 0usize;
    let mut max_res = 0.0_f64;

    for s in selected.iter() {
        if t0.elapsed().as_secs_f64() * 1000.0 > limits.max_ms {
            report.resource_limit_hit = true;
            report.n_resource_limit += 1;
            report.messages.push("ResourceLimitReached: max_ms".into());
            report.samples.push(EnvelopeSample {
                point: s.point,
                normal: s.normal,
                face_index: s.face_index,
                d_min_mm: f64::NAN,
                residual_mm: f64::NAN,
                theory_mm: report.theory_ref_mm,
                class: EnvelopeCoverageClass::ResourceLimitReached,
                track_id: None,
                material_side: "Skipped".into(),
                curvature_reliability: "Skipped".into(),
            });
            continue;
        }

        let n = s.normal.normalize_or_zero();
        if n.length_squared() < 1e-12 {
            report.samples.push(EnvelopeSample {
                point: s.point,
                normal: n,
                face_index: s.face_index,
                d_min_mm: f64::NAN,
                residual_mm: f64::NAN,
                theory_mm: report.theory_ref_mm,
                class: EnvelopeCoverageClass::BoundaryUncertain,
                track_id: None,
                material_side: "Unknown".into(),
                curvature_reliability: "Skipped".into(),
            });
            report.n_uncertain += 1;
            continue;
        }

        let (mat_ok, mat_label) = if let Some(ref map) = fmap {
            let idx = s.face_index;
            if idx >= 0 && (idx as usize) < map.solid_of_face.len() {
                let owner = map.solid_of_face[idx as usize];
                if owner >= 0 {
                    (true, format!("Solid{owner}"))
                } else if owner == -2 {
                    (false, "Conflict".into())
                } else {
                    (false, "NoSolid".into())
                }
            } else {
                (false, "UnknownFace".into())
            }
        } else {
            (true, "Skipped".into())
        };

        let (d_min, residual, tid) = residual_at_point(&recon.tracks, s.point, spindle, radius);
        let class = if check_material_side && !mat_ok {
            EnvelopeCoverageClass::MaterialSideUncertain
        } else {
            classify_residual(residual, &limits, true, true)
        };

        match class {
            EnvelopeCoverageClass::Covered => report.n_covered += 1,
            EnvelopeCoverageClass::BoundaryCovered => report.n_boundary_covered += 1,
            EnvelopeCoverageClass::Uncovered => {
                report.n_uncovered += 1;
                report.gap_seeds.push(s.point);
            }
            EnvelopeCoverageClass::Unsupported => report.n_unsupported += 1,
            EnvelopeCoverageClass::ResourceLimitReached => report.n_resource_limit += 1,
            _ => report.n_uncertain += 1,
        }

        if residual.is_finite() {
            sum_res += residual;
            n_res += 1;
            max_res = max_res.max(residual);
            if residual > 0.0 {
                sum_pos += residual;
                n_pos += 1;
            }
        }

        report.samples.push(EnvelopeSample {
            point: s.point,
            normal: n,
            face_index: s.face_index,
            d_min_mm: d_min,
            residual_mm: residual,
            theory_mm: report.theory_ref_mm,
            class,
            track_id: tid,
            material_side: mat_label,
            curvature_reliability: "Skipped".into(),
        });
    }

    report.n_samples = report.samples.len();
    report.max_residual_mm = max_res;
    report.mean_residual_mm = if n_res > 0 {
        sum_res / n_res as f64
    } else {
        0.0
    };
    report.mean_positive_residual_mm = if n_pos > 0 {
        sum_pos / n_pos as f64
    } else {
        0.0
    };
    let pos_cov = report.n_covered + report.n_boundary_covered;
    report.covered_frac = if report.n_samples > 0 {
        pos_cov as f64 / report.n_samples as f64
    } else {
        0.0
    };
    report.uncertain_frac = if report.n_samples > 0 {
        (report.n_uncertain + report.n_resource_limit) as f64 / report.n_samples as f64
    } else {
        0.0
    };
    report.analyze_ms = t0.elapsed().as_secs_f64() * 1000.0;
    // Cap gap seeds for planner hints.
    if report.gap_seeds.len() > 64 {
        report.gap_seeds.truncate(64);
    }
    (report, recon)
}

#[cfg(test)]
/// Discrete tip-vertex residual (for A-compare / collinear-refinement tests).
pub fn residual_discrete_tips_only(
    tracks: &[ToolTrack],
    point: DVec3,
    spindle: DVec3,
    radius: f64,
) -> f64 {
    let s = spindle.normalize_or_zero();
    let mut best = f64::INFINITY;
    for t in tracks {
        for tip in &t.tips {
            let c = ball_center_from_tip(*tip, s, radius);
            best = best.min((point - c).length());
        }
    }
    geometric_residual_mm(best, radius)
}

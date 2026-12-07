//! Local slope classification from B-Rep normal samples (Phase 14.0).

use super::params::SlopeThresholds;
use crate::cad::occt_cyl::{BrepNormalSample, brep_face_normal_samples};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::Path;

/// Slope class relative to the setup spindle axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SlopeClass {
    Steep,
    Shallow,
    Transition,
    Unclassified,
}

impl SlopeClass {}

/// One classified surface sample (local, not face-centroid-only).
#[derive(Debug, Clone, Copy)]
pub struct ClassifiedSample {
    pub face_index: i32,
    pub point: DVec3,
    pub normal: DVec3,
    /// α = arccos(|n · s|) [deg].
    pub alpha_deg: f64,
    pub class: SlopeClass,
}

/// Per-face summary when normals vary strongly inside a face.
#[derive(Debug, Clone)]
pub struct FaceSlopeSummary {
    pub face_index: i32,
    pub n_samples: usize,
    pub dominant: SlopeClass,
    pub mixed: bool,
    pub alpha_min_deg: f64,
    pub alpha_max_deg: f64,
    pub classes: HashMap<SlopeClass, usize>,
}

#[derive(Debug, Clone)]
pub struct SlopeClassification {
    pub samples: Vec<ClassifiedSample>,
    pub faces: Vec<FaceSlopeSummary>,
    pub spindle: DVec3,
}

/// α = arccos(|n · s|) in degrees.
pub fn slope_alpha_deg(normal: DVec3, spindle: DVec3) -> Option<f64> {
    let n = normal.normalize_or_zero();
    let s = spindle.normalize_or_zero();
    if n.length_squared() < 1e-12 || s.length_squared() < 1e-12 {
        return None;
    }
    let c = n.dot(s).abs().clamp(0.0, 1.0);
    Some(c.acos().to_degrees())
}

pub fn classify_alpha(alpha_deg: f64, th: SlopeThresholds) -> SlopeClass {
    if !alpha_deg.is_finite() {
        return SlopeClass::Unclassified;
    }
    let shallow = th.shallow_max_deg.min(th.steep_min_deg);
    let steep = th.steep_min_deg.max(th.shallow_max_deg);
    if alpha_deg <= shallow {
        SlopeClass::Shallow
    } else if alpha_deg >= steep {
        SlopeClass::Steep
    } else {
        SlopeClass::Transition
    }
}

pub fn classify_sample(
    sample: &BrepNormalSample,
    spindle: DVec3,
    th: SlopeThresholds,
) -> ClassifiedSample {
    let alpha = slope_alpha_deg(sample.normal, spindle);
    let (alpha_deg, class) = match alpha {
        Some(a) => (a, classify_alpha(a, th)),
        None => (f64::NAN, SlopeClass::Unclassified),
    };
    ClassifiedSample {
        face_index: sample.face_index,
        point: sample.point,
        normal: sample.normal.normalize_or_zero(),
        alpha_deg,
        class,
    }
}

/// Classify B-Rep faces with a UV-grid of normals (local evaluation).
pub fn classify_brep_slopes(
    brep: &Path,
    spindle: DVec3,
    th: SlopeThresholds,
    uv_frac: f64,
) -> Result<SlopeClassification, String> {
    let raw =
        brep_face_normal_samples(brep, uv_frac).map_err(|e| format!("normal samples: {e:?}"))?;
    if raw.is_empty() {
        return Err(t!("finish3d.classify.no_samples").into());
    }
    let samples: Vec<_> = raw
        .iter()
        .map(|s| classify_sample(s, spindle, th))
        .collect();

    let mut by_face: HashMap<i32, Vec<&ClassifiedSample>> = HashMap::new();
    for s in &samples {
        by_face.entry(s.face_index).or_default().push(s);
    }
    let mut faces = Vec::new();
    for (face_index, list) in by_face {
        let mut classes: HashMap<SlopeClass, usize> = HashMap::new();
        let mut a_min = f64::INFINITY;
        let mut a_max = f64::NEG_INFINITY;
        for s in &list {
            *classes.entry(s.class).or_default() += 1;
            if s.alpha_deg.is_finite() {
                a_min = a_min.min(s.alpha_deg);
                a_max = a_max.max(s.alpha_deg);
            }
        }
        let dominant = classes
            .iter()
            .filter(|(c, _)| **c != SlopeClass::Unclassified)
            .max_by_key(|(_, n)| *n)
            .map(|(c, _)| *c)
            .unwrap_or(SlopeClass::Unclassified);
        let distinct = classes
            .keys()
            .filter(|c| **c != SlopeClass::Unclassified)
            .count();
        let mixed =
            distinct > 1 || (a_max - a_min) > (th.steep_min_deg - th.shallow_max_deg).abs() + 5.0;
        faces.push(FaceSlopeSummary {
            face_index,
            n_samples: list.len(),
            dominant,
            mixed,
            alpha_min_deg: if a_min.is_finite() { a_min } else { f64::NAN },
            alpha_max_deg: if a_max.is_finite() { a_max } else { f64::NAN },
            classes,
        });
    }
    faces.sort_by_key(|f| f.face_index);
    Ok(SlopeClassification {
        samples,
        faces,
        spindle: spindle.normalize_or_zero(),
    })
}

/// Nearest-sample class at a world point (for region filtering).
pub fn class_near(classification: &SlopeClassification, p: DVec3, max_dist: f64) -> SlopeClass {
    let mut best = SlopeClass::Unclassified;
    let mut best_d2 = max_dist * max_dist;
    for s in &classification.samples {
        let d2 = (s.point - p).length_squared();
        if d2 <= best_d2 {
            best_d2 = d2;
            best = s.class;
        }
    }
    best
}

/// True when the sample class should be cut by Z-Level (Steep + Transition).
pub fn zlevel_eligible(c: SlopeClass) -> bool {
    matches!(c, SlopeClass::Steep | SlopeClass::Transition)
}

/// True when the sample class should be cut by Parallel (Shallow + Transition).
pub fn parallel_eligible(c: SlopeClass) -> bool {
    matches!(c, SlopeClass::Shallow | SlopeClass::Transition)
}

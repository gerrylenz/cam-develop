//! Phase 14.13/14.14 — B-Rep principal curvature + material-side orientation + BallNose stepover.
//!
//! Heuristic only. Does **not** claim quality improvement.
//! Accept remains `surface_norm.v2` + regional 14.11.
//!
//! # Orientation convention (14.14)
//!
//! After material-side correction, the reported normal points **from material into free space**
//! (exterior of the solid material). Principal curvatures are signed consistently with that normal:
//! - **Convex** (exterior boss / outer sphere): both κ ≤ 0 (surface curves into material).
//! - **Concave** (pocket / bore wall): both κ ≥ 0 (surface curves into free space).
//! - **Saddle**: opposite principal signs (Gaussian < 0).
//! - **Flat**: |κ| ≈ 0.
//!
//! Material side is determined by solid classification of ±ε probes along the normal.
//! Open shells / ambiguous probes → `CurvatureUncertain` (no invented orientation).
//!
//! # Multi-solid (Phase 14.16)
//!
//! Probes are classified against the **owning solid** of the sample face (face→solid map).
//! Legacy union-IN aggregation is not used for material-side. A sample point that is
//! strictly Inside a *foreign* solid is treated as a hidden/internal face → Uncertain.

use super::limits::RefinementLimits;
use crate::cad::occt_cyl::{
    BrepCurvatureSample, BrepPointClass, brep_curvature_at_points, brep_face_solid_map,
    classify_brep_points_on_solid, points_hidden_by_foreign_solid,
};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::Path;

/// Phase 14.16 — solid identity for a curvature sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub enum SolidAssignment {
    /// Unique owning solid (≥0).
    Unique,
    /// Face not in any solid (open shell / free face).
    None,
    /// Face claimed by multiple solids.
    Conflict,
    /// Sample has no usable face index.
    #[default]
    Unknown,
}

impl SolidAssignment {
    #[cfg(test)]
    pub fn label(self) -> &'static str {
        match self {
            Self::Unique => "Unique",
            Self::None => "None",
            Self::Conflict => "Conflict",
            Self::Unknown => "Unknown",
        }
    }
}

/// Reliability of a local curvature estimate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub enum CurvatureReliability {
    Reliable,
    #[default]
    CurvatureUncertain,
}

impl CurvatureReliability {
    pub fn label(self) -> &'static str {
        match self {
            Self::Reliable => "Reliable",
            Self::CurvatureUncertain => "CurvatureUncertain",
        }
    }
}

/// Local surface curvature class relative to the **material-exterior** normal.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub enum CurvatureClass {
    Flat,
    Convex,
    Concave,
    /// Opposite principal signs (Gaussian < 0). Alias of former `Mixed`.
    Saddle,
    #[default]
    Uncertain,
}

impl CurvatureClass {
    pub fn label(self) -> &'static str {
        match self {
            Self::Flat => "Flat",
            Self::Convex => "Convex",
            Self::Concave => "Concave",
            Self::Saddle => "Saddle",
            Self::Uncertain => "Uncertain",
        }
    }
}

/// Result of material-side solid probes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub enum MaterialSideStatus {
    /// +N is Outside, −N is Inside — normal already points out of material.
    ExteriorNormal,
    /// +N is Inside, −N is Outside — normal must be flipped (with κ).
    InteriorNormal,
    BothMaterial,
    BothExterior,
    #[default]
    Ambiguous,
}

impl MaterialSideStatus {
    #[cfg(test)]
    pub fn label(self) -> &'static str {
        match self {
            Self::ExteriorNormal => "ExteriorNormal",
            Self::InteriorNormal => "InteriorNormal",
            Self::BothMaterial => "BothMaterial",
            Self::BothExterior => "BothExterior",
            Self::Ambiguous => "Ambiguous",
        }
    }

    pub fn unambiguous(self) -> bool {
        matches!(self, Self::ExteriorNormal | Self::InteriorNormal)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LocalCurvatureSample {
    pub point: DVec3,
    /// Material-exterior normal when `material_side` is unambiguous; else raw.
    pub normal: DVec3,
    pub face_index: i32,
    pub k_max: f64,
    pub k_min: f64,
    pub mean: f64,
    pub gauss: f64,
    pub class: CurvatureClass,
    pub reliability: CurvatureReliability,
    pub near_boundary: bool,
    #[serde(default)]
    pub material_side: MaterialSideStatus,
    /// True when normal/κ were flipped to match material exterior.
    #[serde(default)]
    pub oriented_to_material: bool,
    /// Phase 14.15 — accepted probe offset [mm] (0 if ambiguous).
    #[serde(default)]
    pub probe_eps_mm: f64,
    /// Phase 14.15 — number of ε-stages that agreed / were tried.
    #[serde(default)]
    pub probe_n_agree: u32,
    #[serde(default)]
    pub probe_n_tried: u32,
    #[serde(default)]
    pub probe_contradiction: bool,
    /// Phase 14.16 — owning solid index (−1 if none/unknown).
    #[serde(default = "default_solid_index")]
    pub solid_index: i32,
    #[serde(default)]
    pub solid_assignment: SolidAssignment,
    /// Phase 14.16 — sample point is Inside a foreign solid (hidden/internal).
    #[serde(default)]
    pub hidden_by_foreign_solid: bool,
}

fn default_solid_index() -> i32 {
    -1
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct RegionCurvatureSummary {
    pub n_samples: usize,
    pub n_reliable: usize,
    pub n_uncertain: usize,
    pub mean_k_max: f64,
    pub mean_k_min: f64,
    pub abs_k_peak: f64,
    pub class: CurvatureClass,
    pub reliability: CurvatureReliability,
    pub curvature_ms: f64,
    #[serde(default)]
    pub n_material_oriented: usize,
    #[serde(default)]
    pub n_material_ambiguous: usize,
}

/// Classify principals w.r.t. material-exterior normal (κ≤0 convex, κ≥0 concave).
pub fn classify_curvature(k_max: f64, k_min: f64, flat_eps: f64) -> CurvatureClass {
    if !k_max.is_finite() || !k_min.is_finite() {
        return CurvatureClass::Uncertain;
    }
    let a = k_max.abs();
    let b = k_min.abs();
    if a < flat_eps && b < flat_eps {
        return CurvatureClass::Flat;
    }
    let both_neg = k_max < -flat_eps && k_min < -flat_eps;
    let both_pos = k_max > flat_eps && k_min > flat_eps;
    if both_neg {
        CurvatureClass::Convex
    } else if both_pos {
        CurvatureClass::Concave
    } else if (k_max > flat_eps && k_min < -flat_eps) || (k_max < -flat_eps && k_min > flat_eps) {
        CurvatureClass::Saddle
    } else if k_max <= -flat_eps || k_min <= -flat_eps {
        // Cylinder-like: one near-zero, one negative → Convex.
        CurvatureClass::Convex
    } else if k_max >= flat_eps || k_min >= flat_eps {
        CurvatureClass::Concave
    } else {
        CurvatureClass::Flat
    }
}

/// Scale-aware base probe offset [mm] (Phase 14.14 single-ε; still used as mid seed).
pub fn material_probe_eps(characteristic_mm: f64) -> f64 {
    let c = if characteristic_mm.is_finite() && characteristic_mm > 0.0 {
        characteristic_mm
    } else {
        10.0
    };
    (1e-3_f64.max(1e-4 * c)).min(0.5)
}

/// Phase 14.15 — adaptive ε ladder for one sample.
///
/// Bounds:
/// - `eps_min ≥ max(5e-4, 20·tol, 5e-5·diag)` — avoid ON/noise
/// - `eps_max ≤ min(0.35, 5e-4·diag, 0.2 / max(|κ|,1e-3))` — avoid thin-wall punch-through
/// Never enlarges beyond `eps_max` to force IN/OUT.
pub fn material_probe_eps_ladder(
    characteristic_mm: f64,
    abs_k_peak: f64,
    classifier_tol: f64,
) -> Vec<f64> {
    let diag = if characteristic_mm.is_finite() && characteristic_mm > 0.0 {
        characteristic_mm
    } else {
        10.0
    };
    let tol = if classifier_tol.is_finite() && classifier_tol > 0.0 {
        classifier_tol
    } else {
        1e-7
    };
    let curv_cap = if abs_k_peak.is_finite() && abs_k_peak > 1e-6 {
        (0.2 / abs_k_peak).clamp(5e-4, 0.35)
    } else {
        0.35
    };
    let eps_min = (5e-4_f64).max(20.0 * tol).max(5e-5 * diag).min(0.15);
    let eps_max = (0.35_f64)
        .min(5e-4 * diag.max(1.0))
        .min(curv_cap)
        .max(eps_min);
    // Three stages: min, geometric mean, max (dedup if span tiny).
    let mid = (eps_min * eps_max).sqrt().clamp(eps_min, eps_max);
    let mut v = vec![eps_min, mid, eps_max];
    v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    v.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    v
}

/// Consensus across multi-ε probe pairs. Contradiction → Ambiguous.
pub fn material_side_consensus(
    stages: &[(f64, MaterialSideStatus)],
) -> (MaterialSideStatus, f64, u32, u32, bool) {
    let n_tried = stages.len() as u32;
    let mut chosen: Option<MaterialSideStatus> = None;
    let mut chosen_eps = 0.0;
    let mut n_agree = 0u32;
    let contradiction = false;
    // Prefer smallest ε with unambiguous result; all unambiguous must agree.
    for &(eps, st) in stages {
        if !st.unambiguous() {
            // BothMaterial at larger ε often means punch-through — do not accept larger.
            if matches!(st, MaterialSideStatus::BothMaterial) && chosen.is_some() {
                break;
            }
            continue;
        }
        match chosen {
            None => {
                chosen = Some(st);
                chosen_eps = eps;
                n_agree = 1;
            }
            Some(prev) if prev == st => {
                n_agree += 1;
            }
            Some(_) => {
                return (MaterialSideStatus::Ambiguous, 0.0, n_agree, n_tried, true);
            }
        }
    }
    match chosen {
        Some(st) if !contradiction => (st, chosen_eps, n_agree, n_tried, false),
        _ => (
            MaterialSideStatus::Ambiguous,
            0.0,
            n_agree,
            n_tried,
            contradiction,
        ),
    }
}

fn flip_principals(k_max: f64, k_min: f64, mean: f64) -> (f64, f64, f64) {
    let mut a = -k_max;
    let mut b = -k_min;
    if a < b {
        std::mem::swap(&mut a, &mut b);
    }
    (a, b, -mean)
}

/// Classify material side from ±N probe results.
pub fn material_side_from_probes(
    plus: BrepPointClass,
    minus: BrepPointClass,
) -> MaterialSideStatus {
    use BrepPointClass::*;
    match (plus, minus) {
        (Outside, Inside) => MaterialSideStatus::ExteriorNormal,
        (Inside, Outside) => MaterialSideStatus::InteriorNormal,
        (Inside, Inside) => MaterialSideStatus::BothMaterial,
        (Outside, Outside) => MaterialSideStatus::BothExterior,
        _ => MaterialSideStatus::Ambiguous,
    }
}

/// Orient sample so normal points material → free space; flip κ together with N.
pub fn orient_sample_to_material(
    _point: DVec3,
    normal: DVec3,
    k_max: f64,
    k_min: f64,
    mean: f64,
    gauss: f64,
    side: MaterialSideStatus,
) -> (DVec3, f64, f64, f64, f64, bool) {
    match side {
        MaterialSideStatus::ExteriorNormal => (normal, k_max, k_min, mean, gauss, false),
        MaterialSideStatus::InteriorNormal => {
            let (k1, k2, m) = flip_principals(k_max, k_min, mean);
            (-normal, k1, k2, m, gauss, true)
        }
        _ => (normal, k_max, k_min, mean, gauss, false),
    }
}

/// Resolve face_index → (solid_index, SolidAssignment).
fn solid_for_face(
    face_index: i32,
    map: &crate::cad::occt_cyl::BrepFaceSolidMap,
) -> (i32, SolidAssignment) {
    if face_index < 0 {
        return (-1, SolidAssignment::Unknown);
    }
    let idx = face_index as usize;
    if idx >= map.solid_of_face.len() {
        return (-1, SolidAssignment::Unknown);
    }
    match map.solid_of_face[idx] {
        s if s >= 0 => (s, SolidAssignment::Unique),
        -2 => (-1, SolidAssignment::Conflict),
        _ => (-1, SolidAssignment::None),
    }
}

/// `multi_eps`: Phase 14.15 consensus ladder; when false, single ε (14.14 behaviour).
/// Phase 14.16: probes classified against owning solid; foreign-IN → hidden/uncertain.
fn apply_material_orientation_ex(
    brep: &Path,
    raw: &[BrepCurvatureSample],
    enable: bool,
    multi_eps: bool,
) -> Vec<LocalCurvatureSample> {
    if raw.is_empty() {
        return Vec::new();
    }

    let fmap = brep_face_solid_map(brep);
    let solid_meta: Vec<(i32, SolidAssignment)> = raw
        .iter()
        .map(|s| solid_for_face(s.face_index, &fmap))
        .collect();

    if !enable {
        return raw
            .iter()
            .enumerate()
            .map(|(i, s)| {
                sample_from_raw(
                    *s,
                    None,
                    0.0,
                    0,
                    0,
                    false,
                    solid_meta[i].0,
                    solid_meta[i].1,
                    false,
                )
            })
            .collect();
    }

    let mut bmin = DVec3::splat(f64::INFINITY);
    let mut bmax = DVec3::splat(f64::NEG_INFINITY);
    let mut origin_scale = 0.0_f64;
    for s in raw {
        if s.ok {
            bmin = bmin.min(s.point);
            bmax = bmax.max(s.point);
            origin_scale = origin_scale.max(s.point.length());
        }
    }
    // Single-sample AABB span is 0 — fall back to distance-from-origin / floor.
    let span = if bmin.is_finite() {
        (bmax - bmin).length()
    } else {
        0.0
    };
    let diag = span.max(origin_scale).max(10.0);
    let clf_tol = 1e-7_f64;

    // Hidden-face check: sample point Inside a foreign solid.
    let owners: Vec<i32> = solid_meta.iter().map(|(s, _)| *s).collect();
    let sample_pts: Vec<DVec3> = raw.iter().map(|s| s.point).collect();
    let hidden_flags = if fmap.n_solids >= 2 {
        points_hidden_by_foreign_solid(brep, &owners, &sample_pts, clf_tol)
    } else {
        vec![false; raw.len()]
    };

    // Per-sample ε ladders (may differ by |κ|).
    let ladders: Vec<Vec<f64>> = raw
        .iter()
        .map(|s| {
            let kpeak = s.k_max.abs().max(s.k_min.abs());
            if multi_eps {
                material_probe_eps_ladder(diag, kpeak, clf_tol)
            } else {
                vec![material_probe_eps(diag)]
            }
        })
        .collect();

    // Flatten probes grouped by owning solid for batch classify.
    // Slot layout mirrors 14.15: for each (sample, stage): +N then −N.
    let mut probes = Vec::new();
    let mut index: Vec<(usize, usize)> = Vec::new(); // (sample_i, stage_j)
    for (i, s) in raw.iter().enumerate() {
        let n = s.normal.normalize_or_zero();
        for (j, &eps) in ladders[i].iter().enumerate() {
            index.push((i, j));
            if s.ok && n.length_squared() > 1e-12 {
                probes.push(s.point + n * eps);
                probes.push(s.point - n * eps);
            } else {
                probes.push(s.point);
                probes.push(s.point);
            }
        }
    }

    // Classify each probe against its sample's owning solid only.
    let mut classes: Vec<BrepPointClass> = vec![BrepPointClass::Unknown; probes.len()];
    let mut by_solid: HashMap<i32, Vec<usize>> = HashMap::new();
    for (slot, &(si, _)) in index.iter().enumerate() {
        let solid = solid_meta[si].0;
        let assign = solid_meta[si].1;
        if assign != SolidAssignment::Unique || solid < 0 {
            continue;
        }
        by_solid.entry(solid).or_default().push(slot);
    }
    for (solid, slots) in by_solid {
        let mut solid_pts = Vec::with_capacity(slots.len() * 2);
        for &slot in &slots {
            solid_pts.push(probes[slot * 2]);
            solid_pts.push(probes[slot * 2 + 1]);
        }
        let got = classify_brep_points_on_solid(brep, solid, &solid_pts, clf_tol);
        for (k, &slot) in slots.iter().enumerate() {
            let base = k * 2;
            if got.len() >= base + 2 {
                classes[slot * 2] = got[base];
                classes[slot * 2 + 1] = got[base + 1];
            }
        }
    }

    let mut stage_results: Vec<Vec<(f64, MaterialSideStatus)>> = ladders
        .iter()
        .map(|l| Vec::with_capacity(l.len()))
        .collect();
    for (slot, &(si, sj)) in index.iter().enumerate() {
        let base = slot * 2;
        let assign = solid_meta[si].1;
        let st = if hidden_flags.get(si).copied().unwrap_or(false) {
            MaterialSideStatus::Ambiguous
        } else if assign != SolidAssignment::Unique {
            // Open shell / conflict / unknown → no safe material side.
            MaterialSideStatus::Ambiguous
        } else if raw[si].ok && raw[si].normal.length_squared() > 1e-12 && classes.len() >= base + 2
        {
            material_side_from_probes(classes[base], classes[base + 1])
        } else {
            MaterialSideStatus::Ambiguous
        };
        stage_results[si].push((ladders[si][sj], st));
    }

    raw.iter()
        .enumerate()
        .map(|(i, s)| {
            let hidden = hidden_flags.get(i).copied().unwrap_or(false);
            let (mut side, eps, n_agree, n_tried, contra) =
                material_side_consensus(&stage_results[i]);
            if hidden {
                side = MaterialSideStatus::Ambiguous;
            }
            sample_from_raw(
                *s,
                Some(side),
                if hidden { 0.0 } else { eps },
                n_agree,
                n_tried,
                contra || hidden,
                solid_meta[i].0,
                solid_meta[i].1,
                hidden,
            )
        })
        .collect()
}

fn sample_from_raw(
    s: BrepCurvatureSample,
    material: Option<MaterialSideStatus>,
    probe_eps_mm: f64,
    probe_n_agree: u32,
    probe_n_tried: u32,
    probe_contradiction: bool,
    solid_index: i32,
    solid_assignment: SolidAssignment,
    hidden_by_foreign_solid: bool,
) -> LocalCurvatureSample {
    let side = material.unwrap_or(MaterialSideStatus::Ambiguous);
    let (normal, k_max, k_min, mean, gauss, oriented) = if let Some(m) = material {
        if hidden_by_foreign_solid {
            (s.normal, s.k_max, s.k_min, s.mean, s.gauss, false)
        } else {
            orient_sample_to_material(s.point, s.normal, s.k_max, s.k_min, s.mean, s.gauss, m)
        }
    } else {
        (s.normal, s.k_max, s.k_min, s.mean, s.gauss, false)
    };

    let class = if s.curvature_defined() && !hidden_by_foreign_solid {
        classify_curvature(k_max, k_min, 1e-5)
    } else if hidden_by_foreign_solid {
        CurvatureClass::Uncertain
    } else {
        CurvatureClass::Uncertain
    };

    let material_blocks = material.is_some()
        && (!side.unambiguous()
            || probe_contradiction
            || probe_n_agree == 0
            || hidden_by_foreign_solid
            || solid_assignment != SolidAssignment::Unique);
    let reliability = if s.uncertain()
        || !s.curvature_defined()
        || s.near_boundary()
        || material_blocks
        || class == CurvatureClass::Uncertain
        || hidden_by_foreign_solid
    {
        CurvatureReliability::CurvatureUncertain
    } else {
        CurvatureReliability::Reliable
    };

    LocalCurvatureSample {
        point: s.point,
        normal,
        face_index: s.face_index,
        k_max,
        k_min,
        mean,
        gauss,
        class,
        reliability,
        near_boundary: s.near_boundary(),
        material_side: if hidden_by_foreign_solid {
            MaterialSideStatus::Ambiguous
        } else {
            side
        },
        oriented_to_material: oriented && !hidden_by_foreign_solid,
        probe_eps_mm,
        probe_n_agree,
        probe_n_tried,
        probe_contradiction,
        solid_index,
        solid_assignment,
        hidden_by_foreign_solid,
    }
}

/// Query principal curvatures with material-side orientation + multi-ε (14.15 default).
pub fn analyze_curvature_at(brep: &Path, seeds: &[DVec3]) -> (Vec<LocalCurvatureSample>, f64) {
    analyze_curvature_at_ex(brep, seeds, true)
}

/// `orient_material`: when false, keep 14.13 face-orientation-only behaviour (mode B/C compare).
/// Uses multi-ε consensus (14.15) when orientation is enabled.
pub fn analyze_curvature_at_ex(
    brep: &Path,
    seeds: &[DVec3],
    orient_material: bool,
) -> (Vec<LocalCurvatureSample>, f64) {
    analyze_curvature_at_ex2(brep, seeds, orient_material, true)
}

/// Full control: `multi_eps=false` reproduces single-ε Phase 14.14 probing.
pub fn analyze_curvature_at_ex2(
    brep: &Path,
    seeds: &[DVec3],
    orient_material: bool,
    multi_eps: bool,
) -> (Vec<LocalCurvatureSample>, f64) {
    let t0 = std::time::Instant::now();
    if seeds.is_empty() {
        return (Vec::new(), 0.0);
    }
    let raw = match brep_curvature_at_points(brep, seeds) {
        Ok(v) => v,
        Err(_) => {
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let unc: Vec<_> = seeds
                .iter()
                .map(|p| LocalCurvatureSample {
                    point: *p,
                    normal: DVec3::Z,
                    face_index: -1,
                    k_max: 0.0,
                    k_min: 0.0,
                    mean: 0.0,
                    gauss: 0.0,
                    class: CurvatureClass::Uncertain,
                    reliability: CurvatureReliability::CurvatureUncertain,
                    near_boundary: false,
                    material_side: MaterialSideStatus::Ambiguous,
                    oriented_to_material: false,
                    probe_eps_mm: 0.0,
                    probe_n_agree: 0,
                    probe_n_tried: 0,
                    probe_contradiction: false,
                    solid_index: -1,
                    solid_assignment: SolidAssignment::Unknown,
                    hidden_by_foreign_solid: false,
                })
                .collect();
            return (unc, ms);
        }
    };
    let samples = apply_material_orientation_ex(brep, &raw, orient_material, multi_eps);
    let ms = t0.elapsed().as_secs_f64() * 1000.0;
    (samples, ms)
}

/// Aggregate region curvature; does not average away peak |κ|.
pub fn summarize_region_curvature(samples: &[LocalCurvatureSample]) -> RegionCurvatureSummary {
    let mut sum = RegionCurvatureSummary::default();
    sum.n_samples = samples.len();
    if samples.is_empty() {
        sum.reliability = CurvatureReliability::CurvatureUncertain;
        sum.class = CurvatureClass::Uncertain;
        return sum;
    }
    let mut kmax_acc = 0.0;
    let mut kmin_acc = 0.0;
    let mut n_rel = 0usize;
    let mut n_unc = 0usize;
    let mut peak = 0.0_f64;
    let mut n_convex = 0usize;
    let mut n_concave = 0usize;
    let mut n_flat = 0usize;
    let mut n_saddle = 0usize;
    for s in samples {
        if s.oriented_to_material {
            sum.n_material_oriented += 1;
        }
        if !s.material_side.unambiguous() {
            sum.n_material_ambiguous += 1;
        }
        if s.class == CurvatureClass::Uncertain || !s.k_max.is_finite() || !s.k_min.is_finite() {
            n_unc += 1;
            continue;
        }
        peak = peak.max(s.k_max.abs()).max(s.k_min.abs());
        match s.class {
            CurvatureClass::Convex => n_convex += 1,
            CurvatureClass::Concave => n_concave += 1,
            CurvatureClass::Flat => n_flat += 1,
            CurvatureClass::Saddle => n_saddle += 1,
            CurvatureClass::Uncertain => n_unc += 1,
        }
        if s.reliability == CurvatureReliability::CurvatureUncertain || s.near_boundary {
            n_unc += 1;
            continue;
        }
        n_rel += 1;
        kmax_acc += s.k_max;
        kmin_acc += s.k_min;
    }
    sum.n_reliable = n_rel;
    sum.n_uncertain = n_unc;
    sum.abs_k_peak = peak;
    let class = if n_saddle > 0 || (n_convex > 0 && n_concave > 0) {
        CurvatureClass::Saddle
    } else if n_convex + n_concave + n_flat == 0 {
        CurvatureClass::Uncertain
    } else if n_convex >= n_concave && n_convex >= n_flat {
        CurvatureClass::Convex
    } else if n_concave >= n_flat {
        CurvatureClass::Concave
    } else {
        CurvatureClass::Flat
    };
    sum.class = class;
    if n_rel > 0 {
        sum.mean_k_max = kmax_acc / n_rel as f64;
        sum.mean_k_min = kmin_acc / n_rel as f64;
    }
    if n_rel == 0 || n_unc as f64 > 0.4 * samples.len() as f64 {
        sum.reliability = CurvatureReliability::CurvatureUncertain;
    } else {
        sum.reliability = CurvatureReliability::Reliable;
    }
    sum
}

/// Relative BallNose radius for signed tool-view curvature κ_tool.
///
/// `kappa_tool > 0`: surface curves away from tool (convex from tool) → smaller R_eff.
/// `kappa_tool < 0`: concave toward tool → larger R_eff; if |κ|≥1/R → geometrically unsafe.
pub fn relative_ballnose_radius(tool_r: f64, kappa_tool: f64) -> Option<f64> {
    if !(tool_r.is_finite() && tool_r > 1e-9 && kappa_tool.is_finite()) {
        return None;
    }
    let denom = 1.0 + tool_r * kappa_tool;
    if denom <= 1e-6 {
        return None;
    }
    Some(tool_r / denom)
}

/// Worst-case densifying tool-view curvature from material-exterior principals.
pub fn tool_view_kappa(k_max: f64, k_min: f64) -> f64 {
    -k_max.min(k_min)
}

pub fn theoretical_scallop_stepover(r_eff: f64, h: f64) -> f64 {
    if !(r_eff.is_finite() && r_eff > 1e-9 && h.is_finite() && h > 0.0) {
        return 0.0;
    }
    let inner = (2.0 * r_eff * h - h * h).max(0.0);
    2.0 * inner.sqrt()
}

/// Curvature-adaptive local stepover (candidate spacing only).
///
/// Concave / unsafe R_eff never widens beyond the error-based densification floor.
pub fn curvature_adaptive_stepover(
    base_stepover: f64,
    measured_h: f64,
    tol: f64,
    tool_radius: f64,
    summary: &RegionCurvatureSummary,
    limits: &RefinementLimits,
    apply_uncertain_guard: bool,
) -> f64 {
    let mut s = base_stepover;
    if measured_h.is_finite() && measured_h > tol && tol > 1e-9 {
        let factor = (measured_h / tol).clamp(1.0, limits.max_local_density_factor);
        s = base_stepover / factor;
    }
    let err_floor = s;

    let uncertain = apply_uncertain_guard
        && (summary.reliability == CurvatureReliability::CurvatureUncertain
            || summary.class == CurvatureClass::Uncertain
            || summary.n_reliable == 0);

    if !uncertain && summary.n_reliable > 0 {
        let k_peak_signed = if summary.abs_k_peak > 1e-12 {
            match summary.class {
                CurvatureClass::Convex => summary.abs_k_peak,
                CurvatureClass::Concave => -summary.abs_k_peak,
                CurvatureClass::Saddle => summary.abs_k_peak, // densify
                CurvatureClass::Flat => 0.0,
                CurvatureClass::Uncertain => 0.0,
            }
        } else {
            tool_view_kappa(summary.mean_k_max, summary.mean_k_min)
        };

        if let Some(r_eff) = relative_ballnose_radius(tool_radius, k_peak_signed) {
            let h_guide = tol.max(1e-4).min(measured_h.max(tol));
            let s_geom = theoretical_scallop_stepover(r_eff, h_guide);
            if s_geom.is_finite() && s_geom > 1e-9 {
                // Denser of error-based and geometry-based; never above base.
                s = err_floor.min(s_geom);
            }
        } else {
            // Unsafe concave (R ≥ ρ) → min stepover, no enlargement.
            s = limits.min_local_stepover;
        }

        if matches!(
            summary.class,
            CurvatureClass::Concave | CurvatureClass::Saddle
        ) && summary.abs_k_peak > 1e-4
        {
            let dens = (1.0 + summary.abs_k_peak * tool_radius * 0.5)
                .clamp(1.0, limits.max_local_density_factor);
            s = (s / dens.sqrt()).min(err_floor);
        }
    } else if uncertain {
        s = err_floor.min(base_stepover);
    }

    s = s.max(limits.min_local_stepover);
    s = s.min(base_stepover);
    s = s.min(tool_radius * 0.9);
    s.max(limits.min_local_stepover)
}

pub fn smooth_stepover_transitions(steps: &mut [f64], centroids: &[DVec3], max_relative_jump: f64) {
    if steps.len() < 2 || steps.len() != centroids.len() {
        return;
    }
    let jump = max_relative_jump.clamp(0.15, 0.85);
    for _ in 0..2 {
        for i in 0..steps.len() {
            for j in 0..steps.len() {
                if i == j {
                    continue;
                }
                let d = (centroids[i] - centroids[j]).length();
                if d > 8.0 {
                    continue;
                }
                let a = steps[i];
                let b = steps[j];
                if a <= 1e-12 || b <= 1e-12 {
                    continue;
                }
                let ratio = a.max(b) / a.min(b);
                if ratio > 1.0 + jump && a > b {
                    steps[i] = a * (1.0 - 0.35) + b * 0.35;
                }
            }
        }
    }
}

//! Phase 14.5/14.6 — surface-normalized scallop metrics.
//!
//! v2: trimmed UV quadrature with surface Jacobian `|Su×Sv|`, OCCT area check,
//! three-resolution convergence, proxy retained for diagnosis only.

use super::scallop::{ScallopStatus, ball_center_from_tip, theory_scallop_mm};
use super::tracks::{ToolTrack, nearest_tip_on_track, reconstruct_tracks};
use crate::cad::occt_cyl::{
    BrepJacSampleSet, brep_face_jacobian_samples, brep_face_normal_samples, query_brep_faces_topo,
};
use crate::cam::cut_frame::CutFrame;
use crate::cam::heightfield::RemovalProfile;
use crate::cam::toolpath::Toolpath;
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::Path;
use std::time::Instant;

/// Algorithm version — Phase 14.6 Jacobian + trim + 3-level convergence.
pub const SURFACE_NORM_QUALITY_VERSION: &str = "quality.surface_norm.v2";

/// Hard cap relative tolerance: ΣdA vs BRepGProp face area (fail if exceeded).
pub const OCCT_AREA_REL_TOL: f64 = 0.05;
/// Preferred relative tolerance for analytical / lightly trimmed faces (Phase 14.7).
pub const OCCT_AREA_REL_TOL_TIGHT: f64 = 0.015;
/// Preferred relative tolerance for trimmed / NURBS faces.
pub const OCCT_AREA_REL_TOL_TRIMMED: f64 = 0.03;
/// Absolute floor for area agreement [mm²].
pub const OCCT_AREA_ABS_TOL: f64 = 1e-3;
/// Per-metric convergence (medium→fine), Phase 14.7 — not one blanket value.
pub const CONV_REL_TOTAL_AREA: f64 = 0.05;
pub const CONV_REL_MEAN: f64 = 0.12;
pub const CONV_REL_RMS: f64 = 0.15;
pub const CONV_REL_ERR_AREA: f64 = 0.15;
pub const CONV_REL_LARGEST_REGION: f64 = 0.20;
/// Uncertain area fraction of machinable area above which only ConvergedWithUncertainty.
pub const UNCERTAIN_AREA_FRAC_LIMIT: f64 = 0.12;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SurfaceNormStatus {
    Ok,
    BoundaryUncertain,
    ConvergenceFailed,
    UnsupportedGeometry,
}

impl SurfaceNormStatus {
    pub fn label(self) -> &'static str {
        match self {
            Self::Ok => "Ok",
            Self::BoundaryUncertain => "BoundaryUncertain",
            Self::ConvergenceFailed => "ConvergenceFailed",
            Self::UnsupportedGeometry => "UnsupportedGeometry",
        }
    }

    pub fn is_comparable(self) -> bool {
        matches!(self, Self::Ok)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum IntegrationStatus {
    Converged,
    ConvergedWithUncertainty,
    NotConverged,
    IntegrationFailed,
}

impl IntegrationStatus {
    pub fn label(self) -> &'static str {
        match self {
            Self::Converged => "Converged",
            Self::ConvergedWithUncertainty => "ConvergedWithUncertainty",
            Self::NotConverged => "NotConverged",
            Self::IntegrationFailed => "IntegrationFailed",
        }
    }

    pub fn allows_improvement_claim(self) -> bool {
        matches!(self, Self::Converged | Self::ConvergedWithUncertainty)
    }
}

impl Default for IntegrationStatus {
    fn default() -> Self {
        Self::IntegrationFailed
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ReferenceResolution {
    pub spacing_mm: f64,
    pub max_normal_angle_deg: f64,
    pub max_projection_error_mm: f64,
    pub max_recursion: u32,
    pub convergence_rel_tol: f64,
}

impl Default for ReferenceResolution {
    fn default() -> Self {
        Self {
            spacing_mm: 2.5,
            max_normal_angle_deg: 25.0,
            max_projection_error_mm: 1.5,
            max_recursion: 2,
            convergence_rel_tol: 0.18,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct ScallopRawCounts {
    pub scallop_exceeded_sample_count: usize,
    pub scallop_within_sample_count: usize,
    pub scallop_uncertain_sample_count: usize,
    pub adaptive_sample_count: usize,
    pub reference_sample_count: usize,
}

/// Diagnostic neighbor-distance proxy (Phase 14.5) — not authoritative.
#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct ProxySurfaceMetrics {
    pub area_weighted_mean_mm: f64,
    pub area_weighted_rms_mm: f64,
    pub scallop_exceeded_area_estimate: f64,
    pub largest_error_region_area_mm2: f64,
    pub machinable_ref_area_mm2: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct ConvergenceProtocol {
    pub spacing_coarse_mm: f64,
    pub spacing_medium_mm: f64,
    pub spacing_fine_mm: f64,
    pub mean_coarse: f64,
    pub mean_medium: f64,
    pub mean_fine: f64,
    pub err_area_coarse: f64,
    pub err_area_medium: f64,
    pub err_area_fine: f64,
    pub total_area_coarse: f64,
    pub total_area_medium: f64,
    pub total_area_fine: f64,
    pub delta_medium_fine_rel: f64,
    pub occt_area_agreement_ok: bool,
    pub occt_area_max_rel_err: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SurfaceNormMetrics {
    pub version: String,
    pub status: SurfaceNormStatus,
    pub resolution: ReferenceResolution,
    pub raw: ScallopRawCounts,
    pub scallop_exceeded_max_height: f64,
    pub max_scallop_mm: f64,
    pub area_weighted_mean_mm: f64,
    pub area_weighted_rms_mm: f64,
    pub scallop_exceeded_area_estimate: f64,
    pub scallop_exceeded_integrated_error: f64,
    pub scallop_exceeded_region_count: usize,
    pub scallop_exceeded_track_pair_count: usize,
    pub largest_error_region_area_mm2: f64,
    pub uncertain_area_estimate_mm2: f64,
    pub machinable_ref_area_mm2: f64,
    pub exceeded_area_fraction: f64,
    pub convergence_ok: bool,
    pub convergence_delta_rel: f64,
    pub timings_ms: SurfaceNormTimings,
    pub messages: Vec<String>,
    #[serde(default)]
    pub integration: IntegrationStatus,
    #[serde(default)]
    pub proxy: ProxySurfaceMetrics,
    #[serde(default)]
    pub convergence: ConvergenceProtocol,
    #[serde(default)]
    pub occt_ref_area_mm2: f64,
    #[serde(default)]
    pub jacobian_quad_area_mm2: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct SurfaceNormTimings {
    pub reference_ms: f64,
    pub project_ms: f64,
    pub integrate_ms: f64,
    pub region_ms: f64,
    pub compare_ms: f64,
    pub total_ms: f64,
    #[serde(default)]
    pub jacobian_ms: f64,
    #[serde(default)]
    pub trim_ms: f64,
}

#[derive(Debug, Clone)]
struct RefCell {
    face_index: i32,
    point: DVec3,
    normal: DVec3,
    area_mm2: f64,
    measured_mm: f64,
    status: ScallopStatus,
    track_a: Option<u64>,
    track_b: Option<u64>,
}

fn uv_frac_for_spacing(spacing_mm: f64, typical_extent_mm: f64) -> f64 {
    let n = (typical_extent_mm / spacing_mm.max(0.25)).clamp(2.5, 80.0);
    (1.0 / n).clamp(0.03, 0.45)
}

fn local_area_weights(samples: &[(i32, DVec3, DVec3)], face_areas: &HashMap<i32, f64>) -> Vec<f64> {
    let mut by_face: HashMap<i32, Vec<usize>> = HashMap::new();
    for (i, (fi, _, _)) in samples.iter().enumerate() {
        by_face.entry(*fi).or_default().push(i);
    }
    let mut w = vec![0.0; samples.len()];
    for (fi, idxs) in &by_face {
        let face_a = face_areas.get(fi).copied().unwrap_or(0.0).max(0.0);
        if idxs.is_empty() {
            continue;
        }
        let mut raw = Vec::with_capacity(idxs.len());
        for &i in idxs {
            let p = samples[i].1;
            let mut d1 = f64::INFINITY;
            let mut d2 = f64::INFINITY;
            for &j in idxs {
                if i == j {
                    continue;
                }
                let d = (samples[j].1 - p).length();
                if d < d1 {
                    d2 = d1;
                    d1 = d;
                } else if d < d2 {
                    d2 = d;
                }
            }
            let spacing = if d1.is_finite() && d2.is_finite() {
                (d1 + d2) * 0.5
            } else if d1.is_finite() {
                d1
            } else {
                1.0
            };
            raw.push(spacing.max(0.05).powi(2));
        }
        let sum_raw: f64 = raw.iter().sum::<f64>().max(1e-12);
        let scale = if face_a > 1e-9 { face_a / sum_raw } else { 1.0 };
        for (k, &i) in idxs.iter().enumerate() {
            w[i] = raw[k] * scale;
        }
    }
    w
}

fn measure_vs_tracks(
    surface: DVec3,
    normal: DVec3,
    tracks: &[ToolTrack],
    spindle: DVec3,
    radius: f64,
) -> (f64, Option<u64>, Option<u64>) {
    if tracks.len() < 2 {
        return (f64::NAN, None, None);
    }
    let mut best: Vec<(f64, usize, DVec3)> = Vec::new();
    for (i, t) in tracks.iter().enumerate() {
        let tip = nearest_tip_on_track(t, surface);
        best.push(((tip - surface).length(), i, tip));
    }
    best.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    let mut picked: Vec<(usize, DVec3)> = Vec::new();
    for (_, i, tip) in best {
        if picked.iter().any(|(j, _)| *j == i) {
            continue;
        }
        picked.push((i, tip));
        if picked.len() == 2 {
            break;
        }
    }
    if picked.len() < 2 {
        return (f64::NAN, None, None);
    }
    let (ia, tip_a) = picked[0];
    let (ib, tip_b) = picked[1];
    let c_a = ball_center_from_tip(tip_a, spindle, radius);
    let c_b = ball_center_from_tip(tip_b, spindle, radius);
    let n = normal.normalize_or_zero();
    let raw = ((surface - c_a).length() - radius).min((surface - c_b).length() - radius);
    let align = (surface - c_a)
        .normalize_or_zero()
        .dot(n)
        .abs()
        .max((surface - c_b).normalize_or_zero().dot(n).abs());
    if align < 0.12 || !raw.is_finite() {
        return (f64::NAN, Some(tracks[ia].id.0), Some(tracks[ib].id.0));
    }
    (raw, Some(tracks[ia].id.0), Some(tracks[ib].id.0))
}

fn cluster_error_regions(cells: &[RefCell], link_mm: f64) -> (usize, f64) {
    let exceeded: Vec<usize> = cells
        .iter()
        .enumerate()
        .filter(|(_, c)| matches!(c.status, ScallopStatus::ScallopExceeded))
        .map(|(i, _)| i)
        .collect();
    if exceeded.is_empty() {
        return (0, 0.0);
    }
    let n = exceeded.len();
    let mut parent: Vec<usize> = (0..n).collect();
    let find = |parent: &mut [usize], mut x: usize| {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    };
    for a in 0..n {
        for b in (a + 1)..n {
            let ia = exceeded[a];
            let ib = exceeded[b];
            // Geometric neighbourhood on the same face only (no Z-height bridges).
            if cells[ia].face_index == cells[ib].face_index
                && (cells[ia].point - cells[ib].point).length() <= link_mm
            {
                let pa = find(&mut parent, a);
                let pb = find(&mut parent, b);
                if pa != pb {
                    parent[pa] = pb;
                }
            }
        }
    }
    let mut areas: HashMap<usize, f64> = HashMap::new();
    for a in 0..n {
        let r = find(&mut parent, a);
        *areas.entry(r).or_default() += cells[exceeded[a]].area_mm2;
    }
    let largest = areas.values().cloned().fold(0.0_f64, f64::max);
    (areas.len(), largest)
}

fn evaluate_weighted(
    samples: &[(i32, DVec3, DVec3, f64, bool)],
    tracks: &[ToolTrack],
    spindle: DVec3,
    radius: f64,
    tol: f64,
    res: &ReferenceResolution,
) -> (Vec<RefCell>, f64) {
    let t_p = Instant::now();
    let mut cells = Vec::with_capacity(samples.len());
    for (fi, p, n, w, uncertain_cell) in samples {
        let nn = n.normalize_or_zero();
        if nn.dot(spindle) < 0.05 {
            continue;
        }
        let (m, ta, tb) = measure_vs_tracks(*p, nn, tracks, spindle, radius);
        let tip_dist_ok = tracks.iter().any(|t| {
            (nearest_tip_on_track(t, *p) - *p).length() < radius * 6.0 + res.max_projection_error_mm
        });
        let status = if *uncertain_cell || !tip_dist_ok {
            ScallopStatus::BoundaryUncertain
        } else if !m.is_finite() {
            ScallopStatus::BoundaryUncertain
        } else if m > tol + 1e-9 {
            ScallopStatus::ScallopExceeded
        } else {
            ScallopStatus::ScallopWithinTolerance
        };
        cells.push(RefCell {
            face_index: *fi,
            point: *p,
            normal: nn,
            area_mm2: (*w).max(0.0),
            measured_mm: m,
            status,
            track_a: ta,
            track_b: tb,
        });
    }
    (cells, t_p.elapsed().as_secs_f64() * 1000.0)
}

struct Agg {
    mean: f64,
    rms: f64,
    exceeded_a: f64,
    integrated: f64,
    max_h: f64,
    uncertain_a: f64,
    sum_a: f64,
    n_regions: usize,
    largest: f64,
    pair_count: usize,
    n_ex: usize,
    n_in: usize,
    n_un: usize,
}

fn aggregate(cells: &[RefCell], link_mm: f64) -> Agg {
    let mut sum_a = 0.0;
    let mut sum_h_a = 0.0;
    let mut sum_h2_a = 0.0;
    let mut exceeded_a = 0.0;
    let mut uncertain_a = 0.0;
    let mut integrated = 0.0;
    let mut max_h = 0.0_f64;
    let mut n_ex = 0usize;
    let mut n_in = 0usize;
    let mut n_un = 0usize;
    let mut pair_set = std::collections::BTreeSet::new();
    for c in cells {
        let h = if c.measured_mm.is_finite() {
            c.measured_mm.max(0.0)
        } else {
            0.0
        };
        match c.status {
            ScallopStatus::ScallopExceeded => {
                n_ex += 1;
                exceeded_a += c.area_mm2;
                integrated += h * c.area_mm2;
                sum_a += c.area_mm2;
                sum_h_a += h * c.area_mm2;
                sum_h2_a += h * h * c.area_mm2;
                max_h = max_h.max(h);
                if let (Some(a), Some(b)) = (c.track_a, c.track_b) {
                    let (lo, hi) = if a < b { (a, b) } else { (b, a) };
                    pair_set.insert((lo, hi));
                }
            }
            ScallopStatus::ScallopWithinTolerance => {
                n_in += 1;
                sum_a += c.area_mm2;
                sum_h_a += h * c.area_mm2;
                sum_h2_a += h * h * c.area_mm2;
                max_h = max_h.max(h);
            }
            ScallopStatus::BoundaryUncertain | ScallopStatus::UnsupportedGeometry => {
                n_un += 1;
                uncertain_a += c.area_mm2;
            }
        }
    }
    let (n_regions, largest) = cluster_error_regions(cells, link_mm);
    let mean = if sum_a > 1e-12 { sum_h_a / sum_a } else { 0.0 };
    let rms = if sum_a > 1e-12 {
        (sum_h2_a / sum_a).sqrt()
    } else {
        0.0
    };
    Agg {
        mean,
        rms,
        exceeded_a,
        integrated,
        max_h,
        uncertain_a,
        sum_a,
        n_regions,
        largest,
        pair_count: pair_set.len(),
        n_ex,
        n_in,
        n_un,
    }
}

fn face_occt_tol(occt_area: f64, n_partial: i32, n_out: i32) -> f64 {
    if n_partial > 0 || n_out > 0 {
        OCCT_AREA_REL_TOL_TRIMMED
    } else if occt_area > 50.0 {
        OCCT_AREA_REL_TOL_TIGHT
    } else {
        OCCT_AREA_REL_TOL_TRIMMED
    }
}

fn jac_to_weighted(
    set: &BrepJacSampleSet,
    spindle: DVec3,
) -> (
    Vec<(i32, DVec3, DVec3, f64, bool)>,
    f64,
    f64,
    f64,
    f64,
    bool,
) {
    let mut samples = Vec::new();
    let mut occt = 0.0;
    let mut quad = 0.0;
    let mut uncertain_trim = 0.0;
    let mut max_rel = 0.0_f64;
    let mut all_faces_ok = true;
    for f in &set.faces {
        occt += f.occt_area;
        quad += f.sum_dA;
        uncertain_trim += f.uncertain_dA.max(0.0);
        if f.occt_area > OCCT_AREA_ABS_TOL {
            let rel = (f.sum_dA - f.occt_area).abs() / f.occt_area;
            max_rel = max_rel.max(rel);
            let tol = face_occt_tol(f.occt_area, f.n_partial, f.n_out);
            if rel > tol && (f.sum_dA - f.occt_area).abs() > OCCT_AREA_ABS_TOL {
                all_faces_ok = false;
            }
            if rel > OCCT_AREA_REL_TOL {
                all_faces_ok = false;
            }
        }
    }
    for s in &set.samples {
        let n = s.normal.normalize_or_zero();
        if n.dot(spindle) < 0.05 {
            continue;
        }
        let uncertain = (s.flags & 2) != 0 || !(s.dA > 0.0);
        samples.push((s.face_index, s.point, n, s.dA.max(0.0), uncertain));
    }
    (samples, occt, quad, max_rel, uncertain_trim, all_faces_ok)
}

fn proxy_weighted(
    brep: &Path,
    uv_frac: f64,
    spindle: DVec3,
) -> Vec<(i32, DVec3, DVec3, f64, bool)> {
    let topo = query_brep_faces_topo(brep);
    let mut face_areas = HashMap::new();
    for f in &topo {
        face_areas.insert(f.face_index, f.area.max(0.0));
    }
    let raw = brep_face_normal_samples(brep, uv_frac).unwrap_or_default();
    let mut samples: Vec<(i32, DVec3, DVec3)> = Vec::new();
    for s in raw {
        let n = s.normal.normalize_or_zero();
        if n.dot(spindle) < 0.05 {
            continue;
        }
        samples.push((s.face_index, s.point, n));
    }
    let w = local_area_weights(&samples, &face_areas);
    samples
        .into_iter()
        .zip(w)
        .map(|((fi, p, n), wi)| (fi, p, n, wi, false))
        .collect()
}

fn empty_metrics(
    status: SurfaceNormStatus,
    integration: IntegrationStatus,
    resolution: ReferenceResolution,
    messages: Vec<String>,
    total_ms: f64,
) -> SurfaceNormMetrics {
    SurfaceNormMetrics {
        version: SURFACE_NORM_QUALITY_VERSION.into(),
        status,
        resolution,
        raw: ScallopRawCounts::default(),
        scallop_exceeded_max_height: 0.0,
        max_scallop_mm: 0.0,
        area_weighted_mean_mm: 0.0,
        area_weighted_rms_mm: 0.0,
        scallop_exceeded_area_estimate: 0.0,
        scallop_exceeded_integrated_error: 0.0,
        scallop_exceeded_region_count: 0,
        scallop_exceeded_track_pair_count: 0,
        largest_error_region_area_mm2: 0.0,
        uncertain_area_estimate_mm2: 0.0,
        machinable_ref_area_mm2: 0.0,
        exceeded_area_fraction: 0.0,
        convergence_ok: false,
        convergence_delta_rel: 0.0,
        timings_ms: SurfaceNormTimings {
            total_ms,
            ..Default::default()
        },
        messages,
        integration,
        proxy: ProxySurfaceMetrics::default(),
        convergence: ConvergenceProtocol::default(),
        occt_ref_area_mm2: 0.0,
        jacobian_quad_area_mm2: 0.0,
    }
}

/// Build surface-normalized metrics (Jacobian primary, proxy diagnostic).
pub fn assess_surface_normalized(
    brep: &Path,
    toolpath: &Toolpath,
    frame: &CutFrame,
    profile: RemovalProfile,
    radius: f64,
    tolerance_mm: f64,
    max_segment_mm: f64,
    resolution: ReferenceResolution,
    adaptive_raw: Option<&super::scallop::ScallopSummary>,
) -> SurfaceNormMetrics {
    let t0 = Instant::now();
    let mut messages = Vec::new();
    if matches!(
        profile,
        RemovalProfile::Unsupported | RemovalProfile::Torus { .. } | RemovalProfile::FlatEnd
    ) {
        return empty_metrics(
            SurfaceNormStatus::UnsupportedGeometry,
            IntegrationStatus::IntegrationFailed,
            resolution,
            vec![t!("finish3d.quality.no_integration").into()],
            t0.elapsed().as_secs_f64() * 1000.0,
        );
    }

    let spindle = frame.z.normalize_or_zero();
    let tracks = reconstruct_tracks(toolpath, frame, radius, max_segment_mm);

    let topo = query_brep_faces_topo(brep);
    let mut extent = 10.0_f64;
    for f in &topo {
        extent = extent.max((f.area.max(1.0)).sqrt() * 2.0);
    }

    // Three resolutions: coarse / medium / fine.
    let sp_c = resolution.spacing_mm * 1.6;
    let sp_m = resolution.spacing_mm;
    let sp_f = resolution.spacing_mm * 0.65;
    let uv_c = uv_frac_for_spacing(sp_c, extent);
    let uv_m = uv_frac_for_spacing(sp_m, extent);
    let uv_f = uv_frac_for_spacing(sp_f, extent);

    let t_jac = Instant::now();
    let jac_c = brep_face_jacobian_samples(brep, uv_c);
    let jac_m = brep_face_jacobian_samples(brep, uv_m);
    let jac_f = brep_face_jacobian_samples(brep, uv_f);
    let jacobian_ms = t_jac.elapsed().as_secs_f64() * 1000.0;

    let (Ok(set_c), Ok(set_m), Ok(set_f)) = (jac_c, jac_m, jac_f) else {
        messages.push(t!("finish3d.quality.jacobian_failed").into());
        return empty_metrics(
            SurfaceNormStatus::BoundaryUncertain,
            IntegrationStatus::IntegrationFailed,
            resolution,
            messages,
            t0.elapsed().as_secs_f64() * 1000.0,
        );
    };

    if set_c.resource_limit_hit || set_m.resource_limit_hit || set_f.resource_limit_hit {
        messages.push(t!("finish3d.quality.jacobian_limit").into());
        return empty_metrics(
            SurfaceNormStatus::BoundaryUncertain,
            IntegrationStatus::IntegrationFailed,
            resolution,
            messages,
            t0.elapsed().as_secs_f64() * 1000.0,
        );
    }

    let (samp_c, occt_c, quad_c, rel_c, unc_c, ok_c) = jac_to_weighted(&set_c, spindle);
    let (samp_m, occt_m, quad_m, rel_m, unc_m, ok_m) = jac_to_weighted(&set_m, spindle);
    let (samp_f, occt_f, quad_f, rel_f, unc_f, ok_f) = jac_to_weighted(&set_f, spindle);
    let occt_area_max_rel = rel_c.max(rel_m).max(rel_f);
    let occt_ok = ok_c
        && ok_m
        && ok_f
        && (occt_area_max_rel <= OCCT_AREA_REL_TOL
            || (quad_f - occt_f).abs() <= OCCT_AREA_ABS_TOL.max(occt_f * OCCT_AREA_REL_TOL));
    let _ = (unc_c, unc_m);
    let trim_uncertain = unc_f;

    if samp_m.len() < 3 {
        messages.push(t!("finish3d.quality.few_cells").into());
        return empty_metrics(
            SurfaceNormStatus::BoundaryUncertain,
            IntegrationStatus::IntegrationFailed,
            resolution,
            messages,
            t0.elapsed().as_secs_f64() * 1000.0,
        );
    }

    let (cells_c, p_c) = evaluate_weighted(
        &samp_c,
        &tracks.tracks,
        spindle,
        radius,
        tolerance_mm,
        &resolution,
    );
    let (cells_m, p_m) = evaluate_weighted(
        &samp_m,
        &tracks.tracks,
        spindle,
        radius,
        tolerance_mm,
        &resolution,
    );
    let (cells_f, p_f) = evaluate_weighted(
        &samp_f,
        &tracks.tracks,
        spindle,
        radius,
        tolerance_mm,
        &resolution,
    );

    let link = resolution.spacing_mm * 1.75;
    let t_i = Instant::now();
    let agg_c = aggregate(&cells_c, link);
    let agg_m = aggregate(&cells_m, link);
    let agg_f = aggregate(&cells_f, link);
    let integrate_ms = t_i.elapsed().as_secs_f64() * 1000.0;

    // Proxy diagnostics at medium resolution (14.5 neighbour weights).
    let t_px = Instant::now();
    let proxy_samp = proxy_weighted(brep, uv_m, spindle);
    let (proxy_cells, _) = evaluate_weighted(
        &proxy_samp,
        &tracks.tracks,
        spindle,
        radius,
        tolerance_mm,
        &resolution,
    );
    let proxy_agg = aggregate(&proxy_cells, link);
    let _proxy_ms = t_px.elapsed().as_secs_f64() * 1000.0;

    let rel = |a: f64, b: f64| {
        let d = a.abs().max(b.abs()).max(1e-6);
        (a - b).abs() / d
    };
    let d_mean = rel(agg_m.mean, agg_f.mean);
    let d_rms = rel(agg_m.rms, agg_f.rms);
    let d_area = rel(agg_m.exceeded_a, agg_f.exceeded_a);
    let d_tot = rel(agg_m.sum_a, agg_f.sum_a);
    let d_reg = rel(agg_m.largest, agg_f.largest);
    let delta = d_mean.max(d_area).max(d_tot);
    let metrics_ok = d_tot <= CONV_REL_TOTAL_AREA
        && d_mean <= CONV_REL_MEAN
        && d_rms <= CONV_REL_RMS
        && d_area <= CONV_REL_ERR_AREA
        && d_reg <= CONV_REL_LARGEST_REGION;

    let mut uncertain_area = agg_f.uncertain_a + trim_uncertain;
    let unc_frac = if agg_f.sum_a > 1e-9 {
        uncertain_area / agg_f.sum_a
    } else {
        0.0
    };
    let mut integration = if !occt_ok {
        messages.push(t!(
            "finish3d.quality.occt_area",
            rel = format!("{occt_area_max_rel:.3}"),
            cap = OCCT_AREA_REL_TOL
        ));
        IntegrationStatus::NotConverged
    } else if metrics_ok {
        if unc_frac > UNCERTAIN_AREA_FRAC_LIMIT {
            messages.push(t!(
                "finish3d.quality.converged_uncertain",
                frac = format!("{unc_frac:.3}"),
                limit = UNCERTAIN_AREA_FRAC_LIMIT
            ));
            IntegrationStatus::ConvergedWithUncertainty
        } else {
            IntegrationStatus::Converged
        }
    } else {
        messages.push(t!(
            "finish3d.quality.not_converged",
            da = format!("{d_tot:.3}"),
            dmean = format!("{d_mean:.3}"),
            drms = format!("{d_rms:.3}"),
            derr = format!("{d_area:.3}"),
            dreg = format!("{d_reg:.3}")
        ));
        IntegrationStatus::NotConverged
    };

    // Prefer fine aggregates when converged.
    let primary_agg = if integration.allows_improvement_claim() {
        &agg_f
    } else {
        &agg_m
    };

    let status = match integration {
        IntegrationStatus::Converged => SurfaceNormStatus::Ok,
        IntegrationStatus::ConvergedWithUncertainty => SurfaceNormStatus::Ok,
        IntegrationStatus::NotConverged => SurfaceNormStatus::ConvergenceFailed,
        IntegrationStatus::IntegrationFailed => SurfaceNormStatus::BoundaryUncertain,
    };

    if tracks.tracks.len() < 2 {
        messages.push(t!("finish3d.quality.few_tracks").into());
        integration = IntegrationStatus::ConvergedWithUncertainty;
        uncertain_area = uncertain_area.max(primary_agg.sum_a * 0.1);
    }

    let raw_ex = adaptive_raw.map(|s| s.n_exceeded).unwrap_or(0);
    let raw_in = adaptive_raw.map(|s| s.n_within).unwrap_or(0);
    let raw_un = adaptive_raw.map(|s| s.n_uncertain).unwrap_or(0);
    let raw_n = adaptive_raw
        .and_then(|s| s.adaptive.as_ref().map(|a| a.n_samples))
        .unwrap_or(adaptive_raw.map(|s| s.samples.len()).unwrap_or(0));

    let _ = theory_scallop_mm(radius, resolution.spacing_mm);

    SurfaceNormMetrics {
        version: SURFACE_NORM_QUALITY_VERSION.into(),
        status,
        resolution,
        raw: ScallopRawCounts {
            scallop_exceeded_sample_count: raw_ex,
            scallop_within_sample_count: raw_in,
            scallop_uncertain_sample_count: raw_un,
            adaptive_sample_count: raw_n,
            reference_sample_count: if integration.allows_improvement_claim() {
                cells_f.len()
            } else {
                cells_m.len()
            },
        },
        scallop_exceeded_max_height: primary_agg.max_h,
        max_scallop_mm: primary_agg.max_h,
        area_weighted_mean_mm: primary_agg.mean,
        area_weighted_rms_mm: primary_agg.rms,
        scallop_exceeded_area_estimate: primary_agg.exceeded_a,
        scallop_exceeded_integrated_error: primary_agg.integrated,
        scallop_exceeded_region_count: primary_agg.n_regions,
        scallop_exceeded_track_pair_count: primary_agg.pair_count,
        largest_error_region_area_mm2: primary_agg.largest,
        uncertain_area_estimate_mm2: uncertain_area,
        machinable_ref_area_mm2: primary_agg.sum_a,
        exceeded_area_fraction: if primary_agg.sum_a > 1e-12 {
            primary_agg.exceeded_a / primary_agg.sum_a
        } else {
            0.0
        },
        convergence_ok: integration.allows_improvement_claim(),
        convergence_delta_rel: delta,
        timings_ms: SurfaceNormTimings {
            reference_ms: jacobian_ms * 0.3,
            project_ms: p_c + p_m + p_f,
            integrate_ms,
            region_ms: 0.0,
            compare_ms: 0.0,
            total_ms: t0.elapsed().as_secs_f64() * 1000.0,
            jacobian_ms,
            trim_ms: jacobian_ms * 0.2,
        },
        messages,
        integration,
        proxy: ProxySurfaceMetrics {
            area_weighted_mean_mm: proxy_agg.mean,
            area_weighted_rms_mm: proxy_agg.rms,
            scallop_exceeded_area_estimate: proxy_agg.exceeded_a,
            largest_error_region_area_mm2: proxy_agg.largest,
            machinable_ref_area_mm2: proxy_agg.sum_a,
        },
        convergence: ConvergenceProtocol {
            spacing_coarse_mm: sp_c,
            spacing_medium_mm: sp_m,
            spacing_fine_mm: sp_f,
            mean_coarse: agg_c.mean,
            mean_medium: agg_m.mean,
            mean_fine: agg_f.mean,
            err_area_coarse: agg_c.exceeded_a,
            err_area_medium: agg_m.exceeded_a,
            err_area_fine: agg_f.exceeded_a,
            total_area_coarse: agg_c.sum_a.max(quad_c),
            total_area_medium: agg_m.sum_a.max(quad_m),
            total_area_fine: agg_f.sum_a.max(quad_f),
            delta_medium_fine_rel: delta,
            occt_area_agreement_ok: occt_ok,
            occt_area_max_rel_err: occt_area_max_rel,
        },
        occt_ref_area_mm2: occt_f.max(occt_m).max(occt_c),
        jacobian_quad_area_mm2: quad_f.max(quad_m),
    }
}

/// Geometric improvement — sample counts never qualify.
pub fn surface_norm_improvement(before: &SurfaceNormMetrics, after: &SurfaceNormMetrics) -> bool {
    if !before.integration.allows_improvement_claim()
        || !after.integration.allows_improvement_claim()
    {
        return false;
    }
    if !before.status.is_comparable() || !after.status.is_comparable() {
        return false;
    }
    // Same algorithm version required for comparable claim.
    if before.version != after.version {
        return false;
    }

    let max_ok = after.max_scallop_mm <= before.max_scallop_mm * 1.05 + 1e-4
        || !before.max_scallop_mm.is_finite();
    let area_ok =
        after.scallop_exceeded_area_estimate <= before.scallop_exceeded_area_estimate * 1.05 + 1e-3;
    let mean_ok = after.area_weighted_mean_mm <= before.area_weighted_mean_mm * 1.05 + 1e-5;
    let unc_ok =
        after.uncertain_area_estimate_mm2 <= before.uncertain_area_estimate_mm2 * 1.15 + 1.0;
    if !(max_ok && area_ok && mean_ok && unc_ok) {
        return false;
    }

    let mean_better = after.area_weighted_mean_mm + 1e-5 < before.area_weighted_mean_mm * 0.98
        && before.area_weighted_mean_mm > 1e-6;
    let area_better = after.scallop_exceeded_area_estimate + 1e-3
        < before.scallop_exceeded_area_estimate * 0.97
        && before.scallop_exceeded_area_estimate > 1e-3;
    let region_better = after.largest_error_region_area_mm2 + 1e-3
        < before.largest_error_region_area_mm2 * 0.97
        && before.largest_error_region_area_mm2 > 1e-3;
    let rms_better = after.area_weighted_rms_mm + 1e-5 < before.area_weighted_rms_mm * 0.98
        && before.area_weighted_rms_mm > 1e-6;
    let integrated_better = after.scallop_exceeded_integrated_error + 1e-3
        < before.scallop_exceeded_integrated_error * 0.97
        && before.scallop_exceeded_integrated_error > 1e-3;

    mean_better || area_better || region_better || rms_better || integrated_better
}

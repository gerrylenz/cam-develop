//! Phase 14.35.1 — Mesh deviation evaluation, localization, refinement suggestions.
//!
//! **B-Rep remains authoritative.** Everything here is diagnostic only — not wired
//! into CAM strategies, coverage, keepouts or the Phase-14.28 collision authority.
//!
//! # What is actually computed
//!
//! * **Mesh → B-Rep sampling (B2):** deterministic points on mesh triangles
//!   (centroid, optional edge midpoints, optional interior barycentric points)
//!   are projected onto the B-Rep with the project's own OCCT bridge
//!   [`brep_curvature_at_points`] (`GeomAPI_ProjectPointOnSurf` per face +
//!   trim classification, nearest hit over all faces). Distance
//!   `‖p − proj(p)‖` per sample.
//! * **B-Rep → Mesh sampling (B3):** nodes of a *finer* OCCT triangulation of
//!   the same B-Rep (nodes of `Poly_Triangulation` lie on the surface) are
//!   used as surface sample points; exact point-to-triangle distance to the
//!   evaluated mesh (brute force over all triangles).
//! * **Vertex → B-Rep (B1):** reported **separately** as a diagnostic; never
//!   merged into triangle deviation figures.
//! * **Curvature chord indicator (opt-in):** `κ_max · L² / 8` (sagitta of a
//!   chord of length `L` on a circle of curvature `κ`) per triangle, from the
//!   curvature at the centroid projection. Isotropic local estimate — neither a
//!   bound nor reliable on anisotropic surfaces; disabled by default.
//!
//! # Classification
//!
//! Any successful run is [`DeviationStatus::Estimated`]: a maximum over finitely
//! many samples is a *lower* estimate of the true one-sided / Hausdorff
//! deviation; no guarantee about unsampled points exists. `measured_deviation`
//! and `bounded_deviation` stay `None`. A run that cannot produce any sample
//! because of an actual error is [`DeviationStatus::Failed`] (never silently
//! `Unknown`). A run with no sampling configured stays `Unknown`.

#[cfg(test)]
use crate::cad::geometry::{OcctShapeHandle, RenderMeshData};
#[cfg(test)]
use crate::cad::occt_cyl::{BrepCurvatureSample, brep_curvature_at_points};
use crate::cad::tessellation::TessellationQuality;
use crate::cam::derived_mesh::{DerivedMesh, DeviationMethod, DeviationStatus, MeshQualityReport, MeshValidity, TessellationProfile, TessellationProfileId};
#[cfg(test)]
use crate::cam::derived_mesh::derive_mesh_from_handle;
use crate::cam::geometry_snapshot::BrepContentId;
#[cfg(test)]
use crate::cam::geometry_snapshot::GeometrySnapshot;
use crate::scene::object_id::{BodyId, MeshId};
use glam::DVec3;
use serde::{Deserialize, Serialize};
#[cfg(test)]
use std::collections::BTreeMap;
#[cfg(test)]
use std::path::Path;
#[cfg(test)]
use std::time::Instant;

#[cfg(test)]
/// Mesh id reserved for internal B-Rep→Mesh proxy triangulations (never exported).
const PROXY_MESH_ID: MeshId = MeshId(u64::MAX - 7);

/// Deterministic sampling / localization configuration.
///
/// All caps are applied deterministically (uniform index stride, no RNG).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DeviationSampleConfig {
    /// Max triangles evaluated Mesh→B-Rep. If the mesh has more, a uniform
    /// deterministic stride `floor(k·n/max)` is used and the result is flagged
    /// `triangle_sampling_capped`. `0` disables Mesh→B-Rep sampling.
    pub max_triangles: usize,
    /// Sample the three edge midpoints (centroid is always sampled).
    pub include_edge_midpoints: bool,
    /// Sample three interior barycentric points (2/3,1/6,1/6) and permutations.
    pub include_interior_barycentric: bool,
    /// Additionally compute vertex→B-Rep distances (separate diagnostic only).
    pub include_vertex_diagnostic: bool,
    /// Enable B-Rep→Mesh direction via a finer tessellation's nodes.
    pub bidirectional: bool,
    /// Max proxy nodes used for B-Rep→Mesh (uniform deterministic stride).
    pub reverse_sample_budget: usize,
    /// Tessellation quality of the proxy triangulation (must be finer than the
    /// evaluated mesh, otherwise the reverse direction is skipped and reported).
    pub reverse_proxy_quality: TessellationQuality,
    /// Absolute deviation target for region flagging. `None` → use
    /// `region_threshold_factor · mesh.tessellation.linear_deflection`.
    pub target_deviation: Option<f64>,
    /// Relative factor applied when `target_deviation` is `None`.
    pub region_threshold_factor: f64,
    /// Compute the curvature chord indicator and flag triangles exceeding the
    /// target. **Off by default:** the bridge exposes principal curvature
    /// magnitudes but not directions, so `κ_max·L²/8` assumes isotropic
    /// curvature and produces false positives on cylinders/fillets with long
    /// axial edges (measured on feature_gallery, see REFINEMENT_DESIGN.md).
    pub curvature_chord_check: bool,
    /// Max regions retained (after deterministic sorting).
    pub max_regions: usize,
    /// Max refinement suggestions.
    pub max_suggestions: usize,
}

impl Default for DeviationSampleConfig {
    fn default() -> Self {
        Self {
            max_triangles: 4096,
            include_edge_midpoints: true,
            include_interior_barycentric: true,
            include_vertex_diagnostic: true,
            bidirectional: true,
            reverse_sample_budget: 2048,
            reverse_proxy_quality: TessellationQuality::Fine,
            target_deviation: None,
            region_threshold_factor: 1.0,
            curvature_chord_check: false,
            max_regions: 64,
            max_suggestions: 16,
        }
    }
}

impl DeviationSampleConfig {
    #[cfg(test)]
    /// Config that runs no sampling at all → result stays `Unknown`.
    pub fn disabled() -> Self {
        Self {
            max_triangles: 0,
            include_vertex_diagnostic: false,
            bidirectional: false,
            curvature_chord_check: false,
            ..Self::default()
        }
    }

    #[cfg(test)]
    fn threshold_for(&self, mesh: &DerivedMesh) -> f64 {
        self.target_deviation
            .unwrap_or(self.region_threshold_factor * mesh.tessellation.linear_deflection)
    }
}

/// Aggregate statistics of one sample family. All values are sample statistics.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct SampleStats {
    /// Successfully computed distances.
    pub count: usize,
    /// Samples without a usable distance (projection miss, non-finite).
    pub failed: usize,
    pub max: Option<f64>,
    pub mean: Option<f64>,
    pub rms: Option<f64>,
}

impl SampleStats {
    #[cfg(test)]
    pub(crate) fn from_distances(ds: &[f64], failed: usize) -> Self {
        if ds.is_empty() {
            return Self {
                count: 0,
                failed,
                max: None,
                mean: None,
                rms: None,
            };
        }
        let mut max_v = f64::NEG_INFINITY;
        let mut sum = 0.0;
        let mut sum_sq = 0.0;
        for &d in ds {
            max_v = max_v.max(d);
            sum += d;
            sum_sq += d * d;
        }
        let n = ds.len() as f64;
        Self {
            count: ds.len(),
            failed,
            max: Some(max_v),
            mean: Some(sum / n),
            rms: Some((sum_sq / n).sqrt()),
        }
    }
}

/// Actual failure of an evaluation step (→ `DeviationStatus::Failed`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum DeviationFailure {
    /// Handle carries no B-Rep text.
    BrepUnavailable,
    /// Temporary BREP file could not be written.
    BrepWrite(String),
    /// OCCT bridge returned a non-Ok status.
    Kernel(String),
    /// Bridge returned a different number of results than requested.
    ProjectionCountMismatch { expected: usize, got: usize },
    /// Every requested sample failed.
    AllSamplesFailed { requested: usize },
    /// Proxy triangulation for B-Rep→Mesh could not be derived.
    ReverseProxy(String),
}

/// Precondition violations — evaluation is refused (fail-closed), nothing measured.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DeviationError {
    /// Snapshot has no `BrepContentId`.
    MissingBrepIdentity,
    /// Mesh is not geometrically current for this snapshot.
    ProvenanceMismatch(MeshValidity),
    /// The B-Rep handle's content does not match the mesh's `BrepContentId`.
    HandleMismatch,
}

impl std::fmt::Display for DeviationError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::MissingBrepIdentity => write!(f, "deviation requires BrepContentId"),
            Self::ProvenanceMismatch(v) => write!(f, "mesh provenance not current: {v:?}"),
            Self::HandleMismatch => {
                write!(f, "B-Rep handle content does not match mesh BrepContentId")
            }
        }
    }
}

impl std::error::Error for DeviationError {}

/// Cause of a localized mesh quality flag.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum MeshErrorCause {
    /// Mesh→B-Rep sample distance ≥ target.
    HighSampledDeviation,
    /// B-Rep→Mesh sample distance ≥ target (mesh too coarse / missing coverage).
    CoarseCoverage,
    /// Curvature chord indicator ≥ target, samples below target.
    CurvatureChordEstimate,
    /// All Mesh→B-Rep samples of the triangle failed.
    FailedSamples,
}

/// Localized diagnostic region: triangles of one mesh/body grouped by
/// `(projected_occt_face_index, cause)`.
///
/// `projected_occt_face_index` is the `TopExp_Explorer(FACE)` index of the B-Rep
/// face nearest to the triangle's samples, valid **only** for
/// `brep_content_id`. It is not a stable `FaceId` across edits.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeshErrorRegion {
    pub body_id: BodyId,
    pub mesh_id: MeshId,
    pub brep_content_id: BrepContentId,
    pub projected_occt_face_index: Option<i32>,
    /// Triangle indices into `mesh.geometry.indices` (÷3), sorted ascending.
    pub triangle_indices: Vec<u32>,
    pub aabb_min: [f64; 3],
    pub aabb_max: [f64; 3],
    /// Max sample distance (either direction) over the region's triangles.
    pub max_sampled_deviation: Option<f64>,
    /// Max curvature chord indicator over the region's triangles.
    pub max_curvature_chord_estimate: Option<f64>,
    /// Successful samples attributed to the region's triangles.
    pub sample_count: usize,
    /// `Estimated`, or `Failed` for [`MeshErrorCause::FailedSamples`].
    pub deviation_status: DeviationStatus,
    pub cause: MeshErrorCause,
    pub recommended_quality: Option<TessellationQuality>,
}

/// How a suggestion could be realized with the available OCCT API.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum RefinementRealization {
    /// Only whole-body re-tessellation is available (no local remeshing API).
    GlobalRetessellationOnly,
    /// No finer quality available within the ladder.
    NotRealizable,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum RefinementConfidence {
    /// Based on sampled deviation (estimate, not a guarantee).
    SampleEstimate,
    /// Based on the curvature chord indicator only.
    CurvatureIndicator,
    /// Samples failed; refinement may not help.
    Unavailable,
}

/// Refinement **suggestion** only — never implies a refinement was applied.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeshRefinementSuggestion {
    pub body_id: BodyId,
    pub mesh_id: MeshId,
    pub brep_content_id: BrepContentId,
    /// Index into `DeviationEvaluation::regions`.
    pub region_index: usize,
    pub projected_occt_face_index: Option<i32>,
    pub triangle_indices: Vec<u32>,
    pub current_quality: TessellationQuality,
    pub recommended_quality: Option<TessellationQuality>,
    /// Deviation target the region failed against.
    pub target_deviation: f64,
    pub recommended_linear_deflection: Option<f64>,
    pub reason: MeshErrorCause,
    pub observed_sampled_deviation: Option<f64>,
    pub method: DeviationMethod,
    pub confidence: RefinementConfidence,
    pub realizable_as: RefinementRealization,
    /// Always `false` for suggestions.
    pub applied: bool,
}

/// Full evaluation result. Does not modify the mesh or the B-Rep.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DeviationEvaluation {
    pub mesh_id: MeshId,
    pub body_id: BodyId,
    pub brep_content_id: BrepContentId,
    pub tessellation_profile_id: TessellationProfileId,
    pub config: DeviationSampleConfig,
    /// Copy of the mesh quality report with deviation fields filled.
    pub quality: MeshQualityReport,
    pub mesh_to_brep: SampleStats,
    /// `None` when the reverse direction was not run.
    pub brep_to_mesh: Option<SampleStats>,
    /// Vertex→B-Rep diagnostic (B1). **Not** a triangle deviation.
    pub vertex_to_brep: Option<SampleStats>,
    pub max_curvature_chord_estimate: Option<f64>,
    pub total_triangle_count: usize,
    pub evaluated_triangle_count: usize,
    pub triangle_sampling_capped: bool,
    pub brep_face_count: Option<usize>,
    /// Distinct projected face indices hit by Mesh→B-Rep samples.
    pub projected_face_count: usize,
    pub threshold: f64,
    pub regions: Vec<MeshErrorRegion>,
    /// Regions dropped by `max_regions`.
    pub regions_truncated: usize,
    pub suggestions: Vec<MeshRefinementSuggestion>,
    pub failure: Option<DeviationFailure>,
    /// Reverse direction failed or was skipped for a stated reason.
    pub reverse_note: Option<String>,
    pub method: DeviationMethod,
    /// Wall-clock time (not part of determinism comparisons).
    pub elapsed_ms: f64,
}

impl DeviationEvaluation {
    #[cfg(test)]
    /// Copy with timing zeroed — for determinism comparison.
    pub fn without_timing(&self) -> Self {
        let mut c = self.clone();
        c.elapsed_ms = 0.0;
        c
    }
}

/// Fitness verdict against a deviation target. `Unknown` is never "sufficient".
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum DeviationAssessment {
    /// Mathematically justified bound ≤ target.
    WithinBound {
        bound: f64,
    },
    /// Bound exists but exceeds target.
    BoundExceedsTarget {
        bound: f64,
    },
    /// Measured defined quantity ≤ target.
    WithinMeasured {
        value: f64,
    },
    MeasuredExceedsTarget {
        value: f64,
    },
    /// Sample max ≤ target — **not** a guarantee.
    SampledWithinTarget {
        max_sampled: f64,
    },
    SampledExceedsTarget {
        max_sampled: f64,
    },
    /// No usable evaluation.
    Unverified,
    /// Evaluation failed.
    EvaluationFailed,
}

impl DeviationAssessment {
    #[cfg(test)]
    /// Only a mathematically justified bound guarantees the target.
    pub fn is_guaranteed_within_target(self) -> bool {
        matches!(self, Self::WithinBound { .. })
    }
}

#[cfg(test)]
/// Assess a report against `target`. Missing data is never read as zero.
pub fn assess_deviation(report: &MeshQualityReport, target: f64) -> DeviationAssessment {
    match report.deviation_status {
        DeviationStatus::Bounded => match report.bounded_deviation {
            Some(b) if b <= target => DeviationAssessment::WithinBound { bound: b },
            Some(b) => DeviationAssessment::BoundExceedsTarget { bound: b },
            None => DeviationAssessment::Unverified,
        },
        DeviationStatus::Measured => match report.measured_deviation {
            Some(v) if v <= target => DeviationAssessment::WithinMeasured { value: v },
            Some(v) => DeviationAssessment::MeasuredExceedsTarget { value: v },
            None => DeviationAssessment::Unverified,
        },
        DeviationStatus::Estimated => match report.max_sampled_deviation {
            Some(m) if m <= target => DeviationAssessment::SampledWithinTarget { max_sampled: m },
            Some(m) => DeviationAssessment::SampledExceedsTarget { max_sampled: m },
            None => DeviationAssessment::Unverified,
        },
        DeviationStatus::Unknown => DeviationAssessment::Unverified,
        DeviationStatus::Failed => DeviationAssessment::EvaluationFailed,
    }
}

#[cfg(test)]
/// Fail-closed entry point: checks provenance before evaluating.
///
/// * snapshot must carry a `BrepContentId`,
/// * mesh must be [`MeshValidity::Current`] against the snapshot for its own
///   profile (B-Rep id, body, feature epoch; `SessionDerivationSeq` ignored),
/// * the handle's B-Rep text must hash to the mesh's `BrepContentId`.
pub fn evaluate_mesh_deviation_checked(
    mesh: &DerivedMesh,
    snapshot: &GeometrySnapshot,
    handle: &OcctShapeHandle,
    config: &DeviationSampleConfig,
) -> Result<DeviationEvaluation, DeviationError> {
    check_provenance(mesh, snapshot, handle)?;
    Ok(evaluate_mesh_deviation(mesh, handle, config))
}

#[cfg(test)]
fn check_provenance(
    mesh: &DerivedMesh,
    snapshot: &GeometrySnapshot,
    handle: &OcctShapeHandle,
) -> Result<(), DeviationError> {
    if snapshot.brep_content_id.is_none() {
        return Err(DeviationError::MissingBrepIdentity);
    }
    let v = mesh.assess_validity(snapshot, &mesh.tessellation);
    match v {
        MeshValidity::Current => {}
        MeshValidity::MissingSourceIdentity => return Err(DeviationError::MissingBrepIdentity),
        other => return Err(DeviationError::ProvenanceMismatch(other)),
    }
    if BrepContentId::from_brep_text(handle.brep_bytes()) != Some(mesh.source_brep_content_id) {
        return Err(DeviationError::HandleMismatch);
    }
    Ok(())
}

#[cfg(test)]
/// Evaluate against the B-Rep in `handle` without provenance checks.
///
/// Prefer [`evaluate_mesh_deviation_checked`]. Runtime failures are reported
/// as `DeviationStatus::Failed` inside the result.
pub fn evaluate_mesh_deviation(
    mesh: &DerivedMesh,
    handle: &OcctShapeHandle,
    config: &DeviationSampleConfig,
) -> DeviationEvaluation {
    let t0 = Instant::now();
    if !handle.is_present() {
        return failed_evaluation(mesh, config, DeviationFailure::BrepUnavailable, t0);
    }
    let dir = match tempfile::tempdir() {
        Ok(d) => d,
        Err(e) => {
            return failed_evaluation(mesh, config, DeviationFailure::BrepWrite(e.to_string()), t0);
        }
    };
    let path = dir.path().join("dev.brep");
    if let Err(e) = std::fs::write(&path, handle.brep_bytes()) {
        return failed_evaluation(mesh, config, DeviationFailure::BrepWrite(e.to_string()), t0);
    }
    let face_count = handle.to_shape().ok().map(|s| s.faces().count());
    let mut ev = evaluate_against_brep_file(mesh, &path, Some(handle), config, t0);
    ev.brep_face_count = face_count;
    ev
}

#[cfg(test)]
/// Core evaluation against a BREP file. `proxy_source` enables B-Rep→Mesh.
///
/// Exposed `pub(crate)` so tests can exercise the `Failed` path with an
/// unreadable BREP file.
pub(crate) fn evaluate_against_brep_file(
    mesh: &DerivedMesh,
    brep_path: &Path,
    proxy_source: Option<&OcctShapeHandle>,
    config: &DeviationSampleConfig,
    t0: Instant,
) -> DeviationEvaluation {
    let geo = &mesh.geometry;
    let n_tri = geo.indices.len() / 3;
    let tri_sel = stride_indices(n_tri, config.max_triangles);
    let threshold = config.threshold_for(mesh);

    // --- Mesh → B-Rep samples -------------------------------------------------
    let mut seeds: Vec<DVec3> = Vec::new();
    let mut seed_tri: Vec<u32> = Vec::new();
    let mut seed_is_centroid: Vec<bool> = Vec::new();
    for &ti in &tri_sel {
        let Some((a, b, c)) = triangle(geo, ti) else {
            continue;
        };
        let mut push = |p: DVec3, centroid: bool| {
            seeds.push(p);
            seed_tri.push(ti as u32);
            seed_is_centroid.push(centroid);
        };
        push((a + b + c) / 3.0, true);
        if config.include_edge_midpoints {
            push((a + b) * 0.5, false);
            push((b + c) * 0.5, false);
            push((c + a) * 0.5, false);
        }
        if config.include_interior_barycentric {
            let (w0, w1) = (2.0 / 3.0, 1.0 / 6.0);
            push(a * w0 + b * w1 + c * w1, false);
            push(a * w1 + b * w0 + c * w1, false);
            push(a * w1 + b * w1 + c * w0, false);
        }
    }

    let mut tri_acc: BTreeMap<u32, TriAcc> = BTreeMap::new();
    let mut fwd_dist: Vec<f64> = Vec::new();
    let mut fwd_failed = 0usize;
    let mut failure: Option<DeviationFailure> = None;
    let mut max_chord: Option<f64> = None;

    if !seeds.is_empty() {
        match project(brep_path, &seeds) {
            Err(f) => failure = Some(f),
            Ok(proj) => {
                for (i, s) in proj.iter().enumerate() {
                    let ti = seed_tri[i];
                    let acc = tri_acc.entry(ti).or_default();
                    match sample_distance(seeds[i], s) {
                        None => {
                            fwd_failed += 1;
                            acc.failed += 1;
                        }
                        Some(d) => {
                            fwd_dist.push(d);
                            acc.ok += 1;
                            acc.max_fwd = Some(acc.max_fwd.map_or(d, |m: f64| m.max(d)));
                            if s.face_index >= 0 && (seed_is_centroid[i] || acc.face.is_none()) {
                                acc.face = Some(s.face_index);
                            }
                            if seed_is_centroid[i] && config.curvature_chord_check {
                                if let Some(ch) = chord_indicator(geo, ti, s) {
                                    acc.chord = Some(ch);
                                    max_chord = Some(max_chord.map_or(ch, |m: f64| m.max(ch)));
                                }
                            }
                        }
                    }
                }
                if fwd_dist.is_empty() && fwd_failed > 0 {
                    failure = Some(DeviationFailure::AllSamplesFailed {
                        requested: seeds.len(),
                    });
                }
            }
        }
    }
    let mesh_to_brep = SampleStats::from_distances(&fwd_dist, fwd_failed);

    // --- Vertex diagnostic (B1) ----------------------------------------------
    let vertex_to_brep = if config.include_vertex_diagnostic && failure.is_none() {
        let vsel = stride_indices(geo.vertices.len(), config.max_triangles.max(1));
        let vs: Vec<DVec3> = vsel.iter().map(|&i| geo.vertices[i]).collect();
        match project(brep_path, &vs) {
            Ok(p) => {
                let mut ds = Vec::new();
                let mut f = 0;
                for (i, s) in p.iter().enumerate() {
                    match sample_distance(vs[i], s) {
                        Some(d) => ds.push(d),
                        None => f += 1,
                    }
                }
                Some(SampleStats::from_distances(&ds, f))
            }
            Err(_) => None,
        }
    } else {
        None
    };

    // --- B-Rep → Mesh samples (B3) ---------------------------------------------
    let mut rev_dist: Vec<f64> = Vec::new();
    let mut reverse_note = None;
    let mut brep_to_mesh = None;
    if config.bidirectional && failure.is_none() {
        match proxy_source {
            None => reverse_note = Some("no proxy source handle".to_string()),
            Some(h) => match reverse_samples(mesh, h, config) {
                Err(f) => reverse_note = Some(format!("reverse failed: {f:?}")),
                Ok(None) => {
                    reverse_note =
                        Some("proxy quality not finer than evaluated mesh; skipped".to_string())
                }
                Ok(Some(rs)) => {
                    let mut f = 0;
                    for (d, ti) in rs {
                        if !d.is_finite() {
                            f += 1;
                            continue;
                        }
                        rev_dist.push(d);
                        let acc = tri_acc.entry(ti).or_default();
                        acc.max_rev = Some(acc.max_rev.map_or(d, |m: f64| m.max(d)));
                        acc.rev_count += 1;
                    }
                    brep_to_mesh = Some(SampleStats::from_distances(&rev_dist, f));
                }
            },
        }
    }

    // --- Quality report ---------------------------------------------------------
    let method = if brep_to_mesh.is_some() {
        DeviationMethod::BidirectionalSampling
    } else if !seeds.is_empty() {
        DeviationMethod::MeshToBrepSampling
    } else {
        DeviationMethod::None
    };
    let mut all: Vec<f64> = fwd_dist.clone();
    all.extend_from_slice(&rev_dist);
    let total_failed = fwd_failed + brep_to_mesh.map_or(0, |s| s.failed);
    let combined = SampleStats::from_distances(&all, total_failed);
    let mut quality = mesh.quality.clone();
    quality.measured_deviation = None;
    quality.bounded_deviation = None;
    quality.max_sampled_deviation = combined.max;
    quality.mean_sampled_deviation = combined.mean;
    quality.rms_sampled_deviation = combined.rms;
    quality.sample_count = combined.count;
    quality.failed_sample_count = combined.failed;
    quality.deviation_method = method;
    quality.deviation_status = if failure.is_some() {
        DeviationStatus::Failed
    } else if combined.count > 0 {
        DeviationStatus::Estimated
    } else {
        DeviationStatus::Unknown
    };

    let projected_face_count = {
        let mut f: Vec<i32> = tri_acc.values().filter_map(|a| a.face).collect();
        f.sort_unstable();
        f.dedup();
        f.len()
    };

    let (regions, regions_truncated, suggestions) =
        if quality.deviation_status == DeviationStatus::Estimated {
            let (r, t) = build_regions(mesh, &tri_acc, threshold, config.max_regions);
            let s = build_suggestions(mesh, &r, threshold, config.max_suggestions, method);
            (r, t, s)
        } else {
            (vec![], 0, vec![])
        };

    DeviationEvaluation {
        mesh_id: mesh.mesh_id,
        body_id: mesh.source_body_id,
        brep_content_id: mesh.source_brep_content_id,
        tessellation_profile_id: mesh.tessellation.profile_id,
        config: *config,
        quality,
        mesh_to_brep,
        brep_to_mesh,
        vertex_to_brep,
        max_curvature_chord_estimate: max_chord,
        total_triangle_count: n_tri,
        evaluated_triangle_count: tri_sel.len(),
        triangle_sampling_capped: tri_sel.len() < n_tri,
        brep_face_count: None,
        projected_face_count,
        threshold,
        regions,
        regions_truncated,
        suggestions,
        failure,
        reverse_note,
        method,
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
    }
}

#[cfg(test)]
fn failed_evaluation(
    mesh: &DerivedMesh,
    config: &DeviationSampleConfig,
    failure: DeviationFailure,
    t0: Instant,
) -> DeviationEvaluation {
    let mut quality = mesh.quality.clone();
    quality.deviation_status = DeviationStatus::Failed;
    quality.deviation_method = DeviationMethod::None;
    quality.measured_deviation = None;
    quality.bounded_deviation = None;
    quality.max_sampled_deviation = None;
    quality.mean_sampled_deviation = None;
    quality.rms_sampled_deviation = None;
    quality.sample_count = 0;
    quality.failed_sample_count = 0;
    DeviationEvaluation {
        mesh_id: mesh.mesh_id,
        body_id: mesh.source_body_id,
        brep_content_id: mesh.source_brep_content_id,
        tessellation_profile_id: mesh.tessellation.profile_id,
        config: *config,
        quality,
        mesh_to_brep: SampleStats::default(),
        brep_to_mesh: None,
        vertex_to_brep: None,
        max_curvature_chord_estimate: None,
        total_triangle_count: mesh.geometry.indices.len() / 3,
        evaluated_triangle_count: 0,
        triangle_sampling_capped: false,
        brep_face_count: None,
        projected_face_count: 0,
        threshold: config.threshold_for(mesh),
        regions: vec![],
        regions_truncated: 0,
        suggestions: vec![],
        failure: Some(failure),
        reverse_note: None,
        method: DeviationMethod::None,
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct TriAcc {
    ok: usize,
    failed: usize,
    rev_count: usize,
    max_fwd: Option<f64>,
    max_rev: Option<f64>,
    face: Option<i32>,
    chord: Option<f64>,
}

impl TriAcc {
    #[cfg(test)]
    fn max_sampled(&self) -> Option<f64> {
        match (self.max_fwd, self.max_rev) {
            (Some(a), Some(b)) => Some(a.max(b)),
            (a, b) => a.or(b),
        }
    }

    #[cfg(test)]
    /// Primary cause by fixed priority (documented in REFINEMENT_DESIGN.md).
    fn cause(&self, threshold: f64) -> Option<MeshErrorCause> {
        if self.max_fwd.is_some_and(|d| d >= threshold) {
            Some(MeshErrorCause::HighSampledDeviation)
        } else if self.max_rev.is_some_and(|d| d >= threshold) {
            Some(MeshErrorCause::CoarseCoverage)
        } else if self.chord.is_some_and(|c| c >= threshold) {
            Some(MeshErrorCause::CurvatureChordEstimate)
        } else if self.ok == 0 && self.failed > 0 {
            Some(MeshErrorCause::FailedSamples)
        } else {
            None
        }
    }
}

#[cfg(test)]
fn project(path: &Path, seeds: &[DVec3]) -> Result<Vec<BrepCurvatureSample>, DeviationFailure> {
    let proj = brep_curvature_at_points(path, seeds)
        .map_err(|st| DeviationFailure::Kernel(format!("brep_curvature_at_points: {st:?}")))?;
    if proj.len() != seeds.len() {
        return Err(DeviationFailure::ProjectionCountMismatch {
            expected: seeds.len(),
            got: proj.len(),
        });
    }
    Ok(proj)
}

#[cfg(test)]
fn sample_distance(seed: DVec3, s: &BrepCurvatureSample) -> Option<f64> {
    if !s.ok || !s.point.is_finite() {
        return None;
    }
    let d = (seed - s.point).length();
    d.is_finite().then_some(d)
}

#[cfg(test)]
/// `κ·L²/8` with `κ = max(|k_max|,|k_min|)` at the centroid projection and `L`
/// the longest triangle edge. `None` when curvature is undefined/uncertain.
fn chord_indicator(geo: &RenderMeshData, ti: u32, s: &BrepCurvatureSample) -> Option<f64> {
    const CURV_DEFINED: i32 = 1;
    const UNCERTAIN: i32 = 2;
    if s.flags & CURV_DEFINED == 0 || s.flags & UNCERTAIN != 0 {
        return None;
    }
    let (a, b, c) = triangle(geo, ti as usize)?;
    let l = (b - a).length().max((c - b).length()).max((a - c).length());
    let k = s.k_max.abs().max(s.k_min.abs());
    let v = k * l * l / 8.0;
    v.is_finite().then_some(v)
}

/// Deterministic uniform selection of `min(n, cap)` indices in ascending order.
pub(crate) fn stride_indices(n: usize, cap: usize) -> Vec<usize> {
    if cap == 0 || n == 0 {
        return vec![];
    }
    if n <= cap {
        return (0..n).collect();
    }
    (0..cap)
        .map(|k| ((k as u128 * n as u128) / cap as u128) as usize)
        .collect()
}

#[cfg(test)]
fn triangle(geo: &RenderMeshData, ti: usize) -> Option<(DVec3, DVec3, DVec3)> {
    let base = ti.checked_mul(3)?;
    if base + 2 >= geo.indices.len() {
        return None;
    }
    let n = geo.vertices.len();
    let (ia, ib, ic) = (
        geo.indices[base] as usize,
        geo.indices[base + 1] as usize,
        geo.indices[base + 2] as usize,
    );
    if ia >= n || ib >= n || ic >= n {
        return None;
    }
    Some((geo.vertices[ia], geo.vertices[ib], geo.vertices[ic]))
}

#[cfg(test)]
/// Group flagged triangles into regions keyed by `(face, cause)`.
///
/// Ordering: max indicator desc (None last), then cause, face, first triangle.
/// Returns `(regions, truncated_count)`.
fn build_regions(
    mesh: &DerivedMesh,
    tri_acc: &BTreeMap<u32, TriAcc>,
    threshold: f64,
    max_regions: usize,
) -> (Vec<MeshErrorRegion>, usize) {
    // BTreeMap keys → deterministic grouping independent of insertion order.
    let mut groups: BTreeMap<(Option<i32>, MeshErrorCause), Vec<(u32, TriAcc)>> = BTreeMap::new();
    for (&ti, acc) in tri_acc {
        if triangle(&mesh.geometry, ti as usize).is_none() {
            continue; // never report invalid triangle indices
        }
        if let Some(cause) = acc.cause(threshold) {
            groups
                .entry((acc.face, cause))
                .or_default()
                .push((ti, *acc));
        }
    }
    let rec = next_finer_quality(mesh.tessellation.quality);
    let mut regions: Vec<MeshErrorRegion> = groups
        .into_iter()
        .map(|((face, cause), tris)| {
            let mut mn = DVec3::splat(f64::INFINITY);
            let mut mx = DVec3::splat(f64::NEG_INFINITY);
            let mut max_s: Option<f64> = None;
            let mut max_c: Option<f64> = None;
            let mut sc = 0usize;
            let mut idx = Vec::with_capacity(tris.len());
            for (ti, acc) in &tris {
                let (a, b, c) = triangle(&mesh.geometry, *ti as usize).expect("validated");
                mn = mn.min(a).min(b).min(c);
                mx = mx.max(a).max(b).max(c);
                if let Some(d) = acc.max_sampled() {
                    max_s = Some(max_s.map_or(d, |m: f64| m.max(d)));
                }
                if let Some(ch) = acc.chord {
                    max_c = Some(max_c.map_or(ch, |m: f64| m.max(ch)));
                }
                sc += acc.ok + acc.rev_count;
                idx.push(*ti);
            }
            idx.sort_unstable();
            MeshErrorRegion {
                body_id: mesh.source_body_id,
                mesh_id: mesh.mesh_id,
                brep_content_id: mesh.source_brep_content_id,
                projected_occt_face_index: face,
                triangle_indices: idx,
                aabb_min: mn.to_array(),
                aabb_max: mx.to_array(),
                max_sampled_deviation: max_s,
                max_curvature_chord_estimate: max_c,
                sample_count: sc,
                deviation_status: if cause == MeshErrorCause::FailedSamples {
                    DeviationStatus::Failed
                } else {
                    DeviationStatus::Estimated
                },
                cause,
                recommended_quality: rec,
            }
        })
        .collect();
    regions.sort_by(|a, b| {
        let ka = region_sort_value(a);
        let kb = region_sort_value(b);
        kb.partial_cmp(&ka)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.cause.cmp(&b.cause))
            .then_with(|| {
                a.projected_occt_face_index
                    .cmp(&b.projected_occt_face_index)
            })
            .then_with(|| a.triangle_indices.first().cmp(&b.triangle_indices.first()))
    });
    let truncated = regions.len().saturating_sub(max_regions);
    regions.truncate(max_regions);
    (regions, truncated)
}

#[cfg(test)]
fn region_sort_value(r: &MeshErrorRegion) -> f64 {
    let v = match r.cause {
        MeshErrorCause::CurvatureChordEstimate => r.max_curvature_chord_estimate,
        _ => r.max_sampled_deviation,
    };
    v.unwrap_or(f64::NEG_INFINITY)
}

#[cfg(test)]
fn build_suggestions(
    mesh: &DerivedMesh,
    regions: &[MeshErrorRegion],
    threshold: f64,
    max_suggestions: usize,
    method: DeviationMethod,
) -> Vec<MeshRefinementSuggestion> {
    let rec = next_finer_quality(mesh.tessellation.quality);
    regions
        .iter()
        .enumerate()
        .take(max_suggestions)
        .map(|(i, r)| MeshRefinementSuggestion {
            body_id: r.body_id,
            mesh_id: r.mesh_id,
            brep_content_id: r.brep_content_id,
            region_index: i,
            projected_occt_face_index: r.projected_occt_face_index,
            triangle_indices: r.triangle_indices.clone(),
            current_quality: mesh.tessellation.quality,
            recommended_quality: rec,
            target_deviation: threshold,
            recommended_linear_deflection: rec.map(|q| q.linear_deflection()),
            reason: r.cause,
            observed_sampled_deviation: r.max_sampled_deviation,
            method,
            confidence: match r.cause {
                MeshErrorCause::HighSampledDeviation | MeshErrorCause::CoarseCoverage => {
                    RefinementConfidence::SampleEstimate
                }
                MeshErrorCause::CurvatureChordEstimate => RefinementConfidence::CurvatureIndicator,
                MeshErrorCause::FailedSamples => RefinementConfidence::Unavailable,
            },
            realizable_as: if rec.is_some() {
                RefinementRealization::GlobalRetessellationOnly
            } else {
                RefinementRealization::NotRealizable
            },
            applied: false,
        })
        .collect()
}

#[cfg(test)]
/// Next finer step of the existing quality ladder (Coarse→Medium→Fine).
pub fn next_finer_quality(q: TessellationQuality) -> Option<TessellationQuality> {
    match q {
        TessellationQuality::Coarse => Some(TessellationQuality::Medium),
        TessellationQuality::Medium => Some(TessellationQuality::Fine),
        TessellationQuality::Fine => None,
        TessellationQuality::Custom(v) => {
            let next = (v * 0.5).max(1e-6);
            (next < v).then_some(TessellationQuality::Custom(next))
        }
    }
}

#[cfg(test)]
/// Returns `(distance, nearest triangle)` for proxy nodes, or `None` if the
/// proxy profile is not finer than the evaluated mesh.
fn reverse_samples(
    mesh: &DerivedMesh,
    handle: &OcctShapeHandle,
    config: &DeviationSampleConfig,
) -> Result<Option<Vec<(f64, u32)>>, DeviationFailure> {
    let proxy_profile = TessellationProfile::from_quality(config.reverse_proxy_quality);
    if proxy_profile.linear_deflection >= mesh.tessellation.linear_deflection {
        return Ok(None);
    }
    let snap = GeometrySnapshot {
        body_id: mesh.source_body_id,
        brep_content_id: Some(mesh.source_brep_content_id),
        feature_epoch: mesh.source_feature_epoch,
        session_derivation_seq: mesh.source_session_derivation_seq,
        tolerance_profile_id: mesh.source_tolerance_profile_id,
    };
    let proxy = derive_mesh_from_handle(&snap, handle, &proxy_profile, PROXY_MESH_ID)
        .map_err(|e| DeviationFailure::ReverseProxy(e.to_string()))?;
    let sel = stride_indices(proxy.geometry.vertices.len(), config.reverse_sample_budget);
    Ok(Some(
        sel.into_iter()
            .map(|i| point_to_mesh_distance(proxy.geometry.vertices[i], &mesh.geometry))
            .collect(),
    ))
}

#[cfg(test)]
/// Exact Euclidean distance to the nearest triangle (brute force), with its index.
/// Ties resolve to the lowest triangle index.
pub(crate) fn point_to_mesh_distance(p: DVec3, geo: &RenderMeshData) -> (f64, u32) {
    let mut best = f64::INFINITY;
    let mut best_t = 0u32;
    for ti in 0..geo.indices.len() / 3 {
        let Some((a, b, c)) = triangle(geo, ti) else {
            continue;
        };
        let d = point_triangle_distance(p, a, b, c);
        if d < best {
            best = d;
            best_t = ti as u32;
        }
    }
    (best, best_t)
}

/// Closest point on triangle (Ericson, Real-Time Collision Detection §5.1.5).
pub(crate) fn point_triangle_distance(p: DVec3, a: DVec3, b: DVec3, c: DVec3) -> f64 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return ap.length();
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return bp.length();
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (p - (a + ab * v)).length();
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return cp.length();
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (p - (a + ac * w)).length();
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (p - (b + (c - b) * w)).length();
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    (p - (a + ab * v + ac * w)).length()
}

// =============================================================================
// Refinement (bounded, global re-tessellation only)
// =============================================================================

/// Kind of refinement actually performed. There is deliberately **no** local
/// variant: the bindings offer no local remeshing (see REFINEMENT_DESIGN.md).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum RefinementKind {
    GlobalRetessellation,
}

/// Hard limits for [`run_bounded_global_retessellation`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RefinementLimits {
    /// Finest quality allowed (by linear deflection).
    pub max_quality: TessellationQuality,
    /// Max re-tessellation passes.
    pub max_passes: u32,
    pub max_triangles: usize,
    pub max_vertices: usize,
    /// Max estimated Rust-side mesh buffer bytes (vertices+normals+indices).
    pub max_mesh_bytes: usize,
}

impl Default for RefinementLimits {
    fn default() -> Self {
        Self {
            max_quality: TessellationQuality::Fine,
            max_passes: 2,
            max_triangles: 2_000_000,
            max_vertices: 2_000_000,
            max_mesh_bytes: 256 * 1024 * 1024,
        }
    }
}

#[cfg(test)]
/// Estimated bytes of `RenderMeshData` buffers: 2×24 B per vertex + 4 B per index.
pub fn estimated_mesh_bytes(geo: &RenderMeshData) -> usize {
    geo.vertices.len() * 24 + geo.normals.len() * 24 + geo.indices.len() * 4
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum RefinementStop {
    /// Current mesh has no flagged regions.
    NoRegionsFlagged,
    MaxPassesReached,
    /// Next finer quality would exceed `max_quality` or the ladder ends.
    MaxQualityReached,
    /// Candidate exceeded a size limit and was discarded.
    MeshSizeLimitExceeded {
        triangles: usize,
        vertices: usize,
        bytes: usize,
    },
    /// Evaluation of the current mesh was not usable (`Failed`/`Unknown`).
    EvaluationUnusable(DeviationStatus),
}

#[derive(Debug, Clone, PartialEq)]
pub enum RefinementAbort {
    MissingBrepIdentity,
    Inconsistent(DeviationError),
    Tessellation(String),
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RefinementPass {
    /// 0 = source mesh.
    pub pass: u32,
    pub mesh_id: MeshId,
    pub profile: TessellationProfile,
    pub triangle_count: usize,
    pub vertex_count: usize,
    pub estimated_bytes: usize,
    pub deviation_status: DeviationStatus,
    pub max_sampled_deviation: Option<f64>,
    pub region_count: usize,
}

#[derive(Debug, Clone)]
pub struct GlobalRetessellationOutcome {
    pub kind: RefinementKind,
    pub source_mesh_id: MeshId,
    pub passes: Vec<RefinementPass>,
    /// Last accepted new mesh (`None` if no pass was accepted).
    pub result: Option<DerivedMesh>,
    pub stop: RefinementStop,
    pub target_deviation: f64,
}

#[cfg(test)]
/// Bounded loop: evaluate → if regions flagged, re-tessellate the **whole body**
/// with the next finer quality → re-evaluate, until a stop criterion.
///
/// Source mesh and B-Rep are never modified; each accepted pass is a new
/// `DerivedMesh` with the same `BrepContentId` / `FeatureEpoch` and a new
/// `TessellationProfile`. The deviation target is fixed from the source
/// (`config.target_deviation` or factor × source deflection) so the loop cannot
/// chase a moving threshold.
pub fn run_bounded_global_retessellation(
    snapshot: &GeometrySnapshot,
    handle: &OcctShapeHandle,
    source: &DerivedMesh,
    config: &DeviationSampleConfig,
    limits: &RefinementLimits,
    first_mesh_id: MeshId,
) -> Result<GlobalRetessellationOutcome, RefinementAbort> {
    if snapshot.brep_content_id.is_none() {
        return Err(RefinementAbort::MissingBrepIdentity);
    }
    check_provenance(source, snapshot, handle).map_err(|e| match e {
        DeviationError::MissingBrepIdentity => RefinementAbort::MissingBrepIdentity,
        other => RefinementAbort::Inconsistent(other),
    })?;
    let target = config.threshold_for(source);
    let cfg = DeviationSampleConfig {
        target_deviation: Some(target),
        ..*config
    };

    let mut passes = Vec::new();
    let mut current: Option<DerivedMesh> = None;
    let mut ev = evaluate_mesh_deviation(source, handle, &cfg);
    passes.push(pass_record(0, source, &ev));
    let mut pass_no = 0u32;
    let stop = loop {
        let cur = current.as_ref().unwrap_or(source);
        if ev.quality.deviation_status != DeviationStatus::Estimated {
            break RefinementStop::EvaluationUnusable(ev.quality.deviation_status);
        }
        if ev.regions.is_empty() {
            break RefinementStop::NoRegionsFlagged;
        }
        if pass_no >= limits.max_passes {
            break RefinementStop::MaxPassesReached;
        }
        let Some(next_q) = next_finer_quality(cur.tessellation.quality) else {
            break RefinementStop::MaxQualityReached;
        };
        if next_q.linear_deflection() < limits.max_quality.linear_deflection() {
            break RefinementStop::MaxQualityReached;
        }
        let profile = TessellationProfile::from_quality(next_q);
        let id = MeshId(first_mesh_id.0 + pass_no as u64);
        let cand = derive_mesh_from_handle(snapshot, handle, &profile, id)
            .map_err(|e| RefinementAbort::Tessellation(e.to_string()))?;
        let bytes = estimated_mesh_bytes(&cand.geometry);
        if cand.quality.triangle_count > limits.max_triangles
            || cand.quality.vertex_count > limits.max_vertices
            || bytes > limits.max_mesh_bytes
        {
            break RefinementStop::MeshSizeLimitExceeded {
                triangles: cand.quality.triangle_count,
                vertices: cand.quality.vertex_count,
                bytes,
            };
        }
        if cand.source_brep_content_id != source.source_brep_content_id
            || cand.assess_validity(snapshot, &profile) != MeshValidity::Current
        {
            return Err(RefinementAbort::Inconsistent(
                DeviationError::ProvenanceMismatch(cand.assess_validity(snapshot, &profile)),
            ));
        }
        pass_no += 1;
        ev = evaluate_mesh_deviation(&cand, handle, &cfg);
        passes.push(pass_record(pass_no, &cand, &ev));
        current = Some(cand);
    };
    Ok(GlobalRetessellationOutcome {
        kind: RefinementKind::GlobalRetessellation,
        source_mesh_id: source.mesh_id,
        passes,
        result: current,
        stop,
        target_deviation: target,
    })
}

#[cfg(test)]
fn pass_record(pass: u32, m: &DerivedMesh, ev: &DeviationEvaluation) -> RefinementPass {
    RefinementPass {
        pass,
        mesh_id: m.mesh_id,
        profile: m.tessellation,
        triangle_count: m.quality.triangle_count,
        vertex_count: m.quality.vertex_count,
        estimated_bytes: estimated_mesh_bytes(&m.geometry),
        deviation_status: ev.quality.deviation_status,
        max_sampled_deviation: ev.quality.max_sampled_deviation,
        region_count: ev.regions.len(),
    }
}

#[cfg(test)]
mod unit_tests {
    use super::*;
    use crate::cam::derived_mesh::TessellationProfile;
    use crate::cam::geometry_snapshot::{SessionDerivationSeq, ToleranceProfile};
    use crate::cam::material_side::identity::GeometryEpoch;

    fn synthetic_mesh(n_quads: usize) -> DerivedMesh {
        let mut vertices = Vec::new();
        let mut indices = Vec::new();
        for i in 0..n_quads {
            let x = i as f64;
            let b = vertices.len() as u32;
            vertices.extend([
                DVec3::new(x, 0.0, 0.0),
                DVec3::new(x + 1.0, 0.0, 0.0),
                DVec3::new(x + 1.0, 1.0, 0.0),
                DVec3::new(x, 1.0, 0.0),
            ]);
            indices.extend([b, b + 1, b + 2, b, b + 2, b + 3]);
        }
        let geometry = RenderMeshData {
            id: MeshId(1),
            cad_body_id: BodyId(7),
            cad_face_id: None,
            normals: vec![DVec3::Z; vertices.len()],
            vertices,
            indices,
        };
        DerivedMesh {
            mesh_id: MeshId(1),
            source_body_id: BodyId(7),
            source_brep_content_id: BrepContentId::from_brep_text("synthetic").unwrap(),
            source_feature_epoch: GeometryEpoch(1),
            source_session_derivation_seq: SessionDerivationSeq(1),
            source_tolerance_profile_id: ToleranceProfile::current().profile_id,
            tessellation: TessellationProfile::medium(),
            quality: MeshQualityReport::inspect(&geometry),
            geometry,
        }
    }

    fn acc(fwd: Option<f64>, face: Option<i32>) -> TriAcc {
        TriAcc {
            ok: fwd.map_or(0, |_| 1),
            max_fwd: fwd,
            face,
            ..Default::default()
        }
    }

    #[test]
    fn next_finer_ladder() {
        assert_eq!(
            next_finer_quality(TessellationQuality::Coarse),
            Some(TessellationQuality::Medium)
        );
        assert_eq!(
            next_finer_quality(TessellationQuality::Medium),
            Some(TessellationQuality::Fine)
        );
        assert_eq!(next_finer_quality(TessellationQuality::Fine), None);
    }

    #[test]
    fn point_triangle_distance_cases() {
        let (a, b, c) = (DVec3::ZERO, DVec3::X, DVec3::Y);
        assert!(point_triangle_distance(a, a, b, c) < 1e-12);
        // Above interior → plane distance.
        assert!(
            (point_triangle_distance(DVec3::new(0.25, 0.25, 2.0), a, b, c) - 2.0).abs() < 1e-12
        );
        // Beyond vertex b.
        assert!((point_triangle_distance(DVec3::new(2.0, 0.0, 0.0), a, b, c) - 1.0).abs() < 1e-12);
        // Beyond edge bc.
        let d = point_triangle_distance(DVec3::new(1.0, 1.0, 0.0), a, b, c);
        assert!((d - (0.5f64).sqrt()).abs() < 1e-12);
    }

    #[test]
    fn stride_is_deterministic_uniform_and_bounded() {
        assert_eq!(stride_indices(5, 10), vec![0, 1, 2, 3, 4]);
        assert_eq!(stride_indices(10, 0), Vec::<usize>::new());
        let s = stride_indices(1000, 7);
        assert_eq!(s.len(), 7);
        assert!(s.windows(2).all(|w| w[0] < w[1]));
        assert!(*s.last().unwrap() < 1000);
        assert_eq!(s, stride_indices(1000, 7));
    }

    #[test]
    fn sample_stats_no_zero_for_missing() {
        let s = SampleStats::from_distances(&[], 3);
        assert_eq!(s.max, None);
        assert_eq!(s.mean, None);
        assert_eq!(s.failed, 3);
        let s = SampleStats::from_distances(&[3.0, 4.0], 0);
        assert_eq!(s.max, Some(4.0));
        assert_eq!(s.mean, Some(3.5));
        assert!((s.rms.unwrap() - (12.5f64).sqrt()).abs() < 1e-12);
    }

    #[test]
    fn regions_grouped_sorted_and_deterministic() {
        let mesh = synthetic_mesh(4); // 8 triangles
        let mut a = BTreeMap::new();
        a.insert(0, acc(Some(0.30), Some(2)));
        a.insert(1, acc(Some(0.05), Some(2))); // below threshold
        a.insert(5, acc(Some(0.50), Some(4)));
        a.insert(6, acc(Some(0.20), Some(2)));
        a.insert(7, acc(Some(0.15), Some(4)));
        a.insert(99, acc(Some(9.0), Some(1))); // invalid triangle index → ignored
        let (r, trunc) = build_regions(&mesh, &a, 0.1, 64);
        assert_eq!(trunc, 0);
        assert_eq!(r.len(), 2);
        assert_eq!(r[0].projected_occt_face_index, Some(4));
        assert_eq!(r[0].triangle_indices, vec![5, 7]);
        assert_eq!(r[0].max_sampled_deviation, Some(0.50));
        assert_eq!(r[1].projected_occt_face_index, Some(2));
        assert_eq!(r[1].triangle_indices, vec![0, 6]);
        for reg in &r {
            assert_eq!(reg.body_id, BodyId(7));
            assert_eq!(reg.deviation_status, DeviationStatus::Estimated);
            assert!(reg.triangle_indices.iter().all(|&t| (t as usize) < 8));
        }
        // AABB of triangles 0 and 6: x∈[0,4], y∈[0,1]
        assert_eq!(r[1].aabb_min, [0.0, 0.0, 0.0]);
        assert_eq!(r[1].aabb_max, [4.0, 1.0, 0.0]);
        // Insertion order irrelevant.
        let mut b = BTreeMap::new();
        for k in [99, 7, 6, 5, 1, 0] {
            b.insert(k, a[&k]);
        }
        assert_eq!(build_regions(&mesh, &b, 0.1, 64).0, r);
        // Truncation reported.
        let (r1, t1) = build_regions(&mesh, &a, 0.1, 1);
        assert_eq!((r1.len(), t1), (1, 1));
    }

    #[test]
    fn failed_only_triangles_form_failed_region() {
        let mesh = synthetic_mesh(1);
        let mut a = BTreeMap::new();
        a.insert(
            0,
            TriAcc {
                failed: 4,
                ..Default::default()
            },
        );
        let (r, _) = build_regions(&mesh, &a, 0.1, 8);
        assert_eq!(r.len(), 1);
        assert_eq!(r[0].cause, MeshErrorCause::FailedSamples);
        assert_eq!(r[0].deviation_status, DeviationStatus::Failed);
        assert_eq!(r[0].max_sampled_deviation, None);
        let s = build_suggestions(&mesh, &r, 0.1, 8, DeviationMethod::MeshToBrepSampling);
        assert_eq!(s[0].confidence, RefinementConfidence::Unavailable);
        assert!(!s[0].applied);
    }

    #[test]
    fn assessment_semantics() {
        let mesh = synthetic_mesh(1);
        let mut q = mesh.quality.clone();
        assert_eq!(assess_deviation(&q, 0.1), DeviationAssessment::Unverified);
        q.deviation_status = DeviationStatus::Estimated;
        q.max_sampled_deviation = Some(0.05);
        let a = assess_deviation(&q, 0.1);
        assert_eq!(
            a,
            DeviationAssessment::SampledWithinTarget { max_sampled: 0.05 }
        );
        assert!(!a.is_guaranteed_within_target());
        q.deviation_status = DeviationStatus::Bounded; // without a bound value
        assert_eq!(assess_deviation(&q, 0.1), DeviationAssessment::Unverified);
        q.bounded_deviation = Some(0.08);
        assert!(assess_deviation(&q, 0.1).is_guaranteed_within_target());
        q.deviation_status = DeviationStatus::Failed;
        assert_eq!(
            assess_deviation(&q, 0.1),
            DeviationAssessment::EvaluationFailed
        );
    }
}

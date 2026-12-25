//! Phase 14.35.0 — Adaptive Mesh Pipeline Fundamentals (provenance + quality only).
//!
//! **B-Rep remains the authoritative geometric truth.** Meshes produced here are
//! derived working representations bound to a [`GeometrySnapshot`]. This module
//! does **not** migrate CAM strategies onto mesh data and does not change
//! toolpaths, keepouts, coverage, or Phase-14.28 collision behaviour.
//!
//! Chain: `B-Rep → GeometrySnapshot → TessellationProfile → DerivedMesh →
//! MeshQualityReport → MeshValidity`
//!
//! Reuses [`crate::cad::tessellation::mesh_shape`] / [`TessellationQuality`].
//! No second OCCT tessellation path.

#[cfg(test)]
use crate::cad::geometry::{OcctShapeHandle, RenderMeshData};
#[cfg(test)]
use crate::cad::kernel::CadError;
#[cfg(test)]
use crate::cad::tessellation::{TessellationQuality, mesh_shape};
#[cfg(test)]
use crate::cam::geometry_snapshot::{BrepContentId, FeatureEpoch, GeometrySnapshot, SessionDerivationSeq, ToleranceProfileId};
#[cfg(test)]
use crate::scene::object_id::{BodyId, MeshId};
#[cfg(test)]
use glam::DVec3;
#[cfg(test)]
use opencascade::primitives::Shape;
#[cfg(test)]
use serde::{Deserialize, Serialize};
#[cfg(test)]
use std::collections::hash_map::DefaultHasher;
#[cfg(test)]
use std::hash::{Hash, Hasher};

/// OCCT default `theAngDeflection` (0.5 in 7.8 and 8.0) of `BRepMesh_IncrementalMesh` (radians).
///
/// Informational only (Phase 14.35.1 audit): implicitly in effect for every
/// mesh produced through `opencascade-sys` 0.3. Not a project-controlled
/// parameter and not part of [`TessellationProfileId`].
#[cfg(test)]
pub const OCCT_IMPLICIT_ANGULAR_DEFLECTION_RAD: f64 = 0.5;

/// Profile schema version — bump when parameter semantics change.
#[cfg(test)]
pub const TESSELLATION_PROFILE_VERSION: u32 = 1;

/// Deterministic id for a [`TessellationProfile`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[cfg(test)]
pub struct TessellationProfileId(pub u64);

/// Documented tessellation parameters actually used for mesh derivation.
///
/// Built from existing [`TessellationQuality`] only — no new numeric defaults.
///
/// **Known limitation:** the `opencascade` binding exposes linear deflection
/// only (`mesh_with_tolerance`). Angular deflection is not applied by the
/// current API (`angular_deflection = None`). Absolute vs relative mode is
/// not exposed either; we record `relative = false` as the documented binding
/// behaviour (absolute linear deflection).
///
/// Phase 14.35.1 audit: `opencascade-sys` 0.3 constructs
/// `BRepMesh_IncrementalMesh(shape, linear)` via `construct_unique`, so OCCT's
/// C++ default arguments apply (`isRelative = false`, `theAngDeflection = 0.5`
/// rad, see [`OCCT_IMPLICIT_ANGULAR_DEFLECTION_RAD`]). `angular_deflection =
/// None` therefore means *"not controlled by this project"*, not *"no angular
/// criterion"*. It is deliberately not folded into `profile_id` (would change
/// 14.35.0 identities without changing any tessellation).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[cfg(test)]
pub struct TessellationProfile {
    pub profile_id: TessellationProfileId,
    pub quality: TessellationQuality,
    pub linear_deflection: f64,
    /// Not available via current OCCT binding — always `None` in v1.
    pub angular_deflection: Option<f64>,
    /// Binding uses absolute linear deflection.
    pub relative: bool,
    pub profile_version: u32,
}

#[cfg(test)]
impl TessellationProfile {
    /// From an existing quality preset / custom linear deflection.
    #[cfg(test)]
    pub fn from_quality(quality: TessellationQuality) -> Self {
        let linear_deflection = quality.linear_deflection();
        let angular_deflection = None;
        let relative = false;
        let profile_version = TESSELLATION_PROFILE_VERSION;
        let profile_id = Self::id_for(
            quality,
            linear_deflection,
            angular_deflection,
            relative,
            profile_version,
        );
        Self {
            profile_id,
            quality,
            linear_deflection,
            angular_deflection,
            relative,
            profile_version,
        }
    }

    /// Convenience: Medium productive default (same as import default path).
    #[cfg(test)]
    pub fn medium() -> Self {
        Self::from_quality(TessellationQuality::Medium)
    }

    #[cfg(test)]
    pub fn coarse() -> Self {
        Self::from_quality(TessellationQuality::Coarse)
    }

    #[cfg(test)]
    pub fn fine() -> Self {
        Self::from_quality(TessellationQuality::Fine)
    }

    #[cfg(test)]
    fn id_for(
        quality: TessellationQuality,
        linear: f64,
        angular: Option<f64>,
        relative: bool,
        version: u32,
    ) -> TessellationProfileId {
        let mut h = DefaultHasher::new();
        "TessellationProfile.v1".hash(&mut h);
        version.hash(&mut h);
        quality_tag(quality).hash(&mut h);
        linear.to_bits().hash(&mut h);
        match angular {
            Some(a) => {
                1u8.hash(&mut h);
                a.to_bits().hash(&mut h);
            }
            None => 0u8.hash(&mut h),
        }
        relative.hash(&mut h);
        TessellationProfileId(h.finish())
    }
}

#[cfg(test)]
fn quality_tag(q: TessellationQuality) -> u8 {
    match q {
        TessellationQuality::Coarse => 1,
        TessellationQuality::Medium => 2,
        TessellationQuality::Fine => 3,
        TessellationQuality::Custom(_) => 4,
    }
}

/// How deviation was obtained — never invent Measured from requested deflection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[cfg(test)]
pub enum DeviationStatus {
    /// A clearly defined geometric quantity was actually determined (not a sample max).
    Measured,
    /// A mathematically justified upper bound is available.
    Bounded,
    /// Deviation estimated via samples / non-guaranteed numerical procedure.
    Estimated,
    /// No usable evaluation available.
    Unknown,
    /// Evaluation attempted and failed.
    Failed,
}

/// Which procedure filled the sampled deviation fields (Phase 14.35.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[cfg(test)]
pub enum DeviationMethod {
    /// No deviation evaluation run (`inspect` only).
    #[default]
    None,
    /// Mesh triangle samples projected to B-Rep (`brep_curvature_at_points`).
    MeshToBrepSampling,
    /// Mesh→B-Rep sampling plus finer-tessellation proxies → mesh (bidirectional samples).
    BidirectionalSampling,
    /// Phase 14.35.2: samples measured against the triangle's **own** source face
    /// (face-mapped mesh, `BRepExtrema_DistShapeShape`), optional own-face reverse samples.
    OwnFaceSampling,
}

/// Quality / integrity report for a derived mesh.
///
/// `measured_deviation` is only meaningful when `deviation_status == Measured`.
/// Requested `linear_deflection` is **not** copied here as a measured value.
/// Sampled fields (`max_sampled_deviation`, …) are **estimates**, never a
/// guaranteed Hausdorff / max triangle deviation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg(test)]
pub struct MeshQualityReport {
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub degenerate_triangle_count: usize,
    pub invalid_normal_count: usize,
    pub invalid_index_count: usize,
    pub non_finite_vertex_count: usize,
    pub boundary_edge_count: Option<usize>,
    pub non_manifold_edge_count: Option<usize>,
    /// Only when `deviation_status == Measured` for a defined measured quantity.
    pub measured_deviation: Option<f64>,
    /// Only when `deviation_status == Bounded` with a documented mathematical bound.
    /// Phase 14.35.1 never fills this (no bound derivable with current bindings).
    #[serde(default)]
    pub bounded_deviation: Option<f64>,
    /// Max of successfully computed sample distances (estimate only — a lower
    /// estimate of the true max deviation, never a guaranteed maximum).
    #[serde(default)]
    pub max_sampled_deviation: Option<f64>,
    /// Arithmetic mean of successful sample distances (estimate).
    #[serde(default)]
    pub mean_sampled_deviation: Option<f64>,
    /// Root mean square of successful sample distances (estimate).
    #[serde(default)]
    pub rms_sampled_deviation: Option<f64>,
    /// Number of successfully computed sample distances (both directions).
    #[serde(default)]
    pub sample_count: usize,
    /// Samples for which no distance could be computed (projection miss etc.).
    #[serde(default)]
    pub failed_sample_count: usize,
    #[serde(default)]
    pub deviation_method: DeviationMethod,
    pub deviation_status: DeviationStatus,
    pub empty: bool,
}

#[cfg(test)]
impl MeshQualityReport {
    #[cfg(test)]
    pub fn inspect(mesh: &RenderMeshData) -> Self {
        let vertex_count = mesh.vertices.len();
        let triangle_count = mesh.indices.len() / 3;
        let empty = vertex_count == 0 || mesh.indices.is_empty();

        let mut non_finite_vertex_count = 0usize;
        for v in &mesh.vertices {
            if !v.is_finite() {
                non_finite_vertex_count += 1;
            }
        }

        let mut invalid_index_count = 0usize;
        for &i in &mesh.indices {
            if i as usize >= vertex_count {
                invalid_index_count += 1;
            }
        }

        let mut degenerate_triangle_count = 0usize;
        for tri in mesh.indices.chunks_exact(3) {
            let ia = tri[0] as usize;
            let ib = tri[1] as usize;
            let ic = tri[2] as usize;
            if ia >= vertex_count || ib >= vertex_count || ic >= vertex_count {
                continue;
            }
            let a = mesh.vertices[ia];
            let b = mesh.vertices[ib];
            let c = mesh.vertices[ic];
            let area = (b - a).cross(c - a).length() * 0.5;
            if !area.is_finite() || area < 1e-18 {
                degenerate_triangle_count += 1;
            }
        }

        let mut invalid_normal_count = 0usize;
        for n in &mesh.normals {
            if !n.is_finite() || n.length_squared() < 1e-24 {
                invalid_normal_count += 1;
            }
        }

        let (boundary_edge_count, non_manifold_edge_count) = edge_topology_counts(mesh);

        Self {
            vertex_count,
            triangle_count,
            degenerate_triangle_count,
            invalid_normal_count,
            invalid_index_count,
            non_finite_vertex_count,
            boundary_edge_count: Some(boundary_edge_count),
            non_manifold_edge_count: Some(non_manifold_edge_count),
            measured_deviation: None,
            bounded_deviation: None,
            max_sampled_deviation: None,
            mean_sampled_deviation: None,
            rms_sampled_deviation: None,
            sample_count: 0,
            failed_sample_count: 0,
            deviation_method: DeviationMethod::None,
            deviation_status: DeviationStatus::Unknown,
            empty,
        }
    }

    #[cfg(test)]
    pub fn is_structurally_ok(&self) -> bool {
        !self.empty
            && self.invalid_index_count == 0
            && self.non_finite_vertex_count == 0
            && self.triangle_count > 0
    }
}

#[cfg(test)]
fn edge_topology_counts(mesh: &RenderMeshData) -> (usize, usize) {
    use std::collections::HashMap;
    let n = mesh.vertices.len();
    let mut use_count: HashMap<(u32, u32), u32> = HashMap::new();
    for tri in mesh.indices.chunks_exact(3) {
        if (tri[0] as usize) >= n || (tri[1] as usize) >= n || (tri[2] as usize) >= n {
            continue;
        }
        for (a, b) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
            let e = if a <= b { (a, b) } else { (b, a) };
            *use_count.entry(e).or_insert(0) += 1;
        }
    }
    let mut boundary = 0usize;
    let mut non_manifold = 0usize;
    for &c in use_count.values() {
        if c == 1 {
            boundary += 1;
        } else if c > 2 {
            non_manifold += 1;
        }
    }
    (boundary, non_manifold)
}

/// Validity of a derived mesh against a current snapshot / requested profile.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[cfg(test)]
pub enum MeshValidity {
    /// Geometry provenance matches; profile matches request.
    Current,
    /// B-Rep content id changed.
    StaleBrep,
    /// Feature epoch incompatible.
    StaleFeatureEpoch,
    /// Geometry current but tessellation profile differs from request.
    StaleTessellationProfile,
    /// Snapshot / mesh lacks B-Rep identity.
    MissingSourceIdentity,
    /// Body id mismatch.
    BodyMismatch,
    Unknown,
}

#[cfg(test)]
impl MeshValidity {
    #[cfg(test)]
    pub fn is_geometrically_current(self) -> bool {
        matches!(self, Self::Current | Self::StaleTessellationProfile)
    }

    #[cfg(test)]
    pub fn is_usable_for_requested_profile(self) -> bool {
        matches!(self, Self::Current)
    }
}

/// Errors from [`derive_mesh`] — fail-closed on missing provenance.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg(test)]
pub enum MeshDerivationError {
    MissingBrepIdentity,
    BodyMismatch { snapshot: BodyId, mesh_body: BodyId },
    Tessellation(String),
    EmptyOrInvalidMesh(String),
}

#[cfg(test)]
impl std::fmt::Display for MeshDerivationError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::MissingBrepIdentity => {
                write!(
                    f,
                    "cannot derive mesh: GeometrySnapshot lacks BrepContentId"
                )
            }
            Self::BodyMismatch {
                snapshot,
                mesh_body,
            } => {
                write!(
                    f,
                    "body mismatch: snapshot={snapshot:?} mesh_body={mesh_body:?}"
                )
            }
            Self::Tessellation(s) => write!(f, "tessellation failed: {s}"),
            Self::EmptyOrInvalidMesh(s) => write!(f, "invalid derived mesh: {s}"),
        }
    }
}

#[cfg(test)]
impl std::error::Error for MeshDerivationError {}

/// Derived working mesh with full provenance (Phase 14.35.0).
///
/// Does not replace B-Rep. Not used by productive CAM strategies in this phase.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg(test)]
pub struct DerivedMesh {
    pub mesh_id: MeshId,
    pub source_body_id: BodyId,
    pub source_brep_content_id: BrepContentId,
    pub source_feature_epoch: FeatureEpoch,
    pub source_session_derivation_seq: SessionDerivationSeq,
    pub source_tolerance_profile_id: ToleranceProfileId,
    pub tessellation: TessellationProfile,
    pub quality: MeshQualityReport,
    pub geometry: RenderMeshData,
}

#[cfg(test)]
impl DerivedMesh {
    #[cfg(test)]
    pub fn aabb(&self) -> Option<(DVec3, DVec3)> {
        let vs = &self.geometry.vertices;
        if vs.is_empty() {
            return None;
        }
        let mut mn = vs[0];
        let mut mx = vs[0];
        for v in vs.iter().skip(1) {
            mn = mn.min(*v);
            mx = mx.max(*v);
        }
        Some((mn, mx))
    }

    /// Assess against a current snapshot and the profile the caller wants.
    ///
    /// `SessionDerivationSeq` alone never decides geometric validity.
    #[cfg(test)]
    pub fn assess_validity(
        &self,
        current: &GeometrySnapshot,
        requested_profile: &TessellationProfile,
    ) -> MeshValidity {
        if current.brep_content_id.is_none() {
            return MeshValidity::MissingSourceIdentity;
        }
        if self.source_body_id != current.body_id {
            return MeshValidity::BodyMismatch;
        }
        match current.brep_content_id {
            None => MeshValidity::MissingSourceIdentity,
            Some(id) if id != self.source_brep_content_id => MeshValidity::StaleBrep,
            Some(_) => {
                if !self
                    .source_feature_epoch
                    .is_compatible(current.feature_epoch)
                {
                    return MeshValidity::StaleFeatureEpoch;
                }
                if self.tessellation.profile_id != requested_profile.profile_id {
                    return MeshValidity::StaleTessellationProfile;
                }
                MeshValidity::Current
            }
        }
    }
}

/// Central façade: tessellate via existing [`mesh_shape`], attach provenance + quality.
///
/// Requires a valid [`GeometrySnapshot::brep_content_id`]. Does not invent fallbacks.
#[cfg(test)]
pub fn derive_mesh(
    source: &GeometrySnapshot,
    shape: &Shape,
    profile: &TessellationProfile,
    mesh_id: MeshId,
) -> Result<DerivedMesh, MeshDerivationError> {
    let brep_id = source
        .brep_content_id
        .ok_or(MeshDerivationError::MissingBrepIdentity)?;

    let geometry = mesh_shape(
        shape,
        profile.linear_deflection,
        mesh_id,
        source.body_id,
        None,
    )
    .map_err(|e| match e {
        CadError::Tessellation(s) => MeshDerivationError::Tessellation(s),
        other => MeshDerivationError::Tessellation(other.to_string()),
    })?;

    if geometry.cad_body_id != source.body_id {
        return Err(MeshDerivationError::BodyMismatch {
            snapshot: source.body_id,
            mesh_body: geometry.cad_body_id,
        });
    }

    let quality = MeshQualityReport::inspect(&geometry);
    if !quality.is_structurally_ok() {
        return Err(MeshDerivationError::EmptyOrInvalidMesh(format!(
            "empty={} invalid_idx={} non_finite={} tris={}",
            quality.empty,
            quality.invalid_index_count,
            quality.non_finite_vertex_count,
            quality.triangle_count
        )));
    }

    Ok(DerivedMesh {
        mesh_id,
        source_body_id: source.body_id,
        source_brep_content_id: brep_id,
        source_feature_epoch: source.feature_epoch,
        source_session_derivation_seq: source.session_derivation_seq,
        source_tolerance_profile_id: source.tolerance_profile_id,
        tessellation: *profile,
        quality,
        geometry,
    })
}

/// Convenience: reload shape from [`OcctShapeHandle`] then [`derive_mesh`].
#[cfg(test)]
pub fn derive_mesh_from_handle(
    source: &GeometrySnapshot,
    handle: &OcctShapeHandle,
    profile: &TessellationProfile,
    mesh_id: MeshId,
) -> Result<DerivedMesh, MeshDerivationError> {
    let shape = handle
        .to_shape()
        .map_err(|e| MeshDerivationError::Tessellation(e.to_string()))?;
    derive_mesh(source, &shape, profile, mesh_id)
}

#[cfg(test)]
mod unit_tests {
    use super::*;
    use crate::cam::geometry_snapshot::ToleranceProfile;
    use crate::cam::material_side::identity::GeometryEpoch;

    #[test]
    fn profile_id_stable_for_same_quality() {
        let a = TessellationProfile::medium();
        let b = TessellationProfile::from_quality(TessellationQuality::Medium);
        assert_eq!(a.profile_id, b.profile_id);
        assert_eq!(a.linear_deflection, 0.1);
    }

    #[test]
    fn profile_id_changes_with_quality() {
        let m = TessellationProfile::medium();
        let c = TessellationProfile::coarse();
        let f = TessellationProfile::fine();
        assert_ne!(m.profile_id, c.profile_id);
        assert_ne!(m.profile_id, f.profile_id);
        assert_eq!(c.linear_deflection, 1.0);
        assert_eq!(f.linear_deflection, 0.01);
    }

    #[test]
    fn custom_same_deflection_same_effective_linear() {
        let a = TessellationProfile::from_quality(TessellationQuality::Custom(0.05));
        let b = TessellationProfile::from_quality(TessellationQuality::Custom(0.05));
        assert_eq!(a.profile_id, b.profile_id);
        let d = TessellationProfile::from_quality(TessellationQuality::Custom(0.06));
        assert_ne!(a.profile_id, d.profile_id);
    }

    #[test]
    fn quality_report_empty_and_degenerate() {
        let empty = RenderMeshData {
            id: MeshId(1),
            cad_body_id: BodyId(1),
            cad_face_id: None,
            vertices: vec![],
            normals: vec![],
            indices: vec![],
        };
        let q = MeshQualityReport::inspect(&empty);
        assert!(q.empty);
        assert!(!q.is_structurally_ok());
        assert_eq!(q.deviation_status, DeviationStatus::Unknown);

        let degen = RenderMeshData {
            id: MeshId(2),
            cad_body_id: BodyId(1),
            cad_face_id: None,
            vertices: vec![DVec3::ZERO, DVec3::ZERO, DVec3::ZERO],
            normals: vec![DVec3::ZERO, DVec3::ZERO, DVec3::ZERO],
            indices: vec![0, 1, 2],
        };
        let q2 = MeshQualityReport::inspect(&degen);
        assert_eq!(q2.degenerate_triangle_count, 1);
        assert!(q2.invalid_normal_count >= 1);
    }

    #[test]
    fn quality_report_invalid_index_and_nonfinite() {
        let mesh = RenderMeshData {
            id: MeshId(3),
            cad_body_id: BodyId(1),
            cad_face_id: None,
            vertices: vec![DVec3::new(f64::NAN, 0.0, 0.0), DVec3::X, DVec3::Y],
            normals: vec![DVec3::Z, DVec3::Z, DVec3::Z],
            indices: vec![0, 1, 99],
        };
        let q = MeshQualityReport::inspect(&mesh);
        assert_eq!(q.non_finite_vertex_count, 1);
        assert_eq!(q.invalid_index_count, 1);
    }

    #[test]
    fn validity_ignores_session_seq_alone() {
        let tol = ToleranceProfile::current();
        let snap = GeometrySnapshot {
            body_id: BodyId(1),
            brep_content_id: Some(BrepContentId::from_brep_text("BREP").unwrap()),
            feature_epoch: GeometryEpoch::of_test(42),
            session_derivation_seq: SessionDerivationSeq(1),
            tolerance_profile_id: tol.profile_id,
        };
        let profile = TessellationProfile::medium();
        let mut derived = DerivedMesh {
            mesh_id: MeshId(10),
            source_body_id: BodyId(1),
            source_brep_content_id: snap.brep_content_id.unwrap(),
            source_feature_epoch: snap.feature_epoch,
            source_session_derivation_seq: SessionDerivationSeq(1),
            source_tolerance_profile_id: tol.profile_id,
            tessellation: profile,
            quality: MeshQualityReport::inspect(&RenderMeshData {
                id: MeshId(10),
                cad_body_id: BodyId(1),
                cad_face_id: None,
                vertices: vec![DVec3::ZERO, DVec3::X, DVec3::Y],
                normals: vec![DVec3::Z; 3],
                indices: vec![0, 1, 2],
            }),
            geometry: RenderMeshData {
                id: MeshId(10),
                cad_body_id: BodyId(1),
                cad_face_id: None,
                vertices: vec![DVec3::ZERO, DVec3::X, DVec3::Y],
                normals: vec![DVec3::Z; 3],
                indices: vec![0, 1, 2],
            },
        };
        let mut snap2 = snap.clone();
        snap2.session_derivation_seq = SessionDerivationSeq(99);
        assert_eq!(
            derived.assess_validity(&snap2, &profile),
            MeshValidity::Current
        );

        derived.source_feature_epoch = GeometryEpoch::of_test(7);
        assert_eq!(
            derived.assess_validity(&snap2, &profile),
            MeshValidity::StaleFeatureEpoch
        );
    }

    #[test]
    fn missing_brep_id_is_not_current() {
        let tol = ToleranceProfile::current();
        let snap = GeometrySnapshot {
            body_id: BodyId(1),
            brep_content_id: None,
            feature_epoch: GeometryEpoch::of_test(1),
            session_derivation_seq: SessionDerivationSeq(0),
            tolerance_profile_id: tol.profile_id,
        };
        let profile = TessellationProfile::medium();
        let derived = DerivedMesh {
            mesh_id: MeshId(1),
            source_body_id: BodyId(1),
            source_brep_content_id: BrepContentId::from_brep_text("x").unwrap(),
            source_feature_epoch: GeometryEpoch::of_test(1),
            source_session_derivation_seq: SessionDerivationSeq(0),
            source_tolerance_profile_id: tol.profile_id,
            tessellation: profile,
            quality: MeshQualityReport::inspect(&RenderMeshData {
                id: MeshId(1),
                cad_body_id: BodyId(1),
                cad_face_id: None,
                vertices: vec![DVec3::ZERO, DVec3::X, DVec3::Y],
                normals: vec![DVec3::Z; 3],
                indices: vec![0, 1, 2],
            }),
            geometry: RenderMeshData {
                id: MeshId(1),
                cad_body_id: BodyId(1),
                cad_face_id: None,
                vertices: vec![DVec3::ZERO, DVec3::X, DVec3::Y],
                normals: vec![DVec3::Z; 3],
                indices: vec![0, 1, 2],
            },
        };
        assert_eq!(
            derived.assess_validity(&snap, &profile),
            MeshValidity::MissingSourceIdentity
        );
    }
}

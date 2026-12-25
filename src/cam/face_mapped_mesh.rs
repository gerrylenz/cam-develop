//! Phase 14.35.2 — Face-mapped tessellation with explicit BRepMesh parameters.
//!
//! **B-Rep remains authoritative.** This is an *additional*, explicitly invoked
//! derivation path next to [`crate::cam::derived_mesh`]. No productive caller
//! (CAM strategies, render, coverage, 14.28 collision authority) uses it.
//!
//! Chain: `B-Rep (OcctShapeHandle) → GeometrySnapshot → TessellationProfileV2 →
//! project bridge (native/occt_mesh.hxx, BRepMesh_IncrementalMesh with explicit
//! linear/angular/relative) → FaceMappedDerivedMesh {faces, mapping report}`.
//!
//! Face references are `TopExp_Explorer(TopAbs_FACE)` indices of the concrete
//! B-Rep identified by `BrepContentId`. They are **not** stable FaceIds across
//! edits; a mapping is never valid for another `BrepContentId`.

#[cfg(test)]
use crate::cad::geometry::{OcctShapeHandle, RenderMeshData};
#[cfg(test)]
use crate::cad::occt_cyl::mesh_brep_faces_raw;
#[cfg(test)]
use crate::cad::tessellation::TessellationQuality;
#[cfg(test)]
use crate::cam::derived_mesh::MeshQualityReport;
#[cfg(test)]
use crate::cam::derived_mesh::{MeshValidity, OCCT_IMPLICIT_ANGULAR_DEFLECTION_RAD};
#[cfg(test)]
use crate::cam::geometry_snapshot::{BrepContentId, FeatureEpoch, SessionDerivationSeq, ToleranceProfileId};
#[cfg(test)]
use crate::cam::geometry_snapshot::GeometrySnapshot;
#[cfg(test)]
use crate::cam::identity_hash::IdentityDigest;
#[cfg(test)]
use crate::cam::identity_hash::CanonicalHasher;
#[cfg(test)]
use crate::scene::object_id::{BodyId, MeshId};
use glam::DVec3;
use serde::{Deserialize, Serialize};
#[cfg(test)]
use std::path::Path;

#[cfg(test)]
/// Profile schema version of [`TessellationProfileV2`].
pub const TESSELLATION_PROFILE_V2_VERSION: u32 = 2;
#[cfg(test)]
/// Must equal `CAM_MESH_BRIDGE_VERSION` in `native/occt_mesh.hxx`.
pub const FACE_MESH_BRIDGE_VERSION: u32 = 1;
/// OCCT `Precision::Confusion()` — BRepMesh rejects smaller linear deflections.
#[cfg(test)]
pub const OCCT_MIN_LINEAR_DEFLECTION: f64 = 1e-7;
/// OCCT `Precision::Angular()` — BRepMesh rejects smaller angular deflections.
#[cfg(test)]
pub const OCCT_MIN_ANGULAR_DEFLECTION: f64 = 1e-12;
/// Project validation rule (not an OCCT limit): angular deflection ≤ π.
#[cfg(test)]
pub const PROJECT_MAX_ANGULAR_DEFLECTION: f64 = std::f64::consts::PI;

const HEADER_LEN: usize = 23;

// =============================================================================
// Parameters and profile
// =============================================================================

/// Explicit tessellation request parameters (passed 1:1 to `BRepMesh_IncrementalMesh`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[cfg(test)]
pub struct TessellationParams {
    /// `theLinDeflection`. Absolute [mm] if `relative == false`; otherwise a
    /// factor OCCT scales per edge/face by its bounding box (see audit).
    pub linear_deflection: f64,
    /// `theAngDeflection` [rad].
    pub angular_deflection: f64,
    /// `isRelative`.
    pub relative: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum TessellationParamError {
    NonFiniteLinear(f64),
    LinearBelowOcctMinimum { value: f64, min: f64 },
    NonFiniteAngular(f64),
    AngularOutOfRange { value: f64, min: f64, max: f64 },
}

impl std::fmt::Display for TessellationParamError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}

#[cfg(test)]
impl TessellationParams {
    /// Strict validation — never corrects values silently.
    #[cfg(test)]
    pub fn validate(&self) -> Result<(), TessellationParamError> {
        let l = self.linear_deflection;
        if !l.is_finite() {
            return Err(TessellationParamError::NonFiniteLinear(l));
        }
        if l < OCCT_MIN_LINEAR_DEFLECTION {
            return Err(TessellationParamError::LinearBelowOcctMinimum {
                value: l,
                min: OCCT_MIN_LINEAR_DEFLECTION,
            });
        }
        let a = self.angular_deflection;
        if !a.is_finite() {
            return Err(TessellationParamError::NonFiniteAngular(a));
        }
        if !(OCCT_MIN_ANGULAR_DEFLECTION..=PROJECT_MAX_ANGULAR_DEFLECTION).contains(&a) {
            return Err(TessellationParamError::AngularOutOfRange {
                value: a,
                min: OCCT_MIN_ANGULAR_DEFLECTION,
                max: PROJECT_MAX_ANGULAR_DEFLECTION,
            });
        }
        Ok(())
    }
}

/// Identity of the tessellator implementation (part of the profile identity).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct TessellatorIdentity {
    /// OCCT version the bridge is compiled against (major, minor, maintenance).
    pub occt_version: (u32, u32, u32),
    pub bridge_version: u32,
}

impl TessellatorIdentity {
    #[cfg(test)]
    /// Compile-time OCCT version (`CAM_OCCT_VERSION` from build.rs); verified at
    /// runtime against the bridge header on every derivation.
    pub fn current() -> Self {
        Self {
            occt_version: parse_occt_version(env!("CAM_OCCT_VERSION")),
            bridge_version: FACE_MESH_BRIDGE_VERSION,
        }
    }
}

#[cfg(test)]
fn parse_occt_version(s: &str) -> (u32, u32, u32) {
    let mut it = s
        .trim()
        .split('.')
        .map(|p| p.parse::<u32>().unwrap_or(u32::MAX));
    (
        it.next().unwrap_or(u32::MAX),
        it.next().unwrap_or(u32::MAX),
        it.next().unwrap_or(u32::MAX),
    )
}

/// Deterministic, version-stable (blake3) identity of a [`TessellationProfileV2`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[cfg(test)]
pub struct TessellationProfileV2Id(pub IdentityDigest);

/// Version 2 tessellation profile: all parameters explicit and effective.
///
/// Identity covers `linear`, `angular`, `relative`, `fresh_triangulation`,
/// OCCT version and bridge version. Independent of [`TessellationProfile`] v1
/// (v1 ids/semantics unchanged).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[cfg(test)]
pub struct TessellationProfileV2 {
    pub profile_id: TessellationProfileV2Id,
    pub profile_version: u32,
    pub params: TessellationParams,
    /// `true`: `BRepTools::Clean` before meshing → result depends only on the
    /// profile. `false`: like legacy — OCCT may reuse triangulations already
    /// stored in the B-Rep (`CleanModel` is forced off by BRepMesh).
    pub fresh_triangulation: bool,
    pub tessellator: TessellatorIdentity,
}

#[cfg(test)]
impl TessellationProfileV2 {
    #[cfg(test)]
    pub fn new(
        params: TessellationParams,
        fresh_triangulation: bool,
    ) -> Result<Self, TessellationParamError> {
        Self::with_tessellator(params, fresh_triangulation, TessellatorIdentity::current())
    }

    #[cfg(test)]
    /// Explicit tessellator (used to test identity sensitivity).
    pub fn with_tessellator(
        params: TessellationParams,
        fresh_triangulation: bool,
        tessellator: TessellatorIdentity,
    ) -> Result<Self, TessellationParamError> {
        params.validate()?;
        let mut h = CanonicalHasher::new("TessellationProfile.v2");
        h.u32(TESSELLATION_PROFILE_V2_VERSION);
        h.f64(params.linear_deflection).expect("validated");
        h.f64(params.angular_deflection).expect("validated");
        h.bool(params.relative);
        h.bool(fresh_triangulation);
        h.u32(tessellator.occt_version.0);
        h.u32(tessellator.occt_version.1);
        h.u32(tessellator.occt_version.2);
        h.u32(tessellator.bridge_version);
        Ok(Self {
            profile_id: TessellationProfileV2Id(h.finalize()),
            profile_version: TESSELLATION_PROFILE_V2_VERSION,
            params,
            fresh_triangulation,
            tessellator,
        })
    }

    #[cfg(test)]
    /// Parameters the legacy path (`mesh_shape`) effectively uses for `quality`:
    /// linear = preset, angular = OCCT default 0.5 rad, relative = false, no clean.
    pub fn legacy_equivalent(quality: TessellationQuality) -> Result<Self, TessellationParamError> {
        Self::new(
            TessellationParams {
                linear_deflection: quality.linear_deflection(),
                angular_deflection: OCCT_IMPLICIT_ANGULAR_DEFLECTION_RAD,
                relative: false,
            },
            false,
        )
    }
}

/// `IMeshTools_Parameters` as actually used by OCCT (read back after `initParameters`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EffectiveMeshParameters {
    pub occt_version: (u32, u32, u32),
    pub bridge_version: u32,
    pub deflection: f64,
    pub angle: f64,
    pub relative: bool,
    pub in_parallel: bool,
    pub deflection_interior: f64,
    pub angle_interior: f64,
    pub min_size: f64,
    pub control_surface_deflection: bool,
    /// Always false: `BRepMesh_IncrementalMesh::Perform` forces `CleanModel = false`.
    pub clean_model: bool,
    pub allow_quality_decrease: bool,
    pub internal_vertices_mode: bool,
    pub adjust_min_size: bool,
    pub force_face_deflection: bool,
    /// `BRepTools::Clean` was applied before meshing.
    pub clean_applied: bool,
    /// Faces that already carried a triangulation before meshing (may be reused by OCCT).
    pub pre_triangulated_faces: usize,
    pub is_done: bool,
    pub status_flags: u32,
}

impl EffectiveMeshParameters {
    #[cfg(test)]
    /// Result depends only on the profile (no pre-existing triangulation could be reused).
    pub fn fully_controlled(&self) -> bool {
        self.clean_applied || self.pre_triangulated_faces == 0
    }
}

// =============================================================================
// Raw bridge decoding
// =============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FaceOrientation {
    Forward,
    Reversed,
    Internal,
    External,
}

impl FaceOrientation {
    fn from_code(c: f64) -> Option<Self> {
        match c as i64 {
            0 => Some(Self::Forward),
            1 => Some(Self::Reversed),
            2 => Some(Self::Internal),
            3 => Some(Self::External),
            _ => None,
        }
    }
}

/// One face as returned by the bridge (raw OCCT conventions).
#[derive(Debug, Clone, PartialEq)]
pub struct BridgeFaceRaw {
    pub face_index: i64,
    pub orientation: Option<FaceOrientation>,
    pub triangulated: bool,
    pub pre_existing: bool,
    pub location_identity: bool,
    /// `gp_Trsf` 3×4 row-major (rotation/scale | translation).
    pub location: [f64; 12],
    pub triangulation_deflection: Option<f64>,
    /// Location already applied (same operation as `opencascade::Mesher`).
    pub nodes: Vec<DVec3>,
    /// Legacy convention: un-located face frame, not orientation-corrected.
    pub raw_normals: Vec<DVec3>,
    /// 1-based node ids in `Poly_Triangle` order (not winding-corrected).
    pub raw_triangles: Vec<[i64; 3]>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BridgeMeshRaw {
    pub status: i64,
    pub effective: EffectiveMeshParameters,
    pub faces: Vec<BridgeFaceRaw>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum FaceMeshError {
    MissingBrepIdentity,
    /// Handle content does not hash to the snapshot's `BrepContentId`.
    HandleMismatch,
    InvalidParams(TessellationParamError),
    BrepWrite(String),
    /// Bridge status ≠ 0 (1 read, 2 kernel exception, 3 invalid params, 4 not done).
    Kernel {
        status: i64,
    },
    /// Flat buffer malformed.
    Decode(String),
    /// Bridge reports a different OCCT/bridge version than the profile.
    TessellatorMismatch {
        profile: TessellatorIdentity,
        bridge: (u32, u32, u32, u32),
    },
}

impl std::fmt::Display for FaceMeshError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for FaceMeshError {}

/// Decode the flat bridge buffer. Strict: any inconsistency → `Decode` error.
pub fn decode_bridge_mesh(flat: &[f64]) -> Result<BridgeMeshRaw, FaceMeshError> {
    if flat.len() < HEADER_LEN {
        return Err(FaceMeshError::Decode(format!(
            "header too short: {}",
            flat.len()
        )));
    }
    let status = flat[0] as i64;
    let b = |i: usize| flat[i] >= 0.5;
    let effective = EffectiveMeshParameters {
        occt_version: (flat[2] as u32, flat[3] as u32, flat[4] as u32),
        bridge_version: flat[1] as u32,
        is_done: b(5),
        status_flags: flat[6] as u32,
        pre_triangulated_faces: flat[8] as usize,
        clean_applied: b(9),
        deflection: flat[10],
        angle: flat[11],
        relative: b(12),
        in_parallel: b(13),
        deflection_interior: flat[14],
        angle_interior: flat[15],
        min_size: flat[16],
        control_surface_deflection: b(17),
        clean_model: b(18),
        allow_quality_decrease: b(19),
        internal_vertices_mode: b(20),
        adjust_min_size: b(21),
        force_face_deflection: b(22),
    };
    if status != 0 {
        return Ok(BridgeMeshRaw {
            status,
            effective,
            faces: vec![],
        });
    }
    let n_faces = flat[7] as usize;
    let mut i = HEADER_LEN;
    let mut faces = Vec::with_capacity(n_faces);
    let take = |i: &mut usize, n: usize| -> Result<&[f64], FaceMeshError> {
        let s = flat
            .get(*i..*i + n)
            .ok_or_else(|| FaceMeshError::Decode(format!("truncated at {}", *i)))?;
        *i += n;
        Ok(s)
    };
    for _ in 0..n_faces {
        let h = take(&mut i, 5)?.to_vec();
        let mut location = [0.0; 12];
        location.copy_from_slice(take(&mut i, 12)?);
        let tail = take(&mut i, 3)?.to_vec();
        let (nn, nt) = (tail[1] as usize, tail[2] as usize);
        let triangulated = h[2] >= 0.5;
        if !triangulated && (nn != 0 || nt != 0) {
            return Err(FaceMeshError::Decode(
                "untriangulated face with data".into(),
            ));
        }
        let nodes = take(&mut i, 3 * nn)?
            .chunks_exact(3)
            .map(|c| DVec3::new(c[0], c[1], c[2]))
            .collect();
        let raw_normals = take(&mut i, 3 * nn)?
            .chunks_exact(3)
            .map(|c| DVec3::new(c[0], c[1], c[2]))
            .collect();
        let raw_triangles = take(&mut i, 3 * nt)?
            .chunks_exact(3)
            .map(|c| [c[0] as i64, c[1] as i64, c[2] as i64])
            .collect();
        faces.push(BridgeFaceRaw {
            face_index: h[0] as i64,
            orientation: FaceOrientation::from_code(h[1]),
            triangulated,
            pre_existing: h[3] >= 0.5,
            location_identity: h[4] >= 0.5,
            location,
            triangulation_deflection: triangulated.then_some(tail[0]),
            nodes,
            raw_normals,
            raw_triangles,
        });
    }
    if i != flat.len() {
        return Err(FaceMeshError::Decode(format!(
            "trailing data: {} of {}",
            i,
            flat.len()
        )));
    }
    Ok(BridgeMeshRaw {
        status,
        effective,
        faces,
    })
}

/// Run the bridge on a BREP file (raw output). `strip_face` is a test hook.
#[cfg(test)]
pub fn tessellate_brep_file_raw(
    path: &Path,
    profile: &TessellationProfileV2,
    strip_face: Option<u32>,
) -> Result<BridgeMeshRaw, FaceMeshError> {
    profile
        .params
        .validate()
        .map_err(FaceMeshError::InvalidParams)?;
    let flat = mesh_brep_faces_raw(
        path,
        profile.params.linear_deflection,
        profile.params.angular_deflection,
        profile.params.relative,
        profile.fresh_triangulation,
        strip_face.map_or(-1, |f| f as i32),
    );
    let raw = decode_bridge_mesh(&flat)?;
    if raw.status != 0 {
        return Err(FaceMeshError::Kernel { status: raw.status });
    }
    let e = &raw.effective;
    if e.occt_version != profile.tessellator.occt_version
        || e.bridge_version != profile.tessellator.bridge_version
    {
        return Err(FaceMeshError::TessellatorMismatch {
            profile: profile.tessellator,
            bridge: (
                e.occt_version.0,
                e.occt_version.1,
                e.occt_version.2,
                e.bridge_version,
            ),
        });
    }
    Ok(raw)
}

/// Raw tessellation of a handle (writes a temporary BREP file).
#[cfg(test)]
pub fn tessellate_handle_raw(
    handle: &OcctShapeHandle,
    profile: &TessellationProfileV2,
    strip_face: Option<u32>,
) -> Result<BridgeMeshRaw, FaceMeshError> {
    if !handle.is_present() {
        return Err(FaceMeshError::MissingBrepIdentity);
    }
    let dir = tempfile::tempdir().map_err(|e| FaceMeshError::BrepWrite(e.to_string()))?;
    let path = dir.path().join("face_mesh.brep");
    std::fs::write(&path, handle.brep_bytes())
        .map_err(|e| FaceMeshError::BrepWrite(e.to_string()))?;
    tessellate_brep_file_raw(&path, profile, strip_face)
}

// =============================================================================
// Face-mapped mesh
// =============================================================================

/// Per-face slice of the shared vertex/index buffers (no per-face copies).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg(test)]
pub struct FaceMeshData {
    /// Explorer index in the B-Rep identified by the mesh's `BrepContentId`.
    pub face_index: u32,
    pub orientation: FaceOrientation,
    pub triangulated: bool,
    pub pre_existing_triangulation: bool,
    pub location_identity: bool,
    pub location: [f64; 12],
    pub triangulation_deflection: Option<f64>,
    pub vertex_start: u32,
    pub vertex_count: u32,
    pub triangle_start: u32,
    pub triangle_count: u32,
    pub aabb_min: Option<[f64; 3]>,
    pub aabb_max: Option<[f64; 3]>,
}

/// Normal convention of [`FaceMappedDerivedMesh::geometry`] normals.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg(test)]
pub enum NormalConvention {
    /// Rotated by the face location, negated for `Reversed` faces → outward for
    /// a correctly oriented solid; consistent with the corrected winding.
    OrientedWorld,
}

/// Validation of the triangle→face mapping.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Default)]
#[cfg(test)]
pub struct FaceMappingReport {
    pub brep_face_count: usize,
    pub triangulated_faces: usize,
    pub untriangulated_faces: usize,
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub mapped_triangles: usize,
    pub unmapped_triangles: usize,
    pub multiply_mapped_triangles: usize,
    pub invalid_face_references: usize,
    /// Triangles referencing vertices outside their own face's vertex range.
    pub invalid_triangle_indices: usize,
    pub internal_or_external_faces: usize,
    /// Triangles whose geometric normal opposes the mean oriented vertex normal.
    pub winding_normal_disagreements: usize,
    /// Mapping complete: every triangle mapped exactly once, all references valid,
    /// every B-Rep face triangulated.
    pub complete: bool,
}

#[cfg(test)]
/// Validate face slices against buffer sizes (pure; used for real and synthetic data).
pub fn validate_face_mapping(
    faces: &[FaceMeshData],
    brep_face_count: usize,
    vertex_count: usize,
    indices: &[u32],
) -> FaceMappingReport {
    let n_tri = indices.len() / 3;
    let mut cover = vec![0u32; n_tri];
    let mut seen_face = vec![false; brep_face_count];
    let mut rep = FaceMappingReport {
        brep_face_count,
        vertex_count,
        triangle_count: n_tri,
        ..Default::default()
    };
    for f in faces {
        if (f.face_index as usize) >= brep_face_count || seen_face[f.face_index as usize] {
            rep.invalid_face_references += 1;
        } else {
            seen_face[f.face_index as usize] = true;
        }
        if matches!(
            f.orientation,
            FaceOrientation::Internal | FaceOrientation::External
        ) {
            rep.internal_or_external_faces += 1;
        }
        if f.triangulated {
            rep.triangulated_faces += 1;
        } else {
            rep.untriangulated_faces += 1;
        }
        let vr = f.vertex_start as usize..(f.vertex_start as usize + f.vertex_count as usize);
        for t in f.triangle_start as usize..(f.triangle_start as usize + f.triangle_count as usize)
        {
            if t >= n_tri {
                rep.invalid_triangle_indices += 1;
                continue;
            }
            cover[t] += 1;
            if indices[3 * t..3 * t + 3]
                .iter()
                .any(|&v| !vr.contains(&(v as usize)) || v as usize >= vertex_count)
            {
                rep.invalid_triangle_indices += 1;
            }
        }
    }
    // B-Rep faces without any slice at all count as untriangulated.
    rep.untriangulated_faces += seen_face.iter().filter(|s| !**s).count();
    for c in cover {
        match c {
            0 => rep.unmapped_triangles += 1,
            1 => rep.mapped_triangles += 1,
            _ => rep.multiply_mapped_triangles += 1,
        }
    }
    rep.complete = rep.unmapped_triangles == 0
        && rep.multiply_mapped_triangles == 0
        && rep.invalid_face_references == 0
        && rep.invalid_triangle_indices == 0
        && rep.untriangulated_faces == 0
        && n_tri > 0;
    rep
}

/// Face-mapped derived mesh (Phase 14.35.2). Shared buffers + per-face slices.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg(test)]
pub struct FaceMappedDerivedMesh {
    pub mesh_id: MeshId,
    pub source_body_id: BodyId,
    pub source_brep_content_id: BrepContentId,
    pub source_feature_epoch: FeatureEpoch,
    pub source_session_derivation_seq: SessionDerivationSeq,
    pub source_tolerance_profile_id: ToleranceProfileId,
    pub profile: TessellationProfileV2,
    pub effective: EffectiveMeshParameters,
    /// Vertices (location applied), oriented normals, winding-corrected indices.
    pub geometry: RenderMeshData,
    pub normal_convention: NormalConvention,
    pub faces: Vec<FaceMeshData>,
    pub mapping: FaceMappingReport,
    pub quality: MeshQualityReport,
}

#[cfg(test)]
impl FaceMappedDerivedMesh {
    #[cfg(test)]
    /// Face (explorer index) of triangle `t`, via the contiguous slices.
    pub fn face_of_triangle(&self, t: u32) -> Option<u32> {
        let k = self
            .faces
            .partition_point(|f| f.triangle_start + f.triangle_count <= t);
        let f = self.faces.get(k)?;
        (f.triangle_count > 0 && f.triangle_start <= t && t < f.triangle_start + f.triangle_count)
            .then_some(f.face_index)
    }

    #[cfg(test)]
    pub fn is_face_mapping_complete(&self) -> bool {
        self.mapping.complete
    }

    #[cfg(test)]
    /// Same rules as [`crate::cam::derived_mesh::DerivedMesh::assess_validity`];
    /// profile comparison by V2 identity. `SessionDerivationSeq` is ignored.
    pub fn assess_validity(
        &self,
        current: &GeometrySnapshot,
        requested: &TessellationProfileV2,
    ) -> MeshValidity {
        let Some(id) = current.brep_content_id else {
            return MeshValidity::MissingSourceIdentity;
        };
        if self.source_body_id != current.body_id {
            return MeshValidity::BodyMismatch;
        }
        if id != self.source_brep_content_id {
            return MeshValidity::StaleBrep;
        }
        if !self
            .source_feature_epoch
            .is_compatible(current.feature_epoch)
        {
            return MeshValidity::StaleFeatureEpoch;
        }
        if self.profile.profile_id != requested.profile_id {
            return MeshValidity::StaleTessellationProfile;
        }
        MeshValidity::Current
    }

    #[cfg(test)]
    /// Approximate bytes of the mapping metadata (excluding shared buffers).
    pub fn mapping_bytes(&self) -> usize {
        self.faces.len() * std::mem::size_of::<FaceMeshData>()
    }
}

#[cfg(test)]
/// Assemble shared buffers from raw bridge output.
///
/// * vertices: concatenated per face (explorer order), location applied by the bridge,
/// * indices: `Forward` → (a,b,c), otherwise (c,b,a) — **identical rule to
///   `opencascade::Mesher`**, so the index buffer equals the legacy buffer,
/// * normals: raw normal rotated by the location's linear part, negated for
///   `Reversed` faces (`NormalConvention::OrientedWorld`).
pub fn assemble(
    raw: &BridgeMeshRaw,
    body_id: BodyId,
    mesh_id: MeshId,
) -> (RenderMeshData, Vec<FaceMeshData>) {
    let mut vertices = Vec::new();
    let mut normals = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    let mut faces = Vec::with_capacity(raw.faces.len());
    for f in &raw.faces {
        let v0 = vertices.len() as u32;
        let t0 = (indices.len() / 3) as u32;
        let reversed = f.orientation == Some(FaceOrientation::Reversed);
        let m = &f.location;
        for (p, n) in f.nodes.iter().zip(&f.raw_normals) {
            vertices.push(*p);
            // Identity location: keep the OCCT normal bits unchanged (no re-normalisation).
            let rn = if f.location_identity {
                *n
            } else {
                DVec3::new(
                    m[0] * n.x + m[1] * n.y + m[2] * n.z,
                    m[4] * n.x + m[5] * n.y + m[6] * n.z,
                    m[8] * n.x + m[9] * n.y + m[10] * n.z,
                )
                .normalize_or_zero()
            };
            normals.push(if reversed { -rn } else { rn });
        }
        let forward = f.orientation == Some(FaceOrientation::Forward);
        for t in &f.raw_triangles {
            let (a, b, c) = (t[0] - 1, t[1] - 1, t[2] - 1);
            let tri = if forward { [a, b, c] } else { [c, b, a] };
            for k in tri {
                // Out-of-range ids are kept as u32::MAX so validation detects them.
                let idx = if k >= 0 && (k as usize) < f.nodes.len() {
                    v0 + k as u32
                } else {
                    u32::MAX
                };
                indices.push(idx);
            }
        }
        let (aabb_min, aabb_max) = if f.nodes.is_empty() {
            (None, None)
        } else {
            let mut mn = f.nodes[0];
            let mut mx = f.nodes[0];
            for p in &f.nodes {
                mn = mn.min(*p);
                mx = mx.max(*p);
            }
            (Some(mn.to_array()), Some(mx.to_array()))
        };
        faces.push(FaceMeshData {
            face_index: f.face_index.max(0) as u32,
            orientation: f.orientation.unwrap_or(FaceOrientation::Internal),
            triangulated: f.triangulated,
            pre_existing_triangulation: f.pre_existing,
            location_identity: f.location_identity,
            location: f.location,
            triangulation_deflection: f.triangulation_deflection,
            vertex_start: v0,
            vertex_count: f.nodes.len() as u32,
            triangle_start: t0,
            triangle_count: f.raw_triangles.len() as u32,
            aabb_min,
            aabb_max,
        });
    }
    (
        RenderMeshData {
            id: mesh_id,
            cad_body_id: body_id,
            cad_face_id: None,
            vertices,
            normals,
            indices,
        },
        faces,
    )
}

#[cfg(test)]
/// Legacy-layout assembly (raw normals, legacy winding) — for equivalence checks only.
pub fn assemble_legacy_layout(
    raw: &BridgeMeshRaw,
    body_id: BodyId,
    mesh_id: MeshId,
) -> RenderMeshData {
    let (mut geo, _) = assemble(raw, body_id, mesh_id);
    geo.normals = raw
        .faces
        .iter()
        .flat_map(|f| f.raw_normals.iter().copied())
        .collect();
    geo
}

#[cfg(test)]
fn winding_disagreements(geo: &RenderMeshData) -> usize {
    let mut n = 0;
    for t in geo.indices.chunks_exact(3) {
        if t.iter().any(|&i| i as usize >= geo.vertices.len()) {
            continue;
        }
        let (a, b, c) = (
            geo.vertices[t[0] as usize],
            geo.vertices[t[1] as usize],
            geo.vertices[t[2] as usize],
        );
        let g = (b - a).cross(c - a);
        if g.length_squared() < 1e-24 {
            continue;
        }
        let s =
            geo.normals[t[0] as usize] + geo.normals[t[1] as usize] + geo.normals[t[2] as usize];
        if g.dot(s) < 0.0 {
            n += 1;
        }
    }
    n
}

#[cfg(test)]
/// Build the face-mapped mesh from raw bridge output (no OCCT call).
pub fn build_face_mapped_mesh(
    source: &GeometrySnapshot,
    brep_id: BrepContentId,
    profile: &TessellationProfileV2,
    raw: &BridgeMeshRaw,
    mesh_id: MeshId,
) -> FaceMappedDerivedMesh {
    let (geometry, faces) = assemble(raw, source.body_id, mesh_id);
    let mut mapping = validate_face_mapping(
        &faces,
        raw.faces.len(),
        geometry.vertices.len(),
        &geometry.indices,
    );
    mapping.winding_normal_disagreements = winding_disagreements(&geometry);
    let quality = MeshQualityReport::inspect(&geometry);
    FaceMappedDerivedMesh {
        mesh_id,
        source_body_id: source.body_id,
        source_brep_content_id: brep_id,
        source_feature_epoch: source.feature_epoch,
        source_session_derivation_seq: source.session_derivation_seq,
        source_tolerance_profile_id: source.tolerance_profile_id,
        profile: *profile,
        effective: raw.effective,
        geometry,
        normal_convention: NormalConvention::OrientedWorld,
        faces,
        mapping,
        quality,
    }
}

#[cfg(test)]
/// Central façade: explicit-parameter, face-mapped tessellation of a body.
///
/// Fail-closed: requires `BrepContentId` and that `handle` hashes to it.
/// An incomplete mapping is **returned** (with `mapping.complete == false`) so
/// it can be diagnosed; consumers must check [`FaceMappedDerivedMesh::is_face_mapping_complete`].
pub fn derive_face_mapped_mesh(
    source: &GeometrySnapshot,
    handle: &OcctShapeHandle,
    profile: &TessellationProfileV2,
    mesh_id: MeshId,
) -> Result<FaceMappedDerivedMesh, FaceMeshError> {
    derive_face_mapped_mesh_impl(source, handle, profile, mesh_id, None)
}

#[cfg(test)]
pub(crate) fn derive_face_mapped_mesh_impl(
    source: &GeometrySnapshot,
    handle: &OcctShapeHandle,
    profile: &TessellationProfileV2,
    mesh_id: MeshId,
    strip_face: Option<u32>,
) -> Result<FaceMappedDerivedMesh, FaceMeshError> {
    let brep_id = source
        .brep_content_id
        .ok_or(FaceMeshError::MissingBrepIdentity)?;
    if BrepContentId::from_brep_text(handle.brep_bytes()) != Some(brep_id) {
        return Err(FaceMeshError::HandleMismatch);
    }
    let raw = tessellate_handle_raw(handle, profile, strip_face)?;
    Ok(build_face_mapped_mesh(
        source, brep_id, profile, &raw, mesh_id,
    ))
}

// =============================================================================
// Legacy equivalence
// =============================================================================

/// Comparison of the bridge against the legacy `mesh_shape` output.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg(test)]
pub struct LegacyEquivalence {
    pub legacy_vertices: usize,
    pub bridge_vertices: usize,
    pub legacy_triangles: usize,
    pub bridge_triangles: usize,
    /// Every coordinate bit pattern identical, same order.
    pub vertices_bitwise_equal: bool,
    /// Index buffers identical (same order).
    pub indices_equal: bool,
    /// Legacy normals vs bridge raw normals (legacy convention), bitwise.
    pub raw_normals_bitwise_equal: bool,
    /// Vertices whose oriented normal differs from the legacy normal.
    pub oriented_normals_differing: usize,
    pub aabb_equal: bool,
    /// Sorted multiset of vertex bit patterns equal (order-independent).
    pub vertex_multiset_equal: bool,
    pub max_abs_vertex_diff: Option<f64>,
}

#[cfg(test)]
pub fn compare_with_legacy(
    legacy: &RenderMeshData,
    bridge_legacy_layout: &RenderMeshData,
    bridge_oriented: &RenderMeshData,
) -> LegacyEquivalence {
    let bits = |v: &DVec3| [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()];
    let same_len = legacy.vertices.len() == bridge_legacy_layout.vertices.len();
    let vertices_bitwise_equal = same_len
        && legacy
            .vertices
            .iter()
            .zip(&bridge_legacy_layout.vertices)
            .all(|(a, b)| bits(a) == bits(b));
    let raw_normals_bitwise_equal = legacy.normals.len() == bridge_legacy_layout.normals.len()
        && legacy
            .normals
            .iter()
            .zip(&bridge_legacy_layout.normals)
            .all(|(a, b)| bits(a) == bits(b));
    let oriented_normals_differing = legacy
        .normals
        .iter()
        .zip(&bridge_oriented.normals)
        .filter(|(a, b)| bits(a) != bits(b))
        .count();
    let aabb = |g: &RenderMeshData| {
        g.vertices
            .iter()
            .fold(None, |acc: Option<(DVec3, DVec3)>, v| {
                Some(acc.map_or((*v, *v), |(mn, mx)| (mn.min(*v), mx.max(*v))))
            })
    };
    let mut la: Vec<_> = legacy.vertices.iter().map(bits).collect();
    let mut lb: Vec<_> = bridge_legacy_layout.vertices.iter().map(bits).collect();
    la.sort_unstable();
    lb.sort_unstable();
    let max_abs_vertex_diff = same_len.then(|| {
        legacy
            .vertices
            .iter()
            .zip(&bridge_legacy_layout.vertices)
            .map(|(a, b)| (*a - *b).abs().max_element())
            .fold(0.0, f64::max)
    });
    LegacyEquivalence {
        legacy_vertices: legacy.vertices.len(),
        bridge_vertices: bridge_legacy_layout.vertices.len(),
        legacy_triangles: legacy.indices.len() / 3,
        bridge_triangles: bridge_legacy_layout.indices.len() / 3,
        vertices_bitwise_equal,
        indices_equal: legacy.indices == bridge_legacy_layout.indices,
        raw_normals_bitwise_equal,
        oriented_normals_differing,
        aabb_equal: aabb(legacy) == aabb(bridge_legacy_layout),
        vertex_multiset_equal: la == lb,
        max_abs_vertex_diff,
    }
}

// =============================================================================
// Mesh topology helpers (crack diagnostics)
// =============================================================================

#[cfg(test)]
/// Boundary/non-manifold edge counts after welding vertices with identical
/// coordinate bit patterns (exact) — no tolerance.
pub fn welded_edge_topology(geo: &RenderMeshData) -> (usize, usize) {
    use std::collections::BTreeMap;
    let mut weld: BTreeMap<[u64; 3], u32> = BTreeMap::new();
    let mut map = Vec::with_capacity(geo.vertices.len());
    for v in &geo.vertices {
        let k = [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()];
        let next = weld.len() as u32;
        map.push(*weld.entry(k).or_insert(next));
    }
    let mut edges: BTreeMap<(u32, u32), u32> = BTreeMap::new();
    for t in geo.indices.chunks_exact(3) {
        if t.iter().any(|&i| i as usize >= map.len()) {
            continue;
        }
        let w = [map[t[0] as usize], map[t[1] as usize], map[t[2] as usize]];
        for (a, b) in [(w[0], w[1]), (w[1], w[2]), (w[2], w[0])] {
            if a == b {
                continue;
            }
            *edges.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    let boundary = edges.values().filter(|&&c| c == 1).count();
    let non_manifold = edges.values().filter(|&&c| c > 2).count();
    (boundary, non_manifold)
}

#[cfg(test)]
/// Signed volume (divergence theorem); positive for outward winding of a closed mesh.
pub fn signed_volume(geo: &RenderMeshData) -> f64 {
    geo.indices
        .chunks_exact(3)
        .filter(|t| t.iter().all(|&i| (i as usize) < geo.vertices.len()))
        .map(|t| {
            let (a, b, c) = (
                geo.vertices[t[0] as usize],
                geo.vertices[t[1] as usize],
                geo.vertices[t[2] as usize],
            );
            a.dot(b.cross(c)) / 6.0
        })
        .sum()
}

#[cfg(test)]
mod unit_tests {
    use super::*;

    fn face(idx: u32, vs: u32, vc: u32, ts: u32, tc: u32) -> FaceMeshData {
        FaceMeshData {
            face_index: idx,
            orientation: FaceOrientation::Forward,
            triangulated: tc > 0,
            pre_existing_triangulation: false,
            location_identity: true,
            location: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            triangulation_deflection: Some(0.1),
            vertex_start: vs,
            vertex_count: vc,
            triangle_start: ts,
            triangle_count: tc,
            aabb_min: None,
            aabb_max: None,
        }
    }

    fn params(l: f64, a: f64, r: bool) -> TessellationParams {
        TessellationParams {
            linear_deflection: l,
            angular_deflection: a,
            relative: r,
        }
    }

    #[test]
    fn param_validation_strict() {
        assert!(params(0.1, 0.5, false).validate().is_ok());
        assert!(matches!(
            params(f64::NAN, 0.5, false).validate(),
            Err(TessellationParamError::NonFiniteLinear(_))
        ));
        assert!(matches!(
            params(f64::INFINITY, 0.5, false).validate(),
            Err(TessellationParamError::NonFiniteLinear(_))
        ));
        assert!(matches!(
            params(0.0, 0.5, false).validate(),
            Err(TessellationParamError::LinearBelowOcctMinimum { .. })
        ));
        assert!(matches!(
            params(-1.0, 0.5, false).validate(),
            Err(TessellationParamError::LinearBelowOcctMinimum { .. })
        ));
        assert!(matches!(
            params(0.1, f64::NAN, false).validate(),
            Err(TessellationParamError::NonFiniteAngular(_))
        ));
        assert!(matches!(
            params(0.1, f64::NEG_INFINITY, false).validate(),
            Err(TessellationParamError::NonFiniteAngular(_))
        ));
        assert!(matches!(
            params(0.1, 0.0, false).validate(),
            Err(TessellationParamError::AngularOutOfRange { .. })
        ));
        assert!(matches!(
            params(0.1, 4.0, false).validate(),
            Err(TessellationParamError::AngularOutOfRange { .. })
        ));
        // No silent correction: error carries the original value.
        assert_eq!(
            params(0.0, 0.5, false).validate(),
            Err(TessellationParamError::LinearBelowOcctMinimum {
                value: 0.0,
                min: OCCT_MIN_LINEAR_DEFLECTION
            })
        );
    }

    #[test]
    fn profile_identity_sensitivity() {
        let base = TessellationProfileV2::new(params(0.1, 0.5, false), true).unwrap();
        let same = TessellationProfileV2::new(params(0.1, 0.5, false), true).unwrap();
        assert_eq!(base.profile_id, same.profile_id);
        for other in [
            TessellationProfileV2::new(params(0.2, 0.5, false), true).unwrap(),
            TessellationProfileV2::new(params(0.1, 0.25, false), true).unwrap(),
            TessellationProfileV2::new(params(0.1, 0.5, true), true).unwrap(),
            TessellationProfileV2::new(params(0.1, 0.5, false), false).unwrap(),
            TessellationProfileV2::with_tessellator(
                params(0.1, 0.5, false),
                true,
                TessellatorIdentity {
                    occt_version: (7, 9, 0),
                    bridge_version: FACE_MESH_BRIDGE_VERSION,
                },
            )
            .unwrap(),
            TessellationProfileV2::with_tessellator(
                params(0.1, 0.5, false),
                true,
                TessellatorIdentity {
                    occt_version: TessellatorIdentity::current().occt_version,
                    bridge_version: 99,
                },
            )
            .unwrap(),
        ] {
            assert_ne!(base.profile_id, other.profile_id, "{other:?}");
        }
        assert!(TessellationProfileV2::new(params(f64::NAN, 0.5, false), true).is_err());
        let leg = TessellationProfileV2::legacy_equivalent(TessellationQuality::Medium).unwrap();
        assert_eq!(leg.params, params(0.1, 0.5, false));
        assert!(!leg.fresh_triangulation);
        assert_eq!(
            TessellatorIdentity::current().occt_version,
            parse_occt_version(env!("CAM_OCCT_VERSION"))
        );
    }

    #[test]
    fn mapping_complete_and_defects_detected() {
        // 2 faces, 2 triangles each, 4 vertices each.
        let idx: Vec<u32> = vec![0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7];
        let ok = vec![face(0, 0, 4, 0, 2), face(1, 4, 4, 2, 2)];
        let r = validate_face_mapping(&ok, 2, 8, &idx);
        assert!(r.complete, "{r:?}");
        assert_eq!(
            (
                r.mapped_triangles,
                r.unmapped_triangles,
                r.multiply_mapped_triangles
            ),
            (4, 0, 0)
        );
        // Unmapped triangle.
        let r = validate_face_mapping(&[face(0, 0, 4, 0, 2), face(1, 4, 4, 2, 1)], 2, 8, &idx);
        assert_eq!(r.unmapped_triangles, 1);
        assert!(!r.complete);
        // Double mapping.
        let r = validate_face_mapping(&[face(0, 0, 4, 0, 3), face(1, 4, 4, 2, 2)], 2, 8, &idx);
        assert_eq!(r.multiply_mapped_triangles, 1);
        assert!(r.invalid_triangle_indices >= 1); // tri 2 uses vertices outside face 0
        assert!(!r.complete);
        // Invalid / duplicate face reference.
        let r = validate_face_mapping(&[face(0, 0, 4, 0, 2), face(5, 4, 4, 2, 2)], 2, 8, &idx);
        assert_eq!(r.invalid_face_references, 1);
        assert_eq!(r.untriangulated_faces, 1); // face 1 never seen
        let r = validate_face_mapping(&[face(0, 0, 4, 0, 2), face(0, 4, 4, 2, 2)], 2, 8, &idx);
        assert_eq!(r.invalid_face_references, 1);
        assert!(!r.complete);
        // Invalid vertex index.
        let mut bad = idx.clone();
        bad[11] = u32::MAX;
        let r = validate_face_mapping(&ok, 2, 8, &bad);
        assert_eq!(r.invalid_triangle_indices, 1);
        assert!(!r.complete);
        // Untriangulated face.
        let r = validate_face_mapping(
            &[face(0, 0, 4, 0, 4), face(1, 4, 0, 4, 0)],
            2,
            4,
            &idx[..6]
                .iter()
                .chain(&[0, 1, 2, 0, 2, 3])
                .copied()
                .collect::<Vec<_>>(),
        );
        assert_eq!(r.untriangulated_faces, 1);
        assert!(!r.complete);
    }

    #[test]
    fn decode_rejects_malformed() {
        assert!(matches!(
            decode_bridge_mesh(&[0.0; 5]),
            Err(FaceMeshError::Decode(_))
        ));
        let mut h = vec![0.0; HEADER_LEN];
        h[7] = 1.0; // one face announced, none present
        assert!(matches!(
            decode_bridge_mesh(&h),
            Err(FaceMeshError::Decode(_))
        ));
        let mut h2 = vec![0.0; HEADER_LEN];
        h2.push(1.0); // trailing data with 0 faces
        assert!(matches!(
            decode_bridge_mesh(&h2),
            Err(FaceMeshError::Decode(_))
        ));
    }

    #[test]
    fn face_of_triangle_lookup() {
        let idx: Vec<u32> = vec![0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7];
        let faces = vec![
            face(3, 0, 4, 0, 2),
            face(1, 4, 0, 2, 0),
            face(7, 4, 4, 2, 2),
        ];
        let geometry = RenderMeshData {
            id: MeshId(1),
            cad_body_id: BodyId(1),
            cad_face_id: None,
            vertices: vec![DVec3::ZERO; 8],
            normals: vec![DVec3::Z; 8],
            indices: idx,
        };
        let m = FaceMappedDerivedMesh {
            mesh_id: MeshId(1),
            source_body_id: BodyId(1),
            source_brep_content_id: BrepContentId::from_brep_text("x").unwrap(),
            source_feature_epoch: crate::cam::material_side::identity::GeometryEpoch::of_test(1),
            source_session_derivation_seq: SessionDerivationSeq(1),
            source_tolerance_profile_id: crate::cam::geometry_snapshot::ToleranceProfile::current()
                .profile_id,
            profile: TessellationProfileV2::new(params(0.1, 0.5, false), true).unwrap(),
            effective: decode_bridge_mesh(&vec![0.0; HEADER_LEN])
                .unwrap()
                .effective,
            quality: MeshQualityReport::inspect(&geometry),
            geometry,
            normal_convention: NormalConvention::OrientedWorld,
            mapping: FaceMappingReport::default(),
            faces,
        };
        assert_eq!(m.face_of_triangle(0), Some(3));
        assert_eq!(m.face_of_triangle(1), Some(3));
        assert_eq!(m.face_of_triangle(2), Some(7));
        assert_eq!(m.face_of_triangle(3), Some(7));
        assert_eq!(m.face_of_triangle(4), None);
    }

    #[test]
    fn welded_topology_closed_tetra() {
        let v = vec![DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::Z];
        let geo = RenderMeshData {
            id: MeshId(1),
            cad_body_id: BodyId(1),
            cad_face_id: None,
            normals: vec![DVec3::Z; 4],
            vertices: v,
            indices: vec![0, 2, 1, 0, 1, 3, 1, 2, 3, 0, 3, 2],
        };
        assert_eq!(welded_edge_topology(&geo), (0, 0));
        assert!(signed_volume(&geo) > 0.0);
    }
}

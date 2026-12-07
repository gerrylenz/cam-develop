//! Phase 14.34.1 — Geometry Snapshot Fundamentals (identity / provenance only).
//!
//! **B-Rep remains the authoritative geometric truth.** This module does **not**
//! change toolpaths, keepouts, coverage, or collision behaviour. It adds additive
//! identity handles so later mesh/region migrations can bind derived data to:
//! - B-Rep content per body ([`BrepContentId`])
//! - Feature-set version ([`FeatureEpoch`] = [`GeometryEpoch::from_features`])
//! - Session-local derivation counter ([`SessionDerivationSeq`])
//! - Existing tolerance constants ([`ToleranceProfile`])
//!
//! Mapping (existing → role):
//! | Existing | Role here |
//! |----------|-----------|
//! | `GeometryEpoch::from_features` | [`FeatureEpoch`] |
//! | `digest_brep_text` | basis for [`BrepContentId`] |
//! | `IdentityDigest` | digest payload |
//! | Session `geometry_epoch` increments | mirrored as [`SessionDerivationSeq`] |
//! | `VOID_RADIAL_MARGIN_MM`, `FACE_HEIGHT_EPS_MM`, … | [`ToleranceProfile`] |

use crate::cad::tessellation::TessellationQuality;
use crate::cam::identity_hash::{IdentityDigest, digest_brep_text};
use crate::cam::material_side::{FACE_HEIGHT_EPS_MM, GeometryEpoch, VOID_RADIAL_MARGIN_MM};
use crate::scene::object_id::BodyId;
use serde::{Deserialize, Serialize};
use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};

/// Content identity of a body's serialized B-Rep text.
///
/// Built with [`digest_brep_text`]. This is identity of the **serialization**,
/// not a claim of geometric canonicalization across different serializers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct BrepContentId(pub IdentityDigest);

impl BrepContentId {
    /// Digest BREP text. Empty text → `None` (no fake fallback from BodyId/path).
    pub fn from_brep_text(text: &str) -> Option<Self> {
        if text.is_empty() {
            return None;
        }
        Some(Self(digest_brep_text(text)))
    }

    #[cfg(test)]
    pub fn to_hex(&self) -> String {
        self.0.to_hex()
    }
}

/// Feature-geometry version — **alias** of [`GeometryEpoch`] from `from_features`.
///
/// Must not be confused with session derivation counters.
pub type FeatureEpoch = GeometryEpoch;

/// Session-local monotonic derivation sequence (not geometric truth).
///
/// Increments when the session performs a new derivation pass (e.g. toolpath
/// generation). Resets with a new session. Must not be used as a persistent
/// geometry identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub struct SessionDerivationSeq(pub u64);

impl SessionDerivationSeq {
    #[cfg(test)]
    pub fn bump(self) -> Self {
        Self(self.0.saturating_add(1).max(1))
    }
}

/// Stable id for a tolerance profile built from existing constants (no new values).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct ToleranceProfileId(pub u64);

/// Read-only view of existing geometry/CAM tolerances used in the codebase.
///
/// Values are **copied from existing constants** for documentation/identity;
/// CAM algorithms continue to read the original constants directly.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ToleranceProfile {
    pub profile_id: ToleranceProfileId,
    /// Facing axial epsilon — [`FACE_HEIGHT_EPS_MM`].
    pub face_height_eps_mm: f64,
    /// Shared void/keepout radial margin — [`VOID_RADIAL_MARGIN_MM`].
    pub void_radial_margin_mm: f64,
    /// Feed engagement probe epsilon — `toolpath_gen` `ENGAGE_EPS_MM` (0.05).
    pub engage_eps_mm: f64,
    /// Default tessellation linear deflection (Medium quality).
    pub mesh_linear_deflection_mm: f64,
}

/// Documented engagement epsilon (must match `toolpath_gen::ENGAGE_EPS_MM`).
pub const ENGAGE_EPS_MM_DOCUMENTED: f64 = 0.05;

impl Default for ToleranceProfile {
    fn default() -> Self {
        Self::current()
    }
}

impl ToleranceProfile {
    /// Current productive defaults — identical to existing source constants.
    pub fn current() -> Self {
        let face_height_eps_mm = FACE_HEIGHT_EPS_MM;
        let void_radial_margin_mm = VOID_RADIAL_MARGIN_MM;
        let engage_eps_mm = ENGAGE_EPS_MM_DOCUMENTED;
        let mesh_linear_deflection_mm = TessellationQuality::Medium.linear_deflection();
        let profile_id = Self::id_for(
            face_height_eps_mm,
            void_radial_margin_mm,
            engage_eps_mm,
            mesh_linear_deflection_mm,
        );
        Self {
            profile_id,
            face_height_eps_mm,
            void_radial_margin_mm,
            engage_eps_mm,
            mesh_linear_deflection_mm,
        }
    }

    fn id_for(face: f64, void_m: f64, engage: f64, mesh: f64) -> ToleranceProfileId {
        let mut h = DefaultHasher::new();
        "ToleranceProfile.v1".hash(&mut h);
        face.to_bits().hash(&mut h);
        void_m.to_bits().hash(&mut h);
        engage.to_bits().hash(&mut h);
        mesh.to_bits().hash(&mut h);
        ToleranceProfileId(h.finish())
    }
}

/// Per-body identity façade (Phase 14.34.1). Does not alter geometry or CAM math.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct GeometrySnapshot {
    pub body_id: BodyId,
    /// `None` when BREP text missing/empty — never invent a BodyId/path hash.
    pub brep_content_id: Option<BrepContentId>,
    pub feature_epoch: FeatureEpoch,
    pub session_derivation_seq: SessionDerivationSeq,
    pub tolerance_profile_id: ToleranceProfileId,
}

impl GeometrySnapshot {
    pub fn new(
        body_id: BodyId,
        brep_text: Option<&str>,
        feature_epoch: FeatureEpoch,
        session_derivation_seq: SessionDerivationSeq,
        tolerance: &ToleranceProfile,
    ) -> Self {
        let brep_content_id = brep_text.and_then(BrepContentId::from_brep_text);
        Self {
            body_id,
            brep_content_id,
            feature_epoch,
            session_derivation_seq,
            tolerance_profile_id: tolerance.profile_id,
        }
    }

    #[cfg(test)]
    /// True when B-Rep content id is present (serialization digest available).
    pub fn has_brep_identity(&self) -> bool {
        self.brep_content_id.is_some()
    }

    #[cfg(test)]
    /// Stale if feature epoch or B-Rep content changed (session seq alone is not geometry).
    pub fn is_geometry_compatible(&self, other: &Self) -> bool {
        self.body_id == other.body_id
            && self.feature_epoch.is_compatible(other.feature_epoch)
            && self.brep_content_id == other.brep_content_id
            && self.tolerance_profile_id == other.tolerance_profile_id
    }
}

#[cfg(test)]
mod unit_tests {
    use super::*;

    #[test]
    fn empty_brep_yields_no_id() {
        assert!(BrepContentId::from_brep_text("").is_none());
    }

    #[test]
    fn same_text_same_id() {
        let a = BrepContentId::from_brep_text("BREP_DEMO").unwrap();
        let b = BrepContentId::from_brep_text("BREP_DEMO").unwrap();
        assert_eq!(a, b);
    }

    #[test]
    fn different_text_different_id() {
        let a = BrepContentId::from_brep_text("A").unwrap();
        let b = BrepContentId::from_brep_text("B").unwrap();
        assert_ne!(a, b);
    }

    #[test]
    fn tolerance_profile_matches_sources() {
        let p = ToleranceProfile::current();
        assert_eq!(p.face_height_eps_mm, FACE_HEIGHT_EPS_MM);
        assert_eq!(p.void_radial_margin_mm, VOID_RADIAL_MARGIN_MM);
        assert_eq!(p.engage_eps_mm, ENGAGE_EPS_MM_DOCUMENTED);
        assert_eq!(
            p.mesh_linear_deflection_mm,
            TessellationQuality::Medium.linear_deflection()
        );
        let p2 = ToleranceProfile::current();
        assert_eq!(p.profile_id, p2.profile_id);
    }

    #[test]
    fn session_seq_bump_independent_of_feature_epoch() {
        let e = GeometryEpoch(42);
        let s0 = SessionDerivationSeq(0);
        let s1 = s0.bump();
        assert_eq!(e, GeometryEpoch(42));
        assert_eq!(s1.0, 1);
    }
}

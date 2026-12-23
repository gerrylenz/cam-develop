//! Strategy-independent material-side / void kinds (Phase 14.26 Level B).

use serde::{Deserialize, Serialize};

/// Geometric material-side interpretation — **not** a tool clearance verdict.
///
/// Naming avoids redundant synonyms (`PocketVoid` only; no `VoidPocket`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MaterialSideKind {
    /// Confirmed through hole free cross-section.
    ThroughHole,
    /// Confirmed blind hole opening (floor below plane).
    BlindHole,
    /// Matched hole feature with unknown through/blind kind — still a void opening.
    HoleUnknown,
    /// Pocket depression / void in the reference plane.
    PocketVoid,
    /// Protruding boss footprint (raised material; islands cover the boss body).
    Boss,
    /// Raised material island (not a void).
    MaterialIsland,
    /// Material side / topology not proven — fail-closed.
    Uncertain,
    /// No usable geometric evidence at all.
    Unknown,
}

impl MaterialSideKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::ThroughHole => "ThroughHole",
            Self::BlindHole => "BlindHole",
            Self::HoleUnknown => "HoleUnknown",
            Self::PocketVoid => "PocketVoid",
            Self::Boss => "Boss",
            Self::MaterialIsland => "MaterialIsland",
            Self::Uncertain => "Uncertain",
            Self::Unknown => "Unknown",
        }
    }
}

/// Where the classification came from (provenance).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MaterialSideProvenance {
    /// Matched Hole feature (+ hole_kind / steps).
    HoleFeature,
    /// Matched Boss feature.
    BossFeature,
    /// Matched Pocket feature.
    PocketFeature,
    /// No feature match / degenerate geometry.
    Unmatched,
    /// Compatibility adapter from legacy FacingInnerClass path (should be unused after migration).
    LegacyAdapter,
}

impl MaterialSideProvenance {}

/// Validation / confidence band for a classification entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MaterialSideStatus {
    Confirmed,
    Provisional,
    Rejected,
}

impl MaterialSideStatus {}

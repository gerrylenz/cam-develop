//! Phase 13.27/13.28 — binding GeometryCoverage policy for Preflight / Commit / Export.
//!
//! Collision status and geometry coverage are separate. A hull `Clear` is not a
//! full safety proof when coverage is heuristic, partial, or unknown.
//!
//! Phase 13.28 — end-to-end release classes:
//! - [`ReleaseClass::Unrestricted`] — full safety claim within 3-axis limits
//! - [`ReleaseClass::AcceptedLimitedCoverage`] — commit allowed, G-Code blocked
//! - [`ReleaseClass::Rejected`] — no commit, no G-Code, no occupancy mutation

use crate::cam::identity_hash::{CanonicalHasher, IdentityDigest};
use crate::cam::job_identity::GeometryCoverage;
use crate::cam::rest_machining::accessibility::{CollisionStatus, ToolAssemblyProfile};
use crate::cam::rest_machining::obstacles::GeometryQuality;
use crate::cam::tool::CuttingToolSpec;

/// Policy-facing class names (stable for docs / GUI).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoveragePolicyClass {
    ExactBRep,
    ConservativeEnvelope,
    HeuristicApproximation,
    PartialCoverage,
    Unknown,
}

impl CoveragePolicyClass {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::ExactBRep => "ExactBRep",
            Self::ConservativeEnvelope => "ConservativeEnvelope",
            Self::HeuristicApproximation => "HeuristicApproximation",
            Self::PartialCoverage => "PartialCoverage",
            Self::Unknown => "Unknown",
        }
    }

    pub fn from_coverage(
        c: GeometryCoverage,
        enclosure_proven: bool,
        quality: Option<GeometryQuality>,
    ) -> Self {
        match c {
            GeometryCoverage::ExactBrepContent => Self::ExactBRep,
            GeometryCoverage::CadObstacleRef => match quality {
                Some(GeometryQuality::ExactKnown) => Self::ExactBRep,
                Some(GeometryQuality::ConservativeBoundingVolume)
                | Some(GeometryQuality::SimplifiedCylinder) => {
                    if enclosure_proven {
                        Self::ConservativeEnvelope
                    } else {
                        Self::PartialCoverage
                    }
                }
                Some(GeometryQuality::Incomplete) | Some(GeometryQuality::Unknown) | None => {
                    Self::PartialCoverage
                }
            },
            GeometryCoverage::AabbEnvelope => {
                if enclosure_proven {
                    Self::ConservativeEnvelope
                } else {
                    Self::PartialCoverage
                }
            }
            GeometryCoverage::HeuristicToolAssembly => Self::HeuristicApproximation,
            GeometryCoverage::PartialCoverage => Self::PartialCoverage,
            GeometryCoverage::Unsupported => Self::Unknown,
        }
    }
}

/// Overall safety claim after combining collision + coverage (not a second collision enum).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SafetyAssessment {
    /// ExactBRep (or equivalent) checked and Clear.
    FullyCleared,
    /// Proven enclosing envelope checked and Clear.
    ConservativelyCleared,
    /// Collision / rejecting contact.
    CollisionHit,
    /// Checker returned Unknown / indeterminate.
    Indeterminate,
    /// Relevant geometry only partially represented.
    IncompleteCoverage,
    /// Relevant geometry unsupported / unknown.
    UnsupportedGeometry,
    /// Heuristic approximation Clear — not a full safety proof.
    HeuristicallyCleared,
}

impl SafetyAssessment {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::FullyCleared => "vollständig geprüft und Clear",
            Self::ConservativelyCleared => "konservative Hülle geprüft und Clear",
            Self::CollisionHit => "Kollision erkannt",
            Self::Indeterminate => "Prüfung unbestimmt",
            Self::IncompleteCoverage => "Geometrieabdeckung unvollständig",
            Self::UnsupportedGeometry => "Geometrie nicht unterstützt",
            Self::HeuristicallyCleared => "heuristisch Clear (kein vollständiger Nachweis)",
        }
    }

    /// Unrestricted Preflight Accepted (full safety claim).
    pub fn allows_unrestricted_accept(self) -> bool {
        matches!(self, Self::FullyCleared | Self::ConservativelyCleared)
    }

    /// Limited accept: material commit allowed, but not a full ExactBRep safety claim.
    pub fn allows_limited_accept(self) -> bool {
        matches!(
            self,
            Self::FullyCleared | Self::ConservativelyCleared | Self::HeuristicallyCleared
        )
    }

    pub fn blocks_accept(self) -> bool {
        matches!(
            self,
            Self::CollisionHit
                | Self::Indeterminate
                | Self::IncompleteCoverage
                | Self::UnsupportedGeometry
        )
    }

    /// Phase 13.28 — map assessment to the binding release class.
    pub fn release_class(self) -> ReleaseClass {
        if self.allows_unrestricted_accept() {
            ReleaseClass::Unrestricted
        } else if self.allows_limited_accept() {
            ReleaseClass::AcceptedLimitedCoverage
        } else {
            ReleaseClass::Rejected
        }
    }
}

/// Phase 13.28 — single Freigabeklasse for all consumers (Commit / Export / UI).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReleaseClass {
    Unrestricted,
    AcceptedLimitedCoverage,
    Rejected,
}

impl ReleaseClass {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Unrestricted => "Uneingeschränkt freigegeben",
            Self::AcceptedLimitedCoverage => {
                "Eingeschränkt freigegeben – Geometrieabdeckung nicht vollständig"
            }
            Self::Rejected => "Abgelehnt – Geometrieabdeckung unvollständig oder unbekannt",
        }
    }

    /// Occupancy commit / RestMaterial mutation.
    pub fn allows_commit(self) -> bool {
        matches!(self, Self::Unrestricted | Self::AcceptedLimitedCoverage)
    }

    /// Machine G-Code file write — only unrestricted unless an explicit override exists.
    /// Phase 13.28: no silent override; limited coverage never implies machine safety.
    pub fn allows_gcode_export(self) -> bool {
        matches!(self, Self::Unrestricted)
    }

    pub fn ui_color_rgb(self) -> (u8, u8, u8) {
        match self {
            Self::Unrestricted => (60, 140, 80),
            Self::AcceptedLimitedCoverage => (180, 130, 40),
            Self::Rejected => (180, 80, 60),
        }
    }
}

/// Combine Preflight status + optional live verdict into one release class.
/// Verdict wins when present (stale/mutated assessment must not be masked by status).
pub fn release_class_for(
    status: crate::cam::rest_machining::preflight::RestMachiningPreflightStatus,
    verdict: Option<&CoverageVerdict>,
) -> ReleaseClass {
    use crate::cam::rest_machining::preflight::RestMachiningPreflightStatus as S;
    if let Some(v) = verdict {
        return v.assessment.release_class();
    }
    match status {
        S::Accepted => ReleaseClass::Unrestricted,
        S::AcceptedLimitedCoverage => ReleaseClass::AcceptedLimitedCoverage,
        _ => ReleaseClass::Rejected,
    }
}

/// G-Code export gate used by Toolbar / save paths — never `is_accepted()` alone.
pub fn assert_gcode_export_permitted(
    status: crate::cam::rest_machining::preflight::RestMachiningPreflightStatus,
    verdict: Option<&CoverageVerdict>,
) -> Result<ReleaseClass, String> {
    let class = release_class_for(status, verdict);
    if !class.allows_gcode_export() {
        return Err(match class {
            ReleaseClass::AcceptedLimitedCoverage => format!(
                "G-Code-Export gesperrt: {} — eingeschränkte Coverage ist keine maschinelle Sicherheitsfreigabe",
                class.label_de()
            ),
            ReleaseClass::Rejected => format!(
                "G-Code-Export gesperrt: {} ({})",
                class.label_de(),
                status.label_de()
            ),
            ReleaseClass::Unrestricted => unreachable!(),
        });
    }
    if let Some(v) = verdict {
        if v.assessment.blocks_accept() || !v.assessment.allows_unrestricted_accept() {
            return Err(format!(
                "G-Code-Export gesperrt: Coverage {}",
                v.assessment.label_de()
            ));
        }
        let live = CoverageVerdict::compute_digest(&v.entries, v.assessment, v.collision_status);
        if live != v.digest {
            return Err(format!(
                "G-Code-Export gesperrt: {}",
                crate::cam::job_identity::StaleReason::GeometryChanged.label_de()
            ));
        }
    }
    Ok(class)
}

/// Commit gate — limited coverage may commit material, unrestricted likewise.
pub fn assert_commit_permitted(
    status: crate::cam::rest_machining::preflight::RestMachiningPreflightStatus,
    verdict: Option<&CoverageVerdict>,
) -> Result<ReleaseClass, String> {
    let class = release_class_for(status, verdict);
    if !class.allows_commit() {
        return Err(format!(
            "Commit abgelehnt: {} ({})",
            class.label_de(),
            status.label_de()
        ));
    }
    if let Some(v) = verdict {
        if v.assessment.blocks_accept() {
            return Err(format!(
                "Commit abgelehnt: {} — {}",
                crate::cam::rest_machining::preflight::RestMachiningPreflightStatus::RejectedIncompleteCoverage
                    .label_de(),
                v.assessment.label_de()
            ));
        }
        let live = CoverageVerdict::compute_digest(&v.entries, v.assessment, v.collision_status);
        if live != v.digest {
            return Err(format!(
                "Commit abgelehnt: {}",
                crate::cam::job_identity::StaleReason::GeometryChanged.label_de()
            ));
        }
    }
    Ok(class)
}

/// Per-geometry diagnosis row for Preflight / GUI.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GeometryCoverageEntry {
    pub object_label: String,
    pub geometry_class: String,
    pub coverage: GeometryCoverage,
    pub policy_class: CoveragePolicyClass,
    pub representation: String,
    pub enclosure_proven: bool,
    pub collision_status: Option<CollisionStatus>,
    pub relevant: bool,
    pub restriction_reason: Option<String>,
    /// Content identity of the representation (tool assembly digest, AABB bits, …).
    pub content_digest: Option<IdentityDigest>,
}

impl GeometryCoverageEntry {
    pub fn digest_into(&self, h: &mut CanonicalHasher) {
        h.str(&self.object_label);
        h.str(&self.geometry_class);
        h.tag_u8(self.coverage as u8);
        h.tag_u8(self.policy_class as u8);
        h.str(&self.representation);
        h.bool(self.enclosure_proven);
        h.bool(self.relevant);
        h.tag_u8(match self.collision_status {
            None => 0,
            Some(CollisionStatus::Clear) => 1,
            Some(CollisionStatus::CuttingContact) => 2,
            Some(CollisionStatus::ShaftCollision) => 3,
            Some(CollisionStatus::HolderCollision) => 4,
            Some(CollisionStatus::ToolBodyCollision) => 5,
            Some(CollisionStatus::WorkpieceCollision) => 6,
            Some(CollisionStatus::Unknown) => 7,
        });
        match &self.restriction_reason {
            Some(r) => {
                h.tag_u8(1);
                h.str(r);
            }
            None => h.tag_u8(0),
        }
        match &self.content_digest {
            Some(d) => {
                h.tag_u8(1);
                h.update(d.as_bytes());
            }
            None => h.tag_u8(0),
        }
    }
}

/// Aggregated coverage bound to a Preflight / PreparedExport lifecycle.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CoverageVerdict {
    pub entries: Vec<GeometryCoverageEntry>,
    pub assessment: SafetyAssessment,
    pub collision_status: CollisionStatus,
    pub digest: IdentityDigest,
    pub notes: Vec<String>,
}

impl CoverageVerdict {
    pub fn compute_digest(
        entries: &[GeometryCoverageEntry],
        assessment: SafetyAssessment,
        coll: CollisionStatus,
    ) -> IdentityDigest {
        let mut h = CanonicalHasher::new("coverage_verdict");
        h.usize(entries.len());
        for e in entries {
            e.digest_into(&mut h);
        }
        h.tag_u8(assessment as u8);
        h.tag_u8(match coll {
            CollisionStatus::Clear => 1,
            CollisionStatus::CuttingContact => 2,
            CollisionStatus::ShaftCollision => 3,
            CollisionStatus::HolderCollision => 4,
            CollisionStatus::ToolBodyCollision => 5,
            CollisionStatus::WorkpieceCollision => 6,
            CollisionStatus::Unknown => 7,
        });
        h.finalize()
    }

    pub fn summary_de(&self) -> String {
        format!(
            "SafetyAssessment={} · Collision={} · entries={}",
            self.assessment.label_de(),
            self.collision_status.label_de(),
            self.entries.len()
        )
    }

    pub fn release_class(&self) -> ReleaseClass {
        self.assessment.release_class()
    }

    /// UI / report lines for restricted or rejected coverage.
    pub fn diagnosis_lines_de(&self) -> Vec<String> {
        let class = self.release_class();
        let mut lines = vec![
            format!("Freigabeklasse: {}", class.label_de()),
            format!("Assessment: {}", self.assessment.label_de()),
            format!(
                "Konsequenz Commit: {} · G-Code: {}",
                if class.allows_commit() {
                    "erlaubt"
                } else {
                    "gesperrt"
                },
                if class.allows_gcode_export() {
                    "erlaubt"
                } else {
                    "gesperrt"
                }
            ),
        ];
        for e in self.entries.iter().filter(|e| e.relevant) {
            if e.policy_class == CoveragePolicyClass::ExactBRep
                && e.restriction_reason.is_none()
                && class == ReleaseClass::Unrestricted
            {
                continue;
            }
            lines.push(format!(
                "· {} [{} / {}]{}{}",
                e.object_label,
                e.geometry_class,
                e.policy_class.label_de(),
                e.restriction_reason
                    .as_ref()
                    .map(|r| format!(" — {r}"))
                    .unwrap_or_default(),
                if !class.allows_gcode_export() && class.allows_commit() {
                    " → eingeschränkte Freigabe"
                } else if !class.allows_commit() {
                    " → Ablehnung"
                } else {
                    ""
                }
            ));
        }
        lines
    }
}

/// Classify tool assembly coverage from CAD when bound; else catalogue heuristic.
/// Never invents ExactBRep from heuristic catalogue data alone.
pub fn tool_assembly_coverage_entry(tool: &CuttingToolSpec) -> GeometryCoverageEntry {
    let content = crate::cam::job_identity::hash_cutting_tool_digest(tool).ok();
    if let Some(asm) = tool.assembly_cad.as_ref() {
        let (coverage, enclosure_proven, reason) = asm.overall_coverage();
        // Policy quality follows the *checked* mode, not CAD file presence alone.
        let quality = match coverage {
            GeometryCoverage::ExactBrepContent => Some(GeometryQuality::ExactKnown),
            GeometryCoverage::AabbEnvelope if enclosure_proven => {
                Some(GeometryQuality::ConservativeBoundingVolume)
            }
            _ => Some(GeometryQuality::Unknown),
        };
        let policy = CoveragePolicyClass::from_coverage(coverage, enclosure_proven, quality);
        let representation = match policy {
            CoveragePolicyClass::ExactBRep => "exact_identical_cylinder_checked",
            CoveragePolicyClass::ConservativeEnvelope => "proven_enclosing_cylinder_checked",
            CoveragePolicyClass::PartialCoverage => "partial_tool_assembly",
            CoveragePolicyClass::Unknown => "unproven_enclosure_or_unknown",
            CoveragePolicyClass::HeuristicApproximation => "heuristic_cylinder_stack",
        };
        return GeometryCoverageEntry {
            object_label: format!("Werkzeug {}:{}", tool.id.0, tool.name),
            geometry_class: "ToolAssembly".into(),
            coverage,
            policy_class: policy,
            representation: representation.into(),
            enclosure_proven,
            collision_status: None,
            relevant: true,
            restriction_reason: if enclosure_proven
                && matches!(
                    coverage,
                    GeometryCoverage::ExactBrepContent | GeometryCoverage::AabbEnvelope
                ) {
                None
            } else {
                Some(reason)
            },
            content_digest: content,
        };
    }
    let profile = ToolAssemblyProfile::from_tool(tool);
    let enclosure_proven = false; // heuristic cylinders are not proven enclosures of real holders
    let mut reason = None;
    // No holder given: none is checked (the tool is) — not a gap.
    let coverage = if !profile.holder_geometry_known
        || profile
            .holder_radius_mm
            .map(|r| !r.is_finite() || r <= 0.0)
            .unwrap_or(tool.mount.is_some())
    {
        reason = Some("Halterradius/Länge unvollständig oder ungültig".into());
        GeometryCoverage::PartialCoverage
    } else {
        GeometryCoverage::HeuristicToolAssembly
    };
    let policy = CoveragePolicyClass::from_coverage(coverage, enclosure_proven, None);
    GeometryCoverageEntry {
        object_label: format!("Werkzeug {}:{}", tool.id.0, tool.name),
        geometry_class: "ToolAssembly".into(),
        coverage,
        policy_class: policy,
        representation: "heuristic_cylinder_stack".into(),
        enclosure_proven,
        collision_status: None,
        relevant: true,
        restriction_reason: reason.or_else(|| {
            Some(
                if tool.mount.is_some() {
                    "Halter und Auskraglänge angegeben, aber nicht nachgewiesen".into()
                } else {
                    "Kein Halter angegeben — Halter wird nicht geprüft".to_string()
                },
            )
        }),
        content_digest: content,
    }
}

/// AABB fixture/table: enclosure_proven only when bounds are known to fully enclose the solid.
pub fn aabb_obstacle_entry(
    label: impl Into<String>,
    geometry_class: &str,
    enclosure_proven: bool,
    has_cad: bool,
    cad_quality: Option<GeometryQuality>,
) -> GeometryCoverageEntry {
    let (coverage, representation) = if has_cad {
        (GeometryCoverage::CadObstacleRef, "cad_brep_or_prismatic")
    } else if enclosure_proven {
        (GeometryCoverage::AabbEnvelope, "world_aabb_enclosing")
    } else {
        (GeometryCoverage::PartialCoverage, "aabb_unproven")
    };
    let policy = CoveragePolicyClass::from_coverage(coverage, enclosure_proven, cad_quality);
    let restriction = match policy {
        CoveragePolicyClass::ExactBRep => None,
        CoveragePolicyClass::ConservativeEnvelope => {
            Some("Konservative Hülle — kein ExactBRep-Nachweis".into())
        }
        CoveragePolicyClass::PartialCoverage => {
            Some("AABB/CAD-Abdeckung nicht als vollständige Einschließung nachgewiesen".into())
        }
        CoveragePolicyClass::Unknown => Some("Geometrieabdeckung unbekannt".into()),
        CoveragePolicyClass::HeuristicApproximation => Some("Heuristische Näherung".into()),
    };
    let mut ch = CanonicalHasher::new("aabb_obstacle_entry");
    ch.str(geometry_class);
    ch.bool(enclosure_proven);
    ch.bool(has_cad);
    GeometryCoverageEntry {
        object_label: label.into(),
        geometry_class: geometry_class.into(),
        coverage,
        policy_class: policy,
        representation: representation.into(),
        enclosure_proven,
        collision_status: None,
        relevant: true,
        restriction_reason: restriction,
        content_digest: Some(ch.finalize()),
    }
}

/// Workpiece B-Rep used in rest diagnosis / collision context.
pub fn workpiece_brep_entry(label: impl Into<String>, present: bool) -> GeometryCoverageEntry {
    let coverage = if present {
        GeometryCoverage::ExactBrepContent
    } else {
        GeometryCoverage::Unsupported
    };
    GeometryCoverageEntry {
        object_label: label.into(),
        geometry_class: "WorkpieceBRep".into(),
        coverage,
        policy_class: CoveragePolicyClass::from_coverage(
            coverage,
            present,
            Some(GeometryQuality::ExactKnown),
        ),
        representation: if present { "occt_brep" } else { "missing" }.into(),
        enclosure_proven: present,
        collision_status: None,
        relevant: true,
        restriction_reason: if present {
            None
        } else {
            Some("Keine Soll-B-Rep für Diagnose".into())
        },
        content_digest: None,
    }
}

/// Combine collision result with relevant coverage entries into a binding verdict.
pub fn evaluate_coverage_policy(
    mut entries: Vec<GeometryCoverageEntry>,
    collision: CollisionStatus,
) -> CoverageVerdict {
    for e in &mut entries {
        if e.collision_status.is_none() {
            e.collision_status = Some(collision);
        }
    }
    let mut notes = Vec::new();
    let relevant: Vec<_> = entries.iter().filter(|e| e.relevant).cloned().collect();

    let assessment = if collision.is_rejecting() {
        notes.push("Kollisionsstatus ablehnend — Coverage ändert das Hit nicht".into());
        SafetyAssessment::CollisionHit
    } else if matches!(collision, CollisionStatus::Unknown) {
        notes.push("Kollisionsstatus Unknown — kein Clear-Nachweis".into());
        SafetyAssessment::Indeterminate
    } else {
        // Clear / CuttingContact — coverage decides the safety claim.
        let mut worst = SafetyAssessment::FullyCleared;
        for e in &relevant {
            let step = match e.policy_class {
                CoveragePolicyClass::ExactBRep => SafetyAssessment::FullyCleared,
                CoveragePolicyClass::ConservativeEnvelope if e.enclosure_proven => {
                    SafetyAssessment::ConservativelyCleared
                }
                CoveragePolicyClass::ConservativeEnvelope => SafetyAssessment::IncompleteCoverage,
                CoveragePolicyClass::HeuristicApproximation => {
                    SafetyAssessment::HeuristicallyCleared
                }
                CoveragePolicyClass::PartialCoverage => SafetyAssessment::IncompleteCoverage,
                CoveragePolicyClass::Unknown => SafetyAssessment::UnsupportedGeometry,
            };
            worst = worse_assessment(worst, step);
            if let Some(r) = &e.restriction_reason {
                notes.push(format!("{}: {}", e.object_label, r));
            }
        }
        if relevant.is_empty() {
            notes.push("Keine relevanten Coverage-Einträge — Unknown".into());
            SafetyAssessment::UnsupportedGeometry
        } else {
            worst
        }
    };

    let digest = CoverageVerdict::compute_digest(&entries, assessment, collision);
    notes.push(format!("Assessment={}", assessment.label_de()));
    CoverageVerdict {
        entries,
        assessment,
        collision_status: collision,
        digest,
        notes,
    }
}

fn worse_assessment(a: SafetyAssessment, b: SafetyAssessment) -> SafetyAssessment {
    use SafetyAssessment::*;
    let rank = |s: SafetyAssessment| -> u8 {
        match s {
            FullyCleared => 0,
            ConservativelyCleared => 1,
            HeuristicallyCleared => 2,
            IncompleteCoverage => 3,
            UnsupportedGeometry => 4,
            Indeterminate => 5,
            CollisionHit => 6,
        }
    };
    if rank(b) > rank(a) { b } else { a }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::tool::ToolKind;
    use crate::scene::object_id::ToolId;

    #[test]
    fn heuristic_clear_is_not_fully_cleared() {
        let mut t = crate::cam::tool::CuttingToolSpec::end_mill(ToolId(1), "EM", 6.0);
        t.kind = ToolKind::EndMill;
        let e = tool_assembly_coverage_entry(&t);
        let v = evaluate_coverage_policy(vec![e], CollisionStatus::Clear);
        assert_eq!(v.assessment, SafetyAssessment::HeuristicallyCleared);
        assert!(!v.assessment.allows_unrestricted_accept());
        assert!(v.assessment.allows_limited_accept());
    }

    #[test]
    fn partial_blocks_accept() {
        let e = aabb_obstacle_entry("fix", "Fixture", false, false, None);
        let v = evaluate_coverage_policy(vec![e], CollisionStatus::Clear);
        assert_eq!(v.assessment, SafetyAssessment::IncompleteCoverage);
        assert!(v.assessment.blocks_accept());
    }

    #[test]
    fn exact_brep_clear_unrestricted() {
        let e = workpiece_brep_entry("soll", true);
        let v = evaluate_coverage_policy(vec![e], CollisionStatus::Clear);
        assert_eq!(v.assessment, SafetyAssessment::FullyCleared);
        assert!(v.assessment.allows_unrestricted_accept());
    }
}

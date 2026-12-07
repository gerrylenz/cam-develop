//! Phase 13.29 — unified G-Code export safety contract for Rest and classical paths.
//!
//! Productive file writes require an [`ExportSafetyPermit`] issued only for
//! [`ReleaseClass::Unrestricted`]. Serialization helpers without a permit remain
//! diagnostic / test-only and must not be used as a productive export API.

use crate::cam::export_fidelity::PreparedExport;
use crate::cam::geometry_coverage_policy::{
    CoveragePolicyClass, CoverageVerdict, GeometryCoverageEntry, ReleaseClass, SafetyAssessment,
    aabb_obstacle_entry, assert_gcode_export_permitted, evaluate_coverage_policy,
    tool_assembly_coverage_entry, workpiece_brep_entry,
};
use crate::cam::identity_hash::IdentityDigest;
use crate::cam::job_identity::{GeometryCoverage, PreparedExportFingerprint};
use crate::cam::rest_machining::accessibility::{
    AccessibilityContext, CollisionStatus, SweptCollisionReport, assess_swept_assembly_collision,
};
use crate::cam::rest_machining::obstacles::GeometryQuality;
use crate::cam::rest_machining::preflight::RestMachiningPreflightStatus;
use crate::cam::rest_material_compare::RestMaterialComparison;
use crate::cam::rest_volume3d::RestVolume3D;
use crate::cam::tool::CuttingToolSpec;
use crate::scene::object_id::ToolpathId;
use glam::DVec3;

/// Provenance of an export clearance (kept distinct for audit / UI).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExportSafetySource {
    /// Rest-CAM Preflight + CoverageVerdict (Phase 13.27/13.28).
    RestPreflight,
    /// Classical CAM session assessment (no RestVolume mutation).
    ClassicalAssessment,
}

impl ExportSafetySource {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::RestPreflight => "Rest-Preflight",
            Self::ClassicalAssessment => "Klassische CAM-Bewertung",
        }
    }
}

/// Marks coverage notes that rest on a user confirmation; [`ExportSafetyPermit::confirmations`].
pub const CONFIRMED_MARK: &str = "bestätigt am ";

/// Binding token required before any productive G-Code file write.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExportSafetyPermit {
    pub release: ReleaseClass,
    pub source: ExportSafetySource,
    pub coverage_digest: IdentityDigest,
    pub assessment: SafetyAssessment,
    pub collision_status: CollisionStatus,
    pub toolpath_id: Option<ToolpathId>,
    pub prepared_export_fp: Option<PreparedExportFingerprint>,
    pub notes: Vec<String>,
}

impl ExportSafetyPermit {
    /// Notes resting on a user confirmation (written into the file).
    pub fn confirmations(&self) -> impl Iterator<Item = &str> {
        self.notes
            .iter()
            .map(String::as_str)
            .filter(|n| n.contains(CONFIRMED_MARK))
    }

    pub fn require_gcode_export(&self) -> Result<(), String> {
        if !self.release.allows_gcode_export() {
            return Err(format!(
                "G-Code-Export gesperrt [{}]: {} ({})",
                self.source.label_de(),
                self.release.label_de(),
                self.assessment.label_de()
            ));
        }
        Ok(())
    }

    /// Stale if PreparedExport content no longer matches the permit binding.
    pub fn assert_matches_prepared(&self, prep: &PreparedExport) -> Result<(), String> {
        self.require_gcode_export()?;
        if let Some(id) = self.toolpath_id {
            if prep.path_id() != id {
                return Err("Export-Freigabe: Toolpath-ID weicht ab (Stale)".into());
            }
        }
        if let Some(fp) = self.prepared_export_fp {
            if prep.prepared_export_fingerprint() != fp {
                return Err("Export-Freigabe: PreparedExport-Fingerprint veraltet (Stale)".into());
            }
            prep.assert_sealed_integrity()?;
        }
        Ok(())
    }
}

fn permit_from_verdict(
    source: ExportSafetySource,
    verdict: &CoverageVerdict,
    status: Option<RestMachiningPreflightStatus>,
    prep: Option<&PreparedExport>,
) -> Result<ExportSafetyPermit, String> {
    if let Some(st) = status {
        assert_gcode_export_permitted(st, Some(verdict))?;
    } else if !verdict.release_class().allows_gcode_export() {
        return Err(format!(
            "G-Code-Export gesperrt [{}]: {} ({})",
            source.label_de(),
            verdict.release_class().label_de(),
            verdict.assessment.label_de()
        ));
    }
    // Re-validate digest integrity.
    let live = CoverageVerdict::compute_digest(
        &verdict.entries,
        verdict.assessment,
        verdict.collision_status,
    );
    if live != verdict.digest {
        return Err("Export-Freigabe: Coverage-Digest veraltet (Stale)".into());
    }
    Ok(ExportSafetyPermit {
        release: verdict.release_class(),
        source,
        coverage_digest: verdict.digest,
        assessment: verdict.assessment,
        collision_status: verdict.collision_status,
        toolpath_id: prep.map(|p| p.path_id()),
        prepared_export_fp: prep.map(|p| p.prepared_export_fingerprint()),
        notes: verdict.notes.clone(),
    })
}

/// Issue permit from Rest Preflight package fields.
pub fn issue_rest_export_permit(
    status: RestMachiningPreflightStatus,
    verdict: &CoverageVerdict,
    prep: Option<&PreparedExport>,
) -> Result<ExportSafetyPermit, String> {
    permit_from_verdict(
        ExportSafetySource::RestPreflight,
        verdict,
        Some(status),
        prep,
    )
}

/// Fixture / table row for classical assessment (honest coverage only).
#[derive(Debug, Clone)]
pub struct ClassicalGeometryInput {
    pub label: String,
    pub geometry_class: String,
    pub enclosure_proven: bool,
    pub has_cad: bool,
    pub cad_quality: Option<GeometryQuality>,
}

/// How the tool assembly entered classical coverage (Phase 13.30 — no silent upgrade).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ClassicalToolCoverageKind {
    #[default]
    Missing,
    /// Catalogue cylinder stack — HeuristicApproximation.
    HeuristicCatalogue,
    /// Proven enclosing envelope of the real assembly.
    ConservativeEnclosureProven,
    /// Exact B-Rep tool/holder CAD.
    ExactBRep,
}

/// Inputs for classical (non-Rest) export safety — missing checks are not Clear.
#[derive(Debug, Clone)]
pub struct ClassicalExportAssessment {
    pub tool: Option<CuttingToolSpec>,
    pub tool_coverage: ClassicalToolCoverageKind,
    pub workpiece_brep_present: bool,
    pub machine_table: Option<ClassicalGeometryInput>,
    pub fixtures: Vec<ClassicalGeometryInput>,
    /// `None` means collision was **not** performed → treated as Unknown.
    pub collision: Option<CollisionStatus>,
    /// 3-axis approach vs setup spindle already checked by caller.
    pub machine_axis_ok: bool,
}

/// GUI / report snapshot after classical Swept + Coverage (Phase 13.30).
#[derive(Debug, Clone)]
pub struct ClassicalExportDiagnosis {
    pub gui_status: String,
    pub release: ReleaseClass,
    pub collision: CollisionStatus,
    pub assessment: SafetyAssessment,
    pub swept_segments: Option<usize>,
    pub swept_subdivisions: Option<usize>,
    pub obstacle_name: Option<String>,
    pub collision_component: Option<String>,
    pub uncertainty: Option<String>,
    pub coverage_lines: Vec<String>,
    pub analyze_ms: f64,
    pub verdict: CoverageVerdict,
}

impl ClassicalExportDiagnosis {
    pub fn from_verdict_and_swept(
        verdict: CoverageVerdict,
        swept: Option<&SweptCollisionReport>,
    ) -> Self {
        let release = verdict.release_class();
        let gui_status = match (swept.map(|s| s.status), release) {
            (None, _) => "Swept-Prüfung ausstehend / nicht ausgeführt".into(),
            (Some(CollisionStatus::Clear), ReleaseClass::Unrestricted) => {
                "Export uneingeschränkt freigegeben".into()
            }
            (Some(CollisionStatus::Clear), ReleaseClass::AcceptedLimitedCoverage) => {
                "Swept-Prüfung erfolgreich — Coverage eingeschränkt · Export gesperrt".into()
            }
            (Some(CollisionStatus::Clear), ReleaseClass::Rejected) => {
                "Swept Clear — Geometrieabdeckung unvollständig · Export gesperrt".into()
            }
            (Some(s), _) if s.is_rejecting() => {
                format!("Kollision erkannt ({}) · Export gesperrt", s.label_de())
            }
            (Some(CollisionStatus::Unknown), _) => {
                "Kollisionsprüfung unbestimmt · Export gesperrt".into()
            }
            (Some(CollisionStatus::CuttingContact), ReleaseClass::Unrestricted) => {
                "Export uneingeschränkt freigegeben (CuttingContact)".into()
            }
            (Some(_), _) => format!("{} · Export gesperrt", release.label_de()),
        };
        Self {
            gui_status,
            release,
            collision: verdict.collision_status,
            assessment: verdict.assessment,
            swept_segments: swept.map(|s| s.checked_segments),
            swept_subdivisions: swept.map(|s| s.checked_subdivisions),
            obstacle_name: swept.and_then(|s| s.obstacle_name.clone()),
            collision_component: swept
                .and_then(|s| s.collision_component.map(|c| format!("{c:?}"))),
            uncertainty: swept.and_then(|s| s.uncertainty_reason.clone()),
            coverage_lines: verdict.diagnosis_lines_de(),
            analyze_ms: swept.map(|s| s.analyze_ms).unwrap_or(0.0),
            verdict,
        }
    }
}

/// Build coverage entries + verdict for classical CAM without Rest Preflight.
pub fn evaluate_classical_export_safety(input: &ClassicalExportAssessment) -> CoverageVerdict {
    let mut entries: Vec<GeometryCoverageEntry> = Vec::new();
    match (input.tool.as_ref(), input.tool_coverage) {
        (Some(tool), ClassicalToolCoverageKind::HeuristicCatalogue) => {
            entries.push(tool_assembly_coverage_entry(tool));
        }
        (Some(tool), ClassicalToolCoverageKind::ConservativeEnclosureProven) => {
            let mut e = tool_assembly_coverage_entry(tool);
            e.coverage = GeometryCoverage::AabbEnvelope;
            e.policy_class = CoveragePolicyClass::ConservativeEnvelope;
            e.enclosure_proven = true;
            e.restriction_reason = Some("Konservative Einschließung der Montage nachgewiesen".into());
            e.representation = "proven_enclosing_envelope".into();
            entries.push(e);
        }
        (Some(tool), ClassicalToolCoverageKind::ExactBRep) => {
            let mut e = tool_assembly_coverage_entry(tool);
            e.coverage = GeometryCoverage::ExactBrepContent;
            e.policy_class = CoveragePolicyClass::ExactBRep;
            e.enclosure_proven = true;
            e.restriction_reason = None;
            e.representation = "exact_brep_tool_assembly".into();
            entries.push(e);
        }
        (_, ClassicalToolCoverageKind::Missing) | (None, _) => {
            entries.push(GeometryCoverageEntry {
                object_label: "Werkzeug".into(),
                geometry_class: "ToolAssembly".into(),
                coverage: GeometryCoverage::Unsupported,
                policy_class: CoveragePolicyClass::Unknown,
                representation: "missing".into(),
                enclosure_proven: false,
                collision_status: None,
                relevant: true,
                restriction_reason: Some("Kein Werkzeug für Exportbewertung gebunden".into()),
                content_digest: None,
            });
        }
    }
    entries.push(workpiece_brep_entry(
        "Werkstück/Soll",
        input.workpiece_brep_present,
    ));
    if let Some(t) = input.machine_table.as_ref() {
        entries.push(aabb_obstacle_entry(
            t.label.clone(),
            &t.geometry_class,
            t.enclosure_proven,
            t.has_cad,
            t.cad_quality,
        ));
    } else {
        entries.push(GeometryCoverageEntry {
            object_label: "Maschinentisch".into(),
            geometry_class: "MachineTable".into(),
            coverage: GeometryCoverage::Unsupported,
            policy_class: crate::cam::geometry_coverage_policy::CoveragePolicyClass::Unknown,
            representation: "not_assessed".into(),
            enclosure_proven: false,
            collision_status: None,
            relevant: true,
            restriction_reason: Some(
                "Maschinengeometrie im klassischen Export nicht geprüft — kein Clear".into(),
            ),
            content_digest: None,
        });
    }
    if input.fixtures.is_empty() {
        entries.push(GeometryCoverageEntry {
            object_label: "Fixture-Kontext".into(),
            geometry_class: "Fixture".into(),
            coverage: GeometryCoverage::Unsupported,
            policy_class: crate::cam::geometry_coverage_policy::CoveragePolicyClass::Unknown,
            representation: "not_assessed".into(),
            enclosure_proven: false,
            collision_status: None,
            relevant: true,
            restriction_reason: Some(
                "Keine Fixture-Geometrie im klassischen Export nachgewiesen".into(),
            ),
            content_digest: None,
        });
    } else {
        for f in &input.fixtures {
            entries.push(aabb_obstacle_entry(
                f.label.clone(),
                &f.geometry_class,
                f.enclosure_proven,
                f.has_cad,
                f.cad_quality,
            ));
        }
    }

    // Holder and fixtures that are not given or not confirmed do not block the
    // export: checking them is the user's responsibility. What is given is
    // still checked — a collision found with it rejects as before.
    for e in entries.iter_mut() {
        let unproven = !e.enclosure_proven && !matches!(e.policy_class, CoveragePolicyClass::ExactBRep);
        let holder = e.geometry_class == "ToolAssembly" && input.tool.is_some()
            && input.tool_coverage != ClassicalToolCoverageKind::Missing;
        if unproven && (holder || e.geometry_class == "Fixture") {
            e.relevant = false;
            e.restriction_reason = Some(format!(
                "{} — nicht bestätigt, liegt beim Anwender",
                e.restriction_reason.as_deref().unwrap_or("nicht nachgewiesen")
            ));
        }
    }
    let collision = match input.collision {
        Some(c) => c,
        None => CollisionStatus::Unknown,
    };
    let mut verdict = evaluate_coverage_policy(entries, collision);
    if !input.machine_axis_ok {
        verdict.assessment = SafetyAssessment::CollisionHit;
        verdict
            .notes
            .push("3-Achs-Maschinenfähigkeit fehlgeschlagen — Export Rejected".into());
        verdict.digest = CoverageVerdict::compute_digest(
            &verdict.entries,
            verdict.assessment,
            verdict.collision_status,
        );
    }
    verdict.notes.push(format!(
        "Quelle={}",
        ExportSafetySource::ClassicalAssessment.label_de()
    ));
    verdict
}

/// Issue classical permit (Unrestricted only succeeds).
pub fn issue_classical_export_permit(
    verdict: &CoverageVerdict,
    prep: Option<&PreparedExport>,
) -> Result<ExportSafetyPermit, String> {
    permit_from_verdict(ExportSafetySource::ClassicalAssessment, verdict, None, prep)
}

#[cfg(test)]
/// Build Unrestricted classical verdict for tests / ExactBRep+Clear scenarios.
pub fn classical_unrestricted_fixture_entries(
    tool: &CuttingToolSpec,
) -> Vec<GeometryCoverageEntry> {
    let input = ClassicalExportAssessment {
        tool: Some(tool.clone()),
        tool_coverage: ClassicalToolCoverageKind::ExactBRep,
        workpiece_brep_present: true,
        machine_table: Some(ClassicalGeometryInput {
            label: "Maschinentisch".into(),
            geometry_class: "MachineTable".into(),
            enclosure_proven: true,
            has_cad: true,
            cad_quality: Some(GeometryQuality::ExactKnown),
        }),
        fixtures: vec![ClassicalGeometryInput {
            label: "Fixture-1".into(),
            geometry_class: "Fixture".into(),
            enclosure_proven: true,
            has_cad: true,
            cad_quality: Some(GeometryQuality::ExactKnown),
        }],
        collision: Some(CollisionStatus::Clear),
        machine_axis_ok: true,
    };
    evaluate_classical_export_safety(&input).entries
}

/// Phase 13.30 — Swept on the **PreparedExport world toolpath**, then classical Coverage.
///
/// Reuses [`assess_swept_assembly_collision`] only — no parallel collision engine.
pub fn assess_classical_export_with_swept(
    prep: &PreparedExport,
    tool: &CuttingToolSpec,
    axis: DVec3,
    rest: &RestVolume3D,
    cmp: &RestMaterialComparison,
    ctx: &AccessibilityContext<'_>,
    mut assessment: ClassicalExportAssessment,
) -> ClassicalExportDiagnosis {
    // Identity: check the same tips that will be serialized.
    let world_tp = prep.world_toolpath();
    let swept = assess_swept_assembly_collision(world_tp, tool, axis, rest, cmp, ctx);
    assessment.collision = Some(swept.status);
    if assessment.tool.is_none() {
        assessment.tool = Some(tool.clone());
    }
    // Prefer CAD-derived coverage when present; never invent Exact from catalogue.
    if let Some(asm) = tool.assembly_cad.as_ref() {
        assessment.tool_coverage = asm.classical_coverage_kind();
    } else if matches!(assessment.tool_coverage, ClassicalToolCoverageKind::Missing) {
        assessment.tool_coverage = ClassicalToolCoverageKind::HeuristicCatalogue;
    }
    let verdict = evaluate_classical_export_safety(&assessment);
    ClassicalExportDiagnosis::from_verdict_and_swept(verdict, Some(&swept))
}

/// Issue permit from a classical diagnosis (Unrestricted only).
pub fn issue_classical_export_permit_from_diagnosis(
    diagnosis: &ClassicalExportDiagnosis,
    prep: &PreparedExport,
) -> Result<ExportSafetyPermit, String> {
    issue_classical_export_permit(&diagnosis.verdict, Some(prep))
}

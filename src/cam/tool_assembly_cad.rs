//! Phase 13.31–13.36 — CAD / B-Rep tool assembly binding for collision + coverage.
//!
//! Swept still runs through `ToolAssemblyProfile` enclosing cylinders.
//! Phase 13.32: Coverage reflects the **checked** geometry, not merely CAD presence.
//! Phase 13.33: ConservativeEnvelope requires certified BRepBndLib::AddOptimal enclosure
//! (no triangulation; shape tolerances on). Face-wire samples are diagnostic only.
//! Phase 13.34: Gap convention (Get includes gap — do not re-add); adversarial validation.
//! Phase 13.36: Geometry provenance — catalogue-synthetic cylinders are never ExactBRep.

#[cfg(test)]
use crate::cad::occt_cyl::{BrepValidation, brep_optimal_aabb_tip, query_brep_cylinders, query_brep_face_wire_points, validate_brep};
use crate::cam::identity_hash::{CanonicalHasher, IdentityDigest};
use crate::cam::job_identity::GeometryCoverage;
use crate::cam::rest_machining::accessibility::ToolAssemblyProfile;
#[cfg(test)]
use crate::cam::rest_machining::brep_collision::{materialize_cylinder_brep, validate_shape};
use crate::cam::rest_machining::obstacles::GeometryQuality;
use crate::cam::tool::CuttingToolSpec;
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;
#[cfg(test)]
use glam::{DMat3, dvec3};
use std::path::PathBuf;
#[cfg(test)]
use std::path::Path;

/// Bumps when enclosure proof method changes (fingerprint-bound).
/// v1 = face-wire samples (13.32); v2 = AddOptimal (13.33); v3 = gap-once (13.34);
/// v4 = geometry provenance for ExactBRep (13.36).
pub const ENCLOSURE_ALGO_VERSION: u64 = 4;
/// Bumps when tip-frame / axis transform rules change (fingerprint-bound).
pub const TRANSFORM_ALGO_VERSION: u64 = 1;
#[cfg(test)]
/// Application safety margin [mm]. Added **once** on top of `Bnd_Box::Get()` bounds.
///
/// OCCT (7.8 and 8.0): `Bnd_Box::Get()` already includes `Gap` on both sides — do **not** add
/// `GetGap()` again into the geometric margin (Phase 13.34).
pub const ENCLOSURE_TOL_MM: f64 = 1e-3;
/// Documented: Get() bounds already include Gap (OCCT 7.8 and 8.0).
pub const ENCLOSURE_GAP_INCLUDED_IN_GET: bool = true;
/// OCCT version string bound into GUI / digests (the linked OCCT, from build.rs).
pub const ENCLOSURE_OCCT_VERSION: &str = env!("CAM_OCCT_VERSION");
#[cfg(test)]
/// OCCT mode tags bound into digests (1 = AddOptimal, no tri, shape-tol on).
pub const ENCLOSURE_OCCT_MODE: u8 = 1;
#[cfg(test)]
pub const ENCLOSURE_USES_TRIANGULATION: bool = false;
#[cfg(test)]
pub const ENCLOSURE_USES_SHAPE_TOLERANCE: bool = true;

/// What the productive Swept path actually checks for this component (Phase 13.32).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
#[cfg_attr(not(test), allow(dead_code))]
pub enum CheckedCollisionGeometry {
    /// CAD solid ≡ swept cylinder (same r, z0, z1, axis) — ExactBRep eligible.
    ExactIdenticalCylinder = 1,
    /// Swept uses a cylinder proven to enclose the CAD solid — ConservativeEnvelope.
    ConservativeEnclosingCylinder = 2,
    /// No enclosure / identity proof — must not claim Clear coverage.
    Unproven = 3,
}

impl CheckedCollisionGeometry {
    pub fn tag(self) -> u8 {
        self as u8
    }

    pub fn label_de(self) -> &'static str {
        match self {
            Self::ExactIdenticalCylinder => t!("tool_assembly.checked_exact"),
            Self::ConservativeEnclosingCylinder => t!("tool_assembly.conservative_proven"),
            Self::Unproven => t!("tool_assembly.unproven_full"),
        }
    }

    pub fn allows_exact_brep(self) -> bool {
        matches!(self, Self::ExactIdenticalCylinder)
    }

    pub fn allows_conservative(self) -> bool {
        matches!(
            self,
            Self::ExactIdenticalCylinder | Self::ConservativeEnclosingCylinder
        )
    }
}

/// Provenance of the component solid (Phase 13.36) — distinct from checked geometry.
///
/// Catalogue-synthesized cylinders may be geometrically ExactIdentical to the swept
/// claim, but they do **not** prove real-world holder/tool CAD → never ExactBRep coverage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
#[cfg_attr(not(test), allow(dead_code))]
pub enum GeometryProvenance {
    /// Generated from catalogue dimensions (heuristic of reality).
    CatalogueSynthetic = 1,
    /// Standalone CAD solid independently verified ExactIdenticalCylinder.
    VerifiedCadSolid = 2,
    /// CAD / STEP with certified conservative enclosing cylinder.
    CertifiedConservativeCad = 3,
    /// Missing / failed / unknown source.
    UnprovenSource = 4,
}

impl GeometryProvenance {
    pub fn tag(self) -> u8 {
        self as u8
    }

    pub fn label_de(self) -> &'static str {
        match self {
            Self::CatalogueSynthetic => t!("tool_assembly.prov_catalogue"),
            Self::VerifiedCadSolid => t!("tool_assembly.prov_verified"),
            Self::CertifiedConservativeCad => t!("tool_assembly.prov_certified"),
            Self::UnprovenSource => t!("tool_assembly.prov_unproven"),
        }
    }

    pub fn allows_exact_brep_coverage(self) -> bool {
        matches!(self, Self::VerifiedCadSolid)
    }
}

/// Safety-relevant CAD component of a tool assembly.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ToolAssemblyCadKind {
    Cutting = 0,
    Shaft = 1,
    Holder = 2,
    /// Optional spindle-side adapter / Werkzeugaufnahme.
    ToolHolder = 3,
}

impl ToolAssemblyCadKind {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Cutting => t!("tool_assembly.kind_cutting"),
            Self::Shaft => t!("tool_assembly.kind_shaft"),
            Self::Holder => t!("tool_assembly.kind_holder"),
            Self::ToolHolder => t!("tool_assembly.kind_tool_holder"),
        }
    }

    pub fn allows_material_removal(self) -> bool {
        matches!(self, Self::Cutting)
    }

    pub fn tag(self) -> u8 {
        self as u8
    }
}

/// One CAD solid bound into the assembly, tip-frame relative.
///
/// Coordinate convention (tool frame):
/// - Origin = tool tip
/// - +Z = tool axis toward spindle
/// - BREP local coords + `tip_origin` → tip frame
#[derive(Debug, Clone)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct ToolAssemblyCadComponent {
    pub kind: ToolAssemblyCadKind,
    pub brep_path: PathBuf,
    /// Translation of BREP local origin into tip frame [mm].
    pub tip_origin: DVec3,
    /// Unit axis of the component in tip frame (must be orthonormal with basis).
    pub axis_tip: DVec3,
    /// Optional source STEP path (identity / GUI).
    pub step_source: Option<PathBuf>,
    pub geometry_quality: GeometryQuality,
    pub geometry_version: u64,
    pub transform_version: u64,
    /// AABB of the solid in tip frame (for enclosure / profile cylinders).
    pub bounds_tip: Aabb,
    /// Cylinder used by Swept about `axis_tip` (identity or enclosing).
    pub enclosing_radius_mm: f64,
    pub enclosing_z0_mm: f64,
    pub enclosing_z1_mm: f64,
    /// Phase 13.32/13.33 — what Swept actually checks vs. CAD.
    pub checked_geometry: CheckedCollisionGeometry,
    /// Enclosure safety margin [mm] beyond Bnd gap.
    pub enclosure_tol_mm: f64,
    /// True when certified enclosure (or exact identity) succeeded.
    pub enclosure_proven: bool,
    /// Certified AABB used for ConservativeEnvelope (tip frame).
    pub certified_aabb: Option<Aabb>,
    /// Algorithm / OCCT mode tags for fingerprint + GUI.
    pub enclosure_algo_version: u64,
    pub enclosure_occt_mode: u8,
    pub enclosure_used_triangulation: bool,
    pub enclosure_used_shape_tolerance: bool,
    pub enclosure_bnd_gap_mm: f64,
    /// Phase 13.36 — catalogue vs verified CAD provenance (fingerprint-bound).
    pub geometry_provenance: GeometryProvenance,
    pub content_digest: IdentityDigest,
}

/// Complete CAD assembly attached to a cutting tool (runtime; not project-serde).
#[derive(Debug, Clone)]
pub struct ToolAssemblyCad {
    pub components: Vec<ToolAssemblyCadComponent>,
    /// True when Aufnahme is semantically required for this mount.
    pub tool_holder_required: bool,
    pub assembly_digest: IdentityDigest,
    pub notes: Vec<String>,
}

impl ToolAssemblyCad {
    pub fn component(&self, kind: ToolAssemblyCadKind) -> Option<&ToolAssemblyCadComponent> {
        self.components.iter().find(|c| c.kind == kind)
    }

    pub fn has_kind(&self, kind: ToolAssemblyCadKind) -> bool {
        self.component(kind).is_some()
    }

    /// Required for ExactBRep assembly claim: Schneide, Schaft, Halter (+ Aufnahme if required).
    pub fn missing_required(&self) -> Vec<ToolAssemblyCadKind> {
        let mut miss = Vec::new();
        for k in [
            ToolAssemblyCadKind::Cutting,
            ToolAssemblyCadKind::Shaft,
            ToolAssemblyCadKind::Holder,
        ] {
            if !self.has_kind(k) {
                miss.push(k);
            }
        }
        if self.tool_holder_required && !self.has_kind(ToolAssemblyCadKind::ToolHolder) {
            miss.push(ToolAssemblyCadKind::ToolHolder);
        }
        miss
    }

    pub fn all_exact_known(&self) -> bool {
        !self.components.is_empty()
            && self
                .components
                .iter()
                .all(|c| matches!(c.geometry_quality, GeometryQuality::ExactKnown))
    }

    /// Coverage from **checked** collision geometry (Phase 13.32) — not CAD file presence.
    pub fn overall_coverage(&self) -> (GeometryCoverage, bool, String) {
        if self.components.is_empty() {
            return (
                GeometryCoverage::Unsupported,
                false,
                t!("tool_assembly.no_components").into(),
            );
        }
        let missing = self.missing_required();
        if !missing.is_empty() {
            let names: Vec<_> = missing.iter().map(|k| k.label_de()).collect();
            return (
                GeometryCoverage::PartialCoverage,
                false,
                t!("tool_assembly.partial_missing", names = names.join(", ")),
            );
        }
        if !self.notes.is_empty() {
            return (
                GeometryCoverage::PartialCoverage,
                false,
                t!("tool_assembly.partial_notes", notes = self.notes.join("; ")),
            );
        }
        if self
            .components
            .iter()
            .any(|c| matches!(c.checked_geometry, CheckedCollisionGeometry::Unproven))
        {
            return (
                GeometryCoverage::Unsupported,
                false,
                t!("tool_assembly.unproven").into(),
            );
        }
        let all_exact_verified = self.components.iter().all(|c| {
            c.checked_geometry.allows_exact_brep()
                && c.enclosure_proven
                && c.geometry_provenance.allows_exact_brep_coverage()
        });
        if all_exact_verified && self.all_exact_known() {
            return (
                GeometryCoverage::ExactBrepContent,
                true,
                t!("tool_assembly.exact_verified").into(),
            );
        }
        let all_cons_proven = self
            .components
            .iter()
            .all(|c| c.checked_geometry.allows_conservative() && c.enclosure_proven);
        let any_catalogue = self.components.iter().any(|c| {
            matches!(
                c.geometry_provenance,
                GeometryProvenance::CatalogueSynthetic
            )
        });
        // Catalogue-synthetic solids approximate reality — never ExactBRep; not full Conservative either.
        if all_cons_proven && any_catalogue {
            return (
                GeometryCoverage::HeuristicToolAssembly,
                false,
                t!("tool_assembly.heuristic_catalogue").into(),
            );
        }
        if all_cons_proven {
            return (
                GeometryCoverage::AabbEnvelope,
                true,
                t!("tool_assembly.conservative_proven").into(),
            );
        }
        (
            GeometryCoverage::Unsupported,
            false,
            t!("tool_assembly.unproven_full").into(),
        )
    }

    pub fn classical_coverage_kind(&self) -> crate::cam::export_safety::ClassicalToolCoverageKind {
        let (cov, proven, _) = self.overall_coverage();
        match cov {
            GeometryCoverage::ExactBrepContent if proven => {
                crate::cam::export_safety::ClassicalToolCoverageKind::ExactBRep
            }
            GeometryCoverage::AabbEnvelope if proven => {
                crate::cam::export_safety::ClassicalToolCoverageKind::ConservativeEnclosureProven
            }
            GeometryCoverage::HeuristicToolAssembly => {
                crate::cam::export_safety::ClassicalToolCoverageKind::HeuristicCatalogue
            }
            GeometryCoverage::PartialCoverage | GeometryCoverage::Unsupported => {
                crate::cam::export_safety::ClassicalToolCoverageKind::Missing
            }
            _ => crate::cam::export_safety::ClassicalToolCoverageKind::HeuristicCatalogue,
        }
    }

    /// GUI / diagnosis lines (same source as coverage / collision binding).
    pub fn gui_lines(&self) -> Vec<String> {
        let (cov, _, reason) = self.overall_coverage();
        let mut lines = vec![t!(
            "tool_assembly.gui_head",
            reason = reason,
            coverage = cov.label_de(),
            occt = ENCLOSURE_OCCT_VERSION,
            algo = ENCLOSURE_ALGO_VERSION
        )];
        let dig = self.assembly_digest.to_hex();
        let dig_short = if dig.len() >= 12 {
            &dig[..12]
        } else {
            dig.as_str()
        };
        lines.push(t!("tool_assembly.gui_digest", digest = dig_short));
        for c in &self.components {
            lines.push(t!(
                "tool_assembly.gui_component",
                kind = c.kind.label_de(),
                checked = c.checked_geometry.label_de(),
                origin = c.geometry_provenance.label_de(),
                z0 = format!("{:.3}", c.enclosing_z0_mm),
                z1 = format!("{:.3}", c.enclosing_z1_mm),
                r = format!("{:.3}", c.enclosing_radius_mm),
                margin = format!("{:.4}", c.enclosure_tol_mm),
                gap = format!("{:.4}", c.enclosure_bnd_gap_mm),
                gap_in_get = ENCLOSURE_GAP_INCLUDED_IN_GET,
                tri = c.enclosure_used_triangulation,
                shape_tol = c.enclosure_used_shape_tolerance
            ));
        }
        for k in self.missing_required() {
            lines.push(format!("  {}", t!("tool_assembly.partial_missing", names = k.label_de())));
        }
        lines
    }
}

#[cfg(test)]
/// Validate tip-frame axis (finite, unit, 3-axis Z-aligned within tol).
pub fn validate_tip_axis(axis: DVec3, tol: f64) -> Result<DVec3, String> {
    if !axis.is_finite() {
        return Err("Werkzeugachse nicht endlich".into());
    }
    let n = axis.normalize_or_zero();
    if n.length_squared() < 1e-12 {
        return Err("Werkzeugachse Nullvektor".into());
    }
    // 3-axis: assembly solids must stay aligned with tip +Z (no 4/5-axis mount tilt).
    if (n - DVec3::Z).length() > tol && (n + DVec3::Z).length() > tol {
        return Err(format!(
            "Werkzeugachsenrotation außerhalb 3-Achs-Grenzen (axis={n:?})"
        ));
    }
    Ok(if n.z >= 0.0 { DVec3::Z } else { -DVec3::Z })
}

#[cfg(test)]
/// Reject non-orthonormal / non-finite tip-frame transforms.
pub fn validate_tip_basis(origin: DVec3, axis: DVec3) -> Result<(), String> {
    if !origin.is_finite() {
        return Err("ungültige Transformation: tip_origin nicht endlich".into());
    }
    let _ = validate_tip_axis(axis, 1e-6)?;
    // Basis around +Z is orthonormal by construction.
    let _ = DMat3::from_cols(DVec3::X, DVec3::Y, DVec3::Z);
    Ok(())
}

#[cfg(test)]
fn digest_component_bytes(path: &Path) -> Result<IdentityDigest, String> {
    let mut h = CanonicalHasher::new("tool_assembly_cad_component_file");
    h.str(path.to_string_lossy().as_ref());
    if path.is_file() {
        let bytes = std::fs::read(path).map_err(|e| format!("BREP lesen: {e}"))?;
        h.tag_u8(1);
        h.bytes_len_prefixed(&bytes);
    } else {
        h.tag_u8(0);
    }
    Ok(h.finalize())
}

fn quality_tag(q: GeometryQuality) -> u8 {
    match q {
        GeometryQuality::ExactKnown => 1,
        GeometryQuality::ConservativeBoundingVolume => 2,
        GeometryQuality::SimplifiedCylinder => 3,
        GeometryQuality::Incomplete => 4,
        GeometryQuality::Unknown => 5,
    }
}

/// Digest for one component (geometry + transform + kind + check mode).
pub fn digest_cad_component(c: &ToolAssemblyCadComponent) -> Result<IdentityDigest, String> {
    let mut h = CanonicalHasher::new("tool_assembly_cad_component");
    h.u64(ENCLOSURE_ALGO_VERSION);
    h.u64(TRANSFORM_ALGO_VERSION);
    h.str(ENCLOSURE_OCCT_VERSION);
    h.bool(ENCLOSURE_GAP_INCLUDED_IN_GET);
    h.tag_u8(c.kind.tag());
    h.str(c.brep_path.to_string_lossy().as_ref());
    if let Some(s) = &c.step_source {
        h.tag_u8(1);
        h.str(s.to_string_lossy().as_ref());
    } else {
        h.tag_u8(0);
    }
    h.vec3(c.tip_origin, "tip_origin")?;
    h.vec3(c.axis_tip, "axis_tip")?;
    h.tag_u8(quality_tag(c.geometry_quality));
    h.u64(c.geometry_version);
    h.u64(c.transform_version);
    h.f64(c.enclosing_radius_mm)?;
    h.f64(c.enclosing_z0_mm)?;
    h.f64(c.enclosing_z1_mm)?;
    h.tag_u8(c.checked_geometry.tag());
    h.tag_u8(c.geometry_provenance.tag());
    h.f64(c.enclosure_tol_mm)?;
    h.bool(c.enclosure_proven);
    h.u64(c.enclosure_algo_version);
    h.tag_u8(c.enclosure_occt_mode);
    h.bool(c.enclosure_used_triangulation);
    h.bool(c.enclosure_used_shape_tolerance);
    h.f64(c.enclosure_bnd_gap_mm)?;
    if let Some(bb) = &c.certified_aabb {
        h.tag_u8(1);
        h.vec3(bb.min, "cert.min")?;
        h.vec3(bb.max, "cert.max")?;
    } else {
        h.tag_u8(0);
    }
    h.vec3(c.bounds_tip.min, "bb.min")?;
    h.vec3(c.bounds_tip.max, "bb.max")?;
    h.bool(c.kind.allows_material_removal());
    Ok(h.finalize())
}

#[cfg(test)]
pub fn digest_tool_assembly_cad(asm: &ToolAssemblyCad) -> Result<IdentityDigest, String> {
    let mut h = CanonicalHasher::new("tool_assembly_cad");
    h.u64(ENCLOSURE_ALGO_VERSION);
    h.u64(TRANSFORM_ALGO_VERSION);
    h.str(ENCLOSURE_OCCT_VERSION);
    h.bool(ENCLOSURE_GAP_INCLUDED_IN_GET);
    h.bool(asm.tool_holder_required);
    h.usize(asm.components.len());
    // Order is semantically relevant (tip → spindle stacking).
    for c in &asm.components {
        let d = digest_cad_component(c)?;
        h.update(d.as_bytes());
        // Bind BREP file bytes when readable.
        let file_d = digest_component_bytes(&c.brep_path)?;
        h.update(file_d.as_bytes());
    }
    Ok(h.finalize())
}

#[cfg(test)]
/// Tip-frame point inside finite cylinder about +Z (axis must be ±Z after validation).
pub fn point_inside_tip_cylinder(p: DVec3, z0: f64, z1: f64, radius: f64, tol: f64) -> bool {
    let z_lo = z0.min(z1) - tol;
    let z_hi = z0.max(z1) + tol;
    if p.z < z_lo || p.z > z_hi {
        return false;
    }
    let radial = (p.x * p.x + p.y * p.y).sqrt();
    radial <= radius + tol
}

#[cfg(test)]
/// Derive conservative tip-frame cylinder from a certified AABB (+ margin).
///
/// \[
/// r = \sqrt{\max(|x_{min}|,|x_{max}|)^2 + \max(|y_{min}|,|y_{max}|)^2} + margin
/// \]
pub fn cylinder_from_certified_aabb(bb: &Aabb, margin_mm: f64) -> (f64, f64, f64) {
    let ax = bb.min.x.abs().max(bb.max.x.abs());
    let ay = bb.min.y.abs().max(bb.max.y.abs());
    let r = (ax * ax + ay * ay).sqrt() + margin_mm.max(0.0);
    let z0 = bb.min.z - margin_mm.max(0.0);
    let z1 = bb.max.z + margin_mm.max(0.0);
    (r, z0, z1)
}

#[cfg(test)]
/// Application margin only — Gap is already inside `Bnd_Box::Get()` (OCCT 7.8 and 8.0).
pub fn application_enclosure_margin(app_tol_mm: f64, reported_gap: f64) -> Result<f64, String> {
    if !app_tol_mm.is_finite() || app_tol_mm < 0.0 {
        return Err("ungültige Anwendungstoleranz".into());
    }
    if !reported_gap.is_finite() || reported_gap < 0.0 {
        return Err("ungültiger Bnd_Box::Gap (NaN/Inf/negativ) — Unproven".into());
    }
    // Gap is informational / fingerprint-bound; not added again into geometry.
    let _ = ENCLOSURE_GAP_INCLUDED_IN_GET;
    Ok(app_tol_mm)
}

#[cfg(test)]
/// Certified enclosure via BRepBndLib::AddOptimal (no triangulation, shape tol on).
///
/// Returns the minimal conservative cylinder that covers the certified AABB.
/// Face-wire sampling is **not** used for this proof.
///
/// Margin convention (13.34): `Get()` bounds already include Gap; add only `ENCLOSURE_TOL_MM`.
pub fn certify_enclosing_cylinder(
    brep: &Path,
    tip_origin: DVec3,
    margin_mm: f64,
) -> Result<(Aabb, f64, f64, f64, f64, String), String> {
    if !tip_origin.is_finite() {
        return Err("tip_origin nicht endlich — Unproven".into());
    }
    let aabb = brep_optimal_aabb_tip(
        brep,
        tip_origin,
        ENCLOSURE_USES_TRIANGULATION,
        ENCLOSURE_USES_SHAPE_TOLERANCE,
    );
    if !aabb.ok {
        return Err(format!(
            "AddOptimal AABB fehlgeschlagen (status={})",
            aabb.status_code
        ));
    }
    if aabb.used_triangulation {
        return Err("AddOptimal verwendete Triangulation — kein Zertifikat".into());
    }
    if !aabb.min.is_finite() || !aabb.max.is_finite() {
        return Err("AddOptimal AABB nicht endlich — Unproven".into());
    }
    let margin = application_enclosure_margin(margin_mm, aabb.gap)?;
    let bb = Aabb {
        min: aabb.min,
        max: aabb.max,
    };
    let (r, z0, z1) = cylinder_from_certified_aabb(&bb, margin);
    if !(r.is_finite() && r > 0.0 && z1 > z0) {
        return Err("zertifizierte Hülle numerisch ungültig".into());
    }
    let msg = format!(
        "AddOptimal AABB→Zylinder r={r:.6} z=[{z0:.6},{z1:.6}] gap={:.6} app_margin={margin:.6} (GetIncludesGap,noTri,shapeTol,OCCT {ENCLOSURE_OCCT_VERSION})",
        aabb.gap
    );
    Ok((bb, r, z0, z1, aabb.gap, msg))
}

#[cfg(test)]
/// True if claimed cylinder fully covers the certified envelope cylinder.
pub fn claimed_covers_certified(
    claim_r: f64,
    claim_z0: f64,
    claim_z1: f64,
    cert_r: f64,
    cert_z0: f64,
    cert_z1: f64,
    tol: f64,
) -> bool {
    claim_r + tol >= cert_r && claim_z0 - tol <= cert_z0 && claim_z1 + tol >= cert_z1
}

#[cfg(test)]
/// Diagnostic only (Phase 13.32 legacy): face-wire samples — **not** a Freigabegrund.
pub fn prove_enclosure_surface_samples(
    brep: &Path,
    tip_origin: DVec3,
    z0: f64,
    z1: f64,
    radius: f64,
    tol: f64,
) -> Result<(bool, usize, String), String> {
    let wires = query_brep_face_wire_points(brep, (tol * 10.0).max(0.05).min(0.5));
    let mut n = 0usize;
    for w in &wires {
        for lp in &w.points {
            let p = *lp + tip_origin;
            n += 1;
            if !point_inside_tip_cylinder(p, z0, z1, radius, tol) {
                return Ok((
                    false,
                    n,
                    format!(
                        "Sample außerhalb Hülle: p=({:.4},{:.4},{:.4}) r≤{radius} z=[{z0},{z1}]",
                        p.x, p.y, p.z
                    ),
                ));
            }
        }
    }
    if n == 0 {
        return Ok((false, 0, "Keine Wire-Samples".into()));
    }
    Ok((
        true,
        n,
        format!("DIAGNOSTIK: {n} Wire-Samples innerhalb — kein vollständiger Einschließungsbeweis"),
    ))
}

#[cfg(test)]
/// Independent ExactIdenticalCylinder check (Phase 13.34).
///
/// Requires: single solid, matching lateral cylinder face(s), and certified AABB
/// inside the claimed cylinder band. A lateral protrusion enlarges the AABB beyond
/// `radius` → Exact rejected (Conservative may still apply separately).
///
/// Note: AABB→√(x²+y²) is a conservative *wrapper*; identity uses the AABB band
/// check (|x|,|y|≤r), not that the √2 wrapper fits inside the claim.
pub fn prove_exact_identical_cylinder(
    brep: &Path,
    tip_origin: DVec3,
    z0: f64,
    z1: f64,
    radius: f64,
    tol: f64,
) -> Result<(bool, String), String> {
    if !tip_origin.is_finite() || !radius.is_finite() || radius <= 0.0 {
        return Ok((false, "ungültige Exact-Parameter".into()));
    }
    match validate_brep(brep) {
        BrepValidation::Ok { solids, .. } if solids == 1 => {}
        BrepValidation::Ok { solids, .. } => {
            return Ok((
                false,
                format!("{solids} Solids — ExactIdentical erfordert genau ein Solid"),
            ));
        }
        BrepValidation::FacesOnly { .. } => {
            return Ok((false, "nur Faces — kein Solid für ExactIdentical".into()));
        }
        other => {
            return Ok((
                false,
                format!("BREP-Validierung für ExactIdentical: {other:?}"),
            ));
        }
    }
    let cyls = query_brep_cylinders(brep);
    let lateral: Vec<_> = cyls.iter().filter(|c| c.is_cylinder).collect();
    if lateral.is_empty() {
        return Ok((
            false,
            "kein Zylinder-Face im BREP — keine Exact-Identität".into(),
        ));
    }
    let mut matched = false;
    for c in &lateral {
        let axis = dvec3(c.ax, c.ay, c.az).normalize_or_zero();
        if (axis - DVec3::Z).length() > 1e-3 && (axis + DVec3::Z).length() > 1e-3 {
            continue;
        }
        if (c.radius - radius).abs() > tol.max(1e-4) * 10.0 && (c.radius - radius).abs() > 1e-3 {
            continue;
        }
        matched = true;
        break;
    }
    if !matched {
        return Ok((
            false,
            format!("kein laterales Zylinder-Face mit r≈{radius} / Achse ±Z"),
        ));
    }
    let aabb = brep_optimal_aabb_tip(
        brep,
        tip_origin,
        ENCLOSURE_USES_TRIANGULATION,
        ENCLOSURE_USES_SHAPE_TOLERANCE,
    );
    if !aabb.ok || aabb.used_triangulation {
        return Ok((
            false,
            "AddOptimal für Identitäts-AABB fehlgeschlagen".into(),
        ));
    }
    if !aabb.gap.is_finite() || aabb.gap < 0.0 {
        return Ok((false, "ungültiger Gap bei Identitäts-AABB".into()));
    }
    // Get() already includes gap — band is application tol only.
    let band = tol.max(1e-3).max(radius * 1e-4);
    let ax = aabb.min.x.abs().max(aabb.max.x.abs());
    let ay = aabb.min.y.abs().max(aabb.max.y.abs());
    if ax > radius + band || ay > radius + band {
        return Ok((
            false,
            format!(
                "AddOptimal AABB ragt radial über Anspruch (ax={ax:.4} ay={ay:.4} > r={radius}+{band:.4}) — kein ExactIdentical"
            ),
        ));
    }
    // Full radial corner check √(ax²+ay²) must stay ≤ r√2 + band (axis-aligned cylinder AABB).
    let corner_r = (ax * ax + ay * ay).sqrt();
    let corner_lim = radius * std::f64::consts::SQRT_2 + band;
    if corner_r > corner_lim {
        return Ok((
            false,
            format!(
                "AABB-Ecke √(x²+y²)={corner_r:.4} > r√2+band={corner_lim:.4} — Vorsprung/Exzenter"
            ),
        ));
    }
    if aabb.min.z < z0 - band || aabb.max.z > z1 + band {
        return Ok((
            false,
            format!(
                "AddOptimal AABB axial außerhalb Anspruch z=[{:.4},{:.4}] vs [{z0},{z1}]",
                aabb.min.z, aabb.max.z
            ),
        ));
    }
    Ok((
        true,
        format!(
            "1 Solid; Zylinder-Face r≈{radius} ±Z; AddOptimal-AABB ⊆ Zylinderband (gap={:.4}, GetIncludesGap)",
            aabb.gap
        ),
    ))
}

#[cfg(test)]
/// Re-validate a stored component certificate against current BREP + live AddOptimal.
pub fn verify_component_certificate(c: &ToolAssemblyCadComponent) -> Result<(), String> {
    if c.enclosure_algo_version != ENCLOSURE_ALGO_VERSION {
        return Err(format!(
            "Algorithmusversion stale: stored={} live={ENCLOSURE_ALGO_VERSION}",
            c.enclosure_algo_version
        ));
    }
    let _file = digest_component_bytes(&c.brep_path)?;
    match c.checked_geometry {
        CheckedCollisionGeometry::Unproven => {
            Ok(()) // nothing proven to re-validate
        }
        CheckedCollisionGeometry::ExactIdenticalCylinder => {
            let (ok, msg) = prove_exact_identical_cylinder(
                &c.brep_path,
                c.tip_origin,
                c.enclosing_z0_mm,
                c.enclosing_z1_mm,
                c.enclosing_radius_mm,
                c.enclosure_tol_mm,
            )?;
            if !ok {
                return Err(format!("ExactIdentical nicht mehr gültig: {msg}"));
            }
            let (bb, _cr, _cz0, _cz1, gap, _) =
                certify_enclosing_cylinder(&c.brep_path, c.tip_origin, c.enclosure_tol_mm)?;
            if let Some(stored) = &c.certified_aabb {
                if (stored.min - bb.min).length() > 1e-4 || (stored.max - bb.max).length() > 1e-4 {
                    return Err("Exact: Zertifikat-AABB weicht von Live-AddOptimal ab".into());
                }
            }
            if (gap - c.enclosure_bnd_gap_mm).abs() > 1e-6 {
                return Err("Exact: Gap geändert".into());
            }
            Ok(())
        }
        CheckedCollisionGeometry::ConservativeEnclosingCylinder => {
            let (bb, cert_r, cert_z0, cert_z1, gap, _) =
                certify_enclosing_cylinder(&c.brep_path, c.tip_origin, c.enclosure_tol_mm)?;
            if !claimed_covers_certified(
                c.enclosing_radius_mm,
                c.enclosing_z0_mm,
                c.enclosing_z1_mm,
                cert_r,
                cert_z0,
                cert_z1,
                c.enclosure_tol_mm,
            ) {
                return Err(format!(
                    "Conservative: gespeicherte Hülle deckt Live-Zertifikat nicht mehr (live r={cert_r})"
                ));
            }
            if let Some(stored) = &c.certified_aabb {
                if (stored.min - bb.min).length() > 1e-4 || (stored.max - bb.max).length() > 1e-4 {
                    return Err("Conservative: Zertifikat-AABB weicht ab".into());
                }
            }
            if (gap - c.enclosure_bnd_gap_mm).abs() > 1e-6 {
                return Err("Conservative: Gap geändert".into());
            }
            Ok(())
        }
    }
}

#[cfg(test)]
fn cylinder_bounds_tip(z0: f64, z1: f64, radius: f64) -> Aabb {
    let z_lo = z0.min(z1);
    let z_hi = z0.max(z1);
    Aabb {
        min: dvec3(-radius, -radius, z_lo),
        max: dvec3(radius, radius, z_hi),
    }
}

#[cfg(test)]
/// Catalogue-synthesized cylinder (ExactIdentical geometrically, Heuristic for coverage).
pub fn materialize_cylinder_component(
    dir: &Path,
    kind: ToolAssemblyCadKind,
    name: &str,
    z0_mm: f64,
    z1_mm: f64,
    radius_mm: f64,
    geometry_version: u64,
) -> Result<ToolAssemblyCadComponent, String> {
    materialize_cylinder_component_with_provenance(
        dir,
        kind,
        name,
        z0_mm,
        z1_mm,
        radius_mm,
        geometry_version,
        GeometryProvenance::CatalogueSynthetic,
    )
}

#[cfg(test)]
/// Verified CAD cylinder solid — ExactIdentical + ExactBRep-eligible provenance.
pub fn materialize_verified_cad_cylinder_component(
    dir: &Path,
    kind: ToolAssemblyCadKind,
    name: &str,
    z0_mm: f64,
    z1_mm: f64,
    radius_mm: f64,
    geometry_version: u64,
) -> Result<ToolAssemblyCadComponent, String> {
    materialize_cylinder_component_with_provenance(
        dir,
        kind,
        name,
        z0_mm,
        z1_mm,
        radius_mm,
        geometry_version,
        GeometryProvenance::VerifiedCadSolid,
    )
}

#[cfg(test)]
fn materialize_cylinder_component_with_provenance(
    dir: &Path,
    kind: ToolAssemblyCadKind,
    name: &str,
    z0_mm: f64,
    z1_mm: f64,
    radius_mm: f64,
    geometry_version: u64,
    provenance: GeometryProvenance,
) -> Result<ToolAssemblyCadComponent, String> {
    if !(radius_mm.is_finite() && radius_mm > 0.0 && z1_mm > z0_mm) {
        return Err(format!(
            "{}: ungültige Zylindermaße r={radius_mm} z=[{z0_mm},{z1_mm}]",
            kind.label_de()
        ));
    }
    validate_tip_basis(DVec3::ZERO, DVec3::Z)?;
    let _ = std::fs::create_dir_all(dir);
    let height = z1_mm - z0_mm;
    let origin = dvec3(0.0, 0.0, z0_mm);
    let path = materialize_cylinder_brep(dir, name, origin, DVec3::Z, radius_mm, height)
        .ok_or_else(|| format!("{}: BREP-Schreiben fehlgeschlagen", kind.label_de()))?;
    let (vres, reason, q) = validate_shape(&path);
    if !vres.allows_clear_claim() {
        return Err(format!("{}: {reason}", kind.label_de()));
    }
    // Independent identity: cylinder faces + certified AABB ⊆ claim (not construction alone).
    let (proven, proof_msg) = prove_exact_identical_cylinder(
        &path,
        DVec3::ZERO,
        z0_mm,
        z1_mm,
        radius_mm,
        ENCLOSURE_TOL_MM,
    )?;
    if !proven {
        return Err(format!(
            "{}: Exact-Identität nicht bestätigt — {proof_msg}",
            kind.label_de()
        ));
    }
    let (cert_bb, _cr, _cz0, _cz1, gap, _) =
        certify_enclosing_cylinder(&path, DVec3::ZERO, ENCLOSURE_TOL_MM)?;
    let bounds = cylinder_bounds_tip(z0_mm, z1_mm, radius_mm);
    let mut c = ToolAssemblyCadComponent {
        kind,
        brep_path: path,
        tip_origin: DVec3::ZERO,
        axis_tip: DVec3::Z,
        step_source: None,
        geometry_quality: q,
        geometry_version,
        transform_version: 1,
        bounds_tip: bounds,
        enclosing_radius_mm: radius_mm,
        enclosing_z0_mm: z0_mm,
        enclosing_z1_mm: z1_mm,
        checked_geometry: CheckedCollisionGeometry::ExactIdenticalCylinder,
        enclosure_tol_mm: ENCLOSURE_TOL_MM,
        enclosure_proven: true,
        certified_aabb: Some(cert_bb),
        enclosure_algo_version: ENCLOSURE_ALGO_VERSION,
        enclosure_occt_mode: ENCLOSURE_OCCT_MODE,
        enclosure_used_triangulation: ENCLOSURE_USES_TRIANGULATION,
        enclosure_used_shape_tolerance: ENCLOSURE_USES_SHAPE_TOLERANCE,
        enclosure_bnd_gap_mm: gap,
        geometry_provenance: provenance,
        content_digest: IdentityDigest::ZERO,
    };
    c.content_digest = digest_cad_component(&c)?;
    Ok(c)
}

#[cfg(test)]
/// Bind an existing BREP solid with a swept enclosing cylinder (not Exact unless identical).
///
/// Complex solids → at best ConservativeEnclosingCylinder after surface proof.
/// Failed / empty proof → Unproven (Unknown coverage).
pub fn bind_brep_with_enclosing_cylinder(
    brep: &Path,
    kind: ToolAssemblyCadKind,
    tip_origin: DVec3,
    axis_tip: DVec3,
    enclosing_z0_mm: f64,
    enclosing_z1_mm: f64,
    enclosing_radius_mm: f64,
    step_source: Option<PathBuf>,
    geometry_version: u64,
    transform_version: u64,
    claim_exact_identical: bool,
) -> Result<ToolAssemblyCadComponent, String> {
    validate_tip_basis(tip_origin, axis_tip)?;
    let axis = validate_tip_axis(axis_tip, 1e-6)?;
    if !(enclosing_radius_mm.is_finite()
        && enclosing_radius_mm > 0.0
        && enclosing_z1_mm > enclosing_z0_mm)
    {
        return Err("ungültige Einschließungsmaße".into());
    }
    let (vres, reason, q) = validate_shape(brep);
    if matches!(
        vres,
        crate::cam::rest_machining::brep_collision::BrepCollisionResult::InvalidGeometry
    ) {
        return Err(format!("{}: {reason}", kind.label_de()));
    }
    // Certified enclosure — never face-wire samples alone.
    let cert = certify_enclosing_cylinder(brep, tip_origin, ENCLOSURE_TOL_MM);
    let (checked, enclosure_proven, use_r, use_z0, use_z1, cert_bb, gap) = match cert {
        Ok((bb, cert_r, cert_z0, cert_z1, gap, _msg)) => {
            if claim_exact_identical {
                match prove_exact_identical_cylinder(
                    brep,
                    tip_origin,
                    enclosing_z0_mm,
                    enclosing_z1_mm,
                    enclosing_radius_mm,
                    ENCLOSURE_TOL_MM,
                ) {
                    Ok((true, _)) => (
                        CheckedCollisionGeometry::ExactIdenticalCylinder,
                        true,
                        enclosing_radius_mm,
                        enclosing_z0_mm,
                        enclosing_z1_mm,
                        Some(bb),
                        gap,
                    ),
                    _ => (
                        CheckedCollisionGeometry::Unproven,
                        false,
                        enclosing_radius_mm,
                        enclosing_z0_mm,
                        enclosing_z1_mm,
                        Some(bb),
                        gap,
                    ),
                }
            } else if claimed_covers_certified(
                enclosing_radius_mm,
                enclosing_z0_mm,
                enclosing_z1_mm,
                cert_r,
                cert_z0,
                cert_z1,
                ENCLOSURE_TOL_MM,
            ) {
                // Claimed Swept cylinder covers certified envelope → Conservative.
                (
                    CheckedCollisionGeometry::ConservativeEnclosingCylinder,
                    true,
                    enclosing_radius_mm,
                    enclosing_z0_mm,
                    enclosing_z1_mm,
                    Some(bb),
                    gap,
                )
            } else {
                // Too-small / misaligned claim — never Freigabe on an unproven under-envelope.
                (
                    CheckedCollisionGeometry::Unproven,
                    false,
                    enclosing_radius_mm,
                    enclosing_z0_mm,
                    enclosing_z1_mm,
                    Some(bb),
                    gap,
                )
            }
        }
        Err(_) => (
            CheckedCollisionGeometry::Unproven,
            false,
            enclosing_radius_mm,
            enclosing_z0_mm,
            enclosing_z1_mm,
            None,
            0.0,
        ),
    };
    let bounds = cylinder_bounds_tip(use_z0, use_z1, use_r);
    let provenance = match checked {
        CheckedCollisionGeometry::ExactIdenticalCylinder => GeometryProvenance::VerifiedCadSolid,
        CheckedCollisionGeometry::ConservativeEnclosingCylinder => {
            GeometryProvenance::CertifiedConservativeCad
        }
        CheckedCollisionGeometry::Unproven => GeometryProvenance::UnprovenSource,
    };
    let mut c = ToolAssemblyCadComponent {
        kind,
        brep_path: brep.to_path_buf(),
        tip_origin,
        axis_tip: axis,
        step_source,
        geometry_quality: q,
        geometry_version,
        transform_version,
        bounds_tip: bounds,
        enclosing_radius_mm: use_r,
        enclosing_z0_mm: use_z0,
        enclosing_z1_mm: use_z1,
        checked_geometry: checked,
        enclosure_tol_mm: ENCLOSURE_TOL_MM,
        enclosure_proven,
        certified_aabb: cert_bb,
        enclosure_algo_version: ENCLOSURE_ALGO_VERSION,
        enclosure_occt_mode: ENCLOSURE_OCCT_MODE,
        enclosure_used_triangulation: ENCLOSURE_USES_TRIANGULATION,
        enclosure_used_shape_tolerance: ENCLOSURE_USES_SHAPE_TOLERANCE,
        enclosure_bnd_gap_mm: gap,
        geometry_provenance: provenance,
        content_digest: IdentityDigest::ZERO,
    };
    c.content_digest = digest_cad_component(&c)?;
    Ok(c)
}

#[cfg(test)]
/// Assemble components; recomputes assembly digest.
pub fn assemble_tool_cad(
    components: Vec<ToolAssemblyCadComponent>,
    tool_holder_required: bool,
) -> Result<ToolAssemblyCad, String> {
    // Gap check: adjacent required stack must abut (no collision bypass gaps).
    let mut notes = Vec::new();
    let mut by_z: Vec<_> = components
        .iter()
        .filter(|c| {
            matches!(
                c.kind,
                ToolAssemblyCadKind::Cutting
                    | ToolAssemblyCadKind::Shaft
                    | ToolAssemblyCadKind::Holder
                    | ToolAssemblyCadKind::ToolHolder
            )
        })
        .collect();
    by_z.sort_by(|a, b| {
        a.enclosing_z0_mm
            .partial_cmp(&b.enclosing_z0_mm)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    for w in by_z.windows(2) {
        let gap = w[1].enclosing_z0_mm - w[0].enclosing_z1_mm;
        if gap > 1e-3 {
            notes.push(format!(
                "axiale Lücke {:.4} mm zwischen {} und {} — PartialCoverage",
                gap,
                w[0].kind.label_de(),
                w[1].kind.label_de()
            ));
        }
    }
    // Cutting must never be classified as holder.
    for c in &components {
        if c.kind.allows_material_removal() && !matches!(c.kind, ToolAssemblyCadKind::Cutting) {
            return Err("Nicht-Schneiden-Komponente als Materialabtrag markiert".into());
        }
        if matches!(c.kind, ToolAssemblyCadKind::Cutting) && !c.kind.allows_material_removal() {
            return Err("Schneide ohne Materialabtragsfreigabe".into());
        }
    }
    let mut asm = ToolAssemblyCad {
        components,
        tool_holder_required,
        assembly_digest: IdentityDigest::ZERO,
        notes,
    };
    asm.assembly_digest = digest_tool_assembly_cad(&asm)?;
    Ok(asm)
}

#[cfg(test)]
/// Catalogue-dimension cylinder stack — geometrically ExactIdentical, coverage Heuristic.
///
/// Phase 13.36: catalogue synthesis must not claim ExactBRep. Prefer
/// [`attach_verified_cad_cylinder_assembly`] for ExactBRep / Unrestricted tests.
pub fn attach_exact_cylinder_assembly(
    tool: &mut CuttingToolSpec,
    dir: &Path,
) -> Result<(), String> {
    attach_cylinder_assembly_with_provenance(tool, dir, GeometryProvenance::CatalogueSynthetic)
}

#[cfg(test)]
/// Verified CAD cylinder stack — ExactBRep-eligible (standalone CAD solids).
pub fn attach_verified_cad_cylinder_assembly(
    tool: &mut CuttingToolSpec,
    dir: &Path,
) -> Result<(), String> {
    attach_cylinder_assembly_with_provenance(tool, dir, GeometryProvenance::VerifiedCadSolid)
}

#[cfg(test)]
fn attach_cylinder_assembly_with_provenance(
    tool: &mut CuttingToolSpec,
    dir: &Path,
    provenance: GeometryProvenance,
) -> Result<(), String> {
    let fr = tool.diameter * 0.5;
    let fl = tool.flute_length.max(0.1);
    let noncut = (tool.overall_length - fl).max(0.0);
    let shaft_l = (noncut * 0.4).max(0.1);
    let holder_l = (noncut - shaft_l).max(0.1);
    let shaft_r = fr.max(tool.holder_radius() * 0.65);
    let holder_r = tool.holder_radius();
    let cut_name = format!("cut_{}", tool.id.0);
    let shaft_name = format!("shaft_{}", tool.id.0);
    let holder_name = format!("holder_{}", tool.id.0);
    let cutting = materialize_cylinder_component_with_provenance(
        dir,
        ToolAssemblyCadKind::Cutting,
        &cut_name,
        0.0,
        fl,
        fr,
        1,
        provenance,
    )?;
    let shaft = materialize_cylinder_component_with_provenance(
        dir,
        ToolAssemblyCadKind::Shaft,
        &shaft_name,
        fl,
        fl + shaft_l,
        shaft_r,
        1,
        provenance,
    )?;
    let holder = materialize_cylinder_component_with_provenance(
        dir,
        ToolAssemblyCadKind::Holder,
        &holder_name,
        fl + shaft_l,
        fl + shaft_l + holder_l,
        holder_r,
        1,
        provenance,
    )?;
    let asm = assemble_tool_cad(vec![cutting, shaft, holder], false)?;
    tool.assembly_cad = Some(asm);
    Ok(())
}

/// Apply CAD enclosing cylinders onto the catalogue profile (Swept input).
pub fn profile_from_tool_with_cad(tool: &CuttingToolSpec) -> ToolAssemblyProfile {
    let mut profile = ToolAssemblyProfile::from_tool_catalogue_only(tool);
    let Some(asm) = tool.assembly_cad.as_ref() else {
        return profile;
    };
    if let Some(c) = asm.component(ToolAssemblyCadKind::Cutting) {
        profile.flute_radius_mm = c.enclosing_radius_mm;
        profile.flute_length_mm = (c.enclosing_z1_mm - c.enclosing_z0_mm).max(0.0);
        profile.diameter_mm = c.enclosing_radius_mm * 2.0;
        profile.tip_to_flute_end_mm = c.enclosing_z1_mm;
    }
    if let Some(c) = asm.component(ToolAssemblyCadKind::Shaft) {
        profile.shaft_radius_mm = Some(c.enclosing_radius_mm);
        profile.shaft_length_mm = Some((c.enclosing_z1_mm - c.enclosing_z0_mm).max(0.0));
        // Neck omitted when CAD shaft present — avoid inventing extra gaps.
        profile.neck_radius_mm = None;
        profile.neck_length_mm = None;
    }
    if let Some(c) = asm.component(ToolAssemblyCadKind::Holder) {
        profile.holder_steps.clear(); // the CAD holder counts, not the mount's steps
        profile.holder_radius_mm = Some(c.enclosing_radius_mm);
        profile.holder_length_mm = Some((c.enclosing_z1_mm - c.enclosing_z0_mm).max(0.0));
        profile.holder_geometry_known =
            c.checked_geometry.allows_conservative() && c.enclosure_proven;
        profile.notes.clear();
        profile.notes.push(c.checked_geometry.label_de().into());
    }
    if let Some(c) = asm.component(ToolAssemblyCadKind::ToolHolder) {
        // Append Aufnahme length onto holder stack for swept (non-cutting).
        let extra = (c.enclosing_z1_mm - c.enclosing_z0_mm).max(0.0);
        let r = c.enclosing_radius_mm;
        profile.holder_steps.clear();
        profile.holder_length_mm = Some(profile.holder_length_mm.unwrap_or(0.0) + extra);
        profile.holder_radius_mm = Some(profile.holder_radius_mm.unwrap_or(0.0).max(r));
        if !(c.checked_geometry.allows_conservative() && c.enclosure_proven) {
            profile.holder_geometry_known = false;
        }
        profile
            .notes
            .push(t!("tool_assembly.tool_holder_in_holder").into());
    }
    let (cov, _, reason) = asm.overall_coverage();
    if matches!(
        cov,
        GeometryCoverage::PartialCoverage | GeometryCoverage::Unsupported
    ) {
        profile.holder_geometry_known = false;
        profile.notes.push(reason);
        profile.notes.extend(asm.notes.iter().cloned());
    }
    // Unproven checked geometry must never claim holder Clear.
    if asm
        .components
        .iter()
        .any(|c| matches!(c.checked_geometry, CheckedCollisionGeometry::Unproven))
    {
        profile.holder_geometry_known = false;
    }
    profile
}

#[cfg(test)]
/// Cache directory for tool-assembly BREPs.
pub fn tool_assembly_cad_cache_dir() -> PathBuf {
    PathBuf::from(std::env::var_os("HOME").unwrap_or_else(|| ".".into()))
        .join(".cache/cam-develop/phase13_34/tool_brep")
}

#[cfg(test)]
/// Materialize a non-cylinder (box) solid; Swept uses certified AddOptimal envelope.
///
/// `enclosing_*` are optional minimum claims: if they fully cover the certificate they
/// are kept; otherwise the certified envelope itself is used (still ConservativeEnvelope).
pub fn materialize_box_component_conservative(
    dir: &Path,
    kind: ToolAssemblyCadKind,
    name: &str,
    box_min: DVec3,
    box_max: DVec3,
    enclosing_z0: f64,
    enclosing_z1: f64,
    enclosing_radius: f64,
    geometry_version: u64,
) -> Result<ToolAssemblyCadComponent, String> {
    use crate::cam::rest_machining::brep_collision::materialize_aabb_box_brep;
    let _ = std::fs::create_dir_all(dir);
    let path = materialize_aabb_box_brep(dir, name, box_min, box_max)
        .ok_or_else(|| format!("{}: Box-BREP fehlgeschlagen", kind.label_de()))?;
    let (_bb, cert_r, cert_z0, cert_z1, _gap, _) =
        certify_enclosing_cylinder(&path, DVec3::ZERO, ENCLOSURE_TOL_MM)?;
    let (z0, z1, r) = if claimed_covers_certified(
        enclosing_radius,
        enclosing_z0,
        enclosing_z1,
        cert_r,
        cert_z0,
        cert_z1,
        ENCLOSURE_TOL_MM,
    ) {
        (enclosing_z0, enclosing_z1, enclosing_radius)
    } else {
        (cert_z0, cert_z1, cert_r)
    };
    bind_brep_with_enclosing_cylinder(
        &path,
        kind,
        DVec3::ZERO,
        DVec3::Z,
        z0,
        z1,
        r,
        None,
        geometry_version,
        1,
        false,
    )
}

#[cfg(test)]
/// Bind BREP using the **certified** envelope as Swept cylinder (ConservativeEnvelope).
pub fn bind_brep_certified_envelope(
    brep: &Path,
    kind: ToolAssemblyCadKind,
    tip_origin: DVec3,
    axis_tip: DVec3,
    step_source: Option<PathBuf>,
    geometry_version: u64,
    transform_version: u64,
) -> Result<ToolAssemblyCadComponent, String> {
    let (bb, r, z0, z1, _gap, _) = certify_enclosing_cylinder(brep, tip_origin, ENCLOSURE_TOL_MM)?;
    let _ = bb;
    bind_brep_with_enclosing_cylinder(
        brep,
        kind,
        tip_origin,
        axis_tip,
        z0,
        z1,
        r,
        step_source,
        geometry_version,
        transform_version,
        false,
    )
}

#[cfg(test)]
mod smoke {
    use super::*;
    use crate::scene::object_id::ToolId;

    #[test]
    fn catalogue_cylinder_assembly_is_heuristic() {
        let dir = tool_assembly_cad_cache_dir().join("smoke_cat");
        let mut t = CuttingToolSpec::end_mill(ToolId(99), "t", 6.0);
        t.flute_length = 20.0;
        t.overall_length = 60.0;
        attach_exact_cylinder_assembly(&mut t, &dir).unwrap();
        let asm = t.assembly_cad.as_ref().unwrap();
        let (cov, proven, _) = asm.overall_coverage();
        assert!(!proven);
        assert_eq!(cov, GeometryCoverage::HeuristicToolAssembly);
        assert!(
            !asm.component(ToolAssemblyCadKind::Holder)
                .unwrap()
                .kind
                .allows_material_removal()
        );
    }

    #[test]
    fn verified_cylinder_assembly_is_exact_brep() {
        let dir = tool_assembly_cad_cache_dir().join("smoke_ver");
        let mut t = CuttingToolSpec::end_mill(ToolId(98), "t", 6.0);
        t.flute_length = 20.0;
        t.overall_length = 60.0;
        attach_verified_cad_cylinder_assembly(&mut t, &dir).unwrap();
        let asm = t.assembly_cad.as_ref().unwrap();
        let (cov, proven, _) = asm.overall_coverage();
        assert!(proven);
        assert_eq!(cov, GeometryCoverage::ExactBrepContent);
    }
}

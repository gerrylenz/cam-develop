//! Phase 13.25/13.26 — CAM job identity fingerprints and stale-state checks.
//!
//! Four separated identities (no single overloaded hash):
//! - [`ToolpathFingerprint`] — geometric path + motion/feed semantics
//! - [`CamJobFingerprint`] — full safety/result-relevant job inputs
//! - [`PreparedExportFingerprint`] — sealed export representation
//! - [`PreflightFingerprint`] — inputs the collision/engage/sim ran against
//!
//! Phase 13.26: authoritative digests are BLAKE3-256 ([`IdentityDigest`]).
//! Optional FNV-style `fast_u64` is a filter only.

use crate::cam::identity_hash::{CanonicalHasher, digest_brep_text, digest_to_u64};
use crate::cam::rest_machining::accessibility::ToolAssemblyProfile;
use crate::cam::rest_machining::components::RestMaterialFingerprint;
use crate::cam::rest_machining::obstacles::{CadObstacleGeometry, GeometryQuality};
use crate::cam::tool::CuttingToolSpec;
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::cam::wcs::WcsFrame;
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;
use std::path::Path;

pub use crate::cam::identity_hash::IdentityDigest;

/// How geometry entered the safety identity (coverage honesty).
///
/// Phase 13.27 policy mapping:
/// - `ExactBrepContent` → ExactBRep
/// - `CadObstacleRef` → ExactBRep or ConservativeEnvelope (via quality)
/// - `AabbEnvelope` → ConservativeEnvelope **only** if enclosure proven
/// - `HeuristicToolAssembly` → HeuristicApproximation (not proven enclosure)
/// - `PartialCoverage` → PartialCoverage
/// - `Unsupported` → Unknown
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GeometryCoverage {
    /// Full B-Rep text content hashed / checked.
    ExactBrepContent = 1,
    /// CAD obstacle with file + placement versions.
    CadObstacleRef = 2,
    /// World AABB envelope (conservative only when enclosure proven).
    AabbEnvelope = 3,
    /// Catalogue heuristic cylinder stack (not STEP holder).
    HeuristicToolAssembly = 4,
    /// Not available / not checked.
    Unsupported = 5,
    /// Relevant geometry only partly represented or enclosure unproven.
    PartialCoverage = 6,
}

impl GeometryCoverage {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::ExactBrepContent => "ExactBRep",
            Self::CadObstacleRef => "CadObstacleRef",
            Self::AabbEnvelope => "AabbEnvelope",
            Self::HeuristicToolAssembly => "HeuristicApproximation",
            Self::Unsupported => "Unknown",
            Self::PartialCoverage => "PartialCoverage",
        }
    }
}

/// Strategy provenance (generation settings) — separate from execution identity.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StrategyProvenance {
    pub operation_kind_tag: u64,
    /// Optional free-form tag from candidate notes / name (not execution-critical alone).
    pub label: String,
}

impl StrategyProvenance {
    #[cfg(test)]
    pub fn digest(&self) -> IdentityDigest {
        let mut h = CanonicalHasher::new("strategy_provenance");
        h.u64(self.operation_kind_tag);
        h.str(&self.label);
        h.finalize()
    }
}

fn motion_tag(m: MotionType) -> u8 {
    match m {
        MotionType::Rapid => 1,
        MotionType::Feed => 2,
    }
}

fn hash_point(h: &mut CanonicalHasher, p: &ToolpathPoint) -> Result<(), String> {
    h.vec3(p.position, "tip")?;
    h.tag_u8(motion_tag(p.motion));
    match p.feed_rate {
        None => h.tag_u8(0),
        Some(f) => {
            h.tag_u8(1);
            h.f64(f)?;
        }
    }
    match p.spindle_rpm {
        None => h.tag_u8(0),
        Some(s) => {
            h.tag_u8(1);
            h.f64(s)?;
        }
    }
    h.u64(p.tool_number.map(|t| t as u64 + 1).unwrap_or(0));
    Ok(())
}

fn hash_aabb(h: &mut CanonicalHasher, bb: &Aabb) -> Result<(), String> {
    h.vec3(bb.min, "aabb.min")?;
    h.vec3(bb.max, "aabb.max")?;
    Ok(())
}

fn hash_sorted_aabbs(h: &mut CanonicalHasher, boxes: &[Aabb]) -> Result<(), String> {
    let mut keyed: Vec<[f64; 6]> = boxes
        .iter()
        .map(|b| [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z])
        .collect();
    keyed.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    h.usize(keyed.len());
    for k in keyed {
        for v in k {
            h.f64(v)?;
        }
    }
    Ok(())
}

fn hash_wcs(h: &mut CanonicalHasher, frame: &WcsFrame) -> Result<(), String> {
    frame.validate_rigid()?;
    h.vec3(frame.origin, "wcs.origin")?;
    let q = frame.orientation;
    // ±q double-cover only — not a spatial epsilon.
    let flip = q.w < 0.0
        || (q.w == 0.0 && (q.x < 0.0 || (q.x == 0.0 && (q.y < 0.0 || (q.y == 0.0 && q.z < 0.0)))));
    let (x, y, z, w) = if flip {
        (-q.x, -q.y, -q.z, -q.w)
    } else {
        (q.x, q.y, q.z, q.w)
    };
    h.f64(x)?;
    h.f64(y)?;
    h.f64(z)?;
    h.f64(w)?;
    Ok(())
}

fn tool_kind_tag(k: crate::cam::tool::ToolKind) -> u8 {
    match k {
        crate::cam::tool::ToolKind::FaceMill => 1,
        crate::cam::tool::ToolKind::EndMill => 2,
        crate::cam::tool::ToolKind::BullNose => 3,
        crate::cam::tool::ToolKind::BallMill => 4,
        crate::cam::tool::ToolKind::ChamferMill => 5,
        crate::cam::tool::ToolKind::TaperMill => 6,
        crate::cam::tool::ToolKind::Drill => 7,
        crate::cam::tool::ToolKind::CenterDrill => 8,
        crate::cam::tool::ToolKind::ThreadMill => 9,
        crate::cam::tool::ToolKind::Reamer => 10,
        crate::cam::tool::ToolKind::Tap => 11,
    }
}

/// Catalogue + collision-relevant assembly envelope (heuristic holder included).
pub fn hash_cutting_tool_digest(tool: &CuttingToolSpec) -> Result<IdentityDigest, String> {
    let mut h = CanonicalHasher::new("cutting_tool");
    h.u64(tool.id.0);
    h.str(&tool.name);
    h.f64(tool.diameter)?;
    h.f64(tool.flute_length)?;
    h.f64(tool.overall_length)?;
    h.f64(tool.corner_radius)?;
    h.tag_u8(tool_kind_tag(tool.kind));
    h.u32(tool.flutes);
    h.u64(tool.pocket.map(|p| p as u64 + 1).unwrap_or(0));
    h.f64(tool.default_feed)?;
    h.f64(tool.default_rpm)?;
    match tool.tip_angle_deg {
        Some(a) => {
            h.tag_u8(1);
            h.f64(a)?;
        }
        None => h.tag_u8(0),
    }
    // Explicit collision envelope (detects holder radius even when lengths match).
    let profile = ToolAssemblyProfile::from_tool(tool);
    hash_tool_assembly(&mut h, &profile)?;
    // Phase 13.31 — CAD assembly identity (STEP/BREP + transforms); never omitted when present.
    match &tool.assembly_cad {
        Some(asm) => {
            h.tag_u8(1);
            h.update(asm.assembly_digest.as_bytes());
            for c in &asm.components {
                let d = crate::cam::tool_assembly_cad::digest_cad_component(c)?;
                h.update(d.as_bytes());
            }
        }
        None => h.tag_u8(0),
    }
    Ok(h.finalize())
}

fn hash_tool_assembly(h: &mut CanonicalHasher, p: &ToolAssemblyProfile) -> Result<(), String> {
    h.tag_u8(GeometryCoverage::HeuristicToolAssembly as u8);
    h.f64(p.diameter_mm)?;
    h.f64(p.flute_radius_mm)?;
    h.f64(p.flute_length_mm)?;
    match p.neck_radius_mm {
        Some(v) => {
            h.tag_u8(1);
            h.f64(v)?;
        }
        None => h.tag_u8(0),
    }
    match p.neck_length_mm {
        Some(v) => {
            h.tag_u8(1);
            h.f64(v)?;
        }
        None => h.tag_u8(0),
    }
    match p.shaft_radius_mm {
        Some(v) => {
            h.tag_u8(1);
            h.f64(v)?;
        }
        None => h.tag_u8(0),
    }
    match p.shaft_length_mm {
        Some(v) => {
            h.tag_u8(1);
            h.f64(v)?;
        }
        None => h.tag_u8(0),
    }
    match p.holder_radius_mm {
        Some(v) => {
            h.tag_u8(1);
            h.f64(v)?;
        }
        None => h.tag_u8(0),
    }
    match p.holder_length_mm {
        Some(v) => {
            h.tag_u8(1);
            h.f64(v)?;
        }
        None => h.tag_u8(0),
    }
    h.bool(p.holder_geometry_known);
    h.f64(p.tip_to_flute_end_mm)?;
    let segs = p.segments();
    h.usize(segs.len());
    for s in segs {
        h.tag_u8(s.component as u8);
        h.f64(s.z0_mm)?;
        h.f64(s.z1_mm)?;
        h.f64(s.radius_mm)?;
        h.bool(s.geometry_known);
    }
    Ok(())
}

/// Digest of a CAD obstacle as used in collision (file content when readable).
pub fn digest_cad_obstacle(cad: &CadObstacleGeometry) -> Result<IdentityDigest, String> {
    let mut h = CanonicalHasher::new("cad_obstacle");
    h.tag_u8(GeometryCoverage::CadObstacleRef as u8);
    h.str(cad.brep_path.to_string_lossy().as_ref());
    h.vec3(cad.local_origin_world, "cad.origin")?;
    hash_aabb(&mut h, &cad.bounds_world)?;
    h.tag_u8(match cad.geometry_quality {
        GeometryQuality::ExactKnown => 1,
        GeometryQuality::ConservativeBoundingVolume => 2,
        GeometryQuality::SimplifiedCylinder => 3,
        GeometryQuality::Incomplete => 4,
        GeometryQuality::Unknown => 5,
    });
    h.u64(cad.geometry_version);
    h.u64(cad.transform_version);
    h.bool(cad.prismatic_aabb_solid);
    if Path::new(&cad.brep_path).is_file() {
        match std::fs::read(&cad.brep_path) {
            Ok(bytes) => {
                h.tag_u8(1);
                h.bytes_len_prefixed(&bytes);
            }
            Err(_) => {
                h.tag_u8(2); // path present but unreadable — versions still bind
            }
        }
    } else {
        h.tag_u8(0);
    }
    Ok(h.finalize())
}

/// Strong B-Rep content digest; also returns u64 truncation for TargetGeometryId.
pub fn digest_brep_handles_text(texts: &[&str]) -> (IdentityDigest, u64) {
    let mut h = CanonicalHasher::new("brep_handles");
    h.usize(texts.len());
    // Sort by content for order independence when callers pass unsorted.
    let mut owned: Vec<&str> = texts.to_vec();
    owned.sort();
    for t in owned {
        let d = digest_brep_text(t);
        h.update(d.as_bytes());
    }
    let strong = h.finalize();
    (strong, digest_to_u64(&strong))
}

/// A. Geometric path identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ToolpathFingerprint(pub IdentityDigest);

impl ToolpathFingerprint {
    pub fn compute(tp: &Toolpath) -> Result<Self, String> {
        let mut h = CanonicalHasher::new("toolpath");
        h.u64(tp.id.0);
        h.usize(tp.points.len());
        for p in &tp.points {
            hash_point(&mut h, p)?;
        }
        Ok(Self(h.finalize()))
    }
}

/// Snapshot of non-toolpath job inputs captured at Preflight.
#[derive(Debug, Clone)]
pub struct CamJobIdentityCapture {
    pub stock_aabb: Aabb,
    pub tool_axis: DVec3,
    pub approach: DVec3,
    pub operation_kind_tag: u64,
    pub table_aabb: Option<Aabb>,
    pub fixture_aabbs: Vec<Aabb>,
    pub keepout_aabbs: Vec<Aabb>,
    pub work_envelope: Option<Aabb>,
    pub obstacle_cad_digests: Vec<IdentityDigest>,
    pub workpiece_brep_digest: Option<IdentityDigest>,
    pub fixture_coverage: GeometryCoverage,
    pub tool_coverage: GeometryCoverage,
}

impl CamJobIdentityCapture {
    pub fn from_inputs(inp: &CamJobIdentityInputs) -> Self {
        Self {
            stock_aabb: inp.stock_aabb,
            tool_axis: inp.tool_axis,
            approach: inp.approach,
            operation_kind_tag: inp.operation_kind_tag,
            table_aabb: inp.table_aabb,
            fixture_aabbs: inp.fixture_aabbs.clone(),
            keepout_aabbs: inp.keepout_aabbs.clone(),
            work_envelope: inp.work_envelope,
            obstacle_cad_digests: inp.obstacle_cad_digests.clone(),
            workpiece_brep_digest: inp.workpiece_brep_digest,
            fixture_coverage: inp.fixture_coverage,
            tool_coverage: inp.tool_coverage,
        }
    }
}

/// Inputs that define a rest-machining CAM job for identity purposes.
#[derive(Debug, Clone)]
pub struct CamJobIdentityInputs {
    pub toolpath: Toolpath,
    pub tool: CuttingToolSpec,
    pub tool_axis: DVec3,
    pub approach: DVec3,
    pub export_wcs: WcsFrame,
    pub stock_aabb: Aabb,
    pub occupancy_fingerprint: u64,
    pub occupancy_revision: u64,
    pub material: RestMaterialFingerprint,
    pub table_aabb: Option<Aabb>,
    pub fixture_aabbs: Vec<Aabb>,
    pub keepout_aabbs: Vec<Aabb>,
    pub work_envelope: Option<Aabb>,
    /// Sorted CAD obstacle digests (table/fixture/keep-out) when CAD used.
    pub obstacle_cad_digests: Vec<IdentityDigest>,
    /// Full workpiece B-Rep content digest when available.
    pub workpiece_brep_digest: Option<IdentityDigest>,
    pub fixture_coverage: GeometryCoverage,
    pub tool_coverage: GeometryCoverage,
    pub operation_kind_tag: u64,
    pub xyz_decimals: u32,
    pub feed_decimals: u32,
}

impl CamJobIdentityInputs {}

/// B. Full CAM job identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CamJobFingerprint(pub IdentityDigest);

impl CamJobFingerprint {
    pub fn compute(inp: &CamJobIdentityInputs) -> Result<Self, String> {
        let mut h = CanonicalHasher::new("cam_job");
        h.update(ToolpathFingerprint::compute(&inp.toolpath)?.0.as_bytes());
        h.update(hash_cutting_tool_digest(&inp.tool)?.as_bytes());
        h.vec3(inp.tool_axis, "tool_axis")?;
        h.vec3(inp.approach, "approach")?;
        hash_wcs(&mut h, &inp.export_wcs)?;
        hash_aabb(&mut h, &inp.stock_aabb)?;
        h.u64(inp.occupancy_fingerprint);
        h.u64(inp.occupancy_revision);
        h.u64(inp.material.occupancy_fingerprint);
        h.u64(inp.material.occupancy_revision);
        h.usize(inp.material.remaining_material_cells);
        // Target geometry: IDs + strong brep fingerprint (u64 truncation of content).
        h.usize(inp.material.target.body_ids.len());
        let mut body_ids: Vec<u64> = inp.material.target.body_ids.iter().map(|b| b.0).collect();
        body_ids.sort_unstable();
        for id in body_ids {
            h.u64(id);
        }
        h.u64(inp.material.target.brep_fingerprint);
        // Stock identity beyond envelope AABB.
        h.u64(inp.material.stock.aabb_min_q[0] as u64);
        h.u64(inp.material.stock.aabb_min_q[1] as u64);
        h.u64(inp.material.stock.aabb_min_q[2] as u64);
        h.u64(inp.material.stock.aabb_max_q[0] as u64);
        h.u64(inp.material.stock.aabb_max_q[1] as u64);
        h.u64(inp.material.stock.aabb_max_q[2] as u64);
        h.tag_u8(inp.material.stock.shape_kind);
        if let Some(t) = &inp.table_aabb {
            h.tag_u8(1);
            hash_aabb(&mut h, t)?;
        } else {
            h.tag_u8(0);
        }
        hash_sorted_aabbs(&mut h, &inp.fixture_aabbs)?;
        hash_sorted_aabbs(&mut h, &inp.keepout_aabbs)?;
        if let Some(e) = &inp.work_envelope {
            h.tag_u8(1);
            hash_aabb(&mut h, e)?;
        } else {
            h.tag_u8(0);
        }
        // CAD obstacle digests (sorted for stability).
        let mut cads = inp.obstacle_cad_digests.clone();
        cads.sort_by(|a, b| a.0.cmp(&b.0));
        h.usize(cads.len());
        for d in &cads {
            h.update(d.as_bytes());
        }
        match &inp.workpiece_brep_digest {
            Some(d) => {
                h.tag_u8(1);
                h.update(d.as_bytes());
            }
            None => h.tag_u8(0),
        }
        h.tag_u8(inp.fixture_coverage as u8);
        h.tag_u8(inp.tool_coverage as u8);
        h.u64(inp.operation_kind_tag);
        h.u32(inp.xyz_decimals);
        h.u32(inp.feed_decimals);
        Ok(Self(h.finalize()))
    }
}

/// C. Prepared export identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PreparedExportFingerprint(pub IdentityDigest);

impl PreparedExportFingerprint {
    pub fn compute_from_parts(
        wcs_points: &[ToolpathPoint],
        frame: &WcsFrame,
        xyz_decimals: u32,
        feed_decimals: u32,
        path_id: u64,
        name: &str,
    ) -> Result<Self, String> {
        let mut h = CanonicalHasher::new("prepared_export");
        h.u64(path_id);
        h.str(name);
        hash_wcs(&mut h, frame)?;
        h.u32(xyz_decimals);
        h.u32(feed_decimals);
        h.usize(wcs_points.len());
        for p in wcs_points {
            hash_point(&mut h, p)?;
        }
        Ok(Self(h.finalize()))
    }
}

/// D. Preflight input identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PreflightFingerprint(pub IdentityDigest);

impl PreflightFingerprint {
    pub fn compute(job: CamJobFingerprint, occupancy_fp: u64, occupancy_rev: u64) -> Self {
        let mut h = CanonicalHasher::new("preflight");
        h.update(job.0.as_bytes());
        h.u64(occupancy_fp);
        h.u64(occupancy_rev);
        Self(h.finalize())
    }
}

/// Why a transactional check failed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StaleReason {
    ToolpathChanged,
    ToolChanged,
    WcsChanged,
    OccupancyChanged,
    MaterialDiagnosisChanged,
    MachineObstaclesChanged,
    GeometryChanged,
    ExportModeChanged,
    PreparedExportTampered,
    PreparedExportNotSealed,
    JobChanged,
    PreflightChanged,
    UnsupportedGeometry(String),
    Other(String),
}

impl StaleReason {
    pub fn label_de(&self) -> String {
        match self {
            Self::ToolpathChanged => t!("job_identity.toolpath_changed").into(),
            Self::ToolChanged => t!("job_identity.tool_changed").into(),
            Self::WcsChanged => t!("job_identity.wcs_changed").into(),
            Self::OccupancyChanged => t!("job_identity.occupancy_changed").into(),
            Self::MaterialDiagnosisChanged => t!("job_identity.diagnosis_changed").into(),
            Self::MachineObstaclesChanged => t!("job_identity.obstacles_changed").into(),
            Self::GeometryChanged => t!("job_identity.geometry_changed").into(),
            Self::ExportModeChanged => t!("job_identity.export_mode_changed").into(),
            Self::PreparedExportTampered => t!("job_identity.export_tampered").into(),
            Self::PreparedExportNotSealed => t!("job_identity.export_not_sealed").into(),
            Self::JobChanged => t!("job_identity.job_changed").into(),
            Self::PreflightChanged => t!("job_identity.preflight_changed").into(),
            Self::UnsupportedGeometry(s) => t!("job_identity.unsupported_geometry", s = s),
            Self::Other(s) => s.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::toolpath::ToolpathPoint;
    use crate::scene::object_id::ToolpathId;
    use glam::dvec3;

    #[test]
    fn toolpath_fp_changes_on_point_edit() {
        let mut a = Toolpath::new(
            ToolpathId(1),
            "t",
            vec![ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Feed)],
        );
        let f0 = ToolpathFingerprint::compute(&a).unwrap();
        a.points[0].position.x = 1.0;
        let f1 = ToolpathFingerprint::compute(&a).unwrap();
        assert_ne!(f0, f1);
    }

    #[test]
    fn rejects_nan_in_toolpath() {
        let a = Toolpath::new(
            ToolpathId(1),
            "t",
            vec![ToolpathPoint::xyz(
                dvec3(f64::NAN, 0.0, 0.0),
                MotionType::Feed,
            )],
        );
        assert!(ToolpathFingerprint::compute(&a).is_err());
    }

    #[test]
    fn holder_radius_distinguishes_same_lengths() {
        use crate::cam::tool::ToolKind;
        use crate::scene::object_id::ToolId;
        let mut a = CuttingToolSpec::end_mill(ToolId(1), "A", 6.0);
        a.flute_length = 20.0;
        a.overall_length = 80.0;
        a.kind = ToolKind::EndMill;
        let mut b = a.clone();
        b.diameter = 10.0; // changes holder_radius via heuristic
        b.name = "B".into();
        assert_ne!(
            hash_cutting_tool_digest(&a).unwrap(),
            hash_cutting_tool_digest(&b).unwrap()
        );
    }
}

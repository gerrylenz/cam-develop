//! Phase 14.8 — geometric quality map from independent B-Rep quality assessment.
//!
//! The map localizes deficits for candidate search. It does **not** replace
//! `quality.surface_norm.v2` as the accept/reject authority.

use crate::cam::threed_finishing::quality::{
    CoverageClass, FinishingQualityReport, IntegrationStatus, SURFACE_NORM_QUALITY_VERSION,
    ScallopStatus,
};
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Phase 14.8 error classes (strict refinable subset).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum QualityErrorClass {
    MachinableScallopError,
    MachinableCoverageGap,
    UnreachableByTool,
    KeepoutExcluded,
    BoundaryUncertain,
    IntegrationUncertain,
    AlreadyWithinTolerance,
}

impl QualityErrorClass {
    pub fn label(self) -> &'static str {
        match self {
            Self::MachinableScallopError => "MachinableScallopError",
            Self::MachinableCoverageGap => "MachinableCoverageGap",
            Self::UnreachableByTool => "UnreachableByTool",
            Self::KeepoutExcluded => "KeepoutExcluded",
            Self::BoundaryUncertain => "BoundaryUncertain",
            Self::IntegrationUncertain => "IntegrationUncertain",
            Self::AlreadyWithinTolerance => "AlreadyWithinTolerance",
        }
    }

    /// Only these may become direct refinement targets.
    pub fn refinable(self) -> bool {
        matches!(
            self,
            Self::MachinableScallopError | Self::MachinableCoverageGap
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ReachabilityStatus {
    Reachable,
    UnreachableTool,
    Keepout,
    Unknown,
}

impl ReachabilityStatus {}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct QualityMapEntry {
    pub face_index: i32,
    pub position: DVec3,
    pub normal: DVec3,
    /// Local area weight [mm²] — proxy for localization; authority remains Jacobian aggregate.
    pub area_weight_mm2: f64,
    pub error_mm: f64,
    pub region_id: i32,
    pub reachability: ReachabilityStatus,
    pub trim_uncertain: bool,
    pub uncertain: bool,
    pub covered_by_toolpath: bool,
    pub refine_eligible: bool,
    pub class: QualityErrorClass,
    pub track_a: Option<u64>,
    pub track_b: Option<u64>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct ErrorClassAreaSummary {
    pub machinable_scallop_mm2: f64,
    pub machinable_coverage_gap_mm2: f64,
    pub unreachable_mm2: f64,
    pub keepout_mm2: f64,
    pub boundary_uncertain_mm2: f64,
    pub integration_uncertain_mm2: f64,
    pub within_tolerance_mm2: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct QualityErrorRegion {
    pub region_id: i32,
    pub class: QualityErrorClass,
    pub face_index: i32,
    pub centroid: DVec3,
    pub mean_normal: DVec3,
    pub area_mm2: f64,
    pub max_error_mm: f64,
    pub mean_error_mm: f64,
    pub n_entries: usize,
    pub refine_eligible: bool,
    pub track_a: Option<u64>,
    pub track_b: Option<u64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct QualityMap {
    pub version: String,
    pub surface_norm_version: String,
    pub integration: String,
    pub entries: Vec<QualityMapEntry>,
    pub regions: Vec<QualityErrorRegion>,
    pub class_areas: ErrorClassAreaSummary,
    pub uncertain_area_mm2: f64,
    pub jacobian_exceeded_area_mm2: f64,
    pub jacobian_mean_mm: f64,
    pub build_ms: f64,
    pub messages: Vec<String>,
    /// Content fingerprint of the quality report used to build this map.
    pub source_quality_fp: String,
}

const LINK_MM: f64 = 2.5;

fn nearest_cov_class(
    point: DVec3,
    samples: &[crate::cam::threed_finishing::quality::CoverageSample],
) -> Option<&crate::cam::threed_finishing::quality::CoverageSample> {
    let mut best: Option<&crate::cam::threed_finishing::quality::CoverageSample> = None;
    let mut best_d = f64::INFINITY;
    for s in samples {
        let d = (s.point - point).length_squared();
        if d < best_d {
            best_d = d;
            best = Some(s);
        }
    }
    if best_d.sqrt() < LINK_MM * 2.0 {
        best
    } else {
        None
    }
}

/// Build a spatial quality map from an independent finishing quality report.
pub fn build_quality_map(q: &FinishingQualityReport, quality_fp: &str) -> QualityMap {
    let t0 = std::time::Instant::now();
    let mut messages = Vec::new();
    let sn = q.surface_norm.as_ref();
    let integration = sn
        .map(|m| m.integration.label().to_string())
        .unwrap_or_else(|| "Missing".into());
    let sn_ver = sn
        .map(|m| m.version.clone())
        .unwrap_or_else(|| SURFACE_NORM_QUALITY_VERSION.into());

    let integration_blocks = matches!(
        sn.map(|m| m.integration),
        Some(IntegrationStatus::NotConverged) | Some(IntegrationStatus::IntegrationFailed) | None
    );
    if integration_blocks {
        messages.push(format!(
            "Integration {integration} — nur Diagnosekarte; keine refinable Freigabe aus Unsicherheit"
        ));
    }

    let mut entries: Vec<QualityMapEntry> = Vec::new();

    // Scallop samples — B-Rep surface points.
    for s in &q.scallop.samples {
        let spacing = s.spacing_mm.max(s.resolution_mm).max(0.5_f64);
        let w = spacing * spacing;
        let cov = nearest_cov_class(s.surface, &q.coverage.samples);
        let (reach, face) = match cov.map(|c| c.class) {
            Some(CoverageClass::UnreachableByTool) => (
                ReachabilityStatus::UnreachableTool,
                cov.map(|c| c.face_index).unwrap_or(-1),
            ),
            Some(CoverageClass::UnreachableKeepout) => (
                ReachabilityStatus::Keepout,
                cov.map(|c| c.face_index).unwrap_or(-1),
            ),
            Some(_) => (
                ReachabilityStatus::Reachable,
                cov.map(|c| c.face_index).unwrap_or(-1),
            ),
            None => (ReachabilityStatus::Unknown, -1),
        };
        let (class, uncertain, eligible) = match s.status {
            ScallopStatus::ScallopExceeded => {
                if matches!(
                    reach,
                    ReachabilityStatus::UnreachableTool | ReachabilityStatus::Keepout
                ) {
                    let c = if reach == ReachabilityStatus::Keepout {
                        QualityErrorClass::KeepoutExcluded
                    } else {
                        QualityErrorClass::UnreachableByTool
                    };
                    (c, false, false)
                } else if integration_blocks {
                    (QualityErrorClass::IntegrationUncertain, true, false)
                } else {
                    (QualityErrorClass::MachinableScallopError, false, true)
                }
            }
            ScallopStatus::ScallopWithinTolerance => {
                (QualityErrorClass::AlreadyWithinTolerance, false, false)
            }
            ScallopStatus::BoundaryUncertain => (QualityErrorClass::BoundaryUncertain, true, false),
            ScallopStatus::UnsupportedGeometry => {
                (QualityErrorClass::IntegrationUncertain, true, false)
            }
        };
        entries.push(QualityMapEntry {
            face_index: face,
            position: s.surface,
            normal: s.normal,
            area_weight_mm2: w,
            error_mm: s.measured_mm,
            region_id: -1,
            reachability: reach,
            trim_uncertain: uncertain,
            uncertain,
            covered_by_toolpath: matches!(s.status, ScallopStatus::ScallopWithinTolerance),
            refine_eligible: eligible && class.refinable(),
            class,
            track_a: s.track_a,
            track_b: s.track_b,
        });
    }

    // Coverage gaps without nearby scallop sample.
    for s in &q.coverage.samples {
        let near_scallop = entries
            .iter()
            .any(|e| (e.position - s.point).length() < 1.0);
        if near_scallop {
            continue;
        }
        let w = q.coverage.resolution_mm.max(1.0_f64).powi(2);
        let (class, reach, eligible, uncertain) = match s.class {
            CoverageClass::MachinableUncovered => {
                if integration_blocks {
                    (
                        QualityErrorClass::IntegrationUncertain,
                        ReachabilityStatus::Reachable,
                        false,
                        true,
                    )
                } else {
                    (
                        QualityErrorClass::MachinableCoverageGap,
                        ReachabilityStatus::Reachable,
                        true,
                        false,
                    )
                }
            }
            CoverageClass::UnreachableByTool => (
                QualityErrorClass::UnreachableByTool,
                ReachabilityStatus::UnreachableTool,
                false,
                false,
            ),
            CoverageClass::UnreachableKeepout => (
                QualityErrorClass::KeepoutExcluded,
                ReachabilityStatus::Keepout,
                false,
                false,
            ),
            CoverageClass::Uncertain => (
                QualityErrorClass::BoundaryUncertain,
                ReachabilityStatus::Unknown,
                false,
                true,
            ),
            CoverageClass::FullyCovered => (
                QualityErrorClass::AlreadyWithinTolerance,
                ReachabilityStatus::Reachable,
                false,
                false,
            ),
        };
        entries.push(QualityMapEntry {
            face_index: s.face_index,
            position: s.point,
            normal: s.normal,
            area_weight_mm2: w,
            error_mm: s.clearance_mm.unwrap_or(0.0),
            region_id: -1,
            reachability: reach,
            trim_uncertain: uncertain,
            uncertain,
            covered_by_toolpath: matches!(s.class, CoverageClass::FullyCovered),
            refine_eligible: eligible && class.refinable(),
            class,
            track_a: None,
            track_b: None,
        });
    }

    // Cluster into regions (same class, 3D proximity, same face when known).
    let mut region_of = vec![-1i32; entries.len()];
    let mut next_rid = 0i32;
    for i in 0..entries.len() {
        if region_of[i] >= 0 {
            continue;
        }
        if !matches!(
            entries[i].class,
            QualityErrorClass::MachinableScallopError
                | QualityErrorClass::MachinableCoverageGap
                | QualityErrorClass::BoundaryUncertain
                | QualityErrorClass::IntegrationUncertain
        ) {
            continue;
        }
        let mut stack = vec![i];
        region_of[i] = next_rid;
        while let Some(u) = stack.pop() {
            for v in 0..entries.len() {
                if region_of[v] >= 0 {
                    continue;
                }
                if entries[v].class != entries[u].class {
                    continue;
                }
                if entries[u].face_index >= 0
                    && entries[v].face_index >= 0
                    && entries[u].face_index != entries[v].face_index
                {
                    continue;
                }
                if (entries[u].position - entries[v].position).length() <= LINK_MM {
                    region_of[v] = next_rid;
                    stack.push(v);
                }
            }
        }
        next_rid += 1;
    }
    for (i, e) in entries.iter_mut().enumerate() {
        e.region_id = region_of[i];
    }

    let mut regions = Vec::new();
    for rid in 0..next_rid {
        let members: Vec<_> = entries.iter().filter(|e| e.region_id == rid).collect();
        if members.is_empty() {
            continue;
        }
        let area: f64 = members.iter().map(|e| e.area_weight_mm2).sum();
        let mut c = DVec3::ZERO;
        let mut n = DVec3::ZERO;
        let mut max_e = 0.0_f64;
        let mut sum_e = 0.0_f64;
        for e in &members {
            c += e.position * e.area_weight_mm2;
            n += e.normal * e.area_weight_mm2;
            max_e = max_e.max(e.error_mm);
            sum_e += e.error_mm * e.area_weight_mm2;
        }
        if area > 1e-12 {
            c /= area;
            n = n.normalize_or_zero();
        }
        let class = members[0].class;
        let eligible =
            class.refinable() && members.iter().any(|e| e.refine_eligible) && !integration_blocks;
        regions.push(QualityErrorRegion {
            region_id: rid,
            class,
            face_index: members[0].face_index,
            centroid: c,
            mean_normal: n,
            area_mm2: area,
            max_error_mm: max_e,
            mean_error_mm: if area > 1e-12 { sum_e / area } else { 0.0 },
            n_entries: members.len(),
            refine_eligible: eligible,
            track_a: members.iter().find_map(|e| e.track_a),
            track_b: members.iter().find_map(|e| e.track_b),
        });
    }
    regions.sort_by(|a, b| {
        b.refine_eligible
            .cmp(&a.refine_eligible)
            .then_with(|| {
                b.area_mm2
                    .partial_cmp(&a.area_mm2)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| {
                b.max_error_mm
                    .partial_cmp(&a.max_error_mm)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
    });

    let mut class_areas = ErrorClassAreaSummary::default();
    for e in &entries {
        match e.class {
            QualityErrorClass::MachinableScallopError => {
                class_areas.machinable_scallop_mm2 += e.area_weight_mm2
            }
            QualityErrorClass::MachinableCoverageGap => {
                class_areas.machinable_coverage_gap_mm2 += e.area_weight_mm2
            }
            QualityErrorClass::UnreachableByTool => {
                class_areas.unreachable_mm2 += e.area_weight_mm2
            }
            QualityErrorClass::KeepoutExcluded => class_areas.keepout_mm2 += e.area_weight_mm2,
            QualityErrorClass::BoundaryUncertain => {
                class_areas.boundary_uncertain_mm2 += e.area_weight_mm2
            }
            QualityErrorClass::IntegrationUncertain => {
                class_areas.integration_uncertain_mm2 += e.area_weight_mm2
            }
            QualityErrorClass::AlreadyWithinTolerance => {
                class_areas.within_tolerance_mm2 += e.area_weight_mm2
            }
        }
    }

    // Prefer Jacobian aggregates when present (authority for area claims).
    let jac_exc = sn.map(|m| m.scallop_exceeded_area_estimate).unwrap_or(0.0);
    let jac_unc = sn.map(|m| m.uncertain_area_estimate_mm2).unwrap_or(0.0);
    let jac_mean = sn.map(|m| m.area_weighted_mean_mm).unwrap_or(0.0);
    if jac_exc > 0.0 {
        class_areas.machinable_scallop_mm2 = jac_exc;
    }
    if jac_unc > 0.0 {
        class_areas.integration_uncertain_mm2 = class_areas.integration_uncertain_mm2.max(jac_unc);
    }
    let uncertain_area_mm2 =
        jac_unc.max(class_areas.boundary_uncertain_mm2 + class_areas.integration_uncertain_mm2);

    QualityMap {
        version: "quality.map.v1".into(),
        surface_norm_version: sn_ver,
        integration,
        entries,
        regions,
        class_areas,
        uncertain_area_mm2,
        jacobian_exceeded_area_mm2: jac_exc,
        jacobian_mean_mm: jac_mean,
        build_ms: t0.elapsed().as_secs_f64() * 1000.0,
        messages,
        source_quality_fp: quality_fp.to_string(),
    }
}

/// Convert refine-eligible map regions into classic `RefinementTarget`s.
pub fn targets_from_quality_map(
    map: &QualityMap,
    max_regions: usize,
) -> Vec<super::targets::RefinementTarget> {
    use super::targets::{DeficitClass, RefineAction, RefinementTarget};
    use crate::cam::threed_finishing::quality::CONTINUOUS_QUALITY_VERSION;
    use crate::cam::toolpath::FinishStrategyOrigin;

    let mut out = Vec::new();
    for r in map
        .regions
        .iter()
        .filter(|r| r.refine_eligible)
        .take(max_regions)
    {
        let (class, action) = match r.class {
            QualityErrorClass::MachinableScallopError => {
                (DeficitClass::ExcessiveScallop, RefineAction::InsertMidTrack)
            }
            QualityErrorClass::MachinableCoverageGap => {
                (DeficitClass::CoverageGap, RefineAction::InsertMidTrack)
            }
            _ => continue,
        };
        let dir = {
            let n = r.mean_normal.normalize_or_zero();
            let lat = n.cross(DVec3::Z).normalize_or_zero();
            if lat.length_squared() > 1e-12 {
                lat
            } else {
                DVec3::X
            }
        };
        out.push(RefinementTarget {
            class,
            face_index: r.face_index,
            position: r.centroid,
            normal: r.mean_normal,
            track_a: r.track_a,
            track_b: r.track_b,
            origin_hint: Some(FinishStrategyOrigin::Parallel),
            measured_error_mm: r.max_error_mm.max(r.mean_error_mm),
            refine_direction: dir,
            action,
            uncertain: false,
            reason_if_blocked: None,
            quality_version: CONTINUOUS_QUALITY_VERSION.into(),
            plan_priority: None,
            plan_score: 0.0,
            suggested_stepover_mm: None,
            map_region_id: Some(r.region_id),
            curvature_class: None,
            curvature_reliability: None,
            abs_k_peak: 0.0,
        });
    }
    out
}

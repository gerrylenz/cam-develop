//! Machine-readable local refinement targets from Phase 14.2 quality.

use crate::cam::threed_finishing::quality::{
    CONTINUOUS_QUALITY_VERSION, CoverageClass, FinishingQualityReport, ScallopStatus,
};
use crate::cam::toolpath::FinishStrategyOrigin;
use glam::DVec3;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum DeficitClass {
    ExcessiveScallop,
    CoverageGap,
    TransitionGap,
    InsufficientTrackDensity,
    ConcaveSurfaceDeficit,
    UncertainQualityRegion,
    UnreachableRegion,
    ResolutionLimitedRegion,
}

impl DeficitClass {
    pub fn label(self) -> &'static str {
        match self {
            Self::ExcessiveScallop => "ExcessiveScallop",
            Self::CoverageGap => "CoverageGap",
            Self::TransitionGap => "TransitionGap",
            Self::InsufficientTrackDensity => "InsufficientTrackDensity",
            Self::ConcaveSurfaceDeficit => "ConcaveSurfaceDeficit",
            Self::UncertainQualityRegion => "UncertainQualityRegion",
            Self::UnreachableRegion => "UnreachableRegion",
            Self::ResolutionLimitedRegion => "ResolutionLimitedRegion",
        }
    }

    pub fn refinable(self) -> bool {
        matches!(
            self,
            Self::ExcessiveScallop
                | Self::CoverageGap
                | Self::TransitionGap
                | Self::InsufficientTrackDensity
                | Self::ConcaveSurfaceDeficit
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RefineAction {
    InsertMidTrack,
    InsertParallelOverlap,
    InsertZLevelOverlap,
    DensifyLocally,
    NonePossible,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RefinementTarget {
    pub class: DeficitClass,
    pub face_index: i32,
    pub position: DVec3,
    pub normal: DVec3,
    pub track_a: Option<u64>,
    pub track_b: Option<u64>,
    pub origin_hint: Option<FinishStrategyOrigin>,
    pub measured_error_mm: f64,
    pub refine_direction: DVec3,
    pub action: RefineAction,
    pub uncertain: bool,
    pub reason_if_blocked: Option<String>,
    pub quality_version: String,
    /// Phase 14.12 — planning priority label (heuristic only).
    #[serde(default)]
    pub plan_priority: Option<String>,
    /// Phase 14.12 — ranking score (order only).
    #[serde(default)]
    pub plan_score: f64,
    /// Phase 14.12 — suggested local stepover [mm] (spacing heuristic).
    #[serde(default)]
    pub suggested_stepover_mm: Option<f64>,
    /// Phase 14.12 — source quality-map region id when applicable.
    #[serde(default)]
    pub map_region_id: Option<i32>,
    /// Phase 14.13 — curvature class / reliability (heuristic only).
    #[serde(default)]
    pub curvature_class: Option<String>,
    #[serde(default)]
    pub curvature_reliability: Option<String>,
    #[serde(default)]
    pub abs_k_peak: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TargetExtraction {
    pub targets: Vec<RefinementTarget>,
    pub n_refinable: usize,
    pub n_blocked: usize,
    pub messages: Vec<String>,
}

/// Localize deficits geometrically from an independent quality report.
pub fn extract_refinement_targets(q: &FinishingQualityReport) -> TargetExtraction {
    let mut targets = Vec::new();
    let mut messages = Vec::new();
    let ver = CONTINUOUS_QUALITY_VERSION.to_string();

    for s in &q.scallop.samples {
        match s.status {
            ScallopStatus::ScallopExceeded => {
                let dir = if s.normal.length_squared() > 1e-12 {
                    // Lateral refine: perpendicular to normal × spindle-ish — use tip mid offset.
                    let n = s.normal.normalize_or_zero();
                    let off = s.mid_world - s.surface;
                    let lat = (off - n * off.dot(n)).normalize_or_zero();
                    if lat.length_squared() > 1e-12 {
                        lat
                    } else {
                        DVec3::X
                    }
                } else {
                    DVec3::X
                };
                targets.push(RefinementTarget {
                    class: DeficitClass::ExcessiveScallop,
                    face_index: -1,
                    position: s.surface,
                    normal: s.normal,
                    track_a: s.track_a,
                    track_b: s.track_b,
                    origin_hint: Some(s.origin_a),
                    measured_error_mm: s.measured_mm,
                    refine_direction: dir,
                    action: RefineAction::InsertMidTrack,
                    uncertain: false,
                    reason_if_blocked: None,
                    quality_version: ver.clone(),
                    plan_priority: None,
                    plan_score: 0.0,
                    suggested_stepover_mm: None,
                    map_region_id: None,
                    curvature_class: None,
                    curvature_reliability: None,
                    abs_k_peak: 0.0,
                });
            }
            ScallopStatus::BoundaryUncertain => {
                targets.push(RefinementTarget {
                    class: DeficitClass::UncertainQualityRegion,
                    face_index: -1,
                    position: s.surface,
                    normal: s.normal,
                    track_a: s.track_a,
                    track_b: s.track_b,
                    origin_hint: Some(s.origin_a),
                    measured_error_mm: s.uncertainty_mm,
                    refine_direction: DVec3::ZERO,
                    action: RefineAction::NonePossible,
                    uncertain: true,
                    reason_if_blocked: Some(
                        "BoundaryUncertain — keine positive Verfeinerungsfreigabe".into(),
                    ),
                    quality_version: ver.clone(),
                    plan_priority: None,
                    plan_score: 0.0,
                    suggested_stepover_mm: None,
                    map_region_id: None,
                    curvature_class: None,
                    curvature_reliability: None,
                    abs_k_peak: 0.0,
                });
            }
            _ => {}
        }
    }

    // Coverage gaps + concave / unreachable (capped — scallop pairs have priority).
    let mut n_gap = 0usize;
    let mut n_unreach = 0usize;
    let mut n_uncov_u = 0usize;
    for s in &q.coverage.samples {
        match s.class {
            CoverageClass::MachinableUncovered => {
                if n_gap >= 8 {
                    continue;
                }
                n_gap += 1;
                let concave = s.normal.dot(DVec3::Z).abs() < 0.55
                    && s.clearance_mm.map(|c| c > 0.5).unwrap_or(true);
                let class = if concave {
                    DeficitClass::ConcaveSurfaceDeficit
                } else {
                    DeficitClass::CoverageGap
                };
                let action = if class == DeficitClass::ConcaveSurfaceDeficit {
                    RefineAction::DensifyLocally
                } else {
                    RefineAction::InsertMidTrack
                };
                let err = s.clearance_mm.filter(|c| c.is_finite()).unwrap_or(0.5);
                targets.push(RefinementTarget {
                    class,
                    face_index: s.face_index,
                    position: s.point,
                    normal: s.normal,
                    track_a: None,
                    track_b: None,
                    origin_hint: s.strategy_hint.as_ref().and_then(|h| match h.as_str() {
                        "Z-Level" => Some(FinishStrategyOrigin::ZLevel),
                        "Parallel" => Some(FinishStrategyOrigin::Parallel),
                        _ => None,
                    }),
                    measured_error_mm: err,
                    refine_direction: {
                        let lat = s.normal.cross(DVec3::Z).normalize_or_zero();
                        if lat.length_squared() > 1e-12 {
                            lat
                        } else {
                            DVec3::X
                        }
                    },
                    action,
                    uncertain: false,
                    reason_if_blocked: None,
                    quality_version: ver.clone(),
                    plan_priority: None,
                    plan_score: 0.0,
                    suggested_stepover_mm: None,
                    map_region_id: None,
                    curvature_class: None,
                    curvature_reliability: None,
                    abs_k_peak: 0.0,
                });
            }
            CoverageClass::UnreachableByTool | CoverageClass::UnreachableKeepout => {
                if n_unreach >= 6 {
                    continue;
                }
                n_unreach += 1;
                targets.push(RefinementTarget {
                    class: DeficitClass::UnreachableRegion,
                    face_index: s.face_index,
                    position: s.point,
                    normal: s.normal,
                    track_a: None,
                    track_b: None,
                    origin_hint: None,
                    measured_error_mm: 0.0,
                    refine_direction: DVec3::ZERO,
                    action: RefineAction::NonePossible,
                    uncertain: false,
                    reason_if_blocked: Some(
                        "werkzeuggeometrisch / Keep-out nicht erreichbar — keine Scheinspur".into(),
                    ),
                    quality_version: ver.clone(),
                    plan_priority: None,
                    plan_score: 0.0,
                    suggested_stepover_mm: None,
                    map_region_id: None,
                    curvature_class: None,
                    curvature_reliability: None,
                    abs_k_peak: 0.0,
                });
            }
            CoverageClass::Uncertain => {
                if n_uncov_u >= 4 {
                    continue;
                }
                n_uncov_u += 1;
                targets.push(RefinementTarget {
                    class: DeficitClass::UncertainQualityRegion,
                    face_index: s.face_index,
                    position: s.point,
                    normal: s.normal,
                    track_a: None,
                    track_b: None,
                    origin_hint: None,
                    measured_error_mm: 0.0,
                    refine_direction: DVec3::ZERO,
                    action: RefineAction::NonePossible,
                    uncertain: true,
                    reason_if_blocked: Some("Coverage Uncertain".into()),
                    quality_version: ver.clone(),
                    plan_priority: None,
                    plan_score: 0.0,
                    suggested_stepover_mm: None,
                    map_region_id: None,
                    curvature_class: None,
                    curvature_reliability: None,
                    abs_k_peak: 0.0,
                });
            }
            CoverageClass::FullyCovered => {}
        }
    }

    if q.transition.gap_suspect_pairs > 0 || q.transition.local_scallop_uncertain > 0 {
        // M66: an uncertain transition is never a machinable target
        // (fail-closed: reported, no refinement action).
        let uncertain = q.transition.local_scallop_uncertain > 0;
        targets.push(RefinementTarget {
            class: if uncertain {
                DeficitClass::UncertainQualityRegion
            } else {
                DeficitClass::TransitionGap
            },
            face_index: -1,
            position: DVec3::ZERO,
            normal: DVec3::Z,
            track_a: None,
            track_b: None,
            origin_hint: None,
            measured_error_mm: q.transition.max_transition_gap_mm,
            refine_direction: DVec3::X,
            action: if uncertain {
                RefineAction::NonePossible
            } else {
                RefineAction::InsertParallelOverlap
            },
            uncertain,
            reason_if_blocked: None,
            quality_version: ver.clone(),
            plan_priority: None,
            plan_score: 0.0,
            suggested_stepover_mm: None,
            map_region_id: None,
            curvature_class: None,
            curvature_reliability: None,
            abs_k_peak: 0.0,
        });
    }

    if let Some(r) = &q.rest {
        if r.resolution_insufficient {
            targets.push(RefinementTarget {
                class: DeficitClass::ResolutionLimitedRegion,
                face_index: -1,
                position: DVec3::ZERO,
                normal: DVec3::Z,
                track_a: None,
                track_b: None,
                origin_hint: None,
                measured_error_mm: r.cell_mm,
                refine_direction: DVec3::ZERO,
                action: RefineAction::NonePossible,
                uncertain: true,
                reason_if_blocked: Some(
                    "RestVolume3D-Zellauflösung unzureichend — keine Occupancy-Freigabe".into(),
                ),
                quality_version: ver.clone(),
                plan_priority: None,
                plan_score: 0.0,
                suggested_stepover_mm: None,
                map_region_id: None,
                curvature_class: None,
                curvature_reliability: None,
                abs_k_peak: 0.0,
            });
        }
    }

    // Density: few verified pairs relative to tracks with high scallop.
    if let Some(c) = &q.continuous {
        if c.n_tracks >= 4 && c.n_verified_pairs * 2 < c.n_tracks && q.scallop.n_exceeded > 0 {
            targets.push(RefinementTarget {
                class: DeficitClass::InsufficientTrackDensity,
                face_index: -1,
                position: DVec3::ZERO,
                normal: DVec3::Z,
                track_a: None,
                track_b: None,
                origin_hint: None,
                measured_error_mm: q.scallop.max_measured_mm,
                refine_direction: DVec3::X,
                action: RefineAction::DensifyLocally,
                uncertain: false,
                reason_if_blocked: None,
                quality_version: ver.clone(),
                plan_priority: None,
                plan_score: 0.0,
                suggested_stepover_mm: None,
                map_region_id: None,
                curvature_class: None,
                curvature_reliability: None,
                abs_k_peak: 0.0,
            });
        }
    }

    fn class_priority(c: DeficitClass) -> u8 {
        match c {
            DeficitClass::ExcessiveScallop => 0,
            DeficitClass::TransitionGap => 1,
            DeficitClass::InsufficientTrackDensity => 2,
            DeficitClass::ConcaveSurfaceDeficit => 3,
            DeficitClass::CoverageGap => 4,
            DeficitClass::ResolutionLimitedRegion => 5,
            DeficitClass::UncertainQualityRegion => 6,
            DeficitClass::UnreachableRegion => 7,
        }
    }
    // Cap volume of targets for determinism (priority, then error, then position).
    targets.sort_by(|a, b| {
        class_priority(a.class)
            .cmp(&class_priority(b.class))
            .then_with(|| {
                let ae = if a.measured_error_mm.is_finite() {
                    a.measured_error_mm
                } else {
                    -1.0
                };
                let be = if b.measured_error_mm.is_finite() {
                    b.measured_error_mm
                } else {
                    -1.0
                };
                be.partial_cmp(&ae).unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| {
                a.position
                    .x
                    .partial_cmp(&b.position.x)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
    });
    // Deduplicate near-identical positions.
    let mut dedup = Vec::new();
    for t in targets {
        let near = dedup.iter().any(|u: &RefinementTarget| {
            u.class == t.class && (u.position - t.position).length() < 0.75
        });
        if !near {
            dedup.push(t);
        }
    }
    let mut refinable: Vec<_> = dedup
        .iter()
        .filter(|t| t.class.refinable())
        .cloned()
        .take(24)
        .collect();
    let blocked: Vec<_> = dedup
        .into_iter()
        .filter(|t| !t.class.refinable())
        .take(8)
        .collect();
    refinable.extend(blocked);
    let targets = refinable;

    let n_refinable = targets.iter().filter(|t| t.class.refinable()).count();
    let n_blocked = targets.len() - n_refinable;
    if n_refinable == 0 {
        messages.push("keine verfeinerbaren Ziele".into());
    }
    TargetExtraction {
        targets,
        n_refinable,
        n_blocked,
        messages,
    }
}

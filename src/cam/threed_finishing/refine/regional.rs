//! Phase 14.9 / 14.11 — stable regional quality correspondence and regression balance.
//!
//! Phase 14.11 hardens:
//! - `RegionDisappeared` requires geometric elimination proof (local after-map probe).
//! - Same-face `NewError` requires spatial neighbourhood to a prior error; face-ID alone is insufficient.
//! - Split/Merge inheritance without double-counting disappearance as improve.
//!
//! Does **not** replace `quality.surface_norm.v2`. Map geometry localizes; Jacobian remains
//! area authority for global accept.

use super::quality_map::{QualityErrorClass, QualityErrorRegion, QualityMap, ReachabilityStatus};
use crate::cam::threed_finishing::quality::{FinishingQualityReport, IntegrationStatus};
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Geometric identity for cross-assessment region matching (not a running ID).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RegionQualityIdentity {
    pub face_index: i32,
    pub centroid: DVec3,
    pub mean_normal: DVec3,
    pub area_mm2: f64,
    pub class: QualityErrorClass,
    pub reachability: ReachabilityStatus,
    pub trim_uncertain: bool,
    pub refine_eligible: bool,
    /// Ephemeral map id — never sole matching key.
    pub ephemeral_region_id: i32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RegionalDeltaStatus {
    Improved,
    WithinTolerance,
    Regressed,
    NewError,
    RegionDisappeared,
    AmbiguousCorrespondence,
    Uncertain,
    NotComparable,
}

impl RegionalDeltaStatus {
    #[cfg(test)]
    pub fn label(self) -> &'static str {
        match self {
            Self::Improved => "Improved",
            Self::WithinTolerance => "WithinTolerance",
            Self::Regressed => "Regressed",
            Self::NewError => "NewError",
            Self::RegionDisappeared => "RegionDisappeared",
            Self::AmbiguousCorrespondence => "AmbiguousCorrespondence",
            Self::Uncertain => "Uncertain",
            Self::NotComparable => "NotComparable",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RegionalQualityDelta {
    pub before_id: Option<i32>,
    pub after_id: Option<i32>,
    pub identity: RegionQualityIdentity,
    pub status: RegionalDeltaStatus,
    pub area_before_mm2: f64,
    pub area_after_mm2: f64,
    pub err_area_before_mm2: f64,
    pub err_area_after_mm2: f64,
    pub mean_before_mm: f64,
    pub mean_after_mm: f64,
    pub max_before_mm: f64,
    pub max_after_mm: f64,
    pub rms_before_mm: f64,
    pub rms_after_mm: f64,
    pub uncertain_before_mm2: f64,
    pub uncertain_after_mm2: f64,
    pub reason: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct RegionalBalanceSummary {
    pub n_comparable: usize,
    pub n_improved: usize,
    pub n_unchanged: usize,
    pub n_regressed: usize,
    pub n_new_error: usize,
    pub n_disappeared: usize,
    /// Phase 14.11 — disappearance with local geometric elimination proof.
    pub n_eliminated: usize,
    /// Phase 14.11 — disappeared without proof (not an improve signal).
    pub n_disappeared_unproven: usize,
    pub n_ambiguous: usize,
    pub n_uncertain: usize,
    pub n_not_comparable: usize,
    /// Phase 14.11 — split/merge inheritance pairs.
    pub n_split_merge: usize,
    /// Phase 14.11 — same-face NewError orphans (spatial, not face-id alone).
    pub n_same_face_orphan_new: usize,
    pub largest_regression_err_area_mm2: f64,
    pub accept_ok: bool,
    pub reject_reason: String,
    pub deltas: Vec<RegionalQualityDelta>,
    pub match_ms: f64,
    pub delta_ms: f64,
}

/// Regression tolerances (geometric; validated in phase149/phase1411 tests).
pub const REG_ERR_AREA_ABS_MM2: f64 = 1.0;
pub const REG_ERR_AREA_REL: f64 = 0.05;
pub const REG_MEAN_ABS_MM: f64 = 0.02;
pub const REG_MEAN_REL: f64 = 0.05;
pub const REG_MAX_ABS_MM: f64 = 0.05;
pub const REG_MAX_REL: f64 = 0.08;
pub const REG_RMS_ABS_MM: f64 = 0.025;
pub const REG_RMS_REL: f64 = 0.06;
pub const REG_UNC_ABS_MM2: f64 = 1.0;
pub const REG_UNC_REL: f64 = 0.05;
pub const MATCH_DIST_MM: f64 = 4.0;
pub const MATCH_NORMAL_DOT_MIN: f64 = 0.75;
pub const MATCH_SCORE_MIN: f64 = 0.45;
pub const MATCH_AMBIGUOUS_GAP: f64 = 0.08;
/// Phase 14.11 — local probe radius for elimination / same-face neighbourhood.
pub const LOCAL_PROBE_MM: f64 = MATCH_DIST_MM * 1.5;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EliminationVerdict {
    /// Local after neighbourhood shows no relevant error → may count as improve.
    Eliminated,
    /// Error still visible locally → not an improve; NotComparable.
    StillPresent,
    /// Uncertain / insufficient observation → Uncertain.
    Uncertain,
    /// Map empty / not evaluable in neighbourhood → NotComparable.
    NotComparable,
}

fn grow_ok(before: f64, after: f64, abs_tol: f64, rel_tol: f64) -> bool {
    if after <= before + 1e-12 {
        return true;
    }
    let grow = after - before;
    grow <= abs_tol.max(before.abs() * rel_tol)
}

fn improve_ok(before: f64, after: f64, abs_tol: f64, rel_tol: f64) -> bool {
    if after + 1e-12 >= before {
        return false;
    }
    let drop = before - after;
    drop >= abs_tol
        .max(before.abs() * rel_tol)
        .min(before.abs().max(abs_tol) * 0.5)
        || drop >= abs_tol
}

fn region_to_identity(r: &QualityErrorRegion, map: &QualityMap) -> RegionQualityIdentity {
    let members: Vec<_> = map
        .entries
        .iter()
        .filter(|e| e.region_id == r.region_id)
        .collect();
    let reach = members
        .iter()
        .map(|e| e.reachability)
        .find(|s| !matches!(s, ReachabilityStatus::Unknown))
        .unwrap_or(ReachabilityStatus::Unknown);
    let trim_u = members.iter().any(|e| e.trim_uncertain || e.uncertain);
    RegionQualityIdentity {
        face_index: r.face_index,
        centroid: r.centroid,
        mean_normal: r.mean_normal,
        area_mm2: r.area_mm2,
        class: r.class,
        reachability: reach,
        trim_uncertain: trim_u,
        refine_eligible: r.refine_eligible,
        ephemeral_region_id: r.region_id,
    }
}

fn match_score(a: &RegionQualityIdentity, b: &RegionQualityIdentity) -> f64 {
    if a.class != b.class {
        return 0.0;
    }
    if a.face_index >= 0 && b.face_index >= 0 && a.face_index != b.face_index {
        return 0.0;
    }
    let dist = (a.centroid - b.centroid).length();
    if dist > MATCH_DIST_MM * 2.5 {
        return 0.0;
    }
    let na = a.mean_normal.normalize_or_zero();
    let nb = b.mean_normal.normalize_or_zero();
    let ndot = na.dot(nb).clamp(-1.0, 1.0);
    if ndot < MATCH_NORMAL_DOT_MIN {
        return 0.0;
    }
    let dist_score = (1.0 - dist / (MATCH_DIST_MM * 2.5)).clamp(0.0, 1.0);
    let normal_score =
        ((ndot - MATCH_NORMAL_DOT_MIN) / (1.0 - MATCH_NORMAL_DOT_MIN)).clamp(0.0, 1.0);
    let area_ratio = if a.area_mm2.max(b.area_mm2) > 1e-9 {
        a.area_mm2.min(b.area_mm2) / a.area_mm2.max(b.area_mm2)
    } else {
        1.0
    };
    0.45 * dist_score + 0.35 * normal_score + 0.20 * area_ratio
}

fn rms_proxy(mean: f64, max: f64) -> f64 {
    (0.5 * (mean * mean + max * max)).sqrt()
}

fn err_area_of(r: &QualityErrorRegion) -> f64 {
    match r.class {
        QualityErrorClass::MachinableScallopError | QualityErrorClass::MachinableCoverageGap => {
            r.area_mm2
        }
        QualityErrorClass::BoundaryUncertain | QualityErrorClass::IntegrationUncertain => {
            r.area_mm2
        }
        _ => 0.0,
    }
}

fn face_compatible(a: i32, b: i32) -> bool {
    a < 0 || b < 0 || a == b
}

/// Local after-map probe around a before region (Phase 14.11 elimination proof).
fn probe_elimination(
    before: &QualityErrorRegion,
    before_id: &RegionQualityIdentity,
    after_map: &QualityMap,
) -> EliminationVerdict {
    let radius = LOCAL_PROBE_MM.max((before.area_mm2.max(1.0).sqrt()) * 0.5);
    let mut local_err_area = 0.0_f64;
    let mut local_max = 0.0_f64;
    let mut local_mean_w = 0.0_f64;
    let mut local_w = 0.0_f64;
    let mut uncertain_hit = false;
    let mut any_entry = false;
    let mut cleared_evidence = false;

    for e in &after_map.entries {
        if !face_compatible(before.face_index, e.face_index) {
            continue;
        }
        let d = (e.position - before.centroid).length();
        if d > radius {
            continue;
        }
        any_entry = true;
        if e.uncertain || e.trim_uncertain {
            uncertain_hit = true;
        }
        let na = before_id.mean_normal.normalize_or_zero();
        let nb = e.normal.normalize_or_zero();
        if na.length_squared() > 1e-12
            && nb.length_squared() > 1e-12
            && na.dot(nb) < MATCH_NORMAL_DOT_MIN
        {
            continue;
        }
        // Positive evidence the locus was observed and is within tolerance / covered.
        if matches!(e.class, QualityErrorClass::AlreadyWithinTolerance)
            || (e.covered_by_toolpath && !e.refine_eligible)
        {
            cleared_evidence = true;
        }
        let relevant = matches!(
            e.class,
            QualityErrorClass::MachinableScallopError
                | QualityErrorClass::MachinableCoverageGap
                | QualityErrorClass::BoundaryUncertain
                | QualityErrorClass::IntegrationUncertain
        ) || e.refine_eligible;
        if !relevant {
            continue;
        }
        let tol = REG_MEAN_ABS_MM.max(before.mean_error_mm * 0.35);
        if e.error_mm <= tol && !e.refine_eligible {
            cleared_evidence = true;
            continue;
        }
        local_err_area += e.area_weight_mm2;
        local_max = local_max.max(e.error_mm);
        local_mean_w += e.error_mm * e.area_weight_mm2;
        local_w += e.area_weight_mm2;
    }

    // Also check after regions (centroids) in neighbourhood.
    for r in &after_map.regions {
        if !face_compatible(before.face_index, r.face_index) {
            continue;
        }
        if r.class != before.class && !r.refine_eligible {
            continue;
        }
        if (r.centroid - before.centroid).length() > radius {
            continue;
        }
        any_entry = true;
        let ea = err_area_of(r);
        if ea > REG_ERR_AREA_ABS_MM2 * 0.25 || r.mean_error_mm > REG_MEAN_ABS_MM {
            local_err_area += ea;
            local_max = local_max.max(r.max_error_mm);
            local_mean_w += r.mean_error_mm * ea.max(1.0);
            local_w += ea.max(1.0);
        }
    }

    if uncertain_hit {
        return EliminationVerdict::Uncertain;
    }
    if !any_entry {
        // No observation at all — sampling/segmentation may have missed the area.
        return EliminationVerdict::NotComparable;
    }
    let mean = if local_w > 1e-12 {
        local_mean_w / local_w
    } else {
        0.0
    };
    let still = local_err_area > REG_ERR_AREA_ABS_MM2 * 0.5
        || mean > REG_MEAN_ABS_MM.max(before.mean_error_mm * 0.4)
        || local_max > REG_MAX_ABS_MM.max(before.max_error_mm * 0.5);
    if still {
        EliminationVerdict::StillPresent
    } else if cleared_evidence || local_w < 1e-12 {
        // Observed neighbourhood without relevant residual error.
        EliminationVerdict::Eliminated
    } else {
        EliminationVerdict::Eliminated
    }
}

/// Distance from a point to nearest before refinable/error region on compatible face.
fn nearest_before_dist(
    after_id: &RegionQualityIdentity,
    before_ids: &[RegionQualityIdentity],
    before_regions: &[QualityErrorRegion],
) -> Option<(usize, f64)> {
    let mut best: Option<(usize, f64)> = None;
    for (i, b) in before_ids.iter().enumerate() {
        if b.class != after_id.class && !before_regions[i].refine_eligible {
            continue;
        }
        if !face_compatible(b.face_index, after_id.face_index) {
            continue;
        }
        let d = (b.centroid - after_id.centroid).length();
        if best.map(|(_, bd)| d < bd).unwrap_or(true) {
            best = Some((i, d));
        }
    }
    best
}

/// Build regional balance between two quality maps (+ surface-norm for gates).
pub fn compare_regional_quality(
    before_map: &QualityMap,
    after_map: &QualityMap,
    before_q: &FinishingQualityReport,
    after_q: &FinishingQualityReport,
) -> RegionalBalanceSummary {
    let t0 = std::time::Instant::now();
    let mut summary = RegionalBalanceSummary::default();

    let before_int = before_q
        .surface_norm
        .as_ref()
        .map(|m| m.integration)
        .unwrap_or(IntegrationStatus::IntegrationFailed);
    let after_int = after_q
        .surface_norm
        .as_ref()
        .map(|m| m.integration)
        .unwrap_or(IntegrationStatus::IntegrationFailed);

    if !before_int.allows_improvement_claim() || !after_int.allows_improvement_claim() {
        summary.accept_ok = false;
        summary.reject_reason = format!(
            "Integration nicht vergleichbar ({}/{})",
            before_int.label(),
            after_int.label()
        );
        summary.n_not_comparable = before_map.regions.len().max(after_map.regions.len());
        summary.match_ms = t0.elapsed().as_secs_f64() * 1000.0;
        return summary;
    }

    if before_map.surface_norm_version != after_map.surface_norm_version {
        summary.accept_ok = false;
        summary.reject_reason = "surface_norm Version unterschiedlich".into();
        summary.n_not_comparable = 1;
        summary.match_ms = t0.elapsed().as_secs_f64() * 1000.0;
        return summary;
    }

    // Deterministic order: sort by ephemeral id then face/centroid.
    let mut before_order: Vec<usize> = (0..before_map.regions.len()).collect();
    before_order.sort_by(|&a, &b| {
        let ra = &before_map.regions[a];
        let rb = &before_map.regions[b];
        ra.region_id
            .cmp(&rb.region_id)
            .then(ra.face_index.cmp(&rb.face_index))
            .then(
                ra.centroid
                    .x
                    .partial_cmp(&rb.centroid.x)
                    .unwrap_or(std::cmp::Ordering::Equal),
            )
    });
    let mut after_order: Vec<usize> = (0..after_map.regions.len()).collect();
    after_order.sort_by(|&a, &b| {
        let ra = &after_map.regions[a];
        let rb = &after_map.regions[b];
        ra.region_id
            .cmp(&rb.region_id)
            .then(ra.face_index.cmp(&rb.face_index))
            .then(
                ra.centroid
                    .x
                    .partial_cmp(&rb.centroid.x)
                    .unwrap_or(std::cmp::Ordering::Equal),
            )
    });

    let before_ids: Vec<_> = before_map
        .regions
        .iter()
        .map(|r| region_to_identity(r, before_map))
        .collect();
    let after_ids: Vec<_> = after_map
        .regions
        .iter()
        .map(|r| region_to_identity(r, after_map))
        .collect();

    let mut used_after = vec![false; after_ids.len()];
    let mut pairs: Vec<(usize, Option<usize>, bool)> = Vec::new();

    for &bi in &before_order {
        let b = &before_ids[bi];
        let mut scored: Vec<(usize, f64)> = after_order
            .iter()
            .copied()
            .filter(|ai| !used_after[*ai])
            .map(|ai| (ai, match_score(b, &after_ids[ai])))
            .filter(|(_, s)| *s >= MATCH_SCORE_MIN)
            .collect();
        scored.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));
        if scored.is_empty() {
            pairs.push((bi, None, false));
            continue;
        }
        let (best_i, best_s) = scored[0];
        let ambiguous = scored.len() >= 2 && (best_s - scored[1].1) < MATCH_AMBIGUOUS_GAP;
        used_after[best_i] = true;
        pairs.push((bi, Some(best_i), ambiguous));
    }

    summary.match_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let t1 = std::time::Instant::now();

    let jac_unc_b = before_q
        .surface_norm
        .as_ref()
        .map(|m| m.uncertain_area_estimate_mm2)
        .unwrap_or(before_map.uncertain_area_mm2);
    let jac_unc_a = after_q
        .surface_norm
        .as_ref()
        .map(|m| m.uncertain_area_estimate_mm2)
        .unwrap_or(after_map.uncertain_area_mm2);

    // Track which disappeared befores spawned split/merge children (may be multiple).
    let mut parent_has_children = vec![false; before_ids.len()];

    // First: process matched / ambiguous pairs (not disappearances yet).
    let mut deferred_disappeared: Vec<usize> = Vec::new();

    for (bi, ai_opt, ambiguous) in &pairs {
        let br = &before_map.regions[*bi];
        let bid = &before_ids[*bi];
        if *ambiguous {
            summary.n_ambiguous += 1;
            summary.deltas.push(RegionalQualityDelta {
                before_id: Some(br.region_id),
                after_id: ai_opt.map(|ai| after_map.regions[ai].region_id),
                identity: bid.clone(),
                status: RegionalDeltaStatus::AmbiguousCorrespondence,
                area_before_mm2: br.area_mm2,
                area_after_mm2: ai_opt
                    .map(|ai| after_map.regions[ai].area_mm2)
                    .unwrap_or(0.0),
                err_area_before_mm2: err_area_of(br),
                err_area_after_mm2: ai_opt
                    .map(|ai| err_area_of(&after_map.regions[ai]))
                    .unwrap_or(0.0),
                mean_before_mm: br.mean_error_mm,
                mean_after_mm: ai_opt
                    .map(|ai| after_map.regions[ai].mean_error_mm)
                    .unwrap_or(0.0),
                max_before_mm: br.max_error_mm,
                max_after_mm: ai_opt
                    .map(|ai| after_map.regions[ai].max_error_mm)
                    .unwrap_or(0.0),
                rms_before_mm: rms_proxy(br.mean_error_mm, br.max_error_mm),
                rms_after_mm: 0.0,
                uncertain_before_mm2: if bid.trim_uncertain { br.area_mm2 } else { 0.0 },
                uncertain_after_mm2: 0.0,
                reason: "mehrdeutige Regionszuordnung — kein Verbesserungsclaim".into(),
            });
            continue;
        }

        match ai_opt {
            None => {
                deferred_disappeared.push(*bi);
            }
            Some(ai) => {
                let ar = &after_map.regions[*ai];
                let ea_b = err_area_of(br);
                let ea_a = err_area_of(ar);
                let rms_b = rms_proxy(br.mean_error_mm, br.max_error_mm);
                let rms_a = rms_proxy(ar.mean_error_mm, ar.max_error_mm);
                let unc_b = if bid.trim_uncertain { br.area_mm2 } else { 0.0 };
                let unc_a = if after_ids[*ai].trim_uncertain {
                    ar.area_mm2
                } else {
                    0.0
                };

                if matches!(bid.reachability, ReachabilityStatus::Reachable)
                    && matches!(
                        after_ids[*ai].reachability,
                        ReachabilityStatus::UnreachableTool | ReachabilityStatus::Keepout
                    )
                {
                    summary.n_regressed += 1;
                    summary.largest_regression_err_area_mm2 = summary
                        .largest_regression_err_area_mm2
                        .max((ea_a - ea_b).max(0.0));
                    summary.deltas.push(RegionalQualityDelta {
                        before_id: Some(br.region_id),
                        after_id: Some(ar.region_id),
                        identity: bid.clone(),
                        status: RegionalDeltaStatus::Regressed,
                        area_before_mm2: br.area_mm2,
                        area_after_mm2: ar.area_mm2,
                        err_area_before_mm2: ea_b,
                        err_area_after_mm2: ea_a,
                        mean_before_mm: br.mean_error_mm,
                        mean_after_mm: ar.mean_error_mm,
                        max_before_mm: br.max_error_mm,
                        max_after_mm: ar.max_error_mm,
                        rms_before_mm: rms_b,
                        rms_after_mm: rms_a,
                        uncertain_before_mm2: unc_b,
                        uncertain_after_mm2: unc_a,
                        reason: "Reachability-Regression Reachable→Unreachable/Keepout".into(),
                    });
                    continue;
                }

                if bid.trim_uncertain || after_ids[*ai].trim_uncertain {
                    summary.n_uncertain += 1;
                    summary.deltas.push(RegionalQualityDelta {
                        before_id: Some(br.region_id),
                        after_id: Some(ar.region_id),
                        identity: bid.clone(),
                        status: RegionalDeltaStatus::Uncertain,
                        area_before_mm2: br.area_mm2,
                        area_after_mm2: ar.area_mm2,
                        err_area_before_mm2: ea_b,
                        err_area_after_mm2: ea_a,
                        mean_before_mm: br.mean_error_mm,
                        mean_after_mm: ar.mean_error_mm,
                        max_before_mm: br.max_error_mm,
                        max_after_mm: ar.max_error_mm,
                        rms_before_mm: rms_b,
                        rms_after_mm: rms_a,
                        uncertain_before_mm2: unc_b,
                        uncertain_after_mm2: unc_a,
                        reason: "Region unsicher — kein Verbesserungsclaim".into(),
                    });
                    continue;
                }

                let area_reg = !grow_ok(ea_b, ea_a, REG_ERR_AREA_ABS_MM2, REG_ERR_AREA_REL);
                let mean_reg = !grow_ok(
                    br.mean_error_mm,
                    ar.mean_error_mm,
                    REG_MEAN_ABS_MM,
                    REG_MEAN_REL,
                );
                let max_reg = !grow_ok(
                    br.max_error_mm,
                    ar.max_error_mm,
                    REG_MAX_ABS_MM,
                    REG_MAX_REL,
                );
                let rms_reg = !grow_ok(rms_b, rms_a, REG_RMS_ABS_MM, REG_RMS_REL);
                let unc_reg = !grow_ok(unc_b, unc_a, REG_UNC_ABS_MM2, REG_UNC_REL);
                let strong_area = area_reg && (ea_a > ea_b + REG_ERR_AREA_ABS_MM2.max(ea_b * 0.12));
                let regress =
                    mean_reg || max_reg || rms_reg || unc_reg || (strong_area && mean_reg);

                let improved = br.refine_eligible
                    && (improve_ok(ea_b, ea_a, REG_ERR_AREA_ABS_MM2 * 0.5, REG_ERR_AREA_REL)
                        || improve_ok(
                            br.mean_error_mm,
                            ar.mean_error_mm,
                            REG_MEAN_ABS_MM * 0.5,
                            REG_MEAN_REL,
                        )
                        || improve_ok(
                            br.max_error_mm,
                            ar.max_error_mm,
                            REG_MAX_ABS_MM * 0.5,
                            REG_MAX_REL,
                        ));

                let (status, reason) = if regress {
                    let grow = (ea_a - ea_b).max(0.0);
                    summary.largest_regression_err_area_mm2 =
                        summary.largest_regression_err_area_mm2.max(grow);
                    summary.n_regressed += 1;
                    (
                        RegionalDeltaStatus::Regressed,
                        format!(
                            "regionale Regression area={} mean={} max={} rms={} unc={} strong_area={}",
                            area_reg, mean_reg, max_reg, rms_reg, unc_reg, strong_area
                        ),
                    )
                } else if improved {
                    summary.n_improved += 1;
                    (
                        RegionalDeltaStatus::Improved,
                        "regionale geometrische Verbesserung".into(),
                    )
                } else {
                    summary.n_unchanged += 1;
                    (
                        RegionalDeltaStatus::WithinTolerance,
                        "innerhalb regionaler Toleranz".into(),
                    )
                };

                summary.n_comparable += 1;
                summary.deltas.push(RegionalQualityDelta {
                    before_id: Some(br.region_id),
                    after_id: Some(ar.region_id),
                    identity: bid.clone(),
                    status,
                    area_before_mm2: br.area_mm2,
                    area_after_mm2: ar.area_mm2,
                    err_area_before_mm2: ea_b,
                    err_area_after_mm2: ea_a,
                    mean_before_mm: br.mean_error_mm,
                    mean_after_mm: ar.mean_error_mm,
                    max_before_mm: br.max_error_mm,
                    max_after_mm: ar.max_error_mm,
                    rms_before_mm: rms_b,
                    rms_after_mm: rms_a,
                    uncertain_before_mm2: unc_b,
                    uncertain_after_mm2: unc_a,
                    reason,
                });
            }
        }
    }

    // Unmatched after → split/merge inheritance from deferred disappeared.
    for &ai in &after_order {
        if used_after[ai] {
            continue;
        }
        let ar = &after_map.regions[ai];
        let aid = &after_ids[ai];
        if !(ar.refine_eligible
            || matches!(
                ar.class,
                QualityErrorClass::MachinableScallopError
                    | QualityErrorClass::MachinableCoverageGap
            ))
        {
            continue;
        }

        let mut inherited = false;
        let mut best_bi: Option<(usize, f64)> = None;
        for &bi in &deferred_disappeared {
            let bid = &before_ids[bi];
            let s = match_score(bid, aid);
            if s >= MATCH_SCORE_MIN * 0.85 {
                if best_bi.map(|(_, bs)| s > bs).unwrap_or(true) {
                    best_bi = Some((bi, s));
                }
            }
        }
        // Ambiguous inheritance: two disappeared parents nearly equally close.
        if let Some((bi, best_s)) = best_bi {
            let rivals: Vec<_> = deferred_disappeared
                .iter()
                .copied()
                .filter(|&bj| {
                    bj != bi
                        && match_score(&before_ids[bj], aid) >= MATCH_SCORE_MIN * 0.85
                        && (best_s - match_score(&before_ids[bj], aid)) < MATCH_AMBIGUOUS_GAP
                })
                .collect();
            if !rivals.is_empty() {
                summary.n_ambiguous += 1;
                used_after[ai] = true;
                parent_has_children[bi] = true;
                summary.deltas.push(RegionalQualityDelta {
                    before_id: Some(before_map.regions[bi].region_id),
                    after_id: Some(ar.region_id),
                    identity: aid.clone(),
                    status: RegionalDeltaStatus::AmbiguousCorrespondence,
                    area_before_mm2: before_map.regions[bi].area_mm2,
                    area_after_mm2: ar.area_mm2,
                    err_area_before_mm2: err_area_of(&before_map.regions[bi]),
                    err_area_after_mm2: err_area_of(ar),
                    mean_before_mm: before_map.regions[bi].mean_error_mm,
                    mean_after_mm: ar.mean_error_mm,
                    max_before_mm: before_map.regions[bi].max_error_mm,
                    max_after_mm: ar.max_error_mm,
                    rms_before_mm: rms_proxy(
                        before_map.regions[bi].mean_error_mm,
                        before_map.regions[bi].max_error_mm,
                    ),
                    rms_after_mm: rms_proxy(ar.mean_error_mm, ar.max_error_mm),
                    uncertain_before_mm2: 0.0,
                    uncertain_after_mm2: 0.0,
                    reason: "Split/Merge-Zuordnung mehrdeutig — kein Verbesserungsclaim".into(),
                });
                inherited = true;
            } else {
                parent_has_children[bi] = true;
                used_after[ai] = true;
                inherited = true;
                summary.n_split_merge += 1;
                let br = &before_map.regions[bi];
                let bid = &before_ids[bi];
                let ea_b = err_area_of(br);
                let ea_a = err_area_of(ar);
                // Child vs parent: improve/regress on this fragment only (no parent disappearance credit).
                let status = if improve_ok(ea_b, ea_a, REG_ERR_AREA_ABS_MM2 * 0.5, REG_ERR_AREA_REL)
                    || improve_ok(
                        br.mean_error_mm,
                        ar.mean_error_mm,
                        REG_MEAN_ABS_MM * 0.5,
                        REG_MEAN_REL,
                    ) {
                    summary.n_improved += 1;
                    RegionalDeltaStatus::Improved
                } else if !grow_ok(ea_b, ea_a, REG_ERR_AREA_ABS_MM2, REG_ERR_AREA_REL)
                    || !grow_ok(
                        br.mean_error_mm,
                        ar.mean_error_mm,
                        REG_MEAN_ABS_MM,
                        REG_MEAN_REL,
                    )
                    || !grow_ok(
                        br.max_error_mm,
                        ar.max_error_mm,
                        REG_MAX_ABS_MM,
                        REG_MAX_REL,
                    )
                {
                    summary.n_regressed += 1;
                    summary.largest_regression_err_area_mm2 = summary
                        .largest_regression_err_area_mm2
                        .max((ea_a - ea_b).max(0.0));
                    RegionalDeltaStatus::Regressed
                } else {
                    summary.n_unchanged += 1;
                    RegionalDeltaStatus::WithinTolerance
                };
                summary.deltas.push(RegionalQualityDelta {
                    before_id: Some(br.region_id),
                    after_id: Some(ar.region_id),
                    identity: bid.clone(),
                    status,
                    area_before_mm2: br.area_mm2,
                    area_after_mm2: ar.area_mm2,
                    err_area_before_mm2: ea_b,
                    err_area_after_mm2: ea_a,
                    mean_before_mm: br.mean_error_mm,
                    mean_after_mm: ar.mean_error_mm,
                    max_before_mm: br.max_error_mm,
                    max_after_mm: ar.max_error_mm,
                    rms_before_mm: rms_proxy(br.mean_error_mm, br.max_error_mm),
                    rms_after_mm: rms_proxy(ar.mean_error_mm, ar.max_error_mm),
                    uncertain_before_mm2: 0.0,
                    uncertain_after_mm2: 0.0,
                    reason: "Zuordnung über Split/Merge-Vererbung".into(),
                });
            }
        }
        if inherited {
            continue;
        }

        // Spatial neighbourhood to ANY before error — rematch vs orphan.
        let near = nearest_before_dist(aid, &before_ids, &before_map.regions);
        let near_close = near.map(|(_, d)| d <= LOCAL_PROBE_MM).unwrap_or(false);
        if near_close {
            // Topology rematch noise — WithinTolerance, not NewError.
            used_after[ai] = true;
            summary.n_unchanged += 1;
            summary.deltas.push(RegionalQualityDelta {
                before_id: None,
                after_id: Some(ar.region_id),
                identity: aid.clone(),
                status: RegionalDeltaStatus::WithinTolerance,
                area_before_mm2: 0.0,
                area_after_mm2: ar.area_mm2,
                err_area_before_mm2: 0.0,
                err_area_after_mm2: err_area_of(ar),
                mean_before_mm: 0.0,
                mean_after_mm: ar.mean_error_mm,
                max_before_mm: 0.0,
                max_after_mm: ar.max_error_mm,
                rms_before_mm: 0.0,
                rms_after_mm: rms_proxy(ar.mean_error_mm, ar.max_error_mm),
                uncertain_before_mm2: 0.0,
                uncertain_after_mm2: 0.0,
                reason: "Nachher-Region nahe Vorher-Cluster — Rematch, kein NewError".into(),
            });
            continue;
        }

        // True NewError — same face alone is NOT enough to soft-accept.
        let same_face_prior = before_ids.iter().any(|b| {
            face_compatible(b.face_index, aid.face_index)
                && b.face_index >= 0
                && aid.face_index >= 0
                && b.face_index == aid.face_index
        });
        used_after[ai] = true;
        summary.n_new_error += 1;
        if same_face_prior {
            summary.n_same_face_orphan_new += 1;
        }
        summary.largest_regression_err_area_mm2 =
            summary.largest_regression_err_area_mm2.max(err_area_of(ar));
        summary.deltas.push(RegionalQualityDelta {
            before_id: None,
            after_id: Some(ar.region_id),
            identity: aid.clone(),
            status: RegionalDeltaStatus::NewError,
            area_before_mm2: 0.0,
            area_after_mm2: ar.area_mm2,
            err_area_before_mm2: 0.0,
            err_area_after_mm2: err_area_of(ar),
            mean_before_mm: 0.0,
            mean_after_mm: ar.mean_error_mm,
            max_before_mm: 0.0,
            max_after_mm: ar.max_error_mm,
            rms_before_mm: 0.0,
            rms_after_mm: rms_proxy(ar.mean_error_mm, ar.max_error_mm),
            uncertain_before_mm2: 0.0,
            uncertain_after_mm2: if aid.trim_uncertain { ar.area_mm2 } else { 0.0 },
            reason: if same_face_prior {
                "neue Fehlerregion räumlich getrennt auf bekannter Face — Regression".into()
            } else {
                "neue relevante Fehlerregion ohne Vorher-Zuordnung".into()
            },
        });
    }

    // Disappeared befores not claimed by split → elimination probe (Phase 14.11).
    for &bi in &deferred_disappeared {
        let br = &before_map.regions[bi];
        let bid = &before_ids[bi];
        if parent_has_children[bi] {
            // Parent consumed by split/merge — record as WithinTolerance topology, not improve.
            summary.n_unchanged += 1;
            summary.n_disappeared += 1;
            summary.deltas.push(RegionalQualityDelta {
                before_id: Some(br.region_id),
                after_id: None,
                identity: bid.clone(),
                status: RegionalDeltaStatus::WithinTolerance,
                area_before_mm2: br.area_mm2,
                area_after_mm2: 0.0,
                err_area_before_mm2: err_area_of(br),
                err_area_after_mm2: 0.0,
                mean_before_mm: br.mean_error_mm,
                mean_after_mm: 0.0,
                max_before_mm: br.max_error_mm,
                max_after_mm: 0.0,
                rms_before_mm: rms_proxy(br.mean_error_mm, br.max_error_mm),
                rms_after_mm: 0.0,
                uncertain_before_mm2: if bid.trim_uncertain { br.area_mm2 } else { 0.0 },
                uncertain_after_mm2: 0.0,
                reason: "Vorher-Region in Split/Merge aufgegangen — kein separates Improve".into(),
            });
            continue;
        }

        if !br.refine_eligible {
            summary.n_unchanged += 1;
            summary.deltas.push(RegionalQualityDelta {
                before_id: Some(br.region_id),
                after_id: None,
                identity: bid.clone(),
                status: RegionalDeltaStatus::WithinTolerance,
                area_before_mm2: br.area_mm2,
                area_after_mm2: 0.0,
                err_area_before_mm2: err_area_of(br),
                err_area_after_mm2: 0.0,
                mean_before_mm: br.mean_error_mm,
                mean_after_mm: 0.0,
                max_before_mm: br.max_error_mm,
                max_after_mm: 0.0,
                rms_before_mm: rms_proxy(br.mean_error_mm, br.max_error_mm),
                rms_after_mm: 0.0,
                uncertain_before_mm2: 0.0,
                uncertain_after_mm2: 0.0,
                reason: "nicht refinierbare Region verschwunden".into(),
            });
            continue;
        }

        summary.n_disappeared += 1;
        match probe_elimination(br, bid, after_map) {
            EliminationVerdict::Eliminated => {
                summary.n_eliminated += 1;
                summary.deltas.push(RegionalQualityDelta {
                    before_id: Some(br.region_id),
                    after_id: None,
                    identity: bid.clone(),
                    status: RegionalDeltaStatus::RegionDisappeared,
                    area_before_mm2: br.area_mm2,
                    area_after_mm2: 0.0,
                    err_area_before_mm2: err_area_of(br),
                    err_area_after_mm2: 0.0,
                    mean_before_mm: br.mean_error_mm,
                    mean_after_mm: 0.0,
                    max_before_mm: br.max_error_mm,
                    max_after_mm: 0.0,
                    rms_before_mm: rms_proxy(br.mean_error_mm, br.max_error_mm),
                    rms_after_mm: 0.0,
                    uncertain_before_mm2: if bid.trim_uncertain { br.area_mm2 } else { 0.0 },
                    uncertain_after_mm2: 0.0,
                    reason:
                        "Region geometrisch beseitigt (lokale Nachher-Probe ohne relevanten Fehler)"
                            .into(),
                });
            }
            EliminationVerdict::StillPresent => {
                summary.n_disappeared_unproven += 1;
                summary.n_not_comparable += 1;
                summary.deltas.push(RegionalQualityDelta {
                    before_id: Some(br.region_id),
                    after_id: None,
                    identity: bid.clone(),
                    status: RegionalDeltaStatus::NotComparable,
                    area_before_mm2: br.area_mm2,
                    area_after_mm2: 0.0,
                    err_area_before_mm2: err_area_of(br),
                    err_area_after_mm2: 0.0,
                    mean_before_mm: br.mean_error_mm,
                    mean_after_mm: 0.0,
                    max_before_mm: br.max_error_mm,
                    max_after_mm: 0.0,
                    rms_before_mm: rms_proxy(br.mean_error_mm, br.max_error_mm),
                    rms_after_mm: 0.0,
                    uncertain_before_mm2: 0.0,
                    uncertain_after_mm2: 0.0,
                    reason: "Region in Karte verschwunden, lokal aber noch Fehler nachweisbar — kein Improve"
                        .into(),
                });
            }
            EliminationVerdict::Uncertain => {
                summary.n_disappeared_unproven += 1;
                summary.n_uncertain += 1;
                summary.deltas.push(RegionalQualityDelta {
                    before_id: Some(br.region_id),
                    after_id: None,
                    identity: bid.clone(),
                    status: RegionalDeltaStatus::Uncertain,
                    area_before_mm2: br.area_mm2,
                    area_after_mm2: 0.0,
                    err_area_before_mm2: err_area_of(br),
                    err_area_after_mm2: 0.0,
                    mean_before_mm: br.mean_error_mm,
                    mean_after_mm: 0.0,
                    max_before_mm: br.max_error_mm,
                    max_after_mm: 0.0,
                    rms_before_mm: rms_proxy(br.mean_error_mm, br.max_error_mm),
                    rms_after_mm: 0.0,
                    uncertain_before_mm2: br.area_mm2,
                    uncertain_after_mm2: 0.0,
                    reason: "Verschwundene Region lokal unsicher — kein Improve".into(),
                });
            }
            EliminationVerdict::NotComparable => {
                summary.n_disappeared_unproven += 1;
                summary.n_not_comparable += 1;
                summary.deltas.push(RegionalQualityDelta {
                    before_id: Some(br.region_id),
                    after_id: None,
                    identity: bid.clone(),
                    status: RegionalDeltaStatus::NotComparable,
                    area_before_mm2: br.area_mm2,
                    area_after_mm2: 0.0,
                    err_area_before_mm2: err_area_of(br),
                    err_area_after_mm2: 0.0,
                    mean_before_mm: br.mean_error_mm,
                    mean_after_mm: 0.0,
                    max_before_mm: br.max_error_mm,
                    max_after_mm: 0.0,
                    rms_before_mm: rms_proxy(br.mean_error_mm, br.max_error_mm),
                    rms_after_mm: 0.0,
                    uncertain_before_mm2: 0.0,
                    uncertain_after_mm2: 0.0,
                    reason: "Verschwinden ohne lokale Beobachtung (Sampling/Segmentierung) — kein Improve"
                        .into(),
                });
            }
        }
    }

    if !grow_ok(jac_unc_b, jac_unc_a, REG_UNC_ABS_MM2, REG_UNC_REL) {
        summary.n_uncertain += 1;
        if summary.reject_reason.is_empty() {
            summary.reject_reason = format!(
                "Unsicherheitsfläche gewachsen {:.2}→{:.2}",
                jac_unc_b, jac_unc_a
            );
        }
    }

    // Phase 14.11 accept gate: only proven Improved or Eliminated count as improve.
    let has_improve = summary.n_improved > 0 || summary.n_eliminated > 0;
    let has_height_regress = summary.n_regressed > 0;
    let has_new = summary.n_new_error > 0;
    let no_regional_conflict = !has_height_regress && !has_new && summary.reject_reason.is_empty();

    if has_height_regress {
        summary.accept_ok = false;
        if summary.reject_reason.is_empty() {
            summary.reject_reason = format!(
                "regionale Regression (regressed={}, largest_reg={:.2})",
                summary.n_regressed, summary.largest_regression_err_area_mm2
            );
        }
    } else if has_new {
        // Any NewError vetoes — including same-face spatial orphans.
        // (Split rematch is WithinTolerance; true NewError is never soft-accepted by face-id.)
        summary.accept_ok = false;
        if summary.reject_reason.is_empty() {
            summary.reject_reason = format!(
                "neue Fehlerregion (new_error={}, same_face_orphan={})",
                summary.n_new_error, summary.n_same_face_orphan_new
            );
        }
    } else if has_improve && summary.reject_reason.is_empty() {
        summary.accept_ok = true;
        summary.reject_reason = if summary.n_ambiguous > 0 {
            "regionale Bilanz ok; mehrdeutige Paare nicht als Improved gewertet".into()
        } else if summary.n_eliminated > 0 && summary.n_improved == 0 {
            "regionale Bilanz ok (geometrisch beseitigte Region nachgewiesen)".into()
        } else {
            "regionale Bilanz ok (mindestens eine Region verbessert)".into()
        };
    } else if no_regional_conflict {
        summary.accept_ok = true;
        summary.reject_reason = "keine regionale Regression; globale Prüfung maßgeblich".into();
    } else if !summary.reject_reason.is_empty() {
        summary.accept_ok = false;
    } else {
        summary.accept_ok = false;
        summary.reject_reason =
            "keine regionale Verbesserung und kein klarer Global-Fallback".into();
    }

    // Ambiguous alone never creates accept_ok improvement claim — already excluded from n_improved.
    // Unproven disappearances must not flip accept via has_improve (they don't).

    summary.delta_ms = t1.elapsed().as_secs_f64() * 1000.0;
    summary
}

/// Combined gate: global geometric improvement AND regional balance.
pub fn accept_refinement_with_regional_balance(
    global_ok: bool,
    balance: &RegionalBalanceSummary,
) -> (bool, String) {
    if !global_ok {
        return (false, "globale Qualitätsprüfung negativ".into());
    }
    if !balance.accept_ok {
        return (false, balance.reject_reason.clone());
    }
    (true, "global+regional akzeptiert".into())
}

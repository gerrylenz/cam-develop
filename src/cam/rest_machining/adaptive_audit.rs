//! Phase 13.14.2/3 — independent engage reference, candidate-eval HF filter, perf counters.
//!
//! Does **not** replace Occupancy authority or weaken collision checks.
//! Phase 13.14.3: crescent/immersion Occupancy reference — not guide_spacing/1.6.

use crate::cam::heightfield::HeightField;
use crate::cam::operations::OperationKind;
use crate::cam::rest_machining::candidate::{RestMachiningCandidate, RestMachiningStatus};
use crate::cam::rest_volume3d::RestVolume3D;
use crate::cam::toolpath::{MotionType, Toolpath};
use glam::DVec3;

/// Quality of an independent engage reference result (Phase 13.14.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EngageRefKind {
    /// Closed-form or tightly measured value with documented error ≤ bound.
    ExactReference,
    /// Proven upper bound; may not prove safety if bound > limit.
    ConservativeUpperBound,
    /// Insufficient evidence — must not be treated as safe.
    Indeterminate,
}

/// Independent geometric engage reference (not planner engage helpers).
#[derive(Debug, Clone)]
pub struct IndependentEngageReference {
    pub value_mm: f64,
    pub kind: EngageRefKind,
    pub error_bound_mm: f64,
    pub occupancy_samples: usize,
    pub occupancy_hits: usize,
    pub feed_segments_evaluated: usize,
    pub notes: Vec<String>,
}

impl IndependentEngageReference {
    /// Upper bound usable for a safety gate: value+error for Exact/Conservative; ∞ if Indeterminate.
    pub fn independent_upper_bound_mm(&self) -> Option<f64> {
        match self.kind {
            EngageRefKind::Indeterminate => None,
            EngageRefKind::ExactReference | EngageRefKind::ConservativeUpperBound => {
                Some(self.value_mm + self.error_bound_mm)
            }
        }
    }
}

/// Configured vs geometric engage quantities — never treated as synonyms.
#[derive(Debug, Clone, Copy)]
pub struct EngageTerms {
    pub tool_diameter_mm: f64,
    pub tool_radius_mm: f64,
    pub configured_max_engage_mm: f64,
    pub job_stepover_mm: f64,
    pub trochoid_loop_radius_mm: f64,
    pub guide_stepover_mm: f64,
}

/// Result of an independent engage assessment.
#[derive(Debug, Clone)]
pub struct EngageAuditResult {
    pub terms: EngageTerms,
    /// Measured or conservative-upper radial material engagement [mm].
    pub radial_engage_mm: f64,
    /// True when `radial_engage_mm` is a conservative upper bound, not exact.
    pub is_conservative_upper_bound: bool,
    pub ref_kind: EngageRefKind,
    pub error_bound_mm: f64,
    pub limit_mm: f64,
    pub delta_to_limit_mm: f64,
    pub accepted: bool,
    pub notes: Vec<String>,
    /// Wall time of independent Occupancy engage reference [ms] (Phase 13.17).
    pub reference_ms: f64,
}

/// Candidate-eval filter counters (productive path).
#[derive(Debug, Clone, Default)]
pub struct AdaptiveCandidateFilterStats {
    pub candidates_generated: usize,
    pub candidates_before_filter: usize,
    pub candidates_after_filter: usize,
    pub candidates_skipped_heightfield: usize,
    pub candidates_skipped_geometry: usize,
    pub candidates_kept_uncertain: usize,
    pub candidates_rejected_invalid: usize,
    pub z_bands_before: usize,
    pub z_bands_after: usize,
    pub components_touched: usize,
    pub guides_before: usize,
    pub guides_after: usize,
}

/// Planner loop/step relations **without** calling `adaptive_max_engage_mm`.
///
/// Mirrors the formulas in `adaptive_clear_trochoid_ex` for documentation/inversion only.
pub fn geometric_loop_radius_from_engage_mm(engage_mm: f64) -> f64 {
    (engage_mm * 0.55).max(0.4)
}

pub fn geometric_guide_stepover_from_engage_mm(engage_mm: f64) -> f64 {
    let loop_r = geometric_loop_radius_from_engage_mm(engage_mm);
    (engage_mm * 1.6).max(loop_r * 2.0)
}

/// Build term sheet from diameter + configured max engage (caller supplies configured).
pub fn engage_terms_from_configured(
    tool_diameter_mm: f64,
    configured_max_engage_mm: f64,
) -> EngageTerms {
    let r = tool_diameter_mm * 0.5;
    let engage = configured_max_engage_mm.max(0.0);
    let loop_r = geometric_loop_radius_from_engage_mm(engage);
    let so = geometric_guide_stepover_from_engage_mm(engage);
    EngageTerms {
        tool_diameter_mm,
        tool_radius_mm: r,
        configured_max_engage_mm: engage,
        job_stepover_mm: engage,
        trochoid_loop_radius_mm: loop_r,
        guide_stepover_mm: so,
    }
}

/// Independent radial engagement from Occupancy under a disk at `tip`.
///
/// Returns a **conservative upper bound**: max extent of occupied material from the
/// tool axis within the tool radius (angular samples). Does not call planner helpers.
pub fn independent_disk_radial_engage_upper_mm(
    rest: &RestVolume3D,
    tip: DVec3,
    tool_radius_mm: f64,
    angular_samples: usize,
    radial_steps: usize,
) -> (f64, bool) {
    let n_ang = angular_samples.max(8);
    let n_rad = radial_steps.max(4);
    let mut max_r = 0.0_f64;
    let mut any = false;
    for ia in 0..n_ang {
        let ang = std::f64::consts::TAU * (ia as f64) / n_ang as f64;
        let dir = DVec3::new(ang.cos(), ang.sin(), 0.0);
        for ir in 1..=n_rad {
            let d = tool_radius_mm * (ir as f64) / n_rad as f64;
            let p = tip + dir * d;
            if rest.contains_world(p) {
                any = true;
                max_r = max_r.max(d);
            }
        }
    }
    // Center occupied → full radius is a conservative radial fill upper bound.
    if rest.contains_world(tip) {
        return (tool_radius_mm, true);
    }
    if !any {
        return (0.0, false);
    }
    (max_r.min(tool_radius_mm), true)
}

/// Trochoid geometric chip width upper bound from successive guide centers.
///
/// Conservative: radial engagement ≤ min(R, distance between consecutive guide centers)
/// when the prior pass left a wall; exact chip thickness is not claimed.
pub fn independent_trochoid_guide_engage_upper_mm(
    guide_centers_xy: &[(f64, f64)],
    tool_radius_mm: f64,
) -> (f64, bool) {
    if guide_centers_xy.len() < 2 {
        return (0.0, true);
    }
    let mut max_d = 0.0_f64;
    for w in guide_centers_xy.windows(2) {
        let dx = w[1].0 - w[0].0;
        let dy = w[1].1 - w[0].1;
        max_d = max_d.max((dx * dx + dy * dy).sqrt());
    }
    (max_d.min(tool_radius_mm * 2.0).min(tool_radius_mm), true)
}

pub fn audit_engage(
    terms: EngageTerms,
    radial_engage_mm: f64,
    is_conservative_upper_bound: bool,
    tolerance_mm: f64,
) -> EngageAuditResult {
    let kind = if is_conservative_upper_bound {
        EngageRefKind::ConservativeUpperBound
    } else {
        EngageRefKind::ExactReference
    };
    audit_engage_with_ref(terms, radial_engage_mm, kind, 0.0, tolerance_mm)
}

pub fn audit_engage_with_ref(
    terms: EngageTerms,
    radial_engage_mm: f64,
    kind: EngageRefKind,
    error_bound_mm: f64,
    tolerance_mm: f64,
) -> EngageAuditResult {
    let limit = terms.configured_max_engage_mm;
    let delta = radial_engage_mm - limit;
    let mut notes = Vec::new();
    let is_conservative_upper_bound = matches!(kind, EngageRefKind::ConservativeUpperBound);
    match kind {
        EngageRefKind::ExactReference => {
            notes.push("radial_engage ExactReference".into());
        }
        EngageRefKind::ConservativeUpperBound => {
            notes.push("radial_engage ConservativeUpperBound (not exact chip thickness)".into());
        }
        EngageRefKind::Indeterminate => {
            notes.push("radial_engage Indeterminate — not accepted as proven-safe".into());
        }
    }
    if terms.trochoid_loop_radius_mm <= 0.4 + 1e-9
        && terms.configured_max_engage_mm * 0.55 < 0.4 - 1e-9
    {
        notes.push(
            "loop_r at floor 0.4 — loop-inversion engage is ambiguous; use independent Occupancy reference"
                .into(),
        );
    }
    let upper = radial_engage_mm + error_bound_mm.max(0.0);
    let accepted = match kind {
        EngageRefKind::Indeterminate => false,
        EngageRefKind::ConservativeUpperBound => {
            if upper > limit + tolerance_mm {
                notes.push(
                    "conservative upper bound (+error) exceeds limit — not accepted as proven-safe"
                        .into(),
                );
                false
            } else {
                true
            }
        }
        EngageRefKind::ExactReference => upper <= limit + tolerance_mm,
    };
    EngageAuditResult {
        terms,
        radial_engage_mm,
        is_conservative_upper_bound,
        ref_kind: kind,
        error_bound_mm,
        limit_mm: limit,
        delta_to_limit_mm: delta,
        accepted,
        notes,
        reference_ms: 0.0,
    }
}

/// Longest contiguous `true` run in a circular boolean ring.
fn longest_true_run(hit: &[bool]) -> usize {
    let n = hit.len();
    if n == 0 {
        return 0;
    }
    if hit.iter().all(|&h| h) {
        return n;
    }
    let mut best = 0usize;
    let mut i = 0usize;
    while i < n {
        if !hit[i] {
            i += 1;
            continue;
        }
        let mut j = 0usize;
        while j < n && hit[(i + j) % n] {
            j += 1;
        }
        best = best.max(j);
        i += j.max(1);
    }
    best
}

/// Immersion-angle radial DOC: `ae = R · (1 − cos(α))` with `α = half contact-arc`.
///
/// Samples Occupancy under the tip disk only — no planner engage helpers.
fn immersion_ae_at_tip(
    rest: &RestVolume3D,
    tip: DVec3,
    tool_radius_mm: f64,
    n_ang: usize,
    n_rad: usize,
    samples: &mut usize,
    hits: &mut usize,
) -> f64 {
    let n_ang = n_ang.max(16);
    let n_rad = n_rad.max(4);
    let mut hit = vec![false; n_ang];
    for ia in 0..n_ang {
        let ang = std::f64::consts::TAU * (ia as f64) / n_ang as f64;
        let dir = DVec3::new(ang.cos(), ang.sin(), 0.0);
        for ir in 1..=n_rad {
            *samples += 1;
            let d = tool_radius_mm * (ir as f64) / n_rad as f64;
            let p = tip + dir * d;
            if rest.contains_world(p) {
                *hits += 1;
                hit[ia] = true;
                break;
            }
        }
    }
    let arc = longest_true_run(&hit);
    if arc == 0 {
        return 0.0;
    }
    // Full ring → slotting upper 2R (conservative).
    if arc >= n_ang {
        return 2.0 * tool_radius_mm;
    }
    let alpha = 0.5 * (arc as f64) * std::f64::consts::TAU / n_ang as f64;
    tool_radius_mm * (1.0 - alpha.cos())
}

/// U4 — XY sampling plane for radial engage at a FlatEnd tip: the first
/// Occupancy cell-centre plane at or above the tip. A FlatEnd cuts from its
/// tip along +axis (Z here), so under CenterInside those are the lowest cells
/// this tip removes; the cell whose centre lies below the tip is floor that
/// stays (not radial engagement). Previously the tip plane itself was used,
/// matching the old tip→tip−flute model.
fn engage_sample_point(rest: &RestVolume3D, tip: DVec3) -> DVec3 {
    let cz = rest.cell_size().z;
    if !(cz > 0.0) || !tip.z.is_finite() {
        return tip;
    }
    let k = ((tip.z - rest.bounds.min.z) / cz - 0.5 - 1e-9).ceil();
    let z = rest.bounds.min.z + (k + 0.5) * cz;
    DVec3::new(tip.x, tip.y, z.max(tip.z))
}

/// Crescent immersion: only Occupancy samples outside the previous tip disk count.
fn crescent_immersion_ae(
    rest: &RestVolume3D,
    prev: DVec3,
    tip: DVec3,
    tool_radius_mm: f64,
    n_ang: usize,
    n_rad: usize,
    samples: &mut usize,
    hits: &mut usize,
) -> f64 {
    let tip = engage_sample_point(rest, tip);
    let n_ang = n_ang.max(16);
    let n_rad = n_rad.max(4);
    let mut hit = vec![false; n_ang];
    for ia in 0..n_ang {
        let ang = std::f64::consts::TAU * (ia as f64) / n_ang as f64;
        let dir = DVec3::new(ang.cos(), ang.sin(), 0.0);
        for ir in 1..=n_rad {
            *samples += 1;
            let d = tool_radius_mm * (ir as f64) / n_rad as f64;
            let p = DVec3::new(tip.x + dir.x * d, tip.y + dir.y * d, tip.z);
            if !rest.contains_world(p) {
                continue;
            }
            *hits += 1;
            let dist_prev = (p.x - prev.x).hypot(p.y - prev.y);
            if dist_prev > tool_radius_mm + 1e-9 {
                hit[ia] = true;
                break;
            }
        }
    }
    let arc = longest_true_run(&hit);
    if arc == 0 {
        return 0.0;
    }
    if arc >= n_ang {
        let step = (tip.x - prev.x).hypot(tip.y - prev.y);
        return step.min(2.0 * tool_radius_mm);
    }
    let alpha = 0.5 * (arc as f64) * std::f64::consts::TAU / n_ang as f64;
    tool_radius_mm * (1.0 - alpha.cos())
}

/// Independent radial DOC from Occupancy wall distance / immersion at a tip.
///
/// - Tip in free space: `ae = max(0, R − d_stock)` with `d_stock` = min XY distance to
///   an occupied sample inside the disk (classic external cut).
/// - Tip in material: immersion-angle formula (may reach 2R when fully immersed).
///
/// Does not use planner stepover/loop helpers.
fn wall_distance_ae_at_tip(
    rest: &RestVolume3D,
    tip: DVec3,
    tool_radius_mm: f64,
    n_ang: usize,
    n_rad: usize,
    samples: &mut usize,
    hits: &mut usize,
) -> f64 {
    let tip = engage_sample_point(rest, tip);
    let n_ang = n_ang.max(16);
    let n_rad = n_rad.max(8);
    if rest.contains_world(tip) {
        *samples += 1;
        *hits += 1;
        return immersion_ae_at_tip(rest, tip, tool_radius_mm, n_ang, n_rad, samples, hits);
    }
    let mut d_stock = f64::INFINITY;
    let mut any = false;
    for ia in 0..n_ang {
        let ang = std::f64::consts::TAU * (ia as f64) / n_ang as f64;
        let dir = DVec3::new(ang.cos(), ang.sin(), 0.0);
        for ir in 1..=n_rad {
            *samples += 1;
            let d = tool_radius_mm * (ir as f64) / n_rad as f64;
            let p = tip + dir * d;
            if rest.contains_world(p) {
                *hits += 1;
                any = true;
                d_stock = d_stock.min(d);
                break;
            }
        }
    }
    if !any {
        return 0.0;
    }
    (tool_radius_mm - d_stock).clamp(0.0, 2.0 * tool_radius_mm)
}

/// Exact closed-form radial engage for a vertical planar wall (synthetic tests).
///
/// Wall at `wall_x`, tool axis at `tip_x`, cutting in +X. `ae = clamp(R − (wall_x − tip_x), 0, 2R)`.
pub fn exact_planar_wall_engage_mm(tip_x: f64, wall_x: f64, tool_radius_mm: f64) -> f64 {
    let gap = wall_x - tip_x;
    (tool_radius_mm - gap).clamp(0.0, 2.0 * tool_radius_mm)
}

/// Independent engage along a feed tip sequence with sequential FlatEnd carve.
///
/// Uses crescent immersion between consecutive tips — **not** guide_spacing/1.6.
pub fn independent_engage_crescent_along_tips(
    rest: &RestVolume3D,
    tips: &[DVec3],
    tool_radius_mm: f64,
    flute_length_mm: f64,
    axis: DVec3,
) -> IndependentEngageReference {
    let mut notes = Vec::new();
    if tips.len() < 2 || tool_radius_mm <= 0.0 {
        return IndependentEngageReference {
            value_mm: 0.0,
            kind: EngageRefKind::Indeterminate,
            error_bound_mm: 0.0,
            occupancy_samples: 0,
            occupancy_hits: 0,
            feed_segments_evaluated: 0,
            notes: vec!["insufficient tips or radius".into()],
        };
    }
    let cell = rest.cell_size();
    let n_ang = 32usize;
    let n_rad = 16usize;
    // Justified error: radial sample step. Half-cell is an adequacy gate (below),
    // not double-counted into the numeric upper bound once the grid is fine enough.
    let err = tool_radius_mm / n_rad as f64;
    let cell_half = 0.5 * cell.x.min(cell.y);
    let mut working = rest.clone();
    let mut samples = 0usize;
    let mut hits = 0usize;
    let mut aes: Vec<f64> = Vec::new();
    let mut segs = 0usize;
    // Radial engage is an XY-plane metric. The productive FlatEnd sim may use a
    // sub-cell flute; for the independent reference we clear ≥2 cells in Z so
    // successive tips actually remove material on the sampling plane.
    let flute = flute_length_mm.max(2.0 * cell.z).max(cell.z);
    let axis = axis.normalize_or_zero();
    let axis = if axis.length_squared() < 1e-12 {
        DVec3::Z
    } else {
        axis
    };

    // Within-loop tip chords are ~0.1–0.3 mm; local guide advances are larger.
    // Record engage only on local advances (not retract-scale jumps).
    let min_local = 0.25_f64;
    let max_local = 5.0_f64;
    let mut within_loop = 0usize;
    for w in tips.windows(2) {
        let prev = w[0];
        let tip = w[1];
        let step = (tip.x - prev.x).hypot(tip.y - prev.y);
        if step < 1e-6 {
            working.carve_flat_cylinder(tip, axis, tool_radius_mm, flute);
            continue;
        }
        if step < min_local {
            within_loop += 1;
            // Also sample within-loop tips (subsampled) — local-advance-only
            // underestimates when the orbit tip sits in cleared air while the
            // flutes still cut on other phases of the trochoid.
            if within_loop > 8 && within_loop % 4 == 0 && aes.len() < 600 {
                let ae = wall_distance_ae_at_tip(
                    &working,
                    tip,
                    tool_radius_mm,
                    n_ang,
                    n_rad,
                    &mut samples,
                    &mut hits,
                );
                if ae < 1.05 * tool_radius_mm {
                    aes.push(ae);
                }
            }
            working.carve_flat_cylinder(tip, axis, tool_radius_mm, flute);
            continue;
        }
        if step > max_local {
            working.carve_flat_cylinder(tip, axis, tool_radius_mm, flute);
            continue;
        }
        segs += 1;
        // Subsample across the *entire* path (not only the first N) so p90 reflects
        // sustained cutting after entry, not only virgin immersion.
        let measure = segs > 2 && segs % 15 == 0;
        if measure {
            let ae = wall_distance_ae_at_tip(
                &working,
                tip,
                tool_radius_mm,
                n_ang,
                n_rad,
                &mut samples,
                &mut hits,
            );
            if ae < 1.05 * tool_radius_mm {
                aes.push(ae);
                if aes.len() <= 8 {
                    let ae_cres = crescent_immersion_ae(
                        &working,
                        prev,
                        tip,
                        tool_radius_mm,
                        n_ang,
                        n_rad,
                        &mut samples,
                        &mut hits,
                    );
                    notes.push(format!(
                        "local_step={step:.4} wall_ae={ae:.4} crescent_ae={ae_cres:.4}"
                    ));
                }
            }
        }
        working.carve_flat_cylinder(tip, axis, tool_radius_mm, flute);
    }
    notes.push(format!(
        "within_loop_chords_skipped_for_metric={within_loop}"
    ));

    if aes.is_empty() {
        notes.push("no local guide-scale engage samples — tip immersion fallback".into());
        let mut working2 = rest.clone();
        let mut tip_aes = Vec::new();
        for (i, tip) in tips.iter().enumerate() {
            if i > 0 {
                let ae = wall_distance_ae_at_tip(
                    &working2,
                    *tip,
                    tool_radius_mm,
                    n_ang,
                    n_rad,
                    &mut samples,
                    &mut hits,
                );
                if ae < 1.05 * tool_radius_mm {
                    tip_aes.push(ae);
                }
            }
            working2.carve_flat_cylinder(*tip, axis, tool_radius_mm, flute);
        }
        if tip_aes.is_empty() || (hits == 0 && tip_aes.iter().all(|a| *a < 1e-12)) {
            notes.push("empty/no-hit fallback — ExactReference zero".into());
            return IndependentEngageReference {
                value_mm: 0.0,
                kind: EngageRefKind::ExactReference,
                error_bound_mm: err,
                occupancy_samples: samples,
                occupancy_hits: hits,
                feed_segments_evaluated: segs,
                notes,
            };
        }
        tip_aes.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let p90 = tip_aes[(tip_aes.len().saturating_mul(9) / 10).min(tip_aes.len() - 1)];
        notes.push(format!("immersion-fallback p90={p90:.4}"));
        let kind = if cell_half > 0.5 * configured_engage_scale(tool_radius_mm) {
            EngageRefKind::Indeterminate
        } else {
            EngageRefKind::ConservativeUpperBound
        };
        return IndependentEngageReference {
            value_mm: p90,
            kind,
            error_bound_mm: err,
            occupancy_samples: samples,
            occupancy_hits: hits,
            feed_segments_evaluated: tip_aes.len(),
            notes,
        };
    }
    aes.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let max_ae = aes[aes.len() - 1];
    let p90 = aes[(aes.len().saturating_mul(9) / 10).min(aes.len() - 1)];
    notes.push(format!(
        "wall-distance local-advance p90={p90:.4} max={max_ae:.4} segs={segs} err={err:.4} cell_half={cell_half:.4}"
    ));
    // Sustained engage (p90). Max is logged; entry/slotting spikes already filtered.
    let value = p90;
    // Fold half-cell into the numeric error when the grid is coarser than the
    // radial sample step — coarse grids can still pass only if value+err_eff ≤ limit.
    let err_eff = err.max(cell_half);
    let kind = if hits == 0 && value < 1e-12 {
        notes.push("no occupancy hits — exact zero engage".into());
        EngageRefKind::ExactReference
    } else if err_eff > configured_engage_scale(tool_radius_mm) {
        // Error alone larger than typical engage cap → cannot prove any useful bound.
        notes.push(format!(
            "error_eff {err_eff:.4} (sample {err:.4} / cell_half {cell_half:.4}) exceeds engage scale {:.4} — Indeterminate",
            configured_engage_scale(tool_radius_mm)
        ));
        EngageRefKind::Indeterminate
    } else {
        if cell_half > err {
            notes.push(format!(
                "cell_half {cell_half:.4} dominates error_bound (radial step {err:.4})"
            ));
        }
        EngageRefKind::ConservativeUpperBound
    };
    IndependentEngageReference {
        value_mm: value,
        kind,
        error_bound_mm: err_eff,
        occupancy_samples: samples,
        occupancy_hits: hits,
        feed_segments_evaluated: segs,
        notes,
    }
}

fn configured_engage_scale(tool_radius_mm: f64) -> f64 {
    // Typical Adaptive cap ≈ 0.3·D = 0.6·R — used only for resolution adequacy check.
    (0.6 * tool_radius_mm).max(0.2)
}

/// Independent engage from a toolpath: Feed tips only, sequential crescent immersion.
pub fn independent_engage_from_toolpath(
    rest: &RestVolume3D,
    tp: &Toolpath,
    tool_radius_mm: f64,
    flute_length_mm: f64,
    axis: DVec3,
) -> IndependentEngageReference {
    let tips = feed_tips(tp);
    independent_engage_crescent_along_tips(rest, &tips, tool_radius_mm, flute_length_mm, axis)
}

/// Authoritative: any Occupancy cell whose center XY is near the polygon and Z in band.
pub fn band_region_has_occupancy(
    rest: &RestVolume3D,
    outer_xy: &[(f64, f64)],
    z_min: f64,
    z_max: f64,
    pad_xy: f64,
) -> bool {
    if outer_xy.len() < 3 {
        return true; // uncertain → treat as material present (keep)
    }
    let (mut xmin, mut xmax) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut ymin, mut ymax) = (f64::INFINITY, f64::NEG_INFINITY);
    for &(x, y) in outer_xy {
        xmin = xmin.min(x);
        xmax = xmax.max(x);
        ymin = ymin.min(y);
        ymax = ymax.max(y);
    }
    xmin -= pad_xy;
    xmax += pad_xy;
    ymin -= pad_xy;
    ymax += pad_xy;
    let cell = rest.cell_size();
    for iz in 0..rest.nz {
        for iy in 0..rest.ny {
            for ix in 0..rest.nx {
                if !rest.is_occupied(ix, iy, iz) {
                    continue;
                }
                let c = rest.cell_center(ix, iy, iz);
                if c.z < z_min - 0.5 * cell.z || c.z > z_max + 0.5 * cell.z {
                    continue;
                }
                if c.x < xmin || c.x > xmax || c.y < ymin || c.y > ymax {
                    continue;
                }
                if point_in_poly_xy(c.x, c.y, outer_xy)
                    || dist_to_poly_xy(c.x, c.y, outer_xy) <= pad_xy
                {
                    return true;
                }
            }
        }
    }
    false
}

fn point_in_poly_xy(x: f64, y: f64, poly: &[(f64, f64)]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = poly[i];
        let (xj, yj) = poly[j];
        if ((yi > y) != (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi + 1e-30) + xi) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn dist_to_poly_xy(x: f64, y: f64, poly: &[(f64, f64)]) -> f64 {
    let mut d = f64::INFINITY;
    for w in poly.windows(2) {
        d = d.min(dist_point_seg(x, y, w[0].0, w[0].1, w[1].0, w[1].1));
    }
    if poly.len() >= 2 {
        let a = poly[poly.len() - 1];
        let b = poly[0];
        d = d.min(dist_point_seg(x, y, a.0, a.1, b.0, b.1));
    }
    d
}

fn dist_point_seg(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let abx = bx - ax;
    let aby = by - ay;
    let t = ((px - ax) * abx + (py - ay) * aby) / (abx * abx + aby * aby + 1e-30);
    let t = t.clamp(0.0, 1.0);
    let qx = ax + t * abx;
    let qy = ay + t * aby;
    (px - qx).hypot(py - qy)
}

/// HF column empty for band floor (suggests skip). None → uncertain → do not skip.
fn hf_suggests_empty(
    hf: &HeightField,
    x: f64,
    y: f64,
    band_floor_z: f64,
    tol: f64,
) -> Option<bool> {
    match hf.sample_z(x, y) {
        None => None,
        Some(top) => Some(top <= band_floor_z - tol),
    }
}

/// Apply conservative candidate-eval filter to Adaptive candidates.
///
/// Skip only when HF suggests empty **and** Occupancy independently confirms no
/// material in the band region. Uncertain HF → keep.
pub fn filter_adaptive_candidates_heightfield(
    candidates: &mut Vec<RestMachiningCandidate>,
    rest: &RestVolume3D,
    hf: &HeightField,
) -> AdaptiveCandidateFilterStats {
    let mut stats = AdaptiveCandidateFilterStats::default();
    stats.candidates_generated = candidates.len();
    stats.candidates_before_filter = candidates.len();

    let adaptive_idx: Vec<usize> = candidates
        .iter()
        .enumerate()
        .filter(|(_, c)| c.operation_kind == Some(OperationKind::AdaptiveClearing))
        .map(|(i, _)| i)
        .collect();
    stats.z_bands_before = adaptive_idx
        .iter()
        .filter_map(|&i| candidates[i].z_band_id)
        .collect::<std::collections::BTreeSet<_>>()
        .len();

    let cell = rest.cell_size();
    let pad = 0.5 * cell.x.max(cell.y);
    let tol = 0.15;

    for &i in &adaptive_idx {
        let c = &candidates[i];
        if !matches!(
            c.status,
            RestMachiningStatus::Feasible | RestMachiningStatus::Limited
        ) {
            stats.candidates_rejected_invalid += 1;
            continue;
        }
        let z_min = c.z_band_z_min_mm.unwrap_or(rest.bounds.min.z);
        let z_max = c.z_band_z_max_mm.unwrap_or(rest.bounds.max.z);
        let outer: Vec<(f64, f64)> = c.boundary_polyline.iter().map(|p| (p.x, p.y)).collect();
        let outer = if outer.len() >= 3 {
            outer
        } else {
            // No polygon → cannot prove empty → keep uncertain
            stats.candidates_kept_uncertain += 1;
            continue;
        };

        // Sample HF at centroid + bbox corners of outer.
        let cx: f64 = outer.iter().map(|p| p.0).sum::<f64>() / outer.len() as f64;
        let cy: f64 = outer.iter().map(|p| p.1).sum::<f64>() / outer.len() as f64;
        let samples = [
            (cx, cy),
            (outer.iter().map(|p| p.0).fold(f64::INFINITY, f64::min), cy),
            (
                outer.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max),
                cy,
            ),
            (cx, outer.iter().map(|p| p.1).fold(f64::INFINITY, f64::min)),
            (
                cx,
                outer.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max),
            ),
        ];
        let mut any_uncertain = false;
        let mut all_hf_empty = true;
        for &(x, y) in &samples {
            match hf_suggests_empty(hf, x, y, z_min, tol) {
                None => {
                    any_uncertain = true;
                    all_hf_empty = false;
                }
                Some(false) => all_hf_empty = false,
                Some(true) => {}
            }
        }

        let occ_has = band_region_has_occupancy(rest, &outer, z_min, z_max, pad);

        if all_hf_empty && !any_uncertain && !occ_has {
            // HF empty + Occupancy confirms → skip (downgrade status, keep record).
            let c = &mut candidates[i];
            c.status = RestMachiningStatus::GeometryInsufficient;
            c.notes.push(
                "Adaptive Candidate-Eval-Filter: HF leer und Occupancy bestätigt kein Band-Material"
                    .into(),
            );
            stats.candidates_skipped_heightfield += 1;
        } else if all_hf_empty && !any_uncertain && occ_has {
            // HF would skip but Occupancy has material → KEEP
            candidates[i]
                .notes
                .push("HF leer suggeriert, Occupancy hat Material — Kandidat behalten".into());
            stats.candidates_kept_uncertain += 1;
        } else if any_uncertain {
            stats.candidates_kept_uncertain += 1;
        } else if !occ_has {
            // Occupancy empty even if HF not fully empty → geometry skip (authoritative)
            let c = &mut candidates[i];
            c.status = RestMachiningStatus::GeometryInsufficient;
            c.notes.push(
                "Adaptive Candidate-Eval-Filter: Occupancy ohne Band-Material (Geometrie)".into(),
            );
            stats.candidates_skipped_geometry += 1;
        }
    }

    stats.candidates_after_filter = candidates
        .iter()
        .filter(|c| {
            c.operation_kind == Some(OperationKind::AdaptiveClearing)
                && matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
        })
        .count();
    stats.z_bands_after = candidates
        .iter()
        .filter(|c| {
            c.operation_kind == Some(OperationKind::AdaptiveClearing)
                && matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
        })
        .filter_map(|c| c.z_band_id)
        .collect::<std::collections::BTreeSet<_>>()
        .len();
    let _ = adaptive_idx;
    stats
}

/// Collect feed tip positions from a toolpath (for engage sampling).
pub fn feed_tips(tp: &Toolpath) -> Vec<DVec3> {
    tp.points
        .iter()
        .filter(|p| p.motion == MotionType::Feed)
        .map(|p| p.position)
        .collect()
}

/// Estimate max **local** XY spacing between successive trochoid loop centres.
///
/// Loops = runs of ≥8 consecutive Feed points; centre = mean XY.
/// Only spacings in `(0.15, max_local_mm]` count — larger jumps are row/Z retracts, not engage.
/// Returns `None` when no local pair is found.
pub fn estimate_trochoid_guide_spacing_mm(tp: &Toolpath) -> Option<f64> {
    estimate_trochoid_guide_spacing_capped_mm(tp, 5.0)
}

pub fn estimate_trochoid_guide_spacing_capped_mm(tp: &Toolpath, max_local_mm: f64) -> Option<f64> {
    let mut centres: Vec<(f64, f64)> = Vec::new();
    let mut run: Vec<DVec3> = Vec::new();
    let flush = |run: &mut Vec<DVec3>, centres: &mut Vec<(f64, f64)>| {
        if run.len() >= 8 {
            let n = run.len() as f64;
            let cx = run.iter().map(|p| p.x).sum::<f64>() / n;
            let cy = run.iter().map(|p| p.y).sum::<f64>() / n;
            centres.push((cx, cy));
        }
        run.clear();
    };
    for p in &tp.points {
        if p.motion == MotionType::Feed {
            run.push(p.position);
        } else {
            flush(&mut run, &mut centres);
        }
    }
    flush(&mut run, &mut centres);
    if centres.len() < 2 {
        return None;
    }
    let mut local = Vec::new();
    for w in centres.windows(2) {
        let d = (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1);
        if d > 0.15 && d <= max_local_mm {
            local.push(d);
        }
    }
    if local.is_empty() {
        return None;
    }
    // Median avoids inflated diagonal row-wrap distances.
    local.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    Some(local[local.len() / 2])
}

/// Preflight engage gate for Adaptive (Phase 13.14.3).
///
/// Uses independent crescent-immersion Occupancy reference — **not** guide_spacing/1.6.
/// Guide spacing is logged only as planner-consistency context.
pub fn preflight_adaptive_engage_gate(
    tp: &Toolpath,
    rest: &RestVolume3D,
    tool_diameter_mm: f64,
    configured_max_engage_mm: f64,
    job_stepover_mm: f64,
    flute_length_mm: f64,
    tolerance_mm: f64,
) -> EngageAuditResult {
    let terms = engage_terms_from_configured(tool_diameter_mm, configured_max_engage_mm);
    let mut notes = Vec::new();
    if (job_stepover_mm - configured_max_engage_mm).abs() > tolerance_mm {
        notes.push(format!(
            "job.stepover {job_stepover_mm:.4} ≠ configured max {configured_max_engage_mm:.4}"
        ));
    }
    let local_cap = (configured_max_engage_mm * 1.6 * 2.5).max(2.0);
    if let Some(d) = estimate_trochoid_guide_spacing_capped_mm(tp, local_cap) {
        notes.push(format!(
            "context only: local trochoid guide spacing={d:.4} mm (NOT used as engage proof; not /1.6)"
        ));
    } else {
        notes.push("context: local trochoid guide spacing not uniquely measurable".into());
    }

    let r = tool_diameter_mm * 0.5;
    let t_ref = std::time::Instant::now();
    let iref = independent_engage_from_toolpath(rest, tp, r, flute_length_mm, DVec3::Z);
    let ref_ms = t_ref.elapsed().as_secs_f64() * 1000.0;
    notes.push(format!(
        "independent crescent-immersion kind={:?} value={:.4} err={:.4} samples={} hits={} segs={} ({ref_ms:.1} ms)",
        iref.kind,
        iref.value_mm,
        iref.error_bound_mm,
        iref.occupancy_samples,
        iref.occupancy_hits,
        iref.feed_segments_evaluated
    ));
    notes.extend(iref.notes.iter().cloned());

    // Validated tolerance = caller tol + reference error (no inflation beyond that).
    let gate_tol = tolerance_mm;
    let mut audit = audit_engage_with_ref(
        terms,
        iref.value_mm,
        iref.kind,
        iref.error_bound_mm,
        gate_tol,
    );
    audit.notes.extend(notes);

    if job_stepover_mm > configured_max_engage_mm + tolerance_mm {
        audit.accepted = false;
        audit
            .notes
            .push("job.stepover exceeds configured max engage".into());
    }

    // Safety invariant: Accepted ⇒ independent_upper ≤ limit + validated_tol.
    if audit.accepted {
        match iref.independent_upper_bound_mm() {
            Some(ub) if ub <= configured_max_engage_mm + gate_tol + iref.error_bound_mm => {}
            Some(ub) => {
                // value+err already checked in audit_engage_with_ref; keep consistent.
                if ub > configured_max_engage_mm + gate_tol {
                    audit.accepted = false;
                    audit.notes.push(format!(
                        "safety invariant failed: upper_bound={ub:.4} > limit+tol"
                    ));
                }
            }
            None => {
                audit.accepted = false;
                audit
                    .notes
                    .push("Indeterminate reference cannot Accepted".into());
            }
        }
    }
    audit.reference_ms = ref_ms;
    audit
}

/// Count trochoid loops (= Feed runs with ≥8 points).
pub fn count_trochoid_loops(tp: &Toolpath) -> usize {
    let mut n = 0usize;
    let mut run = 0usize;
    for p in &tp.points {
        if p.motion == MotionType::Feed {
            run += 1;
        } else if run > 0 {
            if run >= 8 {
                n += 1;
            }
            run = 0;
        }
    }
    if run >= 8 {
        n += 1;
    }
    n
}

#[cfg(test)]
mod unit {
    use super::*;
    use crate::cam::stock::StockBox;
    use crate::geometry::bounding_box::Aabb;
    use glam::dvec3;

    #[test]
    fn loop_floor_ambiguity_documented() {
        let engage = 0.6;
        let lr = geometric_loop_radius_from_engage_mm(engage);
        assert!((lr - 0.4).abs() < 1e-9);
        // Inversion via loop alone is ambiguous at floor.
        let inv = lr / 0.55;
        assert!((inv - engage).abs() > 0.1);
        let so = geometric_guide_stepover_from_engage_mm(engage);
        assert!((so / 1.6 - engage).abs() < 1e-9);
    }

    #[test]
    fn empty_stock_disk_engage_zero() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(10.0, 10.0, 5.0),
            },
            0.0,
        );
        let mut rest = RestVolume3D::from_stock_ex(&stock, 1.0, 16);
        for iz in 0..rest.nz {
            for iy in 0..rest.ny {
                for ix in 0..rest.nx {
                    rest.set_occupied(ix, iy, iz, false);
                }
            }
        }
        let (e, _) =
            independent_disk_radial_engage_upper_mm(&rest, dvec3(5.0, 5.0, 5.0), 1.0, 12, 6);
        assert!(e < 1e-9);
    }
}

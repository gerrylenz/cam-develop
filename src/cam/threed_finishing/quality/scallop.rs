//! Independent geometric scallop — continuous tracks + adaptive envelope (Phase 14.2).

use super::adaptive::{
    AdaptiveAbort, AdaptiveParams, AdaptiveStats, base_sample_spacing, needs_refine,
};
use super::adjacency::{AdjacencyClass, AdjacencyReport, assess_adjacencies};
use super::tracks::{
    ToolTrack, TrackId, TrackReconstruction, min_dist_to_ball_center_path, nearest_tip_on_track,
    reconstruct_tracks, sample_track_tips,
};
use crate::cad::occt_cyl::brep_project_along_axis;
use crate::cam::cut_frame::CutFrame;
use crate::cam::heightfield::RemovalProfile;
use crate::cam::toolpath::{FinishStrategyOrigin, Toolpath};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::path::Path;

/// Analytical ball scallop (reference only): h = R − √(R² − (a/2)²).
pub fn theory_scallop_mm(radius: f64, stepover: f64) -> Option<f64> {
    if radius <= 1e-9 || stepover <= 0.0 || stepover * 0.5 >= radius {
        return None;
    }
    Some(radius - (radius * radius - (stepover * 0.5).powi(2)).sqrt())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ScallopStatus {
    ScallopWithinTolerance,
    ScallopExceeded,
    BoundaryUncertain,
    UnsupportedGeometry,
}

impl ScallopStatus {
    #[cfg(test)]
    pub fn label(self) -> &'static str {
        match self {
            Self::ScallopWithinTolerance => "ScallopWithinTolerance",
            Self::ScallopExceeded => "ScallopExceeded",
            Self::BoundaryUncertain => "BoundaryUncertain",
            Self::UnsupportedGeometry => "UnsupportedGeometry",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScallopSample {
    pub mid_world: DVec3,
    pub surface: DVec3,
    pub normal: DVec3,
    pub spacing_mm: f64,
    pub measured_mm: f64,
    pub theory_mm: Option<f64>,
    pub status: ScallopStatus,
    pub origin_a: FinishStrategyOrigin,
    pub origin_b: FinishStrategyOrigin,
    #[serde(default)]
    pub track_a: Option<u64>,
    #[serde(default)]
    pub track_b: Option<u64>,
    #[serde(default)]
    pub uncertainty_mm: f64,
    #[serde(default)]
    pub resolution_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScallopSummary {
    pub n_pairs: usize,
    pub n_within: usize,
    pub n_exceeded: usize,
    pub n_uncertain: usize,
    pub n_unsupported: usize,
    pub max_measured_mm: f64,
    pub mean_measured_mm: f64,
    pub theory_ref_mm: Option<f64>,
    pub tolerance_mm: f64,
    pub samples: Vec<ScallopSample>,
    pub ok: bool,
    pub messages: Vec<String>,
    #[serde(default)]
    pub n_tracks: usize,
    #[serde(default)]
    pub n_verified_pairs: usize,
    #[serde(default)]
    pub n_ambiguous_adjacency: usize,
    #[serde(default)]
    pub adaptive: Option<AdaptiveStats>,
}

/// Ball center from tip: C = tip + R · spindle (tip is south pole along −spindle).
pub fn ball_center_from_tip(tip: DVec3, spindle: DVec3, radius: f64) -> DVec3 {
    tip + spindle.normalize_or_zero() * radius
}

/// Measured leftover at surface point P relative to two ball centers.
fn measured_scallop_at(surface: DVec3, normal: DVec3, c_a: DVec3, c_b: DVec3, radius: f64) -> f64 {
    let n = normal.normalize_or_zero();
    let d_a = (surface - c_a).length() - radius;
    let d_b = (surface - c_b).length() - radius;
    let raw = d_a.min(d_b);
    let align_a = (surface - c_a).normalize_or_zero().dot(n).abs();
    let align_b = (surface - c_b).normalize_or_zero().dot(n).abs();
    if align_a.max(align_b) < 0.15 {
        return f64::NAN;
    }
    raw
}

fn measure_at_surface(
    surface: DVec3,
    normal: DVec3,
    track_a: &ToolTrack,
    track_b: &ToolTrack,
    spindle: DVec3,
    radius: f64,
) -> f64 {
    // Phase 14.17 — continuous center-path distance (not tip vertices alone).
    let (c_a, _) = min_dist_to_ball_center_path(track_a, surface, spindle, radius);
    let (c_b, _) = min_dist_to_ball_center_path(track_b, surface, spindle, radius);
    measured_scallop_at(surface, normal, c_a, c_b, radius)
}

struct ProbeCtx<'a> {
    brep: &'a Path,
    track_a: &'a ToolTrack,
    track_b: &'a ToolTrack,
    spindle: DVec3,
    radius: f64,
    tol: f64,
    params: AdaptiveParams,
}

fn project_one(brep: &Path, seed: DVec3, spindle: DVec3) -> Option<(DVec3, DVec3)> {
    match brep_project_along_axis(brep, &[seed], spindle) {
        Ok(hits) => hits.into_iter().next().and_then(|h| {
            if h.ok {
                Some((h.point, h.normal.normalize_or_zero()))
            } else {
                None
            }
        }),
        Err(_) => None,
    }
}

fn refine_interval(
    ctx: &ProbeCtx<'_>,
    seed_a: DVec3,
    seed_b: DVec3,
    depth: u32,
    stats: &mut AdaptiveStats,
    out: &mut Vec<ScallopSample>,
) {
    stats.n_intervals += 1;
    stats.max_depth_reached = stats.max_depth_reached.max(depth);

    let ha = project_one(ctx.brep, seed_a, ctx.spindle);
    let hb = project_one(ctx.brep, seed_b, ctx.spindle);
    let (Some((pa, na)), Some((pb, nb))) = (ha, hb) else {
        stats.n_projection_fails += 1;
        stats
            .aborts
            .push(AdaptiveAbort::ProjectionFailed.label().into());
        out.push(uncertain_sample(
            seed_a,
            ctx,
            f64::NAN,
            ScallopStatus::BoundaryUncertain,
        ));
        return;
    };

    let ma = measure_at_surface(pa, na, ctx.track_a, ctx.track_b, ctx.spindle, ctx.radius);
    let mb = measure_at_surface(pb, nb, ctx.track_a, ctx.track_b, ctx.spindle, ctx.radius);
    let spacing = (pa - pb).length();
    let nd = na.dot(nb);

    match needs_refine(spacing, nd, ma, mb, ctx.tol, depth, &ctx.params) {
        Some(AdaptiveAbort::ToleranceMet) | Some(AdaptiveAbort::MinInterval) => {
            push_measured(out, stats, ctx, pa, na, ma);
            push_measured(out, stats, ctx, pb, nb, mb);
        }
        Some(AdaptiveAbort::MaxDepthReached) => {
            stats.n_max_depth_aborts += 1;
            stats
                .aborts
                .push(AdaptiveAbort::MaxDepthReached.label().into());
            // Spec: max depth without proving tolerance → BoundaryUncertain (never Within).
            out.push(uncertain_sample(
                (pa + pb) * 0.5,
                ctx,
                ma.max(mb),
                ScallopStatus::BoundaryUncertain,
            ));
        }
        Some(other) => {
            stats.aborts.push(other.label().into());
            out.push(uncertain_sample(
                (pa + pb) * 0.5,
                ctx,
                f64::NAN,
                ScallopStatus::BoundaryUncertain,
            ));
        }
        None => {
            stats.n_refinements += 1;
            let mid_seed = (seed_a + seed_b) * 0.5;
            refine_interval(ctx, seed_a, mid_seed, depth + 1, stats, out);
            refine_interval(ctx, mid_seed, seed_b, depth + 1, stats, out);
        }
    }
}

fn uncertain_sample(
    seed: DVec3,
    ctx: &ProbeCtx<'_>,
    measured: f64,
    status: ScallopStatus,
) -> ScallopSample {
    ScallopSample {
        mid_world: seed,
        surface: seed,
        normal: ctx.spindle,
        spacing_mm: ctx
            .track_a
            .tips
            .first()
            .zip(ctx.track_b.tips.first())
            .map(|(a, b)| (*a - *b).length())
            .unwrap_or(0.0),
        measured_mm: measured,
        theory_mm: None,
        status,
        origin_a: ctx.track_a.origin,
        origin_b: ctx.track_b.origin,
        track_a: Some(ctx.track_a.id.0),
        track_b: Some(ctx.track_b.id.0),
        uncertainty_mm: ctx.tol,
        resolution_mm: ctx.params.min_interval_mm,
    }
}

fn push_measured(
    out: &mut Vec<ScallopSample>,
    stats: &mut AdaptiveStats,
    ctx: &ProbeCtx<'_>,
    surface: DVec3,
    normal: DVec3,
    measured: f64,
) {
    stats.n_samples += 1;
    let tip_a = nearest_tip_on_track(ctx.track_a, surface);
    let tip_b = nearest_tip_on_track(ctx.track_b, surface);
    let spacing = (tip_a - tip_b).length();
    let theory = theory_scallop_mm(ctx.radius, spacing);
    let status = if !measured.is_finite() {
        ScallopStatus::BoundaryUncertain
    } else if measured > ctx.tol + 1e-9 {
        ScallopStatus::ScallopExceeded
    } else {
        ScallopStatus::ScallopWithinTolerance
    };
    out.push(ScallopSample {
        mid_world: (tip_a + tip_b) * 0.5,
        surface,
        normal,
        spacing_mm: spacing,
        measured_mm: measured,
        theory_mm: theory,
        status,
        origin_a: ctx.track_a.origin,
        origin_b: ctx.track_b.origin,
        track_a: Some(ctx.track_a.id.0),
        track_b: Some(ctx.track_b.id.0),
        uncertainty_mm: if measured.is_finite() { 0.0 } else { ctx.tol },
        resolution_mm: stats.resolution_mm,
    });
}

/// Continuous scallop assessment (Phase 14.2). Non-Verified adjacency → no positive claim.
pub fn assess_scallop_continuous(
    brep: &Path,
    toolpath: &Toolpath,
    frame: &CutFrame,
    profile: RemovalProfile,
    radius: f64,
    stepover_nominal: f64,
    tolerance_mm: f64,
    max_segment_mm: f64,
    adaptive: AdaptiveParams,
) -> (ScallopSummary, TrackReconstruction, AdjacencyReport) {
    let mut messages = Vec::new();
    let theory = theory_scallop_mm(radius, stepover_nominal);
    let spindle = frame.z.normalize_or_zero();
    let tracks = reconstruct_tracks(toolpath, frame, radius, max_segment_mm);
    messages.extend(tracks.messages.iter().cloned());

    let empty_adj = AdjacencyReport {
        pairs: Vec::new(),
        n_verified: 0,
        n_possible: 0,
        n_ambiguous: 0,
        n_not: 0,
    };

    if matches!(profile, RemovalProfile::Unsupported) {
        return (
            ScallopSummary {
                n_pairs: 0,
                n_within: 0,
                n_exceeded: 0,
                n_uncertain: 0,
                n_unsupported: 1,
                max_measured_mm: 0.0,
                mean_measured_mm: 0.0,
                theory_ref_mm: theory,
                tolerance_mm,
                samples: Vec::new(),
                ok: false,
                messages: vec!["UnsupportedGeometry — kein Scallop-Nachweis".into()],
                n_tracks: tracks.tracks.len(),
                n_verified_pairs: 0,
                n_ambiguous_adjacency: 0,
                adaptive: None,
            },
            tracks,
            empty_adj,
        );
    }
    if matches!(profile, RemovalProfile::FlatEnd) {
        messages.push(
            "FlatEnd: Scallop-Kugelmodell nicht anwendbar — Limited / UnsupportedGeometry für Ball-Scallop"
                .into(),
        );
        return (
            ScallopSummary {
                n_pairs: 0,
                n_within: 0,
                n_exceeded: 0,
                n_uncertain: 0,
                n_unsupported: 1,
                max_measured_mm: 0.0,
                mean_measured_mm: 0.0,
                theory_ref_mm: None,
                tolerance_mm,
                samples: Vec::new(),
                ok: false,
                messages,
                n_tracks: tracks.tracks.len(),
                n_verified_pairs: 0,
                n_ambiguous_adjacency: 0,
                adaptive: None,
            },
            tracks,
            empty_adj,
        );
    }

    let adj = assess_adjacencies(brep, &tracks.tracks, spindle, radius, stepover_nominal);
    let res = base_sample_spacing(radius, stepover_nominal, &adaptive);
    let mut stats = AdaptiveStats::new(res);
    let mut samples = Vec::new();

    let by_id: std::collections::HashMap<TrackId, &ToolTrack> =
        tracks.tracks.iter().map(|t| (t.id, t)).collect();

    for pair in &adj.pairs {
        match pair.class {
            AdjacencyClass::VerifiedAdjacent => {
                let Some(ta) = by_id.get(&pair.track_a) else {
                    continue;
                };
                let Some(tb) = by_id.get(&pair.track_b) else {
                    continue;
                };
                // Seed chain along A; pair each with nearest on B via tip midpoints.
                let seeds_a = sample_track_tips(ta, res);
                if seeds_a.len() < 2 {
                    // Single seed: one probe, but cannot claim Within without interval proof.
                    if let Some(s) = seeds_a.first() {
                        let mid = (*s + nearest_tip_on_track(tb, *s)) * 0.5;
                        if let Some((surf, n)) = project_one(brep, mid, spindle) {
                            let m = measure_at_surface(surf, n, ta, tb, spindle, radius);
                            // Without adaptive interval, treat as uncertain unless clearly exceeded.
                            let status = if m.is_finite() && m > tolerance_mm + 1e-9 {
                                ScallopStatus::ScallopExceeded
                            } else {
                                ScallopStatus::BoundaryUncertain
                            };
                            samples.push(ScallopSample {
                                mid_world: mid,
                                surface: surf,
                                normal: n,
                                spacing_mm: pair.mean_surface_spacing_mm,
                                measured_mm: m,
                                theory_mm: theory_scallop_mm(radius, pair.mean_surface_spacing_mm),
                                status,
                                origin_a: ta.origin,
                                origin_b: tb.origin,
                                track_a: Some(ta.id.0),
                                track_b: Some(tb.id.0),
                                uncertainty_mm: tolerance_mm,
                                resolution_mm: res,
                            });
                        }
                    }
                    continue;
                }
                let ctx = ProbeCtx {
                    brep,
                    track_a: ta,
                    track_b: tb,
                    spindle,
                    radius,
                    tol: tolerance_mm,
                    params: adaptive,
                };
                for w in seeds_a.windows(2) {
                    let seed0 = (w[0] + nearest_tip_on_track(tb, w[0])) * 0.5;
                    let seed1 = (w[1] + nearest_tip_on_track(tb, w[1])) * 0.5;
                    refine_interval(&ctx, seed0, seed1, 0, &mut stats, &mut samples);
                }
            }
            AdjacencyClass::PossiblyAdjacent | AdjacencyClass::AmbiguousAdjacency => {
                // Spec: no positive scallop from unproven adjacency.
                samples.push(ScallopSample {
                    mid_world: DVec3::ZERO,
                    surface: DVec3::ZERO,
                    normal: spindle,
                    spacing_mm: pair.mean_surface_spacing_mm,
                    measured_mm: f64::NAN,
                    theory_mm: theory_scallop_mm(radius, pair.mean_surface_spacing_mm),
                    status: ScallopStatus::BoundaryUncertain,
                    origin_a: by_id
                        .get(&pair.track_a)
                        .map(|t| t.origin)
                        .unwrap_or(FinishStrategyOrigin::Parallel),
                    origin_b: by_id
                        .get(&pair.track_b)
                        .map(|t| t.origin)
                        .unwrap_or(FinishStrategyOrigin::Parallel),
                    track_a: Some(pair.track_a.0),
                    track_b: Some(pair.track_b.0),
                    uncertainty_mm: tolerance_mm,
                    resolution_mm: res,
                });
                messages.push(format!(
                    "Nachbarschaft {} — kein positiver Scallop-Nachweis",
                    pair.class.label()
                ));
            }
            AdjacencyClass::NotAdjacent => {}
        }
    }

    let mut n_within = 0usize;
    let mut n_exceeded = 0usize;
    let mut n_uncertain = 0usize;
    let mut n_unsupported = 0usize;
    let mut sum = 0.0;
    let mut n_meas = 0usize;
    let mut max_m = 0.0_f64;
    for s in &samples {
        match s.status {
            ScallopStatus::ScallopWithinTolerance => n_within += 1,
            ScallopStatus::ScallopExceeded => n_exceeded += 1,
            ScallopStatus::BoundaryUncertain => n_uncertain += 1,
            ScallopStatus::UnsupportedGeometry => n_unsupported += 1,
        }
        if s.measured_mm.is_finite() {
            sum += s.measured_mm.max(0.0);
            n_meas += 1;
            max_m = max_m.max(s.measured_mm);
        }
    }
    if samples.is_empty() {
        n_uncertain = 1;
        messages.push("keine verifizierten Scallop-Paare".into());
    }
    let ok = n_exceeded == 0
        && n_unsupported == 0
        && n_within > 0
        && n_uncertain <= n_within.max(1) / 2
        && adj.n_verified > 0;

    if n_exceeded > 0 {
        messages.push(format!(
            "{n_exceeded} ScallopExceeded (tol={tolerance_mm:.4} mm, max={max_m:.4})"
        ));
    }
    if stats.n_max_depth_aborts > 0 {
        messages.push(format!(
            "{} Intervalle MaxDepth → BoundaryUncertain",
            stats.n_max_depth_aborts
        ));
    }

    let summary = ScallopSummary {
        n_pairs: samples.len(),
        n_within,
        n_exceeded,
        n_uncertain,
        n_unsupported,
        max_measured_mm: max_m,
        mean_measured_mm: if n_meas > 0 { sum / n_meas as f64 } else { 0.0 },
        theory_ref_mm: theory,
        tolerance_mm,
        samples,
        ok,
        messages,
        n_tracks: tracks.tracks.len(),
        n_verified_pairs: adj.n_verified,
        n_ambiguous_adjacency: adj.n_ambiguous + adj.n_possible,
        adaptive: Some(stats),
    };
    (summary, tracks, adj)
}

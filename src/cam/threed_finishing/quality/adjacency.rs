//! Phase 14.2 — surface-local tool-track adjacency (not midpoint heuristics).

use super::tracks::{ToolTrack, TrackId, sample_track_tips};
use crate::cad::occt_cyl::brep_project_along_axis;
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AdjacencyClass {
    VerifiedAdjacent,
    PossiblyAdjacent,
    NotAdjacent,
    AmbiguousAdjacency,
}

impl AdjacencyClass {
    pub fn label(self) -> &'static str {
        match self {
            Self::VerifiedAdjacent => "VerifiedAdjacent",
            Self::PossiblyAdjacent => "PossiblyAdjacent",
            Self::NotAdjacent => "NotAdjacent",
            Self::AmbiguousAdjacency => "AmbiguousAdjacency",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TrackAdjacency {
    pub track_a: TrackId,
    pub track_b: TrackId,
    pub class: AdjacencyClass,
    pub mean_surface_spacing_mm: f64,
    pub n_support_samples: usize,
    pub mean_normal_dot: f64,
    pub messages: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AdjacencyReport {
    pub pairs: Vec<TrackAdjacency>,
    pub n_verified: usize,
    pub n_possible: usize,
    pub n_ambiguous: usize,
    pub n_not: usize,
}

fn project_tips(brep: &Path, tips: &[DVec3], spindle: DVec3) -> Vec<Option<(DVec3, DVec3)>> {
    if tips.is_empty() {
        return Vec::new();
    }
    match brep_project_along_axis(brep, tips, spindle) {
        Ok(hits) => hits
            .into_iter()
            .map(|h| {
                if h.ok {
                    Some((h.point, h.normal.normalize_or_zero()))
                } else {
                    None
                }
            })
            .collect(),
        Err(_) => tips.iter().map(|_| None).collect(),
    }
}

/// Classify adjacency of two tracks via B-Rep contact neighborhoods.
pub fn classify_pair(
    brep: &Path,
    a: &ToolTrack,
    b: &ToolTrack,
    spindle: DVec3,
    tool_radius: f64,
    stepover_nominal: f64,
) -> TrackAdjacency {
    let ds = (tool_radius * 0.75)
        .max(stepover_nominal.max(0.5) * 0.5)
        .max(0.5);
    let tips_a = sample_track_tips(a, ds);
    let tips_b = sample_track_tips(b, ds);
    let hits_a = project_tips(brep, &tips_a, spindle);
    let hits_b = project_tips(brep, &tips_b, spindle);

    let min_sp = if stepover_nominal > 1e-9 {
        (stepover_nominal * 0.2).max(tool_radius * 0.08)
    } else {
        tool_radius * 0.1
    };
    let max_sp = if stepover_nominal > 1e-9 {
        (stepover_nominal * 2.8).max(tool_radius * 0.9)
    } else {
        tool_radius * 2.5
    };

    let mut spacings = Vec::new();
    let mut dots = Vec::new();
    let mut opposite = 0usize;
    let mut support = 0usize;

    for ha in hits_a.iter().flatten() {
        let (pa, na) = *ha;
        if na.length_squared() < 1e-12 {
            continue;
        }
        // Nearest surface hit on B among B samples.
        let mut best: Option<(f64, DVec3, DVec3)> = None;
        for hb in hits_b.iter().flatten() {
            let (pb, nb) = *hb;
            let d = (pa - pb).length();
            if best.map(|(bd, ..)| d < bd).unwrap_or(true) {
                best = Some((d, pb, nb));
            }
        }
        let Some((d, _pb, nb)) = best else {
            continue;
        };
        if d < min_sp || d > max_sp {
            continue;
        }
        let nd = na.dot(nb);
        if nd < -0.25 {
            // Opposite sides / facing walls — must not pair.
            opposite += 1;
            continue;
        }
        // Spindle-facing consistency: both normals roughly same half-space vs spindle.
        let sa = na.dot(spindle);
        let sb = nb.dot(spindle);
        if sa * sb < 0.0 && sa.abs().min(sb.abs()) > 0.2 {
            opposite += 1;
            continue;
        }
        support += 1;
        spacings.push(d);
        dots.push(nd);
    }

    let mean_sp = if spacings.is_empty() {
        0.0
    } else {
        spacings.iter().sum::<f64>() / spacings.len() as f64
    };
    let mean_dot = if dots.is_empty() {
        0.0
    } else {
        dots.iter().sum::<f64>() / dots.len() as f64
    };

    let mut messages = Vec::new();
    let class = if support == 0 {
        if opposite > 0 {
            messages.push("Kontaktkandidaten auf gegenüberliegenden Seiten".into());
            AdjacencyClass::NotAdjacent
        } else {
            AdjacencyClass::NotAdjacent
        }
    } else if opposite > support {
        messages.push("Mehrdeutige / gegenläufige Kontaktseiten".into());
        AdjacencyClass::AmbiguousAdjacency
    } else if support >= 3 && mean_dot >= 0.55 && opposite == 0 {
        AdjacencyClass::VerifiedAdjacent
    } else if support >= 2 && mean_dot >= 0.35 {
        messages.push("Nachbarschaft nur schwach gestützt".into());
        AdjacencyClass::PossiblyAdjacent
    } else if support >= 1 {
        AdjacencyClass::AmbiguousAdjacency
    } else {
        AdjacencyClass::NotAdjacent
    };

    TrackAdjacency {
        track_a: a.id,
        track_b: b.id,
        class,
        mean_surface_spacing_mm: mean_sp,
        n_support_samples: support,
        mean_normal_dot: mean_dot,
        messages,
    }
}

/// Pair tracks that could be neighbors (same-ish strategy preferred; cross-strategy allowed for transition).
pub fn assess_adjacencies(
    brep: &Path,
    tracks: &[ToolTrack],
    spindle: DVec3,
    tool_radius: f64,
    stepover_nominal: f64,
) -> AdjacencyReport {
    let mut pairs = Vec::new();
    let mut n_verified = 0usize;
    let mut n_possible = 0usize;
    let mut n_ambiguous = 0usize;
    let mut n_not = 0usize;

    for i in 0..tracks.len() {
        for j in (i + 1)..tracks.len() {
            // Cheap reject: AABB of tips far apart.
            let (amin, amax) = tip_aabb(&tracks[i]);
            let (bmin, bmax) = tip_aabb(&tracks[j]);
            let sep = aabb_sep(amin, amax, bmin, bmax);
            let max_sp = if stepover_nominal > 1e-9 {
                (stepover_nominal * 3.5).max(tool_radius * 1.5)
            } else {
                tool_radius * 3.0
            };
            if sep > max_sp {
                n_not += 1;
                continue;
            }
            let adj = classify_pair(
                brep,
                &tracks[i],
                &tracks[j],
                spindle,
                tool_radius,
                stepover_nominal,
            );
            match adj.class {
                AdjacencyClass::VerifiedAdjacent => n_verified += 1,
                AdjacencyClass::PossiblyAdjacent => n_possible += 1,
                AdjacencyClass::AmbiguousAdjacency => n_ambiguous += 1,
                AdjacencyClass::NotAdjacent => n_not += 1,
            }
            if !matches!(adj.class, AdjacencyClass::NotAdjacent) {
                pairs.push(adj);
            }
        }
    }

    AdjacencyReport {
        pairs,
        n_verified,
        n_possible,
        n_ambiguous,
        n_not,
    }
}

fn tip_aabb(t: &ToolTrack) -> (DVec3, DVec3) {
    let mut min = t.tips[0];
    let mut max = t.tips[0];
    for p in &t.tips[1..] {
        min = min.min(*p);
        max = max.max(*p);
    }
    (min, max)
}

fn aabb_sep(amin: DVec3, amax: DVec3, bmin: DVec3, bmax: DVec3) -> f64 {
    let dx = (amin.x - bmax.x).max(bmin.x - amax.x).max(0.0);
    let dy = (amin.y - bmax.y).max(bmin.y - amax.y).max(0.0);
    let dz = (amin.z - bmax.z).max(bmin.z - amax.z).max(0.0);
    (dx * dx + dy * dy + dz * dz).sqrt()
}

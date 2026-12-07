//! Z-Level ↔ Parallel merge validation using geometric tracks (Phase 14.2).

use super::adjacency::{AdjacencyClass, assess_adjacencies};
use super::tracks::reconstruct_tracks;
use crate::cam::cut_frame::CutFrame;
use crate::cam::toolpath::{FinishStrategyOrigin, MotionType, Toolpath};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::path::Path;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TransitionValidation {
    pub n_zlevel_runs: usize,
    pub n_parallel_runs: usize,
    pub illegal_feed_bridges: usize,
    pub provenance_mismatch: usize,
    pub rapid_between_strategies: usize,
    pub overlap_near_pairs: usize,
    pub gap_suspect_pairs: usize,
    pub ok: bool,
    pub messages: Vec<String>,
    #[serde(default)]
    pub n_cross_verified: usize,
    #[serde(default)]
    pub max_transition_gap_mm: f64,
    #[serde(default)]
    pub local_scallop_uncertain: usize,
}

pub fn assess_transition_ex(
    tp: &Toolpath,
    brep: Option<&Path>,
    frame: Option<&CutFrame>,
    spindle: DVec3,
    tool_radius: f64,
    overlap_tol: f64,
    gap_tol: f64,
) -> TransitionValidation {
    let mut messages = Vec::new();
    let mut illegal = 0usize;
    let mut provenance_mismatch = 0usize;
    let mut rapid_between = 0usize;

    for w in tp.points.windows(2) {
        if w[0].motion == MotionType::Feed
            && w[1].motion == MotionType::Feed
            && (w[1].position - w[0].position).length() > gap_tol * 4.0
        {
            illegal += 1;
        }
    }

    if !tp.segment_origins.is_empty() {
        for (i, p) in tp.points.iter().enumerate() {
            if p.motion != MotionType::Feed {
                continue;
            }
            let covered = tp
                .segment_origins
                .iter()
                .any(|s| i >= s.start_index && i < s.end_index);
            if !covered {
                provenance_mismatch += 1;
            }
        }
        for w in tp.segment_origins.windows(2) {
            if w[0].origin == w[1].origin {
                continue;
            }
            let boundary = w[0].end_index.min(tp.points.len().saturating_sub(1));
            let has_rapid = (boundary.saturating_sub(2)..(boundary + 2).min(tp.points.len()))
                .any(|i| tp.points[i].motion == MotionType::Rapid);
            if has_rapid {
                rapid_between += 1;
            } else if boundary > 0 && boundary < tp.points.len() {
                if tp.points[boundary.saturating_sub(1)].motion == MotionType::Feed
                    && tp.points[boundary.min(tp.points.len() - 1)].motion == MotionType::Feed
                {
                    illegal += 1;
                    messages.push(
                        "Strategiewechsel ohne Rapid — unzulässige Feed-Verbindung verdächtig"
                            .into(),
                    );
                }
            }
        }
    } else {
        messages.push("segment_origins leer — Provenance nicht prüfbar".into());
        provenance_mismatch = 1;
    }

    let frame_owned;
    let frame_ref = match frame {
        Some(f) => f,
        None => {
            frame_owned = CutFrame::from_approach(DVec3::ZERO, spindle);
            &frame_owned
        }
    };
    let recon = reconstruct_tracks(tp, frame_ref, tool_radius, gap_tol.max(1.0));
    let n_z = recon
        .tracks
        .iter()
        .filter(|t| matches!(t.origin, FinishStrategyOrigin::ZLevel))
        .count();
    let n_p = recon
        .tracks
        .iter()
        .filter(|t| matches!(t.origin, FinishStrategyOrigin::Parallel))
        .count();

    let mut overlap_near = 0usize;
    let mut gap_suspect = 0usize;
    let mut n_cross_verified = 0usize;
    let mut max_gap = 0.0_f64;
    let mut local_uncertain = 0usize;

    if let Some(path) = brep {
        let adj = assess_adjacencies(path, &recon.tracks, spindle, tool_radius, gap_tol);
        for pair in &adj.pairs {
            let ta = recon.tracks.iter().find(|t| t.id == pair.track_a);
            let tb = recon.tracks.iter().find(|t| t.id == pair.track_b);
            let (Some(a), Some(b)) = (ta, tb) else {
                continue;
            };
            if a.origin == b.origin {
                continue;
            }
            match pair.class {
                AdjacencyClass::VerifiedAdjacent => {
                    n_cross_verified += 1;
                    if pair.mean_surface_spacing_mm < overlap_tol * 0.5 {
                        overlap_near += 1;
                    }
                }
                AdjacencyClass::PossiblyAdjacent | AdjacencyClass::AmbiguousAdjacency => {
                    local_uncertain += 1;
                    gap_suspect += 1;
                    max_gap = max_gap.max(pair.mean_surface_spacing_mm);
                }
                AdjacencyClass::NotAdjacent => {}
            }
        }
        if n_z > 0 && n_p > 0 && n_cross_verified == 0 {
            gap_suspect += 1;
            messages.push(
                "Kein verifiziertes Z-Level/Parallel-Oberflächenpaar — Rapid ersetzt keinen Abdeckungsnachweis"
                    .into(),
            );
        } else if n_cross_verified > 0 {
            messages.push(format!(
                "Übergang: {n_cross_verified} verifizierte Cross-Strategie-Nachbarschaften"
            ));
        }
    } else {
        // Fallback midpoint heuristic (14.1) when no B-Rep.
        let z_mids: Vec<DVec3> = recon
            .tracks
            .iter()
            .filter(|t| matches!(t.origin, FinishStrategyOrigin::ZLevel))
            .map(|t| t.tips[t.tips.len() / 2])
            .collect();
        let p_mids: Vec<DVec3> = recon
            .tracks
            .iter()
            .filter(|t| matches!(t.origin, FinishStrategyOrigin::Parallel))
            .map(|t| t.tips[t.tips.len() / 2])
            .collect();
        if !z_mids.is_empty() && !p_mids.is_empty() {
            for z in &z_mids {
                let mut best = f64::INFINITY;
                for p in &p_mids {
                    best = best.min((*z - *p).length());
                }
                max_gap = max_gap.max(best);
                if best < overlap_tol * 0.5 {
                    overlap_near += 1;
                } else if best > gap_tol * 3.0 && best < gap_tol * 12.0 {
                    gap_suspect += 1;
                }
            }
        }
    }

    if n_z > 0 && n_p == 0 {
        messages.push("nur Z-Level-Spuren — kein Parallel-Übergang zu prüfen".into());
    } else if n_p > 0 && n_z == 0 {
        messages.push("nur Parallel-Spuren — kein Z-Level-Übergang zu prüfen".into());
    }

    if illegal > 0 {
        messages.push(format!(
            "{illegal} unzulässige Feed-Weitsprünge/-Verbindungen"
        ));
    }
    if provenance_mismatch > 0 {
        messages.push(format!(
            "{provenance_mismatch} Feed-Punkte ohne segment_origins-Zuordnung"
        ));
    }

    let ok = illegal == 0 && provenance_mismatch == 0 && (n_z + n_p) > 0;

    TransitionValidation {
        n_zlevel_runs: n_z,
        n_parallel_runs: n_p,
        illegal_feed_bridges: illegal,
        provenance_mismatch,
        rapid_between_strategies: rapid_between,
        overlap_near_pairs: overlap_near,
        gap_suspect_pairs: gap_suspect,
        ok,
        messages,
        n_cross_verified,
        max_transition_gap_mm: max_gap,
        local_scallop_uncertain: local_uncertain,
    }
}

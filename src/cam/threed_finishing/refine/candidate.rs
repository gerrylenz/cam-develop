//! Local mid-track / densify candidates on B-Rep (Phase 14.3).

use super::limits::RefinementLimits;
use super::targets::{DeficitClass, RefineAction, RefinementTarget};
use crate::cad::occt_cyl::brep_project_along_axis;
use crate::cam::cut_frame::CutFrame;
use crate::cam::threed_finishing::quality::{
    ToolTrack, TrackId, nearest_tip_on_track, reconstruct_tracks, sample_track_tips,
};
use crate::cam::threed_finishing::zlevel::ball_tip_from_contact;
use crate::cam::toolpath::{FinishStrategyOrigin, Toolpath};
use glam::DVec3;
use std::collections::HashMap;
use std::path::Path;

#[derive(Debug, Clone)]
pub struct CandidatePass {
    pub tips: Vec<DVec3>,
    pub origin: FinishStrategyOrigin,
    pub local_stepover_mm: f64,
    pub reason: String,
    pub source_track_a: Option<u64>,
    pub source_track_b: Option<u64>,
    pub face_index: i32,
}

#[derive(Debug, Clone)]
pub struct CandidateBatch {
    pub passes: Vec<CandidatePass>,
    pub messages: Vec<String>,
}

fn local_step(base: f64, measured_h: f64, tol: f64, radius: f64, limits: &RefinementLimits) -> f64 {
    let mut s = base;
    if measured_h.is_finite() && measured_h > tol && tol > 1e-9 {
        // densify roughly proportional to excess scallop
        let factor = (measured_h / tol).clamp(1.0, limits.max_local_density_factor);
        s = base / factor;
    }
    s = s.max(limits.min_local_stepover);
    s = s.min(base);
    s = s.min(radius * 0.9);
    s.max(limits.min_local_stepover)
}

fn mid_track_between(
    brep: &Path,
    a: &ToolTrack,
    b: &ToolTrack,
    frame: &CutFrame,
    radius: f64,
    max_seg: f64,
) -> Option<Vec<DVec3>> {
    let spindle = frame.z.normalize_or_zero();
    let ds = max_seg.max(0.5);
    let sa = sample_track_tips(a, ds);
    let sb = sample_track_tips(b, ds);
    if sa.len() < 2 || sb.len() < 2 {
        return None;
    }
    let n = sa.len().min(sb.len()).max(2);
    let mut seeds = Vec::with_capacity(n);
    for i in 0..n {
        let ta = i as f64 / (n - 1) as f64;
        let ia = ((ta * (sa.len() - 1) as f64).round() as usize).min(sa.len() - 1);
        let ib = ((ta * (sb.len() - 1) as f64).round() as usize).min(sb.len() - 1);
        seeds.push((sa[ia] + sb[ib]) * 0.5);
    }
    let hits = brep_project_along_axis(brep, &seeds, spindle).ok()?;
    let mut tips: Vec<DVec3> = Vec::new();
    for h in &hits {
        if !h.ok {
            if tips.len() >= 2 {
                break; // keep first contiguous run
            }
            tips.clear();
            continue;
        }
        let nrm = h.normal.normalize_or_zero();
        // Spindle-facing only — no back-face fake coverage.
        if nrm.dot(spindle) < 0.05 {
            if tips.len() >= 2 {
                break;
            }
            tips.clear();
            continue;
        }
        let tip = ball_tip_from_contact(h.point, nrm, spindle, radius);
        if let Some(prev) = tips.last() {
            if (*prev - tip).length() > max_seg * 4.0 {
                if tips.len() >= 2 {
                    break;
                }
                tips.clear();
                continue;
            }
        }
        tips.push(tip);
    }
    if tips.len() >= 2 { Some(tips) } else { None }
}

fn tip_pass_through_point(
    brep: &Path,
    frame: &CutFrame,
    point: DVec3,
    normal: DVec3,
    radius: f64,
    along: DVec3,
    half_len: f64,
    max_seg: f64,
) -> Option<Vec<DVec3>> {
    let spindle = frame.z.normalize_or_zero();
    let mut along = along.normalize_or_zero();
    if along.length_squared() < 1e-12 {
        along = frame.x;
    }
    // Keep along in plane perpendicular to spindle.
    along = (along - spindle * along.dot(spindle)).normalize_or_zero();
    if along.length_squared() < 1e-12 {
        along = frame.x;
    }
    let n_seg = ((half_len * 2.0 / max_seg).ceil() as usize).max(2);
    let mut seeds = Vec::with_capacity(n_seg + 1);
    for i in 0..=n_seg {
        let t = -half_len + (half_len * 2.0) * (i as f64 / n_seg as f64);
        seeds.push(point + along * t + spindle * radius); // seed above surface
    }
    let hits = brep_project_along_axis(brep, &seeds, spindle).ok()?;
    let mut tips = Vec::new();
    for h in &hits {
        if !h.ok {
            continue;
        }
        let nrm = if h.normal.length_squared() > 1e-12 {
            h.normal.normalize_or_zero()
        } else {
            normal.normalize_or_zero()
        };
        if nrm.dot(spindle) < 0.05 {
            continue;
        }
        tips.push(ball_tip_from_contact(h.point, nrm, spindle, radius));
    }
    if tips.len() >= 2 { Some(tips) } else { None }
}

fn redundant(existing: &[ToolTrack], tips: &[DVec3], tol: f64) -> bool {
    if tips.len() < 2 {
        return true;
    }
    let mid = tips[tips.len() / 2];
    for t in existing {
        let near = nearest_tip_on_track(t, mid);
        if (near - mid).length() < tol {
            return true;
        }
    }
    false
}

/// Build candidate passes for refinable targets (deterministic order).
pub fn build_candidates(
    brep: &Path,
    toolpath: &Toolpath,
    frame: &CutFrame,
    targets: &[RefinementTarget],
    tool_radius: f64,
    base_stepover: f64,
    quality_tol: f64,
    max_seg: f64,
    limits: &RefinementLimits,
    keepouts: &[(DVec3, f64)],
) -> CandidateBatch {
    let mut messages = Vec::new();
    let recon = reconstruct_tracks(toolpath, frame, tool_radius, max_seg);
    let by_id: HashMap<TrackId, &ToolTrack> = recon.tracks.iter().map(|t| (t.id, t)).collect();
    let mut passes = Vec::new();
    let mut added = 0usize;

    for t in targets.iter().filter(|t| t.class.refinable()) {
        if added >= limits.max_added_tracks {
            messages.push(t!("finish3d.refine.max_tracks_skip").into());
            break;
        }
        if matches!(t.action, RefineAction::NonePossible) {
            continue;
        }
        // Keep-out: skip seeds inside keepouts.
        if keepouts
            .iter()
            .any(|(c, r)| (*c - t.position).length() <= *r)
        {
            messages.push(t!(
                "finish3d.refine.target_in_keepout",
                class = format!("{:?}", t.class.label())
            ));
            continue;
        }

        let step = t
            .suggested_stepover_mm
            .filter(|s| s.is_finite() && *s > 0.0)
            .map(|s| {
                s.max(limits.min_local_stepover)
                    .min(base_stepover)
                    .min(tool_radius * 0.9)
                    .max(limits.min_local_stepover)
            })
            .unwrap_or_else(|| {
                local_step(
                    base_stepover,
                    t.measured_error_mm,
                    quality_tol,
                    tool_radius,
                    limits,
                )
            });
        let origin = t.origin_hint.unwrap_or(FinishStrategyOrigin::Parallel);

        let tips = match t.class {
            DeficitClass::ExcessiveScallop | DeficitClass::InsufficientTrackDensity => {
                match (t.track_a, t.track_b) {
                    (Some(a), Some(b)) => {
                        let ta = by_id.get(&TrackId(a)).copied();
                        let tb = by_id.get(&TrackId(b)).copied();
                        match (ta, tb) {
                            (Some(a), Some(b)) => {
                                mid_track_between(brep, a, b, frame, tool_radius, max_seg)
                            }
                            _ => tip_pass_through_point(
                                brep,
                                frame,
                                t.position,
                                t.normal,
                                tool_radius,
                                t.refine_direction,
                                (base_stepover * 4.0).max(3.0),
                                max_seg,
                            ),
                        }
                    }
                    _ => tip_pass_through_point(
                        brep,
                        frame,
                        t.position,
                        t.normal,
                        tool_radius,
                        t.refine_direction,
                        (base_stepover * 4.0).max(3.0),
                        max_seg,
                    ),
                }
            }
            DeficitClass::CoverageGap | DeficitClass::ConcaveSurfaceDeficit => {
                tip_pass_through_point(
                    brep,
                    frame,
                    t.position,
                    t.normal,
                    tool_radius,
                    t.refine_direction,
                    (base_stepover * 3.0).max(2.0),
                    max_seg,
                )
            }
            DeficitClass::TransitionGap => {
                // Overlap: short parallel and short z-level-ish along refine dir.
                tip_pass_through_point(
                    brep,
                    frame,
                    if t.position.length_squared() < 1e-12 {
                        // use midpoint of first verified-ish tracks
                        recon
                            .tracks
                            .first()
                            .and_then(|tr| tr.tips.get(tr.tips.len() / 2).copied())
                            .unwrap_or(frame.origin)
                    } else {
                        t.position
                    },
                    t.normal,
                    tool_radius,
                    t.refine_direction,
                    (base_stepover * 5.0).max(4.0),
                    max_seg,
                )
            }
            _ => None,
        };

        let Some(tips) = tips else {
            messages.push(t!(
                "finish3d.refine.no_candidate_for",
                class = t.class.label(),
                pos = format!("{:?}", t.position)
            ));
            continue;
        };
        // Phase 14.12 — redundancy: mid + quarter samples vs existing tracks.
        let red_tol = step * 0.18;
        let redundant_pass = {
            let idxs = [
                tips.len() / 4,
                tips.len() / 2,
                (tips.len() * 3 / 4).min(tips.len().saturating_sub(1)),
            ];
            idxs.iter().any(|&i| {
                let tip = tips[i];
                recon
                    .tracks
                    .iter()
                    .any(|tr| (nearest_tip_on_track(tr, tip) - tip).length() < red_tol)
            }) || redundant(&recon.tracks, &tips, red_tol)
        };
        if redundant_pass {
            messages.push(t!(
                "finish3d.refine.redundant",
                tol = format!("{red_tol:.3}"),
                prio = format!("{:?}", t.plan_priority)
            ));
            continue;
        }
        // Phase 14.8 — Keep-out along the entire tip polyline (not only the seed).
        if tips.iter().any(|tip| {
            keepouts
                .iter()
                .any(|(c, r)| (*c - *tip).length() <= *r + tool_radius * 0.25)
        }) {
            messages.push(t!("finish3d.refine.cuts_keepout").into());
            continue;
        }
        // Face identity: refuse feeding across clearly different faces when known.
        if t.face_index >= 0 {
            // tips stay projected; face_index preserved for provenance
        }
        // Cap candidates per call (region budget enforced by caller via target slice).
        let origin = match t.action {
            RefineAction::InsertZLevelOverlap => FinishStrategyOrigin::ZLevel,
            RefineAction::InsertParallelOverlap => FinishStrategyOrigin::Parallel,
            _ => origin,
        };
        passes.push(CandidatePass {
            tips,
            origin,
            local_stepover_mm: step,
            reason: t.class.label().into(),
            source_track_a: t.track_a,
            source_track_b: t.track_b,
            face_index: t.face_index,
        });
        added += 1;
        if added >= limits.max_candidates_per_region.max(1) {
            break;
        }
    }

    CandidateBatch { passes, messages }
}

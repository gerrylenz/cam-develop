//! Parallel finishing via B-Rep surface projection (Phase 14.0 / 14.18 adaptive step).

use super::classify::{SlopeClassification, class_near, parallel_eligible};
use super::params::ThreeDFinishingParams;
use super::refine::{
    RefinementLimits, analyze_curvature_at, curvature_adaptive_stepover, summarize_region_curvature,
};
use super::zlevel::cutter_tip_from_contact;
use crate::cad::occt_cyl::brep_project_along_axis;
use crate::cam::cut_frame::CutFrame;
use glam::DVec3;
use std::path::Path;

/// Phase 14.18 — lateral step policy for Parallel passes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(not(test), allow(dead_code))]
pub enum ParallelStepMode {
    /// Global `effective_stepover` (baseline A).
    #[default]
    Fixed,
    /// Local step from B-Rep curvature at each line mid-seed (mode B).
    CurvatureLocal,
}

/// A ball's tip is lifted onto the dropped cutter above this [mm] (the
/// height map stands proud of steep faces by its cells).
const BALL_LIFT_TOL_MM: f64 = 0.3;

#[derive(Debug, Clone)]
pub struct ParallelPass {
    pub line_index: i32,
    pub contact: Vec<DVec3>,
    pub tip: Vec<DVec3>,
}

#[derive(Debug, Clone)]
pub struct ParallelResult {
    pub passes: Vec<ParallelPass>,
    pub notes: Vec<String>,
}

fn dir_basis(dir_local: DVec3) -> (DVec3, DVec3) {
    let d = DVec3::new(dir_local.x, dir_local.y, 0.0).normalize_or_zero();
    let d = if d.length_squared() < 1e-12 {
        DVec3::X
    } else {
        d
    };
    let perp = DVec3::new(-d.y, d.x, 0.0);
    (d, perp)
}

/// Parallel passes over shallow/transition regions.
///
/// Seeds lie on a plane above the stock in CutFrame; each seed is projected
/// onto the B-Rep (surface authority — not a HeightField plane).
pub fn generate_parallel(
    brep: &Path,
    frame: &CutFrame,
    classification: &SlopeClassification,
    params: &ThreeDFinishingParams,
    tool_radius: f64,
    xy_min: (f64, f64),
    xy_max: (f64, f64),
    z_seed_local: f64,
) -> ParallelResult {
    generate_parallel_ex(
        brep,
        frame,
        classification,
        params,
        tool_radius,
        xy_min,
        xy_max,
        z_seed_local,
        ParallelStepMode::Fixed,
        &RefinementLimits::default(),
        params.scallop_mm.unwrap_or(0.05),
    )
}

/// Phase 14.18 — Parallel with optional curvature-local stepover.
pub fn generate_parallel_ex(
    brep: &Path,
    frame: &CutFrame,
    classification: &SlopeClassification,
    params: &ThreeDFinishingParams,
    tool_radius: f64,
    xy_min: (f64, f64),
    xy_max: (f64, f64),
    z_seed_local: f64,
    step_mode: ParallelStepMode,
    limits: &RefinementLimits,
    quality_tol: f64,
) -> ParallelResult {
    let mut notes = Vec::new();
    let mut passes = Vec::new();
    let base_step = params.effective_stepover(params.scallop_radius(tool_radius)).max(0.05);
    let corner = params.corner(tool_radius);
    // Height map of the part for dropping the cutter: a non-ball cutter
    // stands on it; a ball's tip from its contact is lifted to it where
    // another face reaches into the ball (floor beside a fillet).
    let ball = corner >= tool_radius - 1e-9;
    let top_all = super::top_map::TopMap::from_brep(brep, frame);
    if !ball && top_all.is_none() {
        notes.push(t!("finish3d.parallel.no_top_map").into());
    }
    let (top, ball_top) = if ball { (None, top_all) } else { (top_all, None) };
    let (dir, perp) = dir_basis(params.parallel_dir_local);
    let spindle = frame.z;
    let near_r = (tool_radius * 2.0)
        .max(params.transition_overlap_mm * 2.0)
        .max(1.0);
    let chord = params.chord_tol_mm.max(1e-4);
    let max_seg = params.max_segment_mm.max(chord);

    // Bounding box in frame XY projected onto dir/perp.
    let corners = [
        DVec3::new(xy_min.0, xy_min.1, 0.0),
        DVec3::new(xy_max.0, xy_min.1, 0.0),
        DVec3::new(xy_min.0, xy_max.1, 0.0),
        DVec3::new(xy_max.0, xy_max.1, 0.0),
    ];
    let mut t_min = f64::INFINITY;
    let mut t_max = f64::NEG_INFINITY;
    let mut s_min = f64::INFINITY;
    let mut s_max = f64::NEG_INFINITY;
    for c in corners {
        let t = c.x * dir.x + c.y * dir.y;
        let s = c.x * perp.x + c.y * perp.y;
        t_min = t_min.min(t);
        t_max = t_max.max(t);
        s_min = s_min.min(s);
        s_max = s_max.max(s);
    }
    if !(t_max > t_min && s_max > s_min) {
        notes.push(t!("finish3d.parallel.empty_xy").into());
        return ParallelResult { passes, notes };
    }

    let mut line_i = 0i32;
    let mut s = s_min;
    let mut n_curv_queries = 0usize;
    let mut n_uncertain_steps = 0usize;
    const MAX_LINES: usize = 2_500;
    while s <= s_max + 1e-9 {
        if line_i as usize >= MAX_LINES {
            notes.push(format!(
                "ResourceLimitReached: Parallel lines ≥ {MAX_LINES} — abort densify"
            ));
            break;
        }
        // Seed points along the machining line.
        let n_seg = (((t_max - t_min) / max_seg).ceil() as usize).max(2);
        let mut seeds = Vec::with_capacity(n_seg + 1);
        for i in 0..=n_seg {
            let t = t_min + (t_max - t_min) * (i as f64 / n_seg as f64);
            let local = DVec3::new(dir.x * t + perp.x * s, dir.y * t + perp.y * s, z_seed_local);
            seeds.push(frame.world(local));
        }
        // Bull nose / flat end mill: tips by dropping the cutter at the seed
        // (the contact offset jumps where the normal's horizontal direction
        // turns, e.g. over a crest).
        let dropped = top.as_ref().map(|m| {
            seeds
                .iter()
                .map(|s| {
                    let l = frame.local(*s);
                    m.drop_cutter(l.x, l.y, tool_radius, corner).map(|z| frame.world(DVec3::new(l.x, l.y, z)))
                })
                .collect::<Vec<_>>()
        });
        match brep_project_along_axis(brep, &seeds, spindle) {
            Ok(hits) => {
                // Split into contiguous eligible runs — no feed bridge across gaps.
                let mut run_contact: Vec<DVec3> = Vec::new();
                let mut run_tip: Vec<DVec3> = Vec::new();
                let flush = |contact: &mut Vec<DVec3>,
                             tip: &mut Vec<DVec3>,
                             passes: &mut Vec<ParallelPass>,
                             line_i: i32| {
                    if contact.len() >= 2 {
                        passes.push(ParallelPass {
                            line_index: line_i,
                            contact: std::mem::take(contact),
                            tip: std::mem::take(tip),
                        });
                    } else {
                        contact.clear();
                        tip.clear();
                    }
                };
                for (hi, h) in hits.iter().enumerate() {
                    if !h.ok {
                        flush(&mut run_contact, &mut run_tip, &mut passes, line_i);
                        continue;
                    }
                    let c = class_near(classification, h.point, near_r);
                    if !parallel_eligible(c) {
                        flush(&mut run_contact, &mut run_tip, &mut passes, line_i);
                        continue;
                    }
                    // Chord check vs previous tip
                    if let Some(prev) = run_contact.last() {
                        let d = (*prev - h.point).length();
                        if d > max_seg * 3.0 {
                            flush(&mut run_contact, &mut run_tip, &mut passes, line_i);
                        } else if d > chord * 0.25 || run_contact.is_empty() {
                            // keep
                        } else {
                            continue; // too dense
                        }
                    }
                    let tip = match &dropped {
                        None => {
                            let t = cutter_tip_from_contact(h.point, h.normal, spindle, tool_radius, corner);
                            let l = frame.local(t);
                            match ball_top.as_ref().and_then(|m| m.drop_cutter(l.x, l.y, tool_radius, corner)) {
                                Some(z) if z > l.z + BALL_LIFT_TOL_MM => frame.world(DVec3::new(l.x, l.y, z)),
                                _ => t,
                            }
                        }
                        Some(d) => match d.get(hi).copied().flatten() {
                            Some(t) => t,
                            None => {
                                flush(&mut run_contact, &mut run_tip, &mut passes, line_i);
                                continue;
                            }
                        },
                    };
                    run_contact.push(h.point);
                    run_tip.push(tip);
                }
                flush(&mut run_contact, &mut run_tip, &mut passes, line_i);
            }
            Err(e) => notes.push(format!("Parallel line {line_i}: project {e:?}")),
        }

        // Next lateral position.
        let mut step = base_step;
        if matches!(step_mode, ParallelStepMode::CurvatureLocal) {
            // Probe mid-line seed for local curvature → densify step only.
            let t_mid = 0.5 * (t_min + t_max);
            let local = DVec3::new(
                dir.x * t_mid + perp.x * s,
                dir.y * t_mid + perp.y * s,
                z_seed_local,
            );
            let seed = frame.world(local);
            if let Ok(hits) = brep_project_along_axis(brep, &[seed], spindle) {
                if let Some(h) = hits.first().filter(|h| h.ok) {
                    n_curv_queries += 1;
                    let (samples, _) = analyze_curvature_at(brep, &[h.point]);
                    let summary = summarize_region_curvature(&samples);
                    let local_s = curvature_adaptive_stepover(
                        base_step,
                        quality_tol,
                        quality_tol,
                        tool_radius,
                        &summary,
                        limits,
                        true,
                    );
                    if summary.reliability
                        == crate::cam::threed_finishing::refine::CurvatureReliability::CurvatureUncertain
                        || samples.first().map(|s| !s.material_side.unambiguous()).unwrap_or(true)
                    {
                        n_uncertain_steps += 1;
                        // Fail-closed: never enlarge; prefer denser or base.
                        step = local_s.min(base_step);
                    } else {
                        step = local_s.clamp(limits.min_local_stepover, base_step);
                    }
                }
            }
        }

        line_i += 1;
        if s >= s_max - 1e-12 {
            break;
        }
        s = (s + step.max(limits.min_local_stepover)).min(s_max);
    }

    if matches!(step_mode, ParallelStepMode::CurvatureLocal) {
        notes.push(format!(
            "14.18 CurvatureLocal: curv_queries={n_curv_queries} uncertain_steps={n_uncertain_steps} base_step={base_step:.4}"
        ));
    }
    if passes.is_empty() {
        notes.push(t!("finish3d.parallel.no_projections").into());
    }
    ParallelResult { passes, notes }
}

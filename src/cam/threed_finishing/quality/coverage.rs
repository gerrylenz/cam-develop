//! Geometric surface coverage vs. tool reachability (Phase 14.1 + 14.2 adaptive).

use super::adaptive::{AdaptiveParams, base_sample_spacing};
use super::scallop::ball_center_from_tip;
use super::tracks::{ToolTrack, min_dist_to_ball_center_path, reconstruct_tracks};
use crate::cad::occt_cyl::brep_face_normal_samples;
use crate::cam::cut_frame::CutFrame;
use crate::cam::heightfield::RemovalProfile;
use crate::cam::toolpath::{FinishStrategyOrigin, MotionType, Toolpath};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CoverageClass {
    FullyCovered,
    MachinableUncovered,
    UnreachableByTool,
    UnreachableKeepout,
    Uncertain,
}

impl CoverageClass {}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CoverageSample {
    pub point: DVec3,
    pub normal: DVec3,
    pub class: CoverageClass,
    pub clearance_mm: Option<f64>,
    #[serde(default)]
    pub face_index: i32,
    #[serde(default)]
    pub strategy_hint: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FaceCoverageRow {
    pub face_index: i32,
    pub n_samples: usize,
    pub machinable_coverage_pct: f64,
    pub pct_unreachable: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CoverageSummary {
    pub n_samples: usize,
    pub pct_covered: f64,
    pub pct_uncovered: f64,
    pub pct_unreachable_tool: f64,
    pub pct_unreachable_keepout: f64,
    pub pct_uncertain: f64,
    /// Covered / (covered + uncovered) among machinable samples — Phase 14.1 definition.
    pub machinable_coverage_pct: f64,
    pub ok: bool,
    pub samples: Vec<CoverageSample>,
    pub messages: Vec<String>,
    #[serde(default)]
    pub resolution_mm: f64,
    #[serde(default)]
    pub min_gap_width_mm: f64,
    #[serde(default)]
    pub max_gap_area_proxy: f64,
    #[serde(default)]
    pub zlevel_machinable_pct: f64,
    #[serde(default)]
    pub parallel_machinable_pct: f64,
    #[serde(default)]
    pub transition_machinable_pct: f64,
    #[serde(default)]
    pub face_rows: Vec<FaceCoverageRow>,
    #[serde(default)]
    pub adaptive_sample_count: usize,
}

fn pct(n: usize, tot: usize) -> f64 {
    if tot == 0 {
        0.0
    } else {
        100.0 * n as f64 / tot as f64
    }
}

fn nearest_feed_tip(tips: &[DVec3], p: DVec3) -> Option<DVec3> {
    tips.iter()
        .min_by(|a, b| {
            (**a - p)
                .length_squared()
                .partial_cmp(&(**b - p).length_squared())
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .copied()
}

fn nearest_track<'a>(tracks: &'a [ToolTrack], p: DVec3) -> Option<&'a ToolTrack> {
    tracks.iter().min_by(|a, b| {
        let da = a
            .tips
            .iter()
            .map(|t| (*t - p).length_squared())
            .fold(f64::INFINITY, f64::min);
        let db = b
            .tips
            .iter()
            .map(|t| (*t - p).length_squared())
            .fold(f64::INFINITY, f64::min);
        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
    })
}

/// Envelope clearance for BallNose (Phase 14.17: prefer continuous center path).
fn ball_clearance(
    point: DVec3,
    tip: DVec3,
    spindle: DVec3,
    radius: f64,
    cover_tol: f64,
) -> (CoverageClass, Option<f64>) {
    let c = ball_center_from_tip(tip, spindle, radius);
    let d = (point - c).length() - radius;
    let tip_dist = (tip - point).length();
    if !d.is_finite() {
        (CoverageClass::Uncertain, None)
    } else if d <= cover_tol || tip_dist <= radius + cover_tol {
        (CoverageClass::FullyCovered, Some(d.min(tip_dist)))
    } else {
        (CoverageClass::MachinableUncovered, Some(d))
    }
}

fn ball_clearance_track(
    point: DVec3,
    track: &ToolTrack,
    spindle: DVec3,
    radius: f64,
    cover_tol: f64,
) -> (CoverageClass, Option<f64>) {
    let (_c, d_min) = min_dist_to_ball_center_path(track, point, spindle, radius);
    let residual = d_min - radius;
    if !residual.is_finite() {
        (CoverageClass::Uncertain, None)
    } else if residual <= cover_tol {
        (CoverageClass::FullyCovered, Some(residual))
    } else {
        (CoverageClass::MachinableUncovered, Some(residual))
    }
}

pub fn assess_coverage_ex(
    brep: &Path,
    toolpath: &Toolpath,
    frame: &CutFrame,
    profile: RemovalProfile,
    radius: f64,
    uv_frac: f64,
    cover_tol_mm: f64,
    keepout_points: &[(DVec3, f64)],
    max_segment_mm: f64,
    adaptive: AdaptiveParams,
) -> CoverageSummary {
    let mut messages = Vec::new();
    let spindle = frame.z.normalize_or_zero();
    let resolution = base_sample_spacing(radius, cover_tol_mm * 4.0, &adaptive);

    // Base UV grid — densify by requesting finer frac when adaptive asks.
    let frac = uv_frac
        .min(0.35)
        .max(0.05)
        .min((resolution / (radius.max(1.0) * 2.0)).clamp(0.05, 0.35));
    let raw = match brep_face_normal_samples(brep, frac) {
        Ok(s) => s,
        Err(e) => {
            return CoverageSummary {
                n_samples: 0,
                pct_covered: 0.0,
                pct_uncovered: 0.0,
                pct_unreachable_tool: 0.0,
                pct_unreachable_keepout: 0.0,
                pct_uncertain: 100.0,
                machinable_coverage_pct: 0.0,
                ok: false,
                samples: Vec::new(),
                messages: vec![t!("finish3d.quality.normal_samples_failed", e = format!("{e:?}"))],
                resolution_mm: resolution,
                min_gap_width_mm: 0.0,
                max_gap_area_proxy: 0.0,
                zlevel_machinable_pct: 0.0,
                parallel_machinable_pct: 0.0,
                transition_machinable_pct: 0.0,
                face_rows: Vec::new(),
                adaptive_sample_count: 0,
            };
        }
    };

    let recon = reconstruct_tracks(toolpath, frame, radius, max_segment_mm);
    let tips: Vec<DVec3> = toolpath
        .points
        .iter()
        .filter(|p| p.motion == MotionType::Feed)
        .map(|p| p.position)
        .collect();

    let mut samples = Vec::with_capacity(raw.len());
    let mut n_cov = 0usize;
    let mut n_uncov = 0usize;
    let mut n_tool = 0usize;
    let mut n_ko = 0usize;
    let mut n_unc = 0usize;

    let mut z_cov = 0usize;
    let mut z_uncov = 0usize;
    let mut p_cov = 0usize;
    let mut p_uncov = 0usize;
    let mut tr_cov = 0usize;
    let mut tr_uncov = 0usize;

    let mut face_acc: HashMap<i32, (usize, usize, usize)> = HashMap::new(); // cov, uncov, unreach
    let mut gap_widths = Vec::new();

    for s in &raw {
        let n = s.normal.normalize_or_zero();
        let face = s.face_index;
        if n.length_squared() < 1e-12 {
            samples.push(CoverageSample {
                point: s.point,
                normal: n,
                class: CoverageClass::Uncertain,
                clearance_mm: None,
                face_index: face,
                strategy_hint: None,
            });
            n_unc += 1;
            continue;
        }
        if keepout_points
            .iter()
            .any(|(c, r)| (*c - s.point).length() <= *r)
        {
            samples.push(CoverageSample {
                point: s.point,
                normal: n,
                class: CoverageClass::UnreachableKeepout,
                clearance_mm: None,
                face_index: face,
                strategy_hint: None,
            });
            n_ko += 1;
            continue;
        }
        // Spindle-far / back-face: not in machinable denominator.
        if n.dot(spindle) < 0.05 {
            samples.push(CoverageSample {
                point: s.point,
                normal: n,
                class: CoverageClass::UnreachableByTool,
                clearance_mm: None,
                face_index: face,
                strategy_hint: None,
            });
            n_tool += 1;
            let e = face_acc.entry(face).or_insert((0, 0, 0));
            e.2 += 1;
            continue;
        }

        if tips.is_empty() {
            samples.push(CoverageSample {
                point: s.point,
                normal: n,
                class: CoverageClass::MachinableUncovered,
                clearance_mm: None,
                face_index: face,
                strategy_hint: None,
            });
            n_uncov += 1;
            let e = face_acc.entry(face).or_insert((0, 0, 0));
            e.1 += 1;
            continue;
        }

        let track = nearest_track(&recon.tracks, s.point);
        let tip = track
            .map(|t| super::tracks::nearest_tip_on_track(t, s.point))
            .or_else(|| nearest_feed_tip(&tips, s.point))
            .unwrap();

        let hint = track.map(|t| t.origin.label().to_string());
        let (class, clearance) = match profile {
            RemovalProfile::BallNose => {
                if let Some(t) = track {
                    ball_clearance_track(s.point, t, spindle, radius, cover_tol_mm)
                } else {
                    ball_clearance(s.point, tip, spindle, radius, cover_tol_mm)
                }
            }
            RemovalProfile::FlatEnd => {
                let align = n.dot(spindle).abs();
                if align < 0.92 {
                    (CoverageClass::UnreachableByTool, None)
                } else {
                    let along = (s.point - tip).dot(spindle).abs();
                    let lat = ((s.point - tip) - spindle * (s.point - tip).dot(spindle)).length();
                    if lat <= radius + cover_tol_mm && along <= cover_tol_mm * 2.0 {
                        (CoverageClass::FullyCovered, Some(along))
                    } else {
                        (CoverageClass::MachinableUncovered, Some(along))
                    }
                }
            }
            RemovalProfile::Cone { .. } | RemovalProfile::Centre { .. } | RemovalProfile::Unsupported | RemovalProfile::Torus { .. } => (CoverageClass::Uncertain, None),
        };

        if matches!(class, CoverageClass::MachinableUncovered) {
            if let Some(c) = clearance {
                gap_widths.push(c.max(0.0));
            }
        }

        match class {
            CoverageClass::FullyCovered => {
                n_cov += 1;
                let e = face_acc.entry(face).or_insert((0, 0, 0));
                e.0 += 1;
            }
            CoverageClass::MachinableUncovered => {
                n_uncov += 1;
                let e = face_acc.entry(face).or_insert((0, 0, 0));
                e.1 += 1;
            }
            CoverageClass::UnreachableByTool => {
                n_tool += 1;
                let e = face_acc.entry(face).or_insert((0, 0, 0));
                e.2 += 1;
            }
            CoverageClass::UnreachableKeepout => n_ko += 1,
            CoverageClass::Uncertain => n_unc += 1,
        }

        match track.map(|t| t.origin) {
            Some(FinishStrategyOrigin::ZLevel) => match class {
                CoverageClass::FullyCovered => z_cov += 1,
                CoverageClass::MachinableUncovered => z_uncov += 1,
                _ => {}
            },
            Some(FinishStrategyOrigin::Parallel) => match class {
                CoverageClass::FullyCovered => p_cov += 1,
                CoverageClass::MachinableUncovered => p_uncov += 1,
                _ => {}
            },
            None => match class {
                CoverageClass::FullyCovered => tr_cov += 1,
                CoverageClass::MachinableUncovered => tr_uncov += 1,
                _ => {}
            },
        }

        samples.push(CoverageSample {
            point: s.point,
            normal: n,
            class,
            clearance_mm: clearance,
            face_index: face,
            strategy_hint: hint,
        });
    }

    // Adaptive densification: for uncovered samples near covered neighbors, add midpoints
    // (proxy for recursive surface refine without second UV pass).
    let mut extra = Vec::new();
    let uncovered: Vec<_> = samples
        .iter()
        .filter(|s| matches!(s.class, CoverageClass::MachinableUncovered))
        .cloned()
        .collect();
    let covered: Vec<_> = samples
        .iter()
        .filter(|s| matches!(s.class, CoverageClass::FullyCovered))
        .cloned()
        .collect();
    for u in uncovered.iter().take(64) {
        if let Some(c) = covered.iter().min_by(|a, b| {
            (a.point - u.point)
                .length_squared()
                .partial_cmp(&(b.point - u.point).length_squared())
                .unwrap_or(std::cmp::Ordering::Equal)
        }) {
            let d = (c.point - u.point).length();
            if d > resolution && d < radius * 6.0 {
                let mid = (c.point + u.point) * 0.5;
                let nmid = (c.normal + u.normal).normalize_or_zero();
                if nmid.dot(spindle) < 0.05 {
                    continue;
                }
                let tip = nearest_feed_tip(&tips, mid).unwrap_or(mid);
                let (class, clearance) = match profile {
                    RemovalProfile::BallNose => {
                        ball_clearance(mid, tip, spindle, radius, cover_tol_mm)
                    }
                    _ => continue,
                };
                match class {
                    CoverageClass::FullyCovered => n_cov += 1,
                    CoverageClass::MachinableUncovered => {
                        n_uncov += 1;
                        if let Some(cl) = clearance {
                            gap_widths.push(cl.max(0.0));
                        }
                    }
                    CoverageClass::Uncertain => n_unc += 1,
                    _ => {}
                }
                extra.push(CoverageSample {
                    point: mid,
                    normal: nmid,
                    class,
                    clearance_mm: clearance,
                    face_index: u.face_index,
                    strategy_hint: u.strategy_hint.clone(),
                });
            }
        }
    }
    let adaptive_sample_count = extra.len();
    samples.extend(extra);

    let tot = samples.len();
    let mach = n_cov + n_uncov;
    let mach_pct = if mach > 0 {
        100.0 * n_cov as f64 / mach as f64
    } else {
        0.0
    };
    let z_mach = z_cov + z_uncov;
    let p_mach = p_cov + p_uncov;
    let tr_mach = tr_cov + tr_uncov;

    let min_gap = gap_widths.iter().cloned().fold(f64::INFINITY, f64::min);
    let min_gap = if min_gap.is_finite() { min_gap } else { 0.0 };
    let max_gap_area = gap_widths
        .iter()
        .map(|w| w * w) // proxy area ~ width²
        .fold(0.0_f64, f64::max);

    let mut face_rows: Vec<FaceCoverageRow> = face_acc
        .into_iter()
        .map(|(face_index, (c, u, r))| {
            let m = c + u;
            FaceCoverageRow {
                face_index,
                n_samples: c + u + r,
                machinable_coverage_pct: if m > 0 {
                    100.0 * c as f64 / m as f64
                } else {
                    0.0
                },
                pct_unreachable: pct(r, c + u + r),
            }
        })
        .collect();
    face_rows.sort_by_key(|r| r.face_index);

    let ok = n_unc <= tot / 5
        && mach > 0
        && mach_pct >= 40.0
        && !matches!(profile, RemovalProfile::Unsupported | RemovalProfile::Torus { .. });

    if n_uncov > 0 {
        messages.push(t!(
            "finish3d.quality.uncovered",
            n = n_uncov,
            pct = format!("{:.1}", pct(n_uncov, mach.max(1)))
        ));
    }
    if n_tool > 0 {
        messages.push(t!("finish3d.quality.tool_unreachable", n = n_tool));
    }

    CoverageSummary {
        n_samples: tot,
        pct_covered: pct(n_cov, tot),
        pct_uncovered: pct(n_uncov, tot),
        pct_unreachable_tool: pct(n_tool, tot),
        pct_unreachable_keepout: pct(n_ko, tot),
        pct_uncertain: pct(n_unc, tot),
        machinable_coverage_pct: mach_pct,
        ok,
        samples,
        messages,
        resolution_mm: resolution,
        min_gap_width_mm: min_gap,
        max_gap_area_proxy: max_gap_area,
        zlevel_machinable_pct: if z_mach > 0 {
            100.0 * z_cov as f64 / z_mach as f64
        } else {
            0.0
        },
        parallel_machinable_pct: if p_mach > 0 {
            100.0 * p_cov as f64 / p_mach as f64
        } else {
            0.0
        },
        transition_machinable_pct: if tr_mach > 0 {
            100.0 * tr_cov as f64 / tr_mach as f64
        } else {
            0.0
        },
        face_rows,
        adaptive_sample_count,
    }
}

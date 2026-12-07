//! Z-Level finishing on B-Rep plane sections (Phase 14.0).

use super::classify::{SlopeClassification, class_near, zlevel_eligible};
use super::params::ThreeDFinishingParams;
use crate::cad::occt_cyl::brep_plane_section;
use crate::cam::cut_frame::CutFrame;
use glam::DVec3;
use std::path::Path;

/// One Z-Level contour polyline in world coordinates (contact points).
#[derive(Debug, Clone)]
pub struct ZLevelPass {
    pub z_local: f64,
    pub closed: bool,
    pub contact: Vec<DVec3>,
    pub tip: Vec<DVec3>,
}

#[derive(Debug, Clone)]
pub struct ZLevelResult {
    pub passes: Vec<ZLevelPass>,
    pub rejected_empty_levels: usize,
    pub notes: Vec<String>,
}

/// BallNose tip from surface contact: tip = P + R·n̂_tool − R·ŝ
/// with n̂_tool oriented toward the spindle (out of material when possible).
pub fn ball_tip_from_contact(contact: DVec3, normal: DVec3, spindle: DVec3, radius: f64) -> DVec3 {
    let s = spindle.normalize_or_zero();
    let mut n = normal.normalize_or_zero();
    if n.length_squared() < 1e-12 {
        n = s;
    }
    // Orient normal toward tool approach (same half-space as spindle).
    if n.dot(s) < 0.0 {
        n = -n;
    }
    let center = contact + n * radius;
    center - s * radius
}

fn estimate_normal(classification: &SlopeClassification, p: DVec3, spindle: DVec3) -> DVec3 {
    let mut best_n = spindle;
    let mut best_d2 = f64::INFINITY;
    for s in &classification.samples {
        let d2 = (s.point - p).length_squared();
        if d2 < best_d2 {
            best_d2 = d2;
            best_n = s.normal;
        }
    }
    best_n
}

fn polyline_closed(pts: &[DVec3], tol: f64) -> bool {
    pts.len() >= 3 && (pts[0] - pts[pts.len() - 1]).length() <= tol
}

fn filter_and_resample(
    pts: &[DVec3],
    classification: &SlopeClassification,
    chord: f64,
    max_seg: f64,
    near_r: f64,
) -> Vec<DVec3> {
    if pts.len() < 2 {
        return Vec::new();
    }
    let mut kept = Vec::new();
    for p in pts {
        let c = class_near(classification, *p, near_r);
        if zlevel_eligible(c) {
            kept.push(*p);
        } else if !kept.is_empty() {
            // Break at ineligible gaps — do not bridge.
            break;
        }
    }
    if kept.len() < 2 {
        return Vec::new();
    }
    // Chord / max-segment densify
    let mut out = vec![kept[0]];
    for w in kept.windows(2) {
        let a = w[0];
        let b = w[1];
        let len = (b - a).length();
        let n = ((len / max_seg.max(chord)).ceil() as usize).max(1);
        for i in 1..=n {
            let t = i as f64 / n as f64;
            out.push(a + (b - a) * t);
        }
    }
    out
}

/// Generate Z-Level passes for steep/transition regions.
pub fn generate_zlevel(
    brep: &Path,
    frame: &CutFrame,
    classification: &SlopeClassification,
    params: &ThreeDFinishingParams,
    tool_radius: f64,
    z_min_local: f64,
    z_max_local: f64,
) -> ZLevelResult {
    let mut notes = Vec::new();
    let mut passes = Vec::new();
    let mut rejected = 0usize;
    let spindle = frame.z;
    let step = params.z_step_mm.max(0.05);
    let chord = params.chord_tol_mm.max(1e-4);
    let near_r = (tool_radius * 2.0)
        .max(params.transition_overlap_mm * 2.0)
        .max(1.0);

    if z_max_local < z_min_local + 1e-9 {
        notes.push("Z-Level: leerer Z-Bereich".into());
        return ZLevelResult {
            passes,
            rejected_empty_levels: 0,
            notes,
        };
    }

    let mut z = z_max_local;
    loop {
        let origin = frame.world(DVec3::new(0.0, 0.0, z));
        match brep_plane_section(brep, origin, spindle, chord) {
            Ok(polys) => {
                let mut any = false;
                for poly in polys {
                    let contact = filter_and_resample(
                        &poly.points,
                        classification,
                        chord,
                        params.max_segment_mm,
                        near_r,
                    );
                    if contact.len() < 2 {
                        continue;
                    }
                    let tip: Vec<DVec3> = contact
                        .iter()
                        .map(|p| {
                            let n = estimate_normal(classification, *p, spindle);
                            ball_tip_from_contact(*p, n, spindle, tool_radius)
                        })
                        .collect();
                    let closed = polyline_closed(&contact, chord * 2.0);
                    passes.push(ZLevelPass {
                        z_local: z,
                        closed,
                        contact,
                        tip,
                    });
                    any = true;
                }
                if !any {
                    rejected += 1;
                }
            }
            Err(e) => {
                notes.push(format!("Z-Level z={z:.3}: Section {e:?}"));
                rejected += 1;
            }
        }
        if z <= z_min_local + 1e-9 {
            break;
        }
        z = (z - step).max(z_min_local);
    }

    if passes.is_empty() {
        notes.push("Z-Level: keine belastbaren Schnittkurven".into());
    }
    ZLevelResult {
        passes,
        rejected_empty_levels: rejected,
        notes,
    }
}

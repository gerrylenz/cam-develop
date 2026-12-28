//! 3D finishing limited to some faces of the part (accepted 2026-12-08):
//! a free-form feature is finished, not the whole part. The passes are
//! generated on the whole B-Rep (so the tool keeps to every face) and then
//! cut to the stretches whose contact point lies on the feature's faces —
//! plus a small overlap at their border, so the seam to the neighbouring
//! faces is finished as well.
//!
//! Which face a contact point lies on: the nearest of dense surface samples
//! inside the trimmed faces (`brep_face_jacobian_samples`), each knowing its
//! face. A point belongs to the region when its nearest region sample is at
//! most `overlap` farther than its nearest other sample; near a border the
//! face it projects onto decides.

use crate::cad::occt_cyl::{brep_curvature_at_points, brep_face_jacobian_samples};
use glam::DVec3;
use std::collections::HashMap;
use std::path::Path;

/// Samples per face edge: UV fraction of the trimmed sampling.
const UV_FRAC: f64 = 0.04;
/// Grid cell of the nearest-sample search [mm].
const CELL_MM: f64 = 2.0;
/// Search no farther than this many cells.
const MAX_RING: i32 = 15;
/// Nearest samples of both kinds this close: the exact face decides [mm].
const EXACT_BAND_MM: f64 = 3.0;

pub struct RegionFilter {
    cells: HashMap<(i32, i32, i32), Vec<(DVec3, bool)>>,
    brep: std::path::PathBuf,
    faces: Vec<i32>,
    /// Bounds of the region's samples.
    pub min: DVec3,
    pub max: DVec3,
}

fn cell(p: DVec3) -> (i32, i32, i32) {
    ((p.x / CELL_MM).floor() as i32, (p.y / CELL_MM).floor() as i32, (p.z / CELL_MM).floor() as i32)
}

/// The surface samples of a body, the last ones kept by its content (every
/// 3D finishing on the part asks for them).
fn samples_of(brep: &Path) -> Option<std::sync::Arc<crate::cad::occt_cyl::BrepJacSampleSet>> {
    type Kept = (blake3::Hash, std::sync::Arc<crate::cad::occt_cyl::BrepJacSampleSet>);
    static LAST: std::sync::Mutex<Option<Kept>> = std::sync::Mutex::new(None);
    let key = blake3::hash(&std::fs::read(brep).ok()?);
    if let Some(set) = LAST.lock().ok().and_then(|l| l.as_ref().filter(|k| k.0 == key).map(|k| k.1.clone())) {
        return Some(set);
    }
    let set = std::sync::Arc::new(brep_face_jacobian_samples(brep, UV_FRAC).ok()?);
    if let Ok(mut l) = LAST.lock() {
        *l = Some((key, set.clone()));
    }
    Some(set)
}

impl RegionFilter {
    /// `None`: no samples on the given faces.
    pub fn from_brep(brep: &Path, faces: &[i32]) -> Option<Self> {
        let set = samples_of(brep)?;
        let mut cells: HashMap<(i32, i32, i32), Vec<(DVec3, bool)>> = HashMap::new();
        let (mut min, mut max) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
        let mut any = false;
        for s in set.samples.iter().filter(|s| s.flags & 1 != 0 && s.point.is_finite()) {
            let inside = faces.contains(&s.face_index);
            if inside {
                min = min.min(s.point);
                max = max.max(s.point);
                any = true;
            }
            cells.entry(cell(s.point)).or_default().push((s.point, inside));
        }
        let r = Self { cells, min, max, brep: brep.to_path_buf(), faces: faces.to_vec() };
        any.then_some(r)
    }

    /// Nearest region / other sample distances (`INFINITY`: none nearby).
    fn nearest(&self, p: DVec3) -> (f64, f64) {
        let c = cell(p);
        let (mut d_in, mut d_out) = (f64::INFINITY, f64::INFINITY);
        for r in 0..=MAX_RING {
            // Every sample outside the rings searched so far is at least
            // (r − 1) cells away.
            let reach = (r - 1).max(0) as f64 * CELL_MM;
            if d_in.is_finite() && d_out.is_finite() && reach > d_in.max(d_out) {
                break;
            }
            if d_in.is_finite() && reach > d_in && !d_out.is_finite() && r > 4 {
                break;
            }
            for dx in -r..=r {
                for dy in -r..=r {
                    for dz in -r..=r {
                        if dx.abs().max(dy.abs()).max(dz.abs()) != r {
                            continue;
                        }
                        let Some(list) = self.cells.get(&(c.0 + dx, c.1 + dy, c.2 + dz)) else { continue };
                        for (q, inside) in list {
                            let d = (*q - p).length();
                            if *inside {
                                d_in = d_in.min(d);
                            } else {
                                d_out = d_out.min(d);
                            }
                        }
                    }
                }
            }
        }
        (d_in, d_out)
    }

    /// Per surface point: it lies on the region (or within `overlap` of
    /// it). The samples decide where one kind is clearly nearer; near a
    /// border (both within [`EXACT_BAND_MM`] of each other) the face the
    /// point projects onto decides — the samples of a large plane lie
    /// millimetres apart, its points beside the region would count to it.
    pub fn contains_all(&self, pts: &[DVec3], overlap: f64) -> Vec<bool> {
        let near: Vec<(f64, f64)> = pts.iter().map(|p| self.nearest(*p)).collect();
        let mut keep: Vec<bool> = near.iter().map(|(i, o)| i.is_finite() && *i <= *o + overlap).collect();
        let unsure: Vec<usize> = (0..pts.len())
            .filter(|&k| keep[k] && near[k].0 > overlap && near[k].1 < near[k].0 + EXACT_BAND_MM)
            .collect();
        if unsure.is_empty() {
            return keep;
        }
        let seeds: Vec<DVec3> = unsure.iter().map(|&k| pts[k]).collect();
        if let Ok(exact) = brep_curvature_at_points(&self.brep, &seeds) {
            for (j, &k) in unsure.iter().enumerate() {
                if let Some(e) = exact.get(j).filter(|e| e.ok && e.face_index >= 0) {
                    keep[k] = self.faces.contains(&e.face_index);
                }
            }
        }
        keep
    }

    /// Cut a pass (contact and tip points, same length) to the stretches on
    /// the region; each stretch has at least two points. A closed pass kept
    /// whole stays closed (`true` in the result).
    pub fn split(&self, contact: &[DVec3], tip: &[DVec3], closed: bool, overlap: f64) -> Vec<(Vec<DVec3>, Vec<DVec3>, bool)> {
        let n = contact.len().min(tip.len());
        let keep = self.contains_all(&contact[..n], overlap);
        if keep.iter().all(|k| *k) {
            return vec![(contact[..n].to_vec(), tip[..n].to_vec(), closed)];
        }
        // A closed loop starts after a dropped point, so a stretch over the
        // loop's start stays one.
        let start = if closed { keep.iter().position(|k| !*k).map_or(0, |i| i + 1) } else { 0 };
        let mut out = Vec::new();
        let (mut c, mut t) = (Vec::new(), Vec::new());
        for k in 0..n {
            let i = (start + k) % n;
            if keep[i] {
                c.push(contact[i]);
                t.push(tip[i]);
            } else if !c.is_empty() {
                if c.len() >= 2 {
                    out.push((std::mem::take(&mut c), std::mem::take(&mut t), false));
                }
                c.clear();
                t.clear();
            }
        }
        if c.len() >= 2 {
            out.push((c, t, false));
        }
        out
    }
}

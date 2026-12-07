//! RestVolume3D cross-check — local copy only, never mutates session Occupancy.

use crate::cam::heightfield::RemovalProfile;
use crate::cam::rest_volume3d::RestVolume3D;
use crate::cam::stock::StockBox;
use crate::cam::toolpath::{MotionType, Toolpath};
use glam::DVec3;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RestCrossCheck {
    pub virgin_mm3: f64,
    pub remaining_mm3: f64,
    pub removed_mm3: f64,
    pub rapid_removed_mm3: f64,
    pub expected_scallop_cells: usize,
    pub unintended_cells: usize,
    pub unreachable_cells: usize,
    pub uncertain_cells: usize,
    pub gouge_suspect_cells: usize,
    pub ok: bool,
    pub messages: Vec<String>,
    pub kinds_note: Vec<String>,
    /// Occupancy cell size used for this local cross-check.
    #[serde(default)]
    pub cell_mm: f64,
    /// True when cell size cannot resolve the expected scallop / ridge error.
    #[serde(default)]
    pub resolution_insufficient: bool,
}

/// Apply finishing path on a **fresh** RestVolume3D from stock (not session Occupancy).
pub fn assess_rest_crosscheck(
    stock: &StockBox,
    toolpath: &Toolpath,
    spindle: DVec3,
    profile: RemovalProfile,
    radius: f64,
    flute_len: f64,
    cell_mm: f64,
    expected_scallop_mm: f64,
) -> RestCrossCheck {
    let mut messages = Vec::new();
    let mut kinds_note = Vec::new();
    let cell = cell_mm.max(0.5);
    // Phase 14.2: cell cannot claim geometric exactness if coarser than the error of interest.
    let resolution_insufficient = cell > expected_scallop_mm.max(0.02) * 1.5;
    if resolution_insufficient {
        messages.push(format!(
            "Occupancy-Zelle {cell:.3} mm > relevantem Scallop-Fehler {:.3} mm — Zellen nicht geometrisch exakt",
            expected_scallop_mm.max(0.02)
        ));
    }
    let mut vol = RestVolume3D::from_stock_ex(stock, cell, 96);
    let virgin = vol.virgin_volume_mm3();

    // Rapid-only probe on a separate volume.
    let mut rapid_only = toolpath.clone();
    for p in &mut rapid_only.points {
        p.motion = MotionType::Rapid;
    }
    let mut vol_rapid = RestVolume3D::from_stock_ex(stock, cell, 96);
    vol_rapid.apply_toolpath_append(&rapid_only, 1.0, radius, spindle, profile, flute_len);
    let rapid_removed = (virgin - vol_rapid.remaining_volume_mm3()).max(0.0);
    if rapid_removed > 1e-3 {
        messages.push(format!(
            "Rapid entfernte {rapid_removed:.3} mm³ — Invariant verletzt"
        ));
    }

    vol.apply_toolpath_append(toolpath, 1.0, radius, spindle, profile, flute_len);
    let remaining = vol.remaining_volume_mm3();
    let removed = (virgin - remaining).max(0.0);

    // Column tops: classify remaining ridges vs stock top.
    let (nx, ny, nz) = (vol.nx, vol.ny, vol.nz);
    let mut expected = 0usize;
    let mut unintended = 0usize;
    let mut unreachable = 0usize;
    let mut uncertain = 0usize;
    let mut gouge = 0usize;

    let z_top_world = stock.aabb.max.z;
    let scallop_band = expected_scallop_mm.max(0.02) * 3.0;

    for iy in 0..ny {
        for ix in 0..nx {
            // Find top occupied Z
            let mut top_occ: Option<usize> = None;
            for iz in (0..nz).rev() {
                if vol.is_occupied(ix, iy, iz) {
                    top_occ = Some(iz);
                    break;
                }
            }
            let Some(iz) = top_occ else {
                // Empty column — fully cleared or never stocked.
                continue;
            };
            let c = vol.cell_center(ix, iy, iz);
            let below_design = z_top_world - c.z;
            if below_design < -cell * 0.5 {
                gouge += 1;
                continue;
            }
            // Insufficient resolution → prefer NumericallyUncertain over ExactScallopBand.
            if resolution_insufficient && below_design <= scallop_band * 2.0 {
                uncertain += 1;
                continue;
            }
            if below_design <= scallop_band {
                expected += 1;
            } else if below_design > scallop_band * 4.0 {
                let bb = &stock.aabb;
                let edge = (c.x - bb.min.x)
                    .min(bb.max.x - c.x)
                    .min(c.y - bb.min.y)
                    .min(bb.max.y - c.y);
                if edge < radius * 2.0 {
                    unreachable += 1;
                } else {
                    unintended += 1;
                }
            } else {
                uncertain += 1;
            }
        }
    }

    kinds_note.push(format!("ExpectedScallopBand: {expected}"));
    kinds_note.push(format!("UnintendedRest: {unintended}"));
    kinds_note.push(format!("UnreachableRest: {unreachable}"));
    kinds_note.push(format!("NumericallyUncertain: {uncertain}"));
    kinds_note.push(format!("GougeSuspect: {gouge}"));

    // Autoritativ für Qualitäts-OK: Rapid=0, keine Gouge-Verdächtigen.
    // Unintended/unreachable are reported but expected on closed solids (underside).
    let ok = rapid_removed <= 1e-3 && gouge == 0;

    if unintended > 0 {
        messages.push(format!(
            "{unintended} Spalten mit Rest > scallop-Band (UnintendedRest — ausgewiesen, nicht als Coverage gezählt)"
        ));
    }
    if gouge > 0 {
        messages.push(format!("{gouge} Gouge-Verdächtige Zellen"));
    }
    if removed < 1e-6 && toolpath.points.iter().any(|p| p.motion == MotionType::Feed) {
        messages.push("Feed-Bahn ohne messbaren RestVolume3D-Abtrag".into());
    }

    RestCrossCheck {
        virgin_mm3: virgin,
        remaining_mm3: remaining,
        removed_mm3: removed,
        rapid_removed_mm3: rapid_removed,
        expected_scallop_cells: expected,
        unintended_cells: unintended,
        unreachable_cells: unreachable,
        uncertain_cells: uncertain,
        gouge_suspect_cells: gouge,
        ok,
        messages,
        kinds_note,
        cell_mm: cell,
        resolution_insufficient,
    }
}

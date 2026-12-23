//! W1.2 — pocket material balance on the productive material authority.
//!
//! The pocket export release is decided on `RestVolume3D.occupied[]` (the sole
//! productive material state), not on the planning HeightField of the pocket
//! engine. The HeightField coverage stays a planning aid (strategy selection,
//! residual ledger) and is reported alongside, but it never releases an export.
//!
//! Measured region (same footprint as the planning measure, see
//! [`super::stock::PocketFootprint`]): voxel cells whose centre lies inside the
//! outer wire, outside island disks and above the pocket floor plane. Material
//! a tool of the operation's radius cannot reach (inner corners < r, island
//! margin) is reported as rest material and excluded from the ratio.
//!
//! Fail-closed: no outer wire, non world-Z pocket, or fewer than
//! [`PocketVolumeSample::MIN_SAMPLES`] voxel columns inside the outline →
//! no coverage claim (`None` or `VolumeAboveFloorInsufficient`).

use crate::cam::rest_volume3d::RestVolume3D;

use super::region::PocketRegion;
use super::stock::PocketFootprint;
use super::types::{OccupancyCoverage, PocketMachiningVerdict, PocketVolumeSample};

/// Voxel cells counted as "above the floor" need their centre at least this
/// far above the floor plane [mm] (numerical guard only; the floor cell layer
/// itself is decided by the CenterInside carve rule).
const FLOOR_EPS_MM: f64 = 1e-6;

/// Material volume above the pocket floor inside the outline, measured on the
/// productive `RestVolume3D` occupancy.
pub fn pocket_volume_above_floor_rest3d(
    vol: &RestVolume3D,
    region: &PocketRegion,
    reach_radius: Option<f64>,
) -> Option<PocketVolumeSample> {
    let fp = PocketFootprint::from_region(region)?;
    let cs = vol.cell_size();
    let cell_v = vol.cell_volume_mm3();
    let (mut v, mut n, mut occ) = (0.0_f64, 0usize, 0usize);
    let (mut un_v, mut un_n) = (0.0_f64, 0usize);
    for iy in 0..vol.ny {
        for ix in 0..vol.nx {
            let c = vol.cell_center(ix, iy, 0);
            if !fp.contains(c.x, c.y) {
                continue;
            }
            n += 1;
            let mut cells = 0usize;
            for iz in 0..vol.nz {
                if vol.cell_center(ix, iy, iz).z <= fp.floor_world + FLOOR_EPS_MM {
                    continue;
                }
                if vol.is_occupied(ix, iy, iz) {
                    cells += 1;
                }
            }
            let h = cells as f64 * cs.z;
            if cells == 0 || h <= PocketVolumeSample::MATERIAL_EPS_MM {
                continue;
            }
            if fp.reachable(c.x, c.y, reach_radius) {
                occ += 1;
                v += cells as f64 * cell_v;
            } else {
                un_n += 1;
                un_v += cells as f64 * cell_v;
            }
        }
    }
    Some(PocketVolumeSample {
        volume_mm3: v,
        samples: n,
        occupied_samples: occ,
        step_mm: cs.x.max(cs.y),
        unreachable_mm3: un_v,
        unreachable_samples: un_n,
    })
}

/// [`pocket_volume_above_floor_rest3d`] for a pocket whose region is given
/// in the coordinates of `frame` (3+1: the pocket axis is the frame's +Z,
/// accepted 2026-12-06). The voxels are taken by their centre in the frame
/// and summed in columns of the coarsest cell size across the axis.
pub fn pocket_volume_above_floor_rest3d_in_frame(
    vol: &RestVolume3D,
    region: &PocketRegion,
    reach_radius: Option<f64>,
    frame: &crate::cam::cut_frame::CutFrame,
) -> Option<PocketVolumeSample> {
    let fp = PocketFootprint::from_region(region)?;
    let cs = vol.cell_size();
    let step = cs.x.max(cs.y).max(cs.z);
    let cell_v = vol.cell_volume_mm3();
    // Column (bin) → occupied cells above the floor; every bin with a voxel
    // centre inside the footprint counts as a sample.
    let mut cols: std::collections::HashMap<(i64, i64), usize> = std::collections::HashMap::new();
    for iz in 0..vol.nz {
        for iy in 0..vol.ny {
            for ix in 0..vol.nx {
                let l = frame.local(vol.cell_center(ix, iy, iz));
                if !fp.contains(l.x, l.y) {
                    continue;
                }
                let key = ((l.x / step).floor() as i64, (l.y / step).floor() as i64);
                let e = cols.entry(key).or_insert(0);
                if l.z > fp.floor_world + FLOOR_EPS_MM && vol.is_occupied(ix, iy, iz) {
                    *e += 1;
                }
            }
        }
    }
    let (mut v, mut occ, mut un_v, mut un_n) = (0.0_f64, 0usize, 0.0_f64, 0usize);
    for (&(bx, by), &cells) in &cols {
        if cells == 0 {
            continue;
        }
        let (x, y) = ((bx as f64 + 0.5) * step, (by as f64 + 0.5) * step);
        if fp.reachable(x, y, reach_radius) {
            occ += 1;
            v += cells as f64 * cell_v;
        } else {
            un_n += 1;
            un_v += cells as f64 * cell_v;
        }
    }
    Some(PocketVolumeSample {
        volume_mm3: v,
        samples: cols.len(),
        occupied_samples: occ,
        step_mm: step,
        unreachable_mm3: un_v,
        unreachable_samples: un_n,
    })
}

/// Material balance of one pocket operation on `RestVolume3D` (before / after
/// its toolpath in plan order).
#[derive(Debug, Clone, Copy)]
pub struct PocketMaterialBalance {
    pub coverage: OccupancyCoverage,
    pub before: PocketVolumeSample,
    pub after: PocketVolumeSample,
    /// Voxel cell edge lengths [mm] (resolution of the proof).
    pub cell_mm: [f64; 3],
}

impl PocketMaterialBalance {
    pub fn from_samples(
        before: PocketVolumeSample,
        after: PocketVolumeSample,
        tolerance: f64,
        cell_mm: [f64; 3],
    ) -> Self {
        Self {
            coverage: OccupancyCoverage::from_volumes(&before, &after, tolerance),
            before,
            after,
            cell_mm,
        }
    }

    pub fn line_de(&self) -> String {
        let c = &self.coverage;
        t!(
            "pocket.balance.line",
            cx = format!("{:.2}", self.cell_mm[0]),
            cy = format!("{:.2}", self.cell_mm[1]),
            cz = format!("{:.2}", self.cell_mm[2]),
            before = format!("{:.1}", self.before.volume_mm3),
            after = format!("{:.1}", self.after.volume_mm3),
            coverage = format!("{:.1}", c.coverage_ratio * 100.0),
            target = format!("{:.0}", c.tolerance * 100.0),
            cleared = if c.already_cleared {
                t!("pocket.balance.already_cleared")
            } else {
                ""
            },
            rest = format!("{:.1}", c.rest_unreachable_mm3),
            basis = format!("{:?}", c.basis),
        )
    }
}

/// Release decision from the productive material balance.
///
/// `preconditions_ok` = everything except coverage is proven by the pocket
/// engine (path exists, 14.28 Clear/AllowedCut, validated carve, no uncertain
/// region). `balance = None` = no balance provable (no outline, tilted pocket,
/// no RestVolume3D) → Uncertain, never exportable.
pub fn release_verdict(
    preconditions_ok: bool,
    engine_verdict: PocketMachiningVerdict,
    balance: Option<&PocketMaterialBalance>,
) -> (PocketMachiningVerdict, bool) {
    if !preconditions_ok {
        return (engine_verdict, false);
    }
    let Some(b) = balance else {
        return (PocketMachiningVerdict::Uncertain, false);
    };
    let c = b.coverage;
    if !matches!(c.basis, super::types::CoverageBasis::VolumeAboveFloor) {
        return (PocketMachiningVerdict::Uncertain, false);
    }
    if c.meets_full_tolerance() {
        (PocketMachiningVerdict::FullyMachined, true)
    } else if c.removal_ratio > 0.0 || c.cells_removed > 0 {
        (PocketMachiningVerdict::PartiallyMachined, false)
    } else {
        (PocketMachiningVerdict::Unmachined, false)
    }
}

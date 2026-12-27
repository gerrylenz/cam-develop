//! Phase 14.32 — regional classification from Occupancy ∩ pocket broadphase.

use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};

use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;

use super::clearance::{AccessClass, evaluate_cluster_clearance};
use super::region::{PocketIsland, PocketRegion};
use super::stock::{PocketStockModel, StockVersion};

/// Chosen / required machining situation for a sub-region.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RegionSituation {
    OpenArea,
    CompactArea,
    NarrowChannel,
    AlreadyCleared,
    UncertainGeometry,
}

impl RegionSituation {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::OpenArea => t!("pocket.situation.open_area"),
            Self::CompactArea => t!("pocket.situation.compact_area"),
            Self::NarrowChannel => t!("pocket.situation.narrow_channel"),
            Self::AlreadyCleared => t!("pocket.situation.already_cleared"),
            Self::UncertainGeometry => t!("pocket.situation.uncertain_geometry"),
        }
    }
}

#[derive(Debug, Clone)]
pub struct MachiningSubRegion {
    pub id: u64,
    pub situation: RegionSituation,
    /// Broadphase of this cluster (not sole authority).
    pub bounds: Aabb,
    pub occupied_cells: usize,
    pub aspect_ratio: f64,
    /// Geometric min free width [mm] (wall-to-wall); not Bounds−island.
    pub min_clearance_mm: f64,
    pub access: AccessClass,
}

fn quantize(v: f64) -> i64 {
    (v * 100.0).round() as i64
}

fn region_id(seq: SessionDerivationSeq, stock: StockVersion, bounds: &Aabb, cells: usize) -> u64 {
    let mut h = DefaultHasher::new();
    seq.0.hash(&mut h);
    stock.0.hash(&mut h);
    quantize(bounds.min.x).hash(&mut h);
    quantize(bounds.min.y).hash(&mut h);
    quantize(bounds.max.x).hash(&mut h);
    quantize(bounds.max.y).hash(&mut h);
    cells.hash(&mut h);
    h.finish()
}

fn inside_island_xy(p: DVec3, islands: &[PocketIsland]) -> bool {
    islands.iter().any(|isl| isl.distance(p.x, p.y) <= 1e-6)
}

/// Flood-fill Occupancy XY columns that still have material in the pocket broadphase.
pub fn classify_subregions(
    pocket: &PocketRegion,
    stock: &PocketStockModel,
    tool_diameter_mm: f64,
    coverage_tol: f64,
) -> Vec<MachiningSubRegion> {
    let occ = &stock.occupancy_over_pocket(pocket, tool_diameter_mm);
    let nx = occ.nx;
    let ny = occ.ny;
    // Column occupied if any Z cell occupied and XY in pocket, not in island.
    let mut col = vec![false; nx * ny];
    for iy in 0..ny {
        for ix in 0..nx {
            let mut any = false;
            for iz in 0..occ.nz {
                if !occ.is_occupied(ix, iy, iz) {
                    continue;
                }
                let c = occ.cell_aabb(ix, iy, iz);
                let mid = (c.min + c.max) * 0.5;
                if !pocket.contains_xy_approx(mid) {
                    continue;
                }
                if inside_island_xy(mid, &pocket.islands) {
                    continue;
                }
                any = true;
                break;
            }
            col[ix + iy * nx] = any;
        }
    }

    let total_cols: usize = col.iter().filter(|&&c| c).count();
    // Columns of the pocket itself (material or not): a pocket that spans a
    // single column is small against the grid, not a residual fragment.
    let pocket_cols = (0..ny)
        .flat_map(|iy| (0..nx).map(move |ix| (ix, iy)))
        .filter(|&(ix, iy)| {
            let c = occ.cell_aabb(ix, iy, 0);
            pocket.contains_xy_approx((c.min + c.max) * 0.5)
        })
        .count();
    if total_cols == 0 {
        return vec![MachiningSubRegion {
            id: region_id(
                pocket.derivation_seq,
                stock.version,
                &pocket.broadphase_aabb,
                0,
            ),
            situation: RegionSituation::AlreadyCleared,
            bounds: pocket.broadphase_aabb,
            occupied_cells: 0,
            aspect_ratio: 1.0,
            min_clearance_mm: tool_diameter_mm * 2.0,
            access: AccessClass::Accessible,
        }];
    }

    let mut visited = vec![false; nx * ny];
    let mut out = Vec::new();
    let dirs = [(1isize, 0), (-1, 0), (0, 1), (0, -1)];

    for iy0 in 0..ny {
        for ix0 in 0..nx {
            let i0 = ix0 + iy0 * nx;
            if !col[i0] || visited[i0] {
                continue;
            }
            let mut stack = vec![(ix0, iy0)];
            visited[i0] = true;
            let mut cells = Vec::new();
            while let Some((ix, iy)) = stack.pop() {
                cells.push((ix, iy));
                for (dx, dy) in dirs {
                    let jx = ix as isize + dx;
                    let jy = iy as isize + dy;
                    if jx < 0 || jy < 0 || jx >= nx as isize || jy >= ny as isize {
                        continue;
                    }
                    let jx = jx as usize;
                    let jy = jy as usize;
                    let j = jx + jy * nx;
                    if visited[j] || !col[j] {
                        continue;
                    }
                    visited[j] = true;
                    stack.push((jx, jy));
                }
            }
            // Bounds from cell AABBs
            let mut min = DVec3::splat(f64::INFINITY);
            let mut max = DVec3::splat(f64::NEG_INFINITY);
            for &(ix, iy) in &cells {
                let c = occ.cell_aabb(ix, iy, 0);
                min = min.min(DVec3::new(c.min.x, c.min.y, pocket.broadphase_aabb.min.z));
                max = max.max(DVec3::new(c.max.x, c.max.y, pocket.broadphase_aabb.max.z));
            }
            // Phase 14.36.1: cells are admitted by their centre, so the union of
            // admitted cells can stop up to one cell short of the pocket walls.
            // Pad by one cell; sub-jobs clip the real outline to these bounds.
            // At an open side the cells end at the edge of the stock: at least
            // a tool radius more, so the tool's centre gets to that edge, but
            // not further out beside the stock.
            let c0 = occ.cell_aabb(0, 0, 0);
            let r = tool_diameter_mm * 0.5;
            let pad = DVec3::new((c0.max.x - c0.min.x).max(r), (c0.max.y - c0.min.y).max(r), 0.0);
            let bounds = Aabb {
                min: min - pad,
                max: max + pad,
            };
            let sx = (max.x - min.x).max(1e-6);
            let sy = (max.y - min.y).max(1e-6);
            let aspect = sx.max(sy) / sx.min(sy);
            // Phase 14.32.3: adaptive DT-ridge (conservative lower bound).
            let clr = evaluate_cluster_clearance(pocket, &bounds, tool_diameter_mm);
            let min_clear = clr.clearance_lower_bound_mm;
            let frac = cells.len() as f64 / total_cols.max(1) as f64;
            // One cell left of a pocket over several columns is a fragment
            // (uncertain). A pocket that has only this one column (e.g. a
            // Ø12 counterbore under 14 × 9 mm cells) is judged by its
            // geometric clearance like any other.
            let situation = if cells.len() < 2 && pocket_cols >= 2 {
                RegionSituation::UncertainGeometry
            } else if matches!(
                clr.access,
                AccessClass::Inaccessible | AccessClass::Uncertain
            ) || min_clear + 1e-9 < tool_diameter_mm
            {
                RegionSituation::NarrowChannel
            } else if frac < (1.0 - coverage_tol) * 0.15 && cells.len() < 4 {
                RegionSituation::NarrowChannel
            } else if aspect < 1.15 {
                RegionSituation::CompactArea
            } else {
                RegionSituation::OpenArea
            };
            let mut notes = vec![format!(
                "cluster cells={} aspect={:.2} min_free={:.2} access={} sit={}",
                cells.len(),
                aspect,
                min_clear,
                clr.access.label_de(),
                situation.label_de()
            )];
            notes.extend(clr.notes.iter().cloned());
            if !pocket.boundary_from_polyline {
                notes.push(t!("pocket.classifier.no_polyline").into());
            }
            out.push(MachiningSubRegion {
                id: region_id(pocket.derivation_seq, stock.version, &bounds, cells.len()),
                situation,
                bounds,
                occupied_cells: cells.len(),
                aspect_ratio: aspect,
                min_clearance_mm: min_clear,
                access: clr.access,
            });
        }
    }
    out.sort_by(|a, b| b.occupied_cells.cmp(&a.occupied_cells));
    out
}

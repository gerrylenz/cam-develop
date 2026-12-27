//! Phase 14.31 — versioned PocketStockModel on HeightField + OccupancyGrid.

use crate::geometry::portable::PlaneLength;
use crate::geometry::polygon;
use crate::cam::heightfield::{HeightField, RemovalProfile};
use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::occupancy::OccupancyGrid;
use crate::cam::stock::StockBox;
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::cam::toolpath::Toolpath;
use glam::DVec3;

use super::region::PocketRegion;
use super::types::{OccupancyCoverage, PocketBudget, PocketVolumeSample};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct StockVersion(pub u64);

#[derive(Debug, Clone)]
pub struct PocketStockModel {
    pub version: StockVersion,
    pub derivation_seq: SessionDerivationSeq,
    pub heightfield: HeightField,
    pub occupancy: OccupancyGrid,
    pub notes: Vec<String>,
}

impl PocketStockModel {
    pub fn from_stock_box(
        stock: &StockBox,
        seq: SessionDerivationSeq,
        hf_res: usize,
        occ_res: usize,
    ) -> Self {
        let hf = HeightField::from_stock(stock, hf_res);
        let occupancy = OccupancyGrid::from_heightfield(&hf, occ_res);
        Self {
            version: StockVersion(1),
            derivation_seq: seq,
            heightfield: hf,
            occupancy,
            notes: vec![t!("pocket.stock.from_box").into()],
        }
    }

    pub fn is_compatible(&self, seq: SessionDerivationSeq, expected_version: StockVersion) -> bool {
        self.derivation_seq.is_compatible(seq) && self.version == expected_version
    }

    /// The material as cells laid over the pocket itself (its box in XY, the
    /// stock's height), at most half a tool wide: a passage the tool fits
    /// through always holds cells, also in a large pocket. A grid over the whole stock depends on what else lies
    /// on the table: with several parts a cell is wider than an island's
    /// distance to the wall, and the same pocket fell apart in one part and
    /// not in the other.
    pub(super) fn occupancy_over_pocket(&self, region: &PocketRegion, tool_diameter_mm: f64) -> OccupancyGrid {
        const MAX_CELLS: f64 = 256.0;
        let whole = &self.occupancy;
        let (mut over, pocket) = (whole.aabb, &region.broadphase_aabb);
        (over.min.x, over.min.y) = (pocket.min.x, pocket.min.y);
        (over.max.x, over.max.y) = (pocket.max.x, pocket.max.y);
        let size = over.size();
        if !(size.x > 1e-6 && size.y > 1e-6 && size.is_finite()) {
            return whole.clone();
        }
        let cells = |size: f64, least: usize| ((size / (tool_diameter_mm * 0.5).max(0.05)).ceil().min(MAX_CELLS) as usize).max(least);
        OccupancyGrid::from_heightfield_in(&self.heightfield, over, [cells(size.x, whole.nx), cells(size.y, whole.ny), whole.nz])
    }

    /// Count occupied cells whose centers lie in the pocket broadphase XY.
    pub fn occupied_in_region(&self, region: &PocketRegion) -> usize {
        let mut n = 0usize;
        for iz in 0..self.occupancy.nz {
            for iy in 0..self.occupancy.ny {
                for ix in 0..self.occupancy.nx {
                    if !self.occupancy.is_occupied(ix, iy, iz) {
                        continue;
                    }
                    let c = self.occupancy.cell_aabb(ix, iy, iz);
                    let mid = (c.min + c.max) * 0.5;
                    if region.contains_xy_approx(mid) {
                        n += 1;
                    }
                }
            }
        }
        n
    }

    #[cfg(test)]
    /// Material volume above the pocket floor, inside the outer wire and outside
    /// islands, sampled from the HeightField (Phase 14.36.1).
    ///
    /// `None` (caller falls back to the occupancy count) when the region has no
    /// usable outer wire, the pocket axis or the HeightField frame is not
    /// world-Z, or no sample point lies inside the outline.
    pub fn pocket_volume_above_floor(&self, region: &PocketRegion) -> Option<PocketVolumeSample> {
        self.pocket_volume_above_floor_reach(region, None)
    }

    /// Like [`Self::pocket_volume_above_floor`]; with `reach_radius = Some(r)`
    /// only material a tool of radius `r` can geometrically reach is counted:
    /// a point is reachable when some disk of radius `r` containing it fits in
    /// the outline and keeps `island radius + VOID_RADIAL_MARGIN_MM` from
    /// islands. The rest is reported as `unreachable_*` (rest material).
    pub fn pocket_volume_above_floor_reach(
        &self,
        region: &PocketRegion,
        reach_radius: Option<f64>,
    ) -> Option<PocketVolumeSample> {
        let fp = PocketFootprint::from_region(region)?;
        if let Some(f) = &self.heightfield.frame {
            if 1.0 - f.z.z.abs() > 1e-6 {
                return None;
            }
        }
        // Sample HeightField *cells* whose centre lies inside the outline: a finer
        // point lattice would read wall cells (centre outside the pocket) near
        // the walls and report them as residual.
        let hf = &self.heightfield;
        let floor_field = hf
            .world_tip_to_field(DVec3::new(fp.xy[0].0, fp.xy[0].1, fp.floor_world))
            .z;
        let (cx, cy) = hf.cell_size_xy();
        let (mut vol, mut n, mut occ) = (0.0_f64, 0usize, 0usize);
        let (mut un_vol, mut un_n) = (0.0_f64, 0usize);
        for iy in 0..hf.ny {
            for ix in 0..hf.nx {
                let fx = hf.aabb.min.x + (ix as f64 + 0.5) * cx;
                let fy = hf.aabb.min.y + (iy as f64 + 0.5) * cy;
                let w = match &hf.frame {
                    Some(f) => f.world(DVec3::new(fx, fy, floor_field)),
                    None => DVec3::new(fx, fy, fp.floor_world),
                };
                if !fp.contains(w.x, w.y) {
                    continue;
                }
                n += 1;
                let h = (hf.heights[iy * hf.nx + ix] - floor_field).max(0.0);
                if h > PocketVolumeSample::MATERIAL_EPS_MM {
                    if fp.reachable(w.x, w.y, reach_radius) {
                        occ += 1;
                        vol += h * cx * cy;
                    } else {
                        un_n += 1;
                        un_vol += h * cx * cy;
                    }
                }
            }
        }
        Some(PocketVolumeSample {
            volume_mm3: vol,
            samples: n,
            occupied_samples: occ,
            step_mm: cx.max(cy),
            unreachable_mm3: un_vol,
            unreachable_samples: un_n,
        })
    }

    fn removal_profile(tool: &CuttingToolSpec) -> RemovalProfile {
        match tool.kind.normalize(tool.corner_radius) {
            ToolKind::BallMill => RemovalProfile::BallNose,
            ToolKind::BullNose if tool.corner_radius > 1e-6 => RemovalProfile::torus(tool.corner_radius),
            ToolKind::TaperMill => RemovalProfile::Unsupported,
            _ => RemovalProfile::FlatEnd,
        }
    }

    /// Apply a **validated** toolpath carve. Caller must have passed check_toolpath_3d.
    /// Returns new coverage snapshot; mutates self and bumps version.
    pub fn apply_validated_carve(
        &mut self,
        path: &Toolpath,
        tool: &CuttingToolSpec,
        axis: DVec3,
        region: &PocketRegion,
        budget: &PocketBudget,
        seq: SessionDerivationSeq,
    ) -> Result<OccupancyCoverage, String> {
        if !self.derivation_seq.is_compatible(seq) {
            return Err(t!("pocket.stock.epoch_mismatch").into());
        }
        let profile = Self::removal_profile(tool);
        if matches!(profile, RemovalProfile::Unsupported) {
            return Err(t!("pocket.stock.unsupported_profile").into());
        }
        let before = self.occupied_in_region(region);
        let vol_before = self.pocket_volume_above_floor_reach(region, Some(tool.diameter * 0.5));
        let r = (tool.diameter * 0.5).max(0.05);
        let step = (r * 0.5).max(0.2);
        self.heightfield.apply_toolpath_append_with_profile_ex(
            path,
            1.0, // full path progress
            r,
            step,
            profile,
            Some(axis),
        );
        self.occupancy =
            OccupancyGrid::from_heightfield(&self.heightfield, budget.occupancy_resolution);
        let after = self.occupied_in_region(region);
        let vol_after = self.pocket_volume_above_floor_reach(region, Some(tool.diameter * 0.5));
        self.version = StockVersion(self.version.0.saturating_add(1));
        self.notes.push(format!(
            "Carve v{} → v{}: region cells {before}→{after}",
            self.version.0 - 1,
            self.version.0
        ));
        // Phase 14.36.1: volume above the floor inside the outline when it can be
        // measured; the AABB occupancy count (incl. material below the floor) is
        // only the fallback.
        if let (Some(vb), Some(va)) = (vol_before, vol_after) {
            self.notes.push(t!(
                "pocket.stock.volume",
                before = format!("{:.1}", vb.volume_mm3),
                after = format!("{:.1}", va.volume_mm3),
                rest = format!("{:.1}", va.unreachable_mm3),
                samples = vb.samples,
                step = format!("{:.2}", vb.step_mm)
            ));
            return Ok(OccupancyCoverage::from_volumes(
                &vb,
                &va,
                budget.coverage_tolerance,
            ));
        }
        Ok(OccupancyCoverage::from_counts(
            before,
            after,
            budget.coverage_tolerance,
        ))
    }
}

/// Pocket footprint in world XY for material balances (Phase 14.36.1 / W1.2):
/// outer wire, islands, floor plane and the tool-reach rule. Shared by the
/// HeightField planning measure and the RestVolume3D release measure so both
/// count exactly the same geometric region.
#[derive(Debug, Clone)]
pub(crate) struct PocketFootprint<'a> {
    pub xy: Vec<(f64, f64)>,
    pub floor_world: f64,
    pub bbox: (f64, f64, f64, f64),
    region: &'a PocketRegion,
}

impl<'a> PocketFootprint<'a> {
    /// `None` when the region has no usable outer wire, the pocket axis is not
    /// world-Z, or the wire is degenerate / non-finite.
    pub fn from_region(region: &'a PocketRegion) -> Option<Self> {
        let poly = &region.outer_polyline;
        if !region.boundary_from_polyline || poly.len() < 3 {
            return None;
        }
        let a = region.approach;
        if a.length_squared() > 1e-12 && 1.0 - a.normalize().z.abs() > 1e-6 {
            return None;
        }
        if poly
            .iter()
            .any(|p| !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite())
        {
            return None;
        }
        // Floor = plane of the outer wire (pocket floor contour).
        let floor_world = poly.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
        let xy: Vec<(f64, f64)> = poly.iter().map(|p| (p.x, p.y)).collect();
        let (mut x0, mut x1, mut y0, mut y1) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for &(x, y) in &xy {
            x0 = x0.min(x);
            x1 = x1.max(x);
            y0 = y0.min(y);
            y1 = y1.max(y);
        }
        let min_dim = (x1 - x0).min(y1 - y0);
        if !(min_dim > 1e-6) {
            return None;
        }
        Some(Self {
            xy,
            floor_world,
            bbox: (x0, x1, y0, y1),
            region,
        })
    }

    /// Inside the outer wire and outside every island.
    pub fn contains(&self, x: f64, y: f64) -> bool {
        let (x0, x1, y0, y1) = self.bbox;
        if x < x0 || x > x1 || y < y0 || y > y1 || !polygon::contains(&self.xy, (x, y)) {
            return false;
        }
        !self
            .region
            .islands
            .iter()
            .any(|i| i.distance(x, y) <= 0.0)
    }

    fn clearance(&self, x: f64, y: f64) -> f64 {
        if !polygon::contains(&self.xy, (x, y)) {
            return -1.0;
        }
        let margin = crate::cam::material_side::VOID_RADIAL_MARGIN_MM;
        let mut d = ring_boundary_distance(&self.xy, x, y);
        for i in &self.region.islands {
            d = d.min(i.distance(x, y) - margin);
        }
        d
    }

    /// A point is reachable by a tool of radius `r` when some disk of radius
    /// `r` containing it fits in the outline and keeps `island radius +
    /// VOID_RADIAL_MARGIN_MM` from islands. `None` = no reach restriction.
    pub fn reachable(&self, x: f64, y: f64, reach_radius: Option<f64>) -> bool {
        let Some(r) = reach_radius else {
            return true;
        };
        if self.clearance(x, y) >= r - 1e-6 {
            return true;
        }
        for k in 1..=4 {
            let rho = r * k as f64 / 4.0;
            for j in 0..16 {
                let ang = j as f64 * std::f64::consts::TAU / 16.0;
                if self.clearance(x + rho * ang.cos(), y + rho * ang.sin()) >= r - 1e-6 {
                    return true;
                }
            }
        }
        false
    }
}

/// Distance from (x, y) to the ring boundary.
pub(super) fn ring_boundary_distance(poly: &[(f64, f64)], x: f64, y: f64) -> f64 {
    let n = poly.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l2 = dx * dx + dy * dy;
        let t = if l2 < 1e-18 {
            0.0
        } else {
            (((x - a.0) * dx + (y - a.1) * dy) / l2).clamp(0.0, 1.0)
        };
        best = best.min((x - a.0 - t * dx).plane_len(y - a.1 - t * dy));
    }
    best
}

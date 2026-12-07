//! Connected RemainingMaterial components from a valid Phase 13.0 diagnosis.

use crate::cam::rest_material_compare::{
    RestMaterialComparison, SourceStockId, StockDeviationClass, TargetGeometryId,
};
use crate::cam::rest_volume3d::RestVolume3D;
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;
use std::collections::VecDeque;
use std::time::Instant;

/// Stable component id within one extraction run (1-based).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct RestComponentId(pub u64);

/// Fingerprint binding components to stock / Soll / Occupancy diagnosis.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RestMaterialFingerprint {
    pub occupancy_fingerprint: u64,
    pub occupancy_revision: u64,
    pub target: TargetGeometryId,
    pub stock: SourceStockId,
    pub remaining_material_cells: usize,
}

impl RestMaterialFingerprint {
    pub fn from_comparison(cmp: &RestMaterialComparison) -> Self {
        Self {
            occupancy_fingerprint: cmp.occupancy_fingerprint,
            occupancy_revision: cmp.occupancy_revision,
            target: cmp.target_geometry_id.clone(),
            stock: cmp.source_stock_id.clone(),
            remaining_material_cells: cmp.remaining_material_cells,
        }
    }

    pub fn matches_comparison(&self, cmp: &RestMaterialComparison) -> bool {
        self.occupancy_fingerprint == cmp.occupancy_fingerprint
            && self.occupancy_revision == cmp.occupancy_revision
            && self.target == cmp.target_geometry_id
            && self.stock == cmp.source_stock_id
            && self.remaining_material_cells == cmp.remaining_material_cells
    }
}

/// Voxel neighbourhood for component extraction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Connectivity {
    /// Face-adjacent only (production default for Phase 13.1).
    #[default]
    Faces6,
    /// Prepared for later validation — not production default.
    Edges18,
    /// Prepared for later validation — not production default.
    Corners26,
}

impl Connectivity {
    fn offsets(self) -> &'static [(i32, i32, i32)] {
        match self {
            Self::Faces6 => &[
                (1, 0, 0),
                (-1, 0, 0),
                (0, 1, 0),
                (0, -1, 0),
                (0, 0, 1),
                (0, 0, -1),
            ],
            // Prepared only — must not change production without separate validation.
            Self::Edges18 => &[
                (1, 0, 0),
                (-1, 0, 0),
                (0, 1, 0),
                (0, -1, 0),
                (0, 0, 1),
                (0, 0, -1),
                (1, 1, 0),
                (1, -1, 0),
                (-1, 1, 0),
                (-1, -1, 0),
                (1, 0, 1),
                (1, 0, -1),
                (-1, 0, 1),
                (-1, 0, -1),
                (0, 1, 1),
                (0, 1, -1),
                (0, -1, 1),
                (0, -1, -1),
            ],
            Self::Corners26 => &[
                (1, 0, 0),
                (-1, 0, 0),
                (0, 1, 0),
                (0, -1, 0),
                (0, 0, 1),
                (0, 0, -1),
                (1, 1, 0),
                (1, -1, 0),
                (-1, 1, 0),
                (-1, -1, 0),
                (1, 0, 1),
                (1, 0, -1),
                (-1, 0, 1),
                (-1, 0, -1),
                (0, 1, 1),
                (0, 1, -1),
                (0, -1, 1),
                (0, -1, -1),
                (1, 1, 1),
                (1, 1, -1),
                (1, -1, 1),
                (1, -1, -1),
                (-1, 1, 1),
                (-1, 1, -1),
                (-1, -1, 1),
                (-1, -1, -1),
            ],
        }
    }
}

/// One connected RemainingMaterial region (actual cell set — not an AABB solid).
#[derive(Debug, Clone)]
pub struct RestMaterialComponent {
    pub id: RestComponentId,
    pub cell_count: usize,
    pub volume_mm3: f64,
    /// Broadphase / description only — never replaces the cell set.
    pub bounds: Aabb,
    pub centroid: DVec3,
    /// Axis-aligned extent of occupied cells (max − min of centres + cell size).
    pub principal_extent: DVec3,
    pub z_min: f64,
    pub z_max: f64,
    /// Optional clearance to Soll (filled later when measured).
    pub min_clearance_mm: Option<f64>,
    pub source_fingerprint: RestMaterialFingerprint,
    /// Linear Occupancy indices `ix + iy*nx + iz*nx*ny`.
    pub cell_indices: Vec<usize>,
    pub connectivity: Connectivity,
}

#[derive(Debug, Clone, Default)]
pub struct ComponentExtractReport {
    pub components: Vec<RestMaterialComponent>,
    pub extract_ms: f64,
    pub remaining_seed_cells: usize,
    pub skipped_non_remaining: usize,
    pub boundary_uncertain_touched: usize,
    pub cell_list_bytes: usize,
}

/// Extract 6-connected RemainingMaterial components from a valid diagnosis.
///
/// Gouge / InsufficientStock / BoundaryUncertain / Correct* / OutsideOriginalStock
/// never seed a component. BoundaryUncertain cells are never absorbed into Rest.
pub fn extract_rest_components(
    cmp: &RestMaterialComparison,
    rest: &RestVolume3D,
    connectivity: Connectivity,
) -> Result<ComponentExtractReport, String> {
    let t0 = Instant::now();
    let n = rest.nx * rest.ny * rest.nz;
    if cmp.cell_classes.len() != n {
        return Err(format!(
            "Diagnose-Raster ({}) ≠ RestVolume3D ({}×{}×{}={})",
            cmp.cell_classes.len(),
            rest.nx,
            rest.ny,
            rest.nz,
            n
        ));
    }
    if cmp.grid != [rest.nx, rest.ny, rest.nz] {
        return Err("Diagnose-Grid stimmt nicht mit RestVolume3D überein".into());
    }
    if (cmp.cell_volume_mm3 - rest.cell_volume_mm3()).abs() > 1e-9 {
        return Err("Zellvolumen Diagnose ≠ RestVolume3D".into());
    }

    let fp = RestMaterialFingerprint::from_comparison(cmp);
    let mut visited = vec![false; n];
    let mut components = Vec::new();
    let mut skipped = 0usize;
    let mut boundary_touched = 0usize;
    let offsets = connectivity.offsets();
    let cell = rest.cell_size();
    let cell_vol = rest.cell_volume_mm3();

    for linear in 0..n {
        let class = StockDeviationClass::from_u8(cmp.cell_classes[linear])
            .unwrap_or(StockDeviationClass::BoundaryUncertain);
        if !class.is_rest_machining_source() {
            skipped += 1;
            continue;
        }
        if visited[linear] {
            continue;
        }

        // BFS
        let mut queue = VecDeque::new();
        let mut cells = Vec::new();
        visited[linear] = true;
        queue.push_back(linear);
        while let Some(cur) = queue.pop_front() {
            cells.push(cur);
            let (ix, iy, iz) = decode(cur, rest.nx, rest.ny);
            for &(dx, dy, dz) in offsets {
                let jx = ix as i32 + dx;
                let jy = iy as i32 + dy;
                let jz = iz as i32 + dz;
                if jx < 0 || jy < 0 || jz < 0 {
                    continue;
                }
                let (jx, jy, jz) = (jx as usize, jy as usize, jz as usize);
                if jx >= rest.nx || jy >= rest.ny || jz >= rest.nz {
                    continue;
                }
                let j = rest.cell_linear_index(jx, jy, jz);
                if visited[j] {
                    continue;
                }
                let jc = StockDeviationClass::from_u8(cmp.cell_classes[j])
                    .unwrap_or(StockDeviationClass::BoundaryUncertain);
                if jc == StockDeviationClass::BoundaryUncertain {
                    boundary_touched += 1;
                    // Do not absorb uncertain cells into Rest components.
                    continue;
                }
                if !jc.is_rest_machining_source() {
                    continue;
                }
                visited[j] = true;
                queue.push_back(j);
            }
        }

        let comp = build_component(
            RestComponentId(components.len() as u64 + 1),
            &cells,
            rest,
            cell,
            cell_vol,
            fp.clone(),
            connectivity,
        );
        components.push(comp);
    }

    let cell_list_bytes: usize = components.iter().map(|c| c.cell_indices.len() * 8).sum();
    Ok(ComponentExtractReport {
        remaining_seed_cells: cmp.remaining_material_cells,
        skipped_non_remaining: skipped,
        boundary_uncertain_touched: boundary_touched,
        cell_list_bytes,
        extract_ms: t0.elapsed().as_secs_f64() * 1000.0,
        components,
    })
}

fn decode(linear: usize, nx: usize, ny: usize) -> (usize, usize, usize) {
    let plane = nx * ny;
    let iz = linear / plane;
    let rem = linear % plane;
    let iy = rem / nx;
    let ix = rem % nx;
    (ix, iy, iz)
}

fn build_component(
    id: RestComponentId,
    cells: &[usize],
    rest: &RestVolume3D,
    cell: DVec3,
    cell_vol: f64,
    fp: RestMaterialFingerprint,
    connectivity: Connectivity,
) -> RestMaterialComponent {
    let mut min = DVec3::splat(f64::INFINITY);
    let mut max = DVec3::splat(f64::NEG_INFINITY);
    let mut sum = DVec3::ZERO;
    for &lin in cells {
        let (ix, iy, iz) = decode(lin, rest.nx, rest.ny);
        let c = rest.cell_center(ix, iy, iz);
        // Expand by half-cell so bounds enclose the voxel solid.
        let half = cell * 0.5;
        min = min.min(c - half);
        max = max.max(c + half);
        sum += c;
    }
    let n = cells.len().max(1) as f64;
    let centroid = sum / n;
    RestMaterialComponent {
        id,
        cell_count: cells.len(),
        volume_mm3: cells.len() as f64 * cell_vol,
        bounds: Aabb { min, max },
        centroid,
        principal_extent: max - min,
        z_min: min.z,
        z_max: max.z,
        min_clearance_mm: None,
        source_fingerprint: fp,
        cell_indices: cells.to_vec(),
        connectivity,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::rest_material_compare::{SourceStockId, TargetGeometryId};
    use crate::cam::stock::StockBox;
    use crate::scene::object_id::BodyId;
    use glam::dvec3;

    fn dummy_cmp(rest: &RestVolume3D, classes: Vec<u8>) -> RestMaterialComparison {
        let cell = rest.cell_size();
        let n_rem = classes
            .iter()
            .filter(|&&c| c == StockDeviationClass::RemainingMaterial as u8)
            .count();
        RestMaterialComparison {
            source_stock_id: SourceStockId {
                aabb_min_q: [0; 3],
                aabb_max_q: [1; 3],
                shape_kind: 0,
            },
            target_geometry_id: TargetGeometryId {
                body_ids: vec![BodyId(1)],
                brep_fingerprint: 1,
            },
            occupancy_fingerprint: rest.occupancy_content_fingerprint(),
            occupancy_revision: rest.occupancy_revision(),
            remaining_material_cells: n_rem,
            gouge_cells: 0,
            correct_material_cells: 0,
            correctly_removed_cells: 0,
            insufficient_stock_cells: 0,
            boundary_uncertain_cells: 0,
            outside_original_stock_cells: 0,
            remaining_material_volume: n_rem as f64 * rest.cell_volume_mm3(),
            gouge_volume: 0.0,
            correct_material_volume: 0.0,
            correctly_removed_volume: 0.0,
            insufficient_stock_volume: 0.0,
            boundary_uncertain_volume: 0.0,
            outside_original_stock_volume: 0.0,
            cell_volume_mm3: rest.cell_volume_mm3(),
            actual_cell_mm: [cell.x, cell.y, cell.z],
            grid: [rest.nx, rest.ny, rest.nz],
            e_max_mm: 0.0,
            classified_cells: classes.len(),
            exterior_insufficient_cells: 0,
            classify_ms: 0.0,
            total_ms: 0.0,
            cell_classes: classes,
            overlay_points: Vec::new(),
        }
    }

    #[test]
    fn diagonal_cells_are_two_components_with_6() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(4.0, 4.0, 2.0),
            },
            0.0,
        );
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 8);
        let mut classes =
            vec![StockDeviationClass::OutsideOriginalStock as u8; rest.nx * rest.ny * rest.nz];
        // Two diagonally adjacent cells in XY at iz=0.
        let a = rest.cell_linear_index(1, 1, 0);
        let b = rest.cell_linear_index(2, 2, 0);
        classes[a] = StockDeviationClass::RemainingMaterial as u8;
        classes[b] = StockDeviationClass::RemainingMaterial as u8;
        let cmp = dummy_cmp(&rest, classes);
        let rep = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        assert_eq!(rep.components.len(), 2);
    }
}

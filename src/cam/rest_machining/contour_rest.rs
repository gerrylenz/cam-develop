//! Phase 13.13 / 13.13.1 — Contour rest helpers: parallel offset + multi-band Z.
//!
//! No second CAM engine. Z-bands come from authoritative `occupied[]` cell sets.
//! Adjacent iz-layers merge only when XY footprints are similar (IoU rule).

use crate::cam::cut_frame::CutFrame;
use crate::cam::rest_machining::components::RestMaterialComponent;
use crate::cam::rest_machining::silhouette::{RestRegion2D, extract_rest_region};
use crate::cam::rest_volume3d::RestVolume3D;
use crate::cam::toolpath_gen::offset_closed_xy_multi;
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;
use std::collections::{BTreeMap, HashSet};
use std::time::Instant;

/// Adjacent iz layers with XY-column IoU ≥ this value may merge into one band.
pub const Z_BAND_MERGE_IOU: f64 = 0.70;

/// Occupancy-derived Z slice before contour extraction.
#[derive(Debug, Clone)]
pub struct ContourZBandPartition {
    pub band_id: u32,
    pub iz_lo: usize,
    pub iz_hi: usize,
    pub z_min_mm: f64,
    pub z_max_mm: f64,
    pub cell_indices: Vec<usize>,
    pub cell_count: usize,
    pub merge_notes: Vec<String>,
}

/// One Contour machining level derived from occupancy at a Z band.
#[derive(Debug, Clone)]
pub struct ContourDepthBand {
    pub band_id: u32,
    pub z_min_mm: f64,
    pub z_max_mm: f64,
    pub cell_count: usize,
    pub iz_lo: usize,
    pub iz_hi: usize,
    pub region: RestRegion2D,
    /// Sub-component used for this band (same id, filtered cells).
    pub band_component: RestMaterialComponent,
}

/// Planned Contour depths from actual remaining material (not a global AABB).
#[derive(Debug, Clone)]
pub struct ContourDepthPlan {
    pub bands: Vec<ContourDepthBand>,
    pub partitions: Vec<ContourZBandPartition>,
    pub face_z_mm: f64,
    pub floor_z_mm: f64,
    pub machining_depth_mm: f64,
    pub stepdown_hint_mm: f64,
    pub extract_ms: f64,
    pub notes: Vec<String>,
    pub reject: Option<&'static str>,
}

/// Parallel inset of a closed world polyline in the CutFrame XY plane.
///
/// `inset_mm > 0` shrinks the outer (CCW) contour. Uses [`offset_closed_xy_multi`]
/// — never centroid radial shrink. Empty / failed → `None` (caller must reject).
pub fn parallel_inset_outer_world(
    outer_world: &[DVec3],
    frame: &CutFrame,
    face_z: f64,
    inset_mm: f64,
) -> Option<Vec<DVec3>> {
    // Closed ring required (≥4 verts with first≈last). No artificial closure of open paths.
    if outer_world.len() < 4 || inset_mm < 0.0 {
        return None;
    }
    {
        let f = outer_world.first()?;
        let l = outer_world.last()?;
        if (*f - *l).length() > 1e-3 {
            return None;
        }
    }
    let mut xy: Vec<(f64, f64)> = outer_world
        .iter()
        .map(|p| {
            let l = frame.local(*p);
            (l.x, l.y)
        })
        .collect();
    if let (Some(a), Some(b)) = (xy.first().copied(), xy.last().copied()) {
        if (a.0 - b.0).hypot(a.1 - b.1) > 1e-6 {
            xy.push(a);
        }
    }
    let orig_area = signed_area(&xy).abs();
    if orig_area < 1e-2 {
        return None;
    }
    // Conservative: inset larger than half the AABB min extent cannot leave a safe wire.
    let (xmin, xmax, ymin, ymax) = aabb_xy(&xy)?;
    let min_extent = (xmax - xmin).min(ymax - ymin);
    if inset_mm > 0.5 * min_extent - 1e-6 {
        return None;
    }
    // Negative delta = inward for CCW rings in poly_offset.
    let rings = offset_closed_xy_multi(&xy, -inset_mm);
    let best = rings.into_iter().max_by(|a, b| {
        signed_area(a)
            .abs()
            .partial_cmp(&signed_area(b).abs())
            .unwrap_or(std::cmp::Ordering::Equal)
    })?;
    if best.len() < 4 {
        return None;
    }
    // Reject if area collapsed too far (absolute or relative).
    let new_area = signed_area(&best).abs();
    if new_area < 1e-2 || new_area < 0.05 * orig_area {
        return None;
    }
    let mut world: Vec<DVec3> = best
        .iter()
        .map(|(x, y)| {
            let w = frame.world(DVec3::new(*x, *y, 0.0));
            DVec3::new(w.x, w.y, face_z)
        })
        .collect();
    if let (Some(f), Some(l)) = (world.first().copied(), world.last().copied()) {
        if (f - l).length() > 1e-6 {
            world.push(f);
        }
    }
    Some(world)
}

/// Parallel keep-out grow for an inner (CW) island ring. Positive grow in XY.
pub fn parallel_grow_inner_world(
    inner_world: &[DVec3],
    frame: &CutFrame,
    face_z: f64,
    grow_mm: f64,
) -> Option<Vec<DVec3>> {
    if inner_world.len() < 4 || grow_mm < 0.0 {
        return None;
    }
    {
        let f = inner_world.first()?;
        let l = inner_world.last()?;
        if (*f - *l).length() > 1e-3 {
            return None;
        }
    }
    let mut xy: Vec<(f64, f64)> = inner_world
        .iter()
        .map(|p| {
            let l = frame.local(*p);
            (l.x, l.y)
        })
        .collect();
    if let (Some(a), Some(b)) = (xy.first().copied(), xy.last().copied()) {
        if (a.0 - b.0).hypot(a.1 - b.1) > 1e-6 {
            xy.push(a);
        }
    }
    // Inner is CW (negative area). Growing the keep-out = offset that expands the hole
    // in material terms → for CW ring, positive delta grows the hole (poly_offset sign).
    let rings = offset_closed_xy_multi(&xy, grow_mm.abs());
    let best = rings.into_iter().max_by(|a, b| {
        signed_area(a)
            .abs()
            .partial_cmp(&signed_area(b).abs())
            .unwrap_or(std::cmp::Ordering::Equal)
    })?;
    if best.len() < 4 {
        return None;
    }
    let mut world: Vec<DVec3> = best
        .iter()
        .map(|(x, y)| {
            let w = frame.world(DVec3::new(*x, *y, 0.0));
            DVec3::new(w.x, w.y, face_z)
        })
        .collect();
    if let (Some(f), Some(l)) = (world.first().copied(), world.last().copied()) {
        if (f - l).length() > 1e-6 {
            world.push(f);
        }
    }
    Some(world)
}

/// Partition component cells into Z-bands from authoritative occupancy indices.
///
/// - Empty iz gaps always split bands.
/// - Adjacent occupied iz merge only if XY-column IoU ≥ [`Z_BAND_MERGE_IOU`].
pub fn partition_z_bands(
    comp: &RestMaterialComponent,
    rest: &RestVolume3D,
) -> Vec<ContourZBandPartition> {
    let cell = rest.cell_size();
    let hz = cell.z.max(1e-9);
    let plane = rest.nx * rest.ny;

    let mut by_iz: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for &lin in &comp.cell_indices {
        let iz = lin / plane;
        by_iz.entry(iz).or_default().push(lin);
    }
    if by_iz.is_empty() {
        return Vec::new();
    }

    let iz_list: Vec<usize> = by_iz.keys().copied().collect();
    let mut bands: Vec<ContourZBandPartition> = Vec::new();
    let mut cur_lo = iz_list[0];
    let mut cur_hi = iz_list[0];
    let mut cur_cells = by_iz.get(&iz_list[0]).cloned().unwrap_or_default();
    let mut cur_cols = xy_columns(&cur_cells, rest);
    let mut notes = Vec::new();
    let mut next_id = 1u32;

    for &iz in &iz_list[1..] {
        let gap = iz > cur_hi + 1;
        let layer_cells = by_iz.get(&iz).cloned().unwrap_or_default();
        let layer_cols = xy_columns(&layer_cells, rest);
        let iou = column_iou(&cur_cols, &layer_cols);
        if gap {
            notes.push(t!("rest.contour.z_gap", from = cur_hi, to = iz));
            bands.push(finish_partition(
                next_id,
                cur_lo,
                cur_hi,
                &cur_cells,
                rest,
                hz,
                notes.clone(),
            ));
            next_id += 1;
            notes.clear();
            cur_lo = iz;
            cur_hi = iz;
            cur_cells = layer_cells;
            cur_cols = layer_cols;
            continue;
        }
        if iou + 1e-9 >= Z_BAND_MERGE_IOU {
            notes.push(t!(
                "rest.contour.merge",
                iz = iz,
                iou = format!("{iou:.2}"),
                limit = Z_BAND_MERGE_IOU
            ));
            cur_hi = iz;
            cur_cells.extend(layer_cells);
            // Union columns for subsequent IoU (against growing footprint).
            cur_cols.extend(layer_cols);
        } else {
            notes.push(t!(
                "rest.contour.split",
                from = cur_hi,
                to = iz,
                iou = format!("{iou:.2}"),
                limit = Z_BAND_MERGE_IOU
            ));
            bands.push(finish_partition(
                next_id,
                cur_lo,
                cur_hi,
                &cur_cells,
                rest,
                hz,
                notes.clone(),
            ));
            next_id += 1;
            notes.clear();
            cur_lo = iz;
            cur_hi = iz;
            cur_cells = layer_cells;
            cur_cols = layer_cols;
        }
    }
    bands.push(finish_partition(
        next_id, cur_lo, cur_hi, &cur_cells, rest, hz, notes,
    ));
    bands
}

fn finish_partition(
    band_id: u32,
    iz_lo: usize,
    iz_hi: usize,
    cells: &[usize],
    rest: &RestVolume3D,
    hz: f64,
    merge_notes: Vec<String>,
) -> ContourZBandPartition {
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for &lin in cells {
        let iz = lin / (rest.nx * rest.ny);
        let iy = (lin % (rest.nx * rest.ny)) / rest.nx;
        let ix = lin % rest.nx;
        let c = rest.cell_center(ix, iy, iz);
        z_min = z_min.min(c.z - 0.5 * hz);
        z_max = z_max.max(c.z + 0.5 * hz);
    }
    if !z_min.is_finite() {
        z_min = 0.0;
        z_max = 0.0;
    }
    ContourZBandPartition {
        band_id,
        iz_lo,
        iz_hi,
        z_min_mm: z_min,
        z_max_mm: z_max,
        cell_indices: cells.to_vec(),
        cell_count: cells.len(),
        merge_notes,
    }
}

fn xy_columns(cells: &[usize], rest: &RestVolume3D) -> HashSet<(usize, usize)> {
    let plane = rest.nx * rest.ny;
    let mut s = HashSet::new();
    for &lin in cells {
        let rem = lin % plane;
        let iy = rem / rest.nx;
        let ix = rem % rest.nx;
        s.insert((ix, iy));
    }
    s
}

fn column_iou(a: &HashSet<(usize, usize)>, b: &HashSet<(usize, usize)>) -> f64 {
    if a.is_empty() && b.is_empty() {
        return 1.0;
    }
    let inter = a.intersection(b).count() as f64;
    let union = a.union(b).count() as f64;
    if union < 1e-9 { 0.0 } else { inter / union }
}

/// Build a component view restricted to `cells` (same id/fingerprint).
pub fn component_for_cells(
    parent: &RestMaterialComponent,
    cells: &[usize],
    rest: &RestVolume3D,
) -> RestMaterialComponent {
    let cell = rest.cell_size();
    let cell_vol = rest.cell_volume_mm3();
    let mut min = DVec3::splat(f64::INFINITY);
    let mut max = DVec3::splat(f64::NEG_INFINITY);
    let mut sum = DVec3::ZERO;
    for &lin in cells {
        let plane = rest.nx * rest.ny;
        let iz = lin / plane;
        let rem = lin % plane;
        let iy = rem / rest.nx;
        let ix = rem % rest.nx;
        let c = rest.cell_center(ix, iy, iz);
        let half = cell * 0.5;
        min = min.min(c - half);
        max = max.max(c + half);
        sum += c;
    }
    let n = cells.len().max(1) as f64;
    RestMaterialComponent {
        id: parent.id,
        cell_count: cells.len(),
        volume_mm3: cells.len() as f64 * cell_vol,
        bounds: Aabb { min, max },
        centroid: sum / n,
        principal_extent: (max - min).max(DVec3::splat(1e-6)),
        z_min: min.z,
        z_max: max.z,
        min_clearance_mm: parent.min_clearance_mm,
        source_fingerprint: parent.source_fingerprint.clone(),
        cell_indices: cells.to_vec(),
        connectivity: parent.connectivity,
    }
}

/// Depth / multi-band plan: one [`ContourDepthBand`] per occupancy Z-band.
pub fn plan_contour_depths(
    comp: &RestMaterialComponent,
    rest: &RestVolume3D,
    frame: &CutFrame,
    cell_z_floor_skin: f64,
) -> ContourDepthPlan {
    let t0 = Instant::now();
    let mut notes = Vec::new();
    let cell = rest.cell_size();
    let hz = cell.z.max(1e-9);
    let partitions = partition_z_bands(comp, rest);
    if partitions.is_empty() {
        return ContourDepthPlan {
            bands: Vec::new(),
            partitions,
            face_z_mm: comp.z_max,
            floor_z_mm: comp.z_min,
            machining_depth_mm: 0.0,
            stepdown_hint_mm: hz,
            extract_ms: t0.elapsed().as_secs_f64() * 1000.0,
            notes: vec![t!("rest.contour.no_cells").into()],
            reject: Some(t!("rest.contour.empty_rest")),
        };
    }

    notes.push(t!(
        "rest.contour.partition",
        n = partitions.len(),
        limit = Z_BAND_MERGE_IOU
    ));
    let floor_skin = cell_z_floor_skin.max(0.0);
    let mut bands = Vec::new();
    for p in &partitions {
        notes.extend(p.merge_notes.iter().cloned());
        let slice = component_for_cells(comp, &p.cell_indices, rest);
        // Frame origin at band top so silhouette is in-band.
        let band_frame = CutFrame::from_approach(
            DVec3::new(slice.centroid.x, slice.centroid.y, p.z_max_mm),
            frame.z,
        );
        let region = extract_rest_region(&slice, rest, &band_frame);
        notes.push(t!(
            "rest.contour.band",
            band = p.band_id,
            lo = p.iz_lo,
            hi = p.iz_hi,
            zmin = format!("{:.2}", p.z_min_mm),
            zmax = format!("{:.2}", p.z_max_mm),
            cells = p.cell_count,
            status = region.status.label_de()
        ));
        notes.extend(region.notes.iter().cloned());
        let floor_z = (p.z_min_mm + floor_skin).min(p.z_max_mm);
        bands.push(ContourDepthBand {
            band_id: p.band_id,
            z_min_mm: floor_z,
            z_max_mm: p.z_max_mm,
            cell_count: p.cell_count,
            iz_lo: p.iz_lo,
            iz_hi: p.iz_hi,
            region,
            band_component: slice,
        });
    }

    // Summary face/floor: topmost band face, bottommost floor (documentation).
    let face_z = bands
        .iter()
        .map(|b| b.z_max_mm)
        .fold(f64::NEG_INFINITY, f64::max);
    let floor_z = bands
        .iter()
        .map(|b| b.z_min_mm)
        .fold(f64::INFINITY, f64::min);
    let depth = (face_z - floor_z).max(0.0);

    let any_valid = bands.iter().any(|b| b.region.status.is_valid());
    let reject = if !any_valid {
        Some(t!("rest.contour.no_valid_band"))
    } else if depth < 0.25 && bands.len() == 1 {
        Some(t!("rest.contour.depth_low"))
    } else {
        None
    };

    ContourDepthPlan {
        bands,
        partitions: partitions.clone(),
        face_z_mm: face_z,
        floor_z_mm: floor_z,
        machining_depth_mm: depth,
        stepdown_hint_mm: hz.max(0.5),
        extract_ms: t0.elapsed().as_secs_f64() * 1000.0,
        notes,
        reject,
    }
}

/// Summarize topology counts for reports / tests.
pub fn topology_counts(region: &RestRegion2D) -> (usize, usize, usize) {
    let outer = if region.outer.len() >= 3 { 1 } else { 0 };
    let inners = region.inners.len();
    (outer, inners, inners)
}

fn signed_area(poly: &[(f64, f64)]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    for i in 0..poly.len() - 1 {
        a += poly[i].0 * poly[i + 1].1 - poly[i + 1].0 * poly[i].1;
    }
    a * 0.5
}

fn aabb_xy(poly: &[(f64, f64)]) -> Option<(f64, f64, f64, f64)> {
    if poly.is_empty() {
        return None;
    }
    let mut xmin = f64::INFINITY;
    let mut xmax = f64::NEG_INFINITY;
    let mut ymin = f64::INFINITY;
    let mut ymax = f64::NEG_INFINITY;
    for &(x, y) in poly {
        xmin = xmin.min(x);
        xmax = xmax.max(x);
        ymin = ymin.min(y);
        ymax = ymax.max(y);
    }
    Some((xmin, xmax, ymin, ymax))
}

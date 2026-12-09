//! Rest-component silhouettes from actual RemainingMaterial cells (not AABB).
//!
//! Phase 13.3: outer + inner contour extraction with topology validation.

use crate::cam::cut_frame::CutFrame;
use crate::cam::rest_machining::components::RestMaterialComponent;
use crate::cam::rest_volume3d::RestVolume3D;
use glam::DVec3;
use std::collections::HashMap;
use std::time::Instant;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PocketContourStatus {
    PocketGeometryValid,
    PocketGeometryOpen,
    PocketGeometrySelfIntersecting,
    PocketTopologyInvalid,
    PocketGeometryInsufficient,
}

impl PocketContourStatus {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::PocketGeometryValid => t!("rest.silhouette.valid"),
            Self::PocketGeometryOpen => t!("rest.silhouette.open"),
            Self::PocketGeometrySelfIntersecting => t!("rest.silhouette.self_intersecting"),
            Self::PocketTopologyInvalid => t!("rest.silhouette.topology"),
            Self::PocketGeometryInsufficient => t!("rest.silhouette.insufficient"),
        }
    }

    pub fn is_valid(self) -> bool {
        matches!(self, Self::PocketGeometryValid)
    }
}

/// 2D region in a CutFrame derived from the RemainingMaterial cell set.
#[derive(Debug, Clone)]
pub struct RestRegion2D {
    pub outer: Vec<DVec3>,
    pub inners: Vec<Vec<DVec3>>,
    pub status: PocketContourStatus,
    pub notes: Vec<String>,
    pub extract_ms: f64,
    /// Signed area of outer loop in cut-XY (mm²); sign encodes orientation.
    #[cfg_attr(not(test), allow(dead_code))]
    pub outer_area_mm2: f64,
    pub concave: bool,
    pub fill_factor: f64,
}

impl RestRegion2D {
    pub fn has_inners(&self) -> bool {
        !self.inners.is_empty()
    }
}

/// Extract outer + inner contours from the cell column mask in `frame`.
pub fn extract_rest_region(
    comp: &RestMaterialComponent,
    rest: &RestVolume3D,
    frame: &CutFrame,
) -> RestRegion2D {
    let t0 = Instant::now();
    let mut notes = Vec::new();
    let (mask, x0, y0, mx, my) = column_mask(comp, rest, frame);
    if mx == 0 || my == 0 {
        return RestRegion2D {
            outer: Vec::new(),
            inners: Vec::new(),
            status: PocketContourStatus::PocketGeometryInsufficient,
            notes: vec![t!("rest.silhouette.empty_mask").into()],
            extract_ms: t0.elapsed().as_secs_f64() * 1000.0,
            outer_area_mm2: 0.0,
            concave: false,
            fill_factor: 0.0,
        };
    }

    let cell = rest.cell_size();
    let hx = cell.x;
    let hy = cell.y;
    let edges = outline_edges(&mask, mx, my);
    let loops_grid = extract_all_loops(&edges);
    notes.push(format!(
        "mask={mx}x{my} edges={} loops={}",
        edges.len(),
        loops_grid.len()
    ));
    if loops_grid.is_empty() {
        return RestRegion2D {
            outer: Vec::new(),
            inners: Vec::new(),
            status: PocketContourStatus::PocketGeometryInsufficient,
            notes: vec![t!("rest.silhouette.no_loops").into()],
            extract_ms: t0.elapsed().as_secs_f64() * 1000.0,
            outer_area_mm2: 0.0,
            concave: false,
            fill_factor: 0.0,
        };
    }

    // Convert grid loops → cut-local mm, then world.
    let mut loops_xy: Vec<Vec<(f64, f64)>> = loops_grid
        .iter()
        .map(|loop_g| {
            loop_g
                .iter()
                .map(|(gx, gy)| (x0 + *gx as f64 * hx, y0 + *gy as f64 * hy))
                .collect()
        })
        .collect();

    // Areas and pick outer = max |area|.
    let mut areas: Vec<f64> = loops_xy.iter().map(|l| signed_area_xy(l)).collect();
    let mut outer_idx = 0usize;
    let mut best = 0.0;
    for (i, a) in areas.iter().enumerate() {
        if a.abs() > best {
            best = a.abs();
            outer_idx = i;
        }
    }
    // Orient outer CCW (positive area).
    if areas[outer_idx] < 0.0 {
        loops_xy[outer_idx].reverse();
        areas[outer_idx] = -areas[outer_idx];
    }
    let outer_xy = loops_xy[outer_idx].clone();
    let outer_area = areas[outer_idx];

    // Inners: other loops whose centroid lies inside outer; orient CW (negative).
    let mut inners_xy = Vec::new();
    for (i, loop_xy) in loops_xy.iter().enumerate() {
        if i == outer_idx {
            continue;
        }
        let c = centroid_xy(loop_xy);
        if !point_in_poly(c.0, c.1, &outer_xy) {
            notes.push(t!("rest.silhouette.loop_outside", i = i));
            continue;
        }
        let mut inner = loop_xy.clone();
        if signed_area_xy(&inner) > 0.0 {
            inner.reverse();
        }
        inners_xy.push(inner);
    }

    let bb_area = comp.principal_extent.x * comp.principal_extent.y;
    let footprint = comp.cell_count as f64 * hx * hy;
    let fill_factor = if bb_area > 1e-9 {
        footprint / bb_area
    } else {
        0.0
    };
    let concave = is_concave_xy(&outer_xy);

    let (status, topo_notes) = validate_topology(&outer_xy, &inners_xy);
    notes.extend(topo_notes);

    let outer = xy_to_world(&outer_xy, frame);
    let inners: Vec<Vec<DVec3>> = inners_xy.iter().map(|l| xy_to_world(l, frame)).collect();

    RestRegion2D {
        outer,
        inners,
        status,
        notes,
        extract_ms: t0.elapsed().as_secs_f64() * 1000.0,
        outer_area_mm2: outer_area,
        concave,
        fill_factor,
    }
}

fn xy_to_world(loop_xy: &[(f64, f64)], frame: &CutFrame) -> Vec<DVec3> {
    let mut world: Vec<DVec3> = loop_xy
        .iter()
        .map(|(x, y)| frame.world(DVec3::new(*x, *y, 0.0)))
        .collect();
    if let (Some(f), Some(l)) = (world.first().copied(), world.last().copied()) {
        if (f - l).length() > 1e-9 {
            world.push(f);
        }
    }
    world
}

fn validate_topology(
    outer: &[(f64, f64)],
    inners: &[Vec<(f64, f64)>],
) -> (PocketContourStatus, Vec<String>) {
    let mut notes = Vec::new();
    if outer.len() < 4 {
        // closed loop needs ≥3 segments → ≥4 points with close
        notes.push(t!("rest.silhouette.outer_short").into());
        return (PocketContourStatus::PocketGeometryInsufficient, notes);
    }
    if !is_closed_xy(outer) {
        notes.push(t!("rest.silhouette.outer_open").into());
        return (PocketContourStatus::PocketGeometryOpen, notes);
    }
    if has_degenerate_segments(outer) {
        notes.push(t!("rest.silhouette.outer_degenerate").into());
        return (PocketContourStatus::PocketTopologyInvalid, notes);
    }
    if self_intersects_xy(outer) {
        notes.push(t!("rest.silhouette.outer_self").into());
        return (PocketContourStatus::PocketGeometrySelfIntersecting, notes);
    }
    for (i, inner) in inners.iter().enumerate() {
        if inner.len() < 4 || !is_closed_xy(inner) {
            notes.push(t!("rest.silhouette.inner_open", i = i));
            return (PocketContourStatus::PocketGeometryOpen, notes);
        }
        if has_degenerate_segments(inner) {
            notes.push(t!("rest.silhouette.inner_degenerate", i = i));
            return (PocketContourStatus::PocketTopologyInvalid, notes);
        }
        if self_intersects_xy(inner) {
            notes.push(t!("rest.silhouette.inner_self", i = i));
            return (PocketContourStatus::PocketGeometrySelfIntersecting, notes);
        }
    }
    (PocketContourStatus::PocketGeometryValid, notes)
}

fn is_closed_xy(poly: &[(f64, f64)]) -> bool {
    if poly.len() < 2 {
        return false;
    }
    let a = poly[0];
    let b = poly[poly.len() - 1];
    (a.0 - b.0).hypot(a.1 - b.1) < 1e-6
}

fn has_degenerate_segments(poly: &[(f64, f64)]) -> bool {
    for w in poly.windows(2) {
        if (w[0].0 - w[1].0).hypot(w[0].1 - w[1].1) < 1e-9 {
            return true;
        }
    }
    false
}

fn self_intersects_xy(poly: &[(f64, f64)]) -> bool {
    let n = if is_closed_xy(poly) {
        poly.len() - 1
    } else {
        poly.len()
    };
    if n < 4 {
        return false;
    }
    for i in 0..n {
        let a1 = poly[i];
        let a2 = poly[(i + 1) % n];
        for j in (i + 2)..n {
            if i == 0 && j == n - 1 {
                continue; // adjacent via close
            }
            let b1 = poly[j];
            let b2 = poly[(j + 1) % n];
            if segments_intersect(a1, a2, b1, b2) {
                return true;
            }
        }
    }
    false
}

fn segments_intersect(a1: (f64, f64), a2: (f64, f64), b1: (f64, f64), b2: (f64, f64)) -> bool {
    fn cross(o: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    }
    let d1 = cross(a1, a2, b1);
    let d2 = cross(a1, a2, b2);
    let d3 = cross(b1, b2, a1);
    let d4 = cross(b1, b2, a2);
    if ((d1 > 1e-12 && d2 < -1e-12) || (d1 < -1e-12 && d2 > 1e-12))
        && ((d3 > 1e-12 && d4 < -1e-12) || (d3 < -1e-12 && d4 > 1e-12))
    {
        return true;
    }
    false
}

fn signed_area_xy(poly: &[(f64, f64)]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    for i in 0..poly.len() - 1 {
        a += poly[i].0 * poly[i + 1].1 - poly[i + 1].0 * poly[i].1;
    }
    a * 0.5
}

fn centroid_xy(poly: &[(f64, f64)]) -> (f64, f64) {
    let n = if is_closed_xy(poly) {
        poly.len() - 1
    } else {
        poly.len()
    };
    if n == 0 {
        return (0.0, 0.0);
    }
    let (mut sx, mut sy) = (0.0, 0.0);
    for p in poly.iter().take(n) {
        sx += p.0;
        sy += p.1;
    }
    (sx / n as f64, sy / n as f64)
}

fn point_in_poly(x: f64, y: f64, poly: &[(f64, f64)]) -> bool {
    let n = if is_closed_xy(poly) {
        poly.len() - 1
    } else {
        poly.len()
    };
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = poly[i];
        let (xj, yj) = poly[j];
        if ((yi > y) != (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi + 1e-30) + xi) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn is_concave_xy(poly: &[(f64, f64)]) -> bool {
    let n = if is_closed_xy(poly) {
        poly.len() - 1
    } else {
        poly.len()
    };
    if n < 4 {
        return false;
    }
    let mut sign = 0i32;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let c = poly[(i + 2) % n];
        let cross = (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0);
        let s = if cross > 1e-9 {
            1
        } else if cross < -1e-9 {
            -1
        } else {
            0
        };
        if s == 0 {
            continue;
        }
        if sign == 0 {
            sign = s;
        } else if s != sign {
            return true;
        }
    }
    false
}

/// Occupied (ix,iy) columns in cut-local grid indices, plus origin (x0,y0) in cut mm.
///
/// Uses a **single dominant Z-layer** of the component so remaining stock above an
/// island does not fill the island hole in the 2D mask (Phase 13.3).
fn column_mask(
    comp: &RestMaterialComponent,
    rest: &RestVolume3D,
    frame: &CutFrame,
) -> (Vec<bool>, f64, f64, usize, usize) {
    let cell = rest.cell_size();
    let hx = cell.x.max(1e-9);
    let hy = cell.y.max(1e-9);

    // Build per-iz XY sets. Prefer a slice that is porous (pocket around island)
    // over the densest top-of-stock slab that fills holes.
    let mut per_z: HashMap<usize, Vec<(i32, i32)>> = HashMap::new();
    for &lin in &comp.cell_indices {
        let (ix, iy, iz) = decode(lin, rest.nx, rest.ny);
        let c = rest.cell_center(ix, iy, iz);
        let l = frame.local(c);
        let jx = (l.x / hx).floor() as i32;
        let jy = (l.y / hy).floor() as i32;
        per_z.entry(iz).or_default().push((jx, jy));
    }
    if per_z.is_empty() {
        return (Vec::new(), 0.0, 0.0, 0, 0);
    }
    let max_n = per_z.values().map(|v| v.len()).max().unwrap_or(0);
    let slice_iz = per_z
        .iter()
        .filter(|(_, pts)| pts.len() * 5 >= max_n) // ≥20% of peak
        .map(|(iz, pts)| {
            let min_x = pts.iter().map(|p| p.0).min().unwrap();
            let max_x = pts.iter().map(|p| p.0).max().unwrap();
            let min_y = pts.iter().map(|p| p.1).min().unwrap();
            let max_y = pts.iter().map(|p| p.1).max().unwrap();
            let area = ((max_x - min_x + 1) * (max_y - min_y + 1)).max(1) as f64;
            // Unique columns.
            let mut uniq = pts.clone();
            uniq.sort_unstable();
            uniq.dedup();
            let fill = uniq.len() as f64 / area;
            (*iz, fill, uniq.len())
        })
        // Lowest fill among substantial layers (favours rings); tie → more cells.
        .min_by(|a, b| {
            a.1.partial_cmp(&b.1)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then(b.2.cmp(&a.2))
        })
        .map(|(iz, _, _)| iz);

    let mut ixs = Vec::new();
    let mut iys = Vec::new();
    if let Some(want) = slice_iz {
        if let Some(pts) = per_z.get(&want) {
            for &(jx, jy) in pts {
                ixs.push(jx);
                iys.push(jy);
            }
        }
    }
    if ixs.is_empty() {
        return (Vec::new(), 0.0, 0.0, 0, 0);
    }
    let min_x = *ixs.iter().min().unwrap();
    let max_x = *ixs.iter().max().unwrap();
    let min_y = *iys.iter().min().unwrap();
    let max_y = *iys.iter().max().unwrap();
    let mx = (max_x - min_x + 1) as usize;
    let my = (max_y - min_y + 1) as usize;
    let mut mask = vec![false; mx * my];
    for (&ix, &iy) in ixs.iter().zip(iys.iter()) {
        let jx = (ix - min_x) as usize;
        let jy = (iy - min_y) as usize;
        mask[jx + jy * mx] = true;
    }
    let x0 = min_x as f64 * hx;
    let y0 = min_y as f64 * hy;
    (mask, x0, y0, mx, my)
}

fn outline_edges(mask: &[bool], mx: usize, my: usize) -> Vec<((i32, i32), (i32, i32))> {
    let mut edges = Vec::new();
    let occupied = |x: i32, y: i32| -> bool {
        if x < 0 || y < 0 || x >= mx as i32 || y >= my as i32 {
            return false;
        }
        mask[x as usize + y as usize * mx]
    };
    for y in 0..my as i32 {
        for x in 0..mx as i32 {
            if !occupied(x, y) {
                continue;
            }
            if !occupied(x - 1, y) {
                edges.push(((x, y), (x, y + 1)));
            }
            if !occupied(x + 1, y) {
                edges.push(((x + 1, y), (x + 1, y + 1)));
            }
            if !occupied(x, y - 1) {
                edges.push(((x, y), (x + 1, y)));
            }
            if !occupied(x, y + 1) {
                edges.push(((x, y + 1), (x + 1, y + 1)));
            }
        }
    }
    edges
}

/// Extract all closed edge loops (grid vertices).
fn extract_all_loops(edges: &[((i32, i32), (i32, i32))]) -> Vec<Vec<(i32, i32)>> {
    if edges.is_empty() {
        return Vec::new();
    }
    let mut adj: HashMap<(i32, i32), Vec<(i32, i32)>> = HashMap::new();
    let mut remaining: HashMap<((i32, i32), (i32, i32)), usize> = HashMap::new();
    for &(a, b) in edges {
        adj.entry(a).or_default().push(b);
        adj.entry(b).or_default().push(a);
        let key = canon_edge(a, b);
        *remaining.entry(key).or_default() += 1;
    }

    let mut loops = Vec::new();
    while let Some((&start_edge, _)) = remaining.iter().find(|(_, c)| **c > 0) {
        let start = start_edge.0;
        let mut path = vec![start];
        let mut prev = start;
        // Pick a neighbour still connected.
        let Some(&cur0) = adj.get(&start).and_then(|n| {
            n.iter()
                .find(|&&nxt| remaining.get(&canon_edge(start, nxt)).copied().unwrap_or(0) > 0)
        }) else {
            break;
        };
        // Consume first edge.
        consume_edge(&mut remaining, start, cur0);
        let mut cur = cur0;
        path.push(cur);
        let mut guard = 0;
        while cur != start && guard < edges.len() + 4 {
            guard += 1;
            let nbrs = adj.get(&cur).cloned().unwrap_or_default();
            let next = nbrs.into_iter().find(|&n| {
                n != prev && remaining.get(&canon_edge(cur, n)).copied().unwrap_or(0) > 0
            });
            let Some(next) = next else {
                break;
            };
            consume_edge(&mut remaining, cur, next);
            prev = cur;
            cur = next;
            path.push(cur);
        }
        if path.len() >= 4 {
            loops.push(path);
        } else {
            // Avoid infinite loop on junk.
            if remaining.values().all(|&c| c == 0) {
                break;
            }
            // Drop a stuck edge.
            if let Some(k) = remaining.iter().find(|(_, c)| **c > 0).map(|(k, _)| *k) {
                remaining.insert(k, 0);
            } else {
                break;
            }
        }
    }
    loops
}

fn canon_edge(a: (i32, i32), b: (i32, i32)) -> ((i32, i32), (i32, i32)) {
    if a <= b { (a, b) } else { (b, a) }
}

fn consume_edge(
    remaining: &mut HashMap<((i32, i32), (i32, i32)), usize>,
    a: (i32, i32),
    b: (i32, i32),
) {
    let key = canon_edge(a, b);
    if let Some(c) = remaining.get_mut(&key) {
        *c = c.saturating_sub(1);
    }
}

fn decode(linear: usize, nx: usize, ny: usize) -> (usize, usize, usize) {
    let plane = nx * ny;
    let iz = linear / plane;
    let rem = linear % plane;
    let iy = rem / nx;
    let ix = rem % nx;
    (ix, iy, iz)
}

/// Pocket outer safety inset before the planner's additional −R.
///
/// Chain: Remaining silhouette → erode E → Pocket feature → planner −R → tool
/// centre → envelope = centre⊕R. E = R + full cell pad keeps the edge ≈1 cell
/// inside the Remaining outline after the planner inset, without adopting the
/// StockClearing Face lead of 2R (see `safe_erode_mm`).
pub fn pocket_safe_outer_erode_mm(tool_diameter_mm: f64, rest: &RestVolume3D) -> f64 {
    let r = (tool_diameter_mm * 0.5).max(0.0);
    let cell = rest.cell_size();
    let pad = cell.x.max(cell.y);
    r + pad
}

/// Contour rest inset before the planner's outward `+R` offset.
///
/// Contour planner (`contour_pass`): `offset_closed_xy(+R)` places the tool
/// **centre** outside the feature wire. Cutting envelope = centre ⊕ R reaches
/// another R outward from that path. Feeding the Remaining silhouette raw would
/// therefore carve up to ~2R into whatever lies outside Remaining (often
/// CorrectMaterial).
///
/// Contour-specific chain (not Pocket −R, not StockClearing Face-+R reuse):
/// ```text
/// Remaining outer S
///   → inset E = 2R + ½·cell   (this function)
///   → Contour feature wire F
///   → planner +R               (tool centre ≈ S − R − ½cell)
///   → envelope ⊕ R             (outer edge ≈ S − ½cell)
/// ```
/// Numerically E equals StockClearing's `safe_erode_mm` for the same Ø, but the
/// geometric reason is Contour's **outward** centre offset, not Face-region +R.
pub fn contour_safe_inset_mm(tool_diameter_mm: f64, rest: &RestVolume3D) -> f64 {
    let r = (tool_diameter_mm * 0.5).max(0.0);
    let cell = rest.cell_size();
    let pad = 0.5 * cell.x.max(cell.y);
    2.0 * r + pad
}

/// Grow an island/inner keep-out polygon away from its centroid.
pub fn expand_boundary_from_centroid(
    boundary: &[DVec3],
    centroid: DVec3,
    expand_mm: f64,
) -> Vec<DVec3> {
    if expand_mm <= 1e-9 || boundary.len() < 3 {
        return boundary.to_vec();
    }
    let mut out = Vec::with_capacity(boundary.len());
    for p in boundary {
        let d = *p - centroid;
        let len = d.length();
        if len < 1e-9 {
            continue;
        }
        out.push(centroid + d * ((len + expand_mm) / len));
    }
    if out.len() >= 3 {
        if let (Some(f), Some(l)) = (out.first().copied(), out.last().copied()) {
            if (f - l).length() > 1e-6 {
                out.push(f);
            }
        }
        out
    } else {
        Vec::new()
    }
}

#[cfg(test)]
mod loop_tests {
    use super::*;

    #[test]
    fn ring_mask_yields_outer_and_inner() {
        // 5×5 ring: border occupied, centre empty.
        let mx = 5usize;
        let my = 5usize;
        let mut mask = vec![false; mx * my];
        for y in 0..my {
            for x in 0..mx {
                if x == 0 || y == 0 || x == mx - 1 || y == my - 1 {
                    mask[x + y * mx] = true;
                }
            }
        }
        let edges = outline_edges(&mask, mx, my);
        let loops = extract_all_loops(&edges);
        assert!(
            loops.len() >= 2,
            "ring must produce ≥2 loops, got {} (edges={})",
            loops.len(),
            edges.len()
        );
    }
}

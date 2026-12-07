//! Phase 14.32.3 — adaptive distance-transform ridge clearance (MA approximation).
//!
//! Extends the 14.32.2 DT-ridge with local spatial refinement and a documented
//! conservative error bound. No second clearance engine.

use crate::cam::material_side::VOID_RADIAL_MARGIN_MM;
use crate::geometry::bounding_box::Aabb;

use super::region::{PocketIsland, PocketRegion};

/// Wall-to-wall free width: Ø + margin both sides. Keepouts bake r+margin once.
pub fn required_free_width_mm(tool_diameter_mm: f64) -> f64 {
    tool_diameter_mm.max(0.0) + 2.0 * VOID_RADIAL_MARGIN_MM
}

/// Conservative contour chord error for polyline outer [mm].
pub const CONTOUR_CHORD_ERR_MM: f64 = 0.05;
pub const MIN_CELL_MM: f64 = 0.15;
pub const MAX_REFINE_LEVEL: u32 = 3;
pub const MAX_REFINE_SAMPLES: usize = 2000;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AccessClass {
    Accessible,
    Restricted,
    Inaccessible,
    Uncertain,
}

impl AccessClass {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Accessible => t!("pocket.access.accessible"),
            Self::Restricted => t!("pocket.access.restricted"),
            Self::Inaccessible => t!("pocket.access.inaccessible"),
            Self::Uncertain => t!("pocket.access.uncertain"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClearanceMethod {
    /// Adaptive discrete DT + ridge (MA approximation).
    AdaptiveDistanceTransformRidge,
}

impl ClearanceMethod {
    pub fn label(self) -> &'static str {
        match self {
            Self::AdaptiveDistanceTransformRidge => "Adaptive-DT-Ridge",
        }
    }
}

#[derive(Debug, Clone)]
pub struct NarrowPassage {
    pub x: f64,
    pub y: f64,
    pub free_width_mm: f64,
}

#[derive(Debug, Clone)]
pub struct ClearanceErrorBound {
    pub cell_diag_mm: f64,
    pub contour_chord_mm: f64,
    pub combined_mm: f64,
}

#[derive(Debug, Clone)]
pub struct ClearanceEval {
    pub access: AccessClass,
    pub min_free_width_mm: f64,
    pub max_free_width_mm: f64,
    /// Conservative lower bound used for Accessible gate.
    pub clearance_lower_bound_mm: f64,
    pub required_free_width_mm: f64,
    pub tool_diameter_mm: f64,
    pub safety_margin_mm: f64,
    pub method: ClearanceMethod,
    pub grid_cell_mm: f64,
    pub finest_cell_mm: f64,
    pub error_bound: ClearanceErrorBound,
    pub ridge_samples: usize,
    pub free_samples: usize,
    pub refine_samples: usize,
    pub refine_levels_used: u32,
    pub passages: Vec<NarrowPassage>,
    pub notes: Vec<String>,
}

fn dist_point_seg(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let ab = (b.0 - a.0, b.1 - a.1);
    let ap = (p.0 - a.0, p.1 - a.1);
    let ab2 = ab.0 * ab.0 + ab.1 * ab.1;
    if ab2 < 1e-18 {
        return ap.0.hypot(ap.1);
    }
    let t = ((ap.0 * ab.0 + ap.1 * ab.1) / ab2).clamp(0.0, 1.0);
    let q = (a.0 + t * ab.0, a.1 + t * ab.1);
    (p.0 - q.0).hypot(p.1 - q.1)
}

fn dist_point_poly_boundary(p: (f64, f64), poly: &[(f64, f64)]) -> f64 {
    if poly.len() < 2 {
        return f64::INFINITY;
    }
    let mut best = f64::INFINITY;
    for w in poly.windows(2) {
        best = best.min(dist_point_seg(p, w[0], w[1]));
    }
    if let (Some(&a), Some(&b)) = (poly.first(), poly.last()) {
        if (a.0 - b.0).hypot(a.1 - b.1) > 1e-9 {
            best = best.min(dist_point_seg(p, b, a));
        }
    }
    best
}

fn point_in_poly(p: (f64, f64), poly: &[(f64, f64)]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let pi = poly[i];
        let pj = poly[j];
        if ((pi.1 > p.1) != (pj.1 > p.1))
            && (p.0 < (pj.0 - pi.0) * (p.1 - pi.1) / (pj.1 - pi.1 + 1e-30) + pi.0)
        {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn outer_poly_xy(pocket: &PocketRegion) -> Option<Vec<(f64, f64)>> {
    if pocket.outer_polyline.len() >= 3 {
        let pts: Vec<_> = pocket.outer_polyline.iter().map(|p| (p.x, p.y)).collect();
        if pts.iter().any(|p| !p.0.is_finite() || !p.1.is_finite()) {
            return None;
        }
        return Some(pts);
    }
    None
}

fn clearance_radius_at(p: (f64, f64), outer: &[(f64, f64)], islands: &[PocketIsland]) -> f64 {
    let mut d = dist_point_poly_boundary(p, outer);
    for isl in islands {
        if !isl.center.x.is_finite() || !isl.radius.is_finite() {
            return f64::NAN;
        }
        let gap = (p.0 - isl.center.x).hypot(p.1 - isl.center.y) - isl.radius;
        d = d.min(gap);
    }
    d
}

fn inside_island(p: (f64, f64), islands: &[PocketIsland]) -> bool {
    for isl in islands {
        let dx = p.0 - isl.center.x;
        let dy = p.1 - isl.center.y;
        if dx * dx + dy * dy <= isl.radius * isl.radius + 1e-9 {
            return true;
        }
    }
    false
}

#[derive(Clone)]
struct Sample {
    x: f64,
    y: f64,
    dist: f64,
    cell: f64,
    level: u32,
}

fn uncertain_eval(required: f64, tool_d: f64, margin: f64, notes: Vec<String>) -> ClearanceEval {
    ClearanceEval {
        access: AccessClass::Uncertain,
        min_free_width_mm: 0.0,
        max_free_width_mm: 0.0,
        clearance_lower_bound_mm: 0.0,
        required_free_width_mm: required,
        tool_diameter_mm: tool_d,
        safety_margin_mm: margin,
        method: ClearanceMethod::AdaptiveDistanceTransformRidge,
        grid_cell_mm: 0.0,
        finest_cell_mm: 0.0,
        error_bound: ClearanceErrorBound {
            cell_diag_mm: 0.0,
            contour_chord_mm: CONTOUR_CHORD_ERR_MM,
            combined_mm: CONTOUR_CHORD_ERR_MM,
        },
        ridge_samples: 0,
        free_samples: 0,
        refine_samples: 0,
        refine_levels_used: 0,
        passages: Vec::new(),
        notes,
    }
}

/// Adaptive DT-ridge free-width evaluation.
pub fn evaluate_cluster_clearance(
    pocket: &PocketRegion,
    cluster: &Aabb,
    tool_diameter_mm: f64,
) -> ClearanceEval {
    let margin = VOID_RADIAL_MARGIN_MM;
    let required = required_free_width_mm(tool_diameter_mm);
    let mut notes = vec![format!(
        "method={}",
        ClearanceMethod::AdaptiveDistanceTransformRidge.label()
    )];

    if !pocket.boundary_from_polyline {
        return uncertain_eval(
            required,
            tool_diameter_mm,
            margin,
            vec![t!("pocket.clearance.no_outer").into()],
        );
    }
    let Some(outer) = outer_poly_xy(pocket) else {
        return uncertain_eval(
            required,
            tool_diameter_mm,
            margin,
            vec![t!("pocket.clearance.degenerate_outer").into()],
        );
    };

    for i in 0..pocket.islands.len() {
        for j in (i + 1)..pocket.islands.len() {
            let a = &pocket.islands[i];
            let b = &pocket.islands[j];
            let gap =
                (a.center.x - b.center.x).hypot(a.center.y - b.center.y) - a.radius - b.radius;
            if gap < 0.0 {
                notes.push(t!("pocket.clearance.islands_overlap", a = a.name, b = b.name));
            }
        }
    }

    let sx = (cluster.max.x - cluster.min.x).max(1e-3);
    let sy = (cluster.max.y - cluster.min.y).max(1e-3);
    let coarse = (tool_diameter_mm / 5.0).clamp(0.5, 2.5);
    let nx = ((sx / coarse).ceil() as usize).clamp(6, 32);
    let ny = ((sy / coarse).ceil() as usize).clamp(6, 32);
    let dx = sx / nx as f64;
    let dy = sy / ny as f64;
    let coarse_cell = dx.hypot(dy);

    let mut samples: Vec<Sample> = Vec::new();
    let mut refine_q: Vec<(f64, f64, f64, u32)> = Vec::new(); // cx,cy,cell,level
    let mut free_n = 0usize;

    for iy in 0..ny {
        for ix in 0..nx {
            let x = cluster.min.x + (ix as f64 + 0.5) * dx;
            let y = cluster.min.y + (iy as f64 + 0.5) * dy;
            let p = (x, y);
            if !point_in_poly(p, &outer) || inside_island(p, &pocket.islands) {
                continue;
            }
            let r = clearance_radius_at(p, &outer, &pocket.islands);
            if !r.is_finite() {
                return uncertain_eval(
                    required,
                    tool_diameter_mm,
                    margin,
                    vec![t!("pocket.clearance.unstable_distance").into()],
                );
            }
            let cell = coarse_cell;
            samples.push(Sample {
                x,
                y,
                dist: r.max(0.0),
                cell,
                level: 0,
            });
            free_n += 1;
            let w = 2.0 * r.max(0.0);
            // Refine near clearance boundary, obstacles, or passages.
            let near_bound = (w - required).abs() < tool_diameter_mm * 0.75;
            let near_obs = r < tool_diameter_mm;
            if near_bound || near_obs {
                refine_q.push((x, y, cell, 0));
            }
        }
    }

    if free_n == 0 {
        notes.push(t!("pocket.clearance.no_free_cells").into());
        return uncertain_eval(required, tool_diameter_mm, margin, notes);
    }

    let mut refine_samples = 0usize;
    let mut max_level = 0u32;
    let mut qi = 0usize;
    while qi < refine_q.len() && refine_samples < MAX_REFINE_SAMPLES {
        let (cx, cy, cell, level) = refine_q[qi];
        qi += 1;
        if level >= MAX_REFINE_LEVEL || cell * 0.5 < MIN_CELL_MM {
            continue;
        }
        let half = cell * 0.5;
        max_level = max_level.max(level + 1);
        for (ox, oy) in [(-0.25, -0.25), (0.25, -0.25), (-0.25, 0.25), (0.25, 0.25)] {
            let x = cx + ox * cell;
            let y = cy + oy * cell;
            let p = (x, y);
            if !point_in_poly(p, &outer) || inside_island(p, &pocket.islands) {
                continue;
            }
            let r = clearance_radius_at(p, &outer, &pocket.islands);
            if !r.is_finite() {
                return uncertain_eval(
                    required,
                    tool_diameter_mm,
                    margin,
                    vec![t!("pocket.clearance.refine_unstable").into()],
                );
            }
            samples.push(Sample {
                x,
                y,
                dist: r.max(0.0),
                cell: half,
                level: level + 1,
            });
            refine_samples += 1;
            let w = 2.0 * r.max(0.0);
            if level + 1 < MAX_REFINE_LEVEL
                && ((w - required).abs() < tool_diameter_mm * 0.5 || r < tool_diameter_mm * 0.75)
            {
                refine_q.push((x, y, half, level + 1));
            }
            if refine_samples >= MAX_REFINE_SAMPLES {
                notes.push(t!("pocket.clearance.refine_budget").into());
                break;
            }
        }
    }

    let mut finest = coarse_cell;
    let mut max_w = 0.0_f64;
    for s in &samples {
        let w = 2.0 * s.dist;
        max_w = max_w.max(w);
        finest = finest.min(s.cell);
    }

    // Ridge on coarse lattice only (structure); widths from all samples for bounds.
    let mut ridge_n = 0usize;
    let mut passages = Vec::new();
    let mut dist_g = vec![f64::NAN; nx * ny];
    let mut free_g = vec![false; nx * ny];
    for iy in 0..ny {
        for ix in 0..nx {
            let x = cluster.min.x + (ix as f64 + 0.5) * dx;
            let y = cluster.min.y + (iy as f64 + 0.5) * dy;
            let p = (x, y);
            if !point_in_poly(p, &outer) || inside_island(p, &pocket.islands) {
                continue;
            }
            let r = clearance_radius_at(p, &outer, &pocket.islands);
            if r.is_finite() {
                free_g[ix + iy * nx] = true;
                dist_g[ix + iy * nx] = r.max(0.0);
            }
        }
    }
    for iy in 1..ny.saturating_sub(1) {
        for ix in 1..nx.saturating_sub(1) {
            let i = ix + iy * nx;
            if !free_g[i] {
                continue;
            }
            let d0 = dist_g[i];
            let ridge_x = free_g[i - 1]
                && free_g[i + 1]
                && d0 + 1e-12 >= dist_g[i - 1]
                && d0 + 1e-12 >= dist_g[i + 1];
            let ridge_y = free_g[i - nx]
                && free_g[i + nx]
                && d0 + 1e-12 >= dist_g[i - nx]
                && d0 + 1e-12 >= dist_g[i + nx];
            if !(ridge_x || ridge_y) {
                continue;
            }
            ridge_n += 1;
            let w = 2.0 * d0;
            if w + 1e-9 < required && w + 1e-9 < 0.85 * max_w {
                passages.push(NarrowPassage {
                    x: cluster.min.x + (ix as f64 + 0.5) * dx,
                    y: cluster.min.y + (iy as f64 + 0.5) * dy,
                    free_width_mm: w,
                });
            }
        }
    }

    // Phase 14.36 B — real passages are saddles of the free width between two
    // wider areas; corners and dead ends never form a saddle (they only grow
    // onto an existing area), so they no longer crush the bottleneck.
    let ridge_narrow_n = passages.len();
    let Some(sad) = saddle_analysis(cluster, &outer, &pocket.islands, required) else {
        notes.push(t!("pocket.clearance.saddle_no_cells").into());
        return uncertain_eval(required, tool_diameter_mm, margin, notes);
    };
    // Lipschitz bound of 2·dist between neighbouring cell centres + contour chord.
    let combined = sad.cell_diag_mm + CONTOUR_CHORD_ERR_MM;
    let cell_err = sad.cell_diag_mm;
    let measured_max = sad.max_w.max(max_w);
    let lower_max = (measured_max - combined).max(0.0);
    // Narrow saddles between two areas where the tool fits (both peaks ≥ required).
    let mut narrow: Vec<&Saddle> = sad
        .saddles
        .iter()
        .filter(|s| s.low_peak - combined >= required && s.width - combined < required)
        .collect();
    narrow.sort_by(|a, b| {
        a.width
            .partial_cmp(&b.width)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    // Bottleneck: narrowest saddle between tool-feasible areas, else the widest area.
    let bottleneck = sad
        .saddles
        .iter()
        .filter(|s| s.low_peak - combined >= required)
        .map(|s| s.width)
        .fold(measured_max, f64::min);
    passages = narrow
        .iter()
        .map(|s| NarrowPassage {
            x: s.x,
            y: s.y,
            free_width_mm: s.width,
        })
        .collect();

    let measured_min = bottleneck;
    let lower = (measured_min - combined).max(0.0);

    notes.push(format!(
        "coarse={:.3} finest={:.3} refine={} lvl={} free={} ridge={} ridge_narrow={} \
         saddle_cell={:.3} saddles={} feasible_areas={} lower={:.3}",
        coarse_cell,
        finest,
        refine_samples,
        max_level,
        samples.len(),
        ridge_n,
        ridge_narrow_n,
        sad.cell_mm,
        sad.saddles.len(),
        sad.feasible_components,
        lower
    ));
    if !passages.is_empty() {
        notes.push(t!("pocket.clearance.passages", n = passages.len()));
        for p in passages.iter().take(4) {
            notes.push(t!(
                "pocket.clearance.passage_blocked",
                x = format!("{:.2}", p.x),
                y = format!("{:.2}", p.y),
                width = format!("{:.2}", p.free_width_mm),
                required = format!("{:.2}", required)
            ));
        }
    }

    let near_gate = (lower - required).abs() < combined * 2.0;
    let access =
        if refine_samples >= MAX_REFINE_SAMPLES && near_gate && combined > tool_diameter_mm * 0.1 {
            notes.push(t!("pocket.clearance.max_refine").into());
            AccessClass::Uncertain
        } else if lower_max + 1e-9 < tool_diameter_mm {
            // The tool fits nowhere.
            AccessClass::Inaccessible
        } else if lower_max + 1e-9 < required {
            // Fits somewhere only without the safety margin.
            AccessClass::Restricted
        } else if !passages.is_empty() {
            // Tool-feasible areas separated by a too narrow passage: each area is
            // machinable on its own; the passage stays rest material.
            AccessClass::Restricted
        } else {
            AccessClass::Accessible
        };

    notes.push(format!(
        "access={} required={:.3} measured_min={:.3} err={:.3} (cell+chord)",
        access.label_de(),
        required,
        measured_min,
        combined
    ));

    ClearanceEval {
        access,
        min_free_width_mm: measured_min,
        max_free_width_mm: lower_max.max(measured_max - combined).max(0.0),
        clearance_lower_bound_mm: lower,
        required_free_width_mm: required,
        tool_diameter_mm,
        safety_margin_mm: margin,
        method: ClearanceMethod::AdaptiveDistanceTransformRidge,
        grid_cell_mm: coarse_cell,
        finest_cell_mm: finest,
        error_bound: ClearanceErrorBound {
            cell_diag_mm: cell_err,
            contour_chord_mm: CONTOUR_CHORD_ERR_MM,
            combined_mm: combined,
        },
        ridge_samples: ridge_n,
        free_samples: samples.len(),
        refine_samples,
        refine_levels_used: max_level,
        passages,
        notes,
    }
}

/// One merge of two free areas while lowering the width threshold.
#[derive(Debug, Clone, Copy)]
struct Saddle {
    x: f64,
    y: f64,
    /// Free width (2·distance) at the saddle [mm].
    width: f64,
    /// Peak free width of the narrower of the two merged areas [mm].
    low_peak: f64,
}

struct SaddleReport {
    cell_mm: f64,
    cell_diag_mm: f64,
    max_w: f64,
    saddles: Vec<Saddle>,
    feasible_components: usize,
}

/// Grid cell for the saddle analysis [mm] and the max cells per axis.
const SADDLE_CELL_MM: f64 = 0.25;
const SADDLE_MAX_CELLS_PER_AXIS: usize = 400;

/// Saddle (merge-tree) analysis of the free width inside `cluster`.
///
/// Cells are activated from widest to narrowest; areas grow and merge in a
/// union-find. A merge of two areas whose peaks both exceed the merge width
/// by a clear margin is a real passage (saddle). A corner or dead end only
/// ever grows onto one existing area and therefore never creates a saddle.
fn saddle_analysis(
    cluster: &Aabb,
    outer: &[(f64, f64)],
    islands: &[PocketIsland],
    required: f64,
) -> Option<SaddleReport> {
    let sx = (cluster.max.x - cluster.min.x).max(1e-3);
    let sy = (cluster.max.y - cluster.min.y).max(1e-3);
    let nx = ((sx / SADDLE_CELL_MM).ceil() as usize).clamp(4, SADDLE_MAX_CELLS_PER_AXIS);
    let ny = ((sy / SADDLE_CELL_MM).ceil() as usize).clamp(4, SADDLE_MAX_CELLS_PER_AXIS);
    let dx = sx / nx as f64;
    let dy = sy / ny as f64;
    let diag = dx.hypot(dy);
    let n = nx * ny;
    let mut width = vec![f64::NAN; n];
    let centre = |i: usize| {
        (
            cluster.min.x + ((i % nx) as f64 + 0.5) * dx,
            cluster.min.y + ((i / nx) as f64 + 0.5) * dy,
        )
    };
    let mut order = Vec::new();
    for i in 0..n {
        let p = centre(i);
        if !point_in_poly(p, outer) || inside_island(p, islands) {
            continue;
        }
        let r = clearance_radius_at(p, outer, islands);
        if !r.is_finite() {
            return None;
        }
        width[i] = 2.0 * r.max(0.0);
        order.push(i);
    }
    if order.is_empty() {
        return None;
    }
    order.sort_by(|&a, &b| {
        width[b]
            .partial_cmp(&width[a])
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let max_w = width[order[0]];

    let mut parent: Vec<usize> = (0..n).collect();
    let mut peak = vec![0.0_f64; n];
    let mut active = vec![false; n];
    fn find(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut saddles = Vec::new();
    for &i in &order {
        let w = width[i];
        active[i] = true;
        peak[i] = w;
        let (ix, iy) = ((i % nx) as isize, (i / nx) as isize);
        let mut roots: Vec<usize> = Vec::new();
        for (ox, oy) in [
            (-1, -1),
            (0, -1),
            (1, -1),
            (-1, 0),
            (1, 0),
            (-1, 1),
            (0, 1),
            (1, 1),
        ] {
            let (jx, jy) = (ix + ox, iy + oy);
            if jx < 0 || jy < 0 || jx >= nx as isize || jy >= ny as isize {
                continue;
            }
            let j = jx as usize + jy as usize * nx;
            if !active[j] || j == i {
                continue;
            }
            let r = find(&mut parent, j);
            if !roots.contains(&r) {
                roots.push(r);
            }
        }
        if roots.is_empty() {
            continue;
        }
        roots.sort_by(|&a, &b| {
            peak[b]
                .partial_cmp(&peak[a])
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let main = roots[0];
        // Significance: both sides clearly wider than the saddle (beyond grid noise).
        let sig = (0.15 * w).max(2.0 * diag);
        for &r in &roots[1..] {
            let low_peak = peak[r].min(peak[main]);
            if low_peak >= w + sig {
                let (x, y) = centre(i);
                saddles.push(Saddle {
                    x,
                    y,
                    width: w,
                    low_peak,
                });
            }
            parent[r] = main;
            peak[main] = peak[main].max(peak[r]);
        }
        parent[i] = main;
    }

    // Areas where the tool fits with margin (components of width ≥ required).
    let mut seen = vec![false; n];
    let mut feasible_components = 0usize;
    for &i in &order {
        if width[i] < required || seen[i] {
            continue;
        }
        feasible_components += 1;
        let mut stack = vec![i];
        seen[i] = true;
        while let Some(k) = stack.pop() {
            let (kx, ky) = ((k % nx) as isize, (k / nx) as isize);
            for (ox, oy) in [(-1, 0), (1, 0), (0, -1), (0, 1)] {
                let (jx, jy) = (kx + ox, ky + oy);
                if jx < 0 || jy < 0 || jx >= nx as isize || jy >= ny as isize {
                    continue;
                }
                let j = jx as usize + jy as usize * nx;
                if !seen[j] && width[j] >= required {
                    seen[j] = true;
                    stack.push(j);
                }
            }
        }
    }

    Some(SaddleReport {
        cell_mm: dx.max(dy),
        cell_diag_mm: diag,
        max_w,
        saddles,
        feasible_components,
    })
}

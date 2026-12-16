//! M44b — display mesh of the remaining material from the fine Z-dexels.
//!
//! The geometry is exactly the dexel solid (one box per ray interval, XY on
//! the display ray grid, Z continuous), so the mesh volume equals the dexel
//! volume and the fail-safe invariant of [`RestVolume3D`] carries over.
//! What changes against the plain box mesh:
//!
//! - flat tops / bottoms of equal height are merged into rectangles (greedy),
//!   tall walls are merged along runs of equal height ranges;
//! - where neighbouring tops are continuous (step ≤ [`SMOOTH_STEP_RAYS`] ray
//!   widths), the top and the small step walls between them get the smooth
//!   surface normal (gradient of the tops), so ball-nose traces, ramps and
//!   round pocket walls shade smoothly instead of as stairs.

use crate::cad::geometry::RenderMeshData;
use crate::cam::rest_dexel::{Column, subtract};
use crate::cam::rest_volume3d::RestVolume3D;
use crate::scene::object_id::{BodyId, MeshId};
use glam::{DVec3, dvec3};

/// Neighbouring tops closer than this many ray widths count as one smooth
/// surface (≈ 63° slope at 2).
pub const SMOOTH_STEP_RAYS: f64 = 2.0;

/// Heights equal within this are merged as one flat face [mm].
const FLAT_EPS: f64 = 1e-9;

/// Thinnest material layer drawn as a face [mm]: rounding slivers between
/// layers that lie almost (not exactly) at the same height — a nanometre or
/// two — gave zero-area walls (degenerate triangles). Far below anything
/// visible; the rest material itself (volume, checks) is not changed.
pub const SLIVER_MM: f64 = 1e-6;

struct Builder {
    vertices: Vec<DVec3>,
    normals: Vec<DVec3>,
    indices: Vec<u32>,
    colors: Vec<[f32; 4]>,
    /// Comparison class per display ray (colours on) or `None`.
    classes: Option<Vec<u8>>,
    /// Bottom-face classes (same layout as `classes`).
    bottom_classes: Option<Vec<u8>>,
    /// The next quads are bottom faces.
    bottoms: bool,
}

impl Builder {
    /// Quad (counter-clockwise seen from outside) with per-corner normals,
    /// coloured by the comparison class of ray `ray`.
    fn quad(&mut self, c: [DVec3; 4], n: [DVec3; 4], ray: usize) {
        let base = self.vertices.len() as u32;
        self.vertices.extend_from_slice(&c);
        self.normals.extend_from_slice(&n);
        if self.classes.is_some() {
            let col = class_color(self.class(ray));
            self.colors.extend_from_slice(&[col; 4]);
        }
        self.indices
            .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    fn class(&self, ray: usize) -> u8 {
        let cl = if self.bottoms {
            self.bottom_classes.as_ref().or(self.classes.as_ref())
        } else {
            self.classes.as_ref()
        };
        cl.map(|c| c[ray]).unwrap_or(0)
    }
}

// ── M44c — target/actual comparison ──

/// Comparison class of a display ray.
pub mod class {
    /// No reliable part information (shown as plain rest material, never "done").
    pub const UNKNOWN: u8 = 0;
    /// Rest within tolerance of the part.
    pub const DONE: u8 = 1;
    /// Excess material bins (thin → thick): 2..=6.
    pub const EXCESS_FIRST: u8 = 2;
    pub const EXCESS_LAST: u8 = 6;
    /// Part material removed (gouge) beyond tolerance.
    pub const GOUGE: u8 = 7;
}

/// Upper bounds [mm] of the excess bins 2..=5 (bin 6: thicker).
pub const EXCESS_BINS_MM: [f64; 4] = [0.2, 0.5, 1.0, 2.0];

/// Display colour of a comparison class (the rest material uses a white
/// material while colours are on).
pub fn class_color(c: u8) -> [f32; 4] {
    match c {
        class::DONE => [0.30, 0.72, 0.35, 1.0],
        2 => [0.99, 0.95, 0.62, 1.0],
        3 => [0.98, 0.88, 0.42, 1.0],
        4 => [0.97, 0.76, 0.26, 1.0],
        5 => [0.95, 0.61, 0.16, 1.0],
        6 => [0.90, 0.45, 0.10, 1.0],
        class::GOUGE => [0.90, 0.15, 0.15, 1.0],
        // Unknown: the plain rest material yellow.
        _ => [0.98, 0.90, 0.48, 1.0],
    }
}

/// Part material along each display ray of a rest volume (same ray grid).
/// `None` = the ray met the part mesh an odd number of times (not closed
/// there / numerically ambiguous) → unknown, never classified "done".
#[derive(Debug, Clone)]
pub struct PartDexels {
    pub fnx: usize,
    pub fny: usize,
    pub rays: Vec<Option<Column>>,
}

/// Cast the display rays of `rv` through the closed part triangles (world).
pub fn part_dexels(rv: &RestVolume3D, tris: &[[DVec3; 3]]) -> PartDexels {
    let (fnx, fny) = rv.dexel_dims();
    let (dx, dy) = rv.dexel_cell_size();
    let rays = cast_vertical_rays(rv.bounds.min.x, rv.bounds.min.y, dx, dy, fnx, fny, tris);
    PartDexels { fnx, fny, rays }
}

/// The part of a relief on the display rays of `rv`: its mesh (world, open
/// or closed) seen from above, full below down to the stock's bottom. Beside
/// the mesh the part is what lies below the relief's lowest point (a base
/// plate, or nothing).
pub fn relief_dexels(rv: &RestVolume3D, tris: &[[DVec3; 3]]) -> PartDexels {
    let (fnx, fny) = rv.dexel_dims();
    let (dx, dy) = rv.dexel_cell_size();
    let bottom = rv.bounds.min.z;
    let floor = tris.iter().flatten().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let rays = vertical_hits(bounds_xy(rv), dx, dy, fnx, fny, tris)
        .into_iter()
        .map(|h| {
            let top = h.into_iter().reduce(f64::max).unwrap_or(floor);
            Some(if top > bottom + 1e-6 { vec![[bottom, top]] } else { Column::default() })
        })
        .collect();
    PartDexels { fnx, fny, rays }
}

fn bounds_xy(rv: &RestVolume3D) -> (f64, f64) {
    (rv.bounds.min.x, rv.bounds.min.y)
}

/// M47: material intervals of a closed triangle mesh along vertical rays
/// through the centres of an `nx × ny` grid (origin `x0, y0`, spacing
/// `dx, dy`). `None` = odd number of hits (not closed there) → unknown.
#[allow(clippy::too_many_arguments)]
pub fn cast_vertical_rays(
    x0: f64,
    y0: f64,
    dx: f64,
    dy: f64,
    fnx: usize,
    fny: usize,
    tris: &[[DVec3; 3]],
) -> Vec<Option<Column>> {
    vertical_hits((x0, y0), dx, dy, fnx, fny, tris)
        .into_iter()
        .map(|mut h| {
            if h.len() % 2 == 1 {
                return None;
            }
            h.sort_by(|a, b| a.total_cmp(b));
            let mut col: Column = Vec::with_capacity(h.len() / 2);
            for p in h.chunks_exact(2) {
                if p[1] - p[0] > 1e-9 {
                    crate::cam::rest_dexel::add(&mut col, p[0], p[1]);
                }
            }
            Some(col)
        })
        .collect()
}

/// Heights at which each of those rays meets a triangle (unsorted).
fn vertical_hits(
    (x0, y0): (f64, f64),
    dx: f64,
    dy: f64,
    fnx: usize,
    fny: usize,
    tris: &[[DVec3; 3]],
) -> Vec<Vec<f64>> {
    // Tiny offset off the grid so rays do not run exactly through mesh edges
    // or vertices lying on grid lines (double / missed hits).
    let (jx, jy) = (dx * 1.234_567e-5, dy * 2.345_678e-5);
    let mut hits: Vec<Vec<f64>> = vec![Vec::new(); fnx * fny];
    for t in tris {
        let [a, b, c] = *t;
        let area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        if area.abs() < 1e-14 {
            continue; // vertical triangle: parallel to the rays
        }
        let minx = a.x.min(b.x).min(c.x);
        let maxx = a.x.max(b.x).max(c.x);
        let miny = a.y.min(b.y).min(c.y);
        let maxy = a.y.max(b.y).max(c.y);
        let fx0 = (((minx - x0 - jx) / dx - 0.5).ceil().max(0.0)) as usize;
        let fy0 = (((miny - y0 - jy) / dy - 0.5).ceil().max(0.0)) as usize;
        let fx1 = ((maxx - x0 - jx) / dx - 0.5).floor();
        let fy1 = ((maxy - y0 - jy) / dy - 0.5).floor();
        if fx1 < 0.0 || fy1 < 0.0 || fnx == 0 || fny == 0 {
            continue;
        }
        let fx1 = (fx1 as usize).min(fnx - 1);
        let fy1 = (fy1 as usize).min(fny - 1);
        for fy in fy0..=fy1 {
            let y = y0 + (fy as f64 + 0.5) * dy + jy;
            for fx in fx0..=fx1 {
                let x = x0 + (fx as f64 + 0.5) * dx + jx;
                let w0 = (b.x - x) * (c.y - y) - (b.y - y) * (c.x - x);
                let w1 = (c.x - x) * (a.y - y) - (c.y - y) * (a.x - x);
                let w2 = (a.x - x) * (b.y - y) - (a.y - y) * (b.x - x);
                let inside = (w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0)
                    || (w0 <= 0.0 && w1 <= 0.0 && w2 <= 0.0);
                if !inside {
                    continue;
                }
                let z = (w0 * a.z + w1 * b.z + w2 * c.z) / (w0 + w1 + w2);
                hits[fx + fy * fnx].push(z);
            }
        }
    }
    hits
}

#[cfg(test)]
/// Comparison class of one ray, seen from above: gouge = part ∖ rest along
/// the whole ray; excess = rest ∖ part above the part's top (the whole rest
/// where the ray misses the part).
pub fn ray_class(rest: &[[f64; 2]], part: Option<&Column>, tol: f64) -> u8 {
    ray_classes_one(rest, part, tol).0
}

/// (top class, bottom class) of one ray: the bottom class measures the rest
/// below the part's bottom (stock left under the part).
pub fn ray_classes_one(rest: &[[f64; 2]], part: Option<&Column>, tol: f64) -> (u8, u8) {
    let Some(part) = part else {
        return (class::UNKNOWN, class::UNKNOWN);
    };
    let len = |c: &Column| c.iter().map(|iv| (iv[1] - iv[0]).max(0.0)).sum::<f64>();
    let mut gouge: Column = part.clone();
    for &[a, b] in rest {
        subtract(&mut gouge, a, b);
    }
    if len(&gouge) > tol {
        return (class::GOUGE, class::GOUGE);
    }
    let mut excess: Column = rest.to_vec();
    for &[a, b] in part {
        subtract(&mut excess, a, b);
    }
    let (above, below) = match (part.first(), part.last()) {
        (Some(lo), Some(hi)) => {
            let mut up = excess.clone();
            subtract(&mut up, f64::NEG_INFINITY, hi[1]);
            let mut down = excess;
            subtract(&mut down, lo[0], f64::INFINITY);
            (len(&up), len(&down))
        }
        _ => {
            let e = len(&excess);
            (e, e)
        }
    };
    (excess_class(above, tol), excess_class(below, tol))
}

fn excess_class(e: f64, tol: f64) -> u8 {
    if e <= tol {
        return class::DONE;
    }
    let mut c = class::EXCESS_FIRST;
    for ub in EXCESS_BINS_MM {
        if e <= ub {
            return c;
        }
        c += 1;
    }
    class::EXCESS_LAST
}

/// Comparison classes of all display rays: (tops and walls, bottoms).
pub fn ray_classes(rv: &RestVolume3D, part: &PartDexels, tol: f64) -> (Vec<u8>, Vec<u8>) {
    let (fnx, fny) = rv.dexel_dims();
    let mut top = vec![class::UNKNOWN; fnx * fny];
    let mut bottom = vec![class::UNKNOWN; fnx * fny];
    if part.fnx != fnx || part.fny != fny {
        return (top, bottom);
    }
    for fy in 0..fny {
        for fx in 0..fnx {
            let i = fx + fy * fnx;
            let (t, b) = ray_classes_one(rv.dexel_ray(fx, fy), part.rays[i].as_ref(), tol);
            top[i] = t;
            bottom[i] = b;
        }
    }
    (top, bottom)
}

pub fn build(rv: &RestVolume3D, mesh_id: MeshId) -> RenderMeshData {
    build_with(rv, mesh_id, None).0
}

/// Display mesh coloured by (top, bottom) comparison classes.
pub fn build_compared(
    rv: &RestVolume3D,
    mesh_id: MeshId,
    classes: (Vec<u8>, Vec<u8>),
) -> (RenderMeshData, Option<Vec<[f32; 4]>>) {
    build_inner(rv, mesh_id, Some(classes.0), Some(classes.1))
}

/// Display mesh, optionally coloured by per-ray comparison classes
/// (`classes.len() == fnx·fny`); returns the per-vertex colours then.
pub fn build_with(
    rv: &RestVolume3D,
    mesh_id: MeshId,
    classes: Option<Vec<u8>>,
) -> (RenderMeshData, Option<Vec<[f32; 4]>>) {
    build_inner(rv, mesh_id, classes, None)
}

fn build_inner(
    rv: &RestVolume3D,
    mesh_id: MeshId,
    classes: Option<Vec<u8>>,
    bottom_classes: Option<Vec<u8>>,
) -> (RenderMeshData, Option<Vec<[f32; 4]>>) {
    let (fnx, fny) = rv.dexel_dims();
    let (dx, dy) = rv.dexel_cell_size();
    let x0 = rv.bounds.min.x;
    let y0 = rv.bounds.min.y;
    let lim = SMOOTH_STEP_RAYS * dx.max(dy);
    let ray = |fx: isize, fy: isize| -> &[[f64; 2]] {
        if fx < 0 || fy < 0 || fx >= fnx as isize || fy >= fny as isize {
            &[]
        } else {
            rv.dexel_ray(fx as usize, fy as usize)
        }
    };
    let top = |fx: isize, fy: isize| ray(fx, fy).last().map(|iv| iv[1]);
    let n_rays = fnx * fny;

    // Smooth normal of each ray's top surface (central differences over the
    // continuous neighbours).
    let mut tnorm = vec![DVec3::Z; n_rays];
    for fy in 0..fny as isize {
        for fx in 0..fnx as isize {
            let Some(t) = top(fx, fy) else {
                continue;
            };
            let near = |dxi: isize, dyi: isize| top(fx + dxi, fy + dyi).filter(|v| (v - t).abs() <= lim);
            let g = |m: Option<f64>, p: Option<f64>, h: f64| match (m, p) {
                (Some(a), Some(b)) => (b - a) / (2.0 * h),
                (None, Some(b)) => (b - t) / h,
                (Some(a), None) => (t - a) / h,
                (None, None) => 0.0,
            };
            let gx = g(near(-1, 0), near(1, 0), dx);
            let gy = g(near(0, -1), near(0, 1), dy);
            tnorm[fx as usize + fy as usize * fnx] = dvec3(-gx, -gy, 1.0).normalize();
        }
    }
    // A ray is "flat" when its top normal is +Z exactly (all continuous
    // neighbours at the same height) — those tops are merged.
    let is_flat = |fx: usize, fy: usize| tnorm[fx + fy * fnx].z >= 1.0 - 1e-12;
    // Corner normal: mean of the top normals of the rays meeting at the corner
    // that are continuous with `t`.
    let corner_normal = |cx: isize, cy: isize, t: f64| -> DVec3 {
        let mut acc = DVec3::ZERO;
        for (rx, ry) in [(cx - 1, cy - 1), (cx, cy - 1), (cx - 1, cy), (cx, cy)] {
            if let Some(v) = top(rx, ry) {
                if (v - t).abs() <= lim {
                    acc += tnorm[rx as usize + ry as usize * fnx];
                }
            }
        }
        if acc.length_squared() < 1e-24 {
            DVec3::Z
        } else {
            acc.normalize()
        }
    };

    let classes = classes.filter(|c| c.len() == n_rays);
    let bottom_classes = bottom_classes.filter(|c| c.len() == n_rays && classes.is_some());
    let colored = classes.is_some();
    let mut b = Builder {
        vertices: Vec::new(),
        normals: Vec::new(),
        indices: Vec::new(),
        colors: Vec::new(),
        classes,
        bottom_classes,
        bottoms: false,
    };
    let xs = |fx: usize| x0 + fx as f64 * dx;
    let ys = |fy: usize| y0 + fy as f64 * dy;

    // ── Tops ──
    // Flat top surfaces: greedy rectangles of equal height.
    let mut used = vec![false; n_rays];
    for fy in 0..fny {
        for fx in 0..fnx {
            let i = fx + fy * fnx;
            if used[i] || !is_flat(fx, fy) {
                continue;
            }
            let Some(t) = top(fx as isize, fy as isize) else {
                continue;
            };
            let cl = b.class(i);
            let same = |gx: usize, gy: usize, used: &[bool], b: &Builder| {
                !used[gx + gy * fnx]
                    && is_flat(gx, gy)
                    && b.class(gx + gy * fnx) == cl
                    && top(gx as isize, gy as isize).is_some_and(|v| (v - t).abs() <= FLAT_EPS)
            };
            let mut w = 1;
            while fx + w < fnx && same(fx + w, fy, &used, &b) {
                w += 1;
            }
            let mut h = 1;
            'grow: while fy + h < fny {
                for gx in fx..fx + w {
                    if !same(gx, fy + h, &used, &b) {
                        break 'grow;
                    }
                }
                h += 1;
            }
            for gy in fy..fy + h {
                for gx in fx..fx + w {
                    used[gx + gy * fnx] = true;
                }
            }
            let (xa, xb, ya, yb) = (xs(fx), xs(fx + w), ys(fy), ys(fy + h));
            b.quad(
                [dvec3(xa, ya, t), dvec3(xb, ya, t), dvec3(xb, yb, t), dvec3(xa, yb, t)],
                [DVec3::Z; 4],
                i,
            );
        }
    }
    // Sloped tops (smooth corner normals) and the tops of lower intervals.
    for fy in 0..fny {
        for fx in 0..fnx {
            let col = ray(fx as isize, fy as isize);
            let (xa, xb, ya, yb) = (xs(fx), xs(fx + 1), ys(fy), ys(fy + 1));
            for (k, &[lo, hi]) in col.iter().enumerate() {
                if hi - lo < SLIVER_MM {
                    continue;
                }
                let topmost = k + 1 == col.len();
                if topmost && used[fx + fy * fnx] {
                    continue;
                }
                let n = if topmost {
                    let (cx, cy) = (fx as isize, fy as isize);
                    [
                        corner_normal(cx, cy, hi),
                        corner_normal(cx + 1, cy, hi),
                        corner_normal(cx + 1, cy + 1, hi),
                        corner_normal(cx, cy + 1, hi),
                    ]
                } else {
                    [DVec3::Z; 4]
                };
                b.quad(
                    [dvec3(xa, ya, hi), dvec3(xb, ya, hi), dvec3(xb, yb, hi), dvec3(xa, yb, hi)],
                    n,
                    fx + fy * fnx,
                );
            }
        }
    }

    // ── Bottoms: greedy rectangles of equal height (per interval rank 0),
    // other intervals per ray. ──
    let bottom0 = |fx: usize, fy: usize| {
        ray(fx as isize, fy as isize)
            .first()
            .filter(|iv| iv[1] - iv[0] >= SLIVER_MM)
            .map(|iv| iv[0])
    };
    b.bottoms = true;
    let mut used = vec![false; n_rays];
    for fy in 0..fny {
        for fx in 0..fnx {
            if used[fx + fy * fnx] {
                continue;
            }
            let Some(z) = bottom0(fx, fy) else {
                continue;
            };
            let i = fx + fy * fnx;
            let cl = b.class(i);
            let same = |gx: usize, gy: usize, used: &[bool], b: &Builder| {
                !used[gx + gy * fnx]
                    && b.class(gx + gy * fnx) == cl
                    && bottom0(gx, gy).is_some_and(|v| (v - z).abs() <= FLAT_EPS)
            };
            let mut w = 1;
            while fx + w < fnx && same(fx + w, fy, &used, &b) {
                w += 1;
            }
            let mut h = 1;
            'grow: while fy + h < fny {
                for gx in fx..fx + w {
                    if !same(gx, fy + h, &used, &b) {
                        break 'grow;
                    }
                }
                h += 1;
            }
            for gy in fy..fy + h {
                for gx in fx..fx + w {
                    used[gx + gy * fnx] = true;
                }
            }
            let (xa, xb, ya, yb) = (xs(fx), xs(fx + w), ys(fy), ys(fy + h));
            b.quad(
                [dvec3(xa, yb, z), dvec3(xb, yb, z), dvec3(xb, ya, z), dvec3(xa, ya, z)],
                [-DVec3::Z; 4],
                i,
            );
        }
    }
    for fy in 0..fny {
        for fx in 0..fnx {
            let (xa, xb, ya, yb) = (xs(fx), xs(fx + 1), ys(fy), ys(fy + 1));
            for &[lo, hi] in ray(fx as isize, fy as isize).iter().skip(1) {
                if hi - lo < SLIVER_MM {
                    continue;
                }
                b.quad(
                    [dvec3(xa, yb, lo), dvec3(xb, yb, lo), dvec3(xb, ya, lo), dvec3(xa, ya, lo)],
                    [-DVec3::Z; 4],
                    fx + fy * fnx,
                );
            }
        }
    }

    b.bottoms = false;
    // ── Sides: this ray's material minus the neighbour's. A small step below a
    // continuous neighbour top shades with the smooth surface normal; other
    // walls are flat and merged along runs of identical height ranges. ──
    // (dx, dy) direction, outward normal.
    let dirs: [(isize, isize, DVec3); 4] = [
        (1, 0, DVec3::X),
        (-1, 0, -DVec3::X),
        (0, 1, DVec3::Y),
        (0, -1, -DVec3::Y),
    ];
    // Wall normal of a ray at height h: horizontal, against the gradient of
    // „material at h“ over its 3×3 neighbourhood (Sobel), so the stairs of a
    // round or slanted wall shade like the surface they sample. Falls back to
    // the axis normal where the neighbourhood gives no direction.
    let has_at = |fx: isize, fy: isize, h: f64| -> f64 {
        if ray(fx, fy).iter().any(|iv| iv[0] <= h && h <= iv[1]) { 1.0 } else { 0.0 }
    };
    let wall_normal = |fx: usize, fy: usize, h: f64, axis: DVec3| -> DVec3 {
        let (x, y) = (fx as isize, fy as isize);
        let m = |i: isize, j: isize| has_at(x + i, y + j, h);
        let gx = (m(1, -1) + 2.0 * m(1, 0) + m(1, 1)) - (m(-1, -1) + 2.0 * m(-1, 0) + m(-1, 1));
        let gy = (m(-1, 1) + 2.0 * m(0, 1) + m(1, 1)) - (m(-1, -1) + 2.0 * m(0, -1) + m(1, -1));
        let g = dvec3(-gx / dx, -gy / dy, 0.0);
        let len = g.length();
        if len < 1e-12 {
            return axis;
        }
        let s = g / len;
        // Never more than ~70° off the face (keeps lighting and winding sane).
        if s.dot(axis) >= 0.35 { s } else { axis }
    };
    for (ddx, ddy, n) in dirs {
        // Runs advance perpendicular to the face direction.
        let along_y = ddx != 0;
        let (outer, inner) = if along_y { (fnx, fny) } else { (fny, fnx) };
        for o in 0..outer {
            // Pending merged wall: (start, end, lo, hi, normal at start, at end).
            let mut run: Option<(usize, usize, f64, f64, DVec3, DVec3)> = None;
            let ray_at = |i: usize| if along_y { o + i * fnx } else { i + o * fnx };
            let flush = |run: &mut Option<(usize, usize, f64, f64, DVec3, DVec3)>,
                             b: &mut Builder| {
                if let Some((s, e, lo, hi, na, nb)) = run.take() {
                    wall(b, ddx, ddy, o, s, e, lo, hi, [na, nb, nb, na], ray_at(s), xs, ys);
                }
            };
            for i in 0..inner {
                let (fx, fy) = if along_y { (o, i) } else { (i, o) };
                let col = ray(fx as isize, fy as isize);
                let other = ray(fx as isize + ddx, fy as isize + ddy);
                let mut exposed: Column = col.to_vec();
                for &[a, bb] in other {
                    subtract(&mut exposed, a, bb);
                }
                exposed.retain(|iv| iv[1] - iv[0] >= SLIVER_MM);
                let t_self = col.last().map(|iv| iv[1]);
                let t_other = other.last().map(|iv| iv[1]);
                // Smooth step: the exposed part is the top step down to a
                // continuous, lower neighbour top.
                let smooth = match (t_self, t_other, exposed.as_slice()) {
                    (Some(ts), Some(to), [[lo, hi]]) => {
                        (hi - ts).abs() <= FLAT_EPS && (lo - to).abs() <= FLAT_EPS && ts - to <= lim
                    }
                    _ => false,
                };
                if smooth {
                    flush(&mut run, &mut b);
                    let [lo, hi] = exposed[0];
                    let ts = t_self.unwrap();
                    // Corner normals at the shared edge of the two tops.
                    let (cx0, cy0, cx1, cy1) = edge_corners(fx, fy, ddx, ddy);
                    let na = corner_normal(cx0, cy0, ts);
                    let nb = corner_normal(cx1, cy1, ts);
                    // Never point inwards (keeps the winding / normal agreement).
                    let fix = |m: DVec3| if m.dot(n) > 1e-6 { m } else { (m + n).normalize() };
                    let (na, nb) = (fix(na), fix(nb));
                    let ns = [na, nb, nb, na];
                    wall(&mut b, ddx, ddy, o, i, i + 1, lo, hi, ns, ray_at(i), xs, ys);
                    continue;
                }
                match exposed.as_slice() {
                    [] => flush(&mut run, &mut b),
                    [[lo, hi]] => {
                        let (lo, hi) = (*lo, *hi);
                        let wn = wall_normal(fx, fy, 0.5 * (lo + hi), n);
                        match run.as_mut() {
                            Some((rs, e, rl, rh, _, nb))
                                if *e == i
                                    && b.class(ray_at(*rs)) == b.class(ray_at(i))
                                    && (*rl - lo).abs() <= FLAT_EPS
                                    && (*rh - hi).abs() <= FLAT_EPS
                                    && (*nb - wn).length() <= 1e-9 =>
                            {
                                *e = i + 1;
                            }
                            _ => {
                                flush(&mut run, &mut b);
                                run = Some((i, i + 1, lo, hi, wn, wn));
                            }
                        }
                    }
                    many => {
                        flush(&mut run, &mut b);
                        for &[lo, hi] in many {
                            wall(&mut b, ddx, ddy, o, i, i + 1, lo, hi, [n; 4], ray_at(i), xs, ys);
                        }
                    }
                }
            }
            flush(&mut run, &mut b);
        }
    }

    let colors = colored.then_some(b.colors);
    (
        RenderMeshData {
            id: mesh_id,
            cad_body_id: BodyId(0),
            cad_face_id: None,
            vertices: b.vertices,
            normals: b.normals,
            indices: b.indices,
        },
        colors,
    )
}

/// Grid corners (x, y index) of the edge between ray (fx, fy) and its
/// neighbour in direction (ddx, ddy), ordered like the wall's first two
/// vertices.
fn edge_corners(fx: usize, fy: usize, ddx: isize, ddy: isize) -> (isize, isize, isize, isize) {
    let (fx, fy) = (fx as isize, fy as isize);
    match (ddx, ddy) {
        (1, 0) => (fx + 1, fy, fx + 1, fy + 1),
        (-1, 0) => (fx, fy + 1, fx, fy),
        (0, 1) => (fx + 1, fy + 1, fx, fy + 1),
        _ => (fx, fy, fx + 1, fy),
    }
}

/// Wall quad on the face of rays `s..e` (along the run) at row/column `o`,
/// facing (ddx, ddy), from `lo` to `hi`. Normals: `[bottom a, bottom b, top b,
/// top a]` in the order of [`edge_corners`].
#[allow(clippy::too_many_arguments)]
fn wall(
    b: &mut Builder,
    ddx: isize,
    ddy: isize,
    o: usize,
    s: usize,
    e: usize,
    lo: f64,
    hi: f64,
    n: [DVec3; 4],
    ray: usize,
    xs: impl Fn(usize) -> f64,
    ys: impl Fn(usize) -> f64,
) {
    // Edge endpoints (pa → pb) seen from outside, counter-clockwise quad
    // pa_lo, pb_lo, pb_hi, pa_hi.
    let (pa, pb) = match (ddx, ddy) {
        (1, 0) => ((xs(o + 1), ys(s)), (xs(o + 1), ys(e))),
        (-1, 0) => ((xs(o), ys(e)), (xs(o), ys(s))),
        (0, 1) => ((xs(e), ys(o + 1)), (xs(s), ys(o + 1))),
        _ => ((xs(s), ys(o)), (xs(e), ys(o))),
    };
    b.quad(
        [
            dvec3(pa.0, pa.1, lo),
            dvec3(pb.0, pb.1, lo),
            dvec3(pb.0, pb.1, hi),
            dvec3(pa.0, pa.1, hi),
        ],
        n,
        ray,
    );
}

#[cfg(test)]
mod sliver_tests {
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{MeshId, ToolpathId};
    use glam::{DVec3, dvec3};

    /// Two flat passes 1.5 nm apart in height leave a rounding sliver
    /// between their floors: it is no face of its own — no zero-area wall.
    #[test]
    fn rounding_slivers_give_no_degenerate_triangles() {
        let stock = StockBox::from_aabb(Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(40.0, 20.0, 10.0) }, 0.0);
        let mut v = RestVolume3D::from_stock_ex(&stock, 1.0, 128);
        let pass = |z: f64, y: f64| {
            Toolpath::new(
                ToolpathId(1),
                "p",
                vec![
                    ToolpathPoint::xyz(dvec3(-5.0, y, z), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(45.0, y, z), MotionType::Feed),
                ],
            )
        };
        v.apply_toolpath_append(&pass(8.0, 6.0), 1.0, 3.0, DVec3::Z, RemovalProfile::FlatEnd, 20.0);
        v.apply_toolpath_append(&pass(8.0 + 1.5e-9, 12.0), 1.0, 3.0, DVec3::Z, RemovalProfile::FlatEnd, 20.0);
        let mesh = v.to_render_mesh(MeshId(1));
        let stats = v.mesh_topology_stats(&mesh);
        assert!(stats.triangles > 0);
        assert_eq!(stats.degenerate_tris, 0, "{stats:?}");
    }
}

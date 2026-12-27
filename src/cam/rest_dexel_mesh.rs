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
    /// Comparison of the display rays (colours on) or `None`.
    classes: Option<RayClasses>,
}

impl Builder {
    /// Quad (counter-clockwise seen from outside) with per-corner normals,
    /// coloured by the comparison class `class`.
    fn quad(&mut self, c: [DVec3; 4], n: [DVec3; 4], class: u8) {
        let base = self.vertices.len() as u32;
        self.vertices.extend_from_slice(&c);
        self.normals.extend_from_slice(&n);
        if self.classes.is_some() {
            self.colors.extend_from_slice(&[class_color(class); 4]);
        }
        self.indices
            .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    /// Class of the face at the top `z` of an interval of `ray`.
    fn top_class(&self, ray: usize, z: f64) -> u8 {
        self.classes.as_ref().map_or(class::UNKNOWN, |c| {
            if c.gouged(ray).iter().any(|g| (g[0] - z).abs() <= FLAT_EPS) { class::GOUGE } else { c.top[ray] }
        })
    }

    /// Class of the face at the bottom `z` of an interval of `ray`.
    fn bottom_class(&self, ray: usize, z: f64) -> u8 {
        self.classes.as_ref().map_or(class::UNKNOWN, |c| {
            if c.gouged(ray).iter().any(|g| (g[1] - z).abs() <= FLAT_EPS) { class::GOUGE } else { c.bottom[ray] }
        })
    }

    /// Class of the walls of `ray` (but where the ray beside is gouged).
    fn wall_class(&self, ray: usize) -> u8 {
        self.classes.as_ref().map_or(class::UNKNOWN, |c| c.top[ray])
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
    /// Per interval of `rays` how level the part's surface is at its lower
    /// and upper end: |z| of the unit normal, 1 = level, 0 = upright.
    slopes: Vec<Vec<[f32; 2]>>,
}

impl PartDexels {
    /// Where ray `i` leaves the part at its upper (`lower`: lower) end, and
    /// how level the surface is there.
    pub fn end(&self, i: usize, lower: bool) -> Option<(f64, f32)> {
        let (ray, slopes) = (self.rays.get(i)?.as_ref()?, self.slopes.get(i)?);
        if lower { Some((ray.first()?[0], slopes.first()?[0])) } else { Some((ray.last()?[1], slopes.last()?[1])) }
    }

    /// Part material along ray `i` [mm].
    pub fn thickness(&self, i: usize) -> f64 {
        self.rays.get(i).and_then(Option::as_ref).map_or(0.0, |c| c.iter().map(|iv| iv[1] - iv[0]).sum())
    }
}

/// Comparison of the display rays with the part ([`ray_classes`]).
#[derive(Debug, Clone, Default)]
pub struct RayClasses {
    /// Excess over the part's top (whole rest where the ray misses it).
    pub top: Vec<u8>,
    /// Excess below the part's bottom.
    pub bottom: Vec<u8>,
    /// Heights at which part material is missing beyond tolerance, by ray.
    gouges: std::collections::HashMap<usize, Column>,
}

impl RayClasses {
    fn gouged(&self, ray: usize) -> &[[f64; 2]] {
        self.gouges.get(&ray).map_or(&[], |c| c.as_slice())
    }

    /// One class for the whole ray, a gouge anywhere on it first.
    #[cfg(test)]
    pub fn of_ray(&self, ray: usize) -> u8 {
        if self.gouged(ray).is_empty() { self.top[ray] } else { class::GOUGE }
    }
}

/// Cast the display rays of `rv` through the closed part triangles (world).
pub fn part_dexels(rv: &RestVolume3D, tris: &[[DVec3; 3]]) -> PartDexels {
    let (fnx, fny) = rv.dexel_dims();
    let (dx, dy) = rv.dexel_cell_size();
    let hits = vertical_hits(bounds_xy(rv), dx, dy, fnx, fny, tris);
    let (rays, slopes) = hits.into_iter().map(sloped_column).unzip();
    PartDexels { fnx, fny, rays, slopes }
}

/// The part of a relief on the display rays of `rv`. A closed mesh (nearly
/// every ray through it meets it an even number of times) is the part as it
/// is, with its own underside: a round bar read as full down to the stock's
/// bottom was a gouge everywhere but along its lowest line (2026-12-21). An
/// open one is seen from above, full below down to the stock's bottom; beside
/// it the part is what lies below its lowest point (a base plate, or nothing).
pub fn relief_dexels(rv: &RestVolume3D, tris: &[[DVec3; 3]]) -> PartDexels {
    let (fnx, fny) = rv.dexel_dims();
    let (dx, dy) = rv.dexel_cell_size();
    let bottom = rv.bounds.min.z;
    let floor = tris.iter().flatten().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let hits = vertical_hits(bounds_xy(rv), dx, dy, fnx, fny, tris);
    let met = hits.iter().filter(|h| !h.is_empty()).count();
    let odd = hits.iter().filter(|h| h.len() % 2 == 1).count();
    let (rays, slopes) = if met > 0 && odd * 50 < met {
        hits.into_iter().map(sloped_column).unzip()
    } else {
        hits.into_iter()
            .map(|h| {
                let (top, nz) = h.into_iter().reduce(|a, b| if b.0 > a.0 { b } else { a }).unwrap_or((floor, 1.0));
                if top > bottom + 1e-6 { (Some(vec![[bottom, top]]), vec![[1.0, nz]]) } else { (Some(Column::default()), Vec::new()) }
            })
            .unzip()
    };
    PartDexels { fnx, fny, rays, slopes }
}

/// [`closed_column`] with the surface's slope at both ends of each interval.
fn sloped_column(mut h: Vec<(f64, f32)>) -> (Option<Column>, Vec<[f32; 2]>) {
    if h.len() % 2 == 1 {
        return (None, Vec::new());
    }
    h.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (mut col, mut slopes): (Column, Vec<[f32; 2]>) = (Vec::with_capacity(h.len() / 2), Vec::with_capacity(h.len() / 2));
    for p in h.chunks_exact(2) {
        if p[1].0 - p[0].0 <= 1e-9 {
            continue;
        }
        match (col.last_mut(), slopes.last_mut()) {
            // Touching the one below: one interval.
            (Some(c), Some(s)) if p[0].0 <= c[1] => (c[1], s[1]) = p[1],
            _ => {
                col.push([p[0].0, p[1].0]);
                slopes.push([p[0].1, p[1].1]);
            }
        }
    }
    (Some(col), slopes)
}

/// Material between the heights at which a ray meets a closed mesh; `None`:
/// an odd number of them.
fn closed_column(h: Vec<(f64, f32)>) -> Option<Column> {
    sloped_column(h).0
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
        .map(closed_column)
        .collect()
}

/// The highest place where each of those rays meets a triangle; `None`: it
/// meets none.
pub fn cast_vertical_tops(x0: f64, y0: f64, dx: f64, dy: f64, fnx: usize, fny: usize, tris: &[[DVec3; 3]]) -> Vec<Option<f64>> {
    vertical_hits((x0, y0), dx, dy, fnx, fny, tris)
        .into_iter()
        .map(|h| h.into_iter().map(|p| p.0).reduce(f64::max))
        .collect()
}

/// Heights at which each of those rays meets a triangle (unsorted), and how
/// level the triangle is there (|z| of its unit normal).
pub(crate) fn vertical_hits(
    (x0, y0): (f64, f64),
    dx: f64,
    dy: f64,
    fnx: usize,
    fny: usize,
    tris: &[[DVec3; 3]],
) -> Vec<Vec<(f64, f32)>> {
    // Tiny offset off the grid so rays do not run exactly through mesh edges
    // or vertices lying on grid lines (double / missed hits).
    let (jx, jy) = (dx * 1.234_567e-5, dy * 2.345_678e-5);
    let mut hits: Vec<Vec<(f64, f32)>> = vec![Vec::new(); fnx * fny];
    for t in tris {
        let [a, b, c] = *t;
        let area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        if area.abs() < 1e-14 {
            continue; // vertical triangle: parallel to the rays
        }
        let nz = (area.abs() / (b - a).cross(c - a).length().max(1e-300)) as f32;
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
                hits[fx + fy * fnx].push((z, nz));
            }
        }
    }
    hits
}

/// Comparison class of one ray of a level part, seen from above: gouge
/// anywhere on it, else its excess.
#[cfg(test)]
pub fn ray_class(rest: &[[f64; 2]], part: Option<&Column>, tol: f64) -> u8 {
    let slopes = vec![[1.0; 2]; part.map_or(0, |p| p.len())];
    let (top, _, gouges) = ray_classes_one(rest, part, &slopes, tol);
    if gouges.is_empty() { top } else { class::GOUGE }
}

/// How deep the missing piece `g` of the part's interval `iv` reaches below
/// the part's surface, square to it: along the ray to the nearer end, times
/// how level the surface is there. On the side of a round bar a cut 0.02 mm
/// too deep is 0.2 mm long on a vertical ray.
fn gouge_depth(g: [f64; 2], iv: [f64; 2], slope: [f32; 2]) -> f64 {
    let (lo, hi) = (slope[0] as f64, slope[1] as f64);
    if lo + hi < 1e-9 {
        return 0.0;
    }
    // Rising from the lower end, falling to the upper: deepest where equal.
    let z = ((iv[0] * lo + iv[1] * hi) / (lo + hi)).clamp(g[0], g[1]);
    ((z - iv[0]) * lo).min((iv[1] - z) * hi)
}

/// (top class, bottom class, gouges) of one ray: the top class measures the
/// rest above the part's top (the whole rest where the ray misses the part),
/// the bottom class the rest below its bottom (stock left under the part);
/// gouges = part ∖ rest where it reaches deeper than `tol`.
fn ray_classes_one(rest: &[[f64; 2]], part: Option<&Column>, slopes: &[[f32; 2]], tol: f64) -> (u8, u8, Column) {
    let Some(part) = part else {
        return (class::UNKNOWN, class::UNKNOWN, Column::new());
    };
    let len = |c: &Column| c.iter().map(|iv| (iv[1] - iv[0]).max(0.0)).sum::<f64>();
    let mut gouges = Column::new();
    let mut missing = Column::new();
    for (iv, slope) in part.iter().zip(slopes) {
        missing.clear();
        missing.push(*iv);
        for &[a, b] in rest {
            subtract(&mut missing, a, b);
        }
        gouges.extend(missing.iter().filter(|g| gouge_depth(**g, *iv, *slope) > tol));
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
    (excess_class(above, tol), excess_class(below, tol), gouges)
}

pub(crate) fn excess_class(e: f64, tol: f64) -> u8 {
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

/// Comparison of all display rays with the part.
pub fn ray_classes(rv: &RestVolume3D, part: &PartDexels, tol: f64) -> RayClasses {
    let (fnx, fny) = rv.dexel_dims();
    let mut out = RayClasses {
        top: vec![class::UNKNOWN; fnx * fny],
        bottom: vec![class::UNKNOWN; fnx * fny],
        gouges: Default::default(),
    };
    if part.fnx != fnx || part.fny != fny {
        return out;
    }
    for fy in 0..fny {
        for fx in 0..fnx {
            let i = fx + fy * fnx;
            let (t, b, g) = ray_classes_one(rv.dexel_ray(fx, fy), part.rays[i].as_ref(), &part.slopes[i], tol);
            out.top[i] = t;
            out.bottom[i] = b;
            if !g.is_empty() {
                out.gouges.insert(i, g);
            }
        }
    }
    out
}

pub fn build(rv: &RestVolume3D, mesh_id: MeshId) -> RenderMeshData {
    build_inner(rv, mesh_id, None).0
}

/// Display mesh coloured by the comparison; returns the per-vertex colours.
/// Red only where part material is missing: the faces a gouge has laid bare,
/// not the whole height of a ray that has one somewhere.
pub fn build_compared(rv: &RestVolume3D, mesh_id: MeshId, classes: RayClasses) -> (RenderMeshData, Option<Vec<[f32; 4]>>) {
    build_inner(rv, mesh_id, Some(classes))
}

fn build_inner(rv: &RestVolume3D, mesh_id: MeshId, classes: Option<RayClasses>) -> (RenderMeshData, Option<Vec<[f32; 4]>>) {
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

    let classes = classes.filter(|c| c.top.len() == n_rays && c.bottom.len() == n_rays);
    let colored = classes.is_some();
    let mut b = Builder {
        vertices: Vec::new(),
        normals: Vec::new(),
        indices: Vec::new(),
        colors: Vec::new(),
        classes,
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
            let cl = b.top_class(i, t);
            let same = |gx: usize, gy: usize, used: &[bool], b: &Builder| {
                !used[gx + gy * fnx]
                    && is_flat(gx, gy)
                    && b.top_class(gx + gy * fnx, t) == cl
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
                cl,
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
                let cl = b.top_class(fx + fy * fnx, hi);
                b.quad([dvec3(xa, ya, hi), dvec3(xb, ya, hi), dvec3(xb, yb, hi), dvec3(xa, yb, hi)], n, cl);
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
            let cl = b.bottom_class(i, z);
            let same = |gx: usize, gy: usize, used: &[bool], b: &Builder| {
                !used[gx + gy * fnx]
                    && b.bottom_class(gx + gy * fnx, z) == cl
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
                cl,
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
                let cl = b.bottom_class(fx + fy * fnx, lo);
                b.quad([dvec3(xa, yb, lo), dvec3(xb, yb, lo), dvec3(xb, ya, lo), dvec3(xa, ya, lo)], [-DVec3::Z; 4], cl);
            }
        }
    }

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
                    let cl = b.wall_class(ray_at(s));
                    wall(b, ddx, ddy, o, s, e, lo, hi, [na, nb, nb, na], cl, xs, ys);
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
                // Red where the ray beside has lost part material, else the
                // class of this one.
                let (nx, ny) = (fx as isize + ddx, fy as isize + ddy);
                let beside = (nx >= 0 && ny >= 0 && nx < fnx as isize && ny < fny as isize).then(|| nx as usize + ny as usize * fnx);
                let gouged = |b: &Builder, lo: f64, hi: f64| -> Column {
                    let all = b.classes.as_ref().zip(beside).map_or(&[][..], |(c, j)| c.gouged(j));
                    all.iter().map(|g| [g[0].max(lo), g[1].min(hi)]).filter(|g| g[1] - g[0] >= SLIVER_MM).collect()
                };
                let single = |b: &mut Builder, lo: f64, hi: f64, ns: [DVec3; 4]| {
                    let red = gouged(b, lo, hi);
                    let mut rest: Column = vec![[lo, hi]];
                    for g in &red {
                        subtract(&mut rest, g[0], g[1]);
                    }
                    let own = b.wall_class(ray_at(i));
                    for ([lo, hi], cl) in rest.into_iter().map(|v| (v, own)).chain(red.into_iter().map(|v| (v, class::GOUGE))) {
                        if hi - lo >= SLIVER_MM {
                            wall(b, ddx, ddy, o, i, i + 1, lo, hi, ns, cl, xs, ys);
                        }
                    }
                };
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
                    single(&mut b, lo, hi, ns);
                    continue;
                }
                match exposed.as_slice() {
                    [] => flush(&mut run, &mut b),
                    [[lo, hi]] if !gouged(&b, *lo, *hi).is_empty() => {
                        flush(&mut run, &mut b);
                        let wn = wall_normal(fx, fy, 0.5 * (lo + hi), n);
                        single(&mut b, *lo, *hi, [wn; 4]);
                    }
                    [[lo, hi]] => {
                        let (lo, hi) = (*lo, *hi);
                        let wn = wall_normal(fx, fy, 0.5 * (lo + hi), n);
                        match run.as_mut() {
                            Some((rs, e, rl, rh, _, nb))
                                if *e == i
                                    && b.wall_class(ray_at(*rs)) == b.wall_class(ray_at(i))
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
                            single(&mut b, lo, hi, [n; 4]);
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
    class: u8,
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
        class,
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

#[cfg(test)]
mod gouge_colour_tests {
    use super::*;
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;

    #[test]
    fn a_gouge_is_measured_square_to_the_surface() {
        let part = [0.0, 10.0];
        assert!((gouge_depth([9.8, 10.0], part, [1.0, 1.0]) - 0.2).abs() < 1e-9);
        // On a flank with its normal nearly level the same length is shallow.
        assert!((gouge_depth([9.8, 10.0], part, [1.0, 0.1]) - 0.02).abs() < 1e-6);
        // Cut away as a whole: half way through, from the nearer side.
        assert!((gouge_depth(part, part, [1.0, 1.0]) - 5.0).abs() < 1e-9);
        assert!((gouge_depth([2.0, 3.0], part, [1.0, 1.0]) - 3.0).abs() < 1e-9);
    }

    /// Round bar Ø20 about X as a mesh, 720 facets.
    fn bar() -> Vec<[DVec3; 3]> {
        let n = 720;
        let at = |x: f64, i: usize| {
            let a = std::f64::consts::TAU * (i % n) as f64 / n as f64;
            dvec3(x, 10.0 * a.cos(), 10.0 * a.sin())
        };
        (0..n)
            .flat_map(|i| {
                let (a, b, c, d) = (at(0.0, i), at(0.0, i + 1), at(30.0, i + 1), at(30.0, i));
                [[a, c, b], [a, d, c], [DVec3::ZERO, a, b], [dvec3(30.0, 0.0, 0.0), c, d]]
            })
            .collect()
    }

    /// Red area [mm²], the tallest red face [mm] and the longest piece
    /// missing on a ray [mm] after a groove cut from the side (+Y) `depth`
    /// into the bar.
    fn red(depth: f64) -> (f64, f64, f64) {
        let tris = bar();
        let stock = StockBox::from_aabb(Aabb { min: dvec3(0.0, -11.015, -11.0), max: dvec3(30.0, 10.985, 11.0) }, 0.0);
        // A row of rays stands at y = 9.985.
        let mut rv = RestVolume3D::from_stock_ex(&stock, 2.0, 128).with_display_rays(3);
        let part = relief_dexels(&rv, &tris);
        let p = |x: f64| ToolpathPoint::xyz(dvec3(x, 10.0 - depth, 0.0), MotionType::Feed);
        let path = Toolpath::new(crate::scene::object_id::ToolpathId(1), "g", vec![p(10.0), p(20.0)]);
        rv.apply_toolpath_append(&path, 1.0, 2.0, DVec3::Y, crate::cam::heightfield::RemovalProfile::FlatEnd, 12.0);
        let (m, colors) = build_compared(&rv, MeshId(1), ray_classes(&rv, &part, 0.05));
        let colors = colors.unwrap();
        assert_eq!(colors.len(), m.vertices.len());
        let (mut area, mut tall) = (0.0, 0.0f64);
        for t in m.indices.chunks_exact(3).filter(|t| colors[t[0] as usize] == class_color(class::GOUGE)) {
            let v = [0, 1, 2].map(|k| m.vertices[t[k] as usize]);
            area += 0.5 * (v[1] - v[0]).cross(v[2] - v[0]).length();
            let z = v.map(|p| p.z);
            tall = tall.max(z[0].max(z[1]).max(z[2]) - z[0].min(z[1]).min(z[2]));
        }
        let missing = (0..part.rays.len())
            .flat_map(|i| {
                let mut c = part.rays[i].clone().unwrap_or_default();
                for iv in rv.dexel_ray(i % part.fnx, i / part.fnx) {
                    subtract(&mut c, iv[0], iv[1]);
                }
                c
            })
            .map(|g| g[1] - g[0])
            .fold(0.0, f64::max);
        (area, tall, missing)
    }

    /// 2026-12-21 (reported): a cut 0.02 mm too deep on the side of a bar
    /// painted the bar's side red over its full height. It shows none; one
    /// 1 mm too deep is red over the groove (4 high) and nowhere else.
    #[test]
    fn red_shows_where_part_material_is_missing_only() {
        let (area, _, missing) = red(0.02);
        assert!(area == 0.0 && missing > 1.0, "{area} mm² red, {missing} mm missing on a ray");
        let (area, tall, _) = red(1.0);
        eprintln!("1 mm too deep: {area:.1} mm² red, tallest {tall:.2} mm");
        // Its floor 10 long (and the tool's round ends) and 4 high; walls 1 deep.
        assert!(area > 40.0 && area < 90.0, "{area}");
        assert!(tall > 3.0 && tall < 4.1, "{tall}");
    }
}

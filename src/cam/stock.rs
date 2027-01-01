//! Stock solid for rest-material initialization (Phase 9 + F4/F5).
//!
//! # Geometry sources
//!
//! The session stock is **not** an OCCT B-Rep. Available representations:
//!
//! | Shape | Meaning | Accuracy |
//! |-------|---------|----------|
//! | [`StockShape::Aabb`] | World axis-aligned box (legacy) | Exact for that box; **over-approximates** a rotated workpiece |
//! | [`StockShape::OrientedBox`] | Rectangular solid with world orientation | Exact for a rotated/tilted rectangular blank |
//! | [`StockShape::Occupancy`] | Coarse voxel solid in a world AABB | Approximate; cell size = AABB / resolution |
//! | [`StockShape::Cylinder`] | Round blank (axis world Z) | Exact; the envelope AABB holds air in its corners |
//! | [`StockShape::Columns`] | Vertical material columns (the finished part of an earlier clamping) | Exact in Z; XY = column spacing |
//!
//! The world AABB (`StockBox::aabb`) is always a **search bounds** envelope.
//! HeightField initialization must use [`StockBox::contains_world`] / column
//! queries — never treat the envelope alone as material when a tighter shape exists.
//!
//! # Session policy
//!
//! - Prefer [`StockBox::try_from_world_meshes`] → `Occupancy` when workpiece body
//!   meshes are closed/manifold and have positive volume.
//! - Otherwise fall back to [`StockBox::from_aabb`] (`StockShape::Aabb`) and record why.

use crate::geometry::bounding_box::Aabb;
use crate::geometry::mesh_metrics::triangle_mesh_volume;
use crate::geometry::spatial_query::{InsideMesh, triangle_mesh_usable_as_solid};
use glam::{DVec3, dvec3};
use serde::{Deserialize, Serialize};

/// Why mesh→Occupancy stock could not be built (session falls back to AABB).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StockMeshReject {
    NoBodyMesh,
    NotManifoldClosed,
    DegenerateVolume,
    EmptyOccupancy,
}

impl StockMeshReject {
    pub fn label(&self) -> &'static str {
        match self {
            Self::NoBodyMesh => t!("stock.reject.no_body_mesh"),
            Self::NotManifoldClosed => t!("stock.reject.not_closed"),
            Self::DegenerateVolume => t!("stock.reject.degenerate_volume"),
            Self::EmptyOccupancy => t!("stock.reject.empty_occupancy"),
        }
    }
}

/// How to choose occupancy grid density.
#[derive(Debug, Clone, Copy)]
pub enum OccupancyBuildRequest {
    /// Legacy: isotropic `n×n×n` (clamped 4…128).
    Fixed(usize),
    /// Target max cell edge [mm]; `max_cells_per_axis` is the hard cap.
    MaxCellMm {
        max_cell_mm: f64,
        max_cells_per_axis: usize,
    },
}

/// Actual grid produced by an occupancy build (for accuracy reporting).
#[derive(Debug, Clone, Copy)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct OccupancyBuildReport {
    pub nx: usize,
    pub nz: usize,
    /// Cell edge lengths [mm] along world X/Y/Z of the envelope.
    pub cell_mm: DVec3,
    /// True if the cell-cap forced a larger cell than requested.
    pub capped: bool,
}

/// True stock solid inside the search AABB.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StockShape {
    /// Material = entire [`StockBox::aabb`] (legacy default).
    Aabb,
    /// Rectangular blank: center + orthonormal axes + half-extents (local XYZ).
    OrientedBox {
        center: DVec3,
        x: DVec3,
        y: DVec3,
        z: DVec3,
        half_extents: DVec3,
    },
    /// Round blank: axis through `center` along `axis` (world X, Y or Z;
    /// older files: Z), `radius`, `half_len` either side of `center` along
    /// it. The envelope AABB is its exact bounding box. A tube has a `bore`
    /// (radius; 0: solid, as in older files): there is no material in it, yet
    /// all that asks how far the stock reaches keeps to the outside.
    Cylinder {
        center: DVec3,
        radius: f64,
        half_len: f64,
        #[serde(default = "cylinder_axis_default")]
        axis: DVec3,
        #[serde(default)]
        bore: f64,
    },
    /// Vertical material columns, row-major `ix + iy*nx`, each column the
    /// sorted material intervals `[z_lo, z_hi]` on the vertical through its
    /// cell centre in `bounds` (2026-12-23): the rest material of an earlier
    /// clamping turned over, taken as the stock of the next one.
    Columns {
        bounds: Aabb,
        nx: usize,
        ny: usize,
        cols: Vec<Vec<[f64; 2]>>,
    },
    /// Voxel occupancy, row-major `ix + iy*nx + iz*nx*ny`, inside `bounds`.
    Occupancy {
        bounds: Aabb,
        nx: usize,
        ny: usize,
        nz: usize,
        occupied: Vec<bool>,
    },
    /// Raw blocks of their own side by side, one per part, air between them;
    /// the envelope is the box round them all. Each is a box or a bar.
    Blocks(Vec<StockBlock>),
}

/// One raw block of [`StockShape::Blocks`] and the bodies it is for.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StockBlock {
    pub bodies: Vec<crate::scene::object_id::BodyId>,
    pub stock: StockBox,
}

fn cylinder_axis_default() -> DVec3 {
    DVec3::Z
}

/// Two unit vectors across `axis` (an orthonormal frame with it).
pub fn cylinder_basis(axis: DVec3) -> (DVec3, DVec3) {
    let a = if axis.length_squared() < 1e-12 { DVec3::Z } else { axis.normalize() };
    let e1 = if a.x.abs() < 0.9 { DVec3::X.cross(a).normalize() } else { DVec3::Y.cross(a).normalize() };
    (e1, a.cross(e1))
}

impl Default for StockShape {
    fn default() -> Self {
        Self::Aabb
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StockBox {
    /// Search / envelope AABB in world (always valid).
    pub aabb: Aabb,
    /// Extra margin applied when created from a part AABB.
    pub margin: f64,
    /// No allowance below: the underside is the part's underside.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub bottom_flush: bool,
    /// Actual material solid (defaults to filling `aabb`).
    #[serde(default)]
    pub shape: StockShape,
}

impl StockBox {
    /// Several raw blocks; refused where two of them would share room seen
    /// from above (blocks cannot stand in or on each other).
    pub fn from_blocks(blocks: Vec<StockBlock>) -> Result<Self, String> {
        const TOL: f64 = 1e-6;
        for (i, a) in blocks.iter().enumerate() {
            for b in &blocks[i + 1..] {
                let (a, b) = (&a.stock.aabb, &b.stock.aabb);
                let over = a.max.min(b.max) - a.min.max(b.min);
                if over.x > TOL && over.y > TOL {
                    return Err(t!("stock_spec.blocks_overlap", by = format!("{:.1}", over.x.min(over.y))));
                }
            }
        }
        Self::of_blocks(blocks).ok_or_else(|| t!("commands.no_model_aabb").to_string())
    }

    fn of_blocks(blocks: Vec<StockBlock>) -> Option<Self> {
        let aabb = blocks.iter().map(|b| b.stock.aabb).reduce(|a, b| Aabb { min: a.min.min(b.min), max: a.max.max(b.max) })?;
        Some(Self {
            aabb,
            margin: blocks.iter().map(|b| b.stock.margin).fold(f64::INFINITY, f64::min),
            bottom_flush: blocks.iter().all(|b| b.stock.bottom_flush),
            shape: StockShape::Blocks(blocks),
        })
    }

    /// The raw blocks, when every part has its own.
    pub fn blocks(&self) -> Option<&[StockBlock]> {
        match &self.shape {
            StockShape::Blocks(b) => Some(b),
            _ => None,
        }
    }

    /// The raw block of a body; the whole stock where it is one piece (or
    /// the body has none: never less than there is).
    pub fn of_body(&self, body: crate::scene::object_id::BodyId) -> &StockBox {
        self.blocks().and_then(|b| b.iter().find(|b| b.bodies.contains(&body))).map_or(self, |b| &b.stock)
    }

    /// The stock as boxes, each mapped by `f`: one round the whole stock,
    /// or one round each raw block. Never less than there is.
    pub fn boxed(&self, f: impl Fn(&Aabb) -> Aabb) -> Self {
        let solid = |s: &StockBox| Self { aabb: f(&s.aabb), margin: s.margin, bottom_flush: s.bottom_flush, shape: StockShape::Aabb };
        self.blocks()
            .and_then(|b| Self::of_blocks(b.iter().map(|b| StockBlock { bodies: b.bodies.clone(), stock: solid(&b.stock) }).collect()))
            .unwrap_or_else(|| solid(self))
    }

    /// The stock within `sub` as solid boxes (see [`Self::boxed`]); all of
    /// `sub` where no raw block reaches into it.
    pub fn window(&self, sub: Aabb) -> Self {
        let mut out = self.boxed(|b| Aabb { min: b.min.max(sub.min), max: b.max.min(sub.max) });
        if let StockShape::Blocks(b) = &mut out.shape {
            b.retain(|b| b.stock.aabb.size().min_element() > 1e-9);
            if let Some(o) = Self::of_blocks(std::mem::take(b)) {
                return o;
            }
        }
        Self { aabb: sub, shape: StockShape::Aabb, ..self.clone() }
    }

    /// A round stock lying along X, Y or Z, as long as `sub` along it and
    /// round all the same; `None`: another stock, or none of it in `sub`.
    pub fn round_window(&self, sub: Aabb) -> Option<Self> {
        let StockShape::Cylinder { center, radius, half_len, axis, bore } = self.shape else { return None };
        let k = (0..3).find(|k| axis[*k].abs() > 1.0 - 1e-9)?;
        let (lo, hi) = ((center[k] - half_len).max(sub.min[k]), (center[k] + half_len).min(sub.max[k]));
        if !(hi > lo) {
            return None;
        }
        let (mut c, mut aabb) = (center, self.aabb);
        c[k] = 0.5 * (lo + hi);
        (aabb.min[k], aabb.max[k]) = (lo, hi);
        let shape = StockShape::Cylinder { center: c, radius, half_len: 0.5 * (hi - lo), axis, bore };
        Some(Self { aabb, shape, ..self.clone() })
    }

    /// A box stock (or raw blocks that are boxes) reaching `dz` further down.
    pub fn lowered(&mut self, dz: f64) {
        match &mut self.shape {
            StockShape::Aabb => self.aabb.min.z -= dz,
            StockShape::Blocks(b) => {
                b.iter_mut().for_each(|b| b.stock.lowered(dz));
                self.aabb.min.z = b.iter().map(|b| b.stock.aabb.min.z).fold(f64::INFINITY, f64::min);
            }
            _ => {}
        }
    }

    /// Furthest reach of the material along `n` (unit): max of `s · n` over
    /// its solid — exact for box, oriented box and cylinder.
    pub fn extent_along(&self, n: DVec3) -> f64 {
        match self.shape {
            StockShape::Blocks(ref b) => b.iter().map(|b| b.stock.extent_along(n)).fold(f64::NEG_INFINITY, f64::max),
            StockShape::OrientedBox { center, x, y, z, half_extents: h } => {
                center.dot(n) + h.x.abs() * x.dot(n).abs() + h.y.abs() * y.dot(n).abs() + h.z.abs() * z.dot(n).abs()
            }
            StockShape::Cylinder { center, radius, half_len, axis, .. } => {
                let a = if axis.length_squared() < 1e-12 { DVec3::Z } else { axis.normalize() };
                let along = a.dot(n);
                center.dot(n) + half_len * along.abs() + radius * (1.0 - along * along).max(0.0).sqrt()
            }
            _ => {
                let (lo, hi) = (self.aabb.min, self.aabb.max);
                (lo.x * n.x).max(hi.x * n.x) + (lo.y * n.y).max(hi.y * n.y) + (lo.z * n.z).max(hi.z * n.z)
            }
        }
    }

    pub fn from_aabb(aabb: Aabb, margin: f64) -> Self {
        let m = DVec3::splat(margin.max(0.0));
        Self {
            aabb: Aabb {
                min: aabb.min - m,
                max: aabb.max + m,
            },
            margin,
            bottom_flush: false,
            shape: StockShape::Aabb,
        }
    }

    /// Round blank standing on world Z: centre of its underside `base`,
    /// diameter `d`, height `h`.
    pub fn cylinder(base: DVec3, d: f64, h: f64) -> Self {
        let r = 0.5 * d.max(0.0);
        let h = h.max(0.0);
        Self {
            aabb: Aabb {
                min: base - dvec3(r, r, 0.0),
                max: base + dvec3(r, r, h),
            },
            margin: 0.0,
            bottom_flush: false,
            shape: StockShape::Cylinder {
                center: base + dvec3(0.0, 0.0, 0.5 * h),
                radius: r,
                half_len: 0.5 * h,
                axis: DVec3::Z,
                bore: 0.0,
            },
        }
    }

    /// The same blank moved by `delta`.
    pub fn translated(mut self, delta: DVec3) -> Self {
        self.translate(delta);
        self
    }

    /// Move the stock by `delta` in place: its box and its shape (centre of
    /// a bar or oriented box, bounds of an occupancy) together.
    pub fn translate(&mut self, delta: DVec3) {
        self.aabb.min += delta;
        self.aabb.max += delta;
        match &mut self.shape {
            StockShape::Aabb => {}
            StockShape::Blocks(b) => b.iter_mut().for_each(|b| b.stock.translate(delta)),
            StockShape::OrientedBox { center, .. } | StockShape::Cylinder { center, .. } => *center += delta,
            StockShape::Occupancy { bounds, .. } => {
                bounds.min += delta;
                bounds.max += delta;
            }
            StockShape::Columns { bounds, cols, .. } => {
                bounds.min += delta;
                bounds.max += delta;
                for iv in cols.iter_mut().flatten() {
                    iv[0] += delta.z;
                    iv[1] += delta.z;
                }
            }
        }
    }

    /// Stock of vertical material columns on the grid `nx × ny` over
    /// `bounds` (XY; Z is only the range the columns may span). Its box is
    /// the box of the material. `None` without any material.
    pub fn from_columns(bounds: Aabb, nx: usize, ny: usize, mut cols: Vec<Vec<[f64; 2]>>) -> Option<Self> {
        if nx == 0 || ny == 0 || cols.len() != nx * ny {
            return None;
        }
        let (dx, dy) = (bounds.size().x / nx as f64, bounds.size().y / ny as f64);
        let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
        for (i, col) in cols.iter_mut().enumerate() {
            col.retain(|iv| iv[1] - iv[0] > 1e-9);
            col.sort_by(|a, b| a[0].total_cmp(&b[0]));
            let (Some(first), Some(last)) = (col.first(), col.last()) else { continue };
            let (ix, iy) = ((i % nx) as f64, (i / nx) as f64);
            lo = lo.min(dvec3(bounds.min.x + ix * dx, bounds.min.y + iy * dy, first[0]));
            hi = hi.max(dvec3(bounds.min.x + (ix + 1.0) * dx, bounds.min.y + (iy + 1.0) * dy, last[1]));
        }
        if !lo.is_finite() {
            return None;
        }
        let grid = Aabb { min: dvec3(bounds.min.x, bounds.min.y, lo.z), max: dvec3(bounds.max.x, bounds.max.y, hi.z) };
        Some(Self { aabb: Aabb { min: lo, max: hi }, margin: 0.0, bottom_flush: false, shape: StockShape::Columns { bounds: grid, nx, ny, cols } })
    }

    /// The columns of a column stock over `area` (its x, y and z span),
    /// as a stock of their own: whole columns, their material clipped to
    /// the z span. `None` for another shape or no material there.
    pub fn columns_within(&self, area: &Aabb) -> Option<Self> {
        let StockShape::Columns { bounds, nx, ny, cols } = &self.shape else { return None };
        let (nx, ny) = (*nx, *ny);
        let s = bounds.size();
        if s.x <= 0.0 || s.y <= 0.0 {
            return None;
        }
        let range = |lo: f64, hi: f64, min: f64, size: f64, n: usize| {
            let f = |v: f64| ((v - min) / size * n as f64).floor();
            let (a, b) = (f(lo).max(0.0), f(hi).min(n as f64 - 1.0));
            (a <= b).then_some((a as usize, b as usize))
        };
        let (x0, x1) = range(area.min.x, area.max.x, bounds.min.x, s.x, nx)?;
        let (y0, y1) = range(area.min.y, area.max.y, bounds.min.y, s.y, ny)?;
        let (dx, dy) = (s.x / nx as f64, s.y / ny as f64);
        let mut sub = Vec::with_capacity((x1 - x0 + 1) * (y1 - y0 + 1));
        for iy in y0..=y1 {
            for ix in x0..=x1 {
                sub.push(cols[ix + iy * nx].iter().filter_map(|iv| {
                    let (lo, hi) = (iv[0].max(area.min.z), iv[1].min(area.max.z));
                    (hi > lo).then_some([lo, hi])
                }).collect());
            }
        }
        let grid = Aabb {
            min: dvec3(bounds.min.x + x0 as f64 * dx, bounds.min.y + y0 as f64 * dy, area.min.z),
            max: dvec3(bounds.min.x + (x1 + 1) as f64 * dx, bounds.min.y + (y1 + 1) as f64 * dy, area.max.z),
        };
        Self::from_columns(grid, x1 - x0 + 1, y1 - y0 + 1, sub)
    }

    /// A column stock (the simulated finished part) with exact outer faces:
    /// each side lies on the face of `part` when the material ends within a
    /// few columns of it (the allowance there was milled away), else on the
    /// face of `raw`, the stock it was milled from (the allowance is still
    /// there). The columns are taken over into that box, clipped to it, and
    /// their ends near its top or bottom put onto it. `None` for other shapes.
    pub fn fitted_to_part(&self, part: &Aabb, raw: &Aabb) -> Option<Self> {
        let StockShape::Columns { bounds, nx, ny, .. } = &self.shape else { return None };
        let (nx, ny) = (*nx, *ny);
        let cell = (bounds.size().x / nx as f64).max(bounds.size().y / ny as f64);
        let tol = 2.0 * cell + 0.1;
        let side = |m: f64, p: f64, r: f64| {
            if (m - p).abs() <= tol {
                p
            } else if (m - r).abs() <= tol {
                r
            } else {
                m
            }
        };
        let (m, n) = (self.aabb.min, self.aabb.max);
        let b = Aabb {
            min: dvec3(side(m.x, part.min.x, raw.min.x), side(m.y, part.min.y, raw.min.y), side(m.z, part.min.z, raw.min.z)),
            max: dvec3(side(n.x, part.max.x, raw.max.x), side(n.y, part.max.y, raw.max.y), side(n.z, part.max.z, raw.max.z)),
        };
        let s = b.size();
        if s.x <= 0.0 || s.y <= 0.0 || s.z <= 0.0 {
            return None;
        }
        let (dx, dy) = (s.x / nx as f64, s.y / ny as f64);
        let mut cols = vec![Vec::new(); nx * ny];
        for iy in 0..ny {
            for ix in 0..nx {
                let (x, y) = (b.min.x + (ix as f64 + 0.5) * dx, b.min.y + (iy as f64 + 0.5) * dy);
                let Some(old) = self.column_at(x, y) else { continue };
                let col: &mut Vec<[f64; 2]> = &mut cols[ix + iy * nx];
                for iv in old {
                    let lo = if iv[0] - b.min.z <= tol { b.min.z } else { iv[0] };
                    let hi = if b.max.z - iv[1] <= tol { b.max.z } else { iv[1] };
                    if hi - lo > 1e-9 {
                        crate::cam::rest_dexel::add(col, lo, hi);
                    }
                }
            }
        }
        let mut out = Self::from_columns(b, nx, ny, cols)?;
        // The box is the fitted one: within it the columns say where the
        // material is.
        out.aabb = b;
        if let StockShape::Columns { bounds, .. } = &mut out.shape {
            *bounds = b;
        }
        Some(out)
    }

    /// The stock moved rigidly by `m`, a turn by quarter turns about the
    /// axes (each axis goes onto an axis) and a shift: the part laid anew
    /// with the stock an earlier clamping left. A box stays a box; a column
    /// stock is read anew along the new verticals (an old horizontal becomes
    /// a column read across the old columns), its column width kept, at
    /// most `max_cols` columns. `None` for other shapes or another turn.
    pub fn moved_square(&self, m: glam::DMat4, max_cols: usize) -> Option<Self> {
        // Quarter turns only: each axis goes onto an axis (taken exactly).
        for c in [m.x_axis, m.y_axis, m.z_axis] {
            let c = c.truncate();
            if (0..3).any(|i| c[i].abs() > 1e-6 && (c[i].abs() - 1.0).abs() > 1e-6) {
                return None;
            }
        }
        let exact = |c: glam::DVec4| glam::DVec4::new(c.x.round(), c.y.round(), c.z.round(), 0.0);
        let m = glam::DMat4::from_cols(exact(m.x_axis), exact(m.y_axis), exact(m.z_axis), m.w_axis);
        let fwd = |p: DVec3| m.transform_point3(p);
        let inv = m.inverse();
        let corners = aabb_corners(&self.aabb);
        let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
        for c in corners {
            let q = fwd(c);
            lo = lo.min(q);
            hi = hi.max(q);
        }
        let aabb = Aabb { min: lo, max: hi };
        match &self.shape {
            StockShape::Aabb => Some(Self { aabb, shape: StockShape::Aabb, ..self.clone() }),
            StockShape::Blocks(b) => Self::of_blocks(
                b.iter().map(|b| Some(StockBlock { bodies: b.bodies.clone(), stock: b.stock.moved_square(m, max_cols)? })).collect::<Option<_>>()?,
            ),
            StockShape::Columns { bounds, nx, ny, cols } => {
                let (onx, ony) = (*nx, *ny);
                let (odx, ody) = (bounds.size().x / onx as f64, bounds.size().y / ony as f64);
                let cell = odx.min(ody).max(1e-3);
                let s = aabb.size();
                let mut step = cell;
                let count = |st: f64| ((s.x / st).ceil().max(1.0) as usize, (s.y / st).ceil().max(1.0) as usize);
                while {
                    let (a, b) = count(step);
                    a * b > max_cols.max(1)
                } {
                    step *= 1.1;
                }
                let (nnx, nny) = count(step);
                let (ndx, ndy) = (s.x / nnx as f64, s.y / nny as f64);
                let old_col = |ix: usize, iy: usize| &cols[ix + iy * onx];
                // Old axis along the new vertical, and its sign.
                let d = inv.transform_vector3(DVec3::Z);
                let k = (0..3).max_by(|a, b| d[*a].abs().total_cmp(&d[*b].abs())).unwrap();
                let mut out = vec![Vec::new(); nnx * nny];
                for iy in 0..nny {
                    for ix in 0..nnx {
                        let (x, y) = (lo.x + (ix as f64 + 0.5) * ndx, lo.y + (iy as f64 + 0.5) * ndy);
                        // The vertical (x, y, z) is a + z·d in the old frame.
                        let a = inv.transform_point3(dvec3(x, y, 0.0));
                        let col: &mut Vec<[f64; 2]> = &mut out[ix + iy * nnx];
                        let mut put = |u0: f64, u1: f64| {
                            // Old coordinate u along axis k → new z.
                            let (z0, z1) = ((u0 - a[k]) / d[k], (u1 - a[k]) / d[k]);
                            crate::cam::rest_dexel::add(col, z0.min(z1), z0.max(z1));
                        };
                        if k == 2 {
                            if let Some(c) = self.column_at(a.x, a.y) {
                                for iv in c {
                                    put(iv[0], iv[1]);
                                }
                            }
                            continue;
                        }
                        // Across the old columns along old x (k = 0) or y.
                        let z = a.z;
                        let (fixed, n_along, n_other, d_along, d_other, lo_along, lo_other) = if k == 0 {
                            (a.y, onx, ony, odx, ody, bounds.min.x, bounds.min.y)
                        } else {
                            (a.x, ony, onx, ody, odx, bounds.min.y, bounds.min.x)
                        };
                        let jo = ((fixed - lo_other) / d_other).floor();
                        if jo < 0.0 || jo >= n_other as f64 {
                            continue;
                        }
                        let jo = jo as usize;
                        for ja in 0..n_along {
                            let c = if k == 0 { old_col(ja, jo) } else { old_col(jo, ja) };
                            if c.iter().any(|iv| z >= iv[0] && z <= iv[1]) {
                                put(lo_along + ja as f64 * d_along, lo_along + (ja + 1) as f64 * d_along);
                            }
                        }
                    }
                }
                let mut moved = Self::from_columns(Aabb { min: lo, max: hi }, nnx, nny, out)?;
                moved.margin = self.margin;
                Some(moved)
            }
            _ => None,
        }
    }

    /// Material intervals of the column under world (x, y) of a column
    /// stock (`None`: another shape or outside its grid).
    pub fn column_at(&self, x: f64, y: f64) -> Option<&[[f64; 2]]> {
        let StockShape::Columns { bounds, nx, ny, cols } = &self.shape else { return None };
        let s = bounds.size();
        if s.x <= 0.0 || s.y <= 0.0 {
            return None;
        }
        let ix = ((x - bounds.min.x) / s.x * *nx as f64).floor();
        let iy = ((y - bounds.min.y) / s.y * *ny as f64).floor();
        if ix < 0.0 || iy < 0.0 || ix >= *nx as f64 || iy >= *ny as f64 {
            return None;
        }
        Some(cols[ix as usize + iy as usize * nx].as_slice())
    }

    /// Round about a line along `u`.
    pub fn is_bar_along(&self, u: DVec3) -> bool {
        matches!(self.shape, StockShape::Cylinder { axis, .. } if axis.cross(u).length() < 1e-6)
    }

    /// How far the blank (a bar, else its envelope box) stands out from
    /// `origin` in the direction `d`, within `w` to either side along `p`
    /// (both across the axis the chuck turns about): where a jaw meets it.
    pub fn reach_at_jaw(&self, origin: DVec3, d: DVec3, p: DVec3, w: f64) -> f64 {
        if let StockShape::Cylinder { center, radius, .. } = self.shape {
            if self.is_bar_along(d.cross(p)) {
                return (center - origin).dot(d) + radius;
            }
        }
        let c: Vec<(f64, f64)> = (0..8)
            .map(|i| {
                let (a, b) = (self.aabb.min, self.aabb.max);
                let q = dvec3(
                    if i & 1 == 0 { a.x } else { b.x },
                    if i & 2 == 0 { a.y } else { b.y },
                    if i & 4 == 0 { a.z } else { b.z },
                ) - origin;
                (q.dot(p), q.dot(d))
            })
            .collect();
        // The outline's highest place within the strip lies on a line
        // between two corners.
        let mut best = 0.0f64;
        for a in &c {
            for b in &c {
                let at = |x: f64| a.1 + (b.1 - a.1) * (x - a.0) / (b.0 - a.0);
                if a.0.abs() <= w {
                    best = best.max(a.1);
                }
                for x in [-w, w] {
                    if (a.0 < x) != (b.0 < x) {
                        best = best.max(at(x));
                    }
                }
            }
        }
        best
    }

    /// Round blank along `axis` (world X, Y or Z): centre `center`,
    /// diameter `d`, length `len` (2026-12-06).
    pub fn cylinder_along(center: DVec3, axis: DVec3, d: f64, len: f64) -> Self {
        let r = 0.5 * d.max(0.0);
        let half = 0.5 * len.max(0.0);
        let a = if axis.length_squared() < 1e-12 { DVec3::Z } else { axis.normalize() };
        let ext = a.abs() * half + (DVec3::ONE - a.abs()) * r;
        Self {
            aabb: Aabb { min: center - ext, max: center + ext },
            margin: 0.0,
            bottom_flush: false,
            shape: StockShape::Cylinder { center, radius: r, half_len: half, axis: a, bore: 0.0 },
        }
    }

    #[cfg(test)]
    /// Rectangular blank with arbitrary orientation. Envelope AABB is the OBB hull.
    pub fn from_oriented_box(
        center: DVec3,
        x: DVec3,
        y: DVec3,
        z: DVec3,
        half_extents: DVec3,
    ) -> Self {
        let x = x.normalize_or_zero();
        let y = y.normalize_or_zero();
        let z = z.normalize_or_zero();
        let hx = half_extents.x.abs();
        let hy = half_extents.y.abs();
        let hz = half_extents.z.abs();
        let corners = obb_corners(center, x, y, z, dvec3(hx, hy, hz));
        let mut min = DVec3::splat(f64::INFINITY);
        let mut max = DVec3::splat(f64::NEG_INFINITY);
        for c in corners {
            min = min.min(c);
            max = max.max(c);
        }
        Self {
            aabb: Aabb { min, max },
            margin: 0.0,
            bottom_flush: false,
            shape: StockShape::OrientedBox {
                center,
                x,
                y,
                z,
                half_extents: dvec3(hx, hy, hz),
            },
        }
    }

    #[cfg(test)]
    /// Build an occupancy solid by sampling `contains` on a regular grid inside `bounds`.
    ///
    /// Cell size = `bounds.size() / (nx,ny,nz)`. Material-free cells stay empty.
    pub fn from_occupancy_sample(
        bounds: Aabb,
        resolution: usize,
        contains: impl FnMut(DVec3) -> bool,
    ) -> Self {
        let n = resolution.clamp(4, 128);
        Self::from_occupancy_sample_dims(bounds, n, n, n, contains)
    }

    /// Anisotropic occupancy grid (per-axis cell counts).
    pub fn from_occupancy_sample_dims(
        bounds: Aabb,
        nx: usize,
        ny: usize,
        nz: usize,
        mut contains: impl FnMut(DVec3) -> bool,
    ) -> Self {
        let nx = nx.clamp(4, 128);
        let ny = ny.clamp(4, 128);
        let nz = nz.clamp(4, 128);
        let size = bounds.size();
        let mut occupied = vec![false; nx * ny * nz];
        for iz in 0..nz {
            for iy in 0..ny {
                for ix in 0..nx {
                    let p = dvec3(
                        bounds.min.x + (ix as f64 + 0.5) * size.x / nx as f64,
                        bounds.min.y + (iy as f64 + 0.5) * size.y / ny as f64,
                        bounds.min.z + (iz as f64 + 0.5) * size.z / nz as f64,
                    );
                    occupied[ix + iy * nx + iz * nx * ny] = contains(p);
                }
            }
        }
        Self {
            aabb: bounds,
            margin: 0.0,
            bottom_flush: false,
            shape: StockShape::Occupancy {
                bounds,
                nx,
                ny,
                nz,
                occupied,
            },
        }
    }

    /// Plan occupancy dimensions from envelope size and a max cell edge [mm].
    ///
    /// Returns `(nx, ny, nz, cell_mm, capped)` where `capped` means at least one
    /// axis hit `max_cells_per_axis` so the actual cell is **larger** than requested.
    /// Plan RestVolume3D / Occupancy grid dimensions.
    ///
    /// Productive callers pass `max_cells_per_axis = 128` (Phase 10–12 default).
    /// Diagnostic studies (Phase 12.7) may pass 192/256; the hard ceiling is 512.
    pub fn plan_occupancy_dims(
        bounds: &Aabb,
        max_cell_mm: f64,
        max_cells_per_axis: usize,
    ) -> (usize, usize, usize, DVec3, bool) {
        let max_n = max_cells_per_axis.clamp(8, 512);
        let size = bounds.size();
        let max_cell = max_cell_mm.max(1e-6);
        let mut capped = false;
        let mut dim = |extent: f64| -> usize {
            if extent < 1e-9 {
                return 8;
            }
            let want = (extent / max_cell).ceil() as usize;
            let n = want.clamp(8, max_n);
            if n < want {
                capped = true;
            }
            n
        };
        let nx = dim(size.x);
        let ny = dim(size.y);
        let nz = dim(size.z);
        let cell = dvec3(size.x / nx as f64, size.y / ny as f64, size.z / nz as f64);
        (nx, ny, nz, cell, capped)
    }

    #[cfg(test)]
    /// Build Occupancy stock from one or more **world-space** closed body meshes.
    ///
    /// Rejects open / non-manifold / zero-volume meshes instead of inventing a
    /// fake solid. Multi-body: a cell is occupied if inside **any** mesh (union).
    ///
    /// Legacy: fixed isotropic `resolution` (clamped 4…128).
    pub fn try_from_world_meshes(
        meshes: &[(Vec<DVec3>, Vec<u32>)],
        margin: f64,
        resolution: usize,
    ) -> Result<Self, StockMeshReject> {
        Self::try_from_world_meshes_ex(meshes, margin, OccupancyBuildRequest::Fixed(resolution))
            .map(|(s, _)| s)
    }

    /// Occupancy from meshes with either fixed resolution or max cell size [mm].
    pub fn try_from_world_meshes_ex(
        meshes: &[(Vec<DVec3>, Vec<u32>)],
        margin: f64,
        request: OccupancyBuildRequest,
    ) -> Result<(Self, OccupancyBuildReport), StockMeshReject> {
        if meshes.is_empty() {
            return Err(StockMeshReject::NoBodyMesh);
        }
        let mut min = DVec3::splat(f64::INFINITY);
        let mut max = DVec3::splat(f64::NEG_INFINITY);
        let mut any_vert = false;
        let mut total_vol = 0.0;
        let mut prepared: Vec<(Vec<DVec3>, Vec<u32>)> = Vec::with_capacity(meshes.len());
        for (verts, indices) in meshes {
            if verts.is_empty() || indices.len() < 3 {
                return Err(StockMeshReject::NoBodyMesh);
            }
            // Weld tessellation seams; accept near-closed display meshes.
            let Some((pv, pi)) = triangle_mesh_usable_as_solid(verts, indices, 1e-4) else {
                return Err(StockMeshReject::NotManifoldClosed);
            };
            let vol = triangle_mesh_volume(&pv, &pi);
            if vol < 1e-9 {
                return Err(StockMeshReject::DegenerateVolume);
            }
            total_vol += vol;
            for v in &pv {
                min = min.min(*v);
                max = max.max(*v);
                any_vert = true;
            }
            prepared.push((pv, pi));
        }
        if !any_vert || total_vol < 1e-9 {
            return Err(StockMeshReject::DegenerateVolume);
        }
        let m = margin.max(0.0);
        let bounds = Aabb {
            min: min - DVec3::splat(m),
            max: max + DVec3::splat(m),
        };
        let aabb_vol = {
            let s = bounds.size();
            (s.x * s.y * s.z).max(1e-12)
        };
        // Volume must be a plausible fraction of the envelope (guards open shells).
        if total_vol < aabb_vol * 1e-6 {
            return Err(StockMeshReject::DegenerateVolume);
        }
        let (nx, ny, nz, cell_mm, capped, _) = match request {
            OccupancyBuildRequest::Fixed(n) => {
                let n = n.clamp(4, 128);
                let s = bounds.size();
                (
                    n,
                    n,
                    n,
                    dvec3(s.x / n as f64, s.y / n as f64, s.z / n as f64),
                    false,
                    None,
                )
            }
            OccupancyBuildRequest::MaxCellMm {
                max_cell_mm,
                max_cells_per_axis,
            } => {
                let (nx, ny, nz, cell, capped) =
                    Self::plan_occupancy_dims(&bounds, max_cell_mm, max_cells_per_axis);
                (nx, ny, nz, cell, capped, Some(max_cell_mm))
            }
        };
        let bodies: Vec<InsideMesh> = prepared.iter().map(|(v, i)| InsideMesh::new(v, i)).collect();
        let stock = Self::from_occupancy_sample_dims(bounds, nx, ny, nz, |p| bodies.iter().any(|b| b.contains(p)));
        match &stock.shape {
            StockShape::Occupancy { occupied, .. } => {
                if !occupied.iter().any(|&o| o) {
                    return Err(StockMeshReject::EmptyOccupancy);
                }
            }
            _ => return Err(StockMeshReject::EmptyOccupancy),
        }
        let report = OccupancyBuildReport {
            nx,
            nz,
            cell_mm,
            capped,
        };
        Ok((Self { margin: m, ..stock }, report))
    }

    #[cfg(test)]
    /// Occupancy cell size [mm] if shape is Occupancy.
    pub fn occupancy_cell_mm(&self) -> Option<DVec3> {
        match &self.shape {
            StockShape::Occupancy {
                bounds, nx, ny, nz, ..
            } => {
                let s = bounds.size();
                Some(dvec3(
                    s.x / (*nx as f64).max(1.0),
                    s.y / (*ny as f64).max(1.0),
                    s.z / (*nz as f64).max(1.0),
                ))
            }
            _ => None,
        }
    }

    pub fn is_occupancy(&self) -> bool {
        matches!(self.shape, StockShape::Occupancy { .. })
    }

    pub fn shape_kind_label(&self) -> &'static str {
        match self.shape {
            StockShape::Aabb => "Aabb",
            StockShape::OrientedBox { .. } => "OrientedBox",
            StockShape::Cylinder { .. } => "Cylinder",
            StockShape::Occupancy { .. } => "Occupancy",
            StockShape::Columns { .. } => "Columns",
            StockShape::Blocks(_) => "Blocks",
        }
    }

    pub fn size(&self) -> DVec3 {
        self.aabb.size()
    }

    #[cfg(test)]
    pub fn volume(&self) -> f64 {
        match &self.shape {
            StockShape::Blocks(b) => b.iter().map(|b| b.stock.volume()).sum(),
            StockShape::Aabb => {
                let s = self.size();
                s.x * s.y * s.z
            }
            StockShape::OrientedBox { half_extents, .. } => {
                8.0 * half_extents.x * half_extents.y * half_extents.z
            }
            StockShape::Cylinder { radius, half_len, bore, .. } => {
                std::f64::consts::PI * (radius * radius - bore * bore) * 2.0 * half_len
            }
            StockShape::Occupancy {
                bounds,
                nx,
                ny,
                nz,
                occupied,
            } => {
                let cell = bounds.size().x / *nx as f64
                    * (bounds.size().y / *ny as f64)
                    * (bounds.size().z / *nz as f64);
                occupied.iter().filter(|&&o| o).count() as f64 * cell
            }
            StockShape::Columns { bounds, nx, ny, cols } => {
                let a = bounds.size().x / *nx as f64 * (bounds.size().y / *ny as f64);
                cols.iter().flatten().map(|iv| iv[1] - iv[0]).sum::<f64>() * a
            }
        }
    }

    /// True if world point is inside the **actual** stock solid (not merely the envelope).
    pub fn contains_world(&self, p: DVec3) -> bool {
        match &self.shape {
            StockShape::Aabb => point_in_aabb(p, &self.aabb),
            StockShape::Blocks(b) => b.iter().any(|b| b.stock.contains_world(p)),
            StockShape::OrientedBox {
                center,
                x,
                y,
                z,
                half_extents,
            } => {
                let d = p - *center;
                let lx = d.dot(*x).abs();
                let ly = d.dot(*y).abs();
                let lz = d.dot(*z).abs();
                lx <= half_extents.x + 1e-9
                    && ly <= half_extents.y + 1e-9
                    && lz <= half_extents.z + 1e-9
            }
            StockShape::Cylinder { center, radius, half_len, axis, bore } => {
                let d = p - *center;
                let along = d.dot(*axis);
                let r2 = d.length_squared() - along * along;
                along.abs() <= half_len + 1e-9 && r2 <= (radius + 1e-9) * (radius + 1e-9) && (*bore <= 0.0 || r2 >= (bore - 1e-9).max(0.0).powi(2))
            }
            StockShape::Occupancy {
                bounds,
                nx,
                ny,
                nz,
                occupied,
            } => {
                if !point_in_aabb(p, bounds) {
                    return false;
                }
                let size = bounds.size();
                if size.x < 1e-12 || size.y < 1e-12 || size.z < 1e-12 {
                    return false;
                }
                let ix = ((p.x - bounds.min.x) / size.x * *nx as f64).floor() as isize;
                let iy = ((p.y - bounds.min.y) / size.y * *ny as f64).floor() as isize;
                let iz = ((p.z - bounds.min.z) / size.z * *nz as f64).floor() as isize;
                if ix < 0
                    || iy < 0
                    || iz < 0
                    || ix >= *nx as isize
                    || iy >= *ny as isize
                    || iz >= *nz as isize
                {
                    return false;
                }
                occupied[ix as usize + iy as usize * *nx + iz as usize * *nx * *ny]
            }
            StockShape::Columns { .. } => {
                self.column_at(p.x, p.y).is_some_and(|c| c.iter().any(|iv| p.z >= iv[0] - 1e-9 && p.z <= iv[1] + 1e-9))
            }
        }
    }

    /// World corners used to derive projected UV bounds (shape hull, not inflated empty corners
    /// beyond the solid — for `Aabb` shape this is the envelope itself).
    pub fn solid_corners(&self) -> Vec<DVec3> {
        match &self.shape {
            StockShape::Aabb => aabb_corners(&self.aabb).to_vec(),
            StockShape::Blocks(b) => b.iter().flat_map(|b| b.stock.solid_corners()).collect(),
            StockShape::OrientedBox {
                center,
                x,
                y,
                z,
                half_extents,
            } => obb_corners(*center, *x, *y, *z, *half_extents).to_vec(),
            StockShape::Cylinder { center, radius, half_len, axis, .. } => {
                // Circumscribed 32-gon at both ends: its hull holds the solid.
                let n = 32;
                let rr = radius / (std::f64::consts::PI / n as f64).cos();
                let (e1, e2) = cylinder_basis(*axis);
                let mut out = Vec::with_capacity(2 * n);
                for k in 0..n {
                    let a = 2.0 * std::f64::consts::PI * k as f64 / n as f64;
                    for dz in [-*half_len, *half_len] {
                        out.push(*center + e1 * (rr * a.cos()) + e2 * (rr * a.sin()) + *axis * dz);
                    }
                }
                out
            }
            StockShape::Occupancy {
                bounds,
                nx,
                ny,
                nz,
                occupied,
            } => {
                // Corners of occupied cells (sampled); fall back to bounds if empty.
                let mut out = Vec::new();
                let size = bounds.size();
                let sx = size.x / *nx as f64;
                let sy = size.y / *ny as f64;
                let sz = size.z / *nz as f64;
                for iz in 0..*nz {
                    for iy in 0..*ny {
                        for ix in 0..*nx {
                            if !occupied[ix + iy * *nx + iz * *nx * *ny] {
                                continue;
                            }
                            let min = dvec3(
                                bounds.min.x + ix as f64 * sx,
                                bounds.min.y + iy as f64 * sy,
                                bounds.min.z + iz as f64 * sz,
                            );
                            let max = min + dvec3(sx, sy, sz);
                            out.extend(aabb_corners(&Aabb { min, max }));
                        }
                    }
                }
                if out.is_empty() {
                    aabb_corners(bounds).to_vec()
                } else {
                    out
                }
            }
            StockShape::Columns { .. } => aabb_corners(&self.aabb).to_vec(),
        }
    }

    /// Intersection of the approach ray `origin + t * dir` with the solid as local-Z interval
    /// when `origin` has local z=0 and `dir` is the unit approach (CutFrame +Z).
    ///
    /// Returns `(t_enter, t_exit)` in the same parameter as local Z, or `None` if empty.
    pub fn ray_solid_interval(&self, origin: DVec3, dir: DVec3) -> Option<(f64, f64)> {
        match &self.shape {
            StockShape::Aabb => ray_aabb_interval(origin, dir, &self.aabb),
            // Through several blocks: from the first to the last material (air
            // between counts as material, never less). From above it is one.
            StockShape::Blocks(b) => b
                .iter()
                .filter_map(|b| b.stock.ray_solid_interval(origin, dir))
                .reduce(|a, b| (a.0.min(b.0), a.1.max(b.1))),
            StockShape::OrientedBox {
                center,
                x,
                y,
                z,
                half_extents,
            } => {
                // Transform ray into OBB local (AABB at origin ± half).
                let o = origin - *center;
                let o_l = dvec3(o.dot(*x), o.dot(*y), o.dot(*z));
                let d_l = dvec3(dir.dot(*x), dir.dot(*y), dir.dot(*z));
                let local_bb = Aabb {
                    min: -*half_extents,
                    max: *half_extents,
                };
                ray_aabb_interval(o_l, d_l, &local_bb)
            }
            StockShape::Cylinder { center, radius, half_len, axis, .. } => {
                // In the cylinder's own frame (its axis as local Z). A bore
                // counts as material here: from the first to the last.
                let (e1, e2) = cylinder_basis(*axis);
                let to = |v: DVec3| DVec3::new(v.dot(e1), v.dot(e2), v.dot(*axis));
                ray_cylinder_interval(to(origin - *center), to(dir), *radius, *half_len)
            }
            StockShape::Occupancy { .. } => {
                // Analytical ray–voxel is heavy; caller should use column sampling via contains.
                None
            }
            // A vertical ray: from the column's lowest to its highest
            // material (a gap between counts as material, never less);
            // any other direction is sampled by the caller.
            StockShape::Columns { .. } => {
                if dir.x.abs() > 1e-9 || dir.y.abs() > 1e-9 || dir.z.abs() < 1e-9 {
                    return None;
                }
                let c = self.column_at(origin.x, origin.y)?;
                let (a, b) = (c.first()?[0], c.last()?[1]);
                let (t0, t1) = ((a - origin.z) / dir.z, (b - origin.z) / dir.z);
                Some((t0.min(t1), t0.max(t1)))
            }
        }
    }

    /// The bore of a tube (radius; 0: solid or no round stock).
    pub fn bore(&self) -> f64 {
        match self.shape {
            StockShape::Cylinder { bore, .. } => bore,
            _ => 0.0,
        }
    }

    /// The round stock as a tube with this bore (radius).
    pub fn with_bore(mut self, r: f64) -> Self {
        if let StockShape::Cylinder { bore, .. } = &mut self.shape {
            *bore = r.max(0.0);
        }
        self
    }

    /// Inside the stock, a tube's bore counted as material: where a rapid
    /// has no business.
    pub fn encloses(&self, p: DVec3) -> bool {
        match &self.shape {
            StockShape::Cylinder { bore, .. } if *bore > 0.0 => self.clone().with_bore(0.0).contains_world(p),
            StockShape::Blocks(b) => b.iter().any(|b| b.stock.encloses(p)),
            _ => self.contains_world(p),
        }
    }

    /// The triangle of a part's surface keeps out of the bore of the tube it
    /// lies in (`tol` [mm]).
    pub fn bore_clear_of(&self, t: [DVec3; 3], tol: f64) -> bool {
        match &self.shape {
            StockShape::Cylinder { center, axis, bore, .. } => *bore <= 0.0 || inner_reach(*center, *axis, t) >= bore - tol,
            StockShape::Blocks(b) => b.iter().filter(|b| b.stock.bore() > 0.0 && b.stock.encloses((t[0] + t[1] + t[2]) / 3.0)).all(|b| b.stock.bore_clear_of(t, tol)),
            _ => true,
        }
    }

    /// The material on the ray `origin + t * dir`: one interval, two through
    /// a tube's bore ([`Self::ray_solid_interval`] spans both).
    pub fn ray_material(&self, origin: DVec3, dir: DVec3) -> Vec<(f64, f64)> {
        if let StockShape::Blocks(b) = &self.shape {
            if b.iter().any(|b| b.stock.bore() > 0.0) {
                let mut all: Vec<_> = b.iter().flat_map(|b| b.stock.ray_material(origin, dir)).collect();
                all.sort_by(|a, b| a.0.total_cmp(&b.0));
                return all;
            }
        }
        let Some((t0, t1)) = self.ray_solid_interval(origin, dir) else { return Vec::new() };
        let StockShape::Cylinder { center, half_len, axis, bore, .. } = &self.shape else { return vec![(t0, t1)] };
        if *bore <= 0.0 {
            return vec![(t0, t1)];
        }
        let (e1, e2) = cylinder_basis(*axis);
        let to = |v: DVec3| DVec3::new(v.dot(e1), v.dot(e2), v.dot(*axis));
        let Some((b0, b1)) = ray_cylinder_interval(to(origin - *center), to(dir), *bore, *half_len) else { return vec![(t0, t1)] };
        [(t0, b0), (b1, t1)].into_iter().filter(|(a, b)| b - a > 1e-9).collect()
    }

    /// Sample column along `dir` between `t_lo`..`t_hi` using `contains_world`.
    /// Returns `(t_min_hit, t_max_hit)` or None.
    pub fn sample_column_interval(
        &self,
        origin: DVec3,
        dir: DVec3,
        t_lo: f64,
        t_hi: f64,
        steps: usize,
    ) -> Option<(f64, f64)> {
        if let Some(iv) = self.ray_solid_interval(origin, dir) {
            return Some(iv);
        }
        let steps = steps.max(8);
        let mut t_min = f64::INFINITY;
        let mut t_max = f64::NEG_INFINITY;
        for i in 0..=steps {
            let t = t_lo + (t_hi - t_lo) * (i as f64 / steps as f64);
            let p = origin + dir * t;
            if self.contains_world(p) {
                t_min = t_min.min(t);
                t_max = t_max.max(t);
            }
        }
        if t_min.is_finite() {
            Some((t_min, t_max))
        } else {
            None
        }
    }
}

/// How near the triangle `t` of a part's surface comes to the line through
/// `center` along `axis`. A facet of a bore dips below the round it stands
/// for: up to [`FACET_DIP_MM`] it counts at its corners.
pub fn inner_reach(center: DVec3, axis: DVec3, t: [DVec3; 3]) -> f64 {
    const FACET_DIP_MM: f64 = 0.3;
    let (e1, e2) = cylinder_basis(axis);
    let q = t.map(|p| glam::DVec2::new((p - center).dot(e1), (p - center).dot(e2)));
    let corners = q.iter().map(|p| p.length()).fold(f64::INFINITY, f64::min);
    let edges = [(q[0], q[1]), (q[1], q[2]), (q[2], q[0])];
    let near = edges
        .iter()
        .map(|(a, b)| {
            let d = *b - *a;
            let s = if d.length_squared() > 1e-24 { (-a.dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
            (*a + d * s).length()
        })
        .fold(corners, f64::min);
    let turns = edges.map(|(a, b)| a.perp_dot(b));
    let flat = (q[1] - q[0]).perp_dot(q[2] - q[0]).abs() < 1e-12;
    let near = if !flat && (turns.iter().all(|v| *v >= 0.0) || turns.iter().all(|v| *v <= 0.0)) { 0.0 } else { near };
    // (NaN: nobody can tell, as if it reached the middle.)
    if !near.is_finite() {
        0.0
    } else if near >= corners - FACET_DIP_MM {
        corners
    } else {
        near
    }
}

/// A path whose feed moves touch no material of vertical columns
/// (`material(x, y, z_lo, z_hi)`: any between; `cell` their spacing): every
/// sample of the tool along them — its centre and a ring a column inside
/// its edge (a column claims its whole cell), from 0.05 mm above the tip up
/// the flutes — meets none. `false` on a rotary path or any contact.
pub fn path_misses_columns(
    path: &crate::cam::toolpath::Toolpath,
    tool: &crate::cam::tool::CuttingToolSpec,
    cell: f64,
    material: impl Fn(f64, f64, f64, f64) -> bool,
) -> bool {
    use crate::cam::toolpath::MotionType;
    if path.rotary.is_some() || path.points.iter().any(|p| p.rotary_deg.is_some()) {
        return false;
    }
    let probe = ColumnProbe::new(tool, cell);
    for w in path.points.windows(2) {
        if w[1].motion != MotionType::Feed {
            continue;
        }
        let (a, b) = (w[0].position, w[1].position);
        let n = ((b - a).length() / probe.step).ceil().max(1.0) as usize;
        if (0..=n).any(|i| probe.touches(a.lerp(b, i as f64 / n as f64), &material)) {
            return false;
        }
    }
    true
}

/// The tool sampled against material columns ([`path_misses_columns`]).
struct ColumnProbe {
    r: f64,
    ring: f64,
    reach: f64,
    /// Spacing of the samples along a move.
    step: f64,
    /// More samples under the tool (offsets from its centre).
    inner: Vec<(f64, f64)>,
}

impl ColumnProbe {
    fn new(tool: &crate::cam::tool::CuttingToolSpec, cell: f64) -> Self {
        let r = 0.5 * tool.diameter;
        Self {
            r,
            ring: r - (cell * std::f64::consts::SQRT_2 + 0.05),
            reach: tool.flute_length.max(r).max(1.0),
            step: (0.25 * r).clamp(0.2, 1.0),
            inner: Vec::new(),
        }
    }

    /// Samples at most 1 mm apart all over the tool: a rib or a corner that
    /// stands between its centre and its rim is seen, too.
    fn all_over(mut self) -> Self {
        let rings = self.ring.max(0.0).ceil() as usize;
        for i in 1..=rings {
            let rr = self.ring * i as f64 / rings as f64;
            let n = (std::f64::consts::TAU * rr).ceil().max(6.0) as usize;
            self.inner.extend((0..n).map(|k| (k as f64 * std::f64::consts::TAU / n as f64).sin_cos()).map(|(s, c)| (rr * c, rr * s)));
        }
        self
    }

    /// The tool with its tip at `c` meets material.
    fn touches(&self, c: DVec3, material: &impl Fn(f64, f64, f64, f64) -> bool) -> bool {
        let (lo, hi) = (c.z + 0.05, c.z + self.reach);
        if material(c.x, c.y, lo, hi) {
            return true;
        }
        self.ring > 0.0
            && (0..12).any(|k| {
                let a = k as f64 * std::f64::consts::TAU / 12.0;
                material(c.x + self.ring * a.cos(), c.y + self.ring * a.sin(), lo, hi)
            })
            || self.inner.iter().any(|(x, y)| material(c.x + x, c.y + y, lo, hi))
    }
}

/// A rest path of a later clamping (2026-12-23): of the feed moves of
/// `path` (spindle along +Z) only the stretches that cut material of the
/// columns (`material`, as in [`path_misses_columns`]), each lengthened by
/// the tool radius and 1 mm on both ends so the tool goes down and up in
/// the room the clamping before cleared: down at feed from the path's top,
/// along, up at rapid. `false` when nothing of it cuts (the path then holds
/// its first point only).
pub fn trim_path_to_columns(
    path: &mut crate::cam::toolpath::Toolpath,
    tool: &crate::cam::tool::CuttingToolSpec,
    cell: f64,
    material: impl Fn(f64, f64, f64, f64) -> bool,
) -> bool {
    trim_path(path, ColumnProbe::new(tool, cell), material, None)
}

/// The same on what the operations before left (2026-12-28), looked at all
/// over the tool. The tool goes down again only where nothing stands within
/// `margin` beyond it and `may_descend` agrees — else as far back as the
/// path has such a place, at the latest where it went down itself. A way
/// through the air shorter than going up and down is kept.
pub fn trim_path_to_rest(
    path: &mut crate::cam::toolpath::Toolpath,
    tool: &crate::cam::tool::CuttingToolSpec,
    cell: f64,
    material: impl Fn(f64, f64, f64, f64) -> bool,
    margin: f64,
    may_descend: impl Fn(DVec3) -> bool,
) -> bool {
    trim_path_hopping(path, tool, cell, material, margin, may_descend, 1.0)
}

/// [`trim_path_to_rest`], going up once the way through the air is longer
/// than `hop` times the way up and down.
fn trim_path_hopping(
    path: &mut crate::cam::toolpath::Toolpath,
    tool: &crate::cam::tool::CuttingToolSpec,
    cell: f64,
    material: impl Fn(f64, f64, f64, f64) -> bool,
    margin: f64,
    may_descend: impl Fn(DVec3) -> bool,
    hop: f64,
) -> bool {
    let probe = ColumnProbe::new(tool, cell).all_over();
    let mut wide = ColumnProbe::new(tool, cell);
    wide.ring = wide.r + margin;
    let wide = wide.all_over();
    let entry = |p: DVec3| may_descend(p) && !wide.touches(p, &material);
    trim_path(path, probe, &material, Some((&entry, hop)))
}

/// The layers of a window in a round tube (`stock`, its bore known; `path`
/// along `frame`'s Z, each layer at most `stepdown` under the one before)
/// only where they meet its wall: the wall falls off across the window, so a
/// flat layer runs through the bore on one side and over the tube on the
/// other. Entries as in [`trim_path_to_rest`].
pub fn trim_path_to_wall(path: &mut crate::cam::toolpath::Toolpath, tool: &crate::cam::tool::CuttingToolSpec, stock: &StockBox, frame: &crate::cam::cut_frame::CutFrame, stepdown: f64) -> bool {
    // The wall is known exactly: the whole cutter counts.
    const EXACT: f64 = -0.03;
    // Up and down go at rapid, several times the feed.
    const HOP: f64 = 0.3;
    for p in &mut path.points {
        p.position = frame.local(p.position);
    }
    // (`lo` stands a little over the tip, `ColumnProbe::touches`.)
    let wall = |x: f64, y: f64, lo: f64, _: f64| {
        stock.ray_material(frame.world(dvec3(x, y, 0.0)), frame.z).iter().any(|(a, b)| b.min(lo + stepdown) - a.max(lo - 0.05) > 1e-6)
    };
    let cuts = trim_path_hopping(path, tool, EXACT, wall, 0.5, |_| true, HOP);
    for p in &mut path.points {
        p.position = frame.world(p.position);
    }
    cuts
}

fn trim_path(
    path: &mut crate::cam::toolpath::Toolpath,
    probe: ColumnProbe,
    material: impl Fn(f64, f64, f64, f64) -> bool,
    entry: Option<(&dyn Fn(DVec3) -> bool, f64)>,
) -> bool {
    use crate::cam::toolpath::{MotionType, MoveRole, ToolpathPoint};
    if path.points.len() < 2 || path.rotary.is_some() || path.points.iter().any(|p| p.rotary_deg.is_some()) {
        return true;
    }
    let lead = probe.r + 1.0;
    let top = path.points.iter().map(|p| p.position.z).fold(f64::NEG_INFINITY, f64::max);
    let first = path.points[0].clone();
    let at = |t: &ToolpathPoint, p: DVec3, motion: MotionType, role: MoveRole| {
        let mut q = t.clone();
        q.position = p;
        q.motion = motion;
        q.role = role;
        q.program_stop = Default::default();
        if motion == MotionType::Rapid {
            // A rapid has no feed (the export refuses one with an F).
            q.feed_rate = None;
        }
        q
    };
    let mut out = vec![first.clone()];
    let mut i = 1;
    while i < path.points.len() {
        if path.points[i].motion != MotionType::Feed {
            i += 1;
            continue;
        }
        // One run of feed moves: its samples with their length along it.
        let start = i - 1;
        while i < path.points.len() && path.points[i].motion == MotionType::Feed {
            i += 1;
        }
        let run = &path.points[start..i];
        let mut samples: Vec<(f64, DVec3, usize)> = vec![(0.0, run[0].position, 1)];
        for (k, w) in run.windows(2).enumerate() {
            let (a, b) = (w[0].position, w[1].position);
            let n = ((b - a).length() / probe.step).ceil().max(1.0) as usize;
            let s0 = samples.last().map_or(0.0, |s| s.0);
            for j in 1..=n {
                let t = j as f64 / n as f64;
                samples.push((s0 + (b - a).length() * t, a.lerp(b, t), k + 1));
            }
        }
        // The stretches to keep, joined where they overlap.
        let mut keep: Vec<[f64; 2]> = Vec::new();
        for (s, p, _) in &samples {
            if !probe.touches(*p, &material) {
                continue;
            }
            match keep.last_mut() {
                Some(k) if s - lead <= k[1] => k[1] = s + lead,
                _ => keep.push([s - lead, s + lead]),
            }
        }
        if let Some((entry, hop)) = entry {
            let mut joined: Vec<[f64; 2]> = Vec::new();
            for mut k in keep {
                let before = joined.last().map_or(0.0, |j| j[1]);
                // Back to a place where the tool may go down.
                while k[0] > before {
                    let at = samples.partition_point(|q| q.0 <= k[0]).max(1) - 1;
                    k[0] = samples[at].0;
                    if k[0] <= before || entry(samples[at].1) {
                        break;
                    }
                    k[0] = if at == 0 { 0.0 } else { samples[at - 1].0 };
                }
                let up_and_down = hop * 2.0 * (top - samples[samples.partition_point(|q| q.0 < k[0]).min(samples.len() - 1)].1.z);
                match joined.last_mut() {
                    Some(j) if k[0] - j[1] <= up_and_down => j[1] = k[1],
                    None if k[0] <= up_and_down => joined.push([0.0, k[1]]),
                    _ => joined.push(k),
                }
            }
            keep = joined;
        }
        let end = samples.last().map_or(0.0, |s| s.0);
        let point_at = |s: f64| -> (DVec3, usize) {
            let s = s.clamp(0.0, end);
            let k = samples.partition_point(|q| q.0 < s).min(samples.len() - 1);
            if k == 0 {
                return (samples[0].1, 1);
            }
            let (a, b) = (&samples[k - 1], &samples[k]);
            let t = if b.0 - a.0 > 1e-12 { (s - a.0) / (b.0 - a.0) } else { 1.0 };
            (a.1.lerp(b.1, t), b.2)
        };
        for k in keep {
            let (p0, m0) = point_at(k[0]);
            let tpl = &run[m0];
            out.push(at(tpl, dvec3(p0.x, p0.y, top), MotionType::Rapid, MoveRole::RapidTraverse));
            // Nothing stands there: down at rapid to just above.
            if entry.is_some() && k[0] > 0.0 && p0.z + 1.0 < top {
                out.push(at(tpl, dvec3(p0.x, p0.y, p0.z + 1.0), MotionType::Rapid, MoveRole::RapidTraverse));
            }
            // Where the path went down itself, it did so at rapid.
            if entry.is_some() && k[0] <= 0.0 {
                out.push(at(tpl, p0, MotionType::Rapid, MoveRole::RapidTraverse));
            } else {
                out.push(at(tpl, p0, MotionType::Feed, MoveRole::Plunge));
            }
            // The corners of the run inside the stretch, then its end.
            let s_first = k[0].max(0.0);
            let s_last = k[1].min(end);
            let mut last = p0;
            for q in samples.iter().filter(|q| q.0 > s_first + 1e-9 && q.0 < s_last - 1e-9) {
                let corner = run[q.2].position;
                if (q.1 - corner).length() < 1e-9 && (corner - last).length() > 1e-9 {
                    out.push(at(&run[q.2], corner, MotionType::Feed, MoveRole::Cut));
                    last = corner;
                }
            }
            let (p1, m1) = point_at(s_last);
            if (p1 - last).length() > 1e-9 {
                out.push(at(&run[m1], p1, MotionType::Feed, MoveRole::Cut));
            }
            out.push(at(&run[m1], dvec3(p1.x, p1.y, top), MotionType::Rapid, MoveRole::RapidTraverse));
        }
    }
    let cuts = out.len() > 1;
    path.points = out;
    path.segment_origins.clear();
    cuts
}

/// Stock thicker than this over a sample of a feature is a rest [mm]
/// (thinner is how exactly the columns know the earlier cuts).
pub const FEATURE_REST_MIN_MM: f64 = 0.5;

/// What stock the clampings before left over a feature ([`feature_rests`]).
#[derive(Debug, Clone, Copy)]
pub struct FeatureRest {
    pub id: crate::scene::object_id::FeatureId,
    /// Share of the room over it that still holds stock (0…1).
    pub share: f64,
    /// Samples with stock thicker than [`FEATURE_REST_MIN_MM`] over them.
    pub thick: usize,
}

/// The stock the clampings before left (`stock`, columns) over each feature
/// of a later clamping, beside the part (`part`, closed triangles in the
/// pose of this clamping), 2026-12-23. Looked at from above: over each
/// sample of the feature's footprint (inside its bounds; for the outer
/// contour beside the part), the room from its lowest point up to its rim
/// (over a face and the contour: up to the part above or the top) and the
/// stock in it outside the part grown by two columns all round (a column
/// claims its whole cell, also where it only touches a wall). A feature
/// all of whose samples lie in the part or off the stock has nothing over
/// it; one with none but samples where the part is not known is left out.
pub fn feature_rests(
    stock: &StockBox,
    part: &[[DVec3; 3]],
    features: &[crate::cam::feature::CamFeature],
) -> Vec<FeatureRest> {
    use crate::cam::feature::FeatureKind;
    let StockShape::Columns { bounds, nx, ny, .. } = &stock.shape else { return Vec::new() };
    let b = stock.aabb;
    let (sx, sy) = (b.size().x, b.size().y);
    if sx <= 0.0 || sy <= 0.0 || part.is_empty() {
        return Vec::new();
    }
    let col_cell = (bounds.size().x / (*nx).max(1) as f64).max(bounds.size().y / (*ny).max(1) as f64);
    let h = 0.25f64.max((sx * sy / 1.5e6).sqrt());
    let (gx, gy) = ((sx / h).ceil() as usize, (sy / h).ceil() as usize);
    let rays = crate::cam::rest_dexel_mesh::cast_vertical_rays(b.min.x, b.min.y, h, h, gx, gy, part);
    let margin = 0.75f64.max(2.0 * col_cell);
    let grow = (margin / h).ceil() as isize;
    let cell_of = |x: f64, y: f64| {
        let (ix, iy) = (((x - b.min.x) / h).floor() as isize, ((y - b.min.y) / h).floor() as isize);
        (ix, iy)
    };
    let ray = |ix: isize, iy: isize| -> Option<&Option<Vec<[f64; 2]>>> {
        (ix >= 0 && iy >= 0 && (ix as usize) < gx && (iy as usize) < gy).then(|| &rays[ix as usize + iy as usize * gx])
    };
    // The part at (x, y) grown by `grow` cells; `None` where it is not known.
    let part_near = |x: f64, y: f64| -> Option<Vec<[f64; 2]>> {
        let (cx, cy) = cell_of(x, y);
        let mut all = Vec::new();
        for j in -grow..=grow {
            for i in -grow..=grow {
                if i * i + j * j > grow * grow {
                    continue;
                }
                match ray(cx + i, cy + j) {
                    // Grown in z as well: columns laid sideways hold their
                    // material a cell into a level wall.
                    Some(Some(c)) => all.extend(c.iter().map(|p| [p[0] - margin, p[1] + margin])),
                    Some(None) => return None,
                    None => {}
                }
            }
        }
        Some(all)
    };
    // Length of stock between `lo` and `hi` outside the grown part at (x, y).
    let rest_at = |x: f64, y: f64, lo: f64, hi: f64| -> Option<f64> {
        let col = stock.column_at(x, y)?;
        let part = part_near(x, y)?;
        let mut len = 0.0;
        for s in col {
            let mut pieces = vec![[s[0].max(lo), s[1].min(hi)]];
            for p in &part {
                pieces = pieces
                    .into_iter()
                    .flat_map(|q| {
                        let mut out = Vec::new();
                        if p[0] > q[0] {
                            out.push([q[0], q[1].min(p[0])]);
                        }
                        if p[1] < q[1] {
                            out.push([q[0].max(p[1]), q[1]]);
                        }
                        out
                    })
                    .filter(|q| q[1] > q[0])
                    .collect();
            }
            len += pieces.iter().map(|q| q[1] - q[0]).sum::<f64>();
        }
        Some(len)
    };
    let mut out = Vec::new();
    for f in features.iter().filter(|f| f.enabled) {
        let Some(fb) = f.bounds else { continue };
        let contour = f.kind == FeatureKind::Contour;
        let (lo, hi) = if contour { (b.min, b.max) } else { (fb.min, fb.max) };
        let inset = |w: f64| (0.25 * w).min(1.0);
        let (x0, x1) = (lo.x + inset(hi.x - lo.x), hi.x - inset(hi.x - lo.x));
        let (y0, y1) = (lo.y + inset(hi.y - lo.y), hi.y - inset(hi.y - lo.y));
        let step = h.max(((x1 - x0).max(0.0) * (y1 - y0).max(0.0) / 4000.0).sqrt());
        let (mx, my) = (((x1 - x0) / step).floor().max(0.0) as usize + 1, ((y1 - y0) / step).floor().max(0.0) as usize + 1);
        let floor = fb.min.z + 0.3;
        // A face and the outer contour: everything over them; any other
        // feature up to its rim (above is the face's, another's rest) — the
        // bounds of a pocket are its floor, its depth goes on from there.
        let top = if matches!(f.kind, FeatureKind::PlanarFace | FeatureKind::Contour) {
            f64::INFINITY
        } else {
            fb.max.z.max(fb.min.z + f.dimensions.depth) + 0.3
        };
        let (mut n, mut room, mut rest, mut thick, mut unknown) = (0usize, 0.0, 0.0, 0usize, 0usize);
        for j in 0..my {
            for i in 0..mx {
                let x = if mx == 1 { 0.5 * (x0 + x1) } else { x0 + i as f64 * step };
                let y = if my == 1 { 0.5 * (y0 + y1) } else { y0 + j as f64 * step };
                // The outer contour: beside the part only.
                if contour {
                    let (cx, cy) = cell_of(x, y);
                    if !matches!(ray(cx, cy), Some(Some(c)) if c.is_empty()) {
                        continue;
                    }
                }
                // The room ends where the part begins again.
                let (cx, cy) = cell_of(x, y);
                let own = match ray(cx, cy) {
                    Some(Some(own)) => own,
                    Some(None) => {
                        unknown += 1;
                        continue;
                    }
                    None => continue,
                };
                let above = own.iter().find(|p| p[1] > floor).map_or(f64::INFINITY, |p| p[0]);
                if above <= floor {
                    continue; // in the part
                }
                let hi = top.min(above).min(b.max.z);
                match rest_at(x, y, floor, hi) {
                    Some(r) => {
                        n += 1;
                        room += (hi - floor).max(0.0);
                        rest += r;
                        thick += usize::from(r > FEATURE_REST_MIN_MM);
                    }
                    None if stock.column_at(x, y).is_some() => unknown += 1,
                    None => {}
                }
            }
        }
        // Every sample in the part or off the stock: nothing over it.
        if n > 0 || unknown == 0 {
            out.push(FeatureRest { id: f.id, share: if room > 0.0 { rest / room } else { 0.0 }, thick });
        }
    }
    out
}

fn point_in_aabb(p: DVec3, bb: &Aabb) -> bool {
    p.x >= bb.min.x - 1e-9
        && p.x <= bb.max.x + 1e-9
        && p.y >= bb.min.y - 1e-9
        && p.y <= bb.max.y + 1e-9
        && p.z >= bb.min.z - 1e-9
        && p.z <= bb.max.z + 1e-9
}

fn aabb_corners(bb: &Aabb) -> [DVec3; 8] {
    [
        dvec3(bb.min.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.min.y, bb.min.z),
        dvec3(bb.min.x, bb.max.y, bb.min.z),
        dvec3(bb.max.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.min.y, bb.max.z),
        dvec3(bb.min.x, bb.max.y, bb.max.z),
        dvec3(bb.max.x, bb.max.y, bb.max.z),
    ]
}

fn obb_corners(center: DVec3, x: DVec3, y: DVec3, z: DVec3, half: DVec3) -> [DVec3; 8] {
    let mut out = [DVec3::ZERO; 8];
    let mut i = 0;
    for sx in [-1.0, 1.0] {
        for sy in [-1.0, 1.0] {
            for sz in [-1.0, 1.0] {
                out[i] = center + x * (sx * half.x) + y * (sy * half.y) + z * (sz * half.z);
                i += 1;
            }
        }
    }
    out
}

/// Ray `o + t·d` (relative to the cylinder centre) against the cylinder
/// along Z of `radius`, |z| ≤ `half_len`: `(t_enter, t_exit)`.
fn ray_cylinder_interval(o: DVec3, d: DVec3, radius: f64, half_len: f64) -> Option<(f64, f64)> {
    // Slab in z.
    let (mut t0, mut t1) = if d.z.abs() < 1e-15 {
        if o.z.abs() > half_len {
            return None;
        }
        (f64::NEG_INFINITY, f64::INFINITY)
    } else {
        let a = (-half_len - o.z) / d.z;
        let b = (half_len - o.z) / d.z;
        (a.min(b), a.max(b))
    };
    // Infinite cylinder x² + y² ≤ r².
    let a = d.x * d.x + d.y * d.y;
    let c = o.x * o.x + o.y * o.y - radius * radius;
    if a < 1e-15 {
        if c > 0.0 {
            return None;
        }
    } else {
        let b = 2.0 * (o.x * d.x + o.y * d.y);
        let disc = b * b - 4.0 * a * c;
        if disc < 0.0 {
            return None;
        }
        let q = disc.sqrt();
        t0 = t0.max((-b - q) / (2.0 * a));
        t1 = t1.min((-b + q) / (2.0 * a));
    }
    (t0 <= t1).then_some((t0, t1))
}

/// Slab ray–AABB: `(t_enter, t_exit)` along `origin + t * dir`.
pub fn ray_aabb_interval(origin: DVec3, dir: DVec3, bb: &Aabb) -> Option<(f64, f64)> {
    let mut tmin = f64::NEG_INFINITY;
    let mut tmax = f64::INFINITY;
    for i in 0..3 {
        let o = origin[i];
        let d = dir[i];
        let bmin = bb.min[i];
        let bmax = bb.max[i];
        if d.abs() < 1e-15 {
            if o < bmin || o > bmax {
                return None;
            }
        } else {
            let mut t1 = (bmin - o) / d;
            let mut t2 = (bmax - o) / d;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            tmin = tmin.max(t1);
            tmax = tmax.min(t2);
            if tmin > tmax {
                return None;
            }
        }
    }
    Some((tmin, tmax))
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;
    use std::f64::consts::FRAC_PI_4;

    #[test]
    fn margin_expands() {
        let bb = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(10.0, 10.0, 10.0),
        };
        let stock = StockBox::from_aabb(bb, 1.0);
        assert!((stock.size().x - 12.0).abs() < 1e-9);
        assert!((stock.volume() - 12.0 * 12.0 * 12.0).abs() < 1e-6);
    }

    #[test]
    fn oriented_box_excludes_aabb_corner_air() {
        // 20×20×10 blank rotated 45° about Z — world AABB has empty corners.
        let half = dvec3(10.0, 10.0, 5.0);
        let c = dvec3(0.0, 0.0, 5.0);
        let ang = FRAC_PI_4;
        let x = dvec3(ang.cos(), ang.sin(), 0.0);
        let y = dvec3(-ang.sin(), ang.cos(), 0.0);
        let z = DVec3::Z;
        let stock = StockBox::from_oriented_box(c, x, y, z, half);
        // Corner of world AABB should be outside the diamond footprint.
        let corner = dvec3(stock.aabb.max.x, stock.aabb.max.y, 5.0);
        assert!(
            !stock.contains_world(corner),
            "AABB corner must be air for 45° blank"
        );
        assert!(stock.contains_world(c));
        // Axis point on blank face along local X.
        let on_face = c + x * 9.0;
        assert!(stock.contains_world(on_face));
    }

    #[test]
    fn occupancy_l_shape_has_air_notch() {
        let bounds = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(20.0, 20.0, 10.0),
        };
        // L: x<12 or y<8
        let stock = StockBox::from_occupancy_sample(bounds, 20, |p| p.x < 12.0 || p.y < 8.0);
        assert!(stock.contains_world(dvec3(5.0, 15.0, 5.0)));
        assert!(stock.contains_world(dvec3(15.0, 5.0, 5.0)));
        assert!(
            !stock.contains_world(dvec3(16.0, 16.0, 5.0)),
            "L notch must be empty"
        );
    }

    fn unit_cube_mesh(min: DVec3, max: DVec3) -> (Vec<DVec3>, Vec<u32>) {
        let (x0, y0, z0) = (min.x, min.y, min.z);
        let (x1, y1, z1) = (max.x, max.y, max.z);
        let verts = vec![
            dvec3(x0, y0, z0),
            dvec3(x1, y0, z0),
            dvec3(x1, y1, z0),
            dvec3(x0, y1, z0),
            dvec3(x0, y0, z1),
            dvec3(x1, y0, z1),
            dvec3(x1, y1, z1),
            dvec3(x0, y1, z1),
        ];
        let indices = vec![
            0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7,
            6, 3, 0, 4, 3, 4, 7,
        ];
        (verts, indices)
    }

    #[test]
    fn mesh_occupancy_from_closed_cube() {
        let mesh = unit_cube_mesh(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 10.0));
        let stock = StockBox::try_from_world_meshes(&[mesh], 0.0, 16).unwrap();
        assert!(stock.is_occupancy());
        assert!(stock.contains_world(dvec3(5.0, 5.0, 5.0)));
        assert!(!stock.contains_world(dvec3(15.0, 5.0, 5.0)));
    }

    #[test]
    fn mesh_occupancy_rejects_open_quad() {
        let verts = vec![
            dvec3(0.0, 0.0, 0.0),
            dvec3(1.0, 0.0, 0.0),
            dvec3(1.0, 1.0, 0.0),
            dvec3(0.0, 1.0, 0.0),
        ];
        let indices = vec![0u32, 1, 2, 0, 2, 3];
        let err = StockBox::try_from_world_meshes(&[(verts, indices)], 0.0, 8).unwrap_err();
        assert_eq!(err, StockMeshReject::NotManifoldClosed);
    }

    #[test]
    fn plan_occupancy_dims_respects_max_cell_and_cap() {
        let bounds = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(100.0, 50.0, 20.0),
        };
        let (nx, ny, nz, cell, capped) = StockBox::plan_occupancy_dims(&bounds, 1.0, 96);
        assert_eq!(nx, 96); // 100/1 → 100 capped to 96
        assert!(capped);
        assert!((cell.x - 100.0 / 96.0).abs() < 1e-9);
        assert_eq!(ny, 50);
        assert_eq!(nz, 20);
        assert!(!cell.y.is_nan());
        let (nx2, _, _, cell2, capped2) = StockBox::plan_occupancy_dims(&bounds, 2.0, 96);
        assert_eq!(nx2, 50);
        assert!(!capped2);
        assert!((cell2.x - 2.0).abs() < 1e-9);
    }

    #[test]
    fn mesh_occupancy_max_cell_reports_mm() {
        let mesh = unit_cube_mesh(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (stock, report) = StockBox::try_from_world_meshes_ex(
            &[mesh],
            0.0,
            OccupancyBuildRequest::MaxCellMm {
                max_cell_mm: 1.0,
                max_cells_per_axis: 96,
            },
        )
        .unwrap();
        assert!(stock.is_occupancy());
        assert!(!report.capped);
        assert_eq!(report.nx, 20);
        assert_eq!(report.nz, 10);
        let cell = stock.occupancy_cell_mm().unwrap();
        assert!((cell.x - 1.0).abs() < 1e-9);
        assert!((cell.z - 1.0).abs() < 1e-9);
    }

    #[test]
    fn mesh_occupancy_l_from_two_boxes_union() {
        // Two closed boxes forming an L (union).
        let a = unit_cube_mesh(dvec3(0.0, 0.0, 0.0), dvec3(12.0, 20.0, 10.0));
        let b = unit_cube_mesh(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 8.0, 10.0));
        let stock = StockBox::try_from_world_meshes(&[a, b], 0.0, 20).unwrap();
        assert!(stock.is_occupancy());
        assert!(stock.contains_world(dvec3(5.0, 15.0, 5.0)));
        assert!(stock.contains_world(dvec3(15.0, 4.0, 5.0)));
        assert!(
            !stock.contains_world(dvec3(16.0, 16.0, 5.0)),
            "L notch must stay empty"
        );
    }

    /// 2026-12-28: a roughing over stock the operations before cleared goes
    /// down again only where it may, takes a short way through the air
    /// along, and cuts every piece that stands.
    #[test]
    fn a_path_is_trimmed_to_what_stands() {
        use crate::cam::toolpath::{MotionType as M, Toolpath, ToolpathPoint};
        let tool = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(1), "d10", 10.0);
        let path = || {
            let p = [(0.0, 20.0, M::Rapid), (0.0, 5.0, M::Rapid), (300.0, 5.0, M::Feed), (300.0, 20.0, M::Rapid)];
            Toolpath::new(crate::scene::object_id::ToolpathId(1), "", p.iter().map(|&(x, z, m)| ToolpathPoint::xyz(dvec3(x, 0.0, z), m).with_rates((m == M::Feed).then_some(500.0), None)).collect())
        };
        // Ribs 1 mm wide at x = 100, 120 and 250, up to z 10.
        let stands = |x: f64, _y: f64, lo: f64, hi: f64| [100.0, 120.0, 250.0].iter().any(|r| (x - r).abs() < 0.5) && lo < 10.0 && hi > 0.0;
        let feeds = |tp: &Toolpath| -> Vec<(f64, f64)> {
            tp.points.windows(2).filter(|w| w[1].motion == M::Feed && w[0].position.x != w[1].position.x).map(|w| (w[0].position.x, w[1].position.x)).collect()
        };
        let mut tp = path();
        assert!(trim_path_to_rest(&mut tp, &tool, 0.2, stands, 3.0, |_| true));
        let f = feeds(&tp);
        assert_eq!(f.len(), 2, "{f:?}");
        for ((a, b), (first, last)) in f.iter().zip([(100.0, 120.0), (250.0, 250.0)]) {
            assert!(*a <= first - 5.0 - 3.0 && *a > first - 20.0 && *b >= last + 5.0 && *b < last + 15.0, "{f:?}");
        }
        assert!(tp.points.iter().all(|p| p.feed_rate.is_some() == (p.motion == M::Feed)));
        // Rapids never go down where something stands.
        for w in tp.points.windows(2).filter(|w| w[1].motion == M::Rapid) {
            let (p, z) = (w[1].position, w[1].position.z);
            assert!(z >= 10.0 || [100.0, 120.0, 250.0].iter().all(|r| (p.x - r).abs() > 5.0), "{p:?}");
        }
        // No place to go down between 200 and 300: back to the one before.
        let mut tp = path();
        assert!(trim_path_to_rest(&mut tp, &tool, 0.2, stands, 3.0, |p| p.x < 190.0));
        assert!(feeds(&tp)[1].0 < 190.0, "{:?}", feeds(&tp));
        // Nowhere: from where the path went down itself.
        let mut tp = path();
        assert!(trim_path_to_rest(&mut tp, &tool, 0.2, stands, 3.0, |_| false));
        assert_eq!(feeds(&tp)[0].0, 0.0);
        assert_eq!(feeds(&tp).len(), 1);
        // Nothing stands: no cut is left.
        let mut tp = path();
        assert!(!trim_path_to_rest(&mut tp, &tool, 0.2, |_, _, _, _| false, 3.0, |_| true));
        assert!(!tp.has_cutting_move());
    }
}

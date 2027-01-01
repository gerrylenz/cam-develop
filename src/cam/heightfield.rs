//! 2.5D height-field stock removal (Phase 10/11) + SDF sample (Phase 15) + F5.
//!
//! # Coordinate systems
//!
//! - **Legacy / world mode** ([`HeightField::from_stock`], `frame = None`):
//!   grid XY = world XY, height = world Z.
//! - **CutFrame mode** ([`HeightField::from_stock_in_frame`], `frame = Some`):
//!   grid XY = CutFrame local UV, height = local Z along approach.
//!   Toolpath tips are converted via [`CutFrame::local`] before milling.
//!
//! [`RestStockQuery::sample_height_xy`] always uses **field coordinates**
//! (local UV when framed, world XY otherwise) — never mix systems in one call.
//!
//! # Stock initialization
//!
//! Uses [`StockBox`] **solid** ([`crate::cam::stock::StockShape`]): AABB, oriented
//! box, or occupancy voxels. The envelope AABB is only a search domain.
//! There is **no OCCT B-Rep stock**; occupancy is an explicit approximation.
//!
//! # Tool removal profiles
//!
//! - [`RemovalProfile::FlatEnd`] — EndMill / FaceMill: flat disk at tip Z.
//! - [`RemovalProfile::BallNose`] — BallMill: lower hemisphere
//!   `z = tip_z + R − √(R² − d²)` (tool axis = field +Z). Error ≤ one cell
//!   diagonally when the true axis differs from the field height axis.
//! - [`RemovalProfile::Torus`] — bull nose (corner radius r): flat to
//!   `R − r`, then the quarter circle `z = tip_z + r − √(r² − (d − R + r)²)`.
//!
//! Rapids never cut. Frame changes use [`HeightField::remap_remaining_to_frame`].

use crate::cad::geometry::RenderMeshData;
use crate::cam::cut_frame::CutFrame;
use crate::cam::geometry_prep::{SignedDistanceField};
#[cfg(test)]
use crate::cam::geometry_prep::{SpatialVolume};
use crate::cam::stock::StockBox;
use crate::cam::tool::ToolKind;
use crate::cam::toolpath::{MotionType, Toolpath};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{BodyId, MeshId};
use glam::{DVec3, dvec3};

/// 2.5D stock-removal tool profile in field coordinates.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RemovalProfile {
    /// Flat end / face mill disk at tip Z.
    #[default]
    FlatEnd,
    /// Ball-nose: southern hemisphere (tip = south pole) + cylindrical flute (Phase 10.2).
    BallNose,
    /// Cutting volume not modelled (Phase 10.3): unknown solids.
    /// Must not be silently treated as FlatEnd or BallNose.
    Unsupported,
    /// Bull nose (Torusfräser): flat bottom up to `R − r`, the corner a
    /// quarter circle of radius `corner_radius_um` µm, cylinder above.
    Torus { corner_radius_um: u32 },
    /// Chamfer mill: cone from the flat tip (radius `tip_radius_um` µm) with
    /// half angle `half_angle_mdeg` (milli-degrees) up to the tool radius,
    /// cylinder above. Integers keep the profile `Eq` / `Copy`.
    Cone { half_angle_mdeg: u32, tip_radius_um: u32 },
    /// Centre drill: a pilot with a drill point, then its 60° cone up to the
    /// tool radius ([`crate::cam::tool::CentreForm`]).
    Centre { pilot_d_um: u32, pilot_len_um: u32 },
}

/// Cone of a chamfer mill: tool radius at height `h` above the tip.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConeShape {
    /// tan(half angle).
    pub tan_half: f64,
    /// Radius of the flat tip [mm].
    pub tip_r: f64,
    /// Centre drill: the pilot below the cone.
    pub pilot: Option<crate::cam::tool::CentreForm>,
}

impl ConeShape {
    /// Radius of the cone at height `h` ≥ 0 above the tip, capped at `radius`.
    pub fn radius_at(&self, h: f64, radius: f64) -> f64 {
        let h = h.max(0.0);
        let r = match &self.pilot {
            None => self.tip_r + h * self.tan_half,
            Some(p) if h < p.point_height() => 0.5 * p.diameter * h / p.point_height(),
            Some(p) => 0.5 * p.diameter + (h - p.length).max(0.0) * self.tan_half,
        };
        r.min(radius)
    }

    /// Height above the tip where the cone reaches `d` (d ≤ tip radius → 0).
    pub fn height_at(&self, d: f64) -> f64 {
        match &self.pilot {
            None => (d - self.tip_r).max(0.0) / self.tan_half.max(1e-9),
            Some(p) => p.height_at(2.0 * d),
        }
    }
}

/// Corner of a bull nose: tool radius at height `h` above the tip and
/// height of the surface at radial distance `d` (tool radius `radius`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TorusShape {
    /// Corner radius r [mm] (0 < r ≤ R).
    pub corner_r: f64,
}

impl TorusShape {
    /// Radius of the tool body at height `h` ≥ 0 above the tip.
    pub fn radius_at(&self, h: f64, radius: f64) -> f64 {
        let r = self.corner_r.min(radius);
        if h >= r {
            return radius;
        }
        let dy = r - h.max(0.0);
        radius - r + (r * r - dy * dy).max(0.0).sqrt()
    }

    /// Height above the tip of the tool surface at radial distance `d`
    /// (d ≤ R − r → 0; beyond R: the corner's top, r).
    pub fn height_at(&self, d: f64, radius: f64) -> f64 {
        let r = self.corner_r.min(radius);
        let dx = (d - (radius - r)).max(0.0);
        if dx >= r {
            return r;
        }
        r - (r * r - dx * dx).max(0.0).sqrt()
    }
}

impl RemovalProfile {
    #[cfg(test)]
    /// Map a stored tool kind. Prefer [`Self::from_tool`] when corner radius is known —
    /// `EndMill` with `corner_radius > 0` normalizes to BullNose → Torus.
    pub fn from_tool_kind(kind: ToolKind) -> Self {
        Self::from_tool_kind_and_corner(kind, 0.0)
    }

    pub fn from_tool_kind_and_corner(kind: ToolKind, corner_radius: f64) -> Self {
        match kind.normalize(corner_radius) {
            ToolKind::BallMill => Self::BallNose,
            ToolKind::BullNose if corner_radius > 1e-6 => Self::torus(corner_radius),
            ToolKind::BullNose => Self::Unsupported,
            ToolKind::EndMill | ToolKind::FaceMill => Self::FlatEnd,
            // Drills / chamfer / taper: HF disk approximation (existing); not BullMill.
            _ => Self::FlatEnd,
        }
    }

    pub fn from_tool(tool: &crate::cam::tool::CuttingToolSpec) -> Self {
        // Chamfer mill with a known angle: its cone (a disk of the full Ø
        // would cut a step where the chamfer is).
        if tool.kind.normalize(tool.corner_radius) == ToolKind::ChamferMill {
            if let Some(theta) = tool.tip_angle_deg.filter(|t| *t > 1.0 && *t < 179.0) {
                return Self::cone(theta * 0.5, tool.tip_diameter * 0.5);
            }
        }
        // Taper mill with a known (half) angle: its cone, not a disk of the
        // full Ø (2026-12-06, engraving).
        if tool.kind.normalize(tool.corner_radius) == ToolKind::TaperMill {
            if let Some((tip_r, tan)) = tool.engraving_cone() {
                return Self::cone(tan.atan().to_degrees(), tip_r);
            }
        }
        // Drill / centre drill: its point, a cone from a sharp tip (118° /
        // 90° when the table has no angle) — a disk of the full Ø at the tip
        // cut a flat floor and opened every through hole drilled only to its
        // bottom face.
        if let Some(c) = tool.centre {
            let um = |v: f64| (v.max(0.0) * 1000.0).round() as u32;
            return Self::Centre { pilot_d_um: um(c.diameter), pilot_len_um: um(c.length) };
        }
        if tool.kind.is_drill() {
            let default = if tool.kind == ToolKind::CenterDrill { 90.0 } else { 118.0 };
            let theta = tool.tip_angle_deg.filter(|t| *t > 1.0 && *t < 179.0).unwrap_or(default);
            return Self::cone(theta * 0.5, 0.0);
        }
        Self::from_tool_kind_and_corner(tool.kind, tool.corner_radius)
    }

    /// Bull nose profile from its corner radius [mm].
    pub fn torus(corner_radius: f64) -> Self {
        Self::Torus { corner_radius_um: (corner_radius.max(0.0) * 1000.0).round().max(1.0) as u32 }
    }

    /// The corner of a [`Self::Torus`] profile.
    pub fn torus_shape(self) -> Option<TorusShape> {
        match self {
            Self::Torus { corner_radius_um } => Some(TorusShape { corner_r: corner_radius_um as f64 / 1000.0 }),
            _ => None,
        }
    }

    /// Cone profile from half angle [deg] and tip radius [mm].
    pub fn cone(half_angle_deg: f64, tip_radius: f64) -> Self {
        Self::Cone {
            half_angle_mdeg: (half_angle_deg.clamp(0.5, 89.5) * 1000.0).round() as u32,
            tip_radius_um: (tip_radius.max(0.0) * 1000.0).round() as u32,
        }
    }

    /// The cone of a [`Self::Cone`] profile.
    pub fn cone_shape(self) -> Option<ConeShape> {
        match self {
            Self::Cone { half_angle_mdeg, tip_radius_um } => Some(ConeShape {
                tan_half: (half_angle_mdeg as f64 / 1000.0).to_radians().tan(),
                tip_r: tip_radius_um as f64 / 1000.0,
                pilot: None,
            }),
            Self::Centre { pilot_d_um, pilot_len_um } => {
                let c = crate::cam::tool::CentreForm { diameter: pilot_d_um as f64 / 1000.0, length: pilot_len_um as f64 / 1000.0 };
                Some(ConeShape { tan_half: (0.5 * crate::cam::tool::CentreForm::CONE_DEG).to_radians().tan(), tip_r: 0.0, pilot: Some(c) })
            }
            _ => None,
        }
    }

    /// Radius of the cutting part at height `h` ≥ 0 above the tip (tool
    /// radius `radius`).
    pub fn radius_at(self, h: f64, radius: f64) -> f64 {
        match self {
            Self::Cone { .. } | Self::Centre { .. } => self.cone_shape().map_or(radius, |c| c.radius_at(h, radius)),
            Self::BallNose => TorusShape { corner_r: radius }.radius_at(h, radius),
            Self::Torus { corner_radius_um } => TorusShape { corner_r: corner_radius_um as f64 / 1000.0 }.radius_at(h, radius),
            Self::FlatEnd | Self::Unsupported => radius,
        }
    }

    pub fn is_supported_for_rest3d(self) -> bool {
        !matches!(self, Self::Unsupported)
    }
}

/// Stable rest-stock query surface for toolpath engagement.
///
/// Coordinates are always **field coordinates**: CutFrame local UV/height when
/// the backing [`HeightField`] has a frame, otherwise world XY / world Z.
#[cfg(test)]
pub trait RestStockQuery {
    /// Remaining top height at field (x, y), if inside the field.
    fn sample_height_xy(&self, x: f64, y: f64) -> Option<f64>;
}

/// Per-cell removal snapshot (Phase 9.4 cell-wise metric / diagnosis).
#[derive(Debug, Clone, Copy)]
#[cfg(test)]
pub struct CellRemovalRecord {
    pub index: usize,
    pub ix: usize,
    pub iy: usize,
    pub initial_field_z: f64,
    pub remaining_field_z: f64,
    pub drop_field_z: f64,
    pub world_z_drop: f64,
}

/// The cells of a [`HeightField`], without its heights.
#[derive(Clone, Copy)]
struct Cells {
    aabb: Aabb,
    nx: usize,
    ny: usize,
    z_bottom: f64,
    z_top: f64,
}

impl Cells {
    fn center(&self, ix: usize, iy: usize) -> (f64, f64) {
        let sx = self.aabb.size().x;
        let sy = self.aabb.size().y;
        let x = self.aabb.min.x + (ix as f64 + 0.5) * sx / self.nx as f64;
        let y = self.aabb.min.y + (iy as f64 + 0.5) * sy / self.ny as f64;
        (x, y)
    }

    /// Cells (columns, rows) whose centres lie within `margin` of the field
    /// point in X and in Y, and at most one more around them.
    fn near(&self, x: f64, y: f64, margin: f64) -> (std::ops::Range<usize>, std::ops::Range<usize>) {
        let range = |v: f64, min: f64, size: f64, n: usize| {
            let cell = size / n as f64;
            let at = |v: f64| ((v - min) / cell - 0.5).clamp(-2.0, n as f64 + 2.0);
            let lo = (at(v - margin).floor() - 1.0).max(0.0) as usize;
            let hi = ((at(v + margin).ceil() + 2.0).max(0.0) as usize).min(n);
            lo.min(hi)..hi
        };
        let size = self.aabb.size();
        (range(x, self.aabb.min.x, size.x, self.nx), range(y, self.aabb.min.y, size.y, self.ny))
    }

    /// Lowers `heights` — the rows from `first` on — to the cutter standing
    /// with its tip at `(x, y, tip_z)`: flat disk; ball
    /// `z = tip_z + R − √(R² − d²)`; chamfer mill, the cone surface from its
    /// flat tip out; bull nose, flat to `R − r`, then the corner.
    fn stamp(&self, heights: &mut [f64], first: usize, at: (f64, f64, f64), radius: f64, profile: RemovalProfile) {
        let tip_z = at.2;
        let r = radius.max(1e-9);
        let clamped = |z: f64| z.clamp(self.z_bottom, self.z_top);
        match profile {
            RemovalProfile::FlatEnd => {
                let z = clamped(tip_z);
                self.lower(heights, first, at, radius, radius * radius, |_| z);
            }
            RemovalProfile::BallNose => {
                let r2 = r * r;
                self.lower(heights, first, at, r, r2 + 1e-12, |d2| clamped(tip_z + r - (r2 - d2).max(0.0).sqrt()));
            }
            RemovalProfile::Cone { .. } | RemovalProfile::Centre { .. } => {
                if let Some(c) = profile.cone_shape() {
                    self.lower(heights, first, at, r, r * r + 1e-12, |d2| clamped(tip_z + c.height_at(d2.sqrt())));
                }
            }
            RemovalProfile::Torus { .. } => {
                if let Some(t) = profile.torus_shape() {
                    self.lower(heights, first, at, r, r * r + 1e-12, |d2| clamped(tip_z + t.height_at(d2.sqrt(), r)));
                }
            }
            RemovalProfile::Unsupported => {}
        }
    }

    /// Cells within `most` (distance²) of the point down to `z(distance²)`.
    fn lower(&self, heights: &mut [f64], first: usize, (x, y, _): (f64, f64, f64), r: f64, most: f64, z: impl Fn(f64) -> f64) {
        let (sx, sy) = (self.aabb.size().x / self.nx as f64, self.aabb.size().y / self.ny as f64);
        let margin = r + sx.max(sy);
        let (xs, ys) = self.near(x, y, margin);
        let end = first + heights.len() / self.nx;
        for iy in ys.start.max(first)..ys.end.min(end) {
            for ix in xs.clone() {
                let (cx, cy) = self.center(ix, iy);
                if (cx - x).abs() > margin || (cy - y).abs() > margin {
                    continue;
                }
                let d2 = (cx - x) * (cx - x) + (cy - y) * (cy - y);
                if d2 > most {
                    continue;
                }
                let h = &mut heights[(iy - first) * self.nx + ix];
                let to = z(d2);
                if *h > to && *h > self.z_bottom + 1e-12 {
                    *h = to;
                }
            }
        }
    }
}

#[derive(Debug, Clone)]
pub struct HeightField {
    /// Grid domain in **field** coordinates (local UV×Z when framed).
    pub aabb: Aabb,
    /// Original stock AABB in world (for SpatialVolume / occupancy sampling).
    pub stock_world_aabb: Aabb,
    pub nx: usize,
    pub ny: usize,
    /// Row-major heights, length `nx * ny`. Top of remaining material in field Z.
    pub heights: Vec<f64>,
    /// Per-cell initial tops (reset / no fake material outside stock).
    initial_heights: Vec<f64>,
    pub z_bottom: f64,
    pub z_top: f64,
    /// When set, field coords are CutFrame local; tips map through this frame.
    pub frame: Option<CutFrame>,
    /// Set when a BallNose carve was skipped because tool axis ≠ field +Z.
    pub ball_axis_rejected: bool,
    /// A tube: per cell the lowest place of the wall on top and the top of
    /// the wall across the bore (field Z; no bore there: −∞). Cut through
    /// the one, the next material is the other ([`Self::sample_z`]).
    hollow: Option<Vec<(f64, f64)>>,
}

impl HeightField {
    /// Move the field with its stock by `delta` (world). Framed: the frame
    /// moves, the field coordinates stay; otherwise the grid domain and
    /// every height (absolute field Z) move.
    pub fn translate(&mut self, delta: DVec3) {
        self.stock_world_aabb.min += delta;
        self.stock_world_aabb.max += delta;
        if let Some(f) = self.frame.as_mut() {
            f.origin += delta;
            return;
        }
        self.aabb.min += delta;
        self.aabb.max += delta;
        if delta.z != 0.0 {
            for h in self.heights.iter_mut().chain(self.initial_heights.iter_mut()) {
                *h += delta.z;
            }
            for h in self.hollow.iter_mut().flatten() {
                *h = (h.0 + delta.z, h.1 + delta.z);
            }
            self.z_bottom += delta.z;
            self.z_top += delta.z;
        }
    }

    pub fn from_stock(stock: &StockBox, resolution: usize) -> Self {
        let nx = resolution.clamp(8, 128);
        let ny = resolution.clamp(8, 128);
        let aabb = stock.aabb;
        let z_top = aabb.max.z;
        let z_bottom = aabb.min.z;
        let mut heights = vec![z_top; nx * ny];
        // Shaped stock (round, oriented, voxel): each column starts at the top
        // of the solid, columns without material at the underside.
        if !matches!(stock.shape, crate::cam::stock::StockShape::Aabb) {
            let s = aabb.size();
            let steps = (resolution * 2).max(64);
            for iy in 0..ny {
                for ix in 0..nx {
                    let x = aabb.min.x + (ix as f64 + 0.5) * s.x / nx as f64;
                    let y = aabb.min.y + (iy as f64 + 0.5) * s.y / ny as f64;
                    let o = dvec3(x, y, z_top);
                    heights[iy * nx + ix] = match stock.sample_column_interval(o, -DVec3::Z, 0.0, s.z, steps) {
                        Some((t0, t1)) => z_top - t0.min(t1),
                        None => z_bottom,
                    };
                }
            }
        }
        Self {
            aabb,
            stock_world_aabb: stock.aabb,
            nx,
            ny,
            initial_heights: heights.clone(),
            heights,
            z_bottom,
            z_top,
            frame: None,
            ball_axis_rejected: false,
            hollow: None,
        }
    }

    /// Initialize a height field in CutFrame local coordinates from the stock **solid**.
    ///
    /// UV bounds come from projected solid corners (not empty envelope corners when an
    /// oriented / occupancy shape is set). Columns without solid hits start at `z_bottom`.
    ///
    /// Sampling: analytical ray–solid for AABB/OBB; for occupancy, column marching with
    /// `steps = max(64, 2*resolution)` between projected z extents (tolerance ≈ Δz/steps).
    pub fn from_stock_in_frame(stock: &StockBox, resolution: usize, frame: &CutFrame) -> Self {
        Self::from_stock_in_frame_cells(stock, resolution.clamp(8, 128), frame)
    }

    /// [`Self::from_stock_in_frame`] with really `cells` per axis (that one
    /// stops at 128, silently: the „fine“ field of a 400 mm relief had cells
    /// of 3.2 mm instead of 0.4 mm until 2026-12-15).
    pub fn from_stock_in_frame_cells(stock: &StockBox, cells: usize, frame: &CutFrame) -> Self {
        let resolution = cells.clamp(8, 4096);
        let (nx, ny) = (resolution, resolution);
        let bb = stock.aabb;

        let corners = stock.solid_corners();
        let mut u_min = f64::INFINITY;
        let mut u_max = f64::NEG_INFINITY;
        let mut v_min = f64::INFINITY;
        let mut v_max = f64::NEG_INFINITY;
        let mut z_lo = f64::INFINITY;
        let mut z_hi = f64::NEG_INFINITY;
        for c in &corners {
            let l = frame.local(*c);
            u_min = u_min.min(l.x);
            u_max = u_max.max(l.x);
            v_min = v_min.min(l.y);
            v_max = v_max.max(l.y);
            z_lo = z_lo.min(l.z);
            z_hi = z_hi.max(l.z);
        }
        let pad = ((u_max - u_min).max(v_max - v_min) * 1e-4).max(1e-6);
        u_min -= pad;
        u_max += pad;
        v_min -= pad;
        v_max += pad;
        if !z_lo.is_finite() || !z_hi.is_finite() || z_hi <= z_lo {
            z_lo = 0.0;
            z_hi = 1.0;
        }
        let z_span_lo = z_lo;
        let z_span_hi = z_hi;
        let col_steps = (resolution * 2).max(64);

        let mut heights = vec![z_lo; nx * ny];
        let mut any = false;
        for iy in 0..ny {
            for ix in 0..nx {
                let u = u_min + (ix as f64 + 0.5) * (u_max - u_min) / nx as f64;
                let v = v_min + (iy as f64 + 0.5) * (v_max - v_min) / ny as f64;
                let origin = frame.world(DVec3::new(u, v, 0.0));
                if let Some((t0, t1)) =
                    stock.sample_column_interval(origin, frame.z, z_span_lo, z_span_hi, col_steps)
                {
                    let top = t0.max(t1);
                    let bot = t0.min(t1);
                    heights[iy * nx + ix] = top;
                    z_lo = z_lo.min(bot);
                    z_hi = z_hi.max(top);
                    any = true;
                }
            }
        }
        if !any {
            heights.fill(z_lo);
        }

        let aabb = Aabb {
            min: dvec3(u_min, v_min, z_lo),
            max: dvec3(u_max, v_max, z_hi),
        };
        // (The lowest of the cell: what is left in a part of it counts.)
        let hollow = (stock.bore() > 0.0).then(|| {
            let (du, dv) = ((u_max - u_min) / nx as f64, (v_max - v_min) / ny as f64);
            let across = |i: f64, j: f64| match stock.ray_material(frame.world(DVec3::new(u_min + i * du, v_min + j * dv, 0.0)), frame.z)[..] {
                [(_, under), (low, _)] => (low, under),
                _ => (f64::NEG_INFINITY, f64::NEG_INFINITY),
            };
            let corners = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0), (0.5, 0.5)];
            (0..nx * ny)
                .map(|i| {
                    let at = corners.map(|(a, b)| across((i % nx) as f64 + a, (i / nx) as f64 + b));
                    let low = at.iter().map(|c| c.0).fold(f64::INFINITY, f64::min);
                    (low, at.iter().map(|c| c.1).fold(f64::NEG_INFINITY, f64::max))
                })
                .collect()
        });
        Self {
            aabb,
            stock_world_aabb: bb,
            nx,
            ny,
            initial_heights: heights.clone(),
            heights,
            z_bottom: z_lo,
            z_top: z_hi,
            frame: Some(*frame),
            ball_axis_rejected: false,
            hollow,
        }
    }

    /// Derive a conservative world-XY HeightField from [`RestVolume3D`] occupancy.
    ///
    /// **Not** a 3D material authority — `RestVolume3D.occupied[]` remains authoritative.
    /// Each column stores the **maximum** occupied cell top Z so multi-band / overhang
    /// material is never under-reported (skip-unsafe). Empty columns stay at `z_bottom`.
    /// Outside the field AABB, [`Self::sample_z`] returns `None` (Adaptive keeps the guide).
    pub fn from_rest_volume3d(
        vol: &crate::cam::rest_volume3d::RestVolume3D,
        resolution: usize,
    ) -> Self {
        let nx = resolution.clamp(8, 128);
        let ny = resolution.clamp(8, 128);
        let aabb = vol.bounds;
        let z_bottom = aabb.min.z;
        let z_top = aabb.max.z;
        let sx = aabb.size().x.max(1e-9);
        let sy = aabb.size().y.max(1e-9);
        let cell = vol.cell_size();
        let half_z = 0.5 * cell.z;
        // Conservative splat: expand RestVolume XY footprint by ½ cell so thin
        // features are not missed by coarser HF sampling.
        let pad_x = 0.5 * cell.x;
        let pad_y = 0.5 * cell.y;
        let mut heights = vec![z_bottom; nx * ny];
        for iz in 0..vol.nz {
            for iy in 0..vol.ny {
                for ix in 0..vol.nx {
                    if !vol.is_occupied(ix, iy, iz) {
                        continue;
                    }
                    let c = vol.cell_center(ix, iy, iz);
                    let top = c.z + half_z;
                    let xmin = c.x - 0.5 * cell.x - pad_x;
                    let xmax = c.x + 0.5 * cell.x + pad_x;
                    let ymin = c.y - 0.5 * cell.y - pad_y;
                    let ymax = c.y + 0.5 * cell.y + pad_y;
                    let i0 = (((xmin - aabb.min.x) / sx) * nx as f64)
                        .floor()
                        .clamp(0.0, (nx as f64) - 1.0) as usize;
                    let i1 = (((xmax - aabb.min.x) / sx) * nx as f64)
                        .floor()
                        .clamp(0.0, (nx as f64) - 1.0) as usize;
                    let j0 = (((ymin - aabb.min.y) / sy) * ny as f64)
                        .floor()
                        .clamp(0.0, (ny as f64) - 1.0) as usize;
                    let j1 = (((ymax - aabb.min.y) / sy) * ny as f64)
                        .floor()
                        .clamp(0.0, (ny as f64) - 1.0) as usize;
                    for jy in j0..=j1 {
                        for jx in i0..=i1 {
                            let h = &mut heights[jy * nx + jx];
                            if top > *h {
                                *h = top;
                            }
                        }
                    }
                }
            }
        }
        Self {
            aabb,
            stock_world_aabb: aabb,
            nx,
            ny,
            initial_heights: heights.clone(),
            heights,
            z_bottom,
            z_top,
            frame: None,
            ball_axis_rejected: false,
            hollow: None,
        }
    }

    /// A mantle cut before this field's paths, with the rotary axis turning:
    /// no path of this field's one axis can show it. As if the stock had
    /// been a bar of that diameter there.
    pub fn limit_to_mantle(&mut self, m: &crate::cam::mantle::CutMantle) {
        let z = self.field_height_axis();
        let base = self.field_point_to_world(DVec3::ZERO).dot(z);
        let (cx, cy) = self.cell_size_xy();
        let half = 0.5 * cx.hypot(cy);
        for iy in 0..self.ny {
            for ix in 0..self.nx {
                let (u, v) = self.cell_center(ix, iy);
                if let Some(top) = m.top_at(self.field_point_to_world(dvec3(u, v, 0.0)), z, half) {
                    let h = &mut self.heights[iy * self.nx + ix];
                    *h = h.min((top - base).max(self.z_bottom));
                }
            }
        }
    }

    /// Field XY cell size [mm] (local UV when framed).
    pub fn cell_size_xy(&self) -> (f64, f64) {
        (
            self.aabb.size().x / self.nx.max(1) as f64,
            self.aabb.size().y / self.ny.max(1) as f64,
        )
    }

    /// Bilinear top height at field (x,y). Prefer this over nearest-cell for remapping.
    pub fn sample_z_bilinear(&self, x: f64, y: f64) -> Option<f64> {
        let sx = self.aabb.size().x;
        let sy = self.aabb.size().y;
        if sx < 1e-12 || sy < 1e-12 {
            return None;
        }
        if x < self.aabb.min.x || x > self.aabb.max.x || y < self.aabb.min.y || y > self.aabb.max.y
        {
            return None;
        }
        let fx = (x - self.aabb.min.x) / sx * self.nx as f64 - 0.5;
        let fy = (y - self.aabb.min.y) / sy * self.ny as f64 - 0.5;
        let x0 = fx.floor() as isize;
        let y0 = fy.floor() as isize;
        let tx = (fx - x0 as f64).clamp(0.0, 1.0);
        let ty = (fy - y0 as f64).clamp(0.0, 1.0);
        let sample = |ix: isize, iy: isize| -> f64 {
            let ix = ix.clamp(0, self.nx as isize - 1) as usize;
            let iy = iy.clamp(0, self.ny as isize - 1) as usize;
            self.heights[iy * self.nx + ix]
        };
        let h00 = sample(x0, y0);
        let h10 = sample(x0 + 1, y0);
        let h01 = sample(x0, y0 + 1);
        let h11 = sample(x0 + 1, y0 + 1);
        let h0 = h00 * (1.0 - tx) + h10 * tx;
        let h1 = h01 * (1.0 - tx) + h11 * tx;
        Some(h0 * (1.0 - ty) + h1 * ty)
    }

    /// Remaining solid test via bilinear height (not the extruded SDF approximation).
    pub fn remaining_contains_world(&self, w: DVec3) -> bool {
        let p = self.world_tip_to_field(w);
        let Some(top) = self.sample_z_bilinear(p.x, p.y) else {
            return false;
        };
        p.z >= self.z_bottom - 1e-9 && p.z <= top + 1e-9
    }

    /// Resample **remaining** material into `new_frame` without restoring virgin stock.
    ///
    /// Virgin column tops in the new frame come from `stock`; remapped tops are the
    /// highest local-Z along each new column still inside this field’s remaining
    /// solid ([`Self::remaining_contains_world`]), clamped to never exceed virgin.
    ///
    /// Sampling: adaptive Z step from old cell size (≈ 0.25·min(cell_xy), clamped
    /// 0.02…0.15 mm) + 12-iteration binary refinement on the solid→air edge.
    ///
    /// Accuracy goal (single remap): height error ≲ `0.5·min(old_cell_xy) + z_step`
    /// plus new-grid quantization. Multi-hop error grows roughly linearly with hops
    /// unless resolution is raised.
    #[cfg(test)]
    pub fn remap_remaining_to_frame(
        &self,
        stock: &StockBox,
        new_frame: &CutFrame,
        resolution: usize,
    ) -> Self {
        self.remap_remaining_within(stock, new_frame, resolution, &[])
    }

    /// As [`Self::remap_remaining_to_frame`], a point counting as material
    /// only when it is in this field and in each of `also` (fields of other
    /// directions that still know surfaces this one cannot see).
    fn remap_remaining_within(
        &self,
        stock: &StockBox,
        new_frame: &CutFrame,
        resolution: usize,
        also: &[HeightField],
    ) -> Self {
        // Outside another field's grid it knows nothing: no material taken away.
        let contains = |w: DVec3| {
            self.remaining_contains_world(w)
                && also.iter().all(|k| {
                    let p = k.world_tip_to_field(w);
                    k.sample_z_bilinear(p.x, p.y).is_none_or(|top| p.z <= top + 1e-9)
                })
        };
        let mut neu = Self::from_stock_in_frame(stock, resolution, new_frame);
        let (cx, cy) = self.cell_size_xy();
        let z_step = (cx.min(cy) * 0.25).clamp(0.02, 0.15);
        for iy in 0..neu.ny {
            for ix in 0..neu.nx {
                let i = iy * neu.nx + ix;
                let virgin = neu.initial_heights[i];
                let bot = neu.z_bottom;
                if virgin <= bot + 1e-12 {
                    neu.heights[i] = bot;
                    continue;
                }
                let (u, v) = neu.cell_center(ix, iy);
                let z_span = virgin - bot;
                let steps = ((z_span / z_step).ceil() as usize).clamp(64, 4096);
                let mut top = bot;
                let mut prev_in = false;
                let mut last_in_z = bot;
                let mut first_out_z = virgin;
                for s in 0..=steps {
                    let zl = bot + z_span * (s as f64 / steps as f64);
                    let w = new_frame.world(dvec3(u, v, zl));
                    let inside = contains(w);
                    if inside {
                        top = zl;
                        last_in_z = zl;
                        prev_in = true;
                    } else if prev_in {
                        first_out_z = zl;
                        prev_in = false;
                    }
                }
                if first_out_z > last_in_z + 1e-12 {
                    let mut lo = last_in_z;
                    let mut hi = first_out_z;
                    for _ in 0..12 {
                        let mid = 0.5 * (lo + hi);
                        let w = new_frame.world(dvec3(u, v, mid));
                        if contains(w) {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    top = lo;
                }
                neu.heights[i] = top.min(virgin);
            }
        }
        neu.ball_axis_rejected = false;
        neu
    }

    /// Frame change that keeps what the earlier frames knew. A field seen
    /// from another side loses the surfaces it cannot see (after a setup
    /// turned by 180° the faced top is back at the raw stock). The field left
    /// behind is kept in `kept` (one per direction); the new field counts a
    /// point as material only when the current field and every kept field of
    /// another direction do. Each is an upper bound of the material (material
    /// only goes), so their intersection is too.
    pub fn switch_frame(&mut self, stock: &StockBox, new_frame: &CutFrame, resolution: usize, kept: &mut Vec<HeightField>) {
        let mine = self.field_height_axis();
        let others: Vec<HeightField> = kept.iter().filter(|k| k.field_height_axis().dot(mine) < 0.999_999).cloned().collect();
        let neu = self.remap_remaining_within(stock, new_frame, resolution, &others);
        let left = std::mem::replace(self, neu);
        kept.retain(|k| k.field_height_axis().dot(mine) < 0.999_999);
        kept.push(left);
    }

    /// Frames match within angular / origin tolerance (same rest-stock basis).
    pub fn frame_matches(&self, other: &CutFrame) -> bool {
        let Some(f) = self.frame else {
            return false;
        };
        (f.origin - other.origin).length() < 1e-4
            && f.z.dot(other.z) > 0.999999
            && f.x.dot(other.x) > 0.999
    }

    /// Field height axis in world (= CutFrame +Z, or world +Z if unframed).
    pub fn field_height_axis(&self) -> DVec3 {
        self.frame.map(|f| f.z).unwrap_or(DVec3::Z)
    }

    /// BallMill carve is only valid when the tool approach matches field +Z.
    pub fn tool_axis_supports_ball_mill(&self, axis_world: DVec3) -> bool {
        let a = axis_world.normalize_or_zero();
        if a.length_squared() < 1e-12 {
            return false;
        }
        a.dot(self.field_height_axis()) > 0.999
    }

    pub fn reset(&mut self) {
        self.heights.copy_from_slice(&self.initial_heights);
    }

    /// World tip → field coordinates (local if framed, else identity).
    pub fn world_tip_to_field(&self, world_tip: DVec3) -> DVec3 {
        match self.frame {
            Some(f) => f.local(world_tip),
            None => world_tip,
        }
    }

    /// Field point → world (for mesh / wireframe).
    pub fn field_point_to_world(&self, field: DVec3) -> DVec3 {
        match self.frame {
            Some(f) => f.world(field),
            None => field,
        }
    }

    /// World AABB covering the stock (SpatialVolume / occupancy domain).
    pub fn world_aabb(&self) -> Aabb {
        self.stock_world_aabb
    }

    /// Centre of a cell in field coordinates.
    fn cell_center(&self, ix: usize, iy: usize) -> (f64, f64) {
        self.cells().center(ix, iy)
    }

    fn cells(&self) -> Cells {
        Cells { aabb: self.aabb, nx: self.nx, ny: self.ny, z_bottom: self.z_bottom, z_top: self.z_top }
    }

    /// Top-surface point in **world** coordinates.
    pub fn point_at(&self, ix: usize, iy: usize) -> DVec3 {
        let (x, y) = self.cell_center(ix, iy);
        let z = self.heights[iy * self.nx + ix];
        self.field_point_to_world(dvec3(x, y, z))
    }

    /// Flat-end mill in **field** coordinates: disk in field XY, tip field-Z.
    #[cfg(test)]
    pub fn mill_disk(&mut self, x: f64, y: f64, tip_z: f64, radius: f64) {
        self.mill_profile(x, y, tip_z, radius, RemovalProfile::FlatEnd);
    }

    /// Ball-nose carve in **field** coordinates (tool axis = field +Z).
    ///
    /// Tip is the south pole; centre at `(x,y, tip_z+R)`. Surface:
    /// `z = tip_z + R − √(R² − d²)` for `d ≤ R`. Does **not** lower a flat
    /// cylinder of height above the sphere (no cylindrical side carve beyond R).
    #[cfg(test)]
    pub fn mill_ball(&mut self, x: f64, y: f64, tip_z: f64, radius: f64) {
        self.mill_profile(x, y, tip_z, radius, RemovalProfile::BallNose);
    }

    fn mill_profile(&mut self, x: f64, y: f64, tip_z: f64, radius: f64, profile: RemovalProfile) {
        crate::cam::cancel::check();
        self.cells().stamp(&mut self.heights, 0, (x, y, tip_z), radius, profile);
    }

    /// The stamps (field coordinates) of one cutter, one after the other;
    /// many on a fine field: its rows shared out among threads, each doing
    /// all stamps in their order on its rows — the same heights.
    fn mill_all(&mut self, stamps: &[(f64, f64, f64)], radius: f64, profile: RemovalProfile) {
        let cells = self.cells();
        let (cw, ch) = (cells.aabb.size().x / cells.nx as f64, cells.aabb.size().y / cells.ny as f64);
        let per_stamp = (2.0 * radius / cw.max(1e-9) + 2.0) * (2.0 * radius / ch.max(1e-9) + 2.0);
        let threads = if stamps.len() as f64 * per_stamp < 2.0e7 {
            1
        } else {
            std::thread::available_parallelism().map_or(1, |n| n.get().saturating_sub(2)).clamp(1, 14)
        };
        if threads == 1 {
            for &(x, y, z) in stamps {
                self.mill_profile(x, y, z, radius, profile);
            }
            return;
        }
        // Narrow bands taken in turn: the path rarely covers the field evenly.
        let rows = cells.ny.div_ceil(4 * threads).max(1);
        let bands = std::sync::Mutex::new(self.heights.chunks_mut(rows * cells.nx).enumerate());
        let token = crate::cam::cancel::token();
        std::thread::scope(|s| {
            for _ in 0..threads {
                s.spawn(|| {
                    let _scope = crate::cam::cancel::scope(token.clone());
                    loop {
                        let band = bands.lock().ok().and_then(|mut b| b.next());
                        let Some((k, heights)) = band else { return };
                        for &at in stamps {
                            if crate::cam::cancel::requested() {
                                return;
                            }
                            cells.stamp(heights, k * rows, at, radius, profile);
                        }
                    }
                });
            }
        });
        crate::cam::cancel::check();
    }

    #[cfg(test)]
    /// Apply toolpath up to `progress` ∈ \[0,1\] (arc length). Only Feed cuts.
    ///
    /// **Resets** the field to the original stock top first, then mills. For
    /// cumulative multi-op generation use [`Self::apply_toolpath_append`].
    pub fn apply_toolpath(&mut self, path: &Toolpath, progress: f64, tool_radius: f64, step: f64) {
        self.apply_toolpath_with_profile(
            path,
            progress,
            tool_radius,
            step,
            RemovalProfile::FlatEnd,
        );
    }

    #[cfg(test)]
    pub fn apply_toolpath_with_profile(
        &mut self,
        path: &Toolpath,
        progress: f64,
        tool_radius: f64,
        step: f64,
        profile: RemovalProfile,
    ) {
        self.reset();
        self.apply_toolpath_append_with_profile(path, progress, tool_radius, step, profile);
    }

    #[cfg(test)]
    /// Mill a toolpath onto the **existing** height field without resetting (flat end).
    pub fn apply_toolpath_append(
        &mut self,
        path: &Toolpath,
        progress: f64,
        tool_radius: f64,
        step: f64,
    ) {
        self.apply_toolpath_append_with_profile(
            path,
            progress,
            tool_radius,
            step,
            RemovalProfile::FlatEnd,
        );
    }

    #[cfg(test)]
    /// Cumulative mill with an explicit removal profile (BallNose / FlatEnd).
    ///
    /// Tips are world positions; converted to field coords when `frame` is set.
    /// BallNose uses [`Self::field_height_axis`] as the tool axis.
    pub fn apply_toolpath_append_with_profile(
        &mut self,
        path: &Toolpath,
        progress: f64,
        tool_radius: f64,
        step: f64,
        profile: RemovalProfile,
    ) {
        self.apply_toolpath_append_with_profile_ex(
            path,
            progress,
            tool_radius,
            step,
            profile,
            None,
        );
    }

    /// Like [`Self::apply_toolpath_append_with_profile`], with an explicit tool axis.
    ///
    /// For [`RemovalProfile::BallNose`]: if `tool_axis_world` (or field +Z when
    /// `None`) does **not** align with the field height axis, milling is **skipped**
    /// and [`Self::ball_axis_rejected`] is set — no silent wrong-axis sphere carve.
    pub fn apply_toolpath_append_with_profile_ex(
        &mut self,
        path: &Toolpath,
        progress: f64,
        tool_radius: f64,
        step: f64,
        profile: RemovalProfile,
        tool_axis_world: Option<DVec3>,
    ) {
        self.ball_axis_rejected = false;
        // A height field along one axis cannot follow a turning tool axis
        // (4-axis simultaneous): nothing is taken off (material stays — the
        // safe side for every check reading the field).
        if path.segment_count() == 0 || tool_radius <= 0.0 || path.is_simultaneous() {
            return;
        }
        if profile == RemovalProfile::BallNose {
            let axis = tool_axis_world.unwrap_or_else(|| self.field_height_axis());
            if !self.tool_axis_supports_ball_mill(axis) {
                self.ball_axis_rejected = true;
                return;
            }
        }
        let total = path.total_length().max(1e-12);
        let cut_len = progress.clamp(0.0, 1.0) * total;
        let step = step.max(tool_radius * 0.25).max(1e-3);
        let mut walked = 0.0;
        let mut stamps: Vec<(f64, f64, f64)> = Vec::new();

        for w in path.points.windows(2) {
            let a = w[0].position;
            let b = w[1].position;
            let seg = (b - a).length();
            if seg < 1e-12 {
                walked += seg;
                continue;
            }
            let end = (walked + seg).min(cut_len);
            if walked >= cut_len {
                break;
            }
            if w[1].motion == MotionType::Feed {
                let t1 = ((end - walked) / seg).clamp(0.0, 1.0);
                let mut t = 0.0;
                while t <= t1 + 1e-9 {
                    let p_world = a + (b - a) * t.min(t1);
                    let p = self.world_tip_to_field(p_world);
                    stamps.push((p.x, p.y, p.z));
                    if t >= t1 {
                        break;
                    }
                    t = (t + step / seg).min(t1);
                }
            }
            walked += seg;
            if walked >= cut_len {
                break;
            }
        }
        self.mill_all(&stamps, tool_radius, profile);
    }

    /// Fraction of cells lowered below original top (rough material-removal indicator).
    pub fn removed_cell_fraction(&self) -> f64 {
        if self.heights.is_empty() {
            return 0.0;
        }
        self.changed_cell_count() as f64 / self.heights.len() as f64
    }

    /// Number of cells strictly below their virgin height (Phase 9.2 playback diag).
    pub fn changed_cell_count(&self) -> usize {
        self.heights
            .iter()
            .zip(self.initial_heights.iter())
            .filter(|(h, init)| **h < **init - 1e-9)
            .count()
    }

    #[cfg(test)]
    /// Maximum **cell-wise** field-Z height drop from virgin stock to remaining [mm].
    ///
    /// # Definition (Phase 9.3 / 9.4)
    ///
    /// ```text
    /// max_removal_depth = max_i( max(0, initial_heights[i] − heights[i]) )
    /// ```
    ///
    /// Both heights come from the **same** cell `i`. Do **not** substitute
    /// `max(initial) − min(heights)` across different cells — that span is
    /// [`cut_extrema_span`] only.
    ///
    /// - **Frame:** field Z = CutFrame local +Z (approach) when `frame` is set,
    ///   otherwise world Z.
    /// - **Virgin / remaining:** stock top at init vs after Feed-tip milling.
    ///
    /// Remapping rebuilds virgin tops in the new frame; drops afterward are
    /// relative to that frame.
    pub fn max_removal_depth(&self) -> f64 {
        self.max_height_drop_from_virgin()
    }

    #[cfg(test)]
    /// Clearer alias for [`max_removal_depth`] (same value).
    pub fn max_height_drop_from_virgin(&self) -> f64 {
        self.max_cell_removal()
            .map(|c| c.drop_field_z)
            .unwrap_or(0.0)
    }

    #[cfg(test)]
    /// Cell-wise max drop record (Phase 9.4). Prefer this over combining global extrema.
    pub fn max_cell_removal(&self) -> Option<CellRemovalRecord> {
        let mut best: Option<CellRemovalRecord> = None;
        for iy in 0..self.ny {
            for ix in 0..self.nx {
                let i = iy * self.nx + ix;
                let init = self.initial_heights[i];
                let h = self.heights[i];
                let drop = (init - h).max(0.0);
                if drop <= 1e-12 {
                    continue;
                }
                let better = best
                    .as_ref()
                    .map(|b| drop > b.drop_field_z + 1e-15)
                    .unwrap_or(true);
                if better {
                    let (u, v) = self.cell_center(ix, iy);
                    let w_init = self.field_point_to_world(dvec3(u, v, init));
                    let w_rem = self.field_point_to_world(dvec3(u, v, h));
                    best = Some(CellRemovalRecord {
                        index: i,
                        ix,
                        iy,
                        initial_field_z: init,
                        remaining_field_z: h,
                        drop_field_z: drop,
                        world_z_drop: (w_init.z - w_rem.z).abs(),
                    });
                }
            }
        }
        best
    }

    #[cfg(test)]
    /// Global max virgin among cut cells (own index — may differ from max-drop cell).
    pub fn max_virgin_top_among_cut_cells(&self) -> Option<f64> {
        self.extremum_cut_cell(true).map(|c| c.initial_field_z)
    }

    #[cfg(test)]
    /// Global min remaining among cut cells (own index — may differ from max-drop cell).
    pub fn min_remaining_among_cut_cells(&self) -> Option<f64> {
        self.extremum_cut_cell(false).map(|c| c.remaining_field_z)
    }

    #[cfg(test)]
    /// Extremum cut-cell by virgin (max) or remaining (min). Not the max-drop cell.
    pub fn extremum_cut_cell(&self, max_virgin: bool) -> Option<CellRemovalRecord> {
        let mut best: Option<CellRemovalRecord> = None;
        for iy in 0..self.ny {
            for ix in 0..self.nx {
                let i = iy * self.nx + ix;
                let init = self.initial_heights[i];
                let h = self.heights[i];
                if h >= init - 1e-9 {
                    continue;
                }
                let take = match &best {
                    None => true,
                    Some(b) if max_virgin => init > b.initial_field_z,
                    Some(b) => h < b.remaining_field_z,
                };
                if take {
                    let (u, v) = self.cell_center(ix, iy);
                    let w_init = self.field_point_to_world(dvec3(u, v, init));
                    let w_rem = self.field_point_to_world(dvec3(u, v, h));
                    best = Some(CellRemovalRecord {
                        index: i,
                        ix,
                        iy,
                        initial_field_z: init,
                        remaining_field_z: h,
                        drop_field_z: (init - h).max(0.0),
                        world_z_drop: (w_init.z - w_rem.z).abs(),
                    });
                }
            }
        }
        best
    }

    #[cfg(test)]
    /// Span of global cut extrema: `max_virgin − min_remaining` (possibly different cells).
    ///
    /// **Not** [`max_removal_depth`]. Use only as a diagnostic span.
    pub fn cut_extrema_span(&self) -> Option<(f64, CellRemovalRecord, CellRemovalRecord)> {
        let hi = self.extremum_cut_cell(true)?;
        let lo = self.extremum_cut_cell(false)?;
        Some((hi.initial_field_z - lo.remaining_field_z, hi, lo))
    }

    #[cfg(test)]
    /// Max |Δ world-Z| between virgin top and remaining top among cut cells.
    ///
    /// Distinct from [`max_removal_depth`] (field-Z drop along approach). Useful to
    /// compare world-vertical vs CutFrame-local measurements.
    pub fn max_world_z_drop_among_cut_cells(&self) -> f64 {
        let mut best = 0.0_f64;
        for iy in 0..self.ny {
            for ix in 0..self.nx {
                let i = iy * self.nx + ix;
                let init = self.initial_heights[i];
                let h = self.heights[i];
                if h >= init - 1e-9 {
                    continue;
                }
                let (u, v) = self.cell_center(ix, iy);
                let w0 = self.field_point_to_world(dvec3(u, v, init));
                let w1 = self.field_point_to_world(dvec3(u, v, h));
                best = best.max((w0.z - w1.z).abs());
            }
        }
        best
    }

    #[cfg(test)]
    /// Sum of **field-Z** heights (frame-dependent; not a volume). Diagnostic only.
    pub fn height_sum(&self) -> f64 {
        self.heights.iter().sum()
    }

    #[cfg(test)]
    /// Field-Z span of virgin stock (`z_top − z_bottom`) at init.
    pub fn virgin_field_z_span(&self) -> f64 {
        self.z_top - self.z_bottom
    }

    /// Nearest-cell surface height at **field** (x, y), if inside the field AABB.
    pub fn sample_z(&self, x: f64, y: f64) -> Option<f64> {
        let sx = self.aabb.size().x;
        let sy = self.aabb.size().y;
        if sx < 1e-12 || sy < 1e-12 {
            return None;
        }
        if x < self.aabb.min.x || x > self.aabb.max.x || y < self.aabb.min.y || y > self.aabb.max.y
        {
            return None;
        }
        let fx = ((x - self.aabb.min.x) / sx * self.nx as f64).floor() as isize;
        let fy = ((y - self.aabb.min.y) / sy * self.ny as f64).floor() as isize;
        let ix = fx.clamp(0, self.nx as isize - 1) as usize;
        let iy = fy.clamp(0, self.ny as isize - 1) as usize;
        let i = iy * self.nx + ix;
        let h = self.heights[i];
        Some(match self.hollow.as_ref().map(|l| l[i]) {
            Some((low, under)) if h <= low + 1e-9 => h.min(under),
            _ => h,
        })
    }

    /// Approximate signed distance to remaining stock (≤0 inside, >0 outside).
    ///
    /// `p` is a **world** point. Extrudes each cell height down to `z_bottom`
    /// within the field XY domain (CutFrame local when framed).
    pub fn signed_distance(&self, p: DVec3) -> f64 {
        let pf = self.world_tip_to_field(p);
        let min = self.aabb.min;
        let max = self.aabb.max;
        let qx = if pf.x < min.x {
            min.x - pf.x
        } else if pf.x > max.x {
            pf.x - max.x
        } else {
            0.0
        };
        let qy = if pf.y < min.y {
            min.y - pf.y
        } else if pf.y > max.y {
            pf.y - max.y
        } else {
            0.0
        };
        let d_xy = (qx * qx + qy * qy).sqrt();

        let cx = pf.x.clamp(min.x, max.x);
        let cy = pf.y.clamp(min.y, max.y);
        let top = self.sample_z(cx, cy).unwrap_or(self.z_top);
        let bot = self.z_bottom;

        let d_z = if pf.z > top {
            pf.z - top
        } else if pf.z < bot {
            bot - pf.z
        } else {
            -(top - pf.z).min(pf.z - bot)
        };

        if d_xy > 0.0 {
            if d_z > 0.0 {
                (d_xy * d_xy + d_z * d_z).sqrt()
            } else {
                d_xy
            }
        } else {
            d_z
        }
    }

    /// Closed solid: top surface + side skirts + bottom (Phase 14). World verts.
    pub fn to_render_mesh(&self, mesh_id: MeshId) -> RenderMeshData {
        let mut vertices: Vec<DVec3> = Vec::new();
        let mut normals: Vec<DVec3> = Vec::new();
        let mut indices: Vec<u32> = Vec::new();

        let push_v =
            |vertices: &mut Vec<DVec3>, normals: &mut Vec<DVec3>, p: DVec3, n: DVec3| -> u32 {
                let i = vertices.len() as u32;
                vertices.push(p);
                normals.push(n);
                i
            };

        let up = match self.frame {
            Some(f) => f.z,
            None => dvec3(0.0, 0.0, 1.0),
        };

        // --- Top surface ---
        let top_base = vertices.len() as u32;
        for iy in 0..self.ny {
            for ix in 0..self.nx {
                vertices.push(self.point_at(ix, iy));
                normals.push(up);
            }
        }
        for iy in 0..self.ny.saturating_sub(1) {
            for ix in 0..self.nx.saturating_sub(1) {
                let i00 = top_base + (iy * self.nx + ix) as u32;
                let i10 = i00 + 1;
                let i01 = top_base + ((iy + 1) * self.nx + ix) as u32;
                let i11 = i01 + 1;
                indices.extend_from_slice(&[i00, i10, i11, i00, i11, i01]);
            }
        }

        let z_bot = self.z_bottom;
        let frame = self.frame;
        let add_wall_quad = |vertices: &mut Vec<DVec3>,
                             normals: &mut Vec<DVec3>,
                             indices: &mut Vec<u32>,
                             a_top_world: DVec3,
                             b_top_world: DVec3,
                             a_uv: (f64, f64),
                             b_uv: (f64, f64),
                             outward_field: DVec3| {
            let a_bot = match frame {
                Some(f) => f.world(dvec3(a_uv.0, a_uv.1, z_bot)),
                None => dvec3(a_uv.0, a_uv.1, z_bot),
            };
            let b_bot = match frame {
                Some(f) => f.world(dvec3(b_uv.0, b_uv.1, z_bot)),
                None => dvec3(b_uv.0, b_uv.1, z_bot),
            };
            let n = match frame {
                Some(f) => f.world_dir(outward_field).normalize_or_zero(),
                None => outward_field,
            };
            let i0 = push_v(vertices, normals, a_top_world, n);
            let i1 = push_v(vertices, normals, b_top_world, n);
            let i2 = push_v(vertices, normals, b_bot, n);
            let i3 = push_v(vertices, normals, a_bot, n);
            indices.extend_from_slice(&[i0, i1, i2, i0, i2, i3]);
        };

        // South (iy=0, -Y), North (iy=ny-1, +Y) in field XY
        for ix in 0..self.nx.saturating_sub(1) {
            let a_uv = self.cell_center(ix, 0);
            let b_uv = self.cell_center(ix + 1, 0);
            add_wall_quad(
                &mut vertices,
                &mut normals,
                &mut indices,
                self.point_at(ix, 0),
                self.point_at(ix + 1, 0),
                a_uv,
                b_uv,
                dvec3(0.0, -1.0, 0.0),
            );
            let a_uv = self.cell_center(ix, self.ny - 1);
            let b_uv = self.cell_center(ix + 1, self.ny - 1);
            add_wall_quad(
                &mut vertices,
                &mut normals,
                &mut indices,
                self.point_at(ix + 1, self.ny - 1),
                self.point_at(ix, self.ny - 1),
                b_uv,
                a_uv,
                dvec3(0.0, 1.0, 0.0),
            );
        }
        for iy in 0..self.ny.saturating_sub(1) {
            let a_uv = self.cell_center(0, iy);
            let b_uv = self.cell_center(0, iy + 1);
            add_wall_quad(
                &mut vertices,
                &mut normals,
                &mut indices,
                self.point_at(0, iy + 1),
                self.point_at(0, iy),
                b_uv,
                a_uv,
                dvec3(-1.0, 0.0, 0.0),
            );
            let a_uv = self.cell_center(self.nx - 1, iy);
            let b_uv = self.cell_center(self.nx - 1, iy + 1);
            add_wall_quad(
                &mut vertices,
                &mut normals,
                &mut indices,
                self.point_at(self.nx - 1, iy),
                self.point_at(self.nx - 1, iy + 1),
                a_uv,
                b_uv,
                dvec3(1.0, 0.0, 0.0),
            );
        }

        // Bottom face at field z_bottom
        let min = self.aabb.min;
        let max = self.aabb.max;
        let down = match self.frame {
            Some(f) => -f.z,
            None => dvec3(0.0, 0.0, -1.0),
        };
        let b0 = push_v(
            &mut vertices,
            &mut normals,
            self.field_point_to_world(dvec3(min.x, min.y, z_bot)),
            down,
        );
        let b1 = push_v(
            &mut vertices,
            &mut normals,
            self.field_point_to_world(dvec3(max.x, min.y, z_bot)),
            down,
        );
        let b2 = push_v(
            &mut vertices,
            &mut normals,
            self.field_point_to_world(dvec3(max.x, max.y, z_bot)),
            down,
        );
        let b3 = push_v(
            &mut vertices,
            &mut normals,
            self.field_point_to_world(dvec3(min.x, max.y, z_bot)),
            down,
        );
        indices.extend_from_slice(&[b0, b2, b1, b0, b3, b2]);

        let top_count = (self.nx * self.ny) as usize;
        for n in normals.iter_mut().take(top_count) {
            *n = DVec3::ZERO;
        }
        for tri in indices.chunks_exact(3) {
            let ia = tri[0] as usize;
            let ib = tri[1] as usize;
            let ic = tri[2] as usize;
            if ia >= top_count || ib >= top_count || ic >= top_count {
                continue;
            }
            let n = (vertices[ib] - vertices[ia]).cross(vertices[ic] - vertices[ia]);
            normals[ia] += n;
            normals[ib] += n;
            normals[ic] += n;
        }
        for n in normals.iter_mut().take(top_count) {
            *n = n.try_normalize().unwrap_or(up);
        }

        RenderMeshData {
            id: mesh_id,
            cad_body_id: BodyId(0),
            cad_face_id: None,
            vertices,
            normals,
            indices,
        }
    }
}

#[cfg(test)]
impl RestStockQuery for HeightField {
    fn sample_height_xy(&self, x: f64, y: f64) -> Option<f64> {
        self.sample_z(x, y)
    }
}

impl SignedDistanceField for HeightField {
    fn sample(&self, point: DVec3) -> f64 {
        self.signed_distance(point)
    }
}

#[cfg(test)]
impl SpatialVolume for HeightField {
    fn contains(&self, point: DVec3) -> bool {
        self.signed_distance(point) <= 0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::geometry_prep::SpatialVolume;
    use crate::cam::toolpath::{Toolpath, ToolpathPoint};
    use crate::scene::object_id::ToolpathId;

    /// Drills remove as their point (a cone from a sharp tip, 118° / 90°
    /// without an angle in the table, else the table's), not as a disk.
    #[test]
    fn drill_point_is_a_cone() {
        use crate::cam::tool::{CuttingToolSpec, ToolKind};
        use crate::scene::object_id::ToolId;
        let mut d = CuttingToolSpec::drill(ToolId(1), "D9", 9.0);
        d.tip_angle_deg = None;
        let c = RemovalProfile::from_tool(&d).cone_shape().expect("cone");
        assert!(c.tip_r.abs() < 1e-9);
        assert!((c.tan_half - 59f64.to_radians().tan()).abs() < 1e-6, "{}", c.tan_half);
        d.tip_angle_deg = Some(140.0);
        let c = RemovalProfile::from_tool(&d).cone_shape().unwrap();
        assert!((c.tan_half - 70f64.to_radians().tan()).abs() < 1e-6);
        d.kind = ToolKind::CenterDrill;
        d.tip_angle_deg = None;
        let c = RemovalProfile::from_tool(&d).cone_shape().unwrap();
        assert!((c.tan_half - 1.0).abs() < 1e-6, "90° centre drill");
    }

    #[test]
    fn mills_pocket() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(20.0, 20.0, 10.0),
            },
            0.0,
        );
        let mut hf = HeightField::from_stock(&stock, 40);
        let path = Toolpath::new(
            ToolpathId(1),
            "p",
            vec![
                ToolpathPoint::xyz(dvec3(5.0, 10.0, 10.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(5.0, 10.0, 5.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(15.0, 10.0, 5.0), MotionType::Feed),
            ],
        );
        hf.apply_toolpath(&path, 1.0, 2.0, 0.5);
        assert!(hf.removed_cell_fraction() > 0.05);
        let mid = hf.point_at(hf.nx / 2, hf.ny / 2);
        assert!(mid.z <= 5.0 + 0.5);
        let mesh = hf.to_render_mesh(MeshId(42));
        assert!(mesh.vertices.len() > hf.nx * hf.ny);
        assert!(!mesh.indices.is_empty());
        assert_eq!(mesh.normals.len(), mesh.vertices.len());
        assert!((hf.sample_z(10.0, 10.0).unwrap() - mid.z).abs() < 1.0);

        assert!(hf.signed_distance(dvec3(1.0, 1.0, 12.0)) > 0.0);
        assert!(hf.signed_distance(dvec3(1.0, 1.0, 5.0)) < 0.0);
        assert!(hf.contains(dvec3(1.0, 1.0, 5.0)));
        assert!(!hf.contains(dvec3(1.0, 1.0, 12.0)));
    }

    #[test]
    fn apply_toolpath_append_is_cumulative_without_reset() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 20.0, 10.0),
            },
            0.0,
        );
        let mut hf = HeightField::from_stock(&stock, 40);
        let path1 = Toolpath::new(
            ToolpathId(1),
            "a",
            vec![
                ToolpathPoint::xyz(dvec3(5.0, 10.0, 10.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(5.0, 10.0, 4.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(12.0, 10.0, 4.0), MotionType::Feed),
            ],
        );
        let path2 = Toolpath::new(
            ToolpathId(2),
            "b",
            vec![
                ToolpathPoint::xyz(dvec3(28.0, 10.0, 10.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(28.0, 10.0, 5.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(35.0, 10.0, 5.0), MotionType::Feed),
            ],
        );
        hf.apply_toolpath_append(&path1, 1.0, 2.0, 0.5);
        let z_after_1 = hf.sample_z(8.0, 10.0).unwrap();
        assert!(
            z_after_1 <= 4.5,
            "op1 must lower left zone, got {z_after_1}"
        );
        hf.apply_toolpath_append(&path2, 1.0, 2.0, 0.5);
        let z_left = hf.sample_z(8.0, 10.0).unwrap();
        let z_right = hf.sample_z(31.0, 10.0).unwrap();
        assert!(
            z_left <= 4.5,
            "op1 removal must survive append (no reset), got {z_left}"
        );
        assert!(z_right <= 5.5, "op2 must lower right zone, got {z_right}");
        let mut hf2 = HeightField::from_stock(&stock, 40);
        hf2.apply_toolpath_append(&path1, 1.0, 2.0, 0.5);
        hf2.apply_toolpath(&path2, 1.0, 2.0, 0.5);
        let z_left_reset = hf2.sample_z(8.0, 10.0).unwrap();
        assert!(
            z_left_reset > 8.0,
            "resetting apply_toolpath must wipe op1, got {z_left_reset}"
        );
    }

    #[test]
    fn sdf_trait_matches_method() {
        use crate::cam::geometry_prep::SignedDistanceField;
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(10.0, 10.0, 10.0),
            },
            0.0,
        );
        let hf = HeightField::from_stock(&stock, 16);
        let p = dvec3(5.0, 5.0, 15.0);
        assert!((hf.sample(p) - hf.signed_distance(p)).abs() < 1e-12);
        assert!((hf.sample(p) - 5.0).abs() < 1e-6);
    }

    /// A: world-Z framed HF matches legacy from_stock tops within grid tolerance.
    #[test]
    fn framed_world_z_matches_legacy_stock_top() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(20.0, 20.0, 10.0),
            },
            0.0,
        );
        let legacy = HeightField::from_stock(&stock, 32);
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let framed = HeightField::from_stock_in_frame(&stock, 32, &frame);
        assert!(framed.frame.is_some());
        // Interior cell: both should report ~10.
        let z_l = legacy.sample_z(10.0, 10.0).unwrap();
        let z_f = framed.sample_z(10.0, 10.0).unwrap();
        assert!((z_l - z_f).abs() < 0.05, "legacy={z_l} framed={z_f}");
        // Outside stock XY: framed must not invent material (height ≈ z_bottom).
        let outside = framed.sample_z(50.0, 50.0);
        assert!(outside.is_none() || outside.unwrap() <= framed.z_bottom + 1e-6);
    }

    /// B: tilted approach — mill in local Z, query local height.
    #[test]
    fn tilted_frame_endmill_lowers_local_height() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 20.0),
            },
            0.0,
        );
        for approach in [
            dvec3(0.0, 0.3, 0.95).normalize(),
            dvec3(0.3, 0.4, 0.866).normalize(),
        ] {
            let origin = dvec3(20.0, 20.0, 20.0);
            let frame = CutFrame::from_approach(origin, approach);
            let mut hf = HeightField::from_stock_in_frame(&stock, 48, &frame);
            let top0 = hf.sample_z(0.0, 0.0).expect("material at frame origin UV");
            // Feed tip at local (0,0,-2) in world.
            let tip_local = dvec3(0.0, 0.0, -2.0);
            let tip_world = frame.world(tip_local);
            let path = Toolpath::new(
                ToolpathId(1),
                "tilt",
                vec![
                    ToolpathPoint::xyz(frame.world(dvec3(0.0, 0.0, 2.0)), MotionType::Rapid),
                    ToolpathPoint::xyz(tip_world, MotionType::Feed),
                    ToolpathPoint::xyz(frame.world(dvec3(3.0, 0.0, -2.0)), MotionType::Feed),
                ],
            );
            hf.apply_toolpath_append(&path, 1.0, 2.0, 0.4);
            let top1 = hf.sample_z(0.0, 0.0).unwrap();
            assert!(
                top1 < top0 - 0.5,
                "approach={approach:?} top0={top0} top1={top1}"
            );
            assert!((top1 - (-2.0)).abs() < 0.6, "local tip Z ≈ -2, got {top1}");
            // Far from cut in local UV: still near initial.
            if let Some(far) = hf.sample_z(15.0, 15.0) {
                assert!(
                    far > top1 + 1.0,
                    "uncut local region must stay higher, far={far} cut={top1}"
                );
            }
        }
    }

    /// B: 45° rotated machining XY (approach still +Z, basis rotated via from_approach pick).
    #[test]
    fn rotated_xy_frame_mill_and_query_local() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(-20.0, -20.0, 0.0),
                max: dvec3(20.0, 20.0, 10.0),
            },
            0.0,
        );
        // Approach with XY components → non-identity X/Y basis (~45°-ish).
        let approach = dvec3(0.5, 0.5, 0.707).normalize();
        let frame = CutFrame::from_approach(DVec3::ZERO, approach);
        assert!((frame.handedness_det() - 1.0).abs() < 1e-6);
        let mut hf = HeightField::from_stock_in_frame(&stock, 40, &frame);
        let before = hf.sample_z(0.0, 0.0).unwrap();
        let tip = frame.world(dvec3(0.0, 0.0, 5.0));
        hf.mill_disk(0.0, 0.0, 5.0, 3.0);
        // mill_disk is field-local; tip world unused except for consistency check.
        let _ = tip;
        let after = hf.sample_z(0.0, 0.0).unwrap();
        assert!(after < before);
        assert!((after - 5.0).abs() < 0.05 || after <= 5.0);
    }

    /// C: no mill outside stock UV; empty columns stay at floor.
    #[test]
    fn no_removal_outside_stock_columns() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(10.0, 10.0, 10.0),
            },
            0.0,
        );
        let frame = CutFrame::from_approach(dvec3(5.0, 5.0, 10.0), DVec3::Z);
        let mut hf = HeightField::from_stock_in_frame(&stock, 32, &frame);
        // Local UV far outside projected stock.
        let before = hf.sample_z(40.0, 40.0);
        assert!(before.is_none());
        hf.mill_disk(40.0, 40.0, 0.0, 5.0);
        assert!(hf.sample_z(40.0, 40.0).is_none());
        // Interior still intact.
        let mid = hf.sample_z(0.0, 0.0).unwrap();
        assert!((mid - 0.0).abs() < 0.2 || mid >= hf.z_bottom);
        // At origin local: stock top relative to frame origin z=10 → local top ≈ 0.
        assert!(mid <= 0.2, "top at frame origin should be ~0, got {mid}");
    }

    /// D: cumulative framed ops; playback reset semantics preserved.
    #[test]
    fn framed_cumulative_and_playback_reset() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 20.0, 10.0),
            },
            0.0,
        );
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 10.0), DVec3::Z);
        let mut hf = HeightField::from_stock_in_frame(&stock, 40, &frame);
        let path1 = Toolpath::new(
            ToolpathId(1),
            "a",
            vec![
                ToolpathPoint::xyz(dvec3(5.0, 10.0, 10.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(5.0, 10.0, 4.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(12.0, 10.0, 4.0), MotionType::Feed),
            ],
        );
        let path2 = Toolpath::new(
            ToolpathId(2),
            "b",
            vec![
                ToolpathPoint::xyz(dvec3(28.0, 10.0, 10.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(28.0, 10.0, 5.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(35.0, 10.0, 5.0), MotionType::Feed),
            ],
        );
        hf.apply_toolpath_append(&path1, 1.0, 2.0, 0.5);
        // Field XY: world (8,10) → local (8,10) with this frame origin.
        let z_left = hf.sample_z(8.0, 10.0).unwrap();
        assert!(z_left <= -5.0 + 0.6, "local tip z=4-10=-6, got {z_left}");
        hf.apply_toolpath_append(&path2, 1.0, 2.0, 0.5);
        let z_left2 = hf.sample_z(8.0, 10.0).unwrap();
        assert!((z_left2 - z_left).abs() < 0.05, "op1 must persist");
        let z_right = hf.sample_z(31.0, 10.0).unwrap();
        assert!(z_right <= -4.0 + 0.6, "op2 local tip, got {z_right}");

        // Playback reset: apply_toolpath wipes then mills only path2.
        hf.apply_toolpath(&path2, 1.0, 2.0, 0.5);
        let z_left_reset = hf.sample_z(8.0, 10.0).unwrap();
        assert!(
            z_left_reset > z_left + 1.0,
            "reset must restore op1 zone, got {z_left_reset} vs prior {z_left}"
        );
    }

    #[test]
    fn rest_stock_query_uses_field_coords() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(10.0, 10.0, 5.0),
            },
            0.0,
        );
        let frame = CutFrame::from_approach(dvec3(5.0, 5.0, 5.0), DVec3::Z);
        let hf = HeightField::from_stock_in_frame(&stock, 16, &frame);
        let q: &dyn RestStockQuery = &hf;
        let h = q.sample_height_xy(0.0, 0.0).unwrap();
        assert!(h <= 0.2, "local top at origin ≈ 0, got {h}");
    }

    // ---- F5-A: solid stock vs AABB envelope ----

    fn oriented_blank(angle_z: f64, tilt_x: f64) -> StockBox {
        // Rotate about Z, then tip about X (YZ plane).
        let cz = angle_z.cos();
        let sz = angle_z.sin();
        let x0 = dvec3(cz, sz, 0.0);
        let y0 = dvec3(-sz, cz, 0.0);
        let z0 = DVec3::Z;
        let ct = tilt_x.cos();
        let st = tilt_x.sin();
        let y = y0 * ct + z0 * st;
        let z = -y0 * st + z0 * ct;
        let x = x0;
        StockBox::from_oriented_box(dvec3(0.0, 0.0, 5.0), x, y, z, dvec3(10.0, 10.0, 5.0))
    }

    #[test]
    fn solid_init_axis_aligned_matches_aabb_shape() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(-10.0, -10.0, 0.0),
                max: dvec3(10.0, 10.0, 10.0),
            },
            0.0,
        );
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let hf = HeightField::from_stock_in_frame(&stock, 32, &frame);
        assert!(hf.sample_z(0.0, 0.0).unwrap() > 9.5);
        assert!(
            hf.sample_z(50.0, 0.0).is_none()
                || hf.sample_z(50.0, 0.0).unwrap() <= hf.z_bottom + 1e-6
        );
    }

    #[test]
    fn solid_init_rotated_30_45_excludes_aabb_air() {
        for deg in [30.0_f64, 45.0] {
            let stock = oriented_blank(deg.to_radians(), 0.0);
            let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 10.0), DVec3::Z);
            let hf_solid = HeightField::from_stock_in_frame(&stock, 48, &frame);
            // Envelope-only stock would invent material at AABB corner.
            let mut aabb_only = stock.clone();
            aabb_only.shape = crate::cam::stock::StockShape::Aabb;
            let hf_aabb = HeightField::from_stock_in_frame(&aabb_only, 48, &frame);
            let corner = dvec3(stock.aabb.max.x - 0.5, stock.aabb.max.y - 0.5, 5.0);
            assert!(
                !stock.contains_world(corner),
                "{deg}°: corner must be outside OBB"
            );
            let lc = frame.local(corner);
            let solid_h = hf_solid.sample_z(lc.x, lc.y);
            let aabb_h = hf_aabb.sample_z(lc.x, lc.y);
            // Solid: empty or floor; AABB shape: material near top.
            let solid_empty = solid_h
                .map(|h| h <= hf_solid.z_bottom + 0.5)
                .unwrap_or(true);
            assert!(
                solid_empty,
                "{deg}° solid must not invent AABB-corner material"
            );
            if let Some(h) = aabb_h {
                assert!(
                    h > hf_aabb.z_bottom + 2.0,
                    "{deg}° AABB shape still fills envelope (contrast)"
                );
            }
        }
    }

    #[test]
    fn solid_init_tilted_blank() {
        let stock = oriented_blank(0.0, 30f64.to_radians());
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 12.0), DVec3::Z);
        let hf = HeightField::from_stock_in_frame(&stock, 40, &frame);
        assert!(hf.sample_z(0.0, 0.0).is_some());
        assert!(stock.contains_world(dvec3(0.0, 0.0, 5.0)));
    }

    #[test]
    fn occupancy_l_stock_no_material_in_notch() {
        let bounds = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(20.0, 20.0, 10.0),
        };
        let stock = StockBox::from_occupancy_sample(bounds, 24, |p| p.x < 12.0 || p.y < 8.0);
        let frame = CutFrame::from_approach(dvec3(10.0, 10.0, 10.0), DVec3::Z);
        let hf = HeightField::from_stock_in_frame(&stock, 32, &frame);
        let notch = frame.local(dvec3(16.0, 16.0, 5.0));
        let h = hf.sample_z(notch.x, notch.y);
        assert!(
            h.is_none() || h.unwrap() <= hf.z_bottom + 0.75,
            "L-notch must stay empty, got {h:?}"
        );
        let arm = frame.local(dvec3(5.0, 15.0, 5.0));
        let ha = hf.sample_z(arm.x, arm.y).unwrap();
        assert!(ha > hf.z_bottom + 2.0, "L-arm must have material, got {ha}");
    }

    // ---- F5-B: CutFrame remapping ----

    #[test]
    fn remap_world_z_to_world_z_preserves_cut() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 10.0),
            },
            0.0,
        );
        let f1 = CutFrame::from_approach(dvec3(20.0, 20.0, 10.0), DVec3::Z);
        let mut hf = HeightField::from_stock_in_frame(&stock, 40, &f1);
        hf.mill_disk(0.0, 0.0, -4.0, 5.0);
        let before = hf.sample_z(0.0, 0.0).unwrap();
        let hf2 = hf.remap_remaining_to_frame(&stock, &f1, 40);
        let after = hf2.sample_z(0.0, 0.0).unwrap();
        assert!(
            (after - before).abs() < 0.35,
            "same-frame remap must keep cut, before={before} after={after}"
        );
    }

    #[test]
    fn remap_sequences_keep_cumulative_material() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(-20.0, -20.0, 0.0),
                max: dvec3(20.0, 20.0, 20.0),
            },
            0.0,
        );
        let sequences: &[(DVec3, DVec3)] = &[
            (DVec3::Z, dvec3(0.0, 0.3, 0.95).normalize()),
            (DVec3::Z, dvec3(0.5, 0.0, 0.866).normalize()),
            (
                dvec3(0.0, 0.3, 0.95).normalize(),
                dvec3(0.5, 0.0, 0.866).normalize(),
            ),
            (dvec3(0.5, 0.0, 0.866).normalize(), DVec3::Z),
        ];
        for (a1, a2) in sequences {
            let f1 = CutFrame::from_approach(dvec3(0.0, 0.0, 20.0), *a1);
            let f2 = CutFrame::from_approach(dvec3(0.0, 0.0, 20.0), *a2);
            let mut hf = HeightField::from_stock_in_frame(&stock, 36, &f1);
            let virgin = hf.sample_z(0.0, 0.0).unwrap();
            hf.mill_disk(0.0, 0.0, virgin - 6.0, 4.0);
            let cut_z = hf.sample_z(0.0, 0.0).unwrap();
            assert!(cut_z < virgin - 3.0);
            let remapped = hf.remap_remaining_to_frame(&stock, &f2, 36);
            // Centre world point that was lowered must not reappear as virgin in new frame.
            let probe = f1.world(dvec3(0.0, 0.0, cut_z + 1.0));
            assert!(
                remapped.signed_distance(probe) > -0.5,
                "cleared region must not fully refill after remap a1={a1:?} a2={a2:?}"
            );
            // Uncut far material still present.
            let far_w = f1.world(dvec3(12.0, 12.0, virgin - 1.0));
            if stock.contains_world(far_w) {
                assert!(
                    remapped.signed_distance(far_w) <= 0.5,
                    "uncut stock must survive remap"
                );
            }
        }
    }

    #[test]
    fn remap_three_approaches_chain() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(-15.0, -15.0, 0.0),
                max: dvec3(15.0, 15.0, 15.0),
            },
            0.0,
        );
        let approaches = [
            DVec3::Z,
            dvec3(0.0, 0.3, 0.95).normalize(),
            dvec3(0.3, 0.4, 0.866).normalize(),
        ];
        let mut frame = CutFrame::from_approach(dvec3(0.0, 0.0, 15.0), approaches[0]);
        let mut hf = HeightField::from_stock_in_frame(&stock, 32, &frame);
        hf.mill_disk(0.0, 0.0, hf.sample_z(0.0, 0.0).unwrap() - 3.0, 3.0);
        for a in &approaches[1..] {
            let next = CutFrame::from_approach(dvec3(0.0, 0.0, 15.0), *a);
            hf = hf.remap_remaining_to_frame(&stock, &next, 32);
            frame = next;
            let center = frame.world(dvec3(0.0, 0.0, hf.z_bottom + 1.0));
            // Still a valid field; query at local origin UV.
            let _ = hf.sample_z(0.0, 0.0);
            let _ = center;
        }
        assert!(hf.frame.is_some());
    }

    // ---- F5-C: BallMill ----

    #[test]
    fn ballmill_horizontal_sphere_not_flat_cylinder() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 20.0),
            },
            0.0,
        );
        let frame = CutFrame::from_approach(dvec3(20.0, 20.0, 20.0), DVec3::Z);
        let mut ball = HeightField::from_stock_in_frame(&stock, 48, &frame);
        let mut flat = HeightField::from_stock_in_frame(&stock, 48, &frame);
        let tip_z = -2.0;
        let r = 5.0;
        ball.mill_ball(0.0, 0.0, tip_z, r);
        flat.mill_disk(0.0, 0.0, tip_z, r);
        let z_center_ball = ball.sample_z(0.0, 0.0).unwrap();
        let z_center_flat = flat.sample_z(0.0, 0.0).unwrap();
        assert!(
            (z_center_ball - tip_z).abs() < 0.15,
            "ball centre tip ≈ tip_z, got {z_center_ball}"
        );
        assert!((z_center_flat - tip_z).abs() < 0.15);
        // At radial distance 0.8 R: ball surface higher than flat tip.
        let d = r * 0.8;
        let z_side_ball = ball.sample_z(d, 0.0).unwrap();
        let z_side_flat = flat.sample_z(d, 0.0).unwrap();
        let expect = tip_z + r - (r * r - d * d).sqrt();
        assert!(
            (z_side_ball - expect).abs() < 0.35,
            "sphere cap side, got {z_side_ball} expect {expect}"
        );
        assert!(
            z_side_ball > z_side_flat + 0.5,
            "ball must leave more material at rim than flat disk ({z_side_ball} vs {z_side_flat})"
        );
    }

    /// Many stamps shared out among threads leave exactly the heights they
    /// leave one after the other, whatever the cutter.
    #[test]
    fn stamps_on_many_threads_leave_the_same_heights() {
        let stock = StockBox::from_aabb(Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(100.0, 80.0, 20.0) }, 0.0);
        let frame = CutFrame::from_approach(dvec3(50.0, 40.0, 20.0), DVec3::Z);
        let stamps: Vec<(f64, f64, f64)> = (0..9000).map(|k| k as f64).map(|k| (55.0 * (0.013 * k).sin(), 45.0 * (0.0071 * k).cos(), -6.0 - 5.0 * (0.05 * k).sin())).collect();
        for profile in [RemovalProfile::FlatEnd, RemovalProfile::BallNose, RemovalProfile::torus(1.5), RemovalProfile::Cone { half_angle_mdeg: 45_000, tip_radius_um: 200 }] {
            let mut many = HeightField::from_stock_in_frame(&stock, 1000, &frame);
            let mut one = many.clone();
            many.mill_all(&stamps, 4.0, profile);
            stamps.iter().for_each(|&(x, y, z)| one.mill_profile(x, y, z, 4.0, profile));
            assert!(one.changed_cell_count() > 10_000);
            assert!(one.heights.iter().zip(&many.heights).all(|(a, b)| a.to_bits() == b.to_bits()), "{profile:?}");
        }
    }

    /// Torusfräser (accepted 2026-12-07): flat to R − r, then the corner.
    #[test]
    fn bull_nose_flat_centre_and_corner() {
        let stock = StockBox::from_aabb(Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(40.0, 40.0, 20.0) }, 0.0);
        let frame = CutFrame::from_approach(dvec3(20.0, 20.0, 20.0), DVec3::Z);
        let mut hf = HeightField::from_stock_in_frame(&stock, 160, &frame);
        let (tip_z, r, rc) = (-4.0, 5.0, 2.0);
        hf.mill_profile(0.0, 0.0, tip_z, r, RemovalProfile::torus(rc));
        // Flat up to R − r = 3.
        for d in [0.0, 1.5, 2.8] {
            assert!((hf.sample_z(d, 0.0).unwrap() - tip_z).abs() < 0.05, "flat at {d}");
        }
        // On the corner: z = tip + r − √(r² − (d − 3)²).
        let d = 4.5;
        let expect = tip_z + rc - (rc * rc - (d - 3.0_f64).powi(2)).sqrt();
        assert!((hf.sample_z(d, 0.0).unwrap() - expect).abs() < 0.2, "{} vs {expect}", hf.sample_z(d, 0.0).unwrap());
        assert!(hf.sample_z(d, 0.0).unwrap() > tip_z + 0.3);
        // The tool profile matches: Unsupported only without a corner.
        let mut tool = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(1), "T", 10.0);
        tool.corner_radius = rc;
        assert_eq!(RemovalProfile::from_tool(&tool), RemovalProfile::torus(rc));
    }

    #[test]
    fn ballmill_tilted_frames_and_cumulative() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(-20.0, -20.0, 0.0),
                max: dvec3(20.0, 20.0, 20.0),
            },
            0.0,
        );
        for approach in [
            dvec3(0.0, 0.3, 0.95).normalize(),
            dvec3(0.5, 0.0, 0.866).normalize(),
        ] {
            let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 20.0), approach);
            let mut hf = HeightField::from_stock_in_frame(&stock, 40, &frame);
            let tip = frame.world(dvec3(0.0, 0.0, -1.0));
            let path = Toolpath::new(
                ToolpathId(9),
                "ball",
                vec![
                    ToolpathPoint::xyz(frame.world(dvec3(0.0, 0.0, 2.0)), MotionType::Rapid),
                    ToolpathPoint::xyz(tip, MotionType::Feed),
                    ToolpathPoint::xyz(frame.world(dvec3(4.0, 0.0, -1.0)), MotionType::Feed),
                ],
            );
            hf.apply_toolpath_append_with_profile(&path, 1.0, 4.0, 0.4, RemovalProfile::BallNose);
            let z0 = hf.sample_z(0.0, 0.0).unwrap();
            assert!(z0 < 0.5, "ball cut lowers centre, got {z0}");
            // Outside radius: little/no cut.
            if let Some(z_out) = hf.sample_z(12.0, 0.0) {
                assert!(z_out > z0 + 1.0, "outside ball contact");
            }
        }
    }

    #[test]
    fn ballmill_rejects_mismatched_tool_axis() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(20.0, 20.0, 10.0),
            },
            0.0,
        );
        let frame = CutFrame::from_approach(dvec3(10.0, 10.0, 10.0), DVec3::Z);
        let mut hf = HeightField::from_stock_in_frame(&stock, 24, &frame);
        let before = hf.sample_z(0.0, 0.0).unwrap();
        let path = Toolpath::new(
            ToolpathId(1),
            "bad",
            vec![
                ToolpathPoint::xyz(frame.world(dvec3(0.0, 0.0, 1.0)), MotionType::Rapid),
                ToolpathPoint::xyz(frame.world(dvec3(0.0, 0.0, -1.0)), MotionType::Feed),
            ],
        );
        // Approach tilted 30° vs field Z → must refuse BallNose carve.
        let bad_axis = dvec3(0.0, 0.3, 0.95).normalize();
        hf.apply_toolpath_append_with_profile_ex(
            &path,
            1.0,
            3.0,
            0.5,
            RemovalProfile::BallNose,
            Some(bad_axis),
        );
        assert!(hf.ball_axis_rejected);
        assert!(
            (hf.sample_z(0.0, 0.0).unwrap() - before).abs() < 1e-9,
            "rejected ball mill must not change heights"
        );
        // Matching axis works.
        hf.apply_toolpath_append_with_profile_ex(
            &path,
            1.0,
            3.0,
            0.5,
            RemovalProfile::BallNose,
            Some(DVec3::Z),
        );
        assert!(!hf.ball_axis_rejected);
        assert!(hf.sample_z(0.0, 0.0).unwrap() < before - 0.5);
    }

    /// Accuracy target: after hops ending at world-Z, |Δh| ≤ max(0.75, 0.75·cell_xy).
    /// Phase-3 baseline was ~2.5 mm at res=40; Phase-4 uses bilinear + adaptive Z.
    #[test]
    fn remap_roundtrip_error_bounds() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(-20.0, -20.0, 0.0),
                max: dvec3(20.0, 20.0, 20.0),
            },
            0.0,
        );
        let res = 64usize;
        let f0 = CutFrame::from_approach(dvec3(0.0, 0.0, 20.0), DVec3::Z);
        let mut hf = HeightField::from_stock_in_frame(&stock, res, &f0);
        let (cx, cy) = hf.cell_size_xy();
        let tol = (0.75 * cx.min(cy)).max(0.75);
        let virgin = hf.sample_z(0.0, 0.0).unwrap();
        hf.mill_disk(0.0, 0.0, virgin - 5.0, 6.0);
        let cut_ref = hf.sample_z_bilinear(0.0, 0.0).unwrap();
        let chains: &[(&str, &[DVec3])] = &[
            ("z_30", &[DVec3::Z, dvec3(0.0, 0.3, 0.95).normalize()]),
            ("z_45", &[DVec3::Z, dvec3(0.5, 0.0, 0.866).normalize()]),
            (
                "z_30_45",
                &[
                    DVec3::Z,
                    dvec3(0.0, 0.3, 0.95).normalize(),
                    dvec3(0.5, 0.0, 0.866).normalize(),
                ],
            ),
            (
                "z_45_z",
                &[DVec3::Z, dvec3(0.5, 0.0, 0.866).normalize(), DVec3::Z],
            ),
            (
                "30_45_z",
                &[
                    dvec3(0.0, 0.3, 0.95).normalize(),
                    dvec3(0.5, 0.0, 0.866).normalize(),
                    DVec3::Z,
                ],
            ),
            (
                "z_30_45_z",
                &[
                    DVec3::Z,
                    dvec3(0.0, 0.3, 0.95).normalize(),
                    dvec3(0.5, 0.0, 0.866).normalize(),
                    DVec3::Z,
                ],
            ),
        ];
        for (name, chain) in chains {
            let mut frame = CutFrame::from_approach(dvec3(0.0, 0.0, 20.0), chain[0]);
            let mut cur = if (frame.z - f0.z).length() > 1e-9 {
                // Transfer the cut from world-Z field into the first chain frame.
                hf.remap_remaining_to_frame(&stock, &frame, res)
            } else {
                hf.clone()
            };
            for a in &chain[1..] {
                let next = CutFrame::from_approach(dvec3(0.0, 0.0, 20.0), *a);
                cur = cur.remap_remaining_to_frame(&stock, &next, res);
                frame = next;
            }
            if (frame.z - DVec3::Z).length() < 1e-9 {
                let z = cur.sample_z_bilinear(0.0, 0.0).unwrap();
                assert!(
                    z < virgin - 2.0,
                    "{name}: cut must survive, z={z} virgin={virgin}"
                );
                let err = (z - cut_ref).abs();
                assert!(
                    err < tol,
                    "{name}: height error {err:.3} mm exceeds tol {tol:.3} (cell≈{:.3})",
                    cx.min(cy)
                );
            }
            let probe_air = frame.world(dvec3(0.0, 0.0, virgin + 2.0));
            assert!(
                !cur.remaining_contains_world(probe_air),
                "{name}: no material above virgin"
            );
        }
    }

    #[test]
    fn remap_single_hop_tighter_than_multi_hop() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(-20.0, -20.0, 0.0),
                max: dvec3(20.0, 20.0, 20.0),
            },
            0.0,
        );
        let res = 64;
        let f0 = CutFrame::from_approach(dvec3(0.0, 0.0, 20.0), DVec3::Z);
        let mut hf = HeightField::from_stock_in_frame(&stock, res, &f0);
        let virgin = hf.sample_z(0.0, 0.0).unwrap();
        hf.mill_disk(0.0, 0.0, virgin - 5.0, 6.0);
        let cut_ref = hf.sample_z_bilinear(0.0, 0.0).unwrap();
        let f45 =
            CutFrame::from_approach(dvec3(0.0, 0.0, 20.0), dvec3(0.5, 0.0, 0.866).normalize());
        let one = hf
            .remap_remaining_to_frame(&stock, &f45, res)
            .remap_remaining_to_frame(&stock, &f0, res);
        let via30 = hf
            .remap_remaining_to_frame(
                &stock,
                &CutFrame::from_approach(dvec3(0.0, 0.0, 20.0), dvec3(0.0, 0.3, 0.95).normalize()),
                res,
            )
            .remap_remaining_to_frame(&stock, &f45, res)
            .remap_remaining_to_frame(&stock, &f0, res);
        let e1 = (one.sample_z_bilinear(0.0, 0.0).unwrap() - cut_ref).abs();
        let e3 = (via30.sample_z_bilinear(0.0, 0.0).unwrap() - cut_ref).abs();
        assert!(e1 < 0.6, "single round-trip error {e1}");
        // Multi-hop may be worse but must stay within Phase-4 budget.
        assert!(e3 < 1.2, "3-hop error {e3}");
        assert!(
            e3 + 1e-6 >= e1 * 0.5,
            "sanity: multi-hop not magically better without cause"
        );
    }

    #[test]
    fn session_mesh_stock_occupancy_workflow() {
        use crate::cad::geometry::RenderMeshData;
        use crate::cam::session::CamSession;
        use crate::scene::object::{ObjectKind, SceneObject};
        use crate::scene::object_id::{BodyId, CadObjectId, MeshId};
        use crate::scene::scene::Scene;

        fn cube_mesh(id: MeshId, min: DVec3, max: DVec3) -> RenderMeshData {
            let (x0, y0, z0) = (min.x, min.y, min.z);
            let (x1, y1, z1) = (max.x, max.y, max.z);
            RenderMeshData {
                id,
                cad_body_id: BodyId(1),
                cad_face_id: None,
                vertices: vec![
                    dvec3(x0, y0, z0),
                    dvec3(x1, y0, z0),
                    dvec3(x1, y1, z0),
                    dvec3(x0, y1, z0),
                    dvec3(x0, y0, z1),
                    dvec3(x1, y0, z1),
                    dvec3(x1, y1, z1),
                    dvec3(x0, y1, z1),
                ],
                normals: vec![DVec3::Z; 8],
                indices: vec![
                    0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3,
                    7, 2, 7, 6, 3, 0, 4, 3, 4, 7,
                ],
            }
        }

        // --- Quader via set_stock_from_selection ---
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        cam.stock_occupancy_max_cell_mm = 1.0;
        cam.stock_occupancy_resolution = 96;
        let mid = MeshId(7001);
        scene.render_meshes.insert(
            mid,
            cube_mesh(mid, dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0)),
        );
        let wid = CadObjectId(8001);
        scene
            .add(
                SceneObject::new(wid, "wp", ObjectKind::Workpiece)
                    .with_mesh(mid)
                    .with_bounds(Some(Aabb {
                        min: dvec3(0.0, 0.0, 0.0),
                        max: dvec3(20.0, 20.0, 10.0),
                    })),
            )
            .unwrap();
        scene.selection = vec![wid];
        cam.set_stock_from_selection(&mut scene, 0.0).unwrap();
        let stock = cam.stock.as_ref().unwrap();
        assert!(
            stock.is_occupancy(),
            "session must use Occupancy, got {} fallback={:?}",
            stock.shape_kind_label(),
            cam.stock_aabb_fallback_reason
        );
        assert!(cam.stock_aabb_fallback_reason.is_none());
        let report = cam.last_occupancy_report.expect("occupancy report");
        assert!(
            (report.cell_mm.x - 1.0).abs() < 1e-6,
            "expected ~1 mm cells, got {:?}",
            report.cell_mm
        );
        assert!(!report.capped);

        let frame = CutFrame::from_approach(dvec3(10.0, 10.0, 10.0), DVec3::Z);
        let mut hf = HeightField::from_stock_in_frame(stock, 24, &frame);
        let tip = frame.world(dvec3(0.0, 0.0, -2.0));
        let path = Toolpath::new(
            ToolpathId(1),
            "cut",
            vec![
                ToolpathPoint::xyz(frame.world(dvec3(0.0, 0.0, 2.0)), MotionType::Rapid),
                ToolpathPoint::xyz(tip, MotionType::Feed),
                ToolpathPoint::xyz(frame.world(dvec3(3.0, 0.0, -2.0)), MotionType::Feed),
            ],
        );
        hf.apply_toolpath_append(&path, 1.0, 2.0, 0.4);
        assert!(hf.sample_z(0.0, 0.0).unwrap() < -1.0);

        // --- L via set_stock_box (two-box occupancy already tested); notch empty in HF ---
        let a = StockBox::try_from_world_meshes(
            &[
                (
                    cube_mesh(MeshId(1), dvec3(0.0, 0.0, 0.0), dvec3(12.0, 20.0, 10.0)).vertices,
                    cube_mesh(MeshId(1), dvec3(0.0, 0.0, 0.0), dvec3(12.0, 20.0, 10.0)).indices,
                ),
                (
                    cube_mesh(MeshId(2), dvec3(0.0, 0.0, 0.0), dvec3(20.0, 8.0, 10.0)).vertices,
                    cube_mesh(MeshId(2), dvec3(0.0, 0.0, 0.0), dvec3(20.0, 8.0, 10.0)).indices,
                ),
            ],
            0.0,
            20,
        )
        .unwrap();
        cam.set_stock_box(&mut scene, a).unwrap();
        assert!(cam.stock.as_ref().unwrap().is_occupancy());
        let hf_l = HeightField::from_stock_in_frame(cam.stock.as_ref().unwrap(), 24, &frame);
        let notch = frame.local(dvec3(16.0, 16.0, 5.0));
        let nh = hf_l.sample_z(notch.x, notch.y);
        assert!(
            nh.is_none() || nh.unwrap() <= hf_l.z_bottom + 1.0,
            "L notch empty in HF"
        );
    }

    #[test]
    fn integration_oriented_stock_remap_and_ball() {
        let stock = oriented_blank(45f64.to_radians(), 0.0);
        let f1 = CutFrame::from_approach(dvec3(0.0, 0.0, 12.0), DVec3::Z);
        let mut hf = HeightField::from_stock_in_frame(&stock, 40, &f1);
        let path = Toolpath::new(
            ToolpathId(1),
            "b",
            vec![
                ToolpathPoint::xyz(f1.world(dvec3(0.0, 0.0, 2.0)), MotionType::Rapid),
                ToolpathPoint::xyz(f1.world(dvec3(0.0, 0.0, -1.0)), MotionType::Feed),
                ToolpathPoint::xyz(f1.world(dvec3(2.0, 0.0, -1.0)), MotionType::Feed),
            ],
        );
        hf.apply_toolpath_append_with_profile(&path, 1.0, 3.0, 0.4, RemovalProfile::BallNose);
        let z_cut = hf.sample_z(0.0, 0.0).unwrap();
        let f2 = CutFrame::from_approach(dvec3(0.0, 0.0, 12.0), dvec3(0.0, 0.3, 0.95).normalize());
        let hf2 = hf.remap_remaining_to_frame(&stock, &f2, 40);
        let probe = f1.world(dvec3(0.0, 0.0, z_cut + 0.5));
        assert!(
            hf2.signed_distance(probe) > -1.0,
            "ball-cleared zone must not refill after remap"
        );
        // AABB corner air still empty after remap.
        let corner = dvec3(stock.aabb.max.x - 0.3, stock.aabb.max.y - 0.3, 5.0);
        assert!(!stock.contains_world(corner));
        assert!(hf2.signed_distance(corner) > 0.0);
    }

    /// Practical STEP validation: import box.step → Occupancy stock → HF mill → remap.
    /// This is geometric (not viewport screenshots); see `testdata/phase3_visual_checklist.md`.
    #[test]
    fn step_box_occupancy_and_remap_validation() {
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        use crate::cam::session::CamSession;
        use crate::scene::object::ObjectKind;
        use std::path::PathBuf;

        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/box.step");
        if !path.exists() {
            return;
        }
        // Fine tessellation for stock accuracy (display default is often Medium=0.1).
        let (doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.05)
            .expect("box.step");
        let body = &doc.bodies[0];
        let body_oid = scene
            .objects
            .iter()
            .find(|o| o.mesh_id == body.mesh_id)
            .map(|o| o.id)
            .expect("body scene node");
        if let Some(obj) = scene.get_mut(body_oid) {
            obj.kind = ObjectKind::Workpiece;
        }
        scene.selection = vec![body_oid];

        let mut cam = CamSession::new();
        cam.stock_occupancy_max_cell_mm = 1.0;
        cam.stock_occupancy_resolution = 96;
        cam.heightfield_max_cell_mm = 1.0;
        cam.set_stock_from_selection(&mut scene, 0.5)
            .expect("stock from STEP body mesh");
        let stock = cam.stock.as_ref().expect("stock");
        assert!(
            stock.is_occupancy(),
            "STEP workflow must use Occupancy, fallback={:?}",
            cam.stock_aabb_fallback_reason
        );
        let report = cam.last_occupancy_report.expect("report");
        let cell = report.cell_mm;
        assert!(
            cell.x <= 1.05 && cell.y <= 1.05 && cell.z <= 1.05,
            "cell_mm {:?} should be ≤ ~1 mm (or just above if capped)",
            cell
        );

        let res = cam.heightfield_resolution;
        let f0 = CutFrame::from_approach(
            stock.aabb.center() + DVec3::Z * stock.aabb.size().z * 0.5,
            DVec3::Z,
        );
        let mut hf = HeightField::from_stock_in_frame(stock, res, &f0);
        let virgin = hf.sample_z_bilinear(0.0, 0.0).unwrap_or(hf.z_top);
        hf.mill_disk(0.0, 0.0, virgin - 2.0, 4.0);
        let cut = hf.sample_z_bilinear(0.0, 0.0).unwrap();
        let f30 = CutFrame::from_approach(f0.origin, dvec3(0.0, 0.3, 0.95).normalize());
        let remapped = hf
            .remap_remaining_to_frame(stock, &f30, res)
            .remap_remaining_to_frame(stock, &f0, res);
        let after = remapped.sample_z_bilinear(0.0, 0.0).unwrap();
        let err = (after - cut).abs();
        let (cx, cy) = hf.cell_size_xy();
        let tol = (0.75 * cx.min(cy)).max(0.75);
        assert!(
            err < tol,
            "STEP box remap round-trip error {err:.3} > tol {tol:.3} (HF cell {:.3})",
            cx.min(cy)
        );
        // Notch-free solid: outside AABB envelope must stay empty.
        let outside = stock.aabb.max + dvec3(5.0, 5.0, 0.0);
        assert!(!stock.contains_world(outside));
    }
}

#[cfg(test)]
mod cone_tests {
    use super::*;
    use crate::cam::toolpath::ToolpathPoint;
    use crate::scene::object_id::ToolpathId;

    /// 2027-01-01: a centre drill of the table cuts with its pilot, its 60°
    /// cone and its body, in the height field and in the volume alike; a
    /// spotting drill stays pointed.
    #[test]
    fn a_centre_drill_cuts_with_pilot_and_cone() {
        use crate::cam::tool_library::{CutValues, ToolLibrary};
        let mut lib = ToolLibrary::default().tools.into_iter().find(|t| t.kind == ToolKind::CenterDrill).unwrap();
        lib.diameter = 3.15;
        let tool = lib.to_cutting_spec(&CutValues::default());
        let c = tool.centre.unwrap();
        assert_eq!((tool.diameter, tool.nominal_diameter(), c.length), (8.0, 3.15, 3.9));
        assert!(tool.flute_length >= c.height_at(8.0));
        let profile = RemovalProfile::from_tool(&tool);
        let stock = StockBox::from_aabb(Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(20.0, 20.0, 10.0) }, 0.0);
        let path = Toolpath::new(
            ToolpathId(1),
            "c",
            vec![ToolpathPoint::xyz(dvec3(10.0, 10.0, 11.0), MotionType::Feed), ToolpathPoint::xyz(dvec3(10.0, 10.0, 4.0), MotionType::Feed)],
        );
        // 6 mm deep: pilot to 2.1 under the top, the cone from there.
        let top_r = 1.575 + 2.1 * 30f64.to_radians().tan();
        let mut hf = HeightField::from_stock(&stock, 400);
        hf.apply_toolpath_append_with_profile(&path, 1.0, 4.0, 0.05, profile);
        let z = |d: f64| hf.sample_z(10.0 + d, 10.0).unwrap();
        assert!((z(1.2) - 4.72).abs() < 0.1, "the point: {}", z(1.2));
        assert!((z(2.0) - (7.9 + 0.425 * 3f64.sqrt())).abs() < 0.15, "the cone: {}", z(2.0));
        assert!((z(top_r + 0.1) - 10.0).abs() < 1e-9, "beside it: {}", z(top_r + 0.1));
        let mut vol = crate::cam::rest_volume3d::RestVolume3D::from_stock(&stock, 0.2);
        vol.apply_toolpath_append(&path, 1.0, 4.0, DVec3::Z, profile, tool.flute_length);
        for (d, h, there) in [(1.2, 5.5, false), (2.0, 7.5, true), (2.0, 9.5, false), (3.2, 9.5, true), (0.0, 3.7, true)] {
            assert_eq!(vol.contains_world(dvec3(10.0 + d, 10.0, h)), there, "{d} beside the axis at {h}");
        }
        // Without a pilot, or with a shank as thin as itself: pointed.
        lib.no_pilot = true;
        assert_eq!(RemovalProfile::from_tool(&lib.to_cutting_spec(&CutValues::default())), RemovalProfile::cone(45.0, 0.0));
        (lib.no_pilot, lib.shank_diameter) = (false, 3.15);
        assert!(lib.to_cutting_spec(&CutValues::default()).centre.is_none());
    }

    /// A 90° chamfer mill (pointed) along the +X edge of a block, axis 0.5
    /// beside it, tip 1.0 below the top: a 45° chamfer of 0.5 mm. 0.25 inside
    /// the edge the top is 0.25 lower; 0.6 inside it is untouched.
    #[test]
    fn cone_cuts_a_45_degree_chamfer() {
        let stock = StockBox::from_aabb(Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(20.0, 20.0, 10.0) }, 0.0);
        let mut hf = HeightField::from_stock(&stock, 400);
        let path = Toolpath::new(
            ToolpathId(1),
            "c",
            vec![
                ToolpathPoint::xyz(dvec3(20.5, 2.0, 9.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(20.5, 18.0, 9.0), MotionType::Feed),
            ],
        );
        let cone = RemovalProfile::cone(45.0, 0.0);
        hf.apply_toolpath_append_with_profile(&path, 1.0, 3.0, 0.05, cone);
        let z = |x: f64| hf.sample_z(x, 10.0).unwrap();
        assert!((z(19.75) - 9.75).abs() < 0.06, "{}", z(19.75));
        assert!((z(19.9) - 9.6).abs() < 0.06, "{}", z(19.9));
        assert!((z(19.4) - 10.0).abs() < 1e-9, "{}", z(19.4));
        // Chamfer mill with a known angle → its cone; without → no cone.
        let mut t = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(1), "F", 6.0);
        t.kind = ToolKind::ChamferMill;
        t.tip_angle_deg = Some(90.0);
        t.tip_diameter = 0.3;
        assert_eq!(RemovalProfile::from_tool(&t), RemovalProfile::cone(45.0, 0.15));
        t.tip_angle_deg = None;
        assert_eq!(RemovalProfile::from_tool(&t), RemovalProfile::FlatEnd);
    }
}

//! Rest material all round a rotary axis (2026-12-21), display only.
//!
//! The vertical display rays of [`crate::cam::rest_volume3d::RestVolume3D`]
//! meet the side of a round bar at a glancing angle: lettering carved there
//! falls apart into blocks. Here the material is seen from the axis: for
//! each cell in (u along the axis, φ about it) the radius at which a ray
//! from the axis leaves the material — the same resolution all round. A
//! tool cuts each ray by the exact interval of its body
//! ([`TurnedBody::interval`]).
//!
//! One radius per ray: material under an overhang (a hole beside the axis)
//! cannot be shown. So it stands in for the vertical rays only while every
//! path cut so far is 4-axis simultaneous, its tool radial. Checks, planning
//! and export keep to `RestVolume3D`.
//!
//! The mesh is made in patches ([`PATCH`] cells square): while playing only
//! those the tool touched are built and uploaded again.

use crate::cad::geometry::RenderMeshData;
use crate::cam::heightfield::RemovalProfile;
use crate::cam::rest_dexel::TurnedBody;
use crate::cam::rest_dexel_mesh::{class, class_color, excess_class};
use crate::cam::stock::StockBox;
use crate::cam::toolpath::{MotionType, Toolpath};
use crate::cam::wrap::WrapAxis;
use crate::scene::object_id::{BodyId, MeshId};
use glam::DVec3;
use std::f64::consts::{PI, TAU};

/// Cell size [mm] of the fine and the coarse rest material display.
pub const CELL_FINE_MM: f64 = 0.1;
pub const CELL_COARSE_MM: f64 = 0.2;
/// Most cells (larger parts: coarser cells).
const MAX_CELLS: f64 = 3.0e6;
/// Cells of a mesh patch along each direction.
pub const PATCH: usize = 96;
/// Cells of a tile drawn with few faces when it is even (divides PATCH).
const TILE: usize = 8;
/// Radii equal within this [mm] make an even tile (float rounding).
const EVEN_MM: f32 = 2e-4;

/// Radii over the cells (u, φ); cell centres at half steps.
#[derive(Debug, Clone, PartialEq)]
pub struct RadialGrid {
    pub axis: WrapAxis,
    pub u0: f64,
    pub du: f64,
    pub nu: usize,
    pub nphi: usize,
}

impl RadialGrid {
    fn dphi(&self) -> f64 {
        TAU / self.nphi as f64
    }

    fn u_at(&self, i: usize) -> f64 {
        self.u0 + (i as f64 + 0.5) * self.du
    }

    fn phi_at(&self, j: usize) -> f64 {
        (j as f64 + 0.5) * self.dphi()
    }

    fn patches(&self) -> (usize, usize) {
        (self.nu.div_ceil(PATCH), self.nphi.div_ceil(PATCH))
    }

    pub fn patch_count(&self) -> usize {
        let (a, b) = self.patches();
        a * b
    }
}

/// The rest material seen from the axis.
#[derive(Debug, Clone)]
pub struct RadialRest {
    pub grid: RadialGrid,
    /// Row-major by u: `rho[i * nphi + j]`; 0 = no material.
    rho: Vec<f32>,
    /// Largest radius of the stock.
    top: f64,
    /// Bore of a tube about the axis (0: solid): no material below it.
    bore: f64,
}

/// The finished part on the same rays: its radius (0 = none) and how square
/// to the ray its surface stands there (|n · r|, 1 = square).
#[derive(Debug, Clone)]
pub struct RadialPart {
    rho: Vec<f32>,
    slope: Vec<f32>,
    /// Stretch of the part along the axis.
    span: (f64, f64),
}

/// The tool of a path as the display cuts it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RadialTool {
    pub radius: f64,
    pub profile: RemovalProfile,
}

/// The tool at one place of the path: tip and direction seen along the axis.
struct Place {
    u: f64,
    phi: f64,
    rho: f64,
    /// Angle of the tool axis.
    dir: f64,
}

/// Shortest turn from `a` to `b`.
fn turn(a: f64, b: f64) -> f64 {
    (b - a + PI).rem_euclid(TAU) - PI
}

/// A path the radial view can show: 4-axis simultaneous.
pub fn axis_of(path: &Toolpath) -> Option<WrapAxis> {
    path.rotary.filter(|_| path.points.iter().all(|p| p.rotary_deg.is_some()))
}

impl RadialRest {
    /// The untouched stock; `None` when it does not hold the axis.
    pub fn from_stock(stock: &StockBox, axis: WrapAxis, cell: f64) -> Option<Self> {
        let (lo, hi) = (stock.aabb.min, stock.aabb.max);
        let (mut u0, mut u1, mut reach) = (f64::INFINITY, f64::NEG_INFINITY, 0.0f64);
        for k in 0..8 {
            let c = DVec3::new(
                if k & 1 == 0 { lo.x } else { hi.x },
                if k & 2 == 0 { lo.y } else { hi.y },
                if k & 4 == 0 { lo.z } else { hi.z },
            );
            let (u, _, r) = axis.cylindrical(c);
            (u0, u1, reach) = (u0.min(u), u1.max(u), reach.max(r));
        }
        // A tube: only one about this axis can be seen from it.
        let bore = stock.bore();
        if let crate::cam::stock::StockShape::Cylinder { center, axis: a, .. } = stock.shape {
            if bore > 0.0 && (a.cross(axis.dir).length() > 1e-6 || axis.cylindrical(center).2 > 1e-3) {
                return None;
            }
        }
        if u1 - u0 < 1e-3 || reach < 1e-3 || !stock.encloses(axis.point_at(0.5 * (u0 + u1), 0.0, 0.0)) {
            return None;
        }
        let exit = |u: f64, phi: f64| stock.ray_solid_interval(axis.point_at(u, phi, 0.0), axis.radial(phi)).map_or(0.0, |iv| iv.1.max(0.0));
        // The cells round it at the stock's real reach (a bar's box has corners).
        let mid = 0.5 * (u0 + u1);
        let top = (0..720).map(|k| exit(mid, k as f64 * TAU / 720.0)).fold(0.0, f64::max);
        if top < 1e-3 {
            return None;
        }
        let cell = cell.max(((u1 - u0) * TAU * top / MAX_CELLS).sqrt());
        let nu = ((u1 - u0) / cell).ceil().max(2.0) as usize;
        let nphi = ((TAU * top / cell).ceil() as usize).max(64);
        let grid = RadialGrid { axis, u0, du: (u1 - u0) / nu as f64, nu, nphi };
        let mut rho = vec![0.0f32; nu * nphi];
        in_rows(&mut rho, nphi, |i0, rows| {
            for (k, r) in rows.iter_mut().enumerate() {
                *r = exit(grid.u_at(i0 + k / nphi), grid.phi_at(k % nphi)) as f32;
            }
        });
        let top = rho.iter().copied().fold(0.0f32, f32::max) as f64;
        Some(Self { grid, rho, top, bore })
    }

    /// Cuts the stretch `from`…`to` (progress by length) of `path`; the
    /// patches whose mesh changes are set in `touched`.
    pub fn carve(&mut self, path: &Toolpath, from: f64, to: f64, tool: RadialTool, touched: &mut [bool]) {
        let ball = matches!(tool.profile, RemovalProfile::BallNose);
        let r = tool.radius;
        // The shank over the flutes takes along what it passes (whether it
        // may is the collision check's business): no roof of material.
        let len = 2.0 * self.top + 1.0;
        let bodies = match (tool.profile.cone_shape(), tool.profile.torus_shape()) {
            (Some(c), _) => TurnedBody::cones(r, 0.0, c, len),
            (_, Some(t)) => vec![TurnedBody::torus(r, 0.0, t, len)],
            _ if matches!(tool.profile, RemovalProfile::Unsupported) => return,
            _ => vec![TurnedBody::cylinder(r, len)],
        };
        // Places along the path: a point's groove needs them close together,
        // a round tool's side only so that the ridges stay under 0.005 mm.
        let step = if tool.profile.cone_shape().is_some() {
            0.5 * self.grid.du
        } else {
            (8.0 * r * 0.005).sqrt().clamp(0.5 * self.grid.du, 0.5)
        };
        let places = self.places(path, from, to, step);
        if places.is_empty() {
            return;
        }
        let grid = self.grid.clone();
        let (nphi, dphi, top) = (grid.nphi, grid.dphi(), self.top);
        let (pu, pp) = grid.patches();
        let marks: std::sync::Mutex<&mut [bool]> = std::sync::Mutex::new(touched);
        // The threads below do not carry the flag of this one.
        let stop = crate::cam::cancel::token();
        let stopped = || stop.as_ref().is_some_and(|s| s.load(std::sync::atomic::Ordering::Relaxed));
        let cut = |i0: usize, rows: &mut [f32]| {
            let mut mine = vec![false; pu * pp];
            let n = rows.len() / nphi;
            for p in &places {
                if stopped() {
                    return;
                }
                // Nothing of the body lies within the stock beyond this
                // height over the tip: its reach there.
                let h = top - p.rho * turn(p.dir, p.phi).cos();
                if h <= 0.0 {
                    continue;
                }
                let reach = if ball {
                    if h >= r { r } else { (h * (2.0 * r - h)).sqrt() }
                } else {
                    bodies.iter().map(|b| b.radius_at(h)).fold(0.0, f64::max)
                };
                let a = ((p.u - reach - grid.u0) / grid.du - 0.5).ceil().max(i0 as f64);
                let b = ((p.u + reach - grid.u0) / grid.du - 0.5).floor().min((i0 + n) as f64 - 1.0);
                if a > b {
                    continue;
                }
                let off = turn(p.dir, p.phi);
                let side = (p.rho * off.sin()).abs();
                let half = if p.rho > 1e-6 { (reach + side).atan2(p.rho * off.cos().max(1e-6)) } else { 0.5 * PI };
                let j0 = ((p.dir - half) / dphi - 0.5).ceil() as i64;
                let j1 = (((p.dir + half) / dphi - 0.5).floor() as i64).min(j0 + nphi as i64 - 1);
                for j in j0..=j1 {
                    // Seen from the ray: x along the axis, y round it, z out.
                    let d = (j as f64 + 0.5) * dphi;
                    let (sa, ca) = (p.dir - d).sin_cos();
                    let (sp, cp) = (p.phi - d).sin_cos();
                    let axis = DVec3::new(0.0, sa, ca);
                    let tip = DVec3::new(0.0, p.rho * sp, p.rho * cp);
                    let j = j.rem_euclid(nphi as i64) as usize;
                    // Where the ray passes the plane of the tool's end.
                    let floor = if ca > 0.05 { tip.dot(axis) / ca } else { 0.0 };
                    for i in a as usize..=b as usize {
                        let cell = &mut rows[(i - i0) * nphi + j];
                        let now = *cell as f64;
                        if now <= floor {
                            continue;
                        }
                        let x = grid.u_at(i) - p.u;
                        let sphere = if ball {
                            // The sphere; over its middle the shank.
                            let c = tip + axis * r;
                            let q = r * r - x * x - c.y * c.y;
                            if q < 0.0 { continue }
                            Some((c.z - q.sqrt(), f64::INFINITY))
                        } else {
                            None
                        };
                        // Of several parts the lowest that cuts from above.
                        let of_bodies = bodies.iter().rev().filter(|_| !ball).filter_map(|b| b.interval(x, 0.0, tip, axis));
                        let cut = sphere.into_iter().chain(of_bodies).fold(now, |now, (z0, z1)| if z0 < now - 1e-6 && z1 > now - 1e-6 { z0 } else { now });
                        if cut < now {
                            let z0 = cut;
                            *cell = z0.max(0.0) as f32;
                            // The cells beside shade with this one.
                            for ii in [i.saturating_sub(1), (i + 1).min(grid.nu - 1)] {
                                for jj in [(j + nphi - 1) % nphi, (j + 1) % nphi] {
                                    mine[(ii / PATCH) * pp + jj / PATCH] = true;
                                }
                            }
                        }
                    }
                }
            }
            let mut all = marks.lock().unwrap_or_else(|e| e.into_inner());
            for (t, m) in all.iter_mut().zip(mine) {
                *t |= m;
            }
        };
        if places.len() < 400 {
            cut(0, &mut self.rho);
        } else {
            in_rows(&mut self.rho, nphi, cut);
        }
        crate::cam::cancel::check();
    }

    /// The tool's places on the feed moves of that stretch.
    fn places(&self, path: &Toolpath, from: f64, to: f64, step: f64) -> Vec<Place> {
        let total = path.total_length().max(1e-12);
        let (start, end) = (from.clamp(0.0, 1.0) * total, to.clamp(0.0, 1.0) * total);
        let axis = &self.grid.axis;
        let at = |k: usize| {
            let (u, phi, rho) = axis.cylindrical(path.points[k].position);
            let dir = path.tool_axis_at(k).map_or(phi, |a| a.dot(axis.e2).atan2(a.dot(axis.e1)));
            Place { u, phi, rho, dir }
        };
        let mut out = Vec::new();
        let mut walked = 0.0;
        for (k, w) in path.points.windows(2).enumerate() {
            let seg = (w[1].position - w[0].position).length();
            let (s0, s1) = (walked, walked + seg);
            walked = s1;
            if s1 < start || w[1].motion != MotionType::Feed {
                continue;
            }
            if s0 > end || start >= end {
                break;
            }
            let (a, b) = (at(k), at(k + 1));
            let (t0, t1) = if seg > 1e-12 { (((start - s0) / seg).clamp(0.0, 1.0), ((end - s0) / seg).clamp(0.0, 1.0)) } else { (0.0, 1.0) };
            // Axis, radius and angle run together (as the machine moves).
            let (dphi, ddir) = (turn(a.phi, b.phi), turn(a.dir, b.dir));
            let l = (b.u - a.u).hypot(b.rho - a.rho).hypot(ddir * a.rho.max(b.rho));
            let n = (l * (t1 - t0) / step).ceil().max(1.0) as usize;
            for m in 0..=n {
                let t = t0 + (t1 - t0) * m as f64 / n as f64;
                out.push(Place { u: a.u + t * (b.u - a.u), phi: a.phi + t * dphi, rho: a.rho + t * (b.rho - a.rho), dir: a.dir + t * ddir });
            }
        }
        out
    }

    /// Material as volume [mm³].
    #[cfg(test)]
    pub fn volume(&self) -> f64 {
        self.rho.iter().map(|r| 0.5 * ((*r as f64).powi(2) - self.bore * self.bore).max(0.0)).sum::<f64>() * self.grid.dphi() * self.grid.du
    }

    /// The mantle between `along.0` and `along.1` (along the axis) against
    /// `part`, for the figures of its surface.
    pub fn samples(&self, part: &RadialPart, along: (f64, f64)) -> Vec<crate::cam::surface_measure::Sample> {
        let g = &self.grid;
        let mut out = Vec::new();
        for i in (0..g.nu).filter(|i| (along.0..=along.1).contains(&g.u_at(*i))) {
            for j in 0..g.nphi {
                let k = i * g.nphi + j;
                let (want, level) = (part.rho[k] as f64, part.slope[k] as f64);
                if want <= 0.0 || level < crate::cam::surface_measure::STEEP_COS {
                    continue;
                }
                let at = g.axis.point + g.axis.dir * g.u_at(i) + g.axis.radial(g.phi_at(j)) * want;
                out.push(crate::cam::surface_measure::Sample { over: (self.material(k) - want) * level, area: want * g.dphi() * g.du / level, at });
            }
        }
        out
    }

    /// Comparison class of a cell: excess and gouge square to the part's
    /// surface, like [`crate::cam::rest_dexel_mesh::ray_classes`].
    fn class(&self, part: Option<&RadialPart>, k: usize, tol: f64) -> u8 {
        let Some(p) = part else { return class::UNKNOWN };
        let (rest, want) = (self.material(k), p.rho[k] as f64);
        let d = (rest - want) * if want > 0.0 { p.slope[k] as f64 } else { 1.0 };
        if d < -tol { class::GOUGE } else { excess_class(d.max(0.0), tol) }
    }

    /// Cut down into the bore of a tube: no material on that ray.
    fn open(&self, k: usize) -> bool {
        self.bore > 0.0 && self.rho[k] as f64 <= self.bore + 1e-6
    }

    /// Radius of the material on a ray (0: none).
    fn material(&self, k: usize) -> f64 {
        if self.open(k) { 0.0 } else { self.rho[k] as f64 }
    }

    /// Mesh of patch `n`; colours per vertex when compared with `part`.
    pub fn patch_mesh(&self, n: usize, id: MeshId, part: Option<&RadialPart>, tol: f64) -> (RenderMeshData, Option<Vec<[f32; 4]>>) {
        let g = &self.grid;
        let (_, pp) = g.patches();
        let (pi, pj) = (n / pp, n % pp);
        // Vertices on the cell centres, one row and column over to the next
        // patch; the first and last row run out to the stock's ends.
        let (i0, i1) = ((pi * PATCH) as i64 - (pi == 0) as i64, ((pi + 1) * PATCH).min(g.nu) as i64);
        let (j0, j1) = (pj * PATCH, ((pj + 1) * PATCH).min(g.nphi));
        let (rows, cols) = ((i1 - i0 + 1) as usize, j1 - j0 + 1);
        let row = |a: usize| (i0 + a as i64).clamp(0, g.nu as i64 - 1) as usize;
        let cell = |a: usize, b: usize| row(a) * g.nphi + (j0 + b) % g.nphi;
        let classes: Vec<u8> = (0..rows * cols).map(|v| self.class(part, cell(v / cols, v % cols), tol)).collect();
        let mut mesh = RenderMeshData { id, cad_body_id: BodyId(0), cad_face_id: None, vertices: Vec::new(), normals: Vec::new(), indices: Vec::new() };
        let mut colors: Vec<[f32; 4]> = Vec::new();
        let mut made = vec![u32::MAX; rows * cols];
        let mut vertex = |a: usize, b: usize| -> u32 {
            let v = a * cols + b;
            if made[v] == u32::MAX {
                made[v] = mesh.vertices.len() as u32;
                let (i, j) = (row(a), (j0 + b) % g.nphi);
                let u = g.u0 + ((i0 + a as i64) as f64 + 0.5).clamp(0.0, g.nu as f64) * g.du;
                let phi = g.phi_at(j);
                let rho = (self.rho[i * g.nphi + j] as f64).max(self.bore);
                let (im, ip) = (i.saturating_sub(1), (i + 1).min(g.nu - 1));
                let slope_u = (self.rho[ip * g.nphi + j] - self.rho[im * g.nphi + j]) as f64 / ((ip - im).max(1) as f64 * g.du);
                let (jm, jp) = ((j + g.nphi - 1) % g.nphi, (j + 1) % g.nphi);
                let slope_phi = (self.rho[i * g.nphi + jp] - self.rho[i * g.nphi + jm]) as f64 / (2.0 * g.dphi() * rho.max(0.1));
                let out = g.axis.radial(phi);
                let round = g.axis.dir.cross(out);
                mesh.vertices.push(g.axis.point_at(u, phi, rho));
                mesh.normals.push((out - g.axis.dir * slope_u - round * slope_phi).normalize_or_zero());
                if part.is_some() {
                    colors.push(class_color(classes[v]));
                }
            }
            made[v]
        };
        // Between rays that all end in a tube's bore there is nothing.
        let gap = |a: usize, b: usize| [(a, b), (a + 1, b), (a + 1, b + 1), (a, b + 1)].iter().all(|(a, b)| self.open(cell(*a, *b)));
        let mut indices = Vec::new();
        // Counter-clockwise from outside: round the axis first, then along it.
        let mut face = |a: usize, b: usize, h: usize, w: usize| {
            let q = [vertex(a, b), vertex(a + h, b), vertex(a + h, b + w), vertex(a, b + w)];
            indices.extend_from_slice(&[q[0], q[3], q[2], q[0], q[2], q[1]]);
        };
        for ta in (0..rows - 1).step_by(TILE) {
            for tb in (0..cols - 1).step_by(TILE) {
                let (h, w) = (TILE.min(rows - 1 - ta), TILE.min(cols - 1 - tb));
                let (r0, c0) = (self.rho[cell(ta, tb)], classes[ta * cols + tb]);
                let even = (0..=h).all(|a| (0..=w).all(|b| (self.rho[cell(ta + a, tb + b)] - r0).abs() <= EVEN_MM && classes[(ta + a) * cols + tb + b] == c0));
                if even && self.open(cell(ta, tb)) {
                    continue;
                }
                if even {
                    // Round it at most half a tile a face (stays round).
                    let half = w.div_ceil(2);
                    face(ta, tb, h, half);
                    if w > half {
                        face(ta, tb + half, h, w - half);
                    }
                } else {
                    for a in 0..h {
                        for b in 0..w {
                            if !gap(ta + a, tb + b) {
                                face(ta + a, tb + b, 1, 1);
                            }
                        }
                    }
                }
            }
        }
        mesh.indices = indices;
        if self.bore > 0.0 {
            // The wall from inside, open where the tool came through.
            let grey = class_color(excess_class(0.0, tol));
            let mut quad = |a: usize, b: usize, h: usize, w: usize| {
                let base = mesh.vertices.len() as u32;
                for (a, b) in [(a, b), (a + h, b), (a + h, b + w), (a, b + w)] {
                    let u = g.u0 + ((i0 + a as i64) as f64 + 0.5).clamp(0.0, g.nu as f64) * g.du;
                    let phi = g.phi_at((j0 + b) % g.nphi);
                    mesh.vertices.push(g.axis.point_at(u, phi, self.bore));
                    mesh.normals.push(-g.axis.radial(phi));
                    if part.is_some() {
                        colors.push(grey);
                    }
                }
                mesh.indices.extend_from_slice(&[base, base + 2, base + 3, base, base + 1, base + 2]);
            };
            for ta in (0..rows - 1).step_by(TILE) {
                for tb in (0..cols - 1).step_by(TILE) {
                    let (h, w) = (TILE.min(rows - 1 - ta), TILE.min(cols - 1 - tb));
                    if (0..=h).all(|a| (0..=w).all(|b| !self.open(cell(ta + a, tb + b)))) {
                        let half = w.div_ceil(2);
                        quad(ta, tb, h, half);
                        if w > half {
                            quad(ta, tb + half, h, w - half);
                        }
                    } else {
                        for (a, b) in (0..h).flat_map(|a| (0..w).map(move |b| (ta + a, tb + b))).filter(|(a, b)| !gap(*a, *b)) {
                            quad(a, b, 1, 1);
                        }
                    }
                }
            }
        }
        (mesh, part.map(|_| colors))
    }

    /// The two end faces.
    pub fn caps_mesh(&self, id: MeshId, part: Option<&RadialPart>, tol: f64) -> (RenderMeshData, Option<Vec<[f32; 4]>>) {
        let g = &self.grid;
        let mut mesh = RenderMeshData { id, cad_body_id: BodyId(0), cad_face_id: None, vertices: Vec::new(), normals: Vec::new(), indices: Vec::new() };
        let mut colors = Vec::new();
        for (i, u, n) in [(0, g.u0, -g.axis.dir), (g.nu - 1, g.u0 + g.nu as f64 * g.du, g.axis.dir)] {
            let over = part.map_or(0.0, |p| if i == 0 { p.span.0 - u } else { u - p.span.1 });
            let col = class_color(excess_class(over.max(0.0), tol));
            let base = mesh.vertices.len() as u32;
            if self.bore > 0.0 {
                // A tube: the ring between its bore and its outside.
                for j in 0..g.nphi {
                    let phi = g.phi_at(j);
                    for r in [self.bore, (self.rho[i * g.nphi + j] as f64).max(self.bore)] {
                        mesh.vertices.push(g.axis.point_at(u, phi, r));
                    }
                }
                let n2 = 2 * g.nphi as u32;
                for (j, k) in (0..g.nphi).map(|j| (j, (j + 1) % g.nphi)) {
                    if self.open(i * g.nphi + j) && self.open(i * g.nphi + k) {
                        continue;
                    }
                    let (a, b) = (base + 2 * j as u32, base + (2 * j as u32 + 2) % n2);
                    let q = [a, a + 1, b + 1, b];
                    mesh.indices.extend_from_slice(&if i == 0 { [q[0], q[2], q[1], q[0], q[3], q[2]] } else { [q[0], q[1], q[2], q[0], q[2], q[3]] });
                }
                mesh.normals.resize(mesh.vertices.len(), n);
                colors.resize(mesh.vertices.len(), col);
                continue;
            }
            mesh.vertices.push(g.axis.point_at(u, 0.0, 0.0));
            for j in 0..g.nphi {
                mesh.vertices.push(g.axis.point_at(u, g.phi_at(j), self.rho[i * g.nphi + j] as f64));
            }
            for j in 0..g.nphi as u32 {
                let (a, b) = (base + 1 + j, base + 1 + (j + 1) % g.nphi as u32);
                mesh.indices.extend_from_slice(&if i == 0 { [base, b, a] } else { [base, a, b] });
            }
            mesh.normals.resize(mesh.vertices.len(), n);
            colors.resize(mesh.vertices.len(), col);
        }
        (mesh, part.map(|_| colors))
    }
}

impl RadialPart {
    /// The outermost surface of `tris` (world) on the rays of `grid`.
    pub fn from_triangles(tris: &[[DVec3; 3]], grid: &RadialGrid) -> Self {
        let axis = &grid.axis;
        // In the axis' frame: along it and the two directions square to it.
        let own = |p: DVec3| {
            let d = p - axis.point;
            DVec3::new(d.dot(axis.dir), d.dot(axis.e1), d.dot(axis.e2))
        };
        let span = tris.iter().flatten().map(|p| own(*p).x).fold((f64::INFINITY, f64::NEG_INFINITY), |a, u| (a.0.min(u), a.1.max(u)));
        // A shift off the grid: no ray exactly through edges and corners.
        let (ju, jp) = (grid.du * 1.234_567e-5, grid.dphi() * 2.345_678e-5);
        let mut both = vec![(0.0f32, 1.0f32); grid.nu * grid.nphi];
        in_rows(&mut both, grid.nphi, |i0, rows| {
            let n = rows.len() / grid.nphi;
            for t in tris {
                let [a, b, c] = t.map(own);
                let first = ((a.x.min(b.x).min(c.x) - grid.u0 - ju) / grid.du - 0.5).ceil().max(i0 as f64);
                let last = ((a.x.max(b.x).max(c.x) - grid.u0 - ju) / grid.du - 0.5).floor().min((i0 + n) as f64 - 1.0);
                if first > last {
                    continue;
                }
                let normal = (b - a).cross(c - a);
                let area = normal.length();
                if area < 1e-14 {
                    continue;
                }
                let normal = normal / area;
                // The angles it spans (all, when it reaches round the axis).
                let ang = [a, b, c].map(|p| p.z.atan2(p.y));
                let (d1, d2) = (turn(ang[0], ang[1]), turn(ang[0], ang[2]));
                let (lo, hi) = (d1.min(d2).min(0.0), d1.max(d2).max(0.0));
                let near = [a, b, c].iter().any(|p| p.y.hypot(p.z) < 1e-6);
                let (lo, hi) = if near || hi - lo > 0.9 * PI { (-PI, PI) } else { (lo, hi) };
                let j0 = ((ang[0] + lo - jp) / grid.dphi() - 0.5).ceil() as i64;
                let j1 = (((ang[0] + hi - jp) / grid.dphi() - 0.5).floor() as i64).min(j0 + grid.nphi as i64 - 1);
                for j in j0..=j1 {
                    let phi = (j as f64 + 0.5) * grid.dphi() + jp;
                    let dir = DVec3::new(0.0, phi.cos(), phi.sin());
                    let q = dir.dot(normal);
                    if q.abs() < 1e-9 {
                        continue;
                    }
                    let j = j.rem_euclid(grid.nphi as i64) as usize;
                    for i in first as usize..=last as usize {
                        let o = DVec3::new(grid.u_at(i) + ju, 0.0, 0.0);
                        let rho = (a - o).dot(normal) / q;
                        let cell = &mut rows[(i - i0) * grid.nphi + j];
                        if rho <= cell.0 as f64 {
                            continue;
                        }
                        let p = o + dir * rho;
                        let s = [(a, b), (b, c), (c, a)].map(|(x, y)| (y - x).cross(p - x).dot(normal));
                        if s.iter().all(|v| *v >= -1e-12) || s.iter().all(|v| *v <= 1e-12) {
                            *cell = (rho as f32, q.abs() as f32);
                        }
                    }
                }
            }
        });
        let (rho, slope) = both.into_iter().unzip();
        Self { rho, slope, span }
    }
}

/// `f(first row, rows)` over bands of whole rows of `cells`, on all but two
/// of the machine's threads.
fn in_rows<T: Send>(cells: &mut [T], width: usize, f: impl Fn(usize, &mut [T]) + Sync) {
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get().saturating_sub(2)).clamp(1, 14);
    // More bands than threads: the cut is seldom spread evenly.
    let rows = (cells.len() / width).div_ceil(threads * 4).max(1);
    let bands = std::sync::Mutex::new(cells.chunks_mut(rows * width).enumerate());
    std::thread::scope(|s| {
        for _ in 0..threads {
            s.spawn(|| {
                loop {
                    let next = bands.lock().unwrap_or_else(|e| e.into_inner()).next();
                    let Some((k, band)) = next else { break };
                    f(k * rows, band);
                }
            });
        }
    });
}

/// All patches meshed, in parallel.
pub fn mesh_patches(rest: &RadialRest, which: &[(usize, MeshId)], part: Option<&RadialPart>, tol: f64) -> Vec<(RenderMeshData, Option<Vec<[f32; 4]>>)> {
    let mut out: Vec<Option<(RenderMeshData, Option<Vec<[f32; 4]>>)>> = vec![None; which.len()];
    if which.len() < 6 {
        return which.iter().map(|(n, id)| rest.patch_mesh(*n, *id, part, tol)).collect();
    }
    in_rows(&mut out, 1, |i0, band| {
        for (k, o) in band.iter_mut().enumerate() {
            let (n, id) = which[i0 + k];
            *o = Some(rest.patch_mesh(n, id, part, tol));
        }
    });
    out.into_iter().flatten().collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::stock::StockShape;
    use crate::cam::toolpath::ToolpathPoint;
    use crate::scene::object_id::ToolpathId;
    use crate::geometry::bounding_box::Aabb;

    const R: f64 = 20.0;

    fn axis() -> WrapAxis {
        WrapAxis::new(DVec3::new(0.0, 5.0, 50.0), DVec3::X, DVec3::Z).unwrap()
    }

    fn bar() -> StockBox {
        let c = DVec3::new(20.0, 5.0, 50.0);
        let h = DVec3::new(20.0, R, R);
        StockBox { aabb: Aabb { min: c - h, max: c + h }, margin: 0.0, bottom_flush: false, shape: StockShape::Cylinder { center: c, radius: R, half_len: 20.0, axis: DVec3::X, bore: 0.0 } }
    }

    /// A path over (u, φ, ρ), the tool radial; its first move is a rapid.
    fn path(at: &[(f64, f64, f64)]) -> Toolpath {
        let a = axis();
        let points = at
            .iter()
            .enumerate()
            .map(|(k, (u, phi, rho))| {
                let mut p = ToolpathPoint::xyz(a.point_at(*u, *phi, *rho), if k == 0 { MotionType::Rapid } else { MotionType::Feed });
                p.rotary_deg = Some(a.angle_for(*phi));
                p
            })
            .collect();
        let mut t = Toolpath::new(ToolpathId(1), "t", points);
        t.rotary = Some(a);
        t
    }

    fn round(u: f64, rho: f64, from: f64, to: f64) -> Vec<(f64, f64, f64)> {
        (0..=200).map(|k| (u, from + (to - from) * k as f64 / 200.0, rho)).collect()
    }

    const V90: RadialTool = RadialTool { radius: 2.0, profile: RemovalProfile::Cone { half_angle_mdeg: 45_000, tip_radius_um: 0 } };

    fn cut(p: &Toolpath, tool: RadialTool) -> RadialRest {
        let mut r = RadialRest::from_stock(&bar(), axis(), CELL_FINE_MM).unwrap();
        let mut touched = vec![false; r.grid.patch_count()];
        r.carve(p, 0.0, 1.0, tool, &mut touched);
        r
    }

    /// A 90° point 1 mm deep: a groove 1 mm deep and 2 mm wide, all along —
    /// on top of the bar as on its side and below.
    #[test]
    fn a_v_groove_round_a_bar_has_its_depth_and_width_everywhere() {
        let r = cut(&path(&round(20.0, R - 1.0, -PI, PI)), V90);
        let g = &r.grid;
        for j in 0..g.nphi {
            for i in 0..g.nu {
                let want = (R - 1.0 + (g.u_at(i) - 20.0).abs()).min(R);
                let have = r.rho[i * g.nphi + j] as f64;
                assert!((have - want).abs() < 0.03, "u {} φ {}: {have} instead of {want}", g.u_at(i), g.phi_at(j));
            }
        }
    }

    /// Along the bar the groove's sides stand at 45° to the ray.
    #[test]
    fn grooves_along_the_bar_and_other_tools_cut_their_shape() {
        let v = cut(&path(&[(5.0, 1.0, R - 1.0), (35.0, 1.0, R - 1.0)]), V90);
        let flat = cut(&path(&[(5.0, 1.0, R - 1.0), (35.0, 1.0, R - 1.0)]), RadialTool { radius: 3.0, profile: RemovalProfile::FlatEnd });
        let ball = cut(&path(&[(5.0, 1.0, R - 1.0), (35.0, 1.0, R - 1.0)]), RadialTool { radius: 3.0, profile: RemovalProfile::BallNose });
        let g = &v.grid;
        let i = ((20.0 - g.u0) / g.du) as usize;
        for j in 0..g.nphi {
            let d = turn(1.0, g.phi_at(j));
            let at = |r: &RadialRest| {
                let rho = r.rho[i * g.nphi + j] as f64;
                (rho, rho * d.sin(), rho * d.cos() - (R - 1.0))
            };
            let (rho, y, z) = at(&v);
            assert!(rho > R - 1e-3 || (z - y.abs()).abs() < 0.03, "V at {d}: y {y} z {z}");
            let (rho, y, z) = at(&flat);
            assert!(rho > R - 1e-3 || z.abs() < 1e-3 || (y.abs() - 3.0).abs() < 1e-3, "flat at {d}: y {y} z {z}");
            assert!(y.abs() > 3.0 - 1e-3 || d.abs() > 1.5 || z < 1e-3, "flat left {z} at y {y}");
            let (rho, y, z) = at(&ball);
            assert!(rho > R - 1e-3 || (y.hypot(z - 3.0) - 3.0).abs() < 0.01, "ball at {d}: y {y} z {z}");
        }
        assert!(v.volume() < PI * R * R * 40.0 - 25.0);
    }

    /// Cut in many small stretches as while playing: the same material, and
    /// only the patches at the tool are touched.
    #[test]
    fn cutting_in_stretches_equals_the_whole_path() {
        let p = path(&round(20.0, R - 1.0, 0.0, 2.0));
        let whole = cut(&p, V90);
        let mut r = RadialRest::from_stock(&bar(), axis(), CELL_FINE_MM).unwrap();
        let n = r.grid.patch_count();
        let mut most = 0;
        for k in 0..50 {
            let mut touched = vec![false; n];
            let before = r.clone();
            r.carve(&p, k as f64 / 50.0, (k + 1) as f64 / 50.0, V90, &mut touched);
            most = most.max(touched.iter().filter(|t| **t).count());
            // A patch not marked has the mesh it had.
            for m in (0..n).filter(|m| !touched[*m]) {
                let (a, b) = (before.patch_mesh(m, MeshId(1), None, 0.05).0, r.patch_mesh(m, MeshId(1), None, 0.05).0);
                assert!(a.vertices == b.vertices && a.normals == b.normals, "patch {m} changed unmarked");
            }
        }
        assert!(most <= 6 && most > 0, "{most} of {n} patches touched");
        let worst = r.rho.iter().zip(&whole.rho).map(|(a, b)| (a - b).abs()).fold(0.0f32, f32::max);
        assert!(worst < 0.03, "{worst}");
    }

    /// The mesh is closed, looks outward and holds the material's volume.
    #[test]
    fn the_patches_and_ends_make_a_closed_body() {
        let r = cut(&path(&round(20.0, R - 1.0, 0.0, 2.0)), V90);
        let ids: Vec<_> = (0..r.grid.patch_count()).map(|n| (n, MeshId(n as u64 + 1))).collect();
        let mut meshes = mesh_patches(&r, &ids, None, 0.05);
        assert_eq!(meshes.len(), ids.len());
        meshes.push(r.caps_mesh(MeshId(0), None, 0.05));
        let mut volume = 0.0;
        for (m, _) in &meshes {
            for t in m.indices.chunks_exact(3) {
                let [a, b, c] = [t[0], t[1], t[2]].map(|i| m.vertices[i as usize] - axis().point);
                volume += a.dot(b.cross(c)) / 6.0;
                let n = (b - a).cross(c - a);
                // Outward: away from the axis, the ends along it.
                let (_, phi, _) = axis().cylindrical(axis().point + (a + b + c) / 3.0);
                let out = if m.id == MeshId(0) { m.normals[t[0] as usize] } else { axis().radial(phi) };
                assert!(n.dot(out) >= -1e-9, "face looks inward");
            }
        }
        assert!((volume - r.volume()).abs() < 0.001 * r.volume(), "{volume} · {}", r.volume());
    }

    /// Compared with a bar of radius 19: untouched it is excess, turned to
    /// 19 done, cut to 18.8 a gouge — all round alike.
    #[test]
    fn the_colours_compare_square_to_the_axis() {
        let a = axis();
        let mut tris = Vec::new();
        let n = 720;
        for k in 0..n {
            let (p, q) = (k as f64 * TAU / n as f64, (k + 1) as f64 * TAU / n as f64);
            let (a0, b0, a1, b1) = (a.point_at(0.0, p, 19.0), a.point_at(0.0, q, 19.0), a.point_at(40.0, p, 19.0), a.point_at(40.0, q, 19.0));
            tris.extend([[a0, b0, b1], [a0, b1, a1], [a.point_at(0.0, 0.0, 0.0), a0, b0], [a.point_at(40.0, 0.0, 0.0), a1, b1]]);
        }
        let flat = RadialTool { radius: 3.0, profile: RemovalProfile::FlatEnd };
        for (rho, want) in [(R, None), (19.0, Some(class::DONE)), (18.8, Some(class::GOUGE))] {
            let r = cut(&path(&round(20.0, rho, -PI, PI)), flat);
            let part = RadialPart::from_triangles(&tris, &r.grid);
            assert!(part.rho.iter().all(|r| (*r - 19.0).abs() < 0.001), "part radius");
            let i = ((20.0 - r.grid.u0) / r.grid.du) as usize;
            for j in 0..r.grid.nphi {
                let c = r.class(Some(&part), i * r.grid.nphi + j, 0.05);
                assert!(want.map_or(c != class::DONE && c != class::GOUGE, |w| c == w), "ρ {rho} φ {}: class {c}", r.grid.phi_at(j));
            }
            // The same in figures, over the 4 mm the flat end was sure to cut.
            let f = crate::cam::surface_measure::SurfaceFigures::of(r.samples(&part, (18.0, 22.0)), 0.0).unwrap();
            let over = rho - 19.0;
            assert!((f.max - over.max(0.0)).abs() < 0.01 && (f.deepest - (-over).max(0.0)).abs() < 0.01, "ρ {rho}: {f:?}");
            assert!((f.area - TAU * 19.0 * 4.0).abs() < TAU * 19.0 * 0.25, "{f:?}");
        }
    }

    /// Paths of a fixed setup stay with the vertical rays, and so does a
    /// stock beside the axis.
    #[test]
    fn only_radial_paths_and_a_stock_on_the_axis() {
        let mut p = path(&[(5.0, 1.0, 19.0), (35.0, 1.0, 19.0)]);
        assert!(axis_of(&p).is_some());
        p.points[1].rotary_deg = None;
        assert!(axis_of(&p).is_none());
        let mut s = bar();
        s.shape = StockShape::Aabb;
        assert!(RadialRest::from_stock(&s, axis(), 0.2).is_some());
        s.aabb.min.z += 40.0;
        s.aabb.max.z += 40.0;
        assert!(RadialRest::from_stock(&s, axis(), 0.2).is_none());
    }

    /// A tube: a groove deeper than its wall opens it, there is no material
    /// in its bore, and the wall is closed inside and at its ends.
    #[test]
    fn a_tube_is_hollow_and_a_deep_groove_opens_it() {
        let tube = bar().with_bore(15.0);
        let mut r = RadialRest::from_stock(&tube, axis(), CELL_COARSE_MM).unwrap();
        assert!((r.volume() / tube.volume() - 1.0).abs() < 1e-3);
        // The meshes: nothing in the bore, every face turned away from the
        // wall; how many faces look into the bore.
        let inside = |r: &RadialRest| {
            let mut n = 0.0;
            for m in (0..r.grid.patch_count()).map(|k| r.patch_mesh(k, MeshId(1), None, 0.1).0).chain([r.caps_mesh(MeshId(1), None, 0.1).0]) {
                assert_eq!(m.vertices.len(), m.normals.len());
                for t in m.indices.chunks_exact(3) {
                    let q = [t[0], t[1], t[2]].map(|i| m.vertices[i as usize]);
                    assert!(q.iter().all(|v| axis().cylindrical(*v).2 > 15.0 - 1e-3), "material in the bore: {q:?}");
                    let normal = (q[1] - q[0]).cross(q[2] - q[0]);
                    let seen = m.normals[t[0] as usize];
                    assert!(normal.length() < 1e-9 || normal.dot(seen) > -1e-3 * normal.length(), "{q:?}");
                    let phi = axis().cylindrical(q[0]).1;
                    if seen.dot(axis().radial(phi)) < -0.99 {
                        n += 0.5 * normal.length();
                    }
                }
            }
            n
        };
        let whole = inside(&r);
        assert!((whole / (TAU * 15.0 * 40.0) - 1.0).abs() < 0.01, "{whole}");
        let mut touched = vec![false; r.grid.patch_count()];
        let flat = RadialTool { radius: 2.0, profile: RemovalProfile::FlatEnd };
        r.carve(&path(&round(20.0, 14.0, 0.0, 1.0)), 0.0, 1.0, flat, &mut touched);
        // A slot one radian long and the tool's 4 mm wide, its ends round.
        let gone = whole - inside(&r);
        assert!(gone > 0.7 * 4.0 * 15.0 && gone < 1.2 * (4.0 * 15.0 + 13.0), "{gone}");
        // Not about the tube's own axis: not shown that way.
        assert!(RadialRest::from_stock(&tube.clone().translated(DVec3::Y), axis(), CELL_COARSE_MM).is_none());
    }
}

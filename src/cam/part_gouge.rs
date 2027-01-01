//! M47 — part gouge check before a toolpath is released. What it is
//! responsible for beside the other checks: `docs/PRUEFVERTRAG.md`.
//!
//! The finished part (its calculation mesh, [`crate::cad::calc_mesh`], never
//! the display's) is sampled once per plan along vertical rays (≈ 0.5 mm
//! grid). Every motion of a candidate toolpath sweeps the tool's cutting body;
//! where that swept body overlaps part material the path would cut into the
//! finished part and is refused.
//!
//! Tolerances: the swept body is checked with the radius reduced by
//! [`PART_LATERAL_TOL_MM`] (chord error of the part's mesh — round walls
//! are meshed slightly inside the true circle, the tool runs on the true
//! circle) and the tip raised by [`PART_AXIAL_TOL_MM`]. Lateral gouges below
//! the lateral tolerance are not seen.
//!
//! Details narrower than the grid (ribs, pins, tips between the rays) are
//! found on their own ([`crate::cam::part_details`]); not on reliefs.
//!
//! Unknown is not free: every body of the imported part counts, a part whose
//! mesh is missing or not closed cannot be checked ([`PartGougeChecker::of_parts`]
//! says why), and where a ray gives no answer the part is taken as full over
//! its whole height.
//!
//! Flat tool, vertical axis: exact analytic sweep per segment. Profiled ends
//! (cone, bull nose, ball) and tilted axes: stamps every ≤ 0.5 mm along the
//! segment.

use crate::cam::heightfield::RemovalProfile;
use crate::cam::part_details::{DetailRay, RayBlock};
use crate::cam::rest_dexel::{Column, cylinder_interval, flat_sweep_interval, stadium_row_x};
use crate::cam::toolpath::Toolpath;
use crate::cad::calc_mesh::CalcMesh;
use crate::cad::geometry::CadDocument;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object::{ObjectKind, SceneObject};
use crate::scene::scene::Scene;
use glam::DVec3;

pub use crate::geometry::tolerances::{PART_AXIAL_TOL_MM, PART_LATERAL_TOL_MM, PART_RAY_SPACING_MM};

/// Most rays per axis; what lies beyond them is unknown.
const MAX_RAYS_PER_AXIS: usize = 4000;
/// Share of open edges up to which a mesh counts as closed but for single
/// gaps (as [`crate::geometry::spatial_query::triangle_mesh_usable_as_solid`]).
const MAX_OPEN_EDGE_SHARE: f64 = 0.02;

/// What the check found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GougeKind {
    /// The tool cuts into the part.
    Cut,
    /// The tool passes where the part is unknown (mesh not closed there).
    Unknown,
    /// The check cannot be made (no tool axis, no flute, a point without
    /// numbers).
    NoCheck,
}

/// Deepest place where a toolpath cuts into the part.
#[derive(Debug, Clone, PartialEq)]
pub struct GougeHit {
    pub kind: GougeKind,
    /// Ray position (world XY) and the top of the overlap (world Z).
    pub at: DVec3,
    /// Overlap length along the ray [mm], of the tool itself (the check's
    /// tolerances only decide whether it counts).
    pub depth: f64,
    /// Index of the motion segment (end point index − 1).
    pub segment: usize,
}

impl GougeHit {
    pub fn message_de(&self) -> String {
        match self.kind {
            GougeKind::Cut => {}
            GougeKind::Unknown => {
                return t!(
                    "gouge.unknown",
                    x = format!("{:.1}", self.at.x),
                    y = format!("{:.1}", self.at.y),
                    z = format!("{:.1}", self.at.z),
                    seg = self.segment
                );
            }
            GougeKind::NoCheck => return t!("gouge.no_check", seg = self.segment),
        }
        t!(
            "gouge.part",
            depth = format!("{:.2}", self.depth),
            x = format!("{:.1}", self.at.x),
            y = format!("{:.1}", self.at.y),
            z = format!("{:.1}", self.at.z),
            seg = self.segment
        )
    }
}

/// The deeper of two hits (the earlier one when equal); a cut into the known
/// part before an unknown place.
fn deeper(a: Option<GougeHit>, b: Option<GougeHit>) -> Option<GougeHit> {
    match (a, b) {
        (Some(a), Some(b)) if (a.kind == GougeKind::Cut) != (b.kind == GougeKind::Cut) => {
            Some(if a.kind == GougeKind::Cut { a } else { b })
        }
        (Some(a), Some(b)) => Some(if b.depth > a.depth + 1e-9 { b } else { a }),
        (a, b) => a.or(b),
    }
}

/// A tool body of revolution with a profiled end (cone of a chamfer mill,
/// corner of a bull nose, ball): height of its surface above the tip at radial
/// distance `d`, and its radius at height `h`.
trait RevolvedBody {
    fn surface_h(&self, d: f64) -> f64;
    fn radius_at(&self, h: f64) -> f64;
    /// The end up to the height `t_full` as cylinders `(t0, t1, radius)` for a
    /// tilted axis: at most 40, each with the radius of its upper end.
    fn slices(&self, t_full: f64) -> Vec<(f64, f64, f64)> {
        let n = ((t_full / 0.1).ceil() as usize).clamp(1, 40);
        let step = t_full / n as f64;
        (0..n)
            .map(|k| {
                let t1 = (k + 1) as f64 * step;
                (k as f64 * step, t1, self.radius_at(t1))
            })
            .collect()
    }
}

impl RevolvedBody for crate::cam::heightfield::ConeShape {
    fn surface_h(&self, d: f64) -> f64 {
        self.height_at(d)
    }
    fn radius_at(&self, h: f64) -> f64 {
        crate::cam::heightfield::ConeShape::radius_at(self, h, f64::INFINITY)
    }
    /// A centre drill: the pilot and its long cone in finer slices.
    fn slices(&self, t_full: f64) -> Vec<(f64, f64, f64)> {
        let most = if self.pilot.is_some() { 120 } else { 40 };
        let n = ((t_full / 0.1).ceil() as usize).clamp(1, most);
        let step = t_full / n as f64;
        (0..n).map(|k| (k as f64 * step, (k + 1) as f64 * step, self.radius_at((k + 1) as f64 * step, f64::INFINITY))).collect()
    }
}

/// Bull nose corner of a tool of radius `radius`.
struct TorusBody {
    t: crate::cam::heightfield::TorusShape,
    radius: f64,
}

impl RevolvedBody for TorusBody {
    fn surface_h(&self, d: f64) -> f64 {
        self.t.height_at(d, self.radius)
    }
    fn radius_at(&self, h: f64) -> f64 {
        self.t.radius_at(h, self.radius)
    }
}

/// Ball of radius `radius`.
struct BallBody {
    radius: f64,
}

impl RevolvedBody for BallBody {
    fn surface_h(&self, d: f64) -> f64 {
        self.radius - (self.radius * self.radius - d * d).max(0.0).sqrt()
    }
    fn radius_at(&self, h: f64) -> f64 {
        let u = (self.radius - h).clamp(0.0, self.radius);
        (self.radius * self.radius - u * u).max(0.0).sqrt()
    }
    /// Equal steps along the arc (≤ 0.2 mm), each with the radius at its
    /// middle: within 0.05 mm of the ball. Slices of equal height would be a
    /// flat disk at the tip, up to 0.2 mm below the ball.
    fn slices(&self, t_full: f64) -> Vec<(f64, f64, f64)> {
        let end = (1.0 - t_full / self.radius).clamp(0.0, 1.0).acos();
        let n = ((end * self.radius / 0.2).ceil() as usize).clamp(4, 120);
        let h = |w: f64| self.radius * (1.0 - w.cos());
        (0..n)
            .map(|k| {
                let w = |k: f64| end * k / n as f64;
                (h(w(k as f64)), h(w((k + 1) as f64)), self.radius * w(k as f64 + 0.5).sin())
            })
            .collect()
    }
}

/// Part material along vertical rays over a world XY window.
#[derive(Debug, Clone)]
pub struct PartGougeChecker {
    x0: f64,
    y0: f64,
    d: f64,
    nx: usize,
    ny: usize,
    /// `None` = unknown (mesh not closed along that ray).
    rays: Vec<Option<Column>>,
    /// Rays the window asks for; those from `nx`, `ny` on were not cast.
    full: (usize, usize),
    /// Box of the part: an unknown ray is full over its height.
    part: Aabb,
    /// Material between the rays that none of them knows, by rows of `d`
    /// from `y0` up, sorted by x within a row.
    details: Vec<DetailRay>,
    /// First detail of every row, and the end.
    rows: Vec<usize>,
}

/// The box round `points`; `None` without points.
fn box_of(points: impl Iterator<Item = DVec3>) -> Option<Aabb> {
    points.fold(None, |b: Option<Aabb>, p| {
        Some(match b {
            None => Aabb { min: p, max: p },
            Some(b) => Aabb { min: b.min.min(p), max: b.max.max(p) },
        })
    })
}

/// Does a scene object of this kind belong to the machined part (with a body
/// or a mesh of its own)? An imported body is left out only by its role
/// ([`crate::scene::object::BodyRole`]).
fn part_kind(kind: ObjectKind) -> bool {
    match kind {
        ObjectKind::Assembly
        | ObjectKind::Part
        | ObjectKind::Solid
        | ObjectKind::Workpiece
        | ObjectKind::FinishedPart
        | ObjectKind::Other => true,
        ObjectKind::Stock
        | ObjectKind::CuttingTool
        | ObjectKind::ToolHolder
        | ObjectKind::Toolpath
        | ObjectKind::Fixture
        | ObjectKind::MachineTable
        | ObjectKind::MachineComponent
        | ObjectKind::Jig
        | ObjectKind::RemainingStock
        | ObjectKind::MachiningResult => false,
    }
}

/// The scene's part objects that carry a body or a mesh.
pub fn part_objects(scene: &Scene) -> impl Iterator<Item = &SceneObject> {
    scene
        .objects
        .iter()
        .filter(|o| part_kind(o.kind) && o.is_part() && (o.cad_body_id.is_some() || (o.mesh_id.is_some() && o.kind != ObjectKind::Other)))
}

/// The mesh the part object `o` is checked by: a relief's own, else the
/// calculation mesh of its B-Rep. Only an object no document knows is
/// checked by its scene mesh: it has no other shape. `None`: it cannot be
/// checked (also when the scene has no mesh of it).
pub(crate) fn part_mesh(scene: &Scene, doc: Option<&CadDocument>, o: &SceneObject) -> Option<std::sync::Arc<CalcMesh>> {
    let shown = o.mesh_id.and_then(|id| scene.render_meshes.get(&id)).filter(|m| m.indices.len() >= 3)?;
    let body = doc.and_then(|d| d.bodies.iter().find(|b| Some(b.id) == o.cad_body_id));
    let mesh = match body {
        Some(b) => match &b.relief {
            Some(r) => std::sync::Arc::new(CalcMesh::of_relief(r)),
            None => b.occt_shape.calc_mesh().ok()?.material(),
        },
        None => std::sync::Arc::new(CalcMesh { vertices: shown.vertices.clone(), indices: shown.indices.clone(), faces: Vec::new(), sheets: Vec::new() }),
    };
    (mesh.indices.len() >= 3).then_some(mesh)
}

/// Gaps of a mesh: the open edges (met by an odd number of triangles),
/// grouped where they touch, as their points; and how many edges there are.
pub(crate) fn open_edges(m: &CalcMesh) -> (Vec<Vec<DVec3>>, usize, usize) {
    use std::collections::HashMap;
    type Key = [i64; 3];
    // Points within a micrometre are one; a second grid for those that fall
    // on either side of a cell's border.
    let on = |shift: f64| {
        let key = |i: u32| {
            let p = m.vertices[i as usize];
            [p.x, p.y, p.z].map(|v| (v * 1000.0 + shift).round() as i64)
        };
        let mut edges: HashMap<(Key, Key), (u32, u32, u32)> = HashMap::with_capacity(m.indices.len() / 2);
        for t in m.indices.chunks_exact(3) {
            let k = [key(t[0]), key(t[1]), key(t[2])];
            if k[0] == k[1] || k[1] == k[2] || k[0] == k[2] {
                continue;
            }
            for (i, j) in [(0, 1), (1, 2), (2, 0)] {
                let id = if k[i] < k[j] { (k[i], k[j]) } else { (k[j], k[i]) };
                edges.entry(id).or_insert((0, t[i], t[j])).0 += 1;
            }
        }
        let all = edges.len();
        let open: Vec<_> = edges.into_iter().filter(|(_, (n, ..))| n % 2 == 1).map(|(k, (_, a, b))| (k, a, b)).collect();
        (open, all)
    };
    let (mut open, mut all) = on(0.0);
    if !open.is_empty() {
        let (o, a) = on(0.5);
        if o.len() < open.len() {
            (open, all) = (o, a);
        }
    }
    let n = open.len();
    let mut groups: Vec<Vec<DVec3>> = Vec::new();
    let mut at: HashMap<Key, Vec<usize>> = HashMap::new();
    for (i, ((a, b), ..)) in open.iter().enumerate() {
        at.entry(*a).or_default().push(i);
        at.entry(*b).or_default().push(i);
    }
    let mut seen = vec![false; n];
    for s in 0..n {
        if seen[s] {
            continue;
        }
        seen[s] = true;
        let (mut stack, mut pts) = (vec![s], Vec::new());
        while let Some(i) = stack.pop() {
            let ((ka, kb), a, b) = &open[i];
            pts.extend([m.vertices[*a as usize], m.vertices[*b as usize]]);
            for k in [ka, kb] {
                for &j in &at[k] {
                    if !seen[j] {
                        seen[j] = true;
                        stack.push(j);
                    }
                }
            }
        }
        groups.push(pts);
    }
    (groups, n, all)
}

/// Material of both columns.
fn union(a: &Column, b: &Column) -> Column {
    let mut all: Column = a.iter().chain(b.iter()).copied().collect();
    all.sort_by(|p, q| p[0].total_cmp(&q[0]));
    let mut out = Column::with_capacity(all.len());
    for iv in all {
        match out.last_mut() {
            Some(l) if iv[0] <= l[1] => l[1] = l[1].max(iv[1]),
            _ => out.push(iv),
        }
    }
    out
}

impl PartGougeChecker {
    /// From closed part triangles (world) over `window` (XY used).
    pub fn from_triangles(tris: &[[DVec3; 3]], window: &Aabb, spacing: f64) -> Option<Self> {
        if tris.is_empty() {
            return None;
        }
        let d = spacing.max(0.05);
        let size = window.size();
        let full = (((size.x / d).ceil() as usize).max(1), ((size.y / d).ceil() as usize).max(1));
        let (nx, ny) = (full.0.min(MAX_RAYS_PER_AXIS), full.1.min(MAX_RAYS_PER_AXIS));
        let rays = crate::cam::rest_dexel_mesh::cast_vertical_rays(
            window.min.x,
            window.min.y,
            d,
            d,
            nx,
            ny,
            tris,
        );
        Some(Self {
            x0: window.min.x,
            y0: window.min.y,
            d,
            nx,
            ny,
            rays,
            full,
            part: box_of(tris.iter().flatten().copied())?,
            details: Vec::new(),
            rows: Vec::new(),
        })
    }

    /// [`Self::of_parts`] without a document, `None` for a part that cannot
    /// be checked.
    #[cfg(test)]
    pub fn from_scene(scene: &Scene, window: &Aabb, margin: f64) -> Option<Self> {
        Self::of_parts(scene, None, Some(window), margin).ok().flatten()
    }

    /// Every body of the machined part (world transform applied), over the XY
    /// of `window` (normally the stock) and the part, widened by `margin`.
    /// `Ok(None)`: there is no part. `Err`: why the part cannot be checked —
    /// a body of the document or the scene without a mesh, or with one that
    /// is not closed.
    pub fn of_parts(scene: &Scene, doc: Option<&CadDocument>, window: Option<&Aabb>, margin: f64) -> Result<Option<Self>, String> {
        struct Body {
            tris: Vec<[DVec3; 3]>,
            bounds: Aabb,
            /// Boxes (world) of the gaps in its mesh.
            gaps: Vec<Aabb>,
            /// Relief open below: the part is what lies under it.
            from_above: bool,
            /// A relief's mesh is an image: its spikes are no details.
            relief: bool,
        }
        let mut bodies: Vec<Body> = Vec::new();
        for o in part_objects(scene) {
            let name = &o.name;
            let m = part_mesh(scene, doc, o).ok_or_else(|| t!("gouge.no_mesh", name = name))?;
            let w = scene.world_matrix(o.id).unwrap_or(glam::DMat4::IDENTITY);
            let sound = m.indices.len() % 3 == 0
                && m.indices.iter().all(|&i| (i as usize) < m.vertices.len())
                && m.vertices.iter().all(|v| w.transform_point3(*v).is_finite());
            if !sound {
                return Err(t!("gouge.bad_mesh", name = name));
            }
            let relief = doc.and_then(|d| d.bodies.iter().find(|b| Some(b.id) == o.cad_body_id)).and_then(|b| b.relief.as_ref());
            let from_above = relief.is_some_and(|r| !r.closed);
            let gaps = if relief.is_some() {
                Vec::new()
            } else {
                let (gaps, open, all) = open_edges(&m);
                if all == 0 || open as f64 > MAX_OPEN_EDGE_SHARE * all as f64 {
                    return Err(t!("gouge.open_mesh", name = name, open = open, all = all));
                }
                gaps
            };
            let v = |i: u32| w.transform_point3(m.vertices[i as usize]);
            let tris: Vec<[DVec3; 3]> = m.indices.chunks_exact(3).map(|t| [v(t[0]), v(t[1]), v(t[2])]).collect();
            let Some(bounds) = box_of(tris.iter().flatten().copied()) else { continue };
            let gaps = gaps.into_iter().filter_map(|g| box_of(g.into_iter().map(|p| w.transform_point3(p)))).collect();
            bodies.push(Body { tris, bounds, gaps, from_above, relief: relief.is_some() });
        }
        // Bodies of the document the scene no longer shows (made stock or
        // fixture they are in the scene and no part).
        if let Some(b) = doc.and_then(|d| d.bodies.iter().find(|b| !scene.objects.iter().any(|o| o.cad_body_id == Some(b.id)))) {
            return Err(t!("gouge.not_in_scene", name = b.name));
        }
        let Some(part) = box_of(bodies.iter().flat_map(|b| [b.bounds.min, b.bounds.max])) else {
            return Ok(None);
        };
        let window = window.copied().unwrap_or(part);
        let win = Aabb {
            min: window.min.min(part.min) - DVec3::splat(margin),
            max: window.max.max(part.max) + DVec3::splat(margin),
        };
        let mut out: Option<Self> = None;
        let mut details: Vec<DetailRay> = Vec::new();
        for b in &bodies {
            // The first body gives the grid; the others only its rays over them.
            let Some(all) = out.as_mut() else {
                let mut c = Self::from_triangles(&b.tris, &win, PART_RAY_SPACING_MM).ok_or_else(|| t!("gouge.no_mesh", name = ""))?;
                c.part = part;
                if b.from_above {
                    c.rays = c.seen_from_above((0, c.nx), (0, c.ny), &b.tris, win.min.z);
                }
                if !b.relief {
                    details = RayBlock { x0: c.x0, y0: c.y0, d: c.d, nx: c.nx, ny: c.ny, rays: &c.rays }.details(&b.tris);
                }
                c.forget(&b.gaps);
                out = Some(c);
                continue;
            };
            let span = |lo: f64, hi: f64, o: f64, n: usize| {
                let a = ((lo - o) / all.d).floor().max(0.0) as usize;
                let b = (((hi - o) / all.d).ceil().max(0.0) as usize + 1).min(n);
                (a.min(b), b)
            };
            let xs = span(b.bounds.min.x, b.bounds.max.x, all.x0, all.nx);
            let ys = span(b.bounds.min.y, b.bounds.max.y, all.y0, all.ny);
            if xs.0 < xs.1 && ys.0 < ys.1 {
                let w = xs.1 - xs.0;
                let (x0, y0) = (all.x0 + xs.0 as f64 * all.d, all.y0 + ys.0 as f64 * all.d);
                let rays = if b.from_above {
                    all.seen_from_above(xs, ys, &b.tris, win.min.z)
                } else {
                    crate::cam::rest_dexel_mesh::cast_vertical_rays(x0, y0, all.d, all.d, w, ys.1 - ys.0, &b.tris)
                };
                if !b.relief {
                    details.extend(RayBlock { x0, y0, d: all.d, nx: w, ny: ys.1 - ys.0, rays: &rays }.details(&b.tris));
                }
                for (i, r) in rays.into_iter().enumerate() {
                    let at = &mut all.rays[xs.0 + i % w + (ys.0 + i / w) * all.nx];
                    // Unknown in one body: unknown.
                    *at = match (at.take(), r) {
                        (Some(a), Some(b)) if a.is_empty() => Some(b),
                        (Some(a), Some(b)) if b.is_empty() => Some(a),
                        (Some(a), Some(b)) => Some(union(&a, &b)),
                        _ => None,
                    };
                }
            }
            all.forget(&b.gaps);
        }
        if let Some(c) = out.as_mut() {
            c.set_details(details);
        }
        Ok(out)
    }

    /// Sort the details into rows. (Beyond the rays the part is unknown.)
    fn set_details(&mut self, mut details: Vec<DetailRay>) {
        let row = |y: f64| (((y - self.y0) / self.d).floor().max(0.0) as usize).min(self.ny - 1);
        details.sort_by(|a, b| row(a.y).cmp(&row(b.y)).then(a.x.total_cmp(&b.x)));
        self.rows = vec![0; self.ny + 1];
        for r in &details {
            self.rows[row(r.y) + 1] += 1;
        }
        for i in 0..self.ny {
            self.rows[i + 1] += self.rows[i];
        }
        self.details = details;
    }

    #[cfg(test)]
    pub fn ray_count(&self) -> usize {
        self.rays.len()
    }

    /// Details between the rays, and how many of them are unknown.
    #[cfg(test)]
    pub fn detail_count(&self) -> (usize, usize) {
        (self.details.len(), self.details.iter().filter(|r| r.col.is_none()).count())
    }

    /// Every known column of the part with its place.
    fn each_column(&mut self, mut f: impl FnMut(f64, f64, &mut Column)) {
        for iy in 0..self.ny {
            for ix in 0..self.nx {
                let (x, y) = self.ray_xy(ix, iy);
                // An unknown ray stays unknown.
                if let Some(col) = self.rays[ix + iy * self.nx].as_mut() {
                    f(x, y, col);
                }
            }
        }
        for r in &mut self.details {
            if let Some(col) = r.col.as_mut() {
                f(r.x, r.y, col);
            }
        }
    }

    /// Columns of a relief that is open below, on the rays `xs` × `ys`: full
    /// from `bottom` up to its highest surface, nothing beside it.
    fn seen_from_above(&self, xs: (usize, usize), ys: (usize, usize), tris: &[[DVec3; 3]], bottom: f64) -> Vec<Option<Column>> {
        let (x0, y0) = (self.x0 + xs.0 as f64 * self.d, self.y0 + ys.0 as f64 * self.d);
        crate::cam::rest_dexel_mesh::cast_vertical_tops(x0, y0, self.d, self.d, xs.1 - xs.0, ys.1 - ys.0, tris)
            .into_iter()
            .map(|top| Some(top.map_or_else(Column::new, |z| vec![[bottom, z]])))
            .collect()
    }

    /// The rays over gaps of a mesh are unknown, whatever they met: through a
    /// gap in the top and one in the bottom a ray meets nothing at all.
    fn forget(&mut self, gaps: &[Aabb]) {
        for g in gaps {
            let first = |lo: f64, o: f64| ((lo - 1e-3 - o) / self.d - 0.5).ceil().max(0.0) as usize;
            let end = |hi: f64, o: f64, n: usize| (((hi + 1e-3 - o) / self.d - 0.5).floor() + 1.0).max(0.0).min(n as f64) as usize;
            for iy in first(g.min.y, self.y0)..end(g.max.y, self.y0, self.ny) {
                for ix in first(g.min.x, self.x0)..end(g.max.x, self.x0, self.nx) {
                    self.rays[ix + iy * self.nx] = None;
                }
            }
        }
    }

    fn ray_xy(&self, ix: usize, iy: usize) -> (f64, f64) {
        (
            self.x0 + (ix as f64 + 0.5) * self.d,
            self.y0 + (iy as f64 + 0.5) * self.d,
        )
    }

    /// M72 — a copy without part material inside the given world-XY disks
    /// `(x, y, r)` (planned dogbone reliefs, released per operation); every
    /// other ray is kept, so any other part violation is still found.
    pub fn without_disks(&self, disks: &[(f64, f64, f64)]) -> Self {
        let mut c = self.clone();
        if disks.is_empty() {
            return c;
        }
        c.each_column(|x, y, col| {
            if disks.iter().any(|&(cx, cy, r)| (x - cx).hypot(y - cy) <= r) {
                col.clear();
            }
        });
        c
    }

    /// Gewindefräsen: a copy without the part material of the thread zone
    /// (a ring about the vertical axis, a cone for a taper thread: per ray
    /// only the heights where it lies in the zone); every other ray and
    /// height is kept.
    pub fn without_ring(&self, z: &crate::cam::thread::ThreadRingZone) -> Self {
        // The part mesh meets a round core hole on chords up to the chord
        // error inside its true circle: there the true part is air. The
        // inner (wall) side of an internal thread starts by the lateral
        // tolerance further in — the same margin the tool radius gets
        // (accepted 2026-12-04). Only here; the engagement guard keeps no
        // inward slack (an undrilled core hole must stay refused).
        let mut zone = *z;
        if zone.internal {
            zone.r_in = (zone.r_in - PART_LATERAL_TOL_MM).max(0.0);
        }
        let z = &zone;
        let mut out = self.clone();
        out.each_column(|x, y, col| {
            let d = (x - z.c.x).hypot(y - z.c.y);
            // Heights where this ray lies in the (taper) ring.
            let Some((z_lo, z_hi)) = z.z_range_at(d) else { return };
            let mut kept = Vec::with_capacity(col.len() + 1);
            for &[a, b] in col.iter() {
                if a < z_lo {
                    kept.push([a, b.min(z_lo)]);
                }
                if b > z_hi {
                    kept.push([a.max(z_hi), b]);
                }
            }
            kept.retain(|[a, b]| b > a);
            *col = kept;
        });
        out
    }

    /// Fasen of a sharp edge (Fall A): a copy without the part material the
    /// planned chamfer removes — on the part side of `edge` (world, vertical
    /// tool axis; closed: inside or outside by `part_inside`; `open`: right
    /// of the chain, beside it, not beyond its ends), within `width` of it,
    /// everything above
    /// the chamfer face `z = z_edge − height + δ · height / width` (δ =
    /// distance to the edge; a mesh chord on the free side of a closed edge
    /// included). Every other ray is kept, so any other part
    /// violation is still found.
    pub fn without_chamfer(&self, edge: &[DVec3], part_inside: bool, open: bool, width: f64, height: f64) -> Self {
        let mut c = self.clone();
        if edge.len() < if open { 2 } else { 3 } || width <= 1e-9 {
            return c;
        }
        let pts: Vec<(f64, f64)> = edge.iter().map(|p| (p.x, p.y)).collect();
        let z_edge = edge.iter().map(|p| p.z).sum::<f64>() / edge.len() as f64;
        let n = pts.len();
        let segs = if open { n - 1 } else { n };
        let inside = |x: f64, y: f64| {
            let mut ins = false;
            for i in 0..n {
                let (a, b) = (pts[i], pts[(i + 1) % n]);
                if (a.1 > y) != (b.1 > y) && x < a.0 + (y - a.1) * (b.0 - a.0) / (b.1 - a.1) {
                    ins = !ins;
                }
            }
            ins
        };
        // Distance to the edge and, for an open chain, whether the point lies
        // on the part side (right) of its nearest segment and beside the chain
        // (not beyond its ends).
        let nearest = |x: f64, y: f64| {
            let mut best = (f64::INFINITY, false);
            for i in 0..segs {
                let (a, b) = (pts[i], pts[(i + 1) % n]);
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let l2 = dx * dx + dy * dy;
                let raw = if l2 > 1e-18 { ((x - a.0) * dx + (y - a.1) * dy) / l2 } else { 0.0 };
                let t = raw.clamp(0.0, 1.0);
                let d = (x - a.0 - t * dx).hypot(y - a.1 - t * dy);
                if d < best.0 {
                    let beyond = (i == 0 && raw < 0.0) || (i == segs - 1 && raw > 1.0);
                    let right = dx * (y - a.1) - dy * (x - a.0) <= 0.0;
                    best = (d, right && !beyond);
                }
            }
            best
        };
        c.each_column(|x, y, col| {
            let (d, part_side) = nearest(x, y);
            let on_part = if open { part_side } else { inside(x, y) == part_inside };
            // The mesh of a round opening runs in chords: it stands a
            // little into the free side. The chamfer face goes on there.
            let d = if on_part { d } else { -d };
            if d > width || d < -PART_LATERAL_TOL_MM || (open && !on_part) {
                return;
            }
            let z_face = z_edge - height + d * height / width;
            for iv in col.iter_mut() {
                if iv[1] > z_face && iv[0] < z_edge + PART_AXIAL_TOL_MM {
                    iv[1] = iv[1].min(z_face).max(iv[0]);
                }
            }
        });
        c
    }

    /// Gravurvorlage (accepted 2026-12-19): a copy without the part material
    /// inside the engraving's outlines (world, even–odd; their height is the
    /// engraving's floor) from the floor up — the engraving is not in the
    /// model, cutting it is the operation's job. Every other ray and height
    /// is kept. `groove`: instead of the areas only what lies within this
    /// distance of the outlines (a groove along them).
    pub fn without_engraving(&self, rings: &[Vec<DVec3>], groove: Option<f64>) -> Self {
        let mut c = self.clone();
        let rings: Vec<&Vec<DVec3>> = rings.iter().filter(|r| r.len() >= 3).collect();
        if rings.is_empty() {
            return c;
        }
        let floor = rings.iter().flat_map(|r| r.iter().map(|p| p.z)).fold(f64::INFINITY, f64::min);
        let inside = |x: f64, y: f64| {
            let mut ins = false;
            for r in &rings {
                let n = r.len();
                for i in 0..n {
                    let (a, b) = (r[i], r[(i + 1) % n]);
                    if (a.y > y) != (b.y > y) && x < a.x + (y - a.y) * (b.x - a.x) / (b.y - a.y) {
                        ins = !ins;
                    }
                }
            }
            ins
        };
        let flat: Vec<Vec<(f64, f64)>> = rings.iter().map(|r| r.iter().map(|p| (p.x, p.y)).collect()).collect();
        let reach = groove.map(|g| g + PART_AXIAL_TOL_MM);
        let near = |x: f64, y: f64, m: f64| {
            flat.iter().any(|r| {
                r.iter().enumerate().any(|(i, a)| {
                    let b = r[(i + 1) % r.len()];
                    // Most segments are far away.
                    x >= a.0.min(b.0) - m && x <= a.0.max(b.0) + m && y >= a.1.min(b.1) - m && y <= a.1.max(b.1) + m
                        && crate::geometry::polygon::edge_distance(&[*a, b], (x, y)) <= m
                })
            })
        };
        c.each_column(|x, y, col| {
            if !reach.map_or_else(|| inside(x, y), |m| near(x, y, m)) {
                return;
            }
            for iv in col.iter_mut() {
                if iv[1] > floor {
                    iv[1] = floor.max(iv[0]);
                }
            }
        });
        c
    }

    /// A tool that does not fit, wanted all the same (`cam::tool_anyway`): a
    /// copy without the part material over the feature's outlines widened by
    /// what the tool reaches beyond them, from the feature's floor up to its
    /// top along the tool axis (any direction). Deeper, further out or higher
    /// the part is checked as ever.
    pub fn without_anyway_zone(&self, zone: &crate::cam::tool_anyway::AnywayZone) -> Self {
        if let Some(g) = &zone.wrapped {
            return self.without_wrapped_zone(g, zone);
        }
        let mut c = self.clone();
        let f = &zone.frame;
        let pts: Vec<DVec3> = zone.rings.iter().flatten().copied().collect();
        if pts.is_empty() {
            return c;
        }
        let up = f.z;
        let flat: Vec<Vec<(f64, f64)>> = zone
            .rings
            .iter()
            .filter(|r| r.len() >= 3)
            .map(|r| r.iter().map(|p| f.local_xy(*p)).collect())
            .collect();
        // The outlines may lie at any height: their feet on the floor.
        let pts: Vec<DVec3> = pts.iter().map(|p| *p - up * f.local(*p).z).collect();
        let floor = 0.0;
        let m = zone.overhang + PART_AXIAL_TOL_MM;
        let top = floor + zone.depth + PART_LATERAL_TOL_MM;
        let mut lo = DVec3::splat(f64::INFINITY);
        let mut hi = DVec3::splat(f64::NEG_INFINITY);
        for p in &pts {
            for q in [*p, *p + up * (top - floor)] {
                lo = lo.min(q - DVec3::splat(m));
                hi = hi.max(q + DVec3::splat(m));
            }
        }
        c.each_column(|x, y, col| {
            if x < lo.x || x > hi.x || y < lo.y || y > hi.y {
                return;
            }
            cut_out(col, lo.z, hi.z, &|z| {
                let l = f.local(DVec3::new(x, y, z));
                l.z >= floor - 1e-6 && l.z <= top && {
                    use crate::cam::toolpath_gen::engraving::{edge_dist, inside};
                    inside(&flat, (l.x, l.y)) || edge_dist(&flat, (l.x, l.y)) <= m
                }
            });
        });
        c
    }

    /// [`Self::without_anyway_zone`] of a wrapped feature: between its mantle
    /// and the depth below it, over the outlines widened by the overhang.
    fn without_wrapped_zone(&self, g: &crate::cam::feature::WrapGeom, zone: &crate::cam::tool_anyway::AnywayZone) -> Self {
        let mut c = self.clone();
        let (outer, floor) = (g.outer_radius, g.outer_radius - zone.depth);
        let top = outer + PART_LATERAL_TOL_MM;
        if !(floor > 1e-3) {
            return c;
        }
        // Unrolled at the mantle: a width at the floor is that much more there.
        let m = (zone.overhang + PART_AXIAL_TOL_MM) * outer / floor;
        let flat: Vec<Vec<(f64, f64)>> = g.rings.iter().map(|r| r.iter().map(|p| (p.0, p.1 * outer)).collect()).collect();
        let rows = Rows::of(&crate::cam::toolpath_gen::adaptive::offset(&flat, m, true));
        let Some((u0, u1)) = rows.reach() else { return c };
        let e2 = g.axis_dir.cross(g.e1);
        let (a, b) = (g.axis_point + g.axis_dir * u0, g.axis_point + g.axis_dir * u1);
        // The box about the turning circle, by the axis' direction.
        let side = |d: f64| top * (1.0 - d * d).max(0.0).sqrt();
        let half = DVec3::new(side(g.axis_dir.x), side(g.axis_dir.y), side(g.axis_dir.z));
        let (lo, hi) = (a.min(b) - half, a.max(b) + half);
        c.each_column(|x, y, col| {
            if x < lo.x || x > hi.x || y < lo.y || y > hi.y {
                return;
            }
            cut_out(col, lo.z, hi.z, &|z| {
                let d = DVec3::new(x, y, z) - g.axis_point;
                let u = d.dot(g.axis_dir);
                let r = d - g.axis_dir * u;
                let rho = r.length();
                rho >= floor - 1e-6 && rho <= top && rows.hold(u, r.dot(e2).atan2(r.dot(g.e1)) * outer, outer * std::f64::consts::TAU)
            });
        });
        c
    }

    /// Overlap of `[lo, hi]` with the part along ray (ix, iy) → (length, top,
    /// is the part known there). An unknown ray is full over the part's height.
    fn overlap(&self, ix: usize, iy: usize, lo: f64, hi: f64) -> Option<(f64, f64, GougeKind)> {
        let known = (ix < self.nx && iy < self.ny).then(|| self.rays[ix + iy * self.nx].as_ref()).flatten();
        let (x, y) = self.ray_xy(ix, iy);
        self.overlap_of(known, x, y, lo, hi)
    }

    /// [`Self::overlap`] with a column at (x, y).
    fn overlap_of(&self, col: Option<&Column>, x: f64, y: f64, lo: f64, hi: f64) -> Option<(f64, f64, GougeKind)> {
        let Some(col) = col else {
            let p = &self.part;
            if x < p.min.x || x > p.max.x || y < p.min.y || y > p.max.y {
                return None;
            }
            let (s, e) = (p.min.z.max(lo), p.max.z.min(hi));
            return (e - s > 1e-9).then_some((e - s, e, GougeKind::Unknown));
        };
        let mut len = 0.0;
        let mut top = f64::NEG_INFINITY;
        for &[a, b] in col {
            let (s, e) = (a.max(lo), b.min(hi));
            if e > s {
                len += e - s;
                top = top.max(e);
            }
        }
        (len > 1e-9).then_some((len, top, GougeKind::Cut))
    }

    /// Visit rays with x in `row(y)` for rows y in [y_lo, y_hi], and the
    /// details between them (within `x_span`, which holds every row);
    /// `body(x, y)` gives the swept body's interval(s); the deepest overlap wins.
    /// The body lies within `z`: a known ray without material there is not
    /// asked for it, and `body` is told the column (`None`: not known) so
    /// that it need not work out what stays clear of it.
    #[allow(clippy::too_many_arguments)]
    fn scan(
        &self,
        y_lo: f64,
        y_hi: f64,
        x_span: (f64, f64),
        z: (f64, f64),
        row: impl Fn(f64) -> Option<(f64, f64)>,
        body: impl Fn(f64, f64, Option<&Column>) -> [Option<(f64, f64)>; 2],
        segment: usize,
    ) -> Option<GougeHit> {
        let iy0 = (((y_lo - self.y0) / self.d - 0.5).ceil().max(0.0)) as usize;
        let iy1f = ((y_hi - self.y0) / self.d - 0.5).floor();
        let mut worst = None;
        let clear = |col: Option<&Column>| col.is_some_and(|c| c.iter().all(|iv| iv[1] <= z.0 || iv[0] >= z.1));
        if !self.details.is_empty() && self.ny > 0 {
            let at = |y: f64| (((y - self.y0) / self.d).floor().max(0.0) as usize).min(self.ny - 1);
            for iy in at(y_lo)..=at(y_hi) {
                let r = &self.details[self.rows[iy]..self.rows[iy + 1]];
                let first = r.partition_point(|p| p.x < x_span.0);
                for p in r[first..].iter().take_while(|p| p.x <= x_span.1) {
                    if p.y < y_lo || p.y > y_hi || !row(p.y).is_some_and(|(a, b)| p.x >= a && p.x <= b) {
                        continue;
                    }
                    if clear(p.col.as_ref()) {
                        continue;
                    }
                    for iv in body(p.x, p.y, p.col.as_ref()).into_iter().flatten() {
                        if let Some((len, top, kind)) = self.overlap_of(p.col.as_ref(), p.x, p.y, iv.0, iv.1) {
                            worst = deeper(worst, Some(GougeHit { kind, at: DVec3::new(p.x, p.y, top), depth: len, segment }));
                        }
                    }
                }
            }
        }
        if iy1f < 0.0 {
            return worst;
        }
        let iy1 = (iy1f as usize).min(self.full.1 - 1);
        for iy in iy0..=iy1 {
            let y = self.y0 + (iy as f64 + 0.5) * self.d;
            let Some((xa, xb)) = row(y) else {
                continue;
            };
            let ix0 = (((xa - self.x0) / self.d - 0.5).ceil().max(0.0)) as usize;
            let ix1f = ((xb - self.x0) / self.d - 0.5).floor();
            if ix1f < 0.0 {
                continue;
            }
            let ix1 = (ix1f as usize).min(self.full.0 - 1);
            for ix in ix0..=ix1 {
                let known = (ix < self.nx && iy < self.ny).then(|| self.rays[ix + iy * self.nx].as_ref()).flatten();
                if clear(known) {
                    continue;
                }
                let (x, y) = self.ray_xy(ix, iy);
                for iv in body(x, y, known).into_iter().flatten() {
                    if let Some((len, top, kind)) = self.overlap(ix, iy, iv.0, iv.1) {
                        worst = deeper(worst, Some(GougeHit { kind, at: DVec3::new(x, y, top), depth: len, segment }));
                    }
                }
            }
        }
        worst
    }

    /// The deepest place where `path` (all motions) cuts into the part beyond
    /// the tolerances, or `None` (until 2026-12-15 the first one: where an
    /// entry ramp begins to cut in, "0.00 mm"). Its depth is the tool's own.
    /// A path that cannot be checked, or runs where the part is unknown, is
    /// a hit as well ([`GougeKind`]).
    pub fn check(
        &self,
        path: &Toolpath,
        radius: f64,
        axis: DVec3,
        profile: RemovalProfile,
        flute_len: f64,
    ) -> Option<GougeHit> {
        let no_check = |segment: usize| {
            let at = path.points.get(segment).map_or(DVec3::ZERO, |p| p.position);
            Some(GougeHit { kind: GougeKind::NoCheck, at, depth: 0.0, segment })
        };
        let all = 0..path.points.len().saturating_sub(1);
        if let Some(i) = path.points.iter().position(|p| !p.position.is_finite()) {
            return no_check(i.min(all.end.saturating_sub(1)));
        }
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if !all.is_empty() && !(positive(radius) && positive(flute_len) && positive(axis.length_squared())) {
            return no_check(0);
        }
        // At most half the radius: a thin tool is checked too.
        let lateral = PART_LATERAL_TOL_MM.min(radius * 0.5);
        let mut hit = self.sweep(path, all, radius, axis, profile, flute_len, lateral, PART_AXIAL_TOL_MM)?;
        if hit.kind != GougeKind::Cut {
            return Some(hit);
        }
        // The same ray and segment without tolerances.
        let (ix, iy) = (((hit.at.x - self.x0) / self.d) as usize, ((hit.at.y - self.y0) / self.d) as usize);
        let detail = self.details.iter().find(|r| (r.x, r.y) == (hit.at.x, hit.at.y));
        let mut ray = Self {
            x0: self.x0 + ix as f64 * self.d,
            y0: self.y0 + iy as f64 * self.d,
            d: self.d,
            nx: 1,
            ny: 1,
            rays: vec![if detail.is_some() { Some(Column::new()) } else { self.rays[ix + iy * self.nx].clone() }],
            full: (1, 1),
            part: self.part,
            details: Vec::new(),
            rows: Vec::new(),
        };
        ray.set_details(detail.cloned().into_iter().collect());
        let seg = hit.segment..hit.segment + 1;
        if let Some(h) = ray.sweep(path, seg, radius, axis, profile, flute_len, 0.0, 0.0) {
            hit.depth = hit.depth.max(h.depth);
        }
        Some(hit)
    }

    /// The deepest overlap of the segments `segments` of `path` with the part,
    /// the radius less `lateral`, the tip raised by `axial`. Cone, bull nose
    /// and ball: their surface (stamps); other tools: the flat cylinder.
    #[allow(clippy::too_many_arguments)]
    fn sweep(
        &self,
        path: &Toolpath,
        segments: std::ops::Range<usize>,
        radius: f64,
        axis: DVec3,
        profile: RemovalProfile,
        flute_len: f64,
        lateral: f64,
        axial: f64,
    ) -> Option<GougeHit> {
        let axis = axis.normalize_or_zero();
        let r = radius - lateral;
        if r <= 0.0 || axis.length_squared() < 1e-12 || flute_len <= 0.0 {
            return None;
        }
        // A long path on several threads: every segment is looked at all the
        // same, and the hits are compared in the order of the path.
        const AT_ONCE: usize = 64;
        let threads = std::thread::available_parallelism().map_or(1, |n| n.get().saturating_sub(1)).min(segments.len() / (2 * AT_ONCE));
        if threads < 2 {
            return self.sweep_run(path, segments, radius, axis, profile, flute_len, r, axial);
        }
        let next = std::sync::atomic::AtomicUsize::new(0);
        let flag = crate::cam::cancel::token();
        let mut hits: Vec<(usize, GougeHit)> = std::thread::scope(|sc| {
            let run = || {
                let _scope = crate::cam::cancel::scope(flag.clone());
                let mut found = Vec::new();
                loop {
                    let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let from = segments.start + k * AT_ONCE;
                    if from >= segments.end {
                        return found;
                    }
                    let part = from..(from + AT_ONCE).min(segments.end);
                    found.extend(self.sweep_run(path, part, radius, axis, profile, flute_len, r, axial).map(|h| (k, h)));
                }
            };
            let workers: Vec<_> = (0..threads).map(|_| sc.spawn(run)).collect();
            // (A cancelled run leaves by unwinding, here too.)
            let done: Vec<_> = workers.into_iter().map(|w| w.join()).collect();
            done.into_iter().flat_map(|d| d.unwrap_or_else(|e| std::panic::resume_unwind(e))).collect()
        });
        hits.sort_by_key(|h| h.0);
        hits.into_iter().fold(None, |worst, h| deeper(worst, Some(h.1)))
    }

    /// [`Self::sweep`] of some segments, one after the other; `r` the radius
    /// less the tolerance.
    #[allow(clippy::too_many_arguments)]
    fn sweep_run(
        &self,
        path: &Toolpath,
        segments: std::ops::Range<usize>,
        radius: f64,
        axis: DVec3,
        profile: RemovalProfile,
        flute_len: f64,
        r: f64,
        axial: f64,
    ) -> Option<GougeHit> {
        let r2 = r * r;
        let fixed_axis = axis;
        let mut worst: Option<GougeHit> = None;
        for i in segments {
            crate::cam::cancel::check();
            let w = &path.points[i..i + 2];
            // 4-axis simultaneous: the tool axis of the segment from the
            // angles at its ends (segments turn ≤ a few degrees).
            let axis = match (path.tool_axis_at(i), path.tool_axis_at(i + 1)) {
                (Some(p), Some(q)) => (p + q).normalize_or_zero(),
                _ => fixed_axis,
            };
            // No axis on this segment: not checked, not free.
            if !(axis.length_squared() >= 1e-12) {
                let at = w[0].position;
                worst = deeper(worst, Some(GougeHit { kind: GougeKind::NoCheck, at, depth: 0.0, segment: i }));
                continue;
            }
            let lift = axis * axial;
            let vertical = (axis - DVec3::Z).length_squared() < 1e-18;
            let a = w[0].position + lift;
            let b = w[1].position + lift;
            // Chamfer / taper mill: sampled cone stamps; a tilted cone (3+1,
            // 2026-12-06) as a stack of short cylinders, each with the radius
            // of its upper end (encloses the cone).
            // Bull nose: the same stamps with the corner's surface. Ball too
            // (until 2026-12-15 a ball with the radius less the tolerance about
            // the same centre: its tip 0.25 mm higher, so that it could cut
            // 0.30 mm into a floor unseen).
            let body: Option<Box<dyn RevolvedBody>> = match (profile.cone_shape(), profile.torus_shape()) {
                (Some(c), _) => Some(Box::new(c)),
                (None, Some(t)) => Some(Box::new(TorusBody { t, radius })),
                _ if matches!(profile, RemovalProfile::BallNose) => Some(Box::new(BallBody { radius })),
                _ => None,
            };
            if let Some(body) = body {
                let hit = if vertical {
                    self.cone_stamps(a, b, radius, r, body.as_ref(), flute_len, i)
                } else {
                    self.tilted_cone_stamps(a, b, axis, radius, r, body.as_ref(), flute_len, i)
                };
                worst = deeper(worst, hit);
                continue;
            }
            let hit = if vertical {
                let rows = |y: f64| stadium_row_x(y, a, b, r);
                let (y_lo, y_hi) = (a.y.min(b.y) - r, a.y.max(b.y) + r);
                self.scan(y_lo, y_hi, (a.x.min(b.x) - r, a.x.max(b.x) + r), ANY_HEIGHT, rows, |x, y, _| [flat_sweep_interval(x, y, a, b, r2, flute_len), None], i)
            } else {
                self.stamps(a, b, axis, radius, r, flute_len, i)
            };
            worst = deeper(worst, hit);
        }
        worst
    }

    /// Sampled cone stamps along a → b (vertical axis): at each XY ray the
    /// body spans from the cone surface up to the end of the flute. `r` is
    /// the radius less the lateral tolerance (the same margin as the other
    /// bodies: the cone is narrowed by it).
    #[allow(clippy::too_many_arguments)]
    fn cone_stamps(
        &self,
        a: DVec3,
        b: DVec3,
        radius: f64,
        r: f64,
        cone: &dyn RevolvedBody,
        flute_len: f64,
        segment: usize,
    ) -> Option<GougeHit> {
        let len = (b - a).length();
        let n = ((len / 0.5_f64.min(r * 0.5).max(0.05)).ceil() as usize).max(1);
        let tol = radius - r;
        let mut worst = None;
        for k in 0..=n {
            let tip = a + (b - a) * (k as f64 / n as f64);
            let hit = self.scan(
                tip.y - radius,
                tip.y + radius,
                (tip.x - radius, tip.x + radius),
                ANY_HEIGHT,
                |_| Some((tip.x - radius, tip.x + radius)),
                |x, y, _| {
                    let d = (x - tip.x).hypot(y - tip.y);
                    if d > r {
                        return [None, None];
                    }
                    [Some((tip.z + cone.surface_h(d + tol), tip.z + flute_len)), None]
                },
                segment,
            );
            worst = deeper(worst, hit);
        }
        worst
    }

    /// Cone stamps along a → b for a tilted axis: the cone as slices from
    /// the tip to where it reaches the full radius ([`RevolvedBody::slices`]),
    /// the cylinder above up to the flute end;
    /// the intervals of a vertical ray through them merged (the body is
    /// convex: one interval).
    #[allow(clippy::too_many_arguments)]
    fn tilted_cone_stamps(
        &self,
        a: DVec3,
        b: DVec3,
        axis: DVec3,
        radius: f64,
        r: f64,
        cone: &dyn RevolvedBody,
        flute_len: f64,
        segment: usize,
    ) -> Option<GougeHit> {
        let tol = radius - r;
        let t_full = cone.surface_h(radius).min(flute_len);
        // (t0, t1, radius² less the tolerance) of every slice.
        let mut slices: Vec<(f64, f64, f64)> = cone
            .slices(t_full)
            .into_iter()
            .map(|(t0, t1, rr)| (t0, t1, (rr.min(radius) - tol).max(0.0).powi(2)))
            .filter(|s| s.2 > 0.0)
            .collect();
        if flute_len > t_full + 1e-9 {
            slices.push((t_full, flute_len, r * r));
        }
        let slices = Slices::new(slices, axis);
        let len = (b - a).length();
        let ns = ((len / 0.5_f64.min(r * 0.5).max(0.05)).ceil() as usize).max(1);
        let far = axis * flute_len;
        let mut worst = None;
        for k in 0..=ns {
            let tip = a + (b - a) * (k as f64 / ns as f64);
            let (lo, hi) = (tip.min(tip + far), tip.max(tip + far));
            let pad = radius;
            let hit = self.scan(
                lo.y - pad,
                hi.y + pad,
                (lo.x - pad, hi.x + pad),
                (lo.z - pad, hi.z + pad),
                |_| Some((lo.x - pad, hi.x + pad)),
                |x, y, col| {
                    if beside(x, y, tip, axis, pad) {
                        return [None, None];
                    }
                    [slices.interval(x, y, tip, axis, col), None]
                },
                segment,
            );
            worst = deeper(worst, hit);
        }
        worst
    }

    /// Sampled stamps along a → b of a flat tool (tilted axis).
    #[allow(clippy::too_many_arguments)]
    fn stamps(
        &self,
        a: DVec3,
        b: DVec3,
        axis: DVec3,
        radius: f64,
        r: f64,
        flute_len: f64,
        segment: usize,
    ) -> Option<GougeHit> {
        let len = (b - a).length();
        let n = ((len / 0.5_f64.min(r * 0.5).max(0.05)).ceil() as usize).max(1);
        let r2 = r * r;
        let far = axis * flute_len;
        let mut worst = None;
        for k in 0..=n {
            let tip = a + (b - a) * (k as f64 / n as f64);
            let (lo, hi) = (tip.min(tip + far), tip.max(tip + far));
            let pad = radius;
            let hit = self.scan(
                lo.y - pad,
                hi.y + pad,
                (lo.x - pad, hi.x + pad),
                (lo.z - pad, hi.z + pad),
                |_| Some((lo.x - pad, hi.x + pad)),
                |x, y, _| [cylinder_interval(x, y, tip, tip + far, r2), None],
                segment,
            );
            worst = deeper(worst, hit);
        }
        worst
    }
}

/// The body of a tilted tool as cylinders `(t0, t1, radius²)` along its axis,
/// and the cylinders each round a few of them: a ray clear of such a one is
/// clear of all within it (2026-12-30: an engraving round a bar asks for
/// billions of slices, nearly all of them high above the part).
struct Slices {
    all: Vec<(f64, f64, f64)>,
    /// `(t0, t1, radius²)` round every [`Slices::TOGETHER`] slices; none for
    /// an axis so near the vertical that rounding counts.
    round: Vec<(f64, f64, f64)>,
}

impl Slices {
    const TOGETHER: usize = 6;

    fn new(all: Vec<(f64, f64, f64)>, axis: DVec3) -> Self {
        let round = if 1.0 - axis.z * axis.z < 1e-6 {
            Vec::new()
        } else {
            // A little larger than what they hold, more than rounding takes.
            let of = |c: &[(f64, f64, f64)]| {
                c.iter().fold((f64::INFINITY, f64::NEG_INFINITY, 0.0_f64), |g, s| (g.0.min(s.0 - 1e-6), g.1.max(s.1 + 1e-6), g.2.max(s.2 * (1.0 + 1e-6) + 1e-9)))
            };
            all.chunks(Self::TOGETHER).map(of).collect()
        };
        Self { all, round }
    }

    /// Where the vertical at (x, y) is within the body standing at `tip`;
    /// `None` also where it stays clear of the known column `col`.
    fn interval(&self, x: f64, y: f64, tip: DVec3, axis: DVec3, col: Option<&Column>) -> Option<(f64, f64)> {
        let join = |out: Option<(f64, f64)>, (z0, z1): (f64, f64)| Some(out.map_or((z0, z1), |(p, q)| (p.min(z0), q.max(z1))));
        let at = |&(t0, t1, rr2): &(f64, f64, f64)| cylinder_interval(x, y, tip + axis * t0, tip + axis * t1, rr2);
        // At most 120 slices and the flute: 21 groups.
        let (mut met, mut hull) = (if self.round.is_empty() { u64::MAX } else { 0 }, None);
        for (k, g) in self.round.iter().enumerate() {
            if let Some(iv) = at(g) {
                met |= 1 << k;
                hull = join(hull, iv);
            }
        }
        if !self.round.is_empty() {
            let (lo, hi) = hull?;
            if col.is_some_and(|c| c.iter().all(|iv| iv[1] <= lo - 1e-6 || iv[0] >= hi + 1e-6)) {
                return None;
            }
        }
        self.all.chunks(Self::TOGETHER).enumerate().filter(|(k, _)| met >> k & 1 == 1).flat_map(|(_, c)| c).filter_map(at).fold(None, join)
    }
}

/// The body's height is not told ([`PartGougeChecker::scan`]).
const ANY_HEIGHT: (f64, f64) = (f64::NEG_INFINITY, f64::INFINITY);

/// The vertical ray at (x, y) passes a tool of `radius` about `axis` (unit,
/// through `tip`): further from the axis' line than that. A hair of room for
/// rounding: in doubt it is not beside.
fn beside(x: f64, y: f64, tip: DVec3, axis: DVec3, radius: f64) -> bool {
    let across = axis.x.hypot(axis.y);
    across > 1e-6 && ((x - tip.x) * axis.y - (y - tip.y) * axis.x).abs() > (radius + 1e-6) * across
}

/// Takes out of a column what is `free` between `lo` and `hi`.
fn cut_out(col: &mut Column, lo: f64, hi: f64, free: &dyn Fn(f64) -> bool) {
    // Finer than the axial tolerance, so no sliver is left to be found.
    const STEP: f64 = 0.04;
    let n = ((hi - lo) / STEP).ceil() as usize;
    let mut run: Option<(f64, f64)> = None;
    for k in 0..=n + 1 {
        let z = lo + k as f64 * STEP;
        if k <= n && free(z) {
            run = Some((run.map_or(z, |r| r.0), z));
        } else if let Some((a, b)) = run.take() {
            *col = col
                .iter()
                .flat_map(|iv| [[iv[0], iv[1].min(a)], [iv[0].max(b), iv[1]]])
                .filter(|iv| iv[1] > iv[0])
                .collect();
        }
    }
}

/// Outlines (even–odd) as stretches of u in rows of v, for many quick
/// questions whether a point lies inside.
struct Rows {
    v0: f64,
    rows: Vec<Vec<(f64, f64)>>,
}

impl Rows {
    const STEP: f64 = 0.02;

    fn of(rings: &[Vec<(f64, f64)>]) -> Self {
        let (v0, v1) = rings.iter().flatten().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.1), a.1.max(p.1)));
        if !(v1 > v0) {
            return Self { v0: 0.0, rows: Vec::new() };
        }
        let n = ((v1 - v0) / Self::STEP).ceil() as usize;
        let mut hits: Vec<Vec<f64>> = vec![Vec::new(); n];
        for r in rings {
            for i in 0..r.len() {
                let (a, b) = (r[i], r[(i + 1) % r.len()]);
                let (a, b) = if a.1 <= b.1 { (a, b) } else { (b, a) };
                // Rows whose middle lies in [a, b), both ends told by the same
                // comparison: a corner on a row counts for one of its edges.
                let first = ((a.1 - v0) / Self::STEP - 1.5).floor().max(0.0) as usize;
                for (k, h) in hits.iter_mut().enumerate().skip(first) {
                    let v = v0 + (k as f64 + 0.5) * Self::STEP;
                    if v < a.1 {
                        continue;
                    }
                    if v >= b.1 {
                        break;
                    }
                    h.push(a.0 + (v - a.1) / (b.1 - a.1) * (b.0 - a.0));
                }
            }
        }
        let rows = hits
            .into_iter()
            .map(|mut h| {
                h.sort_by(f64::total_cmp);
                h.chunks_exact(2).map(|p| (p[0], p[1])).collect()
            })
            .collect();
        Self { v0, rows }
    }

    /// Smallest and largest u.
    fn reach(&self) -> Option<(f64, f64)> {
        let all = || self.rows.iter().flatten();
        all().next()?;
        Some(all().fold((f64::INFINITY, f64::NEG_INFINITY), |a, s| (a.0.min(s.0), a.1.max(s.1))))
    }

    /// Whether (u, v), or the same place whole turns (`turn` long) on, lies inside.
    fn hold(&self, u: f64, v: f64, turn: f64) -> bool {
        let end = self.v0 + self.rows.len() as f64 * Self::STEP;
        let mut v = v + ((self.v0 - v) / turn).ceil() * turn;
        while v < end {
            let row = &self.rows[(((v - self.v0) / Self::STEP) as usize).min(self.rows.len() - 1)];
            let k = row.partition_point(|s| s.1 < u);
            if row.get(k).is_some_and(|s| s.0 <= u) {
                return true;
            }
            v += turn;
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::toolpath::{MotionType, ToolpathPoint};
    use crate::scene::object_id::ToolpathId;
    use glam::dvec3;

    /// 2026-12-29: corners on the middle of a row, a rounding error off it:
    /// every row still has its beginning and its end.
    #[test]
    fn rows_with_corners_on_them_have_no_gaps() {
        for k in 0..400 {
            // A tall strip, its right side a chain of corners 0.01 apart.
            let v0 = 0.0001 * (k * 37) as f64;
            let mut ring = vec![(0.0, v0 + 4.0), (0.0, v0)];
            ring.extend((0..=400).map(|i| (1.0 + 0.001 * (i % 3) as f64, v0 + i as f64 * 0.01)));
            let rows = Rows::of(&[ring]);
            for i in 1..200 {
                assert!(rows.hold(0.5, v0 + (i as f64 - 0.5) * 0.02, 1.0e3), "{k} {i}");
                assert!(!rows.hold(1.5, v0 + (i as f64 - 0.5) * 0.02, 1.0e3), "{k} {i}");
            }
        }
    }

    /// 2026-12-29: rays that cannot be met are left out and the segments go
    /// to several threads: tilted cones, balls and flat tools find the same
    /// as ray by ray, with nothing left out.
    #[test]
    fn a_tilted_sweep_finds_the_same_as_ray_by_ray() {
        let c = checker(&box_tris(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0)));
        let rays = |tip: DVec3, axis: DVec3, r2: f64, len: f64| {
            let mut worst = 0.0_f64;
            for iy in 0..c.ny {
                for ix in 0..c.nx {
                    let (x, y) = c.ray_xy(ix, iy);
                    if let Some((a, b)) = cylinder_interval(x, y, tip, tip + axis * len, r2) {
                        worst = c.overlap(ix, iy, a, b).map_or(worst, |o| worst.max(o.0));
                    }
                }
            }
            worst
        };
        let mut seen = [0, 0];
        for k in 0..60 {
            let a = k as f64 * 0.7;
            let axis = dvec3(0.8 * a.cos(), 0.8 * a.sin(), if k % 4 == 0 { 0.0 } else { 0.4 + 0.01 * k as f64 }).normalize();
            let tip = dvec3(15.0 + 17.0 * (a * 1.3).cos(), 10.0 + 12.0 * (a * 0.9).sin(), 10.6 - 0.05 * k as f64);
            let hit = c.stamps(tip, tip, axis, 2.0, 1.75, 25.0, 0).map_or(0.0, |h| h.depth);
            let plain = rays(tip, axis, 1.75 * 1.75, 25.0);
            assert!((hit - plain).abs() < 1e-9, "{k}: {hit} {plain}");
            seen[usize::from(hit > 0.0)] += 1;
            for (x, y) in [(tip.x + 1.0, tip.y - 1.0), (tip.x - 3.0, tip.y + 2.0), (15.2, 10.1)] {
                let met = cylinder_interval(x, y, tip, tip + axis * 25.0, 4.0).is_some();
                assert!(!(met && beside(x, y, tip, axis, 2.0)), "{k}");
            }
        }
        assert!(seen[0] > 5 && seen[1] > 5, "{seen:?}");

        // A tilted cone or ball: the same as from every slice on every ray.
        let bodies: [(Box<dyn RevolvedBody>, f64); 3] = [
            (Box::new(RemovalProfile::cone(45.0, 0.0).cone_shape().unwrap()), 5.0),
            (Box::new(RemovalProfile::cone(10.0, 0.1).cone_shape().unwrap()), 1.6),
            (Box::new(BallBody { radius: 3.0 }), 3.0),
        ];
        for (n, (body, radius)) in bodies.iter().enumerate() {
            let (flute, r) = (12.0, radius - 0.25);
            let t_full = body.surface_h(*radius).min(flute);
            let mut all: Vec<_> = body.slices(t_full).into_iter().map(|(a, b, q)| (a, b, (q.min(*radius) - 0.25).max(0.0).powi(2))).filter(|s| s.2 > 0.0).collect();
            if flute > t_full + 1e-9 {
                all.push((t_full, flute, r * r));
            }
            let (mut seen, mut near) = ([0, 0], 0);
            for k in 0..400 {
                let a = k as f64 * 0.7;
                let up = [0.0, 0.05, 0.4, 3.0, 40.0][k % 5];
                let axis = dvec3(0.8 * a.cos(), 0.8 * a.sin(), up).normalize();
                let tip = dvec3(15.0 + 15.0 * (a * 1.3).cos(), 10.0 + 11.0 * (a * 0.9).sin(), 11.0 - 0.02 * (k % 100) as f64);
                let slices = Slices::new(all.clone(), axis);
                let plain = |x: f64, y: f64| {
                    let met = all.iter().filter_map(|s| cylinder_interval(x, y, tip + axis * s.0, tip + axis * s.1, s.2));
                    met.fold(None, |o: Option<(f64, f64)>, i| Some(o.map_or(i, |o| (o.0.min(i.0), o.1.max(i.1)))))
                };
                let mut want: Option<GougeHit> = None;
                for iy in 0..c.ny {
                    for ix in 0..c.nx {
                        let (x, y) = c.ray_xy(ix, iy);
                        let is = plain(x, y);
                        assert_eq!(slices.interval(x, y, tip, axis, None), is, "{n} {k}");
                        let hit = is.and_then(|i| c.overlap(ix, iy, i.0, i.1)).map(|(depth, top, kind)| GougeHit { kind, at: dvec3(x, y, top), depth, segment: 0 });
                        near += usize::from(is.is_some());
                        want = deeper(want, hit);
                    }
                }
                let hit = c.tilted_cone_stamps(tip, tip, axis, *radius, r, body.as_ref(), flute, 0);
                assert_eq!(hit.as_ref().map(|h| h.depth), want.as_ref().map(|h| h.depth), "{n} {k}");
                seen[usize::from(hit.is_some())] += 1;
            }
            assert!(seen[0] > 20 && seen[1] > 20 && near > 1000, "{n}: {seen:?} {near}");
        }

        // A long path: on threads and by itself the same hit; cancelled it stops.
        let points: Vec<_> = (0..2000).map(|i| dvec3(-5.0 + 0.02 * i as f64, 10.0, 10.5 - if i == 1234 { 1.5 } else { 0.0 })).collect();
        let mut path = line(points[0], points[1]);
        let last = path.points[1].clone();
        path.points.truncate(1);
        path.points.extend(points[1..].iter().map(|p| ToolpathPoint { position: *p, ..last.clone() }));
        let axis = dvec3(0.3, 0.2, 0.9).normalize();
        for profile in [RemovalProfile::FlatEnd, RemovalProfile::BallNose] {
            let all = c.sweep(&path, 0..1999, 2.0, axis, profile, 20.0, 0.25, 0.05);
            assert_eq!(all, c.sweep_run(&path, 0..1999, 2.0, axis, profile, 20.0, 1.75, 0.05));
            assert!(all.is_some_and(|h| (1233..=1234).contains(&h.segment)));
        }
        let flag = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(true));
        let _scope = crate::cam::cancel::scope(Some(flag));
        let stopped = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| c.sweep(&path, 0..1999, 2.0, axis, RemovalProfile::FlatEnd, 20.0, 0.25, 0.05)));
        assert!(stopped.is_err_and(|e| crate::cam::cancel::is_cancelled(e.as_ref())));
    }

    /// Closed box as triangles (outward winding).
    fn box_tris(a: DVec3, b: DVec3) -> Vec<[DVec3; 3]> {
        let c = |x: bool, y: bool, z: bool| {
            dvec3(if x { b.x } else { a.x }, if y { b.y } else { a.y }, if z { b.z } else { a.z })
        };
        let quads = [
            [c(false, false, true), c(true, false, true), c(true, true, true), c(false, true, true)],
            [c(false, true, false), c(true, true, false), c(true, false, false), c(false, false, false)],
            [c(false, false, false), c(true, false, false), c(true, false, true), c(false, false, true)],
            [c(true, true, false), c(false, true, false), c(false, true, true), c(true, true, true)],
            [c(true, false, false), c(true, true, false), c(true, true, true), c(true, false, true)],
            [c(false, true, false), c(false, false, false), c(false, false, true), c(false, true, true)],
        ];
        let mut t = Vec::new();
        for q in quads {
            t.push([q[0], q[1], q[2]]);
            t.push([q[0], q[2], q[3]]);
        }
        t
    }

    /// Plate with a vertical cylindrical hole (polygon of `n` chords) —
    /// approximated as a ring of boxes between the chord polygon and the plate.
    fn plate_with_hole(cx: f64, cy: f64, r: f64, n: usize) -> Vec<[DVec3; 3]> {
        // Top / bottom fans around the hole polygon to the square plate
        // border, plus the chord walls of the hole and the plate sides.
        let (z0, z1) = (0.0, 10.0);
        let (x0, y0, x1, y1) = (cx - 20.0, cy - 20.0, cx + 20.0, cy + 20.0);
        let ring: Vec<DVec3> = (0..n)
            .map(|i| {
                let a = i as f64 * std::f64::consts::TAU / n as f64;
                dvec3(cx + r * a.cos(), cy + r * a.sin(), 0.0)
            })
            .collect();
        let border = |a: f64| {
            // Point on the plate border along direction a.
            let (dx, dy) = (a.cos(), a.sin());
            let t = (20.0 / dx.abs().max(1e-12)).min(20.0 / dy.abs().max(1e-12));
            dvec3(cx + dx * t, cy + dy * t, 0.0)
        };
        let mut tris = Vec::new();
        let m = 4 * n;
        for i in 0..m {
            let a0 = i as f64 * std::f64::consts::TAU / m as f64;
            let a1 = (i + 1) as f64 * std::f64::consts::TAU / m as f64;
            // Hole point for this wedge (nearest polygon vertex projection).
            let hp = |a: f64| {
                let k = (a / (std::f64::consts::TAU / n as f64)).floor() as usize % n;
                let (p, q) = (ring[k], ring[(k + 1) % n]);
                // Intersection of ray from centre at angle a with chord p→q.
                let d = dvec3(a.cos(), a.sin(), 0.0);
                let e = q - p;
                let den = d.x * e.y - d.y * e.x;
                let s = ((p.x - cx) * e.y - (p.y - cy) * e.x) / den;
                dvec3(cx + d.x * s, cy + d.y * s, 0.0)
            };
            let (h0, h1, b0, b1) = (hp(a0), hp(a1), border(a0), border(a1));
            for z in [z0, z1] {
                let up = z == z1;
                let (p0, p1, q0, q1) = (
                    h0 + DVec3::Z * z,
                    h1 + DVec3::Z * z,
                    b0 + DVec3::Z * z,
                    b1 + DVec3::Z * z,
                );
                if up {
                    tris.push([p0, q0, q1]);
                    tris.push([p0, q1, p1]);
                } else {
                    tris.push([p0, q1, q0]);
                    tris.push([p0, p1, q1]);
                }
            }
        }
        let _ = (x0, y0, x1, y1);
        tris
    }

    fn line(a: DVec3, b: DVec3) -> Toolpath {
        Toolpath::new(
            ToolpathId(1),
            "t",
            vec![ToolpathPoint::xyz(a, MotionType::Feed), ToolpathPoint::xyz(b, MotionType::Feed)],
        )
    }

    fn checker(tris: &[[DVec3; 3]]) -> PartGougeChecker {
        let win = Aabb {
            min: dvec3(-40.0, -40.0, -5.0),
            max: dvec3(60.0, 60.0, 30.0),
        };
        PartGougeChecker::from_triangles(tris, &win, PART_RAY_SPACING_MM).unwrap()
    }

    #[test]
    fn m47_detects_cut_into_part_and_passes_finish_cuts() {
        let c = checker(&box_tris(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 30.0, 20.0)));
        let flat = RemovalProfile::FlatEnd;
        // 1 mm below the top across the part: gouge.
        let h = c.check(&line(dvec3(-10.0, 15.0, 19.0), dvec3(50.0, 15.0, 19.0)), 5.0, DVec3::Z, flat, 20.0);
        assert!(h.as_ref().is_some_and(|h| (h.depth - 1.0).abs() < 0.06), "{h:?}");
        // Facing exactly on the top: no gouge.
        assert!(c.check(&line(dvec3(-10.0, 15.0, 20.0), dvec3(50.0, 15.0, 20.0)), 5.0, DVec3::Z, flat, 20.0).is_none());
        // Side wall finish at exactly R outside the wall: no gouge.
        assert!(c.check(&line(dvec3(-5.0, -5.0, 2.0), dvec3(-5.0, 35.0, 2.0)), 5.0, DVec3::Z, flat, 20.0).is_none());
        // 0.5 mm into the wall: gouge (beyond the lateral tolerance).
        assert!(c.check(&line(dvec3(-4.5, -5.0, 2.0), dvec3(-4.5, 35.0, 2.0)), 5.0, DVec3::Z, flat, 20.0).is_some());
        // Ball nose 1 mm into the top: gouge.
        assert!(c.check(&line(dvec3(-10.0, 15.0, 19.0), dvec3(50.0, 15.0, 19.0)), 3.0, DVec3::Z, RemovalProfile::BallNose, 12.0).is_some());
    }

    /// A ball running down into the top (2026-12-15): the deepest place with
    /// the tool's own depth, not where the ramp begins to count.
    #[test]
    fn the_deepest_place_is_reported() {
        let c = checker(&box_tris(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 30.0, 20.0)));
        let p = Toolpath::new(
            ToolpathId(1),
            "t",
            [dvec3(5.0, 15.0, 20.5), dvec3(20.0, 15.0, 19.69), dvec3(30.0, 15.0, 19.54), dvec3(30.0, 15.0, 25.0)]
                .iter()
                .map(|p| ToolpathPoint::xyz(*p, MotionType::Feed))
                .collect(),
        );
        let h = c.check(&p, 5.0, DVec3::Z, RemovalProfile::BallNose, 20.0).expect("cuts in");
        assert!((h.depth - 0.46).abs() < 0.02, "{h:?}");
        assert!((h.at.x - 30.0).abs() < 0.6, "{h:?}");
    }

    /// The ball's tip gets the axial tolerance only, upright and tilted
    /// (2026-12-15: 0.16 mm into a floor went unseen); its flank keeps the
    /// lateral one, on the surface it is clear.
    #[test]
    fn a_ball_is_judged_at_its_tip_like_the_other_tools() {
        let c = checker(&box_tris(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 30.0, 20.0)));
        let ball = RemovalProfile::BallNose;
        for r in [1.5, 5.0, 10.0] {
            for deg in [0.0_f64, 10.0, 30.0, 60.0] {
                let axis = dvec3(deg.to_radians().sin(), 0.0, deg.to_radians().cos());
                // Lowest point of the ball `z` above the top.
                let at = |z: f64| {
                    let tip = |x: f64| dvec3(x, 15.0, 20.0 + z + r) - axis * r;
                    c.check(&line(tip(15.0), tip(25.0)), r, axis, ball, 4.0 * r)
                };
                assert!(at(0.0).is_none(), "R{r} {deg} deg on the top: {:?}", at(0.0));
                // The lateral tolerance counts with its share: by the tilt,
                // and by the curve of a small ball (the nearest ray ≤ 0.36 mm
                // beside the tip, plus the tolerance).
                let deep = 0.07 + 0.61 * 0.61 / (2.0 * r) + 0.25 * deg.to_radians().sin();
                assert!(at(-deep).is_some(), "R{r} {deg} deg, {deep:.2} mm deep");
            }
            // Flank along the +X wall, 0.2 and 0.6 mm into it (the nearest
            // ray is 0.25 mm inside, on top of the tolerance).
            let wall = |e: f64| line(dvec3(40.0 + r - e, 5.0, 2.0), dvec3(40.0 + r - e, 25.0, 2.0));
            assert!(c.check(&wall(0.2), r, DVec3::Z, ball, 4.0 * r).is_none());
            assert!(c.check(&wall(0.6), r, DVec3::Z, ball, 4.0 * r).is_some());
        }
    }

    #[test]
    fn m47_round_wall_tessellation_is_not_a_gouge() {
        // Hole R 10 meshed with 24 chords (sagitta 0.086 mm); Ø10 tool runs the
        // true circle at radius 5 from the wall.
        let tris = plate_with_hole(10.0, 10.0, 10.0, 24);
        let c = checker(&tris);
        let mut pts = Vec::new();
        for i in 0..=96 {
            let a = i as f64 * std::f64::consts::TAU / 96.0;
            pts.push(ToolpathPoint::xyz(dvec3(10.0 + 5.0 * a.cos(), 10.0 + 5.0 * a.sin(), 2.0), MotionType::Feed));
        }
        let ring = Toolpath::new(crate::scene::object_id::ToolpathId(2), "ring", pts.clone());
        assert!(c.check(&ring, 5.0, DVec3::Z, RemovalProfile::FlatEnd, 20.0).is_none());
        // 0.5 mm into the wall: gouge.
        let over: Vec<_> = pts
            .iter()
            .map(|p| {
                let d = (p.position - dvec3(10.0, 10.0, 2.0)).normalize();
                ToolpathPoint::xyz(dvec3(10.0, 10.0, 2.0) + d * 5.5, MotionType::Feed)
            })
            .collect();
        let over = Toolpath::new(crate::scene::object_id::ToolpathId(3), "over", over);
        assert!(c.check(&over, 5.0, DVec3::Z, RemovalProfile::FlatEnd, 20.0).is_some());
    }

    #[test]
    fn m47_tilted_axis_gouge() {
        let c = checker(&box_tris(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 30.0, 20.0)));
        // Axis tilted 30° in XZ; tip 0.5 mm below the top: gouge.
        let axis = dvec3(0.5, 0.0, 0.866_025_403_784_438_6);
        let p = line(dvec3(10.0, 15.0, 19.5), dvec3(30.0, 15.0, 19.5));
        assert!(c.check(&p, 4.0, axis, RemovalProfile::FlatEnd, 15.0).is_some());
        // Tip 1 mm above the top: the tilted end face's rim dips R·sin30° = 2 mm
        // below the tip → 1 mm into the part: gouge.
        let q = line(dvec3(10.0, 15.0, 21.0), dvec3(30.0, 15.0, 21.0));
        assert!(c.check(&q, 4.0, axis, RemovalProfile::FlatEnd, 15.0).is_some());
        // Tip 3 mm above: rim 1 mm above the top: no gouge.
        let q = line(dvec3(10.0, 15.0, 23.0), dvec3(30.0, 15.0, 23.0));
        assert!(c.check(&q, 4.0, axis, RemovalProfile::FlatEnd, 15.0).is_none());
    }
}

#[cfg(test)]
mod chamfer_tests {
    use super::*;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::toolpath::{MotionType, ToolpathPoint};
    use crate::scene::object_id::ToolpathId;
    use glam::dvec3;

    fn box_checker() -> PartGougeChecker {
        let (a, b) = (dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let c = |x: bool, y: bool, z: bool| dvec3(if x { b.x } else { a.x }, if y { b.y } else { a.y }, if z { b.z } else { a.z });
        let quads = [
            [c(false, false, true), c(true, false, true), c(true, true, true), c(false, true, true)],
            [c(false, true, false), c(true, true, false), c(true, false, false), c(false, false, false)],
            [c(false, false, false), c(true, false, false), c(true, false, true), c(false, false, true)],
            [c(true, true, false), c(false, true, false), c(false, true, true), c(true, true, true)],
            [c(true, false, false), c(true, true, false), c(true, true, true), c(true, false, true)],
            [c(false, true, false), c(false, false, false), c(false, false, true), c(false, true, true)],
        ];
        let mut t = Vec::new();
        for q in quads {
            t.push([q[0], q[1], q[2]]);
            t.push([q[0], q[2], q[3]]);
        }
        let win = Aabb { min: dvec3(-40.0, -40.0, -5.0), max: dvec3(60.0, 60.0, 30.0) };
        PartGougeChecker::from_triangles(&t, &win, PART_RAY_SPACING_MM).unwrap()
    }

    pub(super) fn box_checker_pub() -> PartGougeChecker {
        box_checker()
    }

    fn pass(x: f64, z: f64) -> Toolpath {
        Toolpath::new(
            ToolpathId(1),
            "f",
            vec![
                ToolpathPoint::xyz(dvec3(x, 2.0, z), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(x, 18.0, z), MotionType::Feed),
            ],
        )
    }

    /// A tilted 90° cone (axis 45° between +X and +Z, as in a 3+1 rotary
    /// position, 2026-12-06) over the +X top edge of the box: its flanks run
    /// along the top and the side face — no part violation; pushed into the
    /// edge it is one. (The case a full cylinder refused wrongly — a cone in
    /// a narrow groove — is `engraved_cylinder_with_taper_mill_and_engraving_point`.)
    #[test]
    fn tilted_cone_is_checked_as_a_cone() {
        let c = box_checker();
        let axis = dvec3(1.0, 0.0, 1.0).normalize();
        let cone = RemovalProfile::cone(45.0, 0.0);
        let at = |d: f64| {
            let tip = dvec3(20.0, 0.0, 10.0) + axis * d;
            Toolpath::new(
                ToolpathId(1),
                "f",
                vec![
                    ToolpathPoint::xyz(tip + dvec3(0.0, 2.0, 0.0), MotionType::Feed),
                    ToolpathPoint::xyz(tip + dvec3(0.0, 18.0, 0.0), MotionType::Feed),
                ],
            )
        };
        assert!(c.check(&at(0.3), 3.0, axis, cone, 6.0).is_none(), "cone clear of the edge");
        assert!(c.check(&at(-0.8), 3.0, axis, cone, 6.0).is_some(), "cone pushed into the edge");
    }

    /// 90° chamfer mill (pointed, Ø6) along the +X edge of a 20×20×10 box:
    /// b 1.0, e 0.5 → axis 0.5 beside the edge, tip 1.5 below. On the sharp
    /// model it is a part violation (a chamfer well above the 0.25 mm lateral
    /// tolerance); with the planned chamfer exempt it is none — and one
    /// 0.6 mm deeper than planned is still found.
    #[test]
    fn planned_chamfer_is_exempt_a_deeper_one_is_not() {
        let c = box_checker();
        let cone = RemovalProfile::cone(45.0, 0.0);
        let planned = pass(20.5, 8.5);
        assert!(c.check(&planned, 3.0, DVec3::Z, cone, 6.0).is_some(), "sharp model: the chamfer cuts it");
        let edge = [dvec3(0.0, 0.0, 10.0), dvec3(20.0, 0.0, 10.0), dvec3(20.0, 20.0, 10.0), dvec3(0.0, 20.0, 10.0)];
        let ex = c.without_chamfer(&edge, true, false, 1.0, 1.0);
        assert!(ex.check(&planned, 3.0, DVec3::Z, cone, 6.0).is_none());
        assert!(ex.check(&pass(20.5, 7.9), 3.0, DVec3::Z, cone, 6.0).is_some(), "deeper chamfer found");
        // As a flat disk of Ø6 the same pass would cut a step into the wall.
        assert!(ex.check(&planned, 3.0, DVec3::Z, RemovalProfile::FlatEnd, 6.0).is_some());
    }

    /// Open edge chain: only the +X edge (part on its right, run −Y). The
    /// pass along it, run out past both corners, is exempt; the same chamfer
    /// on the +Y edge (not chosen) is still found.
    #[test]
    fn open_chamfer_exempts_only_its_edge() {
        let c = box_checker();
        let cone = RemovalProfile::cone(45.0, 0.0);
        let edge = [dvec3(20.0, 20.0, 10.0), dvec3(20.0, 0.0, 10.0)];
        let ex = c.without_chamfer(&edge, true, true, 1.0, 1.0);
        let run_out = Toolpath::new(
            ToolpathId(1),
            "f",
            vec![
                ToolpathPoint::xyz(dvec3(20.5, 25.0, 8.5), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(20.5, -5.0, 8.5), MotionType::Feed),
            ],
        );
        assert!(c.check(&run_out, 3.0, DVec3::Z, cone, 6.0).is_some());
        assert!(ex.check(&run_out, 3.0, DVec3::Z, cone, 6.0).is_none());
        let other = Toolpath::new(
            ToolpathId(1),
            "f",
            vec![
                ToolpathPoint::xyz(dvec3(2.0, 20.5, 8.5), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(18.0, 20.5, 8.5), MotionType::Feed),
            ],
        );
        assert!(ex.check(&other, 3.0, DVec3::Z, cone, 6.0).is_some(), "+Y edge not chosen");
        // The wrong side (chain run +Y: part on its left) exempts nothing there.
        let flipped = c.without_chamfer(&[edge[1], edge[0]], true, true, 1.0, 1.0);
        assert!(flipped.check(&run_out, 3.0, DVec3::Z, cone, 6.0).is_some());
    }
}

#[cfg(test)]
mod thread_ring_tests {
    use super::*;
    use crate::cam::thread::ThreadRingZone;
    use glam::dvec3;

    /// Internal thread zone r 3…4 about (10,10) in a 20×20×10 block: in the
    /// part check a ray up to the lateral tolerance inside the core hole wall
    /// is exempt (the mesh meets a round wall on chords inside it), one
    /// further in is kept; an external zone gets no such slack (accepted
    /// 2026-12-04).
    #[test]
    fn internal_ring_starts_the_chord_tolerance_inside_the_wall() {
        let c = super::chamfer_tests::box_checker_pub();
        let zone = |internal| ThreadRingZone {
            c: dvec3(10.0, 10.0, 10.0),
            r_in: 3.0,
            r_out: 4.0,
            taper_in: 0.0,
            taper_out: 0.0,
            z_lo: 0.0,
            z_hi: 10.5,
            internal,
        };
        let rays_in = |ch: &PartGougeChecker, lo: f64, hi: f64| {
            let mut v = Vec::new();
            for iy in 0..ch.ny {
                for ix in 0..ch.nx {
                    let (x, y) = ch.ray_xy(ix, iy);
                    let d = (x - 10.0).hypot(y - 10.0);
                    if d > lo && d < hi {
                        v.push(ch.rays[ix + iy * ch.nx].clone().unwrap_or_default());
                    }
                }
            }
            v
        };
        let ex = c.without_ring(&zone(true));
        let near = rays_in(&ex, 2.80, 2.95);
        assert!(!near.is_empty() && near.iter().all(|col| col.is_empty()), "{near:?}");
        let deeper = rays_in(&ex, 2.3, 2.7);
        assert!(!deeper.is_empty() && deeper.iter().all(|col| !col.is_empty()), "{deeper:?}");
        let ext = c.without_ring(&zone(false));
        assert!(rays_in(&ext, 2.80, 2.95).iter().all(|col| !col.is_empty()));
    }
}

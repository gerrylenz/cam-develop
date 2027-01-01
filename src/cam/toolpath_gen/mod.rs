//! Phase-9: 2.5D toolpath generation from [`ToolpathJobSpec`].
//!
//! Strategies: zigzag (face/pocket), contour, slot pass, peck/helix drill.
//! Paths are emitted in CAD world coordinates for the existing playback/stock pipeline.

pub(crate) mod adaptive_core;
pub(crate) mod adaptive;
pub(crate) mod engraving;
use crate::geometry::portable::PlaneLength;
pub(crate) use engraving::axis_distances as engraving_axis_distances;
pub(crate) mod keepout;
pub(crate) mod links;
pub(crate) mod poly_offset;
pub(crate) mod cam_region;
pub(crate) mod region;
pub(crate) mod rough3d;
pub(crate) mod side_facing;
pub(crate) mod vcarve;
mod detour;
mod wrapping;
pub(crate) use wrapping::wrapped_floor_for;
pub mod profile_turning;
pub mod rotary_mesh;
mod strategies;
mod inner_edges;
pub(crate) mod corners;
mod relief;
pub(crate) use inner_edges::length_on as inner_edge_length;
pub(crate) use relief::{REST_MIN_MM, cone_ridge, cone_stepover, finishing_cutter};
mod relief_outline;

pub(crate) use region::{
    feature_silhouette_cut_xy, offset_region, polygon_aabb, stock_silhouette_cut_xy,
};

/// Phase 13.13 — Contour rest prep reuses planner parallel offset (no centroid shrink).
use crate::geometry::polygon;
pub use poly_offset::{offset_closed_xy_inward_multi_miter, offset_closed_xy_multi};
#[cfg(test)]
pub use poly_offset::offset_closed_xy_inward_multi;

use crate::cam::feature::FeatureKind;
use crate::cam::heightfield::HeightField;
use crate::cam::operations::{LeadStrategy, OperationKind};
use crate::cam::toolpath::{MotionType, SpindleState, Toolpath, ToolpathPoint};
use crate::cam::toolpath_job::ToolpathJobSpec;
use crate::scene::object_id::ToolpathId;
use glam::DVec3;
use strategies::{
    AdaptiveHfMode, adaptive_clear_engaged, adaptive_clear_trochoid_ex, adaptive_profile_engaged,
    helix_bore, center_blocked_by_island, contour_pass, drill_peck, ream_pass, center_pass, tap_pass, thread_mill,
    chamfer_pass, face_milling, floor_origin_axial_range, helix_entry, pocket_clear, ramp_entry,
    slot_pass, stock_clear_islands_adaptive, stock_clear_zigzag, uses_floor_origin_axial,
};

pub use strategies::{
    AdaptiveHfMode as AdaptiveRestHfMode, HELIX_BORE_MIN_RING_SHARE, PocketPathMode,
    reset_adaptive_hf_stats, take_adaptive_hf_stats,
};
pub(crate) use strategies::uses_floor_origin_axial as floor_origin_job;

#[derive(Debug, Clone)]
pub enum ToolpathGenError {
    InvalidGeometry,
    InvalidContour(String),
    EmptyPath,
    KeepOutCollision(String),
}

impl std::fmt::Display for ToolpathGenError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidGeometry => f.write_str(t!("toolpath_gen.err.invalid_geometry")),
            Self::InvalidContour(m) => f.write_str(m),
            Self::EmptyPath => f.write_str(t!("toolpath_gen.err.empty")),
            Self::KeepOutCollision(m) => f.write_str(&t!("toolpath_gen.err.keepout", m = m)),
        }
    }
}

impl std::error::Error for ToolpathGenError {}

pub use crate::cam::cut_frame::CutFrame;

/// Cut approach for a job: prefer feature orientation for planar facing when set.
///
/// Phase 6: local +Z follows the **feature normal** (via `job.approach`, which the
/// planner sets to `feature.orientation` for Face/Stock/Adaptive on PlanarFace).
/// Phase 9: Pocket/Contour use feature orientation; Slot uses the floor plane from
/// the boundary wire when orientation stores the length direction.
pub fn cut_approach_for_job(job: &ToolpathJobSpec) -> DVec3 {
    let a = job.approach.normalize_or_zero();
    let n = job.feature.orientation.normalize_or_zero();
    if matches!(
        job.operation_kind,
        OperationKind::FaceMilling | OperationKind::StockClearing | OperationKind::AdaptiveClearing
    ) && matches!(job.feature.kind, FeatureKind::PlanarFace)
        && n.length_squared() > 1e-12
    {
        // Prefer orientation when approach is missing or clearly flipped vs the face.
        if a.length_squared() < 1e-12 || a.dot(n) < 0.5 {
            return n;
        }
    }
    if matches!(
        job.operation_kind,
        OperationKind::PocketMilling | OperationKind::ContourMilling
    ) && n.length_squared() > 1e-12
        && (a.length_squared() < 1e-12 || a.dot(n) < 0.5)
    {
        return n;
    }
    if matches!(job.operation_kind, OperationKind::SlotMilling) {
        if let Some(pn) = crate::cam::feature_recognition::wire_poly::plane_normal_from_polyline(
            &job.feature.boundary_polyline,
        ) {
            let pn = if a.length_squared() > 1e-12 && a.dot(pn) < 0.0 {
                -pn
            } else if a.length_squared() < 1e-12 && pn.z < 0.0 {
                -pn
            } else {
                pn
            };
            if a.length_squared() < 1e-12 || a.dot(pn) < 0.5 {
                return pn;
            }
        }
    }
    if a.length_squared() > 1e-12 {
        a
    } else if n.length_squared() > 1e-12 {
        n
    } else {
        DVec3::Z
    }
}

/// CutFrame origin on the real contour when a wire exists.
///
/// An axis-aligned bounding box of a tilted face sticks out of the plane.
/// Using that box's support point as the origin lifts the whole toolpath off
/// the face. The wire centroid stays on the surface. Without a wire, the
/// AABB support remains only a coarse fallback.
pub fn cut_frame_for_job(job: &ToolpathJobSpec) -> CutFrame {
    let z = cut_approach_for_job(job);
    let origin = contour_origin(job, z);
    CutFrame::from_approach(origin, z)
}

fn contour_origin(job: &ToolpathJobSpec, z: DVec3) -> DVec3 {
    let poly = &job.feature.boundary_polyline;
    if poly.len() >= 3 {
        let closed = poly.len() > 3 && (poly[0] - poly[poly.len() - 1]).length() < 1e-3;
        let n = if closed { poly.len() - 1 } else { poly.len() };
        let avg = poly.iter().take(n).fold(DVec3::ZERO, |a, p| a + *p) / n as f64;
        // M45: centre of the wire's in-plane extent. `half_extents` measures
        // the extent symmetrically about the origin; the vertex mean drifts
        // towards densely sampled arcs (one round slot end: 12.9 mm off).
        let f = CutFrame::from_approach(avg, z);
        let (mut x0, mut x1, mut y0, mut y1) =
            (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        for p in poly.iter().take(n) {
            let (x, y) = f.local_xy(*p);
            if x.is_finite() && y.is_finite() {
                x0 = x0.min(x);
                x1 = x1.max(x);
                y0 = y0.min(y);
                y1 = y1.max(y);
            }
        }
        if x0.is_finite() && y0.is_finite() {
            return f.world(DVec3::new(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.0));
        }
        return avg;
    }
    if let Some(bb) = job.feature.bounds {
        let c = bb.center();
        let half = bb.size() * 0.5;
        let top_offset = half.x * z.x.abs() + half.y * z.y.abs() + half.z * z.z.abs();
        return c + z * top_offset;
    }
    job.feature.position
}

/// Chord error of the circles and helices in the paths [mm]: the arc
/// output (`arc_fit`) writes them as G2 / G3 only within its sagitta
/// tolerance (0.005 mm), so they are tessellated finer than that.
pub(crate) const CIRCLE_SAGITTA_MM: f64 = 0.004;

/// Chords for `sweep` [rad] on radius `r` with at most
/// [`CIRCLE_SAGITTA_MM`] chord error; at least `min`.
pub(crate) fn circle_steps(r: f64, sweep: f64, min: usize) -> usize {
    let r = r.abs();
    let step = if r <= 0.5 * CIRCLE_SAGITTA_MM { std::f64::consts::PI } else { 2.0 * (1.0 - CIRCLE_SAGITTA_MM / r).acos() };
    ((sweep.abs() / step).ceil() as usize).clamp(min.max(1), 200_000)
}

#[derive(Debug)]
pub(crate) struct PathBuilder {
    pub(crate) points: Vec<ToolpathPoint>,
    feed: f64,
    spindle: f64,
    tool_number: Option<u32>,
    pub(crate) frame: CutFrame,
    /// M73 — ramp / helix slope override of the operation.
    ramp_slope: Option<f64>,
    /// M73 — inside an entry: feeds are tagged `MoveRole::Plunge` (entry feed).
    in_entry: bool,
    /// M81 — cutter radius (centre-feed correction of circular moves).
    tool_r: f64,
    /// M81 — factor on the feed of the following feeds (tool-centre feed of
    /// circular interpolation, (Dh − Dc)/Dh); 1 = programmed feed.
    feed_scale: f64,
    /// Notes for the operation (see [`Toolpath::notes`]).
    pub(crate) notes: Vec<String>,
    /// Spindle direction of the following points (tapping reverses it).
    spindle_dir: SpindleState,
    /// Path of the clearing before the wall passes of a pocket (world), when
    /// it is known.
    pub(crate) cleared: Option<Vec<DVec3>>,
}

impl PathBuilder {
    fn new(job: &ToolpathJobSpec, frame: CutFrame) -> Self {
        Self {
            points: Vec::new(),
            feed: job.feed_rate.max(1.0),
            spindle: job.spindle_rpm.max(0.0),
            tool_number: job.tool.pocket,
            frame,
            // M81: the tool's maximum ramping angle (data sheet / assumption);
            // an own, flatter operation slope is kept.
            ramp_slope: Some(crate::cam::entry_calc::effective_entry_slope(job.entry.slope, &job.tool).0),
            in_entry: false,
            tool_r: (job.tool.diameter * 0.5).max(0.0),
            feed_scale: 1.0,
            notes: Vec::new(),
            spindle_dir: SpindleState::Cw,
            cleared: None,
        }
    }

    /// Spindle direction of the following points.
    pub(crate) fn set_spindle_dir(&mut self, dir: SpindleState) {
        self.spindle_dir = dir;
    }

    /// Feed of the following feed moves [mm/min] (tapping: rpm × pitch).
    pub(crate) fn set_feed(&mut self, feed: f64) {
        self.feed = feed;
    }

    /// Spindle speed of the path [1/min].
    pub(crate) fn spindle_rpm(&self) -> f64 {
        self.spindle
    }

    /// M73 — ramp / helix slope: the operation's own value, else `default`.
    pub(crate) fn slope_or(&self, default: f64) -> f64 {
        self.ramp_slope.unwrap_or(default)
    }

    /// M73 — feeds until [`Self::end_entry`] are entry moves (entry feed).
    pub(crate) fn begin_entry(&mut self) {
        self.in_entry = true;
    }

    pub(crate) fn end_entry(&mut self) {
        self.in_entry = false;
    }

    /// Feed factor for the following feeds (tool-centre feed of a cut whose
    /// edge runs on another radius), until [`Self::end_circle`].
    pub(crate) fn set_feed_scale(&mut self, f: f64) {
        self.feed_scale = f.max(0.05);
    }

    /// M81 — feeds on a tool-centre circle of radius `path_r` run at the
    /// tool-centre feed F·(Dh − Dc)/Dh until [`Self::end_circle`].
    pub(crate) fn begin_circle(&mut self, path_r: f64) {
        self.feed_scale = crate::cam::entry_calc::centre_feed_factor_r(path_r, self.tool_r).max(0.05);
    }

    pub(crate) fn end_circle(&mut self) {
        self.feed_scale = 1.0;
    }

    fn push_local(&mut self, local: DVec3, motion: MotionType) {
        self.push_local_role(local, motion, crate::cam::toolpath::MoveRole::Unspecified);
    }

    /// Push a point with an explicit semantic [`crate::cam::toolpath::MoveRole`].
    pub(crate) fn push_local_role(
        &mut self,
        local: DVec3,
        motion: MotionType,
        role: crate::cam::toolpath::MoveRole,
    ) {
        let pos = self.frame.world(local);
        let role = if self.in_entry
            && motion == MotionType::Feed
            && role == crate::cam::toolpath::MoveRole::Unspecified
        {
            crate::cam::toolpath::MoveRole::Plunge
        } else {
            role
        };
        let mut pt = ToolpathPoint::xyz(pos, motion)
            .with_spindle(self.spindle_dir)
            .with_tool(self.tool_number)
            .with_role(role);
        if motion == MotionType::Feed {
            pt = pt.with_rates(Some(self.feed * self.feed_scale), Some(self.spindle));
        } else {
            pt = pt.with_rates(None, Some(self.spindle));
        }
        // Dedup near-identical consecutive points.
        if let Some(last) = self.points.last() {
            if (last.position - pos).length() < 1e-6 && last.motion == motion {
                return;
            }
        }
        self.points.push(pt);
    }

    pub fn rapid_local(&mut self, local: DVec3) {
        self.push_local(local, MotionType::Rapid);
    }

    /// Current tool position in CutFrame coordinates (None before the first point).
    pub(crate) fn last_local(&self) -> Option<DVec3> {
        self.points.last().map(|p| {
            let d = p.position - self.frame.origin;
            DVec3::new(
                d.dot(self.frame.x),
                d.dot(self.frame.y),
                d.dot(self.frame.z),
            )
        })
    }

    pub fn feed_local(&mut self, local: DVec3) {
        self.push_local(local, MotionType::Feed);
    }

    /// Retract at current XY to `retract_z`, then rapid to `(x,y,retract_z)` (no diagonal through keep-outs).
    pub fn rapid_clear_xy(&mut self, x: f64, y: f64, retract_z: f64) {
        if let Some(last) = self.points.last() {
            let d = last.position - self.frame.origin;
            let lx = d.dot(self.frame.x);
            let ly = d.dot(self.frame.y);
            let lz = d.dot(self.frame.z);
            if lz < retract_z - 1e-6 {
                self.rapid_local(DVec3::new(lx, ly, retract_z));
            }
            if (lx - x).plane_len(ly - y) > 1e-6 {
                self.rapid_local(DVec3::new(x, y, retract_z));
            }
        } else {
            self.rapid_local(DVec3::new(x, y, retract_z));
        }
    }

    fn finish(self, id: ToolpathId, name: impl Into<String>) -> Result<Toolpath, ToolpathGenError> {
        if self.points.len() < 2 {
            return Err(ToolpathGenError::EmptyPath);
        }
        let mut tp = Toolpath::new(id, name, self.points);
        tp.notes = self.notes;
        Ok(tp)
    }
}

/// Half-extents in **cut-local XY** (mm), centered on the CutFrame origin.
///
/// Priority:
/// 1. Valid feature boundary polyline → AABB of points projected into CutFrame.
/// 2. Declared primary/secondary feature sizes.
/// 3. World AABB corners projected into CutFrame (scan/search only — not a contour).
///
/// A world AABB never replaces a valid contour for region generation; these
/// extents are only for coarse fallback rectangles and scan ranges.
pub(crate) fn half_extents(job: &ToolpathJobSpec, frame: &CutFrame) -> (f64, f64) {
    if let Some((hx, hy)) = half_extents_from_polyline(&job.feature.boundary_polyline, frame) {
        return (hx, hy);
    }
    let mut hx = job.feature.primary.max(0.0) * 0.5;
    let mut hy = job.feature.secondary.max(0.0) * 0.5;
    if hx > 1e-6 && hy > 1e-6 {
        return (hx, hy);
    }
    if let Some(bb) = job.feature.bounds {
        let (ax, ay) = half_extents_from_aabb_projected(&bb, frame);
        if hx < 1e-6 {
            hx = ax;
        }
        if hy < 1e-6 {
            hy = ay;
        }
    }
    if hx < 1e-6 {
        hx = 1.0;
    }
    if hy < 1e-6 {
        hy = 1.0;
    }
    (hx, hy)
}

fn half_extents_from_polyline(poly: &[DVec3], frame: &CutFrame) -> Option<(f64, f64)> {
    if poly.len() < 3 {
        return None;
    }
    let mut x0 = f64::INFINITY;
    let mut x1 = f64::NEG_INFINITY;
    let mut y0 = f64::INFINITY;
    let mut y1 = f64::NEG_INFINITY;
    let mut n = 0usize;
    for p in poly {
        let (x, y) = frame.local_xy(*p);
        if !x.is_finite() || !y.is_finite() {
            continue;
        }
        x0 = x0.min(x);
        x1 = x1.max(x);
        y0 = y0.min(y);
        y1 = y1.max(y);
        n += 1;
    }
    if n < 3 || !x0.is_finite() || x1 - x0 < 1e-9 || y1 - y0 < 1e-9 {
        return None;
    }
    // Half-size of projected AABB (not max-|coord| from origin alone).
    Some((((x1 - x0) * 0.5).max(1e-6), ((y1 - y0) * 0.5).max(1e-6)))
}

fn half_extents_from_aabb_projected(
    bb: &crate::geometry::bounding_box::Aabb,
    frame: &CutFrame,
) -> (f64, f64) {
    let corners = [
        DVec3::new(bb.min.x, bb.min.y, bb.min.z),
        DVec3::new(bb.min.x, bb.min.y, bb.max.z),
        DVec3::new(bb.min.x, bb.max.y, bb.min.z),
        DVec3::new(bb.min.x, bb.max.y, bb.max.z),
        DVec3::new(bb.max.x, bb.min.y, bb.min.z),
        DVec3::new(bb.max.x, bb.min.y, bb.max.z),
        DVec3::new(bb.max.x, bb.max.y, bb.min.z),
        DVec3::new(bb.max.x, bb.max.y, bb.max.z),
    ];
    let mut x0 = f64::INFINITY;
    let mut x1 = f64::NEG_INFINITY;
    let mut y0 = f64::INFINITY;
    let mut y1 = f64::NEG_INFINITY;
    for c in corners {
        let (x, y) = frame.local_xy(c);
        x0 = x0.min(x);
        x1 = x1.max(x);
        y0 = y0.min(y);
        y1 = y1.max(y);
    }
    (((x1 - x0) * 0.5).max(1e-6), ((y1 - y0) * 0.5).max(1e-6))
}

pub(crate) fn cut_depth(job: &ToolpathJobSpec) -> f64 {
    let d = if job.depth > 1e-6 {
        job.depth
    } else {
        job.feature.depth
    };
    d.max(0.0)
}

pub(crate) fn stepdown(job: &ToolpathJobSpec) -> f64 {
    if job.stepdown > 1e-6 {
        job.stepdown
    } else {
        1.0
    }
}

pub(crate) fn stepover(job: &ToolpathJobSpec) -> f64 {
    let so = if job.stepover > 1e-6 {
        job.stepover
    } else {
        (job.tool.diameter * 0.4).max(0.5)
    };
    so.max(0.1)
}

pub(crate) fn clearance(job: &ToolpathJobSpec) -> f64 {
    if job.clearance > 1e-6 {
        job.clearance
    } else {
        5.0
    }
}

pub(crate) fn tool_radius(job: &ToolpathJobSpec) -> f64 {
    (job.tool.diameter * 0.5).max(0.1)
}

/// Round stock: world points of a circumscribed 64-gon at its underside and
/// top (their hull holds the cylinder).
pub(crate) fn stock_round_points(job: &ToolpathJobSpec) -> Option<Vec<DVec3>> {
    let (cx, cy, r) = job.stock_round?;
    let bb = job.stock_aabb?;
    let n = 64;
    let rr = r / (std::f64::consts::PI / n as f64).cos();
    let mut out = Vec::with_capacity(2 * n);
    for k in 0..n {
        let a = 2.0 * std::f64::consts::PI * k as f64 / n as f64;
        for z in [bb.min.z, bb.max.z] {
            out.push(DVec3::new(cx + rr * a.cos(), cy + rr * a.sin(), z));
        }
    }
    Some(out)
}

/// Round stock: could a tool of `radius` at `tip` (axis `approach`, cutting
/// length `len`) touch the cylinder? Only the XY distance of its axis to the
/// stock axis counts (Z is the envelope's). No round stock: true.
pub(crate) fn within_round_stock(job_round: Option<(f64, f64, f64)>, tip: DVec3, approach: DVec3, len: f64, radius: f64) -> bool {
    let Some((cx, cy, r)) = job_round else {
        return true;
    };
    let top = tip + approach.normalize_or_zero() * len;
    let (ax, ay, dx, dy) = (tip.x, tip.y, top.x - tip.x, top.y - tip.y);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 1e-12 { (((cx - ax) * dx + (cy - ay) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (ax + t * dx - cx).plane_len(ay + t * dy - cy) <= r + radius + ENGAGE_EPS_MM
}

/// Stock top above the cut-plane origin along approach [mm]. Zero if no stock.
pub(crate) fn stock_overhang_local(job: &ToolpathJobSpec, frame: &CutFrame) -> f64 {
    let Some(bb) = job.stock_aabb else {
        return 0.0;
    };
    if let Some(pts) = stock_round_points(job) {
        let hi = pts
            .iter()
            .map(|c| (*c - frame.origin).dot(frame.z))
            .fold(f64::NEG_INFINITY, f64::max);
        return if hi.is_finite() { hi.max(0.0) } else { 0.0 };
    }
    let corners = [
        DVec3::new(bb.min.x, bb.min.y, bb.min.z),
        DVec3::new(bb.min.x, bb.min.y, bb.max.z),
        DVec3::new(bb.min.x, bb.max.y, bb.min.z),
        DVec3::new(bb.min.x, bb.max.y, bb.max.z),
        DVec3::new(bb.max.x, bb.min.y, bb.min.z),
        DVec3::new(bb.max.x, bb.min.y, bb.max.z),
        DVec3::new(bb.max.x, bb.max.y, bb.min.z),
        DVec3::new(bb.max.x, bb.max.y, bb.max.z),
    ];
    let hi = corners
        .iter()
        .map(|c| (*c - frame.origin).dot(frame.z))
        .fold(f64::NEG_INFINITY, f64::max);
    if hi.is_finite() { hi.max(0.0) } else { 0.0 }
}

/// Stock silhouette polygon in cut XY (convex hull of box corners — not AABB extremes alone).
pub(crate) fn stock_region_polygon(
    job: &ToolpathJobSpec,
    frame: &CutFrame,
) -> Option<Vec<(f64, f64)>> {
    let bb = job.stock_aabb.as_ref()?;
    // Round stock: the hull of its circle (both ends) in cut XY.
    if let Some(pts) = stock_round_points(job) {
        let uv: Vec<(f64, f64)> = pts
            .iter()
            .map(|c| {
                let d = *c - frame.origin;
                (d.dot(frame.x), d.dot(frame.y))
            })
            .collect();
        let poly = region::convex_hull_xy(&uv);
        return if poly.len() < 3 { None } else { Some(poly) };
    }
    let poly = stock_silhouette_cut_xy(bb, frame);
    if poly.len() < 3 { None } else { Some(poly) }
}

/// Planfräsen machining polygon: feature silhouette + lead (~+R tool-center). Stock not in XY.
pub(crate) fn face_region_polygon(job: &ToolpathJobSpec, frame: &CutFrame) -> Vec<(f64, f64)> {
    let (hx, hy) = half_extents(job, frame);
    let poly = feature_silhouette_cut_xy(
        job.feature.bounds.as_ref(),
        &job.feature.boundary_polyline,
        frame,
        hx,
        hy,
    );
    let lead = tool_radius(job);
    let grown = offset_region(&poly, lead);
    if grown.len() >= 3 { grown } else { poly }
}

/// Coarse scan AABB of the Face region (not the machining contour itself).
pub(crate) fn face_xy_tool_center_bounds(
    job: &ToolpathJobSpec,
    frame: &CutFrame,
) -> (f64, f64, f64, f64) {
    let poly = face_region_polygon(job, frame);
    polygon_aabb(&poly).unwrap_or_else(|| {
        let (hx, hy) = half_extents(job, frame);
        let r = tool_radius(job);
        (-hx - r, hx + r, -hy - r, hy + r)
    })
}

/// Coarse scan AABB of the Stock region (optional).
pub(crate) fn stock_xy_tool_center_bounds(
    job: &ToolpathJobSpec,
    frame: &CutFrame,
) -> Option<(f64, f64, f64, f64)> {
    polygon_aabb(&stock_region_polygon(job, frame)?)
}

use crate::geometry::tolerances::ENGAGE_EPS_MM;

/// Max spatial sample spacing along a feed segment [mm].
/// Scales with tool radius so long segments get proportionally more samples
/// (no fixed low sample-count ceiling that would coarsen spacing).
pub(crate) fn engagement_sample_step_mm(radius: f64) -> f64 {
    (0.5 * radius.max(0.1)).clamp(0.25, 1.0)
}

fn segment_sample_count(len: f64, radius: f64) -> usize {
    let ds = engagement_sample_step_mm(radius);
    let n = (len / ds).ceil() as usize;
    // Upper bound is only a runaway guard; step size remains ≤ ds for normal paths.
    n.clamp(2, 8192)
}

/// Material-contact probe for Face/StockClear feed filtering.
///
/// **Not** a full machine collision check and **not** an exact stock-removal simulation.
///
/// | Tool kind | Model used here | Confidence |
/// |-----------|-----------------|------------|
/// | `EndMill`, `FaceMill` | Finite cylinder: tip → tip+approach·flute_length, radius D/2 | Reliable for this filter |
/// | `BullNose` | Same cylinder (corner radius ignored) | Approximate |
/// | `BallMill` | Sphere of radius D/2 (tip = south pole); rest uses spherical HF surface | Reliable vs HF / AABB |
/// | `ChamferMill`, `TaperMill`, drills | Cylinder of radius D/2 × flute_length | Approximate only |
pub(crate) fn tool_engages_material(
    tip: DVec3,
    approach: DVec3,
    tool: &crate::cam::tool::CuttingToolSpec,
    stock: Option<&crate::geometry::bounding_box::Aabb>,
    rest: Option<&HeightField>,
) -> bool {
    use crate::cam::tool::ToolKind;
    let radius = (tool.diameter * 0.5).max(0.05);
    let axis = {
        let n = approach.normalize_or_zero();
        if n.length_squared() < 1e-12 {
            DVec3::Z
        } else {
            n
        }
    };
    let flute = tool.flute_length.max(radius * 0.25);
    let kind = tool.kind.normalize(tool.corner_radius);

    if matches!(kind, ToolKind::BallMill) {
        return engages_ball(tip, radius, stock, rest);
    }
    // Bull nose: its corner (the cylinder would touch with the corner's
    // empty edge — air counted as contact).
    if kind == ToolKind::BullNose && tool.corner_radius > 1e-6 {
        let rc = tool.corner_radius.min(radius);
        if let Some(hf) = rest {
            return remaining_stock_vs_profile(tip, radius, hf, crate::cam::heightfield::RemovalProfile::torus(rc));
        }
        let Some(bb) = stock else {
            return true;
        };
        let n = segment_sample_count(flute, radius);
        return (0..=n).any(|i| {
            let station = tip + axis * (i as f64 / n as f64) * flute;
            let q = DVec3::new(
                station.x.clamp(bb.min.x, bb.max.x),
                station.y.clamp(bb.min.y, bb.max.y),
                station.z.clamp(bb.min.z, bb.max.z),
            );
            point_in_bull_nose(q, tip, axis, radius, rc, flute)
        });
    }

    // Cylindrical cutting volume (flat / face / approx for others).
    engages_cylinder(tip, axis, radius, flute, stock, rest)
}

fn engages_ball(
    tip: DVec3,
    radius: f64,
    stock: Option<&crate::geometry::bounding_box::Aabb>,
    rest: Option<&HeightField>,
) -> bool {
    if let Some(hf) = rest {
        // Sphere vs remaining HF surface (not a flat disk).
        return remaining_stock_above_ball(tip, radius, hf);
    }
    match stock {
        Some(bb) => point_to_aabb_distance(tip, bb) <= radius + ENGAGE_EPS_MM,
        None => true,
    }
}

fn engages_cylinder(
    tip: DVec3,
    axis: DVec3,
    radius: f64,
    length: f64,
    stock: Option<&crate::geometry::bounding_box::Aabb>,
    rest: Option<&HeightField>,
) -> bool {
    if let Some(hf) = rest {
        // 2.5D rest: material left in the tip disk above tip Z (feature region already clips XY).
        let _ = (axis, length);
        return remaining_stock_above_tip(tip, radius, hf);
    }
    let n = segment_sample_count(length, radius);
    for i in 0..=n {
        let t = (i as f64 / n as f64) * length;
        let c = tip + axis * t;
        if let Some(bb) = stock {
            if cylinder_station_hits_aabb(tip, axis, c, radius, length, bb) {
                return true;
            }
        } else {
            return true;
        }
    }
    false
}

/// True when remaining HF top within the tool disk is still above tip Z (something left to cut).
///
/// Tip is **world**; samples are taken in the HeightField coordinate system
/// (CutFrame local when `hf.frame` is set, otherwise world XY/Z).
fn remaining_stock_above_tip(tip: DVec3, radius: f64, hf: &HeightField) -> bool {
    remaining_stock_vs_profile(
        tip,
        radius,
        hf,
        crate::cam::heightfield::RemovalProfile::FlatEnd,
    )
}

/// Remaining material above a ball-nose surface (tip = south pole, axis = field +Z).
fn remaining_stock_above_ball(tip: DVec3, radius: f64, hf: &HeightField) -> bool {
    remaining_stock_vs_profile(
        tip,
        radius,
        hf,
        crate::cam::heightfield::RemovalProfile::BallNose,
    )
}

fn remaining_stock_vs_profile(
    tip: DVec3,
    radius: f64,
    hf: &HeightField,
    profile: crate::cam::heightfield::RemovalProfile,
) -> bool {
    let tip_f = hf.world_tip_to_field(tip);
    let r = radius.max(0.05);
    let r2 = r * r;
    let n = 8usize;
    for i in 0..=n {
        for j in 0..=n {
            let u = (i as f64 / n as f64) * 2.0 - 1.0;
            let v = (j as f64 / n as f64) * 2.0 - 1.0;
            if u * u + v * v > 1.0 + 1e-9 {
                continue;
            }
            let x = tip_f.x + u * r;
            let y = tip_f.y + v * r;
            let d2 = (x - tip_f.x).powi(2) + (y - tip_f.y).powi(2);
            let z_tool = match profile {
                crate::cam::heightfield::RemovalProfile::FlatEnd => tip_f.z,
                crate::cam::heightfield::RemovalProfile::BallNose => {
                    tip_f.z + r - (r2 - d2).max(0.0).sqrt()
                }
                crate::cam::heightfield::RemovalProfile::Cone { .. } | crate::cam::heightfield::RemovalProfile::Centre { .. } => {
                    tip_f.z + profile.cone_shape().map_or(0.0, |c| c.height_at(d2.sqrt()))
                }
                crate::cam::heightfield::RemovalProfile::Torus { .. } => {
                    tip_f.z + profile.torus_shape().map_or(0.0, |t| t.height_at(d2.sqrt(), r))
                }
                crate::cam::heightfield::RemovalProfile::Unsupported => tip_f.z,
            };
            if let Some(top) = hf.sample_z(x, y) {
                if top > z_tool + ENGAGE_EPS_MM {
                    return true;
                }
            }
        }
    }
    false
}

/// True cylinder (no spherical end-cap below tip): material near station must lie
/// within axial range [0, length] along approach and within radius.
fn cylinder_station_hits_aabb(
    tip: DVec3,
    axis: DVec3,
    station: DVec3,
    radius: f64,
    length: f64,
    bb: &crate::geometry::bounding_box::Aabb,
) -> bool {
    if point_in_aabb(station, bb) {
        return true;
    }
    let q = DVec3::new(
        station.x.clamp(bb.min.x, bb.max.x),
        station.y.clamp(bb.min.y, bb.max.y),
        station.z.clamp(bb.min.z, bb.max.z),
    );
    point_in_finite_cylinder(q, tip, axis, radius, length)
}

fn point_in_finite_cylinder(p: DVec3, tip: DVec3, axis: DVec3, radius: f64, length: f64) -> bool {
    let d = p - tip;
    let t = d.dot(axis);
    if t < -ENGAGE_EPS_MM || t > length + ENGAGE_EPS_MM {
        return false;
    }
    let radial = (d - axis * t).length();
    radial <= radius + ENGAGE_EPS_MM
}

/// `p` inside a bull nose (radius `radius`, corner `rc`, cutting length
/// `length`) standing on `tip` along `axis`.
fn point_in_bull_nose(p: DVec3, tip: DVec3, axis: DVec3, radius: f64, rc: f64, length: f64) -> bool {
    let d = p - tip;
    let t = d.dot(axis);
    let radial = (d - axis * t).length();
    if t > length + ENGAGE_EPS_MM || radial > radius + ENGAGE_EPS_MM {
        return false;
    }
    t + ENGAGE_EPS_MM >= crate::cam::threed_finishing::top_map::profile_height(radial, radius, rc)
}

fn point_in_aabb(p: DVec3, bb: &crate::geometry::bounding_box::Aabb) -> bool {
    p.x >= bb.min.x - ENGAGE_EPS_MM
        && p.x <= bb.max.x + ENGAGE_EPS_MM
        && p.y >= bb.min.y - ENGAGE_EPS_MM
        && p.y <= bb.max.y + ENGAGE_EPS_MM
        && p.z >= bb.min.z - ENGAGE_EPS_MM
        && p.z <= bb.max.z + ENGAGE_EPS_MM
}

fn point_to_aabb_distance(p: DVec3, bb: &crate::geometry::bounding_box::Aabb) -> f64 {
    let q = DVec3::new(
        p.x.clamp(bb.min.x, bb.max.x),
        p.y.clamp(bb.min.y, bb.max.y),
        p.z.clamp(bb.min.z, bb.max.z),
    );
    (p - q).length()
}

#[cfg(test)]
/// Phase 14.33.3 — build Face zigzag points **before** engagement filtering.
pub(crate) fn face_zigzag_unfiltered(
    job: &ToolpathJobSpec,
) -> Result<Vec<ToolpathPoint>, ToolpathGenError> {
    face_zigzag_unfiltered_with_rest(job, None)
}

#[cfg(test)]
pub(crate) fn face_zigzag_unfiltered_with_rest(
    job: &ToolpathJobSpec,
    rest: Option<&HeightField>,
) -> Result<Vec<ToolpathPoint>, ToolpathGenError> {
    let frame = cut_frame_for_job(job);
    let mut b = PathBuilder::new(job, frame);
    face_milling(job, &mut b, rest)?;
    Ok(b.points)
}

/// Drop / trim Feed→Feed segments without material contact, then rebuild Rapids/plunges
/// so only safe links between remaining cutting runs remain.
///
/// Retracts and Rapid links are computed in [`CutFrame`] (local Z = tool axis),
/// then converted to world — never by mutating world-Z alone.
#[cfg(test)]
pub(crate) fn filter_path_material_engagement(
    points: &mut Vec<ToolpathPoint>,
    frame: &CutFrame,
    tool: &crate::cam::tool::CuttingToolSpec,
    stock: Option<&crate::geometry::bounding_box::Aabb>,
    rest: Option<&HeightField>,
) -> usize {
    filter_path_material_engagement_round(points, frame, tool, stock, None, rest)
}

/// [`filter_path_material_engagement`] with a round stock (`(cx, cy, r)`,
/// axis world Z): contact also needs the tool within its circle.
pub(crate) fn filter_path_material_engagement_round(
    points: &mut Vec<ToolpathPoint>,
    frame: &CutFrame,
    tool: &crate::cam::tool::CuttingToolSpec,
    stock: Option<&crate::geometry::bounding_box::Aabb>,
    round: Option<(f64, f64, f64)>,
    rest: Option<&HeightField>,
) -> usize {
    let flute = tool.flute_length.max(tool.diameter * 0.125);
    let tool_r = (tool.diameter * 0.5).max(0.05);
    let sample_segment_engagement = |a: DVec3, b: DVec3, approach: DVec3, tool: &crate::cam::tool::CuttingToolSpec, stock: Option<&crate::geometry::bounding_box::Aabb>, rest: Option<&HeightField>| -> Vec<DVec3> {
        let mut hits = sample_segment_engagement(a, b, approach, tool, stock, rest);
        hits.retain(|p| within_round_stock(round, *p, approach, flute, tool_r));
        hits
    };
    if points.len() < 2 {
        return 0;
    }
    let approach = frame.z;
    let radius = (tool.diameter * 0.5).max(0.05);
    let link_z_local = points
        .iter()
        .map(|p| frame.local(p.position).z)
        .fold(f64::NEG_INFINITY, f64::max);
    let mut out: Vec<ToolpathPoint> = Vec::with_capacity(points.len());
    // M36: `true` when the segment ending at this `out` point touches material.
    let mut contact: Vec<bool> = Vec::with_capacity(points.len());
    let mut removed = 0usize;
    out.push(points[0].clone());
    contact.push(false);
    for i in 1..points.len() {
        // M36: sample the ORIGINAL segment (`seg0 → cur`). After earlier segments
        // were dropped, the last kept point may lie elsewhere; gaps are bridged by
        // retract + rapid + approach, never by a new (diagonal) feed.
        let seg0 = points[i - 1].clone();
        let cur = points[i].clone();
        if cur.motion != MotionType::Feed || seg0.motion != MotionType::Feed {
            out.push(cur);
            contact.push(false);
            continue;
        }
        if stock.is_none() && rest.is_none() {
            out.push(cur);
            contact.push(true);
            continue;
        }
        let bridge = |out: &mut Vec<ToolpathPoint>, contact: &mut Vec<bool>, to: DVec3| {
            let last = out.last().unwrap().clone();
            if (last.position - to).length() <= 1e-4 {
                return;
            }
            let last_l = frame.local(last.position);
            let to_l = frame.local(to);
            let lift = link_z_local.max(last_l.z.max(to_l.z) + radius.max(2.0) + 1.0);
            let mut up = last.clone();
            up.position = frame.world(DVec3::new(last_l.x, last_l.y, lift));
            up.motion = MotionType::Rapid;
            out.push(up);
            contact.push(false);
            let mut across = last.clone();
            across.position = frame.world(DVec3::new(to_l.x, to_l.y, lift));
            across.motion = MotionType::Rapid;
            out.push(across);
            contact.push(false);
            let mut down = cur.clone();
            down.position = to;
            down.motion = MotionType::Feed;
            out.push(down);
            contact.push(false);
        };
        // M36: descending feeds are entries (ramps / helices). Trimming their air
        // part would turn them back into a vertical plunge — keep them whole
        // (dropped below only when their whole feed run touches no material).
        // M73: a horizontal entry from outside the stock (role Plunge) is kept
        // whole as well — trimming its air part would end it in a plunge.
        if (cur.position - seg0.position).dot(approach) < -1e-9
            || cur.role == crate::cam::toolpath::MoveRole::Plunge
        {
            let hit = !sample_segment_engagement(
                seg0.position,
                cur.position,
                approach,
                tool,
                stock,
                rest,
            )
            .is_empty();
            bridge(&mut out, &mut contact, seg0.position);
            out.push(cur);
            contact.push(hit);
            continue;
        }
        let hits =
            sample_segment_engagement(seg0.position, cur.position, approach, tool, stock, rest);
        if hits.is_empty() {
            removed += 1;
            // A lone feed point right after a rapid (orphan plunge) is dropped.
            if out.last().map(|p| {
                p.motion == MotionType::Feed && (p.position - seg0.position).length() < 1e-9
            }) == Some(true)
                && out.len() >= 2
                && out[out.len() - 2].motion != MotionType::Feed
            {
                out.pop();
                contact.pop();
            }
            continue;
        }
        let a = hits[0];
        let b = *hits.last().unwrap();
        bridge(&mut out, &mut contact, a);
        if (b - a).length() < 1e-4 {
            removed += 1;
            continue;
        }
        let mut fb = cur.clone();
        fb.position = b;
        if (b - cur.position).length() > 1e-4 {
            removed += 1;
        }
        out.push(fb);
        contact.push(true);
    }
    // M36: drop feed runs (incl. kept entries) that never touch material.
    debug_assert_eq!(out.len(), contact.len());
    {
        let mut keep = vec![true; out.len()];
        let mut i = 0;
        while i < out.len() {
            if out[i].motion != MotionType::Feed {
                i += 1;
                continue;
            }
            let start = i;
            let mut any = false;
            while i < out.len() && out[i].motion == MotionType::Feed {
                any |= contact.get(i).copied().unwrap_or(false);
                i += 1;
            }
            if !any {
                for k in keep.iter_mut().take(i).skip(start) {
                    *k = false;
                }
                removed += i - start;
            }
        }
        let mut idx = 0;
        out.retain(|_| {
            let k = keep[idx];
            idx += 1;
            k
        });
    }
    *points = out;
    // Drop orphan Rapid→Feed plunges / air rasters; keep retract links between cuts.
    removed += rebuild_safe_links_from_cutting_runs(points, frame, link_z_local);
    removed
}

/// Keep contiguous Feed runs (≥1 segment) and rebuild Rapid connections at local link Z.
/// Orphan single Feed points (plunges without a following cut) are discarded.
/// Final retract along the tool axis is always restored when any cut remains.
fn rebuild_safe_links_from_cutting_runs(
    points: &mut Vec<ToolpathPoint>,
    frame: &CutFrame,
    link_z_local: f64,
) -> usize {
    if points.len() < 2 || !link_z_local.is_finite() {
        return 0;
    }
    let before = points.len();
    let mut runs: Vec<Vec<ToolpathPoint>> = Vec::new();
    let mut cur: Vec<ToolpathPoint> = Vec::new();
    for p in points.iter() {
        if p.motion == MotionType::Feed {
            cur.push(p.clone());
        } else if !cur.is_empty() {
            if cur.len() >= 2 {
                runs.push(std::mem::take(&mut cur));
            } else {
                cur.clear();
            }
        }
    }
    if cur.len() >= 2 {
        runs.push(cur);
    }

    let rapid_at_link = |world_xy_ref: DVec3, proto: &ToolpathPoint| -> ToolpathPoint {
        let l = frame.local(world_xy_ref);
        let mut p = proto.clone();
        p.position = frame.world(DVec3::new(l.x, l.y, link_z_local));
        p.motion = MotionType::Rapid;
        p.feed_rate = None;
        p
    };

    if runs.is_empty() {
        // No cutting left: keep a short safe retract along the tool axis.
        let proto = points.first().cloned().unwrap_or_else(|| {
            ToolpathPoint::xyz(
                frame.world(DVec3::new(0.0, 0.0, link_z_local)),
                MotionType::Rapid,
            )
        });
        let a = rapid_at_link(proto.position, &proto);
        let la = frame.local(a.position);
        let mut b = a.clone();
        b.position = frame.world(DVec3::new(la.x + 1e-3, la.y, link_z_local));
        *points = vec![a, b];
        return before.saturating_sub(points.len());
    }

    let mut out: Vec<ToolpathPoint> = Vec::new();
    for (ri, run) in runs.iter().enumerate() {
        let start = run[0].position;
        if ri == 0 {
            out.push(rapid_at_link(start, &run[0]));
        } else {
            let prev_end = runs[ri - 1].last().unwrap().position;
            out.push(rapid_at_link(prev_end, &run[0]));
            let pl = frame.local(prev_end);
            let sl = frame.local(start);
            if (pl.x - sl.x).abs() > 1e-6 || (pl.y - sl.y).abs() > 1e-6 {
                out.push(rapid_at_link(start, &run[0]));
            }
        }
        // Rapid(link) → first Feed = plunge along tool axis into a verified cutting run.
        for fp in run {
            out.push(fp.clone());
        }
    }
    let last = runs.last().unwrap().last().unwrap();
    out.push(rapid_at_link(last.position, last));
    *points = out;
    before.saturating_sub(points.len())
}

fn sample_segment_engagement(
    a: DVec3,
    b: DVec3,
    approach: DVec3,
    tool: &crate::cam::tool::CuttingToolSpec,
    stock: Option<&crate::geometry::bounding_box::Aabb>,
    rest: Option<&HeightField>,
) -> Vec<DVec3> {
    let len = (b - a).length().max(1e-9);
    let radius = (tool.diameter * 0.5).max(0.05);
    let n = segment_sample_count(len, radius);
    let mut hits = Vec::new();
    for i in 0..=n {
        let t = i as f64 / n as f64;
        let p = a + (b - a) * t;
        if tool_engages_material(p, approach, tool, stock, rest) {
            hits.push(p);
        }
    }
    hits
}

/// Generate a toolpath for one planned job.
pub fn generate(job: &ToolpathJobSpec, id: ToolpathId) -> Result<Toolpath, ToolpathGenError> {
    generate_with_pocket_mode(job, id, PocketPathMode::Auto)
}

/// Phase 14.32.2 — pocket milling with explicit Zigzag/Spiral mode (no aspect force).
pub fn generate_with_pocket_mode(
    job: &ToolpathJobSpec,
    id: ToolpathId,
    pocket_mode: PocketPathMode,
) -> Result<Toolpath, ToolpathGenError> {
    generate_with_rest_ex_mode(job, id, None, AdaptiveHfMode::FaceCleared, pocket_mode, None)
}

/// Like [`generate`], with optional remaining-stock heightfield for adaptive rest filtering.
pub fn generate_with_rest(
    job: &ToolpathJobSpec,
    id: ToolpathId,
    rest: Option<&HeightField>,
) -> Result<Toolpath, ToolpathGenError> {
    generate_with_rest_ex(job, id, rest, AdaptiveHfMode::FaceCleared)
}

/// Adaptive rest path: optional HeightField + band-floor filter mode (Phase 13.14.1).
pub fn generate_with_rest_ex(
    job: &ToolpathJobSpec,
    id: ToolpathId,
    rest: Option<&HeightField>,
    hf_mode: AdaptiveHfMode,
) -> Result<Toolpath, ToolpathGenError> {
    generate_with_rest_ex_mode(job, id, rest, hf_mode, PocketPathMode::Auto, None)
}

/// Nutfräsen runs along the frame's X: `frame` turned about its Z until X is
/// the slot's length, centred in the slot. The frame of the job itself
/// ([`cut_frame_for_job`]) stays along the table, as the material fields do.
pub(crate) fn slot_frame(job: &ToolpathJobSpec, frame: CutFrame) -> CutFrame {
    if job.operation_kind != OperationKind::SlotMilling {
        return frame;
    }
    let poly = &job.feature.boundary_polyline;
    let flat = |d: DVec3| (d - frame.z * d.dot(frame.z)).normalize_or_zero();
    let along = match crate::cam::feature_recognition::wire_poly::slot_box(poly, frame.z) {
        Some((d, l, w)) if l > w + 1e-6 => flat(d),
        Some(_) => return frame,
        // Without an outline: the length direction a slot is recognised with.
        None if job.feature.orientation.normalize_or_zero().dot(frame.z).abs() < 0.1 => flat(job.feature.orientation),
        None => return frame,
    };
    let (cx, cy) = (along.dot(frame.x), along.dot(frame.y));
    if along.length_squared() < 0.5 || cx.abs() > 1.0 - 1e-12 {
        return frame;
    }
    let x = if cx > 1e-9 || (cx.abs() <= 1e-9 && cy > 0.0) { along } else { -along };
    let mut f = CutFrame { origin: frame.origin, x, y: frame.z.cross(x), z: frame.z };
    if poly.len() >= 3 {
        let mid = |d: DVec3| {
            let (lo, hi) = poly.iter().map(|p| (*p - frame.origin).dot(d)).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), t| (a.min(t), b.max(t)));
            0.5 * (lo + hi)
        };
        f.origin = frame.origin + f.x * mid(f.x) + f.y * mid(f.y);
    }
    f
}

/// Paths start at the WCS: the zigzag strategies (Planfräsen, Stock-Räumen in
/// rows) begin at their region's local −X/−Y corner, so the frame is mirrored
/// until the corner nearest the work zero is that corner. Rows are cut both
/// ways, so the mirror does not change climb / conventional. Stock clearing
/// around islands (adaptive) keeps its frame and enters by the WCS hint.
fn wcs_start_frame(job: &ToolpathJobSpec, frame: CutFrame) -> CutFrame {
    let zigzag = match job.operation_kind {
        // Rows and rings only: the adaptive core (trochoidal pattern, roughing
        // around obstacles) keeps its frame like Stock-Räumen around islands.
        OperationKind::FaceMilling => {
            job.face_pattern != crate::cam::operations::FacePattern::Trochoidal
                && job
                    .face_rough_job
                    .as_deref()
                    .is_none_or(|rj| keepout::keepouts_xy_frame(rj, &frame).is_empty())
        }
        OperationKind::StockClearing => keepout::keepouts_xy_frame(job, &frame).is_empty(),
        _ => false,
    };
    if !zigzag {
        return frame;
    }
    let w = frame.local(job.wcs.origin);
    let c = match job.stock_aabb {
        Some(bb) => frame.local((bb.min + bb.max) * 0.5),
        None => frame.local(job.feature.position),
    };
    let mut f = frame;
    if w.x > c.x + 1e-6 {
        f.x = -f.x;
    }
    if w.y > c.y + 1e-6 {
        f.y = -f.y;
    }
    f
}

/// The wall finishing passes of a pocket after the path `clearing`: a short
/// run where that one did not get to stays, see `pocket_wall_passes`.
pub(crate) fn generate_pocket_walls_after(job: &ToolpathJobSpec, id: ToolpathId, clearing: &[ToolpathPoint]) -> Result<Toolpath, ToolpathGenError> {
    let clearing = clearing.iter().map(|p| p.position).collect();
    generate_with_rest_ex_mode(job, id, None, AdaptiveHfMode::FaceCleared, PocketPathMode::Auto, Some(clearing))
}

fn generate_with_rest_ex_mode(
    job: &ToolpathJobSpec,
    id: ToolpathId,
    rest: Option<&HeightField>,
    hf_mode: AdaptiveHfMode,
    pocket_mode: PocketPathMode,
    cleared: Option<Vec<DVec3>>,
) -> Result<Toolpath, ToolpathGenError> {
    // 3D-Schruppen: the stock clearing of a prepared job (stock outline at
    // the floor, the part's terraces as obstacles with their heights).
    let prepared;
    let job = if job.operation_kind == OperationKind::ThreeDRoughing && job.relief.is_none() {
        prepared = Some(rough3d::prepare(job)?);
        &prepared.as_ref().expect("prepared").job
    } else {
        prepared = None;
        job
    };
    let frame = slot_frame(job, wcs_start_frame(job, cut_frame_for_job(job)));
    let mut b = PathBuilder::new(job, frame);
    b.cleared = cleared;
    let name = format!(
        "{} · {}",
        job.operation_kind.label(),
        job.feature.kind.label()
    );

    let mut adaptive_stock = false;
    match job.operation_kind {
        OperationKind::PocketMilling | OperationKind::ContourMilling if job.corners.is_some() => corners::corner_pass(job, &mut b, rest)?,
        // A tool that does not fit, wanted all the same (slots: as ever).
        OperationKind::Engraving | OperationKind::VCarving | OperationKind::PocketMilling if job.tool_anyway.is_some() => {
            engraving::anyway_groove(job, &mut b)?
        }
        // Phase 14.33.3: Face layers follow remaining stock when rest HF is present.
        // Adaptive roughing / trochoidal: no row air filter (own entries).
        OperationKind::FaceMilling => adaptive_stock = face_milling(job, &mut b, rest)?,
        // Around islands the rows would cut the shadowed material as a
        // full slot: adaptive instead (own entries; no contact filter).
        OperationKind::StockClearing => match stock_clear_islands_adaptive(job, &mut b) {
            Some(r) => {
                r?;
                adaptive_stock = true;
            }
            None => stock_clear_zigzag(job, &mut b)?,
        },
        // M68: planned adaptive clearing uses the engagement-controlled core;
        // rest machining (BandFloor) keeps the trochoid planner its analyses
        // (loop radius / sagitta / coverage) are built on.
        OperationKind::AdaptiveClearing => match hf_mode {
            AdaptiveHfMode::FaceCleared => adaptive_clear_engaged(job, &mut b, rest)?,
            AdaptiveHfMode::BandFloor { .. } | AdaptiveHfMode::RestTrochoid => {
                adaptive_clear_trochoid_ex(job, &mut b, rest, hf_mode)?
            }
        },
        OperationKind::PocketMilling => {
            // SpiralOnly provides its own entry; a prior helix at centre creates
            // orphan motions and inflates Rapid/Z fans (Korrektur 2).
            // „Wand schlichten“ only runs wall rings with their own ramp entry.
            if pocket_mode != PocketPathMode::SpiralOnly && job.rough_finish != crate::cam::operations::RoughFinish::Finish {
                lead_in(job, &mut b)?;
            }
            pocket_clear(job, &mut b, pocket_mode)?;
        }
        OperationKind::ContourMilling => {
            // M45: no pocket-style entry through the feature centre (that lies in
            // the part for a contour); contour_pass ramps down on its own path.
            if job.adaptive_profile && !job.feature.inner_contour && job.tabs.is_some() {
                return Err(ToolpathGenError::KeepOutCollision(
                    t!("toolpath_gen.tabs_adaptive").into(),
                ));
            }
            if job.adaptive_profile && !job.feature.inner_contour {
                // M69: engagement-controlled profiling outside the contour.
                adaptive_profile_engaged(job, &mut b, rest)?;
            } else {
                contour_pass(job, &mut b, rest)?;
            }
            if let Some(left) = strategies::contour_notch_left(job, &b) {
                b.notes.push(
                    t!("toolpath_gen.contour_notch_left", dc = format!("{:.1}", job.tool.diameter), d = format!("{left:.1}")).into(),
                );
            }
        }
        OperationKind::SlotMilling => slot_pass(job, &mut b, rest)?,
        // M70: helix boring with a milling cutter instead of the drill cycle.
        OperationKind::Drilling if job.helix_bore => helix_bore(job, &mut b, rest)?,
        OperationKind::Drilling => drill_peck(job, &mut b, rest)?,
        OperationKind::Reaming => ream_pass(job, &mut b, rest)?,
        OperationKind::CenterDrilling => center_pass(job, &mut b, rest)?,
        OperationKind::Tapping => tap_pass(job, &mut b, rest)?,
        OperationKind::Chamfering => chamfer_pass(job, &mut b)?,
        OperationKind::ThreadMilling => thread_mill(job, &mut b)?,
        OperationKind::Engraving => engraving::engraving(job, &mut b)?,
        OperationKind::VCarving => vcarve::vcarve(job, &mut b)?,
        // Relief: levels of rows over its mesh (no B-Rep sections).
        OperationKind::ThreeDRoughing if job.relief.is_some() => relief::rough(job, &mut b, rest)?,
        // Its job is a 3D roughing over the face (`ToolpathJobSpec::steps`).
        OperationKind::StepMilling => return Err(ToolpathGenError::InvalidGeometry),
        OperationKind::ThreeDRoughing => {
            let p = prepared.as_ref().ok_or(ToolpathGenError::InvalidGeometry)?;
            // The levels: the adaptive clearing with their terraces only.
            let mut levels = job.clone();
            levels.facing_obstacle_polys = p.coarse.clone();
            stock_clear_islands_adaptive(&levels, &mut b).unwrap_or(Err(ToolpathGenError::EmptyPath))?;
            adaptive_stock = true;
            // The steps between them: intermediate levels.
            let left = rough3d::clear_steps(p, &mut b);
            if left > 0 {
                b.notes.push(t!("rough3d.steps_left", n = left).into());
            }
        }
        // Relief: rows over its mesh's height map (the B-Rep is a box).
        OperationKind::ThreeDFinishing if job.relief.is_some() => relief::finish(job, &mut b, rest)?,
        // The part could not be read: never the whole surface instead of the rest.
        OperationKind::ThreeDFinishing if job.rest_finish || job.pencil || !job.rows.along_x() => return Err(ToolpathGenError::InvalidGeometry),
        OperationKind::ThreeDFinishing => {
            // Handled below via dedicated generator (needs B-Rep path).
            return generate_threed_finishing_job(job, id);
        }
        // Own frame (X = face normal) and own links: rows beside the stock.
        OperationKind::SideFacing => {
            let mut tp = side_facing::side_facing(job, id)?;
            apply_entry_feed(&mut tp.points, job);
            return Ok(tp);
        }
        // About the rotary axis, own links (rapids round the axis).
        OperationKind::Wrapping | OperationKind::MantleClearing | OperationKind::WrappedVCarving | OperationKind::WrappedEngraving => return wrapping::wrapping(job, id),
        OperationKind::ProfileTurning => return profile_turning::profile_turning(job, id),
        OperationKind::RotaryMesh => return rotary_mesh::rotary_mesh(job, id),
        OperationKind::TubeEnd => return wrapping::tube_end(job, id),
        OperationKind::PlasmaCutting => {
            return crate::cam::plasma::job_toolpath(job, id).map_err(ToolpathGenError::InvalidContour);
        }
    }

    // Highest obstacle above the cut plane: bosses; for the 3D roughing its
    // terraces (they reach the stock top).
    let boss_h = job
        .islands
        .iter()
        .map(|i| i.height)
        .chain(
            job.facing_obstacle_polys
                .iter()
                .filter(|_| job.operation_kind == OperationKind::ThreeDRoughing)
                .map(|p| p.height),
        )
        .fold(0.0_f64, f64::max);
    // Retract to clearance (+ island height) at last XY (lead-out / common finish).
    if let Some(last) = b.points.last().map(|p| p.position) {
        let local = DVec3::new(
            (last - frame.origin).dot(frame.x),
            (last - frame.origin).dot(frame.y),
            clearance(job) + boss_h.max(0.0),
        );
        let cur_z = (last - frame.origin).dot(frame.z);
        // A retract never descends: floor-origin pockets already end at their
        // stock-aware Safe-Z, far above `clearance` (measured from the floor);
        // dropping back to it would rapid into the stock.
        if !(uses_floor_origin_axial(job) && local.z < cur_z - 1e-9) {
            b.rapid_local(local);
        }
    }

    if job.cutter_comp {
        crate::cam::cutter_comp::straight_entries(&mut b.points, frame.z);
    }

    if matches!(
        job.operation_kind,
        OperationKind::FaceMilling | OperationKind::StockClearing
    ) && !adaptive_stock
    {
        // Contact includes the safety distance for entries from outside: a
        // gap is never bridged by a descent right at the material edge (the
        // row keeps its own entry instead).
        let mut contact_tool = job.tool.clone();
        contact_tool.diameter += 2.0 * job.entry.outside_clearance_mm(job.tool.diameter);
        let n = filter_path_material_engagement_round(
            &mut b.points,
            &frame,
            &contact_tool,
            job.stock_aabb.as_ref(),
            job.stock_round,
            rest,
        );
        if n > 0 {
            eprintln!(
                "cam-develop: toolpath {}: {n} Feed-Segmente ohne Materialkontakt entfernt/gekürzt",
                job.operation_kind.label()
            );
        }
    }

    // M73: entry feed on every entry move (role Plunge).
    apply_entry_feed(&mut b.points, job);

    // M72: dogbone reliefs in the sharp inner corners of a pocket (released
    // per operation; validated below like every other move).
    if job.dogbone && job.operation_kind == OperationKind::PocketMilling {
        let corners = dogbone_corners_local(job, &frame);
        let n = apply_dogbones(&mut b.points, &frame, &corners);
        if n > 0 {
            eprintln!("cam-develop: Dogbone: {n} Freischnitte ({} Ecken)", corners.len());
        }
    }

    // Central keep-out collision check (all clearing strategies).
    if keepout::operation_uses_keepouts(job.operation_kind) {
        // Adaptive / stock clearing of a face clears the stock standing on an
        // island above its top: there the island is passed over (obstacle height).
        // Planfräsen roughs with the same clearing (its roughing job); its
        // layers on the plane lie below every island top and stay blocked.
        let face_roughing = job.operation_kind == OperationKind::FaceMilling && job.face_rough_job.is_some();
        // Taschenfräsen: an island blocks only the layers below its top.
        let pocket = job.operation_kind == OperationKind::PocketMilling;
        // 3D-Schruppen: each terrace blocks only the levels below its height.
        let rough3d = job.operation_kind == OperationKind::ThreeDRoughing;
        // (Bands: an obstacle with a bottom holds only from there up.)
        let kos: Vec<keepout::KeepBand> = if keepout::clears_over_island_tops(job) || face_roughing || pocket || rough3d {
            keepout::keepouts_xy_frame_bands(job, &frame)
        } else {
            keepout::keepouts_xy_frame(job, &frame).into_iter().map(|k| (k, f64::INFINITY, f64::NEG_INFINITY)).collect()
        };
        if !kos.is_empty() {
            // Rapids at/above clearance (+ boss) are treated as safe XY transit.
            let safe_z = clearance(job) + boss_h.max(0.0) - 0.25;
            if let Err(msg) = keepout::validate_toolpath_keepouts_bands(&b.points, &frame, &kos, safe_z) {
                return Err(ToolpathGenError::KeepOutCollision(msg));
            }
        }
    }

    b.finish(id, name)
}

/// 3D finishing parameters of a job (its stepdown, stepover and clearance;
/// surface domains on).
pub(crate) fn threed_params_for_job(job: &ToolpathJobSpec) -> crate::cam::threed_finishing::ThreeDFinishingParams {
    let mut p = crate::cam::threed_finishing::ThreeDFinishingParams::default();
    p.z_step_mm = job.stepdown.max(0.05);
    p.stepover_mm = Some(job.stepover.max(0.05));
    p.retract_clearance_mm = job.clearance.max(1.0);
    // Job-Pfad: Flächenpartitionierung 14.4 aktiv (Tests behalten Default=false).
    p.enable_surface_domain = true;
    p
}

/// Phase 14.0 — B-Rep Z-Level + Parallel finishing (requires `job.brep_path`).
fn generate_threed_finishing_job(
    job: &ToolpathJobSpec,
    id: ToolpathId,
) -> Result<Toolpath, ToolpathGenError> {
    let brep = job
        .brep_path
        .as_ref()
        .ok_or(ToolpathGenError::InvalidGeometry)?;
    if !brep.is_file() {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    let mut params = job.threed_finish.clone().unwrap_or_else(|| threed_params_for_job(job));
    // M73/M81: the entry slope from the tool's maximum ramping angle (an own,
    // flatter operation slope is kept).
    params.entry_ramp_slope =
        Some(crate::cam::entry_calc::effective_entry_slope(job.entry.slope, &job.tool).0);
    let frame = cut_frame_for_job(job);
    let name = format!(
        "{} · {}",
        job.operation_kind.label(),
        job.feature.kind.label()
    );
    match crate::cam::threed_finishing::generate_threed_finishing(
        brep,
        &frame,
        &job.tool,
        &params,
        id,
        &name,
        job.feed_rate,
        job.spindle_rpm,
    ) {
        Ok(rep) => {
            if rep.incomplete {
                eprintln!(
                    "cam-develop: 3D-Schlichten unvollständig: {}",
                    rep.notes.join("; ")
                );
            }
            let mut tp = rep.merged.toolpath;
            apply_entry_feed(&mut tp.points, job);
            Ok(tp)
        }
        Err(crate::cam::threed_finishing::ThreeDFinishingError::UnsupportedTool(_)) => {
            Err(ToolpathGenError::InvalidGeometry)
        }
        Err(crate::cam::threed_finishing::ThreeDFinishingError::Empty(_)) => {
            Err(ToolpathGenError::EmptyPath)
        }
        Err(_) => Err(ToolpathGenError::InvalidGeometry),
    }
}

fn lead_in(job: &ToolpathJobSpec, b: &mut PathBuilder) -> Result<(), ToolpathGenError> {
    // Pocket „von außen über die offene Seite, sonst Helix“: with an entry
    // point the layers start outside (pocket_clear); without one it is the
    // helix in the middle (accepted 2026-12-05).
    let lead = match job.lead_in {
        LeadStrategy::Outside
            if job.operation_kind == OperationKind::PocketMilling
                && !job.feature.open_side_entries.iter().any(|e| e.d.is_some()) =>
        {
            LeadStrategy::Helix
        }
        l => l,
    };
    // Helix/ramp at pocket center would collide with a center boss — skip to plunge/clip.
    if matches!(lead, LeadStrategy::Helix | LeadStrategy::Ramp)
        && center_blocked_by_island(job, b)
    {
        return Ok(());
    }
    // A pocket too narrow for the helix in its middle (its cutter would run
    // into the walls): the rings of the clearing bring their own entry.
    if lead == LeadStrategy::Helix && job.operation_kind == OperationKind::PocketMilling && !strategies::helix_fits_pocket(job, b) {
        return Ok(());
    }
    // Floor-origin (pocket/slot): first cut plane is below stock top, still ≥ floor (0).
    // Face-origin contour: first plane is at −stepdown (into material).
    let z0 = if uses_floor_origin_axial(job) {
        let (z_top, z_final) = floor_origin_axial_range(job, b);
        strategies::next_layer(z_top, stepdown(job), z_final)
    } else {
        -stepdown(job).min(cut_depth(job).max(stepdown(job)))
    };
    match lead {
        LeadStrategy::Helix => helix_entry(job, b, z0),
        LeadStrategy::Ramp => ramp_entry(job, b, z0),
        LeadStrategy::Plunge | LeadStrategy::None | LeadStrategy::Arc | LeadStrategy::Outside => Ok(()),
    }
}

/// M73 — entry feed: feeds tagged `MoveRole::Plunge` run at the operation's
/// entry feed factor × path feed (unchanged when no factor is set).
pub(crate) fn apply_entry_feed(points: &mut [ToolpathPoint], job: &ToolpathJobSpec) {
    let Some(f) = job.entry.feed_factor() else {
        return;
    };
    for p in points.iter_mut() {
        if p.motion == MotionType::Feed && p.role == crate::cam::toolpath::MoveRole::Plunge {
            // M81: on top of a tool-centre correction already applied.
            let base = p.feed_rate.unwrap_or(job.feed_rate.max(1.0));
            p.feed_rate = Some(base * f);
        }
    }
}

/// M72 — sharp inner corners of a pocket outline for dogbone reliefs, local
/// XY: `(C, D)` with C = tool centre touching both corner walls, D = tool
/// centre whose edge reaches the corner point (on the bisector, R from it).
/// Only for vertical-axis cut frames; corners sharper than 170°.
pub(crate) fn dogbone_corners_local(
    job: &ToolpathJobSpec,
    frame: &CutFrame,
) -> Vec<((f64, f64), (f64, f64))> {
    if (frame.z.normalize_or_zero().dot(DVec3::Z)).abs() < 1.0 - 1e-6 {
        return Vec::new();
    }
    let r = tool_radius(job);
    let mut ring: Vec<(f64, f64)> = job
        .feature
        .boundary_polyline
        .iter()
        .map(|p| {
            let d = *p - frame.origin;
            (d.dot(frame.x), d.dot(frame.y))
        })
        .collect();
    if ring.len() > 1 && ring.first() == ring.last() {
        ring.pop();
    }
    let n = ring.len();
    if n < 3 || r <= 1e-6 {
        return Vec::new();
    }
    let ccw = polygon::signed_area(&ring) > 0.0;
    let mut out = Vec::new();
    for i in 0..n {
        let (a, p, c) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
        let (u1, u2) = ((a.0 - p.0, a.1 - p.1), (c.0 - p.0, c.1 - p.1));
        let (l1, l2) = (u1.0.plane_len(u1.1), u2.0.plane_len(u2.1));
        if l1 < 1e-9 || l2 < 1e-9 {
            continue;
        }
        let cross = (p.0 - a.0) * (c.1 - p.1) - (p.1 - a.1) * (c.0 - p.0);
        // Convex corner of the pocket outline (material on the outside).
        if (cross > 0.0) != ccw {
            continue;
        }
        let cos_t = ((u1.0 * u2.0 + u1.1 * u2.1) / (l1 * l2)).clamp(-1.0, 1.0);
        let theta = cos_t.acos();
        if theta > 170f64.to_radians() || theta < 1e-3 {
            continue;
        }
        let (bx, by) = (u1.0 / l1 + u2.0 / l2, u1.1 / l1 + u2.1 / l2);
        let bl = bx.plane_len(by);
        if bl < 1e-9 {
            continue;
        }
        let u = (bx / bl, by / bl);
        let dc = r / (0.5 * theta).sin();
        if dc - r < 0.01 {
            continue;
        }
        out.push(((p.0 + u.0 * dc, p.1 + u.1 * dc), (p.0 + u.0 * r, p.1 + u.1 * r)));
    }
    out
}

/// M72 — insert the reliefs: wherever a feed reaches a corner's C (≤ 0.1 mm)
/// on a level not relieved yet, feed to D and back to C. Returns the count.
pub(crate) fn apply_dogbones(
    points: &mut Vec<ToolpathPoint>,
    frame: &CutFrame,
    corners: &[((f64, f64), (f64, f64))],
) -> usize {
    if corners.is_empty() {
        return 0;
    }
    let mut done: std::collections::HashSet<(usize, i64)> = std::collections::HashSet::new();
    let mut out = Vec::with_capacity(points.len() + 8);
    let mut n = 0;
    for p in points.drain(..) {
        let is_feed = p.motion == MotionType::Feed;
        let l = frame.local(p.position);
        out.push(p.clone());
        if !is_feed {
            continue;
        }
        for (k, &(c, d)) in corners.iter().enumerate() {
            let key = (k, (l.z * 1000.0).round() as i64);
            if (l.x - c.0).plane_len(l.y - c.1) <= 0.1 && !done.contains(&key) {
                done.insert(key);
                let mut q = p.clone();
                q.position = frame.world(DVec3::new(d.0, d.1, l.z));
                out.push(q);
                let mut back = p.clone();
                back.position = frame.world(DVec3::new(l.x, l.y, l.z));
                out.push(back);
                n += 1;
            }
        }
    }
    *points = out;
    n
}

/// M72 — world-XY disks `(x, y, R + 0.05)` of a job's dogbone reliefs: the
/// only zones the part check exempts for this operation.
pub fn dogbone_zones_world(job: &ToolpathJobSpec) -> Vec<(f64, f64, f64)> {
    if !(job.dogbone && job.operation_kind == OperationKind::PocketMilling) {
        return Vec::new();
    }
    let frame = cut_frame_for_job(job);
    let r = tool_radius(job);
    dogbone_corners_local(job, &frame)
        .into_iter()
        .map(|(_, d)| {
            let w = frame.world(DVec3::new(d.0, d.1, 0.0));
            (w.x, w.y, r + 0.05)
        })
        .collect()
}

/// Test helpers (M69): polygon queries in world XY.
#[cfg(test)]
pub(crate) fn test_point_in_poly(x: f64, y: f64, poly: &[(f64, f64)]) -> bool {
    region::point_in_poly(x, y, poly)
}
#[cfg(test)]
pub(crate) fn test_dist_point_to_poly(x: f64, y: f64, poly: &[(f64, f64)]) -> f64 {
    poly_offset::dist_point_to_poly_boundary(x, y, poly)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::feature::FeatureKind;
    use crate::cam::operations::RoughFinish;
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath_job::FeatureJobSnapshot;
    use crate::cam::wcs::WcsFrame;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FeatureId, OperationId, ToolId};
    use glam::dvec3;
    const CONTOUR_RAMP_DEG_FOR_TEST: f64 = crate::cam::toolpath_gen::strategies::CONTOUR_RAMP_DEG;

    pub(super) fn sample_job(kind: OperationKind, feature: FeatureKind) -> ToolpathJobSpec {
        ToolpathJobSpec {
            adaptive_profile: false,
            helix_bore: false,
            cutter_comp: false,
            rest_finish: false,
            pencil: false,
            corners: None,
            rows: Default::default(),
            tool_anyway: None,
            start_depth: None,
            dogbone: false,
            tabs: None,
            entry: Default::default(),
            operation_id: OperationId(1),
            operation_kind: kind,
            rough_finish: RoughFinish::Rough,
            feature: FeatureJobSnapshot {
                follow_lines: false,
                laid_on: false,
                cut_region: None,
                inner_contour: false,
                feature_id: FeatureId(1),
                kind: feature,
                body_id: BodyId(1),
                face_ids: vec![],
                edge_ids: vec![],
                bounds: Some(Aabb {
                    min: dvec3(0.0, 0.0, 0.0),
                    max: dvec3(40.0, 30.0, 10.0),
                }),
                position: dvec3(20.0, 15.0, 10.0),
                orientation: DVec3::Z,
                primary: 40.0,
                secondary: 30.0,
                depth: 8.0,
                hole_kind: Default::default(),
                hole_steps: vec![],
                boundary_polyline: vec![],
                inner_boundary_polylines: vec![],
                // Synthetic jobs in this module state their sizes explicitly.
                // (brep_path / threed_finish filled after struct below when needed)
                dimension_origin: crate::cam::feature::DimensionOrigin::ExplicitUser,
                imported_dimension_origin: crate::cam::feature::DimensionOrigin::Unknown,
                outer_part_contour: false,
                chamfer: None,
                open_side_entries: Vec::new(),
                material_top_axis: None,
                cleared_top_axis: None,
            },
            tool_id: ToolId(1),
            tool: {
                let mut t = CuttingToolSpec::end_mill(ToolId(1), "EM10", 10.0);
                t.flute_length = 30.0;
                t.overall_length = 80.0;
                t
            },
            setup_id: None,
            wcs: WcsFrame::default(),
            stock_aabb: None,
            stock_round: None,
            floor_allowance: 0.0,
            finish: Default::default(),
            depth: 8.0,
            clearance: 5.0,
            stepdown: 2.0,
            stepover: 4.0,
            feed_rate: 500.0,
            spindle_rpm: 6000.0,
            approach: DVec3::Z,
            lead_in: LeadStrategy::Helix,
            lead_out: LeadStrategy::None,
            islands: vec![],
            inner_void_mask: vec![],
            feature_bound_region: false,
            steps: false,
            facing_obstacle_polys: vec![],
            brep_path: None,
            plasma: None,
            threed_finish: None,
            face_floor_at_plane: false,
            geometry_snapshot: None,
            face_pattern: Default::default(),
            relief: None,
            face_rough_job: None,
            chamfer: Default::default(),
            thread: Default::default(),
            stock_solid: None,
            wrap: None,
        }
    }

    #[test]
    fn face_produces_feed_moves() {
        let tp = generate(
            &sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace),
            ToolpathId(1),
        )
        .unwrap();
        assert!(tp.points.len() > 4);
        assert!(tp.length_of(MotionType::Feed) > 0.0);
    }

    #[test]
    fn face_zigzag_avoids_center_island() {
        use crate::cam::toolpath_job::IslandObstacle;
        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        // Shallow face: island height must not invent plate layers.
        job.depth = 0.5;
        job.stepdown = 0.5;
        // Boss in the middle of the 40×30 plate.
        job.islands.push(IslandObstacle {
            center_world: dvec3(20.0, 15.0, 15.0),
            radius: 8.0,
            height: 10.0,
            name: "Zapfen".into(),
        });
        let tp = generate(&job, ToolpathId(10)).unwrap();
        assert!(tp.length_of(MotionType::Feed) > 0.0);
        // No feed point should enter the keep-out (radius 8 + tool 5 + 0.5).
        let keep = 8.0 + 5.0 + 0.5;
        for p in &tp.points {
            if p.motion != MotionType::Feed {
                continue;
            }
            let dx = p.position.x - 20.0;
            let dy = p.position.y - 15.0;
            assert!(
                (dx * dx + dy * dy).sqrt() + 1e-6 >= keep,
                "feed point {:?} inside island keep-out",
                p.position
            );
        }
        // Rapids clearly over the boss body (inside raw radius) must clear boss top + safety.
        let min_retract = job.clearance + 10.0 - 1e-6;
        let face_z = job.feature.position.z;
        let boss_r = 8.0;
        for p in &tp.points {
            if p.motion != MotionType::Rapid {
                continue;
            }
            let dx = p.position.x - 20.0;
            let dy = p.position.y - 15.0;
            if (dx * dx + dy * dy).sqrt() < boss_r {
                assert!(
                    p.position.z >= face_z + min_retract,
                    "rapid through hub at z={:.2}, need ≥ {:.2}",
                    p.position.z,
                    face_z + min_retract
                );
            }
        }
        // Island height is keep-out/retract only — one feed Z when depth ≤ stepdown.
        // M36: cutting levels only (horizontal feeds); ramp entries are not layers.
        let mut feed_zs: Vec<i64> = tp
            .points
            .windows(2)
            .filter(|w| {
                w[1].motion == MotionType::Feed && (w[1].position.z - w[0].position.z).abs() < 1e-9
            })
            .map(|w| (w[1].position.z * 100.0).round() as i64)
            .collect();
        feed_zs.sort_unstable();
        feed_zs.dedup();
        assert_eq!(
            feed_zs.len(),
            1,
            "island must not force plate layers, got {feed_zs:?}"
        );
    }

    #[test]
    fn face_multi_layer_without_island_when_depth_gt_stepdown() {
        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        job.depth = 6.0;
        job.stepdown = 2.0;
        let tp = generate(&job, ToolpathId(12)).unwrap();
        let mut feed_zs: Vec<i64> = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .map(|p| (p.position.z * 100.0).round() as i64)
            .collect();
        feed_zs.sort_unstable();
        feed_zs.dedup();
        assert!(
            feed_zs.len() >= 3,
            "depth 6 / stepdown 2 → ≥3 layers, got {feed_zs:?}"
        );
    }

    /// M68: planned adaptive clearing (engagement-controlled core): a path
    /// with cutting moves on every level, tool centre inside the face region
    /// (+ core tolerance), never below the face.
    #[test]
    fn adaptive_engaged_clears_face_levels() {
        let mut job = sample_job(OperationKind::AdaptiveClearing, FeatureKind::PlanarFace);
        // Phase 9: Adaptive requires a real wire — no AABB rectangle substitute.
        job.feature.boundary_polyline = vec![
            dvec3(0.0, 0.0, 10.0),
            dvec3(40.0, 0.0, 10.0),
            dvec3(40.0, 30.0, 10.0),
            dvec3(0.0, 30.0, 10.0),
            dvec3(0.0, 0.0, 10.0),
        ];
        job.depth = 0.0;
        job.stepdown = 3.0;
        job.stepover = 2.0; // engagement
        job.stock_aabb = Some(Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(40.0, 30.0, 14.0),
        });
        let tp = generate(&job, ToolpathId(17)).unwrap();
        assert!(tp.length_of(MotionType::Feed) > 0.0);
        let feed_z: Vec<f64> = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .map(|p| p.position.z)
            .collect();
        // Two levels (overhang 4, stepdown 3): ≥ 2 depths with many feed points.
        let mut levels: Vec<(i64, usize)> = Vec::new();
        for z in &feed_z {
            let k = (z * 1000.0).round() as i64;
            match levels.iter_mut().find(|(l, _)| *l == k) {
                Some(e) => e.1 += 1,
                None => levels.push((k, 1)),
            }
        }
        let cut_levels = levels.iter().filter(|(_, n)| *n > 20).count();
        assert!(cut_levels >= 2, "levels {levels:?}");
    }

    #[test]
    fn stock_clearing_layers_and_xy_outside_face() {
        let mut job = sample_job(OperationKind::StockClearing, FeatureKind::PlanarFace);
        job.depth = 0.0;
        job.stepdown = 2.0;
        job.stepover = 5.0;
        // Face 40×30 centered; stock wider (+10 mm each side) and 6 mm above face (z=16 vs 10).
        job.stock_aabb = Some(Aabb {
            min: dvec3(-10.0, -10.0, 0.0),
            max: dvec3(50.0, 40.0, 16.0),
        });
        let tp = generate(&job, ToolpathId(16)).unwrap();
        let face_z = job.feature.position.z;
        let mut feed_zs: Vec<f64> = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .map(|p| p.position.z)
            .collect();
        feed_zs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        feed_zs.dedup_by(|a, b| (*a - *b).abs() < 1e-3);
        assert!(
            feed_zs.len() >= 3,
            "stock clear needs stepdown layers, got {feed_zs:?}"
        );
        assert!(
            (*feed_zs.first().unwrap() - face_z).abs() < 0.2,
            "floor at face plane, got {}",
            feed_zs.first().unwrap()
        );
        let outside = tp.points.iter().any(|p| {
            p.motion == MotionType::Feed
                && (p.position.x < -1.0
                    || p.position.x > 41.0
                    || p.position.y < -1.0
                    || p.position.y > 31.0)
        });
        assert!(
            outside,
            "path should reach stock XY outside face silhouette"
        );
    }

    /// Optional finishing layers: the clearing stops above the plane, the
    /// last layers take the rest. Off, the levels are as before.
    #[test]
    fn stock_clearing_finishes_the_floor_when_asked() {
        let levels = |passes: u32| {
            let mut job = sample_job(OperationKind::StockClearing, FeatureKind::PlanarFace);
            job.depth = 0.0;
            job.stepdown = 2.0;
            job.stepover = 5.0;
            job.stock_aabb = Some(Aabb { min: dvec3(-10.0, -10.0, 0.0), max: dvec3(50.0, 40.0, 16.0) });
            job.finish.floor_passes = passes;
            job.finish.floor_step = 0.3;
            let z0 = job.feature.position.z;
            let tp = generate(&job, ToolpathId(16)).unwrap();
            let mut len = std::collections::BTreeMap::<i64, f64>::new();
            for w in tp.points.windows(2).filter(|w| w[1].motion == MotionType::Feed) {
                let (a, b) = (w[0].position, w[1].position);
                if (a.z - b.z).abs() < 1e-6 {
                    *len.entry(((b.z - z0) * 100.0).round() as i64).or_default() += (b - a).length();
                }
            }
            len.into_iter().filter(|(_, l)| *l > 100.0).map(|(z, _)| z).collect::<Vec<_>>()
        };
        assert_eq!(levels(0), [0, 200, 400]);
        assert_eq!(levels(2), [0, 30, 60, 200, 400]);
    }

    /// The first row of a layer takes the stepover over the stock edge (tool
    /// centre R − stepover outside it), not the tool radius.
    #[test]
    fn stock_clearing_first_row_takes_the_stepover() {
        let mut job = sample_job(OperationKind::StockClearing, FeatureKind::PlanarFace);
        job.depth = 0.0;
        job.stepdown = 2.0;
        job.stepover = 3.0;
        let stock = Aabb {
            min: dvec3(-10.0, -10.0, 0.0),
            max: dvec3(50.0, 40.0, 16.0),
        };
        job.stock_aabb = Some(stock);
        let tp = generate(&job, ToolpathId(18)).unwrap();
        let r = job.tool.diameter * 0.5;
        let y_min = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .map(|p| p.position.y)
            .fold(f64::MAX, f64::min);
        assert!(
            (y_min - (stock.min.y - r + job.stepover)).abs() < 1e-6,
            "first row at {y_min}, expected stock edge − R + stepover"
        );
    }

    /// Round stock: the clearing follows its circle — no feed in the
    /// envelope's corners (tool centre within circle + R), and the clearing
    /// still reaches the circle edge.
    #[test]
    fn stock_clearing_follows_round_stock() {
        let mut job = sample_job(OperationKind::StockClearing, FeatureKind::PlanarFace);
        job.depth = 0.0;
        job.stepdown = 2.0;
        job.stepover = 3.0;
        let (cx, cy, r) = (20.0, 15.0, 30.0);
        job.stock_aabb = Some(Aabb {
            min: dvec3(cx - r, cy - r, 0.0),
            max: dvec3(cx + r, cy + r, 16.0),
        });
        job.stock_round = Some((cx, cy, r));
        let tp = generate(&job, ToolpathId(19)).unwrap();
        let rt = job.tool.diameter * 0.5;
        let feeds: Vec<_> = tp.points.iter().filter(|p| p.motion == MotionType::Feed).collect();
        let mut far = 0.0_f64;
        for p in &feeds {
            let d = (p.position.x - cx).plane_len(p.position.y - cy);
            assert!(d <= r + rt + 0.5, "feed at {:?}, {d:.2} from the axis", p.position);
            far = far.max(d);
        }
        assert!(far > r - 1.0, "clearing reaches the circle edge ({far:.2})");
        // The envelope stock (same box, no circle) cuts into its corners.
        job.stock_round = None;
        let tp = generate(&job, ToolpathId(20)).unwrap();
        assert!(tp.points.iter().any(|p| p.motion == MotionType::Feed
            && (p.position.x - cx).plane_len(p.position.y - cy) > r + rt + 0.5));
    }

    /// Adaptive clearing honours the entry: „Nur Helix“ plans from inside
    /// (first descent inside the stock), a chosen side enters there.
    #[test]
    fn adaptive_entry_mode_and_side_are_honoured() {
        use crate::cam::operations::{EntrySide, LeadStrategy};
        let mut job = sample_job(OperationKind::AdaptiveClearing, FeatureKind::PlanarFace);
        job.depth = 0.0;
        job.stepdown = 2.0;
        job.stepover = 3.0;
        // Face 40×30 at z 10, stock 6 mm above it and 2 mm wider on every side
        // (within the face region's lead: every side reachable from outside).
        job.feature.boundary_polyline = vec![
            dvec3(0.0, 0.0, 10.0),
            dvec3(40.0, 0.0, 10.0),
            dvec3(40.0, 30.0, 10.0),
            dvec3(0.0, 30.0, 10.0),
        ];
        let stock = Aabb { min: dvec3(-2.0, -2.0, 0.0), max: dvec3(42.0, 32.0, 16.0) };
        job.stock_aabb = Some(stock);
        // First feed that goes down: the entry.
        let entry = |job: &ToolpathJobSpec| {
            let tp = generate(job, ToolpathId(21)).unwrap();
            let w = tp.points.windows(2).find(|w| w[1].motion == MotionType::Feed && w[1].position.z < w[0].position.z - 1e-6).unwrap();
            w[1].position
        };
        job.lead_in = LeadStrategy::Plunge;
        job.entry.side = EntrySide::XPos;
        let e = entry(&job);
        assert!(e.x > 40.0, "+X: entry at {e:?}");
        job.entry.side = EntrySide::YNeg;
        let e = entry(&job);
        assert!(e.y < 0.0, "−Y: entry at {e:?}");
        // At the work zero: WCS at the stock's +X/+Y corner → entry there.
        job.wcs.origin = dvec3(stock.max.x, stock.max.y, stock.max.z);
        job.entry.side = EntrySide::Wcs;
        let e = entry(&job);
        assert!(e.x > 30.0 && e.y > 20.0, "Nullpunkt: entry at {e:?}");
        job.wcs.origin = DVec3::ZERO;
        job.lead_in = LeadStrategy::Helix;
        let e = entry(&job);
        let inside = e.x > stock.min.x + 5.0 && e.x < stock.max.x - 5.0 && e.y > stock.min.y + 5.0 && e.y < stock.max.y - 5.0;
        assert!(inside, "Nur Helix: entry inside the stock, at {e:?}");
    }

    #[test]
    fn face_milling_xy_not_inflated_to_full_stock() {
        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        job.feature.bounds = Some(Aabb {
            min: dvec3(0.0, 0.0, 9.5),
            max: dvec3(40.0, 30.0, 10.5),
        });
        job.feature.position = dvec3(20.0, 15.0, 10.0);
        job.feature.primary = 40.0;
        job.feature.secondary = 30.0;
        job.depth = 0.5;
        job.stepover = 8.0;
        job.stock_aabb = Some(Aabb {
            min: dvec3(-100.0, -100.0, 0.0),
            max: dvec3(200.0, 200.0, 20.0),
        });
        let tp = generate(&job, ToolpathId(17)).unwrap();
        let r = job.tool.diameter * 0.5;
        let lead = job.tool.diameter;
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            assert!(
                p.position.x >= -lead - r - 1.0 && p.position.x <= 40.0 + lead + r + 1.0,
                "face path X bloated by stock: {}",
                p.position.x
            );
            assert!(
                p.position.y >= -lead - r - 1.0 && p.position.y <= 30.0 + lead + r + 1.0,
                "face path Y bloated by stock: {}",
                p.position.y
            );
        }
    }

    #[test]
    fn face_spiral_covers_the_face_in_rings() {
        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        job.feature.bounds = Some(Aabb { min: dvec3(0.0, 0.0, 9.5), max: dvec3(40.0, 30.0, 10.5) });
        job.feature.position = dvec3(20.0, 15.0, 10.0);
        job.feature.primary = 40.0;
        job.feature.secondary = 30.0;
        job.depth = 0.5;
        job.stepover = 4.0;
        job.stock_aabb = Some(Aabb { min: dvec3(-1.0, -1.0, 0.0), max: dvec3(41.0, 31.0, 10.0) });
        job.face_pattern = crate::cam::operations::FacePattern::Spiral;
        let tp = generate(&job, ToolpathId(18)).unwrap();
        let r = job.tool.diameter * 0.5;
        let feeds: Vec<DVec3> = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
        let z_cut = feeds.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        let cut: Vec<DVec3> = feeds.iter().copied().filter(|p| (p.z - z_cut).abs() < 1e-6).collect();
        // Rings, not rows: sides along Y longer than two step-overs.
        assert!(
            cut.windows(2).any(|w| (w[1].y - w[0].y).abs() > 2.0 * job.stepover && (w[1].x - w[0].x).abs() < 1e-6),
            "no side along Y — zig-zag rows instead of rings"
        );
        // Every point of the face within reach of the tool at the cut level.
        let near = |x: f64, y: f64| {
            cut.windows(2).any(|w| {
                let (a, c) = (w[0], w[1]);
                let (dx, dy) = (c.x - a.x, c.y - a.y);
                let l2 = dx * dx + dy * dy;
                let t = if l2 > 1e-12 { (((x - a.x) * dx + (y - a.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
                (a.x + t * dx - x).plane_len(a.y + t * dy - y) <= r - 0.02
            })
        };
        for i in 0..=80 {
            for j in 0..=60 {
                let (x, y) = (i as f64 * 0.5, j as f64 * 0.5);
                assert!(near(x, y), "face point ({x}, {y}) not covered by the spiral");
            }
        }
    }

    #[test]
    fn stock_clear_when_stock_smaller_than_feature() {
        let mut job = sample_job(OperationKind::StockClearing, FeatureKind::PlanarFace);
        job.depth = 0.0;
        job.stepdown = 2.0;
        job.stepover = 4.0;
        let stock = Aabb {
            min: dvec3(10.0, 7.5, 0.0),
            max: dvec3(30.0, 22.5, 16.0),
        };
        job.stock_aabb = Some(stock);
        let tp = generate(&job, ToolpathId(40)).unwrap();
        let r = job.tool.diameter * 0.5;
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            // M36: ramp entries start up to 0.2 mm above the stock top (in air).
            if p.position.z > stock.max.z && p.position.z <= stock.max.z + 0.2 + 1e-6 {
                continue;
            }
            assert!(
                tool_engages_material(p.position, job.approach, &job.tool, Some(&stock), None),
                "stock-clear feed must engage small stock {:?}",
                p.position
            );
            assert!(
                p.position.x >= stock.min.x - r - 1.0 && p.position.x <= stock.max.x + r + 1.0,
                "X outside stock envelope {}",
                p.position.x
            );
        }
    }

    #[test]
    fn face_lead_overtravel_preserved_on_feature_edge() {
        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        job.feature.bounds = Some(Aabb {
            min: dvec3(0.0, 0.0, 9.5),
            max: dvec3(40.0, 30.0, 10.5),
        });
        job.feature.position = dvec3(20.0, 15.0, 10.0);
        job.feature.primary = 40.0;
        job.feature.secondary = 30.0;
        job.depth = 0.5;
        job.stepover = 10.0;
        job.stock_aabb = Some(Aabb {
            min: dvec3(-5.0, -5.0, 0.0),
            max: dvec3(45.0, 35.0, 12.0),
        });
        let tp = generate(&job, ToolpathId(41)).unwrap();
        let r = job.tool.diameter * 0.5;
        let past_edge = tp.points.iter().any(|p| {
            p.motion == MotionType::Feed
                && (p.position.x < -0.1
                    || p.position.x > 40.0 + 0.1
                    || p.position.y < -0.1
                    || p.position.y > 30.0 + 0.1)
        });
        assert!(
            past_edge,
            "Planfräsen must keep tool lead past feature edge"
        );
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            assert!(p.position.x >= -r - 2.0 && p.position.x <= 40.0 + r + 2.0);
            assert!(p.position.y >= -r - 2.0 && p.position.y <= 30.0 + r + 2.0);
        }
    }

    #[test]
    fn irregular_feature_boundary_drives_face_region() {
        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        job.feature.position = dvec3(0.0, 0.0, 10.0);
        job.feature.primary = 20.0;
        job.feature.secondary = 20.0;
        job.feature.boundary_polyline = vec![
            dvec3(0.0, 0.0, 10.0),
            dvec3(30.0, 0.0, 10.0),
            dvec3(30.0, 10.0, 10.0),
            dvec3(10.0, 10.0, 10.0),
            dvec3(10.0, 25.0, 10.0),
            dvec3(0.0, 25.0, 10.0),
        ];
        job.depth = 0.5;
        job.stepover = 6.0;
        job.stock_aabb = Some(Aabb {
            min: dvec3(-5.0, -5.0, 0.0),
            max: dvec3(40.0, 40.0, 12.0),
        });
        let frame = CutFrame::from_approach(job.feature.position, job.approach);
        let poly = face_region_polygon(&job, &frame);
        assert!(poly.len() >= 3);
        let tp = generate(&job, ToolpathId(42)).unwrap();
        assert!(tp.length_of(MotionType::Feed) > 0.0);
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            let d = p.position - frame.origin;
            let lx = d.dot(frame.x);
            let ly = d.dot(frame.y);
            if lx > 15.0 && ly > 15.0 {
                panic!("feed inside missing L corner ({lx},{ly})");
            }
        }
    }

    #[test]
    fn feed_segment_without_material_contact_is_stripped() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(10.0, 10.0, 5.0),
        };
        let tool = CuttingToolSpec::end_mill(ToolId(1), "EM6", 6.0);
        let mut pts = vec![
            ToolpathPoint::xyz(dvec3(5.0, 5.0, 2.5), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(8.0, 5.0, 2.5), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(20.0, 20.0, 2.5), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(25.0, 20.0, 2.5), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(30.0, 20.0, 2.5), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(30.0, 20.0, 10.0), MotionType::Rapid),
        ];
        let frame = CutFrame::from_approach(dvec3(5.0, 5.0, 2.5), DVec3::Z);
        let n = filter_path_material_engagement(&mut pts, &frame, &tool, Some(&stock), None);
        assert!(n >= 1, "air-cut feeds must be removed");
        assert!(pts.iter().any(|p| p.motion == MotionType::Rapid));
        assert!(
            pts.iter()
                .filter(|p| p.motion == MotionType::Feed)
                .all(|p| tool_engages_material(p.position, DVec3::Z, &tool, Some(&stock), None))
        );
    }

    /// A bull nose Ø10 r2 whose corner overhangs the stock edge diagonally
    /// above the top: the cylinder would touch, the corner does not.
    #[test]
    fn bull_nose_corner_is_no_contact() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(10.0, 10.0, 5.0),
        };
        let mut tool = CuttingToolSpec::end_mill(ToolId(1), "Torus", 10.0);
        tool.kind = crate::cam::tool::ToolKind::BullNose;
        tool.corner_radius = 2.0;
        tool.flute_length = 20.0;
        // Axis 4.8 beside the edge, tip 0.5 below the top: only the corner
        // (from 3 to 5 off the axis, rising 2) reaches over the stock.
        let tip = dvec3(-4.8, 5.0, 4.5);
        let flat = CuttingToolSpec::end_mill(ToolId(2), "EM10", 10.0);
        assert!(tool_engages_material(tip, DVec3::Z, &flat, Some(&stock), None), "the cylinder touches");
        assert!(!tool_engages_material(tip, DVec3::Z, &tool, Some(&stock), None), "the corner stays clear");
        // Deeper the corner cuts.
        assert!(tool_engages_material(dvec3(-4.8, 5.0, 3.0), DVec3::Z, &tool, Some(&stock), None));
        // Over the stock, tip below the top: contact.
        assert!(tool_engages_material(dvec3(5.0, 5.0, 4.0), DVec3::Z, &tool, Some(&stock), None));
    }

    #[test]
    fn endmill_cylinder_not_modeled_as_tip_ball() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(10.0, 10.0, 20.0),
        };
        let mut tool = CuttingToolSpec::end_mill(ToolId(1), "EM10", 10.0);
        tool.flute_length = 15.0;
        // Tip slightly above stock: a tip-ball of R still intersects; flat cylinder tip→+Z does not.
        let tip = dvec3(5.0, 5.0, 20.0 + 2.0);
        assert!(
            engages_ball(tip, 5.0, Some(&stock), None),
            "ball approximation would still touch"
        );
        assert!(
            !tool_engages_material(tip, DVec3::Z, &tool, Some(&stock), None),
            "EndMill cylinder must not inherit tip-ball contact above stock"
        );
        // At cutting depth inside stock the cylinder engages.
        let tip_cut = dvec3(5.0, 5.0, 10.0);
        assert!(tool_engages_material(
            tip_cut,
            DVec3::Z,
            &tool,
            Some(&stock),
            None
        ));
    }

    #[test]
    fn long_feed_segment_sample_count_scales_with_length() {
        let r = 5.0_f64;
        let ds = engagement_sample_step_mm(r);
        let n_short = segment_sample_count(ds * 3.0, r);
        let n_long = segment_sample_count(ds * 200.0, r);
        assert!(n_long > n_short);
        assert!(n_long >= 200);
        // Spacing must stay ≤ ds even for long segments.
        let spacing = (ds * 200.0) / n_long as f64;
        assert!(spacing <= ds + 1e-9);
    }

    fn face_job_on_rect(min: DVec3, max: DVec3, stock: Aabb, depth: f64) -> ToolpathJobSpec {
        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        let c = (min + max) * 0.5;
        let s = max - min;
        job.feature.bounds = Some(Aabb { min, max });
        job.feature.position = dvec3(c.x, c.y, max.z);
        job.feature.primary = s.x;
        job.feature.secondary = s.y;
        job.feature.depth = 0.0;
        job.depth = depth;
        job.stepdown = depth.max(0.5);
        job.stepover = 3.0;
        job.stock_aabb = Some(stock);
        job.tool = CuttingToolSpec::end_mill(ToolId(1), "EM6", 6.0);
        job
    }

    #[test]
    fn rest_two_disjoint_faces_op2_stays_on_feature2() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(100.0, 40.0, 12.0),
        };
        let mut hf =
            HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 48);
        let job1 = face_job_on_rect(dvec3(5.0, 10.0, 11.5), dvec3(25.0, 30.0, 12.0), stock, 0.5);
        let tp1 = generate_with_rest(&job1, ToolpathId(501), Some(&hf)).unwrap();
        hf.apply_toolpath_append(&tp1, 1.0, 3.0, 0.5);
        let job2 = face_job_on_rect(dvec3(70.0, 10.0, 11.5), dvec3(90.0, 30.0, 12.0), stock, 0.5);
        let tp2 = generate_with_rest(&job2, ToolpathId(502), Some(&hf)).unwrap();
        let r = job2.tool.diameter * 0.5 + 1.0;
        for p in tp2.points.iter().filter(|p| p.motion == MotionType::Feed) {
            assert!(
                p.position.x >= 70.0 - r && p.position.x <= 90.0 + r,
                "op2 feed X {} outside feature2",
                p.position.x
            );
            assert!(
                !(p.position.x >= 5.0
                    && p.position.x <= 25.0
                    && p.position.y >= 10.0
                    && p.position.y <= 30.0),
                "op2 must not feed over feature1 {:?}",
                p.position
            );
        }
    }

    #[test]
    fn rest_second_op_on_already_cleared_patch_skips_air() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(60.0, 40.0, 12.0),
        };
        let mut hf =
            HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 48);
        let job1 = face_job_on_rect(dvec3(0.0, 0.0, 11.5), dvec3(60.0, 40.0, 12.0), stock, 1.0);
        let tp1 = generate_with_rest(&job1, ToolpathId(511), Some(&hf)).unwrap();
        hf.apply_toolpath_append(&tp1, 1.0, job1.tool.diameter * 0.5, 0.5);
        let z_mid = hf.sample_z(30.0, 20.0).unwrap();
        assert!(z_mid < 11.5, "op1 must lower stock top, got {z_mid}");
        let job2 = face_job_on_rect(dvec3(20.0, 10.0, 11.5), dvec3(40.0, 30.0, 12.0), stock, 1.0);
        let tp2_rest = generate_with_rest(&job2, ToolpathId(512), Some(&hf)).unwrap();
        let tp2_none = generate_with_rest(&job2, ToolpathId(513), None).unwrap();
        let feed_rest = tp2_rest.length_of(MotionType::Feed);
        let feed_none = tp2_none.length_of(MotionType::Feed);
        assert!(
            feed_rest < feed_none * 0.5 + 1.0,
            "with rest HF, already-cleared patch must cut far less feed ({feed_rest} vs {feed_none})"
        );
    }

    #[test]
    fn rest_cumulative_hf_keeps_both_ops() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(80.0, 30.0, 10.0),
        };
        let mut hf =
            HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 40);
        let j1 = face_job_on_rect(dvec3(5.0, 5.0, 9.5), dvec3(25.0, 25.0, 10.0), stock, 0.5);
        let j2 = face_job_on_rect(dvec3(50.0, 5.0, 9.5), dvec3(70.0, 25.0, 10.0), stock, 0.5);
        let t1 = generate_with_rest(&j1, ToolpathId(521), Some(&hf)).unwrap();
        hf.apply_toolpath_append(&t1, 1.0, 3.0, 0.5);
        let t2 = generate_with_rest(&j2, ToolpathId(522), Some(&hf)).unwrap();
        hf.apply_toolpath_append(&t2, 1.0, 3.0, 0.5);
        let z1 = hf.sample_z(15.0, 15.0).unwrap();
        let z2 = hf.sample_z(60.0, 15.0).unwrap();
        let z_mid = hf.sample_z(40.0, 15.0).unwrap();
        assert!(z1 < 9.8 && z2 < 9.8, "both zones milled: {z1}, {z2}");
        assert!(
            z_mid > 9.5,
            "gap between features must stay high, got {z_mid}"
        );
    }

    #[test]
    fn rest_no_reset_between_ops() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(50.0, 30.0, 10.0),
        };
        let mut hf =
            HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 32);
        let j1 = face_job_on_rect(dvec3(0.0, 0.0, 9.5), dvec3(20.0, 30.0, 10.0), stock, 1.0);
        let t1 = generate_with_rest(&j1, ToolpathId(531), Some(&hf)).unwrap();
        hf.apply_toolpath_append(&t1, 1.0, 3.0, 0.5);
        let snapshot = hf.sample_z(10.0, 15.0).unwrap();
        let j2 = face_job_on_rect(dvec3(30.0, 0.0, 9.5), dvec3(50.0, 30.0, 10.0), stock, 1.0);
        let t2 = generate_with_rest(&j2, ToolpathId(532), Some(&hf)).unwrap();
        hf.apply_toolpath_append(&t2, 1.0, 3.0, 0.5);
        let after = hf.sample_z(10.0, 15.0).unwrap();
        assert!(
            (after - snapshot).abs() < 0.2,
            "op1 zone must remain lowered after op2 append ({snapshot} → {after})"
        );
    }

    #[test]
    fn rest_small_feature_not_inflated_to_stock() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(200.0, 150.0, 20.0),
        };
        // ~11.2 × 1.1 mm face
        let mut job =
            face_job_on_rect(dvec3(50.0, 70.0, 19.5), dvec3(61.2, 71.1, 20.0), stock, 0.5);
        job.tool = CuttingToolSpec::end_mill(ToolId(1), "EM4", 4.0);
        let tp = generate_with_rest(&job, ToolpathId(541), None).unwrap();
        let lead = job.tool.diameter;
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            assert!(
                p.position.x >= 50.0 - lead - 1.0 && p.position.x <= 61.2 + lead + 1.0,
                "X {} outside small feature+lead",
                p.position.x
            );
            assert!(
                p.position.y >= 70.0 - lead - 1.0 && p.position.y <= 71.1 + lead + 1.0,
                "Y {} outside small feature+lead",
                p.position.y
            );
            assert!(
                p.position.x < 100.0,
                "must not roam full stock X={}",
                p.position.x
            );
        }
    }

    #[test]
    fn rest_some_vs_none_on_cleared_stock() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(40.0, 30.0, 10.0),
        };
        let mut hf =
            HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 32);
        // Pretend whole top already milled to z=9.
        for iy in 0..hf.ny {
            for ix in 0..hf.nx {
                hf.heights[iy * hf.nx + ix] = 9.0;
            }
        }
        let job = face_job_on_rect(dvec3(5.0, 5.0, 9.5), dvec3(35.0, 25.0, 10.0), stock, 0.5);
        let with = generate_with_rest(&job, ToolpathId(551), Some(&hf)).unwrap();
        let without = generate_with_rest(&job, ToolpathId(552), None).unwrap();
        assert!(
            with.length_of(MotionType::Feed) < without.length_of(MotionType::Feed) * 0.35 + 1.0,
            "rest=Some must suppress feeds on already-cleared top ({} vs {})",
            with.length_of(MotionType::Feed),
            without.length_of(MotionType::Feed)
        );
    }

    fn stock_clear_job_on_rect(
        min: DVec3,
        max: DVec3,
        stock: Aabb,
        feature_bound: bool,
    ) -> ToolpathJobSpec {
        let mut job = face_job_on_rect(min, max, stock, 0.0);
        job.operation_kind = OperationKind::StockClearing;
        job.depth = 0.0;
        job.stepdown = 2.0;
        job.stepover = 3.0;
        job.feature_bound_region = feature_bound;
        job.tool = CuttingToolSpec::end_mill(ToolId(1), "EM4", 4.0);
        job
    }

    fn feed_xy_aabb(tp: &Toolpath) -> Option<(f64, f64, f64, f64)> {
        let mut iter = tp.points.iter().filter(|p| p.motion == MotionType::Feed);
        let first = iter.next()?;
        let mut xmin = first.position.x;
        let mut xmax = first.position.x;
        let mut ymin = first.position.y;
        let mut ymax = first.position.y;
        for p in iter {
            xmin = xmin.min(p.position.x);
            xmax = xmax.max(p.position.x);
            ymin = ymin.min(p.position.y);
            ymax = ymax.max(p.position.y);
        }
        Some((xmin, xmax, ymin, ymax))
    }

    /// Test 1: small planar face + overhang — Face and feature-bound StockClear stay local.
    #[test]
    fn regression_small_face_and_bound_stock_clear_not_full_stock() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(200.0, 150.0, 24.0),
        };
        // Face below stock top so StockClear has real overhang (not stub path).
        let face_min = dvec3(50.0, 70.0, 19.5);
        let face_max = dvec3(61.2, 71.1, 20.0);
        let mut face = face_job_on_rect(face_min, face_max, stock, 0.5);
        face.tool = CuttingToolSpec::end_mill(ToolId(1), "EM4", 4.0);
        let clear = stock_clear_job_on_rect(face_min, face_max, stock, true);
        let tp_face = generate_with_rest(&face, ToolpathId(601), None).unwrap();
        let tp_clear = generate_with_rest(&clear, ToolpathId(602), None).unwrap();
        let lead = face.tool.diameter + 1.0;
        for (name, tp) in [("face", &tp_face), ("clear", &tp_clear)] {
            let (xmin, xmax, ymin, ymax) = feed_xy_aabb(tp).expect(name);
            assert!(
                xmax - xmin < 80.0 && ymax - ymin < 40.0,
                "{name} feed AABB ~stock: {xmin}..{xmax} × {ymin}..{ymax}"
            );
            assert!(xmin >= 50.0 - lead - 1.0 && xmax <= 61.2 + lead + 1.0);
            assert!(ymin >= 70.0 - lead - 1.0 && ymax <= 71.1 + lead + 1.0);
        }
    }

    /// Test 2: feature-bound StockClearing must not leave the feature region.
    #[test]
    fn regression_feature_bound_stock_clear_region() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(100.0, 80.0, 20.0),
        };
        let job = stock_clear_job_on_rect(
            dvec3(20.0, 30.0, 14.5),
            dvec3(35.0, 40.0, 15.0),
            stock,
            true,
        );
        let tp = generate_with_rest(&job, ToolpathId(611), None).unwrap();
        let lead = job.tool.diameter + 1.0;
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            assert!(p.position.x >= 20.0 - lead && p.position.x <= 35.0 + lead);
            assert!(p.position.y >= 30.0 - lead && p.position.y <= 40.0 + lead);
        }
    }

    /// Test 3: general StockClearing (no feature bind) keeps stock silhouette.
    #[test]
    fn regression_general_stock_clear_uses_stock_region() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(60.0, 40.0, 16.0),
        };
        // Tiny feature below stock top, unbound clear → feeds span stock (not just the face).
        let job = stock_clear_job_on_rect(
            dvec3(25.0, 18.0, 11.5),
            dvec3(28.0, 20.0, 12.0),
            stock,
            false,
        );
        let tp = generate_with_rest(&job, ToolpathId(621), None).unwrap();
        let (xmin, xmax, ymin, ymax) = feed_xy_aabb(&tp).unwrap();
        assert!(
            xmax - xmin > 20.0 || ymax - ymin > 15.0,
            "unbound clear should span stock, got {xmin}..{xmax} × {ymin}..{ymax}"
        );
        let r = job.tool.diameter * 0.5 + 2.0;
        assert!(xmin >= stock.min.x - r && xmax <= stock.max.x + r);
        assert!(ymin >= stock.min.y - r && ymax <= stock.max.y + r);
    }

    /// Test 4: fully cleared rest → no feed raster, no area-filling rapid grid.
    #[test]
    fn regression_fully_cleared_no_air_raster() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(40.0, 30.0, 10.0),
        };
        let mut hf =
            HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 32);
        for h in hf.heights.iter_mut() {
            *h = 8.0; // below face skim
        }
        let job = face_job_on_rect(dvec3(5.0, 5.0, 9.5), dvec3(35.0, 25.0, 10.0), stock, 0.5);
        let tp = generate_with_rest(&job, ToolpathId(631), Some(&hf)).unwrap();
        assert!(
            tp.length_of(MotionType::Feed) < 1.0,
            "no material → no feed raster ({})",
            tp.length_of(MotionType::Feed)
        );
        assert!(
            tp.length_of(MotionType::Rapid) < 50.0,
            "no area-filling rapid grid ({})",
            tp.length_of(MotionType::Rapid)
        );
        assert!(
            tp.points.iter().any(|p| p.motion == MotionType::Rapid),
            "safe retract must remain"
        );
    }

    /// Test 5: partially cleared → cut only remaining material pockets.
    #[test]
    fn regression_partial_clear_cuts_remaining_only() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(60.0, 40.0, 12.0),
        };
        let mut hf =
            HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 48);
        // Clear left half of the face region.
        hf.mill_disk(15.0, 20.0, 10.5, 18.0);
        let job = face_job_on_rect(dvec3(5.0, 5.0, 11.5), dvec3(55.0, 35.0, 12.0), stock, 0.5);
        let tp = generate_with_rest(&job, ToolpathId(641), Some(&hf)).unwrap();
        assert!(tp.length_of(MotionType::Feed) > 5.0);
        let mut left_feed = 0.0;
        let mut right_feed = 0.0;
        for w in tp.points.windows(2) {
            if w[1].motion != MotionType::Feed || w[0].motion != MotionType::Feed {
                continue;
            }
            let mid = (w[0].position + w[1].position) * 0.5;
            let len = (w[1].position - w[0].position).length();
            if mid.x < 25.0 {
                left_feed += len;
            } else {
                right_feed += len;
            }
        }
        assert!(
            right_feed > left_feed * 1.5 + 1.0,
            "remaining stock is on the right: left={left_feed} right={right_feed}"
        );
        // Links between runs stay as Rapids at safe Z.
        assert!(tp.points.iter().any(|p| p.motion == MotionType::Rapid));
    }

    /// Test 6: Rapids / plunges without following cut are purged; retract kept.
    #[test]
    fn regression_rapid_plunge_air_purge() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(10.0, 10.0, 5.0),
        };
        let tool = CuttingToolSpec::end_mill(ToolId(1), "EM6", 6.0);
        let mut pts = vec![
            ToolpathPoint::xyz(dvec3(5.0, 5.0, 20.0), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(5.0, 5.0, 3.0), MotionType::Rapid), // plunge approach
            ToolpathPoint::xyz(dvec3(5.0, 5.0, 2.5), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(8.0, 5.0, 2.5), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(8.0, 5.0, 20.0), MotionType::Rapid),
            // Air grid over empty area
            ToolpathPoint::xyz(dvec3(40.0, 40.0, 20.0), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(40.0, 40.0, 3.0), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(40.0, 40.0, 2.5), MotionType::Feed), // orphan plunge
            ToolpathPoint::xyz(dvec3(45.0, 40.0, 20.0), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(50.0, 40.0, 20.0), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(50.0, 40.0, 3.0), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(50.0, 40.0, 2.5), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(55.0, 40.0, 2.5), MotionType::Feed), // air cut
            ToolpathPoint::xyz(dvec3(55.0, 40.0, 20.0), MotionType::Rapid),
        ];
        let frame = CutFrame::from_approach(dvec3(5.0, 5.0, 0.0), DVec3::Z);
        let _ = filter_path_material_engagement(&mut pts, &frame, &tool, Some(&stock), None);
        assert!(pts.iter().any(|p| p.motion == MotionType::Rapid));
        let feeds: Vec<_> = pts
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .map(|p| p.position)
            .collect();
        assert!(!feeds.is_empty());
        assert!(feeds.iter().all(|p| p.x < 15.0 && p.y < 15.0));
        assert!(pts.last().unwrap().motion == MotionType::Rapid);
        assert!(frame.local(pts.last().unwrap().position).z >= 19.0);
    }

    #[test]
    fn cutframe_roundtrip_and_handedness() {
        let origin = dvec3(10.0, -3.0, 7.0);
        for approach in [
            DVec3::Z,
            dvec3(0.0, 0.3, 0.95).normalize(),
            dvec3(0.3, 0.4, 0.866).normalize(),
            dvec3(1.0, 0.0, 0.0),
        ] {
            let f = CutFrame::from_approach(origin, approach);
            assert!((f.handedness_det() - 1.0).abs() < 1e-9, "right-handed");
            assert!((f.x.length() - 1.0).abs() < 1e-9);
            assert!((f.y.length() - 1.0).abs() < 1e-9);
            assert!((f.z.length() - 1.0).abs() < 1e-9);
            assert!(f.x.dot(f.y).abs() < 1e-9);
            assert!(f.y.dot(f.z).abs() < 1e-9);
            assert!(f.z.dot(f.x).abs() < 1e-9);
            let p = dvec3(1.5, -2.0, 4.0);
            let back = f.world(f.local(p));
            assert!((back - p).length() < 1e-9, "point roundtrip");
            let d = dvec3(0.2, -0.5, 0.8).normalize();
            let d_back = f.world_dir(f.local_dir(d));
            assert!(
                (d_back - d).length() < 1e-9,
                "dir roundtrip (no translation)"
            );
            // Identity for Z approach + origin 0 on a local point.
            if (approach - DVec3::Z).length() < 1e-12 && origin.length() < 1e-12 {
                let l = dvec3(3.0, 4.0, 5.0);
                assert!((f.world(l) - l).length() < 1e-9);
            }
        }
    }

    #[test]
    fn half_extents_prefer_polyline_over_world_aabb() {
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        // Small 10×2 rectangle rotated 45° about Z (diamond in XY).
        let hx0 = 5.0_f64;
        let hy0 = 1.0_f64;
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let corners = [
            dvec3(s * (hx0 - hy0), s * (hx0 + hy0), 0.0),
            dvec3(s * (-hx0 - hy0), s * (-hx0 + hy0), 0.0),
            dvec3(s * (-hx0 + hy0), s * (-hx0 - hy0), 0.0),
            dvec3(s * (hx0 + hy0), s * (hx0 - hy0), 0.0),
        ];
        // Rebuild axis-aligned then rotate: simpler polyline
        job.feature.boundary_polyline = vec![
            dvec3(5.0, 1.0, 0.0),
            dvec3(-5.0, 1.0, 0.0),
            dvec3(-5.0, -1.0, 0.0),
            dvec3(5.0, -1.0, 0.0),
            dvec3(5.0, 1.0, 0.0),
        ]
        .into_iter()
        .map(|p| {
            // rotate 45°
            dvec3(s * (p.x - p.y), s * (p.x + p.y), 0.0)
        })
        .collect();
        let _ = corners;
        job.feature.primary = 0.0;
        job.feature.secondary = 0.0;
        // Huge world AABB would inflate old half_extents to ~100.
        job.feature.bounds = Some(Aabb {
            min: dvec3(-100.0, -100.0, -50.0),
            max: dvec3(100.0, 100.0, 50.0),
        });
        let (hx, hy) = half_extents(&job, &frame);
        assert!(
            hx < 12.0 && hy < 12.0,
            "extents must follow polyline, not world AABB: {hx}×{hy}"
        );
        assert!(
            hx > 3.0 && hy > 0.5,
            "must still cover the feature: {hx}×{hy}"
        );
    }

    #[test]
    fn half_extents_circle_polyline_near_radius() {
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        let r = 12.0_f64;
        let n = 48usize;
        job.feature.boundary_polyline = (0..=n)
            .map(|i| {
                let a = std::f64::consts::TAU * i as f64 / n as f64;
                dvec3(r * a.cos(), r * a.sin(), 0.0)
            })
            .collect();
        job.feature.primary = 0.0;
        job.feature.secondary = 0.0;
        job.feature.bounds = Some(Aabb {
            min: dvec3(-50.0, -50.0, -1.0),
            max: dvec3(50.0, 50.0, 1.0),
        });
        let (hx, hy) = half_extents(&job, &frame);
        assert!((hx - r).abs() < 0.3 && (hy - r).abs() < 0.3, "{hx} {hy}");
    }

    #[test]
    fn half_extents_fallback_without_polyline() {
        let frame = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        job.feature.boundary_polyline.clear();
        job.feature.primary = 40.0;
        job.feature.secondary = 20.0;
        job.feature.bounds = None;
        let (hx, hy) = half_extents(&job, &frame);
        assert!((hx - 20.0).abs() < 1e-9 && (hy - 10.0).abs() < 1e-9);
    }

    #[test]
    fn rapid_rebuild_follows_tilted_approach_axis() {
        let approach = dvec3(0.0, 0.3, 0.95).normalize();
        let origin = dvec3(0.0, 0.0, 0.0);
        let frame = CutFrame::from_approach(origin, approach);
        let tool = CuttingToolSpec::end_mill(ToolId(1), "EM6", 6.0);
        let stock = Aabb {
            min: dvec3(-20.0, -20.0, -5.0),
            max: dvec3(20.0, 20.0, 5.0),
        };
        // Two cutting runs in the cut plane (local z = 0), separated in local X.
        let p0 = frame.world(dvec3(-8.0, 0.0, 0.0));
        let p1 = frame.world(dvec3(-4.0, 0.0, 0.0));
        let p2 = frame.world(dvec3(4.0, 0.0, 0.0));
        let p3 = frame.world(dvec3(8.0, 0.0, 0.0));
        let retract = frame.world(dvec3(8.0, 0.0, 10.0));
        let mut pts = vec![
            ToolpathPoint::xyz(frame.world(dvec3(-8.0, 0.0, 10.0)), MotionType::Rapid),
            ToolpathPoint::xyz(p0, MotionType::Feed),
            ToolpathPoint::xyz(p1, MotionType::Feed),
            ToolpathPoint::xyz(frame.world(dvec3(-4.0, 0.0, 10.0)), MotionType::Rapid),
            // air feed far away (no stock engagement at tip above)
            ToolpathPoint::xyz(dvec3(100.0, 100.0, 0.0), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(105.0, 100.0, 0.0), MotionType::Feed),
            ToolpathPoint::xyz(frame.world(dvec3(4.0, 0.0, 10.0)), MotionType::Rapid),
            ToolpathPoint::xyz(p2, MotionType::Feed),
            ToolpathPoint::xyz(p3, MotionType::Feed),
            ToolpathPoint::xyz(retract, MotionType::Rapid),
        ];
        let _ = filter_path_material_engagement(&mut pts, &frame, &tool, Some(&stock), None);
        assert!(pts.iter().any(|p| p.motion == MotionType::Feed));
        // Every Rapid→Rapid or Feed→Rapid / Rapid→Feed step that changes height
        // must move primarily along approach (local XY nearly constant when plunging).
        for w in pts.windows(2) {
            if w[0].motion == MotionType::Rapid && w[1].motion == MotionType::Rapid {
                let a = frame.local(w[0].position);
                let b = frame.local(w[1].position);
                // Link plane: both at link Z, move in local XY only.
                assert!(
                    (a.z - b.z).abs() < 0.05,
                    "XY rapid must stay on link plane: {a:?} → {b:?}"
                );
            }
            if w[0].motion == MotionType::Rapid && w[1].motion == MotionType::Feed {
                let a = frame.local(w[0].position);
                let b = frame.local(w[1].position);
                assert!(
                    (a.x - b.x).abs() < 0.05 && (a.y - b.y).abs() < 0.05,
                    "plunge must be along tool axis: {a:?} → {b:?}"
                );
                assert!(a.z > b.z + 0.5, "plunge from retract toward cut");
            }
        }
        let last_l = frame.local(pts.last().unwrap().position);
        assert!(
            last_l.z > 5.0,
            "final retract along approach, local_z={}",
            last_l.z
        );
    }

    #[test]
    fn rapid_rebuild_world_z_approach_unchanged() {
        let frame = CutFrame::from_approach(dvec3(5.0, 5.0, 0.0), DVec3::Z);
        let tool = CuttingToolSpec::end_mill(ToolId(1), "EM6", 6.0);
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(10.0, 10.0, 5.0),
        };
        let mut pts = vec![
            ToolpathPoint::xyz(dvec3(5.0, 5.0, 20.0), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(5.0, 5.0, 2.5), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(8.0, 5.0, 2.5), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(8.0, 5.0, 20.0), MotionType::Rapid),
        ];
        let _ = filter_path_material_engagement(&mut pts, &frame, &tool, Some(&stock), None);
        assert!(pts.iter().any(|p| p.motion == MotionType::Feed));
        let last = pts.last().unwrap();
        assert_eq!(last.motion, MotionType::Rapid);
        assert!((last.position.z - 20.0).abs() < 0.1);
        assert!((last.position.x - 8.0).abs() < 0.1);
    }

    /// Test 7: cumulative Face + feature-bound StockClear share one HeightField.
    #[test]
    fn regression_cumulative_face_then_bound_stock_clear() {
        let stock = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(80.0, 50.0, 16.0),
        };
        let mut hf =
            HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 40);
        let face = face_job_on_rect(dvec3(10.0, 10.0, 11.5), dvec3(30.0, 30.0, 12.0), stock, 0.5);
        let mut clear = stock_clear_job_on_rect(
            dvec3(40.0, 10.0, 11.5),
            dvec3(60.0, 30.0, 12.0),
            stock,
            true,
        );
        clear.stepdown = 3.0;
        let t1 = generate_with_rest(&face, ToolpathId(651), Some(&hf)).unwrap();
        hf.apply_toolpath_append(&t1, 1.0, face.tool.diameter * 0.5, 0.5);
        let z_after_face = hf.sample_z(20.0, 20.0).unwrap();
        let z_clear_before = hf.sample_z(50.0, 20.0).unwrap();
        let t2 = generate_with_rest(&clear, ToolpathId(652), Some(&hf)).unwrap();
        hf.apply_toolpath_append(&t2, 1.0, clear.tool.diameter * 0.5, 0.5);
        let z_face_zone = hf.sample_z(20.0, 20.0).unwrap();
        let z_clear_zone = hf.sample_z(50.0, 20.0).unwrap();
        assert!(
            (z_face_zone - z_after_face).abs() < 0.3,
            "face zone must not reset between ops ({z_after_face} → {z_face_zone})"
        );
        assert!(
            z_clear_before > 15.0 && z_clear_zone <= 12.2,
            "bound clear must lower overhang to feature plane ({z_clear_before} → {z_clear_zone})"
        );
        let lead = clear.tool.diameter + 1.0;
        for p in t2.points.iter().filter(|p| p.motion == MotionType::Feed) {
            assert!(p.position.x >= 40.0 - lead && p.position.x <= 60.0 + lead);
        }
    }

    #[test]
    fn playback_advances_on_stock_facing_path() {
        use crate::cam::playback::ToolpathPlayback;
        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        job.depth = 0.5;
        job.stepdown = 2.0;
        job.stock_aabb = Some(Aabb {
            min: dvec3(-5.0, -5.0, 0.0),
            max: dvec3(45.0, 35.0, 16.0),
        });
        let tp = generate(&job, ToolpathId(99)).unwrap();
        assert!(tp.segment_count() > 10, "segments={}", tp.segment_count());
        assert!(tp.total_length() > 1.0, "length={}", tp.total_length());
        let mut pb = ToolpathPlayback::default();
        pb.playing = true;
        pb.speed = 500.0; // units/s along polyline
        let mut progressed = false;
        for _ in 0..200 {
            pb.tick(&tp, 0.05);
            if pb.progress > 0.05 {
                progressed = true;
                break;
            }
        }
        assert!(progressed, "playback stuck at {}", pb.progress);
    }

    #[test]
    fn face_layers_from_stock_top_with_stepdown() {
        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        // Face at z=10; stock top at z=16 → 6 mm overhang; skim 0.5; stepdown 2.
        job.depth = 0.5;
        job.stepdown = 2.0;
        job.stock_aabb = Some(Aabb {
            min: dvec3(-5.0, -5.0, 0.0),
            max: dvec3(45.0, 35.0, 16.0),
        });
        let tp = generate(&job, ToolpathId(14)).unwrap();
        let face_z = job.feature.position.z;
        let mut feed_zs: Vec<f64> = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .map(|p| p.position.z)
            .collect();
        feed_zs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        feed_zs.dedup_by(|a, b| (*a - *b).abs() < 1e-3);
        assert!(
            feed_zs.len() >= 3,
            "stock overhang must force stepdown layers, got {feed_zs:?}"
        );
        let z_min = *feed_zs.first().unwrap();
        let z_max = *feed_zs.last().unwrap();
        assert!(
            (z_min - (face_z - 0.5)).abs() < 0.15,
            "final layer near face−depth, got {z_min} face={face_z}"
        );
        assert!(
            z_max > face_z + 1.0,
            "first layers must cut stock above face, max_z={z_max} face={face_z}"
        );
    }

    /// Stock wider than one tool Ø beside an outer contour that does not cut
    /// through: rings outward clear it to the contour depth (a single loop
    /// left a ring standing on the part). Through cuts and stock within one
    /// tool Ø keep the single loop.
    #[test]
    fn contour_clears_stock_beyond_one_tool_diameter() {
        use crate::cam::engagement_guard::{GuardParams, check_toolpath_engagement};
        use crate::cam::heightfield::RemovalProfile;
        let job_with = |stock: Aabb, depth: f64| {
            let mut job = sample_job(OperationKind::ContourMilling, FeatureKind::Contour);
            job.depth = depth;
            job.stepdown = 1.0;
            job.lead_in = LeadStrategy::None;
            job.feature.boundary_polyline = vec![
                dvec3(0.0, 0.0, 10.0),
                dvec3(40.0, 0.0, 10.0),
                dvec3(40.0, 30.0, 10.0),
                dvec3(0.0, 30.0, 10.0),
                dvec3(0.0, 0.0, 10.0),
            ];
            job.stock_aabb = Some(stock);
            job.feature.outer_part_contour = true;
            job
        };
        let outside = |x: f64, y: f64| x < -0.5 || x > 40.5 || y < -0.5 || y > 30.5;
        // 20 mm allowance, contour 5 deep into a 12 high stock (not through).
        let stock = Aabb { min: dvec3(-20.0, -20.0, 0.0), max: dvec3(60.0, 50.0, 12.0) };
        let job = job_with(stock, 5.0);
        let r = job.tool.diameter * 0.5;
        let tp = generate(&job, ToolpathId(15)).unwrap();
        let mut hf = HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 320);
        let before = hf.clone();
        hf.apply_toolpath(&tp, 1.0, r, 0.25);
        let mut worst = (f64::NEG_INFINITY, 0.0, 0.0);
        let mut y = -19.75;
        while y < 50.0 {
            let mut x = -19.75;
            while x < 60.0 {
                if outside(x, y) {
                    let z = hf.sample_z(x, y).unwrap();
                    if z > worst.0 {
                        worst = (z, x, y);
                    }
                }
                x += 0.5;
            }
            y += 0.5;
        }
        assert!(worst.0 < 5.0 + 0.3, "stock left standing: z {:.2} at ({:.2},{:.2})", worst.0, worst.1, worst.2);
        let p = GuardParams {
            tool_radius: r,
            stepdown: job.stepdown,
            profile: RemovalProfile::FlatEnd,
            tool_axis_world: DVec3::Z,
            removal_step: 0.25,
            allow_plunge: false,
            max_ramp_tan: 2.0_f64.to_radians().tan(),
            helix_min_ratio: 1.3,
            helix_max_ratio: None,
            outside_clearance: job.entry.outside_clearance_mm(job.tool.diameter),
            thread_ring: None,
            row_depth: None,
            strip_depth: None,
        };
        let v = check_toolpath_engagement(&tp, &before, &p);
        assert!(v.is_none(), "{}", v.unwrap().message_de());
        // Through cut (12 deep): the frame falls off — the single loop only.
        let tp = generate(&job_with(stock, 12.0), ToolpathId(16)).unwrap();
        let far = tp.points.iter().filter(|q| q.motion == MotionType::Feed).map(|q| (-q.position.x).max(q.position.x - 40.0)).fold(f64::NEG_INFINITY, f64::max);
        assert!(far < r + 1.0, "through cut cleared the frame: feed {far:.2} mm beside the contour");
        // Stock within one tool Ø of the part, corners included (the loop
        // rounds the corners): the single loop clears it already.
        let m = (2.0 * r - 0.5) / 2.0_f64.sqrt();
        let near = Aabb { min: dvec3(-m, -m, 0.0), max: dvec3(40.0 + m, 30.0 + m, 12.0) };
        let tp = generate(&job_with(near, 5.0), ToolpathId(17)).unwrap();
        let far = tp.points.iter().filter(|q| q.motion == MotionType::Feed).map(|q| (-q.position.x).max(q.position.x - 40.0)).fold(f64::NEG_INFINITY, f64::max);
        assert!(far < r + 1.0, "extra rings within one tool Ø: feed {far:.2} mm beside the contour");
    }

    /// A plate outline with R6 corners (Sample Plate): the contour runs one
    /// tool radius off the straight walls — the arc's chord sagitta was taken
    /// from the 68 mm side and left the part 0.95 mm oversize.
    #[test]
    fn contour_beside_a_straight_wall_after_an_arc_is_to_size() {
        let mut job = sample_job(OperationKind::ContourMilling, FeatureKind::Contour);
        job.depth = 1.0;
        job.stepdown = 1.0;
        job.lead_in = LeadStrategy::None;
        let (w, h, rc, n) = (80.0, 50.0, 6.0, 6);
        let mut poly = Vec::new();
        for (cx, cy, a0) in [(w - rc, rc, -90.0_f64), (w - rc, h - rc, 0.0), (rc, h - rc, 90.0), (rc, rc, 180.0)] {
            for i in 0..=n {
                let a = (a0 + 90.0 * i as f64 / n as f64).to_radians();
                poly.push(dvec3(cx + rc * a.cos(), cy + rc * a.sin(), 10.0));
            }
        }
        poly.push(poly[0]);
        job.feature.boundary_polyline = poly;
        job.stock_aabb = Some(Aabb { min: dvec3(-1.0, -1.0, 0.0), max: dvec3(81.0, 51.0, 11.0) });
        let tp = generate(&job, ToolpathId(18)).unwrap();
        eprintln!("DBGT {:?}", tp.points.iter().filter(|p| p.motion == MotionType::Feed).take(40).map(|p| format!("({:.2},{:.2},{:.2})", p.position.x, p.position.y, p.position.z)).collect::<Vec<_>>());
        let r = job.tool.diameter * 0.5;
        // Tool centre beside the left wall (x = 0) in the middle of the side.
        let x = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed && (p.position.y - 25.0).abs() < 20.0 && p.position.x < 20.0)
            .map(|p| p.position.x)
            .fold(f64::INFINITY, f64::min);
        // Arc chords of 1.57 mm at 15°: sagitta 0.05 mm at most.
        assert!((x + r).abs() < 0.06, "tool centre at x {x:.3}, wall at 0, want {:.3}", -r);
    }

    /// Konturfräsen with finishing in the last passes: the roughing (rings
    /// and loop) stays wall 2 × 0.3 off the wall and floor 1 × 0.2 above the
    /// floor; the wall passes come in 0.3 each to one radius off the wall;
    /// nothing is left; every move passes the engagement guard. Through cut:
    /// no floor allowance.
    #[test]
    fn contour_finishes_wall_and_floor_in_its_last_passes() {
        use crate::cam::engagement_guard::{GuardParams, check_toolpath_engagement};
        use crate::cam::heightfield::RemovalProfile;
        let stock = Aabb { min: dvec3(-20.0, -20.0, 0.0), max: dvec3(60.0, 50.0, 12.0) };
        let mut job = sample_job(OperationKind::ContourMilling, FeatureKind::Contour);
        job.depth = 5.0;
        job.stepdown = 1.0;
        job.lead_in = LeadStrategy::None;
        job.feature.boundary_polyline = vec![
            dvec3(0.0, 0.0, 10.0),
            dvec3(40.0, 0.0, 10.0),
            dvec3(40.0, 30.0, 10.0),
            dvec3(0.0, 30.0, 10.0),
            dvec3(0.0, 0.0, 10.0),
        ];
        job.feature.outer_part_contour = true;
        job.stock_aabb = Some(stock);
        job.finish.wall_passes = 2;
        job.finish.wall_step = 0.3;
        job.finish.floor_passes = 1;
        job.finish.floor_step = 0.2;
        let r = job.tool.diameter * 0.5;
        let tp = generate(&job, ToolpathId(19)).unwrap();
        let feeds: Vec<DVec3> = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
        // Beside the left wall (x = 0), middle of the side: centre positions.
        let mut xs: Vec<f64> = feeds
            .windows(2)
            .filter(|w| {
                (w[0].x - w[1].x).abs() < 1e-6
                    && w[0].x < 0.0
                    && w[0].x > -r - 1.0
                    && w[0].y.min(w[1].y) < 15.0
                    && w[0].y.max(w[1].y) > 15.0
            })
            .map(|w| (w[0].x * 100.0).round() / 100.0)
            .collect();
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        xs.dedup();
        for want in [-r - 0.6, -r - 0.3, -r] {
            assert!(xs.iter().any(|x| (x - want).abs() < 0.02), "no pass at x {want:.2}: {xs:?}");
        }
        assert!(xs.iter().all(|x| *x <= -r + 0.02), "into the wall: {xs:?}");
        // Roughing (x ≤ −r−0.6) never below the floor allowance (z 5.2).
        let low_rough = feeds.iter().filter(|p| p.x < -r - 0.55 && p.x > -r - 0.65).map(|p| p.z).fold(f64::INFINITY, f64::min);
        assert!(low_rough > 5.2 - 1e-6 || (low_rough - 5.0).abs() < 1e-6, "rough loop at z {low_rough:.3}");
        assert!(feeds.iter().any(|p| (p.z - 5.2).abs() < 1e-6), "no roughing level at the floor allowance");
        // Nothing left beside the part above the floor; guard ok.
        let mut hf = HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 320);
        let before = hf.clone();
        hf.apply_toolpath(&tp, 1.0, r, 0.25);
        let mut y = -19.75;
        while y < 50.0 {
            let mut x = -19.75;
            while x < 60.0 {
                if x < -0.5 || x > 40.5 || y < -0.5 || y > 30.5 {
                    let z = hf.sample_z(x, y).unwrap();
                    assert!(z < 5.0 + 0.1, "stock left: z {z:.2} at ({x:.2},{y:.2})");
                }
                x += 0.5;
            }
            y += 0.5;
        }
        let p = GuardParams {
            tool_radius: r,
            stepdown: job.stepdown,
            profile: RemovalProfile::FlatEnd,
            tool_axis_world: DVec3::Z,
            removal_step: 0.25,
            allow_plunge: false,
            max_ramp_tan: 2.0_f64.to_radians().tan(),
            helix_min_ratio: 1.3,
            helix_max_ratio: None,
            outside_clearance: job.entry.outside_clearance_mm(job.tool.diameter),
            thread_ring: None,
            row_depth: None,
            strip_depth: None,
        };
        let v = check_toolpath_engagement(&tp, &before, &p);
        assert!(v.is_none(), "{}", v.unwrap().message_de());
        // Through cut: the floor allowance does not apply (no level at 0.2).
        job.depth = 12.0;
        let tp = generate(&job, ToolpathId(20)).unwrap();
        assert!(!tp.points.iter().any(|p| p.motion == MotionType::Feed && (p.position.z - 0.2).abs() < 1e-6), "floor allowance on a through cut");
    }

    #[test]
    fn contour_polyline_offset_near_tool_radius() {
        let mut job = sample_job(OperationKind::ContourMilling, FeatureKind::Contour);
        job.depth = 1.0;
        job.stepdown = 1.0;
        job.lead_in = LeadStrategy::None;
        // 40×30 rectangle around feature centre (20,15,10).
        job.feature.boundary_polyline = vec![
            dvec3(0.0, 0.0, 10.0),
            dvec3(40.0, 0.0, 10.0),
            dvec3(40.0, 30.0, 10.0),
            dvec3(0.0, 30.0, 10.0),
            dvec3(0.0, 0.0, 10.0),
        ];
        let tp = generate(&job, ToolpathId(15)).unwrap();
        let r = job.tool.diameter * 0.5;
        // Feed points should sit ~R outside the left edge x=0 → x ≈ -R in world
        // (frame origin at top-center ≈ (20,15,10)).
        let mut min_x = f64::INFINITY;
        for p in &tp.points {
            if p.motion == MotionType::Feed {
                min_x = min_x.min(p.position.x);
            }
        }
        assert!(
            (min_x - (0.0 - r)).abs() < 1.5,
            "contour offset min_x={min_x}, expect ≈ {}",
            -r
        );
    }

    #[test]
    fn contour_retracts_above_island() {
        use crate::cam::toolpath_job::IslandObstacle;
        let mut job = sample_job(OperationKind::ContourMilling, FeatureKind::Contour);
        job.depth = 2.0;
        job.stepdown = 2.0;
        job.islands.push(IslandObstacle {
            center_world: dvec3(20.0, 15.0, 15.0),
            radius: 8.0,
            height: 12.0,
            name: "Zapfen".into(),
        });
        let tp = generate(&job, ToolpathId(13)).expect("contour with island");
        assert!(tp.length_of(MotionType::Feed) > 0.0);
        let face_z = job.feature.position.z;
        let min_retract = face_z + job.clearance + 12.0 - 1e-6;
        let boss_r = 8.0;
        for p in &tp.points {
            if p.motion != MotionType::Rapid {
                continue;
            }
            let d = ((p.position.x - 20.0).powi(2) + (p.position.y - 15.0).powi(2)).sqrt();
            if d < boss_r {
                assert!(
                    p.position.z >= min_retract,
                    "contour rapid through hub at z={:.2}, need ≥ {:.2}",
                    p.position.z,
                    min_retract
                );
            }
        }
    }

    #[test]
    fn pocket_helix_has_path() {
        let tp = generate(
            &sample_job(OperationKind::PocketMilling, FeatureKind::Pocket),
            ToolpathId(2),
        )
        .unwrap();
        assert!(tp.points.len() > 10);
    }

    /// Pocket spiral inside out (accepted 2026-12-04): each layer starts on
    /// the innermost ring and ends on the outermost; rings run
    /// counter-clockwise seen from the tool (material outside, right of the
    /// way = climb milling with M3).
    #[test]
    fn pocket_spiral_runs_inside_out_climb() {
        let mut job = sample_job(OperationKind::PocketMilling, FeatureKind::Pocket);
        let c = job.feature.position;
        job.feature.boundary_polyline = vec![
            c + dvec3(-20.0, -15.0, 0.0),
            c + dvec3(20.0, -15.0, 0.0),
            c + dvec3(20.0, 15.0, 0.0),
            c + dvec3(-20.0, 15.0, 0.0),
            c + dvec3(-20.0, -15.0, 0.0),
        ];
        let tp = generate(&job, ToolpathId(12)).expect("pocket");
        let cuts: Vec<DVec3> = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed && p.role == crate::cam::toolpath::MoveRole::Cut)
            .map(|p| p.position)
            .collect();
        assert!(cuts.len() > 20);
        // Top layer: distance from the centre grows from its first to its last cut.
        let z0 = cuts.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
        let layer: Vec<DVec3> = cuts.iter().copied().filter(|p| (p.z - z0).abs() < 1e-6).collect();
        let r = |p: &DVec3| (p.x - c.x).plane_len(p.y - c.y);
        let n = layer.len();
        let first = layer[..n / 4].iter().map(r).sum::<f64>() / (n / 4) as f64;
        let last = layer[n - n / 4..].iter().map(r).sum::<f64>() / (n / 4) as f64;
        assert!(last > first + 1.0, "not inside out: {first:.2} → {last:.2}");
        // Counter-clockwise about the centre (angular momentum > 0).
        let mut turn = 0.0;
        for w in layer.windows(2) {
            let (a, d) = (w[0] - c, w[1] - w[0]);
            turn += a.x * d.y - a.y * d.x;
        }
        assert!(turn > 0.0, "rings not counter-clockwise (climb): {turn:.1}");
    }

    #[test]
    fn pocket_zigzag_avoids_center_island() {
        use crate::cam::toolpath_job::IslandObstacle;
        let mut job = sample_job(OperationKind::PocketMilling, FeatureKind::Pocket);
        job.islands.push(IslandObstacle {
            center_world: dvec3(20.0, 15.0, 12.0),
            radius: 6.0,
            height: 5.0,
            name: "Insel".into(),
        });
        let tp = generate(&job, ToolpathId(11)).expect("pocket with island");
        assert!(tp.length_of(MotionType::Feed) > 0.0);
        // The island (5 mm above the floor) blocks only the layers below its
        // top (+ floor allowance); above it the rows pass over it (accepted
        // 2026-12-04).
        let floor = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .map(|p| p.position.z)
            .fold(f64::INFINITY, f64::min)
            - job.floor_allowance.max(0.0);
        let top = floor + 5.0 + job.floor_allowance.max(0.0);
        // Tool radius off the island (2026-12-18: no fixed margin, the
        // island is finished to size like the wall).
        let keep = 6.0 + 5.0;
        let mut over = 0;
        for p in &tp.points {
            if p.motion != MotionType::Feed {
                continue;
            }
            let d = ((p.position.x - 20.0).powi(2) + (p.position.y - 15.0).powi(2)).sqrt();
            if p.position.z >= top - 1e-6 {
                over += usize::from(d < keep - 1e-6);
                continue;
            }
            assert!(
                d + 1e-6 >= keep,
                "pocket feed {:?} inside island keep-out below its top {top:.2}",
                p.position
            );
        }
        assert!(over > 0, "no feed over the island above its top {top:.2}");
    }

    /// Taschenfräsen finishes an island to size (2026-12-18): the clearing
    /// keeps the wall allowance off it, the wall finishing passes run
    /// clockwise rings around it down to its foot, the last tool radius off
    /// it; without wall passes the clearing's island ring is that last one.
    #[test]
    fn pocket_finishes_island_to_size() {
        use crate::cam::operations::RoughFinish;
        use crate::cam::toolpath_job::IslandObstacle;
        let (cx, cy, ri, r) = (20.0, 15.0, 6.0, 5.0);
        let closest = |tp: &Toolpath, top: f64| -> (f64, Vec<DVec3>) {
            let mut best = f64::INFINITY;
            let mut at = Vec::new();
            for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed && p.position.z < top - 1e-6) {
                let d = (p.position.x - cx).plane_len(p.position.y - cy);
                best = best.min(d);
                if (d - (ri + r)).abs() < 0.05 {
                    at.push(p.position);
                }
            }
            (best, at)
        };
        for passes in [2u32, 0] {
            let mut job = sample_job(OperationKind::PocketMilling, FeatureKind::Pocket);
            job.islands.push(IslandObstacle {
                center_world: dvec3(cx, cy, 12.0),
                radius: ri,
                height: 5.0,
                name: "Zapfen".into(),
            });
            // Room for the tool between island and wall (60 × 50 around it).
            job.feature.primary = 60.0;
            job.feature.secondary = 50.0;
            job.feature.boundary_polyline =
                [(-10.0, -10.0), (50.0, -10.0), (50.0, 40.0), (-10.0, 40.0), (-10.0, -10.0)].map(|(x, y)| dvec3(x, y, 10.0)).to_vec();
            job.rough_finish = RoughFinish::Single;
            job.finish.wall_passes = passes;
            job.finish.wall_step = 0.3;
            let tp = generate(&job, ToolpathId(12)).expect("pocket with island");
            let floor = tp
                .points
                .iter()
                .filter(|p| p.motion == MotionType::Feed)
                .map(|p| p.position.z)
                .fold(f64::INFINITY, f64::min);
            let top = floor + 5.0;
            let (best, at) = closest(&tp, top);
            assert!(best >= ri + r - 1e-6, "{passes} passes: feed {best:.3} into the island (tool radius {r})");
            assert!(best <= ri + r + 0.05, "{passes} passes: island not finished to size, nearest {best:.3}");
            // All the way round, down to the island foot.
            assert!(at.iter().any(|p| (p.z - floor).abs() < 1e-6), "{passes} passes: no ring at the foot");
            let quadrants = at.iter().fold([false; 4], |mut q, p| {
                q[usize::from(p.x > cx) + 2 * usize::from(p.y > cy)] = true;
                q
            });
            assert!(quadrants.iter().all(|&q| q), "{passes} passes: ring not all round");
            if passes > 0 {
                // Clockwise around the island (climb milling).
                let ring: Vec<DVec3> = at.iter().filter(|p| (p.z - floor).abs() < 1e-6).copied().collect();
                let mut turn = 0.0;
                for w in ring.windows(2) {
                    let (a, d) = (w[0] - dvec3(cx, cy, 0.0), w[1] - w[0]);
                    turn += a.x * d.y - a.y * d.x;
                }
                assert!(turn < 0.0, "island ring not clockwise (climb): {turn:.1}");
            }
        }
    }

    /// Rest trochoid: neighbouring loops are linked by circles shifted by at most
    /// the engagement — one helix entry per level and run, not per loop.
    #[test]
    fn rest_trochoid_links_neighbouring_loops() {
        let mut job = sample_job(OperationKind::AdaptiveClearing, FeatureKind::PlanarFace);
        job.tool.diameter = 2.0;
        job.tool.flute_length = 20.0;
        job.stepover = 0.5;
        job.stepdown = 1.0;
        job.depth = 2.0;
        let c = job.feature.position;
        job.feature.boundary_polyline = vec![
            c + dvec3(-20.0, -15.0, 0.0),
            c + dvec3(20.0, -15.0, 0.0),
            c + dvec3(20.0, 15.0, 0.0),
            c + dvec3(-20.0, 15.0, 0.0),
            c + dvec3(-20.0, -15.0, 0.0),
        ];
        // Stock far around the face: no entry from outside.
        job.stock_aabb = Some(Aabb {
            min: job.feature.position - dvec3(60.0, 60.0, 10.0),
            max: job.feature.position + dvec3(60.0, 60.0, 0.0),
        });
        let tp = generate_with_rest_ex(&job, ToolpathId(77), None, AdaptiveHfMode::RestTrochoid)
            .unwrap();
        let rapid_down = tp
            .points
            .windows(2)
            .filter(|w| {
                w[1].motion == MotionType::Rapid && w[1].position.z < w[0].position.z - 1e-6
            })
            .count();
        let levels = {
            let mut z: Vec<i64> = tp
                .points
                .windows(2)
                .filter(|w| {
                    w[1].motion == MotionType::Feed
                        && (w[0].position.z - w[1].position.z).abs() < 1e-9
                })
                .map(|w| (w[1].position.z * 1e3).round() as i64)
                .collect();
            z.sort();
            z.dedup();
            z.len()
        };
        eprintln!("TROCH points {} entries {rapid_down} levels {levels}", tp.points.len());
        assert!(rapid_down <= 2 * levels, "{rapid_down} entries on {levels} levels");
        // Feed moves at depth stay short: ≤ the chord or the circle shift.
        for w in tp.points.windows(2) {
            if w[1].motion == MotionType::Feed
                && (w[0].position.z - w[1].position.z).abs() < 1e-9
            {
                let l = (w[0].position - w[1].position).length();
                assert!(l <= 1.5, "long feed {l} at depth");
            }
        }
    }

    #[test]
    fn drill_peck_goes_down() {
        let mut job = sample_job(OperationKind::Drilling, FeatureKind::Hole);
        job.feature.primary = 8.0;
        job.feature.secondary = 8.0;
        job.stepdown = 2.0;
        job.depth = 10.0;
        let tp = generate(&job, ToolpathId(3)).unwrap();
        let zs: Vec<f64> = tp.points.iter().map(|p| p.position.z).collect();
        assert!(zs.iter().cloned().fold(f64::INFINITY, f64::min) < 5.0);
    }

    /// 2026-12-22: Zentrieren goes down until the cone is as wide as the
    /// hole (90°: half the Ø), at most the centre drill; a set depth wins;
    /// only with a centre drill.
    #[test]
    fn center_pass_spots_as_wide_as_the_hole() {
        let mut job = sample_job(OperationKind::CenterDrilling, FeatureKind::Hole);
        job.feature.primary = 4.0;
        job.feature.depth = 20.0;
        job.depth = 0.0;
        job.tool.kind = crate::cam::tool::ToolKind::CenterDrill;
        job.tool.diameter = 6.0;
        job.tool.tip_angle_deg = Some(90.0);
        // The feed runs from R (0.5 mm above the hole top) to the spot depth.
        let feed = |job: &ToolpathJobSpec| {
            let tp = generate(job, ToolpathId(3)).unwrap();
            let k = tp.points.iter().position(|p| p.motion == MotionType::Feed).unwrap();
            assert_eq!(tp.points.iter().filter(|p| p.motion == MotionType::Feed).count(), 1, "one feed in");
            tp.points[k - 1].position.z - tp.points[k].position.z
        };
        assert!((feed(&job) - 2.5).abs() < 1e-6, "cone Ø 4 at 90°: 2 mm deep: {}", feed(&job));
        job.feature.primary = 10.0;
        assert!((feed(&job) - 3.5).abs() < 1e-6, "at most the tool Ø 6: {}", feed(&job));
        job.depth = 1.0;
        assert!((feed(&job) - 1.5).abs() < 1e-6, "the set depth: {}", feed(&job));
        job.tool.kind = crate::cam::tool::ToolKind::Drill;
        assert!(generate(&job, ToolpathId(3)).is_err(), "a drill is no centre drill");
    }

    #[test]
    fn drill_peck_respects_hole_steps() {
        use crate::cam::feature::HoleStep;
        let mut job = sample_job(OperationKind::Drilling, FeatureKind::Hole);
        job.feature.primary = 6.0;
        job.tool.diameter = 6.0;
        job.depth = 21.0;
        job.stepdown = 3.0;
        job.feature.hole_steps = vec![
            HoleStep {
                diameter: 12.0,
                depth: 4.0,
            },
            HoleStep {
                diameter: 6.0,
                depth: 21.0,
            },
        ];
        let tp = generate(&job, ToolpathId(31)).unwrap();
        // Sample frame top is z≈10; depth 21 → world z ≈ -11.
        let zmin = tp
            .points
            .iter()
            .map(|p| p.position.z)
            .fold(f64::INFINITY, f64::min);
        assert!(zmin < -10.0, "must reach final step depth, zmin={zmin}");
        let rapids = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Rapid)
            .count();
        assert!(rapids >= 4, "expected peck retracts, rapids={rapids}");
        // One operation, one tool, no stop inside the path.
        assert!(tp.points.iter().all(|p| p.tool_number == job.tool.pocket));
        assert!(
            tp.points
                .iter()
                .all(|p| p.program_stop == crate::cam::toolpath::ProgramStop::None)
        );
        // A drill wider than a step would cut into the part.
        job.tool.diameter = 8.0;
        assert!(generate(&job, ToolpathId(32)).is_err());
    }

    #[test]
    fn circular_pocket_uses_spiral_growing_radius() {
        let mut job = sample_job(OperationKind::PocketMilling, FeatureKind::Pocket);
        job.feature.primary = 30.0;
        job.feature.secondary = 30.0;
        job.depth = 4.0;
        job.stepdown = 4.0;
        job.stepover = 3.0;
        job.lead_in = LeadStrategy::None;
        // To size in one pass (no allowance, no finishing passes).
        job.rough_finish = RoughFinish::Single;
        let tp = generate(&job, ToolpathId(34)).unwrap();
        let face_z = job.feature.position.z;
        // Phase 9.4 floor-origin: final layer at local Z≈0 → world Z ≈ face_z.
        let mut radii: Vec<f64> = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed && (p.position.z - face_z).abs() < 0.25)
            .map(|p| {
                let dx = p.position.x - job.feature.position.x;
                let dy = p.position.y - job.feature.position.y;
                (dx * dx + dy * dy).sqrt()
            })
            .collect();
        assert!(radii.len() > 10, "spiral needs many feed points");
        // Radius should generally increase along the spiral (allow small noise).
        let first = radii[..radii.len() / 4]
            .iter()
            .cloned()
            .fold(0.0_f64, f64::max);
        let last = radii[radii.len() * 3 / 4..]
            .iter()
            .cloned()
            .fold(0.0_f64, f64::max);
        assert!(
            last > first + 2.0,
            "spiral radius should grow: early_max={first} late_max={last}"
        );
        let _ = &mut radii;
    }

    /// Pocket 40×30×8 (floor z 2) of a test job with its outline.
    fn pocket_job_with_outline() -> ToolpathJobSpec {
        let mut job = sample_job(OperationKind::PocketMilling, FeatureKind::Pocket);
        job.lead_in = LeadStrategy::Helix;
        job.stepdown = 3.0;
        job.feature.boundary_polyline = vec![
            dvec3(0.0, 0.0, 2.0),
            dvec3(40.0, 0.0, 2.0),
            dvec3(40.0, 30.0, 2.0),
            dvec3(0.0, 30.0, 2.0),
            dvec3(0.0, 0.0, 2.0),
        ];
        job
    }

    /// Taschenfräsen in one operation: the clearing stops at the floor
    /// allowance (0.5) and keeps the wall allowance (0.5), then a floor pass
    /// on the floor and a wall ring on the wall (Ø10: 5 off it); every layer
    /// at most the stepdown below the one before.
    #[test]
    fn pocket_single_roughs_to_allowance_then_finishes() {
        use crate::cam::operations::FinishPasses;
        let mut job = pocket_job_with_outline();
        job.rough_finish = RoughFinish::Single;
        job.finish = FinishPasses { floor_passes: 1, floor_step: 0.5, wall_passes: 1, wall_step: 0.5 };
        let tp = generate(&job, ToolpathId(32)).unwrap();
        let feeds: Vec<DVec3> = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
        let zmin = feeds.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        assert!((zmin - 2.0).abs() < 1e-6, "floor {zmin}");
        let mut zs: Vec<f64> = feeds.iter().map(|p| (p.z * 1e4).round() / 1e4).collect();
        zs.sort_by(|a, b| b.total_cmp(a));
        zs.dedup();
        assert!(zs.contains(&2.5), "floor allowance layer: {zs:?}");
        // On the wall only the wall ring: x 5 … 35, y 5 … 25.
        let xmin = feeds.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
        assert!((xmin - 5.0).abs() < 1e-6, "wall ring x {xmin}");
        assert!(feeds.iter().all(|p| p.x >= 5.0 - 1e-6 && p.x <= 35.0 + 1e-6 && p.y >= 5.0 - 1e-6 && p.y <= 25.0 + 1e-6));
        // Clearing before the wall ring: 0.5 off it.
        let first_wall = feeds.iter().position(|p| (p.x - 5.0).abs() < 1e-6 && (p.y - 15.0).abs() > 9.0).unwrap();
        assert!(feeds[..first_wall].iter().all(|p| p.x >= 5.5 - 1e-6), "clearing keeps the wall allowance");
        // No feed move into the material (below its top, z 10) goes deeper
        // than the stepdown.
        for w in tp.points.windows(2) {
            if w[1].motion == MotionType::Feed && w[1].position.z < 10.0 - 1e-6 {
                assert!(w[0].position.z - w[1].position.z <= 3.0 + 1e-6, "{:?} → {:?}", w[0].position, w[1].position);
            }
        }
    }

    /// A pocket of rooms joined by necks (x0, x1, half height; about y = 0).
    fn pocket_of_rooms(rooms: &[(f64, f64, f64)]) -> ToolpathJobSpec {
        let mut job = pocket_job_with_outline();
        let upper: Vec<DVec3> = rooms.iter().flat_map(|&(x0, x1, h)| [dvec3(x0, h, 2.0), dvec3(x1, h, 2.0)]).collect();
        let mut outline: Vec<DVec3> = upper.iter().map(|p| dvec3(p.x, -p.y, p.z)).collect();
        outline.extend(upper.iter().rev());
        outline.push(outline[0]);
        let (w, h) = (rooms[rooms.len() - 1].1, rooms.iter().map(|r| r.2).fold(0.0, f64::max));
        job.feature.boundary_polyline = outline;
        job.feature.bounds = Some(Aabb { min: dvec3(0.0, -h, 2.0), max: dvec3(w, h, 10.0) });
        job.feature.position = dvec3(w * 0.5, 0.0, 10.0);
        job.feature.primary = w;
        job.feature.secondary = 2.0 * h;
        job.stock_aabb = Some(Aabb { min: dvec3(-10.0, -h - 10.0, 0.0), max: dvec3(w + 10.0, h + 10.0, 10.0) });
        job.lead_in = LeadStrategy::None;
        job
    }

    /// The path stays off the walls (5 µm: chords of the offset's arcs), passes
    /// the entry guard, and `rooms` are cleared down to the floor.
    fn assert_rooms_cleared(job: &ToolpathJobSpec, tp: &Toolpath, rooms: &[(f64, f64, f64)], what: &str) {
        use crate::cam::engagement_guard::{GuardParams, check_toolpath_engagement};
        use crate::cam::heightfield::{HeightField, RemovalProfile};
        let r = job.tool.diameter * 0.5;
        let outline: Vec<(f64, f64)> = job.feature.boundary_polyline.iter().map(|p| (p.x, p.y)).collect();
        for w in tp.points.windows(2).filter(|w| w[1].position.z.min(w[0].position.z) < 10.0 - 1e-6) {
            for i in 0..=8 {
                let q = w[0].position.lerp(w[1].position, i as f64 / 8.0);
                let d = poly_offset::dist_point_to_poly_boundary(q.x, q.y, &outline);
                assert!(region::point_in_poly(q.x, q.y, &outline) && d > r - 5e-3, "{what}: into the wall at {q:?}, {d:.3} off it");
            }
        }
        let hf = HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(job.stock_aabb.unwrap(), 0.0), 320);
        let p = GuardParams {
            tool_radius: r,
            stepdown: job.stepdown,
            profile: RemovalProfile::FlatEnd,
            tool_axis_world: DVec3::Z,
            removal_step: 0.25,
            allow_plunge: false,
            max_ramp_tan: 0.0,
            helix_min_ratio: 0.0,
            helix_max_ratio: None,
            outside_clearance: 0.0,
            thread_ring: None,
            row_depth: None,
            strip_depth: None,
        }
        .with_tool_limits(&job.tool);
        let v = check_toolpath_engagement(tp, &hf, &p);
        assert!(v.is_none(), "{what}: {}", v.unwrap().message_de());
        let floor: Vec<(DVec3, DVec3)> = tp.points.windows(2).map(|w| (w[0].position, w[1].position)).filter(|(a, c)| a.z.max(c.z) < 2.0 + 1e-6).collect();
        for &(x0, x1, h) in rooms {
            for i in 0..=12 {
                for k in 0..=12 {
                    // Off the walls by the allowance; the corners stay round.
                    let (x, y) = (x0 + 1.2 + (x1 - x0 - 2.4) * i as f64 / 12.0, (h - 1.2) * (k as f64 / 6.0 - 1.0));
                    if (x - x0).min(x1 - x) < r && h - y.abs() < r {
                        continue;
                    }
                    let q = dvec3(x, y, 2.0);
                    let d = floor.iter().map(|&(a, c)| {
                        let e = c - a;
                        let t = if e.length_squared() > 1e-12 { ((q - a).dot(e) / e.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
                        (a + e * t - q).truncate().length()
                    }).fold(f64::MAX, f64::min);
                    assert!(d < r + 0.05, "{what}: ({x:.1}, {y:.1}) stays, nearest cut {d:.2} off");
                }
            }
        }
    }

    /// A pocket with a neck: every room is cleared, whether the tool gets
    /// through the neck or not. Only the largest was.
    #[test]
    fn pocket_clears_every_room_behind_a_neck() {
        for neck in [4.0, 7.0] {
            let rooms = [(0.0, 60.0, 25.0), (60.0, 70.0, neck), (70.0, 110.0, 18.0), (110.0, 120.0, neck), (120.0, 165.0, 20.0)];
            for walls in [0, 2] {
                let mut job = pocket_of_rooms(&rooms);
                job.rough_finish = RoughFinish::Single;
                job.finish = crate::cam::operations::FinishPasses { floor_passes: 0, floor_step: 0.0, wall_passes: walls, wall_step: 0.4 };
                for mode in [PocketPathMode::SpiralOnly, PocketPathMode::ZigzagOnly] {
                    let what = format!("neck {neck}, {walls} wall passes, {mode:?}");
                    let tp = generate_with_pocket_mode(&job, ToolpathId(51), mode).unwrap();
                    assert_rooms_cleared(&job, &tp, &[rooms[0], rooms[2], rooms[4]], &what);
                }
            }
        }
    }

    /// Rows leave no strip at a wall that runs nearly along them (sloped 4°,
    /// or the crown of a round pocket); beside a wall across them, and along
    /// one a row lies on, nothing is added.
    #[test]
    fn pocket_rows_leave_no_strip_at_a_wall_along_them() {
        let sloped = vec![(0.0, -20.0), (90.0, -20.0), (90.0, 14.0), (0.0, 20.0)];
        let round: Vec<(f64, f64)> = (0..180).map(|i| (i as f64 * 2.0).to_radians()).map(|a| (45.0 + 30.0 * a.cos(), 30.0 * a.sin())).collect();
        for (what, outline) in [("sloped", sloped), ("round", round)] {
            let mut job = pocket_of_rooms(&[(0.0, 90.0, 30.0)]);
            job.feature.boundary_polyline = outline.iter().chain(&outline[..1]).map(|&(x, y)| dvec3(x, y, 2.0)).collect();
            let tp = generate_with_pocket_mode(&job, ToolpathId(55), PocketPathMode::ZigzagOnly).unwrap();
            assert_rooms_cleared(&job, &tp, &[], what);
            let floor: Vec<(DVec3, DVec3)> =
                tp.points.windows(2).map(|w| (w[0].position, w[1].position)).filter(|(a, c)| a.z.max(c.z) < 2.0 + 1e-6).collect();
            // Along the wall, off the corners: what stands between it and the cuts.
            let corners: &[(f64, f64)] = if what == "round" { &[] } else { &outline };
            for (k, a) in outline.iter().enumerate() {
                let c = outline[(k + 1) % outline.len()];
                for i in 0..60 {
                    let t = i as f64 / 60.0;
                    let q = dvec3(a.0 + (c.0 - a.0) * t, a.1 + (c.1 - a.1) * t, 2.0);
                    if corners.iter().any(|p| (p.0 - q.x).plane_len(p.1 - q.y) < 6.0) {
                        continue;
                    }
                    let d = floor.iter().map(|&(a, c)| {
                        let e = c - a;
                        let t = if e.length_squared() > 1e-12 { ((q - a).dot(e) / e.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
                        (a + e * t - q).truncate().length()
                    }).fold(f64::MAX, f64::min) - 5.0;
                    // Twice the cusps of rows 4 mm apart (0.39 mm), and the wall sampled at 1 mm.
                    assert!(d < 1.0, "{what}: {d:.2} mm left at the wall, ({:.1}, {:.1})", q.x, q.y);
                }
            }
        }
        // Rows on both long walls (24 mm at 4 mm): seven, and none along a wall again.
        let job = pocket_of_rooms(&[(0.0, 50.0, 17.0)]);
        let tp = generate_with_pocket_mode(&job, ToolpathId(56), PocketPathMode::ZigzagOnly).unwrap();
        let long = tp.points.windows(2).filter(|w| (w[0].position.z - 2.0).abs() < 1e-6 && (w[1].position.z - 2.0).abs() < 1e-6 && (w[1].position.x - w[0].position.x).abs() > 39.0).count();
        assert_eq!(long, 7, "rows on the floor");
    }

    /// A lobe without room for a helix is cut sideways from the ring beside
    /// it; a part the tool cannot get into stays, and says so.
    #[test]
    fn pocket_lobes_without_room_for_an_entry() {
        let mut job = pocket_of_rooms(&[(0.0, 60.0, 25.0), (60.0, 63.0, 5.5), (63.0, 80.0, 8.5)]);
        let lobe = [(0.0, 60.0, 25.0), (63.0, 80.0, 8.5)];
        job.stepover = 3.0;
        let tp = generate_with_pocket_mode(&job, ToolpathId(52), PocketPathMode::SpiralOnly).unwrap();
        assert_rooms_cleared(&job, &tp, &lobe, "small lobe");
        for mode in [PocketPathMode::SpiralOnly, PocketPathMode::ZigzagOnly] {
            let job = pocket_of_rooms(&[(0.0, 60.0, 25.0), (60.0, 63.0, 3.0), (63.0, 75.0, 6.0)]);
            let tp = generate_with_pocket_mode(&job, ToolpathId(53), mode).unwrap();
            assert_rooms_cleared(&job, &tp, &lobe[..1], "closed part");
            assert!(tp.points.iter().all(|p| p.position.x < 60.0), "{mode:?}");
            assert!(!tp.notes.is_empty(), "{mode:?}: the part left is not mentioned");
        }
    }

    /// An outline the tool does not fit into is refused, its box is not milled.
    #[test]
    fn pocket_narrower_than_the_tool_is_refused() {
        // An L of 8 mm wide legs in a 60 × 60 box.
        let mut job = pocket_of_rooms(&[(0.0, 60.0, 30.0)]);
        job.feature.boundary_polyline = [(0.0, -30.0), (60.0, -30.0), (60.0, -22.0), (8.0, -22.0), (8.0, 30.0), (0.0, 30.0), (0.0, -30.0)]
            .iter()
            .map(|&(x, y)| dvec3(x, y, 2.0))
            .collect();
        assert!(generate_with_pocket_mode(&job, ToolpathId(54), PocketPathMode::ZigzagOnly).is_err());
    }

    /// „Wand schlichten“: only rings at the wall (3 × 0.5 → 1.0 … 0 off the
    /// wall), no clearing in the middle.
    #[test]
    fn pocket_wall_finish_runs_only_wall_rings() {
        use crate::cam::operations::FinishPasses;
        let mut job = pocket_job_with_outline();
        job.rough_finish = RoughFinish::Finish;
        job.finish = FinishPasses { floor_passes: 0, floor_step: 0.0, wall_passes: 3, wall_step: 0.5 };
        let tp = generate(&job, ToolpathId(33)).unwrap();
        let feeds: Vec<DVec3> = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
        assert!(!feeds.is_empty());
        let band = |p: &DVec3| (p.x - 5.0).min(35.0 - p.x).min(p.y - 5.0).min(25.0 - p.y);
        assert!(feeds.iter().all(|p| band(p) >= -1e-6 && band(p) <= 1.0 + 1e-6), "only the wall band");
        assert!(feeds.iter().any(|p| band(p).abs() < 1e-6), "last ring on the wall");
        let zmin = feeds.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        assert!((zmin - 2.0).abs() < 1e-6);
        // Without passes it is refused.
        job.finish.wall_passes = 0;
        assert!(generate(&job, ToolpathId(34)).is_err());
    }

    /// A face 0…100 × 0…`h` at z 10 under 6 mm of stock, cleared around the
    /// obstacle `wall` with Ø10.
    fn clearing_around(face: Vec<DVec3>, h: f64, wall: [f64; 4]) -> ToolpathJobSpec {
        let mut job = sample_job(OperationKind::StockClearing, FeatureKind::PlanarFace);
        job.feature_bound_region = true;
        job.depth = 0.0;
        job.stepdown = 3.0;
        job.lead_in = LeadStrategy::Ramp;
        job.feature.position = dvec3(50.0, h * 0.5, 10.0);
        job.feature.primary = 100.0;
        job.feature.secondary = h;
        job.feature.bounds = Some(Aabb { min: dvec3(0.0, 0.0, 10.0), max: dvec3(100.0, h, 10.0) });
        job.feature.boundary_polyline = face;
        job.stock_aabb = Some(Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(100.0, h, 16.0) });
        let [x0, y0, x1, y1] = wall;
        job.facing_obstacle_polys = vec![crate::cam::toolpath_job::FacingObstaclePoly {
            name: "wall".into(),
            height: 6.0,
            points_world: vec![dvec3(x0, y0, 10.0), dvec3(x1, y0, 10.0), dvec3(x1, y1, 10.0), dvec3(x0, y1, 10.0)],
            bottom: None,
        }];
        job
    }

    fn cut_on_the_floor(job: &ToolpathJobSpec) -> Vec<DVec3> {
        let tp = generate(job, ToolpathId(41)).unwrap();
        tp.points.iter().filter(|p| p.motion != MotionType::Rapid && p.position.z < 10.01).map(|p| p.position).collect()
    }

    /// A wall across the face leaves two parts: both are cleared to the ends.
    #[test]
    fn clearing_clears_both_parts_of_a_split_face() {
        let face = vec![dvec3(0.0, 0.0, 10.0), dvec3(100.0, 0.0, 10.0), dvec3(100.0, 40.0, 10.0), dvec3(0.0, 40.0, 10.0)];
        let mut job = clearing_around(face, 40.0, [58.0, 0.0, 66.0, 40.0]);
        for kind in [OperationKind::StockClearing, OperationKind::AdaptiveClearing] {
            job.operation_kind = kind;
            let cut = cut_on_the_floor(&job);
            // Every spot of the face more than the keep-out off the wall is reached.
            for (x0, x1) in [(1.0, 50.0), (74.0, 99.0)] {
                for i in 0..=10 {
                    for y in [1.0, 10.0, 20.0, 30.0, 39.0] {
                        let x = x0 + (x1 - x0) * i as f64 / 10.0;
                        let d = cut.windows(2).map(|w| {
                            let (a, e) = (w[0], w[1] - w[0]);
                            let q = dvec3(x, y, a.z);
                            let t = if e.length_squared() > 1e-12 { ((q - a).dot(e) / e.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
                            (a + e * t - q).truncate().length()
                        }).fold(f64::MAX, f64::min);
                        assert!(d < 5.3, "{kind:?}: ({x:.0}, {y:.0}) stays: {d:.2}");
                    }
                }
            }
        }
    }

    /// A tower in a bay of the face, the bay closed but for a narrow neck: the
    /// room at the tower's sides is a hole in the region. An outline could not
    /// hold it, the path ran round the tower on every level.
    #[test]
    fn clearing_keeps_a_hole_in_its_region() {
        let bay = [(54.0, 100.0), (54.0, 80.0), (80.0, 80.0), (80.0, 20.0), (20.0, 20.0), (20.0, 80.0), (46.0, 80.0), (46.0, 100.0)];
        // Square, and with an acute corner: its spike is cut off the region.
        let square: Vec<_> = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)].into_iter().chain(bay).chain([(0.0, 100.0)]).collect();
        let acute: Vec<_> = [(0.0, 0.0), (140.0, 0.0), (100.0, 18.0), (100.0, 100.0)].into_iter().chain(bay).chain([(0.0, 100.0)]).collect();
        for outline in [square, acute] {
            let face: Vec<DVec3> = outline.iter().map(|&(x, y)| dvec3(x, y, 10.0)).collect();
            let width = outline.iter().map(|p| p.0).fold(0.0, f64::max);
            let mut job = clearing_around(face, 100.0, [35.0, 35.0, 65.0, 65.0]);
            job.stock_aabb = Some(Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(width, 100.0, 16.0) });
            for kind in [OperationKind::StockClearing, OperationKind::AdaptiveClearing, OperationKind::FaceMilling] {
                job.operation_kind = kind;
                job.face_rough_job = None;
                if kind == OperationKind::FaceMilling {
                    job.face_floor_at_plane = true;
                    job.finish.floor_passes = 1;
                    job.finish.floor_step = 0.5;
                    let mut rough = job.clone();
                    rough.operation_kind = OperationKind::StockClearing;
                    job.face_rough_job = Some(Box::new(rough));
                }
                let tp = generate(&job, ToolpathId(41)).unwrap();
                let cut: Vec<DVec3> =
                    tp.points.iter().filter(|p| p.motion != MotionType::Rapid && p.position.z < 15.9).map(|p| p.position).collect();
                // The face stretches 20 mm round the bay, the tool reaches R past it
                // (a little more in the bay's corners). At the tower it is at 29.2.
                let at_the_tower = cut.iter().filter(|p| (28.0..72.0).contains(&p.x) && (28.0..72.0).contains(&p.y)).count();
                assert_eq!(at_the_tower, 0, "{kind:?}, {width} wide: of {} points", cut.len());
                assert!(cut.iter().any(|p| p.x < 10.0) && cut.iter().any(|p| p.x > 90.0) && cut.iter().any(|p| p.y > 90.0) && cut.iter().any(|p| p.y < 10.0));
            }
        }
    }

    /// Obstacles, but no stock: no path instead of a guessed one.
    #[test]
    fn clearing_around_obstacles_needs_the_stock() {
        let face = vec![dvec3(0.0, 0.0, 10.0), dvec3(100.0, 0.0, 10.0), dvec3(100.0, 40.0, 10.0), dvec3(0.0, 40.0, 10.0)];
        let mut job = clearing_around(face, 40.0, [58.0, 0.0, 66.0, 40.0]);
        job.stock_aabb = None;
        for kind in [OperationKind::StockClearing, OperationKind::AdaptiveClearing] {
            job.operation_kind = kind;
            assert!(generate(&job, ToolpathId(42)).is_err(), "{kind:?}");
        }
    }

    /// Paths start at the WCS: stock clearing rows begin at the stock corner
    /// nearest the work zero, a contour at its point nearest to it, a slot at
    /// its nearer end.
    #[test]
    fn paths_start_at_the_wcs() {
        let first_feed = |job: &ToolpathJobSpec| {
            let tp = generate(job, ToolpathId(30)).unwrap();
            tp.points.iter().find(|p| p.motion == MotionType::Feed).unwrap().position
        };
        // Stock clearing (rows): stock −10…50 × −10…40.
        let mut job = sample_job(OperationKind::StockClearing, FeatureKind::PlanarFace);
        job.depth = 0.0;
        job.stepdown = 2.0;
        job.stepover = 3.0;
        job.stock_aabb = Some(Aabb { min: dvec3(-10.0, -10.0, 0.0), max: dvec3(50.0, 40.0, 16.0) });
        for (wx, wy) in [(-10.0, -10.0), (50.0, 40.0), (50.0, -10.0), (-10.0, 40.0)] {
            job.wcs.origin = dvec3(wx, wy, 16.0);
            let p = first_feed(&job);
            assert!((p.x - wx).abs() < 15.0 && (p.y - wy).abs() < 15.0, "WCS ({wx}, {wy}): first feed {p:?}");
        }
        // Contour around 0…40 × 0…30.
        let mut job = sample_job(OperationKind::ContourMilling, FeatureKind::Contour);
        job.depth = 1.0;
        job.stepdown = 1.0;
        job.lead_in = LeadStrategy::None;
        job.feature.boundary_polyline = vec![
            dvec3(0.0, 0.0, 10.0),
            dvec3(40.0, 0.0, 10.0),
            dvec3(40.0, 30.0, 10.0),
            dvec3(0.0, 30.0, 10.0),
            dvec3(0.0, 0.0, 10.0),
        ];
        for (wx, wy) in [(45.0, 15.0), (20.0, -5.0), (-5.0, 35.0)] {
            job.wcs.origin = dvec3(wx, wy, 10.0);
            // The cut starts where the first feed starts (its ramp runs on along the loop).
            let tp = generate(&job, ToolpathId(31)).unwrap();
            let i = tp.points.iter().position(|p| p.motion == MotionType::Feed).unwrap();
            let p = tp.points[i - 1].position;
            let r = job.tool.diameter * 0.5;
            assert!((p.x - wx).plane_len(p.y - wy) < r + 2.0, "contour WCS ({wx}, {wy}): first feed {p:?}");
        }
        // Slot along X through the feature centre (20, 15): nearer end first.
        let mut job = sample_job(OperationKind::SlotMilling, FeatureKind::Slot);
        for wx in [-50.0, 90.0] {
            job.wcs.origin = dvec3(wx, 15.0, 10.0);
            let p = first_feed(&job);
            assert!((p.x - 20.0).signum() == (wx - 20.0).signum(), "slot WCS x {wx}: first feed {p:?}");
        }
    }

    /// A cutter narrower than the slot widens it on every layer to its
    /// walls (inside out), staying inside; one as wide as the slot runs the
    /// centre line only, as before.
    #[test]
    fn a_narrower_cutter_widens_the_slot_to_its_walls() {
        let mut job = sample_job(OperationKind::SlotMilling, FeatureKind::Slot);
        job.feature.primary = 53.0;
        job.feature.secondary = 8.0;
        job.feature.depth = 6.0;
        job.depth = 6.0;
        job.stepdown = 2.0;
        job.feature.bounds = Some(Aabb { min: dvec3(-6.5, 11.0, 4.0), max: dvec3(46.5, 19.0, 10.0) });
        job.feature.boundary_polyline =
            vec![dvec3(-6.5, 11.0, 10.0), dvec3(46.5, 11.0, 10.0), dvec3(46.5, 19.0, 10.0), dvec3(-6.5, 19.0, 10.0)];
        // The slot floor at z 10 in a block 6 mm higher: three layers.
        job.stock_aabb = Some(Aabb { min: dvec3(-20.0, 0.0, 0.0), max: dvec3(60.0, 30.0, 16.0) });
        let feeds = |job: &ToolpathJobSpec| -> Vec<DVec3> {
            let tp = generate(job, ToolpathId(77)).unwrap();
            // Cutting moves in the material (not the way down to its top).
            tp.points.iter().filter(|p| p.motion == MotionType::Feed && p.position.z <= 16.0 + 1e-6).map(|p| p.position).collect()
        };
        job.tool = CuttingToolSpec::end_mill(ToolId(1), "EM8", 8.0);
        assert!(feeds(&job).iter().all(|p| (p.y - 15.0).abs() < 1e-6), "Ø8 in an 8 mm slot: centre line only");

        job.tool = CuttingToolSpec::end_mill(ToolId(2), "EM6", 6.0);
        let pts = feeds(&job);
        for p in &pts {
            assert!((p.y - 15.0).abs() <= 1.0 + 1e-3, "beyond the wall: {p:?}");
            assert!(p.x >= -6.5 + 3.0 - 1e-3 && p.x <= 46.5 - 3.0 + 1e-3, "beyond the slot end: {p:?}");
        }
        // Every layer (a full pass to the far slot end) also runs on both walls.
        let mut layers: Vec<f64> =
            pts.iter().filter(|p| (p.x - 43.5).abs() < 1e-6 && (p.y - 15.0).abs() < 1e-6).map(|p| p.z).collect();
        layers.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        assert!(layers.len() >= 3, "layers {layers:?}");
        for &z in &layers {
            for side in [-1.0, 1.0] {
                assert!(
                    pts.iter().any(|p| (p.z - z).abs() < 1e-6 && (p.y - 15.0 - side).abs() < 1e-3),
                    "layer z {z}: no pass on the wall {side}"
                );
            }
        }

        // Two finishing passes of 0.2 mm: the roughing rings stop 0.4 mm off
        // the walls, then rings 0.2 mm and 0 mm off them on every layer.
        job.finish.wall_passes = 2;
        job.finish.wall_step = 0.2;
        let pts = feeds(&job);
        assert!(pts.iter().all(|p| (p.y - 15.0).abs() <= 1.0 + 1e-3), "beyond the wall");
        let at = |z: f64, off: f64| pts.iter().any(|p| (p.z - z).abs() < 1e-6 && ((p.y - 15.0).abs() - off).abs() < 1e-3);
        for &z in &layers {
            for off in [0.6, 0.8, 1.0] {
                assert!(at(z, off), "layer z {z}: no ring {off} off the middle");
            }
        }
    }

    /// „Nur von außen“ counts the remaining material, not only the stock: a
    /// face deep inside a large stock has no entry beside the stock, but an
    /// earlier operation cleared a pit in it — the adaptive clearing goes
    /// down there through air (tool edge ≥ margin from the remaining
    /// material) and clears the face; without that pit it is left out.
    #[test]
    fn outside_entry_uses_material_cleared_by_earlier_operations() {
        let stock = Aabb { min: dvec3(-60.0, -60.0, 0.0), max: dvec3(100.0, 90.0, 14.0) };
        let mut job = sample_job(OperationKind::AdaptiveClearing, FeatureKind::PlanarFace);
        job.depth = 0.0;
        job.stepdown = 2.0;
        job.stepover = 3.0;
        job.feature.boundary_polyline =
            vec![dvec3(0.0, 0.0, 10.0), dvec3(40.0, 0.0, 10.0), dvec3(40.0, 30.0, 10.0), dvec3(0.0, 30.0, 10.0)];
        job.stock_aabb = Some(stock);
        job.feature.depth = 0.0;
        job.lead_in = LeadStrategy::Outside;
        let cutting_at = |tp: &Toolpath, z: f64| {
            tp.points.iter().filter(|p| p.motion == MotionType::Feed && (p.position.z - z).abs() < 1e-6).count()
        };
        let hf0 = HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 128);
        // Untouched stock: no way in from outside — nothing is cut, not even
        // by the wall finishing (it would run into the material left
        // standing); the operation says so.
        job.finish.wall_passes = 2;
        job.finish.wall_step = 0.3;
        let none = generate_with_rest(&job, ToolpathId(90), Some(&hf0));
        if let Ok(tp) = &none {
            let low = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position.z).fold(f64::INFINITY, f64::min);
            assert!(low >= stock.max.z - 1e-6, "cut into the material left standing: feed at z {low:.2}");
            assert!(tp.notes.iter().any(|n| n.starts_with("Nur von außen")), "{:?}", tp.notes);
        }
        job.finish.wall_passes = 0;
        // An earlier operation cleared the pit X 8…32, Y 5…25 down to z 9.
        let mut hf = hf0.clone();
        let mut y = 5.0;
        while y <= 25.0 {
            let mut x = 8.0;
            while x <= 32.0 {
                hf.mill_disk(x, y, 9.0, 0.6);
                x += 0.5;
            }
            y += 0.5;
        }
        let tp = generate_with_rest(&job, ToolpathId(91), Some(&hf)).expect("path");
        assert!(cutting_at(&tp, 10.0) > 10, "face cleared to its level");
        let r = job.tool.diameter * 0.5;
        for w in tp.points.windows(2) {
            let (a, b) = (w[0].position, w[1].position);
            if w[1].motion != MotionType::Feed || b.z >= a.z - 1e-6 || b.z >= stock.max.z {
                continue;
            }
            let lateral = (b - a).truncate().length();
            assert!(lateral < 1e-6, "ramp / helix into material at {b:?}");
            // Straight descent: the tool disc stands in the pit.
            for k in 0..16 {
                let an = k as f64 / 16.0 * std::f64::consts::TAU;
                let (x, y) = (b.x + r * an.cos(), b.y + r * an.sin());
                let top = hf.sample_z(x, y).unwrap();
                assert!(top <= b.z + 1e-6, "descent at {b:?} meets material {top:.2} at ({x:.2}, {y:.2})");
            }
        }
    }

    /// Entry from outside keeps the safety distance (default one tool
    /// diameter): stock clearing rows and adaptive clearing descend beside the
    /// stock with the tool edge at least that far from it.
    #[test]
    fn outside_entries_keep_the_safety_distance() {
        let stock = Aabb { min: dvec3(-2.0, -2.0, 0.0), max: dvec3(42.0, 32.0, 16.0) };
        // Descents (feed, z going down) that start above the stock top.
        let descents = |tp: &Toolpath| -> Vec<DVec3> {
            tp.points
                .windows(2)
                .filter(|w| w[1].motion == MotionType::Feed && w[1].position.z < w[0].position.z - 1e-6)
                .filter(|w| (w[1].position.x - w[0].position.x).plane_len(w[1].position.y - w[0].position.y) < 1e-6)
                .map(|w| w[1].position)
                .collect()
        };
        let edge_gap = |p: DVec3| {
            let dx = (stock.min.x - p.x).max(p.x - stock.max.x).max(0.0);
            let dy = (stock.min.y - p.y).max(p.y - stock.max.y).max(0.0);
            dx.plane_len(dy)
        };
        // Stock clearing, rows entered from outside.
        let mut job = sample_job(OperationKind::StockClearing, FeatureKind::PlanarFace);
        job.depth = 0.0;
        job.stepdown = 2.0;
        job.stepover = 3.0;
        job.lead_in = LeadStrategy::Outside;
        job.stock_aabb = Some(stock);
        let r = job.tool.diameter * 0.5;
        for clear in [None, Some(3.0)] {
            job.entry.outside_clearance = clear;
            let want = r + clear.unwrap_or(job.tool.diameter);
            let tp = generate(&job, ToolpathId(40)).unwrap();
            let ds = descents(&tp);
            let outside: Vec<_> = ds.iter().filter(|p| edge_gap(**p) > 1e-6).collect();
            assert!(!outside.is_empty(), "rows entered from outside");
            for p in outside {
                assert!(edge_gap(*p) >= want - 1e-6, "clearance {clear:?}: descent {p:?} only {:.2} from the stock", edge_gap(*p));
            }
        }
        // Adaptive clearing of the face 0…40 × 0…30 (stock 2 mm larger):
        // the core enters at one stepover of engagement; the descent is moved
        // out to the safety distance and the entry point reached horizontally.
        let mut job = sample_job(OperationKind::AdaptiveClearing, FeatureKind::PlanarFace);
        job.depth = 0.0;
        job.stepdown = 2.0;
        job.stepover = 3.0;
        job.feature.boundary_polyline = vec![
            dvec3(0.0, 0.0, 10.0),
            dvec3(40.0, 0.0, 10.0),
            dvec3(40.0, 30.0, 10.0),
            dvec3(0.0, 30.0, 10.0),
        ];
        job.stock_aabb = Some(Aabb { min: dvec3(-2.0, -2.0, 0.0), max: dvec3(42.0, 32.0, 16.0) });
        job.lead_in = LeadStrategy::Plunge; // „von außen, sonst Helix“
        let tp = generate(&job, ToolpathId(41)).unwrap();
        let want = r + job.tool.diameter;
        let ds = descents(&tp);
        let outside: Vec<_> = ds.iter().filter(|p| edge_gap(**p) > 1e-6).collect();
        assert!(!outside.is_empty(), "adaptive enters from outside");
        for p in outside {
            assert!(edge_gap(*p) >= want - 0.2, "adaptive descent {p:?} only {:.2} from the stock", edge_gap(*p));
        }
    }

    #[test]
    fn contour_and_slot() {
        assert!(
            generate(
                &sample_job(OperationKind::ContourMilling, FeatureKind::Contour),
                ToolpathId(4)
            )
            .is_ok()
        );
        assert!(
            generate(
                &sample_job(OperationKind::SlotMilling, FeatureKind::Slot),
                ToolpathId(5)
            )
            .is_ok()
        );
    }

    #[test]
    fn bolted_flange_facing_avoids_hub() {
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        use crate::cam::engine::CamEngine;
        use crate::cam::operations::OperationKind;
        use crate::cam::tool::CuttingToolSpec;
        use crate::cam::toolpath::MotionType;
        use crate::scene::object_id::ToolId;

        let path =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        if !path.exists() {
            return;
        }
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut engine = CamEngine::new();
        let _ = engine.run_recognition(&mut doc).unwrap();
        let tools = vec![
            CuttingToolSpec::end_mill(ToolId(1), "EM10", 10.0),
            CuttingToolSpec::drill(ToolId(2), "D9", 9.0),
            CuttingToolSpec::drill(ToolId(3), "D24", 24.0),
            CuttingToolSpec::face_mill(ToolId(4), "FM50", 50.0),
        ];
        let _ = engine.run_automatic_plan(&tools, DVec3::ZERO);
        engine.validate_all(&tools, None, doc.bounding_box.as_ref());
        let jobs = engine.toolpath_jobs(&tools, None);
        let face_jobs: Vec<_> = jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling && !j.islands.is_empty())
            .collect();
        assert!(!face_jobs.is_empty(), "expected facing job with hub island");
        // Top (+Z) annular face — tool must fit the ring outside the hub.
        let job = face_jobs
            .iter()
            .find(|j| j.approach.z > 0.5)
            .copied()
            .unwrap_or(face_jobs[0]);
        assert!(
            job.tool.diameter + 1e-6 < 50.0,
            "island facing should not keep Ø50 face mill (got {})",
            job.tool.diameter
        );
        let isl = &job.islands[0];
        assert!(
            isl.height > 5.0,
            "hub island height should reflect boss protrusion, got {}",
            isl.height
        );
        let keep = isl.radius + job.tool.diameter * 0.5 + 0.5;
        let c = isl.center_world;
        let tp = generate(job, ToolpathId(99)).expect("island facing path");
        assert!(tp.length_of(MotionType::Feed) > 0.0);
        let face_z = job.feature.position.z;
        let min_retract = face_z + job.clearance + isl.height - 0.5;
        for p in &tp.points {
            let d = ((p.position.x - c.x).powi(2) + (p.position.y - c.y).powi(2)).sqrt();
            if p.motion == MotionType::Feed {
                assert!(
                    d + 1e-6 >= keep,
                    "feed {:?} inside hub keep-out r={keep}",
                    p.position
                );
            } else if p.motion == MotionType::Rapid && d < keep {
                assert!(
                    p.position.z + 1e-6 >= min_retract,
                    "rapid through hub at z={:.2}, need ≥ {:.2} (boss height retract)",
                    p.position.z,
                    min_retract
                );
            }
        }
    }

    #[test]
    fn underside_facing_not_from_above() {
        use crate::cam::feasibility::FeasibilityStatus;
        use crate::cam::feature::{CamFeature, FeatureKind};
        use crate::cam::operations::{CamOperation, OperationKind};
        use crate::cam::validation::check_geometry_with_body;
        use crate::geometry::bounding_box::Aabb;
        use crate::scene::object_id::{BodyId, FaceId, FeatureId, OperationId};
        use glam::dvec3;

        let body = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(100.0, 100.0, 25.0),
        };
        let bottom = CamFeature::planar_face(
            FeatureId(1),
            "Unterseite",
            BodyId(1),
            FaceId(1),
            dvec3(50.0, 50.0, 0.0),
            dvec3(0.0, 0.0, -1.0),
            10_000.0,
            Some(Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(100.0, 100.0, 0.1),
            }),
            0.95,
        );
        assert_eq!(bottom.kind, FeatureKind::PlanarFace);
        let mut op = CamOperation::base(
            OperationId(1),
            OperationKind::FaceMilling,
            "Plan von oben",
            FeatureId(1),
        );
        op.approach = DVec3::Z; // wrong: underside from above
        let bad = check_geometry_with_body(&bottom, &op, Some(&body));
        assert_eq!(
            bad.status,
            FeasibilityStatus::Infeasible,
            "{:?}",
            bad.messages
        );

        op.approach = -DVec3::Z; // correct: free side
        let ok = check_geometry_with_body(&bottom, &op, Some(&body));
        assert_ne!(
            ok.status,
            FeasibilityStatus::Infeasible,
            "{:?}",
            ok.messages
        );
    }

    #[test]
    fn underside_not_in_autoplan() {
        use crate::cam::operations::OperationKind;

        let (engine, jobs) = pipeline_jobs("testdata/bolted_flange.step");
        assert!(
            engine
                .operations
                .iter()
                .filter(|o| o.kind == OperationKind::FaceMilling)
                .all(|o| o.approach.z > -0.5),
            "Auto-Plan must skip underside facing"
        );
        assert!(
            jobs.iter()
                .filter(|j| j.operation_kind == OperationKind::FaceMilling)
                .all(|j| j.approach.z > -0.5),
            "no −Z facing toolpath jobs from auto-plan"
        );
        assert!(
            engine
                .operations
                .iter()
                .any(|o| o.kind == OperationKind::FaceMilling && o.approach.z > 0.5),
            "expected +Z top facing"
        );
    }

    fn stock_tools() -> Vec<CuttingToolSpec> {
        use crate::scene::object_id::ToolId;
        vec![
            CuttingToolSpec::end_mill(ToolId(1), "EM10", 10.0),
            CuttingToolSpec::drill(ToolId(2), "D6", 6.0),
            CuttingToolSpec::drill(ToolId(3), "D8", 8.0),
            CuttingToolSpec::drill(ToolId(4), "D9", 9.0),
            CuttingToolSpec::drill(ToolId(5), "D10", 10.0),
            CuttingToolSpec::drill(ToolId(6), "D24", 24.0),
            CuttingToolSpec::face_mill(ToolId(7), "FM50", 50.0),
        ]
    }

    fn pipeline_jobs(step: &str) -> (crate::cam::engine::CamEngine, Vec<ToolpathJobSpec>) {
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        use crate::cam::engine::CamEngine;

        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(step);
        assert!(path.exists(), "missing {step}");
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut engine = CamEngine::new();
        let _ = engine.run_recognition(&mut doc).unwrap();
        let tools = stock_tools();
        let _ = engine.run_automatic_plan(&tools, DVec3::ZERO);
        engine.validate_all(&tools, None, doc.bounding_box.as_ref());
        let jobs = engine.toolpath_jobs(&tools, None);
        (engine, jobs)
    }

    #[test]
    fn e2e_feature_gallery_all_op_kinds() {
        use crate::cam::operations::OperationKind;
        use std::collections::HashSet;

        let (_engine, jobs) = pipeline_jobs("testdata/feature_gallery.step");
        assert!(!jobs.is_empty(), "gallery should yield toolpath jobs");

        let mut ok_kinds = HashSet::new();
        let mut id = 200u64;
        for job in &jobs {
            match generate(job, ToolpathId(id)) {
                Ok(tp) => {
                    assert!(tp.points.len() >= 2, "{:?} empty path", job.operation_kind);
                    ok_kinds.insert(job.operation_kind);
                }
                Err(e) => {
                    // Limited island paths that still fail are soft; require kinds overall.
                    eprintln!("gallery job {:?} gen err: {e}", job.operation_kind);
                }
            }
            id += 1;
        }
        for need in [
            OperationKind::FaceMilling,
            OperationKind::PocketMilling,
            OperationKind::ContourMilling,
            OperationKind::SlotMilling,
            OperationKind::Drilling,
        ] {
            assert!(
                ok_kinds.contains(&need),
                "gallery missing successful {need:?} path; got {ok_kinds:?}"
            );
        }

        // Pocket with boss: feed outside keep-out.
        let island_pockets: Vec<_> = jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::PocketMilling && !j.islands.is_empty())
            .collect();
        assert!(
            !island_pockets.is_empty(),
            "gallery pocket+boss should attach islands"
        );
        let job = island_pockets[0];
        let keep = job.islands[0].radius + job.tool.diameter * 0.5;
        let c = job.islands[0].center_world;
        let tp = generate(job, ToolpathId(299)).expect("island pocket path");
        for p in &tp.points {
            if p.motion != MotionType::Feed {
                continue;
            }
            let d = ((p.position.x - c.x).powi(2) + (p.position.y - c.y).powi(2)).sqrt();
            assert!(
                d + 1e-6 >= keep,
                "gallery pocket feed {:?} inside keep-out",
                p.position
            );
        }
    }

    #[test]
    fn e2e_bolted_flange_drills_and_facing() {
        use crate::cam::operations::OperationKind;

        let (_engine, jobs) = pipeline_jobs("testdata/bolted_flange.step");
        let drills: Vec<_> = jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::Drilling)
            .collect();
        assert!(drills.len() >= 2, "flange should have bolt + hub drills");
        for (i, j) in drills.iter().enumerate() {
            let tp = generate(j, ToolpathId(300 + i as u64)).expect("flange drill");
            assert!(tp.length_of(MotionType::Feed) > 0.0);
        }
        assert!(
            jobs.iter()
                .any(|j| j.operation_kind == OperationKind::FaceMilling && !j.islands.is_empty()),
            "flange facing with hub island"
        );
    }

    #[test]
    fn e2e_box_smoke_face_path() {
        use crate::cam::operations::OperationKind;

        let (_engine, jobs) = pipeline_jobs("testdata/box.step");
        let face = jobs
            .iter()
            .find(|j| j.operation_kind == OperationKind::FaceMilling)
            .expect("box face job");
        let tp = generate(face, ToolpathId(400)).expect("box face path");
        assert!(tp.length_of(MotionType::Feed) > 0.0);
    }

    /// Phase 5: rectangular inner contour → polygon keep-out; Face/Pocket/Stock/Contour avoid it.
    #[test]
    fn rectangular_inner_face_avoids_keepout() {
        use super::keepout::{KeepOut, inside_keepout, keepouts_xy_frame};

        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        job.depth = 0.5;
        job.stepdown = 0.5;
        // 12×8 mm rectangular pocket in plate centre (20,15).
        job.feature.inner_boundary_polylines = vec![vec![
            dvec3(14.0, 11.0, 10.0),
            dvec3(26.0, 11.0, 10.0),
            dvec3(26.0, 19.0, 10.0),
            dvec3(14.0, 19.0, 10.0),
            dvec3(14.0, 11.0, 10.0),
        ]];
        let frame = cut_frame_for_job(&job);
        let kos = keepouts_xy_frame(&job, &frame);
        assert!(
            kos.iter().any(|k| matches!(k, KeepOut::Polygon { .. })),
            "rect inner must be polygon keep-out"
        );
        let tp = generate(&job, ToolpathId(501)).expect("face with rect keep-out");
        assert!(tp.length_of(MotionType::Feed) > 0.0);
        // Raw hole: no feed centre. Grown keep-out boundary may host clip endpoints.
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            assert!(
                !(p.position.x > 14.0 + 1e-6
                    && p.position.x < 26.0 - 1e-6
                    && p.position.y > 11.0 + 1e-6
                    && p.position.y < 19.0 - 1e-6),
                "feed {:?} inside raw rectangular hole",
                p.position
            );
        }
        assert!(
            inside_keepout(0.0, 0.0, &kos),
            "hole centre must be inside grown keep-out"
        );
    }

    #[test]
    fn rectangular_inner_stock_pocket_contour() {
        use super::keepout::keepouts_xy_frame;

        let inners = vec![vec![
            dvec3(14.0, 11.0, 10.0),
            dvec3(26.0, 11.0, 10.0),
            dvec3(26.0, 19.0, 10.0),
            dvec3(14.0, 19.0, 10.0),
            dvec3(14.0, 11.0, 10.0),
        ]];
        for (kind, feat, id) in [
            (OperationKind::StockClearing, FeatureKind::PlanarFace, 502),
            (OperationKind::PocketMilling, FeatureKind::Pocket, 503),
            (OperationKind::ContourMilling, FeatureKind::Contour, 504),
            (
                OperationKind::AdaptiveClearing,
                FeatureKind::PlanarFace,
                505,
            ),
        ] {
            let mut job = sample_job(kind, feat);
            job.depth = 2.0;
            job.stepdown = 2.0;
            job.feature.inner_boundary_polylines = inners.clone();
            if kind == OperationKind::AdaptiveClearing {
                job.feature.boundary_polyline = vec![
                    dvec3(0.0, 0.0, 10.0),
                    dvec3(40.0, 0.0, 10.0),
                    dvec3(40.0, 30.0, 10.0),
                    dvec3(0.0, 30.0, 10.0),
                    dvec3(0.0, 0.0, 10.0),
                ];
            }
            if kind == OperationKind::StockClearing {
                job.stock_aabb = Some(Aabb {
                    min: dvec3(0.0, 0.0, 0.0),
                    max: dvec3(40.0, 30.0, 12.0),
                });
                job.feature_bound_region = true;
            }
            let _kos = keepouts_xy_frame(&job, &cut_frame_for_job(&job));
            let tp = match generate(&job, ToolpathId(id)) {
                Ok(t) => t,
                Err(_) => continue, // some strategies may reject tight geometry
            };
            if tp.length_of(MotionType::Feed) < 1e-6 {
                continue;
            }
            for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
                assert!(
                    !(p.position.x > 14.0 + 1e-6
                        && p.position.x < 26.0 - 1e-6
                        && p.position.y > 11.0 + 1e-6
                        && p.position.y < 19.0 - 1e-6),
                    "{kind:?}: feed {:?} inside raw rectangular hole",
                    p.position
                );
            }
        }
    }

    #[test]
    fn circle_inner_regression_still_circle() {
        use super::keepout::{KeepOut, keepouts_xy_frame};
        use std::f64::consts::TAU;

        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        job.depth = 0.5;
        let mut pts = Vec::new();
        let n = 48;
        for i in 0..n {
            let a = TAU * (i as f64) / n as f64;
            pts.push(dvec3(20.0 + 6.0 * a.cos(), 15.0 + 6.0 * a.sin(), 10.0));
        }
        pts.push(pts[0]);
        job.feature.inner_boundary_polylines = vec![pts];
        let frame = cut_frame_for_job(&job);
        let kos = keepouts_xy_frame(&job, &frame);
        assert!(
            matches!(kos[0], KeepOut::Circle { .. }),
            "circular inner must stay Circle keep-out"
        );
        let tp = generate(&job, ToolpathId(506)).expect("face with circle keep-out");
        let keep = 6.0 + job.tool.diameter * 0.5 + 0.75;
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            let d = ((p.position.x - 20.0).powi(2) + (p.position.y - 15.0).powi(2)).sqrt();
            assert!(d + 1e-6 >= keep, "feed inside circle keep-out");
        }
    }

    #[test]
    fn e2e_bolted_flange_hub_keepout_holes_are_voids() {
        use super::keepout::{inside_keepout, keepouts_xy_frame};

        let path =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        if !path.exists() {
            return;
        }
        let (_engine, jobs) = pipeline_jobs("testdata/bolted_flange.step");
        let face = jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling)
            .find(|j| !j.feature.inner_boundary_polylines.is_empty() || !j.islands.is_empty())
            .expect("flange face with inners/islands");
        // Phase 14.21: hub island remains; hole mouths are voids (mask).
        assert!(
            face.islands.iter().any(|i| i.height > 5.0),
            "hub boss must remain a raised island"
        );
        assert!(
            !face.inner_void_mask.is_empty(),
            "engine must attach void mask for classified inners"
        );
        let n_void = face.inner_void_mask.iter().filter(|v| **v).count();
        assert!(
            n_void >= 6,
            "expected ≥6 bolt(+central) hole voids, got {n_void}"
        );
        let frame = cut_frame_for_job(face);
        let kos = keepouts_xy_frame(face, &frame);
        assert!(!kos.is_empty(), "hub must still yield keep-outs");
        // Keep-out count should be dominated by hub, not 7 hole disks.
        assert!(
            kos.len() <= 3,
            "hole mouths must not each become keep-outs (kos={})",
            kos.len()
        );
        let tp = generate(face, ToolpathId(507)).expect("flange face");
        assert!(tp.length_of(MotionType::Feed) > 0.0);
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            let d = p.position - frame.origin;
            assert!(
                !inside_keepout(d.dot(frame.x), d.dot(frame.y), &kos),
                "feed inside hub keep-out"
            );
        }
    }

    /// M45: a slot with one round end (densely sampled arc) is machined
    /// centred in its extent — the vertex mean drifted 12.9 mm to the arc.
    #[test]
    fn m45_slot_centred_despite_one_round_end() {
        let mut job = sample_job(OperationKind::SlotMilling, FeatureKind::Slot);
        let mut poly = vec![dvec3(105.0, 27.0, 19.0), dvec3(140.0, 27.0, 19.0)];
        for i in 1..12 {
            let a = std::f64::consts::FRAC_PI_2 - std::f64::consts::PI * i as f64 / 12.0;
            poly.push(dvec3(140.0 + 5.0 * a.cos(), 22.0 + 5.0 * a.sin(), 19.0));
        }
        poly.extend([dvec3(140.0, 17.0, 19.0), dvec3(105.0, 17.0, 19.0), dvec3(105.0, 27.0, 19.0)]);
        job.feature.boundary_polyline = poly;
        job.feature.bounds = Some(Aabb {
            min: dvec3(105.0, 17.0, 19.0),
            max: dvec3(145.0, 27.0, 25.0),
        });
        job.feature.primary = 40.0;
        job.feature.secondary = 10.0;
        job.depth = 6.0;
        let tp = generate(&job, ToolpathId(45)).unwrap();
        let feeds: Vec<_> = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .map(|p| p.position.x)
            .collect();
        let (lo, hi) = feeds
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &x| (a.min(x), b.max(x)));
        // Ø10: centre line 110..140 inside the 105..145 slot.
        assert!((lo - 110.0).abs() < 1e-6 && (hi - 140.0).abs() < 1e-6, "{lo}..{hi}");
    }

    /// M73: entry options — facing „von außen“: no ramp, every descent with
    /// the whole tool outside the stock; slot „Rampe über die ganze Länge“:
    /// one ramp per level at the set slope; entry feed on entry moves only.
    #[test]
    fn m73_entry_variants_slope_and_feed() {
        use crate::cam::toolpath::MoveRole;
        // Facing from outside.
        let mut job = sample_job(OperationKind::FaceMilling, FeatureKind::PlanarFace);
        job.feature.boundary_polyline = vec![
            dvec3(0.0, 0.0, 10.0),
            dvec3(40.0, 0.0, 10.0),
            dvec3(40.0, 30.0, 10.0),
            dvec3(0.0, 30.0, 10.0),
            dvec3(0.0, 0.0, 10.0),
        ];
        job.stock_aabb = Some(Aabb { min: dvec3(-2.0, -2.0, 0.0), max: dvec3(42.0, 32.0, 12.0) });
        job.stepdown = 1.0;
        job.lead_in = LeadStrategy::Outside;
        job.entry.feed_factor = Some(0.4);
        let tp = generate(&job, ToolpathId(73)).unwrap();
        let r = job.tool.diameter * 0.5;
        let frame = cut_frame_for_job(&job);
        let mut descents = 0;
        for w in tp.points.windows(2) {
            if w[1].motion != MotionType::Feed {
                continue;
            }
            let (a, c) = (frame.local(w[0].position), frame.local(w[1].position));
            if a.z - c.z > 1e-9 {
                let lat = (c.x - a.x).plane_len(c.y - a.y);
                assert!(lat < 1e-9, "a ramp although „von außen“ was chosen");
                let wc = w[1].position;
                assert!(
                    wc.x < -2.0 - r || wc.x > 42.0 + r || wc.y < -2.0 - r || wc.y > 32.0 + r,
                    "descent inside the stock at ({:.2},{:.2})",
                    wc.x,
                    wc.y
                );
                // Entry feed: 40 % of the path feed on the descent.
                assert_eq!(w[1].role, MoveRole::Plunge);
                assert!((w[1].feed_rate.unwrap() - job.feed_rate * 0.4).abs() < 1e-6);
                descents += 1;
            }
        }
        assert!(descents >= 2, "one outside entry per level, got {descents}");
        // Cutting feeds keep the path feed.
        assert!(tp.points.iter().any(|p| p.motion == MotionType::Feed
            && p.role != MoveRole::Plunge
            && (p.feed_rate.unwrap() - job.feed_rate).abs() < 1e-6));

        // Slot: one ramp over the whole length at slope 1:20.
        let mut slot = sample_job(OperationKind::SlotMilling, FeatureKind::Slot);
        slot.feature.boundary_polyline = vec![
            dvec3(105.0, 17.0, 19.0),
            dvec3(145.0, 17.0, 19.0),
            dvec3(145.0, 27.0, 19.0),
            dvec3(105.0, 27.0, 19.0),
            dvec3(105.0, 17.0, 19.0),
        ];
        slot.feature.bounds = Some(Aabb { min: dvec3(105.0, 17.0, 19.0), max: dvec3(145.0, 27.0, 25.0) });
        slot.feature.primary = 40.0;
        slot.feature.secondary = 10.0;
        slot.depth = 6.0;
        slot.stepdown = 1.0;
        slot.lead_in = LeadStrategy::Ramp;
        slot.entry.slope = Some(0.05);
        let tp = generate(&slot, ToolpathId(74)).unwrap();
        for w in tp.points.windows(2) {
            if w[1].motion != MotionType::Feed {
                continue;
            }
            let (a, c) = (w[0].position, w[1].position);
            let lat = (c.x - a.x).plane_len(c.y - a.y);
            let dz = a.z - c.z;
            if dz > 1e-9 && lat > 1e-9 {
                assert!(dz <= 0.05 * lat + 1e-6, "steeper than 1:20: {dz} over {lat}");
            }
        }
    }

    /// M71: arc leads on a contour: no ramp; every vertical descent lies with
    /// the whole tool outside the stock; the arc ends tangentially on the
    /// contour start (last two lead points along the first contour edge).
    #[test]
    fn m71_contour_arc_leads() {
        let mut job = sample_job(OperationKind::ContourMilling, FeatureKind::Contour);
        job.feature.boundary_polyline = vec![
            dvec3(0.0, 0.0, 10.0),
            dvec3(40.0, 0.0, 10.0),
            dvec3(40.0, 30.0, 10.0),
            dvec3(0.0, 30.0, 10.0),
            dvec3(0.0, 0.0, 10.0),
        ];
        job.depth = 3.0;
        job.stepdown = 1.0;
        job.stock_aabb = Some(Aabb {
            min: dvec3(-2.0, -2.0, 0.0),
            max: dvec3(42.0, 32.0, 10.0),
        });
        job.lead_in = LeadStrategy::Arc;
        // The arc start lies ~3 mm (tool edge) beside this 2 mm stock: with the
        // default safety distance (1 × Ø) a straight lead outwards comes first
        // — still no ramp, every descent outside the stock with 1 × Ø.
        let default_clear = generate(&job, ToolpathId(73)).unwrap();
        let rd = job.tool.diameter * 0.5 + job.tool.diameter;
        let mut descents = 0;
        for w in default_clear.points.windows(2) {
            let (a, c) = (w[0].position, w[1].position);
            if w[1].motion == MotionType::Feed && a.z - c.z > 1e-9 {
                assert!((c.x - a.x).plane_len(c.y - a.y) < 1e-9, "ramp instead of the arc lead");
                assert!(
                    // 0.05 mm: the stock silhouette is that much finer than its box.
                    c.x < -2.0 - rd + 0.05 || c.x > 42.0 + rd - 0.05 || c.y < -2.0 - rd + 0.05 || c.y > 32.0 + rd - 0.05,
                    "descent at ({:.2},{:.2}) within the safety distance",
                    c.x,
                    c.y
                );
                descents += 1;
            }
        }
        assert!(descents >= 3, "one entry per level, got {descents}");
        job.entry.outside_clearance = Some(2.0);
        let arc = generate(&job, ToolpathId(71)).unwrap();
        job.lead_in = LeadStrategy::Ramp;
        let ramp = generate(&job, ToolpathId(72)).unwrap();
        assert_ne!(arc.points.len(), ramp.points.len(), "arc leads change the path");
        let r = job.tool.diameter * 0.5 + 2.0;
        let outside = |x: f64, y: f64| {
            // Tool disk + safety distance fully outside the stock rectangle.
            x < -2.0 - r || x > 42.0 + r || y < -2.0 - r || y > 32.0 + r
        };
        let mut verticals = 0;
        for w in arc.points.windows(2) {
            if w[1].motion != MotionType::Feed {
                continue;
            }
            let (a, c) = (w[0].position, w[1].position);
            let lat = (c.x - a.x).plane_len(c.y - a.y);
            let dz = a.z - c.z;
            if dz > 1e-9 {
                assert!(lat < 1e-9, "ramp with arc leads: {dz} over {lat}");
                assert!(outside(c.x, c.y), "descent at ({:.2},{:.2}) not outside the stock", c.x, c.y);
                verticals += 1;
            }
        }
        assert!(verticals >= 3, "one entry per level, got {verticals}");
    }

    /// A round part with 1 mm of stock: „Bogen von außen“ enters by a
    /// straight lead from outside and the arc — no ramp on the contour.
    #[test]
    fn contour_arc_lead_on_a_round_part_comes_from_outside() {
        let mut job = sample_job(OperationKind::ContourMilling, FeatureKind::Contour);
        job.feature.boundary_polyline = (0..=64)
            .map(|i| {
                let a = 2.0 * std::f64::consts::PI * i as f64 / 64.0;
                dvec3(25.0 * a.cos(), 25.0 * a.sin(), 10.0)
            })
            .collect();
        job.depth = 3.0;
        job.stepdown = 1.0;
        job.stock_aabb = Some(Aabb { min: dvec3(-26.0, -26.0, 0.0), max: dvec3(26.0, 26.0, 10.0) });
        job.lead_in = LeadStrategy::Arc;
        let tp = generate(&job, ToolpathId(74)).unwrap();
        let rd = job.tool.diameter * 1.5;
        let mut descents = 0;
        for w in tp.points.windows(2) {
            let (a, c) = (w[0].position, w[1].position);
            if w[1].motion == MotionType::Feed && a.z - c.z > 1e-9 {
                assert!((c.x - a.x).plane_len(c.y - a.y) < 1e-9, "ramp instead of the arc lead");
                assert!(
                    c.x.abs() > 26.0 + rd - 0.05 || c.y.abs() > 26.0 + rd - 0.05,
                    "descent at ({:.2},{:.2}) within the safety distance",
                    c.x,
                    c.y
                );
                descents += 1;
            }
        }
        assert!(descents >= 3, "one entry per level, got {descents}");
    }

    /// 2026-12-28: 3D roughing went down at rapid to one level above, where
    /// the levels above had cleared another area: what the path left standing
    /// under the helix is known, a rib at its rim too.
    #[test]
    fn a_helix_knows_what_stands_under_it() {
        let job = sample_job(OperationKind::ThreeDRoughing, FeatureKind::Freeform);
        let mut b = PathBuilder::new(&job, crate::cam::toolpath_gen::cut_frame_for_job(&job));
        let (c, hr, r, top) = ((50.0, 0.0), 2.0, 6.0, 12.0);
        let stands = |b: &PathBuilder| strategies::stands_under_helix(b, c, hr, r, top);
        assert_eq!(stands(&b), top);
        // The same helix one level higher took all of it.
        let turn = |b: &mut PathBuilder, z: f64| {
            b.rapid_local(DVec3::new(c.0 + hr, c.1, 30.0));
            for i in 0..=48 {
                let (s, k) = (i as f64 / 48.0 * std::f64::consts::TAU).sin_cos();
                b.feed_local(DVec3::new(c.0 + hr * k, c.1 + hr * s, z));
            }
            b.rapid_local(DVec3::new(c.0 + hr, c.1, 30.0));
        };
        turn(&mut b, 9.0);
        assert!((stands(&b) - 9.0).abs() < 1e-9);
        // Lower beside it only: a rib of the level above is left at the rim.
        b.rapid_local(DVec3::new(48.5, -20.0, 30.0));
        b.feed_local(DVec3::new(48.5, -20.0, 3.0));
        b.feed_local(DVec3::new(48.5, 20.0, 3.0));
        assert!((stands(&b) - 9.0).abs() < 1e-9);
        // A rapid takes nothing.
        b.rapid_local(DVec3::new(53.0, 20.0, 3.0));
        b.rapid_local(DVec3::new(53.0, -20.0, 3.0));
        assert!((stands(&b) - 9.0).abs() < 1e-9);
        turn(&mut b, 3.0);
        assert!((stands(&b) - 3.0).abs() < 1e-9);
    }

    /// M70: helix boring Ø10 with a Ø6 end mill: no vertical feed into the
    /// hole (only the 0.5 mm air feed to its top), helix slope ≤ 1:10, tool
    /// centre never beyond hole radius − R, reaches the full depth.
    #[test]
    fn m70_helix_bore_levels_and_bounds() {
        let mut job = sample_job(OperationKind::Drilling, FeatureKind::Hole);
        job.helix_bore = true;
        job.tool = CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(7), "EM6", 6.0);
        job.tool.flute_length = 30.0;
        job.feature.primary = 10.0;
        job.depth = 12.0;
        job.stepdown = 2.0;
        job.stepover = 1.5;
        let tp = generate(&job, ToolpathId(70)).unwrap();
        let frame = crate::cam::toolpath_gen::cut_frame_for_job(&job);
        let local: Vec<_> = tp.points.iter().map(|p| (frame.local(p.position), p.motion)).collect();
        let mut zmin = f64::INFINITY;
        for w in local.windows(2) {
            let ((a, _), (c, m)) = (w[0], w[1]);
            if m != MotionType::Feed {
                continue;
            }
            let lat = (c.x - a.x).plane_len(c.y - a.y);
            let dz = a.z - c.z;
            if dz > 1e-9 {
                if lat < 1e-9 {
                    assert!(c.z >= -1e-6, "vertical feed into the hole to z={}", c.z);
                } else {
                    assert!(dz <= 0.1 * lat + 1e-6, "helix steeper than 1:10: {dz} over {lat}");
                }
            }
            assert!(c.x.plane_len(c.y) <= 5.0 - 3.0 + 1e-6, "tool centre beyond the wall");
            zmin = zmin.min(c.z);
        }
        assert!((zmin + 12.0).abs() < 1e-6, "full depth: {zmin}");
    }

    /// M66: a short slot (centre line 2 mm, stepdown 1 mm) is entered by a
    /// back-and-forth ramp ≤ 1:10 — no descent steeper than that into the slot
    /// (only the 0.2 mm feed in air down to the slot top is vertical).
    #[test]
    fn m66_short_slot_pendulum_ramp() {
        let mut job = sample_job(OperationKind::SlotMilling, FeatureKind::Slot);
        job.feature.boundary_polyline = vec![
            dvec3(105.0, 17.0, 19.0),
            dvec3(117.0, 17.0, 19.0),
            dvec3(117.0, 27.0, 19.0),
            dvec3(105.0, 27.0, 19.0),
            dvec3(105.0, 17.0, 19.0),
        ];
        job.feature.bounds = Some(Aabb {
            min: dvec3(105.0, 17.0, 19.0),
            max: dvec3(117.0, 27.0, 25.0),
        });
        job.feature.primary = 12.0;
        job.feature.secondary = 10.0;
        job.depth = 6.0;
        job.stepdown = 1.0;
        let tp = generate(&job, ToolpathId(66)).unwrap();
        let mut ramp_moves = 0;
        for w in tp.points.windows(2) {
            if w[1].motion != MotionType::Feed {
                continue;
            }
            let (a, b) = (w[0].position, w[1].position);
            let horiz = ((b.x - a.x).powi(2) + (b.y - a.y).powi(2)).sqrt();
            let dz = a.z - b.z;
            if dz <= 1e-9 {
                continue;
            }
            if horiz < 1e-9 {
                assert!(dz <= 0.2 + 1e-6, "vertical feed of {dz} mm into the slot");
            } else {
                assert!(dz <= 0.1 * horiz + 1e-6, "ramp steeper than 1:10: dz {dz} over {horiz}");
                ramp_moves += 1;
            }
        }
        assert!(ramp_moves >= 6, "a pendulum ramp per layer expected, got {ramp_moves}");
    }

    /// M45: a contour is entered by ramps on its own path — no vertical feed
    /// plunge, no feed move through the inside of the contour.
    #[test]
    fn m45_contour_ramps_on_path_never_through_part() {
        let mut job = sample_job(OperationKind::ContourMilling, FeatureKind::Contour);
        job.feature.boundary_polyline = vec![
            dvec3(0.0, 0.0, 10.0),
            dvec3(40.0, 0.0, 10.0),
            dvec3(40.0, 30.0, 10.0),
            dvec3(0.0, 30.0, 10.0),
            dvec3(0.0, 0.0, 10.0),
        ];
        job.depth = 3.0;
        job.stepdown = 1.0;
        job.lead_in = LeadStrategy::Ramp;
        let tp = generate(&job, ToolpathId(46)).unwrap();
        let slope_max = (CONTOUR_RAMP_DEG_FOR_TEST + 0.01).to_radians().tan();
        let mut descended = 0.0;
        for w in tp.points.windows(2) {
            if w[1].motion != MotionType::Feed {
                continue;
            }
            let (a, b) = (w[0].position, w[1].position);
            let horiz = ((b.x - a.x).powi(2) + (b.y - a.y).powi(2)).sqrt();
            let dz = a.z - b.z;
            if dz > 1e-9 {
                assert!(dz <= horiz * slope_max + 1e-9, "plunge {a:?} → {b:?}");
                descended += dz;
            }
            // Tool centre stays outside the part outline (offset by R = 5).
            for p in [a, b] {
                let inside = p.x > 0.0 + 1e-6 && p.x < 40.0 - 1e-6 && p.y > 0.0 + 1e-6 && p.y < 30.0 - 1e-6;
                assert!(!inside, "feed inside the contour at {p:?}");
            }
        }
        assert!(descended > 2.9, "ramped down the full depth ({descended})");
    }
}

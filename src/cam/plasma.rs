//! Plasma cutting (accepted 2026-12-11): a plate cut out along its contours
//! with a plasma torch, written for LinuxCNC QtPlasmaC.
//!
//! - The contours are the plate's B-Rep cut at half its thickness (exact,
//!   splines included). A contour at even nesting depth is an outline, at odd
//!   depth a hole.
//! - Kerf: the path runs half the kerf beside the contour on the scrap side
//!   (outlines outside, holes inside). Outlines are cut clockwise, holes
//!   counter-clockwise — the part on the right of the torch, where the arc
//!   cuts square.
//! - The torch pierces in the scrap and runs onto the contour on a quarter
//!   arc (lead-in); outlines leave on a short arc (lead-out).
//! - Holes up to [`PlasmaSettings::hole_diameter`] are cut slower
//!   ([`PlasmaSettings::hole_speed_pct`]), without lead-out: the torch goes
//!   off where the circle closes and runs on [`PlasmaSettings::overcut`]
//!   with the torch off (over cut, no notch when the slug drops).
//! - Order: the deepest contours first — holes before the outline around
//!   them, so the part stays in the sheet until its last cut.
//!
//! In the path the torch is a flat tool of kerf diameter going through the
//! plate, so playback and simulation show the kerf. The QtPlasmaC writer
//! ([`qtplasmac_program`]) drops Z: the control probes the plate and sets
//! pierce and cut height from the material.

use crate::cam::toolpath::{MotionType, MoveRole, Toolpath, ToolpathPoint};
use glam::{DVec2, DVec3};
use serde::{Deserialize, Serialize};
use std::f64::consts::FRAC_PI_2;

/// What the machine does: mill or cut with a plasma torch.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum MachineProcess {
    #[default]
    Milling,
    Plasma,
}

impl MachineProcess {
    pub fn label(self) -> &'static str {
        match self {
            Self::Milling => t!("plasma.process_milling"),
            Self::Plasma => t!("plasma.process_plasma"),
        }
    }
    /// On the process tile.
    pub fn label_short(self) -> &'static str {
        match self {
            Self::Milling => t!("plasma.short_milling"),
            Self::Plasma => t!("plasma.short_plasma"),
        }
    }
}

/// One line of the cut chart: the values for a material and thickness.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlasmaMaterial {
    pub name: String,
    /// Sheet thickness [mm].
    pub thickness: f64,
    /// Kerf width [mm].
    pub kerf: f64,
    /// Cut feed [mm/min].
    pub feed: f64,
    /// Pierce height [mm].
    pub pierce_height: f64,
    /// Pierce delay [s].
    pub pierce_delay: f64,
    /// Cut height [mm].
    pub cut_height: f64,
    /// Cut current [A] (0 = not given).
    #[serde(default)]
    pub amps: f64,
}

impl PlasmaMaterial {
    /// The example from the QtPlasmaC manual (magic comment): mild steel
    /// 5 mm at 40 A. Only a start — the torch's cut chart decides.
    pub fn example() -> Self {
        Self {
            name: t!("plasma.example_material").into(),
            thickness: 5.0,
            kerf: 1.0,
            feed: 3000.0,
            pierce_height: 3.1,
            pierce_delay: 0.1,
            cut_height: 0.75,
            amps: 40.0,
        }
    }
}

/// Plasma settings of the machine.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PlasmaSettings {
    pub materials: Vec<PlasmaMaterial>,
    /// Material the plan cuts with (index into `materials`).
    pub active: usize,
    /// Lead-in arc radius [mm].
    pub lead_in: f64,
    /// Lead-out arc radius of outlines [mm]; 0 = none.
    pub lead_out: f64,
    /// Holes up to this Ø [mm] are cut as small holes (QtPlasmaC default 32).
    pub hole_diameter: f64,
    /// Feed of small holes [% of the cut feed] (QtPlasmaC default 60).
    pub hole_speed_pct: f64,
    /// Over cut of small holes with the torch off [mm] (QtPlasmaC default 4).
    pub overcut: f64,
    /// Copies of the part on the sheet (1 = the part alone). Not saved:
    /// every start and every new part begin with the part alone.
    #[serde(skip, default = "default_copies")]
    pub copies: u32,
    /// Web between the copies [mm] (without common cuts).
    #[serde(default = "default_web")]
    pub web: f64,
    /// Copies share their straight edges: one cut between two parts
    /// (rectangular parts; others keep the web).
    #[serde(default)]
    pub common_cut: bool,
    /// Torch body Ø and length (shield cap to the holder) [mm].
    #[serde(default = "default_torch_d")]
    pub torch_d: f64,
    #[serde(default = "default_torch_len")]
    pub torch_len: f64,
    /// Indexed tube cutting: the tube clamped on the rotary axis and its
    /// flat sides (set by the session on the job's copy only; never part of
    /// the machine data).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tube: Option<PlasmaTube>,
    /// The one contour to cut (set per operation by the session; not saved).
    #[serde(skip)]
    pub contour: Option<PlasmaContour>,
}

/// A tube with flat sides clamped on the rotary axis (indexed tube cutting,
/// accepted 2026-12-13): each side is turned up (A) and the openings in its
/// wall are cut like holes in a plate. No cuts across the tube's edges
/// (cutting to length, mitres).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlasmaTube {
    /// The rotary axis in the part frame (the part as clamped, A = 0).
    pub axis: crate::cam::wrap::WrapAxis,
    pub sides: Vec<TubeSide>,
    /// How far the tube reaches into the jaws, behind `axis.point` [mm].
    #[serde(default)]
    pub clamp_len: f64,
    /// Radius of the jaws' envelope about the axis [mm] (0: no chuck known).
    #[serde(default)]
    pub jaw_r: f64,
}

/// Openings too close to the chuck: the torch would reach the jaws there.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TubeJawConflict {
    /// Distance of the nearest opening's edge from the jaws [mm] (negative:
    /// inside them).
    pub reach: f64,
    /// Distance the torch needs from the jaws there [mm].
    pub needed: f64,
    /// Clamping length that leaves that distance [mm] (≤ 0: none does).
    pub max_clamp: f64,
}

/// The shortest clamping length that still holds a tube [mm].
pub const MIN_TUBE_CLAMP_MM: f64 = 3.0;

/// A flat side of the tube: outward normal (square to the axis), distance of
/// its outer face from the axis and the wall thickness [mm].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TubeSide {
    pub normal: DVec3,
    pub outer: f64,
    pub wall: f64,
}

/// The flat sides of a tube from its plane faces (world: centre, normal,
/// area): faces square to the axis are grouped by the side they look out
/// of; the outermost is the side's outer face, the largest one inside it
/// the inner face — the wall between them. A side without an inner face
/// (a solid bar) is no tube side.
pub fn tube_sides(axis: &crate::cam::wrap::WrapAxis, faces: &[(DVec3, DVec3, f64)]) -> Vec<TubeSide> {
    const ANG: f64 = 1e-4;
    // (outward direction, offset from the axis, area)
    let mut seen: Vec<(DVec3, f64, f64)> = Vec::new();
    for &(c, n, area) in faces {
        let n = n.normalize_or_zero();
        if n == DVec3::ZERO || n.dot(axis.dir).abs() > ANG {
            continue;
        }
        let off = (c - axis.point).dot(n);
        if off.abs() < 1e-6 {
            continue;
        }
        let o = if off > 0.0 { n } else { -n };
        seen.push((o, off.abs(), area));
    }
    let mut groups: Vec<(DVec3, Vec<(f64, f64)>)> = Vec::new();
    for (o, off, area) in seen {
        match groups.iter_mut().find(|g| g.0.dot(o) > 1.0 - ANG) {
            Some(g) => g.1.push((off, area)),
            None => groups.push((o, vec![(off, area)])),
        }
    }
    let mut sides = Vec::new();
    for (o, faces) in groups {
        let outer = faces.iter().map(|f| f.0).fold(f64::NEG_INFINITY, f64::max);
        let inner = faces
            .iter()
            .filter(|f| f.0 < outer - 1e-4)
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .map(|f| f.0);
        if let Some(inner) = inner {
            sides.push(TubeSide { normal: o, outer, wall: outer - inner });
        }
    }
    sides
}

/// Rotary angle [deg, −180…180] that turns the side with outward normal `n`
/// up to the torch.
pub fn side_angle(axis: &crate::cam::wrap::WrapAxis, n: DVec3) -> f64 {
    let phi = n.dot(axis.e2).atan2(n.dot(axis.e1));
    let a = axis.angle_for(phi);
    let w = (a + 180.0).rem_euclid(360.0) - 180.0;
    if w <= -180.0 + 1e-9 { 180.0 } else { w }
}

/// Where a path point is on the machine: a point of a tube path (part
/// frame, A = 0) turned about the rotary axis by its angle; else as it is.
pub fn machine_position(tp: &Toolpath, p: &ToolpathPoint) -> DVec3 {
    match (tp.rotary.as_ref(), p.rotary_deg) {
        (Some(ax), Some(a)) => ax.point + glam::DQuat::from_axis_angle(ax.dir, a.to_radians()) * (p.position - ax.point),
        _ => p.position,
    }
}

fn default_copies() -> u32 {
    1
}
fn default_web() -> f64 {
    5.0
}
fn default_torch_d() -> f64 {
    32.0
}
fn default_torch_len() -> f64 {
    180.0
}

impl Default for PlasmaSettings {
    fn default() -> Self {
        Self {
            materials: vec![PlasmaMaterial::example()],
            active: 0,
            lead_in: 4.0,
            lead_out: 2.0,
            hole_diameter: 32.0,
            hole_speed_pct: 60.0,
            overcut: 4.0,
            copies: default_copies(),
            web: default_web(),
            common_cut: false,
            torch_d: default_torch_d(),
            torch_len: default_torch_len(),
            tube: None,
            contour: None,
        }
    }
}

impl PlasmaSettings {
    pub fn material(&self) -> Option<&PlasmaMaterial> {
        self.materials.get(self.active).or(self.materials.first())
    }

    /// Tip of the torch path → nozzle: the arc through the sheet of the
    /// active material plus its cut height [mm].
    pub fn arc_length(&self) -> f64 {
        self.material().map_or(6.0, |m| m.thickness + m.cut_height) + THROUGH_MM
    }

    /// The torch as holder steps from the nozzle upwards: nozzle and shield
    /// cap (cones), the body, the clamp and the lifter of the height
    /// control above it.
    pub fn torch_segments(&self) -> Vec<crate::cam::tool::HolderSegment> {
        let seg = |height: f64, lower_diameter: f64, upper_diameter: f64| crate::cam::tool::HolderSegment {
            height,
            lower_diameter,
            upper_diameter,
        };
        let d = if self.torch_d.is_finite() && self.torch_d > 5.0 { self.torch_d } else { default_torch_d() };
        let len = if self.torch_len.is_finite() && self.torch_len > 40.0 { self.torch_len } else { default_torch_len() };
        vec![
            seg(8.0, d * 0.3, d * 0.6),
            seg(16.0, d * 0.6, d * 0.85),
            seg(len - 24.0, d, d),
            seg(50.0, d + 30.0, d + 30.0),
            seg(160.0, d + 14.0, d + 14.0),
        ]
    }

    /// Widest radius of the torch between `from` and `to` above the nozzle
    /// [mm] (its steps taper linearly).
    pub fn torch_radius_between(&self, from: f64, to: f64) -> f64 {
        let mut z = 0.0;
        let mut r: f64 = 0.0;
        for seg in self.torch_segments() {
            let (lo, hi) = (z, z + seg.height);
            z = hi;
            let (a, b) = (from.max(lo), to.min(hi));
            if a > b || seg.height <= 0.0 {
                continue;
            }
            let at = |h: f64| seg.lower_diameter + (seg.upper_diameter - seg.lower_diameter) * (h - lo) / seg.height;
            r = r.max(0.5 * at(a).max(at(b)));
        }
        r
    }
}

/// A closed contour of the plate (XY, closed: last = first), outline or hole.
#[derive(Debug, Clone)]
pub struct PlateContour {
    pub points: Vec<DVec2>,
    /// Nesting depth: even = outline, odd = hole.
    pub depth: usize,
}

impl PlateContour {
    pub fn is_hole(&self) -> bool {
        self.depth % 2 == 1
    }
    /// Ø of a hole: the larger side of its bounding box.
    fn size(&self) -> f64 {
        let (lo, hi) = bounds(&self.points);
        (hi - lo).max_element()
    }
}

impl PlateContour {
    /// Middle of its box.
    pub fn centre(&self) -> DVec2 {
        let (lo, hi) = bounds(&self.points);
        (lo + hi) * 0.5
    }
}

/// The one contour a plasma operation cuts (accepted 2026-12-13: one
/// operation per contour, each to switch off on its own): where it is and
/// in which plane.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PlasmaContour {
    /// Middle of the contour's box (world), in the plane it is cut in.
    pub at: DVec3,
    /// Normal of that plane: the plate's Z, a tube side's outward normal.
    pub normal: DVec3,
    /// A hole / opening (else an outline).
    pub hole: bool,
}

/// How far a planned contour may move and still be the same [mm].
const CONTOUR_MATCH_MM: f64 = 0.5;

/// A contour of the part to plan: its key, a name for the plan, and its
/// plane (origin, in-plane axes) with the outline there, to find the faces
/// that bound it.
#[derive(Debug, Clone)]
pub struct ContourItem {
    pub key: PlasmaContour,
    pub label: String,
    origin: DVec3,
    ux: DVec3,
    uy: DVec3,
    /// Half the thickness cut through (plate, tube wall) [mm].
    half_depth: f64,
    points: Vec<DVec2>,
}

impl ContourItem {
    fn new(c: &PlateContour, origin: DVec3, ux: DVec3, uy: DVec3, half_depth: f64, side: Option<f64>) -> Self {
        let m = c.centre();
        let (lo, hi) = bounds(&c.points);
        let (w, h) = (format!("{:.1}", hi.x - lo.x), format!("{:.1}", hi.y - lo.y));
        let mut label: String = if !c.is_hole() {
            t!("plasma.contour_outline", w = w, h = h).into()
        } else if is_round(&c.points) {
            t!("plasma.contour_hole", d = format!("{:.1}", c.size())).into()
        } else {
            t!("plasma.contour_opening", w = w, h = h).into()
        };
        if let Some(a) = side {
            label = t!("plasma.contour_side", what = label, a = format!("{a:.0}")).into();
        }
        Self {
            key: PlasmaContour { at: origin + ux * m.x + uy * m.y, normal: ux.cross(uy), hole: c.is_hole() },
            label,
            origin,
            ux,
            uy,
            half_depth,
            points: c.points.clone(),
        }
    }

    /// How far a face (world centre `c`, normal `n`) lies from this contour
    /// when it is one of its walls: across the cut plane, within the
    /// thickness; 0 inside a hole (a bore's centre lies on its axis).
    pub fn face_distance(&self, c: DVec3, n: DVec3) -> Option<f64> {
        let normal = self.key.normal;
        if n.normalize_or_zero().dot(normal).abs() > 0.5 {
            return None;
        }
        let d = c - self.origin;
        if d.dot(normal).abs() > self.half_depth + 1.0 {
            return None;
        }
        let q = DVec2::new(d.dot(self.ux), d.dot(self.uy));
        if self.key.hole && contains(&self.points, q) {
            return Some(0.0);
        }
        Some(dist_to(&self.points, q))
    }
}

/// `c` (local, plane of `origin`, `ux`, `uy`) is the contour `key` names.
fn is_contour(c: &PlateContour, key: &PlasmaContour, origin: DVec3, ux: DVec3, uy: DVec3) -> bool {
    let n = ux.cross(uy);
    if c.is_hole() != key.hole || n.dot(key.normal) < 0.99 {
        return false;
    }
    let m = c.centre();
    (origin + ux * m.x + uy * m.y - key.at).length() < CONTOUR_MATCH_MM
}

/// Contours in cutting order: deepest (holes) first, the next one nearest to
/// the last.
fn cutting_order(mut list: Vec<PlateContour>) -> Vec<PlateContour> {
    list.sort_by(|a, b| b.depth.cmp(&a.depth));
    let mut out = Vec::new();
    let mut here = DVec2::ZERO;
    while !list.is_empty() {
        let d = list[0].depth;
        let k = (0..list.len())
            .filter(|&i| list[i].depth == d)
            .min_by(|&a, &b| list[a].centre().distance(here).total_cmp(&list[b].centre().distance(here)))
            .unwrap();
        let c = list.remove(k);
        here = c.centre();
        out.push(c);
    }
    out
}

/// Every contour of the part in `brep` the plasma cuts, in cutting order:
/// a plate's holes and outlines, a tube's openings side by side.
pub fn contour_items(brep: &std::path::Path, tube: Option<&PlasmaTube>) -> Result<Vec<ContourItem>, String> {
    let mut out = Vec::new();
    match tube {
        Some(tube) => {
            let ax = tube.axis;
            let mut sides: Vec<(f64, TubeSide)> = tube.sides.iter().map(|t| (side_angle(&ax, t.normal), *t)).collect();
            sides.sort_by(|a, b| a.0.rem_euclid(360.0).total_cmp(&b.0.rem_euclid(360.0)));
            for (theta, side) in sides {
                let o = side.normal;
                let origin = ax.point + o * (side.outer - side.wall * 0.5);
                for c in cutting_order(side_openings(brep, &ax, &side)?) {
                    out.push(ContourItem::new(&c, origin, ax.dir, o.cross(ax.dir), side.wall * 0.5, Some(theta)));
                }
            }
        }
        None => {
            let (lo, hi) = crate::cad::occt_cyl::brep_certified_aabb(brep).ok_or_else(|| t!("plasma.no_brep").to_string())?;
            let zm = (lo.z + hi.z) * 0.5;
            for c in cutting_order(plate_contours(&section_polylines(brep, zm)?)) {
                out.push(ContourItem::new(&c, DVec3::new(0.0, 0.0, zm), DVec3::X, DVec3::Y, (hi.z - lo.z) * 0.5, None));
            }
        }
    }
    Ok(out)
}

/// Copies of the part in a grid: columns and rows, the pitch between them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NestGrid {
    pub cols: usize,
    pub rows: usize,
    pub pitch: DVec2,
}

impl NestGrid {
    /// `n` copies of a part `size` with `gap` between them, as compact as
    /// possible: the shortest longer side of the block (no long strips),
    /// then the smallest area.
    pub fn for_copies(n: usize, size: DVec2, gap: f64) -> Self {
        let n = n.max(1);
        let pitch = size + DVec2::splat(gap);
        let (cols, rows) = (1..=n)
            .map(|c| (c, n.div_ceil(c)))
            .min_by(|a, b| {
                let ext = |(c, r): (usize, usize)| DVec2::new(c as f64 * pitch.x - gap, r as f64 * pitch.y - gap);
                let (ea, eb) = (ext(*a), ext(*b));
                ea.max_element().total_cmp(&eb.max_element()).then((ea.x * ea.y).total_cmp(&(eb.x * eb.y)))
            })
            .unwrap();
        Self { cols, rows, pitch }
    }

    /// Offset of copy `i` (row by row from the original).
    pub fn offset(&self, i: usize) -> DVec2 {
        DVec2::new((i % self.cols) as f64 * self.pitch.x, (i / self.cols) as f64 * self.pitch.y)
    }
}

/// Where the copies of a part go: the grid from the part's outline corner
/// `lo`; `common` when they share their cuts (a kerf apart, rectangular
/// parts with common cuts asked for), else a web apart.
#[derive(Debug, Clone, Copy)]
pub struct NestLayout {
    pub grid: NestGrid,
    pub lo: DVec2,
    pub common: bool,
}

impl NestLayout {
    pub fn of(contours: &[PlateContour], s: &PlasmaSettings, kerf: f64) -> Self {
        let n = s.copies.max(1) as usize;
        let rect = if s.common_cut { rectangular_outline(contours) } else { None };
        let (lo, hi) = rect.unwrap_or_else(|| {
            contours.iter().filter(|c| !c.is_hole()).fold((DVec2::splat(f64::MAX), DVec2::splat(f64::MIN)), |(a, b), c| {
                let (l, h) = bounds(&c.points);
                (a.min(l), b.max(h))
            })
        });
        let gap = if rect.is_some() { kerf } else { s.web.max(kerf) };
        Self { grid: NestGrid::for_copies(n, hi - lo, gap), lo, common: rect.is_some() }
    }

    /// Offsets of the copies after the part itself.
    pub fn copy_offsets(&self, n: usize) -> Vec<DVec2> {
        (1..n).map(|i| self.grid.offset(i)).collect()
    }
}

/// Offsets of the copies of the part in `brep` (none for one part): the
/// same layout the cuts use.
pub fn copy_offsets(brep: &std::path::Path, s: &PlasmaSettings, kerf: f64) -> Vec<DVec2> {
    let n = s.copies.max(1) as usize;
    if n == 1 {
        return Vec::new();
    }
    let Some((lo, hi)) = crate::cad::occt_cyl::brep_certified_aabb(brep) else { return Vec::new() };
    let Ok(polys) = section_polylines(brep, (lo.z + hi.z) * 0.5) else { return Vec::new() };
    let contours = plate_contours(&polys);
    if contours.is_empty() {
        return Vec::new();
    }
    NestLayout::of(&contours, s, kerf).copy_offsets(n)
}

/// The part's outline is an axis-parallel rectangle (one outline, its area
/// the bounding box's): copies can share their edges.
fn rectangular_outline(contours: &[PlateContour]) -> Option<(DVec2, DVec2)> {
    let mut outlines = contours.iter().filter(|c| !c.is_hole());
    let o = outlines.next()?;
    if outlines.next().is_some() {
        return None;
    }
    let (lo, hi) = bounds(&o.points);
    let a = (hi - lo).x * (hi - lo).y;
    (a > 0.0 && (signed_area(&o.points).abs() - a).abs() <= a * 1e-3).then_some((lo, hi))
}

/// The cuts for `s.copies` copies of the part: without common cuts every
/// copy on its own, `s.web` apart; with them (rectangular parts) the copies
/// a kerf apart, the holes first, then the lines between the parts from
/// edge to edge (pierced in the scrap outside), the frame round the block
/// last.
pub fn nest_cuts(contours: &[PlateContour], s: &PlasmaSettings, m: &PlasmaMaterial) -> (Vec<PlasmaCut>, Vec<String>) {
    nest_cuts_of(contours, &|_| true, s, m)
}

/// [`nest_cuts`] of the contours `keep` takes (the layout of the copies
/// from all of them — the whole part).
pub fn nest_cuts_of(all_contours: &[PlateContour], keep: &dyn Fn(&PlateContour) -> bool, s: &PlasmaSettings, m: &PlasmaMaterial) -> (Vec<PlasmaCut>, Vec<String>) {
    let contours: Vec<PlateContour> = all_contours.iter().filter(|c| keep(c)).cloned().collect();
    let contours = contours.as_slice();
    let n = s.copies.max(1) as usize;
    if n == 1 {
        return plan_cuts(contours, s, m);
    }
    let mut notes = Vec::new();
    let layout = NestLayout::of(all_contours, s, m.kerf);
    if s.common_cut && !layout.common {
        notes.push(t!("plasma.common_needs_rect").to_string());
    }
    let shifted = |c: &PlateContour, d: DVec2| PlateContour { points: c.points.iter().map(|p| *p + d).collect(), depth: c.depth };
    let (lo, grid) = (layout.lo, layout.grid);
    if !layout.common {
        let all: Vec<PlateContour> = (0..n).flat_map(|i| contours.iter().map(move |c| shifted(c, grid.offset(i)))).collect();
        let (cuts, more) = plan_cuts(&all, s, m);
        notes.extend(more);
        return (cuts, notes);
    };
    let k = m.kerf;
    // Holes of every copy first.
    let holes: Vec<PlateContour> =
        (0..n).flat_map(|i| contours.iter().filter(|c| c.is_hole()).map(move |c| shifted(c, grid.offset(i)))).collect();
    let (mut cuts, more) = plan_cuts(&holes, s, m);
    notes.extend(more);
    // The outline (lines between the copies and the frame) only when it is cut.
    if !contours.iter().any(|c| !c.is_hole()) {
        return (cuts, notes);
    }
    let (cols, full, rest) = (grid.cols, n / grid.cols, n % grid.cols);
    let rows = grid.rows;
    let p = grid.pitch;
    let lead = s.lead_in.max(k);
    let line = |a: DVec2, b: DVec2| {
        let dir = (b - a).normalize_or_zero();
        let pierce = a - dir * lead;
        PlasmaCut { pierce, cut: vec![pierce, a, b], overcut: Vec::new(), feed: m.feed, hole: false, small_hole: false }
    };
    // Lines between the columns (from below), then between the rows (from the left).
    for c in 1..cols {
        let x = lo.x + c as f64 * p.x - k * 0.5;
        let rows_c = full + usize::from(c < rest);
        cuts.push(line(DVec2::new(x, lo.y - k * 0.5), DVec2::new(x, lo.y + rows_c as f64 * p.y - k * 0.5)));
    }
    for r in 1..rows {
        let y = lo.y + r as f64 * p.y - k * 0.5;
        let cols_r = if r < full { cols } else { rest };
        cuts.push(line(DVec2::new(lo.x - k * 0.5, y), DVec2::new(lo.x + cols_r as f64 * p.x - k * 0.5, y)));
    }
    // The frame: the outline of the block (a step where the last row is short).
    let (w, hf) = (cols as f64 * p.x - k, full as f64 * p.y - k);
    let mut frame = vec![lo, DVec2::new(lo.x + w, lo.y), DVec2::new(lo.x + w, lo.y + hf)];
    if rest > 0 {
        let (wm, h) = (rest as f64 * p.x - k, rows as f64 * p.y - k);
        frame.extend([DVec2::new(lo.x + wm, lo.y + hf), DVec2::new(lo.x + wm, lo.y + h), DVec2::new(lo.x, lo.y + h)]);
    } else {
        frame.push(DVec2::new(lo.x, lo.y + hf));
    }
    frame.push(lo);
    match plan_one(&PlateContour { points: frame, depth: 0 }, s, m, k * 0.5) {
        Ok(c) => cuts.push(c),
        Err(e) => notes.push(e),
    }
    (cuts, notes)
}

/// One cut: pierce, then the torch on along `cut`, then off along `overcut`.
#[derive(Debug, Clone)]
pub struct PlasmaCut {
    pub pierce: DVec2,
    /// From the pierce point: lead-in, contour, lead-out.
    pub cut: Vec<DVec2>,
    /// Torch off, still moving (over cut of small holes).
    pub overcut: Vec<DVec2>,
    /// Feed [mm/min].
    pub feed: f64,
    #[cfg_attr(not(test), allow(dead_code))]
    pub hole: bool,
    /// A small hole (slower, THC off).
    #[cfg_attr(not(test), allow(dead_code))]
    pub small_hole: bool,
}

/// The contours of a plate from the polylines of its section at half
/// thickness: chained into closed loops, nesting depth from containment.
pub fn plate_contours(polylines: &[Vec<DVec2>]) -> Vec<PlateContour> {
    let loops = chain_loops(polylines, 0.05);
    let n = loops.len();
    let areas: Vec<f64> = loops.iter().map(|l| signed_area(l).abs()).collect();
    let depth: Vec<usize> = (0..n)
        .map(|i| {
            let p = loops[i][0];
            (0..n).filter(|&j| j != i && areas[j] > areas[i] && contains(&loops[j], p)).count()
        })
        .collect();
    loops.into_iter().zip(depth).map(|(points, depth)| PlateContour { points, depth }).collect()
}

/// Polylines chained end to end into closed loops (ends within `tol`).
fn chain_loops(polylines: &[Vec<DVec2>], tol: f64) -> Vec<Vec<DVec2>> {
    let mut open: Vec<Vec<DVec2>> = Vec::new();
    let mut loops = Vec::new();
    for p in polylines.iter().filter(|p| p.len() >= 2) {
        if p.len() >= 4 && p[0].distance(*p.last().unwrap()) <= tol {
            let mut l = p.clone();
            *l.last_mut().unwrap() = l[0];
            loops.push(l);
        } else {
            open.push(p.clone());
        }
    }
    while let Some(mut chain) = open.pop() {
        loop {
            if chain.len() >= 4 && chain[0].distance(*chain.last().unwrap()) <= tol {
                *chain.last_mut().unwrap() = chain[0];
                loops.push(chain);
                break;
            }
            let tip = *chain.last().unwrap();
            let Some((k, rev)) = open.iter().enumerate().find_map(|(k, q)| {
                if q[0].distance(tip) <= tol {
                    Some((k, false))
                } else if q.last().unwrap().distance(tip) <= tol {
                    Some((k, true))
                } else {
                    None
                }
            }) else {
                break; // open chain: no contour
            };
            let mut q = open.swap_remove(k);
            if rev {
                q.reverse();
            }
            chain.extend(q.into_iter().skip(1));
        }
    }
    loops
}

/// The cuts for the contours: kerf, direction, leads, small holes, order.
/// Returns the cuts and notes (contours that could not be cut).
pub fn plan_cuts(contours: &[PlateContour], s: &PlasmaSettings, m: &PlasmaMaterial) -> (Vec<PlasmaCut>, Vec<String>) {
    let mut notes = Vec::new();
    let half = m.kerf * 0.5;
    let mut order: Vec<&PlateContour> = contours.iter().collect();
    // Deepest first; within a depth, larger depth before … then by position.
    order.sort_by(|a, b| b.depth.cmp(&a.depth));
    let mut cuts = Vec::new();
    let mut here = DVec2::ZERO;
    let mut i = 0;
    while i < order.len() {
        let d = order[i].depth;
        let mut group: Vec<&PlateContour> = order[i..].iter().take_while(|c| c.depth == d).copied().collect();
        i += group.len();
        // Nearest next contour from the last pierce.
        while !group.is_empty() {
            let k = (0..group.len())
                .min_by(|&a, &b| dist_to(&group[a].points, here).total_cmp(&dist_to(&group[b].points, here)))
                .unwrap();
            let c = group.swap_remove(k);
            match plan_one(c, s, m, half) {
                Ok(cut) => {
                    here = cut.pierce;
                    cuts.push(cut);
                }
                Err(e) => notes.push(e),
            }
        }
    }
    (cuts, notes)
}

fn plan_one(c: &PlateContour, s: &PlasmaSettings, m: &PlasmaMaterial, half: f64) -> Result<PlasmaCut, String> {
    let hole = c.is_hole();
    let size = c.size();
    // CCW ring: outlines grow by half the kerf, holes shrink.
    let mut ring: Vec<(f64, f64)> = c.points[..c.points.len() - 1].iter().map(|p| (p.x, p.y)).collect();
    if signed_area_xy(&ring) < 0.0 {
        ring.reverse();
    }
    let delta = if hole { -half } else { half };
    let rings = crate::cam::toolpath_gen::adaptive::offset(&[ring], delta, true);
    let Some(mut path) = rings
        .into_iter()
        .max_by(|a, b| signed_area_xy(a).abs().total_cmp(&signed_area_xy(b).abs()))
        .filter(|r| r.len() >= 3)
        .map(|r| r.into_iter().map(|(x, y)| DVec2::new(x, y)).collect::<Vec<_>>())
    else {
        return Err(t!("plasma.hole_too_small", d = format!("{size:.2}"), kerf = format!("{:.2}", m.kerf)).into());
    };
    // Outlines clockwise, holes counter-clockwise: scrap on the left.
    let ccw = signed_area(&path) > 0.0;
    if hole != ccw {
        path.reverse();
    }
    // Start: middle of the longest segment (lead-in on a straight piece).
    let n = path.len();
    let k = (0..n).max_by(|&a, &b| path[a].distance(path[(a + 1) % n]).total_cmp(&path[b].distance(path[(b + 1) % n]))).unwrap();
    let start = (path[k] + path[(k + 1) % n]) * 0.5;
    let mut contour = vec![start];
    contour.extend((1..=n).map(|j| path[(k + j) % n]));
    contour.push(start);
    contour.dedup_by(|a, b| a.distance(*b) < 1e-9);

    let tangent = (contour[1] - start).normalize_or_zero();
    let small = hole && size <= s.hole_diameter + 1e-9 && is_round(&c.points);
    // Lead-in radius: in a hole the pierce point must stay well inside it.
    let poly = &contour;
    let mut r = s.lead_in.max(0.0);
    if hole {
        r = r.min(size * 0.25);
        while r > 0.2 && !lead_in_fits(poly, start, tangent, r, m.kerf) {
            r *= 0.7;
        }
        if r <= 0.2 {
            r = 0.0;
        }
    }
    let lead_in = if r > 0.0 {
        quarter_arc_in(start, tangent, r)
    } else if hole && is_round(&c.points) {
        // A small round hole: pierced in its middle, a half circle onto the
        // contour (it meets it along the cut).
        let mid = c.points[..c.points.len() - 1].iter().copied().sum::<DVec2>() / (c.points.len() - 1) as f64;
        let arc = half_circle_in(mid, start, tangent);
        if contains(poly, arc[0]) && dist_to(poly, arc[0]) >= m.kerf && arc[..arc.len() - 1].iter().all(|q| contains(poly, *q)) {
            arc
        } else {
            vec![start]
        }
    } else {
        vec![start]
    };
    let pierce = lead_in[0];
    let mut cut: Vec<DVec2> = lead_in;
    cut.extend(contour.iter().skip(1));
    let mut overcut = Vec::new();
    if small {
        overcut = along(&contour, s.overcut.max(0.0).min(perimeter(&contour) * 0.5));
    } else if s.lead_out > 0.0 {
        let end_t = (start - contour[contour.len() - 2]).normalize_or_zero();
        let mut r = if hole { s.lead_out.min(size * 0.25) } else { s.lead_out };
        // In a hole the lead-out stays in it (into the scrap), else none.
        if hole {
            while r > 0.2 && !quarter_arc_out(start, end_t, r).iter().skip(1).all(|p| contains(poly, *p)) {
                r *= 0.7;
            }
            if r <= 0.2 {
                r = 0.0;
            }
        }
        if r > 0.0 {
            cut.extend(quarter_arc_out(start, end_t, r).into_iter().skip(1));
        }
    }
    let feed = if small { m.feed * s.hole_speed_pct.clamp(10.0, 100.0) / 100.0 } else { m.feed };
    Ok(PlasmaCut { pierce, cut, overcut, feed, hole, small_hole: small })
}

/// A round hole: every point within 3 % of the mean distance from the centre.
fn is_round(p: &[DVec2]) -> bool {
    let c = p.iter().copied().sum::<DVec2>() / p.len() as f64;
    let r: Vec<f64> = p.iter().map(|q| q.distance(c)).collect();
    let mean = r.iter().sum::<f64>() / r.len() as f64;
    p.len() >= 8 && r.iter().all(|x| (x - mean).abs() <= 0.03 * mean)
}

/// The pierce point of a lead-in arc lies inside the hole, kerf clear of its edge.
fn lead_in_fits(poly: &[DVec2], start: DVec2, t: DVec2, r: f64, kerf: f64) -> bool {
    let arc = quarter_arc_in(start, t, r);
    let p = arc[0];
    // The whole arc in the hole (not only its pierce point).
    contains(poly, p) && dist_to(poly, p) >= kerf && arc[..arc.len() - 1].iter().all(|q| contains(poly, *q))
}

/// Quarter arc of radius `r` on the left of the travel, ending at `start`
/// heading along `t` (lead-in from the scrap side).
fn quarter_arc_in(start: DVec2, t: DVec2, r: f64) -> Vec<DVec2> {
    let left = t.perp();
    let c = start + left * r;
    // A left turn about `c` (counter-clockwise): a quarter back from `start`
    // is `c − t·r`, behind the start on the scrap side.
    let v0 = start - c;
    (0..=8)
        .map(|i| {
            let a = FRAC_PI_2 * (1.0 - i as f64 / 8.0);
            c + DVec2::from_angle(-a).rotate(v0)
        })
        .collect()
}

/// Half circle from `from` to `start` (its diameter), arriving at `start`
/// heading along `t`.
fn half_circle_in(from: DVec2, start: DVec2, t: DVec2) -> Vec<DVec2> {
    let c = (from + start) * 0.5;
    let v0 = from - c;
    // Turning which way it arrives along `t`.
    let sign = if (start - c).perp().dot(t) >= 0.0 { 1.0 } else { -1.0 };
    (0..=12).map(|i| c + DVec2::from_angle(sign * std::f64::consts::PI * i as f64 / 12.0).rotate(v0)).collect()
}

/// Quarter arc leaving `start` along `t`, turning to the left (into the scrap).
fn quarter_arc_out(start: DVec2, t: DVec2, r: f64) -> Vec<DVec2> {
    let left = t.perp();
    let c = start + left * r;
    let v0 = start - c;
    (0..=8).map(|i| c + DVec2::from_angle(FRAC_PI_2 * i as f64 / 8.0).rotate(v0)).collect()
}

/// The first `len` of the closed path from its start.
fn along(path: &[DVec2], len: f64) -> Vec<DVec2> {
    let mut out = vec![path[0]];
    let mut left = len;
    for w in path.windows(2) {
        let d = w[0].distance(w[1]);
        if d >= left {
            out.push(w[0] + (w[1] - w[0]) * (left / d.max(1e-12)));
            break;
        }
        out.push(w[1]);
        left -= d;
    }
    out
}

fn perimeter(p: &[DVec2]) -> f64 {
    p.windows(2).map(|w| w[0].distance(w[1])).sum()
}

fn bounds(p: &[DVec2]) -> (DVec2, DVec2) {
    p.iter().fold((DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)), |(lo, hi), q| (lo.min(*q), hi.max(*q)))
}

fn signed_area(p: &[DVec2]) -> f64 {
    let n = p.len();
    (0..n).map(|i| p[i].perp_dot(p[(i + 1) % n])).sum::<f64>() * 0.5
}

fn signed_area_xy(p: &[(f64, f64)]) -> f64 {
    let n = p.len();
    (0..n).map(|i| p[i].0 * p[(i + 1) % n].1 - p[(i + 1) % n].0 * p[i].1).sum::<f64>() * 0.5
}

fn contains(poly: &[DVec2], p: DVec2) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            inside = !inside;
        }
    }
    inside
}

fn dist_to(poly: &[DVec2], p: DVec2) -> f64 {
    poly.windows(2)
        .map(|w| {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.length_squared().max(1e-18)).clamp(0.0, 1.0);
            p.distance(w[0] + d * t)
        })
        .fold(f64::INFINITY, f64::min)
}

/// Heights of the path in the part frame.
#[derive(Debug, Clone, Copy)]
pub struct PlasmaHeights {
    /// Plate top [mm].
    #[allow(dead_code)]
    pub top: f64,
    /// The torch "tip" while cutting: below the plate underside, so the
    /// simulation cuts through.
    pub cut_z: f64,
    /// Travel height.
    pub clearance: f64,
}

/// The cuts as a toolpath: the torch a flat tool of kerf Ø through the plate.
/// Roles: `Plunge` = pierce (torch on at its end), `Cut` = torch on,
/// `Link` = over cut with the torch off, `Retract` = up (torch off).
pub fn cuts_toolpath(id: crate::scene::object_id::ToolpathId, name: &str, cuts: &[PlasmaCut], h: PlasmaHeights) -> Toolpath {
    Toolpath::new(id, name, cuts_points(cuts, h, |p, z| DVec3::new(p.x, p.y, z)))
}

/// The path points of `cuts`: `at(point, height)` places a plane point at
/// a height of `h` (a plate: XY and Z; a tube side: its own frame).
fn cuts_points(cuts: &[PlasmaCut], h: PlasmaHeights, at: impl Fn(DVec2, f64) -> DVec3) -> Vec<ToolpathPoint> {
    let mut pts = Vec::new();
    for c in cuts {
        pts.push(ToolpathPoint::xyz(at(c.pierce, h.clearance), MotionType::Rapid).with_role(MoveRole::RapidTraverse));
        pts.push(ToolpathPoint::xyz(at(c.pierce, h.cut_z), MotionType::Feed).with_role(MoveRole::Plunge).with_rates(Some(c.feed), None));
        for p in c.cut.iter().skip(1) {
            pts.push(ToolpathPoint::xyz(at(*p, h.cut_z), MotionType::Feed).with_role(MoveRole::Cut).with_rates(Some(c.feed), None));
        }
        for p in c.overcut.iter().skip(1) {
            pts.push(ToolpathPoint::xyz(at(*p, h.cut_z), MotionType::Feed).with_role(MoveRole::Link).with_rates(Some(c.feed), None));
        }
        let last = c.overcut.last().or(c.cut.last()).copied().unwrap_or(c.pierce);
        pts.push(ToolpathPoint::xyz(at(last, h.clearance), MotionType::Rapid).with_role(MoveRole::Retract));
    }
    pts
}

/// The program for QtPlasmaC from plasma toolpaths (world points, written
/// in the program frame by `to_program`): no Z, torch on at each pierce,
/// small holes with reduced velocity and THC off, the material as a magic
/// comment.
/// A tube path turns the rotary axis between its sides: `rotary` names the
/// axis letter and whether the control turns against the right-hand rule
/// (the program angle negated); the points are written where they are on
/// the machine ([`machine_position`]).
pub fn qtplasmac_program(
    paths: &[&Toolpath],
    m: &PlasmaMaterial,
    to_program: impl Fn(DVec3) -> DVec3,
    title: &str,
    rotary: Option<(&str, bool)>,
) -> String {
    let mut o = String::new();
    let f = |v: f64| format!("{v:.3}");
    let xy = |p: DVec3| {
        let q = to_program(p);
        format!("X{} Y{}", f(q.x), f(q.y))
    };
    o += &format!("({})\n", sanitize(title));
    o += &format!("(cam-develop Plasma · QtPlasmaC · {})\n", sanitize(&m.name));
    o += &format!(
        "(o=0, nu=1000000, na={}, ph={}, pd={}, ch={}, fr={}, kw={}{})\n",
        sanitize(&m.name).replace(',', " "),
        f(m.pierce_height),
        f(m.pierce_delay),
        f(m.cut_height),
        f(m.feed),
        f(m.kerf),
        if m.amps > 0.0 { format!(", ca={}", f(m.amps)) } else { String::new() }
    );
    // A tube: QtPlasmaC turns it at its Safe Height (the program has no Z),
    // which must clear the edges swinging round the axis.
    if let Some(need) = paths
        .iter()
        .filter_map(|tp| {
            let ax = tp.rotary?;
            let dist = |p: &ToolpathPoint| {
                let d = p.position - ax.point;
                (d - ax.dir * d.dot(ax.dir)).length()
            };
            let top = tp.points.iter().filter(|p| p.role == MoveRole::Cut).map(dist).reduce(f64::min)?;
            let high = tp.points.iter().map(dist).reduce(f64::max)?;
            Some(high - top)
        })
        .reduce(f64::max)
    {
        let axis = rotary.map_or("A".to_string(), |(letter, _)| letter.to_string());
        o += &format!("({})\n", sanitize(&t!("plasma.nc_tube_safe_height", h = f(need.ceil()), axis = axis)));
    }
    o += "G21 G40 G49 G64 P0.1 G80 G90 G92.1 G94 G97\n";
    o += "M68 E3 Q0\n";
    o += "F#<_hal[plasmac.cut-feed-rate]>\n";
    let mut torch = false;
    let mut slow = false;
    let all: Vec<(ToolpathPoint, Option<f64>)> = paths
        .iter()
        .flat_map(|tp| tp.points.iter().map(move |p| (ToolpathPoint { position: machine_position(tp, p), ..p.clone() }, p.rotary_deg)))
        .collect();
    // A turn of a tube path (torch standing still, the axis in steps): only
    // its end — one G0 of the rotary axis.
    let pts: Vec<(ToolpathPoint, Option<f64>)> = all
        .iter()
        .enumerate()
        .filter(|(i, (p, _))| {
            let still = |q: &ToolpathPoint| q.role == MoveRole::RapidTraverse && q.position.distance(p.position) < 1e-6;
            !(still(p) && all.get(i + 1).is_some_and(|(n, _)| still(n)))
        })
        .map(|(_, x)| x.clone())
        .collect();
    let mut a_now: Option<f64> = None;
    for (i, (p, a)) in pts.iter().enumerate() {
        // A side of a tube: turned up before the travel to its first cut
        // (the torch is off there).
        if let (Some(a), Some((letter, reversed))) = (*a, rotary) {
            if a_now.is_none_or(|n| (n - a).abs() > 1e-9) && !torch {
                let w = if reversed { -a } else { a } + 0.0;
                o += &format!("G0 {letter}{}\n", f(w));
                a_now = Some(a);
            }
        }
        match p.role {
            MoveRole::Plunge => {
                // Pierce here: velocity of the cut that follows.
                let pct = p.feed_rate.map(|fr| (fr / m.feed * 100.0).round()).unwrap_or(100.0);
                let want_slow = pct < 99.5;
                if want_slow && !slow {
                    o += &format!("M67 E3 Q{pct:.0}\nM62 P2\n");
                    slow = true;
                } else if !want_slow && slow {
                    o += "M67 E3 Q0\nM63 P2\n";
                    slow = false;
                }
                o += "M3 $0 S1\n";
                torch = true;
            }
            MoveRole::Cut => o += &format!("G1 {}\n", xy(p.position)),
            MoveRole::Link => {
                if torch {
                    o += "M5 $0\n";
                    torch = false;
                }
                o += &format!("G1 {}\n", xy(p.position));
            }
            MoveRole::Retract => {
                if torch {
                    o += "M5 $0\n";
                    torch = false;
                }
            }
            _ if p.motion == MotionType::Rapid => {
                let same = i > 0 && pts[i - 1].0.position.truncate().distance(p.position.truncate()) < 1e-9;
                if !same {
                    o += &format!("G0 {}\n", xy(p.position));
                }
            }
            _ => o += &format!("G1 {}\n", xy(p.position)),
        }
    }
    if torch {
        o += "M5 $0\n";
    }
    if slow {
        o += "M63 P2\n";
    }
    o += "M68 E3 Q0\nM5 $-1\nM2\n";
    o
}

fn sanitize(s: &str) -> String {
    s.chars().map(|c| if c == '(' || c == ')' || c.is_control() { ' ' } else { c }).collect()
}

/// Below the plate underside the torch "tip" runs in the path [mm]: the
/// simulation cuts through.
pub const THROUGH_MM: f64 = 0.2;

/// The plasma path of an operation: the plate from its B-Rep, the kerf the
/// torch's Ø, the rest from the machine's plasma settings.
pub fn job_toolpath(job: &crate::cam::toolpath_job::ToolpathJobSpec, id: crate::scene::object_id::ToolpathId) -> Result<Toolpath, String> {
    let s = job.plasma.clone().unwrap_or_default();
    let mut m = s.material().cloned().unwrap_or_else(PlasmaMaterial::example);
    if job.tool.diameter > 0.0 {
        m.kerf = job.tool.diameter;
    }
    if job.feed_rate > 0.0 {
        m.feed = job.feed_rate;
    }
    let brep = job.brep_path.as_ref().ok_or_else(|| t!("plasma.no_brep").to_string())?;
    if let Some(tube) = s.tube.clone() {
        return tube_toolpath(job, id, brep, &s, &m, &tube);
    }
    let (lo, hi) = crate::cad::occt_cyl::brep_certified_aabb(brep).ok_or_else(|| t!("plasma.no_brep").to_string())?;
    let zm = (lo.z + hi.z) * 0.5;
    let polys = section_polylines(brep, zm)?;
    let contours = plate_contours(&polys);
    if contours.is_empty() {
        return Err(t!("plasma.no_contour").into());
    }
    // One operation, one contour (the copies laid out by the whole part).
    let keep = |c: &PlateContour| s.contour.is_none_or(|key| is_contour(c, &key, DVec3::new(0.0, 0.0, zm), DVec3::X, DVec3::Y));
    if !contours.iter().any(keep) {
        return Err(t!("plasma.contour_missing").into());
    }
    let (cuts, notes) = nest_cuts_of(&contours, &keep, &s, &m);
    if cuts.is_empty() {
        return Err(notes.first().cloned().unwrap_or_else(|| t!("plasma.no_contour").into()));
    }
    let top = job.stock_aabb.map(|b| b.max.z).unwrap_or(hi.z).max(hi.z);
    let h = PlasmaHeights { top, cut_z: lo.z - THROUGH_MM, clearance: top + job.clearance.max(1.0) };
    let mut tp = cuts_toolpath(id, &format!("{} · {}", t!("operations.kind.plasma"), m.name), &cuts, h);
    tp.notes = notes;
    let thick = hi.z - lo.z;
    if (thick - m.thickness).abs() > 0.3 {
        tp.notes.push(t!("plasma.thickness_differs", part = format!("{thick:.2}"), mat = format!("{:.2}", m.thickness), name = m.name.clone()).into());
    }
    Ok(tp)
}

/// Indexed tube cutting: per flat side, the openings of its wall (the
/// B-Rep cut in the middle of the wall) planned like holes in a plate, in
/// the side's own frame (x along the axis, y = normal × x, seen from
/// outside); the points in the part frame at A = 0, each with the angle
/// that turns its side up. Sides one after the other, from A = 0 on.
fn tube_toolpath(
    job: &crate::cam::toolpath_job::ToolpathJobSpec,
    id: crate::scene::object_id::ToolpathId,
    brep: &std::path::Path,
    s: &PlasmaSettings,
    m: &PlasmaMaterial,
    tube: &PlasmaTube,
) -> Result<Toolpath, String> {
    let ax = tube.axis;
    let mut sides: Vec<(f64, TubeSide)> = tube.sides.iter().map(|t| (side_angle(&ax, t.normal), *t)).collect();
    sides.sort_by(|a, b| a.0.rem_euclid(360.0).total_cmp(&b.0.rem_euclid(360.0)));
    // The tube's edges swing round the axis while it turns: the torch turns
    // it from above that circle.
    let turn = tube_swing_radius(brep, &ax).unwrap_or_else(|| tube.sides.iter().map(|t| t.outer).fold(0.0, f64::max) * std::f64::consts::SQRT_2)
        + job.clearance.max(1.0);
    let lift = |p: &ToolpathPoint, o: DVec3| {
        let q = p.position + o * (turn - (p.position - ax.point).dot(o));
        ToolpathPoint::xyz(q, MotionType::Rapid).with_role(MoveRole::RapidTraverse).with_rotary(p.rotary_deg)
    };
    let mut pts: Vec<ToolpathPoint> = Vec::new();
    let mut notes = Vec::new();
    let mut walls = Vec::new();
    let mut prev_o: Option<DVec3> = None;
    for (theta, side) in sides {
        let o = side.normal;
        let y = o.cross(ax.dir);
        let mut holes = side_openings(brep, &ax, &side)?;
        if let Some(key) = s.contour {
            let origin = ax.point + o * (side.outer - side.wall * 0.5);
            holes.retain(|c| is_contour(c, &key, origin, ax.dir, y));
        }
        if holes.is_empty() {
            continue;
        }
        let (cuts, more) = plan_cuts(&holes, s, m);
        notes.extend(more);
        let h = PlasmaHeights { top: side.outer, cut_z: side.outer - side.wall - THROUGH_MM, clearance: side.outer + job.clearance.max(1.0) };
        let at = |p: DVec2, z: f64| ax.point + ax.dir * p.x + y * p.y + o * z;
        let side_pts: Vec<ToolpathPoint> = cuts_points(&cuts, h, at).into_iter().map(|p| p.with_rotary(Some(theta))).collect();
        // Up out of the swing before turning; turned with the torch standing
        // still on the machine (in steps, so that the path between them
        // keeps it there); over to the side and down.
        if let (Some(last), Some(po)) = (pts.last().cloned(), prev_o) {
            let up = lift(&last, po);
            let from = up.rotary_deg.unwrap_or(0.0);
            let on_machine = ax.point + glam::DQuat::from_axis_angle(ax.dir, from.to_radians()) * (up.position - ax.point);
            pts.push(up);
            let n = ((theta - from).abs() / TURN_STEP_DEG).ceil().max(1.0) as usize;
            for k in 1..=n {
                let a = from + (theta - from) * k as f64 / n as f64;
                let q = ax.point + glam::DQuat::from_axis_angle(ax.dir, -a.to_radians()) * (on_machine - ax.point);
                pts.push(ToolpathPoint::xyz(q, MotionType::Rapid).with_role(MoveRole::RapidTraverse).with_rotary(Some(a)));
            }
        }
        if let Some(first) = side_pts.first() {
            pts.push(lift(first, o));
        }
        pts.extend(side_pts);
        prev_o = Some(o);
        walls.push(side.wall);
    }
    if pts.is_empty() {
        if s.contour.is_some() && notes.is_empty() {
            return Err(t!("plasma.contour_missing").into());
        }
        return Err(notes.first().cloned().unwrap_or_else(|| t!("plasma.tube_no_openings").into()));
    }
    if let (Some(last), Some(po)) = (pts.last().cloned(), prev_o) {
        pts.push(lift(&last, po));
    }
    // QtPlasmaC drops Z from the program: it rapids at its Safe Height above
    // the side's top, which must clear the swing.
    let lowest_top = tube.sides.iter().map(|t| t.outer).fold(f64::INFINITY, f64::min);
    notes.push(t!("plasma.tube_safe_height", h = format!("{:.1}", turn - lowest_top), r = format!("{:.1}", turn - job.clearance.max(1.0))).into());
    let mut tp = Toolpath::new(id, &format!("{} · {} · {}", t!("operations.kind.plasma"), t!("plasma.tube"), m.name), pts);
    tp.rotary = Some(ax);
    if let Some(c) = tube_jaw_conflict(brep, tube, s, m)? {
        notes.insert(0, tube_jaw_note(&c, tube.clamp_len));
    }
    tp.notes = notes;
    if let Some(w) = walls.iter().copied().find(|w| (w - m.thickness).abs() > 0.3) {
        tp.notes.push(t!("plasma.thickness_differs", part = format!("{w:.2}"), mat = format!("{:.2}", m.thickness), name = m.name.clone()).into());
    }
    Ok(tp)
}

/// Step of the rotary axis in a tube path's turn between two sides [deg].
const TURN_STEP_DEG: f64 = 5.0;

/// How far the part in `brep` reaches out from the rotary axis [mm]: the
/// corners of its box, measured across the axis.
fn tube_swing_radius(brep: &std::path::Path, ax: &crate::cam::wrap::WrapAxis) -> Option<f64> {
    let (lo, hi) = crate::cad::occt_cyl::brep_certified_aabb(brep)?;
    let mut r: f64 = 0.0;
    for i in 0..8 {
        let c = DVec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z });
        let d = c - ax.point;
        r = r.max((d - ax.dir * d.dot(ax.dir)).length());
    }
    Some(r)
}

/// The openings in the wall of `side` (local 2D: x along the axis from
/// `ax.point`, y = normal × axis): the holes of a section through the middle
/// of the wall.
fn side_openings(brep: &std::path::Path, ax: &crate::cam::wrap::WrapAxis, side: &TubeSide) -> Result<Vec<PlateContour>, String> {
    let o = side.normal;
    let y = o.cross(ax.dir);
    let mid = ax.point + o * (side.outer - side.wall * 0.5);
    let polys = crate::cad::occt_cyl::brep_plane_section(brep, mid, o, 0.01).map_err(|e| format!("{e:?}"))?;
    let local: Vec<Vec<DVec2>> = polys
        .into_iter()
        .map(|p| p.points.iter().map(|q| DVec2::new((*q - ax.point).dot(ax.dir), (*q - ax.point).dot(y))).collect())
        .collect();
    Ok(plate_contours(&local).into_iter().filter(|c| c.is_hole()).collect())
}

/// Openings of a clamped tube so close to the jaws that the torch, cutting
/// them, reaches into the jaws' envelope; `None` when every opening is
/// clear (or no chuck is known). The torch needs half the kerf plus its
/// widest radius between the nozzle and the top of the jaws.
pub fn tube_jaw_conflict(
    brep: &std::path::Path,
    tube: &PlasmaTube,
    s: &PlasmaSettings,
    m: &PlasmaMaterial,
) -> Result<Option<TubeJawConflict>, String> {
    if tube.jaw_r <= 0.0 {
        return Ok(None);
    }
    let mut worst: Option<TubeJawConflict> = None;
    for side in &tube.sides {
        let mut holes = side_openings(brep, &tube.axis, side)?;
        if let Some(key) = s.contour {
            let origin = tube.axis.point + side.normal * (side.outer - side.wall * 0.5);
            holes.retain(|c| is_contour(c, &key, origin, tube.axis.dir, side.normal.cross(tube.axis.dir)));
        }
        let Some(reach) = holes.iter().flat_map(|h| h.points.iter().map(|p| p.x)).reduce(f64::min) else { continue };
        let reach = reach - 0.5 * m.kerf;
        // The nozzle above the axis: the arc ends THROUGH_MM below the wall.
        let nozzle = side.outer - side.wall - THROUGH_MM + s.arc_length();
        let above = (tube.jaw_r - nozzle).max(0.0);
        let needed = s.torch_radius_between(0.0, above) + crate::cam::tool::ToolMount::RADIAL_ALLOWANCE_MM;
        if reach >= needed {
            continue;
        }
        let c = TubeJawConflict { reach, needed, max_clamp: tube.clamp_len - (needed - reach) };
        if worst.is_none_or(|w| c.max_clamp < w.max_clamp) {
            worst = Some(c);
        }
    }
    Ok(worst)
}

/// The warning for [`tube_jaw_conflict`], with the clamping length to use.
pub fn tube_jaw_note(c: &TubeJawConflict, clamp_len: f64) -> String {
    let (reach, needed, now) = (format!("{:.1}", c.reach), format!("{:.1}", c.needed), format!("{clamp_len:.1}"));
    if c.max_clamp >= MIN_TUBE_CLAMP_MM {
        t!("plasma.tube_jaws", reach = reach, needed = needed, now = now, max = format!("{:.1}", c.max_clamp.floor().max(MIN_TUBE_CLAMP_MM))).into()
    } else {
        t!("plasma.tube_jaws_none", reach = reach, needed = needed, now = now).into()
    }
}

/// The section polylines of a B-Rep at height `z` (XY).
pub fn section_polylines(brep: &std::path::Path, z: f64) -> Result<Vec<Vec<DVec2>>, String> {
    let polys = crate::cad::occt_cyl::brep_plane_section(brep, DVec3::new(0.0, 0.0, z), DVec3::Z, 0.01)
        .map_err(|e| format!("{e:?}"))?;
    Ok(polys.into_iter().map(|p| p.points.iter().map(|q| q.truncate()).collect()).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<DVec2> {
        vec![DVec2::new(x0, y0), DVec2::new(x1, y0), DVec2::new(x1, y1), DVec2::new(x0, y1), DVec2::new(x0, y0)]
    }
    fn circle(c: DVec2, r: f64) -> Vec<DVec2> {
        (0..=72).map(|i| c + r * DVec2::from_angle(i as f64 * 5f64.to_radians())).collect()
    }
    fn plate() -> Vec<PlateContour> {
        // Outline split into two polylines (as a section delivers edges).
        let o = rect(0.0, 0.0, 120.0, 80.0);
        let polys = vec![o[..3].to_vec(), o[2..].to_vec(), circle(DVec2::new(30.0, 40.0), 5.0), rect(70.0, 25.0, 100.0, 55.0)];
        plate_contours(&polys)
    }

    fn cut_length(cuts: &[PlasmaCut]) -> f64 {
        cuts.iter().map(|c| c.cut.windows(2).map(|w| w[0].distance(w[1])).sum::<f64>()).sum()
    }

    /// Leads stay in the hole; a slot hardly wider than the kerf is cut
    /// without them (reported 2026-12-13: a 1.1 mm slant slot, the lead-out
    /// burnt into the tube beside it).
    #[test]
    fn leads_stay_in_the_hole_a_narrow_slot_is_cut_without_them() {
        let s = PlasmaSettings::default();
        let m = PlasmaMaterial::example();
        let slot = |w: f64| {
            // 20 mm long, slanted 45°, `w` wide.
            let (u, v) = (DVec2::new(1.0, 1.0).normalize(), DVec2::new(-1.0, 1.0).normalize());
            let c = DVec2::new(50.0, 40.0);
            let p = [c - u * 10.0 - v * 0.5 * w, c + u * 10.0 - v * 0.5 * w, c + u * 10.0 + v * 0.5 * w, c - u * 10.0 + v * 0.5 * w];
            let mut ring = p.to_vec();
            ring.push(p[0]);
            plate_contours(&[rect(0.0, 0.0, 120.0, 80.0), ring.clone()]).into_iter().find(|c| c.is_hole()).map(|c| (c, ring)).unwrap()
        };
        for w in [1.1, 3.0] {
            let (hole, ring) = slot(w);
            let (cuts, notes) = plan_cuts(&[hole], &s, &m);
            assert!(notes.is_empty() && cuts.len() == 1, "{w}: {notes:?}");
            for p in cuts[0].cut.iter().chain(&cuts[0].overcut) {
                assert!(contains(&ring, *p) && dist_to(&ring, *p) >= 0.5 * m.kerf - 1e-6, "{w}: {p:?} out of the slot");
            }
        }
        // The narrow one: pierced on its cut, no arc in or out.
        let (hole, _) = slot(1.1);
        let (cuts, _) = plan_cuts(&[hole], &s, &m);
        let c = &cuts[0];
        assert_eq!(c.pierce, c.cut[0]);
        assert!(c.cut.first().unwrap().distance(*c.cut.last().unwrap()) < 1e-9, "ends where it began: {:?}", c.cut.last());
    }

    /// One contour of copies cut with a common cut: a hole in every copy
    /// (laid out by the whole part), or the outline as the lines and the frame.
    #[test]
    fn one_contour_of_common_cut_copies() {
        let s = PlasmaSettings { copies: 4, common_cut: true, ..PlasmaSettings::default() };
        let m = PlasmaMaterial::example();
        let all = plate();
        let (whole, _) = nest_cuts(&all, &s, &m);
        let round = |c: &PlateContour| c.is_hole() && is_round(&c.points);
        let (holes, notes) = nest_cuts_of(&all, &round, &s, &m);
        assert!(notes.is_empty(), "{notes:?}");
        assert_eq!(holes.len(), 4, "the round hole of each copy");
        assert!(holes.iter().all(|c| c.hole && whole.iter().any(|w| w.pierce.distance(c.pierce) < 1e-9)), "where the whole part has them");
        let (outline, _) = nest_cuts_of(&all, &|c: &PlateContour| !c.is_hole(), &s, &m);
        assert!(!outline.is_empty() && outline.iter().all(|c| !c.hole));
        assert_eq!(holes.len() + outline.len() + 4, whole.len(), "with the other holes the whole part");
    }

    /// A Ø8 hole (kerf 1): no quarter arc fits (its pierce would come within
    /// the kerf of the cut) — pierced in the middle, a half circle onto the
    /// contour, arriving along it, all inside the hole.
    #[test]
    fn a_small_hole_is_pierced_in_its_middle() {
        let s = PlasmaSettings::default();
        let m = PlasmaMaterial::example();
        let mid = DVec2::new(30.0, 40.0);
        let ring = circle(mid, 4.0);
        let holes: Vec<PlateContour> = plate_contours(&[rect(0.0, 0.0, 120.0, 80.0), ring.clone()]).into_iter().filter(|c| c.is_hole()).collect();
        let (cuts, notes) = plan_cuts(&holes, &s, &m);
        assert!(notes.is_empty() && cuts.len() == 1, "{notes:?}");
        let c = &cuts[0];
        assert!(c.pierce.distance(mid) < 0.05, "pierced in the middle: {:?}", c.pierce);
        assert!(c.cut.iter().all(|p| p.distance(mid) <= 3.5 + 1e-6), "inside the cut");
        // It arrives along the contour: the step onto it and the first step
        // of the contour point the same way.
        let k = c.cut.iter().position(|p| (p.distance(mid) - 3.5).abs() < 1e-3).unwrap();
        let (a, b) = ((c.cut[k] - c.cut[k - 1]).normalize(), (c.cut[k + 1] - c.cut[k]).normalize());
        assert!(a.dot(b) > 0.9, "tangent: {a:?} {b:?}");
    }

    #[test]
    fn copies_are_laid_out_compactly() {
        assert_eq!(NestGrid::for_copies(4, DVec2::new(50.0, 50.0), 5.0), NestGrid { cols: 2, rows: 2, pitch: DVec2::splat(55.0) });
        let g = NestGrid::for_copies(5, DVec2::new(120.0, 80.0), 1.0);
        assert_eq!((g.cols, g.rows), (2, 3));
        assert_eq!(g.offset(4), DVec2::new(0.0, 162.0));
    }

    /// With a web every copy is cut on its own, holes of all copies first.
    #[test]
    fn copies_with_a_web_cut_every_part() {
        let s = PlasmaSettings { copies: 4, web: 5.0, ..PlasmaSettings::default() };
        let m = PlasmaMaterial::example();
        let (cuts, notes) = nest_cuts(&plate(), &s, &m);
        assert!(notes.is_empty(), "{notes:?}");
        assert_eq!(cuts.len(), 12);
        let first_outline = cuts.iter().position(|c| !c.hole).unwrap();
        assert_eq!(first_outline, 8, "all holes before the outlines");
        // 2 × 2, 125 apart in X: an outline path on the far copy.
        assert!(cuts.iter().any(|c| !c.hole && c.cut.iter().any(|p| p.x > 125.0 + 120.0)));
    }

    /// Rectangles share their cuts: 5 copies (2 × 3, the top row short):
    /// the holes, one line between the columns, two between the rows, the
    /// stepped frame last — on the kerf's centre between the parts, and
    /// shorter than cutting every part.
    #[test]
    fn rectangles_share_their_cuts() {
        let polys = vec![rect(0.0, 0.0, 120.0, 80.0), circle(DVec2::new(30.0, 40.0), 5.0)];
        let part = plate_contours(&polys);
        let m = PlasmaMaterial::example();
        let common = PlasmaSettings { copies: 5, common_cut: true, ..PlasmaSettings::default() };
        let (cuts, notes) = nest_cuts(&part, &common, &m);
        assert!(notes.is_empty(), "{notes:?}");
        assert_eq!(cuts.len(), 5 + 1 + 2 + 1);
        assert!(cuts[..5].iter().all(|c| c.small_hole));
        // Column line at x = 120.5 through the two full rows (no part right
        // of the short top row).
        let v = &cuts[5];
        assert!(v.cut[1..].iter().all(|p| (p.x - 120.5).abs() < 1e-9));
        assert!((v.cut.last().unwrap().y - (2.0 * 81.0 - 0.5)).abs() < 1e-9);
        assert!(v.pierce.y < -0.5, "pierced in the scrap below");
        // Row lines at y = 80.5 (both parts) and 161.5 (the one on top).
        let (h1, h2) = (&cuts[6], &cuts[7]);
        assert!(h1.cut[1..].iter().all(|p| (p.y - 80.5).abs() < 1e-9));
        assert!((h1.cut.last().unwrap().x - (2.0 * 121.0 - 0.5)).abs() < 1e-9);
        assert!((h2.cut.last().unwrap().x - 120.5).abs() < 1e-9);
        assert!(h1.pierce.x < -0.5, "pierced in the scrap left");
        // The frame: half a kerf outside the block, its step included.
        let frame = cuts.last().unwrap();
        let (lo, hi) = bounds(&frame.cut);
        assert!(lo.x < -0.5 && (hi.x - (2.0 * 121.0 - 0.5)).abs() < 0.02, "{lo:?} {hi:?}");
        assert!(frame.cut.iter().any(|p| (p.x - 120.5).abs() < 0.02 && p.y > 200.0), "step at the short row");
        let web = PlasmaSettings { copies: 5, ..PlasmaSettings::default() };
        let (single, _) = nest_cuts(&part, &web, &m);
        assert!(cut_length(&cuts) < cut_length(&single) * 0.8, "{} vs {}", cut_length(&cuts), cut_length(&single));
    }

    /// A part that is no rectangle keeps the web, with a note.
    #[test]
    fn common_cuts_need_a_rectangle() {
        let s = PlasmaSettings { copies: 2, common_cut: true, ..PlasmaSettings::default() };
        let round = plate_contours(&[circle(DVec2::ZERO, 20.0)]);
        let (cuts, notes) = nest_cuts(&round, &s, &PlasmaMaterial::example());
        assert_eq!(cuts.len(), 2);
        assert_eq!(notes.len(), 1);
    }

    #[test]
    fn contours_are_chained_and_nested() {
        let c = plate();
        assert_eq!(c.len(), 3);
        assert_eq!(c.iter().filter(|c| c.is_hole()).count(), 2);
    }

    #[test]
    fn holes_first_kerf_outside_and_inside_directions_and_leads() {
        let s = PlasmaSettings::default();
        let m = PlasmaMaterial::example();
        let (cuts, notes) = plan_cuts(&plate(), &s, &m);
        assert!(notes.is_empty(), "{notes:?}");
        assert_eq!(cuts.len(), 3);
        assert!(cuts[0].hole && cuts[1].hole && !cuts[2].hole, "holes before the outline");
        // Ø10 hole: small (slower, over cut, no lead-out), path 0.5 inside.
        let small = cuts.iter().find(|c| c.small_hole).unwrap();
        assert!((small.feed - 1800.0).abs() < 1e-9);
        assert!(!small.overcut.is_empty());
        let r = small.cut[9..].iter().map(|p| p.distance(DVec2::new(30.0, 40.0))).fold(0.0, f64::max);
        assert!((r - 4.5).abs() < 0.02, "hole path radius {r}");
        // The 30×30 cut-out is a hole but not round: full feed, lead-out.
        assert_eq!(cuts.iter().filter(|c| c.small_hole).count(), 1);
        let square = cuts.iter().find(|c| c.hole && !c.small_hole).unwrap();
        assert!(square.overcut.is_empty() && (square.feed - 3000.0).abs() < 1e-9);
        // Outline: 0.5 outside, clockwise, pierce outside the part.
        let outer = &cuts[2];
        let ring = &outer.cut[9..outer.cut.len() - 8];
        assert!(signed_area(ring) < 0.0, "outline clockwise");
        let (lo, hi) = bounds(ring);
        assert!((lo - DVec2::splat(-0.5)).abs().max_element() < 1e-6 && (hi - DVec2::new(120.5, 80.5)).abs().max_element() < 1e-6, "{lo} {hi}");
        let p = outer.pierce;
        assert!(p.x < 0.0 || p.y < 0.0 || p.x > 120.0 || p.y > 80.0, "pierce in the scrap: {p}");
        // Holes counter-clockwise, pierce inside the hole.
        for h in cuts.iter().filter(|c| c.hole) {
            assert!(signed_area(&h.cut[9..]) > 0.0 || h.cut.len() < 12);
        }
        assert!(small.pierce.distance(DVec2::new(30.0, 40.0)) < 4.5 - 1.0);
    }

    #[test]
    fn program_has_no_z_torch_per_cut_and_slow_holes() {
        let s = PlasmaSettings::default();
        let m = PlasmaMaterial::example();
        let (cuts, _) = plan_cuts(&plate(), &s, &m);
        let tp = cuts_toolpath(crate::scene::object_id::ToolpathId(1), "Plasma", &cuts, PlasmaHeights { top: 5.0, cut_z: -0.5, clearance: 15.0 });
        let g = qtplasmac_program(&[&tp], &m, |p| p, "Test", None);
        assert!(!g.contains('Z'), "{g}");
        assert_eq!(g.matches("M3 $0 S1").count(), 3);
        assert_eq!(g.matches("M5 $0\n").count(), 3);
        assert!(g.contains("M67 E3 Q60\nM62 P2\nM3 $0 S1"), "{g}");
        assert!(g.contains("M67 E3 Q0\nM63 P2\nM3 $0 S1"), "back to full speed: {g}");
        assert!(g.contains("(o=0, nu=1000000"));
        assert!(g.trim_end().ends_with("M2"));
        // Torch off before the over cut of a small hole.
        let off = g.find("M5 $0").unwrap();
        assert!(g[off..].lines().nth(1).unwrap().starts_with("G1 "), "over cut after torch off");
    }

    #[test]
    fn hole_smaller_than_the_kerf_is_reported() {
        let polys = vec![rect(0.0, 0.0, 50.0, 50.0), circle(DVec2::new(25.0, 25.0), 0.4)];
        let (cuts, notes) = plan_cuts(&plate_contours(&polys), &PlasmaSettings::default(), &PlasmaMaterial::example());
        assert_eq!(cuts.len(), 1);
        assert_eq!(notes.len(), 1);
    }
}

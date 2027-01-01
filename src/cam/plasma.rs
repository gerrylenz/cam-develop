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

use crate::geometry::polygon;
use crate::cam::toolpath::{MotionType, MoveRole, Toolpath, ToolpathPoint};
use glam::{DVec2, DVec3};
use serde::{Deserialize, Serialize};
use std::f64::consts::FRAC_PI_2;

/// What the machine does: mill, or cut with a plasma torch or a laser head.
/// The laser goes the plasma cutter's way (contours, kerf, leads, tubes,
/// QtPlasmaC) with settings of its own ([`PlasmaSettings::laser`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum MachineProcess {
    #[default]
    Milling,
    Plasma,
    Laser,
}

impl MachineProcess {
    /// A thermal cutter (plasma or laser), no milling machine.
    pub fn is_cutter(self) -> bool {
        matches!(self, Self::Plasma | Self::Laser)
    }
    pub fn label(self) -> &'static str {
        match self {
            Self::Milling => t!("plasma.process_milling"),
            Self::Plasma => t!("plasma.process_plasma"),
            Self::Laser => t!("plasma.process_laser"),
        }
    }
    /// On the process tile.
    pub fn label_short(self) -> &'static str {
        match self {
            Self::Milling => t!("plasma.short_milling"),
            Self::Plasma => t!("plasma.short_plasma"),
            Self::Laser => t!("plasma.short_laser"),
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
    /// Where the torch runs slower.
    #[serde(default)]
    pub rules: CutRules,
    /// Laser: what is set at the source, the gas and the head (`None`: a
    /// plasma line).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub laser: Option<LaserValues>,
}

/// Cutting gas of the laser.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum LaserGas {
    #[default]
    Nitrogen,
    Oxygen,
    Air,
}

impl LaserGas {
    pub const ALL: [Self; 3] = [Self::Nitrogen, Self::Oxygen, Self::Air];

    pub fn label(self) -> &'static str {
        match self {
            Self::Nitrogen => t!("plasma.gas_nitrogen"),
            Self::Oxygen => t!("plasma.gas_oxygen"),
            Self::Air => t!("plasma.gas_air"),
        }
    }
}

/// What a laser line holds besides the plasma's values. QtPlasmaC has no
/// channel for them: the program names them in its header, the operator sets
/// them.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LaserValues {
    /// Laser power [% of the source].
    pub power_pct: f64,
    pub gas: LaserGas,
    /// Gas pressure [bar].
    pub pressure: f64,
    /// Focus against the sheet's top [mm], below it negative.
    pub focus: f64,
    /// Nozzle opening [mm].
    pub nozzle: f64,
    /// Pulse frequency [Hz]; 0 = continuous.
    pub frequency: f64,
    /// Engraving on this material.
    pub engrave: LaserEngrave,
}

/// Engraving with the laser: values of its own (little power, fast). They go
/// into a program of their own, so that no engraving runs with the power set
/// for cutting.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LaserEngrave {
    /// Width of the engraved line [mm]: also the distance of the lines that
    /// fill an area.
    pub width: f64,
    /// [mm/min]
    pub feed: f64,
    /// Nozzle over the sheet [mm].
    pub height: f64,
    /// Beam standing before it moves [s].
    pub delay: f64,
    pub power_pct: f64,
    pub gas: LaserGas,
    pub pressure: f64,
    pub focus: f64,
    pub frequency: f64,
}

impl Default for LaserEngrave {
    fn default() -> Self {
        Self { width: 0.2, feed: 3000.0, height: 0.8, delay: 0.0, power_pct: 10.0, gas: LaserGas::Air, pressure: 1.0, focus: 0.0, frequency: 0.0 }
    }
}

impl Default for LaserValues {
    fn default() -> Self {
        Self { power_pct: 100.0, gas: LaserGas::Oxygen, pressure: 1.0, focus: 0.0, nozzle: 1.5, frequency: 0.0, engrave: LaserEngrave::default() }
    }
}

impl LaserValues {
    /// The line for the operator in the program header.
    fn header(&self) -> String {
        let mode = if self.frequency > 0.0 { format!("{:.0} Hz", self.frequency) } else { t!("plasma.laser_continuous").to_string() };
        crate::i18n::fill(
            crate::i18n::tr("plasma.nc_laser_values"),
            &[
                ("power", &format!("{:.0}", self.power_pct)),
                ("gas", &self.gas.label()),
                ("pressure", &format!("{:.1}", self.pressure)),
                ("focus", &format!("{:+.1}", self.focus + 0.0)),
                ("nozzle", &format!("{:.1}", self.nozzle)),
                ("mode", &mode),
            ],
        )
    }
}

impl PlasmaMaterial {
    /// The line as the engraving program needs it: the engraving's values in
    /// the places of the cut's.
    pub fn engraving(&self) -> Self {
        let l = self.laser.unwrap_or_default();
        let e = l.engrave;
        Self {
            name: format!("{} - {}", self.name, t!("plasma.engraving")),
            kerf: e.width,
            feed: e.feed,
            pierce_height: e.height,
            pierce_delay: e.delay,
            cut_height: e.height,
            amps: 0.0,
            rules: CutRules::default(),
            laser: Some(LaserValues { power_pct: e.power_pct, gas: e.gas, pressure: e.pressure, focus: e.focus, frequency: e.frequency, ..l }),
            ..self.clone()
        }
    }

    /// The cut chart line is for another sheet than one `part` [mm] thick.
    pub fn other_thickness(&self, part: f64) -> bool {
        // Thin sheets lie closer together under the laser.
        (part - self.thickness).abs() > if self.laser.is_some() { 0.15 } else { 0.3 }
    }

    /// No path with the values for another sheet (wrong feed, current and
    /// kerf).
    fn fits(&self, part: f64) -> Result<(), String> {
        if !self.other_thickness(part) {
            return Ok(());
        }
        Err(t!("plasma.thickness_differs", part = format!("{part:.2}"), mat = format!("{:.2}", self.thickness), name = self.name.clone()).into())
    }
}

/// Where the torch runs slower than the cut feed, with the THC off there
/// (the arc voltage rises with a slower torch, the THC would dive). A speed
/// of 100 % is a rule switched off; where rules meet, the slowest counts.
/// Small round holes have their own speed and are left alone.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CutRules {
    /// Corners turning at least this much [deg].
    pub corner_angle: f64,
    /// Slower from this far before to this far after the corner [mm].
    pub corner_before: f64,
    pub corner_after: f64,
    pub corner_pct: f64,
    /// Arcs of at most this radius [mm].
    pub radius: f64,
    pub radius_pct: f64,
    /// The last stretch before the contour closes (and its lead-out) [mm].
    pub end_len: f64,
    pub end_pct: f64,
}

impl Default for CutRules {
    fn default() -> Self {
        Self {
            corner_angle: 60.0,
            corner_before: 3.0,
            corner_after: 3.0,
            corner_pct: 100.0,
            radius: 5.0,
            radius_pct: 100.0,
            end_len: 5.0,
            end_pct: 100.0,
        }
    }
}

impl CutRules {
    /// `cut` split where a rule begins or ends, and per point the speed
    /// (share of the feed) of the move that ends there. `close`: how far
    /// along `cut` the contour closes [mm].
    pub(crate) fn apply(&self, cut: Vec<DVec2>, close: f64, kerf: f64) -> (Vec<DVec2>, Vec<f64>) {
        let share = |pct: f64| pct.clamp(10.0, 100.0) / 100.0;
        let mut s = vec![0.0; cut.len()];
        for i in 1..cut.len() {
            s[i] = s[i - 1] + cut[i].distance(cut[i - 1]);
        }
        let total = s.last().copied().unwrap_or(0.0);
        // Turn at each point [rad], left positive.
        let turn: Vec<f64> = (0..cut.len())
            .map(|i| {
                if i == 0 || i + 1 == cut.len() {
                    return 0.0;
                }
                let (a, b) = (cut[i] - cut[i - 1], cut[i + 1] - cut[i]);
                a.perp_dot(b).atan2(a.dot(b))
            })
            .collect();
        // The kerf offset rounds an outline's corner: an arc of half the kerf
        // is the corner.
        let corner_len = 1.6 * kerf;
        let mut slow: Vec<(f64, f64, f64)> = Vec::new();
        if self.corner_pct < 99.5 {
            let least = self.corner_angle.max(5.0).to_radians() - 1e-6;
            for i in 1..cut.len().saturating_sub(1) {
                let mut sum: f64 = 0.0;
                let mut best = (0.0f64, i);
                for j in i..cut.len() - 1 {
                    if s[j] - s[i] > corner_len {
                        break;
                    }
                    sum += turn[j];
                    if sum.abs() > best.0 {
                        best = (sum.abs(), j);
                    }
                }
                if turn[i].abs() > 1e-3 && best.0 >= least {
                    slow.push((s[i] - self.corner_before.max(0.0), s[best.1] + self.corner_after.max(0.0), share(self.corner_pct)));
                }
            }
        }
        if self.radius_pct < 99.5 {
            let tight = |i: usize| {
                let step = (s[i] - s[i - 1]).min(s[i + 1] - s[i]);
                turn[i].abs() > 1e-3 && step <= self.radius * 1.02 * turn[i].abs()
            };
            let mut i = 1;
            while i + 1 < cut.len() {
                if !tight(i) {
                    i += 1;
                    continue;
                }
                let first = i;
                let mut sum: f64 = 0.0;
                // On along the arc, not over a straight to the next one.
                let joined = |i: usize| i == first || s[i] - s[i - 1] <= self.radius * 1.02 * (turn[i].abs() + turn[i - 1].abs());
                while i + 1 < cut.len() && tight(i) && joined(i) && turn[i].signum() == turn[first].signum() {
                    sum += turn[i];
                    i += 1;
                }
                let last = i - 1;
                if sum.abs() > 20f64.to_radians() && s[last] - s[first] > corner_len {
                    slow.push((s[first], s[last], share(self.radius_pct)));
                }
            }
        }
        if self.end_pct < 99.5 && self.end_len > 0.0 {
            slow.push((close - self.end_len, total, share(self.end_pct)));
        }
        if slow.is_empty() {
            let n = cut.len();
            return (cut, vec![1.0; n]);
        }
        let mut pts = vec![cut[0]];
        let mut speed = vec![1.0];
        for i in 1..cut.len() {
            let (a, b) = (s[i - 1], s[i]);
            let mut at: Vec<f64> = slow.iter().flat_map(|r| [r.0, r.1]).filter(|x| *x > a + 1e-3 && *x < b - 1e-3).collect();
            at.push(b);
            at.sort_by(f64::total_cmp);
            at.dedup_by(|x, y| (*x - *y).abs() < 1e-3);
            let mut from = a;
            for x in at {
                let mid = 0.5 * (from + x);
                pts.push(if x == b { cut[i] } else { cut[i - 1].lerp(cut[i], (x - a) / (b - a)) });
                speed.push(slow.iter().filter(|r| r.0 <= mid && mid <= r.1).map(|r| r.2).fold(1.0, f64::min));
                from = x;
            }
        }
        speed[0] = speed.get(1).copied().unwrap_or(1.0);
        (pts, speed)
    }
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
            rules: CutRules::default(),
            laser: None,
        }
    }

    /// A line to begin with under the laser: mild steel 2 mm with oxygen.
    /// No values of a maker: they are found with test cuts.
    pub fn laser_example() -> Self {
        Self {
            name: t!("plasma.example_laser").into(),
            thickness: 2.0,
            kerf: 0.2,
            feed: 3000.0,
            pierce_height: 2.0,
            pierce_delay: 0.3,
            cut_height: 0.8,
            amps: 0.0,
            rules: CutRules::default(),
            laser: Some(LaserValues::default()),
        }
    }
}

/// Settings of the machine's plasma torch or laser head.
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
    /// The sheet different parts are laid out on.
    pub sheet: crate::cam::nest::SheetSettings,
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
    /// The program written for a tube on the rotary axis.
    pub tube_program: TubeProgram,
    /// Post script of the plasma program (`posts/<name>.js`).
    pub post: String,
    /// The part is clamped on the rotary axis (set by the session): without
    /// a `tube` it is none the torch can cut.
    #[serde(skip)]
    pub on_axis: bool,
    /// Thickness of the part itself (plate, tube wall) [mm]: where the nozzle
    /// stands (set with the torch; `None`: no part, the material's).
    #[serde(skip)]
    pub part_thickness: Option<f64>,
    /// The one contour to cut (set per operation by the session; not saved).
    #[serde(skip)]
    pub contour: Option<PlasmaContour>,
    /// The operation engraves the drawing of its feature (set by the session).
    #[serde(skip)]
    pub engrave: bool,
    /// Where the part is clamped on the rotary axis (set by the session): an
    /// engraving goes round a solid bar, too, which is no `tube`.
    #[serde(skip)]
    pub mount: Option<RotaryPlace>,
    /// The drawing to engrave as it is wound round the part (set by the
    /// session; `None`: it lies flat).
    #[serde(skip)]
    pub wound: Option<crate::cam::feature::WrapGeom>,
    /// Every plate on the sheet, when there are several (set by the session):
    /// plates a kerf apart share their cuts ([`crate::cam::shared_cuts`]).
    #[serde(skip)]
    pub plates: std::sync::Arc<Vec<Vec<PlateContour>>>,
}

/// Who moves Z while a tube is cut. QtPlasmaC has a tube mode since LinuxCNC
/// 2.10 (not in 2.9): there the program itself probes and moves Z.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum TubeProgram {
    /// `#<tube-cut>=1`: the program probes (G38.2) and holds every Z.
    #[default]
    TubeMode,
    /// Like a plate: no Z, QtPlasmaC probes and controls the height.
    HeightControl,
}

/// The rotary axis with the chuck as it holds the part.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RotaryPlace {
    /// From where the jaws end (part frame, A = 0).
    pub axis: crate::cam::wrap::WrapAxis,
    /// Travel of the axis [deg]; `None`: endless.
    pub limits_deg: Option<(f64, f64)>,
    /// How far the jaws reach out from the axis [mm].
    pub jaw_r: f64,
}

/// A round tube's wall about the rotary axis [mm].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RoundTube {
    pub outer: f64,
    pub wall: f64,
}

impl RoundTube {
    /// Radius of the middle of the wall: the openings are read and unrolled
    /// there (as a plate's contours at half its thickness).
    fn mid(&self) -> f64 {
        self.outer - 0.5 * self.wall
    }
}

/// A tube clamped on the rotary axis. Flat sides (indexed, accepted
/// 2026-12-13): each side is turned up (A) and the openings in its wall are
/// cut like holes in a plate. Round (2026-12-17): the openings unrolled from
/// the wall, A turning while the torch cuts straight down. Cutting to length
/// (2026-12-20): an end of the part with raw tube beyond it (the stock
/// longer than the part) is cut all the way round, last — a flat tube's flat
/// ends with A turning at the corners (tube mode only).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlasmaTube {
    /// The rotary axis in the part frame (the part as clamped, A = 0).
    pub axis: crate::cam::wrap::WrapAxis,
    pub sides: Vec<TubeSide>,
    /// A round tube (then without `sides`).
    #[serde(default)]
    pub round: Option<RoundTube>,
    /// Travel of the rotary axis in the turn θ [deg]
    /// ([`crate::cam::machine_kinematics::RotaryAxis::travel_theta`]);
    /// `None`: endless.
    #[serde(default)]
    pub limits_deg: Option<(f64, f64)>,
    /// How far the tube reaches into the jaws, behind `axis.point` [mm].
    #[serde(default)]
    pub clamp_len: f64,
    /// Radius of the jaws' envelope about the axis [mm] (0: no chuck known).
    #[serde(default)]
    pub jaw_r: f64,
    /// Where the stock (the raw tube) begins and ends along the axis, from
    /// `axis.point` [mm]; `None`: no stock.
    #[serde(default)]
    pub stock_span: Option<(f64, f64)>,
    /// The flat ends of a square or rectangular tube (straight or mitred).
    #[serde(default)]
    pub ends: Vec<TubeEnd>,
}

/// A flat end of a tube: a point of its plane and its outward normal.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TubeEnd {
    pub point: DVec3,
    pub normal: DVec3,
}

/// The flat ends of a tube from its plane faces (world: centre, normal,
/// area): faces of one plane, not square to the axis, whose middle lies on
/// the axis (a window's wall lies in its side's wall); outward away from the
/// middle `mid` of the part along the axis.
pub fn tube_ends(axis: &crate::cam::wrap::WrapAxis, faces: &[(DVec3, DVec3, f64)], mid: f64, near: f64) -> Vec<TubeEnd> {
    // (normal, offset, Σ area · centre, Σ area)
    let mut planes: Vec<(DVec3, f64, DVec3, f64)> = Vec::new();
    for &(c, n, area) in faces {
        let n = n.normalize_or_zero();
        if n.dot(axis.dir).abs() < 0.1 || area <= 0.0 {
            continue;
        }
        let n = if n.dot(axis.dir) < 0.0 { -n } else { n };
        let off = c.dot(n);
        match planes.iter_mut().find(|p| p.0.dot(n) > 1.0 - 1e-6 && (p.1 - off).abs() < 1e-3) {
            Some(p) => {
                p.2 += c * area;
                p.3 += area;
            }
            None => planes.push((n, off, c * area, area)),
        }
    }
    planes
        .into_iter()
        .filter_map(|(n, _, sum, area)| {
            let c = sum / area;
            let d = c - axis.point;
            let u = d.dot(axis.dir);
            ((d - axis.dir * u).length() < near).then(|| TubeEnd { point: c, normal: if u < mid { -n } else { n } })
        })
        .collect()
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
    /// It is the cut off at the clamped end (else an opening).
    pub parting: bool,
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

impl PlasmaTube {
    /// Thickness of its wall (the thickest of flat sides) [mm].
    pub fn wall(&self) -> Option<f64> {
        self.round.map(|r| r.wall).or_else(|| self.sides.iter().map(|t| t.wall).reduce(f64::max))
    }

    /// Height of the tube's surface over the rotary axis under the torch, A
    /// turned to `angle` [mm].
    pub fn surface_at(&self, angle: f64) -> Option<f64> {
        if let Some(r) = self.round {
            return Some(r.outer);
        }
        let off = |t: &TubeSide| {
            let d = (side_angle(&self.axis, t.normal) - angle).rem_euclid(360.0);
            d.min(360.0 - d)
        };
        self.sides.iter().filter(|t| off(t) < 0.01).map(|t| t.outer).reduce(f64::max)
    }
}

/// The part about `axis` from its cylinder faces (world: a point on the
/// axis, its direction, radius, area): `None` when its outside is not round —
/// nothing may stand out of the outermost coaxial cylinder (`reach`: how far
/// the part stands out from the axis). Round: the tube, or `Some(None)` when
/// there is no bore through it (a solid bar).
pub fn round_part(axis: &crate::cam::wrap::WrapAxis, cylinders: &[(DVec3, DVec3, f64, f64)], reach: f64) -> Option<Option<RoundTube>> {
    const OFF: f64 = 0.02;
    // Radius and length (as if closed all round) of the coaxial ones.
    let mut coaxial: Vec<(f64, f64)> = Vec::new();
    for (p, d, r, area) in cylinders {
        let q = *p - axis.point;
        if *r <= 0.0 || d.normalize_or_zero().dot(axis.dir).abs() < 1.0 - 1e-6 || (q - axis.dir * q.dot(axis.dir)).length() > OFF {
            continue;
        }
        let len = area / (std::f64::consts::TAU * r);
        match coaxial.iter_mut().find(|c| (c.0 - r).abs() < 1e-3) {
            Some(c) => c.1 += len,
            None => coaxial.push((*r, len)),
        }
    }
    let outer = coaxial.iter().copied().max_by(|a, b| a.0.total_cmp(&b.0))?;
    if reach > outer.0 + 0.1 {
        return None;
    }
    let bore = coaxial.iter().filter(|c| c.0 < outer.0 - 1e-3).max_by(|a, b| a.1.total_cmp(&b.1));
    // A short bore in a bar's end makes no tube.
    Some(bore.filter(|b| b.1 > 0.7 * outer.1).map(|b| RoundTube { outer: outer.0, wall: outer.0 - b.0 }))
}

/// Whole turns that bring `lo`…`hi` [deg] into the travel of the rotary axis.
fn turns_into(limits: Option<(f64, f64)>, lo: f64, hi: f64) -> Result<f64, String> {
    let Some((a, b)) = limits else { return Ok(0.0) };
    [0.0, -1.0, 1.0].into_iter().find(|k| lo + k * 360.0 >= a - 1e-6 && hi + k * 360.0 <= b + 1e-6).ok_or_else(|| {
        t!("plasma.tube_limits", a = format!("{lo:.0}"), b = format!("{hi:.0}"), lo = format!("{a:.0}"), hi = format!("{b:.0}")).into()
    })
}

/// The openings of a round tube, unrolled: x along the axis from `axis.point`,
/// y around it (arc length in the middle of the wall, seen from outside as a
/// side's frame: y = normal × axis), each with its middle within half a turn
/// of A 0; and the ends of the tube (unrolled the same way, once round: the
/// last point is the first a turn on).
fn round_openings(brep: &std::path::Path, ax: &crate::cam::wrap::WrapAxis, t: &RoundTube) -> Result<(Vec<PlateContour>, Vec<Vec<DVec2>>), String> {
    round_section(brep, ax, t.mid())
}

/// The free end of a round tube (away from the jaws, where `ax` starts) at
/// `radii` through its wall: once round, unrolled as (u, φ), the last point
/// the first a turn on. `Err`: at some radius the tube has not just two ends.
pub(crate) fn free_end_edges(brep: &std::path::Path, ax: &crate::cam::wrap::WrapAxis, radii: &[f64]) -> Result<Vec<crate::cam::tube_end::TubeEdge>, String> {
    let mid = |e: &Vec<DVec2>| {
        let (a, b) = bounds(e);
        0.5 * (a.x + b.x)
    };
    radii
        .iter()
        .map(|&radius| {
            let (_, mut ends) = round_section(brep, ax, radius)?;
            if ends.len() != 2 {
                return Err(t!("tube_end.no_end").into());
            }
            ends.sort_by(|a, b| mid(a).total_cmp(&mid(b)));
            let points = ends[1].iter().map(|p| (p.x, -p.y / radius)).collect();
            Ok(crate::cam::tube_end::TubeEdge { radius, points })
        })
        .collect()
}

/// The openings of a round tube at the distance `radius` from the axis, each
/// closed, unrolled as (u, φ).
pub(crate) fn opening_loops(brep: &std::path::Path, ax: &crate::cam::wrap::WrapAxis, radius: f64) -> Result<Vec<Vec<(f64, f64)>>, String> {
    let (openings, _) = round_section(brep, ax, radius)?;
    Ok(openings.iter().map(|o| o.points.iter().map(|p| (p.x, -p.y / radius)).collect()).collect())
}

/// [`round_openings`] at the distance `r` from the axis.
fn round_section(brep: &std::path::Path, ax: &crate::cam::wrap::WrapAxis, r: f64) -> Result<(Vec<PlateContour>, Vec<Vec<DVec2>>), String> {
    use std::f64::consts::{PI, TAU};
    let polys = crate::cad::occt_cyl::brep_cylinder_section(brep, ax.point, ax.dir, r, 0.01).map_err(|e| format!("{e:?}"))?;
    let polys: Vec<Vec<DVec3>> = polys.into_iter().map(|p| p.points).collect();
    let mut openings = Vec::new();
    let mut ends = Vec::new();
    for ring in chain_loops(&polys, 0.05, |a, b| a.distance(b)) {
        // Unrolled without a jump where the angle wraps.
        let mut phi = 0.0;
        let mut last: Option<f64> = None;
        let mut pts: Vec<DVec2> = Vec::with_capacity(ring.len());
        for p in &ring {
            let (u, f, _) = ax.cylindrical(*p);
            phi = match last {
                None => f,
                Some(l) => phi + (f - l + PI).rem_euclid(TAU) - PI,
            };
            last = Some(f);
            pts.push(DVec2::new(u, -phi * r));
        }
        // All the way round: an end of the tube.
        if (pts[0].y - pts[pts.len() - 1].y).abs() > PI * r {
            ends.push(pts);
            continue;
        }
        let n = pts.len();
        pts[n - 1] = pts[0];
        let (lo, hi) = bounds(&pts);
        let turn = TAU * r;
        let k = (0.5 * (lo.y + hi.y) / turn).round();
        pts.iter_mut().for_each(|p| p.y -= k * turn);
        openings.push(PlateContour { points: pts, depth: 1 });
    }
    Ok((openings, ends))
}

/// Raw tube must stand this far beyond an end to cut it off [mm].
const CUT_OFF_MIN_MM: f64 = 0.1;

/// The ends of the part that are cut off the raw tube (`span`: the stock
/// along the axis), in cutting order — the free end first, the one towards
/// the chuck last (the part drops then) — each with the side its scrap is on
/// (+1: beyond, away from the chuck).
fn cut_off_ends(ends: Vec<Vec<DVec2>>, span: Option<(f64, f64)>) -> Vec<(Vec<DVec2>, f64)> {
    let Some((lo, hi)) = span else { return Vec::new() };
    let mid = |e: &Vec<DVec2>| {
        let (a, b) = bounds(e);
        0.5 * (a.x + b.x)
    };
    let centre = ends.iter().map(mid).sum::<f64>() / ends.len().max(1) as f64;
    let mut out: Vec<(Vec<DVec2>, f64)> = Vec::new();
    for e in ends {
        let (a, b) = bounds(&e);
        // A single end: the side the stock stands out further.
        let side = if (mid(&e) - centre).abs() < 1e-6 {
            if hi - b.x >= a.x - lo { 1.0 } else { -1.0 }
        } else if mid(&e) > centre {
            1.0
        } else {
            -1.0
        };
        let beyond = if side > 0.0 { hi - a.x } else { b.x - lo };
        if beyond > CUT_OFF_MIN_MM {
            out.push((e, side));
        }
    }
    out.sort_by(|p, q| q.1.total_cmp(&p.1));
    out
}

/// Torch on past the start of a cut off, so that it parts for sure [mm].
fn cut_off_overlap(m: &PlasmaMaterial) -> f64 {
    m.kerf.max(1.0)
}

/// The cut that parts the tube at `end` (unrolled, once round), its scrap on
/// `side`: half the kerf into the scrap, the scrap on the torch's left,
/// pierced in the scrap (as far as the raw tube reaches, `room` beyond the
/// end) with a quarter arc onto the line, once round and a little on.
fn cut_off_cut(end: &[DVec2], side: f64, room: f64, s: &PlasmaSettings, m: &PlasmaMaterial) -> Option<PlasmaCut> {
    let mut e = end.to_vec();
    // Scrap beyond (+x) on the left: round towards −y; towards the chuck: +y.
    if (e[e.len() - 1].y - e[0].y) * side > 0.0 {
        e.reverse();
    }
    let n = e.len() - 1;
    if n < 3 {
        return None;
    }
    let shift = DVec2::new(0.0, e[n].y - e[0].y);
    let at = |i: isize| {
        let k = i.rem_euclid(n as isize) as usize;
        e[k] + shift * i.div_euclid(n as isize) as f64
    };
    // Start where the most scrap is beyond (the shortest side of a mitre).
    let key = |p: &DVec2| side * p.x;
    let best = e[..n].iter().map(key).fold(f64::INFINITY, f64::min);
    let k = (0..n).filter(|&i| key(&e[i]) < best + 1e-6).min_by(|&a, &b| e[a].y.abs().total_cmp(&e[b].y.abs()))? as isize;
    let half = 0.5 * m.kerf;
    let off = |i: isize| {
        let t = (at(i + 1) - at(i - 1)).normalize_or_zero();
        at(i) + t.perp() * half
    };
    let mut line: Vec<DVec2> = (0..=n as isize).map(|j| off(k + j)).collect();
    line.dedup_by(|a, b| a.distance(*b) < 1e-9);
    let close_at = perimeter(&line);
    // A little on past the start, torch on.
    let mut more = cut_off_overlap(m);
    let mut j = 1;
    while more > 1e-9 && j <= n as isize {
        let (a, b) = (off(k + n as isize + j - 1), off(k + n as isize + j));
        let d = a.distance(b);
        if d >= more {
            line.push(a + (b - a) * (more / d.max(1e-12)));
            break;
        }
        line.push(b);
        more -= d;
        j += 1;
    }
    let start = line[0];
    let tangent = (line[1] - start).normalize_or_zero();
    // Pierced on the raw tube, a kerf short of its end.
    let r = s.lead_in.max(0.0).min(room - half - m.kerf);
    let mut cut = if r > 0.3 { quarter_arc_in(start, tangent, r) } else { vec![start] };
    let lead = perimeter(&cut);
    cut.extend(line.into_iter().skip(1));
    let (cut, speed) = m.rules.apply(cut, lead + close_at, m.kerf);
    Some(PlasmaCut { pierce: cut[0], cut, speed, overcut: Vec::new(), feed: m.feed, hole: false, small_hole: false })
}

/// An end of a square or rectangular tube to cut off: its outer edge (part
/// frame, closed), the side of the scrap (+1: beyond, away from the chuck)
/// and how far it reaches along the axis.
#[derive(Debug, Clone)]
struct FlatCutOff {
    edge: Vec<DVec3>,
    side: f64,
    lo: f64,
    hi: f64,
}

/// The flat ends of `tube` with raw tube beyond them, in cutting order (the
/// free end first, the one towards the chuck last).
fn flat_cut_offs(brep: &std::path::Path, tube: &PlasmaTube) -> Result<Vec<FlatCutOff>, String> {
    let Some((slo, shi)) = tube.stock_span else { return Ok(Vec::new()) };
    let ax = tube.axis;
    // The section a little inside the end, moved back onto it along the
    // tube's surface.
    const IN: f64 = 0.05;
    let mut out = Vec::new();
    for e in &tube.ends {
        let n = e.normal.normalize_or_zero();
        let along = n.dot(ax.dir);
        if along.abs() < 0.1 {
            continue;
        }
        let polys = crate::cad::occt_cyl::brep_plane_section(brep, e.point - n * IN, n, 0.01).map_err(|e| format!("{e:?}"))?;
        let polys: Vec<Vec<DVec3>> = polys.into_iter().map(|p| p.points).collect();
        let reach = |l: &Vec<DVec3>| {
            l.iter()
                .map(|p| {
                    let d = *p - ax.point;
                    (d - ax.dir * d.dot(ax.dir)).length()
                })
                .fold(0.0, f64::max)
        };
        let Some(outer) = chain_loops(&polys, 0.05, |a, b| a.distance(b)).into_iter().max_by(|a, b| reach(a).total_cmp(&reach(b))) else {
            continue;
        };
        let edge: Vec<DVec3> = outer.iter().map(|p| *p + ax.dir * (IN / along)).collect();
        let (lo, hi) = edge.iter().map(|p| (*p - ax.point).dot(ax.dir)).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(x), b.max(x)));
        let side = along.signum();
        let beyond = if side > 0.0 { shi - lo } else { hi - slo };
        if beyond > CUT_OFF_MIN_MM && edge.len() >= 4 {
            out.push(FlatCutOff { edge, side, lo, hi });
        }
    }
    out.sort_by(|p, q| q.side.total_cmp(&p.side));
    Ok(out)
}

/// Turn of the surface normal between two path points at a sharp corner of
/// a cut off [deg]: the torch stands on the corner while A turns.
const PIVOT_STEP_DEG: f64 = 2.0;

/// A cut off of a square or rectangular tube, all the way round on its
/// outer edge, half a kerf into the scrap (on the torch's left): per point
/// the spot on the surface and its outward normal, which A turns up — on a
/// flat side the angle stands, at a corner A turns while the torch follows
/// it in Y and Z. Pierced on the longest side in the scrap (as far as the
/// raw tube reaches), a quarter arc onto the line, once round and a little
/// on. Returns the surface points with their normals; the first is the
/// pierce.
fn flat_cut_off_line(c: &FlatCutOff, tube: &PlasmaTube, s: &PlasmaSettings, m: &PlasmaMaterial) -> Option<Vec<(DVec3, DVec3)>> {
    let ax = tube.axis;
    let mut e: Vec<DVec3> = c.edge[..c.edge.len() - 1].to_vec();
    e.dedup_by(|a, b| a.distance(*b) < 1e-6);
    let normals = |e: &[DVec3]| -> Vec<(DVec3, DVec3)> {
        (0..e.len())
            .map(|i| {
                let (a, b) = (e[i], e[(i + 1) % e.len()]);
                let t = (b - a).normalize_or_zero();
                let n = t.cross(ax.dir).normalize_or_zero();
                let d = 0.5 * (a + b) - ax.point;
                let out = d - ax.dir * d.dot(ax.dir);
                (t, if n.dot(out) < 0.0 { -n } else { n })
            })
            .collect()
    };
    let longest = |e: &[DVec3]| (0..e.len()).max_by(|&i, &j| e[i].distance(e[(i + 1) % e.len()]).total_cmp(&e[j].distance(e[(j + 1) % e.len()])));
    let mut seg = normals(&e);
    let k = longest(&e)?;
    // The scrap on the left seen from outside: n × t towards it.
    if seg[k].1.cross(seg[k].0).dot(ax.dir * c.side) < 0.0 {
        e.reverse();
        seg = normals(&e);
    }
    let n = e.len();
    let k = longest(&e)?;
    let half = 0.5 * m.kerf;
    let left = |j: usize| seg[j].1.cross(seg[j].0).normalize_or_zero();
    // Half the kerf off the line, moved along the tube (so that the corners
    // stay on the tube's edges): more where the line runs slanted.
    let off = |j: usize| ax.dir * c.side * (half / left(j).dot(ax.dir).abs().max(0.2));
    // Along the edge from the middle of the longest side once round.
    let start = 0.5 * (e[k] + e[(k + 1) % n]) + off(k);
    let mut line: Vec<(DVec3, DVec3)> = vec![(start, seg[k].1)];
    for i in 1..=n {
        let v = e[(k + i) % n];
        let (j0, j1) = ((k + i - 1) % n, (k + i) % n);
        let (n0, n1) = (seg[j0].1, seg[j1].1);
        let turn = n0.angle_between(n1).to_degrees();
        let steps = (turn / PIVOT_STEP_DEG).ceil().max(1.0) as usize;
        for q in 0..=steps {
            let f = q as f64 / steps as f64;
            let nn = n0.lerp(n1, f).normalize_or_zero();
            if q == 0 || turn > 1e-6 {
                line.push((v + off(j0).lerp(off(j1), f), nn));
            }
        }
    }
    line.push((start, seg[k].1));
    line.dedup_by(|a, b| a.0.distance(b.0) < 1e-9 && a.1.distance(b.1) < 1e-9);
    // A little on past the start, along the longest side.
    let on = cut_off_overlap(m).min(0.5 * e[k].distance(e[(k + 1) % n]));
    line.push((start + seg[k].0 * on, seg[k].1));
    // Pierced on the raw tube, a kerf short of its end.
    let x0 = (start - ax.point).dot(ax.dir);
    let room = match tube.stock_span {
        Some((_, hi)) if c.side > 0.0 => hi - x0,
        Some((lo, _)) => x0 - lo,
        None => 0.0,
    };
    let r = s.lead_in.max(0.0).min(room - m.kerf);
    if r > 0.3 {
        let (t, w) = (seg[k].0, left(k));
        let arc = quarter_arc_in(DVec2::ZERO, DVec2::X, r);
        let lead: Vec<(DVec3, DVec3)> = arc[..arc.len() - 1].iter().map(|p| (start + t * p.x + w * p.y, seg[k].1)).collect();
        line.splice(0..0, lead);
    }
    Some(line)
}

/// The path of a cut off along `line` (from [`flat_cut_off_line`]): at the
/// cut depth below each spot, A turning that spot up — the angles in one
/// run, whole turns on to lie nearest to `near` within the axis' travel.
/// Pierce, cut, up by `clear` [mm].
fn flat_cut_off_points(line: &[(DVec3, DVec3)], tube: &PlasmaTube, depth: f64, clear: f64, feed: f64, near: f64) -> Result<Vec<ToolpathPoint>, String> {
    let ax = tube.axis;
    let mut angles: Vec<f64> = Vec::with_capacity(line.len());
    for (_, n) in line {
        let a = side_angle(&ax, *n);
        angles.push(match angles.last() {
            Some(p) => p + (a - p + 180.0).rem_euclid(360.0) - 180.0,
            None => a,
        });
    }
    let (lo, hi) = angles.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(*x), b.max(*x)));
    let k = (-3..=3)
        .map(|k| k as f64 * 360.0)
        .filter(|k| tube.limits_deg.is_none_or(|(a, b)| lo + k >= a - 1e-6 && hi + k <= b + 1e-6))
        .min_by(|p, q| (angles[0] + p - near).abs().total_cmp(&(angles[0] + q - near).abs()))
        .ok_or_else(|| t!("plasma.tube_cut_off_travel", deg = format!("{:.0}", hi - lo)).to_string())?;
    let mut pts = Vec::with_capacity(line.len() + 1);
    for (i, ((p, n), a)) in line.iter().zip(&angles).enumerate() {
        let q = ToolpathPoint::xyz(*p - *n * depth, MotionType::Feed).with_rates(Some(feed), None).with_rotary(Some(a + k));
        pts.push(if i == 0 { q.with_role(MoveRole::Plunge) } else { q.with_role(MoveRole::Cut) });
    }
    let (p, n) = line[line.len() - 1];
    pts.push(ToolpathPoint::xyz(p + n * clear, MotionType::Rapid).with_role(MoveRole::Retract).with_rotary(Some(angles[angles.len() - 1] + k)));
    Ok(pts)
}

/// The scrap room beyond an end on `side` (to the end of the raw tube) [mm].
fn cut_off_room(end: &[DVec2], side: f64, span: Option<(f64, f64)>) -> f64 {
    let (a, b) = bounds(end);
    match span {
        Some((_, hi)) if side > 0.0 => hi - a.x,
        Some((lo, _)) => b.x - lo,
        None => 0.0,
    }
}

/// The end `lo`…`hi` along the axis (scrap on `side`) is the cut off `key`
/// names.
fn is_cut_off_contour(lo: f64, hi: f64, side: f64, key: &PlasmaContour, ax: &crate::cam::wrap::WrapAxis) -> bool {
    let at = ax.point + ax.dir * (0.5 * (lo + hi));
    !key.hole && key.normal.dot(ax.dir * side) > 0.99 && (at - key.at).length() < CONTOUR_MATCH_MM
}

/// Point of the round tube (part frame) at the unrolled `p`, `rho` from the axis.
fn rolled(ax: &crate::cam::wrap::WrapAxis, r_mid: f64, p: DVec2, rho: f64) -> DVec3 {
    ax.point_at(p.x, -p.y / r_mid, rho)
}

/// A round tube's path: every opening unrolled, planned like a hole in a
/// plate and rolled up again, the axis turning so that the torch stands
/// straight over each point.
fn round_tube_toolpath(
    job: &crate::cam::toolpath_job::ToolpathJobSpec,
    id: crate::scene::object_id::ToolpathId,
    brep: &std::path::Path,
    s: &PlasmaSettings,
    m: &PlasmaMaterial,
    tube: &PlasmaTube,
    t: RoundTube,
) -> Result<Toolpath, String> {
    m.fits(t.wall)?;
    let (ax, r) = (tube.axis, t.mid());
    let (mut holes, ends) = round_openings(brep, &ax, &t)?;
    let shaped = |e: &Vec<DVec2>| {
        let (a, b) = bounds(e);
        b.x - a.x > 0.1
    };
    let shaped_ends = ends.iter().filter(|e| shaped(e)).count();
    let mut offs = cut_off_ends(ends, tube.stock_span);
    let shaped_end = shaped_ends > offs.iter().filter(|o| shaped(&o.0)).count();
    if let Some(key) = s.contour {
        holes.retain(|c| is_round_contour(c, &key, &ax, r));
        offs.retain(|(e, side)| {
            let (a, b) = bounds(e);
            is_cut_off_contour(a.x, b.x, *side, &key, &ax)
        });
        if holes.is_empty() && offs.is_empty() {
            return Err(t!("plasma.contour_missing").into());
        }
    }
    // Into the axis' travel, a whole turn on where needed.
    for c in &mut holes {
        let (a, b) = bounds(&c.points);
        let k = turns_into(tube.limits_deg, (a.y / r).to_degrees(), (b.y / r).to_degrees())?;
        c.points.iter_mut().for_each(|p| p.y += k * std::f64::consts::TAU * r);
    }
    let (mut cuts, mut notes) = plan_cuts(&holes, s, m);
    // Cut off last, the part drops with the last one.
    let mut parted = 0;
    for (e, side) in &offs {
        let room = cut_off_room(e, *side, tube.stock_span);
        let Some(mut c) = cut_off_cut(e, *side, room, s, m) else { continue };
        let (a, b) = bounds(&c.cut);
        match turns_into(tube.limits_deg, (a.y / r).to_degrees(), (b.y / r).to_degrees()) {
            Ok(k) => {
                let dy = k * std::f64::consts::TAU * r;
                c.cut.iter_mut().for_each(|p| p.y += dy);
                c.pierce.y += dy;
                cuts.push(c);
                parted += 1;
            }
            Err(_) => notes.push(t!("plasma.tube_cut_off_travel", deg = format!("{:.0}", ((b.y - a.y) / r).to_degrees())).into()),
        }
    }
    if parted > 0 {
        notes.push(t!("plasma.tube_cut_off", n = parted).into());
    }
    if cuts.is_empty() {
        return Err(notes.first().cloned().unwrap_or_else(|| t!("plasma.tube_no_openings").into()));
    }
    let clearance = t.outer + job.clearance.max(1.0);
    let h = PlasmaHeights { cut_z: t.outer - t.wall - THROUGH_MM, clearance, between: clearance };
    let pts = rolled_points(cuts, &ax, r, t.outer, h);
    let mut tp = Toolpath::new(id, &format!("{} · {} · {}", t!("operations.kind.plasma"), t!("plasma.tube"), m.name), pts);
    tp.rotary = Some(ax);
    if shaped_end {
        notes.push(t!("plasma.tube_end_shape").into());
    }
    if let Some(c) = tube_jaw_conflict(brep, tube, s, m)? {
        notes.insert(0, tube_jaw_note(&c, tube.clamp_len));
    }
    tp.notes = notes;
    Ok(tp)
}

/// The path of `cuts`, unrolled at `r` about `ax`, rolled up on a mantle of
/// radius `outer`: the axis turns so that every point is on top.
fn rolled_points(mut cuts: Vec<PlasmaCut>, ax: &crate::cam::wrap::WrapAxis, r: f64, outer: f64, h: PlasmaHeights) -> Vec<ToolpathPoint> {
    // Steps so short that the chords stay on the tube.
    let step = |a: DVec2, b: DVec2| {
        crate::cam::wrap::densify_unrolled((a.x, a.y), (b.x, b.y), r, outer, 0.01).into_iter().map(|(x, y)| DVec2::new(x, y))
    };
    for c in &mut cuts {
        let (mut cut, mut speed) = (vec![c.cut[0]], vec![c.speed[0]]);
        for (w, v) in c.cut.windows(2).zip(c.speed.iter().skip(1)) {
            cut.extend(step(w[0], w[1]));
            speed.resize(cut.len(), *v);
        }
        (c.cut, c.speed) = (cut, speed);
        let mut over: Vec<DVec2> = c.overcut.first().copied().into_iter().collect();
        for w in c.overcut.windows(2) {
            over.extend(step(w[0], w[1]));
        }
        c.overcut = over;
    }
    let flat = cuts_points(&cuts, h, |p, z| DVec3::new(p.x, p.y, z));
    let mut pts: Vec<ToolpathPoint> = Vec::with_capacity(flat.len());
    let mut put = |q: DVec3, p: &ToolpathPoint| {
        pts.push(ToolpathPoint { position: rolled(ax, r, q.truncate(), q.z), ..p.clone() }.with_rotary(Some((q.y / r).to_degrees())));
    };
    for (i, p) in flat.iter().enumerate() {
        // Over to the next opening round the tube, not straight through it.
        if let Some(q) = i.checked_sub(1).map(|k| flat[k].position).filter(|_| p.role == MoveRole::RapidTraverse) {
            let n = ((p.position.y - q.y).abs() / r / TURN_STEP_DEG.to_radians()).ceil().max(1.0) as usize;
            for k in 1..n {
                put(q.lerp(p.position, k as f64 / n as f64), p);
            }
        }
        put(p.position, p);
    }
    pts
}

/// `c` (unrolled about `ax`, wall middle `r`) is the contour `key` names.
fn is_round_contour(c: &PlateContour, key: &PlasmaContour, ax: &crate::cam::wrap::WrapAxis, r: f64) -> bool {
    key.hole && (rolled(ax, r, c.centre(), r) - key.at).length() < CONTOUR_MATCH_MM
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
            sheet: Default::default(),
            torch_d: default_torch_d(),
            torch_len: default_torch_len(),
            tube: None,
            tube_program: TubeProgram::default(),
            post: crate::cam::nc_post::DEFAULT_PLASMA.into(),
            on_axis: false,
            part_thickness: None,
            contour: None,
            engrave: false,
            mount: None,
            wound: None,
            plates: Default::default(),
        }
    }
}

impl PlasmaSettings {
    /// The laser's own settings: narrow kerf, short leads, only really small
    /// holes slower, the beam off where the circle closes.
    pub fn laser() -> Self {
        Self {
            materials: vec![PlasmaMaterial::laser_example()],
            lead_in: 2.0,
            lead_out: 0.0,
            hole_diameter: 5.0,
            overcut: 0.0,
            torch_d: 80.0,
            torch_len: 300.0,
            ..Self::default()
        }
    }

    pub fn material(&self) -> Option<&PlasmaMaterial> {
        self.materials.get(self.active).or(self.materials.first())
    }

    /// What a path is made from, as text: changed, the path is outdated. (What
    /// only the program holds, such as the pierce delay, is read when it is
    /// written.)
    pub fn path_inputs(&self) -> String {
        let m = self.material().map(|m| (m.thickness, m.kerf, m.feed, m.cut_height, m.rules));
        let leads = (self.lead_in, self.lead_out, self.hole_diameter, self.hole_speed_pct, self.overcut);
        let engrave = self.material().and_then(|m| m.laser).map(|l| format!("|{:?}", (l.engrave.width, l.engrave.feed, l.engrave.height))).unwrap_or_default();
        format!("{m:?}|{leads:?}|{:?}{engrave}", (self.copies, self.web, self.common_cut))
    }

    /// The warning when the active cut chart line is for another thickness
    /// than `part` [mm]: feed, current and kerf are then wrong. Names a line
    /// that fits, when there is one.
    pub fn thickness_warning(&self, part: f64) -> Option<String> {
        let m = self.material().filter(|m| m.other_thickness(part))?;
        let mut out: String = t!(
            "plasma.chart_line_differs",
            part = format!("{part:.2}"),
            mat = format!("{:.2}", m.thickness),
            name = m.name.clone(),
            feed = format!("{:.0}", m.feed),
            kerf = format!("{:.2}", m.kerf)
        )
        .into();
        out.push(' ');
        out.push_str(&match self.materials.iter().find(|o| !o.other_thickness(part)) {
            Some(o) => t!("plasma.chart_line_fits", name = o.name.clone()).to_string(),
            None => t!("plasma.chart_line_missing", part = format!("{part:.2}")).to_string(),
        });
        Some(out)
    }

    /// Between nested parts [mm]: the web, at least room for a lead of one
    /// part without its pierce or kerf reaching the other.
    pub fn nest_gap(&self) -> f64 {
        let kerf = self.material().map_or(1.0, |m| m.kerf);
        self.web.max(self.lead_in.max(self.lead_out).max(0.0) + 1.5 * kerf)
    }

    /// Tip of the torch path → nozzle: the arc through the sheet (the part's
    /// thickness, not the one the material is for) plus the cut height of the
    /// active material [mm].
    pub fn arc_length(&self) -> f64 {
        self.material().map_or(6.0, |m| self.part_thickness.unwrap_or(m.thickness) + m.cut_height) + THROUGH_MM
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
#[derive(Debug, Clone, PartialEq)]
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
    /// Of a tube in the chuck: the rotary axis turns it up to the torch
    /// (false in plans saved before 2026-12-30: plan those again).
    #[serde(default)]
    pub tube: bool,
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
    /// A round tube's opening: `points` unrolled about this axis at this
    /// radius (the plane above is not used).
    round: Option<(crate::cam::wrap::WrapAxis, f64)>,
    /// A round tube's end, cut off the raw tube (`points` once round).
    cut_off: bool,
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
            key: PlasmaContour { at: origin + ux * m.x + uy * m.y, normal: ux.cross(uy), hole: c.is_hole(), tube: side.is_some() },
            label,
            origin,
            ux,
            uy,
            half_depth,
            points: c.points.clone(),
            round: None,
            cut_off: false,
        }
    }

    fn new_cut_off(lo: f64, hi: f64, side: f64, ax: &crate::cam::wrap::WrapAxis, wall: f64, r_mid: f64) -> Self {
        let x = 0.5 * (lo + hi);
        Self {
            key: PlasmaContour { at: ax.point + ax.dir * x, normal: ax.dir * side, hole: false, tube: true },
            label: t!("plasma.contour_cut_off", x = format!("{x:.1}")).into(),
            origin: DVec3::ZERO,
            ux: DVec3::X,
            uy: DVec3::Y,
            half_depth: wall * 0.5,
            points: vec![DVec2::new(lo, 0.0), DVec2::new(hi, 0.0)],
            round: Some((*ax, r_mid)),
            cut_off: true,
        }
    }

    fn new_round(c: &PlateContour, ax: &crate::cam::wrap::WrapAxis, t: &RoundTube) -> Self {
        let r = t.mid();
        let m = c.centre();
        let mut it = Self::new(c, DVec3::ZERO, DVec3::X, DVec3::Y, t.wall * 0.5, None);
        it.label = t!("plasma.contour_at", what = it.label, a = format!("{:.0}", (m.y / r).to_degrees())).into();
        it.key = PlasmaContour { at: rolled(ax, r, m, r), normal: ax.radial(-m.y / r), hole: true, tube: true };
        it.round = Some((*ax, r));
        it
    }

    /// A flat face (world centre `c`, normal `n`) is the top or underside of
    /// the plate this contour is cut from (not a pocket's floor in it).
    pub fn is_plate_face(&self, c: DVec3, n: DVec3) -> bool {
        self.round.is_none()
            && n.normalize_or_zero().dot(self.key.normal).abs() > 0.99
            && ((c - self.origin).dot(self.key.normal).abs() - self.half_depth).abs() < 0.05
    }

    /// How far a face (world centre `c`, normal `n`) lies from this contour
    /// when it is one of its walls: across the cut plane, within the
    /// thickness; 0 inside a hole (a bore's centre lies on its axis).
    pub fn face_distance(&self, c: DVec3, n: DVec3) -> Option<f64> {
        if let Some((ax, _)) = self.round.filter(|_| self.cut_off) {
            // The end face it makes; that of a mitre is slanted.
            let (lo, hi) = bounds(&self.points);
            let least = if hi.x - lo.x > 0.1 { 0.1 } else { 0.99 };
            if n.normalize_or_zero().dot(ax.dir).abs() < least {
                return None;
            }
            let u = (c - ax.point).dot(ax.dir);
            return Some((lo.x - u).max(u - hi.x).max(0.0));
        }
        if let Some((ax, r)) = self.round {
            let (u, phi, rho) = ax.cylindrical(c);
            if n.normalize_or_zero().dot(ax.radial(phi)).abs() > 0.5 || (rho - r).abs() > self.half_depth + 1.0 {
                return None;
            }
            let turn = std::f64::consts::TAU * r;
            let mid = 0.5 * (bounds(&self.points).0.y + bounds(&self.points).1.y);
            let y = -phi * r;
            let q = DVec2::new(u, y - ((y - mid) / turn).round() * turn);
            return Some(if polygon::contains(&self.points, q) { 0.0 } else { dist_to(&self.points, q) });
        }
        let normal = self.key.normal;
        if n.normalize_or_zero().dot(normal).abs() > 0.5 {
            return None;
        }
        let d = c - self.origin;
        if d.dot(normal).abs() > self.half_depth + 1.0 {
            return None;
        }
        let q = DVec2::new(d.dot(self.ux), d.dot(self.uy));
        if self.key.hole && polygon::contains(&self.points, q) {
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
        Some(PlasmaTube { axis, round: Some(t), .. }) => {
            let (holes, ends) = round_openings(brep, axis, t)?;
            for c in cutting_order(holes) {
                out.push(ContourItem::new_round(&c, axis, t));
            }
            for (e, side) in cut_off_ends(ends, tube.and_then(|x| x.stock_span)) {
                let (a, b) = bounds(&e);
                out.push(ContourItem::new_cut_off(a.x, b.x, side, axis, t.wall, t.mid()));
            }
        }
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
            let wall = tube.wall().unwrap_or(0.0);
            for c in flat_cut_offs(brep, tube)? {
                out.push(ContourItem::new_cut_off(c.lo, c.hi, c.side, &ax, wall, 0.0));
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
/// `lo`; `common` when they share their cuts (a kerf apart, common cuts
/// asked for and the outline straight on all four sides of its box), else a
/// web apart. `chain`: not a plain rectangle (corners rounded, chamfered or
/// notched) — the copies are cut one after the other, each without the
/// pieces an earlier neighbour has cut already.
#[derive(Debug, Clone, Copy)]
pub struct NestLayout {
    pub grid: NestGrid,
    pub lo: DVec2,
    pub common: bool,
    pub chain: bool,
}

impl NestLayout {
    pub fn of(contours: &[PlateContour], s: &PlasmaSettings, kerf: f64) -> Self {
        let n = s.copies.max(1) as usize;
        let rect = if s.common_cut { rectangular_outline(contours) } else { None };
        let chain = if s.common_cut && rect.is_none() { straight_sided_outline(contours, kerf) } else { None };
        let common = rect.or(chain);
        let (lo, hi) = common.unwrap_or_else(|| {
            contours.iter().filter(|c| !c.is_hole()).fold((DVec2::splat(f64::MAX), DVec2::splat(f64::MIN)), |(a, b), c| {
                let (l, h) = bounds(&c.points);
                (a.min(l), b.max(h))
            })
        });
        let gap = if common.is_some() { kerf } else { s.web.max(kerf) };
        Self { grid: NestGrid::for_copies(n, hi - lo, gap), lo, common: common.is_some(), chain: chain.is_some() }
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
    (a > 0.0 && (polygon::signed_area(&o.points).abs() - a).abs() <= a * 1e-3).then_some((lo, hi))
}

/// The part's outline lies on all four sides of its box along straight
/// pieces, together at least twice the kerf (and 1 mm) a side; between them
/// it may turn inwards (rounded, chamfered or notched corners, notches in a
/// side): copies a kerf apart share those pieces.
fn straight_sided_outline(contours: &[PlateContour], kerf: f64) -> Option<(DVec2, DVec2)> {
    let mut outlines = contours.iter().filter(|c| !c.is_hole());
    let o = outlines.next()?;
    if outlines.next().is_some() {
        return None;
    }
    let (lo, hi) = bounds(&o.points);
    if (hi - lo).min_element() <= 0.0 {
        return None;
    }
    let least = (2.0 * kerf).max(1.0);
    let sides = side_runs(&o.points, lo, hi, SIDE_TOL);
    sides.iter().all(|runs| runs.iter().map(|(a, b)| b - a).sum::<f64>() >= least).then_some((lo, hi))
}

/// How close to a side of the box a point counts as on it [mm].
const SIDE_TOL: f64 = 0.01;

/// The pieces of a closed ring on the sides of the box `lo`–`hi`, as
/// intervals along each side: left and right in Y, bottom and top in X
/// (order: left, right, bottom, top).
fn side_runs(ring: &[DVec2], lo: DVec2, hi: DVec2, tol: f64) -> [Vec<(f64, f64)>; 4] {
    let mut runs: [Vec<(f64, f64)>; 4] = Default::default();
    for w in ring.windows(2) {
        let (a, b) = (w[0], w[1]);
        if a.distance(b) < 1e-9 {
            continue;
        }
        let iv = |u: f64, v: f64| (u.min(v), u.max(v));
        if (a.x - lo.x).abs() <= tol && (b.x - lo.x).abs() <= tol {
            runs[0].push(iv(a.y, b.y));
        } else if (a.x - hi.x).abs() <= tol && (b.x - hi.x).abs() <= tol {
            runs[1].push(iv(a.y, b.y));
        } else if (a.y - lo.y).abs() <= tol && (b.y - lo.y).abs() <= tol {
            runs[2].push(iv(a.x, b.x));
        } else if (a.y - hi.y).abs() <= tol && (b.y - hi.y).abs() <= tol {
            runs[3].push(iv(a.x, b.x));
        }
    }
    runs
}

/// Common cuts of copies whose outline is no plain rectangle: the torch
/// path (the outline half a kerf out) of every copy, row by row; what an
/// earlier neighbour (left, below) has cut along their common side is left
/// out. The first copy is one closed cut, led in from the scrap outside the
/// block; the pieces of the others begin and end in the kerf already cut.
/// The scrap between four corners falls when its last corner is cut.
fn chain_cuts(outline: &PlateContour, layout: &NestLayout, n: usize, s: &PlasmaSettings, m: &PlasmaMaterial) -> (Vec<PlasmaCut>, Vec<String>) {
    let k = m.kerf;
    let half = 0.5 * k;
    let mut ring: Vec<(f64, f64)> = outline.points[..outline.points.len() - 1].iter().map(|p| (p.x, p.y)).collect();
    if polygon::signed_area(&ring) < 0.0 {
        ring.reverse();
    }
    let Some(mut path) = crate::cam::toolpath_gen::adaptive::offset(&[ring], half, true)
        .into_iter()
        .max_by(|a, b| polygon::signed_area(a).abs().total_cmp(&polygon::signed_area(b).abs()))
        .filter(|r| r.len() >= 3)
        .map(|r| r.into_iter().map(|(x, y)| DVec2::new(x, y)).collect::<Vec<_>>())
    else {
        return (Vec::new(), vec![t!("plasma.no_contour").into()]);
    };
    // Clockwise: the scrap on the left.
    if polygon::signed_area(&path) > 0.0 {
        path.reverse();
    }
    let grid = layout.grid;
    let size = grid.pitch - DVec2::splat(k);
    let (lo, hi) = (layout.lo - DVec2::splat(half), layout.lo + size + DVec2::splat(half));
    let mut closed = path.clone();
    closed.push(path[0]);
    // What the neighbour on the left cut on its right side, and the one
    // below on its top (the same shape: the same intervals).
    let [_, right, _, top] = side_runs(&closed, lo, hi, SIDE_TOL);
    let covered = |iv: &[(f64, f64)], u: f64| iv.iter().any(|(a, b)| u >= a - 1e-9 && u <= b + 1e-9);
    let mut cuts = Vec::new();
    let mut notes = Vec::new();
    for i in 0..n {
        let d = grid.offset(i);
        let (c, r) = (i % grid.cols, i / grid.cols);
        let lo_i = lo + d;
        if c == 0 && r == 0 {
            // Leads only outside the other copies' boxes.
            let others: Vec<(DVec2, DVec2)> = (1..n).map(|j| (lo + grid.offset(j), hi + grid.offset(j))).collect();
            let free = |p: DVec2, r: f64| others.iter().all(|(a, b)| {
                let q = p.clamp(*a, *b);
                q.distance(p) >= r
            });
            let ring_i: Vec<DVec2> = path.iter().map(|p| *p + d).collect();
            match cut_ring(ring_i, false, None, size.max_element(), s, m, Some(&free)) {
                Ok(cut) => cuts.push(cut),
                Err(e) => notes.push(e),
            }
            continue;
        }
        // The ring of this copy, split where an earlier neighbour's piece
        // begins or ends on the common side.
        let mut pts: Vec<DVec2> = Vec::new();
        for w in closed.windows(2) {
            let (a, b) = (w[0] + d, w[1] + d);
            pts.push(a);
            let on_left = c > 0 && (a.x - lo_i.x).abs() <= SIDE_TOL && (b.x - lo_i.x).abs() <= SIDE_TOL;
            let on_bottom = r > 0 && (a.y - lo_i.y).abs() <= SIDE_TOL && (b.y - lo_i.y).abs() <= SIDE_TOL;
            let cuts_at: Vec<f64> = if on_left {
                right.iter().flat_map(|(u, v)| [u + d.y, v + d.y]).filter(|y| (y - a.y) * (y - b.y) < 0.0).collect()
            } else if on_bottom {
                top.iter().flat_map(|(u, v)| [u + d.x, v + d.x]).filter(|x| (x - a.x) * (x - b.x) < 0.0).collect()
            } else {
                Vec::new()
            };
            let mut ts: Vec<f64> = cuts_at
                .iter()
                .map(|v| if on_left { (v - a.y) / (b.y - a.y) } else { (v - a.x) / (b.x - a.x) })
                .collect();
            ts.sort_by(f64::total_cmp);
            pts.extend(ts.into_iter().map(|t| a.lerp(b, t)));
        }
        let np = pts.len();
        // Segment j (pts[j] → pts[j+1]) already cut by the neighbour?
        let done: Vec<bool> = (0..np)
            .map(|j| {
                let (a, b) = (pts[j], pts[(j + 1) % np]);
                let mid = a.lerp(b, 0.5);
                let left = c > 0
                    && (a.x - lo_i.x).abs() <= SIDE_TOL
                    && (b.x - lo_i.x).abs() <= SIDE_TOL
                    && covered(&right, mid.y - d.y);
                let bottom = r > 0
                    && (a.y - lo_i.y).abs() <= SIDE_TOL
                    && (b.y - lo_i.y).abs() <= SIDE_TOL
                    && covered(&top, mid.x - d.x);
                left || bottom
            })
            .collect();
        let Some(first) = (0..np).find(|&j| done[j]) else {
            notes.push(t!("plasma.no_contour").into());
            continue;
        };
        // The pieces still to cut, from kerf to kerf.
        let mut piece: Vec<DVec2> = Vec::new();
        for step in 1..=np {
            let j = (first + step) % np;
            if done[j] {
                if piece.len() >= 2 {
                    cuts.push(open_cut(std::mem::take(&mut piece), m));
                }
                piece.clear();
                continue;
            }
            if piece.is_empty() {
                piece.push(pts[j]);
            }
            piece.push(pts[(j + 1) % np]);
        }
        if piece.len() >= 2 {
            cuts.push(open_cut(piece, m));
        }
    }
    (cuts, notes)
}

/// An open piece of a common cut: pierced where it begins (in the kerf of
/// an earlier cut), no leads.
fn open_cut(mut cut: Vec<DVec2>, m: &PlasmaMaterial) -> PlasmaCut {
    cut.dedup_by(|a, b| a.distance(*b) < 1e-9);
    let pierce = cut[0];
    let close = perimeter(&cut);
    let (cut, speed) = m.rules.apply(cut, close, m.kerf);
    PlasmaCut { pierce, cut, speed, overcut: Vec::new(), feed: m.feed, hole: false, small_hole: false }
}

/// The cuts for `s.copies` copies of the part, of the contours `keep` takes
/// (the layout of the copies from all of them — the whole part): without
/// common cuts every copy on its own, `s.web` apart; with them (rectangular
/// parts) the copies a kerf apart, the holes first, then the lines between
/// the parts from edge to edge (pierced in the scrap outside), the frame
/// round the block last.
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
    if layout.chain {
        let outline = contours.iter().find(|c| !c.is_hole()).expect("outline");
        let (more_cuts, more) = chain_cuts(outline, &layout, n, s, m);
        cuts.extend(more_cuts);
        notes.extend(more);
        return (cuts, notes);
    }
    let (cols, full, rest) = (grid.cols, n / grid.cols, n % grid.cols);
    let rows = grid.rows;
    let p = grid.pitch;
    let lead = s.lead_in.max(k);
    let line = |a: DVec2, b: DVec2| {
        let dir = (b - a).normalize_or_zero();
        let pierce = a - dir * lead;
        let (cut, speed) = m.rules.apply(vec![pierce, a, b], pierce.distance(b), k);
        PlasmaCut { pierce, cut, speed, overcut: Vec::new(), feed: m.feed, hole: false, small_hole: false }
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
    /// Per point of `cut`: the speed of the move ending there, as a share of
    /// `feed` ([`CutRules`]).
    pub speed: Vec<f64>,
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

/// How many other plates each plate lies in the openings of: cut from the
/// highest number down, a part nested in an opening goes first (after the
/// opening it would fall with the scrap).
pub fn opening_depths(plates: &[Vec<PlateContour>]) -> Vec<usize> {
    plates
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let Some(q) = p.iter().find(|c| !c.is_hole()).map(|c| c.points[0]) else { return 0 };
            let within = |o: &Vec<PlateContour>| o.iter().any(|c| c.is_hole() && polygon::contains(&c.points, q));
            plates.iter().enumerate().filter(|(j, o)| *j != i && within(o)).count()
        })
        .collect()
}

/// The contours of a plate from the polylines of its section at half
/// thickness: chained into closed loops, nesting depth from containment.
pub fn plate_contours(polylines: &[Vec<DVec2>]) -> Vec<PlateContour> {
    let loops = chain_loops(polylines, 0.05, |a, b| a.distance(b));
    let n = loops.len();
    let areas: Vec<f64> = loops.iter().map(|l| polygon::signed_area(l).abs()).collect();
    let depth: Vec<usize> = (0..n)
        .map(|i| {
            let p = loops[i][0];
            (0..n).filter(|&j| j != i && areas[j] > areas[i] && polygon::contains(&loops[j], p)).count()
        })
        .collect();
    loops.into_iter().zip(depth).map(|(points, depth)| PlateContour { points, depth }).collect()
}

/// Polylines chained end to end into closed loops (ends within `tol`).
fn chain_loops<P: Copy>(polylines: &[Vec<P>], tol: f64, dist: impl Fn(P, P) -> f64) -> Vec<Vec<P>> {
    let mut open: Vec<Vec<P>> = Vec::new();
    let mut loops = Vec::new();
    for p in polylines.iter().filter(|p| p.len() >= 2) {
        if p.len() >= 4 && dist(p[0], *p.last().unwrap()) <= tol {
            let mut l = p.clone();
            *l.last_mut().unwrap() = l[0];
            loops.push(l);
        } else {
            open.push(p.clone());
        }
    }
    while let Some(mut chain) = open.pop() {
        loop {
            if chain.len() >= 4 && dist(chain[0], *chain.last().unwrap()) <= tol {
                *chain.last_mut().unwrap() = chain[0];
                loops.push(chain);
                break;
            }
            let tip = *chain.last().unwrap();
            let Some((k, rev)) = open.iter().enumerate().find_map(|(k, q)| {
                if dist(q[0], tip) <= tol {
                    Some((k, false))
                } else if dist(*q.last().unwrap(), tip) <= tol {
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
    if polygon::signed_area(&ring) < 0.0 {
        ring.reverse();
    }
    let delta = if hole { -half } else { half };
    let rings = crate::cam::toolpath_gen::adaptive::offset(&[ring], delta, true);
    let Some(path) = rings
        .into_iter()
        .max_by(|a, b| polygon::signed_area(a).abs().total_cmp(&polygon::signed_area(b).abs()))
        .filter(|r| r.len() >= 3)
        .map(|r| r.into_iter().map(|(x, y)| DVec2::new(x, y)).collect::<Vec<_>>())
    else {
        return Err(t!("plasma.hole_too_small", d = format!("{size:.2}"), kerf = format!("{:.2}", m.kerf)).into());
    };
    cut_ring(path, hole, is_round(&c.points).then_some(c.points.as_slice()), size, s, m, None)
}

/// May the torch, its middle at a point, cut with its edge this far away [mm]?
pub(crate) type Free<'a> = &'a dyn Fn(DVec2, f64) -> bool;

/// The cut along the torch path `path` (a ring, not closed): direction, start,
/// leads. `round`: the points of a round contour. `free`: leads only where it
/// says so (other parts about), else on the longest straight piece.
pub(crate) fn cut_ring(
    mut path: Vec<DVec2>,
    hole: bool,
    round: Option<&[DVec2]>,
    size: f64,
    s: &PlasmaSettings,
    m: &PlasmaMaterial,
    free: Option<Free>,
) -> Result<PlasmaCut, String> {
    // Outlines clockwise, holes counter-clockwise: scrap on the left.
    let ccw = polygon::signed_area(&path) > 0.0;
    if hole != ccw {
        path.reverse();
    }
    // Start: middle of the longest segment (lead-in on a straight piece).
    let n = path.len();
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| path[b].distance(path[(b + 1) % n]).total_cmp(&path[a].distance(path[(a + 1) % n])));
    let mut s = std::borrow::Cow::Borrowed(s);
    let (mut k, mut at) = (order[0], 0.5);
    if let Some(free) = free {
        let half = 0.5 * m.kerf - 0.05;
        let found = [1.0, 0.6, 0.3, 0.0].into_iter().find_map(|f| {
            let (r, q) = (s.lead_in.max(0.0) * f, s.lead_out.max(0.0) * f);
            order.iter().take(60).find_map(|&k| {
                let (a, b) = (path[k], path[(k + 1) % n]);
                let t = (b - a).normalize_or_zero();
                [0.5, 0.25, 0.75, 0.1, 0.9].into_iter().find(|x| {
                    let start = a.lerp(b, *x);
                    let into = quarter_arc_in(start, t, r);
                    (f == 0.0 || free(into[0], 0.9 * m.kerf))
                        && into.iter().chain(&quarter_arc_out(start, t, q)).all(|p| free(*p, half))
                })
                .map(|x| (k, x, r, q))
            })
        });
        let (r, q);
        (k, at, r, q) = found.unwrap_or((order[0], 0.5, 0.0, 0.0));
        let s = s.to_mut();
        (s.lead_in, s.lead_out) = (r, q);
    }
    let s = s.as_ref();
    let start = path[k].lerp(path[(k + 1) % n], at);
    let mut contour = vec![start];
    contour.extend((1..=n).map(|j| path[(k + j) % n]));
    contour.push(start);
    contour.dedup_by(|a, b| a.distance(*b) < 1e-9);

    let tangent = (contour[1] - start).normalize_or_zero();
    let small = hole && size <= s.hole_diameter + 1e-9 && round.is_some();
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
    } else if let Some(points) = round.filter(|_| hole) {
        // A small round hole: pierced in its middle, a half circle onto the
        // contour (it meets it along the cut).
        let mid = points[..points.len() - 1].iter().copied().sum::<DVec2>() / (points.len() - 1) as f64;
        let arc = half_circle_in(mid, start, tangent);
        if polygon::contains(poly, arc[0]) && dist_to(poly, arc[0]) >= m.kerf && arc[..arc.len() - 1].iter().all(|q| polygon::contains(poly, *q)) {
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
    let close = perimeter(&cut);
    let mut overcut = Vec::new();
    if small {
        overcut = along(&contour, s.overcut.max(0.0).min(perimeter(&contour) * 0.5));
    } else if s.lead_out > 0.0 {
        let end_t = (start - contour[contour.len() - 2]).normalize_or_zero();
        let mut r = if hole { s.lead_out.min(size * 0.25) } else { s.lead_out };
        // In a hole the lead-out stays in it (into the scrap), else none.
        if hole {
            while r > 0.2 && !quarter_arc_out(start, end_t, r).iter().skip(1).all(|p| polygon::contains(poly, *p)) {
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
    let (cut, speed) = if small {
        let n = cut.len();
        (cut, vec![1.0; n])
    } else {
        m.rules.apply(cut, close, m.kerf)
    };
    Ok(PlasmaCut { pierce, cut, speed, overcut, feed, hole, small_hole: small })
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
    polygon::contains(poly, p) && dist_to(poly, p) >= kerf && arc[..arc.len() - 1].iter().all(|q| polygon::contains(poly, *q))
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

pub(crate) fn perimeter(p: &[DVec2]) -> f64 {
    p.windows(2).map(|w| w[0].distance(w[1])).sum()
}

pub(crate) fn bounds(p: &[DVec2]) -> (DVec2, DVec2) {
    p.iter().fold((DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)), |(lo, hi), q| (lo.min(*q), hi.max(*q)))
}

pub(crate) fn dist_to(poly: &[DVec2], p: DVec2) -> f64 {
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
    /// The torch "tip" while cutting: below the plate underside, so the
    /// simulation cuts through.
    pub cut_z: f64,
    /// Travel height.
    pub clearance: f64,
    /// Height of the way from one cut to the next: the travel height, or an
    /// engraving's ([`between_lines`]).
    pub between: f64,
}

/// Up to this far over the path [mm] the head stays down between two lines
/// of an engraving: the program moves no Z there.
const STAY_DOWN_MM: f64 = 0.5;

/// Height of the way between two lines of an engraving on `surface` (round:
/// its radius, `round`): the nozzle stands over the material anyway, so it
/// stays there; just clear of the surface for the picture and the check. Up
/// to `clearance` only where the stock stands higher (`free`: it does not).
fn between_lines(surface: f64, round: bool, free: bool, clearance: f64) -> f64 {
    // Round the bar in steps of TURN_STEP_DEG: their chords stay outside.
    let sag = if round { surface * (1.0 - (0.5 * TURN_STEP_DEG).to_radians().cos()) } else { 0.0 };
    let over = 0.1 + sag;
    if free && over + ENGRAVE_DEPTH_MM < STAY_DOWN_MM { surface + over } else { clearance }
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
    for (i, c) in cuts.iter().enumerate() {
        let from = if i == 0 { h.clearance } else { h.between };
        pts.push(ToolpathPoint::xyz(at(c.pierce, from), MotionType::Rapid).with_role(MoveRole::RapidTraverse));
        pts.push(ToolpathPoint::xyz(at(c.pierce, h.cut_z), MotionType::Feed).with_role(MoveRole::Plunge).with_rates(Some(c.feed * c.speed.first().copied().unwrap_or(1.0)), None));
        for (p, v) in c.cut.iter().zip(&c.speed).skip(1) {
            pts.push(ToolpathPoint::xyz(at(*p, h.cut_z), MotionType::Feed).with_role(MoveRole::Cut).with_rates(Some(c.feed * v), None));
        }
        for p in c.overcut.iter().skip(1) {
            pts.push(ToolpathPoint::xyz(at(*p, h.cut_z), MotionType::Feed).with_role(MoveRole::Link).with_rates(Some(c.feed), None));
        }
        let last = c.overcut.last().or(c.cut.last()).copied().unwrap_or(c.pierce);
        let to = if i + 1 == cuts.len() { h.clearance } else { h.between };
        pts.push(ToolpathPoint::xyz(at(last, to), MotionType::Rapid).with_role(MoveRole::Retract));
    }
    pts
}

/// The program for QtPlasmaC from plasma toolpaths (world points, written
/// in the program frame by `to_program`): no Z, torch on at each pierce,
/// small holes with reduced velocity and THC off, the material as a magic
/// comment.
/// A tube path turns the rotary axis: `tube` says how; the points are
/// written where they are on the machine ([`machine_position`]). Cuts that
/// turn it run with inverse time (G93), so that the feed holds on the tube's
/// surface. In the tube mode: [`tube_mode_program`].
pub fn qtplasmac_program(
    paths: &[&Toolpath],
    m: &PlasmaMaterial,
    to_program: impl Fn(DVec3) -> DVec3,
    title: &str,
    tube: Option<TubeOut>,
) -> String {
    if let Some(t) = tube.filter(|t| t.mode == TubeProgram::TubeMode) {
        return tube_mode_program(paths, m, to_program, title, &t);
    }
    let mut o = String::new();
    let f = |v: f64| format!("{v:.3}");
    let xy = |p: DVec3| {
        let q = to_program(p);
        format!("X{} Y{}", f(q.x), f(q.y))
    };
    o += &format!("({})\n", sanitize(title));
    let laser = m.laser.is_some();
    o += &format!("(CAMbene {} - QtPlasmaC - {})\n", if laser { "Laser" } else { "Plasma" }, sanitize(&m.name));
    if let Some(l) = &m.laser {
        o += &format!("({})\n", sanitize(&l.header()));
    }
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
            // An engraving that stays down between its lines turns nothing
            // against the head: only the ways between the lines count.
            let engraved = tube.is_some_and(|t| t.engraved.is_some());
            let ways = if engraved { &tp.points[1..tp.points.len() - 1] } else { &tp.points[..] };
            let high = ways.iter().map(dist).reduce(f64::max)?;
            Some(high - top).filter(|h| !engraved || *h > STAY_DOWN_MM)
        })
        .reduce(f64::max)
    {
        let axis = tube.map_or("A", |t| t.letter).to_string();
        o += &format!("({})\n", sanitize(&t!("plasma.nc_tube_safe_height", h = f(need.ceil()), axis = axis)));
    }
    o += modes(laser);
    o += "M68 E3 Q0\n";
    o += "F#<_hal[plasmac.cut-feed-rate]>\n";
    let mut torch = false;
    // Velocity now [% of the cut feed]; below 100 the THC is off.
    let mut now = 100.0;
    let mut velocity = |p: &ToolpathPoint| -> String {
        let pct = p.feed_rate.map_or(100.0, |v| (v / m.feed * 100.0).round().min(100.0));
        let was = std::mem::replace(&mut now, pct);
        match (was < 99.5, pct < 99.5) {
            _ if was == pct => String::new(),
            // The laser's distance sensor does not depend on the speed: its
            // height control stays on.
            (false, true) if !laser => format!("M67 E3 Q{pct:.0}\nM62 P2\n"),
            (_, true) => format!("M67 E3 Q{pct:.0}\n"),
            _ if laser => "M67 E3 Q0\n".into(),
            _ => "M67 E3 Q0\nM63 P2\n".into(),
        }
    };
    let all: Vec<(ToolpathPoint, Option<f64>)> = paths
        .iter()
        .flat_map(|tp| tp.points.iter().map(move |p| (ToolpathPoint { position: machine_position(tp, p), ..p.clone() }, p.rotary_deg)))
        .collect();
    // A turn of a tube path (torch standing still, the axis in steps): only
    // its end — one G0 of the rotary axis.
    let still: Vec<(ToolpathPoint, Option<f64>)> = all
        .iter()
        .enumerate()
        .filter(|(i, (p, _))| {
            let still = |q: &ToolpathPoint| q.role == MoveRole::RapidTraverse && q.position.distance(p.position) < 1e-6;
            !(still(p) && all.get(i + 1).is_some_and(|(n, _)| still(n)))
        })
        .map(|(_, x)| x.clone())
        .collect();
    let pts = straight_rapids(still);
    let mut a_now: Option<f64> = None;
    let mut inverse = false;
    // A cut's line: with the rotary axis where it turns.
    let cut_line = |from: &ToolpathPoint, p: &ToolpathPoint, a: Option<f64>, a_now: &mut Option<f64>, inverse: &mut bool| -> String {
        if let (Some(t), Some(a), Some(n)) = (tube, a, *a_now) {
            if (a - n).abs() > 1e-9 {
                *a_now = Some(a);
                let mode = if *inverse { "" } else { "G93\n" };
                *inverse = true;
                return format!("{mode}G1 {} {} F[{}]\n", xy(p.position), t.word(a), f(t.inverse_time(from.position, n, p.position, a, m.feed)));
            }
        }
        format!("{}G1 {}\n", leave_inverse(inverse), xy(p.position))
    };
    for (i, (p, a)) in pts.iter().enumerate() {
        // A side of a tube: turned up before the travel to its first cut
        // (the torch is off there).
        if let (Some(a), Some(t), false) = (*a, tube, matches!(p.role, MoveRole::Cut | MoveRole::Link)) {
            if a_now.is_none_or(|n| (n - a).abs() > 1e-9) && !torch {
                o += &format!("G0 {}\n", t.word(a));
                a_now = Some(a);
            }
        }
        let from = &pts[i.saturating_sub(1)].0;
        match p.role {
            MoveRole::Plunge => {
                // Pierce here: velocity of the cut that follows.
                o += &velocity(p);
                o += "M3 $0 S1\n";
                torch = true;
            }
            MoveRole::Cut => {
                o += &velocity(p);
                o += &cut_line(from, p, *a, &mut a_now, &mut inverse);
            }
            MoveRole::Link => {
                if torch {
                    o += "M5 $0\n";
                    torch = false;
                }
                o += &cut_line(from, p, *a, &mut a_now, &mut inverse);
            }
            MoveRole::Retract => {
                if torch {
                    o += "M5 $0\n";
                    torch = false;
                }
                o += leave_inverse(&mut inverse);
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
    if now < 99.5 && !laser {
        o += "M63 P2\n";
    }
    o += "M68 E3 Q0\nM5 $-1\nM2\n";
    o
}

/// Modes at the start. The laser's path is blended closer: its kerf is only
/// a few tenths wide.
fn modes(laser: bool) -> &'static str {
    if laser { "G21 G40 G49 G64 P0.05 G80 G90 G92.1 G94 G97\n" } else { "G21 G40 G49 G64 P0.1 G80 G90 G92.1 G94 G97\n" }
}

/// Back from inverse time to the cut feed of the material.
fn leave_inverse(inverse: &mut bool) -> &'static str {
    if std::mem::take(inverse) { "G94\nF#<_hal[plasmac.cut-feed-rate]>\n" } else { "" }
}

/// How a tube's program turns the rotary axis.
#[derive(Debug, Clone, Copy)]
pub struct TubeOut<'a> {
    /// Letter of the axis.
    pub letter: &'a str,
    /// The control turns against the right-hand rule: the program angle
    /// negated.
    pub reversed: bool,
    /// The tube on it (`None`: unknown, the paths alone).
    pub tube: Option<&'a PlasmaTube>,
    pub mode: TubeProgram,
    /// The paths engrave round this axis: they run [`ENGRAVE_DEPTH_MM`] below
    /// the surface instead of under the wall.
    pub engraved: Option<crate::cam::wrap::WrapAxis>,
}

impl TubeOut<'_> {
    fn word(&self, a: f64) -> String {
        format!("{}{:.3}", self.letter, if self.reversed { -a } else { a } + 0.0)
    }

    /// F under G93 [1/min] of a move from the machine position `from` (A at
    /// `a0` [deg]) to `to` (`a1`): `feed` on the tube's surface — the spots
    /// under the torch, the wall plus the run-through above the path, in
    /// the part.
    fn inverse_time(&self, from: DVec3, a0: f64, to: DVec3, a1: f64, feed: f64) -> f64 {
        let tube = self.tube.map(|t| (t.axis, t.wall().unwrap_or(0.0) + THROUGH_MM));
        let len = match self.engraved.map(|ax| (ax, ENGRAVE_DEPTH_MM)).or(tube) {
            Some((axis, below)) => {
                let up = DVec3::Z * below;
                let back = |p: DVec3, a: f64| glam::DQuat::from_axis_angle(axis.dir, -a.to_radians()) * (p + up - axis.point);
                // On a corner the spot stands while A turns: the torch's
                // own way on the machine then.
                back(to, a1).distance(back(from, a0)).max((to - from).length())
            }
            None => (to - from).truncate().length(),
        };
        feed / len.max(1e-4)
    }
}

/// Rapids at one height in steps (5° each round a tube) as one move.
fn straight_rapids(pts: Vec<(ToolpathPoint, Option<f64>)>) -> Vec<(ToolpathPoint, Option<f64>)> {
    let v = |x: &(ToolpathPoint, Option<f64>)| x.0.position.extend(x.1.unwrap_or(0.0));
    let mut out: Vec<(ToolpathPoint, Option<f64>)> = Vec::with_capacity(pts.len());
    for (i, x) in pts.iter().enumerate() {
        if x.0.role == MoveRole::RapidTraverse {
            if let (Some(p), Some(n)) = (out.last(), pts.get(i + 1).filter(|n| n.0.role == MoveRole::RapidTraverse)) {
                let (d, e) = (v(x) - v(p), v(n) - v(x));
                let (l, k) = (d.length(), e.length());
                if l > 1e-9 && k > 1e-9 && (d / l - e / k).length() < 1e-6 {
                    continue;
                }
            }
        }
        out.push(x.clone());
    }
    out
}

/// Over the tube [mm]: where the probing starts, and how far below the
/// computed surface it may look for it.
const PROBE_ABOVE_MM: f64 = 5.0;
const PROBE_BELOW_MM: f64 = 5.0;
/// An engraving is probed again this far from the last probing [mm]: its many
/// short lines would take far longer to probe than to burn.
const PROBE_AGAIN_MM: f64 = 10.0;
/// Feed of the probing [mm/min].
const PROBE_FEED: f64 = 300.0;

/// The program for QtPlasmaC's tube mode (`#<tube-cut>=1`, LinuxCNC 2.10 and
/// later): QtPlasmaC moves no Z there, it only switches the arc and waits for
/// the pierce. So the program probes the surface at each pierce (G38.2, the
/// torch's float switch over `plasmac.probe-out`) and holds pierce and cut
/// height from the chart over it. The THC stays off.
/// The magic comment is written with a hyphen: the filter knows no other
/// spelling (the manual's `tube_cut` does nothing). The filter also wants a
/// travel in X/Y before each M3 that it sees with its own Z handling on:
/// hence `#<keep-z-motion>` around it.
fn tube_mode_program(paths: &[&Toolpath], m: &PlasmaMaterial, to_program: impl Fn(DVec3) -> DVec3, title: &str, t: &TubeOut) -> String {
    let f = |v: f64| format!("{:.3}", (v * 1000.0).round() / 1000.0 + 0.0);
    let mut o = String::new();
    let say = |o: &mut String, s: &str| *o += &format!("({})\n", sanitize(s));
    say(&mut o, title);
    say(&mut o, &format!("CAMbene {} - QtPlasmaC - {}", if m.laser.is_some() { "Laser" } else { "Plasma" }, m.name));
    if let Some(l) = &m.laser {
        say(&mut o, &l.header());
    }
    say(&mut o, &t!("plasma.nc_tube_mode"));
    say(&mut o, &t!("plasma.nc_tube_probe"));
    say(&mut o, &t!("plasma.nc_tube_dry_run"));
    o += "#<tube-cut>=1\n";
    o += &format!(
        "(o=0, nu=1000000, na={}, ph={}, pd={}, ch={}, fr={}, kw={}, th=0{})\n",
        sanitize(&m.name).replace(',', " "),
        f(m.pierce_height),
        f(m.pierce_delay),
        f(m.cut_height),
        f(m.feed),
        f(m.kerf),
        if m.amps > 0.0 { format!(", ca={}", f(m.amps)) } else { String::new() }
    );
    o += modes(m.laser.is_some());
    // Without the tube mode nothing here may move: 2.9 has no such pin (the
    // control stops with an error there). The preview reads no pins.
    o += "o100 if [#<_task> EQ 1]\no101 if [#<_hal[plasmac.tube-cut]> NE 1]\n";
    o += &format!("(MSG, {})\n", sanitize(&t!("plasma.nc_tube_mode_off")));
    o += "M2\no101 endif\no100 endif\n";
    o += "M64 P2\nM68 E3 Q0\n";
    o += "G53 G0 Z[#<_ini[axis_z]max_limit>-5.000]\n";
    // The nozzle stands an arc's length over the path.
    let below = match t.engraved {
        Some(_) => ENGRAVE_DEPTH_MM,
        None => t.tube.and_then(|t| t.wall()).unwrap_or(m.thickness) + THROUGH_MM,
    };
    let arc = below + m.cut_height;
    let pts = straight_rapids(
        paths
            .iter()
            .flat_map(|tp| tp.points.iter().map(move |p| (ToolpathPoint { position: machine_position(tp, p), ..p.clone() }, p.rotary_deg)))
            .collect(),
    );
    let nozzle = |p: &ToolpathPoint| to_program(p.position + DVec3::Z * arc);
    let travel = |q: DVec3, a: Option<f64>| {
        let a = a.map(|a| format!(" {}", t.word(a))).unwrap_or_default();
        format!("#<keep-z-motion>=0\nG0 X{} Y{}{a}\n#<keep-z-motion>=1\n", f(q.x), f(q.y))
    };
    let mut torch = false;
    let mut inverse = false;
    // Where the torch stands: at first at the top of Z, nowhere in X/Y.
    let mut z_now = f64::INFINITY;
    let mut at: Option<(DVec3, f64, DVec3)> = None;
    // Height of the path at the pierce (machine), and how far above it the
    // cut was last told to stand: the corners of a square tube's cut off.
    let (mut z_pierce, mut dz_now) = (0.0, 0.0);
    // A travel since the last M5 (the filter's condition for the next M3).
    let mut travelled = false;
    // Where an engraving's surface was probed last (part frame).
    let mut probed: Option<DVec3> = None;
    // Lines of an engraving close together share one probing.
    let shares = |probed: Option<DVec3>, p: &ToolpathPoint| t.engraved.is_some() && probed.is_some_and(|b| b.distance(p.position) <= PROBE_AGAIN_MM);
    let above = |surface: f64| surface + PROBE_ABOVE_MM.max(m.pierce_height);
    // Between two lines of an engraving: the nozzle stayed at its height, or
    // stands ready to probe.
    let (mut stayed, mut ready) = (false, false);
    let mut n = 110;
    for (i, (p, a)) in pts.iter().enumerate() {
        let q = nozzle(p);
        let angle = a.unwrap_or(0.0);
        match p.role {
            MoveRole::Plunge => {
                if !travelled {
                    o += &travel(q, *a);
                }
                let near = shares(probed, p);
                let surface = t.tube.filter(|_| t.engraved.is_none()).and_then(|t| {
                    let up = t.axis.point + DVec3::Z * t.surface_at(angle)?;
                    Some(to_program(up).z)
                });
                let surface = surface.unwrap_or(q.z - m.cut_height);
                let feed = p.feed_rate.unwrap_or(m.feed);
                if !near {
                    probed = Some(p.position);
                    if !ready {
                        o += &format!("G0 Z{}\n", f(above(surface)));
                    }
                    // QtPlasmaC passes the switch on only when its last cut is over.
                    o += "G4 P0.5\n";
                    o += &format!("#<top>={}\n", f(surface));
                    o += &format!("o{n} if [#<_task> EQ 1]\nG38.2 Z{} F{PROBE_FEED:.0}\n", f(surface - PROBE_BELOW_MM));
                    o += &format!("#<top>=[#5063+#<_hal[plasmac.float-switch-travel]>]\no{n} endif\n");
                    n += 1;
                }
                if near && stayed {
                    o += "M3 $0 S1\n";
                } else {
                    o += &format!("G0 Z[#<top>+{}]\nM3 $0 S1\nG1 Z[#<top>+{}] F{}\n", f(m.pierce_height), f(m.cut_height), f(feed));
                }
                (stayed, ready) = (false, false);
                torch = true;
                z_now = q.z;
                (z_pierce, dz_now) = (p.position.z, 0.0);
            }
            MoveRole::Cut | MoveRole::Link => {
                if p.role == MoveRole::Link && torch {
                    o += "M5 $0\n";
                    torch = false;
                    travelled = false;
                }
                let feed = p.feed_rate.unwrap_or(m.feed);
                let (_, was, from) = at.unwrap_or((q, angle, p.position));
                let turns = (angle - was).abs() > 1e-9;
                if turns != inverse {
                    o += if turns { "G93\n" } else { "G94\n" };
                    inverse = turns;
                }
                // The surface higher or lower than at the pierce: Z follows.
                let dz = p.position.z - z_pierce;
                let z = if (dz - dz_now).abs() > 1e-4 {
                    dz_now = dz;
                    format!(" Z[#<top>+{}]", f(m.cut_height + dz))
                } else {
                    String::new()
                };
                if turns {
                    o += &format!("G1 X{} Y{}{z} {} F{}\n", f(q.x), f(q.y), t.word(angle), f(t.inverse_time(from, was, p.position, angle, feed)));
                } else {
                    o += &format!("G1 X{} Y{}{z} F{}\n", f(q.x), f(q.y), f(feed));
                }
            }
            _ => {
                if torch {
                    o += "M5 $0\n";
                    torch = false;
                    travelled = false;
                }
                if std::mem::take(&mut inverse) {
                    o += "G94\n";
                }
                let moved = at.is_none_or(|(w, b, _)| w.truncate().distance(q.truncate()) > 1e-9 || (b - angle).abs() > 1e-9);
                if t.engraved.is_some() && (q.z - z_now).abs() <= STAY_DOWN_MM {
                    // The next line is probed anew: up for it before the way.
                    let next = pts[i..].iter().find(|(p, _)| p.role == MoveRole::Plunge).filter(|(n, _)| !ready && !shares(probed, n));
                    if let Some((next, _)) = next {
                        o += &format!("G0 Z{}\n", f(above(nozzle(next).z - m.cut_height)));
                        ready = true;
                    }
                    stayed = !ready;
                    if moved {
                        o += &travel(q, *a);
                        travelled = true;
                    }
                    at = Some((q, angle, p.position));
                    continue;
                }
                // Up before across, across before down.
                if q.z > z_now + 1e-9 || (!moved && q.z < z_now - 1e-9) {
                    o += &format!("G0 Z{}\n", f(q.z));
                    z_now = q.z;
                }
                if moved {
                    o += &travel(q, *a);
                    travelled = true;
                }
                if q.z < z_now - 1e-9 {
                    o += &format!("G0 Z{}\n", f(q.z));
                }
                z_now = q.z;
            }
        }
        at = Some((q, angle, p.position));
    }
    if torch {
        o += "M5 $0\n";
    }
    if inverse {
        o += "G94\n";
    }
    o += "G53 G0 Z[#<_ini[axis_z]max_limit>-5.000]\nM65 P2\nM68 E3 Q0\nM5 $-1\nM2\n";
    o
}

/// Comment text: ASCII only and no parentheses, as in the milling export
/// (QtPlasmaC reads the file as Latin-1; anything else shows as garbage).
fn sanitize(s: &str) -> String {
    crate::cam::export_fidelity::comment_text(s)
}

/// Below the plate underside the torch "tip" runs in the path [mm]: the
/// simulation cuts through.
pub const THROUGH_MM: f64 = 0.2;

/// The plasma path of an operation: the plate from its B-Rep, the kerf the
/// torch's Ø, the rest from the machine's plasma settings.
pub fn job_toolpath(job: &crate::cam::toolpath_job::ToolpathJobSpec, id: crate::scene::object_id::ToolpathId) -> Result<Toolpath, String> {
    let s = job.plasma.clone().unwrap_or_default();
    let mut m = s.material().cloned().unwrap_or_else(PlasmaMaterial::example);
    if s.engrave {
        return engrave_toolpath(job, id, &s, &m);
    }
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
    // In the chuck, but no tube: cut as a plate the torch would run along
    // the middle of the part (a round tube was, 2026-12-17).
    if s.on_axis {
        return Err(t!("plasma.not_a_tube").into());
    }
    let (lo, hi) = crate::cad::occt_cyl::brep_certified_aabb(brep).ok_or_else(|| t!("plasma.no_brep").to_string())?;
    m.fits(hi.z - lo.z)?;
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
    // An outline on a sheet of several plates: with those it shares cuts with.
    let group = match contours.iter().find(|c| keep(c) && !c.is_hole()) {
        Some(c) if s.contour.is_some() && s.plates.len() > 1 && s.copies <= 1 => {
            let me = s.plates.iter().position(|p| p.iter().any(|o| !o.is_hole() && o.centre().distance(c.centre()) < CONTOUR_MATCH_MM));
            match me {
                Some(i) => crate::cam::shared_cuts::group_of(&s.plates, i, &s, &m)?,
                None => None,
            }
        }
        _ => None,
    };
    let (cuts, notes) = match group {
        Some(g) => (g.cuts, g.notes),
        None => nest_cuts_of(&contours, &keep, &s, &m),
    };
    if cuts.is_empty() {
        return Err(notes.first().cloned().unwrap_or_else(|| t!("plasma.no_contour").into()));
    }
    let top = job.stock_aabb.map(|b| b.max.z).unwrap_or(hi.z).max(hi.z);
    let clearance = top + job.clearance.max(1.0);
    let h = PlasmaHeights { cut_z: lo.z - THROUGH_MM, clearance, between: clearance };
    let mut tp = cuts_toolpath(id, &format!("{} · {}", t!("operations.kind.plasma"), m.name), &cuts, h);
    tp.notes = notes;
    Ok(tp)
}

/// How deep the path of an engraving runs below the surface [mm]: only for
/// the picture. How deep the laser really goes depends on power and feed.
pub const ENGRAVE_DEPTH_MM: f64 = 0.1;

/// Engraving: the beam along the lines of the drawing, or over its areas in
/// lines a line's width apart; on every copy of the part.
fn engrave_toolpath(
    job: &crate::cam::toolpath_job::ToolpathJobSpec,
    id: crate::scene::object_id::ToolpathId,
    s: &PlasmaSettings,
    m: &PlasmaMaterial,
) -> Result<Toolpath, String> {
    let f = &job.feature;
    if let Some(g) = &s.wound {
        return wound_engraving(job, id, s, m, g);
    }
    if s.on_axis || f.orientation.normalize_or_zero().z < 1.0 - 1e-6 {
        return Err(t!("drawing.laser_flat_only").into());
    }
    let width = if job.tool.diameter > 0.0 { job.tool.diameter } else { m.engraving().kerf };
    let feed = if job.feed_rate > 0.0 { job.feed_rate } else { m.engraving().feed };
    let rings: Vec<Vec<(f64, f64)>> = f
        .inner_boundary_polylines
        .iter()
        .map(|r| {
            let mut v: Vec<(f64, f64)> = r.iter().map(|p| (p.x, p.y)).collect();
            if v.len() > 1 && DVec2::from(v[0]).distance(DVec2::from(v[v.len() - 1])) < 1e-9 {
                v.pop();
            }
            v
        })
        .collect();
    let lines: Vec<Vec<(f64, f64)>> = if f.follow_lines {
        rings.iter().filter(|r| r.len() >= 2).map(|r| crate::cam::line_font::along(r)).collect()
    } else {
        crate::cam::toolpath_gen::engraving::characters(&rings).iter().flat_map(|c| fill_lines(c, width)).collect()
    };
    if lines.is_empty() {
        return Err(t!("template.no_outline").into());
    }
    let copies = match &job.brep_path {
        Some(b) if s.copies > 1 => copy_offsets(b, s, m.kerf),
        _ => Vec::new(),
    };
    let mut cuts = Vec::new();
    for by in std::iter::once(DVec2::ZERO).chain(copies) {
        for l in &lines {
            let cut: Vec<DVec2> = l.iter().map(|p| DVec2::from(*p) + by).collect();
            cuts.push(PlasmaCut { pierce: cut[0], speed: vec![1.0; cut.len()], cut, overcut: Vec::new(), feed, hole: false, small_hole: false });
        }
    }
    // The feature's outlines lie on its floor, its position on the surface.
    let surface = f.position.z;
    let top = job.stock_aabb.map(|b| b.max.z).unwrap_or(surface).max(surface);
    let clearance = top + job.clearance.max(1.0);
    // Unknown stock: it may stand higher.
    let free = job.stock_aabb.is_some() && top - surface <= 0.05;
    let h = PlasmaHeights { cut_z: surface - ENGRAVE_DEPTH_MM, clearance, between: between_lines(surface, false, free, clearance) };
    let mut tp = cuts_toolpath(id, &format!("{} · {}", t!("plasma.engraving"), m.name), &cuts, h);
    tp.stays_down = h.between < h.clearance;
    Ok(tp)
}

/// Engraving round a tube or a bar: the lines planned on the mantle unrolled
/// and rolled up again, the rotary axis turning every spot up to the head.
fn wound_engraving(
    job: &crate::cam::toolpath_job::ToolpathJobSpec,
    id: crate::scene::object_id::ToolpathId,
    s: &PlasmaSettings,
    m: &PlasmaMaterial,
    g: &crate::cam::feature::WrapGeom,
) -> Result<Toolpath, String> {
    let on = s.mount.ok_or_else(|| t!("drawing.laser_clamp_first").to_string())?;
    let (ax, r) = (on.axis, g.outer_radius);
    let e = m.engraving();
    let width = if job.tool.diameter > 0.0 { job.tool.diameter } else { e.kerf };
    let feed = if job.feed_rate > 0.0 { job.feed_rate } else { e.feed };
    let rings = crate::cam::wrap::rings_on_axis(g, &ax).map_err(|_| t!("wrap.other_axis").to_string())?;
    let turn = std::f64::consts::TAU * r;
    let mut cuts: Vec<PlasmaCut> = Vec::new();
    // How far the axis has turned [mm on the mantle].
    let mut at: Option<f64> = None;
    for letter in crate::cam::wrap::letters(rings, false, r, on.limits_deg.is_none()) {
        let flat: Vec<Vec<(f64, f64)>> = letter.iter().filter(|c| c.len() >= 2).map(|c| c.iter().map(|p| (p.0, p.1 * r)).collect()).collect();
        let lines: Vec<Vec<(f64, f64)>> = if job.feature.follow_lines {
            flat.iter().map(|c| crate::cam::line_font::along(c)).collect()
        } else {
            crate::cam::toolpath_gen::engraving::characters(&flat).iter().flat_map(|c| fill_lines(c, width)).collect()
        };
        for l in lines.iter().filter(|l| l.len() >= 2) {
            // The angle of the axis runs against φ.
            let mut cut: Vec<DVec2> = l.iter().map(|p| DVec2::new(p.0, -p.1)).collect();
            let k = match on.limits_deg {
                // On without end: the nearest turn.
                None => at.map_or(0.0, |y| ((y - cut[0].y) / turn).round()),
                Some(lim) => {
                    let (a, b) = bounds(&cut);
                    let deg = |y: f64| (y / r).to_degrees();
                    turns_into(Some(lim), deg(a.y), deg(b.y)).map_err(|_| {
                        t!("plasma.engrave_limits", a = format!("{:.0}", deg(a.y)), b = format!("{:.0}", deg(b.y)), lo = format!("{:.0}", lim.0), hi = format!("{:.0}", lim.1)).to_string()
                    })?
                }
            };
            cut.iter_mut().for_each(|p| p.y += k * turn);
            at = cut.last().map(|p| p.y);
            cuts.push(PlasmaCut { pierce: cut[0], speed: vec![1.0; cut.len()], cut, overcut: Vec::new(), feed, hole: false, small_hole: false });
        }
    }
    let Some(first) = cuts.iter().flat_map(|c| c.cut.iter().map(|p| p.x)).reduce(f64::min) else {
        return Err(t!("template.no_outline").into());
    };
    // The stock across the axis: a round one's radius; a block's corners
    // stand out farther.
    let far = |corner: bool| {
        job.stock_aabb.map_or(0.0, |b| {
            let half = 0.5 * (b.max - b.min) * (DVec3::ONE - ax.dir.abs());
            let off = 0.5 * (b.min + b.max) - ax.point;
            let off = (off - ax.dir * off.dot(ax.dir)).length();
            off + if corner { half.length() } else { half.max_element() }
        })
    };
    let over = far(false) - r;
    let top = if over > 0.05 { far(true) } else { r };
    let clearance = top + job.clearance.max(1.0);
    let free = job.stock_aabb.is_some() && over <= 0.05;
    let h = PlasmaHeights { cut_z: r - ENGRAVE_DEPTH_MM, clearance, between: between_lines(r, true, free, clearance) };
    let mut tp = Toolpath::new(id, &format!("{} · {} · {}", t!("plasma.engraving"), t!("plasma.engrave_round"), m.name), rolled_points(cuts, &ax, r, r, h));
    tp.rotary = Some(ax);
    tp.stays_down = h.between < h.clearance;
    // The head beside the jaws, as for an opening of a tube.
    if on.jaw_r > 0.0 {
        let reach = first - 0.5 * width;
        let needed = s.torch_radius_between(0.0, (on.jaw_r - r - e.cut_height).max(0.0)) + crate::cam::tool::ToolMount::RADIAL_ALLOWANCE_MM;
        if reach < needed {
            tp.notes.push(t!("plasma.engrave_jaws", reach = format!("{reach:.1}"), needed = format!("{needed:.1}")).into());
        }
    }
    if over > 0.05 {
        tp.notes.push(t!("plasma.engrave_stock", over = format!("{over:.2}")).into());
    }
    Ok(tp)
}

/// The area of a character (outer ring and holes) in lines `width` apart,
/// its outline first. Neighbouring lines hang together where the way between
/// them stays inside: the beam starts as seldom as it can.
fn fill_lines(rings: &[Vec<(f64, f64)>], width: f64) -> Vec<Vec<(f64, f64)>> {
    let w = width.max(0.02);
    let inner = crate::cam::toolpath_gen::adaptive::offset(rings, -0.5 * w, true);
    let inner: Vec<Vec<(f64, f64)>> = inner.into_iter().filter(|r| r.len() >= 3 && polygon::signed_area(r).abs() > 1e-6).collect();
    if inner.is_empty() {
        // Strokes narrower than the beam: once along the outline.
        return rings.iter().filter(|r| r.len() >= 2).map(|r| crate::cam::line_font::along(r)).collect();
    }
    let edges: Vec<(DVec2, DVec2)> =
        inner.iter().flat_map(|r| (0..r.len()).map(move |i| (DVec2::from(r[i]), DVec2::from(r[(i + 1) % r.len()])))).collect();
    let crosses = |a: DVec2, b: DVec2| {
        edges.iter().any(|(c, d)| {
            let (r, q) = (b - a, *d - *c);
            let den = r.perp_dot(q);
            if den.abs() < 1e-12 {
                return false;
            }
            let (t, u) = ((*c - a).perp_dot(q) / den, (*c - a).perp_dot(r) / den);
            t > 1e-6 && t < 1.0 - 1e-6 && (0.0..=1.0).contains(&u)
        })
    };
    let (lo, hi) = edges.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, e| (a.0.min(e.0.y), a.1.max(e.0.y)));
    let mut out: Vec<Vec<(f64, f64)>> = inner.iter().map(|r| r.iter().chain(r.first()).copied().collect()).collect();
    // Open runs of the row before: their points so far.
    let mut open: Vec<Vec<DVec2>> = Vec::new();
    let rows = ((hi - lo) / w).floor() as usize;
    for k in 1..=rows {
        // Off the outline's own points.
        let y = lo + k as f64 * w + 1e-7;
        let mut x: Vec<f64> = edges
            .iter()
            .filter(|(a, b)| (a.y <= y) != (b.y <= y))
            .map(|(a, b)| a.x + (y - a.y) / (b.y - a.y) * (b.x - a.x))
            .collect();
        x.sort_by(f64::total_cmp);
        let mut next: Vec<Vec<DVec2>> = Vec::new();
        for s in x.chunks_exact(2).filter(|s| s[1] - s[0] > 1e-6) {
            // Half a line's width off the outline already burnt.
            let (a, b) = if s[1] - s[0] > 1.5 * w { (s[0] + 0.5 * w, s[1] - 0.5 * w) } else { (s[0], s[1]) };
            let (a, b) = (DVec2::new(a, y), DVec2::new(b, y));
            let run = open.iter().position(|r| {
                let e = r[r.len() - 1];
                let to = if e.distance(a) <= e.distance(b) { a } else { b };
                e.distance(to) <= 4.0 * w && !crosses(e, to)
            });
            let mut run = run.map(|i| open.swap_remove(i)).unwrap_or_default();
            let from_b = run.last().is_some_and(|e| e.distance(b) < e.distance(a));
            run.extend(if from_b { [b, a] } else { [a, b] });
            next.push(run);
        }
        out.extend(std::mem::replace(&mut open, next).into_iter().map(|r| r.into_iter().map(Into::into).collect()));
    }
    out.extend(open.into_iter().map(|r| r.into_iter().map(Into::into).collect()));
    out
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
    if let Some(t) = tube.round {
        return round_tube_toolpath(job, id, brep, s, m, tube, t);
    }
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
        m.fits(side.wall)?;
        let theta = theta + 360.0 * turns_into(tube.limits_deg, theta, theta)?;
        let (cuts, more) = plan_cuts(&holes, s, m);
        notes.extend(more);
        let clearance = side.outer + job.clearance.max(1.0);
        let h = PlasmaHeights { cut_z: side.outer - side.wall - THROUGH_MM, clearance, between: clearance };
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
    }
    // Cut to length, last: all the way round, A turning at the corners.
    let mut offs = flat_cut_offs(brep, tube)?;
    if let Some(key) = s.contour {
        offs.retain(|c| is_cut_off_contour(c.lo, c.hi, c.side, &key, &ax));
    }
    if !offs.is_empty() && s.tube_program == TubeProgram::HeightControl {
        notes.push(t!("plasma.tube_cut_off_mode").into());
        offs.clear();
    }
    let mut parted = 0;
    for c in &offs {
        let wall = tube.wall().unwrap_or(m.thickness);
        m.fits(wall)?;
        let Some(line) = flat_cut_off_line(c, tube, s, m) else { continue };
        let near = pts.last().and_then(|p| p.rotary_deg).unwrap_or(0.0);
        let cut = match flat_cut_off_points(&line, tube, wall + THROUGH_MM, job.clearance.max(1.0), m.feed, near) {
            Ok(c) => c,
            Err(e) => {
                notes.push(e);
                continue;
            }
        };
        let o = line[0].1;
        let theta = cut[0].rotary_deg.unwrap_or(0.0);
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
        pts.push(lift(&cut[0], o));
        pts.extend(cut);
        prev_o = Some(line[line.len() - 1].1);
        parted += 1;
    }
    if parted > 0 {
        notes.push(t!("plasma.tube_cut_off", n = parted).into());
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
    // Without the tube mode QtPlasmaC drops Z from the program: it rapids at
    // its Safe Height above the side's top, which must clear the swing.
    let lowest_top = tube.sides.iter().map(|t| t.outer).fold(f64::INFINITY, f64::min);
    if s.tube_program == TubeProgram::HeightControl {
        notes.push(t!("plasma.tube_safe_height", h = format!("{:.1}", turn - lowest_top), r = format!("{:.1}", turn - job.clearance.max(1.0))).into());
    }
    let mut tp = Toolpath::new(id, &format!("{} · {} · {}", t!("operations.kind.plasma"), t!("plasma.tube"), m.name), pts);
    tp.rotary = Some(ax);
    if let Some(c) = tube_jaw_conflict(brep, tube, s, m)? {
        notes.insert(0, tube_jaw_note(&c, tube.clamp_len));
    }
    tp.notes = notes;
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
    // Openings with the outer height of where they are.
    let mut walls: Vec<(Vec<PlateContour>, f64)> = Vec::new();
    // Nearest edge of the kerf of a cut off and the outer height there.
    let mut parting: Option<(f64, f64)> = None;
    if let Some(t) = tube.round {
        let (mut holes, ends) = round_openings(brep, &tube.axis, &t)?;
        let mut offs = cut_off_ends(ends, tube.stock_span);
        if let Some(key) = s.contour {
            holes.retain(|c| is_round_contour(c, &key, &tube.axis, t.mid()));
            offs.retain(|(e, side)| {
                let (a, b) = bounds(e);
                is_cut_off_contour(a.x, b.x, *side, &key, &tube.axis)
            });
        }
        walls.push((holes, t.outer));
        for (e, side) in &offs {
            let room = cut_off_room(e, *side, tube.stock_span);
            if let Some(c) = cut_off_cut(e, *side, room, s, m) {
                let x = c.cut.iter().map(|p| p.x).fold(f64::INFINITY, f64::min) - 0.5 * m.kerf;
                parting = Some((parting.map_or(x, |p| p.0.min(x)), t.outer));
            }
        }
    }
    if tube.round.is_none() {
        let mut offs = flat_cut_offs(brep, tube)?;
        if let Some(key) = s.contour {
            offs.retain(|c| is_cut_off_contour(c.lo, c.hi, c.side, &key, &tube.axis));
        }
        for c in &offs {
            if let Some(line) = flat_cut_off_line(c, tube, s, m) {
                let ax = tube.axis;
                let x = line.iter().map(|(p, _)| (*p - ax.point).dot(ax.dir)).fold(f64::INFINITY, f64::min) - 0.5 * m.kerf;
                let high = line.iter().map(|(p, n)| (*p - ax.point).dot(*n)).fold(0.0, f64::max);
                parting = Some(match parting {
                    Some((r, h)) => (r.min(x), h.max(high)),
                    None => (x, high),
                });
            }
        }
    }
    for side in &tube.sides {
        let mut holes = side_openings(brep, &tube.axis, side)?;
        if let Some(key) = s.contour {
            let origin = tube.axis.point + side.normal * (side.outer - side.wall * 0.5);
            holes.retain(|c| is_contour(c, &key, origin, tube.axis.dir, side.normal.cross(tube.axis.dir)));
        }
        walls.push((holes, side.outer));
    }
    let reaches = walls
        .into_iter()
        .filter_map(|(holes, outer)| Some((holes.iter().flat_map(|h| h.points.iter().map(|p| p.x)).reduce(f64::min)? - 0.5 * m.kerf, outer, false)))
        .chain(parting.map(|(r, h)| (r, h, true)));
    for (reach, outer, parting) in reaches {
        // The nozzle above the axis.
        let nozzle = outer + m.cut_height;
        let above = (tube.jaw_r - nozzle).max(0.0);
        let needed = s.torch_radius_between(0.0, above) + crate::cam::tool::ToolMount::RADIAL_ALLOWANCE_MM;
        if reach >= needed {
            continue;
        }
        let c = TubeJawConflict { reach, needed, max_clamp: tube.clamp_len - (needed - reach), parting };
        if worst.is_none_or(|w| c.max_clamp < w.max_clamp) {
            worst = Some(c);
        }
    }
    Ok(worst)
}

/// The warning for [`tube_jaw_conflict`], with the clamping length to use.
pub fn tube_jaw_note(c: &TubeJawConflict, clamp_len: f64) -> String {
    let (reach, needed, now) = (format!("{:.1}", c.reach), format!("{:.1}", c.needed), format!("{clamp_len:.1}"));
    let max = format!("{:.1}", c.max_clamp.floor().max(MIN_TUBE_CLAMP_MM));
    match (c.parting, c.max_clamp >= MIN_TUBE_CLAMP_MM) {
        (false, true) => t!("plasma.tube_jaws", reach = reach, needed = needed, now = now, max = max).into(),
        (false, false) => t!("plasma.tube_jaws_none", reach = reach, needed = needed, now = now).into(),
        (true, true) => t!("plasma.tube_jaws_cut_off", reach = reach, needed = needed, now = now, max = max).into(),
        (true, false) => t!("plasma.tube_jaws_cut_off_none", reach = reach, needed = needed, now = now).into(),
    }
}

/// The title of the notice for [`tube_jaw_conflict`].
pub fn tube_jaw_title(c: &TubeJawConflict) -> &'static str {
    if c.parting { t!("plasma.tube_jaws_cut_off_title") } else { t!("plasma.tube_jaws_title") }
}

/// The contours of the plate in `brep`, in the middle of its thickness (none
/// when it cannot be read).
pub fn plate_of(brep: &std::path::Path) -> Vec<PlateContour> {
    let Some((lo, hi)) = crate::cad::occt_cyl::brep_certified_aabb(brep) else { return Vec::new() };
    section_polylines(brep, 0.5 * (lo.z + hi.z)).map(|l| plate_contours(&l)).unwrap_or_default()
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
                assert!(polygon::contains(&ring, *p) && dist_to(&ring, *p) >= 0.5 * m.kerf - 1e-6, "{w}: {p:?} out of the slot");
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
        let (whole, _) = nest_cuts_of(&all, &|_| true, &s, &m);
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
        let (cuts, notes) = nest_cuts_of(&plate(), &|_| true, &s, &m);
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
        let (cuts, notes) = nest_cuts_of(&part, &|_| true, &common, &m);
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
        let (single, _) = nest_cuts_of(&part, &|_| true, &web, &m);
        assert!(cut_length(&cuts) < cut_length(&single) * 0.8, "{} vs {}", cut_length(&cuts), cut_length(&single));
    }

    /// A rectangle with rounded corners (radius `r`), counter-clockwise.
    fn rounded_rect(w: f64, h: f64, r: f64) -> Vec<DVec2> {
        let mut p = Vec::new();
        for (c, a0) in [(DVec2::new(w - r, r), -90.0), (DVec2::new(w - r, h - r), 0.0), (DVec2::new(r, h - r), 90.0), (DVec2::new(r, r), 180.0)] {
            p.extend((0..=9).map(|i| c + r * DVec2::from_angle((a0 + i as f64 * 10.0f64).to_radians())));
        }
        p.push(p[0]);
        p
    }

    /// Reported 2026-12-19: plates with rounded corners share their straight
    /// edges too — a kerf apart, every piece of every copy's torch path cut
    /// once, the later pieces begun in a kerf already cut, the first copy
    /// led in from the scrap outside the block.
    #[test]
    fn rounded_corners_share_their_straight_edges() {
        let m = PlasmaMaterial::example();
        let part = plate_contours(&[rounded_rect(120.0, 80.0, 10.0), circle(DVec2::new(30.0, 40.0), 5.0)]);
        for n in [4u32, 5] {
            let common = PlasmaSettings { copies: n, common_cut: true, ..PlasmaSettings::default() };
            let layout = NestLayout::of(&part, &common, m.kerf);
            assert!(layout.common && layout.chain, "{n}");
            assert_eq!(layout.grid.pitch, DVec2::new(121.0, 81.0), "a kerf apart");
            let (cuts, notes) = nest_cuts_of(&part, &|_| true, &common, &m);
            assert!(notes.is_empty(), "{n}: {notes:?}");
            let holes = cuts.iter().take_while(|c| c.hole).count();
            assert_eq!(holes, n as usize, "holes first");
            let outline = &cuts[holes..];
            let outlines: Vec<Vec<DVec2>> = (0..n as usize)
                .map(|i| part.iter().find(|c| !c.is_hole()).unwrap().points.iter().map(|p| *p + layout.grid.offset(i)).collect())
                .collect();
            let near = |p: DVec2| outlines.iter().map(|o| dist_to(o, p)).fold(f64::MAX, f64::min);
            // On the torch path of a copy (half a kerf out), but for the
            // first copy's leads.
            for c in &outline[1..] {
                for p in &c.cut {
                    assert!((near(*p) - 0.5).abs() < 0.05, "{n}: {p:?} {}", near(*p));
                    assert!(!outlines.iter().any(|o| polygon::contains(o, *p)), "{n}: {p:?} inside a part");
                }
            }
            // The later pieces begin in a kerf already cut.
            for (i, c) in outline.iter().enumerate().skip(1) {
                assert!(outline[..i].iter().any(|e| dist_to(&e.cut, c.pierce) < 0.02), "{n}: piece {i} pierced at {:?}", c.pierce);
            }
            // The first: pierced outside every copy.
            let first = &outline[0];
            assert!(outlines.iter().all(|o| dist_to(o, first.pierce) > 0.9 && !polygon::contains(o, first.pierce)), "{n}: {:?}", first.pierce);
            // Every copy cut all round: each point of its outline has a cut
            // half a kerf away.
            for o in &outlines {
                for w in o.windows(2) {
                    for t in [0.0, 0.5] {
                        let p = w[0].lerp(w[1], t);
                        let d = outline.iter().map(|c| dist_to(&c.cut, p)).fold(f64::MAX, f64::min);
                        assert!(d < 0.5 + 0.05, "{n}: {p:?} not cut ({d})");
                    }
                }
            }
            // Shorter than cutting each part on its own.
            let web = PlasmaSettings { copies: n, web: 1.0, ..PlasmaSettings::default() };
            let (single, _) = nest_cuts_of(&part, &|_| true, &web, &m);
            assert!(cut_length(&cuts) < cut_length(&single) * 0.85, "{n}: {} vs {}", cut_length(&cuts), cut_length(&single));
        }
    }

    /// A part that is no rectangle keeps the web, with a note.
    #[test]
    fn common_cuts_need_a_rectangle() {
        let s = PlasmaSettings { copies: 2, common_cut: true, ..PlasmaSettings::default() };
        let round = plate_contours(&[circle(DVec2::ZERO, 20.0)]);
        let (cuts, notes) = nest_cuts_of(&round, &|_| true, &s, &PlasmaMaterial::example());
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
        assert!(polygon::signed_area(ring) < 0.0, "outline clockwise");
        let (lo, hi) = bounds(ring);
        assert!((lo - DVec2::splat(-0.5)).abs().max_element() < 1e-6 && (hi - DVec2::new(120.5, 80.5)).abs().max_element() < 1e-6, "{lo} {hi}");
        let p = outer.pierce;
        assert!(p.x < 0.0 || p.y < 0.0 || p.x > 120.0 || p.y > 80.0, "pierce in the scrap: {p}");
        // Holes counter-clockwise, pierce inside the hole.
        for h in cuts.iter().filter(|c| c.hole) {
            assert!(polygon::signed_area(&h.cut[9..]) > 0.0 || h.cut.len() < 12);
        }
        assert!(small.pierce.distance(DVec2::new(30.0, 40.0)) < 4.5 - 1.0);
    }

    #[test]
    fn program_has_no_z_torch_per_cut_and_slow_holes() {
        let s = PlasmaSettings::default();
        let m = PlasmaMaterial::example();
        let (cuts, _) = plan_cuts(&plate(), &s, &m);
        let tp = cuts_toolpath(crate::scene::object_id::ToolpathId(1), "Plasma", &cuts, PlasmaHeights { cut_z: -0.5, clearance: 15.0, between: 15.0 });
        // A title with umlauts: the program is still plain ASCII (QtPlasmaC
        // reads Latin-1).
        let g = qtplasmac_program(&[&tp], &m, |p| p, "Träger · Größe", None);
        assert!(g.is_ascii() && g.starts_with("(Traeger - Groesse)\n"), "{g}");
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

    /// Path length cut at each speed [%].
    fn lengths_by_speed(cuts: &[PlasmaCut]) -> std::collections::BTreeMap<i64, f64> {
        let mut by = std::collections::BTreeMap::new();
        for c in cuts {
            assert_eq!(c.cut.len(), c.speed.len());
            for (w, v) in c.cut.windows(2).zip(&c.speed[1..]) {
                *by.entry((v * 100.0).round() as i64).or_insert(0.0) += w[0].distance(w[1]);
            }
        }
        by
    }

    #[test]
    fn rules_slow_the_torch_at_corners_radii_and_the_end() {
        let s = PlasmaSettings { lead_out: 0.0, ..Default::default() };
        let mut m = PlasmaMaterial::example();
        let sheet = |p: Vec<DVec2>| vec![PlateContour { points: p, depth: 0 }];
        let square = sheet(rect(0.0, 0.0, 100.0, 80.0));
        let plain = plan_cuts(&square, &s, &m).0;
        assert_eq!(lengths_by_speed(&plain).into_keys().collect::<Vec<_>>(), [100], "no rule set");
        // Corners: 3 before, 2 after, and the arc of half the kerf round them.
        m.rules = CutRules { corner_pct: 70.0, corner_after: 2.0, ..Default::default() };
        let cuts = plan_cuts(&square, &s, &m).0;
        let by = lengths_by_speed(&cuts);
        let want = 4.0 * (3.0 + 2.0 + 0.5 * FRAC_PI_2);
        assert!((by[&70] - want).abs() < 0.15, "{by:?} / {want}");
        assert!((cut_length(&cuts) - cut_length(&plain)).abs() < 1e-6, "the path itself stays");
        // Corners below the angle are none.
        m.rules.corner_angle = 100.0;
        assert!(!lengths_by_speed(&plan_cuts(&square, &s, &m).0).contains_key(&70));
        // Corner radii of 4 mm: no corners; an arc rule up to 5 mm finds them,
        // one up to 3 mm does not.
        let mut p = Vec::new();
        for (c, q) in [((96.0, 76.0), 0.0), ((4.0, 76.0), 1.0), ((4.0, 4.0), 2.0), ((96.0, 4.0), 3.0)] {
            p.extend((0..=12).map(|i| DVec2::new(c.0, c.1) + 4.0 * DVec2::from_angle(FRAC_PI_2 * (q + i as f64 / 12.0))));
        }
        p.push(p[0]);
        let rounded = sheet(p);
        m.rules = CutRules { corner_pct: 70.0, radius_pct: 80.0, ..Default::default() };
        let by = lengths_by_speed(&plan_cuts(&rounded, &s, &m).0);
        assert!(!by.contains_key(&70), "{by:?}");
        // 4.5 mm: the radius with half the kerf.
        assert!((by[&80] - 4.0 * 4.5 * FRAC_PI_2).abs() < 3.0, "{by:?}");
        m.rules.radius = 3.0;
        assert!(!lengths_by_speed(&plan_cuts(&rounded, &s, &m).0).contains_key(&80));
        // The end: the last 5 mm, and the lead-out with them.
        m.rules = CutRules { end_pct: 50.0, ..Default::default() };
        let by = lengths_by_speed(&plan_cuts(&square, &s, &m).0);
        assert!((by[&50] - 5.0).abs() < 1e-6, "{by:?}");
        let out = PlasmaSettings { lead_out: 2.0, ..Default::default() };
        let by = lengths_by_speed(&plan_cuts(&square, &out, &m).0);
        assert!((by[&50] - 5.0 - 2.0 * FRAC_PI_2).abs() < 0.05, "{by:?}");
        // A small round hole keeps its own speed throughout.
        m.rules = CutRules { corner_pct: 70.0, radius: 20.0, radius_pct: 80.0, end_pct: 50.0, ..Default::default() };
        let hole = vec![PlateContour { points: circle(DVec2::ZERO, 8.0), depth: 1 }];
        assert_eq!(lengths_by_speed(&plan_cuts(&hole, &s, &m).0).into_keys().collect::<Vec<_>>(), [100]);
    }

    #[test]
    fn the_program_switches_speed_and_thc_at_a_corner() {
        let s = PlasmaSettings::default();
        let mut m = PlasmaMaterial::example();
        m.rules = CutRules { corner_pct: 70.0, end_pct: 50.0, ..Default::default() };
        let cuts = plan_cuts(&[PlateContour { points: rect(0.0, 0.0, 100.0, 80.0), depth: 0 }], &s, &m).0;
        let tp = cuts_toolpath(crate::scene::object_id::ToolpathId(1), "Plasma", &cuts, PlasmaHeights { cut_z: -0.5, clearance: 15.0, between: 15.0 });
        let g = qtplasmac_program(&[&tp], &m, |p| p, "Test", None);
        assert_eq!(g.matches("M67 E3 Q70\nM62 P2\nG1 ").count(), 4, "{g}");
        assert_eq!(g.matches("M67 E3 Q0\nM63 P2\nG1 ").count(), 4, "{g}");
        assert_eq!(g.matches("M67 E3 Q50\nM62 P2\nG1 ").count(), 1, "{g}");
        // THC on again at the end.
        assert!(g.ends_with("M5 $0\nM63 P2\nM68 E3 Q0\nM5 $-1\nM2\n"), "{g}");
    }

    #[test]
    fn hole_smaller_than_the_kerf_is_reported() {
        let polys = vec![rect(0.0, 0.0, 50.0, 50.0), circle(DVec2::new(25.0, 25.0), 0.4)];
        let (cuts, notes) = plan_cuts(&plate_contours(&polys), &PlasmaSettings::default(), &PlasmaMaterial::example());
        assert_eq!(cuts.len(), 1);
        assert_eq!(notes.len(), 1);
    }
}

//! Helical thread milling (ISO metric): thread data, depths and the
//! tool-centre ride in the feature's local frame (axis = local Z through
//! (0, 0), top at z = 0).
//!
//! Method (helical interpolation as the machining handbooks describe it —
//! Machinery's Handbook „Thread milling“; P. Smid, „CNC Programming
//! Handbook“, helical and thread milling): the cutter orbits the thread
//! axis on a helix whose lead is the pitch (× starts); it enters and
//! leaves on a tangential arc that rises at the helix's own rate; the
//! depth may be split into radial passes of equal chip area (cumulative
//! depth T·√(i/n), Smid) with an optional spring pass; the feed is stated
//! at the cutting edge and programmed at the tool centre. Climb milling
//! with M3: an internal thread is orbited counter-clockwise, an external
//! one clockwise; a right-hand thread rises counter-clockwise.
//!
//! Profile (ISO 68-1): H = 0.866025·P; internal thread depth
//! H1 = 5/8·H = 0.541266·P (ISO 724), external h3 = 0.613435·P
//! (ISO 965-1 / DIN 13). The model's wall is the minor cylinder of a
//! tapped hole (the core drill) and the major cylinder of a threaded boss.

#[cfg(test)]
use crate::geometry::portable::PlaneLength;
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

/// ISO 68-1 fundamental triangle height per pitch.
#[cfg(test)]
pub const H_PER_PITCH: f64 = 0.866_025_403_784;
/// Internal thread depth per pitch (ISO 724: H1 = 5/8 H).
pub const INTERNAL_DEPTH_PER_PITCH: f64 = 0.541_265_877_365;
/// External thread depth per pitch (ISO 965-1 / DIN 13: h3 = 17/24 H).
pub const EXTERNAL_DEPTH_PER_PITCH: f64 = 0.613_434_661_014;
/// Chord tolerance of the helix polyline [mm].
pub const CHORD_TOL_MM: f64 = 0.004;
/// Clearance of the tool tip above a blind hole's floor [mm].
pub const FLOOR_CLEARANCE_MM: f64 = 0.2;

/// ISO metric coarse threads (ISO 261 / DIN 13-1): nominal Ø, pitch.
pub const ISO_COARSE: [(f64, f64); 17] = [
    (1.0, 0.25),
    (1.2, 0.25),
    (1.6, 0.35),
    (2.0, 0.4),
    (2.5, 0.45),
    (3.0, 0.5),
    (4.0, 0.7),
    (5.0, 0.8),
    (6.0, 1.0),
    (8.0, 1.25),
    (10.0, 1.5),
    (12.0, 1.75),
    (14.0, 2.0),
    (16.0, 2.0),
    (20.0, 2.5),
    (24.0, 3.0),
    (30.0, 3.5),
];

/// Thread series: ISO metric (ISO 261) or Unified inch (ASME B1.1). Both
/// share the 60° basic profile of ISO 68-1 (ASME B1.1 is its inch
/// version), so depths, ride and checks are the same; the inch pitch is
/// P = 25.4 / TPI.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ThreadSeries {
    #[default]
    Metric,
    /// Unified coarse.
    Unc,
    /// Unified fine.
    Unf,
    /// American taper pipe thread NPT (ASME B1.20.1): 60°, taper 1:16 on
    /// the diameter, height h = 0.8·P.
    Npt,
}

impl ThreadSeries {
    pub const ALL: [Self; 4] = [Self::Metric, Self::Unc, Self::Unf, Self::Npt];
    pub fn label(self) -> &'static str {
        match self {
            Self::Metric => t!("thread.series_metric"),
            Self::Unc => "UNC",
            Self::Unf => "UNF",
            Self::Npt => "NPT",
        }
    }
}

/// Unified inch screw threads (ASME B1.1, table 2 / Machinery's Handbook):
/// size, major Ø [inch], TPI coarse (UNC), TPI fine (UNF).
pub const UN_SIZES: [(&str, f64, u32, u32); 16] = [
    ("#2", 0.086, 56, 64),
    ("#4", 0.112, 40, 48),
    ("#6", 0.138, 32, 40),
    ("#8", 0.164, 32, 36),
    ("#10", 0.190, 24, 32),
    ("#12", 0.216, 24, 28),
    ("1/4", 0.250, 20, 28),
    ("5/16", 0.3125, 18, 24),
    ("3/8", 0.375, 16, 24),
    ("7/16", 0.4375, 14, 20),
    ("1/2", 0.500, 13, 20),
    ("9/16", 0.5625, 12, 18),
    ("5/8", 0.625, 11, 18),
    ("3/4", 0.750, 10, 16),
    ("7/8", 0.875, 9, 14),
    ("1", 1.000, 8, 12),
];

/// NPT sizes (ASME B1.20.1 table 2, Machinery's Handbook; cross-checked
/// with the Wikipedia table of 14.12.2025): size, pipe OD D [inch], threads
/// per inch, hand-tight engagement L1 [inch] (a table value, no formula).
pub const NPT_SIZES: [(&str, f64, f64, f64); 10] = [
    ("1/16", 0.3125, 27.0, 0.160),
    ("1/8", 0.405, 27.0, 0.1615),
    ("1/4", 0.540, 18.0, 0.2278),
    ("3/8", 0.675, 18.0, 0.240),
    ("1/2", 0.840, 14.0, 0.320),
    ("3/4", 1.050, 14.0, 0.339),
    ("1", 1.315, 11.5, 0.400),
    ("1-1/4", 1.660, 11.5, 0.420),
    ("1-1/2", 1.900, 11.5, 0.420),
    ("2", 2.375, 11.5, 0.436),
];

/// Diameter taper of NPT: 1 in 16 (radius 1/32 per unit length).
pub const NPT_TAPER: f64 = 1.0 / 16.0;
/// NPT thread height h = 0.8·P (ASME B1.20.1: truncated 0.033·P at crest
/// and root).
pub const NPT_DEPTH_PER_PITCH: f64 = 0.8;

/// Basic NPT geometry of a size [mm]: pitch, E0 (pitch Ø at the pipe end)
/// = D − (0.05·D + 1.1)·p, L1 (table), E1 = E0 + L1/16 (pitch Ø at the
/// fitting face, hand-tight plane), L2 = (0.8·D + 6.8)·p (effective
/// thread) — formulas in inch (ASME B1.20.1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NptGeometry {
    pub od: f64,
    pub pitch: f64,
    pub e0: f64,
    pub l1: f64,
    pub e1: f64,
    pub l2: f64,
}

pub fn npt_geometry(od_mm: f64) -> Option<NptGeometry> {
    let &(_, d, tpi, l1) = NPT_SIZES.iter().find(|r| (r.1 * 25.4 - od_mm).abs() < 1e-3)?;
    let p = 1.0 / tpi;
    let e0 = d - (0.05 * d + 1.1) * p;
    let e1 = e0 + NPT_TAPER * l1;
    let l2 = (0.8 * d + 6.8) * p;
    Some(NptGeometry { od: d * 25.4, pitch: p * 25.4, e0: e0 * 25.4, l1: l1 * 25.4, e1: e1 * 25.4, l2: l2 * 25.4 })
}

/// Straight core hole range of an NPT size [mm]: from the minor Ø at the
/// hand-tight depth (E0 − 0.8·P, the direct tapping drill, e.g. Q =
/// 0.332" for 1/8) to the minor Ø at the face (E1 − 0.8·P: no crest above
/// the basic profile).
pub fn npt_core_range(g: &NptGeometry) -> (f64, f64) {
    let h = NPT_DEPTH_PER_PITCH * g.pitch;
    (g.e0 - h, g.e1 - h)
}

/// Threads of a series: (designation, nominal Ø [mm], pitch [mm]).
pub fn series_table(series: ThreadSeries) -> Vec<(String, f64, f64)> {
    match series {
        ThreadSeries::Npt => NPT_SIZES.iter().map(|&(name, d, tpi, _)| (format!("{name}-{tpi} NPT"), d * 25.4, 25.4 / tpi)).collect(),
        ThreadSeries::Metric => ISO_COARSE.iter().map(|&(d, p)| (format!("M{d}"), d, p)).collect(),
        ThreadSeries::Unc | ThreadSeries::Unf => UN_SIZES
            .iter()
            .map(|&(name, inch, c, f)| {
                let tpi = if series == ThreadSeries::Unc { c } else { f };
                (format!("{name}-{tpi} {}", series.label()), inch * 25.4, 25.4 / tpi as f64)
            })
            .collect(),
    }
}

/// Designation of a resolved thread: „M12×1.75“, „1/4-20 UNC“ (from the
/// table), else Ø and pitch.
pub fn designation(series: ThreadSeries, d: f64, pitch: f64) -> String {
    if let Some((name, _, _)) = series_table(series).into_iter().find(|(_, n, p)| (n - d).abs() < 1e-3 && (p - pitch).abs() < 1e-4) {
        return name;
    }
    match series {
        ThreadSeries::Metric => format!("M{d}×{pitch}"),
        _ => format!("Ø{:.4}\" ({d:.3} mm) – {:.1} TPI {}", d / 25.4, 25.4 / pitch, series.label()),
    }
}

/// [`designation`], a left-hand thread marked: „M12×1.75 LH“.
pub fn designation_of(series: ThreadSeries, d: f64, pitch: f64, right_hand: bool) -> String {
    let des = designation(series, d, pitch);
    if right_hand { des } else { format!("{des} LH") }
}

/// Thread to mill (stored with the operation).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ThreadSpec {
    /// Series (metric, UNC, UNF).
    #[serde(default)]
    pub series: ThreadSeries,
    /// Nominal (major) diameter D [mm]; 0 = suggest from the hole.
    #[serde(default)]
    pub nominal_d: f64,
    /// Pitch P [mm]; 0 = ISO coarse pitch of D.
    #[serde(default)]
    pub pitch: f64,
    /// Internal (hole) or external (boss).
    #[serde(default = "yes")]
    pub internal: bool,
    #[serde(default = "yes")]
    pub right_hand: bool,
    /// Thread length from the top [mm]; 0 = the feature depth.
    #[serde(default)]
    pub length: f64,
    #[serde(default = "one")]
    pub starts: u32,
    /// Radial passes (equal chip area).
    #[serde(default = "one")]
    pub passes: u32,
    /// One more ride at the final depth (takes the tool deflection out).
    #[serde(default)]
    pub spring_pass: bool,
}

fn yes() -> bool {
    true
}
fn one() -> u32 {
    1
}

impl Default for ThreadSpec {
    fn default() -> Self {
        Self { series: ThreadSeries::Metric, nominal_d: 0.0, pitch: 0.0, internal: true, right_hand: true, length: 0.0, starts: 1, passes: 1, spring_pass: false }
    }
}

/// ISO coarse pitch of nominal Ø `d`.
pub fn coarse_pitch(d: f64) -> Option<f64> {
    series_pitch(ThreadSeries::Metric, d)
}

/// Pitch of nominal Ø `d` [mm] in a series (metric: coarse).
pub fn series_pitch(series: ThreadSeries, d: f64) -> Option<f64> {
    series_table(series).into_iter().find(|(_, n, _)| (n - d).abs() < 1e-3).map(|(_, _, p)| p)
}

/// Coarse thread whose core drill (nominal − pitch, DIN 336 / ISO 2306)
/// matches a hole of Ø `hole_d` within 0.15 mm.
#[cfg(test)]
pub fn suggest_internal(hole_d: f64) -> Option<(f64, f64)> {
    suggest_internal_in(ThreadSeries::Metric, hole_d)
}

/// Thread of a series whose core drill matches a hole of Ø `hole_d`
/// within 0.15 mm: metric D − P (DIN 336), inch D − 1/TPI (≈ 75 % thread,
/// Machinery's Handbook „tap drill sizes“) — both D − P.
pub fn suggest_internal_in(series: ThreadSeries, hole_d: f64) -> Option<(f64, f64)> {
    if series == ThreadSeries::Npt {
        // A straight hole anywhere in the core range (± 0.15 mm).
        return NPT_SIZES.iter().filter_map(|r| npt_geometry(r.1 * 25.4)).find_map(|g| {
            let (lo, hi) = npt_core_range(&g);
            (hole_d >= lo - 0.15 && hole_d <= hi + 0.15).then_some((g.od, g.pitch))
        });
    }
    series_table(series)
        .into_iter()
        .map(|(_, d, p)| (d, p, (d - p - hole_d).abs()))
        .filter(|t| t.2 <= 0.15)
        .min_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal))
        .map(|(d, p, _)| (d, p))
}

/// Thread depth [mm] of the profile.
pub fn thread_depth(pitch: f64, internal: bool) -> f64 {
    pitch * if internal { INTERNAL_DEPTH_PER_PITCH } else { EXTERNAL_DEPTH_PER_PITCH }
}

/// The thread mill as the ride needs it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreadTool {
    /// Cutting Ø at the tooth tips.
    pub diameter: f64,
    /// Fixed pitch of a multi-form mill; 0 = single-profile mill.
    pub pitch: f64,
    /// Tooth rows (1 = single profile).
    pub rows: u32,
    /// Neck Ø behind the teeth (0 = shank as thick as the teeth).
    pub neck_d: f64,
    /// Length the teeth and neck reach from the tip.
    pub reach: f64,
}

/// The feature as the ride needs it (local frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreadSite {
    /// Wall radius: the hole (minor / core drill) or the boss (major).
    pub wall_r: f64,
    /// Feature depth below the top (positive).
    pub depth: f64,
    /// Through hole (the tip may run one lead past the thread's end).
    pub through: bool,
}

/// Resolved thread: the spec completed from the feature.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ResolvedThread {
    pub series: ThreadSeries,
    /// Nominal Ø of the designation (NPT: the pipe OD).
    pub nominal: f64,
    /// Major Ø at the top of the thread (z 0) [mm].
    pub d: f64,
    /// Radius change per mm of height (NPT internal +1/32: narrower going
    /// down; external −1/32: wider going down; else 0).
    pub taper: f64,
    pub pitch: f64,
    pub internal: bool,
    pub right_hand: bool,
    pub length: f64,
    pub starts: u32,
    pub passes: u32,
    pub spring_pass: bool,
    pub depth: f64,
}

impl ResolvedThread {
    /// „M12×1.75“, „1/4-20 UNC“.
    pub fn designation(&self) -> String {
        designation_of(self.series, self.nominal, self.pitch, self.right_hand)
    }
}

impl ThreadSpec {
    /// Complete the spec from the feature (nominal Ø and pitch from the hole
    /// or boss, length from its depth) and check it.
    pub fn resolve(&self, site: &ThreadSite) -> Result<ResolvedThread, String> {
        let wall_d = 2.0 * site.wall_r;
        let se = self.series;
        let name = |d: f64| match se {
            ThreadSeries::Metric => format!("M{d}"),
            _ => format!("Ø{d:.3} mm {}", se.label()),
        };
        let (d, pitch) = match (self.nominal_d > 0.0, self.pitch > 0.0) {
            (true, true) => (self.nominal_d, self.pitch),
            (true, false) => (
                self.nominal_d,
                series_pitch(se, self.nominal_d).ok_or_else(|| t!("thread.not_in_table", name = name(self.nominal_d)))?,
            ),
            (false, _) if self.internal => {
                let (d, p) = suggest_internal_in(se, wall_d)
                    .ok_or_else(|| t!("thread.no_thread_for_hole", series = se.label(), d = format!("{wall_d:.2}")))?;
                (d, if self.pitch > 0.0 { self.pitch } else { p })
            }
            (false, _) => {
                let d = series_table(se).into_iter().map(|(_, n, _)| n).find(|n| (n - wall_d).abs() <= 0.1).unwrap_or(wall_d);
                (d, if self.pitch > 0.0 { self.pitch } else { series_pitch(se, d).ok_or_else(|| t!("thread.boss_not_thread", series = se.label(), d = format!("{wall_d:.2}")))? })
            }
        };
        let des = designation(se, d, pitch);
        if !(d.is_finite() && pitch.is_finite() && d > 0.0 && pitch > 0.0 && pitch < 0.5 * d) {
            return Err(t!("thread.invalid", des = des));
        }
        if se == ThreadSeries::Npt {
            return self.resolve_npt(site, d, pitch, des);
        }
        let depth = thread_depth(pitch, self.internal);
        if self.internal {
            // The core hole lies inside the thread: wall between minor and major.
            let minor = d - 2.0 * depth;
            if wall_d < minor - 0.05 || wall_d > d - 0.01 {
                return Err(t!("thread.hole_mismatch", d = format!("{wall_d:.2}"), des = des, lo = format!("{minor:.2}"), hi = format!("{:.2}", d - pitch)));
            }
        } else if (wall_d - d).abs() > 0.1 * d.max(1.0) {
            return Err(t!("thread.boss_mismatch", d = format!("{wall_d:.2}"), des = des));
        }
        let length = if self.length > 0.0 { self.length } else { site.depth };
        if !(length > 0.0 && length <= site.depth + 1e-6) {
            return Err(t!("thread.longer_than_depth", len = format!("{length:.2}"), depth = format!("{:.2}", site.depth)));
        }
        Ok(ResolvedThread {
            series: se,
            nominal: d,
            taper: 0.0,
            d,
            pitch,
            internal: self.internal,
            right_hand: self.right_hand,
            length,
            starts: self.starts.clamp(1, 8),
            passes: self.passes.clamp(1, 10),
            spring_pass: self.spring_pass,
            depth,
        })
    }

    /// NPT: the cone from the table (internal: major Ø E1 + 0.8·P at the
    /// face, narrowing down; external: E0 + 0.8·P at the pipe end, widening
    /// down), length L2 unless given, a straight core hole within the
    /// thread at its deepest point.
    fn resolve_npt(&self, site: &ThreadSite, od: f64, pitch: f64, des: String) -> Result<ResolvedThread, String> {
        let g = npt_geometry(od).filter(|g| (g.pitch - pitch).abs() < 1e-4).ok_or_else(|| t!("thread.not_npt", des = des))?;
        let depth = NPT_DEPTH_PER_PITCH * pitch;
        let wall_d = 2.0 * site.wall_r;
        let length = if self.length > 0.0 { self.length } else { g.l2.min(site.depth) };
        if !(length > 0.0 && length <= site.depth + 1e-6) {
            return Err(t!("thread.longer_than_depth", len = format!("{length:.2}"), depth = format!("{:.2}", site.depth)));
        }
        let taper_r = 0.5 * NPT_TAPER;
        let (d, taper) = if self.internal {
            let d = g.e1 + depth;
            // Deepest point: the narrowest thread; the straight hole must lie
            // between its minor and major Ø.
            let (minor_b, major_b) = (d - 2.0 * depth - NPT_TAPER * length, d - NPT_TAPER * length);
            if wall_d < minor_b - 0.05 || wall_d > major_b - 0.01 {
                let (lo, hi) = npt_core_range(&g);
                return Err(t!("thread.npt_hole_mismatch", d = format!("{wall_d:.2}"), des = des, lo = format!("{lo:.2}"), hi = format!("{hi:.2}")));
            }
            (d, taper_r)
        } else {
            if (wall_d - g.od).abs() > 0.02 * g.od.max(1.0) + 0.1 {
                return Err(t!("thread.npt_boss_mismatch", d = format!("{wall_d:.2}"), des = des, od = format!("{:.2}", g.od)));
            }
            (g.e0 + depth, -taper_r)
        };
        Ok(ResolvedThread {
            series: ThreadSeries::Npt,
            nominal: g.od,
            d,
            taper,
            pitch,
            internal: self.internal,
            right_hand: self.right_hand,
            length,
            starts: self.starts.clamp(1, 8),
            passes: self.passes.clamp(1, 10),
            spring_pass: self.spring_pass,
            depth,
        })
    }
}

/// The feature as a thread site: a hole is internal (its Ø the core
/// hole), a boss external (its Ø the major Ø).
pub fn site_of(kind: crate::cam::feature::FeatureKind, primary: f64, depth: f64, hole: crate::cam::feature::HoleKind) -> ThreadSite {
    ThreadSite {
        wall_r: 0.5 * primary,
        depth: depth.max(0.0),
        // A boss stands on a shoulder: never past its foot.
        through: kind == crate::cam::feature::FeatureKind::Hole && hole == crate::cam::feature::HoleKind::Through,
    }
}

/// Start values of a solid carbide thread mill (TiCN) for a material and
/// cutter Ø: (vc [m/min], fz [mm] at the cutting edge). EMUGE-FRANKEN
/// thread mill catalogue GZ309010, p. 283 (GF / GF-Z, VHM, TiCN): vc the
/// lower end of the range, fz the middle of the range of the Ø class
/// (d1 ≤ 4 / ≤ 8 / > 8 mm; K and H give no d1 ≤ 4 value — the ≤ 8 one is
/// used). `None`: wood, plastics, composites (no row).
pub fn emuge_start(material: crate::cam::work_material::Material, d: f64) -> Option<(f64, f64)> {
    use crate::cam::work_material::{Material as M, MaterialGroup as G};
    // (vc, fz ≤4, fz ≤8, fz >8) per EMUGE row.
    let row: (f64, f64, f64, f64) = match material.base() {
        M::Bronze => (100.0, 0.024, 0.055, 0.10),
        M::Steel42CrMo4 | M::Steel1_2312 => (40.0, 0.0175, 0.04, 0.08),
        M::Gjs400 => (80.0, 0.055, 0.055, 0.10),
        M::Ti6Al4V => (30.0, 0.0165, 0.04, 0.07),
        M::Inconel718 => (30.0, 0.0115, 0.03, 0.055),
        _ => match material.group() {
            G::AluWrought | G::AluCast | G::Copper => (150.0, 0.03, 0.065, 0.135),
            G::Steel => (60.0, 0.0225, 0.055, 0.10),
            G::Stainless => (40.0, 0.0165, 0.04, 0.08),
            G::CastIron => (100.0, 0.055, 0.055, 0.10),
            G::Titanium | G::Hrsa => (30.0, 0.0115, 0.03, 0.055),
            G::Hardened => (30.0, 0.0275, 0.0275, 0.055),
            G::Wood | G::Plastic | G::Composite => return None,
        },
    };
    let fz = if d <= 4.0 { row.1 } else if d <= 8.0 { row.2 } else { row.3 };
    Some((row.0, fz))
}

/// The ring a thread operation is meant to cut, for the engagement guard
/// and the part check: centre on the axis (world, at the top), inner and
/// outer radius, world z range. Only with a vertical tool axis (`None`
/// otherwise: the full checks apply and refuse).
pub fn ring_of(job: &crate::cam::toolpath_job::ToolpathJobSpec) -> Option<ThreadRingZone> {
    use crate::cam::operations::OperationKind as K;
    if !matches!(job.operation_kind, K::ThreadMilling | K::Tapping) {
        return None;
    }
    let axis = crate::cam::toolpath_gen::cut_approach_for_job(job).normalize_or_zero();
    if (axis - DVec3::Z).length() > 1e-6 {
        return None;
    }
    let depth = job.depth.max(job.feature.depth).max(0.0);
    let site = site_of(job.feature.kind, job.feature.primary, depth, job.feature.hole_kind);
    let t = if job.operation_kind == K::Tapping {
        crate::cam::tapping::resolve(&job.thread, job.feature.kind, job.feature.primary, depth, job.feature.hole_kind).ok()?.0
    } else {
        job.thread.resolve(&site).ok()?
    };
    // The ride's local origin: the axis at the top (the cut frame of the
    // job; the feature's position is its centroid).
    let c = crate::cam::toolpath_gen::cut_frame_for_job(job).world(DVec3::ZERO);
    // The wall side stays straight (never wider inward); the thread side
    // follows the cone of a taper thread.
    let (r_in, r_out, taper_in, taper_out) = if t.internal {
        (site.wall_r, 0.5 * t.d + 0.05, 0.0, t.taper)
    } else {
        (0.5 * t.d - t.depth - 0.05, site.wall_r, t.taper, 0.0)
    };
    let lead = t.pitch * t.starts as f64;
    // A tap's lead chamfer goes below the last full thread.
    let below = if job.operation_kind == K::Tapping { crate::cam::tapping::LEAD_PITCHES * t.pitch + 0.5 } else { 2.0 * lead };
    Some(ThreadRingZone { c, r_in, r_out, taper_in, taper_out, z_lo: c.z - t.length - below, z_hi: c.z + 0.5, internal: t.internal })
}

/// The zone a thread operation is meant to cut (world): about the vertical
/// axis through `c`, radii at the top `c.z`, each changing by its taper
/// per mm of height (r(z) = r + taper·(z − c.z)), between `z_lo` and `z_hi`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreadRingZone {
    pub c: DVec3,
    pub r_in: f64,
    pub r_out: f64,
    pub taper_in: f64,
    pub taper_out: f64,
    pub z_lo: f64,
    pub z_hi: f64,
    /// Internal thread: the wall (core hole) is the inner side.
    pub internal: bool,
}

impl ThreadRingZone {
    /// Radii at height `z`.
    pub fn radii_at(&self, z: f64) -> (f64, f64) {
        (self.r_in + self.taper_in * (z - self.c.z), self.r_out + self.taper_out * (z - self.c.z))
    }

    /// The widest annulus over the zone (for a z-map, which has no height
    /// per radius): inner the smallest, outer the largest radius.
    pub fn widest(&self) -> (f64, f64) {
        let (a_in, a_out) = self.radii_at(self.z_lo);
        let (b_in, b_out) = self.radii_at(self.c.z);
        (a_in.min(b_in), a_out.max(b_out))
    }

    /// Heights in [z_lo, z_hi] where distance `d` from the axis lies in the
    /// zone (`None`: nowhere). Both bounds are linear in z.
    pub fn z_range_at(&self, d: f64) -> Option<(f64, f64)> {
        let (mut lo, mut hi) = (self.z_lo, self.z_hi);
        // r_in(z) ≤ d and d ≤ r_out(z), each r(z) = r + k·(z − c.z).
        for (r, k, inner) in [(self.r_in, self.taper_in, true), (self.r_out, self.taper_out, false)] {
            // inner: r + k·(z − cz) ≤ d; outer: r + k·(z − cz) ≥ d.
            let g = if inner { d - r } else { r - d }; // need  s·k·(z − cz) ≤ g, s = ±1
            let k = if inner { k } else { -k };
            if k.abs() < 1e-12 {
                if g < 0.0 {
                    return None;
                }
            } else if k > 0.0 {
                hi = hi.min(self.c.z + g / k);
            } else {
                lo = lo.max(self.c.z + g / k);
            }
        }
        (hi > lo).then_some((lo, hi))
    }
}

/// Note on a straight core hole in an NPT fitting: smaller than the minor Ø
/// at the face, a single-profile cutter leaves the crests there above the
/// basic profile down to the depth where the cone reaches the hole.
pub fn npt_crest_note(t: &ResolvedThread, site: &ThreadSite) -> Option<String> {
    if t.series != ThreadSeries::Npt || !t.internal {
        return None;
    }
    let minor_face = t.d - 2.0 * t.depth;
    let wall_d = 2.0 * site.wall_r;
    (wall_d < minor_face - 0.01).then(|| {
        let s = (minor_face - wall_d) / NPT_TAPER;
        t!(
            "thread.npt_crest_note",
            d = format!("{wall_d:.2}"),
            depth = format!("{:.1}", s.min(t.length)),
            minor = format!("{minor_face:.2}")
        )
    })
}

/// Radius [mm] a thread path removes in the material model: the tool radius
/// less the thread depth beyond the wall, so the model never takes the
/// thread ring as removed. A z-map cannot hold the helical crests; the
/// ring stays material for every later operation (the safe side).
/// `None` for other operations or a thread that does not resolve.
pub fn removal_radius(job: &crate::cam::toolpath_job::ToolpathJobSpec) -> Option<f64> {
    // A tap cuts the thread about its own axis: only the core hole.
    if job.operation_kind == crate::cam::operations::OperationKind::Tapping {
        return Some((0.5 * job.feature.primary).min(0.5 * job.tool.diameter).max(0.01));
    }
    if job.operation_kind != crate::cam::operations::OperationKind::ThreadMilling {
        return None;
    }
    let depth = job.depth.max(job.feature.depth).max(0.0);
    let site = site_of(job.feature.kind, job.feature.primary, depth, job.feature.hole_kind);
    let rt = 0.5 * job.tool.diameter;
    let t = match job.thread.resolve(&site) {
        Ok(t) => t,
        // Unresolved: no path either; remove nothing beyond the axis.
        Err(_) => return Some(0.01),
    };
    let beyond = if t.internal { 0.5 * t.d - site.wall_r } else { site.wall_r - (0.5 * t.d - t.depth) };
    Some((rt - beyond.max(0.0)).max(0.01))
}

/// The largest thread mill whose ride fits the thread (core hole, neck,
/// reach, pitch).
pub fn pick_tool(spec: &ThreadSpec, site: &ThreadSite, tools: &[crate::cam::tool::CuttingToolSpec]) -> Option<crate::scene::object_id::ToolId> {
    let t = spec.resolve(site).ok()?;
    tools
        .iter()
        .filter(|tl| tl.kind == crate::cam::tool::ToolKind::ThreadMill)
        .filter(|tl| ride(&t, site, &tool_of(tl), 5.0).is_ok())
        .max_by(|a, b| crate::cam::tool::by_work(a, b).then(a.diameter.total_cmp(&b.diameter)).then(b.id.0.cmp(&a.id.0)))
        .map(|tl| tl.id)
}

/// Hint of the feature tree: a hole whose Ø matches the core drill of a
/// table thread (D − P within 0.15 mm; NPT: its straight core range):
/// metric when one matches, else the closest UNC / UNF / NPT. Only a hint: the same Ø can be a clearance hole.
pub fn core_hole_hint(f: &crate::cam::feature::CamFeature) -> Option<(ThreadSeries, f64, f64)> {
    if f.kind != crate::cam::feature::FeatureKind::Hole || f.dimensions.primary <= 0.0 {
        return None;
    }
    let hole = f.dimensions.primary;
    if let Some((d, p)) = suggest_internal_in(ThreadSeries::Metric, hole) {
        return Some((ThreadSeries::Metric, d, p));
    }
    [ThreadSeries::Unc, ThreadSeries::Unf, ThreadSeries::Npt]
        .into_iter()
        .filter_map(|se| suggest_internal_in(se, hole).map(|(d, p)| (se, d, p, (d - p - hole).abs())))
        .min_by(|a, b| a.3.partial_cmp(&b.3).unwrap_or(std::cmp::Ordering::Equal))
        .map(|(se, d, p, _)| (se, d, p))
}

/// Core hole Ø [mm] that is drilled for a thread: D − P (DIN 336; inch
/// D − 1/TPI), NPT the smallest straight core hole (E0 − 0.8·P).
pub fn core_drill_d(series: ThreadSeries, d: f64, pitch: f64) -> f64 {
    match series {
        ThreadSeries::Npt => npt_geometry(d).map_or(d - pitch, |g| npt_core_range(&g).0),
        _ => d - pitch,
    }
}

/// Assign the threads of a STEP scan to the recognised holes and bosses
/// (scan sites placed like the parts, see `step_threads`): axis
/// parallel (≤ 1°) and on the same line (≤ 0.1 mm), and the Ø fits — the
/// item's own face, or a thread cylinder (nominal Ø) over a hole between
/// minor and nominal Ø / a boss at the nominal Ø. A hole modelled at the
/// nominal Ø gets the core hole as its Ø (that is what is drilled).
/// Returns the summary line (`None`: nothing in the file).
pub fn assign_step_threads(features: &mut [crate::cam::feature::CamFeature], scan: &crate::cad::step_threads::StepThreadScan) -> Option<String> {
    use crate::cam::feature::{FeatureKind, FeatureThread};
    if scan.threads.is_empty() && scan.skipped.is_empty() {
        return None;
    }
    let cos_tol = 1.0f64.to_radians().cos();
    let (mut matched, mut open) = (0usize, 0usize);
    let mut names: Vec<String> = Vec::new();
    for t in &scan.threads {
        let sp = &t.spec;
        let des = designation_of(sp.series, sp.nominal_d, sp.pitch, sp.right_hand);
        for site in &t.sites {
            let dir = site.dir.normalize_or_zero();
            let hit = features.iter_mut().find(|f| {
                if !matches!(f.kind, FeatureKind::Hole | FeatureKind::Boss) || f.step_thread.is_some() {
                    return false;
                }
                let ax = f.orientation.normalize_or_zero();
                let off = f.position - site.point;
                if ax.dot(dir).abs() < cos_tol || (off - dir * off.dot(dir)).length() > 0.1 {
                    return false;
                }
                let d = f.dimensions.primary;
                let own_face = (0.5 * d - site.radius).abs() < 0.02;
                let cylinder = (site.radius - 0.5 * sp.nominal_d).abs() < 0.02
                    && if f.kind == FeatureKind::Hole {
                        let minor = sp.nominal_d - 2.0 * thread_depth(sp.pitch, true);
                        d >= minor - 0.1 && d <= sp.nominal_d + 0.02
                    } else {
                        (d - sp.nominal_d).abs() <= 0.1
                    };
                own_face || cylinder
            });
            let Some(f) = hit else {
                open += 1;
                continue;
            };
            let internal = f.kind == FeatureKind::Hole;
            let mut modeled_d = None;
            if internal && (f.dimensions.primary - sp.nominal_d).abs() <= 0.05 {
                // Modelled at the nominal Ø: drill the core hole.
                let core = core_drill_d(sp.series, sp.nominal_d, sp.pitch);
                modeled_d = Some(f.dimensions.primary);
                f.dimensions.primary = core;
                f.name = t!("thread.feature_core_name", name = f.name, core = format!("{core:.2}"), des = des);
            }
            f.step_thread = Some(FeatureThread {
                series: sp.series,
                nominal_d: sp.nominal_d,
                pitch: sp.pitch,
                pitch_assumed: sp.pitch_assumed,
                internal,
                length: site.length.unwrap_or(0.0),
                text: sp.text.clone().unwrap_or_default(),
                class: sp.class.clone().unwrap_or_default(),
                modeled_d,
                right_hand: sp.right_hand,
            });
            matched += 1;
            if !names.contains(&des) {
                names.push(des.clone());
            }
        }
    }
    let mut line = t!("thread.step_summary", n = matched);
    if !names.is_empty() {
        line.push_str(&format!(" ({})", names.join(", ")));
    }
    if open > 0 {
        line.push_str(&t!("thread.step_unmatched", n = open));
    }
    if !scan.skipped.is_empty() {
        line.push_str(&t!("thread.step_skipped", n = scan.skipped.len(), list = scan.skipped.join("; ")));
    }
    Some(line)
}

/// The ride's view of a thread mill.
pub fn tool_of(tool: &crate::cam::tool::CuttingToolSpec) -> ThreadTool {
    ThreadTool {
        diameter: tool.diameter,
        pitch: tool.thread_pitch,
        rows: tool.thread_rows.max(1),
        neck_d: tool.neck_diameter.unwrap_or(0.0),
        reach: if tool.reach_length > 0.0 { tool.reach_length } else { tool.flute_length },
    }
}

/// One point of the ride and whether it is a feed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RidePoint {
    pub p: DVec3,
    pub feed: bool,
    /// Feed factor at the tool centre (edge feed × factor).
    pub feed_factor: f64,
}

/// Tool-centre radii of the radial passes (equal chip area: cumulative
/// depth T·√(i/n)), the last repeated for a spring pass.
pub fn pass_radii(t: &ResolvedThread, site: &ThreadSite, tool_r: f64) -> Vec<f64> {
    let (first, last) = if t.internal {
        (site.wall_r - tool_r, 0.5 * t.d - tool_r)
    } else {
        (site.wall_r + tool_r, 0.5 * t.d - t.depth + tool_r)
    };
    let n = t.passes.max(1);
    let mut v: Vec<f64> = (1..=n).map(|i| first + (last - first) * (i as f64 / n as f64).sqrt()).collect();
    if t.spring_pass {
        v.push(last);
    }
    v
}

/// The whole ride (tool centre, local frame; `clear` = retract height):
/// per start and radial pass a tangential lead-in, the helix, a tangential
/// lead-out. Refuses a tool that does not fit.
pub fn ride(t: &ResolvedThread, site: &ThreadSite, tool: &ThreadTool, clear: f64) -> Result<Vec<RidePoint>, String> {
    let rt = 0.5 * tool.diameter;
    if !(rt > 0.0) {
        return Err(t!("thread.tool_no_diameter").into());
    }
    if tool.rows > 1 && tool.pitch > 0.0 && (tool.pitch - t.pitch).abs() > 1e-3 {
        return Err(t!("thread.multi_pitch_mismatch", tool = tool.pitch, p = t.pitch));
    }
    if tool.rows > 1 && t.taper != 0.0 {
        return Err(t!("thread.taper_single_tooth", des = t.designation()));
    }
    let radii = pass_radii(t, site, rt);
    let r_final = *radii.last().unwrap();
    if t.internal {
        if tool.diameter >= 2.0 * site.wall_r - 0.05 {
            return Err(t!("thread.tool_too_big_hole", d = format!("{:.2}", tool.diameter), hole = format!("{:.2}", 2.0 * site.wall_r)));
        }
        // A taper thread is narrowest at its deepest point.
        if r_final - t.taper.abs() * (t.length + t.pitch * t.starts as f64) <= 0.05 {
            return Err(t!("thread.tool_too_big", d = format!("{:.2}", tool.diameter), des = t.designation()));
        }
        // The neck must stay off the thread crests (minor Ø) on the final pass.
        let neck = if tool.neck_d > 0.0 { tool.neck_d } else { tool.diameter };
        if tool.neck_d > 0.0 && r_final + 0.5 * neck > site.wall_r - 0.05 {
            return Err(t!("thread.neck_hits", neck = format!("{neck:.2}"), hole = format!("{:.2}", 2.0 * site.wall_r)));
        }
    }
    let lead = t.pitch * t.starts as f64;
    // Thread from the top (z 0) down to −length; through: one lead further.
    let rows = tool.rows.max(1) as f64;
    let z_top = 0.0;
    let z_end = -t.length - if site.through { lead } else { 0.0 };
    let floor = if site.through { f64::NEG_INFINITY } else { -site.depth + FLOOR_CLEARANCE_MM };
    if tool.reach > 0.0 && t.length + if site.through { lead } else { 0.0 } > tool.reach + 1e-6 {
        return Err(t!("thread.beyond_reach", len = format!("{:.1}", t.length), reach = format!("{:.1}", tool.reach)));
    }
    // Ccw internal, cw external (climb with M3); right hand rises ccw.
    let ccw = t.internal;
    let rises = ccw == t.right_hand;
    // Tip heights the helix covers: from the thread's end to where the top
    // tooth row reaches the top (a multi-form mill one lead at least).
    let lead_rise = 0.25 * lead;
    // Blind hole: the lead-in below the helix stays above the floor (the
    // last groove may end short of the floor, as with every thread mill).
    let z_lo = z_end.max(floor + lead_rise);
    let z_hi = (z_top - (rows - 1.0) * t.pitch).max(z_lo + lead);
    let s = if ccw { 1.0 } else { -1.0 };
    let e = if t.internal { -1.0 } else { 1.0 };
    let mut out = Vec::new();
    let push = |out: &mut Vec<RidePoint>, p: DVec3, feed: bool, f: f64| {
        out.push(RidePoint { p, feed, feed_factor: f });
    };
    for start in 0..t.starts {
        let a_off = TAU * start as f64 / t.starts as f64;
        for &r_top in &radii {
            // Radius of this pass at height z (a taper thread: the cone).
            let r_at = |z: f64| r_top + t.taper * z;
            // Edge radius over centre radius: the programmed (centre) feed.
            let factor_at = |r: f64| if t.internal { r / (r + rt) } else { r / (r - rt).max(1e-6) };
            let r = r_top;
            let factor = factor_at(r);
            let rate = lead / (TAU * r); // z per unit XY path on the helix
            // Helix from z_a to z_b (tip), sense s, angle a0 at z_a.
            let (z_a, z_b) = if rises { (z_lo, z_hi) } else { (z_hi, z_lo) };
            let dz_sign = if rises { 1.0 } else { -1.0 };
            let turns = (z_b - z_a).abs() / lead;
            let a0 = a_off;
            // Lead arc: radius ρ, centre (r + eρ)·û(a0), sense −e·s; internal
            // a half circle from the axis, external a quarter from outside.
            // (A taper thread: each arc at the radius of its end of the helix.)
            let (r_a, r_b) = (r_at(z_a), r_at(z_b));
            let sweep = if t.internal { PI } else { 0.5 * PI };
            let rho_of = |r: f64| if t.internal { 0.5 * r } else { rt.max(0.5) };
            let rho = rho_of(r_a);
            let arc_len = rho * sweep;
            let z_in = z_a - dz_sign * rate * arc_len;
            let u0 = DVec3::new(a0.cos(), a0.sin(), 0.0);
            let c_in = u0 * (r_a + e * rho);
            let sp = -e * s;
            let phi_t = (-e * u0.y).atan2(-e * u0.x); // direction C → T
            let arc = |c: DVec3, rho: f64, phi_from: f64, sense: f64, sweep: f64, z_from: f64, z_to: f64, steps: usize| -> Vec<DVec3> {
                (0..=steps)
                    .map(|i| {
                        let k = i as f64 / steps as f64;
                        let phi = phi_from + sense * sweep * k;
                        DVec3::new(c.x + rho * phi.cos(), c.y + rho * phi.sin(), z_from + (z_to - z_from) * k)
                    })
                    .collect()
            };
            let steps_of = |rad: f64, ang: f64| -> usize {
                let da = 2.0 * (1.0 - CHORD_TOL_MM / rad.max(CHORD_TOL_MM * 2.0)).clamp(-1.0, 1.0).acos();
                ((ang / da.max(1e-3)).ceil() as usize).clamp(8, 2000)
            };
            let lead_in = arc(c_in, rho, phi_t - sp * sweep, sp, sweep, z_in, z_a, steps_of(rho, sweep));
            // Approach the lead-in start: internal over the axis (in the
            // core hole's air), external beside the boss.
            let p_start = lead_in[0];
            push(&mut out, DVec3::new(p_start.x, p_start.y, clear), false, 1.0);
            push(&mut out, DVec3::new(p_start.x, p_start.y, z_in), true, 1.0);
            for p in &lead_in[1..] {
                push(&mut out, *p, true, factor);
            }
            let n = steps_of(r, TAU * turns).max(1);
            for i in 1..=n {
                let k = i as f64 / n as f64;
                let a = a0 + s * TAU * turns * k;
                let z = z_a + (z_b - z_a) * k;
                let rr = r_at(z);
                push(&mut out, DVec3::new(rr * a.cos(), rr * a.sin(), z), true, factor_at(rr));
            }
            // Lead-out: the mirror arc at the end angle, rising on.
            let a1 = a0 + s * TAU * turns;
            let u1 = DVec3::new(a1.cos(), a1.sin(), 0.0);
            let rho = rho_of(r_b);
            let c_out = u1 * (r_b + e * rho);
            let phi_e = (-e * u1.y).atan2(-e * u1.x);
            let z_out = z_b + dz_sign * rate * rho * sweep;
            let lead_out = arc(c_out, rho, phi_e, sp, sweep, z_b, z_out, steps_of(rho, sweep));
            for p in &lead_out[1..] {
                push(&mut out, *p, true, factor);
            }
            let p_end = *lead_out.last().unwrap();
            push(&mut out, DVec3::new(p_end.x, p_end.y, clear), false, 1.0);
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn m6_hole() -> (ResolvedThread, ThreadSite) {
        let site = ThreadSite { wall_r: 2.5, depth: 12.0, through: true };
        (ThreadSpec::default().resolve(&site).unwrap(), site)
    }

    fn tool(d: f64) -> ThreadTool {
        ThreadTool { diameter: d, pitch: 0.0, rows: 1, neck_d: 0.0, reach: 30.0 }
    }

    #[test]
    fn iso_depths_and_suggestion() {
        // ISO 68-1 / ISO 724 / ISO 965-1.
        assert!((thread_depth(1.0, true) - 0.5413).abs() < 1e-4);
        assert!((thread_depth(1.5, false) - 0.9202).abs() < 1e-4);
        assert!((5.0 / 8.0 * H_PER_PITCH - INTERNAL_DEPTH_PER_PITCH).abs() < 1e-9);
        assert!((17.0 / 24.0 * H_PER_PITCH - EXTERNAL_DEPTH_PER_PITCH).abs() < 1e-9);
        // Core drill = nominal − pitch.
        assert_eq!(suggest_internal(5.0), Some((6.0, 1.0)));
        assert_eq!(suggest_internal(8.5), Some((10.0, 1.5)));
        assert_eq!(suggest_internal(10.2), Some((12.0, 1.75)));
        assert_eq!(suggest_internal(7.3), None);
        let (t, _) = m6_hole();
        assert_eq!((t.d, t.pitch, t.length), (6.0, 1.0, 12.0));
    }

    #[test]
    fn ride_reaches_the_major_diameter_with_the_pitch_and_climbs() {
        let (t, site) = m6_hole();
        let pts = ride(&t, &site, &tool(4.0), 5.0).unwrap();
        // The helix: tool-centre radius D/2 − R, rising (right hand, internal
        // ccw) one pitch per turn.
        let helix: Vec<&RidePoint> = pts.iter().filter(|p| p.feed && (p.p.truncate().length() - 1.0).abs() < 1e-9).collect();
        assert!(helix.len() > 100);
        let mut turn = 0.0;
        for w in helix.windows(2) {
            let (a, b) = (w[0].p, w[1].p);
            let da = (a.x * b.y - a.y * b.x).atan2(a.x * b.x + a.y * b.y);
            assert!(da > 0.0, "ccw");
            turn += da;
            // dz = pitch · dθ / 2π
            assert!(((b.z - a.z) - t.pitch * da / TAU).abs() < 1e-6);
        }
        // Through hole: from one lead below the thread's end to the top.
        let zs: Vec<f64> = helix.iter().map(|p| p.p.z).collect();
        let (lo, hi) = (zs.iter().cloned().fold(f64::MAX, f64::min), zs.iter().cloned().fold(f64::MIN, f64::max));
        assert!((hi - 0.0).abs() < 1e-6 && (lo + 13.0).abs() < 1e-6, "{lo} {hi}");
        assert!((turn / TAU - 13.0).abs() < 1e-6);
        // Centre feed: edge radius 3, centre radius 1 → 1/3.
        assert!((helix[1].feed_factor - 1.0 / 3.0).abs() < 1e-9);
        // Lead-in starts on the axis, tangent at the helix start.
        let first_feed = pts.iter().position(|p| p.feed).unwrap();
        assert!(pts[first_feed].p.truncate().length() < 1e-9);
        // Never outside the major Ø (tool edge), never below the thread end − lead/4.
        for p in &pts {
            assert!(p.p.truncate().length() + 2.0 <= 3.0 + 1e-9);
        }
    }

    #[test]
    fn hand_starts_passes_and_external() {
        let site = ThreadSite { wall_r: 5.1, depth: 10.0, through: false };
        // Core hole Ø10.2 → M12×1.75; left hand descends ccw; two starts;
        // three passes and a spring pass.
        let spec = ThreadSpec { right_hand: false, starts: 2, passes: 3, spring_pass: true, ..Default::default() };
        let t = spec.resolve(&site).unwrap();
        assert_eq!((t.d, t.pitch), (12.0, 1.75));
        let radii = pass_radii(&t, &site, 3.0);
        assert_eq!(radii.len(), 4);
        assert!((radii[0] - (2.1 + 0.9 * (1.0f64 / 3.0).sqrt())).abs() < 1e-9);
        assert!((radii[3] - 3.0).abs() < 1e-9 && (radii[2] - 3.0).abs() < 1e-9);
        let pts = ride(&t, &site, &tool(6.0), 5.0).unwrap();
        // Blind: the tip stays above the floor.
        assert!(pts.iter().all(|p| p.p.z >= -10.0 + FLOOR_CLEARANCE_MM - 1e-9));
        // 2 starts × 4 passes = 8 rides, each from and back to the clearance.
        assert_eq!(pts.iter().filter(|p| !p.feed && p.p.z == 5.0).count(), 16);
        // External M10 on a Ø10 boss: cw, tool outside, final radius
        // 5 − 0.9202 + R.
        let boss = ThreadSite { wall_r: 5.0, depth: 15.0, through: true };
        let ext = ThreadSpec { internal: false, ..Default::default() }.resolve(&boss).unwrap();
        assert_eq!((ext.d, ext.pitch), (10.0, 1.5));
        let pts = ride(&ext, &boss, &tool(8.0), 5.0).unwrap();
        let rf = 5.0 - thread_depth(1.5, false) + 4.0;
        assert!(pts.iter().filter(|p| p.feed).all(|p| p.p.truncate().length() >= rf - 1e-9));
        assert!(pts.iter().any(|p| (p.p.truncate().length() - rf).abs() < 1e-9));
    }

    #[test]
    fn refusals_by_name() {
        let (t, site) = m6_hole();
        assert!(ride(&t, &site, &tool(5.0), 5.0).unwrap_err().contains("zu groß"));
        let multi = ThreadTool { diameter: 4.0, pitch: 1.25, rows: 5, neck_d: 0.0, reach: 30.0 };
        assert!(ride(&t, &site, &multi, 5.0).unwrap_err().contains("Steigung"));
        let short = ThreadTool { reach: 8.0, ..tool(4.0) };
        assert!(ride(&t, &site, &short, 5.0).unwrap_err().contains("Reichweite"));
        let neck = ThreadTool { neck_d: 3.5, ..tool(4.0) };
        assert!(ride(&t, &site, &neck, 5.0).unwrap_err().contains("Hals"));
        let bad = ThreadSpec { nominal_d: 8.0, ..Default::default() }.resolve(&site);
        assert!(bad.unwrap_err().contains("passt nicht"));
    }

    /// EMUGE GZ309010 p. 283 start values (vc lower end, fz middle of the
    /// Ø class) and the tool library using them for a thread mill.
    #[test]
    fn emuge_start_values() {
        use crate::cam::work_material::Material as M;
        assert_eq!(emuge_start(M::C45, 6.0), Some((60.0, 0.055)));
        assert_eq!(emuge_start(M::Aluminum, 10.0), Some((150.0, 0.135)));
        assert_eq!(emuge_start(M::Inox1_4301, 3.0), Some((40.0, 0.0165)));
        assert_eq!(emuge_start(M::Hardened50, 3.0), Some((30.0, 0.0275)));
        assert_eq!(emuge_start(M::Wood, 6.0), None);
        let lib = crate::cam::tool_library::ToolLibrary::default();
        let mut t = lib.tools[0].clone();
        t.kind = crate::cam::tool::ToolKind::ThreadMill;
        t.diameter = 6.0;
        t.flutes = 3;
        t.spindle_rpm = 0.0;
        let c = lib.derive_cuts(&t, M::C45);
        let n = (60.0 * 1000.0 / (PI * 6.0)).clamp(lib.machine.spindle_rpm_min, lib.machine.spindle_rpm_max);
        assert!((c.spindle_rpm - n).abs() < 1.0, "{c:?}");
        assert!((c.feed - 0.055 * 3.0 * c.spindle_rpm).abs() < 1.0, "{c:?}");
    }

    /// Unified inch threads (ASME B1.1): table, tap drill D − 1/TPI, the
    /// same ISO 68-1 depths.
    #[test]
    fn unified_inch_series() {
        // 1/4-20 UNC: #7 drill Ø0.201" = 5.105 mm (Machinery's Handbook).
        let site = ThreadSite { wall_r: 0.5 * 5.105, depth: 15.0, through: true };
        let unc = ThreadSpec { series: ThreadSeries::Unc, ..Default::default() }.resolve(&site).unwrap();
        assert!((unc.d - 6.35).abs() < 1e-9 && (unc.pitch - 1.27).abs() < 1e-9, "{unc:?}");
        assert_eq!(unc.designation(), "1/4-20 UNC");
        assert!((unc.depth - 0.541_265_877_365 * 1.27).abs() < 1e-9);
        // 1/4-28 UNF: #3 drill Ø0.213" = 5.41 mm.
        let fine = ThreadSite { wall_r: 0.5 * 5.41, ..site };
        let unf = ThreadSpec { series: ThreadSeries::Unf, ..Default::default() }.resolve(&fine).unwrap();
        assert_eq!(unf.designation(), "1/4-28 UNF");
        // 1/2-13 UNC: 27/64" = 10.716 mm.
        assert_eq!(suggest_internal_in(ThreadSeries::Unc, 10.716).map(|(d, _)| d), Some(12.7));
        // Same hole, metric: no coarse thread with a Ø5.105 core (M6: 5.0 ± 0.15 → yes).
        assert_eq!(suggest_internal(5.105), Some((6.0, 1.0)));
        // External on a Ø6.35 boss, the table pitch; a ride fits a Ø4 cutter.
        let boss = ThreadSite { wall_r: 3.175, depth: 10.0, through: false };
        let ext = ThreadSpec { series: ThreadSeries::Unc, internal: false, ..Default::default() }.resolve(&boss).unwrap();
        assert_eq!(ext.designation(), "1/4-20 UNC");
        assert!(ride(&ext, &boss, &tool(4.0), 5.0).is_ok());
        // Not in the table: Ø and TPI.
        assert!(designation(ThreadSeries::Unc, 6.0, 1.0).contains("25.4 TPI"));
        // A wrong hole names the inch thread.
        let e = ThreadSpec { series: ThreadSeries::Unc, nominal_d: 12.7, ..Default::default() }.resolve(&site).unwrap_err();
        assert!(e.contains("1/2-13 UNC"), "{e}");
        // Stored operations without a series stay metric.
        let old: ThreadSpec = serde_json::from_str(r#"{"nominal_d": 8.0}"#).unwrap();
        assert_eq!(old.series, ThreadSeries::Metric);
    }

    /// NPT (ASME B1.20.1): table values, the cone of the ride, refusals.
    #[test]
    fn npt_taper_thread() {
        // E1 and L2 [inch] of the standard table (Wikipedia, ASME B1.20.1).
        for (od, e1, l2) in [(0.405, 0.37360, 0.2639), (0.540, 0.49163, 0.4018), (0.840, 0.77843, 0.5337), (1.315, 1.23863, 0.6828), (2.375, 2.29627, 0.7565)] {
            let g = npt_geometry(od * 25.4).unwrap();
            assert!((g.e1 / 25.4 - e1).abs() < 1e-5, "{od}: E1 {}", g.e1 / 25.4);
            assert!((g.l2 / 25.4 - l2).abs() < 1e-4, "{od}: L2 {}", g.l2 / 25.4);
        }
        // 1/8 NPT direct tapping drill Q = 0.332" = 8.43 mm in the core range.
        let (lo, hi) = npt_core_range(&npt_geometry(0.405 * 25.4).unwrap());
        assert!(lo - 0.15 <= 8.433 && 8.433 <= hi + 0.15, "{lo} {hi}");
        assert_eq!(suggest_internal_in(ThreadSeries::Npt, 8.433).map(|(d, _)| d), Some(0.405 * 25.4));
        // 1/4-18 NPT in a straight 7/16" hole.
        let site = ThreadSite { wall_r: 0.5 * 11.1125, depth: 20.0, through: true };
        let spec = ThreadSpec { series: ThreadSeries::Npt, ..Default::default() };
        let t = spec.resolve(&site).unwrap();
        assert_eq!(t.designation(), "1/4-18 NPT");
        assert!((t.depth - 0.8 * 25.4 / 18.0).abs() < 1e-9 && (t.taper - 1.0 / 32.0).abs() < 1e-12);
        assert!((t.length - 0.4018 * 25.4).abs() < 0.01, "{}", t.length);
        // The ride: the helix on the cone r(z) = r_top + z/32, never outside it.
        let tl = tool(6.0);
        let r_top = 0.5 * t.d - 3.0;
        let pts = ride(&t, &site, &tl, 5.0).unwrap();
        let (mut on, mut worst) = (0, f64::NEG_INFINITY);
        for p in pts.iter().filter(|p| p.feed) {
            let e = p.p.x.plane_len(p.p.y) - (r_top + p.p.z / 32.0);
            worst = worst.max(e);
            on += (e.abs() < 1e-9) as usize;
        }
        assert!(worst < 1e-6 && on > 100, "worst {worst}, on {on}");
        // Bottom narrower than top by L/16 on the diameter.
        let zs: Vec<f64> = pts.iter().filter(|p| p.feed).map(|p| p.p.z).collect();
        assert!(zs.iter().cloned().fold(0.0, f64::min) < -t.length + 1e-6);
        // Straight 7/16" hole below the minor Ø at the face: the crest note.
        assert!(npt_crest_note(&t, &site).is_some());
        let face = ThreadSite { wall_r: 0.5 * (t.d - 2.0 * t.depth), ..site };
        assert!(npt_crest_note(&spec.resolve(&face).unwrap(), &face).is_none());
        // A multi-form cutter cannot cut the cone.
        let multi = ThreadTool { pitch: t.pitch, rows: 4, ..tl };
        assert!(ride(&t, &site, &multi, 5.0).unwrap_err().contains("Einzahn"));
        // External on a 1/4" pipe (Ø13.716): widening down, outside the cone.
        let boss = ThreadSite { wall_r: 0.5 * 13.716, depth: 15.0, through: false };
        let ext = ThreadSpec { series: ThreadSeries::Npt, internal: false, ..Default::default() }.resolve(&boss).unwrap();
        assert!((ext.taper + 1.0 / 32.0).abs() < 1e-12);
        let r_top = 0.5 * ext.d - ext.depth + 3.0;
        let pe = ride(&ext, &boss, &tl, 5.0).unwrap();
        let inner = pe.iter().filter(|p| p.feed).map(|p| p.p.x.plane_len(p.p.y) - (r_top - p.p.z / 32.0)).fold(f64::INFINITY, f64::min);
        assert!(inner > -1e-6, "{inner}");
        // A hole that fits no NPT size.
        let bad = ThreadSpec { series: ThreadSeries::Npt, nominal_d: 0.540 * 25.4, ..Default::default() }
            .resolve(&ThreadSite { wall_r: 4.0, ..site });
        assert!(bad.unwrap_err().contains("1/4-18 NPT"));
    }

    /// The zone of a taper thread: per distance only the heights inside the cone.
    #[test]
    fn taper_zone_heights() {
        let z = ThreadRingZone { c: DVec3::ZERO, r_in: 5.0, r_out: 6.0, taper_in: 0.0, taper_out: 1.0 / 32.0, z_lo: -10.0, z_hi: 0.5, internal: true };
        // r_out(z) = 6 + z/32: at d 5.9 the cone reaches down to z −3.2.
        let (lo, hi) = z.z_range_at(5.9).unwrap();
        assert!((lo + 3.2).abs() < 1e-9 && (hi - 0.5).abs() < 1e-12, "{lo} {hi}");
        assert_eq!(z.z_range_at(5.5), Some((-10.0, 0.5)));
        assert_eq!(z.z_range_at(4.9), None);
        assert_eq!(z.widest(), (5.0, 6.0));
    }
}

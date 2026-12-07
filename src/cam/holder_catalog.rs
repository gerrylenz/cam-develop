//! Built-in holder catalog: every common spindle mount (direct ER collet
//! spindle, ISO/SK/BT/CAT steep tapers, HSK, Tormach TTS), each with ER
//! collet chucks, Weldon side-lock and shrink-fit chucks, drawn as the
//! sections the collision and reach checks read (cutter side upwards).
//!
//! Laws:
//! - **Never smaller than the steel.** Nut and chuck body at their outside
//!   diameter over their whole length; the flange as a full cylinder (the
//!   gripper groove and drive slots enveloped); the body-to-flange
//!   transition as a 45° cone; a Weldon body [`WELDON_SCREW_MM`] wider for
//!   the clamp screw head.
//! - **The contour stops at the gauge line** (the spindle face): the taper
//!   inside the spindle never reaches the work. A direct ER spindle has no
//!   holder: the nut, the spindle nose above it and the spindle housing are
//!   drawn from the machine profile.
//! - **The shank must fit**: an ER collet its clamping range, Weldon and
//!   shrink-fit their bore (± [`BORE_SLACK_MM`]); otherwise a named refusal.
//!
//! Dimensions: see the `SRC_*` notes at each table. The gauge lengths are
//! typical catalogue lengths (a real holder of another length is entered
//! or imported as an own holder). Own code; the set of holders follows
//! the structure of NeoTech/Camcraft's holder library (Apache-2.0, no code
//! taken).

use crate::cam::tool::HolderSegment;
use serde::{Deserialize, Serialize};

/// Spindle mount of the machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SpindleMount {
    /// Not given: every catalog holder is offered.
    #[default]
    Unknown,
    /// ER collet nut directly on the spindle (router spindles).
    DirectEr11,
    DirectEr16,
    DirectEr20,
    DirectEr25,
    DirectEr32,
    Iso20,
    Iso25,
    Iso30,
    Sk30,
    Sk40,
    Sk50,
    Bt30,
    Bt40,
    Bt50,
    Cat30,
    Cat40,
    Cat50,
    HskE25,
    HskE32,
    HskE40,
    HskA40,
    HskA50,
    HskA63,
    HskF63,
    HskA80,
    HskA100,
    HskA125,
    Tts,
}

impl SpindleMount {
    pub const ALL: [SpindleMount; 29] = [
        Self::Unknown,
        Self::DirectEr11,
        Self::DirectEr16,
        Self::DirectEr20,
        Self::DirectEr25,
        Self::DirectEr32,
        Self::Iso20,
        Self::Iso25,
        Self::Iso30,
        Self::Sk30,
        Self::Sk40,
        Self::Sk50,
        Self::Bt30,
        Self::Bt40,
        Self::Bt50,
        Self::Cat30,
        Self::Cat40,
        Self::Cat50,
        Self::HskE25,
        Self::HskE32,
        Self::HskE40,
        Self::HskA40,
        Self::HskA50,
        Self::HskA63,
        Self::HskF63,
        Self::HskA80,
        Self::HskA100,
        Self::HskA125,
        Self::Tts,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Unknown => "— nicht angegeben —",
            Self::DirectEr11 => "Direkt ER11 (Spannmutter auf der Spindel)",
            Self::DirectEr16 => "Direkt ER16 (Spannmutter auf der Spindel)",
            Self::DirectEr20 => "Direkt ER20 (Spannmutter auf der Spindel)",
            Self::DirectEr25 => "Direkt ER25 (Spannmutter auf der Spindel)",
            Self::DirectEr32 => "Direkt ER32 (Spannmutter auf der Spindel)",
            Self::Iso20 => "ISO20 (Wechsler, Holz/Alu) — Flanschmaße angenommen",
            Self::Iso25 => "ISO25 (Wechsler, Holz/Alu) — Flanschmaße angenommen",
            Self::Iso30 => "ISO30 (Wechsler, Holz/Alu)",
            Self::Sk30 => "SK30 (DIN 69871)",
            Self::Sk40 => "SK40 (DIN 69871)",
            Self::Sk50 => "SK50 (DIN 69871)",
            Self::Bt30 => "BT30 (JIS B 6339)",
            Self::Bt40 => "BT40 (JIS B 6339)",
            Self::Bt50 => "BT50 (JIS B 6339)",
            Self::Cat30 => "CAT30 (ASME B5.50)",
            Self::Cat40 => "CAT40 (ASME B5.50)",
            Self::Cat50 => "CAT50 (ASME B5.50)",
            Self::HskE25 => "HSK-E25 (DIN 69893)",
            Self::HskE32 => "HSK-E32 (DIN 69893)",
            Self::HskE40 => "HSK-E40 (DIN 69893)",
            Self::HskA40 => "HSK-A40 (DIN 69893)",
            Self::HskA50 => "HSK-A50 (DIN 69893)",
            Self::HskA63 => "HSK-A63 (DIN 69893)",
            Self::HskF63 => "HSK-F63 (DIN 69893)",
            Self::HskA80 => "HSK-A80 (DIN 69893)",
            Self::HskA100 => "HSK-A100 (DIN 69893)",
            Self::HskA125 => "HSK-A125 (DIN 69893)",
            Self::Tts => "Tormach TTS — Bundmaße angenommen",
        }
    }

    /// Flange / collar dimensions without a source (shown to the user).
    pub fn assumed(self) -> bool {
        matches!(self, Self::Iso20 | Self::Iso25 | Self::Tts)
    }

    /// Short name used in holder names.
    pub fn short(self) -> &'static str {
        match self {
            Self::Unknown => "",
            Self::DirectEr11 => "Spindel ER11",
            Self::DirectEr16 => "Spindel ER16",
            Self::DirectEr20 => "Spindel ER20",
            Self::DirectEr25 => "Spindel ER25",
            Self::DirectEr32 => "Spindel ER32",
            Self::Iso20 => "ISO20",
            Self::Iso25 => "ISO25",
            Self::Iso30 => "ISO30",
            Self::Sk30 => "SK30",
            Self::Sk40 => "SK40",
            Self::Sk50 => "SK50",
            Self::Bt30 => "BT30",
            Self::Bt40 => "BT40",
            Self::Bt50 => "BT50",
            Self::Cat30 => "CAT30",
            Self::Cat40 => "CAT40",
            Self::Cat50 => "CAT50",
            Self::HskE25 => "HSK-E25",
            Self::HskE32 => "HSK-E32",
            Self::HskE40 => "HSK-E40",
            Self::HskA40 => "HSK-A40",
            Self::HskA50 => "HSK-A50",
            Self::HskA63 => "HSK-A63",
            Self::HskF63 => "HSK-F63",
            Self::HskA80 => "HSK-A80",
            Self::HskA100 => "HSK-A100",
            Self::HskA125 => "HSK-A125",
            Self::Tts => "TTS",
        }
    }

    /// The ER size of a direct ER spindle.
    pub fn direct_er(self) -> Option<ErSize> {
        match self {
            Self::DirectEr11 => Some(ER11),
            Self::DirectEr16 => Some(ER16),
            Self::DirectEr20 => Some(ER20),
            Self::DirectEr25 => Some(ER25),
            Self::DirectEr32 => Some(ER32),
            _ => None,
        }
    }

    /// Flange (ring below the gauge line) of a taper or collar mount.
    pub fn taper(self) -> Option<Taper> {
        Some(match self {
            Self::Iso20 => ISO20,
            Self::Iso25 => ISO25,
            Self::Iso30 => SK30,
            Self::Sk30 => SK30,
            Self::Sk40 => SK40,
            Self::Sk50 => SK50,
            Self::Bt30 => BT30,
            Self::Bt40 => BT40,
            Self::Bt50 => BT50,
            Self::Cat30 => CAT30,
            Self::Cat40 => CAT40,
            Self::Cat50 => CAT50,
            Self::HskE25 => hsk(25.0, 10.0),
            Self::HskE32 => hsk(32.0, 20.0),
            Self::HskE40 => hsk(40.0, 20.0),
            Self::HskA40 => hsk(40.0, 20.0),
            Self::HskA50 => hsk(50.0, 26.0),
            Self::HskA63 | Self::HskF63 => hsk(63.0, 26.0),
            Self::HskA80 => hsk(80.0, 26.0),
            Self::HskA100 => hsk(100.0, 29.0),
            Self::HskA125 => hsk(125.0, 29.0),
            Self::Tts => TTS,
            Self::Unknown | Self::DirectEr11 | Self::DirectEr16 | Self::DirectEr20 | Self::DirectEr25 | Self::DirectEr32 => {
                return None;
            }
        })
    }
}

/// The ring below the gauge line (mm): a steep taper's V-flange, an HSK
/// flange, a TTS collar.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Taper {
    /// 7/24 taper: diameter at the gauge line (0 for HSK / TTS: nothing
    /// between flange and gauge line).
    pub gauge_d: f64,
    pub flange_d: f64,
    /// Flange thickness along the axis.
    pub flange_t: f64,
    /// Gauge line → back (spindle side) face of the flange.
    pub standoff: f64,
}

impl Taper {
    /// Gauge line → front (tool side) face of the flange.
    pub fn front_face(&self) -> f64 {
        self.standoff + self.flange_t
    }
}

const fn hsk(d: f64, t: f64) -> Taper {
    // HSK: the nominal size is the flange diameter; the flange's back face
    // is the plane face against the spindle (the gauge line).
    Taper { gauge_d: 0.0, flange_d: d, flange_t: t, standoff: 0.0 }
}

/// SRC_TAPER: steep tapers 7/24 — gauge Ø, flange Ø, flange thickness,
/// gauge line → flange: REGO-FIX „Spindle interface norms“ (RFAG TD
/// Normen Spindelschnittstellen); SK (DIN ISO 7388-1 / DIN 69871) and BT
/// (JIS B 6339-2) confirmed by Haimer's holder pages; CAT by ASME B5.50-2009
/// table 1 and ISCAR's CAT sheet. ISO30 router holders are SK30 (Haimer,
/// Leitz: „SK30 / ISO 30, DIN ISO 7388-1“).
pub const SK30: Taper = Taper { gauge_d: 31.75, flange_d: 50.0, flange_t: 15.9, standoff: 3.2 };
pub const SK40: Taper = Taper { gauge_d: 44.45, flange_d: 63.55, flange_t: 15.9, standoff: 3.2 };
pub const SK50: Taper = Taper { gauge_d: 69.85, flange_d: 97.5, flange_t: 15.9, standoff: 3.2 };
pub const BT30: Taper = Taper { gauge_d: 31.75, flange_d: 46.0, flange_t: 20.0, standoff: 2.0 };
pub const BT40: Taper = Taper { gauge_d: 44.45, flange_d: 63.0, flange_t: 25.0, standoff: 2.0 };
pub const BT50: Taper = Taper { gauge_d: 69.85, flange_d: 100.0, flange_t: 35.0, standoff: 3.0 };
pub const CAT30: Taper = Taper { gauge_d: 31.75, flange_d: 46.025, flange_t: 15.875, standoff: 3.175 };
pub const CAT40: Taper = Taper { gauge_d: 44.45, flange_d: 63.5, flange_t: 15.875, standoff: 3.175 };
pub const CAT50: Taper = Taper { gauge_d: 69.85, flange_d: 98.425, flange_t: 15.875, standoff: 3.175 };
/// ISO20 / ISO25 router changers: no standard or manufacturer table found —
/// ASSUMED (flagged in the mount label).
pub const ISO20: Taper = Taper { gauge_d: 22.0, flange_d: 36.0, flange_t: 12.0, standoff: 2.0 };
pub const ISO25: Taper = Taper { gauge_d: 26.0, flange_d: 42.0, flange_t: 14.0, standoff: 2.0 };
/// Tormach TTS: 3/4 in shank (Tormach); collar Ø 1.5 in × 1/2 in ASSUMED
/// (no Tormach dimension found; flagged in the mount label).
pub const TTS: Taper = Taper { gauge_d: 0.0, flange_d: 38.1, flange_t: 12.7, standoff: 0.0 };

/// ER collet size (ISO 15488): clamping range and standard nut (mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ErSize {
    pub name: &'static str,
    pub min_bore: f64,
    pub max_bore: f64,
    pub nut_d: f64,
    pub nut_len: f64,
}

/// SRC_ER: clamping ranges REGO-FIX TD „ER collet cavities and matching
/// clamping nuts“ (RFAG TD ER Spannzangenaufnahme). Nuts: the larger of
/// the REGO-FIX Hi-Q/ER standard nut (ER System catalogue COL1125, p. 32)
/// and the Techniks slot nut (catalogue p. 62–63) — never smaller than the
/// steel whichever nut sits on the spindle.
pub const ER11: ErSize = ErSize { name: "ER11", min_bore: 0.5, max_bore: 7.0, nut_d: 19.0, nut_len: 12.0 };
pub const ER16: ErSize = ErSize { name: "ER16", min_bore: 0.5, max_bore: 10.0, nut_d: 32.0, nut_len: 18.0 };
pub const ER20: ErSize = ErSize { name: "ER20", min_bore: 0.5, max_bore: 13.0, nut_d: 35.0, nut_len: 19.5 };
pub const ER25: ErSize = ErSize { name: "ER25", min_bore: 0.5, max_bore: 17.0, nut_d: 42.0, nut_len: 21.0 };
pub const ER32: ErSize = ErSize { name: "ER32", min_bore: 1.0, max_bore: 22.0, nut_d: 50.0, nut_len: 23.0 };
pub const ER40: ErSize = ErSize { name: "ER40", min_bore: 2.0, max_bore: 30.0, nut_d: 63.0, nut_len: 26.0 };
pub const ER50: ErSize = ErSize { name: "ER50", min_bore: 4.0, max_bore: 36.0, nut_d: 78.0, nut_len: 35.3 };
pub const ER_SIZES: [ErSize; 7] = [ER11, ER16, ER20, ER25, ER32, ER40, ER50];

/// SRC_WELDON: Weldon chuck body Ø per bore (DIN 1835-B / DIN 6359):
/// Hoffmann GARANT 300100 (SK40, DIN 6359 / ISO 7388-1).
pub const WELDON: [(f64, f64); 10] = [
    (6.0, 25.0),
    (8.0, 28.0),
    (10.0, 35.0),
    (12.0, 42.0),
    (14.0, 44.0),
    (16.0, 48.0),
    (18.0, 50.0),
    (20.0, 52.0),
    (25.0, 65.0),
    (32.0, 72.0),
];

/// SRC_SHRINK: shrink-fit chucks DIN 69882-8 (bore, nose Ø, body Ø):
/// Hoffmann GARANT 302251 (SK40) / 303406 („similar to E-DIN 69882-8,
/// form G“); nose cone 4.5° and Ø3 nose 10 mm by Haimer; Ø3 body the
/// larger of Hoffmann (17) and Haimer (18.5).
pub const SHRINK: [(f64, f64, f64); 13] = [
    (3.0, 10.0, 18.5),
    (4.0, 15.0, 22.0),
    (5.0, 15.0, 22.0),
    (6.0, 21.0, 27.0),
    (8.0, 21.0, 27.0),
    (10.0, 24.0, 32.0),
    (12.0, 24.0, 32.0),
    (14.0, 27.0, 34.0),
    (16.0, 27.0, 34.0),
    (18.0, 33.0, 42.0),
    (20.0, 33.0, 42.0),
    (25.0, 44.0, 53.0),
    (32.0, 44.0, 53.0),
];
pub const SHRINK_HALF_ANGLE_DEG: f64 = 4.5;

/// Radius added to a Weldon body for the clamp screw head (assumption,
/// errs to the larger body).
pub const WELDON_SCREW_MM: f64 = 1.0;
/// Shank vs. bore tolerance of Weldon and shrink-fit chucks.
pub const BORE_SLACK_MM: f64 = 0.02;
/// Shortest straight body between nut / nose and the flange transition.
const MIN_BODY_MM: f64 = 1.0;

/// How the tool is clamped.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Clamp {
    Er(ErSize),
    Weldon { bore: f64, body_d: f64 },
    Shrink { bore: f64, nose_d: f64, body_d: f64 },
}

/// One catalog holder.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CatalogHolder {
    pub mount: SpindleMount,
    pub clamp: Clamp,
    /// Gauge line → nose [mm] (typical catalogue length).
    pub gauge_len: f64,
}

/// Spindle of a direct ER machine (from the machine profile).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DirectSpindle {
    /// Housing diameter [mm].
    pub housing_d: f64,
    /// Nut's lower face → housing's lower face [mm].
    pub nose_len: f64,
    /// Length of the housing drawn above [mm].
    pub housing_len: f64,
    /// Measured flange / collar of a mount without a source (ISO20, ISO25,
    /// TTS): replaces the assumed one (accepted 2026-12-04). `None`: the
    /// catalog's assumption.
    pub measured_flange: Option<Taper>,
}

impl Default for DirectSpindle {
    fn default() -> Self {
        Self { housing_d: 80.0, nose_len: 35.0, housing_len: 200.0, measured_flange: None }
    }
}

impl CatalogHolder {
    pub fn name(&self) -> String {
        let m = self.mount.short();
        match self.clamp {
            Clamp::Er(_) if self.mount.direct_er().is_some() => format!("{m} (Spannmutter)"),
            Clamp::Er(er) => format!("{m} {} A{:.0}", er.name, self.gauge_len),
            Clamp::Weldon { bore, .. } => format!("{m} Weldon Ø{bore:.0} A{:.0}", self.gauge_len),
            Clamp::Shrink { bore, .. } => format!("{m} Schrumpf Ø{bore:.0} A{:.0}", self.gauge_len),
        }
    }

    /// Outer radius of the chuck body.
    fn body_r(&self) -> f64 {
        match self.clamp {
            Clamp::Er(er) => er.nut_d * 0.5,
            Clamp::Weldon { body_d, .. } => body_d * 0.5 + WELDON_SCREW_MM,
            Clamp::Shrink { body_d, .. } => body_d * 0.5,
        }
    }

    /// Does a shank of `shank_d` fit? `Err` names what the holder takes.
    pub fn fits_shank(&self, shank_d: f64) -> Result<(), String> {
        let name = self.name();
        match self.clamp {
            Clamp::Er(er) if shank_d >= er.min_bore - 1e-9 && shank_d <= er.max_bore + 1e-9 => Ok(()),
            Clamp::Er(er) => Err(format!(
                "Schaft Ø{shank_d:.2} mm passt nicht in {name}: {}-Spannzangen spannen Ø{}–{} mm",
                er.name, er.min_bore, er.max_bore
            )),
            Clamp::Weldon { bore, .. } | Clamp::Shrink { bore, .. } if (shank_d - bore).abs() <= BORE_SLACK_MM => Ok(()),
            Clamp::Weldon { bore, .. } | Clamp::Shrink { bore, .. } => {
                Err(format!("Schaft Ø{shank_d:.2} mm passt nicht in {name}: Bohrung Ø{bore:.0} mm"))
            }
        }
    }

    /// Sections from the nose upwards to the gauge line (direct ER: nut,
    /// spindle nose, housing).
    pub fn segments(&self, spindle: &DirectSpindle) -> Vec<HolderSegment> {
        let seg = |h: f64, lo: f64, up: f64| HolderSegment { height: h, lower_diameter: lo, upper_diameter: up };
        let mut out = Vec::new();
        if let (Some(er), Clamp::Er(_)) = (self.mount.direct_er(), self.clamp) {
            out.push(seg(er.nut_len, er.nut_d, er.nut_d));
            let nose = (spindle.nose_len - er.nut_len).max(0.0);
            if nose > 1e-6 {
                // The threaded spindle nose: drawn as wide as the nut.
                out.push(seg(nose, er.nut_d, er.nut_d));
            }
            out.push(seg(spindle.housing_len, spindle.housing_d, spindle.housing_d));
            return out;
        }
        let Some(t) = self.mount.taper() else { return out };
        // A measured flange only for the mounts whose flange is assumed.
        let t = match spindle.measured_flange {
            Some(m) if self.mount.assumed() => m,
            _ => t,
        };
        let r = self.body_r();
        let fr = t.flange_d * 0.5;
        let front = self.gauge_len - t.front_face();
        // Body → flange: a 45° cone where the flange is wider.
        let flare = (fr - r).max(0.0);
        match self.clamp {
            Clamp::Er(er) => {
                out.push(seg(er.nut_len, er.nut_d, er.nut_d));
                let body = (front - er.nut_len - flare).max(MIN_BODY_MM);
                out.push(seg(body, 2.0 * r, 2.0 * r));
            }
            Clamp::Weldon { .. } => {
                out.push(seg((front - flare).max(MIN_BODY_MM), 2.0 * r, 2.0 * r));
            }
            Clamp::Shrink { nose_d, .. } => {
                let tan = SHRINK_HALF_ANGLE_DEG.to_radians().tan();
                let cone = ((r - nose_d * 0.5) / tan).max(0.0);
                let body = front - flare;
                if cone >= body {
                    let r_end = nose_d * 0.5 + body.max(MIN_BODY_MM) * tan;
                    out.push(seg(body.max(MIN_BODY_MM), nose_d, 2.0 * r_end));
                } else {
                    out.push(seg(cone, nose_d, 2.0 * r));
                    out.push(seg((body - cone).max(MIN_BODY_MM), 2.0 * r, 2.0 * r));
                }
            }
        }
        if flare > 1e-6 {
            out.push(seg(flare, 2.0 * r, t.flange_d));
        }
        out.push(seg(t.flange_t, t.flange_d, t.flange_d));
        if t.standoff > 1e-6 {
            // Between flange and gauge line: the 7/24 taper grown over the
            // standoff (never smaller than the cone it stands for).
            let d = t.gauge_d + t.standoff * 7.0 / 24.0;
            out.push(seg(t.standoff, d, d));
        }
        out
    }
}

/// Typical gauge lengths [mm] by mount size (ER, Weldon, shrink-fit).
fn lengths(m: SpindleMount) -> (f64, f64, f64) {
    use SpindleMount as S;
    match m {
        S::Iso20 | S::Iso25 | S::HskE25 | S::HskE32 => (50.0, 50.0, 60.0),
        S::Iso30 | S::Sk30 | S::Bt30 | S::Cat30 | S::HskE40 | S::HskA40 | S::Tts => (60.0, 60.0, 80.0),
        S::Sk40 | S::Bt40 | S::Cat40 | S::HskA50 | S::HskA63 | S::HskF63 => (70.0, 63.0, 80.0),
        S::Sk50 | S::Bt50 | S::Cat50 | S::HskA80 | S::HskA100 | S::HskA125 => (100.0, 100.0, 100.0),
        _ => (0.0, 0.0, 0.0),
    }
}

/// ER sizes, largest Weldon / shrink bore a mount carries.
fn range(m: SpindleMount) -> (&'static [ErSize], f64, f64) {
    use SpindleMount as S;
    match m {
        S::Iso20 | S::HskE25 => (&ER_SIZES[0..2], 0.0, 8.0),
        S::Iso25 | S::HskE32 => (&ER_SIZES[0..3], 12.0, 12.0),
        S::Tts => (&ER_SIZES[1..3], 12.0, 0.0),
        S::Iso30 | S::Sk30 | S::Bt30 | S::Cat30 | S::HskE40 | S::HskA40 => (&ER_SIZES[1..5], 20.0, 20.0),
        S::Sk40 | S::Bt40 | S::Cat40 | S::HskA50 | S::HskA63 | S::HskF63 => (&ER_SIZES[1..6], 32.0, 32.0),
        S::Sk50 | S::Bt50 | S::Cat50 | S::HskA80 | S::HskA100 | S::HskA125 => (&ER_SIZES[3..7], 32.0, 32.0),
        _ => (&[], 0.0, 0.0),
    }
}

/// Holders of one spindle mount (`Unknown`: none — see [`catalog`]).
pub fn for_mount(m: SpindleMount) -> Vec<CatalogHolder> {
    if let Some(er) = m.direct_er() {
        return vec![CatalogHolder { mount: m, clamp: Clamp::Er(er), gauge_len: 0.0 }];
    }
    if m.taper().is_none() {
        return Vec::new();
    }
    let (ers, weldon_max, shrink_max) = range(m);
    let (l_er, l_weldon, l_shrink) = lengths(m);
    let mut v: Vec<CatalogHolder> = ers
        .iter()
        .map(|er| {
            // A nut wider than the size's flange needs a longer body.
            let extra = if er.nut_len > 30.0 { 10.0 } else { 0.0 };
            CatalogHolder { mount: m, clamp: Clamp::Er(*er), gauge_len: l_er + extra }
        })
        .collect();
    v.extend(WELDON.iter().filter(|(b, _)| *b <= weldon_max + 1e-9).map(|&(bore, body_d)| CatalogHolder {
        mount: m,
        clamp: Clamp::Weldon { bore, body_d },
        // Size 40 / HSK-63 class: Hoffmann 300100 lengths by bore (A 50 up
        // to Ø14, 63 up to Ø20, 100 above); other sizes the typical length.
        gauge_len: if (l_weldon - 63.0).abs() < 1e-9 {
            if bore <= 14.0 { 50.0 } else if bore <= 20.0 { 63.0 } else { 100.0 }
        } else {
            l_weldon
        },
    }));
    v.extend(SHRINK.iter().filter(|(b, ..)| *b <= shrink_max + 1e-9).map(|&(bore, nose_d, body_d)| CatalogHolder {
        mount: m,
        clamp: Clamp::Shrink { bore, nose_d, body_d },
        gauge_len: l_shrink,
    }));
    v
}

/// Every catalog holder of every mount.
pub fn catalog() -> Vec<CatalogHolder> {
    SpindleMount::ALL.iter().flat_map(|m| for_mount(*m)).collect()
}

/// Catalog holder by its name.
pub fn find(name: &str) -> Option<CatalogHolder> {
    catalog().into_iter().find(|h| h.name() == name)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_mount_has_holders_with_valid_contours() {
        let spindle = DirectSpindle::default();
        let mut names = std::collections::HashSet::new();
        for m in SpindleMount::ALL {
            let hs = for_mount(m);
            assert_eq!(hs.is_empty(), m == SpindleMount::Unknown, "{}", m.label());
            for h in hs {
                assert!(names.insert(h.name()), "duplicate {}", h.name());
                let segs = h.segments(&spindle);
                assert!(!segs.is_empty(), "{}", h.name());
                for s in &segs {
                    assert!(s.height > 0.0 && s.lower_diameter > 0.0 && s.upper_diameter > 0.0, "{}: {s:?}", h.name());
                }
                let total: f64 = segs.iter().map(|s| s.height).sum();
                if let Some(t) = m.taper() {
                    // Nose to gauge line: the catalogue length (or more where
                    // the body could not be shorter).
                    assert!(total >= h.gauge_len - 1e-9, "{}: {total}", h.name());
                    // The flange sits at its place below the gauge line.
                    let top_flange = segs.iter().rev().find(|s| (s.lower_diameter - t.flange_d).abs() < 1e-9 && (s.upper_diameter - t.flange_d).abs() < 1e-9);
                    assert!(top_flange.is_some_and(|s| (s.height - t.flange_t).abs() < 1e-9), "{}", h.name());
                    // Never narrower than the nut / body at the nose.
                    match h.clamp {
                        Clamp::Er(er) => assert_eq!(segs[0].lower_diameter, er.nut_d),
                        Clamp::Weldon { body_d, .. } => assert_eq!(segs[0].lower_diameter, body_d + 2.0 * WELDON_SCREW_MM),
                        Clamp::Shrink { nose_d, .. } => assert_eq!(segs[0].lower_diameter, nose_d),
                    }
                }
            }
        }
        assert!(names.len() > 100, "{}", names.len());
    }

    #[test]
    fn direct_er_spindle_is_nut_nose_and_housing() {
        let h = for_mount(SpindleMount::DirectEr20)[0];
        let segs = h.segments(&DirectSpindle { housing_d: 65.0, nose_len: 30.0, housing_len: 180.0, measured_flange: None });
        assert_eq!(segs.len(), 3);
        assert_eq!((segs[0].height, segs[0].lower_diameter), (ER20.nut_len, ER20.nut_d));
        assert!((segs[1].height - (30.0 - ER20.nut_len)).abs() < 1e-9);
        assert_eq!((segs[2].height, segs[2].lower_diameter), (180.0, 65.0));
        assert_eq!(h.name(), "Spindel ER20 (Spannmutter)");
    }

    #[test]
    fn the_shank_must_fit() {
        let er20 = for_mount(SpindleMount::DirectEr20)[0];
        assert!(er20.fits_shank(6.0).is_ok());
        assert!(er20.fits_shank(13.0).is_ok());
        let e = er20.fits_shank(16.0).unwrap_err();
        assert!(e.contains("ER20") && e.contains("0.5–13"), "{e}");
        let weldon12 = for_mount(SpindleMount::Sk40)
            .into_iter()
            .find(|h| matches!(h.clamp, Clamp::Weldon { bore, .. } if bore == 12.0))
            .unwrap();
        assert!(weldon12.fits_shank(12.0).is_ok());
        assert!(weldon12.fits_shank(10.0).is_err());
        assert_eq!(find(&weldon12.name()), Some(weldon12));
    }

    #[test]
    fn library_offers_the_mounts_holders_and_checks_the_shank() {
        use crate::cam::tool_library::ToolLibrary;
        let mut lib = ToolLibrary::default();
        // Unknown mount: every catalog holder.
        assert_eq!(lib.holder_names().len(), catalog().len());
        lib.machine.spindle_mount = SpindleMount::Sk40;
        let names = lib.holder_names();
        assert!(names.iter().all(|n| n.starts_with("SK40")), "{names:?}");
        let h = lib.holder("SK40 ER32 A70").expect("catalog holder");
        assert_eq!(h.segments[0].lower_diameter, ER32.nut_d);
        // An old library (no mount) still loads.
        let old: crate::cam::tool_library::MachineProfile =
            serde_json::from_value(serde_json::json!({"spindle_power_kw": 2.0})).unwrap();
        assert_eq!(old.spindle_mount, SpindleMount::Unknown);
        assert_eq!(old.direct_spindle(), DirectSpindle::default());
    }

    /// ISO20 / ISO25 / TTS (no source, accepted 2026-12-04): a measured
    /// flange replaces the assumed one in the catalog holders' contour; a
    /// changed flange voids an existing holder confirmation; unmeasured, the
    /// confirmation names the assumption.
    #[test]
    fn measured_flange_replaces_the_assumption() {
        use crate::cam::tool_library::{MeasuredFlange, ToolLibrary};
        let mut lib = ToolLibrary::default();
        lib.machine.spindle_mount = SpindleMount::Iso20;
        let name = lib.holder_names().into_iter().find(|n| n.starts_with("ISO20 ER16")).expect("ISO20 ER16 holder");
        let flange = |lib: &ToolLibrary| {
            lib.holder(&name).expect("holder").segments.iter().map(|s| s.upper_diameter).fold(0.0_f64, f64::max)
        };
        // Unmeasured: the assumption, named in the confirmation note.
        assert_eq!(flange(&lib), ISO20.flange_d);
        let note = lib.machine.assumed_flange_note(SpindleMount::Iso20).expect("note");
        assert!(note.starts_with("ISO20-Flansch Ø36 × 12 angenommen"), "{note}");
        // Measured Ø34 × 10: the contour takes it, the note is gone.
        lib.machine.spindle_flange = Some(MeasuredFlange { flange_d: 34.0, flange_t: 10.0, standoff: 1.5 });
        let h = lib.holder(&name).expect("holder");
        assert!(h.segments.iter().any(|s| s.lower_diameter == 34.0 && s.upper_diameter == 34.0 && (s.height - 10.0).abs() < 1e-9), "{:?}", h.segments);
        assert!(lib.machine.assumed_flange_note(SpindleMount::Iso20).is_none());
        // A mount with a source ignores a stored measurement.
        lib.machine.spindle_mount = SpindleMount::Sk40;
        assert!(lib.machine.measured_flange().is_none());
        assert!(lib.machine.assumed_flange_note(SpindleMount::Sk40).is_none());

        // The holder geometry follows the measured flange.
        lib.machine.spindle_mount = SpindleMount::Iso20;
        let before = lib.holder(&name).expect("holder").segments;
        lib.machine.spindle_flange = Some(MeasuredFlange { flange_d: 35.0, flange_t: 10.0, standoff: 1.5 });
        assert_ne!(lib.holder(&name).expect("holder").segments, before, "flange changed: holder changes");
    }
}

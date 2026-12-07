//! Workpiece materials chosen with the stock: cutting values for carbide end
//! mills and drills, and the specific cutting force for the power formula.
//!
//! Sources (one per value, see `MaterialData::source`):
//! - S: manufacturer table for hobby milling machines (2021), „Richtwerte“ —
//!   milling vc and fz at Ø6.
//! - kc1 / mc: Sandvik Coromant, „Workpiece materials“, MC code tables
//!   (rake angle 0°). https://www.sandvik.coromant.com/en-gb/knowledge/materials/workpiece-materials
//! - Horn, „Bohren-Reiben-Schnittdaten“, solid carbide drill start values,
//!   Ø6 column (D1122 for steel and cast iron, DDM for stainless and N
//!   metals) — industrial machines; on a gantry machine vc − 25 % (hobby
//!   machine table: lower vc up to 25 % for roughing).
//!   https://www.horn-group.com/fileadmin/main-website/Technical-Informations/Bohren-Reiben-Schnittdaten.pdf
//! - MCG: Mitsubishi Chemical „Machinist Toolkit“ (EU metric) p. 8 drilling,
//!   p. 14 milling. https://www.mcam.com/mam/41701/MCG-Machinist-Toolkit-A4-EU-metric.pdf
//! - Röhm „PLEXIGLAS bearbeiten“ ch. 3–4; Röchling Polystone manual p. 20;
//!   Kömmerling PVC-Platten Verarbeitungsrichtlinien p. 20; Sika „SikaBlock
//!   Fräsparameter“ (M80); Freud CNC router bit chip loads; Amana composite
//!   chart (ZrN, 18 000 rpm); Hoffmann Garant datasheets 201308 (steel,
//!   stainless, cast iron) and 202241.
//!
//! - kc1.1 / mc of the materials Sandvik's MC tables were not at hand for
//!   (GJS, Ti-6Al-4V, Inconel 718, hardened steel): from Sandvik Coromant,
//!   „Metalcutting Technical Guide“, Milling (2006), D26 „Constant K for use
//!   in power requirement calculation“ (Pc = ap·ae·vf·K / 100 000, η 0,8,
//!   rake 0°) — kc = 480·K, fitted kc = kc1.1·hm^−mc over its fz columns at
//!   ae/Dc = 0,8 (hm by D23, κr 90°). The same fit gives the published
//!   Sandvik values of our other metals within 2,3 % (see test).
//! - Harvey Tool, „Speeds & Feeds — End Mills for Hardened Steels, up to
//!   55 Rc“ (SF_824900): 45–55 Rc, titanium and nickel alloys 60 SFM,
//!   profiling chip load .00034" at Ø 1/4".
//! - Korloy „Super Endmill Ti“ TechNews (SFET4000, Ti-6Al-4V, slotting
//!   0,5D × 1D): vc 45 m/min, fz Ø6 0,034 mm.
//!
//! ISO 513 groups the materials by their machining (P steel, M stainless,
//! K cast iron, N non-ferrous, S heat-resistant and titanium, H hard);
//! wood, plastics and composites are outside it („O“ as in Sandvik).
//!
//! Values without a source of their own are marked `assumed` and shown as
//! a hint.

use serde::{Deserialize, Serialize};

/// Main group of ISO 513 (application groups of cutting materials, by the
/// workpiece material they machine); `O` for materials outside it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum IsoGroup {
    P,
    M,
    K,
    N,
    S,
    H,
    O,
}

impl IsoGroup {
    pub const ALL: [IsoGroup; 7] = [Self::P, Self::M, Self::K, Self::N, Self::S, Self::H, Self::O];

    pub fn letter(self) -> &'static str {
        match self {
            Self::P => "P",
            Self::M => "M",
            Self::K => "K",
            Self::N => "N",
            Self::S => "S",
            Self::H => "H",
            Self::O => "O",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::P => "Stahl",
            Self::M => "Rostfreier Stahl",
            Self::K => "Gusseisen",
            Self::N => "NE-Metalle",
            Self::S => "Warmfeste Legierungen, Titan",
            Self::H => "Gehärtete Werkstoffe",
            Self::O => "Sonstige (Holz, Kunststoff, Verbund)",
        }
    }

    /// Colour code of ISO 513 (sRGB): P blue, M yellow, K red, N green,
    /// S orange, H grey; O neutral.
    pub fn rgb(self) -> [u8; 3] {
        match self {
            Self::P => [0, 102, 204],
            Self::M => [235, 190, 0],
            Self::K => [204, 32, 32],
            Self::N => [40, 160, 70],
            Self::S => [230, 120, 20],
            Self::H => [140, 140, 140],
            Self::O => [110, 110, 110],
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MaterialGroup {
    Wood,
    Plastic,
    AluWrought,
    AluCast,
    Copper,
    Steel,
    Stainless,
    CastIron,
    Composite,
    /// Heat-resistant super alloys (nickel, cobalt, iron based).
    Hrsa,
    Titanium,
    /// Hardened steel and chilled cast iron.
    Hardened,
}

impl MaterialGroup {
    pub fn label(self) -> &'static str {
        match self {
            Self::Wood => "Holz",
            Self::Plastic => "Kunststoff",
            Self::AluWrought => "Aluminium Knetlegierung",
            Self::AluCast => "Aluminium Guss",
            Self::Copper => "Kupferwerkstoffe",
            Self::Steel => "Stahl",
            Self::Stainless => "Edelstahl",
            Self::CastIron => "Gusseisen",
            Self::Composite => "Faserverbund",
            Self::Hrsa => "Warmfeste Legierung",
            Self::Titanium => "Titan",
            Self::Hardened => "Gehärteter Stahl",
        }
    }

    /// ISO 513 main group.
    pub fn iso(self) -> IsoGroup {
        match self {
            Self::Steel => IsoGroup::P,
            Self::Stainless => IsoGroup::M,
            Self::CastIron => IsoGroup::K,
            Self::AluWrought | Self::AluCast | Self::Copper => IsoGroup::N,
            Self::Hrsa | Self::Titanium => IsoGroup::S,
            Self::Hardened => IsoGroup::H,
            Self::Wood | Self::Plastic | Self::Composite => IsoGroup::O,
        }
    }

    pub const ALL: [MaterialGroup; 12] = [
        Self::Wood,
        Self::Plastic,
        Self::AluWrought,
        Self::AluCast,
        Self::Copper,
        Self::Steel,
        Self::Stainless,
        Self::CastIron,
        Self::Composite,
        Self::Hrsa,
        Self::Titanium,
        Self::Hardened,
    ];

    /// Non-ferrous metal (deeper industrial stepdown series).
    pub fn non_ferrous(self) -> bool {
        matches!(self, Self::AluWrought | Self::AluCast | Self::Copper)
    }

    /// Table stepdown and stepover as a share of Dc (fallback when the power
    /// formula has no spindle power or kc). Own setting, as before.
    pub fn ap_ae_frac(self) -> (f64, f64) {
        match self {
            Self::Wood | Self::Plastic => (0.50, 0.25),
            Self::Composite => (0.25, 0.25),
            _ => (0.05, 0.25),
        }
    }

    /// Peck depth as a share of Dc. Own setting, as before.
    pub fn peck_frac(self) -> f64 {
        match self {
            Self::Wood => 0.50,
            Self::Plastic | Self::Composite => 0.35,
            Self::AluWrought | Self::Copper => 0.25,
            _ => 0.20,
        }
    }
}

/// Workpiece material. The first four keep their stored ids
/// (`wood`, `aluminum`, `aluminum_cast`, `plastic`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum Material {
    /// Weichholz (Fichte/Kiefer).
    Wood,
    Hardwood,
    Mdf,
    Plywood,
    /// PE-HD („Weichkunststoff“ of the hobby machine table).
    Plastic,
    Pp,
    Ptfe,
    Pom,
    Pa6,
    Pmma,
    Pc,
    Pvc,
    Abs,
    ToolingBoard,
    /// EN AW-6061 / 6082 (AlMgSi1).
    #[default]
    Aluminum,
    Al6060,
    Al5083,
    Al7075,
    Al2017a,
    /// AlSi7Mg.
    AluminumCast,
    AlSi10Mg,
    AlSi12,
    Brass,
    Copper,
    Bronze,
    S235,
    C45,
    FreeCuttingSteel,
    Steel16MnCr5,
    Steel42CrMo4,
    Steel1_2312,
    Inox1_4301,
    Inox1_4305,
    Inox1_4404,
    CastIron,
    Gfk,
    Cfk,
    /// Sphäroguss EN-GJS-400-15 (ferritic).
    Gjs400,
    Ti6Al4V,
    Inconel718,
    /// Hardened steel around 50 HRC (tool steel, hardened and tempered).
    Hardened50,
}

/// Catalog values of one material.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MaterialData {
    pub id: &'static str,
    pub label: &'static str,
    pub group: MaterialGroup,
    /// Milling: cutting speed [m/min] and feed per tooth at Ø6 [mm].
    pub vc: f64,
    pub fz6: f64,
    /// Drilling: cutting speed [m/min] and feed per revolution [mm].
    pub vc_drill: f64,
    pub f_rev: f64,
    /// `vc_drill` is an industrial start value (Horn): − 25 % on a hobby machine.
    pub drill_industrial: bool,
    /// Specific cutting force kc1 [N/mm²] and mc, with the Sandvik MC code.
    pub kc: Option<(f64, f64, &'static str)>,
    pub source: &'static str,
    /// Hints shown with the material (safety, assumptions).
    pub hints: &'static [&'static str],
}

const H_WOOD_DRILL: &str = "Bohrwerte angenommen";
const H_METAL: &str = "Portalmaschine: Minimalmengenschmierung (MMS) nötig";
const H_FZ: &str = "fz ohne eigenen Wert — Stahlwert 0,038 mm angenommen";
const H_DUST: &str = "Staub absaugen am Werkzeug, nicht mit Druckluft reinigen";
const H_NO_DRILL: &str = "Bohrwerte angenommen wie Hartkunststoff";

const S_WOOD: &str = "Herstellertabelle 2021; Bohren: ohne Quelle";
const S_HARD_PLASTIC: &str = "Herstellertabelle 2021 „Hartkunststoff“; Bohren: MCG";
const S_SOFT_PLASTIC: &str = "Herstellertabelle 2021 „Weichkunststoff“; Bohren: MCG";
const S_ALU: &str = "Herstellertabelle 2021; Bohren: Horn; kc: Sandvik";
const S_STEEL: &str = "Herstellertabelle 2021 „Stahl“; Bohren: Horn; kc: Sandvik";
const S_GARANT: &str = "vc: Garant 201308; Bohren: Horn; kc: Sandvik";
const H_DRILL_INOX: &str = "Bohrwerte wie Edelstahl 1.4301 angenommen — Herstellerwerte prüfen";

#[allow(clippy::too_many_arguments)]
const fn m(
    id: &'static str,
    label: &'static str,
    group: MaterialGroup,
    vc: f64,
    fz6: f64,
    vc_drill: f64,
    f_rev: f64,
    drill_industrial: bool,
    kc: Option<(f64, f64, &'static str)>,
    source: &'static str,
    hints: &'static [&'static str],
) -> MaterialData {
    MaterialData { id, label, group, vc, fz6, vc_drill, f_rev, drill_industrial, kc, source, hints }
}

impl Material {
    pub const ALL: [Material; 41] = [
        Self::Wood,
        Self::Hardwood,
        Self::Mdf,
        Self::Plywood,
        Self::Plastic,
        Self::Pp,
        Self::Ptfe,
        Self::Pom,
        Self::Pa6,
        Self::Pmma,
        Self::Pc,
        Self::Pvc,
        Self::Abs,
        Self::ToolingBoard,
        Self::Aluminum,
        Self::Al6060,
        Self::Al5083,
        Self::Al7075,
        Self::Al2017a,
        Self::AluminumCast,
        Self::AlSi10Mg,
        Self::AlSi12,
        Self::Brass,
        Self::Copper,
        Self::Bronze,
        Self::S235,
        Self::C45,
        Self::FreeCuttingSteel,
        Self::Steel16MnCr5,
        Self::Steel42CrMo4,
        Self::Steel1_2312,
        Self::Inox1_4301,
        Self::Inox1_4305,
        Self::Inox1_4404,
        Self::CastIron,
        Self::Gfk,
        Self::Cfk,
        Self::Gjs400,
        Self::Ti6Al4V,
        Self::Inconel718,
        Self::Hardened50,
    ];

    pub fn data(self) -> MaterialData {
        use MaterialGroup as G;
        const AL: Option<(f64, f64, &str)> = Some((650.0, 0.25, "N1.2.Z.AG"));
        const AL_CAST: Option<(f64, f64, &str)> = Some((700.0, 0.25, "N1.3.C.AG"));
        const CU: Option<(f64, f64, &str)> = Some((1350.0, 0.25, "N3.1.U.UT"));
        const P25: Option<(f64, f64, &str)> = Some((2000.0, 0.25, "P2.5.Z.HT"));
        const M10: Option<(f64, f64, &str)> = Some((2000.0, 0.21, "M1.0.Z.AQ"));
        match self {
            Self::Wood => m("wood", "Weichholz (Fichte/Kiefer)", G::Wood, 500.0, 0.090, 120.0, 0.12, false, None, S_WOOD, &[H_WOOD_DRILL]),
            Self::Hardwood => m("hardwood", "Hartholz (Buche/Eiche)", G::Wood, 450.0, 0.085, 120.0, 0.12, false, None, S_WOOD, &[H_WOOD_DRILL]),
            Self::Mdf => m("mdf", "MDF", G::Wood, 450.0, 0.30, 120.0, 0.12, false, None, S_WOOD, &[H_WOOD_DRILL]),
            Self::Plywood => m(
                "plywood", "Multiplex / Sperrholz", G::Wood, 450.0, 0.15, 120.0, 0.12, false, None,
                "fz: Freud (Plywood); vc wie Hartholz (Annahme); Bohren: ohne Quelle",
                &["vc wie Hartholz angenommen", H_WOOD_DRILL],
            ),
            Self::Plastic => m("plastic", "PE-HD", G::Plastic, 600.0, 0.090, 50.0, 0.10, false, None, S_SOFT_PLASTIC, &[]),
            Self::Pp => m("pp", "PP", G::Plastic, 600.0, 0.090, 30.0, 0.20, false, None, "Herstellertabelle 2021 „Weichkunststoff“; Bohren: Röchling", &[]),
            Self::Ptfe => m(
                "ptfe", "PTFE", G::Plastic, 600.0, 0.090, 50.0, 0.10, false, None, S_SOFT_PLASTIC,
                &["Nicht überhitzen: Dämpfe ab ca. 260 °C (Polymerfieber)"],
            ),
            Self::Pom => m("pom", "POM", G::Plastic, 550.0, 0.080, 50.0, 0.10, false, None, S_HARD_PLASTIC, &[]),
            Self::Pa6 => m("pa6", "PA6", G::Plastic, 550.0, 0.080, 50.0, 0.10, false, None, S_HARD_PLASTIC, &[]),
            Self::Pmma => m(
                "pmma", "PMMA (Acryl)", G::Plastic, 550.0, 0.080, 40.0, 0.10, false, None,
                "Herstellertabelle 2021 „Hartkunststoff“; Bohren: Röhm",
                &["Bohrungen tiefer als 5 mm kühlen"],
            ),
            Self::Pc => m(
                "pc", "PC", G::Plastic, 550.0, 0.080, 50.0, 0.10, false, None, S_HARD_PLASTIC,
                &["Nur mit Luft kühlen — Emulsion, Öl und Wasser schaden PC"],
            ),
            Self::Pvc => m("pvc", "PVC hart", G::Plastic, 550.0, 0.080, 50.0, 0.20, false, None, "Herstellertabelle 2021 „Hartkunststoff“; Bohren: Kömmerling", &[]),
            Self::Abs => m("abs", "ABS", G::Plastic, 550.0, 0.080, 50.0, 0.10, false, None, S_HARD_PLASTIC, &[]),
            Self::ToolingBoard => m(
                "tooling_board", "Hartschaum / Ureol", G::Plastic, 300.0, 0.20, 50.0, 0.10, false, None,
                "Sika „SikaBlock Fräsparameter“ (M80); Bohren: wie Kunststoff (Annahme)",
                &["Bohrwerte wie Kunststoff angenommen"],
            ),
            Self::Aluminum => m("aluminum", "Alu EN AW-6061 / 6082 (AlMgSi1)", G::AluWrought, 500.0, 0.050, 250.0, 0.18, true, AL, S_ALU, &[]),
            Self::Al6060 => m("al_6060", "Alu EN AW-6060", G::AluWrought, 500.0, 0.050, 250.0, 0.18, true, AL, S_ALU, &[]),
            Self::Al5083 => m(
                "al_5083", "Alu EN AW-5083 (AlMg4,5Mn)", G::AluWrought, 500.0, 0.050, 250.0, 0.18, true, AL, S_ALU,
                &["kc wie ausgehärtet (N1.2.Z.AG) statt unbehandelt — sicherer für die Leistung"],
            ),
            Self::Al7075 => m(
                "al_7075", "Alu EN AW-7075 (AlZnMgCu1,5)", G::AluWrought, 500.0, 0.050, 250.0, 0.18, true, AL, S_ALU,
                &["Für hochfestes Alu gibt es keine eigene kc-Gruppe — kc 650 unterschätzt die Schnittkraft wahrscheinlich"],
            ),
            Self::Al2017a => m("al_2017a", "Alu EN AW-2017A / 2007 (Automaten)", G::AluWrought, 500.0, 0.050, 250.0, 0.18, true, AL, S_ALU, &[]),
            Self::AluminumCast => m("aluminum_cast", "Alu Guss AlSi7Mg", G::AluCast, 200.0, 0.025, 200.0, 0.18, true, AL_CAST, S_ALU, &[]),
            Self::AlSi10Mg => m("alsi10mg", "Alu Guss AlSi10Mg", G::AluCast, 200.0, 0.025, 200.0, 0.18, true, AL_CAST, S_ALU, &[]),
            Self::AlSi12 => m("alsi12", "Alu Guss AlSi12", G::AluCast, 200.0, 0.025, 180.0, 0.15, true, AL_CAST, S_ALU, &[]),
            Self::Brass => m(
                "brass", "Messing CuZn39Pb3", G::Copper, 365.0, 0.050, 140.0, 0.18, true,
                Some((550.0, 0.25, "N3.3.U.UT")), S_ALU, &[],
            ),
            Self::Copper => m("copper", "Kupfer Cu-ETP", G::Copper, 365.0, 0.050, 160.0, 0.15, true, CU, S_ALU, &[]),
            Self::Bronze => m("bronze", "Bronze CuSn8", G::Copper, 365.0, 0.050, 140.0, 0.18, true, CU, S_ALU, &[]),
            Self::S235 => m(
                "s235", "Baustahl S235JR", G::Steel, 75.0, 0.038, 100.0, 0.15, true,
                Some((1500.0, 0.25, "P1.1.Z.AN")), S_STEEL, &[H_METAL],
            ),
            Self::C45 => m(
                "c45", "C45", G::Steel, 75.0, 0.038, 90.0, 0.15, true,
                Some((1700.0, 0.25, "P1.2.Z.AN")), S_STEEL, &[H_METAL],
            ),
            Self::FreeCuttingSteel => m(
                "11smnpb30", "Automatenstahl 11SMnPb30", G::Steel, 75.0, 0.038, 90.0, 0.14, true,
                Some((1180.0, 0.25, "P1.4.Z.AN")), S_STEEL, &[H_METAL],
            ),
            Self::Steel16MnCr5 => m(
                "16mncr5", "16MnCr5", G::Steel, 75.0, 0.038, 80.0, 0.12, true,
                Some((1700.0, 0.25, "P2.1.Z.AN")), S_STEEL, &[H_METAL],
            ),
            Self::Steel42CrMo4 => m("42crmo4", "42CrMo4 vergütet", G::Steel, 70.0, 0.038, 65.0, 0.12, true, P25, S_GARANT, &[H_METAL, H_FZ]),
            Self::Steel1_2312 => m("1.2312", "Werkzeugstahl 1.2312", G::Steel, 70.0, 0.038, 65.0, 0.12, true, P25, S_GARANT, &[H_METAL, H_FZ]),
            Self::Inox1_4301 => m("1.4301", "Edelstahl 1.4301 (V2A)", G::Stainless, 70.0, 0.038, 30.0, 0.10, true, M10, S_GARANT, &[H_METAL, H_FZ]),
            Self::Inox1_4305 => m(
                "1.4305", "Edelstahl 1.4305 (Automaten)", G::Stainless, 70.0, 0.038, 30.0, 0.10, true,
                Some((1800.0, 0.21, "M1.x.Z.AQ Automaten")), S_GARANT, &[H_METAL, H_FZ],
            ),
            Self::Inox1_4404 => m("1.4404", "Edelstahl 1.4404 (V4A)", G::Stainless, 70.0, 0.038, 30.0, 0.10, true, M10, S_GARANT, &[H_METAL, H_FZ]),
            Self::CastIron => m(
                "gjl250", "Grauguss GJL-250", G::CastIron, 90.0, 0.038, 80.0, 0.20, true,
                Some((1100.0, 0.28, "K2.2.C.UT")), S_GARANT, &[H_METAL, H_FZ],
            ),
            Self::Gfk => m(
                "gfk", "GFK", G::Composite, 244.0, 0.076, 50.0, 0.10, false, None,
                "Amana Composite-Tabelle; Bohren: Annahme", &[H_DUST, H_NO_DRILL],
            ),
            Self::Cfk => m(
                "cfk", "CFK", G::Composite, 183.0, 0.076, 50.0, 0.10, false, None,
                "Amana Composite-Tabelle; Bohren: Annahme",
                &[H_DUST, "CFK-Staub ist elektrisch leitfähig — Elektronik schützen", H_NO_DRILL],
            ),
            Self::Gjs400 => m(
                "gjs400", "Sphäroguss GJS-400-15", G::CastIron, 90.0, 0.038, 80.0, 0.20, true,
                Some((880.0, 0.28, "CMC 09.1")),
                "vc, fz, Bohren wie GJL-250 (Annahme); kc: Sandvik Technical Guide Fräsen D26 (aus K)",
                &[H_METAL, "vc, fz und Bohrwerte wie GJL-250 angenommen — Herstellerwerte prüfen"],
            ),
            Self::Ti6Al4V => m(
                "ti6al4v", "Titan Ti-6Al-4V (Grade 5)", G::Titanium, 45.0, 0.034, 30.0, 0.10, true,
                Some((1340.0, 0.25, "CMC 23.21")),
                "vc, fz: Korloy Super Endmill Ti (Nuten); kc: Sandvik Technical Guide Fräsen D26 (aus K)",
                &["Mit Kühlschmierung fräsen; Titanspäne sind brennbar", H_DRILL_INOX],
            ),
            Self::Inconel718 => m(
                "inconel718", "Inconel 718 (ausgehärtet)", G::Hrsa, 18.0, 0.008, 30.0, 0.10, true,
                Some((2920.0, 0.24, "CMC 20.22")),
                "vc, fz: Harvey SF_824900 (Nickellegierungen); kc: Sandvik Technical Guide Fräsen D26 (aus K)",
                &["Nur stabile Maschine mit Kühlschmierung", H_DRILL_INOX],
            ),
            Self::Hardened50 => m(
                "hardened50", "Gehärteter Stahl ~50 HRC", G::Hardened, 18.0, 0.008, 30.0, 0.10, true,
                Some((4210.0, 0.25, "CMC 04.1")),
                "vc, fz: Harvey SF_824900 (45–55 HRC); kc: Sandvik Technical Guide Fräsen D26 (aus K)",
                &["Werkzeug für gehärteten Stahl nötig", H_DRILL_INOX],
            ),
        }
    }

    pub fn group(self) -> MaterialGroup {
        self.data().group
    }

    /// ISO 513 main group.
    pub fn iso(self) -> IsoGroup {
        self.group().iso()
    }

    /// Specific cutting force kc1 [N/mm²] and exponent mc (Sandvik Coromant
    /// MC table); `None` for wood, plastics and composites (no value in
    /// the source).
    pub fn kc1_mc(self) -> Option<(f64, f64)> {
        self.data().kc.map(|(k, m, _)| (k, m))
    }

    pub fn as_str(self) -> &'static str {
        self.data().id
    }

    pub fn label(self) -> &'static str {
        self.data().label
    }

    pub fn hints(self) -> &'static [&'static str] {
        self.data().hints
    }

    pub fn parse(s: &str) -> Option<Self> {
        let k = s.trim().to_ascii_lowercase();
        let alias = match k.as_str() {
            "holz" => Some(Self::Wood),
            "aluminium" | "alu" => Some(Self::Aluminum),
            "aluminium_cast" | "cast_aluminum" | "alu_guss" => Some(Self::AluminumCast),
            "kunststoff" => Some(Self::Plastic),
            _ => None,
        };
        alias.or_else(|| Self::ALL.into_iter().find(|m| m.as_str() == k))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catalog_ids_are_unique_and_parse_back() {
        let mut ids = std::collections::HashSet::new();
        for m in Material::ALL {
            let d = m.data();
            assert!(ids.insert(d.id), "duplicate id {}", d.id);
            assert_eq!(Material::parse(d.id), Some(m));
            assert!(d.vc > 0.0 && d.fz6 > 0.0 && d.vc_drill > 0.0 && d.f_rev > 0.0, "{}", d.id);
        }
        // Stored ids of the four earlier materials stay.
        assert_eq!(Material::parse("aluminum"), Some(Material::Aluminum));
        assert_eq!(Material::parse("plastic"), Some(Material::Plastic));
        assert_eq!(serde_json::to_string(&Material::AluminumCast).unwrap(), "\"aluminum_cast\"");
        // Every group has a material.
        for g in MaterialGroup::ALL {
            assert!(Material::ALL.iter().any(|m| m.group() == g), "{}", g.label());
        }
        // Sandvik: S235 1500/0.25, 1.4301 2000/0.21, GJL-250 1100/0.28.
        assert_eq!(Material::S235.kc1_mc(), Some((1500.0, 0.25)));
        assert_eq!(Material::Inox1_4301.kc1_mc(), Some((2000.0, 0.21)));
        assert_eq!(Material::CastIron.kc1_mc(), Some((1100.0, 0.28)));
        assert_eq!(Material::Cfk.kc1_mc(), None);
    }

    /// ISO 513: every material has its main group; every metal (P, M, K, N,
    /// S, H) carries Kienzle values, wood, plastics and composites (O) none.
    #[test]
    fn iso_groups_and_kienzle_values() {
        for m in Material::ALL {
            let iso = m.iso();
            assert_eq!(iso == IsoGroup::O, m.kc1_mc().is_none(), "{}", m.as_str());
        }
        assert_eq!(Material::C45.iso(), IsoGroup::P);
        assert_eq!(Material::Inox1_4404.iso(), IsoGroup::M);
        assert_eq!(Material::Gjs400.iso(), IsoGroup::K);
        assert_eq!(Material::Al7075.iso(), IsoGroup::N);
        assert_eq!(Material::Ti6Al4V.iso(), IsoGroup::S);
        assert_eq!(Material::Inconel718.iso(), IsoGroup::S);
        assert_eq!(Material::Hardened50.iso(), IsoGroup::H);
        assert_eq!(Material::Pom.iso(), IsoGroup::O);
        for g in IsoGroup::ALL {
            assert!(Material::ALL.iter().any(|m| m.iso() == g), "{}", g.letter());
        }
    }

    /// kc1.1 / mc from Sandvik's power constant K (Technical Guide Milling,
    /// D26: Pc = ap·ae·vf·K / 100 000 with η 0,8 → kc = 480·K), fitted over
    /// its fz columns at ae/Dc = 0,8 with hm of D23: the fit gives the
    /// published Sandvik values within 2,5 %, and the derived values of the
    /// catalog.
    #[test]
    fn kienzle_values_from_sandviks_power_constant() {
        let hm = |fz: f64| 180.0 * 0.8 * fz / (std::f64::consts::PI * 0.8_f64.asin().to_degrees());
        let fit = |ks: &[f64]| -> (f64, f64) {
            let pts: Vec<(f64, f64)> =
                ks.iter().zip([0.1, 0.2, 0.4]).map(|(k, fz)| (hm(fz).ln(), (480.0 * k).ln())).collect();
            let n = pts.len() as f64;
            let (mx, my) = (pts.iter().map(|p| p.0).sum::<f64>() / n, pts.iter().map(|p| p.1).sum::<f64>() / n);
            let sl = pts.iter().map(|p| (p.0 - mx) * (p.1 - my)).sum::<f64>()
                / pts.iter().map(|p| (p.0 - mx).powi(2)).sum::<f64>();
            ((my - sl * mx).exp(), -sl)
        };
        let close = |m: Material, ks: &[f64], tol: f64| {
            let (kc1, mc) = fit(ks);
            let (k, e) = m.kc1_mc().unwrap();
            assert!((kc1 - k).abs() <= tol * k, "{}: fit {kc1:.0} vs {k}", m.as_str());
            assert!((mc - e).abs() <= 0.012, "{}: fit mc {mc:.3} vs {e}", m.as_str());
        };
        // Published Sandvik values (MC tables) reproduced.
        close(Material::S235, &[5.7, 4.8, 4.0], 0.025);
        close(Material::Steel42CrMo4, &[7.6, 6.4, 5.4], 0.025);
        close(Material::Inox1_4301, &[6.9, 6.0, 5.2], 0.025);
        close(Material::CastIron, &[4.5, 3.7, 3.1], 0.025);
        close(Material::Aluminum, &[2.5, 2.1], 0.025);
        close(Material::Copper, &[5.1, 4.3], 0.025);
        // Derived (CMC 09.1, 23.21, 20.22, 04.1), rounded to 10 N/mm².
        close(Material::Gjs400, &[3.7, 3.0, 2.5], 0.01);
        close(Material::Ti6Al4V, &[5.1, 4.3], 0.01);
        close(Material::Inconel718, &[11.0, 9.3], 0.01);
        close(Material::Hardened50, &[16.0, 13.5], 0.01);
    }
}

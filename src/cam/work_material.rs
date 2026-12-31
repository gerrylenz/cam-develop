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
            Self::P => t!("material.iso.p"),
            Self::M => t!("material.iso.m"),
            Self::K => t!("material.iso.k"),
            Self::N => t!("material.iso.n"),
            Self::S => t!("material.iso.s"),
            Self::H => t!("material.iso.h"),
            Self::O => t!("material.iso.o"),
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
            Self::Wood => t!("material.group.wood"),
            Self::Plastic => t!("material.group.plastic"),
            Self::AluWrought => t!("material.group.alu_wrought"),
            Self::AluCast => t!("material.group.alu_cast"),
            Self::Copper => t!("material.group.copper"),
            Self::Steel => t!("material.group.steel"),
            Self::Stainless => t!("material.group.stainless"),
            Self::CastIron => t!("material.group.cast_iron"),
            Self::Composite => t!("material.group.composite"),
            Self::Hrsa => t!("material.group.hrsa"),
            Self::Titanium => t!("material.group.titanium"),
            Self::Hardened => t!("material.group.hardened"),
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
    /// One the user made ([`OwnMaterial`], by its id).
    Own(u64),
}

/// A work material the user made from one of the catalogue: its group, hints
/// and what no value is entered for (thread milling, course of fz over Ø) are
/// those of `like`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OwnMaterial {
    pub id: u64,
    pub name: String,
    pub like: Material,
    /// Milling: cutting speed [m/min], feed per tooth at Ø6 [mm].
    pub vc: f64,
    pub fz6: f64,
    /// Drilling on this machine: cutting speed [m/min], feed per turn [mm].
    pub vc_drill: f64,
    pub f_rev: f64,
    /// Specific cutting force [N/mm²] and its exponent; 0: none (wood,
    /// plastics, composites).
    #[serde(default)]
    pub kc1: f64,
    #[serde(default)]
    pub mc: f64,
}

/// Share of an industrial drilling speed on a gantry machine.
pub const HOBBY_DRILL_SHARE: f64 = 0.75;

impl OwnMaterial {
    /// A new one, without a name, with the values of `m` as they apply on this
    /// machine.
    pub fn like(m: Material, hobby: bool) -> Self {
        let (d, m) = (m.data(), m.base());
        let (kc1, mc) = d.kc.map_or((0.0, 0.0), |k| (k.0, k.1));
        let share = if d.drill_industrial && hobby { HOBBY_DRILL_SHARE } else { 1.0 };
        let id = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(1, |t| t.as_nanos() as u64);
        Self { id, name: String::new(), like: m, vc: d.vc, fz6: d.fz6, vc_drill: d.vc_drill * share, f_rev: d.f_rev, kc1, mc }
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.name.trim().is_empty() || self.name.chars().count() > 60 {
            return Err(t!("own_material.bad_name").into());
        }
        let metal = matches!(self.like, Material::Own(_)) || self.like.iso() != IsoGroup::O;
        let values = (1.0..=2000.0).contains(&self.vc)
            && (0.001..=1.0).contains(&self.fz6)
            && (1.0..=1000.0).contains(&self.vc_drill)
            && (0.005..=2.0).contains(&self.f_rev);
        let force = (100.0..=10_000.0).contains(&self.kc1) && (0.0..=0.6).contains(&self.mc);
        if matches!(self.like, Material::Own(_)) || !values {
            return Err(t!("own_material.bad_values").into());
        }
        if metal && !force {
            return Err(t!("own_material.bad_kc").into());
        }
        Ok(())
    }
}

/// An own material known in this session.
struct Known {
    own: OwnMaterial,
    data: MaterialData,
    /// In the lists (else deleted, but the undo steps may still name it).
    listed: bool,
}

static OWN: std::sync::RwLock<std::collections::BTreeMap<u64, Known>> = std::sync::RwLock::new(std::collections::BTreeMap::new());

/// Makes `own` known (again): from now on it cuts with these values.
pub fn know(own: &OwnMaterial) {
    let Ok(mut map) = OWN.write() else { return };
    if let Some(k) = map.get_mut(&own.id).filter(|k| k.own == *own) {
        k.listed = true;
        return;
    }
    let base = own.like.data();
    // (Texts of the catalogue live as long as the program; so do these.)
    let leak = |s: String| -> &'static str { Box::leak(s.into_boxed_str()) };
    let data = MaterialData {
        id: leak(format!("own:{}", own.id)),
        label: leak(own.name.clone()),
        group: base.group,
        vc: own.vc,
        fz6: own.fz6,
        vc_drill: own.vc_drill,
        f_rev: own.f_rev,
        drill_industrial: false,
        kc: (own.kc1 > 0.0).then_some((own.kc1, own.mc, "–")),
        source: "",
        hints: base.hints,
    };
    map.insert(own.id, Known { own: own.clone(), data, listed: true });
}

/// Is an own material of this id in the lists?
pub fn is_listed(id: u64) -> bool {
    OWN.read().is_ok_and(|m| m.get(&id).is_some_and(|k| k.listed))
}

/// Takes it out of the lists.
pub fn unlist(id: u64) {
    if let Ok(mut m) = OWN.write()
        && let Some(k) = m.get_mut(&id)
    {
        k.listed = false;
    }
}

/// The own materials, by name.
pub fn own_materials() -> Vec<OwnMaterial> {
    let mut v: Vec<OwnMaterial> = OWN.read().map(|m| m.values().filter(|k| k.listed).map(|k| k.own.clone()).collect()).unwrap_or_default();
    v.sort_by_key(|o| o.name.to_lowercase());
    v
}

/// Catalog values of one material.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MaterialData {
    pub id: &'static str,
    /// Language key of the name (see [`Material::label`]).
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
    /// Hints shown with the material (safety, assumptions): language keys.
    pub hints: &'static [&'static str],
}

const H_WOOD_DRILL: &str = "material.hint.wood_drill";
const H_METAL: &str = "material.hint.mql";
const H_FZ: &str = "material.hint.fz_steel";
const H_DUST: &str = "material.hint.dust";
const H_NO_DRILL: &str = "material.hint.drill_like_hard_plastic";

const S_WOOD: &str = "Herstellertabelle 2021; Bohren: ohne Quelle";
const S_HARD_PLASTIC: &str = "Herstellertabelle 2021 „Hartkunststoff“; Bohren: MCG";
const S_SOFT_PLASTIC: &str = "Herstellertabelle 2021 „Weichkunststoff“; Bohren: MCG";
const S_ALU: &str = "Herstellertabelle 2021; Bohren: Horn; kc: Sandvik";
const S_STEEL: &str = "Herstellertabelle 2021 „Stahl“; Bohren: Horn; kc: Sandvik";
const S_GARANT: &str = "vc: Garant 201308; Bohren: Horn; kc: Sandvik";
const H_DRILL_INOX: &str = "material.hint.drill_like_inox";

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
            Self::Wood => m("wood", "material.name.wood", G::Wood, 500.0, 0.090, 120.0, 0.12, false, None, S_WOOD, &[H_WOOD_DRILL]),
            Self::Hardwood => m("hardwood", "material.name.hardwood", G::Wood, 450.0, 0.085, 120.0, 0.12, false, None, S_WOOD, &[H_WOOD_DRILL]),
            Self::Mdf => m("mdf", "material.name.mdf", G::Wood, 450.0, 0.30, 120.0, 0.12, false, None, S_WOOD, &[H_WOOD_DRILL]),
            Self::Plywood => m(
                "plywood", "material.name.plywood", G::Wood, 450.0, 0.15, 120.0, 0.12, false, None,
                "fz: Freud (Plywood); vc wie Hartholz (Annahme); Bohren: ohne Quelle",
                &["material.hint.vc_like_hardwood", H_WOOD_DRILL],
            ),
            Self::Plastic => m("plastic", "material.name.plastic", G::Plastic, 600.0, 0.090, 50.0, 0.10, false, None, S_SOFT_PLASTIC, &[]),
            Self::Pp => m("pp", "material.name.pp", G::Plastic, 600.0, 0.090, 30.0, 0.20, false, None, "Herstellertabelle 2021 „Weichkunststoff“; Bohren: Röchling", &[]),
            Self::Ptfe => m(
                "ptfe", "material.name.ptfe", G::Plastic, 600.0, 0.090, 50.0, 0.10, false, None, S_SOFT_PLASTIC,
                &["material.hint.ptfe_overheat"],
            ),
            Self::Pom => m("pom", "material.name.pom", G::Plastic, 550.0, 0.080, 50.0, 0.10, false, None, S_HARD_PLASTIC, &[]),
            Self::Pa6 => m("pa6", "material.name.pa6", G::Plastic, 550.0, 0.080, 50.0, 0.10, false, None, S_HARD_PLASTIC, &[]),
            Self::Pmma => m(
                "pmma", "material.name.pmma", G::Plastic, 550.0, 0.080, 40.0, 0.10, false, None,
                "Herstellertabelle 2021 „Hartkunststoff“; Bohren: Röhm",
                &["material.hint.pmma_cool"],
            ),
            Self::Pc => m(
                "pc", "material.name.pc", G::Plastic, 550.0, 0.080, 50.0, 0.10, false, None, S_HARD_PLASTIC,
                &["material.hint.pc_air_only"],
            ),
            Self::Pvc => m("pvc", "material.name.pvc", G::Plastic, 550.0, 0.080, 50.0, 0.20, false, None, "Herstellertabelle 2021 „Hartkunststoff“; Bohren: Kömmerling", &[]),
            Self::Abs => m("abs", "material.name.abs", G::Plastic, 550.0, 0.080, 50.0, 0.10, false, None, S_HARD_PLASTIC, &[]),
            Self::ToolingBoard => m(
                "tooling_board", "material.name.tooling_board", G::Plastic, 300.0, 0.20, 50.0, 0.10, false, None,
                "Sika „SikaBlock Fräsparameter“ (M80); Bohren: wie Kunststoff (Annahme)",
                &["material.hint.drill_like_plastic"],
            ),
            Self::Aluminum => m("aluminum", "material.name.aluminum", G::AluWrought, 500.0, 0.050, 250.0, 0.18, true, AL, S_ALU, &[]),
            Self::Al6060 => m("al_6060", "material.name.al_6060", G::AluWrought, 500.0, 0.050, 250.0, 0.18, true, AL, S_ALU, &[]),
            Self::Al5083 => m(
                "al_5083", "material.name.al_5083", G::AluWrought, 500.0, 0.050, 250.0, 0.18, true, AL, S_ALU,
                &["material.hint.kc_aged"],
            ),
            Self::Al7075 => m(
                "al_7075", "material.name.al_7075", G::AluWrought, 500.0, 0.050, 250.0, 0.18, true, AL, S_ALU,
                &["material.hint.kc_7075"],
            ),
            Self::Al2017a => m("al_2017a", "material.name.al_2017a", G::AluWrought, 500.0, 0.050, 250.0, 0.18, true, AL, S_ALU, &[]),
            Self::AluminumCast => m("aluminum_cast", "material.name.aluminum_cast", G::AluCast, 200.0, 0.025, 200.0, 0.18, true, AL_CAST, S_ALU, &[]),
            Self::AlSi10Mg => m("alsi10mg", "material.name.alsi10mg", G::AluCast, 200.0, 0.025, 200.0, 0.18, true, AL_CAST, S_ALU, &[]),
            Self::AlSi12 => m("alsi12", "material.name.alsi12", G::AluCast, 200.0, 0.025, 180.0, 0.15, true, AL_CAST, S_ALU, &[]),
            Self::Brass => m(
                "brass", "material.name.brass", G::Copper, 365.0, 0.050, 140.0, 0.18, true,
                Some((550.0, 0.25, "N3.3.U.UT")), S_ALU, &[],
            ),
            Self::Copper => m("copper", "material.name.copper", G::Copper, 365.0, 0.050, 160.0, 0.15, true, CU, S_ALU, &[]),
            Self::Bronze => m("bronze", "material.name.bronze", G::Copper, 365.0, 0.050, 140.0, 0.18, true, CU, S_ALU, &[]),
            Self::S235 => m(
                "s235", "material.name.s235", G::Steel, 75.0, 0.038, 100.0, 0.15, true,
                Some((1500.0, 0.25, "P1.1.Z.AN")), S_STEEL, &[H_METAL],
            ),
            Self::C45 => m(
                "c45", "material.name.c45", G::Steel, 75.0, 0.038, 90.0, 0.15, true,
                Some((1700.0, 0.25, "P1.2.Z.AN")), S_STEEL, &[H_METAL],
            ),
            Self::FreeCuttingSteel => m(
                "11smnpb30", "material.name.11smnpb30", G::Steel, 75.0, 0.038, 90.0, 0.14, true,
                Some((1180.0, 0.25, "P1.4.Z.AN")), S_STEEL, &[H_METAL],
            ),
            Self::Steel16MnCr5 => m(
                "16mncr5", "material.name.16mncr5", G::Steel, 75.0, 0.038, 80.0, 0.12, true,
                Some((1700.0, 0.25, "P2.1.Z.AN")), S_STEEL, &[H_METAL],
            ),
            Self::Steel42CrMo4 => m("42crmo4", "material.name.42crmo4", G::Steel, 70.0, 0.038, 65.0, 0.12, true, P25, S_GARANT, &[H_METAL, H_FZ]),
            Self::Steel1_2312 => m("1.2312", "material.name.1_2312", G::Steel, 70.0, 0.038, 65.0, 0.12, true, P25, S_GARANT, &[H_METAL, H_FZ]),
            Self::Inox1_4301 => m("1.4301", "material.name.1_4301", G::Stainless, 70.0, 0.038, 30.0, 0.10, true, M10, S_GARANT, &[H_METAL, H_FZ]),
            Self::Inox1_4305 => m(
                "1.4305", "material.name.1_4305", G::Stainless, 70.0, 0.038, 30.0, 0.10, true,
                Some((1800.0, 0.21, "M1.x.Z.AQ Automaten")), S_GARANT, &[H_METAL, H_FZ],
            ),
            Self::Inox1_4404 => m("1.4404", "material.name.1_4404", G::Stainless, 70.0, 0.038, 30.0, 0.10, true, M10, S_GARANT, &[H_METAL, H_FZ]),
            Self::CastIron => m(
                "gjl250", "material.name.gjl250", G::CastIron, 90.0, 0.038, 80.0, 0.20, true,
                Some((1100.0, 0.28, "K2.2.C.UT")), S_GARANT, &[H_METAL, H_FZ],
            ),
            Self::Gfk => m(
                "gfk", "material.name.gfk", G::Composite, 244.0, 0.076, 50.0, 0.10, false, None,
                "Amana Composite-Tabelle; Bohren: Annahme", &[H_DUST, H_NO_DRILL],
            ),
            Self::Cfk => m(
                "cfk", "material.name.cfk", G::Composite, 183.0, 0.076, 50.0, 0.10, false, None,
                "Amana Composite-Tabelle; Bohren: Annahme",
                &[H_DUST, "material.hint.cfk_dust", H_NO_DRILL],
            ),
            Self::Gjs400 => m(
                "gjs400", "material.name.gjs400", G::CastIron, 90.0, 0.038, 80.0, 0.20, true,
                Some((880.0, 0.28, "CMC 09.1")),
                "vc, fz, Bohren wie GJL-250 (Annahme); kc: Sandvik Technical Guide Fräsen D26 (aus K)",
                &[H_METAL, "material.hint.like_gjl250"],
            ),
            Self::Ti6Al4V => m(
                "ti6al4v", "material.name.ti6al4v", G::Titanium, 45.0, 0.034, 30.0, 0.10, true,
                Some((1340.0, 0.25, "CMC 23.21")),
                "vc, fz: Korloy Super Endmill Ti (Nuten); kc: Sandvik Technical Guide Fräsen D26 (aus K)",
                &["material.hint.titanium", H_DRILL_INOX],
            ),
            Self::Inconel718 => m(
                "inconel718", "material.name.inconel718", G::Hrsa, 18.0, 0.008, 30.0, 0.10, true,
                Some((2920.0, 0.24, "CMC 20.22")),
                "vc, fz: Harvey SF_824900 (Nickellegierungen); kc: Sandvik Technical Guide Fräsen D26 (aus K)",
                &["material.hint.inconel", H_DRILL_INOX],
            ),
            Self::Hardened50 => m(
                "hardened50", "material.name.hardened50", G::Hardened, 18.0, 0.008, 30.0, 0.10, true,
                Some((4210.0, 0.25, "CMC 04.1")),
                "vc, fz: Harvey SF_824900 (45–55 HRC); kc: Sandvik Technical Guide Fräsen D26 (aus K)",
                &["material.hint.hardened_tool", H_DRILL_INOX],
            ),
            // One nobody knows has no values of its own: hardened steel, the
            // slowest there is.
            Self::Own(id) => OWN.read().ok().and_then(|m| m.get(&id).map(|k| k.data)).unwrap_or_else(|| Self::Hardened50.data()),
        }
    }

    pub fn own_id(self) -> Option<u64> {
        if let Self::Own(id) = self { Some(id) } else { None }
    }

    pub fn own(self) -> Option<OwnMaterial> {
        let id = self.own_id()?;
        OWN.read().ok()?.get(&id).map(|k| k.own.clone())
    }

    /// The material of the catalogue it is, or is like.
    pub fn base(self) -> Self {
        match self {
            Self::Own(_) => self.own().map_or(Self::Hardened50, |o| o.like),
            m => m,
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
        // An own one is called as the user calls it.
        if self.own_id().is_some_and(|_| self.own().is_some()) {
            return self.data().label;
        }
        crate::i18n::tr(self.data().label)
    }

    /// Hints in the current language.
    pub fn hints(self) -> Vec<&'static str> {
        self.data().hints.iter().map(|k| crate::i18n::tr(k)).collect()
    }

    pub fn parse(s: &str) -> Option<Self> {
        let k = s.trim().to_ascii_lowercase();
        let alias = match k.as_str() {
            "holz" => Some(Self::Wood),
            "aluminium" | "alu" => Some(Self::Aluminum),
            "aluminium_cast" | "cast_aluminum" | "alu_guss" => Some(Self::AluminumCast),
            "kunststoff" => Some(Self::Plastic),
            _ => k.strip_prefix("own:").and_then(|id| id.parse().ok()).map(Self::Own),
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

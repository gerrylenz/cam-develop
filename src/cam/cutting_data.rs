//! Cutting data of an operation: spindle speed and feed stay the stored values,
//! the others follow from them.
//!
//! Formulas (Sandvik Coromant, „Milling / Drilling formulas and definitions“):
//! vc = π·Dc·n / 1000, vf = n·zc·fz (drilling: vf = n·fn),
//! Q = ap·ae·vf / 1000; side milling with ae < Dc/2:
//! hex = fz·2·√(ae/Dc − (ae/Dc)²).
//!
//! Cutting force by Kienzle: kc = kc1.1 · h^−mc · K_sch, Fc = kc · b · h
//! (kc1.1 at h = b = 1 mm; Sandvik's kc1 is the same quantity, given for
//! rake angle 0°). Correction factors (H. Tschätsch, „Praxis der
//! Zerspantechnik“, 10. Aufl. 2011, S. 18; H. Schönherr, „Spanende
//! Fertigung“, 2002, S. 16–22): cutting material K_sch (see
//! [`ToolMaterial::k_factor`]) and wear K_ver = 1,5 (shown as a reserve, not
//! planned with). The rake angle stays at the 0° of the kc1 values (tools
//! carry no rake angle; a positive rake only lowers the force). Spindle:
//! power at the cutter = η × rated power (Sandvik ηmt = 0,8), torque
//! Mc = Pc·30 000 / (π·n).

use crate::cam::operations::{CamOperation, OperationKind};
use crate::cam::tool::{CuttingToolSpec, ToolMaterial};
use crate::cam::tool_library::{MachineClass, MachineProfile, Material};

/// Adaptive clearing (high efficiency milling, HEM): radial engagement as a
/// share of Dc. Source: Harvey Performance, „HEM Guidebook“ (2017), p. 25:
/// „7-30% of the tool diameter radially and up to twice the cutter diameter
/// axially“; the lower end for the less stiff hobby machine.
pub const HEM_AE_MIN: f64 = 0.07;
pub const HEM_AE_MAX: f64 = 0.30;
pub const HEM_AP_MAX_D: f64 = 2.0;
pub fn hem_ae_share(class: MachineClass) -> f64 {
    match class {
        MachineClass::Hobby => 0.10,
        MachineClass::Industry => 0.15,
    }
}

/// Feed per tooth for the same maximum chip thickness at ae < Dc/2 (chip
/// thinning; Sandvik „Milling formulas“, HEM Guidebook p. 20):
/// fz = hex·Dc / (2·√(Dc·ae − ae²)), hex = table feed per tooth.
pub fn chip_thinning_fz(hex: f64, d: f64, ae: f64) -> f64 {
    if ae >= 0.5 * d || ae <= 1e-9 {
        return hex;
    }
    hex * d / (2.0 * (d * ae - ae * ae).sqrt())
}

/// Average chip thickness [mm]: chip area per tooth (fz·ae) over the arc of
/// engagement (Dc/2·φ, φ = arccos(1 − 2·ae/Dc)); for ae/Dc ≤ 0.1 it is
/// Sandvik's hm ≈ fz·√(ae/Dc).
pub fn average_chip_thickness(fz: f64, d: f64, ae: f64) -> f64 {
    let ae = ae.clamp(1e-9, d);
    let phi = (1.0 - 2.0 * ae / d).clamp(-1.0, 1.0).acos();
    fz * ae / (0.5 * d * phi)
}

/// Kienzle values of a material with a tool's cutting material.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Kienzle {
    /// Specific cutting force at h = b = 1 mm [N/mm²].
    pub kc11: f64,
    pub mc: f64,
    /// Cutting material factor K_sch.
    pub k_tool: f64,
}

/// Wear factor K_ver of the Kienzle correction: „Erfahrungswert 1,5“
/// (Tschätsch; Schönherr). The values are planned with a sharp edge; this
/// is the reserve a worn edge needs.
pub const WEAR_FACTOR: f64 = 1.5;

impl Kienzle {
    pub fn of(material: Material, tool_material: ToolMaterial) -> Option<Self> {
        material.kc1_mc().map(|(kc11, mc)| Self { kc11, mc, k_tool: tool_material.k_factor() })
    }

    /// Specific cutting force at chip thickness `h` [N/mm²]: kc1.1·h^−mc·K_sch.
    pub fn kc(&self, h: f64) -> f64 {
        self.kc11 * h.max(1e-4).powf(-self.mc) * self.k_tool
    }

    /// Cutting force [N] on a chip of width `b` and thickness `h`:
    /// Fc = kc1.1·b·h^(1−mc)·K_sch.
    pub fn force_n(&self, b: f64, h: f64) -> f64 {
        self.kc(h) * b * h.max(1e-4)
    }
}

/// Net power at the cutter [kW] (Sandvik „Milling formulas“):
/// Pc = ae·ap·vf·kc / (60·10⁶), kc at the average chip thickness hm.
pub fn net_power_kw(ap: f64, ae: f64, vf: f64, fz: f64, d: f64, k: &Kienzle) -> f64 {
    let hm = average_chip_thickness(fz, d, ae).max(1e-4);
    ae * ap * vf * k.kc(hm) / 60.0e6
}

/// Torque at the cutter [Nm]: Mc = Pc·30 000 / (π·n).
pub fn torque_nm(pc_kw: f64, rpm: f64) -> f64 {
    if rpm <= 1e-6 { 0.0 } else { pc_kw * 30_000.0 / (std::f64::consts::PI * rpm) }
}

/// Slot or heavy side milling (ae above the HEM range): ap at most 1 × Dc.
/// Source: solid carbide end mill recommendations for slotting, e.g. Harvey
/// Tool speeds & feeds charts and Sandvik Coromant CoroMill Plura („slot
/// milling ap ≤ 1 × Dc“).
pub const SLOT_AP_MAX_D: f64 = 1.0;

/// Stepdown from the spindle power at the cutter (η × rated) at radial
/// engagement `ae` and feed `feed` (Sandvik: Pc = ae·ap·vf·kc / 60·10⁶,
/// linear in ap), capped by
/// `ap_max_d`·Dc and the flute length, then lowered to the machine's
/// stiffness share. Without spindle power or kc the table stepdown stays.
fn power_stepdown(
    ae: f64,
    feed: f64,
    fz: f64,
    tool: &CuttingToolSpec,
    machine: &MachineProfile,
    material: Material,
    table_ap: f64,
    ap_max_d: f64,
) -> (f64, String) {
    let d = tool.diameter;
    let mut ap_max = ap_max_d * d;
    if tool.flute_length > 1e-6 {
        ap_max = ap_max.min(tool.flute_length);
    }
    let floor05 = |v: f64| ((v / 0.05 + 1e-9).floor() * 5.0 / 100.0).max(0.05);
    match (machine.power_at_cutter(), Kienzle::of(material, tool.tool_material)) {
        (Some(p), Some(k)) => {
            let per_mm = net_power_kw(1.0, ae, feed, fz, d, &k);
            let ap_power = (p / per_mm).min(ap_max);
            let share = machine.stiffness_share();
            let ap = floor05(ap_power * share);
            let note = if share < 1.0 - 1e-9 {
                t!(
                    "cutting.ap_from_power_share",
                    ap_power = format!("{ap_power:.2}"),
                    p = format!("{p:.2}"),
                    eta = format!("{:.2}", machine.eta()),
                    share = format!("{:.0}", share * 100.0),
                    ap = format!("{ap:.2}")
                )
            } else {
                t!("cutting.ap_from_power", p = format!("{p:.2}"), eta = format!("{:.2}", machine.eta()))
            };
            (ap, note)
        }
        (None, _) => (
            floor05(table_ap.min(ap_max)),
            t!("cutting.no_spindle_power").to_string(),
        ),
        (Some(_), None) => (
            floor05(table_ap.min(ap_max)),
            t!("cutting.no_kc").to_string(),
        ),
    }
}

/// Radial engagement [mm] an operation's cutting values are calculated
/// for, with the reason: adaptive clearing its stepover (HEM), facing its
/// stepover, pocket / contour / slot / stock clearing / wrapping a full slot
/// (the first ring after the entry, the first pass beside the stock, the
/// slot, the centre line of a wrapped groove).
/// `None`: drilling and 3D finishing (no power stepdown).
pub fn formula_ae(op: &CamOperation, d: f64) -> Option<(f64, &'static str)> {
    let step = |why| Some(if op.stepover > 1e-6 { (op.stepover.min(d), why) } else { (d, t!("cutting.ae.full_slot")) });
    match op.kind {
        OperationKind::AdaptiveClearing => step(t!("cutting.ae.stepover_hem")),
        OperationKind::FaceMilling => step(t!("cutting.ae.stepover")),
        OperationKind::PocketMilling => Some((d, t!("cutting.ae.pocket"))),
        OperationKind::ContourMilling => Some((d, t!("cutting.ae.contour"))),
        OperationKind::SlotMilling => Some((d, t!("cutting.ae.full_slot"))),
        // Abwickeln: each layer's centre line is a full slot.
        OperationKind::Wrapping | OperationKind::MantleClearing | OperationKind::TubeEnd => Some((d, t!("cutting.ae.full_slot"))),
        OperationKind::StockClearing => Some((d, t!("cutting.ae.stock_clearing"))),
        _ => None,
    }
}

/// Note prefix of the formula stepdown (all milling kinds but adaptive):
/// language key, match with [`crate::i18n::starts_with_key`].
pub const FORMULA_NOTE_KEY: &str = "cutting.prefix.formula";

/// Note prefix of the HEM cutting values (language key).
const HEM_NOTE_KEY: &str = "cutting.prefix.hem";

/// Cutting values by formula for any operation: adaptive clearing its HEM
/// values; the other milling kinds the stepdown from the spindle power at
/// their [`formula_ae`] with the operation's feed and speed. Drilling and
/// 3D finishing keep theirs.
pub fn apply_formula_cut(op: &mut CamOperation, tool: &CuttingToolSpec, machine: &MachineProfile, material: Material) {
    crate::cam::surface_level::follow(op, tool, material);
    if op.kind == OperationKind::AdaptiveClearing {
        apply_adaptive_cut(op, tool, machine, material);
        return;
    }
    if op.kind == OperationKind::FaceMilling {
        apply_face_cut(op, tool, machine, material);
        return;
    }
    if op.kind == OperationKind::Chamfering {
        apply_chamfer_cut(op, tool, machine);
        return;
    }
    let d = tool.diameter;
    let (n, z) = (op.spindle_rpm, teeth(tool));
    if tool.kind.is_axial() || d <= 1e-6 || n <= 1e-6 || op.feed_rate <= 1e-6 {
        return;
    }
    let Some((ae, why)) = formula_ae(op, d) else {
        return;
    };
    let fz = op.feed_rate / (n * z);
    let ap_max_d = if ae <= HEM_AE_MAX * d + 1e-9 { HEM_AP_MAX_D } else { SLOT_AP_MAX_D };
    let table_ap = tool.stepdown.filter(|v| *v > 0.0).unwrap_or(op.stepdown);
    let (ap, note) = power_stepdown(ae, op.feed_rate, fz, tool, machine, material, table_ap, ap_max_d);
    op.stepdown = ap;
    op.strategy_notes.retain(|n| !crate::i18n::starts_with_key(n, FORMULA_NOTE_KEY));
    op.strategy_notes.push(t!(
        "cutting.formula_note",
        prefix = crate::i18n::tr(FORMULA_NOTE_KEY),
        ae = format!("{ae:.2}"),
        why = why,
        ap = format!("{ap:.2}"),
        ap_max = format!("{ap_max_d:.0}"),
        note = note
    ));
}

/// All cutting values of an operation from its tool: the tool table's F, S,
/// stepdown and stepover, then the formula. Nothing of another tool's values
/// stays: without a table stepdown it starts at 0.5 × Dc. Reaming and tapping
/// are one pass (tapping: feed = speed × pitch); plasma cutting keeps the
/// values of its cut chart.
pub fn apply_tool_values(op: &mut CamOperation, tool: &CuttingToolSpec, machine: &MachineProfile, material: Material) {
    use crate::cam::planning::automatic_planner::{apply_tool_defaults, tap_defaults};
    if op.kind == OperationKind::PlasmaCutting {
        return;
    }
    if op.kind == OperationKind::Tapping && tool.kind == crate::cam::tool::ToolKind::Tap {
        tap_defaults(op, tool);
        return;
    }
    if op.stepdown > 0.0 && tool.diameter > 1e-6 {
        op.stepdown = (tool.diameter * 0.5).max(0.05);
    }
    apply_tool_defaults(op, tool);
    if matches!(op.kind, OperationKind::Reaming | OperationKind::Tapping | OperationKind::CenterDrilling) {
        op.stepdown = 0.0;
        op.stepover = 0.0;
    }
    apply_formula_cut(op, tool, machine, material);
}

/// Another tool for the operation: its cutting values ([`apply_tool_values`])
/// and, for a pocket, the wall pass (ae 5 % of its Dc).
pub fn change_tool(op: &mut CamOperation, tool: &CuttingToolSpec, machine: &MachineProfile, material: Material) {
    op.tool_id = Some(tool.id);
    apply_tool_values(op, tool, machine, material);
    if op.kind == OperationKind::PocketMilling {
        op.finish.wall_step = pocket_finish_defaults(tool.diameter).wall_step;
    }
}

/// Cutting values of an adaptive clearing.
#[derive(Debug, Clone, PartialEq)]
pub struct AdaptiveCut {
    pub ae: f64,
    pub ap: f64,
    pub feed: f64,
    /// Net power at these values [kW] (`None`: no kc for the material).
    pub power_kw: Option<f64>,
    pub note: String,
}

/// HEM values for the tool at its table speed: ae as share of Dc, fz raised
/// for the thin chip, ap up to 2·Dc and the flute length — and, with a known
/// spindle power and kc, only as deep as that power allows, then lowered to
/// the machine's stiffness share (gantry machines).
pub fn adaptive_cut(
    tool: &CuttingToolSpec,
    machine: &MachineProfile,
    material: Material,
    table_ap: f64,
) -> Option<AdaptiveCut> {
    let (d, n, z) = (tool.diameter, tool.default_rpm, teeth(tool));
    if tool.kind.is_axial() || d <= 1e-6 || n <= 1e-6 || tool.default_feed <= 1e-6 {
        return None;
    }
    let ae = (hem_ae_share(machine.class()) * d * 100.0).round() / 100.0;
    let fz = chip_thinning_fz(tool.default_feed / (n * z), d, ae);
    let feed = (fz * n * z).clamp(1.0, 20_000.0).round();
    let fz = feed / (n * z);
    let (ap, note) = power_stepdown(ae, feed, fz, tool, machine, material, table_ap, HEM_AP_MAX_D);
    let power_kw = Kienzle::of(material, tool.tool_material).map(|k| net_power_kw(ap, ae, feed, fz, d, &k));
    Some(AdaptiveCut {
        ae,
        ap,
        feed,
        power_kw,
        note: t!(
            "cutting.hem_note",
            prefix = crate::i18n::tr(HEM_NOTE_KEY),
            ae = format!("{ae:.2}"),
            share = format!("{:.0}", hem_ae_share(machine.class()) * 100.0),
            fz = format!("{fz:.4}"),
            ap = format!("{ap:.2}"),
            note = note
        ),
    })
}

/// Writes the HEM values into an adaptive clearing (no-op for other kinds).
pub fn apply_adaptive_cut(op: &mut CamOperation, tool: &CuttingToolSpec, machine: &MachineProfile, material: Material) {
    if op.kind != OperationKind::AdaptiveClearing {
        return;
    }
    let table_ap = tool.stepdown.filter(|v| *v > 0.0).unwrap_or(op.stepdown);
    let Some(c) = adaptive_cut(tool, machine, material, table_ap) else {
        return;
    };
    op.spindle_rpm = tool.default_rpm;
    op.feed_rate = c.feed;
    op.stepover = c.ae;
    op.stepdown = c.ap;
    op.strategy_notes.retain(|n| !crate::i18n::starts_with_key(n, HEM_NOTE_KEY));
    op.strategy_notes.push(c.note);
}

/// Planfräsen with spiral / zig-zag rows: the cutter diameter per pass is
/// this many times the radial width, ae = Dc / 1.35. Sandvik Coromant gives
/// no stepover for several passes; its face milling rule „Use a cutter
/// diameter that is 20 to 50% larger than the workpiece“ (Knowledge ›
/// Milling › Face milling, application checklist), applied to each pass,
/// gives ae = Dc/1.5 … Dc/1.2 — the middle is used. Derived, not a
/// manufacturer value.
pub const FACE_DC_PER_AE: f64 = 1.35;

/// Finishing stepdown of Planfräsen [mm]: Sandvik Coromant, Face milling:
/// „In finishing, the recommended axial depth of cut is 0.5 – 1.0 mm“ — the
/// lower end.
pub const FACE_FINISH_AP_MM: f64 = 0.5;

/// Note prefix of the Planfräsen cutting values: language key, match with
/// [`crate::i18n::starts_with_key`].
pub const FACE_NOTE_KEY: &str = "cutting.prefix.face";

/// Taschenfräsen, wall finishing pass: radial depth of cut as a share of the
/// cutter diameter. Harvey Performance, „How to Avoid Common Part Finish
/// Problems“: „For finishing operations, the RDOC should be between 2 and 5
/// percent of the tool's Cutter Diameter.“ Default: the upper end (less
/// rubbing); the range is the warning limit.
pub const POCKET_WALL_AE_SHARE: f64 = 0.05;
pub const POCKET_WALL_AE_SHARE_MIN: f64 = 0.02;
/// Taschenfräsen, wall allowance [mm] for the finishing passes: Sandvik
/// Coromant, Shoulder milling (thin walls): „leave an allowance on both sides
/// for subsequent finishing of 0.2 – 1.0 mm“ — warning limits.
pub const POCKET_WALL_ALLOWANCE_MM: (f64, f64) = (0.2, 1.0);
/// Taschenfräsen, floor finishing stepdown [mm]: Sandvik gives no pocket
/// floor value; its face milling finishing ap (0.5 – 1.0 mm,
/// [`FACE_FINISH_AP_MM`]) is the nearest statement.
pub const POCKET_FLOOR_AP_MM: f64 = FACE_FINISH_AP_MM;

/// Taschenfräsen defaults for tool Ø `d`: one wall pass of ae = 5 % Dc and
/// one floor pass of 0.5 mm (sources at the constants).
pub fn pocket_finish_defaults(d: f64) -> crate::cam::operations::FinishPasses {
    crate::cam::operations::FinishPasses {
        floor_passes: 1,
        floor_step: POCKET_FLOOR_AP_MM,
        wall_passes: 1,
        wall_step: ((d * POCKET_WALL_AE_SHARE * 100.0).round() / 100.0).max(0.01),
    }
}

/// „Wand schlichten“ with a tool of Ø `finish_d` after a roughing tool of
/// Ø `rough_d` that left `wall_left` on the walls: passes of `step` that
/// cover the allowance and what the large tool leaves in a right-angled
/// corner, (R − r)(√2 − 1) on its bisector (geometry of two circles in the
/// corner).
pub fn pocket_wall_finish_passes(wall_left: f64, rough_d: f64, finish_d: f64, step: f64) -> u32 {
    let corner = (rough_d - finish_d).max(0.0) * 0.5 * (std::f64::consts::SQRT_2 - 1.0);
    (((wall_left + corner) / step.max(0.01)) - 1e-9).ceil().max(1.0) as u32
}

/// „Wand schlichten“ `fin` (tool Ø `finish_d`) after the roughing of the same
/// pocket `rough` (tool Ø `rough_d`): as many wall passes as the allowance and
/// the corners need ([`pocket_wall_finish_passes`]), its note with them.
/// `corners_done`: the corners are reworked before it, only the allowance
/// counts. Returns the number of passes; `None`: not such a pair.
pub fn match_wall_finish(fin: &mut CamOperation, finish_d: f64, rough: &CamOperation, rough_d: f64, corners_done: bool) -> Option<u32> {
    use crate::cam::operations::RoughFinish;
    let pocket = |o: &CamOperation, rf| o.kind == OperationKind::PocketMilling && !o.corners && o.rough_finish == rf;
    if !pocket(fin, RoughFinish::Finish) || !pocket(rough, RoughFinish::Rough) || fin.feature_id != rough.feature_id {
        return None;
    }
    let (left, step) = (rough.finish.wall_total(), fin.finish.wall_step);
    let n = pocket_wall_finish_passes(left, if corners_done { finish_d } else { rough_d }, finish_d, step);
    fin.finish.wall_passes = n;
    fin.strategy_notes.retain(|n| ![WALL_NOTE, WALL_AFTER_CORNERS_NOTE].iter().any(|k| crate::i18n::starts_with_key(n, k)));
    let (finish, rough, step, left) = (format!("{finish_d:.1}"), format!("{rough_d:.1}"), format!("{step:.2}"), format!("{left:.2}"));
    fin.strategy_notes.push(if corners_done {
        t!("planning.wall_finish_corners_done", finish = finish, n = n, step = step, left = left)
    } else {
        let corner = (rough_d - finish_d).max(0.0) * 0.5 * (std::f64::consts::SQRT_2 - 1.0);
        t!("planning.wall_finish_note", finish = finish, rough = rough, n = n, step = step, left = left, corner = format!("{corner:.2}"))
    });
    Some(n)
}

const WALL_NOTE: &str = "planning.wall_finish_note";
const WALL_AFTER_CORNERS_NOTE: &str = "planning.wall_finish_corners_done";

/// „Wand schlichten“ whose passes count on corners reworked before it.
pub fn wall_finish_after_corners(op: &CamOperation) -> bool {
    op.kind == OperationKind::PocketMilling && !op.corners && op.strategy_notes.iter().any(|n| crate::i18n::starts_with_key(n, WALL_AFTER_CORNERS_NOTE))
}

/// Wall allowance of a roughing before „Wand schlichten“ with Ø `d`, as steps
/// of its one pass (5 % Dc): one, more only where a slim cutter would take
/// less than the roughing may leave.
pub fn allowance_for_wall_pass(d: f64) -> (u32, f64) {
    let step = pocket_finish_defaults(d).wall_step;
    (((POCKET_WALL_ALLOWANCE_MM.0 / step) - 1e-9).ceil().max(1.0) as u32, step)
}

/// Warnings for a pocket's wall finishing (ae share of Dc, allowance range).
pub fn pocket_finish_warnings(f: &crate::cam::operations::FinishPasses, d: f64) -> Vec<String> {
    let mut out = Vec::new();
    if f.wall_passes > 0 && d > 1e-6 {
        let share = f.wall_step / d;
        if share < POCKET_WALL_AE_SHARE_MIN - 1e-9 || share > POCKET_WALL_AE_SHARE + 1e-9 {
            out.push(t!(
                "cutting.wall_finish_ae",
                ae = format!("{:.2}", f.wall_step),
                share = format!("{:.1}", share * 100.0)
            ));
        }
        let (lo, hi) = POCKET_WALL_ALLOWANCE_MM;
        let total = f.wall_total();
        if total < lo - 1e-9 || total > hi + 1e-9 {
            out.push(t!("cutting.wall_allowance", total = format!("{total:.2}")));
        }
    }
    out
}

/// Radial width of a Planfräsen pass for its pattern [mm]: spiral / zig-zag
/// Dc / 1.35 (see [`FACE_DC_PER_AE`]), trochoidal the HEM share of Dc.
pub fn face_ae(pattern: crate::cam::operations::FacePattern, d: f64, class: MachineClass) -> f64 {
    let ae = match pattern {
        crate::cam::operations::FacePattern::Trochoidal => hem_ae_share(class) * d,
        _ => d / FACE_DC_PER_AE,
    };
    (ae * 100.0).round() / 100.0
}

/// Maximum chip thickness (Sandvik „Milling formulas“): side milling with
/// ae < Dc/2 hex = fz·2·√(ae/Dc − (ae/Dc)²), otherwise hex = fz. The entering
/// angle κr is taken as 90° (the tool table has none).
pub fn hex_of(fz: f64, d: f64, ae: f64) -> f64 {
    let r = (ae / d.max(1e-9)).clamp(0.0, 1.0);
    if r < 0.5 { fz * 2.0 * (r - r * r).sqrt() } else { fz }
}

/// One value of a Planfräsen entered in the operation window; the others
/// follow from it (Sandvik formulas). `Pattern` / `Tool`: the pattern or
/// the tool changed — ae (and with the tool everything) anew.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FaceInput {
    Vc(f64),
    Rpm(f64),
    Fz(f64),
    Hex(f64),
    Vf(f64),
    Ae(f64),
    Ap(f64),
    Pattern,
    Tool,
}

fn face_ap_max_d(ae: f64, d: f64) -> f64 {
    if ae <= HEM_AE_MAX * d + 1e-9 { HEM_AP_MAX_D } else { SLOT_AP_MAX_D }
}

fn set_face_note(op: &mut CamOperation, text: String) {
    op.strategy_notes.retain(|n| !crate::i18n::starts_with_key(n, FACE_NOTE_KEY));
    op.strategy_notes.push(t!("cutting.prefixed", prefix = crate::i18n::tr(FACE_NOTE_KEY), text = text));
}

/// Planfräsen values from the tool table by formula: n from the table, its
/// feed per tooth taken as the maximum chip thickness hex; ae for the
/// pattern; fz for that hex at ae (chip thinning below Dc/2); vf = n·zc·fz;
/// ap from the spindle power at these values (capped by flute length and
/// 1 × / 2 × Dc, machine stiffness). Without spindle power or kc the table
/// stepdown stays (noted).
pub fn apply_face_cut(op: &mut CamOperation, tool: &CuttingToolSpec, machine: &MachineProfile, material: Material) {
    let (d, z) = (tool.diameter, teeth(tool));
    if op.kind != OperationKind::FaceMilling
        || tool.kind.is_axial()
        || d <= 1e-6
        || tool.default_rpm <= 1e-6
        || tool.default_feed <= 1e-6
    {
        return;
    }
    let n = machine.clamp_rpm(tool.default_rpm).round();
    let hex = tool.default_feed / (tool.default_rpm * z);
    let ae = face_ae(op.face_pattern, d, machine.class());
    let fz = chip_thinning_fz(hex, d, ae);
    let feed = (fz * n * z * 10.0).round() / 10.0;
    let fz = feed / (n * z);
    let table_ap = tool.stepdown.filter(|v| *v > 0.0).unwrap_or(op.stepdown);
    let (ap, note) = power_stepdown(ae, feed, fz, tool, machine, material, table_ap, face_ap_max_d(ae, d));
    op.spindle_rpm = n;
    op.feed_rate = feed;
    op.stepover = ae;
    op.stepdown = ap;
    let why = match op.face_pattern {
        crate::cam::operations::FacePattern::Trochoidal => t!("cutting.face_why.hem"),
        _ => t!("cutting.face_why.derived"),
    };
    set_face_note(op, t!(
        "cutting.face_note",
        ae = format!("{ae:.2}"),
        why = why,
        hex = format!("{:.4}", hex_of(fz, d, ae)),
        fz = format!("{fz:.4}"),
        ap = format!("{ap:.2}"),
        note = note
    ));
}

/// Planfräsen: write the entered value and recalculate all others (Sandvik
/// formulas). Kept as the anchor: the maximum chip thickness hex (ae, the
/// pattern) or the feed per tooth (vc, n); ap follows from the spindle power
/// unless it was entered — then a feed that would exceed the spindle power
/// is lowered (noted, never silently). Returns a note for the status line.
pub fn face_cut_input(
    op: &mut CamOperation,
    tool: &CuttingToolSpec,
    machine: &MachineProfile,
    material: Material,
    input: FaceInput,
) -> Option<String> {
    let (d, z) = (tool.diameter, teeth(tool));
    if op.kind != OperationKind::FaceMilling || tool.kind.is_axial() || d <= 1e-6 {
        return None;
    }
    if input == FaceInput::Tool {
        apply_face_cut(op, tool, machine, material);
        return None;
    }
    let n0 = op.spindle_rpm.max(1.0);
    let fz0 = op.feed_rate.max(0.0) / (n0 * z);
    let ae0 = if op.stepover > 1e-6 { op.stepover.min(d) } else { face_ae(op.face_pattern, d, machine.class()) };
    let hex0 = hex_of(fz0, d, ae0);
    let (mut n, mut fz, mut ae) = (n0, fz0, ae0);
    let mut ap_entered = None;
    let mut note = None;
    let mut clamp_n = |wanted: f64| {
        let n = machine.clamp_rpm(wanted).round();
        if (n - wanted).abs() > 1.0 {
            note = Some(t!("cutting.rpm_limited_machine", wanted = format!("{wanted:.0}"), n = format!("{n:.0}")));
        }
        n
    };
    match input {
        FaceInput::Vc(vc) => n = clamp_n(vc * 1000.0 / (std::f64::consts::PI * d)),
        FaceInput::Rpm(w) => n = clamp_n(w),
        FaceInput::Fz(f) => fz = f.max(1e-6),
        FaceInput::Hex(h) => fz = chip_thinning_fz(h.max(1e-6), d, ae),
        FaceInput::Vf(vf) => fz = vf.max(1e-6) / (n * z),
        FaceInput::Ae(a) => {
            ae = a.clamp(0.01, d);
            fz = chip_thinning_fz(hex0, d, ae);
        }
        FaceInput::Ap(a) => ap_entered = Some(a.max(0.01)),
        FaceInput::Pattern => {
            ae = face_ae(op.face_pattern, d, machine.class());
            fz = chip_thinning_fz(hex0, d, ae);
        }
        FaceInput::Tool => unreachable!(),
    }
    let mut feed = (fz * n * z * 10.0).round() / 10.0;
    let ap = match ap_entered {
        Some(ap) => {
            // Entered ap: the feed is lowered where the spindle power would
            // not suffice (Pc linear in vf at the same hm; kc rises as the
            // chip gets thinner — repeated until it holds).
            if let (Some(p), Some(k)) = (machine.power_at_cutter(), Kienzle::of(material, tool.tool_material)) {
                for _ in 0..50 {
                    let pc = net_power_kw(ap, ae, feed, feed / (n * z), d, &k);
                    if pc <= p * 1.001 {
                        break;
                    }
                    feed = (feed * p / pc * 10.0).floor() / 10.0;
                }
                if feed < (fz * n * z * 10.0).round() / 10.0 - 0.05 {
                    note = Some(t!(
                        "cutting.feed_lowered",
                        feed = format!("{feed:.0}"),
                        ap = format!("{ap:.2}"),
                        p = format!("{p:.2}")
                    ));
                }
            }
            ap
        }
        None => power_stepdown(ae, feed, feed / (n * z), tool, machine, material, op.stepdown, face_ap_max_d(ae, d)).0,
    };
    op.spindle_rpm = n;
    op.feed_rate = feed;
    op.stepover = (ae * 1000.0).round() / 1000.0;
    op.stepdown = ap;
    let fz = feed / (n * z);
    set_face_note(op, t!(
        "cutting.face_values",
        ae = format!("{:.2}", op.stepover),
        hex = format!("{:.4}", hex_of(fz, d, op.stepover)),
        fz = format!("{fz:.4}"),
        ap = format!("{ap:.2}")
    ));
    note
}

/// Note prefix of the Fasen cutting values: language key, match with
/// [`crate::i18n::starts_with_key`].
pub const CHAMFER_NOTE_KEY: &str = "cutting.prefix.chamfer";

/// Fasen: the cutting speed of the tool table (given for its nominal Ø D)
/// is held at the effective diameter D_cap of the chamfer (Sandvik
/// Coromant: „the surface speed at the effective diameter (Dcap)“ — for
/// cutters with an entering angle below 90°): n = vc · 1000 / (π · D_cap),
/// clamped to the machine; fz from the table, vf = n · zc · fz. Stepdown
/// (axial engagement per level): the chamfer height h — the chamfer in one
/// cut (the table stepdown is a slotting value of the full Ø). A chamfer the
/// tool cannot cut leaves the values and says why.
pub fn apply_chamfer_cut(op: &mut CamOperation, tool: &CuttingToolSpec, machine: &MachineProfile) {
    if op.kind != OperationKind::Chamfering || tool.default_rpm <= 1e-6 || tool.default_feed <= 1e-6 {
        return;
    }
    op.strategy_notes.retain(|n| !crate::i18n::starts_with_key(n, CHAMFER_NOTE_KEY));
    let cut = match crate::cam::chamfer::chamfer_cut(tool, &op.chamfer, None) {
        Ok(c) => c,
        Err(e) => {
            op.strategy_notes.push(t!("cutting.prefixed", prefix = crate::i18n::tr(CHAMFER_NOTE_KEY), text = e));
            return;
        }
    };
    let z = teeth(tool);
    let vc = std::f64::consts::PI * tool.diameter * tool.default_rpm / 1000.0;
    let n = machine.clamp_rpm(vc * 1000.0 / (std::f64::consts::PI * cut.dcap.max(0.01))).round();
    let fz = tool.default_feed / (tool.default_rpm * z);
    op.spindle_rpm = n;
    op.feed_rate = (fz * n * z * 10.0).round() / 10.0;
    op.stepdown = ((cut.height * 100.0) - 1e-6).ceil() / 100.0;
    op.stepover = 0.0;
    // Max. chip thickness with the entering angle (Sandvik Coromant, „Milling
    // formulas and definitions“): h_ex = fz · sin κr; κr = 90° − half tip
    // angle (edge parallel to the axis: 90°). Shown only — the feed stays
    // (accepted 2026-12-05); the radial thinning of a narrow chamfer is not
    // included.
    let hex = chamfer_hex(tool, fz)
        .map(|(h, kr)| t!("cutting.chamfer_hex", h = format!("{h:.4}"), kr = format!("{kr:.0}")))
        .unwrap_or_default();
    op.strategy_notes.push(t!(
        "cutting.chamfer_note",
        prefix = crate::i18n::tr(CHAMFER_NOTE_KEY),
        vc = format!("{vc:.0}"),
        dcap = format!("{:.2}", cut.dcap),
        n = format!("{n:.0}"),
        fz = format!("{fz:.4}"),
        hex = hex,
        depth = format!("{:.2}", cut.depth),
        height = format!("{:.2}", cut.height),
        tip = format!("{:.2}", cut.tip_offset),
        offset = format!("{:.2}", cut.offset)
    ));
}

/// Fasen: (h_ex [mm], κr [°]) of a pointed cutter for the feed per tooth
/// `fz` — h_ex = fz · sin κr, κr = 90° − half tip angle (Sandvik). `None`
/// without a tip angle.
pub fn chamfer_hex(tool: &CuttingToolSpec, fz: f64) -> Option<(f64, f64)> {
    let tip = tool.tip_angle_deg.filter(|a| *a > 0.0 && *a < 180.0)?;
    let kr = 90.0 - 0.5 * tip;
    Some((fz * kr.to_radians().sin(), kr))
}

/// Fasen: cutting speed at the effective diameter D_cap [m/min].
pub fn chamfer_vc_at_dcap(op: &CamOperation, tool: &CuttingToolSpec) -> Option<(f64, f64)> {
    let cut = crate::cam::chamfer::chamfer_cut(tool, &op.chamfer, None).ok()?;
    Some((std::f64::consts::PI * cut.dcap * op.spindle_rpm / 1000.0, cut.dcap))
}

/// Fasen: an entered value. vc is the speed at D_cap (→ n); the others as
/// [`apply_cut_input`] (fz kept on n, vf ↔ fz).
pub fn chamfer_cut_input(
    op: &mut CamOperation,
    tool: &CuttingToolSpec,
    machine: &MachineProfile,
    input: CutInput,
) -> Option<String> {
    match input {
        CutInput::Vc(vc) => {
            let (_, dcap) = chamfer_vc_at_dcap(op, tool)?;
            apply_cut_input(op, tool, machine, CutInput::Rpm(vc * 1000.0 / (std::f64::consts::PI * dcap.max(0.01))))
        }
        other => apply_cut_input(op, tool, machine, other),
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CutInput {
    /// Cutting speed [m/min] → n, vf (feed per tooth kept).
    Vc(f64),
    /// Spindle speed [1/min] → vc, vf (feed per tooth kept).
    Rpm(f64),
    /// Feed per tooth (drill: per revolution) [mm] → vf.
    Fz(f64),
    /// Feed [mm/min] → feed per tooth.
    Vf(f64),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CutData {
    pub vc: f64,
    pub fz: f64,
    /// Material removal rate [cm³/min] at the [`formula_ae`]; `None` for drills.
    pub q: Option<f64>,
    /// Maximum chip thickness [mm]; `None` for drills.
    pub hex: Option<f64>,
}

/// Cutting edges that share the feed (a drill is given per revolution).
fn teeth(tool: &CuttingToolSpec) -> f64 {
    if tool.kind.is_axial() { 1.0 } else { tool.flutes.max(1) as f64 }
}

pub fn cut_data(op: &CamOperation, tool: &CuttingToolSpec) -> Option<CutData> {
    let (d, n) = (tool.diameter, op.spindle_rpm);
    if d <= 1e-6 || n <= 1e-6 {
        return None;
    }
    let fz = op.feed_rate / (n * teeth(tool));
    // A thread's chip follows the groove, not stepover/stepdown:
    // [`thread_cut_load`].
    let mill = !tool.kind.is_axial() && op.kind != OperationKind::ThreadMilling;
    let ae = formula_ae(op, d).map_or(op.stepover.min(d), |(ae, _)| ae);
    let r = (ae / d).clamp(0.0, 1.0);
    Some(CutData {
        vc: std::f64::consts::PI * d * n / 1000.0,
        fz,
        q: mill.then(|| op.stepdown * ae * op.feed_rate / 1000.0),
        hex: mill.then(|| if r < 0.5 { fz * 2.0 * (r - r * r).sqrt() } else { fz }),
    })
}

/// Write one value and recalculate the dependent ones. The spindle speed stays
/// inside the machine's range; stepdown and stepover are never changed.
/// Returns a note when the speed was limited.
pub fn apply_cut_input(
    op: &mut CamOperation,
    tool: &CuttingToolSpec,
    machine: &MachineProfile,
    input: CutInput,
) -> Option<String> {
    let before = cut_data(op, tool)?;
    let set_rpm = |op: &mut CamOperation, wanted: f64| {
        let n = machine.clamp_rpm(wanted).round();
        op.spindle_rpm = n;
        op.feed_rate = (before.fz * n * teeth(tool) * 10.0).round() / 10.0;
        ((n - wanted).abs() > 1.0)
            .then(|| t!("cutting.rpm_limited_setup", wanted = format!("{wanted:.0}"), n = format!("{n:.0}")))
    };
    match input {
        CutInput::Vc(vc) => set_rpm(op, vc * 1000.0 / (std::f64::consts::PI * tool.diameter)),
        CutInput::Rpm(n) => set_rpm(op, n),
        CutInput::Fz(fz) => {
            op.feed_rate = (fz * op.spindle_rpm * teeth(tool) * 10.0).round() / 10.0;
            None
        }
        CutInput::Vf(vf) => {
            op.feed_rate = vf;
            None
        }
    }
}

/// Drilling net power [kW] (Sandvik Coromant, „Drilling formulas“):
/// Pc = fn·vc·Dc·kc / 240 000, kc = kc1·(fn/2·sin κr)^−mc, κr = half the
/// point angle.
pub fn drill_power_kw(fn_: f64, vc: f64, d: f64, tip_angle_deg: f64, k: &Kienzle) -> f64 {
    let kr = (0.5 * tip_angle_deg).to_radians();
    let hm = (0.5 * fn_ * kr.sin()).max(1e-4);
    fn_ * vc * d * k.kc(hm) / 240_000.0
}

/// Net power of an operation at its values [kW]: milling at its
/// [`formula_ae`], drilling by the drilling formula. `None` without kc or
/// for 3D finishing.
pub fn net_power_of(op: &CamOperation, tool: &CuttingToolSpec, material: Material) -> Option<f64> {
    // Reiben: the thin allowance ring needs little power; the drilling
    // formula (full Ø) does not apply — none shown.
    // Tap: the thread ring, no drilling formula either.
    if matches!(tool.kind, crate::cam::tool::ToolKind::Reamer | crate::cam::tool::ToolKind::Tap) {
        return None;
    }
    let now = cut_data(op, tool)?;
    let k = Kienzle::of(material, tool.tool_material)?;
    let d = tool.diameter;
    if tool.kind.is_axial() {
        return Some(drill_power_kw(now.fz, now.vc, d, tool.tip_angle_deg.unwrap_or(118.0), &k));
    }
    let (ae, _) = formula_ae(op, d)?;
    Some(net_power_kw(op.stepdown, ae, op.feed_rate, now.fz, d, &k))
}

/// Forces and moments of an operation at its values (Kienzle).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CutLoad {
    /// Specific cutting force at the average chip thickness [N/mm²].
    pub kc: f64,
    /// Net power at the cutter [kW].
    pub pc: f64,
    /// Power the spindle must deliver, Pc / η [kW].
    pub p_spindle: f64,
    /// Torque at the cutter [Nm].
    pub torque: f64,
    /// Cutting force of one tooth at the maximum chip thickness [N]
    /// (milling: b = ap, h = hex; drilling: one lip, b = Dc/2 / sin κr).
    pub fc_tooth: f64,
}

pub fn cut_load(op: &CamOperation, tool: &CuttingToolSpec, machine: &MachineProfile, material: Material) -> Option<CutLoad> {
    let now = cut_data(op, tool)?;
    let k = Kienzle::of(material, tool.tool_material)?;
    let pc = net_power_of(op, tool, material)?;
    let d = tool.diameter;
    let (kc, fc_tooth) = if tool.kind.is_axial() {
        let kr = (0.5 * tool.tip_angle_deg.unwrap_or(118.0)).to_radians();
        let h = 0.5 * now.fz * kr.sin();
        (k.kc(h), k.force_n(0.5 * d / kr.sin().max(1e-6), h))
    } else {
        let (ae, _) = formula_ae(op, d)?;
        let hm = average_chip_thickness(now.fz, d, ae);
        (k.kc(hm), k.force_n(op.stepdown, now.hex.unwrap_or(now.fz)))
    };
    Some(CutLoad { kc, pc, p_spindle: pc / machine.eta(), torque: torque_nm(pc, op.spindle_rpm), fc_tooth })
}

/// Spindle power and torque above the machine's.
pub fn load_warnings(l: &CutLoad, machine: &MachineProfile) -> Vec<String> {
    let mut out = Vec::new();
    if let Some(p) = machine.spindle_power().filter(|p| l.p_spindle > p * 1.01) {
        out.push(t!(
            "cutting.power_over",
            p_spindle = format!("{:.2}", l.p_spindle),
            pc = format!("{:.2}", l.pc),
            eta = format!("{:.2}", machine.eta()),
            p = format!("{p:.2}")
        ));
    }
    if let Some(m) = machine.spindle_torque().filter(|m| l.torque / machine.eta() > m * 1.01) {
        out.push(t!(
            "cutting.torque_over",
            torque = format!("{:.1}", l.torque / machine.eta()),
            mc = format!("{:.1}", l.torque),
            m = format!("{m:.1}")
        ));
    }
    out
}

/// Area [mm²] the 60° tooth profile of a thread mill has cut after `x` mm
/// of radial depth from the wall (ISO 68-1 basic profile): the tooth enters
/// tip first, so A(x) = w_tip·x + x²·tan 30°, w_tip the width of the groove
/// root: P/8 at D (nut), 7P/8 − 2·h3·tan 30° at d3 (bolt), NPT 2·0.033·P·
/// tan 30°. At the full depth from the core hole at D1 this is the ISO area
/// 7/16·P·H1. A taper thread: at the top of the cone (its deepest pass).
fn tooth_area(t: &crate::cam::thread::ResolvedThread, x: f64) -> f64 {
    let (pitch, depth) = (t.pitch, t.depth);
    let t30 = (30.0f64).to_radians().tan();
    let w_tip = if t.series == crate::cam::thread::ThreadSeries::Npt {
        // NPT: root truncated 0.033·P (ASME B1.20.1): flat 2·0.033·P·tan 30°.
        2.0 * 0.033 * pitch * t30
    } else if t.internal {
        pitch / 8.0
    } else {
        (7.0 * pitch / 8.0 - 2.0 * depth * t30).max(0.0)
    };
    let x = x.max(0.0);
    w_tip * x + x * x * t30
}

/// Load of a thread milling operation (Kienzle) at its largest radial pass.
/// Sandvik's milling power Pc = ae·ap·vf·kc / 60·10⁶ with the chip
/// cross-section ae·ap replaced by the area the tooth profile adds in the
/// pass ([`tooth_area`]), times the rows of a
/// multi-form cutter in the thread; vf is the feed at the cutting edge
/// (EMUGE), kc at the average chip thickness of a straight cut with
/// ae = the pass depth (an internal thread's arc of engagement is a little
/// longer: hm a little smaller, kc a little higher).
pub fn thread_cut_load(
    op: &CamOperation,
    tool: &CuttingToolSpec,
    machine: &MachineProfile,
    material: Material,
    t: &crate::cam::thread::ResolvedThread,
    site: &crate::cam::thread::ThreadSite,
) -> Option<CutLoad> {
    let now = cut_data(op, tool)?;
    let k = Kienzle::of(material, tool.tool_material)?;
    let (d, rt) = (tool.diameter, 0.5 * tool.diameter);
    // Radial depth of each pass's edge from the wall (core hole or boss).
    let depth_of = |centre_r: f64| if t.internal { centre_r + rt - site.wall_r } else { site.wall_r - (centre_r - rt) };
    let (mut area, mut ae, mut x_prev) = (0.0f64, 0.0f64, 0.0f64);
    for r in crate::cam::thread::pass_radii(t, site, rt) {
        let x = depth_of(r).max(x_prev);
        let pass = tooth_area(t, x) - tooth_area(t, x_prev);
        if pass > area {
            (area, ae) = (pass, x - x_prev);
        }
        x_prev = x;
    }
    if area <= 1e-12 || ae <= 1e-9 {
        return None;
    }
    let rows = if tool.thread_rows > 1 { (tool.thread_rows as f64).min((t.length / t.pitch).ceil().max(1.0)) } else { 1.0 };
    let hm = average_chip_thickness(now.fz, d, ae).max(1e-4);
    let pc = area * rows * op.feed_rate * k.kc(hm) / 60.0e6;
    let r = (ae / d).clamp(0.0, 1.0);
    let hex = if r < 0.5 { now.fz * 2.0 * (r - r * r).sqrt() } else { now.fz };
    // One tooth: mean chip width area / ae of one row at hex.
    let fc_tooth = k.force_n(area / ae, hex);
    Some(CutLoad { kc: k.kc(hm), pc, p_spindle: pc / machine.eta(), torque: torque_nm(pc, op.spindle_rpm), fc_tooth })
}

/// Values above those of the tool table, and geometric limits.
pub fn cut_warnings(
    op: &CamOperation,
    tool: &CuttingToolSpec,
    machine: &MachineProfile,
    material: Material,
) -> Vec<String> {
    let mut out = Vec::new();
    let Some(now) = cut_data(op, tool) else {
        return out;
    };
    if op.kind == OperationKind::AdaptiveClearing && !tool.kind.is_axial() && tool.diameter > 1e-6 {
        let d = tool.diameter;
        let share = op.stepover / d;
        if !(HEM_AE_MIN - 1e-9..=HEM_AE_MAX + 1e-9).contains(&share) {
            out.push(t!("cutting.adaptive_stepover", share = format!("{:.0}", share * 100.0)));
        }
        if op.stepdown > HEM_AP_MAX_D * d + 1e-9 {
            out.push(t!("cutting.adaptive_stepdown", ap = format!("{:.2}", op.stepdown)));
        }
    }
    if op.kind == OperationKind::FaceMilling && !tool.kind.is_axial() && tool.diameter > 1e-6 {
        let d = tool.diameter;
        if op.face_pattern != crate::cam::operations::FacePattern::Trochoidal
            && op.stepover > 1e-6
            && !(d / 1.5 - 1e-6..=d / 1.2 + 1e-6).contains(&op.stepover)
        {
            out.push(t!(
                "cutting.face_stepover",
                ae = format!("{:.2}", op.stepover),
                lo = format!("{:.2}", d / 1.5),
                hi = format!("{:.2}", d / 1.2)
            ));
        }
        if tool.default_rpm > 1e-6 && tool.default_feed > 1e-6 {
            let hex_table = tool.default_feed / (tool.default_rpm * teeth(tool));
            if let Some(hex) = now.hex.filter(|h| *h > hex_table * 1.01) {
                out.push(t!("cutting.hex_over", hex = format!("{hex:.4}"), table = format!("{hex_table:.4}")));
            }
        }
        let fin = op.finish;
        if fin.floor_passes > 0 && fin.floor_step > op.stepdown + 1e-9 {
            out.push(t!(
                "cutting.finish_step_over",
                step = format!("{:.2}", fin.floor_step),
                ap = format!("{:.2}", op.stepdown)
            ));
        }
    }
    if let Some(l) = cut_load(op, tool, machine, material) {
        out.extend(load_warnings(&l, machine));
    } else if op.kind == OperationKind::ThreadMilling
        || matches!(tool.kind, crate::cam::tool::ToolKind::Reamer | crate::cam::tool::ToolKind::Tap)
    {
        // Thread: its load needs the feature (core hole), [`thread_cut_load`];
        // reamer: no load model (thin allowance ring).
    } else if material.kc1_mc().is_none() && material.iso() != crate::cam::work_material::IsoGroup::O {
        // Wood, plastics and composites have no Kienzle values in the sources
        // (their stepdown comes from the tool table); a metal without them is
        // a gap in the catalog.
        out.push(t!("cutting.no_kienzle").to_string());
    }
    if (machine.clamp_rpm(op.spindle_rpm) - op.spindle_rpm).abs() > 1.0 {
        out.push(t!(
            "cutting.rpm_outside",
            n = format!("{:.0}", op.spindle_rpm),
            min = format!("{:.0}", machine.spindle_rpm_min),
            max = format!("{:.0}", machine.spindle_rpm_max)
        ));
    }
    let table = {
        let mut t = op.clone();
        t.spindle_rpm = tool.default_rpm;
        t.feed_rate = tool.default_feed;
        cut_data(&t, tool)
    };
    if let Some(t) = table {
        // 1 % for the rounding of n and vf.
        if now.vc > t.vc * 1.01 {
            out.push(t!("cutting.vc_over", vc = format!("{:.0}", now.vc), table = format!("{:.0}", t.vc)));
        }
        if now.fz > t.fz * 1.01 {
            let name = if tool.kind.is_axial() { "fn" } else { "fz" };
            out.push(t!("cutting.fz_over", name = name, fz = format!("{:.4}", now.fz), table = format!("{:.4}", t.fz)));
        }
    }
    if !tool.kind.is_axial() {
        if tool.flute_length > 1e-6 && op.stepdown > tool.flute_length + 1e-9 {
            out.push(t!(
                "cutting.stepdown_over_flute",
                ap = format!("{:.2}", op.stepdown),
                flute = format!("{:.2}", tool.flute_length)
            ));
        }
        if op.stepover > tool.diameter + 1e-9 {
            out.push(t!(
                "cutting.stepover_over_d",
                ae = format!("{:.2}", op.stepover),
                d = format!("{:.2}", tool.diameter)
            ));
        }
    }
    if op.kind == OperationKind::ThreeDFinishing {
        if let Some((ridge, best)) = crate::cam::toolpath_gen::cone_ridge(tool, op.stepover) {
            out.push(t!(
                "toolpath_gen.relief_cone_ridge",
                so = format!("{:.2}", op.stepover),
                ridge = format!("{ridge:.2}"),
                best = format!("{best:.2}")
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::operations::OperationKind;
    use crate::cam::tool::ToolKind;
    use crate::scene::object_id::{FeatureId, OperationId, ToolId};

    fn setup() -> (CamOperation, CuttingToolSpec, MachineProfile) {
        let mut lib = crate::cam::tool_library::ToolLibrary::default();
        lib.machine.spindle_rpm_max = 24_000.0;
        let mut t: CuttingToolSpec = serde_json::from_value(serde_json::json!({
            "id": ToolId(1), "name": "T", "diameter": 12.0, "flute_length": 36.0,
            "overall_length": 80.0
        }))
        .unwrap();
        t.kind = ToolKind::EndMill;
        t.flutes = 3;
        t.default_rpm = 20_000.0;
        t.default_feed = 6_000.0;
        let mut op =
            crate::cam::operations::defaults_for_kind(OperationId(1), FeatureId(1), OperationKind::AdaptiveClearing);
        (op.spindle_rpm, op.feed_rate) = (20_000.0, 6_000.0);
        (op.stepdown, op.stepover) = (0.6, 3.0);
        (op, t, lib.machine)
    }

    #[test]
    fn cut_inputs_recalculate_the_others() {
        let (mut op, t, m) = setup();
        let d = cut_data(&op, &t).unwrap();
        assert!((d.vc - 753.982).abs() < 0.01 && (d.fz - 0.1).abs() < 1e-9);
        assert!((d.q.unwrap() - 10.8).abs() < 1e-9);
        // ae/Dc = 0.25 → 0.1·2·√0.1875
        assert!((d.hex.unwrap() - 0.0866).abs() < 1e-4);
        // n → vf with fz kept.
        assert!(apply_cut_input(&mut op, &t, &m, CutInput::Rpm(10_000.0)).is_none());
        assert_eq!((op.spindle_rpm, op.feed_rate), (10_000.0, 3_000.0));
        // vc → n, vf.
        apply_cut_input(&mut op, &t, &m, CutInput::Vc(200.0));
        assert_eq!((op.spindle_rpm, op.feed_rate), (5_305.0, 1_591.5));
        // fz → vf; vf → fz; n stays.
        apply_cut_input(&mut op, &t, &m, CutInput::Fz(0.05));
        assert!((op.feed_rate - 795.8).abs() < 0.06);
        apply_cut_input(&mut op, &t, &m, CutInput::Vf(1_591.5));
        assert!((cut_data(&op, &t).unwrap().fz - 0.1).abs() < 1e-6);
        assert_eq!(op.spindle_rpm, 5_305.0);
        assert_eq!((op.stepdown, op.stepover), (0.6, 3.0), "never changed");
        // Limited by the machine, with a note; fz kept.
        let n = apply_cut_input(&mut op, &t, &m, CutInput::Rpm(60_000.0));
        assert!(n.unwrap().contains("24000"));
        assert_eq!((op.spindle_rpm, op.feed_rate), (24_000.0, 7_200.0));
    }

    #[test]
    fn adaptive_hem_values_follow_the_sources() {
        let (op, mut t, mut m) = setup();
        let _ = op;
        // Sandvik: hm ≈ fz·√(ae/Dc) for ae/Dc ≤ 0.1.
        let hm = average_chip_thickness(0.1, 12.0, 1.2);
        assert!((hm / (0.1 * 0.1_f64.sqrt()) - 1.0).abs() < 0.02, "hm {hm}");
        // Chip thinning (HEM Guidebook p. 20): 12.7 % step over → 1.5 × fz.
        assert!((chip_thinning_fz(0.1, 12.0, 0.127 * 12.0) / 0.1 - 1.5).abs() < 0.01);
        // Hobby, 0.8 kW, 50 % stiffness: ae 10 % Dc, fz raised, ap half of
        // the stepdown 0.8 kW allows (same as from 0.4 kW, Pc is linear in ap).
        t.default_rpm = 20_000.0;
        t.default_feed = 6_000.0;
        m.spindle_power_kw = 0.8;
        m.stiffness_pct = 50.0;
        let c = adaptive_cut(&t, &m, Material::Aluminum, 0.6).unwrap();
        assert_eq!(c.ae, 1.2);
        assert!((c.feed - 10_000.0).abs() < 1.0, "{}", c.feed);
        let fz = c.feed / (20_000.0 * 3.0);
        let al = Kienzle { kc11: 650.0, mc: 0.25, k_tool: 1.0 };
        // 0.8 kW × η 0.8 at the cutter, × 50 % stiffness.
        let p = |ap: f64| net_power_kw(ap, 1.2, c.feed, fz, 12.0, &al);
        assert!(p(c.ap) <= 0.32 + 1e-9 && p(c.ap + 0.05) > 0.32, "ap {} P {}", c.ap, p(c.ap));
        assert!(c.ap > 0.6, "deeper than the table at the same power: {}", c.ap);
        assert!(c.note.contains("× 50 % Steifigkeit (Portal)"), "{}", c.note);
        // 80 %: the share lowers ap only, the feed stays.
        m.stiffness_pct = 80.0;
        let c80 = adaptive_cut(&t, &m, Material::Aluminum, 0.6).unwrap();
        // Missing share (old profiles): 100 %.
        let full: MachineProfile = serde_json::from_value(serde_json::json!({"spindle_power_kw": 0.8})).unwrap();
        assert_eq!(full.stiffness_share(), 1.0);
        let ap_full = 0.64 / net_power_kw(1.0, 1.2, c.feed, fz, 12.0, &al);
        assert_eq!(c80.feed, c.feed);
        assert!((c80.ap - (0.8 * ap_full / 0.05 + 1e-9).floor() * 0.05).abs() < 1e-9, "ap {}", c80.ap);
        // Industry: full power, ae 15 %, ap capped by 2 × Dc and the flute.
        m.stiffness_pct = 100.0;
        m.spindle_power_kw = 50.0;
        let c = adaptive_cut(&t, &m, Material::Aluminum, 0.6).unwrap();
        assert_eq!((c.ae, c.ap), (1.8, 24.0));
        // Unknown power or kc: the table stepdown stays.
        m.spindle_power_kw = 0.0;
        assert_eq!(adaptive_cut(&t, &m, Material::Aluminum, 0.6).unwrap().ap, 0.6);
        m.spindle_power_kw = 2.0;
        assert_eq!(adaptive_cut(&t, &m, Material::Wood, 6.0).unwrap().ap, 6.0);
    }

    /// Planfräsen by formula and every input recalculating the others
    /// (Sandvik: vc = π·Dc·n/1000, vf = n·zc·fz, hex, Pc = ae·ap·vf·kc/60·10⁶).
    #[test]
    fn face_cut_by_formula_and_recalc() {
        let (_, t, mut m) = setup();
        m.stiffness_pct = 100.0;
        m.spindle_power_kw = 3.0;
        let al = Material::Aluminum;
        let k = Kienzle::of(al, t.tool_material).unwrap();
        // 3 kW rated × η 0.8 at the cutter.
        let ap_of = |ae: f64, vf: f64, fz: f64| {
            let ap = (2.4 / net_power_kw(1.0, ae, vf, fz, 12.0, &k)).min(12.0);
            ((ap / 0.05 + 1e-9).floor() * 5.0 / 100.0).max(0.05)
        };
        let mut op = crate::cam::operations::defaults_for_kind(OperationId(1), FeatureId(1), OperationKind::FaceMilling);
        apply_face_cut(&mut op, &t, &m, al);
        // Spiral: ae = Dc / 1.35 ≥ Dc/2 → hex = fz = table fz 0.1.
        assert_eq!(op.stepover, 8.89);
        assert_eq!((op.spindle_rpm, op.feed_rate), (20_000.0, 6_000.0));
        assert!((op.stepdown - ap_of(8.89, 6_000.0, 0.1)).abs() < 1e-9, "ap {}", op.stepdown);
        assert!(op.strategy_notes.iter().any(|n| crate::i18n::starts_with_key(n, FACE_NOTE_KEY)));
        // vc → n; fz kept → vf halves; ap from the power again (deeper).
        let ap0 = op.stepdown;
        face_cut_input(&mut op, &t, &m, al, FaceInput::Vc(std::f64::consts::PI * 12.0 * 10_000.0 / 1000.0));
        assert_eq!((op.spindle_rpm, op.feed_rate), (10_000.0, 3_000.0));
        assert!((op.stepdown - ap_of(8.89, 3_000.0, 0.1)).abs() < 1e-9 && op.stepdown >= ap0);
        // ae below Dc/2: same hex → fz raised by chip thinning.
        face_cut_input(&mut op, &t, &m, al, FaceInput::Ae(3.0));
        let fz = chip_thinning_fz(0.1, 12.0, 3.0);
        assert_eq!(op.stepover, 3.0);
        assert!((op.feed_rate - (fz * 10_000.0 * 3.0 * 10.0).round() / 10.0).abs() < 1e-9);
        let d = cut_data(&op, &t).unwrap();
        assert!((d.hex.unwrap() - 0.1).abs() < 1e-4, "hex {:?}", d.hex);
        assert!(cut_warnings(&op, &t, &m, al).iter().any(|w| w.contains("Dc/1,5")));
        // hex entered → fz, vf.
        face_cut_input(&mut op, &t, &m, al, FaceInput::Hex(0.05));
        assert!((hex_of(op.feed_rate / 30_000.0, 12.0, 3.0) - 0.05).abs() < 1e-4);
        // ap entered beyond the power: vf lowered until Pc ≤ spindle, noted.
        // (at hex 0.05 and ae 3 mm, 12 mm need ≈ 1.6 kW; 30 mm more than 3 kW)
        let note = face_cut_input(&mut op, &t, &m, al, FaceInput::Ap(30.0));
        assert_eq!(op.stepdown, 30.0);
        assert!(note.is_some_and(|n| n.contains("gesenkt")));
        let fz = op.feed_rate / 30_000.0;
        assert!(net_power_kw(30.0, 3.0, op.feed_rate, fz, 12.0, &k) <= 2.4 * 1.001);
        // Pattern trochoidal: ae = 15 % Dc (industry, HEM), the rest follows.
        op.face_pattern = crate::cam::operations::FacePattern::Trochoidal;
        face_cut_input(&mut op, &t, &m, al, FaceInput::Pattern);
        assert_eq!(op.stepover, 1.8);
        // Tool: everything from the table again.
        face_cut_input(&mut op, &t, &m, al, FaceInput::Tool);
        assert_eq!((op.spindle_rpm, op.stepover), (20_000.0, 1.8));
        // Other kinds are not touched.
        let mut pocket = crate::cam::operations::defaults_for_kind(OperationId(2), FeatureId(1), OperationKind::PocketMilling);
        let before = pocket.clone();
        assert!(face_cut_input(&mut pocket, &t, &m, al, FaceInput::Vf(1.0)).is_none());
        assert_eq!(format!("{pocket:?}"), format!("{before:?}"));
    }

    /// Fasen: the table speed held at D_cap (Sandvik). Ø3 90° pointed, n 8000,
    /// vf 6000, z 3; b 0.5 / e 0.5 → D_cap 2.0, n = 8000 · 3 / 2 = 12000, fz
    /// 0.25 kept → vf 9000; stepdown h 0.5. vc entered (at D_cap) → n, vf.
    /// Taschenfräsen defaults: wall ae 5 % Dc (Harvey 2 … 5 %), floor ap 0.5
    /// (Sandvik finishing 0.5 … 1.0); warnings outside the source ranges.
    #[test]
    fn pocket_finishing_defaults_and_limits() {
        let f = pocket_finish_defaults(12.0);
        assert_eq!((f.wall_passes, f.floor_passes), (1, 1));
        assert!((f.wall_step - 0.6).abs() < 1e-12 && (f.floor_step - 0.5).abs() < 1e-12);
        assert!(pocket_finish_warnings(&f, 12.0).is_empty());
        let mut g = f;
        g.wall_step = 0.1; // 0.8 % Dc, allowance 0.1
        let w = pocket_finish_warnings(&g, 12.0);
        assert_eq!(w.len(), 2, "{w:?}");
        // Ø6 after Ø12 with 0.6 left: 0.6 + 3·(√2 − 1) = 1.84 → 7 × 0.3.
        assert_eq!(pocket_wall_finish_passes(0.6, 12.0, 6.0, 0.3), 7);
        // Same tool: just the allowance.
        assert_eq!(pocket_wall_finish_passes(0.6, 6.0, 6.0, 0.3), 2);
    }

    #[test]
    fn chamfer_speed_at_the_effective_diameter() {
        let (_, mut t, m) = setup();
        t.kind = crate::cam::tool::ToolKind::ChamferMill;
        t.diameter = 3.0;
        t.flute_length = 3.0;
        t.tip_angle_deg = Some(90.0);
        t.tip_diameter = 0.0;
        t.default_rpm = 8000.0;
        t.default_feed = 6000.0;
        let mut op = crate::cam::operations::defaults_for_kind(OperationId(1), FeatureId(1), OperationKind::Chamfering);
        apply_formula_cut(&mut op, &t, &m, Material::Aluminum);
        assert_eq!(op.spindle_rpm, 12_000.0);
        assert!((op.feed_rate - 9000.0).abs() < 1e-9, "{}", op.feed_rate);
        assert!((op.stepdown - 0.5).abs() < 1e-9);
        let (vc, dcap) = chamfer_vc_at_dcap(&op, &t).unwrap();
        assert!((dcap - 2.0).abs() < 1e-12 && (vc - std::f64::consts::PI * 2.0 * 12.0).abs() < 1e-9);
        chamfer_cut_input(&mut op, &t, &m, CutInput::Vc(100.0));
        assert_eq!(op.spindle_rpm, (100_000.0 / (std::f64::consts::PI * 2.0)).round());
        assert!((op.feed_rate - (0.25 * op.spindle_rpm * 3.0 * 10.0).round() / 10.0).abs() < 1e-9);
        // A chamfer the tool cannot cut: values stay, the note says why.
        op.chamfer.width = 5.0;
        let n = op.spindle_rpm;
        apply_chamfer_cut(&mut op, &t, &m);
        assert_eq!(op.spindle_rpm, n);
        assert!(op.strategy_notes.iter().any(|x| crate::i18n::starts_with_key(x, CHAMFER_NOTE_KEY) && x.contains("zu groß")));
    }

    /// Fasen (accepted 2026-12-05): h_ex = fz · sin κr, κr = 90° − half tip
    /// angle (Sandvik), shown in the note; the feed is not changed.
    #[test]
    fn chamfer_note_shows_the_chip_thickness() {
        let (_, mut t, m) = setup();
        t.kind = crate::cam::tool::ToolKind::ChamferMill;
        t.diameter = 3.0;
        t.flute_length = 3.0;
        t.tip_angle_deg = Some(90.0);
        t.tip_diameter = 0.0;
        t.default_rpm = 8000.0;
        t.default_feed = 6000.0;
        let (h, kr) = chamfer_hex(&t, 0.05).unwrap();
        assert!((kr - 45.0).abs() < 1e-12 && (h - 0.0354).abs() < 5e-5, "{h} {kr}");
        let mut op = crate::cam::operations::defaults_for_kind(OperationId(1), FeatureId(1), OperationKind::Chamfering);
        apply_formula_cut(&mut op, &t, &m, Material::Aluminum);
        assert!((op.feed_rate - 9000.0).abs() < 1e-9, "feed unchanged: {}", op.feed_rate);
        // fz 0.25 (9000 / 12000 / 3 teeth) → h_ex 0.1768.
        assert!(op.strategy_notes.iter().any(|n| n.contains("h_ex = fz · sin κr = 0.1768 mm (κr 45°")), "{:?}", op.strategy_notes);
        // A 60° tip: the edge 30° off the axis → κr 60°.
        t.tip_angle_deg = Some(60.0);
        assert!((chamfer_hex(&t, 1.0).unwrap().1 - 60.0).abs() < 1e-12);
        t.tip_angle_deg = None;
        assert!(chamfer_hex(&t, 1.0).is_none());
    }

    #[test]
    fn cut_drill_per_revolution_and_warnings() {
        let (mut op, mut t, m) = setup();
        assert!(cut_warnings(&op, &t, &m, Material::Aluminum).is_empty());
        apply_cut_input(&mut op, &t, &m, CutInput::Fz(0.2));
        op.stepdown = 40.0;
        op.stepover = 13.0;
        // fz, ap > flute, ae > Dc; adaptive: ae outside 7–30 %, ap > 2 × Dc.
        assert_eq!(cut_warnings(&op, &t, &m, Material::Aluminum).len(), 5);
        t.kind = ToolKind::Drill;
        (op.spindle_rpm, op.feed_rate) = (2_000.0, 200.0);
        let d = cut_data(&op, &t).unwrap();
        assert!((d.fz - 0.1).abs() < 1e-9 && d.q.is_none() && d.hex.is_none());
        t.diameter = 0.0;
        assert!(cut_data(&op, &t).is_none());
    }

    /// Another tool: F, S, ap and ae depend on the new tool only, for every
    /// kind, with and without spindle power and a table stepdown.
    #[test]
    fn another_tool_leaves_no_cutting_value_of_the_old_one() {
        use OperationKind as K;
        let (_, _, m0) = setup();
        let mut small = CuttingToolSpec::end_mill(ToolId(7), "Ø3", 3.0);
        (small.default_rpm, small.default_feed) = (10_000.0, 500.0);
        for power in [0.0, 0.8] {
            for table_ap in [None, Some(0.4)] {
                let mut m = m0.clone();
                m.spindle_power_kw = power;
                small.stepdown = table_ap;
                small.stepover = None;
                for kind in [
                    K::FaceMilling, K::PocketMilling, K::ContourMilling, K::SlotMilling, K::AdaptiveClearing,
                    K::StockClearing, K::ThreeDRoughing, K::ThreeDFinishing, K::SideFacing, K::Engraving, K::Wrapping,
                ] {
                    let values = |old: f64| {
                        let mut op = crate::cam::operations::defaults_for_kind(OperationId(1), FeatureId(1), kind);
                        op.tool_id = Some(ToolId(1));
                        (op.spindle_rpm, op.feed_rate, op.stepdown) = (1234.0 * old, 4321.0 * old, 9.0 * old);
                        if op.stepover > 0.0 {
                            op.stepover = 8.0 * old;
                        }
                        change_tool(&mut op, &small, &m, Material::Aluminum);
                        assert_eq!(op.tool_id, Some(ToolId(7)));
                        assert!(op.stepdown > 0.0 && op.stepdown <= 6.0 && op.stepover <= 3.0, "{kind:?}: {} {}", op.stepdown, op.stepover);
                        (op.spindle_rpm, op.feed_rate, op.stepdown, op.stepover, op.finish.wall_step)
                    };
                    let v = values(1.0);
                    assert_eq!(v, values(2.0), "{kind:?}, {power} kW, table ap {table_ap:?}");
                    if kind == K::PocketMilling {
                        assert!((v.4 - 0.15).abs() < 1e-9, "wall pass 5 % of 3 mm: {}", v.4);
                    }
                }
            }
        }
        // Gewindebohren: feed = speed × pitch, one pass. Plasma: cut chart.
        let mut tap = small.clone();
        tap.kind = ToolKind::Tap;
        (tap.default_rpm, tap.thread_pitch, tap.stepdown) = (400.0, 0.5, Some(1.0));
        let mut op = crate::cam::operations::defaults_for_kind(OperationId(1), FeatureId(1), K::Tapping);
        change_tool(&mut op, &tap, &m0, Material::Aluminum);
        assert_eq!((op.spindle_rpm, op.feed_rate, op.stepdown, op.stepover), (400.0, 200.0, 0.0, 0.0));
        let mut op = crate::cam::operations::plasma_defaults(OperationId(1), FeatureId(1), None);
        let feed = op.feed_rate;
        change_tool(&mut op, &small, &m0, Material::Aluminum);
        assert_eq!((op.spindle_rpm, op.feed_rate), (0.0, feed));
    }

    #[test]
    fn every_milling_kind_takes_its_stepdown_from_the_power() {
        let (mut op, mut t, mut m) = setup();
        t.stepdown = Some(0.6);
        m.spindle_power_kw = 0.8;
        m.stiffness_pct = 80.0;
        let ap_for = |op: &CamOperation, ae: f64, max_d: f64| {
            let fz = op.feed_rate / (op.spindle_rpm * 3.0);
            let al = Kienzle { kc11: 650.0, mc: 0.25, k_tool: 1.0 };
            let full = (0.64 / net_power_kw(1.0, ae, op.feed_rate, fz, 12.0, &al)).min(max_d * 12.0);
            ((0.8 * full / 0.05 + 1e-9).floor() * 0.05).max(0.05)
        };
        // Contour: no stepover, a full slot; ap ≤ 1 × Dc.
        op.kind = OperationKind::ContourMilling;
        op.stepover = 0.0;
        apply_formula_cut(&mut op, &t, &m, Material::Aluminum);
        assert!((op.stepdown - ap_for(&op, 12.0, 1.0)).abs() < 1e-9, "contour ap {}", op.stepdown);
        assert!(op.strategy_notes.iter().any(|n| crate::i18n::starts_with_key(n, FORMULA_NOTE_KEY) && n.contains("Vollnut")));
        assert!(cut_data(&op, &t).unwrap().q.unwrap() > 0.0, "Q at the full slot, not 0");
        let pc = net_power_of(&op, &t, Material::Aluminum).unwrap();
        assert!(pc <= 0.8 * 0.8 + 1e-9, "stiffness share below the spindle power: {pc}");
        // Pocket: a full slot whatever the stepover.
        op.kind = OperationKind::PocketMilling;
        op.stepover = 4.8;
        apply_formula_cut(&mut op, &t, &m, Material::Aluminum);
        assert!((op.stepdown - ap_for(&op, 12.0, 1.0)).abs() < 1e-9);
        assert_eq!(op.strategy_notes.iter().filter(|n| crate::i18n::starts_with_key(n, FORMULA_NOTE_KEY)).count(), 1);
        // Facing: its own values (Sandvik): ae = Dc / 1.35 for rows, ap ≤ 1 × Dc.
        op.kind = OperationKind::FaceMilling;
        op.stepover = 3.0;
        apply_formula_cut(&mut op, &t, &m, Material::Aluminum);
        assert_eq!(op.stepover, 8.89);
        assert!((op.stepdown - ap_for(&op, 8.89, 1.0)).abs() < 1e-9, "facing ap {}", op.stepdown);
        // Wood (no kc): the table stepdown stays.
        apply_formula_cut(&mut op, &t, &m, Material::Wood);
        assert_eq!(op.stepdown, 0.6);
        // 3D finishing keeps its values.
        op.kind = OperationKind::ThreeDFinishing;
        op.stepdown = 0.3;
        apply_formula_cut(&mut op, &t, &m, Material::Aluminum);
        assert_eq!(op.stepdown, 0.3);
        // Drilling (Sandvik): Ø10, fn 0.2, vc 100 → about 1 kW in steel-like kc.
        let p = drill_power_kw(0.2, 100.0, 10.0, 118.0, &Kienzle { kc11: 650.0, mc: 0.25, k_tool: 1.0 });
        let hm: f64 = 0.1 * 59.0_f64.to_radians().sin();
        assert!((p - 0.2 * 100.0 * 10.0 * 650.0 * hm.powf(-0.25) / 240_000.0).abs() < 1e-12);
    }

    /// Kienzle (Tschätsch, table „Spezifische Schnittkraft“): brass kc1.1 780,
    /// mc 0,18 gives kc 1180 at h = 0,1 mm and 850 at 0,63 mm; Fc = kc·b·h;
    /// K_sch HSS 1,2 · carbide 1,0 · ceramic 0,9; Mc = Pc·30 000/(π·n).
    #[test]
    fn kienzle_force_torque_and_corrections() {
        use crate::cam::tool::ToolMaterial;
        let brass = Kienzle { kc11: 780.0, mc: 0.18, k_tool: 1.0 };
        assert!((brass.kc(0.1) - 1180.0).abs() < 5.0, "{}", brass.kc(0.1));
        assert!((brass.kc(0.63) - 850.0).abs() < 5.0, "{}", brass.kc(0.63));
        assert!((brass.force_n(2.0, 0.1) - brass.kc(0.1) * 0.2).abs() < 1e-9);
        assert_eq!(ToolMaterial::parse("HSS-E").k_factor(), 1.2);
        assert_eq!(ToolMaterial::parse("carbide").k_factor(), 1.0);
        assert_eq!(ToolMaterial::parse("Schneidkeramik").k_factor(), 0.9);
        assert_eq!(ToolMaterial::parse("").k_factor(), 1.0);
        // 1 kW at 9549 1/min ≈ 1 Nm.
        assert!((torque_nm(1.0, 30_000.0 / std::f64::consts::PI) - 1.0).abs() < 1e-12);

        // An operation: HSS needs 20 % more than carbide; the spindle must
        // deliver Pc / η; warnings for power and torque.
        let (mut op, mut t, mut m) = setup();
        op.kind = OperationKind::SlotMilling;
        (op.spindle_rpm, op.feed_rate, op.stepdown) = (10_000.0, 1_500.0, 3.0);
        let carbide = cut_load(&op, &t, &m, Material::C45).unwrap();
        t.tool_material = ToolMaterial::Hss;
        let hss = cut_load(&op, &t, &m, Material::C45).unwrap();
        assert!((hss.pc / carbide.pc - 1.2).abs() < 1e-9);
        assert!((carbide.p_spindle - carbide.pc / 0.8).abs() < 1e-12);
        assert!((carbide.torque - torque_nm(carbide.pc, 10_000.0)).abs() < 1e-12);
        // Fc of a tooth at hex, b = ap (slot: hex = fz).
        let k = Kienzle::of(Material::C45, ToolMaterial::Carbide).unwrap();
        assert!((carbide.fc_tooth - k.force_n(3.0, 1_500.0 / (10_000.0 * 3.0))).abs() < 1e-9);
        t.tool_material = ToolMaterial::Carbide;
        m.spindle_power_kw = carbide.pc; // enough at the cutter, not at the spindle
        m.spindle_torque_nm = 0.5 * carbide.torque;
        let w = cut_warnings(&op, &t, &m, Material::C45);
        assert!(w.iter().any(|w| w.contains("Leistung an der Spindel")), "{w:?}");
        assert!(w.iter().any(|w| w.contains("Drehmoment")), "{w:?}");
        m.spindle_power_kw = 2.0 * carbide.p_spindle;
        m.spindle_torque_nm = 0.0;
        assert!(!cut_warnings(&op, &t, &m, Material::C45).iter().any(|w| w.contains("Spindel")));
        // Wood: no Kienzle values, no warning about it.
        assert!(!cut_warnings(&op, &t, &m, Material::Wood).iter().any(|w| w.contains("Kienzle")));
    }

    /// Thread milling power: groove area (ISO 68-1) × edge feed × kc.
    #[test]
    fn thread_milling_power_by_the_groove() {
        use crate::cam::thread::{ThreadSite, ThreadSpec};
        let (mut op, mut t, m) = setup();
        op.kind = OperationKind::ThreadMilling;
        t.kind = ToolKind::ThreadMill;
        (t.diameter, t.flutes) = (8.0, 3);
        (op.spindle_rpm, op.feed_rate) = (2_000.0, 300.0);
        let site = ThreadSite { wall_r: 5.1, depth: 20.0, through: true };
        let spec = ThreadSpec { nominal_d: 12.0, ..ThreadSpec::default() };
        let r = spec.resolve(&site).unwrap();
        let l = thread_cut_load(&op, &t, &m, Material::C45, &r, &site).unwrap();
        // One pass from the core hole Ø10.2 to D = 12: u 0.9 → 0, width
        // P/8 at D, + 2u·tan 30°.
        let w = |u: f64| 1.75 / 8.0 + 2.0 * u * (30.0f64).to_radians().tan();
        let area = 0.5 * (w(0.0) + w(0.9)) * 0.9;
        let k = Kienzle::of(Material::C45, ToolMaterial::Carbide).unwrap();
        let fz = 300.0 / (2_000.0 * 3.0);
        let hm = average_chip_thickness(fz, 8.0, 0.9);
        assert!((l.pc - area * 300.0 * k.kc(hm) / 60.0e6).abs() < 1e-12, "{l:?}");
        assert!((l.torque - torque_nm(l.pc, 2_000.0)).abs() < 1e-12);
        // Full core (minor Ø): the ISO area 7/16·P·H1.
        let minor = ThreadSite { wall_r: 6.0 - r.depth, ..site };
        let full = thread_cut_load(&op, &t, &m, Material::C45, &spec.resolve(&minor).unwrap(), &minor).unwrap();
        let iso = 7.0 / 16.0 * 1.75 * r.depth;
        let hm_full = average_chip_thickness(fz, 8.0, r.depth);
        assert!((full.pc - iso * 300.0 * k.kc(hm_full) / 60.0e6).abs() < 1e-9);
        // Three passes at T·√(i/n): the first carries about √(1/3) of the
        // depth, less than half the area.
        let three = ThreadSpec { passes: 3, ..spec }.resolve(&site).unwrap();
        assert!(thread_cut_load(&op, &t, &m, Material::C45, &three, &site).unwrap().pc < 0.6 * l.pc);
        // A multi-form cutter with 4 rows cuts 4 grooves at once.
        (t.thread_pitch, t.thread_rows) = (1.75, 4);
        let rows = thread_cut_load(&op, &t, &m, Material::C45, &r, &site).unwrap();
        assert!((rows.pc / l.pc - 4.0).abs() < 1e-9);
        // External M12 on a Ø12 boss: positive, the bolt groove 7P/8 at d.
        t.thread_rows = 1;
        let boss = ThreadSite { wall_r: 6.0, depth: 20.0, through: false };
        let ext = ThreadSpec { nominal_d: 12.0, internal: false, ..ThreadSpec::default() }.resolve(&boss).unwrap();
        let e = thread_cut_load(&op, &t, &m, Material::C45, &ext, &boss).unwrap();
        let h3 = ext.depth;
        let we = |u: f64| 7.0 * 1.75 / 8.0 - 2.0 * u * (30.0f64).to_radians().tan();
        let hm_e = average_chip_thickness(fz, 8.0, h3);
        assert!((e.pc - 0.5 * (we(0.0) + we(h3)) * h3 * 300.0 * k.kc(hm_e) / 60.0e6).abs() < 1e-9, "{e:?}");
        // NPT 1/4-18 in a 7/16" hole: at the top of the cone, the root flat
        // 2·0.033·P·tan 30° (ASME B1.20.1).
        let npt_site = ThreadSite { wall_r: 0.5 * 11.1125, depth: 20.0, through: true };
        let npt = ThreadSpec { series: crate::cam::thread::ThreadSeries::Npt, ..ThreadSpec::default() }.resolve(&npt_site).unwrap();
        let n = thread_cut_load(&op, &t, &m, Material::C45, &npt, &npt_site).unwrap();
        let t30 = (30.0f64).to_radians().tan();
        let x = 0.5 * npt.d - npt_site.wall_r;
        let a = 2.0 * 0.033 * npt.pitch * t30 * x + x * x * t30;
        assert!((n.pc - a * 300.0 * k.kc(average_chip_thickness(fz, 8.0, x)) / 60.0e6).abs() < 1e-9, "{n:?}");
        // No stepover/stepdown Q for a thread; a too strong load warns.
        assert!(cut_data(&op, &t).unwrap().q.is_none());
        let mut weak = m.clone();
        weak.spindle_power_kw = 0.5 * l.p_spindle;
        assert!(load_warnings(&l, &weak).iter().any(|w| w.contains("Leistung an der Spindel")));
    }
}

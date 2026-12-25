//! The unit lengths are shown and entered in: millimetres or inches.
//!
//! The program keeps every length in mm. With inches chosen, what is shown
//! is converted on its way out, in two places:
//!
//! - texts: every text of the language files once filled in ([`text`]):
//!   „12.50 mm“ becomes „0.4921 in“, „100 × 40 mm“ „3.94 × 1.57 in“, feeds
//!   in mm/min in/min, cutting speeds in m/min ft/min;
//! - number fields with a unit ([`UnitField::unit`]): shown and typed in
//!   inches, kept in mm.
//!
//! Thread names (M8, UNC), file names and the NC program are not touched;
//! the NC program has its own unit (machine profile).

use std::borrow::Cow;
use std::sync::atomic::{AtomicBool, Ordering};

/// Unit of lengths on screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Unit {
    #[default]
    Mm,
    Inch,
}

impl Unit {
    pub fn code(self) -> &'static str {
        match self {
            Self::Mm => "mm",
            Self::Inch => "inch",
        }
    }

    pub fn from_code(s: &str) -> Option<Self> {
        match s.trim() {
            "mm" => Some(Self::Mm),
            "inch" => Some(Self::Inch),
            _ => None,
        }
    }
}

static INCH: AtomicBool = AtomicBool::new(false);

#[cfg(test)]
thread_local! {
    /// Tests run side by side: each test thread its own unit.
    static TEST_UNIT: std::cell::Cell<Unit> = const { std::cell::Cell::new(Unit::Mm) };
}

/// The unit lengths are shown in.
pub fn unit() -> Unit {
    #[cfg(test)]
    return TEST_UNIT.with(|u| u.get());
    #[cfg(not(test))]
    if INCH.load(Ordering::Relaxed) { Unit::Inch } else { Unit::Mm }
}

/// Show lengths in `u` (from the next frame).
pub fn set_unit(u: Unit) {
    #[cfg(test)]
    TEST_UNIT.with(|c| c.set(u));
    INCH.store(u == Unit::Inch, Ordering::Relaxed);
}

fn settings_file() -> Option<std::path::PathBuf> {
    if cfg!(test) {
        return None;
    }
    Some(crate::cam::tool_library::data_dir()?.join("units"))
}

/// The choice saved last time (mm when there is none).
pub fn init() {
    let saved = settings_file().and_then(|p| std::fs::read_to_string(p).ok()).and_then(|s| Unit::from_code(&s));
    set_unit(saved.unwrap_or_default());
}

/// Remember the choice for the next start.
pub fn save(u: Unit) -> std::io::Result<()> {
    let Some(path) = settings_file() else { return Ok(()) };
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    std::fs::write(path, format!("{}\n", u.code()))
}

/// A unit of the texts and what it becomes in inches: factor (inch value =
/// mm value × factor) and decimals added.
struct Conv {
    mm: &'static str,
    inch: &'static str,
    factor: f64,
    more: usize,
}

const MM_IN: f64 = 1.0 / 25.4;
/// Longest first: „mm/min“ before „mm“.
const CONV: &[Conv] = &[
    Conv { mm: "mm/min", inch: "in/min", factor: MM_IN, more: 1 },
    Conv { mm: "mm/Zahn", inch: "in/Zahn", factor: MM_IN, more: 2 },
    Conv { mm: "mm/tooth", inch: "in/tooth", factor: MM_IN, more: 2 },
    Conv { mm: "mm/U", inch: "in/U", factor: MM_IN, more: 2 },
    Conv { mm: "mm/rev", inch: "in/rev", factor: MM_IN, more: 2 },
    Conv { mm: "mm/s", inch: "in/s", factor: MM_IN, more: 2 },
    Conv { mm: "mm²", inch: "in²", factor: MM_IN * MM_IN, more: 3 },
    Conv { mm: "mm³", inch: "in³", factor: MM_IN * MM_IN * MM_IN, more: 4 },
    Conv { mm: "cm³/min", inch: "in³/min", factor: 1000.0 * MM_IN * MM_IN * MM_IN, more: 1 },
    Conv { mm: "m/min", inch: "ft/min", factor: 1000.0 / 304.8, more: 0 },
    Conv { mm: "µm", inch: "in", factor: 0.001 * MM_IN, more: 5 },
    Conv { mm: "mm", inch: "in", factor: MM_IN, more: 2 },
];

/// Most decimals a converted number gets.
const MAX_DECIMALS: usize = 6;

/// `s` as it is shown in the current unit.
pub fn text(s: &str) -> Cow<'_, str> {
    text_in(s, unit())
}

/// `s` with its lengths in `u`.
pub fn text_in(s: &str, u: Unit) -> Cow<'_, str> {
    if u == Unit::Mm || !s.contains('m') {
        return Cow::Borrowed(s);
    }
    let mut out = String::with_capacity(s.len() + 8);
    let mut done = 0; // bytes of `s` already in `out`
    let mut changed = false;
    let mut i = 0;
    while i < s.len() {
        let rest = &s[i..];
        let Some(c) = CONV.iter().find(|c| rest.starts_with(c.mm)) else {
            i += rest.chars().next().map_or(1, char::len_utf8);
            continue;
        };
        let end = i + c.mm.len();
        // A whole unit word: no letter or digit right after it.
        let after = s[end..].chars().next();
        let whole = after.is_none_or(|ch| !(ch.is_alphanumeric() || ch == '_'));
        let head = &s[done..i];
        if let (true, Some(nums)) = (whole, numbers_before(head)) {
            // From where the first number starts.
            let start = done + nums.start;
            out.push_str(&s[done..start]);
            let mut last = start;
            for n in &nums.items {
                out.push_str(&s[last..done + n.0]);
                out.push_str(&convert(&s[done + n.0..done + n.1], c));
                last = done + n.1;
            }
            out.push_str(&s[last..i]);
            out.push_str(c.inch);
            changed = true;
        } else if whole && bracketed(head, &s[end..]) {
            // „[mm]“, „(mm)“: the unit of a column or field.
            out.push_str(head);
            out.push_str(c.inch);
            changed = true;
        } else {
            out.push_str(&s[done..end]);
        }
        done = end;
        i = end;
    }
    if !changed {
        return Cow::Borrowed(s);
    }
    out.push_str(&s[done..]);
    Cow::Owned(out)
}

fn bracketed(head: &str, tail: &str) -> bool {
    (head.ends_with('[') && tail.starts_with(']')) || (head.ends_with('(') && tail.starts_with(')'))
}

/// The numbers a unit word belongs to, at the end of `head` (byte ranges in
/// `head`): „12.5 “, „100 × 40 “, „10–20 “, „±0,02 “.
struct Numbers {
    start: usize,
    items: Vec<(usize, usize)>,
}

fn numbers_before(head: &str) -> Option<Numbers> {
    let b = head.as_bytes();
    let mut k = b.len();
    // One space (or none, or a narrow no-break space) before the unit.
    if head[..k].ends_with('\u{202f}') || head[..k].ends_with('\u{a0}') {
        k -= head[..k].chars().next_back().map_or(0, char::len_utf8);
    } else if k > 0 && b[k - 1] == b' ' {
        k -= 1;
    }
    let mut items = Vec::new();
    loop {
        let e = k;
        while k > 0 && (b[k - 1].is_ascii_digit() || b[k - 1] == b'.' || b[k - 1] == b',') {
            k -= 1;
        }
        // Not starting with a separator („,5“ is a list).
        while k < e && !b[k].is_ascii_digit() {
            k += 1;
        }
        if k == e || !b[e - 1].is_ascii_digit() {
            return None;
        }
        let mut s = k;
        if s > 0 && b[s - 1] == b'-' && (s < 2 || !b[s - 2].is_ascii_digit()) {
            s -= 1;
        } else if head[..s].ends_with('−') {
            s -= '−'.len_utf8();
        }
        // A number inside a word or a name („dxf_5“, „M8“, „G21“) is none.
        let before = head[..s].chars().next_back();
        if before.is_some_and(|ch| ch.is_ascii_alphanumeric() && ch != 'x' && ch != 'X' && ch != 'R' || ch == '_' || ch == '.') {
            if items.is_empty() {
                return None;
            }
            break;
        }
        items.push((s, e));
        // Another number joined by ×, x, – or „ bis “ / „ to “.
        let mut j = s;
        let h = &head[..j];
        let trimmed = h.trim_end();
        let sep = ["×", "x", "X", "–", "-", "…", "bis", "to"].into_iter().find(|sep| trimmed.ends_with(sep));
        match sep {
            Some(sep) => {
                let before_sep = trimmed[..trimmed.len() - sep.len()].trim_end();
                // A word separator needs a space round it, the others not.
                let word = sep.chars().all(|c| c.is_ascii_alphabetic()) && sep.len() > 1;
                if word && (trimmed.len() == h.len() || before_sep.len() == trimmed.len() - sep.len()) {
                    break;
                }
                if before_sep.is_empty() || !before_sep.as_bytes()[before_sep.len() - 1].is_ascii_digit() {
                    break;
                }
                j = before_sep.len();
                k = j;
            }
            _ => break,
        }
    }
    items.reverse();
    Some(Numbers { start: items[0].0, items })
}

/// The number `n` (mm, as written) in the inch unit of `c`.
fn convert(n: &str, c: &Conv) -> String {
    let comma = n.contains(',');
    let plain = n.replace('−', "-").replace(',', ".");
    let Ok(v) = plain.parse::<f64>() else { return n.to_string() };
    let d = plain.split_once('.').map_or(0, |(_, f)| f.len());
    let d = (d + c.more).min(MAX_DECIMALS);
    let mut s = number(v * c.factor, d);
    if comma {
        s = s.replace('.', ",");
    }
    match s.strip_prefix('-') {
        Some(r) if n.starts_with('−') => format!("−{r}"),
        _ => s,
    }
}

fn number(v: f64, d: usize) -> String {
    let s = format!("{v:.d$}");
    match s.strip_prefix('-') {
        Some(r) if r.bytes().all(|b| matches!(b, b'0' | b'.')) => r.to_string(),
        _ => s,
    }
}

/// A text with its lengths in the unit shown (for texts made in code).
pub fn shown(s: String) -> String {
    match text(&s) {
        Cow::Owned(o) => o,
        Cow::Borrowed(_) => s,
    }
}

/// A typed length in the unit shown, as mm.
pub fn parse_length(s: &str) -> Option<f64> {
    let s = s.trim().trim_end_matches("mm").trim_end_matches("in").trim();
    parse(s).map(|v| if unit() == Unit::Inch { v * 25.4 } else { v })
}

/// `mm` with `decimals` (as for mm) and the unit, in the current unit.
pub fn length(mm: f64, decimals: usize) -> String {
    match unit() {
        Unit::Mm => format!("{} mm", number(mm, decimals)),
        Unit::Inch => format!("{} in", number(mm * MM_IN, (decimals + 2).min(MAX_DECIMALS))),
    }
}

/// Number fields (drag values, sliders) with a unit.
pub trait UnitField: Sized {
    /// `suffix` such as " mm" or " mm/min": in inches the field shows and
    /// reads inches (or in/min, ft/min, …); the value stays mm.
    fn unit(self, suffix: &str) -> Self;
}

/// The conversion of a field's suffix, if it is a unit.
fn field_conv(suffix: &str) -> Option<&'static Conv> {
    let s = suffix.trim();
    CONV.iter().find(|c| c.mm == s)
}

/// Decimals a field shows in inches, from what egui would show in mm.
fn field_decimals(range: std::ops::RangeInclusive<usize>, c: &Conv) -> usize {
    (*range.end() + c.more.saturating_sub(1)).clamp(3.min(c.more + 1), MAX_DECIMALS)
}

fn parse(s: &str) -> Option<f64> {
    s.trim().replace(',', ".").parse::<f64>().ok().filter(|v| v.is_finite())
}

impl UnitField for egui::DragValue<'_> {
    fn unit(self, suffix: &str) -> Self {
        match (unit(), field_conv(suffix)) {
            (Unit::Inch, Some(c)) => {
                let f = c.factor;
                self.suffix(format!(" {}", c.inch))
                    .custom_formatter(move |v, r| number(v * f, field_decimals(r, c)))
                    .custom_parser(move |s| parse(s).map(|v| v / f))
            }
            _ => self.suffix(suffix.to_string()),
        }
    }
}

impl UnitField for egui::Slider<'_> {
    fn unit(self, suffix: &str) -> Self {
        match (unit(), field_conv(suffix)) {
            (Unit::Inch, Some(c)) => {
                let f = c.factor;
                self.suffix(format!(" {}", c.inch))
                    .custom_formatter(move |v, r| number(v * f, field_decimals(r, c)))
                    .custom_parser(move |s| parse(s).map(|v| v / f))
            }
            _ => self.suffix(suffix.to_string()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn inch(s: &str) -> String {
        text_in(s, Unit::Inch).into_owned()
    }

    #[test]
    fn lengths_in_texts_become_inches() {
        assert_eq!(inch("Tiefe 12.50 mm"), "Tiefe 0.4921 in");
        assert_eq!(inch("Ø25,4 mm, Rest 3 mm"), "Ø1,000 in, Rest 0.12 in");
        assert_eq!(inch("Teil 100 × 40 × 12.7 mm"), "Teil 3.94 × 1.57 × 0.500 in");
        assert_eq!(inch("Spanne 10–20 mm"), "Spanne 0.39–0.79 in");
        assert_eq!(inch("von 1 bis 2 mm"), "von 0.04 bis 0.08 in");
        assert_eq!(inch("Z -5.0 mm, X −2 mm"), "Z -0.197 in, X −0.08 in");
        assert_eq!(inch("F 1200 mm/min, Vc 120 m/min"), "F 47.2 in/min, Vc 394 ft/min");
        assert_eq!(inch("fz 0.05 mm/Zahn, 2 µm"), "fz 0.0020 in/Zahn, 0.00008 in");
        assert_eq!(inch("5-10 mm"), "0.20-0.39 in");
        assert_eq!(inch("Fläche 645.16 mm²"), "Fläche 1.00000 in²");
        assert_eq!(inch("Ø [mm]"), "Ø [in]");
        assert_eq!(inch("12mm"), "0.47in");
        assert_eq!(inch("R5 mm"), "R0.20 in");
    }

    #[test]
    fn names_words_and_mm_alone_stay() {
        for s in [
            "platte_dxf_5mm.step",
            "Gewinde M8 mm",
            "G21 (mm)",
            "So viele mm vor der Ecke",
            "Aus Zoll in mm umgerechnet.",
            "mmm 3 mmx",
            "",
        ] {
            assert_eq!(inch(s), s.replace("(mm)", "(in)"), "{s}");
        }
        assert!(matches!(text_in("Tiefe 12 mm", Unit::Mm), Cow::Borrowed(_)));
    }

    /// The language's texts follow the unit, filled in or not.
    #[test]
    fn translated_texts_follow_the_unit() {
        set_unit(Unit::Inch);
        let filled = t!("stl.relief_summary", triangles = 12, x = "2.00", y = "1.00", z = "0.50", why = "");
        let fixed = crate::i18n::tr("op_window.floor_ap_hint");
        let chuck = crate::i18n::tr("app.chuck_align_hint");
        set_unit(Unit::Mm);
        assert!(filled.contains("0.0787 × 0.0394 × 0.0197 in"), "{filled}");
        let mm = t!("stl.relief_summary", triangles = 12, x = "2.00", y = "1.00", z = "0.50", why = "");
        assert!(mm.contains("2.00 × 1.00 × 0.50 mm"), "{mm}");
        assert!(fixed.contains("0,020 … 0,039 in"), "{fixed}");
        assert!(chuck.contains("Raster 0.04 in, Shift 0,004 in"), "{chuck}");
    }

    /// A field with a unit shows inches and takes a typed number as inches.
    #[test]
    fn a_length_field_shows_and_reads_inches() {
        let ctx = egui::Context::default();
        let mut v = 25.4;
        let shown = |v: &mut f64, events: Vec<egui::Event>| {
            let out = ctx.run(egui::RawInput { events, ..Default::default() }, |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let r = ui.add(egui::DragValue::new(v).speed(0.1).unit(" mm"));
                    r.request_focus();
                });
            });
            out.shapes.iter().filter_map(|c| if let egui::Shape::Text(t) = &c.shape { Some(t.galley.text().to_string()) } else { None }).collect::<Vec<_>>()
        };
        set_unit(Unit::Inch);
        let a = shown(&mut v, Vec::new());
        assert!(a.iter().any(|t| t == "1.0000 in"), "{a:?}");
        for _ in 0..2 {
            shown(&mut v, Vec::new());
        }
        let key = |key, modifiers| egui::Event::Key { key, physical_key: None, pressed: true, repeat: false, modifiers };
        // Select what is there, type 2, Enter: 2 inches.
        let editing = shown(&mut v, vec![key(egui::Key::A, egui::Modifiers::COMMAND), egui::Event::Text("2".into())]);
        assert!(editing.iter().any(|t| t == "2"), "{editing:?}");
        shown(&mut v, vec![key(egui::Key::Enter, egui::Modifiers::NONE)]);
        assert!((v - 50.8).abs() < 1e-9, "{v}");
        set_unit(Unit::Mm);
        ctx.memory_mut(|m| m.surrender_focus(m.focused().unwrap_or(egui::Id::NULL)));
        let b = shown(&mut v, Vec::new());
        assert!(b.iter().any(|t| t.ends_with(" mm")), "{b:?}");
    }

    /// No number field of the windows writes its unit by hand: each goes
    /// through [`UnitField::unit`].
    #[test]
    fn no_field_writes_mm_by_hand() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/ui");
        for e in std::fs::read_dir(dir).unwrap().flatten() {
            let src = std::fs::read_to_string(e.path()).unwrap();
            for bad in ["suffix(\" mm", "suffix(\" m/min", "suffix(\" mm/"] {
                assert!(!src.contains(bad), "{}: {bad}", e.path().display());
            }
        }
    }

    #[test]
    fn lengths_fields_and_the_choice() {
        set_unit(Unit::Inch);
        assert_eq!(length(25.4, 2), "1.0000 in");
        assert_eq!(text("3 mm"), "0.12 in");
        set_unit(Unit::Mm);
        assert_eq!(length(25.4, 2), "25.40 mm");
        assert_eq!(Unit::from_code("inch\n"), Some(Unit::Inch));
        assert_eq!(Unit::from_code(Unit::Mm.code()), Some(Unit::Mm));
        assert_eq!(parse("1,5"), Some(1.5));
        let c = field_conv(" mm").unwrap();
        assert_eq!(field_decimals(0..=1, c), 3);
        assert_eq!(field_decimals(0..=4, c), 5);
        assert!(field_conv(" °").is_none() && field_conv(" %").is_none());
    }
}

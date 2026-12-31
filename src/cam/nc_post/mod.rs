//! Post processors as JavaScript files in the data folder (`posts/*.js`).
//!
//! The export builds and checks the program in its own form first
//! (LinuxCNC words: `linuxcnc_post`, `nc_program`). A post script then
//! writes the program for its control from the events of that form
//! ([`events`]). Its output is read back ([`reader`]) and must do what the
//! checked program does — every move, cycle, tap, dwell, stop, tool change
//! and retract, in the same work offset, tool, spindle, coolant and feed —
//! or the export is refused.
//!
//! A script declares `description` (its name in the setup) and
//! `capabilities` (what the control can do); what it cannot do is switched
//! off before the program is built (drilling cycles, arcs) or refused with
//! the reason. It handles each event with `on<Type>(event)` (`onRapid`,
//! `onToolChange`, …; `onEvent` for the rest), may define `onOpen(program)`
//! and `onClose(program)`, writes lines with `writeln(text)` and refuses
//! with `refuse(reason)`. An event without a handler stops the export: no
//! event is left out unnoticed.
//!
//! A machine set to inches gets the checked program converted to `G20`
//! ([`units`]) before the script runs: the events, `raw` and the lengths of
//! the program are in inches then (`program.unit`). The comparison is still
//! made with the checked program in mm.

pub mod engine;
pub mod events;
pub mod klartext;
pub mod reader;
pub mod units;

pub use units::NcUnit;

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::PathBuf;

/// Folder of the post scripts in the data folder.
pub const POSTS: &str = "posts";
/// The script a machine without a choice uses.
pub const DEFAULT: &str = "linuxcnc";
/// The same for the plasma cutter.
pub const DEFAULT_PLASMA: &str = "qtplasmac";

/// What a control can do (declared by its script).
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "camelCase", default)]
pub struct Capabilities {
    /// Tool change by hand: stop with a message.
    pub manual_tool_change: bool,
    /// `T… M6`.
    pub m6: bool,
    /// `G43 H…` after M6.
    pub length_offset: bool,
    /// LinuxCNC's own lines that measure a tool on the length sensor
    /// (see [`Script::tool_sensor`]).
    pub tool_sensor: bool,
    pub drill_cycles: bool,
    pub arcs: bool,
    /// Tapping with a spindle encoder (`G33.1` in the checked form).
    pub rigid_tapping: bool,
    /// Tapping in a floating holder (overrides off, `M4` reversal).
    pub floating_tapping: bool,
    /// `G41.1` / `G42.1` with a parameter as diameter: the wear corrected
    /// at the control. Haas, Fanuc: `G41 D…` / `G42 D…`, the wear in the
    /// control's own table ([`Capabilities::comp_table`]).
    pub cutter_compensation: bool,
    /// A positioned rotary axis.
    pub rotary: bool,
    /// 4-axis simultaneous moves (inverse time).
    pub simultaneous: bool,
    /// Longest line the control reads (0: no limit).
    pub max_line_length: usize,
    /// Work offsets of the control, up to 9 (G54 to G59.3); 0: not said.
    pub work_offsets: usize,
    /// A post for the plasma cutter (else for milling).
    pub plasma: bool,
    /// Every length and feed written with its decimal point (Fanuc: `X10`
    /// may be 0.01 mm): an output without one is refused.
    pub decimal_point: bool,
    /// `G4 P` in milliseconds (UCCNC, Mach3 set so) instead of seconds.
    pub dwell_milliseconds: bool,
    /// Whose own words the output may hold (see [`reader::Dialect`]).
    pub dialect: Control,
    /// The control may not run `G0` on a straight line (Haas): a rapid may
    /// be written as `G1` with exactly this feed [mm/min]; 0: never.
    pub rapid_feed: f64,
    /// The output may hold a Fanuc's own words ([`Control::Fanuc`]). Not as
    /// `dialect`: the data folder's scripts are shared by every version, and
    /// one that does not know a dialect refuses the script altogether.
    pub fanuc_words: bool,
}

impl Default for Capabilities {
    fn default() -> Self {
        Self {
            manual_tool_change: true,
            m6: false,
            length_offset: false,
            tool_sensor: false,
            drill_cycles: false,
            arcs: false,
            rigid_tapping: false,
            floating_tapping: false,
            cutter_compensation: false,
            rotary: false,
            simultaneous: false,
            max_line_length: 0,
            work_offsets: 0,
            plasma: false,
            decimal_point: false,
            dwell_milliseconds: false,
            dialect: Control::Common,
            rapid_feed: 0.0,
            fanuc_words: false,
        }
    }
}

/// A family of controls with words of its own.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize, Serialize)]
#[serde(rename_all = "camelCase")]
pub enum Control {
    #[default]
    Common,
    Haas,
    Fanuc,
    /// Klartext of a TNC, no G-code: read by [`klartext`].
    Heidenhain,
}

impl Capabilities {
    /// The correction stands in the offset table of the control, not in the
    /// program.
    pub fn comp_table(&self) -> bool {
        self.cutter_compensation && matches!(self.control(), Control::Haas | Control::Fanuc)
    }

    /// Whose words the output is read with.
    pub fn control(&self) -> Control {
        if self.fanuc_words { Control::Fanuc } else { self.dialect }
    }
}

/// Values of a script's properties, by their id.
pub type Options = BTreeMap<String, serde_json::Value>;

/// A text of a script: one for every language, or by language code.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum Text {
    One(String),
    ByLanguage(BTreeMap<String, String>),
}

impl Text {
    /// In the language of the program, else in English, else any.
    pub fn get(&self) -> &str {
        match self {
            Self::One(s) => s,
            Self::ByLanguage(m) => m.get(crate::i18n::lang().code()).or_else(|| m.get("en")).or_else(|| m.values().next()).map_or("", |s| s.as_str()),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum PropertyKind {
    Boolean,
    Integer,
    Enum,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Choice {
    pub id: String,
    pub title: Text,
}

/// A setting of a script (`properties`), shown in the machine setup.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Property {
    pub id: String,
    pub title: Text,
    #[serde(default)]
    pub description: Option<Text>,
    #[serde(rename = "type")]
    pub kind: PropertyKind,
    /// What it is until the user chooses.
    pub value: serde_json::Value,
    #[serde(default)]
    pub values: Vec<Choice>,
    #[serde(default)]
    pub min: Option<i64>,
    #[serde(default)]
    pub max: Option<i64>,
}

impl Property {
    fn fits(&self, v: &serde_json::Value) -> bool {
        match self.kind {
            PropertyKind::Boolean => v.is_boolean(),
            PropertyKind::Integer => v.as_i64().is_some_and(|n| self.min.is_none_or(|m| n >= m) && self.max.is_none_or(|m| n <= m)),
            PropertyKind::Enum => v.as_str().is_some_and(|s| self.values.iter().any(|c| c.id == s)),
        }
    }

    /// The chosen value, or the script's own when none (or an unfit one) is.
    pub fn chosen(&self, options: &Options) -> serde_json::Value {
        options.get(&self.id).filter(|v| self.fits(v)).unwrap_or(&self.value).clone()
    }
}

/// A post script.
#[derive(Debug, Clone)]
pub struct Script {
    /// File name without `.js`: what the machine profile stores.
    pub name: String,
    /// Its `description` (the name of the control).
    pub description: String,
    pub caps: Capabilities,
    /// Its settings, in its order.
    pub properties: Vec<Property>,
    pub source: String,
}

/// `posts` of the data folder; in tests the shipped ones (`appdata/posts`).
pub fn posts_dir() -> Option<PathBuf> {
    if cfg!(test) {
        return Some(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("appdata").join(POSTS));
    }
    Some(crate::app::appdata::app_dir()?.join(POSTS))
}

/// A script from its text.
pub fn script_from(name: &str, source: &str) -> Result<Script, String> {
    let (description, caps, properties) = engine::declarations(source).map_err(|e| t!("nc_post.script_error", name = name, e = e))?;
    let caps: Capabilities = serde_json::from_str(&caps).map_err(|e| t!("nc_post.script_error", name = name, e = e))?;
    let properties: Vec<Property> = serde_json::from_str(&properties).map_err(|e| t!("nc_post.script_error", name = name, e = e))?;
    if let Some(p) = properties.iter().find(|p| !p.fits(&p.value)) {
        return Err(t!("nc_post.script_error", name = name, e = format!("properties.{}: value", p.id)));
    }
    Ok(Script { name: name.into(), description: if description.is_empty() { name.into() } else { description }, caps, properties, source: source.into() })
}

impl Script {
    /// The control measures tools on the length sensor (`G38.2`, `G43.1`,
    /// parameters): what the script says; LinuxCNC's own always, its script
    /// from before this was a capability writes the lines as well.
    pub fn tool_sensor(&self) -> bool {
        self.caps.tool_sensor || self.name == DEFAULT
    }

    /// How many work offsets the control has: what the script says; else six
    /// (G54 to G59), and the nine of RS274NGC for LinuxCNC, whose script from
    /// before this was a capability writes them as well.
    pub fn work_offsets(&self) -> usize {
        match self.caps.work_offsets {
            0 if self.name == "linuxcnc" => 9,
            0 => 6,
            _ if self.caps.control() != Control::Common => 6,
            n => n.min(9),
        }
    }
}

/// The script `name` from the data folder.
pub fn load(name: &str) -> Result<Script, String> {
    let dir = posts_dir().ok_or_else(|| t!("nc_post.no_folder").to_string())?;
    let path = dir.join(format!("{name}.js"));
    let source = std::fs::read_to_string(&path).map_err(|_| t!("nc_post.missing", name = name, dir = dir.display()))?;
    script_from(name, &source)
}

/// Every script of the data folder (sorted by name): the script, or its
/// name and why it cannot be used.
pub fn list() -> Vec<Result<Script, (String, String)>> {
    let Some(dir) = posts_dir() else { return Vec::new() };
    let mut names: Vec<String> = std::fs::read_dir(&dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| e.file_name().to_str().and_then(|n| n.strip_suffix(".js")).map(String::from))
        .collect();
    names.sort();
    names.into_iter().map(|n| load(&n).map_err(|e| (n, e))).collect()
}

/// A tool as the script sees it.
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ToolInfo {
    pub number: Option<u32>,
    pub name: String,
    pub kind: String,
    pub diameter: f64,
}

/// One operation of the program.
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct SectionInfo {
    pub title: String,
    pub tool: Option<ToolInfo>,
    /// Work offset (1 = G54 … 9 = G59.3).
    pub work_offset: u32,
    pub rotary: Option<f64>,
}

/// The program as the script sees it in `onOpen` / `onClose`.
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ProgramInfo {
    pub machine: String,
    /// Name of the program: the proposed file name without its ending.
    pub name: String,
    /// Box of the raw stock in the first operation's work offset (lowest and
    /// highest corner), for the graphics of the control; `None`: not known.
    pub stock: Option<[[f64; 3]; 2]>,
    /// Unit of every length and feed the script sees (`mm`, `inch`).
    pub unit: NcUnit,
    /// Machine Z of the retracts [G53].
    pub retract_z: f64,
    pub rotary_axis: Option<String>,
    pub clamp: String,
    pub unclamp: String,
    pub sections: Vec<SectionInfo>,
    /// The word of a tool change (`M6`, or the machine's own M-code: the
    /// `raw` of every M6 tool change carries it).
    pub tool_change_code: String,
    /// The settings of the script chosen for this machine.
    pub options: Options,
}

/// The checked program `canonical` written by `script`, read back and
/// compared.
pub fn post(script: &Script, canonical: &str, info: &ProgramInfo) -> Result<String, String> {
    let name = &script.description;
    let inches = info.unit == NcUnit::Inch;
    let table = script.caps.comp_table();
    let own;
    let canonical = if table {
        own = crate::cam::cutter_comp::for_table(canonical)?;
        own.as_str()
    } else {
        canonical
    };
    let converted = if inches { Some(units::to_inches(canonical, &info.clamp, &info.unclamp)?) } else { None };
    let mut ev = events::parse(converted.as_deref().unwrap_or(canonical), &info.clamp, &info.unclamp)?;
    // An own M-code for the tool change: written instead of M6, read back
    // as one.
    let code = info.tool_change_code.trim().to_uppercase();
    let alias = match crate::cam::tool_library::m6_code_number(&code)? {
        6 => None,
        n => Some(n),
    };
    if alias.is_some() {
        for e in &mut ev {
            if let events::Event::ToolChange { manual: false, raw, .. } = e {
                *raw = raw.split_whitespace().map(|w| if w.eq_ignore_ascii_case("M6") { code.as_str() } else { w }).collect::<Vec<_>>().join(" ");
            }
        }
    }
    let mut seen = info.clone();
    seen.options = script.properties.iter().map(|p| (p.id.clone(), p.chosen(&info.options))).collect();
    if inches {
        seen.retract_z /= units::MM_PER_INCH;
        for v in seen.stock.iter_mut().flatten().flatten() {
            *v /= units::MM_PER_INCH;
        }
        for t in seen.sections.iter_mut().filter_map(|s| s.tool.as_mut()) {
            t.diameter /= units::MM_PER_INCH;
        }
    }
    let program = serde_json::to_string(&seen).map_err(|e| e.to_string())?;
    let events = serde_json::to_string(&ev).map_err(|e| e.to_string())?;
    let o = engine::run(&script.source, &program, &events).map_err(|e| t!("nc_post.script_error", name = name, e = e))?;
    if let Some(r) = o.refused {
        return Err(t!("nc_post.refused", name = name, r = r));
    }
    if let Some(e) = o.error {
        return Err(t!("nc_post.script_error", name = name, e = e));
    }
    if let Some(m) = o.missing {
        return Err(t!("nc_post.no_handler", name = name, event = m));
    }
    let out = o.out.unwrap_or_default();
    if script.caps.max_line_length > 0 {
        if let Some((n, l)) = out.lines().enumerate().find(|(_, l)| l.len() > script.caps.max_line_length) {
            return Err(t!("nc_post.line_too_long", name = name, line = n + 1, n = l.len(), max = script.caps.max_line_length));
        }
    }
    let letter = info.rotary_axis.as_deref().and_then(|a| a.chars().next()).unwrap_or('A');
    if script.caps.decimal_point {
        if let Some((line, word)) = without_point(&out, letter) {
            return Err(t!("nc_post.no_decimal_point", name = name, line = line, word = word));
        }
    }
    let mut want = reader::read(canonical, &info.clamp, &info.unclamp, letter).map_err(|e| t!("nc_post.canonical_unread", e = e))?;
    if table {
        reader::comp_on_the_move(&mut want);
    }
    let dialect = reader::Dialect { m6_alias: alias, dwell_ms: script.caps.dwell_milliseconds, control: script.caps.control() };
    let heidenhain = script.caps.control() == Control::Heidenhain;
    let read = if heidenhain { klartext::read(&out) } else { reader::read_with(&out, &info.clamp, &info.unclamp, letter, dialect) };
    let mut got = read.map_err(|e| t!("nc_post.output_unread", name = name, e = e))?;
    if script.caps.control() != Control::Common {
        got = reader::without_additions(&want, got, &out);
    }
    if heidenhain {
        // FMAX has no feed of its own to compare; NaN: no feed counts as rapid.
        reader::rapids_at_feed(&want, &mut got, f64::NAN);
    } else if script.caps.rapid_feed > 0.0 {
        reader::rapids_at_feed(&want, &mut got, script.caps.rapid_feed);
    }
    if let Some(line) = reader::compare(&want, &got) {
        return Err(t!("nc_post.differs", name = name, line = line));
    }
    Ok(out)
}

/// The first length or feed word of `text` written without a decimal
/// point: its line and the word.
fn without_point(text: &str, rotary: char) -> Option<(usize, String)> {
    for (n, l) in text.lines().enumerate() {
        let mut code = String::new();
        let mut depth = 0usize;
        for c in l.chars() {
            match c {
                ';' if depth == 0 => break,
                '(' => depth += 1,
                ')' if depth > 0 => depth -= 1,
                _ if depth == 0 => code.push(c.to_ascii_uppercase()),
                _ => {}
            }
        }
        let t = code.trim();
        let t = t.strip_prefix('/').unwrap_or(t);
        if t.starts_with(['%', 'O']) || t.contains(['#', '[']) {
            continue;
        }
        let chars: Vec<char> = t.chars().filter(|c| !c.is_whitespace()).collect();
        // The Q of a Fanuc's contour control is a switch, no length.
        let flat: String = chars.iter().collect();
        let block = flat.strip_prefix('N').map_or(flat.as_str(), |f| f.trim_start_matches(|c: char| c.is_ascii_digit()));
        if matches!(block, "G05.1Q0" | "G05.1Q1") {
            continue;
        }
        let mut i = 0;
        while i < chars.len() {
            let c = chars[i];
            i += 1;
            let s = i;
            while i < chars.len() && (chars[i].is_ascii_digit() || matches!(chars[i], '.' | '-' | '+')) {
                i += 1;
            }
            let num: String = chars[s..i].iter().collect();
            if ("XYZIJKRQF".contains(c) || c == rotary) && !num.contains('.') {
                return Some((n + 1, format!("{c}{num}")));
            }
        }
    }
    None
}

#[cfg(test)]
mod tests;

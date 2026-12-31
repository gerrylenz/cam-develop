//! Languages of the user interface (2026-12-07).
//!
//! Every text the program shows has a key, e.g. `toolbar.open_step`. The
//! texts are in one file per language, `lang/<code>.toml`, built into the
//! binary; files in the language folder of the data folder replace them or
//! add languages ([`lang_dir`], read at start and at every switch). In code:
//!
//! ```ignore
//! ui.label(t!("toolbar.open_step"));                    // &'static str
//! ui.label(t!("plan.tools_missing", n = count));        // String, {n} filled in
//! ```
//!
//! A key the current language lacks falls back to German, then to the key
//! itself (and a test fails, see `tests`). The language comes from
//! `CAM_DEVELOP_LANG`, else the setting saved in the data folder, else the
//! system language (`LANG`); German is the default. Tests run in German.

use std::collections::{BTreeSet, HashMap};
use std::path::{Path, PathBuf};
use std::sync::OnceLock;
use std::sync::atomic::{AtomicPtr, AtomicU8, Ordering};

/// A language: German and English are built in, others come from files in
/// the language folder ([`lang_dir`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Lang(u8);

#[allow(non_upper_case_globals)]
impl Lang {
    pub const De: Lang = Lang(0);
    pub const En: Lang = Lang(1);
    /// The languages built into the program.
    pub const BUILT_IN: [Lang; 2] = [Lang::De, Lang::En];

    /// Every language there is: the built-in ones, then those from files.
    pub fn all() -> Vec<Lang> {
        (0..registry().langs.len()).map(|i| Lang(i as u8)).collect()
    }

    /// ISO 639 code, also the file name in the language folder.
    pub fn code(self) -> &'static str {
        entry(self).code
    }

    /// The language's own name (shown in the language choice): its text
    /// `lang.native_name`.
    pub fn native_name(self) -> &'static str {
        entry(self).name
    }

    pub fn from_code(code: &str) -> Option<Lang> {
        let code = code.trim().to_ascii_lowercase();
        let base = code.split(|c: char| c == '_' || c == '-' || c == '.').next().unwrap_or("");
        Lang::all().into_iter().find(|l| l.code() == base)
    }

    /// The built-in file of a built-in language.
    fn source(self) -> &'static str {
        if self == Lang::En { include_str!("../../lang/en.toml") } else { include_str!("../../lang/de.toml") }
    }
}

static CURRENT: AtomicU8 = AtomicU8::new(0);

/// The language texts are shown in.
pub fn lang() -> Lang {
    Lang(CURRENT.load(Ordering::Relaxed))
}

/// Switch the language (takes effect from the next frame).
pub fn set_lang(lang: Lang) {
    let i = if (lang.0 as usize) < registry().langs.len() { lang.0 } else { 0 };
    CURRENT.store(i, Ordering::Relaxed);
}

/// Reload the language files, then switch to `lang` (by its code: the
/// files may have changed). Returns the language now shown.
pub fn switch(lang: Lang) -> Lang {
    let code = lang.code();
    reload();
    let now = Lang::from_code(code).unwrap_or(Lang::De);
    set_lang(now);
    now
}

/// Pick the language at startup: `CAM_DEVELOP_LANG`, the saved choice, the
/// system language, German.
pub fn init() {
    let env = |k: &str| std::env::var(k).ok().filter(|v| !v.is_empty());
    let pick = env("CAM_DEVELOP_LANG")
        .and_then(|v| Lang::from_code(&v))
        .or_else(saved)
        .or_else(|| {
            ["LC_ALL", "LC_MESSAGES", "LANG"]
                .into_iter()
                .find_map(env)
                .and_then(|v| Lang::from_code(&v))
        })
        .unwrap_or(Lang::De);
    set_lang(pick);
}

fn settings_file() -> Option<PathBuf> {
    Some(crate::cam::tool_library::data_dir()?.join("language"))
}

fn saved() -> Option<Lang> {
    Lang::from_code(&std::fs::read_to_string(settings_file()?).ok()?)
}

/// Remember the user's choice for the next start.
pub fn save(lang: Lang) -> std::io::Result<()> {
    let Some(path) = settings_file() else { return Ok(()) };
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    std::fs::write(path, format!("{}\n", lang.code()))
}

/// The language folder: `lang` in the data folder. A file `<code>.toml`
/// there replaces the built-in texts it names (the others stay); a file
/// with a new code adds a language, its missing texts in English. Tests
/// read no folder.
pub fn lang_dir() -> Option<PathBuf> {
    if cfg!(test) {
        return None;
    }
    Some(crate::app::appdata::app_dir()?.join(crate::app::appdata::LANG))
}

/// Write the built-in files into `templates` of the language folder, as
/// the start of an own file. Returns that folder.
pub fn save_templates() -> Result<PathBuf, String> {
    let dir = lang_dir().ok_or_else(|| tr("lang.no_folder").to_string())?.join("templates");
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    for l in Lang::BUILT_IN {
        std::fs::write(dir.join(format!("{}.toml", l.code())), l.source()).map_err(|e| e.to_string())?;
    }
    Ok(dir)
}

pub(crate) type Table = HashMap<String, &'static str>;

/// One language: code, name, texts.
pub(crate) struct Entry {
    code: &'static str,
    name: &'static str,
    table: &'static Table,
}

/// What became of one file of the language folder.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FileReport {
    pub file: String,
    /// Texts taken over.
    pub used: usize,
    /// Keys the program does not know (left out).
    pub unknown: usize,
    /// Texts whose placeholders differ from the program's (left out).
    pub bad_placeholders: usize,
    /// Not read: the reason.
    pub error: Option<String>,
    /// Not read: the file name is no language code.
    pub bad_name: bool,
}

/// The languages and what the files gave.
pub(crate) struct Registry {
    langs: Vec<Entry>,
    pub(crate) files: Vec<FileReport>,
}

static REGISTRY: AtomicPtr<Registry> = AtomicPtr::new(std::ptr::null_mut());

fn registry() -> &'static Registry {
    let p = REGISTRY.load(Ordering::Acquire);
    if !p.is_null() {
        // SAFETY: only leaked (never freed) registries are stored.
        return unsafe { &*p };
    }
    let new = Box::into_raw(Box::new(load(lang_dir().as_deref())));
    match REGISTRY.compare_exchange(std::ptr::null_mut(), new, Ordering::AcqRel, Ordering::Acquire) {
        // SAFETY: as above; the loser of a race is leaked, not freed.
        Ok(_) => unsafe { &*new },
        Err(won) => unsafe { &*won },
    }
}

/// Read the language folder again (texts change from the next frame).
pub fn reload() {
    let new = Box::into_raw(Box::new(load(lang_dir().as_deref())));
    // The former registry stays allocated: texts handed out live on.
    REGISTRY.store(new, Ordering::Release);
    if (lang().0 as usize) >= registry().langs.len() {
        set_lang(Lang::De);
    }
}

/// What the files of the language folder gave at the last load.
pub fn file_reports() -> Vec<FileReport> {
    registry().files.clone()
}

fn entry(lang: Lang) -> &'static Entry {
    let r = registry();
    r.langs.get(lang.0 as usize).unwrap_or(&r.langs[0])
}

/// The built-in texts of German and English.
fn built_in() -> &'static [Table; 2] {
    static TABLES: OnceLock<[Table; 2]> = OnceLock::new();
    // No `code()` here: it needs the registry, which is built from these.
    TABLES.get_or_init(|| [parse(Lang::De.source(), "de"), parse(Lang::En.source(), "en")])
}

/// The languages: the built-in ones, each overlaid by its file in `dir`,
/// then the new languages of `dir` (by code), over English.
pub(crate) fn load(dir: Option<&Path>) -> Registry {
    let base = built_in();
    let name_of = |t: &Table, code: &str| -> &'static str {
        t.get("lang.native_name").copied().unwrap_or_else(|| Box::leak(code.to_uppercase().into_boxed_str()))
    };
    let mut langs: Vec<Entry> = Lang::BUILT_IN
        .iter()
        .zip(base.iter())
        .map(|(l, t)| {
            let code = if *l == Lang::En { "en" } else { "de" };
            Entry { code, name: name_of(t, code), table: t }
        })
        .collect();
    let mut files = Vec::new();
    let mut paths: Vec<PathBuf> = dir
        .and_then(|d| std::fs::read_dir(d).ok())
        .map(|rd| rd.flatten().map(|e| e.path()).filter(|p| p.is_file() && p.extension().is_some_and(|x| x == "toml")).collect())
        .unwrap_or_default();
    paths.sort();
    for path in paths {
        let file = path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        let mut report = FileReport { file, used: 0, unknown: 0, bad_placeholders: 0, error: None, bad_name: false };
        let code = path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
        if !(2..=3).contains(&code.len()) || !code.bytes().all(|b| b.is_ascii_lowercase()) {
            // No `tr` here: this may run while the texts are being loaded.
            report.bad_name = true;
            files.push(report);
            continue;
        }
        let own = match std::fs::read_to_string(&path).map_err(|e| e.to_string()).and_then(|s| parse_owned(&s)) {
            Ok(t) => t,
            Err(e) => {
                report.error = Some(e);
                files.push(report);
                continue;
            }
        };
        let at = langs.iter().position(|e| e.code == code);
        let under: &Table = match at {
            Some(i) => langs[i].table,
            None => &base[1],
        };
        let mut table = under.clone();
        for (k, v) in own {
            match under.get(&k) {
                None => report.unknown += 1,
                Some(b) if placeholders(b) != placeholders(&v) => report.bad_placeholders += 1,
                Some(_) => {
                    table.insert(k, Box::leak(v.into_boxed_str()));
                    report.used += 1;
                }
            }
        }
        let table: &'static Table = Box::leak(Box::new(table));
        let code: &'static str = Box::leak(code.into_boxed_str());
        // A new language without its own name shows its code.
        let name = match at {
            Some(_) => name_of(table, code),
            None if table.get("lang.native_name") == base[1].get("lang.native_name") => Box::leak(code.to_uppercase().into_boxed_str()),
            None => name_of(table, code),
        };
        match at {
            Some(i) => langs[i] = Entry { code, name, table },
            None if langs.len() < u8::MAX as usize => langs.push(Entry { code, name, table }),
            None => {}
        }
        files.push(report);
    }
    Registry { langs, files }
}

/// The `{name}` placeholders of a text.
pub(crate) fn placeholders(s: &str) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    let s = s.replace("{{", "").replace("}}", "");
    let mut rest = s.as_str();
    while let Some(i) = rest.find('{') {
        let Some(end) = rest[i..].find('}') else { break };
        out.insert(rest[i + 1..i + end].to_string());
        rest = &rest[i + end + 1..];
    }
    out
}

/// All texts of a language, keys flattened (`[a.b] c = ".."` → `a.b.c`).
pub(crate) fn table(lang: Lang) -> &'static Table {
    entry(lang).table
}

#[cfg(test)]
pub(crate) fn table_in(reg: &Registry, code: &str) -> Option<(&'static str, &'static Table)> {
    reg.langs.iter().find(|e| e.code == code).map(|e| (e.name, e.table))
}

fn parse(src: &str, code: &str) -> Table {
    let mut out = Table::new();
    match src.parse::<toml::Table>() {
        Ok(t) => flatten("", &t, &mut |k, v| {
            out.insert(k, Box::leak(v.into_boxed_str()));
        }),
        Err(e) => eprintln!("cam-develop: lang/{code}.toml: {e}"),
    }
    out
}

/// A language file of the folder, keys flattened.
fn parse_owned(src: &str) -> Result<HashMap<String, String>, String> {
    let t = src.parse::<toml::Table>().map_err(|e| e.to_string())?;
    let mut out = HashMap::new();
    flatten("", &t, &mut |k, v| {
        out.insert(k, v);
    });
    Ok(out)
}

fn flatten(prefix: &str, t: &toml::Table, out: &mut dyn FnMut(String, String)) {
    for (k, v) in t {
        let key = if prefix.is_empty() { k.clone() } else { format!("{prefix}.{k}") };
        match v {
            toml::Value::String(s) => out(key, s.clone()),
            toml::Value::Table(sub) => flatten(&key, sub, out),
            _ => eprintln!("cam-develop: language key {key} is not text"),
        }
    }
}

/// The text for `key` in the current language, its lengths in the unit
/// shown ([`units`]).
pub fn tr(key: &str) -> &'static str {
    shown(tr_mm(key))
}

/// A text of the tables with its lengths in the unit shown (kept once
/// converted: the texts live as long as the program).
fn shown(s: &'static str) -> &'static str {
    if units::unit() == units::Unit::Mm {
        return s;
    }
    static DONE: std::sync::Mutex<Option<HashMap<(usize, usize), &'static str>>> = std::sync::Mutex::new(None);
    let Ok(mut done) = DONE.lock() else { return s };
    *done.get_or_insert_with(HashMap::new).entry((s.as_ptr() as usize, s.len())).or_insert_with(|| match units::text_in(s, units::Unit::Inch) {
        std::borrow::Cow::Borrowed(b) => b,
        std::borrow::Cow::Owned(o) => Box::leak(o.into_boxed_str()),
    })
}

static LASER: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

#[cfg(test)]
thread_local! {
    /// Tests run side by side: each test thread its own process.
    static TEST_LASER: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// The texts speak of the laser: a key `x` is looked up as `laser.x` first
/// (the laser goes the plasma cutter's way, only the words differ).
pub fn laser() -> bool {
    #[cfg(test)]
    return TEST_LASER.with(|l| l.get());
    #[cfg(not(test))]
    LASER.load(Ordering::Relaxed)
}

/// Set with the machine's process.
pub fn set_laser(on: bool) {
    #[cfg(test)]
    TEST_LASER.with(|l| l.set(on));
    LASER.store(on, Ordering::Relaxed);
}

/// `f` with the texts of the laser (`on`) or without them.
pub fn with_laser<R>(on: bool, f: impl FnOnce() -> R) -> R {
    let was = laser();
    set_laser(on);
    let r = f();
    set_laser(was);
    r
}

/// `key`'s text for the laser, where it differs.
fn laser_text(key: &str) -> Option<&'static str> {
    if !laser() {
        return None;
    }
    let key = format!("laser.{key}");
    table(lang()).get(&key).or_else(|| table(Lang::De).get(&key)).copied()
}

fn tr_mm(key: &str) -> &'static str {
    if let Some(s) = laser_text(key) {
        return s;
    }
    if let Some(s) = table(lang()).get(key) {
        return s;
    }
    if let Some(s) = table(Lang::De).get(key) {
        return s;
    }
    missing(key)
}

/// `key`'s text, or `None` when no language has one (an optional variant).
pub fn tr_opt(key: &str) -> Option<&'static str> {
    laser_text(key).or_else(|| table(lang()).get(key).copied()).or_else(|| table(Lang::De).get(key).copied()).map(shown)
}

/// Whether the current language (or German) has a text for `key`.
#[cfg(test)]
pub fn has(key: &str) -> bool {
    table(lang()).contains_key(key) || table(Lang::De).contains_key(key)
}

/// The fixed start of `key`'s text in every language (up to the first
/// placeholder). For texts that code recognizes again later.
fn prefixes(key: &str) -> impl Iterator<Item = &'static str> + '_ {
    Lang::all().into_iter().filter_map(move |l| {
        let text = table(l).get(key)?;
        let head = &text[..text.find('{').unwrap_or(text.len())];
        (!head.is_empty()).then_some(head)
    })
}

/// `text` begins like `key`'s text in any language (up to its first
/// placeholder), e.g. a note made before the language was switched.
pub fn starts_with_key(text: &str, key: &str) -> bool {
    prefixes(key).any(|p| text.starts_with(p))
}

/// `text` contains `key`'s text (up to its first placeholder) in any
/// language.
pub fn contains_key(text: &str, key: &str) -> bool {
    prefixes(key).any(|p| text.contains(p))
}

#[cold]
fn missing(key: &str) -> &'static str {
    static SEEN: std::sync::Mutex<Vec<String>> = std::sync::Mutex::new(Vec::new());
    if let Ok(mut seen) = SEEN.lock() {
        if !seen.iter().any(|k| k == key) {
            eprintln!("cam-develop: no text for language key {key}");
            seen.push(key.to_string());
        }
    }
    Box::leak(key.to_string().into_boxed_str())
}

/// `text` with every `{name}` replaced by its value. `{{` and `}}` give a
/// single brace.
pub fn fill(text: &str, args: &[(&str, &dyn std::fmt::Display)]) -> String {
    let mut out = String::with_capacity(text.len() + 16);
    let mut rest = text;
    while let Some(i) = rest.find(['{', '}']) {
        out.push_str(&rest[..i]);
        let tail = &rest[i..];
        if tail.starts_with("{{") || tail.starts_with("}}") {
            out.push_str(&tail[..1]);
            rest = &tail[2..];
            continue;
        }
        if tail.starts_with('{') {
            if let Some(end) = tail.find('}') {
                let name = &tail[1..end];
                if let Some((_, v)) = args.iter().find(|(n, _)| *n == name) {
                    use std::fmt::Write;
                    let _ = write!(out, "{v}");
                    rest = &tail[end + 1..];
                    continue;
                }
            }
        }
        out.push_str(&tail[..1]);
        rest = &tail[1..];
    }
    out.push_str(rest);
    match units::text(&out) {
        std::borrow::Cow::Owned(o) => o,
        std::borrow::Cow::Borrowed(_) => out,
    }
}

/// Text in the current language: `t!("key")` gives `&'static str`;
/// `t!("key", name = value, ..)` gives a `String` with `{name}` filled in.
macro_rules! t {
    ($key:literal) => {
        $crate::i18n::tr($key)
    };
    ($key:literal, $($name:ident = $value:expr),+ $(,)?) => {
        $crate::i18n::fill(
            $crate::i18n::tr($key),
            &[$((stringify!($name), &$value as &dyn ::std::fmt::Display)),+],
        )
    };
}

#[cfg(test)]
mod tests;
pub mod units;

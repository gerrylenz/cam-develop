//! Languages of the user interface (2026-12-07).
//!
//! Every text the program shows has a key, e.g. `toolbar.open_step`. The
//! texts are in one file per language, `lang/<code>.toml`, built into the
//! binary. In code:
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

use std::collections::HashMap;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicU8, Ordering};

/// A language with a file in `lang/`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum Lang {
    De,
    En,
}

impl Lang {
    pub const ALL: [Lang; 2] = [Lang::De, Lang::En];

    /// ISO 639-1 code, also the file name in `lang/`.
    pub fn code(self) -> &'static str {
        match self {
            Lang::De => "de",
            Lang::En => "en",
        }
    }

    /// The language's own name (shown in the language choice).
    pub fn native_name(self) -> &'static str {
        match self {
            Lang::De => "Deutsch",
            Lang::En => "English",
        }
    }

    pub fn from_code(code: &str) -> Option<Lang> {
        let code = code.trim().to_ascii_lowercase();
        let base = code.split(|c: char| c == '_' || c == '-' || c == '.').next().unwrap_or("");
        Lang::ALL.into_iter().find(|l| l.code() == base)
    }

    fn source(self) -> &'static str {
        match self {
            Lang::De => include_str!("../../lang/de.toml"),
            Lang::En => include_str!("../../lang/en.toml"),
        }
    }
}

static CURRENT: AtomicU8 = AtomicU8::new(0);

/// The language texts are shown in.
pub fn lang() -> Lang {
    Lang::ALL[CURRENT.load(Ordering::Relaxed) as usize]
}

/// Switch the language (takes effect from the next frame).
pub fn set_lang(lang: Lang) {
    let i = Lang::ALL.iter().position(|l| *l == lang).unwrap_or(0);
    CURRENT.store(i as u8, Ordering::Relaxed);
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

fn settings_file() -> Option<std::path::PathBuf> {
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

pub(crate) type Table = HashMap<String, &'static str>;

/// All texts of a language, keys flattened (`[a.b] c = ".."` → `a.b.c`).
pub(crate) fn table(lang: Lang) -> &'static Table {
    static TABLES: OnceLock<Vec<Table>> = OnceLock::new();
    let tables = TABLES.get_or_init(|| Lang::ALL.iter().map(|l| parse(l.source(), l.code())).collect());
    &tables[Lang::ALL.iter().position(|l| *l == lang).unwrap_or(0)]
}

fn parse(src: &str, code: &str) -> Table {
    let mut out = Table::new();
    match src.parse::<toml::Table>() {
        Ok(t) => flatten("", &t, &mut out),
        Err(e) => eprintln!("cam-develop: lang/{code}.toml: {e}"),
    }
    out
}

fn flatten(prefix: &str, t: &toml::Table, out: &mut Table) {
    for (k, v) in t {
        let key = if prefix.is_empty() { k.clone() } else { format!("{prefix}.{k}") };
        match v {
            toml::Value::String(s) => {
                out.insert(key, Box::leak(s.clone().into_boxed_str()));
            }
            toml::Value::Table(sub) => flatten(&key, sub, out),
            _ => eprintln!("cam-develop: language key {key} is not text"),
        }
    }
}

/// The text for `key` in the current language.
pub fn tr(key: &str) -> &'static str {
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
    table(lang()).get(key).or_else(|| table(Lang::De).get(key)).map(|s| &**s)
}

/// Whether the current language (or German) has a text for `key`.
#[cfg(test)]
pub fn has(key: &str) -> bool {
    table(lang()).contains_key(key) || table(Lang::De).contains_key(key)
}

/// The fixed start of `key`'s text in every language (up to the first
/// placeholder). For texts that code recognizes again later.
fn prefixes(key: &str) -> impl Iterator<Item = &'static str> + '_ {
    Lang::ALL.into_iter().filter_map(move |l| {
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
    out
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

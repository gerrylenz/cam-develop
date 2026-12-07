use super::*;
use std::collections::BTreeSet;

fn placeholders(s: &str) -> BTreeSet<String> {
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

#[test]
fn i18n_every_language_has_the_same_keys_and_placeholders() {
    let de = table(Lang::De);
    assert!(!de.is_empty());
    for lang in Lang::ALL {
        let other = table(lang);
        let missing: Vec<_> = de.keys().filter(|k| !other.contains_key(*k)).collect();
        let extra: Vec<_> = other.keys().filter(|k| !de.contains_key(*k)).collect();
        assert!(missing.is_empty(), "lang/{}.toml fehlt: {missing:?}", lang.code());
        assert!(extra.is_empty(), "lang/{}.toml hat zusätzlich: {extra:?}", lang.code());
        for (k, v) in de {
            assert_eq!(placeholders(v), placeholders(other[k]), "Platzhalter von {k} in lang/{}.toml", lang.code());
        }
    }
}

/// Every `t!("key"…)` in the source has a text.
#[test]
fn i18n_every_key_in_the_source_exists() {
    let de = table(Lang::De);
    let mut missing = BTreeSet::new();
    let mut stack = vec![std::path::PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/src"))];
    while let Some(dir) = stack.pop() {
        for e in std::fs::read_dir(&dir).unwrap().flatten() {
            let p = e.path();
            if p.is_dir() {
                stack.push(p);
                continue;
            }
            if p.extension().is_none_or(|x| x != "rs") || p.parent().is_some_and(|d| d.ends_with("i18n")) {
                continue;
            }
            let src = std::fs::read_to_string(&p).unwrap();
            let mut rest = src.as_str();
            while let Some(i) = rest.find("t!(\"") {
                let before = rest[..i].chars().last();
                rest = &rest[i + 4..];
                if before.is_some_and(|c| c.is_alphanumeric() || c == '_') {
                    continue;
                }
                let key = &rest[..rest.find('"').unwrap()];
                if !de.contains_key(key) {
                    missing.insert(format!("{key} ({})", p.display()));
                }
            }
        }
    }
    assert!(missing.is_empty(), "Schlüssel ohne Text in lang/de.toml: {missing:#?}");
}

#[test]
fn i18n_fill_replaces_named_placeholders() {
    let n = 3;
    assert_eq!(fill("{n} von {m} {{x}}", &[("n", &n), ("m", &"vier")]), "3 von vier {x}");
    assert_eq!(fill("{unbekannt}", &[]), "{unbekannt}");
}

#[test]
fn i18n_language_codes_from_the_environment() {
    assert_eq!(Lang::from_code("de_DE.UTF-8"), Some(Lang::De));
    assert_eq!(Lang::from_code("en_US"), Some(Lang::En));
    assert_eq!(Lang::from_code("EN"), Some(Lang::En));
    assert_eq!(Lang::from_code("fr_FR"), None);
}

#[test]
fn i18n_text_recognized_in_every_language() {
    assert!(starts_with_key("Sprache: English", "lang.changed"));
    assert!(starts_with_key("Language: Deutsch", "lang.changed"));
    assert!(!starts_with_key("Sprachen", "lang.changed"));
    assert!(contains_key("x · Sprache nicht gespeichert: e", "lang.not_saved"));
}

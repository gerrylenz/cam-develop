use super::*;
use std::collections::BTreeSet;

#[test]
fn i18n_every_language_has_the_same_keys_and_placeholders() {
    let de = table(Lang::De);
    assert!(!de.is_empty());
    for lang in Lang::all() {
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

/// Files of the language folder: an own text replaces the built-in one,
/// unknown keys and texts with other placeholders are left out, a new code
/// adds a language over English, a file without a code is not read.
#[test]
fn i18n_language_folder_overlays_and_adds() {
    let dir = std::env::temp_dir().join(format!("cam-develop-lang-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(
        dir.join("de.toml"),
        "[lang]\nname = \"Meine Sprache\"\nchanged = \"Sprache gewechselt\"\ngone = \"alt\"\n",
    )
    .unwrap();
    std::fs::write(dir.join("fr.toml"), "[lang]\nnative_name = \"Français\"\nname = \"Langue\"\n").unwrap();
    std::fs::write(dir.join("xx.toml"), "[lang\nname = ").unwrap();
    std::fs::write(dir.join("Notes.toml"), "").unwrap();
    let reg = load(Some(&dir));
    let _ = std::fs::remove_dir_all(&dir);

    let (_, de) = table_in(&reg, "de").unwrap();
    assert_eq!(de["lang.name"], "Meine Sprache", "own text replaces");
    assert_eq!(de["lang.changed"], "Sprache: {lang}", "other placeholders: built-in text stays");
    assert_eq!(de["common.ok"], "OK", "texts the file lacks stay");
    let (name, fr) = table_in(&reg, "fr").unwrap();
    assert_eq!(name, "Français");
    assert_eq!(fr["lang.name"], "Langue");
    assert_eq!(fr["common.cancel"], "Cancel", "a new language falls back to English");
    assert!(table_in(&reg, "xx").is_none(), "an unreadable file adds nothing");

    let by = |f: &str| reg.files.iter().find(|r| r.file == f).unwrap().clone();
    assert_eq!((by("de.toml").used, by("de.toml").unknown, by("de.toml").bad_placeholders), (1, 1, 1));
    assert_eq!(by("fr.toml").used, 2);
    assert!(by("xx.toml").error.is_some());
    assert!(by("Notes.toml").bad_name, "not a language code");
}

/// The laser's words: every `laser.x` replaces a text `x` with the same
/// placeholders, is looked up only while the laser is on, and names neither
/// plasma nor a torch.
#[test]
fn i18n_the_laser_has_its_own_words() {
    for lang in Lang::BUILT_IN {
        let t = table(lang);
        let own: Vec<_> = t.iter().filter_map(|(k, v)| Some((k.strip_prefix("laser.")?, *v))).collect();
        assert!(own.len() > 40, "{}", own.len());
        for (k, v) in own {
            let base = t.get(k).unwrap_or_else(|| panic!("laser.{k} replaces nothing"));
            assert_eq!(placeholders(base), placeholders(v), "{k}");
            let words = v.replace("QtPlasmaC", "").replace("plasmac.", "").to_lowercase();
            for no in ["plasma", "brenner", "torch", "laserc", "lichtbogen"] {
                assert!(!words.contains(no), "{no} in laser.{k}: {v}");
            }
        }
    }
    assert_eq!(tr("operations.kind.plasma"), "Plasmaschneiden");
    assert_eq!(with_laser(true, || tr("operations.kind.plasma")), "Laserschneiden");
    assert_eq!(with_laser(true, || tr("plasma.process_plasma")), "Plasmaschneiden", "the tile of the other process");
    assert_eq!(tr("operations.kind.plasma"), "Plasmaschneiden");
}

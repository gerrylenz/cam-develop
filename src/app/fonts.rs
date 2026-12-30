//! The fonts lettering can be written in: those built in (one of outlines,
//! the others of single lines), and those installed on the computer.

use crate::cam::line_font::LineFont;
use std::collections::BTreeMap;
use std::io::{Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

/// One face of a family („Bold“).
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Style {
    pub name: String,
    /// None: the font built in.
    pub file: Option<PathBuf>,
    /// The face within a collection.
    pub index: u32,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Family {
    pub name: String,
    /// Letters of single lines, for engraving.
    pub lines: bool,
    pub styles: Vec<Found>,
}

/// A style, and what can be written in it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Found {
    pub style: Style,
    /// The characters with an outline: first and last of each run.
    letters: Vec<(u32, u32)>,
    /// Digits, and no letters of any script.
    pub only_digits: bool,
}

impl Found {
    fn new(style: Style, letters: Vec<(u32, u32)>) -> Self {
        let mut f = Self { style, letters, only_digits: false };
        let letter = |r: &(u32, u32)| (r.0..=r.1).filter_map(char::from_u32).any(char::is_alphabetic);
        f.only_digits = ('0'..='9').all(|c| f.has(c)) && !f.letters.iter().any(letter);
        f
    }

    fn has(&self, c: char) -> bool {
        let c = c as u32;
        let i = self.letters.partition_point(|r| r.1 < c);
        self.letters.get(i).is_some_and(|r| r.0 <= c)
    }

    /// Every character of `text` can be written (without one: the Latin
    /// letters).
    pub fn writes(&self, text: &str) -> bool {
        let seen = |c: &char| !c.is_whitespace() && !c.is_control();
        if text.chars().any(|c| seen(&c)) { text.chars().filter(seen).all(|c| self.has(c)) } else { "AZaz".chars().all(|c| self.has(c)) }
    }
}

impl Family {
    /// The styles `text` can be written in.
    pub fn writing<'a>(&'a self, text: &'a str) -> impl Iterator<Item = &'a Style> {
        self.styles.iter().filter(move |s| s.writes(text)).map(|s| &s.style)
    }

    /// The styles to choose from for `text`: those, and the ones of digits
    /// only whatever it says.
    pub fn offered<'a>(&'a self, text: &'a str) -> impl Iterator<Item = &'a Style> {
        self.styles.iter().filter(move |s| s.only_digits || s.writes(text)).map(|s| &s.style)
    }

    pub fn only_digits(&self) -> bool {
        self.styles.iter().all(|s| s.only_digits)
    }
}

/// The characters a font's table `cmap` leads to a glyph.
fn letters(cmap: &[u8]) -> Vec<(u32, u32)> {
    let mut all: Vec<u32> = Vec::new();
    for t in ttf_parser::cmap::Table::parse(cmap).into_iter().flat_map(|t| t.subtables).filter(|t| t.is_unicode()) {
        t.codepoints(|c| {
            if t.glyph_index(c).is_some_and(|g| g.0 != 0) {
                all.push(c);
            }
        });
    }
    runs(all)
}

fn runs(mut all: Vec<u32>) -> Vec<(u32, u32)> {
    all.sort_unstable();
    let mut runs: Vec<(u32, u32)> = Vec::new();
    for c in all {
        match runs.last_mut() {
            Some(r) if c <= r.1 + 1 => r.1 = c,
            _ => runs.push((c, c)),
        }
    }
    runs
}

/// A font read, ready to be written in.
#[derive(Clone)]
pub struct Font {
    pub family: String,
    pub style: Style,
    pub data: Arc<Vec<u8>>,
}

impl std::fmt::Debug for Font {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} {}", self.family, self.style.name)
    }
}

const BUILT_IN: &str = "Ubuntu-Light";

macro_rules! line_font {
    ($f:literal) => {
        include_str!(concat!("../../assets/fonts/single_line/", $f, ".svg"))
    };
}

/// The fonts of single lines (family, style, SVG font); their sources and
/// licences are in assets/SOURCES.md.
const LINES: &[(&str, &str, &str)] = &[
    ("EMS Allure", "Regular", line_font!("EMSAllure")),
    ("EMS Capitol", "Regular", line_font!("EMSCapitol")),
    ("EMS Casual Hand", "Regular", line_font!("EMSCasualHand")),
    ("EMS Decorous Script", "Regular", line_font!("EMSDecorousScript")),
    ("EMS Delight", "Regular", line_font!("EMSDelight")),
    ("EMS Herculean", "Regular", line_font!("EMSHerculean")),
    ("EMS Nixish", "Regular", line_font!("EMSNixish")),
    ("EMS Nixish", "Italic", line_font!("EMSNixishItalic")),
    ("EMS Osmotron", "Regular", line_font!("EMSOsmotron")),
    ("EMS Readability", "Regular", line_font!("EMSReadability")),
    ("EMS Readability", "Italic", line_font!("EMSReadabilityItalic")),
    ("EMS Swiss", "Regular", line_font!("EMSSwiss")),
    ("EMS Tech", "Regular", line_font!("EMSTech")),
    ("Hershey Gothic German", "Regular", line_font!("HersheyGothGerman")),
    ("Hershey Sans", "Regular", line_font!("HersheySans1")),
    ("Hershey Script", "Regular", line_font!("HersheyScript1")),
    ("Hershey Serif", "Medium", line_font!("HersheySerifMed")),
    ("Relief SingleLine", "Regular", line_font!("ReliefSingleLine")),
    ("Twin Sans", "Regular", line_font!("TwinSans")),
];

pub fn built_in() -> Font {
    let data = eframe::egui::FontDefinitions::default().font_data.get(BUILT_IN).map(|d| d.font.to_vec()).unwrap_or_default();
    Font { family: "Ubuntu".into(), style: Style { name: "Light".into(), file: None, index: 0 }, data: Arc::new(data) }
}

pub fn load(family: &str, style: &Style) -> Result<Font, String> {
    let Some(file) = &style.file else {
        let line = LINES.iter().find(|l| l.0 == family && l.1 == style.name);
        return Ok(line.map_or_else(built_in, |l| Font { family: family.into(), style: style.clone(), data: Arc::new(l.2.as_bytes().to_vec()) }));
    };
    let data = std::fs::read(file).map_err(|e| t!("lettering.font_failed", e = e))?;
    if LineFont::is(&data) {
        LineFont::parse(&data).ok_or_else(|| t!("lettering.font_failed", e = "SVG"))?;
    } else {
        ttf_parser::Face::parse(&data, style.index).map_err(|e| t!("lettering.font_failed", e = e))?;
    }
    Ok(Font { family: family.into(), style: style.clone(), data: Arc::new(data) })
}

/// The program's own folder for fonts: those copied there need not be
/// installed. SVG fonts of single lines are read there, too.
pub fn own_folder() -> Option<PathBuf> {
    crate::cam::tool_library::data_dir().map(|d| d.join("fonts"))
}

/// Opens [`own_folder`] in the file manager; made if it is not there yet.
pub fn open_own_folder() -> Result<(), String> {
    let failed = |e: std::io::Error| t!("lettering.folder_failed", e = e);
    let dir = own_folder().ok_or_else(|| t!("lettering.folder_failed", e = "~"))?;
    std::fs::create_dir_all(&dir).map_err(failed)?;
    let with = if cfg!(windows) { "explorer" } else if cfg!(target_os = "macos") { "open" } else { "xdg-open" };
    // (Not with the libraries of the AppImage.)
    let mut child = std::process::Command::new(with).arg(&dir).env_remove("LD_LIBRARY_PATH").spawn().map_err(failed)?;
    std::thread::spawn(move || child.wait());
    Ok(())
}

/// What the search found, and the own folder as it was then.
#[derive(Default)]
struct Search {
    found: Option<Arc<Vec<Family>>>,
    own: Vec<(PathBuf, u64)>,
    looked: Option<std::time::Instant>,
    runs: bool,
}

/// Every font there is, by name. None while the first search still runs
/// beside the window. Fonts put into the own folder, or taken out of it,
/// are noticed within a second.
pub fn all() -> Option<Arc<Vec<Family>>> {
    static SEARCH: Mutex<Search> = Mutex::new(Search { found: None, own: Vec::new(), looked: None, runs: false });
    let mut s = SEARCH.lock().unwrap_or_else(|e| e.into_inner());
    if !s.runs && s.looked.is_none_or(|t| t.elapsed().as_secs_f32() > 1.0) {
        s.looked = Some(std::time::Instant::now());
        let own = own_folder().map(|d| listed(&d)).unwrap_or_default();
        if s.found.is_none() || own != s.own {
            s.own = own;
            s.runs = true;
            std::thread::spawn(|| {
                let found = std::panic::catch_unwind(|| find(&own_folder().into_iter().chain(folders()).collect::<Vec<_>>()));
                let mut s = SEARCH.lock().unwrap_or_else(|e| e.into_inner());
                s.found = Some(Arc::new(found.unwrap_or_else(|_| find(&[]))));
                s.runs = false;
            });
        }
    }
    s.found.clone()
}

/// The font files in `dir` with their sizes (one still being copied grows).
fn listed(dir: &Path) -> Vec<(PathBuf, u64)> {
    let mut files = Vec::new();
    collect(dir, 0, &mut files);
    files.sort();
    files.into_iter().map(|f| { let n = f.metadata().map_or(0, |m| m.len()); (f, n) }).collect()
}

/// Where the system and the user keep their fonts.
fn folders() -> Vec<PathBuf> {
    let var = |n: &str| std::env::var_os(n).filter(|v| !v.is_empty()).map(PathBuf::from);
    if cfg!(windows) {
        let own = var("LOCALAPPDATA").map(|d| d.join("Microsoft/Windows/Fonts"));
        return [Some(var("WINDIR").unwrap_or_else(|| "C:/Windows".into()).join("Fonts")), own].into_iter().flatten().collect();
    }
    let home = var("HOME");
    if cfg!(target_os = "macos") {
        let own = home.map(|h| h.join("Library/Fonts"));
        return [Some("/System/Library/Fonts".into()), Some("/Library/Fonts".into()), own].into_iter().flatten().collect();
    }
    let data = var("XDG_DATA_HOME").or_else(|| home.as_ref().map(|h| h.join(".local/share")));
    let own = [data.map(|d| d.join("fonts")), home.map(|h| h.join(".fonts"))];
    [Some("/usr/share/fonts".into()), Some("/usr/local/share/fonts".into())].into_iter().chain(own).flatten().collect()
}

/// The families in `folders`, with the font built in.
pub(crate) fn find(folders: &[PathBuf]) -> Vec<Family> {
    let mut files = Vec::new();
    for f in folders {
        let mut here = Vec::new();
        collect(f, 0, &mut here);
        here.sort();
        files.extend(here);
    }
    // By name without its case; the first of two files of one face counts.
    let mut all: BTreeMap<String, Family> = BTreeMap::new();
    let mut add = |family: String, style: Style, letters: Vec<(u32, u32)>, lines: bool| {
        let f = all.entry(family.to_lowercase()).or_insert_with(|| Family { name: family, lines, styles: Vec::new() });
        // An installed one of the same name: the one built in counts.
        if f.lines == lines && !f.styles.iter().any(|s| s.style.name == style.name) {
            f.styles.push(Found::new(style, letters));
        }
    };
    let own = built_in();
    let map = ttf_parser::RawFace::parse(&own.data, 0).ok().and_then(|f| f.table(ttf_parser::Tag::from_bytes(b"cmap"))).map(letters);
    add(own.family, own.style, map.unwrap_or_default(), false);
    for (family, style, svg) in LINES {
        let letters = LineFont::parse(svg.as_bytes()).map(|f| runs(f.characters().map(u32::from).collect())).unwrap_or_default();
        add(family.to_string(), Style { name: style.to_string(), file: None, index: 0 }, letters, true);
    }
    for file in files {
        if file.extension().is_some_and(|e| e.eq_ignore_ascii_case("svg")) {
            // (A drawing is none.)
            let font = std::fs::metadata(&file).ok().filter(|m| m.len() < 8 << 20).and_then(|_| std::fs::read(&file).ok()).filter(|d| LineFont::is(d));
            if let Some(f) = font.and_then(|d| LineFont::parse(&d)) {
                let name = f.family.clone().or_else(|| file.file_stem().and_then(|n| n.to_str()).map(String::from)).unwrap_or_default();
                let letters = runs(f.characters().map(u32::from).collect());
                add(name, Style { name: f.style.clone(), file: Some(file.clone()), index: 0 }, letters, true);
            }
            continue;
        }
        for (index, (family, style, letters)) in names(&file).unwrap_or_default().into_iter().enumerate() {
            // A leading dot: the system's own, not to be chosen.
            if !family.is_empty() && !family.starts_with('.') && !letters.is_empty() {
                add(family, Style { name: style, file: Some(file.clone()), index: index as u32 }, letters, false);
            }
        }
    }
    let mut all: Vec<Family> = all.into_values().collect();
    for f in &mut all {
        f.styles.sort_by(|a, b| (!plain(&a.style.name), &a.style.name).cmp(&(!plain(&b.style.name), &b.style.name)));
    }
    all
}

/// The face meant by the family's name alone.
fn plain(style: &str) -> bool {
    ["regular", "book", "roman", "normal", "standard"].contains(&style.to_lowercase().as_str())
}

fn collect(dir: &Path, depth: usize, out: &mut Vec<PathBuf>) {
    let Ok(entries) = std::fs::read_dir(dir) else { return };
    for p in entries.flatten().map(|e| e.path()) {
        if p.is_dir() {
            if depth < 6 {
                collect(&p, depth + 1, out);
            }
        } else if p.extension().and_then(|e| e.to_str()).is_some_and(|e| ["ttf", "otf", "ttc", "otc", "svg"].contains(&e.to_ascii_lowercase().as_str())) {
            out.push(p);
        }
    }
}

/// Family, style and characters of every face in `file`: only its tables of
/// them are read, not the (large) outlines. No characters: it has none, or
/// only pictures.
fn names(file: &Path) -> Option<Vec<(String, String, Vec<(u32, u32)>)>> {
    let mut f = std::fs::File::open(file).ok()?;
    let len = f.metadata().ok()?.len();
    let mut read = |at: u64, n: usize| -> Option<Vec<u8>> {
        if at.checked_add(n as u64)? > len {
            return None;
        }
        f.seek(SeekFrom::Start(at)).ok()?;
        let mut b = vec![0; n];
        f.read_exact(&mut b).ok()?;
        Some(b)
    };
    let u32_at = |b: &[u8], i: usize| u32::from_be_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
    let head = read(0, 12)?;
    let starts: Vec<u32> = if &head[..4] == b"ttcf" {
        let n = u32_at(&head, 8).min(256) as usize;
        let b = read(12, 4 * n)?;
        (0..n).map(|i| u32_at(&b, 4 * i)).collect()
    } else {
        vec![0]
    };
    let mut face = |start: u32| -> Option<(String, String, Vec<(u32, u32)>)> {
        let head = read(start as u64, 12)?;
        let n = u16::from_be_bytes([head[4], head[5]]) as usize;
        let tables = read(start as u64 + 12, 16 * n)?;
        let table = |name: &[u8]| tables.chunks_exact(16).find(|t| &t[..4] == name).map(|t| (u32_at(t, 8) as u64, u32_at(t, 12) as usize));
        let mut read = |t: Option<(u64, usize)>| t.filter(|t| t.1 <= 4 << 20).and_then(|(at, n)| read(at, n));
        let data = read(table(b"name"))?;
        let drawn = table(b"glyf").or(table(b"CFF ")).is_some();
        let letters = if drawn { read(table(b"cmap")).map(|c| letters(&c)) } else { None };
        let table = ttf_parser::name::Table::parse(&data)?;
        // In English where there is one: the same in every language set.
        let get = |id: u16| {
            let all = || table.names.into_iter().filter(|n| n.name_id == id && n.is_unicode());
            let english = all().find(|n| n.language().primary_language() == "English").or_else(|| all().next());
            english.and_then(|n| n.to_string()).map(|s| s.trim().to_string()).filter(|s| !s.is_empty())
        };
        use ttf_parser::name_id as id;
        let family = get(id::TYPOGRAPHIC_FAMILY).or_else(|| get(id::FAMILY))?;
        let style = get(id::TYPOGRAPHIC_SUBFAMILY).or_else(|| get(id::SUBFAMILY)).unwrap_or_else(|| "Regular".into());
        Some((family, style, letters.unwrap_or_default()))
    };
    // A face that cannot be read keeps its number (its name stays empty).
    Some(starts.into_iter().map(|s| face(s).unwrap_or_default()).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fonts_are_found_by_their_names() {
        let dir = tempfile::tempdir().unwrap();
        let sub = dir.path().join("a/b");
        std::fs::create_dir_all(&sub).unwrap();
        let hack = eframe::egui::FontDefinitions::default().font_data["Hack"].font.to_vec();
        std::fs::write(sub.join("x.TTF"), &hack).unwrap();
        std::fs::write(sub.join("again.otf"), &hack).unwrap();
        std::fs::write(sub.join("broken.ttf"), &hack[..200]).unwrap();
        std::fs::write(sub.join("empty.ttf"), b"").unwrap();
        std::fs::write(sub.join("notes.txt"), b"no font").unwrap();
        std::fs::write(sub.join("drawing.svg"), b"<svg xmlns=\"http://www.w3.org/2000/svg\"/>").unwrap();
        // A font of single lines of one's own, and one built in already.
        std::fs::write(sub.join("tech.svg"), LINES.iter().find(|l| l.0 == "EMS Tech").unwrap().2).unwrap();
        std::fs::write(sub.join("mine.svg"), LINES[0].2.replace("font-family=\"EMS Allure\"", "font-family=\"Mine\"")).unwrap();
        let all = find(&[dir.path().to_path_buf(), dir.path().join("missing")]);
        let lines = all.iter().filter(|f| f.lines).count();
        assert_eq!(lines, LINES.iter().map(|l| l.0).collect::<std::collections::HashSet<_>>().len() + 1);
        let mine = all.iter().find(|f| f.name == "Mine").unwrap();
        assert!(mine.lines && LineFont::is(&load("Mine", &mine.styles[0].style).unwrap().data));
        assert_eq!(listed(dir.path()).len(), 7);
        let all: Vec<Family> = all.into_iter().filter(|f| !f.lines).collect();
        assert_eq!(all.iter().map(|f| f.name.as_str()).collect::<Vec<_>>(), ["Hack", "Ubuntu"]);
        // Digits only: offered for any text; not so another script's.
        let made = |r: &[(u32, u32)]| Family { name: "x".into(), lines: false, styles: vec![Found::new(built_in().style, r.to_vec())] };
        let (digits, thai) = (made(&[(32, 32), (0x30, 0x3a)]), made(&[(0x30, 0x39), (0xe01, 0xe2e)]));
        assert!(digits.only_digits() && digits.offered("Größe").count() == 1 && digits.writing("Größe").count() == 0);
        assert!(!thai.only_digits() && thai.offered("Größe").count() == 0 && thai.offered("12").count() == 1);
        assert_eq!(all[0].styles.len(), 1);
        let font = load("Hack", &all[0].styles[0].style).unwrap();
        // Only for a text it has all characters of.
        let writes = |text| all[0].writing(text).count() == 1;
        assert!(writes("Größe\n8 %") && writes("") && writes(" ") && !writes("a\u{4e2d}"));
        assert_eq!((font.data.len(), font.style.name.as_str()), (hack.len(), "Regular"));
        assert!(load("x", &Style { name: "x".into(), file: Some(sub.join("empty.ttf")), index: 0 }).is_err());
        assert!(!built_in().data.is_empty() && all[1].writing("ÄÖÜß").count() == 1 && load("Ubuntu", &all[1].styles[0].style).unwrap().data == built_in().data);
    }
}

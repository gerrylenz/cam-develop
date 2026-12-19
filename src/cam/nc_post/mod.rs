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

pub mod engine;
pub mod events;
pub mod reader;

use serde::{Deserialize, Serialize};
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
    pub drill_cycles: bool,
    pub arcs: bool,
    /// Tapping with a spindle encoder (`G33.1` in the checked form).
    pub rigid_tapping: bool,
    /// Tapping in a floating holder (overrides off, `M4` reversal).
    pub floating_tapping: bool,
    /// A positioned rotary axis.
    pub rotary: bool,
    /// 4-axis simultaneous moves (inverse time).
    pub simultaneous: bool,
    /// Longest line the control reads (0: no limit).
    pub max_line_length: usize,
    /// A post for the plasma cutter (else for milling).
    pub plasma: bool,
}

impl Default for Capabilities {
    fn default() -> Self {
        Self {
            manual_tool_change: true,
            m6: false,
            length_offset: false,
            drill_cycles: false,
            arcs: false,
            rigid_tapping: false,
            floating_tapping: false,
            rotary: false,
            simultaneous: false,
            max_line_length: 0,
            plasma: false,
        }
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
    let (description, caps) = engine::declarations(source).map_err(|e| t!("nc_post.script_error", name = name, e = e))?;
    let caps: Capabilities = serde_json::from_str(&caps).map_err(|e| t!("nc_post.script_error", name = name, e = e))?;
    Ok(Script { name: name.into(), description: if description.is_empty() { name.into() } else { description }, caps, source: source.into() })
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
    /// Work offset (1 = G54).
    pub work_offset: u32,
    pub rotary: Option<f64>,
}

/// The program as the script sees it in `onOpen` / `onClose`.
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ProgramInfo {
    pub machine: String,
    /// Machine Z of the retracts [mm, G53].
    pub retract_z: f64,
    pub rotary_axis: Option<String>,
    pub clamp: String,
    pub unclamp: String,
    pub sections: Vec<SectionInfo>,
}

/// The checked program `canonical` written by `script`, read back and
/// compared.
pub fn post(script: &Script, canonical: &str, info: &ProgramInfo) -> Result<String, String> {
    let name = &script.description;
    let ev = events::parse(canonical, &info.clamp, &info.unclamp)?;
    let program = serde_json::to_string(info).map_err(|e| e.to_string())?;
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
    let want = reader::read(canonical, &info.clamp, &info.unclamp, letter).map_err(|e| t!("nc_post.canonical_unread", e = e))?;
    let got = reader::read(&out, &info.clamp, &info.unclamp, letter).map_err(|e| t!("nc_post.output_unread", name = name, e = e))?;
    if let Some(line) = reader::compare(&want, &got) {
        return Err(t!("nc_post.differs", name = name, line = line));
    }
    Ok(out)
}

#[cfg(test)]
mod tests;

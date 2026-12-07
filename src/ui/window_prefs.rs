//! Window geometry + primary-monitor placement.
//!
//! The binary discovers the primary screen itself (no start script). On KDE/Wayland,
//! create-time maximize alone is not enough: the window must first land on the primary
//! output, then maximize (maximize follows the current output).

use eframe::egui::{self, Pos2, Vec2, ViewportCommand};
use serde::{Deserialize, Serialize};
use std::sync::OnceLock;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct WindowPrefs {
    /// Default true: first launch opens maximized on the primary screen.
    pub maximized: bool,
    pub outer_pos: Option<[f32; 2]>,
    pub inner_size: Option<[f32; 2]>,
}

impl Default for WindowPrefs {
    fn default() -> Self {
        Self {
            maximized: true,
            outer_pos: None,
            inner_size: Some([1440.0, 900.0]),
        }
    }
}

/// Primary output geometry in global desktop coordinates.
#[derive(Clone, Copy, Debug)]
pub struct PrimaryScreen {
    pub origin: Pos2,
    pub size: Vec2,
}

impl WindowPrefs {
    pub const STORAGE_KEY: &'static str = "ui.window";

    /// Apply for a few frames until the compositor accepts it.
    pub fn apply(&self, ctx: &egui::Context) {
        if self.maximized {
            // Maximize acts on the *current* output — move to primary first.
            if let Some(primary) = primary_screen() {
                ctx.send_viewport_cmd(ViewportCommand::Maximized(false));
                ctx.send_viewport_cmd(ViewportCommand::OuterPosition(primary.origin));
                ctx.send_viewport_cmd(ViewportCommand::InnerSize(Vec2::new(
                    (primary.size.x - 1.0).max(800.0),
                    (primary.size.y - 1.0).max(600.0),
                )));
            }
            ctx.send_viewport_cmd(ViewportCommand::Maximized(true));
            return;
        }
        ctx.send_viewport_cmd(ViewportCommand::Maximized(false));
        if let Some([w, h]) = self.inner_size {
            if w > 200.0 && h > 150.0 {
                ctx.send_viewport_cmd(ViewportCommand::InnerSize(egui::vec2(w, h)));
            }
        }
        if let Some([x, y]) = self.outer_pos {
            ctx.send_viewport_cmd(ViewportCommand::OuterPosition(egui::pos2(x, y)));
        } else if let Some(primary) = primary_screen() {
            ctx.send_viewport_cmd(ViewportCommand::OuterPosition(primary.origin));
        }
    }

    /// Snapshot current viewport into prefs.
    pub fn capture_from(&mut self, ctx: &egui::Context) {
        ctx.input(|i| {
            let v = i.viewport();
            let maximized = v.maximized.unwrap_or(false) || v.fullscreen.unwrap_or(false);
            self.maximized = maximized;
            if let Some(inner) = v.inner_rect {
                if inner.width() > 200.0 && inner.height() > 150.0 {
                    self.inner_size = Some([inner.width(), inner.height()]);
                }
            }
            if !maximized {
                if let Some(outer) = v.outer_rect {
                    self.outer_pos = Some([outer.min.x, outer.min.y]);
                }
            }
        });
    }
}

/// Cached primary screen (probed once per process).
pub fn primary_screen() -> Option<PrimaryScreen> {
    static CACHED: OnceLock<Option<PrimaryScreen>> = OnceLock::new();
    *CACHED.get_or_init(probe_primary_screen)
}

fn probe_primary_screen() -> Option<PrimaryScreen> {
    #[cfg(target_os = "linux")]
    {
        if let Some(m) = probe_kscreen_doctor() {
            eprintln!(
                "cam-develop: primary screen ({:.0},{:.0}) {:.0}×{:.0}",
                m.origin.x, m.origin.y, m.size.x, m.size.y
            );
            return Some(m);
        }
    }
    None
}

/// KDE: `kscreen-doctor -o` — lowest `priority` is the primary output.
#[cfg(target_os = "linux")]
fn probe_kscreen_doctor() -> Option<PrimaryScreen> {
    // Absolute paths: desktop launchers often have a minimal PATH (no start script).
    const CANDIDATES: &[&str] = &[
        "/usr/bin/kscreen-doctor",
        "/bin/kscreen-doctor",
        "kscreen-doctor",
    ];
    let output = CANDIDATES.iter().find_map(|bin| {
        std::process::Command::new(bin)
            .arg("-o")
            .output()
            .ok()
            .filter(|o| o.status.success())
    })?;

    let text = String::from_utf8_lossy(&output.stdout);
    let text = strip_ansi(&text);

    let mut best: Option<(u32, PrimaryScreen)> = None;
    let mut priority: Option<u32> = None;
    let mut geometry: Option<(f32, f32, f32, f32)> = None;

    let flush = |priority: &mut Option<u32>,
                 geometry: &mut Option<(f32, f32, f32, f32)>,
                 best: &mut Option<(u32, PrimaryScreen)>| {
        if let (Some(pri), Some((x, y, w, h))) = (*priority, *geometry) {
            if w >= 400.0 && h >= 300.0 {
                let cand = PrimaryScreen {
                    origin: Pos2::new(x, y),
                    size: Vec2::new(w, h),
                };
                match *best {
                    Some((p, _)) if p <= pri => {}
                    _ => *best = Some((pri, cand)),
                }
            }
        }
        *priority = None;
        *geometry = None;
    };

    for line in text.lines() {
        let line = line.trim();
        if line.starts_with("Output:") {
            flush(&mut priority, &mut geometry, &mut best);
            continue;
        }
        if let Some(rest) = line.strip_prefix("priority ") {
            priority = rest.split_whitespace().next().and_then(|s| s.parse().ok());
        }
        if let Some(rest) = line.strip_prefix("Geometry: ") {
            // e.g. "800,0 1920x1200"
            let mut parts = rest.split_whitespace();
            let pos = parts.next().unwrap_or("");
            let size = parts.next().unwrap_or("");
            let mut xy = pos.split(',');
            let x: f32 = xy.next().and_then(|s| s.parse().ok()).unwrap_or(0.0);
            let y: f32 = xy.next().and_then(|s| s.parse().ok()).unwrap_or(0.0);
            let mut wh = size.split('x');
            let w: f32 = wh.next().and_then(|s| s.parse().ok()).unwrap_or(0.0);
            let h: f32 = wh.next().and_then(|s| s.parse().ok()).unwrap_or(0.0);
            geometry = Some((x, y, w, h));
        }
    }
    flush(&mut priority, &mut geometry, &mut best);
    best.map(|(_, m)| m)
}

fn strip_ansi(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut chars = text.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '\u{1b}' {
            if chars.peek() == Some(&'[') {
                chars.next();
                while let Some(x) = chars.next() {
                    if x.is_ascii_alphabetic() {
                        break;
                    }
                }
            }
            continue;
        }
        out.push(c);
    }
    out
}

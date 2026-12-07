//! Demo recording (`--record-demo <dir>`, 2026-12-07): the app plays the
//! workflow by itself — model loaded → stock from the model → Auto-Plan →
//! Bahnen → simulation — and writes a frame every 1/[`FPS`] s as a PPM
//! (half size) into `<dir>`. `scripts/record-demo.sh` makes a GIF of them.
//! Nothing is saved: settings stay as they are.

use std::path::PathBuf;

use crate::app::state::{AppState, RibbonTab};

/// Frames per second of the recording.
pub const FPS: f64 = 10.0;
/// How long each finished step stays on screen [s].
const HOLD_SECS: f64 = 1.6;
/// The whole simulation plays in about this long [s].
const SIM_SECS: f64 = 14.0;
/// Give up waiting for a step after this long [s].
const STEP_TIMEOUT_SECS: f64 = 120.0;

#[derive(Debug, Clone, Copy, PartialEq)]
enum Stage {
    WaitImport,
    Model,
    Stock,
    Plan,
    Paths,
    Sim,
    Tail,
    Done,
}

pub struct DemoRecorder {
    dir: PathBuf,
    stage: Stage,
    t0: f64,
    last_shot: f64,
    shot_pending: bool,
    frame: usize,
}

/// What the recorder needs from the app this frame.
pub struct AppView {
    pub importing: bool,
    /// The Auto-Plan / Bahnen card is on screen (running or fading).
    pub plan_busy: bool,
    pub paths_busy: bool,
}

impl DemoRecorder {
    pub fn new(dir: PathBuf) -> Self {
        let _ = std::fs::create_dir_all(&dir);
        Self { dir, stage: Stage::WaitImport, t0: 0.0, last_shot: f64::NEG_INFINITY, shot_pending: false, frame: 0 }
    }

    /// The recording has ended (the app may close).
    pub fn done(&self) -> bool {
        self.stage == Stage::Done
    }

    fn next(&mut self, stage: Stage, now: f64) {
        eprintln!("cam-develop: record-demo → {stage:?} (frame {})", self.frame);
        self.stage = stage;
        self.t0 = now;
    }

    fn run(state: &mut AppState, id: &str) {
        let mut dialogs = crate::app::commands::NativeDialogs;
        let mut ctx = crate::app::commands::CommandCtx::new(&mut dialogs, false);
        crate::app::commands::run(id, state, &mut ctx);
    }

    /// Advance the workflow and take the frames. Call once per frame.
    pub fn frame(&mut self, ctx: &egui::Context, state: &mut AppState, app: AppView) {
        let now = ctx.input(|i| i.time);
        ctx.request_repaint();
        // The findings dialog would cover the part the whole time.
        if self.stage != Stage::WaitImport {
            state.show_findings = false;
        }
        self.capture(ctx, now);
        let held = now - self.t0 > HOLD_SECS;
        let timed_out = now - self.t0 > STEP_TIMEOUT_SECS;
        match self.stage {
            Stage::WaitImport => {
                if !app.importing && state.document.is_some() {
                    self.next(Stage::Model, now);
                }
            }
            Stage::Model if held => {
                Self::run(state, "stock.from_model");
                self.next(Stage::Stock, now);
            }
            Stage::Stock if held => {
                Self::run(state, "plan.auto");
                self.next(Stage::Plan, now);
            }
            // The card takes a frame to start and stays until it has faded.
            Stage::Plan if (now - self.t0 > 0.5 && !app.plan_busy && !state.plan_requested) || timed_out => {
                Self::run(state, "plan.toolpaths");
                self.next(Stage::Paths, now);
            }
            Stage::Paths if (now - self.t0 > 0.5 && !app.paths_busy && !state.paths_requested && held) || timed_out => {
                self.start_simulation(state);
                self.next(Stage::Sim, now);
            }
            Stage::Sim => {
                let order = state.cam.toolpath_playback_order().to_vec();
                let last = order.last().copied();
                let at_end = !state.cam.playback.playing && state.cam.active_toolpath == last && state.cam.playback.progress > 0.999;
                if at_end || now - self.t0 > SIM_SECS * 2.5 || order.is_empty() {
                    self.next(Stage::Tail, now);
                }
            }
            Stage::Tail if held => self.next(Stage::Done, now),
            _ => {}
        }
    }

    /// Simulation tab, first path, played so the whole plan takes [`SIM_SECS`].
    fn start_simulation(&mut self, state: &mut AppState) {
        state.ribbon_tab = RibbonTab::Simulation;
        let order = state.cam.toolpath_playback_order().to_vec();
        let length: f64 = order
            .iter()
            .filter_map(|t| state.cam.toolpaths.get(t))
            .map(|tp| tp.points.windows(2).map(|w| (w[1].position - w[0].position).length()).sum::<f64>())
            .sum();
        if let Some(&first) = order.first() {
            let _ = state.select_toolpath_gui(first);
        }
        let pb = &mut state.cam.playback;
        pb.use_feed_time = false;
        pb.loop_playback = false;
        pb.pause_on_m0 = false;
        pb.pause_on_m1 = false;
        pb.speed = (length / SIM_SECS).max(1.0);
        pb.progress = 0.0;
        pb.playing = true;
    }

    /// A screenshot every 1/FPS s; the image arrives a frame later.
    fn capture(&mut self, ctx: &egui::Context, now: f64) {
        if self.shot_pending {
            let image = ctx.input(|i| {
                i.raw.events.iter().find_map(|e| match e {
                    egui::Event::Screenshot { image, .. } => Some(image.clone()),
                    _ => None,
                })
            });
            if let Some(image) = image {
                let path = self.dir.join(format!("frame_{:05}.ppm", self.frame));
                if let Err(e) = write_half_ppm(&image, &path) {
                    eprintln!("cam-develop: record-demo: {}: {e}", path.display());
                }
                self.frame += 1;
                self.shot_pending = false;
            }
            return;
        }
        // Path generation in time-lapse (it takes many seconds).
        let every = if self.stage == Stage::Paths { 0.45 } else { 1.0 / FPS };
        if self.stage != Stage::Done && now - self.last_shot >= every {
            self.last_shot = now;
            self.shot_pending = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(Default::default()));
        }
    }
}

/// The image at half size (2×2 average) as a binary PPM.
fn write_half_ppm(image: &egui::ColorImage, path: &std::path::Path) -> std::io::Result<()> {
    use std::io::Write;
    let (w, h) = (image.width() / 2, image.height() / 2);
    let mut out = Vec::with_capacity(32 + w * h * 3);
    writeln!(out, "P6\n{w} {h}\n255")?;
    let px = |x: usize, y: usize| image.pixels[y * image.width() + x];
    for y in 0..h {
        for x in 0..w {
            let p = [px(2 * x, 2 * y), px(2 * x + 1, 2 * y), px(2 * x, 2 * y + 1), px(2 * x + 1, 2 * y + 1)];
            for c in 0..3 {
                let sum: u32 = p.iter().map(|q| q.to_array()[c] as u32).sum();
                out.push((sum / 4) as u8);
            }
        }
    }
    std::fs::write(path, out)
}

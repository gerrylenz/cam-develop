//! Demo recording (`--record-demo <dir>`, 2026-12-07): the app plays the
//! workflow by itself — model loaded → stock from the model → Auto-Plan →
//! Bahnen → simulation — and writes a frame every 1/[`FPS`] s as a PPM
//! (half size) into `<dir>`. `scripts/record-demo.sh` makes a GIF of them.
//! A shaft is clamped on the rotary axis first and gets a round stock.
//! With `CAM_DEMO_LETTERING=<Ø of the V-bit, mm>` only the lettering in the
//! mantle of a shaft is planned and cut, in a stock of the bar's own size.
//! Nothing is saved: settings stay as they are.

use std::path::PathBuf;

use crate::app::state::{AppState, RibbonTab};
use crate::scene::object_id::ToolpathId;
use crate::cam::stock_spec::{StockForm, StockSpec};

/// Frames per second of the recording.
pub const FPS: f64 = 10.0;
/// How long each finished step stays on screen [s].
const HOLD_SECS: f64 = 1.6;
/// The whole simulation plays in about this long [s].
const SIM_SECS: f64 = 14.0;
/// With 4-axis paths: the simulation in all [s], half of it shared equally —
/// by length alone the small wrapped features would flash past.
const SIM_SECS_ROTARY: f64 = 44.0;
/// The same with the lettering alone [s]: the fine mesh of such a bar leaves
/// only a few frames per second.
const SIM_SECS_LETTERING: f64 = 80.0;
/// Give up waiting for a step after this long [s].
const STEP_TIMEOUT_SECS: f64 = 120.0;

#[derive(Debug, Clone, Copy, PartialEq)]
enum Stage {
    WaitImport,
    Model,
    /// A shaft: on its way into the chuck (read again in its new pose).
    Mount,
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
    /// Playback speed of each path [mm/s].
    speeds: Vec<(ToolpathId, f64)>,
    sim_secs: f64,
    /// Only the lettering, with the V-bit of this diameter [mm].
    lettering: Option<f64>,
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
        Self { dir, stage: Stage::WaitImport, t0: 0.0, last_shot: f64::NEG_INFINITY, shot_pending: false, frame: 0, speeds: Vec::new(), sim_secs: SIM_SECS, lettering: number_from_env("CAM_DEMO_LETTERING") }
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

    /// Marks the lettering read from the mantle, plans it alone and gives it
    /// the V-bit of diameter `d` (as in the operation's dialog).
    fn plan_lettering(state: &mut AppState, d: f64) {
        use crate::cam::tool::ToolKind;
        let letters: Vec<_> = state.cam_engine.features.iter().filter(|f| f.kind == crate::cam::FeatureKind::Wrapped).map(|f| f.id).collect();
        let Some(&first) = letters.first() else {
            eprintln!("cam-develop: record-demo: no lettering in the mantle");
            return;
        };
        state.cam_engine.select_feature_only(first);
        state.cam_engine.selected_features = letters;
        Self::run(state, "strat.vcarve");
        let bit = state.cam.tools.iter().find(|(_, t)| t.kind == ToolKind::ChamferMill && (t.diameter - d).abs() < 1e-6).map(|(id, _)| *id);
        let ops: Vec<_> = state.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::WrappedVCarving).map(|o| o.id).collect();
        for id in ops {
            if bit.is_some() && state.open_op_dialog(id) {
                if let Some(dlg) = state.op_dialog.as_mut() {
                    dlg.draft.tool_id = bit;
                }
                state.op_dialog_tool_defaults();
                state.apply_op_dialog();
                state.op_dialog = None;
            }
        }
        state.ribbon_tab = RibbonTab::Planen;
        eprintln!("cam-develop: record-demo: {}", state.status);
    }

    /// Advance the workflow and take the frames. Call once per frame.
    pub fn frame(&mut self, ctx: &egui::Context, state: &mut AppState, app: AppView) {
        let now = ctx.input(|i| i.time);
        ctx.request_repaint();
        // The findings dialog would cover the part the whole time.
        if self.stage != Stage::WaitImport {
            state.show_findings = false;
            // No feature marked over the part before the simulation.
            if matches!(self.stage, Stage::Model | Stage::Mount | Stage::Stock) {
                state.cam_engine.selected_feature = None;
                state.cam_engine.selected_features.clear();
            }
        }
        // From the loaded model on: the status shows the local path until then.
        if self.stage != Stage::WaitImport {
            self.capture(ctx, now);
        }
        let held = now - self.t0 > HOLD_SECS;
        let timed_out = now - self.t0 > STEP_TIMEOUT_SECS;
        match self.stage {
            Stage::WaitImport => {
                if !app.importing && state.document.is_some() {
                    self.next(Stage::Model, now);
                }
            }
            Stage::Model if held && state.mount_offer.is_some() => {
                // „Welle erkannt“ answered with yes.
                if let Some(o) = state.mount_offer.take() {
                    state.mount_clamp_len = o.clamp_len;
                }
                Self::run(state, "part.mount_rotary");
                self.next(Stage::Mount, now);
            }
            Stage::Mount => {
                if app.importing || state.pending_reimport.is_some() {
                    if timed_out {
                        self.next(Stage::Done, now);
                    }
                } else if held {
                    // Longer than the part, so the jaws hold the stock; the
                    // allowance on the chuck side from `CAM_DEMO_CHUCK_STOCK`
                    // [mm] (default 20: a square end beside the jaws needs more).
                    let chuck = number_from_env("CAM_DEMO_CHUCK_STOCK").unwrap_or(20.0);
                    let over = if self.lettering.is_some() { 0.0 } else { 2.0 };
                    state.stock_spec = StockSpec { form: StockForm::Round, radial: over, z_neg: over, z_pos: chuck, ..Default::default() };
                    if let Err(e) = crate::app::commands::create_stock_from_spec(state) {
                        eprintln!("cam-develop: record-demo: {e}");
                    }
                    self.next(Stage::Stock, now);
                }
            }
            Stage::Model if held => {
                Self::run(state, "stock.from_model");
                self.next(Stage::Stock, now);
            }
            Stage::Stock if held => {
                match self.lettering {
                    Some(d) => Self::plan_lettering(state, d),
                    None => Self::run(state, "plan.auto"),
                }
                self.next(Stage::Plan, now);
            }
            // The card takes a frame to start and stays until it has faded.
            Stage::Plan if (now - self.t0 > if self.lettering.is_some() { HOLD_SECS } else { 0.5 } && !app.plan_busy && !state.plan_requested) || timed_out => {
                Self::run(state, "plan.toolpaths");
                self.next(Stage::Paths, now);
            }
            Stage::Paths if (now - self.t0 > 0.5 && !app.paths_busy && !state.paths_requested && held) || timed_out => {
                eprintln!("cam-develop: record-demo: {}", state.status);
                self.start_simulation(state);
                if self.lettering.is_some() {
                    // Close to the letters, without the frame round them.
                    Self::run(state, "zoom.toolpath");
                    state.cam_engine.selected_feature = None;
                    state.cam_engine.selected_features.clear();
                }
                self.next(Stage::Sim, now);
            }
            Stage::Sim => {
                let order = state.cam.toolpath_playback_order().to_vec();
                let last = order.last().copied();
                if let Some(&(_, v)) = self.speeds.iter().find(|(t, _)| state.cam.active_toolpath == Some(*t)) {
                    state.cam.playback.speed = v;
                }
                let at_end = !state.cam.playback.playing && state.cam.active_toolpath == last && state.cam.playback.progress > 0.999;
                if at_end || now - self.t0 > self.sim_secs * 2.5 || order.is_empty() {
                    self.next(Stage::Tail, now);
                }
            }
            Stage::Tail if held => self.next(Stage::Done, now),
            _ => {}
        }
    }

    /// Simulation tab, first path, played so the whole plan takes
    /// [`SIM_SECS`] ([`SIM_SECS_ROTARY`] with 4-axis paths).
    fn start_simulation(&mut self, state: &mut AppState) {
        state.ribbon_tab = RibbonTab::Simulation;
        let order = state.cam.toolpath_playback_order().to_vec();
        let lengths: Vec<(ToolpathId, f64)> = order
            .iter()
            .filter_map(|t| state.cam.toolpaths.get(t).map(|tp| (*t, tp)))
            .map(|(t, tp)| (t, tp.points.windows(2).map(|w| (w[1].position - w[0].position).length()).sum::<f64>()))
            .collect();
        let length: f64 = lengths.iter().map(|(_, l)| l).sum();
        let rotary = order.iter().filter_map(|t| state.cam.toolpaths.get(t)).any(|tp| tp.is_simultaneous());
        self.sim_secs = if self.lettering.is_some() { SIM_SECS_LETTERING } else if rotary { SIM_SECS_ROTARY } else { SIM_SECS };
        let n = lengths.len() as f64;
        self.speeds = lengths
            .iter()
            .map(|&(t, l)| {
                let share = if rotary { 0.5 / n + 0.5 * l / length.max(1e-9) } else { l / length.max(1e-9) };
                (t, if l > 0.0 { (l / (share * self.sim_secs)).max(1.0) } else { 1.0 })
            })
            .collect();
        if let Some(&first) = order.first() {
            let _ = state.select_toolpath_gui(first);
        }
        let pb = &mut state.cam.playback;
        pb.use_feed_time = false;
        pb.loop_playback = false;
        pb.pause_on_m0 = false;
        pb.pause_on_m1 = false;
        pb.speed = self.speeds.first().map_or(1.0, |s| s.1);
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

/// A number ≥ 0 from the environment.
fn number_from_env(name: &str) -> Option<f64> {
    std::env::var(name).ok().and_then(|v| v.parse::<f64>().ok()).filter(|v| *v >= 0.0)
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

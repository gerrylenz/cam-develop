//! Auto-Plan progress card (accepted 2026-12-07): the planner runs on a
//! worker thread and counts the features it works through; a card over the
//! view shows a spinning ring, a bar with a moving sheen, the current
//! feature and the stages. When the plan is taken the card shows what came
//! out (operations, new setups, feasibility) and fades away. While planning
//! the app takes no input (the plan replaces operations and setups).

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{self, Receiver, TryRecvError};

use egui::{Align2, Color32, FontId, Pos2, Rect, Sense, Shape, Stroke, Vec2, pos2, vec2};

use crate::app::commands::{AutoPlanPrep, auto_plan_finish, auto_plan_prepare};
use crate::app::state::AppState;
use crate::cam::engine::AutoPlanDone;

/// Progress share of the stages: prepared, features planned, cutting values.
const P_PREPARED: f32 = 0.08;
const P_PLANNED: f32 = 0.88;
const P_CUTS: f32 = 0.94;
/// Result shown this long before the card fades [s], and the fade [s].
const HOLD_SECS: f64 = 1.8;
const FADE_SECS: f64 = 0.4;

/// Text keys of the stages.
const STAGES: [&str; 4] = [
    "plan_progress.stage_tools",
    "plan_progress.stage_features",
    "plan_progress.stage_cuts",
    "plan_progress.stage_feasibility",
];

/// What came out of the plan.
struct Outcome {
    ops: usize,
    new_setups: usize,
    ok: usize,
    limited: usize,
    bad: usize,
    secs: f64,
}

/// A running (or just finished) auto plan with its card.
pub struct PlanRun {
    rx: Option<Receiver<AutoPlanDone>>,
    counter: Arc<AtomicUsize>,
    total: usize,
    names: Vec<String>,
    prep: Option<(Vec<crate::scene::object_id::OperationId>, Vec<crate::cam::tool::CuttingToolSpec>, crate::cam::session::BodyBreps)>,
    parts: Vec<crate::scene::object_id::BodyId>,
    setups_before: usize,
    t0: f64,
    outcome: Option<Outcome>,
    anim: Anim,
}

impl PlanRun {
    /// Prepare on the main thread and start the worker; `None` when the plan
    /// cannot start (reason in the status).
    pub fn start(state: &mut AppState, now: f64) -> Option<Self> {
        let AutoPlanPrep { job, before, tools, breps, parts } = auto_plan_prepare(state)?;
        let names = job.feature_names();
        let total = job.feature_count();
        let counter = Arc::new(AtomicUsize::new(0));
        let (tx, rx) = mpsc::channel();
        let c = Arc::clone(&counter);
        std::thread::spawn(move || {
            let _ = tx.send(job.run(Some(&c)));
        });
        state.status = t!("plan_progress.auto_running").into();
        state.history.hold = true;
        Some(Self {
            rx: Some(rx),
            counter,
            total,
            names,
            prep: Some((before, tools, breps)),
            parts,
            setups_before: state.cam_engine.setups.len(),
            t0: now,
            outcome: None,
            anim: Anim::new(now),
        })
    }

    /// The worker still plans (input is held back).
    pub fn busy(&self) -> bool {
        self.rx.is_some()
    }

    /// Take the plan when the worker is done.
    pub fn poll(&mut self, state: &mut AppState, now: f64) {
        let Some(rx) = &self.rx else { return };
        match rx.try_recv() {
            Ok(done) => {
                self.rx = None;
                state.history.hold = false;
                if let Some((before, tools, _breps)) = self.prep.take() {
                    auto_plan_finish(state, before, &tools, done, &self.parts);
                }
                use crate::cam::FeasibilityStatus as F;
                let ops = &state.cam_engine.operations;
                let count = |f: fn(&F) -> bool| ops.iter().filter(|o| f(&o.feasibility)).count();
                self.outcome = Some(Outcome {
                    ops: ops.len(),
                    new_setups: state.cam_engine.setups.len().saturating_sub(self.setups_before),
                    ok: count(|f| matches!(f, F::Feasible)),
                    limited: count(|f| matches!(f, F::Limited)),
                    bad: count(|f| matches!(f, F::Infeasible)),
                    secs: now - self.t0,
                });
            }
            Err(TryRecvError::Empty) => {}
            Err(TryRecvError::Disconnected) => {
                self.rx = None;
                state.history.hold = false;
                self.prep = None;
                self.anim.dismissed = true;
                state.status = t!("plan_progress.auto_aborted").into();
            }
        }
    }

    /// Real progress ∈ [0, 1].
    fn target(&self) -> f32 {
        if self.outcome.is_some() {
            return 1.0;
        }
        let k = self.counter.load(Ordering::Relaxed).min(self.total);
        if self.total == 0 {
            P_PLANNED
        } else {
            P_PREPARED + (P_PLANNED - P_PREPARED) * k as f32 / self.total as f32
        }
    }

    /// Draw the card; `false` once it is gone.
    pub fn show(&mut self, ctx: &egui::Context, now: f64) -> bool {
        let Some(alpha) = self.anim.advance(self.target(), self.outcome.is_some(), now) else {
            return false;
        };
        let t = crate::ui::theme::tokens();
        let done = self.anim.full();
        let k = self.counter.load(Ordering::Relaxed).min(self.total);
        let mut stages: Vec<(String, f32)> =
            STAGES.iter().zip([P_PREPARED, P_PLANNED, P_CUTS, 0.999]).map(|(s, r)| (crate::i18n::tr(s).to_string(), r)).collect();
        if self.total > 0 {
            stages[1].0 = format!("{}  {k} / {}", stages[1].0, self.total);
        }
        let chips = match (&self.outcome, done) {
            (Some(o), true) => feasibility_chips(o.ok, o.limited, o.bad, &t),
            _ => Vec::new(),
        };
        let view = CardView {
            failed: false,
            title: if done { t!("plan_progress.plan_done") } else { t!("plan_progress.auto_plan") }.into(),
            subtitle: self.subtitle(),
            secs: self.outcome.as_ref().map_or(now - self.t0, |o| o.secs),
            stages,
            chips,
            cancel: None,
        };
        let busy = self.busy();
        show_card(ctx, "auto_plan", &mut self.anim, &view, busy, now, alpha);
        true
    }

    fn subtitle(&self) -> String {
        if let (Some(o), true) = (&self.outcome, self.anim.full()) {
            let setups = match o.new_setups {
                0 => String::new(),
                1 => t!("plan_progress.new_setup").into(),
                n => t!("plan_progress.new_setups", n = n),
            };
            let ops = if o.ops == 1 { t!("plan_progress.one_op").into() } else { t!("plan_progress.n_ops", n = o.ops) };
            return format!("{ops}{setups}");
        }
        let k = self.counter.load(Ordering::Relaxed).min(self.total);
        match k.checked_sub(1).and_then(|i| self.names.get(i)) {
            Some(n) if self.outcome.is_none() => format!("▸ {n}"),
            _ if self.outcome.is_some() => t!("plan_progress.cuts_and_feasibility").into(),
            _ => t!("plan_progress.preparing").into(),
        }
    }
}

/// Bar share: prepared, paths made (then the checks on the plan run).
const Q_PREPARED: f32 = 0.05;
const Q_MADE: f32 = 0.9;

/// What the worker hands back: the session, engine, scene and document it
/// worked on, and the result.
type PathsDone = (
    crate::cam::session::CamSession,
    crate::cam::engine::CamEngine,
    crate::scene::scene::Scene,
    Option<crate::cad::geometry::CadDocument>,
    Result<String, String>,
);

struct PathsOutcome {
    ok: bool,
    /// Stopped with „Abbrechen“.
    cancelled: bool,
    made: usize,
    ops: usize,
    secs: f64,
    limited: usize,
    bad: usize,
}

/// „Bahnen berechnen“ on a worker thread (accepted 2026-12-07; 1–20 s on
/// real parts). The session, engine and document move to the worker and
/// come back with the paths; meanwhile the view shows a copy of the scene
/// and the app takes no input.
pub struct PathsRun {
    rx: Option<Receiver<PathsDone>>,
    progress: Arc<crate::cam::session::GenProgress>,
    t0: f64,
    outcome: Option<PathsOutcome>,
    anim: Anim,
}

impl PathsRun {
    pub fn start(state: &mut AppState, now: f64) -> Self {
        let progress = Arc::new(crate::cam::session::GenProgress::default());
        // The view keeps showing a copy of the scene: rest material only in
        // the Simulation tab, as the normal view does.
        if state.ribbon_tab != crate::app::state::RibbonTab::Simulation {
            if let Some(oid) = state.cam.remaining_object_id() {
                let _ = state.scene.set_visible(oid, false);
            }
        }
        let mut cam = std::mem::take(&mut state.cam);
        cam.gen_progress = Some(Arc::clone(&progress));
        let mut engine = std::mem::take(&mut state.cam_engine);
        let doc = state.document.take();
        let mut scene = state.scene.clone();
        let only = state.paths_only.take();
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            // A panic still hands the state back (with the error).
            let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                match only {
                    Some(id) => cam.generate_toolpath_for(&mut engine, &mut scene, doc.as_ref(), id),
                    None => cam.generate_planned_toolpaths_ex(&mut engine, &mut scene, doc.as_ref()),
                }
                .map_err(|e| e.to_string())
            }))
            .unwrap_or_else(|_| Err(t!("plan_progress.paths_internal_error").into()));
            let _ = tx.send((cam, engine, scene, doc, r));
        });
        state.status = t!("plan_progress.paths_running").into();
        Self { rx: Some(rx), progress, t0: now, outcome: None, anim: Anim::new(now) }
    }

    /// The worker still holds the session (the app shows only the view).
    pub fn busy(&self) -> bool {
        self.rx.is_some()
    }

    /// Put session, engine, scene and document back when the worker is done.
    pub fn poll(&mut self, state: &mut AppState, now: f64) {
        let Some(rx) = &self.rx else { return };
        let Ok((mut cam, engine, scene, doc, r)) = rx.try_recv() else { return };
        self.rx = None;
        cam.gen_progress = None;
        state.cam = cam;
        state.cam_engine = engine;
        state.scene = scene;
        state.document = doc;
        state.meshes_dirty = true;
        state.cam.warm_rest();
        let ok = r.is_ok();
        if ok {
            // The Setup tab lists the operations with their paths.
            state.browser_tab = crate::app::state::BrowserTab::Setup;
        }
        state.status = match r {
            Ok(msg) => msg,
            Err(err) => t!("plan_progress.paths_error", err = err),
        };
        use crate::cam::FeasibilityStatus as F;
        let ops: Vec<_> = state.cam_engine.operations.iter().filter(|o| o.enabled).collect();
        self.outcome = Some(PathsOutcome {
            ok,
            cancelled: self.progress.cancelled(),
            made: ops.iter().filter(|o| o.toolpath_id.is_some()).count(),
            ops: ops.len(),
            secs: now - self.t0,
            limited: ops.iter().filter(|o| o.feasibility == F::Limited).count(),
            bad: ops.iter().filter(|o| o.feasibility == F::Infeasible).count(),
        });
    }

    fn target(&self) -> f32 {
        use std::sync::atomic::Ordering::Relaxed;
        if self.outcome.is_some() {
            return 1.0;
        }
        if self.progress.pass.load(Relaxed) == 0 {
            return Q_PREPARED * 0.5;
        }
        Q_PREPARED + (Q_MADE - Q_PREPARED) * self.progress.share().min(0.999)
    }

    /// Draw the card; `false` once it is gone.
    pub fn show(&mut self, ctx: &egui::Context, now: f64) -> bool {
        use std::sync::atomic::Ordering::Relaxed;
        let Some(alpha) = self.anim.advance(self.target(), self.outcome.is_some(), now) else {
            return false;
        };
        let t = crate::ui::theme::tokens();
        let done = self.anim.full();
        let (pass, k, n) = (self.progress.pass.load(Relaxed), self.progress.done.load(Relaxed), self.progress.total.load(Relaxed));
        let mut making = t!("plan_progress.stage_make_paths").to_string();
        if n > 0 {
            making = format!("{making}  {} / {n}", k.min(n));
        }
        if pass > 1 {
            making = format!("{making} · {}", t!("plan_progress.pass", pass = pass));
        }
        let stages = vec![
            (t!("plan_progress.stage_paths_prep").to_string(), Q_PREPARED),
            (making, Q_MADE),
            (t!("plan_progress.stage_paths_check").to_string(), 0.999),
        ];
        let subtitle = match (&self.outcome, done) {
            (Some(o), true) => t!("plan_progress.paths_made", made = o.made, ops = o.ops),
            _ if self.outcome.is_some() || self.progress.checking.load(Relaxed) => {
                t!("plan_progress.checking_plan").into()
            }
            _ => {
                let label = self.progress.label.lock().map(|l| l.clone()).unwrap_or_default();
                if label.is_empty() { t!("plan_progress.preparing").into() } else { format!("▸ {label}") }
            }
        };
        let (title, chips) = match (&self.outcome, done) {
            (Some(o), true) if o.ok => (t!("plan_progress.paths_done"), feasibility_chips(o.ops - o.limited - o.bad, o.limited, o.bad, &t)),
            (Some(_), true) => (t!("plan_progress.paths_failed"), vec![(t!("plan_progress.see_status").to_string(), t.error)]),
            _ => (t!("plan_progress.paths_computing"), Vec::new()),
        };
        let failed = self.outcome.as_ref().is_some_and(|o| !o.ok);
        let busy = self.busy();
        let asked = self.progress.cancelled();
        let title = match &self.outcome {
            Some(o) if o.cancelled && done => t!("plan_progress.paths_cancelled"),
            _ => title,
        };
        let subtitle = if busy && asked { t!("plan_progress.cancel_waits").to_string() } else { subtitle };
        let view = CardView { failed, title: title.into(), subtitle, secs: self.outcome.as_ref().map_or(now - self.t0, |o| o.secs), stages, chips, cancel: busy.then_some(asked) };
        if show_card(ctx, "paths", &mut self.anim, &view, busy, now, alpha) {
            self.progress.cancel.store(true, Relaxed);
        }
        true
    }
}

fn feasibility_chips(ok: usize, limited: usize, bad: usize, t: &crate::ui::theme::ThemeTokens) -> Vec<(String, Color32)> {
    let mut v = vec![(format!("{ok} ok"), t.ok)];
    if limited > 0 {
        v.push((t!("plan_progress.chip_limited", n = limited), t.warning));
    }
    if bad > 0 {
        v.push((t!("plan_progress.chip_impossible", n = bad), t.error));
    }
    v
}

/// Animation of a progress card: the bar shown, when it was full, closed.
pub(crate) struct Anim {
    shown: f32,
    last_t: f64,
    full_at: Option<f64>,
    dismissed: bool,
}

impl Anim {
    pub(crate) fn new(now: f64) -> Self {
        Self { shown: 0.0, last_t: now, full_at: None, dismissed: false }
    }

    fn full(&self) -> bool {
        self.full_at.is_some()
    }

    /// Ease the bar towards `goal`; once `finished` and full, hold and fade.
    /// Returns the opacity, `None` when the card is gone.
    fn advance(&mut self, goal: f32, finished: bool, now: f64) -> Option<f32> {
        if self.dismissed {
            return None;
        }
        let dt = (now - self.last_t).clamp(0.0, 0.1) as f32;
        self.last_t = now;
        let diff = goal - self.shown;
        if diff > 0.0 {
            // Eased, but never slower than a full sweep in ~1 s.
            self.shown += (diff * (1.0 - (-dt * 6.0).exp())).max((dt * 0.9).min(diff));
        }
        if finished && self.shown > 0.999 {
            self.shown = 1.0;
            self.full_at.get_or_insert(now);
        }
        let alpha = match self.full_at {
            Some(t) if now - t > HOLD_SECS => 1.0 - ((now - t - HOLD_SECS) / FADE_SECS) as f32,
            _ => 1.0,
        };
        (alpha > 0.0).then_some(alpha)
    }
}

/// What a card shows: title, line below it, stages (name, bar share at which
/// it is done) and result chips.
struct CardView {
    /// Ended with an error: ring and bar red.
    failed: bool,
    title: String,
    subtitle: String,
    /// Time taken so far (at the end: in all), under the bar on the left.
    secs: f64,
    stages: Vec<(String, f32)>,
    chips: Vec<(String, Color32)>,
    /// „Abbrechen“ under the stages while the work runs; `Some(true)`: asked
    /// already (the button greyed).
    cancel: Option<bool>,
}

/// Dim and block the app while `busy`; draw the card. A click on a finished
/// card closes it.
/// Returns true when „Abbrechen“ was clicked.
fn show_card(ctx: &egui::Context, id: &str, anim: &mut Anim, view: &CardView, busy: bool, now: f64, alpha: f32) -> bool {
    ctx.request_repaint();
    let screen = ctx.screen_rect();
    if busy {
        // Hold back clicks and drags while the work runs.
        egui::Area::new(egui::Id::new((id, "block")))
            .order(egui::Order::Foreground)
            .fixed_pos(screen.min)
            .show(ctx, |ui| {
                let (r, _) = ui.allocate_exact_size(screen.size(), Sense::click_and_drag());
                ui.painter().rect_filled(r, 0.0, Color32::from_black_alpha(80));
            });
    }
    let card = egui::Area::new(egui::Id::new((id, "card")))
        .order(egui::Order::Tooltip)
        .anchor(Align2::CENTER_CENTER, vec2(0.0, -40.0))
        .show(ctx, |ui| card(ui, anim, view, now, alpha));
    if anim.full() && card.response.clicked() {
        anim.dismissed = true;
    }
    card.inner
}

fn card(ui: &mut egui::Ui, anim: &Anim, view: &CardView, now: f64, alpha: f32) -> bool {
    let mut cancel = false;
    let t = crate::ui::theme::tokens();
    let fade = |c: Color32| c.gamma_multiply(alpha);
    let done = anim.full();
    let w = 400.0;
    egui::Frame::new()
        .fill(fade(t.panel))
        .stroke(Stroke::new(1.0_f32, fade(t.border)))
        .corner_radius(14.0)
        .inner_margin(egui::Margin::same(18))
        .shadow(egui::epaint::Shadow { offset: [0, 8], blur: 28, spread: 0, color: Color32::from_black_alpha((110.0 * alpha) as u8) })
        .show(ui, |ui| {
            ui.set_width(w);
            // Head: ring + title + what is worked on.
            let (head, _) = ui.allocate_exact_size(vec2(w, 40.0), Sense::hover());
            let p = ui.painter();
            let end = if view.failed { t.error } else { t.ok };
            ring(p, pos2(head.left() + 20.0, head.center().y), 16.0, now, done, end, &t, alpha);
            p.text(pos2(head.left() + 50.0, head.top() + 2.0), Align2::LEFT_TOP, &view.title, FontId::proportional(17.0), fade(t.text));
            let sub = clip_text(&view.subtitle, 52);
            p.text(pos2(head.left() + 50.0, head.bottom() - 2.0), Align2::LEFT_BOTTOM, sub, FontId::proportional(12.5), fade(t.text_dim));
            ui.add_space(12.0);
            // Bar with a sheen running over the filled part.
            let (bar, _) = ui.allocate_exact_size(vec2(w, 12.0), Sense::hover());
            bar_shape(ui.painter(), bar, anim.shown, now, done, end, &t, alpha);
            ui.add_space(4.0);
            let (pct, _) = ui.allocate_exact_size(vec2(w, 14.0), Sense::hover());
            // (Beside the name of the operation a long one cut it off.)
            ui.painter().text(pct.left_center(), Align2::LEFT_CENTER, secs_de(view.secs), FontId::monospace(11.5), fade(t.text_dim));
            ui.painter().text(pct.right_center(), Align2::RIGHT_CENTER, format!("{:.0} %", anim.shown * 100.0), FontId::monospace(11.5), fade(t.text_dim));
            ui.add_space(6.0);
            // Stages.
            let current = view.stages.iter().position(|s| anim.shown < s.1);
            for (i, (name, _)) in view.stages.iter().enumerate() {
                let (row, _) = ui.allocate_exact_size(vec2(w, 22.0), Sense::hover());
                let p = ui.painter();
                let state = match current {
                    Some(c) if i == c => Stage::Now,
                    Some(c) if i > c => Stage::Later,
                    _ => Stage::Done,
                };
                stage_icon(p, pos2(row.left() + 9.0, row.center().y), state, now, &t, alpha);
                let col = match state {
                    Stage::Later => t.text_dim.gamma_multiply(0.7),
                    _ => t.text,
                };
                p.text(pos2(row.left() + 26.0, row.center().y), Align2::LEFT_CENTER, name, FontId::proportional(13.0), fade(col));
            }
            if !view.chips.is_empty() {
                ui.add_space(8.0);
                ui.horizontal_wrapped(|ui| {
                    for (text, color) in &view.chips {
                        chip(ui, text, *color, alpha);
                    }
                });
            }
            if let Some(asked) = view.cancel {
                ui.add_space(10.0);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let label = if asked { t!("plan_progress.cancelling") } else { t!("common.cancel") };
                    if ui.add_enabled(!asked, egui::Button::new(label)).clicked() {
                        cancel = true;
                    }
                });
            }
        });
    cancel
}

fn clip_text(s: &str, n: usize) -> String {
    if s.chars().count() <= n {
        s.to_string()
    } else {
        format!("{}…", s.chars().take(n - 1).collect::<String>())
    }
}

/// Seconds with two decimals; German decimal comma.
fn secs_de(s: f64) -> String {
    let text = format!("{s:.2} s");
    if crate::i18n::lang() == crate::i18n::Lang::De { text.replace('.', ",") } else { text }
}

#[derive(Clone, Copy, PartialEq)]
enum Stage {
    Done,
    Now,
    Later,
}

/// Spinning arc (running) or a filled circle with a tick (done).
fn ring(p: &egui::Painter, c: Pos2, r: f32, now: f64, done: bool, end: Color32, t: &crate::ui::theme::ThemeTokens, alpha: f32) {
    let fade = |c: Color32| c.gamma_multiply(alpha);
    if done {
        p.circle_filled(c, r, fade(end));
        tick(p, c, r * 0.55, Stroke::new(2.6_f32, fade(Color32::WHITE)));
        return;
    }
    p.circle_stroke(c, r, Stroke::new(3.0_f32, fade(t.border)));
    // Arc that turns and breathes (length 60°…200°).
    let a0 = (now * 5.0) as f32;
    let len = 1.05 + 0.85 * (1.0 + (now * 2.2).sin() as f32);
    let n = 28;
    let pts: Vec<Pos2> = (0..=n).map(|i| {
        let a = a0 + len * i as f32 / n as f32;
        c + vec2(a.cos(), a.sin()) * r
    }).collect();
    p.add(Shape::line(pts, Stroke::new(3.0_f32, fade(t.accent))));
}

fn tick(p: &egui::Painter, c: Pos2, s: f32, stroke: Stroke) {
    p.add(Shape::line(vec![c + vec2(-0.9, 0.05) * s, c + vec2(-0.3, 0.65) * s, c + vec2(0.9, -0.6) * s], stroke));
}

fn bar_shape(p: &egui::Painter, r: Rect, v: f32, now: f64, done: bool, end: Color32, t: &crate::ui::theme::ThemeTokens, alpha: f32) {
    let fade = |c: Color32| c.gamma_multiply(alpha);
    let rad = r.height() * 0.5;
    p.rect_filled(r, rad, fade(t.panel_header));
    let fill_w = (r.width() * v.clamp(0.0, 1.0)).max(r.height());
    let fill = Rect::from_min_size(r.min, vec2(fill_w, r.height()));
    let base = if done { end } else { t.accent };
    p.rect_filled(fill, rad, fade(base));
    if !done {
        // Sheen: a light band running over the filled part.
        let period = 1.3;
        let s = ((now % period) / period) as f32;
        let band = 70.0;
        let x = fill.left() - band + (fill.width() + band) * s;
        let clip = p.with_clip_rect(fill);
        let n = 12;
        for i in 0..n {
            let f = i as f32 / n as f32;
            let a = (1.0 - (2.0 * f - 1.0).abs()) * 0.35;
            let seg = Rect::from_min_size(pos2(x + band * f, fill.top()), vec2(band / n as f32 + 0.5, fill.height()));
            clip.rect_filled(seg, 0.0, Color32::from_white_alpha((255.0 * a * alpha) as u8));
        }
    }
    // Soft glow under the bar end.
    if v > 0.02 && !done {
        p.circle_filled(pos2(fill.right() - rad, fill.center().y), rad * 1.6, fade(t.accent).gamma_multiply(0.25));
    }
}

fn stage_icon(p: &egui::Painter, c: Pos2, s: Stage, now: f64, t: &crate::ui::theme::ThemeTokens, alpha: f32) {
    let fade = |c: Color32| c.gamma_multiply(alpha);
    match s {
        Stage::Done => {
            p.circle_filled(c, 8.0, fade(t.ok).gamma_multiply(0.22));
            tick(p, c, 5.0, Stroke::new(2.0_f32, fade(t.ok)));
        }
        Stage::Now => {
            let pulse = 0.5 + 0.5 * (now * 6.0).sin() as f32;
            p.circle_filled(c, 5.0 + 3.0 * pulse, fade(t.accent).gamma_multiply(0.25 + 0.2 * (1.0 - pulse)));
            p.circle_filled(c, 4.0, fade(t.accent));
        }
        Stage::Later => {
            p.circle_stroke(c, 4.5, Stroke::new(1.2_f32, fade(t.text_dim).gamma_multiply(0.6)));
        }
    }
}

fn chip(ui: &mut egui::Ui, text: &str, color: Color32, alpha: f32) {
    let font = FontId::proportional(12.0);
    let galley = ui.painter().layout_no_wrap(text.to_string(), font, color.gamma_multiply(alpha));
    let size = galley.size() + Vec2::new(16.0, 6.0);
    let (r, _) = ui.allocate_exact_size(size, Sense::hover());
    ui.painter().rect_filled(r, r.height() * 0.5, color.gamma_multiply(0.18 * alpha));
    ui.painter().galley(r.center() - galley.size() * 0.5, galley, color);
}


#[cfg(test)]
mod tests {
    use super::*;

    /// The time stands under the bar on the left, on the line of the share,
    /// however long the name of the operation is.
    #[test]
    fn the_time_is_always_shown() {
        let ctx = egui::Context::default();
        let mut anim = Anim::new(0.0);
        let view = CardView {
            failed: false,
            title: "Bahnen".into(),
            subtitle: format!("▸ {}", "Kehlen nachfahren ".repeat(6)),
            secs: 75.31,
            stages: vec![("Bahnen".into(), 0.9)],
            chips: Vec::new(),
            cancel: Some(false),
        };
        let mut texts = Vec::new();
        for _ in 0..2 {
            let out = ctx.run(Default::default(), |ctx| {
                show_card(ctx, "test", &mut anim, &view, true, 1.0, 1.0);
            });
            texts = out
                .shapes
                .into_iter()
                .filter_map(|s| match s.shape {
                    Shape::Text(t) => Some((t.galley.text().to_string(), t.pos, t.galley.size())),
                    _ => None,
                })
                .collect();
        }
        let find = |what: &str| texts.iter().find(|t| t.0 == what).unwrap_or_else(|| panic!("{what}: {texts:?}"));
        let (time, share) = (find(&secs_de(75.31)), find("0 %"));
        assert!((time.1.y - share.1.y).abs() < 0.5, "{texts:?}");
        assert!(time.1.x + time.2.x < share.1.x, "{texts:?}");
    }
}

use crate::app::state::{AppState, RibbonTab};
use crate::cad::geometry::CadDocument;
use crate::cad::import_worker;
use crate::renderer::gpu::CadGpuRenderer;
use crate::scene::scene::Scene;
use crate::ui::window_prefs::WindowPrefs;
use crate::ui::{
    cam_panel, error_modal, model_tree, properties, shell, shortcuts, status_bar, theme,
    toolbar,
};
use crate::viewport;
use crate::viewport::overlays::{CamOverlayOpts, ToolPreview};
use eframe::egui;
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread;
use std::time::{Duration, Instant};

enum ImportMsg {
    Done {
        document: CadDocument,
        scene: Scene,
        duration: Duration,
        path: std::path::PathBuf,
        /// What the file was turned into first (STL → solid), for the status.
        info: Option<String>,
    },
    Failed {
        message: String,
    },
}

pub struct CamApplication {
    state: AppState,
    importing: bool,
    pending_open: Option<std::path::PathBuf>,
    /// Pose and note of the running import (re-import in a new pose).
    import_pose: Option<glam::DMat4>,
    import_note: Option<String>,
    import_rx: Option<Receiver<ImportMsg>>,
    /// Auto-Plan on its worker thread, with the progress card.
    plan_run: Option<crate::app::plan_progress::PlanRun>,
    /// „Bahnen berechnen“ on its worker thread, with the progress card.
    paths_run: Option<crate::app::plan_progress::PathsRun>,
    /// `--record-demo`: plays the workflow and writes frames.
    recorder: Option<crate::app::demo_recorder::DemoRecorder>,
    /// Started with a position or operations to show (screenshots).
    automation: bool,
    /// A recording ran in this process: settings are not saved.
    recording: bool,
    gpu: Option<CadGpuRenderer>,
    window_prefs: WindowPrefs,
    /// Re-apply maximize/geometry for this many frames (Wayland often ignores the first).
    window_place_retries: u8,
    /// Quit guard: the dialog „ungespeicherte Werkzeugänderungen“ is open.
    quit_prompt: bool,
    /// The user chose to quit despite unsaved tool changes (or saved).
    quit_confirmed: bool,
    last_window_capture: Instant,
    /// Wall-clock mark for playback `dt` (egui `stable_dt` can stay 0 under continuous repaint).
    last_playback_instant: Instant,
    /// After STEP import + recognition: Rohteil → Auto-Plan → Bahnen (same ribbon code path).
    auto_plan_after_import: bool,
    pending_auto_plan: bool,
    /// After auto-plan + playback-view: seek progress ∈ [0,1] (Phase 9.2 GUI abnahme).
    seek_playback_after_plan: Option<f64>,
    /// Phase 10.4: synthetic RestVolume3D demo `(kind, cell_mm)`.
    pending_restmesh_demo: Option<(String, f64)>,
    /// Phase 13.2: run Restbearbeitung GUI sequence once content is ready.
    pending_rest_preflight_demo: bool,
    rest_preflight_demo_attempts: u8,
    /// Phase 13.4: Contour rest GUI path with commit + screenshots (stages 0..3).
    pending_rest_contour_demo: bool,
    /// Phase 13.14: same GUI path but AdaptiveClearing + phase13_14 artefacts.
    rest_adaptive_demo: bool,
    rest_contour_demo_stage: u8,
    rest_contour_demo_attempts: u8,
    /// Phase 13.5: multi-strategy global rest GUI path (stages 0..4).
    pending_rest_global_demo: bool,
    rest_global_demo_stage: u8,
    rest_global_demo_attempts: u8,
    /// Phase 13.7: same pipeline as global demo, artefacts under phase13_7/gui.
    rest_access_demo: bool,
    /// After demo: request egui viewport screenshot to this path.
    pending_gui_screenshot: Option<std::path::PathBuf>,
    /// When a screenshot finishes, continue Contour demo at this stage (if any).
    rest_contour_after_shot: Option<u8>,
    /// When a screenshot finishes, continue Global demo at this stage (if any).
    rest_global_after_shot: Option<u8>,
    /// Phase 10.5: after auto-plan / demo, select ops by 1-based tree index via GUI callback.
    pending_select_ops: Vec<usize>,
    /// Phase 10.5: camera view after content is ready (`iso|top|side|detail|section`).
    pending_camera_view: Option<String>,
    /// Phase 10.5: exit after this wall-clock delay (screenshot automation).
    auto_exit_at: Option<Instant>,
    /// Displays were switched by a command line option (not stored).
    display_forced: bool,
    /// Optional append-only sync log path.
    sync_log_path: Option<std::path::PathBuf>,
    /// Phase 14.25: run path collision scan once toolpaths are ready.
    pending_auto_path_scan: bool,
    /// The automatic update check at start was considered.
    update_check_done: bool,
    /// Entered among the running programs (not in automation).
    running: Option<crate::app::running::Running>,
    /// The setup window was open: its settings are saved once it is closed.
    setup_was_open: bool,
    /// The model was sent again: ask as soon as nothing else is going on.
    sent_again: Vec<std::path::PathBuf>,
}

impl CamApplication {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        theme::apply(&cc.egui_ctx);
        crate::ui::number_input::install(&cc.egui_ctx);

        let gpu = cc
            .wgpu_render_state
            .as_ref()
            .map(|rs| CadGpuRenderer::new(rs.device.clone(), rs.queue.clone(), rs.target_format));

        let (state, window_prefs) = Self::startup_state(cc.storage);

        Self {
            state,
            plan_run: None,
            paths_run: None,
            recorder: None,
            automation: false,
            recording: false,
            importing: false,
            pending_open: None,
            import_pose: None,
            import_note: None,
            import_rx: None,
            gpu,
            window_prefs,
            // Wayland/KWin: create-time maximize is often ignored; keep pushing for a few frames.
            window_place_retries: 12,
            quit_prompt: false,
            quit_confirmed: false,
            last_window_capture: Instant::now(),
            last_playback_instant: Instant::now(),
            auto_plan_after_import: false,
            pending_auto_plan: false,
            seek_playback_after_plan: None,
            pending_restmesh_demo: None,
            pending_rest_preflight_demo: false,
            rest_preflight_demo_attempts: 0,
            pending_rest_contour_demo: false,
            rest_adaptive_demo: false,
            rest_contour_demo_stage: 0,
            rest_contour_demo_attempts: 0,
            pending_rest_global_demo: false,
            rest_global_demo_stage: 0,
            rest_global_demo_attempts: 0,
            rest_access_demo: false,
            pending_gui_screenshot: None,
            rest_contour_after_shot: None,
            rest_global_after_shot: None,
            pending_select_ops: Vec::new(),
            pending_camera_view: None,
            auto_exit_at: None,
            display_forced: false,
            sync_log_path: None,
            pending_auto_path_scan: false,
            update_check_done: false,
            running: None,
            setup_was_open: false,
            sent_again: Vec::new(),
        }
    }

    /// The state the program starts with: an empty session with the
    /// settings kept in `storage`, the machine table, the tool table and,
    /// under the plasma, the torch. „Neu beginnen“ builds it the same way.
    fn startup_state(storage: Option<&dyn eframe::Storage>) -> (AppState, WindowPrefs) {
        let mut state = AppState::new();
        let mut window_prefs = WindowPrefs::default();
        if let Some(storage) = storage {
            if let Some(v) = eframe::get_value(storage, "ui.ribbon_unpinned") {
                state.ribbon_unpinned = v;
            }
            if let Some(v) = eframe::get_value(storage, "ui.ribbon_order") {
                state.ribbon_order = v;
            }
            if let Some(offsets) = eframe::get_value(storage, "ui.card_offsets") {
                state.card_offsets = offsets;
            }
            if let Some(w) = eframe::get_value::<f32>(storage, "ui.browser_width") {
                state.browser_width = w.clamp(170.0, 620.0);
            }
            if let Some(w) = eframe::get_value::<f32>(storage, "ui.props_width") {
                state.props_width = w.clamp(160.0, 480.0);
            }
            if let Some(h) = eframe::get_value::<f32>(storage, "ui.browser_height") {
                state.browser_card_height = h;
            }
            if let Some(h) = eframe::get_value::<f32>(storage, "ui.props_height") {
                state.props_card_height = h;
            }
            if let Some(d) = eframe::get_value::<crate::cam::display_settings::DisplaySettings>(
                storage,
                "ui.display",
            ) {
                d.apply(&mut state.cam);
                crate::cam::rest_volume3d::set_fine_display(state.cam.rest_fine_display);
            }
            if let Some(v) = eframe::get_value(storage, "ui.stock_spec") {
                state.stock_spec = v;
            }
            if let Some(v) = eframe::get_value(storage, "ui.text_setup") {
                state.text_setup = v;
            }
            if let Some(v) = eframe::get_value(storage, "ui.shape_spec") {
                state.shapes.spec = v;
            }
            if let Some(v) = eframe::get_value::<bool>(storage, "ui.place_on_table_on_import") {
                state.place_on_table_on_import = v;
            }
            // Setup → Maschine → Drehachse / Futter: clamping length and end of the part.
            if let Some(v) = eframe::get_value::<f64>(storage, "ui.mount_clamp_len") {
                state.mount_clamp_len = v.clamp(0.0, 500.0);
            }
            if let Some(v) = eframe::get_value::<bool>(storage, "ui.mount_flip") {
                state.mount_flip = v;
            }
            // Setup → safety, travel limits, raster as last left (the
            // machine itself is in the tool library).
            if let Some(v) = eframe::get_value::<crate::app::setup_presets::SetupPreset>(storage, "ui.setup_values") {
                v.apply_values(&mut state);
            } else if let Some((name, p)) = crate::app::setup_presets::only_one() {
                // First start with these kept: the values of the one named
                // setup there is (its machine is the tool library's already;
                // display, import and clamping keep their own settings).
                use crate::app::setup_presets::SetupPreset;
                let only = SetupPreset { place_on_table_on_import: None, mount_clamp_len: None, mount_flip: None, entry_outside_clearance: None, display: None, ..p };
                SetupPreset { machine: None, default_holder: None, ..only }.apply_values(&mut state);
                state.setup_preset = name;
            }
            if let Some(v) = eframe::get_value::<String>(storage, "ui.setup_preset") {
                state.setup_preset = v;
            }
            if let Some(v) = eframe::get_value::<Option<f64>>(storage, "ui.outside_clearance") {
                state.cam.entry_outside_clearance = v.map(|x| x.max(0.0));
            }
            if let Some(wp) = eframe::get_value(storage, WindowPrefs::STORAGE_KEY) {
                window_prefs = wp;
            }
            if let Some(v) = eframe::get_value::<bool>(storage, crate::app::updater::AUTO_CHECK_KEY) {
                state.updater.auto_check = v;
            }
        }

        // The machine table immediately (no Rohteil required).
        match state.cam.add_machine_table(&mut state.scene) {
            Ok(_) => {
                state.meshes_dirty = true;
                state.status = t!("app.table_loaded").into();
            }
            Err(err) => {
                eprintln!("cam-develop: Tisch nicht geladen: {err}");
                state.status = t!("app.table_missing", err = err);
            }
        }

        // Axes of the machine from the Setup window.
        state.cam_engine.machine_kinematics = state.cam.tool_library.machine.kinematics;
        state.cam_engine.machine_kinematics.part_off_axis = state.cam.rotary_mount.is_none();
        state.cam_engine.outer_contour_order = state.cam.tool_library.machine.outer_contour_order;
        // Session tools = persistent tool table (Auto-Plan / Bahnen pick from here).
        match state.cam.sync_tools_from_library(&mut state.scene) {
            Ok(()) => {
                state.meshes_dirty = true;
                let n = state.cam.tools.len();
                if n > 0 {
                    state.status = t!("app.table_loaded_tools", n = n);
                }
            }
            Err(err) => {
                eprintln!("cam-develop: Werkzeugtabelle: {err}");
            }
        }
        if let Some(note) = crate::cam::tool_library::take_load_note() {
            state.status = note;
        }
        // Started as a plasma cutter: the torch, not the spindle.
        if state.cam.is_plasma() {
            if let Err(err) = crate::app::commands::ensure_torch(&mut state) {
                eprintln!("cam-develop: Plasmabrenner: {err}");
            }
        }

        // Auto-Plan from the ribbon: worker thread with a progress card.
        state.async_plan = true;
        (state, window_prefs)
    }

    /// Phase 14.25 — queue offline path collision scan after plan/select.
    pub fn queue_auto_path_scan(&mut self) {
        self.pending_auto_path_scan = true;
    }

    /// Phase 13.2: queue CAM-panel Restbearbeitung sequence (Vorabprüfung visible).
    pub fn queue_rest_preflight_demo(&mut self) {
        self.pending_rest_preflight_demo = true;
        self.rest_preflight_demo_attempts = 0;
    }

    /// Phase 13.4: Contour rest GUI — Diagnose → Contour-Kandidat → Preflight →
    /// Screenshot → Commit → erneute Diagnose → Screenshot → Reject-Anzeige.
    pub fn queue_rest_contour_demo(&mut self) {
        self.pending_rest_contour_demo = true;
        self.rest_adaptive_demo = false;
        self.rest_contour_demo_stage = 0;
        self.rest_contour_demo_attempts = 0;
        self.rest_contour_after_shot = None;
    }

    /// Phase 13.14: same GUI sequence with AdaptiveClearing.
    pub fn queue_rest_adaptive_demo(&mut self) {
        self.pending_rest_contour_demo = true;
        self.rest_adaptive_demo = true;
        self.rest_contour_demo_stage = 0;
        self.rest_contour_demo_attempts = 0;
        self.rest_contour_after_shot = None;
    }

    /// Phase 13.5: Global planen → Nächster Schritt → Screenshot → Schritt übernehmen → Screenshot.
    pub fn queue_rest_global_demo(&mut self) {
        self.pending_rest_global_demo = true;
        self.rest_global_demo_stage = 0;
        self.rest_global_demo_attempts = 0;
        self.rest_global_after_shot = None;
        self.rest_access_demo = false;
    }

    /// Phase 13.7: accessibility/collision GUI demo (writes under phase13_7/gui).
    pub fn queue_rest_access_demo(&mut self) {
        self.queue_rest_global_demo();
        self.rest_access_demo = true;
    }

    /// When true, the next successful STEP import runs Rohteil + Auto-Plan + Bahnen.
    pub fn set_auto_plan_after_import(&mut self, enabled: bool) {
        self.auto_plan_after_import = enabled;
    }

    /// Seek playback progress after `--auto-plan` prepares the feature view (0=start, 1=end).
    pub fn set_seek_playback_after_plan(&mut self, progress: Option<f64>) {
        self.automation |= progress.is_some();
        self.seek_playback_after_plan = progress.map(|p| p.clamp(0.0, 1.0));
    }

    /// A second start with the same model comes to this window.
    pub fn enter_running(&mut self, ctx: &egui::Context) {
        let ctx = ctx.clone();
        self.running = crate::app::running::Running::enter(move || ctx.request_repaint());
    }

    /// A second start handed over its model: this window to the front at
    /// once, the question when nothing else is going on.
    fn frame_sent_again(&mut self, ctx: &egui::Context) {
        let Some(running) = self.running.as_ref() else { return };
        let asked = running.asked();
        if !asked.is_empty() {
            ctx.send_viewport_cmd(egui::ViewportCommand::Minimized(false));
            ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
            // Where the desktop does not let a window come forward by itself.
            ctx.send_viewport_cmd(egui::ViewportCommand::RequestUserAttention(egui::UserAttentionType::Informational));
            self.state.status = t!("reload.waiting").into();
            for path in asked {
                if !self.sent_again.contains(&path) {
                    self.sent_again.push(path);
                }
            }
        }
        let busy = self.importing
            || self.quit_prompt
            || self.pending_open.is_some()
            || self.pending_auto_plan
            || self.plan_run.as_ref().is_some_and(|r| r.busy())
            || self.paths_run.as_ref().is_some_and(|r| r.busy());
        if !busy && !self.sent_again.is_empty() && self.state.can_ask_reload() {
            let path = self.sent_again.remove(0);
            if self.state.document.is_some() {
                self.state.ask_reload(&path);
            } else {
                // Closed here in the meantime: room for it.
                self.queue_open(path);
            }
        }
    }

    /// Queue a STEP path for import on the next UI tick (e.g. `--open`).
    pub fn queue_open(&mut self, path: std::path::PathBuf) {
        self.pending_open = Some(path);
    }

    /// Phase 10.4: queue synthetic RestVolume3D demo (kind, cell_mm) on next tick.
    pub fn queue_restmesh_demo(&mut self, kind: String, cell_mm: f64) {
        self.pending_restmesh_demo = Some((kind, cell_mm));
    }

    /// Phase 10.5: queue 1-based operation indices to select via GUI callback after plan/demo.
    pub fn queue_select_ops(&mut self, indices: Vec<usize>) {
        self.automation |= !indices.is_empty();
        self.pending_select_ops = indices;
    }

    /// Phase 10.5: `iso|top|side|detail|section` after content is ready.
    pub fn queue_camera_view(&mut self, view: String) {
        self.pending_camera_view = Some(view);
    }

    /// `--record-demo <dir>`: play load → stock → plan → paths → simulation
    /// and write the frames into `dir`.
    pub fn set_record_demo(&mut self, dir: std::path::PathBuf) {
        self.recorder = Some(crate::app::demo_recorder::DemoRecorder::new(dir));
        self.recording = true;
    }

    /// Advance the recording; close the app when it is done.
    fn frame_recorder(&mut self, ctx: &egui::Context) {
        let Some(mut rec) = self.recorder.take() else { return };
        let view = crate::app::demo_recorder::AppView {
            importing: self.importing || self.pending_open.is_some(),
            plan_busy: self.plan_run.is_some(),
            paths_busy: self.paths_run.is_some(),
        };
        rec.frame(ctx, &mut self.state, view);
        if rec.done() {
            self.quit_confirmed = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        } else {
            self.recorder = Some(rec);
        }
    }

    /// Phase 10.5: quit after `ms` for screenshot automation.
    pub fn set_auto_exit_ms(&mut self, ms: u64) {
        self.auto_exit_at = Some(Instant::now() + Duration::from_millis(ms));
    }

    /// Phase 14.32.3 Korrektur 2 — hide Restmaterial mesh so Feed/Rapid overlays are readable.
    pub fn set_hide_restmaterial(&mut self, hide: bool) {
        if hide {
            self.state.cam.show_remaining_mesh = false;
            self.display_forced = true;
        }
    }

    /// Phase 14.24 — CLI visibility for safety overlays (no CAM mutation).
    /// `spec`: `all` | `none` | comma list of `keepouts`,`islands`,`uncertain`.
    pub fn set_safety_overlay_visibility(&mut self, spec: &str) {
        let s = spec.trim().to_ascii_lowercase();
        if s.is_empty() || s == "all" {
            self.state.cam.show_keepouts = true;
            self.state.cam.show_material_islands = true;
            self.state.cam.show_uncertain = true;
            return;
        }
        if s == "none" || s == "off" {
            self.state.cam.show_keepouts = false;
            self.state.cam.show_material_islands = false;
            self.state.cam.show_uncertain = false;
            return;
        }
        self.state.cam.show_keepouts = false;
        self.state.cam.show_material_islands = false;
        self.state.cam.show_uncertain = false;
        for part in s.split(',') {
            match part.trim() {
                "keepouts" | "keepout" => self.state.cam.show_keepouts = true,
                "islands" | "island" | "material" => self.state.cam.show_material_islands = true,
                "uncertain" | "warn" => self.state.cam.show_uncertain = true,
                _ => {}
            }
        }
    }

    /// Phase 14.25 — CLI visibility for collision diagnostic overlays (no CAM mutation).
    /// `spec`: `all` | `none` | comma list of `collisions`,`clearance`,`uncertain`,`segments`.
    pub fn set_collision_overlay_visibility(&mut self, spec: &str) {
        let s = spec.trim().to_ascii_lowercase();
        if s.is_empty() || s == "all" {
            self.state.cam.show_collisions = true;
            self.state.cam.show_clearance_warnings = true;
            self.state.cam.show_uncertain_collisions = true;
            self.state.cam.show_collision_segments = true;
            return;
        }
        if s == "none" || s == "off" {
            self.state.cam.show_collisions = false;
            self.state.cam.show_clearance_warnings = false;
            self.state.cam.show_uncertain_collisions = false;
            self.state.cam.show_collision_segments = false;
            return;
        }
        self.state.cam.show_collisions = false;
        self.state.cam.show_clearance_warnings = false;
        self.state.cam.show_uncertain_collisions = false;
        self.state.cam.show_collision_segments = false;
        for part in s.split(',') {
            match part.trim() {
                "collisions" | "collision" | "confirmed" => self.state.cam.show_collisions = true,
                "clearance" | "nearmiss" | "near-miss" => {
                    self.state.cam.show_clearance_warnings = true
                }
                "uncertain" | "warn" => self.state.cam.show_uncertain_collisions = true,
                "segments" | "segment" => self.state.cam.show_collision_segments = true,
                _ => {}
            }
        }
    }

    pub fn set_sync_log_path(&mut self, path: std::path::PathBuf) {
        self.sync_log_path = Some(path);
    }

    fn append_sync_log(&self, line: &str) {
        let Some(path) = self.sync_log_path.as_ref() else {
            return;
        };
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        use std::io::Write;
        if let Ok(mut f) = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
        {
            let _ = writeln!(f, "{line}");
        }
    }

    /// Phase 13.2 GUI sequence — same CamSession methods as CAM-panel buttons.
    fn run_pending_rest_preflight_demo(&mut self, ctx: &egui::Context) {
        if !self.pending_rest_preflight_demo {
            return;
        }
        if self.importing || self.pending_open.is_some() || self.pending_auto_plan {
            ctx.request_repaint();
            return;
        }
        if self.state.cam.pending_seek_progress.is_some() {
            ctx.request_repaint();
            return;
        }
        if self.state.document.is_none() {
            self.rest_preflight_demo_attempts = self.rest_preflight_demo_attempts.saturating_add(1);
            if self.rest_preflight_demo_attempts > 120 {
                self.pending_rest_preflight_demo = false;
                self.append_sync_log("REST_PREFLIGHT_DEMO FAIL: kein STEP-Dokument");
                eprintln!("cam-develop: rest-preflight-demo: kein Dokument");
            }
            ctx.request_repaint();
            return;
        }
        if self.state.cam.stock.is_none() {
            self.append_sync_log("REST_PREFLIGHT_DEMO FAIL: kein Rohteil");
            self.pending_rest_preflight_demo = false;
            return;
        }
        // Guarantee a RemainingMaterial slab for the GUI sequence: expand stock in +X
        // and rebuild a virgin RestVolume3D (no toolpath carve) so Soll/Ist sees rest.
        {
            // One-sided +X overhang (Phase 13.1/13.2 E2E geometry) — avoids a ring
            // silhouette that StockClearing would expand over the Soll.
            let finished = self
                .state
                .document
                .as_ref()
                .and_then(|d| d.bounding_box)
                .unwrap_or_else(|| self.state.cam.stock.as_ref().unwrap().aabb);
            let pad = 12.0;
            let aabb = crate::geometry::bounding_box::Aabb {
                min: finished.min,
                max: glam::dvec3(finished.max.x + pad, finished.max.y, finished.max.z),
            };
            match self
                .state
                .cam
                .set_stock_from_aabb(&mut self.state.scene, aabb, 0.0)
            {
                Ok(_) => {
                    // Virgin Occupancy only — do not carve planned toolpaths for this demo.
                    if let Some(stock) = self.state.cam.stock.clone() {
                        let vol =
                            crate::cam::rest_volume3d::RestVolume3D::from_stock_ex(&stock, 1.5, 48);
                        self.state.cam.rest3d = Some(vol);
                        self.state.cam.invalidate_rest_material_comparison();
                    }
                    {
                        use crate::cam::tool::{CuttingToolSpec, ToolKind};
                        use crate::scene::object_id::ToolId;
                        let id = ToolId(13_200);
                        let mut t = CuttingToolSpec::end_mill(id, "Demo-EM2", 2.0);
                        t.flute_length = 80.0;
                        t.overall_length = 100.0;
                        t.kind = ToolKind::EndMill;
                        self.state.cam.tools.insert(id, t);
                    }
                    self.append_sync_log(&format!(
                        "REST_PREFLIGHT_DEMO side_slab +{pad}mm X · virgin RestVolume3D · Demo-EM2"
                    ));
                }
                Err(e) => {
                    self.append_sync_log(&format!("REST_PREFLIGHT_DEMO FAIL stock: {e}"));
                    self.pending_rest_preflight_demo = false;
                    return;
                }
            }
        }
        self.state.ribbon_tab = RibbonTab::Pruefen;
        self.state.cam.show_rest_components = true;
        self.state.cam.show_deviation_overlay = true;

        eprintln!("cam-develop: rest-preflight-demo: 1 Soll/Ist-Diagnose");
        let cmp_msg = {
            let doc = self.state.document.as_ref().unwrap();
            match self
                .state
                .cam
                .run_rest_material_comparison(doc, &self.state.scene)
            {
                Ok(m) => m,
                Err(e) => {
                    self.append_sync_log(&format!("REST_PREFLIGHT_DEMO FAIL diagnose: {e}"));
                    self.state.status = format!("Demo Diagnose: {e}");
                    self.pending_rest_preflight_demo = false;
                    return;
                }
            }
        };
        self.append_sync_log(&format!("REST_PREFLIGHT_DEMO diagnose: {cmp_msg}"));

        eprintln!("cam-develop: rest-preflight-demo: 2 Komponenten");
        let comp_msg = match self.state.cam.extract_rest_material_components() {
            Ok(m) => m,
            Err(e) => {
                self.append_sync_log(&format!("REST_PREFLIGHT_DEMO FAIL components: {e}"));
                self.state.status = format!("Demo Komponenten: {e}");
                self.pending_rest_preflight_demo = false;
                return;
            }
        };
        self.append_sync_log(&format!("REST_PREFLIGHT_DEMO components: {comp_msg}"));

        eprintln!("cam-develop: rest-preflight-demo: 3 Kandidaten");
        let cand_msg = {
            let doc = self.state.document.as_ref().unwrap();
            self.state.cam.rest_part_features = self.state.cam_engine.features.clone();
            match self.state.cam.evaluate_rest_machining_candidates(doc) {
                Ok(m) => m,
                Err(e) => {
                    self.append_sync_log(&format!("REST_PREFLIGHT_DEMO FAIL candidates: {e}"));
                    self.state.status = format!("Demo Kandidaten: {e}");
                    self.pending_rest_preflight_demo = false;
                    return;
                }
            }
        };
        self.append_sync_log(&format!("REST_PREFLIGHT_DEMO candidates: {cand_msg}"));

        // Prefer Demo-EM2 (Ø2) when present.
        let idx = self
            .state
            .cam
            .rest_candidates
            .iter()
            .position(|c| {
                c.tool_name.as_deref() == Some("Demo-EM2")
                    && matches!(
                        c.status,
                        crate::cam::rest_machining::RestMachiningStatus::Feasible
                            | crate::cam::rest_machining::RestMachiningStatus::Limited
                    )
            })
            .or_else(|| {
                self.state.cam.rest_candidates.iter().position(|c| {
                    matches!(
                        c.status,
                        crate::cam::rest_machining::RestMachiningStatus::Feasible
                            | crate::cam::rest_machining::RestMachiningStatus::Limited
                    )
                })
            });
        self.state.cam.selected_rest_candidate = idx;
        eprintln!("cam-develop: rest-preflight-demo: 4 Vorabprüfung");
        match idx {
            Some(i) => {
                let doc = self.state.document.as_ref().unwrap();
                match self
                    .state
                    .cam
                    .preflight_rest_candidate(i, doc, &self.state.scene)
                {
                    Ok(m) => {
                        self.append_sync_log(&format!("REST_PREFLIGHT_DEMO preflight: {m}"));
                        self.state.status = format!("Demo Preflight: {m}");
                    }
                    Err(e) => {
                        self.append_sync_log(&format!("REST_PREFLIGHT_DEMO FAIL preflight: {e}"));
                        self.state.status = format!("Demo Preflight: {e}");
                    }
                }
            }
            None => {
                let statuses: Vec<_> = self
                    .state
                    .cam
                    .rest_candidates
                    .iter()
                    .map(|c| c.status.label_de())
                    .collect();
                self.append_sync_log(&format!(
                    "REST_PREFLIGHT_DEMO no_feasible statuses={statuses:?}"
                ));
                self.state.status =
                    "Demo: kein machbarer Kandidat (Ablehnung sichtbar im Panel)".into();
            }
        }

        // Do not auto-commit — Übernehmen remains an explicit user action.
        self.append_sync_log("REST_PREFLIGHT_DEMO OK (commit bewusst nicht automatisch)");
        self.pending_rest_preflight_demo = false;
        self.state.meshes_dirty = true;
        let shot = crate::cam::cache_dir().join("phase13_2/gui/02_preflight_panel.png");
        self.pending_gui_screenshot = Some(shot);
        ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(Default::default()));
        ctx.request_repaint();
    }

    fn run_pending_rest_contour_demo(&mut self, ctx: &egui::Context) {
        if !self.pending_rest_contour_demo {
            return;
        }
        if self.pending_gui_screenshot.is_some() {
            ctx.request_repaint();
            return;
        }
        if self.importing || self.pending_open.is_some() || self.pending_auto_plan {
            ctx.request_repaint();
            return;
        }
        if self.state.cam.pending_seek_progress.is_some() {
            ctx.request_repaint();
            return;
        }
        if self.state.document.is_none() {
            self.rest_contour_demo_attempts = self.rest_contour_demo_attempts.saturating_add(1);
            if self.rest_contour_demo_attempts > 120 {
                self.pending_rest_contour_demo = false;
                self.append_sync_log(if self.rest_adaptive_demo {
                    "REST_ADAPTIVE_DEMO FAIL: kein STEP-Dokument"
                } else {
                    "REST_CONTOUR_DEMO FAIL: kein STEP-Dokument"
                });
            }
            ctx.request_repaint();
            return;
        }

        let adaptive = self.rest_adaptive_demo;
        let gui_dir = crate::cam::cache_dir().join(if adaptive { "phase13_19/gui" } else { "phase13_13_1/gui" });
        let _ = std::fs::create_dir_all(&gui_dir);
        let tag = if adaptive {
            "REST_ADAPTIVE_DEMO"
        } else {
            "REST_CONTOUR_DEMO"
        };

        match self.rest_contour_demo_stage {
            0 => {
                // Setup elongated side-slab Remaining + Demo-EM2, then Diagnose→Kandidaten→Preflight.
                let finished = match self.state.document.as_ref().and_then(|d| d.bounding_box) {
                    Some(bb) => bb,
                    None => {
                        self.append_sync_log(&format!("{tag} FAIL: keine Bauteil-BoundingBox"));
                        self.pending_rest_contour_demo = false;
                        return;
                    }
                };
                let pad = 20.0;
                let aabb = crate::geometry::bounding_box::Aabb {
                    min: finished.min,
                    max: glam::dvec3(finished.max.x + pad, finished.max.y, finished.max.z),
                };
                if let Err(e) = self
                    .state
                    .cam
                    .set_stock_from_aabb(&mut self.state.scene, aabb, 0.0)
                {
                    self.append_sync_log(&format!("{tag} FAIL stock: {e}"));
                    self.pending_rest_contour_demo = false;
                    return;
                }
                if let Some(stock) = self.state.cam.stock.clone() {
                    // Phase 13.14.3: Occupancy fine enough for engage proof
                    // (half-cell ≤ 0.5·0.3·D ≈ 0.3 mm) without over-triggering gouge.
                    let vol =
                        crate::cam::rest_volume3d::RestVolume3D::from_stock_ex(&stock, 0.5, 96);
                    self.state.cam.rest3d = Some(vol);
                    self.state.cam.invalidate_rest_material_comparison();
                }
                {
                    use crate::cam::tool::{CuttingToolSpec, ToolKind};
                    use crate::scene::object_id::ToolId;
                    let id = ToolId(13_400);
                    let mut t = CuttingToolSpec::end_mill(id, "Demo-EM2", 2.0);
                    t.flute_length = 80.0;
                    t.overall_length = 100.0;
                    t.kind = ToolKind::EndMill;
                    self.state.cam.tools.insert(id, t);
                    // Oversized tool for reject display later.
                    let id_big = ToolId(13_401);
                    let mut big = CuttingToolSpec::end_mill(id_big, "Demo-EM25", 25.0);
                    big.flute_length = 80.0;
                    big.overall_length = 100.0;
                    big.kind = ToolKind::EndMill;
                    self.state.cam.tools.insert(id_big, big);
                }
                self.state.ribbon_tab = RibbonTab::Pruefen;
                self.state.cam.show_rest_components = true;
                self.state.cam.show_deviation_overlay = true;

                let doc = self.state.document.as_ref().unwrap();
                let diag = match self
                    .state
                    .cam
                    .run_rest_material_comparison(doc, &self.state.scene)
                {
                    Ok(m) => m,
                    Err(e) => {
                        self.append_sync_log(&format!("{tag} FAIL diagnose: {e}"));
                        self.pending_rest_contour_demo = false;
                        return;
                    }
                };
                self.append_sync_log(&format!("{tag} diagnose: {diag}"));
                let comp = match self.state.cam.extract_rest_material_components() {
                    Ok(m) => m,
                    Err(e) => {
                        self.append_sync_log(&format!("{tag} FAIL components: {e}"));
                        self.pending_rest_contour_demo = false;
                        return;
                    }
                };
                self.append_sync_log(&format!("{tag} components: {comp}"));
                self.state.cam.rest_part_features = self.state.cam_engine.features.clone();
                let cand_msg = match self.state.cam.evaluate_rest_machining_candidates(doc) {
                    Ok(m) => m,
                    Err(e) => {
                        self.append_sync_log(&format!("{tag} FAIL candidates: {e}"));
                        self.pending_rest_contour_demo = false;
                        return;
                    }
                };
                self.append_sync_log(&format!("{tag} candidates: {cand_msg}"));
                let want_kind = if adaptive {
                    crate::cam::operations::OperationKind::AdaptiveClearing
                } else {
                    crate::cam::operations::OperationKind::ContourMilling
                };
                for (i, c) in self.state.cam.rest_candidates.iter().enumerate() {
                    if c.operation_kind == Some(want_kind) {
                        self.append_sync_log(&format!(
                            "{tag} cand i={i} kind={} status={} z_band={:?} z=[{:?},{:?}]",
                            want_kind.label(),
                            c.status.label_de(),
                            c.z_band_id,
                            c.z_band_z_min_mm,
                            c.z_band_z_max_mm
                        ));
                    }
                }

                let idx = self.state.cam.rest_candidates.iter().position(|c| {
                    c.operation_kind == Some(want_kind)
                        && c.tool_name.as_deref() == Some("Demo-EM2")
                        && matches!(
                            c.status,
                            crate::cam::rest_machining::RestMachiningStatus::Feasible
                                | crate::cam::rest_machining::RestMachiningStatus::Limited
                        )
                });
                let Some(i) = idx else {
                    self.append_sync_log(&format!(
                        "{tag} FAIL: kein {}-Kandidat",
                        want_kind.label()
                    ));
                    self.pending_rest_contour_demo = false;
                    return;
                };
                self.state.cam.selected_rest_candidate = Some(i);
                match self
                    .state
                    .cam
                    .preflight_rest_candidate(i, doc, &self.state.scene)
                {
                    Ok(m) => {
                        self.append_sync_log(&format!("{tag} preflight: {m}"));
                        self.state.status = format!("{tag} Preflight: {m}");
                    }
                    Err(e) => {
                        self.append_sync_log(&format!("{tag} FAIL preflight: {e}"));
                        self.pending_rest_contour_demo = false;
                        return;
                    }
                }
                let accepted = self
                    .state
                    .cam
                    .last_rest_preflight
                    .as_ref()
                    .map(|p| p.preflight.status.is_accepted())
                    .unwrap_or(false);
                if !accepted {
                    self.append_sync_log(&format!("{tag} FAIL: Preflight nicht Accepted"));
                    self.pending_rest_contour_demo = false;
                    return;
                }
                if adaptive {
                    // No NC file here (W1.4, accepted 2026-12-05): every NC
                    // write goes through the export gate; the demo only checks
                    // the prepared export in memory.
                    self.append_sync_log(&format!("{tag} export: über die Exportfreigabe, nicht in der Demo"));
                    let identity_pkg = self.state.cam.last_rest_preflight.clone();
                    let wcs_cases: [(&str, crate::cam::wcs::WcsFrame); 3] = [
                        (
                            "translation",
                            crate::cam::wcs::WcsFrame {
                                origin: glam::dvec3(3.0, -2.0, 0.5),
                                orientation: glam::DQuat::IDENTITY,
                            },
                        ),
                        (
                            "rotation",
                            crate::cam::wcs::WcsFrame::try_from_origin_matrix(
                                glam::DVec3::ZERO,
                                glam::DMat3::from_rotation_z(0.12),
                            )
                            .expect("rigid rotation WCS"),
                        ),
                        (
                            "combo",
                            crate::cam::wcs::WcsFrame::try_from_origin_matrix(
                                glam::dvec3(1.5, 0.5, 0.0),
                                glam::DMat3::from_rotation_z(-0.08),
                            )
                            .expect("rigid combo WCS"),
                        ),
                    ];
                    for (label, frame) in &wcs_cases {
                        match self.state.cam.preflight_rest_candidate_with_export_wcs(
                            i,
                            doc,
                            &self.state.scene,
                            *frame,
                        ) {
                            Ok(m) => self.append_sync_log(&format!("{tag} preflight {label}: {m}")),
                            Err(e) => {
                                self.append_sync_log(&format!("{tag} FAIL preflight {label}: {e}"));
                                continue;
                            }
                        }
                        let ok_status = self
                            .state
                            .cam
                            .last_rest_preflight
                            .as_ref()
                            .map(|p| {
                                p.preflight.status.is_accepted()
                                    && p.preflight.collision_status
                                        == Some(crate::cam::rest_machining::CollisionStatus::Clear)
                            })
                            .unwrap_or(false);
                        if !ok_status {
                            self.append_sync_log(&format!(
                                "{tag} FAIL {label}: not Accepted/Clear"
                            ));
                            continue;
                        }
                        // The prepared export's round trip, in memory only (no NC file).
                        if let Some(prep) = self
                            .state
                            .cam
                            .last_rest_preflight
                            .as_ref()
                            .and_then(|p| p.prepared_export.clone())
                        {
                            let text = prep.format_gcode();
                            match crate::cam::parse_cam_develop_export(&text) {
                                Ok(parsed) => {
                                    let max_e = prep
                                        .wcs_points()
                                        .iter()
                                        .zip(parsed.iter())
                                        .map(|(a, b)| (a.position - b.position).length())
                                        .fold(0.0_f64, f64::max);
                                    self.append_sync_log(&format!(
                                        "{tag} prepared {label}: points={} max_e={max_e:.3e} (kein NC geschrieben)",
                                        prep.wcs_points().len()
                                    ));
                                }
                                Err(e) => self.append_sync_log(&format!("{tag} FAIL prepared {label}: {e}")),
                            }
                        }
                    }
                    // Restore identity package so commit matches the first Accepted path.
                    self.state.cam.last_rest_preflight = identity_pkg;
                }
                self.rest_contour_demo_stage = 1;
                self.rest_contour_after_shot = Some(2);
                let shot1 = if adaptive {
                    "01_adaptive_preflight.ppm"
                } else {
                    "01_contour_preflight.ppm"
                };
                self.pending_gui_screenshot = Some(gui_dir.join(shot1));
                ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(Default::default()));
                ctx.request_repaint();
            }
            2 => {
                // Explicit commit via session API used by the Übernehmen button.
                match self.state.cam.commit_rest_preflight(&mut self.state.scene) {
                    Ok(m) => {
                        self.append_sync_log(&format!("{tag} commit: {m}"));
                        self.state.status = format!("{tag} Commit: {m}");
                        self.state.meshes_dirty = true;
                    }
                    Err(e) => {
                        self.append_sync_log(&format!("{tag} FAIL commit: {e}"));
                        self.pending_rest_contour_demo = false;
                        return;
                    }
                }
                let doc = self.state.document.as_ref().unwrap();
                match self
                    .state
                    .cam
                    .run_rest_material_comparison(doc, &self.state.scene)
                {
                    Ok(m) => {
                        self.append_sync_log(&format!("{tag} rediagnose: {m}"));
                    }
                    Err(e) => {
                        self.append_sync_log(&format!("{tag} FAIL rediagnose: {e}"));
                        self.pending_rest_contour_demo = false;
                        return;
                    }
                }
                let _ = self.state.cam.extract_rest_material_components();
                self.state.cam.rest_part_features = self.state.cam_engine.features.clone();
                let _ = self.state.cam.evaluate_rest_machining_candidates(doc);
                // Select a rejected oversized candidate for GUI reject display.
                let reject_idx = self.state.cam.rest_candidates.iter().position(|c| {
                    matches!(
                        c.status,
                        crate::cam::rest_machining::RestMachiningStatus::ToolTooLarge
                            | crate::cam::rest_machining::RestMachiningStatus::InsufficientSafeRegion
                    )
                });
                if let Some(ri) = reject_idx {
                    self.state.cam.selected_rest_candidate = Some(ri);
                    self.append_sync_log(&format!(
                        "{tag} reject_candidate idx={ri} status={}",
                        self.state.cam.rest_candidates[ri].status.label_de()
                    ));
                }
                self.rest_contour_demo_stage = 3;
                self.rest_contour_after_shot = Some(4);
                let shot2 = if adaptive {
                    "02_adaptive_commit_rediagnose.ppm"
                } else {
                    "02_contour_commit_rediagnose.ppm"
                };
                self.pending_gui_screenshot = Some(gui_dir.join(shot2));
                ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(Default::default()));
                ctx.request_repaint();
            }
            1 | 3 => {
                // Waiting for screenshot capture to advance stage via rest_contour_after_shot.
                ctx.request_repaint();
            }
            4 => {
                self.append_sync_log(&format!("{tag} OK"));
                self.pending_rest_contour_demo = false;
                self.rest_contour_demo_stage = 5;
                eprintln!(
                    "cam-develop: {} complete",
                    if adaptive {
                        "rest-adaptive-demo"
                    } else {
                        "rest-contour-demo"
                    }
                );
            }
            _ => {
                self.pending_rest_contour_demo = false;
            }
        }
    }

    fn run_pending_rest_global_demo(&mut self, ctx: &egui::Context) {
        if !self.pending_rest_global_demo {
            return;
        }
        if self.pending_gui_screenshot.is_some() {
            ctx.request_repaint();
            return;
        }
        if self.importing || self.pending_open.is_some() || self.pending_auto_plan {
            ctx.request_repaint();
            return;
        }
        if self.state.cam.pending_seek_progress.is_some() {
            ctx.request_repaint();
            return;
        }
        if self.state.document.is_none() {
            self.rest_global_demo_attempts = self.rest_global_demo_attempts.saturating_add(1);
            if self.rest_global_demo_attempts > 120 {
                self.pending_rest_global_demo = false;
                self.append_sync_log(if self.rest_access_demo {
                    "REST_ACCESS_DEMO FAIL: kein STEP-Dokument"
                } else {
                    "REST_GLOBAL_DEMO FAIL: kein STEP-Dokument"
                });
            }
            ctx.request_repaint();
            return;
        }

        let gui_dir = if self.rest_access_demo {
            // Phase 13.10 reuses the access demo pipeline; artefacts under phase13_10/gui.
            crate::cam::cache_dir().join("phase13_10/gui")
        } else {
            crate::cam::cache_dir().join("phase13_6/gui")
        };
        let _ = std::fs::create_dir_all(&gui_dir);
        let demo_tag = if self.rest_access_demo {
            "REST_SWEPT_DEMO"
        } else {
            "REST_GLOBAL_DEMO"
        };

        match self.rest_global_demo_stage {
            0 => {
                let finished = match self.state.document.as_ref().and_then(|d| d.bounding_box) {
                    Some(bb) => bb,
                    None => {
                        self.append_sync_log(&format!(
                            "{demo_tag} FAIL: keine Bauteil-BoundingBox"
                        ));
                        self.pending_rest_global_demo = false;
                        return;
                    }
                };
                // Elongated +X side slab (same envelope as Phase-13.4 Contour demo) —
                // adaptive class + multi-strategy candidates; Preflight-safe Contour.
                let pad = 20.0;
                let aabb = crate::geometry::bounding_box::Aabb {
                    min: finished.min,
                    max: glam::dvec3(finished.max.x + pad, finished.max.y, finished.max.z),
                };
                if let Err(e) = self
                    .state
                    .cam
                    .set_stock_from_aabb(&mut self.state.scene, aabb, 0.0)
                {
                    self.append_sync_log(&format!("{demo_tag} FAIL stock: {e}"));
                    self.pending_rest_global_demo = false;
                    return;
                }
                if let Some(stock) = self.state.cam.stock.clone() {
                    let vol =
                        crate::cam::rest_volume3d::RestVolume3D::from_stock_ex(&stock, 1.5, 48);
                    self.state.cam.rest3d = Some(vol);
                    self.state.cam.invalidate_rest_material_comparison();
                }
                {
                    use crate::cam::tool::{CuttingToolSpec, ToolKind};
                    use crate::scene::object_id::ToolId;
                    // Clear library tools so ranking only sees demo tools.
                    self.state.cam.tools.clear();
                    let id = ToolId(13_500);
                    let mut t = CuttingToolSpec::end_mill(id, "Global-EM2", 2.0);
                    t.flute_length = 80.0;
                    t.overall_length = 100.0;
                    t.kind = ToolKind::EndMill;
                    self.state.cam.tools.insert(id, t);
                    let id2 = ToolId(13_501);
                    let mut t2 = CuttingToolSpec::end_mill(id2, "Global-EM3", 3.0);
                    t2.flute_length = 80.0;
                    t2.overall_length = 100.0;
                    t2.kind = ToolKind::EndMill;
                    self.state.cam.tools.insert(id2, t2);
                }
                self.state.ribbon_tab = RibbonTab::Pruefen;
                self.state.cam.show_rest_components = true;
                self.state.cam.show_deviation_overlay = true;

                let doc = self.state.document.as_ref().unwrap();
                match self
                    .state
                    .cam
                    .run_rest_material_comparison(doc, &self.state.scene)
                {
                    Ok(m) => self.append_sync_log(&format!("{demo_tag} diagnose: {m}")),
                    Err(e) => {
                        self.append_sync_log(&format!("{demo_tag} FAIL diagnose: {e}"));
                        self.pending_rest_global_demo = false;
                        return;
                    }
                }
                self.state.cam.rest_part_features = self.state.cam_engine.features.clone();
                match self.state.cam.plan_global_rest_machining(
                    doc,
                    crate::cam::rest_machining::RestPlanScoreWeights::default(),
                    8,
                ) {
                    Ok(m) => {
                        self.append_sync_log(&format!("{demo_tag} plan: {m}"));
                        if let Some(f) = self.state.cam.rest_component_features.first() {
                            self.append_sync_log(&format!(
                                "{demo_tag} class={} vol={:.1} B={:.1}/{:.1} T={:.1} reach_hint",
                                f.class.label_de(),
                                f.volume_mm3,
                                f.min_width_mm,
                                f.max_width_mm,
                                f.max_depth_mm
                            ));
                        }
                        self.state.status = format!("{demo_tag} Plan: {m}");
                    }
                    Err(e) => {
                        self.append_sync_log(&format!("{demo_tag} FAIL plan: {e}"));
                        self.pending_rest_global_demo = false;
                        return;
                    }
                }
                match self
                    .state
                    .cam
                    .prepare_global_rest_step(doc, &self.state.scene)
                {
                    Ok(m) => {
                        self.append_sync_log(&format!("{demo_tag} prepare: {m}"));
                        if let Some(pkg) = self.state.cam.last_rest_preflight.as_ref() {
                            if let Some(msg) = &pkg.preflight.accessibility_message {
                                self.append_sync_log(&format!("{demo_tag} access: {msg}"));
                            }
                            if let Some(cs) = pkg.preflight.collision_status {
                                self.append_sync_log(&format!(
                                    "{demo_tag} collision: {}",
                                    cs.label_de()
                                ));
                            }
                        }
                        self.state.status = format!("{demo_tag} Schritt: {m}");
                    }
                    Err(e) => {
                        self.append_sync_log(&format!("{demo_tag} FAIL prepare: {e}"));
                        self.pending_rest_global_demo = false;
                        return;
                    }
                }
                let accepted = self
                    .state
                    .cam
                    .last_rest_preflight
                    .as_ref()
                    .map(|p| p.preflight.status.is_accepted())
                    .unwrap_or(false);
                if !accepted {
                    self.append_sync_log(&format!("{demo_tag} FAIL: Preflight nicht Accepted"));
                    self.pending_rest_global_demo = false;
                    return;
                }
                // Planned ≠ committed yet — Occupancy still pre-commit.
                self.rest_global_demo_stage = 1;
                self.rest_global_after_shot = Some(2);
                let shot = if self.rest_access_demo {
                    "01_access_reachable.ppm"
                } else {
                    "01_global_preflight.ppm"
                };
                self.pending_gui_screenshot = Some(gui_dir.join(shot));
                ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(Default::default()));
                ctx.request_repaint();
            }
            2 => {
                let doc = self.state.document.as_ref().unwrap();
                match self
                    .state
                    .cam
                    .commit_global_rest_step(doc, &mut self.state.scene)
                {
                    Ok(m) => {
                        self.append_sync_log(&format!("{demo_tag} commit: {m}"));
                        self.state.status = format!("{demo_tag} Commit: {m}");
                        self.state.meshes_dirty = true;
                    }
                    Err(e) => {
                        self.append_sync_log(&format!("{demo_tag} FAIL commit: {e}"));
                        self.pending_rest_global_demo = false;
                        return;
                    }
                }
                if let Some(plan) = self.state.cam.global_rest_plan.as_ref() {
                    self.append_sync_log(&format!(
                        "{demo_tag} audit iters={} comps={} planable={} tool_changes={}",
                        plan.audit.iterations,
                        plan.audit.components_at_start,
                        plan.audit.candidates_planable,
                        plan.audit.tool_changes
                    ));
                }
                self.rest_global_demo_stage = 3;
                self.rest_global_after_shot = Some(4);
                let shot = if self.rest_access_demo {
                    "02_access_after_commit.ppm"
                } else {
                    "02_global_commit_rediagnose.ppm"
                };
                self.pending_gui_screenshot = Some(gui_dir.join(shot));
                ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(Default::default()));
                ctx.request_repaint();
            }
            1 | 3 => {
                ctx.request_repaint();
            }
            4 => {
                self.append_sync_log(&format!("{demo_tag} OK"));
                self.pending_rest_global_demo = false;
                self.rest_global_demo_stage = 5;
                eprintln!(
                    "cam-develop: {} complete",
                    if self.rest_access_demo {
                        "rest-access-demo"
                    } else {
                        "rest-global-demo"
                    }
                );
            }
            _ => {
                self.pending_rest_global_demo = false;
            }
        }
    }

    fn apply_camera_view(&mut self, view: &str) {
        use crate::viewport::navigation::StandardView;
        let target = if let Some(r3) = self.state.cam.rest3d.as_ref() {
            r3.bounds.center()
        } else if let Some(stock) = self.state.cam.stock.as_ref() {
            stock.aabb.center()
        } else {
            glam::dvec3(20.0, 20.0, 10.0)
        };
        let span = if let Some(r3) = self.state.cam.rest3d.as_ref() {
            r3.bounds.size().length().max(20.0)
        } else {
            55.0
        };
        let cam = &mut self.state.viewport.camera;
        cam.target = target;
        match view {
            "top" => {
                cam.set_standard_view(StandardView::Top, span * 1.2);
                cam.ortho_height = span * 0.9;
            }
            "side" | "front" => {
                cam.set_standard_view(StandardView::Front, span * 1.2);
                cam.ortho_height = span * 0.85;
            }
            "detail" => {
                let dir = glam::dvec3(0.55, 0.35, 0.75).normalize();
                cam.look_along_feature(target, dir, span * 0.45);
            }
            "section" => {
                // Side-on through cavity centre (no clip plane in renderer).
                let dir = glam::dvec3(1.0, 0.05, 0.08).normalize();
                cam.look_along_feature(target, dir, span * 0.55);
            }
            _ => {
                // iso — slightly elevated so cavity floor is visible
                let dir = glam::dvec3(0.55, -0.55, 0.65).normalize();
                cam.look_along_feature(target, dir, span * 0.95);
            }
        }
        // Hide machine table / fixtures / tool for synthetic demos so cavity is readable.
        if self.state.cam.stock.is_some() && self.state.document.is_none() {
            self.display_forced = true;
            self.state.cam.show_machine_table = false;
            self.state.cam.show_fixtures = false;
            self.state.cam.show_tool_mesh = false;
            self.state.cam.show_tool_holder = false;
            self.state
                .cam
                .sync_machine_visibility(&mut self.state.scene);
            for &oid in self.state.cam.tool_objects.values() {
                let _ = self.state.scene.set_visible(oid, false);
            }
            self.state.meshes_dirty = true;
            // Prevent auto fit_scene from reframing to a hidden table AABB.
            self.state.viewport.fitted_once = true;
            if let Some(r3) = self.state.cam.rest3d.as_ref() {
                let t = r3.bounds.center();
                let span = r3.bounds.size().length().max(20.0);
                match view {
                    "top" => {
                        self.state.viewport.camera.target = t;
                        self.state.viewport.camera.set_standard_view(
                            crate::viewport::navigation::StandardView::Top,
                            span,
                        );
                        self.state.viewport.camera.ortho_height = span * 0.75;
                    }
                    "side" | "front" => {
                        // Look along +X so the L-path / calotte profile is edge-on.
                        self.state.viewport.camera.look_along_feature(
                            t,
                            glam::dvec3(1.0, 0.15, 0.12).normalize(),
                            span * 0.75,
                        );
                    }
                    "detail" => {
                        self.state.viewport.camera.look_along_feature(
                            t,
                            glam::dvec3(0.55, 0.35, 0.75).normalize(),
                            span * 0.4,
                        );
                    }
                    "section" => {
                        self.state.viewport.camera.look_along_feature(
                            t,
                            glam::dvec3(1.0, 0.02, 0.05).normalize(),
                            span * 0.5,
                        );
                    }
                    _ => {
                        self.state.viewport.camera.look_along_feature(
                            t,
                            glam::dvec3(0.6, -0.55, 0.55).normalize(),
                            span * 0.85,
                        );
                    }
                }
            }
        }
    }

    fn run_pending_auto_path_scan(&mut self) {
        if !self.pending_auto_path_scan {
            return;
        }
        if self.importing || self.pending_auto_plan || !self.pending_select_ops.is_empty() {
            return;
        }
        if self.state.cam.active_path().is_none() {
            return;
        }
        self.pending_auto_path_scan = false;
        let scan_result = self
            .state
            .cam
            .scan_active_path_collisions(Some(&self.state.cam_engine), &self.state.scene, false)
            .map(|r| (r.samples, r.hits.len()));
        match scan_result {
            Ok((samples, hits)) => {
                let status = self.state.cam.collision_diagnostic.check_status.label_de();
                let line = format!("auto-path-scan samples={samples} hits={hits} status={status}");
                self.append_sync_log(&line);
                eprintln!("cam-develop: {line}");
                self.state.status = self.state.cam.collision_diagnostic.source_summary.clone();
            }
            Err(e) => {
                eprintln!("cam-develop: auto-path-scan: {e}");
            }
        }
    }

    fn run_pending_select_ops(&mut self) {
        if self.importing || self.pending_auto_plan {
            return;
        }
        let has_ops = !self.state.cam_engine.operations.is_empty();
        if !self.pending_select_ops.is_empty() && !has_ops {
            return;
        }
        if !self.pending_select_ops.is_empty() {
            let indices = std::mem::take(&mut self.pending_select_ops);
            for idx in indices {
                let t0 = Instant::now();
                let snap = self.state.select_operation_gui_by_index(idx);
                let ms = t0.elapsed().as_secs_f64() * 1000.0;
                if let Some(s) = snap.as_ref() {
                    let line = format!("{} select_idx={idx} gui_ms={ms:.3}", s.to_log_line());
                    self.append_sync_log(&line);
                    eprintln!("cam-develop: {line}");
                } else {
                    let line = format!("FRAME_SYNC select_idx={idx} FAILED gui_ms={ms:.3}");
                    self.append_sync_log(&line);
                    eprintln!("cam-develop: {line}");
                }
            }
            // M58: screenshot automation — open the operation window.
            if std::env::var_os("CAM_DEVELOP_OPEN_OP_WINDOW").is_some() {
                if let Some(id) = self.state.cam_engine.selected_operation {
                    self.state.open_op_dialog(id);
                    if let Ok(page) = std::env::var("CAM_DEVELOP_OPEN_OP_WINDOW") {
                        if let (Some(d), Some(p)) = (
                            self.state.op_dialog.as_mut(),
                            crate::app::op_dialog::OpPage::GROUPS
                                .iter()
                                .flat_map(|(_, ps)| ps.iter().copied())
                                .find(|p| p.label().eq_ignore_ascii_case(&page)),
                        ) {
                            d.page = p;
                        }
                    }
                }
            }
            // Phase 14.23: activate_operation_toolpath resets playback — re-apply
            // --seek-playback after GUI select so mid-path screenshots stay valid.
            if let Some(p) = self.seek_playback_after_plan {
                self.state.cam.playback.progress = p;
                self.state.cam.playback.playing = false;
                self.state.cam.rebuild_heightfield(true);
                if self.state.cam.show_remaining_mesh {
                    let _ = self.state.cam.push_remaining_mesh(&mut self.state.scene);
                }
                self.state.meshes_dirty = true;
                eprintln!("cam-develop: re-seek after select progress={p:.2}");
                // M43c screenshot automation: play on from the seek position.
                if std::env::var("CAM_DEVELOP_AUTOPLAY").is_ok_and(|v| v == "1") {
                    self.state.cam.playback.playing = true;
                    self.state.ribbon_tab = crate::app::state::RibbonTab::Simulation;
                    eprintln!("cam-develop: autoplay from {p:.2}");
                }
            }
        }
        if let Some(view) = self.pending_camera_view.take() {
            // Apply only once content exists (ops or restmesh).
            if has_ops || self.state.cam.rest3d.is_some() {
                self.apply_camera_view(&view);
            } else {
                self.pending_camera_view = Some(view);
            }
        }
    }

    fn run_pending_auto_plan(&mut self) {
        // Plasma copies changed: the sheet is planned again.
        if std::mem::take(&mut self.state.plasma_replan) {
            self.pending_auto_plan = true;
        }
        if !self.pending_auto_plan {
            return;
        }
        self.pending_auto_plan = false;
        // Plasma machine: the plasma plan and its paths (stock = the plate).
        if self.state.cam.is_plasma() {
            if self.state.cam.stock.is_none() {
                let _ = crate::app::commands::create_stock_from_spec(&mut self.state);
            }
            let mut dialogs = crate::app::commands::NativeDialogs;
            for cmd in ["plan.auto", "plan.toolpaths"] {
                let mut cctx = crate::app::commands::CommandCtx::new(&mut dialogs, self.importing);
                crate::app::commands::run(cmd, &mut self.state, &mut cctx);
            }
            self.state.meshes_dirty = true;
            self.state.viewport.show_toolpaths = true;
            return;
        }
        let body_bb = stock_aabb_from_scene(&self.state);
        // Clamped on the rotary axis: the stock the plan would make is made
        // here, so that the chuck holds it before anything is planned.
        if let Some(bb) = body_bb.filter(|_| self.state.cam.rotary_mount.is_some() && self.state.cam.stock.is_none()) {
            if self.state.cam.set_stock_from_aabb(&mut self.state.scene, bb, 2.0).is_ok() {
                self.state.stock_origin = Some(crate::app::state::StockOrigin::Model { margin: 2.0 });
                let _ = self.state.after_stock_change(None);
            }
        }
        match self.state.cam.run_gui_plan_pipeline_ex(
            &mut self.state.cam_engine,
            &mut self.state.scene,
            self.state.document.as_ref(),
            body_bb,
            true,
        ) {
            Ok(report) => {
                self.state.status = report.status_line();
                self.state.meshes_dirty = true;
                self.state.viewport.show_toolpaths = true;
                // Phase 9.2: frame the preferred cutting path along its CutFrame so
                // Home/End playback differences are visible (not a distant iso view).
                if let Some((target, dir, span, name)) = self
                    .state
                    .cam
                    .prepare_playback_view(&self.state.cam_engine, &mut self.state.scene)
                {
                    self.state
                        .viewport
                        .camera
                        .look_along_feature(target, dir, span);
                    if let Some(p) = self.seek_playback_after_plan {
                        self.state.cam.playback.progress = p;
                        self.state.cam.playback.playing = false;
                        self.state.cam.rebuild_heightfield(true);
                        if self.state.cam.show_remaining_mesh {
                            let _ = self.state.cam.push_remaining_mesh(&mut self.state.scene);
                        }
                        eprintln!(
                            "cam-develop: --auto-plan {} · playback-view '{name}' along n={dir:?} · seek={p:.2}",
                            report.status_line()
                        );
                    } else {
                        eprintln!(
                            "cam-develop: --auto-plan {} · playback-view '{name}' along n={dir:?}",
                            report.status_line()
                        );
                    }
                    self.state.meshes_dirty = true;
                } else {
                    eprintln!("cam-develop: --auto-plan {}", report.status_line());
                }
            }
            Err(err) => {
                self.state.status = t!("app.auto_plan_error", err = &err);
                eprintln!("cam-develop: --auto-plan failed: {err}");
            }
        }
    }

    /// Auto-Plan: start the worker when asked, take its plan, draw the card.
    fn frame_plan_progress(&mut self, ctx: &egui::Context) {
        let now = ctx.input(|i| i.time);
        if std::mem::take(&mut self.state.plan_requested) && self.plan_run.as_ref().is_none_or(|r| !r.busy()) {
            self.plan_run = crate::app::plan_progress::PlanRun::start(&mut self.state, now);
        }
        if std::mem::take(&mut self.state.paths_requested) && self.paths_run.as_ref().is_none_or(|r| !r.busy()) {
            self.paths_run = Some(crate::app::plan_progress::PathsRun::start(&mut self.state, now));
        }
        if let Some(run) = self.paths_run.as_mut() {
            if !run.show(ctx, now) {
                self.paths_run = None;
            }
        }
        let Some(run) = self.plan_run.as_mut() else { return };
        let was_busy = run.busy();
        run.poll(&mut self.state, now);
        if was_busy && !run.busy() {
            self.state.meshes_dirty = true;
        }
        if !run.show(ctx, now) {
            self.plan_run = None;
        }
    }

    /// A DXF drawing: read it and ask for the plate thickness.
    fn open_dxf(&mut self, path: std::path::PathBuf) {
        match crate::cad::dxf::read_dxf(&path) {
            Ok(drawing) => {
                let target_dir = crate::cad::dxf::plate_dir(&path);
                self.state.dxf_import = Some(crate::app::state::DxfImport { path, drawing, target_dir, line: None });
            }
            Err(e) => {
                self.state.status = t!("app.import_failed", message = &e);
                self.state.error = Some(e);
                self.state.show_error_modal = true;
            }
        }
    }

    /// DXF → plate STEP (child process) → the usual import of that STEP.
    fn start_dxf_import(&mut self, dxf: std::path::PathBuf, thickness: f64) {
        if self.importing {
            return;
        }
        self.import_pose = None;
        self.import_note = None;
        self.importing = true;
        self.state.error = None;
        self.state.show_error_modal = false;
        self.state.status = t!("dxf.making", path = dxf.display());
        let tolerance = self.state.tessellation_tolerance;
        let (tx, rx) = mpsc::channel();
        self.import_rx = Some(rx);
        thread::spawn(move || {
            let msg = match crate::cad::dxf::plate_via_subprocess(&dxf, thickness) {
                Ok(path) => match import_worker::import_via_subprocess_posed(&path, tolerance, None) {
                    Ok((document, scene, duration)) => ImportMsg::Done { document, scene, duration, path, info: None },
                    Err(err) => ImportMsg::Failed { message: err.to_string() },
                },
                Err(message) => ImportMsg::Failed { message },
            };
            let _ = tx.send(msg);
        });
    }

    /// STL → solid STEP beside it (planes, cylinders, facets; in a worker
    /// thread), a relief where that fails → the usual import of that STEP.
    fn start_stl_import(&mut self, stl: std::path::PathBuf) {
        let unit = crate::cad::stl::StlUnit::from_setup();
        if self.importing {
            return;
        }
        self.import_pose = None;
        self.import_note = None;
        self.importing = true;
        self.state.error = None;
        self.state.show_error_modal = false;
        self.state.status = t!("stl.making", path = stl.display());
        let tolerance = self.state.tessellation_tolerance;
        let (tx, rx) = mpsc::channel();
        self.import_rx = Some(rx);
        thread::spawn(move || {
            let step = crate::cad::stl::step_path(&stl, unit);
            // No solid of a few faces (open, or free-form with thousands of
            // facets): a relief, machined from above on its mesh.
            let solid = crate::cad::stl::stl_to_step(&stl, &step, unit);
            let made = match solid {
                Ok(sum) => Ok((
                    step,
                    t!("stl.summary", triangles = sum.triangles, planes = sum.planes, cylinders = sum.cylinders).to_string(),
                )),
                Err(e) => {
                    let relief = crate::cad::relief::step_path(&stl, unit);
                    match crate::cad::relief::stl_to_relief(&stl, &relief, unit) {
                        Ok(sum) => Ok((
                            relief,
                            t!(
                                "stl.relief_summary",
                                triangles = sum.triangles,
                                x = format!("{:.1}", sum.size.x),
                                y = format!("{:.1}", sum.size.y),
                                z = format!("{:.1}", sum.size.z),
                                why = e
                            )
                            .to_string(),
                        )),
                        Err(_) => Err(e),
                    }
                }
            };
            let msg = match made.map(|(step, info)| match unit {
                crate::cad::stl::StlUnit::Mm => (step, info),
                crate::cad::stl::StlUnit::Inch => (step, format!("{info} {}", t!("stl.from_inch"))),
            }) {
                Ok((step, info)) => match import_worker::import_via_subprocess_posed(&step, tolerance, None) {
                    Ok((document, scene, duration)) => {
                        ImportMsg::Done { document, scene, duration, path: step, info: Some(info) }
                    }
                    Err(err) => ImportMsg::Failed { message: err.to_string() },
                },
                Err(e) => ImportMsg::Failed { message: t!("stl.failed", e = e) },
            };
            let _ = tx.send(msg);
        });
    }

    /// Waiter thread only — OCCT runs exclusively in the child process.
    fn start_import(&mut self, path: std::path::PathBuf) {
        // Another part: the clampings were of the one before.
        self.state.clampings.clear();
        self.state.active_clamping = 0;
        self.state.confirm_delete_clamping = None;
        self.state.clamping_delete = false;
        self.state.question = None;
        self.state.cam.done_in_earlier_clamping.clear();
        self.start_import_posed(path, None, None);
    }

    /// Import with the model placed by `pose` (re-import in a new pose).
    fn start_import_posed(&mut self, path: std::path::PathBuf, pose: Option<glam::DMat4>, note: Option<String>) {
        if self.importing {
            return;
        }
        self.import_pose = pose;
        self.import_note = note;
        self.importing = true;
        self.state.error = None;
        self.state.show_error_modal = false;
        self.state.status = t!("app.importing", path = path.display());
        let tolerance = self.state.tessellation_tolerance;
        let pose = self.import_pose;
        let (tx, rx) = mpsc::channel();
        self.import_rx = Some(rx);

        thread::spawn(
            move || match import_worker::import_via_subprocess_posed(&path, tolerance, pose) {
                Ok((document, scene, duration)) => {
                    let _ = tx.send(ImportMsg::Done {
                        document,
                        scene,
                        duration,
                        path,
                        info: None,
                    });
                }
                Err(err) => {
                    let _ = tx.send(ImportMsg::Failed {
                        message: err.to_string(),
                    });
                }
            },
        );
    }

    fn poll_import(&mut self) {
        let Some(rx) = self.import_rx.as_ref() else {
            return;
        };
        match rx.try_recv() {
            Ok(ImportMsg::Done {
                document,
                scene,
                duration,
                path,
                info,
            }) => {
                // Free previous GPU buffers before swapping models.
                if let Some(gpu) = self.gpu.as_mut() {
                    gpu.clear_meshes();
                }
                self.state.status = t!(
                    "app.import_ok",
                    bodies = document.bodies.len(),
                    faces = document.face_count(),
                    meshes = scene.render_meshes.len(),
                    tris = document.triangle_count(),
                    secs = format!("{:.2}", duration.as_secs_f64())
                );
                if let Some(info) = info {
                    self.state.status = format!("{info} · {}", self.state.status);
                }
                self.state.import_duration = Some(duration);
                self.state.last_path = Some(path);
                let pose = self.import_pose.take();
                let note = self.import_note.take();
                // A fresh import (not a re-pose: those carry their note).
                let fresh = note.is_none();
                let msg = self.state.apply_import(document, scene, pose);
                // One part moved with the mouse: the view stays as it is.
                if !self.state.viewport.fitted_once {
                    self.state.viewport.fit_scene(&self.state.scene);
                }
                self.state.status = match note {
                    Some(n) => format!("{n} · {msg}"),
                    None => format!("{} · {msg}", self.state.status),
                };
                // In front: the end of a long message is cut off.
                if let Some(open) = self.state.unclassified_notice() {
                    self.state.status = format!("{open} · {}", self.state.status);
                }
                if let Some(path) = self.state.last_path.clone() {
                    self.state.stock_from_sheet(&path);
                    self.state.stock_of_shape(&path);
                }
                if self.state.pending_project.is_some() {
                    // Project load: part back to its place, then the stored plan.
                    self.state.finish_project_load();
                } else {
                    let plan = self.auto_plan_after_import && !msg.starts_with(&t!("state.recognition_error", err = ""));
                    // A shaft: first the question whether it goes on the
                    // rotary axis (the plan then follows its new pose).
                    match fresh.then(|| crate::app::part_pose::shaft_mount_offer(&self.state)).flatten() {
                        Some(clamp_len) => {
                            self.state.mount_offer = Some(crate::app::state::MountOffer { clamp_len, auto_plan: plan });
                        }
                        None => self.pending_auto_plan |= plan,
                    }
                }
                self.importing = false;
                self.import_rx = None;
            }
            Ok(ImportMsg::Failed { message }) => {
                self.state.error = Some(message.clone());
                self.state.show_error_modal = true;
                self.state.status = t!("app.import_failed", message = &message);
                self.state.pending_project = None;
                self.state.pending_restock = None;
                self.state.pending_shape = None;
                self.state.clamping_import_failed();
                self.importing = false;
                self.import_rx = None;
                eprintln!("cam-develop: Import fehlgeschlagen: {message}");
            }
            Err(TryRecvError::Empty) => {}
            Err(TryRecvError::Disconnected) => {
                self.importing = false;
                self.import_rx = None;
                self.state.status = t!("app.import_aborted").into();
                self.state.pending_project = None;
                self.state.error = Some(t!("app.import_aborted").into());
                self.state.show_error_modal = true;
            }
        }
    }
}

impl eframe::App for CamApplication {
    /// A demo recording leaves the stored window layout as it is.
    fn persist_egui_memory(&self) -> bool {
        !self.recording
    }

    /// A demo recording is not disturbed by the mouse (hover, tooltips).
    fn raw_input_hook(&mut self, _ctx: &egui::Context, raw: &mut egui::RawInput) {
        if self.recording {
            raw.events.retain(|e| !matches!(e, egui::Event::PointerMoved(_) | egui::Event::PointerButton { .. } | egui::Event::MouseMoved(_) | egui::Event::MouseWheel { .. }));
        }
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        // The session is on the paths worker: its stand-in must not be saved.
        // A demo recording leaves the settings as they are.
        if self.recording || self.paths_run.as_ref().is_some_and(|r| r.busy()) {
            return;
        }
        eframe::set_value(storage, "ui.card_offsets", &self.state.card_offsets);
        eframe::set_value(storage, "ui.text_setup", &self.state.text_setup);
        eframe::set_value(storage, "ui.ribbon_unpinned", &self.state.ribbon_unpinned);
        eframe::set_value(storage, "ui.ribbon_order", &self.state.ribbon_order);
        eframe::set_value(storage, "ui.browser_width", &self.state.browser_width);
        eframe::set_value(storage, "ui.props_width", &self.state.props_width);
        eframe::set_value(
            storage,
            "ui.browser_height",
            &self.state.browser_card_height,
        );
        eframe::set_value(storage, "ui.props_height", &self.state.props_card_height);
        // Automation and demos switch displays off: not the user's choice.
        if self.auto_exit_at.is_none() && !self.display_forced {
            eframe::set_value(
                storage,
                "ui.display",
                &crate::cam::display_settings::DisplaySettings::of(&self.state.cam),
            );
        }
        eframe::set_value(storage, "ui.stock_spec", &self.state.stock_spec);
        eframe::set_value(storage, "ui.shape_spec", &self.state.shapes.spec);
        eframe::set_value(storage, "ui.outside_clearance", &self.state.cam.entry_outside_clearance);
        eframe::set_value(storage, "ui.place_on_table_on_import", &self.state.place_on_table_on_import);
        eframe::set_value(storage, "ui.mount_clamp_len", &self.state.mount_clamp_len);
        eframe::set_value(storage, "ui.mount_flip", &self.state.mount_flip);
        if self.auto_exit_at.is_none() {
            eframe::set_value(storage, "ui.setup_values", &crate::app::setup_presets::SetupPreset::values(&self.state));
        }
        eframe::set_value(storage, "ui.setup_preset", &self.state.setup_preset);
        eframe::set_value(storage, WindowPrefs::STORAGE_KEY, &self.window_prefs);
        eframe::set_value(storage, crate::app::updater::AUTO_CHECK_KEY, &self.state.updater.auto_check);
    }

    fn auto_save_interval(&self) -> Duration {
        // Only when the program ends (eframe saves as the window closes and
        // waits for the file) and on „Neu beginnen“, not every few seconds.
        Duration::MAX
    }

    fn update(&mut self, ctx: &egui::Context, frame: &mut eframe::Frame) {
        crate::ui::dialogs::set_parent_window(frame);
        // The texts name the cutter in use (plasma or laser).
        crate::i18n::set_laser(self.state.cam.is_laser());
        // G6: one call per frame step; each step keeps its previous order.
        self.frame_window_prefs(ctx);
        self.frame_sent_again(ctx);
        self.frame_gui_screenshot(ctx);
        // Automatic update check (setting, off by default); never in
        // automation or demo recordings.
        if !self.update_check_done {
            self.update_check_done = true;
            if self.state.updater.auto_check && self.auto_exit_at.is_none() && !self.recording {
                self.state.updater.check(ctx, true);
            }
            // The app folder's tools, fixtures and languages: folders made,
            // missing and newer files offered for download (not in
            // automation); the manifest on main only when looking for
            // updates is on.
            if self.auto_exit_at.is_none() && !self.recording {
                let online = self.state.updater.auto_check;
                if let Some(msg) = self.state.appdata.check_at_start(ctx, online) {
                    self.state.status = msg;
                }
            }
        }
        let shown = self.state.appdata.show(ctx);
        if let Some(n) = self.state.appdata.note.take() {
            self.state.status = n;
        }
        if let Some(p) = shown {
            self.state.status = if p.errors.is_empty() {
                t!("appdata.done", n = p.done).to_string()
            } else {
                t!("appdata.failed", n = p.errors.len(), list = p.errors.join("; ")).to_string()
            };
            // A table or chuck model now there is shown, a language file read.
            self.state.cam.refresh_machine_table(&mut self.state.scene);
            self.state.cam.sync_chuck_object(&mut self.state.scene);
            crate::i18n::switch(crate::i18n::lang());
            self.state.meshes_dirty = true;
        }
        // Paths on the worker: it holds session, engine and document — only
        // the view (a copy of the scene) and the card until it hands back.
        if let Some(run) = self.paths_run.as_mut() {
            run.poll(&mut self.state, ctx.input(|i| i.time));
        }
        if self.paths_run.as_ref().is_some_and(|r| r.busy()) {
            if ctx.input(|i| i.viewport().close_requested()) {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            }
            self.frame_viewport(ctx, frame, ctx.screen_rect(), true);
            self.frame_plan_progress(ctx);
            self.frame_recorder(ctx);
            return;
        }
        self.frame_pending_jobs(ctx);
        // The standard tool table came from GitHub: not while a plan is made.
        if self.state.appdata.standard_loaded && !self.plan_run.as_ref().is_some_and(|r| r.busy()) {
            self.state.appdata.standard_loaded = false;
            crate::ui::tool_table::take_standard(&mut self.state);
        }
        // No shortcuts while the plan is made (it replaces operations).
        if !self.plan_run.as_ref().is_some_and(|r| r.busy()) {
            let _ = shortcuts::handle_cam(ctx, &mut self.state);
            shortcuts::handle_undo(ctx, &mut self.state, self.importing);
        }
        self.frame_pending_seek(ctx);
        self.frame_playback(ctx);
        self.frame_gpu_sync();
        let full = ctx.screen_rect();
        let (layout, blocked) = self.frame_layout(ctx, full);
        self.frame_viewport(ctx, frame, full, blocked);
        self.frame_chrome(ctx, &layout, full);
        self.frame_plan_progress(ctx);
        self.frame_recorder(ctx);
        self.frame_quit_guard(ctx);
        self.frame_restart(ctx, frame);
        self.frame_save_setup(frame);
        self.frame_feature_highlight(ctx);
        // M79: paths whose inputs changed leave the viewport.
        if self.state.check_path_inputs() > 0 {
            ctx.request_repaint();
        }
        // The model as it is after this frame; while a worker has the
        // document, the one told before stays.
        if !self.plan_run.as_ref().is_some_and(|r| r.busy())
            && !self.paths_run.as_ref().is_some_and(|r| r.busy())
            && let Some(running) = self.running.as_mut()
        {
            running.tell(self.state.model_path());
        }
    }

}

/// G6 — frame steps of `eframe::App::update`, in call order.
impl CamApplication {
    /// Quitting with tool table changes that were only „übernommen“: cancel
    /// the close and ask (save and quit / quit without saving / cancel).
    /// Automation (`auto_exit_at`) quits without asking.
    fn frame_quit_guard(&mut self, ctx: &egui::Context) {
        let unsaved = self.state.cam.tool_library_unsaved;
        if ctx.input(|i| i.viewport().close_requested())
            && unsaved
            && !self.quit_confirmed
            && self.auto_exit_at.is_none()
        {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.quit_prompt = true;
        }
        if !self.quit_prompt {
            return;
        }
        let (mut save, mut discard, mut cancel) = (false, false, false);
        egui::Modal::new(egui::Id::new("quit_unsaved_tools")).show(ctx, |ui| {
            ui.set_width(420.0);
            ui.heading(t!("app.unsaved_tools_title"));
            ui.separator();
            ui.label(t!("app.unsaved_tools_body"));
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                save = crate::ui::chrome::icon_button(ui, "save", t!("app.save_and_quit")).clicked();
                discard = crate::ui::chrome::icon_button(ui, "warning", t!("app.quit_without_saving")).clicked();
                cancel = crate::ui::chrome::icon_button(ui, "close", t!("common.cancel")).clicked();
            });
        });
        if save {
            match self.state.cam.save_tool_library() {
                Ok(()) => {
                    self.quit_confirmed = true;
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
                Err(e) => {
                    self.state.status = t!("app.tools_not_saved", e = e);
                    self.quit_prompt = false;
                    crate::app::updater::cancel_restart();
                }
            }
        } else if discard {
            self.quit_confirmed = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        } else if cancel {
            self.quit_prompt = false;
            crate::app::updater::cancel_restart();
        }
    }

    /// „Neu beginnen“: ask (with the tool table choice when it is not
    /// saved), then start over as at launch. Not while an import, plan or
    /// path calculation runs.
    fn frame_restart(&mut self, ctx: &egui::Context, frame: &mut eframe::Frame) {
        if !self.state.restart_prompt {
            return;
        }
        let busy = self.importing
            || self.plan_run.as_ref().is_some_and(|r| r.busy())
            || self.paths_run.as_ref().is_some_and(|r| r.busy());
        if busy {
            self.state.restart_prompt = false;
            self.state.status = t!("app.restart_busy").into();
            return;
        }
        let unsaved = self.state.cam.tool_library_unsaved;
        let (mut save, mut go, mut cancel) = (false, false, false);
        let modal = egui::Modal::new(egui::Id::new("restart_prompt")).show(ctx, |ui| {
            ui.set_width(440.0);
            ui.heading(t!("app.restart_title"));
            ui.separator();
            ui.label(t!("app.restart_body"));
            if unsaved {
                ui.add_space(4.0);
                ui.colored_label(ui.visuals().warn_fg_color, t!("app.restart_tools_body"));
            }
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if unsaved {
                    save = crate::ui::chrome::icon_button(ui, "save", t!("app.save_and_restart")).clicked();
                    go = crate::ui::chrome::icon_button(ui, "warning", t!("app.restart_without_saving")).clicked();
                } else {
                    go = crate::ui::chrome::icon_button(ui, "check", t!("app.restart")).clicked();
                }
                cancel = crate::ui::chrome::icon_button(ui, "close", t!("common.cancel")).clicked();
            });
        });
        if cancel || modal.should_close() {
            self.state.restart_prompt = false;
            return;
        }
        if save {
            if let Err(e) = self.state.cam.save_tool_library() {
                self.state.status = t!("app.tools_not_saved", e = e);
                self.state.restart_prompt = false;
                return;
            }
            go = true;
        }
        if go {
            self.restart(frame);
        }
    }

    /// The setup window is closed: its settings are written now, not only
    /// when the program ends (which it may not do in order).
    fn frame_save_setup(&mut self, frame: &mut eframe::Frame) {
        if self.state.show_setup_window {
            self.setup_was_open = true;
        } else if self.setup_was_open && !self.paths_run.as_ref().is_some_and(|r| r.busy()) {
            self.setup_was_open = false;
            if let Some(storage) = frame.storage_mut() {
                eframe::App::save(self, storage);
                storage.flush();
            }
        }
    }

    /// Start over as if the program had just started: the settings as they
    /// are now (saved first, then read back like at launch), everything else
    /// new. The window, a running update and the app data check stay.
    fn restart(&mut self, frame: &mut eframe::Frame) {
        if let Some(storage) = frame.storage_mut() {
            eframe::App::save(self, storage);
        }
        let (mut state, _) = Self::startup_state(frame.storage());
        let old = std::mem::take(&mut self.state);
        state.updater = old.updater;
        state.appdata = old.appdata;
        state.status = t!("app.restarted").into();
        state.meshes_dirty = true;
        self.state = state;
        if let Some(gpu) = self.gpu.as_mut() {
            gpu.clear_meshes();
        }
        self.plan_run = None;
        self.paths_run = None;
        self.pending_open = None;
        self.import_pose = None;
        self.import_note = None;
        self.import_rx = None;
        self.auto_plan_after_import = false;
        self.pending_auto_plan = false;
        self.seek_playback_after_plan = None;
        self.pending_select_ops.clear();
        self.pending_camera_view = None;
        self.pending_auto_path_scan = false;
        self.quit_prompt = false;
        self.last_playback_instant = Instant::now();
    }

    fn frame_window_prefs(&mut self, ctx: &egui::Context) {
        if self.window_place_retries > 0 {
            if self.window_place_retries == 12 {
                eprintln!(
                    "cam-develop: window place → maximized={} (Wayland re-apply)",
                    self.window_prefs.maximized
                );
            }
            self.window_prefs.apply(ctx);
            self.window_place_retries -= 1;
            ctx.request_repaint();
        } else if self.last_window_capture.elapsed() > Duration::from_secs(1) {
            self.window_prefs.capture_from(ctx);
            self.last_window_capture = Instant::now();
        }
    }

    /// Capture GUI frame after rest demos (13.2 / 13.4).
    fn frame_gui_screenshot(&mut self, ctx: &egui::Context) {
        if let Some(path) = self.pending_gui_screenshot.clone() {
            for ev in &ctx.input(|i| i.raw.events.clone()) {
                if let egui::Event::Screenshot { image, .. } = ev {
                    if save_color_image_ppm(image.as_ref(), &path).is_ok() {
                        self.append_sync_log(&format!("GUI_SCREENSHOT ok={}", path.display()));
                        eprintln!("cam-develop: wrote screenshot {}", path.display());
                    } else {
                        self.append_sync_log(&format!(
                            "GUI_SCREENSHOT FAIL path={}",
                            path.display()
                        ));
                    }
                    self.pending_gui_screenshot = None;
                    if let Some(next) = self.rest_contour_after_shot.take() {
                        self.rest_contour_demo_stage = next;
                        ctx.request_repaint();
                    }
                    if let Some(next) = self.rest_global_after_shot.take() {
                        self.rest_global_demo_stage = next;
                        ctx.request_repaint();
                    }
                    break;
                }
            }
            if self.pending_gui_screenshot.is_some() {
                ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(Default::default()));
                ctx.request_repaint();
            }
        }
    }

    /// Imports, auto-plan, demos and auto-exit queued from the command line / UI.
    fn frame_pending_jobs(&mut self, ctx: &egui::Context) {
        if let Some(path) = self.pending_open.take() {
            match ModelFile::of(&path) {
                ModelFile::Dxf => self.open_dxf(path),
                ModelFile::Stl => self.start_stl_import(path),
                ModelFile::Step => self.start_import(path),
            }
        }
        if !self.importing {
            if let Some((path, pose, note)) = self.state.pending_reimport.take() {
                let pose = (pose != glam::DMat4::IDENTITY).then_some(pose);
                self.start_import_posed(path, pose, Some(note));
            }
        }
        self.poll_import();
        self.run_pending_auto_plan();
        if let Some((kind, cell)) = self.pending_restmesh_demo.take() {
            match self
                .state
                .cam
                .load_synthetic_rest_demo(&mut self.state.scene, &kind, cell)
            {
                Ok(msg) => {
                    self.state.status = msg.clone();
                    self.state.meshes_dirty = true;
                    let view = self
                        .pending_camera_view
                        .clone()
                        .unwrap_or_else(|| "iso".into());
                    self.apply_camera_view(&view);
                    self.pending_camera_view = None;
                    eprintln!("cam-develop: {msg}");
                }
                Err(e) => {
                    self.state.error = Some(e.clone());
                    eprintln!("cam-develop: demo-restmesh: {e}");
                }
            }
            ctx.request_repaint();
        }
        self.run_pending_select_ops();
        self.run_pending_auto_path_scan();
        self.run_pending_rest_preflight_demo(ctx);
        self.run_pending_rest_contour_demo(ctx);
        self.run_pending_rest_global_demo(ctx);
        if let Some(deadline) = self.auto_exit_at {
            if Instant::now() >= deadline {
                eprintln!("cam-develop: auto-exit");
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            } else {
                ctx.request_repaint();
            }
        }
    }

    fn frame_pending_seek(&mut self, ctx: &egui::Context) {
        // Phase 12.1 — apply deferred Seek after one frame of "stale/busy" UI.
        if self.state.cam.pending_seek_progress.is_some() {
            if self.state.cam.flush_pending_seek(&mut self.state.scene) {
                self.state.meshes_dirty = true;
                if let Some(p) = &self.state.cam.last_seek_profile {
                    let rest = if p.virgin_occupied > 0 {
                        100.0 * p.occupied as f64 / p.virgin_occupied as f64
                    } else {
                        0.0
                    };
                    self.state.status = t!(
                        "app.seek_rebuild",
                        ms = format!("{:.0}", p.total_ms),
                        rest = format!("{rest:.1}"),
                        display = p.display.label_de()
                    );
                }
            }
            ctx.request_repaint();
        }
    }

    /// Place of the view selector: top right of the free viewport area (left
    /// of the properties card when it is shown).
    fn view_gizmo_rect(&self, layout: &shell::Layout) -> egui::Rect {
        let right = if properties::panel_visible(&self.state) {
            layout.properties.left() - 10.0
        } else {
            layout.top_chrome.right() - 4.0
        };
        let top = layout.top_chrome.bottom() + 10.0;
        egui::Rect::from_min_size(egui::pos2(right - crate::ui::view_gizmo::SIZE.x, top), crate::ui::view_gizmo::SIZE)
    }

    fn frame_playback(&mut self, ctx: &egui::Context) {
        // Leaving the Simulation tab stops a running playback.
        crate::app::commands::stop_playback_off_simulation(&mut self.state);
        self.state.cam.sync_safety_overlay(&self.state.cam_engine);
        // Playback dt from wall clock — egui stable_dt is often 0 when we only
        // `request_repaint()` (tool then never advances; scrub still works).
        let now = Instant::now();
        let dt = now
            .saturating_duration_since(self.last_playback_instant)
            .as_secs_f64()
            .clamp(0.0, 0.1);
        self.last_playback_instant = now;
        // Screenshots and recordings take the material at once.
        self.state.cam.background_rest = !self.recording && !self.automation;
        // The cutter waits for the material it starts from.
        if !self.state.cam.rest_is_behind() {
            self.state.cam.tick_playback(dt);
        }
        if std::mem::take(&mut self.state.cam.playback.reached_end) {
            self.state.play_next_operation();
        }
        if self.state.cam.playback.playing && !self.state.cam.rest_is_behind() {
            let p = self.state.cam.playback.progress * 100.0;
            self.state.status = format!("Play {p:.0}%");
        }
        if self.state.cam.sync_tool_from_pose_t(&mut self.state.scene) {
            self.state.meshes_dirty = true;
            if let Some(spec) = self.state.cam.active_tool_spec() {
                let t = spec
                    .pocket
                    .map(|n| format!("T{n}"))
                    .unwrap_or_else(|| "?".into());
                self.state.status = t!("app.tool_change", tool = t, dia = format!("{:.1}", spec.nominal_diameter()));
            }
        }
        if self.state.cam.mesh_uploader.is_none() {
            self.state.cam.mesh_uploader = self.gpu.as_ref().map(|g| g.uploader());
        }
        // Rest material first: the collision check reads the current field.
        let behind = self.state.cam.rest_is_behind();
        if self.state.cam.sync_heightfield(&mut self.state.scene) {
            self.state.meshes_dirty = true;
        }
        if behind && !self.state.cam.rest_is_behind() && [t!("cam_panel.rebuild"), t!("cam_panel.pause_rebuild")].contains(&self.state.status.as_str()) {
            self.state.status = t!("commands.pause").into();
        }
        self.state.cam.sync_tool_pose_in(&mut self.state.scene, Some(&self.state.cam_engine));
        // 3+1: the Simulation view turns into the active setup's machine position.
        if crate::app::sim_machine_pose::frame(&mut self.state, ctx.input(|i| i.time)) {
            ctx.request_repaint();
        }
        // Keep redrawing during CAM so moved fixtures update collision live.
        if self.importing
            || self.state.cam.playback.playing
            || self.state.cam.stock.is_some()
            || !self.state.cam.toolpaths.is_empty()
        {
            ctx.request_repaint();
        }
    }

    /// M50 — keep the orange face highlight in step with the marked feature
    /// (and picked faces). Uploads only the per-face meshes that are missing.
    fn frame_feature_highlight(&mut self, ctx: &egui::Context) {
        let want = self.state.feature_highlight_faces();
        let hover = self.state.hover_feature_faces();
        if want == self.state.scene.highlight_faces && hover == self.state.scene.hover_faces {
            return;
        }
        self.state.scene.highlight_faces = want;
        self.state.scene.hover_faces = hover;
        if let Some(gpu) = self.gpu.as_mut() {
            gpu.sync_meshes(&self.state.scene);
        }
        ctx.request_repaint();
    }

    /// Upload changed meshes to the GPU (unchanged Phase 10.4 logic).
    fn frame_gpu_sync(&mut self) {
        // The tool shown fits the machine's process — a loaded project or a
        // played path may bring a milling cutter under the plasma (or the
        // torch on the mill).
        if self.state.cam.fit_tool_to_process(&mut self.state.scene) {
            self.state.meshes_dirty = true;
        }
        if self.state.meshes_dirty
            || self.state.cam.remaining_mesh_gpu_dirty
            || self.state.cam.tool_mesh_gpu_dirty
            || self.state.cam.machine_mesh_gpu_dirty
        {
            if let Some(gpu) = self.gpu.as_mut() {
                if self.state.meshes_dirty
                    && !self.state.cam.remaining_mesh_gpu_dirty
                    && !self.state.cam.tool_mesh_gpu_dirty
                    && !self.state.cam.machine_mesh_gpu_dirty
                {
                    gpu.clear_meshes();
                } else {
                    if self.state.cam.remaining_mesh_gpu_dirty {
                        if let Some(mid) = self.state.cam.remaining_mesh_id_public() {
                            gpu.forget_mesh(mid);
                        }
                        for mid in self.state.cam.take_dirty_rest_patches() {
                            gpu.forget_mesh(mid);
                        }
                        self.state.cam.remaining_mesh_gpu_dirty = false;
                    }
                    if self.state.cam.tool_mesh_gpu_dirty {
                        if let Some(mid) = self.state.cam.tool_mesh_id_public() {
                            gpu.forget_mesh(mid);
                        }
                        if let Some(mid) = self.state.cam.holder_mesh_id_public() {
                            gpu.forget_mesh(mid);
                        }
                        self.state.cam.tool_mesh_gpu_dirty = false;
                    }
                    if self.state.cam.machine_mesh_gpu_dirty {
                        if let Some(mid) = self.state.cam.machine_table_mesh_id_public() {
                            gpu.forget_mesh(mid);
                        }
                        for &mid in self.state.cam.fixture_mesh_ids_public() {
                            gpu.forget_mesh(mid);
                        }
                        // The chuck moves with „Futter ausrichten“.
                        if let Some(mid) = self.state.cam.chuck_mesh_id_public() {
                            gpu.forget_mesh(mid);
                        }
                        self.state.cam.machine_mesh_gpu_dirty = false;
                    }
                }
                let forgets_before = gpu.mesh_buffer_forgets;
                let creates_before = gpu.mesh_buffer_creates;
                gpu.sync_meshes(&self.state.scene);
                let forgets = gpu.mesh_buffer_forgets - forgets_before;
                let creates = gpu.mesh_buffer_creates - creates_before;
                if forgets > 0 || creates > 0 {
                    let line = format!(
                        "GPU_SYNC forgets=+{forgets} creates=+{creates} total_forgets={} total_creates={} gpu_meshes={}",
                        gpu.mesh_buffer_forgets,
                        gpu.mesh_buffer_creates,
                        gpu.gpu_mesh_count()
                    );
                    self.append_sync_log(&line);
                    eprintln!("cam-develop: {line}");
                }
                self.state.meshes_dirty = false;
            }
        }
    }

    /// Floating shell layout; `blocked` = pointer over chrome (viewport input off).
    fn frame_layout(&mut self, ctx: &egui::Context, full: egui::Rect) -> (shell::Layout, bool) {
        let layout = shell::Layout::compute(
            full,
            self.state.browser_width,
            self.state.props_width,
            self.state.browser_card_height,
            self.state.props_card_height,
            // The playback card: always in the Simulation tab, only there.
            cam_panel::desired_height(&self.state)
                .filter(|_| self.state.ribbon_tab == crate::app::state::RibbonTab::Simulation),
            &self.state.card_offsets,
        );
        // The grid lies under the table; without one in the machine's Z 0
        // plane (the plasma cutter has none — the part floated above the grid).
        self.state.viewport.grid_z = if self.state.cam.table_shown() {
            crate::renderer::gpu::GRID_Z_UNDER_TABLE
        } else {
            // Table hidden: the plane the part stands on.
            self.state.cam.table_top().z + crate::renderer::gpu::GRID_Z_MACHINE_ZERO
        };
        // The view runs under the cards: framing centres in what is left.
        let right = if properties::panel_visible(&self.state) {
            layout.properties.left()
        } else {
            full.right()
        };
        let bottom = layout.playback.map_or(layout.status.top(), |p| p.top());
        self.state.viewport.framing = Some(crate::viewport::viewport::Framing {
            full,
            free: egui::Rect::from_min_max(
                egui::pos2(layout.browser.right(), layout.top_chrome.bottom()),
                egui::pos2(right, bottom),
            ),
        });
        let mut chrome = layout.input_rects(properties::panel_visible(&self.state));
        // The view selector takes its clicks (no pick in the viewport below).
        chrome.push(self.view_gizmo_rect(&layout));
        // Keep orbit (RMB) / pan (MMB), a rubber band or a move on the table
        // (LMB) alive when the pointer crosses floating chrome.
        let continuing_navigation = ctx.input(|i| {
            i.pointer.any_down()
                && i.pointer
                    .press_origin()
                    .is_some_and(|p| full.contains(p) && !shell::covered(&chrome, p))
        });
        let blocked = !continuing_navigation
            && ctx
                .input(|i| i.pointer.latest_pos())
                .is_some_and(|p| shell::covered(&chrome, p));
        (layout, blocked)
    }

    fn frame_viewport(
        &mut self,
        ctx: &egui::Context,
        frame: &mut eframe::Frame,
        full: egui::Rect,
        blocked: bool,
    ) {
        let tokens = theme::tokens();
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE.fill(tokens.viewport))
            .show(ctx, |ui| {
                let mut viewport_ui = ui.new_child(
                    egui::UiBuilder::new()
                        .max_rect(full)
                        .id_salt("floating_viewport"),
                );

                if self.importing || self.pending_open.is_some() {
                    // Floating above the viewport: allocating it in the
                    // viewport's layout pushed the 3D view below it (the top
                    // half stayed empty while importing).
                    let tip = egui::pos2(full.center().x - 160.0, full.center().y - 12.0);
                    egui::Area::new(egui::Id::new("import_busy"))
                        .order(egui::Order::Foreground)
                        .fixed_pos(tip)
                        .interactable(false)
                        .show(ctx, |ui| {
                            ui.horizontal(|ui| {
                                ui.spinner();
                                ui.label(t!("app.import_background"));
                            });
                        });
                }

                // Phase 12.5: async octree — request + poll; never block the GUI frame.
                let frame_t0 = std::time::Instant::now();
                self.state.cam.poll_octree_async();
                if self.state.cam.show_octree {
                    let _ = self.state.cam.request_octree_async();
                }
                // A drag of the part may start: one undo step from here.
                if !blocked && ctx.input(|i| i.pointer.primary_pressed()) {
                    self.state.gesture_starts();
                }
                let toolpaths: Vec<&crate::cam::Toolpath> =
                    self.state.cam.toolpaths.values().collect();
                let pose = self.state.cam.current_pose();
                let tool = self.state.cam.active_tool_spec();
                let preview = if self.state.cam.show_tool_preview {
                    match (pose, tool) {
                        (Some(mut pose), Some(tool)) => {
                            // The spindle stays put on the machine (camera::spindle_model).
                            let cam = &self.state.viewport.camera;
                            if cam.spindle_moved() {
                                let m = cam.spindle_model(glam::DMat4::from_translation(pose.position));
                                pose.position = m.transform_point3(glam::DVec3::ZERO);
                                pose.axis = m.transform_vector3(glam::DVec3::Z);
                            }
                            Some(ToolPreview { pose, tool })
                        }
                        _ => None,
                    }
                } else {
                    None
                };
                let feature_bounds_all: Vec<_> = self
                    .state
                    .cam_engine
                    .features
                    .iter()
                    .filter(|f| f.enabled)
                    .filter_map(|f| f.bounds)
                    .collect();
                let feature_dim_label = self
                    .state
                    .cam_engine
                    .selected_feature
                    .and_then(|id| self.state.cam_engine.feature(id))
                    .map(|f| {
                        format!(
                            "{}  {:.1}×{:.1}×{}",
                            f.kind.label(),
                            f.dimensions.primary,
                            f.dimensions.secondary,
                            crate::cam::engrave_template::depth_text(f.dimensions.depth)
                        )
                    });
                // Vorbereiten: Rohteil corners / face centres set the WCS on click.
                let wcs_nodes = if self.state.ribbon_tab == crate::app::state::RibbonTab::Vorbereiten {
                    self.state.cam.wcs_nodes()
                } else {
                    Vec::new()
                };
                let mut overlay_opts = build_overlay_opts(
                    &self.state.cam,
                    &self.state.cam_engine,
                    &self.state.viewport,
                    feature_bounds_all.as_slice(),
                    feature_dim_label.as_deref(),
                );
                overlay_opts.wcs_nodes = &wcs_nodes;
                let scene = &self.state.scene;
                self.state.laid_on_lines.follow(&self.state.cam_engine, scene, self.state.document.as_ref());
                overlay_opts.template_lines = crate::viewport::overlays::template_lines(&self.state.cam_engine, &self.state.laid_on_lines, self.state.viewport.template_drag.as_ref(), |b| {
                    scene.objects.iter().any(|o| o.visible && o.cad_body_id == Some(b))
                });
                if !crate::app::commands::safety_regions_in_view(&self.state) {
                    overlay_opts.show_keepouts = false;
                    overlay_opts.show_material_islands = false;
                    overlay_opts.show_uncertain = false;
                }
                // Rest material is drawn in the Simulation tab only. The switch
                // and the session's visibility stay as they are; the mesh is
                // just left out of this frame (render, picking, framing).
                let rest_hidden = (self.state.ribbon_tab != crate::app::state::RibbonTab::Simulation)
                    .then(|| self.state.cam.remaining_object_id())
                    .flatten()
                    .filter(|&oid| self.state.scene.get(oid).is_some_and(|o| o.visible));
                if let Some(oid) = rest_hidden {
                    let _ = self.state.scene.set_visible(oid, false);
                }
                // „Futter ausrichten“: the gizmo at the chuck face; Esc ends.
                if self.state.chuck_align && ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
                    self.state.chuck_align = false;
                }
                self.state.viewport.gizmo_origin = crate::app::chuck_align::gizmo_origin(&self.state);
                self.state.viewport.clamp_axis = crate::app::part_pose::clamp_axis_in_view(&self.state);
                self.state.viewport.gizmo_ring = crate::app::chuck_align::can_turn(&self.state);
                self.state.viewport.round_walls = crate::app::part_pose::round_walls(&self.state);
                // Rotary view: the chuck takes clicks and drags (not while aligning it).
                self.state.viewport.chuck_object = (!self.state.chuck_align
                    && crate::app::sim_machine_pose::view_axis(&self.state).is_some())
                .then(|| self.state.cam.chuck_object_id())
                .flatten();
                self.state.viewport.part_drag = self.state.part_drag(self.importing || self.pending_open.is_some());
                let changed = viewport::viewport::show(
                    &mut viewport_ui,
                    &mut self.state.viewport,
                    &mut self.state.scene,
                    &mut self.state.cam_engine,
                    &toolpaths,
                    preview,
                    overlay_opts,
                    &mut self.gpu,
                    frame,
                    !blocked,
                );
                if let Some(oid) = rest_hidden {
                    let _ = self.state.scene.set_visible(oid, true);
                }
                let frame_ms = frame_t0.elapsed().as_secs_f64() * 1000.0;
                self.state.cam.last_gui_frame_ms = Some(frame_ms);
                self.state.cam.last_gui_frame_max_ms = Some(
                    self.state
                        .cam
                        .last_gui_frame_max_ms
                        .unwrap_or(0.0)
                        .max(frame_ms),
                );
                self.after_viewport(changed);
                model_tree::view_part_menu(&mut self.state);
                if let Some(g) = self.state.viewport.chuck_gesture.take() {
                    crate::app::sim_machine_pose::chuck_gesture(&mut self.state, g);
                    ctx.request_repaint();
                }
                if let Some(out) = self.state.viewport.gizmo_output.take() {
                    let fine = ctx.input(|i| i.modifiers.shift);
                    crate::app::chuck_align::apply_gizmo(&mut self.state, out, fine);
                    ctx.request_repaint();
                }
                // A collision of the simulated tool: on top of the view.
                if !self.state.chuck_align {
                    crate::ui::cam_panel::collision_overlay(ctx, &self.state);
                }
                // „Futter ausrichten“: what to do and how to finish, on top
                // of the view.
                if self.state.chuck_align {
                    egui::Area::new(egui::Id::new("chuck_align_bar"))
                        .anchor(egui::Align2::CENTER_TOP, egui::vec2(0.0, 150.0))
                        .order(egui::Order::Foreground)
                        .show(ctx, |ui| {
                            egui::Frame::popup(ui.style()).show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    ui.label(egui::RichText::new(t!("app.chuck_align")).strong());
                                    ui.label(t!("app.chuck_align_hint"));
                                    if crate::ui::chrome::icon_button(ui, "check", t!("app.done_esc")).clicked() {
                                        self.state.chuck_align = false;
                                        self.state.status = t!("app.chuck_align_done").into();
                                    }
                                });
                            });
                        });
                }
            });
    }

    /// Workpiece move / regenerate / face pick after the viewport frame.
    fn after_viewport(&mut self, changed: bool) {
        if let Some((p, all)) = self.state.viewport.pending_wcs_node.take() {
            self.state.undoable(t!("undo.what.zero"), |s| {
                s.status = s.cam.put_wcs_on_node(&mut s.cam_engine, &mut s.scene, s.document.as_ref(), p, all);
                s.meshes_dirty = true;
            });
        }
        self.state.after_template_gesture();
        let by = std::mem::take(&mut self.state.viewport.pending_move_delta_xy);
        let dropped = self.state.viewport.move_end_object.take();
        self.state.drag_on_table(by, dropped);
        if changed {
            if let Some((ids, additive)) = self.state.viewport.pending_box_pick.take() {
                self.state.apply_box_pick(&ids, additive);
            } else if let Some((hc, additive)) = self.state.viewport.pending_chain_pick.take() {
                self.state.apply_chain_pick(&hc, additive);
            } else if let Some(fp) = self.state.viewport.last_face_pick.take() {
                let additive = std::mem::take(&mut self.state.viewport.last_face_pick_additive);
                self.state.apply_face_pick(fp.face_id, fp.body_id, additive);
            } else {
                let n = self.state.scene.selection.len();
                self.state.status = if n > 1 {
                    t!("app.n_selected", n = n)
                } else if let Some(obj) = self.state.scene.selected_object() {
                    t!("app.selected", name = &obj.name)
                } else {
                    // A click beside the part: nothing picked any more (the
                    // plan then takes every contour again).
                    self.state.cam_engine.clear_picks();
                    t!("app.selection_cleared").into()
                };
            }
        }
        // Last: its message counts, not the selection's.
        self.state.drag_piece(self.importing || self.pending_open.is_some());
    }

    /// Title bar, ribbon, side cards, process bar, status bar and windows.
    fn frame_chrome(&mut self, ctx: &egui::Context, layout: &shell::Layout, full: egui::Rect) {
        let tokens = theme::tokens();
        // Concave corners where the title bar meets the viewport below it.
        shell::paint_top_corners(
            &ctx.layer_painter(egui::LayerId::new(
                egui::Order::Background,
                egui::Id::new("shell_corners"),
            )),
            egui::Rect::from_min_max(
                egui::pos2(full.left(), layout.title_bar.bottom()),
                full.right_bottom(),
            ),
            tokens.app_bar,
        );
        crate::ui::title_bar::resize_zones(ctx);

        if let Some(path) = toolbar::show(
            ctx,
            &mut self.state,
            self.importing,
            layout.title_bar,
            layout.top_chrome,
            layout.drag_bounds,
        ) {
            self.pending_open = Some(path);
            self.state.status = t!("app.import_starting").into();
            ctx.request_repaint();
        }
        model_tree::show(
            ctx,
            &mut self.state,
            layout.browser,
            layout.side_max_height,
            layout.drag_bounds,
        );
        if properties::panel_visible(&self.state) {
            properties::show(
                ctx,
                &mut self.state,
                layout.properties,
                layout.side_max_height,
                layout.drag_bounds,
            );
        }
        if let Some(pb) = layout.playback {
            cam_panel::show(ctx, &mut self.state, pb, layout.drag_bounds);
        }
        // View selector: top right of the free viewport area.
        let gizmo = self.view_gizmo_rect(&layout);
        crate::ui::view_gizmo::show(ctx, &mut self.state, gizmo.right_top());
        crate::ui::process_bar::show_findings_window(ctx, &mut self.state);
        status_bar::show(
            ctx,
            &self.state,
            self.importing || self.pending_open.is_some(),
            layout.status,
        );
        error_modal::show(ctx, &mut self.state);
        error_modal::show_rerecognize_confirm(ctx, &mut self.state);
        error_modal::show_delete_setup_confirm(ctx, &mut self.state);
        error_modal::show_remove_model_confirm(ctx, &mut self.state);
        error_modal::show_tool_question(ctx, &mut self.state);
        error_modal::show_question(ctx, &mut self.state);
        if let Some(thickness) = error_modal::show_dxf_import(ctx, &mut self.state) {
            if let Some(d) = self.state.dxf_import.take() {
                if let Some(t) = thickness {
                    self.state.dxf_thickness = t;
                    self.start_dxf_import(d.path, t);
                }
            }
        }
        if let Some(yes) = error_modal::show_mount_offer(ctx, &mut self.state) {
            let offer = self.state.mount_offer.take();
            if yes {
                if let Some(o) = offer {
                    self.state.mount_clamp_len = o.clamp_len;
                }
                let mut dialogs = crate::app::commands::NativeDialogs;
                let mut cctx = crate::app::commands::CommandCtx::new(&mut dialogs, self.importing);
                crate::app::commands::run("part.mount_rotary", &mut self.state, &mut cctx);
            } else if offer.is_some_and(|o| o.auto_plan) {
                self.pending_auto_plan = true;
            }
        }
        crate::ui::op_window::show(ctx, &mut self.state);
        crate::ui::tool_table::show(ctx, &mut self.state);
        crate::ui::setup_window::show(ctx, &mut self.state);
        crate::ui::plasma_copies::show(ctx, &mut self.state);
        let laid_out = crate::ui::plasma_nest::show(ctx, &mut self.state, self.importing);
        let arranged = crate::ui::arrange::show(ctx, &mut self.state, self.importing);
        let shape = crate::ui::shape_window::show(ctx, &mut self.state, self.importing);
        if let Some(path) = laid_out.or(arranged).or(shape) {
            self.start_import(path);
        }
        crate::ui::stock_dialog::show(ctx, &mut self.state);
        // Over the stock dialog, which opens it too.
        crate::ui::own_materials::show(ctx, &mut self.state);
        if let Some(path) = crate::ui::template_window::show(ctx, &mut self.state, self.importing) {
            self.start_import(path);
        }
        crate::ui::surface_window::show(ctx, &mut self.state);
    }
}

/// Viewport overlay switches and data for one frame (moved unchanged from `update`).
pub(crate) fn build_overlay_opts<'a>(
    cam: &'a crate::cam::CamSession,
    engine: &crate::cam::CamEngine,
    vp: &crate::viewport::Viewport,
    feature_bounds_all: &'a [crate::geometry::bounding_box::Aabb],
    feature_dim_label: Option<&'a str>,
) -> CamOverlayOpts<'a> {
    CamOverlayOpts {
        show_grid: vp.show_grid,
        show_axes: vp.show_axes,
        show_bboxes: vp.show_bounding_boxes,
        show_toolpaths: vp.show_toolpaths,
        toolpaths_in_gpu: false,
        show_stock: cam.show_stock,
        show_machining_progress: cam.show_machining_progress,
        show_heightfield_wire: cam.show_heightfield_wire,
        show_occupancy: cam.show_occupancy,
        show_octree: cam.show_octree,
        show_path_scan_markers: cam.show_path_scan_markers
            && cam
                .last_path_scan
                .as_ref()
                .is_some_and(|r| !r.hits.is_empty()),
        path_scan_hits: cam.last_path_scan.as_ref().map(|r| r.hits.as_slice()),
        path_scan_focus: cam.path_scan_focus,
        show_program_stops: cam.show_program_stops,
        show_tool_changes: cam.show_tool_changes,
        show_feed_colors: cam.show_feed_colors,
        // A 4-axis simultaneous path keeps a safe radius about the rotary
        // axis, no plane: drawn over the turning stock it only misleads.
        show_clearance_plane: cam.show_clearance_plane
            && cam.clearance_enabled
            && cam.stock.is_some()
            && !cam.active_path().is_some_and(|p| p.is_simultaneous()),
        clearance_z: cam.clearance_z_active(),
        clearance_stock: cam.stock.as_ref(),
        show_work_envelope: cam.show_work_envelope
            && cam.work_envelope_enabled
            && cam.work_envelope.is_some(),
        work_envelope: cam.work_envelope,
        show_wcs: cam.show_wcs,
        wcs_origin: cam.show_wcs.then_some(cam.wcs_origin),
        show_collision_zone: cam.show_collision_zone && cam.collision.is_some(),
        collision_zone: cam.collision_zone,
        collision_tip: cam.collision.and(cam.current_pose()).map(|p| p.position),
        path_progress: cam.playback.progress,
        active_toolpath_id: cam.active_toolpath,
        stock_aabb: cam.stock.as_ref().map(|s| s.aabb),
        wcs_nodes: &[],
        part_copies: cam.part_copies(),
        stock_blocks: cam.stock.as_ref().and_then(|s| s.blocks()).unwrap_or_default(),
        block_zeros: if cam.show_wcs {
            crate::cam::part_zero::block_zeros(engine, cam.stock.as_ref())
                .map(|z| z.iter().map(|z| z.frame.origin).collect())
                .unwrap_or_default()
        } else {
            Vec::new()
        },
        stock_cylinder: cam.stock.as_ref().and_then(crate::viewport::overlays::round_of),
        heightfield: cam.heightfield.as_ref(),
        occupancy: cam.occupancy.as_ref(),
        // Only publish a Ready, identity-current tree (never Building/stale).
        octree: if cam.octree_is_current() {
            cam.octree.as_ref()
        } else {
            None
        },
        show_deviation_overlay: cam.show_deviation_overlay,
        deviation_points: cam
            .last_rest_material_comparison
            .as_ref()
            .filter(|_| cam.show_deviation_overlay)
            .map(|c| c.overlay_points.as_slice()),
        show_rest_components: cam.show_rest_components,
        rest_components: cam
            .show_rest_components
            .then_some(cam.rest_components.as_slice()),
        rest_pocket_outer: cam
            .selected_rest_candidate
            .and_then(|i| cam.rest_candidates.get(i))
            .filter(|_| cam.show_rest_components)
            .map(|c| c.boundary_polyline.as_slice()),
        rest_pocket_inners: cam
            .selected_rest_candidate
            .and_then(|i| cam.rest_candidates.get(i))
            .filter(|_| cam.show_rest_components)
            .map(|c| c.inner_boundary_polylines.as_slice()),
        show_features: !engine.features.is_empty() || engine.selected_feature.is_some(),
        template_lines: Default::default(),
        show_feature_outlines: vp.show_feature_outlines,
        feature_bounds: engine
            .selected_feature
            .and_then(|id| engine.feature(id))
            .and_then(|f| f.bounds),
        feature_position: engine
            .selected_feature
            .and_then(|id| engine.feature(id))
            .map(|f| f.position),
        feature_normal: engine
            .selected_feature
            .and_then(|id| engine.feature(id))
            .map(|f| f.orientation),
        feature_approach: engine
            .selected_operation
            .and_then(|id| engine.operation(id))
            .map(|o| o.approach)
            .or_else(|| {
                engine
                    .selected_feature
                    .and_then(|id| engine.feature(id))
                    .map(|f| f.orientation)
            }),
        feature_bounds_all,
        feature_dim_label,
        safety_overlay: (!cam.safety_overlay.is_empty()).then_some(&cam.safety_overlay),
        show_keepouts: cam.show_keepouts,
        show_material_islands: cam.show_material_islands,
        show_uncertain: cam.show_uncertain,
        collision_diagnostic: (!matches!(
            cam.collision_diagnostic.check_status,
            crate::cam::CollisionCheckStatus::NotChecked
        ))
        .then_some(&cam.collision_diagnostic),
        collision_diag_focus: cam.collision_diag_focus,
        show_collisions: cam.show_collisions,
        show_clearance_warnings: cam.show_clearance_warnings,
        show_uncertain_collisions: cam.show_uncertain_collisions,
        show_collision_segments: cam.show_collision_segments,
    }
}

fn stock_aabb_from_scene(state: &AppState) -> Option<crate::geometry::bounding_box::Aabb> {
    use crate::geometry::bounding_box::Aabb;
    use glam::DVec3;
    let ids = state.scene.stock_source_ids();
    crate::cam::CamSession::union_cad_aabb(&state.scene, &ids).or_else(|| {
        let mut any = false;
        let mut min = DVec3::splat(f64::INFINITY);
        let mut max = DVec3::splat(f64::NEG_INFINITY);
        for obj in &state.scene.objects {
            if obj.body_role().is_some() && !ids.contains(&obj.id) {
                continue;
            }
            if matches!(
                obj.kind,
                crate::scene::ObjectKind::CuttingTool
                    | crate::scene::ObjectKind::ToolHolder
                    | crate::scene::ObjectKind::Toolpath
                    | crate::scene::ObjectKind::Stock
                    | crate::scene::ObjectKind::RemainingStock
                    | crate::scene::ObjectKind::MachineTable
                    | crate::scene::ObjectKind::MachineComponent
                    | crate::scene::ObjectKind::Fixture
            ) {
                continue;
            }
            if let Some(bb) = obj.bounding_box {
                let world = state
                    .scene
                    .world_matrix(obj.id)
                    .unwrap_or(glam::DMat4::IDENTITY);
                let corners = [
                    glam::dvec3(bb.min.x, bb.min.y, bb.min.z),
                    glam::dvec3(bb.max.x, bb.min.y, bb.min.z),
                    glam::dvec3(bb.max.x, bb.max.y, bb.min.z),
                    glam::dvec3(bb.min.x, bb.max.y, bb.min.z),
                    glam::dvec3(bb.min.x, bb.min.y, bb.max.z),
                    glam::dvec3(bb.max.x, bb.min.y, bb.max.z),
                    glam::dvec3(bb.max.x, bb.max.y, bb.max.z),
                    glam::dvec3(bb.min.x, bb.max.y, bb.max.z),
                ];
                for c in corners {
                    let p = world.transform_point3(c);
                    min = min.min(p);
                    max = max.max(p);
                }
                any = true;
            }
        }
        any.then_some(Aabb { min, max })
    })
}

/// Minimal PPM writer for egui [`ColorImage`] GUI captures (no extra image crate).
fn save_color_image_ppm(
    image: &egui::ColorImage,
    path: &std::path::Path,
) -> Result<(), std::io::Error> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let w = image.width();
    let h = image.height();
    let mut out = Vec::with_capacity(64 + w * h * 3);
    use std::io::Write;
    writeln!(out, "P6\n{w} {h}\n255")?;
    for px in &image.pixels {
        out.push(px.r());
        out.push(px.g());
        out.push(px.b());
    }
    std::fs::write(path, out)
}

/// How a model file is loaded: its extension alone decides, the same from the
/// menu and from the command line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ModelFile {
    /// A drawing: becomes a plate.
    Dxf,
    /// A mesh: becomes a solid, or a relief where that fails.
    Stl,
    /// STEP, and any other extension (its import names the fault).
    Step,
}

impl ModelFile {
    fn of(path: &std::path::Path) -> Self {
        match path.extension().and_then(|e| e.to_str()).map(str::to_ascii_lowercase).as_deref() {
            Some("dxf") => Self::Dxf,
            Some("stl") => Self::Stl,
            _ => Self::Step,
        }
    }
}

#[cfg(test)]
mod restart_tests {
    use super::*;

    /// Started over, the program is as at launch: no part, no operations,
    /// no paths, the machine table there.
    #[test]
    fn start_over_is_an_empty_session_with_the_table() {
        let (s, _) = CamApplication::startup_state(None);
        assert!(s.document.is_none() && s.last_path.is_none());
        assert!(s.cam_engine.operations.is_empty());
        assert!(!s.restart_prompt);
        assert!(s.async_plan);
        assert!(s.cam.machine_table_mesh_id_public().is_some(), "{}", s.status);
    }
}

#[cfg(test)]
mod model_file_tests {
    use super::ModelFile;

    /// The extension alone decides how a file is loaded, however it is written.
    #[test]
    fn the_extension_decides_how_a_file_is_loaded() {
        for (name, kind) in [
            ("teil.stl", ModelFile::Stl),
            ("TEIL.STL", ModelFile::Stl),
            ("teil.dxf", ModelFile::Dxf),
            ("Teil.Dxf", ModelFile::Dxf),
            ("teil.step", ModelFile::Step),
            ("teil.STP", ModelFile::Step),
            ("teil.stl.step", ModelFile::Step),
            ("stl", ModelFile::Step),
        ] {
            assert_eq!(ModelFile::of(std::path::Path::new(name)), kind, "{name}");
        }
    }
}

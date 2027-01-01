use crate::app::commands::Answer;
use crate::cad::geometry::CadDocument;
use crate::cad::tessellation::TessellationQuality;
use crate::cam::session::FrameSyncSnapshot;
use crate::cam::{CamEngine, CamSession};
use crate::scene::object_id::{OperationId, ToolpathId};
use crate::scene::scene::Scene;
use crate::viewport::Viewport;
use std::path::PathBuf;
use std::time::Duration;

/// Ribbon tabs ordered by the CAM workflow (G3). `Operation` is a context tab
/// that is only shown while an operation is selected.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum RibbonTab {
    #[default]
    Vorbereiten,
    /// Simple parts made from their sizes.
    Formen,
    Planen,
    Pruefen,
    Simulation,
    Export,
    Ansicht,
    /// Context tab (selected operation).
    Operation,
}

impl RibbonTab {
    /// Always-visible tabs in workflow order.
    pub const ALL: [RibbonTab; 7] = [
        RibbonTab::Vorbereiten,
        RibbonTab::Formen,
        RibbonTab::Planen,
        RibbonTab::Pruefen,
        RibbonTab::Simulation,
        RibbonTab::Export,
        RibbonTab::Ansicht,
    ];

    pub fn label(self) -> &'static str {
        match self {
            RibbonTab::Vorbereiten => t!("state.tab.prepare"),
            RibbonTab::Formen => t!("state.tab.shapes"),
            RibbonTab::Planen => t!("state.tab.plan"),
            RibbonTab::Pruefen => t!("state.tab.check"),
            RibbonTab::Simulation => t!("state.tab.simulation"),
            RibbonTab::Export => t!("state.tab.export"),
            RibbonTab::Ansicht => t!("state.tab.view"),
            RibbonTab::Operation => t!("state.tab.operation"),
        }
    }

    pub fn is_context(self) -> bool {
        matches!(self, RibbonTab::Operation)
    }
}

/// M63 — tabs of the browser panel: model structure first, then the setup
/// (CAM plan with setups and operations, tools, stock).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BrowserTab {
    #[default]
    Modell,
    Setup,
}

impl BrowserTab {
    #[cfg(test)]
    pub const ALL: [BrowserTab; 2] = [BrowserTab::Modell, BrowserTab::Setup];
    pub fn label(self) -> &'static str {
        match self {
            BrowserTab::Modell => t!("state.browser.model"),
            BrowserTab::Setup => t!("state.browser.setup"),
        }
    }
}

/// Paths asked for with operations whose tool does not fit their feature.
#[derive(Debug, Clone, PartialEq)]
pub struct ToolQuestion {
    /// The operations, their tools, what each cuts, why it is refused.
    pub ops: Vec<ToolQuestionOp>,
    /// The paths asked for: of this operation only, or of the whole plan.
    pub only: Option<crate::scene::object_id::OperationId>,
}

/// One operation of a [`ToolQuestion`].
#[derive(Debug, Clone, PartialEq)]
pub struct ToolQuestionOp {
    pub op: crate::scene::object_id::OperationId,
    pub tool: crate::scene::object_id::ToolId,
    pub cut: crate::cam::tool_anyway::AnywayCut,
    pub why: String,
}

/// Answer to a [`ToolQuestion`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToolAnswer {
    /// Make the paths with these tools all the same.
    Anyway,
    /// Make the other paths only.
    Without,
    /// Make no paths.
    Cancel,
}

/// A yes / no question and what goes on with its answer
/// ([`AppState::answer_question`]).
#[derive(Debug, Clone)]
pub enum Question {
    /// Laying the part anew drops the plan of the old pose; clamped in the
    /// rotary chuck with `mount`.
    Repose { change: crate::app::part_pose::PoseChange, mount: Option<crate::app::part_pose::MountRequest> },
    /// The STEP file of the project is not the one it was saved with.
    StepChanged { project: Box<crate::cam::project::CamProjectFile>, project_path: PathBuf, step: PathBuf },
    /// „Modell neu laden“ drops the paths and later clampings.
    ReloadModel,
    /// Another STEP file was handed over by a second start: the changed part
    /// of this window (yes), or a window of its own
    /// ([`AppState::sent_to_new_window`]).
    OtherModel(PathBuf),
    /// Files put beside the part: plan, stock and clampings go.
    AddParts { files: Vec<PathBuf> },
    /// Parts taken off the table, the others stay: their bodies in the file.
    DropParts { model: PathBuf, bodies: Vec<usize>, names: String },
    /// One part moved on the table with the mouse, the others stay.
    MovePart { model: PathBuf, bodies: Vec<usize>, names: String, by: glam::DVec2 },
}

/// Shared application state owned by the UI thread.
pub struct AppState {
    pub document: Option<CadDocument>,
    pub scene: Scene,
    pub cam: CamSession,
    /// Prompt-8 CAM engine (features / planning) — separate from NC playback.
    pub cam_engine: CamEngine,
    pub viewport: Viewport,
    pub last_path: Option<PathBuf>,
    /// Put an imported part on the middle of the table, after the
    /// feature recognition (Setup → Lage beim Import).
    pub place_on_table_on_import: bool,
    /// „Neu beginnen“ was chosen: the app asks, then starts over as at launch.
    pub restart_prompt: bool,
    /// Pose the model was imported with (file → model coordinates).
    pub model_pose: glam::DMat4,
    /// Re-import of the current file in a new pose (Seite auf Tisch / um Z
    /// drehen), started by the application: path, pose, status note.
    pub pending_reimport: Option<(PathBuf, glam::DMat4, String)>,
    /// „Auf A-Achse spannen“: applied after the queued re-import (no table
    /// placement; mount, G54, axis centre, chuck).
    pub pending_mount: Option<crate::app::part_pose::MountRequest>,
    /// Tests: the part counts as held on the rotary axis without a chuck
    /// mount (rotary positions allowed, as before 2026-12-08).
    #[cfg(test)]
    pub test_part_on_axis: bool,
    /// Setup → Maschine → Drehachse: length of the part inside the jaws and which end.
    pub mount_clamp_len: f64,
    /// After an import: a shaft found, „auf die 4. Achse spannen?“ is asked
    /// (`ui::error_modal::show_mount_offer`).
    pub mount_offer: Option<MountOffer>,
    /// A DXF drawing was opened: the plate dialog asks for the thickness
    /// (`ui::error_modal::show_dxf_import`).
    pub dxf_import: Option<DxfImport>,
    /// Plate thickness last used for a DXF [mm].
    pub dxf_thickness: f64,
    pub mount_flip: bool,
    /// Setup → named setup last loaded or saved (kept in the program
    /// settings; empty: none).
    pub setup_preset: String,
    /// „Futter ausrichten“: the chuck is moved with the 3-axis gizmo.
    pub chuck_align: bool,
    /// 3+1 simulation view: rotary turn now shown (`app::sim_machine_pose`).
    pub sim_turn: crate::app::sim_machine_pose::SimTurn,
    /// Rotary view angle [deg] (all tabs; chuck click, selection follow).
    pub view_a_deg: f64,
    /// Selection the rotary view last followed.
    pub view_follow: crate::app::sim_machine_pose::FollowKeys,
    /// Running chuck drag: view angle at its start.
    pub view_turn_drag: Option<f64>,
    /// Auto-Plan on a worker thread with a progress card (the app); off:
    /// at once (headless, tests).
    pub async_plan: bool,
    /// Auto-Plan asked for; the app starts the worker.
    pub plan_requested: bool,
    /// The auto plan asked for is for these parts only (none: all).
    pub plan_parts: Vec<crate::scene::object_id::BodyId>,
    /// „Bahnen berechnen“ asked for; the app starts the worker.
    pub paths_requested: bool,
    /// Ribbon commands not pinned as tiles: only in their group's menu
    /// (saved with the window settings).
    pub ribbon_unpinned: std::collections::BTreeSet<String>,
    /// Order of the tiles in the ribbon groups the user moved tiles in, by
    /// tab and group (saved with the window settings).
    pub ribbon_order: crate::ui::toolbar::RibbonOrder,
    /// With `paths_requested`: only this operation's path (browser menu).
    pub paths_only: Option<crate::scene::object_id::OperationId>,
    /// Chuck data at the start of a gizmo drag (offset applied to them).
    pub chuck_drag_start: Option<(crate::cam::machine_kinematics::RotaryChuck, glam::DVec3)>,
    /// A loaded project waiting for its STEP re-import (`app::project_io`).
    pub pending_project: Option<crate::app::project_io::PendingProject>,
    pub status: String,
    pub import_duration: Option<Duration>,
    pub error: Option<String>,
    /// Show a modal when `error` is set after a failed import.
    pub show_error_modal: bool,
    /// Title of the modal for a planning notice (not an import error):
    /// `None` shows the import wording.
    pub error_title: Option<String>,
    /// The notice is a refused strategy: its reasons, laid out in the modal
    /// instead of the text in `error`.
    pub notice_refused: Vec<crate::cam::refusal::Refusal>,
    /// M52 — „Features neu erkennen“ waits for confirmation because it
    /// discards the existing plan (operations would point to old features).
    pub confirm_rerecognize: bool,
    /// „Modell löschen“ (browser) waits for confirmation.
    pub confirm_remove_model: bool,
    /// Operations whose tool does not fit wait for an answer before the
    /// paths are made.
    pub tool_question: Option<ToolQuestion>,
    /// A yes / no question shown in the program's window
    /// (`ui::error_modal::show_question`) and what waits for its answer.
    pub question: Option<Question>,
    /// „Gravurvorlage laden…“: the drawing read, waiting for its size and
    /// depth in its window.
    pub template_dialog: Option<crate::app::drawing::DrawingDialog>,
    /// How the last text was written.
    pub text_setup: Option<crate::app::drawing::TextSetup>,
    /// Where the drawings laid on end at the part's edge, for the view.
    pub laid_on_lines: crate::cam::session::LaidOnLines,
    /// The STEP file of that window being written.
    pub drawing_job: Option<std::sync::mpsc::Receiver<Result<PathBuf, String>>>,
    /// M56 — open operation dialog (draft copy), shown in the right card.
    pub op_dialog: Option<crate::app::op_dialog::OpDialog>,
    pub tessellation_quality: TessellationQuality,
    pub tessellation_tolerance: f64,
    pub meshes_dirty: bool,
    pub ribbon_tab: RibbonTab,
    /// Findings window open; it opens by itself on new findings.
    pub show_findings: bool,
    /// Key of the findings the window was last opened for.
    pub findings_seen: u64,
    /// G3: command search popup state.
    pub command_search: crate::ui::command_search::CommandSearchState,
    /// Floating browser card width.
    pub browser_width: f32,
    /// M63 — active tab of the browser panel.
    pub browser_tab: BrowserTab,
    /// Floating properties card width.
    pub props_width: f32,
    /// Drag offsets for floating cards (from docked defaults).
    pub card_offsets: crate::ui::shell::CardOffsets,
    /// User-chosen browser card height (0 = fill up to status bar − 10px).
    pub browser_card_height: f32,
    /// User-chosen properties card height (0 = fill up to status bar − 10px).
    pub props_card_height: f32,
    /// Floating tool-library window.
    pub tool_table: crate::ui::tool_table::ToolTableState,
    pub show_setup_window: bool,
    /// Page the settings window jumps to on its next frame.
    pub setup_open_page: Option<&'static str>,
    /// Plasma: the copies window is open.
    pub plasma_copies_open: bool,
    /// Plasma: laying out different parts on sheets (window).
    pub plasma_nest: crate::ui::plasma_nest::NestWindow,
    /// The window „Teile anordnen“ (milling).
    pub arrange: crate::ui::arrange::ArrangeWindow,
    /// Simple parts without a CAD file.
    pub shapes: crate::ui::shape_window::ShapeWindow,
    /// The sheet of a laid out STEP being imported: its size and the corner
    /// of the plates on it [mm].
    pub pending_sheet: Option<(std::path::PathBuf, glam::DVec2, glam::DVec2)>,
    /// The simple part being imported and its raw block.
    pub pending_shape: Option<(std::path::PathBuf, crate::cam::stock_spec::StockSpec)>,
    /// The sheet loaded from the layout with shared cuts and the kerf [mm]
    /// its parts lie apart.
    pub sheet_kerf: Option<(std::path::PathBuf, f64)>,
    /// Plasma: plan the sheet again with its paths (copies changed).
    pub plasma_replan: bool,
    /// Undo / redo of the plan ([`crate::app::undo`]).
    pub history: crate::app::undo::UndoHistory,
    /// Rohteil-Dialog: last values (kept over a restart) and the open dialog.
    pub stock_spec: crate::cam::stock_spec::StockSpec,
    pub stock_dialog: Option<crate::ui::stock_dialog::StockDialog>,
    /// Window „Eigene Werkstoffe“.
    pub own_materials: Option<crate::ui::own_materials::OwnMaterials>,
    /// How the current stock was made (`None`: not by a command, e.g. from a
    /// project file) — to make it again around the part in a new pose.
    pub stock_origin: Option<StockOrigin>,
    /// Envelope of a stock removed by hand and `workpiece_xy` then: a zero
    /// on it follows when the stock is made again.
    pub removed_stock: Option<(crate::geometry::bounding_box::Aabb, glam::DVec2)>,
    /// The vise jaws went with a stock removed by hand: they clamp the next one.
    pub removed_jaws: bool,
    /// Chuck model the clamped part was last held by (`None`: not seen yet).
    pub clamped_chuck_step: Option<String>,
    /// The stock to make again once the queued re-import (new pose) is done.
    pub pending_restock: Option<StockOrigin>,
    /// The sacrificial plate of a re-posed part: laid under its new stock.
    pub pending_plate: Option<crate::cam::sacrificial_plate::SacrificialPlate>,
    /// The clampings of the part (empty: only the one worked on), see
    /// `crate::app::clamping`.
    pub clampings: Vec<crate::cam::project::Clamping>,
    /// The clamping worked on, index into [`Self::clampings`].
    pub active_clamping: usize,
    /// Turned over: the stock the clamping before left (still in its old
    /// place) and the part's world pose then; set once the part lies anew.
    pub pending_turned_stock: Option<(crate::cam::stock::StockBox, glam::DMat4)>,
    /// Switching clampings: the list and the one switched to, taken over
    /// when the stored clamping is applied.
    pub clamping_switch: Option<(Vec<crate::cam::project::Clamping>, usize)>,
    /// „×“ on a setup tab: that clamping (its index) is to be deleted once
    /// the user confirms (`ui::error_modal::show_delete_setup_confirm`).
    pub confirm_delete_clamping: Option<usize>,
    /// Deleting the clamping worked on: the last one goes once the one
    /// before is loaded.
    pub clamping_delete: bool,
    /// Update check and self-update (Hilfe → Nach Updates suchen).
    pub updater: crate::app::updater::Updater,
    /// The app folder's `tools` and `fixtures`: the check at start and the
    /// download of missing files.
    pub appdata: crate::app::appdata::AppData,
}

impl Default for AppState {
    fn default() -> Self {
        Self::new()
    }
}

impl AppState {
    pub fn new() -> Self {
        let quality = TessellationQuality::Medium;
        Self {
            document: None,
            scene: Scene::new(),
            cam: CamSession::new(),
            cam_engine: CamEngine::new(),
            viewport: Viewport::default(),
            last_path: None,
            place_on_table_on_import: true,
            restart_prompt: false,
            model_pose: glam::DMat4::IDENTITY,
            pending_reimport: None,
            pending_mount: None,
            #[cfg(test)]
            test_part_on_axis: false,
            mount_clamp_len: 0.0,
            mount_offer: None,
            dxf_import: None,
            dxf_thickness: 10.0,
            mount_flip: false,
            setup_preset: String::new(),
            chuck_align: false,
            sim_turn: Default::default(),
            view_a_deg: 0.0,
            view_follow: Default::default(),
            view_turn_drag: None,
            async_plan: false,
            plan_requested: false,
            plan_parts: Vec::new(),
            paths_requested: false,
            ribbon_unpinned: Default::default(),
            ribbon_order: Default::default(),
            paths_only: None,
            chuck_drag_start: None,
            pending_project: None,
            status: t!("state.ready").into(),
            import_duration: None,
            error: None,
            show_error_modal: false,
            error_title: None,
            notice_refused: Vec::new(),
            confirm_rerecognize: false,
            confirm_remove_model: false,
            tool_question: None,
            question: None,
            template_dialog: None,
            text_setup: None,
            laid_on_lines: Default::default(),
            drawing_job: None,
            op_dialog: None,
            tessellation_quality: quality,
            tessellation_tolerance: quality.linear_deflection(),
            meshes_dirty: false,
            ribbon_tab: RibbonTab::Vorbereiten,
            show_findings: false,
            findings_seen: 0,
            command_search: Default::default(),
            browser_width: crate::ui::theme::metrics::BROWSER_WIDTH,
            browser_tab: BrowserTab::Modell,
            props_width: crate::ui::theme::metrics::PROPS_WIDTH,
            card_offsets: crate::ui::shell::CardOffsets::default(),
            browser_card_height: 0.0,
            props_card_height: 0.0,
            tool_table: crate::ui::tool_table::ToolTableState::default(),
            show_setup_window: false,
            setup_open_page: None,
            plasma_copies_open: false,
            plasma_nest: Default::default(),
            arrange: Default::default(),
            shapes: Default::default(),
            pending_sheet: None,
            pending_shape: None,
            sheet_kerf: None,
            plasma_replan: false,
            history: Default::default(),
            stock_spec: crate::cam::stock_spec::StockSpec::default(),
            stock_dialog: None,
            own_materials: None,
            stock_origin: None,
            removed_stock: None,
            removed_jaws: false,
            clamped_chuck_step: None,
            pending_restock: None,
            pending_plate: None,
            clampings: Vec::new(),
            active_clamping: 0,
            pending_turned_stock: None,
            clamping_switch: None,
            confirm_delete_clamping: None,
            clamping_delete: false,
            updater: Default::default(),
            appdata: Default::default(),
        }
    }

    /// G3: the context tab is offered while an operation is selected — the
    /// ribbon never switches to it by itself (the user stays in the tab they
    /// chose); it is left when the selection is gone. Returns the tabs to draw.
    pub fn sync_context_tab(&mut self) -> Vec<RibbonTab> {
        let sel = self.cam_engine.selected_operation;
        if sel.is_none() && self.ribbon_tab == RibbonTab::Operation {
            self.ribbon_tab = RibbonTab::Planen;
        }
        let mut tabs = RibbonTab::ALL.to_vec();
        if sel.is_some() {
            tabs.push(RibbonTab::Operation);
        }
        tabs
    }

    pub fn set_tessellation_quality(&mut self, quality: TessellationQuality) {
        self.tessellation_quality = quality;
        if !matches!(quality, TessellationQuality::Custom(_)) {
            self.tessellation_tolerance = quality.linear_deflection();
        }
    }

    /// M52 — true when re-running the recognition would discard a plan.
    pub fn has_plan(&self) -> bool {
        !self.cam_engine.operations.is_empty()
            || !self.cam_engine.setups.is_empty()
            || !self.cam.toolpaths.is_empty()
    }

    /// M52 — run the feature recognition again. With `discard_plan` the
    /// existing plan (setups, operations, toolpaths, path diagnostics) is
    /// dropped first; without it, a present plan refuses the re-run.
    pub fn rerecognize_features(&mut self, discard_plan: bool) {
        self.undoable(crate::i18n::tr("cmd.feature.recognize.label"), |s| s.rerecognize_features_now(discard_plan));
    }

    fn rerecognize_features_now(&mut self, discard_plan: bool) {
        self.confirm_rerecognize = false;
        if self.document.is_none() {
            self.status = t!("state.no_step").into();
            return;
        }
        if self.has_plan() {
            if !discard_plan {
                self.status = t!("state.rerecognize_aborted").into();
                return;
            }
            self.cam.clear_toolpaths(&mut self.scene);
            self.cam.clear_collision_diagnostic();
            self.cam.safety_overlay.clear();
            self.cam_engine.clear_plan();
        }
        let Some(doc) = self.document.as_mut() else {
            return;
        };
        // Kept features (chain contours, edge runs) are already on the table.
        let kept: std::collections::HashSet<_> = self.cam_engine.features.iter().map(|f| f.id).collect();
        let bodies: Vec<_> = doc.bodies.iter().map(|b| b.id).collect();
        match self.cam_engine.run_recognition(doc) {
            Ok(msg) => {
                // The document stays in file coordinates; the part was moved
                // onto the table (`workpiece_xy`): the new features follow it.
                let xy = self.cam_engine.workpiece_xy;
                let at = xy.extend(self.cam_engine.workpiece_z);
                if at.length_squared() > 0.0 {
                    let moved: Vec<_> = self.cam_engine.features.iter().filter(|f| kept.contains(&f.id)).map(|f| (f.id, f.clone())).collect();
                    self.cam_engine.translate_features(&bodies, at);
                    // Undo the shift on the kept ones (they were placed already).
                    for (id, f) in moved {
                        if let Some(slot) = self.cam_engine.feature_mut(id) {
                            *slot = f;
                        }
                    }
                }
                self.status = if discard_plan {
                    t!("state.plan_discarded", msg = msg)
                } else {
                    msg
                };
                self.meshes_dirty = true;
            }
            Err(e) => self.status = t!("state.recognition_failed", e = e),
        }
    }

    /// M50 — B-Rep faces to draw orange: the marked feature's faces, plus the
    /// individually picked faces when that pick belongs to the marked feature
    /// (a stale pick from before a tree selection is not shown). Sorted, unique.
    pub fn feature_highlight_faces(&self) -> Vec<crate::scene::object_id::FaceId> {
        // M55: all marked features (multi selection).
        let mut faces: Vec<_> = self
            .cam_engine
            .marked_features()
            .iter()
            .filter_map(|id| self.cam_engine.feature(*id))
            .flat_map(|f| f.face_ids.iter().copied())
            .collect();
        let picked = &self.cam_engine.selected_face_ids;
        if picked.iter().any(|p| faces.contains(p)) {
            faces.extend(picked.iter().copied());
        }
        faces.sort_by_key(|f| f.0);
        faces.dedup();
        faces
    }

    /// Chain selection: a click on an outline edge makes the closed chain a
    /// contour feature (the same chain is the same feature) and marks it;
    /// `additive` (Shift/Ctrl) adds it to the marks.
    pub fn apply_chain_pick(&mut self, hc: &crate::viewport::viewport::HoverChain, additive: bool) {
        use crate::cam::feature_recognition::edge_chain::{chain_key, contour_from_chain};
        let Some(body) = self.document.as_ref().and_then(|d| d.bodies.iter().find(|b| b.id == hc.body_id)) else {
            self.status = t!("state.chain_no_body").into();
            return;
        };
        let Some(lines) = self.scene.edge_lines.get(&hc.mesh_id) else {
            self.status = t!("state.chain_no_edges").into();
            return;
        };
        if hc.edge_run {
            self.apply_edge_run_pick(hc, additive);
            return;
        }
        if hc.round_wall {
            match crate::app::part_pose::pick_tube_opening(self, hc) {
                Ok(id) => {
                    self.mark_picked(id, additive, true);
                    if let Some(f) = self.cam_engine.feature(id).filter(|f| f.kind == crate::cam::FeatureKind::Hole) {
                        self.status = t!("app.selected", name = &f.name);
                    }
                }
                Err(e) => self.status = t!("state.chain_error", e = e),
            }
            return;
        }
        let key = chain_key(hc.body_id, lines, &hc.chain);
        let w = hc.world;
        let made = self.cam_engine.add_chain_feature(&key, |id| {
            let mut f = contour_from_chain(body, lines, &hc.chain, hc.up_local, id)?;
            f.picked = true;
            // Body-local → world (the workpiece may stand moved on the table).
            f.position = w.transform_point3(f.position);
            f.orientation = w.transform_vector3(f.orientation).normalize_or_zero();
            for p in &mut f.boundary_polyline {
                *p = w.transform_point3(*p);
            }
            if let Some(bb) = f.bounds.as_mut() {
                let d = w.transform_point3(bb.min) - bb.min;
                bb.min += d;
                bb.max += d;
            }
            Ok(f)
        });
        let id = match made {
            Ok(id) => id,
            Err(e) => {
                self.status = t!("state.chain_error", e = e);
                return;
            }
        };
        self.mark_picked(id, additive, false);
    }

    /// The feature just picked in the view is the marked one, or joins them
    /// (`window`: an opening of a tube).
    fn mark_picked(&mut self, id: crate::scene::object_id::FeatureId, additive: bool, window: bool) {
        self.cam_engine.selected_operation = None;
        self.scene.set_selection(None);
        if additive {
            if !self.cam_engine.marked_features().contains(&id) {
                self.cam_engine.toggle_feature_mark(id);
            }
        } else {
            self.cam_engine.select_feature_only(id);
        }
        let faces = self.cam_engine.feature(id).map(|f| f.face_ids.clone()).unwrap_or_default();
        self.cam_engine.selected_face_ids = faces;
        let name = self.cam_engine.feature(id).map(|f| f.name.clone()).unwrap_or_default();
        self.status = if window { t!("state.window_picked", name = name) } else { t!("state.chain_picked", name = name) };
    }

    /// Alt pick of an edge run: it becomes a chamfer feature (Fasen, Fall A)
    /// and is marked. `additive`: a marked edge-run feature of the same body
    /// it joins end to end is replaced by the joined run.
    pub fn apply_edge_run_pick(&mut self, hc: &crate::viewport::viewport::HoverChain, additive: bool) {
        use crate::cam::feature_recognition::edge_chain::{chamfer_from_chain, edge_key, edge_run, lines_of_edge_key};
        let Some(body) = self.document.as_ref().and_then(|d| d.bodies.iter().find(|b| b.id == hc.body_id)) else {
            self.status = t!("state.edge_no_body").into();
            return;
        };
        let Some(lines) = self.scene.edge_lines.get(&hc.mesh_id) else {
            self.status = t!("state.edge_no_edges").into();
            return;
        };
        let mut chain = hc.chain.clone();
        let mut replaced = None;
        if additive && !chain.closed {
            for fid in self.cam_engine.marked_features() {
                let Some(f) = self.cam_engine.feature(fid) else { continue };
                if f.body_id != hc.body_id || !f.chamfer.is_some_and(|g| g.open) {
                    continue;
                }
                let mut allow = lines_of_edge_key(hc.body_id, lines, &f.stable_key);
                if allow.is_empty() {
                    continue;
                }
                allow.extend(chain.lines.iter().copied());
                allow.sort_unstable();
                allow.dedup();
                if let Some(joined) = edge_run(lines, chain.lines[0], hc.up_local, false, Some(&allow)) {
                    if joined.lines.len() == allow.len() {
                        chain = joined;
                        replaced = Some(fid);
                        break;
                    }
                }
            }
        }
        let key = edge_key(hc.body_id, lines, &chain);
        let w = hc.world;
        let made = self.cam_engine.add_chain_feature(&key, |id| {
            let mut f = chamfer_from_chain(body, lines, &chain, hc.up_local, id)?;
            f.picked = true;
            f.position = w.transform_point3(f.position);
            f.orientation = w.transform_vector3(f.orientation).normalize_or_zero();
            for p in &mut f.boundary_polyline {
                *p = w.transform_point3(*p);
            }
            if let Some(bb) = f.bounds.as_mut() {
                let d = w.transform_point3(bb.min) - bb.min;
                bb.min += d;
                bb.max += d;
            }
            Ok(f)
        });
        let id = match made {
            Ok(id) => id,
            Err(e) => {
                self.status = t!("state.edge_error", e = e);
                return;
            }
        };
        self.cam_engine.selected_operation = None;
        self.scene.set_selection(None);
        if let Some(old) = replaced {
            if self.cam_engine.marked_features().contains(&old) {
                self.cam_engine.toggle_feature_mark(old);
            }
            // Part of the joined run now.
            if old != id && self.cam_engine.feature(old).is_some_and(|f| f.picked) {
                self.cam_engine.remove_features(&[old]);
            }
        }
        if additive {
            if !self.cam_engine.marked_features().contains(&id) {
                self.cam_engine.toggle_feature_mark(id);
            }
        } else {
            self.cam_engine.select_feature_only(id);
        }
        let faces = self.cam_engine.feature(id).map(|f| f.face_ids.clone()).unwrap_or_default();
        self.cam_engine.selected_face_ids = faces;
        let name = self.cam_engine.feature(id).map(|f| f.name.clone()).unwrap_or_default();
        self.status = t!("state.edge_picked", name = name);
    }

    /// M37 — viewport click on a B-Rep face: select the most specific feature
    /// that owns the face (not the whole body). `additive` (Shift/Ctrl) toggles
    /// the face in the face selection instead of replacing it.
    /// Feature a face belongs to — the most specific: non-contour features
    /// first, then the one with the fewest faces.
    pub fn face_owner(
        &self,
        face: crate::scene::object_id::FaceId,
        body: crate::scene::object_id::BodyId,
    ) -> Option<&crate::cam::feature::CamFeature> {
        self.cam_engine
            .features
            .iter()
            .filter(|f| f.body_id == body && f.face_ids.contains(&face))
            .min_by_key(|f| (matches!(f.kind, crate::cam::FeatureKind::Contour) as u8, f.face_ids.len()))
    }

    /// Faces of the feature under the pointer (empty: none there).
    pub fn hover_feature_faces(&self) -> Vec<crate::scene::object_id::FaceId> {
        self.viewport
            .hover_face
            .and_then(|(face, body)| self.face_owner(face, body))
            .map(|f| f.face_ids.clone())
            .unwrap_or_default()
    }

    /// The features a rubber band closed round are marked (with Strg/Shift
    /// added to the marked ones), their faces on the band's side picked.
    pub fn apply_box_pick(
        &mut self,
        picks: &[(crate::scene::object_id::FeatureId, Vec<crate::scene::object_id::FaceId>)],
        additive: bool,
    ) {
        self.cam_engine.selected_operation = None;
        self.scene.set_selection(None);
        if !additive {
            self.cam_engine.selected_feature = None;
            self.cam_engine.selected_features.clear();
            self.cam_engine.selected_face_ids.clear();
        }
        for (id, faces) in picks {
            if !self.cam_engine.marked_features().contains(id) {
                self.cam_engine.toggle_feature_mark(*id);
            }
            for face in faces {
                if !self.cam_engine.selected_face_ids.contains(face) {
                    self.cam_engine.selected_face_ids.push(*face);
                }
            }
        }
        let ids = picks;
        self.status = if ids.is_empty() && !additive {
            t!("state.band_empty").into()
        } else {
            t!("state.band_marked", n = ids.len(), all = self.cam_engine.marked_features().len()).into()
        };
    }

    pub fn apply_face_pick(
        &mut self,
        face: crate::scene::object_id::FaceId,
        body: crate::scene::object_id::BodyId,
        additive: bool,
    ) {
        if additive {
            self.cam_engine.toggle_face_selection(face);
        } else {
            self.cam_engine.selected_face_ids.clear();
            self.cam_engine.selected_face_ids.push(face);
        }
        let owner = self.face_owner(face, body).map(|f| (f.id, f.name.clone()));
        self.cam_engine.selected_operation = None;
        self.scene.set_selection(None);
        match owner {
            Some((id, name)) => {
                if additive {
                    // M55: Strg/Shift extends the feature marks as well; the
                    // feature leaves the marks when none of its faces stays picked.
                    let picked_now = self.cam_engine.selected_face_ids.contains(&face);
                    let marked = self.cam_engine.marked_features().contains(&id);
                    if picked_now && !marked {
                        self.cam_engine.toggle_feature_mark(id);
                    } else if picked_now {
                        self.cam_engine.selected_feature = Some(id);
                    } else if marked {
                        let any_left = self
                            .cam_engine
                            .feature(id)
                            .is_some_and(|f| {
                                f.face_ids
                                    .iter()
                                    .any(|x| self.cam_engine.selected_face_ids.contains(x))
                            });
                        if !any_left {
                            self.cam_engine.toggle_feature_mark(id);
                        }
                    }
                    self.status = t!(
                        "state.features_marked",
                        n = self.cam_engine.marked_features().len(),
                        faces = self.cam_engine.selected_face_ids.len(),
                        name = name
                    );
                } else {
                    self.cam_engine.select_feature_only(id);
                    self.status = t!("state.feature_selected", name = name);
                }
            }
            None => {
                self.cam_engine.selected_feature = None;
                self.cam_engine.selected_features.clear();
                self.status = t!("state.face_no_feature", face = face.0);
            }
        }
    }

    /// Same path as a feature-tree operation click (Phase 10.5).
    ///
    /// Activates the linked toolpath, rebuilds HeightField + RestVolume3D, pushes
    /// Restmesh and marks GPU dirty. Tests must call this (not only session APIs)
    /// to prove interactive GUI frame switching.
    pub fn select_operation_gui(&mut self, op_id: OperationId) -> Option<FrameSyncSnapshot> {
        self.select_operation_gui_ex(op_id, true)
    }

    /// [`Self::select_operation_gui`]; `rebuild` false keeps the material as
    /// it is (playback carries it on into the next operation).
    fn select_operation_gui_ex(&mut self, op_id: OperationId, rebuild: bool) -> Option<FrameSyncSnapshot> {
        let t0 = std::time::Instant::now();
        let before = self.cam.capture_frame_sync_with_scene(
            &self.cam_engine,
            Some(&self.scene),
            "before_select",
        );
        self.cam_engine.selected_operation = Some(op_id);
        self.scene.set_selection(None);
        let activated = self
            .cam
            .activate_operation_toolpath(&self.cam_engine, op_id);
        if activated {
            self.cam.set_only_active_toolpath_visible(&mut self.scene);
        }
        if activated && rebuild {
            self.cam.follow_playback(true);
            if self.cam.show_remaining_mesh {
                let _ = self.cam.push_remaining_mesh(&mut self.scene);
                self.meshes_dirty = true;
            }
        }
        if let Some(op) = self.cam_engine.operation(op_id) {
            let fid = op.feature_id;
            let name = op.name.clone();
            let kind = op.kind.label().to_string();
            let feas = op.feasibility.label().to_string();
            let reject = op
                .strategy_notes
                .iter()
                .find(|n| {
                    crate::i18n::starts_with_key(n, crate::cam::session::PATH_REJECTED_NOTE)
                        || crate::i18n::starts_with_key(n, crate::cam::session::NOTHING_TO_CUT_NOTE)
                })
                .cloned();
            self.cam_engine.selected_feature = Some(fid);
            self.status = if let Some(why) = reject {
                t!("state.op_status_why", name = name, kind = kind, feas = feas, why = why)
            } else {
                t!("state.op_status", name = name, kind = kind, feas = feas)
            };
        }
        let mut after = self.cam.capture_frame_sync_with_scene(
            &self.cam_engine,
            Some(&self.scene),
            "after_select",
        );
        after.label = format!(
            "after_select op={} switch_ms={:.3}",
            op_id.0,
            t0.elapsed().as_secs_f64() * 1000.0
        );
        self.cam.record_frame_switch(before, after.clone());
        if activated { Some(after) } else { None }
    }

    /// Select by 1-based index in the engine operation order (GUI tree order).
    pub fn select_operation_gui_by_index(&mut self, one_based: usize) -> Option<FrameSyncSnapshot> {
        let order: Vec<_> = if self.cam_engine.operation_order.is_empty() {
            self.cam_engine.operations.iter().map(|o| o.id).collect()
        } else {
            self.cam_engine.operation_order.clone()
        };
        let id = order.get(one_based.saturating_sub(1)).copied()?;
        self.select_operation_gui(id)
    }

    /// Playback combo path: activate a toolpath and keep engine selection in sync.
    /// Playback reached the end of the active operation's path: start the
    /// next operation of the plan (its path from the start, playing); after
    /// the last one the first again when looping, else stop at the end.
    pub fn play_next_operation(&mut self) {
        let order: Vec<ToolpathId> =
            self.cam.toolpaths_for_playback(&self.cam_engine).into_iter().map(|(id, _)| id).collect();
        let Some(cur) = self.cam.active_toolpath else {
            return;
        };
        let next = match order.iter().position(|t| *t == cur) {
            Some(i) if i + 1 < order.len() => Some(order[i + 1]),
            _ if self.cam.playback.loop_playback => order.first().copied(),
            _ => None,
        };
        let Some(next) = next else {
            self.status = t!("state.playback_done").into();
            return;
        };
        // On to a later path: the material carved so far is where it starts
        // (no rebuild of all paths before it — seconds on a turned part).
        let later = order.iter().position(|t| *t == next) > order.iter().position(|t| *t == cur);
        let op = self.cam_engine.operations.iter().find(|o| o.toolpath_id == Some(next)).map(|o| o.id);
        match op {
            Some(op) if later && self.cam.finish_live_rest() => {
                let _ = self.select_operation_gui_ex(op, false);
                self.cam.continue_live_rest();
            }
            _ => {
                let _ = self.select_toolpath_gui(next);
            }
        }
        self.cam.playback.progress = 0.0;
        self.cam.playback.playing = true;
        let name = self
            .cam_engine
            .operations
            .iter()
            .find(|o| o.toolpath_id == Some(next))
            .map(|o| o.name.clone())
            .unwrap_or_default();
        self.status = t!("state.playback_op", name = name);
    }

    pub fn select_toolpath_gui(&mut self, tid: ToolpathId) -> Option<FrameSyncSnapshot> {
        if let Some(op) = self
            .cam_engine
            .operations
            .iter()
            .find(|o| o.toolpath_id == Some(tid))
        {
            let id = op.id;
            return self.select_operation_gui(id);
        }
        let before = self.cam.capture_frame_sync(&self.cam_engine, "before_path");
        self.cam.active_toolpath = Some(tid);
        self.cam.playback.reset();
        if let Some(f) = self.cam.toolpath_cut_frame(tid) {
            self.cam.heightfield_frame = Some(f);
        }
        self.cam.follow_playback(true);
        if self.cam.show_remaining_mesh {
            let _ = self.cam.push_remaining_mesh(&mut self.scene);
            self.meshes_dirty = true;
        }
        let after = self.cam.capture_frame_sync(&self.cam_engine, "after_path");
        self.cam.record_frame_switch(before, after.clone());
        Some(after)
    }

    /// Finish an import (GUI worker or in-process): new model, pose,
    /// feature recognition (STEP threads in file coordinates through the
    /// pose), then onto the table middle. Returns the status additions.
    pub fn apply_import(&mut self, mut document: CadDocument, mut scene: Scene, pose: Option<glam::DMat4>) -> String {
        // A relief STEP: its mesh, placed like the box.
        crate::cad::relief::attach(&mut document, &mut scene, pose.unwrap_or(glam::DMat4::IDENTITY));
        // The same file again (another pose, another clamping): its bodies
        // keep their roles.
        let same = self.document.as_ref().is_some_and(|d| d.source_path == document.source_path);
        let kept = if same { self.body_role_records() } else { Vec::new() };
        let wound = if same { self.wound_templates() } else { None };
        self.replace_model(document, scene);
        self.take_import_roles(&kept);
        self.model_pose = pose.unwrap_or(glam::DMat4::IDENTITY);
        self.cam_engine.step_pose = pose;
        // Rotary positions (and the features they turn up) only for a part
        // clamped in the chuck; on the table the axis cannot turn it.
        // A plan fitted to a changed part brings its mount: the features the
        // axis turns up are looked for as they were.
        let mounted = self.pending_project.as_ref().is_some_and(|p| p.changed.is_some() && p.project.view.rotary_mount.is_some());
        self.cam_engine.machine_kinematics.part_off_axis = self.pending_mount.is_none() && !mounted;
        #[cfg(test)]
        if self.test_part_on_axis {
            self.cam_engine.machine_kinematics.part_off_axis = false;
            self.cam.test_table_under_stock = true;
        }
        let mut out = String::new();
        if let Some(doc) = self.document.as_mut() {
            match self.cam_engine.run_recognition(doc) {
                Ok(msg) => {
                    out.push_str(&msg);
                    match self.pending_mount.take() {
                        // Clamped on the rotary axis: the pose put it there.
                        // The face clicked for the clamping axis is done with
                        // (picked, it would limit the plan to its contours).
                        Some(m) => {
                            self.cam_engine.clear_picks();
                            out.push_str(&format!(" · {}", self.apply_mount(m)));
                            crate::app::part_pose::set_tube_holes(self);
                        }
                        None => {
                            self.cam.rotary_mount = None;
                            // The chuck's jaws close again.
                            self.cam.sync_chuck_object(&mut self.scene);
                            // Recognised in file coordinates; now onto the table.
                            if let Some(placed) = self.place_model_on_table() {
                                out.push_str(&format!(" · {placed}"));
                            }
                            self.lay_as_moved();
                        }
                    }
                    self.meshes_dirty = true;
                }
                Err(err) => {
                    out.push_str(&t!("state.recognition_error", err = err));
                    eprintln!("cam-develop: Feature-Erkennung: {err}");
                }
            }
        }
        self.find_pieces();
        // Re-posed part (clamped, laid down, turned): its stock again, now
        // that the part sits where it goes.
        if let Some(origin) = self.pending_restock.take() {
            let msg = self.restock(origin);
            out.push_str(&format!(" · {msg}"));
            // The plate stays: it lies on the table under the new stock.
            if let Some(p) = self.pending_plate.take() {
                if let Err(e) = self.cam.set_plate(&mut self.scene, Some(p)) {
                    out.push_str(&format!(" · {e}"));
                }
            }
            if let Some(msg) = self.after_stock_change(None) {
                out.push_str(&format!(" · {msg}"));
            }
        }
        // Turned over: the stock of the clamping before goes the part's way.
        if let Some(msg) = self.lay_turned_stock() {
            out.push_str(&format!(" · {msg}"));
        }
        // A tube clamped under the plasma without a stock (with one, seating
        // it checked): openings at the jaws.
        if self.cam.rotary_mount.is_some() && self.cam.stock.is_none() {
            if let Some(w) = self.tube_jaw_notice() {
                out.push_str(&format!(" · {w}"));
            }
        }
        if let Some((was, features)) = wound {
            self.wound_templates_again(was, features);
        }
        out
    }

    /// The drawings wound round the part and where it lies, to go with it
    /// into the chuck or back on the table. Not with several clampings or a
    /// project on its way: those bring their own features.
    fn wound_templates(&self) -> Option<(glam::DMat4, Vec<(usize, crate::cam::feature::CamFeature)>)> {
        if self.pending_project.is_some() || !self.clampings.is_empty() || self.clamping_switch.is_some() {
            return None;
        }
        let doc = self.document.as_ref()?;
        let features: Vec<_> = self
            .cam_engine
            .features
            .iter()
            .filter(|f| f.wrap.is_some() && crate::cam::engrave_template::is_template(f))
            .filter_map(|f| Some((doc.bodies.iter().position(|b| b.id == f.body_id)?, f.clone())))
            .collect();
        (!features.is_empty()).then_some((crate::app::part_pose::model_world_pose(self)?, features))
    }

    fn wound_templates_again(&mut self, was: glam::DMat4, features: Vec<(usize, crate::cam::feature::CamFeature)>) {
        let Some(now) = crate::app::part_pose::model_world_pose(self) else { return };
        let by = now * was.inverse();
        for (k, f) in features {
            let Some(body) = self.document.as_ref().and_then(|d| d.bodies.get(k)).map(|b| b.id) else { continue };
            let mut n = crate::cam::engrave_template::wound_moved(&f, by);
            n.body_id = body;
            let key = n.stable_key.clone();
            if let Ok(id) = self.cam_engine.add_chain_feature(&key, |id| {
                n.id = id;
                Ok(n)
            }) {
                self.cam_engine.select_feature_only(id);
            }
        }
    }

    /// The simple part just imported gets its raw block.
    pub fn stock_of_shape(&mut self, path: &std::path::Path) {
        let Some((_, spec)) = self.pending_shape.take().filter(|s| s.0 == path) else { return };
        let before = std::mem::take(&mut self.status);
        let msg = match crate::app::commands::create_stock(self, spec) {
            Ok(()) => std::mem::take(&mut self.status),
            Err(e) => t!("commands.stock_error", err = e),
        };
        self.status = format!("{before} · {msg}");
    }

    /// The sheet of a laid out STEP just imported becomes its stock.
    pub fn stock_from_sheet(&mut self, path: &std::path::Path) {
        let Some((_, size, corner)) = self.pending_sheet.take().filter(|s| s.0 == path) else { return };
        let Some(part) = crate::cam::CamSession::union_cad_aabb(&self.scene, &self.scene.part_body_ids()) else { return };
        let min = part.min - corner.extend(0.0);
        let sheet = crate::geometry::bounding_box::Aabb { min, max: glam::DVec3::new(min.x + size.x, min.y + size.y, part.max.z) };
        match self.cam.set_stock_from_aabb(&mut self.scene, sheet, 0.0) {
            Ok(_) => {
                self.stock_origin = None;
                if let Some(msg) = self.after_stock_change(None) {
                    self.status.push_str(&format!(" · {msg}"));
                }
                self.meshes_dirty = true;
            }
            Err(e) => self.status.push_str(&format!(" · {e}")),
        }
    }

    /// After the stock was made or removed (`old`: the one before): the chuck
    /// holds it ([`Self::seat_in_chuck`]) and the work zeros on it follow.
    /// In the chuck a zero at the free end (of the old stock or of the part)
    /// goes to the free end of the new stock, on the axis; on the table a zero
    /// on a corner, face centre or the middle of the old stock goes to the
    /// same place of the new one. Every other zero stays with the part.
    /// Returns the status addition.
    pub fn after_stock_change(&mut self, old: Option<crate::geometry::bounding_box::Aabb>) -> Option<String> {
        let mut out: Vec<String> = self.zeros_follow_stock(old).into_iter().collect();
        // The table stands fixed: the stock is laid onto it.
        out.extend(self.seat_on_table());
        (!out.is_empty()).then(|| out.join(" · "))
    }

    /// [`Self::after_stock_change`] without laying the stock onto the table.
    fn zeros_follow_stock(&mut self, old: Option<crate::geometry::bounding_box::Aabb>) -> Option<String> {
        const NEAR: f64 = 0.01;
        let part = |s: &Self| crate::cam::CamSession::union_cad_aabb(&s.scene, &s.scene.part_body_ids());
        // Removed and made again: the zero still stands on the one before.
        let old = old.or_else(|| {
            let (bb, at) = self.removed_stock.take()?;
            let d = (self.cam_engine.workpiece_xy - at).extend(0.0);
            Some(crate::geometry::bounding_box::Aabb { min: bb.min + d, max: bb.max + d })
        });
        self.removed_stock = None;
        let (part0, xy0) = (part(self), self.cam_engine.workpiece_xy);
        let mut out: Vec<String> = self.seat_in_chuck().into_iter().collect();
        let moved = (self.cam_engine.workpiece_xy - xy0).extend(0.0);
        let new = self.cam.stock.as_ref().map(|s| s.aabb);
        if let (None, Some(o)) = (new, old) {
            let o = crate::geometry::bounding_box::Aabb { min: o.min + moved, max: o.max + moved };
            self.removed_stock = Some((o, self.cam_engine.workpiece_xy));
        }
        let to: Box<dyn Fn(glam::DVec3) -> Option<glam::DVec3>> = match self.cam.rotary_mount {
            Some(m) => {
                let free = move |b: crate::geometry::bounding_box::Aabb| b.min.dot(m.axis).max(b.max.dot(m.axis));
                let target = free(new.or_else(|| part(self))?);
                let from: Vec<f64> = [old, part0].into_iter().flatten().map(|b| free(b) + moved.dot(m.axis)).collect();
                // Along the axis only: the zero stays on it.
                Box::new(move |p| {
                    let at = p.dot(m.axis);
                    from.iter().any(|f| (f - at).abs() < NEAR).then(|| p + m.axis * (target - at))
                })
            }
            None => match (old, new) {
                (Some(a), Some(b)) => Box::new(move |p| {
                    let mut q = p;
                    for i in 0..3 {
                        let places = [(a.min[i], b.min[i]), (0.5 * (a.min[i] + a.max[i]), 0.5 * (b.min[i] + b.max[i])), (a.max[i], b.max[i])];
                        q[i] = places.iter().find(|x| (x.0 - p[i]).abs() < NEAR)?.1;
                    }
                    Some(q)
                }),
                _ => return (!out.is_empty()).then(|| out.join(" · ")),
            },
        };
        let mut changed = false;
        let mut put = |o: &mut glam::DVec3| {
            if let Some(q) = to(*o).filter(|q| (*q - *o).length() > 1e-6) {
                *o = q;
                changed = true;
            }
        };
        put(&mut self.cam.wcs_origin);
        self.cam_engine.setups.iter_mut().for_each(|s| put(&mut s.frame.origin));
        self.cam_engine.wcs.frames.iter_mut().for_each(|f| put(&mut f.origin));
        if changed {
            self.cam_engine.recompute_order();
            let o = self.cam.wcs_origin;
            out.push(t!("state.wcs_follows_stock", x = format!("{:.1}", o.x), y = format!("{:.1}", o.y), z = format!("{:.1}", o.z)));
            if self.drop_paths() {
                out.push(t!("state.seated_paths_dropped").into());
            }
            self.meshes_dirty = true;
        }
        (!out.is_empty()).then(|| out.join(" · "))
    }

    /// Remove every path (it belongs to another place or zero), its operation
    /// is outdated; `false`: there was none.
    pub(crate) fn drop_paths(&mut self) -> bool {
        if self.cam.toolpaths.is_empty() {
            return false;
        }
        self.invalidate_all_paths();
        self.cam.clear_toolpaths(&mut self.scene);
        true
    }

    /// The table's place changed (its size, the process, a project from
    /// another table or from before it stood in the machine zero): the
    /// workpiece keeps its place on it — part, features, work offsets, stock
    /// and clamping move with it, the paths are dropped and outdated.
    pub fn follow_table(&mut self) -> Option<String> {
        let top = self.cam.table_top();
        let d = top - std::mem::replace(&mut self.cam.table_base, top);
        if d.length() < 1e-9 {
            return None;
        }
        let model = self.model_object_ids();
        if model.is_empty() && self.cam.stock.is_none() && self.cam_engine.features.is_empty() {
            return None;
        }
        let had_paths = self.drop_paths();
        if model.is_empty() {
            // A project without its part: its features at least.
            let bodies: Vec<_> = self.cam_engine.features.iter().map(|f| f.body_id).collect();
            self.cam_engine.translate_features(&bodies, glam::dvec3(d.x, d.y, 0.0));
        }
        self.move_model(d);
        // The view goes along: the workpiece stays where it is in the picture.
        let view = &mut self.viewport;
        for cam in std::iter::once(&mut view.camera).chain(view.prev_camera.as_mut()) {
            cam.set_pivot(cam.target + d);
        }
        if let Some(m) = self.cam.rotary_mount.as_mut() {
            m.base = top;
        }
        let _ = self.cam.add_machine_table(&mut self.scene);
        self.cam_engine.recompute_order();
        self.meshes_dirty = true;
        let mut msg = t!("state.followed_table", dx = format!("{:+.1}", d.x), dy = format!("{:+.1}", d.y), dz = format!("{:+.1}", d.z)).to_string();
        if had_paths {
            msg.push_str(&format!(" · {}", t!("state.seated_paths_dropped")));
        }
        Some(msg)
    }

    /// The table stands fixed (the plasma cutter's floor at Z 0 likewise);
    /// the stock lies on it — on the sacrificial plate when there is one:
    /// the workpiece moves in Z where it does not (`CamSession::seat_on_table`).
    /// Returns the status line.
    pub fn seat_on_table(&mut self) -> Option<String> {
        let dz = self.cam.seat_on_table(&mut self.cam_engine, &mut self.scene)?;
        self.cam_engine.recompute_order();
        self.meshes_dirty = true;
        Some(t!("state.table_seated", dz = format!("{dz:+.2}")))
    }

    /// Part on the rotary axis: the chuck holds the stock (without one, the
    /// part). Its end stands the clamp length inside the jaws: where it does
    /// not, part, features, work offsets and stock move along the axis (the
    /// jaws' opening follows by itself, `CamSession::sync_chuck_object`).
    /// Returns the status addition.
    fn seat_in_chuck(&mut self) -> Option<String> {
        let m = self.cam.rotary_mount?;
        let u = m.axis;
        if u.z.abs() > 1e-9 {
            return None;
        }
        let stock = self.cam.stock.clone();
        let held = match &stock {
            Some(s) => s.aabb,
            None => crate::cam::CamSession::union_cad_aabb(&self.scene, &self.scene.part_body_ids())?,
        };
        let end = ((held.min + held.max) * 0.5).dot(u) - 0.5 * (held.max - held.min).dot(u.abs());
        let by = m.jaw_end().dot(u) - m.clamp_len - end;
        let mut out: Vec<String> = Vec::new();
        if by.abs() > 1e-6 {
            let d = u * by;
            // They lie where the part was.
            let had_paths = self.drop_paths();
            let roots = model_root_ids(&self.scene);
            translate_workpiece_xy(&mut self.scene, &mut self.cam_engine, &roots, d.x, d.y);
            self.cam.translate_wcs_origin_xy(d.x, d.y);
            if let Some(s) = stock.clone() {
                if let Err(e) = self.cam.set_stock_box(&mut self.scene, s.translated(d)) {
                    return Some(t!("state.restock_failed", err = e));
                }
            }
            let (by, len) = (format!("{by:+.1}"), format!("{:.1}", m.clamp_len));
            out.push(if stock.is_some() { t!("state.stock_seated", len = len, by = by) } else { t!("state.part_seated", len = len, by = by) });
            if had_paths {
                out.push(t!("state.seated_paths_dropped").into());
            }
        }
        // Removing the stock dropped them.
        if self.cam.fixture_object_ids().is_empty() {
            let _ = self.cam.add_fixtures(&mut self.scene);
        }
        if let Some(s) = &stock {
            let d = 2.0 * self.cam.chuck_jaw_r;
            if d > m.chuck.chuck_d {
                out.push(t!("state.stock_too_big_for_chuck", d = format!("{d:.1}"), chuck = format!("{:.1}", m.chuck.chuck_d)));
            }
            if !s.is_bar_along(u) && self.cam.chuck_jaws_uneven {
                out.push(t!("state.stock_not_round_in_chuck").into());
            }
        }
        // Under the plasma: openings of the tube at the jaws, now that the
        // stock sits in them.
        if let Some(w) = self.tube_jaw_notice() {
            out.push(w);
        }
        self.meshes_dirty = true;
        (!out.is_empty()).then(|| out.join(" · "))
    }

    /// The chuck in the machine data is another one (model, measures, place)
    /// than the one the part is clamped in: it is clamped in the new one —
    /// moved with the end of the jaws, no deeper than they reach — and its
    /// paths are outdated. Not for another axis direction (the part is
    /// clamped anew for that). Returns the status line.
    pub fn follow_chuck(&mut self) -> Option<String> {
        use crate::cam::machine_kinematics::RotaryConfig;
        let step = self.cam.tool_library.machine.chuck_step.clone();
        let Some(old) = self.cam.rotary_mount else {
            self.clamped_chuck_step = None;
            return None;
        };
        let other_model = self.clamped_chuck_step.replace(step.clone()).is_some_and(|s| s != step);
        let RotaryConfig::Configured(a) = self.cam.tool_library.machine.kinematics.rotary else { return None };
        let chuck = a.chuck.filter(|c| c.is_valid() && c.on_table)?;
        if (a.axis_machine.normalize() - old.axis).length() > 1e-6 || (chuck == old.chuck && !other_model) {
            return None;
        }
        let mut new = old;
        new.chuck = chuck;
        new.clamp_len = old.clamp_len.min(chuck.jaw_len);
        self.drop_paths();
        self.invalidate_all_paths();
        let d = new.jaw_end() - old.jaw_end();
        self.cam.rotary_mount = Some(new);
        if d.length() > 1e-9 {
            self.move_model(d);
        }
        let _ = self.cam.add_machine_table(&mut self.scene);
        let _ = self.cam.add_fixtures(&mut self.scene);
        let seated = self.seat_in_chuck();
        // The jaws close onto the stock where it stands now: shown before
        // the part moved, they were opened onto its old place (a large chuck
        // swapped for a small one, another axis height).
        self.cam.sync_chuck_object(&mut self.scene);
        self.cam_engine.recompute_order();
        self.meshes_dirty = true;
        let msg = t!("state.chuck_changed").to_string();
        Some(seated.map_or(msg.clone(), |s| format!("{msg} · {s}")))
    }

    /// The warning of [`crate::cam::CamSession::tube_jaw_warning`], also in
    /// the notice modal; the status addition.
    fn tube_jaw_notice(&mut self) -> Option<String> {
        let (title, w) = self.document.as_ref().and_then(|d| self.cam.tube_jaw_warning(&self.scene, d))?;
        self.show_notice(title, w.clone());
        Some(format!("⚠ {w}"))
    }

    /// After the re-import of a part clamped on the rotary axis: mount state,
    /// G54 on the axis at the free end face, the axis centre known in G54
    /// (0, 0, 0 — machine data), table and chuck in the scene.
    fn apply_mount(&mut self, m: crate::app::part_pose::MountRequest) -> String {
        use crate::cam::machine_kinematics::RotaryConfig;
        self.cam.rotary_mount = Some(m.mount);
        self.clamped_chuck_step = Some(self.cam.tool_library.machine.chuck_step.clone());
        let f = self.cam_engine.wcs.frame_mut(crate::cam::wcs::WcsSlot::G54);
        f.origin = m.g54_origin;
        f.orientation = glam::DQuat::IDENTITY;
        self.cam.wcs_origin = m.g54_origin;
        for kin in [&mut self.cam_engine.machine_kinematics, &mut self.cam.tool_library.machine.kinematics] {
            if let RotaryConfig::Configured(a) = &mut kin.rotary {
                a.center_wcs = Some(glam::DVec3::ZERO);
            }
        }
        let _ = self.cam.save_tool_library();
        let _ = self.cam.add_machine_table(&mut self.scene);
        let _ = self.cam.add_fixtures(&mut self.scene);
        self.cam.sync_work_envelope();
        let mut out = t!(
            "state.g54_on_face",
            x = format!("{:.1}", m.g54_origin.x),
            y = format!("{:.1}", m.g54_origin.y),
            z = format!("{:.1}", m.g54_origin.z)
        )
        .to_string();
        // A relief bar on the axis: the lettering cut into its mesh.
        if let Some(names) = crate::app::part_pose::relief_lettering(self) {
            out.push_str(&format!(" · {names}"));
        }
        out
    }

    /// Queue the re-import of the current file in the pose of `change`
    /// (asks first when a plan exists — it belongs to the old pose).
    /// `false`: not done, or asked in the program's window first.
    pub fn request_repose<A: Into<Answer>>(&mut self, change: crate::app::part_pose::PoseChange, confirm: impl FnOnce(&str) -> A) -> bool {
        self.repose_or_ask(change, None, confirm)
    }

    /// [`Self::request_repose`] into the rotary chuck: with the import the
    /// part is clamped as `mount` says.
    pub fn request_mount<A: Into<Answer>>(
        &mut self,
        change: crate::app::part_pose::PoseChange,
        mount: crate::app::part_pose::MountRequest,
        confirm: impl FnOnce(&str) -> A,
    ) -> bool {
        self.repose_or_ask(change, Some(mount), confirm)
    }

    /// Asks whether the parts of these bodies go off the table; the others
    /// stay. Every part: the whole model goes (asked as such).
    pub fn ask_drop_parts(&mut self, ids: &[crate::scene::object_id::BodyId]) {
        let (Some(doc), Some((model, _))) = (self.document.as_ref(), self.arranged_model()) else { return };
        let (bodies, names): (Vec<usize>, Vec<&str>) = doc.bodies.iter().enumerate().filter(|(_, b)| ids.contains(&b.id)).map(|(k, b)| (k, b.name.as_str())).unzip();
        if bodies.len() == doc.bodies.len() {
            self.confirm_remove_model = true;
        } else if !bodies.is_empty() {
            self.question = Some(Question::DropParts { model, bodies, names: names.join(", ") });
        }
    }

    /// The answer to the question shown in the program's window: what waited
    /// for it goes on, or is called off.
    pub fn answer_question(&mut self, yes: bool) {
        match self.question.take() {
            Some(Question::Repose { change, mount }) => {
                self.repose_or_ask(change, mount, |_| yes);
            }
            Some(Question::StepChanged { project, project_path, step }) => {
                if yes {
                    self.load_project_with(&project_path, *project, step);
                } else {
                    self.status = t!("project.load_aborted").into();
                }
            }
            Some(Question::ReloadModel) => {
                // Also asked where nothing is lost (`ask_reload`).
                if yes {
                    self.reload_model(|_| Answer::Yes);
                } else {
                    self.status = t!("reload.aborted").into();
                }
            }
            Some(Question::OtherModel(step)) => {
                if yes {
                    self.load_as_changed(step);
                } else {
                    self.status = t!("reload.other_aborted").into();
                }
            }
            Some(Question::DropParts { model, bodies, .. }) => {
                if yes {
                    self.arrange.drop_bodies(bodies, model);
                } else {
                    self.status = t!("arrange.drop_aborted").into();
                }
            }
            Some(Question::MovePart { model, bodies, by, .. }) => {
                if yes {
                    self.arrange.move_bodies(bodies, model, by);
                } else {
                    self.status = t!("arrange.move_aborted").into();
                }
            }
            Some(Question::AddParts { files }) => {
                if yes {
                    self.arrange.add_files(files);
                } else {
                    self.status = t!("arrange.add_aborted").into();
                }
            }
            None => {}
        }
    }

    fn repose_or_ask<A: Into<Answer>>(
        &mut self,
        change: crate::app::part_pose::PoseChange,
        mount: Option<crate::app::part_pose::MountRequest>,
        confirm: impl FnOnce(&str) -> A,
    ) -> bool {
        let Some(path) = self.last_path.clone().or_else(|| self.document.as_ref().map(|d| d.source_path.clone())) else {
            self.status = t!("state.no_model").into();
            return false;
        };
        // The stock an earlier clamping left goes with the part, turned as
        // it is (made anew round the part it would be a full block again).
        let taken = self.cam.stock.clone().filter(|s| matches!(s.shape, crate::cam::stock::StockShape::Columns { .. }));
        let old = crate::app::part_pose::model_world_pose(self);
        if !self.cam_engine.operations.is_empty() {
            match confirm(t!("state.repose_confirm")).into() {
                Answer::Yes => {}
                Answer::No => {
                    self.status = t!("state.repose_aborted").into();
                    return false;
                }
                Answer::Ask => {
                    self.question = Some(Question::Repose { change, mount });
                    return false;
                }
            }
        }
        self.status = format!("{} …", change.note);
        self.pending_reimport = Some((path, change.pose, change.note));
        // The stock goes with the old pose; it is made again the same way
        // round the part in the new one (round stock then on the rotary axis).
        self.pending_restock = self
            .cam
            .stock
            .as_ref()
            .map(|_| self.stock_origin.clone().unwrap_or_else(|| StockOrigin::Dialog(self.stock_spec.clone())));
        self.pending_plate = self.cam.plate();
        if let (Some(stock), Some(old)) = (taken, old) {
            self.pending_restock = None;
            self.pending_turned_stock = Some((stock, old));
        }
        if mount.is_some() {
            self.pending_mount = mount;
        }
        true
    }

    /// How much longer or wider than its part a raw block is at most [mm];
    /// 0 with one stock for all.
    pub fn block_over_part(&self) -> f64 {
        let blocks = self.cam.stock.as_ref().and_then(|s| s.blocks()).unwrap_or_default();
        let over = |b: &crate::cam::stock::StockBlock| {
            let ids: Vec<_> = self.scene.objects.iter().filter(|o| o.cad_body_id.is_some_and(|x| b.bodies.contains(&x))).map(|o| o.id).collect();
            let d = b.stock.size() - crate::cam::CamSession::union_cad_aabb(&self.scene, &ids)?.size();
            Some(d.x.max(d.y))
        };
        blocks.iter().filter_map(over).fold(0.0, f64::max)
    }

    /// Make the stock of `origin` again round the part as it lies now.
    /// Returns the status addition.
    pub(crate) fn restock(&mut self, origin: StockOrigin) -> String {
        let Some(bb) = crate::app::commands::stock_aabb_from_model(self) else {
            return t!("state.restock_failed", err = t!("commands.no_model_aabb"));
        };
        let made = match &origin {
            StockOrigin::Dialog(spec) => {
                self.cam_engine.zero_per_block = spec.per_part && spec.own_zero;
                self.cam.set_stock_from_spec(&mut self.scene, bb, spec).map(|_| ())
            }
            // The selection belonged to the old model: the whole part instead.
            StockOrigin::Model { margin } | StockOrigin::Selection { margin } => {
                self.cam.set_stock_from_aabb(&mut self.scene, bb, *margin).map(|_| ()).map_err(|e| e.to_string())
            }
        };
        match made {
            Ok(()) => {
                self.meshes_dirty = true;
                let msg = match origin {
                    StockOrigin::Selection { .. } => t!("state.restocked_from_model"),
                    _ => t!("state.restocked"),
                };
                self.stock_origin = Some(match origin {
                    StockOrigin::Selection { margin } => StockOrigin::Model { margin },
                    o => o,
                });
                msg.into()
            }
            Err(e) => t!("state.restock_failed", err = e),
        }
    }

    /// After a STEP import (recognition done, in file coordinates): the
    /// part's XY centre onto the middle of the table and its underside onto
    /// the table top (many files have their zero on the part's top: it stood
    /// in the table until a stock was made) — part, features and work offsets
    /// move together. Returns the status line
    /// (`None`: switched off, nothing to move, or already in the middle).
    pub fn place_model_on_table(&mut self) -> Option<String> {
        if !self.place_on_table_on_import {
            return None;
        }
        let model = self.model_object_ids();
        let bb = crate::cam::CamSession::union_cad_aabb(&self.scene, &model)?;
        let table = self.cam.table_aabb();
        let (c, t) = ((bb.min + bb.max) * 0.5, self.cam.placement_centre());
        let (dx, dy) = (t.x - c.x, t.y - c.y);
        // A stock is laid onto the table itself and takes the part along; the
        // rotary axis carries its part; the plasma cutter has no table.
        let dz = if self.cam.stock.is_some() || self.cam.is_plasma() || self.cam.held_on_axis(&self.cam_engine) {
            0.0
        } else {
            self.cam.stock_floor_z() - bb.min.z
        };
        if dx.abs() < 1e-6 && dy.abs() < 1e-6 && dz.abs() < 1e-6 {
            return None;
        }
        self.move_model(glam::dvec3(dx, dy, dz));
        let (sx, sy) = (bb.max.x - bb.min.x, bb.max.y - bb.min.y);
        let (tx, ty) = (table.max.x - table.min.x, table.max.y - table.min.y);
        // The plasma cutter has no table: the part goes onto the machine zero.
        if self.cam.is_plasma() {
            return Some(t!("state.placed_zero", dx = format!("{dx:+.1}"), dy = format!("{dy:+.1}")));
        }
        let mut msg = t!("state.placed_center", dx = format!("{dx:+.1}"), dy = format!("{dy:+.1}"), dz = format!("{dz:+.1}"));
        if sx > tx + 1e-6 || sy > ty + 1e-6 {
            msg.push_str(&t!(
                "state.larger_than_table",
                sx = format!("{sx:.0}"),
                sy = format!("{sy:.0}"),
                tx = format!("{tx:.0}"),
                ty = format!("{ty:.0}")
            ));
        }
        Some(msg)
    }

    /// The model objects of the scene (CAD bodies, not stock / machine).
    pub fn model_object_ids(&self) -> Vec<crate::scene::object_id::CadObjectId> {
        model_object_ids(&self.scene)
    }

    /// Move the whole model on the table in XY: its top-level objects (each
    /// once), features, work offsets, WCS origin and stock.
    pub fn move_model_xy(&mut self, dx: f64, dy: f64) {
        let roots = model_root_ids(&self.scene);
        translate_workpiece_xy(&mut self.scene, &mut self.cam_engine, &roots, dx, dy);
        self.cam.translate_wcs_origin_xy(dx, dy);
        self.cam.translate_stock_xy(&mut self.scene, dx, dy);
        self.meshes_dirty = true;
    }

    /// Move the model (part, features, work offsets, stock) by `delta`; the
    /// Z part counts in `workpiece_z` (a project puts it back there).
    pub fn move_model(&mut self, delta: glam::DVec3) {
        self.move_model_xy(delta.x, delta.y);
        if delta.z.abs() < 1e-15 {
            return;
        }
        self.cam.translate_workpiece_z(&mut self.cam_engine, &mut self.scene, delta.z);
        self.meshes_dirty = true;
    }

    /// Drop previous document/scene so GPU + CAD memory can be reclaimed.
    /// Clears model-derived CAM (stock, bahnen, plan/features); keeps tool library.
    pub fn replace_model(&mut self, mut document: CadDocument, mut scene: Scene) {
        crate::cad::relief::attach(&mut document, &mut scene, glam::DMat4::IDENTITY);
        self.document = None;
        self.scene = Scene::new();
        self.removed_jaws = false;
        self.removed_stock = None;
        // Another part: a confirmed clamping no longer holds.
        self.cam.clamping.clear();
        self.document = Some(document);
        self.scene = scene;
        let _ = self.cam.reset_for_new_document(&mut self.scene);
        // The comparison colours measure against the B-Rep, finely meshed.
        self.cam.part_compare.set_bodies(self.document.as_ref());
        self.cam.surface = Default::default();
        self.stock_origin = None;
        self.cam_engine.clear();
        self.history.clear();
        if let Some(doc) = &self.document {
            self.cam_engine.take_reliefs(doc);
        }
        self.cam_engine.workpiece_xy = glam::DVec2::ZERO;
        self.cam_engine.workpiece_z = 0.0;
        // Copies belong to the part they were made for.
        self.cam.tool_library.machine.plasma.copies = 1;
        self.cam.tool_library.machine.laser.copies = 1;
        self.viewport.fitted_once = false;
        self.meshes_dirty = true;
        self.error = None;
        self.show_error_modal = false;
        self.error_title = None;
        self.mount_offer = None;
    }

    /// „Modell löschen“: the model leaves the program everywhere — scene,
    /// features, setups, operations, toolpaths, stock, clamping. Machine,
    /// tools and settings stay.
    /// Gravurvorlage (accepted 2026-12-19): `t` laid `width` wide with its
    /// middle on the middle of the part's top (a stock allowance above would
    /// be faced away with it; within the stock), `depth` deep, as an
    /// engraving feature of the model's first body; marked, so a strategy
    /// tile (Gravieren / V-Carving) plans it.
    #[cfg(test)]
    pub fn add_engrave_template(
        &mut self,
        name: &str,
        t: &crate::cam::engrave_template::Template,
        width: f64,
        depth: f64,
    ) -> Result<crate::scene::object_id::FeatureId, String> {
        let c = crate::app::commands::stock_aabb_from_model(self).ok_or("no part")?.center();
        let at = crate::cam::engrave_template::Placement { width, center: glam::DVec2::new(c.x, c.y), angle_deg: 0.0, mirror: false, stretch: 1.0 };
        self.engrave_drawing(name, t, &at, depth, false, None)
    }

    /// The drawing `t` as an engraving, laid as `at` says, or wound round
    /// `mantle` (then `at` is where it lies on it unrolled).
    #[cfg(test)]
    pub fn engrave_drawing(
        &mut self,
        name: &str,
        t: &crate::cam::engrave_template::Template,
        at: &crate::cam::engrave_template::Placement,
        depth: f64,
        follow_lines: bool,
        mantle: Option<&crate::cam::engrave_template::Mantle>,
    ) -> Result<crate::scene::object_id::FeatureId, String> {
        self.undoable(t!("undo.what.template"), |s| s.add_engrave_template_now(name, t, at, depth, follow_lines, mantle, None))
    }

    /// The feature `id` of the drawing `t` laid on as in
    /// [`Self::engrave_drawing`].
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn template_feature(
        &self,
        id: crate::scene::object_id::FeatureId,
        key: &str,
        name: &str,
        t: &crate::cam::engrave_template::Template,
        at: &crate::cam::engrave_template::Placement,
        depth: f64,
        follow_lines: bool,
        mantle: Option<&crate::cam::engrave_template::Mantle>,
        text: Option<crate::cam::lettering::TextSetup>,
    ) -> Result<crate::cam::feature::CamFeature, String> {
        use crate::cam::engrave_template as et;
        let bb = self.cam.stock.as_ref().map(|s| s.aabb).ok_or_else(|| t!("template.no_stock").to_string())?;
        let other = self.scene.unmachined_bodies();
        let body = self
            .document
            .as_ref()
            .and_then(|d| d.bodies.iter().find(|b| !other.contains(&b.id)))
            .map(|b| b.id)
            .ok_or_else(|| t!("roles.why_no_part").to_string())?;
        let width = at.width;
        if width <= 1e-6 || depth <= 1e-6 {
            return Err(t!("template.bad_size").into());
        }
        let part = crate::app::commands::stock_aabb_from_model(self).unwrap_or(bb);
        let top = part.max.z.min(bb.max.z);
        let rings = t.placed_at(at);
        let label = t!("template.feature_name", name = name, w = format!("{width:.1}"), depth = et::depth_text(depth));
        let mut f = match mantle {
            Some(m) => et::wound(id, body, &label, key, &rings, m, depth)?,
            None => et::feature(id, body, &label, key, &rings, top, depth)?,
        };
        f.follow_lines = follow_lines;
        f.drawn = Some(et::Drawn::new(name, text, t, at));
        Ok(f)
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn add_engrave_template_now(
        &mut self,
        name: &str,
        t: &crate::cam::engrave_template::Template,
        at: &crate::cam::engrave_template::Placement,
        depth: f64,
        follow_lines: bool,
        mantle: Option<&crate::cam::engrave_template::Mantle>,
        text: Option<crate::cam::lettering::TextSetup>,
    ) -> Result<crate::scene::object_id::FeatureId, String> {
        use crate::cam::engrave_template as et;
        let n = self.cam_engine.features.iter().filter(|f| et::is_template(f)).count() + 1;
        let mut k = n;
        while self.cam_engine.features.iter().any(|f| f.stable_key == format!("{}{k}", et::KEY_PREFIX)) {
            k += 1;
        }
        let key = format!("{}{k}", et::KEY_PREFIX);
        // (The key is new: the feature gets the id drawn for it.)
        let made = self.template_feature(crate::scene::object_id::FeatureId(0), &key, name, t, at, depth, follow_lines, mantle, text)?;
        let id = self.cam_engine.add_chain_feature(&key, |id| Ok(crate::cam::feature::CamFeature { id, ..made }))?;
        self.cam_engine.select_feature_only(id);
        self.status = if follow_lines { t!("template.added_lines", name = name) } else { t!("template.added", name = name) };
        if mantle.is_some() && self.cam.rotary_mount.is_none() {
            self.status = t!("template.added_wound", name = name);
        }
        Ok(id)
    }

    pub fn remove_model(&mut self) {
        self.confirm_remove_model = false;
        self.confirm_delete_clamping = None;
        self.clamping_delete = false;
        self.tool_question = None;
        self.question = None;
        self.template_dialog = None;
        self.drawing_job = None;
        self.op_dialog = None;
        self.document = None;
        self.scene = Scene::new();
        self.removed_stock = None;
        self.removed_jaws = false;
        self.cam.clamping.clear();
        let _ = self.cam.reset_for_new_document(&mut self.scene);
        self.cam.part_compare.set_bodies(None);
        self.cam.surface = Default::default();
        self.stock_origin = None;
        self.cam_engine.clear();
        self.history.clear();
        self.cam_engine.workpiece_xy = glam::DVec2::ZERO;
        self.cam_engine.workpiece_z = 0.0;
        self.cam.tool_library.machine.plasma.copies = 1;
        self.cam.tool_library.machine.laser.copies = 1;
        self.last_path = None;
        self.pending_reimport = None;
        self.mount_offer = None;
        self.viewport.fitted_once = false;
        self.meshes_dirty = true;
        self.status = t!("state.model_removed").into();
    }

    /// A planning notice in the modal (titled, without the import wording).
    pub fn show_notice(&mut self, title: impl Into<String>, msg: impl Into<String>) {
        self.error = Some(msg.into());
        self.error_title = Some(title.into());
        self.notice_refused.clear();
        self.show_error_modal = true;
    }

    /// Nothing was planned for `strategy`: the reasons of the last plan in
    /// the modal; `why` when it gave none.
    pub fn show_refused(&mut self, strategy: &str, why: &str) {
        self.show_notice(t!("commands.strategy_refused_title", strategy = strategy), why);
        self.notice_refused = std::mem::take(&mut self.cam_engine.last_refusals);
        if self.notice_refused.is_empty() {
            self.notice_refused.push(crate::cam::refusal::Refusal::new("", why));
        }
    }
}

/// The model objects of a scene (CAD bodies, not stock / machine).
pub fn model_object_ids(scene: &Scene) -> Vec<crate::scene::object_id::CadObjectId> {
    scene.model_object_ids()
}

/// The top-level objects of the model (each once): the whole workpiece. A
/// drag on any of its parts moves these (accepted 2026-12-04) — the
/// assembly is one workpiece in one clamping, one stored offset.
pub fn model_root_ids(scene: &Scene) -> Vec<crate::scene::object_id::CadObjectId> {
    scene.model_root_ids()
}

/// Move the workpiece on the table in XY: the objects (with their
/// subtrees), the features of their bodies and the work offsets — the drag
/// on the table and the placement after an import. The WCS origin and the
/// stock follow in the caller (they belong to the session).
pub fn translate_workpiece_xy(
    scene: &mut Scene,
    cam_engine: &mut crate::cam::engine::CamEngine,
    ids: &[crate::scene::object_id::CadObjectId],
    dx: f64,
    dy: f64,
) {
    let mut body_ids = Vec::new();
    for &id in ids {
        for oid in scene.subtree_ids(id) {
            if let Some(b) = scene.get(oid).and_then(|o| o.cad_body_id) {
                body_ids.push(b);
            }
        }
        let Some(obj) = scene.get(id) else { continue };
        let t = obj.transform;
        let p = t.translation();
        let t = crate::scene::transform::Transform3::from_trs(glam::DVec3::new(p.x + dx, p.y + dy, p.z), t.rotation(), t.scale());
        let _ = scene.set_transform(id, t);
    }
    cam_engine.translate_features_xy(&body_ids, dx, dy);
    cam_engine.translate_wcs_xy(dx, dy);
    cam_engine.workpiece_xy += glam::DVec2::new(dx, dy);
}


/// A DXF drawing waiting for its plate thickness.
#[derive(Debug, Clone)]
pub struct DxfImport {
    pub path: std::path::PathBuf,
    pub drawing: crate::cad::dxf::DxfDrawing,
    /// Where the plate STEP goes ([`crate::cad::dxf::plate_dir`]).
    pub target_dir: std::path::PathBuf,
    /// Under the plasma: the cut chart line chosen for the plate (`None`:
    /// the active one).
    pub line: Option<usize>,
}

/// The question after importing a shaft: clamp it on the rotary axis?
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MountOffer {
    /// Clamp length it would go in with [mm].
    pub clamp_len: f64,
    /// The Auto-Plan after the import waits for the answer.
    pub auto_plan: bool,
}

/// How a stock was made: by the Rohteil dialog (its values then), around the
/// whole model, or around the selection — each with its allowance [mm].
#[derive(Debug, Clone, PartialEq)]
pub enum StockOrigin {
    Dialog(crate::cam::stock_spec::StockSpec),
    Model { margin: f64 },
    Selection { margin: f64 },
}

//! GUI 2.0 / G1 — command layer: every user action is a registered command.
//!
//! Ribbon, app-bar menus, keyboard shortcuts and (later) the command search all
//! dispatch through [`run`]. A command has a stable id, German labels, an icon, an
//! availability check that returns the **reason** when it is not available, and a
//! run function. Commands never bypass CAM checks: they call the same session /
//! engine APIs the ribbon called before (Phase 14.28 collision authority,
//! RestVolume3D release and export permits stay where they are).
//!
//! File dialogs go through [`FileDialogs`] so every command also runs headless
//! (tests use a dialog stub; the app uses the native rfd dialogs).

use crate::app::state::AppState;
use crate::cad::tessellation::TessellationQuality;
use crate::geometry::bounding_box::Aabb;
use crate::ui::chrome::IconKind;
use crate::viewport::navigation::{DisplayMode, StandardView};
use glam::DVec3;
use std::path::PathBuf;

/// File dialogs a command may open. The app uses [`NativeDialogs`].
pub trait FileDialogs {
    fn pick_step(&mut self) -> Option<PathBuf>;
    fn pick_toolpath(&mut self) -> Option<PathBuf>;
    fn save_toolpath(&mut self) -> Option<PathBuf>;
    fn save_collision_report(&mut self) -> Option<PathBuf>;
    fn pick_project(&mut self) -> Option<PathBuf>;
    fn save_project(&mut self) -> Option<PathBuf>;
    /// Yes / no question (tests and scripted runs: yes).
    fn confirm(&mut self, _question: &str) -> bool {
        true
    }
}

/// Native rfd dialogs (unchanged from the pre-G1 ribbon).
pub struct NativeDialogs;

impl FileDialogs for NativeDialogs {
    fn pick_step(&mut self) -> Option<PathBuf> {
        crate::ui::dialogs::pick_step_file()
    }
    fn confirm(&mut self, question: &str) -> bool {
        rfd::MessageDialog::new()
            .set_title("cam-develop")
            .set_description(question)
            .set_buttons(rfd::MessageButtons::YesNo)
            .show()
            == rfd::MessageDialogResult::Yes
    }
    fn pick_toolpath(&mut self) -> Option<PathBuf> {
        crate::ui::dialogs::pick_toolpath_file()
    }
    fn save_toolpath(&mut self) -> Option<PathBuf> {
        crate::ui::dialogs::save_toolpath_file()
    }
    fn save_collision_report(&mut self) -> Option<PathBuf> {
        crate::ui::dialogs::save_collision_report_file()
    }
    fn pick_project(&mut self) -> Option<PathBuf> {
        crate::ui::dialogs::pick_cam_project_file()
    }
    fn save_project(&mut self) -> Option<PathBuf> {
        crate::ui::dialogs::save_cam_project_file()
    }
}

/// Requests a command hands back to the UI shell (things only egui can do).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum UiRequest {
    OpenStep(PathBuf),
    OpenCommandSearch,
    ShowAbout,
    ShowShortcuts,
    Quit,
}

/// Per-dispatch context.
pub struct CommandCtx<'a> {
    pub dialogs: &'a mut dyn FileDialogs,
    /// A STEP import is running (Open is not available).
    pub importing: bool,
    pub requests: Vec<UiRequest>,
}

impl<'a> CommandCtx<'a> {
    pub fn new(dialogs: &'a mut dyn FileDialogs, importing: bool) -> Self {
        Self {
            dialogs,
            importing,
            requests: Vec::new(),
        }
    }
}

/// `Ok(())` = available; `Err(reason)` = shown in the tooltip / refusal status.
pub type Availability = Result<(), &'static str>;

pub struct CommandSpec {
    /// Stable id, e.g. `"plan.auto"`.
    pub id: &'static str,
    /// Full German label (tooltip, command search).
    pub label: &'static str,
    /// Short ribbon tile label.
    pub short: &'static str,
    pub icon: IconKind,
    /// Keyboard hint shown in tooltips (handled by `ui::shortcuts`).
    pub key: Option<&'static str>,
    pub available: fn(&AppState, bool) -> Availability,
    pub run: fn(&mut AppState, &mut CommandCtx),
}

/// Result of [`run`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Dispatch {
    Ran,
    Refused(&'static str),
    Unknown,
}

pub fn find(id: &str) -> Option<&'static CommandSpec> {
    REGISTRY.iter().find(|c| c.id == id)
}

pub fn registry() -> &'static [CommandSpec] {
    REGISTRY
}

/// Availability of a command (`Err` also for unknown ids).
pub fn availability(id: &str, state: &AppState, importing: bool) -> Availability {
    match find(id) {
        Some(c) => (c.available)(state, importing),
        None => Err("unbekannter Befehl"),
    }
}

/// Run a command by id. A refused command only sets the status with its reason.
pub fn run(id: &str, state: &mut AppState, ctx: &mut CommandCtx) -> Dispatch {
    let Some(cmd) = find(id) else {
        return Dispatch::Unknown;
    };
    if let Err(why) = (cmd.available)(state, ctx.importing) {
        state.status = format!("{}: nicht verfügbar — {why}", cmd.label);
        return Dispatch::Refused(why);
    }
    (cmd.run)(state, ctx);
    Dispatch::Ran
}

// ---------------------------------------------------------------------------
// Availability predicates (identical conditions to the pre-G1 ribbon tiles)
// ---------------------------------------------------------------------------

fn always(_: &AppState, _: bool) -> Availability {
    Ok(())
}
fn not_importing(_: &AppState, importing: bool) -> Availability {
    if importing {
        Err("STEP-Import läuft")
    } else {
        Ok(())
    }
}
fn has_active_toolpath_aabb(s: &AppState, _: bool) -> Availability {
    s.cam
        .active_toolpath_aabb()
        .map(|_| ())
        .ok_or("keine aktive Werkzeugbahn")
}
fn has_stock_aabb(s: &AppState, _: bool) -> Availability {
    s.cam.stock_aabb().map(|_| ()).ok_or("kein Rohteil")
}
fn can_cycle_hits(s: &AppState, _: bool) -> Availability {
    if s.cam
        .last_path_scan
        .as_ref()
        .is_some_and(|r| !r.hits.is_empty())
    {
        Ok(())
    } else {
        Err("keine Kollisionstreffer — erst Kollision prüfen")
    }
}
fn has_stops(s: &AppState, _: bool) -> Availability {
    if s.cam
        .active_path()
        .is_some_and(|p| !p.program_stop_indices().is_empty())
    {
        Ok(())
    } else {
        Err("aktive Bahn ohne Programmhalt")
    }
}
fn has_tool_changes(s: &AppState, _: bool) -> Availability {
    if s.cam
        .active_path()
        .is_some_and(|p| !p.tool_change_indices().is_empty())
    {
        Ok(())
    } else {
        Err("aktive Bahn ohne Werkzeugwechsel")
    }
}
fn can_export(s: &AppState, _: bool) -> Availability {
    if s.cam
        .active_toolpath
        .or_else(|| s.cam.toolpaths.keys().next().copied())
        .is_some()
    {
        Ok(())
    } else {
        Err("keine Werkzeugbahn vorhanden")
    }
}
fn has_document(s: &AppState, _: bool) -> Availability {
    if s.document.is_some() {
        Ok(())
    } else {
        Err("kein STEP geladen")
    }
}
fn one_face_selected(s: &AppState, importing: bool) -> Availability {
    if importing {
        Err("Import läuft")
    } else if s.document.is_none() {
        Err("kein STEP geladen")
    } else if s.cam_engine.selected_face_ids.len() != 1 {
        Err("genau eine ebene Fläche des Werkstücks im Viewport anklicken")
    } else {
        Ok(())
    }
}
fn model_idle(s: &AppState, importing: bool) -> Availability {
    if importing {
        Err("Import läuft")
    } else {
        has_document(s, importing)
    }
}
fn feature_selected(s: &AppState, _: bool) -> Availability {
    let marked = s.cam_engine.marked_features();
    if !marked.is_empty() && marked.iter().all(|id| s.cam_engine.feature(*id).is_some()) {
        Ok(())
    } else {
        Err("Feature(s) im Browser oder Viewport markieren (Strg/Shift für mehrere)")
    }
}
fn has_features(s: &AppState, _: bool) -> Availability {
    if s.cam_engine.features.is_empty() {
        Err("keine Features — erst erkennen")
    } else {
        Ok(())
    }
}
fn has_operations(s: &AppState, _: bool) -> Availability {
    if s.cam_engine.operations.is_empty() {
        Err("keine Operationen — erst Auto-Plan")
    } else {
        Ok(())
    }
}
fn has_ops_or_features(s: &AppState, i: bool) -> Availability {
    if has_operations(s, i).is_ok() || has_features(s, i).is_ok() {
        Ok(())
    } else {
        Err("keine Features und keine Operationen")
    }
}
fn has_selection(s: &AppState, _: bool) -> Availability {
    if s.scene.selection.is_empty() {
        Err("nichts ausgewählt")
    } else {
        Ok(())
    }
}
fn has_stock(s: &AppState, _: bool) -> Availability {
    if s.cam.stock.is_some() {
        Ok(())
    } else {
        Err("kein Rohteil")
    }
}
fn has_any_path(s: &AppState, _: bool) -> Availability {
    if s.cam.active_toolpath.is_some() || !s.cam.toolpaths.is_empty() {
        Ok(())
    } else {
        Err("keine Werkzeugbahn")
    }
}
fn can_place_wcs(s: &AppState, i: bool) -> Availability {
    has_any_path(s, i)?;
    if s.cam.is_toolpath_placed_on_wcs() {
        Err("Bahn liegt bereits an WCS")
    } else {
        Ok(())
    }
}
fn is_placed_wcs(s: &AppState, _: bool) -> Availability {
    if s.cam.is_toolpath_placed_on_wcs() {
        Ok(())
    } else {
        Err("Bahn liegt nicht an WCS")
    }
}
fn has_selected_op(s: &AppState, _: bool) -> Availability {
    match s.cam_engine.selected_operation {
        Some(id) if s.cam_engine.operation(id).is_some() => Ok(()),
        _ => Err("keine Operation ausgewählt"),
    }
}
fn selected_op_has_path(s: &AppState, i: bool) -> Availability {
    has_selected_op(s, i)?;
    let id = s.cam_engine.selected_operation.unwrap();
    match s.cam_engine.operation(id).and_then(|o| o.toolpath_id) {
        Some(_) => Ok(()),
        None => Err("ausgewählte Operation hat keine Bahn"),
    }
}
fn has_toolpaths(s: &AppState, _: bool) -> Availability {
    if s.cam.toolpaths.is_empty() {
        Err("keine Werkzeugbahn")
    } else {
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Run functions
// ---------------------------------------------------------------------------

fn refresh_after_jump(state: &mut AppState) {
    if state.cam.show_remaining_mesh {
        let _ = state.cam.push_remaining_mesh(&mut state.scene);
        state.meshes_dirty = true;
    }
}

fn zoom_to(state: &mut AppState, bb: Aabb, msg: &str) {
    state.viewport.camera.fit_aabb(&bb, 1.0);
    state.viewport.camera.set_pivot(bb.center());
    state.status = msg.into();
}

fn r_open_step(state: &mut AppState, ctx: &mut CommandCtx) {
    let _ = state;
    if let Some(path) = ctx.dialogs.pick_step() {
        ctx.requests.push(UiRequest::OpenStep(path));
    }
}
fn repose(state: &mut AppState, ctx: &mut CommandCtx, change: Result<crate::app::part_pose::PoseChange, String>) {
    match change {
        Ok(c) => {
            let dialogs = &mut ctx.dialogs;
            state.request_repose(c, |q| dialogs.confirm(q));
        }
        Err(e) => state.status = e,
    }
}
fn r_part_lay_face(state: &mut AppState, ctx: &mut CommandCtx) {
    let Some(&face) = state.cam_engine.selected_face_ids.first() else { return };
    let change = crate::app::part_pose::lay_face_pose(state, face);
    repose(state, ctx, change);
}
fn r_part_mount_rotary(state: &mut AppState, ctx: &mut CommandCtx) {
    match crate::app::part_pose::mount_on_rotary_pose(state, state.mount_clamp_len, state.mount_flip) {
        Ok((change, mount)) => {
            let dialogs = &mut ctx.dialogs;
            if state.request_repose(change, |q| dialogs.confirm(q)) {
                state.pending_mount = Some(mount);
            }
        }
        // Visible: the status line alone was overlooked („nichts passiert“).
        Err(e) => {
            state.status = format!("Auf A-Achse: {e}");
            state.error = Some(format!("Auf A-Achse spannen nicht möglich: {e}"));
            state.show_error_modal = true;
        }
    }
}
fn r_part_rot_ccw(state: &mut AppState, ctx: &mut CommandCtx) {
    let change = crate::app::part_pose::rotate_z_pose(state, 1);
    repose(state, ctx, change);
}
fn r_part_rot_cw(state: &mut AppState, ctx: &mut CommandCtx) {
    let change = crate::app::part_pose::rotate_z_pose(state, -1);
    repose(state, ctx, change);
}
fn r_load_project(state: &mut AppState, ctx: &mut CommandCtx) {
    load_cam_project(state, ctx);
}
fn r_save_project(state: &mut AppState, ctx: &mut CommandCtx) {
    save_cam_project(state, ctx);
}
fn r_about(_: &mut AppState, ctx: &mut CommandCtx) {
    ctx.requests.push(UiRequest::ShowAbout);
}
fn r_shortcuts(_: &mut AppState, ctx: &mut CommandCtx) {
    ctx.requests.push(UiRequest::ShowShortcuts);
}
fn r_quit(_: &mut AppState, ctx: &mut CommandCtx) {
    ctx.requests.push(UiRequest::Quit);
}

fn r_view_iso(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.apply_standard_view(StandardView::Isometric);
}
fn r_view_front(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.apply_standard_view(StandardView::Front);
}
fn r_view_top(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.apply_standard_view(StandardView::Top);
}
fn r_view_right(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.apply_standard_view(StandardView::Right);
}
fn r_view_back(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.apply_standard_view(StandardView::Back);
}
fn r_view_left(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.apply_standard_view(StandardView::Left);
}
fn r_view_bottom(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.apply_standard_view(StandardView::Bottom);
}
fn r_view_reset(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.camera.reset();
    s.viewport.fitted_once = false;
}
fn r_zoom_model(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.fit_scene(&s.scene, 1.0);
}
fn r_zoom_selection(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(bb) = crate::cam::CamSession::selection_world_aabb(&s.scene) {
        zoom_to(s, bb, "Zoom auf Auswahl");
    }
}
fn r_zoom_toolpath(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(bb) = s.cam.active_toolpath_aabb() {
        zoom_to(s, bb, "Zoom auf Werkzeugbahn");
    }
}
fn r_zoom_stock(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(bb) = s.cam.stock_aabb() {
        zoom_to(s, bb, "Zoom auf Rohteil");
    }
}
fn r_zoom_wcs(s: &mut AppState, _: &mut CommandCtx) {
    let extent = s
        .cam
        .stock_aabb()
        .map(|bb| bb.size().length() * 0.08)
        .or_else(|| {
            s.cam
                .active_toolpath_aabb()
                .map(|bb| bb.size().length() * 0.08)
        })
        .unwrap_or(25.0)
        .clamp(5.0, 100.0);
    let bb = s.cam.wcs_focus_aabb(extent);
    s.viewport.camera.fit_aabb(&bb, 1.0);
    s.viewport.camera.set_pivot(s.cam.wcs_origin);
    s.status = "Zoom auf WCS".into();
}
fn r_show_grid(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.show_grid = !s.viewport.show_grid;
}
fn r_show_axes(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.show_axes = !s.viewport.show_axes;
}
fn r_show_bbox(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.show_bounding_boxes = !s.viewport.show_bounding_boxes;
}
fn r_show_feature_outlines(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.show_feature_outlines = !s.viewport.show_feature_outlines;
    s.status = if s.viewport.show_feature_outlines {
        "Feature Box eingeblendet".into()
    } else {
        "Feature Box ausgeblendet".into()
    };
}
fn r_show_toolpaths(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.show_toolpaths = !s.viewport.show_toolpaths;
}
fn r_display_shaded(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.display_mode = DisplayMode::Shaded;
}
fn r_display_edges(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.display_mode = DisplayMode::ShadedWithEdges;
}
fn r_display_wire(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.display_mode = DisplayMode::Wireframe;
}
fn r_display_hlr(s: &mut AppState, _: &mut CommandCtx) {
    s.viewport.display_mode = DisplayMode::HiddenLineRemoval;
}
fn r_tess_coarse(s: &mut AppState, _: &mut CommandCtx) {
    s.set_tessellation_quality(TessellationQuality::Coarse);
}
fn r_tess_medium(s: &mut AppState, _: &mut CommandCtx) {
    s.set_tessellation_quality(TessellationQuality::Medium);
}
fn r_tess_fine(s: &mut AppState, _: &mut CommandCtx) {
    s.set_tessellation_quality(TessellationQuality::Fine);
}

fn r_path_load(s: &mut AppState, ctx: &mut CommandCtx) {
    import_toolpath(s, ctx, false);
}
fn r_path_load_wcs(s: &mut AppState, ctx: &mut CommandCtx) {
    import_toolpath(s, ctx, true);
}
fn r_path_clear(s: &mut AppState, _: &mut CommandCtx) {
    s.cam.clear_toolpaths(&mut s.scene);
    s.status = "Werkzeugbahnen entfernt".into();
}
fn r_check_collision(s: &mut AppState, _: &mut CommandCtx) {
    match s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, true) {
        Ok(report) => {
            s.status = report.summary();
            if !report.hits.is_empty() {
                s.meshes_dirty = true;
            }
        }
        Err(err) => s.status = format!("Bahnprüfung: {err}"),
    }
}
fn r_check_next_hit(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(msg) = s.cam.focus_next_scan_hit() {
        s.status = msg;
    }
}
fn r_report_collision(s: &mut AppState, ctx: &mut CommandCtx) {
    export_collision_report(s, ctx);
}
fn r_rest_open(s: &mut AppState, _: &mut CommandCtx) {
    s.rest_window.open = true;
    s.status = "Restbearbeitung: Panel geöffnet (keine CAM-Neuberechnung)".into();
}
fn r_export_world(s: &mut AppState, ctx: &mut CommandCtx) {
    export_toolpath(s, ctx, false);
}
fn r_export_wcs(s: &mut AppState, ctx: &mut CommandCtx) {
    export_toolpath(s, ctx, true);
}
fn r_export_program(s: &mut AppState, ctx: &mut CommandCtx) {
    export_program(s, ctx, false);
}
fn r_export_program_setup(s: &mut AppState, ctx: &mut CommandCtx) {
    export_program(s, ctx, true);
}

// Playback / transport (ribbon + keyboard; `refresh_after_jump` as before).
fn r_sim_play_pause(s: &mut AppState, _: &mut CommandCtx) {
    if s.cam.playback.playing {
        s.cam.playback.playing = false;
        // Catch up remaining-stock mesh after play (skipped while playing).
        s.cam.rebuild_heightfield(false);
        refresh_after_jump(s);
        s.status = "Pause".into();
    } else {
        s.cam.playback.play();
        s.status = "Play".into();
    }
}
fn r_sim_start(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(msg) = s.cam.jump_to_start() {
        s.status = msg;
        refresh_after_jump(s);
    }
}
fn r_sim_end(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(msg) = s.cam.jump_to_end() {
        s.status = msg;
        refresh_after_jump(s);
    }
}
fn r_sim_step_fwd(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(msg) = s.cam.step_segment_forward() {
        s.status = msg;
        refresh_after_jump(s);
    }
}
fn r_sim_step_back(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(msg) = s.cam.step_segment_back() {
        s.status = msg;
        refresh_after_jump(s);
    }
}
fn r_sim_next_stop(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(msg) = s.cam.focus_next_program_stop() {
        s.status = msg;
        refresh_after_jump(s);
        s.meshes_dirty = true;
    }
}
fn r_sim_prev_stop(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(msg) = s.cam.focus_prev_program_stop() {
        s.status = msg;
        refresh_after_jump(s);
        s.meshes_dirty = true;
    }
}
fn r_sim_next_tool(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(msg) = s.cam.focus_next_tool_change() {
        s.status = msg;
        refresh_after_jump(s);
        s.meshes_dirty = true;
    }
}
fn r_sim_prev_tool(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(msg) = s.cam.focus_prev_tool_change() {
        s.status = msg;
        refresh_after_jump(s);
        s.meshes_dirty = true;
    }
}

fn r_feature_recognize(s: &mut AppState, _: &mut CommandCtx) {
    // M52: a present plan is only discarded after confirmation (dialog).
    if s.has_plan() {
        s.confirm_rerecognize = true;
        s.status = "Features neu erkennen verwirft den vorhandenen Plan — bitte bestätigen".into();
    } else {
        s.rerecognize_features(false);
    }
}
fn r_plan_dialog(s: &mut AppState, _: &mut CommandCtx) {
    run_auto_plan(s);
}
fn op_ids(s: &AppState) -> Vec<crate::scene::object_id::OperationId> {
    s.cam_engine.operations.iter().map(|o| o.id).collect()
}

/// New operations get their cutting values by formula (adaptive: HEM ae,
/// fz, ap; other milling kinds: ap from the spindle power × stiffness);
/// operations that existed before keep theirs.
fn apply_formula_cuts_to_new(s: &mut AppState, before: &[crate::scene::object_id::OperationId]) {
    let machine = s.cam.tool_library.machine.clone();
    let material = s.cam.library_material;
    for op in s.cam_engine.operations.iter_mut().filter(|o| !before.contains(&o.id)) {
        if let Some(tool) = op.tool_id.and_then(|t| s.cam.tools.get(&t)) {
            crate::cam::cutting_data::apply_formula_cut(op, tool, &machine, material);
        }
    }
}

fn r_plan_auto(s: &mut AppState, _: &mut CommandCtx) {
    run_auto_plan(s);
}
/// Auto-Plan (also from the dialog, with the finishing allowance set). In
/// the app it runs on a worker thread with a progress card
/// (`app::plan_progress`); headless at once.
pub(crate) fn run_auto_plan(s: &mut AppState) {
    if s.async_plan {
        s.plan_requested = true;
        return;
    }
    if let Some(prep) = auto_plan_prepare(s) {
        let done = prep.job.run(None);
        auto_plan_finish(s, prep.before, &prep.tools, done);
    }
}

/// An auto plan made ready on the main thread: the job for the worker, the
/// operations before, the tools, and the B-Rep files the job reads (kept
/// alive until it is done).
pub(crate) struct AutoPlanPrep {
    pub job: crate::cam::engine::AutoPlanJob,
    pub before: Vec<crate::scene::object_id::OperationId>,
    pub tools: Vec<crate::cam::tool::CuttingToolSpec>,
    pub breps: crate::cam::session::BodyBreps,
}

/// Tool table and B-Rep for the planner; `None` with the reason in the status.
pub(crate) fn auto_plan_prepare(s: &mut AppState) -> Option<AutoPlanPrep> {
    // Auto-Plan selects from the persistent tool table (library).
    if let Err(e) = s.cam.sync_tools_from_library(&mut s.scene) {
        s.status = format!("Werkzeugtabelle: {e}");
        return None;
    }
    s.meshes_dirty = true;
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    if tools.is_empty() {
        s.status = "Keine Werkzeuge in der Tabelle — Vorbereiten → Tabelle…".into();
        return None;
    }
    let before = op_ids(s);
    let breps = crate::cam::session::body_breps(s.document.as_ref(), &s.scene);
    let job = s.cam_engine.auto_plan_job(
        &tools,
        s.cam.wcs_origin,
        s.cam.stock.as_ref(),
        (!breps.map.is_empty()).then_some(&breps.map),
    );
    Some(AutoPlanPrep { job, before, tools, breps })
}

/// Take the plan: cutting values of the new operations, feasibility, status.
pub(crate) fn auto_plan_finish(
    s: &mut AppState,
    before: Vec<crate::scene::object_id::OperationId>,
    tools: &[crate::cam::tool::CuttingToolSpec],
    done: crate::cam::engine::AutoPlanDone,
) {
    let msg = s.cam_engine.apply_auto_plan(done);
    apply_formula_cuts_to_new(s, &before);
    let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
    s.cam_engine.validate_all(tools, s.cam.stock.as_ref(), body_bb.as_ref());
    // Auto-Plan only creates ops; Bahnen emits visible paths.
    let n_ops = s.cam_engine.operations.len();
    let n_paths = s.cam.toolpaths.len();
    s.status = if n_ops == 0 {
        format!("{msg} · keine Operation — Geometrie/Maschine prüfen")
    } else if n_paths == 0 {
        format!("{msg} · Planen → Bahnen für sichtbare Werkzeugwege")
    } else {
        msg
    };
}
fn r_plan_validate(s: &mut AppState, _: &mut CommandCtx) {
    let _ = s.cam.sync_tools_from_library(&mut s.scene);
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
    s.cam_engine
        .validate_all(&tools, s.cam.stock.as_ref(), body_bb.as_ref());
    let count = |f: fn(&crate::cam::FeasibilityStatus) -> bool| {
        s.cam_engine
            .operations
            .iter()
            .filter(|o| f(&o.feasibility))
            .count()
    };
    let ok = count(|f| matches!(f, crate::cam::FeasibilityStatus::Feasible));
    let lim = count(|f| matches!(f, crate::cam::FeasibilityStatus::Limited));
    let bad = count(|f| matches!(f, crate::cam::FeasibilityStatus::Infeasible));
    s.status = format!("Machbarkeit: {ok} ok · {lim} eingeschränkt · {bad} unmöglich");
}
fn r_setup_add(s: &mut AppState, _: &mut CommandCtx) {
    let axis = s
        .cam_engine
        .selected_feature
        .and_then(|id| s.cam_engine.feature(id))
        .map(|f| f.orientation)
        .unwrap_or(DVec3::Z);
    let frame = crate::cam::WcsFrame::from_origin_z(s.cam.wcs_origin, axis);
    let id = s
        .cam_engine
        .add_setup(format!("Setup {}", s.cam_engine.setups.len() + 1), frame);
    s.cam_engine.activate_setup_wcs(id);
    s.cam.wcs_origin = frame.origin;
    s.status = format!("Setup angelegt ({})", id.0);
}
fn r_plan_toolpaths(s: &mut AppState, _: &mut CommandCtx) {
    // In the app: on a worker thread with a progress card (`app::plan_progress`).
    if s.async_plan {
        s.paths_requested = true;
        return;
    }
    match s
        .cam
        .generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref())
    {
        Ok(msg) => {
            s.status = msg;
            s.meshes_dirty = true;
        }
        Err(err) => s.status = format!("Bahnen: {err}"),
    }
}
fn r_op_add(s: &mut AppState, _: &mut CommandCtx) {
    let Some(fid) = s.cam_engine.selected_feature else {
        s.status = "Feature auswählen".into();
        return;
    };
    let kind = s
        .cam_engine
        .feature(fid)
        .map(|f| match f.kind {
            crate::cam::FeatureKind::Hole => crate::cam::OperationKind::Drilling,
            crate::cam::FeatureKind::Pocket => crate::cam::OperationKind::PocketMilling,
            crate::cam::FeatureKind::Slot => crate::cam::OperationKind::SlotMilling,
            crate::cam::FeatureKind::PlanarFace => crate::cam::OperationKind::FaceMilling,
            _ => crate::cam::OperationKind::ContourMilling,
        })
        .unwrap_or(crate::cam::OperationKind::ContourMilling);
    let tool = s.cam.active_tool;
    let setup = s.cam_engine.selected_setup;
    let oid = s.cam_engine.add_operation(fid, kind, tool, setup);
    s.status = format!("Operation angelegt ({})", oid.0);
}
/// M55 — strategy tiles: auto plan for the marked features with this main
/// strategy (rough / finish / clearing added by the planner). Operations of
/// the marked features are replaced, the rest of the plan stays.
pub(crate) fn add_strategy_op(s: &mut AppState, kind: crate::cam::OperationKind) {
    let marked = s.cam_engine.marked_features();
    if marked.is_empty() {
        s.status = "Feature auswählen".into();
        return;
    }
    if let Err(e) = s.cam.sync_tools_from_library(&mut s.scene) {
        s.status = format!("Werkzeugtabelle: {e}");
        return;
    }
    s.meshes_dirty = true;
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    if tools.is_empty() && kind != crate::cam::OperationKind::ThreeDFinishing {
        s.status = "Keine Werkzeuge in der Tabelle — Vorbereiten → Tabelle…".into();
        return;
    }
    let origin = s.cam.wcs_origin;
    let before = op_ids(s);
    let breps = crate::cam::session::body_breps(s.document.as_ref(), &s.scene);
    let msg = s.cam_engine.run_scoped_plan_ex(
        &tools,
        origin,
        s.cam.stock.as_ref(),
        &marked,
        kind,
        (!breps.map.is_empty()).then_some(&breps.map),
    );
    apply_formula_cuts_to_new(s, &before);
    let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
    s.cam_engine
        .validate_all(&tools, s.cam.stock.as_ref(), body_bb.as_ref());
    s.status = format!("{msg} · Planen → Bahnen für Werkzeugwege");
}
fn r_strat_face(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::FaceMilling);
}
fn r_strat_stock(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::StockClearing);
}
fn r_strat_pocket(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::PocketMilling);
}
fn r_strat_adaptive(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::AdaptiveClearing);
}
fn r_strat_contour(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::ContourMilling);
}
fn r_strat_slot(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::SlotMilling);
}
fn r_strat_drill(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::Drilling);
}
fn r_strat_3d(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::ThreeDFinishing);
}
fn r_strat_engrave(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::Engraving);
}
/// Fasen (Fall A): the marked contours / pockets become chamfer features
/// (their edge broken), a marked chamfer feature stays; then planned like
/// any strategy tile.
fn r_strat_thread(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::ThreadMilling);
}
fn r_strat_chamfer(s: &mut AppState, _: &mut CommandCtx) {
    let marked = s.cam_engine.marked_features();
    if marked.is_empty() {
        s.status = "Kontur, Tasche oder Fase auswählen".into();
        return;
    }
    let (ids, refused) = s.cam_engine.chamfer_features_for(&marked);
    if ids.is_empty() {
        s.status = format!("Fasen: {}", refused.join(" · "));
        return;
    }
    s.cam_engine.selected_features = ids.clone();
    s.cam_engine.selected_feature = ids.first().copied();
    add_strategy_op(s, crate::cam::OperationKind::Chamfering);
    if !refused.is_empty() {
        s.status = format!("{} · abgelehnt: {}", s.status, refused.join(" · "));
    }
}
fn r_op_remove(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(oid) = s.cam_engine.selected_operation {
        // M76: with its toolpath; later paths become outdated.
        s.delete_operation(oid);
    } else {
        s.status = "Operation auswählen".into();
    }
}
fn stock_status(s: &AppState, prefix: &str, fallback: &str) -> String {
    match s.cam.stock.as_ref().map(|st| st.size()) {
        Some(sz) => format!("{prefix}: {:.1}×{:.1}×{:.1}", sz.x, sz.y, sz.z),
        None => fallback.into(),
    }
}
fn r_stock_selection(s: &mut AppState, _: &mut CommandCtx) {
    match s.cam.set_stock_from_selection(&mut s.scene, 2.0) {
        Ok(_) => {
            s.meshes_dirty = true;
            s.status = stock_status(s, "Rohteil aus Auswahl", "Rohteil aus Auswahl angelegt");
        }
        Err(err) => s.status = format!("Rohteil: {err}"),
    }
}
fn r_stock_model(s: &mut AppState, _: &mut CommandCtx) {
    let Some(bb) = stock_aabb_from_model(s) else {
        s.status = "Kein Modell-AABB — STEP laden".into();
        return;
    };
    match s.cam.set_stock_from_aabb(&mut s.scene, bb, 2.0) {
        Ok(_) => {
            s.meshes_dirty = true;
            s.status = stock_status(s, "Rohteil angelegt", "Rohteil angelegt");
        }
        Err(err) => s.status = format!("Rohteil: {err}"),
    }
}
fn r_stock_dialog(s: &mut AppState, _: &mut CommandCtx) {
    let Some(bb) = stock_aabb_from_model(s) else {
        s.status = "Kein Modell-AABB — STEP laden".into();
        return;
    };
    s.stock_dialog = Some(crate::ui::stock_dialog::StockDialog::open(s, bb));
}
/// Rohteil-Dialog „Anlegen“: build and install; the error stays in the dialog.
pub(crate) fn create_stock_from_spec(s: &mut AppState) -> Result<(), String> {
    let bb = stock_aabb_from_model(s).ok_or("Kein Modell-AABB — STEP laden")?;
    let spec = s.stock_spec.clone();
    s.cam.set_stock_from_spec(&mut s.scene, bb, &spec)?;
    s.meshes_dirty = true;
    s.status = stock_status(s, "Rohteil angelegt", "Rohteil angelegt");
    Ok(())
}
fn r_stock_clear(s: &mut AppState, _: &mut CommandCtx) {
    s.cam.clear_stock(&mut s.scene);
    s.status = "Rohteil entfernt".into();
    s.meshes_dirty = true;
}
fn r_setup_window(s: &mut AppState, _: &mut CommandCtx) {
    s.show_setup_window = !s.show_setup_window;
}
fn r_tools_table(s: &mut AppState, _: &mut CommandCtx) {
    s.tool_table.open = true;
    s.tool_table.pick_for_op = false;
    let mat = s.cam.library_material;
    let lib = s.cam.tool_library.clone();
    s.tool_table.load_from_library(&lib, mat);
    s.status = "Werkzeugtabelle".into();
}
fn wcs_status(s: &mut AppState, r: Result<(), String>, what: &str) {
    match r {
        Ok(()) => {
            let o = s.cam.wcs_origin;
            s.status = format!("{what}: ({:.2}, {:.2}, {:.2})", o.x, o.y, o.z);
        }
        Err(err) => s.status = format!("WCS: {err}"),
    }
}
/// The session WCS just set also becomes the active setup's zero (the
/// export's G54) — otherwise generating paths put it back.
fn wcs_to_setup(s: &mut AppState, r: &Result<(), String>) -> Option<String> {
    if r.is_err() {
        return None;
    }
    let o = s.cam.wcs_origin;
    let had_paths = !s.cam.toolpaths.is_empty();
    let msg = s.cam.apply_wcs(&mut s.cam_engine, &mut s.scene, s.document.as_ref(), o);
    s.meshes_dirty = true;
    had_paths.then_some(msg)
}
fn r_wcs_selection(s: &mut AppState, _: &mut CommandCtx) {
    let r = s
        .cam
        .set_wcs_from_selection(&s.scene)
        .map_err(|e| e.to_string());
    let regen = wcs_to_setup(s, &r);
    wcs_status(s, r, "WCS gesetzt");
    if let Some(m) = regen {
        s.status = m;
    }
}
fn r_wcs_stock_min(s: &mut AppState, _: &mut CommandCtx) {
    let r = s.cam.set_wcs_from_stock_min().map_err(|e| e.to_string());
    let regen = wcs_to_setup(s, &r);
    wcs_status(s, r, "WCS Min");
    if let Some(m) = regen {
        s.status = m;
    }
}
fn r_wcs_stock_center(s: &mut AppState, _: &mut CommandCtx) {
    let r = s.cam.set_wcs_from_stock_center().map_err(|e| e.to_string());
    let regen = wcs_to_setup(s, &r);
    wcs_status(s, r, "WCS Zentrum");
    if let Some(m) = regen {
        s.status = m;
    }
}
fn r_wcs_reset(s: &mut AppState, _: &mut CommandCtx) {
    s.cam.reset_wcs();
    s.status = wcs_to_setup(s, &Ok(())).unwrap_or_else(|| "WCS = Welt-Null".into());
}
fn r_path_place_wcs(s: &mut AppState, _: &mut CommandCtx) {
    match s.cam.place_active_toolpath_on_wcs(&mut s.scene) {
        Ok(()) => {
            s.status = "Bahn an WCS gelegt (Offset gemerkt)".into();
            s.meshes_dirty = true;
        }
        Err(err) => s.status = format!("WCS legen: {err}"),
    }
}
fn r_path_unplace_wcs(s: &mut AppState, _: &mut CommandCtx) {
    match s.cam.unplace_active_toolpath_from_wcs(&mut s.scene) {
        Ok(()) => {
            s.status = "Bahn von WCS gelöst".into();
            s.meshes_dirty = true;
        }
        Err(err) => s.status = format!("WCS lösen: {err}"),
    }
}
fn r_machine_table(s: &mut AppState, _: &mut CommandCtx) {
    match s.cam.add_machine_table(&mut s.scene) {
        Ok(_) => {
            s.status = "Tisch (tisch.step) geladen".into();
            s.meshes_dirty = true;
        }
        Err(err) => s.status = format!("Maschinentisch: {err}"),
    }
}
/// „Futter ausrichten“ on / off (accepted 2026-12-06): table and chuck
/// are shown, the gizmo stands at the chuck face.
fn r_machine_chuck_align(s: &mut AppState, _: &mut CommandCtx) {
    s.chuck_align = !s.chuck_align;
    if s.chuck_align {
        let _ = s.cam.add_machine_table(&mut s.scene);
        s.meshes_dirty = true;
        s.status = "Futter ausrichten: Pfeil ziehen (Raster 1 mm, Shift 0,1 mm), Esc beendet".into();
    } else {
        s.status = "Futter ausrichten beendet".into();
    }
}
fn chuck_entered(s: &AppState, _: bool) -> Availability {
    match s.cam.tool_library.machine.kinematics.rotary {
        crate::cam::machine_kinematics::RotaryConfig::Configured(a) if a.chuck.is_some_and(|c| c.is_valid()) => Ok(()),
        _ => Err("kein Futter eingetragen (Setup → Achsen)"),
    }
}
fn r_machine_fixtures(s: &mut AppState, _: &mut CommandCtx) {
    match s.cam.add_fixtures(&mut s.scene) {
        Ok(()) => {
            s.status = "Spannbacken angelegt".into();
            s.meshes_dirty = true;
        }
        Err(err) => s.status = format!("Spannmittel: {err}"),
    }
}
fn r_machine_plate(s: &mut AppState, _: &mut CommandCtx) {
    let plate = match s.cam.plate() {
        Some(_) => None,
        None => Some(Default::default()),
    };
    match s.cam.set_plate(&mut s.scene, plate) {
        Ok(()) => {
            s.status = match plate {
                Some(_) => "Opferplatte eingelegt — Bahnen neu berechnen".into(),
                None => "Opferplatte entfernt — Bahnen neu berechnen".into(),
            };
            s.meshes_dirty = true;
        }
        Err(err) => s.status = err,
    }
}
fn r_machine_clear(s: &mut AppState, _: &mut CommandCtx) {
    s.cam.clear_machine(&mut s.scene);
    s.status = "Maschine/Spannmittel entfernt".into();
    s.meshes_dirty = true;
}
fn r_search(_: &mut AppState, ctx: &mut CommandCtx) {
    ctx.requests.push(UiRequest::OpenCommandSearch);
}
fn r_op_toggle(s: &mut AppState, _: &mut CommandCtx) {
    let Some(id) = s.cam_engine.selected_operation else {
        return;
    };
    if let Some(op) = s.cam_engine.operation_mut(id) {
        op.enabled = !op.enabled;
        let (name, on) = (op.name.clone(), op.enabled);
        s.status = format!(
            "Operation {name} {} — Bahnen neu berechnen, um den Plan zu aktualisieren",
            if on { "aktiviert" } else { "deaktiviert" }
        );
    }
}
fn r_op_focus(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(id) = s.cam_engine.selected_operation {
        s.select_operation_gui(id);
        if let Some(bb) = s.cam.active_toolpath_aabb() {
            s.viewport.camera.fit_aabb(&bb, 1.0);
            s.viewport.camera.set_pivot(bb.center());
        }
    }
}
fn r_op_deselect(s: &mut AppState, _: &mut CommandCtx) {
    s.cam_engine.selected_operation = None;
    s.status = "Operation abgewählt".into();
}
fn has_ops_in_order(s: &AppState, _: bool) -> Availability {
    if crate::ui::process_bar::ordered_ops(s).is_empty() {
        Err("keine Operationen")
    } else {
        Ok(())
    }
}
fn r_flow_next(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(id) = crate::ui::process_bar::neighbour_op(s, 1) {
        crate::ui::process_bar::select_op_after(s, id);
    }
}
fn r_flow_prev(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(id) = crate::ui::process_bar::neighbour_op(s, -1) {
        crate::ui::process_bar::select_op_after(s, id);
    }
}
fn r_findings_toggle(s: &mut AppState, _: &mut CommandCtx) {
    s.show_findings = !s.show_findings;
}
fn r_opt_auto_wcs(s: &mut AppState, _: &mut CommandCtx) {
    s.cam.auto_place_on_wcs = !s.cam.auto_place_on_wcs;
    s.status = if s.cam.auto_place_on_wcs {
        "Auto WCS: an".into()
    } else {
        "Auto WCS: aus".into()
    };
}

// ---------------------------------------------------------------------------
// Registry
// ---------------------------------------------------------------------------

macro_rules! cmd {
    ($id:literal, $label:literal, $short:literal, $icon:ident, $key:expr, $avail:path, $run:path) => {
        CommandSpec {
            id: $id,
            label: $label,
            short: $short,
            icon: IconKind::$icon,
            key: $key,
            available: $avail,
            run: $run,
        }
    };
}

static REGISTRY: &[CommandSpec] = &[
    // Datei / Hilfe
    cmd!(
        "file.open_step",
        "STEP öffnen…",
        "STEP",
        Open,
        None,
        not_importing,
        r_open_step
    ),
    cmd!(
        "file.load_project",
        "CAM-Projekt laden…",
        "CAM laden",
        Folder,
        None,
        always,
        r_load_project
    ),
    cmd!(
        "file.save_project",
        "CAM-Projekt speichern…",
        "CAM speichern",
        Save,
        None,
        always,
        r_save_project
    ),
    cmd!(
        "help.about",
        "Über cam-develop",
        "Über",
        About,
        None,
        always,
        r_about
    ),
    cmd!(
        "help.shortcuts",
        "CAM-Tastaturkürzel",
        "Kürzel",
        Help,
        None,
        always,
        r_shortcuts
    ),
    cmd!("app.quit", "Beenden", "Beenden", Quit, None, always, r_quit),
    cmd!(
        "app.search",
        "Befehl suchen…",
        "Suchen",
        Zoom,
        Some("S / Strg+K"),
        always,
        r_search
    ),
    // Ansicht
    cmd!(
        "view.iso",
        "Ansicht isometrisch",
        "Iso",
        Iso,
        None,
        always,
        r_view_iso
    ),
    cmd!(
        "view.front",
        "Ansicht vorne",
        "Vorne",
        View,
        None,
        always,
        r_view_front
    ),
    cmd!(
        "view.top",
        "Ansicht oben",
        "Oben",
        View,
        None,
        always,
        r_view_top
    ),
    cmd!(
        "view.right",
        "Ansicht rechts",
        "Rechts",
        View,
        None,
        always,
        r_view_right
    ),
    cmd!(
        "view.back",
        "Ansicht hinten",
        "Hinten",
        View,
        None,
        always,
        r_view_back
    ),
    cmd!(
        "view.left",
        "Ansicht links",
        "Links",
        View,
        None,
        always,
        r_view_left
    ),
    cmd!(
        "view.bottom",
        "Ansicht unten",
        "Unten",
        View,
        None,
        always,
        r_view_bottom
    ),
    cmd!(
        "view.reset",
        "Kamera zurücksetzen",
        "Reset",
        Zoom,
        None,
        always,
        r_view_reset
    ),
    cmd!(
        "zoom.model",
        "Zoom auf Modell",
        "Modell",
        Zoom,
        None,
        always,
        r_zoom_model
    ),
    cmd!(
        "zoom.selection",
        "Zoom auf Auswahl",
        "Auswahl",
        Zoom,
        None,
        always,
        r_zoom_selection
    ),
    cmd!(
        "zoom.toolpath",
        "Zoom auf Werkzeugbahn",
        "Bahn",
        Zoom,
        None,
        has_active_toolpath_aabb,
        r_zoom_toolpath
    ),
    cmd!(
        "zoom.stock",
        "Zoom auf Rohteil",
        "Rohteil",
        Zoom,
        None,
        has_stock_aabb,
        r_zoom_stock
    ),
    cmd!(
        "zoom.wcs",
        "Zoom auf WCS",
        "WCS",
        Wcs,
        None,
        always,
        r_zoom_wcs
    ),
    cmd!(
        "show.grid",
        "Raster ein/aus",
        "Raster",
        Grid,
        None,
        always,
        r_show_grid
    ),
    cmd!(
        "show.axes",
        "Achsen ein/aus",
        "Achsen",
        View,
        None,
        always,
        r_show_axes
    ),
    cmd!(
        "show.feature_outlines",
        "Feature Box",
        "Feature Box",
        Feature,
        None,
        always,
        r_show_feature_outlines
    ),
    cmd!(
        "show.bbox",
        "Begrenzungsboxen ein/aus",
        "BBox",
        Stock,
        None,
        always,
        r_show_bbox
    ),
    cmd!(
        "show.toolpaths",
        "Werkzeugbahnen ein/aus",
        "Bahnen",
        Path,
        None,
        always,
        r_show_toolpaths
    ),
    cmd!(
        "display.shaded",
        "Darstellung schattiert",
        "Shaded",
        Shaded,
        None,
        always,
        r_display_shaded
    ),
    cmd!(
        "display.edges",
        "Darstellung schattiert mit Kanten",
        "+Edges",
        Shaded,
        None,
        always,
        r_display_edges
    ),
    cmd!(
        "display.wire",
        "Darstellung Drahtmodell",
        "Wire",
        Grid,
        None,
        always,
        r_display_wire
    ),
    cmd!(
        "display.hlr",
        "Darstellung verdeckte Kanten",
        "HLR",
        View,
        None,
        always,
        r_display_hlr
    ),
    cmd!(
        "tess.coarse",
        "Tessellierung grob",
        "Grob",
        Tess,
        None,
        always,
        r_tess_coarse
    ),
    cmd!(
        "tess.medium",
        "Tessellierung mittel",
        "Mittel",
        Tess,
        None,
        always,
        r_tess_medium
    ),
    cmd!(
        "tess.fine",
        "Tessellierung fein",
        "Fein",
        Tess,
        None,
        always,
        r_tess_fine
    ),
    // Bahn / Prüfung / Simulation / Export
    cmd!(
        "path.load",
        "Werkzeugbahn laden…",
        "Laden",
        Path,
        None,
        always,
        r_path_load
    ),
    cmd!(
        "path.load_wcs",
        "Werkzeugbahn laden und an WCS legen…",
        "an WCS",
        Wcs,
        None,
        always,
        r_path_load_wcs
    ),
    cmd!(
        "path.clear",
        "Werkzeugbahnen entfernen",
        "Entfernen",
        Trash,
        None,
        always,
        r_path_clear
    ),
    cmd!(
        "check.collision",
        "Kollision der aktiven Bahn prüfen",
        "Kollision",
        Scan,
        None,
        always,
        r_check_collision
    ),
    cmd!(
        "check.next_hit",
        "Nächster Kollisionstreffer",
        "Nächster",
        Scan,
        None,
        can_cycle_hits,
        r_check_next_hit
    ),
    cmd!(
        "report.collision",
        "Kollisionsbericht exportieren…",
        "Bericht",
        Export,
        None,
        always,
        r_report_collision
    ),
    cmd!(
        "sim.play_pause",
        "Wiedergabe / Pause",
        "Play",
        Play,
        Some("Leertaste"),
        has_toolpaths,
        r_sim_play_pause
    ),
    cmd!(
        "sim.start",
        "Zum Bahnstart",
        "Start",
        Play,
        Some("Pos1"),
        has_toolpaths,
        r_sim_start
    ),
    cmd!(
        "sim.end",
        "Zum Bahnende",
        "Ende",
        Play,
        Some("Ende"),
        has_toolpaths,
        r_sim_end
    ),
    cmd!(
        "sim.step_fwd",
        "Segment vor",
        "Seg▶",
        Play,
        Some("→"),
        has_toolpaths,
        r_sim_step_fwd
    ),
    cmd!(
        "sim.step_back",
        "Segment zurück",
        "◀Seg",
        Play,
        Some("←"),
        has_toolpaths,
        r_sim_step_back
    ),
    cmd!(
        "sim.next_stop",
        "Nächster Programmhalt",
        "Halt▶",
        Play,
        Some("]"),
        has_stops,
        r_sim_next_stop
    ),
    cmd!(
        "sim.prev_stop",
        "Voriger Programmhalt",
        "◀Halt",
        Play,
        Some("["),
        has_stops,
        r_sim_prev_stop
    ),
    cmd!(
        "sim.next_tool",
        "Nächster Werkzeugwechsel",
        "T▶",
        Tool,
        Some("."),
        has_tool_changes,
        r_sim_next_tool
    ),
    cmd!(
        "sim.prev_tool",
        "Voriger Werkzeugwechsel",
        "◀T",
        Tool,
        Some(","),
        has_tool_changes,
        r_sim_prev_tool
    ),
    cmd!(
        "flow.prev_op",
        "Vorige Operation (Materialstand danach)",
        "◀Op",
        Play,
        None,
        has_ops_in_order,
        r_flow_prev
    ),
    cmd!(
        "flow.next_op",
        "Nächste Operation (Materialstand danach)",
        "Op▶",
        Play,
        None,
        has_ops_in_order,
        r_flow_next
    ),
    cmd!(
        "findings.toggle",
        "Befunde (Fenster) ein/aus",
        "Befunde",
        Scan,
        None,
        always,
        r_findings_toggle
    ),
    cmd!(
        "rest.open",
        "Restbearbeitung öffnen",
        "Restbearb.",
        Scan,
        None,
        always,
        r_rest_open
    ),
    cmd!(
        "export.world",
        "NC exportieren (Welt)…",
        "Welt",
        Export,
        None,
        can_export,
        r_export_world
    ),
    cmd!(
        "export.wcs",
        "NC exportieren (WCS)…",
        "WCS",
        Export,
        None,
        can_export,
        r_export_wcs
    ),
    cmd!(
        "export.program",
        "NC-Programm exportieren (alle Operationen)…",
        "Programm",
        Export,
        None,
        can_export,
        r_export_program
    ),
    cmd!(
        "export.program_setup",
        "NC-Programm exportieren (Aufspannung)…",
        "Aufspannung",
        Export,
        None,
        can_export,
        r_export_program_setup
    ),
    // Features / Planung
    cmd!(
        "feature.recognize",
        "Features neu erkennen",
        "Neu erkennen",
        Scan,
        None,
        has_document,
        r_feature_recognize
    ),
    cmd!(
        "plan.dialog",
        "Auto-Plan… (Schlichtaufmaß Planflächen abfragen)",
        "Auto-Plan",
        Path,
        None,
        has_document,
        r_plan_dialog
    ),
    cmd!(
        "plan.auto",
        "Automatisch planen",
        "Auto-Plan",
        Path,
        None,
        has_features,
        r_plan_auto
    ),
    cmd!(
        "plan.validate",
        "Machbarkeit prüfen",
        "Prüfen",
        Scan,
        None,
        has_ops_or_features,
        r_plan_validate
    ),
    cmd!(
        "setup.add",
        "Aufspannung anlegen",
        "Setup+",
        Wcs,
        None,
        has_features,
        r_setup_add
    ),
    cmd!(
        "plan.toolpaths",
        "Bahnen berechnen",
        "Bahnen",
        Path,
        None,
        has_operations,
        r_plan_toolpaths
    ),
    // M54 — Planen → Strategien (operation on the marked feature)
    cmd!("strat.face", "Planfräsen", "Planfräsen", StratFace, None, feature_selected, r_strat_face),
    cmd!("strat.stock", "Stock-Räumen", "Räumen", Stock, None, feature_selected, r_strat_stock),
    cmd!("strat.pocket", "Taschenfräsen", "Tasche", StratPocket, None, feature_selected, r_strat_pocket),
    cmd!("strat.adaptive", "Adaptives Räumen", "Adaptiv", StratAdaptive, None, feature_selected, r_strat_adaptive),
    cmd!("strat.contour", "Konturfräsen", "Kontur", StratContour, None, feature_selected, r_strat_contour),
    cmd!("strat.slot", "Nutfräsen", "Nut", StratSlot, None, feature_selected, r_strat_slot),
    cmd!("strat.drill", "Bohren", "Bohren", StratDrill, None, feature_selected, r_strat_drill),
    cmd!("strat.3d", "3D-Schlichten", "3D-Schlicht", Strat3D, None, feature_selected, r_strat_3d),
    cmd!("strat.chamfer", "Fasen (Kante brechen / Modellfase)", "Fasen", StratContour, None, feature_selected, r_strat_chamfer),
    cmd!("strat.thread", "Gewindefräsen (Bohrung innen / Zapfen außen)", "Gewinde", StratDrill, None, feature_selected, r_strat_thread),
    cmd!("strat.engrave", "Gravieren (Gravur-Feature: Mittellinie, Schaft-/Kegelfräser oder Stichel)", "Gravieren", StratSlot, None, feature_selected, r_strat_engrave),
    cmd!(
        "op.add",
        "Operation anlegen",
        "Op+",
        Tool,
        None,
        has_features,
        r_op_add
    ),
    cmd!(
        "op.remove",
        "Operation löschen",
        "Op−",
        Trash,
        None,
        has_operations,
        r_op_remove
    ),
    cmd!(
        "op.toggle_enabled",
        "Operation aktivieren/deaktivieren",
        "Ein/Aus",
        Tool,
        None,
        has_selected_op,
        r_op_toggle
    ),
    cmd!(
        "op.focus",
        "Bahn der Operation zeigen",
        "Zeigen",
        Zoom,
        None,
        selected_op_has_path,
        r_op_focus
    ),
    cmd!(
        "op.deselect",
        "Operation abwählen",
        "Schließen",
        Quit,
        None,
        has_selected_op,
        r_op_deselect
    ),
    // Lage des Teils
    cmd!(
        "part.lay_face",
        "Seite auf Tisch (gewählte ebene Fläche nach unten)",
        "Seite auf Tisch",
        Stock,
        None,
        one_face_selected,
        r_part_lay_face
    ),
    cmd!("part.rot_z_ccw", "Teil um Z drehen, 90° links herum", "Z +90°", Stock, None, model_idle, r_part_rot_ccw),
    cmd!(
        "part.mount_rotary",
        "Teil im Dreibackenfutter der Drehachse spannen (Achse auf die Drehachse, Einspannlänge aus Setup → Achsen)",
        "Auf A-Achse",
        Stock,
        None,
        model_idle,
        r_part_mount_rotary
    ),
    cmd!("part.rot_z_cw", "Teil um Z drehen, 90° rechts herum", "Z −90°", Stock, None, model_idle, r_part_rot_cw),
    // Rohteil / Werkzeuge / WCS / Maschine
    cmd!(
        "stock.from_selection",
        "Rohteil aus Auswahl",
        "Auswahl",
        Stock,
        None,
        has_selection,
        r_stock_selection
    ),
    cmd!(
        "stock.dialog",
        "Rohteil anlegen… (rund / rechteckig, Aufmaß oder Maße)",
        "Modell",
        Stock,
        None,
        has_document,
        r_stock_dialog
    ),
    cmd!(
        "stock.from_model",
        "Rohteil aus Modell (2 mm Aufmaß, ohne Dialog)",
        "Modell",
        Stock,
        None,
        has_document,
        r_stock_model
    ),
    cmd!(
        "stock.clear",
        "Rohteil entfernen",
        "Rohteil",
        Trash,
        None,
        always,
        r_stock_clear
    ),
    cmd!(
        "app.setup",
        "Setup (Maschine, Halter, Arbeitsraum, Anzeige)",
        "Setup",
        Machine,
        None,
        always,
        r_setup_window
    ),
    cmd!(
        "tools.table",
        "Werkzeugtabelle…",
        "Tabelle…",
        Tool,
        None,
        always,
        r_tools_table
    ),
    cmd!(
        "wcs.from_selection",
        "WCS aus Auswahl",
        "Auswahl",
        Wcs,
        None,
        has_selection,
        r_wcs_selection
    ),
    cmd!(
        "wcs.stock_min",
        "WCS auf Rohteil-Minimum",
        "Roh Min",
        Wcs,
        None,
        has_stock,
        r_wcs_stock_min
    ),
    cmd!(
        "wcs.stock_center",
        "WCS auf Rohteil-Zentrum",
        "Roh Ztr",
        Wcs,
        None,
        has_stock,
        r_wcs_stock_center
    ),
    cmd!(
        "wcs.reset",
        "WCS auf Welt-Null",
        "Null",
        Wcs,
        None,
        always,
        r_wcs_reset
    ),
    cmd!(
        "path.place_wcs",
        "Bahn an WCS legen",
        "Bahn→WCS",
        Path,
        None,
        can_place_wcs,
        r_path_place_wcs
    ),
    cmd!(
        "path.unplace_wcs",
        "Bahn von WCS lösen",
        "Lösen",
        Path,
        None,
        is_placed_wcs,
        r_path_unplace_wcs
    ),
    cmd!(
        "machine.table",
        "Maschinentisch laden",
        "Tisch",
        Machine,
        None,
        always,
        r_machine_table
    ),
    cmd!(
        "machine.fixtures",
        "Spannbacken anlegen",
        "Spann",
        Machine,
        None,
        always,
        r_machine_fixtures
    ),
    cmd!(
        "machine.chuck_align",
        "Futter der Drehachse mit dem 3-Achsen-Gizmo ausrichten (Esc beendet)",
        "Futter",
        Machine,
        None,
        chuck_entered,
        r_machine_chuck_align
    ),
    cmd!(
        "machine.plate",
        "Opferplatte einlegen / entfernen",
        "Opferplatte",
        Machine,
        None,
        always,
        r_machine_plate
    ),
    cmd!(
        "machine.clear",
        "Maschine/Spannmittel entfernen",
        "Spannmittel",
        Trash,
        None,
        always,
        r_machine_clear
    ),
    cmd!(
        "opt.auto_wcs",
        "Bahnen automatisch an WCS legen (an/aus)",
        "Auto WCS",
        Wcs,
        None,
        always,
        r_opt_auto_wcs
    ),
];

// ---------------------------------------------------------------------------
// Action bodies moved unchanged from `ui/toolbar.rs` (dialogs via `ctx`)
// ---------------------------------------------------------------------------

fn load_cam_project(state: &mut AppState, ctx: &mut CommandCtx) {
    if let Some(path) = ctx.dialogs.pick_project() {
        match crate::cam::load_cam_project(&path) {
            Ok(proj) => {
                state.begin_project_load(&path, proj, &mut *ctx.dialogs);
            }
            Err(err) => {
                state.error = Some(err.to_string());
                state.show_error_modal = true;
                state.status = format!("Laden fehlgeschlagen: {err}");
            }
        }
    }
}

fn save_cam_project(state: &mut AppState, ctx: &mut CommandCtx) {
    if let Some(out) = ctx.dialogs.save_project() {
        let proj = state.project_for_save(&out);
        match crate::cam::save_cam_project(&out, &proj) {
            Ok(()) => {
                state.status = format!("CAM-Projekt gespeichert: {}", out.display());
            }
            Err(err) => {
                state.error = Some(err.to_string());
                state.show_error_modal = true;
                state.status = format!("Speichern fehlgeschlagen: {err}");
            }
        }
    }
}

fn import_toolpath(state: &mut AppState, ctx: &mut CommandCtx, on_wcs: bool) {
    if let Some(path) = ctx.dialogs.pick_toolpath() {
        let result = if on_wcs {
            state.cam.import_toolpath_on_wcs(&path, &mut state.scene)
        } else {
            state.cam.import_toolpath(&path, &mut state.scene)
        };
        match result {
            Ok(id) => {
                if on_wcs {
                    let placed = state.cam.is_toolpath_placed_on_wcs();
                    state.status = if placed {
                        format!("Bahn an WCS gelegt: {}", path.display())
                    } else {
                        format!(
                            "Bahn geladen (WCS=Null, nicht verschoben): {}",
                            path.display()
                        )
                    };
                } else {
                    let n = state
                        .cam
                        .toolpaths
                        .get(&id)
                        .map(|t| t.point_count())
                        .unwrap_or(0);
                    let tools = state.cam.tools.len();
                    let placed = if state.cam.is_toolpath_placed_on_wcs() {
                        ", an WCS"
                    } else {
                        ""
                    };
                    state.status = format!(
                        "Bahn geladen: {} ({} Punkte, {} Werkzeug{}{})",
                        path.display(),
                        n,
                        tools,
                        if tools == 1 { "" } else { "e" },
                        placed
                    );
                }
                state.meshes_dirty = true;
                if let Some(sid) = state.cam.toolpath_objects.get(&id).copied() {
                    state.scene.set_selection(Some(sid));
                    if on_wcs {
                        if let Some(bb) = state.cam.active_toolpath_aabb() {
                            state.viewport.camera.fit_aabb(&bb, 1.0);
                            state.viewport.camera.set_pivot(bb.center());
                        }
                    } else if let Some(bb) = state.scene.get(sid).and_then(|o| o.bounding_box) {
                        state.viewport.camera.fit_aabb(&bb, 1.0);
                    }
                }
            }
            Err(err) => {
                state.error = Some(err.to_string());
                state.show_error_modal = true;
                state.status = format!("Werkzeugbahn-Fehler: {err}");
            }
        }
    }
}

fn export_collision_report(state: &mut AppState, ctx: &mut CommandCtx) {
    if state.cam.last_path_scan.is_none() {
        if let Err(err) = state.cam.scan_active_path_collisions(Some(&state.cam_engine), &state.scene, false) {
            state.status = format!("Bahnprüfung: {err}");
            return;
        }
    }
    if let Some(out) = ctx.dialogs.save_collision_report() {
        let name = state
            .cam
            .active_path()
            .map(|p| p.name.as_str())
            .unwrap_or("Werkzeugbahn");
        let report = state.cam.last_path_scan.as_ref().unwrap();
        match crate::cam::save_collision_report(&out, report, name) {
            Ok(()) => {
                state.status = format!("Kollisionsbericht gespeichert: {}", out.display());
            }
            Err(err) => {
                state.error = Some(err.to_string());
                state.show_error_modal = true;
                state.status = format!("Bericht-Export fehlgeschlagen: {err}");
            }
        }
    }
}

/// What blocks the export and where to fix it, instead of the coverage terms.
/// Falls back to the technical text when nothing specific is known.
fn export_refusal_text(
    d: &crate::cam::export_safety::ClassicalExportDiagnosis,
    tool: &crate::cam::tool::CuttingToolSpec,
    technical: &str,
) -> String {
    use crate::cam::geometry_coverage_policy::CoveragePolicyClass as P;
    use crate::cam::rest_machining::accessibility::CollisionStatus;
    let mut why: Vec<String> = Vec::new();
    if d.collision.is_rejecting() {
        why.push(format!(
            "Kollision: {}{}",
            d.collision.label_de(),
            d.obstacle_name
                .as_ref()
                .map_or(String::new(), |o| format!(" ({o})"))
        ));
    } else if matches!(d.collision, CollisionStatus::Unknown) {
        why.push(format!(
            "Kollisionsprüfung nicht möglich{}",
            d.uncertainty
                .as_ref()
                .map_or(String::new(), |u| format!(": {u}"))
        ));
    }
    let name = tool
        .pocket
        .map_or(tool.name.clone(), |n| format!("T{n} {}", tool.name));
    for e in d.verdict.entries.iter().filter(|e| {
        e.relevant
            && !matches!(e.policy_class, P::ExactBRep)
            && !(e.policy_class == P::ConservativeEnvelope && e.enclosure_proven)
    }) {
        let text = match e.geometry_class.as_str() {
            "ToolAssembly" => match &tool.mount {
                None => format!("{name}: kein Halter zugeordnet → Setup, Standard-Halter"),
                Some(_) => format!("{name}: Haltermaße nicht bestätigt → Setup, Standard-Halter"),
            },
            "Fixture" => {
                "Spannmittel nicht bestätigt → Setup, Spannen und Opferplatte (auch „Keine Spannmittel im Arbeitsbereich“)".into()
            }
            "MachineTable" => "Maschinentisch fehlt → VORBEREITEN, Tisch".into(),
            "WorkpieceBRep" => "CAD-Modell des Werkstücks fehlt → STEP laden".into(),
            _ => format!(
                "{}: {}",
                e.object_label,
                e.restriction_reason.as_deref().unwrap_or("nicht nachgewiesen")
            ),
        };
        if !why.contains(&text) {
            why.push(text);
        }
    }
    if why.is_empty() {
        return format!("Export gesperrt: {} · {technical}", d.gui_status);
    }
    let clear = if d.collision.is_rejecting() || matches!(d.collision, CollisionStatus::Unknown) {
        ""
    } else {
        " (keine Kollision gefunden)"
    };
    format!("Export gesperrt{clear}:\n• {}", why.join("\n• "))
}

/// LinuxCNC program frame of the export (start stop, approach, spindle dwell).
fn linuxcnc_post_for(
    state: &AppState,
    id: crate::scene::object_id::ToolpathId,
    prep: &crate::cam::export_fidelity::PreparedExport,
    frame: &crate::cam::wcs::WcsFrame,
    tool: Option<&crate::cam::tool::CuttingToolSpec>,
) -> Result<crate::cam::linuxcnc_post::LinuxCncPost, String> {
    let tool = tool.ok_or("Export: kein Werkzeug gebunden")?;
    let axis = state
        .cam_engine
        .operations
        .iter()
        .find(|o| o.toolpath_id == Some(id))
        .map_or(glam::DVec3::Z, |o| o.approach.normalize_or_zero());
    let safe_z = state.cam.checked_approach_height(
        &state.cam_engine,
        prep.world_toolpath(),
        frame,
        tool,
        axis,
        &state.scene,
    )?;
    let max = state.cam.tool_library.machine.spindle_rpm_max;
    if let Some(s) = prep
        .world_toolpath()
        .points
        .iter()
        .filter_map(|p| p.spindle_rpm)
        .find(|s| *s > max + 0.5)
    {
        return Err(format!(
            "Export gesperrt: {s:.0} U/min über der Höchstdrehzahl {max:.0} der Maschine"
        ));
    }
    let number = tool.pocket.map_or(String::new(), |n| format!("T{n} "));
    let mount = tool.mount.as_ref().map_or(String::new(), |m| {
        format!(", {} Auskragung {:.1} mm", m.holder, m.stickout)
    });
    Ok(crate::cam::linuxcnc_post::LinuxCncPost {
        tool_label: format!("{number}{}{mount}", tool.name),
        safe_z,
        spindle_start_s: state.cam.tool_library.machine.spindle_start_s,
        tool_change: state.cam.tool_library.machine.tool_change,
        tool_number: tool.pocket,
    })
}

/// The checks cover one tool: every T word of the path must belong
/// to it.
fn assert_path_uses_checked_tool(
    tp: &crate::cam::toolpath::Toolpath,
    tool: Option<&crate::cam::tool::CuttingToolSpec>,
) -> Result<(), String> {
    let pocket = tool.and_then(|t| t.pocket);
    let mut numbers = tp.points.iter().filter_map(|p| p.tool_number);
    if let Some(t) = numbers.find(|t| Some(*t) != pocket) {
        return Err(format!(
            "Export gesperrt: Bahn enthält Werkzeug T{t}, geprüft ist {}",
            pocket.map_or("kein Werkzeug mit T-Nummer".into(), |n| format!("T{n}"))
        ));
    }
    Ok(())
}

/// W1.4 (accepted 2026-12-05) — the checks every NC export makes before its
/// permit, in one place for „Bahn exportieren“ and „NC-Programm“: tool axis
/// vs the setup's spindle (3-axis / positioned rotary), a cutting profile
/// the material model supports, a ball mill whose flutes reach R.
fn export_prechecks(
    state: &AppState,
    active_id: crate::scene::object_id::ToolpathId,
    bound_tool: Option<&crate::cam::tool::CuttingToolSpec>,
) -> Result<(), String> {
    if let Some(op) = state.cam_engine.operations.iter().find(|o| o.toolpath_id == Some(active_id)) {
        let setup = op.setup_id.and_then(|sid| state.cam_engine.setup(sid));
        let setup_axis = setup.map_or(glam::DVec3::Z, |s| s.tool_axis());
        crate::cam::toolpath_export::assert_machine_executable_for_export(op.approach, setup_axis)
            .and_then(|_| {
                crate::cam::toolpath_export::assert_setup_rotary_exportable(setup, &state.cam_engine.machine_kinematics)
            })
            .map_err(|e| e.to_string())?;
    }
    if let Some(tool) = bound_tool {
        let profile = crate::cam::heightfield::RemovalProfile::from_tool(tool);
        if !profile.is_supported_for_rest3d() {
            return Err(format!(
                "Werkzeugprofil {} (Corner-R={:.3}) hat keine unterstützte 3D-Schneidgeometrie (kein FlatEnd/BallNose-Ersatz)",
                tool.kind.label(),
                tool.corner_radius
            ));
        }
        if matches!(tool.kind, crate::cam::tool::ToolKind::BallMill) && tool.flute_length + 1e-9 < tool.diameter * 0.5 {
            return Err(format!(
                "Kugelfräser: Schneidenlänge {:.3} kleiner als R {:.3}",
                tool.flute_length,
                tool.diameter * 0.5
            ));
        }
    }
    Ok(())
}

/// Resolve PreparedExport + Phase 13.29 safety permit for Toolbar export.
///
/// Prefer the Preflight package when the active path and requested WCS match.
/// Never re-apply a different WCS onto an already Identity-quantized preflight path.
fn resolve_toolbar_prepared_export(
    state: &mut AppState,
    active_id: crate::scene::object_id::ToolpathId,
    tp: &crate::cam::toolpath::Toolpath,
    requested: &crate::cam::wcs::WcsFrame,
    machine_axis_ok: bool,
    bound_tool: Option<&crate::cam::tool::CuttingToolSpec>,
) -> Result<
    (
        std::sync::Arc<crate::cam::export_fidelity::PreparedExport>,
        crate::cam::export_safety::ExportSafetyPermit,
    ),
    String,
> {
    requested.validate_rigid()?;
    if !tp.has_cutting_move() {
        return Err("Bahn ohne Fräsbewegung — nichts zu exportieren".into());
    }
    export_prechecks(state, active_id, bound_tool)?;
    assert_path_uses_checked_tool(tp, bound_tool)?;
    state
        .cam
        .assert_hole_export_allowed(active_id, &state.cam_engine)?;
    if let Some(pkg) = state.cam.last_rest_preflight.as_ref() {
        let same_path = pkg
            .toolpath
            .as_ref()
            .map(|p| p.id == active_id)
            .unwrap_or(false)
            || pkg
                .prepared_export
                .as_ref()
                .map(|p| p.path_id() == active_id)
                .unwrap_or(false);
        if same_path {
            let verdict = pkg.coverage_verdict.as_ref().ok_or_else(|| {
                "Preflight ohne CoverageVerdict — bitte Vorabprüfung erneut ausführen".to_string()
            })?;
            if let Some(prep) = pkg.prepared_export.as_ref() {
                if prep.matches_frame(requested) {
                    prep.assert_sealed_integrity()?;
                    // Phase 13.25 — refuse export when CAM job binding is stale.
                    if let Some(stored_job) = pkg.cam_job_fingerprint {
                        if let Some(bound) = prep.cam_job_fingerprint() {
                            if bound != stored_job {
                                return Err(crate::cam::job_identity::StaleReason::JobChanged
                                    .label_de()
                                    .to_string());
                            }
                        }
                        if let (Some(rest), Some(_stock), Some(cmp)) = (
                            state.cam.rest3d.as_ref(),
                            state.cam.stock.as_ref(),
                            state.cam.last_rest_material_comparison.as_ref(),
                        ) {
                            if rest.occupancy_content_fingerprint() != pkg.occupancy_fingerprint
                                || rest.occupancy_revision() != pkg.occupancy_revision
                                || !pkg.preflight.source_fingerprint.matches_comparison(cmp)
                            {
                                return Err(format!(
                                    "Export abgelehnt: {}",
                                    crate::cam::job_identity::StaleReason::OccupancyChanged
                                        .label_de()
                                ));
                            }
                        }
                    }
                    // W1.4 (accepted 2026-12-05): the rest preflight decides
                    // coverage and gouge; work envelope, plate, fixtures and
                    // rapids are checked as for every export (a holder
                    // confirmation blocks no export — the user's part).
                    let tool = pkg.tool.clone();
                    let axis = state
                        .cam
                        .rest_candidates
                        .get(pkg.candidate_index)
                        .map(|c| c.approach.normalize_or_zero())
                        .filter(|a| a.length_squared() > 0.5)
                        .unwrap_or(glam::DVec3::Z);
                    let verdict = verdict.clone();
                    let prep = prep.clone();
                    let status = pkg.preflight.status;
                    state.cam.assert_export_motion_safe(
                        &state.cam_engine,
                        prep.world_toolpath(),
                        &tool,
                        axis,
                        &state.scene,
                    )?;
                    let permit = crate::cam::export_safety::issue_rest_export_permit(
                        status,
                        &verdict,
                        Some(prep.as_ref()),
                    )?;
                    return Ok((prep, permit));
                }
                return Err(format!(
                    "Angeforderter WCS weicht vom Preflight-Export-WCS ab — \
                     bitte Preflight mit diesem WCS erneut ausführen \
                     (kein erneutes Quantisieren einer bereits vorbereiteten Bahn)"
                ));
            }
            return Err(
                "Preflight ohne PreparedExport — bitte Vorabprüfung erneut ausführen".into(),
            );
        }
    }
    // Phase 14.32.5 — regional pocket FullyMachined gate (cannot bypass via classical path).
    state
        .cam
        .assert_pocket_export_allowed(active_id, Some(&state.cam_engine))?;

    // Classical non-Rest path — Phase 13.30 Swept on PreparedExport world tips.
    let mut prep = crate::cam::export_fidelity::PreparedExport::prepare(tp, requested)?;
    prep.validate_roundtrip()?;
    let tool = bound_tool.ok_or_else(|| {
        "Klassischer Export: kein Werkzeug gebunden — Swept/Coverage nicht möglich".to_string()
    })?;
    // Real tool axis of the operation (without one: the spindle axis).
    let axis = state
        .cam_engine
        .operations
        .iter()
        .find(|o| o.toolpath_id == Some(active_id))
        .map(|o| o.approach.normalize_or_zero())
        .unwrap_or(glam::DVec3::Z);
    // The same tips that are serialized, in world coordinates.
    state.cam.assert_export_motion_safe(
        &state.cam_engine,
        prep.world_toolpath(),
        tool,
        axis,
        &state.scene,
    )?;
    let diagnosis = state.cam.assess_classical_export_prepared(
        &prep,
        tool,
        axis,
        machine_axis_ok,
        &state.scene,
        state
            .document
            .as_ref()
            .map(|d| d.bodies.iter().any(|b| b.occt_shape.is_present()))
            .unwrap_or(false),
        state
            .cam_engine
            .operations
            .iter()
            .find(|o| o.toolpath_id == Some(active_id))
            .and_then(|o| o.setup_id)
            .and_then(|id| state.cam_engine.setup(id)),
    )?;
    let permit =
        crate::cam::export_safety::issue_classical_export_permit_from_diagnosis(&diagnosis, &prep)
            .map_err(|e| export_refusal_text(&diagnosis, tool, &e))?;
    Ok((std::sync::Arc::new(prep), permit))
}

fn export_toolpath(state: &mut AppState, ctx: &mut CommandCtx, wcs: bool) {
    if let Some(out) = ctx.dialogs.save_toolpath() {
        let id = state
            .cam
            .active_toolpath
            .or_else(|| state.cam.toolpaths.keys().next().copied());
        if let Some(id) = id {
            let Some(tp) = state.cam.toolpaths.get(&id).cloned() else {
                return;
            };
            {
                // Phase 6: refuse NC export when cut approach ≠ 3-axis setup spindle.
                let linked_op = state
                    .cam_engine
                    .operations
                    .iter()
                    .find(|o| o.toolpath_id == Some(id));
                let machine_axis_ok = true;
                let mut bound_tool: Option<crate::cam::tool::CuttingToolSpec> = None;
                if let Some(op) = linked_op {
                    let setup = op.setup_id.and_then(|sid| state.cam_engine.setup(sid));
                    if let Some(pos) = setup.and_then(|s| s.rotary_position) {
                        let msg = format!(
                            "Export verweigert: Aufspannung mit Drehlage {}={:.3}° — über „NC-Programm exportieren“ ausgeben (Rückzug, Drehachse, Klemmung)",
                            pos.axis.label(),
                            pos.angle_deg
                        );
                        state.error = Some(msg.clone());
                        state.show_error_modal = true;
                        state.status = msg;
                        return;
                    }
                    // Axis, rotary, profile, ball mill: `export_prechecks`
                    // in the export gate, as for the NC program (W1.4).
                    if let Some(tid) = op.tool_id {
                        bound_tool = state.cam.tools.get(&tid).cloned();
                    }
                }
                let result = {
                    // Phase 13.24/13.30 — PreparedExport + Swept + zentrale Freigabe.
                    // WCS: the operation's own setup (the selected one only for
                    // a path without setup) decides frame and offset word.
                    let (requested, slot) = if wcs {
                        state
                            .cam_engine
                            .operations
                            .iter()
                            .find(|o| o.toolpath_id == Some(id))
                            .and_then(|o| o.setup_id)
                            .or(state.cam_engine.selected_setup)
                            .and_then(|sid| state.cam_engine.setup(sid))
                            .map(|s| (s.frame, Some(s.wcs_slot)))
                            .unwrap_or_else(|| {
                                let w = &state.cam_engine.wcs;
                                (*w.active_frame(), Some(w.active))
                            })
                    } else {
                        (crate::cam::wcs::WcsFrame::default(), None)
                    };
                    // One offset word cannot stand for two different zero points.
                    if let Some(slot) = slot {
                        let shared = state.cam_engine.setups.iter().find(|s| {
                            s.wcs_slot == slot
                                && ((s.frame.origin - requested.origin).length() > 1e-6
                                    || s.frame.orientation.dot(requested.orientation).abs()
                                        < 1.0 - 1e-12)
                        });
                        if let Some(s) = shared {
                            let msg = format!(
                                "Export gesperrt: {} ist auch der Nullpunkt von „{}“ mit anderer Lage",
                                slot.label(),
                                s.name
                            );
                            state.error = Some(msg.clone());
                            state.show_error_modal = true;
                            state.status = msg;
                            return;
                        }
                    }
                    match resolve_toolbar_prepared_export(
                        state,
                        id,
                        &tp,
                        &requested,
                        machine_axis_ok,
                        bound_tool.as_ref(),
                    ) {
                        Ok((prep, permit)) => linuxcnc_post_for(
                            state,
                            id,
                            &prep,
                            &requested,
                            bound_tool.as_ref(),
                        )
                        .map_err(crate::cam::toolpath_export::ToolpathExportError::Safety)
                        .and_then(|post| {
                            crate::cam::toolpath_export::save_prepared_export_in_slot(
                                &out,
                                &prep,
                                &permit,
                                slot,
                                Some(&post),
                            )
                        }),
                        Err(e) => {
                            Err(crate::cam::toolpath_export::ToolpathExportError::Refused(e))
                        }
                    }
                };
                match result {
                    Ok(()) => {
                        state.status = if wcs {
                            format!("Werkzeugbahn exportiert (WCS-Frame): {}", out.display())
                        } else {
                            format!("Werkzeugbahn exportiert (Welt): {}", out.display())
                        };
                        if let Some(n) = envelope_unchecked_note(state) {
                            state.status.push_str(&format!(" · {n}"));
                        }
                    }
                    Err(err) => {
                        state.error = Some(err.to_string());
                        state.show_error_modal = true;
                        let text = one_line(&err.to_string());
                        state.status = if text.starts_with("Export gesperrt") {
                            text
                        } else {
                            format!("Export-Fehler: {text}")
                        };
                    }
                }
            }
        }
    }
}

/// A multi-line refusal for the status line: the lines joined, the bullet
/// marks dropped („Export gesperrt: • Kollision …“ showed only its head).
fn one_line(msg: &str) -> String {
    msg.lines()
        .map(|l| l.trim().trim_start_matches('•').trim())
        .filter(|l| !l.is_empty())
        .collect::<Vec<_>>()
        .join(" ")
}

/// NC program of every operation with a path (or those of the selected
/// setup), in plan order: each released as a single export, joined with
/// retract, rotary moves and tool changes, the whole program re-read and
/// checked before it is written.
fn export_program(state: &mut AppState, ctx: &mut CommandCtx, only_setup: bool) {
    let Some(out) = ctx.dialogs.save_toolpath() else {
        return;
    };
    let result = build_program(state, only_setup)
        .and_then(|text| crate::cam::toolpath_export::write_gcode_atomic(&out, &text).map_err(|e| e.to_string()));
    match result {
        Ok(()) => {
            state.status = format!("NC-Programm exportiert: {}", out.display());
            if let Some(n) = envelope_unchecked_note(state) {
                state.status.push_str(&format!(" · {n}"));
            }
        }
        Err(e) => {
            let msg = if e.starts_with("Export") { e } else { format!("Export verweigert: {e}") };
            state.error = Some(msg.clone());
            state.show_error_modal = true;
            state.status = one_line(&msg);
        }
    }
}

/// The export checks the work envelope only when it is entered (Setup →
/// Arbeitsraum, machine data); said in the status and the program.
const ENVELOPE_UNCHECKED: &str = "Arbeitsraum nicht eingetragen (Setup) — nicht geprüft";

fn envelope_unchecked_note(state: &AppState) -> Option<&'static str> {
    (state.cam.work_envelope_enabled && state.cam.work_envelope.is_none()).then_some(ENVELOPE_UNCHECKED)
}

fn build_program(state: &mut AppState, only_setup: bool) -> Result<String, String> {
    use crate::cam::machine_kinematics::RotaryConfig;
    use crate::cam::nc_program::{ProgramFrame, ProgramSection, compose_program, offset_frame_on_axis, verify_program};
    use crate::cam::wcs::WcsSlot;
    let kin = state.cam_engine.machine_kinematics;
    let machine = state.cam.tool_library.machine.clone();
    let rotary = match kin.rotary {
        RotaryConfig::Configured(a) => Some(a),
        _ => None,
    };
    let selected = state.cam_engine.selected_setup;
    let order: Vec<_> = state.cam_engine.operation_order.clone();
    let mut sections = Vec::new();
    let mut confirmations: Vec<String> = Vec::new();
    for oid in order {
        let Some(op) = state.cam_engine.operation(oid).cloned() else { continue };
        if !op.enabled || (only_setup && op.setup_id != selected) {
            continue;
        }
        let Some(id) = op.toolpath_id.filter(|t| state.cam.toolpaths.contains_key(t)) else { continue };
        let tp = state.cam.toolpaths[&id].clone();
        let setup = op.setup_id.and_then(|sid| state.cam_engine.setup(sid)).cloned();
        let named = |e: String| format!("{}: {e}", op.name);
        let tool = op.tool_id.and_then(|t| state.cam.tools.get(&t)).cloned().ok_or_else(|| named("kein Werkzeug".into()))?;
        // Axis, rotary, profile, ball mill: in `export_prechecks` (W1.4).
        export_prechecks(state, id, Some(&tool)).map_err(named)?;
        let pos = setup.as_ref().and_then(|s| s.rotary_position);
        // Frame and offset: one offset on the axis (centre known) or the
        // setup's own.
        let (frame, slot) = match (pos, rotary.and_then(|a| a.center_wcs.map(|c| (a, c)))) {
            (Some(p), Some((a, c))) => {
                let base = *state.cam_engine.wcs.frame(WcsSlot::G54);
                let f = offset_frame_on_axis(&base, a.axis_machine, c, p.angle_deg);
                let own = setup.as_ref().map(|s| s.frame.orientation).unwrap_or_default();
                if f.orientation.dot(own).abs() < 1.0 - 1e-9 {
                    return Err(named(format!(
                        "Lage der Aufspannung passt nicht zu G54 gedreht um {}={:.3}° — G54 und Drehachse prüfen",
                        p.axis.label(),
                        p.angle_deg
                    )));
                }
                (f, WcsSlot::G54)
            }
            _ => match setup.as_ref() {
                Some(s) => (s.frame, s.wcs_slot),
                None => {
                    let w = &state.cam_engine.wcs;
                    (*w.active_frame(), w.active)
                }
            },
        };
        if rotary.is_none_or(|a| a.center_wcs.is_none() || pos.is_none()) {
            // One offset word cannot stand for two different zero points.
            if let Some(o) = state.cam_engine.setups.iter().find(|s| {
                s.wcs_slot == slot
                    && ((s.frame.origin - frame.origin).length() > 1e-6 || s.frame.orientation.dot(frame.orientation).abs() < 1.0 - 1e-12)
            }) {
                return Err(named(format!("{} ist auch der Nullpunkt von „{}“ mit anderer Lage", slot.label(), o.name)));
            }
        }
        let (prep, permit) = resolve_toolbar_prepared_export(state, id, &tp, &frame, true, Some(&tool)).map_err(named)?;
        let post = linuxcnc_post_for(state, id, &prep, &frame, Some(&tool)).map_err(named)?;
        let text = crate::cam::toolpath_export::checked_export_text(&prep, &permit, Some(slot), Some(&post))
            .map_err(|e| named(e.to_string()))?;
        for c in permit.confirmations() {
            if !confirmations.iter().any(|x| x == c) {
                confirmations.push(c.to_string());
            }
        }
        // 3+1: what the checks in the rotary position could not cover.
        if let crate::cam::machine_kinematics::MachinePlacement::Turned { centre, .. } =
            state.cam.machine_placement(&state.cam_engine, id)
        {
            let mut add = |n: &str| {
                if !confirmations.iter().any(|x| x == n) {
                    confirmations.push(n.to_string());
                }
            };
            if centre.is_none() {
                add("Arbeitsraum quer zur Drehachse und Tisch nicht geprüft — Achsmitte unbekannt (Setup)");
            }
            if state.cam.plate().is_some() {
                add("Opferplatte gilt nicht in Drehlage");
            }
            add("Spannmittel gelten als mitdrehend (Futter/Reitstock)");
        }
        sections.push(ProgramSection {
            title: op.name.clone(),
            text,
            wcs_points: prep.wcs_points().to_vec(),
            slot: Some(slot),
            rotary: rotary.map(|_| pos.map_or(0.0, |p| p.angle_deg)),
            tool: tool.pocket,
        });
    }
    if sections.is_empty() {
        return Err("keine Operation mit Bahn".into());
    }
    let frame = ProgramFrame {
        retract_g53_z: machine.retract_g53_z,
        rotary_axis: rotary.map(|a| a.name),
        limits_deg: rotary.and_then(|a| a.limits_deg),
        reversed: rotary.is_some_and(|a| a.reversed),
        clamp: machine.rotary_clamp.clone(),
        unclamp: machine.rotary_unclamp.clone(),
        m6: machine.tool_change == crate::cam::tool_library::ToolChangeMode::M6ToolTable,
    };
    let text = compose_program(&sections, &frame)?;
    verify_program(&text, &sections, &frame)?;
    if let Some(n) = envelope_unchecked_note(state) {
        confirmations.insert(0, n.to_string());
    }
    let mut head = String::new();
    for c in &confirmations {
        head.push_str(&format!("({})\n", crate::cam::export_fidelity::comment_text(c)));
    }
    Ok(format!("{head}{text}"))
}

pub(crate) fn stock_aabb_from_model(state: &AppState) -> Option<Aabb> {
    // Always use the live scene (world transforms). `document.bounding_box` is the
    // import-time AABB and would place Rohteil at the pre-move pose.
    let ids: Vec<_> = state
        .scene
        .objects
        .iter()
        .filter(|o| {
            matches!(
                o.kind,
                crate::scene::ObjectKind::Solid
                    | crate::scene::ObjectKind::Part
                    | crate::scene::ObjectKind::Workpiece
                    | crate::scene::ObjectKind::FinishedPart
                    | crate::scene::ObjectKind::Assembly
                    | crate::scene::ObjectKind::Other
            )
        })
        .map(|o| o.id)
        .collect();
    crate::cam::CamSession::union_cad_aabb(&state.scene, &ids).or_else(|| {
        let mut any = false;
        let mut min = DVec3::splat(f64::INFINITY);
        let mut max = DVec3::splat(f64::NEG_INFINITY);
        for obj in &state.scene.objects {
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
                let wbb = transform_aabb(bb, world);
                min = min.min(wbb.min);
                max = max.max(wbb.max);
                any = true;
            }
        }
        any.then_some(Aabb { min, max })
    })
}

fn transform_aabb(bb: Aabb, world: glam::DMat4) -> Aabb {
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
    let mut min = DVec3::splat(f64::INFINITY);
    let mut max = DVec3::splat(f64::NEG_INFINITY);
    for c in corners {
        let p = world.transform_point3(c);
        min = min.min(p);
        max = max.max(p);
    }
    Aabb { min, max }
}

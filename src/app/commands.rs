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
use crate::cam::refusal::Refusal;
use crate::geometry::bounding_box::Aabb;
use crate::ui::chrome::IconKind;
use crate::viewport::navigation::{DisplayMode, StandardView};
use glam::DVec3;
use std::path::PathBuf;

/// File dialogs a command may open. The app uses [`NativeDialogs`].
pub trait FileDialogs {
    fn pick_step(&mut self) -> Option<PathBuf>;
    /// A model to open: STEP or DXF.
    fn pick_model(&mut self) -> Option<PathBuf> {
        self.pick_step()
    }
    /// STEP files to put beside the part.
    fn pick_parts(&mut self) -> Vec<PathBuf> {
        self.pick_step().into_iter().collect()
    }
    fn pick_toolpath(&mut self) -> Option<PathBuf>;
    fn save_toolpath(&mut self) -> Option<PathBuf>;
    /// The NC program to write, proposed as `stem.ext` (`ngc` / `nc`).
    fn save_program(&mut self, stem: &str, ext: &str) -> Option<PathBuf> {
        let _ = (stem, ext);
        self.save_toolpath()
    }
    fn save_collision_report(&mut self) -> Option<PathBuf>;
    /// A drawing to engrave: DXF or SVG (tests: none).
    fn pick_template(&mut self) -> Option<PathBuf> {
        None
    }
    fn pick_project(&mut self) -> Option<PathBuf>;
    fn save_project(&mut self) -> Option<PathBuf>;
    /// Yes / no question (tests and scripted runs: yes).
    fn confirm(&mut self, _question: &str) -> Answer {
        Answer::Yes
    }
}

/// Answer to a yes / no question.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Answer {
    Yes,
    No,
    /// Asked in the program's window (`AppState::question`); the action goes
    /// on in `AppState::answer_question`.
    Ask,
}

impl From<bool> for Answer {
    fn from(yes: bool) -> Self {
        if yes { Answer::Yes } else { Answer::No }
    }
}

/// Native rfd dialogs (unchanged from the pre-G1 ribbon).
pub struct NativeDialogs;

impl FileDialogs for NativeDialogs {
    fn pick_step(&mut self) -> Option<PathBuf> {
        crate::ui::dialogs::pick_step_file()
    }
    fn pick_model(&mut self) -> Option<PathBuf> {
        crate::ui::dialogs::pick_model_file()
    }
    fn pick_parts(&mut self) -> Vec<PathBuf> {
        crate::ui::dialogs::pick_part_files()
    }
    /// No native message box: on Linux it needs `zenity`; without it the
    /// question was never shown and counted as „no“ (2026-12-24).
    fn confirm(&mut self, _question: &str) -> Answer {
        Answer::Ask
    }
    fn pick_toolpath(&mut self) -> Option<PathBuf> {
        crate::ui::dialogs::pick_toolpath_file()
    }
    fn save_toolpath(&mut self) -> Option<PathBuf> {
        crate::ui::dialogs::save_toolpath_file("nc")
    }
    fn save_program(&mut self, stem: &str, ext: &str) -> Option<PathBuf> {
        crate::ui::dialogs::save_program_file(stem, ext)
    }
    fn save_collision_report(&mut self) -> Option<PathBuf> {
        crate::ui::dialogs::save_collision_report_file()
    }
    fn pick_project(&mut self) -> Option<PathBuf> {
        crate::ui::dialogs::pick_cam_project_file()
    }
    fn pick_template(&mut self) -> Option<PathBuf> {
        crate::ui::dialogs::pick_template_file()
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
    CheckUpdate,
    /// Help → Load app data: compare the app folder with GitHub now.
    LoadAppData,
    ShowShortcuts,
    /// Start over as if the program had just started (asks first).
    Restart,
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
    pub icon: IconKind,
    /// Whether there is a keyboard hint (German text for reference; the
    /// shown text is `cmd.<id>.key`, see [`CommandSpec::key`]).
    key: Option<&'static str>,
    pub available: fn(&AppState, bool) -> Availability,
    pub run: fn(&mut AppState, &mut CommandCtx),
}

impl CommandSpec {
    /// Full label (tooltip, command search): `cmd.<id>.label`.
    pub fn label(&self) -> &'static str {
        crate::i18n::tr(&format!("cmd.{}.label", self.id))
    }

    /// Short ribbon tile label: `cmd.<id>.short`.
    pub fn short(&self) -> &'static str {
        crate::i18n::tr(&format!("cmd.{}.short", self.id))
    }

    /// [`Self::label`] / [`Self::short`] for the machine: on the plasma
    /// cutter `cmd.<id>.label_plasma` / `short_plasma` where there is one
    /// (it has no table).
    pub fn label_in(&self, state: &AppState) -> &'static str {
        self.variant(state, "label").unwrap_or_else(|| self.label())
    }

    pub fn short_in(&self, state: &AppState) -> &'static str {
        self.variant(state, "short").unwrap_or_else(|| self.short())
    }

    fn variant(&self, state: &AppState, what: &str) -> Option<&'static str> {
        state.cam.is_plasma().then(|| crate::i18n::tr_opt(&format!("cmd.{}.{what}_plasma", self.id))).flatten()
    }

    /// Keyboard hint shown in tooltips (handled by `ui::shortcuts`):
    /// `cmd.<id>.key`.
    pub fn key(&self) -> Option<&'static str> {
        self.key.map(|_| crate::i18n::tr(&format!("cmd.{}.key", self.id)))
    }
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
        None => Err(t!("commands.unknown_command")),
    }
}

/// Run a command by id. A refused command only sets the status with its reason.
pub fn run(id: &str, state: &mut AppState, ctx: &mut CommandCtx) -> Dispatch {
    crate::i18n::set_laser(state.cam.is_laser());
    let Some(cmd) = find(id) else {
        return Dispatch::Unknown;
    };
    if let Err(why) = (cmd.available)(state, ctx.importing) {
        state.status = t!("commands.not_available", label = cmd.label(), why = why);
        return Dispatch::Refused(why);
    }
    // Checks and the export work on the material at the playback position,
    // not on one still being carved.
    if ["check.", "export.", "plan.validate"].iter().any(|p| id.starts_with(p)) {
        state.cam.settle_rest(&mut state.scene);
    }
    // Not in the undo history: the history itself, files (a loaded project
    // starts anew), and what only shows something.
    const PLAIN: [&str; 9] = ["edit.", "file.", "export.", "sim.", "view.", "zoom.", "show.", "display.", "tess."];
    if PLAIN.iter().any(|p| id.starts_with(p)) {
        (cmd.run)(state, ctx);
    } else {
        state.undoable(cmd.label(), |s| (cmd.run)(s, ctx));
    }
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
        Err(t!("commands.why.step_importing"))
    } else {
        Ok(())
    }
}
fn can_reload_model(s: &AppState, importing: bool) -> Availability {
    not_importing(s, importing)?;
    if s.document.is_none() { Err(t!("state.no_model")) } else { Ok(()) }
}
fn can_lay_drawing(s: &AppState, importing: bool) -> Availability {
    not_importing(s, importing)?;
    if s.document.is_none() { Err(t!("drawing.no_part")) } else { Ok(()) }
}
pub(crate) fn can_add_parts(s: &AppState, importing: bool) -> Availability {
    not_importing(s, importing)?;
    if s.cam.is_plasma() {
        Err(t!("arrange.why_plasma"))
    } else if s.cam.rotary_mount.is_some() {
        Err(t!("arrange.why_on_axis"))
    } else if s.arrange.busy() {
        Err(t!("arrange.adding"))
    } else {
        Ok(())
    }
}
fn has_active_toolpath_aabb(s: &AppState, _: bool) -> Availability {
    s.cam
        .active_toolpath_aabb()
        .map(|_| ())
        .ok_or(t!("commands.why.no_active_toolpath"))
}
fn has_stock_aabb(s: &AppState, _: bool) -> Availability {
    s.cam.stock_aabb().map(|_| ()).ok_or(t!("commands.why.no_stock"))
}
fn can_cycle_hits(s: &AppState, _: bool) -> Availability {
    if s.cam
        .last_path_scan
        .as_ref()
        .is_some_and(|r| !r.hits.is_empty())
    {
        Ok(())
    } else {
        Err(t!("commands.why.no_collision_hits"))
    }
}
fn has_stops(s: &AppState, _: bool) -> Availability {
    if s.cam
        .active_path()
        .is_some_and(|p| !p.program_stop_indices().is_empty())
    {
        Ok(())
    } else {
        Err(t!("commands.why.no_program_stop"))
    }
}
fn has_tool_changes(s: &AppState, _: bool) -> Availability {
    if s.cam
        .active_path()
        .is_some_and(|p| !p.tool_change_indices().is_empty())
    {
        Ok(())
    } else {
        Err(t!("commands.why.no_tool_change"))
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
        Err(t!("commands.why.no_toolpath_present"))
    }
}
fn has_document(s: &AppState, _: bool) -> Availability {
    if s.document.is_some() {
        Ok(())
    } else {
        Err(t!("commands.why.no_step"))
    }
}
fn one_face_selected(s: &AppState, importing: bool) -> Availability {
    if importing {
        Err(t!("commands.why.importing"))
    } else if s.document.is_none() {
        Err(t!("commands.why.no_step"))
    } else if s.cam_engine.selected_face_ids.len() != 1 {
        Err(t!("commands.why.pick_one_face"))
    } else {
        Ok(())
    }
}
fn model_idle(s: &AppState, importing: bool) -> Availability {
    if importing {
        Err(t!("commands.why.importing"))
    } else {
        has_document(s, importing)
    }
}
fn feature_selected(s: &AppState, _: bool) -> Availability {
    let marked = s.cam_engine.marked_features();
    if !marked.is_empty() && marked.iter().all(|id| s.cam_engine.feature(*id).is_some()) {
        Ok(())
    } else {
        Err(t!("commands.why.mark_features"))
    }
}
fn has_features(s: &AppState, _: bool) -> Availability {
    if s.cam_engine.features.is_empty() {
        Err(t!("commands.why.no_features"))
    } else {
        Ok(())
    }
}
fn has_operations(s: &AppState, _: bool) -> Availability {
    if s.cam_engine.operations.is_empty() {
        Err(t!("commands.why.no_operations"))
    } else {
        Ok(())
    }
}
fn has_ops_or_features(s: &AppState, i: bool) -> Availability {
    if has_operations(s, i).is_ok() || has_features(s, i).is_ok() {
        Ok(())
    } else {
        Err(t!("commands.why.no_features_no_ops"))
    }
}
fn has_selection(s: &AppState, _: bool) -> Availability {
    if s.scene.selection.is_empty() {
        Err(t!("commands.why.nothing_selected"))
    } else {
        Ok(())
    }
}
fn has_stock(s: &AppState, _: bool) -> Availability {
    if s.cam.stock.is_some() {
        Ok(())
    } else {
        Err(t!("commands.why.no_stock"))
    }
}
/// Milling operations are planned on a stock: without one their commands
/// are greyed out (the plasma cutter cuts the plate, it has no stock).
fn can_plan(s: &AppState, _: bool) -> Availability {
    if s.cam.is_plasma() || s.cam.stock.is_some() {
        Ok(())
    } else {
        Err(t!("commands.why.plan_no_stock"))
    }
}
pub(crate) fn can_plan_features(s: &AppState, i: bool) -> Availability {
    has_features(s, i).and_then(|_| can_plan(s, i))
}
fn can_plan_marked(s: &AppState, i: bool) -> Availability {
    feature_selected(s, i).and_then(|_| can_plan(s, i))
}
fn can_plan_dialog(s: &AppState, i: bool) -> Availability {
    has_document(s, i).and_then(|_| can_plan(s, i))
}
fn can_turn_over(s: &AppState, _: bool) -> Availability {
    s.turn_over_blocked().map_or(Ok(()), Err)
}
fn has_stock_and_features(s: &AppState, i: bool) -> Availability {
    has_stock(s, i).and_then(|_| has_features(s, i))
}
fn has_any_path(s: &AppState, _: bool) -> Availability {
    if s.cam.active_toolpath.is_some() || !s.cam.toolpaths.is_empty() {
        Ok(())
    } else {
        Err(t!("commands.why.no_toolpath"))
    }
}
fn can_place_wcs(s: &AppState, i: bool) -> Availability {
    has_any_path(s, i)?;
    if s.cam.is_toolpath_placed_on_wcs() {
        Err(t!("commands.why.already_on_wcs"))
    } else {
        Ok(())
    }
}
fn is_placed_wcs(s: &AppState, _: bool) -> Availability {
    if s.cam.is_toolpath_placed_on_wcs() {
        Ok(())
    } else {
        Err(t!("commands.why.not_on_wcs"))
    }
}
fn has_selected_op(s: &AppState, _: bool) -> Availability {
    match s.cam_engine.selected_operation {
        Some(id) if s.cam_engine.operation(id).is_some() => Ok(()),
        _ => Err(t!("commands.why.no_op_selected")),
    }
}
fn selected_op_has_path(s: &AppState, i: bool) -> Availability {
    has_selected_op(s, i)?;
    let id = s.cam_engine.selected_operation.unwrap();
    match s.cam_engine.operation(id).and_then(|o| o.toolpath_id) {
        Some(_) => Ok(()),
        None => Err(t!("commands.why.op_without_path")),
    }
}
fn has_toolpaths(s: &AppState, _: bool) -> Availability {
    if s.cam.toolpaths.is_empty() {
        Err(t!("commands.why.no_toolpath"))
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
    state.viewport.fit_bounds(&bb);
    state.viewport.camera.set_pivot(bb.center());
    state.status = msg.into();
}

fn r_open_step(state: &mut AppState, ctx: &mut CommandCtx) {
    let _ = state;
    if let Some(path) = ctx.dialogs.pick_model() {
        ctx.requests.push(UiRequest::OpenStep(path));
    }
}
/// The file of the model was changed: read again, the plan stays.
fn r_reload_model(state: &mut AppState, ctx: &mut CommandCtx) {
    state.reload_model(|q| ctx.dialogs.confirm(q));
}
/// More parts beside the one loaded, at free places.
fn r_add_parts(state: &mut AppState, ctx: &mut CommandCtx) {
    let mut files = ctx.dialogs.pick_parts();
    if files.is_empty() {
        return;
    }
    if state.document.is_none() && files.len() == 1 {
        ctx.requests.push(UiRequest::OpenStep(files.remove(0)));
        return;
    }
    let made = state.something_made();
    // The open window only lists them: nothing goes yet.
    let answer = if made && !state.arrange.open { ctx.dialogs.confirm(t!("arrange.add_question")) } else { Answer::Yes };
    match answer {
        Answer::Yes => state.arrange.add_files(files),
        Answer::No => state.status = t!("arrange.add_aborted").into(),
        Answer::Ask => state.question = Some(crate::app::state::Question::AddParts { files }),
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
fn r_part_arrange(s: &mut AppState, _: &mut CommandCtx) {
    s.arrange.open = true;
}
fn r_shape_rect(s: &mut AppState, _: &mut CommandCtx) {
    s.shapes.open(crate::cad::shapes::ShapeKind::Rect);
}
fn r_shape_frame(s: &mut AppState, _: &mut CommandCtx) {
    s.shapes.open(crate::cad::shapes::ShapeKind::Frame);
}
fn r_shape_triangle(s: &mut AppState, _: &mut CommandCtx) {
    s.shapes.open(crate::cad::shapes::ShapeKind::Triangle);
}
fn r_shape_polygon(s: &mut AppState, _: &mut CommandCtx) {
    s.shapes.open(crate::cad::shapes::ShapeKind::Polygon);
}
fn r_shape_disc(s: &mut AppState, _: &mut CommandCtx) {
    s.shapes.open(crate::cad::shapes::ShapeKind::Disc);
}
fn r_shape_shaft(s: &mut AppState, _: &mut CommandCtx) {
    s.shapes.open(crate::cad::shapes::ShapeKind::Shaft);
}
fn r_shape_tube(s: &mut AppState, _: &mut CommandCtx) {
    s.shapes.open(crate::cad::shapes::ShapeKind::Tube);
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
            state.request_mount(change, mount, |q| dialogs.confirm(q));
        }
        // Visible: the status line alone was overlooked („nichts passiert“).
        Err(e) => {
            state.status = t!("commands.mount_rotary_failed", e = e);
            state.error = Some(t!("commands.mount_rotary_impossible", e = e));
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
fn r_update(_: &mut AppState, ctx: &mut CommandCtx) {
    ctx.requests.push(UiRequest::CheckUpdate);
}
fn r_appdata(_: &mut AppState, ctx: &mut CommandCtx) {
    ctx.requests.push(UiRequest::LoadAppData);
}
fn r_shortcuts(_: &mut AppState, ctx: &mut CommandCtx) {
    ctx.requests.push(UiRequest::ShowShortcuts);
}
fn r_restart(_: &mut AppState, ctx: &mut CommandCtx) {
    ctx.requests.push(UiRequest::Restart);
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
    s.viewport.fit_scene(&s.scene);
}
fn r_zoom_selection(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(bb) = crate::cam::CamSession::selection_world_aabb(&s.scene) {
        zoom_to(s, bb, t!("commands.zoom_selection"));
    }
}
fn r_zoom_toolpath(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(bb) = s.cam.active_toolpath_aabb() {
        zoom_to(s, bb, t!("commands.zoom_toolpath"));
    }
}
fn r_zoom_stock(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(bb) = s.cam.stock_aabb() {
        zoom_to(s, bb, t!("commands.zoom_stock"));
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
    s.viewport.fit_bounds(&bb);
    s.viewport.camera.set_pivot(s.cam.wcs_origin);
    s.status = t!("commands.zoom_wcs").into();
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
        t!("commands.feature_box_shown").into()
    } else {
        t!("commands.feature_box_hidden").into()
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
    s.status = t!("commands.toolpaths_removed").into();
}
fn r_check_collision(s: &mut AppState, _: &mut CommandCtx) {
    match s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, true) {
        Ok(report) => {
            s.status = report.summary();
            if !report.hits.is_empty() {
                s.meshes_dirty = true;
            }
        }
        Err(err) => s.status = t!("commands.path_check_failed", err = err),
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
/// „Oberfläche messen“: the figures into the window and the status line.
pub(crate) fn measure_surface(s: &mut AppState) {
    match s.cam.measure_surface(&mut s.scene, &s.cam_engine) {
        Ok(()) => {
            s.cam.surface.open = true;
            let lines = s.cam.surface.now.iter().flat_map(|r| &r.rows).filter_map(|(name, f)| {
                let f = f.as_ref()?;
                Some(t!("surface.status", name = name, share = format!("{:.1}", (f.within[1] * 1000.0).floor() / 10.0), max = format!("{:.2}", f.max)))
            });
            s.status = lines.collect::<Vec<_>>().join(" · ");
            if s.status.is_empty() {
                s.status = t!("surface.not_seen").into();
            }
        }
        Err(e) => s.status = e,
    }
}
fn r_check_surface(s: &mut AppState, _: &mut CommandCtx) {
    measure_surface(s);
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
/// Stop a running playback where it is (the remaining-stock mesh catches
/// up, it is skipped while playing).
pub(crate) fn pause_playback(s: &mut AppState) {
    s.cam.playback.playing = false;
    s.cam.follow_playback(false);
    refresh_after_jump(s);
    s.status = t!("commands.pause").into();
}

/// A running playback stops when the Simulation tab is left.
pub(crate) fn stop_playback_off_simulation(s: &mut AppState) {
    if s.cam.playback.playing && s.ribbon_tab != crate::app::state::RibbonTab::Simulation {
        pause_playback(s);
    }
}

/// Blocked regions, islands and uncertain regions are drawn in every tab but
/// Simulation: there they would hide the part and the cutter.
pub(crate) fn safety_regions_in_view(s: &AppState) -> bool {
    s.ribbon_tab != crate::app::state::RibbonTab::Simulation
}

fn r_sim_play_pause(s: &mut AppState, _: &mut CommandCtx) {
    if s.cam.playback.playing {
        pause_playback(s);
    } else {
        s.cam.playback.play();
        // Played (Space) from another tab: the simulation shows it.
        s.ribbon_tab = crate::app::state::RibbonTab::Simulation;
        s.status = t!("commands.play").into();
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
        s.status = t!("commands.rerecognize_confirm").into();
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
    s.plan_parts.clear();
    start_auto_plan(s);
}

/// The parts among the selected bodies.
fn selected_parts(s: &AppState) -> Vec<crate::scene::object_id::BodyId> {
    let ids: Vec<_> = s.scene.selection.iter().flat_map(|id| s.scene.subtree_ids(*id)).collect();
    s.scene.part_body_ids().into_iter().filter(|id| ids.contains(id)).filter_map(|id| s.scene.get(id)?.cad_body_id).collect()
}

/// Auto-Plan for these parts only: their operations are planned anew, those
/// of the other parts stay.
pub(crate) fn run_part_plan(s: &mut AppState, parts: &[crate::scene::object_id::BodyId]) {
    if parts.is_empty() {
        return;
    }
    s.plan_parts = parts.to_vec();
    start_auto_plan(s);
}

fn r_plan_part(s: &mut AppState, _: &mut CommandCtx) {
    let parts = selected_parts(s);
    run_part_plan(s, &parts);
}

/// Whether single parts can be planned here.
pub(crate) fn can_plan_parts(s: &AppState) -> Availability {
    can_plan_features(s, false)?;
    if s.cam.is_plasma() || s.cam.rotary_mount.is_some() {
        Err(t!("commands.why.part_plan_table"))
    } else {
        Ok(())
    }
}
fn can_plan_selected_parts(s: &AppState, _: bool) -> Availability {
    can_plan_parts(s)?;
    if selected_parts(s).is_empty() { Err(t!("commands.why.select_part")) } else { Ok(()) }
}

fn start_auto_plan(s: &mut AppState) {
    if s.cam.is_plasma() {
        s.status = plan_plasma(s, false);
        return;
    }
    if s.async_plan {
        s.plan_requested = true;
        return;
    }
    if let Some(prep) = auto_plan_prepare(s) {
        let done = prep.job.run(None);
        auto_plan_finish(s, prep.before, &prep.tools, done, &prep.parts);
    }
}

/// Plasma machine (accepted 2026-12-11): the plan is one plasma cutting per
/// plate, with the torch of the tool table (made or set to the kerf of the
/// active cut chart line).
/// The plasma torch in the library, sized to the active material (kerf,
/// arc through the sheet), and the session's tools refreshed — the torch is
/// shown.
pub(crate) fn ensure_torch(s: &mut AppState) -> Result<u32, String> {
    use crate::cam::tool::ToolKind;
    use crate::cam::tool_library::LASER_ENGRAVER;
    // The nozzle stands over the part's own thickness, whatever sheet the
    // material is for.
    let tube = s.document.as_ref().and_then(|d| s.cam.plasma_tube(&s.scene, d));
    s.cam.tool_library.machine.cutter_mut().part_thickness = match tube {
        Some(t) => t.wall(),
        None => plate_thicknesses(s).into_iter().reduce(f64::max),
    };
    let name = s.cam.tool_library.torch_name();
    let settings = s.cam.tool_library.machine.cutter().clone();
    let kerf = settings.material().map_or(1.0, |m| m.kerf);
    let lib = &mut s.cam.tool_library;
    let existing = lib.tools.iter().find(|t| t.kind == ToolKind::PlasmaTorch && t.product_id != LASER_ENGRAVER).cloned();
    let number = existing
        .as_ref()
        .map(|t| t.number)
        .or_else(|| (181..=199).find(|n| lib.find(*n).is_none()))
        .unwrap_or(199);
    let mut torch = existing.unwrap_or_else(|| crate::cam::tool_library::plasma_torch(number, kerf));
    // The tool is the arc: as wide as the kerf, from the nozzle through the sheet.
    let arc = settings.arc_length();
    // The shipped name follows the process, one of the user's own stays.
    let shipped = [false, true].map(|l| crate::i18n::with_laser(l, || t!("tool.kind.plasma_torch")));
    let renamed = torch.name != name && shipped.contains(&torch.name.as_str());
    let stale = renamed || (torch.diameter - kerf).abs() > 1e-9 || (torch.flute_length - arc).abs() > 1e-9;
    if stale || lib.find(number).is_none() {
        if renamed {
            torch.name = name.into();
        }
        torch.diameter = kerf;
        torch.flute_length = arc;
        torch.overall_length = arc;
        lib.upsert(torch)?;
        let _ = s.cam.save_tool_library();
    }
    if s.cam.is_laser() {
        ensure_engraver(s)?;
    }
    s.cam.sync_tools_from_library(&mut s.scene).map_err(|e| t!("commands.tool_table_error", e = e))?;
    s.meshes_dirty = true;
    Ok(number)
}

/// The laser head as the tool that engraves: as wide as the line, its nozzle
/// at the engraving's height over the surface. Returns its number.
fn ensure_engraver(s: &mut AppState) -> Result<u32, String> {
    use crate::cam::tool_library::LASER_ENGRAVER;
    let e = s.cam.tool_library.machine.laser.material().and_then(|m| m.laser).unwrap_or_default().engrave;
    let lib = &mut s.cam.tool_library;
    let existing = lib.tools.iter().find(|t| t.product_id == LASER_ENGRAVER).cloned();
    let number = existing.as_ref().map(|t| t.number).or_else(|| (182..=199).find(|n| lib.find(*n).is_none())).ok_or_else(|| t!("plasma.no_free_number").to_string())?;
    let length = e.height + crate::cam::plasma::ENGRAVE_DEPTH_MM;
    let fits = |t: &crate::cam::tool_library::LibraryTool| (t.diameter - e.width).abs() < 1e-9 && (t.flute_length - length).abs() < 1e-9;
    if !existing.as_ref().is_some_and(fits) {
        let mut head = existing.unwrap_or_else(|| crate::cam::tool_library::LibraryTool {
            name: t!("plasma.engraver").into(),
            product_id: LASER_ENGRAVER.into(),
            ..crate::cam::tool_library::plasma_torch(number, e.width)
        });
        (head.diameter, head.flute_length, head.overall_length) = (e.width, length, length);
        lib.upsert(head)?;
        let _ = s.cam.save_tool_library();
    }
    Ok(number)
}

/// Thickness of each body of the model, lying as a plate [mm].
fn plate_thicknesses(s: &AppState) -> Vec<f64> {
    s.scene
        .part_body_ids()
        .into_iter()
        .filter_map(|id| crate::cam::CamSession::union_cad_aabb(&s.scene, &[id]))
        .map(|b| b.size().z)
        .filter(|z| *z > 1e-6)
        .collect()
}

/// Under the laser the drawings laid on are engraved before the cuts;
/// `only_engrave`: nothing but those.
fn plan_plasma(s: &mut AppState, mut only_engrave: bool) -> String {
    let settings = s.cam.tool_library.machine.cutter().clone();
    let Some(m) = settings.material().cloned() else {
        return t!("plasma.no_material").into();
    };
    let number = match ensure_torch(s) {
        Ok(n) => n,
        Err(e) => return e,
    };
    // One plasma cutting per body: on its outer contour, else any feature.
    let mut bodies: Vec<crate::scene::object_id::BodyId> = Vec::new();
    let other = s.scene.unmachined_bodies();
    for f in &s.cam_engine.features {
        if !bodies.contains(&f.body_id) && !other.contains(&f.body_id) {
            bodies.push(f.body_id);
        }
    }
    let targets: Vec<(crate::scene::object_id::BodyId, crate::scene::object_id::FeatureId)> = bodies
        .iter()
        .filter_map(|b| {
            let of_body = || s.cam_engine.features.iter().filter(|f| f.body_id == *b && !f.picked);
            of_body().find(|f| f.is_outer_part_contour()).or_else(|| of_body().next()).map(|f| (*b, f.id))
        })
        .collect();
    if targets.is_empty() {
        return t!("plasma.no_part").into();
    }
    // The drawings and texts laid on, engraved first: the part still hangs in
    // the sheet. With: wound round a tube or a bar.
    let engravings: Vec<(crate::scene::object_id::FeatureId, String, bool)> = if s.cam.is_laser() {
        s.cam_engine
            .features
            .iter()
            .filter(|f| f.enabled && (f.kind == crate::cam::FeatureKind::Engraving || f.wrap.is_some()) && crate::cam::engrave_template::is_template(f))
            .map(|f| (f.id, f.drawn.as_ref().map_or_else(|| f.name.clone(), |d| d.name.clone()), f.wrap.is_some()))
            .collect()
    } else {
        Vec::new()
    };
    if s.cam.rotary_mount.is_none() && engravings.iter().any(|e| e.2) {
        return t!("drawing.laser_clamp_first").into();
    }
    // One plasma cutting per contour (accepted 2026-12-13), in cutting
    // order, each to switch off on its own; a body whose contours cannot be
    // read: one cutting of all of them.
    let tube = match (s.cam.rotary_mount, s.document.as_ref()) {
        (Some(_), Some(d)) => match s.cam.plasma_tube(&s.scene, d) {
            Some(t) => Some(t),
            // A solid bar: nothing to cut, but the laser engraves round it.
            None if s.cam.is_laser() && engravings.iter().any(|e| e.2) => {
                only_engrave = true;
                None
            }
            // Clamped, but nothing the torch can cut there.
            None => return t!("plasma.not_a_tube").into(),
        },
        _ => None,
    };
    let breps = crate::cam::session::body_breps(s.document.as_ref(), &s.scene);
    let mut planned: Vec<(crate::scene::object_id::FeatureId, Option<crate::cam::plasma::ContourItem>)> = Vec::new();
    for (b, fid) in &targets {
        match breps.map.get(b).map(|p| crate::cam::plasma::contour_items(p, tube.as_ref())) {
            Some(Ok(items)) if !items.is_empty() => planned.extend(items.into_iter().map(|i| (*fid, Some(i)))),
            _ => planned.push((*fid, None)),
        }
    }
    // A part nested in another's opening before that opening.
    let body_of = |f: &crate::scene::object_id::FeatureId| targets.iter().position(|t| t.1 == *f).unwrap_or(0);
    let mut plates: Vec<Vec<crate::cam::plasma::PlateContour>> = Vec::new();
    if tube.is_none() && targets.len() > 1 {
        plates = targets.iter().map(|(b, _)| breps.map.get(b).map(|p| crate::cam::plasma::plate_of(p)).unwrap_or_default()).collect();
        let depth = crate::cam::plasma::opening_depths(&plates);
        planned.sort_by_key(|(f, _)| std::cmp::Reverse(depth[body_of(f)]));
    }
    drop(breps);
    // Faces picked: only the contours they bound (the nearest one each); a
    // plate's top or underside stands for the whole plate (a rubber band
    // round it picks that face, its outer walls are hardly seen).
    let mut note: Option<String> = None;
    let faces = picked_faces_world(s);
    if !faces.is_empty() {
        const TOL: f64 = 1.0;
        let all = planned.iter().filter(|p| p.1.is_some()).count();
        let mut keep = vec![false; planned.len()];
        for (body, c, n) in &faces {
            if tube.is_none() {
                let target = targets.iter().find(|t| t.0 == *body).map(|t| t.1);
                let of_plate = |p: &(crate::scene::object_id::FeatureId, Option<crate::cam::plasma::ContourItem>)| Some(p.0) == target;
                if planned.iter().any(|p| of_plate(p) && p.1.as_ref().is_some_and(|i| i.is_plate_face(*c, *n))) {
                    for (k, p) in planned.iter().enumerate() {
                        keep[k] |= of_plate(p);
                    }
                    continue;
                }
            }
            let best = planned
                .iter()
                .enumerate()
                .filter_map(|(k, (_, it))| it.as_ref()?.face_distance(*c, *n).filter(|d| *d <= TOL).map(|d| (k, d)))
                .min_by(|a, b| a.1.total_cmp(&b.1));
            if let Some((k, _)) = best {
                keep[k] = true;
            }
        }
        let n = keep.iter().filter(|k| **k).count();
        if n == 0 {
            note = Some(t!("plasma.selection_no_contour").into());
        } else {
            let mut k = keep.into_iter();
            planned.retain(|_| k.next().unwrap_or(false));
            note = Some(t!("plasma.selection_planned", n = n, all = all).into());
        }
    }
    if only_engrave {
        if engravings.is_empty() {
            return t!("plasma.nothing_to_engrave").into();
        }
        planned.clear();
    }
    // Plates a kerf apart share their cuts: the openings of all of them, then
    // one cutting round and between them.
    if plates.len() > 1 && settings.copies <= 1 {
        let groups = crate::cam::shared_cuts::groups(&plates, m.kerf);
        let mut rest = std::mem::take(&mut planned);
        while !rest.is_empty() {
            let g = groups.of[body_of(&rest[0].0)];
            let n = groups.of.iter().filter(|x| **x == g).count();
            if n < 2 {
                planned.push(rest.remove(0));
                continue;
            }
            let (mine, other): (Vec<_>, Vec<_>) = rest.into_iter().partition(|p| groups.of[body_of(&p.0)] == g);
            rest = other;
            let (holes, outlines): (Vec<_>, Vec<_>) = mine.into_iter().partition(|p| p.1.as_ref().is_some_and(|i| i.key.hole));
            planned.extend(holes);
            if let Some((f, mut item)) = outlines.into_iter().next() {
                if let Some(i) = item.as_mut() {
                    i.label = t!("plasma.contour_group", n = n).into();
                }
                planned.push((f, item));
            }
        }
    }
    // Copies: the stock (the sheet) covers them all, with room for the leads.
    if settings.copies > 1 {
        if let Some(part) = stock_aabb_from_model(s) {
            let size = glam::DVec2::new(part.size().x, part.size().y);
            let gap = if settings.common_cut { m.kerf } else { settings.web.max(m.kerf) };
            let g = crate::cam::plasma::NestGrid::for_copies(settings.copies as usize, size, gap);
            let extent = glam::DVec2::new(g.cols as f64 * g.pitch.x - gap, g.rows as f64 * g.pitch.y - gap);
            let margin = settings.lead_in.max(0.0) + m.kerf + 5.0;
            let sheet = Aabb {
                min: part.min - glam::DVec3::new(margin, margin, 0.0),
                max: glam::DVec3::new(part.min.x + extent.x + margin, part.min.y + extent.y + margin, part.max.z),
            };
            let old = s.cam.stock.clone();
            if s.cam.set_stock_from_aabb(&mut s.scene, sheet, 0.0).is_ok() {
                s.stock_origin = None;
                stock_changed(s, old);
            }
        }
    }
    s.cam_engine.clear_plan();
    let frame = *s.cam_engine.wcs.frame(crate::cam::wcs::WcsSlot::G54);
    let setup = s.cam_engine.add_setup(crate::cam::OperationKind::PlasmaCutting.label(), frame);
    let tool = crate::scene::object_id::ToolId(number as u64);
    if !engravings.is_empty() {
        let engraver = match ensure_engraver(s) {
            Ok(n) => crate::scene::object_id::ToolId(n as u64),
            Err(e) => return e,
        };
        let feed = m.engraving().feed;
        for (fid, name, _) in &engravings {
            let id = s.cam_engine.add_operation(*fid, crate::cam::OperationKind::PlasmaCutting, Some(engraver), Some(setup));
            if let Some(op) = s.cam_engine.operation_mut(id) {
                op.feed_rate = feed;
                op.spindle_rpm = 0.0;
                op.laser_engrave = true;
                // (They tell of a cut through the plate.)
                op.strategy_notes.clear();
                op.name = t!("plasma.engrave_op", what = name).into();
            }
        }
    }
    for (fid, item) in &planned {
        let id = s.cam_engine.add_operation(*fid, crate::cam::OperationKind::PlasmaCutting, Some(tool), Some(setup));
        if let Some(op) = s.cam_engine.operation_mut(id) {
            op.feed_rate = m.feed;
            op.spindle_rpm = 0.0;
            if let Some(it) = item {
                op.name = t!("plasma.op_name", what = it.label.clone()).into();
                op.plasma_contour = Some(it.key);
                if it.key.tube {
                    // Judged by its contour, not by the feature it is bound to.
                    op.strategy_notes.clear();
                }
            }
        }
    }
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
    s.cam_engine.validate_all(&tools, s.cam.stock.as_ref(), body_bb.as_ref());
    let mut msg: String = if s.cam.rotary_mount.is_some() {
        t!("plasma.planned_tube", material = m.name.clone(), kerf = format!("{:.2}", m.kerf)).into()
    } else {
        t!("plasma.planned", n = targets.len(), material = m.name.clone(), kerf = format!("{:.2}", m.kerf)).into()
    };
    if only_engrave {
        msg = t!("plasma.engraving_planned", material = m.name.clone()).into();
    } else {
        msg.push_str(&format!(" · {}", t!("plasma.cuts_planned", n = planned.len())));
    }
    if !engravings.is_empty() {
        msg.push_str(&format!(" · {}", t!("plasma.engravings_planned", n = engravings.len())));
    }
    if let Some(n) = note {
        msg.push_str(&format!(" · {n}"));
    }
    // The thickness says nothing about an engraving.
    let warnings = if only_engrave { Vec::new() } else { plasma_chart_warnings(s, &settings, &plates) };
    if !warnings.is_empty() {
        msg.push_str(&format!(" · ⚠ {}", plasma_chart_notice(s, warnings)));
    }
    msg
}

/// The warnings in the notice window, with what follows from them: no paths.
/// Returns the line for the status.
fn plasma_chart_notice(s: &mut AppState, mut warnings: Vec<String>) -> String {
    warnings.push(t!("plasma.chart_no_paths").into());
    s.show_notice(t!("plasma.chart_title"), warnings.join("\n\n"));
    t!("plasma.chart_status").into()
}

/// No program while the cut chart does not fit: also for paths made before
/// the line was changed, or loaded with a project.
fn plasma_export_fits(s: &AppState) -> Result<(), String> {
    let mut refused = plasma_paths_refused(s);
    if refused.is_empty() {
        return Ok(());
    }
    refused.push(t!("plasma.chart_no_program").into());
    Err(refused.join("\n\n"))
}

/// Why no plasma path may be made now (the cut chart line is for another
/// thickness, the sheet was laid out for another kerf).
fn plasma_paths_refused(s: &AppState) -> Vec<String> {
    // Nothing but engravings: the sheet's thickness does not matter.
    if s.cam.is_laser() && cutter_parts(s, false) == [true] {
        return Vec::new();
    }
    let settings = s.cam.tool_library.machine.cutter();
    let mut plates = Vec::new();
    if let Some(doc) = s.document.as_ref().filter(|d| d.bodies.len() > 1 && s.cam.rotary_mount.is_none()) {
        let breps = crate::cam::session::body_breps(Some(doc), &s.scene);
        let other = s.scene.unmachined_bodies();
        plates = doc.bodies.iter().filter(|b| !other.contains(&b.id)).filter_map(|b| breps.map.get(&b.id)).map(|p| crate::cam::plasma::plate_of(p)).collect();
    }
    plasma_chart_warnings(s, settings, &plates)
}

/// What does not fit the active cut chart line: the part's thickness, and a
/// sheet laid out for another kerf.
fn plasma_chart_warnings(
    s: &AppState,
    settings: &crate::cam::plasma::PlasmaSettings,
    plates: &[Vec<crate::cam::plasma::PlateContour>],
) -> Vec<String> {
    let mut out = Vec::new();
    let Some(m) = settings.material() else { return out };
    let tube = s.document.as_ref().and_then(|d| s.cam.plasma_tube(&s.scene, d));
    let thick = match tube {
        Some(t) => t.round.map(|r| r.wall).into_iter().chain(t.sides.iter().map(|x| x.wall)).collect(),
        None => plate_thicknesses(s),
    };
    if let Some(mut w) = thick.into_iter().find_map(|t| settings.thickness_warning(t)) {
        if plates.len() > 1 {
            w.push(' ');
            w.push_str(&t!("plasma.chart_line_nest_again"));
        }
        out.push(w);
    }
    // The kerf of the layout, known while the sheet is loaded from it; else
    // only plates too close for the kerf show it.
    let laid_out = s.sheet_kerf.as_ref().filter(|(p, _)| s.last_path.as_ref() == Some(p)).map(|k| k.1);
    match laid_out {
        Some(k) if plates.len() > 1 && (k - m.kerf).abs() > 1e-6 => {
            out.push(t!("plasma.nested_for_kerf", was = format!("{k:.2}"), now = format!("{:.2}", m.kerf)).into());
        }
        Some(_) => {}
        None if plates.len() > 1 && settings.copies <= 1 => {
            out.extend((0..plates.len()).find_map(|i| crate::cam::shared_cuts::group_of(plates, i, settings, m).err()));
        }
        None => {}
    }
    out
}

/// The picked faces (clicked, or of the picked features) in the world:
/// body, centre and normal.
fn picked_faces_world(s: &AppState) -> Vec<(crate::scene::object_id::BodyId, glam::DVec3, glam::DVec3)> {
    let Some(doc) = s.document.as_ref() else { return Vec::new() };
    let mut ids = s.cam_engine.selected_face_ids.clone();
    // A marked feature with faces of its own picked (the rubber band's side
    // of a hole through both walls of a tube): those only.
    // The marked features: the multi selection while it holds the primary
    // (left behind without it, it is no pick any more).
    let e = &s.cam_engine;
    let marked: &[crate::scene::object_id::FeatureId] =
        if e.selected_feature.is_some_and(|p| e.selected_features.contains(&p)) { &e.selected_features } else { &[] };
    for fid in marked {
        if let Some(f) = s.cam_engine.feature(*fid) {
            if !f.face_ids.iter().any(|id| s.cam_engine.selected_face_ids.contains(id)) {
                ids.extend(f.face_ids.iter().copied());
            }
        }
    }
    let mut out = Vec::new();
    for b in &doc.bodies {
        let w = s
            .scene
            .objects
            .iter()
            .find(|o| o.cad_body_id == Some(b.id))
            .and_then(|o| s.scene.world_matrix(o.id))
            .unwrap_or(glam::DMat4::IDENTITY);
        for f in b.faces.iter().filter(|f| ids.contains(&f.id)) {
            // A cylinder's centre is on its axis: a point on the face instead.
            let at = match (f.cylinder_axis, f.cylinder_radius) {
                (Some(a), Some(r)) => {
                    let a = a.normalize_or_zero();
                    let radial = (f.normal - a * f.normal.dot(a)).normalize_or_zero();
                    f.center + radial * r
                }
                _ => f.center,
            };
            out.push((b.id, w.transform_point3(at), w.transform_vector3(f.normal)));
        }
    }
    out
}

/// An auto plan made ready on the main thread: the job for the worker, the
/// operations before, the tools, and the B-Rep files the job reads (kept
/// alive until it is done).
pub(crate) struct AutoPlanPrep {
    pub job: crate::cam::engine::AutoPlanJob,
    pub before: Vec<crate::scene::object_id::OperationId>,
    pub tools: Vec<crate::cam::tool::CuttingToolSpec>,
    pub breps: crate::cam::session::BodyBreps,
    /// Only these parts (none: all).
    pub parts: Vec<crate::scene::object_id::BodyId>,
}

/// Tool table and B-Rep for the planner; `None` with the reason in the status.
pub(crate) fn auto_plan_prepare(s: &mut AppState) -> Option<AutoPlanPrep> {
    let parts = std::mem::take(&mut s.plan_parts);
    // A plasma cutter is planned by `plan_plasma`, never by the milling planner.
    if s.cam.is_plasma() {
        s.status = plan_plasma(s, false);
        return None;
    }
    // Auto-Plan selects from the persistent tool table (library).
    if let Err(e) = s.cam.sync_tools_from_library(&mut s.scene) {
        s.status = t!("commands.tool_table_error", e = e);
        return None;
    }
    s.meshes_dirty = true;
    if s.cam.tools.is_empty() {
        s.status = t!("commands.no_tools_in_table").into();
        return None;
    }
    let tools = s.cam.tools_at_hand();
    if tools.is_empty() {
        s.status = t!("commands.no_own_tools").into();
        return None;
    }
    // (Also in a project saved before they were set when clamping.)
    crate::app::part_pose::set_tube_holes(s);
    let before = op_ids(s);
    let breps = crate::cam::session::body_breps(s.document.as_ref(), &s.scene);
    s.cam_engine.center_drill_first = s.cam.tool_library.machine.center_drill_first;
    s.cam_engine.outer_contour_order = s.cam.tool_library.machine.outer_contour_order;
    s.cam_engine.unmachined = s.scene.unmachined_bodies();
    let mut job = s.cam_engine.auto_plan_job(
        &tools,
        s.cam.wcs_origin,
        s.cam.stock.as_ref(),
        (!breps.map.is_empty()).then_some(&breps.map),
    );
    // A turned part on the rotary axis: what lies on its profile is cut by
    // Profil drehfräsen, not as pockets, grooves or free forms.
    if let Some(t) = turned_for_auto_plan(s) {
        job.leave_out(|f| on_profile(f, &t));
    }
    // A relief clamped on the rotary axis: all round by Rundum 3D, not
    // from above.
    if round_mesh_for_auto_plan(s) {
        job.leave_out(crate::cam::feature_recognition::freeform::is_relief);
    }
    // A round tube on the rotary axis: its bore is no groove and the edges
    // of a window in its wall are no faces to mill (the whole side of the
    // tube was faced down to them).
    let wall = crate::app::part_pose::tube_wall_faces(s);
    // The windows are planned after the others ([`auto_plan_take`]).
    let all_of = |f: &crate::cam::feature::CamFeature, ids: &[crate::scene::object_id::FaceId]| !f.face_ids.is_empty() && f.face_ids.iter().all(|id| ids.contains(id));
    job.leave_out(|f| all_of(f, &wall.bore));
    // (A window beside the middle was a pocket with the bore as a wall.)
    let around: Vec<_> = wall.rims.iter().chain(&wall.bore).copied().collect();
    job.leave_out(|f| f.kind != crate::cam::FeatureKind::Hole && all_of(f, &around));
    job.leave_out(|f| f.is_tube_window());
    // A later clamping (2026-12-23): what the clampings before finished is
    // not planned again, what they milled and left stock on is planned as
    // a rest with smaller tools, nothing the spindle cannot reach as the
    // part lies now.
    if s.later_clamping() {
        let (done, rest) = s.later_clamping_plan();
        job.leave_out(|f| done.contains(&f.id));
        job.reachable_only();
        job.rest_of_earlier(rest);
    }
    if !parts.is_empty() {
        job.only_parts(&parts);
    }
    Some(AutoPlanPrep { job, before, tools, breps, parts })
}

/// Share of the part's length with curved turned faces from which the auto
/// plan turns its profile (Profil drehfräsen) instead of clearing a mantle.
const TURNED_SHARE: f64 = 0.25;

/// The part clamped on the rotary axis whose outside is mostly a curved
/// turned profile (a baluster, not a shaft of cylinders).
fn turned_for_auto_plan(s: &AppState) -> Option<crate::app::part_pose::TurnedPart> {
    use crate::cam::machine_kinematics::RotaryConfig;
    let kin = &s.cam_engine.machine_kinematics;
    if !matches!(kin.rotary, RotaryConfig::Configured(_)) || kin.part_off_axis || s.cam.rotary_mount.is_none() || s.cam.stock.is_none() {
        return None;
    }
    crate::app::part_pose::turned_part(s).ok().filter(|t| t.curved > TURNED_SHARE)
}

/// An STL relief clamped on the rotary axis (Rundum 3D in the auto plan).
fn round_mesh_for_auto_plan(s: &AppState) -> bool {
    use crate::cam::machine_kinematics::RotaryConfig;
    let kin = &s.cam_engine.machine_kinematics;
    matches!(kin.rotary, RotaryConfig::Configured(_))
        && !kin.part_off_axis
        && s.cam.rotary_mount.is_some()
        && s.cam.stock.is_some()
        && s.document.as_ref().is_some_and(|d| d.bodies.iter().any(|b| b.relief.is_some()))
}

/// The feature lies on the turned profile: faces on it, and else only
/// shoulders square to the axis (a ring groove's walls).
fn on_profile(f: &crate::cam::feature::CamFeature, t: &crate::app::part_pose::TurnedPart) -> bool {
    f.face_ids.iter().any(|id| t.on_envelope.contains(id)) && f.face_ids.iter().all(|id| t.on_envelope.contains(id) || t.square.contains(id))
}

/// Wrapped features (grooves and pockets in a shaft's mantle) the auto plan
/// left out: planned with Abwickeln when the part is clamped on the rotary
/// axis, else a hint to clamp it first. The stock over the shaft comes off
/// before them, also where there are none ([`plan_shaft_mantle`]).
fn plan_wrapped_features(
    s: &mut AppState,
    tools: &[crate::cam::tool::CuttingToolSpec],
    turned: Option<&crate::app::part_pose::TurnedPart>,
    parts: &[crate::scene::object_id::BodyId],
) -> Option<String> {
    use crate::cam::machine_kinematics::RotaryConfig;
    let eng = &s.cam_engine;
    let wrapped: Vec<_> = eng
        .features
        .iter()
        .filter(|f| f.kind == crate::cam::FeatureKind::Wrapped)
        .filter(|f| turned.is_none_or(|t| !on_profile(f, t)))
        .filter(|f| !eng.operations.iter().any(|o| o.feature_id == f.id))
        .filter(|f| parts.is_empty() || parts.contains(&f.body_id))
        .map(|f| f.id)
        .collect();
    if wrapped.is_empty() {
        return if turned.is_some() || !parts.is_empty() { None } else { plan_shaft_mantle(s, tools) };
    }
    let kin = &eng.machine_kinematics;
    if !matches!(kin.rotary, RotaryConfig::Configured(_)) {
        return Some(t!("commands.wrap_needs_rotary", n = wrapped.len()).into());
    }
    if kin.part_off_axis {
        return Some(t!("commands.wrap_clamp_first", n = wrapped.len()).into());
    }
    // The stock over the shaft first (none there: nothing to say); a turned
    // profile has taken it off.
    let mantle = if turned.is_some() {
        None
    } else {
        match crate::app::part_pose::plan_mantles(s, tools) {
            Ok(m) => Some(m),
            Err(e) if e == t!("mantle.no_stock") => None,
            Err(e) => Some(format!("{}: {e}", crate::cam::OperationKind::MantleClearing.label())),
        }
    };
    let breps = crate::cam::session::body_breps(s.document.as_ref(), &s.scene);
    s.cam_engine.chuck_outline = s.cam.chuck_outline(&s.scene);
    // Lettering with V flanks: V-Carving abgewickelt (cleared to its
    // floor the flanks would go), the rest Abwickeln.
    let flanked = |id: &crate::scene::object_id::FeatureId| {
        s.cam_engine.feature(*id).and_then(|f| f.wrap.as_ref()).is_some_and(|w| w.flanks)
    };
    // A drawing wound round it: along its lines, areas V-carved where there
    // is a pointed tool (as on a flat part).
    let pointed = tools.iter().any(|t| t.engraving_cone().is_some_and(|c| c.1 > 1e-6));
    let laid = |id: &crate::scene::object_id::FeatureId| s.cam_engine.feature(*id).filter(|f| crate::cam::engrave_template::is_template(f));
    let (lines, rest): (Vec<_>, Vec<_>) = wrapped.iter().copied().partition(|id| laid(id).is_some_and(|f| f.follow_lines));
    let (v, walls): (Vec<_>, Vec<_>) = rest.into_iter().partition(|id| flanked(id) || (pointed && laid(id).is_some()));
    let mut msgs = Vec::new();
    for (ids, kind) in [(walls, crate::cam::OperationKind::Wrapping), (v, crate::cam::OperationKind::WrappedVCarving), (lines, crate::cam::OperationKind::WrappedEngraving)] {
        if !ids.is_empty() {
            msgs.push(s.cam_engine.run_scoped_plan_ex(
                tools,
                s.cam.wcs_origin,
                s.cam.stock.as_ref(),
                &ids,
                kind,
                (!breps.map.is_empty()).then_some(&breps.map),
            ));
        }
    }
    let msg = msgs.join(" · ");
    Some(match mantle {
        Some(m) => format!("{m} · {msg}"),
        None => msg,
    })
}

/// A shaft without wrapped features (plain, drilled, engraved from several
/// rotary positions): the stock over it taken off first, or a hint to clamp
/// it on the rotary axis. `None`: no shaft, no stock over it, nothing to say.
fn plan_shaft_mantle(s: &mut AppState, tools: &[crate::cam::tool::CuttingToolSpec]) -> Option<String> {
    use crate::cam::machine_kinematics::RotaryConfig;
    let kin = &s.cam_engine.machine_kinematics;
    // A relief goes all round by Rundum 3D; the stock of a later clamping is
    // the rest of the one before, its mantle is cut.
    if !matches!(kin.rotary, RotaryConfig::Configured(_)) || round_mesh_for_auto_plan(s) || s.later_clamping() {
        return None;
    }
    let off_axis = kin.part_off_axis;
    let over = crate::app::part_pose::stock_over_shaft(s);
    // A mantle planned before goes with the stock it was for.
    let before = s.cam_engine.features.iter().any(|f| f.kind == crate::cam::FeatureKind::Mantle);
    if !over && !before {
        return None;
    }
    if off_axis {
        return over.then(|| t!("commands.mantle_clamp_first").into());
    }
    match crate::app::part_pose::plan_mantles(s, tools) {
        Ok(m) => Some(m),
        Err(_) if !over => None,
        Err(e) if e == t!("mantle.no_stock") => None,
        Err(e) => Some(format!("{}: {e}", crate::cam::OperationKind::MantleClearing.label())),
    }
}

/// Take the plan: cutting values of the new operations, feasibility, status.
pub(crate) fn auto_plan_finish(
    s: &mut AppState,
    before: Vec<crate::scene::object_id::OperationId>,
    tools: &[crate::cam::tool::CuttingToolSpec],
    done: crate::cam::engine::AutoPlanDone,
    parts: &[crate::scene::object_id::BodyId],
) {
    s.undoable(crate::i18n::tr("cmd.plan.auto.label"), |s| auto_plan_take(s, before, tools, done, parts));
}

fn auto_plan_take(
    s: &mut AppState,
    before: Vec<crate::scene::object_id::OperationId>,
    tools: &[crate::cam::tool::CuttingToolSpec],
    done: crate::cam::engine::AutoPlanDone,
    parts: &[crate::scene::object_id::BodyId],
) {
    let order = s.cam_engine.operation_order.clone();
    let mut msg = s.cam_engine.apply_auto_plan(done);
    let turned = turned_for_auto_plan(s);
    // Nothing over the mantle and only lettering in it: no Rundum 3D, the
    // lettering's own operations cut all there is (looked at below).
    let round_mesh = round_mesh_for_auto_plan(s);
    let lettering_only = round_mesh && crate::app::part_pose::only_lettering_to_cut(s);
    if round_mesh && !lettering_only {
        msg = match crate::app::part_pose::plan_round_mesh(s, tools) {
            Ok(m) => format!("{msg} · {m}"),
            Err(e) => format!("{msg} · {}: {e}", crate::cam::OperationKind::RotaryMesh.label()),
        };
    }
    if turned.is_some() {
        msg = match crate::app::part_pose::plan_turning(s, tools) {
            Ok(m) => format!("{msg} · {m}"),
            Err(e) => format!("{msg} · {}: {e}", crate::cam::OperationKind::ProfileTurning.label()),
        };
    }
    if let Some(m) = plan_wrapped_features(s, tools, turned.as_ref(), parts) {
        msg = format!("{msg} · {m}");
    }
    // The windows of a round tube. What an earlier clamping milled of them is
    // not known here.
    if parts.is_empty() && s.cam.rotary_mount.is_some() {
        if s.later_clamping() {
            if !crate::app::part_pose::tube_wall_faces(s).rims.is_empty() {
                msg = format!("{msg} · {}", t!("tube_window.first_clamping"));
            }
        } else if let Some(m) = crate::app::part_pose::plan_tube_windows(s, tools) {
            msg = format!("{msg} · {m}");
        }
    }
    // A round tube's shaped end; a straight one only by its tile.
    if parts.is_empty() {
        s.cam_engine.drop_tube_end();
        if crate::app::part_pose::shaped_tube_end(s) {
            msg = match crate::app::part_pose::plan_tube_end(s, tools) {
                Ok(m) => format!("{msg} · {m}"),
                Err(e) => format!("{msg} · {}: {e}", crate::cam::OperationKind::TubeEnd.label()),
            };
        }
    }
    if lettering_only {
        let eng = &s.cam_engine;
        let planned = |f: &crate::cam::feature::CamFeature| eng.operations.iter().any(|o| o.enabled && o.feature_id == f.id);
        if eng.features.iter().filter(|f| f.kind == crate::cam::FeatureKind::Wrapped).all(planned) {
            s.cam_engine.drop_round_mesh();
            msg = format!("{msg} · {}", t!("round_mesh.only_lettering"));
        } else {
            // Lettering without an operation: Rundum 3D as ever.
            msg = match crate::app::part_pose::plan_round_mesh(s, tools) {
                Ok(m) => format!("{msg} · {m}"),
                Err(e) => format!("{msg} · {}: {e}", crate::cam::OperationKind::RotaryMesh.label()),
            };
        }
    }
    apply_formula_cuts_to_new(s, &before);
    // One part planned: from the first change on the others start from other
    // material. What comes before keeps its path and what that path said.
    let mut kept = Vec::new();
    if !parts.is_empty() {
        let new = &s.cam_engine.operation_order;
        let first = order.iter().zip(new).position(|(a, b)| a != b).unwrap_or(order.len().min(new.len()));
        let n = s.invalidate_from(first);
        if n > 0 {
            msg = format!("{msg} · {}", t!("commands.part_plan_outdated", n = n));
        }
        kept = s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).cloned().collect();
        let names: Vec<&str> = s.document.iter().flat_map(|d| &d.bodies).filter(|b| parts.contains(&b.id)).map(|b| b.name.as_str()).collect();
        msg = format!("{}: {msg}", names.join(", "));
    }
    let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
    // What stays may have a tool chosen by hand.
    let all: Vec<_> = s.cam.tools.values().cloned().collect();
    s.cam_engine.validate_all(&all, s.cam.stock.as_ref(), body_bb.as_ref());
    if s.cam.tool_library.numbers_at_hand().is_some() {
        msg = format!("{msg} · {}", t!("commands.own_tools_only", n = tools.len()));
    }
    if let Some(m) = work_material_said(s) {
        msg = format!("{msg} · {m}");
    }
    for k in kept {
        if let Some(o) = s.cam_engine.operation_mut(k.id) {
            (o.feasibility, o.feasibility_before_paths, o.strategy_notes) = (k.feasibility, k.feasibility_before_paths, k.strategy_notes);
        }
    }
    // Auto-Plan only creates ops; Bahnen emits visible paths.
    let n_ops = s.cam_engine.operations.len();
    let n_paths = s.cam.toolpaths.len();
    s.status = if n_ops == 0 && s.later_clamping() {
        t!("clamping.nothing_left").into()
    } else if n_ops == 0 {
        t!("commands.plan_no_ops", msg = msg)
    } else if n_paths == 0 {
        t!("commands.plan_no_paths", msg = msg)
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
    s.status = t!("commands.feasibility", ok = ok, lim = lim, bad = bad);
}
fn r_turn_over(s: &mut AppState, _: &mut CommandCtx) {
    if let Err(e) = s.turn_over_clamping() {
        s.status = e;
    }
}
fn r_add_clamping(s: &mut AppState, _: &mut CommandCtx) {
    if let Err(e) = s.add_clamping() {
        s.status = e;
    }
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
        .add_setup(t!("commands.setup_name", n = s.cam_engine.setups.len() + 1), frame);
    s.cam_engine.activate_setup_wcs(id);
    s.cam.wcs_origin = frame.origin;
    s.status = t!("commands.setup_added", id = id.0);
}
fn r_plan_toolpaths(s: &mut AppState, _: &mut CommandCtx) {
    request_toolpaths(s, None);
}

/// Paths of the plan, or (`only`) of that one operation (browser „Bahnen
/// erzeugen“: the operations before it only for the rest material).
pub(crate) fn request_toolpaths(s: &mut AppState, only: Option<crate::scene::object_id::OperationId>) {
    if s.cam.is_plasma() {
        if let Err(e) = ensure_torch(s) {
            s.status = e;
            return;
        }
        // No cut with the values for another sheet: no paths, and those
        // from before are outdated.
        let refused = plasma_paths_refused(s);
        if !refused.is_empty() {
            for id in s.cam_engine.operations.iter().map(|o| o.id).collect::<Vec<_>>() {
                s.invalidate_path(id);
            }
            s.status = plasma_chart_notice(s, refused);
            return;
        }
    }
    // In the app: a tool that does not fit is asked about first.
    if s.async_plan {
        let ops = tools_to_ask(s, only);
        if !ops.is_empty() {
            s.tool_question = Some(crate::app::state::ToolQuestion { ops, only });
            return;
        }
    }
    start_toolpaths(s, only);
}

/// Active operations among the paths asked for whose tool does not fit the
/// feature but could cut it otherwise, not yet accepted.
pub(crate) fn tools_to_ask(
    s: &AppState,
    only: Option<crate::scene::object_id::OperationId>,
) -> Vec<crate::app::state::ToolQuestionOp> {
    use crate::cam::tool_anyway as ta;
    s.cam_engine
        .operations
        .iter()
        .filter(|o| o.enabled && only.is_none_or(|id| id == o.id))
        .filter_map(|o| {
            let tool = s.cam.tools.get(&o.tool_id?)?;
            let f = s.cam_engine.feature(o.feature_id)?;
            let r = ta::refusal(o, f, tool)?;
            let cut = r.cut.filter(|_| ta::accepted(o, f, tool).is_none())?;
            Some(crate::app::state::ToolQuestionOp { op: o.id, tool: tool.id, cut, why: r.why })
        })
        .collect()
}

/// The answer to [`crate::app::state::ToolQuestion`]: makes the paths.
pub(crate) fn answer_tool_question(s: &mut AppState, answer: crate::app::state::ToolAnswer) {
    use crate::app::state::ToolAnswer as A;
    let Some(q) = s.tool_question.take() else { return };
    match answer {
        A::Cancel => {
            s.status = t!("commands.tool_question_cancelled").into();
            return;
        }
        A::Without => {}
        A::Anyway => s.undoable(t!("undo.what.tool_anyway"), |s| {
            for a in &q.ops {
                if let Some(o) = s.cam_engine.operation_mut(a.op) {
                    o.tool_anyway = Some(crate::cam::tool_anyway::ToolAnyway { tool_id: a.tool, groove: a.cut.groove });
                }
            }
            // Checked again: they are limited now — neither impossible (that
            // would skip them) nor still as good as with the tool before.
            let tools: Vec<_> = s.cam.tools.values().cloned().collect();
            let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
            s.cam_engine.validate_all(&tools, s.cam.stock.as_ref(), body_bb.as_ref());
        }),
    }
    start_toolpaths(s, q.only);
}

fn start_toolpaths(s: &mut AppState, only: Option<crate::scene::object_id::OperationId>) {
    // On a worker thread with a progress card (`app::plan_progress`).
    if s.async_plan {
        s.paths_requested = true;
        s.paths_only = only;
        return;
    }
    let r = match only {
        Some(id) => s.cam.generate_toolpath_for(&mut s.cam_engine, &mut s.scene, s.document.as_ref(), id),
        None => s.cam.generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref()),
    };
    match r {
        Ok(msg) => {
            s.status = msg;
            s.meshes_dirty = true;
            // The Setup tab lists the operations with their paths.
            s.browser_tab = crate::app::state::BrowserTab::Setup;
        }
        Err(err) => s.status = t!("commands.toolpaths_failed", err = err),
    }
}
fn r_op_add(s: &mut AppState, _: &mut CommandCtx) {
    let Some(fid) = s.cam_engine.selected_feature else {
        s.status = t!("commands.select_feature").into();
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
    s.status = t!("commands.op_added", id = oid.0);
}
/// M55 — strategy tiles: auto plan for the marked features with this main
/// strategy (rough / finish / clearing added by the planner). Operations of
/// the marked features are replaced, the rest of the plan stays.
pub(crate) fn add_strategy_op(s: &mut AppState, kind: crate::cam::OperationKind) {
    let marked = s.cam_engine.marked_features();
    if marked.is_empty() {
        s.status = t!("commands.select_feature").into();
        return;
    }
    plan_strategy_for(s, kind, &marked);
}

/// Plans `kind` for `marked` as the strategy tile does (replacing their
/// operations by its rules). Returns the ids of the new operations.
/// What the plan took for the material of the stock, where the table tells
/// its tools apart by it: the operations whose tool is made for another one.
fn work_material_said(s: &AppState) -> Option<String> {
    use crate::cam::tool::WorkFit;
    let material = s.cam.library_material.label();
    if s.cam.tools.values().all(|t| t.work_fit == WorkFit::General) {
        return None;
    }
    let other = |o: &&crate::cam::operations::CamOperation| o.tool_id.and_then(|t| s.cam.tools.get(&t)).is_some_and(|t| t.work_fit == WorkFit::Other);
    Some(match s.cam_engine.operations.iter().filter(other).count() {
        0 => t!("commands.tools_for_material", material = material),
        n => t!("commands.tools_other_material", material = material, n = n),
    })
}

/// Tools for an operation asked for by hand, in turn: the own ones at hand
/// (with those the plan has already), then every own one. The standard table only
/// serves while there is no own tool.
fn tool_pools(s: &AppState) -> Vec<Vec<crate::cam::tool::CuttingToolSpec>> {
    let all: Vec<_> = s.cam.tools.values().cloned().collect();
    let mut own = s.cam.tools_at_hand();
    if own.is_empty() || own.len() == all.len() {
        return vec![all];
    }
    let planned = |t: &crate::cam::tool::CuttingToolSpec| s.cam_engine.operations.iter().any(|o| o.tool_id == Some(t.id));
    let more: Vec<_> = all.iter().filter(|t| planned(t) && !own.iter().any(|o| o.id == t.id)).cloned().collect();
    own.extend(more);
    vec![own, all]
}

/// `plan` with each of the [`tool_pools`] until one does it; else the last
/// reason.
fn with_tool_pools<T>(
    s: &mut AppState,
    plan: impl Fn(&mut AppState, &[crate::cam::tool::CuttingToolSpec]) -> Result<T, String>,
) -> Result<T, String> {
    let mut last = Err(t!("commands.no_tools_in_table").to_string());
    for pool in tool_pools(s) {
        last = plan(s, &pool);
        if last.is_ok() {
            break;
        }
    }
    last
}

pub(crate) fn plan_strategy_for(
    s: &mut AppState,
    kind: crate::cam::OperationKind,
    marked: &[crate::scene::object_id::FeatureId],
) -> Vec<crate::scene::object_id::OperationId> {
    if let Err(e) = s.cam.sync_tools_from_library(&mut s.scene) {
        s.status = t!("commands.tool_table_error", e = e);
        return Vec::new();
    }
    s.meshes_dirty = true;
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    if tools.is_empty() && kind != crate::cam::OperationKind::ThreeDFinishing {
        s.status = t!("commands.no_tools_in_table").into();
        return Vec::new();
    }
    let origin = s.cam.wcs_origin;
    let before = op_ids(s);
    let breps = crate::cam::session::body_breps(s.document.as_ref(), &s.scene);
    s.cam_engine.chuck_outline = s.cam.chuck_outline(&s.scene);
    s.cam_engine.center_drill_first = s.cam.tool_library.machine.center_drill_first;
    s.cam_engine.outer_contour_order = s.cam.tool_library.machine.outer_contour_order;
    s.cam_engine.last_refusals.clear();
    // With the tools at hand; when none of them does it, with any.
    let findings = s.cam_engine.machine_findings.clone();
    let mut msg = String::new();
    for pool in tool_pools(s) {
        s.cam_engine.last_refusals.clear();
        s.cam_engine.machine_findings = findings.clone();
        msg = s.cam_engine.run_scoped_plan_ex(
            &pool,
            origin,
            s.cam.stock.as_ref(),
            marked,
            kind,
            (!breps.map.is_empty()).then_some(&breps.map),
        );
        if op_ids(s) != before {
            break;
        }
    }
    let new: Vec<_> = op_ids(s).into_iter().filter(|id| !before.contains(id)).collect();
    // Refused, the plan is as it was: also what the paths said about it.
    if op_ids(s) != before {
        apply_formula_cuts_to_new(s, &before);
        let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
        s.cam_engine
            .validate_all(&tools, s.cam.stock.as_ref(), body_bb.as_ref());
    }
    // Nothing planned: the reason in a window, not only the status line.
    if new.is_empty() {
        s.show_refused(kind.label(), &msg);
    }
    s.status = t!("commands.strategy_planned", msg = msg);
    new
}
fn r_strat_face(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::FaceMilling);
}
/// Seitenplanen: a face parallel to the tool axis, with the flank.
fn r_strat_side_face(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::SideFacing);
}
/// Abwickeln: a wrapped feature, 4-axis simultaneous about the rotary axis.
fn r_strat_wrap(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::Wrapping);
}
/// Mantel abtragen: the stock over the shaft on the rotary axis; needs no
/// marked feature.
fn r_strat_mantle(s: &mut AppState, _: &mut CommandCtx) {
    if let Err(e) = s.cam.sync_tools_from_library(&mut s.scene) {
        s.status = t!("commands.tool_table_error", e = e);
        return;
    }
    s.meshes_dirty = true;
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let before = op_ids(s);
    s.cam_engine.last_refusals.clear();
    match with_tool_pools(s, crate::app::part_pose::plan_mantles) {
        Ok(msg) => {
            apply_formula_cuts_to_new(s, &before);
            let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
            s.cam_engine.validate_all(&tools, s.cam.stock.as_ref(), body_bb.as_ref());
            s.status = t!("commands.strategy_planned", msg = msg);
        }
        Err(e) => {
            let name = crate::cam::OperationKind::MantleClearing.label();
            s.show_refused(name, &e);
            s.status = format!("{name}: {e}");
        }
    }
}
/// Profil drehfräsen: the outside of a turned part on the rotary axis,
/// roughed and finished; needs no marked feature.
fn r_strat_turning(s: &mut AppState, _: &mut CommandCtx) {
    if let Err(e) = s.cam.sync_tools_from_library(&mut s.scene) {
        s.status = t!("commands.tool_table_error", e = e);
        return;
    }
    s.meshes_dirty = true;
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let before = op_ids(s);
    s.cam_engine.last_refusals.clear();
    match with_tool_pools(s, crate::app::part_pose::plan_turning) {
        Ok(msg) => {
            apply_formula_cuts_to_new(s, &before);
            let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
            s.cam_engine.validate_all(&tools, s.cam.stock.as_ref(), body_bb.as_ref());
            s.status = t!("commands.strategy_planned", msg = msg);
        }
        Err(e) => {
            let name = crate::cam::OperationKind::ProfileTurning.label();
            s.show_refused(name, &e);
            s.status = format!("{name}: {e}");
        }
    }
}
/// Rundum 3D: the part on the rotary axis all round from its triangles,
/// roughed and finished; needs no marked feature.
fn r_strat_round_mesh(s: &mut AppState, _: &mut CommandCtx) {
    if let Err(e) = s.cam.sync_tools_from_library(&mut s.scene) {
        s.status = t!("commands.tool_table_error", e = e);
        return;
    }
    s.meshes_dirty = true;
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let before = op_ids(s);
    s.cam_engine.last_refusals.clear();
    match with_tool_pools(s, crate::app::part_pose::plan_round_mesh) {
        Ok(msg) => {
            apply_formula_cuts_to_new(s, &before);
            let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
            s.cam_engine.validate_all(&tools, s.cam.stock.as_ref(), body_bb.as_ref());
            s.status = t!("commands.strategy_planned", msg = msg);
        }
        Err(e) => {
            let name = crate::cam::OperationKind::RotaryMesh.label();
            s.show_refused(name, &e);
            s.status = format!("{name}: {e}");
        }
    }
}
/// Rohrende fräsen: the free end of a round tube on the rotary axis; needs no
/// marked feature.
fn r_strat_tube_end(s: &mut AppState, _: &mut CommandCtx) {
    if let Err(e) = s.cam.sync_tools_from_library(&mut s.scene) {
        s.status = t!("commands.tool_table_error", e = e);
        return;
    }
    s.meshes_dirty = true;
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let before = op_ids(s);
    s.cam_engine.last_refusals.clear();
    match with_tool_pools(s, crate::app::part_pose::plan_tube_end) {
        Ok(msg) => {
            apply_formula_cuts_to_new(s, &before);
            let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
            s.cam_engine.validate_all(&tools, s.cam.stock.as_ref(), body_bb.as_ref());
            s.status = t!("commands.strategy_planned", msg = msg);
        }
        Err(e) => {
            let name = crate::cam::OperationKind::TubeEnd.label();
            s.show_refused(name, &e);
            s.status = format!("{name}: {e}");
        }
    }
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
/// 3D-Schruppen of the whole part: the stock around it in levels down to its
/// lowest point; needs no marked feature.
fn r_strat_rough3d_part(s: &mut AppState, _: &mut CommandCtx) {
    if let Err(e) = s.cam.sync_tools_from_library(&mut s.scene) {
        s.status = t!("commands.tool_table_error", e = e);
        return;
    }
    s.meshes_dirty = true;
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let before = op_ids(s);
    s.cam_engine.last_refusals.clear();
    let several = s.document.as_ref().is_some_and(|d| d.bodies.len() > 1);
    let planned = match s.cam.stock.clone() {
        _ if several => Err(t!("rough3d.several_bodies").to_string()),
        Some(stock) => with_tool_pools(s, |s, tools| s.cam_engine.plan_part_roughing(tools, &stock)),
        None => Err(t!("commands.why.no_stock").to_string()),
    };
    match planned {
        Ok(msg) => {
            apply_formula_cuts_to_new(s, &before);
            let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
            s.cam_engine.validate_all(&tools, s.cam.stock.as_ref(), body_bb.as_ref());
            s.status = t!("commands.strategy_planned", msg = msg);
        }
        Err(e) => {
            let name = t!("rough3d.part_name");
            s.show_refused(name, &e);
            s.status = format!("{name}: {e}");
        }
    }
}
/// 3D-Schruppen over the marked features only, allowance for the 3D
/// finishing.
fn r_strat_rough3d(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::ThreeDRoughing);
}
/// Stufenfräsen: a slanted planar face in horizontal levels up to it.
fn r_strat_steps(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::StepMilling);
}
fn r_strat_3d(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::ThreeDFinishing);
}
/// Kehlen nachfahren (pencil): once along the inner edges of the marked
/// surfaces, beside the finishing they have.
fn r_strat_pencil(s: &mut AppState, _: &mut CommandCtx) {
    let marked = s.cam_engine.marked_features();
    if marked.is_empty() {
        s.status = t!("commands.select_feature").into();
        return;
    }
    if let Err(e) = s.cam.sync_tools_from_library(&mut s.scene) {
        s.status = t!("commands.tool_table_error", e = e);
        return;
    }
    s.meshes_dirty = true;
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let before = op_ids(s);
    let breps = crate::cam::session::body_breps(s.document.as_ref(), &s.scene);
    s.cam_engine.last_refusals.clear();
    let mut msg = String::new();
    for pool in tool_pools(s) {
        s.cam_engine.last_refusals.clear();
        msg = s.cam_engine.plan_pencil(&pool, &marked, (!breps.map.is_empty()).then_some(&breps.map));
        if op_ids(s) != before {
            break;
        }
    }
    if op_ids(s) == before {
        s.show_refused(&t!("planning.pencil_op"), &msg);
    } else {
        // What runs after the new ones starts from other rest material.
        if let Some(i) = s.cam_engine.operation_order.iter().position(|id| !before.contains(id)) {
            s.invalidate_from(i);
        }
        apply_formula_cuts_to_new(s, &before);
        let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
        s.cam_engine.validate_all(&tools, s.cam.stock.as_ref(), body_bb.as_ref());
    }
    s.status = t!("commands.strategy_planned", msg = msg);
}
/// Ecken nacharbeiten: the corners of the marked pockets and contours once
/// more with a smaller cutter, beside the operations they have.
fn r_strat_corners(s: &mut AppState, _: &mut CommandCtx) {
    let marked = s.cam_engine.marked_features();
    if marked.is_empty() {
        s.status = t!("commands.select_feature").into();
        return;
    }
    if let Err(e) = s.cam.sync_tools_from_library(&mut s.scene) {
        s.status = t!("commands.tool_table_error", e = e);
        return;
    }
    s.meshes_dirty = true;
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let before = op_ids(s);
    let mut msg = String::new();
    for pool in tool_pools(s) {
        s.cam_engine.last_refusals.clear();
        msg = s.cam_engine.plan_corners(&pool, &tools, s.cam.stock.as_ref(), &marked);
        if op_ids(s) != before {
            break;
        }
    }
    if op_ids(s) == before {
        s.show_refused(&t!("planning.corners_op"), &msg);
    } else {
        // What runs after the new ones starts from other rest material.
        if let Some(i) = s.cam_engine.operation_order.iter().position(|id| !before.contains(id)) {
            s.invalidate_from(i);
        }
        apply_formula_cuts_to_new(s, &before);
        let body_bb = s.document.as_ref().and_then(|d| d.bounding_box);
        s.cam_engine.validate_all(&tools, s.cam.stock.as_ref(), body_bb.as_ref());
    }
    s.status = t!("commands.strategy_planned", msg = msg);
}
/// Gravieren; on wrapped features (lettering in a shaft's mantle) Gravieren
/// abgewickelt about the rotary axis.
fn r_strat_engrave(s: &mut AppState, _: &mut CommandCtx) {
    let kind = if only_wrapped_marked(s) { crate::cam::OperationKind::WrappedEngraving } else { crate::cam::OperationKind::Engraving };
    add_strategy_op(s, kind);
}
/// Gravieren abgewickelt: once along the centre lines in a shaft's mantle.
fn r_strat_wrap_engrave(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::WrappedEngraving);
}
/// Features are marked, all of them in a shaft's mantle.
fn only_wrapped_marked(s: &AppState) -> bool {
    let marked = s.cam_engine.marked_features();
    !marked.is_empty() && marked.iter().all(|id| s.cam_engine.feature(*id).is_some_and(|f| f.kind == crate::cam::FeatureKind::Wrapped))
}
/// Gravurvorlage laden…: a drawing in the window, set to engraving.
fn r_engrave_template(s: &mut AppState, ctx: &mut CommandCtx) {
    pick_drawing(s, ctx, crate::app::drawing::DrawingUse::Engrave);
}
/// Text…: written in the window and laid on like a drawing.
fn r_text(s: &mut AppState, _: &mut CommandCtx) {
    use crate::app::drawing::DrawingUse as U;
    let what = if s.cam.is_plasma() && !s.cam.is_laser() { U::Through } else { U::Engrave };
    if let Err(e) = s.open_text(what) {
        s.status = e;
    }
}
/// Zeichnung auflegen…: to mill or cut it; what exactly is asked there.
fn r_drawing_place(s: &mut AppState, ctx: &mut CommandCtx) {
    use crate::app::drawing::DrawingUse as U;
    let round = !s.drawing_mantles().is_empty();
    let what = if s.cam.is_plasma() && !(round && s.cam.is_laser()) {
        U::CutOut
    } else if !round {
        U::Pocket
    } else {
        // Round: only an engraving goes round it.
        U::Engrave
    };
    pick_drawing(s, ctx, what);
}
fn pick_drawing(s: &mut AppState, ctx: &mut CommandCtx, what: crate::app::drawing::DrawingUse) {
    let Some(path) = ctx.dialogs.pick_template() else { return };
    if let Err(e) = s.open_drawing(&path, what) {
        s.status = t!("template.load_failed", e = e);
    }
}
/// V-Carving: the engraving with a pointed tool, depth after the width.
/// On wrapped features (lettering in a shaft's mantle): V-Carving
/// abgewickelt about the rotary axis.
fn r_strat_vcarve(s: &mut AppState, _: &mut CommandCtx) {
    let kind = if only_wrapped_marked(s) { crate::cam::OperationKind::WrappedVCarving } else { crate::cam::OperationKind::VCarving };
    add_strategy_op(s, kind);
}
/// V-Carving abgewickelt: lettering in a shaft's mantle with a pointed
/// tool, 4-axis simultaneous about the rotary axis.
fn r_strat_wrap_vcarve(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::WrappedVCarving);
}
/// Fasen (Fall A): the marked contours / pockets become chamfer features
/// (their edge broken), a marked chamfer feature stays; then planned like
/// any strategy tile.
fn r_strat_thread(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::ThreadMilling);
}
/// Reiben: a reamer of the bore's size after its drilling.
fn r_strat_ream(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::Reaming);
}
/// Zentrieren: a centre drilling of the marked holes (its own operation).
fn r_strat_center(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::CenterDrilling);
}
/// Gewindebohren: a tap of the hole's thread after its core drilling.
fn r_strat_tap(s: &mut AppState, _: &mut CommandCtx) {
    add_strategy_op(s, crate::cam::OperationKind::Tapping);
}
fn r_strat_chamfer(s: &mut AppState, _: &mut CommandCtx) {
    let marked = s.cam_engine.marked_features();
    if marked.is_empty() {
        s.status = t!("commands.select_chamfer_target").into();
        return;
    }
    let (ids, refused) = s.cam_engine.chamfer_features_for(&marked);
    if ids.is_empty() {
        let list = Refusal::list(&refused);
        s.cam_engine.last_refusals = refused;
        s.show_refused(crate::cam::OperationKind::Chamfering.label(), &list);
        s.status = t!("commands.chamfer_refused", list = list);
        return;
    }
    s.cam_engine.selected_features = ids.clone();
    s.cam_engine.selected_feature = ids.first().copied();
    add_strategy_op(s, crate::cam::OperationKind::Chamfering);
    if !refused.is_empty() {
        s.status = t!("commands.with_refused", status = &s.status, list = Refusal::list(&refused));
    }
}
fn r_op_remove(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(oid) = s.cam_engine.selected_operation {
        // M76: with its toolpath; later paths become outdated.
        s.delete_operation(oid);
    } else {
        s.status = t!("commands.select_op").into();
    }
}
fn stock_status(s: &AppState, prefix: &str, fallback: &str) -> String {
    match s.cam.stock.as_ref().map(|st| st.size()) {
        Some(sz) => t!(
            "commands.stock_size",
            what = prefix,
            x = format!("{:.1}", sz.x),
            y = format!("{:.1}", sz.y),
            z = format!("{:.1}", sz.z)
        ),
        None => fallback.into(),
    }
}
fn r_stock_selection(s: &mut AppState, _: &mut CommandCtx) {
    let old = s.cam.stock.clone();
    match s.cam.set_stock_from_selection(&mut s.scene, 2.0) {
        Ok(_) => {
            s.stock_origin = Some(crate::app::state::StockOrigin::Selection { margin: 2.0 });
            s.meshes_dirty = true;
            s.status = stock_status(s, t!("commands.stock_from_selection"), t!("commands.stock_from_selection_done"));
            stock_changed(s, old);
        }
        Err(err) => s.status = t!("commands.stock_error", err = err),
    }
}
fn r_stock_model(s: &mut AppState, _: &mut CommandCtx) {
    let Some(bb) = stock_aabb_from_model(s) else {
        s.status = t!("commands.no_model_aabb").into();
        return;
    };
    let old = s.cam.stock.clone();
    match s.cam.set_stock_from_aabb(&mut s.scene, bb, 2.0) {
        Ok(_) => {
            s.stock_origin = Some(crate::app::state::StockOrigin::Model { margin: 2.0 });
            s.meshes_dirty = true;
            s.status = stock_status(s, t!("commands.stock_created"), t!("commands.stock_created"));
            stock_changed(s, old);
        }
        Err(err) => s.status = t!("commands.stock_error", err = err),
    }
}
fn r_stock_dialog(s: &mut AppState, _: &mut CommandCtx) {
    open_stock_dialog(s);
}
pub(crate) fn open_stock_dialog(s: &mut AppState) {
    let Some(bb) = stock_aabb_from_model(s) else {
        s.status = t!("commands.no_model_aabb").into();
        return;
    };
    s.stock_dialog = Some(crate::ui::stock_dialog::StockDialog::open(s, bb));
}
/// Whether the stock there is can be opened again in its dialog, else why not.
pub(crate) fn can_edit_stock(s: &AppState) -> Result<(), String> {
    use crate::cam::stock::StockShape as S;
    availability("stock.dialog", s, false).map_err(|e| e.to_string())?;
    match s.cam.stock.as_ref().map(|b| &b.shape) {
        Some(S::Aabb | S::Cylinder { .. } | S::Blocks(_)) => Ok(()),
        Some(_) => Err(t!("stock_dialog.own_shape").into()),
        None => Err(t!("tree.no_stock").into()),
    }
}
/// The stock dialog with the values of the stock there is.
pub(crate) fn open_stock_edit(s: &mut AppState) {
    let spec = can_edit_stock(s).and_then(|()| {
        let bb = stock_aabb_from_model(s).ok_or(t!("commands.no_model_aabb"))?;
        let made = match &s.stock_origin {
            Some(crate::app::state::StockOrigin::Dialog(spec)) => Some(spec),
            _ => None,
        };
        let mut spec = s.cam.spec_of_stock(&s.scene, bb, made).ok_or(t!("stock_dialog.own_shape"))?;
        if spec.per_part {
            spec.own_zero = s.cam_engine.zero_per_block;
        }
        Ok((bb, spec))
    });
    match spec {
        Ok((bb, spec)) => s.stock_dialog = Some(crate::ui::stock_dialog::StockDialog::edit(s, bb, spec)),
        Err(why) => s.status = why,
    }
}
/// How many zero points the control of the machine has, and its name.
pub(crate) fn work_offsets(s: &AppState) -> (usize, String) {
    post_script(s).map_or((9, "RS274NGC".into()), |p| (p.work_offsets(), p.description))
}
/// Why `blocks` raw blocks cannot each have a zero of their own on a control
/// with `offsets`; `None`: they can.
pub(crate) fn too_many_zeros(blocks: usize, offsets: &(usize, String)) -> Option<String> {
    match offsets {
        (n, _) if blocks <= *n => None,
        (9.., _) => Some(t!("block_zero.over_nine", n = blocks)),
        (_, control) => Some(t!("block_zero.over_six", n = blocks, control = control)),
    }
}
/// Rohteil-Dialog „Anlegen“: build and install; the error stays in the dialog.
pub(crate) fn create_stock_from_spec(s: &mut AppState) -> Result<(), String> {
    create_stock(s, s.stock_spec.clone())
}
/// The stock of `spec` round the model.
pub(crate) fn create_stock(s: &mut AppState, spec: crate::cam::stock_spec::StockSpec) -> Result<(), String> {
    let bb = stock_aabb_from_model(s).ok_or(t!("commands.no_model_aabb"))?;
    let old = s.cam.stock.clone();
    if spec.own_zero && s.cam.wants_blocks(&s.scene, &spec) {
        if let Some(why) = too_many_zeros(s.cam.stock_groups(&s.scene)?.len(), &work_offsets(s)) {
            return Err(why);
        }
    }
    s.cam.set_stock_from_spec(&mut s.scene, bb, &spec)?;
    s.cam_engine.zero_per_block = spec.per_part && spec.own_zero;
    s.stock_origin = Some(crate::app::state::StockOrigin::Dialog(spec));
    s.meshes_dirty = true;
    s.status = stock_status(s, t!("commands.stock_created"), t!("commands.stock_created"));
    stock_changed(s, old);
    Ok(())
}
/// Chuck and work zeros follow the new stock (`old`: the one before). Another
/// stock than before: every path is outdated and the vise jaws clamp the new
/// one (the chuck does in [`AppState::after_stock_change`]).
fn stock_changed(s: &mut AppState, old: Option<crate::cam::stock::StockBox>) {
    let with_path = |s: &AppState| s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).count();
    let before = with_path(s);
    let mut out: Vec<String> = s.after_stock_change(old.as_ref().map(|o| o.aabb)).into_iter().collect();
    if s.cam.stock != old {
        let on_table = s.cam.rotary_mount.is_none() && s.cam.stock.is_some();
        if on_table && (std::mem::take(&mut s.removed_jaws) || !s.cam.fixture_object_ids().is_empty()) {
            out.push(match s.cam.add_fixtures(&mut s.scene) {
                Ok(()) => t!("commands.jaws_follow_stock").into(),
                Err(err) => t!("commands.fixtures_error", err = err),
            });
        }
        s.invalidate_all_paths();
        s.meshes_dirty = true;
    }
    let n = before - with_path(s);
    if n > 0 {
        out.push(t!("commands.stock_paths_outdated", n = n));
    }
    if !out.is_empty() {
        s.status = format!("{} · {}", s.status, out.join(" · "));
    }
}
fn r_stock_clear(s: &mut AppState, _: &mut CommandCtx) {
    let old = s.cam.stock.clone();
    // Without a stock nothing is clamped; the next one is again.
    s.removed_jaws |= s.cam.rotary_mount.is_none() && !s.cam.fixture_object_ids().is_empty();
    s.cam.clear_stock(&mut s.scene);
    s.stock_origin = None;
    s.status = t!("commands.stock_removed").into();
    stock_changed(s, old);
    s.meshes_dirty = true;
}
fn r_setup_window(s: &mut AppState, _: &mut CommandCtx) {
    s.show_setup_window = !s.show_setup_window;
}
/// Switches the machine between milling, plasma and laser: the ribbon follows.
fn set_process(s: &mut AppState, p: crate::cam::plasma::MachineProcess) {
    use crate::cam::operations::OperationKind as K;
    let was = std::mem::replace(&mut s.cam.tool_library.machine.process, p);
    crate::i18n::set_laser(s.cam.is_laser());
    crate::ui::setup_window::library_changed(s);
    if s.cam.is_plasma() {
        if let Err(e) = ensure_torch(s) {
            s.status = e;
            return;
        }
    } else {
        // Milling: no plasma copies on the table.
        s.cam.sync_part_copies(&mut s.scene, &[]);
    }
    let plasma = p.is_cutter();
    // From plasma to laser or back: kerf and feed of the cuts are others.
    let recut = plasma && was.is_cutter() && was != p;
    if recut {
        s.invalidate_all_paths();
        s.cam.sync_part_copies(&mut s.scene, &[]);
    }
    let other = s
        .cam_engine
        .operation_order
        .iter()
        .filter_map(|id| s.cam_engine.operation(*id))
        .any(|o| recut || (o.kind == K::PlasmaCutting) != plasma);
    s.status = if other {
        t!("plasma.switched_other_plan", process = p.label())
    } else {
        t!("plasma.switched", process = p.label())
    };
}
fn r_process_milling(s: &mut AppState, _: &mut CommandCtx) {
    set_process(s, crate::cam::plasma::MachineProcess::Milling);
}
fn r_process_plasma(s: &mut AppState, _: &mut CommandCtx) {
    set_process(s, crate::cam::plasma::MachineProcess::Plasma);
}
/// Laser: only the drawings laid on, no cut.
fn r_laser_engrave(s: &mut AppState, _: &mut CommandCtx) {
    s.status = plan_plasma(s, true);
}
fn is_laser(s: &AppState, i: bool) -> Availability {
    if !s.cam.is_laser() {
        return Err(t!("commands.why.only_laser"));
    }
    has_features(s, i)
}
fn r_process_laser(s: &mut AppState, _: &mut CommandCtx) {
    set_process(s, crate::cam::plasma::MachineProcess::Laser);
}
/// Opens the copies window (how many parts on the sheet, web or common cuts).
fn r_plasma_copies(s: &mut AppState, _: &mut CommandCtx) {
    s.plasma_copies_open = true;
}
/// Opens the window that lays out different parts on sheets.
fn r_plasma_nest(s: &mut AppState, _: &mut CommandCtx) {
    s.plasma_nest.open = true;
}
/// Opens the settings at the cut chart of the process.
fn r_plasma_chart(s: &mut AppState, _: &mut CommandCtx) {
    s.show_setup_window = true;
    s.setup_open_page = Some(if s.cam.is_laser() { "setup.page.laser" } else { "setup.page.plasma" });
}
fn r_tools_table(s: &mut AppState, _: &mut CommandCtx) {
    s.tool_table.open = true;
    s.tool_table.pick_for_op = false;
    let mat = s.cam.library_material;
    let lib = s.cam.tool_library.clone();
    s.tool_table.load_from_library(&lib, mat);
    s.status = t!("commands.tool_table").into();
}
fn wcs_status(s: &mut AppState, r: Result<(), String>, what: &str) {
    match r {
        Ok(()) => {
            let o = s.cam.wcs_origin;
            s.status = t!(
                "commands.wcs_at",
                what = what,
                x = format!("{:.2}", o.x),
                y = format!("{:.2}", o.y),
                z = format!("{:.2}", o.z)
            );
        }
        Err(err) => s.status = t!("commands.wcs_error", err = err),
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
    wcs_status(s, r, t!("commands.wcs_set"));
    if let Some(m) = regen {
        s.status = m;
    }
}
fn r_wcs_stock_min(s: &mut AppState, _: &mut CommandCtx) {
    let r = s.cam.set_wcs_from_stock_min().map_err(|e| e.to_string());
    let regen = wcs_to_setup(s, &r);
    wcs_status(s, r, t!("commands.wcs_min"));
    if let Some(m) = regen {
        s.status = m;
    }
}
fn r_wcs_stock_center(s: &mut AppState, _: &mut CommandCtx) {
    let r = s.cam.set_wcs_from_stock_center().map_err(|e| e.to_string());
    let regen = wcs_to_setup(s, &r);
    wcs_status(s, r, t!("commands.wcs_center"));
    if let Some(m) = regen {
        s.status = m;
    }
}
fn r_wcs_reset(s: &mut AppState, _: &mut CommandCtx) {
    s.cam.reset_wcs();
    s.status = wcs_to_setup(s, &Ok(())).unwrap_or_else(|| t!("commands.wcs_world_zero").into());
}
fn r_path_place_wcs(s: &mut AppState, _: &mut CommandCtx) {
    match s.cam.place_active_toolpath_on_wcs(&mut s.scene) {
        Ok(()) => {
            s.status = t!("commands.path_placed").into();
            s.meshes_dirty = true;
        }
        Err(err) => s.status = t!("commands.place_wcs_error", err = err),
    }
}
fn r_path_unplace_wcs(s: &mut AppState, _: &mut CommandCtx) {
    match s.cam.unplace_active_toolpath_from_wcs(&mut s.scene) {
        Ok(()) => {
            s.status = t!("commands.path_unplaced").into();
            s.meshes_dirty = true;
        }
        Err(err) => s.status = t!("commands.unplace_wcs_error", err = err),
    }
}
/// The table on / off: it is loaded with every part, so the button shows
/// or hides it (loads it again after „Entfernen“).
fn r_machine_table(s: &mut AppState, _: &mut CommandCtx) {
    let present = s.cam.machine_table_object_id().is_some_and(|id| s.scene.get(id).is_some());
    if present && s.cam.show_machine_table {
        s.cam.show_machine_table = false;
        s.cam.sync_machine_visibility(&mut s.scene);
        s.status = t!("commands.table_hidden").into();
        s.meshes_dirty = true;
        return;
    }
    s.cam.show_machine_table = true;
    match s.cam.add_machine_table(&mut s.scene) {
        Ok(_) => {
            s.cam.sync_machine_visibility(&mut s.scene);
            s.status = t!("commands.table_shown").into();
            s.meshes_dirty = true;
        }
        Err(err) => s.status = t!("commands.machine_table_error", err = err),
    }
}
/// The plasma cutter has no machine table (nor a sacrificial plate on it).
fn not_plasma(s: &AppState, _: bool) -> Availability {
    if s.cam.is_plasma() { Err(t!("commands.why.plasma_no_table")) } else { Ok(()) }
}
/// Jaws are placed beside the stock (on the rotary axis: the chuck's).
fn can_clamp(s: &AppState, i: bool) -> Availability {
    if s.cam.rotary_mount.is_some() { Ok(()) } else { has_stock(s, i) }
}
/// The sacrificial plate lies under the stock on the milling table.
fn can_plate(s: &AppState, i: bool) -> Availability {
    not_plasma(s, i)?;
    has_stock(s, i)
}
/// Something to remove: a shown table, jaws or the plate.
fn has_machine_parts(s: &AppState, _: bool) -> Availability {
    let table = s.cam.table_shown() && s.cam.machine_table_object_id().is_some_and(|id| s.scene.get(id).is_some());
    if table || !s.cam.fixture_object_ids().is_empty() || s.cam.plate().is_some() {
        Ok(())
    } else {
        Err(t!("commands.why.no_machine_parts"))
    }
}
/// „Futter ausrichten“ on / off (accepted 2026-12-06): table and chuck
/// are shown, the gizmo stands at the chuck face.
fn r_machine_chuck_align(s: &mut AppState, _: &mut CommandCtx) {
    s.chuck_align = !s.chuck_align;
    if s.chuck_align {
        let _ = s.cam.add_machine_table(&mut s.scene);
        s.meshes_dirty = true;
        s.status = t!("commands.chuck_align_on").into();
    } else {
        s.status = t!("commands.chuck_align_off").into();
    }
}
/// The machine data have a valid chuck on the rotary axis.
pub(crate) fn chuck_entered_ok(s: &AppState) -> bool {
    chuck_entered(s, false).is_ok()
}
fn chuck_entered(s: &AppState, _: bool) -> Availability {
    match s.cam.tool_library.machine.kinematics.rotary {
        crate::cam::machine_kinematics::RotaryConfig::Configured(a) if a.chuck.is_some_and(|c| c.is_valid()) => Ok(()),
        _ => Err(t!("commands.why.no_chuck")),
    }
}
fn r_machine_fixtures(s: &mut AppState, _: &mut CommandCtx) {
    match s.cam.add_fixtures(&mut s.scene) {
        Ok(()) => {
            // Placed to be seen: the jaws' switch goes on.
            s.cam.show_fixtures = true;
            s.cam.sync_machine_visibility(&mut s.scene);
            s.status = t!("commands.jaws_added").into();
            s.meshes_dirty = true;
        }
        Err(err) => s.status = t!("commands.fixtures_error", err = err),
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
                Some(_) => t!("commands.plate_inserted").into(),
                None => t!("commands.plate_removed").into(),
            };
            if let Some(m) = s.seat_on_table() {
                s.status = format!("{} · {m}", s.status);
            }
            s.meshes_dirty = true;
        }
        Err(err) => s.status = err,
    }
}
fn r_machine_clear(s: &mut AppState, _: &mut CommandCtx) {
    s.cam.clear_machine(&mut s.scene);
    s.removed_jaws = false;
    s.status = t!("commands.machine_removed").into();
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
        s.status = if on {
            t!("commands.op_enabled", name = name)
        } else {
            t!("commands.op_disabled", name = name)
        };
    }
}
fn r_op_focus(s: &mut AppState, _: &mut CommandCtx) {
    if let Some(id) = s.cam_engine.selected_operation {
        s.select_operation_gui(id);
        if let Some(bb) = s.cam.active_toolpath_aabb() {
            s.viewport.fit_bounds(&bb);
            s.viewport.camera.set_pivot(bb.center());
        }
    }
}
fn r_op_deselect(s: &mut AppState, _: &mut CommandCtx) {
    s.cam_engine.selected_operation = None;
    s.status = t!("commands.op_deselected").into();
}
fn has_ops_in_order(s: &AppState, _: bool) -> Availability {
    if crate::ui::process_bar::ordered_ops(s).is_empty() {
        Err(t!("commands.why.no_ops"))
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
fn can_undo(s: &AppState, importing: bool) -> Availability {
    not_importing(s, importing)?;
    s.undo_label().map(|_| ())
}
fn can_redo(s: &AppState, importing: bool) -> Availability {
    not_importing(s, importing)?;
    s.redo_label().map(|_| ())
}
fn r_undo(s: &mut AppState, _: &mut CommandCtx) {
    s.undo();
}
fn r_redo(s: &mut AppState, _: &mut CommandCtx) {
    s.redo();
}
fn r_findings_toggle(s: &mut AppState, _: &mut CommandCtx) {
    s.show_findings = !s.show_findings;
}
fn r_opt_auto_wcs(s: &mut AppState, _: &mut CommandCtx) {
    s.cam.auto_place_on_wcs = !s.cam.auto_place_on_wcs;
    s.status = if s.cam.auto_place_on_wcs {
        t!("commands.auto_wcs_on").into()
    } else {
        t!("commands.auto_wcs_off").into()
    };
}

// ---------------------------------------------------------------------------
// Registry
// ---------------------------------------------------------------------------

macro_rules! cmd {
    ($id:literal, $icon:ident, $key:expr, $avail:path, $run:path) => {
        CommandSpec {
            id: $id,
            icon: IconKind::$icon,
            key: $key,
            available: $avail,
            run: $run,
        }
    };
}

static REGISTRY: &[CommandSpec] = &[
    // Datei / Hilfe
    cmd!("file.new", Trash, None, not_importing, r_restart),
    cmd!(
        "file.open_step",
        Open,
        None,
        not_importing,
        r_open_step
    ),
    cmd!("file.reload_model", Open, None, can_reload_model, r_reload_model),
    cmd!("file.add_parts", Open, None, can_add_parts, r_add_parts),
    cmd!(
        "file.load_project",
        Folder,
        None,
        always,
        r_load_project
    ),
    cmd!(
        "file.save_project",
        Save,
        None,
        always,
        r_save_project
    ),
    cmd!(
        "edit.undo",
        Undo,
        Some("Strg+Z"),
        can_undo,
        r_undo
    ),
    cmd!(
        "edit.redo",
        Redo,
        Some("Strg+Umschalt+Z / Strg+Y"),
        can_redo,
        r_redo
    ),
    cmd!(
        "help.about",
        About,
        None,
        always,
        r_about
    ),
    cmd!(
        "help.update",
        Export,
        None,
        always,
        r_update
    ),
    cmd!(
        "help.appdata",
        Export,
        None,
        always,
        r_appdata
    ),
    cmd!(
        "help.shortcuts",
        Help,
        None,
        always,
        r_shortcuts
    ),
    cmd!("app.quit", Quit, None, always, r_quit),
    cmd!(
        "app.search",
        Zoom,
        Some("S / Strg+K"),
        always,
        r_search
    ),
    // Ansicht
    cmd!(
        "view.iso",
        Iso,
        None,
        always,
        r_view_iso
    ),
    cmd!(
        "view.front",
        View,
        None,
        always,
        r_view_front
    ),
    cmd!(
        "view.top",
        View,
        None,
        always,
        r_view_top
    ),
    cmd!(
        "view.right",
        View,
        None,
        always,
        r_view_right
    ),
    cmd!(
        "view.back",
        View,
        None,
        always,
        r_view_back
    ),
    cmd!(
        "view.left",
        View,
        None,
        always,
        r_view_left
    ),
    cmd!(
        "view.bottom",
        View,
        None,
        always,
        r_view_bottom
    ),
    cmd!(
        "view.reset",
        Zoom,
        None,
        always,
        r_view_reset
    ),
    cmd!(
        "zoom.model",
        Zoom,
        None,
        always,
        r_zoom_model
    ),
    cmd!(
        "zoom.selection",
        Zoom,
        None,
        always,
        r_zoom_selection
    ),
    cmd!(
        "zoom.toolpath",
        Zoom,
        None,
        has_active_toolpath_aabb,
        r_zoom_toolpath
    ),
    cmd!(
        "zoom.stock",
        Zoom,
        None,
        has_stock_aabb,
        r_zoom_stock
    ),
    cmd!(
        "zoom.wcs",
        Wcs,
        None,
        always,
        r_zoom_wcs
    ),
    cmd!(
        "show.grid",
        Grid,
        None,
        always,
        r_show_grid
    ),
    cmd!(
        "show.axes",
        View,
        None,
        always,
        r_show_axes
    ),
    cmd!(
        "show.feature_outlines",
        Feature,
        None,
        always,
        r_show_feature_outlines
    ),
    cmd!(
        "show.bbox",
        Stock,
        None,
        always,
        r_show_bbox
    ),
    cmd!(
        "show.toolpaths",
        Path,
        None,
        always,
        r_show_toolpaths
    ),
    cmd!(
        "display.shaded",
        Shaded,
        None,
        always,
        r_display_shaded
    ),
    cmd!(
        "display.edges",
        Shaded,
        None,
        always,
        r_display_edges
    ),
    cmd!(
        "display.wire",
        Grid,
        None,
        always,
        r_display_wire
    ),
    cmd!(
        "display.hlr",
        View,
        None,
        always,
        r_display_hlr
    ),
    cmd!(
        "tess.coarse",
        Tess,
        None,
        always,
        r_tess_coarse
    ),
    cmd!(
        "tess.medium",
        Tess,
        None,
        always,
        r_tess_medium
    ),
    cmd!(
        "tess.fine",
        Tess,
        None,
        always,
        r_tess_fine
    ),
    // Bahn / Prüfung / Simulation / Export
    cmd!(
        "path.load",
        Path,
        None,
        always,
        r_path_load
    ),
    cmd!(
        "path.load_wcs",
        Wcs,
        None,
        always,
        r_path_load_wcs
    ),
    cmd!(
        "path.clear",
        Trash,
        None,
        always,
        r_path_clear
    ),
    cmd!(
        "check.collision",
        Scan,
        None,
        always,
        r_check_collision
    ),
    cmd!(
        "check.next_hit",
        Scan,
        None,
        can_cycle_hits,
        r_check_next_hit
    ),
    cmd!(
        "report.collision",
        Export,
        None,
        always,
        r_report_collision
    ),
    cmd!("check.surface", Scan, None, has_toolpaths, r_check_surface),
    cmd!(
        "sim.play_pause",
        Play,
        Some("Leertaste"),
        has_toolpaths,
        r_sim_play_pause
    ),
    cmd!(
        "sim.start",
        Play,
        Some("Pos1"),
        has_toolpaths,
        r_sim_start
    ),
    cmd!(
        "sim.end",
        Play,
        Some("Ende"),
        has_toolpaths,
        r_sim_end
    ),
    cmd!(
        "sim.step_fwd",
        Play,
        Some("→"),
        has_toolpaths,
        r_sim_step_fwd
    ),
    cmd!(
        "sim.step_back",
        Play,
        Some("←"),
        has_toolpaths,
        r_sim_step_back
    ),
    cmd!(
        "sim.next_stop",
        Play,
        Some("]"),
        has_stops,
        r_sim_next_stop
    ),
    cmd!(
        "sim.prev_stop",
        Play,
        Some("["),
        has_stops,
        r_sim_prev_stop
    ),
    cmd!(
        "sim.next_tool",
        Tool,
        Some("."),
        has_tool_changes,
        r_sim_next_tool
    ),
    cmd!(
        "sim.prev_tool",
        Tool,
        Some(","),
        has_tool_changes,
        r_sim_prev_tool
    ),
    cmd!(
        "flow.prev_op",
        Play,
        None,
        has_ops_in_order,
        r_flow_prev
    ),
    cmd!(
        "flow.next_op",
        Play,
        None,
        has_ops_in_order,
        r_flow_next
    ),
    cmd!(
        "findings.toggle",
        Scan,
        None,
        always,
        r_findings_toggle
    ),
    cmd!(
        "export.world",
        Export,
        None,
        can_export,
        r_export_world
    ),
    cmd!(
        "export.wcs",
        Export,
        None,
        can_export,
        r_export_wcs
    ),
    cmd!(
        "export.program",
        Export,
        None,
        can_export,
        r_export_program
    ),
    cmd!(
        "export.program_setup",
        Export,
        None,
        can_export,
        r_export_program_setup
    ),
    // Features / Planung
    cmd!(
        "feature.recognize",
        Scan,
        None,
        has_document,
        r_feature_recognize
    ),
    cmd!(
        "plan.dialog",
        Path,
        None,
        can_plan_dialog,
        r_plan_dialog
    ),
    cmd!(
        "plan.auto",
        Path,
        None,
        can_plan_features,
        r_plan_auto
    ),
    cmd!("plan.part", Path, None, can_plan_selected_parts, r_plan_part),
    cmd!(
        "plan.validate",
        Scan,
        None,
        has_ops_or_features,
        r_plan_validate
    ),
    cmd!(
        "setup.add",
        Wcs,
        None,
        has_features,
        r_setup_add
    ),
    cmd!("clamping.add", Wcs, None, can_turn_over, r_add_clamping),
    cmd!("clamping.turn_over", Wcs, None, can_turn_over, r_turn_over),
    cmd!(
        "plan.toolpaths",
        Path,
        None,
        has_operations,
        r_plan_toolpaths
    ),
    // M54 — Planen → Strategien (operation on the marked feature)
    cmd!("strat.face", StratFace, None, can_plan_marked, r_strat_face),
    cmd!("strat.side_face", StratFace, None, can_plan_marked, r_strat_side_face),
    cmd!("strat.stock", Stock, None, can_plan_marked, r_strat_stock),
    cmd!("strat.pocket", StratPocket, None, can_plan_marked, r_strat_pocket),
    cmd!("strat.adaptive", StratAdaptive, None, can_plan_marked, r_strat_adaptive),
    cmd!("strat.contour", StratContour, None, can_plan_marked, r_strat_contour),
    cmd!("strat.slot", StratSlot, None, can_plan_marked, r_strat_slot),
    cmd!("strat.drill", StratDrill, None, can_plan_marked, r_strat_drill),
    cmd!("strat.rough3d", Strat3D, None, can_plan_marked, r_strat_rough3d),
    cmd!("strat.rough3d_part", Stock, None, has_stock_and_features, r_strat_rough3d_part),
    cmd!("strat.steps", Strat3D, None, can_plan_marked, r_strat_steps),
    cmd!("strat.3d", Strat3D, None, can_plan_marked, r_strat_3d),
    cmd!("strat.pencil", Strat3D, None, can_plan_marked, r_strat_pencil),
    cmd!("strat.corners", StratPocket, None, can_plan_marked, r_strat_corners),
    cmd!("strat.chamfer", StratContour, None, can_plan_marked, r_strat_chamfer),
    cmd!("strat.thread", StratDrill, None, can_plan_marked, r_strat_thread),
    cmd!("strat.ream", StratDrill, None, can_plan_marked, r_strat_ream),
    cmd!("strat.center", StratDrill, None, can_plan_marked, r_strat_center),
    cmd!("strat.tap", StratDrill, None, can_plan_marked, r_strat_tap),
    cmd!("engrave.template", StratSlot, None, has_stock, r_engrave_template),
    cmd!("strat.engrave", StratSlot, None, can_plan_marked, r_strat_engrave),
    cmd!("strat.vcarve", StratSlot, None, can_plan_marked, r_strat_vcarve),
    cmd!("strat.wrap", StratSlot, None, can_plan_marked, r_strat_wrap),
    cmd!("strat.wrap_vcarve", StratSlot, None, can_plan_marked, r_strat_wrap_vcarve),
    cmd!("strat.wrap_engrave", StratSlot, None, can_plan_marked, r_strat_wrap_engrave),
    cmd!("strat.mantle", StratSlot, None, has_stock, r_strat_mantle),
    cmd!("strat.turning", Strat3D, None, has_stock, r_strat_turning),
    cmd!("strat.round_mesh", Strat3D, None, has_stock, r_strat_round_mesh),
    cmd!("strat.tube_end", StratSlot, None, has_stock, r_strat_tube_end),
    cmd!(
        "op.add",
        Tool,
        None,
        can_plan_features,
        r_op_add
    ),
    cmd!(
        "op.remove",
        Trash,
        None,
        has_operations,
        r_op_remove
    ),
    cmd!(
        "op.toggle_enabled",
        Tool,
        None,
        has_selected_op,
        r_op_toggle
    ),
    cmd!(
        "op.focus",
        Zoom,
        None,
        selected_op_has_path,
        r_op_focus
    ),
    cmd!(
        "op.deselect",
        Quit,
        None,
        has_selected_op,
        r_op_deselect
    ),
    cmd!("drawing.place", StratSlot, None, can_lay_drawing, r_drawing_place),
    cmd!("drawing.text", StratSlot, None, can_lay_drawing, r_text),
    // Formen: simple parts without a CAD file
    cmd!("shape.rect", Stock, None, not_importing, r_shape_rect),
    cmd!("shape.frame", Stock, None, not_importing, r_shape_frame),
    cmd!("shape.triangle", Stock, None, not_importing, r_shape_triangle),
    cmd!("shape.polygon", Stock, None, not_importing, r_shape_polygon),
    cmd!("shape.disc", Stock, None, not_importing, r_shape_disc),
    cmd!("shape.shaft", Stock, None, not_importing, r_shape_shaft),
    cmd!("shape.tube", Stock, None, not_importing, r_shape_tube),
    // Lage des Teils
    cmd!(
        "part.lay_face",
        Stock,
        None,
        one_face_selected,
        r_part_lay_face
    ),
    cmd!("part.arrange", Stock, None, not_importing, r_part_arrange),
    cmd!("part.rot_z_ccw", Stock, None, model_idle, r_part_rot_ccw),
    cmd!(
        "part.mount_rotary",
        Stock,
        None,
        model_idle,
        r_part_mount_rotary
    ),
    cmd!("part.rot_z_cw", Stock, None, model_idle, r_part_rot_cw),
    // Rohteil / Werkzeuge / WCS / Maschine
    cmd!(
        "stock.from_selection",
        Stock,
        None,
        has_selection,
        r_stock_selection
    ),
    cmd!(
        "stock.dialog",
        Stock,
        None,
        has_document,
        r_stock_dialog
    ),
    cmd!(
        "stock.from_model",
        Stock,
        None,
        has_document,
        r_stock_model
    ),
    cmd!(
        "stock.clear",
        Trash,
        None,
        always,
        r_stock_clear
    ),
    cmd!(
        "app.setup",
        Machine,
        None,
        always,
        r_setup_window
    ),
    cmd!("process.milling", StratPocket, None, always, r_process_milling),
    cmd!("process.plasma", StratContour, None, always, r_process_plasma),
    cmd!("process.laser", StratContour, None, always, r_process_laser),
    cmd!("plasma.chart", StratContour, None, always, r_plasma_chart),
    cmd!("plasma.plan", Path, None, has_features, r_plan_auto),
    cmd!("laser.engrave", StratSlot, None, is_laser, r_laser_engrave),
    cmd!("plasma.copies", Path, None, has_features, r_plasma_copies),
    cmd!("plasma.nest", Path, None, not_importing, r_plasma_nest),
    cmd!(
        "tools.table",
        Tool,
        None,
        always,
        r_tools_table
    ),
    cmd!(
        "wcs.from_selection",
        Wcs,
        None,
        has_selection,
        r_wcs_selection
    ),
    cmd!(
        "wcs.stock_min",
        Wcs,
        None,
        has_stock,
        r_wcs_stock_min
    ),
    cmd!(
        "wcs.stock_center",
        Wcs,
        None,
        has_stock,
        r_wcs_stock_center
    ),
    cmd!(
        "wcs.reset",
        Wcs,
        None,
        always,
        r_wcs_reset
    ),
    cmd!(
        "path.place_wcs",
        Path,
        None,
        can_place_wcs,
        r_path_place_wcs
    ),
    cmd!(
        "path.unplace_wcs",
        Path,
        None,
        is_placed_wcs,
        r_path_unplace_wcs
    ),
    cmd!(
        "machine.table",
        Machine,
        None,
        not_plasma,
        r_machine_table
    ),
    cmd!(
        "machine.fixtures",
        Machine,
        None,
        can_clamp,
        r_machine_fixtures
    ),
    cmd!(
        "machine.chuck_align",
        Machine,
        None,
        chuck_entered,
        r_machine_chuck_align
    ),
    cmd!(
        "machine.plate",
        Machine,
        None,
        can_plate,
        r_machine_plate
    ),
    cmd!(
        "machine.clear",
        Trash,
        None,
        has_machine_parts,
        r_machine_clear
    ),
    cmd!(
        "opt.auto_wcs",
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
                state.status = t!("commands.load_failed", err = err);
            }
        }
    }
}

fn save_cam_project(state: &mut AppState, ctx: &mut CommandCtx) {
    if let Some(out) = ctx.dialogs.save_project() {
        let proj = state.project_for_save(&out);
        match crate::cam::save_cam_project(&out, &proj) {
            Ok(()) => {
                // The project needs its STEP file as it is.
                state.arrange.own = None;
                state.status = t!("commands.project_saved", path = out.display());
            }
            Err(err) => {
                state.error = Some(err.to_string());
                state.show_error_modal = true;
                state.status = t!("commands.save_failed", err = err);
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
                        t!("commands.path_loaded_on_wcs", path = path.display())
                    } else {
                        t!("commands.path_loaded_not_moved", path = path.display())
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
                        t!("commands.path_loaded_on_wcs_suffix")
                    } else {
                        ""
                    };
                    state.status = if tools == 1 {
                        t!("commands.path_loaded_one", path = path.display(), n = n, tools = tools, placed = placed)
                    } else {
                        t!("commands.path_loaded_many", path = path.display(), n = n, tools = tools, placed = placed)
                    };
                }
                // Converted from inches: said beside it.
                if let Some(notes) = state.cam.toolpaths.get(&id).map(|t| t.notes.join(" ")).filter(|n| !n.is_empty()) {
                    state.status = format!("{} {notes}", state.status);
                }
                state.meshes_dirty = true;
                if let Some(sid) = state.cam.toolpath_objects.get(&id).copied() {
                    state.scene.set_selection(Some(sid));
                    if on_wcs {
                        if let Some(bb) = state.cam.active_toolpath_aabb() {
                            state.viewport.fit_bounds(&bb);
                            state.viewport.camera.set_pivot(bb.center());
                        }
                    } else if let Some(bb) = state.scene.get(sid).and_then(|o| o.bounding_box) {
                        state.viewport.fit_bounds(&bb);
                    }
                }
            }
            Err(err) => {
                state.error = Some(err.to_string());
                state.show_error_modal = true;
                state.status = t!("commands.toolpath_error", err = err);
            }
        }
    }
}

fn export_collision_report(state: &mut AppState, ctx: &mut CommandCtx) {
    if state.cam.last_path_scan.is_none() {
        if let Err(err) = state.cam.scan_active_path_collisions(Some(&state.cam_engine), &state.scene, false) {
            state.status = t!("commands.path_check_failed", err = err);
            return;
        }
    }
    if let Some(out) = ctx.dialogs.save_collision_report() {
        let name = state
            .cam
            .active_path()
            .map(|p| p.name.as_str())
            .unwrap_or(t!("commands.default_path_name"));
        let report = state.cam.last_path_scan.as_ref().unwrap();
        match crate::cam::save_collision_report(&out, report, name) {
            Ok(()) => {
                state.status = t!("commands.report_saved", path = out.display());
            }
            Err(err) => {
                state.error = Some(err.to_string());
                state.show_error_modal = true;
                state.status = t!("commands.report_failed", err = err);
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
        why.push(t!(
            "commands.refusal.collision",
            what = d.collision.label_de(),
            obstacle = d.obstacle_name
                .as_ref()
                .map_or(String::new(), |o| format!(" ({o})"))
        ));
    } else if matches!(d.collision, CollisionStatus::Unknown) {
        why.push(t!(
            "commands.refusal.collision_unchecked",
            detail = d.uncertainty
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
                None => t!("commands.refusal.no_holder", name = name),
                Some(_) => t!("commands.refusal.holder_unconfirmed", name = name),
            },
            "Fixture" => {
                t!("commands.refusal.fixture_unconfirmed").into()
            }
            "MachineTable" => t!("commands.refusal.no_table").into(),
            "WorkpieceBRep" => t!("commands.refusal.no_model").into(),
            _ => format!(
                "{}: {}",
                e.object_label,
                e.restriction_reason.as_deref().unwrap_or(t!("commands.refusal.not_proven"))
            ),
        };
        if !why.contains(&text) {
            why.push(text);
        }
    }
    if why.is_empty() {
        return t!("commands.refusal.blocked_technical", status = &d.gui_status, technical = technical);
    }
    let clear = if d.collision.is_rejecting() || matches!(d.collision, CollisionStatus::Unknown) {
        ""
    } else {
        t!("commands.refusal.no_collision_found")
    };
    t!("commands.refusal.blocked_list", clear = clear, list = why.join("\n• "))
}

/// LinuxCNC program frame of the export (start stop, approach, spindle dwell).
fn linuxcnc_post_for(
    state: &AppState,
    id: crate::scene::object_id::ToolpathId,
    prep: &crate::cam::export_fidelity::PreparedExport,
    frame: &crate::cam::wcs::WcsFrame,
    tool: Option<&crate::cam::tool::CuttingToolSpec>,
    script: &crate::cam::nc_post::Script,
) -> Result<crate::cam::linuxcnc_post::LinuxCncPost, String> {
    let tool = tool.ok_or(t!("commands.export.no_tool_bound"))?;
    let axis = state
        .cam_engine
        .operations
        .iter()
        .find(|o| o.toolpath_id == Some(id))
        .map_or(glam::DVec3::Z, |o| o.approach.normalize_or_zero());
    let safe_z = if prep.world_toolpath().is_simultaneous() {
        simultaneous_safe_z(state, prep)?
    } else {
        state.cam.checked_approach_height(
            &state.cam_engine,
            prep.world_toolpath(),
            frame,
            tool,
            axis,
            &state.scene,
        )?
    };
    let max = state.cam.tool_library.machine.spindle_rpm_max;
    if let Some(s) = prep
        .world_toolpath()
        .points
        .iter()
        .filter_map(|p| p.spindle_rpm)
        .find(|s| *s > max + 0.5)
    {
        return Err(t!(
            "commands.export.rpm_over_max",
            s = format!("{s:.0}"),
            max = format!("{max:.0}")
        ));
    }
    // Gewindebohren: only when the machine profile says how (encoder or
    // floating holder).
    let tap = (tool.kind == crate::cam::tool::ToolKind::Tap).then_some((state.cam.tool_library.machine.tapping, tool.thread_pitch));
    if tap.is_some_and(|(m, _)| m == crate::cam::tapping::TappingMode::Unset) {
        return Err(t!("commands.export.tapping_unset").into());
    }
    // What the control's post script cannot write.
    let machine = &state.cam.tool_library.machine;
    let (caps, control) = (&script.caps, script.description.as_str());
    match tap.map(|(m, _)| m) {
        Some(crate::cam::tapping::TappingMode::Rigid) if !caps.rigid_tapping => return Err(t!("nc_post.no_rigid_tapping", c = control)),
        Some(crate::cam::tapping::TappingMode::Floating) if !caps.floating_tapping => return Err(t!("nc_post.no_floating_tapping", c = control)),
        _ => {}
    }
    if prep.world_toolpath().is_simultaneous() && !caps.simultaneous {
        return Err(t!("nc_post.no_simultaneous", c = control));
    }
    match machine.tool_change {
        crate::cam::tool_library::ToolChangeMode::ManualTouchOff if !caps.manual_tool_change => return Err(t!("nc_post.no_manual", c = control)),
        crate::cam::tool_library::ToolChangeMode::M6ToolTable if !caps.m6 => return Err(t!("nc_post.no_m6", c = control)),
        crate::cam::tool_library::ToolChangeMode::M6ToolTable if machine.m6_g43 && !caps.length_offset => return Err(t!("nc_post.no_g43", c = control)),
        _ => {}
    }
    let measure = if machine.measures_tools() {
        if !script.tool_sensor() {
            return Err(t!("tool_sensor.not_here", c = control));
        }
        let b = machine.sensor_block(tool.diameter, tool.corner_radius)?;
        Some((b, machine.tool_sensor.is_wide(tool.diameter).then(|| machine.tool_sensor.edge.label())))
    } else {
        None
    };
    let number = tool.pocket.map_or(String::new(), |n| format!("T{n} "));
    let mount = tool.mount.as_ref().map_or(String::new(), |m| {
        t!("commands.export.tool_mount", holder = &m.holder, stickout = format!("{:.1}", m.stickout))
    });
    Ok(crate::cam::linuxcnc_post::LinuxCncPost {
        tool_label: format!("{number}{}{mount}", tool.name),
        safe_z,
        spindle_start_s: state.cam.tool_library.machine.spindle_start_s,
        tool_change: state.cam.tool_library.machine.tool_change,
        g43: state.cam.tool_library.machine.m6_g43,
        tool_number: tool.pocket,
        tapping: tap,
        // A control without drilling cycles or arcs gets the moves.
        drill_cycles: machine.drill_cycles && caps.drill_cycles && tool.kind.is_drill(),
        arcs: machine.arcs && caps.arcs,
        comp: cutter_comp_for(state, id, prep, frame, tool, script)?,
        measure,
    })
}

/// Radius compensation for the wear where the operation asks for it: round
/// which of the released moves, or why there is no program with it.
fn cutter_comp_for(
    state: &AppState,
    id: crate::scene::object_id::ToolpathId,
    prep: &crate::cam::export_fidelity::PreparedExport,
    frame: &crate::cam::wcs::WcsFrame,
    tool: &crate::cam::tool::CuttingToolSpec,
    script: &crate::cam::nc_post::Script,
) -> Result<Option<crate::cam::cutter_comp::Plan>, String> {
    use crate::cam::cutter_comp as cc;
    let Some(op) = state.cam_engine.operations.iter().find(|o| o.toolpath_id == Some(id)) else { return Ok(None) };
    let Some(value) = op.cutter_comp.filter(|_| op.can_compensate()) else { return Ok(None) };
    if !script.caps.cutter_compensation {
        return Err(t!("cutter_comp.not_here", c = script.description.as_str()));
    }
    if nc_unit(state) != crate::cam::nc_post::NcUnit::Mm {
        return Err(t!("cutter_comp.mm_only").into());
    }
    let table = script.caps.comp_table();
    if table && value.abs() > 1e-9 {
        return Err(t!("cutter_comp.table_value").into());
    }
    let f = state.cam_engine.feature(op.feature_id).ok_or_else(|| t!("cutter_comp.no_edge").to_string())?;
    // The outline across the tool axis: the frame's Z.
    if frame.tool_axis().dot(f.orientation.normalize_or_zero()) < 1.0 - 1e-6 {
        return Err(t!("cutter_comp.no_edge").into());
    }
    let edge: Vec<glam::DVec3> = if op.kind == crate::cam::OperationKind::Drilling {
        cc::circle(frame.world_to_wcs(f.position), 0.5 * f.dimensions.primary)
    } else {
        f.boundary_polyline.iter().map(|p| frame.world_to_wcs(*p)).collect()
    };
    let plan = cc::plan(prep.wcs_points(), &edge, 0.5 * tool.diameter, value)?;
    if table && !cc::fits_short_look_ahead(prep.wcs_points(), &plan) {
        return Err(t!("cutter_comp.look_ahead").into());
    }
    Ok(Some(plan))
}

/// First approach height of a 4-axis simultaneous path (program Z in the
/// base offset): above everything that turns with the part — stock and
/// fixtures, at their largest distance from the axis — and the first point.
fn simultaneous_safe_z(state: &AppState, prep: &crate::cam::export_fidelity::PreparedExport) -> Result<f64, String> {
    let w = prep.world_toolpath().rotary.ok_or_else(|| t!("wrap.no_axis").to_string())?;
    let base = *state.cam_engine.wcs.frame(crate::cam::wcs::WcsSlot::G54);
    let dist = |p: glam::DVec3| {
        let d = p - w.point;
        (d - w.dir * d.dot(w.dir)).length()
    };
    let mut boxes = vec![state.cam.stock.as_ref().ok_or(t!("session.export_no_stock"))?.aabb];
    for (i, oid) in state.cam.fixture_ids(&state.scene).iter().enumerate() {
        boxes.push(
            crate::cam::session::world_aabb_of(&state.scene, *oid)
                .ok_or_else(|| t!("session.export_fixture_no_geometry", n = i + 1))?,
        );
    }
    let mut reach: f64 = 0.0;
    for b in &boxes {
        for i in 0..8 {
            reach = reach.max(dist(glam::DVec3::new(
                if i & 1 == 0 { b.min.x } else { b.max.x },
                if i & 2 == 0 { b.min.y } else { b.max.y },
                if i & 4 == 0 { b.min.z } else { b.max.z },
            )));
        }
    }
    let axis_z = base.world_to_wcs(w.point).z;
    let first = prep.wcs_points().first().ok_or(t!("session.export_empty_path"))?.position.z;
    let top = (axis_z + reach).max(first);
    Ok(crate::geometry::portable::round_up_to(top + crate::cam::linuxcnc_post::APPROACH_CLEARANCE_MM, 4))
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
        return Err(t!(
            "commands.export.other_tool",
            t = t,
            checked = pocket.map_or(t!("commands.export.no_t_number").into(), |n| format!("T{n}"))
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
    state.cam.assert_body_roles(&state.cam_engine, &state.scene, state.document.as_ref(), active_id)?;
    state.cam.assert_path_features(&state.cam_engine, active_id)?;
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
            return Err(t!(
                "commands.export.profile_unsupported",
                kind = tool.kind.label(),
                r = format!("{:.3}", tool.corner_radius)
            ));
        }
        if matches!(tool.kind, crate::cam::tool::ToolKind::BallMill) && tool.flute_length + 1e-9 < tool.diameter * 0.5 {
            return Err(t!(
                "commands.export.ball_flute_short",
                flute = format!("{:.3}", tool.flute_length),
                r = format!("{:.3}", tool.diameter * 0.5)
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
        return Err(t!("commands.export.no_cutting_move").into());
    }
    export_prechecks(state, active_id, bound_tool)?;
    assert_path_uses_checked_tool(tp, bound_tool)?;
    state
        .cam
        .assert_hole_export_allowed(active_id, &state.cam_engine)?;
    // 4-axis simultaneous (Abwickeln): its own checks, each point in the
    // pose of its angle.
    if tp.is_simultaneous() {
        return resolve_simultaneous_export(state, active_id, tp, requested, bound_tool);
    }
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
                t!("commands.export.preflight_no_verdict").to_string()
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
                                return Err(t!(
                                    "commands.export.rejected",
                                    why = crate::cam::job_identity::StaleReason::OccupancyChanged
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
                    state.cam.assert_part_intact(
                        &state.cam_engine,
                        &state.scene,
                        state.document.as_ref(),
                        prep.world_toolpath(),
                        &tool,
                        axis,
                    )?;
                    let permit = crate::cam::export_safety::issue_rest_export_permit(
                        status,
                        &verdict,
                        Some(prep.as_ref()),
                    )?;
                    return Ok((prep, permit));
                }
                return Err(t!("commands.export.wcs_differs").into());
            }
            return Err(t!("commands.export.preflight_no_prepared").into());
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
        t!("commands.export.classical_no_tool").to_string()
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
    state.cam.assert_part_intact(
        &state.cam_engine,
        &state.scene,
        state.document.as_ref(),
        prep.world_toolpath(),
        tool,
        axis,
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

/// Abwickeln (accepted 2026-12-09): export of a 4-axis simultaneous path.
/// Needs the configured rotary axis with its centre in G54 (the program
/// turns the coordinates about it) and a postprocessor that writes it; the
/// path is released in the base offset G54 with an angle per block. Checks:
/// the wrapped path's own rules on the released points, the finished part,
/// work envelope and table with each point turned by its angle (the tool
/// vertical there), rest material and fixtures (they turn with the part)
/// with the tool axis of every segment, then the classical coverage.
fn resolve_simultaneous_export(
    state: &mut AppState,
    active_id: crate::scene::object_id::ToolpathId,
    tp: &crate::cam::toolpath::Toolpath,
    requested: &crate::cam::wcs::WcsFrame,
    bound_tool: Option<&crate::cam::tool::CuttingToolSpec>,
) -> Result<
    (
        std::sync::Arc<crate::cam::export_fidelity::PreparedExport>,
        crate::cam::export_safety::ExportSafetyPermit,
    ),
    String,
> {
    use crate::cam::machine_kinematics::RotaryConfig;
    let kin = state.cam_engine.machine_kinematics;
    let RotaryConfig::Configured(a) = kin.rotary else {
        return Err(t!("wrap.no_rotary").into());
    };
    if !kin.postprocessor_rotary_output {
        return Err(t!("commands.export.wrap_no_post").into());
    }
    let c = a.center_wcs.ok_or_else(|| t!("wrap.no_centre").to_string())?;
    let base = *state.cam_engine.wcs.frame(crate::cam::wcs::WcsSlot::G54);
    if (requested.origin - base.origin).length() > 1e-9 || requested.orientation.dot(base.orientation).abs() < 1.0 - 1e-12 {
        return Err(t!("commands.export.wrap_frame").into());
    }
    let tool = bound_tool.ok_or_else(|| t!("commands.export.classical_no_tool").to_string())?;
    let op = state
        .cam_engine
        .operations
        .iter()
        .find(|o| o.toolpath_id == Some(active_id))
        .cloned()
        .ok_or_else(|| t!("commands.export.no_op_with_path").to_string())?;
    let feature = state.cam_engine.feature(op.feature_id).cloned().ok_or_else(|| t!("wrap.no_outline").to_string())?;
    let mut job = state.cam_engine.wrap_job(&feature, state.cam.stock.as_ref())?;
    let turned = op.kind == crate::cam::OperationKind::ProfileTurning;
    if turned {
        job.turned = state.cam.turned_stock_before(&state.cam_engine, op.id, &job);
    }
    let same = tp.rotary.as_ref().is_some_and(|r| {
        (r.point - job.axis.point).length() < 1e-6 && (r.dir - job.axis.dir).length() < 1e-9 && (r.up - job.axis.up).length() < 1e-9
    });
    if !same {
        return Err(t!("wrap.other_axis").into());
    }
    let rot = crate::cam::export_fidelity::RotaryExport { name: a.name, axis_machine: a.axis_machine, center_wcs: c, reversed: a.reversed };
    let mut prep = crate::cam::export_fidelity::PreparedExport::prepare_ex(tp, &base, Some(rot))?;
    prep.validate_roundtrip()?;
    if let Some((lo, hi)) = a.limits_deg {
        if let Some(th) = prep.wcs_points().iter().filter_map(|p| p.rotary_deg).map(|th| rot.program_angle(th)).find(|th| *th < lo - 1e-9 || *th > hi + 1e-9) {
            return Err(t!(
                "commands.export.wrap_limits",
                axis = a.name.label(),
                angle = format!("{th:.3}"),
                lo = format!("{lo:.1}"),
                hi = format!("{hi:.1}")
            ));
        }
    }
    // Layers that start at a cut mantle need that cut in the program.
    if let Some(c) = job.cleared {
        let cut = state
            .cam_engine
            .operation(c.op)
            .and_then(|o| o.toolpath_id)
            .is_some_and(|t| state.cam.toolpaths.contains_key(&t) && !state.cam.outdated_ops.contains(&c.op));
        if !cut {
            return Err(t!("commands.export.mantle_missing").into());
        }
    }
    // The wrapped path's rules on the points as released.
    let stepdown = if op.stepdown > 1e-6 { op.stepdown } else { 1.0 };
    // A point is fed in along the V.
    let slope = if crate::cam::wrap::fed_along_the_v(op.kind, tool) {
        f64::INFINITY
    } else {
        crate::cam::entry_calc::effective_entry_slope(op.entry.slope, tool).0
    };
    let round_mesh = op.kind == crate::cam::OperationKind::RotaryMesh;
    let why = if round_mesh {
        // Rundum 3D: radial axis, rapids outside (tips on the part by
        // construction).
        crate::cam::rotary_mesh::check_mesh_path(prep.world_toolpath(), job.clear_radius())
    } else if turned {
        // Profil drehfräsen: against the part's envelope from the B-Rep and
        // the material the roughing before left (the display mesh lies off a
        // cove by its sag: no mesh check).
        crate::cam::toolpath_gen::profile_turning::check(
            &job,
            tool,
            op.rough_finish == crate::cam::operations::RoughFinish::Finish,
            stepdown,
            slope,
            prep.world_toolpath(),
        )
    } else {
        let floor = match crate::cam::toolpath_gen::wrapped_floor_for(op.kind, op.depth, &job, tool, prep.world_toolpath()) {
            Ok(f) => f,
            Err(why) => return Err(t!("session.export_blocked", why = why)),
        };
        crate::cam::wrap::check_wrapped_path(
            prep.world_toolpath(),
            floor,
            job.layer_top((tool.diameter * 0.5).max(0.1)),
            job.rapid_radius(op.kind, (tool.diameter * 0.5).max(0.1)),
            stepdown,
            slope,
        )
    };
    if let Some(why) = why {
        return Err(t!("session.export_blocked", why = why));
    }
    // The finished part, the tool axis of every segment.
    state.cam.assert_part_intact(&state.cam_engine, &state.scene, state.document.as_ref(), prep.world_toolpath(), tool, job.axis.up)?;
    state.cam.assert_export_motion_safe(&state.cam_engine, prep.world_toolpath(), tool, job.axis.up, &state.scene)?;
    let setup = op.setup_id.and_then(|id| state.cam_engine.setup(id)).cloned();
    let brep = state.document.as_ref().map(|d| d.bodies.iter().any(|b| b.occt_shape.is_present())).unwrap_or(false);
    let diagnosis = state
        .cam
        .assess_classical_export_prepared(&prep, tool, job.axis.up, true, &state.scene, brep, setup.as_ref())?;
    let permit = crate::cam::export_safety::issue_classical_export_permit_from_diagnosis(&diagnosis, &prep)
        .map_err(|e| export_refusal_text(&diagnosis, tool, &e))?;
    Ok((std::sync::Arc::new(prep), permit))
}

/// File ending proposed for the NC program: `ngc` for LinuxCNC and its
/// QtPlasmaC (its GUIs list `.ngc` by default — Probe Basic did not open
/// `.nc`), `h` for Heidenhain's Klartext, `nc` for the other controls.
pub(crate) fn nc_extension(m: &crate::cam::tool_library::MachineProfile) -> &'static str {
    if m.process.is_cutter() || m.post.eq_ignore_ascii_case("linuxcnc") {
        "ngc"
    } else if is_heidenhain(m) {
        "h"
    } else {
        "nc"
    }
}

/// A Heidenhain knows Klartext by the ending `.h` (also for a script the user
/// made from the shipped one, under a name beginning like it).
fn is_heidenhain(m: &crate::cam::tool_library::MachineProfile) -> bool {
    !m.process.is_cutter() && m.post.to_ascii_lowercase().starts_with("heidenhain")
}

/// Why the control may not open the written NC program: LinuxCNC, Probe
/// Basic and QtPlasmaC list only `.ngc` unless the machine's INI file names
/// other endings (PROGRAM_EXTENSION). `None`: the ending fits.
pub(crate) fn nc_ending_note(m: &crate::cam::tool_library::MachineProfile, out: &std::path::Path) -> Option<String> {
    let ending = out.extension().map(|e| e.to_string_lossy().into_owned()).unwrap_or_default();
    if is_heidenhain(m) && !ending.eq_ignore_ascii_case("h") {
        let name = out.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        return Some(t!("commands.export.ending_h", name = name));
    }
    (nc_extension(m) == "ngc" && !ending.eq_ignore_ascii_case("ngc")).then(|| {
        let name = out.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        t!("commands.export.ending", name = name)
    })
}

/// After an NC program was written: the note on its ending, as a notice
/// and in the status line.
fn warn_nc_ending(state: &mut AppState, out: &std::path::Path) {
    if let Some(note) = nc_ending_note(&state.cam.tool_library.machine, out) {
        state.status.push_str(&format!(" · {}", t!("commands.export.ending_title")));
        state.show_notice(t!("commands.export.ending_title"), note);
    }
}

/// File name proposed for the NC program: with several clampings it
/// names the one exported (each clamping has a program of its own).
pub(crate) fn program_stem(state: &AppState) -> String {
    match state.clamping_names() {
        Some((_, k)) => format!("toolpath_{}", t!("clamping.file_stem", n = k + 1)),
        None => "toolpath".into(),
    }
}

fn export_toolpath(state: &mut AppState, ctx: &mut CommandCtx, wcs: bool) {
    // Plasma: always the whole QtPlasmaC program.
    if state.cam.is_plasma() {
        return export_program(state, ctx, false);
    }
    if let Some(out) = ctx.dialogs.save_program(&program_stem(state), nc_extension(&state.cam.tool_library.machine)) {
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
                // A single path file neither releases nor positions the rotary
                // axis: simultaneous paths only in the NC program.
                if tp.is_simultaneous() {
                    let msg = t!("commands.export.wrap_single").to_string();
                    state.show_notice(t!("commands.export.blocked"), msg.clone());
                    state.status = msg;
                    return;
                }
                let machine_axis_ok = true;
                let mut bound_tool: Option<crate::cam::tool::CuttingToolSpec> = None;
                if let Some(op) = linked_op {
                    let setup = op.setup_id.and_then(|sid| state.cam_engine.setup(sid));
                    if let Some(pos) = setup.and_then(|s| s.rotary_position) {
                        let msg = t!(
                            "commands.export.rotary_setup",
                            axis = pos.axis.label(),
                            angle = format!("{:.3}", pos.angle_deg)
                        );
                        state.show_notice(t!("commands.export.blocked"), msg.clone());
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
                    // a path without setup) decides frame and offset word; with
                    // a zero per raw block that of its block.
                    let own = match wcs.then(|| block_zero_of_path(state, id)).transpose() {
                        Ok(z) => z.flatten(),
                        Err(msg) => {
                            state.show_notice(t!("commands.export.blocked"), msg.clone());
                            state.status = msg;
                            return;
                        }
                    };
                    let (requested, slot) = if let Some(z) = own {
                        (z.frame, Some(z.slot))
                    } else if wcs {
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
                    if let Some(slot) = slot.filter(|_| own.is_none()) {
                        let shared = state.cam_engine.setups.iter().find(|s| {
                            s.wcs_slot == slot
                                && ((s.frame.origin - requested.origin).length() > 1e-6
                                    || s.frame.orientation.dot(requested.orientation).abs()
                                        < 1.0 - 1e-12)
                        });
                        if let Some(s) = shared {
                            let msg = t!(
                                "commands.export.offset_shared",
                                slot = slot.label(),
                                name = &s.name
                            );
                            state.show_notice(t!("commands.export.blocked"), msg.clone());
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
                        Ok((prep, permit)) => post_script(state)
                            .and_then(|script| {
                                let post = linuxcnc_post_for(state, id, &prep, &requested, bound_tool.as_ref(), &script)?;
                                let info = program_info(state, vec![section_info(&tp.name, bound_tool.as_ref(), slot, None)]);
                                Ok((post, script, info))
                            })
                            .map_err(crate::cam::toolpath_export::ToolpathExportError::Safety)
                            .and_then(|(post, script, info)| {
                                crate::cam::toolpath_export::save_prepared_export_in_slot(
                                    &out,
                                    &prep,
                                    &permit,
                                    slot,
                                    Some(&post),
                                    Some((&script, &info)),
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
                            t!("commands.export.done_wcs", path = out.display())
                        } else {
                            t!("commands.export.done_world", path = out.display())
                        };
                        state.status.push_str(unit_suffix(state));
                        if let Some(n) = envelope_unchecked_note(state) {
                            state.status.push_str(&format!(" · {n}"));
                        }
                        warn_nc_ending(state, &out);
                    }
                    Err(err) => {
                        state.show_notice(t!("commands.export.blocked"), err.to_string());
                        let text = one_line(&err.to_string());
                        state.status = if text.starts_with(t!("commands.export.blocked")) {
                            text
                        } else {
                            t!("commands.export.error", text = text)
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
    // Refused before a file is asked for.
    if state.cam.is_plasma() {
        if let Err(e) = plasma_export_fits(state) {
            state.show_notice(t!("commands.export.blocked"), e.clone());
            state.status = one_line(&e);
            return;
        }
    }
    // The laser engraves and cuts with different power: a program for each,
    // both made before the first file is written.
    let parts = if state.cam.is_laser() { cutter_parts(state, only_setup) } else { Vec::new() };
    let mut programs: Vec<(String, Result<String, String>)> = Vec::new();
    if parts.len() > 1 {
        for engrave in parts {
            let what = if engrave { t!("plasma.stem_engrave") } else { t!("plasma.stem_cut") };
            programs.push((format!("{}_{what}", program_stem(state)), build_plasma_program(state, only_setup, Some(engrave))));
        }
        if let Some(e) = programs.iter().find_map(|p| p.1.as_ref().err()).cloned() {
            programs = vec![(program_stem(state), Err(e))];
        }
    }
    let mut written: Option<std::path::PathBuf> = None;
    let mut done: Vec<String> = Vec::new();
    let mut result: Result<(), String> = Ok(());
    if programs.is_empty() {
        let Some(out) = ctx.dialogs.save_program(&program_stem(state), nc_extension(&state.cam.tool_library.machine)) else {
            return;
        };
        result = build_program(state, only_setup)
            .and_then(|text| crate::cam::toolpath_export::write_gcode_atomic(&out, &text).map_err(|e| e.to_string()));
        done.push(out.display().to_string());
        written = Some(out);
    } else {
        for (stem, text) in programs {
            let text = match text {
                Ok(t) => t,
                Err(e) => {
                    result = Err(e);
                    break;
                }
            };
            let Some(out) = ctx.dialogs.save_program(&stem, nc_extension(&state.cam.tool_library.machine)) else { continue };
            // The same file twice: the second would replace the first.
            if written.as_ref() == Some(&out) {
                result = Err(t!("plasma.same_file").into());
                break;
            }
            result = crate::cam::toolpath_export::write_gcode_atomic(&out, &text).map_err(|e| e.to_string());
            if result.is_err() {
                break;
            }
            done.push(out.display().to_string());
            written = Some(out);
        }
    }
    let Some(out) = written.or_else(|| result.is_err().then(Default::default)) else { return };
    match result {
        Ok(()) => {
            state.status = t!("commands.export.program_done", path = done.join(" · "));
            state.status.push_str(unit_suffix(state));
            // An earlier export message no longer holds.
            state.error = None;
            state.error_title = None;
            state.show_error_modal = false;
            let (missing, total) = ops_missing_in_program(state, only_setup);
            if !missing.is_empty() {
                let head = t!("commands.export.missing_ops", n = missing.len(), total = total);
                state.status = format!("{head} · {}", state.status);
                let list: String = missing.iter().map(|(name, why)| format!("• {name}: {why}\n")).collect();
                let mut msg = format!("{head}\n\n{list}\n{}", t!("commands.export.missing_ops_hint", path = out.display()));
                // One window for both notes.
                if let Some(note) = nc_ending_note(&state.cam.tool_library.machine, &out) {
                    msg.push_str(&format!("\n\n{note}"));
                }
                state.show_notice(t!("commands.export.missing_ops_title"), msg);
            } else {
                warn_nc_ending(state, &out);
            }
            if let Some(n) = envelope_unchecked_note(state) {
                state.status.push_str(&format!(" · {n}"));
            }
        }
        Err(e) => {
            let msg = if e.starts_with("Export") { e } else { t!("commands.export.refused", e = e) };
            state.show_notice(t!("commands.export.blocked"), msg.clone());
            state.status = one_line(&msg);
        }
    }
}

/// The program that measures the tool in the spindle on the length sensor
/// (Setup → tool change), into a file the user names.
pub(crate) fn save_measuring_program(state: &mut AppState, dialogs: &mut dyn FileDialogs) {
    let made = post_script(state).and_then(|script| {
        let m = &state.cam.tool_library.machine;
        if !script.tool_sensor() {
            return Err(t!("tool_sensor.not_here", c = script.description.as_str()));
        }
        Ok(m.sensor_block(0.0, 0.0)?.program())
    });
    let text = match made {
        Ok(t) => t,
        Err(e) => {
            state.show_notice(t!("tool_sensor.no_program"), e.clone());
            state.status = one_line(&e);
            return;
        }
    };
    let Some(out) = dialogs.save_program(t!("tool_sensor.stem"), nc_extension(&state.cam.tool_library.machine)) else { return };
    state.status = match crate::cam::toolpath_export::write_gcode_atomic(&out, &text) {
        Ok(()) => t!("tool_sensor.saved", path = out.display()),
        Err(e) => e.to_string(),
    };
}

/// What the enabled operations of the thermal cutter do, in the order of the
/// programs: `true` engrave, `false` cut.
fn cutter_parts(s: &AppState, only_setup: bool) -> Vec<bool> {
    let setup = s.cam_engine.selected_setup;
    let ops: Vec<bool> = s
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.enabled && o.kind == crate::cam::OperationKind::PlasmaCutting && (!only_setup || o.setup_id == setup))
        .map(|o| o.laser_engrave)
        .collect();
    [true, false].into_iter().filter(|k| ops.contains(k)).collect()
}

/// Plasma machine: one QtPlasmaC program of the plasma cuttings in plan
/// order, in the base offset G54 (the plate seen from above).
/// `part`: under the laser only the engravings (`true`) or only the cuts.
fn build_plasma_program(state: &mut AppState, only_setup: bool, part: Option<bool>) -> Result<String, String> {
    use crate::cam::OperationKind;
    plasma_export_fits(state)?;
    // Another process or other values of the cut chart: another kerf.
    if state.check_path_inputs() > 0 {
        return Err(t!("plasma.paths_outdated").into());
    }
    let kinds = cutter_parts(state, only_setup);
    if part.is_none() && kinds.len() > 1 {
        return Err(t!("plasma.two_programs").into());
    }
    let engrave = part.unwrap_or(kinds == [true]);
    if engrave && !state.cam.is_laser() {
        return Err(t!("drawing.why_plasma").into());
    }
    let mut m = state.cam.tool_library.machine.cutter().material().cloned().ok_or_else(|| t!("plasma.no_material").to_string())?;
    // The process decides how the program is written, not the line.
    m.laser = state.cam.is_laser().then(|| m.laser.unwrap_or_default());
    if engrave {
        m = m.engraving();
    }
    let frame = *state.cam_engine.wcs.frame(crate::cam::wcs::WcsSlot::G54);
    if (frame.orientation * glam::DVec3::Z).dot(glam::DVec3::Z) < 1.0 - 1e-9 {
        return Err(t!("plasma.frame_tilted").into());
    }
    let selected = state.cam_engine.selected_setup;
    let mut paths = Vec::new();
    let mut other = Vec::new();
    for oid in state.cam_engine.operation_order.clone() {
        let Some(op) = state.cam_engine.operation(oid) else { continue };
        if !op.enabled || (only_setup && op.setup_id != selected) {
            continue;
        }
        if op.kind != OperationKind::PlasmaCutting {
            other.push(op.name.clone());
            continue;
        }
        if op.laser_engrave != engrave {
            continue;
        }
        if let Some(tp) = op.toolpath_id.and_then(|t| state.cam.toolpaths.get(&t)) {
            state.cam.assert_path_features(&state.cam_engine, tp.id)?;
            paths.push(tp.clone());
        }
    }
    if !other.is_empty() {
        return Err(t!("plasma.milling_ops", list = other.join(", ")).into());
    }
    if paths.is_empty() {
        return Err(t!("plasma.nothing_to_cut").into());
    }
    // The travel from Setup → Arbeitsraum: no point of a cut outside it
    // (X/Y and the top; the arc goes through the sheet below Z 0).
    if let Some(env) = state.cam.work_envelope_active().copied() {
        const EPS: f64 = 1e-6;
        let outside = |p: glam::DVec3| {
            p.x < env.min.x - EPS || p.y < env.min.y - EPS || p.x > env.max.x + EPS || p.y > env.max.y + EPS || p.z > env.max.z + EPS
        };
        if let Some(p) = paths
            .iter()
            .flat_map(|tp| tp.points.iter().map(move |p| crate::cam::plasma::machine_position(tp, p)))
            .find(|p| outside(*p))
        {
            return Err(t!(
                "session.export_outside_envelope",
                x = format!("{:.2}", p.x),
                y = format!("{:.2}", p.y),
                z = format!("{:.2}", p.z)
            )
            .into());
        }
    }
    let title = program_header(state);
    let refs: Vec<&crate::cam::toolpath::Toolpath> = paths.iter().collect();
    // A tube turns the rotary axis.
    let on_tube = paths.iter().any(|tp| tp.is_simultaneous() || tp.rotary.is_some());
    let tube = state.document.as_ref().filter(|_| on_tube).and_then(|d| state.cam.plasma_tube(&state.scene, d));
    let mode = state.cam.tool_library.machine.cutter().tube_program;
    let rotary = match &state.cam_engine.machine_kinematics.rotary {
        crate::cam::machine_kinematics::RotaryConfig::Configured(a) if on_tube => {
            Some(crate::cam::plasma::TubeOut { letter: a.name.label(), reversed: a.reversed, tube: tube.as_ref(), mode, engraved: refs.iter().find_map(|tp| tp.rotary).filter(|_| engrave) })
        }
        _ => None,
    };
    if rotary.is_none() && paths.iter().any(|tp| tp.is_simultaneous()) {
        return Err(t!("nc.rotary_no_axis").into());
    }
    let checked = crate::cam::plasma::qtplasmac_program(&refs, &m, |p| frame.world_to_wcs(p), &title, rotary);
    // Written by the plasma post script, read back and compared.
    let script = post_script(state)?;
    let mut info = program_info(state, Vec::new());
    (info.clamp, info.unclamp) = (String::new(), String::new());
    crate::cam::nc_post::post(&script, &checked, &info)
}

/// Enabled operations the NC program leaves out because they have no path
/// (name, why), and how many it should hold. Switched off, or nothing left
/// to cut: not missing.
fn ops_missing_in_program(state: &AppState, only_setup: bool) -> (Vec<(String, String)>, usize) {
    use crate::app::op_status::{OpStatus, op_status};
    let selected = state.cam_engine.selected_setup;
    let mut missing = Vec::new();
    let mut total = 0;
    for op in state.cam_engine.operation_order.iter().filter_map(|o| state.cam_engine.operation(*o)) {
        if !op.enabled || (only_setup && op.setup_id != selected) {
            continue;
        }
        let has_path = op.toolpath_id.is_some_and(|t| state.cam.toolpaths.contains_key(&t));
        if !has_path {
            let status = op_status(&state.cam, op);
            if matches!(status, OpStatus::NothingToCut(_)) {
                continue;
            }
            let why = match status.reason().filter(|r| !r.is_empty()) {
                Some(r) => one_line(r),
                // A path that is gone although the status still counts it.
                None if op.toolpath_id.is_some() => OpStatus::NoPath.label().to_string(),
                None => status.label().to_string(),
            };
            missing.push((op.name.clone(), why));
        }
        total += 1;
    }
    (missing, total)
}

/// The export checks the work envelope only when it is entered (Setup →
/// Arbeitsraum, machine data); said in the status and the program.
fn envelope_unchecked_note(state: &AppState) -> Option<&'static str> {
    (state.cam.work_envelope_enabled && state.cam.work_envelope.is_none()).then(|| t!("commands.export.envelope_unchecked"))
}

/// Local date and time of the export, "YYYY-MM-DD HH:MM".
fn export_date() -> String {
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
    let t = now as libc::time_t;
    let mut tm: libc::tm = unsafe { std::mem::zeroed() };
    // SAFETY: `t` and `tm` are valid for the call; localtime_r/localtime_s are thread-safe.
    #[cfg(not(windows))]
    if unsafe { libc::localtime_r(&t, &mut tm) }.is_null() {
        return String::new();
    }
    #[cfg(windows)]
    if unsafe { libc::localtime_s(&mut tm, &t) } != 0 {
        return String::new();
    }
    format!("{:04}-{:02}-{:02} {:02}:{:02}", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min)
}

/// The file the user loaded for the STEP the import made of it:
/// `platte_dxf_5mm.step` → `platte.dxf`, `teil_stl.step` and
/// `teil_relief.step` (`…_from_inch.step`) → `teil.stl`; any other name as it
/// is.
pub(crate) fn loaded_file_name(step: &str) -> String {
    let lower = step.to_ascii_lowercase();
    let Some(stem) = lower.strip_suffix(".step").map(|s| &step[..s.len()]) else {
        return step.to_string();
    };
    if let Some(i) = stem.rfind("_dxf_") {
        let mm = &stem[i + 5..];
        if mm.strip_suffix("mm").is_some_and(|n| !n.is_empty() && n.chars().all(|c| c.is_ascii_digit() || c == '_')) {
            return format!("{}.dxf", &stem[..i]);
        }
    }
    let made = stem.strip_suffix(crate::cad::stl::FROM_INCH).unwrap_or(stem);
    for tail in ["_relief", "_stl"] {
        if let Some(base) = made.strip_suffix(tail).filter(|b| !b.is_empty()) {
            return format!("{base}.stl");
        }
    }
    step.to_string()
}

/// The program's first comment: the loaded file (name only) and the date.
fn program_header(state: &AppState) -> String {
    let name = state
        .last_path
        .clone()
        .or_else(|| state.document.as_ref().map(|d| d.source_path.clone()))
        .and_then(|p| p.file_name().map(|n| loaded_file_name(&n.to_string_lossy())))
        .unwrap_or_else(|| "-".into());
    // Several clampings: which one this program is for.
    let name = match state.clamping_names() {
        Some((names, k)) => format!("{name}  {}", t!("clamping.program_comment", name = names[k].clone(), total = names.len())),
        None => name,
    };
    t!("commands.export.program_header", name = name, date = export_date()).to_string()
}

pub(crate) fn build_program(state: &mut AppState, only_setup: bool) -> Result<String, String> {
    if state.cam.is_plasma() {
        return build_plasma_program(state, only_setup, None);
    }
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
    let mut infos = Vec::new();
    let script = post_script(state)?;
    let mut confirmations: Vec<String> = Vec::new();
    let mut a_now: Option<f64> = None;
    for oid in order {
        let Some(op) = state.cam_engine.operation(oid).cloned() else { continue };
        if !op.enabled || (only_setup && op.setup_id != selected) {
            continue;
        }
        let Some(id) = op.toolpath_id.filter(|t| state.cam.toolpaths.contains_key(t)) else { continue };
        let mut tp = state.cam.toolpaths[&id].clone();
        // An endless axis: a simultaneous path turned by whole turns to
        // start where the axis stands after the section before (the same
        // cut; not wound back over all the turns of a helix in rapid).
        if let (Some(now), true) = (a_now, rotary.is_some_and(|a| a.limits_deg.is_none())) {
            if let Some(first) = tp.points.iter().find_map(|p| p.rotary_deg) {
                let turns = 360.0 * ((now - first) / 360.0).round();
                if turns != 0.0 {
                    for p in &mut tp.points {
                        if let Some(a) = p.rotary_deg.as_mut() {
                            *a += turns;
                        }
                    }
                }
            }
        }
        let setup = op.setup_id.and_then(|sid| state.cam_engine.setup(sid)).cloned();
        let named = |e: String| format!("{}: {e}", op.name);
        let tool = op.tool_id.and_then(|t| state.cam.tools.get(&t)).cloned().ok_or_else(|| named(t!("commands.export.no_tool").into()))?;
        // Axis, rotary, profile, ball mill: in `export_prechecks` (W1.4).
        export_prechecks(state, id, Some(&tool)).map_err(named)?;
        let pos = setup.as_ref().and_then(|s| s.rotary_position);
        let simultaneous = tp.is_simultaneous();
        let own = block_zero_of_path(state, id).map_err(named)?;
        // Frame and offset: one offset on the axis (centre known) or the
        // setup's own; 4-axis simultaneous: the base offset (each block
        // turned by its angle).
        let (frame, slot) = match (pos, rotary.and_then(|a| a.center_wcs.map(|c| (a, c)))) {
            _ if own.is_some() => own.map(|z| (z.frame, z.slot)).unwrap_or_default(),
            _ if simultaneous => (*state.cam_engine.wcs.frame(WcsSlot::G54), WcsSlot::G54),
            (Some(p), Some((a, c))) => {
                let base = *state.cam_engine.wcs.frame(WcsSlot::G54);
                let f = offset_frame_on_axis(&base, a.axis_machine, c, p.angle_deg);
                let own = setup.as_ref().map(|s| s.frame.orientation).unwrap_or_default();
                if f.orientation.dot(own).abs() < 1.0 - 1e-9 {
                    return Err(named(t!(
                        "commands.export.rotary_frame_mismatch",
                        axis = p.axis.label(),
                        angle = format!("{:.3}", p.angle_deg)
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
        if own.is_none() && !simultaneous && rotary.is_none_or(|a| a.center_wcs.is_none() || pos.is_none()) {
            // One offset word cannot stand for two different zero points.
            if let Some(o) = state.cam_engine.setups.iter().find(|s| {
                s.wcs_slot == slot
                    && ((s.frame.origin - frame.origin).length() > 1e-6 || s.frame.orientation.dot(frame.orientation).abs() < 1.0 - 1e-12)
            }) {
                return Err(named(t!("commands.export.offset_shared_short", slot = slot.label(), name = &o.name)));
            }
        }
        let (prep, permit) = resolve_toolbar_prepared_export(state, id, &tp, &frame, true, Some(&tool)).map_err(named)?;
        let post = linuxcnc_post_for(state, id, &prep, &frame, Some(&tool), &script).map_err(named)?;
        let text = crate::cam::toolpath_export::checked_export_text(&prep, &permit, Some(slot), Some(&post))
            .map_err(|e| named(e.to_string()))?;
        for c in permit.confirmations() {
            if !confirmations.iter().any(|x| x == c) {
                confirmations.push(c.to_string());
            }
        }
        // 3+1: what the checks in the rotary position could not cover.
        if simultaneous {
            let note = t!("commands.export.fixtures_rotate");
            if !confirmations.iter().any(|x| x == note) {
                confirmations.push(note.to_string());
            }
        } else if let crate::cam::machine_kinematics::MachinePlacement::Turned { centre, .. } =
            state.cam.machine_placement(&state.cam_engine, id)
        {
            let mut add = |n: &str| {
                if !confirmations.iter().any(|x| x == n) {
                    confirmations.push(n.to_string());
                }
            };
            if centre.is_none() {
                add(t!("commands.export.rotary_envelope_unchecked"));
            }
            if state.cam.plate().is_some() {
                add(t!("commands.export.plate_not_rotary"));
            }
            add(t!("commands.export.fixtures_rotate"));
        }
        sections.push(ProgramSection {
            title: op.name.clone(),
            text,
            comp: post.comp.clone(),
            measure: post.measure.map(|(b, _)| b),
            wcs_points: prep.wcs_points().to_vec(),
            slot: Some(slot),
            rotary: if simultaneous {
                prep.wcs_points().iter().find_map(|p| p.rotary_deg)
            } else {
                rotary.map(|_| pos.map_or(0.0, |p| p.angle_deg))
            },
            simultaneous,
            tool: tool.pocket,
            tool_key: Some(tool.id.0),
        });
        let at = sections.last().and_then(|s| s.rotary);
        infos.push(section_info(&op.name, Some(&tool), Some(slot), at));
        // Where the axis stands after this section (as `compose_program`
        // takes it: a positioned angle the shortest way on an endless axis).
        if let Some(s) = sections.last() {
            a_now = if s.simultaneous {
                s.wcs_points.iter().rev().find_map(|p| p.rotary_deg).or(a_now)
            } else {
                match (s.rotary, a_now) {
                    (Some(th), Some(now)) if rotary.is_some_and(|a| a.limits_deg.is_none()) => Some(th + 360.0 * ((now - th) / 360.0).round()),
                    (th, now) => th.or(now),
                }
            };
        }
    }
    if sections.is_empty() {
        return Err(t!("commands.export.no_op_with_path").into());
    }
    if let Some(s) = sections.iter().filter_map(|s| s.slot).find(|s| s.index() >= script.work_offsets()) {
        return Err(t!("nc_post.no_offset", c = script.description.as_str(), slot = s.label()));
    }
    if !script.caps.rotary && sections.iter().any(|s| s.rotary.is_some()) {
        // The milling scripts of the data folder that can position the axis.
        let others: Vec<String> = crate::cam::nc_post::list()
            .into_iter()
            .flatten()
            .filter(|s| s.caps.rotary && !s.caps.plasma)
            .map(|s| s.description)
            .collect();
        return Err(if others.is_empty() {
            t!("nc_post.no_rotary_none", c = script.description.as_str())
        } else {
            t!("nc_post.no_rotary", c = script.description.as_str(), others = others.join(", "))
        });
    }
    let frame = ProgramFrame {
        retract_g53_z: machine.retract_g53_z,
        rotary_axis: rotary.map(|a| a.name),
        travel_theta: rotary.and_then(|a| a.travel_theta()),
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
    let (missing, _) = ops_missing_in_program(state, only_setup);
    for (name, _) in missing.iter().rev() {
        confirmations.insert(0, t!("commands.export.missing_op_comment", name = name));
    }
    confirmations.splice(0..0, block_zero_lines(state)?);
    let mut head = format!("({})\n", crate::cam::export_fidelity::comment_text(&program_header(state)));
    for c in &confirmations {
        head.push_str(&format!("({})\n", crate::cam::export_fidelity::comment_text(c)));
    }
    // Written by the control's post script, read back and compared.
    let info = program_info(state, infos);
    crate::cam::nc_post::post(&script, &format!("{head}{text}"), &info)
}

/// The zero of the raw block the path's operation works on (a zero per block).
pub(crate) fn block_zero_of_path(state: &AppState, id: crate::scene::object_id::ToolpathId) -> Result<Option<crate::cam::part_zero::BlockZero>, String> {
    let engine = &state.cam_engine;
    match engine.operations.iter().find(|o| o.toolpath_id == Some(id)) {
        Some(op) => crate::cam::part_zero::zero_of_op(engine, state.cam.stock.as_ref(), op),
        None if crate::cam::part_zero::own_zeros(engine, state.cam.stock.as_ref()).is_some() => Err(t!("block_zero.no_operation").into()),
        None => Ok(None),
    }
}

/// Names of the parts a raw block is for.
pub(crate) fn block_name(state: &AppState, block: &crate::cam::stock::StockBlock) -> String {
    let name = |b: &crate::scene::object_id::BodyId| state.scene.objects.iter().find(|o| o.cad_body_id == Some(*b)).map(|o| o.name.clone());
    block.bodies.iter().filter_map(name).collect::<Vec<_>>().join(", ")
}

/// Per offset word the block it is the zero of, and where it lies seen from
/// the first one; empty with one zero for all.
pub(crate) fn block_zero_lines(state: &AppState) -> Result<Vec<String>, String> {
    let stock = state.cam.stock.as_ref();
    let zeros = crate::cam::part_zero::block_zeros(&state.cam_engine, stock)?;
    let blocks = stock.and_then(|s| s.blocks()).unwrap_or_default();
    Ok(zeros
        .iter()
        .map(|z| {
            let name = blocks.get(z.block).map(|b| block_name(state, b)).unwrap_or_default();
            match zeros.iter().find(|a| a.setup == z.setup && a.block == 0).filter(|_| z.block > 0) {
                Some(a) => {
                    let d = a.frame.local_from_world(z.frame.origin);
                    let v = |v: f64| format!("{:.3}", v + 0.0);
                    t!("block_zero.line_from", slot = z.slot.label(), name = name, x = v(d.x), y = v(d.y), z = v(d.z), first = a.slot.label())
                }
                None => t!("block_zero.line", slot = z.slot.label(), name = name),
            }
        })
        .collect())
}

/// The post script of the machine profile (data folder `posts`): the
/// milling one, or the plasma one on a plasma cutter.
fn post_script(state: &AppState) -> Result<crate::cam::nc_post::Script, String> {
    let m = &state.cam.tool_library.machine;
    let plasma = state.cam.is_plasma();
    let s = crate::cam::nc_post::load(if plasma { &m.cutter().post } else { &m.post })?;
    if s.caps.plasma != plasma {
        return Err(if plasma {
            t!("nc_post.not_plasma", name = s.description.as_str())
        } else {
            t!("nc_post.not_milling", name = s.description.as_str())
        });
    }
    Ok(s)
}

/// One operation as the post script sees it.
fn section_info(
    title: &str,
    tool: Option<&crate::cam::tool::CuttingToolSpec>,
    slot: Option<crate::cam::wcs::WcsSlot>,
    rotary: Option<f64>,
) -> crate::cam::nc_post::SectionInfo {
    crate::cam::nc_post::SectionInfo {
        title: title.to_string(),
        tool: tool.map(|t| crate::cam::nc_post::ToolInfo {
            number: t.pocket,
            name: t.name.clone(),
            kind: format!("{:?}", t.kind),
            diameter: t.diameter,
        }),
        work_offset: slot.map_or(1, |s| s.index() as u32 + 1),
        rotary,
    }
}

/// Unit of the NC program. Plasma stays in mm: QtPlasmaC takes the cut feed
/// and the heights from the material in the machine's own unit.
fn nc_unit(state: &AppState) -> crate::cam::nc_post::NcUnit {
    if state.cam.is_plasma() { Default::default() } else { state.cam.tool_library.machine.nc_unit }
}

/// „ · in Zoll (G20)“ behind the message of an export in inches.
fn unit_suffix(state: &AppState) -> &'static str {
    match nc_unit(state) {
        crate::cam::nc_post::NcUnit::Mm => "",
        crate::cam::nc_post::NcUnit::Inch => t!("commands.export.in_inches"),
    }
}

/// The raw stock's box in the work offset of the first operation; `None`
/// without one, with raw blocks of their own zeros, or on the rotary axis.
fn stock_in_program(state: &AppState, sections: &[crate::cam::nc_post::SectionInfo]) -> Option<[[f64; 3]; 2]> {
    let first = sections.first()?;
    let stock = state.cam.stock.as_ref()?;
    if first.rotary.is_some() || crate::cam::part_zero::own_zeros(&state.cam_engine, Some(stock)).is_some() {
        return None;
    }
    let slot = *crate::cam::wcs::WcsSlot::ALL.get(first.work_offset.checked_sub(1)? as usize)?;
    let frame = state.cam_engine.wcs.frame(slot);
    let b = stock.aabb;
    let (mut lo, mut hi) = (glam::DVec3::INFINITY, glam::DVec3::NEG_INFINITY);
    for i in 0..8 {
        let pick = |bit: usize, a: f64, c: f64| if i & bit == 0 { a } else { c };
        let p = frame.world_to_wcs(glam::DVec3::new(pick(1, b.min.x, b.max.x), pick(2, b.min.y, b.max.y), pick(4, b.min.z, b.max.z)));
        (lo, hi) = (lo.min(p), hi.max(p));
    }
    (lo.is_finite() && hi.is_finite()).then(|| [lo.to_array(), hi.to_array()])
}

/// The program as the post script sees it.
fn program_info(state: &AppState, sections: Vec<crate::cam::nc_post::SectionInfo>) -> crate::cam::nc_post::ProgramInfo {
    use crate::cam::machine_kinematics::RotaryConfig;
    let m = &state.cam.tool_library.machine;
    crate::cam::nc_post::ProgramInfo {
        machine: m.name.clone(),
        name: program_stem(state),
        stock: stock_in_program(state, &sections),
        unit: nc_unit(state),
        retract_z: m.retract_g53_z,
        rotary_axis: match state.cam_engine.machine_kinematics.rotary {
            RotaryConfig::Configured(a) => Some(a.name.label().to_string()),
            _ => None,
        },
        clamp: m.rotary_clamp.clone(),
        unclamp: m.rotary_unclamp.clone(),
        sections,
        tool_change_code: if m.tool_change == crate::cam::tool_library::ToolChangeMode::M6ToolTable && !state.cam.is_plasma() {
            m.m6_code.clone()
        } else {
            crate::cam::tool_library::default_m6_code()
        },
        options: m.post_options.get(if state.cam.is_plasma() { &m.cutter().post } else { &m.post }).cloned().unwrap_or_default(),
    }
}

pub(crate) fn stock_aabb_from_model(state: &AppState) -> Option<Aabb> {
    // Always use the live scene (world transforms). `document.bounding_box` is the
    // import-time AABB and would place Rohteil at the pre-move pose.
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

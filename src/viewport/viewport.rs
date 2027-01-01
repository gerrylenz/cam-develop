use crate::renderer::camera::{Camera, Projection};
use crate::renderer::gpu::CadGpuRenderer;
use crate::renderer::picking::{
    FacePickResult, Ray, pick_face, pick_scene, pointer_to_ndc, ray_from_ndc,
};
use crate::scene::object_id::CadObjectId;
use crate::scene::scene::Scene;
use crate::viewport::navigation::{DisplayMode, StandardView}; // StandardView used by Viewport::apply_standard_view
use crate::viewport::orbit::{DragMode, OrbitController};
use eframe::egui;
use glam::{DMat4, DVec2, DVec3};

#[derive(Debug)]
pub struct Viewport {
    pub camera: Camera,
    /// View before the last change by the view selector (its „back“ button).
    pub prev_camera: Option<Camera>,
    pub display_mode: DisplayMode,
    pub show_grid: bool,
    pub show_axes: bool,
    pub show_bounding_boxes: bool,
    pub show_toolpaths: bool,
    /// M53 — green feature boxes in the viewport (Ansicht → Anzeige → Feature Box; default off).
    pub show_feature_outlines: bool,
    pub orbit: OrbitController,
    pub fitted_once: bool,
    /// Last face pick of a primary click (M37: plain click selects the face's
    /// feature; Shift/Ctrl adds or removes faces).
    pub last_face_pick: Option<FacePickResult>,
    /// M37: the last face pick extends the face selection (Shift/Ctrl).
    pub last_face_pick_additive: bool,
    /// Set when a table move finished — object id to realign Rohteil / regen toolpaths.
    pub move_end_object: Option<CadObjectId>,
    /// XY delta this frame; session WCS + Rohteil follow in `application` after overlays drop.
    pub pending_move_delta_xy: DVec2,
    /// The parts of an arrangement (fewer than two: none), what a drag on one
    /// moves (set by the application each frame), and the one being dragged.
    pub pieces: Vec<crate::app::part_move::TablePiece>,
    pub part_drag: crate::app::part_move::PartDrag,
    pub piece_drag: Option<crate::app::part_move::PieceDrag>,
    /// A click on a Rohteil node (Vorbereiten): put the WCS there.
    /// With Shift (`true`): on every raw block.
    pub pending_wcs_node: Option<(DVec3, bool)>,
    /// Chain under the pointer (an outline edge): drawn as a preview.
    pub hover_chain: Option<HoverChain>,
    /// Set by the application each frame.
    pub round_walls: Option<RoundWalls>,
    /// B-Rep face under the pointer (no chain there, not dragging):
    /// (face, body) — the app lights up its feature.
    pub hover_face: Option<(crate::scene::object_id::FaceId, crate::scene::object_id::BodyId)>,
    /// A click on a chain: (chain, additive) for the app to turn into a contour.
    pub pending_chain_pick: Option<(HoverChain, bool)>,
    /// Move gizmo (3 axes) at this world point; `None`: no gizmo.
    pub gizmo_origin: Option<DVec3>,
    /// The clamping axis „4. Achse“ would use (set by the application each
    /// frame): segment and whether its first end goes into the jaws.
    pub clamp_axis: Option<(DVec3, DVec3, bool)>,
    /// Rubber band of a primary drag begun beside the part (screen corners).
    pub box_drag: Option<(egui::Pos2, egui::Pos2)>,
    /// The features the band closed round, each with its faces on the side
    /// taken, and whether they join the marked ones (Strg/Shift); the
    /// application applies them.
    pub pending_box_pick: Option<(Vec<(crate::scene::object_id::FeatureId, Vec<crate::scene::object_id::FaceId>)>, bool)>,
    /// The gizmo also has the ring (turn about world Z).
    pub gizmo_ring: bool,
    /// Running gizmo drag: axis (or ring), ray parameter (ring: angle) and
    /// gizmo origin at its start.
    pub gizmo_drag: Option<(usize, f64, DVec3)>,
    /// Gizmo result of this frame: axis, offset since the drag start, drag
    /// finished. Taken by the application.
    pub gizmo_output: Option<(usize, f64, bool)>,
    /// The chuck object, when a click on it turns the rotary view (set by
    /// the application each frame).
    pub chuck_object: Option<CadObjectId>,
    /// Running chuck drag: pointer y at its start, last distance [points].
    pub chuck_drag: Option<(f32, f64)>,
    /// Chuck gesture of this frame, taken by the application.
    pub chuck_gesture: Option<crate::app::sim_machine_pose::ChuckGesture>,
    /// Viewport rect and the part of it not covered by the floating cards
    /// (set by the application each frame): framing centres there.
    pub framing: Option<Framing>,
    /// The part last clicked with the right button (`None`: beside every
    /// part), and the view's response its menu hangs on, for the application.
    pub menu_object: Option<CadObjectId>,
    /// A drawing laid on the part being dragged, let go, or clicked (its
    /// feature, and whether it joins the marked ones), for the application.
    pub template_drag: Option<crate::app::template_move::TemplateDrag>,
    pub template_drop: Option<crate::app::template_move::TemplateDrag>,
    pub template_pick: Option<(crate::scene::object_id::FeatureId, bool)>,
    pub response: Option<egui::Response>,
    /// Height of the ground grid (set by the application each frame: under
    /// the table, or in the machine's Z 0 plane when no table is shown).
    pub grid_z: f64,
}

/// Where framing puts the model: `free` inside the full-bleed `full`
/// (screen points).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Framing {
    pub full: egui::Rect,
    pub free: egui::Rect,
}

/// An edge chain of a body under the pointer (body-local geometry).
#[derive(Debug, Clone)]
pub struct HoverChain {
    pub body_id: crate::scene::object_id::BodyId,
    pub mesh_id: crate::scene::object_id::MeshId,
    /// Body-local → world.
    pub world: DMat4,
    /// Spindle axis in body-local coordinates.
    pub up_local: DVec3,
    pub chain: crate::cam::feature_recognition::edge_chain::EdgeChain,
    /// Picked with Alt: an edge run for Fasen (not a contour).
    pub edge_run: bool,
    /// The edge of an opening in the wall of a round tube.
    pub round_wall: bool,
}

/// The round tube on the rotary axis whose openings can be picked: its axis
/// (world) and its inner and outer wall.
#[derive(Debug, Clone)]
pub struct RoundWalls {
    pub axis: crate::cam::wrap::WrapAxis,
    pub faces: Vec<(crate::scene::object_id::BodyId, u32)>,
}

impl RoundWalls {
    /// The opening's edge through edge line `line`, none that goes round the
    /// axis (an end of the tube).
    pub(crate) fn opening(&self, body: crate::scene::object_id::BodyId, lines: &[crate::cad::geometry::EdgeLine], line: usize, world: DMat4) -> Option<crate::cam::feature_recognition::edge_chain::EdgeChain> {
        let on = lines.get(line)?.faces.iter().copied().find(|f| self.faces.contains(&(body, *f)))?;
        let chain = crate::cam::feature_recognition::edge_chain::loop_on_face(lines, line, on)?;
        let phi = |p: &DVec3| {
            let d = world.transform_point3(*p) - self.axis.point;
            d.dot(self.axis.e2).atan2(d.dot(self.axis.e1))
        };
        let n = chain.points.len();
        let round: f64 = (0..n).map(|i| crate::cam::tube_window::turn(phi(&chain.points[(i + 1) % n]) - phi(&chain.points[i]))).sum();
        (round.abs() < std::f64::consts::PI).then_some(chain)
    }
}

/// The chuck is the nearest thing under the ray (no face or object before it).
fn chuck_under(scene: &Scene, ray: Ray, chuck: CadObjectId) -> bool {
    let world_of = |id| scene.world_matrix(id).unwrap_or(DMat4::IDENTITY);
    let Some(hit) = crate::renderer::picking::pick_object(scene, ray, &world_of, chuck) else {
        return false;
    };
    let before = |d: f64| d < hit.distance - 1e-6;
    !pick_face(scene, ray, &world_of).is_some_and(|f| before(f.distance))
        && !pick_scene(scene, ray, &world_of).is_some_and(|o| o.object_id != chuck && before(o.distance))
}

/// The nearest body of the model, or copy of one on the sheet, under the ray.
/// Stock, table and clamping do not hide it, as for the click on a face.
pub(crate) fn part_under(scene: &Scene, ray: Ray, copies: &[CadObjectId]) -> Option<CadObjectId> {
    let world_of = |id| scene.world_matrix(id).unwrap_or(DMat4::IDENTITY);
    scene
        .objects
        .iter()
        .filter(|o| (o.cad_body_id.is_some() && o.kind != crate::scene::object::ObjectKind::Assembly) || copies.contains(&o.id))
        .filter_map(|o| crate::renderer::picking::pick_object(scene, ray, &world_of, o.id))
        .min_by(|a, b| a.distance.total_cmp(&b.distance))
        .map(|h| h.object_id)
}

/// Pick radius around an edge on screen [points].
const EDGE_PICK_PX: f32 = 6.0;

/// The closed outline chain of the visible edge nearest to `pos` (within
/// [`EDGE_PICK_PX`]), the axis being world +Z — with `edge_run` (Alt) the
/// edge with its tangent neighbours in that plane instead (Fasen of single
/// edges, open or closed). Edges behind a face are not hit.
fn chain_at(scene: &Scene, vp: DMat4, rect: egui::Rect, pos: egui::Pos2, ray: Ray, edge_run: bool, tube: Option<&RoundWalls>) -> Option<HoverChain> {
    use crate::cad::geometry::EdgeLineKind;
    let world_of = |id| scene.world_matrix(id).unwrap_or(DMat4::IDENTITY);
    let face_t = pick_face(scene, ray, &world_of).map(|h| h.distance);
    let mut best: Option<(f32, CadObjectId, usize)> = None;
    for obj in scene.objects.iter().filter(|o| o.visible) {
        let (Some(_), Some(mesh)) = (obj.cad_body_id, obj.mesh_id) else { continue };
        let Some(lines) = scene.edge_lines.get(&mesh) else { continue };
        let w = world_of(obj.id);
        for (i, l) in lines.iter().enumerate() {
            if l.kind == EdgeLineKind::Seam {
                continue;
            }
            for seg in l.points.windows(2) {
                let (a, b) = (w.transform_point3(seg[0]), w.transform_point3(seg[1]));
                let (Some(pa), Some(pb)) = (
                    crate::viewport::overlays::project(vp, a, rect),
                    crate::viewport::overlays::project(vp, b, rect),
                ) else {
                    continue;
                };
                let ab = pb - pa;
                let t = ((pos - pa).dot(ab) / ab.length_sq().max(1e-6)).clamp(0.0, 1.0);
                let d = (pos - (pa + ab * t)).length();
                if d > EDGE_PICK_PX || best.is_some_and(|bb| d >= bb.0) {
                    continue;
                }
                // Hidden behind a face nearer than the edge point (1 mm slack).
                let p = a.lerp(b, t as f64);
                let along = (p - ray.origin).dot(ray.direction);
                if face_t.is_some_and(|ft| along > ft + 1.0) {
                    continue;
                }
                best = Some((d, obj.id, i));
            }
        }
    }
    let (_, oid, line) = best?;
    let obj = scene.get(oid)?;
    let (body_id, mesh_id) = (obj.cad_body_id?, obj.mesh_id?);
    let lines = scene.edge_lines.get(&mesh_id)?;
    let world = world_of(oid);
    let up_local = world.inverse().transform_vector3(DVec3::Z).normalize_or_zero();
    let round = tube.filter(|_| !edge_run).and_then(|t| t.opening(body_id, lines, line, world));
    let round_wall = round.is_some();
    let chain = if let Some(c) = round {
        c
    } else if edge_run {
        crate::cam::feature_recognition::edge_chain::edge_run(lines, line, up_local, true, None)?
    } else {
        crate::cam::feature_recognition::edge_chain::chain_from_edge(lines, line, up_local)?
    };
    Some(HoverChain { body_id, mesh_id, world, up_local, chain, edge_run, round_wall })
}

impl Default for Viewport {
    fn default() -> Self {
        Self {
            camera: Camera::default(),
            display_mode: DisplayMode::ShadedWithEdges,
            show_grid: true,
            show_axes: true,
            show_bounding_boxes: false,
            show_toolpaths: true,
            show_feature_outlines: false,
            orbit: OrbitController::default(),
            fitted_once: false,
            last_face_pick: None,
            last_face_pick_additive: false,
            move_end_object: None,
            pending_move_delta_xy: DVec2::ZERO,
            pieces: Vec::new(),
            part_drag: Default::default(),
            piece_drag: None,
            pending_wcs_node: None,
            hover_chain: None,
            round_walls: None,
            hover_face: None,
            pending_chain_pick: None,
            gizmo_origin: None,
            gizmo_ring: false,
            gizmo_drag: None,
            gizmo_output: None,
            chuck_object: None,
            menu_object: None,
            template_drag: None,
            template_drop: None,
            template_pick: None,
            response: None,
            clamp_axis: None,
            box_drag: None,
            pending_box_pick: None,
            chuck_drag: None,
            chuck_gesture: None,
            prev_camera: None,
            framing: None,
            grid_z: crate::renderer::gpu::GRID_Z_UNDER_TABLE,
        }
    }
}

impl Viewport {
    /// Frame the scene centered in an isometric view (default / first view).
    pub fn fit_scene(&mut self, scene: &Scene) {
        if let Some(bb) = workpiece_bounds(scene).or_else(|| scene_bounds(scene)) {
            // Iso direction first so fit_aabb sizes along that ray, then re-apply
            // Iso so a previous Front/Top/… view cannot stick after framing.
            self.camera
                .set_standard_view(StandardView::Isometric, self.camera.distance().max(1.0));
            self.fit_bounds(&bb);
            let dist = self.camera.distance().max(1.0);
            self.camera.set_standard_view(StandardView::Isometric, dist);
            self.fitted_once = true;
        }
    }

    /// Frame `bb` in the free area (see [`Framing`]): sized to fit it and
    /// drawn in its middle; without a framing the whole viewport.
    pub fn fit_bounds(&mut self, bb: &crate::geometry::bounding_box::Aabb) {
        self.camera.fit_aabb(bb, 1.0);
        self.camera.view_offset = DVec2::ZERO;
        let Some(f) = self.framing else { return };
        let free = f.free.intersect(f.full);
        let (w, h) = (f.full.width() as f64, f.full.height() as f64);
        let (fw, fh) = (free.width() as f64, free.height() as f64);
        if h < 1.0 || fw < 50.0 || fh < 50.0 {
            return;
        }
        // fit_aabb sizes for a square of the viewport height; the free
        // area's smaller side is what the model has to fit in.
        let k = h / fw.min(fh);
        let c = &mut self.camera;
        c.ortho_height *= k;
        c.eye = c.target + (c.eye - c.target) * k;
        c.near *= k;
        c.far *= k;
        let d = free.center() - f.full.center();
        c.view_offset = DVec2::new(2.0 * d.x as f64 / w, -2.0 * d.y as f64 / h);
    }

    pub fn apply_standard_view(&mut self, view: StandardView) {
        let dist = self.camera.distance().max(1.0);
        self.camera.set_standard_view(view, dist);
    }
}

/// Bounds of the visible workpiece (part bodies, stock, rest material) —
/// machine table, fixtures, tools and paths are left out so "Zoom auf Modell"
/// frames the part, not the table it sits on.
pub(crate) fn workpiece_bounds(scene: &Scene) -> Option<crate::geometry::bounding_box::Aabb> {
    use crate::scene::object::ObjectKind as K;
    let mut out: Option<crate::geometry::bounding_box::Aabb> = None;
    for obj in &scene.objects {
        if !obj.visible
            || !matches!(
                obj.kind,
                K::Solid
                    | K::Part
                    | K::Workpiece
                    | K::FinishedPart
                    | K::Stock
                    | K::RemainingStock
                    | K::MachiningResult
                    | K::Other
            )
        {
            continue;
        }
        // Where the object stands (the import moves the model onto the
        // table by its transform; its box is in file coordinates).
        if let Some(bb) = crate::cam::session::world_aabb_of(scene, obj.id) {
            out = Some(match out {
                Some(o) => crate::geometry::bounding_box::Aabb {
                    min: o.min.min(bb.min),
                    max: o.max.max(bb.max),
                },
                None => bb,
            });
        }
    }
    out
}

fn scene_bounds(scene: &Scene) -> Option<crate::geometry::bounding_box::Aabb> {
    let mut min = glam::DVec3::splat(f64::INFINITY);
    let mut max = glam::DVec3::splat(f64::NEG_INFINITY);
    let mut any = false;
    // Only visible objects — a hidden machine table must not dominate framing
    // (Phase 10.5: synthetic Restmesh demos hide Tisch, then auto-fit must not
    // zoom to the invisible table AABB).
    for obj in &scene.objects {
        if !obj.visible {
            continue;
        }
        if let Some(bb) = crate::cam::session::world_aabb_of(scene, obj.id) {
            any = true;
            min = min.min(bb.min);
            max = max.max(bb.max);
        }
    }
    if any {
        Some(crate::geometry::bounding_box::Aabb { min, max })
    } else {
        None
    }
}

/// Top face Z of the machine table, or 0 when no table is present.
fn table_top_z(scene: &Scene) -> f64 {
    scene
        .objects
        .iter()
        .filter(|o| o.kind == crate::scene::object::ObjectKind::MachineTable)
        .filter_map(|o| o.bounding_box.map(|bb| bb.max.z))
        .fold(None, |acc: Option<f64>, z| {
            Some(acc.map_or(z, |a| a.max(z)))
        })
        .unwrap_or(0.0)
}

fn ray_hit_z_plane(ray: Ray, z: f64) -> Option<DVec3> {
    if ray.direction.z.abs() < 1e-12 {
        return None;
    }
    let t = (z - ray.origin.z) / ray.direction.z;
    if t < 0.0 {
        return None;
    }
    Some(ray.origin + ray.direction * t)
}

pub(crate) fn translate_object_xy(
    scene: &mut Scene,
    cam_engine: &mut crate::cam::engine::CamEngine,
    viewport: &mut Viewport,
    id: CadObjectId,
    dx: f64,
    dy: f64,
) {
    // The whole workpiece moves, whichever part was grabbed (accepted
    // 2026-12-04): stock, WCS and the one stored offset belong to all parts.
    let mut roots = crate::app::state::model_root_ids(scene);
    if roots.is_empty() {
        roots.push(id);
    }
    crate::app::state::translate_workpiece_xy(scene, cam_engine, &roots, dx, dy);
    viewport.pending_move_delta_xy += DVec2::new(dx, dy);
}

/// Draw the 3D viewport into `ui`. Returns true if a pick changed selection.
///
/// When `allow_input` is false (pointer over floating chrome), orbit/pick are skipped
/// but the scene still renders full-bleed underneath the cards.
pub fn show(
    ui: &mut egui::Ui,
    viewport: &mut Viewport,
    scene: &mut Scene,
    cam_engine: &mut crate::cam::engine::CamEngine,
    toolpaths: &[&crate::cam::Toolpath],
    tool_preview: Option<crate::viewport::overlays::ToolPreview<'_>>,
    overlay_opts: crate::viewport::overlays::CamOverlayOpts<'_>,
    gpu: &mut Option<CadGpuRenderer>,
    frame: &eframe::Frame,
    allow_input: bool,
) -> bool {
    let mut selection_changed = false;

    // Full-bleed: view controls live in the floating ribbon (ANSICHT).
    let available = ui.available_size();
    let sense = if allow_input {
        egui::Sense::click_and_drag()
    } else {
        egui::Sense::hover()
    };
    let (rect, response) = ui.allocate_exact_size(available, sense);

    let pixels_per_point = ui.ctx().pixels_per_point();
    let pixel_w = (rect.width() * pixels_per_point).round().max(1.0) as u32;
    let pixel_h = (rect.height() * pixels_per_point).round().max(1.0) as u32;
    let aspect = (rect.width() / rect.height().max(1.0)) as f64;

    if !viewport.fitted_once && !scene.objects.is_empty() {
        viewport.fit_scene(scene);
    }

    if allow_input {
        let perspective = matches!(viewport.camera.projection, Projection::Perspective);
        let view_proj_inv = viewport.camera.view_proj(aspect).inverse();
        let make_ray = |pos: egui::Pos2| -> Ray {
            let ndc = pointer_to_ndc(
                DVec2::new(pos.x as f64, pos.y as f64),
                DVec2::new(rect.min.x as f64, rect.min.y as f64),
                DVec2::new(rect.width() as f64, rect.height() as f64),
            );
            ray_from_ndc(view_proj_inv, ndc, perspective)
        };

        // Move gizmo (accepted 2026-12-06): an arrow drag moves along its
        // axis and takes the primary button from selection / table move.
        let vp_gizmo = viewport.camera.view_proj(aspect);
        let mut gizmo_busy = false;
        if let Some(origin) = viewport.gizmo_origin {
            use crate::viewport::move_gizmo as mg;
            if response.drag_started_by(egui::PointerButton::Primary) && viewport.gizmo_drag.is_none() {
                if let Some(pos) = response.interact_pointer_pos() {
                    if let Some(ax) = mg::axis_at(vp_gizmo, rect, origin, pos, viewport.gizmo_ring) {
                        let t = if ax == mg::RING {
                            mg::ring_angle(&make_ray(pos), origin)
                        } else {
                            mg::line_param(&make_ray(pos), origin, mg::AXES[ax])
                        };
                        if let Some(t) = t {
                            viewport.gizmo_drag = Some((ax, t, origin));
                        }
                    }
                }
            }
            if let Some((ax, t0, o0)) = viewport.gizmo_drag {
                gizmo_busy = true;
                let offset = response
                    .interact_pointer_pos()
                    .or_else(|| response.hover_pos())
                    .and_then(|pos| {
                        if ax == mg::RING {
                            mg::ring_angle(&make_ray(pos), o0).map(|a| mg::wrap_angle(a - t0))
                        } else {
                            mg::line_param(&make_ray(pos), o0, mg::AXES[ax]).map(|t| t - t0)
                        }
                    });
                if response.drag_stopped() || !ui.input(|i| i.pointer.primary_down()) {
                    viewport.gizmo_output = Some((ax, offset.or(viewport.gizmo_output.map(|g| g.1)).unwrap_or(0.0), true));
                    viewport.gizmo_drag = None;
                } else if let Some(off) = offset {
                    viewport.gizmo_output = Some((ax, off, false));
                }
            }
        }

        // Rotary view (accepted 2026-12-07): a drag on the chuck turns the view.
        let mut chuck_busy = false;
        if let Some(cid) = viewport.chuck_object.filter(|_| !gizmo_busy) {
            if response.drag_started_by(egui::PointerButton::Primary) && viewport.chuck_drag.is_none() {
                let start = ui.input(|i| i.pointer.press_origin());
                if let Some(p) = start.filter(|&p| chuck_under(scene, make_ray(p), cid)) {
                    viewport.chuck_drag = Some((p.y, 0.0));
                }
            }
            if let Some((y0, last)) = viewport.chuck_drag {
                chuck_busy = true;
                let px = response.interact_pointer_pos().map_or(last, |p| (y0 - p.y) as f64);
                let done = response.drag_stopped() || !ui.input(|i| i.pointer.primary_down());
                viewport.chuck_gesture = Some(crate::app::sim_machine_pose::ChuckGesture::Drag { px, done });
                viewport.chuck_drag = (!done).then_some((y0, px));
            }
        }

        // A drawing laid on the part: moved, or its size by a handle.
        let template_busy = !gizmo_busy
            && !chuck_busy
            && crate::app::template_move::gesture(viewport, scene, cam_engine, ui, &response, vp_gizmo, rect, &make_ray);

        // CAD-style: RMB orbit, MMB pan, LMB select / drag workpiece on table.
        if gizmo_busy || chuck_busy || template_busy {
        } else if response.dragged_by(egui::PointerButton::Secondary) {
            if viewport.orbit.drag != DragMode::Orbit {
                viewport.orbit.begin_orbit();
            }
            let delta = response.drag_delta();
            // Negate X (grab feel) and Y (drag-down → look down / pitch correct for Z-up).
            viewport.orbit.on_drag(
                &mut viewport.camera,
                DVec2::new(-(delta.x as f64), -(delta.y as f64)),
                DVec2::new(rect.width() as f64, rect.height() as f64),
            );
        } else if response.dragged_by(egui::PointerButton::Middle) {
            if viewport.orbit.drag != DragMode::Pan {
                viewport.orbit.begin_pan();
            }
            let delta = response.drag_delta();
            viewport.orbit.on_drag(
                &mut viewport.camera,
                DVec2::new(delta.x as f64, delta.y as f64),
                DVec2::new(rect.width() as f64, rect.height() as f64),
            );
        } else if response.dragged_by(egui::PointerButton::Primary) {
            // Begun beside the part (not on something that moves on the
            // table): a rubber band that marks the features it closes round.
            if response.drag_started() && viewport.box_drag.is_none() && viewport.orbit.drag != DragMode::MoveOnTable {
                if let Some(origin) = ui.input(|i| i.pointer.press_origin()).or_else(|| response.interact_pointer_pos()) {
                    let world_of = |id| scene.world_matrix(id).unwrap_or(DMat4::IDENTITY);
                    let on_movable = pick_scene(scene, make_ray(origin), &world_of)
                        .is_some_and(|hit| scene.get(hit.object_id).is_some_and(|o| o.kind.movable_on_table()));
                    if !on_movable {
                        viewport.box_drag = Some((origin, origin));
                    }
                }
            }
            use crate::app::part_move::{PartDrag, PieceDrag};
            let table_z = table_top_z(scene);
            if let Some((a, _)) = viewport.box_drag {
                if let Some(pos) = response.interact_pointer_pos() {
                    viewport.box_drag = Some((a, pos));
                }
            } else if let Some(pos) = response.interact_pointer_pos() {
                let ray = make_ray(pos);
                let world_of = |id| scene.world_matrix(id).unwrap_or(DMat4::IDENTITY);
                if viewport.orbit.drag != DragMode::MoveOnTable && viewport.part_drag != PartDrag::Nothing {
                    // What lay under the pointer when the button went down.
                    let start = ui.input(|i| i.pointer.press_origin()).map_or(ray, make_ray);
                    if let Some(hit) = pick_scene(scene, start, &world_of) {
                        if scene
                            .get(hit.object_id)
                            .is_some_and(|o| o.kind.movable_on_table())
                        {
                            if let Some(plane_hit) = ray_hit_z_plane(start, table_z) {
                                scene.set_selection(Some(hit.object_id));
                                selection_changed = true;
                                // One of several parts by itself; with Shift all of them.
                                let single = viewport.part_drag == PartDrag::Piece && !ui.input(|i| i.modifiers.shift);
                                let piece = viewport.pieces.iter().position(|p| single && p.objects.contains(&hit.object_id));
                                viewport.piece_drag = piece.map(|piece| PieceDrag { piece, by: DVec2::ZERO, dropped: false });
                                viewport.orbit.begin_table_move(hit.object_id, plane_hit, piece);
                            }
                        }
                    }
                }
                if viewport.orbit.drag == DragMode::MoveOnTable {
                    if let Some(plane_hit) = ray_hit_z_plane(ray, table_z) {
                        if let Some(mv) = viewport.orbit.table_move {
                            let delta = plane_hit - mv.last_hit;
                            if mv.piece.is_none() {
                                translate_object_xy(scene, cam_engine, viewport, mv.object_id, delta.x, delta.y);
                            } else if let Some(d) = &mut viewport.piece_drag {
                                d.by += delta.truncate();
                            }
                            viewport.orbit.table_move =
                                Some(crate::viewport::orbit::TableMoveDrag {
                                    object_id: mv.object_id,
                                    last_hit: plane_hit,
                                    piece: mv.piece,
                                });
                        }
                    }
                }
            }
        } else if response.drag_stopped() {
            if let Some((a, b)) = viewport.box_drag.take() {
                let band = egui::Rect::from_two_pos(a, b);
                if band.width() > 4.0 && band.height() > 4.0 {
                    let additive = ui.input(|i| i.modifiers.command || i.modifiers.shift);
                    let up = viewport.camera.machine_pose.inverse().transform_vector3(DVec3::Z).normalize_or_zero();
                    let ids = features_in_band(scene, cam_engine, viewport.camera.view_proj(aspect), perspective, up, rect, band);
                    viewport.pending_box_pick = Some((ids, additive));
                    viewport.last_face_pick = None;
                    selection_changed = true;
                }
            }
            if viewport.orbit.drag == DragMode::MoveOnTable {
                viewport.move_end_object = viewport.orbit.table_move.filter(|m| m.piece.is_none()).map(|m| m.object_id);
                if let Some(d) = &mut viewport.piece_drag {
                    d.dropped = true;
                }
            }
            viewport.orbit.end();
        }

        let scroll = ui.input(|i| i.smooth_scroll_delta.y);
        if response.hovered() && scroll.abs() > 0.0 {
            // Negate so egui scroll-up matches previous zoom-in direction; keep magnitude.
            // Towards the pointer (NDC, y up).
            let at = response.hover_pos().map(|pos| {
                let c = rect.center();
                let ndc = DVec2::new(
                    ((pos.x - c.x) / (rect.width() * 0.5).max(1.0)) as f64,
                    (-(pos.y - c.y) / (rect.height() * 0.5).max(1.0)) as f64,
                );
                (ndc, aspect)
            });
            OrbitController::on_scroll(&mut viewport.camera, -(scroll as f64), at);
        }

        // Chain preview: the outline under the pointer (not while dragging).
        viewport.hover_chain = match response.hover_pos() {
            Some(pos) if viewport.orbit.drag == DragMode::None && viewport.template_drag.is_none() => {
                let alt = ui.input(|i| i.modifiers.alt);
                chain_at(scene, viewport.camera.view_proj(aspect), rect, pos, make_ray(pos), alt, viewport.round_walls.as_ref())
            }
            _ => None,
        };
        // Feature preview: the face under the pointer where no chain is.
        viewport.hover_face = match response.hover_pos() {
            Some(pos) if viewport.orbit.drag == DragMode::None && viewport.template_drag.is_none() && viewport.hover_chain.is_none() => {
                let world_of = |id| scene.world_matrix(id).unwrap_or(DMat4::IDENTITY);
                pick_face(scene, make_ray(pos), &world_of).map(|f| (f.face_id, f.body_id))
            }
            _ => None,
        };

        // Right click (not a drag, that turns the view): the menu of the part.
        if response.secondary_clicked() {
            viewport.menu_object = response.interact_pointer_pos().and_then(|p| part_under(scene, make_ray(p), overlay_opts.part_copies));
        }

        let on_chuck = response.clicked_by(egui::PointerButton::Primary)
            && viewport.chuck_object.zip(response.interact_pointer_pos()).is_some_and(|(cid, p)| chuck_under(scene, make_ray(p), cid));
        if on_chuck {
            // Click +90°, Shift+click −90°, double-click back to 0°.
            use crate::app::sim_machine_pose::ChuckGesture;
            viewport.chuck_gesture = Some(if response.double_clicked() {
                ChuckGesture::Reset
            } else if ui.input(|i| i.modifiers.shift) {
                ChuckGesture::Step(-1)
            } else {
                ChuckGesture::Step(1)
            });
        } else if response.clicked_by(egui::PointerButton::Primary)
            && !matches!(viewport.orbit.drag, DragMode::MoveOnTable)
        {
            let node = response.interact_pointer_pos().and_then(|pos| {
                crate::viewport::overlays::wcs_node_at(
                    viewport.camera.view_proj(aspect),
                    rect,
                    overlay_opts.wcs_nodes,
                    pos,
                )
            });
            if let Some(p) = node {
                // A WCS node takes the click (no selection change).
                viewport.pending_wcs_node = Some((p, ui.input(|i| i.modifiers.shift)));
            } else if let Some(id) = response
                .interact_pointer_pos()
                .and_then(|p| crate::app::template_move::clicked(viewport, scene, cam_engine, make_ray(p)))
            {
                viewport.template_pick = Some((id, ui.input(|i| i.modifiers.command || i.modifiers.shift)));
            } else if let Some(hc) = viewport.hover_chain.clone() {
                // An outline edge takes the click: its whole chain.
                let additive = ui.input(|i| i.modifiers.command || i.modifiers.shift);
                viewport.pending_chain_pick = Some((hc, additive));
                viewport.last_face_pick = None;
                selection_changed = true;
            } else if let Some(pos) = response.interact_pointer_pos() {
                let multi = ui.input(|i| i.modifiers.command);
                let additive = multi || ui.input(|i| i.modifiers.shift);
                let ray = make_ray(pos);
                let world_of = |id| scene.world_matrix(id).unwrap_or(DMat4::IDENTITY);
                // M37: a click on a B-Rep face selects its feature (bodies are
                // selected in the tree). Objects without faces (stock, table,
                // fixtures, paths) keep object selection.
                let face_hit = pick_face(scene, ray, &world_of);
                if face_hit.is_some() {
                    viewport.last_face_pick = face_hit;
                    viewport.last_face_pick_additive = additive;
                    selection_changed = true;
                } else if let Some(hit) = pick_scene(scene, ray, &world_of) {
                    viewport.last_face_pick = None;
                    if multi {
                        scene.toggle_selection_multi(hit.object_id);
                    } else {
                        scene.set_selection(Some(hit.object_id));
                    }
                    selection_changed = true;
                } else if !multi {
                    scene.set_selection(None);
                    selection_changed = true;
                }
            }
        }
    }

    let mut grid_in_gpu = false;
    let mut paths_in_gpu = false;
    if let Some(gpu) = gpu.as_mut() {
        if let Some(rs) = frame.wgpu_render_state() {
            let mut renderer = rs.renderer.write();
            gpu.line_scale = pixels_per_point;
            gpu.grid_z = viewport.grid_z;
            // M41: toolpaths go into the depth-tested 3D pass.
            gpu.begin_toolpaths();
            for (tp, spec) in
                crate::viewport::overlays::toolpath_draw_specs(scene, toolpaths, &overlay_opts)
            {
                let key = crate::viewport::overlays::toolpath_gpu_key(tp, &spec);
                let cut = spec.progress.map(|p| p * crate::cam::path_walk::total_length(tp));
                gpu.push_toolpath(tp.id, key, cut, || {
                    crate::viewport::overlays::toolpath_path_instances(tp, &spec)
                });
            }
            // The work envelope with the toolpaths: depth-tested, machine-fixed.
            if let Some(bb) = overlay_opts.work_envelope.filter(|_| overlay_opts.show_work_envelope) {
                let (key, inst) = crate::viewport::overlays::work_envelope_gpu(&bb, viewport.camera.machine_pose.inverse());
                gpu.push_toolpath(crate::viewport::overlays::ENVELOPE_GPU_ID, key, None, || inst);
            }
            if let Some((key, inst)) = crate::viewport::overlays::stock_outline_gpu(&overlay_opts) {
                gpu.push_toolpath(crate::viewport::overlays::STOCK_GPU_ID, key, None, || inst);
            }
            let laid = crate::viewport::overlays::template_lines_gpu(&overlay_opts.template_lines);
            for (id, (key, inst)) in crate::viewport::overlays::TEMPLATE_GPU_IDS.into_iter().zip(laid) {
                if !inst.is_empty() {
                    gpu.push_toolpath(id, key, None, || inst);
                }
            }
            gpu.end_toolpaths();
            if let Some(tex) = gpu.render(
                scene,
                &viewport.camera,
                viewport.display_mode,
                [pixel_w, pixel_h],
                aspect,
                viewport.show_grid,
                &mut renderer,
            ) {
                grid_in_gpu = viewport.show_grid;
                paths_in_gpu = true;
                ui.painter().image(
                    tex,
                    rect,
                    egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                    egui::Color32::WHITE,
                );
            }
        }
    } else {
        ui.painter()
            .rect_filled(rect, 0.0, egui::Color32::from_gray(30));
        ui.painter().text(
            rect.center(),
            egui::Align2::CENTER_CENTER,
            t!("viewport.no_wgpu"),
            egui::FontId::proportional(16.0),
            egui::Color32::LIGHT_GRAY,
        );
    }

    viewport.response = Some(response);
    let mut overlay_opts = overlay_opts;
    // Grid is the bottom GPU layer (depth-tested); skip the egui overlay grid.
    if grid_in_gpu {
        overlay_opts.show_grid = false;
    }
    overlay_opts.toolpaths_in_gpu = paths_in_gpu;
    crate::viewport::overlays::draw(
        ui,
        rect,
        &viewport.camera,
        aspect,
        scene,
        toolpaths,
        tool_preview,
        overlay_opts,
    );
    if let Some(hc) = &viewport.hover_chain {
        let vp = viewport.camera.view_proj(aspect);
        let pts: Vec<egui::Pos2> = hc
            .chain
            .points
            .iter()
            .chain(hc.chain.points.first().filter(|_| hc.chain.closed))
            .filter_map(|p| crate::viewport::overlays::project(vp, hc.world.transform_point3(*p), rect))
            .collect();
        let color = egui::Color32::from_rgb(255, 150, 30);
        ui.painter_at(rect).add(egui::Shape::line(pts, egui::Stroke::new(3.0_f32, color)));
    }

    // Marked drawings: their frames.
    {
        let vp = viewport.camera.view_proj(aspect);
        let (inv, perspective) = (vp.inverse(), matches!(viewport.camera.projection, Projection::Perspective));
        let v = |x: f32, y: f32| DVec2::new(x as f64, y as f64);
        let ray = |p: egui::Pos2| ray_from_ndc(inv, pointer_to_ndc(v(p.x, p.y), v(rect.min.x, rect.min.y), v(rect.width(), rect.height())), perspective);
        crate::app::template_move::paint(&ui.painter_at(rect), viewport, scene, cam_engine, vp, rect, &ray);
    }

    // The clamping axis of the clicked face, on top of the scene.
    if let Some((a, b, clamped)) = viewport.clamp_axis {
        let vp = viewport.camera.view_proj(aspect);
        if let (Some(pa), Some(pb)) = (crate::viewport::overlays::project(vp, a, rect), crate::viewport::overlays::project(vp, b, rect)) {
            let painter = ui.painter_at(rect);
            let color = egui::Color32::from_rgb(40, 200, 255);
            painter.add(egui::Shape::dashed_line(&[pa, pb], egui::Stroke::new(3.0_f32, color), 12.0, 6.0));
            let font = egui::FontId::proportional(15.0);
            let label = |p: egui::Pos2, text: &str| {
                let galley = painter.layout_no_wrap(text.to_owned(), font.clone(), egui::Color32::WHITE);
                let r = egui::Rect::from_center_size(p + egui::vec2(0.0, -18.0), galley.size() + egui::vec2(10.0, 4.0));
                painter.rect_filled(r, 4.0, egui::Color32::from_black_alpha(170));
                painter.galley(r.min + egui::vec2(5.0, 2.0), galley, egui::Color32::WHITE);
            };
            if clamped {
                painter.circle_filled(pa, 7.0, color);
                label(pa, &t!("part_pose.clamp_end"));
            } else {
                label(pb, &t!("part_pose.clamp_axis"));
            }
        }
    }

    // The rubber band.
    if let Some((a, b)) = viewport.box_drag {
        let band = egui::Rect::from_two_pos(a, b);
        let painter = ui.painter_at(rect);
        let c = egui::Color32::from_rgb(80, 170, 255);
        painter.rect_filled(band, 0.0, egui::Color32::from_rgba_unmultiplied(80, 170, 255, 40));
        painter.rect_stroke(band, 0.0, egui::Stroke::new(1.0_f32, c), egui::StrokeKind::Inside);
    }

    // Move gizmo on top of the scene.
    if let Some(origin) = viewport.gizmo_origin {
        let vp = viewport.camera.view_proj(aspect);
        let hot = viewport.gizmo_drag.map(|d| d.0).or_else(|| {
            ui.input(|i| i.pointer.hover_pos())
                .filter(|p| rect.contains(*p))
                .and_then(|p| crate::viewport::move_gizmo::axis_at(vp, rect, origin, p, viewport.gizmo_ring))
        });
        crate::viewport::move_gizmo::draw(&ui.painter_at(rect), vp, rect, origin, hot, viewport.gizmo_ring);
    }
    selection_changed
}

#[cfg(test)]
mod zoom_model_tests {
    use super::*;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object::{ObjectKind, SceneObject};

    fn obj(id: u64, kind: ObjectKind, min: DVec3, max: DVec3) -> SceneObject {
        let mut o = SceneObject::new(CadObjectId(id), "o", kind);
        o.bounding_box = Some(Aabb { min, max });
        o
    }

    #[test]
    fn zoom_on_model_frames_the_workpiece_not_the_table() {
        let mut scene = Scene::new();
        scene
            .add(obj(1, ObjectKind::MachineTable, DVec3::new(-500.0, -300.0, -50.0), DVec3::new(500.0, 300.0, 0.0)))
            .unwrap();
        scene
            .add(obj(2, ObjectKind::Fixture, DVec3::new(-80.0, -20.0, 0.0), DVec3::new(-60.0, 20.0, 30.0)))
            .unwrap();
        scene
            .add(obj(3, ObjectKind::Part, DVec3::new(0.0, 0.0, 0.0), DVec3::new(50.0, 40.0, 20.0)))
            .unwrap();
        scene
            .add(obj(4, ObjectKind::Stock, DVec3::new(-1.0, -1.0, 0.0), DVec3::new(51.0, 41.0, 21.0)))
            .unwrap();
        let bb = workpiece_bounds(&scene).unwrap();
        assert_eq!(bb.min, DVec3::new(-1.0, -1.0, 0.0));
        assert_eq!(bb.max, DVec3::new(51.0, 41.0, 21.0));
        // 2026-12-18: a part moved by its transform (the import puts it on
        // the table middle) is framed where it stands, not at its file
        // coordinates.
        let mut moved = Scene::new();
        moved.add(obj(5, ObjectKind::Part, DVec3::ZERO, DVec3::new(160.0, 80.0, 8.0))).unwrap();
        moved
            .set_transform(CadObjectId(5), crate::scene::transform::Transform3::from_trs(DVec3::new(-300.0, 200.0, 10.0), glam::DQuat::IDENTITY, DVec3::ONE))
            .unwrap();
        let bb = workpiece_bounds(&moved).unwrap();
        assert_eq!((bb.min, bb.max), (DVec3::new(-300.0, 200.0, 10.0), DVec3::new(-140.0, 280.0, 18.0)));
        assert_eq!(scene_bounds(&moved).map(|b| b.center()), Some(bb.center()));
        // Only a table: fall back to the whole scene.
        let mut only_table = Scene::new();
        only_table
            .add(obj(1, ObjectKind::MachineTable, DVec3::splat(-1.0), DVec3::splat(1.0)))
            .unwrap();
        assert!(workpiece_bounds(&only_table).is_none());
        assert!(scene_bounds(&only_table).is_some());
    }

    /// The view runs under the browser and the ribbon: „Zoom auf Modell“
    /// puts the part in the middle of what is left and fits it in there,
    /// the orbit pivot staying the part's centre.
    #[test]
    fn zoom_on_model_centres_in_the_free_area() {
        let mut scene = Scene::new();
        let (lo, hi) = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(120.0, 80.0, 6.5));
        scene.add(obj(1, ObjectKind::Part, lo, hi)).unwrap();
        let full = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(1920.0, 1156.0));
        let free = egui::Rect::from_min_max(egui::pos2(390.0, 165.0), egui::pos2(1920.0, 1130.0));
        for projection in [Projection::Orthographic, Projection::Perspective] {
            let mut vp = Viewport::default();
            vp.camera.projection = projection;
            vp.framing = Some(Framing { full, free });
            vp.fit_scene(&scene);
            let m = vp.camera.view_proj((full.width() / full.height()) as f64);
            let at = |p: DVec3| crate::viewport::overlays::project(m, p, full).unwrap();
            let c = at((lo + hi) * 0.5);
            assert!((c - free.center()).length() < 1.0, "{projection:?}: centre at {c:?}, free {:?}", free.center());
            for i in 0..8 {
                let p = DVec3::new(
                    if i & 1 == 0 { lo.x } else { hi.x },
                    if i & 2 == 0 { lo.y } else { hi.y },
                    if i & 4 == 0 { lo.z } else { hi.z },
                );
                assert!(free.contains(at(p)), "{projection:?}: corner {p} at {:?} outside {free:?}", at(p));
            }
            assert!((vp.camera.target - (lo + hi) * 0.5).length() < 1e-9);
            // Orbiting keeps the part's centre where it is on screen.
            vp.camera.orbit(glam::DVec2::new(0.4, 0.1));
            let m = vp.camera.view_proj((full.width() / full.height()) as f64);
            let c2 = crate::viewport::overlays::project(m, (lo + hi) * 0.5, full).unwrap();
            assert!((c2 - free.center()).length() < 1.0);
        }
        // Without a framing: the viewport centre as before.
        let mut vp = Viewport::default();
        vp.fit_scene(&scene);
        assert_eq!(vp.camera.view_offset, glam::DVec2::ZERO);
    }
}

/// The features of one side the view shows wholly inside `band` on the
/// screen: one of their faces is the first the eye meets at one of its
/// sample points, and the faces seen (not those hidden, such as the far
/// wall's half of a hole through a tube) lie inside the band. A feature lies
/// on the side it is an opening in (a hole, a cut-out's walls), else on that
/// of its flat faces seen; of the sides in the band the one most features
/// lie on is taken (a tie: the one turned most to the eye, then the one
/// looking `up`, the machine's Z in the part's frame). The far side of the
/// part (under it, behind a wall) is left out.
pub fn features_in_band(
    scene: &Scene,
    cam_engine: &crate::cam::engine::CamEngine,
    vp: DMat4,
    perspective: bool,
    up: DVec3,
    rect: egui::Rect,
    band: egui::Rect,
) -> Vec<(crate::scene::object_id::FeatureId, Vec<crate::scene::object_id::FaceId>)> {
    use crate::scene::object_id::FaceId;
    let corners = |bb: crate::geometry::bounding_box::Aabb| {
        (0..8).map(move |i| {
            DVec3::new(
                if i & 1 == 0 { bb.min.x } else { bb.max.x },
                if i & 2 == 0 { bb.min.y } else { bb.max.y },
                if i & 4 == 0 { bb.min.z } else { bb.max.z },
            )
        })
    };
    let screen = |p: DVec3| crate::viewport::overlays::project(vp, p, rect);
    let grown = band.expand(2.0);
    let inside = |p: DVec3| screen(p).is_some_and(|q| grown.contains(q));
    let box_inside = |bb: &crate::geometry::bounding_box::Aabb| corners(*bb).all(|p| inside(p));
    // Candidates: the feature's box reaches into the band on the screen.
    let in_band: Vec<&crate::cam::feature::CamFeature> = cam_engine
        .features
        .iter()
        .filter(|f| match f.bounds {
            Some(bb) => {
                let pts: Vec<egui::Pos2> = corners(bb).filter_map(|p| screen(p)).collect();
                !pts.is_empty() && egui::Rect::from_points(&pts).intersects(band)
            }
            None => inside(f.position),
        })
        .collect();
    if in_band.is_empty() {
        return Vec::new();
    }
    // Every visible face triangle in world space, with its face.
    let mut tris: Vec<([DVec3; 3], FaceId)> = Vec::new();
    for mesh in scene.render_meshes.values() {
        let Some(face_id) = mesh.cad_face_id else { continue };
        let Some(obj) = scene.objects.iter().find(|o| o.cad_body_id == Some(mesh.cad_body_id) && o.mesh_id.is_some()) else {
            continue;
        };
        if !scene.is_effectively_visible(obj.id) {
            continue;
        }
        let m = scene.world_matrix(obj.id).unwrap_or(DMat4::IDENTITY);
        for t in mesh.indices.chunks_exact(3) {
            let v = |k: usize| m.transform_point3(mesh.vertices[t[k] as usize]);
            tris.push(([v(0), v(1), v(2)], face_id));
        }
    }
    if tris.is_empty() {
        return in_band
            .iter()
            .filter(|f| f.bounds.as_ref().map_or(inside(f.position), box_inside))
            .map(|f| (f.id, f.face_ids.clone()))
            .collect();
    }
    // The box of each face.
    let mut face_box: std::collections::HashMap<FaceId, crate::geometry::bounding_box::Aabb> = Default::default();
    for (t, face) in &tris {
        let b = face_box.entry(*face).or_insert(crate::geometry::bounding_box::Aabb { min: t[0], max: t[0] });
        for p in t {
            b.min = b.min.min(*p);
            b.max = b.max.max(*p);
        }
    }
    let caps = opening_caps(scene);
    // An opening in a flat face is seen as closed: only the faces at its rim
    // (its own walls) are seen through it, not the far side of the part.
    // A face at the rim is seen through it when it reaches no deeper than half
    // the opening's width (the wall of a cut-out, not the inside of a tube
    // through its open end); a hole's or slot's middle (`deep`) always.
    let through_cap = |ray: Ray, at: f64, faces: &[FaceId], deep: bool| {
        caps.iter().any(|cap| {
            let denom = cap.normal.dot(ray.direction);
            if denom.abs() < 1e-9 {
                return false;
            }
            let t = (cap.origin - ray.origin).dot(cap.normal) / denom;
            if t <= 0.0 || t >= at - 0.05 {
                return false;
            }
            if cap.rim_faces.iter().any(|(f, d)| faces.contains(f) && (deep || *d <= cap.reach)) {
                return false;
            }
            let q = ray.origin + ray.direction * t - cap.origin;
            let hit = point_in_polygon(DVec2::new(q.dot(cap.u), q.dot(cap.v)), &cap.loop2d);
            hit
        })
    };
    let inv = vp.inverse();
    // The first face the eye meets on its way to `p` (with its distance and
    // that of `p`); `Some((own, 0, at))` when a closed opening hides `p`.
    let first_face = |p: DVec3, own: &[FaceId], deep: bool| -> Option<(FaceId, f64, f64)> {
        let c = vp * p.extend(1.0);
        if c.w.abs() < 1e-12 {
            return None;
        }
        let ray = ray_from_ndc(inv, DVec2::new(c.x / c.w, c.y / c.w), perspective);
        let at = (p - ray.origin).dot(ray.direction);
        if through_cap(ray, at, own, deep) {
            return Some((FaceId(u64::MAX), 0.0, at));
        }
        let mut best: Option<(FaceId, f64)> = None;
        for (t, face) in &tris {
            if let Some(hit) = crate::geometry::spatial_query::ray_triangle(ray, t[0], t[1], t[2]) {
                if best.is_none_or(|b| hit.t < b.1) {
                    best = Some((*face, hit.t));
                }
            }
        }
        best.map(|(f, t)| (f, t, at))
    };
    // The direction the eye looks at `p` along.
    let look = |p: DVec3| -> DVec3 {
        let c = vp * p.extend(1.0);
        if c.w.abs() < 1e-12 {
            return DVec3::NEG_Z;
        }
        ray_from_ndc(inv, DVec2::new(c.x / c.w, c.y / c.w), perspective).direction
    };
    // Flat faces and the way they look (outward, by the winding).
    let mut face_normal: std::collections::HashMap<FaceId, Option<DVec3>> = Default::default();
    for (t, face) in &tris {
        let n = (t[1] - t[0]).cross(t[2] - t[0]);
        if n.length() < 1e-9 {
            continue;
        }
        let n = n.normalize();
        face_normal
            .entry(*face)
            .and_modify(|e| {
                if e.is_some_and(|m| m.dot(n) < 0.999) {
                    *e = None;
                }
            })
            .or_insert(Some(n));
    }
    // The sides a feature lies on: the faces its walls seen are an opening
    // in (a hole, a cut-out's walls), else its flat faces seen; curved only:
    // the mean of what is seen.
    // Each side with the feature's faces on it.
    let sides_of = |f: &crate::cam::feature::CamFeature, seen_faces: &[FaceId], seen_n: DVec3| -> Vec<(DVec3, Vec<FaceId>)> {
        let mut v: Vec<(DVec3, Vec<FaceId>)> = caps
            .iter()
            .filter_map(|cap| {
                let rim: Vec<FaceId> = cap.rim_faces.iter().map(|(id, _)| *id).filter(|id| f.face_ids.contains(id) && seen_faces.contains(id)).collect();
                (!rim.is_empty()).then_some((cap.normal, rim))
            })
            .collect();
        if v.is_empty() {
            v = seen_faces.iter().filter_map(|id| face_normal.get(id).copied().flatten().map(|n| (n, vec![*id]))).collect();
        }
        if v.is_empty() && seen_n != DVec3::ZERO {
            v.push((seen_n.normalize(), seen_faces.to_vec()));
        }
        v
    };
    const SAMPLES: usize = 24;
    let shown: Vec<(&crate::cam::feature::CamFeature, Vec<(DVec3, Vec<FaceId>)>)> = in_band
        .into_iter()
        .filter_map(|f| {
            use crate::cam::feature::FeatureKind as K;
            // Faces turned to the eye (not seen edge-on), one sample each
            // triangle up to SAMPLES: those the eye meets first are seen.
            let own: Vec<(&[DVec3; 3], FaceId)> = tris
                .iter()
                .filter(|(_, face)| f.face_ids.contains(face))
                .filter_map(|(t, face)| {
                    let centre = (t[0] + t[1] + t[2]) / 3.0;
                    let n = (t[1] - t[0]).cross(t[2] - t[0]).normalize_or_zero();
                    (n.dot(look(centre)).abs() > 0.1).then_some((t, *face))
                })
                .collect();
            if own.is_empty() && !f.face_ids.iter().any(|id| face_box.contains_key(id)) {
                // No mesh of its own: its position, on every side.
                let ok = f.bounds.as_ref().map_or(inside(f.position), box_inside)
                    && first_face(f.position, &f.face_ids, true).is_none_or(|(_, d, at)| d >= at - 0.05);
                return ok.then(|| (f, Vec::new()));
            }
            let step = own.len().div_ceil(SAMPLES).max(1);
            // The triangles seen must lie in the band (not the hidden rest
            // of their face, such as a hole's far half).
            let mut seen_pts: Vec<DVec3> = Vec::new();
            let mut seen_faces: Vec<FaceId> = Vec::new();
            let mut seen_n = DVec3::ZERO;
            for (t, face) in own.iter().step_by(step) {
                let centre = (t[0] + t[1] + t[2]) / 3.0;
                if first_face(centre, std::slice::from_ref(face), false).is_none_or(|(hit, d, at)| hit == *face || d >= at - 0.05) {
                    seen_pts.extend_from_slice(&t[..]);
                    seen_n += (t[1] - t[0]).cross(t[2] - t[0]);
                    if !seen_faces.contains(face) {
                        seen_faces.push(*face);
                    }
                }
            }
            if !seen_pts.is_empty() {
                return seen_pts.iter().all(|p| inside(*p)).then(|| (f, sides_of(f, &seen_faces, seen_n)));
            }
            // A hole or slot seen along its axis shows only edge-on walls:
            // its middle open to the eye shows it, by its face nearest the eye.
            if !(matches!(f.kind, K::Hole | K::Slot)
                && first_face(f.position, &f.face_ids, true).is_none_or(|(hit, d, at)| f.face_ids.contains(&hit) || d >= at - 0.05))
            {
                return None;
            }
            let depth = |id: &FaceId| {
                face_box.get(id).map_or(f64::MAX, |b| {
                    let c4 = vp * ((b.min + b.max) * 0.5).extend(1.0);
                    c4.z / c4.w
                })
            };
            let near = f.face_ids.iter().filter(|id| face_box.contains_key(id)).min_by(|a, b| depth(a).total_cmp(&depth(b)))?;
            face_box
                .get(near)
                .is_some_and(box_inside)
                .then(|| (f, sides_of(f, std::slice::from_ref(near), DVec3::ZERO)))
        })
        .collect();
    // One side only: the one most of them lie on; on a tie the one turned
    // most to the eye, then the one looking up.
    let on = |sides: &[(DVec3, Vec<FaceId>)], side: DVec3| sides.iter().any(|(n, _)| n.dot(side) > 0.98);
    let probe = cam_engine.features.first().map_or(DVec3::ZERO, |f| f.position);
    let toward_eye = -look(probe);
    let side = shown
        .iter()
        .flat_map(|(_, sides)| sides.iter().map(|(n, _)| *n))
        .map(|side| {
            let count = shown.iter().filter(|(_, sides)| on(sides, side)).count();
            (side, count)
        })
        .max_by(|(a, ca), (b, cb)| {
            ca.cmp(cb)
                .then(a.dot(toward_eye).total_cmp(&b.dot(toward_eye)))
                .then(a.dot(up).total_cmp(&b.dot(up)))
        })
        .map(|(side, _)| side);
    // With each feature its faces on that side (a hole through both walls
    // of a tube: its top half only).
    shown
        .into_iter()
        .filter(|(_, sides)| sides.is_empty() || side.is_none_or(|side| on(sides, side)))
        .map(|(f, sides)| {
            let mut faces: Vec<FaceId> = Vec::new();
            for (n, fs) in &sides {
                if side.is_none_or(|side| n.dot(side) > 0.98) {
                    faces.extend(fs.iter().filter(|id| !faces.contains(id)).copied().collect::<Vec<_>>());
                }
            }
            if faces.is_empty() {
                faces = f.face_ids.clone();
            }
            (f.id, faces)
        })
        .collect()
}

/// An inner loop of a flat face (a hole or opening in it), seen as closed by
/// the rubber band: its plane, the loop in the plane's (u, v) and the faces
/// that meet the loop (the opening's walls).
struct OpeningCap {
    origin: DVec3,
    normal: DVec3,
    u: DVec3,
    v: DVec3,
    loop2d: Vec<DVec2>,
    /// Half the opening's smaller width: how deep a rim face may reach to be
    /// seen through it.
    reach: f64,
    /// The faces at the rim, with how deep they reach behind the face.
    rim_faces: Vec<(crate::scene::object_id::FaceId, f64)>,
}

/// The openings of every flat face of the visible bodies, in world space.
fn opening_caps(scene: &Scene) -> Vec<OpeningCap> {
    use std::collections::HashMap;
    let key = |p: DVec3| ((p.x * 1e3).round() as i64, (p.y * 1e3).round() as i64, (p.z * 1e3).round() as i64);
    // World vertices of each face mesh.
    let mut faces: Vec<(crate::scene::object_id::FaceId, Vec<DVec3>, &[u32])> = Vec::new();
    for mesh in scene.render_meshes.values() {
        let Some(face_id) = mesh.cad_face_id else { continue };
        let Some(obj) = scene.objects.iter().find(|o| o.cad_body_id == Some(mesh.cad_body_id) && o.mesh_id.is_some()) else {
            continue;
        };
        if !scene.is_effectively_visible(obj.id) {
            continue;
        }
        let m = scene.world_matrix(obj.id).unwrap_or(DMat4::IDENTITY);
        faces.push((face_id, mesh.vertices.iter().map(|v| m.transform_point3(*v)).collect(), &mesh.indices));
    }
    // Which faces have a vertex at a point.
    let mut at_point: HashMap<(i64, i64, i64), Vec<crate::scene::object_id::FaceId>> = HashMap::new();
    for (id, verts, _) in &faces {
        for v in verts {
            let e = at_point.entry(key(*v)).or_default();
            if !e.contains(id) {
                e.push(*id);
            }
        }
    }
    let mut caps = Vec::new();
    for (id, verts, idx) in &faces {
        if idx.len() < 3 {
            continue;
        }
        // Flat: every triangle along one normal.
        let tri_n = |t: &[u32]| {
            let (a, b, c) = (verts[t[0] as usize], verts[t[1] as usize], verts[t[2] as usize]);
            (b - a).cross(c - a)
        };
        let normal = idx.chunks_exact(3).map(tri_n).fold(DVec3::ZERO, |a, n| a + n).normalize_or_zero();
        let flat = normal != DVec3::ZERO
            && idx.chunks_exact(3).all(|t| {
                let n = tri_n(t);
                n.length() < 1e-9 || n.normalize().dot(normal) > 0.999
            });
        if !flat {
            continue;
        }
        // Boundary edges (used by one triangle), by welded position.
        let mut count: HashMap<((i64, i64, i64), (i64, i64, i64)), i32> = HashMap::new();
        let mut pos: HashMap<(i64, i64, i64), DVec3> = HashMap::new();
        for t in idx.chunks_exact(3) {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let (pa, pb) = (verts[a as usize], verts[b as usize]);
                let (ka, kb) = (key(pa), key(pb));
                if ka == kb {
                    continue;
                }
                pos.insert(ka, pa);
                pos.insert(kb, pb);
                *count.entry(if ka < kb { (ka, kb) } else { (kb, ka) }).or_insert(0) += 1;
            }
        }
        let mut next: HashMap<(i64, i64, i64), Vec<(i64, i64, i64)>> = HashMap::new();
        for ((ka, kb), n) in &count {
            if *n == 1 {
                next.entry(*ka).or_default().push(*kb);
                next.entry(*kb).or_default().push(*ka);
            }
        }
        // Chain the boundary into loops.
        let mut loops: Vec<Vec<(i64, i64, i64)>> = Vec::new();
        let mut used: std::collections::HashSet<(i64, i64, i64)> = Default::default();
        let mut starts: Vec<_> = next.keys().copied().collect();
        starts.sort();
        for start in starts {
            if used.contains(&start) {
                continue;
            }
            let mut lp = vec![start];
            used.insert(start);
            let mut cur = start;
            while let Some(n) = next.get(&cur).and_then(|ns| ns.iter().find(|n| !used.contains(n))) {
                used.insert(*n);
                lp.push(*n);
                cur = *n;
            }
            if lp.len() >= 3 {
                loops.push(lp);
            }
        }
        if loops.len() < 2 {
            continue;
        }
        let origin = verts[idx[0] as usize];
        let u = normal.any_orthonormal_vector();
        let v = normal.cross(u);
        let to2d = |lp: &[(i64, i64, i64)]| -> Vec<DVec2> {
            lp.iter().map(|k| {
                let q = pos[k] - origin;
                DVec2::new(q.dot(u), q.dot(v))
            }).collect()
        };
        let area = |p: &[DVec2]| {
            (0..p.len()).map(|i| p[i].perp_dot(p[(i + 1) % p.len()])).sum::<f64>().abs() * 0.5
        };
        let outer = (0..loops.len())
            .max_by(|a, b| area(&to2d(&loops[*a])).total_cmp(&area(&to2d(&loops[*b]))))
            .unwrap_or(0);
        for (i, lp) in loops.iter().enumerate() {
            if i == outer {
                continue;
            }
            let mut rim_faces: Vec<crate::scene::object_id::FaceId> = Vec::new();
            for k in lp {
                for f in at_point.get(k).into_iter().flatten() {
                    if f != id && !rim_faces.contains(f) {
                        rim_faces.push(*f);
                    }
                }
            }
            // An opening: its walls go into the material behind the face. A
            // boss standing on the face (walls in front) is no opening.
            let behind = |f: &crate::scene::object_id::FaceId| {
                faces.iter().find(|(g, _, _)| g == f).is_some_and(|(_, vs, _)| {
                    let d: Vec<f64> = vs.iter().map(|p| (*p - origin).dot(normal)).collect();
                    d.iter().any(|x| *x < -1e-3) && d.iter().all(|x| *x < 1e-3)
                })
            };
            if !rim_faces.iter().any(behind) {
                continue;
            }
            let rim_faces: Vec<_> = rim_faces
                .into_iter()
                .map(|f| {
                    let d = faces
                        .iter()
                        .find(|(g, _, _)| *g == f)
                        .map_or(0.0, |(_, vs, _)| vs.iter().map(|p| -(*p - origin).dot(normal)).fold(0.0, f64::max));
                    (f, d)
                })
                .collect();
            let loop2d = to2d(lp);
            let (lo, hi) = loop2d.iter().fold((DVec2::splat(f64::MAX), DVec2::splat(f64::MIN)), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
            let reach = 0.5 * (hi - lo).min_element();
            caps.push(OpeningCap { origin, normal, u, v, loop2d, reach, rim_faces });
        }
    }
    caps
}

fn point_in_polygon(p: DVec2, poly: &[DVec2]) -> bool {
    let mut inside = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[j]);
        if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
            inside = !inside;
        }
        j = i;
    }
    inside
}

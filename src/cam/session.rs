//! CAM session state bound into the scene graph.

use crate::cad::geometry::CadDocument;
use crate::cam::collision::{CollisionHit, CollisionKind, check_tip_full_with_tool_ex};
use crate::cam::collision_diagnostic::CamCollisionDiagnostic;
use crate::cam::cut_frame::CutFrame;
use crate::cam::engine::CamEngine;
use crate::cam::geometry_prep::{tip_axis_hit_remaining, tip_distance_to_cad};
use crate::cam::heightfield::{HeightField, RemovalProfile};
use crate::cam::machine::{
    box_mesh, fixture_aabbs, fixture_cad_from_aabb, machine_table_cad,
};
use crate::cam::occupancy::OccupancyGrid;
use crate::cam::octree::AdaptiveOctree;
use crate::cam::octree_async::{
    OctreeAsyncTimings, OctreeBuildIdentity, OctreeBuildRequest, OctreeLifecycle,
    OctreePendingBuild, spawn_octree_worker, try_recv_pending,
};
use crate::cam::path_check::PathCollisionReport;
use crate::cam::playback::{ToolPose, ToolpathPlayback};
use crate::cam::project::{
    CAM_PROJECT_VERSION, CamProjectError, CamProjectFile, MachineSnapshot, PlaybackSnapshot,
    ViewSnapshot,
};
use crate::cam::rest_machining::obstacles::CadObstacleGeometry;
use crate::cam::rest_machining::{
    AccessibilityContext, Connectivity, GlobalRestAbortReason, GlobalRestPlan,
    GlobalRestPlanStepAudit, RestComponentFeatures3D, RestMachiningCandidate,
    RestMachiningPreflightStatus, RestMaterialComponent, RestPlanCandidateStage,
    RestPlanScoreWeights, RestPreflightPackage, component_reachability, evaluate_rest_candidates,
    extract_rest_components, preflight_has_progress, rank_and_sequence,
    run_rest_preflight_with_export_wcs, select_next_candidate_index,
};
use crate::cam::rest_material_compare::{
    CompareOptions, RestMaterialComparison, TargetGeometryResolve, compare_rest_to_target,
    resolve_target_geometry, target_geometry_id,
};
use crate::cam::rest_material_display::{
    RestMaterialDisplayKind, SeekRebuildProfile, classify_rest_volume, remaining_fraction,
};
use crate::cam::rest_volume3d::RestVolume3D;
use crate::cam::safety_overlay::CamSafetyOverlay;
use crate::cam::stock::{OccupancyBuildReport, OccupancyBuildRequest, StockBox};
use crate::cam::tool::CuttingToolSpec;
use crate::cam::tool_library::{Material, ToolLibrary};
use crate::cam::tool_mesh::{end_mill_mesh, flute_dims, holder_dims, holder_mesh, holder_steps, scan_dims, pose_transform};
use crate::cam::toolpath::Toolpath;
use crate::cam::toolpath_gen::ToolpathGenError;
use crate::cam::toolpath_import::{ToolpathImportError, load_toolpath_file};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object::{BodyRole, ObjectKind, SceneObject};
use crate::scene::object_id::BodyId;
use crate::scene::object_id::MaterialId;
use crate::scene::object_id::{CadObjectId, IdGenerator, MeshId, OperationId, ToolId, ToolpathId};
use crate::scene::scene::{Scene, SceneError};
use crate::scene::transform::Transform3;
use glam::{DVec3, dvec3};
use std::collections::HashMap;
use std::path::Path;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering as AtomicOrdering};
use std::time::Instant;

pub mod parked;
pub mod place;

/// Actual vs wanted RestVolume3D raster (Phase 12.2).
#[derive(Debug, Clone, Copy)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct Rest3dRasterInfo {
    pub wanted_cell_mm: f64,
    pub actual_cell_mm: [f64; 3],
    pub grid: [usize; 3],
    pub stock_extent_mm: [f64; 3],
    pub cell_volume_mm3: f64,
    pub e_max_mm: f64,
    pub capped: bool,
}

/// Result of the GUI Auto-Plan → Bahnen pipeline (same code path as the ribbon).
#[derive(Debug, Clone)]
pub struct GuiPlanReport {
    pub features: usize,
    pub setups: usize,
    pub operations: usize,
    pub operations_feasible: usize,
    pub operations_limited: usize,
    pub operations_infeasible: usize,
    pub toolpaths: usize,
    /// Jobs that failed keep-out / generation (not counted in `toolpaths`).
    pub paths_failed: usize,
    pub stock_present: bool,
    pub plan_summary: String,
    pub paths_summary: String,
}

/// Phase 10.5 — session/renderer sync snapshot for interactive frame switches.
#[derive(Debug, Clone)]
pub struct FrameSyncSnapshot {
    pub label: String,
    pub operation_id: Option<u64>,
    pub toolpath_id: Option<u64>,
    pub cut_frame_z: Option<[f64; 3]>,
    pub cut_frame_origin: Option<[f64; 3]>,
    pub rest_bounds_min: Option<[f64; 3]>,
    pub rest_bounds_max: Option<[f64; 3]>,
    pub rest_occupied: usize,
    pub rest_carved: usize,
    pub rest_removed_mm3: f64,
    pub mesh_verts: usize,
    pub mesh_indices: usize,
    pub mesh_bounds_min: Option<[f64; 3]>,
    pub mesh_bounds_max: Option<[f64; 3]>,
    pub remaining_mesh_gpu_dirty: bool,
    pub playback_progress: f64,
}

impl FrameSyncSnapshot {
    pub fn to_log_line(&self) -> String {
        format!(
            "FRAME_SYNC label={} op={:?} path={:?} frame_z={:?} frame_o={:?} \
             rest_occ={} rest_carved={} rest_rm={:.3} rest_bb={:?}..{:?} \
             mesh_v={} mesh_i={} mesh_bb={:?}..{:?} dirty={} progress={:.4}",
            self.label,
            self.operation_id,
            self.toolpath_id,
            self.cut_frame_z,
            self.cut_frame_origin,
            self.rest_occupied,
            self.rest_carved,
            self.rest_removed_mm3,
            self.rest_bounds_min,
            self.rest_bounds_max,
            self.mesh_verts,
            self.mesh_indices,
            self.mesh_bounds_min,
            self.mesh_bounds_max,
            self.remaining_mesh_gpu_dirty,
            self.playback_progress
        )
    }
}

#[derive(Debug, Clone)]
pub struct FrameSwitchRecord {
}

impl GuiPlanReport {
    /// Fully planned / partially planned / not plannable from path success vs ops.
    pub fn planning_completeness(&self) -> &'static str {
        if self.operations == 0 {
            t!("session.not_plannable")
        } else if self.paths_failed == 0 && self.toolpaths > 0 {
            t!("session.fully_planned")
        } else if self.toolpaths > 0 {
            t!("session.partially_planned")
        } else {
            t!("session.not_plannable")
        }
    }

    pub fn status_line(&self) -> String {
        let failed = if self.paths_failed > 0 {
            t!("session.paths_failed", n = self.paths_failed)
        } else {
            String::new()
        };
        t!(
            "session.plan_status_line",
            plan = self.plan_summary,
            paths = self.paths_summary,
            completeness = self.planning_completeness(),
            features = self.features,
            setups = self.setups,
            ops = self.operations,
            ok = self.operations_feasible,
            limited = self.operations_limited,
            infeasible = self.operations_infeasible,
            toolpaths = self.toolpaths,
            failed = failed,
            stock = if self.stock_present { t!("session.yes_lower") } else { t!("session.no_lower") }
        )
    }
}

/// M43c — remesh interval of the live removal display while playing [ms].
pub const LIVE_REST_MESH_INTERVAL_MS: f64 = 60.0;
/// The same for the rest material all round a rotary axis (few patches).
pub const LIVE_RADIAL_MESH_INTERVAL_MS: f64 = 30.0;

/// M48 — planning field (CutFrame `frame`, axis ≈ world +Z) whose heights are
/// the top of the remaining material from the 3D rest volume: per field cell
/// the highest dexel top over a 4×4 sample of the cell (conservative).
fn rest3d_top_field(
    vol: &RestVolume3D,
    stock: &crate::cam::stock::StockBox,
    resolution: usize,
    frame: &CutFrame,
) -> HeightField {
    let mut hf = HeightField::from_stock_in_frame(stock, resolution, frame);
    let (nx, ny) = (hf.nx, hf.ny);
    let (cu, cv) = (
        hf.aabb.size().x / nx as f64,
        hf.aabb.size().y / ny as f64,
    );
    let bottom = hf.aabb.min.z;
    for iy in 0..ny {
        for ix in 0..nx {
            let mut top = f64::NEG_INFINITY;
            for sy in 0..4 {
                for sx in 0..4 {
                    let u = hf.aabb.min.x + (ix as f64 + (sx as f64 + 0.5) / 4.0) * cu;
                    let v = hf.aabb.min.y + (iy as f64 + (sy as f64 + 0.5) / 4.0) * cv;
                    let w = frame.world(DVec3::new(u, v, 0.0));
                    if let Some(t) = vol.dexel_top_at(w.x, w.y) {
                        top = top.max(t - frame.origin.z);
                    }
                }
            }
            let i = iy * nx + ix;
            // Never above the virgin field (no invented stock), never below bottom.
            hf.heights[i] = if top.is_finite() {
                top.min(hf.heights[i]).max(bottom)
            } else {
                bottom
            };
        }
    }
    hf
}

/// M44c — comparison tolerance [mm]: rest within this of the part is "done".
pub const REST_COMPARE_TOL_MM: f64 = 0.05;
/// Cell of the fine guard field of a 3D finishing [mm].
const FINE_GUARD_CELL_MM: f64 = 0.4;
/// Cells per axis of a fine guard field at most (a 400 mm relief: 0.2 mm).
const FINE_GUARD_MAX_CELLS: usize = 2048;

/// Cell of the fine guard field for a cutter of Ø `d` [mm]: a tenth of it,
/// 0.2 … 0.4 mm (coarser, only the middle of a small cutter is judged).
fn fine_cell_mm(d: f64) -> f64 {
    (d * 0.1).clamp(0.2, FINE_GUARD_CELL_MM)
}

/// A 3D job's material around its feature, finely (see [`fine_guard_field`]).
struct FineGuardField {
    field: HeightField,
    /// Removal stamp step [mm].
    step: f64,
    /// What the field covers (world).
    covers: Aabb,
}

/// Fine field of the stock over a 3D job's feature (`bounds`, a cutter of
/// Ø `tool_d` and two mm beyond it), every accepted path replayed on it; `None` without
/// bounds or with paths from another tool axis. The shared field's cells (the
/// stock over 64: 6 mm on a 400 mm relief) are wider than the cutters: a
/// cell a pass ran beside stayed as it was (2026-12-14), and on a large part
/// the rest a small cutter meets stayed hidden (2026-12-15).
fn fine_guard_field(
    bounds: Option<Aabb>,
    tool_d: f64,
    stock: &crate::cam::stock::StockBox,
    frame: &crate::cam::cut_frame::CutFrame,
    priors: &[(Toolpath, f64, RemovalProfile, DVec3)],
) -> Option<FineGuardField> {
    let fb = bounds?;
    if !priors.iter().all(|(_, _, _, a)| a.dot(frame.z) > 1.0 - 1e-9) {
        return None;
    }
    let m = tool_d + 2.0;
    let mut sub = stock.aabb;
    for k in 0..3 {
        if frame.z[k].abs() > 0.5 {
            continue;
        }
        sub.min[k] = sub.min[k].max(fb.min[k] - m);
        sub.max[k] = sub.max[k].min(fb.max[k] + m);
    }
    let extent = sub.size().max_element();
    let cells = ((extent / fine_cell_mm(tool_d)).ceil() as usize).clamp(64, FINE_GUARD_MAX_CELLS);
    let step = (extent / cells as f64).max(0.02);
    let mut local = stock.clone();
    local.aabb = sub;
    local.shape = crate::cam::stock::StockShape::Aabb;
    let mut fine = HeightField::from_stock_in_frame_cells(&local, cells, frame);
    for (path, r, profile, a) in priors {
        fine.apply_toolpath_append_with_profile_ex(path, 1.0, *r, step, *profile, Some(*a));
    }
    Some(FineGuardField { field: fine, step, covers: sub })
}

/// M44c — identity of a part-dexel cache entry (part meshes + ray grid).
#[derive(Debug, Clone, PartialEq)]
struct PartDexelKey {
    meshes: Vec<(MeshId, usize, usize)>,
    dims: (usize, usize),
    bounds: [u64; 6],
}

/// M44c — display mesh of `rv`, coloured by the target/actual comparison
/// when `compare` is on and a part mesh exists (part dexels cached).
fn rest_display_mesh(
    rv: &RestVolume3D,
    scene: &Scene,
    mesh_id: MeshId,
    compare: bool,
    cache: &mut Option<(PartDexelKey, std::sync::Arc<crate::cam::rest_dexel_mesh::PartDexels>)>,
    part_compare: &PartCompareMeshes,
) -> (crate::cad::geometry::RenderMeshData, Option<Vec<[f32; 4]>>) {
    let part = if compare { rest_part_dexels(rv, scene, cache, part_compare) } else { None };
    build_rest_display_mesh(rv, mesh_id, part.as_deref())
}

/// The display mesh of `rv`, coloured by the comparison with the part when
/// `part` is given (no scene access: also built off the UI thread).
fn build_rest_display_mesh(
    rv: &RestVolume3D,
    mesh_id: MeshId,
    part: Option<&crate::cam::rest_dexel_mesh::PartDexels>,
) -> (crate::cad::geometry::RenderMeshData, Option<Vec<[f32; 4]>>) {
    use crate::cam::rest_dexel_mesh as rm;
    match part {
        None => (rv.to_render_mesh(mesh_id), None),
        Some(part) => rm::build_compared(rv, mesh_id, rm::ray_classes(rv, part, REST_COMPARE_TOL_MM)),
    }
}

/// M44c — the part for the target/actual comparison: each body by its
/// calculation mesh ([`crate::cad::calc_mesh`]), whatever the display
/// tessellation (its chords lie up to its deflection off the surface and
/// read as gouges).
#[derive(Debug, Default)]
pub struct PartCompareMeshes {
    shapes: Vec<(crate::scene::object_id::BodyId, crate::cad::geometry::OcctShapeHandle)>,
    /// Relief bodies: the part is their mesh, the B-Rep only a box round it.
    reliefs: HashMap<crate::scene::object_id::BodyId, std::sync::Arc<crate::cad::calc_mesh::CalcMesh>>,
}

impl PartCompareMeshes {
    /// The bodies of a new model (the meshes are made when needed).
    pub fn set_bodies(&mut self, doc: Option<&CadDocument>) {
        self.shapes = doc.map(|d| d.bodies.iter().map(|b| (b.id, b.occt_shape.clone())).collect()).unwrap_or_default();
        self.reliefs = doc
            .iter()
            .flat_map(|d| &d.bodies)
            .filter_map(|b| Some((b.id, std::sync::Arc::new(crate::cad::calc_mesh::CalcMesh::of_relief(b.relief.as_ref()?)))))
            .collect();
    }

    /// The mesh of `body`; `Ok(None)` for a body without a B-Rep (its scene
    /// mesh is all there is), `Err` when its B-Rep cannot be meshed.
    fn mesh(&self, body: crate::scene::object_id::BodyId) -> Result<Option<std::sync::Arc<crate::cad::calc_mesh::CalcMesh>>, String> {
        if let Some(mesh) = self.reliefs.get(&body) {
            return Ok(Some(mesh.clone()));
        }
        let handle = self.shapes.iter().find(|(b, _)| *b == body).map(|(_, h)| h).filter(|h| h.is_present());
        handle.map(|h| h.calc_mesh()).transpose()
    }
}

/// A body of the part as the comparison sees it.
struct ComparePart {
    mesh: MeshId,
    /// Its mesh's size (the calculation mesh's triangles, or vertices and
    /// indices of the scene mesh).
    size: (usize, usize),
    /// The calculation mesh of its body; the scene mesh without a B-Rep.
    fine: Option<std::sync::Arc<crate::cad::calc_mesh::CalcMesh>>,
    world: glam::DMat4,
}

/// The bodies the comparison takes in; none when one of them cannot be
/// meshed (no comparison rather than one with half the part).
fn compare_parts(scene: &Scene, compare: &PartCompareMeshes) -> Vec<ComparePart> {
    let mut parts = Vec::new();
    for o in scene.objects.iter().filter(|o| o.is_finished_body()) {
        let Some((mesh, m)) = o.mesh_id.and_then(|id| Some((id, scene.render_meshes.get(&id)?))) else { continue };
        let Ok(fine) = o.cad_body_id.map_or(Ok(None), |b| compare.mesh(b)) else { return Vec::new() };
        let size = fine.as_ref().map_or((m.vertices.len(), m.indices.len()), |t| (t.triangle_count(), usize::MAX));
        parts.push(ComparePart { mesh, size, fine, world: scene.world_matrix(o.id).unwrap_or(glam::DMat4::IDENTITY) });
    }
    parts
}

/// Their triangles where the part stands.
fn compare_triangles(scene: &Scene, parts: &[ComparePart]) -> Vec<[DVec3; 3]> {
    let mut tris = Vec::new();
    for p in parts {
        match (&p.fine, scene.render_meshes.get(&p.mesh)) {
            (Some(t), _) => tris.extend(t.triangles(p.world)),
            (None, Some(m)) => {
                let v = |i: u32| p.world.transform_point3(m.vertices[i as usize]);
                tris.extend(m.indices.chunks_exact(3).map(|t| [v(t[0]), v(t[1]), v(t[2])]));
            }
            _ => {}
        }
    }
    tris
}

/// M44c — the part's dexels on the ray grid of `rv` (cached); `None`
/// without a workpiece.
fn rest_part_dexels(
    rv: &RestVolume3D,
    scene: &Scene,
    cache: &mut Option<(PartDexelKey, std::sync::Arc<crate::cam::rest_dexel_mesh::PartDexels>)>,
    compare: &PartCompareMeshes,
) -> Option<std::sync::Arc<crate::cam::rest_dexel_mesh::PartDexels>> {
    use crate::cam::rest_dexel_mesh as rm;
    let parts = compare_parts(scene, compare);
    if parts.is_empty() {
        return None;
    }
    let relief = scene
        .objects
        .iter()
        .filter(|o| o.is_finished_body() && o.mesh_id.is_some())
        .all(|o| o.cad_body_id.is_some_and(|b| compare.reliefs.contains_key(&b)));
    let b = rv.bounds;
    let key = PartDexelKey {
        meshes: parts.iter().map(|p| (p.mesh, p.size.0, p.size.1)).collect(),
        dims: rv.dexel_dims(),
        bounds: [
            b.min.x.to_bits(),
            b.min.y.to_bits(),
            b.min.z.to_bits(),
            b.max.x.to_bits(),
            b.max.y.to_bits(),
            b.max.z.to_bits(),
        ],
    };
    let part = match cache.as_ref() {
        Some((k, p)) if *k == key => p.clone(),
        _ => {
            let tris = compare_triangles(scene, &parts);
            let p = std::sync::Arc::new(if relief { rm::relief_dexels(rv, &tris) } else { rm::part_dexels(rv, &tris) });
            *cache = Some((key, p.clone()));
            p
        }
    };
    Some(part)
}

/// A display mesh being built off the UI thread (live removal while playing).
type PendingRestMesh = std::sync::mpsc::Receiver<(crate::cad::geometry::RenderMeshData, Option<Vec<[f32; 4]>>)>;

/// M44c — material of the rest object: neutral white under comparison colours.
fn set_rest_colors(scene: &mut Scene, oid: Option<CadObjectId>, mesh_id: MeshId, colors: Option<Vec<[f32; 4]>>) {
    let mat = if colors.is_some() {
        MaterialId(10)
    } else {
        Scene::default_material_for(ObjectKind::RemainingStock)
    };
    match colors {
        Some(c) => {
            scene.mesh_colors.insert(mesh_id, c);
        }
        None => {
            scene.mesh_colors.remove(&mesh_id);
        }
    }
    if let Some(oid) = oid {
        let _ = scene.set_material(oid, mat);
    }
}

/// The rest material all round the rotary axis as shown (see
/// [`crate::cam::rest_radial`]) and how far it is cut.
#[derive(Debug)]
struct RadialView {
    rest: crate::cam::rest_radial::RadialRest,
    /// The stock and cell size it was made from.
    stock: (crate::cam::stock::StockBox, f64),
    /// The paths before the active one, each by its content.
    done: Vec<u64>,
    /// The rest material after them: a jump back starts here.
    base: std::sync::Arc<crate::cam::rest_radial::RadialRest>,
    active: u64,
    progress: f64,
    part: Option<(RadialPartKey, std::sync::Arc<crate::cam::rest_radial::RadialPart>)>,
    /// The part the meshes are coloured by (`None`: plain).
    shown_part: Option<RadialPartKey>,
    patches: Vec<MeshId>,
    /// Patches whose mesh is behind `rest`.
    touched: Vec<bool>,
}

/// Part meshes (id, size) and where they stand.
type RadialPartKey = Vec<(MeshId, usize, usize, [u64; 16])>;

/// M43c — display-only rest volume carved along during playback.
#[derive(Debug)]
struct LiveRest {
    vol: RestVolume3D,
    path: ToolpathId,
    cumulative: bool,
    /// Path progress up to which `vol` is carved.
    progress: f64,
    dirty: bool,
    last_mesh: Option<Instant>,
    /// The display mesh being built in the background: the tool keeps
    /// moving while a large rest mesh (millions of vertices) is made.
    pending: Option<PendingRestMesh>,
}

/// Widest cell [mm] of the fields path generation works in (the default
/// raster of 64 cells keeps parts up to 256 mm below it).
pub const PLAN_FIELD_MAX_CELL_MM: f64 = 4.0;

/// Most columns of the stock taken over from an earlier clamping.
pub const FINISHED_STOCK_COLUMNS: usize = 250_000;

#[derive(Debug, Default)]
pub struct CamSession {
    ids: IdGenerator,
    /// Features (by stable key) an earlier clamping finished: a bore
    /// drilled to its full depth there. Its operations are not planned again;
    /// the value names the clamping and the operation. Set by the app with
    /// the clamping worked on.
    pub done_in_earlier_clamping: HashMap<String, String>,
    /// Path generation progress, read by the app's progress card while a
    /// worker generates; `None`: nobody watches.
    pub gen_progress: Option<std::sync::Arc<GenProgress>>,
    /// The part's rays for the gouge check, with the fingerprint of what they
    /// were made from ([`CamSession::part_checker`]).
    part_check: Option<(u64, std::sync::Arc<crate::cam::part_gouge::PartGougeChecker>)>,
    /// M56 — operations whose parameters changed after their path was made
    /// (and every later operation, which builds on its rest material). Cleared
    /// by the next path generation. Display only.
    pub outdated_ops: std::collections::HashSet<crate::scene::object_id::OperationId>,
    /// M79 — input fingerprint of every operation at its last path generation
    /// (operation, tool, setup, stock, chained over the machining order).
    pub path_inputs: HashMap<crate::scene::object_id::OperationId, u64>,
    /// The features the paths were made from, by content hash (`None`: not
    /// known, no path of an operation is exported).
    pub path_features: Option<parked::FeatureKeys>,
    /// What each path was made from (undo brings back only the same).
    path_origins: HashMap<ToolpathId, parked::PathOrigin>,
    /// Removed paths, for undo / redo.
    pub parked: parked::ParkedPaths,
    /// [`Self::path_environment`] of the generation pass, once it started.
    pass_environment: Option<u64>,
    /// A generation replaces its own paths: those are not kept.
    making_paths: bool,
    pub toolpaths: HashMap<ToolpathId, Toolpath>,
    /// Sorted by id (T number): the planner and every fallback see the tools
    /// in the same order in each run.
    pub tools: std::collections::BTreeMap<ToolId, CuttingToolSpec>,
    /// Persistent tool table (cam_tools.json).
    pub tool_library: ToolLibrary,
    /// The tool table was „übernommen“ (in memory) but not written to its
    /// file since; quitting asks first.
    pub tool_library_unsaved: bool,
    /// Workpiece material for feed/speed resolve from the library.
    pub library_material: Material,
    /// ToolpathId → scene node
    pub toolpath_objects: HashMap<ToolpathId, CadObjectId>,
    /// ToolId → scene node
    pub tool_objects: HashMap<ToolId, CadObjectId>,
    pub active_toolpath: Option<ToolpathId>,
    pub active_tool: Option<ToolId>,
    pub playback: ToolpathPlayback,
    /// egui wireframe tool overlay (optional).
    pub show_tool_preview: bool,
    /// Shaded GPU cylinder for the active tool (Phase 12).
    pub show_tool_mesh: bool,
    /// Tool holder mesh above the flute (Phase 13).
    pub show_tool_holder: bool,
    tool_mesh_id: Option<MeshId>,
    holder_mesh_id: Option<MeshId>,
    holder_object: Option<CadObjectId>,
    pub tool_mesh_gpu_dirty: bool,
    /// Last collision result for UI / material flash.
    pub collision: Option<CollisionKind>,
    /// Holder cylinder is currently in a machine obstacle (may coincide with flute hit).
    pub holder_colliding: bool,
    /// Obstacle AABB for collision-zone overlay (Phase 19).
    pub collision_zone: Option<Aabb>,
    /// Draw collision-zone wireframe when a hit is active.
    pub show_collision_zone: bool,
    /// Signed distance of the tip to remaining stock (Phase 15); ≤0 = in material.
    pub tip_clearance: Option<f64>,
    /// Unsigned tip→CAD-mesh distance (Phase 16); prefers selection.
    pub tip_part_distance: Option<f64>,
    /// Ray hit distance along −tool axis into remaining-stock mesh (Phase 16).
    pub tip_axis_hit: Option<f64>,
    /// Axis-aligned stock preview (Phase 9).
    pub stock: Option<StockBox>,
    pub stock_object: Option<CadObjectId>,
    pub show_stock: bool,
    /// Color completed vs remaining path during playback.
    pub show_machining_progress: bool,
    /// 2.5D height-field removal (planar / fast).
    pub heightfield: Option<HeightField>,
    /// Phase 10: world-space 3D remaining Occupancy (authoritative for volume / walls).
    pub rest3d: Option<RestVolume3D>,
    /// Explicit Sollgeometrie body ids (Phase 13.0). `None` → auto-resolve if unique.
    pub target_geometry_body_ids: Option<Vec<BodyId>>,
    /// Last Soll-/Ist-Vergleich; invalidated when Occupancy / stock / Soll change.
    pub last_rest_material_comparison: Option<RestMaterialComparison>,
    /// Draw deviation overlay points (does not alter Restmesh).
    pub show_deviation_overlay: bool,
    /// Phase 13.1 — extracted RemainingMaterial components (bound to diagnosis FP).
    pub rest_components: Vec<RestMaterialComponent>,
    /// Phase 13.1 — strategy/tool candidates for rest components.
    pub rest_candidates: Vec<RestMachiningCandidate>,
    /// Recognised features of the part, for the obstacles of the rest paths.
    pub rest_part_features: Vec<crate::cam::feature::CamFeature>,
    /// Phase 13.2 — last isolated preflight (commit only when Accepted).
    pub last_rest_preflight: Option<RestPreflightPackage>,
    /// Phase 13.30 — last classical Swept/Coverage export diagnosis (GUI).
    pub last_classical_export_diagnosis:
        Option<crate::cam::export_safety::ClassicalExportDiagnosis>,
    /// Counts the derivation passes of this session (plan / generate); the
    /// pocket stock and its diagnoses belong to one of them. No geometry: the
    /// version of the features is [`Self::feature_epoch`].
    pub session_derivation_seq: crate::cam::geometry_snapshot::SessionDerivationSeq,
    /// Phase 14.34.1 — version of the feature set by content (`from_features`).
    pub feature_epoch: crate::cam::geometry_snapshot::FeatureEpoch,
    /// Phase 14.34.1 — per-body geometry snapshots (identity only; no CAM effect).
    pub body_geometry_snapshots: std::collections::HashMap<
        crate::scene::object_id::BodyId,
        crate::cam::geometry_snapshot::GeometrySnapshot,
    >,
    /// Phase 14.34.1 — documented tolerance profile (values match existing constants).
    pub tolerance_profile: crate::cam::geometry_snapshot::ToleranceProfile,
    /// Phase 14.32.5 — per-operation pocket engine diagnosis (regional / classic).
    pub pocket_diagnoses: HashMap<OperationId, crate::cam::pocket_strategy::PocketGuiDiagnosis>,
    /// Radial engagement measured along each accepted milling path (warning only).
    pub engagement_reports: HashMap<OperationId, crate::cam::engagement_angle::EngagementReport>,
    /// Phase 14.32.5 — toolpath → FullyMachined export gate for pocket paths.
    pub(crate) pocket_export_ok: HashMap<ToolpathId, bool>,
    /// Selected rest-candidate index for GUI preflight/commit.
    pub selected_rest_candidate: Option<usize>,
    /// Draw rest-component centroids / bounds overlay.
    pub show_rest_components: bool,
    pub last_rest_component_extract_ms: f64,
    pub last_rest_candidate_eval_ms: f64,
    pub last_rest_preflight_ms: f64,
    /// Phase 13.5 — multi-strategy global plan (advisory; Occupancy remains authoritative).
    pub global_rest_plan: Option<GlobalRestPlan>,
    /// Phase 13.6 — adaptive feature profiles per component (from last evaluate).
    pub rest_component_features: Vec<RestComponentFeatures3D>,
    pub last_rest_classify_ms: f64,
    /// When true, remaining mesh is built from [`Self::rest3d`] (side walls / undercuts).
    pub remaining_mesh_from_rest3d: bool,
    /// M43c — display-only copy of the rest volume carved along while playing.
    /// Never used for planning, collision or export; dropped on pause, where
    /// the exact rebuild of [`Self::rest3d`] takes over.
    live_rest: Option<LiveRest>,
    /// Rest material shown all round the rotary axis while only 4-axis
    /// simultaneous paths have cut. Display only.
    radial: Option<RadialView>,
    /// Patches of [`Self::radial`] to upload again.
    dirty_rest_patches: Vec<MeshId>,
    /// M44c — colour the rest material by target/actual comparison (done /
    /// excess / gouge) when a part mesh is available. Display only.
    pub rest_compare_colors: bool,
    /// M44c — part material along the display rays (cached per part + grid).
    part_dexels: Option<(PartDexelKey, std::sync::Arc<crate::cam::rest_dexel_mesh::PartDexels>)>,
    /// M44c — the part tessellated finely for the comparison.
    pub part_compare: PartCompareMeshes,
    /// Rest material after the paths before one in the order, for the
    /// motion check (collision scan, export): see [`RestPrefixCache`].
    rest_prefix: RestPrefixCache,
    /// Max cell edge [mm] for RestVolume3D.
    pub rest3d_max_cell_mm: f64,
    /// Max cells per axis for RestVolume3D (Phase 12.8 profiles).
    ///
    /// Productive default remains **128**. Values 192/256 are isolated study configs
    /// only until explicitly promoted; do not treat as a released quality tier.
    pub rest3d_max_cells_per_axis: usize,
    /// Wireframe overlay of the height field (optional; mesh is primary in Phase 11).
    pub show_heightfield_wire: bool,
    /// Coarse occupancy / voxel wire overlay (Phase 17).
    pub show_occupancy: bool,
    pub occupancy: Option<OccupancyGrid>,
    /// Occupancy grid resolution per axis (8…32).
    pub occupancy_resolution: usize,
    /// Adaptive octree wire overlay (Phase 24).
    pub show_octree: bool,
    /// Derived AdaptiveOctree — optional, lazy, content-cached (Phase 12.4), async build (12.5).
    pub octree: Option<AdaptiveOctree>,
    /// Cache identity for [`Self::octree`] (content fingerprint + depth); `None` = not current.
    octree_cache_key: Option<OctreeBuildIdentity>,
    /// Lifecycle of the optional octree (Phase 12.5 / 12.6).
    octree_lifecycle: OctreeLifecycle,
    /// In-flight background build (at most one listener; orphans cancelled).
    octree_pending: Option<OctreePendingBuild>,
    /// Monotonic request counter (Phase 12.6).
    octree_request_generation: u64,
    /// Generation that may currently publish / is coalesced as active.
    octree_valid_generation: u64,
    /// Last async request / publish timings.
    pub octree_async_timings: OctreeAsyncTimings,
    /// Last observed GUI frame wall time [ms] (set by application when measured).
    pub last_gui_frame_ms: Option<f64>,
    pub last_gui_frame_max_ms: Option<f64>,
    /// Max subdivision depth for the octree (2…7).
    pub octree_max_depth: u8,
    /// Coarse octree SDF at the tool tip (Phase 24).
    pub tip_octree_clearance: Option<f64>,
    /// Last offline path collision scan (Phase 25).
    pub last_path_scan: Option<PathCollisionReport>,
    /// G4: toolpath the last path scan belongs to (display binding only).
    pub last_path_scan_path: Option<ToolpathId>,
    /// Draw path-scan hit markers in the viewport (Phase 26).
    pub show_path_scan_markers: bool,
    /// Draw M0/M1 markers on the toolpath (Phase 42).
    pub show_program_stops: bool,
    /// Color feed segments by programmed F (Phase 44).
    pub show_feed_colors: bool,
    /// Draw T-change markers on the toolpath (Phase 45).
    pub show_tool_changes: bool,
    /// Index into `last_path_scan.hits` for „Nächster Treffer“.
    pub path_scan_focus: usize,
    /// Safe / clearance Z for Rapid over stock XY (Phase 28).
    pub clearance_z: f64,
    pub clearance_enabled: bool,
    pub show_clearance_plane: bool,
    /// Offset above stock top when syncing clearance from Rohteil.
    pub clearance_offset: f64,
    /// Soft-limit / machine work envelope AABB (Phase 30).
    pub work_envelope: Option<Aabb>,
    pub work_envelope_enabled: bool,
    pub show_work_envelope: bool,
    /// Margin around stock when syncing envelope from Rohteil.
    /// Workpiece coordinate system origin (Phase 32).
    pub wcs_origin: glam::DVec3,
    pub show_wcs: bool,
    /// Phase 14.24 — authoritative keep-out / island / uncertain overlay (read-only).
    pub safety_overlay: CamSafetyOverlay,
    pub show_keepouts: bool,
    pub show_material_islands: bool,
    pub show_uncertain: bool,
    /// Phase 14.25 — integrated collision diagnostic (read-only mapping of existing checks).
    pub collision_diagnostic: CamCollisionDiagnostic,
    /// Focused diagnostic item index (selection / „Nächster“).
    pub collision_diag_focus: usize,
    pub show_collisions: bool,
    pub show_clearance_warnings: bool,
    pub show_uncertain_collisions: bool,
    pub show_collision_segments: bool,
    /// If set, active path was placed by adding this offset (Phase 37).
    /// Unplace subtracts *this* delta — not the current WCS (which may have moved).
    pub wcs_place_offset: Option<glam::DVec3>,
    /// After NC import, automatically place path on current WCS (Phase 41).
    pub auto_place_on_wcs: bool,
    /// The part is clamped in the chuck of the rotary axis (accepted
    /// 2026-12-06): the table stays at Z 0 (it does not follow the stock),
    /// the chuck replaces the jaws on the table as fixtures.
    pub rotary_mount: Option<crate::cam::machine_kinematics::RotaryMount>,
    /// Radius the shown chuck's jaws are opened to [mm] (0: closed).
    pub chuck_jaw_r: f64,
    /// The jaws, which move together, do not all meet the stock (a square
    /// bar in three jaws; four grip it).
    pub chuck_jaws_uneven: bool,
    /// The three-jaw chuck as a machine part (like the table): loaded from
    /// its STEP, placed by the machine data, not draggable.
    chuck_object: Option<CadObjectId>,
    /// The displayed fixture bodies as collision obstacles, with the key of
    /// what they were built from ([`Self::fixture_shapes`]).
    fixture_shape_cache: std::sync::Mutex<Option<(u64, Vec<crate::cam::collision::FixtureShape>)>>,
    chuck_mesh_id: Option<MeshId>,
    /// Shaded remaining-stock GPU mesh (Phase 11).
    pub show_remaining_mesh: bool,
    /// Fine rest material display (display rays per cell, see
    /// [`crate::cam::rest_volume3d::set_fine_display`]).
    pub rest_fine_display: bool,
    /// Display rays per cell of the rest material while playing (Wiedergabe-
    /// Optionen): fewer than at rest keep the cutter moving on large parts.
    pub live_rest_rays: usize,
    pub heightfield_resolution: usize,
    /// Target HeightField cell edge [mm] (drives resolution from stock size when > 0).
    pub heightfield_max_cell_mm: f64,
    /// Hard cap on HeightField cells per axis (8…128). Kept as legacy fixed-n when
    /// `heightfield_max_cell_mm <= 0`.
    ///
    /// Occupancy: when `stock_occupancy_max_cell_mm <= 0`, this field is also used as
    /// the fixed isotropic Occupancy resolution (legacy Phase-3 behaviour).
    pub stock_occupancy_resolution: usize,
    /// Desired maximum Occupancy cell edge [mm]. When > 0, resolution is derived from
    /// workpiece size; `stock_occupancy_resolution` becomes the per-axis cell cap.
    pub stock_occupancy_max_cell_mm: f64,
    /// Safety distance tool edge → stock for an entry from outside [mm];
    /// `None` = one tool diameter. Operations without an own value take it.
    pub entry_outside_clearance: Option<f64>,
    /// Last Occupancy build metrics (`None` if AABB / not built).
    pub last_occupancy_report: Option<OccupancyBuildReport>,
    /// Why the last stock create fell back to AABB (`None` = Occupancy/Oriented used or none).
    pub stock_aabb_fallback_reason: Option<String>,
    /// CutFrame used for rest-stock HF (set by planned generation; None = world XY/Z).
    pub heightfield_frame: Option<CutFrame>,
    /// Per-toolpath CutFrame for playback HF (Phase 9.2 — avoids last-job frame mismatch).
    toolpath_frames: HashMap<ToolpathId, CutFrame>,
    /// Plan order of successfully generated toolpaths (Phase 9.3 cumulative playback).
    toolpath_playback_order: Vec<ToolpathId>,
    /// Tool radius [mm] at generation time (for HF rebuild without CamEngine).
    toolpath_tool_radius: HashMap<ToolpathId, f64>,
    /// Cutting flute length [mm] at generation time (Phase 10.1 RestVolume3D).
    toolpath_flute_length: HashMap<ToolpathId, f64>,
    /// Removal profile at generation time.
    toolpath_removal_profile: HashMap<ToolpathId, RemovalProfile>,
    /// Phase 14.1 — last independent finishing quality report (GUI display only).
    pub last_finishing_quality:
        Option<crate::cam::threed_finishing::quality::FinishingQualityReport>,
    /// Phase 14.3 — last refinement report (GUI display only).
    pub last_finishing_refinement: Option<crate::cam::threed_finishing::refine::RefinementReport>,
    /// Phase 14.4 — last surface-domain plan summary counts (GUI display only).
    pub last_surface_domain_faces: Option<usize>,
    pub last_surface_domain_regions: Option<usize>,
    pub last_surface_domain_reachable: Option<usize>,
    /// When true, rebuild applies all prior plan paths then the active path to `progress`.
    /// When false, only the active path (single-bahn debug). Default: true after plan gen.
    pub playback_cumulative: bool,
    /// Jobs that failed generation / keep-out in the last `generate_planned_toolpaths`.
    pub last_toolpath_gen_failed: usize,
    /// What the 3D roughing left for the last 3D finishing, and the
    /// engagement allowed there [mm].
    #[cfg(test)]
    pub last_finish_rest: Option<(f64, f64)>,
    /// Last progress used to rebuild the field (dirty tracking).
    heightfield_progress_cached: f64,
    /// Active toolpath id last used for HF rebuild (dirty when selection changes).
    heightfield_path_cached: Option<ToolpathId>,
    /// Cumulative flag last used for HF rebuild.
    heightfield_cumulative_cached: bool,
    remaining_mesh_id: Option<MeshId>,
    remaining_object: Option<CadObjectId>,
    /// Set when the remaining-stock GPU mesh must be re-uploaded.
    pub remaining_mesh_gpu_dirty: bool,
    /// Phase 12.1 — Occupancy/mesh display is not yet matching requested seek.
    pub rest_material_stale: bool,
    /// Deferred seek progress (applied on next flush; avoids treating stale mesh as current).
    pub pending_seek_progress: Option<f64>,
    /// Last profiled Seek / rest rebuild (Phase 12.1 / 12.2).
    pub last_seek_profile: Option<crate::cam::rest_material_display::SeekRebuildProfile>,
    /// Show stock AABB wire as **reference geometry only** (not remaining material).
    pub show_stock_wire_reference: bool,
    /// Scratch timings filled by the last HeightField+Rest3D rebuild (same pass).
    last_direct_hf_reset_ms: f64,
    last_direct_hf_carve_ms: f64,
    last_direct_rest3d_virgin_ms: f64,
    last_direct_rest3d_carve_ms: f64,
    last_direct_occupancy_ms: f64,
    last_direct_octree_ms: f64,
    last_direct_octree_cache_lookup_ms: f64,
    last_direct_octree_cache_hit: bool,
    last_direct_octree_cache_miss: bool,
    last_direct_octree_built: bool,
    last_direct_octree_skipped: bool,
    last_direct_octree_nodes: usize,
    last_direct_octree_leaves: usize,
    last_direct_dispatch_ms: f64,
    last_direct_cell_capped: bool,
    last_direct_actual_cell: [f64; 3],
    last_direct_grid: [usize; 3],
    /// Phase 10.5 — interactive frame-switch diagnostics (GUI selection path).
    pub frame_switch_log: Vec<FrameSwitchRecord>,
    /// Machine table under stock (Phase 18).
    pub show_machine_table: bool,
    /// Tests: a part held on the rotary axis without a chuck (axis at Z 0,
    /// as before 2026-12-08) — the table lies under its stock.
    #[cfg(test)]
    pub test_table_under_stock: bool,
    /// The table stands with its corner in the machine zero (always in the
    /// app). Tests from before set their parts about the table's middle and
    /// its top at Z 0; [`Self::put_table_at_zero`] for those of the app's.
    pub table_at_zero: bool,
    /// [`Self::table_top`] the workpiece was placed for (see
    /// `AppState::follow_table`).
    pub table_base: DVec3,
    machine_table_object: Option<CadObjectId>,
    /// Plasma: the copies of the part drawn on the sheet.
    part_copy_objects: Vec<CadObjectId>,
    machine_table_mesh_id: Option<MeshId>,
    /// Fixture jaws flanking stock (Phase 18).
    pub show_fixtures: bool,
    pub(crate) fixture_objects: Vec<CadObjectId>,
    /// Sacrificial plate under the stock; change with [`Self::set_plate`].
    plate: Option<crate::cam::sacrificial_plate::SacrificialPlate>,
    plate_object: Option<CadObjectId>,
    plate_mesh_id: Option<MeshId>,
    /// Confirmed clamping per setup id (0 = without setup).
    pub clamping:
        std::collections::BTreeMap<u64, crate::cam::confirmation::ClampingConfirmation>,
    fixture_mesh_ids: Vec<MeshId>,
    /// Drop GPU meshes for table/fixtures on next sync.
    pub machine_mesh_gpu_dirty: bool,
}

/// The operation has no path any more: its link and the notes that are
/// results of the generation go. Returns the path and whether it had
/// „Nichts zu fräsen“ (a result of the old inputs as well).
pub(crate) fn drop_path_results(op: &mut crate::cam::operations::CamOperation) -> (Option<crate::scene::object_id::ToolpathId>, bool) {
    let had_note = nothing_to_cut_note(op).is_some();
    op.strategy_notes.retain(|n| {
        !crate::i18n::starts_with_key(n, NOTHING_TO_CUT_NOTE)
            && !crate::i18n::starts_with_key(n, crate::cam::engagement_angle::NOTE_PREFIX_KEY)
    });
    (op.toolpath_id.take(), had_note)
}

impl CamSession {
    pub fn remaining_mesh_id_public(&self) -> Option<MeshId> {
        self.remaining_mesh_id
    }

    /// Patches of the rest material whose GPU mesh is out of date.
    pub fn take_dirty_rest_patches(&mut self) -> Vec<MeshId> {
        std::mem::take(&mut self.dirty_rest_patches)
    }

    /// The rest material as shown all round the rotary axis (tests).
    #[cfg(test)]
    pub fn radial_rest(&self) -> Option<&crate::cam::rest_radial::RadialRest> {
        self.radial.as_ref().map(|v| &v.rest)
    }

    /// All comparison colours of the shown rest material (tests).
    #[cfg(test)]
    pub fn rest_colours(&self, scene: &Scene) -> Vec<[f32; 4]> {
        let Some(mid) = self.remaining_mesh_id else { return Vec::new() };
        let patches = scene.mesh_patches.get(&mid).into_iter().flatten().copied();
        std::iter::once(mid).chain(patches).filter_map(|m| scene.mesh_colors.get(&m)).flatten().copied().collect()
    }

    /// Scene object of the chuck, when shown.
    pub fn chuck_object_id(&self) -> Option<CadObjectId> {
        self.chuck_object
    }

    /// Chuck of the rotary axis as a machine part (accepted 2026-12-06):
    /// shown with the table when the machine data have a valid chuck, at
    /// the place they give; removed otherwise. Returns its face centre.
    pub fn sync_chuck_object(&mut self, scene: &mut Scene) -> Option<DVec3> {
        use crate::cam::machine_kinematics::RotaryConfig;
        let placed = match self.tool_library.machine.kinematics.rotary {
            RotaryConfig::Configured(a) if self.machine_table_object.is_some() => {
                a.chuck.filter(|c| c.is_valid() && c.on_table).map(|c| (c, a.axis_machine.normalize()))
            }
            _ => None,
        };
        let Some((chuck, u)) = placed else {
            if let Some(oid) = self.chuck_object.take() {
                if scene.get(oid).is_some_and(|x| x.kind == ObjectKind::MachineComponent) {
                    let _ = scene.remove(oid);
                }
            }
            if let Some(mid) = self.chuck_mesh_id.take() {
                scene.render_meshes.remove(&mid);
                self.machine_mesh_gpu_dirty = true;
            }
            return None;
        };
        let top = self.table_top();
        let face = chuck.face_centre(top, u);
        let path = crate::cam::machine::chuck_step_path(&self.tool_library.machine.chuck_step)?;
        let mut mesh = match crate::cam::machine::chuck_mesh_template(&path) {
            Ok(m) => m,
            Err(e) => {
                eprintln!("cam-develop: {e}");
                return None;
            }
        };
        let mesh_id = *self.chuck_mesh_id.get_or_insert_with(|| MeshId(9_300_000 + self.ids.next()));
        mesh.id = mesh_id;
        let q = crate::cam::machine_kinematics::chuck_model_turn(u);
        // The jaws closed onto what is clamped (as they stand on the
        // machine): the stock, without one the part.
        self.chuck_jaw_r = match (self.rotary_mount, self.stock.as_ref()) {
            (Some(_), Some(st)) => {
                let met = std::cell::Cell::new((f64::INFINITY, 0.0f64));
                let r = crate::cam::machine::open_chuck_jaws_onto(&mut mesh, |d, p, w| {
                    let at = st.reach_at_jaw(face, q * d, q * p, w);
                    met.set((met.get().0.min(at), met.get().1.max(at)));
                    at
                });
                self.chuck_jaws_uneven = met.get().1 - met.get().0 > 0.1;
                r.1
            }
            (Some(m), None) if m.part_d > 0.0 => {
                crate::cam::machine::open_chuck_jaws(&mut mesh, 0.5 * m.part_d);
                0.5 * m.part_d
            }
            _ => 0.0,
        };
        for v in &mut mesh.vertices {
            *v = face + q * *v;
        }
        for n in &mut mesh.normals {
            *n = q * *n;
        }
        let bb = chuck.boxes(top, u).iter().fold(None::<Aabb>, |acc, (b, _)| {
            Some(match acc {
                None => *b,
                Some(a) => Aabb { min: a.min.min(b.min), max: a.max.max(b.max) },
            })
        });
        scene.render_meshes.insert(mesh_id, mesh);
        self.machine_mesh_gpu_dirty = true;
        // Only the chuck object itself is reused (never another object that
        // happens to have the id).
        if let Some(oid) = self
            .chuck_object
            .filter(|o| scene.get(*o).is_some_and(|x| x.kind == ObjectKind::MachineComponent))
        {
            if let Some(obj) = scene.get_mut(oid) {
                obj.bounding_box = bb;
                obj.mesh_id = Some(mesh_id);
                obj.visible = self.chuck_shown();
            }
        } else {
            let oid = Self::alloc_scene_id(scene);
            let obj = SceneObject::new(oid, t!("session.three_jaw_chuck"), ObjectKind::MachineComponent)
                .with_mesh(mesh_id)
                .with_bounds(bb)
                .with_material(Scene::default_material_for(ObjectKind::Fixture));
            if scene.add(obj).is_ok() {
                if let Some(o) = scene.get_mut(oid) {
                    o.visible = self.chuck_shown();
                }
                self.chuck_object = Some(oid);
            }
        }
        Some(face)
    }

    pub fn is_machine_table(&self, id: CadObjectId) -> bool {
        self.machine_table_object == Some(id)
    }

    pub fn is_holder(&self, id: CadObjectId) -> bool {
        self.holder_object == Some(id)
    }

    pub fn remaining_object_id(&self) -> Option<CadObjectId> {
        self.remaining_object
    }

    pub fn new() -> Self {
        let mut s = Self {
            ids: IdGenerator::new(),
            // Tests plan with the built-in table, never the user's library
            // on disk (results must not depend on the machine they run on).
            tool_library: if cfg!(test) {
                ToolLibrary::default()
            } else {
                ToolLibrary::load_user_or_default()
            },
            tool_library_unsaved: false,
            library_material: Material::Aluminum,
            show_tool_preview: false,
            show_tool_mesh: true,
            show_tool_holder: true,
            show_stock: true,
            show_machining_progress: true,
            show_heightfield_wire: false,
            show_occupancy: false,
            occupancy_resolution: 16,
            show_octree: false,
            octree: None,
            octree_cache_key: None,
            octree_lifecycle: OctreeLifecycle::Missing,
            octree_pending: None,
            octree_request_generation: 0,
            octree_valid_generation: 0,
            octree_async_timings: OctreeAsyncTimings::default(),
            last_gui_frame_ms: None,
            last_gui_frame_max_ms: None,
            octree_max_depth: 5,
            show_path_scan_markers: true,
            show_program_stops: true,
            show_feed_colors: false,
            show_tool_changes: true,
            path_scan_focus: 0,
            clearance_z: 20.0,
            clearance_enabled: true,
            show_clearance_plane: true,
            clearance_offset: 5.0,
            work_envelope: None,
            work_envelope_enabled: true,
            show_work_envelope: true,
            wcs_origin: glam::DVec3::ZERO,
            show_wcs: true,
            safety_overlay: CamSafetyOverlay::default(),
            // Off in a new installation (2026-12-24); the choice made in the
            // setup is kept in the program settings.
            show_keepouts: false,
            show_material_islands: false,
            show_uncertain: true,
            collision_diagnostic: CamCollisionDiagnostic::default(),
            collision_diag_focus: 0,
            show_collisions: true,
            show_clearance_warnings: true,
            show_uncertain_collisions: true,
            show_collision_segments: true,
            wcs_place_offset: None,
            auto_place_on_wcs: false,
            rotary_mount: None,
            chuck_jaw_r: 0.0,
            chuck_jaws_uneven: false,
            chuck_object: None,
            fixture_shape_cache: Default::default(),
            gen_progress: None,
            part_check: None,
            chuck_mesh_id: None,
            show_remaining_mesh: true,
            rest_fine_display: true,
            live_rest_rays: crate::cam::rest_volume3d::DEXEL_RAYS_PER_CELL_COARSE,
            heightfield_resolution: 64,
            heightfield_max_cell_mm: 1.0,
            stock_occupancy_resolution: 96,
            stock_occupancy_max_cell_mm: 1.0,
            entry_outside_clearance: None,
            last_occupancy_report: None,
            stock_aabb_fallback_reason: None,
            heightfield_progress_cached: -1.0,
            heightfield_path_cached: None,
            heightfield_cumulative_cached: true,
            last_toolpath_gen_failed: 0,
            #[cfg(test)]
            last_finish_rest: None,
            last_finishing_quality: None,
            last_finishing_refinement: None,
            last_surface_domain_faces: None,
            last_surface_domain_regions: None,
            last_surface_domain_reachable: None,
            playback_cumulative: true,
            remaining_mesh_from_rest3d: true,
            live_rest: None,
            rest_compare_colors: true,
            part_dexels: None,
            radial: None,
            dirty_rest_patches: Vec::new(),
            part_compare: PartCompareMeshes::default(),
            rest_prefix: RestPrefixCache::default(),
            rest3d_max_cell_mm: 2.0,
            rest3d_max_cells_per_axis: 128,
            rest3d: None,
            target_geometry_body_ids: None,
            last_rest_material_comparison: None,
            show_deviation_overlay: false,
            rest_components: Vec::new(),
            rest_candidates: Vec::new(),
            rest_part_features: Vec::new(),
            last_rest_preflight: None,
            selected_rest_candidate: None,
            show_rest_components: false,
            last_rest_component_extract_ms: 0.0,
            last_rest_candidate_eval_ms: 0.0,
            last_rest_preflight_ms: 0.0,
            global_rest_plan: None,
            rest_component_features: Vec::new(),
            last_rest_classify_ms: 0.0,
            rest_material_stale: false,
            pending_seek_progress: None,
            last_seek_profile: None,
            show_stock_wire_reference: true,
            last_direct_hf_reset_ms: 0.0,
            last_direct_hf_carve_ms: 0.0,
            last_direct_rest3d_virgin_ms: 0.0,
            last_direct_rest3d_carve_ms: 0.0,
            last_direct_occupancy_ms: 0.0,
            last_direct_octree_ms: 0.0,
            last_direct_dispatch_ms: 0.0,
            last_direct_cell_capped: false,
            last_direct_actual_cell: [0.0; 3],
            last_direct_grid: [0; 3],
            show_machine_table: true,
            #[cfg(test)]
            test_table_under_stock: false,
            table_at_zero: !cfg!(test),
            table_base: DVec3::ZERO,
            show_fixtures: true,
            plate: None,
            plate_object: None,
            plate_mesh_id: None,
            clamping: Default::default(),
            show_collision_zone: true,
            playback: ToolpathPlayback::default(),
            ..Self::default()
        };
        s.table_base = s.table_top();
        s
    }

    /// The table as in the app (tests).
    #[cfg(test)]
    pub fn put_table_at_zero(&mut self) {
        self.table_at_zero = true;
        self.table_base = self.table_top();
    }

    /// Next derivation pass. Does not change feature_epoch / B-Rep identities.
    pub fn bump_session_derivation_only(&mut self) {
        self.session_derivation_seq = self.session_derivation_seq.bump();
    }

    /// Phase 14.34.1 — bump derivation + refresh feature epoch and per-body snapshots.
    pub fn bump_session_derivation(&mut self, engine: &CamEngine, doc: Option<&CadDocument>) {
        self.bump_session_derivation_only();
        self.refresh_geometry_snapshots(engine, doc);
    }

    /// Rebuild additive per-body [`GeometrySnapshot`]s from current features + B-Rep text.
    pub fn refresh_geometry_snapshots(&mut self, engine: &CamEngine, doc: Option<&CadDocument>) {
        use crate::cam::geometry_snapshot::{FeatureEpoch, GeometrySnapshot};
        self.feature_epoch = FeatureEpoch::from_features(&engine.features);
        self.tolerance_profile = crate::cam::geometry_snapshot::ToleranceProfile::current();
        self.body_geometry_snapshots.clear();
        let Some(doc) = doc else {
            return;
        };
        for body in &doc.bodies {
            let snap = GeometrySnapshot::new(
                body.id,
                Some(body.occt_shape.brep_bytes()),
                self.feature_epoch,
                self.session_derivation_seq,
                &self.tolerance_profile,
            );
            self.body_geometry_snapshots.insert(body.id, snap);
        }
    }

    /// Phase 10.5 — capture session + restmesh sync state (world-space rest).
    pub fn capture_frame_sync(&self, engine: &CamEngine, label: &str) -> FrameSyncSnapshot {
        self.capture_frame_sync_with_scene(engine, None, label)
    }

    pub fn capture_frame_sync_with_scene(
        &self,
        engine: &CamEngine,
        scene: Option<&Scene>,
        label: &str,
    ) -> FrameSyncSnapshot {
        let op_id = engine.selected_operation.map(|o| o.0);
        let tid = self.active_toolpath;
        let frame = tid
            .and_then(|id| self.toolpath_frames.get(&id).copied())
            .or(self.heightfield_frame);
        let (rest_bb_min, rest_bb_max, rest_occ, rest_carved, rest_rm) =
            if let Some(r3) = self.rest3d.as_ref() {
                (
                    Some([r3.bounds.min.x, r3.bounds.min.y, r3.bounds.min.z]),
                    Some([r3.bounds.max.x, r3.bounds.max.y, r3.bounds.max.z]),
                    r3.occupied_count(),
                    r3.carved_cells,
                    r3.removed_volume_mm3(),
                )
            } else {
                (None, None, 0, 0, 0.0)
            };
        let mut mesh_verts = 0usize;
        let mut mesh_indices = 0usize;
        let mut mesh_bb_min = rest_bb_min;
        let mut mesh_bb_max = rest_bb_max;
        if let Some(scene) = scene {
            if let Some(mid) = self.remaining_mesh_id {
                if let Some(mesh) = scene.render_meshes.get(&mid) {
                    mesh_verts = mesh.vertices.len();
                    mesh_indices = mesh.indices.len();
                    if !mesh.vertices.is_empty() {
                        let mut min = mesh.vertices[0];
                        let mut max = mesh.vertices[0];
                        for v in &mesh.vertices {
                            min = min.min(*v);
                            max = max.max(*v);
                        }
                        mesh_bb_min = Some([min.x, min.y, min.z]);
                        mesh_bb_max = Some([max.x, max.y, max.z]);
                    }
                }
            }
            if let Some(oid) = self.remaining_object {
                if let Some(obj) = scene.get(oid) {
                    if let Some(bb) = obj.bounding_box {
                        mesh_bb_min = Some([bb.min.x, bb.min.y, bb.min.z]);
                        mesh_bb_max = Some([bb.max.x, bb.max.y, bb.max.z]);
                    }
                }
            }
        }
        FrameSyncSnapshot {
            label: label.to_string(),
            operation_id: op_id,
            toolpath_id: tid.map(|t| t.0),
            cut_frame_z: frame.map(|f| [f.z.x, f.z.y, f.z.z]),
            cut_frame_origin: frame.map(|f| [f.origin.x, f.origin.y, f.origin.z]),
            rest_bounds_min: rest_bb_min,
            rest_bounds_max: rest_bb_max,
            rest_occupied: rest_occ,
            rest_carved: rest_carved,
            rest_removed_mm3: rest_rm,
            mesh_verts,
            mesh_indices,
            mesh_bounds_min: mesh_bb_min,
            mesh_bounds_max: mesh_bb_max,
            remaining_mesh_gpu_dirty: self.remaining_mesh_gpu_dirty,
            playback_progress: self.playback.progress,
        }
    }

    pub fn record_frame_switch(&mut self, before: FrameSyncSnapshot, mut after: FrameSyncSnapshot) {
        let t0 = std::time::Instant::now();
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        after.label = format!("{} elapsed_ms={elapsed_ms:.3}", after.label);
        eprintln!("cam-develop: {}", before.to_log_line());
        eprintln!("cam-develop: {}", after.to_log_line());
        self.frame_switch_log.push(FrameSwitchRecord {
        });
    }

    /// CutFrame recorded for a generated toolpath (playback / HF).
    pub fn toolpath_cut_frame(&self, id: ToolpathId) -> Option<CutFrame> {
        self.toolpath_frames.get(&id).copied()
    }

    #[cfg(test)]
    /// Tool radius [mm] recorded at toolpath generation (Phase 12.2 reference).
    pub fn toolpath_radius(&self, id: ToolpathId) -> Option<f64> {
        self.toolpath_tool_radius.get(&id).copied()
    }

    #[cfg(test)]
    /// Flute length [mm] recorded at toolpath generation.
    pub fn toolpath_flute_length_of(&self, id: ToolpathId) -> Option<f64> {
        self.toolpath_flute_length.get(&id).copied()
    }

    #[cfg(test)]
    /// Removal profile recorded at toolpath generation.
    pub fn toolpath_removal_profile_of(&self, id: ToolpathId) -> Option<RemovalProfile> {
        self.toolpath_removal_profile.get(&id).copied()
    }

    /// Actual RestVolume3D raster info (wanted vs real cell, CenterInside e_max).
    pub fn rest3d_raster_info(&self) -> Option<Rest3dRasterInfo> {
        let r3 = self.rest3d.as_ref()?;
        let c = r3.cell_size();
        let wanted = self.rest3d_max_cell_mm;
        let max_n = self.rest3d_max_cells_per_axis.max(8);
        let (_, _, _, _, capped) = self
            .stock
            .as_ref()
            .map(|s| StockBox::plan_occupancy_dims(&s.aabb, wanted.max(0.25), max_n))
            .unwrap_or((0, 0, 0, glam::DVec3::ZERO, false));
        Some(Rest3dRasterInfo {
            wanted_cell_mm: wanted,
            actual_cell_mm: [c.x, c.y, c.z],
            grid: [r3.nx, r3.ny, r3.nz],
            stock_extent_mm: self
                .stock
                .as_ref()
                .map(|s| {
                    let sz = s.size();
                    [sz.x, sz.y, sz.z]
                })
                .unwrap_or([0.0; 3]),
            cell_volume_mm3: r3.cell_volume_mm3(),
            e_max_mm: crate::cam::reference::center_inside_e_max(c.x, c.y, c.z),
            capped,
        })
    }

    /// Plan order of successfully generated toolpaths (Phase 9.3 cumulative playback).
    pub fn toolpath_playback_order(&self) -> &[ToolpathId] {
        &self.toolpath_playback_order
    }

    #[cfg(test)]
    /// Index of `id` in [`Self::toolpath_playback_order`], if present.
    pub fn toolpath_playback_index(&self, id: ToolpathId) -> Option<usize> {
        self.toolpath_playback_order.iter().position(|t| *t == id)
    }

    /// Prefer a feature-cutting path for playback abnahme (pocket/slot/adaptive/contour).
    pub fn preferred_playback_toolpath(&self, engine: &CamEngine) -> Option<ToolpathId> {
        use crate::cam::operations::OperationKind;
        let rank = |k: OperationKind| -> u8 {
            match k {
                OperationKind::PocketMilling => 0,
                OperationKind::SlotMilling => 1,
                OperationKind::AdaptiveClearing => 2,
                OperationKind::ContourMilling => 3,
                OperationKind::FaceMilling => 4,
                OperationKind::StockClearing => 5,
                OperationKind::Drilling => 6,
                OperationKind::ThreeDFinishing => 7,
                OperationKind::Chamfering => 8,
                OperationKind::ThreadMilling => 9,
                OperationKind::Engraving => 10,
                OperationKind::Reaming => 11,
                OperationKind::ThreeDRoughing => 12,
                OperationKind::Tapping => 13,
                OperationKind::SideFacing => 14,
                OperationKind::Wrapping => 15,
                OperationKind::MantleClearing => 16,
                OperationKind::ProfileTurning => 17,
                OperationKind::PlasmaCutting => 18,
                OperationKind::StepMilling => 19,
                OperationKind::VCarving => 20,
                OperationKind::RotaryMesh => 21,
                OperationKind::WrappedVCarving => 22,
                OperationKind::CenterDrilling => 23,
            }
        };
        engine
            .operations
            .iter()
            .filter(|o| o.toolpath_id.is_some())
            .min_by_key(|o| rank(o.kind))
            .and_then(|o| o.toolpath_id)
            .or_else(|| self.toolpaths.keys().next().copied())
    }

    /// Activate preferred path, align HF CutFrame, reset playback to start, refresh rest mesh.
    /// Returns a short status for the GUI / `--auto-plan` log (Phase 9.2).
    pub fn prepare_playback_view(
        &mut self,
        engine: &CamEngine,
        scene: &mut Scene,
    ) -> Option<(DVec3, DVec3, f64, String)> {
        let tid = self.preferred_playback_toolpath(engine)?;
        self.active_toolpath = Some(tid);
        self.playback.reset();
        let frame = self.toolpath_frames.get(&tid).copied();
        if let Some(f) = frame {
            self.heightfield_frame = Some(f);
        }
        self.rebuild_heightfield(true);
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        // Phase 14.24 — sync safety overlay to the preferred playback operation.
        if let Some(op_id) = engine
            .operations
            .iter()
            .find(|o| o.toolpath_id == Some(tid))
            .map(|o| o.id)
        {
            self.refresh_safety_overlay(engine, op_id);
        } else {
            self.safety_overlay.clear();
        }
        let tp = self.toolpaths.get(&tid)?;
        let name = tp.name.clone();
        let bb = tp.aabb()?;
        let span = bb.size().length().max(10.0);
        let (target, dir) = match frame {
            Some(f) => (f.origin, f.z),
            None => (bb.center(), DVec3::Z),
        };
        Some((target, dir, span, name))
    }

    /// Replace session tools from the persistent library.
    /// Specs only — no Struktur clutter; meshes are created lazily for the active tool.
    pub fn sync_tools_from_library(&mut self, scene: &mut Scene) -> Result<(), SceneError> {
        let specs = self.tool_library.to_session_tools(self.library_material);
        // Drop existing tool scene nodes (catalog is data, not a scene hierarchy).
        let old_ids: Vec<CadObjectId> = self.tool_objects.values().copied().collect();
        for id in old_ids {
            let _ = scene.remove(id);
        }
        if let Some(hid) = self.holder_object.take() {
            let _ = scene.remove(hid);
        }
        self.holder_mesh_id = None;
        let shown = self.active_tool;
        self.tools.clear();
        self.tool_objects.clear();
        self.active_tool = None;
        self.tool_mesh_id = None;
        for spec in specs {
            let id = spec.id;
            self.tools.insert(id, spec);
        }
        // The tool shown before stays shown; else the lowest number (never an
        // arbitrary one).
        // Plasma shows the torch, milling never does.
        let torch = |t: &CuttingToolSpec| t.kind == crate::cam::tool::ToolKind::PlasmaTorch;
        let plasma = self.is_plasma();
        let fits = |t: &CuttingToolSpec| torch(t) == plasma;
        let id = shown
            .filter(|id| self.tools.get(id).is_some_and(fits))
            .or_else(|| self.tools.iter().filter(|(_, t)| fits(t)).map(|(id, _)| *id).min_by_key(|id| id.0))
            .or_else(|| self.tools.keys().copied().min_by_key(|id| id.0));
        if let Some(id) = id {
            self.ensure_tool_scene(scene, id)?;
            self.active_tool = Some(id);
        }
        Ok(())
    }

    /// Create viewport mesh + holder for a library tool if missing.
    pub fn ensure_tool_scene(
        &mut self,
        scene: &mut Scene,
        tool_id: ToolId,
    ) -> Result<(), SceneError> {
        let Some(tool) = self.tools.get(&tool_id).cloned() else {
            return Ok(());
        };
        if self.tool_objects.contains_key(&tool_id) {
            self.active_tool = Some(tool_id);
            return Ok(());
        }
        // Remove other tool scene nodes — only the active cutter is visualized.
        let stale: Vec<CadObjectId> = self.tool_objects.values().copied().collect();
        for oid in stale {
            let _ = scene.remove(oid);
        }
        self.tool_objects.clear();

        let name = tool.name.clone();
        let mesh_id = MeshId(9_100_000 + self.ids.next());
        let mesh = end_mill_mesh(mesh_id, &tool, 48);
        let h = tool.flute_length.max(tool.diameter);
        let r = tool.diameter * 0.5;
        let bb = Aabb {
            min: dvec3(-r, -r, 0.0),
            max: dvec3(r, r, h),
        };
        scene.ensure_default_materials();
        scene.render_meshes.insert(mesh_id, mesh);
        let scene_id = Self::alloc_scene_id(scene);
        scene.add(
            SceneObject::new(scene_id, name, ObjectKind::CuttingTool)
                .with_mesh(mesh_id)
                .with_material(Scene::default_material_for(ObjectKind::CuttingTool))
                .with_bounds(Some(bb)),
        )?;
        if let Some(obj) = scene.get_mut(scene_id) {
            obj.visible = self.show_tool_mesh;
        }
        self.tool_objects.insert(tool_id, scene_id);
        self.active_tool = Some(tool_id);
        self.tool_mesh_id = Some(mesh_id);
        self.tool_mesh_gpu_dirty = true;
        // Another tool: the holder drawn so far is not its holder.
        if let Some(hid) = self.holder_object.take() {
            let _ = scene.remove(hid);
        }
        self.ensure_holder(scene, &tool)?;
        Ok(())
    }

    pub fn save_tool_library(&mut self) -> Result<(), String> {
        self.tool_library.save_user_file()?;
        self.tool_library_unsaved = false;
        Ok(())
    }

    fn alloc_scene_id(scene: &Scene) -> CadObjectId {
        let max = scene.objects.iter().map(|o| o.id.0).max().unwrap_or(0);
        CadObjectId(max + 1)
    }

    pub fn import_toolpath(
        &mut self,
        path: &Path,
        scene: &mut Scene,
    ) -> Result<ToolpathId, ToolpathImportError> {
        let id = ToolpathId(self.ids.next());
        let tp = load_toolpath_file(path, id)?;
        let pockets: Vec<u32> = {
            let mut v: Vec<u32> = tp.points.iter().filter_map(|p| p.tool_number).collect();
            v.sort_unstable();
            v.dedup();
            v
        };
        self.add_toolpath(tp, scene)
            .map_err(|e| ToolpathImportError::Other(e.to_string()))?;
        let _ = self.ensure_tools_for_pockets(scene, &pockets);
        if self.active_tool.is_none() {
            let _ = self.add_default_end_mill(scene, 10.0);
        }
        // Align active tool with T at path start.
        let _ = self.sync_tool_from_pose_t(scene);
        if self.auto_place_on_wcs {
            let _ = self.place_active_toolpath_on_wcs(scene);
        }
        Ok(id)
    }

    /// Import NC and place onto current WCS (Phase 41). Temporarily enables place.
    pub fn import_toolpath_on_wcs(
        &mut self,
        path: &Path,
        scene: &mut Scene,
    ) -> Result<ToolpathId, ToolpathImportError> {
        let prev = self.auto_place_on_wcs;
        self.auto_place_on_wcs = true;
        let result = self.import_toolpath(path, scene);
        self.auto_place_on_wcs = prev;
        // If WCS was world-zero, place is a no-op — still return Ok from import.
        result
    }

    /// Create missing end mills for NC T numbers (Phase 35).
    /// Returns how many tools were newly created.
    pub fn ensure_tools_for_pockets(
        &mut self,
        scene: &mut Scene,
        pockets: &[u32],
    ) -> Result<usize, SceneError> {
        let mut created = 0;
        for &pocket in pockets {
            if self.tool_id_for_pocket(pocket).is_some() {
                continue;
            }
            let diameter = match pocket {
                1 => 10.0,
                2 => 6.0,
                3 => 8.0,
                n => 5.0 + (n % 5) as f64,
            };
            let id = ToolId(self.ids.next());
            let name = t!("session.end_mill_pocket", d = format!("{diameter:.1}"), pocket = pocket);
            let tool = CuttingToolSpec::end_mill(id, name, diameter).with_pocket(pocket);
            self.add_tool_spec(scene, tool)?;
            created += 1;
        }
        Ok(created)
    }

    /// Same sequence the GUI uses after STEP load when Rohteil + Auto-Plan + Bahnen
    /// are applied: sync tools → optional stock from body AABB → plan → validate → paths.
    ///
    /// Does not invent operations. Unsupported / Unsuitable features stay excluded by
    /// the existing planner. Limited ops remain Limited and still emit paths.
    #[cfg(test)]
    pub fn run_gui_plan_pipeline(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        body_aabb: Option<Aabb>,
        create_stock_if_missing: bool,
    ) -> Result<GuiPlanReport, String> {
        self.run_gui_plan_pipeline_ex(engine, scene, None, body_aabb, create_stock_if_missing)
    }

    /// [`Self::run_gui_plan_pipeline`] with the CAD document: paths are
    /// generated like „Bahnen“, so every check that needs the B-Rep runs.
    pub fn run_gui_plan_pipeline_ex(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
        mut body_aabb: Option<Aabb>,
        create_stock_if_missing: bool,
    ) -> Result<GuiPlanReport, String> {
        self.sync_tools_from_library(scene)
            .map_err(|e| t!("session.tool_table_error", e = e))?;
        let tools: Vec<_> = self.tools.values().cloned().collect();
        if tools.is_empty() {
            return Err(t!("session.no_tools_in_table").into());
        }

        if create_stock_if_missing && self.stock.is_none() {
            if let Some(bb) = body_aabb {
                self.set_stock_from_aabb(scene, bb, 2.0)
                    .map_err(|e| t!("session.stock_error", e = e))?;
                // Onto the fixed table before anything is planned on it.
                if let Some(dz) = self.seat_on_table(engine, scene) {
                    body_aabb = body_aabb.map(|b| Aabb { min: b.min + DVec3::Z * dz, max: b.max + DVec3::Z * dz });
                }
            }
        }

        let breps = body_breps(doc, scene);
        engine.center_drill_first = self.tool_library.machine.center_drill_first;
        engine.outer_contour_order = self.tool_library.machine.outer_contour_order;
        let plan_summary = engine.run_automatic_plan_ex(
            &tools,
            self.wcs_origin,
            self.stock.as_ref(),
            (!breps.map.is_empty()).then_some(&breps.map),
        );
        drop(breps);
        engine.validate_all(&tools, self.stock.as_ref(), body_aabb.as_ref());

        let ops_total = engine.operations.len();

        let paths_summary = match self.generate_planned_toolpaths_ex(engine, scene, doc) {
            Ok(msg) => msg,
            Err(e) => t!("session.paths_error", e = e),
        };

        // Re-count after path generation — keep-out rejects may mark ops Limited.
        let ops_limited = engine
            .operations
            .iter()
            .filter(|o| matches!(o.feasibility, crate::cam::FeasibilityStatus::Limited))
            .count();
        let ops_infeasible = engine
            .operations
            .iter()
            .filter(|o| matches!(o.feasibility, crate::cam::FeasibilityStatus::Infeasible))
            .count();
        let ops_feasible = engine
            .operations
            .iter()
            .filter(|o| matches!(o.feasibility, crate::cam::FeasibilityStatus::Feasible))
            .count();

        Ok(GuiPlanReport {
            features: engine.features.iter().filter(|f| f.enabled).count(),
            setups: engine.setups.len(),
            operations: ops_total,
            operations_feasible: ops_feasible,
            operations_limited: ops_limited,
            operations_infeasible: ops_infeasible,
            toolpaths: self.toolpaths.len(),
            paths_failed: self.last_toolpath_gen_failed,
            stock_present: self.stock.is_some(),
            plan_summary,
            paths_summary,
        })
    }

    /// Generate 2.5D toolpaths from the planned CAM engine jobs and add them to the session.
    /// Links each successful path back to `CamOperation::toolpath_id`.
    /// Names follow Bearbeitungsreihenfolge (`N. Op-Name`).
    #[cfg(test)]
    pub fn generate_planned_toolpaths(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
    ) -> Result<String, ToolpathGenError> {
        self.generate_planned_toolpaths_ex(engine, scene, None)
    }

    /// Like [`Self::generate_planned_toolpaths`], with optional CAD document so
    /// `ThreeDFinishing` can materialize a temporary B-Rep for section/project.
    pub fn generate_planned_toolpaths_ex(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
    ) -> Result<String, ToolpathGenError> {
        let had_path: std::collections::HashSet<_> = engine
            .operations
            .iter()
            .filter(|o| o.toolpath_id.is_some())
            .map(|o| o.id)
            .chain(self.outdated_ops.iter().copied())
            .collect();
        // „Abbrechen“ reaches into the running operation (`cam::cancel`).
        let _cancel = crate::cam::cancel::scope(self.gen_progress.as_ref().map(|p| std::sync::Arc::clone(&p.cancel)));
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            self.generate_planned_toolpaths_inner(engine, scene, doc, &had_path)
        }));
        self.making_paths = false;
        match r {
            Ok(r) => r,
            Err(p) if crate::cam::cancel::is_cancelled(p.as_ref()) => Ok(self.after_cancel(engine, scene, &had_path)),
            Err(p) => std::panic::resume_unwind(p),
        }
    }

    fn generate_planned_toolpaths_inner(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
        had_path: &std::collections::HashSet<crate::scene::object_id::OperationId>,
    ) -> Result<String, ToolpathGenError> {
        // M65: findings as before the first pass (a fallback re-run must not
        // keep the refusals of paths it replaced).
        let findings_before = engine.machine_findings.clone();
        let mut msg = self.generate_planned_toolpaths_pass(engine, scene, doc)?;
        msg = self.after_generation_inputs(engine, msg);
        if self.gen_progress.as_ref().is_some_and(|p| p.cancelled()) {
            return Ok(self.after_cancel(engine, scene, had_path));
        }
        // A pocket whose path the engagement guard refused is tried again
        // with the next smaller cutter that fits (2026-12-18), at most
        // POCKET_RETOOL_ROUNDS times smaller.
        let mut retooled: Vec<String> = Vec::new();
        for _ in 0..POCKET_RETOOL_ROUNDS {
            let changed = self.retool_refused_pockets(engine, &body_breps(doc, scene).map);
            if changed.is_empty() {
                break;
            }
            retooled.extend(changed);
            engine.machine_findings = findings_before.clone();
            msg = self.generate_planned_toolpaths_pass(engine, scene, doc)?;
            msg = self.after_generation_inputs(engine, msg);
            if self.gen_progress.as_ref().is_some_and(|p| p.cancelled()) {
                return Ok(self.after_cancel(engine, scene, had_path));
            }
        }
        if !retooled.is_empty() {
            msg = t!("session.retool_summary", msg = msg, list = retooled.join(", "));
        }
        let msg = msg;
        // M65 — trochoidal clearing chosen by the auto plan is only kept when
        // its path passes every check; a refused path falls back to
        // Stock-Räumen (reason in the notes) and the plan is generated again.
        let fallback: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| {
                o.kind == crate::cam::operations::OperationKind::AdaptiveClearing
                    && o.strategy_notes
                        .first()
                        .is_some_and(|n| crate::cam::planning::is_trochoid_chosen_note(n))
                    && o.toolpath_id.is_none()
            })
            .map(|o| o.id)
            .collect();
        if fallback.is_empty() {
            return self.compare_trochoid_with_stock(engine, scene, doc, msg, findings_before, had_path);
        }
        for id in &fallback {
            if let Some(op) = engine.operation_mut(*id) {
                let reason = op
                    .strategy_notes
                    .iter()
                    .rev()
                    .find_map(|n| path_rejected_reason(n))
                    .map(|r| r.to_string())
                    .unwrap_or_else(|| t!("session.no_path").into());
                op.kind = crate::cam::operations::OperationKind::StockClearing;
                // The finishing passes were the adaptive clearing's.
                op.finish = Default::default();
                op.name = op.name.replacen(
                    crate::cam::operations::OperationKind::AdaptiveClearing.label(),
                    crate::cam::operations::OperationKind::StockClearing.label(),
                    1,
                );
                op.strategy_notes.retain(|n| !crate::i18n::starts_with_key(n, PATH_REJECTED_NOTE));
                op.strategy_notes[0] = t!("session.trochoid_rejected", reason = reason);
            }
        }
        engine.machine_findings = findings_before.clone();
        let msg = self.generate_planned_toolpaths_pass(engine, scene, doc)?;
        let msg = self.after_generation_inputs(engine, msg);
        if self.gen_progress.as_ref().is_some_and(|p| p.cancelled()) {
            return Ok(self.after_cancel(engine, scene, had_path));
        }
        let msg = t!("session.trochoid_fallback", msg = msg, n = fallback.len());
        self.compare_trochoid_with_stock(engine, scene, doc, msg, findings_before, had_path)
    }

    /// Pockets without a path because the engagement guard refused it: the
    /// next smaller cutter that fits (as the plan chooses), its cutting
    /// values, a note with the reason. Returns „name: Ø8 → Ø6“ per change.
    fn retool_refused_pockets(
        &self,
        engine: &mut CamEngine,
        breps: &std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>,
    ) -> Vec<String> {
        use crate::cam::operations::OperationKind as K;
        const GUARD_KEYS: [&str; 5] = [
            "engagement.plunge",
            "engagement.over_stepdown",
            "engagement.helix_steep",
            "engagement.outside_close",
            "engagement.helix_diameter",
        ];
        let tools: Vec<CuttingToolSpec> = self.tools.values().cloned().collect();
        let features = engine.features.clone();
        let mut out = Vec::new();
        for op in engine.operations.iter_mut() {
            // (A cutter the user insisted on stays.)
            if op.kind != K::PocketMilling || !op.enabled || op.toolpath_id.is_some() || op.tool_anyway.is_some_and(|a| Some(a.tool_id) == op.tool_id) {
                continue;
            }
            let Some(reason) = op.strategy_notes.iter().rev().find_map(|n| path_rejected_reason(n)).map(str::to_string) else {
                continue;
            };
            if !GUARD_KEYS.iter().any(|k| crate::i18n::starts_with_key(&reason, k)) {
                continue;
            }
            let Some(cur) = op.tool_id.and_then(|id| self.tools.get(&id)) else { continue };
            let Some(feat) = features.iter().find(|f| f.id == op.feature_id) else { continue };
            let Some(next) = crate::cam::planning::automatic_planner::next_smaller_pocket_tool(
                &tools,
                feat,
                op.approach,
                &features,
                breps.get(&feat.body_id).map(|p| p.as_path()),
                self.stock.as_ref(),
                cur.diameter,
            ) else {
                continue;
            };
            let Some(t) = self.tools.get(&next) else { continue };
            let (from, to) = (format!("{:.1}", cur.diameter), format!("{:.1}", t.diameter));
            crate::cam::cutting_data::change_tool(op, t, &self.tool_library.machine, self.library_material);
            op.strategy_notes.retain(|n| !crate::i18n::starts_with_key(n, PATH_REJECTED_NOTE));
            op.strategy_notes.push(t!("session.retool_note", from = from.clone(), to = to.clone(), reason = reason));
            out.push(format!("{}: Ø{from} → Ø{to}", feat.name));
        }
        out
    }

    /// The path of operation `target` only (browser: „Bahn erzeugen“). The
    /// operations before it are computed for the rest material it starts
    /// from; their paths stay only where they had one before. Operations
    /// after it without a path are skipped; those with one are computed
    /// again (they start from the rest `target` leaves). Paths that were
    /// outdated and are not rebuilt stay outdated.
    pub fn generate_toolpath_for(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
        target: crate::scene::object_id::OperationId,
    ) -> Result<String, ToolpathGenError> {
        let Some(op) = engine.operation(target) else {
            return Err(ToolpathGenError::InvalidContour(t!("session.single_path_no_op").into()));
        };
        let name = op.name.clone();
        if !op.enabled {
            return Err(ToolpathGenError::InvalidContour(t!("session.single_path_disabled", name = name)));
        }
        engine.recompute_order();
        let order = engine.operation_order.clone();
        let pos = order.iter().position(|id| *id == target).unwrap_or(order.len());
        let had_path: std::collections::HashSet<_> =
            engine.operations.iter().filter(|o| o.toolpath_id.is_some()).map(|o| o.id).collect();
        let outdated_before = self.outdated_ops.clone();
        // Later operations without a path: not computed.
        let skipped: Vec<_> = order[(pos + 1).min(order.len())..]
            .iter()
            .copied()
            .filter(|id| !had_path.contains(id))
            .filter(|id| engine.operation(*id).is_some_and(|o| o.enabled))
            .collect();
        for id in &skipped {
            if let Some(o) = engine.operation_mut(*id) {
                o.enabled = false;
            }
        }
        let r = self.generate_planned_toolpaths_ex(engine, scene, doc);
        for id in &skipped {
            if let Some(o) = engine.operation_mut(*id) {
                o.enabled = true;
            }
        }
        r?;
        // Paths computed only for the rest material leave again.
        let mut drop = Vec::new();
        for o in &mut engine.operations {
            if o.id != target && !had_path.contains(&o.id) {
                drop.extend(o.toolpath_id.take());
            }
        }
        self.remove_toolpaths(scene, &drop);
        // Outdated stays what was outdated and still has no new path.
        for id in outdated_before {
            if engine.operation(id).is_some_and(|o| o.toolpath_id.is_none()) {
                self.outdated_ops.insert(id);
            }
        }
        let op = engine.operation(target);
        if self.gen_progress.as_ref().is_some_and(|p| p.cancelled()) && op.is_some_and(|o| o.toolpath_id.is_none()) {
            return Ok(t!("session.single_path_cancelled", name = name));
        }
        Ok(match op.filter(|o| o.toolpath_id.is_some()) {
            Some(_) => t!("session.single_path_done", name = name),
            None => {
                let reason = op
                    .and_then(|o| o.strategy_notes.iter().rev().find_map(|n| path_rejected_reason(n)))
                    .map(str::to_string)
                    .unwrap_or_else(|| t!("session.no_path").into());
                t!("session.single_path_none", name = name, reason = reason)
            }
        })
    }

    /// [`Self::remove_toolpath`] for several, the rest material rebuilt once.
    pub fn remove_toolpaths(&mut self, scene: &mut Scene, ids: &[ToolpathId]) {
        if ids.is_empty() {
            return;
        }
        for &tid in ids {
            self.take_out(scene, tid);
            if self.active_toolpath == Some(tid) {
                self.active_toolpath = None;
                self.playback.reset();
                self.clear_collision_diagnostic();
            }
        }
        self.paths_changed(scene);
    }

    /// Generation cancelled: the paths made so far stay; operations that had
    /// a path (or an outdated one) and got none are outdated.
    fn after_cancel(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        had_path: &std::collections::HashSet<crate::scene::object_id::OperationId>,
    ) -> String {
        // Left in the middle of an operation: links to paths never stored,
        // paths no operation took.
        for o in &mut engine.operations {
            if o.toolpath_id.is_some_and(|t| !self.toolpaths.contains_key(&t)) {
                o.toolpath_id = None;
            }
        }
        let linked: std::collections::HashSet<_> = engine.operations.iter().filter_map(|o| o.toolpath_id).collect();
        let loose: Vec<_> = self.toolpaths.keys().copied().filter(|t| !linked.contains(t)).collect();
        if loose.is_empty() {
            self.heightfield_path_cached = None;
            self.rebuild_heightfield(true);
            if self.show_remaining_mesh {
                let _ = self.push_remaining_mesh(scene);
            }
        } else {
            self.remove_toolpaths(scene, &loose);
        }
        if let Some(p) = &self.gen_progress {
            p.checking();
        }
        let ops: Vec<_> = engine.operations.iter().filter(|o| o.enabled).collect();
        for o in &ops {
            if o.toolpath_id.is_none() && had_path.contains(&o.id) {
                self.outdated_ops.insert(o.id);
            }
        }
        let made = ops.iter().filter(|o| o.toolpath_id.is_some()).count();
        t!("session.paths_cancelled", made = made, ops = ops.len())
    }

    /// M79 — record the input fingerprints of the operations that got a path.
    pub(crate) fn after_generation_inputs(&mut self, engine: &mut CamEngine, msg: String) -> String {
        if let Some(p) = &self.gen_progress {
            p.checking();
        }
        // Undersized bores are judged on the finished plan (another operation may
        // finish them); the note is the last one, shown in the browser.
        let notes: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| o.toolpath_id.is_some())
            .flat_map(|o| {
                [self.open_hole_steps(engine, o), self.undersized_hole(engine, o)]
                    .into_iter()
                    .flatten()
                    .map(|n| (o.id, n))
            })
            .collect();
        for op in &mut engine.operations {
            op.strategy_notes
                .retain(|n| {
                    !crate::i18n::starts_with_key(n, UNDERSIZED_NOTE)
                        && !crate::i18n::starts_with_key(n, BORE_FINISH_NOTE)
                        && !crate::i18n::starts_with_key(n, OPEN_COUNTERSINK_NOTE)
                        && !crate::i18n::starts_with_key(n, OPEN_STEP_NOTE)
                        && !crate::i18n::starts_with_key(n, FREE_PART_NOTE)
                        && !crate::i18n::starts_with_key(n, CHAMFER_NOT_FREE_NOTE)
                });
        }
        // A chamfer needs the material beside its edge gone: checked here on
        // the rest material of the plan as the export will (user 2026-12-03:
        // say so when generating, not only at the export).
        let mut msg = msg;
        let blocked: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| o.kind == crate::cam::operations::OperationKind::Chamfering)
            .filter_map(|o| {
                let tp = self.toolpaths.get(&o.toolpath_id?)?;
                let tool = self.tools.get(&o.tool_id?)?;
                let r = self.check_path_against_rest(Some(engine), tp, tool, o.approach.normalize_or_zero()).ok()?;
                (r.verdict == crate::cam::collision::CollisionVerdict::Collision).then(|| {
                    let at = r
                        .hits
                        .first()
                        .and_then(|h| h.position_mm)
                        .map(|p| t!("session.at_point", x = format!("{:.1}", p.x), y = format!("{:.1}", p.y), z = format!("{:.1}", p.z)))
                        .unwrap_or_default();
                    (o.id, at)
                })
            })
            .collect();
        for (id, at) in &blocked {
            if let Some(op) = engine.operation_mut(*id) {
                op.strategy_notes.push(t!("session.chamfer_not_free_blocked", note = crate::i18n::tr(CHAMFER_NOT_FREE_NOTE), at = at));
                if op.feasibility == crate::cam::feasibility::FeasibilityStatus::Feasible {
                    op.feasibility = crate::cam::feasibility::FeasibilityStatus::Limited;
                }
            }
        }
        if let Some((_, at)) = blocked.first() {
            msg.push_str(&t!("session.chamfer_not_free_msg", note = crate::i18n::tr(CHAMFER_NOT_FREE_NOTE), at = at));
        }
        let finishes: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| o.toolpath_id.is_some())
            .filter_map(|o| Some((o.id, self.bore_finish_note(engine, o)?)))
            .collect();
        for (id, note) in finishes {
            if let Some(op) = engine.operation_mut(id) {
                op.strategy_notes.push(note);
            }
        }
        // A contour that cuts the part free without tabs.
        let free: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| {
                o.kind == crate::cam::operations::OperationKind::ContourMilling
                    && o.tabs.is_none()
                    && self.reaches_underside(o)
            })
            .map(|o| o.id)
            .collect();
        for id in free {
            if let Some(op) = engine.operation_mut(id) {
                op.strategy_notes.push(t!("session.free_part_no_tabs", note = crate::i18n::tr(FREE_PART_NOTE)));
            }
        }
        for (id, note) in notes {
            if let Some(op) = engine.operation_mut(id) {
                op.strategy_notes.push(t!("session.note_export_blocked", note = note));
                if op.feasibility == crate::cam::feasibility::FeasibilityStatus::Feasible {
                    op.feasibility = crate::cam::feasibility::FeasibilityStatus::Limited;
                }
            }
        }
        let fps = self.path_input_fingerprints(engine);
        self.path_inputs = engine
            .operations
            .iter()
            .filter(|o| o.toolpath_id.is_some() || nothing_to_cut_note(o).is_some())
            .filter_map(|o| fps.get(&o.id).map(|f| (o.id, *f)))
            .collect();
        self.path_features = Some(parked::feature_keys(engine));
        if let Some(env) = self.pass_environment.take() {
            self.record_origins(engine, env);
        }
        msg
    }

    /// M79 — fingerprint of everything a path depends on, per operation, in
    /// machining order and chained (an earlier change changes every later
    /// fingerprint: later paths build on its rest material): the operation's
    /// parameters (without its results: path id, feasibility, notes), its
    /// tool from the table, its setup, the stock and the WCS origin; under the
    /// plasma the cut chart line and the leads.
    pub fn path_input_fingerprints(
        &self,
        engine: &CamEngine,
    ) -> HashMap<crate::scene::object_id::OperationId, u64> {
        use std::hash::{Hash, Hasher};
        let mut base = std::collections::hash_map::DefaultHasher::new();
        if let Some(st) = &self.stock {
            format!("{:?}|{}|{}", st.aabb, st.margin, st.shape_kind_label()).hash(&mut base);
        }
        if let Some(p) = &self.plate {
            format!("Opferplatte {:?}", (p.thickness, p.margin)).hash(&mut base);
        }
        format!("{:?}", self.wcs_origin).hash(&mut base);
        format!("{:?}", self.entry_outside_clearance).hash(&mut base);
        if self.is_plasma() {
            self.tool_library.machine.plasma.path_inputs().hash(&mut base);
        }
        let mut chain = base.finish();
        let order: Vec<_> = if engine.operation_order.is_empty() {
            engine.operations.iter().map(|o| o.id).collect()
        } else {
            engine.operation_order.clone()
        };
        let mut out = HashMap::new();
        for id in order {
            let Some(op) = engine.operation(id) else {
                continue;
            };
            let mut v = serde_json::to_value(op).unwrap_or_default();
            if let Some(m) = v.as_object_mut() {
                for k in [
                    "toolpath_id",
                    "feasibility",
                    "feasibility_before_paths",
                    "strategy_notes",
                    "sequence",
                ] {
                    m.remove(k);
                }
            }
            let mut h = std::collections::hash_map::DefaultHasher::new();
            chain.hash(&mut h);
            v.to_string().hash(&mut h);
            if let Some(t) = op.tool_id.and_then(|t| self.tools.get(&t)) {
                serde_json::to_string(t).unwrap_or_default().hash(&mut h);
            }
            if let Some(su) = op.setup_id.and_then(|sid| engine.setup(sid)) {
                // Without its list of operations: the earlier ones are in the
                // chain, a later one changes nothing here.
                let mut v = serde_json::to_value(su).unwrap_or_default();
                if let Some(m) = v.as_object_mut() {
                    m.remove("operation_ids");
                }
                v.to_string().hash(&mut h);
            }
            chain = h.finish();
            out.insert(id, chain);
        }
        out
    }

    /// M65 — trochoidal clearings that got a path stay only when the plan as a
    /// whole does not lose a path by them (they leave a different rest than
    /// Stock-Räumen, a later operation may then exceed its stepdown). The plan
    /// is generated once with Stock-Räumen instead; the variant with more
    /// accepted paths wins (tie → trochoidal), and it is the one left in place.
    fn compare_trochoid_with_stock(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
        msg: String,
        findings_before: Vec<crate::cam::machine_kinematics::MachineFinding>,
        had_path: &std::collections::HashSet<crate::scene::object_id::OperationId>,
    ) -> Result<String, ToolpathGenError> {
        use crate::cam::operations::OperationKind as K;
        let troch: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| {
                o.kind == K::AdaptiveClearing
                    && o.toolpath_id.is_some()
                    && o.strategy_notes
                        .first()
                        .is_some_and(|n| crate::cam::planning::is_trochoid_chosen_note(n))
            })
            .map(|o| o.id)
            .collect();
        if troch.is_empty() {
            return Ok(msg);
        }
        let paths = |e: &CamEngine| {
            e.operations
                .iter()
                .filter(|o| o.enabled && o.toolpath_id.is_some())
                .count()
        };
        let with_troch = paths(engine);
        // The finishing passes go with the adaptive clearing.
        let passes: Vec<_> = troch.iter().map(|id| engine.operation(*id).map(|o| o.finish).unwrap_or_default()).collect();
        let set_kind = |e: &mut CamEngine, kind: K| {
            for (id, fin) in troch.iter().zip(&passes) {
                if let Some(op) = e.operation_mut(*id) {
                    op.finish = if kind == K::StockClearing { Default::default() } else { *fin };
                    let (from, to) = if kind == K::StockClearing {
                        (K::AdaptiveClearing, K::StockClearing)
                    } else {
                        (K::StockClearing, K::AdaptiveClearing)
                    };
                    op.kind = kind;
                    op.name = op.name.replacen(from.label(), to.label(), 1);
                }
            }
        };
        set_kind(engine, K::StockClearing);
        engine.machine_findings = findings_before.clone();
        let stock = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let m = self.generate_planned_toolpaths_pass(engine, scene, doc);
            m.map(|m| self.after_generation_inputs(engine, m))
        }));
        let unwound = match stock {
            Ok(m) => {
                let m = m?;
                (None, m)
            }
            Err(p) if crate::cam::cancel::is_cancelled(p.as_ref()) => (Some(p), String::new()),
            Err(p) => std::panic::resume_unwind(p),
        };
        let (unwound, stock_msg) = unwound;
        if unwound.is_some() || self.gen_progress.as_ref().is_some_and(|p| p.cancelled()) {
            // Cancelled in the comparison: the plan keeps trochoidal clearing;
            // paths from its first operation on were made for the other
            // variant and leave.
            set_kind(engine, K::AdaptiveClearing);
            let first = engine.operation_order.iter().position(|id| troch.contains(id)).unwrap_or(0);
            let mut drop = Vec::new();
            for id in engine.operation_order[first..].to_vec() {
                if let Some(op) = engine.operation_mut(id) {
                    drop.extend(op.toolpath_id.take());
                }
            }
            self.remove_toolpaths(scene, &drop);
            return Ok(self.after_cancel(engine, scene, had_path));
        }
        let with_stock = paths(engine);
        if with_stock > with_troch {
            for id in &troch {
                if let Some(op) = engine.operation_mut(*id) {
                    op.strategy_notes[0] = t!("session.trochoid_loses_paths", n = with_stock - with_troch);
                }
            }
            return Ok(t!("session.trochoid_costs_paths", msg = stock_msg, n = with_stock - with_troch));
        }
        // Trochoidal is at least as good: restore it (the session holds the
        // Stock-Räumen variant now).
        set_kind(engine, K::AdaptiveClearing);
        engine.machine_findings = findings_before;
        let msg = self.generate_planned_toolpaths_pass(engine, scene, doc)?;
        let msg = self.after_generation_inputs(engine, msg);
        if self.gen_progress.as_ref().is_some_and(|p| p.cancelled()) {
            return Ok(self.after_cancel(engine, scene, had_path));
        }
        Ok(t!("session.trochoid_kept", msg = msg))
    }

    fn generate_planned_toolpaths_pass(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
    ) -> Result<String, ToolpathGenError> {
        // M56: every path is rebuilt below — nothing stays outdated.
        self.outdated_ops.clear();
        self.pass_environment = None;
        // Refusals of the previous run are judged again below; findings of the
        // planner stay.
        engine.machine_findings.retain(|f| !f.is_from_path());
        let tools: Vec<CuttingToolSpec> = self.tools.values().cloned().collect();
        // Phase 14.0 / 14.33.2 — materialize per-body B-Rep temps for FaceMilling
        // narrowphase and ThreeDFinishing (kept alive for the generate loop).
        let breps = body_breps(doc, scene);
        let (body_brep, unplaced) = (&breps.map, &breps.unplaced);
        let mut _brep_temps: Vec<tempfile::NamedTempFile> = Vec::new();
        let mut jobs = engine.toolpath_jobs_ex(
            &tools,
            self.stock.as_ref(),
            if body_brep.is_empty() {
                None
            } else {
                Some(body_brep)
            },
        );
        // ThreeDFinishing / ThreeDRoughing: ensure brep_path even if Face path already set it.
        if let Some(doc) = doc {
            // Relief: the mesh where the body stands (scene placement).
            let mut relief_world: std::collections::HashMap<crate::scene::object_id::BodyId, std::sync::Arc<Vec<[DVec3; 3]>>> =
                std::collections::HashMap::new();
            for job in jobs.iter_mut().filter(|j| {
                matches!(
                    j.operation_kind,
                    crate::cam::operations::OperationKind::ThreeDFinishing
                        | crate::cam::operations::OperationKind::ThreeDRoughing
                        | crate::cam::operations::OperationKind::RotaryMesh
                        | crate::cam::operations::OperationKind::WrappedVCarving
                )
            }) {
                let Some(mesh) = doc.bodies.iter().find(|b| b.id == job.feature.body_id).and_then(|b| b.relief.as_ref()) else {
                    // Rundum 3D on a B-Rep: its tessellation (world, as placed).
                    if job.operation_kind == crate::cam::operations::OperationKind::RotaryMesh {
                        if let Some(path) = body_brep.get(&job.feature.body_id) {
                            job.relief = crate::cam::threed_finishing::top_map::brep_triangles(path)
                                .map(|f| std::sync::Arc::new(f.into_iter().flatten().collect()));
                        }
                    }
                    continue;
                };
                let tris = relief_world.entry(job.feature.body_id).or_insert_with(|| {
                    let world = scene
                        .objects
                        .iter()
                        .find(|o| o.cad_body_id == Some(job.feature.body_id))
                        .and_then(|o| scene.world_matrix(o.id))
                        .unwrap_or(glam::DMat4::IDENTITY);
                    std::sync::Arc::new(mesh.world_triangles(world))
                });
                job.relief = Some(tris.clone());
            }
            // Every plate on the plasma sheet: those a kerf apart share cuts.
            let plasma = jobs.iter().any(|j| j.operation_kind == crate::cam::operations::OperationKind::PlasmaCutting);
            let other = scene.unmachined_bodies();
            let plates = if plasma && self.rotary_mount.is_none() && doc.bodies.len() > 1 {
                doc.bodies.iter().filter(|b| !other.contains(&b.id)).filter_map(|b| body_brep.get(&b.id)).map(|p| crate::cam::plasma::plate_of(p)).collect()
            } else {
                Vec::new()
            };
            let plates = std::sync::Arc::new(plates);
            for job in &mut jobs {
                if job.operation_kind == crate::cam::operations::OperationKind::PlasmaCutting {
                    let mut settings = self.tool_library.machine.plasma.clone();
                    settings.plates = plates.clone();
                    // Clamped on the rotary axis: a tube, cut side by side.
                    settings.tube = self.plasma_tube(scene, doc);
                    settings.on_axis = self.rotary_mount.is_some();
                    // One operation per contour (none: the whole part).
                    settings.contour = engine.operation(job.operation_id).and_then(|o| o.plasma_contour);
                    job.plasma = Some(settings);
                }
                if !matches!(
                    job.operation_kind,
                    crate::cam::operations::OperationKind::ThreeDFinishing
                        | crate::cam::operations::OperationKind::ThreeDRoughing
                        | crate::cam::operations::OperationKind::PlasmaCutting
                ) && !clears_over_planar_face(job)
                {
                    continue;
                }
                if job.brep_path.is_some() {
                    continue;
                }
                if let Some(path) = body_brep.get(&job.feature.body_id) {
                    job.brep_path = Some(path.clone());
                } else if unplaced.contains(&job.feature.body_id) {
                    // Moved body without a placed B-Rep: no finishing on a stale pose.
                } else if let Some(body) = doc.bodies.iter().find(|b| b.id == job.feature.body_id) {
                    if let Ok(tmp) = tempfile::Builder::new()
                        .prefix("threed_finish_")
                        .suffix(".brep")
                        .tempfile()
                    {
                        if std::fs::write(tmp.path(), body.occt_shape.brep_bytes()).is_ok() {
                            job.brep_path = Some(tmp.path().to_path_buf());
                            _brep_temps.push(tmp);
                        }
                    }
                }
            }
        }
        // 3D roughing: the area and the depth its operation asks for.
        for job in jobs.iter_mut().filter(|j| j.operation_kind == crate::cam::operations::OperationKind::ThreeDRoughing) {
            use crate::cam::operations::RoughRegion;
            let Some(op) = engine.operation(job.operation_id) else { continue };
            let part = job
                .brep_path
                .as_deref()
                .filter(|_| op.rough_region == RoughRegion::Part && job.relief.is_none())
                .and_then(crate::cam::toolpath_gen::rough3d::part_bounds);
            crate::cam::toolpath_gen::rough3d::set_region(job, op.rough_region, part, op.rough_depth);
        }
        // 3D finishing of a free-form feature: only its faces (accepted
        // 2026-12-08); of a planar face (after Stufenfräsen): that face. Face order of the B-Rep = the body's face order.
        if let Some(doc) = doc {
            for job in jobs.iter_mut().filter(|j| {
                j.operation_kind == crate::cam::operations::OperationKind::ThreeDFinishing
                    && matches!(j.feature.kind, crate::cam::feature::FeatureKind::Freeform | crate::cam::feature::FeatureKind::PlanarFace)
            }) {
                let locals: Vec<i32> = doc
                    .bodies
                    .iter()
                    .find(|b| b.id == job.feature.body_id)
                    .map(|b| {
                        b.faces
                            .iter()
                            .filter(|f| job.feature.face_ids.contains(&f.id))
                            .map(|f| f.local_index as i32)
                            .collect()
                    })
                    .unwrap_or_default();
                if !locals.is_empty() {
                    let mut p = job
                        .threed_finish
                        .clone()
                        .unwrap_or_else(|| crate::cam::toolpath_gen::threed_params_for_job(job));
                    // Facets of a mesh: the B-Rep passes fall into pieces on
                    // them, so rows over the part's triangles instead.
                    let faceted = doc.bodies.iter().find(|b| b.id == job.feature.body_id).is_some_and(|b| {
                        b.faces.iter().filter(|f| job.feature.face_ids.contains(&f.id)).all(|f| f.surface_kind.is_planar())
                    });
                    if job.relief.is_none() && faceted {
                        if let Some(faces) = job.brep_path.as_deref().and_then(crate::cam::threed_finishing::top_map::brep_triangles) {
                            let region = locals.iter().filter_map(|&i| faces.get(i as usize)).flatten().copied().collect();
                            p.region_mesh = Some(std::sync::Arc::new(region));
                            job.relief = Some(std::sync::Arc::new(faces.into_iter().flatten().collect()));
                        }
                    }
                    p.region_faces = locals;
                    job.threed_finish = Some(p);
                }
            }
        }
        // Free-form part material above a cleared planar face (no feature of
        // its own): polygonal obstacles like a boss's.
        for job in jobs.iter_mut().filter(|j| clears_over_planar_face(j)) {
            let extra = crate::cam::toolpath_gen::rough3d::free_form_obstacles(job);
            // Planfräsen roughs with its own job: the same obstacles.
            if let Some(rj) = job.face_rough_job.as_mut() {
                rj.facing_obstacle_polys.extend(extra.iter().cloned());
            }
            job.facing_obstacle_polys.extend(extra);
        }
        // 3D finishing after a 3D roughing: its steps (up to a stepdown) and
        // allowance stand on the part — the entry ramps start above them.
        let rough3d_left = jobs
            .iter()
            .filter(|j| j.operation_kind == crate::cam::operations::OperationKind::ThreeDRoughing)
            .map(|j| crate::cam::toolpath_gen::rough3d::left_on_part_mm(j, false))
            .fold(0.0_f64, f64::max);
        if rough3d_left > 0.0 {
            for job in jobs.iter_mut().filter(|j| j.operation_kind == crate::cam::operations::OperationKind::ThreeDFinishing) {
                let mut p = job.threed_finish.clone().unwrap_or_else(|| crate::cam::toolpath_gen::threed_params_for_job(job));
                p.rest_above_part_mm = Some(rough3d_left + 0.6);
                job.threed_finish = Some(p);
                // The finishing takes those steps and the allowance: that is
                // its engagement (the guard's stepdown), not its Z-level
                // step, which stays in the parameters above (2026-12-08).
                job.stepdown = job.stepdown.max(rough3d_left + crate::cam::engagement_guard::DEPTH_TOL_MM);
            }
        }
        // Plasma copies: drawn where they are cut (none without a plasma job).
        let copies = jobs
            .iter()
            .find(|j| j.operation_kind == crate::cam::operations::OperationKind::PlasmaCutting)
            .and_then(|j| Some((j.brep_path.clone()?, j.plasma.clone()?, j.tool.diameter)))
            .map(|(brep, s, kerf)| crate::cam::plasma::copy_offsets(&brep, &s, kerf))
            .unwrap_or_default();
        self.sync_part_copies(scene, &copies);
        if jobs.is_empty() {
            return Ok(t!("session.no_jobs").into());
        }
        if let Some(p) = &self.gen_progress {
            p.begin_pass(jobs.len());
        }
        // Replace previous paths so playback/order stay in sync with the plan.
        self.clear_toolpaths(scene);
        self.making_paths = true;
        self.pass_environment = Some(self.path_environment(engine, scene));
        self.toolpath_playback_order.clear();
        self.toolpath_tool_radius.clear();
        self.toolpath_flute_length.clear();
        self.toolpath_removal_profile.clear();
        self.last_finishing_quality = None;
        self.last_finishing_refinement = None;
        self.last_surface_domain_faces = None;
        self.last_surface_domain_regions = None;
        self.last_surface_domain_reachable = None;
        self.last_toolpath_gen_failed = 0;
        // Phase 14.32.5 — new plan = new epoch; invalidate prior pocket diagnoses.
        // Phase 14.34.1 — bump session derivation seq in lockstep; refresh feature epoch + snapshots.
        self.bump_session_derivation(engine, doc);
        self.pocket_diagnoses.clear();
        self.engagement_reports.clear();
        self.pocket_export_ok.clear();
        // Adaptive entry side „Automatisch“: the stock side without clamping.
        let fixture_boxes: Vec<Aabb> = self
            .fixture_ids(scene)
            .iter()
            .filter_map(|id| world_aabb_of(scene, *id))
            .collect();
        for job in &mut jobs {
            // Safety distance for entries from outside: the session value.
            if job.entry.outside_clearance.is_none() {
                job.entry.outside_clearance = self.entry_outside_clearance;
            }
            if job.entry.side == crate::cam::operations::EntrySide::Auto {
                if let Some(st) = &job.stock_aabb {
                    job.entry.side = free_entry_side(st, &fixture_boxes);
                }
            }
        }
        // Attach additive GeometrySnapshot per job body (identity only).
        for job in &mut jobs {
            if let Some(snap) = self.body_geometry_snapshots.get(&job.feature.body_id) {
                job.geometry_snapshot = Some(snap.clone());
            }
        }
        for op in &mut engine.operations {
            op.toolpath_id = None;
            // Undo the downgrade of the previous run (Limited only; Infeasible
            // stays until validated again) and remember the starting point.
            use crate::cam::feasibility::FeasibilityStatus;
            if let Some(before) = op.feasibility_before_paths {
                if op.feasibility == FeasibilityStatus::Limited {
                    op.feasibility = before;
                }
            }
            op.feasibility_before_paths = Some(op.feasibility);
            // Drop prior path-reject notes so a re-run does not accumulate duplicates.
            op.strategy_notes.retain(|n| {
                !crate::i18n::starts_with_key(n, PATH_REJECTED_NOTE)
                    && !crate::i18n::starts_with_key(n, NOTHING_TO_CUT_NOTE)
                    && !crate::i18n::starts_with_key(n, UNDERSIZED_NOTE)
                    && !crate::i18n::starts_with_key(n, FREE_PART_NOTE)
                    && !crate::i18n::starts_with_key(n, OPEN_COUNTERSINK_NOTE)
                    && !crate::i18n::starts_with_key(n, OPEN_STEP_NOTE)
                    && !crate::i18n::starts_with_key(n, BORE_FINISH_NOTE)
                    && !crate::i18n::starts_with_key(n, "pocket.gui.engine")
                    && !crate::i18n::starts_with_key(n, "pocket.balance.line")
                    && !crate::i18n::starts_with_key(n, "pocket.gui.balance_unproven")
                    && !n.starts_with("POCKET_")
                    && !crate::i18n::starts_with_key(n, crate::cam::entry_calc::KEY_FIGURE_PREFIX_KEY)
                    && !crate::i18n::starts_with_key(n, crate::cam::engagement_angle::NOTE_PREFIX_KEY)
            });
        }
        let mut ok = 0usize;
        let mut err = 0usize;
        let mut nothing = 0usize;
        let mut last_err = String::new();
        let mut first_id: Option<ToolpathId> = None;
        // Cumulative rest stock across Face / Stock / Adaptive / Pocket / Contour.
        // Remap HF when consecutive rest jobs use different CutFrames (F5-B / Phase 9).
        let mut rest_hf: Option<HeightField> = None;
        let mut current_rest_frame: Option<CutFrame> = None;
        // M36 — material for the entry / engagement guard: stock minus every
        // *accepted* milling path (all strategies, incl. slots and drills).
        let mut guard_hf: Option<HeightField> = None;
        // The guard's and the planning field's fields of the frames left
        // behind (setups in other rotary positions, see `switch_frame`).
        let mut guard_kept: Vec<HeightField> = Vec::new();
        let mut rest_kept: Vec<HeightField> = Vec::new();
        // Accepted paths in plan order: material state of the engagement measurement.
        let mut engagement_priors: Vec<crate::cam::engagement_angle::PriorCut> = Vec::new();
        // Accepted paths with their removal profile: replayed on the fine
        // guard field of a 3D finishing (accepted 2026-12-08).
        let mut guard_priors: Vec<(Toolpath, f64, RemovalProfile, DVec3)> = Vec::new();
        let mut engagement_warned = 0usize;
        // The plate is material for planning and guard: floors below the stock
        // underside exist, and the stepdown limit holds in it too.
        let plan_stock = self.stock.clone().map(|mut s| {
            if matches!(s.shape, crate::cam::stock::StockShape::Aabb) {
                s.aabb.min.z -= self.plate.map_or(0.0, |p| p.thickness);
            }
            s
        });
        // W1.2 — productive material state in plan order (`RestVolume3D`, same
        // grid and carve as `rebuild_rest3d_timed`). Pocket export release is
        // decided on this balance; the pocket HeightField is planning-only.
        // M48: carved with every accepted path of the plan.
        // M47 — part gouge check for every generated path (finished part mesh
        // along vertical rays over the stock window). A part that cannot be
        // checked: no path, the reason with every operation. No part at all
        // (neither document nor scene has one): nothing to check against here,
        // the release for export asks for it.
        let (gouge_checker, part_refusal) = match self.part_checker(scene, doc) {
            Ok(c) => (c, None),
            Err(why) => (None, Some(why)),
        };
        // Part bodies that touch: their features are found one body at a
        // time, a cut into the neighbour is told as such.
        let touching = if gouge_checker.is_some() {
            crate::cam::touching_bodies::TouchingBodies::of_parts(scene, doc)
        } else {
            Default::default()
        };
        let mut cuts_in_neighbour = 0usize;
        // M48 — the 3D rest volume follows the whole plan (was: only up to the
        // last pocket); Z-axis rest-top queries read its exact Z-dexels.
        let mut plan_rest3d: Option<RestVolume3D> = self.stock.as_ref().map(|stock| {
            RestVolume3D::from_stock_ex(
                stock,
                self.rest3d_max_cell_mm,
                self.rest3d_max_cells_per_axis.max(8),
            )
        });
        // Through features end in the plate, when there is one.
        let mut plate_refusals = HashMap::new();
        for job in &mut jobs {
            if let Err(why) = self.extend_into_plate(job) {
                plate_refusals.insert(job.operation_id, why);
            }
        }
        // Nothing is machined on a fixture, a reference or the raw stock.
        for job in &jobs {
            if let Err(why) = assert_machined_body(scene, job.feature.body_id) {
                plate_refusals.entry(job.operation_id).or_insert(why);
            }
        }
        // 3D roughing paths accepted so far: what each left on the part.
        let mut rough3d_left_done: Vec<f64> = Vec::new();
        let mut finish_job;
        // Blind holes whose floor was milled flat (Bohrungsgrund planen,
        // path accepted) earlier in this run.
        let mut floored: std::collections::HashSet<crate::scene::object_id::FeatureId> = std::collections::HashSet::new();
        let mut bore_job;
        let mut turn_job;
        for (job_i, job) in jobs.iter().enumerate() {
            // Finished in an earlier clamping (a bore drilled through): no
            // path again.
            if let Some(done) = engine
                .feature(job.feature.feature_id)
                .filter(|f| !f.stable_key.is_empty())
                .and_then(|f| self.done_in_earlier_clamping.get(&f.stable_key))
                .cloned()
            {
                nothing += 1;
                if let Some(op) = engine.operation_mut(job.operation_id) {
                    op.toolpath_id = None;
                    op.strategy_notes.push(t!("session.nothing_to_cut", reason = t!("session.done_in_clamping", what = done)).into());
                }
                continue;
            }
            // 3D finishing after 3D roughing whose paths all came before it:
            // the steps they really left (cleared → one intermediate level)
            // instead of a whole stepdown — entries start lower, the guard
            // allows only that engagement.
            let job = {
                use crate::cam::operations::OperationKind as K;
                let before = jobs[..job_i].iter().filter(|j| j.operation_kind == K::ThreeDRoughing).count();
                if job.operation_kind == K::ThreeDFinishing && before > 0 && rough3d_left_done.len() == before {
                    let left = rough3d_left_done.iter().copied().fold(0.0_f64, f64::max);
                    finish_job = job.clone();
                    let mut p = finish_job.threed_finish.clone().unwrap_or_else(|| crate::cam::toolpath_gen::threed_params_for_job(&finish_job));
                    p.rest_above_part_mm = Some(left + 0.6);
                    finish_job.threed_finish = Some(p);
                    let own = engine.operation(job.operation_id).map_or(finish_job.stepdown, |o| o.stepdown);
                    finish_job.stepdown = own.max(left + crate::cam::engagement_guard::DEPTH_TOL_MM);
                    #[cfg(test)]
                    {
                        self.last_finish_rest = Some((left, finish_job.stepdown));
                    }
                    &finish_job
                } else {
                    job
                }
            };
            // Reiben / Gewindefräsen / Gewindebohren in a blind hole whose
            // drill point was milled out before: down to the floor (the
            // engine stopped them where the drilled bore has its full Ø).
            let job = {
                use crate::cam::operations::OperationKind as K;
                let full = job.feature.depth.max(0.0);
                if matches!(job.operation_kind, K::Reaming | K::ThreadMilling | K::Tapping)
                    && floored.contains(&job.feature.feature_id)
                    && job.depth > 1e-6
                    && job.depth < full - 1e-6
                {
                    let own = engine.operation(job.operation_id).map_or(0.0, |o| o.depth);
                    bore_job = job.clone();
                    bore_job.depth = if own > 1e-6 { own.min(full) } else { full };
                    &bore_job
                } else {
                    job
                }
            };
            // Profil drehfräsen after the roughing of the same profile: the
            // material its path really left.
            let job = match job.wrap.as_ref() {
                Some(w) if job.operation_kind == crate::cam::operations::OperationKind::ProfileTurning => {
                    match self.turned_stock_before(engine, job.operation_id, w) {
                        Some(t) => {
                            turn_job = job.clone();
                            if let Some(w) = turn_job.wrap.as_mut() {
                                w.turned = Some(t);
                            }
                            &turn_job
                        }
                        None => job,
                    }
                }
                _ => job,
            };
            if let Some(p) = &self.gen_progress {
                // Cancelled: the paths made so far stay, the rest is not computed.
                if p.cancelled() {
                    break;
                }
                let name = engine.operation(job.operation_id).map_or_else(String::new, |o| o.name.clone());
                p.at(job_i, name);
            }
            let unchecked = part_refusal.as_ref().filter(|_| !has_own_part_check(job.operation_kind));
            if let Some(reason) = plate_refusals.get(&job.operation_id).or(unchecked) {
                err += 1;
                last_err = reason.clone();
                if let Some(op) = engine.operation_mut(job.operation_id) {
                    use crate::cam::feasibility::FeasibilityStatus;
                    op.toolpath_id = None;
                    op.strategy_notes.push(t!("session.path_rejected", reason = reason));
                    if op.feasibility != FeasibilityStatus::Infeasible {
                        op.feasibility = FeasibilityStatus::Limited;
                    }
                }
                continue;
            }
            // M81 — key figures of the operation (assumed data sheet values,
            // capped entry slope, inconsistent limits, stepdown vs. flutes).
            // Not for the plasma torch (no flutes, no ramps).
            if job.operation_kind != crate::cam::operations::OperationKind::PlasmaCutting {
                let entries = !(matches!(
                    job.operation_kind,
                    crate::cam::operations::OperationKind::Drilling | crate::cam::operations::OperationKind::CenterDrilling
                ) && !job.helix_bore);
                let notes = crate::cam::entry_calc::key_figure_notes(
                    job.entry.slope,
                    job.stepdown,
                    &job.tool,
                    entries,
                );
                if let Some(op) = engine.operation_mut(job.operation_id) {
                    for n in notes {
                        if !op.strategy_notes.contains(&n) {
                            op.strategy_notes.push(n);
                        }
                    }
                }
            }
            // M33 — a bore under a counterbore is drilled only after its Senkstufe
            // has an exportable pocket path earlier in plan order. Otherwise the
            // drill would rapid into unmilled counterbore material (the finished-part
            // B-Rep does not contain it, so the classical swept check cannot see it).
            if let Some(reason) = counterbore_drill_block(engine, &self.pocket_export_ok, job) {
                err += 1;
                last_err = reason.clone();
                counterbore_drill_finding(engine, job, &reason);
                if let Some(op) = engine.operation_mut(job.operation_id) {
                    op.toolpath_id = None;
                    op.strategy_notes.push(t!("session.path_rejected", reason = reason));
                    use crate::cam::feasibility::FeasibilityStatus;
                    if matches!(
                        op.feasibility,
                        FeasibilityStatus::Feasible | FeasibilityStatus::Unknown
                    ) {
                        op.feasibility = FeasibilityStatus::Limited;
                    }
                }
                continue;
            }
            let mut pending_pocket_diag: Option<crate::cam::pocket_strategy::PocketGuiDiagnosis> =
                None;
            let id = ToolpathId(self.ids.next());
            // M46: slots and drilling also read the planning rest and record
            // their removal (previously later operations never saw it).
            let use_rest = matches!(
                job.operation_kind,
                crate::cam::operations::OperationKind::FaceMilling
                    | crate::cam::operations::OperationKind::StockClearing
                    | crate::cam::operations::OperationKind::AdaptiveClearing
                    | crate::cam::operations::OperationKind::PocketMilling
                    | crate::cam::operations::OperationKind::ContourMilling
                    | crate::cam::operations::OperationKind::ThreeDFinishing
                    | crate::cam::operations::OperationKind::ThreeDRoughing
                    | crate::cam::operations::OperationKind::SlotMilling
                    | crate::cam::operations::OperationKind::Drilling
                    | crate::cam::operations::OperationKind::CenterDrilling
                    | crate::cam::operations::OperationKind::Chamfering
            );
            let job_frame = crate::cam::toolpath_gen::cut_frame_for_job(job);
            if let Some(stock) = plan_stock.as_ref() {
                match guard_hf.as_mut() {
                    None => {
                        guard_hf = Some(HeightField::from_stock_in_frame(
                            stock,
                            self.plan_field_resolution(),
                            &job_frame,
                        ));
                    }
                    Some(hf) => {
                        if !hf.frame_matches(&job_frame) {
                            hf.switch_frame(stock, &job_frame, self.plan_field_resolution(), &mut guard_kept);
                        }
                    }
                }
            }
            // Taschen / Nut / Taschen-Kontur start below the material left in
            // their outline (accepted 2026-12-05): the cumulative material of
            // the guard, its highest point (M36 — no layer more than ap).
            let job_lowered;
            let job = match guard_hf.as_ref().and_then(|hf| outline_material_top(job, hf, &job_frame)) {
                Some(s) => {
                    let mut j = job.clone();
                    j.feature.material_top_axis = Some(s);
                    job_lowered = j;
                    &job_lowered
                }
                None => job,
            };
            // Restored when the guard rejects a path whose generation already
            // advanced the planning field (regional pocket stock).
            let rest_snapshot = rest_hf.clone();
            let rest_frame_snapshot = current_rest_frame;
            if use_rest {
                if let Some(stock) = plan_stock.as_ref() {
                    match rest_hf.as_mut() {
                        None => {
                            rest_hf = Some(HeightField::from_stock_in_frame(
                                stock,
                                self.plan_field_resolution(),
                                &job_frame,
                            ));
                            current_rest_frame = Some(job_frame);
                        }
                        Some(hf) => {
                            if !hf.frame_matches(&job_frame) {
                                hf.switch_frame(stock, &job_frame, self.plan_field_resolution(), &mut rest_kept);
                                current_rest_frame = Some(job_frame);
                            }
                        }
                    }
                }
            }
            // M48 — Z-axis face / slot / contour / drill jobs read the remaining
            // material top from the plan's 3D rest volume (exact Z per dexel,
            // max over each field cell); other jobs keep the planning field.
            let rest3d_field = if use_rest
                && matches!(
                    job.operation_kind,
                    crate::cam::operations::OperationKind::FaceMilling
                        | crate::cam::operations::OperationKind::SlotMilling
                        | crate::cam::operations::OperationKind::ContourMilling
                        | crate::cam::operations::OperationKind::Drilling
                        | crate::cam::operations::OperationKind::CenterDrilling
                )
                && job_frame.z.dot(DVec3::Z) > 0.999_999
            {
                match (plan_rest3d.as_ref(), self.stock.as_ref()) {
                    (Some(vol), Some(stock)) => Some(rest3d_top_field(
                        vol,
                        stock,
                        self.plan_field_resolution(),
                        &job_frame,
                    )),
                    _ => None,
                }
            } else {
                None
            };
            // A relief: its fine field (generation and guard alike).
            let relief_fine = plan_stock
                .as_ref()
                .filter(|_| job.relief.is_some() && job.operation_kind != crate::cam::operations::OperationKind::WrappedVCarving)
                .and_then(|st| fine_guard_field(job.feature.bounds, job.tool.diameter, st, &job_frame, &guard_priors));
            let rest_arg = if use_rest {
                relief_fine.as_ref().map(|f| &f.field).or(rest3d_field.as_ref()).or(rest_hf.as_ref())
            } else {
                None
            };
            // Phase 14.32.5 — PocketMilling uses run_pocket_strategy (regional).
            // Classic generate_with_rest only on explicit Unsupported fallback.
            let mut pocket_rest_already_applied = false;
            // (A cutter wider than the pocket: one groove, no regions.)
            let pocket_gen = if job.tool_anyway.is_none() && matches!(
                job.operation_kind,
                crate::cam::operations::OperationKind::PocketMilling
            ) {
                match plan_stock.as_ref() {
                    None => Err(ToolpathGenError::KeepOutCollision(
                        t!("session.pocket_no_stock").into(),
                    )),
                    Some(stock_box) => {
                        let table_bb = self
                            .checked_table_object()
                            .and_then(|oid| world_aabb_of(scene, oid));
                        let fixture_bbs = self.fixture_shapes(scene);
                        let epoch = self.session_derivation_seq;
                        // 3+1: a setup in a rotary position runs its pocket in
                        // the cut frame (accepted 2026-12-06).
                        let turned = job
                            .setup_id
                            .and_then(|sid| engine.setup(sid))
                            .and_then(|st| st.rotary_position)
                            .is_some_and(|p| p.angle_deg.abs() >= 1e-9);
                        let pocket_gen_for = |j: &crate::cam::toolpath_job::ToolpathJobSpec| {
                            let pocket_gen_fn = if turned {
                                crate::cam::pocket_strategy::gui_bridge::generate_pocket_in_rotary_position
                            } else {
                                crate::cam::pocket_strategy::generate_pocket_for_gui
                            };
                            pocket_gen_fn(
                                j,
                                id,
                                j.operation_id,
                                stock_box,
                                rest_arg,
                                epoch,
                                table_bb.as_ref(),
                                &fixture_bbs,
                            )
                        };
                        // Entry from outside through open sides (accepted
                        // 2026-12-05): entry points from the material state
                        // now; the path is kept only when the regional engine
                        // (collision incl. table / fixtures), the entry guard
                        // and the part check accept it — else the path as
                        // before (helix / ramp inside).
                        let outside = guard_hf
                            .as_ref()
                            .and_then(|ghf| open_side_entry_job(job, ghf))
                            .and_then(|je| match pocket_gen_for(&je) {
                                o @ (crate::cam::pocket_strategy::PocketPathOutcome::Accepted { .. }
                                | crate::cam::pocket_strategy::PocketPathOutcome::ClassicFallback { .. }) => {
                                    let tp = match &o {
                                        crate::cam::pocket_strategy::PocketPathOutcome::Accepted { toolpath, .. }
                                        | crate::cam::pocket_strategy::PocketPathOutcome::ClassicFallback { toolpath, .. } => toolpath,
                                        _ => unreachable!(),
                                    };
                                    let params = self.guard_params(&je, false);
                                    let guard_ok = guard_hf.as_ref().is_some_and(|ghf| {
                                        crate::cam::engagement_guard::check_toolpath_engagement(tp, ghf, &params).is_none()
                                    });
                                    let zones = crate::cam::toolpath_gen::dogbone_zones_world(&je);
                                    let part_ok = gouge_checker.as_ref().is_none_or(|c| {
                                        let check = |c: &crate::cam::part_gouge::PartGougeChecker| {
                                            c.check(
                                                tp,
                                                je.tool.diameter * 0.5,
                                                crate::cam::toolpath_gen::cut_approach_for_job(&je),
                                                RemovalProfile::from_tool(&je.tool),
                                                je.tool.flute_length,
                                            )
                                            .is_none()
                                        };
                                        if zones.is_empty() { check(c) } else { check(&c.without_disks(&zones)) }
                                    });
                                    (guard_ok && part_ok).then_some(o)
                                }
                                _ => None,
                            });
                        match outside.unwrap_or_else(|| pocket_gen_for(job)) {
                            crate::cam::pocket_strategy::PocketPathOutcome::Accepted {
                                toolpath: tp,
                                diagnosis,
                                stock,
                            }
                            | crate::cam::pocket_strategy::PocketPathOutcome::ClassicFallback {
                                toolpath: tp,
                                diagnosis,
                                stock,
                            } => {
                                // Export stays locked until the RestVolume3D
                                // balance below decides (W1.2, fail-closed).
                                self.pocket_export_ok.insert(id, false);
                                pending_pocket_diag = Some(diagnosis);
                                // Authoritative pocket stock HF → cumulative rest.
                                rest_hf = Some(stock.heightfield);
                                current_rest_frame = Some(job_frame);
                                pocket_rest_already_applied = true;
                                Ok(tp)
                            }
                            crate::cam::pocket_strategy::PocketPathOutcome::Rejected {
                                diagnosis,
                            } => {
                                self.pocket_diagnoses
                                    .insert(job.operation_id, diagnosis.clone());
                                if let Some(op) = engine.operation_mut(job.operation_id) {
                                    for line in diagnosis.lines_de() {
                                        op.strategy_notes.push(line);
                                    }
                                    op.toolpath_id = None;
                                    use crate::cam::feasibility::FeasibilityStatus;
                                    if matches!(
                                        op.feasibility,
                                        FeasibilityStatus::Feasible | FeasibilityStatus::Unknown
                                    ) {
                                        op.feasibility = FeasibilityStatus::Limited;
                                    }
                                }
                                Err(ToolpathGenError::KeepOutCollision(diagnosis.message))
                            }
                        }
                    }
                }
            } else {
                crate::cam::toolpath_gen::generate_with_rest(job, id, rest_arg)
            };
            // A rest of an earlier clamping (2026-12-23): its path cuts
            // only where the stock that clamping left still is.
            let rest_op = engine.operation(job.operation_id).is_some_and(|o| o.rest_of.is_some()) && job.wcs.tool_axis().z > 1.0 - 1e-9;
            let pocket_gen = match pocket_gen {
                Ok(mut tp) if rest_op => {
                    self.trim_to_taken_stock(plan_rest3d.as_ref(), &mut tp, &job.tool);
                    Ok(tp)
                }
                other => other,
            };
            match pocket_gen {
                Ok(tp) if rest_op && !tp.has_cutting_move() => {
                    nothing += 1;
                    self.pocket_export_ok.remove(&id);
                    self.pocket_diagnoses.remove(&job.operation_id);
                    rest_hf = rest_snapshot;
                    current_rest_frame = rest_frame_snapshot;
                    if let Some(op) = engine.operation_mut(job.operation_id) {
                        op.toolpath_id = None;
                        op.strategy_notes.push(t!("session.nothing_to_cut", reason = t!("session.rest_out_of_reach")).into());
                    }
                }
                // Pockets keep their own release (material balance).
                // On the stock an earlier clamping left: a path that touches
                // none of it was milled there already.
                Ok(tp)
                    if job.operation_kind != crate::cam::operations::OperationKind::PocketMilling
                        && tp.has_cutting_move()
                        && job.wcs.tool_axis().z > 1.0 - 1e-9
                        && self.taken_stock_misses(plan_rest3d.as_ref(), &tp, &job.tool) =>
                {
                    nothing += 1;
                    if let Some(op) = engine.operation_mut(job.operation_id) {
                        op.toolpath_id = None;
                        op.strategy_notes.push(t!("session.nothing_to_cut", reason = t!("session.nothing_to_cut_earlier_clamping")).into());
                    }
                }
                Ok(tp)
                    if !tp.has_cutting_move()
                        && job.operation_kind
                            != crate::cam::operations::OperationKind::PocketMilling =>
                {
                    nothing += 1;
                    // Earlier operations on the same feature that have a path.
                    let feature = engine.operation(job.operation_id).map(|o| o.feature_id);
                    let by: Vec<String> = engine
                        .operation_order
                        .iter()
                        .enumerate()
                        .take_while(|(_, o)| **o != job.operation_id)
                        .filter_map(|(i, o)| engine.operation(*o).map(|o| (i, o)))
                        .filter(|(_, o)| {
                            Some(o.feature_id) == feature && o.toolpath_id.is_some()
                        })
                        .map(|(i, o)| format!("{}. {}", i + 1, o.name))
                        .collect();
                    if let Some(op) = engine.operation_mut(job.operation_id) {
                        op.toolpath_id = None;
                        op.strategy_notes.push(if by.is_empty() {
                            t!("session.nothing_to_cut", reason = t!("session.nothing_to_cut_no_material"))
                        } else {
                            t!("session.nothing_to_cut", reason = t!("session.nothing_to_cut_removed_by", ops = by.join(", ")))
                        });
                    }
                }
                Ok(mut tp) => {
                    // Read before the notes move to the operation (after it
                    // every 3D roughing counted as cleared, 2026-12-15).
                    let steps_cleared = crate::cam::toolpath_gen::rough3d::steps_cleared(&tp);
                    // Notes of the generator (material left standing, …).
                    if !tp.notes.is_empty() {
                        if let Some(op) = engine.operation_mut(job.operation_id) {
                            for n in std::mem::take(&mut tp.notes) {
                                if !op.strategy_notes.contains(&n) {
                                    op.strategy_notes.push(n);
                                }
                            }
                        }
                    }
                    // M36 — binding entry / engagement rules before anything else
                    // uses this path (fail-closed without a stock model).
                    // M70: helix boring is milling (helix entry) — no axial drill
                    // exemption, the entry guard applies in full.
                    let drilling = matches!(
                        job.operation_kind,
                        crate::cam::operations::OperationKind::Drilling | crate::cam::operations::OperationKind::CenterDrilling
                    ) && !job.helix_bore;
                    let verdict = match guard_hf.as_ref() {
                        // 4-axis simultaneous (Abwickeln): the height field
                        // cannot follow the turning axis — the wrapped path's
                        // own check (layers, ramps, rapids outside the stock).
                        // Profil drehfräsen: its own check on the profile and
                        // the material the roughing left.
                        // Plasma: the torch pierces and cuts the kerf — no
                        // milling engagement (its path runs half the kerf
                        // beside every contour by construction).
                        _ if job.operation_kind == crate::cam::operations::OperationKind::PlasmaCutting => None,
                        _ if job.operation_kind == crate::cam::operations::OperationKind::ProfileTurning => match job.wrap.as_ref() {
                            Some(w) => crate::cam::toolpath_gen::profile_turning::check(
                                w,
                                &job.tool,
                                job.rough_finish == crate::cam::operations::RoughFinish::Finish,
                                crate::cam::toolpath_gen::stepdown(job),
                                crate::cam::entry_calc::effective_entry_slope(job.entry.slope, &job.tool).0,
                                &tp,
                            ),
                            None => Some(t!("wrap.no_axis").to_string()),
                        },
                        // Rundum 3D: radial axis, rapids outside (the tips
                        // are dropped on the part by construction).
                        _ if job.operation_kind == crate::cam::operations::OperationKind::RotaryMesh => match job.wrap.as_ref() {
                            Some(w) => crate::cam::rotary_mesh::check_mesh_path(&tp, w.clear_radius()),
                            None => Some(t!("wrap.no_axis").to_string()),
                        },
                        _ if tp.is_simultaneous() => match job.wrap.as_ref() {
                            Some(w) => crate::cam::wrap::check_wrapped_path(
                                &tp,
                                w.geom.floor_radius,
                                w.layer_top(crate::cam::toolpath_gen::tool_radius(job)),
                                w.rapid_radius(job.operation_kind, crate::cam::toolpath_gen::tool_radius(job)),
                                crate::cam::toolpath_gen::stepdown(job),
                                // V-Carving abgewickelt: the point is fed in along the V.
                                if job.operation_kind == crate::cam::operations::OperationKind::WrappedVCarving {
                                    f64::INFINITY
                                } else {
                                    crate::cam::entry_calc::effective_entry_slope(job.entry.slope, &job.tool).0
                                },
                            ),
                            None => Some(t!("wrap.no_axis").to_string()),
                        },
                        None => Some(
                            t!("session.engagement_no_stock").to_string(),
                        ),
                        // The feature's depth says nothing about the stock
                        // still above it (a boss in a pocket nobody cleared).
                        Some(ghf) if buried_below_reach(job, &tp, ghf, &engine.features).is_some() => {
                            buried_below_reach(job, &tp, ghf, &engine.features)
                        }
                        // M57 — axial entry only with a tool that may cut axially.
                        Some(_) if drilling && !job.tool.may_enter_axially() => Some(t!(
                            "session.plunge_not_center_cutting",
                            tool = job.tool.name
                        )),
                        // Gravieren (accepted 2026-12-06): the shared field's
                        // cells (stock / resolution, ~1.6 mm) are wider than a
                        // Ø1 cutter, which then never clears a cell — the guard
                        // runs on a fine field of the full stock around the
                        // engraving (≤ 128 cells over it; full stock: safe side).
                        Some(_) if matches!(
                            job.operation_kind,
                            crate::cam::operations::OperationKind::Engraving | crate::cam::operations::OperationKind::VCarving
                        )
                            && plan_stock.is_some()
                            && job.feature.bounds.is_some() =>
                        {
                            let stock = plan_stock.as_ref().unwrap();
                            let fb = job.feature.bounds.unwrap();
                            let m = job.tool.diameter * 0.5 + 1.0;
                            let axis = job_frame.z;
                            let mut sub = stock.aabb;
                            for k in 0..3 {
                                if axis[k].abs() > 0.5 {
                                    continue;
                                }
                                sub.min[k] = sub.min[k].max(fb.min[k] - m);
                                sub.max[k] = sub.max[k].min(fb.max[k] + m);
                            }
                            let mut local = stock.clone();
                            local.aabb = sub;
                            local.shape = crate::cam::stock::StockShape::Aabb;
                            let fine = HeightField::from_stock_in_frame(&local, 128, &job_frame);
                            let mut params = self.guard_params(job, drilling);
                            params.removal_step = (sub.size().max_element() / 128.0).max(0.02);
                            crate::cam::engagement_guard::check_toolpath_engagement(&tp, &fine, &params)
                                .map(|v| v.message_de())
                        }
                        // Relief (2026-12-14): the shared field's cells (the
                        // stock over 64, 6 mm on a 400 mm relief) are wider than
                        // the cutters — a cell a pass ran beside stayed as it was
                        // and the next ramp there counted as a plunge. Every rule
                        // on a fine field over the relief, every accepted path
                        // replayed on it.
                        Some(_) if relief_fine.is_some()
                            && matches!(
                                job.operation_kind,
                                crate::cam::operations::OperationKind::ThreeDRoughing
                                    | crate::cam::operations::OperationKind::ThreeDFinishing
                            ) =>
                        {
                            let FineGuardField { field: fine, step, .. } = relief_fine.as_ref().unwrap();
                            let mut params = self.guard_params(job, drilling);
                            params.removal_step = *step;
                            params.strip_depth = Some(crate::cam::engagement_guard::strip_depth_mm(&job.tool));
                            // The rows of a ball follow the surface down
                            // steeper than an entry may, never deeper than
                            // the finishing's limit (what stands higher they
                            // take back and forth, 2026-12-15).
                            if job.operation_kind == crate::cam::operations::OperationKind::ThreeDFinishing
                                && job.tool.kind == crate::cam::tool::ToolKind::BallMill
                            {
                                params.row_depth = Some(params.stepdown);
                            }
                            crate::cam::engagement_guard::check_toolpath_engagement(&tp, fine, &params).map(|v| v.message_de())
                        }
                        // 3D-Schlichten (accepted 2026-12-08): the shared
                        // field's cells (~1.3 mm) on a steep free-form wall
                        // stand for material up to a millimetre higher than
                        // the steps the roughing left — the stepdown is
                        // measured on a fine field around the feature, every
                        // accepted path replayed on it. Paths from another
                        // tool axis cannot be replayed: the shared field then.
                        Some(ghf) if job.operation_kind == crate::cam::operations::OperationKind::ThreeDFinishing
                            && plan_stock.is_some()
                            && job.feature.bounds.is_some()
                            && guard_priors.iter().all(|(_, _, _, a)| a.dot(job_frame.z) > 1.0 - 1e-9) =>
                        {
                            let stock = plan_stock.as_ref().unwrap();
                            let FineGuardField { field: fine, step, covers: sub } =
                                fine_guard_field(job.feature.bounds, job.tool.diameter, stock, &job_frame, &guard_priors)
                                    .expect("bounds and axis checked above");
                            let mut params = self.guard_params(job, drilling);
                            params.removal_step = step;
                            // The field shows the narrow rest at the rim of
                            // the cutter too: judged as on a relief.
                            params.strip_depth = Some(crate::cam::engagement_guard::strip_depth_mm(&job.tool));
                            // Entries on the shared field (as every path);
                            // the stepdown on the fine one, beyond it on
                            // the shared one.
                            use crate::cam::engagement_guard::{GuardRules, check_toolpath_engagement_rules};
                            let shared = self.guard_params(job, drilling);
                            check_toolpath_engagement_rules(&tp, ghf, &shared, GuardRules::ENTRY)
                                .or_else(|| check_toolpath_engagement_rules(&tp, &fine, &params, GuardRules::STEPDOWN))
                                .or_else(|| {
                                    check_toolpath_engagement_rules(&tp, ghf, &shared, GuardRules::STEPDOWN).filter(|v| {
                                        let l = job_frame.local(v.at_world);
                                        let (lo, hi) = (job_frame.local(sub.min), job_frame.local(sub.max));
                                        let inside = |k: usize| l[k] >= lo[k].min(hi[k]) && l[k] <= lo[k].max(hi[k]);
                                        !(inside(0) && inside(1))
                                    })
                                })
                                .map(|v| v.message_de())
                        }
                        Some(ghf) => {
                            let params = self.guard_params(job, drilling);
                            crate::cam::engagement_guard::check_toolpath_engagement(
                                &tp, ghf, &params,
                            )
                            .map(|v| v.message_de())
                            .map(|v| {
                                // A chamfer needs the opening or the outside
                                // beside its edge cleared.
                                if job.operation_kind == crate::cam::operations::OperationKind::Chamfering {
                                    t!("session.clear_beside_chamfer", v = v)
                                } else {
                                    v
                                }
                            })
                        }
                    };
                    // M47 — a path that cuts into the finished part is refused.
                    // Profil drehfräsen, plasma and Rundum 3D bring their own.
                    let own_zone = gouge_checker.as_deref().and_then(|c| part_check_for_job(job, c));
                    let verdict = verdict.or_else(|| {
                        own_zone.as_ref().or(gouge_checker.as_deref()).filter(|_| !has_own_part_check(job.operation_kind)).and_then(|c| {
                            c.check(
                                &tp,
                                job.tool.diameter * 0.5,
                                crate::cam::toolpath_gen::cut_approach_for_job(job),
                                RemovalProfile::from_tool(&job.tool),
                                job.tool.flute_length,
                            )
                            .map(|h| match touching.cut_in_neighbour(job.feature.body_id, h.at) {
                                Some((other, own)) if h.kind == crate::cam::part_gouge::GougeKind::Cut => {
                                    cuts_in_neighbour += 1;
                                    t!("session.cut_in_touching_body", other = other, own = own, gouge = h.message_de())
                                }
                                _ => h.message_de(),
                            })
                        })
                    });
                    // Around a boss: the usual cause is material nobody cleared.
                    let verdict = verdict.map(|v| {
                        if job.operation_kind
                            == crate::cam::operations::OperationKind::ContourMilling
                            && job.feature.kind == crate::cam::feature::FeatureKind::Boss
                        {
                            t!("session.clear_around_boss", v = v)
                        } else {
                            v
                        }
                    });
                    if let Some(reason) = verdict {
                        err += 1;
                        last_err = reason.clone();
                        engagement_guard_finding(engine, job, &reason);
                        self.pocket_export_ok.remove(&id);
                        self.pocket_diagnoses.remove(&job.operation_id);
                        rest_hf = rest_snapshot;
                        current_rest_frame = rest_frame_snapshot;
                        if let Some(op) = engine.operation_mut(job.operation_id) {
                            op.toolpath_id = None;
                            op.strategy_notes.push(t!("session.path_rejected", reason = reason));
                            use crate::cam::feasibility::FeasibilityStatus;
                            if matches!(
                                op.feasibility,
                                FeasibilityStatus::Feasible | FeasibilityStatus::Unknown
                            ) {
                                op.feasibility = FeasibilityStatus::Limited;
                            }
                        }
                        continue;
                    }
                    let guard_tp = tp.clone();
                    let seq = engine
                        .operation_order
                        .iter()
                        .position(|oid| *oid == job.operation_id)
                        .map(|i| i + 1)
                        .unwrap_or(ok + 1);
                    let op_name = engine
                        .operation(job.operation_id)
                        .map(|o| o.name.as_str())
                        .unwrap_or(t!("session.path_default_name"));
                    tp.name = format!("{seq}. {op_name}");
                    // Thread: only inside the core hole (the crests stay material).
                    let radius = crate::cam::thread::removal_radius(job).unwrap_or(job.tool.diameter * 0.5);
                    let step = self
                        .stock
                        .as_ref()
                        .map(|s| (s.size().x / self.plan_field_resolution() as f64).max(0.2))
                        .unwrap_or(1.0);
                    // A turning tool axis (4-axis simultaneous) is no cut of
                    // the field's one axis: its material stays, as for the
                    // guard's prior cuts (else the next layers start below
                    // material the guard still counts).
                    if use_rest && !pocket_rest_already_applied && !tp.is_simultaneous() {
                        if let Some(hf) = rest_hf.as_mut() {
                            let profile =
                                crate::cam::heightfield::RemovalProfile::from_tool(&job.tool);
                            // Append only — no virgin-stock reset between ops.
                            // BallMill axis = cut approach (feature normal / CutFrame +Z).
                            let cut_z = crate::cam::toolpath_gen::cut_approach_for_job(job);
                            hf.apply_toolpath_append_with_profile_ex(
                                &tp,
                                1.0,
                                radius,
                                step,
                                profile,
                                Some(cut_z),
                            );
                        }
                    }
                    // Phase 14.1 — central quality for GUI (display only; no release/export).
                    // Must run before add_toolpath moves `tp`.
                    // Not for the faces of a free-form feature (accepted
                    // 2026-12-08): quality and refinement judge the whole
                    // part — every other face would count as unfinished.
                    if matches!(
                        job.operation_kind,
                        crate::cam::operations::OperationKind::ThreeDFinishing
                    ) && job.threed_finish.as_ref().is_none_or(|p| p.region_faces.is_empty())
                    {
                        if let Some(brep) = job.brep_path.as_ref() {
                            let params = job.threed_finish.clone().unwrap_or_else(|| {
                                let mut p =
                                    crate::cam::threed_finishing::ThreeDFinishingParams::default();
                                p.z_step_mm = job.stepdown.max(0.05);
                                p.stepover_mm = Some(job.stepover.max(0.05));
                                p.retract_clearance_mm = job.clearance.max(1.0);
                                p
                            });
                            let profile = RemovalProfile::from_tool(&job.tool);
                            // Phase 14.4 — domain summary for GUI (central analysis).
                            {
                                let analysis = crate::cam::threed_finishing::surface_domain::analyze_brep_surfaces(
                                    brep,
                                    params.classify_uv_frac,
                                    params.chord_tol_mm.max(0.1),
                                );
                                let part =
                                    crate::cam::threed_finishing::surface_domain::partition_regions(
                                        &analysis,
                                        &job_frame,
                                        &job.tool,
                                        profile,
                                        params.thresholds,
                                        &[],
                                    );
                                self.last_surface_domain_faces = Some(analysis.n_faces);
                                self.last_surface_domain_regions = Some(part.regions.len());
                                self.last_surface_domain_reachable = Some(part.n_reachable);
                            }
                            let q = crate::cam::threed_finishing::assess_finishing_quality(
                                crate::cam::threed_finishing::FinishingQualityInput {
                                    brep,
                                    toolpath: &tp,
                                    frame: &job_frame,
                                    params: &params,
                                    profile,
                                    tool_radius: radius,
                                    flute_length: job.tool.flute_length.max(0.0),
                                    stock: self.stock.as_ref(),
                                    keepouts: &[],
                                },
                            );
                            self.last_finishing_quality = Some(q);
                            if params.enable_quality_refine {
                                let mut limits =
                                    crate::cam::threed_finishing::RefinementLimits::default();
                                limits.enabled = true;
                                let rr = crate::cam::threed_finishing::refine_finishing(
                                    crate::cam::threed_finishing::RefineInput {
                                        brep,
                                        toolpath: &tp,
                                        frame: &job_frame,
                                        params: &params,
                                        limits: &limits,
                                        profile,
                                        tool_radius: radius,
                                        flute_length: job.tool.flute_length.max(0.0),
                                        feed: job.feed_rate,
                                        spindle_rpm: job.spindle_rpm,
                                        stock: self.stock.as_ref(),
                                        keepouts: &[],
                                    },
                                );
                                if matches!(
                                    rr.outcome,
                                    crate::cam::threed_finishing::RefineOutcome::TargetReached
                                        | crate::cam::threed_finishing::RefineOutcome::ImprovedButIncomplete
                                ) {
                                    tp = rr.refined_toolpath.clone();
                                    self.last_finishing_quality = Some(rr.final_quality.clone());
                                }
                                self.last_finishing_refinement = Some(rr);
                            }
                        }
                    }
                    if let Err(e) = self.add_toolpath(tp, scene) {
                        err += 1;
                        last_err = e.to_string();
                        if let Some(mut d) = pending_pocket_diag.take() {
                            d.apply_material_balance(None);
                            d.exportable = false;
                            if let Some(op) = engine.operation_mut(job.operation_id) {
                                op.strategy_notes.extend(d.lines_de());
                            }
                            self.pocket_diagnoses.insert(job.operation_id, d);
                        }
                        continue;
                    }
                    self.toolpath_frames.insert(id, job_frame);
                    self.toolpath_tool_radius.insert(id, radius);
                    // Actual flute length only — no radius heuristic inventing length.
                    self.toolpath_flute_length
                        .insert(id, job.tool.flute_length.max(0.0));
                    let profile = RemovalProfile::from_tool(&job.tool);
                    self.toolpath_removal_profile.insert(id, profile);
                    // W1.2 — advance the productive material state and decide
                    // the pocket release on it.
                    let mut balance = None;
                    if let Some(vol) = plan_rest3d.as_mut() {
                        {
                            let footprint = pending_pocket_diag.as_ref().and_then(|d| {
                                d.material_region
                                    .clone()
                                    .map(|r| (r, d.material_reach_radius_mm))
                            });
                            // 3+1: the region is in the job frame (pocket
                            // axis = its +Z, accepted 2026-12-06).
                            let turned = job_frame.z.z < 1.0 - 1e-6
                                && job
                                    .setup_id
                                    .and_then(|sid| engine.setup(sid))
                                    .and_then(|st| st.rotary_position)
                                    .is_some_and(|p| p.angle_deg.abs() >= 1e-9);
                            let sample = |vol: &crate::cam::rest_volume3d::RestVolume3D,
                                          r: &crate::cam::pocket_strategy::PocketRegion,
                                          reach: f64| {
                                if turned {
                                    crate::cam::pocket_strategy::material_balance::pocket_volume_above_floor_rest3d_in_frame(
                                        vol,
                                        r,
                                        Some(reach),
                                        &job_frame,
                                    )
                                } else {
                                    crate::cam::pocket_strategy::pocket_volume_above_floor_rest3d(vol, r, Some(reach))
                                }
                            };
                            // A stock an earlier setup left (2026-12-23): on
                            // the plan's coarse grid its walls hold cells the
                            // cutter never meets, and a rest of a few mm³
                            // drowns in them. The balance is then drawn on a
                            // fine grid around the pocket: the stock's own
                            // columns, less what this plan took before.
                            let mut fine = if turned { None } else { footprint.as_ref().and_then(|(r, _)| self.fine_pocket_volume(vol, r)) };
                            let before = match fine.as_ref() {
                                Some(f) => footprint.as_ref().and_then(|(r, reach)| sample(f, r, *reach)),
                                None => footprint.as_ref().and_then(|(r, reach)| sample(vol, r, *reach)),
                            };
                            // A turning tool axis (4-axis simultaneous): its
                            // material stays, as for the guard's prior cuts —
                            // the faces after it start at the material the
                            // guard counts.
                            if let Some(path) = self.toolpaths.get(&id).filter(|p| !p.is_simultaneous()) {
                                vol.apply_toolpath_append(
                                    path,
                                    1.0,
                                    radius,
                                    job_frame.z,
                                    profile,
                                    job.tool.flute_length.max(0.0),
                                );
                                if let Some(f) = fine.as_mut() {
                                    f.apply_toolpath_append(path, 1.0, radius, job_frame.z, profile, job.tool.flute_length.max(0.0));
                                }
                            }
                            let after = match fine.as_ref() {
                                Some(f) => footprint.as_ref().and_then(|(r, reach)| sample(f, r, *reach)),
                                None => footprint.as_ref().and_then(|(r, reach)| sample(vol, r, *reach)),
                            };
                            if let (Some(b), Some(a)) = (before, after) {
                                let cs = fine.as_ref().unwrap_or(vol).cell_size();
                                balance = Some(
                                    crate::cam::pocket_strategy::PocketMaterialBalance::from_samples(
                                        b,
                                        a,
                                        crate::cam::pocket_strategy::PocketBudget::default()
                                            .coverage_tolerance,
                                        [cs.x, cs.y, cs.z],
                                    ),
                                );
                            }
                        }
                    }
                    // No region to balance: the user accepted what the cutter
                    // leaves and takes; motions are checked at the export.
                    if job.tool_anyway.is_some() && job.operation_kind == crate::cam::operations::OperationKind::PocketMilling {
                        self.pocket_diagnoses.remove(&job.operation_id);
                        self.pocket_export_ok.insert(id, true);
                    }
                    if let Some(mut d) = pending_pocket_diag.take() {
                        d.apply_material_balance(balance);
                        eprintln!(
                            "POCKET_RELEASE op={} toolpath={} engine={:?} release={:?} exportable={} balance={}",
                            job.operation_id.0,
                            id.0,
                            d.engine_verdict,
                            d.verdict,
                            d.exportable,
                            d.material_balance
                                .map(|b| format!(
                                    "{:.3}/{:.1}mm3->{:.1}mm3",
                                    b.coverage.coverage_ratio,
                                    b.before.volume_mm3,
                                    b.after.volume_mm3
                                ))
                                .unwrap_or_else(|| "none".into())
                        );
                        self.pocket_export_ok.insert(id, d.exportable);
                        if let Some(op) = engine.operation_mut(job.operation_id) {
                            op.strategy_notes.extend(d.lines_de());
                        }
                        self.pocket_diagnoses.insert(job.operation_id, d);
                    }
                    if matches!(profile, RemovalProfile::Unsupported) {
                        if let Some(op) = engine.operation_mut(job.operation_id) {
                            let note = t!("session.cut_geometry_unsupported");
                            if !op
                                .strategy_notes
                                .iter()
                                .any(|n| n.contains("BullMill") || n.contains("Unsupported"))
                            {
                                op.strategy_notes.push(note.into());
                            }
                            use crate::cam::feasibility::FeasibilityStatus;
                            if matches!(
                                op.feasibility,
                                FeasibilityStatus::Feasible | FeasibilityStatus::Unknown
                            ) {
                                op.feasibility = FeasibilityStatus::Limited;
                            }
                        }
                    }
                    if matches!(job.tool.kind, crate::cam::tool::ToolKind::BallMill) {
                        let r = radius;
                        if job.tool.flute_length + 1e-9 < r {
                            if let Some(op) = engine.operation_mut(job.operation_id) {
                                op.strategy_notes.push(t!(
                                    "session.ball_flute_too_short",
                                    flute = format!("{:.3}", job.tool.flute_length),
                                    r = format!("{r:.3}")
                                ));
                                use crate::cam::feasibility::FeasibilityStatus;
                                op.feasibility = FeasibilityStatus::Infeasible;
                            }
                        }
                    }
                    self.toolpath_playback_order.push(id);
                    // Radial engagement along the path (flat end mills, milling only):
                    // a warning for the cutting data, never a refusal.
                    let axis = crate::cam::toolpath_gen::cut_approach_for_job(job);
                    // A turning tool axis (4-axis simultaneous) is no case
                    // for this one-axis measure (it read the mantle's far
                    // side as depth): `check_wrapped_path` guards it.
                    if !drilling
                        && !guard_tp.is_simultaneous()
                        && job.operation_kind != crate::cam::operations::OperationKind::ThreeDFinishing
                        && job.operation_kind != crate::cam::operations::OperationKind::PlasmaCutting
                        && RemovalProfile::from_tool(&job.tool) == RemovalProfile::FlatEnd
                    {
                        if let Some(stock) = plan_stock.as_ref() {
                            // Cutting values laid out for a full slot (Nut,
                            // Tasche, Kontur, Stock-Räumen: ae = Dc in
                            // `formula_ae`): every engagement up to the slot is
                            // within them — no warning (2026-12-05; the
                            // „Vollnut … gelten dort nicht“ note was a false
                            // alarm there).
                            let full_slot_design = engine.operation(job.operation_id).is_some_and(|o| {
                                crate::cam::cutting_data::formula_ae(o, job.tool.diameter)
                                    .is_some_and(|(ae, _)| ae >= job.tool.diameter - 1e-9)
                            });
                            let stepover = if full_slot_design {
                                job.tool.diameter
                            } else {
                                engine
                                    .operation(job.operation_id)
                                    .map(|o| o.stepover)
                                    .unwrap_or(job.tool.diameter)
                            };
                            if let Some(r) = crate::cam::engagement_angle::measure(
                                &guard_tp,
                                &job_frame,
                                stock,
                                &engagement_priors,
                                guard_hf.as_ref(),
                                job.tool.diameter * 0.5,
                                stepover.min(job.tool.diameter),
                            ) {
                                if r.overloaded() && !full_slot_design {
                                    engagement_warned += 1;
                                    let fz = engine.operation(job.operation_id).and_then(|o| {
                                        crate::cam::cutting_data::cut_data(o, &job.tool).map(|d| d.fz)
                                    });
                                    if let Some(op) = engine.operation_mut(job.operation_id) {
                                        for w in r.warnings_de(fz) {
                                            op.strategy_notes.push(format!(
                                                "{}{}",
                                                crate::i18n::tr(crate::cam::engagement_angle::NOTE_PREFIX_KEY),
                                                w.trim_start_matches(t!("engagement.lead_word"))
                                            ));
                                        }
                                    }
                                }
                                self.engagement_reports.insert(job.operation_id, r);
                            }
                        }
                    }
                    if job.operation_kind == crate::cam::operations::OperationKind::Drilling && job.helix_bore && job.start_depth.is_some() {
                        floored.insert(job.feature.feature_id);
                    }
                    if job.operation_kind == crate::cam::operations::OperationKind::ThreeDRoughing {
                        rough3d_left_done.push(crate::cam::toolpath_gen::rough3d::left_on_part_mm(job, steps_cleared));
                    }
                    let removal_r = crate::cam::thread::removal_radius(job).unwrap_or(job.tool.diameter * 0.5);
                    // A turning tool axis (4-axis simultaneous) is no prior
                    // cut of one axis: its material stays for these (safe side).
                    if !guard_tp.is_simultaneous() {
                    engagement_priors.push(crate::cam::engagement_angle::PriorCut {
                        path: guard_tp.clone(),
                        radius: removal_r,
                        axis,
                    });
                    guard_priors.push((
                        guard_tp.clone(),
                        removal_r,
                        RemovalProfile::from_tool(&job.tool),
                        crate::cam::toolpath_gen::cut_approach_for_job(job),
                    ));
                    }
                    // M36 — accepted: its removal becomes material state for the guard.
                    if let Some(ghf) = guard_hf.as_mut() {
                        ghf.apply_toolpath_append_with_profile_ex(
                            &guard_tp,
                            1.0,
                            removal_r,
                            self.stock
                                .as_ref()
                                .map(|s| (s.size().x / self.plan_field_resolution() as f64).max(0.2))
                                .unwrap_or(1.0),
                            RemovalProfile::from_tool(&job.tool),
                            Some(crate::cam::toolpath_gen::cut_approach_for_job(job)),
                        );
                    }
                    if let Some(op) = engine.operation_mut(job.operation_id) {
                        op.toolpath_id = Some(id);
                    }
                    if first_id.is_none() {
                        first_id = Some(id);
                    }
                    ok += 1;
                }
                Err(e) => {
                    err += 1;
                    last_err = e.to_string();
                    // Keep-out / generation failure → op has no path; surface cause in GUI.
                    if let Some(op) = engine.operation_mut(job.operation_id) {
                        op.toolpath_id = None;
                        // Not machinable from the spindle (tilted face without a
                        // positioned setup): that is the cause, not the empty
                        // path it leads to (2026-12-05).
                        let kin = op
                            .strategy_notes
                            .iter()
                            .find(|n| crate::i18n::starts_with_key(n, "strategy.machine.kinematics") && (crate::i18n::contains_key(n, "kinematics.reach.kinematics_missing") || crate::i18n::contains_key(n, "kinematics.reach.no_rotary")))
                            .cloned();
                        let why = match kin {
                            Some(k) => format!("{} ({last_err})", k.split_once(": ").map_or(k.as_str(), |(_, r)| r).trim()),
                            None => last_err.clone(),
                        };
                        op.strategy_notes
                            .push(t!("session.path_rejected", reason = why));
                        use crate::cam::feasibility::FeasibilityStatus;
                        if matches!(
                            op.feasibility,
                            FeasibilityStatus::Feasible | FeasibilityStatus::Unknown
                        ) {
                            op.feasibility = FeasibilityStatus::Limited;
                        }
                    }
                }
            }
        }
        self.last_toolpath_gen_failed = err;
        // Keep session HF in sync with the cumulative generation state (for display).
        self.heightfield_frame = current_rest_frame;
        if let Some(hf) = rest_hf {
            self.heightfield = Some(hf);
            self.heightfield_progress_cached = -1.0;
            self.rebuild_occupancy();
            self.sync_octree_after_occupancy_change();
        }
        // Activate first path in plan order; align HF frame to that path (Phase 9.2).
        if let Some(id) = first_id {
            self.active_toolpath = Some(id);
            self.playback.reset();
            if let Some(f) = self.toolpath_frames.get(&id).copied() {
                self.heightfield_frame = Some(f);
            }
            // Defer single-path rebuild until first seek/sync so the cumulative
            // rest mesh from generation remains until Home/End/scrub.
        }
        // The blocked regions of the jobs before: [`Self::sync_safety_overlay`]
        // takes the new ones.
        self.safety_overlay.clear();
        if ok == 0 && err > 0 {
            return Err(ToolpathGenError::EmptyPath);
        }
        let mut msg = t!("session.paths_generated", ok = ok, n = jobs.len());
        if nothing > 0 {
            msg.push_str(&t!("session.paths_nothing_to_cut", n = nothing));
        }
        if engagement_warned > 0 {
            msg.push_str(&t!("session.paths_engagement_warned", n = engagement_warned));
        }
        if err > 0 {
            msg.push_str(&t!("session.paths_errors", n = err, e = last_err));
        }
        if cuts_in_neighbour > 0 {
            let pairs: Vec<String> = touching.pairs().into_iter().map(|(a, b)| t!("session.touching_pair", a = a, b = b)).collect();
            msg.push_str(&t!("session.paths_touching_bodies", pairs = pairs.join(", ")));
        }
        Ok(msg)
    }

    /// Toolpaths listed like Bearbeitungsreihenfolge (`N. Op-Name`), then orphans.
    pub fn toolpaths_for_playback(&self, engine: &CamEngine) -> Vec<(ToolpathId, String)> {
        let mut out = Vec::new();
        let mut seen = std::collections::HashSet::new();
        let order: Vec<_> = if engine.operation_order.is_empty() {
            engine.operations.iter().map(|o| o.id).collect()
        } else {
            engine.operation_order.clone()
        };
        for (i, oid) in order.iter().enumerate() {
            let Some(op) = engine.operation(*oid) else {
                continue;
            };
            let Some(tid) = op.toolpath_id else {
                continue;
            };
            if !self.toolpaths.contains_key(&tid) {
                continue;
            }
            let label = format!("{}. {}", i + 1, op.name);
            out.push((tid, label));
            seen.insert(tid);
        }
        for (id, tp) in &self.toolpaths {
            if seen.contains(id) {
                continue;
            }
            out.push((*id, tp.name.clone()));
        }
        out
    }

    /// Select the toolpath linked to an operation (if any).
    pub fn activate_operation_toolpath(&mut self, engine: &CamEngine, op_id: OperationId) -> bool {
        // Phase 14.25 — drop stale collision diagnostics on operation switch.
        self.clear_collision_diagnostic();
        let Some(tid) = engine.operation(op_id).and_then(|o| o.toolpath_id) else {
            self.safety_overlay.clear();
            return false;
        };
        if !self.toolpaths.contains_key(&tid) {
            self.safety_overlay.clear();
            return false;
        }
        self.active_toolpath = Some(tid);
        self.playback.reset();
        if let Some(f) = self.toolpath_frames.get(&tid).copied() {
            self.heightfield_frame = Some(f);
        }
        self.heightfield_progress_cached = -1.0;
        self.refresh_safety_overlay(engine, op_id);
        true
    }

    /// Korrektur 2 — hide non-active toolpath scene nodes (overlay also filters).
    pub fn set_only_active_toolpath_visible(&mut self, scene: &mut Scene) {
        let active = self.active_toolpath;
        for (&tid, &oid) in &self.toolpath_objects {
            let show = active == Some(tid);
            let _ = scene.set_visible(oid, show);
        }
    }

    /// Clear collision diagnostic + path-scan binding (visibility toggles untouched).
    pub fn clear_collision_diagnostic(&mut self) {
        self.collision_diagnostic.clear();
        self.collision_diag_focus = 0;
        self.last_path_scan = None;
        self.last_path_scan_path = None;
        self.path_scan_focus = 0;
    }

    /// Publish diagnostic only when identity matches the active toolpath.
    pub fn publish_collision_diagnostic(&mut self, diag: CamCollisionDiagnostic) {
        if let Some(tid) = diag.toolpath_id {
            let n = self
                .toolpaths
                .get(&tid)
                .map(|tp| tp.points.len())
                .unwrap_or(0);
            if diag.is_stale_for(tid, n) {
                self.clear_collision_diagnostic();
                return;
            }
        } else if !matches!(
            diag.check_status,
            crate::cam::collision_diagnostic::CollisionCheckStatus::NotChecked
        ) {
            // Findings without a toolpath binding are not kept as path diagnostics.
            self.clear_collision_diagnostic();
            return;
        }
        self.collision_diag_focus = 0;
        self.collision_diagnostic = diag;
    }

    /// Rebuild [`Self::safety_overlay`] from authoritative job data for `op_id`.
    /// Does not mutate Occupancy, toolpaths, or classification.
    pub fn refresh_safety_overlay(&mut self, engine: &CamEngine, op_id: OperationId) {
        let tools: Vec<CuttingToolSpec> = self.tools.values().cloned().collect();
        let jobs = engine.toolpath_jobs(&tools, self.stock.as_ref());
        if let Some(job) = jobs.into_iter().find(|j| j.operation_id == op_id) {
            self.safety_overlay = CamSafetyOverlay::from_job(&job, &engine.features);
        } else {
            self.safety_overlay.clear();
        }
    }

    /// The blocked regions belong to the path shown, however it became the
    /// active one (computed, loaded, a setup switched to): taken once it is
    /// not theirs. They appeared only when an operation was selected, so the
    /// first run of a simulation had none and its repetition did (2026-12-24).
    pub fn sync_safety_overlay(&mut self, engine: &CamEngine) {
        let Some(op) = self.active_toolpath.and_then(|t| engine.operations.iter().find(|o| o.toolpath_id == Some(t))).map(|o| o.id) else {
            return;
        };
        // Another operation selected (without a path): nothing of this one.
        if self.safety_overlay.operation_id == Some(op) || engine.selected_operation.is_some_and(|s| s != op) {
            return;
        }
        self.refresh_safety_overlay(engine, op);
        // Without a job there is nothing to show: not asked for every frame.
        self.safety_overlay.operation_id = Some(op);
    }

    /// Shift the session WCS origin in XY (call together with feature/setup updates).
    pub fn translate_wcs_origin_xy(&mut self, dx: f64, dy: f64) {
        if dx.abs() < 1e-15 && dy.abs() < 1e-15 {
            return;
        }
        self.wcs_origin += glam::dvec3(dx, dy, 0.0);
    }

    /// Shift Rohteil + derived CAM geometry in XY with the workpiece (table stays fixed).
    pub fn translate_stock_xy(&mut self, scene: &mut Scene, dx: f64, dy: f64) {
        self.translate_stock(scene, glam::dvec3(dx, dy, 0.0));
    }

    /// Held on the rotary axis: the axis carries the part, not the table.
    pub fn held_on_axis(&self, engine: &CamEngine) -> bool {
        self.rotary_mount.is_some()
            || (matches!(engine.machine_kinematics.rotary, crate::cam::machine_kinematics::RotaryConfig::Configured(_))
                && !engine.machine_kinematics.part_off_axis)
    }

    /// The table stands fixed; the stock lies on it — on
    /// the sacrificial plate when there is one. A stock that does not: the
    /// whole workpiece (part, features, work offsets, stock) moves by the
    /// difference in Z, its paths are dropped and outdated (they were made for
    /// the old place). Not on the rotary axis (the chuck holds it). Returns the move.
    pub fn seat_on_table(&mut self, engine: &mut CamEngine, scene: &mut Scene) -> Option<f64> {
        if self.held_on_axis(engine) {
            return None;
        }
        let dz = self.stock_floor_z() - self.stock.as_ref()?.aabb.min.z;
        if dz.abs() < 1e-9 {
            return None;
        }
        self.translate_workpiece_z(engine, scene, dz);
        if !self.toolpaths.is_empty() {
            self.clear_toolpaths(scene);
            for op in &mut engine.operations {
                // With the notes that were about the path.
                let (path, note) = drop_path_results(op);
                if path.is_some() || note {
                    self.outdated_ops.insert(op.id);
                }
            }
        }
        Some(dz)
    }

    /// Move the whole workpiece in Z: the model's objects, the features of
    /// its bodies, work offsets and stock (`engine.workpiece_z` counts it).
    pub fn translate_workpiece_z(&mut self, engine: &mut CamEngine, scene: &mut Scene, dz: f64) {
        let delta = DVec3::Z * dz;
        // Every feature belongs to the workpiece: all move.
        let mut bodies: Vec<_> = engine.features.iter().map(|f| f.body_id).collect();
        bodies.dedup();
        for root in scene.model_root_ids() {
            if let Some(t) = scene.get(root).map(|o| o.transform) {
                let _ = scene.set_transform(root, Transform3::from_trs(t.translation() + delta, t.rotation(), t.scale()));
            }
        }
        engine.translate_features(&bodies, delta);
        engine.translate_wcs(delta);
        engine.workpiece_z += dz;
        self.wcs_origin += delta;
        self.translate_stock(scene, delta);
    }

    /// Shift Rohteil + derived CAM geometry with the workpiece (table stays fixed).
    pub fn translate_stock(&mut self, scene: &mut Scene, delta: DVec3) {
        if delta.length_squared() < 1e-30 {
            return;
        }
        let Some(stock) = self.stock.as_mut() else {
            return;
        };
        // Box and shape together: a bar's centre left behind made the chuck
        // jaws close onto its old place.
        stock.translate(delta);

        if let Some(oid) = self.stock_object {
            if let Some(obj) = scene.get_mut(oid) {
                if let Some(bb) = obj.bounding_box.as_mut() {
                    bb.min += delta;
                    bb.max += delta;
                }
            }
        }

        for &oid in &self.fixture_objects {
            let Some(obj) = scene.get(oid) else {
                continue;
            };
            let t = obj.transform;
            let p = t.translation();
            let _ = scene.set_transform(
                oid,
                Transform3::from_trs(p + delta, t.rotation(), t.scale()),
            );
            // Its cached world box goes along.
            if let Some(bb) = scene.get_mut(oid).and_then(|o| o.bounding_box.as_mut()) {
                bb.min += delta;
                bb.max += delta;
            }
        }

        // The envelope is the machine's; the table stays.
        self.sync_work_envelope();

        if let Some(hf) = self.heightfield.as_mut() {
            hf.translate(delta);
        }
        // The safe plane stands above the stock: it moves with it.
        self.clearance_z += delta.z;
        self.sync_plate(scene);
        self.rebuild_occupancy();
        // Bounds translated → content fingerprint (quantized bounds) changes → miss.
        self.sync_octree_after_occupancy_change();

        if let Some(oid) = self.remaining_object {
            if let Some(obj) = scene.get(oid) {
                let t = obj.transform;
                let p = t.translation();
                let _ = scene.set_transform(
                    oid,
                    Transform3::from_trs(p + delta, t.rotation(), t.scale()),
                );
            }
        }
    }

    /// Snap Rohteil (+ envelope / fixtures / heightfield) to the workpiece world AABB.
    /// Corrects any drift after a table move; preserves the stock margin.
    pub fn realign_stock_to_workpiece(&mut self, scene: &mut Scene, root: CadObjectId) {
        if self.stock.is_none() {
            return;
        }
        let subtree = scene.subtree_ids(root);
        let parts = scene.part_object_ids();
        let cad_ids: Vec<CadObjectId> = subtree
            .into_iter()
            .filter(|&oid| {
                scene.get(oid).is_some_and(|o| {
                    o.cad_body_id.is_some()
                        || matches!(
                            o.kind,
                            ObjectKind::Workpiece
                                | ObjectKind::Part
                                | ObjectKind::Solid
                                | ObjectKind::FinishedPart
                                | ObjectKind::Assembly
                        )
                }) && parts.contains(&oid)
            })
            .collect();
        let Some(bb) = Self::union_cad_aabb(scene, &cad_ids) else {
            return;
        };
        let margin = self.stock.as_ref().map(|s| s.margin).unwrap_or(0.0);
        let m = glam::DVec3::splat(margin.max(0.0));
        let mut new_aabb = Aabb {
            min: bb.min - m,
            max: bb.max + m,
        };
        if self.stock.as_ref().is_some_and(|s| s.bottom_flush) {
            new_aabb.min.z = bb.min.z;
        }
        if let Some(stock) = self.stock.as_mut() {
            stock.aabb = new_aabb;
        }
        if let Some(oid) = self.stock_object {
            if let Some(obj) = scene.get_mut(oid) {
                obj.bounding_box = Some(new_aabb);
                obj.transform = Transform3::identity();
            }
        }
        self.sync_work_envelope();
        let _ = self.add_machine_table(scene);
        if !self.fixture_objects.is_empty() {
            let _ = self.add_fixtures(scene);
        }
        self.rebuild_heightfield(true);
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
    }

    /// After the workpiece was moved on the table: realign stock, refresh WCS, regen toolpaths.
    ///
    /// Generated like „Bahnen“ — with the CAD document, so every check that
    /// needs the B-Rep runs (without it a refused path could come back).
    pub fn regenerate_after_workpiece_move(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
        moved_root: Option<CadObjectId>,
    ) -> Result<Option<String>, ToolpathGenError> {
        if let Some(root) = moved_root {
            self.realign_stock_to_workpiece(scene, root);
        }

        // Active setup → keep session WCS origin aligned with that frame.
        if let Some(id) = engine.selected_setup {
            if let Some((slot, frame)) = engine.setup(id).map(|s| (s.wcs_slot, s.frame)) {
                self.wcs_origin = frame.origin;
                engine.wcs.active = slot;
                *engine.wcs.frame_mut(slot) = frame;
            }
        }

        if self.toolpaths.is_empty() {
            return Ok(Some(t!(
                "session.wcs_after_move",
                x = format!("{:.2}", self.wcs_origin.x),
                y = format!("{:.2}", self.wcs_origin.y),
                z = format!("{:.2}", self.wcs_origin.z)
            )));
        }

        let replace = self.is_toolpath_placed_on_wcs() || self.auto_place_on_wcs;
        self.clear_toolpaths(scene);
        for op in &mut engine.operations {
            op.toolpath_id = None;
        }
        let msg = self.generate_planned_toolpaths_ex(engine, scene, doc)?;
        if replace {
            let _ = self.place_active_toolpath_on_wcs(scene);
        }
        self.rebuild_heightfield(true);
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        Ok(Some(t!(
            "session.wcs_paths_regenerated",
            x = format!("{:.2}", self.wcs_origin.x),
            y = format!("{:.2}", self.wcs_origin.y),
            z = format!("{:.2}", self.wcs_origin.z),
            msg = msg
        )))
    }

    /// Profil drehfräsen: the material the profile operations before `op`
    /// on its feature left (those with a current path); `None`: none.
    pub fn turned_stock_before(
        &self,
        engine: &CamEngine,
        op: crate::scene::object_id::OperationId,
        w: &crate::cam::wrap::WrapJob,
    ) -> Option<crate::cam::turning::TurnedStock> {
        use crate::cam::operations::OperationKind as K;
        let me = engine.operation(op)?;
        let end = engine.operation_order.iter().position(|id| *id == op)?;
        let earlier: Vec<(&Toolpath, crate::cam::turning::Cutter)> = engine.operation_order[..end]
            .iter()
            .filter_map(|id| engine.operation(*id))
            .filter(|o| o.enabled && o.kind == K::ProfileTurning && o.feature_id == me.feature_id && !self.outdated_ops.contains(&o.id))
            .filter_map(|o| {
                let tp = self.toolpaths.get(&o.toolpath_id?)?;
                Some((tp, crate::cam::turning::Cutter::of(self.tools.get(&o.tool_id?)?)?))
            })
            .collect();
        if earlier.is_empty() {
            return None;
        }
        crate::cam::turning::stock_after(w, &earlier).ok()
    }

    pub fn add_toolpath(
        &mut self,
        toolpath: Toolpath,
        scene: &mut Scene,
    ) -> Result<ToolpathId, SceneError> {
        let id = toolpath.id;
        let scene_id = Self::alloc_scene_id(scene);
        let bb = toolpath.aabb();
        let name = toolpath.name.clone();
        scene.add(
            SceneObject::new(scene_id, name, ObjectKind::Toolpath)
                .with_toolpath(id)
                .with_bounds(bb),
        )?;
        self.toolpath_objects.insert(id, scene_id);
        self.toolpaths.insert(id, toolpath);
        self.active_toolpath = Some(id);
        self.playback.reset();
        self.wcs_place_offset = None;
        self.rebuild_heightfield(false);
        Ok(id)
    }

    pub fn add_default_end_mill(
        &mut self,
        scene: &mut Scene,
        diameter: f64,
    ) -> Result<ToolId, SceneError> {
        let id = ToolId(self.ids.next());
        let name = t!("session.end_mill_name", d = format!("{diameter:.1}"));
        let tool = CuttingToolSpec::end_mill(id, name, diameter);
        self.add_tool_spec(scene, tool)
    }

    /// Insert a tool (keeps `tool.id`) and create scene / GPU meshes.
    pub fn add_tool_spec(
        &mut self,
        scene: &mut Scene,
        tool: CuttingToolSpec,
    ) -> Result<ToolId, SceneError> {
        let id = tool.id;
        let name = tool.name.clone();
        let mesh_id = MeshId(9_100_000 + self.ids.next());
        let mesh = end_mill_mesh(mesh_id, &tool, 48);
        let h = tool.flute_length.max(tool.diameter);
        let r = tool.diameter * 0.5;
        let bb = Aabb {
            min: dvec3(-r, -r, 0.0),
            max: dvec3(r, r, h),
        };
        scene.ensure_default_materials();
        scene.render_meshes.insert(mesh_id, mesh);
        let scene_id = Self::alloc_scene_id(scene);
        scene.add(
            SceneObject::new(scene_id, name, ObjectKind::CuttingTool)
                .with_mesh(mesh_id)
                .with_material(Scene::default_material_for(ObjectKind::CuttingTool))
                .with_bounds(Some(bb)),
        )?;
        self.tool_objects.insert(id, scene_id);
        self.tools.insert(id, tool.clone());
        self.active_tool = Some(id);
        self.tool_mesh_id = Some(mesh_id);
        self.tool_mesh_gpu_dirty = true;
        self.ensure_holder(scene, &tool)?;
        Ok(id)
    }

    fn ensure_holder(
        &mut self,
        scene: &mut Scene,
        tool: &CuttingToolSpec,
    ) -> Result<(), SceneError> {
        if self.holder_object.is_some() {
            return Ok(());
        }
        let mesh_id = MeshId(9_110_000 + self.ids.next());
        let mesh = holder_mesh(mesh_id, tool, 40);
        let (r, holder_h, flute_h) = holder_dims(tool);
        let bb = Aabb {
            min: dvec3(-r, -r, flute_h),
            max: dvec3(r, r, flute_h + holder_h),
        };
        scene.render_meshes.insert(mesh_id, mesh);
        let scene_id = Self::alloc_scene_id(scene);
        scene.add(
            SceneObject::new(scene_id, t!("session.tool_holder"), ObjectKind::ToolHolder)
                .with_mesh(mesh_id)
                .with_material(MaterialId(1))
                .with_bounds(Some(bb)),
        )?;
        self.holder_mesh_id = Some(mesh_id);
        self.holder_object = Some(scene_id);
        self.tool_mesh_gpu_dirty = true;
        Ok(())
    }

    pub fn tool_mesh_id_public(&self) -> Option<MeshId> {
        self.tool_mesh_id
    }

    pub fn holder_mesh_id_public(&self) -> Option<MeshId> {
        self.holder_mesh_id
    }

    /// Resolve CAM tool id from a CuttingTool / ToolHolder scene object.
    pub fn tool_id_for_scene_object(&self, scene_id: CadObjectId) -> Option<ToolId> {
        if let Some((tid, _)) = self.tool_objects.iter().find(|(_, sid)| **sid == scene_id) {
            return Some(*tid);
        }
        if self.holder_object == Some(scene_id) {
            return self
                .active_tool
                .or_else(|| self.tools.keys().next().copied());
        }
        None
    }

    /// Update tool dimensions and rebuild flute / holder meshes (Phase 27).
    pub fn update_tool_geometry(
        &mut self,
        scene: &mut Scene,
        tool_id: ToolId,
        diameter: f64,
        flute_length: f64,
        overall_length: f64,
    ) -> Result<(), String> {
        let diameter = diameter.clamp(0.2, 200.0);
        let flute_length = flute_length.clamp(0.2, 500.0);
        let overall_length = overall_length
            .max(flute_length + diameter * 0.5)
            .clamp(0.5, 800.0);

        let Some(tool) = self.tools.get_mut(&tool_id) else {
            return Err(t!("session.tool_not_found").into());
        };
        tool.diameter = diameter;
        tool.flute_length = flute_length;
        tool.overall_length = overall_length;
        if crate::i18n::starts_with_key(&tool.name, "session.end_mill_name") || tool.name.contains('Ø') {
            tool.name = t!("session.end_mill_name", d = format!("{diameter:.1}"));
        }
        let tool_snap = tool.clone();

        let mesh_id = self.tool_mesh_id.unwrap_or_else(|| {
            let mid = MeshId(9_100_000 + self.ids.next());
            self.tool_mesh_id = Some(mid);
            mid
        });
        scene
            .render_meshes
            .insert(mesh_id, end_mill_mesh(mesh_id, &tool_snap, 48));
        let (r, h) = flute_dims(&tool_snap);
        let bb = Aabb {
            min: dvec3(-r, -r, 0.0),
            max: dvec3(r, r, h),
        };
        if let Some(&oid) = self.tool_objects.get(&tool_id) {
            if let Some(obj) = scene.get_mut(oid) {
                obj.mesh_id = Some(mesh_id);
                obj.bounding_box = Some(bb);
                obj.name = tool_snap.name.clone();
            }
        }

        let holder_mid = self.holder_mesh_id.unwrap_or_else(|| {
            let mid = MeshId(9_110_000 + self.ids.next());
            self.holder_mesh_id = Some(mid);
            mid
        });
        scene
            .render_meshes
            .insert(holder_mid, holder_mesh(holder_mid, &tool_snap, 40));
        let (hr, holder_h, flute_h) = holder_dims(&tool_snap);
        let hbb = Aabb {
            min: dvec3(-hr, -hr, flute_h),
            max: dvec3(hr, hr, flute_h + holder_h),
        };
        if let Some(oid) = self.holder_object {
            if let Some(obj) = scene.get_mut(oid) {
                obj.mesh_id = Some(holder_mid);
                obj.bounding_box = Some(hbb);
            }
        } else {
            let _ = self.ensure_holder(scene, &tool_snap);
        }

        self.active_tool = Some(tool_id);
        self.tool_mesh_gpu_dirty = true;
        self.clear_collision_diagnostic();
        // Height-field cut radius depends on diameter — rebuild if stock exists.
        if self.stock.is_some() {
            self.rebuild_heightfield(false);
        }
        Ok(())
    }

    /// Evaluate collisions + place tool / holder meshes.
    #[cfg(test)]
    pub fn sync_tool_pose(&mut self, scene: &mut Scene) {
        self.sync_tool_pose_in(scene, None);
    }

    /// [`Self::sync_tool_pose`]; with `engine` the active path's setup puts
    /// table and work envelope where they stand on the machine (3+1).
    pub fn sync_tool_pose_in(&mut self, scene: &mut Scene, engine: Option<&CamEngine>) {
        let pose = self.current_pose();
        // The machine check takes the tool along the path's real axis (part
        // frame); the drawn tool stands on the spindle anyway.
        let check_pose = pose.map(|mut p| {
            if let Some(id) = self.active_toolpath.filter(|_| p.rotary_deg.is_none()) {
                p.axis = self.axis_of_path(engine, id);
            }
            p
        });
        let placement = match (engine, self.active_toolpath) {
            (Some(e), Some(id)) => self.machine_placement(e, id),
            _ => crate::cam::machine_kinematics::MachinePlacement::Upright,
        };
        let tool_spec = self.active_tool_spec().cloned();
        let (radius, flute) = tool_spec.as_ref().map(scan_dims).unwrap_or((0.0, 0.0));
        let holder = tool_spec.as_ref().map(holder_steps).unwrap_or_default();

        // World-space AABBs so moved table/fixtures still collide.
        let table_bb = self
            .checked_table_object()
            .and_then(|id| world_aabb_of(scene, id))
            .and_then(|bb| machine_box_in_part(&placement, bb));
        let envelope = self.work_envelope_active().copied().and_then(|bb| machine_box_in_part(&placement, bb));
        let fixture_bbs = self.fixture_shapes(scene);

        let travel = pose.as_ref().and_then(|p| {
            self.active_path()
                .map(|path| path.segment_travel(p.segment_index))
        });
        let hit: Option<CollisionHit> = check_pose.as_ref().and_then(|p| {
            if p.rotary_deg.is_some() {
                return self.simultaneous_hit(engine, scene, p, &fixture_bbs, radius, flute, &holder);
            }
            check_tip_full_with_tool_ex(
                p,
                self.stock.as_ref(),
                // Only the field of this path (its frame, its material).
                self.heightfield.as_ref().filter(|_| self.heightfield_path_cached == self.active_toolpath),
                table_bb.as_ref(),
                &fixture_bbs,
                radius,
                flute,
                &holder,
                self.active_path().and_then(|path| self.safe_z_for(path.id)),
                travel.unwrap_or(glam::DVec3::ZERO),
                envelope.as_ref(),
            )
        });
        // Allowed break-through into the plate is no finding.
        let hit = hit.filter(|h| {
            let (Some(stock), Some(p), Some(depth)) = (
                self.stock.as_ref(),
                pose.as_ref(),
                tool_spec.as_ref().and_then(|t| self.allowed_through(t)),
            ) else {
                return true;
            };
            h.kind != crate::cam::CollisionKind::TipBelowStock || p.position.z < stock.aabb.min.z - depth - 1e-6
        });
        // Feeding beside the stock is overrun, no collision.
        let hit = hit.filter(|h| h.kind != crate::cam::CollisionKind::FeedOutsideStockXy);
        self.collision = hit.map(|h| h.kind);
        self.holder_colliding = hit.map(|h| h.holder_involved).unwrap_or(false);
        self.collision_zone = hit.map(|h| h.zone);
        self.tip_clearance = match (&pose, &self.heightfield) {
            // The height field does not carry simultaneous paths.
            (Some(pose), Some(hf)) if pose.rotary_deg.is_none() => Some(hf.signed_distance(pose.position)),
            _ => None,
        };
        // Phase 12.4: never sample a stale / non-current derived octree.
        self.tip_octree_clearance = match (&pose, &self.octree) {
            (Some(pose), Some(tree)) if self.octree_is_current() => {
                use crate::cam::geometry_prep::SignedDistanceField;
                Some(tree.sample(pose.position))
            }
            _ => None,
        };
        // Dense CAD mesh distance / remaining-mesh raycast freeze the UI at play
        // frame rate (scrub is event-driven so it still felt fine). Skip while playing.
        if self.playback.playing {
            self.tip_part_distance = None;
            self.tip_axis_hit = None;
        } else {
            self.tip_part_distance = pose
                .as_ref()
                .and_then(|p| tip_distance_to_cad(scene, p.position));
            self.tip_axis_hit = pose.as_ref().and_then(|p| {
                let mid = self.remaining_mesh_id?;
                let patches = scene.mesh_patches.get(&mid).into_iter().flatten().copied();
                std::iter::once(mid)
                    .chain(patches)
                    .filter_map(|m| tip_axis_hit_remaining(scene, p.position, p.axis, Some(m)))
                    .min_by(f64::total_cmp)
            });
        }

        let Some(tool_id) = self
            .active_tool
            .or_else(|| self.tools.keys().next().copied())
        else {
            return;
        };
        self.active_tool = Some(tool_id);
        let Some(_scene_id) = self.tool_objects.get(&tool_id).copied() else {
            return;
        };

        let transform = if let Some(pose) = pose {
            pose_transform(pose.position, pose.axis)
        } else {
            let z = self
                .stock
                .as_ref()
                .map(|s| s.aabb.max.z + 20.0)
                .unwrap_or(50.0);
            pose_transform(dvec3(0.0, 0.0, z), glam::DVec3::Z)
        };

        // Yellow tool only when the flute/tip hits — not for holder-only collisions.
        // Spindle off (M5): muted tool color (Phase 38).
        let spindle_on = pose.as_ref().is_none_or(|p| p.spindle.is_on());
        let tool_mat = match self.collision {
            Some(CollisionKind::HolderInMachineTable | CollisionKind::HolderInFixture) => {
                Scene::default_material_for(ObjectKind::CuttingTool)
            }
            Some(_) => MaterialId(5),
            None if !spindle_on => MaterialId(1), // muted / holder-like when M5
            None => Scene::default_material_for(ObjectKind::CuttingTool),
        };

        // Only the active pocket tool follows the path; hide the others.
        for (&tid, &oid) in &self.tool_objects {
            let active = tid == tool_id;
            if let Some(obj) = scene.get_mut(oid) {
                if active {
                    obj.transform = transform;
                    obj.visible = self.show_tool_mesh;
                    obj.material_id = Some(tool_mat);
                    let r = radius.max(0.5);
                    let h = flute.max(r * 2.0);
                    let local = Aabb {
                        min: dvec3(-r, -r, 0.0),
                        max: dvec3(r, r, h),
                    };
                    obj.bounding_box = Some(transform_aabb_corners(local, transform.matrix()));
                } else {
                    obj.visible = false;
                }
            }
        }

        if let Some(hid) = self.holder_object {
            if let Some(obj) = scene.get_mut(hid) {
                obj.transform = transform;
                obj.visible = self.show_tool_holder && self.show_tool_mesh;
                obj.material_id = Some(if self.holder_colliding {
                    MaterialId(5)
                } else {
                    MaterialId(1)
                });
            }
        }
    }

    /// G4: read-only view of the regional pocket export gate (RestVolume3D) for a path.
    /// `None` = no gate recorded for this path (not a regional pocket path).
    pub fn pocket_export_gate(&self, id: ToolpathId) -> Option<bool> {
        self.pocket_export_ok.get(&id).copied()
    }

    pub fn active_path(&self) -> Option<&Toolpath> {
        self.active_toolpath
            .and_then(|id| self.toolpaths.get(&id))
            .or_else(|| self.toolpaths.values().next())
    }

    /// AABB of the active toolpath (Phase 40).
    pub fn active_toolpath_aabb(&self) -> Option<Aabb> {
        self.active_path().and_then(|tp| tp.aabb())
    }

    /// Stock AABB if present.
    pub fn stock_aabb(&self) -> Option<Aabb> {
        self.stock.as_ref().map(|s| s.aabb)
    }

    /// Small focus box around the WCS origin for camera fit (Phase 40).
    pub fn wcs_focus_aabb(&self, half_extent: f64) -> Aabb {
        let h = half_extent.max(1.0);
        let o = self.wcs_origin;
        Aabb {
            min: o - glam::dvec3(h, h, h),
            max: o + glam::dvec3(h, h, h),
        }
    }

    pub fn active_tool_spec(&self) -> Option<&CuttingToolSpec> {
        self.active_tool
            .and_then(|id| self.tools.get(&id))
            .or_else(|| self.tools.values().next())
    }

    pub fn current_pose(&self) -> Option<ToolPose> {
        let path = self.active_path()?;
        self.playback.sample(path)
    }

    /// Active clearance Z for collision checks, if enabled.
    pub fn clearance_z_active(&self) -> Option<f64> {
        self.clearance_enabled.then_some(self.clearance_z)
    }

    /// Safe-Z for the checks of a path (2026-12-09): the entered height in the
    /// machine position of its setup — turned by its tool axis (about the
    /// rotary axis of the machine data) onto the spindle.
    pub fn safe_z_for(&self, id: ToolpathId) -> Option<crate::cam::collision::heuristics::SafeZ> {
        use crate::cam::collision::heuristics::SafeZ;
        let z = self.clearance_z_active()?;
        let rotary = match self.tool_library.machine.kinematics.rotary {
            crate::cam::machine_kinematics::RotaryConfig::Configured(a) => Some(a.axis_machine),
            _ => None,
        };
        Some(match self.toolpath_frames.get(&id) {
            Some(f) => SafeZ::for_tool_axis(z, f.z, rotary),
            None => SafeZ::upright(z),
        })
    }

    /// Set clearance to stock top + offset (Phase 28).
    pub fn sync_clearance_from_stock(&mut self) {
        if let Some(stock) = &self.stock {
            self.clearance_z = stock.aabb.max.z + self.clearance_offset.max(0.0);
        }
    }

    /// Active work-envelope AABB for soft-limit checks (Phase 30).
    pub fn work_envelope_active(&self) -> Option<&Aabb> {
        if self.work_envelope_enabled {
            self.work_envelope.as_ref()
        } else {
            None
        }
    }

    /// Tip / pose position relative to the WCS origin.
    /// The part clamped on the rotary axis as a tube: the axis (part frame,
    /// A = 0) and its round wall or its flat sides, from the faces of the
    /// model. `None`: not clamped, or no tube.
    pub fn plasma_tube(&self, scene: &Scene, doc: &CadDocument) -> Option<crate::cam::plasma::PlasmaTube> {
        let m = self.rotary_mount?;
        let axis = crate::cam::wrap::WrapAxis::new(m.jaw_end(), m.axis, DVec3::Z)?;
        let mut faces = Vec::new();
        let mut cylinders = Vec::new();
        let mut reach: f64 = 0.0;
        let mut along = (f64::INFINITY, f64::NEG_INFINITY);
        for b in &doc.bodies {
            let object = scene.objects.iter().find(|o| o.cad_body_id == Some(b.id));
            let w = object.and_then(|o| scene.world_matrix(o.id)).unwrap_or(glam::DMat4::IDENTITY);
            // A body nobody can measure: no tube.
            let mesh = object.map_or(Ok(None), |o| self.body_mesh(scene, o.id)).ok()?;
            if let Some(mesh) = mesh {
                for v in &mesh.vertices {
                    let d = w.transform_point3(*v) - axis.point;
                    reach = reach.max((d - axis.dir * d.dot(axis.dir)).length());
                    along = (along.0.min(d.dot(axis.dir)), along.1.max(d.dot(axis.dir)));
                }
            }
            for f in &b.faces {
                if let (Some(a), Some(r)) = (f.cylinder_axis, f.cylinder_radius) {
                    cylinders.push((w.transform_point3(f.center), w.transform_vector3(a), r, f.area));
                }
            }
            for f in b.faces.iter().filter(|f| f.surface_kind == crate::cad::geometry::CadSurfaceKind::Plane) {
                faces.push((w.transform_point3(f.center), w.transform_vector3(f.normal), f.area));
            }
        }
        // Round first: a window's walls in a round tube are no sides of it.
        let round = crate::cam::plasma::round_part(&axis, &cylinders, reach);
        let sides = if round.is_some() { Vec::new() } else { crate::cam::plasma::tube_sides(&axis, &faces) };
        let round = round.flatten();
        let ends = match sides.iter().map(|t| t.outer).reduce(f64::min) {
            Some(r) if along.0 <= along.1 => crate::cam::plasma::tube_ends(&axis, &faces, 0.5 * (along.0 + along.1), 0.25 * r),
            _ => Vec::new(),
        };
        let limits_deg = match self.tool_library.machine.kinematics.rotary {
            crate::cam::machine_kinematics::RotaryConfig::Configured(a) => a.travel_theta(),
            _ => None,
        };
        (!sides.is_empty() || round.is_some()).then(|| crate::cam::plasma::PlasmaTube {
            axis,
            sides,
            round,
            limits_deg,
            clamp_len: m.clamp_len,
            jaw_r: self.jaw_reach(scene, &m),
            // The raw tube: the stock along the axis.
            stock_span: self.stock.as_ref().map(|st| {
                let (lo, hi) = (st.aabb.min, st.aabb.max);
                (0..8)
                    .map(|i| {
                        let c = DVec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z });
                        (c - axis.point).dot(axis.dir)
                    })
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), u| (a.min(u), b.max(u)))
            }),
            ends,
        })
    }

    /// How far the jaws reach out from the rotary axis [mm], in front of the
    /// chuck's face: from the chuck model as shown (closed onto what is
    /// clamped), else the chuck's Ø.
    fn jaw_reach(&self, scene: &Scene, m: &crate::cam::machine_kinematics::RotaryMount) -> f64 {
        let end = m.jaw_end();
        let u = m.axis.normalize_or_zero();
        let len = m.chuck.jaw_len;
        self.chuck_mesh_id
            .and_then(|id| scene.render_meshes.get(&id))
            .and_then(|mesh| {
                mesh.vertices
                    .iter()
                    .filter(|v| {
                        let a = (**v - end).dot(u);
                        a > -len + 0.5 && a <= 1e-6
                    })
                    .map(|v| {
                        let d = *v - end;
                        (d - u * d.dot(u)).length()
                    })
                    .reduce(f64::max)
            })
            .unwrap_or(0.5 * m.chuck.chuck_d)
    }

    /// The chuck with its jaws as they stand about the rotary axis, when the
    /// part is clamped in it: the shown model and the boxes entered for body
    /// and jaws (the export checks both; a box counts with its corner, the
    /// tool goes round it).
    pub fn chuck_outline(&self, scene: &Scene) -> Option<crate::cam::holder_room::ChuckOutline> {
        use crate::cam::holder_room::ChuckOutline;
        let m = self.rotary_mount?;
        let tris = self.chuck_mesh_id.and_then(|id| scene.render_meshes.get(&id)).into_iter().flat_map(|mesh| {
            mesh.indices.chunks_exact(3).filter_map(|t| {
                let p = |i: u32| mesh.vertices.get(i as usize).copied();
                Some([p(t[0])?, p(t[1])?, p(t[2])?])
            })
        });
        let mut out = ChuckOutline::from_triangles(m.jaw_end(), m.axis, tris);
        let c = &m.chuck;
        out.steps.push((-c.jaw_len - c.body_len, 0.0, 0.5 * c.chuck_d * std::f64::consts::SQRT_2));
        // The fixtures' boxes (the export's swept check takes them as
        // such, grown by half a rest-volume cell): their stretch along the
        // axis, their farthest corner.
        let (o, d) = (out.origin, out.dir);
        let cell = self.stock.as_ref().map_or(self.rest3d_max_cell_mm, |s| {
            crate::cam::stock::StockBox::plan_occupancy_dims(&s.aabb, self.rest3d_max_cell_mm.max(0.25), self.rest3d_max_cells_per_axis.max(8)).3.max_element()
        });
        let grow = 0.5 * cell.max(0.25) + 0.25;
        for b in self.fixture_ids(scene).iter().filter_map(|id| world_aabb_of(scene, *id)) {
            let at = (0..8).map(|i| {
                let q = DVec3::new(
                    if i & 1 == 0 { b.min.x } else { b.max.x },
                    if i & 2 == 0 { b.min.y } else { b.max.y },
                    if i & 4 == 0 { b.min.z } else { b.max.z },
                ) - o;
                let u = q.dot(d);
                (u, (q - d * u).length())
            });
            let (lo, hi, r) = at.fold((f64::INFINITY, f64::NEG_INFINITY, 0.0f64), |a, (u, r)| (a.0.min(u), a.1.max(u), a.2.max(r)));
            out.steps.push((lo - grow, hi + grow, r + grow));
        }
        Some(out)
    }

    /// Under the plasma, a tube clamped so that an opening lies in (or too
    /// close to) the jaws: the warning with the clamping length to use.
    /// Returns the notice's title and the warning.
    pub fn tube_jaw_warning(&self, scene: &Scene, doc: &CadDocument) -> Option<(&'static str, String)> {
        if !self.is_plasma() {
            return None;
        }
        let tube = self.plasma_tube(scene, doc)?;
        let settings = &self.tool_library.machine.plasma;
        let m = settings.material()?;
        let mut worst: Option<crate::cam::plasma::TubeJawConflict> = None;
        // Where the bodies are now: seated in the chuck with the stock.
        let breps = body_breps(Some(doc), scene);
        for path in breps.map.values() {
            if let Ok(Some(c)) = crate::cam::plasma::tube_jaw_conflict(path, &tube, settings, m) {
                if worst.is_none_or(|w| c.max_clamp < w.max_clamp) {
                    worst = Some(c);
                }
            }
        }
        worst.map(|c| (crate::cam::plasma::tube_jaw_title(&c), crate::cam::plasma::tube_jaw_note(&c, tube.clamp_len)))
    }

    pub fn to_wcs(&self, world: glam::DVec3) -> glam::DVec3 {
        world - self.wcs_origin
    }

    /// The tool position the simulation bar shows for the path point `tip`:
    /// under the plasma the nozzle — the path runs the end of the arc, a
    /// torch's arc length (flute length) below it — else the tool tip; in
    /// work coordinates when the zero is shown.
    pub fn shown_tool_position(&self, tip: glam::DVec3) -> glam::DVec3 {
        let nozzle = self
            .active_tool_spec()
            .filter(|t| self.is_plasma() && t.kind == crate::cam::tool::ToolKind::PlasmaTorch)
            .map_or(0.0, |t| t.flute_length);
        let p = tip + glam::DVec3::Z * nozzle;
        if self.show_wcs { self.to_wcs(p) } else { p }
    }

    #[cfg(test)]
    pub fn set_wcs(&mut self, origin: glam::DVec3) {
        self.wcs_origin = origin;
    }

    pub fn reset_wcs(&mut self) {
        self.wcs_origin = glam::DVec3::ZERO;
    }

    /// WCS at selection AABB center (multi-select aware).
    pub fn set_wcs_from_selection(&mut self, scene: &Scene) -> Result<(), String> {
        let bb = Self::selection_world_aabb(scene)
            .ok_or_else(|| t!("session.no_selection_aabb").to_string())?;
        self.wcs_origin = bb.center();
        Ok(())
    }

    /// WCS at stock AABB minimum corner (typical fixture zero).
    pub fn set_wcs_from_stock_min(&mut self) -> Result<(), String> {
        let stock = self
            .stock
            .as_ref()
            .ok_or_else(|| t!("session.no_stock").to_string())?;
        self.wcs_origin = stock.aabb.min;
        Ok(())
    }

    /// Rohteil nodes the WCS can be put on (Vorbereiten): the 8 corners and 6
    /// face centres of a box stock; for a round stock the centres of top and
    /// bottom and the ±X / ±Y points of both rims.
    pub fn wcs_nodes(&self) -> Vec<glam::DVec3> {
        use glam::DVec3;
        let Some(st) = &self.stock else {
            return Vec::new();
        };
        if let crate::cam::stock::StockShape::Cylinder { center, radius, half_len, axis } = st.shape {
            // End faces and four rim points each, about the stock's axis.
            let (e1, e2) = crate::cam::stock::cylinder_basis(axis);
            let mut v = Vec::new();
            for s in [-half_len, half_len] {
                let c = center + axis * s;
                v.push(c);
                for (dx, dy) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
                    v.push(c + e1 * (dx * radius) + e2 * (dy * radius));
                }
            }
            return v;
        }
        let (a, b) = (st.aabb.min, st.aabb.max);
        let c = (a + b) * 0.5;
        let mut v = Vec::new();
        for x in [a.x, b.x] {
            for y in [a.y, b.y] {
                for z in [a.z, b.z] {
                    v.push(DVec3::new(x, y, z));
                }
            }
        }
        v.extend([
            DVec3::new(a.x, c.y, c.z),
            DVec3::new(b.x, c.y, c.z),
            DVec3::new(c.x, a.y, c.z),
            DVec3::new(c.x, b.y, c.z),
            DVec3::new(c.x, c.y, a.z),
            DVec3::new(c.x, c.y, b.z),
        ]);
        v
    }

    /// Put the WCS origin at `origin` for every path: the session, every
    /// setup's frame (the export's G54 … zero, orientation kept) and their WCS
    /// slots, and the active slot.
    pub fn set_wcs_origin_everywhere(&mut self, engine: &mut CamEngine, origin: glam::DVec3) {
        self.wcs_origin = origin;
        let mut slots = vec![engine.wcs.active];
        for s in &mut engine.setups {
            s.frame.origin = origin;
            slots.push(s.wcs_slot);
        }
        for slot in slots {
            engine.wcs.frame_mut(slot).origin = origin;
        }
        // Drilling order starts at the work zero.
        engine.recompute_order();
    }

    /// A WCS set by hand applies to every path at once: set it everywhere
    /// ([`Self::set_wcs_origin_everywhere`]) and generate existing paths
    /// again (their start follows the WCS). Returns the status text.
    ///
    /// Generated like „Bahnen“ — with the CAD document, so every check that
    /// needs the B-Rep runs (without it a refused path could come back).
    pub fn apply_wcs(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
        origin: glam::DVec3,
    ) -> String {
        self.set_wcs_origin_everywhere(engine, origin);
        let head = t!(
            "session.wcs_set",
            x = format!("{:.2}", origin.x),
            y = format!("{:.2}", origin.y),
            z = format!("{:.2}", origin.z)
        );
        if self.toolpaths.is_empty() {
            return head;
        }
        let replace = self.is_toolpath_placed_on_wcs() || self.auto_place_on_wcs;
        self.clear_toolpaths(scene);
        for op in &mut engine.operations {
            op.toolpath_id = None;
        }
        let msg = match self.generate_planned_toolpaths_ex(engine, scene, doc) {
            Ok(m) => m,
            Err(e) => return t!("session.wcs_paths_error", head = head, e = e),
        };
        if replace {
            let _ = self.place_active_toolpath_on_wcs(scene);
        }
        self.rebuild_heightfield(true);
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        t!("session.wcs_paths_new", head = head, msg = msg)
    }

    /// WCS at stock AABB center.
    pub fn set_wcs_from_stock_center(&mut self) -> Result<(), String> {
        let stock = self
            .stock
            .as_ref()
            .ok_or_else(|| t!("session.no_stock").to_string())?;
        self.wcs_origin = stock.aabb.center();
        Ok(())
    }

    /// Translate active toolpath by `delta` (world). Updates scene AABB / HF.
    pub fn shift_active_toolpath(
        &mut self,
        scene: &mut Scene,
        delta: glam::DVec3,
    ) -> Result<(), String> {
        let id = self
            .active_toolpath
            .or_else(|| self.toolpaths.keys().next().copied())
            .ok_or_else(|| t!("session.no_toolpath").to_string())?;
        let Some(tp) = self.toolpaths.get_mut(&id) else {
            return Err(t!("session.path_not_found").into());
        };
        for p in &mut tp.points {
            p.position += delta;
        }
        // No longer the path its operation made.
        self.path_origins.remove(&id);
        let bb = tp.aabb();
        if let Some(&oid) = self.toolpath_objects.get(&id) {
            if let Some(obj) = scene.get_mut(oid) {
                obj.bounding_box = bb;
            }
        }
        self.active_toolpath = Some(id);
        self.clear_collision_diagnostic();
        self.rebuild_heightfield(false);
        Ok(())
    }

    /// NC was programmed in WCS: move path into world by adding WCS origin (Phase 37).
    /// Remembers the applied offset so **lösen** can undo exactly, even if WCS moves.
    pub fn place_active_toolpath_on_wcs(&mut self, scene: &mut Scene) -> Result<(), String> {
        if self.wcs_place_offset.is_some() {
            return Err(t!("session.path_already_on_wcs").into());
        }
        let origin = self.wcs_origin;
        if origin.length_squared() < 1e-18 {
            return Err(t!("session.wcs_is_world_zero").into());
        }
        self.shift_active_toolpath(scene, origin)?;
        self.wcs_place_offset = Some(origin);
        Ok(())
    }

    /// Undo the last **legen** using the stored offset (not the current WCS).
    pub fn unplace_active_toolpath_from_wcs(&mut self, scene: &mut Scene) -> Result<(), String> {
        let Some(offset) = self.wcs_place_offset.take() else {
            return Err(t!("session.path_not_placed_on_wcs").into());
        };
        self.shift_active_toolpath(scene, -offset)
    }

    pub fn is_toolpath_placed_on_wcs(&self) -> bool {
        self.wcs_place_offset.is_some()
    }

    /// Work envelope from the machine data (Setup → Arbeitsraum): the travel
    /// in machine coordinates, placed by the machine zero; independent of
    /// the stock. `None` while not entered.
    pub fn sync_work_envelope(&mut self) {
        let zero = self.machine_zero_in_scene();
        let entered_zero = self.tool_library.machine.machine_zero.is_some();
        self.work_envelope = self.tool_library.machine.work_envelope.filter(|w| w.is_valid()).map(|w| {
            let mut bb = w.in_machine(zero);
            // Without an entered machine zero the envelope starts on the
            // table top, not on the floor under the table.
            if !entered_zero {
                bb.min.z = bb.min.z.max(if self.table_shown() { self.table_top().z } else { 0.0 });
            }
            bb
        });
        // Tests: the table under a stock on the axis carries the envelope.
        #[cfg(test)]
        if self.test_table_under_stock {
            let z = DVec3::Z * self.table_aabb().max.z;
            if let Some(e) = self.work_envelope.as_mut() {
                e.min += z;
                e.max += z;
            }
        }
    }

    /// Where the machine zero (X0 Y0 Z0, G53) lies in the scene: as entered
    /// in Setup, else the origin: the table's corner on the machine floor.
    pub fn machine_zero_in_scene(&self) -> DVec3 {
        match self.tool_library.machine.machine_zero {
            Some(z) => DVec3::from(z),
            None if self.table_at_zero => DVec3::ZERO,
            None => DVec3::new(0.0, 0.0, -self.shown_table_height()),
        }
    }

    /// Height of the table that is shown (it takes that much of the
    /// envelope's Z); 0 without one — plasma, or switched off.
    pub fn shown_table_height(&self) -> f64 {
        if self.table_shown() {
            self.table_size().z
        } else {
            0.0
        }
    }

    /// Real tool axis of a path: its operation, else the frame it was generated
    /// in, else +Z (imported / hand-placed path).
    fn axis_of_path(&self, engine: Option<&CamEngine>, id: ToolpathId) -> DVec3 {
        let op = engine.and_then(|e| e.operations.iter().find(|o| o.toolpath_id == Some(id)));
        let axis = op
            .map(|o| o.approach)
            .or_else(|| self.toolpath_frames.get(&id).map(|f| f.z))
            .unwrap_or(DVec3::Z);
        axis.normalize_or_zero()
    }

    /// Live check of one position of a 4-axis simultaneous path: fixtures in
    /// the part frame (they turn with the part), table and work envelope on
    /// the machine, the part turned by the angle of this position. Rapids in
    /// the material are checked on the whole path (`wrap::check_wrapped_path`)
    /// and at export against the rest volume; the height field cannot hold
    /// this material.
    #[allow(clippy::too_many_arguments)]
    fn simultaneous_hit(
        &self,
        engine: Option<&CamEngine>,
        scene: &Scene,
        pose: &ToolPose,
        fixtures: &[crate::cam::collision::FixtureShape],
        radius: f64,
        flute: f64,
        holder: &[crate::cam::collision::HolderStep],
    ) -> Option<CollisionHit> {
        use crate::cam::machine_kinematics::{MachinePlacement, RotaryConfig, RotaryPosition};
        let check = |p: &ToolPose, table: Option<&Aabb>, fix: &[crate::cam::collision::FixtureShape], env: Option<&Aabb>| {
            check_tip_full_with_tool_ex(p, None, None, table, fix, radius, flute, holder, None, DVec3::ZERO, env)
        };
        if let Some(hit) = check(pose, None, fixtures, None) {
            return Some(hit);
        }
        let engine = engine?;
        let RotaryConfig::Configured(a) = engine.machine_kinematics.rotary else {
            return None;
        };
        let base = engine.wcs.frame(crate::cam::wcs::WcsSlot::G54);
        let turn = pose.rotary_deg.map(|angle_deg| RotaryPosition { axis: a.name, angle_deg });
        let placement = MachinePlacement::of(turn, &engine.machine_kinematics, base);
        let mut on_machine = *pose;
        on_machine.position = placement.to_machine(pose.position)?;
        on_machine.axis = (base.orientation * DVec3::Z).normalize();
        let table = self.checked_table_object().and_then(|id| world_aabb_of(scene, id));
        let mut hit = check(&on_machine, table.as_ref(), &[], self.work_envelope_active())?;
        // Drawn with the part.
        hit.zone = machine_box_in_part(&placement, hit.zone)?;
        Some(hit)
    }

    /// The mesh calculations take of the scene object `id` (its coordinates):
    /// the calculation mesh of its body ([`crate::cad::calc_mesh`]), else — no
    /// body of the model — its scene mesh. `Ok(None)`: it has none; `Err`: its
    /// B-Rep cannot be meshed.
    pub(crate) fn body_mesh(&self, scene: &Scene, id: CadObjectId) -> Result<Option<std::sync::Arc<crate::cad::calc_mesh::CalcMesh>>, String> {
        let Some((o, shown)) = scene.get(id).and_then(|o| Some((o, scene.render_meshes.get(&o.mesh_id?)?))) else { return Ok(None) };
        // (A face of a body drawn on its own is no body.)
        if let Some(b) = o.cad_body_id.filter(|_| shown.cad_face_id.is_none()) {
            if let Some(m) = self.part_compare.mesh(b)? {
                return Ok(Some(m));
            }
        }
        Ok(Some(std::sync::Arc::new(crate::cad::calc_mesh::CalcMesh { vertices: shown.vertices.clone(), indices: shown.indices.clone(), faces: Vec::new(), sheets: Vec::new() })))
    }

    /// How far the bodies reach out from the rotary axis (part frame) [mm];
    /// `None` when the stock stands out of them across the axis.
    fn part_circle(&self, scene: &Scene, ax: &crate::cam::wrap::WrapAxis) -> Option<f64> {
        let bodies = || scene.objects.iter().filter(|o| o.cad_body_id.is_some() && o.is_part());
        let mut reach: Option<f64> = None;
        for o in bodies() {
            let w = scene.world_matrix(o.id)?;
            for v in &self.body_mesh(scene, o.id).ok()??.vertices {
                let d = w.transform_point3(*v) - ax.point;
                reach = Some(reach.unwrap_or(0.0).max((d - ax.dir * d.dot(ax.dir)).length()));
            }
        }
        if let Some(stock) = self.stock.as_ref().map(|s| s.aabb) {
            let part = Self::union_cad_aabb(scene, &bodies().map(|o| o.id).collect::<Vec<_>>())?;
            let over = (part.min - stock.min).max(stock.max - part.max);
            // Along the axis it may be longer (clamped, cut off).
            let across = DVec3::ONE - ax.dir.abs().round();
            if (over * across).max_element() > 0.05 {
                return None;
            }
        }
        reach
    }

    /// [`Self::simultaneous_hit`] along the whole path. `part`: the box a
    /// rapid keeps out of and, about the rotary axis, the circle beyond
    /// which the part is nowhere.
    #[allow(clippy::too_many_arguments)]
    fn scan_simultaneous(
        &self,
        engine: Option<&CamEngine>,
        scene: &Scene,
        path: &Toolpath,
        fixtures: &[crate::cam::collision::FixtureShape],
        radius: f64,
        flute: f64,
        holder: &[crate::cam::collision::HolderStep],
        part: Option<(Aabb, Option<(crate::cam::wrap::WrapAxis, f64)>)>,
    ) -> PathCollisionReport {
        const SAMPLES: usize = 512;
        let mut hits = Vec::new();
        let mut last = None;
        for i in 0..SAMPLES {
            let progress = i as f64 / (SAMPLES - 1) as f64;
            let Some(pose) = crate::cam::playback::sample_at_progress(path, progress) else {
                continue;
            };
            let hit = self
                .simultaneous_hit(engine, scene, &pose, fixtures, radius, flute, holder)
                .or_else(|| {
                    let (bb, circle) = part.as_ref()?;
                    // The whole torch beyond the circle: a round tube does
                    // not fill the corners of its box.
                    let up = pose.axis.try_normalize().unwrap_or(DVec3::Z);
                    if circle.is_some_and(|(ax, r)| (pose.position - ax.point).dot(up) > r + 0.1) {
                        return None;
                    }
                    rapid_into_part(path, &pose, bb, radius, flute, holder)
                });
            let kind = hit.map(|h| h.kind);
            if let Some(h) = hit.filter(|_| kind != last) {
                hits.push(crate::cam::path_check::PathCollisionEvent {
                    progress,
                    kind: h.kind,
                    holder_involved: h.holder_involved,
                    position: pose.position,
                    segment_index: Some(pose.segment_index),
                });
            }
            last = kind;
        }
        PathCollisionReport { samples: SAMPLES, hits, beside_stock: 0 }
    }

    /// Work envelope and table for a 4-axis simultaneous path: each point
    /// turned by its angle about the rotary axis (centre known), the tool
    /// vertical there. The plate does not apply (the part turns over it).
    fn simultaneous_machine_checks(&self, engine: &CamEngine, path: &Toolpath, tool: &CuttingToolSpec) -> Result<(), String> {
        use crate::cam::collision as c;
        use crate::cam::machine_kinematics::{MachinePlacement, RotaryConfig, RotaryPosition};
        let kin = &engine.machine_kinematics;
        let RotaryConfig::Configured(a) = kin.rotary else {
            return Err(t!("wrap.no_rotary").into());
        };
        if a.center_wcs.is_none() {
            return Err(t!("wrap.no_centre").into());
        }
        let base = engine.wcs.frame(crate::cam::wcs::WcsSlot::G54);
        let up = (base.orientation * DVec3::Z).normalize();
        let mut turned = path.clone();
        turned.rotary = None;
        for p in &mut turned.points {
            let pos = p.rotary_deg.map(|deg| RotaryPosition { axis: a.name, angle_deg: deg });
            p.position = MachinePlacement::of(pos, kin, base)
                .to_machine(p.position)
                .ok_or_else(|| t!("wrap.no_centre").to_string())?;
            p.rotary_deg = None;
        }
        if let Some(env) = self.work_envelope_active() {
            const EPS: f64 = 0.01;
            if let Some(p) = turned.points.iter().map(|p| p.position).find(|p| {
                p.x < env.min.x - EPS || p.y < env.min.y - EPS || p.x > env.max.x + EPS || p.y > env.max.y + EPS || p.z > env.max.z + EPS
            }) {
                return Err(t!(
                    "session.export_outside_envelope",
                    x = format!("{:.2}", p.x),
                    y = format!("{:.2}", p.y),
                    z = format!("{:.2}", p.z)
                ));
            }
        }
        let r = c::check_toolpath_3d(
            &turned,
            &c::ToolAssembly::from_tool(tool),
            &c::CollisionGeometry::new().with_table(t!("session.machine_table"), self.table_aabb()),
            &c::ToolpathCollisionOptions {
                default_axis: up,
                tolerances: c::CollisionTolerances {
                    collision_tol_mm: crate::cam::linuxcnc_post::PATH_TOLERANCE_MM + 1e-3,
                    ..Default::default()
                },
                ..Default::default()
            },
        );
        if r.is_rejecting() {
            return Err(t!("session.export_blocked_turned", why = r.message));
        }
        Ok(())
    }


    /// Check `path` against the rest material left by the operations before it
    /// in `engine.operation_order`. Fail-closed: a path outside the plan meets
    /// the full stock; an outdated path is refused; an outdated earlier path,
    /// or one without a tool, removes nothing.
    pub fn check_path_against_rest(
        &self,
        engine: Option<&CamEngine>,
        path: &Toolpath,
        tool: &CuttingToolSpec,
        axis: DVec3,
    ) -> Result<crate::cam::collision::CollisionResult, String> {
        use crate::cam::rest_motion_check::RestMotionState;
        let stock = self
            .stock
            .as_ref()
            .ok_or_else(|| t!("session.rest_check_no_stock").to_string())?;
        let cells = self.rest3d_max_cells_per_axis.max(8);
        let fresh = || RestMotionState::new(RestVolume3D::from_stock_ex(stock, self.rest3d_max_cell_mm, cells));
        let current = engine.and_then(|e| {
            e.operations
                .iter()
                .find(|o| o.toolpath_id == Some(path.id))
                .map(|o| (e, o.id))
        });
        if let Some((engine, current)) = current {
            if self.outdated_ops.contains(&current) {
                return Err(t!("session.path_outdated").into());
            }
            // Only a position inside the order defines "before".
            let before: &[_] = engine
                .operation_order
                .iter()
                .position(|id| *id == current)
                .map(|n| &engine.operation_order[..n])
                .unwrap_or(&[]);
            let mut carve: Vec<(&Toolpath, &CuttingToolSpec, DVec3)> = Vec::new();
            for id in before {
                if self.outdated_ops.contains(id) {
                    continue;
                }
                let Some(op) = engine.operation(*id) else {
                    continue;
                };
                let (Some(tp), Some(tool)) = (
                    op.toolpath_id.and_then(|t| self.toolpaths.get(&t)),
                    op.tool_id.and_then(|t| self.tools.get(&t)),
                ) else {
                    continue;
                };
                carve.push((tp, tool, op.approach.normalize_or_zero()));
            }
            // The same paths before: the rest material carved once (the
            // scan and the export check every path after the long ones).
            let base = rest_base_key(stock, self.rest3d_max_cell_mm, cells);
            let mut state = self.rest_prefix.after(base, &carve, fresh);
            return Ok(state.check_path(path, tool, axis));
        }
        Ok(fresh().check_path(path, tool, axis))
    }

    /// Placement on the machine of the setup that runs `path_id`.
    pub fn machine_placement(
        &self,
        engine: &CamEngine,
        path_id: ToolpathId,
    ) -> crate::cam::machine_kinematics::MachinePlacement {
        let pos = engine
            .operations
            .iter()
            .find(|o| o.toolpath_id == Some(path_id))
            .and_then(|o| o.setup_id)
            .and_then(|sid| engine.setup(sid))
            .and_then(|s| s.rotary_position);
        crate::cam::machine_kinematics::MachinePlacement::of(
            pos,
            &engine.machine_kinematics,
            engine.wcs.frame(crate::cam::wcs::WcsSlot::G54),
        )
    }

    /// The finished part for the gouge check: every imported body over the
    /// stock. `Ok(None)`: there is no part; `Err`: why it cannot be checked.
    /// Kept until a body, its place or the stock changes.
    pub fn part_checker(
        &mut self,
        scene: &Scene,
        doc: Option<&CadDocument>,
    ) -> Result<Option<std::sync::Arc<crate::cam::part_gouge::PartGougeChecker>>, String> {
        use crate::cam::part_gouge::{PartGougeChecker, part_mesh, part_objects};
        use std::hash::{Hash, Hasher};
        let window = self.stock.as_ref().map(|s| s.aabb);
        let mut h = std::collections::hash_map::DefaultHasher::new();
        let bits = |v: DVec3| v.to_array().map(f64::to_bits);
        window.map(|w| (bits(w.min), bits(w.max))).hash(&mut h);
        for o in part_objects(scene) {
            (o.id, o.cad_body_id, o.mesh_id).hash(&mut h);
            scene.world_matrix(o.id).map(|m| m.to_cols_array().map(f64::to_bits)).hash(&mut h);
            // The mesh it is checked by, not the display's.
            let mesh = part_mesh(scene, doc, o);
            mesh.is_some().hash(&mut h);
            if let Some(m) = mesh {
                m.vertices.len().hash(&mut h);
                m.vertices.iter().for_each(|v| bits(*v).hash(&mut h));
                m.indices.hash(&mut h);
            }
        }
        for b in doc.iter().flat_map(|d| &d.bodies) {
            (b.id, b.relief.as_ref().map(|r| r.closed)).hash(&mut h);
            scene.objects.iter().any(|o| o.cad_body_id == Some(b.id)).hash(&mut h);
        }
        let key = h.finish();
        if let Some((_, c)) = self.part_check.as_ref().filter(|(k, _)| *k == key) {
            return Ok(Some(c.clone()));
        }
        self.part_check = None;
        let made = PartGougeChecker::of_parts(scene, doc, window.as_ref(), 2.0)?.map(std::sync::Arc::new);
        self.part_check = made.clone().map(|c| (key, c));
        Ok(made)
    }

    /// Export gate: what every body of the model is, is known. No program
    /// while one is unclassified, none without a finished part to check
    /// against, none for a path on a body that is not the part, and none
    /// while the stock the material check starts from leaves out a body that
    /// is raw stock (the tool would meet material nobody reckons with).
    pub fn assert_body_roles(&self, engine: &CamEngine, scene: &Scene, doc: Option<&CadDocument>, path: ToolpathId) -> Result<(), String> {
        let blocked = |why: String| Err(t!("session.export_blocked", why = why));
        let names = |ids: &[CadObjectId]| ids.iter().filter_map(|i| scene.get(*i)).map(|o| format!("„{}“", o.name)).collect::<Vec<_>>().join(", ");
        let open = scene.bodies_with_role(BodyRole::Unclassified);
        if !open.is_empty() {
            return blocked(t!("roles.why_unclassified", names = names(&open)));
        }
        let solid = |id: &CadObjectId| {
            let mesh = scene.get(*id).and_then(|o| o.mesh_id).and_then(|m| scene.render_meshes.get(&m));
            mesh.is_some_and(|m| m.indices.len() >= 3) && world_aabb_of(scene, *id).is_some()
        };
        let unseen: Vec<_> = scene.bodies_with_role(BodyRole::Fixture).into_iter().filter(|id| !solid(id)).collect();
        if !unseen.is_empty() {
            return blocked(t!("roles.why_fixture_unseen", names = names(&unseen)));
        }
        let any_part = scene.objects.iter().any(|o| o.cad_body_id.is_some() && o.is_finished_body());
        if !any_part && doc.is_some_and(|d| scene.objects.iter().any(|o| o.cad_body_id.is_some_and(|b| d.find_body(b).is_some()))) {
            return blocked(t!("roles.why_no_part").into());
        }
        let body = engine.operations.iter().find(|o| o.toolpath_id == Some(path)).and_then(|o| engine.feature(o.feature_id)).map(|f| f.body_id);
        if let Some(Err(why)) = body.map(|b| assert_machined_body(scene, b)) {
            return blocked(why);
        }
        let outside: Vec<_> = scene.bodies_with_role(BodyRole::Stock).into_iter().filter(|id| !self.stock_holds_body(scene, *id)).collect();
        if !outside.is_empty() {
            return blocked(t!("roles.why_stock_outside", names = names(&outside)));
        }
        Ok(())
    }

    /// The stock takes in the whole body `id`; `false` also when nobody can
    /// tell (no stock, no mesh). What an earlier clamping left is known
    /// better than the raw body.
    fn stock_holds_body(&self, scene: &Scene, id: CadObjectId) -> bool {
        use crate::cam::stock::StockShape;
        const TOL_MM: f64 = 0.02;
        let Some(stock) = self.stock.as_ref() else { return false };
        if matches!(stock.shape, StockShape::Columns { .. }) {
            return true;
        }
        let Ok(Some(m)) = self.body_mesh(scene, id) else { return false };
        let Some(w) = scene.world_matrix(id) else { return false };
        // Voxels made of the body itself miss its skin by up to a cell.
        let cell = match &stock.shape {
            StockShape::Occupancy { bounds, nx, ny, nz, .. } => bounds.size() / DVec3::new(*nx as f64, *ny as f64, *nz as f64),
            _ => DVec3::ZERO,
        };
        let step = cell + DVec3::splat(TOL_MM);
        let holds = |p: DVec3| {
            p.is_finite()
                && (-1..=1).any(|i| (-1..=1).any(|j| (-1..=1).any(|k| stock.contains_world(p + step * DVec3::new(i as f64, j as f64, k as f64)))))
        };
        let v = |i: u32| m.vertices.get(i as usize).map_or(DVec3::NAN, |v| w.transform_point3(*v));
        m.indices.len() >= 3
            && m.indices.chunks_exact(3).all(|t| {
                let [a, b, c] = [v(t[0]), v(t[1]), v(t[2])];
                holds(a) && holds(b) && holds(c) && holds((a + b + c) / 3.0)
            })
    }

    /// Export gate: the released path does not cut into the finished part
    /// beyond what its operation is meant to cut there (the same check and
    /// exemptions as when it was made). It proves paths of an old project or
    /// from elsewhere, and a part changed since. A part that cannot be
    /// checked releases nothing.
    pub fn assert_part_intact(
        &mut self,
        engine: &CamEngine,
        scene: &Scene,
        doc: Option<&CadDocument>,
        path: &Toolpath,
        tool: &CuttingToolSpec,
        axis: DVec3,
    ) -> Result<(), String> {
        self.assert_body_roles(engine, scene, doc, path.id)?;
        let op = engine.operations.iter().find(|o| o.toolpath_id == Some(path.id));
        if op.is_some_and(|o| has_own_part_check(o.kind)) {
            return Ok(());
        }
        let blocked = |why: String| t!("session.export_blocked", why = why);
        let checker = self.part_checker(scene, doc).map_err(blocked)?.ok_or_else(|| blocked(t!("gouge.no_part").into()))?;
        let job = op.and_then(|op| self.job_as_planned(engine, op));
        let own_zone = job.as_ref().and_then(|j| part_check_for_job(j, &checker));
        let axis = job.as_ref().map_or(axis, crate::cam::toolpath_gen::cut_approach_for_job);
        let hit = own_zone.as_ref().unwrap_or(&checker).check(
            path,
            tool.diameter * 0.5,
            axis,
            RemovalProfile::from_tool(tool),
            tool.flute_length,
        );
        hit.map_or(Ok(()), |h| Err(blocked(h.message_de())))
    }

    /// The job of `op` as the path generation has it, as far as the part
    /// check's exemptions need it (depth and place).
    fn job_as_planned(&self, engine: &CamEngine, op: &crate::cam::operations::CamOperation) -> Option<crate::cam::toolpath_job::ToolpathJobSpec> {
        use crate::cam::operations::OperationKind as K;
        let tools: Vec<CuttingToolSpec> = op.tool_id.and_then(|t| self.tools.get(&t)).cloned().into_iter().collect();
        let mut job = engine.jobs_of(Some(op.id), &tools, self.stock.as_ref(), None).pop()?;
        let _ = self.extend_into_plate(&mut job);
        // Down to the floor where the drill point was milled out before.
        let floored = engine.operations.iter().any(|o| {
            o.feature_id == op.feature_id && o.kind == K::Drilling && o.helix_bore && o.bore_floor && o.toolpath_id.is_some()
        });
        if floored && matches!(op.kind, K::Reaming | K::ThreadMilling | K::Tapping) {
            let full = job.feature.depth.max(0.0);
            job.depth = if op.depth > 1e-6 { op.depth.min(full) } else { full };
        }
        Some(job)
    }

    /// Export gate on top of the swept assessment: rest material (every rapid,
    /// and shaft / holder on feeds) and fixtures by the Phase 14.28 rules.
    pub fn assert_export_motion_safe(
        &self,
        engine: &CamEngine,
        path: &Toolpath,
        tool: &CuttingToolSpec,
        axis: DVec3,
        scene: &Scene,
    ) -> Result<(), String> {
        use crate::cam::collision as c;
        use crate::cam::machine_kinematics::MachinePlacement;
        // 4-axis simultaneous: every point stands in the machine as turned by
        // its own angle — there the tool is vertical (radial in the part,
        // turned to the spindle). Envelope and table in that pose.
        if path.is_simultaneous() {
            self.simultaneous_machine_checks(engine, path, tool)?;
        } else {
            // Where the part stands on the machine (3+1: turned by the rotary
            // position). Table, envelope and plate do not turn with it.
            let placement = self.machine_placement(engine, path.id);
            // Tip inside the work envelope sideways and above (a box is convex: the
            // path points decide). The floor stays with the swept check.
            if let Some(env) = self.work_envelope_active() {
                const EPS: f64 = 0.01;
                let outside = |p: &DVec3| {
                    p.x < env.min.x - EPS
                        || p.y < env.min.y - EPS
                        || p.x > env.max.x + EPS
                        || p.y > env.max.y + EPS
                        || p.z > env.max.z + EPS
                };
                let hit = match placement {
                    MachinePlacement::Turned { u, centre: None, .. } => {
                        // Centre unknown: only along the axis (a turn keeps p·u).
                        let (lo, hi) = (0..8)
                            .map(|i| {
                                DVec3::new(
                                    if i & 1 == 0 { env.min.x } else { env.max.x },
                                    if i & 2 == 0 { env.min.y } else { env.max.y },
                                    if i & 4 == 0 { env.min.z } else { env.max.z },
                                )
                                .dot(u)
                            })
                            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), v| (a.min(v), b.max(v)));
                        path.points.iter().map(|p| p.position).find(|p| {
                            let t = p.dot(u);
                            t < lo - EPS || t > hi + EPS
                        })
                    }
                    _ => path
                        .points
                        .iter()
                        .map(|p| p.position)
                        .find(|p| placement.to_machine(*p).is_some_and(|m| outside(&m))),
                };
                if let Some(p) = hit {
                    return Err(t!(
                        "session.export_outside_envelope",
                        x = format!("{:.2}", p.x),
                        y = format!("{:.2}", p.y),
                        z = format!("{:.2}", p.z)
                    ));
                }
            }
            // The plate lies on the table: only for parts standing upright.
            if !placement.is_turned() {
                if let Some(why) = self.plate_fixture_conflict(scene) {
                    return Err(t!("session.export_blocked", why = why));
                }
                if let (Some(plate), Some(stock)) = (self.plate, self.stock.as_ref()) {
                    if let Some((_, _, why)) = plate.violation(stock, path, tool, axis) {
                        return Err(t!("session.export_blocked", why = why));
                    }
                }
            }
            // Turned about a known centre: the path in machine coordinates
            // against the table (the swept assessment leaves the table out then).
            // Same table as the upright swept check (its CAD box follows the
            // stock and the plate, with or without the scene object).
            if let MachinePlacement::Turned { q, centre: Some(_), .. } = placement {
                let table = self.table_aabb();
                let mut turned = path.clone();
                for p in &mut turned.points {
                    p.position = placement.to_machine(p.position).unwrap_or(p.position);
                }
                let r = c::check_toolpath_3d(
                    &turned,
                    &c::ToolAssembly::from_tool(tool),
                    &c::CollisionGeometry::new().with_table(t!("session.machine_table"), table),
                    &c::ToolpathCollisionOptions {
                        default_axis: (q * axis).normalize(),
                        tolerances: c::CollisionTolerances {
                            collision_tol_mm: crate::cam::linuxcnc_post::PATH_TOLERANCE_MM + 1e-3,
                            ..Default::default()
                        },
                        ..Default::default()
                    },
                );
                if r.is_rejecting() {
                    return Err(t!("session.export_blocked_turned", why = r.message));
                }
            }
        }
        let rest = self.check_path_against_rest(Some(engine), path, tool, axis)?;
        if rest.is_rejecting() {
            return Err(t!("session.export_blocked", why = rest.message));
        }
        let mut geom = c::CollisionGeometry::new();
        for (i, oid) in self.fixture_ids(scene).iter().enumerate() {
            world_aabb_of(scene, *oid).ok_or_else(|| t!("session.export_fixture_no_geometry", n = i + 1))?;
        }
        // The fixtures as displayed (on the rotary axis the chuck and its jaws).
        for (i, f) in self.fixture_shapes(scene).iter().enumerate() {
            geom = geom.with_fixture_shape(t!("session.fixture_n", n = i + 1), f);
        }
        let r = c::check_toolpath_3d(
            path,
            &c::ToolAssembly::from_tool(tool),
            &geom,
            &c::ToolpathCollisionOptions {
                default_axis: axis,
                // The control may leave the path by the blending tolerance.
                tolerances: c::CollisionTolerances {
                    collision_tol_mm: crate::cam::linuxcnc_post::PATH_TOLERANCE_MM + 1e-3,
                    ..Default::default()
                },
                ..Default::default()
            },
        );
        if r.is_rejecting() {
            return Err(t!("session.export_blocked", why = r.message));
        }
        Ok(())
    }

    /// Height (program coordinates of `frame`) for the first XY move: above the
    /// stock, every fixture and the start point. The way down from there to the
    /// start point is checked; a frame tilted against the tool axis is refused.
    pub fn checked_approach_height(
        &self,
        engine: &CamEngine,
        path: &Toolpath,
        frame: &crate::cam::wcs::WcsFrame,
        tool: &CuttingToolSpec,
        axis: DVec3,
        scene: &Scene,
    ) -> Result<f64, String> {
        use crate::cam::toolpath::{MotionType, ToolpathPoint};
        use crate::cam::collision as c;
        let z_axis = frame.tool_axis();
        if z_axis.dot(axis) < 1.0 - 1e-9 {
            return Err(t!("session.export_z_not_tool_axis").into());
        }
        let start = path.points.first().ok_or(t!("session.export_empty_path"))?.position;
        let mut boxes = vec![self.stock.as_ref().ok_or(t!("session.export_no_stock"))?.aabb];
        let bodies = scene.bodies_with_role(BodyRole::Fixture).len();
        for (i, oid) in self.fixture_ids(scene).iter().enumerate() {
            boxes.push(world_aabb_of(scene, *oid).ok_or_else(|| {
                t!("session.export_fixture_no_geometry", n = i + 1)
            })?);
        }
        let mut top = frame.local_from_world(start).z;
        for b in &boxes {
            for i in 0..8 {
                let p = DVec3::new(
                    if i & 1 == 0 { b.min.x } else { b.max.x },
                    if i & 2 == 0 { b.min.y } else { b.max.y },
                    if i & 4 == 0 { b.min.z } else { b.max.z },
                );
                top = top.max(frame.local_from_world(p).z);
            }
        }
        let safe = ((top + crate::cam::linuxcnc_post::APPROACH_CLEARANCE_MM) * 1e4).ceil() / 1e4;
        // Same id: the same earlier operations count as done.
        let down = Toolpath::new(
            path.id,
            t!("session.approach"),
            vec![
                ToolpathPoint::xyz(
                    start + z_axis * (safe - frame.local_from_world(start).z),
                    MotionType::Rapid,
                ),
                ToolpathPoint::xyz(start, MotionType::Rapid),
            ],
        );
        let rest = self.check_path_against_rest(Some(engine), &down, tool, axis)?;
        if rest.is_rejecting() {
            return Err(t!("session.export_blocked_approach", why = rest.message));
        }
        let mut geom = c::CollisionGeometry::new();
        // The jaws by their boxes, bodies of the file as they are (a vice in
        // one piece reaches round the part: its box would hold the start).
        let jaws = boxes.len() - 1 - bodies;
        for (i, bb) in boxes.iter().skip(1).take(jaws).enumerate() {
            geom = geom.with_fixture(t!("session.fixture_n", n = i + 1), *bb);
        }
        if bodies > 0 {
            let shapes = self.fixture_shapes(scene);
            let of_file = shapes.len().checked_sub(bodies).ok_or_else(|| t!("session.export_fixture_no_geometry", n = jaws + 1))?;
            for (i, f) in shapes[of_file..].iter().enumerate() {
                geom = geom.with_fixture_shape(t!("session.fixture_n", n = jaws + i + 1), f);
            }
        }
        let r = c::check_toolpath_3d(
            &down,
            &c::ToolAssembly::from_tool(tool),
            &geom,
            &c::ToolpathCollisionOptions {
                default_axis: axis,
                ..Default::default()
            },
        );
        if r.is_rejecting() {
            return Err(t!("session.export_blocked_approach", why = r.message));
        }
        Ok(safe)
    }

    /// Sample the active toolpath and collect collision runs (Phase 25).
    /// Optionally jumps playback to the first hit. `engine` gives the plan order
    /// and tool axis; without it the path meets the full stock.
    pub fn scan_active_path_collisions(
        &mut self,
        engine: Option<&CamEngine>,
        scene: &Scene,
        jump_to_first: bool,
    ) -> Result<&PathCollisionReport, String> {
        let path = self
            .active_path()
            .cloned()
            .ok_or_else(|| t!("session.no_toolpath_loaded").to_string())?;

        let tool_spec = self.active_tool_spec().cloned();
        let (radius, flute) = tool_spec.as_ref().map(scan_dims).unwrap_or((5.0, 20.0));
        let holder = tool_spec.as_ref().map(holder_steps).unwrap_or_default();

        // Table and work envelope stay on the machine: in a turned setup they
        // are turned back into the part frame of the path.
        let placement = engine
            .map(|e| self.machine_placement(e, path.id))
            .unwrap_or(crate::cam::machine_kinematics::MachinePlacement::Upright);
        let table_bb = self
            .checked_table_object()
            .and_then(|id| world_aabb_of(scene, id))
            .and_then(|bb| machine_box_in_part(&placement, bb));
        let envelope = self.work_envelope_active().copied().and_then(|bb| machine_box_in_part(&placement, bb));
        let fixture_bbs = self.fixture_shapes(scene);

        // The material before this path (prior paths of the plan carved), the
        // path's own feeds carved along the scan — not the playback state,
        // which is wherever the slider stands.
        let before = self.field_before_active_path();
        let carve = before.as_ref().map(|_| {
            let id = path.id;
            crate::cam::path_check::ScanCarve {
                radius: self.toolpath_tool_radius.get(&id).copied().unwrap_or(radius),
                step: self
                    .stock
                    .as_ref()
                    .map(|s| (s.size().x / self.plan_field_resolution() as f64).max(0.2))
                    .unwrap_or(1.0),
                profile: self.toolpath_removal_profile.get(&id).copied().unwrap_or(RemovalProfile::FlatEnd),
                axis: self.toolpath_frames.get(&id).map(|f| f.z),
            }
        });
        let field = before.as_ref();

        let mut report = if path.is_simultaneous() {
            // A plasma tube turns between its sides: the torch, off, must
            // keep out of the part and its stock (they turn with it).
            let part_box = tool_spec
                .as_ref()
                .filter(|t| t.kind == crate::cam::tool::ToolKind::PlasmaTorch)
                .and_then(|_| {
                    let ids: Vec<CadObjectId> = scene.objects.iter().filter(|o| o.cad_body_id.is_some() && o.is_part()).map(|o| o.id).collect();
                    let part = Self::union_cad_aabb(scene, &ids);
                    match (part, self.stock.as_ref().map(|s| s.aabb)) {
                        (Some(a), Some(b)) => Some(Aabb { min: a.min.min(b.min), max: a.max.max(b.max) }),
                        (a, b) => a.or(b),
                    }
                });
            let part = part_box.map(|bb| (bb, path.rotary.and_then(|ax| self.part_circle(scene, &ax).map(|r| (ax, r)))));
            self.scan_simultaneous(engine, scene, &path, &fixture_bbs, radius, flute, &holder, part)
        } else {
            crate::cam::path_check::scan_toolpath_collisions_carved(
                &path,
                self.stock.as_ref(),
                field,
                table_bb.as_ref(),
                &fixture_bbs,
                radius,
                flute,
                &holder,
                self.safe_z_for(path.id),
                envelope.as_ref(),
                128,
                carve,
                Some(self.axis_of_path(engine, path.id)),
            )
        };

        if let (Some(stock), Some(depth)) =
            (self.stock.as_ref(), tool_spec.as_ref().and_then(|t| self.allowed_through(t)))
        {
            // Allowed break-through (into the plate, the plasma arc) is no finding.
            let low = stock.aabb.min.z - depth - 1e-6;
            report.hits.retain(|h| {
                h.kind != crate::cam::CollisionKind::TipBelowStock || h.position.z < low
            });
        }

        report.separate_overrun();
        self.path_scan_focus = 0;
        if jump_to_first {
            if let Some(first) = report.hits.first() {
                self.playback.progress = first.progress;
                self.playback.playing = false;
            }
        }

        self.last_path_scan = Some(report);
        let op_id = self.safety_overlay.operation_id;
        let tool_id = self.active_tool;
        let point_count = path.points.len();
        let path_id = path.id;
        self.last_path_scan_path = Some(path_id);
        let mut diag = CamCollisionDiagnostic::from_path_scan(
            self.last_path_scan.as_ref().unwrap(),
            path_id,
            op_id,
            tool_id,
            point_count,
        );

        if let Some(n) = self.last_path_scan.as_ref().and_then(|r| r.overrun_note()) {
            diag.source_summary = format!("{} · {n}", diag.source_summary);
        }
        // Phase 14.28 — authoritative continuous 3D assembly check (fixtures/table/stock).
        // Reuses the same obstacle AABBs; does not invent Clear when geometry is missing.
        if let Some(spec) = tool_spec.as_ref() {
            let assembly = crate::cam::collision::ToolAssembly::from_tool(spec);
            let axis = self.axis_of_path(engine, path_id);
            // Stock: rest material as of each motion (same check as the export).
            let rest_diag = match self.check_path_against_rest(engine, &path, spec, axis) {
                Ok(r) => Some((
                    r.is_rejecting(),
                    crate::cam::collision::diagnostic_from_collision_result(
                        &r,
                        path_id,
                        op_id,
                        tool_id,
                        point_count,
                    ),
                )),
                Err(e) => {
                    diag.source_summary = format!("{} · {e}", diag.source_summary);
                    // No rest statement possible: never reported as clear.
                    diag.check_status =
                        crate::cam::collision_diagnostic::CollisionCheckStatus::NotChecked;
                    None
                }
            };
            let mut geom = crate::cam::collision::CollisionGeometry::new();
            if let Some(bb) = table_bb.as_ref() {
                geom = geom.with_table("Maschinentisch", *bb);
            }
            for (i, f) in fixture_bbs.iter().enumerate() {
                geom = geom.with_fixture_shape(t!("session.fixture_n", n = i + 1), f);
            }
            let opts = crate::cam::collision::ToolpathCollisionOptions {
                allow_cutting_engagement: true,
                default_axis: axis,
                ..Default::default()
            };
            let result_3d =
                crate::cam::collision::check_toolpath_3d(&path, &assembly, &geom, &opts);
            let diag_3d = crate::cam::collision::diagnostic_from_collision_result(
                &result_3d,
                path_id,
                op_id,
                tool_id,
                point_count,
            );
            // Prefer rejecting 3D findings; merge items when both have findings.
            if result_3d.is_rejecting()
                || matches!(
                    result_3d.verdict,
                    crate::cam::collision::CollisionVerdict::AllowedCut
                )
                || !diag_3d.items.is_empty()
            {
                // Keep path-scan items, append 3D items (authoritative assembly).
                for item in diag_3d.items {
                    diag.items.push(item);
                }
                if result_3d.is_rejecting() {
                    diag.check_status =
                        crate::cam::collision_diagnostic::CollisionCheckStatus::CheckedWithFindings;
                } else if diag.items.is_empty() {
                    diag.check_status =
                        crate::cam::collision_diagnostic::CollisionCheckStatus::CheckedClear;
                }
                diag.source_summary =
                    format!("{} · {}", diag.source_summary, diag_3d.source_summary);
            }
            if let (Some(plate), Some(stock)) = (self.plate, self.stock.as_ref()) {
                if let Some((i, pos, why)) = plate.violation(stock, &path, spec, axis) {
                    let d = crate::cam::collision::diagnostic_from_collision_result(
                        &crate::cam::rest_motion_check::plate_finding(i, pos, axis, why),
                        path_id,
                        op_id,
                        tool_id,
                        point_count,
                    );
                    diag.items.extend(d.items);
                    diag.check_status =
                        crate::cam::collision_diagnostic::CollisionCheckStatus::CheckedWithFindings;
                }
            }
            if let Some((true, d)) = rest_diag {
                diag.items.extend(d.items);
                diag.check_status =
                    crate::cam::collision_diagnostic::CollisionCheckStatus::CheckedWithFindings;
                diag.source_summary = format!("{} · {}", diag.source_summary, d.source_summary);
            }
            self.safety_overlay.attach_collision_diagnostic(&diag);
        }

        self.publish_collision_diagnostic(diag);
        Ok(self.last_path_scan.as_ref().unwrap())
    }

    /// Jump playback to the next scan hit (wraps). Returns focused event label.
    pub fn focus_next_scan_hit(&mut self) -> Option<String> {
        if !self.collision_diagnostic.items.is_empty() {
            let n = self.collision_diagnostic.items.len();
            self.collision_diag_focus = (self.collision_diag_focus + 1) % n;
            self.path_scan_focus = self.collision_diag_focus;
            let item = &self.collision_diagnostic.items[self.collision_diag_focus];
            if let Some(p) = item.segment.progress {
                self.playback.progress = p;
                self.playback.playing = false;
            }
            return Some(t!(
                "session.diagnostic_focus",
                i = self.collision_diag_focus + 1,
                n = n,
                severity = item.severity.label_de(),
                msg = item.message
            ));
        }
        let report = self.last_path_scan.as_ref()?;
        if report.hits.is_empty() {
            return None;
        }
        self.path_scan_focus = (self.path_scan_focus + 1) % report.hits.len();
        self.collision_diag_focus = self.path_scan_focus;
        let hit = &report.hits[self.path_scan_focus];
        self.playback.progress = hit.progress;
        self.playback.playing = false;
        Some(t!(
            "session.scan_hit",
            i = self.path_scan_focus + 1,
            n = report.hits.len(),
            pct = format!("{:.0}", hit.progress * 100.0),
            kind = hit.kind.label()
        ))
    }

    /// Jump to next M0/M1 along the active path (wraps). Phase 43.
    pub fn focus_next_program_stop(&mut self) -> Option<String> {
        let path = self.active_path()?;
        let stops = path.program_stop_indices();
        if stops.is_empty() {
            return None;
        }
        let cur = self.playback.progress;
        let next = stops
            .iter()
            .copied()
            .find(|&i| path.progress_at_point(i) > cur + 1e-6)
            .unwrap_or(stops[0]);
        self.jump_to_program_stop(next, &stops)
    }

    /// Jump to previous M0/M1 (wraps to last). Phase 43.
    pub fn focus_prev_program_stop(&mut self) -> Option<String> {
        let path = self.active_path()?;
        let stops = path.program_stop_indices();
        if stops.is_empty() {
            return None;
        }
        let cur = self.playback.progress;
        let prev = stops
            .iter()
            .copied()
            .rev()
            .find(|&i| path.progress_at_point(i) < cur - 1e-6)
            .unwrap_or(*stops.last().unwrap());
        self.jump_to_program_stop(prev, &stops)
    }

    fn jump_to_program_stop(&mut self, index: usize, stops: &[usize]) -> Option<String> {
        let path = self.active_path()?;
        let label = path.points.get(index)?.program_stop.label().unwrap_or("?");
        let prog = path.progress_at_point(index);
        self.playback.progress = prog;
        self.playback.playing = false;
        self.rebuild_heightfield(false);
        let which = stops.iter().position(|&i| i == index).unwrap_or(0) + 1;
        Some(t!(
            "session.program_stop",
            which = which,
            n = stops.len(),
            label = label,
            pct = format!("{:.0}", prog * 100.0)
        ))
    }

    /// Step to next segment end (or finish current). Phase 46.
    pub fn step_segment_forward(&mut self) -> Option<String> {
        let path = self.active_path()?;
        let n = path.points.len();
        if n < 2 {
            return None;
        }
        let cur = self.playback.progress;
        let target = (1..n)
            .find(|&i| path.progress_at_point(i) > cur + 1e-6)
            .unwrap_or(n - 1);
        self.jump_to_point_index(target, t!("session.segment"))
    }

    /// Step to previous segment start / prior point. Phase 46.
    pub fn step_segment_back(&mut self) -> Option<String> {
        let path = self.active_path()?;
        let n = path.points.len();
        if n < 2 {
            return None;
        }
        let cur = self.playback.progress;
        let target = (0..n)
            .rev()
            .find(|&i| path.progress_at_point(i) < cur - 1e-6)
            .unwrap_or(0);
        self.jump_to_point_index(target, t!("session.segment"))
    }

    /// Jump to path start and pause. Phase 46.
    pub fn jump_to_start(&mut self) -> Option<String> {
        if self.active_path().is_none() {
            return None;
        }
        self.playback.reset();
        self.rebuild_heightfield(false);
        Some(t!("session.path_start").into())
    }

    /// Jump to path end and pause. Phase 46.
    pub fn jump_to_end(&mut self) -> Option<String> {
        if self.active_path().is_none() {
            return None;
        }
        self.playback.progress = 1.0;
        self.playback.playing = false;
        self.rebuild_heightfield(false);
        Some(t!("session.path_end").into())
    }

    fn jump_to_point_index(&mut self, index: usize, kind: &str) -> Option<String> {
        let path = self.active_path()?;
        let prog = path.progress_at_point(index);
        let last = path.points.len().saturating_sub(1);
        self.playback.progress = prog;
        self.playback.playing = false;
        self.rebuild_heightfield(false);
        Some(t!("session.point_jump", kind = kind, index = index, last = last, pct = format!("{:.0}", prog * 100.0)))
    }

    /// Jump to next tool change (T) along the active path (wraps). Phase 45.
    pub fn focus_next_tool_change(&mut self) -> Option<String> {
        let path = self.active_path()?;
        let changes = path.tool_change_indices();
        if changes.is_empty() {
            return None;
        }
        let cur = self.playback.progress;
        let next = changes
            .iter()
            .copied()
            .find(|&i| path.progress_at_point(i) > cur + 1e-6)
            .unwrap_or(changes[0]);
        self.jump_to_tool_change(next, &changes)
    }

    /// Jump to previous tool change (wraps to last). Phase 45.
    pub fn focus_prev_tool_change(&mut self) -> Option<String> {
        let path = self.active_path()?;
        let changes = path.tool_change_indices();
        if changes.is_empty() {
            return None;
        }
        let cur = self.playback.progress;
        let prev = changes
            .iter()
            .copied()
            .rev()
            .find(|&i| path.progress_at_point(i) < cur - 1e-6)
            .unwrap_or(*changes.last().unwrap());
        self.jump_to_tool_change(prev, &changes)
    }

    fn jump_to_tool_change(&mut self, index: usize, changes: &[usize]) -> Option<String> {
        let path = self.active_path()?;
        let t = path.points.get(index)?.tool_number?;
        let prog = path.progress_at_point(index);
        self.playback.progress = prog;
        self.playback.playing = false;
        self.rebuild_heightfield(false);
        let which = changes.iter().position(|&i| i == index).unwrap_or(0) + 1;
        Some(t!(
            "session.tool_change",
            which = which,
            n = changes.len(),
            t = t,
            pct = format!("{:.0}", prog * 100.0)
        ))
    }

    pub fn tick_playback(&mut self, dt: f64) {
        let id = self
            .active_toolpath
            .filter(|id| self.toolpaths.contains_key(id))
            .or_else(|| self.toolpaths.keys().next().copied());
        let Some(id) = id else {
            self.playback.playing = false;
            return;
        };
        self.active_toolpath = Some(id);
        let Some(path) = self.toolpaths.get(&id) else {
            self.playback.playing = false;
            return;
        };
        if path.segment_count() == 0 || path.total_length() < 1e-9 {
            self.playback.playing = false;
            return;
        }
        self.playback.tick(path, dt);
    }

    /// Switch active tool when pose T matches a tool pocket (Phase 35).
    /// Returns true if the active tool changed (meshes need refresh).
    /// The torch is the tool of the plasma cutter, and only of it.
    pub fn tool_fits_process(&self, tool: &CuttingToolSpec) -> bool {
        (tool.kind == crate::cam::tool::ToolKind::PlasmaTorch) == self.is_plasma()
    }

    /// Show a tool of the machine's process when the shown one is not
    /// (a project or a path brought a milling cutter under the plasma, or
    /// the torch onto the mill): the lowest fitting session tool, under the
    /// plasma else the library's torch. True when the tool changed.
    pub fn fit_tool_to_process(&mut self, scene: &mut Scene) -> bool {
        match self.active_tool_spec() {
            None => return false,
            Some(t) if self.tool_fits_process(t) => return false,
            Some(_) => {}
        }
        let fitting = self
            .tools
            .iter()
            .filter(|(_, t)| self.tool_fits_process(t))
            .map(|(id, _)| *id)
            .min_by_key(|id| id.0);
        let id = fitting.or_else(|| {
            if !self.is_plasma() {
                return None;
            }
            let torch = self
                .tool_library
                .to_session_tools(self.library_material)
                .into_iter()
                .find(|t| t.kind == crate::cam::tool::ToolKind::PlasmaTorch)?;
            let id = torch.id;
            self.tools.insert(id, torch);
            Some(id)
        });
        let Some(id) = id else { return false };
        self.ensure_tool_scene(scene, id).is_ok()
    }

    pub fn sync_tool_from_pose_t(&mut self, scene: &mut Scene) -> bool {
        let Some(pose) = self.current_pose() else {
            return false;
        };
        let Some(t) = pose.tool_number else {
            return false;
        };
        // Only a tool of the machine's process (no cutter under the plasma).
        let Some((tool_id, _)) = self
            .tools
            .iter()
            .find(|(_, spec)| spec.pocket == Some(t) && self.tool_fits_process(spec))
            .map(|(id, _)| (*id, ()))
        else {
            return false;
        };
        if self.active_tool == Some(tool_id) && self.tool_objects.contains_key(&tool_id) {
            return false;
        }
        // Activate matching tool and refresh flute/holder meshes for that spec.
        let Some(spec) = self.tools.get(&tool_id).cloned() else {
            return false;
        };
        let _ = self.ensure_tool_scene(scene, tool_id);
        if let Some(&oid) = self.tool_objects.get(&tool_id) {
            if let Some(obj) = scene.get_mut(oid) {
                if let Some(mid) = obj.mesh_id {
                    self.tool_mesh_id = Some(mid);
                    scene
                        .render_meshes
                        .insert(mid, end_mill_mesh(mid, &spec, 48));
                }
            }
        }
        if let Some(holder_mid) = self.holder_mesh_id {
            scene
                .render_meshes
                .insert(holder_mid, holder_mesh(holder_mid, &spec, 40));
        }
        self.tool_mesh_gpu_dirty = true;
        // Cut radius follows the new diameter on the next height-field pass.
        // Defer during play — same freeze as per-frame remesh on long paths.
        if self.stock.is_some() && !self.playback.playing {
            self.rebuild_heightfield(false);
        }
        true
    }

    /// Find tool id by NC T / pocket number.
    pub fn tool_id_for_pocket(&self, pocket: u32) -> Option<ToolId> {
        self.tools
            .iter()
            .find(|(_, s)| s.pocket == Some(pocket))
            .map(|(id, _)| *id)
    }

    pub fn set_tool_pocket(&mut self, tool_id: ToolId, pocket: Option<u32>) -> Result<(), String> {
        let Some(tool) = self.tools.get_mut(&tool_id) else {
            return Err(t!("session.tool_not_found").into());
        };
        tool.pocket = pocket;
        Ok(())
    }

    /// Mark a CAD object as workpiece (material) — does not create the stock box.
    pub fn mark_as_workpiece(scene: &mut Scene, id: CadObjectId) -> Result<(), SceneError> {
        {
            let obj = scene.get_mut(id).ok_or(SceneError::Missing(id))?;
            obj.kind = ObjectKind::Workpiece;
        }
        if scene.get(id).is_some_and(|o| o.is_part()) {
            scene.set_material(id, Scene::default_material_for(ObjectKind::Workpiece))?;
        }
        Ok(())
    }

    fn is_stock_source_kind(kind: ObjectKind) -> bool {
        matches!(
            kind,
            ObjectKind::Solid
                | ObjectKind::Part
                | ObjectKind::Workpiece
                | ObjectKind::FinishedPart
                | ObjectKind::Assembly
                | ObjectKind::Other
        )
    }

    pub fn union_cad_aabb(scene: &Scene, ids: &[CadObjectId]) -> Option<Aabb> {
        let mut any = false;
        let mut min = glam::DVec3::splat(f64::INFINITY);
        let mut max = glam::DVec3::splat(f64::NEG_INFINITY);
        for &id in ids {
            let Some(obj) = scene.get(id) else {
                continue;
            };
            if !Self::is_stock_source_kind(obj.kind) {
                continue;
            }
            let Some(bb) = obj.bounding_box else {
                continue;
            };
            let world = scene.world_matrix(id).unwrap_or(glam::DMat4::IDENTITY);
            let wbb = transform_aabb_corners(bb, world);
            min = min.min(wbb.min);
            max = max.max(wbb.max);
            any = true;
        }
        any.then_some(Aabb { min, max })
    }

    /// Create stock from the current selection.
    ///
    /// **Preferred:** closed workpiece body meshes → [`StockShape::Occupancy`].
    /// **Fallback:** world AABB envelope → [`StockShape::Aabb`] (reason in
    /// [`Self::stock_aabb_fallback_reason`]).
    pub fn set_stock_from_selection(
        &mut self,
        scene: &mut Scene,
        margin: f64,
    ) -> Result<CadObjectId, String> {
        let selected = scene.selection.clone();
        if selected.is_empty() {
            return Err(t!("session.no_selection").into());
        }
        let mut ids = Vec::new();
        for &id in &selected {
            ids.push(id);
            ids.extend(crate::scene::descendants(scene, id));
        }
        // Of the bodies: those that are the raw stock when there are any, else
        // the part — never a fixture or a reference.
        let role = |id: &CadObjectId| scene.get(*id).filter(|o| o.cad_body_id.is_some()).and_then(|o| o.body_role());
        let raw = ids.iter().any(|id| role(id) == Some(BodyRole::Stock));
        let part = scene.part_object_ids();
        let mut ids: Vec<CadObjectId> = ids.into_iter().filter(|id| if raw { role(id) == Some(BodyRole::Stock) } else { part.contains(id) }).collect();
        ids.dedup();
        for id in selected.iter().filter(|id| ids.contains(id)) {
            let _ = Self::mark_as_workpiece(scene, *id);
        }
        let bb = Self::union_cad_aabb(scene, &ids).ok_or_else(|| {
            t!("session.selection_no_bbox").to_string()
        })?;
        let meshes = self.collect_workpiece_body_meshes_world(scene, &ids);
        let request = if self.stock_occupancy_max_cell_mm > 0.0 {
            OccupancyBuildRequest::MaxCellMm {
                max_cell_mm: self.stock_occupancy_max_cell_mm,
                max_cells_per_axis: self.stock_occupancy_resolution.clamp(8, 128),
            }
        } else {
            // Legacy: fixed isotropic grid from stock_occupancy_resolution.
            OccupancyBuildRequest::Fixed(self.stock_occupancy_resolution.clamp(4, 128))
        };
        match StockBox::try_from_world_meshes_ex(&meshes, margin, request) {
            Ok((stock, report)) => {
                self.stock_aabb_fallback_reason = None;
                self.last_occupancy_report = Some(report);
                // Align HF resolution with occupancy / max-cell target.
                self.sync_heightfield_resolution_from_stock(&stock);
                self.install_stock(scene, stock).map_err(|e| e.to_string())
            }
            Err(reject) => {
                self.stock_aabb_fallback_reason = Some(reject.label().into());
                self.last_occupancy_report = None;
                self.set_stock_from_aabb(scene, bb, margin)
                    .map_err(|e| e.to_string())
            }
        }
    }

    /// Cells per axis of the fields path generation and its checks work in:
    /// the display raster (Setup → Anzeige), but no cell wider than
    /// [`PLAN_FIELD_MAX_CELL_MM`] — a coarse display (16 cells, 14 mm on a
    /// 220 mm part) made the guard see material long milled away and reject
    /// paths (2026-12-23).
    pub fn plan_field_resolution(&self) -> usize {
        let extent = self.stock.as_ref().map_or(0.0, |s| s.aabb.size().x.max(s.aabb.size().y));
        let fine = (extent / PLAN_FIELD_MAX_CELL_MM).ceil().clamp(0.0, 128.0) as usize;
        self.heightfield_resolution.max(fine)
    }

    /// Derive `heightfield_resolution` from stock envelope and `heightfield_max_cell_mm`.
    pub fn sync_heightfield_resolution_from_stock(&mut self, stock: &StockBox) {
        if self.heightfield_max_cell_mm <= 0.0 {
            return;
        }
        let size = stock.aabb.size();
        let extent = size.x.max(size.y).max(1e-6);
        let want = (extent / self.heightfield_max_cell_mm).ceil() as usize;
        let cap = self.stock_occupancy_resolution.clamp(8, 128);
        self.heightfield_resolution = want.clamp(8, cap);
    }

    /// Body meshes (not face patches) in world coordinates for selected CAD
    /// ids; none when one of the bodies cannot be meshed (the stock is then
    /// the box of them all, not one without that body).
    pub fn collect_workpiece_body_meshes_world(
        &self,
        scene: &Scene,
        ids: &[CadObjectId],
    ) -> Vec<(Vec<glam::DVec3>, Vec<u32>)> {
        let mut out = Vec::new();
        for &id in ids {
            let Some(obj) = scene.get(id) else {
                continue;
            };
            if !Self::is_stock_source_kind(obj.kind) {
                continue;
            }
            let Some(mid) = obj.mesh_id else {
                continue;
            };
            let Some(mesh) = scene.render_meshes.get(&mid) else {
                continue;
            };
            // Face tessellations are open patches — unsuitable for volume occupancy.
            if mesh.cad_face_id.is_some() {
                continue;
            }
            let mesh = match self.body_mesh(scene, id) {
                Ok(Some(m)) => m,
                Ok(None) => continue,
                Err(_) => return Vec::new(),
            };
            if mesh.vertices.is_empty() || mesh.indices.len() < 12 {
                continue;
            }
            let world = scene.world_matrix(id).unwrap_or(glam::DMat4::IDENTITY);
            let verts: Vec<glam::DVec3> = mesh
                .vertices
                .iter()
                .map(|v| world.transform_point3(*v))
                .collect();
            out.push((verts, mesh.indices.clone()));
        }
        out
    }

    fn install_stock(
        &mut self,
        scene: &mut Scene,
        stock: StockBox,
    ) -> Result<CadObjectId, SceneError> {
        // M59: the workpiece must lie inside the Rohteil — refuse otherwise
        // (nothing is installed, the previous Rohteil stays).
        if let Some(reason) = Self::stock_part_containment_error(scene, &stock.aabb) {
            return Err(SceneError::Rejected(reason));
        }
        self.put_stock(scene, stock)
    }

    /// The stock with its object, table and rest material, unchecked.
    fn put_stock(&mut self, scene: &mut Scene, stock: StockBox) -> Result<CadObjectId, SceneError> {
        if let Some(old) = self.stock_object.take() {
            let _ = scene.remove(old);
        }
        let scene_id = Self::alloc_scene_id(scene);
        let size = stock.size();
        let name = match stock.shape {
            crate::cam::stock::StockShape::Cylinder { radius, half_len, .. } => {
                t!("session.stock_name_round", d = format!("{:.1}", 2.0 * radius), l = format!("{:.1}", 2.0 * half_len))
            }
            _ => t!(
                "session.stock_name_box",
                x = format!("{:.1}", size.x),
                y = format!("{:.1}", size.y),
                z = format!("{:.1}", size.z),
                kind = stock.shape_kind_label()
            ),
        };
        scene.add(
            SceneObject::new(scene_id, name, ObjectKind::Stock)
                .with_bounds(Some(stock.aabb))
                .with_material(Scene::default_material_for(ObjectKind::Stock)),
        )?;
        self.stock = Some(stock);
        self.stock_object = Some(scene_id);
        let _ = scene.set_visible(scene_id, self.show_stock);
        self.sync_clearance_from_stock();
        self.sync_work_envelope();
        self.rebuild_heightfield(true);
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        // M59: (re)place the table so its top sits at the Rohteil underside.
        let _ = self.add_machine_table(scene);
        Ok(scene_id)
    }

    /// M59 — world AABB of the workpiece bodies in the scene (parts, solids,
    /// assemblies); `None` when the scene holds no workpiece.
    pub fn workpiece_world_aabb(scene: &Scene) -> Option<Aabb> {
        let ids: Vec<CadObjectId> = scene
            .part_object_ids()
            .into_iter()
            .filter(|id| scene.get(*id).is_some_and(|o| o.kind != ObjectKind::Other))
            .collect();
        Self::union_cad_aabb(scene, &ids)
    }

    /// M59 — reason why `stock` does not enclose the workpiece, per axis and
    /// side with the missing millimetres; `None` when it does (or no workpiece).
    pub fn stock_part_containment_error(scene: &Scene, stock: &Aabb) -> Option<String> {
        const TOL: f64 = 0.01;
        let part = Self::workpiece_world_aabb(scene)?;
        let mut miss = Vec::new();
        for (axis, i) in [("X", 0usize), ("Y", 1), ("Z", 2)] {
            let lo = stock.min[i] - part.min[i];
            if lo > TOL {
                miss.push(format!("{axis}− {lo:.2} mm"));
            }
            let hi = part.max[i] - stock.max[i];
            if hi > TOL {
                miss.push(format!("{axis}+ {hi:.2} mm"));
            }
        }
        (!miss.is_empty()).then(|| {
            t!("session.stock_rejected_part_outside", missing = miss.join(", "))
        })
    }

    /// World AABB union of the current selection (for zoom / multi UI).
    pub fn selection_world_aabb(scene: &Scene) -> Option<Aabb> {
        let mut any = false;
        let mut min = glam::DVec3::splat(f64::INFINITY);
        let mut max = glam::DVec3::splat(f64::NEG_INFINITY);
        for &id in &scene.selection {
            let Some(obj) = scene.get(id) else {
                continue;
            };
            let Some(bb) = obj.bounding_box else {
                continue;
            };
            let world = scene.world_matrix(id).unwrap_or(glam::DMat4::IDENTITY);
            let wbb = transform_aabb_corners(bb, world);
            min = min.min(wbb.min);
            max = max.max(wbb.max);
            any = true;
        }
        any.then_some(Aabb { min, max })
    }

    /// Create / replace stock as an explicit **AABB solid** (no mesh occupancy).
    ///
    /// Prefer [`Self::set_stock_from_selection`] when workpiece meshes are available.
    pub fn set_stock_from_aabb(
        &mut self,
        scene: &mut Scene,
        aabb: Aabb,
        margin: f64,
    ) -> Result<CadObjectId, SceneError> {
        // Explicit AABB path — only set fallback reason if not already explained
        // by a failed mesh attempt in `set_stock_from_selection`.
        if self.stock_aabb_fallback_reason.is_none() {
            self.stock_aabb_fallback_reason = Some(t!("session.stock_explicit_aabb").into());
        }
        let stock = StockBox::from_aabb(aabb, margin);
        self.install_stock(scene, stock)
    }

    /// World vertices of every workpiece mesh (bodies and face patches) —
    /// for the radius of a round stock.
    /// A body that cannot be meshed counts by the corners of its box.
    pub fn workpiece_vertices_world(&self, scene: &Scene) -> Vec<glam::DVec3> {
        let mut out = Vec::new();
        for obj in &scene.objects {
            if !Self::is_stock_source_kind(obj.kind) {
                continue;
            }
            let mesh = match self.body_mesh(scene, obj.id) {
                Ok(Some(m)) => m,
                Ok(None) => continue,
                Err(_) => {
                    out.extend(world_aabb_of(scene, obj.id).iter().flat_map(|b| (0..8).map(|i| DVec3::new([b.min.x, b.max.x][i & 1], [b.min.y, b.max.y][i >> 1 & 1], [b.min.z, b.max.z][i >> 2]))));
                    continue;
                }
            };
            let world = scene.world_matrix(obj.id).unwrap_or(glam::DMat4::IDENTITY);
            out.extend(mesh.vertices.iter().map(|v| world.transform_point3(*v)));
        }
        out
    }

    /// Rohteil-Dialog: build the stock for the workpiece envelope `part`
    /// from `spec` (rectangular / round, allowances / exact) and install it.
    pub fn set_stock_from_spec(
        &mut self,
        scene: &mut Scene,
        part: Aabb,
        spec: &crate::cam::stock_spec::StockSpec,
    ) -> Result<CadObjectId, String> {
        let verts = self.workpiece_vertices_world(scene);
        // Round stock along the rotary axis when the part is clamped on it,
        // and centred on that axis (not on the box of the part's mesh).
        let mut part = part;
        if let Some(m) = self.rotary_mount.filter(|_| spec.form == crate::cam::stock_spec::StockForm::Round) {
            let (k, c) = (spec.resolved_axis(&part, Some(m.axis)), m.jaw_end());
            if m.axis[k].abs() > 1.0 - 1e-9 {
                for i in (0..3).filter(|i| *i != k) {
                    let half = (part.max[i] - c[i]).max(c[i] - part.min[i]);
                    (part.min[i], part.max[i]) = (c[i] - half, c[i] + half);
                }
            }
        }
        let stock = spec.build_ex(&part, &verts, self.rotary_mount.map(|m| m.axis))?;
        let id = self.set_stock_box(scene, stock).map_err(|e| e.to_string())?;
        // Built as asked, not a fallback.
        self.stock_aabb_fallback_reason = None;
        Ok(id)
    }

    /// Install a pre-built stock solid (Occupancy / OrientedBox / Aabb) into the session.
    pub fn set_stock_box(
        &mut self,
        scene: &mut Scene,
        stock: StockBox,
    ) -> Result<CadObjectId, SceneError> {
        if stock.is_occupancy()
            || matches!(
                stock.shape,
                crate::cam::stock::StockShape::OrientedBox { .. }
            )
        {
            self.stock_aabb_fallback_reason = None;
        }
        self.bump_session_derivation_only();
        self.pocket_diagnoses.clear();
        self.pocket_export_ok.clear();
        self.install_stock(scene, stock)
    }

    pub fn clear_stock(&mut self, scene: &mut Scene) {
        self.bump_session_derivation_only();
        self.pocket_diagnoses.clear();
        self.pocket_export_ok.clear();
        self.heightfield_frame = None;
        self.stock_aabb_fallback_reason = None;
        self.last_occupancy_report = None;
        if let Some(id) = self.stock_object.take() {
            let _ = scene.remove(id);
        }
        self.stock = None;
        self.plate = None;
        self.clamping.clear();
        self.heightfield = None;
        self.occupancy = None;
        self.invalidate_octree();
        self.heightfield_progress_cached = -1.0;
        self.clear_remaining_mesh(scene);
        // Keep the T-slot table; only drop fixtures. Re-home table to the default pose.
        self.drop_fixtures(scene);
        let _ = self.add_machine_table(scene);
    }

    pub fn clear_machine(&mut self, scene: &mut Scene) {
        self.drop_table(scene);
        self.change_plate(None);
        self.sync_plate(scene);
        self.drop_fixtures(scene);
        // Without the table the chuck goes too.
        self.sync_chuck_object(scene);
    }

    pub fn plate(&self) -> Option<crate::cam::sacrificial_plate::SacrificialPlate> {
        self.plate
    }

    /// Insert / change / remove the sacrificial plate: plate and table follow,
    /// through features are extended on the next path generation.
    pub fn set_plate(
        &mut self,
        scene: &mut Scene,
        plate: Option<crate::cam::sacrificial_plate::SacrificialPlate>,
    ) -> Result<(), String> {
        if plate.is_some() && self.stock.is_none() {
            return Err(t!("session.plate_needs_stock").into());
        }
        if let Some(p) = plate {
            let min = 2.0;
            if !(p.thickness.is_finite() && p.thickness >= min && p.margin.is_finite()) {
                return Err(t!("session.plate_min_thickness", min = format!("{min:.0}")));
            }
        }
        self.change_plate(plate);
        self.clear_collision_diagnostic();
        // Jaws keep their place, their foot follows the table.
        self.refresh_fixtures(scene)?;
        self.add_machine_table(scene).map(|_| ())
    }

    /// A fixture and the plate claim the same space: cannot be set up.
    pub fn plate_fixture_conflict(&self, scene: &Scene) -> Option<String> {
        const TOL: f64 = 0.01;
        let p = self.plate?.aabb(self.stock.as_ref()?);
        self.fixture_ids(scene).iter().enumerate().find_map(|(i, oid)| {
            let f = world_aabb_of(scene, *oid)?;
            let overlap = f.max.min(p.max) - f.min.max(p.min);
            (overlap.min_element() > TOL).then(|| {
                t!(
                    "session.plate_fixture_overlap",
                    n = i + 1,
                    x = format!("{:.1}", overlap.x),
                    y = format!("{:.1}", overlap.y),
                    z = format!("{:.1}", overlap.z)
                )
            })
        })
    }

    /// The plate lowers the table; the work envelope sits on it.
    fn change_plate(&mut self, plate: Option<crate::cam::sacrificial_plate::SacrificialPlate>) {
        self.plate = plate;
        // The table (and the envelope floor on it) moves down by the plate.
        self.sync_work_envelope();
    }

    /// Operations whose cutting reaches the stock underside (plan order).
    pub fn ops_reaching_underside(&self, engine: &CamEngine) -> Vec<String> {
        engine
            .operations
            .iter()
            .filter(|o| {
                o.enabled
                    && (self.reaches_underside(o)
                        || o.strategy_notes.iter().any(|n| crate::i18n::contains_key(n, NEEDS_PLATE)))
            })
            .map(|o| o.name.clone())
            .collect()
    }

    /// Operations that end at the part's underside while stock is left below it:
    /// they do not get through. Returns (names, allowance below [mm]).
    pub fn ops_stopped_by_bottom_stock(
        &self,
        engine: &CamEngine,
        scene: &Scene,
    ) -> Option<(Vec<String>, f64)> {
        use crate::cam::sacrificial_plate::REACH_TOL_MM;
        let stock = self.stock.as_ref()?;
        let part = Self::workpiece_world_aabb(scene)?;
        let left = part.min.z - stock.aabb.min.z;
        if left <= REACH_TOL_MM {
            return None;
        }
        let names: Vec<String> = engine
            .operations
            .iter()
            .filter(|o| o.enabled && o.approach.normalize_or_zero().z > 0.999_999)
            .filter(|o| {
                o.toolpath_id
                    .and_then(|t| self.toolpaths.get(&t))
                    .is_some_and(|p| {
                        let low = p
                            .points
                            .iter()
                            .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed)
                            .map(|p| p.position.z)
                            .fold(f64::INFINITY, f64::min);
                        low <= part.min.z + REACH_TOL_MM && low > stock.aabb.min.z + REACH_TOL_MM
                    })
                    // Through pocket / slot, with or without a path.
                    || engine.features.iter().any(|f| {
                        use crate::cam::feature::FeatureKind as K;
                        f.id == o.feature_id
                            && matches!(f.kind, K::Pocket | K::Slot)
                            && f.orientation.z.abs() > 0.999_999
                            && (f.position.z - part.min.z).abs() <= REACH_TOL_MM
                    })
            })
            .map(|o| o.name.clone())
            .collect();
        (!names.is_empty()).then_some((names, left))
    }

    /// Stock without allowance below; everything on the table follows.
    pub fn flush_stock_bottom(&mut self, scene: &mut Scene) -> Result<(), String> {
        let part = Self::workpiece_world_aabb(scene).ok_or(t!("session.no_part"))?;
        let mut stock = self.stock.clone().ok_or(t!("session.no_stock"))?;
        if !matches!(stock.shape, crate::cam::stock::StockShape::Aabb) {
            return Err(t!("session.box_stock_only").into());
        }
        stock.aabb.min.z = part.min.z;
        stock.bottom_flush = true;
        self.set_stock_box(scene, stock).map_err(|e| e.to_string())?;
        self.refresh_fixtures(scene)
    }

    /// Rebuild the jaws for the current stock / plate, keeping their placement.
    fn refresh_fixtures(&mut self, scene: &mut Scene) -> Result<(), String> {
        if self.fixture_objects.is_empty() {
            return Ok(());
        }
        let placed: Vec<_> = self
            .fixture_objects
            .iter()
            .map(|id| scene.get(*id).map(|o| o.transform))
            .collect();
        self.add_fixtures(scene)?;
        for (oid, t) in self.fixture_objects.clone().into_iter().zip(placed) {
            if let Some(t) = t {
                scene.set_transform(oid, t).map_err(|e| e.to_string())?;
            }
        }
        Ok(())
    }

    fn reaches_underside(&self, op: &crate::cam::operations::CamOperation) -> bool {
        let path = op.toolpath_id.and_then(|t| self.toolpaths.get(&t));
        self.stock.as_ref().zip(path).is_some_and(|(stock, p)| {
            crate::cam::sacrificial_plate::reaches_underside(
                stock,
                p,
                op.approach.normalize_or_zero(),
            )
        })
    }

    /// With a plate: extend a through drilling / outer contour that ends at the
    /// stock underside. `Err` when the tool is too short for it.
    fn extend_into_plate(
        &self,
        job: &mut crate::cam::toolpath_job::ToolpathJobSpec,
    ) -> Result<(), String> {
        use crate::cam::feature::FeatureKind;
        use crate::cam::operations::OperationKind as K;
        use crate::cam::sacrificial_plate as sp;
        let Some(stock) = self.stock.as_ref() else {
            return Ok(());
        };
        // Pocket / slot open at the underside (floor-origin frame).
        if matches!(job.operation_kind, K::PocketMilling | K::SlotMilling) {
            let frame = crate::cam::toolpath_gen::cut_frame_for_job(job);
            if frame.z.dot(DVec3::Z) < 0.999_999
                || (frame.origin.z - stock.aabb.min.z).abs() > sp::REACH_TOL_MM
            {
                return Ok(());
            }
            if self.plate.is_none() {
                return Err(t!("session.needs_plate_through", note = crate::i18n::tr(NEEDS_PLATE)));
            }
            let d = frame.origin.z - stock.aabb.min.z + sp::BREAK_THROUGH_MM;
            let down = DVec3::new(0.0, 0.0, -d);
            let depth = job.depth.max(job.feature.depth) + d;
            if job.tool.reach_depth() + 1e-6 < depth {
                return Err(t!(
                    "session.plate_breakthrough_reach",
                    need = format!("{depth:.2}"),
                    usable = format!("{:.2}", job.tool.reach_depth()),
                    tool = job.tool.name
                ));
            }
            job.feature.position += down;
            for p in job
                .feature
                .boundary_polyline
                .iter_mut()
                .chain(job.feature.inner_boundary_polylines.iter_mut().flatten())
            {
                *p += down;
            }
            job.feature.depth += d;
            job.depth = depth;
            return Ok(());
        }
        // A through hole ending above the underside (stock below the part):
        // the drill's point and a break-through below its bottom face, so the
        // full Ø comes out (its tip on the face left a cone ring), at most
        // down to the underside. At the underside itself only a plate allows
        // more (below).
        if job.operation_kind == K::Drilling
            && !job.helix_bore
            && job.feature.kind == FeatureKind::Hole
            && job.feature.hole_kind == crate::cam::feature::HoleKind::Through
        {
            let frame = crate::cam::toolpath_gen::cut_frame_for_job(job);
            if frame.z.dot(DVec3::Z) > 0.999_999 {
                let depth = job
                    .feature
                    .hole_steps
                    .iter()
                    .map(|s| s.depth.abs())
                    .fold(if job.depth > 1e-6 { job.depth } else { job.feature.depth }, f64::max);
                let room = frame.origin.z - depth - stock.aabb.min.z;
                if room > sp::REACH_TOL_MM {
                    // As far as the drill reaches (a short drill keeps the
                    // depth it had; the rest check shows the ring then).
                    let extra = sp::allowed_depth(&job.tool).min(room).min(job.tool.usable_depth() - depth);
                    if extra > 0.0 {
                        job.depth = depth + extra;
                    }
                    return Ok(());
                }
            }
        }
        if self.plate.is_none() {
            return Ok(());
        }
        let face_origin = match job.operation_kind {
            K::Drilling => true,
            K::ContourMilling => {
                !matches!(job.feature.kind, FeatureKind::Pocket | FeatureKind::Slot)
            }
            _ => false,
        };
        let frame = crate::cam::toolpath_gen::cut_frame_for_job(job);
        if !face_origin || frame.z.dot(DVec3::Z) < 0.999_999 {
            return Ok(());
        }
        let mut depth = if job.depth > 1e-6 { job.depth } else { job.feature.depth };
        if job.operation_kind == K::Drilling {
            depth = job
                .feature
                .hole_steps
                .iter()
                .map(|s| s.depth.abs())
                .fold(depth, f64::max);
        }
        if (frame.origin.z - depth - stock.aabb.min.z).abs() > sp::REACH_TOL_MM {
            return Ok(());
        }
        // Ends exactly at the allowed depth below the underside.
        let extra = if job.operation_kind == K::Drilling && !job.helix_bore {
            sp::allowed_depth(&job.tool)
        } else {
            sp::BREAK_THROUGH_MM
        };
        let extended = frame.origin.z - stock.aabb.min.z + extra;
        let reach = if job.operation_kind == K::Drilling && !job.helix_bore {
            job.tool.usable_depth()
        } else {
            job.tool.reach_depth()
        };
        if reach + 1e-6 < extended {
            return Err(t!(
                "session.plate_breakthrough_reach",
                need = format!("{extended:.2}"),
                usable = format!("{reach:.2}"),
                tool = job.tool.name
            ));
        }
        job.depth = extended;
        Ok(())
    }

    /// Size of the machine table as entered; one that cannot be (a damaged
    /// file) counts as the shipped table's.
    pub fn table_size(&self) -> DVec3 {
        let s = self.tool_library.machine.table_size;
        if s.iter().all(|v| v.is_finite() && *v > 0.0) { DVec3::from(s) } else { DVec3::from(crate::cam::machine::default_table_size()) }
    }

    /// Middle of the table's top (scene): parts are laid there, the chuck is
    /// measured from it. The plasma cutter has no table: its zero.
    pub fn table_top(&self) -> DVec3 {
        if self.is_plasma() || !self.table_at_zero {
            return DVec3::ZERO;
        }
        let s = self.table_size();
        DVec3::new(0.5 * s.x, 0.5 * s.y, s.z)
    }

    /// Table pose: fixed, its front left corner and its underside in the
    /// machine zero (X0 Y0 Z0, 2026-12-21). The stock is
    /// laid onto it (onto the plate when there is one), never the table
    /// moved to the stock — see `AppState::seat_on_table`.
    pub fn table_aabb(&self) -> Aabb {
        #[cfg(test)]
        if self.test_table_under_stock && self.rotary_mount.is_none() {
            let mut bb = crate::cam::machine::machine_table_aabb(self.stock.as_ref());
            let t = self.plate.map_or(0.0, |p| p.thickness);
            bb.min.z -= t;
            bb.max.z -= t;
            return bb;
        }
        if self.table_at_zero {
            crate::cam::machine::table_aabb_at_zero(self.table_size())
        } else {
            crate::cam::machine::table_aabb_of(self.table_size())
        }
    }

    /// Where the stock's underside belongs: the table top, or the top
    /// of the sacrificial plate lying on it.
    pub fn stock_floor_z(&self) -> f64 {
        self.table_top().z + self.plate.map_or(0.0, |p| p.thickness)
    }

    /// How far `tool` may cut below the stock without a finding [mm]: the
    /// plasma arc through the sheet, a mill into the sacrificial plate;
    /// `None` = not at all.
    fn allowed_through(&self, tool: &CuttingToolSpec) -> Option<f64> {
        if tool.kind == crate::cam::tool::ToolKind::PlasmaTorch {
            return Some(crate::cam::plasma::THROUGH_MM);
        }
        self.plate.map(|_| crate::cam::sacrificial_plate::allowed_depth(tool))
    }

    /// The copies of the part on the plasma sheet: the part's bodies drawn
    /// again at `offsets` (display only — no body of the CAM, no feature).
    pub fn sync_part_copies(&mut self, scene: &mut Scene, offsets: &[glam::DVec2]) {
        for oid in std::mem::take(&mut self.part_copy_objects) {
            let _ = scene.remove(oid);
        }
        let parts: Vec<(CadObjectId, MeshId, Option<Aabb>, Option<crate::scene::object_id::MaterialId>, String)> = scene
            .objects
            .iter()
            .filter(|o| matches!(o.kind, ObjectKind::Solid | ObjectKind::Part | ObjectKind::Workpiece) && o.is_part() && o.cad_body_id.is_some())
            .filter_map(|o| Some((o.id, o.mesh_id?, o.bounding_box, o.material_id, o.name.clone())))
            .collect();
        for (i, d) in offsets.iter().enumerate() {
            for (pid, mesh, bb, material, name) in &parts {
                let Some(world) = scene.world_transform(*pid) else { continue };
                let shift = crate::scene::transform::Transform3::from_trs(
                    dvec3(d.x, d.y, 0.0),
                    glam::DQuat::IDENTITY,
                    glam::DVec3::ONE,
                );
                let oid = Self::alloc_scene_id(scene);
                let mut obj = SceneObject::new(oid, t!("session.part_copy", name = name.clone(), n = i + 2), ObjectKind::MachiningResult)
                    .with_mesh(*mesh)
                    .with_bounds(*bb);
                if let Some(m) = material {
                    obj = obj.with_material(*m);
                }
                obj.transform = shift.mul(&world);
                if scene.add(obj).is_ok() {
                    self.part_copy_objects.push(oid);
                }
            }
        }
    }

    /// A copy of the part on the plasma sheet (drawn only).
    pub fn is_part_copy(&self, id: CadObjectId) -> bool {
        self.part_copy_objects.contains(&id)
    }

    /// The machine is a plasma cutter (torch, no table shown).
    pub fn is_plasma(&self) -> bool {
        self.tool_library.machine.process == crate::cam::plasma::MachineProcess::Plasma
    }

    /// The table the collision checks see: none on a plasma cutter (it has
    /// no table here; the arc leaves the sheet downwards), else the machine
    /// table, shown or not (visibility never changes a check).
    fn checked_table_object(&self) -> Option<CadObjectId> {
        self.machine_table_object.filter(|_| !self.is_plasma())
    }

    /// The T-slot table is shown: switched on, and the machine mills (a
    /// plasma cutter shows no table — it only made the view restless).
    /// Where a part is centred in XY: the table middle, or the machine zero
    /// on the plasma cutter (it has no table).
    pub fn placement_centre(&self) -> DVec3 {
        if self.is_plasma() {
            DVec3::ZERO
        } else {
            self.table_top()
        }
    }

    pub(crate) fn table_shown(&self) -> bool {
        self.show_machine_table && !self.is_plasma()
    }

    /// The chuck of the rotary axis is shown whenever the machine data have
    /// one — milling or plasma, with the table plate hidden too (it is not
    /// part of the plate).
    pub(crate) fn chuck_shown(&self) -> bool {
        true
    }

    /// Redraw the machine table when it is in the scene (process changed:
    /// shown or hidden).
    pub fn refresh_machine_table(&mut self, scene: &mut Scene) {
        if self.machine_table_object.is_some_and(|oid| scene.get(oid).is_some()) {
            let _ = self.add_machine_table(scene);
        }
    }

    /// Plate object in the scene follows the stock.
    fn sync_plate(&mut self, scene: &mut Scene) {
        if let Some(oid) = self.plate_object.take() {
            let _ = scene.remove(oid);
        }
        if let Some(mid) = self.plate_mesh_id.take() {
            scene.render_meshes.remove(&mid);
            self.machine_mesh_gpu_dirty = true;
        }
        let (Some(plate), Some(stock)) = (self.plate, self.stock.as_ref()) else {
            return;
        };
        let bb = plate.aabb(stock);
        let mesh_id = MeshId(9_300_000 + self.ids.next());
        scene.render_meshes.insert(mesh_id, box_mesh(mesh_id, &bb));
        let oid = Self::alloc_scene_id(scene);
        let name = t!("session.plate_name", t = format!("{:.1}", plate.thickness));
        let added = scene.add(
            SceneObject::new(oid, name, ObjectKind::Fixture)
                .with_mesh(mesh_id)
                .with_bounds(Some(bb))
                .with_material(Scene::default_material_for(ObjectKind::Fixture)),
        );
        if added.is_ok() {
            self.plate_object = Some(oid);
        }
        self.plate_mesh_id = Some(mesh_id);
        self.machine_mesh_gpu_dirty = true;
    }

    /// Place / refresh machine table from its model in the `fixtures` folder
    /// (without one: a plain plate of its size).
    /// Works without Rohteil (origin pose); with Rohteil the top sits under the stock.
    /// The machine table, and with it the chuck of the rotary axis (machine
    /// parts, accepted 2026-12-06).
    pub fn add_machine_table(&mut self, scene: &mut Scene) -> Result<CadObjectId, String> {
        let oid = self.add_table_object(scene)?;
        self.sync_chuck_object(scene);
        Ok(oid)
    }

    fn add_table_object(&mut self, scene: &mut Scene) -> Result<CadObjectId, String> {
        scene.ensure_default_materials();
        self.sync_plate(scene);
        let bb = self.table_aabb();
        let mesh_id = self
            .machine_table_mesh_id
            .unwrap_or_else(|| MeshId(9_100_000 + self.ids.next()));
        self.machine_table_mesh_id = Some(mesh_id);
        // Stale object id after scene replace — drop and recreate.
        if let Some(oid) = self.machine_table_object {
            if scene.get(oid).is_none() {
                self.machine_table_object = None;
            }
        }
        let mesh = match crate::cam::machine::table_step_path(&self.tool_library.machine.table_step) {
            Some(p) => crate::cam::machine::table_mesh_at(&p, mesh_id, &bb).unwrap_or_else(|e| {
                eprintln!("cam-develop: {e}");
                box_mesh(mesh_id, &bb)
            }),
            None => box_mesh(mesh_id, &bb),
        };
        scene.render_meshes.insert(mesh_id, mesh);
        self.machine_mesh_gpu_dirty = true;

        if let Some(oid) = self.machine_table_object {
            if let Some(obj) = scene.get_mut(oid) {
                obj.name = t!("session.table").into();
                obj.mesh_id = Some(mesh_id);
                obj.bounding_box = Some(bb);
                obj.visible = self.table_shown();
                obj.material_id = Some(Scene::default_material_for(ObjectKind::MachineTable));
                return Ok(oid);
            }
            self.machine_table_object = None;
        }

        let oid = Self::alloc_scene_id(scene);
        scene
            .add(
                SceneObject::new(oid, t!("session.table"), ObjectKind::MachineTable)
                    .with_mesh(mesh_id)
                    .with_bounds(Some(bb))
                    .with_material(Scene::default_material_for(ObjectKind::MachineTable)),
            )
            .map_err(|e| e.to_string())?;
        if let Some(obj) = scene.get_mut(oid) {
            obj.visible = self.table_shown();
        }
        self.machine_table_object = Some(oid);
        Ok(oid)
    }

    /// Digest of the clamping of `setup`: setup, stock and every fixture where
    /// it stands now. `None` when a fixture has no geometry or there is no stock.
    fn clamping_digest(
        &self,
        setup: Option<&crate::cam::setup::CamSetup>,
        scene: &Scene,
    ) -> Option<String> {
        use crate::cam::confirmation::mm;
        let mut t = setup.map_or("0".into(), |s| format!("{}|{}", s.id.0, s.name));
        let axis = setup.map_or(DVec3::Z, |s| s.tool_axis());
        let mut push = |v: DVec3| {
            for c in [v.x, v.y, v.z] {
                // +0.0 merges the two zeros.
                t.push('|');
                t.push_str(&mm((c * 1e6).round() / 1e6 + 0.0));
            }
        };
        push(axis);
        let s = self.stock.as_ref()?;
        push(s.aabb.min);
        push(s.aabb.max);
        for oid in &self.fixture_ids(scene) {
            let bb = world_aabb_of(scene, *oid)?;
            push(bb.min);
            push(bb.max);
        }
        if let Some(p) = self.plate {
            push(DVec3::new(p.thickness, p.margin, -1.0));
        }
        Some(crate::cam::confirmation::digest_of("clamping", &t))
    }

    /// User confirms the clamping of `setup` as it stands now: the fixtures
    /// shown, or — when there are none — that nothing but the table is in reach.
    pub fn confirm_clamping(
        &mut self,
        setup: Option<&crate::cam::setup::CamSetup>,
        scene: &Scene,
    ) -> Result<(), String> {
        if let Some(why) = self.plate_fixture_conflict(scene) {
            return Err(why);
        }
        let digest = self
            .clamping_digest(setup, scene)
            .ok_or(t!("session.clamping_incomplete"))?;
        self.clamping.insert(
            setup.map_or(0, |s| s.id.0),
            crate::cam::confirmation::ClampingConfirmation {
                no_fixtures: self.fixture_ids(scene).is_empty(),
                confirmation: crate::cam::confirmation::Confirmation::now(digest),
            },
        );
        Ok(())
    }

    pub fn revoke_clamping(&mut self, setup: Option<&crate::cam::setup::CamSetup>) {
        self.clamping.remove(&setup.map_or(0, |s| s.id.0));
    }

    /// Date of a confirmation that still matches the current clamping.
    pub fn confirmed_clamping(
        &self,
        setup: Option<&crate::cam::setup::CamSetup>,
        scene: &Scene,
    ) -> Option<&str> {
        let c = self.clamping.get(&setup.map_or(0, |s| s.id.0))?;
        (c.no_fixtures == self.fixture_ids(scene).is_empty()
            && self.clamping_digest(setup, scene)? == c.confirmation.digest)
            .then_some(c.confirmation.date.as_str())
    }

    /// Place / refresh two fixture jaws on ±X of the stock.
    pub fn add_fixtures(&mut self, scene: &mut Scene) -> Result<(), String> {
        // Part on the rotary axis: chuck body and jaws (turning with it).
        let boxes: Vec<(Aabb, &'static str)> = match (self.rotary_mount, self.stock.clone()) {
            (Some(m), _) => {
                m.chuck.boxes(m.base, m.axis).to_vec()
            }
            (None, Some(stock)) => fixture_aabbs(&stock)
                .into_iter()
                .map(|(mut bb, name)| {
                    // The jaws stand on the table, beside the plate.
                    bb.min.z -= self.plate.map_or(0.0, |p| p.thickness);
                    (bb, name)
                })
                .collect(),
            (None, None) => return Err(t!("session.no_stock_create_first").into()),
        };
        scene.ensure_default_materials();

        self.drop_fixtures(scene);

        // Part on the rotary axis: the chuck is shown as a machine part
        // (`sync_chuck_object`); its boxes here are collision geometry only.
        let mounted = self.rotary_mount.is_some();
        // The vise jaw model of the fixtures folder fitted into each box
        // (the first on −X); without it a plain box (2026-12-18).
        let jaw = if mounted { None } else { crate::cam::machine::jaw_mesh_template() };
        for (i, (bb, name)) in boxes.into_iter().enumerate() {
            let mesh = (!mounted).then(|| {
                let id = MeshId(9_200_000 + self.ids.next());
                match jaw.clone() {
                    Some(mut m) => {
                        crate::cam::machine::fit_jaw_mesh(&mut m, &bb, i == 0);
                        m.id = id;
                        m
                    }
                    None => box_mesh(id, &bb),
                }
            });
            let oid = Self::alloc_scene_id(scene);
            let mut obj = SceneObject::new(oid, name, ObjectKind::Fixture)
                .with_bounds(Some(bb))
                .with_material(Scene::default_material_for(ObjectKind::Fixture));
            if let Some(m) = mesh {
                let mesh_id = m.id;
                scene.render_meshes.insert(mesh_id, m);
                obj = obj.with_mesh(mesh_id);
                self.fixture_mesh_ids.push(mesh_id);
            }
            scene.add(obj).map_err(|e| e.to_string())?;
            if let Some(obj) = scene.get_mut(oid) {
                obj.visible = self.show_fixtures;
            }
            self.fixture_objects.push(oid);
            self.machine_mesh_gpu_dirty = true;
        }
        Ok(())
    }

    pub fn machine_table_mesh_id_public(&self) -> Option<MeshId> {
        self.machine_table_mesh_id
    }

    /// Mesh of the chuck (machine part), re-uploaded when it moves.
    pub fn chuck_mesh_id_public(&self) -> Option<MeshId> {
        self.chuck_mesh_id
    }

    /// The fixtures as the collision checks see them: the bodies as they are
    /// displayed — on the rotary axis the chuck with its jaws, else each jaw
    /// by its mesh; a fixture without a mesh by its box. Bodies are checked
    /// with their safety margin ([`crate::cam::collision::FixtureBody::margin`]).
    pub fn fixture_shapes(&self, scene: &Scene) -> Vec<crate::cam::collision::FixtureShape> {
        use crate::cam::collision::{FixtureBody, FixtureShape};
        use std::hash::{Hash, Hasher};
        // (object, mesh) of each displayed fixture body; boxes for the rest.
        let mut sources: Vec<(CadObjectId, Option<MeshId>)> = Vec::new();
        let chuck = self
            .rotary_mount
            .and(self.chuck_object)
            .and_then(|oid| scene.get(oid).and_then(|o| o.mesh_id).map(|m| (oid, m)))
            .filter(|(_, m)| scene.render_meshes.contains_key(m));
        match chuck {
            Some((oid, m)) => sources.push((oid, Some(m))),
            None => sources.extend(self.fixture_objects.iter().map(|oid| (*oid, scene.get(*oid).and_then(|o| o.mesh_id)))),
        }
        // Last (see `checked_approach_height`): the fixtures of the file.
        let of_file = scene.bodies_with_role(BodyRole::Fixture);
        sources.extend(of_file.iter().map(|oid| (*oid, scene.get(*oid).and_then(|o| o.mesh_id))));
        let mut h = std::collections::hash_map::DefaultHasher::new();
        // The jaws move, the chuck's first and last vertex do not.
        self.chuck_jaw_r.to_bits().hash(&mut h);
        for (oid, m) in &sources {
            (oid.0, *m).hash(&mut h);
            if let Some(mesh) = m.and_then(|m| scene.render_meshes.get(&m)) {
                mesh.vertices.len().hash(&mut h);
                for v in [mesh.vertices.first(), mesh.vertices.last()].into_iter().flatten() {
                    v.to_array().map(f64::to_bits).hash(&mut h);
                }
            }
            if let Some(w) = scene.world_matrix(*oid) {
                w.to_cols_array().map(f64::to_bits).hash(&mut h);
            }
            if let Some(bb) = scene.get(*oid).and_then(|o| o.bounding_box) {
                [bb.min.to_array(), bb.max.to_array()].map(|a| a.map(f64::to_bits)).hash(&mut h);
            }
        }
        let key = h.finish();
        let mut cache = self.fixture_shape_cache.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((k, shapes)) = cache.as_ref() {
            if *k == key {
                return shapes.clone();
            }
        }
        let shapes: Vec<FixtureShape> = sources
            .iter()
            .filter_map(|(oid, m)| {
                // A body of the file by its calculation mesh; one that cannot
                // be meshed by its box.
                let mesh = self.body_mesh(scene, *oid).ok().flatten();
                let body = m.zip(mesh).and_then(|(mid, mesh)| {
                    let world = scene.world_matrix(*oid).unwrap_or(glam::DMat4::IDENTITY);
                    // How far the mesh may be off the body: the generated box
                    // jaws are exact, the chuck (and anything else) is
                    // tessellated.
                    let deflection = if self.fixture_mesh_ids.contains(&mid) { 0.0 } else { crate::cam::machine::CHUCK_MESH_TOL_MM };
                    FixtureBody::from_mesh(&mesh.vertices, &mesh.indices, world, deflection)
                });
                match body {
                    Some(b) => Some(FixtureShape::Body(std::sync::Arc::new(b))),
                    None => world_aabb_of(scene, *oid).map(FixtureShape::Box),
                }
            })
            .collect();
        *cache = Some((key, shapes.clone()));
        shapes
    }

    pub fn fixture_mesh_ids_public(&self) -> &[MeshId] {
        &self.fixture_mesh_ids
    }

    /// Every fixture in the scene: the jaws (or the chuck's boxes) the program
    /// put there, then the bodies of the file with that role.
    pub fn fixture_ids(&self, scene: &Scene) -> Vec<CadObjectId> {
        self.fixture_objects.iter().copied().chain(scene.bodies_with_role(BodyRole::Fixture)).collect()
    }

    /// The jaws (or the chuck's boxes) the program put there.
    pub fn fixture_object_ids(&self) -> &[CadObjectId] {
        &self.fixture_objects
    }

    pub fn machine_table_object_id(&self) -> Option<CadObjectId> {
        self.machine_table_object
    }

    /// Phase 13.10: ExactKnown table BREP (visibility never changes a check);
    /// none on a plasma cutter.
    pub fn machine_table_cad_geometry(&self) -> Option<CadObstacleGeometry> {
        if self.is_plasma() {
            return None;
        }
        machine_table_cad(&self.table_aabb())
    }

    /// Phase 13.10: ExactKnown box BREPs for fixture AABBs (prismatic solids).
    pub fn fixture_cad_geometries(&self, fixture_bbs: &[Aabb]) -> Vec<CadObstacleGeometry> {
        fixture_bbs
            .iter()
            .enumerate()
            .filter_map(|(i, bb)| fixture_cad_from_aabb(bb, &format!("jaw_{i}")))
            .collect()
    }

    /// [`Self::fixture_cad_geometries`] of every fixture, in the order of
    /// [`Self::fixture_ids`]: bodies of the file by their own B-Rep, or by
    /// their box where it cannot be placed. The files live with the result.
    fn fixture_cads(&self, scene: &Scene, boxes: &[Aabb]) -> (Vec<CadObstacleGeometry>, Vec<tempfile::NamedTempFile>) {
        let mut out = self.fixture_cad_geometries(boxes);
        let mut files = Vec::new();
        let ids = self.fixture_ids(scene);
        if out.len() != ids.len() || boxes.len() != ids.len() {
            return (out, files);
        }
        for (k, id) in ids.iter().enumerate().skip(self.fixture_objects.len()) {
            let placed = scene.get(*id).and_then(|o| o.cad_body_id).and_then(|b| {
                let shape = self.part_compare.shapes.iter().find(|(x, _)| *x == b).map(|(_, h)| h).filter(|h| h.is_present())?;
                let local = tempfile::Builder::new().prefix("cam_fixture_").suffix(".brep").tempfile().ok()?;
                std::fs::write(local.path(), shape.brep_bytes()).ok()?;
                let world = tempfile::Builder::new().prefix("cam_fixture_world_").suffix(".brep").tempfile().ok()?;
                let w = scene.world_matrix(*id)?;
                crate::cad::occt_cyl::write_transformed_brep(local.path(), world.path(), w).then_some(world)
            });
            if let Some(f) = placed {
                out[k].brep_path = f.path().to_path_buf();
                out[k].prismatic_aabb_solid = false;
                files.push(f);
            }
        }
        (out, files)
    }

    pub fn sync_machine_visibility(&mut self, scene: &mut Scene) {
        // Table shown or not: the envelope's Z follows.
        self.sync_work_envelope();
        if let Some(oid) = self.machine_table_object {
            let _ = scene.set_visible(oid, self.table_shown());
        }
        if let Some(oid) = self.chuck_object {
            let _ = scene.set_visible(oid, self.chuck_shown());
        }
        for &oid in &self.fixture_objects {
            let _ = scene.set_visible(oid, self.show_fixtures);
        }
    }

    /// Whether the rest material can be shown all round the rotary axis: the
    /// paths cut so far (the active one last) are all 4-axis simultaneous
    /// about one axis.
    fn radial_paths(&self) -> Option<(crate::cam::wrap::WrapAxis, Vec<ToolpathId>)> {
        let active = self.active_toolpath?;
        if self.is_plasma() || !self.remaining_mesh_from_rest3d {
            return None;
        }
        let mut ids = vec![active];
        if self.playback_cumulative {
            if let Some(end) = self.toolpath_playback_order.iter().position(|t| *t == active) {
                ids = self.toolpath_playback_order[..=end].iter().copied().filter(|t| self.toolpaths.contains_key(t)).collect();
            }
        }
        let axis = crate::cam::rest_radial::axis_of(self.toolpaths.get(&active)?)?;
        let same = |t: &ToolpathId| self.toolpaths.get(t).and_then(crate::cam::rest_radial::axis_of) == Some(axis);
        ids.iter().all(same).then_some((axis, ids))
    }

    fn radial_tool(&self, id: ToolpathId) -> crate::cam::rest_radial::RadialTool {
        crate::cam::rest_radial::RadialTool {
            radius: self.toolpath_tool_radius.get(&id).copied().unwrap_or(5.0),
            profile: self.toolpath_removal_profile.get(&id).copied().unwrap_or(RemovalProfile::FlatEnd),
        }
    }

    /// The path and its tool as they cut (a path made anew keeps its id).
    fn path_content(&self, id: ToolpathId) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        id.0.hash(&mut h);
        format!("{:?}", self.radial_tool(id)).hash(&mut h);
        for p in self.toolpaths.get(&id).into_iter().flat_map(|t| &t.points) {
            for v in p.position.to_array() {
                v.to_bits().hash(&mut h);
            }
            p.rotary_deg.map(f64::to_bits).hash(&mut h);
            (p.motion == crate::cam::toolpath::MotionType::Feed).hash(&mut h);
        }
        h.finish()
    }

    /// Bring the rest material all round to the playback position and its
    /// patches into `scene` under the mesh `mesh_id`. `None`: not to be shown
    /// that way; else whether something changed. `same_paths`: the paths are
    /// those of the last call (while playing).
    fn sync_radial(&mut self, scene: &mut Scene, mesh_id: MeshId, same_paths: bool) -> Option<bool> {
        use crate::cam::rest_radial as rr;
        let Some((axis, ids)) = self.radial_paths() else {
            self.drop_radial(scene);
            return None;
        };
        let stock = self.stock.as_ref()?;
        let cell = if self.rest_fine_display { rr::CELL_FINE_MM } else { rr::CELL_COARSE_MM };
        let progress = self.playback.progress.clamp(0.0, 1.0);
        let fits = self.radial.as_ref().is_some_and(|v| v.stock.0 == *stock && v.stock.1 == cell && v.rest.grid.axis == axis);
        if !fits {
            let Some(rest) = rr::RadialRest::from_stock(stock, axis, cell) else {
                self.drop_radial(scene);
                return None;
            };
            let stock = (stock.clone(), cell);
            self.drop_radial(scene);
            let n = rest.grid.patch_count();
            self.radial = Some(RadialView {
                base: std::sync::Arc::new(rest.clone()),
                rest,
                stock,
                done: Vec::new(),
                active: 0,
                progress: 0.0,
                part: None,
                shown_part: None,
                patches: (0..n).map(|_| MeshId(9_000_000 + self.ids.next())).collect(),
                touched: vec![true; n],
            });
        }
        let mut v = self.radial.take()?;
        let (&active, before) = ids.split_last()?;
        let keep = same_paths && fits && v.done.len() == before.len();
        let (done, content) = if keep {
            (v.done.clone(), v.active)
        } else {
            (before.iter().map(|t| self.path_content(*t)).collect::<Vec<_>>(), self.path_content(active))
        };
        if done != v.done || content != v.active || progress + 1e-12 < v.progress {
            if done != v.done {
                // On from the path before when it is the last one cut.
                let next = v.active != 0 && done.len() == v.done.len() + 1 && done.starts_with(&v.done) && done.last() == Some(&v.active);
                if next {
                    let last = before[before.len() - 1];
                    v.rest.carve(&self.toolpaths[&last], v.progress, 1.0, self.radial_tool(last), &mut v.touched);
                } else {
                    v.rest = rr::RadialRest::from_stock(&v.stock.0, axis, cell)?;
                    for t in before {
                        v.rest.carve(&self.toolpaths[t], 0.0, 1.0, self.radial_tool(*t), &mut v.touched);
                    }
                    v.touched.fill(true);
                }
                v.base = std::sync::Arc::new(v.rest.clone());
                v.done = done;
            } else {
                v.rest = (*v.base).clone();
                v.touched.fill(true);
            }
            v.active = content;
            v.progress = 0.0;
        }
        if progress > v.progress {
            v.rest.carve(&self.toolpaths[&active], v.progress, progress, self.radial_tool(active), &mut v.touched);
            v.progress = progress;
        }
        // The part to compare with.
        if self.rest_compare_colors {
            let found = compare_parts(scene, &self.part_compare);
            let key: RadialPartKey = found.iter().map(|p| (p.mesh, p.size.0, p.size.1, p.world.to_cols_array().map(f64::to_bits))).collect();
            if !found.is_empty() && v.part.as_ref().is_none_or(|(k, _)| *k != key) {
                let tris = compare_triangles(scene, &found);
                v.part = Some((key, std::sync::Arc::new(rr::RadialPart::from_triangles(&tris, &v.rest.grid))));
            }
            if found.is_empty() {
                v.part = None;
            }
        }
        let part = v.part.as_ref().filter(|_| self.rest_compare_colors);
        let shown = part.map(|(k, _)| k.clone());
        if shown != v.shown_part || scene.mesh_patches.get(&mesh_id) != Some(&v.patches) {
            v.touched.fill(true);
            v.shown_part = shown;
        }
        let which: Vec<(usize, MeshId)> = (0..v.touched.len()).filter(|n| v.touched[*n]).map(|n| (n, v.patches[n])).collect();
        let changed = !which.is_empty();
        if changed {
            let part = part.map(|(_, p)| p.as_ref());
            let meshes = rr::mesh_patches(&v.rest, &which, part, REST_COMPARE_TOL_MM);
            let caps = v.rest.caps_mesh(mesh_id, part, REST_COMPARE_TOL_MM);
            for (mesh, colors) in meshes.into_iter().chain([caps]) {
                match colors {
                    Some(c) => scene.mesh_colors.insert(mesh.id, c),
                    None => scene.mesh_colors.remove(&mesh.id),
                };
                scene.render_meshes.insert(mesh.id, mesh);
            }
            self.dirty_rest_patches.extend(which.iter().map(|w| w.1));
            scene.mesh_patches.insert(mesh_id, v.patches.clone());
            v.touched.fill(false);
        }
        self.radial = Some(v);
        Some(changed)
    }

    /// Back to the vertical rays: the patches go.
    fn drop_radial(&mut self, scene: &mut Scene) {
        if let Some(v) = self.radial.take() {
            for m in &v.patches {
                scene.render_meshes.remove(m);
                scene.mesh_colors.remove(m);
            }
            scene.mesh_patches.retain(|_, p| *p != v.patches);
            self.dirty_rest_patches.extend(v.patches);
            self.remaining_mesh_gpu_dirty = true;
        }
    }

    fn clear_remaining_mesh(&mut self, scene: &mut Scene) {
        self.drop_radial(scene);
        if let Some(id) = self.remaining_object.take() {
            let _ = scene.remove(id);
        }
        if let Some(mid) = self.remaining_mesh_id.take() {
            scene.render_meshes.remove(&mid);
            scene.mesh_colors.remove(&mid);
            self.remaining_mesh_gpu_dirty = true;
        }
    }

    /// Ensure height field matches stock + path + current progress.
    /// Returns `true` if the remaining-stock mesh was updated (GPU resync needed).
    ///
    /// While **playing**, stock remesh is skipped so the tool can animate in real time
    /// (full HF rebuild on long Prompt-10 paths blocked the UI). Abtrag updates on
    /// pause / scrub / seek.
    pub fn sync_heightfield(&mut self, scene: &mut Scene) -> bool {
        if self.stock.is_none() {
            self.heightfield = None;
            self.occupancy = None;
            self.invalidate_octree();
            self.clear_remaining_mesh(scene);
            return false;
        }
        if !self.show_remaining_mesh
            && !self.show_heightfield_wire
            && !self.show_occupancy
            && !self.show_octree
        {
            return false;
        }
        // Keep the cutter moving: no full rebuild while playing (≈ 1 s on long
        // plans). M43c: carve only the newly travelled part into a display copy.
        if self.playback.playing {
            return self.sync_live_rest(scene);
        }
        self.live_rest = None;
        // Synthetic Restmesh demos (`--demo-restmesh`) set RestVolume3D without a
        // toolpath. Do not wipe that carve via an empty HeightField rebuild.
        if self.active_toolpath.is_none()
            && self.toolpaths.is_empty()
            && self.rest3d.is_some()
            && self.remaining_mesh_from_rest3d
        {
            return false;
        }
        let progress = self.playback.progress;
        let needs_rebuild = self.heightfield.is_none()
            || (progress - self.heightfield_progress_cached).abs() > 1e-4
            || self.heightfield_path_cached != self.active_toolpath
            || self.heightfield_cumulative_cached != self.playback_cumulative;
        if needs_rebuild {
            self.rebuild_heightfield(false);
            if self.show_remaining_mesh {
                return self.push_remaining_mesh(scene);
            }
        }
        false
    }

    /// M43c — live removal while playing: carve the path stretch travelled
    /// since the last frame into a display copy of the rest volume and remesh
    /// at most every [`LIVE_REST_MESH_INTERVAL_MS`]. Returns `true` when the
    /// remaining-stock mesh changed.
    fn sync_live_rest(&mut self, scene: &mut Scene) -> bool {
        if !self.show_remaining_mesh
            || !self.remaining_mesh_from_rest3d
            || self.rest_material_stale
            || self.stock.is_none()
        {
            self.live_rest = None;
            return false;
        }
        let Some(active) = self.active_toolpath else {
            self.live_rest = None;
            return false;
        };
        let progress = self.playback.progress.clamp(0.0, 1.0);
        // The raster chosen for playback (never finer than at rest).
        let rays = self.live_rest_rays.max(1).min(self.rest3d.as_ref().map_or(usize::MAX, |v| v.display_rays_per_cell()));
        if let Some(l) = self.live_rest.as_mut() {
            // Coarser now: thinned in place; finer: built again below.
            if rays < l.vol.display_rays_per_cell() {
                l.vol = l.vol.with_display_rays(rays);
                l.dirty = true;
            }
        }
        let restart = match self.live_rest.as_ref() {
            None => true,
            Some(l) => {
                l.path != active
                    || l.cumulative != self.playback_cumulative
                    || progress + 1e-9 < l.progress
                    || l.vol.display_rays_per_cell() != rays
            }
        };
        if restart {
            // Base: the exact volume, when it belongs to this path and lies at or
            // before the current position; otherwise one exact rebuild here.
            let base_ok = self.rest3d.is_some()
                && self.heightfield_path_cached == Some(active)
                && self.heightfield_cumulative_cached == self.playback_cumulative
                && self.heightfield_progress_cached <= progress + 1e-9;
            if !base_ok {
                self.rebuild_heightfield(false);
            }
            // Coarse rays while playing (as chosen): the fine mesh (millions
            // of vertices) cannot be rebuilt and uploaded several times a
            // second; the pause shows the exact, fine one again.
            let Some(vol) = self.rest3d.as_ref().map(|v| v.with_display_rays(rays)) else {
                self.live_rest = None;
                return false;
            };
            self.live_rest = Some(LiveRest {
                vol,
                path: active,
                cumulative: self.playback_cumulative,
                progress: self.heightfield_progress_cached.min(progress),
                dirty: true,
                last_mesh: None,
                pending: None,
            });
        }
        let Some(path) = self.toolpaths.get(&active) else {
            return false;
        };
        let radius = self.toolpath_tool_radius.get(&active).copied().unwrap_or(5.0);
        let profile = self
            .toolpath_removal_profile
            .get(&active)
            .copied()
            .unwrap_or(RemovalProfile::FlatEnd);
        let axis = self
            .toolpath_frames
            .get(&active)
            .map(|f| f.z)
            .unwrap_or(DVec3::Z);
        let flute = self
            .toolpath_flute_length
            .get(&active)
            .copied()
            .unwrap_or_else(|| (radius * 4.0).max(8.0));
        let Some(live) = self.live_rest.as_mut() else {
            return false;
        };
        if progress > live.progress {
            live.vol
                .apply_toolpath_range(path, live.progress, progress, radius, axis, profile, flute);
            live.progress = progress;
            live.dirty = true;
        }
        let (Some(mesh_id), Some(oid)) = (self.remaining_mesh_id, self.remaining_object) else {
            return false;
        };
        // All round the rotary axis: only the patches the tool touched.
        let due = self.live_rest.as_ref().and_then(|l| l.last_mesh).is_none_or(|t| t.elapsed().as_secs_f64() * 1000.0 >= LIVE_RADIAL_MESH_INTERVAL_MS);
        if self.radial_paths().is_some() {
            if !due && !restart {
                return false;
            }
            if let Some(changed) = self.sync_radial(scene, mesh_id, !restart) {
                if let Some(l) = self.live_rest.as_mut() {
                    (l.last_mesh, l.pending) = (Some(Instant::now()), None);
                }
                if let Some(obj) = scene.get_mut(oid) {
                    obj.visible = true;
                }
                self.remaining_mesh_gpu_dirty |= changed;
                return changed;
            }
        } else if self.radial.is_some() {
            self.drop_radial(scene);
        }
        let Some(live) = self.live_rest.as_mut() else {
            return false;
        };
        // A mesh built in the background: shown when ready; until then the
        // tool moves on over the last one.
        let mut built = None;
        if let Some(rx) = live.pending.as_ref() {
            match rx.try_recv() {
                Ok(m) => {
                    live.pending = None;
                    built = Some(m);
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => return false,
                Err(std::sync::mpsc::TryRecvError::Disconnected) => live.pending = None,
            }
        }
        if built.is_none() {
            let due = live
                .last_mesh
                .is_none_or(|t| t.elapsed().as_secs_f64() * 1000.0 >= LIVE_REST_MESH_INTERVAL_MS);
            if !(live.dirty || restart) || !due {
                return false;
            }
            live.dirty = false;
            live.last_mesh = Some(Instant::now());
            // The volume shares its storage (`Arc`): the copy is cheap, the
            // carving goes on in `live.vol`.
            let vol = live.vol.clone();
            let part = if self.rest_compare_colors { rest_part_dexels(&vol, scene, &mut self.part_dexels, &self.part_compare) } else { None };
            let (tx, rx) = std::sync::mpsc::channel();
            let spawned = std::thread::Builder::new().name("rest-mesh".into()).spawn(move || {
                let _ = tx.send(build_rest_display_mesh(&vol, mesh_id, part.as_deref()));
            });
            match spawned {
                Ok(_) => {
                    live.pending = Some(rx);
                    return false;
                }
                // No thread: build here.
                Err(_) => built = Some(build_rest_display_mesh(&live.vol, mesh_id, None)),
            }
        }
        let Some((mesh, colors)) = built else {
            return false;
        };
        scene.render_meshes.insert(mesh_id, mesh);
        set_rest_colors(scene, Some(oid), mesh_id, colors);
        if let Some(obj) = scene.get_mut(oid) {
            obj.visible = true;
        }
        self.remaining_mesh_gpu_dirty = true;
        true
    }

    /// Playback runs on from the end of the active path: the live display
    /// copy, carved to the path's end, stays as the material the next path
    /// of the plan starts from — no exact rebuild of every path before it
    /// (seconds per switch on a turned part). False when there is no such
    /// copy (then the next path is built as usual).
    pub fn finish_live_rest(&mut self) -> bool {
        let Some(active) = self.active_toolpath else {
            return false;
        };
        let ok = self.playback_cumulative
            && self.live_rest.as_ref().is_some_and(|l| l.path == active && l.cumulative);
        let Some(path) = self.toolpaths.get(&active).filter(|_| ok) else {
            return false;
        };
        let radius = self.toolpath_tool_radius.get(&active).copied().unwrap_or(5.0);
        let profile = self.toolpath_removal_profile.get(&active).copied().unwrap_or(RemovalProfile::FlatEnd);
        let axis = self.toolpath_frames.get(&active).map(|f| f.z).unwrap_or(DVec3::Z);
        let flute = self.toolpath_flute_length.get(&active).copied().unwrap_or_else(|| (radius * 4.0).max(8.0));
        let Some(live) = self.live_rest.as_mut() else {
            return false;
        };
        if live.progress < 1.0 {
            live.vol.apply_toolpath_range(path, live.progress, 1.0, radius, axis, profile, flute);
            live.progress = 1.0;
            live.dirty = true;
        }
        true
    }

    /// After [`Self::finish_live_rest`] and the switch to the next path
    /// (active now): the live copy goes on from its start.
    pub fn continue_live_rest(&mut self) {
        let Some(active) = self.active_toolpath else {
            return;
        };
        if let Some(live) = self.live_rest.as_mut() {
            live.path = active;
            live.progress = 0.0;
            live.dirty = true;
        }
    }

    #[cfg(test)]
    /// M43c — progress up to which the live display copy is carved (tests).
    pub fn live_rest_progress(&self) -> Option<f64> {
        self.live_rest.as_ref().map(|l| l.progress)
    }

    #[cfg(test)]
    /// M43c — the live display copy (tests / diagnostics only).
    pub fn live_rest_volume(&self) -> Option<&RestVolume3D> {
        self.live_rest.as_ref().map(|l| &l.vol)
    }

    /// Material before the active path: virgin stock, in plan playback with
    /// the prior paths of the plan carved (same chain as `rebuild_heightfield`),
    /// in the active path's frame.
    pub fn field_before_active_path(&self) -> Option<HeightField> {
        let stock = self.stock.clone()?;
        let active = self.active_toolpath?;
        let res = self.plan_field_resolution();
        let step = (stock.size().x / res as f64).max(0.2);
        let fresh = |f: Option<CutFrame>| match f {
            Some(f) => HeightField::from_stock_in_frame(&stock, res, &f),
            None => HeightField::from_stock(&stock, res),
        };
        let mut hf: Option<HeightField> = None;
        let mut kept: Vec<HeightField> = Vec::new();
        if self.playback_cumulative {
            if let Some(end) = self.toolpath_playback_order.iter().position(|id| *id == active) {
                for tid in &self.toolpath_playback_order[..end] {
                    let Some(path) = self.toolpaths.get(tid) else { continue };
                    let frame = self.toolpath_frames.get(tid).copied();
                    let radius = self.toolpath_tool_radius.get(tid).copied().unwrap_or(5.0);
                    let profile =
                        self.toolpath_removal_profile.get(tid).copied().unwrap_or(RemovalProfile::FlatEnd);
                    let h = hf.get_or_insert_with(|| fresh(frame));
                    match frame {
                        Some(f) => {
                            if !h.frame_matches(&f) {
                                h.switch_frame(&stock, &f, res, &mut kept);
                            }
                            h.apply_toolpath_append_with_profile_ex(path, 1.0, radius, step, profile, Some(f.z));
                        }
                        // Framed → frameless is not remapped (as in playback).
                        None if h.frame.is_some() => break,
                        None => h.apply_toolpath_append_with_profile_ex(path, 1.0, radius, step, profile, None),
                    }
                }
            }
        }
        let frame = self.toolpath_frames.get(&active).copied();
        Some(match (hf, frame) {
            (Some(mut h), Some(f)) if !h.frame_matches(&f) => {
                h.switch_frame(&stock, &f, res, &mut kept);
                h
            }
            (Some(h), Some(_)) => h,
            (Some(h), None) if h.frame.is_none() => h,
            (_, f) => fresh(f),
        })
    }

    pub fn rebuild_heightfield(&mut self, force_new_grid: bool) {
        let Some(stock) = self.stock.clone() else {
            self.heightfield = None;
            self.rest3d = None;
            self.invalidate_rest_material_comparison();
            self.occupancy = None;
            self.invalidate_octree();
            return;
        };
        let progress = self.playback.progress.clamp(0.0, 1.0);
        let active = self.active_toolpath;
        let step = (stock.size().x / self.heightfield_resolution as f64).max(0.2);
        let mut hf_reset_ms = 0.0_f64;
        let mut hf_carve_ms = 0.0_f64;

        // Phase 9.3: cumulative plan playback reapplies prior paths with remap.
        let use_cumulative = self.playback_cumulative
            && active.is_some()
            && !self.toolpath_playback_order.is_empty();

        if use_cumulative {
            let active_id = active.unwrap();
            let end_idx = self
                .toolpath_playback_order
                .iter()
                .position(|id| *id == active_id)
                .unwrap_or(0);
            let mut built: Option<HeightField> = None;
            let mut kept: Vec<HeightField> = Vec::new();
            for (i, tid) in self.toolpath_playback_order[..=end_idx].iter().enumerate() {
                let Some(path) = self.toolpaths.get(tid).cloned() else {
                    continue;
                };
                let frame = self.toolpath_frames.get(tid).copied();
                let radius = self.toolpath_tool_radius.get(tid).copied().unwrap_or(5.0);
                let profile = self
                    .toolpath_removal_profile
                    .get(tid)
                    .copied()
                    .unwrap_or(RemovalProfile::FlatEnd);
                let prog = if i == end_idx { progress } else { 1.0 };
                match (&mut built, frame) {
                    (None, Some(f)) => {
                        let t0 = Instant::now();
                        let mut hf = HeightField::from_stock_in_frame(
                            &stock,
                            self.heightfield_resolution,
                            &f,
                        );
                        hf_reset_ms += t0.elapsed().as_secs_f64() * 1000.0;
                        let t1 = Instant::now();
                        hf.apply_toolpath_append_with_profile_ex(
                            &path,
                            prog,
                            radius,
                            step,
                            profile,
                            Some(f.z),
                        );
                        hf_carve_ms += t1.elapsed().as_secs_f64() * 1000.0;
                        self.heightfield_frame = Some(f);
                        built = Some(hf);
                    }
                    (None, None) => {
                        let t0 = Instant::now();
                        let mut hf = HeightField::from_stock(&stock, self.heightfield_resolution);
                        hf_reset_ms += t0.elapsed().as_secs_f64() * 1000.0;
                        let t1 = Instant::now();
                        hf.apply_toolpath_append_with_profile_ex(
                            &path, prog, radius, step, profile, None,
                        );
                        hf_carve_ms += t1.elapsed().as_secs_f64() * 1000.0;
                        self.heightfield_frame = None;
                        built = Some(hf);
                    }
                    (Some(hf), Some(f)) => {
                        if !hf.frame_matches(&f) {
                            let t0 = Instant::now();
                            hf.switch_frame(&stock, &f, self.heightfield_resolution, &mut kept);
                            hf_reset_ms += t0.elapsed().as_secs_f64() * 1000.0;
                        }
                        let t1 = Instant::now();
                        hf.apply_toolpath_append_with_profile_ex(
                            &path,
                            prog,
                            radius,
                            step,
                            profile,
                            Some(f.z),
                        );
                        hf_carve_ms += t1.elapsed().as_secs_f64() * 1000.0;
                        self.heightfield_frame = Some(f);
                    }
                    (Some(hf), None) => {
                        // Phase 9.4: framed → frameless is unsupported for cumulative
                        // remaining transfer. Refuse silent loss: keep prior framed
                        // field and skip this world-mode path in the cumulative chain.
                        if hf.frame.is_some() {
                            eprintln!(
                                "cam-develop: cumulative playback skips frameless path \
                                 after framed field (unsupported remap)"
                            );
                            break;
                        }
                        let t1 = Instant::now();
                        hf.apply_toolpath_append_with_profile_ex(
                            &path, prog, radius, step, profile, None,
                        );
                        hf_carve_ms += t1.elapsed().as_secs_f64() * 1000.0;
                        self.heightfield_frame = None;
                    }
                }
            }
            self.heightfield = built;
            self.heightfield_progress_cached = progress;
            self.heightfield_path_cached = active;
            self.heightfield_cumulative_cached = true;
            self.last_direct_hf_reset_ms = hf_reset_ms;
            self.last_direct_hf_carve_ms = hf_carve_ms;
            let _ = self.rebuild_rest3d_timed();
            let t_occ = Instant::now();
            self.rebuild_occupancy();
            self.last_direct_occupancy_ms = t_occ.elapsed().as_secs_f64() * 1000.0;
            self.sync_octree_after_occupancy_change();
            return;
        }

        // Single-path mode (Phase 9.2): virgin in active frame + active path only.
        if let Some(tid) = active {
            if let Some(f) = self.toolpath_frames.get(&tid).copied() {
                self.heightfield_frame = Some(f);
            }
        }
        let frame_mismatch = match (self.heightfield.as_ref(), self.heightfield_frame) {
            (Some(hf), Some(f)) => !hf.frame_matches(&f),
            (Some(hf), None) => hf.frame.is_some(),
            (None, _) => true,
        };
        if force_new_grid || self.heightfield.is_none() || frame_mismatch {
            let t0 = Instant::now();
            self.heightfield = Some(match self.heightfield_frame {
                Some(f) => {
                    HeightField::from_stock_in_frame(&stock, self.heightfield_resolution, &f)
                }
                None => HeightField::from_stock(&stock, self.heightfield_resolution),
            });
            hf_reset_ms += t0.elapsed().as_secs_f64() * 1000.0;
        }
        let (radius, profile) = if let Some(tid) = active {
            (
                self.toolpath_tool_radius.get(&tid).copied().unwrap_or(5.0),
                self.toolpath_removal_profile
                    .get(&tid)
                    .copied()
                    .unwrap_or(RemovalProfile::FlatEnd),
            )
        } else {
            self.active_tool_spec()
                .map(|t| (t.diameter * 0.5, RemovalProfile::from_tool(t)))
                .unwrap_or((5.0, RemovalProfile::FlatEnd))
        };
        let path = self.active_path().cloned();
        let axis = self.heightfield_frame.map(|f| f.z);
        if let (Some(hf), Some(path)) = (self.heightfield.as_mut(), path) {
            let t0 = Instant::now();
            hf.reset();
            hf_reset_ms += t0.elapsed().as_secs_f64() * 1000.0;
            let t1 = Instant::now();
            hf.apply_toolpath_append_with_profile_ex(&path, progress, radius, step, profile, axis);
            hf_carve_ms += t1.elapsed().as_secs_f64() * 1000.0;
            self.heightfield_progress_cached = progress;
        } else if let Some(hf) = self.heightfield.as_mut() {
            let t0 = Instant::now();
            hf.reset();
            hf_reset_ms += t0.elapsed().as_secs_f64() * 1000.0;
            self.heightfield_progress_cached = progress;
        }
        self.heightfield_path_cached = active;
        self.heightfield_cumulative_cached = false;
        self.last_direct_hf_reset_ms = hf_reset_ms;
        self.last_direct_hf_carve_ms = hf_carve_ms;
        let _ = self.rebuild_rest3d_timed();
        let t_occ = Instant::now();
        self.rebuild_occupancy();
        self.last_direct_occupancy_ms = t_occ.elapsed().as_secs_f64() * 1000.0;
        self.sync_octree_after_occupancy_change();
    }

    /// Phase 10.4 — load a synthetic RestVolume3D demo into the session (same pipeline as CAM).
    ///
    /// Creates stock + carved RestVolume3D and uploads Restmesh. No parallel simulator.
    pub fn load_synthetic_rest_demo(
        &mut self,
        scene: &mut Scene,
        kind: &str,
        cell_mm: f64,
    ) -> Result<String, String> {
        use crate::cam::stock::StockBox;
        use crate::geometry::bounding_box::Aabb;
        use glam::dvec3;

        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 20.0),
            },
            0.0,
        );
        self.stock = Some(stock.clone());
        self.rest3d_max_cell_mm = cell_mm;
        let mut vol = RestVolume3D::from_stock(&stock, cell_mm);
        let tip = dvec3(20.0, 20.0, 10.0);
        let r = 5.0_f64;
        let label = match kind {
            "flat" | "flatend" => {
                vol.carve_flat_cylinder(tip, DVec3::Z, r, 10.0);
                "FlatEnd-Zylinder"
            }
            "flat_axial" => {
                let tp = crate::cam::toolpath::Toolpath::new(
                    crate::scene::object_id::ToolpathId(9001),
                    "flat_axial",
                    vec![
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(20.0, 20.0, 16.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(20.0, 20.0, 6.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                    ],
                );
                vol.apply_toolpath_append(&tp, 1.0, r, DVec3::Z, RemovalProfile::FlatEnd, 10.0);
                "FlatEnd axial Sweep"
            }
            "flat_turn" => {
                let tp = crate::cam::toolpath::Toolpath::new(
                    crate::scene::object_id::ToolpathId(9002),
                    "flat_turn",
                    vec![
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(10.0, 20.0, 10.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(20.0, 20.0, 10.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(20.0, 30.0, 10.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                    ],
                );
                vol.apply_toolpath_append(&tp, 1.0, r, DVec3::Z, RemovalProfile::FlatEnd, 10.0);
                "FlatEnd Richtungswechsel"
            }
            "ball_hemi" => {
                vol.carve_ball_nose(tip, DVec3::Z, r, r);
                "BallNose Halbkugel"
            }
            "ball_flute" => {
                vol.carve_ball_nose(dvec3(20.0, 20.0, 5.0), DVec3::Z, r, 12.0);
                "BallNose Halbkugel+Flute"
            }
            "ball_turn" => {
                let tp = crate::cam::toolpath::Toolpath::new(
                    crate::scene::object_id::ToolpathId(9003),
                    "ball_turn",
                    vec![
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(14.0, 14.0, 8.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(20.0, 14.0, 8.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                        crate::cam::toolpath::ToolpathPoint::xyz(
                            dvec3(20.0, 26.0, 8.0),
                            crate::cam::toolpath::MotionType::Feed,
                        ),
                    ],
                );
                vol.apply_toolpath_append(&tp, 1.0, r, DVec3::Z, RemovalProfile::BallNose, 12.0);
                "BallNose Richtungswechsel"
            }
            other => {
                return Err(format!(
                    "unbekanntes Demo '{other}' (flat|flat_axial|flat_turn|ball_hemi|ball_flute|ball_turn)"
                ));
            }
        };
        let removed = vol.removed_volume_mm3();
        let carved = vol.carved_cells;
        self.rest3d = Some(vol);
        self.invalidate_rest_material_comparison();
        self.remaining_mesh_from_rest3d = true;
        self.show_remaining_mesh = true;
        let _ = self.push_remaining_mesh(scene);
        self.rebuild_occupancy();
        Ok(format!(
            "demo-restmesh {label} cell={cell_mm} carved={carved} removed={removed:.1}mm³"
        ))
    }

    /// Like [`Self::rebuild_rest3d`] but returns virgin / carve timing (Phase 12.1).
    /// On a stock an earlier clamping left: `path` touches no material that
    /// is still there — the stock's own fine columns (exact) where the plan's
    /// rest volume (coarser at walls, never less) still holds material.
    fn taken_stock_misses(&self, rest: Option<&RestVolume3D>, path: &Toolpath, tool: &CuttingToolSpec) -> bool {
        use crate::cam::stock::StockShape;
        let (Some(stock), Some(rest)) = (self.stock.as_ref(), rest) else { return false };
        let StockShape::Columns { bounds, nx, ny, .. } = &stock.shape else { return false };
        let cell = (bounds.size().x / *nx as f64).max(bounds.size().y / *ny as f64);
        crate::cam::stock::path_misses_columns(path, tool, cell, |x, y, lo, hi| {
            let (Some(s), Some(r)) = (stock.column_at(x, y), rest.dexel_ray_at(x, y)) else { return false };
            s.iter().any(|a| r.iter().any(|b| a[1].min(b[1]).min(hi) - a[0].max(b[0]).max(lo) > 1e-6))
        })
    }

    /// Cell of the fine balance grid around a pocket on a column stock [mm].
    const FINE_BALANCE_CELL_MM: f64 = 0.25;
    /// Most cells per axis of that grid.
    const FINE_BALANCE_MAX_CELLS: usize = 256;

    /// The material of a pocket on a stock an earlier clamping left, on a
    /// fine grid: the stock's columns over the pocket outline (and a tool's
    /// reach around it), from its floor up, less what this plan took before
    /// (`rest`'s rays). `None` on another stock or without an outline.
    fn fine_pocket_volume(&self, rest: &RestVolume3D, region: &crate::cam::pocket_strategy::PocketRegion) -> Option<RestVolume3D> {
        let stock = self.stock.as_ref()?;
        if !matches!(stock.shape, crate::cam::stock::StockShape::Columns { .. }) || region.outer_polyline.len() < 3 {
            return None;
        }
        let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
        for p in &region.outer_polyline {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        let floor = region.outer_polyline.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
        let area = Aabb { min: DVec3::new(lo.x - 1.0, lo.y - 1.0, floor - 1.0), max: DVec3::new(hi.x + 1.0, hi.y + 1.0, stock.aabb.max.z) };
        let crop = stock.columns_within(&area)?;
        let mut fine = RestVolume3D::from_stock_ex(&crop, Self::FINE_BALANCE_CELL_MM, Self::FINE_BALANCE_MAX_CELLS);
        for iz in 0..fine.nz {
            for iy in 0..fine.ny {
                for ix in 0..fine.nx {
                    if !fine.is_occupied(ix, iy, iz) {
                        continue;
                    }
                    let c = fine.cell_center(ix, iy, iz);
                    let kept = rest.dexel_ray_at(c.x, c.y).is_some_and(|r| r.iter().any(|iv| c.z >= iv[0] - 1e-9 && c.z <= iv[1] + 1e-9));
                    if !kept {
                        fine.set_occupied(ix, iy, iz, false);
                    }
                }
            }
        }
        Some(fine)
    }

    /// [`crate::cam::stock::trim_path_to_columns`] on the stock an earlier
    /// clamping left, less what this plan took before (`rest`); `false`
    /// when nothing of the path cuts. Unchanged without such a stock.
    fn trim_to_taken_stock(&self, rest: Option<&RestVolume3D>, path: &mut Toolpath, tool: &CuttingToolSpec) -> bool {
        use crate::cam::stock::StockShape;
        let (Some(stock), Some(rest)) = (self.stock.as_ref(), rest) else { return true };
        let StockShape::Columns { bounds, nx, ny, .. } = &stock.shape else { return true };
        let cell = (bounds.size().x / *nx as f64).max(bounds.size().y / *ny as f64);
        crate::cam::stock::trim_path_to_columns(path, tool, cell, |x, y, lo, hi| {
            let (Some(s), Some(r)) = (stock.column_at(x, y), rest.dexel_ray_at(x, y)) else { return false };
            s.iter().any(|a| r.iter().any(|b| a[1].min(b[1]).min(hi) - a[0].max(b[0]).max(lo) > 1e-6))
        })
    }

    /// Carve toolpath `tid` up to `prog` (0…1) into `vol`, with its tool.
    fn carve_path_into(&self, vol: &mut RestVolume3D, tid: ToolpathId, prog: f64) {
        let Some(path) = self.toolpaths.get(&tid) else {
            return;
        };
        let radius = self.toolpath_tool_radius.get(&tid).copied().unwrap_or(5.0);
        let profile = self.toolpath_removal_profile.get(&tid).copied().unwrap_or(RemovalProfile::FlatEnd);
        let axis = self.toolpath_frames.get(&tid).map(|f| f.z).unwrap_or(DVec3::Z);
        let flute = self.toolpath_flute_length.get(&tid).copied().unwrap_or_else(|| (radius * 4.0).max(8.0));
        vol.apply_toolpath_append(path, prog, radius, axis, profile, flute);
    }

    /// What is left of the stock after every path of the plan, in playback
    /// order (2026-12-23): the stock of the next clamping. Columns of the
    /// simulation's display rays, at most [`FINISHED_STOCK_COLUMNS`] of
    /// them: several rays make one column holding all their material
    /// (never less than is there).
    pub fn finished_stock(&self) -> Result<StockBox, String> {
        let stock = self.stock.as_ref().ok_or_else(|| t!("session.finished_no_stock").to_string())?;
        if self.rotary_mount.is_some() {
            return Err(t!("session.finished_rotary").into());
        }
        let order: Vec<ToolpathId> = self.toolpath_playback_order.iter().copied().filter(|t| self.toolpaths.contains_key(t)).collect();
        if order.is_empty() {
            return Err(t!("session.finished_no_paths").into());
        }
        // Only what the spindle cuts (2026-12-23): a path along a normal the
        // spindle cannot take is shown (limited, not exported), never
        // milled — its stock is still there for the next clamping.
        let max_tilt = crate::cam::machine_kinematics::MACHINE_PARALLEL_MAX_DEG.to_radians().cos();
        let cut = |t: &ToolpathId| self.toolpath_frames.get(t).is_none_or(|f| f.z.normalize_or_zero().dot(DVec3::Z) >= max_tilt);
        let mut vol = RestVolume3D::from_stock_ex(stock, self.rest3d_max_cell_mm, self.rest3d_max_cells_per_axis.max(8));
        for tid in order.into_iter().filter(cut) {
            self.carve_path_into(&mut vol, tid, 1.0);
        }
        let (fnx, fny) = vol.dexel_dims();
        let step = ((fnx * fny) as f64 / FINISHED_STOCK_COLUMNS as f64).sqrt().ceil().max(1.0) as usize;
        let (nx, ny) = (fnx.div_ceil(step), fny.div_ceil(step));
        // The columns cover the grid exactly; a ray goes to the column its
        // middle lies in.
        let b = vol.bounds;
        let col_of = |f: usize, fn_: usize, n: usize| ((f as f64 + 0.5) / fn_ as f64 * n as f64).floor().min(n as f64 - 1.0) as usize;
        let mut cols = vec![Vec::new(); nx * ny];
        for fy in 0..fny {
            for fx in 0..fnx {
                let col = &mut cols[col_of(fx, fnx, nx) + col_of(fy, fny, ny) * nx];
                for iv in vol.dexel_ray(fx, fy) {
                    crate::cam::rest_dexel::add(col, iv[0], iv[1]);
                }
            }
        }
        StockBox::from_columns(b, nx, ny, cols).ok_or_else(|| t!("session.finished_empty").to_string())
    }

    pub fn rebuild_rest3d_timed(&mut self) -> (f64, f64, bool, [f64; 3], [usize; 3]) {
        let Some(stock) = self.stock.clone() else {
            self.rest3d = None;
            self.invalidate_rest_material_comparison();
            self.last_direct_rest3d_virgin_ms = 0.0;
            self.last_direct_rest3d_carve_ms = 0.0;
            return (0.0, 0.0, false, [0.0; 3], [0; 3]);
        };
        let max_n = self.rest3d_max_cells_per_axis.max(8);
        let (_, _, _, _planned_cell, capped) =
            StockBox::plan_occupancy_dims(&stock.aabb, self.rest3d_max_cell_mm.max(0.25), max_n);
        let t_v = Instant::now();
        let mut vol = RestVolume3D::from_stock_ex(&stock, self.rest3d_max_cell_mm, max_n);
        let virgin_ms = t_v.elapsed().as_secs_f64() * 1000.0;
        let grid = [vol.nx, vol.ny, vol.nz];
        let actual_cell = [vol.cell_size().x, vol.cell_size().y, vol.cell_size().z];

        let progress = self.playback.progress.clamp(0.0, 1.0);
        let active = self.active_toolpath;
        let use_cumulative = self.playback_cumulative
            && active.is_some()
            && !self.toolpath_playback_order.is_empty();

        let paths: Vec<ToolpathId> = if use_cumulative {
            let active_id = active.unwrap();
            let end_idx = self
                .toolpath_playback_order
                .iter()
                .position(|id| *id == active_id)
                .unwrap_or(0);
            self.toolpath_playback_order[..=end_idx].to_vec()
        } else if let Some(tid) = active {
            vec![tid]
        } else {
            Vec::new()
        };

        let t_c = Instant::now();
        for (i, tid) in paths.iter().enumerate() {
            let prog = if use_cumulative && i + 1 < paths.len() {
                1.0
            } else {
                progress
            };
            self.carve_path_into(&mut vol, *tid, prog);
        }
        let carve_ms = t_c.elapsed().as_secs_f64() * 1000.0;
        self.rest3d = Some(vol);
        self.invalidate_rest_material_comparison();
        self.last_direct_rest3d_virgin_ms = virgin_ms;
        self.last_direct_rest3d_carve_ms = carve_ms;
        self.last_direct_cell_capped = capped;
        self.last_direct_actual_cell = actual_cell;
        self.last_direct_grid = grid;
        (virgin_ms, carve_ms, capped, actual_cell, grid)
    }

    /// Occupancy-based Restmaterial display kind (Phase 12.1).
    pub fn rest_material_display(&self) -> RestMaterialDisplayKind {
        classify_rest_volume(self.rest3d.as_ref())
    }

    /// Remaining Occupancy fraction of virgin (0…1); `None` if no RestVolume3D.
    pub fn rest_material_remaining_fraction(&self) -> Option<f64> {
        self.rest3d.as_ref().map(remaining_fraction)
    }

    /// Drop a stale Phase 13.0 diagnosis (Occupancy / Seek / stock change).
    pub fn invalidate_rest_material_comparison(&mut self) {
        self.last_rest_material_comparison = None;
        self.invalidate_rest_machining();
    }

    /// Drop Phase 13.1/13.2/13.5 components / candidates / preflight / global plan.
    pub fn invalidate_rest_machining(&mut self) {
        self.rest_components.clear();
        self.rest_candidates.clear();
        self.last_rest_preflight = None;
        self.selected_rest_candidate = None;
        self.last_rest_component_extract_ms = 0.0;
        self.last_rest_candidate_eval_ms = 0.0;
        self.last_rest_preflight_ms = 0.0;
        self.rest_component_features.clear();
        self.last_rest_classify_ms = 0.0;
        // Keep abort reason on an existing plan for audit, but clear live ranking.
        if let Some(plan) = self.global_rest_plan.as_mut() {
            plan.ranked.clear();
            plan.sequence.clear();
        }
    }

    /// Resolve Sollgeometrie without inventing an assignment when ambiguous.
    /// Bodies that are stock, fixture or reference are never the target.
    pub fn resolve_sollgeometrie(&self, doc: &CadDocument, scene: &Scene) -> TargetGeometryResolve {
        let other = scene.unmachined_bodies();
        if other.is_empty() {
            return resolve_target_geometry(doc, self.target_geometry_body_ids.as_deref());
        }
        let asked = |b: &BodyId| self.target_geometry_body_ids.as_ref().is_none_or(|t| t.contains(b));
        let parts: Vec<BodyId> = doc.bodies.iter().map(|b| b.id).filter(|b| !other.contains(b) && asked(b)).collect();
        if parts.len() > 1 && self.target_geometry_body_ids.is_none() {
            return TargetGeometryResolve::Ambiguous { candidates: parts };
        }
        resolve_target_geometry(doc, Some(&parts))
    }

    /// Run Phase 13.0 Soll-/Ist-Vergleich for the current stable RestVolume3D.
    ///
    /// Does not mutate Occupancy. Refuses to publish when Restmaterial is stale
    /// (pending Seek) or Sollgeometrie is missing/ambiguous.
    pub fn run_rest_material_comparison(
        &mut self,
        doc: &CadDocument,
        scene: &Scene,
    ) -> Result<String, String> {
        if self.rest_material_stale || self.pending_seek_progress.is_some() {
            self.invalidate_rest_material_comparison();
            return Err(t!("session.rest_stale_seek_pending").into());
        }
        let rest = self
            .rest3d
            .as_ref()
            .ok_or_else(|| t!("session.no_rest_volume_seek").to_string())?;
        let stock = self
            .stock
            .as_ref()
            .ok_or_else(|| t!("session.no_stock_set").to_string())?;
        let resolve = self.resolve_sollgeometrie(doc, scene);
        let body_ids = match resolve {
            TargetGeometryResolve::Ok { body_ids } => body_ids,
            TargetGeometryResolve::Ambiguous { candidates } => {
                self.invalidate_rest_material_comparison();
                return Err(t!(
                    "session.target_ambiguous",
                    n = candidates.len(),
                    list = format!("{candidates:?}")
                ));
            }
            TargetGeometryResolve::Missing { reason } => {
                self.invalidate_rest_material_comparison();
                return Err(reason);
            }
        };
        let cmp = compare_rest_to_target(
            rest,
            stock,
            doc,
            scene,
            &body_ids,
            CompareOptions::default(),
        )?;
        let summary = cmp.summary_de();
        self.last_rest_material_comparison = Some(cmp);
        self.invalidate_rest_machining();
        Ok(summary)
    }

    /// Phase 13.1 — extract RemainingMaterial components from the current diagnosis.
    pub fn extract_rest_material_components(&mut self) -> Result<String, String> {
        if self.rest_material_stale || self.pending_seek_progress.is_some() {
            self.invalidate_rest_machining();
            return Err(t!("session.rest_stale_finish_seek").into());
        }
        let cmp = self
            .last_rest_material_comparison
            .as_ref()
            .ok_or_else(|| t!("session.no_diagnosis_compare").to_string())?;
        let rest = self
            .rest3d
            .as_ref()
            .ok_or_else(|| t!("session.no_rest_volume").to_string())?;
        let rep = extract_rest_components(cmp, rest, Connectivity::Faces6)?;
        let n = rep.components.len();
        let vol: f64 = rep.components.iter().map(|c| c.volume_mm3).sum();
        self.last_rest_component_extract_ms = rep.extract_ms;
        self.rest_components = rep.components;
        self.rest_candidates.clear();
        Ok(t!(
            "session.rest_components",
            n = n,
            vol = format!("{vol:.1}"),
            ms = format!("{:.1}", self.last_rest_component_extract_ms)
        ))
    }

    /// Phase 13.1 — evaluate tools/strategies for current rest components.
    pub fn evaluate_rest_machining_candidates(
        &mut self,
        doc: &CadDocument,
    ) -> Result<String, String> {
        if self.rest_components.is_empty() {
            return Err(t!("session.no_rest_components").into());
        }
        let rest = self
            .rest3d
            .as_ref()
            .ok_or_else(|| t!("session.no_rest_volume").to_string())?;
        let cmp = self
            .last_rest_material_comparison
            .as_ref()
            .ok_or_else(|| t!("session.diagnosis_missing").to_string())?;
        // Stale gate: component fingerprint must match current diagnosis.
        if let Some(c0) = self.rest_components.first() {
            if !c0.source_fingerprint.matches_comparison(cmp) {
                self.invalidate_rest_machining();
                return Err(t!("session.rest_components_stale").into());
            }
        }
        let body_id = cmp
            .target_geometry_id
            .body_ids
            .first()
            .copied()
            .or_else(|| doc.bodies.first().map(|b| b.id))
            .ok_or_else(|| t!("session.no_body_rest_feature").to_string())?;
        let tools: Vec<_> = self.tools.values().cloned().collect();
        let tools = if tools.is_empty() {
            self.tool_library.to_session_tools(self.library_material)
        } else {
            tools
        };
        let rep = evaluate_rest_candidates(&self.rest_components, rest, &tools, body_id, DVec3::Z);
        let feasible = rep
            .candidates
            .iter()
            .filter(|c| {
                matches!(
                    c.status,
                    crate::cam::rest_machining::RestMachiningStatus::Feasible
                        | crate::cam::rest_machining::RestMachiningStatus::Limited
                )
            })
            .count();
        self.last_rest_candidate_eval_ms = rep.eval_ms;
        self.last_rest_classify_ms = rep.classify_ms;
        self.rest_component_features = rep.component_features;
        let n = rep.candidates.len();
        self.rest_candidates = rep.candidates;
        let unreachable = self
            .rest_component_features
            .iter()
            .filter(|f| {
                let st: Vec<_> = self
                    .rest_candidates
                    .iter()
                    .filter(|c| c.component_id == f.component_id)
                    .map(|c| (c.status, c.reject.as_ref()))
                    .collect();
                component_reachability(&st).is_unsafe_or_blocked()
            })
            .count();
        Ok(t!(
            "session.rest_candidates",
            n = n,
            feasible = feasible,
            classify_ms = format!("{:.1}", self.last_rest_classify_ms),
            unreachable = unreachable,
            ms = format!("{:.1}", self.last_rest_candidate_eval_ms)
        ))
    }

    /// Phase 13.2 — isolated preflight for a rest candidate (does not mutate Occupancy).
    pub fn preflight_rest_candidate(
        &mut self,
        index: usize,
        doc: &CadDocument,
        scene: &Scene,
    ) -> Result<String, String> {
        self.preflight_rest_candidate_with_export_wcs(
            index,
            doc,
            scene,
            crate::cam::wcs::WcsFrame::default(),
        )
    }

    /// Phase 13.23 — preflight with an explicit export WCS (world→WCS→quantize).
    pub fn preflight_rest_candidate_with_export_wcs(
        &mut self,
        index: usize,
        doc: &CadDocument,
        scene: &Scene,
        export_wcs: crate::cam::wcs::WcsFrame,
    ) -> Result<String, String> {
        let t_gui = std::time::Instant::now();
        if self.rest_material_stale || self.pending_seek_progress.is_some() {
            self.last_rest_preflight = None;
            return Err(t!("session.rest_stale_preflight").into());
        }
        let t_setup = std::time::Instant::now();
        let cand = self
            .rest_candidates
            .get(index)
            .cloned()
            .ok_or_else(|| t!("session.candidate_index_invalid").to_string())?;
        let tool_id = cand
            .tool_id
            .ok_or_else(|| t!("session.candidate_no_tool").to_string())?;
        let tool = self
            .tools
            .get(&tool_id)
            .cloned()
            .or_else(|| {
                self.tool_library
                    .to_session_tools(self.library_material)
                    .into_iter()
                    .find(|t| t.id == tool_id)
            })
            .ok_or_else(|| t!("session.tool_not_found").to_string())?;
        let stock = self
            .stock
            .as_ref()
            .ok_or_else(|| t!("session.no_stock_short").to_string())?
            .clone();
        let rest = self
            .rest3d
            .as_ref()
            .ok_or_else(|| t!("session.no_rest_volume").to_string())?;
        let before = self
            .last_rest_material_comparison
            .as_ref()
            .ok_or_else(|| t!("session.no_diagnosis").to_string())?
            .clone();
        let body_ids = before.target_geometry_id.body_ids.clone();
        let op_id = crate::scene::object_id::OperationId(self.ids.next());
        let path_id = ToolpathId(self.ids.next());
        let table_bb = self
            .checked_table_object()
            .and_then(|id| world_aabb_of(scene, id));
        let fixture_bbs: Vec<_> = self
            .fixture_ids(scene)
            .iter()
            .filter_map(|id| world_aabb_of(scene, *id))
            .collect();
        // HeightField omitted: RapidGougeSurface vs HF is playback/path-quality.
        // Stock-derived work_envelope is passed with stickout expansion inside
        // collect_obstacles (GeometryQuality::ConservativeBoundingVolume).
        let table_cad = self.machine_table_cad_geometry();
        let (fixture_cads, _fixture_files) = self.fixture_cads(scene, &fixture_bbs);
        let access_ctx = AccessibilityContext {
            stock: Some(&stock),
            table: table_bb.as_ref(),
            fixtures: &fixture_bbs,
            work_envelope: self.work_envelope_active(),
            envelope_quality:
                crate::cam::rest_machining::GeometryQuality::ConservativeBoundingVolume,
            sample_count: 96,
            table_cad: table_cad.as_ref(),
            fixture_cads: &fixture_cads,
            part_features: &self.rest_part_features,
            ..AccessibilityContext::default()
        };
        let session_setup_ms = t_setup.elapsed().as_secs_f64() * 1000.0;
        let pkg = run_rest_preflight_with_export_wcs(
            &cand,
            index,
            rest,
            &stock,
            &tool,
            doc,
            scene,
            &body_ids,
            &before,
            op_id,
            path_id,
            Some(&access_ctx),
            export_wcs,
        )?;
        let t_apply = std::time::Instant::now();
        self.last_rest_preflight_ms = pkg.preflight.total_ms;
        self.selected_rest_candidate = Some(index);
        let status = pkg.preflight.status;
        let access = pkg
            .preflight
            .accessibility_message
            .as_deref()
            .unwrap_or("")
            .to_string();
        let session_apply_ms = t_apply.elapsed().as_secs_f64() * 1000.0;
        let gui_wall_ms = t_gui.elapsed().as_secs_f64() * 1000.0;
        let mut pkg = pkg;
        pkg.preflight.volume_metrics.session_setup_ms = session_setup_ms;
        pkg.preflight.volume_metrics.session_apply_ms = session_apply_ms;
        pkg.preflight.volume_metrics.gui_wall_ms = gui_wall_ms;
        let stages = pkg.preflight.volume_metrics.format_exclusive_stages();
        let msg = t!(
            "session.preflight_summary",
            status = status.label_de(),
            rest_before = format!("{:.1}", pkg.preflight.remaining_before_mm3),
            rest_after = format!("{:.1}", pkg.preflight.remaining_after_mm3),
            gouge_before = format!("{:.1}", pkg.preflight.gouge_before_mm3),
            gouge_after = format!("{:.1}", pkg.preflight.gouge_after_mm3),
            feed = pkg.preflight.feed_points,
            ms = format!("{:.1}", pkg.preflight.total_ms),
            stages = stages,
            access = if access.is_empty() {
                String::new()
            } else {
                format!(" · {access}")
            }
        );
        crate::cam::rest_machining::preflight::write_preflight_stage_profile(
            &pkg.preflight,
            "session",
        );
        self.last_rest_preflight = Some(pkg);
        Ok(msg)
    }

    /// Phase 13.30 — Swept + Coverage for classical export on a PreparedExport world path.
    ///
    /// Does **not** mutate Occupancy. Reuses [`assess_swept_assembly_collision`].
    pub fn assess_classical_export_prepared(
        &mut self,
        prep: &crate::cam::export_fidelity::PreparedExport,
        tool: &crate::cam::tool::CuttingToolSpec,
        axis: glam::DVec3,
        machine_axis_ok: bool,
        scene: &Scene,
        workpiece_brep_present: bool,
        setup: Option<&crate::cam::setup::CamSetup>,
    ) -> Result<crate::cam::export_safety::ClassicalExportDiagnosis, String> {
        use crate::cam::export_safety::{
            ClassicalExportAssessment, ClassicalGeometryInput, ClassicalToolCoverageKind,
            assess_classical_export_with_swept,
        };
        use crate::cam::rest_machining::accessibility::AccessibilityContext;
        use crate::cam::rest_material_compare::StockDeviationClass;
        use crate::cam::rest_volume3d::RestVolume3D;

        let stock = self.stock.as_ref().ok_or_else(|| {
            t!("session.classic_export_no_stock").to_string()
        })?;

        // Prefer live RestVolume3D; otherwise ephemeral stock grid (no session mutation).
        let owned_rest = if self.rest3d.is_none() {
            Some(RestVolume3D::from_stock_ex(
                stock,
                self.rest3d_max_cell_mm.max(1.0),
                16,
            ))
        } else {
            None
        };
        let rest_ref = self
            .rest3d
            .as_ref()
            .or(owned_rest.as_ref())
            .expect("rest present");

        let n = rest_ref.nx * rest_ref.ny * rest_ref.nz;
        let use_live_cmp = self
            .last_rest_material_comparison
            .as_ref()
            .map(|c| c.cell_classes.len() == n)
            .unwrap_or(false);
        let stub = if use_live_cmp {
            None
        } else {
            Some(classical_stub_cmp(
                rest_ref,
                vec![StockDeviationClass::CorrectlyRemoved as u8; n],
            ))
        };
        let cmp_ref = if use_live_cmp {
            self.last_rest_material_comparison.as_ref().unwrap()
        } else {
            stub.as_ref().unwrap()
        };

        // 3+1 in a rotary position: table and work envelope stand in machine
        // coordinates, the paths in the turned part's — both are checked by
        // `assert_export_motion_safe` in the machine pose, not here.
        // 4-axis simultaneous: every point turned (checked the same way).
        let turned = prep.world_toolpath().is_simultaneous()
            || setup
                .and_then(|s| s.rotary_position)
                .is_some_and(|p| p.angle_deg.abs() >= 1e-9);
        let table_bb = self
            .checked_table_object()
            .filter(|_| !turned)
            .and_then(|id| world_aabb_of(scene, id));
        let fixture_bbs: Vec<_> = self
            .fixture_ids(scene)
            .iter()
            .filter_map(|id| world_aabb_of(scene, *id))
            .collect();
        // The table's coverage stays (it is there); only the swept check
        // against the turned part leaves it out.
        let table_cad_full = self.machine_table_cad_geometry();
        let table_cad = if turned { None } else { table_cad_full.clone() };
        let (fixture_cads, _fixture_files) = self.fixture_cads(scene, &fixture_bbs);
        // The work envelope limits the tip (soft limits, as in the path scan); the
        // swept check contains the whole assembly, so widen it by the assembly
        // radius across and its length along the axis. Below stays the limit.
        let envelope = self
            .work_envelope_active()
            .filter(|_| !turned)
            .map(|env| tip_envelope_for_assembly(env, tool, axis));
        let access_ctx = AccessibilityContext {
            stock: Some(stock),
            table: table_bb.as_ref(),
            fixtures: &fixture_bbs,
            work_envelope: envelope.as_ref(),
            envelope_quality:
                crate::cam::rest_machining::GeometryQuality::ConservativeBoundingVolume,
            sample_count: 96,
            table_cad: table_cad.as_ref(),
            fixture_cads: &fixture_cads,
            table_required: self.checked_table_object().is_some() && !turned,
            stock_required: true,
            // The export runs the rest material check (shaft / holder against
            // the material left in plan order) before this assessment.
            stock_by_rest_material: true,
            ..AccessibilityContext::default()
        };

        let table_label = if turned {
            t!("session.machine_table_turned")
        } else {
            t!("session.machine_table")
        };
        let machine_table = match (table_bb.as_ref(), table_cad_full.as_ref()) {
            (_, Some(cad)) => Some(ClassicalGeometryInput {
                label: table_label.into(),
                geometry_class: "MachineTable".into(),
                enclosure_proven: matches!(
                    cad.geometry_quality,
                    crate::cam::rest_machining::GeometryQuality::ExactKnown
                        | crate::cam::rest_machining::GeometryQuality::ConservativeBoundingVolume
                ),
                has_cad: true,
                cad_quality: Some(cad.geometry_quality),
            }),
            (Some(_), None) => Some(ClassicalGeometryInput {
                label: t!("session.machine_table").into(),
                geometry_class: "MachineTable".into(),
                enclosure_proven: false,
                has_cad: false,
                cad_quality: None,
            }),
            (None, None) if turned && self.machine_table_object.is_some() => Some(ClassicalGeometryInput {
                label: table_label.into(),
                geometry_class: "MachineTable".into(),
                enclosure_proven: false,
                has_cad: false,
                cad_quality: None,
            }),
            _ => None,
        };
        let mut fixtures = Vec::new();
        let confirmed = self.confirmed_clamping(setup, scene);
        for (i, _) in fixture_bbs.iter().enumerate() {
            let cad = fixture_cads.get(i);
            fixtures.push(ClassicalGeometryInput {
                // The jaws are generated boxes: they count only as an envelope,
                // and only when the user confirmed the clamping.
                label: match confirmed {
                    Some(d) => t!("session.fixture_confirmed", n = i + 1, d = d),
                    None => t!("session.fixture_unconfirmed", n = i + 1),
                },
                geometry_class: "Fixture".into(),
                enclosure_proven: confirmed.is_some(),
                has_cad: false,
                cad_quality: cad.map(|c| c.geometry_quality),
            });
        }
        if let (true, Some(d)) = (fixture_bbs.is_empty(), confirmed) {
            fixtures.push(ClassicalGeometryInput {
                label: t!("session.no_fixtures_confirmed", d = d),
                geometry_class: "NoFixtureConfirmed".into(),
                enclosure_proven: true,
                has_cad: false,
                cad_quality: None,
            });
        }

        let tool_coverage = tool
            .assembly_cad
            .as_ref()
            .map(|a| a.classical_coverage_kind())
            .unwrap_or(ClassicalToolCoverageKind::HeuristicCatalogue);
        let assessment = ClassicalExportAssessment {
            tool: Some(tool.clone()),
            // Catalogue stays heuristic; CAD assembly may be Exact/Conservative (never silent upgrade).
            tool_coverage,
            workpiece_brep_present,
            machine_table,
            fixtures,
            collision: None,
            machine_axis_ok,
        };

        let diagnosis = assess_classical_export_with_swept(
            prep,
            tool,
            axis,
            rest_ref,
            cmp_ref,
            &access_ctx,
            assessment,
        );
        self.last_classical_export_diagnosis = Some(diagnosis.clone());
        Ok(diagnosis)
    }

    /// Phase 13.2 — commit a previously Accepted preflight into the active session.
    ///
    /// Re-checks Occupancy fingerprints immediately before mutation.
    /// Phase 13.11.2: installs `after_volume` bit-identically; does **not** call
    /// `simulate_rest_toolpath` / COW re-carve (flute/radius only registered for
    /// subsequent rebuilds, then Occupancy is overwritten from the package).
    pub fn commit_rest_preflight(&mut self, scene: &mut Scene) -> Result<String, String> {
        let pkg = self
            .last_rest_preflight
            .as_ref()
            .ok_or_else(|| t!("session.no_preflight").to_string())?
            .clone();
        // Phase 13.28 — central commit gate (limited OK, rejected not; not G-Code).
        crate::cam::geometry_coverage_policy::assert_commit_permitted(
            pkg.preflight.status,
            pkg.coverage_verdict.as_ref(),
        )
        .map_err(|e| {
            t!("session.preflight_not_released", status = pkg.preflight.status.label_de(), e = e)
        })?;
        let rest = self
            .rest3d
            .as_ref()
            .ok_or_else(|| t!("session.no_rest_volume").to_string())?;
        if rest.occupancy_content_fingerprint() != pkg.occupancy_fingerprint
            || rest.occupancy_revision() != pkg.occupancy_revision
        {
            self.last_rest_preflight = None;
            return Err(format!(
                "{} — {}",
                RestMachiningPreflightStatus::RejectedStaleInput.label_de(),
                crate::cam::job_identity::StaleReason::OccupancyChanged.label_de()
            ));
        }
        let cmp = self
            .last_rest_material_comparison
            .as_ref()
            .ok_or_else(|| t!("session.diagnosis_missing").to_string())?;
        if !pkg.preflight.source_fingerprint.matches_comparison(cmp) {
            self.last_rest_preflight = None;
            return Err(format!(
                "{} — {}",
                RestMachiningPreflightStatus::RejectedStaleInput.label_de(),
                crate::cam::job_identity::StaleReason::MaterialDiagnosisChanged.label_de()
            ));
        }
        // Phase 13.25 — full job / prepared-export identity before mutation.
        if let Some(prep) = pkg.prepared_export.as_ref() {
            if let Err(e) = prep.assert_sealed_integrity() {
                self.last_rest_preflight = None;
                return Err(t!("session.commit_refused", e = e));
            }
        }
        // Phase 13.28 — coverage digest / class re-checked (same gate as above, stale clears pkg).
        if let Err(e) = crate::cam::geometry_coverage_policy::assert_commit_permitted(
            pkg.preflight.status,
            pkg.coverage_verdict.as_ref(),
        ) {
            self.last_rest_preflight = None;
            return Err(e);
        }
        if let (Some(stored_job), Some(stored_pf)) =
            (pkg.cam_job_fingerprint, pkg.preflight_fingerprint)
        {
            let cap = pkg
                .identity_capture
                .as_ref()
                .ok_or_else(|| t!("session.preflight_no_identity").to_string())?;
            // Job identity was hashed on PreparedExport::world_toolpath (quantized tips).
            let tp_for_job = pkg
                .prepared_export
                .as_ref()
                .map(|p| p.world_toolpath())
                .or(pkg.toolpath.as_ref())
                .ok_or_else(|| t!("session.preflight_no_toolpath").to_string())?;
            // Live stock when session holds one; otherwise the captured Preflight stock.
            let stock_aabb = self
                .stock
                .as_ref()
                .map(|s| s.aabb)
                .unwrap_or(cap.stock_aabb);
            let using_session_machine =
                self.checked_table_object().is_some() || !self.fixture_ids(scene).is_empty();
            let (table_bb, fixture_bbs, work_envelope) = if using_session_machine {
                (
                    self.checked_table_object()
                        .and_then(|id| world_aabb_of(scene, id)),
                    self.fixture_ids(scene)
                        .iter()
                        .filter_map(|id| world_aabb_of(scene, *id))
                        .collect::<Vec<_>>(),
                    self.work_envelope_active().copied(),
                )
            } else {
                (cap.table_aabb, cap.fixture_aabbs.clone(), cap.work_envelope)
            };
            // Approach / axis / op-tag: prefer live candidate at package index, else capture.
            // Must match Preflight: raw `candidate.approach`, axis = normalize_or_zero (else Z).
            let (approach, tool_axis, op_tag) = self
                .rest_candidates
                .get(pkg.candidate_index)
                .map(|c| {
                    let a = c.approach.normalize_or_zero();
                    let axis = if a.length_squared() < 1e-12 {
                        DVec3::Z
                    } else {
                        a
                    };
                    let tag = match c.operation_kind {
                        Some(crate::cam::operations::OperationKind::FaceMilling) => 1,
                        Some(crate::cam::operations::OperationKind::PocketMilling) => 2,
                        Some(crate::cam::operations::OperationKind::ContourMilling) => 3,
                        Some(crate::cam::operations::OperationKind::SlotMilling) => 4,
                        Some(crate::cam::operations::OperationKind::Drilling) => 5,
                        Some(crate::cam::operations::OperationKind::StockClearing) => 6,
                        Some(crate::cam::operations::OperationKind::AdaptiveClearing) => 7,
                        Some(crate::cam::operations::OperationKind::ThreeDFinishing) => 8,
                        Some(crate::cam::operations::OperationKind::Chamfering) => 9,
                        Some(crate::cam::operations::OperationKind::ThreadMilling) => 10,
                        Some(crate::cam::operations::OperationKind::Engraving) => 11,
                        Some(crate::cam::operations::OperationKind::Reaming) => 12,
                        Some(crate::cam::operations::OperationKind::ThreeDRoughing) => 13,
                        Some(crate::cam::operations::OperationKind::Tapping) => 14,
                        Some(crate::cam::operations::OperationKind::SideFacing) => 15,
                        Some(crate::cam::operations::OperationKind::Wrapping) => 16,
                        Some(crate::cam::operations::OperationKind::MantleClearing) => 17,
                        Some(crate::cam::operations::OperationKind::ProfileTurning) => 18,
                        Some(crate::cam::operations::OperationKind::PlasmaCutting) => 19,
                        Some(crate::cam::operations::OperationKind::StepMilling) => 20,
                        Some(crate::cam::operations::OperationKind::VCarving) => 21,
                        Some(crate::cam::operations::OperationKind::RotaryMesh) => 22,
                        Some(crate::cam::operations::OperationKind::WrappedVCarving) => 23,
                        Some(crate::cam::operations::OperationKind::CenterDrilling) => 24,
                        None => 0,
                    };
                    (c.approach, axis, tag)
                })
                .unwrap_or((cap.approach, cap.tool_axis, cap.operation_kind_tag));
            let live_inp = crate::cam::job_identity::CamJobIdentityInputs {
                toolpath: tp_for_job.clone(),
                tool: pkg.tool.clone(),
                tool_axis,
                approach,
                export_wcs: pkg.export_wcs,
                stock_aabb,
                occupancy_fingerprint: rest.occupancy_content_fingerprint(),
                occupancy_revision: rest.occupancy_revision(),
                material:
                    crate::cam::rest_machining::components::RestMaterialFingerprint::from_comparison(
                        cmp,
                    ),
                table_aabb: table_bb,
                fixture_aabbs: fixture_bbs,
                keepout_aabbs: cap.keepout_aabbs.clone(),
                work_envelope,
                obstacle_cad_digests: cap.obstacle_cad_digests.clone(),
                workpiece_brep_digest: cap.workpiece_brep_digest,
                fixture_coverage: cap.fixture_coverage,
                tool_coverage: cap.tool_coverage,
                operation_kind_tag: op_tag,
                xyz_decimals: crate::cam::export_fidelity::EXPORT_XYZ_DECIMALS,
                feed_decimals: crate::cam::export_fidelity::EXPORT_FEED_DECIMALS,
            };
            let live_job = crate::cam::job_identity::CamJobFingerprint::compute(&live_inp)
                .map_err(|e| t!("session.commit_identity", e = e))?;
            let live_pf = crate::cam::job_identity::PreflightFingerprint::compute(
                live_job,
                rest.occupancy_content_fingerprint(),
                rest.occupancy_revision(),
            );
            if live_job != stored_job || live_pf != stored_pf {
                self.last_rest_preflight = None;
                return Err(format!(
                    "{} — {}",
                    RestMachiningPreflightStatus::RejectedStaleInput.label_de(),
                    crate::cam::job_identity::StaleReason::JobChanged.label_de()
                ));
            }
            if let Some(prep) = pkg.prepared_export.as_ref() {
                if let Err(e) = prep.assert_job_binding(live_job) {
                    self.last_rest_preflight = None;
                    return Err(t!("session.commit_refused", e = e));
                }
            }
        }
        let tp = pkg
            .toolpath
            .clone()
            .ok_or_else(|| t!("session.preflight_no_toolpath").to_string())?;
        let tool = pkg.tool.clone();
        let path_id = tp.id;
        let radius = tool.diameter * 0.5;
        let before_fp = rest.occupancy_content_fingerprint();
        // Same engagement as preflight simulate_rest_toolpath (not catalogue flute).
        // Must be registered BEFORE add_toolpath: rebuild_heightfield → rebuild_rest3d
        // carves every path using toolpath_flute_length (default would be ≫ cell).
        let flute = crate::cam::rest_machining::rest_simulation_flute_mm(rest, &tool);
        self.toolpath_tool_radius.insert(path_id, radius);
        self.toolpath_flute_length.insert(path_id, flute);
        self.toolpath_removal_profile
            .insert(path_id, RemovalProfile::from_tool(&tool));

        self.add_toolpath(tp.clone(), scene)
            .map_err(|e| e.to_string())?;
        self.playback.progress = 1.0;
        // Install the Accepted preflight Occupancy bit-identically. Do not trust
        // rebuild_rest3d here: it may use a different grid/flute path than the
        // isolated preflight simulation on the session RestVolume3D.
        if let Some(after) = pkg.after_volume.clone() {
            self.rest3d = Some(after);
        } else {
            return Err(t!("session.commit_no_after_volume").into());
        }
        let after_fp = self
            .rest3d
            .as_ref()
            .map(|r| r.occupancy_content_fingerprint())
            .unwrap_or(0);
        self.invalidate_rest_material_comparison();
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        self.last_rest_preflight = None;
        Ok(t!(
            "session.rest_path_committed",
            before = format!("{before_fp:#x}"),
            after = format!("{after_fp:#x}"),
            removed = format!("{:.1}", pkg.preflight.removed_remaining_mm3)
        ))
    }

    /// Phase 13.5 — build a global multi-strategy plan for the **current** Occupancy.
    ///
    /// Runs extract → evaluate → rank. Does **not** preflight or commit.
    pub fn plan_global_rest_machining(
        &mut self,
        doc: &CadDocument,
        weights: RestPlanScoreWeights,
        max_iterations: u32,
    ) -> Result<String, String> {
        let t_all = Instant::now();
        let mut plan = GlobalRestPlan::new(weights, max_iterations);
        let rem0 = self
            .last_rest_material_comparison
            .as_ref()
            .map(|c| c.remaining_material_volume)
            .unwrap_or(0.0);
        plan.audit.starting_remaining_mm3 = rem0;

        if rem0 <= 0.0
            && self
                .last_rest_material_comparison
                .as_ref()
                .map(|c| c.remaining_material_cells == 0)
                .unwrap_or(false)
        {
            plan.audit.abort = Some(GlobalRestAbortReason::NoRestMaterial);
            plan.audit.total_ms = t_all.elapsed().as_secs_f64() * 1000.0;
            let msg = plan.audit.abort.unwrap().label_de().to_string();
            self.global_rest_plan = Some(plan);
            return Ok(msg);
        }

        let t_diag = Instant::now();
        let comp_msg = self.extract_rest_material_components()?;
        plan.audit.diagnose_ms =
            t_diag.elapsed().as_secs_f64() * 1000.0 + self.last_rest_component_extract_ms;
        plan.audit.components_at_start = self.rest_components.len();
        let _ = comp_msg;

        if self.rest_components.is_empty() {
            plan.audit.abort = Some(GlobalRestAbortReason::NoRestMaterial);
            plan.audit.total_ms = t_all.elapsed().as_secs_f64() * 1000.0;
            let msg = t!("session.global_no_components", reason = GlobalRestAbortReason::NoRestMaterial.label_de());
            self.global_rest_plan = Some(plan);
            return Ok(msg);
        }

        let t_eval = Instant::now();
        let cand_msg = self.evaluate_rest_machining_candidates(doc)?;
        plan.audit.candidate_eval_ms = t_eval.elapsed().as_secs_f64() * 1000.0;
        plan.audit.classify_ms = self.last_rest_classify_ms;
        plan.audit.candidates_generated = self.rest_candidates.len();
        plan.audit.unreachable_components = self
            .rest_component_features
            .iter()
            .filter(|f| {
                let st: Vec<_> = self
                    .rest_candidates
                    .iter()
                    .filter(|c| c.component_id == f.component_id)
                    .map(|c| (c.status, c.reject.as_ref()))
                    .collect();
                component_reachability(&st).is_unsafe_or_blocked()
            })
            .count();
        let _ = cand_msg;

        let volumes: Vec<_> = self
            .rest_components
            .iter()
            .map(|c| (c.id, c.volume_mm3))
            .collect();
        let t_rank = Instant::now();
        let (ranked, sequence) = rank_and_sequence(
            &self.rest_candidates,
            &volumes,
            plan.last_tool,
            &plan.weights,
        );
        plan.audit.rank_ms = t_rank.elapsed().as_secs_f64() * 1000.0;
        plan.audit.candidates_planable = ranked.len();
        plan.ranked = ranked;
        plan.sequence = sequence;

        if plan.ranked.is_empty() {
            plan.audit.abort = Some(GlobalRestAbortReason::NoValidCandidates);
        }

        plan.audit.total_ms = t_all.elapsed().as_secs_f64() * 1000.0;
        let n_plan = plan.audit.candidates_planable;
        let n_seq = plan.sequence.len();
        let msg = t!(
            "session.global_plan",
            components = plan.audit.components_at_start,
            candidates = plan.audit.candidates_generated,
            plannable = n_plan,
            seq = n_seq,
            ms = format!("{:.1}", plan.audit.total_ms)
        );
        if let Some(first) = plan.sequence.first().copied() {
            self.selected_rest_candidate = Some(first);
        }
        self.global_rest_plan = Some(plan);
        Ok(msg)
    }

    /// Phase 13.5 — preflight the next ranked candidate (no commit).
    ///
    /// Tries candidates in ranked order within this call until one is Preflight Accepted
    /// or the pool is exhausted. Safety rejects never win and never block the search.
    pub fn prepare_global_rest_step(
        &mut self,
        doc: &CadDocument,
        scene: &Scene,
    ) -> Result<String, String> {
        {
            let plan = self
                .global_rest_plan
                .as_ref()
                .ok_or_else(|| t!("session.no_global_plan").to_string())?;
            if plan.audit.iterations >= plan.max_iterations {
                if let Some(p) = self.global_rest_plan.as_mut() {
                    p.audit.abort = Some(GlobalRestAbortReason::MaxIterations);
                }
                return Err(GlobalRestAbortReason::MaxIterations.label_de().into());
            }
            if let Some(abort) = plan.audit.abort {
                if !matches!(abort, GlobalRestAbortReason::Completed) {
                    return Err(abort.label_de().into());
                }
            }
        }

        let mut last_msg = String::new();
        let mut attempts = 0usize;
        loop {
            attempts += 1;
            if attempts > 64 {
                if let Some(p) = self.global_rest_plan.as_mut() {
                    p.audit.abort = Some(GlobalRestAbortReason::NoPreflightAccepted);
                }
                return Err(GlobalRestAbortReason::NoPreflightAccepted.label_de().into());
            }

            let (prefer, same_tool_slack, ranked, sequence, skip) = {
                let plan = self.global_rest_plan.as_ref().unwrap();
                let skip: std::collections::HashSet<usize> = plan
                    .audit
                    .steps
                    .iter()
                    .filter(|s| s.iteration == plan.audit.iterations && !s.committed)
                    .map(|s| s.candidate_index)
                    .collect();
                (
                    plan.last_tool,
                    plan.weights.same_tool_bonus,
                    plan.ranked.clone(),
                    plan.sequence.clone(),
                    skip,
                )
            };

            let idx = select_next_candidate_index(&ranked, prefer, same_tool_slack, &skip)
                .or_else(|| sequence.iter().copied().find(|i| !skip.contains(i)));
            let Some(idx) = idx else {
                if let Some(p) = self.global_rest_plan.as_mut() {
                    p.audit.abort = Some(GlobalRestAbortReason::NoPreflightAccepted);
                }
                return Err(t!(
                    "session.global_last",
                    reason = GlobalRestAbortReason::NoPreflightAccepted.label_de(),
                    last = last_msg
                ));
            };

            let t_pf = Instant::now();
            let msg = self.preflight_rest_candidate(idx, doc, scene)?;
            let pf_ms = t_pf.elapsed().as_secs_f64() * 1000.0;
            last_msg = msg.clone();

            let pkg = self.last_rest_preflight.clone();
            let accepted = pkg
                .as_ref()
                .map(|p| p.preflight.status.is_accepted())
                .unwrap_or(false);

            if let Some(p) = self.global_rest_plan.as_mut() {
                p.audit.preflight_ms += pf_ms;
                if let Some(s) = p.ranked.iter_mut().find(|s| s.candidate_index == idx) {
                    if let Some(ref pkg) = pkg {
                        s.stage = if accepted {
                            RestPlanCandidateStage::PreflightAccepted
                        } else {
                            RestPlanCandidateStage::Rejected
                        };
                        s.measured_removal_mm3 = Some(pkg.preflight.removed_remaining_mm3);
                        s.feed_points = Some(pkg.preflight.feed_points);
                        s.rapid_points = Some(pkg.preflight.rapid_points);
                        s.path_length_mm = pkg.preflight.feed_length_mm;
                        s.rapid_length_mm = pkg.preflight.rapid_length_mm;
                        s.feed_time_s = pkg.preflight.feed_time_s;
                        s.rapid_time_s = pkg.preflight.rapid_time_s;
                        s.gouge_before_mm3 = Some(pkg.preflight.gouge_before_mm3);
                        s.gouge_after_mm3 = Some(pkg.preflight.gouge_after_mm3);
                        s.preflight_status = Some(pkg.preflight.status);
                        if !accepted {
                            s.reject_note = Some(pkg.preflight.status.label_de().into());
                        }
                    }
                }
                if let Some(ref pkg) = pkg {
                    let safety = matches!(
                        pkg.preflight.status,
                        RestMachiningPreflightStatus::RejectedGougeIncrease
                    );
                    p.audit.steps.push(GlobalRestPlanStepAudit {
                        iteration: p.audit.iterations,
                        candidate_index: idx,
                        committed: false,
                        notes: if accepted {
                            t!("session.preflight_accepted_waiting").into()
                        } else if safety {
                            t!("session.safety_rejected", status = pkg.preflight.status.label_de())
                        } else {
                            t!("session.preflight_rejected", status = pkg.preflight.status.label_de())
                        },
                    });
                    if accepted && !preflight_has_progress(pkg, 1e-9) {
                        // Treat as non-progress: skip and continue searching.
                        p.audit.steps.last_mut().unwrap().notes =
                            t!("session.accepted_no_progress").into();
                        continue;
                    }
                }
            }

            if accepted {
                return Ok(t!("session.global_step_prepared", msg = msg));
            }
            // Rejected — try next candidate; never promote a Gouge winner.
        }
    }

    /// Phase 13.5 — commit Accepted preflight, then re-diagnose and rebuild the plan.
    ///
    /// Requires an explicit user/API call — never auto-chained without caller intent.
    pub fn commit_global_rest_step(
        &mut self,
        doc: &CadDocument,
        scene: &mut Scene,
    ) -> Result<String, String> {
        let before_tool = self.last_rest_preflight.as_ref().and_then(|_| {
            self.selected_rest_candidate
                .and_then(|i| self.rest_candidates.get(i))
                .and_then(|c| c.tool_id)
        });
        let cand_idx = self.selected_rest_candidate;

        let t_c = Instant::now();
        let commit_msg = self.commit_rest_preflight(scene)?;
        let commit_ms = t_c.elapsed().as_secs_f64() * 1000.0;

        // Re-diagnose on the installed after_volume.
        let diag = self.run_rest_material_comparison(doc, scene)?;
        let rem_after = self
            .last_rest_material_comparison
            .as_ref()
            .map(|c| c.remaining_material_volume)
            .unwrap_or(0.0);

        let weights = self
            .global_rest_plan
            .as_ref()
            .map(|p| p.weights)
            .unwrap_or_default();
        let max_it = self
            .global_rest_plan
            .as_ref()
            .map(|p| p.max_iterations)
            .unwrap_or(32);
        let mut last_tool = self.global_rest_plan.as_ref().and_then(|p| p.last_tool);
        let prev_iters = self
            .global_rest_plan
            .as_ref()
            .map(|p| p.audit.iterations)
            .unwrap_or(0);
        let mut prev_audit = self
            .global_rest_plan
            .as_ref()
            .map(|p| p.audit.clone())
            .unwrap_or_default();

        if let Some(bt) = before_tool {
            if last_tool.is_some() && last_tool != Some(bt) {
                prev_audit.tool_changes += 1;
            }
            last_tool = Some(bt);
        }
        prev_audit.commit_ms += commit_ms;
        prev_audit.iterations = prev_iters + 1;
        prev_audit.steps.push(GlobalRestPlanStepAudit {
            iteration: prev_audit.iterations,
            candidate_index: cand_idx.unwrap_or(0),
            committed: true,
            notes: t!("session.commit_rediagnose", diag = diag),
        });
        if let Some(s) = self.global_rest_plan.as_mut().and_then(|p| {
            p.ranked
                .iter_mut()
                .find(|s| Some(s.candidate_index) == cand_idx)
        }) {
            s.stage = RestPlanCandidateStage::Committed;
        }

        // Rebuild plan from current Occupancy (never reuse stale candidates).
        let rebuild = self.plan_global_rest_machining(doc, weights, max_it)?;
        if let Some(p) = self.global_rest_plan.as_mut() {
            p.last_tool = last_tool;
            // Preserve cumulative audit across rebuild.
            let new_gen = p.audit.candidates_generated;
            let new_planable = p.audit.candidates_planable;
            let new_comp = p.audit.components_at_start;
            let new_diag = p.audit.diagnose_ms;
            let new_eval = p.audit.candidate_eval_ms;
            let new_rank = p.audit.rank_ms;
            prev_audit.candidates_generated = new_gen;
            prev_audit.candidates_planable = new_planable;
            prev_audit.components_at_start = new_comp;
            prev_audit.diagnose_ms += new_diag;
            prev_audit.candidate_eval_ms += new_eval;
            prev_audit.rank_ms += new_rank;
            prev_audit.final_remaining_mm3 = Some(rem_after);
            if rem_after <= 1e-9
                || self
                    .last_rest_material_comparison
                    .as_ref()
                    .map(|c| c.remaining_material_cells == 0)
                    .unwrap_or(false)
            {
                prev_audit.abort = Some(GlobalRestAbortReason::NoRestMaterial);
            } else if p.ranked.is_empty() {
                prev_audit.abort = Some(GlobalRestAbortReason::NoValidCandidates);
            } else if prev_audit.iterations >= max_it {
                prev_audit.abort = Some(GlobalRestAbortReason::MaxIterations);
            } else {
                prev_audit.abort = Some(GlobalRestAbortReason::Completed);
                // Still have work — clear Completed so next prepare can run.
                if !p.ranked.is_empty() {
                    prev_audit.abort = None;
                }
            }
            p.audit = prev_audit;
            // Mark ranked as re-diagnosed snapshot.
            for s in &mut p.ranked {
                if s.stage == RestPlanCandidateStage::Planable {
                    s.stage = RestPlanCandidateStage::ReDiagnosed;
                }
            }
        }

        Ok(format!("{commit_msg} · {rebuild}"))
    }

    #[cfg(test)]
    /// Phase 13.5 — stop global planning and record abort reason.
    pub fn stop_global_rest_plan(&mut self, reason: GlobalRestAbortReason) {
        if let Some(p) = self.global_rest_plan.as_mut() {
            p.audit.abort = Some(reason);
        }
    }

    /// Returns the last diagnosis only if still bound to current Occupancy / stock / Soll.
    pub fn current_rest_material_comparison(
        &self,
        doc: &CadDocument,
    ) -> Option<&RestMaterialComparison> {
        let cmp = self.last_rest_material_comparison.as_ref()?;
        let rest = self.rest3d.as_ref()?;
        let stock = self.stock.as_ref()?;
        let bodies = self.target_geometry_body_ids.as_deref().or_else(|| {
            // Re-check unique resolve fingerprint via stored comparison bodies.
            Some(cmp.target_geometry_id.body_ids.as_slice())
        })?;
        let tid = target_geometry_id(doc, bodies)?;
        if cmp.is_current(rest, stock, &tid) {
            Some(cmp)
        } else {
            None
        }
    }

    /// Queue a Seek without presenting the previous mesh as the new result.
    pub fn request_seek_progress(&mut self, scene: &mut Scene, progress: f64) {
        self.pending_seek_progress = Some(progress.clamp(0.0, 1.0));
        self.rest_material_stale = true;
        self.invalidate_rest_material_comparison();
        // Hide remaining mesh while stale so an old Occupancy mesh is not read as current.
        if let Some(oid) = self.remaining_object {
            let _ = scene.set_visible(oid, false);
        }
    }

    /// Apply [`Self::pending_seek_progress`] with a single Full-Rebuild (Phase 12.1).
    ///
    /// Returns `true` when a rebuild ran (GPU remesh likely needed).
    pub fn flush_pending_seek(&mut self, scene: &mut Scene) -> bool {
        let Some(p) = self.pending_seek_progress.take() else {
            return false;
        };
        self.playback.progress = p;
        self.playback.playing = false;
        let t0 = Instant::now();
        let t_hf = Instant::now();
        self.rebuild_heightfield(false);
        let hf_ms = t_hf.elapsed().as_secs_f64() * 1000.0;
        let t_m = Instant::now();
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        let mesh_ms = t_m.elapsed().as_secs_f64() * 1000.0;
        let total_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let (
            occupied,
            virgin_occupied,
            remaining_mm3,
            grid,
            cell,
        ) = match self.rest3d.as_ref() {
            Some(r3) => (
                r3.occupied_count(),
                r3.virgin_occupied_count(),
                r3.remaining_volume_mm3(),
                [r3.nx, r3.ny, r3.nz],
                [r3.cell_size().x, r3.cell_size().y, r3.cell_size().z],
            ),
            None => (0, 0, 0.0, [0; 3], [0.0; 3]),
        };
        self.rest_material_stale = false;
        // The mesh was pushed while still stale (hidden): show the rebuilt
        // rest material again — after a pause the removal stays visible.
        if self.show_remaining_mesh {
            if let Some(oid) = self.remaining_object {
                let _ = scene.set_visible(oid, true);
            }
        }
        self.last_seek_profile = Some(self.make_seek_profile(
            total_ms,
            mesh_ms,
            0.0,
            occupied,
            virgin_occupied,
            remaining_mm3,
            cell,
            grid,
        ));
        let _ = hf_ms;
        true
    }

    fn make_seek_profile(
        &self,
        total_ms: f64,
        mesh_ms: f64,
        gpu_upload_ms: f64,
        occupied: usize,
        virgin_occupied: usize,
        remaining_mm3: f64,
        actual_cell: [f64; 3],
        grid: [usize; 3],
    ) -> SeekRebuildProfile {
        let rest_v = self.last_direct_rest3d_virgin_ms;
        let rest_c = self.last_direct_rest3d_carve_ms;
        let hf_r = self.last_direct_hf_reset_ms;
        let hf_c = self.last_direct_hf_carve_ms;
        let occ = self.last_direct_occupancy_ms;
        let oct = self.last_direct_octree_ms;
        let oct_lookup = self.last_direct_octree_cache_lookup_ms;
        let disp = self.last_direct_dispatch_ms;
        // Exclusive: lookup is outside build; only count build in octree_ms.
        let accounted =
            rest_v + rest_c + hf_r + hf_c + occ + oct + oct_lookup + disp + mesh_ms + gpu_upload_ms;
        SeekRebuildProfile {
            rest3d_virgin_ms: rest_v,
            rest3d_carve_ms: rest_c,
            hf_reset_ms: hf_r,
            hf_carve_ms: hf_c,
            occupancy_ms: occ,
            octree_ms: oct,
            octree_build_ms: oct,
            octree_cache_lookup_ms: oct_lookup,
            octree_cache_hit: self.last_direct_octree_cache_hit,
            octree_cache_miss: self.last_direct_octree_cache_miss,
            octree_built: self.last_direct_octree_built,
            octree_skipped: self.last_direct_octree_skipped,
            octree_nodes: self.last_direct_octree_nodes,
            octree_leaves: self.last_direct_octree_leaves,
            dispatch_ms: disp,
            mesh_ms,
            gpu_upload_ms,
            accounted_ms: accounted,
            unaccounted_ms: (total_ms - accounted).max(0.0),
            total_ms,
            direct_same_pass: true,
            virgin_ms: rest_v,
            carve_ms: rest_c,
            heightfield_ms: hf_r + hf_c,
            occupied,
            virgin_occupied,
            remaining_mm3,
            display: self.rest_material_display(),
            actual_cell_mm: actual_cell,
            grid,
        }
    }

    #[cfg(test)]
    /// Full HeightField + RestVolume3D + mesh rebuild with **direct same-pass** timings.
    ///
    /// Phase 12.3: includes occupancy + octree exclusive times; `unaccounted_ms` must be small.
    pub fn rebuild_rest_material_profiled(
        &mut self,
        scene: &mut Scene,
        force_new_grid: bool,
    ) -> SeekRebuildProfile {
        let t0 = Instant::now();
        let t_disp = Instant::now();
        // Lightweight dispatch: resolve active path / cumulative end index.
        let _ = self.active_toolpath;
        let _ = self.toolpath_playback_order.len();
        self.last_direct_dispatch_ms = t_disp.elapsed().as_secs_f64() * 1000.0;
        self.rebuild_heightfield(force_new_grid);
        let actual_cell = self.last_direct_actual_cell;
        let grid = self.last_direct_grid;

        let t_m = Instant::now();
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        let mesh_ms = t_m.elapsed().as_secs_f64() * 1000.0;
        let total_ms = t0.elapsed().as_secs_f64() * 1000.0;

        let (occupied, virgin_occupied, remaining_mm3) = if let Some(r3) = self.rest3d.as_ref() {
            (
                r3.occupied_count(),
                r3.virgin_occupied_count(),
                r3.remaining_volume_mm3(),
            )
        } else {
            (0, 0, 0.0)
        };

        let profile = self.make_seek_profile(
            total_ms,
            mesh_ms,
            0.0,
            occupied,
            virgin_occupied,
            remaining_mm3,
            actual_cell,
            grid,
        );
        self.rest_material_stale = false;
        self.last_seek_profile = Some(profile.clone());
        profile
    }

    pub fn rebuild_occupancy(&mut self) {
        // Prefer 3D remaining when present (Phase 10); else HF extrusion.
        if let Some(r3) = self.rest3d.as_ref() {
            self.occupancy = Some(OccupancyGrid::from_rest_volume3d(
                r3,
                self.occupancy_resolution,
            ));
            return;
        }
        self.occupancy = self
            .heightfield
            .as_ref()
            .map(|hf| OccupancyGrid::from_heightfield(hf, self.occupancy_resolution));
    }

    /// Mark derived AdaptiveOctree as not current (Phase 12.4–12.6).
    ///
    /// Drops the published tree. In-flight workers are cancelled cooperatively;
    /// stale results are discarded on poll via request generation.
    pub fn invalidate_octree(&mut self) {
        self.octree = None;
        self.octree_cache_key = None;
        self.last_direct_octree_nodes = 0;
        self.last_direct_octree_leaves = 0;
        self.bump_octree_request_generation();
        if let Some(p) = self.octree_pending.as_ref() {
            p.cancel.store(true, AtomicOrdering::Release);
        }
        if !matches!(self.octree_lifecycle, OctreeLifecycle::Building { .. }) {
            self.octree_lifecycle = OctreeLifecycle::Missing;
        }
    }

    fn bump_octree_request_generation(&mut self) {
        self.octree_request_generation = self.octree_request_generation.saturating_add(1);
        self.octree_valid_generation = self.octree_request_generation;
        self.octree_async_timings.request_generation = self.octree_valid_generation;
    }

    pub fn octree_lifecycle(&self) -> &OctreeLifecycle {
        &self.octree_lifecycle
    }

    #[cfg(test)]
    pub fn octree_valid_generation(&self) -> u64 {
        self.octree_valid_generation
    }

    /// True iff session octree matches current RestVolume3D content + depth.
    pub fn octree_is_current(&self) -> bool {
        match self.rest3d.as_ref() {
            Some(r3) => match (&self.octree, &self.octree_cache_key) {
                (Some(_), Some(key)) => {
                    *key == OctreeBuildIdentity::from_rest3d(r3, self.octree_max_depth)
                }
                _ => false,
            },
            None => self.octree.is_some() && self.heightfield.is_some(),
        }
    }

    fn current_octree_identity(&self) -> Option<OctreeBuildIdentity> {
        self.rest3d
            .as_ref()
            .map(|r3| OctreeBuildIdentity::from_rest3d(r3, self.octree_max_depth))
    }

    /// After RestVolume3D/HF change: reuse octree on content hit, else invalidate;
    /// demand starts an **async** build (Phase 12.5 / 12.6).
    fn sync_octree_after_occupancy_change(&mut self) {
        let t_lookup = Instant::now();
        let demand = self.show_octree;
        let key_now = self.current_octree_identity();

        let hit = match (&self.octree, &self.octree_cache_key, &key_now) {
            (Some(_), Some(cached), Some(now)) if cached == now => true,
            _ => false,
        };
        self.last_direct_octree_cache_lookup_ms = t_lookup.elapsed().as_secs_f64() * 1000.0;
        self.octree_async_timings.cache_lookup_ms = self.last_direct_octree_cache_lookup_ms;
        self.last_direct_octree_cache_hit = hit;
        self.last_direct_octree_cache_miss = !hit;
        self.octree_async_timings.cache_hit = hit;
        self.octree_async_timings.cache_miss = !hit;

        if hit {
            self.last_direct_octree_ms = 0.0;
            self.last_direct_octree_built = false;
            self.last_direct_octree_skipped = !demand;
            if let Some(t) = self.octree.as_ref() {
                self.last_direct_octree_nodes = t.node_count();
                self.last_direct_octree_leaves = t.leaf_count;
            }
            if let Some(id) = key_now {
                self.octree_lifecycle = OctreeLifecycle::Ready {
                    identity: id,
                    request_generation: self.octree_valid_generation,
                };
            }
            return;
        }

        // Miss: drop stale published tree; invalidate prior request gens.
        self.octree = None;
        self.octree_cache_key = None;
        self.last_direct_octree_nodes = 0;
        self.last_direct_octree_leaves = 0;
        self.bump_octree_request_generation();
        if let Some(p) = self.octree_pending.as_ref() {
            p.cancel.store(true, AtomicOrdering::Release);
        }

        if !demand {
            self.last_direct_octree_ms = 0.0;
            self.last_direct_octree_built = false;
            self.last_direct_octree_skipped = true;
            if !matches!(self.octree_lifecycle, OctreeLifecycle::Building { .. }) {
                self.octree_lifecycle = OctreeLifecycle::Missing;
            }
            return;
        }

        self.last_direct_octree_skipped = false;
        let _ = self.request_octree_async();
    }

    /// Synchronous build (tests / reference). Prefer [`Self::ensure_octree`] in the GUI.
    pub fn build_octree_now(&mut self) {
        let t0 = Instant::now();
        if let Some(r3) = self.rest3d.as_ref() {
            let key = OctreeBuildIdentity::from_rest3d(r3, self.octree_max_depth);
            let tree = AdaptiveOctree::from_rest_volume3d(r3, self.octree_max_depth);
            self.last_direct_octree_nodes = tree.node_count();
            self.last_direct_octree_leaves = tree.leaf_count;
            self.octree = Some(tree);
            self.octree_cache_key = Some(key.clone());
            self.bump_octree_request_generation();
            self.octree_lifecycle = OctreeLifecycle::Ready {
                identity: key,
                request_generation: self.octree_valid_generation,
            };
        } else if let Some(hf) = self.heightfield.as_ref() {
            let tree = AdaptiveOctree::from_heightfield(hf, self.octree_max_depth);
            self.last_direct_octree_nodes = tree.node_count();
            self.last_direct_octree_leaves = tree.leaf_count;
            self.octree = Some(tree);
            self.octree_cache_key = None;
            self.octree_lifecycle = OctreeLifecycle::Missing;
        } else {
            self.octree = None;
            self.octree_cache_key = None;
            self.last_direct_octree_nodes = 0;
            self.last_direct_octree_leaves = 0;
            self.octree_lifecycle = OctreeLifecycle::Missing;
        }
        self.last_direct_octree_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_direct_octree_built = self.octree.is_some();
        self.octree_async_timings.build_ms = Some(self.last_direct_octree_ms);
    }

    /// Poll in-flight worker and publish or discard (GUI frame, non-blocking).
    pub fn poll_octree_async(&mut self) {
        let outcome = {
            let Some(pending) = self.octree_pending.as_ref() else {
                return;
            };
            match try_recv_pending(pending) {
                Ok(msg) => {
                    let wait_ms = pending.started.elapsed().as_secs_f64() * 1000.0;
                    Some(Ok((msg, wait_ms)))
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => None,
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    Some(Err(pending.request.clone()))
                }
            }
        };
        let Some(outcome) = outcome else {
            return;
        };
        self.octree_pending = None;
        self.octree_async_timings.worker_active = 0;
        match outcome {
            Err(req) => {
                if req.request_generation != self.octree_valid_generation {
                    self.octree_async_timings.results_discarded += 1;
                    self.octree_async_timings.stale_result_count += 1;
                    self.octree_async_timings.last_discard_reason = Some("stale_disconnect".into());
                    return;
                }
                self.octree_lifecycle = OctreeLifecycle::Failed {
                    identity: req.identity,
                    request_generation: req.request_generation,
                    error: "worker disconnected".into(),
                };
            }
            Ok((msg, wait_ms)) => {
                self.octree_async_timings
                    .worker_queue_and_build_wait_observed_ms = Some(wait_ms);
                self.octree_async_timings.build_ms = Some(msg.build_ms);
                if msg.cancelled {
                    self.octree_async_timings.workers_cancelled += 1;
                    self.octree_async_timings.results_discarded += 1;
                    self.octree_async_timings.last_discard_reason = Some("cancelled".into());
                    if !matches!(self.octree_lifecycle, OctreeLifecycle::Ready { .. })
                        && msg.request.request_generation == self.octree_valid_generation
                    {
                        self.octree_lifecycle = OctreeLifecycle::Missing;
                    }
                    return;
                }
                let t_val = Instant::now();
                let current = self.current_octree_identity();
                let gen_ok = msg.request.request_generation == self.octree_valid_generation;
                let id_ok = current.as_ref() == Some(&msg.request.identity);
                let ok = gen_ok && id_ok;
                self.octree_async_timings.result_validation_ms =
                    t_val.elapsed().as_secs_f64() * 1000.0;
                if !ok {
                    let t_d = Instant::now();
                    self.octree_async_timings.results_discarded += 1;
                    self.octree_async_timings.stale_result_count += 1;
                    self.octree_async_timings.last_discard_reason = Some(if !gen_ok {
                        "stale_generation".into()
                    } else {
                        "identity_mismatch".into()
                    });
                    self.octree_async_timings.discard_ms = t_d.elapsed().as_secs_f64() * 1000.0;
                    // Never overwrite a newer Ready with a stale result.
                    return;
                }
                match msg.result {
                    Ok(tree) => {
                        let t_p = Instant::now();
                        self.last_direct_octree_nodes = tree.node_count();
                        self.last_direct_octree_leaves = tree.leaf_count;
                        self.octree = Some(tree);
                        self.octree_cache_key = Some(msg.request.identity.clone());
                        self.octree_lifecycle = OctreeLifecycle::Ready {
                            identity: msg.request.identity,
                            request_generation: msg.request.request_generation,
                        };
                        self.last_direct_octree_ms = msg.build_ms;
                        self.last_direct_octree_built = true;
                        self.octree_async_timings.publish_ms = t_p.elapsed().as_secs_f64() * 1000.0;
                        self.octree_async_timings.result_transfer_ms =
                            self.octree_async_timings.publish_ms;
                    }
                    Err(e) => {
                        self.octree = None;
                        self.octree_cache_key = None;
                        self.octree_lifecycle = OctreeLifecycle::Failed {
                            identity: msg.request.identity,
                            request_generation: msg.request.request_generation,
                            error: e,
                        };
                    }
                }
            }
        }
    }

    /// Non-blocking request: cache hit / coalesce / spawn worker (max one active).
    ///
    /// Returns `true` if a **new** worker was started.
    pub fn request_octree_async(&mut self) -> bool {
        let t_req = Instant::now();
        self.poll_octree_async();
        let t_lookup = Instant::now();
        if self.octree_is_current() {
            self.last_direct_octree_cache_lookup_ms = t_lookup.elapsed().as_secs_f64() * 1000.0;
            self.octree_async_timings.cache_lookup_ms = self.last_direct_octree_cache_lookup_ms;
            self.last_direct_octree_cache_hit = true;
            self.last_direct_octree_cache_miss = false;
            self.octree_async_timings.cache_hit = true;
            self.octree_async_timings.cache_miss = false;
            self.last_direct_octree_built = false;
            self.octree_async_timings.request_ms = t_req.elapsed().as_secs_f64() * 1000.0;
            if let Some(id) = self.current_octree_identity() {
                self.octree_lifecycle = OctreeLifecycle::Ready {
                    identity: id,
                    request_generation: self.octree_valid_generation,
                };
            }
            return false;
        }
        self.last_direct_octree_cache_hit = false;
        self.last_direct_octree_cache_miss = true;
        self.octree_async_timings.cache_hit = false;
        self.octree_async_timings.cache_miss = true;
        self.last_direct_octree_cache_lookup_ms = t_lookup.elapsed().as_secs_f64() * 1000.0;
        self.octree_async_timings.cache_lookup_ms = self.last_direct_octree_cache_lookup_ms;

        let Some(identity) = self.current_octree_identity() else {
            // HF-only fallback: small sync build (rare).
            self.build_octree_now();
            self.octree_async_timings.request_ms = t_req.elapsed().as_secs_f64() * 1000.0;
            return self.last_direct_octree_built;
        };

        // Coalesce: same content identity already building under a valid pending.
        if let Some(pending) = self.octree_pending.as_ref() {
            if pending.request.identity == identity
                && pending.request.request_generation == self.octree_valid_generation
                && !pending.cancel.load(AtomicOrdering::Acquire)
            {
                self.octree_lifecycle = OctreeLifecycle::Building {
                    identity: identity.clone(),
                    request_generation: pending.request.request_generation,
                };
                self.octree_async_timings.request_ms = t_req.elapsed().as_secs_f64() * 1000.0;
                return false;
            }
            // Different content or invalidated: cancel old, replace pending.
            pending.cancel.store(true, AtomicOrdering::Release);
            self.octree_async_timings.workers_cancelled += 1;
        }

        let Some(r3) = self.rest3d.as_ref() else {
            self.octree_async_timings.request_ms = t_req.elapsed().as_secs_f64() * 1000.0;
            return false;
        };
        let t_snap = Instant::now();
        let snap = Arc::new(r3.clone());
        let snap_ms = t_snap.elapsed().as_secs_f64() * 1000.0;
        let shared = r3.shares_occupied_storage_with(snap.as_ref());
        self.octree_async_timings.snapshot_ms = snap_ms;
        self.octree_async_timings.snapshot_bytes = if shared {
            0
        } else {
            r3.occupied_storage_bytes()
        };
        self.octree_async_timings.snapshot_shared = shared;

        self.bump_octree_request_generation();
        let request = OctreeBuildRequest {
            identity: identity.clone(),
            request_generation: self.octree_valid_generation,
        };
        let cancel = Arc::new(AtomicBool::new(false));
        // Drop previous pending listener (orphan worker finishes; result discarded).
        self.octree_pending = Some(spawn_octree_worker(
            snap,
            request.clone(),
            Arc::clone(&cancel),
        ));
        self.octree_lifecycle = OctreeLifecycle::Building {
            identity,
            request_generation: request.request_generation,
        };
        self.octree_async_timings.builds_started += 1;
        self.octree_async_timings.worker_active = 1;
        self.octree_async_timings.worker_peak = self.octree_async_timings.worker_peak.max(1);
        self.octree_async_timings.request_ms = t_req.elapsed().as_secs_f64() * 1000.0;
        self.last_direct_octree_built = false;
        true
    }

    #[cfg(test)]
    /// Blocking ensure for tests — waits for async result or builds synchronously.
    pub fn ensure_octree_blocking(&mut self) -> bool {
        if self.octree_is_current() {
            return false;
        }
        if self.request_octree_async() || self.octree_pending.is_some() {
            let deadline = Instant::now() + std::time::Duration::from_secs(120);
            while Instant::now() < deadline {
                self.poll_octree_async();
                if self.octree_is_current()
                    || matches!(self.octree_lifecycle, OctreeLifecycle::Failed { .. })
                {
                    break;
                }
                std::thread::sleep(std::time::Duration::from_millis(2));
            }
            return self.octree_is_current();
        }
        self.build_octree_now();
        self.octree_is_current()
    }

    /// Drop the pending-result listener and cancel the worker (Phase 12.6).
    pub fn clear_octree_pending(&mut self) {
        if let Some(p) = self.octree_pending.as_ref() {
            p.cancel.store(true, AtomicOrdering::Release);
            self.octree_async_timings.workers_cancelled += 1;
        }
        self.octree_pending = None;
        self.octree_async_timings.worker_active = 0;
        self.bump_octree_request_generation();
        if matches!(self.octree_lifecycle, OctreeLifecycle::Building { .. })
            && !self.octree_is_current()
        {
            self.octree_lifecycle = OctreeLifecycle::Missing;
        }
    }

    /// Force rebuild (UI depth change). Invalidates published tree; starts async build.
    pub fn rebuild_octree(&mut self) {
        self.invalidate_octree();
        self.clear_octree_pending();
        let _ = self.request_octree_async();
    }

    /// Upload / refresh RemainingStock scene mesh (3D Occupancy or HeightField).
    ///
    /// Empty Occupancy → empty mesh (no dummy vertices). GPU upload is skipped for
    /// empty buffers. Visibility is suppressed while [`Self::rest_material_stale`].
    pub fn push_remaining_mesh(&mut self, scene: &mut Scene) -> bool {
        scene.ensure_default_materials();
        let mesh_id = self
            .remaining_mesh_id
            .unwrap_or_else(|| MeshId(9_000_000 + self.ids.next()));
        self.remaining_mesh_id = Some(mesh_id);

        if let Some(r3) = self.rest3d.as_ref().filter(|_| self.remaining_mesh_from_rest3d) {
            let bounds = r3.bounds;
            if self.sync_radial(scene, mesh_id, false).is_some() {
                self.show_rest_object(scene, mesh_id, Some(bounds));
                let mat = if scene.mesh_colors.contains_key(&mesh_id) { MaterialId(10) } else { Scene::default_material_for(ObjectKind::RemainingStock) };
                if let Some(oid) = self.remaining_object {
                    let _ = scene.set_material(oid, mat);
                }
                return true;
            }
        } else {
            self.drop_radial(scene);
        }

        let mut colors = None;
        let (mesh, bounds, occupied) = if self.remaining_mesh_from_rest3d {
            if let Some(r3) = self.rest3d.as_ref() {
                let occ = r3.occupied_count();
                let (m, c) = rest_display_mesh(
                    r3,
                    scene,
                    mesh_id,
                    self.rest_compare_colors,
                    &mut self.part_dexels,
                    &self.part_compare,
                );
                colors = c;
                (m, Some(r3.bounds), occ)
            } else if let Some(hf) = self.heightfield.as_ref() {
                (
                    hf.to_render_mesh(mesh_id),
                    Some(hf.world_aabb()),
                    usize::MAX,
                )
            } else {
                self.clear_remaining_mesh(scene);
                return false;
            }
        } else if let Some(hf) = self.heightfield.as_ref() {
            (
                hf.to_render_mesh(mesh_id),
                Some(hf.world_aabb()),
                usize::MAX,
            )
        } else {
            self.clear_remaining_mesh(scene);
            return false;
        };
        // Empty mesh is valid; never invent vertices. Renderer skips empty GPU upload.
        // M42: with no occupied cell the mesh may only show dexel material (thin
        // layers below a cell centre) — never invented vertices.
        debug_assert!(
            occupied != 0
                || mesh.vertices.is_empty()
                || self.rest3d.as_ref().is_some_and(|r| r.has_dexel_material()),
            "empty Occupancy must not produce remaining-stock triangles"
        );
        scene.render_meshes.insert(mesh_id, mesh);
        self.show_rest_object(scene, mesh_id, bounds);
        set_rest_colors(scene, self.remaining_object, mesh_id, colors);
        true
    }

    /// The scene object of the rest material over its mesh.
    fn show_rest_object(&mut self, scene: &mut Scene, mesh_id: MeshId, bounds: Option<Aabb>) {
        let visible = self.show_remaining_mesh && !self.rest_material_stale;
        if let Some(oid) = self.remaining_object {
            if let Some(obj) = scene.get_mut(oid) {
                obj.mesh_id = Some(mesh_id);
                obj.bounding_box = bounds;
                obj.transform = Transform3::identity();
                obj.visible = visible;
            }
        } else {
            let oid = Self::alloc_scene_id(scene);
            let _ = scene.add(
                SceneObject::new(oid, t!("session.remaining_stock"), ObjectKind::RemainingStock)
                    .with_mesh(mesh_id)
                    .with_material(Scene::default_material_for(ObjectKind::RemainingStock))
                    .with_bounds(bounds),
            );
            self.remaining_object = Some(oid);
            if let Some(obj) = scene.get_mut(oid) {
                obj.visible = visible;
            }
        }
        // Stock AABB wire is reference geometry only (not remaining material).
        if let Some(oid) = self.stock_object {
            let emptyish = matches!(
                self.rest_material_display(),
                RestMaterialDisplayKind::Empty | RestMaterialDisplayKind::NearEmpty
            );
            let show_wire = self.show_stock || (self.show_stock_wire_reference && emptyish);
            let _ = scene.set_visible(oid, show_wire);
        }
        self.remaining_mesh_gpu_dirty = true;
    }

    /// M76 — remove one toolpath (deleted operation): its scene object, the
    /// path and every per-path cache; the material views are rebuilt.
    pub fn remove_toolpath(&mut self, scene: &mut Scene, tid: ToolpathId) {
        self.remove_toolpaths(scene, &[tid]);
    }

    pub fn clear_toolpaths(&mut self, scene: &mut Scene) {
        // In machining order: the oldest kept path leaves first.
        let mut ids: Vec<ToolpathId> = self.toolpaths.keys().copied().collect();
        ids.sort_unstable_by_key(|t| t.0);
        for id in ids {
            self.take_out(scene, id);
        }
        for (_, oid) in std::mem::take(&mut self.toolpath_objects) {
            let _ = scene.remove(oid);
        }
        self.path_origins.clear();
        self.toolpath_frames.clear();
        self.toolpath_playback_order.clear();
        self.toolpath_tool_radius.clear();
        self.toolpath_flute_length.clear();
        self.toolpath_removal_profile.clear();
        self.last_finishing_quality = None;
        self.last_finishing_refinement = None;
        self.last_surface_domain_faces = None;
        self.last_surface_domain_regions = None;
        self.last_surface_domain_reachable = None;
        self.active_toolpath = None;
        self.playback.reset();
        self.clear_collision_diagnostic();
        self.wcs_place_offset = None;
        self.last_toolpath_gen_failed = 0;
        self.heightfield_path_cached = None;
        self.safety_overlay.clear();
        self.pocket_diagnoses.clear();
        self.pocket_export_ok.clear();
    }

    /// Bore that stays too small: the drill of `op` is thinner than the bore and
    /// no other current path on the same hole finishes it.
    pub fn undersized_hole(
        &self,
        engine: &CamEngine,
        op: &crate::cam::operations::CamOperation,
    ) -> Option<String> {
        let (d, bore) = self.unfinished_bore(engine, op)?;
        op.bore_finish.is_none().then(|| {
            t!("session.undersized_bore", d = format!("{d:.2}"), bore = format!("{bore:.2}"))
        })
    }

    /// M36 — parameters of the entry / engagement guard for `job`.
    fn guard_params(&self, job: &crate::cam::toolpath_job::ToolpathJobSpec, drilling: bool) -> crate::cam::engagement_guard::GuardParams {
        crate::cam::engagement_guard::GuardParams {
            tool_radius: job.tool.diameter * 0.5,
            stepdown: job.stepdown,
            profile: RemovalProfile::from_tool(&job.tool),
            tool_axis_world: crate::cam::toolpath_gen::cut_approach_for_job(job),
            removal_step: self
                .stock
                .as_ref()
                .map(|s| (s.size().x / self.plan_field_resolution() as f64).max(0.2))
                .unwrap_or(1.0),
            // M57: operation Bohren AND an axially cutting tool. V-Carving
            // (accepted 2026-12-19): the point enters along the V and plunges
            // at each piece of centre line, as V-Carving does elsewhere; the
            // stepdown rule still holds.
            allow_plunge: (drilling && job.tool.may_enter_axially())
                || (job.operation_kind == crate::cam::operations::OperationKind::VCarving && job.tool.engraving_cone().is_some()),
            max_ramp_tan: 0.0,
            helix_min_ratio: 0.0,
            helix_max_ratio: None,
            outside_clearance: job.entry.outside_clearance_mm(job.tool.diameter),
            // Gewindefräsen: the thread ring is the cut.
            thread_ring: crate::cam::thread::ring_of(job)
                .map(|z| {
                    // A z-map has one height per column: the widest annulus.
                    let (r_in, r_out) = z.widest();
                    crate::cam::engagement_guard::ThreadRing { center_world: z.c, r_in, r_out }
                })
                // Reiben: the allowance ring is the cut, the core is judged.
                .or_else(|| crate::cam::reaming::ring_of(job)),
            row_depth: None,
            strip_depth: None,
        }
        .with_tool_limits(&job.tool)
    }

    /// Note on a bore that is brought to size elsewhere, with a plausibility
    /// warning.
    fn bore_finish_note(
        &self,
        engine: &CamEngine,
        op: &crate::cam::operations::CamOperation,
    ) -> Option<String> {
        let (d, bore) = self.unfinished_bore(engine, op)?;
        let how = op.bore_finish?;
        let warn = how
            .warning(d, bore)
            .map_or(String::new(), |w| t!("session.bore_finish_warning", w = w));
        Some(t!(
            "session.bore_finish",
            how = how.label_de(),
            d = format!("{d:.2}"),
            bore = format!("{bore:.2}"),
            warn = warn
        ))
    }

    /// (drill Ø, bore Ø) of a drilled bore that stays too small.
    fn unfinished_bore(
        &self,
        engine: &CamEngine,
        op: &crate::cam::operations::CamOperation,
    ) -> Option<(f64, f64)> {
        use crate::cam::operations::OperationKind as K;
        const TOL_MM: f64 = 0.05;
        if op.kind != K::Drilling || op.helix_bore {
            return None;
        }
        let f = engine.features.iter().find(|f| f.id == op.feature_id)?;
        if f.kind != crate::cam::feature::FeatureKind::Hole {
            return None;
        }
        // The bore itself is the narrowest step; wider ones are counterbores.
        let bore = f
            .hole_steps
            .iter()
            .map(|s| s.diameter)
            .filter(|d| *d > 1e-6)
            .reduce(f64::min)
            .unwrap_or(f.dimensions.primary);
        let drill = |o: &crate::cam::operations::CamOperation| {
            o.tool_id.and_then(|t| self.tools.get(&t)).map(|t| t.diameter)
        };
        let d = drill(op)?;
        if d >= bore - TOL_MM {
            return None;
        }
        let finished = engine.operations.iter().any(|o| {
            o.id != op.id
                && o.feature_id == op.feature_id
                && o.enabled
                && !self.outdated_ops.contains(&o.id)
                && o.toolpath_id.is_some_and(|t| self.toolpaths.contains_key(&t))
                && match o.kind {
                    K::Drilling => {
                        (o.helix_bore && !o.bore_floor) || drill(o).is_some_and(|d| (d - bore).abs() <= TOL_MM)
                    }
                    K::PocketMilling | K::ContourMilling => true,
                    // Reiben with a reamer of the bore's size.
                    K::Reaming => drill(o).is_some_and(|d| (d - bore).abs() <= TOL_MM),
                    _ => false,
                }
        });
        (!finished).then_some((d, bore))
    }

    /// Steps of the hole wider than its bore (counterbore, countersink) that no
    /// current operation machines, unless the operation says they are made
    /// elsewhere.
    pub fn open_hole_steps(
        &self,
        engine: &CamEngine,
        op: &crate::cam::operations::CamOperation,
    ) -> Option<String> {
        use crate::cam::operations::OperationKind as K;
        const TOL_MM: f64 = 0.05;
        if op.kind != K::Drilling || op.steps_elsewhere {
            return None;
        }
        let f = engine.features.iter().find(|f| f.id == op.feature_id)?;
        if f.kind != crate::cam::feature::FeatureKind::Hole {
            return None;
        }
        let bore = f
            .hole_steps
            .iter()
            .map(|s| s.diameter)
            .filter(|d| *d > 1e-6)
            .reduce(f64::min)?;
        let cone = f.taper_angle_deg.is_some();
        let made = |dia: f64| {
            engine.operations.iter().any(|o| {
                o.feature_id == op.feature_id
                    && o.enabled
                    && !self.outdated_ops.contains(&o.id)
                    && o.toolpath_id.is_some_and(|t| self.toolpaths.contains_key(&t))
                    && o.tool_id.and_then(|t| self.tools.get(&t)).is_some_and(|t| {
                        let chamfer = t.kind.normalize(t.corner_radius)
                            == crate::cam::tool::ToolKind::ChamferMill;
                        match o.kind {
                            _ if cone => chamfer,
                            K::Drilling => !o.helix_bore && (t.diameter - dia).abs() <= TOL_MM,
                            K::PocketMilling | K::ContourMilling => true,
                            _ => false,
                        }
                    })
            })
        };
        let open: Vec<String> = f
            .hole_steps
            .iter()
            .filter(|s| s.depth.abs() > 1e-6 && s.diameter > bore + TOL_MM && !made(s.diameter))
            .map(|s| format!("Ø{:.2}×{:.2}", s.diameter, s.depth.abs()))
            .collect();
        (!open.is_empty()).then(|| {
            if cone {
                t!("session.open_countersink", list = open.join(", "))
            } else {
                t!("session.open_step", list = open.join(", "))
            }
        })
    }

    /// Refuses the export of an undersized bore, see [`Self::undersized_hole`].
    pub fn assert_hole_export_allowed(
        &self,
        toolpath_id: ToolpathId,
        engine: &CamEngine,
    ) -> Result<(), String> {
        match engine
            .operations
            .iter()
            .find(|o| o.toolpath_id == Some(toolpath_id))
            .and_then(|o| {
                self.undersized_hole(engine, o)
                    .or_else(|| self.open_hole_steps(engine, o))
            })
        {
            Some(why) => Err(t!("session.export_blocked", why = why)),
            None => Ok(()),
        }
    }

    /// Phase 14.32.5 — refuse pocket NC export unless FullyMachined (+ diagnosis present).
    ///
    /// Non-pocket toolpaths return Ok(()). Missing diagnosis for a pocket-tagged
    /// toolpath is fail-closed.
    pub fn assert_pocket_export_allowed(
        &self,
        toolpath_id: ToolpathId,
        engine: Option<&CamEngine>,
    ) -> Result<(), String> {
        let is_pocket_op = engine
            .map(|e| {
                e.operations.iter().any(|op| {
                    op.toolpath_id == Some(toolpath_id)
                        && matches!(
                            op.kind,
                            crate::cam::operations::OperationKind::PocketMilling
                        )
                })
            })
            .unwrap_or(false);
        let has_diag = self
            .pocket_diagnoses
            .values()
            .any(|d| d.toolpath_id == Some(toolpath_id));
        if !is_pocket_op && !has_diag && !self.pocket_export_ok.contains_key(&toolpath_id) {
            return Ok(());
        }
        match self.pocket_export_ok.get(&toolpath_id).copied() {
            Some(true) => {
                if let Some(d) = self
                    .pocket_diagnoses
                    .values()
                    .find(|d| d.toolpath_id == Some(toolpath_id))
                {
                    if !d.exportable
                        || d.verdict
                            != crate::cam::pocket_strategy::PocketMachiningVerdict::FullyMachined
                    {
                        return Err(t!(
                            "session.pocket_export_blocked_verdict",
                            verdict = d.verdict.label_de(),
                            msg = d.message
                        ));
                    }
                }
                Ok(())
            }
            Some(false) => {
                let detail = self
                    .pocket_diagnoses
                    .values()
                    .find(|d| d.toolpath_id == Some(toolpath_id))
                    .map(|d| format!("{} — {}", d.verdict.label_de(), d.message))
                    .unwrap_or_else(|| t!("session.not_fully_machined").into());
                Err(t!("session.pocket_export_blocked", detail = detail))
            }
            None => {
                // E.g. after loading a project: the release lives with the
                // computed path (2026-12-05: say what to do).
                Err(t!("session.pocket_export_no_diagnosis").into())
            }
        }
    }

    /// Pocket diagnosis for the selected / active operation (GUI).
    pub fn pocket_diagnosis_for_op(
        &self,
        op: OperationId,
    ) -> Option<&crate::cam::pocket_strategy::PocketGuiDiagnosis> {
        self.pocket_diagnoses.get(&op)
    }

    /// Drop model-derived CAM after a new STEP import (stock, bahnen, simulation).
    /// Keeps the tool library / session tool specs; recreates table + tool meshes.
    pub fn reset_for_new_document(&mut self, scene: &mut Scene) -> Result<(), SceneError> {
        self.parked.clear();
        self.path_origins.clear();
        self.toolpaths.clear();
        self.toolpath_objects.clear();
        self.active_toolpath = None;
        self.safety_overlay.clear();
        self.playback.reset();
        self.clear_collision_diagnostic();
        self.wcs_place_offset = None;
        self.collision = None;
        self.holder_colliding = false;
        self.collision_zone = None;
        self.tip_clearance = None;
        self.tip_part_distance = None;
        self.tip_axis_hit = None;
        self.tip_octree_clearance = None;

        self.stock = None;
        self.stock_object = None;
        self.plate = None;
        self.heightfield = None;
        self.occupancy = None;
        self.invalidate_octree();
        self.heightfield_progress_cached = -1.0;
        self.clear_remaining_mesh(scene);

        self.tool_objects.clear();
        self.holder_object = None;
        if let Some(mid) = self.holder_mesh_id.take() {
            scene.render_meshes.remove(&mid);
        }
        if let Some(mid) = self.tool_mesh_id.take() {
            scene.render_meshes.remove(&mid);
        }

        // Only the shown tool goes onto the fresh scene (with its holder) —
        // the one shown before if it fits the process, else the lowest
        // fitting one: plasma keeps the torch, never a spindle.
        let shown = self.active_tool.filter(|id| self.tools.get(id).is_some_and(|t| self.tool_fits_process(t)));
        let id = shown.or_else(|| {
            self.tools
                .iter()
                .filter(|(_, t)| self.tool_fits_process(t))
                .map(|(id, _)| *id)
                .min_by_key(|id| id.0)
        });
        let id = id.or(self.active_tool.filter(|id| self.tools.contains_key(id)));
        if let Some(id) = id {
            self.ensure_tool_scene(scene, id)?;
        }

        self.machine_table_object = None;
        self.fixture_objects.clear();
        for mid in self.fixture_mesh_ids.drain(..) {
            scene.render_meshes.remove(&mid);
        }
        // The chuck's ids belonged to the old scene (an id there may be a
        // part object in the new one).
        self.chuck_object = None;
        self.chuck_mesh_id = None;
        let _ = self.add_machine_table(scene);
        Ok(())
    }

    pub fn to_project(&self, step_path: Option<PathBuf>, scene: &Scene) -> CamProjectFile {
        let mut fixture_transforms = Vec::new();
        for &id in &self.fixture_objects {
            if let Some(obj) = scene.get(id) {
                fixture_transforms.push(obj.transform);
            }
        }
        let table_transform = self
            .machine_table_object
            .and_then(|id| scene.get(id).map(|o| o.transform));

        CamProjectFile {
            body_roles: Vec::new(),
            clampings: Vec::new(),
            active_clamping: 0,
            version: CAM_PROJECT_VERSION,
            step_path,
            toolpaths: self.toolpaths.values().cloned().collect(),
            tools: self.tools.values().cloned().collect(),
            stock: self.stock.clone(),
            material: Some(self.library_material),
            active_toolpath: self.active_toolpath,
            active_tool: self.active_tool,
            playback: PlaybackSnapshot {
                progress: self.playback.progress,
                speed: self.playback.speed,
                loop_playback: self.playback.loop_playback,
                use_feed_time: self.playback.use_feed_time,
                time_scale: self.playback.time_scale,
                pause_on_m0: self.playback.pause_on_m0,
                pause_on_m1: self.playback.pause_on_m1,
            },
            view: ViewSnapshot {
                show_stock: self.show_stock,
                show_tool_mesh: self.show_tool_mesh,
                show_tool_holder: self.show_tool_holder,
                show_tool_preview: self.show_tool_preview,
                show_machining_progress: self.show_machining_progress,
                show_remaining_mesh: self.show_remaining_mesh,
                show_heightfield_wire: self.show_heightfield_wire,
                show_occupancy: self.show_occupancy,
                show_octree: self.show_octree,
                show_path_scan_markers: self.show_path_scan_markers,
                show_program_stops: self.show_program_stops,
                show_feed_colors: self.show_feed_colors,
                show_tool_changes: self.show_tool_changes,
                show_collision_zone: self.show_collision_zone,
                show_machine_table: self.show_machine_table,
                show_fixtures: self.show_fixtures,
                show_clearance_plane: self.show_clearance_plane,
                heightfield_resolution: self.heightfield_resolution,
                occupancy_resolution: self.occupancy_resolution,
                octree_max_depth: self.octree_max_depth,
                clearance_enabled: self.clearance_enabled,
                clearance_z: self.clearance_z,
                clearance_offset: self.clearance_offset,
                show_work_envelope: self.show_work_envelope,
                work_envelope_enabled: self.work_envelope_enabled,
                work_envelope_margin: 0.0,
                work_envelope: self.work_envelope,
                show_wcs: self.show_wcs,
                wcs_origin: [self.wcs_origin.x, self.wcs_origin.y, self.wcs_origin.z],
                wcs_place_offset: self.wcs_place_offset.map(|o| [o.x, o.y, o.z]),
                auto_place_on_wcs: self.auto_place_on_wcs,
                rotary_mount: self.rotary_mount,
            },
            machine: MachineSnapshot {
                include_table: self.machine_table_object.is_some(),
                include_fixtures: !self.fixture_objects.is_empty(),
                fixture_transforms,
                table_transform,
                plate: self.plate,
                clamping: self.clamping.clone(),
                table_top: self.table_base,
            },
            cam_plan: None,
            workpiece: None,
        }
    }

    /// Replace CAM content from a project file (keeps current CAD scene).
    pub fn apply_project(
        &mut self,
        scene: &mut Scene,
        project: &CamProjectFile,
    ) -> Result<(), CamProjectError> {
        if project.version < crate::cam::project::CAM_PROJECT_VERSION_MIN
            || project.version > CAM_PROJECT_VERSION
        {
            return Err(CamProjectError::Version(project.version));
        }

        self.clear_toolpaths(scene);
        self.clear_stock(scene);
        self.library_material = project.material.unwrap_or_default();
        self.plate = project.machine.plate;
        self.tools.clear();
        self.tool_objects.clear();
        self.active_tool = None;
        self.tool_mesh_id = None;
        self.holder_mesh_id = None;
        if let Some(hid) = self.holder_object.take() {
            let _ = scene.remove(hid);
        }

        for tp in &project.toolpaths {
            self.add_toolpath(tp.clone(), scene)
                .map_err(|e| CamProjectError::Other(e.to_string()))?;
        }

        for tool in &project.tools {
            self.add_tool_spec(scene, tool.clone())
                .map_err(|e| CamProjectError::Other(e.to_string()))?;
        }

        let max_tid = project
            .toolpaths
            .iter()
            .map(|t| t.id.0)
            .chain(project.tools.iter().map(|t| t.id.0))
            .max()
            .unwrap_or(0);
        self.ids.bump_at_least(max_tid);

        if let Some(stock) = &project.stock {
            // Preserve Occupancy / OrientedBox from saved projects (not AABB-only).
            self.set_stock_box(scene, stock.clone())
                .map_err(|e| CamProjectError::Other(e.to_string()))?;
        }

        if project.machine.include_table {
            let _ = self.add_machine_table(scene);
            if let (Some(oid), Some(t)) =
                (self.machine_table_object, project.machine.table_transform)
            {
                let _ = scene.set_transform(oid, t);
            }
        }
        self.clamping = project.machine.clamping.clone();
        // Where the table stood: `AppState::follow_table` moves the workpiece.
        self.table_base = project.machine.table_top;
        if project.machine.include_fixtures {
            let _ = self.add_fixtures(scene);
            for (i, &oid) in self.fixture_objects.iter().enumerate() {
                if let Some(t) = project.machine.fixture_transforms.get(i) {
                    let _ = scene.set_transform(oid, *t);
                }
            }
        }

        self.active_toolpath = project
            .active_toolpath
            .or_else(|| self.toolpaths.keys().next().copied());
        self.active_tool = project
            .active_tool
            .or_else(|| self.tools.keys().next().copied());

        self.playback = ToolpathPlayback {
            progress: project.playback.progress.clamp(0.0, 1.0),
            playing: false,
            speed: project.playback.speed.max(0.1),
            loop_playback: project.playback.loop_playback,
            use_feed_time: project.playback.use_feed_time,
            time_scale: project.playback.time_scale.clamp(0.1, 1000.0),
            pause_on_m0: project.playback.pause_on_m0,
            pause_on_m1: project.playback.pause_on_m1,
            reached_end: false,
        };

        let v = &project.view;
        self.show_stock = v.show_stock;
        self.show_tool_mesh = v.show_tool_mesh;
        self.show_tool_holder = v.show_tool_holder;
        self.show_tool_preview = v.show_tool_preview;
        self.show_machining_progress = v.show_machining_progress;
        self.show_remaining_mesh = v.show_remaining_mesh;
        self.show_heightfield_wire = v.show_heightfield_wire;
        self.show_occupancy = v.show_occupancy;
        self.show_octree = v.show_octree;
        self.show_path_scan_markers = v.show_path_scan_markers;
        self.show_program_stops = v.show_program_stops;
        self.show_feed_colors = v.show_feed_colors;
        self.show_tool_changes = v.show_tool_changes;
        self.show_collision_zone = v.show_collision_zone;
        self.show_machine_table = v.show_machine_table;
        self.show_fixtures = v.show_fixtures;
        self.show_clearance_plane = v.show_clearance_plane;
        self.clearance_enabled = v.clearance_enabled;
        self.clearance_z = v.clearance_z;
        self.clearance_offset = v.clearance_offset.max(0.0);
        self.show_work_envelope = v.show_work_envelope;
        self.work_envelope_enabled = v.work_envelope_enabled;
        self.rotary_mount = v.rotary_mount;
        // The chuck's jaws on the clamped part (or closed).
        self.sync_chuck_object(scene);
        // The envelope is machine data now (saved projects' boxes ignored).
        self.sync_work_envelope();
        self.show_wcs = v.show_wcs;
        self.wcs_origin = glam::dvec3(v.wcs_origin[0], v.wcs_origin[1], v.wcs_origin[2]);
        self.wcs_place_offset = v.wcs_place_offset.map(|o| glam::dvec3(o[0], o[1], o[2]));
        self.auto_place_on_wcs = v.auto_place_on_wcs;
        self.heightfield_resolution = v.heightfield_resolution.clamp(8, 128);
        self.occupancy_resolution = v.occupancy_resolution.clamp(8, 32);
        self.octree_max_depth = v.octree_max_depth.clamp(2, 7);

        self.rebuild_heightfield(true);
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        self.sync_machine_visibility(scene);
        self.remaining_mesh_gpu_dirty = true;
        self.tool_mesh_gpu_dirty = true;
        self.machine_mesh_gpu_dirty = true;
        Ok(())
    }
}

#[cfg(test)]
mod project_tests {
    use super::*;
    use crate::cam::toolpath::{MotionType, ToolpathPoint};
    use crate::scene::object_id::{ToolId, ToolpathId};

    /// M48: the planning field read from the 3D rest volume shows the slot
    /// floor over the slot and the stock top elsewhere, in CutFrame-local Z.
    #[test]
    fn m48_rest3d_top_field_reads_dexel_tops() {
        use crate::cam::stock::StockBox;
        use crate::geometry::bounding_box::Aabb;
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(60.0, 40.0, 20.0),
            },
            0.0,
        );
        let mut vol = RestVolume3D::from_stock_ex(&stock, 2.0, 128);
        let slot = Toolpath::new(
            ToolpathId(1),
            "slot",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 14.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(50.0, 20.0, 14.0), MotionType::Feed),
            ],
        );
        vol.apply_toolpath_append(&slot, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 20.0);
        let frame = CutFrame::from_approach(dvec3(30.0, 20.0, 10.0), DVec3::Z);
        let hf = rest3d_top_field(&vol, &stock, 64, &frame);
        let at = |x: f64, y: f64| {
            let f = hf.world_tip_to_field(dvec3(x, y, 0.0));
            hf.sample_z(f.x, f.y).unwrap()
        };
        // Slot floor 14 → local 4; untouched top 20 → local 10.
        assert!((at(30.0, 20.0) - 4.0).abs() < 1e-6, "{}", at(30.0, 20.0));
        assert!((at(30.0, 5.0) - 10.0).abs() < 1e-6, "{}", at(30.0, 5.0));
        // A cell straddling the slot edge keeps the higher material (conservative).
        assert!(at(30.0, 24.2) >= 4.0);
    }

    #[test]
    fn round_trip_cam_project() {
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        let tp = Toolpath::new(
            ToolpathId(1),
            "t",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(10.0, 0.0, 2.0), MotionType::Feed),
            ],
        );
        cam.add_toolpath(tp, &mut scene).unwrap();
        cam.set_stock_from_aabb(
            &mut scene,
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(20.0, 20.0, 10.0),
            },
            0.0,
        )
        .unwrap();
        let _ = cam.add_default_end_mill(&mut scene, 10.0);
        let _ = cam.add_machine_table(&mut scene);
        let _ = cam.add_fixtures(&mut scene);
        cam.playback.progress = 0.35;

        let proj = cam.to_project(None, &scene);
        let text = serde_json::to_string_pretty(&proj).unwrap();
        let loaded: CamProjectFile = serde_json::from_str(&text).unwrap();

        let mut scene2 = Scene::new();
        let mut cam2 = CamSession::new();
        cam2.apply_project(&mut scene2, &loaded).unwrap();
        assert_eq!(cam2.toolpaths.len(), 1);
        assert!(cam2.stock.is_some());
        assert!((cam2.playback.progress - 0.35).abs() < 1e-9);
        assert_eq!(cam2.fixture_object_ids().len(), 2);
        assert!(cam2.machine_table_object_id().is_some());
        assert!(!cam2.tools.is_empty());
        let _ = ToolId(0);
    }

    /// No table on the plasma cutter: the work envelope stands on the
    /// machine zero (XY 0, Z 0), not on a table under the stock; parts are
    /// centred on the machine zero. On the mill it follows the table.
    #[test]
    fn without_a_table_nothing_stands_on_one() {
        use crate::cam::plasma::MachineProcess;
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        cam.tool_library.machine.work_envelope = Some(crate::cam::tool_library::WorkEnvelope {
            x_min: -300.0,
            x_max: 300.0,
            y_min: -200.0,
            y_max: 200.0,
            z_min: 0.0,
            z_max: 150.0,
        });
        let lifted = Aabb { min: dvec3(10.0, 10.0, 7.0), max: dvec3(130.0, 90.0, 9.0) };
        cam.set_stock_from_aabb(&mut scene, lifted, 0.0).unwrap();
        // Mill with the table shown: the table takes its 20 mm of the travel,
        // Z 0 is its top — wherever the stock lies.
        cam.tool_library.machine.process = MachineProcess::Milling;
        cam.show_machine_table = true;
        cam.sync_work_envelope();
        let env = cam.work_envelope.unwrap();
        assert_eq!(env.min, dvec3(-300.0, -200.0, 0.0));
        assert_eq!(env.max, dvec3(300.0, 200.0, 130.0));
        // Table switched off: the whole travel from Z 0.
        cam.show_machine_table = false;
        cam.sync_work_envelope();
        assert_eq!(cam.work_envelope.unwrap().min.z, 0.0);
        assert_eq!(cam.work_envelope.unwrap().max.z, 150.0);
        cam.show_machine_table = true;
        cam.tool_library.machine.process = MachineProcess::Plasma;
        cam.sync_work_envelope();
        let env = cam.work_envelope.unwrap();
        assert_eq!(env.min, dvec3(-300.0, -200.0, 0.0));
        assert_eq!(env.max, dvec3(300.0, 200.0, 150.0));
        assert_eq!(cam.placement_centre(), DVec3::ZERO);
        assert!(!cam.table_shown());
        assert!(cam.checked_table_object().is_none());
    }

    /// An entered machine zero: the travel is in machine coordinates and
    /// lands on the table through it. A machine homed to X0 Y0 at the back
    /// left corner, Z 200 on top: its zero lies 300 left, 450 behind the
    /// table centre and 150 above the table top (measured on the machine).
    #[test]
    fn machine_zero_places_the_travel() {
        let mut cam = CamSession::new();
        cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        cam.show_machine_table = true;
        cam.tool_library.machine.work_envelope = Some(crate::cam::tool_library::WorkEnvelope {
            x_min: 0.0,
            x_max: 600.0,
            y_min: -900.0,
            y_max: 0.0,
            z_min: -150.0,
            z_max: 50.0,
        });
        cam.sync_work_envelope();
        // Not entered: about the table centre, from its top (as before).
        assert_eq!(cam.machine_zero_in_scene(), dvec3(0.0, 0.0, -crate::cam::machine::T_SLOT_TABLE_Z));
        // An own table size: shown, checked and taken from the envelope alike.
        let size = cam.tool_library.machine.table_size;
        cam.tool_library.machine.table_size = [800.0, 400.0, 35.0];
        let mut scene = Scene::new();
        let oid = cam.add_machine_table(&mut scene).unwrap();
        let want = Aabb { min: dvec3(-400.0, -200.0, -35.0), max: dvec3(400.0, 200.0, 0.0) };
        let near = |a: Aabb| (a.min - want.min).length() < 1e-6 && (a.max - want.max).length() < 1e-6;
        let m = &scene.render_meshes[&scene.get(oid).unwrap().mesh_id.unwrap()];
        let mesh = m.vertices.iter().fold(Aabb { min: m.vertices[0], max: m.vertices[0] }, |a, v| Aabb { min: a.min.min(*v), max: a.max.max(*v) });
        assert!(near(mesh) && near(cam.table_aabb()) && near(cam.machine_table_cad_geometry().unwrap().bounds_world));
        assert_eq!(cam.machine_zero_in_scene(), dvec3(0.0, 0.0, -35.0));
        // Its file missing: a plain plate of the size.
        cam.tool_library.machine.table_step = "gibt_es_nicht.step".into();
        let _ = cam.add_machine_table(&mut scene).unwrap();
        assert!(scene.render_meshes[&scene.get(oid).unwrap().mesh_id.unwrap()].vertices.len() <= 36);
        // Kept with the machine; an older library has the shipped size.
        let t = serde_json::to_string(&cam.tool_library.machine).unwrap();
        let back: crate::cam::tool_library::MachineProfile = serde_json::from_str(&t).unwrap();
        assert_eq!((back.table_size, back.table_step.as_str()), ([800.0, 400.0, 35.0], "gibt_es_nicht.step"));
        let old: crate::cam::tool_library::MachineProfile = serde_json::from_str("{}").unwrap();
        assert_eq!(old.table_size, size);
        (cam.tool_library.machine.table_size, cam.tool_library.machine.table_step) = (size, String::new());
        assert_eq!(cam.work_envelope.unwrap().min.z, 0.0);
        cam.tool_library.machine.machine_zero = Some([-300.0, 450.0, 150.0]);
        cam.sync_work_envelope();
        let env = cam.work_envelope.unwrap();
        assert_eq!(env.min, dvec3(-300.0, -450.0, 0.0));
        assert_eq!(env.max, dvec3(300.0, 450.0, 200.0));
        // Stored with the machine data, read back the same.
        let json = serde_json::to_string(&cam.tool_library.machine).unwrap();
        let back: crate::cam::tool_library::MachineProfile = serde_json::from_str(&json).unwrap();
        assert_eq!(back.machine_zero, Some([-300.0, 450.0, 150.0]));
        assert_eq!(back.work_envelope.unwrap().z_min, -150.0);
    }

    /// A milling project loaded on the plasma cutter: the torch is shown,
    /// not its cutter; back on the mill a cutter, not the torch.
    #[test]
    fn the_shown_tool_follows_the_process() {
        use crate::cam::plasma::MachineProcess;
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        cam.tool_library.upsert(crate::cam::tool_library::plasma_torch(181, 1.5)).unwrap();
        cam.tool_library.machine.process = MachineProcess::Plasma;
        let mill = cam.add_default_end_mill(&mut scene, 10.0).unwrap();
        assert_eq!(cam.active_tool, Some(mill));
        assert!(cam.fit_tool_to_process(&mut scene));
        let torch = cam.active_tool_spec().unwrap();
        assert_eq!(torch.kind, crate::cam::tool::ToolKind::PlasmaTorch);
        assert!(cam.tool_objects.contains_key(&cam.active_tool.unwrap()));
        assert!(!cam.fit_tool_to_process(&mut scene), "fits now: nothing to do");
        cam.tool_library.machine.process = MachineProcess::Milling;
        assert!(cam.fit_tool_to_process(&mut scene));
        assert_eq!(cam.active_tool, Some(mill));
    }

    /// A new part (a DXF plate) under the plasma: the torch stays shown with
    /// its own holder, no cutter of the table brings its spindle back.
    #[test]
    fn a_new_part_keeps_the_torch_under_plasma() {
        use crate::cam::plasma::MachineProcess;
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        cam.tool_library.upsert(crate::cam::tool_library::plasma_torch(181, 1.5)).unwrap();
        cam.tool_library.machine.process = MachineProcess::Plasma;
        for d in [6.0, 10.0, 12.0] {
            cam.add_default_end_mill(&mut scene, d).unwrap();
        }
        assert!(cam.fit_tool_to_process(&mut scene));
        let torch = cam.active_tool.unwrap();
        let mut fresh = Scene::new();
        cam.reset_for_new_document(&mut fresh).unwrap();
        assert_eq!(cam.active_tool, Some(torch));
        assert_eq!(cam.tool_objects.keys().copied().collect::<Vec<_>>(), vec![torch]);
        let cutters = fresh.objects.iter().filter(|o| o.kind == ObjectKind::CuttingTool).count();
        assert_eq!(cutters, 1, "only the torch is on the scene");
    }

    #[test]
    fn sync_tool_from_pose_t_switches_pocket() {
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        let t1 = cam.add_default_end_mill(&mut scene, 10.0).unwrap();
        let t2_id = ToolId(9_002);
        let t2 = CuttingToolSpec::end_mill(t2_id, "Ø6 T2", 6.0).with_pocket(2);
        cam.add_tool_spec(&mut scene, t2).unwrap();
        assert_eq!(cam.tools.get(&t1).unwrap().pocket, Some(1));

        let tp = Toolpath::new(
            ToolpathId(90),
            "tc",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 10.0), MotionType::Rapid).with_tool(Some(1)),
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Feed).with_tool(Some(1)),
                ToolpathPoint::xyz(dvec3(10.0, 0.0, 0.0), MotionType::Feed).with_tool(Some(2)),
            ],
        );
        cam.add_toolpath(tp, &mut scene).unwrap();
        cam.active_tool = Some(t1);
        cam.playback.progress = 0.0;
        let _ = cam.sync_tool_from_pose_t(&mut scene);
        assert_eq!(cam.active_tool, Some(t1));
        // End of path → T2 segment
        cam.playback.progress = 1.0;
        assert!(cam.sync_tool_from_pose_t(&mut scene));
        assert_eq!(cam.active_tool, Some(t2_id));
    }

    #[test]
    fn step_segment_and_ends() {
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        let tp = Toolpath::new(
            ToolpathId(1),
            "seg",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(10.0, 0.0, 0.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(20.0, 0.0, 0.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 0.0, 0.0), MotionType::Feed),
            ],
        );
        cam.add_toolpath(tp, &mut scene).unwrap();
        cam.playback.progress = 0.0;
        let m = cam.step_segment_forward().unwrap();
        assert!(m.contains("Segment"), "{m}");
        assert!((cam.playback.progress - 1.0 / 3.0).abs() < 1e-6);
        cam.step_segment_forward();
        assert!((cam.playback.progress - 2.0 / 3.0).abs() < 1e-6);
        cam.jump_to_end().unwrap();
        assert!((cam.playback.progress - 1.0).abs() < 1e-9);
        cam.step_segment_back().unwrap();
        assert!(cam.playback.progress < 1.0 - 1e-6);
        cam.jump_to_start().unwrap();
        assert!(cam.playback.progress < 1e-9);
        assert!(!cam.playback.playing);
    }

    #[test]
    fn focus_tool_change_jumps() {
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        let tp = Toolpath::new(
            ToolpathId(1),
            "tc",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 10.0), MotionType::Rapid).with_tool(Some(1)),
                ToolpathPoint::xyz(dvec3(10.0, 0.0, 10.0), MotionType::Feed).with_tool(Some(1)),
                ToolpathPoint::xyz(dvec3(10.0, 0.0, 5.0), MotionType::Rapid).with_tool(Some(2)),
                ToolpathPoint::xyz(dvec3(20.0, 0.0, 5.0), MotionType::Feed).with_tool(Some(2)),
            ],
        );
        cam.add_toolpath(tp, &mut scene).unwrap();
        cam.playback.progress = 0.0;
        let msg = cam.focus_next_tool_change().unwrap();
        assert!(msg.contains("T2"), "{msg}");
        assert!(cam.playback.progress > 0.4);
        let msg2 = cam.focus_next_tool_change().unwrap();
        assert!(msg2.contains("T1"), "{msg2}"); // wrap
        assert!(cam.playback.progress < 0.05);
        let msg3 = cam.focus_prev_tool_change().unwrap();
        assert!(msg3.contains("T2"), "{msg3}");
    }

    #[test]
    fn ensure_tools_for_pockets_creates_missing() {
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        let n = cam
            .ensure_tools_for_pockets(&mut scene, &[1, 2, 2, 1])
            .unwrap();
        assert_eq!(n, 2);
        assert!(cam.tool_id_for_pocket(1).is_some());
        assert!(cam.tool_id_for_pocket(2).is_some());
        assert_eq!(
            cam.tools
                .get(&cam.tool_id_for_pocket(2).unwrap())
                .unwrap()
                .diameter,
            6.0
        );
        assert_eq!(
            cam.ensure_tools_for_pockets(&mut scene, &[1, 2]).unwrap(),
            0
        );
    }

    #[test]
    fn wcs_from_stock_min_and_relative() {
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        cam.set_stock_from_aabb(
            &mut scene,
            Aabb {
                min: dvec3(10.0, 20.0, 30.0),
                max: dvec3(40.0, 50.0, 60.0),
            },
            0.0,
        )
        .unwrap();
        cam.set_wcs_from_stock_min().unwrap();
        assert!((cam.wcs_origin - dvec3(10.0, 20.0, 30.0)).length() < 1e-9);
        let rel = cam.to_wcs(dvec3(15.0, 25.0, 35.0));
        assert!((rel - dvec3(5.0, 5.0, 5.0)).length() < 1e-9);
        cam.set_wcs_from_stock_center().unwrap();
        assert!((cam.wcs_origin - dvec3(25.0, 35.0, 45.0)).length() < 1e-9);
    }

    #[test]
    fn import_on_wcs_places_path() {
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        cam.set_wcs(dvec3(100.0, 0.0, 0.0));
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feed_spindle.nc");
        cam.import_toolpath_on_wcs(&path, &mut scene).unwrap();
        assert!(cam.is_toolpath_placed_on_wcs());
        let p0 = cam.active_path().unwrap().points[0].position;
        // First point of feed_spindle is G0 X0 Y0 Z15 → after place X=100
        assert!((p0.x - 100.0).abs() < 1e-6);
        assert!((p0.z - 15.0).abs() < 1e-6);
    }

    #[test]
    fn wcs_focus_aabb_centered() {
        let mut cam = CamSession::new();
        cam.set_wcs(dvec3(10.0, 20.0, 30.0));
        let bb = cam.wcs_focus_aabb(5.0);
        assert!((bb.center() - dvec3(10.0, 20.0, 30.0)).length() < 1e-9);
        assert!((bb.size().x - 10.0).abs() < 1e-9);
    }

    #[test]
    fn place_toolpath_on_wcs() {
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        // NC in WCS frame (near zero).
        let tp = Toolpath::new(
            ToolpathId(77),
            "w",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 5.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(5.0, 0.0, 5.0), MotionType::Feed),
            ],
        );
        cam.add_toolpath(tp, &mut scene).unwrap();
        cam.set_wcs(dvec3(10.0, 20.0, 0.0));
        cam.place_active_toolpath_on_wcs(&mut scene).unwrap();
        assert!(cam.is_toolpath_placed_on_wcs());
        // WCS stays; path sits on fixture.
        assert!((cam.wcs_origin - dvec3(10.0, 20.0, 0.0)).length() < 1e-9);
        {
            let pts = &cam.toolpaths.values().next().unwrap().points;
            assert!((pts[0].position - dvec3(10.0, 20.0, 5.0)).length() < 1e-9);
            assert!((pts[1].position - dvec3(15.0, 20.0, 5.0)).length() < 1e-9);
        }
        // Moving WCS after place must not break unplace.
        cam.set_wcs(dvec3(99.0, 99.0, 99.0));
        cam.unplace_active_toolpath_from_wcs(&mut scene).unwrap();
        assert!(!cam.is_toolpath_placed_on_wcs());
        let p0 = cam.toolpaths.values().next().unwrap().points[0].position;
        assert!((p0 - dvec3(0.0, 0.0, 5.0)).length() < 1e-9);
        assert!(cam.unplace_active_toolpath_from_wcs(&mut scene).is_err());
    }

    #[test]
    fn update_tool_geometry_rebuilds_mesh() {
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        let id = cam.add_default_end_mill(&mut scene, 10.0).unwrap();
        let mid_before = cam.tool_mesh_id_public().unwrap();
        let verts_before = scene.render_meshes.get(&mid_before).unwrap().vertices.len();
        cam.update_tool_geometry(&mut scene, id, 20.0, 40.0, 80.0)
            .unwrap();
        let spec = cam.tools.get(&id).unwrap();
        assert!((spec.diameter - 20.0).abs() < 1e-9);
        assert!((spec.flute_length - 40.0).abs() < 1e-9);
        let mid = cam.tool_mesh_id_public().unwrap();
        let mesh = scene.render_meshes.get(&mid).unwrap();
        assert!(!mesh.vertices.is_empty());
        // Same topology segment count, but radius changed — mesh replaced.
        assert_eq!(mesh.vertices.len(), verts_before);
        let (r, _) = flute_dims(spec);
        assert!((r - 10.0).abs() < 1e-9);
    }
}

fn classical_stub_cmp(
    rest: &crate::cam::rest_volume3d::RestVolume3D,
    classes: Vec<u8>,
) -> crate::cam::rest_material_compare::RestMaterialComparison {
    use crate::cam::rest_material_compare::{
        RestMaterialComparison, SourceStockId, TargetGeometryId,
    };
    use crate::scene::object_id::BodyId;
    RestMaterialComparison {
        source_stock_id: SourceStockId {
            aabb_min_q: [0; 3],
            aabb_max_q: [1; 3],
            shape_kind: 0,
        },
        target_geometry_id: TargetGeometryId {
            body_ids: vec![BodyId(1)],
            brep_fingerprint: 1,
        },
        occupancy_fingerprint: rest.occupancy_content_fingerprint(),
        occupancy_revision: rest.occupancy_revision(),
        remaining_material_cells: 0,
        gouge_cells: 0,
        correct_material_cells: 0,
        correctly_removed_cells: 0,
        insufficient_stock_cells: 0,
        boundary_uncertain_cells: 0,
        outside_original_stock_cells: 0,
        remaining_material_volume: 0.0,
        gouge_volume: 0.0,
        insufficient_stock_volume: 0.0,
        boundary_uncertain_volume: 0.0,
        cell_volume_mm3: rest.cell_volume_mm3(),
        grid: [rest.nx, rest.ny, rest.nz],
        e_max_mm: 0.0,
        classified_cells: classes.len(),
        exterior_insufficient_cells: 0,
        classify_ms: 0.0,
        total_ms: 0.0,
        cell_classes: classes,
        overlay_points: Vec::new(),
    }
}

/// Entry side „Automatisch“: the first stock side (−Y, +Y, −X, +X) with no
/// clamping beside it; without clamping (or all sides taken) `Auto` stays —
/// the core's own choice.
pub(crate) fn free_entry_side(stock: &Aabb, fixtures: &[Aabb]) -> crate::cam::operations::EntrySide {
    use crate::cam::operations::EntrySide as S;
    if fixtures.is_empty() {
        return S::Auto;
    }
    let taken = |side: S| {
        fixtures.iter().any(|f| match side {
            S::XNeg => f.max.x <= stock.min.x + 1.0,
            S::XPos => f.min.x >= stock.max.x - 1.0,
            S::YNeg => f.max.y <= stock.min.y + 1.0,
            S::YPos => f.min.y >= stock.max.y - 1.0,
            S::Auto | S::Wcs => false,
        })
    };
    [S::YNeg, S::YPos, S::XNeg, S::XPos]
        .into_iter()
        .find(|s| !taken(*s))
        .unwrap_or(S::Auto)
}

/// A box fixed to the machine (table, work envelope) in the part frame of a
/// setup: unchanged upright; turned back about the rotary axis when its
/// centre is known (the bounding box of the turned box, exact at multiples
/// of 90°); `None` about an unknown centre — where it stands is not known,
/// as in the export check.
fn machine_box_in_part(placement: &crate::cam::machine_kinematics::MachinePlacement, bb: Aabb) -> Option<Aabb> {
    use crate::cam::machine_kinematics::MachinePlacement;
    match *placement {
        MachinePlacement::Upright => Some(bb),
        MachinePlacement::Turned { centre: None, .. } => None,
        MachinePlacement::Turned { q, centre: Some(c), .. } => {
            let inv = q.inverse();
            let pts = (0..8).map(|i| {
                let m = dvec3(
                    if i & 1 == 0 { bb.min.x } else { bb.max.x },
                    if i & 2 == 0 { bb.min.y } else { bb.max.y },
                    if i & 4 == 0 { bb.min.z } else { bb.max.z },
                );
                c + inv * (m - c)
            });
            let (min, max) = pts.fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, b), p| (a.min(p), b.max(p)));
            Some(Aabb { min, max })
        }
    }
}

/// A rapid of a turning path (part frame, the tool tilted by the angle)
/// into the part's box: the tool or its holder in the material. Retracts
/// leave a cut along the tool axis and are not checked.
fn rapid_into_part(
    path: &Toolpath,
    pose: &ToolPose,
    bb: &Aabb,
    radius: f64,
    flute: f64,
    holder: &[crate::cam::collision::HolderStep],
) -> Option<CollisionHit> {
    use crate::cam::collision::heuristics::cylinder_hits_aabb;
    use crate::cam::toolpath::MoveRole;
    if pose.motion != crate::cam::toolpath::MotionType::Rapid
        || path.points.get(pose.segment_index).is_some_and(|p| p.role == MoveRole::Retract)
    {
        return None;
    }
    let axis = pose.axis.try_normalize().unwrap_or(DVec3::Z);
    let in_holder = holder.iter().any(|h| cylinder_hits_aabb(pose.position + axis * h.z0, axis, h.length, h.radius, bb));
    let in_tool = cylinder_hits_aabb(pose.position, axis, flute.max(0.0), radius, bb);
    (in_tool || in_holder).then(|| CollisionHit { kind: crate::cam::CollisionKind::RapidInsideStock, zone: *bb, holder_involved: in_holder })
}

pub(crate) fn world_aabb_of(scene: &Scene, id: CadObjectId) -> Option<Aabb> {
    let obj = scene.get(id)?;
    let bb = obj.bounding_box?;
    let world = scene.world_matrix(id).unwrap_or(glam::DMat4::IDENTITY);
    Some(transform_aabb_corners(bb, world))
}

fn transform_aabb_corners(bb: Aabb, world: glam::DMat4) -> Aabb {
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
    let mut min = glam::DVec3::splat(f64::INFINITY);
    let mut max = glam::DVec3::splat(f64::NEG_INFINITY);
    for c in corners {
        let p = world.transform_point3(c);
        min = min.min(p);
        max = max.max(p);
    }
    Aabb { min, max }
}

/// M33 — why a drilling job under a counterbore must not get a path (None = ok).
///
/// Required: every enabled operation of the linked Senkstufe feature already
/// has a toolpath in this run and its pocket export release is granted.
fn counterbore_drill_block(
    engine: &CamEngine,
    pocket_export_ok: &HashMap<ToolpathId, bool>,
    job: &crate::cam::toolpath_job::ToolpathJobSpec,
) -> Option<String> {
    if job.operation_kind != crate::cam::operations::OperationKind::Drilling {
        return None;
    }
    let op = engine
        .operations
        .iter()
        .find(|o| o.id == job.operation_id)?;
    let hole = engine.features.iter().find(|f| f.id == op.feature_id)?;
    let step_id = hole.counterbore_step?;
    let step_name = engine
        .features
        .iter()
        .find(|f| f.id == step_id)
        .map(|f| f.name.clone())
        .unwrap_or_else(|| t!("session.feature_n", id = step_id.0));
    let step_ops: Vec<_> = engine
        .operations
        .iter()
        .filter(|o| o.enabled && o.feature_id == step_id)
        .collect();
    if step_ops.is_empty() {
        return Some(t!("session.drill_blocked_no_op", step = step_name));
    }
    for so in step_ops {
        match so.toolpath_id {
            None => return Some(t!("session.drill_blocked_no_path", step = step_name)),
            Some(t) if pocket_export_ok.get(&t).copied() != Some(true) => {
                return Some(t!("session.drill_blocked_not_released", step = step_name));
            }
            Some(_) => {}
        }
    }
    None
}

/// M33 — surface the blocked bore as a machine finding (feature, cause, alternative).
/// M36 — finding for a path rejected by the entry / engagement guard.
fn engagement_guard_finding(
    engine: &mut CamEngine,
    job: &crate::cam::toolpath_job::ToolpathJobSpec,
    reason: &str,
) {
    let Some(op) = engine.operations.iter().find(|o| o.id == job.operation_id) else {
        return;
    };
    let Some(feat) = engine.features.iter().find(|f| f.id == op.feature_id) else {
        return;
    };
    let finding = crate::cam::machine_kinematics::MachineFinding {
        feature_id: feat.id,
        feature_name: feat.name.clone(),
        operation: Some(op.kind),
        reason: format!("{}: {reason}", op.kind.label()),
        alternatives: vec![
            crate::i18n::tr(crate::cam::machine_kinematics::MachineFinding::ALT_ENTRY_KEY).into(),
            t!("session.alt_keep_stepdown").into(),
            t!("session.alt_clear_first").into(),
        ],
        blocked: true,
        from_path: true,
    };
    if !engine
        .machine_findings
        .iter()
        .any(|m| m.feature_id == finding.feature_id && m.reason == finding.reason)
    {
        engine.machine_findings.push(finding);
    }
}

fn counterbore_drill_finding(
    engine: &mut CamEngine,
    job: &crate::cam::toolpath_job::ToolpathJobSpec,
    reason: &str,
) {
    let Some(op) = engine.operations.iter().find(|o| o.id == job.operation_id) else {
        return;
    };
    let Some(hole) = engine.features.iter().find(|f| f.id == op.feature_id) else {
        return;
    };
    let finding = crate::cam::machine_kinematics::MachineFinding {
        feature_id: hole.id,
        feature_name: hole.name.clone(),
        operation: Some(op.kind),
        reason: reason.to_string(),
        alternatives: vec![
            crate::i18n::tr(crate::cam::machine_kinematics::MachineFinding::ALT_COUNTERBORE_KEY).into(),
            t!("session.alt_counterbore_manual").into(),
        ],
        blocked: true,
        from_path: true,
    };
    if !engine
        .machine_findings
        .iter()
        .any(|m| m.feature_id == finding.feature_id && m.reason == finding.reason)
    {
        engine.machine_findings.push(finding);
    }
}

/// Space the whole assembly may occupy while its tip stays inside `env`.
fn tip_envelope_for_assembly(env: &Aabb, tool: &CuttingToolSpec, axis: DVec3) -> Aabb {
    let segs =
        crate::cam::rest_machining::accessibility::ToolAssemblyProfile::from_tool(tool).segments();
    let axis = axis.normalize_or_zero();
    let mut out = *env;
    for s in &segs {
        // Extents of a disk of radius r perpendicular to the axis.
        let disk = (DVec3::ONE - axis * axis).max(DVec3::ZERO);
        let disk = DVec3::new(disk.x.sqrt(), disk.y.sqrt(), disk.z.sqrt()) * s.radius_mm;
        for z in [s.z0_mm, s.z1_mm] {
            out.min = out.min.min(env.min + axis * z - disk);
            out.max = out.max.max(env.max + axis * z + disk);
        }
    }
    out
}

/// Refusal of a pocket / slot that is open at the stock underside.
/// Language key; match with [`crate::i18n::contains_key`].
const NEEDS_PLATE: &str = "session.needs_plate";
/// Note on a bore that is brought to size elsewhere.
/// Per-body B-Rep temp files in the bodies' world pose (kept alive with
/// this value): narrowphase, 3D finishing, open pocket sides, Auto-Plan.
pub(crate) struct BodyBreps {
    pub map: std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>,
    /// Bodies moved in the scene whose B-Rep cannot be placed there.
    pub unplaced: std::collections::HashSet<crate::scene::object_id::BodyId>,
    _temps: Vec<tempfile::NamedTempFile>,
}

/// Rest material for the motion check after a run of earlier paths, kept
/// by a fingerprint of the stock, the grid and every path carved (points,
/// tool, axis): a check finds the longest run it knows and carves only the
/// rest. A few states (the grid is at most 128³ cells).
#[derive(Default)]
pub(crate) struct RestPrefixCache {
    states: std::sync::Mutex<Vec<(u64, crate::cam::rest_motion_check::RestMotionState)>>,
}

impl std::fmt::Debug for RestPrefixCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let n = self.states.lock().map(|s| s.len()).unwrap_or(0);
        write!(f, "RestPrefixCache({n})")
    }
}

/// States kept at most.
const REST_PREFIX_MAX: usize = 12;

impl RestPrefixCache {
    /// The rest material after carving `paths` in order from `fresh()`.
    fn after(
        &self,
        base: u64,
        paths: &[(&Toolpath, &CuttingToolSpec, DVec3)],
        fresh: impl FnOnce() -> crate::cam::rest_motion_check::RestMotionState,
    ) -> crate::cam::rest_motion_check::RestMotionState {
        use std::hash::{Hash, Hasher};
        let mut keys = Vec::with_capacity(paths.len() + 1);
        keys.push(base);
        for (tp, tool, axis) in paths {
            let mut h = std::collections::hash_map::DefaultHasher::new();
            keys.last().unwrap().hash(&mut h);
            toolpath_fingerprint(tp).hash(&mut h);
            format!("{tool:?}").hash(&mut h);
            [axis.x.to_bits(), axis.y.to_bits(), axis.z.to_bits()].hash(&mut h);
            keys.push(h.finish());
        }
        // Longest known run.
        let found = {
            let states = self.states.lock().unwrap_or_else(|e| e.into_inner());
            (0..keys.len()).rev().find_map(|k| states.iter().find(|(key, _)| *key == keys[k]).map(|(_, st)| (k, st.clone())))
        };
        let (start, mut state) = found.unwrap_or_else(|| (0, fresh()));
        if start == paths.len() {
            return state;
        }
        for (k, (tp, tool, axis)) in paths.iter().enumerate().skip(start) {
            state.carve_path(tp, tool, *axis);
            // Each run's end is kept: the next path's check starts there.
            let mut states = self.states.lock().unwrap_or_else(|e| e.into_inner());
            if !states.iter().any(|(key, _)| *key == keys[k + 1]) {
                if states.len() >= REST_PREFIX_MAX {
                    states.remove(0);
                }
                states.push((keys[k + 1], state.clone()));
            }
        }
        state
    }
}

/// Hash of what carving a path depends on: every point's position, angle
/// and motion.
fn toolpath_fingerprint(tp: &Toolpath) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    tp.points.len().hash(&mut h);
    for p in &tp.points {
        [p.position.x.to_bits(), p.position.y.to_bits(), p.position.z.to_bits(), p.rotary_deg.map_or(u64::MAX, f64::to_bits)].hash(&mut h);
        (p.motion == crate::cam::toolpath::MotionType::Feed).hash(&mut h);
    }
    tp.rotary.map(|w| format!("{w:?}")).hash(&mut h);
    h.finish()
}

/// Hash of the stock and the grid the rest material starts from.
fn rest_base_key(stock: &StockBox, cell_mm: f64, cells: usize) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    (cell_mm.to_bits(), cells).hash(&mut h);
    match &stock.shape {
        crate::cam::stock::StockShape::Occupancy { bounds, nx, ny, nz, occupied } => {
            format!("{bounds:?}").hash(&mut h);
            (nx, ny, nz).hash(&mut h);
            occupied.hash(&mut h);
            format!("{:?} {} {}", stock.aabb, stock.margin, stock.bottom_flush).hash(&mut h);
        }
        crate::cam::stock::StockShape::Columns { bounds, nx, ny, cols } => {
            format!("{bounds:?} {:?} {}", stock.aabb, stock.margin).hash(&mut h);
            (nx, ny).hash(&mut h);
            for c in cols {
                c.len().hash(&mut h);
                for iv in c {
                    [iv[0].to_bits(), iv[1].to_bits()].hash(&mut h);
                }
            }
        }
        _ => format!("{stock:?}").hash(&mut h),
    }
    h.finish()
}

/// Operations whose own check holds the finished part: Profil drehfräsen the
/// part's envelope from the B-Rep (the display mesh lies off a cove by its
/// sag), plasma its contours, Rundum 3D its mesh (vertical rays cannot judge a
/// radial tool all round).
fn has_own_part_check(kind: crate::cam::operations::OperationKind) -> bool {
    use crate::cam::operations::OperationKind as K;
    matches!(kind, K::ProfileTurning | K::PlasmaCutting | K::RotaryMesh)
}

/// Operations machine the part; a body that is stock, fixture or reference
/// is none. (A body the scene does not hold is refused by the part check.)
fn assert_machined_body(scene: &Scene, body: BodyId) -> Result<(), String> {
    match scene.objects.iter().find(|o| o.cad_body_id == Some(body)) {
        Some(o) if !o.is_part() => {
            Err(t!("roles.why_not_the_part", name = o.name, role = o.body_role().map_or("", |r| r.label())))
        }
        _ => Ok(()),
    }
}

/// The part without what the operation is meant to cut of it, for its path;
/// `None`: nothing is exempt.
fn part_check_for_job(
    job: &crate::cam::toolpath_job::ToolpathJobSpec,
    part: &crate::cam::part_gouge::PartGougeChecker,
) -> Option<crate::cam::part_gouge::PartGougeChecker> {
    use crate::cam::operations::OperationKind as K;
    match (job.operation_kind, job.feature.chamfer) {
        // Fasen of a sharp edge (Fall A): the chamfer it is meant to cut is
        // exempt; the rest of the part is checked as always.
        (K::Chamfering, Some(g)) if g.model_width.is_none() => crate::cam::chamfer::chamfer_cut(&job.tool, &job.chamfer, Some(&g))
            .ok()
            .map(|cut| part.without_chamfer(&job.feature.boundary_polyline, g.part_inside, g.open, cut.width, cut.height)),
        (K::ThreadMilling | K::Tapping, _) => crate::cam::thread::ring_of(job).map(|z| part.without_ring(&z)),
        // A tool that does not fit, wanted all the same: what it cuts at the
        // feature, no more.
        _ if job.tool_anyway.is_some() => crate::cam::tool_anyway::zone(job).map(|z| part.without_anyway_zone(&z)),
        // Gravurvorlage: an engraving without faces is not in the model; its
        // outline down to its floor is exempt.
        (K::Engraving | K::VCarving, _) if job.feature.kind == crate::cam::feature::FeatureKind::Engraving && job.feature.face_ids.is_empty() => {
            Some(part.without_engraving(&job.feature.inner_boundary_polylines))
        }
        // M72: released dogbone reliefs.
        _ => {
            let zones = crate::cam::toolpath_gen::dogbone_zones_world(job);
            (!zones.is_empty()).then(|| part.without_disks(&zones))
        }
    }
}

/// Write the B-Rep of every body of `doc` in its scene pose (see [`BodyBreps`]).
pub(crate) fn body_breps(doc: Option<&CadDocument>, scene: &Scene) -> BodyBreps {
    let mut temps: Vec<tempfile::NamedTempFile> = Vec::new();
    let mut body_brep: std::collections::HashMap<
        crate::scene::object_id::BodyId,
        std::path::PathBuf,
    > = std::collections::HashMap::new();
    // Bodies moved in the scene whose B-Rep cannot be placed there: no
    // B-Rep at all (the fail-closed fallbacks apply), never the import pose.
    let mut unplaced: std::collections::HashSet<crate::scene::object_id::BodyId> =
        std::collections::HashSet::new();
    if let Some(doc) = doc {
        for body in &doc.bodies {
            if body_brep.contains_key(&body.id) {
                continue;
            }
            // The document keeps the import pose; features, stock and
            // paths follow the scene (workpiece moved on the table).
            let world = scene
                .objects
                .iter()
                .find(|o| o.cad_body_id == Some(body.id))
                .and_then(|o| scene.world_matrix(o.id))
                .unwrap_or(glam::DMat4::IDENTITY);
            let moved = !world.abs_diff_eq(glam::DMat4::IDENTITY, 1e-12);
            let Ok(tmp) = tempfile::Builder::new().prefix("cam_body_").suffix(".brep").tempfile() else {
                continue;
            };
            if std::fs::write(tmp.path(), body.occt_shape.brep_bytes()).is_err() {
                continue;
            }
            if !moved {
                body_brep.insert(body.id, tmp.path().to_path_buf());
                temps.push(tmp);
                continue;
            }
            let placed = tempfile::Builder::new().prefix("cam_body_world_").suffix(".brep").tempfile();
            match placed {
                Ok(p) if crate::cad::occt_cyl::write_transformed_brep(tmp.path(), p.path(), world) => {
                    body_brep.insert(body.id, p.path().to_path_buf());
                    temps.push(p);
                }
                _ => {
                    unplaced.insert(body.id);
                }
            }
        }
    }
    BodyBreps { map: body_brep, unplaced, _temps: temps }
}

/// Highest material of `hf` inside the outline of a floor-origin job
/// (Taschen, Nut, Taschen-Kontur), as height along the cut axis (world
/// point · axis). The outline is shrunk by one cell diagonal — the guard's
/// own allowance (a wall cell on the outline is not material the tool
/// cuts). `None`: other jobs, no outline, nothing sampled.
fn outline_material_top(
    job: &crate::cam::toolpath_job::ToolpathJobSpec,
    hf: &HeightField,
    frame: &CutFrame,
) -> Option<f64> {
    if !crate::cam::toolpath_gen::floor_origin_job(job) || job.feature.boundary_polyline.len() < 3 {
        return None;
    }
    let ring: Vec<(f64, f64)> = job
        .feature
        .boundary_polyline
        .iter()
        .map(|p| {
            let l = frame.local(*p);
            (l.x, l.y)
        })
        .collect();
    let (cx, cy) = hf.cell_size_xy();
    let shrink = (cx * cx + cy * cy).sqrt();
    let step = (0.5 * cx.min(cy)).clamp(0.25, 2.0);
    let (x0, x1, y0, y1) = ring.iter().fold(
        (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY),
        |b, p| (b.0.min(p.0), b.1.max(p.0), b.2.min(p.1), b.3.max(p.1)),
    );
    if !(x1 > x0 && y1 > y0) {
        return None;
    }
    let (nx, ny) = (((x1 - x0) / step).ceil() as usize, ((y1 - y0) / step).ceil() as usize);
    if nx.saturating_mul(ny) > 4_000_000 {
        return None;
    }
    let axis = frame.z;
    let mut top: Option<f64> = None;
    for iy in 0..=ny {
        let y = y0 + (y1 - y0) * iy as f64 / ny.max(1) as f64;
        for ix in 0..=nx {
            let x = x0 + (x1 - x0) * ix as f64 / nx.max(1) as f64;
            if !crate::cam::toolpath_gen::region::point_in_poly(x, y, &ring)
                || crate::cam::toolpath_gen::poly_offset::dist_point_to_poly_boundary(x, y, &ring) < shrink
            {
                continue;
            }
            let f = hf.world_tip_to_field(frame.world(DVec3::new(x, y, 0.0)));
            if let Some(z) = hf.sample_z(f.x, f.y) {
                let h = hf.field_point_to_world(DVec3::new(f.x, f.y, z)).dot(axis);
                top = Some(top.map_or(h, |t: f64| t.max(h)));
            }
        }
    }
    top
}

/// Taschenfräsen with open-side entry corridors: the job with each
/// corridor's entry point — the nearest tool centre (from radius + 1 mm, in
/// 1 mm steps) where the tool goes straight down to the pocket floor
/// through air in the material state `hf` (rules 2/3 of the entry guard,
/// safety distance beside the stock). `None`: no corridor usable.
fn open_side_entry_job(
    job: &crate::cam::toolpath_job::ToolpathJobSpec,
    hf: &HeightField,
) -> Option<crate::cam::toolpath_job::ToolpathJobSpec> {
    if job.operation_kind != crate::cam::operations::OperationKind::PocketMilling
        || job.feature.open_side_entries.is_empty()
    {
        return None;
    }
    let r = job.tool.diameter * 0.5;
    let c = job.entry.outside_clearance_mm(job.tool.diameter);
    let mut j = job.clone();
    let mut any = false;
    for e in &mut j.feature.open_side_entries {
        e.d = None;
        let mut d = r + 1.0;
        while d <= e.max_d + 1e-9 {
            // Radius + 1 mm: the path rapids down there (to 0.2 mm above
            // the layer); the guard's footprint is one cell smaller.
            if crate::cam::engagement_guard::straight_descent_free(hf, e.mid + e.out * d, r + 1.0, c) {
                e.d = Some(d);
                any = true;
                break;
            }
            d += 1.0;
        }
    }
    any.then_some(j)
}

/// Language key of the note; match with [`crate::i18n::starts_with_key`].
pub const BORE_FINISH_NOTE: &str = "session.bore_finish";
/// Note on a contour that cuts the part out of the stock.
/// Note of an operation whose generated path has no cutting move: it gets no
/// path (nothing to play, nothing to export). Language key; match with
/// [`crate::i18n::starts_with_key`].
pub const NOTHING_TO_CUT_NOTE: &str = "session.nothing_to_cut";

/// Reason after [`NOTHING_TO_CUT_NOTE`], if the operation carries it.
pub fn nothing_to_cut_note(op: &crate::cam::operations::CamOperation) -> Option<&str> {
    op.strategy_notes
        .iter()
        .find_map(|n| key_note_reason(n, NOTHING_TO_CUT_NOTE))
}

/// Note of an operation whose path was refused („Bahn verworfen: …“).
/// How many times a refused pocket path is tried with a smaller cutter.
const POCKET_RETOOL_ROUNDS: usize = 3;
/// Language key; match with [`crate::i18n::starts_with_key`].
pub const PATH_REJECTED_NOTE: &str = "session.path_rejected";

/// The reason in a [`PATH_REJECTED_NOTE`] note (made in any language).
pub fn path_rejected_reason(note: &str) -> Option<&str> {
    key_note_reason(note, PATH_REJECTED_NOTE)
}

/// The text after the „label: “ head of a note made from `key` (whose text
/// is „label: {…}“), in any language.
fn key_note_reason<'a>(note: &'a str, key: &str) -> Option<&'a str> {
    crate::i18n::starts_with_key(note, key)
        .then(|| note.split_once(':').map_or("", |(_, r)| r).trim())
}

/// Undersized bore / open counterbore steps (language keys).
const UNDERSIZED_NOTE: &str = "session.undersized_bore";
const OPEN_COUNTERSINK_NOTE: &str = "session.open_countersink";
const OPEN_STEP_NOTE: &str = "session.open_step";

/// A contour, chamfer, helix bore or a face in a pocket that runs deeper below the material still
/// standing over it than the tool reaches: the holder would go into the stock.
/// Counted where the whole cutter is in material; `None`: it reaches.
fn buried_below_reach(job: &crate::cam::toolpath_job::ToolpathJobSpec, tp: &Toolpath, rest: &HeightField, all: &[crate::cam::feature::CamFeature]) -> Option<String> {
    use crate::cam::operations::OperationKind as K;
    let applies = matches!(job.operation_kind, K::ContourMilling | K::Chamfering) || (job.operation_kind == K::Drilling && job.helix_bore)
        || (matches!(job.operation_kind, K::FaceMilling | K::StockClearing | K::AdaptiveClearing)
            && all.iter().find(|f| f.id == job.feature.feature_id).is_some_and(|f| {
                let up = crate::cam::toolpath_gen::cut_approach_for_job(job);
                crate::cam::validation::pocket_around_face(f, up, all).is_some() || crate::cam::material_side::facing_geometry::lies_in_an_opening(f, up, all)
            }));
    let reach = job.tool.reach_depth();
    if !applies || !reach.is_finite() || rest.field_height_axis().dot(crate::cam::toolpath_gen::cut_approach_for_job(job)) < 0.999_999 {
        return None;
    }
    let r = job.tool.diameter * 0.5;
    let deepest = tp
        .points
        .iter()
        .filter(|p| p.motion != crate::cam::toolpath::MotionType::Rapid)
        .filter_map(|p| {
            let f = rest.world_tip_to_field(p.position);
            [(0.0, 0.0), (r, 0.0), (-r, 0.0), (0.0, r), (0.0, -r)]
                .iter()
                .map(|(dx, dy)| rest.sample_z(f.x + dx, f.y + dy))
                .try_fold(f64::INFINITY, |m, h| h.map(|h| m.min(h)))
                .map(|top| top - f.z)
        })
        .fold(0.0, f64::max);
    (deepest > reach + 0.5).then(|| {
        t!("session.buried_below_reach", depth = format!("{deepest:.1}"), tool = job.tool.name, reach = format!("{reach:.1}"))
    })
}

/// Note of a chamfer path that meets material still standing beside its edge.
/// Language key (text without placeholders): show with [`crate::i18n::tr`],
/// match with [`crate::i18n::starts_with_key`].
pub(crate) const CHAMFER_NOT_FREE_NOTE: &str = "session.chamfer_not_free";
/// Language key (text without placeholders).
const FREE_PART_NOTE: &str = "session.free_part";

#[cfg(test)]
mod fine_guard_tests {
    use super::*;
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::engagement_guard::{GuardParams, GuardRules, check_toolpath_engagement_rules, strip_depth_mm};
    use glam::dvec3;

    /// 3D finishing on a 200 mm part (2026-12-15): the guard's field stays
    /// fine (the height field silently stopped at 128 cells, 1.6 mm), so a
    /// 2 mm wide step that stands higher than the stepdown is seen; a strip
    /// narrower than a tenth of the cutter at its rim is side milling.
    #[test]
    fn the_guard_field_of_a_large_part_stays_fine() {
        let bb = Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(200.0, 100.0, 30.0) };
        let stock = crate::cam::stock::StockBox::from_aabb(bb, 0.0);
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 30.0), DVec3::Z);
        let tool = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(1), "EM3", 3.0);
        let line = |a: DVec3, b: DVec3| {
            Toolpath::new(
                crate::scene::object_id::ToolpathId(1),
                "",
                [a, b].iter().map(|p| crate::cam::toolpath::ToolpathPoint::xyz(*p, crate::cam::toolpath::MotionType::Feed)).collect(),
            )
        };
        // Roughed 3 mm deep beside x = 100: a step stands from there on.
        let prior = |x: f64| (line(dvec3(x - 6.0, -10.0, 27.0), dvec3(x - 6.0, 110.0, 27.0)), 6.0, RemovalProfile::FlatEnd, DVec3::Z);
        // The finishing cutter runs `ae` into the step.
        let verdict = |ae: f64| {
            let f = fine_guard_field(Some(bb), 3.0, &stock, &frame, &[prior(100.0)]).unwrap();
            assert!(f.field.aabb.size().x / f.field.nx as f64 <= 0.3 + 1e-9, "{} cells", f.field.nx);
            let x = 100.0 - 1.5 + ae;
            let p = GuardParams {
                tool_radius: 1.5,
                stepdown: 1.0,
                profile: RemovalProfile::FlatEnd,
                tool_axis_world: DVec3::Z,
                removal_step: f.step,
                allow_plunge: false,
                max_ramp_tan: 0.05,
                helix_min_ratio: 0.0,
                helix_max_ratio: None,
                outside_clearance: 1.0,
                thread_ring: None,
                row_depth: None,
                strip_depth: Some(strip_depth_mm(&tool)),
            };
            check_toolpath_engagement_rules(&line(dvec3(x, 20.0, 27.0), dvec3(x, 80.0, 27.0)), &f.field, &p, GuardRules::STEPDOWN)
        };
        let v = verdict(1.5).expect("3 mm in one go");
        assert!((v.depth_mm - 3.0).abs() < 0.05, "{v:?}");
        assert!(verdict(0.1).is_none(), "{:?}", verdict(0.1));
    }
}

#[cfg(test)]
mod entry_side_tests {
    use super::free_entry_side;
    use crate::cam::operations::EntrySide as S;
    use crate::geometry::bounding_box::Aabb;
    use glam::dvec3;

    #[test]
    fn automatic_entry_side_avoids_the_jaws() {
        let stock = Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(100.0, 80.0, 30.0) };
        let jaw = |x0: f64, x1: f64| Aabb { min: dvec3(x0, 20.0, 0.0), max: dvec3(x1, 60.0, 16.0) };
        assert_eq!(free_entry_side(&stock, &[]), S::Auto);
        // Jaws on ±X: −Y is free.
        assert_eq!(free_entry_side(&stock, &[jaw(-10.0, 0.0), jaw(100.0, 110.0)]), S::YNeg);
        // Jaws on ±Y: −X.
        let jy = |y0: f64, y1: f64| Aabb { min: dvec3(20.0, y0, 0.0), max: dvec3(80.0, y1, 16.0) };
        assert_eq!(free_entry_side(&stock, &[jy(-10.0, 0.0), jy(80.0, 90.0)]), S::XNeg);
    }
}

/// Progress of a path generation (accepted 2026-12-07): passes (a trochoidal
/// fallback or comparison generates again), jobs done in the pass, and what
/// is worked on. Shared between the worker and the app's progress card.
#[derive(Debug, Default)]
pub struct GenProgress {
    pub pass: std::sync::atomic::AtomicUsize,
    pub done: std::sync::atomic::AtomicUsize,
    pub total: std::sync::atomic::AtomicUsize,
    /// Paths made; the checks on the plan run.
    pub checking: std::sync::atomic::AtomicBool,
    pub label: std::sync::Mutex<String>,
    /// Asked to stop (progress card „Abbrechen“): before the next operation.
    pub cancel: std::sync::Arc<std::sync::atomic::AtomicBool>,
}

impl GenProgress {
    pub fn cancelled(&self) -> bool {
        self.cancel.load(std::sync::atomic::Ordering::Relaxed)
    }

    fn begin_pass(&self, total: usize) {
        use std::sync::atomic::Ordering::Relaxed;
        self.pass.fetch_add(1, Relaxed);
        self.total.store(total, Relaxed);
        self.done.store(0, Relaxed);
        self.checking.store(false, Relaxed);
    }

    fn at(&self, done: usize, label: String) {
        self.done.store(done, std::sync::atomic::Ordering::Relaxed);
        if let Ok(mut l) = self.label.lock() {
            *l = label;
        }
    }

    fn checking(&self) {
        use std::sync::atomic::Ordering::Relaxed;
        self.done.store(self.total.load(Relaxed), Relaxed);
        self.checking.store(true, Relaxed);
    }

    /// Share ∈ [0, 1) of the work: each further pass fills half the rest.
    pub fn share(&self) -> f32 {
        use std::sync::atomic::Ordering::Relaxed;
        let (pass, done, total) = (self.pass.load(Relaxed), self.done.load(Relaxed), self.total.load(Relaxed));
        if pass == 0 {
            return 0.0;
        }
        let f = if total == 0 { 1.0 } else { done.min(total) as f32 / total as f32 };
        1.0 - 0.5f32.powi(pass as i32 - 1) * (1.0 - f)
    }
}

/// Facing, stock clearing or adaptive clearing of a planar face: the jobs
/// that clear the stock above a face and keep off the part material on it.
fn clears_over_planar_face(job: &crate::cam::toolpath_job::ToolpathJobSpec) -> bool {
    use crate::cam::operations::OperationKind as K;
    matches!(job.operation_kind, K::FaceMilling | K::StockClearing | K::AdaptiveClearing)
        && job.feature.kind == crate::cam::feature::FeatureKind::PlanarFace
}

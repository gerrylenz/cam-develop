//! CAM session state bound into the scene graph.

use crate::cad::geometry::CadDocument;
use crate::cam::collision::{CollisionHit, CollisionKind, check_tip_full_with_tool_ex};
use crate::cam::collision_diagnostic::CamCollisionDiagnostic;
use crate::cam::cut_frame::CutFrame;
use crate::cam::engine::CamEngine;
use crate::cam::geometry_prep::{tip_axis_hit_remaining, tip_distance_to_cad};
use crate::cam::heightfield::{HeightField, RemovalProfile};
use crate::cam::machine::{
    box_mesh, fixture_cad_from_aabb, machine_table_cad,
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
mod export_checks;
mod fixtures;
mod gates;
mod moves;
mod paths;
mod persist;
mod plan;
mod playback;
mod rest_cache;
mod rest_plan;
mod rest_view;
mod seek_octree;
mod stock;
pub mod surface;
mod tools;
mod wcs;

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
#[derive(Clone)]
struct FineGuardField {
    field: HeightField,
    /// Removal stamp step [mm].
    step: f64,
    /// What the field covers (world).
    covers: Aabb,
}

/// An accepted path as the guard replays it: radius, cutter shape, axis.
type GuardPrior = (std::sync::Arc<Toolpath>, f64, RemovalProfile, DVec3);

/// The last [`fine_guard_field`] of a run, how it was laid out and how many of
/// the accepted paths it holds: the next one on the same cells takes only the
/// paths since (one job asks for it up to three times).
#[derive(Default, Clone)]
struct KeptFineField(Option<(FineFieldLayout, usize, FineGuardField)>);

#[derive(PartialEq, Clone)]
struct FineFieldLayout {
    sub: [DVec3; 2],
    stock: crate::cam::stock::StockBox,
    cells: usize,
    frame: crate::cam::cut_frame::CutFrame,
    mantles: Vec<crate::cam::mantle::CutMantle>,
}

/// Fine field of the stock over a 3D job's feature (`bounds`, a cutter of
/// `tool`'s Ø and two mm beyond it), every accepted path replayed on it; `None`
/// without bounds. What a path from another tool axis took still stands in it
/// (the safe side; before, four slanted faces milled first left every free-form
/// surface after them without the field). The shared field's cells (the
/// stock over 64: 6 mm on a 400 mm relief) are wider than the cutters: a
/// cell a pass ran beside stayed as it was (2026-12-14), and on a large part
/// the rest a small cutter meets stayed hidden (2026-12-15).
fn fine_guard_field(
    bounds: Option<Aabb>,
    tool: &crate::cam::tool::CuttingToolSpec,
    stock: &crate::cam::stock::StockBox,
    frame: &crate::cam::cut_frame::CutFrame,
    priors: &[GuardPrior],
    mantles: &[crate::cam::mantle::CutMantle],
    kept: &mut KeptFineField,
) -> Option<FineGuardField> {
    let fb = bounds?;
    let m = tool.diameter + 2.0;
    let mut sub = stock.aabb;
    for k in 0..3 {
        if frame.z[k].abs() > 0.5 {
            continue;
        }
        sub.min[k] = sub.min[k].max(fb.min[k] - m);
        sub.max[k] = sub.max[k].min(fb.max[k] + m);
    }
    // A pointed tool cuts with its tip: the finest cells.
    let cuts = tool.engraving_cone().map_or(tool.diameter, |(tip_r, _)| 2.0 * tip_r);
    let cells_for = |extent: f64| (extent / fine_cell_mm(cuts)).ceil() as usize;
    // A round stock lying across the tool stays round: the corners of its
    // box would stand over it as material. (As fine as the box where the
    // tool comes along an axis; slanted the box is far too large anyway.)
    let slanted = frame.z.abs().max_element() < 1.0 - 1e-6;
    let round = stock.round_window(sub).filter(|w| {
        let crate::cam::stock::StockShape::Cylinder { axis, .. } = w.shape else { return false };
        slanted || (axis.dot(frame.z).abs() < 1e-6 && cells_for(w.size().max_element()) <= FINE_GUARD_MAX_CELLS)
    });
    let extent = round.as_ref().map_or(sub.size(), |w| w.size()).max_element();
    let window = round.unwrap_or_else(|| stock.window(sub));
    let cells = cells_for(extent).clamp(64, FINE_GUARD_MAX_CELLS);
    let step = (extent / cells as f64).max(0.02);
    let layout = FineFieldLayout { sub: [sub.min, sub.max], stock: stock.clone(), cells, frame: *frame, mantles: mantles.to_vec() };
    let (done, mut fine) = match kept.0.take() {
        Some((l, n, f)) if l == layout && n <= priors.len() => (n, f.field),
        _ => {
            let mut fine = HeightField::from_stock_in_frame_cells(&window, cells, frame);
            mantles.iter().for_each(|m| fine.limit_to_mantle(m));
            (0, fine)
        }
    };
    for (path, r, profile, a) in priors[done..].iter().filter(|(_, _, _, a)| a.dot(frame.z) > 1.0 - 1e-9) {
        fine.apply_toolpath_append_with_profile_ex(path, 1.0, *r, step, *profile, Some(*a));
    }
    let made = FineGuardField { field: fine, step, covers: sub };
    kept.0 = Some((layout, priors.len(), made.clone()));
    Some(made)
}

/// The shared field's cells may be this share of the cutter's Ø at most for
/// what it refuses to stand.
const GUARD_CELL_SHARE: f64 = 0.25;

/// What the engagement guard says to a path the shared field (`cells` wide)
/// refused with `coarse`, on a field fine enough for its cutter: a Ø 2 cutter
/// in cells of 2.5 mm met what it had long taken (2026-12-28). `coarse`
/// stands where the shared field is fine enough itself or the fine one does
/// not hold the whole path.
#[allow(clippy::too_many_arguments)]
fn judged_on_fine_field(
    coarse: crate::cam::engagement_guard::EngagementViolation,
    cells: (f64, f64),
    tp: &Toolpath,
    job: &crate::cam::toolpath_job::ToolpathJobSpec,
    params: &crate::cam::engagement_guard::GuardParams,
    stock: Option<&crate::cam::stock::StockBox>,
    frame: &crate::cam::cut_frame::CutFrame,
    (priors, mantles): (&[GuardPrior], &[crate::cam::mantle::CutMantle]),
) -> Option<crate::cam::engagement_guard::EngagementViolation> {
    if cells.0.max(cells.1) <= GUARD_CELL_SHARE * job.tool.diameter {
        return Some(coarse);
    }
    let Some(fine) = stock.and_then(|st| fine_guard_field(job.feature.bounds, &job.tool, st, frame, priors, mantles, &mut KeptFineField::default())) else {
        return Some(coarse);
    };
    let (cx, cy) = fine.field.cell_size_xy();
    if cx.max(cy) >= 0.5 * cells.0.max(cells.1) {
        return Some(coarse);
    }
    // Every feed with the whole cutter on it, or beside the stock.
    let r = 0.5 * job.tool.diameter;
    let whole = stock.map(|st| st.aabb);
    let held = tp.points.windows(2).filter(|w| w[1].motion != crate::cam::toolpath::MotionType::Rapid).flatten().all(|q| {
        (0..3).filter(|k| frame.z[*k].abs() <= 0.5).all(|k| {
            let at = q.position[k];
            let edge = |lo: bool| whole.is_some_and(|w| if lo { fine.covers.min[k] <= w.min[k] + 1e-9 } else { fine.covers.max[k] >= w.max[k] - 1e-9 });
            (at - r >= fine.covers.min[k] - 1e-6 || edge(true)) && (at + r <= fine.covers.max[k] + 1e-6 || edge(false))
        })
    });
    if !held {
        return Some(coarse);
    }
    let mut params = *params;
    params.removal_step = fine.step;
    crate::cam::engagement_guard::check_toolpath_engagement(tp, &fine.field, &params)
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
type PendingRestMesh = std::sync::mpsc::Receiver<BuiltRestMesh>;

/// The mesh, its colours and (with a window) its graphics buffers.
type BuiltRestMesh = (crate::cad::geometry::RenderMeshData, Option<Vec<[f32; 4]>>, Option<crate::renderer::gpu::PreparedMesh>);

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
    /// The mesh shown before: freed by the next background run (giving back
    /// its 200 MB takes a while).
    old: Option<(crate::cad::geometry::RenderMeshData, Option<Vec<[f32; 4]>>)>,
}

/// Widest cell [mm] of the fields path generation works in (the default
/// raster of 64 cells keeps parts up to 256 mm below it).
pub const PLAN_FIELD_MAX_CELL_MM: f64 = 4.0;
/// The same with several parts on the table: their common stock is large, their
/// holes are not (a Ø 5 bore between other parts was refused at 4 mm, alone it
/// passed).
const SEVERAL_PARTS_MAX_CELL_MM: f64 = 2.0;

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
    /// How each path was made, for a path taken over as it is
    /// ([`parked::Made`]).
    path_made: HashMap<ToolpathId, std::sync::Arc<parked::Made>>,
    /// „Bahnen erzeugen“ of this one operation: the others keep a path made
    /// from the same inputs.
    only_path_of: Option<OperationId>,
    /// The operations the last pass made again, when it was for one
    /// operation only; `None`: all. The others stayed as they were.
    pass_redone: Option<std::collections::HashSet<OperationId>>,
    /// The material after each operation of the running pass; kept
    /// ([`parked::KeptStates`]) once the pass is through.
    pass_states: Vec<(OperationId, parked::PassState)>,
    /// Operations whose path the last pass made or took over (tests).
    #[cfg(test)]
    pub computed: Vec<OperationId>,
    /// Operations whose path the last pass took over (tests).
    #[cfg(test)]
    pub taken_over: Vec<OperationId>,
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
    /// Unsigned distance of the tip to the part's calculation mesh (Phase 16); prefers selection.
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
    /// „Oberfläche messen“: the last figures. Display only.
    pub surface: surface::SurfaceMeasure,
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
    /// Fills graphics buffers in the background (`None` without a window).
    pub mesh_uploader: Option<crate::renderer::gpu::MeshUploader>,
    pub heightfield_resolution: usize,
    /// Several parts are planned at once ([`CamSession::plan_field_resolution`]).
    several_parts: bool,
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
    /// Tests: sinks the path along the surface of a 3D finishing [mm].
    #[cfg(test)]
    pub sink_surface_finish_mm: f64,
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
    /// The rest material follows the playback off the UI thread (set by the
    /// application; tests and the command line get it at once).
    pub background_rest: bool,
    /// Rest material after the paths of the plan, to start from.
    rest_cache: rest_cache::RestCache,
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
            mesh_uploader: None,
            heightfield_resolution: 64,
            several_parts: false,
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
            #[cfg(test)]
            sink_surface_finish_mm: 0.0,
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
            surface: Default::default(),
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
            background_rest: false,
            rest_cache: rest_cache::RestCache::default(),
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
                OperationKind::WrappedEngraving => 24,
                OperationKind::TubeEnd => 25,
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
        self.follow_playback(true);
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
        if self.toolpaths.get(&id).is_some_and(|tp| tp.stays_down) {
            return None;
        }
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

    /// The safe height set by hand to `z` (world). Its distance above the
    /// stock goes with it: the next stock and the next start keep it.
    pub fn set_clearance_z(&mut self, z: f64) {
        self.clearance_z = z;
        let over = z - self.stock.as_ref().map_or(self.wcs_origin.z, |s| s.aabb.max.z);
        if over >= 0.0 {
            self.clearance_offset = over;
        }
    }

    /// The distance above the stock set by hand: the height follows.
    pub fn set_clearance_offset(&mut self, o: f64) {
        self.clearance_offset = o;
        self.clearance_z = self.stock.as_ref().map_or(self.wcs_origin.z, |s| s.aabb.max.z) + o;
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
        self.path_made.clear();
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

    /// 2027-01-01: a project opened left the tool shown before in the view, a
    /// cutter without a holder in the middle of the part; its other tools
    /// stood at the origin.
    #[test]
    fn a_project_opened_shows_one_tool() {
        let mut scene = Scene::new();
        let mut cam = CamSession::new();
        let ids: Vec<_> = [12.0, 6.0, 4.0].map(|d| cam.add_default_end_mill(&mut scene, d).unwrap()).into();
        cam.active_tool = Some(ids[1]);
        let project = cam.to_project(None, &scene);
        let shown = |s: &Scene, k: ObjectKind| s.objects.iter().filter(|o| o.kind == k).count();
        // With its model (a new view) and into the view as it is, twice.
        let mut fresh = Scene::new();
        cam.active_tool = Some(ids[0]);
        cam.reset_for_new_document(&mut fresh).unwrap();
        for s in [&mut fresh, &mut scene] {
            for _ in 0..2 {
                cam.apply_project(s, &project).unwrap();
                assert_eq!((shown(s, ObjectKind::CuttingTool), shown(s, ObjectKind::ToolHolder)), (1, 1));
                assert_eq!((cam.active_tool, cam.tools.len()), (Some(ids[1]), 3));
                assert_eq!(cam.tool_objects.keys().copied().collect::<Vec<_>>(), vec![ids[1]]);
            }
        }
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

/// Turned by no quarter turn: there [`machine_box_in_part`] is far larger
/// than the box (a table turned by 130° would enclose the part above it).
/// Table and work envelope are then checked on the machine instead.
fn turned_askew(placement: &crate::cam::machine_kinematics::MachinePlacement) -> bool {
    let crate::cam::machine_kinematics::MachinePlacement::Turned { q, .. } = *placement else { return false };
    glam::DMat3::from_quat(q).to_cols_array().iter().any(|v| v.abs() > 1e-6 && (v.abs() - 1.0).abs() > 1e-6)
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

/// The meshes the parts are checked by, where they stand; `None`: there is no
/// part. `Err`: one has none, so nobody knows where it ends.
pub(crate) fn parts_as_they_stand(scene: &Scene, doc: Option<&CadDocument>) -> Result<Option<crate::cam::part_edge::Parts>, String> {
    let mut out = Vec::new();
    for o in crate::cam::part_gouge::part_objects(scene) {
        let mesh = crate::cam::part_gouge::part_mesh(scene, doc, o).ok_or_else(|| t!("gouge.no_mesh", name = &o.name))?;
        out.push((mesh, scene.world_matrix(o.id).unwrap_or(glam::DMat4::IDENTITY)));
    }
    Ok((!out.is_empty()).then_some(crate::cam::part_edge::Parts(out)))
}

/// What of the drawings laid on is seen on the parts, kept for the view.
#[derive(Default)]
pub struct LaidOnLines {
    parts: u64,
    kept: HashMap<crate::scene::object_id::FeatureId, (u64, Option<Vec<Vec<DVec3>>>)>,
}

impl LaidOnLines {
    /// Made again where a drawing or a part changed; all of them otherwise
    /// as they were. A part nobody knows the shape of cuts nothing off here.
    pub fn follow(&mut self, engine: &CamEngine, scene: &Scene, doc: Option<&CadDocument>) {
        use crate::cam::engrave_template::is_template;
        use std::hash::{Hash, Hasher};
        let laid = |f: &&crate::cam::feature::CamFeature| f.enabled && f.wrap.is_none() && is_template(f);
        if !engine.features.iter().any(|f| laid(&f)) {
            self.kept.clear();
            return;
        }
        let mut h = std::collections::hash_map::DefaultHasher::new();
        for o in crate::cam::part_gouge::part_objects(scene) {
            (o.id, o.cad_body_id, o.mesh_id).hash(&mut h);
            scene.world_matrix(o.id).map(|m| m.to_cols_array().map(f64::to_bits)).hash(&mut h);
        }
        let key = h.finish();
        if key != self.parts {
            self.kept.clear();
            self.parts = key;
        }
        self.kept.retain(|id, _| engine.features.iter().any(|f| f.id == *id && laid(&f)));
        let mut parts = None;
        for f in engine.features.iter().filter(laid) {
            let mut h = std::collections::hash_map::DefaultHasher::new();
            let mut n = 0usize;
            for p in f.inner_boundary_polylines.iter().flat_map(|r| r.iter().take(2)) {
                p.to_array().map(f64::to_bits).hash(&mut h);
                n += 1;
            }
            (n, f.bounds.map(|b| [b.min, b.max].map(|p| p.to_array().map(f64::to_bits)))).hash(&mut h);
            let key = h.finish();
            if self.kept.get(&f.id).is_some_and(|k| k.0 == key) {
                continue;
            }
            let parts = parts.get_or_insert_with(|| parts_as_they_stand(scene, doc).ok().flatten());
            let lines = parts.as_ref().and_then(|p| crate::cam::part_edge::lines_on(f, p));
            self.kept.insert(f.id, (key, lines));
        }
    }

    /// The lines of `id` where it goes beyond the part.
    pub fn cut_off(&self, id: crate::scene::object_id::FeatureId) -> Option<&[Vec<DVec3>]> {
        self.kept.get(&id)?.1.as_deref()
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
        // An engraving: its outline down to the depth wanted is exempt (one
        // laid on is not in the model, one of the model may go deeper).
        (K::Engraving | K::VCarving, _) if job.feature.kind == crate::cam::feature::FeatureKind::Engraving => {
            // Along the lines of a drawing: only the groove itself.
            let groove = job.feature.follow_lines.then(|| {
                crate::cam::engraving_tool::plan_for(&job.tool, true, job.feature.secondary, job.feature.depth).map_or(0.0, |p| p.r_top)
            });
            Some(part.without_engraving(&job.feature.inner_boundary_polylines, groove))
        }
        // The same round a bar, where it goes deeper than the model.
        // Laid on from a drawing it is not in the model at all.
        (K::Wrapping, _) if job.feature.laid_on => {
            // Abwickeln goes to the feature's floor, whatever the depth says.
            let mut job = job.clone();
            job.depth = 0.0;
            crate::cam::tool_anyway::deeper_zone(&job).map(|z| part.without_anyway_zone(&z))
        }
        (K::WrappedEngraving | K::WrappedVCarving, _) => crate::cam::tool_anyway::deeper_zone(job).map(|z| part.without_anyway_zone(&z)),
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
/// cuts). `None`: other jobs, no outline, nothing sampled. `sloped`: a
/// window in a round tube, whose surface falls off across it — its highest
/// edge lies in that allowance (the first layer was too deep there), so the
/// outline is taken a cell larger instead: rather a layer in air. So are the
/// corners a cutter left, which no cell of the field shows.
fn outline_material_top(
    job: &crate::cam::toolpath_job::ToolpathJobSpec,
    hf: &HeightField,
    frame: &CutFrame,
    sloped: bool,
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
    let grow = if sloped { shrink } else { 0.0 };
    let (x0, x1, y0, y1) = (x0 - grow, x1 + grow, y0 - grow, y1 + grow);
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
            if !sloped
                && (!crate::cam::toolpath_gen::region::point_in_poly(x, y, &ring)
                    || crate::cam::toolpath_gen::poly_offset::dist_point_to_poly_boundary(x, y, &ring) < shrink)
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
/// A window cut out of a tube: its piece comes loose.
const FREE_PIECE_NOTE: &str = "session.free_piece";

#[cfg(test)]
mod fine_guard_tests {
    use super::*;
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::engagement_guard::{GuardParams, GuardRules, check_toolpath_engagement_rules, strip_depth_mm};
    use glam::dvec3;

    /// The 3D-Restschlichten is refused at once only when the finishing
    /// before it was refused: not when that has a path, had nothing to cut,
    /// is switched off or stands on another surface.
    #[test]
    fn rest_finishing_needs_the_finishing_before_it() {
        use crate::cam::operations::{OperationKind, defaults_for_kind};
        use crate::scene::object_id::{FeatureId, OperationId, ToolpathId};
        let rejected: String = t!("session.path_rejected", reason = "x");
        let told = |change: &dyn Fn(&mut crate::cam::operations::CamOperation)| {
            let mut e = CamEngine::default();
            let mut first = defaults_for_kind(OperationId(1), FeatureId(1), OperationKind::ThreeDFinishing);
            first.name = "Schlichten".into();
            first.strategy_notes.push(rejected.clone());
            change(&mut first);
            let mut rest = defaults_for_kind(OperationId(2), FeatureId(1), OperationKind::ThreeDFinishing);
            rest.rest_finish = true;
            e.operations = vec![first, rest];
            e.operation_order = vec![OperationId(1), OperationId(2)];
            assert_eq!(paths::finishing_without_path(&e, OperationId(1)), None);
            paths::finishing_without_path(&e, OperationId(2))
        };
        assert_eq!(told(&|_| {}).as_deref(), Some("Schlichten"));
        assert_eq!(told(&|o| o.toolpath_id = Some(ToolpathId(7))), None);
        assert_eq!(told(&|o| o.strategy_notes.clear()), None);
        assert_eq!(told(&|o| o.enabled = false), None);
        assert_eq!(told(&|o| o.feature_id = FeatureId(9)), None);
    }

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
        let prior = |x: f64| (line(dvec3(x - 6.0, -10.0, 27.0), dvec3(x - 6.0, 110.0, 27.0)).into(), 6.0, RemovalProfile::FlatEnd, DVec3::Z);
        // The finishing cutter runs `ae` into the step.
        let verdict = |ae: f64| {
            let f = fine_guard_field(Some(bb), &crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(1), "t", 3.0), &stock, &frame, &[prior(100.0)], &[], &mut KeptFineField::default()).unwrap();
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

    /// A path from another tool axis (a slanted face milled before) does not
    /// take the field away: the others are replayed, its material stands.
    #[test]
    fn a_path_from_another_axis_leaves_the_guard_field() {
        let bb = Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(60.0, 40.0, 30.0) };
        let stock = crate::cam::stock::StockBox::from_aabb(bb, 0.0);
        let frame = CutFrame::from_approach(dvec3(0.0, 0.0, 30.0), DVec3::Z);
        let tool = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(1), "t", 3.0);
        let prior = |x: f64, axis: DVec3| {
            let ends = [dvec3(x, -10.0, 27.0), dvec3(x, 50.0, 27.0)];
            let points = ends.iter().map(|p| crate::cam::toolpath::ToolpathPoint::xyz(*p, crate::cam::toolpath::MotionType::Feed)).collect();
            (Toolpath::new(crate::scene::object_id::ToolpathId(1), "", points).into(), 6.0, RemovalProfile::FlatEnd, axis)
        };
        let slanted = dvec3(0.0, 1.0, 1.0).normalize();
        let field = |priors: &[GuardPrior]| fine_guard_field(Some(bb), &tool, &stock, &frame, priors, &[], &mut KeptFineField::default()).expect("a field").field;
        let (both, straight) = (field(&[prior(15.0, DVec3::Z), prior(45.0, slanted)]), field(&[prior(15.0, DVec3::Z)]));
        assert_eq!(both.heights, straight.heights);
        assert_ne!(straight.heights, field(&[]).heights);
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

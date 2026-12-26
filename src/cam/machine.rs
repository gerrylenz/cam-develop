//! Machine table + fixture placeholders (Phase 18 / 13.10 CAD).
//!
//! The machine table mesh comes from the `fixtures` folder of the data folder
//! (`tisch.step`, 600×900×20 T-slots, or the machine's own file there).
//! Phase 13.10 also materializes a BREP cache of that STEP for ExactKnown collision.

use crate::cad::geometry::RenderMeshData;
use crate::cad::occt_cyl::{BrepValidation, brep_cache_invalidate_path, validate_brep};
use crate::cad::tessellation::mesh_shape;
use crate::cam::identity_hash::CanonicalHasher;
use crate::cam::rest_machining::brep_collision::materialize_aabb_box_brep;
#[cfg(test)]
use crate::cam::rest_machining::brep_collision::step_to_brep_file;
use crate::cam::rest_machining::obstacles::{CadObstacleGeometry, GeometryQuality};
use crate::cam::stock::StockBox;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{BodyId, MeshId};
use glam::{DVec3, dvec3};
use std::path::{Path, PathBuf};
#[cfg(test)]
use std::sync::OnceLock;

/// Table size without an own one: that of `appdata/fixtures/tisch.step`.
pub const T_SLOT_TABLE_X: f64 = 600.0;
pub const T_SLOT_TABLE_Y: f64 = 900.0;
pub const T_SLOT_TABLE_Z: f64 = 20.0;

/// The shipped table as it stood before 2026-12-21: centered on origin, top
/// face at Z=0.
#[cfg(test)]
pub fn default_machine_table_aabb() -> Aabb {
    table_aabb_of(DVec3::from(default_table_size()))
}

pub fn default_table_size() -> [f64; 3] {
    [T_SLOT_TABLE_X, T_SLOT_TABLE_Y, T_SLOT_TABLE_Z]
}

/// A table of `size` as it stands (2026-12-21): its front left corner and its
/// underside in the machine zero, X0 Y0 Z0.
pub fn table_aabb_at_zero(size: DVec3) -> Aabb {
    Aabb { min: DVec3::ZERO, max: size }
}

/// A table of `size` with its middle over the origin and its top at Z 0, as
/// it stood before (projects from then; many tests).
pub fn table_aabb_of(size: DVec3) -> Aabb {
    Aabb { min: dvec3(-0.5 * size.x, -0.5 * size.y, -size.z), max: dvec3(0.5 * size.x, 0.5 * size.y, 0.0) }
}

/// Machine-table pose. XY is fixed at the origin pose (workpiece/Rohteil move
/// on the table, the table does not follow in XY). M59: with a Rohteil the
/// table top always sits at the Rohteil underside — the Rohteil lies on the
/// table, it never floats above it or sinks into it. The same pose feeds the
/// render mesh and the collision geometry.
/// Since 2026-12-12 the app keeps the table fixed at Z 0 (the stock is laid
/// onto it); this pose remains for the older test set-ups only.
#[cfg(test)]
pub fn machine_table_aabb(stock: Option<&StockBox>) -> Aabb {
    let d = default_machine_table_aabb();
    match stock {
        Some(s) => {
            let dz = s.aabb.min.z - d.max.z;
            Aabb {
                min: dvec3(d.min.x, d.min.y, d.min.z + dz),
                max: dvec3(d.max.x, d.max.y, d.max.z + dz),
            }
        }
        None => d,
    }
}

/// Two clamp blocks on ±X of the stock, sitting on the table top.
pub fn fixture_aabbs(stock: &StockBox) -> [(Aabb, &'static str); 2] {
    let s = stock.aabb;
    let jaw_w = (s.size().x * 0.08).clamp(8.0, 25.0);
    let jaw_h = (s.size().z * 0.55).clamp(10.0, 60.0);
    let jaw_d = (s.size().y * 0.45).clamp(15.0, 80.0);
    let cy = (s.min.y + s.max.y) * 0.5;
    let z0 = s.min.z;
    let z1 = z0 + jaw_h;
    let left = Aabb {
        min: dvec3(s.min.x - jaw_w, cy - jaw_d * 0.5, z0),
        max: dvec3(s.min.x, cy + jaw_d * 0.5, z1),
    };
    let right = Aabb {
        min: dvec3(s.max.x, cy - jaw_d * 0.5, z0),
        max: dvec3(s.max.x + jaw_w, cy + jaw_d * 0.5, z1),
    };
    [(left, t!("machine.jaw_neg_x")), (right, t!("machine.jaw_pos_x"))]
}

/// Which side of its block a jaw stands on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JawSide {
    pub name: &'static str,
    /// At ±Y, else at ±X.
    pub along_y: bool,
    /// On the minus side.
    pub neg: bool,
}

fn swap_xy(b: &Aabb) -> Aabb {
    Aabb { min: dvec3(b.min.y, b.min.x, b.min.z), max: dvec3(b.max.y, b.max.x, b.max.z) }
}

/// The two jaws of one block, at ±X or ±Y.
fn jaw_pair(stock: &StockBox, along_y: bool) -> [(Aabb, JawSide); 2] {
    if !along_y {
        let [(a, an), (b, bn)] = fixture_aabbs(stock);
        return [(a, JawSide { name: an, along_y, neg: true }), (b, JawSide { name: bn, along_y, neg: false })];
    }
    let [(a, _), (b, _)] = fixture_aabbs(&StockBox::from_aabb(swap_xy(&stock.aabb), 0.0));
    [
        (swap_xy(&a), JawSide { name: t!("machine.jaw_neg_y"), along_y, neg: true }),
        (swap_xy(&b), JawSide { name: t!("machine.jaw_pos_y"), along_y, neg: false }),
    ]
}

/// The jaws of a stock: two on ±X, or two for each raw block — on ±X, where
/// a neighbour stands in the way on ±Y. `Err`: no room on either side.
pub fn stock_jaws(stock: &StockBox) -> Result<Vec<(Aabb, JawSide)>, String> {
    let Some(blocks) = stock.blocks() else { return Ok(jaw_pair(stock, false).to_vec()) };
    let meet = |a: &Aabb, b: &Aabb| (a.max.min(b.max) - a.min.max(b.min)).min_element() > 1e-6;
    let mut out: Vec<(Aabb, JawSide)> = Vec::new();
    for (i, b) in blocks.iter().enumerate() {
        let free = |pair: &[(Aabb, JawSide); 2]| {
            pair.iter().all(|(j, _)| {
                !out.iter().any(|(o, _)| meet(j, o)) && !blocks.iter().enumerate().any(|(k, n)| k != i && meet(j, &n.stock.aabb))
            })
        };
        let pair = [false, true].into_iter().map(|y| jaw_pair(&b.stock, y)).find(free).ok_or_else(|| {
            let need = |y: bool| {
                let s = jaw_pair(&b.stock, y)[0].0.size();
                if y { s.y } else { s.x }
            };
            t!("machine.no_room_for_jaws", n = i + 1, need = format!("{:.0}", (2.0 * need(false).min(need(true))).ceil()))
        })?;
        out.extend(pair);
    }
    Ok(out)
}

/// The table model (2026-12-21): `own`, a file name in the `fixtures`
/// folder of the data folder, else `tisch.step` there. Never from elsewhere;
/// `None` when it is not there (the table is then drawn as a plain plate).
pub fn table_step_path(own: &str) -> Option<PathBuf> {
    // The bare name: no way out of the folder.
    let own = Path::new(own.trim()).file_name().and_then(|n| n.to_str());
    let name = own.unwrap_or(crate::app::appdata::TABLE_FILE);
    // Tests do not depend on what this machine has in its data folder.
    #[cfg(test)]
    if name == crate::app::appdata::TABLE_FILE {
        return Some(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("appdata/fixtures").join(name));
    }
    crate::app::appdata::fixture_file(name)
}

/// The chuck STEP (accepted 2026-12-06): `CAM_FUTTER_STEP`, the machine's
/// own file, else `futter_k11_100.step` in the app's `fixtures` folder
/// (2026-12-18), in the project's `appdata/fixtures` when run from the
/// source. Axis +X, chuck face at X 0.
pub fn chuck_step_path(own: &str) -> Option<PathBuf> {
    if let Ok(p) = std::env::var("CAM_FUTTER_STEP") {
        let path = PathBuf::from(p);
        if path.is_file() {
            return Some(path);
        }
    }
    if !own.trim().is_empty() {
        let p = PathBuf::from(own.trim());
        if p.is_file() {
            return Some(p);
        }
    }
    fixture_step_path(crate::app::appdata::CHUCK_FILE)
}

/// A model of the app's `fixtures` folder, else of the project's
/// `appdata/fixtures` (run from the source).
pub fn fixture_step_path(name: &str) -> Option<PathBuf> {
    if let Some(p) = crate::app::appdata::fixture_file(name) {
        return Some(p);
    }
    let dev = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("appdata/fixtures").join(name);
    dev.is_file().then_some(dev)
}

/// Vise jaw model (`spannbacke.step`, 2026-12-18): contact face at X 0, the
/// jaw towards +X, standing on Z 0, centred in Y.
pub const JAW_W: f64 = 20.0;
pub const JAW_L: f64 = 100.0;
pub const JAW_H: f64 = 40.0;

/// The vise jaw shape (see [`JAW_W`]): serrations across the contact face,
/// two counterbored screw holes from the back, the top back edge chamfered.
#[cfg(test)]
pub fn vise_jaw_shape() -> opencascade::primitives::Shape {
    use opencascade::primitives::Shape;
    let mut s: Shape = Shape::box_from_corners(dvec3(0.0, -0.5 * JAW_L, 0.0), dvec3(JAW_W, 0.5 * JAW_L, JAW_H));
    // Grooves along Y on the contact face, the lower part free.
    for k in 0..5 {
        let z = 0.45 * JAW_H + k as f64 * 0.11 * JAW_H;
        let g = Shape::box_from_corners(dvec3(-0.1, -0.5 * JAW_L - 0.1, z), dvec3(0.8, 0.5 * JAW_L + 0.1, z + 1.4));
        s = s.subtract(&g).into();
    }
    for y in [-0.27 * JAW_L, 0.27 * JAW_L] {
        let hole = Shape::cylinder(dvec3(-0.1, y, 0.5 * JAW_H), 4.5, DVec3::X, JAW_W + 0.2);
        let head = Shape::cylinder(dvec3(JAW_W - 6.0, y, 0.5 * JAW_H), 7.5, DVec3::X, 6.1);
        s = s.subtract(&hole).into();
        s = s.subtract(&head).into();
    }
    let cut = Shape::box_from_corners(dvec3(-3.0, -0.5 * JAW_L - 1.0, -3.0), dvec3(3.0, 0.5 * JAW_L + 1.0, 3.0))
        .rotated(DVec3::Y, 45f64.to_radians())
        .translated(dvec3(JAW_W, 0.0, JAW_H));
    s.subtract(&cut).into()
}

/// The vise jaw mesh (cached), `None` when the model is missing.
pub fn jaw_mesh_template() -> Option<RenderMeshData> {
    static CACHE: std::sync::Mutex<Option<(PathBuf, RenderMeshData)>> = std::sync::Mutex::new(None);
    let path = fixture_step_path(crate::app::appdata::JAW_FILE)?;
    let mut c = CACHE.lock().ok()?;
    if let Some((p, m)) = c.as_ref() {
        if *p == path {
            return Some(m.clone());
        }
    }
    let shape = crate::cad::step_io::read_step(&path).ok()?;
    let mesh = mesh_shape(&shape, CHUCK_MESH_TOL_MM, MeshId(0), BodyId(0), None).ok()?;
    *c = Some((path, mesh.clone()));
    Some(mesh)
}

/// The jaw `mesh` (model frame) fitted into the jaw box `bb`, its contact
/// face against the stock: `toward_neg_x` for the jaw on −X (mirrored, the
/// contact face at `bb.max.x`).
fn fit_jaw_mesh(mesh: &mut RenderMeshData, bb: &Aabb, toward_neg_x: bool) {
    let s = bb.size();
    let k = dvec3(s.x / JAW_W, s.y / JAW_L, s.z / JAW_H);
    for v in &mut mesh.vertices {
        let x = if toward_neg_x { bb.max.x - v.x * k.x } else { bb.min.x + v.x * k.x };
        *v = dvec3(x, 0.5 * (bb.min.y + bb.max.y) + v.y * k.y, bb.min.z + v.z * k.z);
    }
    let m = dvec3(if toward_neg_x { -1.0 } else { 1.0 }, 1.0, 1.0);
    for n in &mut mesh.normals {
        // Normals of a scaled mesh: divided by the scale.
        *n = (*n * m / k).normalize_or_zero();
    }
    if toward_neg_x {
        // Mirrored: the triangles turn the other way round.
        for t in mesh.indices.chunks_mut(3) {
            t.swap(1, 2);
        }
    }
}

/// The jaw model fitted into `bb` on its side of the block.
pub fn fit_jaw_mesh_at(mesh: &mut RenderMeshData, bb: &Aabb, side: JawSide) {
    if !side.along_y {
        return fit_jaw_mesh(mesh, bb, side.neg);
    }
    fit_jaw_mesh(mesh, &swap_xy(bb), side.neg);
    for v in mesh.vertices.iter_mut().chain(mesh.normals.iter_mut()) {
        *v = dvec3(v.y, v.x, v.z);
    }
    // Mirrored: the triangles turn the other way round.
    for t in mesh.indices.chunks_mut(3) {
        t.swap(1, 2);
    }
}

pub use crate::geometry::tolerances::CHUCK_MESH_TOL_MM;

/// Tessellated chuck STEP in its own coordinates, cached until the file
/// changes (another one, a download over it).
pub fn chuck_mesh_template(path: &Path) -> Result<RenderMeshData, String> {
    type Key = (PathBuf, u64, Option<std::time::SystemTime>);
    static CACHE: std::sync::Mutex<Option<(Key, RenderMeshData)>> = std::sync::Mutex::new(None);
    let meta = std::fs::metadata(path).map_err(|e| t!("machine.chuck_step_read", path = path.display(), e = e))?;
    let key: Key = (path.to_path_buf(), meta.len(), meta.modified().ok());
    let mut c = CACHE.lock().map_err(|_| t!("machine.chuck_cache_locked").to_string())?;
    if let Some((k, m)) = c.as_ref() {
        if *k == key {
            return Ok(m.clone());
        }
    }
    let shape = crate::cad::step_io::read_step(path).map_err(|e| t!("machine.chuck_step_read", path = path.display(), e = e))?;
    let mesh = mesh_shape(&shape, CHUCK_MESH_TOL_MM, MeshId(0), BodyId(0), None).map_err(|e| e.to_string())?;
    *c = Some((key, mesh.clone()));
    Ok(mesh)
}

/// [`open_chuck_jaws_onto`] a round part of radius `part_r`.
pub fn open_chuck_jaws(mesh: &mut RenderMeshData, part_r: f64) -> usize {
    open_chuck_jaws_onto(mesh, |_, _, _| part_r).0
}

/// Opens the jaws of a chuck model (local coordinates: axis +X, face at
/// X 0, jaws in front of it) onto what it holds: `reach(d, p, w)` is how far
/// that stands out in the jaw's direction `d` within `w` to either side
/// (along `p`); the jaws move together, so the furthest counts. Each jaw —
/// the vertices in front of the face, grouped by their direction about the
/// axis — slides out along its direction until its inner end meets the
/// part, together with its foot in the guide behind the face (down to
/// `GUIDE_DEPTH` + 0.5). Jaws already further out stay. Returns the number
/// of jaws found and the radius they were opened to.
pub fn open_chuck_jaws_onto(mesh: &mut RenderMeshData, reach: impl Fn(DVec3, DVec3, f64) -> f64) -> (usize, f64) {
    let foot = -(crate::cam::chuck_model::GUIDE_DEPTH + 0.5);
    // Directions about the axis of the vertices in front of the face.
    let mut front: Vec<(f64, DVec3)> = mesh
        .vertices
        .iter()
        .filter(|v| v.x > 1e-3 && v.y.hypot(v.z) > 1e-6)
        .map(|v| (v.z.atan2(v.y), *v))
        .collect();
    if front.is_empty() {
        return (0, 0.0);
    }
    front.sort_by(|a, b| a.0.total_cmp(&b.0));
    // Groups: a gap of more than 20° between neighbouring directions
    // separates two jaws (the first and the last group may join across ±180°).
    let gap = 20f64.to_radians();
    let mut groups: Vec<Vec<DVec3>> = vec![vec![front[0].1]];
    for w in front.windows(2) {
        if w[1].0 - w[0].0 > gap {
            groups.push(Vec::new());
        }
        groups.last_mut().unwrap().push(w[1].1);
    }
    if groups.len() > 1 && front[0].0 + std::f64::consts::TAU - front[front.len() - 1].0 <= gap {
        let first = groups.remove(0);
        groups.last_mut().unwrap().extend(first);
    }
    let jaws: Vec<(DVec3, DVec3, f64, f64)> = groups
        .iter()
        .filter_map(|g| {
            let d = g.iter().fold(DVec3::ZERO, |a, v| a + dvec3(0.0, v.y, v.z).normalize()).normalize_or_zero();
            if d == DVec3::ZERO {
                return None;
            }
            let p = DVec3::X.cross(d);
            let w = g.iter().map(|v| v.dot(p).abs()).fold(0.0, f64::max);
            let r = g.iter().map(|v| v.dot(d)).fold(f64::INFINITY, f64::min);
            Some((d, p, w, r))
        })
        .collect();
    let part_r = jaws.iter().map(|(d, p, w, _)| reach(*d, *p, *w)).fold(0.0, f64::max);
    for v in mesh.vertices.iter_mut() {
        if v.x < foot {
            continue;
        }
        for (d, p, w, r) in &jaws {
            if part_r > *r && v.dot(*p).abs() <= w + 1e-6 && v.dot(*d) >= r - 1e-6 {
                *v += *d * (part_r - r);
                break;
            }
        }
    }
    (jaws.len(), part_r)
}

/// Chuck measures from its model (axis +X, face at X 0): Ø across the axis,
/// body length behind the face, jaw overhang in front of it.
pub fn chuck_dims_from_model(path: &Path) -> Result<(f64, f64, f64), String> {
    let m = chuck_mesh_template(path)?;
    let (lo, hi) = m
        .vertices
        .iter()
        .fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |(lo, hi), v| (lo.min(*v), hi.max(*v)));
    if m.vertices.is_empty() || lo.x >= -1e-6 {
        return Err(t!("machine.chuck_step_axis").into());
    }
    let d = (hi.y - lo.y).max(hi.z - lo.z);
    Ok(((d * 10.0).round() / 10.0, (-lo.x * 10.0).round() / 10.0, (hi.x.max(0.0) * 10.0).round() / 10.0))
}

/// The table model as mesh in its own coordinates and its box, cached until
/// the file changes (a download, an own file).
fn table_mesh_template(path: &Path) -> Result<(RenderMeshData, Aabb), String> {
    type Key = (PathBuf, u64, Option<std::time::SystemTime>);
    static CACHE: std::sync::Mutex<Option<(Key, Result<(RenderMeshData, Aabb), String>)>> = std::sync::Mutex::new(None);
    let meta = std::fs::metadata(path).map_err(|e| t!("machine.step_read", path = path.display(), e = e))?;
    let key: Key = (path.to_path_buf(), meta.len(), meta.modified().ok());
    let mut c = CACHE.lock().unwrap_or_else(|e| e.into_inner());
    if let Some((k, m)) = c.as_ref() {
        if *k == key {
            return m.clone();
        }
    }
    let load = || {
        let shape = crate::cad::step_io::read_step(path).map_err(|e| t!("machine.step_read", path = path.display(), e = e))?;
        // Medium deflection is enough for a prismatic T-slot plate.
        let mesh = mesh_shape(&shape, 0.25, MeshId(0), BodyId(0), None).map_err(|e| e.to_string())?;
        let bb = Aabb {
            min: mesh.vertices.iter().fold(DVec3::splat(f64::INFINITY), |a, v| a.min(*v)),
            max: mesh.vertices.iter().fold(DVec3::splat(f64::NEG_INFINITY), |a, v| a.max(*v)),
        };
        if mesh.vertices.is_empty() || bb.size().min_element() < 1e-3 {
            return Err(t!("machine.table_step_empty", path = path.display()).to_string());
        }
        Ok((mesh, bb))
    };
    let made = load();
    *c = Some((key, made.clone()));
    made
}

/// Size of a table model (X, Y, thickness) [mm], to 0.1 mm.
pub fn table_dims_from_model(path: &Path) -> Result<[f64; 3], String> {
    let s = table_mesh_template(path)?.1.size();
    Ok([s.x, s.y, s.z].map(|v| (v * 10.0).round() / 10.0))
}

/// Cached BREP of the shipped `tisch.step` (local coords, origin = plate corner).
#[cfg(test)]
pub fn tisch_brep_path() -> Option<&'static Path> {
    static BREP: OnceLock<Option<PathBuf>> = OnceLock::new();
    let stored = BREP.get_or_init(|| {
        let step = table_step_path("")?;
        let dir = PathBuf::from(std::env::var_os("HOME").unwrap_or_else(|| ".".into()))
            .join(".cache/cam-develop/phase13_10/brep_cache");
        let _ = std::fs::create_dir_all(&dir);
        let out = dir.join("tisch.brep");
        if !out.is_file() {
            if let Err(e) = step_to_brep_file(&step, &out) {
                eprintln!("cam-develop: tisch BREP cache: {e}");
                return None;
            }
        }
        Some(out)
    });
    stored.as_deref()
}

/// CAD obstacle for the machine table in world space.
///
/// ExactKnown **prismatic box** matching the table AABB (fast, conservative —
/// T-slot voids count as solid).
pub fn machine_table_cad(world_bb: &Aabb) -> Option<CadObstacleGeometry> {
    let dir = PathBuf::from(std::env::var_os("HOME").unwrap_or_else(|| ".".into()))
        .join(".cache/cam-develop/phase13_10/brep_cache");
    let _ = std::fs::create_dir_all(&dir);
    // World-frame box (local_origin = 0) so queries need no translation.
    let path = materialize_content_addressed_box(&dir, "tisch_prism", world_bb.min, world_bb.max)?;
    Some(CadObstacleGeometry {
        brep_path: path,
        local_origin_world: DVec3::ZERO,
        bounds_world: *world_bb,
        geometry_quality: GeometryQuality::ExactKnown,
        geometry_version: 1,
        transform_version: 1,
        prismatic_aabb_solid: true,
    })
}

/// Prismatic ExactKnown solid for a fixture AABB (box BREP in world coords).
pub fn fixture_cad_from_aabb(aabb: &Aabb, name: &str) -> Option<CadObstacleGeometry> {
    let dir = PathBuf::from(std::env::var_os("HOME").unwrap_or_else(|| ".".into()))
        .join(".cache/cam-develop/phase13_10/brep_cache");
    let _ = std::fs::create_dir_all(&dir);
    let safe: String = name
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
        .collect();
    let path =
        materialize_content_addressed_box(&dir, &format!("fixture_{safe}"), aabb.min, aabb.max)?;
    Some(CadObstacleGeometry {
        brep_path: path,
        local_origin_world: DVec3::ZERO,
        bounds_world: *aabb,
        geometry_quality: GeometryQuality::ExactKnown,
        geometry_version: 1,
        transform_version: 1,
        prismatic_aabb_solid: true,
    })
}

/// Box BREP in a shared cache dir, named by its content (`<stem>_<hash>.brep`).
///
/// A fixed name per caller (former `tisch_prism.brep`) let a later call with a
/// different box overwrite the file an earlier `CadObstacleGeometry` still
/// points to — and let parallel processes clobber each other. Here:
/// * the name binds the exact min/max (canonical f64 bits), so a path always
///   holds exactly one box,
/// * an existing, valid file is reused without rewriting,
/// * new files are written under a unique temporary name and renamed into
///   place, so readers never see a partial file.
fn materialize_content_addressed_box(
    dir: &Path,
    stem: &str,
    min: DVec3,
    max: DVec3,
) -> Option<PathBuf> {
    use std::sync::atomic::{AtomicU64, Ordering};
    static SEQ: AtomicU64 = AtomicU64::new(0);
    let mut h = CanonicalHasher::new("aabb_box_brep.v1");
    h.vec3(min, "box.min").ok()?;
    h.vec3(max, "box.max").ok()?;
    let hex = h.finalize().to_hex();
    let name = format!("{stem}_{}", &hex[..16]);
    let final_path = dir.join(format!("{name}.brep"));
    if final_path.is_file() && matches!(validate_brep(&final_path), BrepValidation::Ok { .. }) {
        return Some(final_path);
    }
    let tmp_stem = format!(
        "{name}.tmp{}_{}",
        std::process::id(),
        SEQ.fetch_add(1, Ordering::Relaxed)
    );
    let tmp = materialize_aabb_box_brep(dir, &tmp_stem, min, max)?;
    let renamed = std::fs::rename(&tmp, &final_path);
    brep_cache_invalidate_path(&tmp);
    if renamed.is_err() {
        let _ = std::fs::remove_file(&tmp);
        return None;
    }
    brep_cache_invalidate_path(&final_path);
    Some(final_path)
}

/// The table model `path` in `world_bb`: its box onto the table's (a size
/// entered other than the model's stretches it), wherever its zero lies.
pub fn table_mesh_at(path: &Path, mesh_id: MeshId, world_bb: &Aabb) -> Result<RenderMeshData, String> {
    let (tmpl, bb) = table_mesh_template(path)?;
    let mut k = world_bb.size() / bb.size();
    // Within the rounding of [`table_dims_from_model`]: as modelled.
    if ((k - DVec3::ONE) * bb.size()).abs().max_element() < 0.06 {
        k = DVec3::ONE;
    }
    // Middle on middle, top on top.
    let from = dvec3(bb.center().x, bb.center().y, bb.max.z);
    let to = dvec3(world_bb.center().x, world_bb.center().y, world_bb.max.z);
    Ok(RenderMeshData {
        id: mesh_id,
        cad_body_id: BodyId(0),
        cad_face_id: None,
        vertices: tmpl.vertices.iter().map(|v| (*v - from) * k + to).collect(),
        // Normals of a scaled mesh: divided by the scale.
        normals: tmpl.normals.iter().map(|n| (*n / k).normalize_or_zero()).collect(),
        indices: tmpl.indices,
    })
}

/// Axis-aligned box mesh (fixtures / fallbacks).
pub fn box_mesh(mesh_id: MeshId, bb: &Aabb) -> RenderMeshData {
    let mut vertices = Vec::new();
    let mut normals = Vec::new();
    let mut indices = Vec::new();
    append_box(&mut vertices, &mut normals, &mut indices, bb.min, bb.max);
    RenderMeshData {
        id: mesh_id,
        cad_body_id: BodyId(0),
        cad_face_id: None,
        vertices,
        normals,
        indices,
    }
}

fn append_box(
    vertices: &mut Vec<DVec3>,
    normals: &mut Vec<DVec3>,
    indices: &mut Vec<u32>,
    min: DVec3,
    max: DVec3,
) {
    let (x0, y0, z0) = (min.x, min.y, min.z);
    let (x1, y1, z1) = (max.x, max.y, max.z);
    let base = vertices.len() as u32;
    vertices.extend_from_slice(&[
        dvec3(x0, y0, z0),
        dvec3(x1, y0, z0),
        dvec3(x1, y1, z0),
        dvec3(x0, y1, z0),
        dvec3(x0, y0, z1),
        dvec3(x1, y0, z1),
        dvec3(x1, y1, z1),
        dvec3(x0, y1, z1),
        dvec3(x0, y0, z0),
        dvec3(x1, y0, z0),
        dvec3(x1, y0, z1),
        dvec3(x0, y0, z1),
        dvec3(x0, y1, z0),
        dvec3(x1, y1, z0),
        dvec3(x1, y1, z1),
        dvec3(x0, y1, z1),
        dvec3(x0, y0, z0),
        dvec3(x0, y1, z0),
        dvec3(x0, y1, z1),
        dvec3(x0, y0, z1),
        dvec3(x1, y0, z0),
        dvec3(x1, y1, z0),
        dvec3(x1, y1, z1),
        dvec3(x1, y0, z1),
    ]);
    normals.extend_from_slice(&[
        dvec3(0.0, 0.0, -1.0),
        dvec3(0.0, 0.0, -1.0),
        dvec3(0.0, 0.0, -1.0),
        dvec3(0.0, 0.0, -1.0),
        dvec3(0.0, 0.0, 1.0),
        dvec3(0.0, 0.0, 1.0),
        dvec3(0.0, 0.0, 1.0),
        dvec3(0.0, 0.0, 1.0),
        dvec3(0.0, -1.0, 0.0),
        dvec3(0.0, -1.0, 0.0),
        dvec3(0.0, -1.0, 0.0),
        dvec3(0.0, -1.0, 0.0),
        dvec3(0.0, 1.0, 0.0),
        dvec3(0.0, 1.0, 0.0),
        dvec3(0.0, 1.0, 0.0),
        dvec3(0.0, 1.0, 0.0),
        dvec3(-1.0, 0.0, 0.0),
        dvec3(-1.0, 0.0, 0.0),
        dvec3(-1.0, 0.0, 0.0),
        dvec3(-1.0, 0.0, 0.0),
        dvec3(1.0, 0.0, 0.0),
        dvec3(1.0, 0.0, 0.0),
        dvec3(1.0, 0.0, 0.0),
        dvec3(1.0, 0.0, 0.0),
    ]);
    // Counter-clockwise seen from outside (front faces; the viewport culls
    // back faces): −Z, +Y and −X need the reversed vertex order. With −Y
    // reversed and +Y not, both Y sides were culled from outside and the
    // box looked transparent (Opferplatte, jaws).
    for face in 0..6u32 {
        let b = base + face * 4;
        if matches!(face, 0 | 3 | 4) {
            indices.extend_from_slice(&[b, b + 2, b + 1, b, b + 3, b + 2]);
        } else {
            indices.extend_from_slice(&[b, b + 1, b + 2, b, b + 2, b + 3]);
        }
    }
}

#[cfg(test)]
mod box_winding_tests {
    use super::*;

    #[test]
    fn box_mesh_triangles_face_outwards() {
        let bb = Aabb { min: dvec3(-1.0, -2.0, -3.0), max: dvec3(4.0, 5.0, 6.0) };
        let m = box_mesh(MeshId(1), &bb);
        let c = 0.5 * (bb.min + bb.max);
        for t in m.indices.chunks_exact(3) {
            let (a, b, d) = (m.vertices[t[0] as usize], m.vertices[t[1] as usize], m.vertices[t[2] as usize]);
            let n = (b - a).cross(d - a);
            // Counter-clockwise from outside: the winding normal points away
            // from the centre and along the stored normal.
            assert!(n.dot((a + b + d) / 3.0 - c) > 0.0, "inward triangle {t:?}");
            assert!(n.dot(m.normals[t[0] as usize]) > 0.0, "winding against the normal {t:?}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;

    /// Writes `appdata/fixtures/spannbacke.step` (then run
    /// scripts/appdata-manifest.sh).
    /// Run: cargo test --release make_vise_jaw_step -- --ignored
    #[test]
    #[ignore]
    fn make_vise_jaw_step() {
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/fixtures").join(crate::app::appdata::JAW_FILE);
        crate::cad::step_io::write_step(&vise_jaw_shape(), &p).unwrap();
        eprintln!("written {}", p.display());
    }

    /// The jaw model fills its box: on +X with the contact face against
    /// the stock (box min x), on −X mirrored (box max x).
    #[test]
    fn jaw_mesh_fits_its_box_on_either_side() {
        let mesh = jaw_mesh_template().expect("jaw model");
        let bb = Aabb { min: dvec3(50.0, -10.0, 0.0), max: dvec3(62.0, 30.0, 25.0) };
        for neg in [false, true] {
            let mut m = mesh.clone();
            fit_jaw_mesh(&mut m, &bb, neg);
            let (lo, hi) = m.vertices.iter().fold((DVec3::splat(f64::MAX), DVec3::splat(f64::MIN)), |(a, b), v| (a.min(*v), b.max(*v)));
            assert!((lo - bb.min).abs().max_element() < 1e-6 && (hi - bb.max).abs().max_element() < 1e-6, "{neg}: {lo} {hi}");
            // The serrated contact face lies against the stock side.
            let face_x = if neg { bb.max.x } else { bb.min.x };
            assert!(m.vertices.iter().filter(|v| (v.x - face_x).abs() < 1e-6).count() > 8, "{neg}");
            // Normals of the back face point away from the stock.
            let back_x = if neg { bb.min.x } else { bb.max.x };
            let out = if neg { -1.0 } else { 1.0 };
            let ok = m.vertices.iter().zip(&m.normals).filter(|(v, _)| (v.x - back_x).abs() < 1e-6).all(|(_, n)| n.x * out > -1e-6);
            assert!(ok, "{neg}");
        }
    }

    /// Raw blocks: jaws on ±X with room there, on ±Y in a tight row; none
    /// where neither side is free. The model turned to ±Y fills its box.
    #[test]
    fn every_raw_block_gets_its_jaws_where_there_is_room() {
        let at = |x: f64, y: f64| crate::cam::stock::StockBlock {
            bodies: vec![],
            stock: StockBox::from_aabb(Aabb { min: dvec3(x, y, 0.0), max: dvec3(x + 60.0, y + 40.0, 20.0) }, 0.0),
        };
        let jaws = |at: Vec<crate::cam::stock::StockBlock>| stock_jaws(&StockBox::from_blocks(at).unwrap());
        assert!(jaws(vec![at(0.0, 0.0), at(80.0, 0.0)]).unwrap().iter().all(|j| !j.1.along_y));
        let row = jaws(vec![at(0.0, 0.0), at(65.0, 0.0), at(130.0, 0.0)]).unwrap();
        assert_eq!(row.len(), 6);
        assert!(row.iter().all(|j| j.1.along_y), "{row:?}");
        let grid: Vec<_> = (0..9).map(|i| at(65.0 * (i % 3) as f64, 45.0 * (i / 3) as f64)).collect();
        assert!(jaws(grid).is_err());
        assert!(StockBox::from_blocks(vec![at(0.0, 0.0), at(59.0, 39.0)]).is_err());

        let mesh = jaw_mesh_template().expect("jaw model");
        for (bb, side) in &row[..2] {
            let mut m = mesh.clone();
            fit_jaw_mesh_at(&mut m, bb, *side);
            let (lo, hi) = m.vertices.iter().fold((DVec3::splat(f64::MAX), DVec3::splat(f64::MIN)), |(a, b), v| (a.min(*v), b.max(*v)));
            assert!((lo - bb.min).abs().max_element() < 1e-6 && (hi - bb.max).abs().max_element() < 1e-6, "{side:?}");
            let face = if side.neg { bb.max.y } else { bb.min.y };
            assert!(m.vertices.iter().filter(|v| (v.y - face).abs() < 1e-6).count() > 8, "{side:?}");
            // The triangles look outwards: the volume counts positive.
            let v: f64 = m.indices.chunks(3).map(|t| m.vertices[t[0] as usize].dot(m.vertices[t[1] as usize].cross(m.vertices[t[2] as usize]))).sum();
            let v0: f64 = mesh.indices.chunks(3).map(|t| mesh.vertices[t[0] as usize].dot(mesh.vertices[t[1] as usize].cross(mesh.vertices[t[2] as usize]))).sum();
            assert!(v * v0 > 0.0, "{side:?}");
        }
    }

    fn boxed(dir: &Path, stem: &str, max_x: f64) -> Option<PathBuf> {
        materialize_content_addressed_box(dir, stem, DVec3::ZERO, dvec3(max_x, 10.0, 1.0))
    }

    fn tmp_leftovers(dir: &Path) -> usize {
        std::fs::read_dir(dir)
            .unwrap()
            .filter_map(Result::ok)
            .filter(|e| e.file_name().to_string_lossy().contains(".tmp"))
            .count()
    }

    /// The bundled chuck opened onto a Ø50 part: three jaws, each with its
    /// inner end at r 25 and its full length; the body stays.
    #[test]
    fn chuck_jaws_open_onto_the_part() {
        let Some(path) = chuck_step_path("") else { return };
        let closed = chuck_mesh_template(&path).unwrap();
        let mut m = closed.clone();
        assert_eq!(open_chuck_jaws(&mut m, 25.0), 3);
        let jaw_r = |m: &RenderMeshData| m.vertices.iter().filter(|v| v.x > 1e-3).map(|v| v.y.hypot(v.z)).fold(f64::INFINITY, f64::min);
        let len = |m: &RenderMeshData| m.vertices.iter().map(|v| v.x).fold(f64::NEG_INFINITY, f64::max);
        assert!(jaw_r(&closed) < 20.0, "closed jaws: {}", jaw_r(&closed));
        // Inner corners of a jaw 14 wide: √(25² + 7²).
        assert!(jaw_r(&m) >= 25.0 - 1e-6 && jaw_r(&m) < 26.5, "{}", jaw_r(&m));
        assert!((len(&m) - len(&closed)).abs() < 1e-9);
        let behind = |m: &RenderMeshData| m.vertices.iter().filter(|v| v.x < -4.0).count();
        assert!(closed.vertices.iter().zip(&m.vertices).filter(|(a, _)| a.x < -4.0).all(|(a, b)| a == b) && behind(&m) > 0);
        // Already open enough: nothing moves.
        let mut n = closed.clone();
        open_chuck_jaws(&mut n, 5.0);
        assert_eq!(n.vertices, closed.vertices);
    }

    #[test]
    fn content_addressed_box_never_overwrites_another_box() {
        let dir = tempfile::tempdir().unwrap();
        let a = boxed(dir.path(), "tisch_prism", 10.0).unwrap();
        let a_bytes = std::fs::read(&a).unwrap();
        // Different box → different file; the first file stays untouched.
        let b = boxed(dir.path(), "tisch_prism", 20.0).unwrap();
        assert_ne!(a, b);
        assert_eq!(std::fs::read(&a).unwrap(), a_bytes, "earlier file changed");
        // Same box → same path, reused (content unchanged).
        let a2 = boxed(dir.path(), "tisch_prism", 10.0).unwrap();
        assert_eq!(a, a2);
        assert_eq!(std::fs::read(&a2).unwrap(), a_bytes);
        assert!(matches!(validate_brep(&a), BrepValidation::Ok { .. }));
        assert!(matches!(validate_brep(&b), BrepValidation::Ok { .. }));
        assert_eq!(tmp_leftovers(dir.path()), 0, "no temporary files left");
        // Non-finite input is refused, not written.
        let nan = dvec3(f64::NAN, 0.0, 0.0);
        assert!(materialize_content_addressed_box(dir.path(), "x", nan, DVec3::ONE).is_none());
    }

    #[test]
    fn machine_table_cad_paths_bind_the_box() {
        let t1 = Aabb {
            min: dvec3(-300.0, -450.0, -20.0),
            max: dvec3(300.0, 450.0, 0.0),
        };
        let t2 = Aabb {
            min: dvec3(-300.0, -450.0, -25.0),
            max: dvec3(300.0, 450.0, 0.0),
        };
        let c1 = machine_table_cad(&t1).unwrap();
        let c2 = machine_table_cad(&t2).unwrap();
        assert_ne!(c1.brep_path, c2.brep_path);
        assert_eq!(machine_table_cad(&t1).unwrap().brep_path, c1.brep_path);
        let j1 = fixture_cad_from_aabb(&t1, "jaw0").unwrap();
        let j2 = fixture_cad_from_aabb(&t2, "jaw0").unwrap();
        assert_ne!(j1.brep_path, j2.brep_path);
    }

    /// The model stands with its top on the table's top, as modelled when
    /// the size is its own, else stretched to the size entered; its zero may
    /// lie anywhere.
    #[test]
    fn the_table_model_fits_the_entered_size() {
        let path = table_step_path("").expect("appdata/fixtures/tisch.step");
        assert_eq!(table_dims_from_model(&path).unwrap(), default_table_size());
        let extent = |m: &RenderMeshData| {
            m.vertices.iter().fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |a, v| (a.0.min(*v), a.1.max(*v)))
        };
        let dir = tempfile::tempdir().unwrap();
        let own = dir.path().join("mein.step");
        opencascade::primitives::Shape::box_from_corners(dvec3(100.0, -50.0, 7.0), dvec3(500.0, 250.0, 47.0)).write_step(&own).unwrap();
        assert_eq!(table_dims_from_model(&own).unwrap(), [400.0, 300.0, 40.0]);
        for (p, size) in [(&path, dvec3(600.0, 900.0, 20.0)), (&path, dvec3(800.0, 450.0, 35.0)), (&own, dvec3(400.0, 300.0, 40.0))] {
            let bb = table_aabb_of(size);
            let m = table_mesh_at(p, MeshId(1), &bb).unwrap();
            let (lo, hi) = extent(&m);
            assert!((lo - bb.min).length() < 1e-6 && (hi - bb.max).length() < 1e-6, "{lo} {hi} for {size}");
            assert!(m.normals.iter().all(|n| (n.length() - 1.0).abs() < 1e-6));
        }
    }

    /// Only a bare name of the `fixtures` folder is read.
    #[test]
    fn the_table_comes_only_from_the_fixtures_folder() {
        let dir = tempfile::tempdir().unwrap();
        let own = dir.path().join("fremd_tisch_nicht_da.step");
        std::fs::write(&own, "x").unwrap();
        assert!(table_step_path(own.to_str().unwrap()).is_none());
    }

    #[test]
    fn table_aabb_matches_step_size() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(100.0, 200.0, 10.0),
                max: dvec3(120.0, 220.0, 30.0),
            },
            0.0,
        );
        // M59: XY stays at the default origin pose; the top follows the
        // Rohteil underside (Z 10) — the Rohteil lies on the table.
        let t = machine_table_aabb(Some(&stock));
        let d = default_machine_table_aabb();
        assert!((t.min.x - d.min.x).abs() < 1e-9 && (t.min.y - d.min.y).abs() < 1e-9);
        assert!((t.max.x - d.max.x).abs() < 1e-9 && (t.max.y - d.max.y).abs() < 1e-9);
        assert!((t.max.z - 10.0).abs() < 1e-9, "table top at Rohteil underside");
        assert!((t.size().x - T_SLOT_TABLE_X).abs() < 1e-9);
        assert!((t.size().y - T_SLOT_TABLE_Y).abs() < 1e-9);
        assert!((t.size().z - T_SLOT_TABLE_Z).abs() < 1e-9);
    }

    #[test]
    fn fixtures_flank_stock() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 30.0, 20.0),
            },
            0.0,
        );
        let [left, right] = fixture_aabbs(&stock);
        assert!(left.0.max.x <= stock.aabb.min.x + 1e-9);
        assert!(right.0.min.x >= stock.aabb.max.x - 1e-9);
    }
}

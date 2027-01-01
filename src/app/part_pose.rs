//! Laying the part on the table: a chosen plane face down, or a quarter
//! turn about Z. The model itself is re-imported in the new pose (file →
//! model coordinates), so recognition, checks and export see the part as if
//! it were modelled that way; the CAM plan of the old pose is dropped.

use crate::app::state::AppState;
use crate::scene::object_id::FaceId;
use glam::{DMat4, DQuat, DVec3};

/// A new pose of the model and what it does (for the status line).
#[derive(Clone, Debug, PartialEq)]
pub struct PoseChange {
    /// File → model coordinates, composed with the current pose.
    pub pose: DMat4,
    pub note: String,
}

/// Plane tolerance of a support face and of the part above it [mm].
const PLANE_TOL: f64 = 0.01;

/// World points of the whole model (tessellation vertices).
struct ModelPoints {
    points: Vec<DVec3>,
}

pub(crate) fn world_of_body(state: &AppState, body: crate::scene::object_id::BodyId) -> DMat4 {
    state
        .scene
        .objects
        .iter()
        .find(|o| o.cad_body_id == Some(body))
        .and_then(|o| state.scene.world_matrix(o.id))
        .unwrap_or(DMat4::IDENTITY)
}

/// The triangles of a face, moved by `w`: those of the body's calculation
/// mesh. The faces of a relief's box and its marking are scene meshes. `None`:
/// the face has none, or the kernel cannot mesh the body.
fn face_triangles(state: &AppState, body: &crate::cad::geometry::CadBody, f: &crate::cad::geometry::CadFace, w: DMat4) -> Option<Vec<[DVec3; 3]>> {
    let tris: Vec<[DVec3; 3]> = if body.relief.is_some() || !body.occt_shape.is_present() {
        let m = f.mesh_id.and_then(|id| state.scene.render_meshes.get(&id))?;
        m.indices.chunks_exact(3).map(|t| [0, 1, 2].map(|k| w.transform_point3(m.vertices[t[k] as usize]))).collect()
    } else {
        let mesh = body.occt_shape.calc_mesh().ok().filter(|m| m.faces.len() == body.faces.len())?;
        let k = body.faces.iter().position(|x| x.id == f.id)?;
        mesh.face_triangles(k).map(|t| t.map(|p| w.transform_point3(p))).collect()
    };
    (!tris.is_empty()).then_some(tris)
}

/// Every body gives its triangles: none is left out of an extent or an
/// envelope because the kernel cannot mesh it.
fn all_meshed(doc: &crate::cad::geometry::CadDocument) -> bool {
    doc.bodies.iter().all(|b| b.relief.is_some() || !b.occt_shape.is_present() || b.occt_shape.calc_mesh().is_ok())
}

fn model_points(state: &AppState) -> Option<ModelPoints> {
    let doc = state.document.as_ref().filter(|d| all_meshed(d))?;
    let mut points = Vec::new();
    for b in &doc.bodies {
        let w = world_of_body(state, b.id);
        for f in &b.faces {
            points.extend(face_triangles(state, b, f, w).into_iter().flatten().flatten());
        }
    }
    (!points.is_empty()).then_some(ModelPoints { points })
}

/// World pose of the model (file → world) by its first body.
pub(crate) fn model_world_pose(state: &AppState) -> Option<DMat4> {
    let body = state.document.as_ref()?.bodies.first()?.id;
    Some(current_pose(state, body))
}

/// Current world pose of the model: the import pose and the scene move.
fn current_pose(state: &AppState, body: crate::scene::object_id::BodyId) -> DMat4 {
    world_of_body(state, body) * state.model_pose
}

/// The part's XY centre onto `centre` (table middle, plasma: machine zero),
/// plus `dz`.
fn onto_table(centre: DVec3, points: &[DVec3], r: DQuat, dz: f64) -> DMat4 {
    let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
    for p in points {
        let q = r * *p;
        lo = lo.min(q);
        hi = hi.max(q);
    }
    let t = centre;
    let c = (lo + hi) * 0.5;
    DMat4::from_translation(DVec3::new(t.x - c.x, t.y - c.y, dz))
}

/// Readable rotation: „180° um X“, „90° um (0.71, 0.00, 0.71)“.
fn rotation_text(r: DQuat) -> String {
    let (axis, angle) = r.to_axis_angle();
    let deg = angle.to_degrees();
    if deg.abs() < 1e-6 {
        return t!("part_pose.no_rotation").into();
    }
    let name = [(DVec3::X, "X"), (DVec3::Y, "Y"), (DVec3::Z, "Z")]
        .iter()
        .find_map(|(a, n)| {
            if axis.dot(*a) > 1.0 - 1e-9 {
                Some(n.to_string())
            } else if axis.dot(*a) < -1.0 + 1e-9 {
                Some(format!("−{n}"))
            } else {
                None
            }
        })
        .unwrap_or_else(|| format!("({:.2}, {:.2}, {:.2})", axis.x, axis.y, axis.z));
    t!("part_pose.rotation", deg = format!("{deg:.1}"), axis = name)
}

/// Outward normal of a face in the world: area-weighted over its
/// triangles (their winding is the face's outward orientation).
fn face_normal_world(state: &AppState, body: &crate::cad::geometry::CadBody, f: &crate::cad::geometry::CadFace, w: DMat4) -> Option<(Vec<DVec3>, DVec3)> {
    let tris = face_triangles(state, body, f, w)?;
    let n = tris.iter().map(|[a, b, c]| (*b - *a).cross(*c - *a)).sum::<DVec3>().normalize_or_zero();
    (n != DVec3::ZERO).then(|| (tris.into_iter().flatten().collect(), n))
}

/// The clamping axis a clicked face gives for „4. Achse“ (accepted
/// 2026-12-13), in the world: a cylinder face its axis; a plane face its
/// outward normal — that face is the end that goes into the jaws.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClampAxis {
    /// A point on the axis (cylinder: its centre; plane: the face centre).
    pub point: DVec3,
    /// Unit direction; for a plane face its outward normal.
    pub dir: DVec3,
    /// A plane face: it is the clamped end (the other end with `dir`).
    pub clamped_face: bool,
}

/// The clamping axis of the first selected face, if it gives one.
pub fn selected_clamp_axis(state: &AppState) -> Option<ClampAxis> {
    let id = *state.cam_engine.selected_face_ids.first()?;
    let doc = state.document.as_ref()?;
    let (body, f) = doc.bodies.iter().find_map(|b| b.faces.iter().find(|f| f.id == id).map(|f| (b, f)))?;
    let w = world_of_body(state, body.id);
    if let Some(a) = f.cylinder_axis.filter(|a| a.length_squared() > 0.5) {
        let dir = w.transform_vector3(a).normalize_or_zero();
        return (dir != DVec3::ZERO).then_some(ClampAxis { point: w.transform_point3(f.center), dir, clamped_face: false });
    }
    if f.surface_kind != crate::cad::geometry::CadSurfaceKind::Plane {
        return None;
    }
    let (v, n) = face_normal_world(state, body, f, w)?;
    let point = v.iter().copied().sum::<DVec3>() / v.len() as f64;
    Some(ClampAxis { point, dir: n, clamped_face: true })
}

/// The clamping axis the viewport draws now: the one „4. Achse“ would clamp
/// by the clicked face — only with the chuck in view (taken off the table or
/// hidden, nothing clamps there), in „Vorbereiten“, not while aligning the
/// chuck or once the part is mounted.
pub fn clamp_axis_in_view(state: &AppState) -> Option<(DVec3, DVec3, bool)> {
    let chuck_in_view = state.cam.chuck_object_id().and_then(|id| state.scene.get(id)).is_some_and(|o| o.visible);
    (chuck_in_view
        && !state.chuck_align
        && state.cam.rotary_mount.is_none()
        && state.ribbon_tab == crate::app::state::RibbonTab::Vorbereiten
        && crate::app::commands::chuck_entered_ok(state))
    .then(|| clamp_axis_segment(state))
    .flatten()
}

/// The clamping axis to show in the viewport: a segment through the part
/// along the axis (a little beyond it) and whether its first end is the
/// clamped one. A plane face: the line through the middle of the part's
/// cross-section (where the chuck centres it).
pub fn clamp_axis_segment(state: &AppState) -> Option<(DVec3, DVec3, bool)> {
    let c = selected_clamp_axis(state)?;
    let bb = crate::cam::CamSession::union_cad_aabb(&state.scene, &state.model_object_ids())?;
    let corners: Vec<DVec3> =
        (0..8).map(|i| DVec3::new([bb.min.x, bb.max.x][i & 1], [bb.min.y, bb.max.y][(i >> 1) & 1], [bb.min.z, bb.max.z][(i >> 2) & 1])).collect();
    let along = |p: &DVec3| (*p - c.point).dot(c.dir);
    let (lo, hi) = corners.iter().map(along).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(x), b.max(x)));
    let point = if c.clamped_face {
        // Middle of the box across the axis.
        let mid = (bb.min + bb.max) * 0.5;
        mid - c.dir * (mid - c.point).dot(c.dir)
    } else {
        c.point
    };
    let margin = 0.15 * (hi - lo).max(10.0);
    // A plane face: the clamped end is the face itself (lowest along −dir,
    // i.e. at the face), drawn first.
    if c.clamped_face {
        Some((point + c.dir * margin, point + c.dir * (lo - margin), true))
    } else {
        Some((point + c.dir * (lo - margin), point + c.dir * (hi + margin), false))
    }
}

/// Lay the plane face `face` on the table: its outward normal onto −Z (the
/// shortest turn), the face at Z 0, the part's XY centre on the table
/// middle. Refused for a face that is not plane or not a support (part
/// below its plane).
pub fn lay_face_pose(state: &AppState, face: FaceId) -> Result<PoseChange, String> {
    let doc = state.document.as_ref().ok_or(t!("part_pose.no_model"))?;
    let (body, f) = doc
        .bodies
        .iter()
        .find_map(|b| b.faces.iter().find(|f| f.id == face).map(|f| (b, f)))
        .ok_or(t!("part_pose.face_no_body"))?;
    let w = world_of_body(state, body.id);
    if face_triangles(state, body, f, w).is_none() {
        return Err(t!("part_pose.face_no_mesh").into());
    }
    let (v, n) = face_normal_world(state, body, f, w).ok_or(t!("part_pose.face_no_normal"))?;
    // Plane: every vertex on the plane through the first one.
    let off = v.iter().map(|p| (*p - v[0]).dot(n).abs()).fold(0.0, f64::max);
    if off > PLANE_TOL {
        return Err(t!("part_pose.not_planar", off = format!("{off:.2}")));
    }
    let r = DQuat::from_rotation_arc(n, -DVec3::Z);
    let model = model_points(state).ok_or(t!("part_pose.model_no_mesh"))?;
    let z_face = (r * v[0]).z;
    let z_min = model.points.iter().map(|p| (r * *p).z).fold(f64::INFINITY, f64::min);
    if z_min < z_face - PLANE_TOL {
        return Err(t!("part_pose.not_support", below = format!("{:.2}", z_face - z_min)));
    }
    let place = onto_table(state.cam.placement_centre(), &model.points, r, state.cam.table_top().z - z_face);
    let pose = place * DMat4::from_quat(r) * current_pose(state, body.id);
    let note = if state.cam.is_plasma() {
        t!("part_pose.face_down", rotation = rotation_text(r))
    } else {
        t!("part_pose.face_on_table", rotation = rotation_text(r))
    };
    Ok(PoseChange { pose, note })
}

/// Turn the part by `quarter_turns` × 90° about Z (counter-clockwise seen
/// from above) on the table middle; Z stays.
pub fn rotate_z_pose(state: &AppState, quarter_turns: i32) -> Result<PoseChange, String> {
    let doc = state.document.as_ref().ok_or(t!("part_pose.no_model"))?;
    let body = doc.bodies.first().ok_or(t!("part_pose.model_no_body"))?;
    let model = model_points(state).ok_or(t!("part_pose.model_no_mesh"))?;
    let r = DQuat::from_rotation_z(f64::from(quarter_turns) * std::f64::consts::FRAC_PI_2);
    let place = onto_table(state.cam.placement_centre(), &model.points, r, 0.0);
    let pose = place * DMat4::from_quat(r) * current_pose(state, body.id);
    Ok(PoseChange { pose, note: t!("part_pose.rotated", rotation = rotation_text(r)) })
}

/// What happens after the re-import of a part clamped on the rotary axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MountRequest {
    pub mount: crate::cam::machine_kinematics::RotaryMount,
    /// G54: on the axis at the free end face of the part (world).
    pub g54_origin: DVec3,
}

/// Clamp the part in the three-jaw chuck of the rotary axis (accepted
/// 2026-12-06): its axis — the axis of the chosen cylinder face, else of
/// the largest cylinder face, else the longest extent of its box — onto
/// the rotary axis at the entered height, `clamp_len` of it inside the
/// jaws (the other end with `flip`), G54 on the axis at the free end face.
pub fn mount_on_rotary_pose(
    state: &AppState,
    clamp_len: f64,
    flip: bool,
) -> Result<(PoseChange, MountRequest), String> {
    use crate::cam::machine_kinematics::{RotaryChuck, RotaryConfig, RotaryMount};
    let RotaryConfig::Configured(axis) = state.cam_engine.machine_kinematics.rotary else {
        return Err(t!("part_pose.no_rotary").into());
    };
    let chuck = axis
        .chuck
        .filter(|c| c.is_valid())
        .ok_or(t!("part_pose.chuck_missing"))?;
    if !chuck.on_table {
        return Err(t!("part_pose.chuck_not_on_table").into());
    }
    let u = axis.axis_machine.normalize();
    if u.z.abs() > 0.5 {
        return Err(t!("part_pose.horizontal_axis_only").into());
    }
    if !(clamp_len > 0.0 && clamp_len <= chuck.jaw_len + 1e-9) {
        return Err(t!(
            "part_pose.clamp_len_range",
            clamp_len = format!("{clamp_len:.1}"),
            jaw_len = format!("{:.1}", chuck.jaw_len)
        ));
    }
    let doc = state.document.as_ref().ok_or(t!("part_pose.no_model"))?;
    let body = doc.bodies.first().ok_or(t!("part_pose.model_no_body"))?;
    let model = model_points(state).ok_or(t!("part_pose.model_no_mesh"))?;
    // The part's axis: chosen cylinder, largest cylinder, longest extent.
    let cyl = |f: &crate::cad::geometry::CadFace| f.cylinder_axis.filter(|a| a.length_squared() > 0.5);
    // A clicked face: a cylinder its axis; a plane face its normal, that
    // face into the jaws (the „other end“ switch does not apply then).
    let picked = selected_clamp_axis(state);
    let flip = if picked.is_some_and(|c| c.clamped_face) { false } else { flip };
    let chosen = picked.map(|c| if c.clamped_face { -c.dir } else { c.dir });
    let largest = doc
        .bodies
        .iter()
        .flat_map(|b| b.faces.iter())
        .filter(|f| cyl(f).is_some())
        .max_by(|a, b| a.area.partial_cmp(&b.area).unwrap_or(std::cmp::Ordering::Equal))
        .and_then(cyl);
    let a = match chosen.or(largest) {
        Some(a) => a.normalize(),
        None => {
            let (lo, hi) = model.points.iter().fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
            let s = hi - lo;
            if s.x >= s.y && s.x >= s.z { DVec3::X } else if s.y >= s.z { DVec3::Y } else { DVec3::Z }
        }
    };
    let r = DQuat::from_rotation_arc(a, if flip { -u } else { u });
    let v = RotaryChuck::cross_dir(u);
    let range = |d: DVec3| {
        model.points.iter().map(|p| (r * *p).dot(d)).fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(x), hi.max(x)))
    };
    let (s0, s1) = range(u);
    let (v0, v1) = range(v);
    let (z0, z1) = range(DVec3::Z);
    if clamp_len >= s1 - s0 {
        return Err(t!("part_pose.clamp_len_too_long", clamp_len = format!("{clamp_len:.1}"), part_len = format!("{:.1}", s1 - s0)));
    }
    // Centre across the axis: the line of the shaft's outer cylinder itself
    // (or of one in the middle of the part). The box of the display mesh is
    // some µm off it, depending on how the facets lie — too much for the
    // strategies that turn the part (reported 2026-12-10: nothing planned).
    let (mid_v, mid_z) = (0.5 * (v0 + v1), 0.5 * (z0 + z1));
    let across = (v1 - v0).max(z1 - z0);
    let (cv, cz) = doc
        .bodies
        .iter()
        .flat_map(|b| b.faces.iter().map(move |f| (b.id, f)))
        .filter(|(_, f)| cyl(f).is_some_and(|d| d.normalize().cross(a).length() < 1e-6))
        .filter_map(|(b, f)| {
            let c = r * world_of_body(state, b).transform_point3(f.center);
            Some((f.cylinder_radius?, c.dot(v), c.z))
        })
        .filter(|(rad, cv, cz)| 2.0 * rad >= 0.98 * across || (cv - mid_v).hypot(cz - mid_z) < 0.1)
        .max_by(|x, y| x.0.total_cmp(&y.0))
        .map_or((mid_v, mid_z), |c| (c.1, c.2));
    let part_d = 2.0 * [v1 - cv, cv - v0, z1 - cz, cz - z0].into_iter().fold(0.0, f64::max);
    let top = state.cam.table_top();
    let face = chuck.face_centre(top, u);
    let target = face.dot(u) + chuck.jaw_len - clamp_len;
    let shift = u * (target - s0) + v * (face.dot(v) - cv) + DVec3::Z * (face.z - cz);
    let pose = DMat4::from_translation(shift) * DMat4::from_quat(r) * current_pose(state, body.id);
    let g54_origin = face + u * (target + (s1 - s0) - face.dot(u));
    Ok((
        PoseChange {
            pose,
            note: t!("part_pose.mounted", rotation = rotation_text(r), clamp_len = format!("{clamp_len:.1}")),
        },
        MountRequest { mount: RotaryMount { chuck, axis: u, clamp_len, part_d, base: top }, g54_origin },
    ))
}

/// The part is a lying shaft (one of its cylinders, its axis level, holds
/// all of it) and stock stands over that cylinder.
pub fn stock_over_shaft(state: &AppState) -> bool {
    /// Less over it is no stock to take off [mm] (as `CamEngine::plan_mantles`).
    const MIN_OVER: f64 = 0.05;
    let (Some(stock), Some(doc)) = (state.cam.stock.as_ref(), state.document.as_ref()) else {
        return false;
    };
    if !all_meshed(doc) {
        return false;
    }
    let mut points = Vec::new();
    let mut cylinders = Vec::new();
    for b in &doc.bodies {
        let w = world_of_body(state, b.id);
        for f in &b.faces {
            points.extend(face_triangles(state, b, f, w).into_iter().flatten().flatten());
            if let (Some(r), Some(d)) = (f.cylinder_radius, f.cylinder_axis) {
                let d = w.transform_vector3(d).normalize_or_zero();
                if d.length() > 0.5 && d.z.abs() < 1e-6 {
                    cylinders.push((r, w.transform_point3(f.center), d));
                }
            }
        }
    }
    cylinders.sort_by(|a, b| b.0.total_cmp(&a.0));
    cylinders.iter().any(|&(r, c, d)| {
        let inside = |p: &DVec3| (*p - c).reject_from_normalized(d).length() <= r + 1e-3;
        if !points.iter().all(inside) {
            return false;
        }
        // Across the axis in the middle of the part.
        let (lo, hi) = points.iter().map(|p| (*p - c).dot(d)).fold((f64::INFINITY, f64::NEG_INFINITY), |a, u| (a.0.min(u), a.1.max(u)));
        let mid = c + d * (0.5 * (lo + hi));
        let side = d.cross(DVec3::Z);
        [DVec3::Z, -DVec3::Z, side, -side]
            .into_iter()
            .any(|o| stock.ray_solid_interval(mid, o).is_some_and(|(_, out)| out > r + MIN_OVER))
    })
}

/// Mantel abtragen: the outer cylinders of the part about the rotary axis
/// (not the floors of wrapped features), planned where stock stands over
/// them; the stretch in the jaws is left out.
pub fn plan_mantles(state: &mut AppState, tools: &[crate::cam::tool::CuttingToolSpec]) -> Result<String, String> {
    use crate::cam::machine_kinematics::RotaryConfig;
    use crate::cam::mantle::{AxisCylinder, spans};
    /// Air between the jaws and the tool [mm], on top of one cell of the rest
    /// volume (the export check widens tool and jaws by half a cell each).
    const JAW_GAP: f64 = 2.0;
    let stock = state.cam.stock.clone().ok_or(t!("commands.why.no_stock"))?;
    let eng = &state.cam_engine;
    let kin = &eng.machine_kinematics;
    let RotaryConfig::Configured(a) = kin.rotary else {
        return Err(t!("wrap.no_rotary").into());
    };
    let c = a.center_wcs.ok_or(t!("wrap.no_centre"))?;
    if kin.part_off_axis {
        return Err(t!("wrap.part_off_axis").into());
    }
    let base = *eng.wcs.frame(crate::cam::wcs::WcsSlot::G54);
    let axis = crate::cam::wrap::WrapAxis::new(base.wcs_to_world(c), base.orientation * a.axis_machine, base.orientation * DVec3::Z)
        .ok_or(t!("wrap.axis_not_square"))?;
    let seen = |p: DVec3| {
        let d = p - axis.point;
        let u = d.dot(axis.dir);
        (u, (d - axis.dir * u).length())
    };
    let floors: std::collections::HashSet<_> =
        eng.features.iter().filter(|f| f.kind == crate::cam::FeatureKind::Wrapped).flat_map(|f| f.face_ids.iter().copied()).collect();
    let doc = state.document.as_ref().ok_or(t!("part_pose.no_model"))?;
    if !all_meshed(doc) {
        return Err(t!("part_pose.model_no_mesh").into());
    }
    let mut tris = Vec::new();
    let mut cyl = Vec::new();
    let mut faces = Vec::new();
    for b in &doc.bodies {
        let w = world_of_body(state, b.id);
        for f in &b.faces {
            let Some(of_face) = face_triangles(state, b, f, w) else {
                continue;
            };
            let of_face: Vec<[(f64, f64); 3]> = of_face.into_iter().map(|t| t.map(seen)).collect();
            let pts: Vec<(f64, f64)> = of_face.iter().flatten().copied().collect();
            tris.extend(of_face);
            let (Some(r), Some(d)) = (f.cylinder_radius, f.cylinder_axis) else {
                continue;
            };
            // About the axis: every corner of the face at the same distance.
            let round = w.transform_vector3(d).normalize_or_zero().cross(axis.dir).length() < 1e-6
                && !pts.is_empty()
                && pts.iter().all(|p| (p.1 - r).abs() < 1e-3);
            if round && !floors.contains(&f.id) {
                let (lo, hi) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
                cyl.push(AxisCylinder { radius: r, at: 0.5 * (lo + hi) });
                faces.push((r, b.id, f.id));
            }
        }
    }
    let (_, _, _, cell, _) = crate::cam::stock::StockBox::plan_occupancy_dims(
        &stock.aabb,
        state.cam.rest3d_max_cell_mm.max(0.25),
        state.cam.rest3d_max_cells_per_axis.max(8),
    );
    let gap = JAW_GAP + cell.max_element();
    // The jaws hold the lower end along the mounting axis.
    let mount = state.cam.rotary_mount;
    let mirror = mount.is_some_and(|m| m.axis.dot(axis.dir) < 0.0);
    let jaws = mount.map(|m| seen(m.jaw_end()).0 * if mirror { -1.0 } else { 1.0 } + gap);
    if mirror {
        tris.iter_mut().flatten().for_each(|p| p.0 = -p.0);
        cyl.iter_mut().for_each(|c| c.at = -c.at);
    }
    let mut found = spans(&cyl, &tris, jaws);
    if mirror {
        for s in &mut found {
            (s.from, s.to, s.free) = (-s.to, -s.from, (s.free.1, s.free.0));
        }
    }
    if found.is_empty() {
        return Err(t!("mantle.no_cylinder").into());
    }
    let found: Vec<_> = found
        .into_iter()
        .filter_map(|s| faces.iter().find(|f| (f.0 - s.radius).abs() < 1e-3).map(|f| (s, f.1, f.2)))
        .collect();
    state.cam_engine.chuck_outline = state.cam.chuck_outline(&state.scene);
    state.cam_engine.plan_mantles(tools, &stock, &found, &axis)
}

/// A turned part on the rotary axis, seen from it.
pub struct TurnedPart {
    pub axis: crate::cam::wrap::WrapAxis,
    pub profile: crate::cam::turning::TurnProfile,
    /// Where the tool may go along the axis (u): from the jaws (with air)
    /// to the free end.
    pub band: (f64, f64),
    /// Free lower / upper end.
    pub free: (bool, bool),
    /// Share of the part's length whose outside is curved and turned (no
    /// cylinder, no plane).
    pub curved: f64,
    pub body: crate::scene::object_id::BodyId,
    pub face: crate::scene::object_id::FaceId,
    /// Faces lying on the envelope all over.
    pub on_envelope: Vec<crate::scene::object_id::FaceId>,
    /// Plane faces square to the axis (shoulders, end faces).
    pub square: Vec<crate::scene::object_id::FaceId>,
}

/// The outside of the part about the rotary axis, from a fine mesh of its
/// B-Rep (the display mesh lies off curved faces by its sag).
pub fn turned_part(state: &AppState) -> Result<TurnedPart, String> {
    use crate::cam::machine_kinematics::RotaryConfig;
    use crate::cad::geometry::CadSurfaceKind as S;
    let eng = &state.cam_engine;
    let kin = &eng.machine_kinematics;
    let RotaryConfig::Configured(a) = kin.rotary else {
        return Err(t!("wrap.no_rotary").into());
    };
    let c = a.center_wcs.ok_or(t!("wrap.no_centre"))?;
    if kin.part_off_axis {
        return Err(t!("wrap.part_off_axis").into());
    }
    let mount = state.cam.rotary_mount.ok_or(t!("turning.not_clamped"))?;
    let base = *eng.wcs.frame(crate::cam::wcs::WcsSlot::G54);
    let axis = crate::cam::wrap::WrapAxis::new(base.wcs_to_world(c), base.orientation * a.axis_machine, base.orientation * DVec3::Z)
        .ok_or(t!("wrap.axis_not_square"))?;
    let seen = |p: DVec3| {
        let d = p - axis.point;
        let u = d.dot(axis.dir);
        (u, (d - axis.dir * u).length())
    };
    let doc = state.document.as_ref().ok_or(t!("part_pose.no_model"))?;
    if !all_meshed(doc) {
        return Err(t!("turning.no_mesh").into());
    }
    let breps = crate::cam::session::body_breps(Some(doc), &state.scene);
    let mut tris = Vec::new();
    // Per face: its points seen from the axis.
    let mut faces: Vec<(crate::scene::object_id::BodyId, crate::scene::object_id::FaceId, S, Vec<(f64, f64)>)> = Vec::new();
    for b in &doc.bodies {
        let Some(path) = breps.map.get(&b.id) else { continue };
        let mesh = crate::cad::calc_mesh::of_file(path).map_err(|_| t!("turning.no_mesh"))?;
        for k in 0..mesh.faces.len() {
            // Corners, and the middles of the triangles and their edges (a
            // plane's mesh has its corners only).
            let mut pts: Vec<(f64, f64)> = mesh.face_vertices(k).iter().map(|p| seen(*p)).collect();
            for [a, b, c] in mesh.face_triangles(k) {
                tris.push([a, b, c].map(seen));
                pts.extend([(a + b + c) / 3.0, 0.5 * (a + b), 0.5 * (b + c), 0.5 * (c + a)].map(seen));
            }
            if let Some(cf) = b.faces.get(k) {
                faces.push((b.id, cf.id, cf.surface_kind, pts));
            }
        }
    }
    let mut profile = crate::cam::turning::TurnProfile::from_triangles(&tris).ok_or(t!("turning.no_mesh"))?;
    let (lo, hi) = profile.range();
    // Stretches where a face lies on the envelope all over: really round.
    const BIN: f64 = 0.1;
    let n = ((hi - lo) / BIN).ceil() as usize + 1;
    let (mut round, mut curved) = (vec![false; n], vec![false; n]);
    let mut on_envelope = Vec::new();
    let mut square = Vec::new();
    for (_, id, _, pts) in &faces {
        // A few points at the edges may lie off it (where a step meets the face).
        let (a, b) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |x, p| (x.0.min(p.0), x.1.max(p.0)));
        let w = if b - a < 0.05 { 0.5 } else { 0.06 };
        let off = pts.iter().filter(|p| !profile.on_within(p.0, p.1, 0.03, w)).count();
        if !pts.is_empty() && b - a < 0.05 {
            square.push(*id);
        }
        if pts.is_empty() || off * 100 > pts.len() {
            continue;
        }
        on_envelope.push(*id);
        let (a, b) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |x, p| (x.0.min(p.0), x.1.max(p.0)));
        let (r0, r1) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |x, p| (x.0.min(p.1), x.1.max(p.1)));
        let varies = b - a > 0.05 && r1 - r0 > 0.05;
        let bins = (((a - lo) / BIN).round() as usize).min(n - 1)..=(((b - lo) / BIN).round() as usize).min(n - 1);
        for i in bins {
            round[i] = true;
            // Its radius changes along the axis: no cylinder, no plane square
            // to it (the file's surface type is not to be trusted here).
            curved[i] |= varies;
        }
    }
    profile.round = Vec::new();
    for (i, r) in round.iter().enumerate() {
        let u = lo + i as f64 * BIN;
        match profile.round.last_mut() {
            Some(s) if *r && u - s.1 <= BIN + 1e-9 => s.1 = (u + 0.5 * BIN).min(hi),
            _ if *r => profile.round.push(((u - 0.5 * BIN).max(lo), (u + 0.5 * BIN).min(hi))),
            _ => {}
        }
    }
    let (band, free) = jaw_band(state, &mount, &axis, lo, hi)?;
    let (body, face) = faces.iter().max_by(|x, y| x.3.len().cmp(&y.3.len())).map(|f| (f.0, f.1)).ok_or(t!("turning.no_mesh"))?;
    let curved = curved.iter().filter(|c| **c).count() as f64 / n as f64;
    Ok(TurnedPart { axis, profile, band, free, curved, body, face, on_envelope, square })
}

/// The stretch along `axis` (u from `axis.point`) a radial tool may take on
/// a part from `lo` to `hi`: the jaws hold one end, the tool stays off them
/// by the air and one cell of the rest volume (as Mantel abtragen); the
/// free end may be overrun. With which ends are free (lower, upper).
fn jaw_band(state: &AppState, mount: &crate::cam::machine_kinematics::RotaryMount, axis: &crate::cam::wrap::WrapAxis, lo: f64, hi: f64) -> Result<((f64, f64), (bool, bool)), String> {
    const JAW_GAP: f64 = 2.0;
    /// Beyond the part's end on the jaw side the tool goes at most this far.
    const BEYOND: f64 = 10.0;
    let cell = state.cam.stock.as_ref().map_or(1.0, |s| {
        crate::cam::stock::StockBox::plan_occupancy_dims(&s.aabb, state.cam.rest3d_max_cell_mm.max(0.25), state.cam.rest3d_max_cells_per_axis.max(8)).3.max_element()
    });
    let jaw = (mount.jaw_end() - axis.point).dot(axis.dir);
    let up = mount.axis.dot(axis.dir) > 0.0;
    let (band, free) = if up {
        (((jaw + JAW_GAP + cell).max(lo - BEYOND), hi), (false, true))
    } else {
        ((lo, (jaw - JAW_GAP - cell).min(hi + BEYOND)), (true, false))
    };
    if band.1 - band.0 < 1.0 {
        return Err(t!("turning.in_jaws").into());
    }
    Ok((band, free))
}

/// The rotary axis in the part frame (as mounted at θ = 0).
fn rotary_axis(state: &AppState) -> Result<crate::cam::wrap::WrapAxis, String> {
    use crate::cam::machine_kinematics::RotaryConfig;
    let eng = &state.cam_engine;
    let kin = &eng.machine_kinematics;
    let RotaryConfig::Configured(a) = kin.rotary else {
        return Err(t!("wrap.no_rotary").into());
    };
    let c = a.center_wcs.ok_or(t!("wrap.no_centre"))?;
    if kin.part_off_axis {
        return Err(t!("wrap.part_off_axis").into());
    }
    let base = *eng.wcs.frame(crate::cam::wcs::WcsSlot::G54);
    crate::cam::wrap::WrapAxis::new(base.wcs_to_world(c), base.orientation * a.axis_machine, base.orientation * DVec3::Z).ok_or(t!("wrap.axis_not_square").into())
}

/// A part on the rotary axis for Rundum 3D: its triangles (the STL relief,
/// else the B-Rep's tessellation) where it stands.
pub struct RoundMeshPart {
    pub axis: crate::cam::wrap::WrapAxis,
    pub band: (f64, f64),
    pub free: (bool, bool),
    /// Smallest and largest distance of the part from the axis within the band.
    pub radii: (f64, f64),
    pub body: crate::scene::object_id::BodyId,
    pub face: crate::scene::object_id::FaceId,
}

/// The face of a relief body whose marking is its mesh (see
/// [`crate::cad::relief::attach`]).
fn relief_marked_face(state: &AppState, body: &crate::cad::geometry::CadBody) -> Option<FaceId> {
    let mesh = body.relief.as_ref()?;
    state
        .scene
        .render_meshes
        .values()
        .find(|m| m.cad_body_id == body.id && m.vertices.len() == mesh.verts.len() && m.indices.len() == mesh.tris.len() * 3)
        .and_then(|m| m.cad_face_id)
}

/// Lettering cut into a relief bar clamped on the rotary axis
/// (2026-12-20): read from its mesh ([`crate::cam::relief_grooves`]) and
/// made wrapped features — radial walls and V-flanks apart — in place of
/// those read before. Returns their names; `None` without a relief clamped
/// on the axis or without lettering.
pub fn relief_lettering(state: &mut AppState) -> Option<String> {
    let (axis, body_id, face, map, step) = relief_map(state)?;
    let read = crate::cam::relief_grooves::read(&map, step)?;
    let mut features = Vec::new();
    for g in read.grooves {
        features.push(lettering_feature(&axis, read.mantle, &g, body_id, face));
    }
    let names: Vec<String> = features.iter().map(|f| f.name.clone()).collect();
    state.cam_engine.replace_relief_lettering(body_id, features);
    (!names.is_empty()).then(|| names.join(" · "))
}

/// All the relief bar on the rotary axis needs is its lettering
/// (2026-12-27): no stock stands over its mantle, and off the mantle it has
/// nothing beside the lettering its wrapped features stand for. Then
/// Rundum 3D would only run over a finished mantle. In doubt `false`.
pub fn only_lettering_to_cut(state: &AppState) -> bool {
    /// More than this over or under the mantle is something to cut [mm].
    const MORE_MM: f64 = 0.1;
    let (Some(stock), Some(body)) = (state.cam.stock.as_ref(), state.document.as_ref().and_then(|d| d.bodies.first())) else {
        return false;
    };
    let eng = &state.cam_engine;
    let features: Vec<_> = eng.features.iter().filter(|f| f.kind == crate::cam::FeatureKind::Wrapped && f.body_id == body.id).collect();
    let no_stock_over = |f: &crate::cam::feature::CamFeature| {
        eng.wrap_job(f, Some(stock)).is_ok_and(|j| j.stock_radius > 0.0 && j.stock_radius <= j.geom.outer_radius + MORE_MM)
    };
    if features.is_empty() || !features.iter().all(|f| f.enabled && no_stock_over(f)) {
        return false;
    }
    let (Ok(part), Some((_, _, _, map, step))) = (round_mesh_part(state), relief_map(state)) else {
        return false;
    };
    let Some(read) = crate::cam::relief_grooves::read(&map, step) else { return false };
    let same = |g: &crate::cam::relief_grooves::Grooves| {
        features.iter().filter_map(|f| f.wrap.as_ref()).any(|w| {
            w.flanks == g.flanks
                && w.rings.len() == g.rings.len()
                && (w.floor_radius - g.floor).abs() < 1e-2
                && (w.outer_radius - read.mantle).abs() < 1e-2
        })
    };
    part.radii.1 <= read.mantle + MORE_MM
        && read.grooves.iter().all(|g| g.plain() && same(g))
        && !read.others.iter().any(|o| o.1 > part.band.0 && o.0 < part.band.1)
}

/// The radial map of the relief clamped on the rotary axis: the axis, its
/// body and marked face, the map and the mesh's spacing [mm].
fn relief_map(state: &AppState) -> Option<(crate::cam::wrap::WrapAxis, crate::scene::object_id::BodyId, FaceId, crate::cam::rotary_mesh::RadialMap, f64)> {
    state.cam.rotary_mount?;
    let axis = rotary_axis(state).ok()?;
    let doc = state.document.as_ref()?;
    let body = doc.bodies.first()?;
    let mesh = body.relief.as_ref()?;
    let face = relief_marked_face(state, body)?;
    let tris = mesh.world_triangles(world_of_body(state, body.id));
    let (mut lo, mut hi, mut top) = (f64::INFINITY, f64::NEG_INFINITY, 0.0f64);
    for p in tris.iter().flatten() {
        let (u, _, r) = axis.cylindrical(*p);
        (lo, hi, top) = (lo.min(u), hi.max(u), top.max(r));
    }
    // Cells as for Rundum 3D (0.1 mm, coarser past 4 million cells): the
    // outlines are interpolated between the cells.
    let cell = ((hi - lo).max(1.0) * std::f64::consts::TAU * top.max(1.0) / 4.0e6).sqrt().max(0.1);
    let map = crate::cam::rotary_mesh::RadialMap::from_triangles(&tris, &axis, cell)?;
    // The mesh's spacing: the median of the triangles' longest edges.
    let mut edges: Vec<f64> = tris.iter().map(|t| (t[0] - t[1]).length().max((t[1] - t[2]).length()).max((t[2] - t[0]).length())).collect();
    let mid = edges.len() / 2;
    let step = if edges.is_empty() { 0.0 } else { *edges.select_nth_unstable_by(mid, f64::total_cmp).1 };
    Some((axis, body.id, face, map, step))
}

/// A wrapped feature of the grooves `g` in a mantle of radius `outer`.
fn lettering_feature(
    axis: &crate::cam::wrap::WrapAxis,
    outer: f64,
    g: &crate::cam::relief_grooves::Grooves,
    body: crate::scene::object_id::BodyId,
    face: FaceId,
) -> crate::cam::feature::CamFeature {
    use crate::cam::feature::{CamFeature, FeatureDimensions, FeatureKind, WrapGeom};
    let pts = || g.rings.iter().flatten();
    let (u0, u1) = pts().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
    let (p0, p1) = pts().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.1), a.1.max(p.1)));
    let arc = (p1 - p0).min(std::f64::consts::TAU);
    let mid = 0.5 * (p0 + p1);
    let depth = outer - g.floor;
    let length = u1 - u0;
    let rings3: Vec<Vec<DVec3>> = g.rings.iter().map(|r| r.iter().map(|&(u, phi)| axis.point_at(u, phi, outer)).collect()).collect();
    let bounds = {
        let (lo, hi) = rings3.iter().flatten().fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |a, p| (a.0.min(*p), a.1.max(*p)));
        Some(crate::geometry::bounding_box::Aabb { min: lo, max: hi })
    };
    let mut f = CamFeature::pocket(
        crate::scene::object_id::FeatureId(0),
        "",
        body,
        face,
        axis.point_at(0.5 * (u0 + u1), mid, outer),
        axis.radial(mid),
        length,
        arc * outer,
        depth,
        bounds,
        0.8,
    );
    f.kind = FeatureKind::Wrapped;
    f.dimensions = FeatureDimensions { primary: length, secondary: arc * outer, depth };
    let (dd, d) = (format!("{depth:.2}"), format!("{:.1}", 2.0 * outer));
    f.name = if let (true, Some(a)) = (g.flanks, g.flank_deg) {
        t!("recognition.relief_lettering_flanks_deg", n = g.count, depth = dd, d = d, angle = format!("{a:.0}")).to_string()
    } else if g.flanks {
        t!("recognition.relief_lettering_flanks", n = g.count, depth = dd, d = d).to_string()
    } else {
        t!("recognition.relief_lettering", n = g.count, depth = dd, d = d).to_string()
    };
    f.boundary_polyline = rings3.first().cloned().unwrap_or_default();
    f.inner_boundary_polylines = rings3;
    f.wrap = Some(WrapGeom {
        axis_point: axis.point,
        axis_dir: axis.dir,
        e1: axis.e1,
        floor_radius: g.floor,
        outer_radius: outer,
        full_round: g.full_round,
        rings: g.rings.clone(),
        mantle: None,
        profile: None,
        flanks: g.flanks,
        flank_deg: g.flank_deg,
        tube_end: Vec::new(),
    });
    f
}

/// The part's triangles about the rotary axis (see [`RoundMeshPart`]).
pub fn round_mesh_part(state: &AppState) -> Result<RoundMeshPart, String> {
    let mount = state.cam.rotary_mount.ok_or(t!("round_mesh.not_clamped"))?;
    let axis = rotary_axis(state)?;
    let doc = state.document.as_ref().ok_or(t!("part_pose.no_model"))?;
    let body = doc.bodies.first().ok_or(t!("part_pose.no_model"))?;
    // A relief's marking is the mesh on one face of its box (the others are
    // the bare box: a plate beside the part); else the largest face.
    let face = relief_marked_face(state, body)
        .or_else(|| body.faces.iter().max_by(|a, b| a.area.total_cmp(&b.area)).map(|f| f.id))
        .ok_or(t!("round_mesh.no_mesh"))?;
    let tris: Vec<[DVec3; 3]> = match body.relief.as_ref() {
        Some(mesh) => mesh.world_triangles(world_of_body(state, body.id)),
        None => {
            let breps = crate::cam::session::body_breps(Some(doc), &state.scene);
            let path = breps.map.get(&body.id).ok_or(t!("round_mesh.no_mesh"))?;
            crate::cam::threed_finishing::top_map::brep_triangles(path).ok_or(t!("round_mesh.no_mesh"))?.into_iter().flatten().collect()
        }
    };
    let pts: Vec<(f64, f64)> = tris.iter().flatten().map(|p| {
        let (u, _, r) = axis.cylindrical(*p);
        (u, r)
    }).collect();
    let (lo, hi) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
    if !(hi > lo) {
        return Err(t!("round_mesh.no_mesh").into());
    }
    let (band, free) = jaw_band(state, &mount, &axis, lo, hi).map_err(|_| t!("round_mesh.in_jaws").to_string())?;
    let inside = pts.iter().filter(|p| p.0 >= band.0 && p.0 <= band.1);
    let radii = inside.fold((f64::INFINITY, 0.0f64), |a, p| (a.0.min(p.1), a.1.max(p.1)));
    if !radii.0.is_finite() {
        return Err(t!("round_mesh.in_jaws").into());
    }
    Ok(RoundMeshPart { axis, band, free, radii, body: body.id, face })
}

/// Rundum 3D: the part on the rotary axis all round, roughed and finished
/// (the operations planned before for it are replaced).
pub fn plan_round_mesh(state: &mut AppState, tools: &[crate::cam::tool::CuttingToolSpec]) -> Result<String, String> {
    let stock = state.cam.stock.clone().ok_or(t!("commands.why.no_stock"))?;
    let part = round_mesh_part(state)?;
    state.cam_engine.chuck_outline = state.cam.chuck_outline(&state.scene);
    state.cam_engine.plan_round_mesh(tools, &stock, &part.axis, part.band, part.free, part.radii, part.body, part.face)
}

/// The free end of the round tube on the rotary axis, as Rohrende fräsen
/// takes it.
pub struct TubeEndPart {
    /// From the jaws on towards the free end.
    pub axis: crate::cam::wrap::WrapAxis,
    pub edges: Vec<crate::cam::tube_end::TubeEdge>,
    pub body: crate::scene::object_id::BodyId,
    pub face: crate::scene::object_id::FaceId,
}

/// The one round tube clamped on the rotary axis, raw tube beyond its free
/// end; `Err`: why there is none.
pub fn tube_end_part(state: &AppState) -> Result<TubeEndPart, String> {
    /// The end is read this near to the walls' surfaces [mm].
    const SKIN: f64 = 0.0005;
    /// Radii through the wall.
    const N: usize = 5;
    /// Raw tube beyond the shortest place of the end, at least [mm].
    const BEYOND: f64 = 0.1;
    let doc = state.document.as_ref().ok_or(t!("part_pose.no_model"))?;
    // (That the part stands on the axis and the axis is known.)
    rotary_axis(state)?;
    if state.cam.rotary_mount.is_none() {
        return Err(t!("tube_end.not_clamped").into());
    }
    let tube = state.cam.plasma_tube(&state.scene, doc).ok_or(t!("tube_end.no_tube"))?;
    let round = tube.round.ok_or(t!("tube_end.no_tube"))?;
    let [body] = &doc.bodies[..] else { return Err(t!("tube_end.one_body").into()) };
    let breps = crate::cam::session::body_breps(Some(doc), &state.scene);
    let brep = breps.map.get(&body.id).ok_or(t!("tube_end.no_brep"))?;
    let skin = SKIN.min(0.05 * round.wall);
    let (r0, r1) = (round.outer - round.wall, round.outer);
    let radii: Vec<f64> = (0..N).map(|k| r0 + skin + (r1 - r0 - 2.0 * skin) * k as f64 / (N - 1) as f64).collect();
    let mut edges = crate::cam::plasma::free_end_edges(brep, &tube.axis, &radii)?;
    if let Some(e) = edges.first_mut() {
        e.radius = r0;
    }
    if let Some(e) = edges.last_mut() {
        e.radius = r1;
    }
    let shortest = edges.iter().flat_map(|e| &e.points).map(|p| p.0).fold(f64::INFINITY, f64::min);
    if !tube.stock_span.is_some_and(|s| s.1 > shortest + BEYOND) {
        return Err(t!("tube_end.no_scrap").into());
    }
    let w = world_of_body(state, body.id);
    let out = |f: &crate::cad::geometry::CadFace| (w.transform_point3(f.center) - tube.axis.point).dot(tube.axis.dir);
    let face = body.faces.iter().filter(|f| f.cylinder_radius.is_none()).max_by(|a, b| out(a).total_cmp(&out(b))).or(body.faces.first()).ok_or(t!("tube_end.no_end"))?.id;
    Ok(TubeEndPart { axis: tube.axis, edges, body: body.id, face })
}

/// Faces of a round tube on the rotary axis that come with the raw tube or
/// with an opening, none of them a face to mill by itself.
#[derive(Default)]
pub struct TubeWallFaces {
    /// The bore.
    pub bore: Vec<crate::scene::object_id::FaceId>,
    /// Edges of openings through the wall.
    pub rims: Vec<crate::scene::object_id::FaceId>,
}

/// [`TubeWallFaces`] of the clamped tube; empty for any other part, and for
/// a face nobody can measure. A flat milled on the outside is no rim (it
/// looks away from the axis), nor is the wall of a pocket that does not go
/// through, nor the tube's ends.
pub fn tube_wall_faces(state: &AppState) -> TubeWallFaces {
    /// On the wall's surfaces [mm].
    const ON: f64 = 0.05;
    /// Looks away from the axis from here on (sine); the wall of a window
    /// beside the middle does so a little.
    const OUTWARD: f64 = 0.5;
    let mut out = TubeWallFaces::default();
    let Some(doc) = state.document.as_ref() else { return out };
    let Some((axis, round)) = state.cam.plasma_tube(&state.scene, doc).and_then(|t| Some((t.axis, t.round?))) else { return out };
    let (r0, r1) = (round.outer - round.wall, round.outer);
    let breps = crate::cam::session::body_breps(Some(doc), &state.scene);
    for body in &doc.bodies {
        let w = world_of_body(state, body.id);
        let tris = breps.map.get(&body.id).and_then(|p| crate::cam::threed_finishing::top_map::brep_triangles(p)).filter(|t| t.len() == body.faces.len());
        for f in &body.faces {
            let from_axis = |p: DVec3| {
                let d = p - axis.point;
                d - axis.dir * d.dot(axis.dir)
            };
            let c = from_axis(w.transform_point3(f.center));
            if let Some(a) = f.cylinder_axis.filter(|a| w.transform_vector3(*a).normalize_or_zero().dot(axis.dir).abs() > 1.0 - 1e-6) {
                let on_axis = f.cylinder_radius.is_some_and(|r| (r - r0).abs() < 1e-3) && a.length() > 0.0;
                if on_axis {
                    out.bore.push(f.id);
                }
                continue;
            }
            let flat = f.surface_kind == crate::cad::geometry::CadSurfaceKind::Plane;
            if c.length() < 0.5 * r0 {
                continue;
            }
            let Some(tris) = tris.as_ref().and_then(|t| t.get(f.local_index as usize)) else { continue };
            let (lo, hi) = tris.iter().flatten().map(|p| from_axis(*p).length()).fold((f64::INFINITY, 0.0f64), |a, r| (a.0.min(r), a.1.max(r)));
            let through = (lo - r0).abs() < ON && (hi - r1).abs() < ON;
            if through && (!flat || w.transform_vector3(f.normal).normalize_or_zero().dot(c.normalize_or_zero()) < OUTWARD) {
                out.rims.push(f.id);
            }
        }
    }
    out
}

/// The openings of the one round tube on the rotary axis.
struct TubeOpenings {
    axis: crate::cam::wrap::WrapAxis,
    wall: f64,
    body: crate::scene::object_id::BodyId,
    /// Each at some radii from the inner to the outer wall.
    all: Vec<Vec<(f64, crate::cam::tube_window::Loop)>>,
}

impl TubeOpenings {
    /// `Err`: no tube, or its openings cannot be read.
    fn of(state: &AppState) -> Result<Self, String> {
        /// The wall is read this near to its surfaces [mm].
        const SKIN: f64 = 0.0005;
        /// Radii through the wall.
        const N: usize = 5;
        let doc = state.document.as_ref().ok_or(t!("part_pose.no_model"))?;
        let (axis, round) = state.cam.plasma_tube(&state.scene, doc).and_then(|t| Some((t.axis, t.round?))).ok_or(t!("tube_end.no_tube"))?;
        let [body] = &doc.bodies[..] else { return Err(t!("tube_end.one_body").into()) };
        let breps = crate::cam::session::body_breps(Some(doc), &state.scene);
        let brep = breps.map.get(&body.id).ok_or(t!("tube_end.no_brep"))?;
        let skin = SKIN.min(0.05 * round.wall);
        let (r0, r1) = (round.outer - round.wall + skin, round.outer - skin);
        let mut sections = Vec::new();
        for k in 0..N {
            let rho = r0 + (r1 - r0) * k as f64 / (N - 1) as f64;
            sections.push((rho, crate::cam::plasma::opening_loops(brep, &axis, rho)?));
        }
        let all = crate::cam::tube_window::openings(&sections).ok_or(t!("tube_window.uneven"))?;
        Ok(Self { axis, wall: round.wall, body: body.id, all })
    }

    /// The edge of an opening on the inner wall (farther out a flat may go
    /// over it).
    fn edge(&self, opening: &[(f64, crate::cam::tube_window::Loop)]) -> Vec<DVec3> {
        opening.first().map(|(rho, l)| l.iter().map(|p| self.axis.point_at(p.0, p.1, *rho)).collect()).unwrap_or_default()
    }

    /// The hole `f` is this opening: all of its edge on the hole's wall, the
    /// hole square to the axis.
    fn is_hole(&self, edge: &[DVec3], f: &crate::cam::feature::CamFeature) -> bool {
        let d = f.orientation.normalize_or_zero();
        f.kind == crate::cam::FeatureKind::Hole
            && f.body_id == self.body
            && d.dot(self.axis.dir).abs() < 1e-6
            && !edge.is_empty()
            && edge.iter().all(|p| ((*p - f.position).reject_from(d).length() - 0.5 * f.dimensions.primary).abs() < 0.05)
    }
}

/// The holes through the wall of the round tube on the rotary axis as they
/// are made: from outside, down to where the curved wall ends at their sides
/// (the recognition takes the wall's thickness for the depth, and for some
/// the way from inside). Stepped holes stay as they are.
pub fn set_tube_holes(state: &mut AppState) {
    use crate::cam::tube_window as tw;
    if state.cam.rotary_mount.is_none() || state.cam.is_plasma() || !state.cam_engine.features.iter().any(|f| f.kind == crate::cam::FeatureKind::Hole) {
        return;
    }
    let Ok(tube) = TubeOpenings::of(state) else { return };
    let axis = tube.axis;
    for o in &tube.all {
        let edge = tube.edge(o);
        let Some((r_out, _)) = o.last() else { continue };
        let mid = edge.iter().sum::<DVec3>() / edge.len().max(1) as f64;
        for f in state.cam_engine.features.iter_mut().filter(|f| f.hole_steps.len() <= 1 && tube.is_hole(&edge, f)) {
            let d = f.orientation.normalize();
            let up = if d.dot(mid - axis.point) < 0.0 { -d } else { d };
            let low = o[0].1.iter().map(|p| (axis.point_at(p.0, p.1, o[0].0) - axis.point).dot(up)).fold(f64::INFINITY, f64::min);
            let (top, bottom) = (*r_out, low - tw::THROUGH_MM);
            let depth = top - bottom;
            if !(depth > 0.0 && bottom > 0.0) {
                continue;
            }
            let on_axis = |h: f64| f.position + up * (h - (f.position - axis.point).dot(up));
            let (a, b) = (on_axis(bottom), on_axis(top));
            // The paths take the top from this box along `up`: across it has
            // room only where that does not lift the top.
            let wide = DVec3::from_array(std::array::from_fn(|k| if up[k].abs() < 1e-9 { 0.5 * f.dimensions.primary } else { 0.0 }));
            (f.orientation, f.position) = (up, 0.5 * (a + b));
            f.bounds = Some(crate::geometry::bounding_box::Aabb { min: a.min(b) - wide, max: a.max(b) + wide });
            f.dimensions.depth = depth;
            // Neither ends it in the material nor does it go through the
            // whole part (that may be drilled from the other side).
            f.hole_kind = crate::cam::feature::HoleKind::Unknown;
            for s in &mut f.hole_steps {
                s.depth = depth;
            }
        }
    }
}

/// The windows in the wall of the round tube on the rotary axis as pockets
/// (no ids yet), and why some of its openings are none. Holes are left to
/// the drilling.
pub fn tube_windows(state: &AppState, rims: &[crate::scene::object_id::FaceId], only: Option<usize>) -> Result<(Vec<crate::cam::feature::CamFeature>, Vec<String>), String> {
    use crate::cam::tube_window as tw;
    use crate::geometry::bounding_box::Aabb;
    let tube = TubeOpenings::of(state)?;
    let axis = tube.axis;
    let body = state.document.as_ref().and_then(|d| d.bodies.first()).ok_or(t!("part_pose.no_model"))?;
    let w = world_of_body(state, body.id);
    let mut out = Vec::new();
    let mut why = Vec::new();
    for (n, o) in tube.all.iter().enumerate().filter(|(n, _)| only.is_none_or(|k| k == *n)) {
        let at = tube.edge(o);
        if at.is_empty() || state.cam_engine.features.iter().any(|f| tube.is_hole(&at, f)) {
            continue;
        }
        let mid = at.iter().sum::<DVec3>() / at.len() as f64;
        // The edges' own faces, and the directions they go through in.
        let near = |p: DVec3| at.iter().map(|q| q.distance(p)).fold(f64::INFINITY, f64::min);
        let (lo, hi) = at.iter().fold((at[0], at[0]), |a, p| (a.0.min(*p), a.1.max(*p)));
        let over = DVec3::splat(tube.wall + 0.5);
        let faces: Vec<_> = body.faces.iter().filter(|f| rims.contains(&f.id)).filter(|f| {
            let c = w.transform_point3(f.center);
            c.cmpge(lo - over).all() && c.cmple(hi + over).all()
        }).collect();
        let about = |d: DVec3| (d.reject_from(axis.dir).length() > 1e-6).then(|| d.dot(axis.e2).atan2(d.dot(axis.e1)));
        let walls: Vec<f64> = faces
            .iter()
            .filter_map(|f| match f.cylinder_axis {
                Some(a) => about(w.transform_vector3(a)),
                None if f.surface_kind == crate::cad::geometry::CadSurfaceKind::Plane => about(axis.dir.cross(w.transform_vector3(f.normal))),
                None => None,
            })
            .collect();
        let place = || t!("tube_window.place", u = format!("{:.1}", (mid - axis.point).dot(axis.dir)));
        let Some(win) = tw::window(o, &walls) else {
            why.push(t!("tube_window.too_wide", place = place()));
            continue;
        };
        if win.left > tw::MOST_LEFT_MM {
            why.push(t!("tube_window.leaves", place = place(), left = format!("{:.1}", win.left)));
            continue;
        }
        let up = axis.radial(win.phi);
        let across = axis.dir.cross(up);
        let point = |p: &(f64, f64), h: f64| axis.point + axis.dir * p.0 + across * p.1 + up * h;
        let outline: Vec<DVec3> = win.outline.iter().map(|p| point(p, win.bottom)).collect();
        let Some((_, length, width)) = crate::cam::feature_recognition::wire_poly::outline_box(&outline, up) else {
            why.push(t!("tube_window.too_wide", place = place()));
            continue;
        };
        let corners = outline.iter().copied().chain(win.outline.iter().map(|p| point(p, win.top)));
        let bounds = corners.fold(None, |b: Option<Aabb>, p| Some(b.map_or(Aabb { min: p, max: p }, |b| Aabb { min: b.min.min(p), max: b.max.max(p) })));
        let (a, b) = win.outline.iter().fold(((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY)), |(a, b), p| ((a.0.min(p.0), a.1.min(p.1)), (b.0.max(p.0), b.1.max(p.1))));
        let Some(face) = faces.iter().min_by(|a, b| near(w.transform_point3(a.center)).total_cmp(&near(w.transform_point3(b.center)))).or(body.faces.first().as_ref()) .map(|f| f.id) else { continue };
        let mut f = crate::cam::feature::CamFeature::pocket(
            crate::scene::object_id::FeatureId(0),
            t!("tube_window.name", length = format!("{length:.1}"), width = format!("{width:.1}")),
            body.id,
            face,
            point(&(0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1)), win.bottom),
            up,
            length,
            width,
            win.top - win.bottom,
            bounds,
            1.0,
        );
        if !faces.is_empty() {
            f.face_ids = faces.iter().map(|f| f.id).collect();
        }
        f.boundary_polyline = outline;
        f.stable_key = format!("{}{n}", tw::KEY);
        if win.left > 0.02 {
            why.push(t!("tube_window.stays", name = f.name, left = format!("{:.2}", win.left)));
        }
        out.push(f);
    }
    Ok((out, why))
}

/// The round tube on the rotary axis for picking the edges of its openings
/// (each frame: from the faces alone, no mesh).
pub fn round_walls(state: &AppState) -> Option<crate::viewport::viewport::RoundWalls> {
    let m = state.cam.rotary_mount.filter(|_| !state.cam.is_plasma())?;
    let doc = state.document.as_ref()?;
    let axis = crate::cam::wrap::WrapAxis::new(m.jaw_end(), m.axis, DVec3::Z)?;
    let all: Vec<_> = doc
        .bodies
        .iter()
        .flat_map(|b| {
            let w = world_of_body(state, b.id);
            b.faces.iter().filter_map(move |f| Some(((b.id, f.local_index), (w.transform_point3(f.center), w.transform_vector3(f.cylinder_axis?), f.cylinder_radius?, f.area))))
        })
        .collect();
    let cylinders: Vec<_> = all.iter().map(|c| c.1).collect();
    let round = crate::cam::plasma::round_part(&axis, &cylinders, 0.0)??;
    let wall = |c: &(DVec3, DVec3, f64, f64)| {
        (c.0 - axis.point).reject_from(axis.dir).length() < 0.02
            && c.1.normalize_or_zero().dot(axis.dir).abs() > 1.0 - 1e-6
            && [round.outer, round.outer - round.wall].iter().any(|r| (c.2 - r).abs() < 1e-3)
    };
    Some(crate::viewport::viewport::RoundWalls { axis, faces: all.iter().filter(|(_, c)| wall(c)).map(|(f, _)| *f).collect() })
}

/// The opening of the tube whose edge was picked: its hole, or the window
/// (made now where it is not planned yet).
pub fn pick_tube_opening(state: &mut AppState, hc: &crate::viewport::viewport::HoverChain) -> Result<crate::scene::object_id::FeatureId, String> {
    use crate::cam::tube_window as tw;
    let tube = TubeOpenings::of(state)?;
    // The opening over whose middle the picked edge runs, the nearest one.
    let axis = tube.axis;
    let uv = |p: DVec3| {
        let d = p - axis.point;
        (d.dot(axis.dir), d.dot(axis.e2).atan2(d.dot(axis.e1)))
    };
    let middle = |pts: &[(f64, f64)]| {
        let first = pts.first().map_or(0.0, |p| p.1);
        let (a, b) = pts.iter().map(|p| (p.0, first + tw::turn(p.1 - first))).fold(((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY)), |(a, b), p| ((a.0.min(p.0), a.1.min(p.1)), (b.0.max(p.0), b.1.max(p.1))));
        (0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1))
    };
    let picked: Vec<_> = hc.chain.points.iter().map(|p| uv(hc.world.transform_point3(*p))).collect();
    let at = middle(&picked);
    let radius = tube.all.first().and_then(|o| o.first()).map_or(1.0, |o| o.0);
    let off = |o: &[(f64, tw::Loop)]| {
        let m = middle(&o[0].1);
        (m.0 - at.0).hypot(radius * tw::turn(m.1 - at.1))
    };
    let (n, opening) = tube.all.iter().enumerate().filter(|(_, o)| !o.is_empty()).min_by(|a, b| off(a.1).total_cmp(&off(b.1))).ok_or(t!("tube_window.uneven"))?;
    if off(opening) > 1.0 {
        return Err(t!("tube_window.uneven").into());
    }
    let edge = tube.edge(opening);
    if let Some(f) = state.cam_engine.features.iter().find(|f| tube.is_hole(&edge, f)) {
        return Ok(f.id);
    }
    let key = format!("{}{n}", tw::KEY);
    if let Some(f) = state.cam_engine.features.iter().find(|f| f.stable_key == key) {
        return Ok(f.id);
    }
    let rims = tube_wall_faces(state).rims;
    let (windows, why) = tube_windows(state, &rims, Some(n))?;
    let window = windows.into_iter().next().ok_or_else(|| why.join(" · "))?;
    state.cam_engine.add_chain_feature(&key, |id| Ok(crate::cam::feature::CamFeature { id, picked: true, ..window }))
}

/// The windows of the tube milled (those planned before are replaced);
/// `None`: it has none.
pub fn plan_tube_windows(state: &mut AppState, tools: &[crate::cam::tool::CuttingToolSpec]) -> Option<String> {
    state.cam_engine.drop_tube_windows();
    let rims = tube_wall_faces(state).rims;
    let found = tube_windows(state, &rims, None);
    let (windows, mut said) = match found {
        Ok(f) => f,
        // A tube whose openings cannot be read, if it has any.
        Err(e) if !rims.is_empty() => return Some(t!("tube_window.failed", why = e)),
        Err(_) => return None,
    };
    if !windows.is_empty() {
        let stock = state.cam.stock.clone()?;
        let breps = crate::cam::session::body_breps(state.document.as_ref(), &state.scene);
        state.cam_engine.chuck_outline = state.cam.chuck_outline(&state.scene);
        let msg = state.cam_engine.plan_tube_windows(tools, state.cam.wcs_origin, &stock, windows, Some(&breps.map));
        said.insert(0, msg);
    }
    (!said.is_empty()).then(|| said.join(" · "))
}

/// The free end is no plain straight cut (then the auto-plan mills it).
pub fn shaped_tube_end(state: &AppState) -> bool {
    /// From here on along the axis [mm].
    const SHAPED: f64 = 0.1;
    let range = |e: &crate::cam::tube_end::TubeEdge| {
        let (a, b) = e.points.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
        b - a
    };
    state.cam.rotary_mount.is_some() && tube_end_part(state).is_ok_and(|p| p.edges.iter().any(|e| range(e) > SHAPED))
}

/// Rohrende fräsen: the free end of the round tube on the rotary axis (an
/// operation planned before for it is replaced).
pub fn plan_tube_end(state: &mut AppState, tools: &[crate::cam::tool::CuttingToolSpec]) -> Result<String, String> {
    let stock = state.cam.stock.clone().ok_or(t!("commands.why.no_stock"))?;
    let part = tube_end_part(state)?;
    state.cam_engine.chuck_outline = state.cam.chuck_outline(&state.scene);
    state.cam_engine.plan_tube_end(tools, &stock, &part.axis, part.edges, part.body, part.face)
}

/// Profil drehfräsen: the outside of the part on the rotary axis, roughed
/// and finished (the operations planned before for it are replaced).
pub fn plan_turning(state: &mut AppState, tools: &[crate::cam::tool::CuttingToolSpec]) -> Result<String, String> {
    let stock = state.cam.stock.clone().ok_or(t!("commands.why.no_stock"))?;
    let part = turned_part(state)?;
    state.cam_engine.chuck_outline = state.cam.chuck_outline(&state.scene);
    state.cam_engine.plan_turned(tools, &stock, &part.profile, part.band, part.free, &part.axis, part.body, part.face)
}

/// After a fresh import (2026-12-10): a shaft — wrapped features in its
/// mantle, or its largest face a cylinder — with a rotary axis whose chuck
/// stands on the table and the part not yet clamped: the clamp length it
/// would go in with (the one entered, else the jaws' length, else half of
/// it). `None`: nothing to offer.
pub fn shaft_mount_offer(state: &AppState) -> Option<f64> {
    use crate::cam::machine_kinematics::RotaryConfig;
    let RotaryConfig::Configured(axis) = state.cam_engine.machine_kinematics.rotary else {
        return None;
    };
    if state.cam.rotary_mount.is_some() {
        return None;
    }
    let chuck = axis.chuck.filter(|c| c.is_valid() && c.on_table)?;
    let doc = state.document.as_ref()?;
    // Parts side by side do not go into the chuck.
    if doc.bodies.len() > 1 && crate::cad::arrange::record_of(&doc.source_path).is_some() {
        return None;
    }
    let wrapped = state.cam_engine.features.iter().any(|f| f.kind == crate::cam::FeatureKind::Wrapped);
    let round = doc
        .bodies
        .iter()
        .flat_map(|b| b.faces.iter())
        .max_by(|a, b| a.area.partial_cmp(&b.area).unwrap_or(std::cmp::Ordering::Equal))
        .is_some_and(|f| f.cylinder_axis.is_some_and(|a| a.length_squared() > 0.5));
    // An elongated STL relief (a bar, a figure lying along an axis): all
    // round with Rundum 3D; a flat one (a rosette, a plaque) stays from above.
    let relief = doc.bodies.iter().filter_map(|b| b.relief.as_ref()).any(|m| {
        let (lo, hi) = m.bounds();
        is_bar(hi - lo)
    });
    if !(wrapped || round || relief) {
        return None;
    }
    [state.mount_clamp_len, chuck.jaw_len, 0.5 * chuck.jaw_len]
        .into_iter()
        .find(|&l| mount_on_rotary_pose(state, l, state.mount_flip).is_ok())
}

/// A box of this size is a bar: longer than wide, and about as thick as wide.
/// Longer than wide alone also holds for a flat plaque.
fn is_bar(size: DVec3) -> bool {
    let mut e = size.to_array();
    e.sort_by(f64::total_cmp);
    e[2] >= 1.5 * e[1] && e[1] <= 1.5 * e[0]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use std::path::Path;

    fn load(name: &str) -> AppState {
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata").join(name);
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).expect("import");
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        s.last_path = Some(p);
        s.apply_import(doc, scene, None);
        s
    }

    /// The re-import the application runs for a queued pose.
    fn repose(s: &mut AppState, c: PoseChange) -> String {
        assert!(s.request_repose(c, |_| true));
        let (path, pose, note) = s.pending_reimport.take().unwrap();
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).expect("posed import");
        format!("{note} · {}", s.apply_import(doc, scene, Some(pose)))
    }

    /// (face, world outward normal, world centroid, area) of every plane face.
    fn plane_faces(s: &AppState) -> Vec<(FaceId, DVec3, DVec3, f64)> {
        let doc = s.document.as_ref().unwrap();
        let mut out = Vec::new();
        for b in &doc.bodies {
            let w = world_of_body(s, b.id);
            for f in &b.faces {
                let Some(m) = f.mesh_id.and_then(|id| s.scene.render_meshes.get(&id)) else { continue };
                let v: Vec<DVec3> = m.vertices.iter().map(|p| w.transform_point3(*p)).collect();
                let mut n = DVec3::ZERO;
                for t in m.indices.chunks_exact(3) {
                    n += (v[t[1] as usize] - v[t[0] as usize]).cross(v[t[2] as usize] - v[t[0] as usize]);
                }
                let area = 0.5 * n.length();
                let n = n.normalize_or_zero();
                if v.iter().all(|p| (*p - v[0]).dot(n).abs() < 1e-6) {
                    let c = v.iter().copied().sum::<DVec3>() / v.len() as f64;
                    out.push((f.id, n, c, area));
                }
            }
        }
        out
    }

    fn bbox(s: &AppState) -> (DVec3, DVec3) {
        let p = model_points(s).unwrap().points;
        p.iter().fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |(lo, hi), q| (lo.min(*q), hi.max(*q)))
    }

    /// The question for the rotary axis: a round bar and a figure along an
    /// axis, not a long flat relief (a boar of 163 × 84 × 8 mm was asked for).
    #[test]
    fn a_flat_relief_is_no_bar() {
        assert!(is_bar(DVec3::new(160.0, 50.0, 50.0)));
        assert!(is_bar(DVec3::new(40.0, 120.0, 30.0)));
        assert!(!is_bar(DVec3::new(162.8, 84.2, 8.3)));
        assert!(!is_bar(DVec3::new(50.0, 50.0, 50.0)));
        assert!(!is_bar(DVec3::new(100.0, 100.0, 5.0)));
    }

    /// Every side of a box down: that side lies at Z 0 with its outward
    /// normal −Z, the part on the table middle, the size permuted; then a
    /// quarter turn about Z swaps X and Y and keeps Z.
    #[test]
    fn box_on_each_side_and_turned() {
        let s0 = load("box.step");
        let (lo0, hi0) = bbox(&s0);
        let size0 = hi0 - lo0;
        let mut sizes0 = [size0.x, size0.y, size0.z];
        sizes0.sort_by(f64::total_cmp);
        let faces = plane_faces(&s0);
        assert_eq!(faces.len(), 6);
        // The outward normals: the bottom face points −Z, the top +Z.
        assert!(faces.iter().any(|f| f.1.z < -0.999 && (f.2.z - lo0.z).abs() < 1e-6), "{faces:?}");
        assert!(faces.iter().any(|f| f.1.z > 0.999 && (f.2.z - hi0.z).abs() < 1e-6), "{faces:?}");
        for (face, n, _, area) in faces {
            let mut s = load("box.step");
            let c = lay_face_pose(&s, face).unwrap();
            let msg = repose(&mut s, c);
            let (lo, hi) = bbox(&s);
            let size = hi - lo;
            assert!(lo.z.abs() < 1e-6, "{n:?}: bottom {lo:?} ({msg})");
            assert!(((lo + hi) * 0.5).truncate().length() < 1e-6, "{n:?}: not centred {lo:?} {hi:?}");
            let mut sizes = [size.x, size.y, size.z];
            sizes.sort_by(f64::total_cmp);
            assert!((0..3).all(|i| (sizes[i] - sizes0[i]).abs() < 1e-6));
            // The chosen side is now the bottom face (same area, normal −Z).
            let bottom = plane_faces(&s).into_iter().find(|f| f.1.z < -0.999).unwrap();
            assert!((bottom.3 - area).abs() < 1e-6 && bottom.2.z.abs() < 1e-6, "{n:?}: {bottom:?} area {area}");
            assert!(msg.starts_with("Seite auf den Tisch gelegt"), "{msg}");
        }
        // A quarter turn about Z: X and Y swap, Z stays, still centred.
        let mut s = load("box.step");
        let c = rotate_z_pose(&s, 1).unwrap();
        assert!(c.note.contains("90.0° um Z"), "{}", c.note);
        repose(&mut s, c);
        let (lo, hi) = bbox(&s);
        assert!(((hi.x - lo.x) - size0.y).abs() < 1e-6 && ((hi.y - lo.y) - size0.x).abs() < 1e-6);
        assert!((lo.z - lo0.z).abs() < 1e-6 && ((lo + hi) * 0.5).truncate().length() < 1e-6);
        // Poses compose: turned back, then onto its side.
        let c = rotate_z_pose(&s, -1).unwrap();
        repose(&mut s, c);
        let (lo, hi) = bbox(&s);
        assert!(((hi - lo) - size0).length() < 1e-6);
    }

    /// The gallery part upside down: its top face down, every hole still
    /// found (now opening downwards); a pocket floor and a hole wall refused.
    #[test]
    fn gallery_upside_down_and_refusals() {
        let mut s = load("feature_gallery.step");
        let (_, hi0) = bbox(&s);
        let holes0: Vec<f64> = s
            .cam_engine
            .features
            .iter()
            .filter(|f| f.kind == crate::cam::feature::FeatureKind::Hole)
            .map(|f| f.dimensions.primary)
            .collect();
        let faces = plane_faces(&s);
        // Pocket floor: plane, facing up, below the top: not a support.
        let floor = faces.iter().find(|f| f.1.z > 0.999 && f.2.z < hi0.z - 1.0).expect("pocket floor");
        let e = lay_face_pose(&s, floor.0).unwrap_err();
        assert!(e.starts_with("Fläche ist keine Auflage"), "{e}");
        // A hole wall is no plane.
        let doc = s.document.as_ref().unwrap();
        let wall = doc.bodies[0].faces.iter().find(|f| !faces.iter().any(|p| p.0 == f.id)).unwrap().id;
        assert!(lay_face_pose(&s, wall).unwrap_err().starts_with("Nur ebene Flächen"));
        // The top face down.
        let top = faces.iter().filter(|f| f.1.z > 0.999 && (f.2.z - hi0.z).abs() < 1e-6).max_by(|a, b| a.3.total_cmp(&b.3)).unwrap();
        let c = lay_face_pose(&s, top.0).unwrap();
        assert!(c.note.contains("180.0°"), "{}", c.note);
        let msg = repose(&mut s, c);
        let holes: Vec<_> = s.cam_engine.features.iter().filter(|f| f.kind == crate::cam::feature::FeatureKind::Hole).collect();
        // Every hole found again. The Ø8 blind hole now opens downwards and
        // points out of its mouth (−Z); through holes keep the canonical +Z
        // axis (open on both sides, reachable from above).
        for d in &holes0 {
            assert!(holes.iter().any(|f| (f.dimensions.primary - d).abs() < 1e-6), "Ø{d} missing: {msg}");
        }
        use crate::cam::feature::HoleKind;
        let blind = holes.iter().find(|f| (f.dimensions.primary - 8.0).abs() < 1e-6).unwrap();
        assert_eq!(blind.hole_kind, HoleKind::Blind, "{}", blind.name);
        assert!(blind.orientation.z < -0.999, "{:?}", blind.orientation);
        assert!(
            holes.iter().filter(|f| f.hole_kind == HoleKind::Through).all(|f| f.orientation.z.abs() > 0.999),
            "{:?}",
            holes.iter().map(|f| (f.name.clone(), f.orientation)).collect::<Vec<_>>()
        );
        // The Ø16 island of pocket 3 is a boss, not a hole — its cap now lies
        // at the low end (the end-disk check must not depend on the axis sign).
        assert!(!holes.iter().any(|f| (f.dimensions.primary - 16.0).abs() < 1e-6), "{:?}", holes.iter().map(|f| f.name.clone()).collect::<Vec<_>>());
        assert!(bbox(&s).0.z.abs() < 1e-6);
    }

    /// NIST CTC 04 on its side: the threads from STEP still at their holes
    /// (the scan runs in file coordinates through the pose).
    #[test]
    fn step_threads_follow_the_pose() {
        let mut s = load("nist/nist_ctc_04_asme1_ap242-e1.stp");
        let n0 = s.cam_engine.features.iter().filter(|f| f.step_thread.is_some()).count();
        let side = plane_faces(&s).into_iter().filter(|f| f.1.x > 0.999).max_by(|a, b| a.3.total_cmp(&b.3)).unwrap();
        let c = lay_face_pose(&s, side.0);
        // The +X side may not be a support (it has to be the outermost):
        // then turn instead.
        let c = c.or_else(|_| rotate_z_pose(&s, 1)).unwrap();
        let msg = repose(&mut s, c);
        let n = s.cam_engine.features.iter().filter(|f| f.step_thread.is_some()).count();
        assert_eq!((n0, n), (16, 16), "{msg}");
    }

    /// With a plan, laying asks first; „no“ keeps everything.
    #[test]
    fn repose_asks_before_dropping_a_plan() {
        let mut s = load("box.step");
        let f = s.cam_engine.features.first().unwrap().id;
        s.cam_engine.add_operation(f, crate::cam::OperationKind::FaceMilling, None, None);
        let c = rotate_z_pose(&s, 1).unwrap();
        assert!(!s.request_repose(c, |_| false));
        assert!(s.pending_reimport.is_none() && s.status == "Umlegen abgebrochen");
        // Asked in the program's window: waits for the answer; clamped in
        // the chuck only with a „yes“.
        use crate::app::commands::Answer;
        let c = rotate_z_pose(&s, 1).unwrap();
        use crate::cam::machine_kinematics::{RotaryChuck, RotaryMount};
        let chuck = RotaryChuck { axis_height: 50.0, axis_cross: 0.0, face_pos: 0.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
        let mount = MountRequest {
            mount: RotaryMount { chuck, axis: DVec3::X, clamp_len: 10.0, part_d: 20.0, base: DVec3::ZERO },
            g54_origin: DVec3::ZERO,
        };
        for yes in [false, true] {
            assert!(!s.request_mount(c.clone(), mount, |_| Answer::Ask));
            assert!(s.question.is_some() && s.pending_reimport.is_none() && s.pending_mount.is_none());
            s.answer_question(yes);
            assert!(s.question.is_none());
            assert_eq!((s.pending_reimport.is_some(), s.pending_mount.is_some()), (yes, yes), "{}", s.status);
        }
    }
}

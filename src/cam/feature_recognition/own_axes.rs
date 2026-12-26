//! How a body itself lies in the plane across the spindle: its sizes are
//! measured along its own walls, not along the table's axes, so a part turned
//! on the table keeps them.

use crate::cad::geometry::{CadBody, CadFace};
use crate::cad::calc_mesh::CalcMesh;
use crate::geometry::bounding_box::Aabb;
use glam::{DQuat, DVec3};
use std::sync::Arc;

/// Walls within this angle run in the same direction [rad].
const SAME_DIRECTION: f64 = 1e-3;

/// The body's own axes seen along `up`.
pub struct OwnAxes {
    /// Turns the body so that its walls lie along the table's axes.
    straighten: DQuat,
    /// `None`: it lies along them already, the boxes of the faces hold.
    mesh: Option<Arc<CalcMesh>>,
}

impl OwnAxes {
    /// Along the direction most of the plane upright walls of `body` run in
    /// (square ones together), of equal ones the table's. A body without such
    /// walls has no direction of its own and is measured along the table's
    /// axes. `None`: it lies at an angle, but has no mesh to be measured on.
    pub fn of(body: &CadBody, up: DVec3) -> Option<Self> {
        let turn = turn(body, up);
        if turn == 0.0 {
            return Some(Self { straighten: DQuat::IDENTITY, mesh: None });
        }
        let mesh = body.occt_shape.calc_mesh().ok()?;
        Some(Self { straighten: DQuat::from_axis_angle(up.normalize(), -turn), mesh: Some(mesh) })
    }

    pub fn along_the_table(&self) -> bool {
        self.mesh.is_none()
    }

    /// The box of several faces of the body along the own axes.
    pub fn faces_box<'a>(&self, faces: impl Iterator<Item = &'a CadFace>) -> Option<Aabb> {
        faces.filter_map(|f| self.face_box(f)).reduce(|a, b| Aabb { min: a.min.min(b.min), max: a.max.max(b.max) })
    }

    /// The box of a face along the own axes, in straightened coordinates.
    pub fn face_box(&self, face: &CadFace) -> Option<Aabb> {
        let Some(mesh) = &self.mesh else { return face.bounding_box };
        let k = face.local_index as usize;
        mesh.faces.get(k)?;
        self.box_of(mesh.face_triangles(k).flatten())
    }

    /// The box of the whole body, likewise.
    pub fn body_box(&self, body: &CadBody) -> Option<Aabb> {
        match &self.mesh {
            Some(mesh) => self.box_of(mesh.vertices.iter().copied()),
            None => body.bounding_box,
        }
    }

    pub fn straightened(&self, v: DVec3) -> DVec3 {
        if self.mesh.is_some() { self.straighten * v } else { v }
    }

    /// Back to where the body lies.
    pub fn in_place(&self, v: DVec3) -> DVec3 {
        if self.mesh.is_some() { self.straighten.inverse() * v } else { v }
    }

    /// The table's box round a straightened one.
    pub fn box_in_place(&self, b: Aabb) -> Aabb {
        if self.mesh.is_none() {
            return b;
        }
        let corners = (0..8).map(|i| {
            let pick = |bit: usize, lo: f64, hi: f64| if i & bit == 0 { lo } else { hi };
            self.in_place(DVec3::new(pick(1, b.min.x, b.max.x), pick(2, b.min.y, b.max.y), pick(4, b.min.z, b.max.z)))
        });
        let (min, max) = corners.fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, c), p| (a.min(p), c.max(p)));
        Aabb { min, max }
    }

    fn box_of(&self, points: impl Iterator<Item = DVec3>) -> Option<Aabb> {
        let (min, max) = points.map(|p| self.straighten * p).fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, b), p| (a.min(p), b.max(p)));
        (min.is_finite() && max.is_finite()).then_some(Aabb { min, max })
    }
}

/// Angle of the body's walls to the table's axes [rad], within ±45°; exactly
/// 0 along them.
fn turn(body: &CadBody, up: DVec3) -> f64 {
    let n = up.normalize_or_zero();
    // The table's axis across `up` (as `lateral_extents` takes them).
    let a = n.abs();
    let axis = if a.x > a.y && a.x > a.z { DVec3::Y } else { DVec3::X };
    let u = (axis - n * axis.dot(n)).normalize_or_zero();
    let v = n.cross(u);
    if u.length_squared() < 0.5 {
        return 0.0;
    }
    let quarter = std::f64::consts::FRAC_PI_2;
    let gap = |a: f64, b: f64| {
        let d = (a - b).rem_euclid(quarter);
        d.min(quarter - d)
    };
    // Direction (of its largest wall), that wall's area, the area of all.
    let mut runs: Vec<(f64, f64, f64)> = Vec::new();
    for f in body.faces.iter().filter(|f| f.surface_kind.is_planar() && f.area > 1e-6) {
        let fnrm = f.normal.normalize_or_zero();
        if fnrm.length_squared() < 0.5 || fnrm.dot(n).abs() > 0.02 {
            continue;
        }
        let at = fnrm.dot(v).atan2(fnrm.dot(u)).rem_euclid(quarter);
        match runs.iter_mut().find(|r| gap(r.0, at) < SAME_DIRECTION) {
            Some(r) => {
                if f.area > r.1 {
                    (r.0, r.1) = (at, f.area);
                }
                r.2 += f.area;
            }
            None => runs.push((at, f.area, f.area)),
        }
    }
    let most = runs.iter().map(|r| r.2).fold(0.0, f64::max);
    // Of equal ones the one nearest to the table's axes.
    let best = runs.iter().filter(|r| r.2 >= most * (1.0 - 1e-3)).min_by(|a, b| gap(a.0, 0.0).total_cmp(&gap(b.0, 0.0)));
    let Some(best) = best else { return 0.0 };
    let t = if best.0 > 0.5 * quarter { best.0 - quarter } else { best.0 };
    if t.abs() < 1e-6 { 0.0 } else { t }
}

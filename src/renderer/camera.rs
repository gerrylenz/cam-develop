use crate::geometry::bounding_box::Aabb;
use crate::viewport::navigation::StandardView;
use glam::{DMat4, DVec2, DVec3, DVec4};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(not(test), allow(dead_code))]
pub enum Projection {
    Perspective,
    Orthographic,
}

#[derive(Debug, Clone)]
pub struct Camera {
    pub eye: DVec3,
    pub target: DVec3,
    pub up: DVec3,
    pub projection: Projection,
    pub fov_y_radians: f64,
    pub near: f64,
    pub far: f64,
    pub ortho_height: f64,
    /// 3+1 simulation (accepted 2026-12-06): the part's turn into its machine
    /// position (A axis), `T(c)·R(u, θ)·T(−c)` — identity outside a turned
    /// setup. Folded into [`Self::view_matrix`], so the part (and everything in
    /// its frame: stock, rest, paths, tool) is drawn turned while eye / target
    /// stay in machine coordinates (navigation unchanged). Machine-fixed
    /// objects (table, grid) are drawn with its inverse.
    pub machine_pose: DMat4,
    /// Where the spindle stands (accepted 2026-12-07): the machine position
    /// of the setup the shown tool works in (part → machine). The tool tip is
    /// placed with it, not with the view turn: turning the view by hand turns
    /// part and chuck under a spindle that stays put.
    pub tool_pose: DMat4,
    /// Turn of the chuck alone (rotary axis, `T(c)·R(u, θ)·T(−c)`): with
    /// nothing clamped the chuck turns by hand while the view — part on the
    /// table, stock, paths, WCS — stays put. Identity otherwise.
    pub chuck_pose: DMat4,
    /// Shift of the whole picture in NDC (x right, y up): the target is
    /// drawn here instead of the viewport centre. The view runs full-bleed
    /// under the floating cards, so framing puts the model in the middle of
    /// the free area with it — the target (orbit pivot) stays the model's
    /// centre.
    pub view_offset: DVec2,
}

/// World up for CAM / machine table (XY floor, Z vertical).
const WORLD_UP: DVec3 = DVec3::Z;

impl Default for Camera {
    fn default() -> Self {
        // Empty scene: isometric looking at origin (Z-up).
        let dist = (2.5_f64 * 2.5 + 2.5 * 2.5 + 2.0 * 2.0).sqrt();
        let dir = DVec3::new(1.0, -1.0, 1.0).normalize();
        Self {
            eye: dir * dist,
            target: DVec3::ZERO,
            up: WORLD_UP,
            projection: Projection::Orthographic,
            fov_y_radians: std::f64::consts::FRAC_PI_4,
            near: 0.01,
            far: 10_000.0,
            ortho_height: 10.0,
            machine_pose: DMat4::IDENTITY,
            tool_pose: DMat4::IDENTITY,
            chuck_pose: DMat4::IDENTITY,
            view_offset: DVec2::ZERO,
        }
    }
}

impl Camera {
    pub fn view_matrix(&self) -> DMat4 {
        DMat4::look_at_rh(self.eye, self.target, self.up) * self.machine_pose
    }

    /// The machine pose is not identity (a turned setup is shown).
    pub fn machine_turned(&self) -> bool {
        !self.machine_pose.abs_diff_eq(DMat4::IDENTITY, 1e-12)
    }

    /// Eye in the part frame (shading / silhouettes of turned objects).
    pub fn eye_in_part(&self) -> DVec3 {
        self.machine_pose.inverse().transform_point3(self.eye)
    }

    /// Model matrix of the tool / holder in a turned view: the spindle does
    /// not turn with the part — the tip (origin of `model`, part frame) is
    /// placed on the machine by its setup's position ([`Self::tool_pose`]),
    /// the tool stands vertical (+Z) there.
    pub fn spindle_model(&self, model: DMat4) -> DMat4 {
        let tip = self.tool_pose.transform_point3(model.transform_point3(DVec3::ZERO));
        self.machine_pose.inverse() * DMat4::from_translation(tip)
    }

    /// The spindle is not where the plain model puts it (view or tool turned).
    pub fn spindle_moved(&self) -> bool {
        self.machine_turned() || !self.tool_pose.abs_diff_eq(DMat4::IDENTITY, 1e-12)
    }

    /// Viewing direction in the part frame.
    pub fn forward_in_part(&self) -> DVec3 {
        self.machine_pose
            .inverse()
            .transform_vector3(self.target - self.eye)
            .normalize_or_zero()
    }

    pub fn projection_matrix(&self, aspect: f64) -> DMat4 {
        let shift = DMat4::from_translation(DVec3::new(self.view_offset.x, self.view_offset.y, 0.0));
        shift * self.base_projection(aspect)
    }

    fn base_projection(&self, aspect: f64) -> DMat4 {
        match self.projection {
            Projection::Perspective => {
                DMat4::perspective_rh(self.fov_y_radians, aspect.max(0.01), self.near, self.far)
            }
            Projection::Orthographic => {
                let h = self.ortho_height.max(1e-3);
                let w = h * aspect.max(0.01);
                // Parallel projection: where the eye stands changes nothing on
                // screen, so the depth range lies around it (also behind it) —
                // geometry between eye and target (a large table, the part when
                // zoomed in) is never cut off. Same total range as near…far
                // (same depth resolution).
                let half = 0.5 * (self.far - self.near).max(1.0);
                DMat4::orthographic_rh(-w * 0.5, w * 0.5, -h * 0.5, h * 0.5, -half, half)
            }
        }
    }

    pub fn view_proj(&self, aspect: f64) -> DMat4 {
        self.projection_matrix(aspect) * self.view_matrix()
    }

    pub fn distance(&self) -> f64 {
        (self.eye - self.target).length()
    }

    /// Scale of what is on screen as an eye distance: perspective the
    /// distance, orthographic the distance [`Self::fit_aabb`] pairs with the
    /// view height (ortho zoom leaves the eye where it is). For grid steps.
    pub fn view_scale(&self) -> f64 {
        match self.projection {
            Projection::Perspective => self.distance(),
            Projection::Orthographic => {
                self.ortho_height * 1.35 / (2.2 * (self.fov_y_radians * 0.5).tan().max(1e-6))
            }
        }
    }

    pub fn set_standard_view(&mut self, view: StandardView, distance: f64) {
        let d = distance.max(1e-3);
        // Z-up CAM views: table in XY, +Z out of the table top.
        let (dir, up) = match view {
            StandardView::Isometric => (DVec3::new(1.0, -1.0, 1.0).normalize(), WORLD_UP),
            StandardView::Front => (DVec3::new(0.0, -1.0, 0.0), WORLD_UP),
            StandardView::Back => (DVec3::new(0.0, 1.0, 0.0), WORLD_UP),
            StandardView::Left => (DVec3::new(-1.0, 0.0, 0.0), WORLD_UP),
            StandardView::Right => (DVec3::new(1.0, 0.0, 0.0), WORLD_UP),
            StandardView::Top => (DVec3::new(0.0, 0.0, 1.0), DVec3::Y),
            StandardView::Bottom => (DVec3::new(0.0, 0.0, -1.0), DVec3::Y),
        };
        self.eye = self.target + dir * d;
        self.up = up;
    }

    pub fn fit_aabb(&mut self, bb: &Aabb, aspect: f64) {
        let center = bb.center();
        let size = bb.size();
        let radius = (size.length() * 0.5).max(1e-3);
        self.target = center;
        let fov = self.fov_y_radians;
        let dist = radius / (fov * 0.5).tan() * 1.35;
        let dir = if (self.eye - self.target).length() > 1e-6 {
            (self.eye - self.target).normalize()
        } else {
            DVec3::new(1.0, -1.0, 1.0).normalize()
        };
        self.eye = self.target + dir * dist;
        self.up = WORLD_UP;
        self.ortho_height = radius * 2.2;
        self.near = (dist * 0.001).max(0.001);
        self.far = (dist * 100.0).max(self.near + 1.0);
        let _ = aspect;
    }

    /// Frame a feature for playback abnahme: look along `view_dir` (typically the
    /// feature approach / CutFrame +Z) at `target`, with ortho height covering `span`.
    /// Does not exaggerate removal — only camera placement (Phase 9.2).
    pub fn look_along_feature(&mut self, target: DVec3, view_dir: DVec3, span: f64) {
        let mut dir = view_dir.normalize_or_zero();
        if dir.length_squared() < 1e-12 {
            dir = DVec3::new(0.0, 0.0, 1.0);
        }
        let mut up = if dir.z.abs() < 0.9 {
            WORLD_UP
        } else {
            DVec3::Y
        };
        let right = dir.cross(up);
        if right.length_squared() < 1e-12 {
            up = DVec3::X;
        } else {
            up = right.normalize().cross(dir).normalize();
        }
        let radius = span.max(1.0) * 0.5;
        let dist = (radius * 3.0).max(20.0);
        self.target = target;
        self.eye = target + dir * dist;
        self.up = up;
        self.ortho_height = (span * 1.35).max(8.0);
        self.near = (dist * 0.001).max(0.001);
        self.far = (dist * 100.0).max(self.near + 1.0);
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Turntable orbit: yaw around world Z, pitch around the horizontal axis.
    /// Keeps Z as fixed up so the workpiece spins instead of tipping over.
    pub fn orbit(&mut self, delta: DVec2) {
        let offset = self.eye - self.target;
        let radius = offset.length().max(1e-6);
        let mut dir = offset / radius;

        // Horizontal drag → rotate around world Z (table normal).
        let yaw = DMat4::from_rotation_z(delta.x);
        dir = (yaw * dir.extend(0.0)).truncate().normalize();

        // Vertical drag → elevation; axis is horizontal in the XY plane.
        let mut right = WORLD_UP.cross(dir);
        if right.length_squared() < 1e-10 {
            right = DVec3::X;
        } else {
            right = right.normalize();
        }
        let pitched = (DMat4::from_axis_angle(right, delta.y) * dir.extend(0.0))
            .truncate()
            .normalize();
        // Stay off the ±Z poles so yaw axis stays well-defined.
        if pitched.dot(WORLD_UP).abs() < 0.995 {
            dir = pitched;
        }

        self.eye = self.target + dir * radius;
        self.up = WORLD_UP;
    }

    pub fn pan(&mut self, delta_pixels: DVec2, viewport: DVec2) {
        let dist = self.distance().max(1e-3);
        // Orthographic: the view height is what is on screen — the model
        // follows the pointer (the eye distance does not change with zoom).
        let sens = match self.projection {
            Projection::Orthographic => self.ortho_height.max(1e-3) / viewport.y.max(1.0),
            Projection::Perspective => dist * 0.0015 * (900.0 / viewport.y.max(1.0)),
        };
        let forward = (self.target - self.eye).normalize();
        let right = forward.cross(self.up).normalize_or_zero();
        let up = right.cross(forward).normalize_or_zero();
        let move_v = right * (-delta_pixels.x * sens) + up * (delta_pixels.y * sens);
        self.eye += move_v;
        self.target += move_v;
    }

    /// Zoom by `factor` (< 1 closer). Orthographic: only the view height —
    /// moving the eye there changes nothing on screen but brings the near
    /// plane into the model (it was cut open when zooming in). Perspective:
    /// the eye moves towards the target.
    pub fn zoom(&mut self, factor: f64) {
        if self.projection == Projection::Orthographic {
            self.ortho_height = (self.ortho_height * factor).clamp(1e-3, 1e7);
            return;
        }
        let offset = self.eye - self.target;
        let new_len = (offset.length() * factor).clamp(1e-3, 1e7);
        self.eye = self.target + offset.normalize() * new_len;
        self.ortho_height = (self.ortho_height * factor).clamp(1e-3, 1e7);
    }

    /// Zoom by `factor` towards the point under the pointer: `ndc` is the
    /// pointer in normalised device coordinates (x right, y up, −1…1). The
    /// point of the plane through the target (across the view) under the
    /// pointer stays under it; the centre of the view moves towards it.
    pub fn zoom_at(&mut self, factor: f64, ndc: DVec2, aspect: f64) {
        let forward = (self.target - self.eye).normalize_or_zero();
        let right = forward.cross(self.up).normalize_or_zero();
        let up = right.cross(forward).normalize_or_zero();
        // Half the view height in the target plane.
        let half_h = |c: &Camera| match c.projection {
            Projection::Orthographic => 0.5 * c.ortho_height.max(1e-3),
            Projection::Perspective => c.distance() * (0.5 * c.fov_y_radians).tan(),
        };
        let before = half_h(self);
        self.zoom(factor);
        let after = half_h(self);
        if before <= 1e-12 || right == DVec3::ZERO {
            return;
        }
        // The pointer relative to the optical axis (the view may be shifted).
        let d = ndc - self.view_offset;
        let offset = right * (d.x * before * aspect.max(0.01)) + up * (d.y * before);
        let shift = offset * (1.0 - after / before);
        self.eye += shift;
        self.target += shift;
    }

    pub fn set_pivot(&mut self, pivot: DVec3) {
        let offset = self.eye - self.target;
        self.target = pivot;
        self.eye = pivot + offset;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{dvec2, dvec3};

    /// 2026-12-18: the wheel zooms towards the pointer — the point under it
    /// stays under it, in both projections and in a turned view.
    #[test]
    fn zoom_at_keeps_the_point_under_the_pointer() {
        for projection in [Projection::Orthographic, Projection::Perspective] {
            let mut cam = Camera::default();
            cam.projection = projection;
            cam.eye = dvec3(120.0, -200.0, 150.0);
            cam.target = dvec3(10.0, 20.0, 5.0);
            cam.up = dvec3(0.0, 0.0, 1.0);
            cam.ortho_height = 180.0;
            cam.machine_pose = DMat4::from_rotation_x(0.4);
            cam.view_offset = dvec2(0.1, -0.05);
            let aspect = 1.6;
            let ndc = dvec2(0.55, -0.3);
            // The world point of the target plane under the pointer.
            let world_target = cam.machine_pose.inverse().transform_point3(cam.target);
            let vp = cam.view_proj(aspect);
            let z = vp.project_point3(world_target).z;
            let q = vp.inverse().project_point3(dvec3(ndc.x, ndc.y, z));
            for factor in [0.8, 1.25] {
                let mut c = cam.clone();
                c.zoom_at(factor, ndc, aspect);
                let p = c.view_proj(aspect).project_point3(q);
                assert!((p.x - ndc.x).abs() < 1e-9 && (p.y - ndc.y).abs() < 1e-9, "{projection:?} {factor}: {p:?}");
            }
            // At the centre of the view it is the plain zoom.
            let mut c = cam.clone();
            c.zoom_at(0.8, cam.view_offset, aspect);
            assert!((c.target - cam.target).length() < 1e-9);
        }
    }

    /// Zooming in orthographic keeps the eye where it is (the near plane
    /// never enters the model); only the view height shrinks.
    #[test]
    fn ortho_zoom_keeps_the_eye_distance() {
        let mut cam = Camera::default();
        cam.projection = Projection::Orthographic;
        let (eye, h) = (cam.eye, cam.ortho_height);
        for _ in 0..200 {
            cam.zoom(0.94);
        }
        assert_eq!(cam.eye, eye);
        assert!(cam.ortho_height < h * 0.01);
        // Pan follows the pointer: 100 px of a 1000 px high view = 10 % of it.
        let t = cam.target;
        cam.pan(dvec2(0.0, 100.0), dvec2(1000.0, 1000.0));
        assert!(((cam.target - t).length() - cam.ortho_height * 0.1).abs() < 1e-9);
        // Nothing between eye and target is cut off: a point 10 × the eye
        // distance in front of the eye (behind it from the target) is inside
        // the depth range.
        let vp = cam.view_proj(1.0);
        let dir = (cam.eye - cam.target).normalize();
        let behind = cam.eye + dir * (cam.distance() * 10.0);
        let c = vp * behind.extend(1.0);
        assert!((0.0..=1.0).contains(&(c.z / c.w)), "depth {}", c.z / c.w);
        // Perspective still dollies.
        let mut p = Camera::default();
        p.projection = Projection::Perspective;
        let d = p.distance();
        p.zoom(0.5);
        assert!((p.distance() - d * 0.5).abs() < 1e-9);
    }

    #[test]
    fn fit_moves_target_to_center() {
        let mut cam = Camera::default();
        let bb = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(10.0, 20.0, 30.0),
        };
        cam.fit_aabb(&bb, 1.0);
        assert!((cam.target - bb.center()).length() < 1e-9);
        assert!(cam.distance() > 1.0);
    }

    #[test]
    fn standard_front_view() {
        let mut cam = Camera::default();
        cam.target = dvec3(0.0, 0.0, 0.0);
        cam.set_standard_view(StandardView::Front, 5.0);
        assert!((cam.eye - dvec3(0.0, -5.0, 0.0)).length() < 1e-9);
        assert!((cam.up - dvec3(0.0, 0.0, 1.0)).length() < 1e-9);
    }

    #[test]
    fn orbit_keeps_world_z_up() {
        let mut cam = Camera::default();
        cam.target = dvec3(0.0, 0.0, 0.0);
        cam.eye = dvec3(10.0, 0.0, 5.0);
        cam.up = WORLD_UP;
        cam.orbit(dvec2(0.4, 0.0));
        assert!((cam.up - WORLD_UP).length() < 1e-9);
        // Pure yaw: height above target unchanged.
        assert!((cam.eye.z - 5.0).abs() < 1e-6);
    }
}

/// Ground-grid mesh on screen [logical px]: the grid keeps this size
/// whatever the zoom.
pub const GRID_CELL_PX: f64 = 80.0;
/// Most grid lines per direction either side of the centre (a view along
/// the plane, near the horizon, would need endless lines).
pub const GRID_MAX_LINES: i32 = 300;

/// Grid step [mm] and line count either side for a grid in the XY plane at
/// `centre` so that one mesh is [`GRID_CELL_PX`] on screen (`view_px`:
/// viewport size in logical px). Uses the longer of the X / Y directions at
/// the centre (foreshortened in tilted views). The lines reach every screen
/// corner's view ray on the plane, so a tilted plane fills the view.
/// `None` when the centre is not on screen.
pub fn screen_grid(vp: DMat4, centre: DVec3, view_px: [f64; 2]) -> Option<(f64, i32)> {
    let px = |p: DVec3| -> Option<DVec2> {
        let c = vp * DVec4::new(p.x, p.y, p.z, 1.0);
        if c.w.abs() < 1e-9 {
            return None;
        }
        let n = c.truncate() / c.w;
        (n.z >= -1.0 && n.z <= 1.0).then(|| DVec2::new(n.x * 0.5 * view_px[0], n.y * 0.5 * view_px[1]))
    };
    let o = px(centre)?;
    let px_per_mm = [DVec3::X, DVec3::Y]
        .iter()
        .filter_map(|d| px(centre + *d))
        .map(|p| (p - o).length())
        .fold(0.0, f64::max);
    if px_per_mm < 1e-9 {
        return None;
    }
    let step = GRID_CELL_PX / px_per_mm;
    // Extent: each screen corner's view ray met with the grid plane; a ray
    // that never meets it (above the horizon) asks for the most lines.
    let inv = vp.inverse();
    let at = |x: f64, y: f64, z: f64| {
        let w = inv * DVec4::new(x, y, z, 1.0);
        (w.w.abs() > 1e-12).then(|| w.truncate() / w.w)
    };
    let mut reach: f64 = 0.0;
    for (x, y) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let hit = match (at(x, y, -1.0), at(x, y, 1.0)) {
            (Some(a), Some(b)) if ((b - a).z).abs() > 1e-12 => {
                let t = (centre.z - a.z) / (b - a).z;
                (t > 0.0).then(|| a + (b - a) * t)
            }
            _ => None,
        };
        reach = match hit {
            Some(p) => reach.max((p.x - centre.x).abs()).max((p.y - centre.y).abs()),
            None => f64::INFINITY,
        };
        if reach.is_infinite() {
            break;
        }
    }
    let n = if reach.is_finite() {
        ((reach / step).ceil() as i32 + 1).clamp(1, GRID_MAX_LINES)
    } else {
        GRID_MAX_LINES
    };
    Some((step, n))
}

#[cfg(test)]
mod screen_grid_tests {
    use super::*;

    /// Tilted (iso) view: the grid reaches past every screen corner; top
    /// view: one mesh is GRID_CELL_PX on screen.
    #[test]
    fn grid_fills_the_view_at_a_fixed_cell_size() {
        let mut cam = Camera::default();
        cam.set_standard_view(StandardView::Isometric, 400.0);
        let aspect = 16.0 / 9.0;
        let view = [1600.0, 900.0];
        let vp = cam.view_proj(aspect);
        let c = DVec3::new(cam.target.x, cam.target.y, 0.0);
        let (step, n) = screen_grid(vp, c, view).expect("centre on screen");
        let span = step * n as f64;
        // Every corner of the square grid lies outside the view.
        let ndc = |p: DVec3| {
            let q = vp * DVec4::new(p.x, p.y, p.z, 1.0);
            q.truncate() / q.w
        };
        let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
            .map(|(x, y)| ndc(c + DVec3::new(x * span, y * span, 0.0)));
        let (lo_y, hi_y) = corners.iter().fold((f64::MAX, f64::MIN), |m, p| (m.0.min(p.y), m.1.max(p.y)));
        assert!(lo_y < -1.0 && hi_y > 1.0, "grid ends inside the view: y {lo_y}..{hi_y}, n {n}");
    }
}



//! Height map of a part from above (cut frame): the highest part point per
//! cell, from the B-Rep's trimmed tessellation. Drop-cutter queries on it
//! (axis along the frame's Z) for cutters with a flat bottom and a corner.
//!
//! The B-Rep projection along the axis meets the *untrimmed* surfaces (a top
//! plane continues beyond the part), so it cannot tell where a cutter stands;
//! the tessellation holds only the real faces.

use crate::geometry::portable::PlaneLength;
use crate::cam::cut_frame::CutFrame;
use glam::DVec3;
use std::path::Path;

/// Highest part point per cell (local Z of the frame), `NEG_INFINITY` where
/// there is no part.
#[derive(Debug, Clone)]
pub struct TopMap {
    x0: f64,
    y0: f64,
    cell: f64,
    nx: usize,
    ny: usize,
    z: Vec<f64>,
}

/// Height of a cutter's profile above its tip at radial distance `d`
/// (radius `r`, corner `rc`): 0 on the flat bottom, the corner arc outside.
pub fn profile_height(d: f64, r: f64, rc: f64) -> f64 {
    let flat = r - rc;
    if d <= flat {
        return 0.0;
    }
    let e = (d - flat).min(rc);
    rc - (rc * rc - e * e).max(0.0).sqrt()
}

/// Shape of a cutter from its tip up, as it is dropped onto a [`TopMap`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Cutter {
    /// Flat bottom and a corner arc ([`profile_height`]): end mill (`rc` 0),
    /// bull nose, ball (`rc` = `r`).
    Round { r: f64, rc: f64 },
    /// Cone from a flat tip up to the radius `r`, cylinder above: engraving
    /// point, taper mill.
    Cone { r: f64, cone: crate::cam::heightfield::ConeShape },
}

impl Cutter {
    /// Its largest radius [mm].
    pub fn radius(&self) -> f64 {
        match self {
            Self::Round { r, .. } | Self::Cone { r, .. } => *r,
        }
    }

    /// Height of its surface above the tip at radial distance `d` ≤ radius.
    pub fn height(&self, d: f64) -> f64 {
        match self {
            Self::Round { r, rc } => profile_height(d, *r, *rc),
            Self::Cone { cone, .. } => cone.height_at(d),
        }
    }
}

/// Triangles of the B-Rep file per face, in its face order (world).
pub fn brep_triangles(brep: &Path) -> Option<Vec<Vec<[DVec3; 3]>>> {
    crate::cad::calc_mesh::of_file(brep).ok().map(|m| m.triangles_by_face())
}

impl TopMap {
    /// Map of the B-Rep in `frame`; cells about 0.1 mm (coarser on large
    /// parts, at most ~2000 per side). `None` when it cannot be tessellated.
    pub fn from_brep(brep: &Path, frame: &CutFrame) -> Option<Self> {
        let tris: Vec<[DVec3; 3]> = crate::cad::calc_mesh::of_file(brep).ok()?.triangles(glam::DMat4::IDENTITY).map(|t| t.map(|p| frame.local(p))).collect();
        Self::from_triangles(&tris)
    }

    /// Map of other triangles on the cells of this one (what lies outside
    /// them is left out).
    pub fn same_cells(&self, tris: &[[DVec3; 3]]) -> Self {
        let mut m = Self { z: vec![f64::NEG_INFINITY; self.z.len()], ..*self };
        m.add(tris);
        m
    }

    /// Map of triangles given in the frame's local coordinates.
    pub fn from_triangles(tris: &[[DVec3; 3]]) -> Option<Self> {
        let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        for p in tris.iter().flatten() {
            (x0, y0, x1, y1) = (x0.min(p.x), y0.min(p.y), x1.max(p.x), y1.max(p.y));
        }
        if !(x1 > x0 && y1 > y0) {
            return None;
        }
        let cell = ((x1 - x0).max(y1 - y0) / 2000.0).max(0.1);
        let nx = ((x1 - x0) / cell).ceil() as usize + 1;
        let ny = ((y1 - y0) / cell).ceil() as usize + 1;
        let mut m = Self { x0, y0, cell, nx, ny, z: vec![f64::NEG_INFINITY; nx * ny] };
        m.add(tris);
        Some(m)
    }

    fn add(&mut self, tris: &[[DVec3; 3]]) {
        // Samples over each triangle at most half a cell apart in 3D (walls
        // included): every cell the surface crosses gets its highest point to
        // within half a cell.
        let step = 0.5 * self.cell;
        for [a, b, c] in tris {
            let n = (((*b - *a).length().max((*c - *a).length()).max((*c - *b).length())) / step).ceil().max(1.0) as usize;
            for i in 0..=n {
                // Seconds on a large face: „Abbrechen“ reaches in here too.
                crate::cam::cancel::check();
                for j in 0..=(n - i) {
                    let (u, v) = (i as f64 / n as f64, j as f64 / n as f64);
                    let p = *a + (*b - *a) * u + (*c - *a) * v;
                    self.raise(p.x, p.y, p.z + 0.5 * step);
                }
            }
        }
    }

    /// Local XY extent of the map (x0, y0, x1, y1) and its cell size.
    pub fn extent(&self) -> (f64, f64, f64, f64, f64) {
        (self.x0, self.y0, self.x0 + self.nx as f64 * self.cell, self.y0 + self.ny as f64 * self.cell, self.cell)
    }

    /// Highest point of the part (local Z), `None` for an empty map.
    pub fn top(&self) -> Option<f64> {
        let t = self.z.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        t.is_finite().then_some(t)
    }

    /// Highest part point (local Z) in the cell at the local point.
    pub fn height(&self, x: f64, y: f64) -> Option<f64> {
        self.index(x, y).map(|k| self.z[k]).filter(|z| z.is_finite())
    }

    fn index(&self, x: f64, y: f64) -> Option<usize> {
        let i = ((x - self.x0) / self.cell).floor();
        let j = ((y - self.y0) / self.cell).floor();
        (i >= 0.0 && j >= 0.0 && (i as usize) < self.nx && (j as usize) < self.ny).then(|| j as usize * self.nx + i as usize)
    }

    fn raise(&mut self, x: f64, y: f64, z: f64) {
        if let Some(k) = self.index(x, y) {
            if z > self.z[k] {
                self.z[k] = z;
            }
        }
    }

    /// Tip height (local Z) of a cutter (radius `r`, corner `rc`) dropped on
    /// the part at the local point (`x`, `y`); `None` where nothing of the
    /// part is under it. Each cell counts at its point nearest the axis.
    pub fn drop_cutter(&self, x: f64, y: f64, r: f64, rc: f64) -> Option<f64> {
        self.drop_shape(x, y, &Cutter::Round { r, rc })
    }

    /// [`Self::drop_cutter`] for any [`Cutter`].
    pub fn drop_shape(&self, x: f64, y: f64, cutter: &Cutter) -> Option<f64> {
        self.drop_contact(x, y, cutter).map(|c| c.0)
    }

    /// [`Self::drop_shape`] with the place that holds the cutter up: tip
    /// height, centre of that cell, and its distance from the axis (as it
    /// counts).
    pub fn drop_contact(&self, x: f64, y: f64, cutter: &Cutter) -> Option<(f64, glam::DVec2, f64)> {
        let r = cutter.radius();
        crate::cam::cancel::check();
        let half_diag = self.cell * std::f64::consts::FRAC_1_SQRT_2;
        let reach = r + half_diag;
        let i0 = (((x - reach - self.x0) / self.cell).floor().max(0.0)) as usize;
        let j0 = (((y - reach - self.y0) / self.cell).floor().max(0.0)) as usize;
        let i1 = (((x + reach - self.x0) / self.cell).ceil() as isize).clamp(-1, self.nx as isize - 1);
        let j1 = (((y + reach - self.y0) / self.cell).ceil() as isize).clamp(-1, self.ny as isize - 1);
        if i1 < 0 || j1 < 0 {
            return None;
        }
        let mut best = (f64::NEG_INFINITY, glam::DVec2::ZERO, 0.0);
        for j in j0..=j1 as usize {
            let cy = self.y0 + (j as f64 + 0.5) * self.cell;
            for i in i0..=i1 as usize {
                let z = self.z[j * self.nx + i];
                if z == f64::NEG_INFINITY {
                    continue;
                }
                let cx = self.x0 + (i as f64 + 0.5) * self.cell;
                let d = ((cx - x).plane_len(cy - y) - half_diag).max(0.0);
                if d > r {
                    continue;
                }
                let tip = z - cutter.height(d);
                if tip > best.0 {
                    best = (tip, glam::DVec2::new(cx, cy), d);
                }
            }
        }
        best.0.is_finite().then_some(best)
    }

    /// Middle of the cells a cutter's flat bottom stands on (within `tol`
    /// below its tip `z`) at the local point; `None`: it stands on none.
    pub fn stands_on(&self, x: f64, y: f64, z: f64, cutter: &Cutter, tol: f64) -> Option<glam::DVec2> {
        let half_diag = self.cell * std::f64::consts::FRAC_1_SQRT_2;
        let reach = cutter.radius() + half_diag;
        let from = |v: f64, v0: f64| ((v - reach - v0) / self.cell).floor().max(0.0) as usize;
        let to = |v: f64, v0: f64, n: usize| (((v + reach - v0) / self.cell).ceil().max(0.0) as usize).min(n - 1);
        let (mut sum, mut n) = (glam::DVec2::ZERO, 0);
        for j in from(y, self.y0)..=to(y, self.y0, self.ny) {
            for i in from(x, self.x0)..=to(x, self.x0, self.nx) {
                let c = glam::DVec2::new(self.x0 + (i as f64 + 0.5) * self.cell, self.y0 + (j as f64 + 0.5) * self.cell);
                let d = ((c.x - x).plane_len(c.y - y) - half_diag).max(0.0);
                if d <= cutter.radius() && cutter.height(d) <= 1e-9 && self.z[j * self.nx + i] >= z - tol {
                    sum += c;
                    n += 1;
                }
            }
        }
        (n > 0).then(|| sum / n as f64)
    }

    /// [`Self::penetration`] without the map's own height on slopes: a cell
    /// holds the highest point in it, half a cell uphill of its centre. The
    /// smaller of the two one-sided slopes counts, so a floor beside a wall
    /// keeps its height. Exact to hundredths on smooth faces.
    pub fn reach_in(&self, x: f64, y: f64, tip_z: f64, r: f64, rc: f64, lateral_tol: f64) -> Option<f64> {
        let height = |i: usize, j: usize| {
            let z = self.z[j * self.nx + i];
            let side = |di: isize, dj: isize| {
                let (a, b) = (i as isize + di, j as isize + dj);
                if a < 0 || b < 0 || a >= self.nx as isize || b >= self.ny as isize {
                    return 0.0;
                }
                let n = self.z[b as usize * self.nx + a as usize];
                if n.is_finite() { (n - z).abs() } else { 0.0 }
            };
            let slope = side(-1, 0).min(side(1, 0)) + side(0, -1).min(side(0, 1));
            z - 0.5 * slope - 0.25 * self.cell
        };
        self.penetration_by(x, y, tip_z, r, rc, lateral_tol, height)
    }

    /// How far the part reaches into a cutter (radius `r`, corner `rc`)
    /// whose tip stands at the local point (`x`, `y`, `tip_z`) [mm] along the
    /// axis; `None` where nothing reaches into it. Cells count at their
    /// centre and only within `r − lateral_tol`: beside a steep wall the
    /// profile rises almost vertically, so a cell a tenth too near
    /// ([`Self::drop_cutter`]'s safe side) would read as millimetres deep.
    pub fn penetration(&self, x: f64, y: f64, tip_z: f64, r: f64, rc: f64, lateral_tol: f64) -> Option<f64> {
        self.penetration_by(x, y, tip_z, r, rc, lateral_tol, |i, j| self.z[j * self.nx + i])
    }

    #[allow(clippy::too_many_arguments)]
    fn penetration_by(
        &self,
        x: f64,
        y: f64,
        tip_z: f64,
        r: f64,
        rc: f64,
        lateral_tol: f64,
        height: impl Fn(usize, usize) -> f64,
    ) -> Option<f64> {
        let reach = (r - lateral_tol).max(0.0);
        let i0 = (((x - reach - self.x0) / self.cell).floor().max(0.0)) as usize;
        let j0 = (((y - reach - self.y0) / self.cell).floor().max(0.0)) as usize;
        let i1 = (((x + reach - self.x0) / self.cell).ceil() as isize).clamp(-1, self.nx as isize - 1);
        let j1 = (((y + reach - self.y0) / self.cell).ceil() as isize).clamp(-1, self.ny as isize - 1);
        if i1 < 0 || j1 < 0 {
            return None;
        }
        let mut best = f64::NEG_INFINITY;
        for j in j0..=j1 as usize {
            let cy = self.y0 + (j as f64 + 0.5) * self.cell;
            for i in i0..=i1 as usize {
                let z = self.z[j * self.nx + i];
                if z == f64::NEG_INFINITY {
                    continue;
                }
                let cx = self.x0 + (i as f64 + 0.5) * self.cell;
                let d = (cx - x).plane_len(cy - y);
                if d > reach {
                    continue;
                }
                let foot = tip_z + profile_height(d, r, rc);
                if z > foot {
                    best = best.max(height(i, j) - foot);
                }
            }
        }
        (best > 0.0).then_some(best)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A square plate 10×10 at z 5: a flat cutter beside it stands on it as
    /// soon as it overlaps, not beyond (the plane does not continue).
    /// A block 10×10×6: a ball Ø6 touching its wall low down is not in the
    /// part (the drop from above stands far higher there); 1 mm into the
    /// wall it is.
    #[test]
    fn ball_beside_a_wall_does_not_penetrate() {
        let (lo, hi) = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(10.0, 10.0, 6.0));
        let c = |x: f64, y: f64, z: f64| DVec3::new(x, y, z);
        let quad = |a: DVec3, b: DVec3, cc: DVec3, d: DVec3| [[a, b, cc], [a, cc, d]];
        let mut tris = Vec::new();
        tris.extend(quad(c(lo.x, lo.y, hi.z), c(hi.x, lo.y, hi.z), c(hi.x, hi.y, hi.z), c(lo.x, hi.y, hi.z)));
        tris.extend(quad(c(hi.x, lo.y, lo.z), c(hi.x, hi.y, lo.z), c(hi.x, hi.y, hi.z), c(hi.x, lo.y, hi.z)));
        let m = TopMap::from_triangles(&tris).unwrap();
        // Ball centre 3 off the wall x 10, tip at z 1.
        let drop = m.drop_cutter(13.0, 5.0, 3.0, 3.0).unwrap();
        assert!(drop > 1.5, "the drop stands high beside the wall: {drop}");
        assert_eq!(m.penetration(13.0, 5.0, 1.0, 3.0, 3.0, 0.3), None);
        let p = m.penetration(12.0, 5.0, 1.0, 3.0, 3.0, 0.3).expect("1 mm into the wall");
        assert!(p > 1.0, "{p}");
    }

    #[test]
    fn drop_on_a_plate_stops_at_its_edge() {
        let (a, b, c, d) =
            (DVec3::new(0.0, 0.0, 5.0), DVec3::new(10.0, 0.0, 5.0), DVec3::new(10.0, 10.0, 5.0), DVec3::new(0.0, 10.0, 5.0));
        let m = TopMap::from_triangles(&[[a, b, c], [a, c, d]]).unwrap();
        let on = m.drop_cutter(5.0, 5.0, 3.0, 0.0).unwrap();
        assert!((on - 5.0).abs() < 0.06, "{on}");
        assert!(m.drop_cutter(12.5, 5.0, 3.0, 0.0).is_some(), "overlaps the edge");
        assert!(m.drop_cutter(13.5, 5.0, 3.0, 0.0).is_none(), "beside the plate");
        // A bull nose r1 whose corner reaches 0.5 over the edge sits lower.
        let t = m.drop_cutter(12.5, 5.0, 3.0, 1.0).unwrap();
        let want = 5.0 - profile_height(2.5, 3.0, 1.0);
        assert!((t - want).abs() < 0.1, "{t} vs {want}");
    }

    /// A 25° slope meeting a floor (2026-12-15): a ball touching the slope at
    /// its foot stands R·(1 − cos) below the floor; up the slope, where it
    /// touches nothing but the slope, the map's cells do not read as depth.
    #[test]
    fn the_floor_at_the_foot_of_a_slope_reaches_into_the_ball() {
        let (w, t) = (20.0, 25.0_f64.to_radians());
        let quad = |a: DVec3, b: DVec3, c: DVec3, d: DVec3| [[a, b, c], [a, c, d]];
        let p = DVec3::new;
        let h = w * t.tan();
        let tris: Vec<_> = quad(p(0.0, -w, 0.0), p(w, -w, 0.0), p(w, w, 0.0), p(0.0, w, 0.0))
            .into_iter()
            .chain(quad(p(-w, -w, h), p(0.0, -w, 0.0), p(0.0, w, 0.0), p(-w, w, h)))
            .collect();
        let m = TopMap::from_triangles(&tris).unwrap();
        let r = 5.0;
        // Contact (−s, 0, s·tan t), normal (sin t, 0, cos t).
        let at = |s: f64| m.reach_in(-s + r * t.sin(), 0.0, s * t.tan() + r * t.cos() - r, r, r, 0.3).unwrap_or(0.0);
        let want = r * (1.0 - t.cos());
        assert!((at(0.0) - want).abs() < 0.03, "{} at the foot, want {want}", at(0.0));
        assert!(at(8.0) < 0.03, "{} up the slope", at(8.0));
    }
}

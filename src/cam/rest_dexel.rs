//! M42 — Z-dexels: continuous material intervals along one vertical ray per
//! RestVolume3D column (through the cell centres, the same XY where cells are
//! classified).
//!
//! `RestVolume3D.occupied[]` stays the only productive material authority. The
//! dexels refine the *display* in Z (floors / tops to ≈ µm instead of a cell
//! height) and carry one fail-safe invariant: wherever `occupied[]` says
//! material, the dexel of that column contains the cell centre — the display
//! never shows less material than the authority.
//!
//! Every carve primitive is convex (finite cylinder, sphere, ball-nose pieces),
//! so its intersection with a vertical ray is one closed interval, solved
//! analytically below (same inclusive predicates as the cell classification).
//! Dexel technique: Van Hook 1986; own implementation, no code taken over.

use glam::DVec3;

/// Material intervals `[z_lo, z_hi]` (mm, world Z) of one column, sorted,
/// disjoint, non-empty.
pub type Column = Vec<[f64; 2]>;

/// `[z0, z1]` overlaps material of `col` with positive length.
pub fn overlaps(col: &Column, z0: f64, z1: f64) -> bool {
    col.iter().any(|&[a, b]| b > z0 && a < z1)
}

/// Remove `[z0, z1]` from `col` (in place; allocates only to split an interval).
pub fn subtract(col: &mut Column, z0: f64, z1: f64) {
    if z1 < z0 {
        return;
    }
    let mut i = 0;
    while i < col.len() {
        let [a, b] = col[i];
        if b <= z0 || a >= z1 {
            i += 1;
        } else if a < z0 && b > z1 {
            col[i] = [a, z0];
            col.insert(i + 1, [z1, b]);
            return;
        } else if a < z0 {
            col[i][1] = z0;
            i += 1;
        } else if b > z1 {
            col[i][0] = z1;
            i += 1;
        } else {
            col.remove(i);
        }
    }
}

/// Add `[z0, z1]` to `col` (merging overlaps).
pub fn add(col: &mut Column, z0: f64, z1: f64) {
    if z1 < z0 {
        return;
    }
    let mut lo = z0;
    let mut hi = z1;
    let mut out: Column = Vec::with_capacity(col.len() + 1);
    let mut placed = false;
    for &[a, b] in col.iter() {
        if b < lo {
            out.push([a, b]);
        } else if a > hi {
            if !placed {
                out.push([lo, hi]);
                placed = true;
            }
            out.push([a, b]);
        } else {
            lo = lo.min(a);
            hi = hi.max(b);
        }
    }
    if !placed {
        out.push([lo, hi]);
    }
    *col = out;
}

/// `z` lies in material of `col` (closed intervals).
pub fn contains(col: &Column, z: f64) -> bool {
    col.iter().any(|&[a, b]| z >= a && z <= b)
}

/// Intersection of two closed intervals.
fn meet(a: Option<(f64, f64)>, b: Option<(f64, f64)>) -> Option<(f64, f64)> {
    let (a0, a1) = a?;
    let (b0, b1) = b?;
    let lo = a0.max(b0);
    let hi = a1.min(b1);
    (lo <= hi).then_some((lo, hi))
}

/// `{ z : k0 + k1·z ≤ 0 }` (all / none when `k1` ≈ 0).
fn half_line(k0: f64, k1: f64) -> Option<(f64, f64)> {
    if k1.abs() < 1e-12 {
        return (k0 <= 0.0).then_some((f64::NEG_INFINITY, f64::INFINITY));
    }
    let z = -k0 / k1;
    if k1 > 0.0 {
        Some((f64::NEG_INFINITY, z))
    } else {
        Some((z, f64::INFINITY))
    }
}

/// The point (px, py) lies within √r2 of the parallelogram spanned by `e1`
/// and `e2` from the origin (xy): the footprint of a swept cylinder's axis
/// grown by its radius holds its whole footprint (the disc projects inside).
#[inline]
fn near_parallelogram_xy(px: f64, py: f64, e1: (f64, f64), e2: (f64, f64), r2: f64) -> bool {
    let det = e1.0 * e2.1 - e1.1 * e2.0;
    if det.abs() > 1e-12 {
        let u = (px * e2.1 - py * e2.0) / det;
        let v = (e1.0 * py - e1.1 * px) / det;
        if (0.0..=1.0).contains(&u) && (0.0..=1.0).contains(&v) {
            return true;
        }
    }
    let seg = |ax: f64, ay: f64, dx: f64, dy: f64| {
        let (qx, qy) = (px - ax, py - ay);
        let dd = dx * dx + dy * dy;
        let t = if dd > 1e-24 { ((qx * dx + qy * dy) / dd).clamp(0.0, 1.0) } else { 0.0 };
        let (ex, ey) = (qx - t * dx, qy - t * dy);
        ex * ex + ey * ey
    };
    let r2 = r2 * (1.0 + 1e-9) + 1e-12;
    seg(0.0, 0.0, e1.0, e1.1) <= r2
        || seg(0.0, 0.0, e2.0, e2.1) <= r2
        || seg(e1.0, e1.1, e2.0, e2.1) <= r2
        || seg(e2.0, e2.1, e1.0, e1.1) <= r2
}

/// The volume a finite cylinder (radius √r2, from its tip `pa` `len` along
/// the unit `axis`) sweeps while the tip moves by `s`, prepared for many
/// vertical rays ([`SweptCylinder::interval`]).
///
/// On a ray (cx, cy, z) the points are (z, t), t ∈ [0, 1] the motion: the
/// radial distance R(z, t) = a + z·b − t·v (a from the ray, b and v fixed)
/// within √r2, the height h(z, t) within [0, len]. The set is convex (a
/// cylinder swept along a segment), so its z-range is the interval; its
/// extremes lie on the radial ellipse's own extremes, where the ellipse
/// meets a bounding line (t = 0, t = 1, h = 0, h = len) or where two lines
/// meet. Everything but a and h's offset is fixed per motion.
pub struct SweptCylinder {
    pa: DVec3,
    s: DVec3,
    axis: DVec3,
    len: f64,
    r2: f64,
    e1: (f64, f64),
    e2: (f64, f64),
    ea: f64,
    sa: f64,
    b: DVec3,
    v: DVec3,
    /// Ellipse extremes: ∂f/∂t = 0 ⇒ t = (a·v + z·b·v)/|v|² (vv > 0).
    vv: f64,
    bb: f64,
    bv: f64,
}

impl SweptCylinder {
    pub fn new(pa: DVec3, s: DVec3, axis: DVec3, len: f64, r2: f64) -> Self {
        let perp = |w: DVec3| w - axis * w.dot(axis);
        let (b, v) = (perp(DVec3::Z), perp(s));
        Self {
            pa,
            s,
            axis,
            len,
            r2,
            e1: (s.x, s.y),
            e2: (axis.x * len, axis.y * len),
            ea: axis.z,
            sa: s.dot(axis),
            b,
            v,
            vv: v.dot(v),
            bb: b.dot(b),
            bv: b.dot(v),
        }
    }

    /// The z-interval of the vertical ray at (cx, cy) in the swept volume.
    pub fn interval(&self, cx: f64, cy: f64) -> Option<(f64, f64)> {
        const EPS: f64 = 1e-9;
        let (px, py) = (cx - self.pa.x, cy - self.pa.y);
        if !near_parallelogram_xy(px, py, self.e1, self.e2, self.r2) {
            return None;
        }
        let (axis, len, r2, ea, sa, b, v) = (self.axis, self.len, self.r2, self.ea, self.sa, self.b, self.v);
        let d0 = DVec3::new(px, py, -self.pa.z);
        let d0a = d0.dot(axis);
        let a = d0 - axis * d0a;
        let f = |z: f64, t: f64| (a + b * z - v * t).length_squared();
        let tol = EPS * (1.0 + len);
        let r2t = r2 * (1.0 + 1e-9) + 1e-12;
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        let ok = |z: f64, t: f64| {
            if !(z.is_finite() && t.is_finite()) || t < -EPS || t > 1.0 + EPS {
                return false;
            }
            let h = d0a + z * ea - t * sa;
            h >= -tol && h <= len + tol && f(z, t) <= r2t
        };
        macro_rules! take {
            ($z:expr, $t:expr) => {{
                let (z, t) = ($z, $t);
                if ok(z, t) {
                    lo = lo.min(z);
                    hi = hi.max(z);
                }
            }};
        }
        // Boundary pieces t = 0 and t = 1: the plain cylinder there (its
        // whole slice, so also every corner on those lines).
        for t in [0.0, 1.0] {
            let tip = self.pa + self.s * t;
            if let Some((l, h)) = cylinder_interval(cx, cy, tip, tip + axis * len, r2) {
                lo = lo.min(l);
                hi = hi.max(h);
            }
        }
        // Cap lines h = 0 and h = len: z is linear in t along them, so their
        // extremes lie at their ends — t = 0 / 1 (above) or where they meet
        // the radial ellipse.
        for hv in [0.0, len] {
            let ((pz, pt), (dz, dt)) = if ea.abs() > EPS {
                (((hv - d0a) / ea, 0.0), (sa / ea, 1.0))
            } else if sa.abs() > EPS {
                // Horizontal axis: the cap is a slice at one t.
                let t = (d0a - hv) / sa;
                if (0.0..=1.0).contains(&t) {
                    let tip = self.pa + self.s * t;
                    if let Some((l, h)) = cylinder_interval(cx, cy, tip, tip + axis * len, r2) {
                        lo = lo.min(l);
                        hi = hi.max(h);
                    }
                }
                continue;
            } else {
                continue;
            };
            let w0 = a + b * pz - v * pt;
            let w1 = b * dz - v * dt;
            let (qa, qb, qc) = (w1.length_squared(), 2.0 * w0.dot(w1), w0.length_squared() - r2);
            if qa < 1e-18 {
                continue;
            }
            let d = qb * qb - 4.0 * qa * qc;
            if d < 0.0 {
                continue;
            }
            let sq = d.sqrt();
            for l in [(-qb - sq) / (2.0 * qa), (-qb + sq) / (2.0 * qa)] {
                take!(pz + l * dz, pt + l * dt);
            }
        }
        // The ellipse's own extremes in z.
        let (bb, vv, bv) = (self.bb, self.vv, self.bv);
        let (aa, ab, av) = (a.dot(a), a.dot(b), a.dot(v));
        if vv > 1e-18 {
            // f(z, t(z)) = |a + z b|² − (a·v + z b·v)²/|v|² = r2.
            let (qa, qb, qc) = (bb - bv * bv / vv, 2.0 * (ab - av * bv / vv), aa - av * av / vv - r2);
            if qa > 1e-18 {
                let d = qb * qb - 4.0 * qa * qc;
                if d >= 0.0 {
                    let sq = d.sqrt();
                    for z in [(-qb - sq) / (2.0 * qa), (-qb + sq) / (2.0 * qa)] {
                        take!(z, (av + z * bv) / vv);
                    }
                }
            }
        } else if bb > 1e-18 {
            // No motion across the axis: f depends on z alone.
            let d = ab * ab - bb * (aa - r2);
            if d >= 0.0 {
                let sq = d.sqrt();
                for z in [(-ab - sq) / bb, (-ab + sq) / bb] {
                    take!(z, 0.0);
                    take!(z, 1.0);
                    if sa.abs() > EPS {
                        take!(z, (d0a + z * ea) / sa);
                        take!(z, (d0a + z * ea - len) / sa);
                    }
                }
            }
        }
        (lo <= hi).then_some((lo, hi))
    }
}

/// One-off [`SweptCylinder::interval`] (tests, single rays).
#[cfg(test)]
pub fn swept_cylinder_interval(cx: f64, cy: f64, pa: DVec3, s: DVec3, axis: DVec3, len: f64, r2: f64) -> Option<(f64, f64)> {
    SweptCylinder::new(pa, s, axis, len, r2).interval(cx, cy)
}

/// Vertical ray (cx, cy, z) ∩ ball(centre, √r2).
pub fn sphere_interval(cx: f64, cy: f64, centre: DVec3, r2: f64) -> Option<(f64, f64)> {
    let h2 = (cx - centre.x).powi(2) + (cy - centre.y).powi(2);
    if h2 > r2 {
        return None;
    }
    let dz = (r2 - h2).sqrt();
    Some((centre.z - dz, centre.z + dz))
}

/// Vertical ray ∩ finite cylinder a→b of radius √r2 (no end caps), the same
/// solid as `point_in_finite_cylinder` (projection parameter t ∈ [0, 1],
/// radial distance² ≤ r2).
pub fn cylinder_interval(cx: f64, cy: f64, a: DVec3, b: DVec3, r2: f64) -> Option<(f64, f64)> {
    let u = b - a;
    let l2 = u.length_squared();
    if l2 < 1e-24 {
        return sphere_interval(cx, cy, a, r2);
    }
    // p(z) - a = d0 + z·ez
    let d0 = DVec3::new(cx - a.x, cy - a.y, -a.z);
    let du = d0.dot(u);
    // t(z) = (du + z·uz) / l2 ∈ [0, 1]  ⇔  -(du + z uz) ≤ 0  and  du + z uz - l2 ≤ 0
    let t_range = meet(half_line(-du, -u.z), half_line(du - l2, u.z));
    // radial²(z) = d0x² + d0y² + (z - az)² - (du + z uz)² / l2 ≤ r2
    let qa = 1.0 - u.z * u.z / l2;
    let qb = -2.0 * a.z - 2.0 * du * u.z / l2;
    let qc = d0.x * d0.x + d0.y * d0.y + a.z * a.z - du * du / l2 - r2;
    let radial = if qa < 1e-12 {
        // Axis (nearly) vertical: radial distance constant along the ray.
        let horiz = d0.x * d0.x + d0.y * d0.y;
        let along = if l2 > 0.0 {
            (d0.x * u.x + d0.y * u.y).powi(2) / l2
        } else {
            0.0
        };
        (horiz - along <= r2).then_some((f64::NEG_INFINITY, f64::INFINITY))
    } else {
        let disc = qb * qb - 4.0 * qa * qc;
        if disc < 0.0 {
            None
        } else {
            let s = disc.sqrt();
            Some(((-qb - s) / (2.0 * qa), (-qb + s) / (2.0 * qa)))
        }
    };
    meet(t_range, radial)
}

/// Vertical ray ∩ frustum about the unit `axis` from `tip`: height
/// `h0 ≤ h ≤ h1`, radius `r0 + k·(h − h0)` (≥ 0 there).
fn frustum_interval(d0: DVec3, axis: DVec3, (h0, h1, r0, k): (f64, f64, f64, f64)) -> Option<(f64, f64)> {
    // d(z) = d0 + z·ez, height d0a + z·ez·axis.
    let ha = d0.dot(axis) - h0;
    let slab = meet(half_line(-ha, -axis.z), half_line(ha - (h1 - h0), axis.z))?;
    // |d|² − (ha + h0 + z·az)² − (r0 + k·(ha + z·az))² ≤ 0
    let (az, h, r) = (axis.z, ha + h0, r0 + k * ha);
    let qa = 1.0 - az * az * (1.0 + k * k);
    let qb = d0.z - h * az - k * az * r; // half the linear term
    let qc = d0.length_squared() - h * h - r * r;
    if qa.abs() < 1e-12 {
        return meet(Some(slab), half_line(qc, 2.0 * qb));
    }
    let disc = qb * qb - qa * qc;
    if disc < 0.0 {
        return (qa < 0.0).then_some(slab);
    }
    // Roots without cancellation (qa may be small near the cone's own slope).
    let q = -(qb + disc.sqrt().copysign(qb));
    let (z1, z2) = (q / qa, if q.abs() > 1e-300 { qc / q } else { 0.0 });
    let (lo, hi) = (z1.min(z2), z1.max(z2));
    if qa > 0.0 {
        return meet(Some(slab), Some((lo, hi)));
    }
    // Outside the roots; within the slab the body is convex: one side only.
    let side = |iv| meet(Some(slab), Some(iv));
    match (side((f64::NEG_INFINITY, lo)), side((hi, f64::INFINITY))) {
        (Some(a), Some(b)) => Some(if a.1 - a.0 >= b.1 - b.0 { a } else { b }),
        (a, b) => a.or(b),
    }
}

/// Convex tool body turned about its axis (V-bit, bull nose) as a stack of
/// frusta, for tools standing at a slant to the display rays.
pub struct TurnedBody {
    /// Height from … to, radius at the lower height, slope.
    pieces: Vec<(f64, f64, f64, f64)>,
}

impl TurnedBody {
    /// Frusta through the (height, radius) `profile`, from the tip upwards.
    fn from_profile(profile: &[(f64, f64)]) -> Self {
        let pieces = profile
            .windows(2)
            .filter(|w| w[1].0 - w[0].0 > 1e-9)
            .map(|w| (w[0].0, w[1].0, w[0].1, (w[1].1 - w[0].1) / (w[1].0 - w[0].0)))
            .collect();
        Self { pieces }
    }

    /// Flat end.
    pub fn cylinder(radius: f64, flute_len: f64) -> Self {
        Self::from_profile(&[(0.0, radius), (flute_len, radius)])
    }

    /// Radius at the height `h` over the tip (its top's beyond it).
    pub fn radius_at(&self, h: f64) -> f64 {
        self.pieces
            .iter()
            .rev()
            .find(|p| h >= p.0)
            .or(self.pieces.first())
            .map_or(0.0, |p| p.2 + p.3 * (h.clamp(p.0, p.1) - p.0))
    }

    /// The body of `point_in_cone`.
    pub fn cone(radius: f64, pad: f64, cone: crate::cam::heightfield::ConeShape, flute_len: f64) -> Self {
        let hc = cone.height_at(radius).min(flute_len);
        Self::from_profile(&[
            (0.0, cone.radius_at(0.0, radius) + pad),
            (hc, cone.radius_at(hc, radius) + pad),
            (flute_len, cone.radius_at(flute_len, radius) + pad),
        ])
    }

    /// The body of `point_in_cone` in convex parts: a centre drill's pilot and
    /// its cone each for itself (between them it is no convex body).
    pub fn cones(radius: f64, pad: f64, cone: crate::cam::heightfield::ConeShape, flute_len: f64) -> Vec<Self> {
        let Some(p) = cone.pilot.filter(|p| p.length < flute_len) else {
            return vec![Self::cone(radius, pad, cone, flute_len)];
        };
        let at = |h: f64| (h, cone.radius_at(h, radius) + pad);
        let top = cone.height_at(radius).min(flute_len);
        vec![
            Self::from_profile(&[at(0.0), at(p.point_height().min(p.length)), at(p.length)]),
            Self::from_profile(&[at(p.length), at(top), at(flute_len)]),
        ]
    }

    /// The body of `point_in_torus`, its corner as chords inside the quarter
    /// circle (at most 0.5 % of the corner radius short of it).
    pub fn torus(radius: f64, pad: f64, torus: crate::cam::heightfield::TorusShape, flute_len: f64) -> Self {
        const CHORDS: usize = 8;
        let r = torus.corner_r.min(radius);
        let mut profile: Vec<(f64, f64)> = (0..=CHORDS)
            .map(|i| r * (1.0 - (std::f64::consts::FRAC_PI_2 * i as f64 / CHORDS as f64).cos()))
            .filter(|h| *h < flute_len)
            .map(|h| (h, torus.radius_at(h, radius) + pad))
            .collect();
        profile.push((flute_len, torus.radius_at(flute_len, radius) + pad));
        Self::from_profile(&profile)
    }

    /// The vertical ray (cx, cy) in the body with its tip at `tip`.
    pub fn interval(&self, cx: f64, cy: f64, tip: DVec3, axis: DVec3) -> Option<(f64, f64)> {
        let d0 = DVec3::new(cx - tip.x, cy - tip.y, -tip.z);
        self.pieces.iter().filter_map(|p| frustum_interval(d0, axis, *p)).reduce(|a, b| (a.0.min(b.0), a.1.max(b.1)))
    }

    /// The same while the tip moves by `s` from `pa`, at `n + 1` places. The
    /// swept body is convex, so the span over them lies within it.
    pub fn swept_interval(&self, cx: f64, cy: f64, pa: DVec3, s: DVec3, axis: DVec3, n: usize) -> Option<(f64, f64)> {
        let n = n.max(1);
        (0..=n)
            .filter_map(|i| self.interval(cx, cy, pa + s * (i as f64 / n as f64), axis))
            .reduce(|a, b| (a.0.min(b.0), a.1.max(b.1)))
    }
}

/// Ball-nose pieces along the ray, matching `point_in_ball_nose`: southern
/// hemisphere (d·axis ≤ 1e-12 from the centre) and the flute cylinder
/// centre → centre + axis·(flute − R). Up to two intervals (subtracted one by one).
pub fn ball_nose_intervals(
    cx: f64,
    cy: f64,
    tip: DVec3,
    axis: DVec3,
    radius: f64,
    r2: f64,
    flute_len: f64,
) -> [Option<(f64, f64)>; 2] {
    let centre = tip + axis * radius;
    // (p - centre)·axis ≤ 1e-12 with p = (cx, cy, z)
    let k0 = (cx - centre.x) * axis.x + (cy - centre.y) * axis.y - centre.z * axis.z - 1e-12;
    let hemi = meet(sphere_interval(cx, cy, centre, r2), half_line(k0, axis.z));
    let h = (flute_len - radius).max(0.0);
    let flute = if h > 0.0 {
        cylinder_interval(cx, cy, centre, centre + axis * h, r2)
    } else {
        None
    };
    [hemi, flute]
}

/// M44: parameters `t ∈ [0, 1]` where the vertical axis of a tool moving
/// a → b (tips) passes within √r2 of the ray (cx, cy), seen from above.
pub fn sweep_t_range(cx: f64, cy: f64, a: DVec3, b: DVec3, r2: f64) -> Option<(f64, f64)> {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let (qx, qy) = (cx - a.x, cy - a.y);
    let dd = dx * dx + dy * dy;
    let qq = qx * qx + qy * qy;
    if dd < 1e-18 {
        return (qq <= r2).then_some((0.0, 1.0));
    }
    // dd·t² − 2(d·q)t + qq − r2 ≤ 0
    let dq = dx * qx + dy * qy;
    let disc = dq * dq - dd * (qq - r2);
    if disc < 0.0 {
        return None;
    }
    let s = disc.sqrt();
    let t0 = ((dq - s) / dd).max(0.0);
    let t1 = ((dq + s) / dd).min(1.0);
    (t0 <= t1).then_some((t0, t1))
}

/// M44: x-range of the 2D stadium (segment a → b in XY ⊕ disk of radius `r`)
/// on the row `y` (a convex shape: one interval), with a small margin.
pub fn stadium_row_x(y: f64, a: DVec3, b: DVec3, r: f64) -> Option<(f64, f64)> {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    let mut take = |x0: f64, x1: f64| {
        lo = lo.min(x0);
        hi = hi.max(x1);
    };
    for p in [a, b] {
        let dy = y - p.y;
        let rem = r * r - dy * dy;
        if rem >= 0.0 {
            let d = rem.sqrt();
            take(p.x - d, p.x + d);
        }
    }
    // Band: points p(t) + n·s with |s| ≤ r (n ⟂ segment); the band ∩ row is
    // spanned by the row's crossings of the two offset lines (t ∈ [0, 1]).
    let (ux, uy) = (b.x - a.x, b.y - a.y);
    let len = (ux * ux + uy * uy).sqrt();
    if len > 1e-12 {
        let (nx, ny) = (-uy / len * r, ux / len * r);
        for sgn in [-1.0, 1.0] {
            let (ox, oy) = (a.x + nx * sgn, a.y + ny * sgn);
            if uy.abs() > 1e-12 {
                let t = (y - oy) / uy;
                if (0.0..=1.0).contains(&t) {
                    let x = ox + ux * t;
                    take(x, x);
                }
            } else if (y - oy).abs() <= 1e-12 {
                take(ox.min(ox + ux), ox.max(ox + ux));
            }
        }
        // Row strictly inside the band (between the offset lines): the band
        // spans from one offset line to the other — covered by the end disks
        // and line crossings above for a convex hull, except a horizontal
        // segment whose band rows cross no offset line.
        if uy.abs() <= 1e-12 && (y - a.y).abs() <= r {
            take(a.x.min(b.x), a.x.max(b.x));
        }
    }
    (lo <= hi).then_some((lo - 1e-9, hi + 1e-9))
}

/// M44: ray ∩ volume swept by a flat end mill (vertical axis, tip a → b,
/// radius √r2, flute length `flute`): exact (tip height is linear in t).
pub fn flat_sweep_interval(
    cx: f64,
    cy: f64,
    a: DVec3,
    b: DVec3,
    r2: f64,
    flute: f64,
) -> Option<(f64, f64)> {
    let (t0, t1) = sweep_t_range(cx, cy, a, b, r2)?;
    let z0 = a.z + (b.z - a.z) * t0;
    let z1 = a.z + (b.z - a.z) * t1;
    Some((z0.min(z1), z0.max(z1) + flute))
}

/// M44: ray ∩ volume swept by a ball-nose mill (vertical axis, tip a → b,
/// radius R = √r2 classification radius `r2`, ball radius `radius`, flute
/// length `flute ≥ 2·radius` so the flute cylinder covers the upper half
/// ball). Swept ball = capsule; swept flute as for the flat end mill.
pub fn ball_sweep_interval(
    cx: f64,
    cy: f64,
    a: DVec3,
    b: DVec3,
    radius: f64,
    r2: f64,
    flute: f64,
) -> Option<(f64, f64)> {
    let ca = a + DVec3::Z * radius;
    let cb = b + DVec3::Z * radius;
    let (t0, t1) = sweep_t_range(cx, cy, ca, cb, r2)?;
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for iv in [
        cylinder_interval(cx, cy, ca, cb, r2),
        sphere_interval(cx, cy, ca, r2),
        sphere_interval(cx, cy, cb, r2),
    ]
    .into_iter()
    .flatten()
    {
        lo = lo.min(iv.0);
        hi = hi.max(iv.1);
    }
    let h = (flute - radius).max(0.0);
    let z0 = ca.z + (cb.z - ca.z) * t0;
    let z1 = ca.z + (cb.z - ca.z) * t1;
    lo = lo.min(z0.min(z1));
    hi = hi.max(z0.max(z1) + h);
    (lo <= hi).then_some((lo, hi))
}

/// Remove `[z0, z1]` from `col` while keeping the fail-safe invariant: every
/// `kept` cell-centre height (cells the authority still marks as material)
/// stays inside the dexel. A centre inside the removal interval moves the
/// nearer interval end onto it. Returns the largest such shift [mm]
/// (numerical disagreement with the cell classification; ≈ 0).
pub fn subtract_keeping(col: &mut Column, z0: f64, z1: f64, kept: &[f64]) -> f64 {
    let mut lo = z0;
    let mut hi = z1;
    let mut shift = 0.0_f64;
    for &zc in kept {
        if zc < lo || zc > hi {
            continue;
        }
        let (dl, dh) = (zc - lo, hi - zc);
        if dl <= dh {
            shift = shift.max(dl);
            lo = zc + f64::EPSILON * zc.abs().max(1.0);
        } else {
            shift = shift.max(dh);
            hi = zc - f64::EPSILON * zc.abs().max(1.0);
        }
        if lo > hi {
            return shift;
        }
    }
    subtract(col, lo, hi);
    shift
}

#[cfg(test)]
mod tests {

    /// The swept interval equals the hull of the cylinder's intervals over
    /// densely sampled tip positions (convex sweep), and with no motion the
    /// plain cylinder interval.
    #[test]
    fn swept_cylinder_interval_matches_dense_samples() {
        use glam::DVec3 as V;
        let tilt = |deg: f64, az: f64| {
            let (t, a) = (deg.to_radians(), az.to_radians());
            V::new(t.sin() * a.cos(), t.sin() * a.sin(), t.cos())
        };
        let cases = [
            (V::new(0.0, 0.0, 0.0), V::new(10.0, 2.0, 0.0), tilt(20.0, 0.0)),
            (V::new(0.0, 0.0, 0.0), V::new(0.0, 8.0, -3.0), tilt(20.0, 0.0)),
            (V::new(0.0, 0.0, 0.0), tilt(20.0, 0.0) * 6.0, tilt(20.0, 0.0)),
            (V::new(1.0, -2.0, 3.0), V::new(-7.0, -4.0, 5.0), tilt(35.0, 120.0)),
            (V::new(0.0, 0.0, 0.0), V::new(6.0, 0.0, 0.0), tilt(90.0, 0.0)),
            (V::new(0.0, 0.0, 0.0), V::new(0.0, 0.0, 0.0), tilt(20.0, 45.0)),
        ];
        let (len, r) = (15.0, 4.0);
        let mut checked = 0;
        for (pa, s, axis) in cases {
            for ix in -24..=24 {
                for iy in -24..=24 {
                    let (x, y) = (ix as f64 * 0.5, iy as f64 * 0.5);
                    let got = swept_cylinder_interval(x, y, pa, s, axis, len, r * r);
                    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
                    for k in 0..=4000 {
                        let a = pa + s * (k as f64 / 4000.0);
                        if let Some((l, h)) = cylinder_interval(x, y, a, a + axis * len, r * r) {
                            lo = lo.min(l);
                            hi = hi.max(h);
                        }
                    }
                    match got {
                        // A grazing touch (zero length) may fall either way.
                        None => assert!(lo > hi || hi - lo < 1e-4, "({x},{y}) {pa:?} {s:?}: missed [{lo}, {hi}]"),
                        Some((gl, gh)) => {
                            checked += 1;
                            // Samples sit inside the true sweep (a hair short);
                            // a grazing touch between two samples is missed.
                            if lo > hi {
                                assert!(gh - gl < 0.05, "({x},{y}) {pa:?} {s:?}: spurious [{gl}, {gh}]");
                                continue;
                            }
                            assert!(gl <= lo + 1e-6 && gh >= hi - 1e-6, "({x},{y}): [{gl}, {gh}] vs [{lo}, {hi}]");
                            assert!(lo - gl < 0.02 && gh - hi < 0.02, "({x},{y}) {pa:?} {s:?}: [{gl}, {gh}] vs [{lo}, {hi}]");
                        }
                    }
                }
            }
        }
        assert!(checked > 1000, "{checked}");
    }
    use super::*;
    use glam::dvec3;

    #[test]
    fn m42_interval_algebra() {
        let mut c: Column = vec![[0.0, 10.0]];
        subtract(&mut c, 4.0, 6.0);
        assert_eq!(c, vec![[0.0, 4.0], [6.0, 10.0]]);
        subtract(&mut c, -1.0, 1.0);
        assert_eq!(c, vec![[1.0, 4.0], [6.0, 10.0]]);
        add(&mut c, 3.0, 7.0);
        assert_eq!(c, vec![[1.0, 10.0]]);
        assert!(contains(&c, 5.0) && !contains(&c, 0.5));
    }

    #[test]
    fn m42_vertical_cylinder_interval() {
        // Flat end mill tip at z=24.4, axis +Z, flute 20, R 5: ray at 3 mm off axis.
        let a = dvec3(0.0, 0.0, 24.4);
        let iv = cylinder_interval(3.0, 0.0, a, a + DVec3::Z * 20.0, 25.0).unwrap();
        assert!((iv.0 - 24.4).abs() < 1e-12 && (iv.1 - 44.4).abs() < 1e-12);
        assert!(cylinder_interval(5.01, 0.0, a, a + DVec3::Z * 20.0, 25.0).is_none());
    }

    #[test]
    fn m42_tilted_cylinder_matches_predicate() {
        let a = dvec3(1.0, 2.0, 3.0);
        let axis = dvec3(0.3, -0.2, 0.9).normalize();
        let b = a + axis * 12.0;
        let r2 = 4.0;
        let inside = |p: DVec3| {
            let u = b - a;
            let t = (p - a).dot(u) / u.length_squared();
            (0.0..=1.0).contains(&t) && (p - (a + u * t)).length_squared() <= r2
        };
        for (cx, cy) in [(1.0, 2.0), (2.5, 1.0), (3.0, 0.5), (0.0, 3.5)] {
            let iv = cylinder_interval(cx, cy, a, b, r2);
            for k in 0..400 {
                let z = -5.0 + k as f64 * 0.05;
                let want = inside(dvec3(cx, cy, z));
                if iv.is_some_and(|(z0, z1)| (z - z0).abs() < 1e-6 || (z - z1).abs() < 1e-6) {
                    continue;
                }
                let got = iv.is_some_and(|(z0, z1)| z >= z0 && z <= z1);
                assert_eq!(want, got, "({cx},{cy},{z}) iv={iv:?}");
            }
        }
    }

    #[test]
    fn m42_ball_nose_matches_predicate() {
        let tip = dvec3(0.0, 0.0, 10.0);
        let axis = dvec3(0.2, 0.1, 1.0).normalize();
        let (r, flute) = (3.0, 15.0);
        for (cx, cy) in [(0.0, 0.0), (1.5, 0.5), (2.9, 0.0), (0.5, 2.0)] {
            let ivs = ball_nose_intervals(cx, cy, tip, axis, r, r * r, flute);
            for k in 0..600 {
                let z = 5.0 + k as f64 * 0.05;
                let p = dvec3(cx, cy, z);
                let want =
                    crate::cam::rest_volume3d::point_in_ball_nose(p, tip, axis, r, r * r, flute);
                // Points within 1e-6 of a boundary are rounding-dependent.
                if ivs
                    .iter()
                    .flatten()
                    .any(|&(z0, z1)| (z - z0).abs() < 1e-6 || (z - z1).abs() < 1e-6)
                {
                    continue;
                }
                let got = ivs.iter().flatten().any(|&(z0, z1)| z >= z0 && z <= z1);
                assert_eq!(want, got, "({cx},{cy},{z})");
            }
        }
    }

    #[test]
    fn turned_bodies_match_their_predicates() {
        use crate::cam::heightfield::{ConeShape, TorusShape};
        use crate::cam::rest_volume3d::{point_in_cone, point_in_torus};
        let tip = dvec3(0.3, -0.2, 4.0);
        let (r, flute) = (3.0, 9.0);
        let torus = TorusShape { corner_r: 1.0 };
        let slants = [(0.0, 0.0), (0.006, 0.0), (0.3, -0.2), (1.0, 0.0), (0.0, 5.0)];
        let axes = slants.iter().flat_map(|&(x, y)| [dvec3(x, y, 1.0), dvec3(x, y, -1.0)]);
        for axis in axes.chain([dvec3(1.0, 0.0, 0.0), dvec3(0.6, -0.8, 0.0)]) {
            let axis = axis.normalize();
            // 90° (a slant of 45° runs along its flank), 30° and 150° points.
            for tan_half in [1.0, 0.268, 3.732] {
                let cone = ConeShape { pilot: None, tan_half, tip_r: 0.05 };
                check(&TurnedBody::cone(r, 0.0, cone, flute), tip, axis, 1e-6, |p| point_in_cone(p, tip, axis, r, 0.0, cone, flute));
            }
            // A centre drill: pilot and cone, each convex.
            let pilot = crate::cam::tool::CentreForm { diameter: 2.0, length: 2.6 };
            let cone = ConeShape { pilot: Some(pilot), tan_half: 30f64.to_radians().tan(), tip_r: 0.0 };
            let parts = TurnedBody::cones(r, 0.0, cone, flute);
            assert_eq!(parts.len(), 2);
            for (k, part) in parts.iter().enumerate() {
                check(part, tip, axis, 1e-6, |p| point_in_cone(p, tip, axis, r, 0.0, cone, flute) && ((p - tip).dot(axis) <= 2.6) == (k == 0));
            }
            check(&TurnedBody::torus(r, 0.0, torus, flute), tip, axis, 0.03, |p| point_in_torus(p, tip, axis, r, 0.0, torus, flute));
        }
        // Points nearer than `tol` to the body's surface are left out.
        fn check(body: &TurnedBody, tip: DVec3, axis: DVec3, tol: f64, inside: impl Fn(DVec3) -> bool) {
            let mut hits = 0;
            for i in -24..=24 {
                for j in -24..=24 {
                    let (cx, cy) = (tip.x + 0.41 * i as f64, tip.y + 0.41 * j as f64);
                    let iv = body.interval(cx, cy, tip, axis);
                    for k in 0..240 {
                        let p = dvec3(cx, cy, tip.z - 12.0 + 0.1 * k as f64 + 0.013);
                        let want = inside(p);
                        let near = [DVec3::X, DVec3::Y, DVec3::Z].iter().any(|e| inside(p + *e * tol) != want || inside(p - *e * tol) != want);
                        if near {
                            continue;
                        }
                        hits += want as usize;
                        let got = iv.is_some_and(|(a, b)| p.z >= a && p.z <= b);
                        assert_eq!(got, want, "axis {axis}, {p}: {iv:?}");
                    }
                }
            }
            assert!(hits > 100, "{hits}");
        }
    }

    /// Dense stamps along the segment, union per ray, vs the analytic sweep.
    #[test]
    fn m44_sweeps_match_dense_stamps() {
        let a = dvec3(0.0, 0.0, 10.0);
        let b = dvec3(12.0, 5.0, 7.5);
        let (r, flute) = (3.0, 9.0);
        for (cx, cy) in [(0.0, 0.0), (6.0, 2.5), (2.0, 3.5), (12.5, 7.0), (-2.9, 0.3), (6.0, -0.5)] {
            let mut lo_f = f64::INFINITY;
            let mut hi_f = f64::NEG_INFINITY;
            let mut lo_b = f64::INFINITY;
            let mut hi_b = f64::NEG_INFINITY;
            let n = 20000;
            for i in 0..=n {
                let tip = a + (b - a) * (i as f64 / n as f64);
                if let Some(iv) = cylinder_interval(cx, cy, tip, tip + DVec3::Z * flute, r * r) {
                    lo_f = lo_f.min(iv.0);
                    hi_f = hi_f.max(iv.1);
                }
                for iv in ball_nose_intervals(cx, cy, tip, DVec3::Z, r, r * r, flute)
                    .into_iter()
                    .flatten()
                {
                    lo_b = lo_b.min(iv.0);
                    hi_b = hi_b.max(iv.1);
                }
            }
            let f = flat_sweep_interval(cx, cy, a, b, r * r, flute);
            let g = ball_sweep_interval(cx, cy, a, b, r, r * r, flute);
            match f {
                Some((l, h)) => assert!((l - lo_f).abs() < 2e-3 && (h - hi_f).abs() < 2e-3,
                    "flat ({cx},{cy}) {l},{h} vs {lo_f},{hi_f}"),
                None => assert!(lo_f.is_infinite(), "flat ({cx},{cy}) missed"),
            }
            match g {
                Some((l, h)) => assert!((l - lo_b).abs() < 2e-3 && (h - hi_b).abs() < 2e-3,
                    "ball ({cx},{cy}) {l},{h} vs {lo_b},{hi_b}"),
                None => assert!(lo_b.is_infinite(), "ball ({cx},{cy}) missed"),
            }
        }
    }

    /// The row range covers every point of the stadium on that row.
    #[test]
    fn m44_stadium_row_covers_stadium() {
        let cases = [
            (dvec3(0.0, 0.0, 0.0), dvec3(10.0, 4.0, 0.0)),
            (dvec3(0.0, 0.0, 0.0), dvec3(10.0, 0.0, 0.0)),
            (dvec3(0.0, 0.0, 0.0), dvec3(0.0, 10.0, 0.0)),
            (dvec3(3.0, 3.0, 0.0), dvec3(3.0, 3.0, 5.0)),
            (dvec3(5.0, -2.0, 0.0), dvec3(-4.0, 7.0, 0.0)),
        ];
        let r = 2.5;
        for (a, b) in cases {
            for iy in 0..300 {
                let y = -6.0 + iy as f64 * 0.07;
                let row = stadium_row_x(y, a, b, r);
                for ix in 0..400 {
                    let x = -8.0 + ix as f64 * 0.06;
                    let inside = sweep_t_range(x, y, a, b, r * r).is_some();
                    if inside {
                        let (x0, x1) = row.expect("row must exist");
                        assert!(x >= x0 && x <= x1, "a={a:?} b={b:?} ({x},{y}) row {row:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn m42_subtract_keeping_protects_authority_centres() {
        let mut c: Column = vec![[0.0, 10.0]];
        // Centre 4.0 still occupied per authority, removal [3.9999999, 8]
        let s = subtract_keeping(&mut c, 4.0 - 1e-7, 8.0, &[4.0]);
        assert!(s < 1e-6);
        assert!(contains(&c, 4.0));
        assert!(!contains(&c, 5.0));
    }
}

//! Adaptive clearing interface (one level, 2D): parameters and result types,
//! polygon operations (Clipper2, pure Rust) and coverage check. The core
//! itself is [`super::adaptive_core`]. Z, entries and every safety check
//! stay with the callers.

/// Parameters of the adaptive core (one level, 2D).
#[derive(Clone, Copy, Debug)]
pub struct AdaptiveParams {
    pub tool_diameter: f64,
    pub helix_ramp_diameter: f64,
    /// Radial engagement as a share of the tool diameter (ae = factor · Dc).
    pub step_over_factor: f64,
    pub tolerance: f64,
    pub stock_to_leave: f64,
    pub force_inside_out: bool,
    pub finishing_profile: bool,
    pub keep_tool_down_ratio: f64,
    /// 0 clearing inside, 1 clearing outside.
    pub op_type: i32,
    pub use_entry_hint: bool,
    pub entry_hint_x: f64,
    pub entry_hint_y: f64,
}

/// One path of a region with its motion type (0 cutting, 1 link through
/// cleared area, 2 link not clear).
#[derive(Clone, Debug)]
pub struct AdaptivePath {
    pub motion: i32,
    pub xy: Vec<f64>,
}

#[derive(Clone, Debug)]
pub struct AdaptiveRegion {
    pub helix_x: f64,
    pub helix_y: f64,
    pub start_x: f64,
    pub start_y: f64,
    pub return_motion: i32,
    pub paths: Vec<AdaptivePath>,
}

/// Motion types of the adaptive output.
pub const MT_CUTTING: i32 = 0;
pub const MT_LINK_CLEAR: i32 = 1;
pub const MT_LINK_NOT_CLEAR: i32 = 2;
#[cfg(test)]
pub const MT_LINK_CLEAR_AT_PREV_PASS: i32 = 3;

/// Fixed-point scale of the polygon operations (0.1 µm).
const POLY_SCALE: f64 = 10_000.0;

pub(crate) fn to_paths64(rings: &[Vec<(f64, f64)>]) -> clipper2_rust::Paths64 {
    rings
        .iter()
        .map(|r| {
            r.iter()
                .map(|&(x, y)| clipper2_rust::Point64::new((x * POLY_SCALE).round() as i64, (y * POLY_SCALE).round() as i64))
                .collect()
        })
        .collect()
}

pub(crate) fn from_paths64(p: &clipper2_rust::Paths64) -> Vec<Vec<(f64, f64)>> {
    p.iter()
        .map(|r| r.iter().map(|q| (q.x as f64 / POLY_SCALE, q.y as f64 / POLY_SCALE)).collect::<Vec<_>>())
        .filter(|r: &Vec<(f64, f64)>| r.len() >= 3)
        .collect()
}

/// Robust polygon offset (Clipper2, pure Rust): closed rings grown
/// (`delta` > 0) or shrunk (< 0); round joins (arc tolerance
/// `CIRCLE_SAGITTA_MM`, fine enough for G2/G3 output) or
/// mitred (limit 2). Several rings may result.
pub fn offset(rings: &[Vec<(f64, f64)>], delta: f64, round_joins: bool) -> Vec<Vec<(f64, f64)>> {
    use clipper2_rust::{EndType, JoinType};
    let jt = if round_joins { JoinType::Round } else { JoinType::Miter };
    if delta == 0.0 {
        // As Clipper's offset by 0: the rings merged (orientation fixed so the
        // ring with the lowest point counts positive, then a positive union).
        let mut p = to_paths64(rings);
        let lowest = p
            .iter()
            .enumerate()
            .filter(|(_, r)| r.len() >= 3)
            .flat_map(|(i, r)| r.iter().map(move |q| (i, q.y, -q.x)))
            .min_by_key(|&(_, y, nx)| (y, nx))
            .map(|(i, _, _)| i);
        if let Some(i) = lowest {
            if clipper2_rust::area(&p[i]) < 0.0 {
                for r in p.iter_mut() {
                    r.reverse();
                }
            }
        }
        return from_paths64(&clipper2_rust::union_subjects_64(&p, clipper2_rust::FillRule::Positive));
    }
    let out = clipper2_rust::inflate_paths_64(&to_paths64(rings), delta * POLY_SCALE, jt, EndType::Polygon, 2.0, super::CIRCLE_SAGITTA_MM * POLY_SCALE);
    from_paths64(&out)
}

/// Area a disc of radius `r` sweeps along the open polylines `paths`
/// (round ends; a single point gives a disc).
pub fn sweep(paths: &[Vec<(f64, f64)>], r: f64) -> Vec<Vec<(f64, f64)>> {
    use clipper2_rust::{EndType, JoinType};
    let mut p = to_paths64(paths);
    for q in p.iter_mut() {
        if q.len() == 1 {
            let c = q[0];
            q.push(clipper2_rust::Point64::new(c.x + 1, c.y));
        }
    }
    let out = clipper2_rust::inflate_paths_64(&p, r * POLY_SCALE, JoinType::Round, EndType::Round, 2.0, 0.02 * POLY_SCALE);
    from_paths64(&out)
}

/// Boolean intersection (Clipper2, non-zero).
pub fn intersect(subject: &[Vec<(f64, f64)>], clip: &[Vec<(f64, f64)>]) -> Vec<Vec<(f64, f64)>> {
    let out = clipper2_rust::intersect_64(&to_paths64(subject), &to_paths64(clip), clipper2_rust::FillRule::NonZero);
    from_paths64(&out)
}

/// Boolean difference `subject − clip` (Clipper2, rings read non-zero, any
/// orientation). Result: outer rings counter-clockwise, holes clockwise.
pub fn difference(subject: &[Vec<(f64, f64)>], clip: &[Vec<(f64, f64)>]) -> Vec<Vec<(f64, f64)>> {
    let out = clipper2_rust::difference_64(&to_paths64(subject), &to_paths64(clip), clipper2_rust::FillRule::NonZero);
    from_paths64(&out)
}

/// Run the adaptive core for one level. `stock`: where material is (outer
/// rings, holes by orientation); `paths`: machining boundary (+ islands).
pub fn run(
    params: &AdaptiveParams,
    stock: &[Vec<(f64, f64)>],
    paths: &[Vec<(f64, f64)>],
) -> Result<Vec<AdaptiveRegion>, String> {
    super::adaptive_core::run(params, stock, paths)
}

/// Stock the core left uncut: what its cutting moves (disc of radius `r`
/// along each segment) do not reach inside `target` ∩ `stock`. `target` is the
/// area a tool can reach (opening of the machining region, see
/// [`reachable`]); both are ring sets read even-odd.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coverage {
    /// Reachable stock area (mm²).
    pub target_area: f64,
    /// Part of it no cutting move reaches (mm²).
    pub uncut_area: f64,
    /// One uncut point (for the message).
    pub uncut_at: Option<(f64, f64)>,
}

impl Coverage {
    /// More uncut than tolerated: above a tool disc's eighth or 0.5 % of
    /// the target (raster and polygon tolerance stay below both).
    pub fn incomplete(&self, r: f64) -> bool {
        self.uncut_area > (0.125 * std::f64::consts::PI * r * r).max(0.005 * self.target_area)
    }
}

/// Area a tool of radius `r` can reach inside `region` (outer rings
/// counter-clockwise, holes clockwise) keeping `leave` to its boundary:
/// shrink by r + leave, grow by r (round).
pub fn reachable(region: &[Vec<(f64, f64)>], r: f64, leave: f64) -> Vec<Vec<(f64, f64)>> {
    let inner = offset(region, -(r + leave), true);
    if inner.is_empty() {
        return Vec::new();
    }
    offset(&inner, r, true)
}

/// Even-odd crossings of the rings with the row `y`, sorted.
fn row_crossings(rings: &[Vec<(f64, f64)>], y: f64, out: &mut Vec<f64>) {
    out.clear();
    for ring in rings {
        let n = ring.len();
        for i in 0..n {
            let (ax, ay) = ring[i];
            let (bx, by) = ring[(i + 1) % n];
            if (ay > y) != (by > y) {
                out.push(ax + (y - ay) / (by - ay) * (bx - ax));
            }
        }
    }
    out.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
}

fn inside(cross: &[f64], x: f64) -> bool {
    cross.iter().take_while(|&&c| c < x).count() % 2 == 1
}

/// Rasterised coverage check of a core result (cell ≈ r/8, at most ~4 M
/// cells); a cell counts as cut when its centre lies within `r + tol` of a
/// cutting segment.
pub fn coverage(
    regions: &[AdaptiveRegion],
    target: &[Vec<(f64, f64)>],
    stock: &[Vec<(f64, f64)>],
    r: f64,
    tol: f64,
) -> Coverage {
    let empty = Coverage { target_area: 0.0, uncut_area: 0.0, uncut_at: None };
    let pts = target.iter().flatten();
    let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for &(x, y) in pts {
        x0 = x0.min(x);
        y0 = y0.min(y);
        x1 = x1.max(x);
        y1 = y1.max(y);
    }
    if !(x1 > x0 && y1 > y0) || r <= 0.0 {
        return empty;
    }
    let mut h = (r / 8.0).clamp(0.2, 1.0);
    while ((x1 - x0) / h) * ((y1 - y0) / h) > 4.0e6 {
        h *= 1.5;
    }
    let nx = ((x1 - x0) / h).ceil() as usize + 1;
    let ny = ((y1 - y0) / h).ceil() as usize + 1;
    let mut cut = vec![false; nx * ny];
    let rr = r + tol;
    for reg in regions {
        for p in reg.paths.iter().filter(|p| p.motion == MT_CUTTING) {
            let v: Vec<(f64, f64)> = p.xy.chunks(2).map(|c| (c[0], c[1])).collect();
            let segs: Vec<((f64, f64), (f64, f64))> = match v.len() {
                0 => Vec::new(),
                1 => vec![(v[0], v[0])],
                _ => v.windows(2).map(|w| (w[0], w[1])).collect(),
            };
            for (a, b) in segs {
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let l2 = dx * dx + dy * dy;
                let i0 = (((a.0.min(b.0) - rr - x0) / h).floor().max(0.0)) as usize;
                let i1 = ((((a.0.max(b.0) + rr - x0) / h).ceil()).max(0.0) as usize).min(nx - 1);
                let j0 = (((a.1.min(b.1) - rr - y0) / h).floor().max(0.0)) as usize;
                let j1 = ((((a.1.max(b.1) + rr - y0) / h).ceil()).max(0.0) as usize).min(ny - 1);
                for j in j0..=j1 {
                    let y = y0 + j as f64 * h;
                    for i in i0..=i1 {
                        let x = x0 + i as f64 * h;
                        let t = if l2 > 0.0 { (((x - a.0) * dx + (y - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
                        let (ex, ey) = (a.0 + t * dx - x, a.1 + t * dy - y);
                        if ex * ex + ey * ey <= rr * rr {
                            cut[j * nx + i] = true;
                        }
                    }
                }
            }
        }
    }
    let (mut ct, mut cs) = (Vec::new(), Vec::new());
    let mut out = empty;
    for j in 0..ny {
        let y = y0 + j as f64 * h;
        row_crossings(target, y, &mut ct);
        row_crossings(stock, y, &mut cs);
        for i in 0..nx {
            let x = x0 + i as f64 * h;
            if !inside(&ct, x) || !inside(&cs, x) {
                continue;
            }
            out.target_area += h * h;
            if !cut[j * nx + i] {
                out.uncut_area += h * h;
                out.uncut_at.get_or_insert((x, y));
            }
        }
    }
    out
}

/// Run the core with entry from outside; when that leaves reachable stock
/// uncut (the core reports a region cleared too early), run it again entering
/// inside the stock (helix) and keep the more complete result. Returns the
/// regions and the coverage of the kept result.
pub fn run_checked(
    params: &AdaptiveParams,
    stock: &[Vec<(f64, f64)>],
    paths: &[Vec<(f64, f64)>],
    target: &[Vec<(f64, f64)>],
) -> Result<(Vec<AdaptiveRegion>, Coverage), String> {
    let r = 0.5 * params.tool_diameter;
    let tol = params.tolerance.max(0.05) + 0.2;
    let first = run(params, stock, paths)?;
    let c1 = coverage(&first, target, stock, r, tol);
    if params.force_inside_out || !c1.incomplete(r) {
        return Ok((first, c1));
    }
    let inner = AdaptiveParams { force_inside_out: true, ..*params };
    let second = run(&inner, stock, paths)?;
    let c2 = coverage(&second, target, stock, r, tol);
    Ok(if c2.uncut_area < c1.uncut_area { (second, c2) } else { (first, c1) })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// M68: same input → identical output.
    #[test]
    fn m68_adaptive_is_deterministic() {
        let outer = vec![(0.0, 0.0), (80.0, 0.0), (80.0, 50.0), (40.0, 50.0), (40.0, 30.0), (0.0, 30.0)];
        let island: Vec<(f64, f64)> = (0..32)
            .map(|i| {
                let a = -2.0 * std::f64::consts::PI * i as f64 / 32.0;
                (20.0 + 6.0 * a.cos(), 15.0 + 6.0 * a.sin())
            })
            .collect();
        let p = AdaptiveParams {
            tool_diameter: 8.0,
            helix_ramp_diameter: 5.0,
            step_over_factor: 0.3,
            tolerance: 0.1,
            stock_to_leave: 0.0,
            force_inside_out: false,
            finishing_profile: true,
            keep_tool_down_ratio: 3.0,
            op_type: 0,
            use_entry_hint: false,
            entry_hint_x: 0.0,
            entry_hint_y: 0.0,
        };
        let flat = |r: &[AdaptiveRegion]| -> Vec<(i32, Vec<f64>)> {
            r.iter().flat_map(|g| g.paths.iter().map(|p| (p.motion, p.xy.clone()))).collect()
        };
        let a = run(&p, &[outer.clone()], &[outer.clone(), island.clone()]).unwrap();
        let b = run(&p, &[outer.clone()], &[outer, island]).unwrap();
        assert_eq!(flat(&a), flat(&b), "adaptive output differs between identical runs");
    }

    /// A 40×30 rectangle cleared with Ø6, factor 0.4 (40 % of the diameter): cutting paths
    /// exist, stay inside the boundary by the tool radius, start near the
    /// helix / start point.
    /// Entry from outside with the boundary only a little larger than the
    /// stock (tool boundary closer to the stock than R − stepover): the core
    /// used to stop every pass as over cut and report „All cleared.“ without
    /// one cut. Now it helixes in and the whole reachable stock is cut.
    #[test]
    fn adaptive_outside_entry_near_stock_clears_everything() {
        let rect = |m: f64| vec![(-m, -m), (84.0 + m, -m), (84.0 + m, 54.0 + m), (-m, 54.0 + m)];
        for (margin, factor) in [(8.0, 0.25), (8.0, 0.5), (30.0, 0.1), (30.0, 0.25)] {
            let p = AdaptiveParams {
                tool_diameter: 12.0,
                helix_ramp_diameter: 6.0,
                step_over_factor: factor,
                tolerance: 0.1,
                stock_to_leave: 0.0,
                force_inside_out: false,
                finishing_profile: true,
                keep_tool_down_ratio: 3.0,
                op_type: 0,
                use_entry_hint: false,
                entry_hint_x: 0.0,
                entry_hint_y: 0.0,
            };
            let stock = vec![rect(0.0)];
            let paths = vec![rect(margin)];
            let target = reachable(&paths, 6.0, 0.0);
            let out = run(&p, &stock, &paths).unwrap();
            let c = coverage(&out, &target, &stock, 6.0, 0.3);
            assert!(c.target_area > 0.99 * 84.0 * 54.0, "margin {margin} f {factor}: {c:?}");
            assert!(c.uncut_area < 1.0, "margin {margin} f {factor}: {c:?}");
            assert!(!c.incomplete(6.0));
            // An empty result is incomplete.
            assert!(coverage(&[], &target, &stock, 6.0, 0.3).incomplete(6.0));
        }
    }

    /// Entry hint: the core enters from outside on the side it points to;
    /// without it, at its own choice. Clearing stays complete either way.
    #[test]
    fn adaptive_entry_hint_picks_the_side() {
        let rect = |m: f64| vec![(-m, -m), (84.0 + m, -m), (84.0 + m, 54.0 + m), (-m, 54.0 + m)];
        let stock = vec![rect(0.0)];
        let paths = vec![rect(30.0)];
        let target = reachable(&paths, 6.0, 0.0);
        for (hint, check) in [
            ((200.0, 27.0), (|x: f64, _y: f64| x > 84.0) as fn(f64, f64) -> bool),
            ((42.0, -200.0), |_x, y| y < 0.0),
            ((-200.0, 27.0), |x, _y| x < 0.0),
            ((42.0, 200.0), |_x, y| y > 54.0),
        ] {
            let p = AdaptiveParams {
                tool_diameter: 12.0,
                helix_ramp_diameter: 6.0,
                step_over_factor: 0.25,
                tolerance: 0.1,
                stock_to_leave: 0.0,
                force_inside_out: false,
                finishing_profile: true,
                keep_tool_down_ratio: 3.0,
                op_type: 0,
                use_entry_hint: true,
                entry_hint_x: hint.0,
                entry_hint_y: hint.1,
            };
            let out = run(&p, &stock, &paths).unwrap();
            let (hx, hy) = (out[0].helix_x, out[0].helix_y);
            assert!(check(hx, hy), "hint {hint:?}: entry at ({hx:.1}, {hy:.1})");
            let c = coverage(&out, &target, &stock, 6.0, 0.3);
            assert!(!c.incomplete(6.0), "hint {hint:?}: {c:?}");
        }
    }

    #[test]
    fn m68_adaptive_clears_rectangle() {
        let rect = vec![(0.0, 0.0), (40.0, 0.0), (40.0, 30.0), (0.0, 30.0)];
        let p = AdaptiveParams {
            tool_diameter: 6.0,
            helix_ramp_diameter: 4.0,
            step_over_factor: 0.4,
            tolerance: 0.1,
            stock_to_leave: 0.0,
            force_inside_out: true,
            finishing_profile: true,
            keep_tool_down_ratio: 3.0,
            op_type: 0,
            use_entry_hint: false,
            entry_hint_x: 0.0,
            entry_hint_y: 0.0,
        };
        let out = run(&p, &[rect.clone()], &[rect]).expect("adaptive");
        assert!(!out.is_empty(), "one region");
        let cut: Vec<(f64, f64)> = out
            .iter()
            .flat_map(|r| r.paths.iter())
            .filter(|p| p.motion == MT_CUTTING)
            .flat_map(|p| p.xy.chunks(2).map(|c| (c[0], c[1])))
            .collect();
        assert!(cut.len() > 50, "cutting points: {}", cut.len());
        for (x, y) in &cut {
            assert!(*x >= 3.0 - 0.15 && *x <= 37.0 + 0.15, "x {x} outside tool-centre range");
            assert!(*y >= 3.0 - 0.15 && *y <= 27.0 + 0.15, "y {y} outside tool-centre range");
        }
    }
}

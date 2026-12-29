//! V-Carving (accepted 2026-12-19): a pointed tool (engraving point / V-bit
//! or taper mill) along the centre line of every character, its depth
//! following the local width. At a point `d` from the outline the cone (tip
//! radius `tr`, `k` = tan of the half angle) touches the walls on both sides
//! at the depth `(d − tr) / k`: the walls come out as V flanks, the corners
//! sharp. Where the character is wider than the cone reaches at the maximum
//! depth, its floor is cleared flat at that depth with rings inside the
//! outline (same tool, rings so close that the ridges between them stay
//! below [`RIDGE_MM`]).
//!
//! In layers ≤ stepdown from the stock top: layer `i` takes everything down
//! to its depth `Dᵢ` — the rings at the cone radius `tr + Dᵢ·k` and inward,
//! then the pieces of the centre line where the final depth lies below the
//! layer before (above the surface, where stock stands over it: the whole
//! character at the layer's height). Centre line: the chordal axis of the engraving plus a branch
//! from every sharp corner along its bisector (the chordal axis stops short
//! of the corners). The point plunges at the start of every piece and
//! follows the V up and down — as V-Carving does; the entry guard allows it
//! for this operation with a pointed tool, its stepdown rule still holds.

use crate::geometry::portable::PlaneLength;
use crate::geometry::polygon;
use glam::DVec3;

use super::engraving::{centre_lines, characters, edge_dist, inside};
use super::{PathBuilder, ToolpathGenError, stepdown};
use crate::cam::toolpath_job::ToolpathJobSpec;

type P = (f64, f64);

/// Highest ridge left between two rings of a flat floor [mm].
pub(crate) const RIDGE_MM: f64 = 0.05;
/// Sample pitch along the centre line [mm] (refined where the depth bends).
const SAMPLE_MM: f64 = 0.1;
/// The rings keep this much more than the cone radius off the outline (the
/// offset's arc chords) [mm].
const RING_SLACK_MM: f64 = 0.005;
/// A corner whose inside angle is at most this gets a branch along its
/// bisector [°].
const CORNER_MAX_DEG: f64 = 135.0;

/// The cutting cone: tip radius and tan of the half angle.
#[derive(Debug, Clone, Copy)]
pub(crate) struct VCone {
    pub tr: f64,
    pub k: f64,
}

impl VCone {
    /// Depth at which the cone touches the outline `d` away on both sides.
    pub fn depth_at(&self, d: f64) -> f64 {
        ((d - self.tr) / self.k).max(0.0)
    }

    /// Cone radius at `depth` below the surface.
    pub fn radius_at(&self, depth: f64) -> f64 {
        self.tr + depth * self.k
    }
}

/// One layer of a character: its depth (negative: above the surface, where
/// stock stands over it), the rings of its flat part and the pieces of
/// centre line (points with their depth).
#[derive(Debug, Clone)]
pub(crate) struct VLayer {
    pub depth: f64,
    pub rings: Vec<Vec<P>>,
    pub pieces: Vec<Vec<(P, f64)>>,
}

/// Branches from the sharp corners of a character (outer ring CCW, holes
/// CW: the inside lies left of every ring) along their bisectors up to
/// where another edge comes nearer than the corner's two edges.
fn corner_branches(ch: &[Vec<P>]) -> Vec<Vec<P>> {
    let mut out = Vec::new();
    let max_turn = std::f64::consts::PI - CORNER_MAX_DEG.to_radians();
    for ring in ch {
        let n = ring.len();
        if n < 3 {
            continue;
        }
        for i in 0..n {
            let (a, v, c) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
            let (ia, oa) = ((v.0 - a.0, v.1 - a.1), (c.0 - v.0, c.1 - v.1));
            let (li, lo) = (ia.0.plane_len(ia.1), oa.0.plane_len(oa.1));
            if li < 1e-9 || lo < 1e-9 {
                continue;
            }
            let (ei, eo) = ((ia.0 / li, ia.1 / li), (oa.0 / lo, oa.1 / lo));
            let cross = ei.0 * eo.1 - ei.1 * eo.0;
            let turn = cross.atan2(ei.0 * eo.0 + ei.1 * eo.1);
            // A left turn of at least 45°: a convex corner of ≤ 135° inside.
            if turn < max_turn {
                continue;
            }
            let (bx, by) = (eo.0 - ei.0, eo.1 - ei.1);
            let bl = bx.plane_len(by);
            if bl < 1e-9 {
                continue;
            }
            let u = (bx / bl, by / bl);
            // Distance to the corner's own edges along the bisector.
            let half = 0.5 * (std::f64::consts::PI - turn);
            let s = half.sin();
            let at = |t: f64| (v.0 + t * u.0, v.1 + t * u.1);
            let ok = |t: f64| {
                let q = at(t);
                inside(ch, q) && edge_dist(ch, q) >= t * s - 1e-7
            };
            let step = SAMPLE_MM;
            let mut t = 0.0;
            while ok(t + step) && t < 1e4 {
                t += step;
            }
            let (mut lo_t, mut hi_t) = (t, t + step);
            for _ in 0..30 {
                let m = 0.5 * (lo_t + hi_t);
                if ok(m) {
                    lo_t = m;
                } else {
                    hi_t = m;
                }
            }
            if lo_t > 1e-3 {
                out.push(vec![v, at(lo_t)]);
            }
        }
    }
    out
}

/// The line sampled at [`SAMPLE_MM`] with the cone's depth at every point;
/// refined where the depth between two samples bends deeper than their
/// chord allows (the path between them must not go below it).
fn sample_line(ch: &[Vec<P>], line: &[P], cone: VCone) -> Vec<(P, f64)> {
    let depth = |p: P| cone.depth_at(edge_dist(ch, p));
    let mut out: Vec<(P, f64)> = Vec::new();
    for w in line.windows(2) {
        let (a, b) = (w[0], w[1]);
        let l = (b.0 - a.0).plane_len(b.1 - a.1);
        let k = (l / SAMPLE_MM).ceil().max(1.0) as usize;
        let mut prev = (a, depth(a));
        if out.is_empty() {
            out.push(prev);
        }
        for j in 1..=k {
            let t = j as f64 / k as f64;
            let p = (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1));
            let cur = (p, depth(p));
            refine(&depth, prev, cur, 0, &mut out);
            out.push(cur);
            prev = cur;
        }
    }
    out
}

/// Midpoints between `a` and `b` (pushed in order, `b` excluded) while the
/// chord of their depths lies deeper than the cone allows at the middle.
fn refine(depth: &dyn Fn(P) -> f64, a: (P, f64), b: (P, f64), level: u32, out: &mut Vec<(P, f64)>) {
    if level >= 8 {
        return;
    }
    let m = (0.5 * (a.0.0 + b.0.0), 0.5 * (a.0.1 + b.0.1));
    let dm = depth(m);
    if 0.5 * (a.1 + b.1) > dm + 1e-3 {
        refine(depth, a, (m, dm), level + 1, out);
        out.push((m, dm));
        refine(depth, (m, dm), b, level + 1, out);
    }
}

/// Pieces of a sampled line that need cutting in a layer (final depth below
/// `prev`), their depth limited to `depth`; each begins and ends at the
/// neighbouring point outside (its material is final there).
fn layer_pieces(line: &[(P, f64)], prev: f64, depth: f64) -> Vec<Vec<(P, f64)>> {
    let need = |d: f64| d > prev + 1e-6;
    let mut out: Vec<Vec<(P, f64)>> = Vec::new();
    let mut cur: Vec<(P, f64)> = Vec::new();
    for (i, &(p, d)) in line.iter().enumerate() {
        if need(d) {
            if cur.is_empty() && i > 0 {
                let (q, e) = line[i - 1];
                cur.push((q, e.min(depth)));
            }
            cur.push((p, d.min(depth)));
        } else if !cur.is_empty() {
            cur.push((p, d.min(depth)));
            out.push(std::mem::take(&mut cur));
        }
    }
    if !cur.is_empty() {
        out.push(cur);
    }
    out.retain(|p| p.len() >= 2);
    out
}

/// Rings of a layer's flat part: the outline offset inwards by the cone
/// radius at the layer's depth and on in steps of `so`, with a last ring
/// half a step further in.
fn layer_rings(ch: &[Vec<P>], r: f64, so: f64) -> Vec<Vec<P>> {
    let mut out = Vec::new();
    let mut d = r + RING_SLACK_MM;
    let ring_of = |d: f64| -> Vec<Vec<P>> {
        super::adaptive::offset(ch, -d, true).into_iter().filter(|x| x.len() >= 3 && polygon::signed_area(x).abs() > 1e-6).collect()
    };
    let mut any = false;
    for _ in 0..10_000 {
        let rings = ring_of(d);
        if rings.is_empty() {
            if any {
                out.extend(ring_of(d - 0.5 * so));
            }
            break;
        }
        any = true;
        out.extend(rings);
        d += so;
    }
    for r in out.iter_mut() {
        let first = r[0];
        r.push(first);
    }
    out
}

/// The layers of one character (outer ring CCW + holes): `max_depth` the
/// deepest the cone goes, `sd` the stepdown, `so` the ring spacing,
/// `width` the stroke width (pitch of the centre line), `above` how far the
/// material stands above the surface at the start.
/// `so` `None`: the centre line alone — no rings, no branches into the corners.
pub(crate) fn plan_layers(ch: &[Vec<P>], cone: VCone, max_depth: f64, sd: f64, so: Option<f64>, width: f64, above: f64) -> Vec<VLayer> {
    let mut lines = match so {
        Some(_) => centre_lines(ch, 0.0, width),
        None => super::engraving::plain_centre_lines(ch, 0.0, super::engraving::mean_width(ch)),
    };
    if so.is_some() {
        lines.extend(corner_branches(ch));
    }
    let sampled: Vec<Vec<(P, f64)>> = lines.iter().filter(|l| l.len() >= 2).map(|l| sample_line(ch, l, cone)).collect();
    let deepest = sampled.iter().flatten().map(|q| q.1).fold(0.0_f64, f64::max).min(max_depth);
    if deepest < 1e-3 {
        return Vec::new();
    }
    // From the material top (`above` over the surface) down in stepdowns.
    let top = -above.max(0.0);
    let n = ((deepest - top) / sd - 1e-9).ceil().max(1.0) as usize;
    let mut out = Vec::new();
    let mut prev = top;
    for i in 1..=n {
        let depth = (top + i as f64 * sd).min(deepest);
        // Above the surface (stock standing over it) the whole character is
        // cleared at the layer's height: rings from the tip radius in.
        let rings = so.map(|so| layer_rings(ch, cone.radius_at(depth).max(cone.tr), so)).unwrap_or_default();
        let pieces = sampled.iter().flat_map(|l| layer_pieces(l, prev.max(0.0), depth)).collect();
        out.push(VLayer { depth, rings, pieces });
        prev = depth;
    }
    out
}

/// V-Carving of the job's engraving: every character in layers.
pub(crate) fn vcarve(job: &ToolpathJobSpec, b: &mut PathBuilder) -> Result<(), ToolpathGenError> {
    let Some((tr, k)) = job.tool.engraving_cone() else {
        return Err(ToolpathGenError::InvalidContour(t!("vcarve.need_cone", tool = &job.tool.name)));
    };
    if k < 1e-6 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    let cone = VCone { tr, k };
    let model = job.feature.depth;
    let wanted = if job.depth > 1e-6 && model > 1e-6 { job.depth.min(model) } else if job.depth > 1e-6 { job.depth } else { model };
    // The cone ends at the tool's diameter: no deeper than that is wide.
    let by_tool = ((0.5 * job.tool.diameter - tr) / k).max(0.0);
    let max_depth = wanted.min(by_tool);
    if max_depth < 1e-3 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    if by_tool < wanted - 1e-6 {
        b.notes.push(t!("vcarve.tool_limits", depth = format!("{by_tool:.2}"), want = format!("{wanted:.2}")));
    }
    let rings: Vec<Vec<P>> = job
        .feature
        .inner_boundary_polylines
        .iter()
        .map(|ring| {
            let mut v: Vec<P> = ring.iter().map(|p| {
                let l = b.frame.local(*p);
                (l.x, l.y)
            }).collect();
            if v.len() > 1 && (v[0].0 - v[v.len() - 1].0).plane_len(v[0].1 - v[v.len() - 1].1) < 1e-9 {
                v.pop();
            }
            v
        })
        .collect();
    // Floor origin: the engraving's top lies at its model depth (without
    // one, at the V-Carving depth) above the floor.
    // The first layer enters from the stock top, not from the material
    // left: over a curved surface the coarse material field lies up to a
    // cell below the real top (as the engraving).
    let z_top = {
        let mut j = job.clone();
        j.feature.material_top_axis = job.feature.cleared_top_axis;
        super::strategies::floor_origin_axial_range(&j, b).0
    };
    let z_s = if model > 1e-6 { model } else { max_depth };
    let above = (z_top - z_s).max(0.0);
    let retract = super::strategies::floor_origin_retract(job, b);
    let sd = stepdown(job);
    let mut so = 2.0 * tr + 2.0 * k * RIDGE_MM;
    if job.stepover > 1e-6 {
        so = so.min(job.stepover);
    }
    let so = so.max(0.02);
    let width = if job.feature.secondary > 1e-6 { job.feature.secondary } else { 1.0 };
    let mut cut_any = false;
    let mut deepest: f64 = 0.0;
    // Where the tool was last; first the work zero.
    let mut last = super::engraving::work_zero(job, b);
    for ch in super::engraving::on_a_short_way(characters(&rings), last, None) {
        let layers = plan_layers(&ch, cone, max_depth, sd, Some(so), width, above);
        for layer in &layers {
            let z = z_s - layer.depth;
            deepest = deepest.max(layer.depth);
            // Flat part: rings, linked at depth where the link stays inside.
            let r_need = cone.radius_at(layer.depth).max(cone.tr);
            let mut at: Option<P> = None;
            for ring in &layer.rings {
                // Start at the vertex nearest to where the tool is.
                let mut ring = ring.clone();
                if ring.len() > 2 {
                    let a = at.unwrap_or(last);
                    ring.pop();
                    let i = (0..ring.len())
                        .min_by(|&i, &j| {
                            let (p, q) = (ring[i], ring[j]);
                            (p.0 - a.0).plane_len(p.1 - a.1).partial_cmp(&(q.0 - a.0).plane_len(q.1 - a.1)).unwrap_or(std::cmp::Ordering::Equal)
                        })
                        .unwrap_or(0);
                    ring.rotate_left(i);
                    ring.push(ring[0]);
                }
                let ring = &ring;
                let start = ring[0];
                let linked = at.is_some_and(|a| {
                    let l = (start.0 - a.0).plane_len(start.1 - a.1);
                    let n = (l / SAMPLE_MM).ceil().max(1.0) as usize;
                    (0..=n).all(|j| {
                        let t = j as f64 / n as f64;
                        let q = (a.0 + t * (start.0 - a.0), a.1 + t * (start.1 - a.1));
                        inside(&ch, q) && edge_dist(&ch, q) >= r_need
                    })
                });
                if !linked {
                    // Up where the tool is first, then across.
                    if let Some(a) = at {
                        b.rapid_local(DVec3::new(a.0, a.1, retract));
                    }
                    b.rapid_local(DVec3::new(start.0, start.1, retract));
                    b.rapid_local(DVec3::new(start.0, start.1, z_top + 0.2));
                }
                b.feed_local(DVec3::new(start.0, start.1, z));
                for p in ring.iter().skip(1) {
                    b.feed_local(DVec3::new(p.0, p.1, z));
                }
                at = Some(*ring.last().unwrap());
                cut_any = true;
            }
            if at.is_some() {
                let p = at.unwrap();
                b.rapid_local(DVec3::new(p.0, p.1, retract));
            }
            // Centre line: each piece from its nearer end.
            let mut pieces: Vec<Vec<(P, f64)>> = layer
                .pieces
                .iter()
                .map(|p| p.iter().map(|&(q, d)| (q, z_s - d)).collect())
                .collect();
            let mut cur = at.unwrap_or(last);
            while !pieces.is_empty() {
                let (i, rev) = pieces
                    .iter()
                    .enumerate()
                    .flat_map(|(i, p)| [(i, false, p[0].0), (i, true, p.last().unwrap().0)])
                    .map(|(i, rev, q)| ((i, rev), (q.0 - cur.0).plane_len(q.1 - cur.1)))
                    .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
                    .map(|x| x.0)
                    .unwrap();
                let mut piece = pieces.swap_remove(i);
                if rev {
                    piece.reverse();
                }
                let p0 = piece[0].0;
                // Rapid only down to above the stock (the cone's flank widens
                // upwards, beside the character the stock still stands), then
                // feed.
                b.rapid_local(DVec3::new(p0.0, p0.1, retract));
                b.rapid_local(DVec3::new(p0.0, p0.1, z_top + 0.2));
                for &(q, zq) in &piece {
                    b.feed_local(DVec3::new(q.0, q.1, zq));
                }
                let end = piece.last().unwrap().0;
                b.rapid_local(DVec3::new(end.0, end.1, retract));
                cur = end;
                cut_any = true;
            }
            last = cur;
        }
    }
    if !cut_any {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    b.notes.push(t!("vcarve.note", depth = format!("{deepest:.2}")));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect(w: f64, h: f64) -> Vec<P> {
        vec![(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)]
    }

    /// 60° point, tip Ø0.2.
    fn v60() -> VCone {
        VCone { tr: 0.1, k: 30f64.to_radians().tan() }
    }

    /// No piece of any layer lies deeper than the cone allows at its point
    /// (it would cut into the walls), the corners are reached, and a stroke
    /// narrower than the cone at full depth gets no rings.
    #[test]
    fn narrow_stroke_v_depth_follows_the_width() {
        let ch = vec![rect(10.0, 2.0)];
        let cone = v60();
        let layers = plan_layers(&ch, cone, 5.0, 10.0, Some(0.2), 2.0, 0.0);
        assert_eq!(layers.len(), 1);
        let l = &layers[0];
        let want = cone.depth_at(1.0);
        assert!((l.depth - want).abs() < 1e-3, "{} vs {want}", l.depth);
        assert!(l.rings.is_empty(), "{:?}", l.rings.len());
        for p in l.pieces.iter().flatten() {
            let allowed = cone.depth_at(edge_dist(&ch, p.0));
            assert!(p.1 <= allowed + 1e-6, "{:?} deeper than {allowed}", p);
        }
        // Every corner reached: as near as the tip allows (its radius on the
        // bisector of 90°: tr / sin 45°) plus a sample.
        let near = cone.tr / 45f64.to_radians().sin() + SAMPLE_MM + 1e-6;
        for c in &ch[0] {
            assert!(
                l.pieces.iter().flatten().any(|p| (p.0.0 - c.0).plane_len(p.0.1 - c.1) < near),
                "corner {c:?} not reached"
            );
        }
    }

    /// A 20 × 10 field cut 1 mm deep with stepdown 0.4: three layers, the
    /// flat floor in rings at the cone radius of each layer and inwards.
    #[test]
    fn wide_field_flat_floor_in_layers() {
        let ch = vec![rect(20.0, 10.0)];
        let cone = v60();
        let layers = plan_layers(&ch, cone, 1.0, 0.4, Some(0.2), 10.0, 0.0);
        assert_eq!(layers.len(), 3);
        let depths: Vec<f64> = layers.iter().map(|l| l.depth).collect();
        assert!((depths[0] - 0.4).abs() < 1e-9 && (depths[1] - 0.8).abs() < 1e-9 && (depths[2] - 1.0).abs() < 1e-9, "{depths:?}");
        for l in &layers {
            assert!(!l.rings.is_empty());
            let r = cone.radius_at(l.depth);
            for ring in &l.rings {
                for p in ring {
                    assert!(edge_dist(&ch, *p) >= r - 1e-6, "ring point {p:?} nearer than {r}");
                }
            }
            for p in l.pieces.iter().flatten() {
                assert!(p.1 <= l.depth + 1e-9 && p.1 <= cone.depth_at(edge_dist(&ch, p.0)) + 1e-6);
            }
        }
        // The outermost ring of the last layer: the cone radius at 1 mm.
        let r1 = cone.radius_at(1.0);
        let outer = layers[2].rings.iter().map(|r| r.iter().map(|p| edge_dist(&ch, *p)).fold(f64::INFINITY, f64::min)).fold(f64::INFINITY, f64::min);
        assert!((outer - r1).abs() < 0.02, "{outer} vs {r1}");
    }
}

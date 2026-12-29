//! A drawing laid on the part ends at the part's edge (2026-12-29): what of
//! it lies beside the part, seen along the tool, is not engraved. The feature
//! keeps the whole drawing, so what is cut off comes back when it is moved.

use crate::cad::calc_mesh::CalcMesh;
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::operations::OperationKind as K;
use crate::cam::toolpath_gen::adaptive as ad;
use crate::cam::toolpath_job::ToolpathJobSpec;
use crate::geometry::polygon;
use glam::{DMat4, DVec3};
use std::sync::Arc;

type P = (f64, f64);
type Ring = Vec<P>;

/// Cracks between triangles closed this far [mm].
const CLOSE_MM: f64 = 0.01;
/// A piece of a line left at the edge shorter than this is no cut [mm].
const MIN_PIECE_MM: f64 = 0.2;
/// A face at the height of the drawing's floor does not stand above it [mm]
/// (small against the shallowest engraving).
const ABOVE_MM: f64 = 0.001;
/// Triangles joined in one go.
const JOINED: usize = 1500;

/// The meshes of all parts, as they stand.
pub(crate) struct Parts(pub Vec<(Arc<CalcMesh>, DMat4)>);

/// A plane across `axis`, `h` along it.
#[derive(Clone, Copy)]
struct Plane {
    u: DVec3,
    v: DVec3,
    axis: DVec3,
    h: f64,
}

impl Plane {
    /// The one the outlines `rings` lie in.
    fn of(axis: DVec3, rings: &[Vec<DVec3>]) -> Option<Plane> {
        let axis = axis.try_normalize()?;
        let h = rings.iter().flatten().next()?.dot(axis);
        // From above the coordinates stay the world's.
        let (u, v) = if axis.z > 1.0 - 1e-12 { (DVec3::X, DVec3::Y) } else { let u = axis.any_orthonormal_vector(); (u, axis.cross(u)) };
        Some(Plane { u, v, axis, h })
    }

    fn flat(&self, p: DVec3) -> P {
        (p.dot(self.u), p.dot(self.v))
    }

    fn world(&self, p: P) -> DVec3 {
        self.u * p.0 + self.v * p.1 + self.axis * self.h
    }

    /// Without the repeated last point.
    fn rings(&self, rings: &[Vec<DVec3>]) -> Vec<Ring> {
        rings
            .iter()
            .map(|r| {
                let n = if r.len() > 1 && r[0].distance(r[r.len() - 1]) < 1e-9 { r.len() - 1 } else { r.len() };
                r[..n].iter().map(|p| self.flat(*p)).collect()
            })
            .collect()
    }
}

fn extent<'a>(points: impl Iterator<Item = &'a P>) -> [f64; 4] {
    points.fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY], |e, p| [e[0].min(p.0), e[1].min(p.1), e[2].max(p.0), e[3].max(p.1)])
}

fn apart(a: &[f64; 4], b: &[f64; 4]) -> bool {
    a[0] > b[2] || b[0] > a[2] || a[1] > b[3] || b[1] > a[3]
}

impl Parts {
    /// Where a part stands above the plane, grown by `by`; only near `window`.
    fn above(&self, pl: &Plane, window: &[f64; 4], by: f64) -> Vec<Ring> {
        use crate::cam::material_side::facing_geometry::cut_polygon;
        let m = by + 1.0;
        let window = [window[0] - m, window[1] - m, window[2] + m, window[3] + m];
        let floor = pl.h + ABOVE_MM;
        let tris: Vec<Ring> = self
            .0
            .iter()
            .flat_map(|(mesh, world)| mesh.triangles(*world))
            .filter_map(|t| {
                if t.iter().all(|p| p.dot(pl.axis) <= floor) || apart(&extent(t.map(|p| pl.flat(p)).iter()), &window) {
                    return None;
                }
                let mut r: Ring = cut_polygon(&t, |p| p.dot(pl.axis) - floor).iter().map(|p| pl.flat(*p)).collect();
                let area = polygon::signed_area(&r);
                if area < 0.0 {
                    r.reverse();
                }
                (r.len() >= 3 && area.abs() > 1e-9).then_some(r)
            })
            .collect();
        let join = |r: &[Ring]| ad::from_paths64(&clipper2_rust::union_subjects_64(&ad::to_paths64(r), clipper2_rust::FillRule::NonZero));
        // Bit by bit: neighbours in a mesh mostly lie side by side.
        let mut joined: Vec<Vec<Ring>> = tris.chunks(JOINED).map(join).collect();
        while joined.len() > 1 {
            joined = joined.chunks(2).map(|c| join(&c.concat())).collect();
        }
        ad::offset(&joined.pop().unwrap_or_default(), by + CLOSE_MM, true)
    }

    /// Where the part is under a drawing `pl` deep. A drawing that lies in
    /// the allowance over the part only ends at the part's edge, too.
    fn under(&self, pl: &Plane, rings: &[Ring], by: f64) -> Vec<Ring> {
        let window = extent(rings.iter().flatten());
        let here = self.above(pl, &window, by);
        if !here.is_empty() || self.reaches(pl) {
            return here;
        }
        self.above(&Plane { h: f64::NEG_INFINITY, ..*pl }, &window, by)
    }

    /// Does any part stand above the plane at all?
    fn reaches(&self, pl: &Plane) -> bool {
        self.0.iter().any(|(m, w)| m.vertices.iter().any(|p| w.transform_point3(*p).dot(pl.axis) > pl.h + ABOVE_MM))
    }
}

/// Where the segment `a`–`b` crosses an edge of `region` (share of its way).
fn crossings(a: P, b: P, region: &[(Ring, [f64; 4])]) -> Vec<f64> {
    let box_ = extent([a, b].iter());
    let d = (b.0 - a.0, b.1 - a.1);
    let mut out = Vec::new();
    for (r, _) in region.iter().filter(|(_, e)| !apart(e, &box_)) {
        for i in 0..r.len() {
            let (p, q) = (r[i], r[(i + 1) % r.len()]);
            if p.0.max(q.0) < box_[0] || p.0.min(q.0) > box_[2] || p.1.max(q.1) < box_[1] || p.1.min(q.1) > box_[3] {
                continue;
            }
            let e = (q.0 - p.0, q.1 - p.1);
            let det = d.0 * e.1 - d.1 * e.0;
            if det.abs() < 1e-15 {
                continue;
            }
            let w = (p.0 - a.0, p.1 - a.1);
            let (t, s) = ((w.0 * e.1 - w.1 * e.0) / det, (w.0 * d.1 - w.1 * d.0) / det);
            if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&s) {
                out.push(t);
            }
        }
    }
    out
}

/// The outline as a line once round.
fn round(ring: &Ring) -> Ring {
    ring.iter().chain(ring.first()).copied().collect()
}

/// The pieces of `lines` inside `region`; a line that ends where it begins
/// is closed. `None`: nothing is cut off.
pub(crate) fn cut_lines(lines: &[Ring], region: &[Ring]) -> Option<Vec<Ring>> {
    let region: Vec<(Ring, [f64; 4])> = region.iter().map(|r| (r.clone(), extent(r.iter()))).collect();
    let inside = |p: P| region.iter().filter(|(r, e)| !apart(e, &[p.0, p.1, p.0, p.1]) && polygon::contains(r, p)).count() % 2 == 1;
    let mut out = Vec::new();
    let mut cut = false;
    for line in lines.iter().filter(|l| l.len() >= 2) {
        let closed = line.first() == line.last();
        let mut pieces: Vec<Ring> = Vec::new();
        let mut piece: Ring = Vec::new();
        let (mut whole, mut from_start) = (true, false);
        for (i, w) in line.windows(2).enumerate() {
            let (a, b) = (w[0], w[1]);
            let at = |t: f64| if t <= 0.0 { a } else if t >= 1.0 { b } else { (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1)) };
            let mut ts = crossings(a, b, &region);
            ts.extend([0.0, 1.0]);
            ts.sort_by(f64::total_cmp);
            ts.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
            let stretch = |t0: f64, t1: f64, into: &mut Ring| {
                if into.is_empty() {
                    into.push(at(t0));
                }
                into.push(at(t1));
            };
            // Neighbouring stretches inside are one.
            let mut open: Option<f64> = None;
            for w in ts.windows(2) {
                if inside(at(0.5 * (w[0] + w[1]))) {
                    open.get_or_insert(w[0]);
                    from_start |= i == 0 && w[0] <= 0.0;
                    continue;
                }
                whole = false;
                if let Some(t0) = open.take() {
                    stretch(t0, w[0], &mut piece);
                }
                if !piece.is_empty() {
                    pieces.push(std::mem::take(&mut piece));
                }
            }
            if let Some(t0) = open {
                stretch(t0, 1.0, &mut piece);
            }
        }
        if whole {
            out.push(piece);
            continue;
        }
        cut = true;
        if !piece.is_empty() {
            // Goes on where the outline began.
            if closed && from_start && !pieces.is_empty() {
                piece.extend_from_slice(&pieces[0][1..]);
                pieces[0] = piece;
            } else {
                pieces.push(piece);
            }
        }
        let long = |p: &Ring| p.windows(2).map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1)).sum::<f64>() >= MIN_PIECE_MM;
        out.extend(pieces.into_iter().filter(long));
    }
    cut.then_some(out)
}

/// How far the middle of the tool goes beyond the part's edge [mm]: half
/// the groove at its widest, so what is cut runs out over the edge as it
/// would without it, and no further.
fn run_out(job: &ToolpathJobSpec) -> f64 {
    let half = 0.5 * job.tool.diameter;
    if let Some(cut) = job.tool_anyway {
        return (0.5 * cut.groove).min(half);
    }
    if job.operation_kind == K::VCarving {
        return job.tool.engraving_cone().map_or(half, |(tr, k)| (tr + k * job.feature.depth.max(job.depth)).min(half));
    }
    crate::cam::engraving_tool::plan_for(&job.tool, job.feature.follow_lines, job.feature.secondary, job.feature.depth).map_or(half, |p| p.r_top)
}

/// Is `job` an engraving of a drawing lying flat on the part?
pub(crate) fn concerns(job: &ToolpathJobSpec) -> bool {
    job.feature.laid_on && job.feature.kind == FeatureKind::Engraving && matches!(job.operation_kind, K::Engraving | K::VCarving)
}

/// The drawing of `job` is cut off at the edge of the parts. `Err`: nothing
/// of it lies on them.
pub(crate) fn end_at(job: &mut ToolpathJobSpec, parts: &Parts) -> Result<(), String> {
    let Some(pl) = Plane::of(job.approach, &job.feature.inner_boundary_polylines) else {
        return Ok(());
    };
    let rings = pl.rings(&job.feature.inner_boundary_polylines);
    let region = parts.under(&pl, &rings, run_out(job));
    let misses = || t!("drawing.misses").to_string();
    let world = |rings: &[Ring]| rings.iter().map(|r| round(r).iter().map(|p| pl.world(*p)).collect()).collect();
    // Along lines (drawn, or the middle of the strokes): the lines end there,
    // those on the part stay where they are.
    if along_lines(job) {
        let all: Vec<Ring> = rings.iter().map(round).collect();
        if cut_lines(&all, &region).is_some_and(|l| l.is_empty()) && (job.feature.follow_lines || ad::intersect(&rings, &region).is_empty()) {
            return Err(misses());
        }
        job.feature.cut_region = Some(world(&region));
        return Ok(());
    }
    // Whole: the outlines as they are, not as the clipping rounds them.
    if ad::difference(&rings, &region).iter().map(|r| polygon::signed_area(r)).sum::<f64>() < 1e-6 {
        return Ok(());
    }
    let left = ad::intersect(&rings, &region);
    if left.is_empty() {
        return Err(misses());
    }
    job.feature.inner_boundary_polylines = world(&left);
    Ok(())
}

/// Does the engraving run along lines only, without clearing areas?
fn along_lines(job: &ToolpathJobSpec) -> bool {
    job.operation_kind == K::Engraving
        && job.tool_anyway.is_none()
        && crate::cam::engraving_tool::plan_for(&job.tool, job.feature.follow_lines, job.feature.secondary, job.feature.depth).map_or(job.feature.follow_lines, |p| !p.rings)
}

/// The outlines of the laid-on drawing `f` on the parts, for the view;
/// `None`: all of them.
pub(crate) fn lines_on(f: &CamFeature, parts: &Parts) -> Option<Vec<Vec<DVec3>>> {
    let pl = Plane::of(f.orientation, &f.inner_boundary_polylines)?;
    let rings = pl.rings(&f.inner_boundary_polylines);
    let all: Vec<Ring> = rings.iter().map(round).collect();
    let lines = cut_lines(&all, &parts.under(&pl, &rings, 0.0))?;
    Some(lines.iter().map(|l| l.iter().map(|p| pl.world(*p)).collect()).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(x: f64, y: f64, h: f64) -> Ring {
        vec![(x - h, y - h), (x + h, y - h), (x + h, y + h), (x - h, y + h)]
    }

    fn length(l: &[Ring]) -> f64 {
        l.iter().flat_map(|l| l.windows(2)).map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1)).sum()
    }

    #[test]
    fn outlines_are_cut_where_the_part_ends() {
        let part = [square(0.0, 0.0, 10.0)];
        // Inside: nothing to do. Beside it: nothing left.
        assert!(cut_lines(&[round(&square(1.0, 2.0, 5.0))], &part).is_none());
        assert_eq!(cut_lines(&[round(&square(40.0, 0.0, 5.0))], &part), Some(vec![]));
        // Over the right side, begun outside and inside: one piece each.
        for turn in 0..4 {
            let mut r = square(10.0, 0.0, 5.0);
            r.rotate_left(turn);
            let l = cut_lines(&[round(&r)], &part).unwrap();
            assert_eq!(l.len(), 1, "{turn}: {l:?}");
            assert!((length(&l) - 20.0).abs() < 1e-9, "{turn}: {l:?}");
            assert!(l[0].iter().all(|p| p.0 <= 10.0 + 1e-9) && l[0].first() != l[0].last());
        }
        // Larger all round: nothing; turned by 45°: the four corners' ends.
        assert_eq!(cut_lines(&[round(&square(0.0, 0.0, 12.0))], &part), Some(vec![]));
        let l = cut_lines(&[vec![(12.0, 0.0), (0.0, 12.0), (-12.0, 0.0), (0.0, -12.0), (12.0, 0.0)]], &part).unwrap();
        assert_eq!(l.len(), 4, "{l:?}");
        // A hole in the part is beside it, too.
        let mut hole = square(0.0, 0.0, 2.0);
        hole.reverse();
        let l = cut_lines(&[vec![(-5.0, 0.0), (5.0, 0.0)]], &[part[0].clone(), hole]).unwrap();
        assert!(l.len() == 2 && (length(&l) - 6.0).abs() < 1e-9, "{l:?}");
        // An open line is never joined round its ends.
        let l = cut_lines(&[vec![(0.0, 0.0), (12.0, 0.0), (12.0, 5.0), (0.0, 5.0)]], &part).unwrap();
        assert_eq!(l, vec![vec![(0.0, 0.0), (10.0, 0.0)], vec![(10.0, 5.0), (0.0, 5.0)]]);
    }
}

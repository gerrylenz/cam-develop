//! Chain selection: the closed loop of B-Rep edges an edge belongs to, in a
//! plane across the spindle axis (an outline's top or bottom edge) — or an
//! open run of such edges (Fasen of a single edge or a part of a loop).
//! Works on the display edge lines (edge index + adjacent faces per line).

use crate::cad::geometry::{EdgeLine, EdgeLineKind};
use glam::DVec3;

/// Height tolerance along the axis for "in the plane of the edge" [mm].
const PLANE_TOL_MM: f64 = 0.01;
/// Distance at which two edge ends are one vertex [mm].
const JOIN_TOL_MM: f64 = 0.01;

/// A chain of edge lines (closed, or an open run).
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeChain {
    /// Indices into the edge line list, in chain order.
    pub lines: Vec<usize>,
    /// Outline in chain order; closed: first point not repeated.
    pub points: Vec<DVec3>,
    /// A closed loop (else an open run from `points[0]` to its last point).
    pub closed: bool,
    /// Height of the chain along `up`.
    pub height: f64,
    /// Faces shared by every edge of the chain (the face the outline bounds).
    pub carrier_faces: Vec<u32>,
    /// The other faces along the chain (the walls).
    pub wall_faces: Vec<u32>,
}

fn height_of(line: &EdgeLine, up: DVec3) -> Option<f64> {
    let h0 = line.points.first()?.dot(up);
    line.points.iter().all(|p| (p.dot(up) - h0).abs() <= PLANE_TOL_MM).then_some(h0)
}

fn usable(line: &EdgeLine) -> bool {
    line.kind != EdgeLineKind::Seam && line.points.len() >= 2
}

/// The closed chain through edge line `start`: edges in the same plane across
/// `up` (unit), joined end to end. At a vertex with several such edges the
/// one bounding the same face as the chain so far wins. `None`: the edge does
/// not lie in such a plane or the chain does not close.
pub fn chain_from_edge(lines: &[EdgeLine], start: usize, up: DVec3) -> Option<EdgeChain> {
    let up = up.normalize_or_zero();
    let first = lines.get(start).filter(|l| usable(l))?;
    let h = height_of(first, up)?;
    let in_plane = |l: &EdgeLine| usable(l) && height_of(l, up).is_some_and(|hl| (hl - h).abs() <= PLANE_TOL_MM);
    let near = |a: DVec3, b: DVec3| a.distance(b) <= JOIN_TOL_MM;
    let mut used = vec![false; lines.len()];
    used[start] = true;
    let mut order = vec![start];
    let mut points: Vec<DVec3> = first.points.clone();
    let mut carrier: Vec<u32> = first.faces.clone();
    let origin = points[0];
    // A single closed edge (full circle) is a chain on its own.
    let mut closed = near(*points.last()?, origin) && points.len() > 2;
    while !closed {
        let end = *points.last()?;
        let mut best: Option<(usize, bool, usize)> = None;
        for (i, l) in lines.iter().enumerate() {
            if used[i] || !in_plane(l) {
                continue;
            }
            let (a, b) = (l.points[0], *l.points.last().unwrap());
            let reversed = if near(a, end) {
                false
            } else if near(b, end) {
                true
            } else {
                continue;
            };
            let shared = l.faces.iter().filter(|f| carrier.contains(f)).count();
            if best.is_none_or(|bb| shared > bb.2) {
                best = Some((i, reversed, shared));
            }
        }
        let (i, reversed, _) = best?;
        used[i] = true;
        order.push(i);
        let mut pts = lines[i].points.clone();
        if reversed {
            pts.reverse();
        }
        points.extend(pts.into_iter().skip(1));
        let common: Vec<u32> = carrier.iter().copied().filter(|f| lines[i].faces.contains(f)).collect();
        if !common.is_empty() {
            carrier = common;
        }
        closed = near(*points.last()?, origin);
        if order.len() > lines.len() {
            return None;
        }
    }
    points.pop();
    if points.len() < 3 {
        return None;
    }
    // Carrier: the faces every edge bounds (none: a loop without a common face).
    let carrier_faces: Vec<u32> =
        carrier.into_iter().filter(|f| order.iter().all(|&i| lines[i].faces.contains(f))).collect();
    let mut wall_faces: Vec<u32> = order
        .iter()
        .flat_map(|&i| lines[i].faces.iter().copied())
        .filter(|f| !carrier_faces.contains(f))
        .collect();
    wall_faces.sort_unstable();
    wall_faces.dedup();
    Some(EdgeChain { lines: order, points, closed: true, height: h, carrier_faces, wall_faces })
}

/// The closed loop of edges through edge line `start` that all bound the
/// face `on` (the edge of an opening in a round wall: in no plane).
pub fn loop_on_face(lines: &[EdgeLine], start: usize, on: u32) -> Option<EdgeChain> {
    let bounds = |l: &EdgeLine| usable(l) && l.faces.contains(&on);
    let near = |a: DVec3, b: DVec3| a.distance(b) <= JOIN_TOL_MM;
    let first = lines.get(start).filter(|l| bounds(l))?;
    let mut order = vec![start];
    let mut points = first.points.clone();
    while points.len() < 3 || !near(points[0], *points.last()?) {
        let end = *points.last()?;
        let (i, reversed) = lines.iter().enumerate().filter(|(i, l)| !order.contains(i) && bounds(l)).find_map(|(i, l)| {
            let (a, b) = (l.points[0], *l.points.last()?);
            if near(a, end) { Some((i, false)) } else { near(b, end).then_some((i, true)) }
        })?;
        order.push(i);
        let mut pts = lines[i].points.clone();
        if reversed {
            pts.reverse();
        }
        points.extend(pts.into_iter().skip(1));
    }
    points.pop();
    let mut wall_faces: Vec<u32> = order.iter().flat_map(|&i| lines[i].faces.iter().copied()).filter(|f| *f != on).collect();
    wall_faces.sort_unstable();
    wall_faces.dedup();
    (points.len() >= 3).then_some(EdgeChain { lines: order, points, closed: true, height: 0.0, carrier_faces: vec![on], wall_faces })
}

/// Largest turn between two edges for a tangent run [deg].
const TANGENT_DEG: f64 = 10.0;

/// The run of edges through edge line `start` in its plane across `up`
/// (unit), joined end to end in both directions as far as they go — or, with
/// `tangent_only`, only across tangent joins (≤ 10°). `allow`: only these
/// edge lines. At a vertex with several such edges the one bounding the same
/// face as the run so far wins (then the straighter one). Closed when the
/// run comes back to its start.
pub fn edge_run(lines: &[EdgeLine], start: usize, up: DVec3, tangent_only: bool, allow: Option<&[usize]>) -> Option<EdgeChain> {
    let up = up.normalize_or_zero();
    let first = lines.get(start).filter(|l| usable(l))?;
    let h = height_of(first, up)?;
    let ok = |i: usize, l: &EdgeLine| {
        usable(l)
            && height_of(l, up).is_some_and(|hl| (hl - h).abs() <= PLANE_TOL_MM)
            && allow.is_none_or(|a| a.contains(&i))
    };
    let near = |a: DVec3, b: DVec3| a.distance(b) <= JOIN_TOL_MM;
    let mut used = vec![false; lines.len()];
    used[start] = true;
    let mut points: Vec<DVec3> = first.points.clone();
    let mut carrier: Vec<u32> = first.faces.clone();
    let mut closed = points.len() > 2 && near(points[0], *points.last()?);
    let mut fwd: Vec<usize> = Vec::new();
    let mut back: Vec<usize> = Vec::new();
    for pass in 0..2 {
        if closed {
            break;
        }
        if pass == 1 {
            points.reverse();
        }
        loop {
            let n = points.len();
            let (end, prev) = (points[n - 1], points[n - 2]);
            let t_end = (end - prev).normalize_or_zero();
            let mut best: Option<(usize, bool, usize, f64)> = None;
            for (i, l) in lines.iter().enumerate() {
                if used[i] || !ok(i, l) {
                    continue;
                }
                let (a, b) = (l.points[0], *l.points.last().unwrap());
                let reversed = if near(a, end) {
                    false
                } else if near(b, end) {
                    true
                } else {
                    continue;
                };
                let next = if reversed { l.points[l.points.len() - 2] } else { l.points[1] };
                let turn = t_end.dot((next - end).normalize_or_zero()).clamp(-1.0, 1.0).acos().to_degrees();
                if tangent_only && turn > TANGENT_DEG {
                    continue;
                }
                let shared = l.faces.iter().filter(|f| carrier.contains(f)).count();
                if best.is_none_or(|bb| shared > bb.2 || (shared == bb.2 && turn < bb.3)) {
                    best = Some((i, reversed, shared, turn));
                }
            }
            let Some((i, reversed, _, _)) = best else {
                break;
            };
            used[i] = true;
            if pass == 0 { fwd.push(i) } else { back.push(i) }
            let mut pts = lines[i].points.clone();
            if reversed {
                pts.reverse();
            }
            points.extend(pts.into_iter().skip(1));
            let common: Vec<u32> = carrier.iter().copied().filter(|f| lines[i].faces.contains(f)).collect();
            if !common.is_empty() {
                carrier = common;
            }
            if near(*points.last()?, points[0]) {
                closed = true;
                break;
            }
        }
        if pass == 1 {
            points.reverse();
        }
    }
    let order: Vec<usize> = back.iter().rev().copied().chain(std::iter::once(start)).chain(fwd).collect();
    if closed {
        points.pop();
    }
    if points.len() < 2 || (closed && points.len() < 3) {
        return None;
    }
    let carrier_faces: Vec<u32> =
        carrier.into_iter().filter(|f| order.iter().all(|&i| lines[i].faces.contains(f))).collect();
    let mut wall_faces: Vec<u32> = order
        .iter()
        .flat_map(|&i| lines[i].faces.iter().copied())
        .filter(|f| !carrier_faces.contains(f))
        .collect();
    wall_faces.sort_unstable();
    wall_faces.dedup();
    Some(EdgeChain { lines: order, points, closed, height: h, carrier_faces, wall_faces })
}

/// Fasen (Fall A) of an edge run (body-local, across `up`): the edges of a
/// face facing `up` with walls below them (a convex top edge). The free
/// side is the one away from that face; an open run is turned so the part
/// lies on its right. `stable_key`: the run's edges.
pub fn chamfer_from_chain(
    body: &crate::cad::geometry::CadBody,
    lines: &[EdgeLine],
    chain: &EdgeChain,
    up: DVec3,
    id: crate::scene::object_id::FeatureId,
) -> Result<crate::cam::feature::CamFeature, String> {
    let up = up.normalize_or_zero();
    let face = |local: u32| body.faces.iter().find(|f| f.local_index == local);
    let top = chain
        .carrier_faces
        .iter()
        .filter_map(|&f| face(f))
        .find(|f| {
            f.surface_kind == crate::cad::geometry::CadSurfaceKind::Plane
                && f.normal.normalize_or_zero().dot(up) > 0.999
        })
        .ok_or_else(|| t!("recognition.edge_no_top_face").to_string())?;
    let mid = |f: &crate::cad::geometry::CadFace| f.bounding_box.map_or(f.center, |b| (b.min + b.max) * 0.5);
    // Walls: the other faces along the run (a single edge bounds both its
    // faces, so they are all carriers then).
    let walls: Vec<&crate::cad::geometry::CadFace> = chain
        .wall_faces
        .iter()
        .chain(chain.carrier_faces.iter())
        .filter_map(|&f| face(f))
        .filter(|f| f.id != top.id)
        .collect();
    if walls.is_empty() || walls.iter().any(|f| mid(f).dot(up) > chain.height - PLANE_TOL_MM) {
        return Err(t!("recognition.edge_inner").into());
    }
    // Plane basis across `up`.
    let x_hat = if up.z.abs() < 0.9 { up.cross(DVec3::Z) } else { up.cross(DVec3::X) }.normalize_or_zero();
    let y_hat = up.cross(x_hat).normalize_or_zero();
    let xy = |p: DVec3| (p.dot(x_hat), p.dot(y_hat));
    let (outer, inners) = crate::cad::topology_query::face_wire_polylines(body, top.local_index, 0.01)
        .map_err(|e| t!("recognition.edge_face_above", e = e))?;
    let ring = |w: &[DVec3]| w.iter().map(|p| xy(*p)).collect::<Vec<_>>();
    let (outer, inners) = (ring(&outer), inners.iter().map(|w| ring(w)).collect::<Vec<_>>());
    let in_poly = |q: (f64, f64), r: &[(f64, f64)]| {
        let mut ins = false;
        for i in 0..r.len() {
            let (a, b) = (r[i], r[(i + 1) % r.len()]);
            if (a.1 > q.1) != (b.1 > q.1) && q.0 < a.0 + (q.1 - a.1) * (b.0 - a.0) / (b.1 - a.1) {
                ins = !ins;
            }
        }
        ins
    };
    let in_face = |q: (f64, f64)| in_poly(q, &outer) && !inners.iter().any(|r| in_poly(q, r));
    // Side of the face: probe beside the longest segment.
    let pts = &chain.points;
    let segs = if chain.closed { pts.len() } else { pts.len() - 1 };
    let k = (0..segs)
        .max_by(|&i, &j| {
            let l = |i: usize| pts[i].distance(pts[(i + 1) % pts.len()]);
            l(i).total_cmp(&l(j))
        })
        .ok_or_else(|| t!("recognition.edge_no_length").to_string())?;
    let (a, b) = (pts[k], pts[(k + 1) % pts.len()]);
    let left = up.cross(b - a).normalize_or_zero();
    let m = (a + b) * 0.5;
    const PROBE_MM: f64 = 0.1;
    let part_left = match (in_face(xy(m + left * PROBE_MM)), in_face(xy(m - left * PROBE_MM))) {
        (true, false) => true,
        (false, true) => false,
        _ => return Err(t!("recognition.edge_side_unclear").into()),
    };
    let mut points = pts.clone();
    let part_inside = if chain.closed {
        // Counter-clockwise about `up` with the part on the left: inside.
        let r: Vec<(f64, f64)> = points.iter().map(|p| xy(*p)).collect();
        let area: f64 = (0..r.len()).map(|i| {
            let (p, q) = (r[i], r[(i + 1) % r.len()]);
            p.0 * q.1 - q.0 * p.1
        }).sum();
        (area > 0.0) == part_left
    } else {
        if part_left {
            points.reverse();
        }
        true
    };
    let len: f64 = (0..segs).map(|i| pts[i].distance(pts[(i + 1) % pts.len()])).sum();
    let n = points.len() as f64;
    let centre = points.iter().fold(DVec3::ZERO, |s, p| s + *p / n);
    let mut feat = crate::cam::feature::CamFeature::contour(
        id,
        t!("recognition.edge", len = format!("{len:.1}")),
        body.id,
        walls.iter().map(|f| f.id).collect(),
        centre,
        up,
        len,
        chain.closed,
        body.bounding_box,
        1.0,
    );
    feat.kind = crate::cam::feature::FeatureKind::Chamfer;
    feat.recognition = crate::cam::feature::RecognitionStatus::Manual;
    feat.dimensions.primary = len;
    feat.dimensions.secondary = 0.0;
    feat.dimensions.depth = 0.0;
    feat.boundary_polyline = points;
    feat.stable_key = edge_key(body.id, lines, chain);
    feat.chamfer = Some(crate::cam::feature::ChamferGeom {
        part_inside,
        model_width: None,
        model_half_angle_deg: None,
        open: !chain.closed,
    });
    Ok(feat)
}

/// Prefix of the stable key of an edge-run chamfer feature.
pub const EDGE_KEY_PREFIX: &str = "edge.";

/// Stable key of an edge run (Fasen): body and its sorted edge indices.
pub fn edge_key(body: crate::scene::object_id::BodyId, lines: &[EdgeLine], chain: &EdgeChain) -> String {
    let mut edges: Vec<i32> = chain.lines.iter().map(|&i| lines[i].edge_index).collect();
    edges.sort_unstable();
    format!("{EDGE_KEY_PREFIX}{}.{}", body.0, edges.iter().map(|e| e.to_string()).collect::<Vec<_>>().join("-"))
}

/// Edge lines of an edge-run key of `body` (empty: another key or body).
pub fn lines_of_edge_key(body: crate::scene::object_id::BodyId, lines: &[EdgeLine], key: &str) -> Vec<usize> {
    let Some(rest) = key.strip_prefix(&format!("{EDGE_KEY_PREFIX}{}.", body.0)) else {
        return Vec::new();
    };
    let edges: Vec<i32> = rest.split('-').filter_map(|e| e.parse().ok()).collect();
    lines.iter().enumerate().filter(|(_, l)| l.edge_index >= 0 && edges.contains(&l.edge_index)).map(|(i, _)| i).collect()
}

/// Contour feature from a chain (outline across `up`, unit, body-local):
/// - walls below the chain (its top edge): cut from the chain plane down to
///   the body bottom, as far as no body section lies outside the outline
///   (the recognised outer contour's rule);
/// - walls above it (the bottom edge of a step or boss): from the top of
///   those walls down to the chain.
///
/// The outline lies at the top of the cut; `stable_key` names the chain's
/// edges, so the same chain is the same feature.
pub fn contour_from_chain(
    body: &crate::cad::geometry::CadBody,
    lines: &[EdgeLine],
    chain: &EdgeChain,
    up: DVec3,
    id: crate::scene::object_id::FeatureId,
) -> Result<crate::cam::feature::CamFeature, String> {
    let up = up.normalize_or_zero();
    let face = |local: u32| body.faces.iter().find(|f| f.local_index == local);
    // Walls: every face along the chain standing across the axis (a single
    // closed edge shares both its faces with itself).
    let walls: Vec<&crate::cad::geometry::CadFace> = chain
        .wall_faces
        .iter()
        .chain(chain.carrier_faces.iter())
        .filter_map(|&f| face(f))
        .filter(|f| f.normal.normalize_or_zero().dot(up).abs() < 0.5)
        .collect();
    if walls.is_empty() {
        return Err(t!("recognition.chain_no_wall").into());
    }
    let mid = |f: &crate::cad::geometry::CadFace| f.bounding_box.map_or(f.center, |b| (b.min + b.max) * 0.5);
    let above = walls.iter().filter(|f| mid(f).dot(up) > chain.height + PLANE_TOL_MM).count();
    let walls_above = above * 2 > walls.len();
    let bb = body.bounding_box.ok_or_else(|| t!("recognition.body_no_extent").to_string())?;
    let n = chain.points.len() as f64;
    let centroid = chain.points.iter().fold(DVec3::ZERO, |s, p| s + *p / n);
    // An opening (window, cut-out, pocket rim): the part lies outside the
    // chain. The flat face along the chain lies inside it for an outer
    // contour seen from above and outside it for an opening; a floor (walls
    // above the chain) the other way round. A face looking down (the part's
    // underside) has its material above: the other way round again.
    let opening = chain.closed && carrier_inside(body, chain, up).is_some_and(|(inside, looks_up)| inside == (walls_above == looks_up));
    let lowest = |f: &crate::cad::geometry::CadFace| {
        f.bounding_box.map_or(f.center.dot(up), |b| {
            (0..8)
                .map(|i| {
                    let pick = |bit: usize, lo: f64, hi: f64| if i & bit == 0 { lo } else { hi };
                    DVec3::new(pick(1, b.min.x, b.max.x), pick(2, b.min.y, b.max.y), pick(4, b.min.z, b.max.z)).dot(up)
                })
                .fold(f64::INFINITY, f64::min)
        })
    };
    let (top, depth, outline) = if opening && !walls_above {
        // Down the opening's walls (through a wall: to its other side).
        let bottom = walls.iter().map(|f| lowest(f)).fold(f64::INFINITY, f64::min);
        (chain.height, chain.height - bottom, chain.points.clone())
    } else if walls_above {
        let top = walls
            .iter()
            .map(|f| {
                f.bounding_box.map_or(f.center.dot(up), |b| {
                    (0..8)
                        .map(|i| {
                            let pick = |bit: usize, lo: f64, hi: f64| if i & bit == 0 { lo } else { hi };
                            DVec3::new(pick(1, b.min.x, b.max.x), pick(2, b.min.y, b.max.y), pick(4, b.min.z, b.max.z))
                                .dot(up)
                        })
                        .fold(f64::NEG_INFINITY, f64::max)
                })
            })
            .fold(f64::NEG_INFINITY, f64::max);
        let lift = up * (top - chain.height);
        (top, top - chain.height, chain.points.iter().map(|p| *p + lift).collect::<Vec<_>>())
    } else {
        let center = centroid + up * (chain.height - centroid.dot(up));
        let d = super::contours::outline_depth(body, &bb, center, up, &chain.points);
        (chain.height, d, chain.points.clone())
    };
    if depth <= 1e-6 {
        return Err(t!("recognition.chain_no_depth").into());
    }
    let position = centroid + up * (top - centroid.dot(up));
    let (_, a, b) = super::wire_poly::outline_box(&outline, up).ok_or_else(|| t!("recognition.chain_no_depth").to_string())?;
    let (big, small) = (format!("{:.0}", a.max(b)), format!("{:.0}", a.min(b)));
    let name = if opening {
        t!("recognition.inner_contour_selection", a = big, b = small)
    } else {
        t!("recognition.contour_selection", a = big, b = small)
    };
    let mut feat = crate::cam::feature::CamFeature::contour(
        id,
        name,
        body.id,
        walls.iter().map(|f| f.id).collect(),
        position,
        up,
        a.max(b),
        true,
        Some(bb),
        1.0,
    );
    feat.dimensions.primary = a.max(b);
    feat.dimensions.secondary = a.min(b);
    feat.dimensions.depth = depth;
    feat.boundary_polyline = outline;
    feat.recognition = crate::cam::feature::RecognitionStatus::Manual;
    feat.stable_key = chain_key(body.id, lines, chain);
    feat.inner_contour = opening;
    Ok(feat)
}

/// Whether the flat face along a closed chain (across `up`) lies inside the
/// chain: probed just beside its longest segment on both sides; and whether
/// the face looks along `up`. `None`: no such face or no clear side.
fn carrier_inside(body: &crate::cad::geometry::CadBody, chain: &EdgeChain, up: DVec3) -> Option<(bool, bool)> {
    let carrier = chain
        .carrier_faces
        .iter()
        .chain(chain.wall_faces.iter())
        .filter_map(|&l| body.faces.iter().find(|f| f.local_index == l))
        .find(|f| f.surface_kind.is_planar() && f.normal.normalize_or_zero().dot(up).abs() > 0.999)?;
    let x_hat = if up.z.abs() < 0.9 { up.cross(DVec3::Z) } else { up.cross(DVec3::X) }.normalize_or_zero();
    let y_hat = up.cross(x_hat).normalize_or_zero();
    let xy = |p: DVec3| (p.dot(x_hat), p.dot(y_hat));
    let (outer, inners) = crate::cad::topology_query::face_wire_polylines(body, carrier.local_index, 0.01).ok()?;
    let ring = |w: &[DVec3]| w.iter().map(|p| xy(*p)).collect::<Vec<_>>();
    let (outer, inners) = (ring(&outer), inners.iter().map(|w| ring(w)).collect::<Vec<_>>());
    let in_poly = |q: (f64, f64), r: &[(f64, f64)]| {
        let mut ins = false;
        for i in 0..r.len() {
            let (a, b) = (r[i], r[(i + 1) % r.len()]);
            if (a.1 > q.1) != (b.1 > q.1) && q.0 < a.0 + (q.1 - a.1) * (b.0 - a.0) / (b.1 - a.1) {
                ins = !ins;
            }
        }
        ins
    };
    let in_face = |q: (f64, f64)| in_poly(q, &outer) && !inners.iter().any(|r| in_poly(q, r));
    let pts = &chain.points;
    if pts.len() < 3 {
        return None;
    }
    let k = (0..pts.len()).max_by(|&i, &j| {
        let l = |i: usize| pts[i].distance(pts[(i + 1) % pts.len()]);
        l(i).total_cmp(&l(j))
    })?;
    let (a, b) = (pts[k], pts[(k + 1) % pts.len()]);
    // Counter-clockwise about `up`: the inside lies left of the chain.
    let r: Vec<(f64, f64)> = pts.iter().map(|p| xy(*p)).collect();
    let area: f64 = (0..r.len()).map(|i| r[i].0 * r[(i + 1) % r.len()].1 - r[(i + 1) % r.len()].0 * r[i].1).sum();
    let left = up.cross(b - a).normalize_or_zero();
    let inward = if area > 0.0 { left } else { -left };
    let m = (a + b) * 0.5;
    let looks_up = carrier.normal.dot(up) > 0.0;
    const PROBE_MM: f64 = 0.1;
    match (in_face(xy(m + inward * PROBE_MM)), in_face(xy(m - inward * PROBE_MM))) {
        (true, false) => Some((true, looks_up)),
        (false, true) => Some((false, looks_up)),
        _ => None,
    }
}

/// Whether two contours from chains are the same cut: the upper and the lower
/// rim of the same walls give the same outline, top and depth.
pub fn same_cut(a: &crate::cam::feature::CamFeature, b: &crate::cam::feature::CamFeature) -> bool {
    const SAME_MM: f64 = 0.05;
    let up = a.orientation.normalize_or_zero();
    let chain = |f: &crate::cam::feature::CamFeature| f.stable_key.starts_with("chain.") && f.boundary_polyline.len() >= 3;
    let on = |p: DVec3, ring: &[DVec3]| {
        (0..ring.len()).any(|i| {
            let (s, e) = (ring[i], ring[(i + 1) % ring.len()]);
            let d = e - s;
            let t = if d.length_squared() > 0.0 { ((p - s).dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
            (s + d * t).distance(p) <= SAME_MM
        })
    };
    chain(a)
        && chain(b)
        && a.body_id == b.body_id
        && a.inner_contour == b.inner_contour
        && b.orientation.normalize_or_zero().dot(up) > 1.0 - 1e-6
        && (a.dimensions.depth - b.dimensions.depth).abs() <= SAME_MM
        && a.boundary_polyline.iter().all(|p| on(*p, &b.boundary_polyline))
        && b.boundary_polyline.iter().all(|p| on(*p, &a.boundary_polyline))
}

/// Stable key of a chain: body and its sorted edge indices.
pub fn chain_key(body: crate::scene::object_id::BodyId, lines: &[EdgeLine], chain: &EdgeChain) -> String {
    let mut edges: Vec<i32> = chain.lines.iter().map(|&i| lines[i].edge_index).collect();
    edges.sort_unstable();
    format!("chain.{}.{}", body.0, edges.iter().map(|e| e.to_string()).collect::<Vec<_>>().join("-"))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(pts: &[(f64, f64, f64)], faces: &[u32]) -> EdgeLine {
        EdgeLine {
            kind: EdgeLineKind::Sharp,
            points: pts.iter().map(|&(x, y, z)| DVec3::new(x, y, z)).collect(),
            edge_index: 0,
            faces: faces.to_vec(),
        }
    }

    /// Box 10×10×5: top square (face 0 top, walls 1–4), a vertical edge and
    /// the bottom square (face 5 bottom).
    fn box_lines() -> Vec<EdgeLine> {
        vec![
            line(&[(0., 0., 5.), (10., 0., 5.)], &[0, 1]),
            line(&[(10., 10., 5.), (10., 0., 5.)], &[0, 2]),
            line(&[(10., 10., 5.), (0., 10., 5.)], &[0, 3]),
            line(&[(0., 10., 5.), (0., 0., 5.)], &[0, 4]),
            line(&[(0., 0., 0.), (0., 0., 5.)], &[1, 4]),
            line(&[(0., 0., 0.), (10., 0., 0.)], &[5, 1]),
            line(&[(10., 0., 0.), (10., 10., 0.)], &[5, 2]),
            line(&[(10., 10., 0.), (0., 10., 0.)], &[5, 3]),
            line(&[(0., 10., 0.), (0., 0., 0.)], &[5, 4]),
        ]
    }

    #[test]
    fn top_edge_gives_the_top_outline() {
        let c = chain_from_edge(&box_lines(), 1, DVec3::Z).expect("chain");
        assert_eq!(c.lines.len(), 4);
        assert_eq!(c.points.len(), 4);
        assert_eq!(c.height, 5.0);
        assert_eq!(c.carrier_faces, vec![0]);
        assert_eq!(c.wall_faces, vec![1, 2, 3, 4]);
    }

    #[test]
    fn vertical_edge_gives_no_chain() {
        assert!(chain_from_edge(&box_lines(), 4, DVec3::Z).is_none());
    }

    #[test]
    fn bottom_edge_gives_the_bottom_outline() {
        let c = chain_from_edge(&box_lines(), 7, DVec3::Z).expect("chain");
        assert_eq!((c.lines.len(), c.height), (4, 0.0));
        assert_eq!(c.carrier_faces, vec![5]);
    }

    #[test]
    fn open_loop_gives_no_chain() {
        let mut l = box_lines();
        l.remove(2);
        assert!(chain_from_edge(&l, 0, DVec3::Z).is_none());
    }

    /// Alt pick on a box top edge: the edge alone (the corners are not
    /// tangent); without the tangent rule the run closes round the top.
    #[test]
    fn edge_run_tangent_and_full() {
        let l = box_lines();
        let one = edge_run(&l, 1, DVec3::Z, true, None).expect("run");
        assert!(!one.closed);
        assert_eq!((one.lines.clone(), one.points.len()), (vec![1], 2));
        let all = edge_run(&l, 1, DVec3::Z, false, None).expect("run");
        assert!(all.closed);
        assert_eq!(all.lines.len(), 4);
        assert_eq!(all.points.len(), 4);
    }

    /// A loop missing an edge: the run goes both ways from the start edge and
    /// stays open, in order end to end.
    #[test]
    fn edge_run_open_both_ways() {
        let mut l = box_lines();
        l.remove(2);
        let r = edge_run(&l, 0, DVec3::Z, false, None).expect("run");
        assert!(!r.closed);
        assert_eq!(r.lines.len(), 3);
        assert_eq!(r.points.len(), 4);
        for w in r.points.windows(2) {
            assert!((w[0] - w[1]).length() > 9.9, "{:?}", r.points);
        }
        // Restricted to two edges: only those.
        let two = edge_run(&l, 0, DVec3::Z, false, Some(&[0, 1])).expect("run");
        assert_eq!(two.lines.len(), 2);
    }

    #[test]
    fn full_circle_is_a_chain_on_its_own() {
        let pts: Vec<(f64, f64, f64)> = (0..=24)
            .map(|i| {
                let a = i as f64 / 24.0 * std::f64::consts::TAU;
                (5.0 * a.cos(), 5.0 * a.sin(), 3.0)
            })
            .collect();
        let c = chain_from_edge(&[line(&pts, &[0, 1])], 0, DVec3::Z).expect("chain");
        assert_eq!((c.lines.len(), c.points.len()), (1, 24));
    }
}

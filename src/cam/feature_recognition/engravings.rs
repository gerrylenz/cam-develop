//! Engraving: narrow flat-bottomed grooves read from world +Z (accepted
//! 2026-12-06, plan 2). With a rotary axis the other directions come from
//! [`super::directional`].
//!
//! A stroke floor is a planar face looking up whose neighbours are all walls
//! (planar, parallel to Z, meeting it concavely) rising at most
//! [`MAX_DEPTH_MM`] above it, its stroke width (twice the median distance of
//! the centre line to the outline) at most [`MAX_WIDTH_MM`]. Touching strokes are one face (one
//! character); characters on the same floor plane closer than twice their
//! height form one engraving.
//!
//! Feature data: `boundary_polyline` = the first character's outer ring,
//! `inner_boundary_polylines` = every floor ring of every character (outer
//! rings counter-clockwise, holes clockwise seen from +Z), at floor height;
//! `dimensions` = (extent, stroke width, depth).

use std::collections::HashSet;

use glam::DVec3;

use crate::cad::geometry::{CadBody, CadDocument, CadFace};
use crate::cam::feature::{CamFeature, FeatureDimensions, FeatureKind};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{FaceId, FeatureId, IdGenerator};

use super::graph::{Convexity, FaceGraph};

/// Deepest groove still read as engraving [mm] (assumption, plan 2).
pub const MAX_DEPTH_MM: f64 = 2.0;
/// Widest stroke still read as engraving [mm] (assumption, plan 2).
pub const MAX_WIDTH_MM: f64 = 3.0;

struct Char {
    floors: Vec<FaceId>,
    walls: Vec<FaceId>,
    z: f64,
    depth: f64,
    width: f64,
    rings: Vec<Vec<DVec3>>,
    bb: (f64, f64, f64, f64),
}

fn signed_area(r: &[(f64, f64)]) -> f64 {
    let n = r.len();
    (0..n).map(|i| {
        let (a, b) = (r[i], r[(i + 1) % n]);
        a.0 * b.1 - b.0 * a.1
    })
    .sum::<f64>()
        * 0.5
}

/// Rings oriented for Clipper (outer CCW, holes CW): the ring of largest
/// area is the outer one.
fn oriented(rings: &[Vec<(f64, f64)>]) -> Vec<Vec<(f64, f64)>> {
    let outer = rings
        .iter()
        .enumerate()
        .max_by(|a, b| signed_area(a.1).abs().partial_cmp(&signed_area(b.1).abs()).unwrap_or(std::cmp::Ordering::Equal))
        .map(|(i, _)| i);
    rings
        .iter()
        .enumerate()
        .map(|(i, r)| {
            let mut r = r.clone();
            let ccw = signed_area(&r) > 0.0;
            if (Some(i) == outer) != ccw {
                r.reverse();
            }
            r
        })
        .collect()
}

/// Stroke width: twice the median distance from the centre line (chordal
/// axis) to the outline — joints of slanted strokes hold larger circles
/// than the stroke itself. `None` when wider than [`MAX_WIDTH_MM`] or no
/// centre line.
pub fn stroke_width(rings: &[Vec<(f64, f64)>]) -> Option<f64> {
    let rings = oriented(rings);
    let mut d = crate::cam::toolpath_gen::engraving_axis_distances(&rings);
    if d.is_empty() {
        return None;
    }
    d.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let w = 2.0 * d[d.len() / 2];
    (w > 0.0 && w <= MAX_WIDTH_MM + 1e-6).then_some(w)
}

fn is_floor(f: &CadFace) -> bool {
    f.plane_origin.is_some() && f.normal.normalize_or_zero().z > 1.0 - 1e-6
}

/// One character: coplanar floor faces touching each other (strokes
/// subtracted one by one leave one floor face per stroke), all other
/// neighbours walls parallel to Z meeting the floor concavely.
fn character(
    body: &CadBody,
    g: &FaceGraph,
    floors: &[&CadFace],
    wires: &std::collections::HashMap<u32, (Vec<DVec3>, Vec<Vec<DVec3>>)>,
) -> Option<Char> {
    let ids: HashSet<FaceId> = floors.iter().map(|f| f.id).collect();
    let z = floors[0].center.z;
    let mut walls: Vec<FaceId> = Vec::new();
    let mut depth: f64 = 0.0;
    for f in floors {
        for id in g.neighbors.get(&f.id)?.iter().filter(|id| !ids.contains(id)) {
            let w = body.faces.iter().find(|x| x.id == *id)?;
            if w.plane_origin.is_none() || w.normal.normalize_or_zero().z.abs() > 0.02 {
                return None;
            }
            let concave = g.adjacencies.iter().any(|e| {
                e.convexity == Convexity::Concave && ((e.a == f.id && e.b == *id) || (e.b == f.id && e.a == *id))
            });
            if !concave {
                return None;
            }
            depth = depth.max(w.bounding_box?.max.z - z);
            walls.push(*id);
        }
    }
    walls.sort_by_key(|x| x.0);
    walls.dedup();
    if walls.is_empty() || !(0.05..=MAX_DEPTH_MM + 1e-6).contains(&depth) {
        return None;
    }
    // Floor rings of every face (OCCT wires), merged (Clipper union).
    let mut all: Vec<Vec<(f64, f64)>> = Vec::new();
    for f in floors {
        let Some((outer, inners)) = wires.get(&f.local_index) else {
            return None;
        };
        let loops: Vec<&Vec<DVec3>> = std::iter::once(outer).chain(inners.iter()).collect();
        let flat: Vec<Vec<(f64, f64)>> = loops
            .iter()
            .map(|l| {
                let mut r: Vec<(f64, f64)> = l.iter().map(|p| (p.x, p.y)).collect();
                if r.len() > 1 && (r[0].0 - r[r.len() - 1].0).hypot(r[0].1 - r[r.len() - 1].1) < 1e-9 {
                    r.pop();
                }
                r
            })
            .filter(|r| r.len() >= 3)
            .collect();
        all.extend(oriented(&flat));
    }
    let merged: Vec<Vec<(f64, f64)>> = crate::cam::toolpath_gen::adaptive::offset(&all, 0.0, true)
        .into_iter()
        .filter(|r| r.len() >= 3 && signed_area(r).abs() > 1e-6)
        .collect();
    if merged.is_empty() {
        return None;
    }
    let width = stroke_width(&merged)?;
    let rings: Vec<Vec<DVec3>> = merged
        .iter()
        .map(|r| {
            let mut v: Vec<DVec3> = r.iter().map(|&(x, y)| DVec3::new(x, y, z)).collect();
            v.push(v[0]);
            v
        })
        .collect();
    let xs = merged.iter().flatten().map(|p| p.0);
    let ys = merged.iter().flatten().map(|p| p.1);
    let bb = (
        xs.clone().fold(f64::INFINITY, f64::min),
        xs.fold(f64::NEG_INFINITY, f64::max),
        ys.clone().fold(f64::INFINITY, f64::min),
        ys.fold(f64::NEG_INFINITY, f64::max),
    );
    let mut fl: Vec<FaceId> = floors.iter().map(|f| f.id).collect();
    fl.sort_by_key(|x| x.0);
    Some(Char { floors: fl, walls, z, depth, width, rings, bb })
}

/// Engravings of every body, read from +Z.
pub fn recognize_engravings(doc: &CadDocument, ids: &mut IdGenerator, graphs: &[FaceGraph]) -> Vec<CamFeature> {
    let mut out = Vec::new();
    for (body, g) in doc.bodies.iter().zip(graphs) {
        // Floor faces touching on the same plane form one character.
        let floors: Vec<&CadFace> = body.faces.iter().filter(|f| is_floor(f)).collect();
        let fid: std::collections::HashMap<FaceId, usize> = floors.iter().enumerate().map(|(i, f)| (f.id, i)).collect();
        let mut fp: Vec<usize> = (0..floors.len()).collect();
        fn root(p: &mut [usize], i: usize) -> usize {
            let mut i = i;
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        for (i, f) in floors.iter().enumerate() {
            for nb in g.neighbors.get(&f.id).into_iter().flatten() {
                if let Some(&j) = fid.get(nb) {
                    if (floors[j].center.z - f.center.z).abs() < 1e-6 {
                        let (a, b) = (root(&mut fp, i), root(&mut fp, j));
                        fp[a] = b;
                    }
                }
            }
        }
        let mut sets: std::collections::BTreeMap<usize, Vec<&CadFace>> = std::collections::BTreeMap::new();
        for i in 0..floors.len() {
            let r = root(&mut fp, i);
            sets.entry(r).or_default().push(floors[i]);
        }
        // Cheap tests first; the OCCT wires only for bodies with candidates.
        let candidates: Vec<&Vec<&CadFace>> = sets
            .values()
            .filter(|fl| {
                let ids: HashSet<FaceId> = fl.iter().map(|f| f.id).collect();
                fl.iter().all(|f| {
                    g.neighbors.get(&f.id).is_some_and(|nb| {
                        nb.iter().filter(|id| !ids.contains(id)).all(|id| {
                            body.faces.iter().find(|x| x.id == *id).is_some_and(|w| {
                                w.plane_origin.is_some()
                                    && w.normal.normalize_or_zero().z.abs() <= 0.02
                                    && w.bounding_box.is_some_and(|b| b.max.z - f.center.z <= MAX_DEPTH_MM + 1e-6)
                            })
                        })
                    })
                })
            })
            .collect();
        if candidates.is_empty() {
            continue;
        }
        let Ok(wires) = crate::cad::topology_query::body_face_wires(body, super::wire_poly::DEFAULT_CHORD_TOL_MM) else {
            continue;
        };
        let chars: Vec<Char> = candidates.into_iter().filter_map(|fl| character(body, g, fl, &wires)).collect();
        // Words: same floor plane, gap ≤ 2 × character height (union-find).
        let n = chars.len();
        let mut parent: Vec<usize> = (0..n).collect();
        fn find(p: &mut [usize], i: usize) -> usize {
            let mut i = i;
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        for i in 0..n {
            for j in i + 1..n {
                let (a, b) = (&chars[i], &chars[j]);
                if (a.z - b.z).abs() > 0.01 {
                    continue;
                }
                let h = (a.bb.1 - a.bb.0).max(a.bb.3 - a.bb.2).max((b.bb.1 - b.bb.0).max(b.bb.3 - b.bb.2));
                let gx = (b.bb.0 - a.bb.1).max(a.bb.0 - b.bb.1).max(0.0);
                let gy = (b.bb.2 - a.bb.3).max(a.bb.2 - b.bb.3).max(0.0);
                if gx.hypot(gy) <= 2.0 * h {
                    let (ra, rb) = (find(&mut parent, i), find(&mut parent, j));
                    parent[ra] = rb;
                }
            }
        }
        let mut groups: Vec<Vec<usize>> = Vec::new();
        let mut seen: HashSet<usize> = HashSet::new();
        for i in 0..n {
            let r = find(&mut parent, i);
            if seen.insert(r) {
                let mut members: Vec<usize> = (0..n).filter(|&k| find(&mut parent, k) == r).collect();
                members.sort_by(|&a, &b| chars[a].bb.0.partial_cmp(&chars[b].bb.0).unwrap_or(std::cmp::Ordering::Equal));
                groups.push(members);
            }
        }
        for members in groups {
            let cs: Vec<&Char> = members.iter().map(|&i| &chars[i]).collect();
            let z = cs[0].z;
            let depth = cs.iter().map(|c| c.depth).fold(0.0, f64::max);
            let width = cs.iter().map(|c| c.width).fold(0.0, f64::max);
            let (x0, x1, y0, y1) = cs.iter().fold(
                (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY),
                |a, c| (a.0.min(c.bb.0), a.1.max(c.bb.1), a.2.min(c.bb.2), a.3.max(c.bb.3)),
            );
            let mut f = CamFeature::pocket(
                FeatureId(ids.next()),
                "Gravur",
                body.id,
                cs[0].floors[0],
                DVec3::new(0.5 * (x0 + x1), 0.5 * (y0 + y1), z + depth),
                DVec3::Z,
                (x1 - x0).max(y1 - y0),
                width,
                depth,
                Some(Aabb { min: DVec3::new(x0, y0, z), max: DVec3::new(x1, y1, z + depth) }),
                0.9,
            );
            f.kind = FeatureKind::Engraving;
            f.dimensions = FeatureDimensions { primary: (x1 - x0).max(y1 - y0), secondary: width, depth };
            f.name = t!(
                "recognition.engraving",
                n = cs.len(),
                width = format!("{width:.1}"),
                depth = format!("{depth:.1}")
            );
            f.face_ids = cs.iter().flat_map(|c| c.floors.iter().copied().chain(c.walls.iter().copied())).collect();
            f.face_ids.sort_by_key(|x| x.0);
            f.face_ids.dedup();
            f.boundary_polyline = cs[0].rings[0].clone();
            f.inner_boundary_polylines = cs.iter().flat_map(|c| c.rings.iter().cloned()).collect();
            out.push(f);
        }
    }
    out
}

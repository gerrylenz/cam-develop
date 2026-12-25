//! Attributed adjacency graph (AAG) over B-Rep faces (Phase 51).
//!
//! Edges shared by two faces are tagged convex / concave / smooth using
//! outward face normals (Joshi & Chang style).

use crate::geometry::portable::PlaneLength;
use crate::cad::geometry::{CadBody, CadFace};
use crate::scene::object_id::FaceId;
use glam::DVec3;
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Convexity {
    Convex,
    Concave,
    Smooth,
}

#[derive(Debug, Clone)]
pub struct FaceAdj {
    pub a: FaceId,
    pub b: FaceId,
    pub convexity: Convexity,
}

#[derive(Debug, Clone, Default)]
pub struct FaceGraph {
    pub adjacencies: Vec<FaceAdj>,
    /// face → neighboring faces
    pub neighbors: HashMap<FaceId, Vec<FaceId>>,
}

impl FaceGraph {
    pub fn concave_neighbors(&self, id: FaceId) -> Vec<FaceId> {
        self.adjacencies
            .iter()
            .filter(|e| e.convexity == Convexity::Concave && (e.a == id || e.b == id))
            .map(|e| if e.a == id { e.b } else { e.a })
            .collect()
    }
}

/// Build AAG from a classified body by matching shared edge endpoints.
pub fn build_face_graph(body: &CadBody) -> FaceGraph {
    let Ok(shape) = body.occt_shape.to_shape() else {
        return FaceGraph::default();
    };

    // local_index → FaceId (extract_faces / Shape::faces order)
    let mut by_local: HashMap<u32, FaceId> = HashMap::new();
    let mut normals: HashMap<FaceId, DVec3> = HashMap::new();
    let mut centers: HashMap<FaceId, DVec3> = HashMap::new();
    for f in &body.faces {
        by_local.insert(f.local_index, f.id);
        normals.insert(f.id, f.normal.normalize_or_zero());
        centers.insert(f.id, f.center);
    }

    // edge key → list of (FaceId, mid)
    let mut edge_map: HashMap<(i64, i64, i64, i64, i64, i64), Vec<(FaceId, DVec3)>> =
        HashMap::new();

    for (local_index, face) in shape.faces().enumerate() {
        let Some(&fid) = by_local.get(&(local_index as u32)) else {
            continue;
        };
        for edge in face.edges() {
            let a = edge.start_point();
            let b = edge.end_point();
            let key = edge_key(a, b);
            let mid = (a + b) * 0.5;
            edge_map.entry(key).or_default().push((fid, mid));
        }
    }

    let mut adjacencies = Vec::new();
    let mut seen_pairs: HashSet<(u64, u64)> = HashSet::new();
    let mut neighbors: HashMap<FaceId, Vec<FaceId>> = HashMap::new();

    // Always in the same order (a HashMap's changes from run to run).
    let mut edges: Vec<_> = edge_map.into_iter().collect();
    edges.sort_unstable_by_key(|e| e.0);
    for (_, faces) in &edges {
        if faces.len() < 2 {
            continue;
        }
        // Unique face pairs on this edge
        for i in 0..faces.len() {
            for j in (i + 1)..faces.len() {
                let (fa, mid) = faces[i];
                let (fb, _) = faces[j];
                if fa == fb {
                    continue;
                }
                let pair = ordered_pair(fa, fb);
                if !seen_pairs.insert(pair) {
                    continue;
                }
                let n1 = normals.get(&fa).copied().unwrap_or(DVec3::Z);
                let n2 = normals.get(&fb).copied().unwrap_or(DVec3::Z);
                let c1 = centers.get(&fa).copied().unwrap_or(mid);
                let c2 = centers.get(&fb).copied().unwrap_or(mid);
                let convexity = classify_convexity(n1, c1, n2, c2, mid);
                adjacencies.push(FaceAdj {
                    a: fa,
                    b: fb,
                    convexity,
                });
                neighbors.entry(fa).or_default().push(fb);
                neighbors.entry(fb).or_default().push(fa);
            }
        }
    }

    FaceGraph {
        adjacencies,
        neighbors,
    }
}

fn ordered_pair(a: FaceId, b: FaceId) -> (u64, u64) {
    let x = a.0;
    let y = b.0;
    if x <= y { (x, y) } else { (y, x) }
}

fn quant(v: f64) -> i64 {
    (v * 1000.0).round() as i64
}

fn edge_key(a: DVec3, b: DVec3) -> (i64, i64, i64, i64, i64, i64) {
    let qa = (quant(a.x), quant(a.y), quant(a.z));
    let qb = (quant(b.x), quant(b.y), quant(b.z));
    if qa <= qb {
        (qa.0, qa.1, qa.2, qb.0, qb.1, qb.2)
    } else {
        (qb.0, qb.1, qb.2, qa.0, qa.1, qa.2)
    }
}

/// Outward normals: concave (depression) when both face centers lie on the
/// positive side of the opposite normal (into the solid wedge).
fn classify_convexity(n1: DVec3, c1: DVec3, n2: DVec3, c2: DVec3, mid: DVec3) -> Convexity {
    if n1.dot(n2) > 0.98 {
        return Convexity::Smooth;
    }
    // Vector from edge mid toward each face center (approximately in-face).
    let v1 = (c1 - mid).normalize_or_zero();
    let v2 = (c2 - mid).normalize_or_zero();
    // For convex outer corners, each center is "behind" the other normal.
    let s1 = n2.dot(v1);
    let s2 = n1.dot(v2);
    // Concave notch: centers sit in front of the neighboring outward normal.
    if s1 > 0.05 && s2 > 0.05 {
        Convexity::Concave
    } else if s1 < -0.05 && s2 < -0.05 {
        Convexity::Convex
    } else {
        // Fallback: angle between normals
        if n1.dot(n2) < 0.0 {
            Convexity::Concave
        } else {
            Convexity::Convex
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::geometry::{CadShapeKind, OcctShapeHandle};
    use crate::cad::surface_query::classify_body_surfaces;
    use crate::cad::topology::{aabb_of, extract_faces};
    use crate::scene::object_id::{BodyId, IdGenerator, MeshId};
    use opencascade::primitives::Shape;

    #[test]
    fn box_has_twelve_convex_adjacencies() {
        let shape = Shape::box_with_dimensions(20.0, 10.0, 5.0);
        let bb = aabb_of(&shape);
        let handle = OcctShapeHandle::from_shape(&shape).unwrap();
        let mut ids = IdGenerator::new();
        let body_id = BodyId(ids.next());
        let faces = extract_faces(&shape, body_id, &mut ids);
        let mut body = CadBody {
            id: body_id,
            name: "box".into(),
            assembly_id: None,
            shape_kind: CadShapeKind::Solid,
            faces,
            edges: Vec::new(),
            vertices: Vec::new(),
            mesh_id: Some(MeshId(ids.next())),
            bounding_box: bb,
            triangle_count: 0,
            vertex_count: 0,
            surface_area: 0.0,
            volume: None,
            occt_shape: handle,
            relief: None,
        };
        classify_body_surfaces(&mut body).unwrap();
        let g = build_face_graph(&body);
        assert_eq!(body.faces.len(), 6);
        assert!(
            g.adjacencies.len() >= 12,
            "box should have 12 edges, got {}",
            g.adjacencies.len()
        );
        let convex = g
            .adjacencies
            .iter()
            .filter(|e| e.convexity == Convexity::Convex)
            .count();
        assert!(
            convex >= 8,
            "most box edges convex, got convex={convex} total={}",
            g.adjacencies.len()
        );
    }
}

/// For a horizontal planar face: `Some(true)` when its neighbouring walls
/// rise above it (the floor of a cavity open upward), `Some(false)` when they
/// hang below it (a ceiling — the floor of a cavity open downward, seen from
/// the other side); with walls on both sides the widest one (the outer wall)
/// decides. `None`: no wall next to it.
pub fn walls_rise_above(face: &CadFace, body: &CadBody, g: &FaceGraph) -> Option<bool> {
    const EPS: f64 = 0.05;
    let z = face.center.z;
    let (mut above, mut below) = (0usize, 0usize);
    // Mixed (a floor with a hole, a counterbore ring): the outer wall — the
    // widest in XY — bounds the cavity and decides.
    let mut outer: Option<(f64, bool)> = None;
    for id in g.neighbors.get(&face.id).into_iter().flatten() {
        let Some(bb) = wall_bounds(body, *id) else { continue };
        let side = if bb.max.z > z + EPS && bb.min.z >= z - EPS {
            above += 1;
            true
        } else if bb.min.z < z - EPS && bb.max.z <= z + EPS {
            below += 1;
            false
        } else {
            continue;
        };
        let width = (bb.max.x - bb.min.x).plane_len(bb.max.y - bb.min.y);
        if outer.is_none_or(|(w, _)| width > w + 1e-6) {
            outer = Some((width, side));
        }
    }
    match (above, below) {
        (a, 0) if a > 0 => Some(true),
        (0, b) if b > 0 => Some(false),
        (0, 0) => None,
        _ => outer.map(|(_, up)| up),
    }
}

/// Share of a face's footprint a face of the part looking down above it
/// must cover for it to be out of the spindle's reach from above.
const COVERED_SHARE: f64 = 0.5;

/// A face looking up (world +Z) over which the part itself lies (2026-12-23):
/// a plane face of the part looking down (level or slanted), above it,
/// covers at least
/// [`COVERED_SHARE`] of its footprint — the wall of a cavity open to the
/// side (a pocket in a side face once the part lies on another one), not
/// the floor of one open upward.
pub fn covered_from_above(face: &CadFace, body: &CadBody) -> bool {
    let Some(fb) = face.bounding_box else { return false };
    if !face.surface_kind.is_planar() || face.normal.normalize_or_zero().z < 0.98 {
        return false;
    }
    let area = (fb.max.x - fb.min.x) * (fb.max.y - fb.min.y);
    if area <= 1e-9 {
        return false;
    }
    let z = fb.max.z;
    body.faces.iter().any(|c| {
        let Some(cb) = c.bounding_box else { return false };
        // Looking down, level or slanted, all of it at or above the face.
        if c.id == face.id || !c.surface_kind.is_planar() || c.normal.normalize_or_zero().z > -0.3 || cb.min.z < z - 0.05 || cb.max.z <= z + 0.05 {
            return false;
        }
        let w = (fb.max.x.min(cb.max.x) - fb.min.x.max(cb.min.x)).max(0.0);
        let h = (fb.max.y.min(cb.max.y) - fb.min.y.max(cb.min.y)).max(0.0);
        w * h >= COVERED_SHARE * area
    })
}

/// Bounds of neighbour `id` when it is a wall: a near-vertical plane or a
/// cylinder with a vertical axis (world +Z spindle).
fn wall_bounds(body: &CadBody, id: FaceId) -> Option<crate::geometry::bounding_box::Aabb> {
    let nb = body.faces.iter().find(|f| f.id == id)?;
    let wall = match nb.surface_kind {
        crate::cad::geometry::CadSurfaceKind::Plane => nb.normal.normalize_or_zero().z.abs() < 0.3,
        crate::cad::geometry::CadSurfaceKind::Cylinder => {
            nb.cylinder_axis.is_some_and(|a| a.normalize_or_zero().z.abs() > 0.95)
        }
        _ => false,
    };
    nb.bounding_box.filter(|_| wall)
}

/// Depth of the recess whose floor is `face`: the highest top of the walls
/// rising from it, minus the floor height. `None` without a rising wall.
pub fn rising_wall_height(face: &CadFace, body: &CadBody, g: &FaceGraph) -> Option<f64> {
    const EPS: f64 = 0.05;
    let z = face.center.z;
    g.neighbors
        .get(&face.id)
        .into_iter()
        .flatten()
        .filter_map(|id| wall_bounds(body, *id))
        .filter(|bb| bb.max.z > z + EPS && bb.min.z >= z - EPS)
        .map(|bb| bb.max.z - z)
        .reduce(f64::max)
}

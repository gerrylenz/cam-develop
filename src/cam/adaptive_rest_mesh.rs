//! Adaptive restmesh (Phase 11.4) — derived display mesh from occupancy + octree.
//!
//! # Method
//!
//! Same greedy occupancy boundary faces as [`RestVolume3D::to_voxel_render_mesh`], with
//! **octree-guided coplanar rectangle merge** on faces whose occupied cell lies in a
//! [`NodeState::Full`] leaf. Mixed / Empty-adjacent complex cells stay unit quads
//! (local uniform fallback).
//!
//! - Material boundaries come only from `RestVolume3D.occupied[]`.
//! - No leaf-AABB surfaces, no Mixed homogenization via `occupied` hint.
//! - Geometry lies on the same cell-grid planes as the uniform mesh (deviation 0).
//! - Productive session render path is unchanged — this is a parallel derived API.

use crate::cad::geometry::RenderMeshData;
use crate::cam::occupancy_leaf_index::OccupancyToLeafIndex;
use crate::cam::octree::AdaptiveOctree;
use crate::cam::rest_volume3d::{MeshTopologyStats, RestVolume3D};
use crate::scene::object_id::{BodyId, MeshId};
use glam::{DVec3, dvec3};
use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

/// When true, T-junction split uses the Phase-11.5 naive O(T·V) scan (A/B only).
static TJ_NAIVE_MODE: AtomicBool = AtomicBool::new(false);

/// Enable/disable naive T-junction path for profiling A/B (not for production).
pub fn set_tjunction_naive_mode(naive: bool) {
    TJ_NAIVE_MODE.store(naive, Ordering::Relaxed);
}

/// A priori error budget for Phase 11.4 coplanar-merge adaptive mesh.
pub struct AdaptiveMeshBudgets {
    /// Max Hausdorff-style deviation vs uniform grid surface [mm].
    pub max_geom_dev_mm: f64,
    /// |V_mesh − V_occ| / max(V_occ, ε)
    pub max_rel_volume_err: f64,
}

impl AdaptiveMeshBudgets {
    pub const PHASE114: Self = Self {
        max_geom_dev_mm: 0.0, // coplanar merge keeps identical surface
        max_rel_volume_err: 1e-6,
    };
}

#[derive(Debug, Clone, Default)]
pub struct AdaptiveMeshMetrics {
    pub build_ms: f64,
    pub vertices: usize,
    pub triangles: usize,
    pub unit_quads: usize,
    pub merged_rects: usize,
    pub cells_in_full_leaves: usize,
    pub cells_uniform_fallback: usize,
    pub approx_bytes: usize,
    /// Detailed phase timings / counters when profiling is enabled.
    pub profile: Option<AdaptiveMeshProfile>,
}

/// Phase-11.6 detailed profile of [`to_adaptive_render_mesh`] (optional).
#[derive(Debug, Clone, Default)]
pub struct AdaptiveMeshProfile {
    pub cell_leaf_ms: f64,
    pub exposed_faces_ms: f64,
    pub group_ms: f64,
    pub greedy_merge_and_emit_ms: f64,
    pub emit_unit_ms: f64,
    pub tjunction_ms: f64,
    pub occupied_cells: usize,
    pub mergeable_faces: usize,
    pub unit_faces: usize,
    pub face_groups: usize,
    pub find_leaf_calls: usize,
    pub index_build_ms: f64,
    pub index_bytes: usize,
    pub multi_leaf_cells: usize,
    pub tjunction_passes: usize,
    pub tjunction_edge_checks: usize,
    pub tjunction_vertex_scans: usize,
    pub tjunction_edges_split: usize,
    pub tjunction_extra_verts: usize,
    pub tris_before_tjunction: usize,
    pub tris_after_tjunction: usize,
    pub verts_before_tjunction: usize,
}

#[derive(Debug, Clone)]
pub struct AdaptiveMeshCompare {
    pub uniform: MeshTopoVol,
    pub adaptive: MeshTopoVol,
    pub max_geom_dev_mm: f64,
    pub mean_geom_dev_mm: f64,
    pub rel_volume_err: f64,
    pub occ_volume_mm3: f64,
    pub budgets_ok: bool,
}

#[derive(Debug, Clone)]
pub struct MeshTopoVol {
    pub vertices: usize,
    pub triangles: usize,
    pub degenerate: usize,
    pub non_manifold: usize,
    pub boundary_edges: usize,
    pub volume_mm3: f64,
    pub build_ms: f64,
    pub approx_bytes: usize,
}

/// Build adaptive restmesh from authoritative occupancy + derived octree.
pub fn to_adaptive_render_mesh(
    vol: &RestVolume3D,
    tree: &AdaptiveOctree,
    mesh_id: MeshId,
) -> (RenderMeshData, AdaptiveMeshMetrics) {
    to_adaptive_render_mesh_ex(vol, tree, mesh_id, false)
}

/// Like [`to_adaptive_render_mesh`], optionally collecting [`AdaptiveMeshProfile`].
pub fn to_adaptive_render_mesh_ex(
    vol: &RestVolume3D,
    tree: &AdaptiveOctree,
    mesh_id: MeshId,
    collect_profile: bool,
) -> (RenderMeshData, AdaptiveMeshMetrics) {
    let index = OccupancyToLeafIndex::build(vol, tree);
    to_adaptive_render_mesh_with_index(vol, tree, &index, mesh_id, collect_profile)
}

/// Adaptive mesh using a prebuilt [`OccupancyToLeafIndex`] (index build timed separately).
pub fn to_adaptive_render_mesh_with_index(
    vol: &RestVolume3D,
    tree: &AdaptiveOctree,
    index: &OccupancyToLeafIndex,
    mesh_id: MeshId,
    collect_profile: bool,
) -> (RenderMeshData, AdaptiveMeshMetrics) {
    debug_assert!(
        index.validate_against(vol, tree).is_ok(),
        "OccupancyToLeafIndex stale vs volume/tree"
    );
    let t0 = Instant::now();
    let mut metrics = AdaptiveMeshMetrics::default();
    let mut prof = AdaptiveMeshProfile::default();
    prof.index_build_ms = index.build_ms;
    prof.index_bytes = index.approx_bytes;
    prof.multi_leaf_cells = index.multi_leaf_cells;

    // Merge gate: cell AABB covered only by Full leaves (Phase 11.7).
    let t_leaf = Instant::now();
    for iz in 0..vol.nz {
        for iy in 0..vol.ny {
            for ix in 0..vol.nx {
                if !vol.is_occupied(ix, iy, iz) {
                    continue;
                }
                if collect_profile {
                    prof.occupied_cells += 1;
                }
                if index.is_fully_full_cell(vol, ix, iy, iz) {
                    metrics.cells_in_full_leaves += 1;
                } else {
                    metrics.cells_uniform_fallback += 1;
                }
            }
        }
    }
    prof.cell_leaf_ms = t_leaf.elapsed().as_secs_f64() * 1000.0;

    // Exposed unit faces: (axis 0=X,1=Y,2=Z), sign (+1/-1), iu, iv, layer
    // For +X face of cell (ix,iy,iz): axis=0, sign=1, layer=ix+1, iu=iy, iv=iz
    #[derive(Clone, Copy, Hash, Eq, PartialEq)]
    struct FaceKey {
        axis: u8,
        sign: i8,
        layer: i32,
        u: i32,
        v: i32,
    }

    let t_exp = Instant::now();
    let mut mergeable: HashSet<FaceKey> = HashSet::new();
    let mut unit: HashSet<FaceKey> = HashSet::new();

    let faces_dir: [(isize, isize, isize, u8, i8); 6] = [
        (1, 0, 0, 0, 1),
        (-1, 0, 0, 0, -1),
        (0, 1, 0, 1, 1),
        (0, -1, 0, 1, -1),
        (0, 0, 1, 2, 1),
        (0, 0, -1, 2, -1),
    ];

    for iz in 0..vol.nz {
        for iy in 0..vol.ny {
            for ix in 0..vol.nx {
                if !vol.is_occupied(ix, iy, iz) {
                    continue;
                }
                let in_full = index.is_fully_full_cell(vol, ix, iy, iz);

                for &(dx, dy, dz, axis, sign) in &faces_dir {
                    let jx = ix as isize + dx;
                    let jy = iy as isize + dy;
                    let jz = iz as isize + dz;
                    let neighbor_empty = jx < 0
                        || jy < 0
                        || jz < 0
                        || jx >= vol.nx as isize
                        || jy >= vol.ny as isize
                        || jz >= vol.nz as isize
                        || !vol.is_occupied(jx as usize, jy as usize, jz as usize);
                    if !neighbor_empty {
                        continue;
                    }
                    let (layer, u, v) = match axis {
                        0 => (
                            if sign > 0 { ix as i32 + 1 } else { ix as i32 },
                            iy as i32,
                            iz as i32,
                        ),
                        1 => (
                            if sign > 0 { iy as i32 + 1 } else { iy as i32 },
                            ix as i32,
                            iz as i32,
                        ),
                        _ => (
                            if sign > 0 { iz as i32 + 1 } else { iz as i32 },
                            ix as i32,
                            iy as i32,
                        ),
                    };
                    let key = FaceKey {
                        axis,
                        sign,
                        layer,
                        u,
                        v,
                    };
                    if in_full {
                        mergeable.insert(key);
                    } else {
                        unit.insert(key);
                    }
                }
            }
        }
    }

    // Faces marked both ways: keep as unit (Mixed boundary safety)
    let both: Vec<_> = mergeable.intersection(&unit).copied().collect();
    for k in both {
        mergeable.remove(&k);
    }
    prof.mergeable_faces = mergeable.len();
    prof.unit_faces = unit.len();
    prof.exposed_faces_ms = t_exp.elapsed().as_secs_f64() * 1000.0;

    let mut vertices: Vec<DVec3> = Vec::new();
    let mut normals: Vec<DVec3> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    let cs = vol.cell_size();
    let origin = vol.bounds.min;

    let push_quad = |verts: &mut Vec<DVec3>,
                     norms: &mut Vec<DVec3>,
                     inds: &mut Vec<u32>,
                     corners: [DVec3; 4],
                     n: DVec3| {
        let base = verts.len() as u32;
        for p in corners {
            verts.push(p);
            norms.push(n);
        }
        inds.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    };

    let emit_rect = |axis: u8,
                     sign: i8,
                     layer: i32,
                     u0: i32,
                     u1: i32,
                     v0: i32,
                     v1: i32,
                     verts: &mut Vec<DVec3>,
                     norms: &mut Vec<DVec3>,
                     inds: &mut Vec<u32>| {
        // Inclusive u0..=u1, v0..=v1 in cell index space on the face plane.
        let (n, corners) = match (axis, sign) {
            (0, 1) => {
                let x = origin.x + layer as f64 * cs.x;
                let y0 = origin.y + u0 as f64 * cs.y;
                let y1 = origin.y + (u1 + 1) as f64 * cs.y;
                let z0 = origin.z + v0 as f64 * cs.z;
                let z1 = origin.z + (v1 + 1) as f64 * cs.z;
                (
                    dvec3(1.0, 0.0, 0.0),
                    [
                        dvec3(x, y0, z0),
                        dvec3(x, y1, z0),
                        dvec3(x, y1, z1),
                        dvec3(x, y0, z1),
                    ],
                )
            }
            (0, -1) => {
                let x = origin.x + layer as f64 * cs.x;
                let y0 = origin.y + u0 as f64 * cs.y;
                let y1 = origin.y + (u1 + 1) as f64 * cs.y;
                let z0 = origin.z + v0 as f64 * cs.z;
                let z1 = origin.z + (v1 + 1) as f64 * cs.z;
                (
                    dvec3(-1.0, 0.0, 0.0),
                    [
                        dvec3(x, y0, z1),
                        dvec3(x, y1, z1),
                        dvec3(x, y1, z0),
                        dvec3(x, y0, z0),
                    ],
                )
            }
            (1, 1) => {
                let y = origin.y + layer as f64 * cs.y;
                let x0 = origin.x + u0 as f64 * cs.x;
                let x1 = origin.x + (u1 + 1) as f64 * cs.x;
                let z0 = origin.z + v0 as f64 * cs.z;
                let z1 = origin.z + (v1 + 1) as f64 * cs.z;
                (
                    dvec3(0.0, 1.0, 0.0),
                    [
                        dvec3(x0, y, z0),
                        dvec3(x1, y, z0),
                        dvec3(x1, y, z1),
                        dvec3(x0, y, z1),
                    ],
                )
            }
            (1, -1) => {
                let y = origin.y + layer as f64 * cs.y;
                let x0 = origin.x + u0 as f64 * cs.x;
                let x1 = origin.x + (u1 + 1) as f64 * cs.x;
                let z0 = origin.z + v0 as f64 * cs.z;
                let z1 = origin.z + (v1 + 1) as f64 * cs.z;
                (
                    dvec3(0.0, -1.0, 0.0),
                    [
                        dvec3(x1, y, z0),
                        dvec3(x0, y, z0),
                        dvec3(x0, y, z1),
                        dvec3(x1, y, z1),
                    ],
                )
            }
            (2, 1) => {
                let z = origin.z + layer as f64 * cs.z;
                let x0 = origin.x + u0 as f64 * cs.x;
                let x1 = origin.x + (u1 + 1) as f64 * cs.x;
                let y0 = origin.y + v0 as f64 * cs.y;
                let y1 = origin.y + (v1 + 1) as f64 * cs.y;
                (
                    dvec3(0.0, 0.0, 1.0),
                    [
                        dvec3(x0, y0, z),
                        dvec3(x1, y0, z),
                        dvec3(x1, y1, z),
                        dvec3(x0, y1, z),
                    ],
                )
            }
            _ => {
                let z = origin.z + layer as f64 * cs.z;
                let x0 = origin.x + u0 as f64 * cs.x;
                let x1 = origin.x + (u1 + 1) as f64 * cs.x;
                let y0 = origin.y + v0 as f64 * cs.y;
                let y1 = origin.y + (v1 + 1) as f64 * cs.y;
                (
                    dvec3(0.0, 0.0, -1.0),
                    [
                        dvec3(x0, y1, z),
                        dvec3(x1, y1, z),
                        dvec3(x1, y0, z),
                        dvec3(x0, y0, z),
                    ],
                )
            }
        };
        push_quad(verts, norms, inds, corners, n);
    };

    // Group mergeable by (axis, sign, layer) and greedy-merge 2D rectangles
    let t_grp = Instant::now();
    let mut groups: HashMap<(u8, i8, i32), HashSet<(i32, i32)>> = HashMap::new();
    for k in &mergeable {
        groups
            .entry((k.axis, k.sign, k.layer))
            .or_default()
            .insert((k.u, k.v));
    }
    prof.face_groups = groups.len();
    prof.group_ms = t_grp.elapsed().as_secs_f64() * 1000.0;

    let t_merge = Instant::now();
    let mut group_keys: Vec<(u8, i8, i32)> = groups.keys().copied().collect();
    group_keys.sort_unstable();
    for key in group_keys {
        let cells = groups.get(&key).unwrap();
        let (axis, sign, layer) = key;
        let rects = greedy_merge_rects(cells);
        metrics.merged_rects += rects.len();
        for (u0, u1, v0, v1) in rects {
            emit_rect(
                axis,
                sign,
                layer,
                u0,
                u1,
                v0,
                v1,
                &mut vertices,
                &mut normals,
                &mut indices,
            );
        }
    }
    prof.greedy_merge_and_emit_ms = t_merge.elapsed().as_secs_f64() * 1000.0;

    let t_unit = Instant::now();
    let mut unit_list: Vec<FaceKey> = unit.into_iter().collect();
    unit_list.sort_by_key(|k| (k.axis, k.sign, k.layer, k.u, k.v));
    for k in &unit_list {
        metrics.unit_quads += 1;
        emit_rect(
            k.axis,
            k.sign,
            k.layer,
            k.u,
            k.u,
            k.v,
            k.v,
            &mut vertices,
            &mut normals,
            &mut indices,
        );
    }
    prof.emit_unit_ms = t_unit.elapsed().as_secs_f64() * 1000.0;

    // Greedy coplanar rectangles create T-junctions against unit faces / other
    // rects. Split triangle edges at existing mesh vertices so the surface is
    // edge-manifold without changing the occupied boundary geometry.
    prof.tris_before_tjunction = indices.len() / 3;
    prof.verts_before_tjunction = vertices.len();
    let t_tj = Instant::now();
    let tj = split_axis_aligned_t_junctions(&mut vertices, &mut normals, &mut indices);
    prof.tjunction_ms = t_tj.elapsed().as_secs_f64() * 1000.0;
    prof.tjunction_passes = tj.passes;
    prof.tjunction_edge_checks = tj.edge_checks;
    prof.tjunction_vertex_scans = tj.vertex_scans;
    prof.tjunction_edges_split = tj.edges_split;
    prof.tjunction_extra_verts = tj.extra_verts;
    prof.tris_after_tjunction = indices.len() / 3;

    metrics.vertices = vertices.len();
    metrics.triangles = indices.len() / 3;
    metrics.build_ms = t0.elapsed().as_secs_f64() * 1000.0;
    metrics.approx_bytes = vertices.len() * std::mem::size_of::<DVec3>()
        + normals.len() * std::mem::size_of::<DVec3>()
        + indices.len() * std::mem::size_of::<u32>();
    if collect_profile {
        metrics.profile = Some(prof);
    }

    (
        RenderMeshData {
            id: mesh_id,
            cad_body_id: BodyId(0),
            cad_face_id: None,
            vertices,
            normals,
            indices,
        },
        metrics,
    )
}

#[derive(Debug, Clone, Default)]
struct TJunctionStats {
    passes: usize,
    edge_checks: usize,
    vertex_scans: usize,
    edges_split: usize,
    extra_verts: usize,
}

/// Split triangle edges that contain other mesh vertices (axis-aligned T-junctions).
///
/// Midpoints are duplicated with the parent triangle's face normal so shading and
/// face identity stay correct when a foreign face's vertex lies on the edge.
///
/// Default: per-pass spatial rail index (Phase 11.6). Use
/// [`set_tjunction_naive_mode`] for the Phase-11.5 O(T·V) scan (A/B only).
fn split_axis_aligned_t_junctions(
    vertices: &mut Vec<DVec3>,
    normals: &mut Vec<DVec3>,
    indices: &mut Vec<u32>,
) -> TJunctionStats {
    if TJ_NAIVE_MODE.load(Ordering::Relaxed) {
        split_t_junctions_naive(vertices, normals, indices)
    } else {
        split_t_junctions_rail_index(vertices, normals, indices)
    }
}

fn split_t_junctions_naive(
    vertices: &mut Vec<DVec3>,
    normals: &mut Vec<DVec3>,
    indices: &mut Vec<u32>,
) -> TJunctionStats {
    let eps = 1e-9_f64;
    let mut stats = TJunctionStats::default();
    for _ in 0..64 {
        stats.passes += 1;
        let positions: Vec<DVec3> = vertices.clone();
        let mut new_indices: Vec<u32> = Vec::with_capacity(indices.len());
        let mut changed = false;
        for tri in indices.chunks_exact(3) {
            let a = tri[0] as usize;
            let b = tri[1] as usize;
            let c = tri[2] as usize;
            let face_n = normals[a];
            let mut split_edge: Option<(usize, usize, usize, Vec<(f64, DVec3)>)> = None;
            for (i0, i1, opp) in [(a, b, c), (b, c, a), (c, a, b)] {
                stats.edge_checks += 1;
                let mut mids: Vec<(f64, DVec3)> = Vec::new();
                let p0 = positions[i0];
                let p1 = positions[i1];
                let d = p1 - p0;
                let len2 = d.length_squared();
                if len2 <= eps * eps {
                    continue;
                }
                let ax = d.x.abs() > eps;
                let ay = d.y.abs() > eps;
                let az = d.z.abs() > eps;
                if (ax as u8) + (ay as u8) + (az as u8) != 1 {
                    continue;
                }
                for (vi, &p) in positions.iter().enumerate() {
                    stats.vertex_scans += 1;
                    if vi == i0 || vi == i1 || vi == opp {
                        continue;
                    }
                    let t = (p - p0).dot(d) / len2;
                    if t <= eps || t >= 1.0 - eps {
                        continue;
                    }
                    let proj = p0 + d * t;
                    if (p - proj).length_squared() > eps * eps {
                        continue;
                    }
                    if mids.iter().any(|(tm, _)| (*tm - t).abs() < 1e-12) {
                        continue;
                    }
                    mids.push((t, proj));
                }
                if mids.is_empty() {
                    continue;
                }
                mids.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
                if split_edge
                    .as_ref()
                    .map(|(_, _, _, m)| m.len() < mids.len())
                    .unwrap_or(true)
                {
                    split_edge = Some((i0, i1, opp, mids));
                }
            }
            if let Some((i0, i1, opp, mids)) = split_edge {
                changed = true;
                stats.edges_split += 1;
                let mut chain = Vec::with_capacity(mids.len() + 2);
                chain.push(i0 as u32);
                for (_, p) in mids {
                    let id = vertices.len() as u32;
                    vertices.push(p);
                    normals.push(face_n);
                    chain.push(id);
                    stats.extra_verts += 1;
                }
                chain.push(i1 as u32);
                for w in chain.windows(2) {
                    new_indices.extend_from_slice(&[w[0], w[1], opp as u32]);
                }
            } else {
                new_indices.extend_from_slice(&[a as u32, b as u32, c as u32]);
            }
        }
        *indices = new_indices;
        if !changed {
            break;
        }
    }
    stats
}

fn split_t_junctions_rail_index(
    vertices: &mut Vec<DVec3>,
    normals: &mut Vec<DVec3>,
    indices: &mut Vec<u32>,
) -> TJunctionStats {
    let eps = 1e-9_f64;
    let q = 1e9_f64;
    let mut stats = TJunctionStats::default();

    for _ in 0..64 {
        stats.passes += 1;
        let n_snap = vertices.len();
        // Rail index: (vary_axis, fixed0_q, fixed1_q) → sorted (coord_along_vary, pos)
        let mut rails: HashMap<(u8, i64, i64), Vec<(f64, DVec3)>> = HashMap::new();
        for vi in 0..n_snap {
            let p = vertices[vi];
            let qx = (p.x * q).round() as i64;
            let qy = (p.y * q).round() as i64;
            let qz = (p.z * q).round() as i64;
            rails.entry((0, qy, qz)).or_default().push((p.x, p));
            rails.entry((1, qx, qz)).or_default().push((p.y, p));
            rails.entry((2, qx, qy)).or_default().push((p.z, p));
        }
        for list in rails.values_mut() {
            list.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
            list.dedup_by(|a, b| (a.0 - b.0).abs() < eps);
        }

        let mut new_indices: Vec<u32> = Vec::with_capacity(indices.len());
        let mut changed = false;

        for tri in indices.chunks_exact(3) {
            let a = tri[0] as usize;
            let b = tri[1] as usize;
            let c = tri[2] as usize;
            let face_n = normals[a];
            let mut split_edge: Option<(usize, usize, usize, Vec<(f64, DVec3)>)> = None;
            for (i0, i1, opp) in [(a, b, c), (b, c, a), (c, a, b)] {
                stats.edge_checks += 1;
                let p0 = vertices[i0];
                let p1 = vertices[i1];
                let d = p1 - p0;
                let len2 = d.length_squared();
                if len2 <= eps * eps {
                    continue;
                }
                let ax = d.x.abs() > eps;
                let ay = d.y.abs() > eps;
                let az = d.z.abs() > eps;
                if (ax as u8) + (ay as u8) + (az as u8) != 1 {
                    continue;
                }
                let (vary, f0, f1) = if ax {
                    (0u8, (p0.y * q).round() as i64, (p0.z * q).round() as i64)
                } else if ay {
                    (1u8, (p0.x * q).round() as i64, (p0.z * q).round() as i64)
                } else {
                    (2u8, (p0.x * q).round() as i64, (p0.y * q).round() as i64)
                };
                let mut mids: Vec<(f64, DVec3)> = Vec::new();
                if let Some(list) = rails.get(&(vary, f0, f1)) {
                    stats.vertex_scans += list.len();
                    for &(_coord, p) in list {
                        let t_orient = if vary == 0 {
                            if (p1.x - p0.x).abs() <= eps {
                                continue;
                            }
                            (p.x - p0.x) / (p1.x - p0.x)
                        } else if vary == 1 {
                            if (p1.y - p0.y).abs() <= eps {
                                continue;
                            }
                            (p.y - p0.y) / (p1.y - p0.y)
                        } else {
                            if (p1.z - p0.z).abs() <= eps {
                                continue;
                            }
                            (p.z - p0.z) / (p1.z - p0.z)
                        };
                        if t_orient <= eps || t_orient >= 1.0 - eps {
                            continue;
                        }
                        if mids.iter().any(|(tm, _)| (*tm - t_orient).abs() < 1e-12) {
                            continue;
                        }
                        mids.push((t_orient, p));
                    }
                }
                if mids.is_empty() {
                    continue;
                }
                mids.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
                if split_edge
                    .as_ref()
                    .map(|(_, _, _, m)| m.len() < mids.len())
                    .unwrap_or(true)
                {
                    split_edge = Some((i0, i1, opp, mids));
                }
            }

            if let Some((i0, i1, opp, mids)) = split_edge {
                changed = true;
                stats.edges_split += 1;
                let mut chain = Vec::with_capacity(mids.len() + 2);
                chain.push(i0 as u32);
                for (_, p) in mids {
                    let id = vertices.len() as u32;
                    vertices.push(p);
                    normals.push(face_n);
                    chain.push(id);
                    stats.extra_verts += 1;
                }
                chain.push(i1 as u32);
                for w in chain.windows(2) {
                    new_indices.extend_from_slice(&[w[0], w[1], opp as u32]);
                }
            } else {
                new_indices.extend_from_slice(&[a as u32, b as u32, c as u32]);
            }
        }

        *indices = new_indices;
        if !changed {
            break;
        }
    }
    stats
}

/// Greedy rectangle cover of unit squares in 2D grid (deterministic seed order).
fn greedy_merge_rects(cells: &HashSet<(i32, i32)>) -> Vec<(i32, i32, i32, i32)> {
    let mut remaining = cells.clone();
    let mut seeds: Vec<(i32, i32)> = cells.iter().copied().collect();
    seeds.sort_unstable();
    let mut out = Vec::new();
    for &(su, sv) in &seeds {
        if !remaining.contains(&(su, sv)) {
            continue;
        }
        let (u0, v0) = (su, sv);
        let mut u1 = u0;
        while remaining.contains(&(u1 + 1, v0)) {
            u1 += 1;
        }
        let mut v1 = v0;
        'grow: loop {
            for u in u0..=u1 {
                if !remaining.contains(&(u, v1 + 1)) {
                    break 'grow;
                }
            }
            v1 += 1;
        }
        for v in v0..=v1 {
            for u in u0..=u1 {
                remaining.remove(&(u, v));
            }
        }
        out.push((u0, u1, v0, v1));
    }
    out
}

/// Signed mesh volume via divergence theorem (closed surface ≈ occupancy solid).
pub fn mesh_signed_volume_mm3(mesh: &RenderMeshData) -> f64 {
    let mut acc = 0.0;
    for tri in mesh.indices.chunks_exact(3) {
        let a = mesh.vertices[tri[0] as usize];
        let b = mesh.vertices[tri[1] as usize];
        let c = mesh.vertices[tri[2] as usize];
        acc += a.dot(b.cross(c));
    }
    acc.abs() / 6.0
}

/// Max / mean distance from uniform boundary face centers to adaptive mesh
/// (should be ~0 for coplanar merge).
pub fn surface_deviation_uniform_vs_adaptive(
    vol: &RestVolume3D,
    adaptive: &RenderMeshData,
) -> (f64, f64, usize) {
    // Sample uniform face centers; distance to nearest adaptive triangle plane/segment.
    // For identical surfaces, face centers lie on adaptive faces → ~0.
    let mut sum = 0.0_f64;
    let mut max_d = 0.0_f64;
    let mut n = 0usize;
    let cs = vol.cell_size();
    let origin = vol.bounds.min;
    let faces: [(isize, isize, isize); 6] = [
        (1, 0, 0),
        (-1, 0, 0),
        (0, 1, 0),
        (0, -1, 0),
        (0, 0, 1),
        (0, 0, -1),
    ];
    for iz in 0..vol.nz {
        for iy in 0..vol.ny {
            for ix in 0..vol.nx {
                if !vol.is_occupied(ix, iy, iz) {
                    continue;
                }
                let min = dvec3(
                    origin.x + ix as f64 * cs.x,
                    origin.y + iy as f64 * cs.y,
                    origin.z + iz as f64 * cs.z,
                );
                let max = min + cs;
                let center = (min + max) * 0.5;
                for &(dx, dy, dz) in &faces {
                    let jx = ix as isize + dx;
                    let jy = iy as isize + dy;
                    let jz = iz as isize + dz;
                    let empty = jx < 0
                        || jy < 0
                        || jz < 0
                        || jx >= vol.nx as isize
                        || jy >= vol.ny as isize
                        || jz >= vol.nz as isize
                        || !vol.is_occupied(jx as usize, jy as usize, jz as usize);
                    if !empty {
                        continue;
                    }
                    let p = match (dx, dy, dz) {
                        (1, 0, 0) => dvec3(max.x, center.y, center.z),
                        (-1, 0, 0) => dvec3(min.x, center.y, center.z),
                        (0, 1, 0) => dvec3(center.x, max.y, center.z),
                        (0, -1, 0) => dvec3(center.x, min.y, center.z),
                        (0, 0, 1) => dvec3(center.x, center.y, max.z),
                        _ => dvec3(center.x, center.y, min.z),
                    };
                    let d = point_to_mesh_distance(p, adaptive);
                    sum += d;
                    max_d = max_d.max(d);
                    n += 1;
                }
            }
        }
    }
    let mean = if n == 0 { 0.0 } else { sum / n as f64 };
    (max_d, mean, n)
}

fn point_to_mesh_distance(p: DVec3, mesh: &RenderMeshData) -> f64 {
    let mut best = f64::INFINITY;
    for tri in mesh.indices.chunks_exact(3) {
        let a = mesh.vertices[tri[0] as usize];
        let b = mesh.vertices[tri[1] as usize];
        let c = mesh.vertices[tri[2] as usize];
        best = best.min(point_triangle_distance(p, a, b, c));
    }
    if best.is_finite() { best } else { 0.0 }
}

fn point_triangle_distance(p: DVec3, a: DVec3, b: DVec3, c: DVec3) -> f64 {
    // Ericson-style closest point
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return p.distance(a);
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return p.distance(b);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return p.distance(a + ab * v);
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return p.distance(c);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return p.distance(a + ac * w);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return p.distance(b + (c - b) * w);
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    p.distance(a + ab * v + ac * w)
}

pub fn compare_uniform_adaptive(
    vol: &RestVolume3D,
    tree: &AdaptiveOctree,
    mesh_id: MeshId,
) -> AdaptiveMeshCompare {
    let t0 = Instant::now();
    let uni = vol.to_voxel_render_mesh(mesh_id);
    let uni_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let uni_stats = vol.mesh_topology_stats(&uni);
    let uni_vol = mesh_signed_volume_mm3(&uni);
    let uni_bytes = uni.vertices.len() * 24 + uni.normals.len() * 24 + uni.indices.len() * 4;

    let (ada, ada_m) = to_adaptive_render_mesh(vol, tree, MeshId(mesh_id.0.wrapping_add(1)));
    let ada_stats = vol.mesh_topology_stats(&ada);
    let ada_vol = mesh_signed_volume_mm3(&ada);

    let (max_d, mean_d, _) = surface_deviation_uniform_vs_adaptive(vol, &ada);
    let occ_v = vol.remaining_volume_mm3();
    // Mesh signed-volume uses the same display winding as the uniform greedy mesh
    // (normals are stored separately). Compare adaptive↔uniform, not mesh↔occupancy.
    let rel = if uni_vol > 1e-12 {
        (ada_vol - uni_vol).abs() / uni_vol
    } else {
        ada_vol.abs()
    };
    let budgets = AdaptiveMeshBudgets::PHASE114;
    let budgets_ok = max_d <= budgets.max_geom_dev_mm + 1e-9
        && rel <= budgets.max_rel_volume_err
        && ada_stats.degenerate_tris == 0
        && ada_stats.non_manifold_edges == 0
        && ada_stats.triangles <= uni_stats.triangles;

    AdaptiveMeshCompare {
        uniform: MeshTopoVol {
            vertices: uni_stats.vertices,
            triangles: uni_stats.triangles,
            degenerate: uni_stats.degenerate_tris,
            non_manifold: uni_stats.non_manifold_edges,
            boundary_edges: uni_stats.boundary_edges,
            volume_mm3: uni_vol,
            build_ms: uni_ms,
            approx_bytes: uni_bytes,
        },
        adaptive: MeshTopoVol {
            vertices: ada_stats.vertices,
            triangles: ada_stats.triangles,
            degenerate: ada_stats.degenerate_tris,
            non_manifold: ada_stats.non_manifold_edges,
            boundary_edges: ada_stats.boundary_edges,
            volume_mm3: ada_vol,
            build_ms: ada_m.build_ms,
            approx_bytes: ada_m.approx_bytes,
        },
        max_geom_dev_mm: max_d,
        mean_geom_dev_mm: mean_d,
        rel_volume_err: rel,
        occ_volume_mm3: occ_v,
        budgets_ok,
    }
}

/// Re-export topology helper for callers that only have a mesh.
pub fn topology_ok(stats: &MeshTopologyStats) -> bool {
    stats.indices_valid && stats.degenerate_tris == 0 && stats.non_manifold_edges == 0
}

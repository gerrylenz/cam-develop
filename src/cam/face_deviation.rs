//! Phase 14.35.2 — Own-face deviation evaluation on a face-mapped mesh.
//!
//! Semantics unchanged from 14.35.1 (`mesh_deviation`): finite samples →
//! [`DeviationStatus::Estimated`]; never `Measured`/`Bounded`; `Failed` on real
//! errors; `Unknown` when nothing was sampled.
//!
//! Difference to 14.35.1: each Mesh→B-Rep sample of triangle `t` is measured
//! against the **source face of `t`** (from the tessellation, not from spatial
//! proximity), via `BRepExtrema_DistShapeShape(vertex, face)`, which honours the
//! trimmed face (interior, edges, vertices). This is the well-defined quantity
//! `dist(p, F(t))`. The 14.35.1 nearest-face projection is kept as comparison.
//!
//! Only meshes with a **complete** face mapping are accepted.

#[cfg(test)]
use crate::cad::geometry::{OcctShapeHandle, RenderMeshData};
#[cfg(test)]
use crate::cad::occt_cyl::{brep_curvature_at_points, dist_points_to_faces};
use crate::cam::derived_mesh::{DeviationStatus, MeshQualityReport, MeshValidity};
#[cfg(test)]
use crate::cam::derived_mesh::DeviationMethod;
use crate::cam::face_mapped_mesh::{FaceMappingReport, FaceOrientation, TessellationParams, TessellationProfileV2Id};
#[cfg(test)]
use crate::cam::face_mapped_mesh::{FaceMappedDerivedMesh, TessellationProfileV2, tessellate_handle_raw};
use crate::cam::geometry_snapshot::BrepContentId;
#[cfg(test)]
use crate::cam::geometry_snapshot::GeometrySnapshot;
use crate::cam::mesh_deviation::SampleStats;
#[cfg(test)]
use crate::cam::mesh_deviation::{point_triangle_distance, stride_indices};
use crate::scene::object_id::{BodyId, MeshId};
#[cfg(test)]
use glam::DVec3;
use serde::{Deserialize, Serialize};
#[cfg(test)]
use std::time::Instant;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FaceDeviationConfig {
    /// Max triangles sampled (deterministic uniform stride over all triangles).
    pub max_triangles: usize,
    pub include_edge_midpoints: bool,
    pub include_interior_barycentric: bool,
    /// Vertex→own-face diagnostic (B1), separate from triangle figures.
    pub include_vertex_diagnostic: bool,
    /// Own-face reverse direction: proxy profile parameters (must be finer).
    pub reverse_proxy: Option<TessellationParams>,
    /// Max proxy nodes per face (deterministic stride).
    pub reverse_budget_per_face: usize,
    /// Also run the 14.35.1 nearest-face projection on the same samples.
    pub compare_nearest_face: bool,
}

impl Default for FaceDeviationConfig {
    fn default() -> Self {
        Self {
            max_triangles: 4096,
            include_edge_midpoints: true,
            include_interior_barycentric: true,
            include_vertex_diagnostic: true,
            reverse_proxy: Some(TessellationParams {
                linear_deflection: 0.01,
                angular_deflection: 0.5,
                relative: false,
            }),
            reverse_budget_per_face: 256,
            compare_nearest_face: true,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FaceDeviationError {
    MissingBrepIdentity,
    ProvenanceMismatch(MeshValidity),
    HandleMismatch,
    /// Per-face evaluation requires a complete mapping.
    MappingIncomplete(FaceMappingReport),
}

/// Per-face statistics. All distances are sample statistics.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FaceDeviationStats {
    pub face_index: u32,
    pub orientation: FaceOrientation,
    pub triangle_count: u32,
    pub vertex_count: u32,
    /// Mesh→own-face samples.
    pub mesh_to_face: SampleStats,
    /// Own-face proxy nodes → own-face triangles.
    pub face_to_mesh: Option<SampleStats>,
    /// Vertex→own-face (B1, diagnostic only).
    pub vertex_to_face: Option<SampleStats>,
    pub deviation_status: DeviationStatus,
}

/// Comparison own-face vs nearest-face (14.35.1) on identical samples.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct NearestFaceComparison {
    pub compared_samples: usize,
    /// Samples whose nearest face differs from their own source face.
    pub face_disagreements: usize,
    /// min/max of (own − nearest). own ≥ nearest holds mathematically up to
    /// numerical tolerance, since nearest is a minimum over all faces.
    pub min_own_minus_nearest: Option<f64>,
    pub max_own_minus_nearest: Option<f64>,
    pub nearest_max: Option<f64>,
    pub own_max: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FaceDeviationEvaluation {
    pub mesh_id: MeshId,
    pub body_id: BodyId,
    pub brep_content_id: BrepContentId,
    pub profile_id: TessellationProfileV2Id,
    pub config: FaceDeviationConfig,
    /// Overall (union of per-face samples, both directions; vertex diagnostic excluded).
    pub quality: MeshQualityReport,
    pub mesh_to_face: SampleStats,
    pub face_to_mesh: Option<SampleStats>,
    pub vertex_to_face: Option<SampleStats>,
    pub per_face: Vec<FaceDeviationStats>,
    /// Complete per-face evaluation: every triangulated face received ≥1 sample.
    pub per_face_complete: bool,
    pub evaluated_triangles: usize,
    pub total_triangles: usize,
    pub nearest_comparison: Option<NearestFaceComparison>,
    pub failure: Option<String>,
    pub reverse_note: Option<String>,
    pub elapsed_ms: f64,
}

impl FaceDeviationEvaluation {
    #[cfg(test)]
    pub fn without_timing(&self) -> Self {
        let mut c = self.clone();
        c.elapsed_ms = 0.0;
        c
    }
}

#[cfg(test)]
fn tri(geo: &RenderMeshData, t: usize) -> (DVec3, DVec3, DVec3) {
    let i = &geo.indices[3 * t..3 * t + 3];
    (
        geo.vertices[i[0] as usize],
        geo.vertices[i[1] as usize],
        geo.vertices[i[2] as usize],
    )
}

#[cfg(test)]
/// Fail-closed entry: provenance + complete mapping required.
pub fn evaluate_face_mapped_deviation_checked(
    mesh: &FaceMappedDerivedMesh,
    snapshot: &GeometrySnapshot,
    handle: &OcctShapeHandle,
    config: &FaceDeviationConfig,
) -> Result<FaceDeviationEvaluation, FaceDeviationError> {
    if snapshot.brep_content_id.is_none() {
        return Err(FaceDeviationError::MissingBrepIdentity);
    }
    match mesh.assess_validity(snapshot, &mesh.profile) {
        MeshValidity::Current => {}
        MeshValidity::MissingSourceIdentity => return Err(FaceDeviationError::MissingBrepIdentity),
        v => return Err(FaceDeviationError::ProvenanceMismatch(v)),
    }
    if BrepContentId::from_brep_text(handle.brep_bytes()) != Some(mesh.source_brep_content_id) {
        return Err(FaceDeviationError::HandleMismatch);
    }
    if !mesh.is_face_mapping_complete() {
        return Err(FaceDeviationError::MappingIncomplete(mesh.mapping.clone()));
    }
    Ok(evaluate(mesh, handle, config))
}

#[cfg(test)]
fn evaluate(
    mesh: &FaceMappedDerivedMesh,
    handle: &OcctShapeHandle,
    config: &FaceDeviationConfig,
) -> FaceDeviationEvaluation {
    let t0 = Instant::now();
    let geo = &mesh.geometry;
    let n_tri = geo.indices.len() / 3;
    let n_faces = mesh.faces.len();
    let mut out = FaceDeviationEvaluation {
        mesh_id: mesh.mesh_id,
        body_id: mesh.source_body_id,
        brep_content_id: mesh.source_brep_content_id,
        profile_id: mesh.profile.profile_id,
        config: *config,
        quality: mesh.quality.clone(),
        mesh_to_face: SampleStats::default(),
        face_to_mesh: None,
        vertex_to_face: None,
        per_face: vec![],
        per_face_complete: false,
        evaluated_triangles: 0,
        total_triangles: n_tri,
        nearest_comparison: None,
        failure: None,
        reverse_note: None,
        elapsed_ms: 0.0,
    };
    let fail = |mut o: FaceDeviationEvaluation, msg: String| {
        o.quality.deviation_status = DeviationStatus::Failed;
        o.quality.deviation_method = DeviationMethod::None;
        o.failure = Some(msg);
        o.elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        o
    };
    let dir = match tempfile::tempdir() {
        Ok(d) => d,
        Err(e) => return fail(out, format!("tempdir: {e}")),
    };
    let path = dir.path().join("face_dev.brep");
    if let Err(e) = std::fs::write(&path, handle.brep_bytes()) {
        return fail(out, format!("brep write: {e}"));
    }

    // Slot of each face in `mesh.faces` (explorer order ⇒ slot == face_index for complete maps).
    let slot_of_tri: Vec<usize> = {
        let mut v = vec![usize::MAX; n_tri];
        for (s, f) in mesh.faces.iter().enumerate() {
            for t in f.triangle_start..f.triangle_start + f.triangle_count {
                v[t as usize] = s;
            }
        }
        v
    };

    // ---- Mesh → own face ------------------------------------------------------
    let sel = stride_indices(n_tri, config.max_triangles);
    out.evaluated_triangles = sel.len();
    let mut pts = Vec::new();
    let mut slot = Vec::new();
    for &t in &sel {
        let (a, b, c) = tri(geo, t);
        let mut push = |p: DVec3| {
            pts.push(p);
            slot.push(slot_of_tri[t]);
        };
        push((a + b + c) / 3.0);
        if config.include_edge_midpoints {
            push((a + b) * 0.5);
            push((b + c) * 0.5);
            push((c + a) * 0.5);
        }
        if config.include_interior_barycentric {
            let (w0, w1) = (2.0 / 3.0, 1.0 / 6.0);
            push(a * w0 + b * w1 + c * w1);
            push(a * w1 + b * w0 + c * w1);
            push(a * w1 + b * w1 + c * w0);
        }
    }
    let face_ids: Vec<i32> = slot
        .iter()
        .map(|&s| mesh.faces[s].face_index as i32)
        .collect();
    let Some(own) = dist_points_to_faces(&path, &pts, &face_ids) else {
        return fail(out, "dist_points_to_faces: kernel failure".into());
    };
    let mut fwd: Vec<Vec<f64>> = vec![vec![]; n_faces];
    let mut fwd_fail = vec![0usize; n_faces];
    for (i, r) in own.iter().enumerate() {
        match r {
            Some((d, _)) if d.is_finite() => fwd[slot[i]].push(*d),
            _ => fwd_fail[slot[i]] += 1,
        }
    }

    // ---- Nearest-face comparison (14.35.1 method) -------------------------------
    if config.compare_nearest_face && !pts.is_empty() {
        if let Ok(near) = brep_curvature_at_points(&path, &pts) {
            if near.len() == pts.len() {
                let mut cmp = NearestFaceComparison {
                    compared_samples: 0,
                    face_disagreements: 0,
                    min_own_minus_nearest: None,
                    max_own_minus_nearest: None,
                    nearest_max: None,
                    own_max: None,
                };
                for (i, s) in near.iter().enumerate() {
                    let (Some((d_own, _)), true) = (own[i], s.ok) else {
                        continue;
                    };
                    let d_near = (pts[i] - s.point).length();
                    if !d_near.is_finite() {
                        continue;
                    }
                    cmp.compared_samples += 1;
                    if s.face_index != face_ids[i] {
                        cmp.face_disagreements += 1;
                    }
                    let diff = d_own - d_near;
                    cmp.min_own_minus_nearest =
                        Some(cmp.min_own_minus_nearest.map_or(diff, |m: f64| m.min(diff)));
                    cmp.max_own_minus_nearest =
                        Some(cmp.max_own_minus_nearest.map_or(diff, |m: f64| m.max(diff)));
                    cmp.nearest_max = Some(cmp.nearest_max.map_or(d_near, |m: f64| m.max(d_near)));
                    cmp.own_max = Some(cmp.own_max.map_or(d_own, |m: f64| m.max(d_own)));
                }
                out.nearest_comparison = Some(cmp);
            }
        }
    }

    // ---- Vertex → own face (B1) ----------------------------------------------------
    let mut vtx: Vec<Option<SampleStats>> = vec![None; n_faces];
    if config.include_vertex_diagnostic {
        let mut vp = Vec::new();
        let mut vs = Vec::new();
        for (s, f) in mesh.faces.iter().enumerate() {
            for v in f.vertex_start..f.vertex_start + f.vertex_count {
                vp.push(geo.vertices[v as usize]);
                vs.push(s);
            }
        }
        let vsel = stride_indices(vp.len(), config.max_triangles.max(1));
        let vpts: Vec<DVec3> = vsel.iter().map(|&i| vp[i]).collect();
        let vslot: Vec<usize> = vsel.iter().map(|&i| vs[i]).collect();
        let vids: Vec<i32> = vslot
            .iter()
            .map(|&s| mesh.faces[s].face_index as i32)
            .collect();
        if let Some(r) = dist_points_to_faces(&path, &vpts, &vids) {
            let mut per: Vec<(Vec<f64>, usize)> = vec![(vec![], 0); n_faces];
            for (i, x) in r.iter().enumerate() {
                match x {
                    Some((d, _)) => per[vslot[i]].0.push(*d),
                    None => per[vslot[i]].1 += 1,
                }
            }
            for (s, (d, f)) in per.into_iter().enumerate() {
                if !d.is_empty() || f > 0 {
                    vtx[s] = Some(SampleStats::from_distances(&d, f));
                }
            }
        }
    }

    // ---- Own face → mesh (B3 per face) ------------------------------------------------
    let mut rev: Vec<Option<Vec<f64>>> = vec![None; n_faces];
    if let Some(pp) = config.reverse_proxy {
        let finer = pp.linear_deflection < mesh.profile.params.linear_deflection
            || pp.angular_deflection < mesh.profile.params.angular_deflection;
        match TessellationProfileV2::new(pp, true) {
            Err(e) => out.reverse_note = Some(format!("invalid proxy params: {e}")),
            Ok(_) if !finer => out.reverse_note = Some("proxy not finer than mesh; skipped".into()),
            Ok(proxy_profile) => match tessellate_handle_raw(handle, &proxy_profile, None) {
                Err(e) => out.reverse_note = Some(format!("proxy failed: {e}")),
                Ok(proxy) if proxy.faces.len() != n_faces => {
                    out.reverse_note = Some(format!(
                        "proxy face count {} ≠ {n_faces}",
                        proxy.faces.len()
                    ))
                }
                Ok(proxy) => {
                    for (s, f) in mesh.faces.iter().enumerate() {
                        let pf = &proxy.faces[s];
                        if pf.face_index != f.face_index as i64 {
                            out.reverse_note =
                                Some(format!("proxy face order differs at slot {s}"));
                            rev = vec![None; n_faces];
                            break;
                        }
                        let tris: Vec<(DVec3, DVec3, DVec3)> = (f.triangle_start
                            ..f.triangle_start + f.triangle_count)
                            .map(|t| tri(geo, t as usize))
                            .collect();
                        let ds: Vec<f64> =
                            stride_indices(pf.nodes.len(), config.reverse_budget_per_face)
                                .into_iter()
                                .map(|i| {
                                    let p = pf.nodes[i];
                                    tris.iter()
                                        .map(|(a, b, c)| point_triangle_distance(p, *a, *b, *c))
                                        .fold(f64::INFINITY, f64::min)
                                })
                                .collect();
                        rev[s] = Some(ds);
                    }
                }
            },
        }
    }

    // ---- Aggregate -------------------------------------------------------------------
    let mut all_fwd = Vec::new();
    let mut all_rev = Vec::new();
    let mut fwd_failed_total = 0;
    let mut complete = true;
    for (s, f) in mesh.faces.iter().enumerate() {
        let m2f = SampleStats::from_distances(&fwd[s], fwd_fail[s]);
        let f2m = rev[s].as_ref().map(|d| {
            let fin: Vec<f64> = d.iter().copied().filter(|x| x.is_finite()).collect();
            SampleStats::from_distances(&fin, d.len() - fin.len())
        });
        all_fwd.extend_from_slice(&fwd[s]);
        if let Some(d) = &rev[s] {
            all_rev.extend(d.iter().copied().filter(|x| x.is_finite()));
        }
        fwd_failed_total += fwd_fail[s];
        let status = if m2f.count > 0 {
            DeviationStatus::Estimated
        } else if m2f.failed > 0 {
            DeviationStatus::Failed
        } else {
            DeviationStatus::Unknown
        };
        if f.triangle_count > 0 && m2f.count == 0 {
            complete = false;
        }
        out.per_face.push(FaceDeviationStats {
            face_index: f.face_index,
            orientation: f.orientation,
            triangle_count: f.triangle_count,
            vertex_count: f.vertex_count,
            mesh_to_face: m2f,
            face_to_mesh: f2m,
            vertex_to_face: vtx[s],
            deviation_status: status,
        });
    }
    out.per_face_complete = complete;
    out.mesh_to_face = SampleStats::from_distances(&all_fwd, fwd_failed_total);
    out.face_to_mesh = rev
        .iter()
        .any(|r| r.is_some())
        .then(|| SampleStats::from_distances(&all_rev, 0));
    // Global vertex diagnostic: count/failed/max only (mean/rms would need all raw values).
    out.vertex_to_face = config.include_vertex_diagnostic.then(|| SampleStats {
        count: vtx.iter().flatten().map(|v| v.count).sum(),
        failed: vtx.iter().flatten().map(|v| v.failed).sum(),
        max: vtx.iter().flatten().filter_map(|v| v.max).reduce(f64::max),
        mean: None,
        rms: None,
    });
    let mut combined = all_fwd.clone();
    combined.extend_from_slice(&all_rev);
    let c = SampleStats::from_distances(&combined, fwd_failed_total);
    let q = &mut out.quality;
    q.measured_deviation = None;
    q.bounded_deviation = None;
    q.max_sampled_deviation = c.max;
    q.mean_sampled_deviation = c.mean;
    q.rms_sampled_deviation = c.rms;
    q.sample_count = c.count;
    q.failed_sample_count = c.failed;
    q.deviation_method = DeviationMethod::OwnFaceSampling;
    q.deviation_status = if c.count > 0 {
        DeviationStatus::Estimated
    } else if c.failed > 0 {
        DeviationStatus::Failed
    } else {
        DeviationStatus::Unknown
    };
    out.elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
    out
}

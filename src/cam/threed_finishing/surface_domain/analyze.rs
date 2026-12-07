//! B-Rep face inventory from OCCT topology (Phase 14.4).

use crate::cad::geometry::CadSurfaceKind;
use crate::cad::occt_cyl::{
    CamFaceWirePoly, brep_face_normal_samples, query_brep_cones, query_brep_cylinders,
    query_brep_face_wire_points, query_brep_faces_topo,
};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::path::Path;

pub const SURFACE_DOMAIN_VERSION: &str = "finishing.surface_domain.v1";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FaceSurfaceClass {
    FullAnalytical,
    TrimmedAnalytical,
    BSplineOrNurbs,
    Periodic,
    Singular,
    DegenerateOrUnreliable,
}

impl FaceSurfaceClass {}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TrimLoop {
    /// 0 = outer, 1 = inner hole.
    pub wire_kind: i32,
    pub points_world: Vec<DVec3>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FaceDomain {
    pub face_index: i32,
    pub surface_kind: CadSurfaceKind,
    pub surface_class: FaceSurfaceClass,
    pub area_mm2: f64,
    pub mean_normal: DVec3,
    pub sample_normals: Vec<DVec3>,
    pub sample_points: Vec<DVec3>,
    /// Proxy curvature: max angle (deg) between neighbor sample normals.
    pub curvature_proxy_deg: f64,
    pub outer_loops: Vec<TrimLoop>,
    pub inner_loops: Vec<TrimLoop>,
    pub inner_wire_count: i32,
    pub cylinder_radius: Option<f64>,
    pub cone_semi_angle: Option<f64>,
    pub uncertain: bool,
    pub uncertainty_note: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SurfaceDomainAnalysis {
    pub version: String,
    pub faces: Vec<FaceDomain>,
    pub n_faces: usize,
    pub n_inner_holes: usize,
    pub n_uncertain: usize,
    pub messages: Vec<String>,
    pub analyze_ms: f64,
}

fn kind_from_queries(
    face_index: i32,
    cyls: &[crate::cad::occt_cyl::CamCylFace],
    cones: &[crate::cad::occt_cyl::CamConeFace],
    mean_n: DVec3,
    curvature_deg: f64,
) -> (CadSurfaceKind, Option<f64>, Option<f64>) {
    if let Some(c) = cones
        .iter()
        .find(|c| c.face_index == face_index && c.is_cone)
    {
        return (CadSurfaceKind::Cone, None, Some(c.semi_angle));
    }
    if let Some(c) = cyls
        .iter()
        .find(|c| c.face_index == face_index && c.is_cylinder)
    {
        return (CadSurfaceKind::Cylinder, Some(c.radius), None);
    }
    // Sphere heuristic: high normal variation (closed sphere mean_n may be ~0).
    if curvature_deg > 40.0 {
        return (CadSurfaceKind::Sphere, None, None);
    }
    if curvature_deg > 25.0 && mean_n.length_squared() > 1e-12 {
        return (CadSurfaceKind::Other, None, None);
    }
    if curvature_deg < 8.0 {
        return (CadSurfaceKind::Plane, None, None);
    }
    (CadSurfaceKind::Other, None, None)
}

fn curvature_proxy(normals: &[DVec3]) -> f64 {
    let mut max_a = 0.0_f64;
    for w in normals.windows(2) {
        let a = w[0].normalize_or_zero();
        let b = w[1].normalize_or_zero();
        if a.length_squared() < 1e-12 || b.length_squared() < 1e-12 {
            continue;
        }
        let d = a.dot(b).clamp(-1.0, 1.0).acos().to_degrees();
        max_a = max_a.max(d);
    }
    // Also vs mean
    if normals.len() >= 2 {
        let mut mean = DVec3::ZERO;
        for n in normals {
            mean += n.normalize_or_zero();
        }
        mean = mean.normalize_or_zero();
        for n in normals {
            let a = n.normalize_or_zero();
            if a.length_squared() < 1e-12 || mean.length_squared() < 1e-12 {
                continue;
            }
            max_a = max_a.max(a.dot(mean).clamp(-1.0, 1.0).acos().to_degrees());
        }
    }
    max_a
}

/// Analyze all faces of a B-Rep file (OCCT topology + wires + samples).
pub fn analyze_brep_surfaces(brep: &Path, uv_frac: f64, wire_chord: f64) -> SurfaceDomainAnalysis {
    let t0 = std::time::Instant::now();
    let mut messages = Vec::new();
    let topo = query_brep_faces_topo(brep);
    let cyls = query_brep_cylinders(brep);
    let cones = query_brep_cones(brep);
    let wires = query_brep_face_wire_points(brep, wire_chord.max(0.05));
    let samples = brep_face_normal_samples(brep, uv_frac.clamp(0.05, 0.4)).unwrap_or_else(|e| {
        messages.push(t!("finish3d.domain.normal_samples", e = format!("{e:?}")));
        Vec::new()
    });

    let mut faces = Vec::new();
    let mut n_holes = 0usize;
    let mut n_unc = 0usize;

    for ft in &topo {
        let face_samples: Vec<_> = samples
            .iter()
            .filter(|s| s.face_index == ft.face_index)
            .collect();
        let pts: Vec<DVec3> = face_samples.iter().map(|s| s.point).collect();
        let norms: Vec<DVec3> = face_samples
            .iter()
            .map(|s| s.normal.normalize_or_zero())
            .collect();
        let mean_n = if norms.is_empty() {
            ft.normal.normalize_or_zero()
        } else {
            norms
                .iter()
                .fold(DVec3::ZERO, |a, b| a + *b)
                .normalize_or_zero()
        };
        let curv = curvature_proxy(&norms);
        let (kind, cyl_r, cone_a) = kind_from_queries(ft.face_index, &cyls, &cones, mean_n, curv);

        let face_wires: Vec<&CamFaceWirePoly> = wires
            .iter()
            .filter(|w| w.face_index == ft.face_index)
            .collect();
        let mut outer = Vec::new();
        let mut inner = Vec::new();
        for w in face_wires {
            let loop_ = TrimLoop {
                wire_kind: w.wire_kind,
                points_world: w.points.clone(),
            };
            if w.wire_kind == 0 {
                outer.push(loop_);
            } else {
                inner.push(loop_);
                n_holes += 1;
            }
        }
        // Prefer topo inner_wire_count when wires empty.
        if inner.is_empty() && ft.inner_wire_count > 0 {
            n_holes += ft.inner_wire_count as usize;
        }

        let trimmed = ft.inner_wire_count > 0 || !inner.is_empty();
        let analytical = matches!(
            kind,
            CadSurfaceKind::Plane
                | CadSurfaceKind::Cylinder
                | CadSurfaceKind::Cone
                | CadSurfaceKind::Sphere
                | CadSurfaceKind::Torus
        );
        let (surface_class, uncertain, note) = if ft.area <= 1e-9 {
            n_unc += 1;
            (
                FaceSurfaceClass::DegenerateOrUnreliable,
                true,
                Some(t!("finish3d.domain.degenerate_area").into()),
            )
        } else if face_samples.is_empty() && mean_n.length_squared() < 1e-12 {
            n_unc += 1;
            (
                FaceSurfaceClass::DegenerateOrUnreliable,
                true,
                Some(t!("finish3d.domain.degenerate_normal").into()),
            )
        } else if face_samples.is_empty() {
            n_unc += 1;
            (
                FaceSurfaceClass::DegenerateOrUnreliable,
                true,
                Some(t!("finish3d.domain.no_uv_samples").into()),
            )
        } else if matches!(
            kind,
            CadSurfaceKind::BSpline | CadSurfaceKind::Other | CadSurfaceKind::Unknown
        ) {
            (
                FaceSurfaceClass::BSplineOrNurbs,
                curv > 80.0,
                if curv > 80.0 {
                    Some(t!("finish3d.domain.normal_scatter").into())
                } else {
                    None
                },
            )
        } else if mean_n.length_squared() < 1e-12 && curv > 40.0 {
            // Closed / opposing normals (e.g. full sphere) — still authoritative OCCT face.
            (
                if analytical {
                    FaceSurfaceClass::Periodic
                } else {
                    FaceSurfaceClass::BSplineOrNurbs
                },
                false,
                Some(t!("finish3d.domain.mean_normal_zero").into()),
            )
        } else if analytical && trimmed {
            (FaceSurfaceClass::TrimmedAnalytical, false, None)
        } else if analytical {
            (FaceSurfaceClass::FullAnalytical, false, None)
        } else {
            (FaceSurfaceClass::BSplineOrNurbs, false, None)
        };
        if uncertain {
            n_unc += 1;
        }

        faces.push(FaceDomain {
            face_index: ft.face_index,
            surface_kind: kind,
            surface_class,
            area_mm2: ft.area.max(0.0),
            mean_normal: mean_n,
            sample_normals: norms,
            sample_points: pts,
            curvature_proxy_deg: curv,
            outer_loops: outer,
            inner_loops: inner,
            inner_wire_count: ft.inner_wire_count.max(0),
            cylinder_radius: cyl_r,
            cone_semi_angle: cone_a,
            uncertain,
            uncertainty_note: note,
        });
    }

    if faces.is_empty() {
        messages.push(t!("finish3d.domain.no_faces").into());
    }

    SurfaceDomainAnalysis {
        version: SURFACE_DOMAIN_VERSION.into(),
        n_faces: faces.len(),
        n_inner_holes: n_holes,
        n_uncertain: n_unc,
        faces,
        messages,
        analyze_ms: t0.elapsed().as_secs_f64() * 1000.0,
    }
}

/// Point-in-polygon (XY of points projected to plane with normal ≈ +Z in local frame).
pub fn point_in_loop_xy(loop_pts: &[DVec3], p: DVec3, x_axis: DVec3, y_axis: DVec3) -> bool {
    if loop_pts.len() < 3 {
        return false;
    }
    let px = p.dot(x_axis);
    let py = p.dot(y_axis);
    let mut inside = false;
    let n = loop_pts.len();
    for i in 0..n {
        let j = (i + 1) % n;
        let xi = loop_pts[i].dot(x_axis);
        let yi = loop_pts[i].dot(y_axis);
        let xj = loop_pts[j].dot(x_axis);
        let yj = loop_pts[j].dot(y_axis);
        let intersect =
            ((yi > py) != (yj > py)) && (px < (xj - xi) * (py - yi) / (yj - yi + 1e-30) + xi);
        if intersect {
            inside = !inside;
        }
    }
    inside
}

/// True if world point lies in outer loop and outside all inner holes (face UV/world trim).
pub fn point_in_trimmed_face(face: &FaceDomain, p: DVec3, x_axis: DVec3, y_axis: DVec3) -> bool {
    if face.outer_loops.is_empty() {
        // No wire data — fall back to proximity to samples.
        if face.sample_points.is_empty() {
            return false;
        }
        let d = face
            .sample_points
            .iter()
            .map(|q| (*q - p).length_squared())
            .fold(f64::INFINITY, f64::min)
            .sqrt();
        return d < 8.0;
    }
    let in_outer = face
        .outer_loops
        .iter()
        .any(|l| point_in_loop_xy(&l.points_world, p, x_axis, y_axis));
    if !in_outer {
        return false;
    }
    for hole in &face.inner_loops {
        if point_in_loop_xy(&hole.points_world, p, x_axis, y_axis) {
            return false;
        }
    }
    true
}

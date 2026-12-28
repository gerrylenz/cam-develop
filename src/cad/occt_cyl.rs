//! Exact cylinder / cone / topology queries from OCCT (Phase 48 / Phase 7).

use glam::DVec3;

#[derive(Clone, Copy, Debug, Default)]
pub struct CamCylFace {
    pub face_index: i32,
    pub is_cylinder: bool,
    pub radius: f64,
    pub ax: f64,
    pub ay: f64,
    pub az: f64,
    pub ox: f64,
    pub oy: f64,
    pub oz: f64,
    pub depth: f64,
    /// +1 the face's outward normal points away from the axis (outer wall),
    /// −1 towards it (bore), 0 unknown; +2 a dome with a round rim: no
    /// cylinder, radius and axis are its rim's.
    pub side: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct CamConeFace {
    pub face_index: i32,
    pub is_cone: bool,
    /// Semi-angle [rad] from Geom_ConicalSurface / Adaptor.
    pub semi_angle: f64,
    pub ref_radius: f64,
    pub ax: f64,
    pub ay: f64,
    pub az: f64,
    pub apex: DVec3,
    pub location: DVec3,
    pub depth: f64,
    pub r_min: f64,
    pub r_max: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct CamFaceTopo {
    pub face_index: i32,
    pub normal: DVec3,
    pub area: f64,
    pub inner_wire_count: i32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct CamEdgeTopo {
    pub edge_index: i32,
    /// 0=Line 1=Circle 2=Ellipse 3=Other
    pub curve_kind: i32,
    pub start: DVec3,
    pub end: DVec3,
    /// Circle radius or ellipse major radius.
    pub radius: f64,
    pub center: DVec3,
    /// Curve plane normal / axis (unit when circle/ellipse).
    pub axis: DVec3,
    /// Mid-parameter sample on the edge.
    pub mid: DVec3,
    /// Ellipse minor radius (equals `radius` for circles).
    pub minor_radius: f64,
    /// Ellipse / circle major-axis direction.
    pub major_dir: DVec3,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct CamFaceEdge {
    pub face_index: i32,
    pub edge_index: i32,
}

// Several writers here only build test fixtures (cones, spheres, tori, …).
// cxx refuses `cfg(test)` inside a bridge (the build script runs once for
// release and test builds), so their dead code is allowed for the whole block.
#[allow(dead_code)]
#[cxx::bridge(namespace = "cam_occt")]
mod ffi {
    unsafe extern "C++" {
        include!("occt_cyl_bridge.hxx");

        /// Packed: 10 f64 per face (see bridge header).
        fn query_brep_cylinders_flat(path: &str) -> Vec<f64>;
        fn query_brep_cones_flat(path: &str) -> Vec<f64>;
        fn query_brep_faces_topo_flat(path: &str) -> Vec<f64>;
        fn query_brep_edges_topo_flat(path: &str) -> Vec<f64>;
        fn query_brep_face_edges_flat(path: &str) -> Vec<f64>;
        fn query_brep_face_wire_points_flat(path: &str, chord_tol: f64) -> Vec<f64>;
        fn query_brep_edge_lines_flat(path: &str, tol: f64, parallel: bool) -> Vec<f64>;
        fn write_cone_solid_brep(path: &str, r1: f64, r2: f64, h: f64) -> bool;
        fn write_countersink_brep(
            path: &str,
            r_open: f64,
            r_bore: f64,
            cone_h: f64,
            bore_h: f64,
        ) -> bool;
        fn write_ellipse_face_brep(path: &str, major: f64, minor: f64, rot_deg: f64) -> bool;
        fn write_ellipse_arc_brep(path: &str, major: f64, minor: f64, u0: f64, u1: f64) -> bool;
        /// Flat XYZ triples → 0=OUT 1=IN 2=ON 3=UNKNOWN (BRepClass3d).
        fn classify_brep_points_flat(path: &str, xyz: &[f64], tol: f64) -> Vec<i32>;
        /// Phase 14.16 — [n_faces, n_solids, solid_of_face…] (−1 none, −2 conflict).
        fn brep_face_solid_map_flat(path: &str) -> Vec<i32>;
        /// Phase 14.16 — classify against one solid index.
        fn classify_brep_points_on_solid_flat(
            path: &str,
            solid_idx: i32,
            xyz: &[f64],
            tol: f64,
        ) -> Vec<i32>;
        /// Phase 14.16 — 1 if IN a foreign solid.
        fn points_hidden_by_foreign_solid_flat(
            path: &str,
            owning_solid: &[i32],
            xyz: &[f64],
            tol: f64,
        ) -> Vec<i32>;
        /// Flat: [status, n_solids, n_faces]
        fn validate_brep_flat(path: &str) -> Vec<f64>;
        fn write_box_solid_brep(
            path: &str,
            xmin: f64,
            ymin: f64,
            zmin: f64,
            xmax: f64,
            ymax: f64,
            zmax: f64,
        ) -> bool;
        fn write_cylinder_solid_brep(
            path: &str,
            ox: f64,
            oy: f64,
            oz: f64,
            ax: f64,
            ay: f64,
            az: f64,
            radius: f64,
            height: f64,
        ) -> bool;
        fn write_compound_two_brep(path_out: &str, path_a: &str, path_b: &str) -> bool;
        fn write_transformed_brep(path_in: &str, path_out: &str, m: &[f64]) -> bool;
        /// Flat: [status, distance, p1×3, p2×3]
        fn dist_brep_brep_flat(path_a: &str, path_b: &str, defl: f64) -> Vec<f64>;
        fn dist_cylinder_brep_flat(
            obst_path: &str,
            ox: f64,
            oy: f64,
            oz: f64,
            ax: f64,
            ay: f64,
            az: f64,
            radius: f64,
            height: f64,
            defl: f64,
        ) -> Vec<f64>;
        /// Phase 14.35.2 — face-mapped tessellation (see native/occt_mesh.hxx).
        fn mesh_brep_faces_flat(
            path: &str,
            linear: f64,
            angular: f64,
            relative: bool,
            clean_first: bool,
            strip_face: i32,
            parallel: bool,
        ) -> Vec<f64>;
        /// Phase 14.35.2 — test fixture: box placed via TopLoc_Location.
        fn write_located_box_brep(
            path: &str,
            dx: f64,
            dy: f64,
            dz: f64,
            tx: f64,
            ty: f64,
            tz: f64,
            rot_deg: f64,
        ) -> bool;
        /// Phase 13.11 — process-local BREP shape cache.
        fn brep_cache_set_enabled(on: bool);
        fn brep_cache_invalidate_path(path: &str);
        fn brep_cache_clear();
        /// Flat: [hits, misses, loads, entries, enabled]
        fn brep_cache_stats_flat() -> Vec<f64>;
        /// Phase 13.33 — BRepBndLib::AddOptimal AABB.
        /// Flat: [status, xmin,ymin,zmin,xmax,ymax,zmax, use_tri, use_tol, gap]
        fn brep_optimal_aabb_flat(
            path: &str,
            tip_ox: f64,
            tip_oy: f64,
            tip_oz: f64,
            use_triangulation: f64,
            use_shape_tolerance: f64,
        ) -> Vec<f64>;
        fn write_sphere_solid_brep(path: &str, cx: f64, cy: f64, cz: f64, radius: f64) -> bool;
        /// Phase 14.0 — plane ∩ shape: [status, n_polylines, (n_pts, xyz…)*]
        fn brep_plane_section_flat(
            path: &str,
            ox: f64,
            oy: f64,
            oz: f64,
            nx: f64,
            ny: f64,
            nz: f64,
            chord_tol: f64,
            parallel: bool,
        ) -> Vec<f64>;
        /// Cylinder section polylines, flat as `brep_plane_section_flat`.
        fn brep_cylinder_section_flat(
            path: &str,
            ox: f64,
            oy: f64,
            oz: f64,
            dx: f64,
            dy: f64,
            dz: f64,
            radius: f64,
            chord_tol: f64,
            parallel: bool,
        ) -> Vec<f64>;
        /// Phase 14.0 — face normal samples: [status, n, (face_idx, nx,ny,nz, px,py,pz)*]
        fn brep_face_normal_samples_flat(path: &str, uv_frac: f64) -> Vec<f64>;
        /// Phase 14.6/14.7 — trimmed Jacobian samples (see `brep_face_jacobian_samples`).
        fn brep_face_jacobian_samples_flat(path: &str, uv_frac: f64) -> Vec<f64>;
        /// Phase 14.7 — box with cylindrical through-hole.
        fn write_box_with_cyl_hole_brep(
            path: &str,
            xmin: f64,
            ymin: f64,
            zmin: f64,
            xmax: f64,
            ymax: f64,
            zmax: f64,
            hole_r: f64,
        ) -> bool;
        /// Phase 14.7 — planar BSpline face; reparam_mode 0..3.
        fn write_planar_bspline_face_brep(path: &str, w: f64, h: f64, reparam_mode: i32) -> bool;
        /// Phase 14.0 — project seeds: [status, n, (ok, x,y,z, nx,ny,nz)*]
        fn brep_project_along_axis_flat(
            path: &str,
            xyz: &[f64],
            ax: f64,
            ay: f64,
            az: f64,
        ) -> Vec<f64>;
        /// Phase 14.14 — reverse whole BREP shape orientation.
        fn write_brep_shape_reversed(path_in: &str, path_out: &str) -> bool;
        /// Phase 14.13 — torus solid.
        fn write_torus_solid_brep(
            path: &str,
            cx: f64,
            cy: f64,
            cz: f64,
            major_r: f64,
            minor_r: f64,
        ) -> bool;
        /// Phase 14.13 — box with spherical pocket.
        fn write_box_with_sphere_pocket_brep(
            path: &str,
            xmin: f64,
            ymin: f64,
            zmin: f64,
            xmax: f64,
            ymax: f64,
            zmax: f64,
            sphere_r: f64,
        ) -> bool;
        /// Phase 14.15 — hollow box, uniform wall thickness.
        fn write_hollow_box_brep(
            path: &str,
            xmin: f64,
            ymin: f64,
            zmin: f64,
            xmax: f64,
            ymax: f64,
            zmax: f64,
            wall: f64,
        ) -> bool;
        /// Phase 14.15 — cylindrical BSpline face; reparam_mode 0..3.
        fn write_cyl_bspline_face_brep(
            path: &str,
            radius: f64,
            height: f64,
            angle_span_rad: f64,
            reparam_mode: i32,
        ) -> bool;
        /// Phase 14.13 — [status,n,(ok,face,p×3,n×3,kmax,kmin,mean,gauss,flags)*]
        fn brep_curvature_at_points_flat(path: &str, xyz: &[f64]) -> Vec<f64>;
    }
}

/// Query every face of a BREP file for cylindrical surface parameters.
pub fn query_brep_cylinders(path: &std::path::Path) -> Vec<CamCylFace> {
    let flat = ffi::query_brep_cylinders_flat(&path.to_string_lossy());
    let mut out = Vec::with_capacity(flat.len() / 11);
    let mut i = 0;
    while i + 10 < flat.len() {
        out.push(CamCylFace {
            face_index: flat[i] as i32,
            is_cylinder: flat[i + 1] >= 0.5,
            radius: flat[i + 2],
            ax: flat[i + 3],
            ay: flat[i + 4],
            az: flat[i + 5],
            ox: flat[i + 6],
            oy: flat[i + 7],
            oz: flat[i + 8],
            depth: flat[i + 9],
            side: flat[i + 10],
        });
        i += 11;
    }
    out
}

/// Analytical conical faces from a BREP file.
pub fn query_brep_cones(path: &std::path::Path) -> Vec<CamConeFace> {
    let flat = ffi::query_brep_cones_flat(&path.to_string_lossy());
    let mut out = Vec::with_capacity(flat.len() / 16);
    let mut i = 0;
    while i + 15 < flat.len() {
        out.push(CamConeFace {
            face_index: flat[i] as i32,
            is_cone: flat[i + 1] >= 0.5,
            semi_angle: flat[i + 2],
            ref_radius: flat[i + 3],
            ax: flat[i + 4],
            ay: flat[i + 5],
            az: flat[i + 6],
            apex: DVec3::new(flat[i + 7], flat[i + 8], flat[i + 9]),
            location: DVec3::new(flat[i + 10], flat[i + 11], flat[i + 12]),
            depth: flat[i + 13],
            r_min: flat[i + 14],
            r_max: flat[i + 15],
        });
        i += 16;
    }
    out
}

pub fn query_brep_faces_topo(path: &std::path::Path) -> Vec<CamFaceTopo> {
    let flat = ffi::query_brep_faces_topo_flat(&path.to_string_lossy());
    let mut out = Vec::with_capacity(flat.len() / 8);
    let mut i = 0;
    while i + 7 < flat.len() {
        out.push(CamFaceTopo {
            face_index: flat[i] as i32,
            normal: DVec3::new(flat[i + 1], flat[i + 2], flat[i + 3]),
            area: flat[i + 4],
            inner_wire_count: flat[i + 7] as i32,
        });
        i += 8;
    }
    out
}

pub fn query_brep_edges_topo(path: &std::path::Path) -> Vec<CamEdgeTopo> {
    let flat = ffi::query_brep_edges_topo_flat(&path.to_string_lossy());
    let mut out = Vec::with_capacity(flat.len() / 22);
    let mut i = 0;
    while i + 21 < flat.len() {
        out.push(CamEdgeTopo {
            edge_index: flat[i] as i32,
            curve_kind: flat[i + 1] as i32,
            start: DVec3::new(flat[i + 2], flat[i + 3], flat[i + 4]),
            end: DVec3::new(flat[i + 5], flat[i + 6], flat[i + 7]),
            radius: flat[i + 8],
            center: DVec3::new(flat[i + 9], flat[i + 10], flat[i + 11]),
            axis: DVec3::new(flat[i + 12], flat[i + 13], flat[i + 14]),
            mid: DVec3::new(flat[i + 15], flat[i + 16], flat[i + 17]),
            minor_radius: flat[i + 18],
            major_dir: DVec3::new(flat[i + 19], flat[i + 20], flat[i + 21]),
        });
        i += 22;
    }
    out
}

pub fn query_brep_face_edges(path: &std::path::Path) -> Vec<CamFaceEdge> {
    let flat = ffi::query_brep_face_edges_flat(&path.to_string_lossy());
    let mut out = Vec::with_capacity(flat.len() / 2);
    let mut i = 0;
    while i + 1 < flat.len() {
        out.push(CamFaceEdge {
            face_index: flat[i] as i32,
            edge_index: flat[i + 1] as i32,
        });
        i += 2;
    }
    out
}

/// M39 — display edge lines of a BREP file: every edge once, on the nodes of
/// `BRepMesh_IncrementalMesh(shape, tol)` (the display mesh call).
pub fn query_brep_edge_lines(
    path: &std::path::Path,
    tol: f64,
) -> Vec<crate::cad::geometry::EdgeLine> {
    parse_edge_lines(&ffi::query_brep_edge_lines_flat(&path.to_string_lossy(), tol, several_cores()))
}

/// Parse `[edge, kind, nf, face × nf, n, x,y,z × n]` records; a truncated
/// record ends the list.
pub fn parse_edge_lines(flat: &[f64]) -> Vec<crate::cad::geometry::EdgeLine> {
    use crate::cad::geometry::{EdgeLine, EdgeLineKind};
    let mut out = Vec::new();
    let mut i = 0;
    while i + 2 < flat.len() {
        let edge_index = flat[i] as i32;
        let kind = EdgeLineKind::from_code(flat[i + 1] as i32);
        let nf = flat[i + 2] as usize;
        i += 3;
        if i + nf + 1 > flat.len() {
            break;
        }
        let faces: Vec<u32> = flat[i..i + nf].iter().map(|v| *v as u32).collect();
        i += nf;
        let n = flat[i] as usize;
        i += 1;
        if i + n * 3 > flat.len() {
            break;
        }
        let points: Vec<DVec3> = (0..n)
            .map(|k| DVec3::new(flat[i + 3 * k], flat[i + 3 * k + 1], flat[i + 3 * k + 2]))
            .collect();
        i += n * 3;
        if points.len() >= 2 {
            out.push(EdgeLine { kind, points, edge_index, faces });
        }
    }
    out
}

/// One tessellated face wire (outer or inner).
#[derive(Clone, Debug)]
pub struct CamFaceWirePoly {
    pub face_index: i32,
    /// 0 = outer, 1 = inner
    pub wire_kind: i32,
    pub points: Vec<DVec3>,
}

/// Chordal face-wire polylines from OCCT (ordered, closed when possible).
pub fn query_brep_face_wire_points(path: &std::path::Path, chord_tol: f64) -> Vec<CamFaceWirePoly> {
    let flat = ffi::query_brep_face_wire_points_flat(&path.to_string_lossy(), chord_tol);
    let mut out = Vec::new();
    let mut i = 0;
    while i + 2 < flat.len() {
        let face_index = flat[i] as i32;
        let wire_kind = flat[i + 1] as i32;
        let n = flat[i + 2] as usize;
        i += 3;
        if i + n * 3 > flat.len() {
            break;
        }
        let mut points = Vec::with_capacity(n);
        for _ in 0..n {
            points.push(DVec3::new(flat[i], flat[i + 1], flat[i + 2]));
            i += 3;
        }
        if points.len() >= 3 {
            out.push(CamFaceWirePoly {
                face_index,
                wire_kind,
                points,
            });
        }
    }
    out
}

#[cfg(test)]
pub fn write_cone_solid_brep(path: &std::path::Path, r1: f64, r2: f64, h: f64) -> bool {
    ffi::write_cone_solid_brep(&path.to_string_lossy(), r1, r2, h)
}

#[cfg(test)]
pub fn write_countersink_brep(
    path: &std::path::Path,
    r_open: f64,
    r_bore: f64,
    cone_h: f64,
    bore_h: f64,
) -> bool {
    ffi::write_countersink_brep(&path.to_string_lossy(), r_open, r_bore, cone_h, bore_h)
}

#[cfg(test)]
pub fn write_ellipse_face_brep(
    path: &std::path::Path,
    major: f64,
    minor: f64,
    rot_deg: f64,
) -> bool {
    ffi::write_ellipse_face_brep(&path.to_string_lossy(), major, minor, rot_deg)
}

#[cfg(test)]
pub fn write_ellipse_arc_brep(
    path: &std::path::Path,
    major: f64,
    minor: f64,
    u0: f64,
    u1: f64,
) -> bool {
    ffi::write_ellipse_arc_brep(&path.to_string_lossy(), major, minor, u0, u1)
}

/// OCCT B-Rep point classification (not AABB, not display mesh).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BrepPointClass {
    Outside,
    Inside,
    OnBoundary,
    Unknown,
}

impl BrepPointClass {
    fn from_code(code: i32) -> Self {
        match code {
            0 => Self::Outside,
            1 => Self::Inside,
            2 => Self::OnBoundary,
            _ => Self::Unknown,
        }
    }
}

/// Process-wide lock: OCCT is not thread-safe across concurrent FFI calls.
fn occt_lock() -> std::sync::MutexGuard<'static, ()> {
    static LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
    LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

/// Whether one OCCT call may use several cores (sections and meshing; OCCT
/// leaves it off by default). Points and triangles are the same either way.
/// `CAM_OCCT_ONE_CORE=1` turns it off, to compare or to find a fault.
fn several_cores() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("CAM_OCCT_ONE_CORE").is_none_or(|v| v != "1"))
}

/// Classify points against a BREP file with `BRepClass3d_SolidClassifier`.
///
/// `tol` is the OCCT classifier tolerance [mm]; use `1e-7` when unsure.
/// Multi-solid compounds: Inside if inside any solid (legacy union semantics).
/// Serialized via a process-wide mutex (OCCT is not thread-safe).
pub fn classify_brep_points(
    path: &std::path::Path,
    points: &[DVec3],
    tol: f64,
) -> Vec<BrepPointClass> {
    let mut xyz = Vec::with_capacity(points.len() * 3);
    for p in points {
        xyz.push(p.x);
        xyz.push(p.y);
        xyz.push(p.z);
    }
    let _guard = occt_lock();
    let codes = ffi::classify_brep_points_flat(&path.to_string_lossy(), &xyz, tol);
    codes.into_iter().map(BrepPointClass::from_code).collect()
}

/// Convenience: classify a single point.
pub fn classify_brep_point(path: &std::path::Path, point: DVec3, tol: f64) -> BrepPointClass {
    classify_brep_points(path, &[point], tol)
        .into_iter()
        .next()
        .unwrap_or(BrepPointClass::Unknown)
}

/// Phase 14.16 — Face→Solid ownership map.
///
/// `solid_of_face[i]`: ≥0 owning solid; −1 no solid (open shell); −2 conflict.
#[derive(Debug, Clone)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct BrepFaceSolidMap {
    pub n_faces: i32,
    pub n_solids: i32,
    pub solid_of_face: Vec<i32>,
}

pub fn brep_face_solid_map(path: &std::path::Path) -> BrepFaceSolidMap {
    let _guard = occt_lock();
    let flat = ffi::brep_face_solid_map_flat(&path.to_string_lossy());
    if flat.len() < 2 {
        return BrepFaceSolidMap {
            n_faces: 0,
            n_solids: 0,
            solid_of_face: Vec::new(),
        };
    }
    let n_faces = flat[0];
    let n_solids = flat[1];
    let solid_of_face = flat[2..].to_vec();
    BrepFaceSolidMap {
        n_faces,
        n_solids,
        solid_of_face,
    }
}

/// Phase 14.16 — classify points against one solid index only.
pub fn classify_brep_points_on_solid(
    path: &std::path::Path,
    solid_idx: i32,
    points: &[DVec3],
    tol: f64,
) -> Vec<BrepPointClass> {
    let mut xyz = Vec::with_capacity(points.len() * 3);
    for p in points {
        xyz.push(p.x);
        xyz.push(p.y);
        xyz.push(p.z);
    }
    let _guard = occt_lock();
    let codes =
        ffi::classify_brep_points_on_solid_flat(&path.to_string_lossy(), solid_idx, &xyz, tol);
    codes.into_iter().map(BrepPointClass::from_code).collect()
}

/// Phase 14.16 — per-point: true if Inside any solid other than `owning_solid[i]`.
pub fn points_hidden_by_foreign_solid(
    path: &std::path::Path,
    owning_solid: &[i32],
    points: &[DVec3],
    tol: f64,
) -> Vec<bool> {
    let mut xyz = Vec::with_capacity(points.len() * 3);
    for p in points {
        xyz.push(p.x);
        xyz.push(p.y);
        xyz.push(p.z);
    }
    let _guard = occt_lock();
    let flags =
        ffi::points_hidden_by_foreign_solid_flat(&path.to_string_lossy(), owning_solid, &xyz, tol);
    flags.into_iter().map(|v| v != 0).collect()
}

/// Result of `BRepExtrema_DistShapeShape` (or cylinder↔BREP).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BrepDistStatus {
    Ok,
    NullShape,
    KernelError,
    NoSolution,
}

impl BrepDistStatus {
    fn from_code(c: f64) -> Self {
        match c as i32 {
            0 => Self::Ok,
            1 => Self::NullShape,
            3 => Self::NoSolution,
            _ => Self::KernelError,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct BrepDistance {
    pub status: BrepDistStatus,
    pub distance_mm: f64,
}

fn parse_dist_flat(flat: &[f64]) -> BrepDistance {
    if flat.len() < 8 {
        return BrepDistance {
            status: BrepDistStatus::KernelError,
            distance_mm: f64::NAN,
        };
    }
    BrepDistance {
        status: BrepDistStatus::from_code(flat[0]),
        distance_mm: flat[1],
    }
}

/// Validate a BREP file for solid collision use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BrepValidation {
    Ok { solids: u32, faces: u32 },
    NullOrEmpty,
    FacesOnly { faces: u32 },
    KernelError,
}

pub fn validate_brep(path: &std::path::Path) -> BrepValidation {
    let _guard = occt_lock();
    let flat = ffi::validate_brep_flat(&path.to_string_lossy());
    if flat.len() < 3 {
        return BrepValidation::KernelError;
    }
    match flat[0] as i32 {
        0 => BrepValidation::Ok {
            solids: flat[1] as u32,
            faces: flat[2] as u32,
        },
        1 => BrepValidation::NullOrEmpty,
        3 => BrepValidation::FacesOnly {
            faces: flat[2] as u32,
        },
        _ => BrepValidation::KernelError,
    }
}

/// Result of `BRepBndLib::AddOptimal` (Phase 13.33).
#[derive(Debug, Clone, Copy)]
#[cfg(test)]
pub struct BrepOptimalAabb {
    pub ok: bool,
    pub min: DVec3,
    pub max: DVec3,
    pub used_triangulation: bool,
    pub used_shape_tolerance: bool,
    pub gap: f64,
    pub status_code: i32,
}

/// Certified AABB: AddOptimal with triangulation **off**, shape tolerance **on**.
///
/// `tip_origin` translates BREP local → tip frame before boxing.
#[cfg(test)]
pub fn brep_optimal_aabb_tip(
    path: &std::path::Path,
    tip_origin: DVec3,
    use_triangulation: bool,
    use_shape_tolerance: bool,
) -> BrepOptimalAabb {
    let _guard = occt_lock();
    let flat = ffi::brep_optimal_aabb_flat(
        &path.to_string_lossy(),
        tip_origin.x,
        tip_origin.y,
        tip_origin.z,
        if use_triangulation { 1.0 } else { 0.0 },
        if use_shape_tolerance { 1.0 } else { 0.0 },
    );
    if flat.len() < 10 {
        return BrepOptimalAabb {
            ok: false,
            min: DVec3::ZERO,
            max: DVec3::ZERO,
            used_triangulation: use_triangulation,
            used_shape_tolerance: use_shape_tolerance,
            gap: 0.0,
            status_code: 2,
        };
    }
    let status = flat[0] as i32;
    BrepOptimalAabb {
        ok: status == 0,
        min: DVec3::new(flat[1], flat[2], flat[3]),
        max: DVec3::new(flat[4], flat[5], flat[6]),
        used_triangulation: flat[7] >= 0.5,
        used_shape_tolerance: flat[8] >= 0.5,
        gap: flat[9],
        status_code: status,
    }
}

/// Certified tight box of the B-Rep at `path` (`AddOptimal`, exact
/// geometry, without the shape tolerances); `None` when OCCT gives none.
pub fn brep_certified_aabb(path: &std::path::Path) -> Option<(DVec3, DVec3)> {
    let _guard = occt_lock();
    let flat = ffi::brep_optimal_aabb_flat(&path.to_string_lossy(), 0.0, 0.0, 0.0, 0.0, 0.0);
    if flat.len() < 10 || flat[0] as i32 != 0 || flat[1..7].iter().any(|v| !v.is_finite()) {
        return None;
    }
    Some((DVec3::new(flat[1], flat[2], flat[3]), DVec3::new(flat[4], flat[5], flat[6])))
}

pub fn write_box_solid_brep(path: &std::path::Path, min: DVec3, max: DVec3) -> bool {
    let _guard = occt_lock();
    ffi::write_box_solid_brep(
        &path.to_string_lossy(),
        min.x,
        min.y,
        min.z,
        max.x,
        max.y,
        max.z,
    )
}

/// Write the B-Rep at `src` placed by the world matrix `m` to `dst`.
/// False when `m` is no similarity (non-uniform scale / shear) or OCCT fails.
pub fn write_transformed_brep(src: &std::path::Path, dst: &std::path::Path, m: glam::DMat4) -> bool {
    // Similarity only: orthogonal axes of equal length (OCCT does not refuse
    // a non-uniform scale on its own).
    let (x, y, z) = (m.x_axis.truncate(), m.y_axis.truncate(), m.z_axis.truncate());
    let l = x.length();
    let tol = 1e-9 * l.max(1.0);
    if l < 1e-12
        || (y.length() - l).abs() > tol
        || (z.length() - l).abs() > tol
        || x.dot(y).abs() > tol * l
        || y.dot(z).abs() > tol * l
        || x.dot(z).abs() > tol * l
        || m.w_axis.truncate().is_nan()
    {
        return false;
    }
    let c = m.to_cols_array_2d();
    // Row-major 3×4 (rotation | translation) from the column-major matrix.
    let rows = [
        c[0][0], c[1][0], c[2][0], c[3][0],
        c[0][1], c[1][1], c[2][1], c[3][1],
        c[0][2], c[1][2], c[2][2], c[3][2],
    ];
    let _guard = occt_lock();
    ffi::write_transformed_brep(&src.to_string_lossy(), &dst.to_string_lossy(), &rows)
}

#[cfg(test)]
pub fn write_compound_two_brep(
    path_out: &std::path::Path,
    path_a: &std::path::Path,
    path_b: &std::path::Path,
) -> bool {
    let _guard = occt_lock();
    ffi::write_compound_two_brep(
        &path_out.to_string_lossy(),
        &path_a.to_string_lossy(),
        &path_b.to_string_lossy(),
    )
}

#[cfg(test)]
pub fn write_cylinder_solid_brep(
    path: &std::path::Path,
    origin: DVec3,
    axis: DVec3,
    radius: f64,
    height: f64,
) -> bool {
    let _guard = occt_lock();
    ffi::write_cylinder_solid_brep(
        &path.to_string_lossy(),
        origin.x,
        origin.y,
        origin.z,
        axis.x,
        axis.y,
        axis.z,
        radius,
        height,
    )
}

/// `BRepExtrema_DistShapeShape` between two BREP files (same coordinate frame).
#[cfg(test)]
pub fn dist_brep_brep(
    path_a: &std::path::Path,
    path_b: &std::path::Path,
    deflection: f64,
) -> BrepDistance {
    let _guard = occt_lock();
    let flat = ffi::dist_brep_brep_flat(
        &path_a.to_string_lossy(),
        &path_b.to_string_lossy(),
        deflection,
    );
    parse_dist_flat(&flat)
}

/// Distance from a world/local cylinder to an obstacle BREP (same frame).
pub fn dist_cylinder_brep(
    obst_path: &std::path::Path,
    origin: DVec3,
    axis: DVec3,
    radius: f64,
    height: f64,
    deflection: f64,
) -> BrepDistance {
    let _guard = occt_lock();
    let flat = ffi::dist_cylinder_brep_flat(
        &obst_path.to_string_lossy(),
        origin.x,
        origin.y,
        origin.z,
        axis.x,
        axis.y,
        axis.z,
        radius,
        height,
        deflection,
    );
    parse_dist_flat(&flat)
}

/// Phase 13.11 — BREP shape-cache controls (must hold process OCCT lock semantics).
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct BrepShapeCacheStats {
    pub hits: u64,
    pub misses: u64,
    pub loads: u64,
    pub entries: u64,
    pub enabled: bool,
}

pub fn brep_cache_set_enabled(on: bool) {
    let _guard = occt_lock();
    ffi::brep_cache_set_enabled(on);
}

pub fn brep_cache_invalidate_path(path: &std::path::Path) {
    let _guard = occt_lock();
    ffi::brep_cache_invalidate_path(&path.to_string_lossy());
}

pub fn brep_cache_clear() {
    let _guard = occt_lock();
    ffi::brep_cache_clear();
}

pub fn brep_cache_stats() -> BrepShapeCacheStats {
    let _guard = occt_lock();
    let flat = ffi::brep_cache_stats_flat();
    if flat.len() < 5 {
        return BrepShapeCacheStats::default();
    }
    BrepShapeCacheStats {
        hits: flat[0] as u64,
        misses: flat[1] as u64,
        loads: flat[2] as u64,
        entries: flat[3] as u64,
        enabled: flat[4] >= 0.5,
    }
}

#[cfg(test)]
pub fn write_sphere_solid_brep(path: &std::path::Path, center: DVec3, radius: f64) -> bool {
    let _guard = occt_lock();
    ffi::write_sphere_solid_brep(
        &path.to_string_lossy(),
        center.x,
        center.y,
        center.z,
        radius,
    )
}

#[cfg(test)]
/// Phase 14.7 — rectangular box with cylindrical through-hole.
pub fn write_box_with_cyl_hole_brep(
    path: &std::path::Path,
    min: DVec3,
    max: DVec3,
    hole_r: f64,
) -> bool {
    let _guard = occt_lock();
    ffi::write_box_with_cyl_hole_brep(
        &path.to_string_lossy(),
        min.x,
        min.y,
        min.z,
        max.x,
        max.y,
        max.z,
        hole_r,
    )
}

#[cfg(test)]
/// Phase 14.7 — planar BSpline face; `reparam_mode` 0=uniform, 1=U-cluster, 2=V-cluster, 3=aniso.
pub fn write_planar_bspline_face_brep(
    path: &std::path::Path,
    w: f64,
    h: f64,
    reparam_mode: i32,
) -> bool {
    let _guard = occt_lock();
    ffi::write_planar_bspline_face_brep(&path.to_string_lossy(), w, h, reparam_mode)
}

// ---- Phase 14.0 finishing geometry -----------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BrepFinishStatus {
    Ok,
    NullShape,
    KernelError,
    Empty,
    /// Phase 14.7 — max samples / refinement depth exhausted (fail-closed).
    ResourceLimit,
}

impl BrepFinishStatus {
    fn from_code(c: f64) -> Self {
        match c as i32 {
            0 => Self::Ok,
            1 => Self::NullShape,
            3 => Self::Empty,
            4 => Self::ResourceLimit,
            _ => Self::KernelError,
        }
    }
}

/// One polyline from a plane ∩ B-Rep section.
#[derive(Debug, Clone)]
pub struct BrepSectionPolyline {
    pub points: Vec<DVec3>,
}

/// Plane section of a BREP file (world / shape frame).
pub fn brep_plane_section(
    path: &std::path::Path,
    origin: DVec3,
    normal: DVec3,
    chord_tol: f64,
) -> Result<Vec<BrepSectionPolyline>, BrepFinishStatus> {
    let _guard = occt_lock();
    let flat = ffi::brep_plane_section_flat(
        &path.to_string_lossy(),
        origin.x,
        origin.y,
        origin.z,
        normal.x,
        normal.y,
        normal.z,
        chord_tol,
        several_cores(),
    );
    parse_section(&flat)
}

fn parse_section(flat: &[f64]) -> Result<Vec<BrepSectionPolyline>, BrepFinishStatus> {
    if flat.len() < 2 {
        return Err(BrepFinishStatus::KernelError);
    }
    let status = BrepFinishStatus::from_code(flat[0]);
    if status != BrepFinishStatus::Ok {
        return Err(status);
    }
    let n_poly = flat[1] as usize;
    let mut out = Vec::with_capacity(n_poly);
    let mut i = 2;
    for _ in 0..n_poly {
        if i >= flat.len() {
            break;
        }
        let n_pts = flat[i] as usize;
        i += 1;
        if i + n_pts * 3 > flat.len() {
            break;
        }
        let mut pts = Vec::with_capacity(n_pts);
        for _ in 0..n_pts {
            pts.push(DVec3::new(flat[i], flat[i + 1], flat[i + 2]));
            i += 3;
        }
        if pts.len() >= 2 {
            out.push(BrepSectionPolyline { points: pts });
        }
    }
    Ok(out)
}

/// Section polylines of a B-Rep with the cylinder of `radius` about the axis
/// through `origin` along `dir` (a round tube's wall cut in its middle).
pub fn brep_cylinder_section(
    path: &std::path::Path,
    origin: DVec3,
    dir: DVec3,
    radius: f64,
    chord_tol: f64,
) -> Result<Vec<BrepSectionPolyline>, BrepFinishStatus> {
    let _guard = occt_lock();
    let flat = ffi::brep_cylinder_section_flat(
        &path.to_string_lossy(),
        origin.x,
        origin.y,
        origin.z,
        dir.x,
        dir.y,
        dir.z,
        radius,
        chord_tol,
        several_cores(),
    );
    parse_section(&flat)
}

/// One UV-grid normal sample on a face.
#[derive(Debug, Clone, Copy)]
pub struct BrepNormalSample {
    pub face_index: i32,
    pub normal: DVec3,
    pub point: DVec3,
}

pub fn brep_face_normal_samples(
    path: &std::path::Path,
    uv_frac: f64,
) -> Result<Vec<BrepNormalSample>, BrepFinishStatus> {
    let _guard = occt_lock();
    let flat = ffi::brep_face_normal_samples_flat(&path.to_string_lossy(), uv_frac);
    if flat.len() < 2 {
        return Err(BrepFinishStatus::KernelError);
    }
    let status = BrepFinishStatus::from_code(flat[0]);
    if status != BrepFinishStatus::Ok && status != BrepFinishStatus::Empty {
        return Err(status);
    }
    let n = flat[1] as usize;
    let mut out = Vec::with_capacity(n);
    let mut i = 2;
    for _ in 0..n {
        if i + 6 >= flat.len() {
            break;
        }
        out.push(BrepNormalSample {
            face_index: flat[i] as i32,
            normal: DVec3::new(flat[i + 1], flat[i + 2], flat[i + 3]),
            point: DVec3::new(flat[i + 4], flat[i + 5], flat[i + 6]),
        });
        i += 7;
    }
    Ok(out)
}

/// Per-face Jacobian quadrature summary (Phase 14.6).
#[derive(Debug, Clone, Copy)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct BrepJacFaceSummary {
    pub face_index: i32,
    pub occt_area: f64,
    #[allow(non_snake_case)] // mirrors native/occt_finish.hxx (dA = area element)
    pub sum_dA: f64,
    pub n_out: i32,
    pub n_singular: i32,
    pub u_periodic: bool,
    pub v_periodic: bool,
    pub n_partial: i32,
    #[allow(non_snake_case)] // mirrors native/occt_finish.hxx
    pub uncertain_dA: f64,
}

/// Trimmed UV cell sample with surface Jacobian (Phase 14.6).
#[derive(Debug, Clone, Copy)]
pub struct BrepJacSample {
    pub face_index: i32,
    pub normal: DVec3,
    pub point: DVec3,
    /// Cell area weight dA = |Su×Sv|·Δu·Δv [mm²].
    #[allow(non_snake_case)] // mirrors native/occt_finish.hxx
    pub dA: f64,
    /// bit0 ok_in, bit1 singular, bit2 on_boundary.
    pub flags: i32,
}

#[derive(Debug, Clone)]
pub struct BrepJacSampleSet {
    pub faces: Vec<BrepJacFaceSummary>,
    pub samples: Vec<BrepJacSample>,
    /// True when max_samples / max_depth budget was exhausted (must not claim Converged).
    pub resource_limit_hit: bool,
}

pub fn brep_face_jacobian_samples(
    path: &std::path::Path,
    uv_frac: f64,
) -> Result<BrepJacSampleSet, BrepFinishStatus> {
    let _guard = occt_lock();
    let flat = ffi::brep_face_jacobian_samples_flat(&path.to_string_lossy(), uv_frac);
    if flat.len() < 3 {
        return Err(BrepFinishStatus::KernelError);
    }
    let status = BrepFinishStatus::from_code(flat[0]);
    let resource_limit_hit = status == BrepFinishStatus::ResourceLimit;
    if status != BrepFinishStatus::Ok && status != BrepFinishStatus::Empty && !resource_limit_hit {
        return Err(status);
    }
    let n_samp = flat[1] as usize;
    let n_faces = flat[2] as usize;
    let mut i = 3;
    let mut faces = Vec::with_capacity(n_faces);
    for _ in 0..n_faces {
        if i + 9 >= flat.len() {
            break;
        }
        faces.push(BrepJacFaceSummary {
            face_index: flat[i] as i32,
            occt_area: flat[i + 1],
            sum_dA: flat[i + 2],
            n_out: flat[i + 4] as i32,
            n_singular: flat[i + 5] as i32,
            u_periodic: flat[i + 6] >= 0.5,
            v_periodic: flat[i + 7] >= 0.5,
            n_partial: flat[i + 8] as i32,
            uncertain_dA: flat[i + 9],
        });
        i += 10;
    }
    let mut samples = Vec::with_capacity(n_samp);
    for _ in 0..n_samp {
        if i + 9 >= flat.len() {
            break;
        }
        samples.push(BrepJacSample {
            face_index: flat[i] as i32,
            normal: DVec3::new(flat[i + 1], flat[i + 2], flat[i + 3]),
            point: DVec3::new(flat[i + 4], flat[i + 5], flat[i + 6]),
            dA: flat[i + 8],
            flags: flat[i + 9] as i32,
        });
        i += 10;
    }
    Ok(BrepJacSampleSet {
        faces,
        samples,
        resource_limit_hit,
    })
}

/// Projection of a seed onto the nearest B-Rep surface.
#[derive(Debug, Clone, Copy)]
pub struct BrepProjectHit {
    pub ok: bool,
    pub point: DVec3,
    pub normal: DVec3,
}

/// Phase 14.13 — principal curvature sample at a projected surface point.
#[derive(Debug, Clone, Copy)]
pub struct BrepCurvatureSample {
    pub ok: bool,
    pub face_index: i32,
    pub point: DVec3,
    pub normal: DVec3,
    /// OCCT MaxCurvature [1/mm].
    pub k_max: f64,
    /// OCCT MinCurvature [1/mm].
    pub k_min: f64,
    pub mean: f64,
    pub gauss: f64,
    /// bit0=curv_defined, bit1=uncertain, bit2=near_boundary, bit3=weak_proj
    pub flags: i32,
}

impl BrepCurvatureSample {
    pub fn curvature_defined(self) -> bool {
        self.ok && (self.flags & 1) != 0
    }
    pub fn uncertain(self) -> bool {
        !self.ok || (self.flags & 2) != 0 || (self.flags & 8) != 0
    }
    pub fn near_boundary(self) -> bool {
        (self.flags & 4) != 0
    }
}

#[cfg(test)]
pub fn write_brep_shape_reversed(path_in: &std::path::Path, path_out: &std::path::Path) -> bool {
    let _guard = occt_lock();
    ffi::write_brep_shape_reversed(&path_in.to_string_lossy(), &path_out.to_string_lossy())
}

#[cfg(test)]
pub fn write_torus_solid_brep(
    path: &std::path::Path,
    center: DVec3,
    major_r: f64,
    minor_r: f64,
) -> bool {
    ffi::write_torus_solid_brep(
        &path.to_string_lossy(),
        center.x,
        center.y,
        center.z,
        major_r,
        minor_r,
    )
}

#[cfg(test)]
pub fn write_box_with_sphere_pocket_brep(
    path: &std::path::Path,
    min: DVec3,
    max: DVec3,
    sphere_r: f64,
) -> bool {
    let _guard = occt_lock();
    ffi::write_box_with_sphere_pocket_brep(
        &path.to_string_lossy(),
        min.x,
        min.y,
        min.z,
        max.x,
        max.y,
        max.z,
        sphere_r,
    )
}

#[cfg(test)]
pub fn write_hollow_box_brep(path: &std::path::Path, min: DVec3, max: DVec3, wall: f64) -> bool {
    let _guard = occt_lock();
    ffi::write_hollow_box_brep(
        &path.to_string_lossy(),
        min.x,
        min.y,
        min.z,
        max.x,
        max.y,
        max.z,
        wall,
    )
}

#[cfg(test)]
pub fn write_cyl_bspline_face_brep(
    path: &std::path::Path,
    radius: f64,
    height: f64,
    angle_span_rad: f64,
    reparam_mode: i32,
) -> bool {
    let _guard = occt_lock();
    ffi::write_cyl_bspline_face_brep(
        &path.to_string_lossy(),
        radius,
        height,
        angle_span_rad,
        reparam_mode,
    )
}

/// Project seeds to nearest B-Rep surface and evaluate principal curvatures (order-2 SLProps).
pub fn brep_curvature_at_points(
    path: &std::path::Path,
    seeds: &[DVec3],
) -> Result<Vec<BrepCurvatureSample>, BrepFinishStatus> {
    let mut xyz = Vec::with_capacity(seeds.len() * 3);
    for p in seeds {
        xyz.push(p.x);
        xyz.push(p.y);
        xyz.push(p.z);
    }
    let _guard = occt_lock();
    let flat = ffi::brep_curvature_at_points_flat(&path.to_string_lossy(), &xyz);
    if flat.len() < 2 {
        return Err(BrepFinishStatus::KernelError);
    }
    let status = BrepFinishStatus::from_code(flat[0]);
    if status != BrepFinishStatus::Ok {
        return Err(status);
    }
    let n = flat[1] as usize;
    let mut out = Vec::with_capacity(n);
    let mut i = 2;
    for _ in 0..n {
        if i + 12 >= flat.len() {
            break;
        }
        out.push(BrepCurvatureSample {
            ok: flat[i] >= 0.5,
            face_index: flat[i + 1] as i32,
            point: DVec3::new(flat[i + 2], flat[i + 3], flat[i + 4]),
            normal: DVec3::new(flat[i + 5], flat[i + 6], flat[i + 7]),
            k_max: flat[i + 8],
            k_min: flat[i + 9],
            mean: flat[i + 10],
            gauss: flat[i + 11],
            flags: flat[i + 12] as i32,
        });
        i += 13;
    }
    Ok(out)
}

pub fn brep_project_along_axis(
    path: &std::path::Path,
    seeds: &[DVec3],
    axis: DVec3,
) -> Result<Vec<BrepProjectHit>, BrepFinishStatus> {
    let mut xyz = Vec::with_capacity(seeds.len() * 3);
    for p in seeds {
        xyz.push(p.x);
        xyz.push(p.y);
        xyz.push(p.z);
    }
    let _guard = occt_lock();
    let flat =
        ffi::brep_project_along_axis_flat(&path.to_string_lossy(), &xyz, axis.x, axis.y, axis.z);
    if flat.len() < 2 {
        return Err(BrepFinishStatus::KernelError);
    }
    let status = BrepFinishStatus::from_code(flat[0]);
    if status != BrepFinishStatus::Ok {
        return Err(status);
    }
    let n = flat[1] as usize;
    let mut out = Vec::with_capacity(n);
    let mut i = 2;
    for _ in 0..n {
        if i + 6 >= flat.len() {
            break;
        }
        out.push(BrepProjectHit {
            ok: flat[i] >= 0.5,
            point: DVec3::new(flat[i + 1], flat[i + 2], flat[i + 3]),
            normal: DVec3::new(flat[i + 4], flat[i + 5], flat[i + 6]),
        });
        i += 7;
    }
    Ok(out)
}

// ---- Phase 14.35.2 — face-mapped tessellation bridge (raw access) ------------

/// Raw flat output of `mesh_brep_faces_flat` (decoded in `cam::face_mapped_mesh`).
pub fn mesh_brep_faces_raw(
    path: &std::path::Path,
    linear: f64,
    angular: f64,
    relative: bool,
    clean_first: bool,
    strip_face: i32,
) -> Vec<f64> {
    let _guard = occt_lock();
    ffi::mesh_brep_faces_flat(
        &path.to_string_lossy(),
        linear,
        angular,
        relative,
        clean_first,
        strip_face,
        several_cores(),
    )
}

#[cfg(test)]
/// Test fixture: box `dx×dy×dz` placed with a `TopLoc_Location` (rotZ then translate).
pub fn write_located_box_brep(
    path: &std::path::Path,
    size: DVec3,
    translation: DVec3,
    rot_z_deg: f64,
) -> bool {
    let _guard = occt_lock();
    ffi::write_located_box_brep(
        &path.to_string_lossy(),
        size.x,
        size.y,
        size.z,
        translation.x,
        translation.y,
        translation.z,
        rot_z_deg,
    )
}

#[cfg(test)]
mod transformed_brep_tests {
    use super::*;

    /// A box written at its scene pose: inside there, outside at the import pose.
    #[test]
    fn transformed_brep_is_at_the_scene_pose() {
        let dir = tempfile::tempdir().unwrap();
        let (a, b) = (dir.path().join("a.brep"), dir.path().join("b.brep"));
        assert!(write_box_solid_brep(&a, DVec3::ZERO, DVec3::new(10.0, 10.0, 10.0)));
        let m = glam::DMat4::from_translation(DVec3::new(-150.0, -60.0, 0.0));
        assert!(write_transformed_brep(&a, &b, m));
        let c = classify_brep_points(&b, &[DVec3::new(-145.0, -55.0, 5.0), DVec3::new(5.0, 5.0, 5.0)], 1e-6);
        assert_eq!(c[0], BrepPointClass::Inside, "{c:?}");
        assert_eq!(c[1], BrepPointClass::Outside, "{c:?}");
        // Not a similarity (non-uniform scale): refused.
        assert!(!write_transformed_brep(&a, &b, glam::DMat4::from_scale(DVec3::new(2.0, 1.0, 1.0))));
    }

    /// Classified points are remembered by the file's content (planning
    /// writes the same body to a fresh file each run): the same answers
    /// under another name; a path written anew with another solid answers
    /// for that one, not from memory.
    #[test]
    fn classified_points_follow_the_file_content() {
        let dir = tempfile::tempdir().unwrap();
        let (a, b) = (dir.path().join("a.brep"), dir.path().join("b.brep"));
        assert!(write_box_solid_brep(&a, DVec3::ZERO, DVec3::new(10.0, 10.0, 10.0)));
        let pts = [DVec3::new(5.0, 5.0, 5.0), DVec3::new(15.0, 5.0, 5.0), DVec3::new(10.0, 5.0, 5.0), DVec3::new(500.0, 0.0, 0.0)];
        let first = classify_brep_points(&a, &pts, 1e-6);
        assert_eq!(first, [BrepPointClass::Inside, BrepPointClass::Outside, BrepPointClass::OnBoundary, BrepPointClass::Outside]);
        std::fs::copy(&a, &b).unwrap();
        assert_eq!(classify_brep_points(&b, &pts, 1e-6), first);
        assert_eq!(classify_brep_points(&a, &pts, 1e-6), first);
        // The same path, now a box from 10 to 20 in X.
        brep_cache_invalidate_path(&a);
        assert!(write_box_solid_brep(&a, DVec3::new(10.0, 0.0, 0.0), DVec3::new(20.0, 10.0, 10.0)));
        brep_cache_invalidate_path(&a);
        let moved = classify_brep_points(&a, &pts, 1e-6);
        assert_eq!(moved, [BrepPointClass::Outside, BrepPointClass::Inside, BrepPointClass::OnBoundary, BrepPointClass::Outside]);
    }
}

#[cfg(test)]
mod shape_cache_tests {
    use super::*;

    /// Child of [`the_shape_cache_does_not_grow_with_every_file`]: a process
    /// of its own, the cache is shared by all threads of one.
    #[test]
    #[ignore = "child process of the cache test"]
    fn shape_cache_child() {
        brep_cache_clear();
        let one = DVec3::ONE;
        // Temporary files, each gone after its query: 16 entries stay.
        for _ in 0..100 {
            let dir = tempfile::tempdir().unwrap();
            let p = dir.path().join("a.brep");
            assert!(write_box_solid_brep(&p, DVec3::ZERO, one));
            brep_cache_invalidate_path(&p);
            assert_eq!(query_brep_faces_topo(&p).len(), 6);
        }
        assert_eq!(brep_cache_stats().entries, 16);
        // The bodies of a large assembly (their files exist) all stay,
        // whatever temporary files come between.
        let dir = tempfile::tempdir().unwrap();
        let live: Vec<_> = (0..40).map(|i| dir.path().join(format!("body{i}.brep"))).collect();
        for p in &live {
            assert!(write_box_solid_brep(p, DVec3::ZERO, one));
            query_brep_faces_topo(p);
        }
        for _ in 0..30 {
            let dir = tempfile::tempdir().unwrap();
            let p = dir.path().join("a.brep");
            assert!(write_box_solid_brep(&p, DVec3::ZERO, one));
        }
        let before = brep_cache_stats();
        for p in &live {
            query_brep_faces_topo(p);
        }
        let after = brep_cache_stats();
        assert_eq!(after.hits - before.hits, 40, "{before:?} {after:?}");
        assert_eq!(after.loads, before.loads);
        assert!(after.entries <= 41, "{after:?}");
        // Importing and recognising a part leaves nothing behind.
        let part = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/tasche_1.step");
        drop(dir);
        for _ in 0..2 {
            let (mut doc, _) = crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new())
                .import(&part, 0.2)
                .unwrap();
            crate::cam::engine::CamEngine::new().run_recognition(&mut doc).unwrap();
        }
        let end = brep_cache_stats();
        assert!(end.entries <= 16 && end.loads > after.loads + 32, "{end:?}");
    }

    /// 2026-12-16: every file ever read stayed in memory (6 GB after
    /// clamping an engraved cylinder a few times).
    #[test]
    fn the_shape_cache_does_not_grow_with_every_file() {
        let out = std::process::Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "cad::occt_cyl::shape_cache_tests::shape_cache_child", "--ignored", "--test-threads=1"])
            .output()
            .unwrap();
        let text = String::from_utf8_lossy(&out.stdout);
        assert!(out.status.success() && text.contains("1 passed"), "{text}{}", String::from_utf8_lossy(&out.stderr));
    }
}

#[cfg(test)]
mod several_cores_tests {
    use super::*;

    /// OCCT on several cores gives the same sections, edge lines and mesh as
    /// on one, point for point and in the same order: the NC program must
    /// not depend on the computer.
    #[test]
    fn several_cores_give_the_same_points_as_one() {
        let dir = tempfile::tempdir().unwrap();
        for name in ["baluster", "feature_gallery", "engraved_cylinder"] {
            let step = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("testdata/{name}.step"));
            let shape = crate::cad::step_io::read_step(&step).unwrap();
            let file = dir.path().join(format!("{name}.brep"));
            let file = file.to_string_lossy();
            assert!(shape.write_brep_text(&*file).is_ok(), "{name}");
            let mesh = |par| {
                let mut m = ffi::mesh_brep_faces_flat(&file, 0.05, 0.1, false, true, -1, par);
                assert_eq!((m[0], m[13]), (0.0, f64::from(u8::from(par))), "{name}: status, in parallel");
                m[13] = 0.0;
                m
            };
            let one = mesh(false);
            assert!(one == mesh(true), "{name}: mesh");
            assert!(ffi::query_brep_edge_lines_flat(&file, 0.1, false) == ffi::query_brep_edge_lines_flat(&file, 0.1, true), "{name}: edges");
            let b = shape_box(&shape);
            let mut cut = 0;
            for k in 0..8 {
                let p = b.0 + (b.1 - b.0) * ((k as f64 + 0.5) / 8.0);
                for n in [DVec3::X, DVec3::Z] {
                    let sec = |par| ffi::brep_plane_section_flat(&file, p.x, p.y, p.z, n.x, n.y, n.z, 0.01, par);
                    let one = sec(false);
                    cut += usize::from(one[0] == 0.0);
                    for _ in 0..3 {
                        assert!(one == sec(true), "{name}: section at {p} along {n}");
                    }
                }
            }
            assert!(cut >= 12, "{name}: only {cut} sections cut the part");
        }
    }

    fn shape_box(s: &opencascade::primitives::Shape) -> (DVec3, DVec3) {
        let b = opencascade::bounding_box::aabb(s);
        (b.min(), b.max())
    }
}

#pragma once

#include "occt_bnd.hxx"
#include "occt_cyl.hxx"
#include "occt_edges.hxx"
#include "occt_extrema.hxx"
#include "occt_finish.hxx"
#include "occt_mesh.hxx"
#include "occt_point_class.hxx"
#include "occt_topo.hxx"
#include "rust/cxx.h"

namespace cam_occt {

/// Packed records: 11 f64 per face —
/// [face_index, is_cylinder(0/1), radius, ax, ay, az, ox, oy, oz, depth, side]
inline rust::Vec<double> query_brep_cylinders_flat(rust::Str path) {
  const auto raw = cam_query_brep_cylinders(std::string(path));
  rust::Vec<double> out;
  out.reserve(raw.size() * 11);
  for (const CamCylFaceRaw &r : raw) {
    out.push_back(static_cast<double>(r.face_index));
    out.push_back(r.is_cylinder ? 1.0 : 0.0);
    out.push_back(r.radius);
    out.push_back(r.ax);
    out.push_back(r.ay);
    out.push_back(r.az);
    out.push_back(r.ox);
    out.push_back(r.oy);
    out.push_back(r.oz);
    out.push_back(r.depth);
    out.push_back(static_cast<double>(r.side));
  }
  return out;
}

/// 16 f64/face: [idx, is_cone, semi_angle, ref_radius, ax,ay,az, apex×3, ox,oy,oz, depth, r_min, r_max]
inline rust::Vec<double> query_brep_cones_flat(rust::Str path) {
  const auto raw = cam_query_brep_cones(std::string(path));
  rust::Vec<double> out;
  out.reserve(raw.size() * 16);
  for (const CamConeFaceRaw &r : raw) {
    out.push_back(static_cast<double>(r.face_index));
    out.push_back(r.is_cone ? 1.0 : 0.0);
    out.push_back(r.semi_angle);
    out.push_back(r.ref_radius);
    out.push_back(r.ax);
    out.push_back(r.ay);
    out.push_back(r.az);
    out.push_back(r.apex_x);
    out.push_back(r.apex_y);
    out.push_back(r.apex_z);
    out.push_back(r.ox);
    out.push_back(r.oy);
    out.push_back(r.oz);
    out.push_back(r.depth);
    out.push_back(r.r_min);
    out.push_back(r.r_max);
  }
  return out;
}

/// 8 f64/face: [face_index, nx, ny, nz, area, reversed, outer_edges, inner_wires]
inline rust::Vec<double> query_brep_faces_topo_flat(rust::Str path) {
  const auto raw = cam_query_brep_faces_topo(std::string(path));
  rust::Vec<double> out;
  out.reserve(raw.size() * 8);
  for (const CamFaceTopoRaw &r : raw) {
    out.push_back(static_cast<double>(r.face_index));
    out.push_back(r.nx);
    out.push_back(r.ny);
    out.push_back(r.nz);
    out.push_back(r.area);
    out.push_back(static_cast<double>(r.reversed));
    out.push_back(static_cast<double>(r.outer_edge_count));
    out.push_back(static_cast<double>(r.inner_wire_count));
  }
  return out;
}

/// 22 f64/edge: [idx, kind, sx,sy,sz, ex,ey,ez, major_r, cx,cy,cz, ax,ay,az, mx,my,mz, minor_r, mjx,mjy,mjz]
inline rust::Vec<double> query_brep_edges_topo_flat(rust::Str path) {
  const auto raw = cam_query_brep_edges_topo(std::string(path));
  rust::Vec<double> out;
  out.reserve(raw.size() * 22);
  for (const CamEdgeTopoRaw &r : raw) {
    out.push_back(static_cast<double>(r.edge_index));
    out.push_back(static_cast<double>(r.curve_kind));
    out.push_back(r.sx);
    out.push_back(r.sy);
    out.push_back(r.sz);
    out.push_back(r.ex);
    out.push_back(r.ey);
    out.push_back(r.ez);
    out.push_back(r.radius);
    out.push_back(r.cx);
    out.push_back(r.cy);
    out.push_back(r.cz);
    out.push_back(r.ax);
    out.push_back(r.ay);
    out.push_back(r.az);
    out.push_back(r.mx);
    out.push_back(r.my);
    out.push_back(r.mz);
    out.push_back(r.minor_radius);
    out.push_back(r.mjx);
    out.push_back(r.mjy);
    out.push_back(r.mjz);
  }
  return out;
}

/// 2 f64/pair: [face_index, edge_index]
inline rust::Vec<double> query_brep_face_edges_flat(rust::Str path) {
  const auto raw = cam_query_brep_face_edges(std::string(path));
  rust::Vec<double> out;
  out.reserve(raw.size() * 2);
  for (const CamFaceEdgeRaw &r : raw) {
    out.push_back(static_cast<double>(r.face_index));
    out.push_back(static_cast<double>(r.edge_index));
  }
  return out;
}

/// Face-wire polylines: [face, kind, n, x,y,z×n] records (see occt_topo.hxx).
inline rust::Vec<double> query_brep_face_wire_points_flat(rust::Str path, double chord_tol) {
  const auto raw = cam_query_brep_face_wire_points(std::string(path), chord_tol);
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

/// M39 display edge lines: [edge, kind, nf, face×nf, n, x,y,z×n] records (see occt_edges.hxx).
inline rust::Vec<double> query_brep_edge_lines_flat(rust::Str path, double tol) {
  const auto raw = cam_query_brep_edge_lines(std::string(path), tol);
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

inline bool write_cone_solid_brep(rust::Str path, double r1, double r2, double h) {
  return cam_write_cone_solid_brep(std::string(path), r1, r2, h);
}

inline bool write_countersink_brep(rust::Str path, double r_open, double r_bore, double cone_h,
                                   double bore_h) {
  return cam_write_countersink_brep(std::string(path), r_open, r_bore, cone_h, bore_h);
}

inline bool write_ellipse_face_brep(rust::Str path, double major, double minor, double rot_deg) {
  return cam_write_ellipse_face_brep(std::string(path), major, minor, rot_deg);
}

inline bool write_ellipse_arc_brep(rust::Str path, double major, double minor, double u0,
                                   double u1) {
  return cam_write_ellipse_arc_brep(std::string(path), major, minor, u0, u1);
}

/// Flat XYZ → classification codes (0=OUT 1=IN 2=ON 3=UNKNOWN).
inline rust::Vec<std::int32_t> classify_brep_points_flat(rust::Str path,
                                                         rust::Slice<const double> xyz,
                                                         double tol) {
  std::vector<double> pts;
  pts.reserve(xyz.size());
  for (std::size_t i = 0; i < xyz.size(); ++i) {
    pts.push_back(xyz[i]);
  }
  const auto raw = cam_classify_brep_points(std::string(path), pts, tol);
  rust::Vec<std::int32_t> out;
  out.reserve(raw.size());
  for (std::int32_t v : raw) {
    out.push_back(v);
  }
  return out;
}

/// Phase 14.16 — Face→Solid map: [n_faces, n_solids, solid_of_face…]
inline rust::Vec<std::int32_t> brep_face_solid_map_flat(rust::Str path) {
  const auto raw = cam_brep_face_solid_map(std::string(path));
  rust::Vec<std::int32_t> out;
  out.reserve(raw.size());
  for (std::int32_t v : raw) {
    out.push_back(v);
  }
  return out;
}

/// Phase 14.16 — classify against one solid index.
inline rust::Vec<std::int32_t> classify_brep_points_on_solid_flat(rust::Str path,
                                                                  std::int32_t solid_idx,
                                                                  rust::Slice<const double> xyz,
                                                                  double tol) {
  std::vector<double> pts;
  pts.reserve(xyz.size());
  for (std::size_t i = 0; i < xyz.size(); ++i) {
    pts.push_back(xyz[i]);
  }
  const auto raw =
      cam_classify_brep_points_on_solid(std::string(path), solid_idx, pts, tol);
  rust::Vec<std::int32_t> out;
  out.reserve(raw.size());
  for (std::int32_t v : raw) {
    out.push_back(v);
  }
  return out;
}

/// Phase 14.16 — 1 if point is IN a foreign solid (not owning).
inline rust::Vec<std::int32_t> points_hidden_by_foreign_solid_flat(
    rust::Str path, rust::Slice<const std::int32_t> owning_solid,
    rust::Slice<const double> xyz, double tol) {
  std::vector<std::int32_t> owners;
  owners.reserve(owning_solid.size());
  for (std::size_t i = 0; i < owning_solid.size(); ++i) {
    owners.push_back(owning_solid[i]);
  }
  std::vector<double> pts;
  pts.reserve(xyz.size());
  for (std::size_t i = 0; i < xyz.size(); ++i) {
    pts.push_back(xyz[i]);
  }
  const auto raw =
      cam_points_hidden_by_foreign_solid(std::string(path), owners, pts, tol);
  rust::Vec<std::int32_t> out;
  out.reserve(raw.size());
  for (std::int32_t v : raw) {
    out.push_back(v);
  }
  return out;
}

inline rust::Vec<double> validate_brep_flat(rust::Str path) {
  const auto raw = cam_validate_brep(std::string(path));
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

inline bool write_box_solid_brep(rust::Str path, double xmin, double ymin, double zmin, double xmax,
                                 double ymax, double zmax) {
  return cam_write_box_solid_brep(std::string(path), xmin, ymin, zmin, xmax, ymax, zmax);
}

inline bool write_cylinder_solid_brep(rust::Str path, double ox, double oy, double oz, double ax,
                                      double ay, double az, double radius, double height) {
  return cam_write_cylinder_solid_brep(std::string(path), ox, oy, oz, ax, ay, az, radius, height);
}

inline bool write_transformed_brep(rust::Str path_in, rust::Str path_out,
                                   rust::Slice<const double> m) {
  if (m.size() != 12) {
    return false;
  }
  return cam_write_transformed_brep(std::string(path_in), std::string(path_out), m.data());
}

inline bool write_compound_two_brep(rust::Str path_out, rust::Str path_a, rust::Str path_b) {
  return cam_write_compound_two_brep(std::string(path_out), std::string(path_a),
                                     std::string(path_b));
}

inline rust::Vec<double> dist_brep_brep_flat(rust::Str path_a, rust::Str path_b, double defl) {
  const auto raw = cam_dist_brep_brep(std::string(path_a), std::string(path_b), defl);
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

inline rust::Vec<double> dist_cylinder_brep_flat(rust::Str obst_path, double ox, double oy, double oz,
                                                 double ax, double ay, double az, double radius,
                                                 double height, double defl) {
  const auto raw = cam_dist_cylinder_brep(std::string(obst_path), ox, oy, oz, ax, ay, az, radius,
                                          height, defl);
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

/// Phase 13.33 — optimal AABB flat result (see cam_brep_optimal_aabb).
inline rust::Vec<double> brep_optimal_aabb_flat(rust::Str path, double tip_ox, double tip_oy,
                                                double tip_oz, double use_triangulation,
                                                double use_shape_tolerance) {
  const auto raw = cam_brep_optimal_aabb(std::string(path), tip_ox, tip_oy, tip_oz,
                                         use_triangulation, use_shape_tolerance);
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

/// Phase 13.11 — BREP shape-cache control / stats.
inline void brep_cache_set_enabled(bool on) { cam_brep_cache_set_enabled(on); }
inline void brep_cache_invalidate_path(rust::Str path) {
  cam_brep_cache_invalidate_path(std::string(path));
}
inline void brep_cache_clear() { cam_brep_cache_clear(); }
inline rust::Vec<double> brep_cache_stats_flat() {
  const auto raw = cam_brep_cache_stats();
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

inline bool write_sphere_solid_brep(rust::Str path, double cx, double cy, double cz,
                                    double radius) {
  return cam_write_sphere_solid_brep(std::string(path), cx, cy, cz, radius);
}

/// Phase 14.0 — B-Rep plane section polylines.
inline rust::Vec<double> brep_plane_section_flat(rust::Str path, double ox, double oy, double oz,
                                                 double nx, double ny, double nz,
                                                 double chord_tol) {
  const auto raw =
      cam_brep_plane_section(std::string(path), ox, oy, oz, nx, ny, nz, chord_tol);
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

/// Cylinder ∩ shape polylines (see `cam_brep_cylinder_section`).
inline rust::Vec<double> brep_cylinder_section_flat(rust::Str path, double ox, double oy, double oz,
                                                    double dx, double dy, double dz, double radius,
                                                    double chord_tol) {
  const auto raw =
      cam_brep_cylinder_section(std::string(path), ox, oy, oz, dx, dy, dz, radius, chord_tol);
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

/// Phase 14.0 — UV-grid face normal samples.
inline rust::Vec<double> brep_face_normal_samples_flat(rust::Str path, double uv_frac) {
  const auto raw = cam_brep_face_normal_samples(std::string(path), uv_frac);
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

/// Phase 14.6/14.7 — trimmed Jacobian quadrature samples (adaptive partial cells).
inline rust::Vec<double> brep_face_jacobian_samples_flat(rust::Str path, double uv_frac) {
  const auto raw = cam_brep_face_jacobian_samples(std::string(path), uv_frac);
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

inline bool write_box_with_cyl_hole_brep(rust::Str path, double xmin, double ymin, double zmin,
                                         double xmax, double ymax, double zmax, double hole_r) {
  return cam_write_box_with_cyl_hole_brep(std::string(path), xmin, ymin, zmin, xmax, ymax, zmax,
                                          hole_r);
}

inline bool write_planar_bspline_face_brep(rust::Str path, double w, double h, int reparam_mode) {
  return cam_write_planar_bspline_face_brep(std::string(path), w, h, reparam_mode);
}

/// Phase 14.0 — project seed points onto B-Rep (nearest surface).
inline rust::Vec<double> brep_project_along_axis_flat(rust::Str path, rust::Slice<const double> xyz,
                                                      double ax, double ay, double az) {
  const auto raw =
      cam_brep_project_along_axis(std::string(path), xyz.data(), xyz.size() / 3, ax, ay, az);
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

/// Phase 14.14 — reverse whole shape orientation.
inline bool write_brep_shape_reversed(rust::Str path_in, rust::Str path_out) {
  return cam_write_brep_shape_reversed(std::string(path_in), std::string(path_out));
}

/// Phase 14.13 — torus solid.
inline bool write_torus_solid_brep(rust::Str path, double cx, double cy, double cz, double major_r,
                                   double minor_r) {
  return cam_write_torus_solid_brep(std::string(path), cx, cy, cz, major_r, minor_r);
}

/// Phase 14.13 — box with spherical pocket.
inline bool write_box_with_sphere_pocket_brep(rust::Str path, double xmin, double ymin, double zmin,
                                              double xmax, double ymax, double zmax,
                                              double sphere_r) {
  return cam_write_box_with_sphere_pocket_brep(std::string(path), xmin, ymin, zmin, xmax, ymax,
                                               zmax, sphere_r);
}

/// Phase 14.15 — hollow box with uniform wall.
inline bool write_hollow_box_brep(rust::Str path, double xmin, double ymin, double zmin, double xmax,
                                  double ymax, double zmax, double wall) {
  return cam_write_hollow_box_brep(std::string(path), xmin, ymin, zmin, xmax, ymax, zmax, wall);
}

/// Phase 14.15 — cylindrical BSpline face patch.
inline bool write_cyl_bspline_face_brep(rust::Str path, double radius, double height,
                                        double angle_span_rad, int reparam_mode) {
  return cam_write_cyl_bspline_face_brep(std::string(path), radius, height, angle_span_rad,
                                         reparam_mode);
}

/// Phase 14.13 — principal curvature at nearest surface hits.
inline rust::Vec<double> brep_curvature_at_points_flat(rust::Str path,
                                                      rust::Slice<const double> xyz) {
  const auto raw =
      cam_brep_curvature_at_points(std::string(path), xyz.data(), xyz.size() / 3);
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

// ---- Phase 14.35.2 — face-mapped tessellation bridge -------------------------
inline rust::Vec<double> cam_vec_to_rust(const std::vector<double> &raw) {
  rust::Vec<double> out;
  out.reserve(raw.size());
  for (double v : raw) {
    out.push_back(v);
  }
  return out;
}

inline rust::Vec<double> mesh_brep_faces_flat(rust::Str path, double linear, double angular,
                                              bool relative, bool clean_first,
                                              std::int32_t strip_face) {
  return cam_vec_to_rust(cam_mesh_brep_faces(std::string(path), linear, angular, relative,
                                             clean_first, strip_face));
}

inline rust::Vec<double> mesh_local_refine_experiment_flat(rust::Str path, double linear_base,
                                                           double angular_base,
                                                           double linear_fine,
                                                           double angular_fine,
                                                           std::int32_t face_index) {
  return cam_vec_to_rust(cam_mesh_local_refine_experiment(
      std::string(path), linear_base, angular_base, linear_fine, angular_fine, face_index));
}

inline rust::Vec<double> dist_points_to_faces_flat(rust::Str path, rust::Slice<const double> xyz,
                                                   rust::Slice<const std::int32_t> face_idx) {
  const std::size_t n = std::min(xyz.size() / 3, face_idx.size());
  std::vector<int> faces(n);
  for (std::size_t i = 0; i < n; ++i) {
    faces[i] = face_idx[i];
  }
  return cam_vec_to_rust(cam_dist_points_to_faces(std::string(path), xyz.data(), faces.data(), n));
}

inline bool write_located_box_brep(rust::Str path, double dx, double dy, double dz, double tx,
                                   double ty, double tz, double rot_deg) {
  return cam_write_located_box_brep(std::string(path), dx, dy, dz, tx, ty, tz, rot_deg);
}

} // namespace cam_occt

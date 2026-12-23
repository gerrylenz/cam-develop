#pragma once

#include "occt_cyl.hxx"
#include "occt_point_class.hxx"

#include <BRepBuilderAPI_Transform.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepTools.hxx>
#include <TopAbs.hxx>
#include <TopExp_Explorer.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <cmath>
#include <string>
#include <vector>

/// Status codes for distance / validation FFI (flat f64[0]).
/// 0=ok, 1=null/empty, 2=kernel_error, 3=no_solution
inline constexpr double CAM_DIST_OK = 0.0;
inline constexpr double CAM_DIST_NULL = 1.0;
inline constexpr double CAM_DIST_ERROR = 2.0;
inline constexpr double CAM_DIST_NOSOL = 3.0;

/// Validate BREP: returns flat [status, n_solids, n_faces]
/// status: 0=ok solid(s), 1=null, 2=error, 3=no_solid_faces_only
inline std::vector<double> cam_validate_brep(const std::string &path) {
  std::vector<double> out(3, CAM_DIST_ERROR);
  try {
    TopoDS_Shape root = cam_read_brep(path);
    if (root.IsNull()) {
      out[0] = CAM_DIST_NULL;
      return out;
    }
    int n_solids = 0;
    int n_faces = 0;
    for (TopExp_Explorer ex(root, TopAbs_SOLID); ex.More(); ex.Next()) {
      ++n_solids;
    }
    for (TopExp_Explorer ex(root, TopAbs_FACE); ex.More(); ex.Next()) {
      ++n_faces;
    }
    out[1] = static_cast<double>(n_solids);
    out[2] = static_cast<double>(n_faces);
    if (n_solids > 0) {
      out[0] = CAM_DIST_OK;
    } else if (n_faces > 0) {
      out[0] = 3.0; // incomplete for solid collision
    } else {
      out[0] = CAM_DIST_NULL;
    }
  } catch (...) {
    out[0] = CAM_DIST_ERROR;
  }
  return out;
}

inline bool cam_write_box_solid_brep(const std::string &path, double xmin, double ymin, double zmin,
                                     double xmax, double ymax, double zmax) {
  try {
    const double x0 = std::min(xmin, xmax);
    const double y0 = std::min(ymin, ymax);
    const double z0 = std::min(zmin, zmax);
    const double dx = std::fabs(xmax - xmin);
    const double dy = std::fabs(ymax - ymin);
    const double dz = std::fabs(zmax - zmin);
    if (dx < 1e-9 || dy < 1e-9 || dz < 1e-9) {
      return false;
    }
    BRepPrimAPI_MakeBox mk(gp_Pnt(x0, y0, z0), dx, dy, dz);
    const bool ok = BRepTools::Write(mk.Shape(), path.c_str());
    if (ok) {
      // Seed the cache with the in-memory solid we just built (locked).
      cam_brep_cache_seed(path, mk.Shape());
    }
    return ok;
  } catch (...) {
    return false;
  }
}

/// Compound of two existing BREP solids (Phase 13.34 adversarial Exact-Negativtest).
inline bool cam_write_compound_two_brep(const std::string &path_out, const std::string &path_a,
                                        const std::string &path_b) {
  try {
    TopoDS_Shape a = cam_read_brep(path_a);
    TopoDS_Shape b = cam_read_brep(path_b);
    if (a.IsNull() || b.IsNull()) {
      return false;
    }
    TopoDS_Compound comp;
    BRep_Builder builder;
    builder.MakeCompound(comp);
    builder.Add(comp, a);
    builder.Add(comp, b);
    cam_brep_cache_invalidate_path(path_out);
    const bool ok = BRepTools::Write(comp, path_out.c_str());
    if (ok) {
      cam_brep_cache_invalidate_path(path_out);
    }
    return ok;
  } catch (...) {
    return false;
  }
}

inline bool cam_write_cylinder_solid_brep(const std::string &path, double ox, double oy, double oz,
                                          double ax, double ay, double az, double radius,
                                          double height) {
  try {
    gp_Vec v(ax, ay, az);
    if (v.Magnitude() < 1e-12 || radius < 1e-9 || height < 1e-9) {
      return false;
    }
    gp_Dir d(v);
    gp_Ax2 axes(gp_Pnt(ox, oy, oz), d);
    BRepPrimAPI_MakeCylinder mk(axes, radius, height);
    const bool ok = BRepTools::Write(mk.Shape(), path.c_str());
    if (ok) {
      // Seed the cache with the in-memory solid we just built (locked).
      cam_brep_cache_seed(path, mk.Shape());
    }
    return ok;
  } catch (...) {
    return false;
  }
}

/// DistShapeShape between two BREP files.
/// Flat: [status, distance, p1x,p1y,p1z, p2x,p2y,p2z]
inline std::vector<double> cam_dist_brep_brep(const std::string &path_a, const std::string &path_b,
                                              double defl) {
  std::vector<double> out(8, 0.0);
  out[0] = CAM_DIST_ERROR;
  try {
    TopoDS_Shape a = cam_read_brep(path_a);
    TopoDS_Shape b = cam_read_brep(path_b);
    if (a.IsNull() || b.IsNull()) {
      out[0] = CAM_DIST_NULL;
      return out;
    }
    BRepExtrema_DistShapeShape dist(a, b);
    if (defl > 0.0) {
      dist.SetDeflection(defl);
    }
    dist.Perform();
    if (!dist.IsDone()) {
      out[0] = CAM_DIST_ERROR;
      return out;
    }
    if (dist.NbSolution() < 1) {
      out[0] = CAM_DIST_NOSOL;
      return out;
    }
    out[0] = CAM_DIST_OK;
    out[1] = dist.Value();
    const gp_Pnt p1 = dist.PointOnShape1(1);
    const gp_Pnt p2 = dist.PointOnShape2(1);
    out[2] = p1.X();
    out[3] = p1.Y();
    out[4] = p1.Z();
    out[5] = p2.X();
    out[6] = p2.Y();
    out[7] = p2.Z();
  } catch (...) {
    out[0] = CAM_DIST_ERROR;
  }
  return out;
}

/// Distance from an analytic cylinder (axis origin, dir, radius, height) to a BREP solid.
/// Flat: [status, distance, p1x,p1y,p1z, p2x,p2y,p2z]
inline std::vector<double> cam_dist_cylinder_brep(const std::string &obst_path, double ox, double oy,
                                                   double oz, double ax, double ay, double az,
                                                   double radius, double height, double defl) {
  std::vector<double> out(8, 0.0);
  out[0] = CAM_DIST_ERROR;
  try {
    TopoDS_Shape obst = cam_read_brep(obst_path);
    if (obst.IsNull()) {
      out[0] = CAM_DIST_NULL;
      return out;
    }
    gp_Vec v(ax, ay, az);
    if (v.Magnitude() < 1e-12 || radius < 1e-9 || height < 1e-9) {
      out[0] = CAM_DIST_ERROR;
      return out;
    }
    gp_Dir d(v);
    gp_Ax2 axes(gp_Pnt(ox, oy, oz), d);
    BRepPrimAPI_MakeCylinder mk(axes, radius, height);
    TopoDS_Shape cyl = mk.Shape();
    BRepExtrema_DistShapeShape dist(cyl, obst);
    if (defl > 0.0) {
      dist.SetDeflection(defl);
    }
    dist.Perform();
    if (!dist.IsDone()) {
      out[0] = CAM_DIST_ERROR;
      return out;
    }
    if (dist.NbSolution() < 1) {
      out[0] = CAM_DIST_NOSOL;
      return out;
    }
    out[0] = CAM_DIST_OK;
    out[1] = dist.Value();
    const gp_Pnt p1 = dist.PointOnShape1(1);
    const gp_Pnt p2 = dist.PointOnShape2(1);
    out[2] = p1.X();
    out[3] = p1.Y();
    out[4] = p1.Z();
    out[5] = p2.X();
    out[6] = p2.Y();
    out[7] = p2.Z();
  } catch (...) {
    out[0] = CAM_DIST_ERROR;
  }
  return out;
}

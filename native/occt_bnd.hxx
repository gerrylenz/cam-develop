#pragma once

/// Phase 13.33 — certified B-Rep AABB via BRepBndLib::AddOptimal
/// (geometry-based; triangulation disabled; shape tolerances applied).

#include "occt_cyl.hxx"
#include "occt_extrema.hxx"

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <Bnd_Box.hxx>
#include <Precision.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <cmath>
#include <string>
#include <vector>

/// Flat result:
/// [0] status: 0=ok, 1=null/empty, 2=kernel_error, 3=void/infinite box
/// [1..6] xmin,ymin,zmin,xmax,ymax,zmax  (after tip_origin translation)
/// [7] use_triangulation (0/1) as applied
/// [8] use_shape_tolerance (0/1) as applied
/// [9] gap() from Bnd_Box when finite, else 0
inline std::vector<double> cam_brep_optimal_aabb(const std::string &path, double tip_ox,
                                                 double tip_oy, double tip_oz,
                                                 double use_triangulation,
                                                 double use_shape_tolerance) {
  std::vector<double> out(10, 0.0);
  out[0] = CAM_DIST_ERROR;
  out[7] = use_triangulation >= 0.5 ? 1.0 : 0.0;
  out[8] = use_shape_tolerance >= 0.5 ? 1.0 : 0.0;
  try {
    TopoDS_Shape root = cam_read_brep(path);
    if (root.IsNull()) {
      out[0] = CAM_DIST_NULL;
      return out;
    }
    // Tip-frame: BREP local + tip_origin (translation only; 3-axis mount).
    if (std::fabs(tip_ox) > 0.0 || std::fabs(tip_oy) > 0.0 || std::fabs(tip_oz) > 0.0) {
      gp_Trsf tr;
      tr.SetTranslation(gp_Vec(tip_ox, tip_oy, tip_oz));
      BRepBuilderAPI_Transform xf(root, tr, Standard_True);
      if (!xf.IsDone()) {
        out[0] = CAM_DIST_ERROR;
        return out;
      }
      root = xf.Shape();
    }
    Bnd_Box box;
    // Certified conservative path: NO triangulation, WITH shape tolerances.
    const Standard_Boolean use_tri = use_triangulation >= 0.5 ? Standard_True : Standard_False;
    const Standard_Boolean use_tol = use_shape_tolerance >= 0.5 ? Standard_True : Standard_False;
    BRepBndLib::AddOptimal(root, box, use_tri, use_tol);
    if (box.IsVoid()) {
      out[0] = 3.0;
      return out;
    }
    if (box.IsWhole()) {
      out[0] = 3.0;
      return out;
    }
    if (box.IsOpenXmin() || box.IsOpenXmax() || box.IsOpenYmin() || box.IsOpenYmax() ||
        box.IsOpenZmin() || box.IsOpenZmax()) {
      out[0] = 3.0;
      return out;
    }
    // OCCT 7.8.1: Get() returns finite bounds **with Gap already included on both sides**.
    Standard_Real xmin, ymin, zmin, xmax, ymax, zmax;
    box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
    if (!std::isfinite(xmin) || !std::isfinite(ymin) || !std::isfinite(zmin) ||
        !std::isfinite(xmax) || !std::isfinite(ymax) || !std::isfinite(zmax)) {
      out[0] = CAM_DIST_ERROR;
      return out;
    }
    const Standard_Real gap = box.GetGap();
    // Header docs claim abs(Tol); OCCT 7.8.1 cxx assigns Tol as-is — reject <0 / non-finite.
    if (!std::isfinite(gap) || gap < 0.0) {
      out[0] = CAM_DIST_ERROR;
      return out;
    }
    out[0] = CAM_DIST_OK;
    out[1] = xmin;
    out[2] = ymin;
    out[3] = zmin;
    out[4] = xmax;
    out[5] = ymax;
    out[6] = zmax;
    out[9] = gap;
  } catch (...) {
    out[0] = CAM_DIST_ERROR;
  }
  return out;
}

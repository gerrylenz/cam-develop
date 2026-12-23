#pragma once

#include "occt_cyl.hxx"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <TopAbs.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Elips.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

/// Per-face topology / normal sample.
struct CamFaceTopoRaw {
  std::int32_t face_index;
  double nx, ny, nz;
  double area;
  std::int32_t reversed; // 1 if TopAbs_REVERSED
  std::int32_t outer_edge_count;
  std::int32_t inner_wire_count;
};

/// Per-edge curve classification.
struct CamEdgeTopoRaw {
  std::int32_t edge_index;
  /// 0=Line 1=Circle 2=Ellipse 3=Other
  std::int32_t curve_kind;
  double sx, sy, sz;
  double ex, ey, ez;
  /// Circle radius, or ellipse major radius.
  double radius;
  double cx, cy, cz;
  /// Curve plane normal / axis; zero when not circle/ellipse.
  double ax, ay, az;
  /// Mid-parameter sample on the edge (arc orientation / full-circle check).
  double mx, my, mz;
  /// Ellipse minor radius (equals radius for circles); 0 otherwise.
  double minor_radius;
  /// Ellipse major-axis direction (unit); zero when not ellipse/circle.
  double mjx, mjy, mjz;
};

/// Face→edge incidence: one record per (face, edge) pair.
struct CamFaceEdgeRaw {
  std::int32_t face_index;
  std::int32_t edge_index;
};

inline void cam_face_normal_area(const TopoDS_Face &face, double &nx, double &ny, double &nz,
                                 double &area) {
  nx = 0.0;
  ny = 0.0;
  nz = 1.0;
  area = 0.0;
  GProp_GProps props;
  BRepGProp::SurfaceProperties(face, props);
  area = props.Mass();
  const gp_Pnt com = props.CentreOfMass();
  try {
    BRepAdaptor_Surface adapt(face);
    const double u = 0.5 * (adapt.FirstUParameter() + adapt.LastUParameter());
    const double v = 0.5 * (adapt.FirstVParameter() + adapt.LastVParameter());
    BRepLProp_SLProps sl(adapt, u, v, 1, 1e-6);
    if (sl.IsNormalDefined()) {
      gp_Dir n = sl.Normal();
      if (face.Orientation() == TopAbs_REVERSED) {
        n.Reverse();
      }
      nx = n.X();
      ny = n.Y();
      nz = n.Z();
      return;
    }
  } catch (...) {
  }
  // Fallback: use COM → first vertex direction as weak normal seed.
  (void)com;
}

inline std::vector<CamFaceTopoRaw> cam_query_brep_faces_topo(const std::string &path) {
  std::vector<CamFaceTopoRaw> out;
  TopoDS_Shape root = cam_read_brep(path);
  if (root.IsNull()) {
    return out;
  }
  std::int32_t idx = 0;
  for (TopExp_Explorer ex(root, TopAbs_FACE); ex.More(); ex.Next(), ++idx) {
    const TopoDS_Face face = TopoDS::Face(ex.Current());
    CamFaceTopoRaw r{};
    r.face_index = idx;
    r.reversed = (face.Orientation() == TopAbs_REVERSED) ? 1 : 0;
    cam_face_normal_area(face, r.nx, r.ny, r.nz, r.area);
    r.outer_edge_count = 0;
    r.inner_wire_count = 0;
    const TopoDS_Wire outer = BRepTools::OuterWire(face);
    if (!outer.IsNull()) {
      for (TopExp_Explorer we(outer, TopAbs_EDGE); we.More(); we.Next()) {
        ++r.outer_edge_count;
      }
    }
    for (TopExp_Explorer wx(face, TopAbs_WIRE); wx.More(); wx.Next()) {
      const TopoDS_Wire w = TopoDS::Wire(wx.Current());
      if (outer.IsNull() || !w.IsSame(outer)) {
        ++r.inner_wire_count;
      }
    }
    // The loop above already skips the outer wire (IsSame) — no further
    // subtraction (it made a face with one hole report 0, 2026-12-04).
    out.push_back(r);
  }
  return out;
}

inline std::vector<CamEdgeTopoRaw> cam_query_brep_edges_topo(const std::string &path) {
  std::vector<CamEdgeTopoRaw> out;
  TopoDS_Shape root = cam_read_brep(path);
  if (root.IsNull()) {
    return out;
  }
  std::int32_t idx = 0;
  for (TopExp_Explorer ex(root, TopAbs_EDGE); ex.More(); ex.Next(), ++idx) {
    const TopoDS_Edge edge = TopoDS::Edge(ex.Current());
    CamEdgeTopoRaw r{};
    r.edge_index = idx;
    r.curve_kind = 3;
    r.radius = 0.0;
    r.cx = r.cy = r.cz = 0.0;
    r.ax = r.ay = r.az = 0.0;
    r.sx = r.sy = r.sz = 0.0;
    r.ex = r.ey = r.ez = 0.0;
    r.mx = r.my = r.mz = 0.0;
    r.minor_radius = 0.0;
    r.mjx = r.mjy = r.mjz = 0.0;
    try {
      BRepAdaptor_Curve adapt(edge);
      const double u0 = adapt.FirstParameter();
      const double u1 = adapt.LastParameter();
      const double um = 0.5 * (u0 + u1);
      const gp_Pnt p0 = adapt.Value(u0);
      const gp_Pnt p1 = adapt.Value(u1);
      const gp_Pnt pm = adapt.Value(um);
      r.sx = p0.X();
      r.sy = p0.Y();
      r.sz = p0.Z();
      r.ex = p1.X();
      r.ey = p1.Y();
      r.ez = p1.Z();
      r.mx = pm.X();
      r.my = pm.Y();
      r.mz = pm.Z();
      const GeomAbs_CurveType t = adapt.GetType();
      if (t == GeomAbs_Line) {
        r.curve_kind = 0;
      } else if (t == GeomAbs_Circle) {
        r.curve_kind = 1;
        const gp_Circ c = adapt.Circle();
        r.radius = c.Radius();
        r.minor_radius = c.Radius();
        const gp_Pnt loc = c.Location();
        r.cx = loc.X();
        r.cy = loc.Y();
        r.cz = loc.Z();
        const gp_Dir dir = c.Axis().Direction();
        r.ax = dir.X();
        r.ay = dir.Y();
        r.az = dir.Z();
        const gp_Dir maj = c.XAxis().Direction();
        r.mjx = maj.X();
        r.mjy = maj.Y();
        r.mjz = maj.Z();
      } else if (t == GeomAbs_Ellipse) {
        r.curve_kind = 2;
        const gp_Elips e = adapt.Ellipse();
        r.radius = e.MajorRadius();
        r.minor_radius = e.MinorRadius();
        const gp_Pnt loc = e.Location();
        r.cx = loc.X();
        r.cy = loc.Y();
        r.cz = loc.Z();
        const gp_Dir dir = e.Axis().Direction();
        r.ax = dir.X();
        r.ay = dir.Y();
        r.az = dir.Z();
        const gp_Dir maj = e.XAxis().Direction();
        r.mjx = maj.X();
        r.mjy = maj.Y();
        r.mjz = maj.Z();
      } else if (t == GeomAbs_BSplineCurve || t == GeomAbs_BezierCurve) {
        r.curve_kind = 3;
      } else {
        r.curve_kind = 3;
      }
    } catch (...) {
    }
    out.push_back(r);
  }
  return out;
}

/// Packed face-wire polylines (chordal tessellation).
/// Stream of records: [face_index, wire_kind(0=outer,1=inner), n_points, x,y,z × n]
inline std::vector<double> cam_query_brep_face_wire_points(const std::string &path,
                                                            double chord_tol) {
  std::vector<double> out;
  TopoDS_Shape root = cam_read_brep(path);
  if (root.IsNull()) {
    return out;
  }
  const double tol = std::max(chord_tol, 1e-4);
  std::int32_t fidx = 0;
  for (TopExp_Explorer fx(root, TopAbs_FACE); fx.More(); fx.Next(), ++fidx) {
    const TopoDS_Face face = TopoDS::Face(fx.Current());
    const TopoDS_Wire outer = BRepTools::OuterWire(face);
    for (TopExp_Explorer wx(face, TopAbs_WIRE); wx.More(); wx.Next()) {
      const TopoDS_Wire wire = TopoDS::Wire(wx.Current());
      const std::int32_t kind =
          (!outer.IsNull() && wire.IsSame(outer)) ? 0 : 1;
      // Sample each edge on its own. The 3D curve direction is not the wire
      // direction, and the explorer order is not always a chain, so the
      // segments are joined by matching endpoints afterwards.
      std::vector<std::vector<gp_Pnt>> segs;
      for (BRepTools_WireExplorer we(wire, face); we.More(); we.Next()) {
        const TopoDS_Edge edge = TopoDS::Edge(we.Current());
        std::vector<gp_Pnt> edge_pts;
        try {
          BRepAdaptor_Curve adapt(edge);
          const GeomAbs_CurveType ct = adapt.GetType();
          if (ct == GeomAbs_Circle || ct == GeomAbs_Ellipse) {
            double radius = 1.0;
            if (ct == GeomAbs_Circle) {
              radius = adapt.Circle().Radius();
            } else {
              const gp_Elips el = adapt.Ellipse();
              radius = std::max(el.MajorRadius(), el.MinorRadius());
            }
            const double u0 = adapt.FirstParameter();
            const double u1 = adapt.LastParameter();
            const double span = std::abs(u1 - u0);
            const double cos_half = std::max(-1.0, std::min(1.0, 1.0 - tol / std::max(radius, 1e-9)));
            const double dtheta = std::max(1e-4, 2.0 * std::acos(cos_half));
            int n = static_cast<int>(std::ceil(span / dtheta));
            if (n < 3) {
              n = 3;
            }
            if (n > 720) {
              n = 720;
            }
            for (int i = 0; i <= n; ++i) {
              const double u = u0 + (u1 - u0) * (static_cast<double>(i) / n);
              const gp_Pnt p = adapt.Value(u);
              if (edge_pts.empty() || edge_pts.back().Distance(p) > 1e-9) {
                edge_pts.push_back(p);
              }
            }
          } else {
            GCPnts_QuasiUniformDeflection approx(adapt, tol);
            if (approx.IsDone() && approx.NbPoints() >= 2) {
              for (int i = 1; i <= approx.NbPoints(); ++i) {
                const gp_Pnt p = approx.Value(i);
                if (edge_pts.empty() || edge_pts.back().Distance(p) > 1e-9) {
                  edge_pts.push_back(p);
                }
              }
            } else {
              const gp_Pnt p0 = adapt.Value(adapt.FirstParameter());
              const gp_Pnt p1 = adapt.Value(adapt.LastParameter());
              if (edge_pts.empty() || edge_pts.back().Distance(p0) > 1e-9) {
                edge_pts.push_back(p0);
              }
              if (edge_pts.back().Distance(p1) > 1e-9) {
                edge_pts.push_back(p1);
              }
            }
          }
        } catch (...) {
        }
        if (edge_pts.size() >= 2) {
          segs.push_back(std::move(edge_pts));
        }
      }
      std::vector<gp_Pnt> pts;
      if (!segs.empty()) {
        std::vector<char> used(segs.size(), 0);
        pts = segs[0];
        used[0] = 1;
        for (std::size_t joined = 1; joined < segs.size(); ++joined) {
          int best = -1;
          bool rev = false;
          double best_d = 1e100;
          const gp_Pnt tail = pts.back();
          for (std::size_t i = 0; i < segs.size(); ++i) {
            if (used[i] || segs[i].empty()) {
              continue;
            }
            const double df = tail.Distance(segs[i].front());
            const double db = tail.Distance(segs[i].back());
            if (df < best_d) {
              best_d = df;
              best = static_cast<int>(i);
              rev = false;
            }
            if (db < best_d) {
              best_d = db;
              best = static_cast<int>(i);
              rev = true;
            }
          }
          if (best < 0) {
            break;
          }
          used[static_cast<std::size_t>(best)] = 1;
          auto seg = segs[static_cast<std::size_t>(best)];
          if (rev) {
            std::reverse(seg.begin(), seg.end());
          }
          for (const gp_Pnt &p : seg) {
            if (pts.back().Distance(p) > 1e-9) {
              pts.push_back(p);
            }
          }
        }
      }
      if (pts.size() < 3) {
        continue;
      }
      if (pts.front().Distance(pts.back()) > tol * 2.0) {
        pts.push_back(pts.front());
      }
      out.push_back(static_cast<double>(fidx));
      out.push_back(static_cast<double>(kind));
      out.push_back(static_cast<double>(pts.size()));
      for (const gp_Pnt &p : pts) {
        out.push_back(p.X());
        out.push_back(p.Y());
        out.push_back(p.Z());
      }
    }
  }
  return out;
}

inline std::vector<CamFaceEdgeRaw> cam_query_brep_face_edges(const std::string &path) {
  std::vector<CamFaceEdgeRaw> out;
  TopoDS_Shape root = cam_read_brep(path);
  if (root.IsNull()) {
    return out;
  }
  TopTools_IndexedMapOfShape edge_map;
  TopExp::MapShapes(root, TopAbs_EDGE, edge_map);

  std::int32_t fidx = 0;
  for (TopExp_Explorer fx(root, TopAbs_FACE); fx.More(); fx.Next(), ++fidx) {
    const TopoDS_Face face = TopoDS::Face(fx.Current());
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge edge = TopoDS::Edge(ex.Current());
      const std::int32_t eidx = edge_map.FindIndex(edge) - 1;
      if (eidx >= 0) {
        CamFaceEdgeRaw r{};
        r.face_index = fidx;
        r.edge_index = eidx;
        out.push_back(r);
      }
    }
  }
  return out;
}

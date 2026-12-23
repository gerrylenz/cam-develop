#pragma once
// Phase 14.35.2 — Face-mapped tessellation bridge (explicit BRepMesh parameters).
//
// Additive: the legacy path (`opencascade::Mesher` via `opencascade-sys`) is untouched.
// Shapes are always read UNCACHED: BRepMesh attaches triangulations to the
// shape in place; meshing a cached shape would leak triangulations into every
// other bridge query that shares the process-local BREP cache.

#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepLib_ToolTriangulatedShape.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <IMeshTools_Parameters.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <Standard_Version.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax1.hxx>
#include <gp_Trsf.hxx>

#include <cmath>
#include <string>
#include <vector>

#include "occt_cyl.hxx"

/// Bumped whenever the encoding or meshing semantics of this bridge change.
constexpr double CAM_MESH_BRIDGE_VERSION = 1.0;

/// Header layout (all f64):
///  [0] status (0 ok, 1 read/null shape, 2 kernel exception, 3 invalid params, 4 mesher not done)
///  [1] bridge version  [2..4] OCC major/minor/maintenance
///  [5] IsDone  [6] GetStatusFlags  [7] n_faces  [8] n_faces_pre_triangulated  [9] clean_applied
///  effective IMeshTools_Parameters after initParameters():
///  [10] Deflection [11] Angle [12] Relative [13] InParallel [14] DeflectionInterior
///  [15] AngleInterior [16] MinSize [17] ControlSurfaceDeflection [18] CleanModel (as forced by Perform)
///  [19] AllowQualityDecrease [20] InternalVerticesMode [21] AdjustMinSize [22] ForceFaceDeflection
/// Per face (explorer order over TopAbs_FACE):
///  face_index, orientation (TopAbs_Orientation 0..3), has_triangulation, pre_existing,
///  location_is_identity, trsf (3x4 row-major, 12), triangulation_deflection,
///  n_nodes, n_tris, nodes (3n, location applied), normals (3n, raw: legacy convention —
///  surface normal in the un-located face frame, NOT orientation-corrected),
///  triangles (3m, raw 1-based node ids, Poly_Triangle order, NOT winding-corrected)
constexpr std::size_t CAM_MESH_HEADER = 23;

inline void cam_mesh_encode_faces(const TopoDS_Shape &shape,
                                  const std::vector<bool> &pre_existing,
                                  std::vector<double> &out) {
  Standard_Integer fi = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), ++fi) {
    const TopoDS_Face &face = TopoDS::Face(ex.Current());
    TopLoc_Location loc;
    const Handle(Poly_Triangulation) &tri = BRep_Tool::Triangulation(face, loc);
    const gp_Trsf trsf = loc.Transformation();
    out.push_back(static_cast<double>(fi));
    out.push_back(static_cast<double>(face.Orientation()));
    out.push_back(tri.IsNull() ? 0.0 : 1.0);
    out.push_back((static_cast<std::size_t>(fi) < pre_existing.size() && pre_existing[fi]) ? 1.0
                                                                                          : 0.0);
    out.push_back(loc.IsIdentity() ? 1.0 : 0.0);
    for (int r = 1; r <= 3; ++r) {
      for (int c = 1; c <= 4; ++c) {
        out.push_back(trsf.Value(r, c));
      }
    }
    if (tri.IsNull()) {
      out.push_back(-1.0);
      out.push_back(0.0);
      out.push_back(0.0);
      continue;
    }
    out.push_back(tri->Deflection());
    const Standard_Integer nn = tri->NbNodes();
    const Standard_Integer nt = tri->NbTriangles();
    out.push_back(static_cast<double>(nn));
    out.push_back(static_cast<double>(nt));
    for (Standard_Integer i = 1; i <= nn; ++i) {
      gp_Pnt p = tri->Node(i);
      p.Transform(trsf); // same operation as opencascade::Mesher
      out.push_back(p.X());
      out.push_back(p.Y());
      out.push_back(p.Z());
    }
    // Legacy convention: ComputeNormals then read Poly_Triangulation::Normal.
    BRepLib_ToolTriangulatedShape::ComputeNormals(face, tri);
    for (Standard_Integer i = 1; i <= nn; ++i) {
      if (tri->HasNormals()) {
        const gp_Dir n = tri->Normal(i);
        out.push_back(n.X());
        out.push_back(n.Y());
        out.push_back(n.Z());
      } else {
        out.push_back(0.0);
        out.push_back(0.0);
        out.push_back(0.0);
      }
    }
    for (Standard_Integer i = 1; i <= nt; ++i) {
      Standard_Integer a = 0, b = 0, c = 0;
      tri->Triangle(i).Get(a, b, c);
      out.push_back(static_cast<double>(a));
      out.push_back(static_cast<double>(b));
      out.push_back(static_cast<double>(c));
    }
  }
}

inline std::vector<bool> cam_mesh_pre_existing(const TopoDS_Shape &shape, std::size_t &count) {
  std::vector<bool> pre;
  count = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    TopLoc_Location loc;
    const bool has = !BRep_Tool::Triangulation(TopoDS::Face(ex.Current()), loc).IsNull();
    pre.push_back(has);
    if (has) {
      ++count;
    }
  }
  return pre;
}

inline void cam_mesh_push_params(const IMeshTools_Parameters &p, std::vector<double> &out) {
  out.push_back(p.Deflection);
  out.push_back(p.Angle);
  out.push_back(p.Relative ? 1.0 : 0.0);
  out.push_back(p.InParallel ? 1.0 : 0.0);
  out.push_back(p.DeflectionInterior);
  out.push_back(p.AngleInterior);
  out.push_back(p.MinSize);
  out.push_back(p.ControlSurfaceDeflection ? 1.0 : 0.0);
  out.push_back(0.0); // CleanModel: BRepMesh_IncrementalMesh::Perform forces Standard_False
  out.push_back(p.AllowQualityDecrease ? 1.0 : 0.0);
  out.push_back(p.InternalVerticesMode ? 1.0 : 0.0);
  out.push_back(p.AdjustMinSize ? 1.0 : 0.0);
  out.push_back(p.ForceFaceDeflection ? 1.0 : 0.0);
}

inline std::vector<double> cam_mesh_header(double status) {
  std::vector<double> out(CAM_MESH_HEADER, 0.0);
  out[0] = status;
  out[1] = CAM_MESH_BRIDGE_VERSION;
  out[2] = OCC_VERSION_MAJOR;
  out[3] = OCC_VERSION_MINOR;
  out[4] = OCC_VERSION_MAINTENANCE;
  return out;
}

inline bool cam_mesh_params_valid(double linear, double angular) {
  // OCCT itself only rejects Deflection < Confusion / Angle < Angular (by exception).
  return std::isfinite(linear) && std::isfinite(angular) && linear >= Precision::Confusion() &&
         angular >= Precision::Angular();
}

/// Mesh a BREP file with explicit parameters.
/// `clean_first`: BRepTools::Clean before meshing (forces fresh triangulation).
/// `strip_face`: test hook — after meshing, remove the triangulation of this face index (-1: none).
inline std::vector<double> cam_mesh_brep_faces(const std::string &path, double linear,
                                               double angular, bool relative, bool clean_first,
                                               int strip_face) {
  if (!cam_mesh_params_valid(linear, angular)) {
    return cam_mesh_header(3.0);
  }
  try {
    TopoDS_Shape shape = cam_read_brep_uncached(path);
    if (shape.IsNull()) {
      return cam_mesh_header(1.0);
    }
    if (clean_first) {
      BRepTools::Clean(shape);
    }
    std::size_t n_pre = 0;
    const std::vector<bool> pre = cam_mesh_pre_existing(shape, n_pre);
    BRepMesh_IncrementalMesh mesher(shape, linear, relative ? Standard_True : Standard_False,
                                    angular, Standard_False);
    std::vector<double> out = cam_mesh_header(mesher.IsDone() ? 0.0 : 4.0);
    out[5] = mesher.IsDone() ? 1.0 : 0.0;
    out[6] = static_cast<double>(mesher.GetStatusFlags());
    out[7] = static_cast<double>(pre.size());
    out[8] = static_cast<double>(n_pre);
    out[9] = clean_first ? 1.0 : 0.0;
    std::vector<double> params;
    cam_mesh_push_params(mesher.Parameters(), params);
    for (std::size_t i = 0; i < params.size(); ++i) {
      out[10 + i] = params[i];
    }
    if (strip_face >= 0) {
      BRep_Builder bb;
      Standard_Integer fi = 0;
      for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), ++fi) {
        if (fi == strip_face) {
          bb.UpdateFace(TopoDS::Face(ex.Current()), Handle(Poly_Triangulation)());
        }
      }
    }
    cam_mesh_encode_faces(shape, pre, out);
    return out;
  } catch (...) {
    return cam_mesh_header(2.0);
  }
}

/// Experiment (Phase 14.35.2 LOCAL_REFINEMENT_FEASIBILITY): mesh the whole shape with
/// (linear_base, angular_base), then remove the triangulation of `face_index` only and
/// re-mesh that single face with (linear_fine, angular_fine). Returns the full shape
/// encoding (same layout as cam_mesh_brep_faces; header params = base mesher).
inline std::vector<double> cam_mesh_local_refine_experiment(const std::string &path,
                                                            double linear_base,
                                                            double angular_base,
                                                            double linear_fine,
                                                            double angular_fine, int face_index) {
  if (!cam_mesh_params_valid(linear_base, angular_base) ||
      !cam_mesh_params_valid(linear_fine, angular_fine)) {
    return cam_mesh_header(3.0);
  }
  try {
    TopoDS_Shape shape = cam_read_brep_uncached(path);
    if (shape.IsNull()) {
      return cam_mesh_header(1.0);
    }
    BRepTools::Clean(shape);
    BRepMesh_IncrementalMesh base(shape, linear_base, Standard_False, angular_base,
                                  Standard_False);
    std::vector<double> out = cam_mesh_header(base.IsDone() ? 0.0 : 4.0);
    TopoDS_Face target;
    Standard_Integer fi = 0;
    std::size_t n_faces = 0;
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), ++fi) {
      ++n_faces;
      if (fi == face_index) {
        target = TopoDS::Face(ex.Current());
      }
    }
    if (target.IsNull()) {
      return cam_mesh_header(3.0);
    }
    BRep_Builder bb;
    bb.UpdateFace(target, Handle(Poly_Triangulation)());
    BRepMesh_IncrementalMesh fine(target, linear_fine, Standard_False, angular_fine,
                                  Standard_False);
    out[5] = (base.IsDone() && fine.IsDone()) ? 1.0 : 0.0;
    out[6] = static_cast<double>(base.GetStatusFlags() | fine.GetStatusFlags());
    out[7] = static_cast<double>(n_faces);
    out[8] = 0.0;
    out[9] = 1.0;
    std::vector<double> params;
    cam_mesh_push_params(base.Parameters(), params);
    for (std::size_t i = 0; i < params.size(); ++i) {
      out[10 + i] = params[i];
    }
    std::vector<bool> none;
    cam_mesh_encode_faces(shape, none, out);
    return out;
  } catch (...) {
    return cam_mesh_header(2.0);
  }
}

/// Exact distance of each point to ONE given face (by explorer index) of the BREP,
/// via BRepExtrema_DistShapeShape(vertex, face) — honours trimming (face interior,
/// edges, vertices). Output: [status, n, (ok, dist, px, py, pz)*].
inline std::vector<double> cam_dist_points_to_faces(const std::string &path, const double *xyz,
                                                    const int *face_idx, std::size_t n) {
  std::vector<double> out{2.0, 0.0};
  try {
    TopoDS_Shape root = cam_read_brep(path);
    if (root.IsNull()) {
      out[0] = 1.0;
      return out;
    }
    std::vector<TopoDS_Face> faces;
    for (TopExp_Explorer ex(root, TopAbs_FACE); ex.More(); ex.Next()) {
      faces.push_back(TopoDS::Face(ex.Current()));
    }
    out[0] = 0.0;
    out[1] = static_cast<double>(n);
    for (std::size_t i = 0; i < n; ++i) {
      const int f = face_idx[i];
      bool ok = false;
      double d = -1.0;
      gp_Pnt q(0, 0, 0);
      if (f >= 0 && static_cast<std::size_t>(f) < faces.size()) {
        try {
          const gp_Pnt p(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
          TopoDS_Vertex v = BRepBuilderAPI_MakeVertex(p);
          BRepExtrema_DistShapeShape dss(v, faces[static_cast<std::size_t>(f)]);
          if (dss.IsDone() && dss.NbSolution() > 0) {
            ok = true;
            d = dss.Value();
            q = dss.PointOnShape2(1);
          }
        } catch (...) {
          ok = false;
        }
      }
      out.push_back(ok ? 1.0 : 0.0);
      out.push_back(d);
      out.push_back(q.X());
      out.push_back(q.Y());
      out.push_back(q.Z());
    }
  } catch (...) {
    out = {2.0, 0.0};
  }
  return out;
}

/// Test fixture: axis-aligned box placed via a TopLoc_Location (rotation about Z by
/// `rot_deg` around origin, then translation), i.e. located geometry, not transformed copy.
inline bool cam_write_located_box_brep(const std::string &path, double dx, double dy, double dz,
                                       double tx, double ty, double tz, double rot_deg) {
  try {
    TopoDS_Shape box = BRepPrimAPI_MakeBox(dx, dy, dz).Shape();
    if (rot_deg == 0.0 && tx == 0.0 && ty == 0.0 && tz == 0.0) {
      // No Moved(): TopLoc_Location(identity gp_Trsf) would still create a
      // location datum (IsIdentity() == false).
      return BRepTools::Write(box, path.c_str());
    }
    gp_Trsf rot;
    rot.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), rot_deg * M_PI / 180.0);
    gp_Trsf tr;
    tr.SetTranslation(gp_Vec(tx, ty, tz));
    const gp_Trsf total = tr.Multiplied(rot);
    TopoDS_Shape moved = box.Moved(TopLoc_Location(total));
    return BRepTools::Write(moved, path.c_str());
  } catch (...) {
    return false;
  }
}

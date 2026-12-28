#pragma once
// M39 — display edge lines of a body: every B-Rep edge once, as a polyline on
// the same BRepMesh nodes the display mesh uses, classified for drawing.

#include "occt_cyl.hxx"

#include <BRepAdaptor_Curve.hxx>
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GeomAbs_Shape.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

/// Edge line kinds (record field 1).
enum CamEdgeLineKind : std::int32_t {
  CAM_EDGE_SHARP = 0,  // two faces meeting at an angle
  CAM_EDGE_SMOOTH = 1, // two faces meeting tangentially (G1 or better)
  CAM_EDGE_SEAM = 2,   // a face meeting itself (cylinder seam) — not drawn
  CAM_EDGE_FREE = 3,   // one face only (open shell boundary)
};

/// Polyline of `edge` on the triangulation of `face`, or empty.
inline std::vector<gp_Pnt> cam_edge_polygon_on_mesh(const TopoDS_Edge &edge,
                                                     const TopoDS_Face &face) {
  std::vector<gp_Pnt> pts;
  TopLoc_Location loc;
  const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
  if (tri.IsNull()) {
    return pts;
  }
  const Handle(Poly_PolygonOnTriangulation) poly =
      BRep_Tool::PolygonOnTriangulation(edge, tri, loc);
  if (poly.IsNull()) {
    return pts;
  }
  const gp_Trsf trsf = loc.Transformation();
  const TColStd_Array1OfInteger &nodes = poly->Nodes();
  for (int i = nodes.Lower(); i <= nodes.Upper(); ++i) {
    pts.push_back(tri->Node(nodes(i)).Transformed(trsf));
  }
  return pts;
}

/// Chordal sampling of the edge curve (fallback when no mesh polygon exists).
inline std::vector<gp_Pnt> cam_edge_sampled(const TopoDS_Edge &edge, double tol) {
  std::vector<gp_Pnt> pts;
  BRepAdaptor_Curve adapt(edge);
  GCPnts_QuasiUniformDeflection approx(adapt, tol);
  if (approx.IsDone() && approx.NbPoints() >= 2) {
    for (int i = 1; i <= approx.NbPoints(); ++i) {
      pts.push_back(approx.Value(i));
    }
  } else {
    pts.push_back(adapt.Value(adapt.FirstParameter()));
    pts.push_back(adapt.Value(adapt.LastParameter()));
  }
  return pts;
}

/// Records: [edge, kind, nf, face × nf, n, x,y,z × n] per edge, edges in
/// TopExp::MapShapes order (`edge` its 0-based index there), `face` the 0-based
/// TopExp::MapShapes index of each adjacent face (explorer order of the faces).
/// `tol` must be the display mesh's linear deflection (same BRepMesh call as
/// opencascade-rs `mesh_with_tolerance`, so the nodes coincide).
inline std::vector<double> cam_query_brep_edge_lines(const std::string &path, double tol,
                                                     bool parallel) {
  std::vector<double> out;
  // Uncached: meshing and regularity flags must not leak into the shared cache.
  TopoDS_Shape root = cam_read_brep_uncached(path);
  if (root.IsNull()) {
    return out;
  }
  const double defl = std::max(tol, 1e-4);
  try {
    BRepMesh_IncrementalMesh mesher(root, defl, Standard_False, 0.5, parallel);
    (void)mesher;
  } catch (...) {
  }
  try {
    // Tangency flags: 0.5° angular tolerance (STEP exports are rarely exact).
    BRepLib::EncodeRegularity(root, 0.5 * M_PI / 180.0);
  } catch (...) {
  }
  TopTools_IndexedDataMapOfShapeListOfShape edge_faces;
  TopExp::MapShapesAndUniqueAncestors(root, TopAbs_EDGE, TopAbs_FACE, edge_faces);
  TopTools_IndexedMapOfShape face_map;
  TopExp::MapShapes(root, TopAbs_FACE, face_map);
  for (int i = 1; i <= edge_faces.Extent(); ++i) {
    try {
      const TopoDS_Edge edge = TopoDS::Edge(edge_faces.FindKey(i));
      if (BRep_Tool::Degenerated(edge)) {
        continue;
      }
      const TopTools_ListOfShape &faces = edge_faces.FindFromIndex(i);
      std::int32_t kind = CAM_EDGE_FREE;
      TopoDS_Face first;
      if (!faces.IsEmpty()) {
        first = TopoDS::Face(faces.First());
      }
      if (faces.Extent() >= 2) {
        const TopoDS_Face second = TopoDS::Face(faces.Last());
        kind = BRep_Tool::Continuity(edge, first, second) >= GeomAbs_G1 ? CAM_EDGE_SMOOTH
                                                                          : CAM_EDGE_SHARP;
      } else if (faces.Extent() == 1 && BRep_Tool::IsClosed(edge, first)) {
        kind = CAM_EDGE_SEAM;
      }
      std::vector<gp_Pnt> pts;
      if (!first.IsNull()) {
        pts = cam_edge_polygon_on_mesh(edge, first);
      }
      if (pts.size() < 2) {
        pts = cam_edge_sampled(edge, defl);
      }
      if (pts.size() < 2) {
        continue;
      }
      out.push_back(static_cast<double>(i - 1));
      out.push_back(static_cast<double>(kind));
      std::vector<double> fids;
      for (TopTools_ListOfShape::Iterator it(faces); it.More(); it.Next()) {
        const int fi = face_map.FindIndex(it.Value());
        if (fi > 0) {
          fids.push_back(static_cast<double>(fi - 1));
        }
      }
      out.push_back(static_cast<double>(fids.size()));
      out.insert(out.end(), fids.begin(), fids.end());
      out.push_back(static_cast<double>(pts.size()));
      for (const gp_Pnt &p : pts) {
        out.push_back(p.X());
        out.push_back(p.Y());
        out.push_back(p.Z());
      }
    } catch (...) {
    }
  }
  return out;
}

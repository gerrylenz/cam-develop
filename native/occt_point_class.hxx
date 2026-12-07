#pragma once

#include "occt_cyl.hxx"

#include <BRepClass3d_SolidClassifier.hxx>
#include <TopAbs.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Solid.hxx>
#include <gp_Pnt.hxx>

#include <cstdint>
#include <string>
#include <vector>

/// Collect solid components; if none, fall back to the root shape.
inline std::vector<TopoDS_Shape> cam_collect_solids(const TopoDS_Shape &root) {
  std::vector<TopoDS_Shape> solids;
  if (root.IsNull()) {
    return solids;
  }
  for (TopExp_Explorer ex(root, TopAbs_SOLID); ex.More(); ex.Next()) {
    solids.push_back(ex.Current());
  }
  if (solids.empty()) {
    solids.push_back(root);
  }
  return solids;
}

/// Classify world/local XYZ triples against a BREP file using OCCT
/// `BRepClass3d_SolidClassifier`. Flat input: [x0,y0,z0, x1,y1,z1, ...].
///
/// Codes: 0=OUT 1=IN 2=ON 3=UNKNOWN.
/// Multi-solid: Inside if any solid is IN; else ON if any ON; else OUT.
///
/// Processes one solid at a time (classifier is not move-constructible).
inline std::vector<std::int32_t> cam_classify_brep_points(const std::string &path,
                                                          const std::vector<double> &xyz,
                                                          double tol) {
  std::vector<std::int32_t> out;
  const std::size_t n = xyz.size() / 3;
  out.assign(n, 3);
  if (n == 0 || xyz.size() % 3 != 0) {
    return out;
  }

  TopoDS_Shape root = cam_read_brep(path);
  if (root.IsNull()) {
    return out;
  }

  const auto solids = cam_collect_solids(root);
  if (solids.empty()) {
    return out;
  }

  const double use_tol = (tol > 0.0) ? tol : 1.0e-7;

  // Accumulators: prefer IN > ON > OUT > UNKNOWN
  std::vector<std::int32_t> best(n, 3);
  std::vector<char> has_out(n, 0);

  for (const TopoDS_Shape &solid : solids) {
    BRepClass3d_SolidClassifier clf;
    try {
      clf.Load(solid);
    } catch (...) {
      continue;
    }
    for (std::size_t i = 0; i < n; ++i) {
      if (best[i] == 1) {
        continue; // already Inside
      }
      const gp_Pnt p(xyz[i * 3 + 0], xyz[i * 3 + 1], xyz[i * 3 + 2]);
      try {
        clf.Perform(p, use_tol);
        const TopAbs_State st = clf.State();
        if (st == TopAbs_IN) {
          best[i] = 1;
        } else if (st == TopAbs_ON) {
          if (best[i] != 1) {
            best[i] = 2;
          }
        } else if (st == TopAbs_OUT) {
          has_out[i] = 1;
          if (best[i] == 3) {
            best[i] = 0;
          }
        }
      } catch (...) {
        // leave as-is
      }
    }
  }

  for (std::size_t i = 0; i < n; ++i) {
    if (best[i] == 3 && has_out[i]) {
      best[i] = 0;
    }
    out[i] = best[i];
  }
  return out;
}

/// Collect only real TopAbs_SOLID children (no shell fallback).
inline std::vector<TopoDS_Shape> cam_collect_real_solids(const TopoDS_Shape &root) {
  std::vector<TopoDS_Shape> solids;
  if (root.IsNull()) {
    return solids;
  }
  for (TopExp_Explorer ex(root, TopAbs_SOLID); ex.More(); ex.Next()) {
    solids.push_back(ex.Current());
  }
  return solids;
}

/// Face → owning solid map for the BREP at `path`.
/// Flat: [n_faces, n_solids, solid_of_face0, …]
/// Face order matches `TopExp_Explorer(root, FACE)` (same as curvature face_index).
/// solid_of_face: ≥0 owning solid index; −1 no solid; −2 multi-solid conflict.
inline std::vector<std::int32_t> cam_brep_face_solid_map(const std::string &path) {
  std::vector<std::int32_t> out;
  TopoDS_Shape root = cam_read_brep(path);
  if (root.IsNull()) {
    out.push_back(0);
    out.push_back(0);
    return out;
  }

  const auto solids = cam_collect_real_solids(root);
  const std::int32_t n_solids = static_cast<std::int32_t>(solids.size());

  // Per-solid face sets via IndexedMap for IsSame lookup.
  std::vector<TopTools_IndexedMapOfShape> solid_faces(static_cast<std::size_t>(n_solids));
  for (std::int32_t si = 0; si < n_solids; ++si) {
    TopExp::MapShapes(solids[static_cast<std::size_t>(si)], TopAbs_FACE,
                      solid_faces[static_cast<std::size_t>(si)]);
  }

  std::vector<std::int32_t> owner;
  for (TopExp_Explorer ex(root, TopAbs_FACE); ex.More(); ex.Next()) {
    const TopoDS_Shape &face = ex.Current();
    std::int32_t found = -1;
    for (std::int32_t si = 0; si < n_solids; ++si) {
      if (solid_faces[static_cast<std::size_t>(si)].Contains(face)) {
        if (found < 0) {
          found = si;
        } else if (found != si) {
          found = -2;
          break;
        }
      }
    }
    owner.push_back(found);
  }

  const std::int32_t n_faces = static_cast<std::int32_t>(owner.size());
  out.reserve(static_cast<std::size_t>(2 + n_faces));
  out.push_back(n_faces);
  out.push_back(n_solids);
  for (std::int32_t o : owner) {
    out.push_back(o);
  }
  return out;
}

/// Classify XYZ triples against a single solid index (0-based among real solids).
/// Codes: 0=OUT 1=IN 2=ON 3=UNKNOWN. Invalid solid_idx → all UNKNOWN.
inline std::vector<std::int32_t> cam_classify_brep_points_on_solid(const std::string &path,
                                                                   std::int32_t solid_idx,
                                                                   const std::vector<double> &xyz,
                                                                   double tol) {
  std::vector<std::int32_t> out;
  const std::size_t n = xyz.size() / 3;
  out.assign(n, 3);
  if (n == 0 || xyz.size() % 3 != 0 || solid_idx < 0) {
    return out;
  }

  TopoDS_Shape root = cam_read_brep(path);
  if (root.IsNull()) {
    return out;
  }
  const auto solids = cam_collect_real_solids(root);
  if (static_cast<std::size_t>(solid_idx) >= solids.size()) {
    return out;
  }

  const double use_tol = (tol > 0.0) ? tol : 1.0e-7;
  BRepClass3d_SolidClassifier clf;
  try {
    clf.Load(solids[static_cast<std::size_t>(solid_idx)]);
  } catch (...) {
    return out;
  }

  for (std::size_t i = 0; i < n; ++i) {
    const gp_Pnt p(xyz[i * 3 + 0], xyz[i * 3 + 1], xyz[i * 3 + 2]);
    try {
      clf.Perform(p, use_tol);
      const TopAbs_State st = clf.State();
      if (st == TopAbs_IN) {
        out[i] = 1;
      } else if (st == TopAbs_ON) {
        out[i] = 2;
      } else if (st == TopAbs_OUT) {
        out[i] = 0;
      } else {
        out[i] = 3;
      }
    } catch (...) {
      out[i] = 3;
    }
  }
  return out;
}

/// Per-point: 1 if any solid other than `owning_solid[i]` classifies the point as IN.
/// owning_solid length must equal n points; values <0 mean "no owner" (check all solids).
inline std::vector<std::int32_t>
cam_points_hidden_by_foreign_solid(const std::string &path,
                                   const std::vector<std::int32_t> &owning_solid,
                                   const std::vector<double> &xyz, double tol) {
  const std::size_t n = xyz.size() / 3;
  std::vector<std::int32_t> hidden(n, 0);
  if (n == 0 || xyz.size() % 3 != 0 || owning_solid.size() != n) {
    return hidden;
  }

  TopoDS_Shape root = cam_read_brep(path);
  if (root.IsNull()) {
    return hidden;
  }
  const auto solids = cam_collect_real_solids(root);
  if (solids.size() < 2) {
    return hidden; // nothing foreign
  }

  const double use_tol = (tol > 0.0) ? tol : 1.0e-7;
  for (std::size_t si = 0; si < solids.size(); ++si) {
    BRepClass3d_SolidClassifier clf;
    try {
      clf.Load(solids[si]);
    } catch (...) {
      continue;
    }
    for (std::size_t i = 0; i < n; ++i) {
      if (hidden[i]) {
        continue;
      }
      if (owning_solid[i] >= 0 && static_cast<std::size_t>(owning_solid[i]) == si) {
        continue; // own solid
      }
      const gp_Pnt p(xyz[i * 3 + 0], xyz[i * 3 + 1], xyz[i * 3 + 2]);
      try {
        clf.Perform(p, use_tol);
        if (clf.State() == TopAbs_IN) {
          hidden[i] = 1;
        }
      } catch (...) {
        // ignore
      }
    }
  }
  return hidden;
}

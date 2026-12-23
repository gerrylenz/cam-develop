#pragma once

#include "occt_cyl.hxx"

#include <BRepBndLib.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <Bnd_Box.hxx>
#include <TopAbs.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Solid.hxx>
#include <gp_Pnt.hxx>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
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

/// One solid's loaded classifier and its bounding box (void: unknown).
struct CamSolidClassifier {
  std::unique_ptr<BRepClass3d_SolidClassifier> clf;
  Bnd_Box box;
};

/// A point and the tolerance it was classified with, bit for bit.
struct CamPointKey {
  std::uint64_t x, y, z, tol;
  bool operator==(const CamPointKey &o) const {
    return x == o.x && y == o.y && z == o.z && tol == o.tol;
  }
};
struct CamPointKeyHash {
  std::size_t operator()(const CamPointKey &k) const {
    std::uint64_t h = 1469598103934665603ULL;
    for (std::uint64_t v : {k.x, k.y, k.z, k.tol}) {
      h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
    }
    return static_cast<std::size_t>(h);
  }
};

/// The loaded classifiers of one shape and the codes already found for it
/// (the planner probes the same points again for every tool and pass).
struct CamPointClassifierSet {
  TopoDS_Shape root;
  std::vector<std::unique_ptr<CamSolidClassifier>> solids;
  std::unordered_map<CamPointKey, std::int32_t, CamPointKeyHash> known;
};

/// Bound on remembered points per shape (then forgotten and begun anew).
constexpr std::size_t CAM_POINT_MEMO_MAX = 4000000;

inline std::uint64_t cam_bits(double v) {
  std::uint64_t u;
  std::memcpy(&u, &v, sizeof u);
  return u;
}

/// 64-bit FNV-1a of a file's bytes (0: unreadable).
inline std::uint64_t cam_file_hash(const std::string &path) {
  std::FILE *f = std::fopen(path.c_str(), "rb");
  if (!f) {
    return 0;
  }
  std::uint64_t h = 1469598103934665603ULL;
  unsigned char buf[65536];
  std::size_t got;
  std::uint64_t len = 0;
  while ((got = std::fread(buf, 1, sizeof buf, f)) > 0) {
    for (std::size_t i = 0; i < got; ++i) {
      h = (h ^ buf[i]) * 1099511628211ULL;
    }
    len += got;
  }
  std::fclose(f);
  return len == 0 ? 0 : (h ^ len) | 1;
}

/// Most shapes whose classifiers stay loaded, and paths remembered.
constexpr std::size_t CAM_CLASSIFIER_SETS_MAX = 8;
constexpr std::size_t CAM_CLASSIFIER_PATHS_MAX = 256;

/// Classifiers of the shape at `path`. Planning writes the same body to a
/// fresh temporary file on every run: the sets go by the file's content,
/// so its loaded classifiers and known codes carry over between runs. A
/// path whose shape changed (rewritten, shape cache cleared or disabled)
/// is hashed again. Callers hold the Rust `occt_lock`; `lock` guards the
/// returned set.
inline CamPointClassifierSet &cam_point_classifiers(const std::string &path, const TopoDS_Shape &root,
                                                    std::unique_lock<std::mutex> &lock) {
  struct PathEntry {
    TopoDS_Shape root;
    std::uint64_t hash;
  };
  static std::mutex mu;
  static std::unordered_map<std::string, PathEntry> by_path;
  static std::vector<std::pair<std::uint64_t, std::unique_ptr<CamPointClassifierSet>>> sets;
  lock = std::unique_lock<std::mutex>(mu);
  std::uint64_t hash = 0;
  auto pit = by_path.find(path);
  if (pit != by_path.end() && pit->second.root.IsEqual(root)) {
    hash = pit->second.hash;
  } else {
    hash = cam_file_hash(path);
    if (by_path.size() >= CAM_CLASSIFIER_PATHS_MAX) {
      by_path.clear();
    }
    by_path[path] = PathEntry{root, hash};
  }
  if (hash != 0) {
    for (auto &e : sets) {
      if (e.first == hash) {
        return *e.second;
      }
    }
  }
  auto set = std::make_unique<CamPointClassifierSet>();
  set->root = root;
  for (const TopoDS_Shape &solid : cam_collect_solids(root)) {
    auto e = std::make_unique<CamSolidClassifier>();
    e->clf = std::make_unique<BRepClass3d_SolidClassifier>();
    try {
      e->clf->Load(solid);
    } catch (...) {
      continue;
    }
    try {
      BRepBndLib::Add(solid, e->box, Standard_False);
    } catch (...) {
      e->box.SetVoid();
    }
    set->solids.push_back(std::move(e));
  }
  if (sets.size() >= CAM_CLASSIFIER_SETS_MAX) {
    sets.erase(sets.begin());
  }
  // Unreadable file (hash 0): a set of its own, never found again.
  sets.emplace_back(hash, std::move(set));
  return *sets.back().second;
}

/// Classify world/local XYZ triples against a BREP file using OCCT
/// `BRepClass3d_SolidClassifier`. Flat input: [x0,y0,z0, x1,y1,z1, ...].
///
/// Codes: 0=OUT 1=IN 2=ON 3=UNKNOWN.
/// Multi-solid: Inside if any solid is IN; else ON if any ON; else OUT.
///
/// The classifiers stay loaded per shape and each point's code is kept
/// (same point, same tolerance: same answer); a point beyond a solid's
/// box (grown by the tolerance) is outside it without asking OCCT.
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

  const double use_tol = (tol > 0.0) ? tol : 1.0e-7;
  std::unique_lock<std::mutex> lock;
  CamPointClassifierSet &set = cam_point_classifiers(path, root, lock);
  if (set.solids.empty()) {
    return out;
  }
  if (set.known.size() > CAM_POINT_MEMO_MAX) {
    set.known.clear();
  }

  // Points not classified before.
  std::vector<std::size_t> todo;
  std::vector<CamPointKey> keys(n);
  for (std::size_t i = 0; i < n; ++i) {
    keys[i] = CamPointKey{cam_bits(xyz[i * 3 + 0]), cam_bits(xyz[i * 3 + 1]), cam_bits(xyz[i * 3 + 2]),
                          cam_bits(use_tol)};
    auto it = set.known.find(keys[i]);
    if (it != set.known.end()) {
      out[i] = it->second;
    } else {
      todo.push_back(i);
    }
  }
  if (todo.empty()) {
    return out;
  }

  // Accumulators: prefer IN > ON > OUT > UNKNOWN
  std::vector<std::int32_t> best(n, 3);
  std::vector<char> has_out(n, 0);

  for (const auto &entry : set.solids) {
    BRepClass3d_SolidClassifier &clf = *entry->clf;
    // ON within the tolerance must still reach the classifier.
    Bnd_Box box = entry->box;
    if (!box.IsVoid()) {
      box.Enlarge(use_tol + 1.0e-3);
    }
    for (std::size_t i : todo) {
      if (best[i] == 1) {
        continue; // already Inside
      }
      const gp_Pnt p(xyz[i * 3 + 0], xyz[i * 3 + 1], xyz[i * 3 + 2]);
      // Beyond the solid's box: outside it.
      if (!box.IsVoid() && box.IsOut(p)) {
        has_out[i] = 1;
        if (best[i] == 3) {
          best[i] = 0;
        }
        continue;
      }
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

  for (std::size_t i : todo) {
    if (best[i] == 3 && has_out[i]) {
      best[i] = 0;
    }
    out[i] = best[i];
    set.known.emplace(keys[i], best[i]);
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

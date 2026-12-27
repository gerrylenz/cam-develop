#pragma once

#include <cstdint>
#include <filesystem>
#include <mutex>
#include <string>
#include <system_error>
#include <unordered_map>
#include <utility>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepTools.hxx>
#include <Bnd_Box.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Curve.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_Surface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Message_ProgressRange.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Elips.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

struct CamCylFaceRaw {
  std::int32_t face_index; // 0-based, TopExp_Explorer FACE order
  bool is_cylinder;
  double radius;
  double ax, ay, az;
  double ox, oy, oz;
  double depth;
  // +1 outward normal away from the axis (outer wall), -1 towards it (bore),
  // 0 unknown; +2 a dome: outward too, but no cylinder ([`cam_is_hollow`]),
  // radius and axis are those of its round rim.
  std::int32_t side;
};

/// Phase 13.11 — process-local BREP shape cache (path → TopoDS_Shape).
/// Callers must serialize OCCT access (Rust `occt_lock`). Cache is not
/// independently thread-safe. Invalidation: path rewrite / explicit clear.
// M81: the cache is process-global and is used from several threads
// (parallel recognition / tests) — every access holds `mu` (a concurrent
// unordered_map insert crashed with SIGSEGV in cam_read_brep).
struct CamBrepShapeCache {
  struct Entry {
    TopoDS_Shape shape;
    std::uint64_t used = 0;
  };
  std::recursive_mutex mu;
  std::unordered_map<std::string, Entry> by_path;
  /// Counts uses: the entry with the smallest `used` is the oldest.
  std::uint64_t tick = 0;
  std::uint64_t hits = 0;
  std::uint64_t misses = 0;
  std::uint64_t loads = 0;
  bool enabled = true;
};

inline CamBrepShapeCache &cam_brep_shape_cache() {
  static CamBrepShapeCache cache;
  return cache;
}

/// Entries kept in any case, and most entries whose file still exists.
constexpr std::size_t CAM_BREP_CACHE_KEEP = 16;
constexpr std::size_t CAM_BREP_CACHE_MAX = 256;

/// Put `shape` in for `path` and drop old entries. Most paths are temporary
/// files written for one query: with the file gone the entry is never asked
/// for again (until 2026-12-16 they all stayed, 440 MB for every import of an
/// engraved cylinder). Beyond CAM_BREP_CACHE_KEEP the least recently used of
/// them go; the bodies of a large assembly, whose files exist, stay up to
/// CAM_BREP_CACHE_MAX. Callers hold `mu`.
inline void cam_brep_cache_put(CamBrepShapeCache &cache, const std::string &path,
                               const TopoDS_Shape &shape) {
  cache.by_path[path] = CamBrepShapeCache::Entry{shape, ++cache.tick};
  if (cache.by_path.size() <= CAM_BREP_CACHE_KEEP) {
    return;
  }
  std::vector<std::pair<std::uint64_t, std::string>> order;
  order.reserve(cache.by_path.size());
  for (const auto &e : cache.by_path) {
    order.emplace_back(e.second.used, e.first);
  }
  std::sort(order.begin(), order.end());
  for (const auto &o : order) {
    if (cache.by_path.size() <= CAM_BREP_CACHE_KEEP) {
      break;
    }
    std::error_code ec;
    const bool exists = std::filesystem::exists(std::filesystem::u8path(o.second), ec);
    if (!exists || cache.by_path.size() > CAM_BREP_CACHE_MAX) {
      cache.by_path.erase(o.second);
    }
  }
}

inline TopoDS_Shape cam_read_brep_uncached(const std::string &path) {
  TopoDS_Shape shape;
  BRep_Builder builder;
  BRepTools::Read(shape, path.c_str(), builder, Message_ProgressRange());
  return shape;
}

/// Read `in`, apply the transform `m` (row-major 3×4: rotation·scale | translation)
/// and write the result to `out`. False on any failure (no similarity, read/write error).
inline bool cam_write_transformed_brep(const std::string &in, const std::string &out,
                                       const double *m) {
  try {
    TopoDS_Shape s = cam_read_brep_uncached(in);
    if (s.IsNull()) {
      return false;
    }
    gp_Trsf tr;
    tr.SetValues(m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11]);
    BRepBuilderAPI_Transform xf(s, tr, Standard_True);
    if (!xf.IsDone()) {
      return false;
    }
    return BRepTools::Write(xf.Shape(), out.c_str());
  } catch (...) {
    return false;
  }
}

inline TopoDS_Shape cam_read_brep(const std::string &path) {
  CamBrepShapeCache &cache = cam_brep_shape_cache();
  std::lock_guard<std::recursive_mutex> lock(cache.mu);
  if (!cache.enabled) {
    ++cache.misses;
    ++cache.loads;
    return cam_read_brep_uncached(path);
  }
  auto it = cache.by_path.find(path);
  if (it != cache.by_path.end()) {
    ++cache.hits;
    it->second.used = ++cache.tick;
    return it->second.shape;
  }
  ++cache.misses;
  ++cache.loads;
  TopoDS_Shape shape = cam_read_brep_uncached(path);
  if (!shape.IsNull()) {
    cam_brep_cache_put(cache, path, shape);
  }
  return shape;
}

inline void cam_brep_cache_set_enabled(bool on) {
  std::lock_guard<std::recursive_mutex> lock(cam_brep_shape_cache().mu);
  cam_brep_shape_cache().enabled = on;
}

inline void cam_brep_cache_invalidate_path(const std::string &path) {
  std::lock_guard<std::recursive_mutex> lock(cam_brep_shape_cache().mu);
  cam_brep_shape_cache().by_path.erase(path);
}

/// Seed the cache with an in-memory shape for `path` (after writing it).
inline void cam_brep_cache_seed(const std::string &path, const TopoDS_Shape &shape) {
  std::lock_guard<std::recursive_mutex> lock(cam_brep_shape_cache().mu);
  cam_brep_shape_cache().by_path.erase(path);
  if (cam_brep_shape_cache().enabled) {
    cam_brep_cache_put(cam_brep_shape_cache(), path, shape);
  }
}

inline void cam_brep_cache_clear() {
  CamBrepShapeCache &cache = cam_brep_shape_cache();
  std::lock_guard<std::recursive_mutex> lock(cache.mu);
  cache.by_path.clear();
  cache.hits = 0;
  cache.misses = 0;
  cache.loads = 0;
}

/// Flat: [hits, misses, loads, entries, enabled]
inline std::vector<double> cam_brep_cache_stats() {
  CamBrepShapeCache &cache = cam_brep_shape_cache();
  std::lock_guard<std::recursive_mutex> lock(cache.mu);
  return {
      static_cast<double>(cache.hits),
      static_cast<double>(cache.misses),
      static_cast<double>(cache.loads),
      static_cast<double>(cache.by_path.size()),
      cache.enabled ? 1.0 : 0.0,
  };
}

/// Axial span of the face along `dir` from `origin`; `t_start` (optional)
/// receives where it begins (the face's start on the axis is origin + dir·t_start).
inline double cam_face_depth_along_axis(const TopoDS_Face &face, const gp_Pnt &origin,
                                        const gp_Dir &dir, double *t_start = nullptr) {
  double tmin = 1e300;
  double tmax = -1e300;
  bool any = false;
  for (TopExp_Explorer ex(face, TopAbs_VERTEX); ex.More(); ex.Next()) {
    const TopoDS_Vertex v = TopoDS::Vertex(ex.Current());
    const gp_Pnt p = BRep_Tool::Pnt(v);
    const double t = (p.X() - origin.X()) * dir.X() + (p.Y() - origin.Y()) * dir.Y() +
                     (p.Z() - origin.Z()) * dir.Z();
    tmin = std::min(tmin, t);
    tmax = std::max(tmax, t);
    any = true;
  }
  if (!any) {
    Bnd_Box box;
    BRepBndLib::Add(face, box);
    if (box.IsVoid()) {
      return 0.0;
    }
    double xmin, ymin, zmin, xmax, ymax, zmax;
    box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
    const gp_Pnt corners[8] = {
        {xmin, ymin, zmin}, {xmax, ymin, zmin}, {xmin, ymax, zmin}, {xmax, ymax, zmin},
        {xmin, ymin, zmax}, {xmax, ymin, zmax}, {xmin, ymax, zmax}, {xmax, ymax, zmax},
    };
    for (const gp_Pnt &p : corners) {
      const double t = (p.X() - origin.X()) * dir.X() + (p.Y() - origin.Y()) * dir.Y() +
                       (p.Z() - origin.Z()) * dir.Z();
      tmin = std::min(tmin, t);
      tmax = std::max(tmax, t);
    }
  }
  const double depth = tmax - tmin;
  if (t_start != nullptr) {
    *t_start = depth > 0.0 ? tmin : 0.0;
  }
  return depth > 0.0 ? depth : 0.0;
}

inline bool cam_circle_from_edge(const TopoDS_Edge &edge, double &radius, gp_Ax1 &axis) {
  Standard_Real first = 0.0;
  Standard_Real last = 0.0;
  Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
  if (curve.IsNull()) {
    return false;
  }
  Handle(Geom_Circle) circ = Handle(Geom_Circle)::DownCast(curve);
  if (circ.IsNull()) {
    // Trimmed circle?
    BRepAdaptor_Curve adapt(edge);
    if (adapt.GetType() != GeomAbs_Circle) {
      return false;
    }
    const gp_Circ c = adapt.Circle();
    radius = c.Radius();
    axis = c.Axis();
    return radius > 1e-12;
  }
  radius = circ->Radius();
  axis = circ->Axis();
  return radius > 1e-12;
}

inline bool cam_radius_from_circular_edges(const TopoDS_Face &face, double &radius, gp_Ax1 &axis) {
  std::vector<double> radii;
  std::vector<gp_Ax1> axes;
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge edge = TopoDS::Edge(ex.Current());
    double r = 0.0;
    gp_Ax1 ax;
    if (!cam_circle_from_edge(edge, r, ax)) {
      continue;
    }
    radii.push_back(r);
    axes.push_back(ax);
  }
  if (radii.empty()) {
    return false;
  }
  // Median radius (counterbores may expose multiple circles on one face).
  std::vector<size_t> order(radii.size());
  for (size_t i = 0; i < order.size(); ++i) {
    order[i] = i;
  }
  std::sort(order.begin(), order.end(),
            [&](size_t a, size_t b) { return radii[a] < radii[b]; });
  const size_t mid = order[order.size() / 2];
  radius = radii[mid];
  axis = axes[mid];
  return true;
}

/// Which way the face looks at its middle: +1 its outward normal (face
/// orientation included) points away from the axis, -1 towards it, 0 unknown.
inline std::int32_t cam_cyl_face_side(const TopoDS_Face &face, const gp_Pnt &loc, const gp_Dir &dir,
                                      double min_cos = 0.5) {
  double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  BRepGProp_Face gf(face);
  gp_Pnt p;
  gp_Vec n;
  gf.Normal(0.5 * (u0 + u1), 0.5 * (v0 + v1), p, n);
  const gp_Vec d(loc, p);
  const gp_Vec a(dir);
  const gp_Vec radial = d - a * d.Dot(a);
  if (radial.Magnitude() < 1e-9 || n.Magnitude() < 1e-12) {
    return 0;
  }
  const double c = radial.Dot(n) / (radial.Magnitude() * n.Magnitude());
  return c > min_cos ? 1 : (c < -min_cos ? -1 : 0);
}

/// A hollow or a dome with a round rim (a spherical or turned dish), not the
/// wall of a bore or a pin: the face comes far in from the circle of its rim (axis `loc`/`dir`,
/// radius `r`) towards the axis. The rim is at least half a turn of circle;
/// the arcs of a rounded corner are shorter, and a sphere of the circle's own
/// radius with less than a full turn is the round end of a slot or bore.
inline bool cam_is_hollow(const TopoDS_Face &face, const Handle(Geom_Surface) &surf, double r,
                          const gp_Pnt &loc, const gp_Dir &dir) {
  // A torus keeps the circle of its rim (the caller knows it as a torus).
  if (surf.IsNull() || !Handle(Geom_ToroidalSurface)::DownCast(surf).IsNull()) {
    return false;
  }
  double turn = 0.0;
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge edge = TopoDS::Edge(ex.Current());
    double er = 0.0;
    gp_Ax1 ax;
    if (cam_circle_from_edge(edge, er, ax) && std::abs(er - r) <= 1e-3 * r) {
      Standard_Real first = 0.0, last = 0.0;
      BRep_Tool::Range(edge, first, last);
      turn += std::abs(last - first);
    }
  }
  const double pi = 3.14159265358979323846;
  Handle(Geom_SphericalSurface) sphere = Handle(Geom_SphericalSurface)::DownCast(surf);
  const bool own_radius = !sphere.IsNull() && std::abs(sphere->Radius() - r) <= 1e-3 * r;
  if (turn < (own_radius ? 1.95 : 0.95) * pi) {
    return false;
  }
  double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  const int n = 8;
  double nearest = r;
  for (int i = 0; i <= n; ++i) {
    for (int j = 0; j <= n; ++j) {
      const gp_Pnt p = surf->Value(u0 + (u1 - u0) * i / n, v0 + (v1 - v0) * j / n);
      const gp_Vec d(loc, p);
      const gp_Vec a(dir);
      nearest = std::min(nearest, (d - a * d.Dot(a)).Magnitude());
    }
  }
  return nearest < 0.6 * r;
}

inline CamCylFaceRaw cam_classify_cyl_face(const TopoDS_Face &face, std::int32_t index) {
  CamCylFaceRaw out{};
  out.face_index = index;
  out.is_cylinder = false;
  out.radius = 0.0;
  out.ax = 0.0;
  out.ay = 0.0;
  out.az = 1.0;
  out.ox = out.oy = out.oz = 0.0;
  out.depth = 0.0;
  out.side = 0;

  // 1) Exact cylindrical surface (preferred).
  Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
  if (!surf.IsNull()) {
    // Conical faces have circular edges — never mis-label them as cylinders.
    Handle(Geom_ConicalSurface) cone = Handle(Geom_ConicalSurface)::DownCast(surf);
    if (!cone.IsNull()) {
      return out;
    }
    Handle(Geom_CylindricalSurface) cyl = Handle(Geom_CylindricalSurface)::DownCast(surf);
    if (!cyl.IsNull()) {
      out.is_cylinder = true;
      out.radius = cyl->Radius();
      const gp_Ax3 pos = cyl->Position();
      const gp_Dir dir = pos.Direction();
      const gp_Pnt loc = pos.Location();
      out.ax = dir.X();
      out.ay = dir.Y();
      out.az = dir.Z();
      // Axis point at the face's start (OCCT puts the location anywhere on
      // the axis): the face centre is then origin + axis · depth/2.
      double t0 = 0.0;
      out.depth = cam_face_depth_along_axis(face, loc, dir, &t0);
      out.side = cam_cyl_face_side(face, loc, dir);
      out.ox = loc.X() + dir.X() * t0;
      out.oy = loc.Y() + dir.Y() * t0;
      out.oz = loc.Z() + dir.Z() * t0;
      return out;
    }
  }

  // 2) Adaptor (handles some wrapped / oriented cases).
  {
    BRepAdaptor_Surface adapt(face);
    if (adapt.GetType() == GeomAbs_Cone) {
      return out; // conical — not a cylinder
    }
    if (adapt.GetType() == GeomAbs_Cylinder) {
      const gp_Cylinder cyl = adapt.Cylinder();
      out.is_cylinder = true;
      out.radius = cyl.Radius();
      const gp_Ax1 ax = cyl.Axis();
      const gp_Dir dir = ax.Direction();
      const gp_Pnt loc = ax.Location();
      out.ax = dir.X();
      out.ay = dir.Y();
      out.az = dir.Z();
      // Axis point at the face's start (OCCT puts the location anywhere on
      // the axis): the face centre is then origin + axis · depth/2.
      double t0 = 0.0;
      out.depth = cam_face_depth_along_axis(face, loc, dir, &t0);
      out.side = cam_cyl_face_side(face, loc, dir);
      out.ox = loc.X() + dir.X() * t0;
      out.oy = loc.Y() + dir.Y() * t0;
      out.oz = loc.Z() + dir.Z() * t0;
      return out;
    }
  }

  // 3) Circular boundary edges (common when STEP stores BSpline walls).
  // Skip when surface type is already known non-cylinder (cone handled above).
  {
    double r = 0.0;
    gp_Ax1 ax;
    if (cam_radius_from_circular_edges(face, r, ax)) {
      // Only treat as cylinder if the face also has significant axial extent.
      const gp_Dir dir = ax.Direction();
      const gp_Pnt loc = ax.Location();
      double t0 = 0.0;
      const double depth = cam_face_depth_along_axis(face, loc, dir, &t0);
      if (depth > r * 0.05) {
        out.is_cylinder = true;
        out.radius = r;
        out.ax = dir.X();
        out.ay = dir.Y();
        out.az = dir.Z();
        out.ox = loc.X() + dir.X() * t0;
        out.oy = loc.Y() + dir.Y() * t0;
        out.oz = loc.Z() + dir.Z() * t0;
        out.depth = depth;
        // A wall of revolution (B-spline, torus …): its normal leans along
        // the axis, the side is still where it points across it.
        out.side = cam_cyl_face_side(face, loc, dir, 0.1);
        if (cam_is_hollow(face, surf, r, loc, dir)) {
          if (out.side > 0) {
            // Turned parts look for their axis and steps by these values.
            out.side = 2;
            return out;
          }
          CamCylFaceRaw none{};
          none.face_index = index;
          return none;
        }
      }
    }
  }
  return out;
}

/// Face order = TopExp_Explorer(FACE) — same as opencascade `Shape::faces()`.
inline std::vector<CamCylFaceRaw> cam_query_brep_cylinders(const std::string &path) {
  std::vector<CamCylFaceRaw> out;
  TopoDS_Shape root = cam_read_brep(path);
  if (root.IsNull()) {
    return out;
  }
  std::int32_t idx = 0;
  for (TopExp_Explorer ex(root, TopAbs_FACE); ex.More(); ex.Next(), ++idx) {
    const TopoDS_Face face = TopoDS::Face(ex.Current());
    out.push_back(cam_classify_cyl_face(face, idx));
  }
  return out;
}

/// Analytical conical surface parameters (Geom_ConicalSurface / Adaptor).
struct CamConeFaceRaw {
  std::int32_t face_index;
  bool is_cone;
  double semi_angle; // radians
  double ref_radius;
  double ax, ay, az;     // cone axis direction
  double apex_x, apex_y, apex_z;
  double ox, oy, oz;     // location / ref point on axis
  double depth;          // axial span of face vertices
  double r_min, r_max;   // radius at face extent along axis (from vertices)
};

inline CamConeFaceRaw cam_classify_cone_face(const TopoDS_Face &face, std::int32_t index) {
  CamConeFaceRaw out{};
  out.face_index = index;
  out.is_cone = false;
  out.semi_angle = 0.0;
  out.ref_radius = 0.0;
  out.ax = 0.0;
  out.ay = 0.0;
  out.az = 1.0;
  out.apex_x = out.apex_y = out.apex_z = 0.0;
  out.ox = out.oy = out.oz = 0.0;
  out.depth = 0.0;
  out.r_min = out.r_max = 0.0;

  auto fill_radii = [&](const gp_Pnt &apex, const gp_Dir &dir) {
    double tmin = 1e300;
    double tmax = -1e300;
    double rmin = 1e300;
    double rmax = 0.0;
    bool any = false;
    for (TopExp_Explorer ex(face, TopAbs_VERTEX); ex.More(); ex.Next()) {
      const TopoDS_Vertex v = TopoDS::Vertex(ex.Current());
      const gp_Pnt p = BRep_Tool::Pnt(v);
      const double t = (p.X() - apex.X()) * dir.X() + (p.Y() - apex.Y()) * dir.Y() +
                       (p.Z() - apex.Z()) * dir.Z();
      const double dx = p.X() - (apex.X() + dir.X() * t);
      const double dy = p.Y() - (apex.Y() + dir.Y() * t);
      const double dz = p.Z() - (apex.Z() + dir.Z() * t);
      const double r = std::sqrt(dx * dx + dy * dy + dz * dz);
      tmin = std::min(tmin, t);
      tmax = std::max(tmax, t);
      rmin = std::min(rmin, r);
      rmax = std::max(rmax, r);
      any = true;
    }
    if (any) {
      out.depth = std::max(0.0, tmax - tmin);
      out.r_min = rmin;
      out.r_max = rmax;
    }
  };

  Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
  if (!surf.IsNull()) {
    Handle(Geom_ConicalSurface) cone = Handle(Geom_ConicalSurface)::DownCast(surf);
    if (!cone.IsNull()) {
      out.is_cone = true;
      out.semi_angle = cone->SemiAngle();
      out.ref_radius = cone->RefRadius();
      const gp_Ax3 pos = cone->Position();
      const gp_Dir dir = pos.Direction();
      const gp_Pnt loc = pos.Location();
      const gp_Pnt apex = cone->Apex();
      out.ax = dir.X();
      out.ay = dir.Y();
      out.az = dir.Z();
      out.apex_x = apex.X();
      out.apex_y = apex.Y();
      out.apex_z = apex.Z();
      out.ox = loc.X();
      out.oy = loc.Y();
      out.oz = loc.Z();
      fill_radii(apex, dir);
      if (out.depth < 1e-12) {
        out.depth = cam_face_depth_along_axis(face, loc, dir);
      }
      return out;
    }
  }

  BRepAdaptor_Surface adapt(face);
  if (adapt.GetType() == GeomAbs_Cone) {
    const gp_Cone cone = adapt.Cone();
    out.is_cone = true;
    out.semi_angle = cone.SemiAngle();
    out.ref_radius = cone.RefRadius();
    const gp_Ax1 ax = cone.Axis();
    const gp_Dir dir = ax.Direction();
    const gp_Pnt loc = ax.Location();
    const gp_Pnt apex = cone.Apex();
    out.ax = dir.X();
    out.ay = dir.Y();
    out.az = dir.Z();
    out.apex_x = apex.X();
    out.apex_y = apex.Y();
    out.apex_z = apex.Z();
    out.ox = loc.X();
    out.oy = loc.Y();
    out.oz = loc.Z();
    fill_radii(apex, dir);
    if (out.depth < 1e-12) {
      out.depth = cam_face_depth_along_axis(face, loc, dir);
    }
  }
  return out;
}

inline std::vector<CamConeFaceRaw> cam_query_brep_cones(const std::string &path) {
  std::vector<CamConeFaceRaw> out;
  TopoDS_Shape root = cam_read_brep(path);
  if (root.IsNull()) {
    return out;
  }
  std::int32_t idx = 0;
  for (TopExp_Explorer ex(root, TopAbs_FACE); ex.More(); ex.Next(), ++idx) {
    const TopoDS_Face face = TopoDS::Face(ex.Current());
    out.push_back(cam_classify_cone_face(face, idx));
  }
  return out;
}

/// Truncated cone solid (R1 at z=0 → R2 at z=H) for analytical tests.
inline bool cam_write_cone_solid_brep(const std::string &path, double r1, double r2, double h) {
  try {
    BRepPrimAPI_MakeCone mk(std::max(r1, 1e-6), std::max(r2, 0.0), std::max(h, 1e-6));
    const TopoDS_Shape s = mk.Shape();
    return BRepTools::Write(s, path.c_str());
  } catch (...) {
    return false;
  }
}

/// Cone frustum + coaxial cylinder stump (countersink-like) for tests.
inline bool cam_write_countersink_brep(const std::string &path, double r_open, double r_bore,
                                      double cone_h, double bore_h) {
  try {
    BRepPrimAPI_MakeCone mk_cone(std::max(r_open, 1e-6), std::max(r_bore, 1e-6),
                                 std::max(cone_h, 1e-6));
    BRepPrimAPI_MakeCylinder mk_cyl(std::max(r_bore, 1e-6), std::max(bore_h, 1e-6));
    TopoDS_Shape cyl = mk_cyl.Shape();
    // Translate cylinder below cone (cone sits on XY, apex direction +Z for r1>r2).
    gp_Trsf tr;
    tr.SetTranslation(gp_Vec(0.0, 0.0, -std::max(bore_h, 1e-6)));
    BRepBuilderAPI_Transform xform(cyl, tr);
    BRep_Builder b;
    TopoDS_Compound comp;
    b.MakeCompound(comp);
    b.Add(comp, mk_cone.Shape());
    b.Add(comp, xform.Shape());
    return BRepTools::Write(comp, path.c_str());
  } catch (...) {
    return false;
  }
}

/// Planar face bounded by a full ellipse (major/minor) for edge classification tests.
inline bool cam_write_ellipse_face_brep(const std::string &path, double major, double minor,
                                       double rot_deg) {
  try {
    const double a = std::max(major, 1e-6);
    const double b = std::max(minor, 1e-6);
    gp_Ax2 ax(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
    if (std::abs(rot_deg) > 1e-9) {
      gp_Trsf rot;
      rot.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)),
                      rot_deg * std::acos(-1.0) / 180.0);
      ax.Transform(rot);
    }
    gp_Elips el(ax, a, std::min(b, a));
    BRepBuilderAPI_MakeEdge mk_e(el);
    BRepBuilderAPI_MakeWire mk_w(mk_e.Edge());
    BRepBuilderAPI_MakeFace mk_f(mk_w.Wire(), true);
    return BRepTools::Write(mk_f.Face(), path.c_str());
  } catch (...) {
    return false;
  }
}

/// Open elliptical arc (parameter span rad) as a single edge shape.
inline bool cam_write_ellipse_arc_brep(const std::string &path, double major, double minor,
                                      double u0, double u1) {
  try {
    const double a = std::max(major, 1e-6);
    const double b = std::max(minor, 1e-6);
    gp_Elips el(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), a, std::min(b, a));
    BRepBuilderAPI_MakeEdge mk_e(el, u0, u1);
    return BRepTools::Write(mk_e.Edge(), path.c_str());
  } catch (...) {
    return false;
  }
}

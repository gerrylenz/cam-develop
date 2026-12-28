#pragma once

/// Phase 14.0 — B-Rep plane sections, face normal samples, axial surface projection.

#include "occt_cyl.hxx"

#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <BRep_Tool.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepGProp.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomConvert.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_Surface.hxx>
#include <gp_Ax3.hxx>
#include <GProp_GProps.hxx>
#include <Precision.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopAbs.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

/// Solid sphere BREP (test geometry for kalotte / freiform slope).
inline bool cam_write_sphere_solid_brep(const std::string &path, double cx, double cy, double cz,
                                        double radius) {
  try {
    BRepPrimAPI_MakeSphere mk(gp_Pnt(cx, cy, cz), std::max(radius, 1e-6));
    return BRepTools::Write(mk.Shape(), path.c_str());
  } catch (...) {
    return false;
  }
}

/// Section of `root` with the face `cut` as polylines, into `out`
/// ([status, n_polylines, (n_pts, x,y,z…)*], see [`cam_brep_plane_section`]).
/// `parallel`: on several cores; the points are the same.
inline void cam_section_polylines(const TopoDS_Shape &root, const TopoDS_Face &cut, double chord_tol,
                                  bool parallel, std::vector<double> &out) {
  BRepAlgoAPI_Section sec(root, cut, Standard_False);
  sec.SetRunParallel(parallel);
  sec.ComputePCurveOn1(Standard_True);
  sec.Approximation(Standard_True);
  sec.Build();
  if (!sec.IsDone()) {
    out[0] = 2.0;
    return;
  }
  TopoDS_Shape edges = sec.Shape();
  if (edges.IsNull()) {
    out[0] = 3.0;
    return;
  }
  const double defl = std::max(chord_tol, 1e-4);
  std::vector<std::vector<double>> polys;
  for (TopExp_Explorer ex(edges, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge &e = TopoDS::Edge(ex.Current());
    if (e.IsNull()) {
      continue;
    }
    BRepAdaptor_Curve curv(e);
    GCPnts_QuasiUniformDeflection approx(curv, defl);
    if (!approx.IsDone() || approx.NbPoints() < 2) {
      continue;
    }
    std::vector<double> poly;
    poly.reserve(static_cast<size_t>(approx.NbPoints()) * 3);
    for (Standard_Integer i = 1; i <= approx.NbPoints(); ++i) {
      gp_Pnt p = approx.Value(i);
      poly.push_back(p.X());
      poly.push_back(p.Y());
      poly.push_back(p.Z());
    }
    if (poly.size() >= 6) {
      polys.push_back(std::move(poly));
    }
  }
  out[0] = polys.empty() ? 3.0 : 0.0;
  out[1] = static_cast<double>(polys.size());
  for (const auto &poly : polys) {
    out.push_back(static_cast<double>(poly.size() / 3));
    out.insert(out.end(), poly.begin(), poly.end());
  }
}

/// Plane ∩ shape polylines.
/// Flat: [status, n_polylines, (n_pts, x,y,z…)*]
/// status: 0=ok, 1=null, 2=error, 3=empty
inline std::vector<double> cam_brep_plane_section(const std::string &path, double ox, double oy,
                                                   double oz, double nx, double ny, double nz,
                                                   double chord_tol, bool parallel) {
  std::vector<double> out{2.0, 0.0};
  try {
    TopoDS_Shape root = cam_read_brep(path);
    if (root.IsNull()) {
      out[0] = 1.0;
      return out;
    }
    gp_XYZ nn(nx, ny, nz);
    if (nn.Modulus() < 1e-12) {
      out[0] = 2.0;
      return out;
    }
    gp_Dir n(nn);
    Handle(Geom_Plane) gplane = new Geom_Plane(gp_Pln(gp_Pnt(ox, oy, oz), n));
    BRepBuilderAPI_MakeFace mkf(gplane, Precision::Confusion());
    if (!mkf.IsDone()) {
      out[0] = 2.0;
      return out;
    }
    cam_section_polylines(root, mkf.Face(), chord_tol, parallel, out);
  } catch (...) {
    out = {2.0, 0.0};
  }
  return out;
}

/// Cylinder ∩ shape polylines (axis through o along d, radius r): the wall of
/// a round tube cut in its middle. Flat as [`cam_brep_plane_section`].
inline std::vector<double> cam_brep_cylinder_section(const std::string &path, double ox, double oy,
                                                      double oz, double dx, double dy, double dz,
                                                      double radius, double chord_tol,
                                                      bool parallel) {
  std::vector<double> out{2.0, 0.0};
  try {
    TopoDS_Shape root = cam_read_brep(path);
    if (root.IsNull()) {
      out[0] = 1.0;
      return out;
    }
    gp_XYZ dd(dx, dy, dz);
    if (dd.Modulus() < 1e-12 || radius < 1e-6) {
      return out;
    }
    // Long enough for the whole shape.
    Bnd_Box box;
    BRepBndLib::Add(root, box);
    if (box.IsVoid()) {
      return out;
    }
    Standard_Real x0, y0, z0, x1, y1, z1;
    box.Get(x0, y0, z0, x1, y1, z1);
    const gp_Pnt o(ox, oy, oz);
    double reach = 1.0;
    for (int i = 0; i < 8; ++i) {
      reach = std::max(reach, o.Distance(gp_Pnt(i & 1 ? x1 : x0, i & 2 ? y1 : y0, i & 4 ? z1 : z0)) + 1.0);
    }
    Handle(Geom_CylindricalSurface) surf = new Geom_CylindricalSurface(gp_Ax3(o, gp_Dir(dd)), radius);
    BRepBuilderAPI_MakeFace mkf(surf, 0.0, 2.0 * M_PI, -reach, reach, Precision::Confusion());
    if (!mkf.IsDone()) {
      return out;
    }
    cam_section_polylines(root, mkf.Face(), chord_tol, parallel, out);
  } catch (...) {
    out = {2.0, 0.0};
  }
  return out;
}

/// UV-grid face normals: [status, n, (face_idx, nx,ny,nz, px,py,pz)*]
inline std::vector<double> cam_brep_face_normal_samples(const std::string &path, double uv_frac) {
  std::vector<double> out{2.0, 0.0};
  try {
    TopoDS_Shape root = cam_read_brep(path);
    if (root.IsNull()) {
      out[0] = 1.0;
      return out;
    }
    const double frac = std::max(0.05, std::min(0.5, uv_frac));
    Standard_Integer face_i = 0;
    std::size_t n = 0;
    for (TopExp_Explorer ex(root, TopAbs_FACE); ex.More(); ex.Next(), ++face_i) {
      const TopoDS_Face &face = TopoDS::Face(ex.Current());
      BRepAdaptor_Surface surf(face, Standard_True);
      const Standard_Real u0 = surf.FirstUParameter();
      const Standard_Real u1 = surf.LastUParameter();
      const Standard_Real v0 = surf.FirstVParameter();
      const Standard_Real v1 = surf.LastVParameter();
      const Standard_Real du = (u1 - u0) * frac;
      const Standard_Real dv = (v1 - v0) * frac;
      if (!(du > 0.0) || !(dv > 0.0)) {
        continue;
      }
      const int nu = std::max(2, static_cast<int>(std::ceil(1.0 / frac)));
      const int nv = std::max(2, static_cast<int>(std::ceil(1.0 / frac)));
      const Standard_Boolean rev = face.Orientation() == TopAbs_REVERSED;
      for (int iu = 0; iu <= nu; ++iu) {
        for (int iv = 0; iv <= nv; ++iv) {
          const Standard_Real u = u0 + (u1 - u0) * (static_cast<double>(iu) / nu);
          const Standard_Real v = v0 + (v1 - v0) * (static_cast<double>(iv) / nv);
          BRepLProp_SLProps props(surf, u, v, 1, Precision::Confusion());
          if (!props.IsNormalDefined()) {
            continue;
          }
          gp_Dir gn = props.Normal();
          if (rev) {
            gn.Reverse();
          }
          gp_Pnt p = surf.Value(u, v);
          out.push_back(static_cast<double>(face_i));
          out.push_back(gn.X());
          out.push_back(gn.Y());
          out.push_back(gn.Z());
          out.push_back(p.X());
          out.push_back(p.Y());
          out.push_back(p.Z());
          ++n;
        }
      }
    }
    out[0] = n == 0 ? 3.0 : 0.0;
    out[1] = static_cast<double>(n);
  } catch (...) {
    out = {2.0, 0.0};
  }
  return out;
}

/// Project seed points onto the shape along ±axis (nearest surface hit along the line).
/// Input xyz flat triples. Output: [status, n, (ok, x,y,z, nx,ny,nz)*] per input point.
inline std::vector<double> cam_brep_project_along_axis(const std::string &path, const double *xyz,
                                                       std::size_t n_pts, double ax, double ay,
                                                       double az) {
  std::vector<double> out{2.0, 0.0};
  try {
    TopoDS_Shape root = cam_read_brep(path);
    if (root.IsNull()) {
      out[0] = 1.0;
      return out;
    }
    gp_XYZ aa(ax, ay, az);
    if (aa.Modulus() < 1e-12) {
      out[0] = 2.0;
      return out;
    }
    gp_Dir axis(aa);
    out[0] = 0.0;
    out[1] = static_cast<double>(n_pts);
    for (std::size_t i = 0; i < n_pts; ++i) {
      const double sx = xyz[i * 3 + 0];
      const double sy = xyz[i * 3 + 1];
      const double sz = xyz[i * 3 + 2];
      gp_Pnt seed(sx, sy, sz);
      double best_d = 1e300;
      gp_Pnt best_p = seed;
      gp_Dir best_n(0, 0, 1);
      bool hit = false;
      for (TopExp_Explorer ex(root, TopAbs_FACE); ex.More(); ex.Next()) {
        const TopoDS_Face &face = TopoDS::Face(ex.Current());
        Handle(Geom_Surface) gs = BRep_Tool::Surface(face);
        if (gs.IsNull()) {
          continue;
        }
        // Project seed onto surface; prefer points whose displacement aligns with axis.
        GeomAPI_ProjectPointOnSurf proj(seed, gs);
        if (!proj.IsDone() || proj.NbPoints() < 1) {
          continue;
        }
        for (Standard_Integer k = 1; k <= proj.NbPoints(); ++k) {
          gp_Pnt p = proj.Point(k);
          gp_Vec d(seed, p);
          const double along = d.Dot(gp_Vec(axis));
          const double lat2 = d.SquareMagnitude() - along * along;
          const double score = std::abs(along) + 10.0 * std::sqrt(std::max(0.0, lat2));
          if (score < best_d) {
            Standard_Real u = 0.0, v = 0.0;
            proj.Parameters(k, u, v);
            BRepAdaptor_Surface surf(face, Standard_True);
            BRepLProp_SLProps props(surf, u, v, 1, Precision::Confusion());
            if (!props.IsNormalDefined()) {
              continue;
            }
            gp_Dir gn = props.Normal();
            if (face.Orientation() == TopAbs_REVERSED) {
              gn.Reverse();
            }
            best_d = score;
            best_p = p;
            best_n = gn;
            hit = true;
          }
        }
      }
      out.push_back(hit ? 1.0 : 0.0);
      out.push_back(best_p.X());
      out.push_back(best_p.Y());
      out.push_back(best_p.Z());
      out.push_back(best_n.X());
      out.push_back(best_n.Y());
      out.push_back(best_n.Z());
    }
  } catch (...) {
    out = {2.0, 0.0};
  }
  return out;
}

/// Phase 14.6/14.7 — trimmed UV cells with surface Jacobian + adaptive partial cells.
/// Flat layout:
///   [status, n_samples, n_faces,
///    // face block (10 doubles each):
///    face_idx, occt_area, sum_dA, n_in, n_out, n_singular, u_periodic, v_periodic,
///    n_partial, uncertain_dA,
///    // sample block (10 doubles each):
///    face_idx, nx,ny,nz, px,py,pz, jacobian, dA, flags ]
/// flags: bit0=ok_in(1), bit1=singular/uncertain(2), bit2=on_boundary(+4), bit3=partial(+8)
/// status: 0=ok, 1=null, 2=error, 3=empty
inline void cam_jac_emit_sample(std::vector<double> &samples, std::size_t &n_samp, int face_i,
                                const gp_Dir &gn, const gp_Pnt &p, double jac, double dA,
                                double flags) {
  samples.push_back(static_cast<double>(face_i));
  samples.push_back(gn.X());
  samples.push_back(gn.Y());
  samples.push_back(gn.Z());
  samples.push_back(p.X());
  samples.push_back(p.Y());
  samples.push_back(p.Z());
  samples.push_back(jac);
  samples.push_back(dA);
  samples.push_back(flags);
  ++n_samp;
}

inline double cam_jac_at(BRepAdaptor_Surface &surf, Standard_Real u, Standard_Real v) {
  gp_Pnt p;
  gp_Vec du_v, dv_v;
  surf.D1(u, v, p, du_v, dv_v);
  return du_v.Crossed(dv_v).Magnitude();
}

inline void cam_jac_integrate_cell(BRepAdaptor_Surface &surf, BRepTopAdaptor_FClass2d &classifier,
                                   Standard_Boolean rev, int face_i, Standard_Real u0c,
                                   Standard_Real v0c, Standard_Real du, Standard_Real dv, int depth,
                                   int max_depth, std::size_t max_samples, std::size_t &n_samp,
                                   std::vector<double> &samples, double &sum_dA, double &n_in,
                                   double &n_out, double &n_singular, double &n_partial,
                                   double &uncertain_dA, bool &hit_limit) {
  if (hit_limit || n_samp >= max_samples) {
    hit_limit = true;
    return;
  }
  const Standard_Real u1c = u0c + du;
  const Standard_Real v1c = v0c + dv;
  const Standard_Real uc = u0c + 0.5 * du;
  const Standard_Real vc = v0c + 0.5 * dv;
  const gp_Pnt2d corners[5] = {
      gp_Pnt2d(u0c, v0c), gp_Pnt2d(u1c, v0c), gp_Pnt2d(u1c, v1c), gp_Pnt2d(u0c, v1c),
      gp_Pnt2d(uc, vc),
  };
  int n_in_pts = 0;
  int n_out_pts = 0;
  int n_on_pts = 0;
  for (int k = 0; k < 5; ++k) {
    const TopAbs_State st = classifier.Perform(corners[k]);
    if (st == TopAbs_OUT) {
      ++n_out_pts;
    } else if (st == TopAbs_ON) {
      ++n_on_pts;
      ++n_in_pts; // ON counts toward domain for fraction
    } else {
      ++n_in_pts;
    }
  }
  if (n_out_pts == 5) {
    n_out += 1.0;
    return;
  }
  const bool mixed = (n_out_pts > 0) && (n_in_pts > 0);
  const bool boundary = n_on_pts > 0 || mixed;

  // Phase 14.7 — also refine when |J| varies strongly inside an IN cell (skewed NURBS param).
  bool jac_skew = false;
  if (!mixed && depth < max_depth) {
    const double j00 = cam_jac_at(surf, u0c, v0c);
    const double j10 = cam_jac_at(surf, u1c, v0c);
    const double j11 = cam_jac_at(surf, u1c, v1c);
    const double j01 = cam_jac_at(surf, u0c, v1c);
    const double jc = cam_jac_at(surf, uc, vc);
    const double jmin = std::min({j00, j10, j11, j01, jc});
    const double jmax = std::max({j00, j10, j11, j01, jc});
    if (jmax > 1e-14 && (jmax - jmin) > 0.35 * jmax) {
      jac_skew = true;
    }
  }

  if ((mixed || jac_skew) && depth < max_depth) {
    const Standard_Real hu = 0.5 * du;
    const Standard_Real hv = 0.5 * dv;
    cam_jac_integrate_cell(surf, classifier, rev, face_i, u0c, v0c, hu, hv, depth + 1, max_depth,
                           max_samples, n_samp, samples, sum_dA, n_in, n_out, n_singular, n_partial,
                           uncertain_dA, hit_limit);
    cam_jac_integrate_cell(surf, classifier, rev, face_i, u0c + hu, v0c, hu, hv, depth + 1,
                           max_depth, max_samples, n_samp, samples, sum_dA, n_in, n_out, n_singular,
                           n_partial, uncertain_dA, hit_limit);
    cam_jac_integrate_cell(surf, classifier, rev, face_i, u0c, v0c + hv, hu, hv, depth + 1,
                           max_depth, max_samples, n_samp, samples, sum_dA, n_in, n_out, n_singular,
                           n_partial, uncertain_dA, hit_limit);
    cam_jac_integrate_cell(surf, classifier, rev, face_i, u0c + hu, v0c + hv, hu, hv, depth + 1,
                           max_depth, max_samples, n_samp, samples, sum_dA, n_in, n_out, n_singular,
                           n_partial, uncertain_dA, hit_limit);
    return;
  }

  gp_Pnt p;
  gp_Vec du_v, dv_v;
  surf.D1(uc, vc, p, du_v, dv_v);
  const double jac = du_v.Crossed(dv_v).Magnitude();
  const double cell_area = jac * std::abs(du) * std::abs(dv);
  BRepLProp_SLProps props(surf, uc, vc, 1, Precision::Confusion());
  gp_Dir gn(0, 0, 1);
  bool normal_ok = props.IsNormalDefined();
  if (normal_ok) {
    gn = props.Normal();
    if (rev) {
      gn.Reverse();
    }
  }

  if (!(jac > 1e-14) || !(cell_area > 0.0) || !std::isfinite(jac) || !std::isfinite(cell_area) ||
      !normal_ok) {
    n_singular += 1.0;
    const double unc = std::max(0.0, cell_area);
    uncertain_dA += unc;
    cam_jac_emit_sample(samples, n_samp, face_i, gn, p, 0.0, 0.0, 2.0);
    return;
  }

  if (mixed) {
    // Max depth with unresolved trim cut — partial weight, flagged uncertain.
    const double frac_in = static_cast<double>(n_in_pts) / 5.0;
    const double dA = cell_area * frac_in;
    n_partial += 1.0;
    uncertain_dA += cell_area * (1.0 - frac_in);
    n_in += 1.0;
    sum_dA += dA;
    double flags = 1.0 + 2.0 + 8.0; // in + uncertain + partial
    if (boundary) {
      flags += 4.0;
    }
    cam_jac_emit_sample(samples, n_samp, face_i, gn, p, jac, dA, flags);
    return;
  }

  n_in += 1.0;
  sum_dA += cell_area;
  double flags = 1.0;
  if (boundary) {
    flags += 4.0;
  }
  cam_jac_emit_sample(samples, n_samp, face_i, gn, p, jac, cell_area, flags);
}

inline std::vector<double> cam_brep_face_jacobian_samples(const std::string &path, double uv_frac) {
  std::vector<double> out{2.0, 0.0, 0.0};
  try {
    TopoDS_Shape root = cam_read_brep(path);
    if (root.IsNull()) {
      out[0] = 1.0;
      return out;
    }
    const double frac = std::max(0.03, std::min(0.5, uv_frac));
    const int max_depth = 4; // Phase 14.7 — trim + Jacobian-skew refinement
    const std::size_t max_samples = 250000;
    struct FaceRec {
      double face_idx;
      double occt_area;
      double sum_dA;
      double n_in;
      double n_out;
      double n_singular;
      double u_per;
      double v_per;
      double n_partial;
      double uncertain_dA;
    };
    std::vector<FaceRec> faces;
    std::vector<double> samples;
    Standard_Integer face_i = 0;
    std::size_t n_samp = 0;
    bool hit_limit = false;
    for (TopExp_Explorer ex(root, TopAbs_FACE); ex.More(); ex.Next(), ++face_i) {
      const TopoDS_Face &face = TopoDS::Face(ex.Current());
      GProp_GProps gprops;
      BRepGProp::SurfaceProperties(face, gprops);
      const double occt_area = std::max(0.0, gprops.Mass());
      BRepAdaptor_Surface surf(face, Standard_True);
      const Standard_Real u0 = surf.FirstUParameter();
      const Standard_Real u1 = surf.LastUParameter();
      const Standard_Real v0 = surf.FirstVParameter();
      const Standard_Real v1 = surf.LastVParameter();
      const Standard_Real span_u = u1 - u0;
      const Standard_Real span_v = v1 - v0;
      if (!(span_u > Precision::PConfusion()) || !(span_v > Precision::PConfusion())) {
        faces.push_back(
            FaceRec{static_cast<double>(face_i), occt_area, 0, 0, 0, 1, 0, 0, 0, occt_area});
        continue;
      }
      const bool u_per = surf.IsUPeriodic();
      const bool v_per = surf.IsVPeriodic();
      const int nu_cells = std::max(2, static_cast<int>(std::ceil(1.0 / frac)));
      const int nv_cells = std::max(2, static_cast<int>(std::ceil(1.0 / frac)));
      const Standard_Real du = span_u / static_cast<double>(nu_cells);
      const Standard_Real dv = span_v / static_cast<double>(nv_cells);
      BRepTopAdaptor_FClass2d classifier(face, Precision::Confusion());
      const Standard_Boolean rev = face.Orientation() == TopAbs_REVERSED;
      FaceRec frec{static_cast<double>(face_i),
                   occt_area,
                   0.0,
                   0.0,
                   0.0,
                   0.0,
                   u_per ? 1.0 : 0.0,
                   v_per ? 1.0 : 0.0,
                   0.0,
                   0.0};
      for (int iu = 0; iu < nu_cells; ++iu) {
        for (int iv = 0; iv < nv_cells; ++iv) {
          const Standard_Real u0c = u0 + static_cast<double>(iu) * du;
          const Standard_Real v0c = v0 + static_cast<double>(iv) * dv;
          cam_jac_integrate_cell(surf, classifier, rev, face_i, u0c, v0c, du, dv, 0, max_depth,
                                 max_samples, n_samp, samples, frec.sum_dA, frec.n_in, frec.n_out,
                                 frec.n_singular, frec.n_partial, frec.uncertain_dA, hit_limit);
          if (hit_limit) {
            break;
          }
        }
        if (hit_limit) {
          break;
        }
      }
      faces.push_back(frec);
    }
    // status: 0=ok, 1=null, 2=error, 3=empty, 4=resource limit (samples may be partial — fail-closed)
    out[0] = n_samp == 0 ? (hit_limit ? 4.0 : 3.0) : (hit_limit ? 4.0 : 0.0);
    out[1] = static_cast<double>(n_samp);
    out[2] = static_cast<double>(faces.size());
    if (hit_limit && !faces.empty()) {
      faces.back().uncertain_dA += std::max(1.0, faces.back().occt_area);
      faces.back().n_singular += 1.0;
    }
    for (const auto &f : faces) {
      out.push_back(f.face_idx);
      out.push_back(f.occt_area);
      out.push_back(f.sum_dA);
      out.push_back(f.n_in);
      out.push_back(f.n_out);
      out.push_back(f.n_singular);
      out.push_back(f.u_per);
      out.push_back(f.v_per);
      out.push_back(f.n_partial);
      out.push_back(f.uncertain_dA);
    }
    out.insert(out.end(), samples.begin(), samples.end());
  } catch (...) {
    out = {2.0, 0.0, 0.0};
  }
  return out;
}

/// Phase 14.7 — box solid with cylindrical through-hole (true trimmed top/bottom faces).
inline bool cam_write_box_with_cyl_hole_brep(const std::string &path, double xmin, double ymin,
                                             double zmin, double xmax, double ymax, double zmax,
                                             double hole_r) {
  try {
    const double x0 = std::min(xmin, xmax);
    const double y0 = std::min(ymin, ymax);
    const double z0 = std::min(zmin, zmax);
    const double dx = std::abs(xmax - xmin);
    const double dy = std::abs(ymax - ymin);
    const double dz = std::abs(zmax - zmin);
    BRepPrimAPI_MakeBox mk_box(gp_Pnt(x0, y0, z0), dx, dy, dz);
    const double cx = 0.5 * (xmin + xmax);
    const double cy = 0.5 * (ymin + ymax);
    gp_Ax2 ax(gp_Pnt(cx, cy, z0 - 0.1 * dz), gp_Dir(0, 0, 1));
    BRepPrimAPI_MakeCylinder mk_cyl(ax, std::max(hole_r, 1e-3), dz * 1.2);
    BRepAlgoAPI_Cut cut(mk_box.Shape(), mk_cyl.Shape());
    if (!cut.IsDone()) {
      return false;
    }
    return BRepTools::Write(cut.Shape(), path.c_str());
  } catch (...) {
    return false;
  }
}

/// Phase 14.7 — planar BSpline face; reparam_mode:
///   0 = GeomConvert plane (near-uniform)
///   1 = strong nonlinear U (cubic Bézier poles clustered; image still [0,W]×[0,H])
///   2 = strong nonlinear V
///   3 = anisotropic U+V nonlinear
///   4 = convert + knot insertion (geometry+map preserved; control)
/// Geometry is always the rectangle [0,w]×[0,h] at z=0.
inline bool cam_write_planar_bspline_face_brep(const std::string &path, double w, double h,
                                               int reparam_mode) {
  try {
    const double W = std::max(w, 1e-3);
    const double H = std::max(h, 1e-3);

    auto write_bs = [&](const Handle(Geom_BSplineSurface) &s) -> bool {
      if (s.IsNull()) {
        return false;
      }
      BRepBuilderAPI_MakeFace mk(s, Precision::Confusion());
      if (!mk.IsDone()) {
        return false;
      }
      return BRepTools::Write(mk.Face(), path.c_str());
    };

    if (reparam_mode == 0 || reparam_mode == 4) {
      Handle(Geom_Plane) pln = new Geom_Plane(gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)));
      Handle(Geom_RectangularTrimmedSurface) trimmed =
          new Geom_RectangularTrimmedSurface(pln, 0.0, W, 0.0, H);
      Handle(Geom_BSplineSurface) bs = GeomConvert::SurfaceToBSplineSurface(trimmed);
      if (bs.IsNull()) {
        return false;
      }
      if (reparam_mode == 4) {
        Standard_Real u0 = 0.0, u1 = 1.0, v0 = 0.0, v1 = 1.0;
        bs->Bounds(u0, u1, v0, v1);
        TColStd_Array1OfReal uk(1, 8);
        TColStd_Array1OfInteger um(1, 8);
        for (int i = 1; i <= 8; ++i) {
          const double t = static_cast<double>(i) / 9.0;
          uk.SetValue(i, u0 + t * t * (u1 - u0));
          um.SetValue(i, 1);
        }
        bs->InsertUKnots(uk, um, Precision::PConfusion(), Standard_False);
        TColStd_Array1OfReal vk(1, 4);
        TColStd_Array1OfInteger vm(1, 4);
        for (int i = 1; i <= 4; ++i) {
          const double t = static_cast<double>(i) / 5.0;
          vk.SetValue(i, v0 + t * (v1 - v0));
          vm.SetValue(i, 1);
        }
        bs->InsertVKnots(vk, vm, Precision::PConfusion(), Standard_False);
      }
      return write_bs(bs);
    }

    // Modes 1–3: tensor-product plane with nonlinear 1D pole spacing (monotone → same rectangle).
    auto clustered = [](double t) -> double {
      // Strongly front-loaded in [0,1], still strictly increasing.
      return t * t * t;
    };
    const int nu = (reparam_mode == 2) ? 2 : 4;
    const int nv = (reparam_mode == 1) ? 2 : 4;
    const int du = nu - 1;
    const int dv = nv - 1;
    TColgp_Array2OfPnt poles(1, nu, 1, nv);
    for (int i = 1; i <= nu; ++i) {
      const double su = static_cast<double>(i - 1) / static_cast<double>(du);
      const double xu =
          (reparam_mode == 1 || reparam_mode == 3) ? W * clustered(su) : W * su;
      for (int j = 1; j <= nv; ++j) {
        const double sv = static_cast<double>(j - 1) / static_cast<double>(dv);
        const double yv =
            (reparam_mode == 2 || reparam_mode == 3) ? H * clustered(sv) : H * sv;
        poles.SetValue(i, j, gp_Pnt(xu, yv, 0.0));
      }
    }
    TColStd_Array1OfReal uknots(1, 2);
    TColStd_Array1OfReal vknots(1, 2);
    TColStd_Array1OfInteger umult(1, 2);
    TColStd_Array1OfInteger vmult(1, 2);
    uknots.SetValue(1, 0.0);
    uknots.SetValue(2, 1.0);
    vknots.SetValue(1, 0.0);
    vknots.SetValue(2, 1.0);
    umult.SetValue(1, du + 1);
    umult.SetValue(2, du + 1);
    vmult.SetValue(1, dv + 1);
    vmult.SetValue(2, dv + 1);
    Handle(Geom_BSplineSurface) s =
        new Geom_BSplineSurface(poles, uknots, vknots, umult, vmult, du, dv, Standard_False,
                                Standard_False);
    return write_bs(s);
  } catch (...) {
    return false;
  }
}

/// Phase 14.14 — write shape with TopoDS orientation reversed (adversarial solid flip).
inline bool cam_write_brep_shape_reversed(const std::string &path_in, const std::string &path_out) {
  try {
    TopoDS_Shape root = cam_read_brep(path_in);
    if (root.IsNull()) {
      return false;
    }
    return BRepTools::Write(root.Reversed(), path_out.c_str());
  } catch (...) {
    return false;
  }
}

/// Phase 14.13 — solid torus BREP (major R, minor r).
inline bool cam_write_torus_solid_brep(const std::string &path, double cx, double cy, double cz,
                                       double major_r, double minor_r) {
  try {
    gp_Ax2 ax(gp_Pnt(cx, cy, cz), gp_Dir(0, 0, 1));
    BRepPrimAPI_MakeTorus mk(ax, std::max(major_r, 1e-3), std::max(minor_r, 1e-3));
    return BRepTools::Write(mk.Shape(), path.c_str());
  } catch (...) {
    return false;
  }
}

/// Phase 14.15 — hollow box (outer − inner), uniform wall thickness on all sides.
/// Inner is shrunk by `wall` from each face; requires wall > 0 and outer spans > 2·wall.
inline bool cam_write_hollow_box_brep(const std::string &path, double xmin, double ymin, double zmin,
                                      double xmax, double ymax, double zmax, double wall) {
  try {
    const double x0 = std::min(xmin, xmax);
    const double y0 = std::min(ymin, ymax);
    const double z0 = std::min(zmin, zmax);
    const double x1 = std::max(xmin, xmax);
    const double y1 = std::max(ymin, ymax);
    const double z1 = std::max(zmin, zmax);
    const double w = std::max(wall, 1e-4);
    if ((x1 - x0) <= 2.0 * w + 1e-6 || (y1 - y0) <= 2.0 * w + 1e-6 ||
        (z1 - z0) <= 2.0 * w + 1e-6) {
      return false;
    }
    BRepPrimAPI_MakeBox mk_out(gp_Pnt(x0, y0, z0), x1 - x0, y1 - y0, z1 - z0);
    BRepPrimAPI_MakeBox mk_in(gp_Pnt(x0 + w, y0 + w, z0 + w), (x1 - x0) - 2.0 * w,
                              (y1 - y0) - 2.0 * w, (z1 - z0) - 2.0 * w);
    BRepAlgoAPI_Cut cut(mk_out.Shape(), mk_in.Shape());
    if (!cut.IsDone()) {
      return false;
    }
    return BRepTools::Write(cut.Shape(), path.c_str());
  } catch (...) {
    return false;
  }
}

/// Phase 14.15 — cylindrical BSpline face patch (geometry ≈ cylinder R×H, θ∈[0,span]).
/// reparam_mode: 0 = convert only; 1 = U knot insert; 2 = V knot insert; 3 = both.
inline bool cam_write_cyl_bspline_face_brep(const std::string &path, double radius, double height,
                                            double angle_span_rad, int reparam_mode) {
  try {
    const double R = std::max(radius, 1e-3);
    const double H = std::max(height, 1e-3);
    const double span = std::max(1e-3, std::min(angle_span_rad, 2.0 * M_PI - 1e-3));
    gp_Ax3 ax(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
    Handle(Geom_CylindricalSurface) cyl = new Geom_CylindricalSurface(ax, R);
    Handle(Geom_RectangularTrimmedSurface) trimmed =
        new Geom_RectangularTrimmedSurface(cyl, 0.0, span, 0.0, H);
    Handle(Geom_BSplineSurface) bs = GeomConvert::SurfaceToBSplineSurface(trimmed);
    if (bs.IsNull()) {
      return false;
    }
    if (reparam_mode >= 1) {
      Standard_Real u0 = 0, u1 = 1, v0 = 0, v1 = 1;
      bs->Bounds(u0, u1, v0, v1);
      if (reparam_mode == 1 || reparam_mode == 3) {
        TColStd_Array1OfReal uk(1, 6);
        TColStd_Array1OfInteger um(1, 6);
        for (int i = 1; i <= 6; ++i) {
          const double t = static_cast<double>(i) / 7.0;
          uk.SetValue(i, u0 + t * t * (u1 - u0));
          um.SetValue(i, 1);
        }
        bs->InsertUKnots(uk, um, Precision::PConfusion(), Standard_False);
      }
      if (reparam_mode == 2 || reparam_mode == 3) {
        TColStd_Array1OfReal vk(1, 4);
        TColStd_Array1OfInteger vm(1, 4);
        for (int i = 1; i <= 4; ++i) {
          const double t = static_cast<double>(i) / 5.0;
          vk.SetValue(i, v0 + t * (v1 - v0));
          vm.SetValue(i, 1);
        }
        bs->InsertVKnots(vk, vm, Precision::PConfusion(), Standard_False);
      }
    }
    BRepBuilderAPI_MakeFace mk(bs, Precision::Confusion());
    if (!mk.IsDone()) {
      return false;
    }
    return BRepTools::Write(mk.Face(), path.c_str());
  } catch (...) {
    return false;
  }
}

/// Phase 14.13 — box with spherical pocket (concave spherical face).
inline bool cam_write_box_with_sphere_pocket_brep(const std::string &path, double xmin, double ymin,
                                                  double zmin, double xmax, double ymax,
                                                  double zmax, double sphere_r) {
  try {
    const double x0 = std::min(xmin, xmax);
    const double y0 = std::min(ymin, ymax);
    const double z0 = std::min(zmin, zmax);
    const double dx = std::abs(xmax - xmin);
    const double dy = std::abs(ymax - ymin);
    const double dz = std::abs(zmax - zmin);
    BRepPrimAPI_MakeBox mk_box(gp_Pnt(x0, y0, z0), dx, dy, dz);
    const double cx = 0.5 * (xmin + xmax);
    const double cy = 0.5 * (ymin + ymax);
    const double cz = zmax; // pocket from top face downward
    BRepPrimAPI_MakeSphere mk_sph(gp_Pnt(cx, cy, cz), std::max(sphere_r, 1e-3));
    BRepAlgoAPI_Cut cut(mk_box.Shape(), mk_sph.Shape());
    if (!cut.IsDone()) {
      return false;
    }
    return BRepTools::Write(cut.Shape(), path.c_str());
  } catch (...) {
    return false;
  }
}

/// Phase 14.13 — principal curvature at nearest surface projections of seed points.
/// Input: flat XYZ triples.
/// Output: [status, n,
///   (ok, face_idx, px,py,pz, nx,ny,nz, k_max, k_min, mean, gauss, flags)* ]
/// flags: bit0=curvature_defined, bit1=uncertain (singular/near-pole/unstable),
///        bit2=near_uv_boundary, bit3=projection_weak
/// OCCT sign: with outward face normal, convex exterior → κ < 0; concave pocket → κ > 0.
inline std::vector<double> cam_brep_curvature_at_points(const std::string &path, const double *xyz,
                                                        std::size_t n_pts) {
  std::vector<double> out{2.0, 0.0};
  try {
    TopoDS_Shape root = cam_read_brep(path);
    if (root.IsNull()) {
      out[0] = 1.0;
      return out;
    }
    out[0] = 0.0;
    out[1] = static_cast<double>(n_pts);
    for (std::size_t i = 0; i < n_pts; ++i) {
      const gp_Pnt seed(xyz[i * 3 + 0], xyz[i * 3 + 1], xyz[i * 3 + 2]);
      double best_d = 1e300;
      gp_Pnt best_p = seed;
      gp_Dir best_n(0, 0, 1);
      double k_max = 0.0, k_min = 0.0, mean = 0.0, gauss = 0.0;
      int face_idx = -1;
      int flags = 0;
      bool hit = false;
      Standard_Integer fi = 0;
      for (TopExp_Explorer ex(root, TopAbs_FACE); ex.More(); ex.Next(), ++fi) {
        const TopoDS_Face &face = TopoDS::Face(ex.Current());
        Handle(Geom_Surface) gs = BRep_Tool::Surface(face);
        if (gs.IsNull()) {
          continue;
        }
        GeomAPI_ProjectPointOnSurf proj(seed, gs);
        if (!proj.IsDone() || proj.NbPoints() < 1) {
          continue;
        }
        for (Standard_Integer k = 1; k <= proj.NbPoints(); ++k) {
          gp_Pnt p = proj.Point(k);
          const double d = seed.Distance(p);
          if (d >= best_d) {
            continue;
          }
          Standard_Real u = 0.0, v = 0.0;
          proj.Parameters(k, u, v);
          BRepAdaptor_Surface surf(face, Standard_True);
          // Order 2 required for principal curvatures.
          BRepLProp_SLProps props(surf, u, v, 2, Precision::Confusion());
          if (!props.IsNormalDefined()) {
            continue;
          }
          gp_Dir gn = props.Normal();
          int loc_flags = 0;
          double loc_kmax = 0.0, loc_kmin = 0.0, loc_mean = 0.0, loc_gauss = 0.0;
          const bool face_rev = face.Orientation() == TopAbs_REVERSED;
          if (face_rev) {
            gn.Reverse();
          }
          if (props.IsCurvatureDefined()) {
            loc_flags |= 1;
            loc_kmax = props.MaxCurvature();
            loc_kmin = props.MinCurvature();
            loc_mean = props.MeanCurvature();
            loc_gauss = props.GaussianCurvature();
            // Phase 14.14 — κ signs must match the reported normal.
            if (face_rev) {
              loc_kmax = -loc_kmax;
              loc_kmin = -loc_kmin;
              if (loc_kmax < loc_kmin) {
                const double tmp = loc_kmax;
                loc_kmax = loc_kmin;
                loc_kmin = tmp;
              }
              loc_mean = -loc_mean;
            }
            // Singular / near-pole: huge |κ| or non-finite.
            if (!std::isfinite(loc_kmax) || !std::isfinite(loc_kmin) ||
                std::abs(loc_kmax) > 1e3 || std::abs(loc_kmin) > 1e3) {
              loc_flags |= 2; // uncertain
              loc_kmax = 0.0;
              loc_kmin = 0.0;
              loc_mean = 0.0;
              loc_gauss = 0.0;
            }
            // Near non-periodic UV domain boundary → conservative bit.
            // Periodic seams (cylinder/sphere U) must NOT be treated as uncertain.
            const Standard_Real u0 = surf.FirstUParameter();
            const Standard_Real u1 = surf.LastUParameter();
            const Standard_Real v0 = surf.FirstVParameter();
            const Standard_Real v1 = surf.LastVParameter();
            const Standard_Real su = u1 - u0;
            const Standard_Real sv = v1 - v0;
            const double margin_u = 0.02 * std::abs(su);
            const double margin_v = 0.02 * std::abs(sv);
            const bool u_per = surf.IsUPeriodic();
            const bool v_per = surf.IsVPeriodic();
            if (su > Precision::PConfusion() && sv > Precision::PConfusion()) {
              const bool near_u =
                  !u_per && (u < u0 + margin_u || u > u1 - margin_u);
              const bool near_v =
                  !v_per && (v < v0 + margin_v || v > v1 - margin_v);
              if (near_u || near_v) {
                loc_flags |= 4; // near boundary
              }
            } else {
              loc_flags |= 2;
            }
            // Trim classifier: OUT/ON → uncertain for stepover expansion.
            try {
              BRepTopAdaptor_FClass2d classifier(face, Precision::Confusion());
              const TopAbs_State st = classifier.Perform(gp_Pnt2d(u, v));
              if (st == TopAbs_OUT) {
                continue; // not on trimmed face
              }
              if (st == TopAbs_ON) {
                loc_flags |= 4;
                loc_flags |= 2;
              }
            } catch (...) {
              loc_flags |= 2;
            }
          } else {
            loc_flags |= 2; // curvature not defined → uncertain
          }
          if (d > 5.0) {
            loc_flags |= 8; // weak projection
          }
          best_d = d;
          best_p = p;
          best_n = gn;
          k_max = loc_kmax;
          k_min = loc_kmin;
          mean = loc_mean;
          gauss = loc_gauss;
          face_idx = fi;
          flags = loc_flags;
          hit = true;
        }
      }
      out.push_back(hit ? 1.0 : 0.0);
      out.push_back(static_cast<double>(face_idx));
      out.push_back(best_p.X());
      out.push_back(best_p.Y());
      out.push_back(best_p.Z());
      out.push_back(best_n.X());
      out.push_back(best_n.Y());
      out.push_back(best_n.Z());
      out.push_back(k_max);
      out.push_back(k_min);
      out.push_back(mean);
      out.push_back(gauss);
      out.push_back(static_cast<double>(flags));
    }
  } catch (...) {
    out = {2.0, 0.0};
  }
  return out;
}

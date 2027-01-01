//! Shaded tool mesh for display: the cutter's body of revolution (Phase 12).
//!
//! Local frame: tip at origin, flute extends along +Z. Scene transform
//! places the tip on the toolpath and aligns +Z with the tool axis.

use crate::cad::geometry::RenderMeshData;
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::scene::object_id::{BodyId, MeshId};
use crate::scene::transform::Transform3;
use glam::{DQuat, DVec3, dvec3};

/// Flute radius / length matching the shaded mesh (tip at z=0).
pub fn flute_dims(tool: &CuttingToolSpec) -> (f64, f64) {
    let r = (tool.diameter * 0.5).max(0.05);
    let h = tool.flute_length.max(tool.diameter).max(0.1);
    (r, h)
}

/// Cutter radius / reach below the holder for the tip scan, which puts the
/// holder directly above this length.
pub fn scan_dims(tool: &CuttingToolSpec) -> (f64, f64) {
    let (r, h) = flute_dims(tool);
    if let Some(m) = &tool.mount {
        return (r, m.holder_z0());
    }
    // A CAD holder is a holder given; else the shank above the flutes
    // follows as a non-cutting body (see `holder_dims`).
    (r, cad_holder(tool).map_or(h, |c| c.2))
}

/// Without a holder the shank (cutter Ø, up to the overall length) is the
/// non-cutting body above the flutes, this much thinner than the cutter: lying
/// against the finished wall is no collision.
pub const SHANK_CLEARANCE_MM: f64 = 0.1;

/// Holder of an exact tool assembly CAD: (radius, length, z0 from the tip).
fn cad_holder(tool: &CuttingToolSpec) -> Option<(f64, f64, f64)> {
    use crate::cam::tool_assembly_cad::ToolAssemblyCadKind as K;
    let asm = tool.assembly_cad.as_ref()?;
    let h = asm.component(K::Holder).or_else(|| asm.component(K::ToolHolder))?;
    let (mut r, z0, mut z1) = (h.enclosing_radius_mm, h.enclosing_z0_mm, h.enclosing_z1_mm);
    if let Some(a) = asm.component(K::ToolHolder) {
        r = r.max(a.enclosing_radius_mm);
        z1 = z1.max(a.enclosing_z1_mm);
    }
    Some((r, (z1 - z0).max(0.0), z0))
}

/// Slice height of a tapered holder step for collision checks [mm].
const TAPER_SLICE_MM: f64 = 1.0;

/// The holder for collision checks, step by step from the tip: a mounted
/// tool's holder steps (each its widest diameter plus allowance, the first
/// from the stickout less its allowance; a tapered step — a cone, as the
/// plasma torch's nozzle — in slices of [`TAPER_SLICE_MM`], each as wide as
/// its upper end), else the one enclosing cylinder of [`holder_dims`].
pub fn holder_steps(tool: &CuttingToolSpec) -> Vec<crate::cam::collision::HolderStep> {
    use crate::cam::collision::HolderStep;
    use crate::cam::tool::ToolMount;
    if let Some(m) = tool.mount.as_ref().filter(|m| !m.segments.is_empty()) {
        let mut z = m.holder_z0();
        let mut out = Vec::new();
        let r_of = |d: f64| d * 0.5 + ToolMount::RADIAL_ALLOWANCE_MM;
        for (i, s) in m.segments.iter().enumerate() {
            if i == 0 {
                // The allowance below the first step: as wide as its lower end.
                let a = ToolMount::STICKOUT_ALLOWANCE_MM;
                let d = if (s.lower_diameter - s.upper_diameter).abs() < 1e-9 { s.lower_diameter.max(s.upper_diameter) } else { s.lower_diameter };
                out.extend(HolderStep::single(z, a, r_of(d)));
                z += a;
            }
            let n = if (s.lower_diameter - s.upper_diameter).abs() < 1e-9 || s.height <= 0.0 {
                1
            } else {
                (s.height / TAPER_SLICE_MM).ceil().max(1.0) as usize
            };
            let h = s.height / n as f64;
            let at = |t: f64| s.lower_diameter + (s.upper_diameter - s.lower_diameter) * t;
            if n == 1 {
                out.extend(HolderStep::single(z, s.height, r_of(s.lower_diameter.max(s.upper_diameter))));
            } else if s.upper_diameter > s.lower_diameter {
                // Widening upwards: nested cylinders from the step's foot up
                // to each slice's top, as wide as there (long enough for the
                // coarse checks that sample the material on a grid).
                for k in 1..=n {
                    out.extend(HolderStep::single(z, h * k as f64, r_of(at(k as f64 / n as f64))));
                }
            } else {
                for k in 0..n {
                    out.extend(HolderStep::single(z + h * k as f64, h * (n - k) as f64, r_of(at(k as f64 / n as f64))));
                }
            }
            z += s.height;
        }
        // Equal neighbours one on the other as one cylinder.
        let mut merged: Vec<HolderStep> = Vec::new();
        for st in out {
            match merged.last_mut() {
                Some(l) if (l.radius - st.radius).abs() < 1e-9 && (l.z0 + l.length - st.z0).abs() < 1e-9 => l.length += st.length,
                _ => merged.push(st),
            }
        }
        return merged;
    }
    let (r, h, z0) = holder_dims(tool);
    HolderStep::single(z0, h, r)
}

/// Holder radius / length and flute height (holder from z=`flute_h` to `flute_h+holder_h`).
pub fn holder_dims(tool: &CuttingToolSpec) -> (f64, f64, f64) {
    // M45: a measured relieved neck (thinner than Ø) reaches to l3 — the
    // holder / shank starts there, not right above the flutes.
    if let Some(m) = &tool.mount {
        return (m.holder_radius(), m.holder_length(), m.holder_z0());
    }
    if let Some(c) = cad_holder(tool) {
        return c;
    }
    // No holder given: none is assumed; the shank above the flutes (or the
    // measured neck) up to the overall length is the non-cutting body.
    let z0 = tool.usable_depth().max(flute_dims(tool).1);
    let r = (tool.diameter * 0.5 - SHANK_CLEARANCE_MM).max(0.05);
    (r, (tool.overall_length - z0).max(0.0), z0)
}

/// Mesh of a body of revolution about local Z from its half profile
/// `(radius, z)` (z never decreasing). Profile corners sharper than 30° get
/// split normals; ends with radius > 0 are closed by flat discs.
pub fn revolve_mesh(mesh_id: MeshId, profile: &[(f64, f64)], segments: usize) -> RenderMeshData {
    let n = segments.clamp(16, 96);
    let mut vertices = Vec::new();
    let mut normals = Vec::new();
    let mut indices = Vec::new();
    let pts: Vec<(f64, f64)> = profile.iter().map(|&(r, z)| (r.max(0.0), z)).collect();
    // Outward normal (nr, nz) of each profile segment.
    let seg_n: Vec<Option<(f64, f64)>> = pts
        .windows(2)
        .map(|w| {
            let (dr, dz) = (w[1].0 - w[0].0, w[1].1 - w[0].1);
            let l = (dr * dr + dz * dz).sqrt();
            (l > 1e-9).then(|| (dz / l, -dr / l))
        })
        .collect();
    let smooth = |a: (f64, f64), b: (f64, f64)| a.0 * b.0 + a.1 * b.1 > 30f64.to_radians().cos();
    let ring = |verts: &mut Vec<DVec3>, norms: &mut Vec<DVec3>, r: f64, z: f64, nr: f64, nz: f64| {
        let base = verts.len() as u32;
        for i in 0..n {
            let a = (i as f64) * std::f64::consts::TAU / n as f64;
            let (c, s) = (a.cos(), a.sin());
            verts.push(dvec3(c * r, s * r, z));
            norms.push(dvec3(c * nr, s * nr, nz).try_normalize().unwrap_or(DVec3::Z));
        }
        base
    };
    for (k, sn) in seg_n.iter().enumerate() {
        let Some(sn) = *sn else { continue };
        let end_n = |other: Option<(f64, f64)>| match other {
            Some(o) if smooth(sn, o) => {
                let (x, y) = (sn.0 + o.0, sn.1 + o.1);
                let l = (x * x + y * y).sqrt().max(1e-12);
                (x / l, y / l)
            }
            _ => sn,
        };
        let n0 = end_n(if k > 0 { seg_n[k - 1] } else { None });
        let n1 = end_n(seg_n.get(k + 1).copied().flatten());
        let (a, b) = (pts[k], pts[k + 1]);
        let i0 = ring(&mut vertices, &mut normals, a.0, a.1, n0.0, n0.1);
        let i1 = ring(&mut vertices, &mut normals, b.0, b.1, n1.0, n1.1);
        for i in 0..n as u32 {
            let j = (i + 1) % n as u32;
            indices.extend_from_slice(&[i0 + i, i0 + j, i1 + j, i0 + i, i1 + j, i1 + i]);
        }
    }
    // End discs.
    for (&(r, z), down) in [(pts.first(), true), (pts.last(), false)]
        .into_iter()
        .filter_map(|(p, d)| p.map(|p| (p, d)))
    {
        if r < 1e-9 {
            continue;
        }
        let nz = if down { -1.0 } else { 1.0 };
        let c = vertices.len() as u32;
        vertices.push(dvec3(0.0, 0.0, z));
        normals.push(dvec3(0.0, 0.0, nz));
        let rim = ring(&mut vertices, &mut normals, r, z, 0.0, nz);
        for i in 0..n as u32 {
            let j = (i + 1) % n as u32;
            if down {
                indices.extend_from_slice(&[c, rim + j, rim + i]);
            } else {
                indices.extend_from_slice(&[c, rim + i, rim + j]);
            }
        }
    }
    RenderMeshData {
        id: mesh_id,
        cad_body_id: BodyId(0),
        cad_face_id: None,
        vertices,
        normals,
        indices,
    }
}

/// Half profile `(radius, z)` of the cutting part from the tip centre up to
/// the end of the flutes, then the relieved neck if there is one: ball /
/// corner radius, chamfer cone with its flat tip, drill point.
pub fn cutter_profile(tool: &CuttingToolSpec) -> Vec<(f64, f64)> {
    let (r, h) = flute_dims(tool);
    let mut p = vec![(0.0, 0.0)];
    let cone = |p: &mut Vec<(f64, f64)>, angle: f64, tip_r: f64| {
        let tip_r = tip_r.clamp(0.0, r);
        let half = (angle * 0.5).to_radians();
        // Its angle counts, also where the flutes are given a little shorter.
        let ch = ((r - tip_r) / half.tan()).min(h.max(tool.overall_length));
        if tip_r > 1e-9 {
            p.push((tip_r, 0.0));
        }
        p.push((r, ch));
    };
    let angle = tool.tip_angle_deg.filter(|a| *a > 1.0 && *a < 179.0);
    match tool.kind.normalize(tool.corner_radius) {
        k @ (ToolKind::BallMill | ToolKind::BullNose) => {
            let cr = if k == ToolKind::BallMill { r } else { tool.corner_radius.clamp(0.0, r) }.min(h);
            let c = r - cr;
            if c > 1e-9 {
                p.push((c, 0.0));
            }
            for i in 1..=12 {
                let a = std::f64::consts::FRAC_PI_2 * i as f64 / 12.0;
                p.push((c + cr * a.sin(), cr - cr * a.cos()));
            }
        }
        ToolKind::Drill => cone(&mut p, angle.unwrap_or(118.0), 0.0),
        ToolKind::CenterDrill if tool.centre.is_some() => {
            let c = tool.centre.unwrap_or(crate::cam::tool::CentreForm { diameter: tool.diameter, length: h });
            p.extend([(0.5 * c.diameter, c.point_height()), (0.5 * c.diameter, c.length), (r, c.height_at(tool.diameter))]);
        }
        ToolKind::CenterDrill => cone(&mut p, angle.unwrap_or(90.0), 0.0),
        ToolKind::ChamferMill => cone(&mut p, angle.unwrap_or(90.0), tool.tip_diameter * 0.5),
        // Taper mill: its angle is per side; tip = tip Ø / 2 or the corner.
        ToolKind::TaperMill => cone(
            &mut p,
            angle.map_or(90.0, |a| 2.0 * a),
            (tool.tip_diameter * 0.5).max(tool.corner_radius),
        ),
        _ => p.push((r, 0.0)),
    }
    let h = h.max(p.last().map_or(0.0, |q| q.1));
    p.push((r, h));
    let neck = tool.usable_depth();
    if neck > h + 1e-6 {
        let rn = tool.neck_diameter.map_or(r, |d| (d * 0.5).clamp(0.05, r));
        p.push((rn, h));
        p.push((rn, neck));
    }
    p
}

/// Cutting part (and neck): tip at z=0, extends along +Z.
pub fn end_mill_mesh(mesh_id: MeshId, tool: &CuttingToolSpec, segments: usize) -> RenderMeshData {
    revolve_mesh(mesh_id, &cutter_profile(tool), segments)
}

/// Shank and holder above the cutting part (same local frame as the end
/// mill): holder steps as drawn cones of their lower / upper diameter.
pub fn holder_mesh(mesh_id: MeshId, tool: &CuttingToolSpec, segments: usize) -> RenderMeshData {
    let z0 = cutter_profile(tool).last().map_or(0.0, |p| p.1);
    let mut p = Vec::new();
    if let Some(m) = &tool.mount {
        let rs = (m.shank_diameter * 0.5).max(0.05);
        p.push((rs, z0));
        p.push((rs, m.stickout.max(z0)));
        let mut z = m.stickout.max(z0);
        for s in &m.segments {
            p.push((s.lower_diameter * 0.5, z));
            z += s.height.max(0.0);
            p.push((s.upper_diameter * 0.5, z));
        }
    } else {
        // No holder given: only the shank (cutter Ø) up to the overall length.
        let rs = (tool.diameter * 0.5).max(0.05);
        p.push((rs, z0));
        p.push((rs, tool.overall_length.max(z0)));
    }
    revolve_mesh(mesh_id, &p, segments)
}

/// Transform placing tip at `position` with local +Z along `axis`.
pub fn pose_transform(position: DVec3, axis: DVec3) -> Transform3 {
    let axis = axis.try_normalize().unwrap_or(DVec3::Z);
    let rotation = DQuat::from_rotation_arc(DVec3::Z, axis);
    Transform3::from_trs(position, rotation, DVec3::ONE)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::object_id::ToolId;

    #[test]
    fn cylinder_has_caps_and_sides() {
        let tool = CuttingToolSpec::end_mill(ToolId(1), "t", 10.0);
        let mesh = end_mill_mesh(MeshId(1), &tool, 32);
        assert!(mesh.vertices.len() > 32);
        assert!(mesh.indices.len() >= 32 * 3 * 2); // sides + rough caps
        // Tip at z≈0 exists
        assert!(mesh.vertices.iter().any(|v| v.z.abs() < 1e-9));
        assert!(
            mesh.vertices
                .iter()
                .any(|v| (v.z - tool.flute_length).abs() < 1e-9
                    || (v.z - tool.diameter.max(tool.flute_length)).abs() < 1e-6)
        );
    }

    /// A mounted tool's holder for collisions: one cylinder per holder step,
    /// stacked from the stickout (less its allowance), each its widest Ø
    /// plus the radial allowance; without a mount the one cylinder as before.
    #[test]
    fn holder_steps_follow_the_holder_segments() {
        use crate::cam::tool::{HolderSegment, ToolMount};
        let seg = |height: f64, d: f64| HolderSegment { height, lower_diameter: d, upper_diameter: d };
        let mut t = CuttingToolSpec::end_mill(ToolId(1), "t", 4.0);
        t.flute_length = 6.0;
        t.overall_length = 50.0;
        t.mount = Some(ToolMount { holder: "ER20".into(), stickout: 7.0, shank_diameter: 4.0, segments: vec![seg(19.5, 35.0), seg(15.5, 35.0), seg(200.0, 80.0)] });
        let st = holder_steps(&t);
        // The two steps of Ø35 as one cylinder.
        assert_eq!(st.len(), 2);
        assert!((st[0].z0 - 6.0).abs() < 1e-9 && (st[0].length - 36.0).abs() < 1e-9 && (st[0].radius - 18.0).abs() < 1e-9, "{st:?}");
        assert!((st[1].z0 - 42.0).abs() < 1e-9 && (st[1].length - 200.0).abs() < 1e-9 && (st[1].radius - 40.5).abs() < 1e-9, "{st:?}");
        // A cone (the plasma torch's nozzle) in 1 mm slices, nested from its
        // foot: narrow at the tip, never narrower than the cone.
        t.mount = Some(ToolMount { holder: "torch".into(), stickout: 7.0, shank_diameter: 0.0, segments: vec![HolderSegment { height: 8.0, lower_diameter: 10.0, upper_diameter: 18.0 }, seg(50.0, 32.0)] });
        let st = holder_steps(&t);
        assert!((st[0].z0 - 6.0).abs() < 1e-9 && (st[0].radius - 5.5).abs() < 1e-9, "{st:?}");
        assert_eq!(st.len(), 1 + 8 + 1, "{st:?}");
        for (k, c) in st[1..9].iter().enumerate() {
            assert!((c.z0 - 7.0).abs() < 1e-9 && (c.length - (k + 1) as f64).abs() < 1e-9, "{st:?}");
            assert!((c.radius - (0.5 * (10.0 + (k + 1) as f64)) - 0.5).abs() < 1e-9, "{st:?}");
        }
        assert!((st[9].z0 - 15.0).abs() < 1e-9 && (st[9].radius - 16.5).abs() < 1e-9, "{st:?}");
        t.mount = None;
        let (r, h, z0) = holder_dims(&t);
        assert_eq!(holder_steps(&t), crate::cam::collision::HolderStep::single(z0, h, r));
    }

    #[test]
    fn display_follows_the_cutter_shape() {
        let max_r_at = |m: &RenderMeshData, z: f64| {
            m.vertices
                .iter()
                .filter(|v| (v.z - z).abs() < 1e-6)
                .map(|v| v.truncate().length())
                .fold(0.0, f64::max)
        };
        // Ball: radius 0 at the tip, full radius at z = r.
        let mut ball = CuttingToolSpec::end_mill(ToolId(1), "b", 10.0);
        ball.kind = ToolKind::BallMill;
        let m = end_mill_mesh(MeshId(1), &ball, 32);
        assert!(m.vertices.iter().filter(|v| v.z.abs() < 1e-9).all(|v| v.truncate().length() < 1e-6));
        assert!((max_r_at(&m, 5.0) - 5.0).abs() < 1e-6);
        // Chamfer 90°, tip Ø1: tip disc r 0.5, full radius 3 at z 2.5.
        let mut ch = CuttingToolSpec::end_mill(ToolId(2), "c", 6.0);
        ch.kind = ToolKind::ChamferMill;
        ch.tip_angle_deg = Some(90.0);
        ch.tip_diameter = 1.0;
        let m = end_mill_mesh(MeshId(2), &ch, 32);
        assert!((max_r_at(&m, 0.0) - 0.5).abs() < 1e-6);
        assert!((max_r_at(&m, 2.5) - 3.0).abs() < 1e-6);
        // Drill 118°: pointed.
        let mut dr = CuttingToolSpec::end_mill(ToolId(3), "d", 8.0);
        dr.kind = ToolKind::Drill;
        let m = end_mill_mesh(MeshId(3), &dr, 32);
        assert!(max_r_at(&m, 0.0) < 1e-6);
        // Outward normals: every normal points away from the axis or along ±Z.
        for (v, n) in m.vertices.iter().zip(&m.normals) {
            assert!(n.truncate().dot(v.truncate()) >= -1e-9);
        }
    }

    #[test]
    fn pose_keeps_tip() {
        let t = pose_transform(dvec3(1.0, 2.0, 3.0), DVec3::Z);
        let p = t.transform_point(dvec3(0.0, 0.0, 0.0));
        assert!((p - dvec3(1.0, 2.0, 3.0)).length() < 1e-9);
    }
}

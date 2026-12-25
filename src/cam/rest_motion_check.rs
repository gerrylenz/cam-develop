//! Motion check against the rest material (`RestVolume3D`) *as of each motion*.
//!
//! The stock is replayed in plan order, the path itself is carved segment by
//! segment. Judged per occupied cell centre:
//! - rapid: no part of the assembly (cutting edge included) may meet material;
//! - feed: shaft / neck / holder may not meet the material the cut leaves.
//!
//! Complements Phase 14.28, whose stock is the full box (it would reject a
//! retract out of the tool's own hole). Resolution is the cell size: a graze
//! below half a cell can stay unseen. All checks and what each is responsible
//! for: `docs/PRUEFVERTRAG.md`.

use std::collections::HashSet;

use glam::DVec3;

use crate::cam::collision::{
    AssemblyPart, CollisionPartnerKind, CollisionResult, CollisionVerdict, MotionContext,
    ToolAssembly, ToolPose3d,
};
use crate::cam::heightfield::RemovalProfile;
use crate::cam::rest_machining::accessibility::{AssemblySegment, ToolComponent};
use crate::cam::rest_volume3d::RestVolume3D;
use crate::cam::tool::CuttingToolSpec;
use crate::cam::toolpath::{MotionType, Toolpath};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::ToolpathId;

type Cell = (usize, usize, usize);

/// Margin [mm] inside the tool's rim for a hit (float noise, far below a cell).
const RIM_EPS: f64 = 1e-3;

/// Rest material plus the cells the axis of a thin cutter has passed (a cutter
/// thinner than a cell may never contain a cell centre, so it carves nothing).
#[derive(Clone)]
pub struct RestMotionState {
    vol: RestVolume3D,
    passed: HashSet<Cell>,
}

fn cell_at(vol: &RestVolume3D, p: DVec3) -> Option<(Cell, bool)> {
    let e = DVec3::splat(1e-6);
    let mut out = None;
    vol.for_each_overlapping_cell(&Aabb { min: p - e, max: p + e }, |x, y, z, occ| {
        if out.is_none() {
            out = Some(((x, y, z), occ));
        }
    });
    out
}

fn part_of(c: ToolComponent) -> AssemblyPart {
    match c {
        ToolComponent::Cutting => AssemblyPart::Cutting,
        ToolComponent::Neck => AssemblyPart::ToolBody,
        ToolComponent::Shaft => AssemblyPart::Shaft,
        _ => AssemblyPart::Holder,
    }
}

impl RestMotionState {
    pub fn new(vol: RestVolume3D) -> Self {
        Self {
            vol,
            passed: HashSet::new(),
        }
    }

    fn min_cell(&self) -> f64 {
        let c = self.vol.cell_size();
        c.x.min(c.y).min(c.z)
    }

    fn is_thin(&self, r: f64) -> bool {
        r < 0.5 * self.vol.cell_diag()
    }

    /// Axis points of the cutting edge, half a cell apart.
    fn axis_points(&self, tip: DVec3, axis: DVec3, len: f64) -> Vec<DVec3> {
        let h = 0.5 * self.min_cell();
        let n = (len / h).ceil().max(1.0) as usize;
        (0..=n).map(|i| tip + axis * (len * i as f64 / n as f64)).collect()
    }

    fn carve_segment(&mut self, seg: &Toolpath, tool: &CuttingToolSpec, axis: DVec3) {
        if seg.points[1].motion != MotionType::Feed {
            return;
        }
        let r = tool.diameter * 0.5;
        let profile = RemovalProfile::from_tool(tool);
        let flute = tool.flute_length.max(0.0);
        self.vol
            .apply_toolpath_append(seg, 1.0, r, axis, profile, flute);
        if !profile.is_supported_for_rest3d() || !self.is_thin(r) {
            return;
        }
        let (a, b) = (seg.points[0].position, seg.points[1].position);
        let n = ((b - a).length() / (0.5 * self.min_cell())).ceil().max(1.0) as usize;
        for i in 0..=n {
            let tip = a.lerp(b, i as f64 / n as f64);
            for p in self.axis_points(tip, axis, flute) {
                if let Some((c, _)) = cell_at(&self.vol, p) {
                    self.passed.insert(c);
                }
            }
        }
    }

    /// The tool where a turning feed (4-axis simultaneous) ends: the segment
    /// is carved with its mean axis, the tool stands at its end axis before
    /// the retract.
    fn carve_turned_end(&mut self, path: &Toolpath, k: usize, tool: &CuttingToolSpec, axis: DVec3) {
        let (a0, a1) = path.segment_axes(k, axis);
        let end = &path.points[k + 1];
        let last = path.points.get(k + 2).is_none_or(|p| p.motion != MotionType::Feed);
        if end.motion == MotionType::Feed
            && last
            && (a0 - a1).length_squared() > 1e-24
            && RemovalProfile::from_tool(tool) == RemovalProfile::FlatEnd
            && tool.flute_length > 0.0
        {
            self.vol.carve_flat_cylinder(end.position, a1, tool.diameter * 0.5, tool.flute_length);
        }
    }

    /// Carve a whole earlier path.
    pub fn carve_path(&mut self, path: &Toolpath, tool: &CuttingToolSpec, axis: DVec3) {
        for (k, w) in path.points.windows(2).enumerate() {
            let seg = Toolpath::new(ToolpathId(0), "", w.to_vec());
            // 4-axis simultaneous: the segment's own (mean) tool axis.
            let (a0, a1) = path.segment_axes(k, axis);
            self.carve_segment(&seg, tool, (a0 + a1).try_normalize().unwrap_or(axis));
            self.carve_turned_end(path, k, tool, axis);
        }
    }

    /// Material inside `seg` with the tip anywhere on `a → b`. The cutting
    /// part has its own shape (`profile`: cone, ball, corner radius), not a
    /// cylinder of its full Ø — the same shape the carving removes (a
    /// retract out of a finished chamfer touched the part beside the tip, a
    /// ball mill's the step beside its row).
    fn hit(
        &self,
        a: DVec3,
        b: DVec3,
        axis: DVec3,
        seg: &AssemblySegment,
        profile: RemovalProfile,
        samples: &mut usize,
    ) -> Option<DVec3> {
        let step = (0.5 * self.min_cell()).min((seg.radius_mm * 0.5).max(0.1));
        let n = ((b - a).length() / step).ceil().max(1.0) as usize;
        let r = seg.radius_mm;
        for i in 0..=n {
            *samples += 1;
            let tip = a.lerp(b, i as f64 / n as f64);
            let (lo, hi) = (tip + axis * seg.z0_mm, tip + axis * seg.z1_mm);
            let q = Aabb {
                min: lo.min(hi) - r,
                max: lo.max(hi) + r,
            };
            let mut hit = false;
            self.vol.for_each_overlapping_cell(&q, |x, y, z, occ| {
                if hit || !occ || self.passed.contains(&(x, y, z)) {
                    return;
                }
                let d = self.vol.cell_center(x, y, z) - tip;
                let t = d.dot(axis);
                let r_at = if seg.component.is_cutting() { profile.radius_at(t, r) } else { r };
                // A cell centre on the tool's rim is the carving's (it
                // carves the closed body): 1 µm keeps float noise from
                // turning it into a hit (2026-12-11: the gallery turned to
                // A−90°, a drill's retract met a cell 3.000 mm off its axis).
                hit = t > seg.z0_mm && t < seg.z1_mm && (d - axis * t).length() < r_at - RIM_EPS;
            });
            // Thin cutter: the cells its axis runs through count as well.
            if !hit && seg.component.is_cutting() && self.is_thin(r) {
                hit = self
                    .axis_points(tip, axis, seg.z1_mm)
                    .into_iter()
                    .any(|p| match cell_at(&self.vol, p) {
                        Some((c, true)) if !self.passed.contains(&c) => {
                            let t = (self.vol.cell_center(c.0, c.1, c.2) - tip).dot(axis);
                            t > seg.z0_mm && t < seg.z1_mm
                        }
                        _ => false,
                    });
            }
            if hit {
                return Some(tip);
            }
        }
        None
    }

    /// Check `path` from the current state (which is carved along).
    pub fn check_path(
        &mut self,
        path: &Toolpath,
        tool: &CuttingToolSpec,
        axis: DVec3,
    ) -> CollisionResult {
        let t0 = std::time::Instant::now();
        let mut samples = 0usize;
        let asm = ToolAssembly::from_tool(tool);
        let profile = RemovalProfile::from_tool(tool);
        let axis = axis.normalize_or_zero();
        let reject = |verdict, part, pos: Option<DVec3>, idx, motion, samples, reason: String| {
            CollisionResult::rejecting(
                verdict,
                crate::cam::collision::result::CollisionHitDetail {
                    verdict,
                    partner: CollisionPartnerKind::RestMaterial,
                    partner_name: t!("rest.motion_check.remaining_stock").into(),
                    tool_part: part,
                    position_mm: pos,
                    pose: pos.map(|p| ToolPose3d::new(p, axis)),
                    segment_index: idx,
                    min_distance_mm: None,
                    reason,
                },
                samples,
                0,
                motion,
                t0.elapsed().as_secs_f64() * 1000.0,
            )
        };
        let why = if path.points.len() < 2 {
            Some(t!("rest.motion_check.few_points"))
        } else if axis == DVec3::ZERO {
            Some(t!("rest.motion_check.bad_axis"))
        } else if !path.points.iter().all(|p| p.position.is_finite()) {
            Some(t!("rest.motion_check.bad_coords"))
        } else if !RemovalProfile::from_tool(tool).is_supported_for_rest3d() {
            Some(t!("rest.motion_check.unsupported_shape"))
        } else if !asm.full_assembly_clear_supported() {
            Some(t!("rest.motion_check.assembly_incomplete"))
        } else {
            None
        };
        if let Some(why) = why {
            return reject(
                CollisionVerdict::Uncertain,
                AssemblyPart::Unknown,
                None,
                None,
                MotionContext::Unknown,
                0,
                t!("rest.motion_check.uncertain", why = why),
            );
        }

        // The start point is reached by a rapid from somewhere.
        let p0 = path.points[0].position;
        for (i, w) in std::iter::once(None)
            .chain(path.points.windows(2).map(Some))
            .enumerate()
        {
            let (a, b, rapid) = match w {
                None => (p0, p0, true),
                Some(w) => (
                    w[0].position,
                    w[1].position,
                    w[1].motion != MotionType::Feed,
                ),
            };
            // 4-axis simultaneous: the tool axes at the segment's ends.
            let (ax0, ax1) = if i == 0 { path.segment_axes(0, axis) } else { path.segment_axes(i - 1, axis) };
            let (ax0, ax1) = if i == 0 { (ax0, ax0) } else { (ax0, ax1) };
            if let Some(w) = w {
                let seg = Toolpath::new(ToolpathId(0), "", w.to_vec());
                self.carve_segment(&seg, tool, (ax0 + ax1).try_normalize().unwrap_or(axis));
                self.carve_turned_end(path, i - 1, tool, axis);
            }
            let axes: &[DVec3] = if (ax0 - ax1).length_squared() < 1e-24 { &[ax0] } else { &[ax0, ax1] };
            for s in &asm.segments {
                if !rapid && s.component.is_cutting() {
                    continue;
                }
                if let Some(p) = axes.iter().find_map(|ax| self.hit(a, b, *ax, s, profile, &mut samples)) {
                    let part = part_of(s.component);
                    return reject(
                        CollisionVerdict::Collision,
                        part,
                        Some(p),
                        Some(i.saturating_sub(1)),
                        if rapid { MotionContext::Rapid } else { MotionContext::Feed },
                        samples,
                        if rapid {
                            t!(
                                "rest.motion_check.collision_rapid",
                                part = s.component.label_de(),
                                x = format!("{:.2}", p.x),
                                y = format!("{:.2}", p.y),
                                z = format!("{:.2}", p.z)
                            )
                        } else {
                            t!(
                                "rest.motion_check.collision_feed",
                                part = s.component.label_de(),
                                x = format!("{:.2}", p.x),
                                y = format!("{:.2}", p.y),
                                z = format!("{:.2}", p.z)
                            )
                        },
                    );
                }
            }
        }
        CollisionResult::clear(
            samples,
            0,
            MotionContext::Unknown,
            t0.elapsed().as_secs_f64() * 1000.0,
        )
    }
}

/// Finding of the sacrificial-plate check in the form of a collision result.
pub fn plate_finding(segment: usize, pos: DVec3, axis: DVec3, reason: String) -> CollisionResult {
    CollisionResult::rejecting(
        CollisionVerdict::Collision,
        crate::cam::collision::result::CollisionHitDetail {
            verdict: CollisionVerdict::Collision,
            partner: CollisionPartnerKind::Fixture,
            partner_name: t!("rest.motion_check.plate").into(),
            tool_part: AssemblyPart::Unknown,
            position_mm: Some(pos),
            pose: Some(ToolPose3d::new(pos, axis)),
            segment_index: Some(segment),
            min_distance_mm: None,
            reason,
        },
        1,
        0,
        MotionContext::Unknown,
        0.0,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::stock::StockBox;
    use crate::scene::object_id::ToolId;
    use crate::cam::toolpath::ToolpathPoint;
    use glam::dvec3;
    use MotionType::{Feed as F, Rapid as R};

    /// Ø10 mills, each inside the next one: ball, bull nose r 2, flat end.
    fn mills() -> [(&'static str, CuttingToolSpec); 3] {
        let mill = |name: &str, corner_radius: f64| {
            let mut t = CuttingToolSpec::end_mill(ToolId(1), name, 10.0);
            t.corner_radius = corner_radius;
            t.flute_length = 25.0;
            t.overall_length = 60.0;
            t
        };
        let mut ball = mill("ball", 5.0);
        ball.kind = crate::cam::tool::ToolKind::BallMill;
        [("ball", ball), ("bull nose", mill("bull", 2.0)), ("flat", mill("flat", 0.0))]
    }

    /// Block 40 × 40 × 20 (top at Z 20) in cells of 0.5 mm.
    fn block() -> RestMotionState {
        let stock = StockBox::from_aabb(Aabb { min: DVec3::ZERO, max: dvec3(40.0, 40.0, 20.0) }, 0.0);
        let vol = RestVolume3D::from_stock_ex(&stock, 0.5, 128);
        assert!((vol.cell_size() - 0.5).abs().max_element() < 1e-9, "{:?}", vol.cell_size());
        RestMotionState::new(vol)
    }

    fn path(points: &[(MotionType, DVec3)]) -> Toolpath {
        Toolpath::new(ToolpathId(1), "t", points.iter().map(|&(m, p)| ToolpathPoint::xyz(p, m)).collect())
    }

    /// Groove along Y over the middle of the block, 6 mm deep, entered from
    /// outside; `axis` is tilted about Y, so the groove keeps the tool's shape.
    fn groove(axis: DVec3) -> [(MotionType, DVec3); 3] {
        let (a, b) = (dvec3(20.0, -8.0, 14.0), dvec3(20.0, 30.0, 14.0));
        [(R, a + axis * 30.0), (R, a), (F, b)]
    }

    fn axes() -> [DVec3; 2] {
        let t = 20f64.to_radians();
        [DVec3::Z, dvec3(t.sin(), 0.0, t.cos())]
    }

    /// Every mill leaves its own groove along its axis without a finding (the
    /// ball and the corner radius were taken as a cylinder down to the tip,
    /// which met the material beside the tip) ...
    #[test]
    fn a_mill_leaves_its_own_groove() {
        for axis in axes() {
            for (name, tool) in mills() {
                let mut p = groove(axis).to_vec();
                p.push((R, p[2].1 + axis * 30.0));
                let r = block().check_path(&path(&p), &tool, axis);
                assert!(!r.is_rejecting(), "{name}, axis {axis:?}: {}", r.message);
            }
        }
    }

    /// ... and a rapid sideways out of it is still found.
    #[test]
    fn a_rapid_into_the_groove_wall_is_found() {
        for axis in axes() {
            for (name, tool) in mills() {
                let mut p = groove(axis).to_vec();
                p.push((R, p[2].1 + dvec3(2.0, 0.0, 0.0)));
                let r = block().check_path(&path(&p), &tool, axis);
                assert!(r.is_rejecting(), "{name}, axis {axis:?}");
                assert!(r.message.contains(ToolComponent::Cutting.label_de()), "{}", r.message);
            }
        }
    }

    /// A rapid down into a groove another mill has left: free when the mill
    /// is no fuller at its tip than the one before, else it meets the rest.
    #[test]
    fn a_rapid_into_another_mills_groove_is_judged_by_both_shapes() {
        for axis in axes() {
            for (i, (cut_by, cutter)) in mills().into_iter().enumerate() {
                let mut st = block();
                st.carve_path(&path(&groove(axis)), &cutter, axis);
                for (k, (name, tool)) in mills().into_iter().enumerate() {
                    let tip = dvec3(20.0, 15.0, 14.0);
                    let down = path(&[(R, tip + axis * 30.0), (R, tip)]);
                    let r = st.clone().check_path(&down, &tool, axis);
                    assert_eq!(r.is_rejecting(), k > i, "{name} in the groove of {cut_by}, axis {axis:?}: {}", r.message);
                }
            }
        }
    }
}

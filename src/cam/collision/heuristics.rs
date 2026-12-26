//! Tool ↔ stock / height-field / machine collision heuristics (Phase 13/14/19).
//! Exact B-Rep collision comes later via `CadKernel`.

use crate::cam::heightfield::HeightField;
use crate::cam::playback::ToolPose;
use crate::cam::stock::{StockBox, StockShape};
use crate::cam::toolpath::MotionType;
use crate::geometry::bounding_box::Aabb;
use crate::geometry::spatial_query::aabb_contains;
use super::fixture_body::Obstacle;
use glam::{DQuat, DVec3, dvec3};

/// One cylinder of the tool holder along the tool axis, measured from the
/// tip [mm]. A stepped holder (collet nut, spindle nose, housing) is checked
/// step by step: the wide housing high up does not count down at the nut.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HolderStep {
    pub z0: f64,
    pub length: f64,
    pub radius: f64,
}

impl HolderStep {
    /// A holder of one cylinder; none when it has no size.
    pub fn single(z0: f64, length: f64, radius: f64) -> Vec<Self> {
        if radius > 1e-6 && length > 1e-6 {
            vec![Self { z0, length, radius }]
        } else {
            Vec::new()
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CollisionKind {
    /// Rapid move while tip is inside the stock AABB.
    RapidInsideStock,
    /// Rapid digs below the remaining height-field surface.
    RapidGougeSurface,
    /// Tip below stock bottom (over-travel in Z).
    TipBelowStock,
    /// Feed with tip outside stock XY footprint.
    FeedOutsideStockXy,
    /// Tip / flute inside machine-table AABB (Phase 19).
    TipInMachineTable,
    /// Tip / flute inside a fixture / clamp AABB (Phase 19).
    TipInFixture,
    /// Tool holder hits machine table (Phase 23).
    HolderInMachineTable,
    /// Tool holder hits fixture (Phase 23).
    HolderInFixture,
    /// Rapid tip below the configured clearance / safe Z over stock XY (Phase 28).
    RapidBelowClearance,
    /// Tip outside the machine soft-limit / work envelope AABB (Phase 30).
    TipOutsideWorkEnvelope,
}

impl CollisionKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::RapidInsideStock => t!("path_check.kind.rapid_in_stock"),
            Self::RapidGougeSurface => t!("path_check.kind.rapid_below_surface"),
            Self::TipBelowStock => t!("path_check.kind.below_stock_bottom"),
            Self::FeedOutsideStockXy => t!("path_check.kind.feed_outside_xy"),
            Self::TipInMachineTable => t!("path_check.kind.tip_in_table"),
            Self::TipInFixture => t!("path_check.kind.tip_in_fixture"),
            Self::HolderInMachineTable => t!("path_check.kind.holder_in_table"),
            Self::HolderInFixture => t!("path_check.kind.holder_in_fixture"),
            Self::RapidBelowClearance => t!("path_check.kind.rapid_below_clearance"),
            Self::TipOutsideWorkEnvelope => t!("path_check.kind.outside_soft_limits"),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct CollisionHit {
    pub kind: CollisionKind,
    /// Warning overlay (Phase 19): the box around the contact with a fixture
    /// body, else the obstacle's box.
    pub zone: Aabb,
    /// Holder cylinder also (or only) intersects a machine obstacle.
    pub holder_involved: bool,
}

impl CollisionHit {
    pub fn new(kind: CollisionKind, zone: Aabb) -> Self {
        Self {
            kind,
            zone,
            holder_involved: false,
        }
    }
}

#[cfg(test)]
pub fn check_tip_vs_stock(pose: &ToolPose, stock: &StockBox) -> Option<CollisionKind> {
    check_tip(pose, stock, None).map(|h| h.kind)
}

pub fn check_tip(
    pose: &ToolPose,
    stock: &StockBox,
    field: Option<&HeightField>,
) -> Option<CollisionHit> {
    let p = pose.position;
    let bb = stock.aabb;

    // Below the stock along the tool axis: in a turned setup (part frame) the
    // tool comes along its approach, "below" is the far side of the stock.
    let a = pose.axis.try_normalize().unwrap_or(DVec3::Z);
    let floor = (0..8)
        .map(|i| {
            dvec3(
                if i & 1 == 0 { bb.min.x } else { bb.max.x },
                if i & 2 == 0 { bb.min.y } else { bb.max.y },
                if i & 4 == 0 { bb.min.z } else { bb.max.z },
            )
            .dot(a)
        })
        .fold(f64::INFINITY, f64::min);
    if p.dot(a) < floor - 1e-6 {
        return Some(CollisionHit::new(CollisionKind::TipBelowStock, bb));
    }

    // With a height field, remaining material is the source of truth — not the
    // original stock AABB (air above a milled surface is still inside that box).
    // A framed field (turned setup) has its Z along the tool axis: the tip is
    // looked up in the field's own coordinates.
    if let Some(hf) = field {
        let f = hf.world_tip_to_field(p);
        match pose.motion {
            MotionType::Rapid => {
                if let Some(surf_z) = hf.sample_z(f.x, f.y) {
                    if f.z < surf_z - 0.05 {
                        return Some(CollisionHit::new(CollisionKind::RapidGougeSurface, bb));
                    }
                }
                // Rapid at/above remaining surface (or outside XY) is clear.
                return None;
            }
            MotionType::Feed => {
                let in_xy = if hf.frame.is_some() {
                    let fb = hf.aabb;
                    f.x >= fb.min.x - 1e-6 && f.x <= fb.max.x + 1e-6 && f.y >= fb.min.y - 1e-6 && f.y <= fb.max.y + 1e-6
                } else {
                    in_footprint(&bb, p, a)
                };
                if !in_xy {
                    return Some(CollisionHit::new(CollisionKind::FeedOutsideStockXy, bb));
                }
                return None;
            }
        }
    }

    // No height field yet: the stock solid itself — a round bar or a turned
    // block is not its bounding box (air beside the bar is no material). A
    // voxel stock stays its box: its cells are coarser than a rapid's
    // clearance.
    let inside = match stock.shape {
        StockShape::Cylinder { .. } | StockShape::OrientedBox { .. } | StockShape::Blocks(_) => stock.contains_world(p),
        _ => aabb_contains(&bb, p),
    };
    match pose.motion {
        MotionType::Rapid if inside => Some(CollisionHit::new(CollisionKind::RapidInsideStock, bb)),
        MotionType::Feed => {
            if !in_footprint(&bb, p, a) {
                Some(CollisionHit::new(CollisionKind::FeedOutsideStockXy, bb))
            } else {
                None
            }
        }
        _ => None,
    }
}

/// `p` inside the footprint of `bb` seen along the tool axis `a` (the box
/// projected onto the plane across `a`); along +Z the XY footprint.
fn in_footprint(bb: &Aabb, p: DVec3, a: DVec3) -> bool {
    if (a - DVec3::Z).length() < 1e-9 {
        return p.x >= bb.min.x && p.x <= bb.max.x && p.y >= bb.min.y && p.y <= bb.max.y;
    }
    let reference = if a.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let u = a.cross(reference).normalize();
    let v = a.cross(u);
    let corners: Vec<DVec3> = (0..8)
        .map(|i| {
            dvec3(
                if i & 1 == 0 { bb.min.x } else { bb.max.x },
                if i & 2 == 0 { bb.min.y } else { bb.max.y },
                if i & 4 == 0 { bb.min.z } else { bb.max.z },
            )
        })
        .collect();
    [u, v].iter().all(|d| {
        let (lo, hi) = corners.iter().map(|c| c.dot(*d)).fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), x| (l.min(x), h.max(x)));
        let t = p.dot(*d);
        t >= lo - 1e-6 && t <= hi + 1e-6
    })
}

/// True if a finite cylinder (flat caps) hits the AABB.
///
/// Uses **radial** distance to the AABB (perpendicular to `axis`), not a 3D
/// capsule test — avoids false positives when the box is axially offset.
pub fn cylinder_hits_aabb(origin: DVec3, axis: DVec3, length: f64, radius: f64, bb: &Aabb) -> bool {
    let axis = axis.try_normalize().unwrap_or(DVec3::Z);
    let length = length.max(0.0);
    let radius = radius.max(0.0);
    let n = 24usize;

    // Axis samples: inside box, or radial clearance in this slice.
    for i in 0..=n {
        let t = length * (i as f64) / n as f64;
        let p = origin + axis * t;
        if aabb_contains(bb, p) {
            return true;
        }
        let q = DVec3::new(
            p.x.clamp(bb.min.x, bb.max.x),
            p.y.clamp(bb.min.y, bb.max.y),
            p.z.clamp(bb.min.z, bb.max.z),
        );
        let d = q - p;
        let axial = d.dot(axis);
        let t_contact = t + axial;
        if t_contact < -1e-4 || t_contact > length + 1e-4 {
            continue;
        }
        let radial = (d - axis * axial).length();
        if radial <= radius + 1e-4 {
            return true;
        }
    }

    // AABB corners: if a corner lies beside the cylinder band, catch edge cases.
    let corners = [
        dvec3(bb.min.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.max.y, bb.max.z),
        dvec3(bb.min.x, bb.max.y, bb.max.z),
    ];
    for c in corners {
        let w = c - origin;
        let t = w.dot(axis);
        if t < 0.0 || t > length {
            continue;
        }
        let radial = (w - axis * t).length();
        if radial <= radius + 1e-4 {
            return true;
        }
    }
    false
}

/// Flute + optional holder cylinders vs table / fixtures (world AABBs).
#[cfg(test)]
pub fn check_tool_vs_machine<F: Obstacle>(
    pose: &ToolPose,
    radius: f64,
    flute_length: f64,
    table: Option<&Aabb>,
    fixtures: &[F],
) -> Option<CollisionHit> {
    check_tool_vs_machine_ex(pose, radius, flute_length, &[], table, fixtures)
}

/// Like [`check_tool_vs_machine`], plus the holder above the flute (Phase 23),
/// one cylinder per holder step.
///
/// Flute and holder are evaluated independently so simultaneous hits keep
/// `holder_involved` set (holder stays highlighted).
pub fn check_tool_vs_machine_ex<F: Obstacle>(
    pose: &ToolPose,
    flute_radius: f64,
    flute_length: f64,
    holder: &[HolderStep],
    table: Option<&Aabb>,
    fixtures: &[F],
) -> Option<CollisionHit> {
    let axis = pose.axis.try_normalize().unwrap_or(DVec3::Z);
    // Exact mesh lengths — do not inflate (avoids holder starting too low).
    let flute_len = flute_length.max(0.0);

    let mut flute: Option<CollisionHit> = None;
    if let Some(bb) = table {
        if cylinder_hits_aabb(pose.position, axis, flute_len, flute_radius, bb) {
            flute = Some(CollisionHit::new(CollisionKind::TipInMachineTable, *bb));
        }
    }
    if flute.is_none() {
        for f in fixtures {
            if let Some(zone) = f.cylinder_contact(pose.position, axis, flute_len, flute_radius) {
                flute = Some(CollisionHit::new(CollisionKind::TipInFixture, zone));
                break;
            }
        }
    }

    let mut holder_hit: Option<CollisionHit> = None;
    for step in holder.iter().filter(|s| s.radius > 1e-6 && s.length > 1e-6) {
        let origin = pose.position + axis * step.z0;
        if let Some(bb) = table {
            if cylinder_hits_aabb(origin, axis, step.length, step.radius, bb) {
                holder_hit = Some(CollisionHit {
                    kind: CollisionKind::HolderInMachineTable,
                    zone: *bb,
                    holder_involved: true,
                });
                break;
            }
        }
        if let Some(zone) = fixtures.iter().find_map(|f| f.cylinder_contact(origin, axis, step.length, step.radius)) {
            holder_hit = Some(CollisionHit {
                kind: CollisionKind::HolderInFixture,
                zone,
                holder_involved: true,
            });
            break;
        }
    }

    match (flute, holder_hit) {
        (Some(mut f), Some(_)) => {
            f.holder_involved = true;
            Some(f)
        }
        (Some(f), None) => Some(f),
        (None, Some(h)) => Some(h),
        (None, None) => None,
    }
}

/// Backward-compatible tip-only check.
#[cfg(test)]
pub fn check_tip_vs_machine<F: Obstacle>(
    tip: DVec3,
    table: Option<&Aabb>,
    fixtures: &[F],
) -> Option<CollisionHit> {
    let pose = ToolPose {
        position: tip,
        axis: DVec3::Z,
        motion: MotionType::Rapid,
        segment_index: 0,
        feed_rate: None,
        spindle_rpm: None,
        tool_number: None,
        spindle: crate::cam::toolpath::SpindleState::Off,
        coolant: crate::cam::toolpath::CoolantState::Off,
        program_stop: crate::cam::toolpath::ProgramStop::None,
        rotary_deg: None,
    };
    check_tool_vs_machine(&pose, 0.0, 0.0, table, fixtures)
}

/// Machine obstacles first (tool cylinder), then stock / height-field heuristics.
#[cfg(test)]
pub fn check_tip_full<F: Obstacle>(
    pose: &ToolPose,
    stock: Option<&StockBox>,
    field: Option<&HeightField>,
    table: Option<&Aabb>,
    fixtures: &[F],
) -> Option<CollisionHit> {
    check_tip_full_with_tool(pose, stock, field, table, fixtures, 0.0, 0.0)
}

#[cfg(test)]
pub fn check_tip_full_with_tool<F: Obstacle>(
    pose: &ToolPose,
    stock: Option<&StockBox>,
    field: Option<&HeightField>,
    table: Option<&Aabb>,
    fixtures: &[F],
    tool_radius: f64,
    flute_length: f64,
) -> Option<CollisionHit> {
    check_tip_full_with_tool_ex(
        pose,
        stock,
        field,
        table,
        fixtures,
        tool_radius,
        flute_length,
        &[],
        None,
        DVec3::ZERO,
        None,
    )
}

/// Safe-Z of a setup (2026-12-09): `z` is the safe height as entered — machine
/// Z with the part upright, i.e. a distance above the stock top — and `turn`
/// the setup's rotation model → machine (its tool axis onto the spindle). In
/// a turned setup the height is the top of the turned stock plus the same
/// distance, over the footprint of the turned stock. Only the rotation counts:
/// part and stock turn about the same point, so its place cancels out.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SafeZ {
    pub z: f64,
    pub turn: DQuat,
}

impl SafeZ {
    /// Upright part (3-axis, or the rotary axis at 0°).
    pub fn upright(z: f64) -> Self {
        Self { z, turn: DQuat::IDENTITY }
    }

    /// The setup whose tool axis (model, pointing to the spindle) is `axis`:
    /// turned about the rotary axis `rotary` (model) when that is across the
    /// tool axis, else by the shortest turn onto +Z.
    pub fn for_tool_axis(z: f64, axis: DVec3, rotary: Option<DVec3>) -> Self {
        let a = axis.normalize_or_zero();
        if a.length_squared() < 0.5 || (a - DVec3::Z).length() < 1e-9 {
            return Self::upright(z);
        }
        let turn = match rotary.map(|u| u.normalize_or_zero()).filter(|u| u.length_squared() > 0.5 && u.dot(a).abs() < 1e-6) {
            Some(u) => DQuat::from_axis_angle(u, u.dot(a.cross(DVec3::Z)).atan2(a.dot(DVec3::Z))),
            None => DQuat::from_rotation_arc(a, DVec3::Z),
        };
        Self { z, turn }
    }

    /// The plane in turned coordinates (`turn · p`, no translation): the
    /// stock footprint in X / Y and the height (`min.z == max.z`).
    pub fn plane(&self, stock: &StockBox) -> Aabb {
        let bb = stock.aabb;
        if self.turn.abs_diff_eq(DQuat::IDENTITY, 1e-12) {
            return Aabb { min: dvec3(bb.min.x, bb.min.y, self.z), max: dvec3(bb.max.x, bb.max.y, self.z) };
        }
        let inv = self.turn.inverse();
        let reach = |d: DVec3| stock.extent_along(inv * d);
        let z = reach(DVec3::Z) + (self.z - bb.max.z);
        Aabb { min: dvec3(-reach(-DVec3::X), -reach(-DVec3::Y), z), max: dvec3(reach(DVec3::X), reach(DVec3::Y), z) }
    }

    /// A rapid at `p` moving along `travel` (model) below the safe height over
    /// the stock: the zone (model box around the plane) for the finding.
    pub fn rapid_below(&self, stock: &StockBox, p: DVec3, travel: DVec3) -> Option<Aabb> {
        if !rapid_clearance_applies(self.turn * travel) {
            return None;
        }
        let pl = self.plane(stock);
        let m = self.turn * p;
        let in_xy = m.x >= pl.min.x && m.x <= pl.max.x && m.y >= pl.min.y && m.y <= pl.max.y;
        if !in_xy || m.z >= pl.max.z - 0.05 {
            return None;
        }
        let inv = self.turn.inverse();
        let (lo, hi) = (dvec3(pl.min.x, pl.min.y, pl.min.z - 0.1), dvec3(pl.max.x, pl.max.y, pl.max.z + 0.1));
        let pts: Vec<DVec3> = (0..8)
            .map(|i| inv * dvec3(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z }))
            .collect();
        Some(Aabb {
            min: pts.iter().fold(DVec3::INFINITY, |a, q| a.min(*q)),
            max: pts.iter().fold(DVec3::NEG_INFINITY, |a, q| a.max(*q)),
        })
    }
}

/// Clearance-Z applies only to Rapids with meaningful **XY** travel.
/// Vertical retract / plunge must not warn (Phase 28 fix).
pub fn rapid_clearance_applies(travel: DVec3) -> bool {
    let xy = (travel.x * travel.x + travel.y * travel.y).sqrt();
    let z = travel.z.abs();
    xy > 1e-3 && xy >= z * 0.25
}

pub fn check_tip_full_with_tool_ex<F: Obstacle>(
    pose: &ToolPose,
    stock: Option<&StockBox>,
    field: Option<&HeightField>,
    table: Option<&Aabb>,
    fixtures: &[F],
    flute_radius: f64,
    flute_length: f64,
    holder: &[HolderStep],
    safe_z: Option<SafeZ>,
    // Current segment direction (end − start). Vertical Rapids skip clearance.
    travel: DVec3,
    work_envelope: Option<&Aabb>,
) -> Option<CollisionHit> {
    if let Some(hit) = check_tool_vs_machine_ex(
        pose,
        flute_radius,
        flute_length,
        holder,
        table,
        fixtures,
    ) {
        return Some(hit);
    }
    if let Some(env) = work_envelope {
        if !aabb_contains(env, pose.position) {
            return Some(CollisionHit::new(
                CollisionKind::TipOutsideWorkEnvelope,
                *env,
            ));
        }
    }
    // A rapid straight back along the tool axis (retract) only passes where
    // the tool itself just stood: no new material, however coarse the field.
    let retract = pose.motion == MotionType::Rapid
        && travel.length() > 1e-9
        && travel.normalize().dot(pose.axis.try_normalize().unwrap_or(DVec3::Z)) > 0.9999;
    if let Some(hit) = stock
        .and_then(|s| check_tip(pose, s, field))
        .filter(|h| !(retract && matches!(h.kind, CollisionKind::RapidGougeSurface | CollisionKind::RapidInsideStock)))
    {
        return Some(hit);
    }
    if let (Some(sz), Some(s), MotionType::Rapid) = (safe_z, stock, pose.motion) {
        if let Some(zone) = sz.rapid_below(s, pose.position, travel) {
            return Some(CollisionHit::new(CollisionKind::RapidBelowClearance, zone));
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;

    /// Safe-Z in a turned setup (2026-12-09): the side +Y machined from
    /// above (tool axis +Y, turned −90° about X). The height is the stock's
    /// +Y face + the entered distance; a rapid over the stock below it is a
    /// finding, above it or beside the stock not; upright stays as before.
    #[test]
    fn safe_z_in_a_turned_setup() {
        let s = stock(); // 0..10 each way
        let sz = SafeZ::for_tool_axis(20.0, DVec3::Y, Some(DVec3::X)); // 10 above the top
        assert!((sz.turn * DVec3::Y - DVec3::Z).length() < 1e-12);
        let pl = sz.plane(&s);
        assert!((pl.max.z - 20.0).abs() < 1e-9, "{pl:?}"); // +Y face 10 + 10
        let along_x = DVec3::new(5.0, 0.0, 0.0);
        assert!(sz.rapid_below(&s, dvec3(5.0, 15.0, 5.0), along_x).is_some());
        assert!(sz.rapid_below(&s, dvec3(5.0, 25.0, 5.0), along_x).is_none());
        assert!(sz.rapid_below(&s, dvec3(5.0, 15.0, 30.0), along_x).is_none(), "beside the stock");
        // A rapid along the tool axis (+Y) is the retract itself.
        assert!(sz.rapid_below(&s, dvec3(5.0, 15.0, 5.0), DVec3::Y * 5.0).is_none());
        // Upright: the entered height over the stock box, as before.
        let up = SafeZ::for_tool_axis(15.0, DVec3::Z, Some(DVec3::X));
        assert_eq!(up, SafeZ::upright(15.0));
        assert!(up.rapid_below(&s, dvec3(5.0, 5.0, 12.0), along_x).is_some());
        assert!(up.rapid_below(&s, dvec3(5.0, 5.0, 16.0), along_x).is_none());
    }

    /// A round bar on the rotary axis keeps its height in every position:
    /// axis X through z 20, radius 10, entered 35 (5 above the top).
    #[test]
    fn safe_z_round_bar_same_height_turned() {
        let bar = StockBox::cylinder_along(dvec3(0.0, 0.0, 20.0), DVec3::X, 20.0, 60.0);
        for deg in [0.0_f64, 90.0, 135.0, 180.0, -90.0] {
            let turn = glam::DQuat::from_axis_angle(DVec3::X, deg.to_radians());
            let pl = SafeZ { z: 35.0, turn }.plane(&bar);
            // In turned coordinates the axis sits at turn·(0,0,20).
            let axis_z = (turn * dvec3(0.0, 0.0, 20.0)).z;
            assert!((pl.max.z - (axis_z + 15.0)).abs() < 1e-9, "{deg}: {pl:?}");
        }
        assert!((bar.extent_along(DVec3::Z) - 30.0).abs() < 1e-9);
        assert!((bar.extent_along(-DVec3::X) - 30.0).abs() < 1e-9);
    }

    /// Before a height field exists the round bar is its solid, not its box:
    /// a rapid in the box corner beside the bar is air, one in the bar is not.
    #[test]
    fn rapid_beside_a_round_bar_is_no_rapid_into_material() {
        // Axis X through z 20, Ø20: the box reaches y ±10, z 10..30.
        let bar = StockBox::cylinder_along(dvec3(0.0, 0.0, 20.0), DVec3::X, 20.0, 60.0);
        let rapid = |p: DVec3| ToolPose {
            position: p,
            axis: DVec3::Z,
            motion: MotionType::Rapid,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        };
        // Corner of the box: 9 mm off the axis in y and z → 12.7 mm > r 10.
        assert_eq!(check_tip_vs_stock(&rapid(dvec3(5.0, 9.0, 29.0)), &bar), None);
        assert_eq!(check_tip_vs_stock(&rapid(dvec3(5.0, 6.0, 27.0)), &bar), Some(CollisionKind::RapidInsideStock));
        // A turned block likewise: its box corner is air.
        let turned = StockBox::from_oriented_box(
            dvec3(0.0, 0.0, 0.0),
            DVec3::X,
            dvec3(0.0, 1.0, 1.0).normalize(),
            dvec3(0.0, -1.0, 1.0).normalize(),
            dvec3(10.0, 10.0, 10.0),
        );
        let corner = turned.aabb.max - DVec3::splat(0.5);
        assert!(crate::geometry::spatial_query::aabb_contains(&turned.aabb, corner));
        assert_eq!(check_tip_vs_stock(&rapid(corner), &turned), None);
        assert_eq!(check_tip_vs_stock(&rapid(DVec3::ZERO), &turned), Some(CollisionKind::RapidInsideStock));
    }

    fn stock() -> StockBox {
        StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(10.0, 10.0, 10.0),
            },
            0.0,
        )
    }

    #[test]
    fn detects_rapid_inside() {
        let pose = ToolPose {
            position: dvec3(5.0, 5.0, 5.0),
            axis: dvec3(0.0, 0.0, 1.0),
            motion: MotionType::Rapid,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        };
        assert_eq!(
            check_tip_vs_stock(&pose, &stock()),
            Some(CollisionKind::RapidInsideStock)
        );
    }

    #[test]
    fn feed_inside_ok() {
        let pose = ToolPose {
            position: dvec3(5.0, 5.0, 5.0),
            axis: dvec3(0.0, 0.0, 1.0),
            motion: MotionType::Feed,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        };
        assert_eq!(check_tip_vs_stock(&pose, &stock()), None);
    }

    #[test]
    fn rapid_gouge_on_field() {
        let s = stock();
        let hf = HeightField::from_stock(&s, 20);
        let pose = ToolPose {
            position: dvec3(5.0, 5.0, 5.0),
            axis: dvec3(0.0, 0.0, 1.0),
            motion: MotionType::Rapid,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        };
        assert_eq!(
            check_tip(&pose, &s, Some(&hf)).map(|h| h.kind),
            Some(CollisionKind::RapidGougeSurface)
        );
    }

    #[test]
    fn rapid_retract_above_milled_surface_ok() {
        let s = stock();
        let mut hf = HeightField::from_stock(&s, 20);
        // Pocket: remaining top at z=2, tip retracts at z=5 (still inside AABB).
        for h in &mut hf.heights {
            *h = 2.0;
        }
        let pose = ToolPose {
            position: dvec3(5.0, 5.0, 5.0),
            axis: dvec3(0.0, 0.0, 1.0),
            motion: MotionType::Rapid,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        };
        assert_eq!(
            check_tip(&pose, &s, Some(&hf)).map(|h| h.kind),
            None,
            "air above remaining stock must not be RapidInsideStock"
        );
    }

    #[test]
    fn rapid_below_clearance_over_stock_xy() {
        let s = stock();
        let mut hf = HeightField::from_stock(&s, 16);
        for h in &mut hf.heights {
            *h = 2.0;
        }
        let pose = ToolPose {
            position: dvec3(5.0, 5.0, 5.0),
            axis: dvec3(0.0, 0.0, 1.0),
            motion: MotionType::Rapid,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        };
        // Lateral Rapid below clearance Z=15.
        let hit = check_tip_full_with_tool_ex(
            &pose,
            Some(&s),
            Some(&hf),
            None,
            &[] as &[crate::geometry::bounding_box::Aabb],
            0.0,
            0.0,
            &[],
            Some(SafeZ::upright(15.0)),
            dvec3(10.0, 0.0, 0.0),
            None,
        )
        .unwrap();
        assert_eq!(hit.kind, CollisionKind::RapidBelowClearance);
    }

    #[test]
    fn tip_outside_work_envelope() {
        let env = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(10.0, 10.0, 10.0),
        };
        let pose = ToolPose {
            position: dvec3(50.0, 0.0, 5.0),
            axis: dvec3(0.0, 0.0, 1.0),
            motion: MotionType::Rapid,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        };
        let hit = check_tip_full_with_tool_ex(
            &pose,
            None,
            None,
            None,
            &[] as &[crate::geometry::bounding_box::Aabb],
            0.0,
            0.0,
            &[],
            None,
            DVec3::ZERO,
            Some(&env),
        )
        .unwrap();
        assert_eq!(hit.kind, CollisionKind::TipOutsideWorkEnvelope);
    }

    #[test]
    fn rapid_retract_ignores_clearance() {
        let s = stock();
        let mut hf = HeightField::from_stock(&s, 16);
        for h in &mut hf.heights {
            *h = 2.0;
        }
        let pose = ToolPose {
            position: dvec3(5.0, 5.0, 5.0),
            axis: dvec3(0.0, 0.0, 1.0),
            motion: MotionType::Rapid,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        };
        // Vertical retract (+Z) must not warn.
        let hit = check_tip_full_with_tool_ex(
            &pose,
            Some(&s),
            Some(&hf),
            None,
            &[] as &[crate::geometry::bounding_box::Aabb],
            0.0,
            0.0,
            &[],
            Some(SafeZ::upright(15.0)),
            dvec3(0.0, 0.0, 20.0),
            None,
        );
        assert!(hit.is_none());
    }

    #[test]
    fn tip_in_table() {
        let table = Aabb {
            min: dvec3(-5.0, -5.0, -20.0),
            max: dvec3(15.0, 15.0, 0.0),
        };
        let hit = check_tip_vs_machine(dvec3(5.0, 5.0, -5.0), Some(&table), &[] as &[crate::geometry::bounding_box::Aabb]).unwrap();
        assert_eq!(hit.kind, CollisionKind::TipInMachineTable);
    }

    #[test]
    fn machine_before_stock() {
        let pose = ToolPose {
            position: dvec3(5.0, 5.0, -2.0),
            axis: dvec3(0.0, 0.0, 1.0),
            motion: MotionType::Rapid,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        };
        let table = Aabb {
            min: dvec3(-5.0, -5.0, -20.0),
            max: dvec3(15.0, 15.0, 0.0),
        };
        let hit = check_tip_full(&pose, Some(&stock()), None, Some(&table), &[] as &[crate::geometry::bounding_box::Aabb]).unwrap();
        assert_eq!(hit.kind, CollisionKind::TipInMachineTable);
    }

    #[test]
    fn tool_radius_hits_nearby_fixture() {
        // Tip at x=0; fixture from x=3..8 — tip alone misses, Ø10 tool (r=5) hits.
        let fixture = Aabb {
            min: dvec3(3.0, -5.0, 0.0),
            max: dvec3(8.0, 5.0, 20.0),
        };
        let pose = ToolPose {
            position: dvec3(0.0, 0.0, 5.0),
            axis: dvec3(0.0, 0.0, 1.0),
            motion: MotionType::Feed,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        };
        assert!(check_tool_vs_machine(&pose, 0.0, 10.0, None, &[fixture]).is_none());
        let hit = check_tool_vs_machine(&pose, 5.0, 10.0, None, &[fixture]).unwrap();
        assert_eq!(hit.kind, CollisionKind::TipInFixture);
    }

    #[test]
    fn moved_fixture_into_tool_hits() {
        // Fixture originally at x=40..50; after −42 move → x=-2..8, overlaps tip.
        let world = Aabb {
            min: dvec3(-2.0, -5.0, 0.0),
            max: dvec3(8.0, 5.0, 20.0),
        };
        let pose = ToolPose {
            position: dvec3(0.0, 0.0, 5.0),
            axis: DVec3::Z,
            motion: MotionType::Feed,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        };
        let hit = check_tool_vs_machine(&pose, 5.0, 20.0, None, &[world]).unwrap();
        assert_eq!(hit.kind, CollisionKind::TipInFixture);
    }

    fn pose_at(position: DVec3, axis: DVec3) -> ToolPose {
        ToolPose {
            position,
            axis,
            motion: MotionType::Feed,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        }
    }

    /// 2026-12-09: a stepped holder (ER20 nut Ø35 from 7 mm, housing Ø80 from
    /// 42 mm) beside a chuck jaw 30 mm off the tool axis, 6–25 mm above the
    /// tip: the nut passes, only the one enclosing Ø81 cylinder would hit.
    /// The jaw within the nut's reach is still found.
    #[test]
    fn stepped_holder_checks_each_step_at_its_height() {
        let steps = [
            HolderStep { z0: 6.0, length: 20.5, radius: 18.0 },
            HolderStep { z0: 26.5, length: 15.5, radius: 18.0 },
            HolderStep { z0: 42.0, length: 200.0, radius: 40.5 },
        ];
        let tip = pose_at(DVec3::ZERO, DVec3::Z);
        let jaw = |x: f64| Aabb { min: dvec3(x, -10.0, 6.0), max: dvec3(x + 20.0, 10.0, 25.0) };
        assert!(check_tool_vs_machine_ex(&tip, 2.0, 6.0, &steps, None, &[jaw(30.0)]).is_none());
        assert!(check_tool_vs_machine_ex(&tip, 2.0, 6.0, &HolderStep::single(6.0, 236.0, 40.5), None, &[jaw(30.0)]).is_some());
        let near = check_tool_vs_machine_ex(&tip, 2.0, 6.0, &steps, None, &[jaw(15.0)]).unwrap();
        assert_eq!(near.kind, CollisionKind::HolderInFixture);
        assert!(near.holder_involved);
    }

    /// The holder lies along the pose's axis: a tool coming from below (part
    /// frame of a setup turned 180°) meets a box below the tip, not above.
    #[test]
    fn holder_follows_the_tool_axis() {
        let steps = HolderStep::single(10.0, 50.0, 15.0);
        let above = Aabb { min: dvec3(-5.0, -5.0, 20.0), max: dvec3(5.0, 5.0, 30.0) };
        let below = Aabb { min: dvec3(-5.0, -5.0, -30.0), max: dvec3(5.0, 5.0, -20.0) };
        let up = pose_at(DVec3::ZERO, DVec3::Z);
        let down = pose_at(DVec3::ZERO, -DVec3::Z);
        assert!(check_tool_vs_machine_ex(&up, 2.0, 6.0, &steps, None, &[above]).is_some());
        assert!(check_tool_vs_machine_ex(&up, 2.0, 6.0, &steps, None, &[below]).is_none());
        assert!(check_tool_vs_machine_ex(&down, 2.0, 6.0, &steps, None, &[below]).is_some());
        assert!(check_tool_vs_machine_ex(&down, 2.0, 6.0, &steps, None, &[above]).is_none());
    }

    /// "Below the stock" is along the tool axis: approaching the underside
    /// from below (axis −Z) a point under the stock is outside, not below it.
    #[test]
    fn below_stock_along_the_tool_axis() {
        let s = stock(); // 0..10 each way
        let under = dvec3(5.0, 5.0, -4.0);
        assert_eq!(check_tip(&pose_at(under, DVec3::Z), &s, None).map(|h| h.kind), Some(CollisionKind::TipBelowStock));
        assert!(check_tip(&pose_at(under, -DVec3::Z), &s, None).is_none());
        let over = dvec3(5.0, 5.0, 14.0);
        assert_eq!(check_tip(&pose_at(over, -DVec3::Z), &s, None).map(|h| h.kind), Some(CollisionKind::TipBelowStock));
    }

    /// Turned setup (tool from below, axis −Z in the part frame): the stock
    /// checks look along the tool axis. A rapid 4 mm under the stock is above
    /// it for the tool (clear), one inside the stock still gouges; a feed is
    /// beside the stock only off its footprint across the axis.
    #[test]
    fn stock_checks_along_the_tool_axis_in_a_turned_setup() {
        let s = stock(); // 0..10 each way
        let frame = crate::cam::cut_frame::CutFrame::from_approach(dvec3(5.0, 5.0, 0.0), -DVec3::Z);
        let hf = HeightField::from_stock_in_frame(&s, 40, &frame);
        let rapid = |p: DVec3| ToolPose { motion: MotionType::Rapid, ..pose_at(p, -DVec3::Z) };
        let feed = |p: DVec3| pose_at(p, -DVec3::Z);
        assert!(check_tip(&rapid(dvec3(5.0, 5.0, -4.0)), &s, Some(&hf)).is_none(), "approach from below");
        assert_eq!(check_tip(&rapid(dvec3(5.0, 5.0, 3.0)), &s, Some(&hf)).map(|h| h.kind), Some(CollisionKind::RapidGougeSurface));
        assert!(check_tip(&feed(dvec3(5.0, 5.0, -0.5)), &s, Some(&hf)).is_none(), "cut on the underside");
        assert_eq!(check_tip(&feed(dvec3(15.0, 5.0, -0.5)), &s, Some(&hf)).map(|h| h.kind), Some(CollisionKind::FeedOutsideStockXy));
        // Tool from the side (+X): the footprint is Y × Z, X does not count.
        assert!(check_tip(&pose_at(dvec3(12.0, 5.0, 5.0), DVec3::X), &s, None).is_none());
        assert_eq!(check_tip(&pose_at(dvec3(12.0, 5.0, 14.0), DVec3::X), &s, None).map(|h| h.kind), Some(CollisionKind::FeedOutsideStockXy));
        // Upright as before.
        assert_eq!(check_tip(&pose_at(dvec3(12.0, 5.0, 5.0), DVec3::Z), &s, None).map(|h| h.kind), Some(CollisionKind::FeedOutsideStockXy));
    }

    /// A rapid straight back along the tool axis out of its own cut is no
    /// rapid into material, even where the field is too coarse to show the
    /// cut (Ø1 engraving in 0.8 mm cells); sideways or down it still is.
    #[test]
    fn retract_along_the_axis_is_no_rapid_into_material() {
        let s = stock(); // 0..10 each way
        let hf = HeightField::from_stock(&s, 16);
        let p = dvec3(5.0, 5.0, 9.5);
        let rapid = ToolPose { motion: MotionType::Rapid, ..pose_at(p, DVec3::Z) };
        let hit = |travel: DVec3| check_tip_full_with_tool_ex(&rapid, Some(&s), Some(&hf), None, &[] as &[Aabb], 0.5, 3.0, &[], None, travel, None).map(|h| h.kind);
        assert_eq!(hit(DVec3::Z * 5.0), None);
        assert_eq!(hit(DVec3::X * 5.0), Some(CollisionKind::RapidGougeSurface));
        assert_eq!(hit(-DVec3::Z * 5.0), Some(CollisionKind::RapidGougeSurface));
        // Turned (tool from below): back along −Z.
        let below = ToolPose { motion: MotionType::Rapid, ..pose_at(dvec3(5.0, 5.0, 0.5), -DVec3::Z) };
        assert_eq!(check_tip_full_with_tool_ex(&below, Some(&s), None, None, &[] as &[Aabb], 0.5, 3.0, &[], None, -DVec3::Z, None).map(|h| h.kind), None);
        assert_eq!(check_tip_full_with_tool_ex(&below, Some(&s), None, None, &[] as &[Aabb], 0.5, 3.0, &[], None, DVec3::X, None).map(|h| h.kind), Some(CollisionKind::RapidInsideStock));
    }

    #[test]
    fn holder_hits_fixture_above_flute() {
        // Flute ends at z=25 (clear); holder z=25..55 hits fixture at z=40..50.
        let fixture = Aabb {
            min: dvec3(-20.0, -20.0, 40.0),
            max: dvec3(20.0, 20.0, 50.0),
        };
        let pose = ToolPose {
            position: dvec3(0.0, 0.0, 0.0),
            axis: DVec3::Z,
            motion: MotionType::Feed,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        };
        assert!(check_tool_vs_machine_ex(&pose, 5.0, 25.0, &[], None, &[fixture]).is_none());
        let hit = check_tool_vs_machine_ex(&pose, 5.0, 25.0, &HolderStep::single(25.0, 30.0, 8.0), None, &[fixture]).unwrap();
        assert_eq!(hit.kind, CollisionKind::HolderInFixture);
        assert!(hit.holder_involved);
    }

    #[test]
    fn flute_and_holder_both_mark_holder() {
        // Tall obstacle: flute and holder both overlap.
        let obstacle = Aabb {
            min: dvec3(-20.0, -20.0, 0.0),
            max: dvec3(20.0, 20.0, 80.0),
        };
        let pose = ToolPose {
            position: dvec3(0.0, 0.0, 10.0),
            axis: DVec3::Z,
            motion: MotionType::Feed,
            segment_index: 0,
            feed_rate: None,
            spindle_rpm: None,
            tool_number: None,
            spindle: crate::cam::toolpath::SpindleState::Off,
            coolant: crate::cam::toolpath::CoolantState::Off,
            program_stop: crate::cam::toolpath::ProgramStop::None,
            rotary_deg: None,
        };
        let hit = check_tool_vs_machine_ex(&pose, 5.0, 25.0, &HolderStep::single(25.0, 30.0, 8.0), None, &[obstacle]).unwrap();
        assert_eq!(hit.kind, CollisionKind::TipInFixture);
        assert!(hit.holder_involved);
    }
}

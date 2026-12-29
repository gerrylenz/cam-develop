//! Sicherheitshöhe (Safe-Z) of the setup in the toolpaths (2026-12-29): every
//! rapid that travels sideways runs at least at it, whatever strategy made the
//! path: straight up, across, straight down. Feeds stay as they are.
//!
//! Before, only the check and the view knew the height; the paths kept to the
//! Sicherheitsabstand of their operation (which still holds where it is
//! higher, or the safe height is switched off).

use crate::cam::operations::OperationKind;
use crate::cam::stock::StockBox;
use crate::cam::toolpath::{MotionType, MoveRole, Toolpath, ToolpathPoint};
use glam::DVec3;

/// Below by less is at the height [mm] (the same part at another place of the
/// table differs in the last digits).
const EPS: f64 = 1e-3;

/// Height of the safe plane along `axis` (`point · axis`), for a safe height
/// entered as `clearance_z` with the part upright: the same distance above
/// the stock in every setup (as [`crate::cam::collision::heuristics::SafeZ`]).
pub fn along(clearance_z: f64, stock: &StockBox, axis: DVec3) -> f64 {
    let a = axis.try_normalize().unwrap_or(DVec3::Z);
    if (a - DVec3::Z).length() < 1e-9 {
        return clearance_z;
    }
    stock.extent_along(a) + (clearance_z - stock.aabb.max.z)
}

/// Are the rapids of this path measured from a plane over the stock? Not
/// about a turning axis (they keep a radius) and not with the torch.
pub fn applies(kind: OperationKind, tp: &Toolpath) -> bool {
    !tp.is_simultaneous() && !matches!(kind, OperationKind::PlasmaCutting | OperationKind::ProfileTurning | OperationKind::RotaryMesh)
}

/// Lifts the sideways rapids of `tp` to `height` along `axis`, and its start
/// and end (the ways from and to other operations). Returns whether anything
/// changed; a path lifted already stays as it is.
pub fn lift(tp: &mut Toolpath, axis: DVec3, height: f64) -> bool {
    let a = axis.try_normalize().unwrap_or(DVec3::Z);
    if !height.is_finite() || tp.points.is_empty() {
        return false;
    }
    let h = |p: &ToolpathPoint| p.position.dot(a);
    let low = |p: &ToolpathPoint| h(p) < height - EPS;
    let beside = |p: &ToolpathPoint, q: &ToolpathPoint| {
        let d = q.position - p.position;
        (d - a * d.dot(a)).length() > 1e-3
    };
    let rapid = |p: &ToolpathPoint| p.motion == MotionType::Rapid;
    let raised = |p: &ToolpathPoint| {
        let mut q = p.clone();
        q.position += a * (height - h(p)).max(0.0);
        q.motion = MotionType::Rapid;
        q.role = if p.role.is_unspecified() { p.role } else { MoveRole::RapidTraverse };
        // Stops belong to the point itself.
        q.program_stop = Default::default();
        q
    };
    let n = tp.points.len();
    // Segment i − 1 → i goes sideways in rapid, one end below the height.
    let across: Vec<bool> = (0..n)
        .map(|i| i > 0 && rapid(&tp.points[i]) && beside(&tp.points[i - 1], &tp.points[i]) && (low(&tp.points[i - 1]) || low(&tp.points[i])))
        .collect();
    let first = rapid(&tp.points[0]) && low(&tp.points[0]);
    let last = rapid(&tp.points[n - 1]) && low(&tp.points[n - 1]) && n > 1;
    if !across.iter().any(|x| *x) && !first && !last {
        return false;
    }
    let old = std::mem::take(&mut tp.points);
    let mut out: Vec<ToolpathPoint> = Vec::with_capacity(n + 16);
    // Where each old point went (ranges of strategies point into the path).
    let mut place = Vec::with_capacity(n + 1);
    for (i, p) in old.iter().enumerate() {
        place.push(out.len());
        let comes = across[i] || (i == 0 && first);
        let goes = across.get(i + 1).copied().unwrap_or(i + 1 == n && last);
        let up = low(p);
        // A rapid point the tool only passes on its way up or down: left out,
        // the vertical move goes in one (a drilling cycle stays one).
        let from_below = i > 0 && rapid(p) && !beside(&old[i - 1], p) && h(&old[i - 1]) <= h(p) + EPS;
        let to_below = old.get(i + 1).is_some_and(|q| rapid(q) && !beside(p, q) && h(q) <= h(p) + EPS);
        let stops = p.program_stop != Default::default();
        let passed = up && !stops && rapid(p) && ((comes && (goes || to_below)) || (goes && from_below && i > 0));
        if comes && up {
            out.push(raised(p));
        }
        // Halfway on the way up over the height: halts at the height, where
        // the path came down from (a drilling cycle goes back to its start).
        let halt = up && !stops && rapid(p) && !comes && !goes && from_below
            && old.get(i + 1).is_some_and(|q| rapid(q) && !beside(p, q) && !low(q));
        if halt {
            out.push(raised(p));
        } else if !passed {
            out.push(p.clone());
        }
        if goes && up && !(comes && passed) {
            out.push(raised(p));
        }
    }
    place.push(out.len());
    for s in &mut tp.segment_origins {
        s.start_index = place[s.start_index.min(n)];
        s.end_index = place[s.end_index.min(n)];
    }
    tp.points = out;
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::object_id::ToolpathId;
    use MotionType::{Feed as F, Rapid as R};

    fn path(p: &[(MotionType, f64, f64)]) -> Toolpath {
        Toolpath::new(ToolpathId(1), "t", p.iter().map(|&(m, x, z)| ToolpathPoint::xyz(DVec3::new(x, 0.0, z), m)).collect())
    }
    fn of(tp: &Toolpath) -> Vec<(MotionType, f64, f64)> {
        tp.points.iter().map(|p| (p.motion, p.position.x, p.position.z)).collect()
    }

    #[test]
    fn sideways_rapids_run_at_the_height_and_feeds_stay() {
        let mut tp = path(&[
            (R, 0.0, 5.0), (R, 0.0, 1.0), (F, 0.0, -1.0), (F, 9.0, -1.0), (R, 9.0, 5.0),
            (R, 20.0, 5.0), (R, 20.0, 1.0), (F, 20.0, -1.0), (F, 29.0, -1.0), (R, 29.0, 5.0),
        ]);
        assert!(lift(&mut tp, DVec3::Z, 20.0));
        let want = vec![
            (R, 0.0, 20.0), (R, 0.0, 1.0), (F, 0.0, -1.0), (F, 9.0, -1.0), (R, 9.0, 20.0),
            (R, 20.0, 20.0), (R, 20.0, 1.0), (F, 20.0, -1.0), (F, 29.0, -1.0), (R, 29.0, 20.0),
        ];
        assert_eq!(of(&tp), want);
        assert!(!lift(&mut tp, DVec3::Z, 20.0), "once is enough");
        // Below the operation's own distance nothing is lowered.
        assert!(!lift(&mut tp, DVec3::Z, 3.0));
        assert_eq!(of(&tp), want);
    }

    /// Low rapids from cut to cut, a slanting one and several in a row.
    #[test]
    fn links_without_a_retract_go_up_and_over() {
        let mut tp = path(&[(R, 0.0, 30.0), (R, 0.0, 0.0), (F, 5.0, 0.0), (R, 6.0, 0.0), (R, 7.0, 2.0), (R, 8.0, 0.0), (F, 9.0, 0.0), (R, 9.0, 30.0)]);
        assert!(lift(&mut tp, DVec3::Z, 20.0));
        assert_eq!(
            of(&tp),
            vec![(R, 0.0, 30.0), (R, 0.0, 0.0), (F, 5.0, 0.0), (R, 5.0, 20.0), (R, 6.0, 20.0), (R, 7.0, 20.0), (R, 8.0, 20.0), (R, 8.0, 0.0), (F, 9.0, 0.0), (R, 9.0, 30.0)]
        );
    }

    /// Pecks (rapids within the hole) stay, a stop keeps its point.
    #[test]
    fn a_drilled_hole_keeps_its_pecks() {
        let mut tp = path(&[(R, 0.0, 5.0), (R, 0.0, 1.0), (F, 0.0, -3.0), (R, 0.0, 1.0), (R, 0.0, -2.0), (F, 0.0, -6.0), (R, 0.0, 5.0), (R, 9.0, 5.0), (R, 9.0, 1.0), (F, 9.0, -3.0), (R, 9.0, 5.0)]);
        lift(&mut tp, DVec3::Z, 12.0);
        assert_eq!(
            of(&tp),
            vec![(R, 0.0, 12.0), (R, 0.0, 1.0), (F, 0.0, -3.0), (R, 0.0, 1.0), (R, 0.0, -2.0), (F, 0.0, -6.0), (R, 0.0, 12.0), (R, 9.0, 12.0), (R, 9.0, 1.0), (F, 9.0, -3.0), (R, 9.0, 12.0)]
        );
    }

    /// One hole whose path ends higher still: back to where it started.
    #[test]
    fn a_halt_on_the_way_up_is_at_the_height() {
        let mut tp = path(&[(R, 0.0, 5.0), (R, 0.0, 0.5), (F, 0.0, -1.5), (R, 0.0, 5.0), (R, 0.0, 11.0)]);
        lift(&mut tp, DVec3::Z, 7.0);
        assert_eq!(of(&tp), vec![(R, 0.0, 7.0), (R, 0.0, 0.5), (F, 0.0, -1.5), (R, 0.0, 7.0), (R, 0.0, 11.0)]);
    }

    /// A setup turned on its side: the same distance above the stock there.
    #[test]
    fn the_height_goes_with_the_tool_axis() {
        let stock = StockBox::from_aabb(crate::geometry::bounding_box::Aabb { min: DVec3::ZERO, max: DVec3::new(10.0, 30.0, 40.0) }, 0.0);
        assert_eq!(along(55.0, &stock, DVec3::Z), 55.0);
        assert!((along(55.0, &stock, DVec3::Y) - 45.0).abs() < 1e-9);
        let p = |x: f64, y: f64, m| ToolpathPoint::xyz(DVec3::new(x, y, 3.0), m);
        let mut tp = Toolpath::new(ToolpathId(1), "t", vec![p(0.0, 35.0, R), p(5.0, 35.0, R), p(5.0, 29.0, F)]);
        lift(&mut tp, DVec3::Y, 45.0);
        assert_eq!(tp.points.iter().map(|p| p.position.y).collect::<Vec<_>>(), vec![45.0, 45.0, 35.0, 29.0]);
    }
}

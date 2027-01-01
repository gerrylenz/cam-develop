//! Windows in the wall of a round tube on the rotary axis (2027-01-01): the
//! tube is turned with the window up and held, the window is cleared as a
//! pocket straight through the wall ([`crate::cam::operations::OperationKind::PocketMilling`]).
//!
//! The cutter moves within what is seen straight through the window at every
//! radius of the wall. Walls cut straight through the tube (the usual case)
//! come out as drawn; walls that point at the tube's middle keep a little.

use crate::cam::toolpath_gen::adaptive::intersect;
use crate::geometry::polygon::{contains, edge_distance, signed_area};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// [`crate::cam::feature::CamFeature::stable_key`] of the windows.
pub const KEY: &str = "tube_window.";
/// The widest cutter wanted for a window: small corners, little force on a
/// thin wall.
pub fn slim_tool_d(f: &crate::cam::feature::CamFeature) -> f64 {
    f.dimensions.secondary / 3.0
}

/// Under the inner wall [mm].
pub const THROUGH_MM: f64 = 0.3;
/// More than this stays on a wall: the window is not made that way [mm].
pub const MOST_LEFT_MM: f64 = 1.0;
/// A window reaches no farther round to either side than this.
const WIDEST: f64 = 80.0 * PI / 180.0;

/// An opening at one distance from the axis: (u along the axis, φ [rad]).
pub type Loop = Vec<(f64, f64)>;

/// How a window is milled.
#[derive(Debug, Clone)]
pub struct Window {
    /// Direction the cutter stands in, about the axis.
    pub phi: f64,
    /// What the cutter may clear: (u, distance across), counter-clockwise.
    pub outline: Vec<(f64, f64)>,
    /// Heights of its top and its bottom over the axis, along `phi` [mm].
    pub top: f64,
    pub bottom: f64,
    /// The most that stays on the drawn walls [mm].
    pub left: f64,
}

fn mean(l: &Loop) -> (f64, f64) {
    let range = |f: fn(&(f64, f64)) -> f64| l.iter().map(f).fold((f64::INFINITY, f64::NEG_INFINITY), |a, x| (a.0.min(x), a.1.max(x)));
    let (u, p) = (range(|q| q.0), range(|q| q.1));
    (0.5 * (u.0 + u.1), 0.5 * (p.0 + p.1))
}

/// `a` within half a turn of zero.
pub fn turn(a: f64) -> f64 {
    (a + PI).rem_euclid(TAU) - PI
}

/// The openings of the inner wall, each with its loop at every radius
/// (`sections`: radius and the loops there, from the inner to the outer
/// wall), the angles on one turn. Farther out it may be part of a larger one
/// (a flat milled over it). `None`: it is in none there.
pub fn openings(sections: &[(f64, Vec<Loop>)]) -> Option<Vec<Vec<(f64, Loop)>>> {
    let (_, inner) = sections.first()?;
    let mut out = Vec::new();
    for o in inner {
        let (u, phi) = mean(o);
        let mut all = Vec::new();
        for (rho, loops) in sections {
            let here = loops.iter().map(|l| {
                let k = mean(l).1;
                let shift = phi + turn(k - phi) - k;
                l.iter().map(|p| (p.0, p.1 + shift)).collect::<Loop>()
            });
            // The smallest that holds its middle.
            let own = here.filter(|l| contains(l, (u, phi))).min_by(|a, b| signed_area(a).abs().total_cmp(&signed_area(b).abs()))?;
            all.push((*rho, own));
        }
        out.push(all);
    }
    Some(out)
}

/// The window `opening` seen along `phi`. `None`: it goes too far round, or
/// one does not see through it in one piece.
fn seen(opening: &[(f64, Loop)], phi: f64) -> Option<Window> {
    let (r_in, r_out) = (opening.first()?.0, opening.last()?.0);
    let widest = opening.iter().flat_map(|o| &o.1).map(|p| (p.1 - phi).abs()).fold(0.0, f64::max);
    // (NaN fails.)
    if !(widest < WIDEST) {
        return None;
    }
    let flat: Vec<Vec<(f64, f64)>> = opening.iter().map(|(rho, l)| l.iter().map(|p| (p.0, rho * (p.1 - phi).sin())).collect()).collect();
    let mut common = vec![flat[0].clone()];
    for f in &flat[1..] {
        common = intersect(&common, std::slice::from_ref(f));
    }
    // (Crumbs along walls that lie on each other.)
    common.retain(|r| signed_area(r).abs() > 0.05);
    let [outline] = &mut common[..] else { return None };
    let mut outline = std::mem::take(outline);
    if signed_area(&outline) < 0.0 {
        outline.reverse();
    }
    // (Where a larger opening goes over it the rest is not this window's.)
    let size = |r: &[(f64, f64)]| {
        let (a, b) = r.iter().fold(((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY)), |(a, b), p| ((a.0.min(p.0), a.1.min(p.1)), (b.0.max(p.0), b.1.max(p.1))));
        (b.0 - a.0, b.1 - a.1)
    };
    let inner = size(&flat[0]);
    let own = |r: &&Vec<(f64, f64)>| {
        let (s, most) = (size(r), 2.0 * (r_out - r_in) + 0.1);
        s.0 - inner.0 <= most && s.1 - inner.1 <= most
    };
    let left = flat.iter().filter(own).flatten().map(|p| edge_distance(&outline, *p)).fold(0.0, f64::max);
    Some(Window { phi, outline, top: r_out, bottom: r_in * widest.cos() - THROUGH_MM, left })
}

/// The direction in which most of the window's walls come out: straight at
/// its middle, or along one of `walls` (directions about the axis in which a
/// wall goes through). `None`: in none.
pub fn window(opening: &[(f64, Loop)], walls: &[f64]) -> Option<Window> {
    let middle = mean(&opening.first()?.1).1;
    let along = walls.iter().flat_map(|w| [*w, w + PI]).map(|w| turn(w - middle)).filter(|d| d.abs() < FRAC_PI_2);
    std::iter::once(0.0)
        .chain(along)
        .filter_map(|d| seen(opening, middle + d))
        // (The middle first: another only where it is really better.)
        .reduce(|a, b| if b.left < a.left - 1e-3 { b } else { a })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A rectangle 10 × (2·half) across, its walls straight through along φ
    /// `at` or pointing at the axis.
    fn rect(half: f64, at: f64, straight: bool) -> Vec<(f64, Loop)> {
        [20.0, 22.5, 25.0]
            .iter()
            .map(|&rho: &f64| {
                let a = if straight { (half / rho).asin() } else { (half / 25.0_f64).asin() };
                let side = |s: f64| (0..=20).map(move |i| (if s > 0.0 { 5.0 - 0.5 * i as f64 } else { -5.0 + 0.5 * i as f64 }, at + s * a));
                let mut l: Loop = side(1.0).chain(side(-1.0)).collect();
                l.push(l[0]);
                (rho, l)
            })
            .collect()
    }

    #[test]
    fn straight_walls_come_out_as_drawn() {
        // The middle a turn away at one radius.
        for at in [0.3, 3.1, -3.1] {
            let w = window(&rect(7.5, at, true), &[]).unwrap();
            assert!(w.left < 0.02 && turn(w.phi - at).abs() < 1e-9, "{w:?}");
            assert!((signed_area(&w.outline) - 150.0).abs() < 0.3, "{}", signed_area(&w.outline));
            assert!((w.top - 25.0).abs() < 1e-9 && (w.bottom - ((400.0f64 - 56.25).sqrt() - THROUGH_MM)).abs() < 1e-6, "{w:?}");
        }
    }

    /// Walls that point at the middle keep what the cutter cannot reach from
    /// straight above, never less than drawn.
    #[test]
    fn walls_at_the_middle_keep_a_little() {
        let w = window(&rect(7.5, 0.3, false), &[]).unwrap();
        assert!((w.left - 1.5).abs() < 0.02, "{}", w.left);
        assert!(w.outline.iter().all(|p| p.1.abs() < 6.0 + 1e-3));
    }

    /// Cut straight through beside the middle: the cutter stands along the
    /// walls, not at the window's middle.
    #[test]
    fn the_cutter_stands_along_the_walls() {
        let o: Vec<(f64, Loop)> = [20.0, 22.5, 25.0]
            .iter()
            .map(|&rho: &f64| {
                let (a, b) = ((4.0 / rho).asin(), (14.0 / rho).asin());
                (rho, vec![(-5.0, a), (5.0, a), (5.0, b), (-5.0, b), (-5.0, a)])
            })
            .collect();
        let w = window(&o, &[0.0]).unwrap();
        assert!(w.phi.abs() < 1e-9 && w.left < 0.01, "{w:?}");
        assert!(window(&o, &[]).unwrap().left > 0.5);
    }

    #[test]
    fn openings_are_matched_through_the_wall() {
        let (a, b) = (rect(5.0, 1.0, true), rect(5.0, -2.9, true));
        let sections: Vec<(f64, Vec<Loop>)> = (0..3)
            .map(|i| {
                let far: Loop = b[i].1.iter().map(|p| (p.0, p.1 + if i == 1 { TAU } else { 0.0 })).collect();
                (a[i].0, if i == 2 { vec![far, a[i].1.clone()] } else { vec![a[i].1.clone(), far] })
            })
            .collect();
        let all = openings(&sections).unwrap();
        assert_eq!(all.len(), 2);
        for o in &all {
            assert!(window(o, &[]).unwrap().left < 0.02);
        }
        let mut less = sections.clone();
        less[2].1.pop();
        assert!(openings(&less).is_none());
        // A flat over one of them on the outside.
        let mut more = sections;
        let n = more[2].1.len() - 1;
        more[2].1[n] = vec![(-20.0, 0.5), (30.0, 0.5), (30.0, 1.5), (-20.0, 1.5), (-20.0, 0.5)];
        let all = openings(&more).unwrap();
        assert!(all.iter().all(|o| window(o, &[]).is_some_and(|w| w.left < 0.02)));
    }

    #[test]
    fn too_far_round_is_no_window() {
        let wide = vec![(20.0, vec![(0.0, -1.5), (5.0, -1.5), (5.0, 1.5), (0.0, 1.5), (0.0, -1.5)]), (25.0, vec![(0.0, -1.5), (5.0, -1.5), (5.0, 1.5), (0.0, 1.5), (0.0, -1.5)])];
        assert!(window(&wide, &[]).is_none());
    }
}

use super::*;
use glam::dvec3;

fn mv(x: f64, y: f64, z: f64, rapid: bool) -> ToolpathPoint {
    ToolpathPoint::xyz(dvec3(x, y, z), if rapid { MotionType::Rapid } else { MotionType::Feed })
}

/// 40 × 30 block at the origin.
fn block() -> Vec<DVec3> {
    vec![dvec3(0.0, 0.0, 0.0), dvec3(40.0, 0.0, 0.0), dvec3(40.0, 30.0, 0.0), dvec3(0.0, 30.0, 0.0)]
}

/// Round the block with Ø6, corners square, from below left.
fn round_it(ccw: bool) -> Vec<ToolpathPoint> {
    let mut c = vec![(-3.0, -3.0), (43.0, -3.0), (43.0, 33.0), (-3.0, 33.0), (-3.0, -3.0)];
    let (start, end) = ((-9.0, -3.0), (-3.0, -9.0));
    let (start, end) = if ccw { (start, end) } else { (end, start) };
    if !ccw {
        c.reverse();
    }
    let mut p = vec![mv(-20.0, -20.0, 10.0, true), mv(start.0, start.1, 10.0, true), mv(start.0, start.1, -5.0, false)];
    p.extend(c.iter().map(|c| mv(c.0, c.1, -5.0, false)));
    p.push(mv(end.0, end.1, -5.0, false));
    p.push(mv(end.0, end.1, 10.0, true));
    p
}

#[test]
fn the_side_is_the_one_away_from_the_part() {
    for (ccw, side) in [(true, Side::Right), (false, Side::Left)] {
        let p = round_it(ccw);
        let plan = plan(&p, &block(), 3.0, 0.02).unwrap();
        assert_eq!(plan.runs, vec![Run { from: 1, to: p.len(), side }]);
    }
    // A pocket: the finished edge is outside the path.
    let edge = circle(dvec3(5.0, 5.0, 0.0), 10.0);
    let mut p = vec![mv(5.0, 5.0, 10.0, true), mv(12.0, 5.0, 10.0, true)];
    p.extend((0..=90).map(|i| (i as f64 * 4f64).to_radians()).map(|a| mv(5.0 + 7.0 * a.cos(), 5.0 + 7.0 * a.sin(), -1.0, false)));
    assert_eq!(plan(&p, &edge, 3.0, 0.0).unwrap().runs[0].side, Side::Left);
}

/// Roughing beside the edge stays uncompensated, the finishing turn does not.
#[test]
fn only_what_finishes_the_edge_is_compensated() {
    let mut p: Vec<_> = round_it(true);
    for q in p.iter_mut() {
        q.position *= dvec3(1.2, 1.2, 1.0);
        q.position -= dvec3(5.0, 5.0, 0.0);
    }
    let n = p.len();
    p.extend(round_it(true));
    let plan = plan(&p, &block(), 3.0, 0.0).unwrap();
    assert_eq!(plan.runs, vec![Run { from: n + 1, to: p.len(), side: Side::Right }]);
}

#[test]
fn a_path_that_cannot_be_shifted_is_refused() {
    let good = round_it(true);
    let ok = |p: &[ToolpathPoint], v: f64| plan(p, &block(), 3.0, v);
    assert!(ok(&good, MAX_MM).is_ok() && ok(&good, -MAX_MM).is_ok());
    assert!(ok(&good, 0.21).is_err() && ok(&good, f64::NAN).is_err());
    // Another tool, another edge, a rotary move.
    assert!(plan(&good, &block(), 2.0, 0.0).is_err() && plan(&good, &[], 3.0, 0.0).is_err());
    let mut p = good.clone();
    p[4] = p[4].clone().with_rotary(Some(1.0));
    assert!(ok(&p, 0.0).is_err());
    // No way across long enough to switch it on.
    let mut p = good.clone();
    p[0].position = p[1].position + dvec3(0.3, 0.0, 0.0);
    assert!(ok(&p, 0.0).is_err());
    assert!(ok(&good[1..], 0.0).is_err());
    // Back and forth along the edge (a ramp).
    let mut p = good.clone();
    p.insert(5, mv(20.0, -3.0, -5.0, false));
    p.insert(6, mv(43.0, -3.0, -5.0, false));
    assert!(ok(&p, 0.0).is_err());
    // A step shorter than the correction takes off it.
    let mut p = good.clone();
    p[5].position.y = 32.9;
    p.insert(6, mv(42.9, 32.9, -5.0, false));
    p.insert(7, mv(42.9, 33.0, -5.0, false));
    assert_eq!(ok(&p, 0.0).unwrap_err(), t!("cutter_comp.too_narrow", max = "0.2"));
}

/// The way in lies in line with the first cut, at the rapid's height.
#[test]
fn every_cut_gets_a_straight_way_in() {
    let mut p = round_it(true)[1..].to_vec();
    p.extend(round_it(false));
    let n = p.len();
    straight_entries(&mut p, DVec3::Z);
    // (-20, -20) has no cut below it: nothing there.
    assert_eq!(p.len(), n + 2);
    assert_eq!((p[0].position, p[0].motion), (dvec3(-11.0, -3.0, 10.0), MotionType::Rapid));
    assert_eq!(plan(&p, &block(), 3.0, 0.0).unwrap().runs.len(), 2);
}

/// Two moves along the tool at a corner: too far to look for a Fanuc or Haas;
/// straight on, or with one move only, they can.
#[test]
fn short_look_ahead_needs_the_way_straight_on() {
    let at = |turn: bool, ups: usize| {
        let mut p = vec![mv(0.0, 0.0, 5.0, true), mv(2.0, 0.0, 5.0, true)];
        p.extend((0..ups).map(|k| mv(2.0, 0.0, 4.0 - k as f64, false)));
        p.push(if turn { mv(2.0, 9.0, 4.0 - ups as f64, false) } else { mv(9.0, 0.0, 4.0 - ups as f64, false) });
        let plan = Plan { value: 0.0, runs: vec![Run { from: 1, to: p.len(), side: Side::Left }] };
        fits_short_look_ahead(&p, &plan)
    };
    assert!(at(false, 2) && at(false, 3) && at(true, 1) && at(true, 0));
    assert!(!at(true, 2) && !at(true, 3));
}

/// Fanuc, Haas: value and guard give way to notes; a value is refused.
#[test]
fn the_value_of_a_table_is_not_in_the_program() {
    let with = |v: f64| format!("G94 G40 G80\n{}G0 X1\nG41.1 D[2*#<korrektur>]\nG0 X3\nG40\nM2\n", head(v));
    let t = for_table(&with(0.0)).unwrap();
    assert!(!t.contains("#<korrektur>=") && !t.contains("o900") && t.matches("M2\n").count() == 1, "{t}");
    assert_eq!(t.matches("(MSG, ").count(), 4);
    assert!(t.is_ascii() && t.lines().all(|l| l.len() < 80), "{t}");
    assert_eq!(for_table(&with(0.01)).unwrap_err(), t!("cutter_comp.table_value"));
    assert!(for_table(&with(0.0).replace("M2\no900 endif", "o900 endif")).is_err());
    assert_eq!(for_table("G0 X1\nM2\n").unwrap(), "G0 X1\nM2\n");
}

#[test]
fn head_and_lines_come_off_again() {
    let plan = Plan { value: -0.013, runs: vec![] };
    let h = head(plan.value);
    assert!(h.is_ascii() && h.contains("#<korrektur>=-0.0130\no900 if [ABS[#<korrektur>] GT 0.2000]\n(MSG, "), "{h}");
    let text = format!("G94 G40 G80\n{h}G0 X1\nG41.1 D[2*#<korrektur>]\nG1 X2\nG40\nM2\n");
    assert_eq!(without(&text, &plan), "G94 G40 G80\nG0 X1\nG1 X2\nM2\n");
}

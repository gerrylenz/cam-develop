//! Generate `testdata/baluster.step` — a turned wooden baluster 50 × 50 × 300
//! along X: square blocks at both ends with turned (arched) shoulders, between
//! them beads, coves, a tapered waist and a ball. The whole part is a turned
//! body cut to the square.
//! Run: cargo run --release --bin gen_baluster_step

use glam::{DVec3, dvec3};
use opencascade::primitives::{Edge, Face, Shape, Wire};
use std::path::PathBuf;

const LEN: f64 = 300.0;
/// Half the width of the square.
const H: f64 = 25.0;
/// Beyond the corners of the square (25·√2 = 35.4).
const R_OUT: f64 = 40.0;
const BALL_X: f64 = 201.0;
const BALL_R: f64 = 23.0;

/// Point of the profile: position along the axis, radius.
fn p(x: f64, r: f64) -> DVec3 {
    dvec3(x, r, 0.0)
}

/// The profile as a chain of edges from point to point.
struct Profile {
    at: DVec3,
    edges: Vec<Edge>,
}

impl Profile {
    fn line(&mut self, x: f64, r: f64) {
        self.edges.push(Edge::segment(self.at, p(x, r)));
        self.at = p(x, r);
    }
    /// Arc through `via`.
    fn arc(&mut self, via: (f64, f64), to: (f64, f64)) {
        self.edges.push(Edge::arc(self.at, p(via.0, via.1), p(to.0, to.1)));
        self.at = p(to.0, to.1);
    }
    fn spline(&mut self, through: &[(f64, f64)]) {
        let pts: Vec<DVec3> = std::iter::once(self.at).chain(through.iter().map(|q| p(q.0, q.1))).collect();
        self.at = *pts.last().unwrap();
        self.edges.push(Edge::spline_from_points(pts, None));
    }
}

fn main() {
    let out = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/baluster.step");
    let ball = |x: f64| (BALL_R * BALL_R - (x - BALL_X).powi(2)).sqrt();
    let mut c = Profile { at: p(0.0, 0.0), edges: Vec::new() };
    // Upper block, its corners turned off towards the shoulder.
    c.line(0.0, R_OUT);
    c.line(40.0, R_OUT);
    c.arc((46.2, 33.0), (49.5, 24.0));
    c.line(49.5, 17.5);
    // Bead, fillet, cove.
    c.arc((56.0, 22.0), (62.5, 17.5));
    c.line(65.5, 17.5);
    c.arc((73.5, 14.0), (81.0, 18.5));
    c.line(81.0, 21.0);
    c.line(84.0, 21.0);
    // Waist: tapered, thinnest at two thirds, then a little wider again.
    c.spline(&[(100.0, 19.3), (120.0, 17.0), (142.0, 15.2), (160.0, 14.7), (181.0, 16.5)]);
    // Ring and ball (a true sphere on the axis).
    c.line(181.0, 19.0);
    c.line(186.5, 19.0);
    c.line(186.5, ball(186.5));
    c.arc((BALL_X, BALL_R), (217.0, ball(217.0)));
    c.line(217.0, 14.5);
    c.line(220.0, 14.5);
    // Cove, fillet, bead.
    c.arc((227.5, 15.6), (233.0, 19.0));
    c.line(236.5, 19.0);
    c.line(236.5, 17.5);
    c.arc((243.5, 22.2), (250.5, 17.5));
    // Lower block.
    c.line(250.5, 24.0);
    c.arc((253.8, 33.0), (260.0, R_OUT));
    c.line(LEN, R_OUT);
    c.line(LEN, 0.0);
    c.line(0.0, 0.0);
    let turned: Shape = Face::from_wire(&Wire::from_edges(&c.edges)).revolve(DVec3::ZERO, DVec3::X, None).into();
    let square = Shape::box_from_corners(dvec3(0.0, -H, -H), dvec3(LEN, H, H));
    let part = square.intersect(&turned).shape;
    part.write_step(&out).unwrap_or_else(|e| panic!("write STEP {}: {e}", out.display()));
    println!("Wrote {}  (baluster {:.0}×{:.0}×{LEN:.0} along X, {} faces)", out.display(), 2.0 * H, 2.0 * H, part.faces().count());
}

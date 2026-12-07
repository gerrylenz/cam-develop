//! Automatic geometric feature recognition (Prompt 8).

pub mod analyzer;
pub mod bosses;
pub mod chamfers;
pub mod contours;
pub mod directional;

/// Name prefix of the recognised outer contour of a part (outside it is only stock).
pub const OUTER_CONTOUR_PREFIX: &str = "Außenkontur";
pub mod edge_chain;
pub mod engravings;
pub mod gallery_tests;
pub mod graph;
pub mod holes;
pub mod planar_faces;
pub mod pockets;
pub mod slots;
pub mod through_openings;
pub mod wire_poly;

pub use analyzer::{RecognitionReport, recognize_features};

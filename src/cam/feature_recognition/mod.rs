//! Automatic geometric feature recognition (Prompt 8).

pub mod analyzer;
pub mod bosses;
pub mod chamfers;
pub mod contours;
pub mod directional;

/// Language key of the recognised outer contour's name (outside it is only
/// stock); match names with `crate::i18n::starts_with_key`.
pub const OUTER_CONTOUR_KEY: &str = "recognition.outer_contour";
pub mod edge_chain;
pub mod engravings;
pub mod wrapped;
pub mod freeform;
pub mod gallery_tests;
pub mod graph;
pub mod holes;
pub mod own_axes;
pub mod planar_faces;
pub mod pockets;
pub mod slots;
pub mod through_openings;
pub mod wire_poly;

pub use analyzer::{RecognitionReport, recognize_features};

#[cfg(test)]
mod sphere_tests;

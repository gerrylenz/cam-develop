//! CAD kernel layer (OCCT). Exact B-Rep geometry lives here — never replaced by meshes.
//!
//! # OCCT binding notes
//!
//! - Crate: `opencascade` 0.3 (`opencascade-rs` / bschwind) with feature `builtin`.
//! - CXX-Bindings: `opencascade-sys` 0.3.
//! - Static OCCT 8 (scripts/build-occt.sh, `OCCT_ROOT`).
//! - STEP: high-level `Shape::read_step` (stable). Solid-explode via `TopExp` is
//!   deferred — uncaught `Standard_OutOfRange` on many AP214/AP242 files.
//! - Exact B-Rep is stored as BREP text in [`geometry::OcctShapeHandle`] so the
//!   GUI process never keeps live `TopoDS_Shape` handles across frames.
//! - Tessellation: body (+ optional per-face) via `BRepMesh_IncrementalMesh`.
//! - Import isolation: [`import_worker`] runs OCCT in a child process so crashes
//!   cannot take down the egui/wgpu UI.
//! - Kernel trait: [`kernel::CadKernel`] (austauschbar).

pub mod arrange;
pub mod assembly;
pub mod calc_mesh;
pub mod drawing;
pub mod dxf;
#[cfg(test)]
mod edge_lines_tests;
pub mod geometry;
pub mod import_worker;
pub mod kernel;
pub mod nest_io;
pub mod occt_cyl;
pub mod step_importer;
pub mod step_io;
pub mod step_threads;
pub mod relief;
pub mod shapes;
pub mod stl;
pub mod surface_query;
pub mod tessellation;
pub mod topology;
pub mod topology_query;

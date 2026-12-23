//! wgpu rendering layer — display meshes only; never owns CAD B-Rep.

pub mod camera;
#[cfg(test)]
mod edge_render_tests;
#[cfg(test)]
mod path_render_tests;
pub mod gpu;
pub mod lighting;
pub mod material;
pub mod mesh;
pub mod picking;
pub mod renderer;

#[cfg(test)]
pub use gpu::{MeshGpuUploadPlan, plan_mesh_gpu_upload};

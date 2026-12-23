//! Independent scene graph — not tied to OCCT or wgpu.
//!
//! Phase 3: object IDs, hierarchy, local/world transforms, materials, visibility.

pub mod hierarchy;
pub mod material;
pub mod object;
pub mod object_id;
pub mod scene;
pub mod transform;

pub use hierarchy::descendants;
pub use object::ObjectKind;
#[cfg(test)]
pub use scene::Scene;

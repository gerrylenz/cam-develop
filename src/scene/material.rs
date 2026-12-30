//! Scene-level materials — independent of wgpu / OCCT.

use crate::scene::object_id::MaterialId;

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Material {
    pub id: MaterialId,
    pub name: String,
    pub albedo: [f32; 4],
    pub metallic: f32,
    pub roughness: f32,
}

impl Material {
    pub fn metal_gray(id: MaterialId) -> Self {
        Self {
            id,
            name: "MetalGray".into(),
            albedo: [0.68, 0.72, 0.78, 1.0],
            metallic: 0.85,
            roughness: 0.25,
        }
    }

    pub fn assembly_dim(id: MaterialId) -> Self {
        Self {
            id,
            name: "AssemblyDim".into(),
            albedo: [0.55, 0.58, 0.62, 1.0],
            metallic: 0.05,
            roughness: 0.70,
        }
    }

    pub fn highlight(id: MaterialId) -> Self {
        Self {
            id,
            name: "Highlight".into(),
            albedo: [0.95, 0.75, 0.20, 1.0],
            metallic: 0.1,
            roughness: 0.35,
        }
    }

    pub fn stock(id: MaterialId) -> Self {
        Self {
            id,
            name: "Stock".into(),
            albedo: [0.85, 0.80, 0.55, 1.0],
            metallic: 0.0,
            roughness: 0.85,
        }
    }

    pub fn tool(id: MaterialId) -> Self {
        Self {
            id,
            name: "Tool".into(),
            albedo: [0.20, 0.45, 0.85, 1.0],
            metallic: 0.6,
            roughness: 0.25,
        }
    }

    pub fn remaining_stock(id: MaterialId) -> Self {
        Self {
            id,
            name: "RemainingStock".into(),
            // M43: light yellow, clearly apart from the aluminium part.
            albedo: [0.98, 0.90, 0.48, 0.92],
            metallic: 0.05,
            roughness: 0.75,
        }
    }

    /// M44c: neutral white for the rest mesh while comparison colours (vertex
    /// colours) are shown.
    pub fn rest_compare(id: MaterialId) -> Self {
        Self {
            id,
            name: "RestVergleich".into(),
            albedo: [1.0, 1.0, 1.0, 1.0],
            metallic: 0.05,
            roughness: 0.75,
        }
    }

    /// M43: machined aluminium for the part (workpiece).
    pub fn aluminium(id: MaterialId) -> Self {
        Self {
            id,
            name: "Aluminium".into(),
            albedo: [0.77, 0.79, 0.82, 1.0],
            metallic: 0.35,
            roughness: 0.40,
        }
    }

    pub fn machine_table(id: MaterialId) -> Self {
        Self {
            id,
            name: t!("scene.material_table").into(),
            // Hellblau — matches `appdata/fixtures/tisch.step` COLOUR_RGB.
            albedo: [0.55, 0.72, 0.88, 1.0],
            // A little gleam; more and the table outshines the part.
            metallic: 0.28,
            roughness: 0.50,
        }
    }

    pub fn fixture(id: MaterialId) -> Self {
        Self {
            id,
            name: "Fixture".into(),
            albedo: [0.45, 0.55, 0.62, 1.0],
            metallic: 0.35,
            roughness: 0.45,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn presets_differ() {
        let a = Material::metal_gray(MaterialId(1));
        let b = Material::tool(MaterialId(2));
        assert_ne!(a.albedo, b.albedo);
    }
}

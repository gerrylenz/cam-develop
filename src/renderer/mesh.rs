use bytemuck::{Pod, Zeroable};
use glam::DVec3;

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct GpuVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    /// M44c: vertex colour, multiplied with the material albedo (white = none).
    pub color: [f32; 4],
}

impl GpuVertex {
    pub fn layout() -> wgpu::VertexBufferLayout<'static> {
        use std::mem;
        wgpu::VertexBufferLayout {
            array_stride: mem::size_of::<GpuVertex>() as wgpu::BufferAddress,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &[
                wgpu::VertexAttribute {
                    offset: 0,
                    shader_location: 0,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: 12,
                    shader_location: 1,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: 24,
                    shader_location: 2,
                    format: wgpu::VertexFormat::Float32x4,
                },
            ],
        }
    }
}

pub fn to_gpu_vertices(positions: &[DVec3], normals: &[DVec3]) -> Vec<GpuVertex> {
    to_gpu_vertices_colored(positions, normals, None)
}

/// M44c: as [`to_gpu_vertices`] with optional per-vertex colours (white when
/// absent or of the wrong length).
pub fn to_gpu_vertices_colored(
    positions: &[DVec3],
    normals: &[DVec3],
    colors: Option<&[[f32; 4]]>,
) -> Vec<GpuVertex> {
    let colors = colors.filter(|c| c.len() == positions.len());
    let n = positions.len();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let p = positions[i];
        let nor = if i < normals.len() {
            normals[i]
        } else {
            DVec3::Y
        };
        let nor = if nor.length_squared() < 1e-12 {
            DVec3::Y
        } else {
            nor.normalize()
        };
        out.push(GpuVertex {
            position: [p.x as f32, p.y as f32, p.z as f32],
            normal: [nor.x as f32, nor.y as f32, nor.z as f32],
            color: colors.map(|c| c[i]).unwrap_or([1.0; 4]),
        });
    }
    out
}

/// Build line-list indices from triangle indices (wireframe overlay).
pub fn triangle_edge_lines(indices: &[u32]) -> Vec<u32> {
    let mut lines = Vec::with_capacity(indices.len() * 2);
    for tri in indices.chunks_exact(3) {
        lines.extend_from_slice(&[tri[0], tri[1], tri[1], tri[2], tri[2], tri[0]]);
    }
    lines
}

/// M39 — one wide-line segment of a B-Rep edge (instance of the line pipeline).
#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable, PartialEq)]
pub struct LineInstance {
    pub a: [f32; 3],
    pub b: [f32; 3],
    /// [width in logical px, 1 = sharp / 0 = smooth]
    pub style: [f32; 2],
}

/// Sharp and boundary edges [logical px].
pub const SHARP_EDGE_WIDTH_PX: f32 = 1.5;
/// Tangent edges [logical px].
pub const SMOOTH_EDGE_WIDTH_PX: f32 = 1.0;

impl LineInstance {
    pub fn layout() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<LineInstance>() as wgpu::BufferAddress,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &[
                wgpu::VertexAttribute {
                    offset: 0,
                    shader_location: 0,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: 12,
                    shader_location: 1,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: 24,
                    shader_location: 2,
                    format: wgpu::VertexFormat::Float32x2,
                },
            ],
        }
    }
}

/// Segments of every drawn edge line (seams are skipped).
pub fn edge_line_instances(lines: &[crate::cad::geometry::EdgeLine]) -> Vec<LineInstance> {
    use crate::cad::geometry::EdgeLineKind;
    let mut out = Vec::new();
    for l in lines.iter().filter(|l| l.kind.is_drawn()) {
        let style = match l.kind {
            EdgeLineKind::Smooth => [SMOOTH_EDGE_WIDTH_PX, 0.0],
            _ => [SHARP_EDGE_WIDTH_PX, 1.0],
        };
        for w in l.points.windows(2) {
            if w[0].distance_squared(w[1]) < 1e-18 {
                continue;
            }
            out.push(LineInstance {
                a: [w[0].x as f32, w[0].y as f32, w[0].z as f32],
                b: [w[1].x as f32, w[1].y as f32, w[1].z as f32],
                style,
            });
        }
    }
    out
}

/// M41 — one toolpath segment for the depth-tested path pipeline.
#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable, PartialEq)]
pub struct PathInstance {
    pub a: [f32; 3],
    pub b: [f32; 3],
    /// Linear RGBA.
    pub color: [f32; 4],
    /// [width in logical px, path length at `a` [mm], segment length [mm], 0]
    pub style: [f32; 4],
}

impl PathInstance {
    pub fn layout() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<PathInstance>() as wgpu::BufferAddress,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &[
                wgpu::VertexAttribute {
                    offset: 0,
                    shader_location: 0,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: 12,
                    shader_location: 1,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: 24,
                    shader_location: 2,
                    format: wgpu::VertexFormat::Float32x4,
                },
                wgpu::VertexAttribute {
                    offset: 40,
                    shader_location: 3,
                    format: wgpu::VertexFormat::Float32x4,
                },
            ],
        }
    }
}

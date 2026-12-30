//! Offscreen wgpu renderer for the CAD viewport (depth-buffered).

use crate::cad::geometry::RenderMeshData;
use crate::renderer::camera::Camera;
use crate::renderer::camera::Projection;
use crate::renderer::mesh::{
    GpuVertex, LineInstance, PathInstance, edge_line_instances, to_gpu_vertices,
    to_gpu_vertices_colored,
    triangle_edge_lines,
};
use crate::scene::object_id::ToolpathId;
use crate::scene::object_id::MeshId;
use crate::scene::object::ObjectKind;
use crate::scene::scene::Scene;
use crate::viewport::navigation::DisplayMode;
use bytemuck::{Pod, Zeroable};
use eframe::egui;
use glam::DMat4;
use std::collections::HashMap;
use std::sync::{Arc, Mutex};

const UNIFORM_ALIGN: u64 = 256;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Uniforms {
    view_proj: [[f32; 4]; 4],
    model: [[f32; 4]; 4],
    eye_pos: [f32; 4],
    light_dir: [f32; 4],
    albedo: [f32; 4],
    params: [f32; 4],
    /// M39 wide lines: smooth edge colour.
    extra: [f32; 4],
}

struct GpuMesh {
    vertex: wgpu::Buffer,
    index: wgpu::Buffer,
    /// Absent when there are no wireframe edges (empty line index must not be a size-0 buffer).
    line_index: Option<wgpu::Buffer>,
    index_count: u32,
    line_count: u32,
    /// M39: B-Rep edge segments (instances of `pipeline_edges`); `None` → triangle wireframe.
    edge_instances: Option<wgpu::Buffer>,
    edge_instance_count: u32,
    /// Further parts of a mesh larger than one buffer may be (vertex,
    /// index, index count), drawn shaded after the first.
    parts: Vec<(wgpu::Buffer, wgpu::Buffer, u32)>,
}

/// CPU→GPU upload decision for a scene mesh (Phase 10.4).
///
/// Empty geometry is a valid scene state: no wgpu buffer of size 0 may be created.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MeshGpuUploadPlan {
    /// Skip upload / drop any existing GPU mesh for this id.
    SkipEmpty,
    /// Create vertex + index buffers; wireframe lines optional.
    Upload { index_count: u32, line_count: u32 },
}

/// Decide whether a CPU mesh may be uploaded. Independent of wgpu device.
/// The mesh in parts whose vertex and index buffers each stay within
/// `max_bytes` (triangles in order, each part's vertices renumbered);
/// `None` when it fits as it is.
fn split_for_buffers(verts: &[GpuVertex], indices: &[u32], max_bytes: u64) -> Option<Vec<(Vec<GpuVertex>, Vec<u32>)>> {
    let vb = std::mem::size_of::<GpuVertex>() as u64;
    if (verts.len() as u64) * vb <= max_bytes && (indices.len() as u64) * 4 <= max_bytes {
        return None;
    }
    // Three new vertices a triangle at most: a part of this many triangles
    // fits either way.
    let per = ((max_bytes / (3 * vb)).min(max_bytes / 12) as usize).max(1);
    let mut map = vec![u32::MAX; verts.len()];
    let mut out = Vec::new();
    for tris in indices.chunks(per * 3) {
        let (mut v, mut i) = (Vec::new(), Vec::with_capacity(tris.len()));
        for &k in tris {
            let slot = &mut map[k as usize];
            if *slot == u32::MAX {
                *slot = v.len() as u32;
                v.push(verts[k as usize]);
            }
            i.push(*slot);
        }
        for &k in tris {
            map[k as usize] = u32::MAX;
        }
        out.push((v, i));
    }
    Some(out)
}

pub fn plan_mesh_gpu_upload(
    vertex_count: usize,
    index_count: usize,
    line_count: usize,
) -> MeshGpuUploadPlan {
    if vertex_count == 0 || index_count == 0 {
        MeshGpuUploadPlan::SkipEmpty
    } else {
        MeshGpuUploadPlan::Upload {
            index_count: index_count as u32,
            line_count: line_count as u32,
        }
    }
}

/// Vertex, index and wireframe buffers of a mesh (its B-Rep edges are added
/// by the caller).
fn mesh_buffers(device: &wgpu::Device, mesh: &RenderMeshData, colors: Option<&[[f32; 4]]>) -> GpuMesh {
    use wgpu::util::DeviceExt;
    let verts = to_gpu_vertices_colored(&mesh.vertices, &mesh.normals, colors);
    // A mesh larger than one buffer may be (the live rest of a
    // 400 mm relief: 300 MB of vertices, the device takes 256 MB and
    // wgpu aborts the app) goes up in parts; no triangle wireframe.
    let max_bytes = device.limits().max_buffer_size;
    let chunks = split_for_buffers(&verts, &mesh.indices, max_bytes);
    let lines = if chunks.is_some() { Vec::new() } else { triangle_edge_lines(&mesh.indices) };
    let lines = if (lines.len() * 4) as u64 > max_bytes { Vec::new() } else { lines };
    let mut buffers: Vec<(wgpu::Buffer, wgpu::Buffer, u32)> = Vec::new();
    let whole = [(verts, mesh.indices.clone())];
    for (v, i) in chunks.as_deref().unwrap_or(&whole) {
        let vb = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("mesh-v"),
            contents: bytemuck::cast_slice(v),
            usage: wgpu::BufferUsages::VERTEX,
        });
        let ib = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("mesh-i"),
            contents: bytemuck::cast_slice(i),
            usage: wgpu::BufferUsages::INDEX,
        });
        buffers.push((vb, ib, i.len() as u32));
    }
    let mut buffers = buffers.into_iter();
    let (vertex, index, first_count) = buffers.next().expect("one part at least");
    let parts: Vec<_> = buffers.collect();
    let line_index = if lines.is_empty() {
        None
    } else {
        Some(
            device
                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("mesh-l"),
                    contents: bytemuck::cast_slice(&lines),
                    usage: wgpu::BufferUsages::INDEX,
                }),
        )
    };
    GpuMesh {
        vertex,
        index,
        line_index,
        index_count: first_count,
        line_count: lines.len() as u32,
        edge_instances: None,
        edge_instance_count: 0,
        parts,
    }
}

/// The buffers of a mesh made outside the UI thread, and the mesh they
/// belong to (by where its vertices lie).
pub struct PreparedMesh {
    of: (usize, usize, usize),
    gpu: GpuMesh,
}

impl PreparedMesh {
    fn place(mesh: &RenderMeshData) -> (usize, usize, usize) {
        (mesh.vertices.as_ptr() as usize, mesh.vertices.len(), mesh.indices.len())
    }

    fn is_of(&self, mesh: &RenderMeshData) -> bool {
        self.of == Self::place(mesh)
    }
}

/// Fills the graphics buffers of large meshes in the background: the fine
/// rest material shown while playing has millions of vertices, and the
/// picture stood still while they were handed over.
#[derive(Clone)]
pub struct MeshUploader {
    device: wgpu::Device,
    ready: Arc<Mutex<HashMap<MeshId, PreparedMesh>>>,
}

impl std::fmt::Debug for MeshUploader {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("MeshUploader")
    }
}

impl MeshUploader {
    /// The buffers of `mesh`; `None`: nothing to draw.
    pub fn prepare(&self, mesh: &RenderMeshData, colors: Option<&[[f32; 4]]>) -> Option<PreparedMesh> {
        (!mesh.vertices.is_empty() && !mesh.indices.is_empty())
            .then(|| PreparedMesh { of: PreparedMesh::place(mesh), gpu: mesh_buffers(&self.device, mesh, colors) })
    }

    /// The mesh is in the scene now: its buffers are taken at the next
    /// [`CadGpuRenderer::sync_meshes`] (and dropped there if not wanted).
    pub fn hand_over(&self, id: MeshId, mesh: PreparedMesh) {
        self.ready.lock().unwrap_or_else(|e| e.into_inner()).insert(id, mesh);
    }
}

/// M41: uploaded segments of one toolpath (rebuilt when its key changes).
struct PathGpu {
    key: u64,
    buffer: Option<wgpu::Buffer>,
    count: u32,
}

/// M41: one toolpath to draw this frame.
#[derive(Debug, Clone, Copy)]
struct PathDraw {
    id: ToolpathId,
    /// Path length [mm] up to the tool; segments before it are hidden.
    cut_mm: Option<f32>,
}

struct GridGpu {
    vertex: wgpu::Buffer,
    index: wgpu::Buffer,
    index_count: u32,
}

pub struct CadGpuRenderer {
    device: wgpu::Device,
    queue: wgpu::Queue,
    pipeline_shaded: wgpu::RenderPipeline,
    pipeline_lines: wgpu::RenderPipeline,
    /// M39: B-Rep edges as screen-space wide lines.
    pipeline_edges: wgpu::RenderPipeline,
    /// M41: toolpaths as depth-tested wide lines.
    pipeline_paths: wgpu::RenderPipeline,
    paths: HashMap<ToolpathId, PathGpu>,
    path_draws: Vec<PathDraw>,
    /// Ground grid: depth-tested so Tisch / Werkstück / Werkzeug occlude it.
    pipeline_grid: wgpu::RenderPipeline,
    bind_group_layout: wgpu::BindGroupLayout,
    uniform_buffer: wgpu::Buffer,
    bind_group: wgpu::BindGroup,
    uniform_capacity: u64,
    color_view: Option<wgpu::TextureView>,
    depth_view: Option<wgpu::TextureView>,
    /// M39: multisampled colour target, resolved into `color_view` (None at 1×).
    msaa_view: Option<wgpu::TextureView>,
    _msaa_tex: Option<wgpu::Texture>,
    /// M39: MSAA samples of every scene pipeline and target (4, or 1).
    sample_count: u32,
    _color_tex: Option<wgpu::Texture>,
    _depth_tex: Option<wgpu::Texture>,
    size: [u32; 2],
    texture_id: Option<egui::TextureId>,
    meshes: HashMap<MeshId, GpuMesh>,
    uploader: MeshUploader,
    grid: Option<GridGpu>,
    target_format: wgpu::TextureFormat,
    pub background: [f32; 4],
    /// M39: physical pixels per logical point (edge widths are logical px).
    pub line_scale: f32,
    /// Height of the ground grid in machine Z (see [`GRID_Z_UNDER_TABLE`],
    /// [`GRID_Z_ON_FLOOR`]).
    pub grid_z: f64,
    /// M39 debug: draw the triangle wireframe instead of B-Rep edges
    /// (`CAM_DEVELOP_MESH_WIREFRAME=1`).
    pub mesh_wireframe: bool,
    /// Phase 10.4 diagnostics (CPU-side counters around upload decisions).
    pub empty_uploads_skipped: u64,
    pub mesh_buffer_creates: u64,
    pub mesh_buffer_forgets: u64,
}

impl CadGpuRenderer {
    pub fn new(
        device: wgpu::Device,
        queue: wgpu::Queue,
        target_format: wgpu::TextureFormat,
    ) -> Self {
        let sample_count = msaa_sample_count(
            std::env::var("CAM_DEVELOP_MSAA").ok().as_deref(),
        );
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("cad-shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shader.wgsl").into()),
        });

        let bind_group_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("cad-bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: true,
                    min_binding_size: wgpu::BufferSize::new(std::mem::size_of::<Uniforms>() as u64),
                },
                count: None,
            }],
        });

        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("cad-pl"),
            bind_group_layouts: &[&bind_group_layout],
            push_constant_ranges: &[],
        });

        let pipeline_shaded = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("cad-shaded"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_main"),
                buffers: &[GpuVertex::layout()],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: Some(wgpu::Face::Back),
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Less,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: sample_count,
                ..Default::default()
            },
            multiview: None,
            cache: None,
        });

        let pipeline_lines = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("cad-lines"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_main"),
                buffers: &[GpuVertex::layout()],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_unlit"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::LineList,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: false,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState {
                    constant: -1,
                    slope_scale: -1.0,
                    clamp: 0.0,
                },
            }),
            multisample: wgpu::MultisampleState {
                count: sample_count,
                ..Default::default()
            },
            multiview: None,
            cache: None,
        });

        let pipeline_edges = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("cad-edges"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_line"),
                buffers: &[LineInstance::layout()],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_line"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: false,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: sample_count,
                ..Default::default()
            },
            multiview: None,
            cache: None,
        });

        let pipeline_paths = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("cad-paths"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_path"),
                buffers: &[PathInstance::layout()],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_line"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: false,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: sample_count,
                ..Default::default()
            },
            multiview: None,
            cache: None,
        });

        // Same as overlay lines, but writes depth so solid geometry drawn afterwards covers the grid.
        let pipeline_grid = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("cad-grid"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_main"),
                buffers: &[GpuVertex::layout()],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_unlit"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::LineList,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Less,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: sample_count,
                ..Default::default()
            },
            multiview: None,
            cache: None,
        });

        let uniform_capacity = 64;
        let uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("cad-uniforms"),
            size: uniform_capacity * UNIFORM_ALIGN,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("cad-bg"),
            layout: &bind_group_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &uniform_buffer,
                    offset: 0,
                    size: wgpu::BufferSize::new(std::mem::size_of::<Uniforms>() as u64),
                }),
            }],
        });

        let uploader = MeshUploader { device: device.clone(), ready: Default::default() };
        Self {
            device,
            queue,
            pipeline_shaded,
            pipeline_lines,
            pipeline_edges,
            pipeline_paths,
            paths: HashMap::new(),
            path_draws: Vec::new(),
            pipeline_grid,
            bind_group_layout,
            uniform_buffer,
            bind_group,
            uniform_capacity,
            color_view: None,
            depth_view: None,
            msaa_view: None,
            _msaa_tex: None,
            sample_count,
            _color_tex: None,
            _depth_tex: None,
            size: [0, 0],
            texture_id: None,
            meshes: HashMap::new(),
            uploader,
            grid: None,
            target_format,
            background: VIEW_BACKGROUND,
            line_scale: 1.0,
            grid_z: GRID_Z_UNDER_TABLE,
            mesh_wireframe: std::env::var("CAM_DEVELOP_MESH_WIREFRAME").is_ok_and(|v| v == "1"),
            empty_uploads_skipped: 0,
            mesh_buffer_creates: 0,
            mesh_buffer_forgets: 0,
        }
    }

    /// Rebuild the XY ground grid (slightly below Z=0 so the table top wins depth).
    fn sync_ground_grid(&mut self, camera: &Camera, aspect: f64) {
        let origin = camera.target;
        let z = self.grid_z;
        // Fixed mesh size on screen (logical px); zoom-dependent steps only
        // when the grid centre is off screen.
        let scale = (self.line_scale as f64).max(1e-3);
        let view_px = [self.size[0] as f64 / scale, self.size[1] as f64 / scale];
        let centre = glam::dvec3(origin.x, origin.y, z);
        let (step, n) = crate::renderer::camera::screen_grid(camera.view_proj(aspect), centre, view_px)
            .unwrap_or_else(|| {
                let span = (camera.view_scale() * 2.0).clamp(10.0, 500.0);
                let step = crate::viewport::overlays::nice_step(span / 5.0);
                (step, (span / step).ceil() as i32)
            });
        let span = step * n as f64;
        let mut positions: Vec<glam::DVec3> = Vec::new();
        let mut indices: Vec<u32> = Vec::new();
        let push_line = |positions: &mut Vec<glam::DVec3>,
                         indices: &mut Vec<u32>,
                         a: glam::DVec3,
                         b: glam::DVec3| {
            let i = positions.len() as u32;
            positions.push(a);
            positions.push(b);
            indices.push(i);
            indices.push(i + 1);
        };
        for i in -n..=n {
            let t = i as f64 * step;
            push_line(
                &mut positions,
                &mut indices,
                glam::dvec3(origin.x + t, origin.y - span, z),
                glam::dvec3(origin.x + t, origin.y + span, z),
            );
            push_line(
                &mut positions,
                &mut indices,
                glam::dvec3(origin.x - span, origin.y + t, z),
                glam::dvec3(origin.x + span, origin.y + t, z),
            );
        }
        let normals = vec![glam::DVec3::Z; positions.len()];
        let verts = to_gpu_vertices(&positions, &normals);
        use wgpu::util::DeviceExt;
        let vertex = self
            .device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("grid-v"),
                contents: bytemuck::cast_slice(&verts),
                usage: wgpu::BufferUsages::VERTEX,
            });
        let index = self
            .device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("grid-i"),
                contents: bytemuck::cast_slice(&indices),
                usage: wgpu::BufferUsages::INDEX,
            });
        self.grid = Some(GridGpu {
            vertex,
            index,
            index_count: indices.len() as u32,
        });
    }

    fn ensure_uniform_slots(&mut self, slots: u64) {
        if slots <= self.uniform_capacity {
            return;
        }
        let new_cap = slots.next_power_of_two().max(64);
        self.uniform_buffer = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("cad-uniforms"),
            size: new_cap * UNIFORM_ALIGN,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        self.bind_group = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("cad-bg"),
            layout: &self.bind_group_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &self.uniform_buffer,
                    offset: 0,
                    size: wgpu::BufferSize::new(std::mem::size_of::<Uniforms>() as u64),
                }),
            }],
        });
        self.uniform_capacity = new_cap;
    }

    /// For filling the buffers of large meshes outside the UI thread.
    pub fn uploader(&self) -> MeshUploader {
        self.uploader.clone()
    }

    pub fn sync_meshes(&mut self, scene: &Scene) {
        let needed: Vec<_> = scene
            .render_meshes
            .iter()
            .filter(|(_, m)| {
                m.cad_face_id
                    .is_none_or(|f| scene.highlight_faces.contains(&f) || scene.hover_faces.contains(&f))
            })
            .map(|(id, _)| *id)
            .collect();

        self.meshes.retain(|id, _| needed.contains(id));
        let mut prepared = std::mem::take(&mut *self.uploader.ready.lock().unwrap_or_else(|e| e.into_inner()));

        for id in needed {
            let Some(mesh) = scene.render_meshes.get(&id) else {
                continue;
            };
            // Line count = 2 per triangle edge; the lines themselves only for
            // a mesh being uploaded (not for every mesh at every sync).
            let plan = plan_mesh_gpu_upload(mesh.vertices.len(), mesh.indices.len(), mesh.indices.len() * 2);
            match plan {
                MeshGpuUploadPlan::SkipEmpty => {
                    // Valid empty state: drop any stale GPU resource; never create size-0 buffers.
                    if self.meshes.remove(&id).is_some() {
                        self.mesh_buffer_forgets += 1;
                    }
                    self.empty_uploads_skipped += 1;
                    continue;
                }
                MeshGpuUploadPlan::Upload { .. } => {
                    if self.meshes.contains_key(&id) {
                        continue;
                    }
                }
            }
            let ready = prepared.remove(&id).filter(|p| p.is_of(mesh));
            let mut gpu = match ready {
                Some(p) => p.gpu,
                None => mesh_buffers(&self.device, mesh, scene.mesh_colors.get(&id).map(|c| c.as_slice())),
            };
            use wgpu::util::DeviceExt;
            let edges = scene
                .edge_lines
                .get(&id)
                .map(|l| edge_line_instances(l))
                .unwrap_or_default();
            let edge_instances = if edges.is_empty() {
                None
            } else {
                Some(
                    self.device
                        .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                            label: Some("mesh-edges"),
                            contents: bytemuck::cast_slice(&edges),
                            usage: wgpu::BufferUsages::VERTEX,
                        }),
                )
            };
            gpu.edge_instances = edge_instances;
            gpu.edge_instance_count = edges.len() as u32;
            self.meshes.insert(id, gpu);
            self.mesh_buffer_creates += 1;
        }
    }

    pub fn clear_meshes(&mut self) {
        self.meshes.clear();
        self.paths.clear();
    }

    /// M41: start this frame's toolpath list (call before [`Self::push_toolpath`]).
    pub fn begin_toolpaths(&mut self) {
        self.path_draws.clear();
    }

    /// M41: draw toolpath `id` this frame. `key` identifies its content and look
    /// (segments are rebuilt by `build` only when it changes); `cut_mm` hides the
    /// travelled part up to that path length.
    pub fn push_toolpath(
        &mut self,
        id: ToolpathId,
        key: u64,
        cut_mm: Option<f64>,
        build: impl FnOnce() -> Vec<PathInstance>,
    ) {
        let stale = self.paths.get(&id).is_none_or(|p| p.key != key);
        if stale {
            let inst = build();
            use wgpu::util::DeviceExt;
            let buffer = (!inst.is_empty()).then(|| {
                self.device
                    .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                        label: Some("toolpath-lines"),
                        contents: bytemuck::cast_slice(&inst),
                        usage: wgpu::BufferUsages::VERTEX,
                    })
            });
            self.paths.insert(
                id,
                PathGpu {
                    key,
                    buffer,
                    count: inst.len() as u32,
                },
            );
        }
        self.path_draws.push(PathDraw {
            id,
            cut_mm: cut_mm.map(|c| c as f32),
        });
    }

    /// M41: finish the frame's list; buffers of paths not drawn are released.
    pub fn end_toolpaths(&mut self) {
        let keep: std::collections::HashSet<_> = self.path_draws.iter().map(|d| d.id).collect();
        self.paths.retain(|id, _| keep.contains(id));
    }

    #[cfg(test)]
    /// M41: uploaded toolpath segments (all cached paths).
    pub fn gpu_path_segment_count(&self) -> u32 {
        self.paths.values().map(|p| p.count).sum()
    }

    /// Drop a GPU mesh so the next `sync_meshes` re-uploads it (e.g. height-field updates).
    pub fn forget_mesh(&mut self, id: MeshId) {
        if self.meshes.remove(&id).is_some() {
            self.mesh_buffer_forgets += 1;
        }
    }

    #[cfg(test)]
    /// M39: uploaded B-Rep edge segments over all meshes.
    pub fn gpu_edge_segment_count(&self) -> u32 {
        self.meshes.values().map(|m| m.edge_instance_count).sum()
    }

    pub fn gpu_mesh_count(&self) -> usize {
        self.meshes.len()
    }

    fn ensure_targets_inner(
        &mut self,
        width: u32,
        height: u32,
        mut egui: Option<&mut egui_wgpu::Renderer>,
    ) {
        let width = width.max(1);
        let height = height.max(1);
        if self.size == [width, height] && self.color_view.is_some() {
            return;
        }
        self.size = [width, height];

        let color = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("cad-color"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: self.target_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                | wgpu::TextureUsages::TEXTURE_BINDING
                | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let color_view = color.create_view(&wgpu::TextureViewDescriptor::default());

        let depth = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("cad-depth"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: self.sample_count,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let depth_view = depth.create_view(&wgpu::TextureViewDescriptor::default());

        // M39: multisampled colour target, resolved into `color` each frame.
        let msaa = (self.sample_count > 1).then(|| {
            self.device.create_texture(&wgpu::TextureDescriptor {
                label: Some("cad-color-msaa"),
                size: wgpu::Extent3d {
                    width,
                    height,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: self.sample_count,
                dimension: wgpu::TextureDimension::D2,
                format: self.target_format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
            })
        });
        self.msaa_view = msaa
            .as_ref()
            .map(|t| t.create_view(&wgpu::TextureViewDescriptor::default()));
        self._msaa_tex = msaa;

        if let Some(renderer) = egui.as_mut() {
            if let Some(id) = self.texture_id.take() {
                renderer.free_texture(&id);
            }
            let id = renderer.register_native_texture(
                &self.device,
                &color_view,
                wgpu::FilterMode::Linear,
            );
            self.texture_id = Some(id);
        } else {
            self.texture_id = None;
        }

        self._color_tex = Some(color);
        self._depth_tex = Some(depth);
        self.color_view = Some(color_view);
        self.depth_view = Some(depth_view);
    }

    /// Encode one CAD render pass into the offscreen color/depth targets.
    ///
    /// Shared by the egui viewport path and the Phase 10.5 headless integration test.
    fn encode_scene_pass(
        &mut self,
        scene: &Scene,
        camera: &Camera,
        mode: DisplayMode,
        aspect: f64,
        show_grid: bool,
    ) -> u32 {
        // 3+1 simulation: the grid lies in machine coordinates (built with the
        // unturned camera, drawn with the inverse machine pose).
        let fixed_inv = camera.machine_pose.inverse();
        let spindle_moved = camera.spindle_moved();
        if show_grid {
            let mut machine_cam = camera.clone();
            machine_cam.machine_pose = DMat4::IDENTITY;
            self.sync_ground_grid(&machine_cam, aspect);
        } else {
            self.grid = None;
        }

        let view_proj = mat4_f32(camera.view_proj(aspect));
        // Eye, viewing direction and light in the part frame (identity unless
        // a turned 3+1 setup is shown); the light stays fixed to the machine.
        let eye = camera.eye_in_part();
        let ld = fixed_inv.transform_vector3(glam::dvec3(-0.4, -1.0, -0.3));
        let light = [ld.x as f32, ld.y as f32, ld.z as f32, 0.0];

        let draw_shaded = !matches!(mode, DisplayMode::Wireframe);
        let draw_edges = matches!(
            mode,
            DisplayMode::ShadedWithEdges | DisplayMode::Wireframe | DisplayMode::HiddenLineRemoval
        );

        // M44c: comparison colours on a visible rest mesh → the part shows only
        // its edges (its faces would cover the "done" colour on coincident faces).
        let compare_on = scene.visible_mesh_objects().iter().any(|o| {
            matches!(o.kind, ObjectKind::RemainingStock)
                && o.mesh_id.is_some_and(|m| scene.mesh_colors.contains_key(&m))
        });
        // (mesh, model, albedo, metallic, roughness, depth push [mm], faces)
        let mut draws: Vec<(MeshId, DMat4, [f32; 4], f32, f32, f32, bool)> = Vec::new();
        for obj in scene.visible_mesh_objects() {
            let Some(mesh_id) = obj.mesh_id else {
                continue;
            };
            let mut model = scene.shown_matrix(obj.id);
            if matches!(obj.kind, ObjectKind::MachineTable) {
                model = fixed_inv * model;
            } else if matches!(obj.kind, ObjectKind::MachineComponent) {
                model = camera.chuck_pose * model;
            } else if spindle_moved && matches!(obj.kind, ObjectKind::CuttingTool | ObjectKind::ToolHolder) {
                // The spindle does not turn with the part: the tool follows
                // its tip (part frame) but stands vertical on the machine.
                model = camera.spindle_model(model);
            }
            let wrong = scene.shown_moved.as_ref().is_some_and(|m| m.wrong && m.objects.contains(&obj.id));
            let (albedo, metallic, roughness) = if wrong {
                ([0.9, 0.12, 0.1, 1.0], 0.1, 0.45)
            } else if obj.selected {
                ([0.95, 0.75, 0.2, 1.0], 0.15, 0.35)
            } else if let Some(m) = scene.material_of(obj.id) {
                (m.albedo, m.metallic, m.roughness)
            } else {
                ([0.75, 0.78, 0.82, 1.0], 0.85, 0.25)
            };
            // M43: rest material lying on the part surface (within the push)
            // shows the part (finished); thicker rest stays in front.
            let push = if matches!(obj.kind, ObjectKind::RemainingStock) {
                REST_DEPTH_PUSH_MM
            } else {
                0.0
            };
            let faces = !(compare_on && obj.is_finished_body());
            let patches = scene.mesh_patches.get(&mesh_id).into_iter().flatten().copied();
            for id in std::iter::once(mesh_id).chain(patches).filter(|id| self.meshes.contains_key(id)) {
                draws.push((id, model, albedo, metallic, roughness, push, faces));
            }
        }

        // M50 — marked feature: its B-Rep faces in orange, pushed slightly in
        // front of the coincident part faces (thicker rest stays in front).
        // Not over comparison colours: it covers them in stripes, and orange
        // is one of them (much left standing).
        if draw_shaded && !compare_on {
            for (mesh_id, mesh) in &scene.render_meshes {
                let Some(face) = mesh.cad_face_id else {
                    continue;
                };
                let marked = scene.highlight_faces.contains(&face);
                if !(marked || scene.hover_faces.contains(&face)) || !self.meshes.contains_key(mesh_id) {
                    continue;
                }
                let Some(obj) = scene.objects.iter().find(|o| {
                    o.cad_body_id == Some(mesh.cad_body_id)
                        && o.mesh_id.is_some()
                        && scene.is_effectively_visible(o.id)
                }) else {
                    continue;
                };
                let model = scene.shown_matrix(obj.id);
                draws.push((
                    *mesh_id,
                    model,
                    if marked { FEATURE_HIGHLIGHT_RGBA } else { FEATURE_HOVER_RGBA },
                    0.1,
                    0.45,
                    FEATURE_HIGHLIGHT_PUSH_MM,
                    true,
                ));
            }
        }

        let slots_needed = (draws.len() as u64) * 2 + 2 + self.path_draws.len() as u64;
        self.ensure_uniform_slots(slots_needed);

        let Some(color_view) = self.color_view.as_ref() else {
            return 0;
        };
        let Some(depth_view) = self.depth_view.as_ref() else {
            return 0;
        };

        let mut slot = 0u64;
        let mut draw_calls = 0u32;
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("cad-enc"),
            });

        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("cad-pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: self.msaa_view.as_ref().unwrap_or(color_view),
                    resolve_target: self.msaa_view.as_ref().map(|_| color_view),
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: self.background[0] as f64,
                            g: self.background[1] as f64,
                            b: self.background[2] as f64,
                            a: self.background[3] as f64,
                        }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });

            if let Some(grid) = self.grid.as_ref() {
                let uniforms = Uniforms {
                    view_proj,
                    model: mat4_f32(fixed_inv),
                    eye_pos: [eye.x as f32, eye.y as f32, eye.z as f32, 1.0],
                    light_dir: light,
                    albedo: GRID_COLOR,
                    params: [0.0, 1.0, 0.0, 0.0],
                    extra: [0.0; 4],
                };
                let offset = slot * UNIFORM_ALIGN;
                self.queue.write_buffer(
                    &self.uniform_buffer,
                    offset,
                    bytemuck::bytes_of(&uniforms),
                );
                pass.set_bind_group(0, &self.bind_group, &[offset as u32]);
                pass.set_pipeline(&self.pipeline_grid);
                pass.set_vertex_buffer(0, grid.vertex.slice(..));
                pass.set_index_buffer(grid.index.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..grid.index_count, 0, 0..1);
                slot += 1;
                draw_calls += 1;
            }

            let fwd_m = camera.forward_in_part();
            let ortho_m = matches!(camera.projection, Projection::Orthographic);
            for (mesh_id, model, albedo, metallic, roughness, push, faces) in &draws {
                let gpu = self.meshes.get(mesh_id).unwrap();
                if gpu.index_count == 0 {
                    continue;
                }
                pass.set_vertex_buffer(0, gpu.vertex.slice(..));

                if draw_shaded && *faces {
                    let uniforms = Uniforms {
                        view_proj,
                        model: mat4_f32(*model),
                        eye_pos: [eye.x as f32, eye.y as f32, eye.z as f32, 1.0],
                        light_dir: light,
                        albedo: *albedo,
                        params: [
                            *metallic,
                            *roughness,
                            if ortho_m { 1.0 } else { 0.0 },
                            camera.near as f32,
                        ],
                        extra: [fwd_m.x as f32, fwd_m.y as f32, fwd_m.z as f32, *push],
                    };
                    let offset = slot * UNIFORM_ALIGN;
                    self.queue.write_buffer(
                        &self.uniform_buffer,
                        offset,
                        bytemuck::bytes_of(&uniforms),
                    );
                    pass.set_bind_group(0, &self.bind_group, &[offset as u32]);
                    pass.set_pipeline(&self.pipeline_shaded);
                    pass.set_index_buffer(gpu.index.slice(..), wgpu::IndexFormat::Uint32);
                    pass.draw_indexed(0..gpu.index_count, 0, 0..1);
                    for (v, i, n) in &gpu.parts {
                        pass.set_vertex_buffer(0, v.slice(..));
                        pass.set_index_buffer(i.slice(..), wgpu::IndexFormat::Uint32);
                        pass.draw_indexed(0..*n, 0, 0..1);
                        draw_calls += 1;
                    }
                    if !gpu.parts.is_empty() {
                        pass.set_vertex_buffer(0, gpu.vertex.slice(..));
                    }
                    slot += 1;
                    draw_calls += 1;
                }

                if draw_edges && !self.mesh_wireframe {
                    if let Some(edge_buf) = gpu.edge_instances.as_ref() {
                        let wire = matches!(mode, DisplayMode::Wireframe);
                        let (sharp, smooth) = edge_colors(wire, *albedo);
                        let fwd = camera.forward_in_part();
                        let ortho = matches!(camera.projection, Projection::Orthographic);
                        let scale = self.line_scale.max(0.25);
                        let uniforms = Uniforms {
                            view_proj,
                            model: mat4_f32(*model),
                            eye_pos: [eye.x as f32, eye.y as f32, eye.z as f32, 1.0],
                            light_dir: [
                                fwd.x as f32,
                                fwd.y as f32,
                                fwd.z as f32,
                                (EDGE_PULL_FRACTION * camera.ortho_height) as f32,
                            ],
                            albedo: sharp,
                            params: [
                                self.size[0] as f32 / scale,
                                self.size[1] as f32 / scale,
                                if ortho { 1.0 } else { 0.0 },
                                EDGE_PULL_FRACTION as f32,
                            ],
                            extra: smooth,
                        };
                        let offset = slot * UNIFORM_ALIGN;
                        self.queue.write_buffer(
                            &self.uniform_buffer,
                            offset,
                            bytemuck::bytes_of(&uniforms),
                        );
                        pass.set_bind_group(0, &self.bind_group, &[offset as u32]);
                        pass.set_pipeline(&self.pipeline_edges);
                        pass.set_vertex_buffer(0, edge_buf.slice(..));
                        pass.draw(0..6, 0..gpu.edge_instance_count);
                        slot += 1;
                        draw_calls += 1;
                        continue;
                    }
                }
                // Triangle wireframe: wireframe mode or the debug switch only. In the
                // edge modes a mesh without B-Rep edges (table, stock, rest, tool)
                // stays plain — its triangles are no model edges (M39).
                if draw_edges
                    && (self.mesh_wireframe || matches!(mode, DisplayMode::Wireframe))
                {
                    let Some(line_buf) = gpu.line_index.as_ref() else {
                        continue;
                    };
                    if gpu.line_count == 0 {
                        continue;
                    }
                    let edge_albedo = if matches!(mode, DisplayMode::Wireframe) {
                        *albedo
                    } else {
                        [0.05, 0.05, 0.05, 1.0]
                    };
                    let uniforms = Uniforms {
                        view_proj,
                        model: mat4_f32(*model),
                        eye_pos: [eye.x as f32, eye.y as f32, eye.z as f32, 1.0],
                        light_dir: light,
                        albedo: edge_albedo,
                        params: [1.0, 0.0, 0.0, 1.0],
                        extra: [0.0; 4],
                    };
                    let offset = slot * UNIFORM_ALIGN;
                    self.queue.write_buffer(
                        &self.uniform_buffer,
                        offset,
                        bytemuck::bytes_of(&uniforms),
                    );
                    pass.set_bind_group(0, &self.bind_group, &[offset as u32]);
                    pass.set_pipeline(&self.pipeline_lines);
                    pass.set_index_buffer(line_buf.slice(..), wgpu::IndexFormat::Uint32);
                    pass.draw_indexed(0..gpu.line_count, 0, 0..1);
                    slot += 1;
                    draw_calls += 1;
                }
            }

            // M41: toolpaths after all meshes — depth-tested, so the tool, the
            // rest material and the part hide what lies behind them.
            let fwd = camera.forward_in_part();
            let ortho = matches!(camera.projection, Projection::Orthographic);
            let scale = self.line_scale.max(0.25);
            for d in &self.path_draws {
                let Some(gpu) = self.paths.get(&d.id) else {
                    continue;
                };
                let Some(buf) = gpu.buffer.as_ref() else {
                    continue;
                };
                let uniforms = Uniforms {
                    view_proj,
                    model: mat4_f32(DMat4::IDENTITY),
                    eye_pos: [eye.x as f32, eye.y as f32, eye.z as f32, 1.0],
                    light_dir: [
                        fwd.x as f32,
                        fwd.y as f32,
                        fwd.z as f32,
                        (EDGE_PULL_FRACTION * camera.ortho_height) as f32,
                    ],
                    albedo: [1.0; 4],
                    params: [
                        self.size[0] as f32 / scale,
                        self.size[1] as f32 / scale,
                        if ortho { 1.0 } else { 0.0 },
                        EDGE_PULL_FRACTION as f32,
                    ],
                    extra: [
                        d.cut_mm.unwrap_or(0.0),
                        if d.cut_mm.is_some() { 1.0 } else { 0.0 },
                        0.0,
                        0.0,
                    ],
                };
                let offset = slot * UNIFORM_ALIGN;
                self.queue.write_buffer(
                    &self.uniform_buffer,
                    offset,
                    bytemuck::bytes_of(&uniforms),
                );
                pass.set_bind_group(0, &self.bind_group, &[offset as u32]);
                pass.set_pipeline(&self.pipeline_paths);
                pass.set_vertex_buffer(0, buf.slice(..));
                pass.draw(0..6, 0..gpu.count);
                slot += 1;
                draw_calls += 1;
            }
        }

        self.queue.submit(Some(encoder.finish()));
        draw_calls
    }

    pub fn render(
        &mut self,
        scene: &Scene,
        camera: &Camera,
        mode: DisplayMode,
        pixel_size: [u32; 2],
        aspect: f64,
        show_grid: bool,
        renderer: &mut egui_wgpu::Renderer,
    ) -> Option<egui::TextureId> {
        self.ensure_targets_inner(pixel_size[0], pixel_size[1], Some(renderer));
        let _ = self.encode_scene_pass(scene, camera, mode, aspect, show_grid);

        if let (Some(id), Some(view)) = (self.texture_id, self.color_view.as_ref()) {
            renderer.update_egui_texture_from_wgpu_texture(
                &self.device,
                view,
                wgpu::FilterMode::Linear,
                id,
            );
            Some(id)
        } else {
            None
        }
    }

    #[cfg(test)]
    /// Phase 10.5 — full CAD render pass without an egui surface / desktop window.
    ///
    /// Uses the same `encode_scene_pass` as the GUI. Does not read pixels back
    /// (no COPY_SRC on the color target); validates that sync + draw encode succeed.
    pub fn render_offscreen(
        &mut self,
        scene: &Scene,
        camera: &Camera,
        mode: DisplayMode,
        pixel_size: [u32; 2],
        aspect: f64,
        show_grid: bool,
    ) -> u32 {
        self.ensure_targets_inner(pixel_size[0], pixel_size[1], None);
        self.encode_scene_pass(scene, camera, mode, aspect, show_grid)
    }

    #[cfg(test)]
    /// M39 — headless render plus pixel read-back (RGBA8, row-major, tight).
    /// For tests and snapshots; the GUI path never reads back.
    pub fn render_offscreen_rgba(
        &mut self,
        scene: &Scene,
        camera: &Camera,
        mode: DisplayMode,
        pixel_size: [u32; 2],
    ) -> Vec<u8> {
        let [w, h] = [pixel_size[0].max(1), pixel_size[1].max(1)];
        self.ensure_targets_inner(w, h, None);
        self.encode_scene_pass(scene, camera, mode, w as f64 / h as f64, false);
        let Some(tex) = self._color_tex.as_ref() else {
            return Vec::new();
        };
        let row = w * 4;
        let padded = row.div_ceil(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT)
            * wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let buf = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("cad-readback"),
            size: (padded * h) as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut enc = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("cad-readback-enc"),
            });
        enc.copy_texture_to_buffer(
            tex.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &buf,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded),
                    rows_per_image: Some(h),
                },
            },
            wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
        );
        self.queue.submit(Some(enc.finish()));
        let slice = buf.slice(..);
        slice.map_async(wgpu::MapMode::Read, |_| {});
        let _ = self.device.poll(wgpu::Maintain::Wait);
        let data = slice.get_mapped_range();
        let mut out = Vec::with_capacity((row * h) as usize);
        for y in 0..h {
            let s = (y * padded) as usize;
            out.extend_from_slice(&data[s..s + row as usize]);
        }
        drop(data);
        buf.unmap();
        out
    }
}

/// M39: MSAA samples — 4 by default, `CAM_DEVELOP_MSAA=1` (or "off") turns it off.
/// 4× is guaranteed for renderable colour formats and Depth32Float in WebGPU.
pub fn msaa_sample_count(env: Option<&str>) -> u32 {
    match env.map(str::trim) {
        Some("1") | Some("0") | Some("off") => 1,
        _ => 4,
    }
}

/// M39: edges are pulled this fraction of the view distance (perspective) or of
/// the ortho height towards the eye, so they win the depth test on their face.
/// M43: the remaining-stock mesh is drawn this far behind its true depth
/// (display only), so rest lying on the finished part surface shows the part
/// instead of z-fighting with it. Perspective grows it to the depth precision.
pub const REST_DEPTH_PUSH_MM: f32 = 0.01;
/// M50 — colour of the marked feature's faces (orange).
pub const FEATURE_HIGHLIGHT_RGBA: [f32; 4] = [1.0, 0.45, 0.05, 1.0];
/// Colour of the feature under the pointer (lighter than the marked one).
pub const FEATURE_HOVER_RGBA: [f32; 4] = [1.0, 0.72, 0.35, 1.0];
/// M50 — depth push of the feature highlight [mm]; negative = towards the
/// eye, so it lies in front of the coincident part face.
pub const FEATURE_HIGHLIGHT_PUSH_MM: f32 = -0.03;

pub const EDGE_PULL_FRACTION: f64 = 0.002;

/// M39: (sharp, smooth) edge colours. Shaded modes: dark lines; wireframe: the
/// body colour, tangent edges dimmed.
pub fn edge_colors(wireframe: bool, albedo: [f32; 4]) -> ([f32; 4], [f32; 4]) {
    if wireframe {
        let dim = [albedo[0] * 0.6, albedo[1] * 0.6, albedo[2] * 0.6, albedo[3]];
        (albedo, dim)
    } else {
        ([0.05, 0.05, 0.06, 1.0], [0.30, 0.32, 0.36, 1.0])
    }
}

fn mat4_f32(m: DMat4) -> [[f32; 4]; 4] {
    m.as_mat4().to_cols_array_2d()
}

/// Behind the 3D view: dark slate blue, sRGB 46/52/64 (linear here).
pub const VIEW_BACKGROUND: [f32; 4] = [0.0273, 0.0343, 0.0513, 1.0];
/// Ground grid, sRGB 72/80/96: there, but quieter than the part.
const GRID_COLOR: [f32; 4] = [0.0648, 0.0802, 0.1170, 1.0];

/// Grid height with the machine table shown: just below its underside (Z 0),
/// so table, workpiece and tool sit above it and occlude it.
pub const GRID_Z_UNDER_TABLE: f64 = -0.5;
/// Grid height without a table (plasma, table switched off): the machine's
/// Z 0 plane the part stands on (0.1 mm under it, so the part's underside
/// covers the grid instead of flickering with it).
pub const GRID_Z_MACHINE_ZERO: f64 = -0.1;

#[cfg(test)]
mod split_tests {
    use super::*;

    #[test]
    fn a_mesh_over_the_buffer_limit_goes_up_in_parts_that_fit() {
        // A strip of 1000 triangles; a "device" taking 40 vertices a buffer.
        let n = 1000usize;
        let verts: Vec<GpuVertex> = (0..n + 2)
            .map(|k| GpuVertex { position: [k as f32, (k % 2) as f32, 0.0], normal: [0.0, 0.0, 1.0], color: [1.0; 4] })
            .collect();
        let indices: Vec<u32> = (0..n as u32).flat_map(|k| [k, k + 1, k + 2]).collect();
        let max = 40 * std::mem::size_of::<GpuVertex>() as u64;
        let parts = split_for_buffers(&verts, &indices, max).expect("split");
        assert!(parts.len() > 1);
        let mut tris = 0;
        for (v, i) in &parts {
            assert!((v.len() * std::mem::size_of::<GpuVertex>()) as u64 <= max);
            assert!((i.len() * 4) as u64 <= max);
            assert!(i.iter().all(|&k| (k as usize) < v.len()));
            tris += i.len() / 3;
        }
        assert_eq!(tris, n);
        // Each triangle keeps its corners.
        let (v, i) = &parts[1];
        let k0 = (parts[0].1.len() / 3) as f32;
        assert_eq!(v[i[0] as usize].position[0], k0);
        // Small enough: as it is.
        assert!(split_for_buffers(&verts, &indices, u64::MAX).is_none());
    }
}

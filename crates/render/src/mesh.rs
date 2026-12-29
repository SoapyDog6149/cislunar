//! CPU/GPU mesh helpers.

use bytemuck::{Pod, Zeroable};
use wgpu::util::DeviceExt;

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct Vertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub uv: [f32; 2],
}

impl Vertex {
    pub fn layout() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Vertex>() as wgpu::BufferAddress,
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
                    format: wgpu::VertexFormat::Float32x2,
                },
            ],
        }
    }
}

#[derive(Clone)]
pub struct GpuMesh {
    pub vertex_buffer: wgpu::Buffer,
    pub index_buffer: wgpu::Buffer,
    pub index_count: u32,
    pub index_format: wgpu::IndexFormat,
}

impl GpuMesh {
    pub fn upload(device: &wgpu::Device, vertices: &[Vertex], indices: &[u32]) -> Self {
        let vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("mesh-vertices"),
            contents: bytemuck::cast_slice(vertices),
            usage: wgpu::BufferUsages::VERTEX,
        });
        let index_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("mesh-indices"),
            contents: bytemuck::cast_slice(indices),
            usage: wgpu::BufferUsages::INDEX,
        });
        Self {
            vertex_buffer,
            index_buffer,
            index_count: indices.len() as u32,
            index_format: wgpu::IndexFormat::Uint32,
        }
    }

    /// Upload a reusable GPU mesh whose vertex buffer supports in-place `queue.write_buffer`
    /// updates without reallocating VRAM every frame (prevents DX12 heap churn on 6 GB GPUs).
    pub fn upload_updatable(device: &wgpu::Device, vertices: &[Vertex], indices: &[u32]) -> Self {
        let vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("mesh-vertices-reusable"),
            contents: bytemuck::cast_slice(vertices),
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        });
        let index_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("mesh-indices-reusable"),
            contents: bytemuck::cast_slice(indices),
            usage: wgpu::BufferUsages::INDEX,
        });
        Self {
            vertex_buffer,
            index_buffer,
            index_count: indices.len() as u32,
            index_format: wgpu::IndexFormat::Uint32,
        }
    }

    /// Update vertex positions in-place when vertex/index counts match, avoiding buffer reallocation.
    pub fn update_vertices(&self, queue: &wgpu::Queue, vertices: &[Vertex]) -> bool {
        let bytes = bytemuck::cast_slice::<Vertex, u8>(vertices);
        if bytes.len() as u64 == self.vertex_buffer.size() {
            queue.write_buffer(&self.vertex_buffer, 0, bytes);
            true
        } else {
            false
        }
    }
}

#[derive(Clone)]
pub struct CpuMesh {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    /// Material key: lander atlas name or "nasa_lunar".
    pub material: String,
}

/// Axis-aligned ground plane in XZ, Y = y, centered at origin. UV covers [0,1].
pub fn ground_plane(half_extent: f32, y: f32) -> CpuMesh {
    let h = half_extent;
    let n = [0.0_f32, 1.0, 0.0];
    let vertices = vec![
        Vertex { position: [-h, y, -h], normal: n, uv: [0.0, 0.0] },
        Vertex { position: [h, y, -h], normal: n, uv: [1.0, 0.0] },
        Vertex { position: [h, y, h], normal: n, uv: [1.0, 1.0] },
        Vertex { position: [-h, y, h], normal: n, uv: [0.0, 1.0] },
    ];
    let indices = vec![0, 2, 1, 0, 3, 2];
    CpuMesh {
        vertices,
        indices,
        material: "nasa_lunar".into(),
    }
}

// Copyright 2026 Dimensional Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! Per pixel depth along the optical axis and the body shown, drawn with the camera renderer's projection.

use glam::{Mat3, Mat4, Vec3};
use wgpu::util::DeviceExt;

use crate::scene::{Scene, Vertex};

const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
const OUT: wgpu::TextureFormat = wgpu::TextureFormat::Rg32Float;

const SHADER: &str = r#"
struct Frame { view_proj: mat4x4<f32>, eye: vec4<f32>, forward: vec4<f32> };
@group(0) @binding(0) var<uniform> frame: Frame;
@group(1) @binding(0) var<uniform> id: vec4<f32>;

struct VOut { @builtin(position) clip: vec4<f32>, @location(0) world: vec3<f32> };

@vertex fn vs(@location(0) position: vec3<f32>) -> VOut {
    var o: VOut;
    o.clip = frame.view_proj * vec4<f32>(position, 1.0);
    o.world = position;
    return o;
}

@fragment fn fs(v: VOut) -> @location(0) vec2<f32> {
    return vec2<f32>(dot(v.world - frame.eye.xyz, frame.forward.xyz), id.x);
}
"#;

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct FrameUniform {
    view_proj: [[f32; 4]; 4],
    eye: [f32; 4],
    forward: [f32; 4],
}

struct Draw {
    buffer: wgpu::Buffer,
    count: u32,
    offset: u32,
}

/// Per pixel the depth along the optical axis (m, 0 = nothing) and its part's body + 1 (0 = the world's own or nothing).
pub struct Probe {
    device: wgpu::Device,
    queue: wgpu::Queue,
    width: u32,
    height: u32,
    fovy: f32,
    near: f32,
    frame_buffer: wgpu::Buffer,
    frame_bind: wgpu::BindGroup,
    ids_bind: wgpu::BindGroup,
    pipeline: wgpu::RenderPipeline,
    draws: Vec<Draw>,
    out: wgpu::Texture,
    out_view: wgpu::TextureView,
    depth: wgpu::TextureView,
    readback: wgpu::Buffer,
    row: u32,
}

impl Probe {
    /// Every part of `scene` drawn opaque (parts with no opacity left out, as the camera leaves them out).
    pub fn new(
        scene: &Scene,
        width: u32,
        height: u32,
        fovy: f32,
        near: f32,
    ) -> Result<Probe, String> {
        let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor {
            backends: wgpu::Backends::from_env().unwrap_or(wgpu::Backends::PRIMARY),
            ..Default::default()
        });
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            force_fallback_adapter: false,
            compatible_surface: None,
        }))
        .map_err(|e| format!("no GPU adapter: {e}"))?;
        let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
            label: Some("probe"),
            required_limits: adapter.limits(),
            ..Default::default()
        }))
        .map_err(|e| e.to_string())?;
        let align = device.limits().min_uniform_buffer_offset_alignment.max(16);
        let shown: Vec<_> = scene
            .parts
            .iter()
            .filter(|p| {
                !p.vertices.is_empty()
                    && scene
                        .materials
                        .get(p.material)
                        .is_none_or(|m| m.opacity > 0.0)
            })
            .collect();
        let mut ids = vec![0u8; align as usize * shown.len().max(1)];
        let mut draws = Vec::new();
        for (index, part) in shown.iter().enumerate() {
            let id = part.body.map_or(0.0, |b| b as f32 + 1.0);
            let at = index * align as usize;
            ids[at..at + 4].copy_from_slice(&id.to_le_bytes());
            let positions: Vec<[f32; 3]> =
                part.vertices.iter().map(|v: &Vertex| v.position).collect();
            draws.push(Draw {
                buffer: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("probe part"),
                    contents: bytemuck::cast_slice(&positions),
                    usage: wgpu::BufferUsages::VERTEX,
                }),
                count: positions.len() as u32,
                offset: (index * align as usize) as u32,
            });
        }
        let ids_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("probe ids"),
            contents: &ids,
            usage: wgpu::BufferUsages::UNIFORM,
        });
        let frame_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("probe frame"),
            size: std::mem::size_of::<FrameUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let uniform = |binding: u32, dynamic: bool, size: Option<u64>| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Uniform,
                has_dynamic_offset: dynamic,
                min_binding_size: size.and_then(wgpu::BufferSize::new),
            },
            count: None,
        };
        let frame_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("probe frame"),
            entries: &[uniform(0, false, None)],
        });
        let ids_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("probe ids"),
            entries: &[uniform(0, true, Some(16))],
        });
        let frame_bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("probe frame"),
            layout: &frame_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: frame_buffer.as_entire_binding(),
            }],
        });
        let ids_bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("probe ids"),
            layout: &ids_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &ids_buffer,
                    offset: 0,
                    size: wgpu::BufferSize::new(16),
                }),
            }],
        });
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("probe"),
            source: wgpu::ShaderSource::Wgsl(SHADER.into()),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("probe"),
            bind_group_layouts: &[&frame_layout, &ids_layout],
            push_constant_ranges: &[],
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("probe"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<[f32; 3]>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &wgpu::vertex_attr_array![0 => Float32x3],
                }],
            },
            primitive: wgpu::PrimitiveState {
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Greater,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: OUT,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview: None,
            cache: None,
        });
        let size = wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        };
        let target = |format, usage| {
            device.create_texture(&wgpu::TextureDescriptor {
                label: Some("probe target"),
                size,
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage,
                view_formats: &[],
            })
        };
        let out = target(
            OUT,
            wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        );
        let out_view = out.create_view(&Default::default());
        let depth =
            target(DEPTH, wgpu::TextureUsages::RENDER_ATTACHMENT).create_view(&Default::default());
        let row = (width * 8).div_ceil(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT)
            * wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let readback = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("probe readback"),
            size: u64::from(row) * u64::from(height),
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Ok(Probe {
            device,
            queue,
            width,
            height,
            fovy,
            near,
            frame_buffer,
            frame_bind,
            ids_bind,
            pipeline,
            draws,
            out,
            out_view,
            depth,
            readback,
            row,
        })
    }

    /// Depth and body per pixel (rows top down) from `eye` with optical axes `optical` (x right, y down, z forward).
    pub fn render(&mut self, eye: Vec3, optical: Mat3) -> Result<(Vec<f32>, Vec<u32>), String> {
        let camera = Mat4::from_cols(
            optical.x_axis.extend(0.0),
            (-optical.y_axis).extend(0.0),
            (-optical.z_axis).extend(0.0),
            eye.extend(1.0),
        );
        let projection = Mat4::perspective_infinite_reverse_rh(
            self.fovy.to_radians(),
            self.width as f32 / self.height as f32,
            self.near,
        );
        let frame = FrameUniform {
            view_proj: (projection * camera.inverse()).to_cols_array_2d(),
            eye: eye.extend(1.0).to_array(),
            forward: optical.z_axis.extend(0.0).to_array(),
        };
        self.queue
            .write_buffer(&self.frame_buffer, 0, bytemuck::bytes_of(&frame));
        let mut encoder = self.device.create_command_encoder(&Default::default());
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("probe"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.out_view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.depth,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(0.0),
                        store: wgpu::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, &self.frame_bind, &[]);
            for draw in &self.draws {
                pass.set_bind_group(1, &self.ids_bind, &[draw.offset]);
                pass.set_vertex_buffer(0, draw.buffer.slice(..));
                pass.draw(0..draw.count, 0..1);
            }
        }
        encoder.copy_texture_to_buffer(
            self.out.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &self.readback,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(self.row),
                    rows_per_image: Some(self.height),
                },
            },
            wgpu::Extent3d {
                width: self.width,
                height: self.height,
                depth_or_array_layers: 1,
            },
        );
        self.queue.submit([encoder.finish()]);
        let slice = self.readback.slice(..);
        slice.map_async(wgpu::MapMode::Read, |_| {});
        self.device
            .poll(wgpu::PollType::Wait)
            .map_err(|e| e.to_string())?;
        let count = (self.width * self.height) as usize;
        let (mut depth, mut body) = (Vec::with_capacity(count), Vec::with_capacity(count));
        {
            let data = slice.get_mapped_range();
            for line in data
                .chunks_exact(self.row as usize)
                .take(self.height as usize)
            {
                for [d0, d1, d2, d3, b0, b1, b2, b3] in
                    line.as_chunks::<8>().0.iter().take(self.width as usize)
                {
                    let d = f32::from_le_bytes([*d0, *d1, *d2, *d3]);
                    let b = f32::from_le_bytes([*b0, *b1, *b2, *b3]);
                    depth.push(d);
                    body.push(b.round() as u32);
                }
            }
        }
        self.readback.unmap();
        Ok((depth, body))
    }
}

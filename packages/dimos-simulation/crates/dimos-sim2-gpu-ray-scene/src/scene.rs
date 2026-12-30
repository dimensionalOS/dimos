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

//! A ray scene on the GPU: the static triangles and each moving body's in acceleration structures built once, planes and rounded geoms tested analytically, and a lidar's whole sweep cast, noised and packed in one submission.

use std::iter;
use std::mem::{offset_of, size_of};
use std::sync::{Arc, Mutex};

use wgpu::util::DeviceExt;

pub type Vec3 = [f64; 3];
/// A world rotation as MuJoCo's xmat holds it: row major, columns the frame's axes.
pub type Mat3 = [f64; 9];

/// What the GPU work is tuned by (no tuning constant lives in the code).
#[derive(Clone, Debug)]
pub struct Options {
    /// Threads a compute workgroup; a power of two.
    pub workgroup_size: u32,
    /// Prefer the discrete GPU ("high-performance") or the integrated one ("low-power").
    pub high_performance: bool,
}

/// A mesh: its vertices and its triangles' vertex indices.
pub type Triangles = (Vec<[f32; 3]>, Vec<[u32; 3]>);

/// The triangles, planes and rounded geoms a scene holds, as the Embree scene (sim2_ray_scene.Scene) takes them.
pub struct SceneDescription {
    /// Static triangles in the world frame.
    pub fixed: Option<Triangles>,
    /// Each moving body's triangles in its own frame.
    pub bodies: Vec<Triangles>,
    /// Each plane's half sizes (0 is unbounded).
    pub planes: Vec<Vec3>,
    /// Each rounded geom's mjtGeom type, MuJoCo size and bounding radius.
    pub rounded: Vec<(u32, Vec3, f64)>,
}

/// Where the scene's moving parts are: each body's, plane's and rounded geom's world position and rotation, in order.
#[derive(Clone, Debug, PartialEq)]
pub struct Poses {
    pub body_pos: Vec<Vec3>,
    pub body_mat: Vec<Mat3>,
    pub plane_pos: Vec<Vec3>,
    pub plane_mat: Vec<Mat3>,
    pub rounded_pos: Vec<Vec3>,
    pub rounded_mat: Vec<Mat3>,
}

/// SimLidar's ReturnModel: range limits, range noise and grazing dropout.
#[derive(Clone, Debug)]
pub struct Returns {
    pub blind_range: f64,
    pub max_range: f64,
    pub noise_floor_m: f64,
    pub noise_per_m: f64,
    pub incidence_exponent: f64,
    /// The grazing incidence cosine below which the range noise stops growing.
    pub min_cos_incidence: f64,
    /// The chance of a return at each incidence (degrees), linear between them.
    pub incidence_deg: Vec<f64>,
    pub incidence_p_return: Vec<f64>,
}

/// One sweep: its kept steps, each step's pose bucket and offset, each bucket's sensor pose and scene poses.
pub struct Sweep<'a> {
    /// Each kept step's global index; its rays are the pattern's rows (step mod steps a turn) * beams + beam.
    pub steps: &'a [u64],
    pub offsets_ns: &'a [u32],
    pub buckets: &'a [u32],
    /// Each bucket's sensor position and rotation, and the scene's poses then.
    pub sensor_pos: &'a [Vec3],
    pub sensor_mat: &'a [Mat3],
    pub poses: &'a [Poses],
    /// The sweep's random stream: a seed, an epoch, a stamp.
    pub seed: [u64; 3],
    /// Extra range noise (sim2's range_std) and the published range limits.
    pub range_std: f64,
    pub min_range: f64,
    pub max_range: f64,
}

/// One point as the shader writes it (cast.wgsl's Point) and PointCloud2 carries it.
#[repr(C)]
#[derive(Clone, Copy, Debug, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Point {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
    /// Nanoseconds from the sweep's start.
    pub offset_time: u32,
    /// The tag (low byte), then the line (next byte), then 2 bytes pad.
    pub tag_line: u32,
}

/// A sweep's points, packed as PointCloud2's data: a Point each.
pub const POINT_STEP: usize = size_of::<Point>();

/// PointCloud2's fields of a packed Point: name, byte offset and PointField datatype.
pub const POINT_FIELDS: [(&str, usize, &str); 7] = [
    ("x", offset_of!(Point, x), "FLOAT32"),
    ("y", offset_of!(Point, y), "FLOAT32"),
    ("z", offset_of!(Point, z), "FLOAT32"),
    ("intensity", offset_of!(Point, intensity), "FLOAT32"),
    ("offset_time", offset_of!(Point, offset_time), "UINT32"),
    ("tag", offset_of!(Point, tag_line), "UINT8"),
    ("line", offset_of!(Point, tag_line) + 1, "UINT8"),
];

/// A u32 buffer slot's bytes (kept flags, block sums, the point count).
const U32_BYTES: u64 = size_of::<u32>() as u64;
/// An instance's visibility mask: every ray's cull mask hits it.
const ALL_RAYS_MASK: u8 = u8::MAX;
/// Where the points start in a sweep's readback: after the count, at the next offset a copy may start at.
const POINTS_AT: u64 = U32_BYTES.next_multiple_of(wgpu::COPY_BUFFER_ALIGNMENT);

const SHADER: &str = include_str!("cast.wgsl");
/// The shader's bindings, in its order (cast.wgsl's `@binding` numbers).
#[derive(Clone, Copy)]
#[repr(u32)]
enum Binding {
    Params,
    Tlas,
    Vertices,
    Indices,
    Meshes,
    Shapes,
    Poses,
    Directions,
    Hits,
    Pattern,
    Steps,
    Knots,
    Scratch,
    Kept,
    BlockSums,
    Points,
    PointCount,
}

/// The shader's Params, field for field.
#[repr(C)]
#[derive(Clone, Copy, Default, bytemuck::Pod, bytemuck::Zeroable)]
struct Params {
    first_ray: u32,
    ray_count: u32,
    total_rays: u32,
    shape_count: u32,
    has_triangles: u32,
    beams: u32,
    seed_a: u32,
    seed_b: u32,
    seed_c: u32,
    has_returns: u32,
    knot_count: u32,
    _pad: u32,
    reach: f32,
    blind_range: f32,
    model_max_range: f32,
    noise_floor_m: f32,
    noise_per_m: f32,
    incidence_exponent: f32,
    range_std: f32,
    min_range: f32,
    max_range: f32,
    min_cos_incidence: f32,
    _pad2: [f32; 2],
}

/// The shader's Shape.
#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Shape {
    kind: u32,
    _pad: [u32; 3],
    size_radius: [f32; 4],
}

/// The smallest buffer made: a binding needs a nonzero size holding one of its array's elements, the largest a Shape.
const MIN_BUFFER_BYTES: u64 = size_of::<Shape>() as u64;

/// The shader's Step.
#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Step {
    row: u32,
    bucket: u32,
    offset_ns: u32,
    _pad: u32,
}

const PLANE_KIND: u32 = 0;
/// The mjtGeom types the shader casts analytically besides planes.
const ROUNDED_KINDS: [u32; 4] = [2, 3, 4, 5];

#[derive(Debug)]
pub struct Error(pub String);

impl std::fmt::Display for Error {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

fn error(message: impl Into<String>) -> Error {
    Error(message.into())
}

/// Maps `slice` for reading once the GPU has finished with it.
fn map_for_read(device: &wgpu::Device, slice: wgpu::BufferSlice<'_>) -> Result<(), Error> {
    let mapped = Arc::new(Mutex::new(None));
    let slot = Arc::clone(&mapped);
    slice.map_async(wgpu::MapMode::Read, move |result| {
        *slot.lock().expect("readback slot") = Some(result);
    });
    device
        .poll(wgpu::PollType::wait_indefinitely())
        .map_err(|reason| error(format!("the GPU did not finish: {reason}")))?;
    let result = mapped.lock().expect("readback slot").take();
    result
        .ok_or_else(|| error("the readback was not mapped"))?
        .map_err(|reason| error(format!("the readback failed: {reason}")))
}

/// A buffer the shader reads, never empty (a binding needs a nonzero size).
fn storage(
    device: &wgpu::Device,
    label: &str,
    bytes: &[u8],
    usage: wgpu::BufferUsages,
) -> wgpu::Buffer {
    let padded;
    let contents = if bytes.is_empty() {
        padded = [0u8; MIN_BUFFER_BYTES as usize];
        &padded[..]
    } else {
        bytes
    };
    device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some(label),
        contents,
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST | usage,
    })
}

fn empty(device: &wgpu::Device, label: &str, size: u64, usage: wgpu::BufferUsages) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size: size.max(MIN_BUFFER_BYTES),
        usage,
        mapped_at_creation: false,
    })
}

/// A rigid pose as a TLAS instance's 3x4 row-major transform.
fn transform(pos: Vec3, mat: &Mat3) -> [f32; 12] {
    [
        mat[0], mat[1], mat[2], pos[0], mat[3], mat[4], mat[5], pos[1], mat[6], mat[7], mat[8],
        pos[2],
    ]
    .map(|value| value as f32)
}

fn pose_floats(out: &mut Vec<f32>, pos: Vec3, mat: &Mat3) {
    out.extend(pos.iter().chain(mat.iter()).map(|&value| value as f32));
}

struct Mesh {
    blas: wgpu::Blas,
}

/// A buffer grown to fit what is written into it.
struct Growing {
    buffer: wgpu::Buffer,
    label: &'static str,
    usage: wgpu::BufferUsages,
}

impl Growing {
    fn new(device: &wgpu::Device, label: &'static str, usage: wgpu::BufferUsages) -> Growing {
        Growing {
            buffer: empty(device, label, 0, usage),
            label,
            usage,
        }
    }

    /// Room for `size` bytes, a new buffer when it has less.
    fn fit(&mut self, device: &wgpu::Device, size: u64) -> &wgpu::Buffer {
        if self.buffer.size() < size {
            self.buffer = empty(device, self.label, size.next_power_of_two(), self.usage);
        }
        &self.buffer
    }

    fn write(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, bytes: &[u8]) -> &wgpu::Buffer {
        self.fit(device, bytes.len() as u64);
        if !bytes.is_empty() {
            queue.write_buffer(&self.buffer, 0, bytes);
        }
        &self.buffer
    }
}

pub struct Scene {
    device: wgpu::Device,
    queue: wgpu::Queue,
    workgroup: u32,
    meshes: Vec<Mesh>,
    has_fixed: bool,
    vertices: wgpu::Buffer,
    indices: wgpu::Buffer,
    mesh_offsets: wgpu::Buffer,
    shapes: wgpu::Buffer,
    plane_count: usize,
    rounded_count: usize,
    /// One TLAS per pose bucket of a sweep (all buckets share the first when no body moves).
    tlases: Vec<wgpu::Tlas>,
    /// The body poses each TLAS was last built with.
    tlas_poses: Vec<Option<Vec<[f32; 12]>>>,
    cast_pipeline: wgpu::ComputePipeline,
    sweep_pipeline: wgpu::ComputePipeline,
    count_pipeline: wgpu::ComputePipeline,
    scan_pipeline: wgpu::ComputePipeline,
    scatter_pipeline: wgpu::ComputePipeline,
    // Per call buffers, kept between calls.
    poses: Growing,
    directions: Growing,
    hits: Growing,
    steps: Growing,
    scratch: Growing,
    kept: Growing,
    block_sums: Growing,
    points: Growing,
    point_count: Growing,
    readback: Growing,
    params: Growing,
}

/// The adapter and device, with ray queries.
fn open(options: &Options) -> Result<(wgpu::Device, wgpu::Queue), Error> {
    let instance =
        wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle_from_env());
    let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
        power_preference: if options.high_performance {
            wgpu::PowerPreference::HighPerformance
        } else {
            wgpu::PowerPreference::LowPower
        },
        force_fallback_adapter: false,
        compatible_surface: None,
        ..Default::default()
    }))
    .map_err(|reason| error(format!("no GPU adapter: {reason}")))?;
    let features = wgpu::Features::EXPERIMENTAL_RAY_QUERY;
    if !adapter.features().contains(features) {
        return Err(error(format!(
            "the GPU {:?} has no ray queries (wgpu's EXPERIMENTAL_RAY_QUERY)",
            adapter.get_info().name
        )));
    }
    let limits = adapter.limits();
    if !options.workgroup_size.is_power_of_two() {
        return Err(error("the workgroup size must be a power of two"));
    }
    // A workgroup smaller than one subgroup leaves lanes idle; larger than the device allows does not compile.
    let fewest = adapter.get_info().subgroup_min_size;
    let most = limits
        .max_compute_invocations_per_workgroup
        .min(limits.max_compute_workgroup_size_x);
    if !(fewest..=most).contains(&options.workgroup_size) {
        return Err(error(format!(
                "the workgroup size must be from this GPU's subgroup size {fewest} to its workgroup limit {most}, not {}",
                options.workgroup_size
            )));
    }
    pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
        label: Some("sim2 gpu ray scene"),
        required_features: features,
        required_limits: limits,
        // SAFETY: ray queries are an experimental wgpu feature; the shader only uses them as the docs describe.
        experimental_features: unsafe { wgpu::ExperimentalFeatures::enabled() },
        memory_hints: wgpu::MemoryHints::Performance,
        ..Default::default()
    }))
    .map_err(|reason| error(format!("no GPU device: {reason}")))
}

/// The adapter's name and backend, for logs.
pub fn adapter_info(options: &Options) -> Result<String, Error> {
    let (device, _) = open(options)?;
    let info = device.adapter_info();
    // Software Vulkan has ray queries but accelerates nothing, so auto skips it (lidar_backend="gpu" still takes it, as parity tests do).
    if info.device_type == wgpu::DeviceType::Cpu {
        return Err(error(format!("{} is a software adapter", info.name)));
    }
    Ok(format!("{} ({:?})", info.name, info.backend))
}

impl Scene {
    pub fn new(description: &SceneDescription, options: &Options) -> Result<Scene, Error> {
        let (device, queue) = open(options)?;
        let limits = device.limits();
        // Every mesh's vertices and indices in one buffer each, the static mesh first.
        let all: Vec<&Triangles> = description
            .fixed
            .iter()
            .chain(&description.bodies)
            .collect();
        let mut vertex_floats: Vec<f32> = Vec::new();
        let mut index_words: Vec<u32> = Vec::new();
        let mut offsets: Vec<[u32; 2]> = Vec::new();
        for (vertices, faces) in &all {
            if faces
                .iter()
                .flatten()
                .any(|&vertex| vertex as usize >= vertices.len())
            {
                return Err(error("a face names a vertex the mesh does not have"));
            }
            if faces.len() as u64 > limits.max_blas_primitive_count as u64 {
                return Err(error(format!(
                    "a mesh of {} triangles is more than the GPU's {} a BLAS",
                    faces.len(),
                    limits.max_blas_primitive_count
                )));
            }
            offsets.push([(vertex_floats.len() / 3) as u32, index_words.len() as u32]);
            vertex_floats.extend(vertices.iter().flatten());
            index_words.extend(faces.iter().flatten());
        }
        let blas_input = wgpu::BufferUsages::BLAS_INPUT;
        let vertices = storage(
            &device,
            "vertices",
            bytemuck::cast_slice(&vertex_floats),
            blas_input,
        );
        let indices = storage(
            &device,
            "indices",
            bytemuck::cast_slice(&index_words),
            blas_input,
        );
        let mesh_offsets = storage(
            &device,
            "meshes",
            bytemuck::cast_slice(&offsets),
            wgpu::BufferUsages::empty(),
        );
        let mut sizes = Vec::new();
        let mut meshes = Vec::new();
        for (vertices, faces) in &all {
            let size = wgpu::BlasTriangleGeometrySizeDescriptor {
                vertex_format: wgpu::VertexFormat::Float32x3,
                vertex_count: vertices.len() as u32,
                index_format: Some(wgpu::IndexFormat::Uint32),
                index_count: Some(faces.as_flattened().len() as u32),
                flags: wgpu::AccelerationStructureGeometryFlags::OPAQUE,
            };
            let blas = device.create_blas(
                &wgpu::CreateBlasDescriptor {
                    label: Some("mesh"),
                    flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE,
                    update_mode: wgpu::AccelerationStructureUpdateMode::Build,
                },
                wgpu::BlasGeometrySizeDescriptors::Triangles {
                    descriptors: vec![size.clone()],
                },
            );
            sizes.push(size);
            meshes.push(Mesh { blas });
        }
        let geometries: Vec<wgpu::BlasBuildEntry> = meshes
            .iter()
            .zip(&sizes)
            .zip(&offsets)
            .map(|((mesh, size), offset)| wgpu::BlasBuildEntry {
                blas: &mesh.blas,
                geometry: wgpu::BlasGeometries::TriangleGeometries(vec![
                    wgpu::BlasTriangleGeometry {
                        size,
                        vertex_buffer: &vertices,
                        first_vertex: offset[0],
                        vertex_stride: size_of::<[f32; 3]>() as u64,
                        index_buffer: Some(&indices),
                        first_index: Some(offset[1]),
                        transform_buffer: None,
                        transform_buffer_offset: None,
                    },
                ]),
            })
            .collect();
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("blas"),
        });
        encoder.build_acceleration_structures(geometries.iter(), iter::empty());
        // A TLAS names its BLASes only through its instances, which no backend orders a later submission after (wgpu's Metal acceleration-structure barrier is a no-op), so the BLASes are finished before any TLAS is built on them.
        let submission = queue.submit(Some(encoder.finish()));
        device
            .poll(wgpu::PollType::Wait {
                submission_index: submission,
                timeout: None,
            })
            .map_err(|reason| error(format!("the GPU did not build the meshes: {reason}")))?;

        let mut shapes: Vec<Shape> = Vec::new();
        for size in &description.planes {
            shapes.push(Shape {
                kind: PLANE_KIND,
                _pad: [0; 3],
                size_radius: [size[0] as f32, size[1] as f32, size[2] as f32, 0.0],
            });
        }
        for (kind, size, radius) in &description.rounded {
            if !ROUNDED_KINDS.contains(kind) {
                return Err(error(format!(
                    "mjtGeom {kind} is not a sphere, capsule, ellipsoid or cylinder"
                )));
            }
            shapes.push(Shape {
                kind: *kind,
                _pad: [0; 3],
                size_radius: [
                    size[0] as f32,
                    size[1] as f32,
                    size[2] as f32,
                    *radius as f32,
                ],
            });
        }
        let shapes_buffer = storage(
            &device,
            "shapes",
            bytemuck::cast_slice(&shapes),
            wgpu::BufferUsages::empty(),
        );

        let source = SHADER.replace("WORKGROUP", &options.workgroup_size.to_string());
        let scope = device.push_error_scope(wgpu::ErrorFilter::Validation);
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("cast.wgsl"),
            source: wgpu::ShaderSource::Wgsl(source.into()),
        });
        if pollster::block_on(scope.pop()).is_some() {
            let info = pollster::block_on(module.get_compilation_info());
            let messages: Vec<String> = info
                .messages
                .iter()
                .map(|message| format!("{:?} {:?}", message.message, message.location))
                .collect();
            return Err(error(format!(
                "cast.wgsl does not compile: {}",
                messages.join("; ")
            )));
        }
        let pipeline = |entry: &str| {
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(entry),
                layout: None,
                module: &module,
                entry_point: Some(entry),
                compilation_options: Default::default(),
                cache: None,
            })
        };
        let storage_rw = wgpu::BufferUsages::STORAGE
            | wgpu::BufferUsages::COPY_DST
            | wgpu::BufferUsages::COPY_SRC;
        let scene = Scene {
            cast_pipeline: pipeline("cast_rays"),
            sweep_pipeline: pipeline("sweep"),
            count_pipeline: pipeline("count_blocks"),
            scan_pipeline: pipeline("scan_blocks"),
            scatter_pipeline: pipeline("scatter"),
            poses: Growing::new(&device, "poses", storage_rw),
            directions: Growing::new(&device, "directions", storage_rw),
            hits: Growing::new(&device, "hits", storage_rw),
            steps: Growing::new(&device, "steps", storage_rw),
            scratch: Growing::new(&device, "scratch", storage_rw),
            kept: Growing::new(&device, "kept", storage_rw),
            block_sums: Growing::new(&device, "block sums", storage_rw),
            points: Growing::new(&device, "points", storage_rw),
            point_count: Growing::new(&device, "point count", storage_rw),
            readback: Growing::new(
                &device,
                "readback",
                wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            ),
            params: Growing::new(
                &device,
                "params",
                wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            ),
            workgroup: options.workgroup_size,
            has_fixed: description.fixed.is_some(),
            meshes,
            vertices,
            indices,
            mesh_offsets,
            shapes: shapes_buffer,
            plane_count: description.planes.len(),
            rounded_count: description.rounded.len(),
            tlases: Vec::new(),
            tlas_poses: Vec::new(),
            device,
            queue,
        };
        Ok(scene)
    }

    pub fn body_count(&self) -> usize {
        self.meshes.len() - self.has_fixed as usize
    }

    fn check(&self, poses: &Poses) -> Result<(), Error> {
        let bodies = self.body_count();
        let counts = [
            (poses.body_pos.len(), poses.body_mat.len(), bodies),
            (
                poses.plane_pos.len(),
                poses.plane_mat.len(),
                self.plane_count,
            ),
            (
                poses.rounded_pos.len(),
                poses.rounded_mat.len(),
                self.rounded_count,
            ),
        ];
        if counts
            .iter()
            .any(|&(pos, mat, want)| pos != want || mat != want)
        {
            return Err(error(format!(
                "the poses (positions, rotations, scene's count) per bodies, planes and rounded geoms are {counts:?}"
            )));
        }
        Ok(())
    }

    /// Each body's instance transform under `poses`.
    fn body_transforms(&self, poses: &Poses) -> Vec<[f32; 12]> {
        poses
            .body_pos
            .iter()
            .zip(&poses.body_mat)
            .map(|(pos, mat)| transform(*pos, mat))
            .collect()
    }

    /// TLASes for `wanted` body poses, rebuilt only where they changed: their indices, one per wanted pose set.
    fn tlases_for(&mut self, encoder: &mut wgpu::CommandEncoder, wanted: &[Vec<[f32; 12]>]) {
        let instances = self.meshes.len() as u32;
        while self.tlases.len() < wanted.len() {
            self.tlases
                .push(self.device.create_tlas(&wgpu::CreateTlasDescriptor {
                    label: Some("scene"),
                    flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE,
                    update_mode: wgpu::AccelerationStructureUpdateMode::Build,
                    max_instances: instances.max(1),
                }));
            self.tlas_poses.push(None);
        }
        let mut stale = Vec::new();
        for (slot, transforms) in wanted.iter().enumerate() {
            if self.tlas_poses[slot].as_ref() == Some(transforms) {
                continue;
            }
            let identity = transform([0.0; 3], &[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
            let tlas = &mut self.tlases[slot];
            let fixed = self.has_fixed as usize;
            for (index, mesh) in self.meshes.iter().enumerate() {
                let placed = if index < fixed {
                    identity
                } else {
                    transforms[index - fixed]
                };
                tlas[index] = Some(wgpu::TlasInstance::new(
                    &mesh.blas,
                    placed,
                    index as u32,
                    ALL_RAYS_MASK,
                    0,
                    wgpu::AccelerationStructureInstanceFlags::empty(),
                ));
            }
            self.tlas_poses[slot] = Some(transforms.clone());
            stale.push(slot);
        }
        if !stale.is_empty() {
            encoder.build_acceleration_structures(
                iter::empty(),
                stale.iter().map(|&slot| &self.tlases[slot]),
            );
        }
    }

    fn params_buffer(&mut self, params: &[Params]) -> (wgpu::Buffer, u64) {
        // Each dispatch's Params at its own aligned offset of one uniform buffer.
        let align = self.device.limits().min_uniform_buffer_offset_alignment as u64;
        let stride = (std::mem::size_of::<Params>() as u64).div_ceil(align) * align;
        let mut bytes = vec![0u8; (stride * params.len() as u64) as usize];
        for (slot, param) in params.iter().enumerate() {
            let at = slot * stride as usize;
            bytes[at..at + std::mem::size_of::<Params>()]
                .copy_from_slice(bytemuck::bytes_of(param));
        }
        let buffer = self.params.write(&self.device, &self.queue, &bytes).clone();
        (buffer, stride)
    }

    fn entry<'a>(binding: Binding, buffer: &'a wgpu::Buffer) -> wgpu::BindGroupEntry<'a> {
        wgpu::BindGroupEntry {
            binding: binding as u32,
            resource: buffer.as_entire_binding(),
        }
    }

    /// The Params binding: one Params at `offset` of `buffer`.
    fn params_entry(buffer: &wgpu::Buffer, offset: u64) -> wgpu::BindGroupEntry<'_> {
        wgpu::BindGroupEntry {
            binding: Binding::Params as u32,
            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                buffer,
                offset,
                size: wgpu::BufferSize::new(std::mem::size_of::<Params>() as u64),
            }),
        }
    }

    /// The entries of the bindings a pipeline's layout has, from all the shader's resources.
    fn bind_group(
        &self,
        pipeline: &wgpu::ComputePipeline,
        entries: Vec<wgpu::BindGroupEntry<'_>>,
    ) -> wgpu::BindGroup {
        self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: None,
            layout: &pipeline.get_bind_group_layout(0),
            entries: &entries,
        })
    }

    fn scene_entries<'a>(
        &'a self,
        tlas: &'a wgpu::Tlas,
        poses: &'a wgpu::Buffer,
    ) -> Vec<wgpu::BindGroupEntry<'a>> {
        vec![
            wgpu::BindGroupEntry {
                binding: Binding::Tlas as u32,
                resource: wgpu::BindingResource::AccelerationStructure(tlas),
            },
            Self::entry(Binding::Vertices, &self.vertices),
            Self::entry(Binding::Indices, &self.indices),
            Self::entry(Binding::Meshes, &self.mesh_offsets),
            Self::entry(Binding::Shapes, &self.shapes),
            Self::entry(Binding::Poses, poses),
        ]
    }

    fn groups(&self, rays: u32) -> u32 {
        rays.div_ceil(self.workgroup)
    }

    fn dispatch_limit(&self) -> usize {
        self.device.limits().max_compute_workgroups_per_dimension as usize * self.workgroup as usize
    }

    /// Maximum rays that fit one packed sweep and its point buffer.
    pub fn max_sweep_rays(&self) -> usize {
        self.dispatch_limit()
            .min(self.device.limits().max_storage_buffer_binding_size as usize / POINT_STEP)
    }

    fn check_sweep_rays(&self, rays: usize) -> Result<(), Error> {
        let most = self.max_sweep_rays();
        if rays > most {
            return Err(error(format!(
                "{rays} rays are more than one sweep casts ({most})"
            )));
        }
        Ok(())
    }

    /// Wait for the GPU, then the readback's first `bytes`.
    fn read(&mut self, bytes: u64) -> Result<Vec<u8>, Error> {
        let readback = &self.readback.buffer;
        // A mapping is never empty.
        map_for_read(
            &self.device,
            readback.slice(..bytes.max(wgpu::COPY_BUFFER_ALIGNMENT)),
        )?;
        let out = readback
            .slice(..bytes)
            .get_mapped_range()
            .map_err(|reason| error(format!("the readback did not map: {reason}")))?
            .to_vec();
        readback.unmap();
        Ok(out)
    }

    /// Most rays one dispatch casts: its workgroups, and its directions and hits within one binding each.
    pub fn max_cast_rays(&self) -> usize {
        // A hit is a vec4<f32>, larger than a direction's three floats.
        self.dispatch_limit().min(
            self.device.limits().max_storage_buffer_binding_size as usize / size_of::<[f32; 4]>(),
        )
    }

    /// Distance to the nearest hit within `reach` (-1 on a miss) and its normal (facing the ray), of each world-frame unit direction from `origin`, the scene posed by `poses`; more rays than one dispatch casts go in several, in order.
    pub fn cast(
        &mut self,
        poses: &Poses,
        origin: Vec3,
        directions: &[Vec3],
        reach: f64,
    ) -> Result<Vec<(f64, Vec3)>, Error> {
        self.check(poses)?;
        let mut hits = Vec::with_capacity(directions.len());
        for chunk in directions.chunks(self.max_cast_rays()) {
            hits.extend(self.cast_dispatch(poses, origin, chunk, reach)?);
        }
        Ok(hits)
    }

    /// cast() of at most max_cast_rays() directions, in one dispatch.
    fn cast_dispatch(
        &mut self,
        poses: &Poses,
        origin: Vec3,
        directions: &[Vec3],
        reach: f64,
    ) -> Result<Vec<(f64, Vec3)>, Error> {
        let rays = directions.len() as u32;
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("cast"),
            });
        self.tlases_for(&mut encoder, &[self.body_transforms(poses)]);
        let mut pose_floats_ = Vec::new();
        pose_floats(
            &mut pose_floats_,
            origin,
            &[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        );
        self.shape_poses(&mut pose_floats_, poses);
        let poses_buffer = self
            .poses
            .write(
                &self.device,
                &self.queue,
                bytemuck::cast_slice(&pose_floats_),
            )
            .clone();
        let floats: Vec<f32> = directions
            .iter()
            .flatten()
            .map(|&component| component as f32)
            .collect();
        let directions_buffer = self
            .directions
            .write(&self.device, &self.queue, bytemuck::cast_slice(&floats))
            .clone();
        // A hit is a vec4<f32>: distance and normal.
        let hit_bytes = rays as u64 * size_of::<[f32; 4]>() as u64;
        let hits = self.hits.fit(&self.device, hit_bytes).clone();
        let params = Params {
            first_ray: 0,
            ray_count: rays,
            total_rays: rays,
            shape_count: (self.plane_count + self.rounded_count) as u32,
            has_triangles: !self.meshes.is_empty() as u32,
            reach: reach.min(f32::MAX as f64) as f32,
            ..Default::default()
        };
        let (params_buffer, _) = self.params_buffer(&[params]);
        let mut entries = self.scene_entries(&self.tlases[0], &poses_buffer);
        entries.push(Scene::params_entry(&params_buffer, 0));
        entries.push(Self::entry(Binding::Directions, &directions_buffer));
        entries.push(Self::entry(Binding::Hits, &hits));
        let group = self.bind_group(&self.cast_pipeline, entries);
        {
            let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor::default());
            pass.set_pipeline(&self.cast_pipeline);
            pass.set_bind_group(0, &group, &[]);
            pass.dispatch_workgroups(self.groups(rays), 1, 1);
        }
        let readback = self.readback.fit(&self.device, hit_bytes).clone();
        encoder.copy_buffer_to_buffer(&hits, 0, &readback, 0, hit_bytes);
        self.queue.submit(Some(encoder.finish()));
        let bytes = self.read(hit_bytes)?;
        let floats: &[[f32; 4]] = bytemuck::cast_slice(&bytes);
        Ok(floats
            .iter()
            .map(|hit| (hit[0] as f64, [hit[1] as f64, hit[2] as f64, hit[3] as f64]))
            .collect())
    }

    fn shape_poses(&self, out: &mut Vec<f32>, poses: &Poses) {
        for (pos, mat) in poses.plane_pos.iter().zip(&poses.plane_mat) {
            pose_floats(out, *pos, mat);
        }
        for (pos, mat) in poses.rounded_pos.iter().zip(&poses.rounded_mat) {
            pose_floats(out, *pos, mat);
        }
    }
}

/// A lidar's pattern on the GPU (its unit sensor-frame directions, one row per point of a turn) and return model.
pub struct Lidar {
    pattern: wgpu::Buffer,
    rows: u64,
    beams: u32,
    returns: Option<Returns>,
    knots: wgpu::Buffer,
}

impl Lidar {
    /// `pattern` holds a whole turn: steps a turn * beams rows, step-major.
    pub fn new(
        scene: &Scene,
        pattern: &[[f32; 3]],
        beams: u32,
        returns: Option<Returns>,
    ) -> Result<Lidar, Error> {
        if beams == 0 || pattern.is_empty() || !pattern.len().is_multiple_of(beams as usize) {
            return Err(error("a pattern is whole steps of `beams` rows"));
        }
        let mut knots: Vec<[f32; 2]> = Vec::new();
        if let Some(model) = &returns {
            if model.incidence_deg.is_empty()
                || model.incidence_deg.len() != model.incidence_p_return.len()
            {
                return Err(error("each incidence knot needs its chance of a return"));
            }
            if model
                .incidence_deg
                .windows(2)
                .any(|pair| pair[1] <= pair[0])
            {
                return Err(error("the incidence knots must increase"));
            }
            knots = model
                .incidence_deg
                .iter()
                .zip(&model.incidence_p_return)
                .map(|(&degrees, &chance)| [degrees as f32, chance as f32])
                .collect();
        }
        Ok(Lidar {
            pattern: storage(
                &scene.device,
                "pattern",
                bytemuck::cast_slice(pattern),
                wgpu::BufferUsages::empty(),
            ),
            rows: pattern.len() as u64,
            beams,
            knots: storage(
                &scene.device,
                "knots",
                bytemuck::cast_slice(&knots),
                wgpu::BufferUsages::empty(),
            ),
            returns,
        })
    }

    /// The sweep's kept points, packed as PointCloud2's data (POINT_STEP bytes each), in ray order.
    pub fn sweep(&self, scene: &mut Scene, sweep: &Sweep) -> Result<Vec<u8>, Error> {
        let steps = sweep.steps.len();
        let buckets = sweep.sensor_pos.len();
        if sweep.offsets_ns.len() != steps || sweep.buckets.len() != steps {
            return Err(error("each step needs its offset and bucket"));
        }
        if sweep.sensor_mat.len() != buckets || sweep.poses.len() != buckets {
            return Err(error(
                "each bucket needs its sensor position, rotation and scene poses",
            ));
        }
        if sweep
            .buckets
            .iter()
            .any(|&bucket| bucket as usize >= buckets)
        {
            return Err(error("a step names a bucket the sweep does not have"));
        }
        if sweep.buckets.windows(2).any(|pair| pair[1] < pair[0]) {
            return Err(error("the steps' buckets must not decrease"));
        }
        for poses in sweep.poses {
            scene.check(poses)?;
        }
        let rays = steps * self.beams as usize;
        scene.check_sweep_rays(rays)?;
        if rays == 0 {
            return Ok(Vec::new());
        }
        let turn = self.rows / self.beams as u64;
        let records: Vec<Step> = (0..steps)
            .map(|index| Step {
                row: ((sweep.steps[index] % turn) * self.beams as u64) as u32,
                bucket: sweep.buckets[index],
                offset_ns: sweep.offsets_ns[index],
                _pad: 0,
            })
            .collect();
        let mut pose_floats_ = Vec::new();
        for bucket in 0..buckets {
            pose_floats(
                &mut pose_floats_,
                sweep.sensor_pos[bucket],
                &sweep.sensor_mat[bucket],
            );
            scene.shape_poses(&mut pose_floats_, &sweep.poses[bucket]);
        }
        let mut encoder = scene
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("sweep"),
            });
        // One TLAS for the whole sweep when no body moves, else one per bucket.
        let transforms: Vec<Vec<[f32; 12]>> = sweep
            .poses
            .iter()
            .map(|poses| scene.body_transforms(poses))
            .collect();
        let per_bucket =
            scene.body_count() > 0 && transforms.windows(2).any(|pair| pair[0] != pair[1]);
        let tlas_sets: Vec<Vec<[f32; 12]>> = if per_bucket {
            transforms
        } else {
            vec![transforms[0].clone()]
        };
        scene.tlases_for(&mut encoder, &tlas_sets);

        let total = rays as u32;
        let blocks = total.div_ceil(scene.workgroup);
        let device = scene.device.clone();
        let queue = scene.queue.clone();
        let poses_buffer = scene
            .poses
            .write(&device, &queue, bytemuck::cast_slice(&pose_floats_))
            .clone();
        let steps_buffer = scene
            .steps
            .write(&device, &queue, bytemuck::cast_slice(&records))
            .clone();
        let scratch = scene
            .scratch
            .fit(&device, rays as u64 * POINT_STEP as u64)
            .clone();
        let kept = scene.kept.fit(&device, rays as u64 * U32_BYTES).clone();
        let block_sums = scene
            .block_sums
            .fit(&device, blocks as u64 * U32_BYTES)
            .clone();
        let points = scene
            .points
            .fit(&device, rays as u64 * POINT_STEP as u64)
            .clone();
        let point_count = scene.point_count.fit(&device, U32_BYTES).clone();

        let seed = |word: u64| (word ^ (word >> 32)) as u32;
        let returns = self.returns.as_ref();
        let base = Params {
            total_rays: total,
            shape_count: (scene.plane_count + scene.rounded_count) as u32,
            has_triangles: !scene.meshes.is_empty() as u32,
            beams: self.beams,
            seed_a: seed(sweep.seed[0]),
            seed_b: seed(sweep.seed[1]),
            seed_c: seed(sweep.seed[2]),
            has_returns: returns.is_some() as u32,
            knot_count: returns.map_or(0, |model| model.incidence_deg.len() as u32),
            // A return model gates the raw hits; without one only the noisy measurement is range-limited, as on the CPU.
            reach: match returns {
                Some(model) => model.max_range as f32,
                None if sweep.range_std > 0.0 => f32::MAX,
                None => sweep.max_range as f32,
            },
            blind_range: returns.map_or(0.0, |model| model.blind_range) as f32,
            model_max_range: returns.map_or(0.0, |model| model.max_range) as f32,
            noise_floor_m: returns.map_or(0.0, |model| model.noise_floor_m) as f32,
            noise_per_m: returns.map_or(0.0, |model| model.noise_per_m) as f32,
            incidence_exponent: returns.map_or(0.0, |model| model.incidence_exponent) as f32,
            min_cos_incidence: returns.map_or(0.0, |model| model.min_cos_incidence) as f32,
            range_std: sweep.range_std as f32,
            min_range: sweep.min_range as f32,
            max_range: sweep.max_range as f32,
            ..Default::default()
        };
        // Dispatches: per bucket (each with its TLAS) or one for the whole sweep.
        let mut ranges: Vec<(u32, u32, usize)> = Vec::new();
        if per_bucket {
            let mut first = 0usize;
            while first < steps {
                let bucket = sweep.buckets[first];
                let mut last = first;
                while last < steps && sweep.buckets[last] == bucket {
                    last += 1;
                }
                ranges.push((
                    first as u32 * self.beams,
                    (last - first) as u32 * self.beams,
                    bucket as usize,
                ));
                first = last;
            }
        } else {
            ranges.push((0, total, 0));
        }
        let mut all_params: Vec<Params> = ranges
            .iter()
            .map(|&(first, count, _)| Params {
                first_ray: first,
                ray_count: count,
                ..base
            })
            .collect();
        all_params.push(base);
        let (params_buffer, stride) = scene.params_buffer(&all_params);
        let whole = stride * ranges.len() as u64;

        let mut sweep_groups = Vec::new();
        for (slot, &(_, _, bucket)) in ranges.iter().enumerate() {
            let tlas = &scene.tlases[if per_bucket { bucket } else { 0 }];
            let mut entries = scene.scene_entries(tlas, &poses_buffer);
            entries.push(Scene::params_entry(&params_buffer, stride * slot as u64));
            entries.push(Scene::entry(Binding::Pattern, &self.pattern));
            entries.push(Scene::entry(Binding::Steps, &steps_buffer));
            entries.push(Scene::entry(Binding::Knots, &self.knots));
            entries.push(Scene::entry(Binding::Scratch, &scratch));
            entries.push(Scene::entry(Binding::Kept, &kept));
            sweep_groups.push(scene.bind_group(&scene.sweep_pipeline, entries));
        }
        let count_group = scene.bind_group(
            &scene.count_pipeline,
            vec![
                Scene::params_entry(&params_buffer, whole),
                Scene::entry(Binding::Kept, &kept),
                Scene::entry(Binding::BlockSums, &block_sums),
            ],
        );
        let scan_group = scene.bind_group(
            &scene.scan_pipeline,
            vec![
                Scene::params_entry(&params_buffer, whole),
                Scene::entry(Binding::BlockSums, &block_sums),
                Scene::entry(Binding::PointCount, &point_count),
            ],
        );
        let scatter_group = scene.bind_group(
            &scene.scatter_pipeline,
            vec![
                Scene::params_entry(&params_buffer, whole),
                Scene::entry(Binding::Kept, &kept),
                Scene::entry(Binding::BlockSums, &block_sums),
                Scene::entry(Binding::Scratch, &scratch),
                Scene::entry(Binding::Points, &points),
            ],
        );
        {
            let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor::default());
            pass.set_pipeline(&scene.sweep_pipeline);
            for (group, &(_, count, _)) in sweep_groups.iter().zip(&ranges) {
                pass.set_bind_group(0, group, &[]);
                pass.dispatch_workgroups(scene.groups(count), 1, 1);
            }
            pass.set_pipeline(&scene.count_pipeline);
            pass.set_bind_group(0, &count_group, &[]);
            pass.dispatch_workgroups(blocks, 1, 1);
            pass.set_pipeline(&scene.scan_pipeline);
            pass.set_bind_group(0, &scan_group, &[]);
            pass.dispatch_workgroups(1, 1, 1);
            pass.set_pipeline(&scene.scatter_pipeline);
            pass.set_bind_group(0, &scatter_group, &[]);
            pass.dispatch_workgroups(blocks, 1, 1);
        }
        // The count, then every point slot: one copy, and only the kept points are read back to the CPU.
        let point_bytes = rays as u64 * POINT_STEP as u64;
        let readback = scene.readback.fit(&device, POINTS_AT + point_bytes).clone();
        encoder.copy_buffer_to_buffer(&point_count, 0, &readback, 0, U32_BYTES);
        encoder.copy_buffer_to_buffer(&points, 0, &readback, POINTS_AT, point_bytes);
        queue.submit(Some(encoder.finish()));
        map_for_read(&device, readback.slice(..))?;
        let out = {
            let view = readback
                .slice(..)
                .get_mapped_range()
                .map_err(|reason| error(format!("the readback did not map: {reason}")))?;
            let count = *bytemuck::from_bytes::<u32>(&view[..U32_BYTES as usize]) as usize;
            let start = POINTS_AT as usize;
            view[start..start + count * POINT_STEP].to_vec()
        };
        readback.unmap();
        Ok(out)
    }
}

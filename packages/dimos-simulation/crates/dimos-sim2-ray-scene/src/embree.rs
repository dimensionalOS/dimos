// Copyright 2026-2027 Dimensional Inc.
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

//! Triangle meshes in Embree 4 BVHs, cast as Open3D's RaycastingScene casts them (float32 rays, the hit face's unit normal).

use std::ffi::c_void;
use std::ptr::{null, null_mut};
use std::sync::{Arc, OnceLock};

// rtcore_ray.h's RTCRay and RTCHit (RTC_MAX_INSTANCE_LEVEL_COUNT 1, with instance arrays).
#[repr(C, align(16))]
struct Ray {
    org: [f32; 3],
    tnear: f32,
    dir: [f32; 3],
    time: f32,
    tfar: f32,
    mask: u32,
    id: u32,
    flags: u32,
}

#[repr(C, align(16))]
struct Hit {
    ng: [f32; 3],
    u: f32,
    v: f32,
    prim_id: u32,
    geom_id: u32,
    inst_id: [u32; 1],
    inst_prim_id: [u32; 1],
}

#[repr(C)]
struct RayHit {
    ray: Ray,
    hit: Hit,
}

/// Rays cast together in one packet.
const PACKET: usize = 16;

// rtcore_ray.h's RTCRay16 and RTCHit16.
#[repr(C, align(64))]
struct RayPacket {
    org: [[f32; PACKET]; 3],
    tnear: [f32; PACKET],
    dir: [[f32; PACKET]; 3],
    time: [f32; PACKET],
    tfar: [f32; PACKET],
    mask: [u32; PACKET],
    id: [u32; PACKET],
    flags: [u32; PACKET],
}

#[repr(C, align(64))]
struct HitPacket {
    ng: [[f32; PACKET]; 3],
    u: [f32; PACKET],
    v: [f32; PACKET],
    prim_id: [u32; PACKET],
    geom_id: [u32; PACKET],
    inst_id: [[u32; PACKET]; 1],
    inst_prim_id: [[u32; PACKET]; 1],
}

#[repr(C)]
struct RayHitPacket {
    ray: RayPacket,
    hit: HitPacket,
}

// rtcore_*.h's enum values.
const GEOMETRY_TYPE_TRIANGLE: i32 = 0;
const BUFFER_TYPE_INDEX: i32 = 0;
const BUFFER_TYPE_VERTEX: i32 = 1;
const FORMAT_UINT3: i32 = 0x5003;
const FORMAT_FLOAT3: i32 = 0x9003;
const SCENE_FLAG_ROBUST: i32 = 1 << 2;
const BUILD_QUALITY_HIGH: i32 = 2;
const INVALID_GEOMETRY_ID: u32 = u32::MAX;

// Found through the linker's search path: nix puts Embree there (crate.nix), a local build passes -L.
#[link(name = "embree4")]
extern "C" {
    fn rtcNewDevice(config: *const std::ffi::c_char) -> *mut c_void;
    fn rtcNewScene(device: *mut c_void) -> *mut c_void;
    fn rtcSetSceneFlags(scene: *mut c_void, flags: i32);
    fn rtcSetSceneBuildQuality(scene: *mut c_void, quality: i32);
    fn rtcNewGeometry(device: *mut c_void, kind: i32) -> *mut c_void;
    fn rtcSetNewGeometryBuffer(
        geometry: *mut c_void,
        kind: i32,
        slot: u32,
        format: i32,
        stride: usize,
        count: usize,
    ) -> *mut c_void;
    fn rtcCommitGeometry(geometry: *mut c_void);
    fn rtcAttachGeometry(scene: *mut c_void, geometry: *mut c_void) -> u32;
    fn rtcReleaseGeometry(geometry: *mut c_void);
    fn rtcCommitScene(scene: *mut c_void);
    fn rtcReleaseScene(scene: *mut c_void);
    fn rtcIntersect1(scene: *mut c_void, rayhit: *mut RayHit, args: *mut c_void);
    fn rtcIntersect16(
        valid: *const i32,
        scene: *mut c_void,
        rayhit: *mut RayHitPacket,
        args: *mut c_void,
    );
}

struct Device(*mut c_void);
// Embree devices are thread safe.
unsafe impl Send for Device {}
unsafe impl Sync for Device {}

/// The process's one Embree device: every mesh's BVH is built on it.
fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| {
        let device = unsafe { rtcNewDevice(null()) };
        assert!(!device.is_null(), "Embree could not make a device");
        Device(device)
    })
}

/// One committed triangle mesh, cast from any thread.
pub struct Mesh {
    scene: Arc<SceneHandle>,
}

struct SceneHandle(*mut c_void);
// A committed Embree scene is read only, and rtcIntersect1 is thread safe on it.
unsafe impl Send for SceneHandle {}
unsafe impl Sync for SceneHandle {}

impl Drop for SceneHandle {
    fn drop(&mut self) {
        unsafe { rtcReleaseScene(self.0) };
    }
}

impl Mesh {
    /// A BVH over `faces` (vertex indices) of `vertices`, in float32 as Open3D builds its own.
    pub fn new(vertices: &[[f32; 3]], faces: &[[u32; 3]]) -> Mesh {
        assert!(
            faces
                .iter()
                .flatten()
                .all(|&vertex_index| (vertex_index as usize) < vertices.len()),
            "face vertex index out of bounds for {} vertices",
            vertices.len()
        );
        let device = device().0;
        unsafe {
            let scene = rtcNewScene(device);
            // Open3D's RaycastingScene casts robustly, so no ray slips between two triangles' shared edge.
            rtcSetSceneFlags(scene, SCENE_FLAG_ROBUST);
            // Built once and cast every sweep, so the slower build of a tighter BVH pays.
            rtcSetSceneBuildQuality(scene, BUILD_QUALITY_HIGH);
            let geometry = rtcNewGeometry(device, GEOMETRY_TYPE_TRIANGLE);
            let vertex_buffer = rtcSetNewGeometryBuffer(
                geometry,
                BUFFER_TYPE_VERTEX,
                0,
                FORMAT_FLOAT3,
                std::mem::size_of::<[f32; 3]>(),
                vertices.len(),
            ) as *mut [f32; 3];
            std::ptr::copy_nonoverlapping(vertices.as_ptr(), vertex_buffer, vertices.len());
            let index_buffer = rtcSetNewGeometryBuffer(
                geometry,
                BUFFER_TYPE_INDEX,
                0,
                FORMAT_UINT3,
                std::mem::size_of::<[u32; 3]>(),
                faces.len(),
            ) as *mut [u32; 3];
            std::ptr::copy_nonoverlapping(faces.as_ptr(), index_buffer, faces.len());
            rtcCommitGeometry(geometry);
            rtcAttachGeometry(scene, geometry);
            rtcReleaseGeometry(geometry);
            rtcCommitScene(scene);
            Mesh {
                scene: Arc::new(SceneHandle(scene)),
            }
        }
    }

    /// Distance to the nearest face along `direction` (infinite on a miss) and that face's unit normal, turned to face the ray.
    pub fn cast(&self, origin: [f64; 3], direction: [f64; 3]) -> (f64, [f64; 3]) {
        let mut rayhit = RayHit {
            ray: Ray {
                org: origin.map(|x| x as f32),
                tnear: 0.0,
                dir: direction.map(|x| x as f32),
                time: 0.0,
                tfar: f32::INFINITY,
                mask: u32::MAX,
                id: 0,
                flags: 0,
            },
            hit: Hit {
                ng: [0.0; 3],
                u: 0.0,
                v: 0.0,
                prim_id: INVALID_GEOMETRY_ID,
                geom_id: INVALID_GEOMETRY_ID,
                inst_id: [INVALID_GEOMETRY_ID],
                inst_prim_id: [INVALID_GEOMETRY_ID],
            },
        };
        unsafe { rtcIntersect1(self.scene.0, &mut rayhit, null_mut()) };
        hit_of(
            rayhit.hit.geom_id,
            rayhit.ray.tfar,
            rayhit.hit.ng,
            direction,
        )
    }

    /// cast() of each direction from one origin, in packets.
    pub fn cast_many(&self, origin: [f64; 3], directions: &[[f64; 3]]) -> Vec<(f64, [f64; 3])> {
        let mut out = Vec::with_capacity(directions.len());
        // rtcIntersect16 requires both the packet and lane mask to be 64-byte aligned.
        #[repr(C, align(64))]
        struct LaneMask([i32; PACKET]);

        let mut packet: Box<RayHitPacket> = Box::new(unsafe { std::mem::zeroed() });
        for chunk in directions.chunks(PACKET) {
            let valid = LaneMask(std::array::from_fn(
                |lane| if lane < chunk.len() { -1 } else { 0 },
            ));
            let ray = &mut packet.ray;
            for (lane, direction) in chunk.iter().enumerate() {
                for axis in 0..3 {
                    ray.org[axis][lane] = origin[axis] as f32;
                    ray.dir[axis][lane] = direction[axis] as f32;
                }
                ray.tnear[lane] = 0.0;
                ray.time[lane] = 0.0;
                ray.tfar[lane] = f32::INFINITY;
                ray.mask[lane] = u32::MAX;
                ray.flags[lane] = 0;
                packet.hit.geom_id[lane] = INVALID_GEOMETRY_ID;
                packet.hit.inst_id[0][lane] = INVALID_GEOMETRY_ID;
            }
            unsafe { rtcIntersect16(valid.0.as_ptr(), self.scene.0, &mut *packet, null_mut()) };
            for (lane, direction) in chunk.iter().enumerate() {
                let hit = &packet.hit;
                let normal = [hit.ng[0][lane], hit.ng[1][lane], hit.ng[2][lane]];
                out.push(hit_of(
                    hit.geom_id[lane],
                    packet.ray.tfar[lane],
                    normal,
                    *direction,
                ));
            }
        }
        out
    }
}

/// A hit's distance (infinite on a miss) and its unit normal, normalized in float32 and turned to face the ray, as Open3D and RayScene return them.
fn hit_of(geom_id: u32, tfar: f32, ng: [f32; 3], direction: [f64; 3]) -> (f64, [f64; 3]) {
    if geom_id == INVALID_GEOMETRY_ID {
        return (f64::INFINITY, [0.0; 3]);
    }
    let [x, y, z] = ng;
    let length = (x * x + y * y + z * z).sqrt();
    let normal = [
        (x / length) as f64,
        (y / length) as f64,
        (z / length) as f64,
    ];
    let facing = normal[0] * direction[0] + normal[1] * direction[1] + normal[2] * direction[2];
    // As MuJoCo's normals face the ray; one square to the ray is zeroed, as numpy's sign(0) is 0.
    let flip = if facing > 0.0 {
        -1.0
    } else if facing < 0.0 {
        1.0
    } else {
        0.0
    };
    (tfar as f64, normal.map(|n| n * flip))
}

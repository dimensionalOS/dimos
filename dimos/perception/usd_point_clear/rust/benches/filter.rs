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

//! Per-cloud time of the whole hot path (tf at the stamp, posing, voxel, filter, output) on a G1:
//! a Mid-360-sized cloud from its head, a tenth of it on or near the body.
//!
//!     USD_POINT_CLEAR_BENCH_USD=/path/to/g1.usda cargo bench --bench filter

use std::path::PathBuf;
use std::time::{Duration, Instant};

use dimos_usd_point_clear::filter::{bound_of, Filter, Layout, Posed};
use dimos_usd_point_clear::shapes::MeshMode;
use dimos_usd_point_clear::tf_buffer::TfBuffer;
use dimos_usd_point_clear::usd::{read_shapes, Build, Geometry, Shape};
use lcm_msgs::sensor_msgs::{PointCloud2, PointField};
use lcm_msgs::std_msgs::Header;
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

const POINTS: usize = 20_000;
const CLOUDS: usize = 300;

/// A small deterministic generator, so every run filters the same cloud.
struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> f32 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 40) as f32 / (1u64 << 24) as f32
    }
}

fn cloud_around(shapes: &[Shape], lidar_from_root: &Isometry3<f64>) -> PointCloud2 {
    let mut random = Lcg(7);
    let mut points: Vec<[f32; 3]> = Vec::with_capacity(POINTS);
    // Nine tenths of the scene: a Mid-360's field of view (360 x -7..52 degrees), 0.5 to 10 m out.
    while points.len() < POINTS * 9 / 10 {
        let (azimuth, elevation) = (
            random.next() * std::f32::consts::TAU,
            (-7.0 + 59.0 * random.next()).to_radians(),
        );
        let range = 0.5 + 9.5 * random.next();
        points.push([
            range * elevation.cos() * azimuth.cos(),
            range * elevation.cos() * azimuth.sin(),
            range * elevation.sin(),
        ]);
    }
    // The rest within a shape's bounding sphere: the robot's own body.
    while points.len() < POINTS {
        let shape = &shapes[(random.next() * shapes.len() as f32) as usize % shapes.len()];
        let offset = Vector3::new(
            random.next() - 0.5,
            random.next() - 0.5,
            random.next() - 0.5,
        ) * shape.radius;
        let root =
            shape.anchors.last().unwrap().1.cast::<f32>() * Point3::from(shape.center + offset);
        let p = lidar_from_root.cast::<f32>() * root;
        points.push([p.x, p.y, p.z]);
    }
    let field = |name: &str, offset: i32| PointField {
        name: name.into(),
        offset,
        datatype: PointField::FLOAT32 as u8,
        count: 1,
    };
    let data: Vec<u8> = points
        .iter()
        .flat_map(|p| [p[0], p[1], p[2], 1.0])
        .flat_map(f32::to_le_bytes)
        .collect();
    PointCloud2 {
        header: Header {
            frame_id: "lidar".into(),
            ..Header::default()
        },
        height: 1,
        width: POINTS as i32,
        fields: vec![
            field("x", 0),
            field("y", 4),
            field("z", 8),
            field("intensity", 12),
        ],
        is_bigendian: false,
        point_step: 16,
        row_step: 16 * POINTS as i32,
        data,
        is_dense: true,
    }
}

fn percentile(sorted: &[Duration], p: f64) -> f64 {
    sorted[((sorted.len() - 1) as f64 * p) as usize].as_secs_f64() * 1000.0
}

fn main() {
    let usd = std::env::var("USD_POINT_CLEAR_BENCH_USD")
        .map(PathBuf::from)
        .unwrap_or_else(|_| {
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../../data/g1_sim_usd/g1.usda")
        });
    if !usd.is_file() {
        eprintln!(
            "No USD at {} (set USD_POINT_CLEAR_BENCH_USD)",
            usd.display()
        );
        return;
    }
    // A Mid-360 on the head, 1.25 m up, looking forward.
    let root_from_lidar = Isometry3::from_parts(
        Translation3::new(0.05, 0.0, 1.25),
        UnitQuaternion::identity(),
    );
    for (mesh_mode, voxel_size) in [
        (MeshMode::Exact, 0.0),
        (MeshMode::Exact, 0.05),
        (MeshMode::Hull, 0.0),
    ] {
        let build = Build {
            geometry: Geometry::Auto,
            padding: 0.03,
            mesh_mode,
            mesh_resolution: 0.01,
        };
        let loading = Instant::now();
        let shapes = read_shapes(&usd, "g1", build).expect("the bench USD reads");
        let load_s = loading.elapsed().as_secs_f64();
        let cloud = cloud_around(&shapes, &root_from_lidar.inverse());

        // Each shape on its link's frame, every link on the root with its rest pose, sampled at 100 Hz.
        let mut tf = TfBuffer::default();
        let root = shapes[0].anchors.last().unwrap().0.clone();
        for shape in &shapes {
            let (link, link_from_shape) = &shape.anchors[1];
            let root_from_shape = shape.anchors.last().unwrap().1;
            for step in 0..=CLOUDS {
                tf.insert(
                    &root,
                    link,
                    step as f64 * 0.01,
                    root_from_shape * link_from_shape.inverse(),
                    false,
                );
            }
        }
        for step in 0..=CLOUDS {
            tf.insert(&root, "lidar", step as f64 * 0.01, root_from_lidar, false);
        }
        let lidar = tf.find("lidar").unwrap();
        let targets: Vec<usize> = shapes
            .iter()
            .map(|s| tf.find(&s.anchors[1].0).unwrap())
            .collect();

        let layout = Layout::of(&cloud).unwrap();
        let mut filter = Filter::default();
        let (mut poses, mut posed) = (Vec::new(), Vec::new());
        let mut times = Vec::with_capacity(CLOUDS);
        let mut kept = 0;
        for step in 0..CLOUDS {
            let started = Instant::now();
            tf.poses(lidar, &targets, step as f64 * 0.01 + 0.005, &mut poses)
                .unwrap();
            posed.clear();
            for (index, shape) in shapes.iter().enumerate() {
                let cloud_from_link = poses[index].unwrap();
                posed.push(Posed::new(
                    index,
                    shape,
                    &(cloud_from_link * shape.anchors[1].1),
                ));
            }
            let filtered = filter.apply(
                &cloud,
                &layout,
                &shapes,
                &posed,
                bound_of(&posed),
                voxel_size,
            );
            times.push(started.elapsed());
            kept = filtered.width;
        }
        times.sort();
        println!(
            "{mesh_mode:?} voxel={voxel_size}: {} shapes (read in {load_s:.2} s), {POINTS} points -> {kept}; per cloud median {:.3} ms, p90 {:.3} ms, max {:.3} ms",
            shapes.len(),
            percentile(&times, 0.5),
            percentile(&times, 0.9),
            percentile(&times, 1.0),
        );
    }
}

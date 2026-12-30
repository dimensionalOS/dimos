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

//! The GPU scene's casts against geometry whose hits are known (they need a GPU with ray queries; nix's sandbox skips them).

use sim2_gpu_ray_scene::scene::{
    Options, Poses, Returns, Scene, SceneDescription, Sweep, POINT_STEP,
};

const IDENTITY: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

fn options() -> Options {
    Options {
        workgroup_size: 64,
        high_performance: true,
    }
}

/// A box's 8 corners and 12 triangles about `center` with half size `half`.
fn cube(center: [f32; 3], half: f32) -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
    let mut vertices = Vec::new();
    for x in [-1.0, 1.0] {
        for y in [-1.0, 1.0] {
            for z in [-1.0, 1.0] {
                vertices.push([
                    center[0] + x * half,
                    center[1] + y * half,
                    center[2] + z * half,
                ]);
            }
        }
    }
    let faces = vec![
        [0, 2, 3],
        [0, 3, 1],
        [4, 5, 7],
        [4, 7, 6],
        [0, 1, 5],
        [0, 5, 4],
        [2, 6, 7],
        [2, 7, 3],
        [0, 4, 6],
        [0, 6, 2],
        [1, 3, 7],
        [1, 7, 5],
    ]; // fmt: skip
    (vertices, faces)
}

fn poses(
    bodies: &[([f64; 3], [f64; 9])],
    planes: &[([f64; 3], [f64; 9])],
    rounded: &[([f64; 3], [f64; 9])],
) -> Poses {
    Poses {
        body_pos: bodies.iter().map(|pose| pose.0).collect(),
        body_mat: bodies.iter().map(|pose| pose.1).collect(),
        plane_pos: planes.iter().map(|pose| pose.0).collect(),
        plane_mat: planes.iter().map(|pose| pose.1).collect(),
        rounded_pos: rounded.iter().map(|pose| pose.0).collect(),
        rounded_mat: rounded.iter().map(|pose| pose.1).collect(),
    }
}

fn close(actual: f64, expected: f64) -> bool {
    (actual - expected).abs() < 1e-4
}

#[test]
fn casts_static_moving_and_analytic_geometry() {
    // A static box 10 m ahead (+x), a moving body's box, a ground plane 2 m down, a sphere 5 m behind (-x).
    let description = SceneDescription {
        fixed: Some(cube([10.0, 0.0, 0.0], 1.0)),
        bodies: vec![cube([0.0, 0.0, 0.0], 0.5)],
        planes: vec![[0.0, 0.0, 0.0]],
        rounded: vec![(2, [1.0, 0.0, 0.0], 1.0)],
    };
    let mut scene = Scene::new(&description, &options()).expect("a GPU with ray queries");
    let posed = poses(
        &[([0.0, 6.0, 0.0], IDENTITY)],
        &[([0.0, 0.0, -2.0], IDENTITY)],
        &[([-5.0, 0.0, 0.0], IDENTITY)],
    );
    let directions = [
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, -1.0],
        [-1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
    ];
    let hits = scene.cast(&posed, [0.0; 3], &directions, 100.0).unwrap();
    // The static box's near face, its normal facing the ray.
    assert!(close(hits[0].0, 9.0), "{hits:?}");
    assert!(close(hits[0].1[0], -1.0));
    // The body's box, posed 6 m along +y.
    assert!(close(hits[1].0, 5.5), "{hits:?}");
    assert!(
        close(hits[2].0, 2.0) && close(hits[2].1[2], 1.0),
        "{hits:?}"
    );
    assert!(
        close(hits[3].0, 4.0) && close(hits[3].1[0], 1.0),
        "{hits:?}"
    );
    // Nothing above.
    assert_eq!(hits[4].0, -1.0);
    // The body moved: the same ray now misses it.
    let moved = poses(
        &[([0.0, -6.0, 0.0], IDENTITY)],
        &[([0.0, 0.0, -2.0], IDENTITY)],
        &[([-5.0, 0.0, 0.0], IDENTITY)],
    );
    let hits = scene
        .cast(&moved, [0.0; 3], &directions[1..2], 100.0)
        .unwrap();
    assert_eq!(hits[0].0, -1.0);
    // Beyond the reach is a miss.
    let hits = scene.cast(&posed, [0.0; 3], &directions[..1], 8.0).unwrap();
    assert_eq!(hits[0].0, -1.0);
}

#[test]
fn casts_a_sweep_in_ray_order_from_each_buckets_pose() {
    // A ground plane 1 m below; a 4-beam fan pointing down, 8 steps a turn.
    let description = SceneDescription {
        fixed: None,
        bodies: vec![],
        planes: vec![[0.0, 0.0, 0.0]],
        rounded: vec![],
    };
    let mut scene = Scene::new(&description, &options()).expect("a GPU with ray queries");
    let beams = 4u32;
    let steps_a_turn = 8;
    let mut pattern = Vec::new();
    for step in 0..steps_a_turn {
        let azimuth = std::f64::consts::TAU * step as f64 / steps_a_turn as f64;
        for beam in 0..beams {
            // Beam 0 points up and never hits; the others point down at growing angles.
            let elevation = if beam == 0 { 0.5 } else { -0.2 * beam as f64 };
            let direction = [
                elevation.cos() * azimuth.cos(),
                -elevation.cos() * azimuth.sin(),
                elevation.sin(),
            ];
            pattern.push(direction.map(|component| component as f32));
        }
    }
    let lidar = sim2_gpu_ray_scene::scene::Lidar::new(&scene, &pattern, beams, None).unwrap();
    let plane = poses(&[], &[([0.0, 0.0, -1.0], IDENTITY)], &[]);
    // 20 steps (more than a turn), two buckets: the second sensor pose is 1 m higher.
    let steps: Vec<u64> = (0..20).collect();
    let offsets: Vec<u32> = (0..20).map(|step| step * 1000).collect();
    let buckets: Vec<u32> = (0..20).map(|step| (step >= 10) as u32).collect();
    let sweep = Sweep {
        steps: &steps,
        offsets_ns: &offsets,
        buckets: &buckets,
        sensor_pos: &[[0.0; 3], [0.0, 0.0, 1.0]],
        sensor_mat: &[IDENTITY, IDENTITY],
        poses: &[plane.clone(), plane],
        seed: [1, 2, 3],
        range_std: 0.0,
        min_range: 0.0,
        max_range: 100.0,
    };
    let bytes = lidar.sweep(&mut scene, &sweep).unwrap();
    assert_eq!(bytes.len(), 20 * 3 * POINT_STEP);
    for (index, point) in bytes.chunks(POINT_STEP).enumerate() {
        let float_at = |at: usize| f32::from_le_bytes(point[at..at + 4].try_into().unwrap());
        let offset = u32::from_le_bytes(point[16..20].try_into().unwrap());
        let (step, beam) = (index / 3, index % 3 + 1);
        assert_eq!(offset, step as u32 * 1000);
        assert_eq!(point[21] as usize, beam);
        // In the sensor's frame the ground is 1 m down for the first bucket and 2 m for the second.
        let below = if step >= 10 { -2.0 } else { -1.0 };
        assert!(
            (float_at(8) - below).abs() < 1e-4,
            "point {index}: z {}",
            float_at(8)
        );
        let expected = pattern[(step % steps_a_turn) * beams as usize + beam];
        let range = below / expected[2];
        assert!((float_at(0) - expected[0] * range).abs() < 1e-3);
    }
    // The nearest raw hit is 1/sin(0.6) = 1.771 m: none is within 1.76 m until range noise moves some inside.
    let limited = Sweep {
        max_range: 1.76,
        ..sweep
    };
    assert!(lidar.sweep(&mut scene, &limited).unwrap().is_empty());
    let noisy = Sweep {
        range_std: 0.1,
        ..limited
    };
    assert!(!lidar.sweep(&mut scene, &noisy).unwrap().is_empty());
}

#[test]
fn casts_noise_and_dropout_from_the_return_model() {
    // A wall 10 m ahead, square on: every ray returns, with the noise floor's spread.
    let description = SceneDescription {
        fixed: Some(cube([20.0, 0.0, 0.0], 10.0)),
        bodies: vec![],
        planes: vec![],
        rounded: vec![],
    };
    let mut scene = Scene::new(&description, &options()).expect("a GPU with ray queries");
    let pattern = vec![[1.0f32, 0.0, 0.0]];
    let returns = Returns {
        blind_range: 0.1,
        max_range: 50.0,
        noise_floor_m: 0.01,
        noise_per_m: 0.0,
        incidence_exponent: 1.0,
        min_cos_incidence: 0.05,
        incidence_deg: vec![0.0, 90.0],
        incidence_p_return: vec![0.5, 0.5],
    };
    let lidar = sim2_gpu_ray_scene::scene::Lidar::new(&scene, &pattern, 1, Some(returns)).unwrap();
    let rays = 20000u64;
    let steps: Vec<u64> = (0..rays).collect();
    let offsets = vec![0u32; rays as usize];
    let buckets = vec![0u32; rays as usize];
    let none = poses(&[], &[], &[]);
    let sweep = Sweep {
        steps: &steps,
        offsets_ns: &offsets,
        buckets: &buckets,
        sensor_pos: &[[0.0; 3]],
        sensor_mat: &[IDENTITY],
        poses: &[none],
        seed: [7, 0, 0],
        range_std: 0.0,
        min_range: 0.0,
        max_range: 100.0,
    };
    let bytes = lidar.sweep(&mut scene, &sweep).unwrap();
    let ranges: Vec<f64> = bytes
        .chunks(POINT_STEP)
        .map(|point| f32::from_le_bytes(point[0..4].try_into().unwrap()) as f64)
        .collect();
    let kept = ranges.len() as f64 / rays as f64;
    assert!((kept - 0.5).abs() < 0.02, "kept {kept}");
    let mean = ranges.iter().sum::<f64>() / ranges.len() as f64;
    let std = (ranges
        .iter()
        .map(|range| (range - mean).powi(2))
        .sum::<f64>()
        / ranges.len() as f64)
        .sqrt();
    assert!((mean - 10.0).abs() < 1e-3, "mean {mean}");
    assert!((std - 0.01).abs() < 1e-3, "std {std}");
    // The same seed repeats the sweep.
    assert_eq!(lidar.sweep(&mut scene, &sweep).unwrap(), bytes);
}

#[test]
fn casts_only_once_every_mesh_is_built() {
    // A large static grid and nine body boxes around the origin: a TLAS built over an unfinished BLAS misses or misplaces them.
    let mut grid = (Vec::new(), Vec::new());
    let side = 400u32;
    for row in 0..=side {
        for column in 0..=side {
            grid.0
                .push([row as f32 * 0.25 - 50.0, column as f32 * 0.25 - 50.0, -3.0]);
        }
    }
    for row in 0..side {
        for column in 0..side {
            let corner = row * (side + 1) + column;
            grid.1.push([corner, corner + 1, corner + side + 1]);
            grid.1
                .push([corner + 1, corner + side + 2, corner + side + 1]);
        }
    }
    let angles: Vec<f64> = (0..9)
        .map(|box_index| std::f64::consts::TAU * box_index as f64 / 9.0)
        .collect();
    let directions: Vec<[f64; 3]> = angles
        .iter()
        .map(|angle| [angle.cos(), angle.sin(), 0.0])
        .collect();
    let placed: Vec<([f64; 3], [f64; 9])> = directions
        .iter()
        .map(|direction| ([direction[0] * 4.0, direction[1] * 4.0, 0.0], IDENTITY))
        .collect();
    for _ in 0..12 {
        let description = SceneDescription {
            fixed: Some(grid.clone()),
            bodies: (0..9).map(|_| cube([0.0; 3], 0.5)).collect(),
            planes: vec![],
            rounded: vec![],
        };
        let mut scene = Scene::new(&description, &options()).expect("a GPU with ray queries");
        let hits = scene
            .cast(&poses(&placed, &[], &[]), [0.0; 3], &directions, 100.0)
            .unwrap();
        for (hit, angle) in hits.iter().zip(&angles) {
            // The ray through the box's center enters its near face: 4 m out less at most its half diagonal.
            assert!(
                hit.0 >= 4.0 - 0.5 * 2f64.sqrt() - 1e-4 && hit.0 <= 3.5 + 1e-4,
                "angle {angle}: {hit:?}"
            );
        }
        let down = scene
            .cast(
                &poses(&placed, &[], &[]),
                [0.3, 0.2, 0.0],
                &[[0.0, 0.0, -1.0]],
                100.0,
            )
            .unwrap();
        assert!(close(down[0].0, 3.0), "{down:?}");
    }
}

#[test]
fn hits_a_small_sphere_at_range() {
    let description = SceneDescription {
        fixed: None,
        bodies: vec![],
        planes: vec![],
        rounded: vec![(2, [0.005, 0.0, 0.0], 0.005)],
    };
    let mut scene = Scene::new(&description, &options()).expect("a GPU with ray queries");
    let posed = poses(&[], &[], &[([30.0, 0.0, 0.0], IDENTITY)]);
    let forward = [[1.0, 0.0, 0.0]];
    let hits = scene.cast(&posed, [0.0; 3], &forward, 40.0).unwrap();
    assert!(close(hits[0].0, 29.995), "{hits:?}");
    let miss = scene
        .cast(&posed, [0.0, 0.006, 0.0], &forward, 40.0)
        .unwrap();
    assert_eq!(miss[0].0, -1.0);
}

#[test]
fn casts_thin_capsules_and_cylinders_at_range() {
    // A 5 mm radius side 30 m out: in f32 its squared radius would vanish from the distance squared.
    for kind in [3, 5] {
        let description = SceneDescription {
            fixed: None,
            bodies: vec![],
            planes: vec![],
            rounded: vec![(kind, [0.005, 1.0, 0.0], 1.0)],
        };
        let mut scene = Scene::new(&description, &options()).expect("a GPU with ray queries");
        let posed = poses(&[], &[], &[([30.0, 0.0, 0.0], IDENTITY)]);
        let forward = [[1.0, 0.0, 0.0]];
        let hits = scene.cast(&posed, [0.0; 3], &forward, 40.0).unwrap();
        assert!(close(hits[0].0, 29.995), "mjtGeom {kind}: {hits:?}");
        assert!(close(hits[0].1[0], -1.0), "mjtGeom {kind}: {hits:?}");
        let miss = scene
            .cast(&posed, [0.0, 0.006, 0.0], &forward, 40.0)
            .unwrap();
        assert_eq!(miss[0].0, -1.0, "mjtGeom {kind}");
    }
}

#[test]
fn casts_more_rays_than_one_dispatch_in_order() {
    // Rays alternately down at a floor 2 m below and up at nothing, past one dispatch's worth.
    let description = SceneDescription {
        fixed: None,
        bodies: vec![],
        planes: vec![[0.0, 0.0, 0.0]],
        rounded: vec![],
    };
    let mut scene = Scene::new(&description, &options()).expect("a GPU with ray queries");
    let rays = scene.max_cast_rays() + 3;
    let directions: Vec<[f64; 3]> = (0..rays)
        .map(|ray| [0.0, 0.0, if ray % 2 == 0 { -1.0 } else { 1.0 }])
        .collect();
    let floor = poses(&[], &[([0.0, 0.0, -2.0], IDENTITY)], &[]);
    let hits = scene.cast(&floor, [0.0; 3], &directions, 100.0).unwrap();
    assert_eq!(hits.len(), rays);
    for (ray, hit) in hits.iter().enumerate() {
        let expected = if ray % 2 == 0 { 2.0 } else { -1.0 };
        assert!(close(hit.0, expected), "ray {ray}: {hit:?}");
    }
}

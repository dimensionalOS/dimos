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

use sim2_ray_scene::embree::Mesh;
use sim2_ray_scene::lidar::{Lidar, Returns};
use sim2_ray_scene::pattern::Pattern;
use sim2_ray_scene::scene::{Body, Poses, RoundedGeom, Scene};
use sim2_ray_scene::shapes::{Mat3, Rounded};

const IDENTITY: Mat3 = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

/// A cube of half size `half` about the origin, as RayScene triangulates a box.
fn cube(half: f32) -> Mesh {
    let corners: Vec<[f32; 3]> = (0..8)
        .map(|i| {
            [(i >> 2 & 1) as f32, (i >> 1 & 1) as f32, (i & 1) as f32]
                .map(|x| (2.0 * x - 1.0) * half)
        })
        .collect();
    let faces = [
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
    ];
    Mesh::new(&corners, &faces)
}

/// One ray's cast.
fn cast(
    scene: &Scene,
    poses: &Poses,
    origin: [f64; 3],
    direction: [f64; 3],
    max_range: f64,
) -> (f64, [f64; 3]) {
    scene.cast(poses, origin, &[direction], max_range)[0]
}

fn still<'a>() -> Poses<'a> {
    Poses {
        body_pos: &[],
        body_mat: &[],
        plane_pos: &[],
        plane_mat: &[],
        rounded_pos: &[],
        rounded_mat: &[],
    }
}

#[test]
fn a_ray_hits_the_near_face_of_a_box_with_its_normal_facing_back() {
    let scene = Scene {
        fixed: Some(cube(1.0)),
        bodies: vec![],
        planes: vec![],
        rounded: vec![],
    };
    let (dist, normal) = cast(&scene, &still(), [-5.0, 0.2, 0.1], [1.0, 0.0, 0.0], 30.0);
    assert!((dist - 4.0).abs() < 1e-6);
    assert_eq!(normal, [-1.0, 0.0, 0.0]);
    assert_eq!(
        cast(&scene, &still(), [-5.0, 0.2, 0.1], [-1.0, 0.0, 0.0], 30.0).0,
        -1.0
    );
    // Beyond max_range is a miss.
    assert_eq!(
        cast(&scene, &still(), [-5.0, 0.2, 0.1], [1.0, 0.0, 0.0], 3.0).0,
        -1.0
    );
}

#[test]
fn a_moving_body_is_hit_where_its_pose_puts_it_and_the_nearest_hit_wins() {
    let quarter_turn: Mat3 = [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
    let scene = Scene {
        fixed: None,
        bodies: vec![Body {
            mesh: cube(0.5),
            radius: 0.9,
        }],
        planes: vec![[0.0, 0.0, 0.0]],
        rounded: vec![RoundedGeom {
            kind: Rounded::Sphere,
            size: [0.25, 0.0, 0.0],
            radius: 0.25,
        }],
    };
    let poses = Poses {
        body_pos: &[[3.0, 0.0, 1.0]],
        body_mat: &[quarter_turn],
        plane_pos: &[[0.0, 0.0, 0.0]],
        plane_mat: &[IDENTITY],
        rounded_pos: &[[0.0, 3.0, 1.0]],
        rounded_mat: &[IDENTITY],
    };
    let origin = [0.0, 0.0, 1.0];
    let (to_body, normal) = cast(&scene, &poses, origin, [1.0, 0.0, 0.0], 30.0);
    assert!((to_body - 2.5).abs() < 1e-6);
    assert!((normal[0] + 1.0).abs() < 1e-6);
    let (to_sphere, normal) = cast(&scene, &poses, origin, [0.0, 1.0, 0.0], 30.0);
    assert!((to_sphere - 2.75).abs() < 1e-12);
    assert!((normal[1] + 1.0).abs() < 1e-12);
    let down = [0.0, -0.6, -0.8];
    let (to_floor, normal) = cast(&scene, &poses, origin, down, 30.0);
    assert!((to_floor - 1.25).abs() < 1e-12);
    assert_eq!(normal, [0.0, 0.0, 1.0]);
}

#[test]
fn capsules_and_cylinders_are_hit_on_their_sides_and_ends() {
    for (kind, from_above) in [(Rounded::Capsule, 1.5), (Rounded::Cylinder, 1.0)] {
        let scene = Scene {
            fixed: None,
            bodies: vec![],
            planes: vec![],
            rounded: vec![RoundedGeom {
                kind,
                size: [0.5, 1.0, 0.0],
                radius: 2.0,
            }],
        };
        let poses = Poses {
            rounded_pos: &[[0.0; 3]],
            rounded_mat: &[IDENTITY],
            ..still()
        };
        let side = cast(&scene, &poses, [-3.0, 0.0, 0.2], [1.0, 0.0, 0.0], 30.0);
        assert!((side.0 - 2.5).abs() < 1e-12, "{kind:?} side {side:?}");
        let end = cast(&scene, &poses, [0.0, 0.0, 3.0], [0.0, 0.0, -1.0], 30.0);
        assert!(
            (end.0 - (3.0 - from_above)).abs() < 1e-12,
            "{kind:?} end {end:?}"
        );
        assert!((end.1[2] - 1.0).abs() < 1e-12);
    }
}

#[test]
fn the_spinning_pattern_turns_clockwise_one_step_per_fan() {
    let pattern = Pattern::Spinning {
        elevation: vec![0.0, 0.5],
        azimuth_offset: vec![0.0, 0.0],
        azimuth_steps: 4,
    };
    let directions = pattern.directions(0, 4);
    assert!((directions[1][2] - 0.5f64.sin()).abs() < 1e-15);
    assert!(
        (directions[2][1] + 1.0).abs() < 1e-15,
        "a quarter turn clockwise is -y: {:?}",
        directions[2]
    );
    assert_eq!(pattern.directions(2, 2), directions[2..]);
}

fn walls() -> Scene {
    // The sensor inside a 10 m box: every ray returns.
    Scene {
        fixed: Some(cube(5.0)),
        bodies: vec![],
        planes: vec![],
        rounded: vec![],
    }
}

fn returns(noise: f64) -> Returns {
    Returns {
        blind_range: 0.1,
        max_range: 30.0,
        noise_floor_m: noise,
        noise_per_m: 0.0,
        incidence_exponent: 0.5,
        incidence_deg: vec![0.0, 90.0],
        incidence_p_return: vec![1.0, 1.0],
    }
}

fn fan() -> Pattern {
    Pattern::Spinning {
        elevation: vec![-0.3, 0.0, 0.3],
        azimuth_offset: vec![0.0; 3],
        azimuth_steps: 360,
    }
}

#[test]
fn a_noiseless_sweep_lands_on_the_walls_and_thins_by_keep_every() {
    let mut lidar = Lidar::new(fan(), returns(0.0), 1, 7, 0.05);
    let points = lidar.sweep(&walls(), &still(), [0.0, 0.0, 0.0], &IDENTITY, 300, 3);
    assert_eq!(points.len(), 100);
    assert_eq!(lidar.next, 307);
    for point in &points {
        let reach = point[0]
            .abs()
            .max(point[1].abs())
            .max((point[2] + 0.05).abs());
        assert!((reach - 5.0).abs() < 1e-5, "{point:?}");
    }
    // Thinned from global index 7, the first kept point is index 9.
    let first = fan().directions(9, 1)[0];
    assert!((points[0][1] as f64 / points[0][0] as f64 - first[1] / first[0]).abs() < 1e-6);
}

#[test]
fn range_noise_has_the_model_spread_and_a_seed_repeats_it() {
    let sweep = |seed| {
        Lidar::new(fan(), returns(0.02), seed, 0, 0.0).sweep(
            &walls(),
            &still(),
            [0.0; 3],
            &IDENTITY,
            3000,
            1,
        )
    };
    let (a, b, c) = (sweep(3), sweep(3), sweep(4));
    assert_eq!(a, b);
    assert_ne!(a, c);
    // Straight ahead at the walls, the range error is the floor over sqrt(cos incidence).
    let errors: Vec<f64> = a
        .iter()
        .zip(fan().directions(0, 3000))
        .filter(|(_, d)| d[2] == 0.0 && d[0].abs() > 0.999)
        .map(|(p, d)| (p[0] as f64 / d[0]) - 5.0 / d[0].abs())
        .collect();
    let spread = (errors.iter().map(|e| e * e).sum::<f64>() / errors.len() as f64).sqrt();
    assert!(
        errors.len() > 10 && (spread - 0.02).abs() < 0.01,
        "{} errors, spread {spread}",
        errors.len()
    );
}

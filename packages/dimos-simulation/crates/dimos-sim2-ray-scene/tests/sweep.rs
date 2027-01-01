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

use sim2_ray_scene::embree::Mesh;
use sim2_ray_scene::scene::{Body, Poses, RoundedGeom, Scene};
use sim2_ray_scene::shapes::{Mat3, Rounded};

const IDENTITY: Mat3 = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

/// A cube of half size `half` about the origin, as RayScene triangulates a box.
fn cube(half: f32) -> Mesh {
    let corners: Vec<[f32; 3]> = (0..8)
        .map(|corner| {
            [
                (corner >> 2 & 1) as f32,
                (corner >> 1 & 1) as f32,
                (corner & 1) as f32,
            ]
            .map(|side| (2.0 * side - 1.0) * half)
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
    Mesh::new(&corners, &faces).expect("the cube's faces name its corners")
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
fn hits_a_small_sphere_at_range() {
    let scene = Scene {
        fixed: None,
        bodies: vec![],
        planes: vec![],
        rounded: vec![RoundedGeom {
            kind: Rounded::Sphere,
            size: [0.005, 0.0, 0.0],
            radius: 0.005,
        }],
    };
    let posed = Poses {
        rounded_pos: &[[30.0, 0.0, 0.0]],
        rounded_mat: &[IDENTITY],
        ..still()
    };
    let forward = [1.0, 0.0, 0.0];
    let hit = cast(&scene, &posed, [0.0; 3], forward, 40.0);
    assert!((hit.0 - 29.995).abs() < 1e-8, "{hit:?}");
    assert_eq!(
        cast(&scene, &posed, [0.0, 0.006, 0.0], forward, 40.0).0,
        -1.0
    );
}

#[test]
fn a_face_past_the_last_vertex_is_refused() {
    let vertices = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
    assert!(Mesh::new(&vertices, &[[0, 1, 2]]).is_ok());
    let refused = Mesh::new(&vertices, &[[0, 1, 3]]);
    assert_eq!(
        refused.err().as_deref(),
        Some("a face names a vertex the mesh does not have")
    );
}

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

//! Unit tests for voxel downsampling, ICP (recovers a known transform) and normal-scatter degeneracy.

#![allow(clippy::needless_range_loop)]

use dimos_gsc_pgo::closure_check::connection_fit::{icp, IcpParams};
use dimos_gsc_pgo::mat3;
use dimos_gsc_pgo::pointcloud::{voxel_downsample, KdTree};
use dimos_gsc_pgo::closure_check::uniqueness::degeneracy;

#[test]
fn voxel_downsample_emits_per_voxel_centroids() {
    let cloud = vec![
        // voxel (0,0,0): centroid (0.2, 0.3, 0.4)
        [0.1, 0.1, 0.1],
        [0.3, 0.5, 0.7],
        // voxel (1,0,0): a lone point survives untouched
        [1.5, 0.25, 0.75],
        // voxel (-1,0,0): floor, not truncation toward zero
        [-0.5, 0.5, 0.5],
    ];
    let out = voxel_downsample(&cloud, 1.0);
    assert_eq!(out.len(), 3);
    let find = |x: f32| {
        out.iter()
            .find(|p| (p[0] - x).abs() < 1e-6)
            .copied()
            .unwrap()
    };
    let c0 = find(0.2);
    assert!(
        (c0[1] - 0.3).abs() < 1e-6 && (c0[2] - 0.4).abs() < 1e-6,
        "centroid, not voxel center: {c0:?}"
    );
    let c1 = find(1.5);
    assert!((c1[1] - 0.25).abs() < 1e-6 && (c1[2] - 0.75).abs() < 1e-6);
    let c2 = find(-0.5);
    assert!(
        (c2[1] - 0.5).abs() < 1e-6,
        "negative coords bin by floor: {c2:?}"
    );
    // resolution <= 0 passes through
    assert_eq!(voxel_downsample(&cloud, 0.0).len(), cloud.len());
}

/// Three orthogonal regular wall grids (floor, y=0, x=0).
fn synthetic_corner_cloud() -> Vec<[f32; 3]> {
    let mut cloud = Vec::new();
    for i in 0..20 {
        for j in 0..20 {
            let a = i as f32 * 0.25;
            let b = j as f32 * 0.25;
            cloud.push([a, b, 0.0]); // floor z=0
            cloud.push([a, 0.0, b]); // wall y=0
            cloud.push([0.0, a, b]); // wall x=0
        }
    }
    cloud
}

/// A seeded pseudo-random three-wall cloud (a regular lattice makes ICP correspondences alias).
fn scattered_corner_cloud() -> Vec<[f32; 3]> {
    let mut state = 42u64;
    let mut next = move || {
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (((state >> 33) as f32) / (u32::MAX >> 1) as f32, state)
    };
    let mut cloud = Vec::new();
    for _ in 0..1200 {
        let (u, _) = next();
        let (v, _) = next();
        let (w, s) = next();
        let (u, v) = (u * 5.0, v * 5.0);
        match (s >> 7) % 3 {
            0 => cloud.push([u, v, 0.05 * w]), // floor
            1 => cloud.push([u, 0.05 * w, v]), // wall y=0
            _ => cloud.push([0.05 * w, u, v]), // wall x=0
        }
    }
    cloud
}

#[test]
fn icp_recovers_known_transform() {
    let source = scattered_corner_cloud();
    let rotation_true = mat3::rot_z(0.12);
    let translation_true = [0.35, -0.25, 0.15];
    let target =
        dimos_gsc_pgo::pointcloud::transform_cloud(&source, &rotation_true, &translation_true);

    let result = icp(
        &source,
        &target,
        &KdTree::build(&target),
        &mat3::identity(),
        &[0.0; 3],
        &IcpParams {
            max_iterations: 50,
            max_correspondence_distance: 10.0,
            inlier_squared_distance: 0.15,
            point_to_plane: true,
            normal_squared_radius: 0.03,
            settled_motion: 0.0,
        },
    );
    assert!(result.converged, "ICP must converge on a clean pair");
    assert!(
        result.fitness < 1e-4,
        "near-exact alignment: fitness {}",
        result.fitness
    );
    let rot_err = mat3::angular_distance(&result.rotation, &rotation_true);
    assert!(rot_err < 1e-3, "rotation recovered: err {rot_err} rad");
    let translation_err = mat3::norm(&mat3::sub(&result.translation, &translation_true));
    assert!(
        translation_err < 1e-2,
        "translation recovered: err {translation_err} m"
    );
}

#[test]
fn cloud_degeneracy_separates_planes_from_corners() {
    let mut plane = Vec::new();
    for i in 0..30 {
        for j in 0..30 {
            plane.push([i as f32 * 0.2, j as f32 * 0.2, 0.0]);
        }
    }
    let e_min = degeneracy(&plane, 0.15);
    assert!(
        (0.0..0.01).contains(&e_min),
        "flat plane is degenerate: e_min {e_min}"
    );

    let corner = synthetic_corner_cloud();
    let e_min = degeneracy(&corner, 0.15);
    assert!(
        e_min > 0.15,
        "corner scene constrains all axes: e_min {e_min}"
    );

    // no point with the 3 neighbours a plane needs -> the -1 sentinel
    assert_eq!(degeneracy(&plane[..2], 0.15), -1.0);
}

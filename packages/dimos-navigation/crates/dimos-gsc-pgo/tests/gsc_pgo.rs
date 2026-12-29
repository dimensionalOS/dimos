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

//! Unit tests for voxel downsampling and ICP (recovers a known transform).

#![allow(clippy::needless_range_loop)]

use dimos_gsc_pgo::closure_check::connection_fit::{icp, IcpParams};
use dimos_gsc_pgo::mat3;
use dimos_gsc_pgo::pointcloud::{voxel_downsample, KdTree};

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
    let find = |target_x: f32| {
        out.iter()
            .find(|point| (point[0] - target_x).abs() < 1e-6)
            .copied()
            .unwrap()
    };
    let origin_voxel_centroid = find(0.2);
    assert!(
        (origin_voxel_centroid[1] - 0.3).abs() < 1e-6
            && (origin_voxel_centroid[2] - 0.4).abs() < 1e-6,
        "centroid, not voxel center: {origin_voxel_centroid:?}"
    );
    let lone_point_centroid = find(1.5);
    assert!(
        (lone_point_centroid[1] - 0.25).abs() < 1e-6
            && (lone_point_centroid[2] - 0.75).abs() < 1e-6
    );
    let negative_voxel_centroid = find(-0.5);
    assert!(
        (negative_voxel_centroid[1] - 0.5).abs() < 1e-6,
        "negative coords bin by floor: {negative_voxel_centroid:?}"
    );
    // resolution <= 0 passes through
    assert_eq!(voxel_downsample(&cloud, 0.0).len(), cloud.len());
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
        let (axis_a, _) = next();
        let (axis_b, _) = next();
        let (wall_offset, wall_selector) = next();
        let (axis_a, axis_b) = (axis_a * 5.0, axis_b * 5.0);
        match (wall_selector >> 7) % 3 {
            0 => cloud.push([axis_a, axis_b, 0.05 * wall_offset]), // floor
            1 => cloud.push([axis_a, 0.05 * wall_offset, axis_b]), // wall y=0
            _ => cloud.push([0.05 * wall_offset, axis_a, axis_b]), // wall x=0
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
        &KdTree::build(
            &target,
            dimos_gsc_pgo::gsc_pgo::Config::default().kd_tree_leaf_points,
        ),
        &mat3::identity(),
        &[0.0; 3],
        &IcpParams {
            max_iterations: 50,
            max_correspondence_distance: 10.0,
            inlier_squared_distance: 0.15,
            point_to_plane: true,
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

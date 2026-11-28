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

//! Stage 3's degeneracy gate (uniqueness): is this scan distinctive enough to place, measured on the scan alone (descriptor
//! occupancy in `similarity_discovery`, geometric degeneracy here); uniqueness vs the current map is not measured.

use rayon::prelude::*;

use crate::closure_check::connection_fit::least_spread_direction;
use crate::mat3;
use crate::pointcloud::KdTree;

/// Normal spread (smallest scatter eigenvalue / trace): ~0 = corridor/plane (ICP can slide), 1/3 = max; -1 without a
/// normal. A point's normal is the least-spread direction of the points within `squared_radius` (its grid neighbourhood,
/// `connection_fit::grid_neighbourhood`) when they are at least the 3 a plane needs.
pub fn degeneracy(cloud: &[[f32; 3]], squared_radius: f64) -> f32 {
    let tree = KdTree::build(cloud);
    let normals: Vec<[f64; 3]> = cloud
        .par_iter()
        .filter_map(|p| {
            let neighbours = tree.within(p, squared_radius as f32);
            if neighbours.len() < 3 {
                return None;
            }
            Some(least_spread_direction(cloud, &neighbours))
        })
        .collect();
    if normals.is_empty() {
        return -1.0;
    }
    let mut scatter = [[0.0; 3]; 3];
    for n in &normals {
        for a in 0..3 {
            for b in 0..3 {
                scatter[a][b] += n[a] * n[b];
            }
        }
    }
    let (values, _) = mat3::jacobi_eigen(scatter);
    (values[0] / (values[0] + values[1] + values[2])) as f32
}

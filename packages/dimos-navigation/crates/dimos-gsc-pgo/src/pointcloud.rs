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

//! Point clouds and the k-d tree every stage shares.

use crate::mat3::{self, Mat3, Vec3};

/// Body/global-frame cloud: xyz as f32 (nothing in the PGO core reads intensity).
pub type PointCloud = Vec<[f32; 3]>;

/// p' = rotation*p + translation, computed in f64.
pub fn transform_cloud(cloud: &[[f32; 3]], rotation: &Mat3, translation: &Vec3) -> PointCloud {
    cloud
        .iter()
        .map(|point| {
            let point_f64 = [point[0] as f64, point[1] as f64, point[2] as f64];
            let out = mat3::add(&mat3::mat_vec(rotation, &point_f64), translation);
            [out[0] as f32, out[1] as f32, out[2] as f32]
        })
        .collect()
}

/// The planar range within which `share` of a scan's points lie (0.0 if empty): how far the scan reaches.
pub fn reach(points: &[[f32; 3]], share: f64) -> f64 {
    let mut ranges: Vec<f64> = points
        .iter()
        .map(|point| ((point[0] as f64).powi(2) + (point[1] as f64).powi(2)).sqrt())
        .filter(|range| *range > 0.0)
        .collect();
    if ranges.is_empty() {
        return 0.0;
    }
    let index = ((ranges.len() - 1) as f64 * share).round() as usize;
    *ranges.select_nth_unstable_by(index, f64::total_cmp).1
}

/// Voxel downsample (cubic `leaf`, m; <= 0 = no-op): one centroid per occupied cell, ordered by (z, y, x) cell.
pub fn voxel_downsample(cloud: &[[f32; 3]], leaf: f64) -> PointCloud {
    if leaf <= 0.0 || cloud.is_empty() {
        return cloud.to_vec();
    }
    let inv_leaf = (1.0 / leaf) as f32;
    let mut cells: std::collections::HashMap<(i64, i64, i64), ([f32; 3], u32)> =
        std::collections::HashMap::new();
    for point in cloud {
        if !point[0].is_finite() || !point[1].is_finite() || !point[2].is_finite() {
            continue;
        }
        let key = (
            (point[0] * inv_leaf).floor() as i64,
            (point[1] * inv_leaf).floor() as i64,
            (point[2] * inv_leaf).floor() as i64,
        );
        let entry = cells.entry(key).or_insert(([0.0; 3], 0));
        entry.0[0] += point[0];
        entry.0[1] += point[1];
        entry.0[2] += point[2];
        entry.1 += 1;
    }
    let mut keys: Vec<(i64, i64, i64)> = cells.keys().copied().collect();
    keys.sort_by_key(|&(cell_x, cell_y, cell_z)| (cell_z, cell_y, cell_x));
    keys.iter()
        .map(|key| {
            let (sum, count) = cells[key];
            let cell_count = count as f32;
            [
                sum[0] / cell_count,
                sum[1] / cell_count,
                sum[2] / cell_count,
            ]
        })
        .collect()
}

struct KdNode {
    /// Index into the original point array.
    point: u32,
    axis: u8,
    left: i32,
    right: i32,
}

/// Exact 3-D kd-tree (median split, branch-and-bound queries); distances are squared.
pub struct KdTree {
    points: Vec<[f32; 3]>,
    nodes: Vec<KdNode>,
    root: i32,
    /// The same points in contiguous leaf buckets, for cache-friendly `nearest` (most of ICP's time).
    buckets: BucketTree,
}

/// Points reordered so each leaf's (<= `Config::kd_tree_leaf_points`) sit together; `original[i]` is `points[i]`'s index in the input cloud.
#[derive(Default)]
struct BucketTree {
    points: Vec<[f32; 3]>,
    original: Vec<u32>,
    nodes: Vec<BucketNode>,
}

/// An inner node splits on `axis` at `split` (children `left`, `right`); a leaf holds points[start..end].
struct BucketNode {
    axis: u8,
    split: f32,
    left: u32,
    right: u32,
    start: u32,
    end: u32,
}

impl BucketTree {
    fn build(points: &[[f32; 3]], leaf_points: usize) -> BucketTree {
        let mut indices: Vec<u32> = (0..points.len() as u32).collect();
        let mut tree = BucketTree::default();
        if !points.is_empty() {
            tree.build_node(points, &mut indices, 0, leaf_points);
        }
        tree.points = indices
            .iter()
            .map(|&index| points[index as usize])
            .collect();
        tree.original = indices;
        tree
    }
    /// Build the node over indices[..], which start at `offset` in the final order; returns its index.
    fn build_node(
        &mut self,
        points: &[[f32; 3]],
        indices: &mut [u32],
        offset: usize,
        leaf_points: usize,
    ) -> u32 {
        let node = self.nodes.len() as u32;
        self.nodes.push(BucketNode {
            axis: 0,
            split: 0.0,
            left: 0,
            right: 0,
            start: offset as u32,
            end: (offset + indices.len()) as u32,
        });
        if indices.len() <= leaf_points {
            return node;
        }
        // split the widest axis at its median
        let mut low = [f32::MAX; 3];
        let mut high = [f32::MIN; 3];
        for &point_index in indices.iter() {
            for axis_index in 0..3 {
                low[axis_index] = low[axis_index].min(points[point_index as usize][axis_index]);
                high[axis_index] = high[axis_index].max(points[point_index as usize][axis_index]);
            }
        }
        let axis = (0..3)
            .max_by(|&first_axis, &second_axis| {
                (high[first_axis] - low[first_axis])
                    .total_cmp(&(high[second_axis] - low[second_axis]))
            })
            .unwrap_or(0);
        let mid = indices.len() / 2;
        indices.select_nth_unstable_by(mid, |&first_index, &second_index| {
            points[first_index as usize][axis].total_cmp(&points[second_index as usize][axis])
        });
        let split = points[indices[mid] as usize][axis];
        let (left_half, right_half) = indices.split_at_mut(mid);
        let left = self.build_node(points, left_half, offset, leaf_points);
        let right = self.build_node(points, right_half, offset + mid, leaf_points);
        let current_node = &mut self.nodes[node as usize];
        (
            current_node.axis,
            current_node.split,
            current_node.left,
            current_node.right,
        ) = (axis as u8, split, left, right);
        node
    }
    /// Nearest point: (index in the built-from cloud, squared distance).
    fn nearest(&self, query: &[f32; 3]) -> Option<(usize, f32)> {
        if self.nodes.is_empty() {
            return None;
        }
        let mut best = (u32::MAX, f32::MAX);
        // nodes still to visit, each with the squared distance from the query to its side of the parent's split
        let mut stack: [(u32, f32); 64] = [(0, 0.0); 64];
        let mut depth = 1;
        while depth > 0 {
            depth -= 1;
            let (index, bound) = stack[depth];
            if bound >= best.1 {
                continue;
            }
            let node = &self.nodes[index as usize];
            if node.left == 0 && node.right == 0 {
                for point_index in node.start..node.end {
                    let distance_squared = sq_dist(&self.points[point_index as usize], query);
                    if distance_squared < best.1 {
                        best = (point_index, distance_squared);
                    }
                }
                continue;
            }
            let delta = query[node.axis as usize] - node.split;
            let (near, far) = if delta < 0.0 {
                (node.left, node.right)
            } else {
                (node.right, node.left)
            };
            // the far side first, so the near side is searched next and tightens the bound
            stack[depth] = (far, delta * delta);
            stack[depth + 1] = (near, bound);
            depth += 2;
        }
        (best.0 != u32::MAX).then(|| (self.original[best.0 as usize] as usize, best.1))
    }
}

impl KdTree {
    /// `leaf_points`: max points per leaf bucket (`Config::kd_tree_leaf_points`).
    pub fn build(points: &[[f32; 3]], leaf_points: usize) -> KdTree {
        let mut tree = KdTree {
            points: points.to_vec(),
            nodes: Vec::with_capacity(points.len()),
            root: -1,
            buckets: BucketTree::build(points, leaf_points),
        };
        let mut indices: Vec<u32> = (0..points.len() as u32).collect();
        tree.root = tree.build_recursive(&mut indices, 0);
        tree
    }

    fn build_recursive(&mut self, indices: &mut [u32], depth: usize) -> i32 {
        if indices.is_empty() {
            return -1;
        }
        let axis = (depth % 3) as u8;
        let mid = indices.len() / 2;
        indices.select_nth_unstable_by(mid, |&first_index, &second_index| {
            self.points[first_index as usize][axis as usize]
                .partial_cmp(&self.points[second_index as usize][axis as usize])
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let point = indices[mid];
        let node_index = self.nodes.len() as i32;
        self.nodes.push(KdNode {
            point,
            axis,
            left: -1,
            right: -1,
        });
        let (left_slice, rest) = indices.split_at_mut(mid);
        let right_slice = &mut rest[1..];
        let left = self.build_recursive(left_slice, depth + 1);
        let right = self.build_recursive(right_slice, depth + 1);
        self.nodes[node_index as usize].left = left;
        self.nodes[node_index as usize].right = right;
        node_index
    }

    pub fn len(&self) -> usize {
        self.points.len()
    }
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    /// Nearest neighbour: `(point_index, squared_distance)`.
    pub fn nearest(&self, query: &[f32; 3]) -> Option<(usize, f32)> {
        self.buckets.nearest(query)
    }

    /// k nearest neighbours, ascending by squared distance (includes the query if in the cloud; ties keep the earlier find).
    pub fn knn(&self, query: &[f32; 3], neighbor_count: usize) -> Vec<(usize, f32)> {
        if self.root < 0 || neighbor_count == 0 {
            return Vec::new();
        }
        // The k best (sq_dist, index), kept sorted ascending.
        let mut best: Vec<(f32, usize)> = Vec::with_capacity(neighbor_count + 1);
        self.knn_recursive(self.root, query, neighbor_count, &mut best);
        best.iter()
            .map(|&(distance, index)| (index, distance))
            .collect()
    }

    fn knn_recursive(
        &self,
        node_index: i32,
        query: &[f32; 3],
        neighbor_count: usize,
        best: &mut Vec<(f32, usize)>,
    ) {
        let node = &self.nodes[node_index as usize];
        let node_point = &self.points[node.point as usize];
        let distance_squared = sq_dist(node_point, query);
        if best.len() < neighbor_count || distance_squared < best[best.len() - 1].0 {
            // Insert in order; equal distances go after existing entries.
            let pos = best.partition_point(|&(bd, _)| bd <= distance_squared);
            best.insert(pos, (distance_squared, node.point as usize));
            best.truncate(neighbor_count);
        }
        let axis = node.axis as usize;
        let delta = query[axis] - node_point[axis];
        let (near, far) = if delta < 0.0 {
            (node.left, node.right)
        } else {
            (node.right, node.left)
        };
        if near >= 0 {
            self.knn_recursive(near, query, neighbor_count, best);
        }
        let worst = if best.len() < neighbor_count {
            f32::MAX
        } else {
            best[best.len() - 1].0
        };
        if far >= 0 && delta * delta <= worst {
            self.knn_recursive(far, query, neighbor_count, best);
        }
    }
}

/// A nearest-neighbour index over a point array: one `KdTree`, or a `KdForest` that grows without rebuilding.
pub trait NearestIndex: Sync {
    /// Nearest neighbour: `(point_index, squared_distance)`.
    fn nearest(&self, query: &[f32; 3]) -> Option<(usize, f32)>;
    /// k nearest neighbours, ascending by squared distance.
    fn knn(&self, query: &[f32; 3], neighbor_count: usize) -> Vec<(usize, f32)>;
}

impl NearestIndex for KdTree {
    fn nearest(&self, query: &[f32; 3]) -> Option<(usize, f32)> {
        KdTree::nearest(self, query)
    }
    fn knn(&self, query: &[f32; 3], neighbor_count: usize) -> Vec<(usize, f32)> {
        KdTree::knn(self, query, neighbor_count)
    }
}

/// A growing cloud on O(log n) k-d trees, merging the newest two while older <= 2x newer; indices follow `points()`.
#[derive(Default)]
pub struct KdForest {
    points: Vec<[f32; 3]>,
    /// (first point index, tree over points[first..first + size])
    trees: Vec<(usize, KdTree)>,
}

impl KdForest {
    pub fn points(&self) -> &[[f32; 3]] {
        &self.points
    }
    pub fn push(&mut self, new: &[[f32; 3]], leaf_points: usize) {
        if new.is_empty() {
            return;
        }
        let first = self.points.len();
        self.points.extend_from_slice(new);
        self.trees.push((first, KdTree::build(new, leaf_points)));
        while self.trees.len() >= 2 {
            let tree_count = self.trees.len();
            let (older, newer) = (
                self.trees[tree_count - 2].1.len(),
                self.trees[tree_count - 1].1.len(),
            );
            if older > 2 * newer {
                break;
            }
            self.trees.pop();
            let (start, _) = self.trees.pop().unwrap();
            self.trees
                .push((start, KdTree::build(&self.points[start..], leaf_points)));
        }
    }
}

impl NearestIndex for KdForest {
    fn nearest(&self, query: &[f32; 3]) -> Option<(usize, f32)> {
        self.trees
            .iter()
            .filter_map(|(first, tree)| {
                tree.nearest(query)
                    .map(|(index, distance)| (first + index, distance))
            })
            .min_by(|first_result, second_result| first_result.1.total_cmp(&second_result.1))
    }
    fn knn(&self, query: &[f32; 3], neighbor_count: usize) -> Vec<(usize, f32)> {
        let mut all: Vec<(usize, f32)> = self
            .trees
            .iter()
            .flat_map(|(first, tree)| {
                tree.knn(query, neighbor_count)
                    .into_iter()
                    .map(move |(index, distance)| (first + index, distance))
            })
            .collect();
        all.sort_by(|first_result, second_result| first_result.1.total_cmp(&second_result.1));
        all.truncate(neighbor_count);
        all
    }
}

#[inline]
fn sq_dist(first_point: &[f32; 3], second_point: &[f32; 3]) -> f32 {
    let dx = first_point[0] - second_point[0];
    let dy = first_point[1] - second_point[1];
    let dz = first_point[2] - second_point[2];
    dx * dx + dy * dy + dz * dz
}

#[cfg(test)]
mod bucket_tree_tests {
    use super::KdTree;

    /// The bucket tree finds the brute-force nearest distance, on a voxel grid's equal coordinates and far queries.
    #[test]
    fn nearest_matches_brute_force() {
        let mut seed = 12345u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 33) as f32 / (1u64 << 31) as f32
        };
        let cloud: Vec<[f32; 3]> = (0..5000)
            .map(|_| {
                [
                    (next() * 40.0).round() * 0.1,
                    (next() * 40.0).round() * 0.1,
                    (next() * 10.0).round() * 0.1,
                ]
            })
            .collect();
        let tree = KdTree::build(
            &cloud,
            crate::gsc_pgo::Config::default().kd_tree_leaf_points,
        );
        for _ in 0..2000 {
            let query = [
                next() * 30.0 - 13.0,
                next() * 30.0 - 13.0,
                next() * 6.0 - 1.0,
            ];
            let (index, distance) = tree.nearest(&query).unwrap();
            let brute = cloud
                .iter()
                .map(|point| super::sq_dist(point, &query))
                .fold(f32::MAX, f32::min);
            assert_eq!(distance, brute);
            assert_eq!(super::sq_dist(&cloud[index], &query), distance);
        }
    }
}

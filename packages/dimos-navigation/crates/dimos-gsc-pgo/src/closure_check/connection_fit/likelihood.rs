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

//! A fit's likelihood ratio (per point half-normal at the clouds' thickness vs uniform), and range images for seen-through misses.

use rayon::prelude::*;

use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::{KdTree, NearestIndex};

/// (median local thickness, median NN spacing) in meters over about `samples` evenly strided points.
pub fn noise_and_spacing(
    cloud: &[[f32; 3]],
    tree: &impl NearestIndex,
    samples: usize,
) -> (f64, f64) {
    let step = (cloud.len() / samples.max(1)).max(1);
    let (mut thickness, mut gaps) = (Vec::new(), Vec::new());
    for point in cloud.iter().step_by(step) {
        let neighbours = tree.knn(point, super::SURFACE_PATCH);
        if let Some(&(_, squared_distance)) = neighbours.get(1) {
            gaps.push((squared_distance as f64).sqrt());
        }
        if neighbours.len() >= 3 {
            thickness.push(least_spread(cloud, &neighbours).max(0.0).sqrt());
        }
    }
    let median = |mut values: Vec<f64>| {
        values.sort_by(f64::total_cmp);
        values.get(values.len() / 2).copied().unwrap_or(0.0)
    };
    (median(thickness), median(gaps))
}

/// The variance of `neighbours` along their least-spread direction.
fn least_spread(cloud: &[[f32; 3]], neighbours: &[(usize, f32)]) -> f64 {
    let count = neighbours.len() as f64;
    let mut mean = [0.0; 3];
    for &(index, _) in neighbours {
        for axis in 0..3 {
            mean[axis] += cloud[index][axis] as f64 / count;
        }
    }
    let mut covariance = [[0.0; 3]; 3];
    for &(index, _) in neighbours {
        let deviation = [0, 1, 2].map(|axis| cloud[index][axis] as f64 - mean[axis]);
        for row in 0..3 {
            for col in 0..3 {
                covariance[row][col] += deviation[row] * deviation[col] / count;
            }
        }
    }
    mat3::jacobi_eigen(covariance).0[0]
}

/// The least-spread direction (unit surface normal) of `neighbours`.
pub(crate) fn least_spread_direction(cloud: &[[f32; 3]], neighbours: &[(usize, f32)]) -> [f64; 3] {
    let count = neighbours.len() as f64;
    let mut mean = [0.0; 3];
    for &(index, _) in neighbours {
        for axis in 0..3 {
            mean[axis] += cloud[index][axis] as f64 / count;
        }
    }
    let mut covariance = [[0.0; 3]; 3];
    for &(index, _) in neighbours {
        let deviation = [0, 1, 2].map(|axis| cloud[index][axis] as f64 - mean[axis]);
        for row in 0..3 {
            for col in 0..3 {
                covariance[row][col] += deviation[row] * deviation[col] / count;
            }
        }
    }
    let vectors = mat3::jacobi_eigen(covariance).1;
    [vectors[0][0], vectors[1][0], vectors[2][0]]
}

/// Sensor-frame spherical range image of a scan (nearest return per bin, ~one bin per point; 0 = no return).
pub struct RangeBins {
    step: f64,
    azimuth_bins: usize,
    elevation_bins: usize,
    ranges: Vec<f32>,
}

impl RangeBins {
    pub fn build(body: &[[f32; 3]]) -> RangeBins {
        let step = (4.0 * std::f64::consts::PI / body.len().max(1) as f64).sqrt();
        let azimuth_bins = (2.0 * std::f64::consts::PI / step).ceil().max(1.0) as usize;
        let elevation_bins = (std::f64::consts::PI / step).ceil().max(1.0) as usize;
        let mut bins = RangeBins {
            step,
            azimuth_bins,
            elevation_bins,
            ranges: vec![0.0; azimuth_bins * elevation_bins],
        };
        for point in body {
            let point = point.map(|component| component as f64);
            if let Some((bin, range)) = bins.bin(&point) {
                let stored = &mut bins.ranges[bin];
                if *stored == 0.0 || (range as f32) < *stored {
                    *stored = range as f32;
                }
            }
        }
        bins
    }
    fn bin(&self, point: &[f64; 3]) -> Option<(usize, f64)> {
        let range = mat3::norm(point);
        if range == 0.0 {
            return None;
        }
        let azimuth = point[1].atan2(point[0]) + std::f64::consts::PI;
        let elevation = (point[2] / range).clamp(-1.0, 1.0).acos();
        let azimuth_bin = ((azimuth / self.step) as usize).min(self.azimuth_bins - 1);
        let elevation_bin = ((elevation / self.step) as usize).min(self.elevation_bins - 1);
        Some((elevation_bin * self.azimuth_bins + azimuth_bin, range))
    }
}

/// A scan's `RangeBins` placed at its pose (world).
pub struct RangeImage {
    world_to_sensor: Mat3,
    origin: Vec3,
    bins: std::sync::Arc<RangeBins>,
}

impl RangeImage {
    pub fn at(bins: std::sync::Arc<RangeBins>, rotation: &Mat3, origin: &Vec3) -> RangeImage {
        RangeImage {
            world_to_sensor: mat3::transpose(rotation),
            origin: *origin,
            bins,
        }
    }
    fn bin(&self, point: &[f64; 3]) -> Option<(usize, f64)> {
        self.bins.bin(point)
    }
    /// Whether this scan's return in `point`'s direction is farther than `point` by more than bin width + `width`.
    pub fn sees_through(&self, point: &[f32; 3], width: f64) -> bool {
        let sensor_point = mat3::mat_vec(
            &self.world_to_sensor,
            &mat3::sub(&point.map(|component| component as f64), &self.origin),
        );
        let Some((bin, range)) = self.bin(&sensor_point) else {
            return false;
        };
        let surface = self.bins.ranges[bin] as f64;
        surface > 0.0 && range < surface - (surface * self.bins.step + width)
    }
}

/// `likelihood_ratio`'s scale: the wrong placement's reach (m), the inlier cut (m²), noise samples, kd-tree leaf size.
pub struct LikelihoodScale {
    pub reach: f64,
    pub inlier_squared_distance: f64,
    pub samples: usize,
    pub leaf_points: usize,
}

/// (mean log ratio/point, half-normal vs uniform-to-`reach`; points; width); `visible`: only inliers + seen-through points.
pub fn likelihood_ratio(
    source: &[[f32; 3]],
    target: &[[f32; 3]],
    target_tree: &impl NearestIndex,
    scale: &LikelihoodScale,
    visible: Option<&[RangeImage]>,
) -> (f64, usize, f64) {
    let &LikelihoodScale {
        reach,
        inlier_squared_distance,
        samples,
        leaf_points,
    } = scale;
    if source.len() < 3 || target.len() < 3 {
        return (f64::NEG_INFINITY, 0, f64::NAN);
    }
    let source_tree = KdTree::build(source, leaf_points);
    let (source_noise, source_gap) = noise_and_spacing(source, &source_tree, samples);
    let (target_noise, target_gap) = noise_and_spacing(target, target_tree, samples);
    let magnitude = (source
        .iter()
        .map(|point| {
            point
                .iter()
                .map(|&component| (component as f64).powi(2))
                .sum::<f64>()
        })
        .sum::<f64>()
        / source.len() as f64)
        .sqrt();
    let width = source_noise
        .hypot(target_noise)
        .hypot(source_gap.max(target_gap) / 2.0)
        .max(f32::EPSILON as f64 * magnitude / 12f64.sqrt());
    let log_good_peak = (2.0 / (width * (2.0 * std::f64::consts::PI).sqrt())).ln();
    let log_bad = (1.0 / reach).ln();
    let ratios: Vec<f64> = source
        .par_iter()
        .filter_map(|point| {
            let squared = target_tree.nearest(point)?.1 as f64;
            let distance = match visible {
                Some(views) => {
                    if squared > inlier_squared_distance
                        && !views.iter().any(|view| view.sees_through(point, width))
                    {
                        return None;
                    }
                    squared.sqrt().min(reach)
                }
                None => Some(squared.sqrt()).filter(|&distance| distance < reach)?,
            };
            Some(log_good_peak - distance * distance / (2.0 * width * width) - log_bad)
        })
        .collect();
    if ratios.is_empty() {
        return (f64::NEG_INFINITY, 0, width);
    }
    (
        ratios.iter().sum::<f64>() / ratios.len() as f64,
        ratios.len(),
        width,
    )
}

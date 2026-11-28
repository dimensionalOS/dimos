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

//! The likelihood ratio a fit's evidence is: per point half-normal at the clouds' combined thickness vs uniform out to
//! the match distance, and the range images that tell a miss seen through from one never seen.

use rayon::prelude::*;

use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::{KdTree, NearestIndex};

/// (median local thickness, median NN spacing) in meters over about `samples` evenly strided points: a point's thickness
/// is the sd along the least-spread direction of the points within `squared_radius` of it (its grid neighbourhood,
/// `grid_neighbourhood`), when they are at least the 3 a plane needs.
pub fn noise_and_spacing(cloud: &[[f32; 3]], tree: &impl NearestIndex, squared_radius: f64, samples: usize) -> (f64, f64) {
    let step = (cloud.len() / samples.max(1)).max(1);
    let (mut thickness, mut gaps) = (Vec::new(), Vec::new());
    for p in cloud.iter().step_by(step) {
        if let Some(&(_, d)) = tree.knn(p, 2).get(1) {
            gaps.push((d as f64).sqrt());
        }
        let neighbours = tree.within(p, squared_radius as f32);
        if neighbours.len() >= 3 {
            thickness.push(least_spread(cloud, &neighbours).max(0.0).sqrt());
        }
    }
    let median = |mut v: Vec<f64>| {
        v.sort_by(f64::total_cmp);
        v.get(v.len() / 2).copied().unwrap_or(0.0)
    };
    (median(thickness), median(gaps))
}

/// The variance of `neighbours` along their least-spread direction.
fn least_spread(cloud: &[[f32; 3]], neighbours: &[(usize, f32)]) -> f64 {
    let n = neighbours.len() as f64;
    let mut mean = [0.0; 3];
    for &(i, _) in neighbours {
        for k in 0..3 {
            mean[k] += cloud[i][k] as f64 / n;
        }
    }
    let mut covariance = [[0.0; 3]; 3];
    for &(i, _) in neighbours {
        let d = [0, 1, 2].map(|k| cloud[i][k] as f64 - mean[k]);
        for a in 0..3 {
            for b in 0..3 {
                covariance[a][b] += d[a] * d[b] / n;
            }
        }
    }
    mat3::jacobi_eigen(covariance).0[0]
}

/// The least-spread direction (unit surface normal) of `neighbours`.
pub(crate) fn least_spread_direction(cloud: &[[f32; 3]], neighbours: &[(usize, f32)]) -> [f64; 3] {
    let n = neighbours.len() as f64;
    let mut mean = [0.0; 3];
    for &(i, _) in neighbours {
        for k in 0..3 {
            mean[k] += cloud[i][k] as f64 / n;
        }
    }
    let mut covariance = [[0.0; 3]; 3];
    for &(i, _) in neighbours {
        let d = [0, 1, 2].map(|k| cloud[i][k] as f64 - mean[k]);
        for a in 0..3 {
            for b in 0..3 {
                covariance[a][b] += d[a] * d[b] / n;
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
        for q in body {
            let q = q.map(|v| v as f64);
            if let Some((bin, range)) = bins.bin(&q) {
                let r = &mut bins.ranges[bin];
                if *r == 0.0 || (range as f32) < *r {
                    *r = range as f32;
                }
            }
        }
        bins
    }
    fn bin(&self, q: &[f64; 3]) -> Option<(usize, f64)> {
        let range = mat3::norm(q);
        if range == 0.0 {
            return None;
        }
        let azimuth = q[1].atan2(q[0]) + std::f64::consts::PI;
        let elevation = (q[2] / range).clamp(-1.0, 1.0).acos();
        let a = ((azimuth / self.step) as usize).min(self.azimuth_bins - 1);
        let e = ((elevation / self.step) as usize).min(self.elevation_bins - 1);
        Some((e * self.azimuth_bins + a, range))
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
    fn bin(&self, q: &[f64; 3]) -> Option<(usize, f64)> {
        self.bins.bin(q)
    }
    /// Whether this scan's return in `p`'s direction is farther than `p` by more than bin width + `width`.
    pub fn sees_through(&self, p: &[f32; 3], width: f64) -> bool {
        let q = mat3::mat_vec(
            &self.world_to_sensor,
            &mat3::sub(&p.map(|v| v as f64), &self.origin),
        );
        let Some((bin, range)) = self.bin(&q) else {
            return false;
        };
        let surface = self.bins.ranges[bin] as f64;
        surface > 0.0 && range < surface - (surface * self.bins.step + width)
    }
}

/// (mean log ratio/point, half-normal vs uniform-to-`reach`; points; width); `visible`: only inliers + seen-through points.
/// The width is the clouds' thicknesses and half their coarser spacing (how far a point can sit from the nearest sample of
/// its surface), independent so added in quadrature, and never under the f32 points' rounding (ulp / sqrt(12)).
#[allow(clippy::too_many_arguments)]
pub fn likelihood_ratio(
    source: &[[f32; 3]],
    target: &[[f32; 3]],
    target_tree: &impl NearestIndex,
    reach: f64,
    inlier_squared_distance: f64,
    neighbourhood: f64,
    samples: usize,
    visible: Option<&[RangeImage]>,
) -> (f64, usize, f64) {
    if source.len() < 3 || target.len() < 3 {
        return (f64::NEG_INFINITY, 0, f64::NAN);
    }
    let source_tree = KdTree::build(source);
    let (source_noise, source_gap) = noise_and_spacing(source, &source_tree, neighbourhood, samples);
    let (target_noise, target_gap) = noise_and_spacing(target, target_tree, neighbourhood, samples);
    let magnitude = (source.iter().map(|p| p.iter().map(|&v| (v as f64).powi(2)).sum::<f64>()).sum::<f64>()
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
        .filter_map(|p| {
            let squared = target_tree.nearest(p)?.1 as f64;
            let d = match visible {
                Some(views) => {
                    if squared > inlier_squared_distance && !views.iter().any(|v| v.sees_through(p, width)) {
                        return None;
                    }
                    squared.sqrt().min(reach)
                }
                None => Some(squared.sqrt()).filter(|&d| d < reach)?,
            };
            Some(log_good_peak - d * d / (2.0 * width * width) - log_bad)
        })
        .collect();
    if ratios.is_empty() {
        return (f64::NEG_INFINITY, 0, width);
    }
    (ratios.iter().sum::<f64>() / ratios.len() as f64, ratios.len(), width)
}

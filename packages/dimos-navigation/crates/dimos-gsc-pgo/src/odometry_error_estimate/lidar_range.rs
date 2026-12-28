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

//! Odometry error estimate from the lidar's range: blended median scan range, linear between the calibrated L1 and Mid-360.

use std::collections::VecDeque;

/// Per noise source (xy, z, yaw, tilt): [per sqrt m, per sqrt rad], as `odometry_error_estimate_*_per_sqrt_{m,rad}`.
pub type OdometryErrorEstimate = [[f64; 2]; 4];

#[derive(Debug, Clone)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(default, deny_unknown_fields)
)]
pub struct LidarRangeConfig {
    /// Scans the median range is taken over: a few seconds, so scans that see little (a near wall, the sky) are ignored.
    pub window_scans: usize,
    /// Scans between blends: how often the estimate may move (consecutive windows overlap by window_scans - this).
    pub blend_interval_scans: usize,
    /// Blends after which a new median's weight has halved: the first seconds set the estimate, later blends only refine it.
    pub decay_half_life_updates: f64,
    /// Go2 L1 median scan range (m) and its odometry error estimate (leg odometry), both calibrated on held-out recordings.
    pub l1_range_m: f64,
    pub l1_odometry_error_estimate: OdometryErrorEstimate,
    /// Mid-360 median scan range (m) and its calibrated odometry error estimate (FAST-LIO / Point-LIO).
    pub mid360_range_m: f64,
    pub mid360_odometry_error_estimate: OdometryErrorEstimate,
}

impl Default for LidarRangeConfig {
    fn default() -> LidarRangeConfig {
        LidarRangeConfig {
            window_scans: 50,
            blend_interval_scans: 10,
            decay_half_life_updates: 2.0,
            l1_range_m: 4.53,
            l1_odometry_error_estimate: [
                [2.948197514740707e-4, 4.787993406292453e-3],
                [2.3613682139832578e-4, 1.419763443298345e-3],
                [1.1336520957451434e-6, 9.817427149152942e-3],
                [3.837937416144e-4, 1.8328789396925035e-3],
            ],
            mid360_range_m: 27.0,
            // the stated estimate's defaults are the Mid-360's
            mid360_odometry_error_estimate: crate::gsc_pgo::OdometryErrorEstimateTable::default()
                .per_source(),
        }
    }
}

impl LidarRangeConfig {
    /// An error naming the first setting out of its allowed range, if any.
    pub fn validate(&self) -> Result<(), String> {
        let not_positive = |value: f64| value.is_nan() || value <= 0.0;
        if self.window_scans == 0 {
            return Err("lidar_range.window_scans must be > 0".into());
        }
        if self.blend_interval_scans == 0 {
            return Err("lidar_range.blend_interval_scans must be > 0".into());
        }
        if not_positive(self.decay_half_life_updates) {
            return Err(format!(
                "lidar_range.decay_half_life_updates must be > 0 (got {})",
                self.decay_half_life_updates
            ));
        }
        if not_positive(self.l1_range_m)
            || not_positive(self.mid360_range_m)
            || self.l1_range_m == self.mid360_range_m
        {
            return Err(format!(
                "lidar_range.l1_range_m and mid360_range_m must be positive and differ (got {} and {})",
                self.l1_range_m, self.mid360_range_m
            ));
        }
        Ok(())
    }

    /// The odometry error estimate at `range_m`: linear between the L1 and the Mid-360, the nearer one's outside them.
    pub fn odometry_error_estimate_at(&self, range_m: f64) -> OdometryErrorEstimate {
        let mid360_weight =
            ((range_m - self.l1_range_m) / (self.mid360_range_m - self.l1_range_m)).clamp(0.0, 1.0);
        std::array::from_fn(|source| {
            std::array::from_fn(|unit| {
                self.l1_odometry_error_estimate[source][unit] * (1.0 - mid360_weight)
                    + self.mid360_odometry_error_estimate[source][unit] * mid360_weight
            })
        })
    }
}

/// A scan's range: its farthest point from the scan's frame origin (the origin counts as a point, so it is >= 0).
pub fn scan_range(points: &[[f32; 3]]) -> f64 {
    points
        .iter()
        .map(|point| {
            point
                .iter()
                .map(|&coordinate| coordinate as f64 * coordinate as f64)
                .sum::<f64>()
        })
        .fold(0.0, f64::max)
        .sqrt()
}

/// The running range estimate (`LidarRangeConfig`).
#[derive(Debug, Clone, Default)]
pub struct LidarRange {
    window: VecDeque<f64>,
    scans: usize,
    updates: usize,
    estimate_m: Option<f64>,
}

impl LidarRange {
    /// Add a scan's range; returns the new range estimate when this scan blended one in.
    pub fn add(&mut self, range_m: f64, config: &LidarRangeConfig) -> Option<f64> {
        if self.window.len() == config.window_scans {
            self.window.pop_front();
        }
        self.window.push_back(range_m);
        self.scans += 1;
        if !self.scans.is_multiple_of(config.blend_interval_scans) {
            return None;
        }
        let mut sorted: Vec<f64> = self.window.iter().copied().collect();
        let middle = sorted.len() / 2;
        let median = *sorted.select_nth_unstable_by(middle, f64::total_cmp).1;
        let decay = 0.5f64.powf(self.updates as f64 / config.decay_half_life_updates);
        self.updates += 1;
        let estimate = median * decay + self.estimate_m.unwrap_or(median) * (1.0 - decay);
        self.estimate_m = Some(estimate);
        Some(estimate)
    }

    /// The range estimate so far (m), if a median has been blended in.
    pub fn estimate_m(&self) -> Option<f64> {
        self.estimate_m
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config() -> LidarRangeConfig {
        LidarRangeConfig {
            l1_range_m: 10.0,
            mid360_range_m: 30.0,
            ..LidarRangeConfig::default()
        }
    }

    #[test]
    fn range_counts_the_origin() {
        assert_eq!(scan_range(&[]), 0.0);
        assert_eq!(scan_range(&[[3.0, 4.0, 0.0], [1.0, 0.0, 0.0]]), 5.0);
    }

    #[test]
    fn estimate_is_linear_between_the_lidars_and_held_outside() {
        let lidar_config = config();
        assert_eq!(
            lidar_config.odometry_error_estimate_at(10.0),
            lidar_config.l1_odometry_error_estimate
        );
        assert_eq!(
            lidar_config.odometry_error_estimate_at(30.0),
            lidar_config.mid360_odometry_error_estimate
        );
        assert_eq!(
            lidar_config.odometry_error_estimate_at(100.0),
            lidar_config.mid360_odometry_error_estimate
        );
        assert_eq!(
            lidar_config.odometry_error_estimate_at(1.0),
            lidar_config.l1_odometry_error_estimate
        );
        let half = lidar_config.odometry_error_estimate_at(20.0)[0][1];
        let expected = (lidar_config.l1_odometry_error_estimate[0][1]
            + lidar_config.mid360_odometry_error_estimate[0][1])
            / 2.0;
        assert!((half - expected).abs() < 1e-12);
    }

    #[test]
    fn first_median_is_taken_whole_then_the_estimate_cools() {
        let lidar_config = config();
        let mut range = LidarRange::default();
        let updates: Vec<f64> = (0..40)
            .filter_map(|_| range.add(20.0, &lidar_config))
            .collect();
        assert_eq!(updates, vec![20.0; 4]);
        // blending every scan (a window of 5): once the median is the new range, each blend moves the estimate less
        let lidar_config = LidarRangeConfig {
            window_scans: 5,
            blend_interval_scans: 1,
            ..lidar_config
        };
        let mut range = LidarRange::default();
        (0..10).for_each(|_| _ = range.add(20.0, &lidar_config));
        let moves: Vec<f64> = (0..10)
            .filter_map(|_| range.add(40.0, &lidar_config))
            .skip(2)
            .collect();
        let steps: Vec<f64> = moves.windows(2).map(|pair| pair[1] - pair[0]).collect();
        assert!(steps.windows(2).all(|pair| pair[1] < pair[0]), "{moves:?}");
    }
}

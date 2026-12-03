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

//! The odometry error estimate in use: the stated one (set from the lidar range when `odometry_error_estimate_from_lidar_range`),
//! and the learned one measured from the kept closures after a solve (logged for the next run, never used).

use crate::state::GscPgo;

impl GscPgo {
    /// Add a scan's range to the running range estimate and, when it updates, set the odometry error estimate it implies.
    pub(crate) fn follow_lidar_range(&mut self, cloud: &[[f32; 3]]) {
        let range = crate::odometry_error_estimate::lidar_range::scan_range(cloud);
        let Some(range_m) = self
            .lidar_range
            .add(range, &self.config.robot_calibration.lidar_range)
        else {
            return;
        };
        let [xy, z, yaw, tilt] = self
            .config
            .robot_calibration
            .lidar_range
            .odometry_error_estimate_at(range_m);
        let c = &mut self.config;
        [
            c.robot_calibration.odometry_error_estimate.xy_per_sqrt_m,
            c.robot_calibration.odometry_error_estimate.xy_per_sqrt_rad,
        ] = xy;
        [
            c.robot_calibration.odometry_error_estimate.z_per_sqrt_m,
            c.robot_calibration.odometry_error_estimate.z_per_sqrt_rad,
        ] = z;
        [
            c.robot_calibration.odometry_error_estimate.yaw_per_sqrt_m,
            c.robot_calibration.odometry_error_estimate.yaw_per_sqrt_rad,
        ] = yaw;
        [
            c.robot_calibration.odometry_error_estimate.tilt_per_sqrt_m,
            c.robot_calibration
                .odometry_error_estimate
                .tilt_per_sqrt_rad,
        ] = tilt;
    }

    /// The lidar range estimate (m) the odometry error estimate follows, once known.
    pub fn lidar_range_estimate_m(&self) -> Option<f64> {
        self.lidar_range.estimate_m()
    }

    /// The stated odometry error estimate in use (per source xy, z, yaw, tilt: [per sqrt m, per sqrt rad]).
    pub fn config_odometry_error_estimate(
        &self,
    ) -> crate::odometry_error_estimate::lidar_range::OdometryErrorEstimate {
        let c = &self.config;
        [
            [
                c.robot_calibration.odometry_error_estimate.xy_per_sqrt_m,
                c.robot_calibration.odometry_error_estimate.xy_per_sqrt_rad,
            ],
            [
                c.robot_calibration.odometry_error_estimate.z_per_sqrt_m,
                c.robot_calibration.odometry_error_estimate.z_per_sqrt_rad,
            ],
            [
                c.robot_calibration.odometry_error_estimate.yaw_per_sqrt_m,
                c.robot_calibration.odometry_error_estimate.yaw_per_sqrt_rad,
            ],
            [
                c.robot_calibration.odometry_error_estimate.tilt_per_sqrt_m,
                c.robot_calibration
                    .odometry_error_estimate
                    .tilt_per_sqrt_rad,
            ],
        ]
    }

    /// Factor on each odometry variance everything uses: always 1 (the stated estimate; the learned one is only logged).
    pub fn odometry_error_estimate(&self) -> [f64; 4] {
        [1.0; 4]
    }

    /// The learned odometry error estimate (`learned_odometry_error_estimate_from_closures`), as factors on the stated variances; logged, never used.
    pub fn learned_odometry_error_estimate(&self) -> [f64; 4] {
        self.learned_odometry_error_estimate_ln.map(f64::exp)
    }

    /// Stated odometry error estimate the learned one implies, in config units, to start the next run from; and which sources were measured.
    pub fn odometry_error_estimate_for_next_run(&self) -> ([[f64; 2]; 4], [bool; 4]) {
        let stated = self.config_odometry_error_estimate();
        let noise = self.learned_odometry_error_estimate();
        let measured =
            std::array::from_fn(|k| self.learned_odometry_error_estimate_ln_sd[k].is_some());
        // the learned odometry error estimate scales each source's variances, so its drift (a standard deviation) by the square root
        (
            std::array::from_fn(|k| stated[k].map(|d| d * noise[k].sqrt())),
            measured,
        )
    }

    /// Prior sd for each source's ln estimate: the sd weighing `learned_odometry_error_estimate_stiffness` residual checks (infinite at 0).
    pub(crate) fn learned_odometry_error_estimate_prior(&self) -> [f64; 4] {
        [(2.0 / self.config.learned_odometry_error_estimate_stiffness).sqrt(); 4]
    }

    /// After a solve: learn the odometry error estimate from its kept closures; request a re-solve if it moved past its standard error.
    pub(crate) fn update_learned_odometry_error_estimate(
        &mut self,
        evidence: Option<[(f64, f64); 6]>,
    ) {
        if !self.config.learned_odometry_error_estimate_from_closures
            || !self
                .config
                .learned_odometry_error_estimate_stiffness
                .is_finite()
        {
            return;
        }
        // from the solved graph's residuals per source against the checks the graph gave it (`odometry_error_estimate_evidence`)
        let mut ln_odometry = self.learned_odometry_error_estimate_ln;
        if let Some(evidence) = evidence {
            for c in 0..4 {
                let (sum, r) = evidence[c];
                // any redundancy measures it (the prior keeps a weak one near the stated estimate)
                if r > 0.0 && sum.is_finite() {
                    // the solve whitens at the stated estimate, so the residuals' ln scale is 0
                    let (dispatched, prior_sd) =
                        (0.0, self.learned_odometry_error_estimate_prior()[c]);
                    ln_odometry[c] = crate::odometry_error_estimate::residual_ln_ratio(
                        sum, r, dispatched, c, prior_sd,
                    );
                    self.learned_odometry_error_estimate_ln_sd[c] =
                        Some(crate::odometry_error_estimate::residual_ln_ratio_sd(
                            sum,
                            dispatched,
                            ln_odometry[c],
                            c,
                            prior_sd,
                        ));
                }
            }
        }
        self.learned_odometry_error_estimate_ln = ln_odometry;
    }

    /// Whether the newest adopted solve measured the learned odometry error estimate (`learned_evidence_requested`).
    pub fn learned_odometry_error_estimate_measured(&self) -> bool {
        self.learned_evidence_measured
    }
}

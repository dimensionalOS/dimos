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

//! Stage 4, the yank gate: the evidence a match needs grows with its yank (stdevs of predicted spread) and with the
//! look-alike places that fit as well; evidence / bar is the match's ratio.

use crate::candidates::similarity_discovery;
use crate::closure_check::ClosureSearch;
use crate::diagnostics::ClosureCandidateDiag;
use crate::mat3;

impl ClosureSearch {
    /// Fill in the yank / confidence gate's fields for a candidate ICP has scored.
    pub(crate) fn score_candidate(&self, diag: &mut ClosureCandidateDiag) {
        // yank = Mahalanobis innovation against graph covariance plus the closure's translation covariance
        let covariance = mat3::add_mat(&diag.innovation_covariance, &diag.closure_translation_covariance);
        let v = diag.innovation;
        diag.yank_stdevs = match mat3::inverse(&covariance) {
            Some(inverse) if v.iter().all(|x| x.is_finite()) => {
                let iv = mat3::mat_vec(&inverse, &v);
                (v[0] * iv[0] + v[1] * iv[1] + v[2] * iv[2]).max(0.0).sqrt()
            }
            _ => f64::INFINITY,
        };
        // the ratio is the evidence: confidence = 1 - e^-evidence, none for a ratio that favours a misfit
        diag.confidence = 1.0 - (-diag.likelihood_ratio.max(0.0)).exp();
        diag.required_confidence = 1.0 - (-self.required_evidence(diag)).exp();
    }

    /// Evidence (-ln(1 - confidence)) needed before look-alikes: `yank_evidence` + max(0, ln((1 - keep_rate) / keep_rate)).
    pub(crate) fn required_evidence(&self, diag: &ClosureCandidateDiag) -> f64 {
        let width = self.config.closure_yank_gate_width.max(f64::EPSILON);
        let record = if diag.keep_rate.is_finite() {
            ((1.0 - diag.keep_rate) / diag.keep_rate).ln().max(0.0)
        } else {
            0.0
        };
        yank_evidence(
            diag.yank_stdevs / width,
            self.config.closure_yank_drift_range,
        ) + record
    }

    /// Evidence a match needs (yank units): `base` + ln(look-alike places fitting as well), counted only as far as `evidence` needs.
    pub(crate) fn bar_with_places(
        &self,
        evidence: f64,
        diag: &mut ClosureCandidateDiag,
        look_alikes: &mut similarity_discovery::LookAlikes,
        error_estimate_sums: &mut Option<Vec<crate::loop_overlap::Sums>>,
        base: f64,
    ) -> f64 {
        let cur_idx = diag.source_id;
        let same_place_cutoff =
            crate::loop_overlap::chi2_inverse_3dof(self.config.closure_gnc_inlier_probability);
            if !diag.from_scan_context {
                return base;
            }
            let sums = error_estimate_sums.get_or_insert_with(|| {
                crate::loop_overlap::odometry_error_estimate_sums(
                    &self.key_poses,
                    &self.config,
                    diag.learned_odometry_error_estimate,
                )
            });
            let places = look_alikes.count_past(
                (evidence - base).exp(),
                &self.key_poses.descriptor(cur_idx),
                |k| self.key_poses.descriptor(k),
                self.scan_context_config.match_threshold,
                |a, b| {
                    crate::loop_overlap::could_be_same_place(
                        &self.key_poses,
                        sums,
                        a,
                        b,
                        self.config.closure_search_radius,
                        same_place_cutoff,
                    )
                },
            );
            diag.look_alike_places = places;
            base + (places as f64).ln()
    }
}

/// Evidence cost of a `z`-stdev yank with drift scale log-uniform in [1, drift_range]: z^2/2 at 1, ~3 ln z when wide.
pub(crate) fn yank_evidence(z: f64, drift_range: f64) -> f64 {
    let range = drift_range.max(1.0);
    if range <= 1.0 || !z.is_finite() {
        return z * z / 2.0;
    }
    const STEPS: usize = 64;
    let top = range.ln();
    let likelihood = |z: f64| {
        (0..=STEPS)
            .map(|i| {
                let ln_s = top * i as f64 / STEPS as f64;
                let weight = if i == 0 || i == STEPS { 0.5 } else { 1.0 };
                weight * (-3.0 * ln_s - z * z / (2.0 * (2.0 * ln_s).exp())).exp()
            })
            .sum::<f64>()
    };
    (likelihood(0.0) / likelihood(z).max(f64::MIN_POSITIVE)).ln()
}

#[cfg(test)]
mod yank_evidence_tests {
    use super::yank_evidence;

    /// drift_range 1 prices a yank at z^2 / 2; 100x prices a 79-sigma jump at ~a dozen and never exceeds z^2 / 2.
    #[test]
    fn a_wide_drift_range_caps_large_yanks() {
        assert!((yank_evidence(3.0, 1.0) - 4.5).abs() < 1e-12);
        let big = yank_evidence(79.0, 100.0);
        assert!(big > 10.0 && big < 14.0, "{big}");
        for z in [0.5, 1.0, 3.0, 10.0, 100.0] {
            assert!(yank_evidence(z, 100.0) <= z * z / 2.0 + 1e-9);
        }
    }
}

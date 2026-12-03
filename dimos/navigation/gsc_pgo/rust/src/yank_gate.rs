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
        let covariance = mat3::add_mat(
            &diag.innovation_covariance,
            &diag.closure_translation_covariance,
        );
        diag.yank_stdevs = yank_stdevs(&diag.innovation, &covariance);
        // the ratio is the evidence: confidence = 1 - e^-evidence, none for a ratio that favours a misfit
        diag.confidence = 1.0 - (-diag.likelihood_ratio.max(0.0)).exp();
        diag.required_confidence = 1.0 - (-self.required_evidence(diag)).exp();
    }

    /// Evidence (nats) a match needs before look-alikes: its place's prior cost (`place_cost`) at its yank and keep rate.
    pub(crate) fn required_evidence(&self, diag: &ClosureCandidateDiag) -> f64 {
        self.place_cost(diag.yank_stdevs, diag.keep_rate)
    }

    /// A place's prior cost from the graph (nats): `yank_evidence` of its yank + max(0, ln((1 - keep_rate) / keep_rate)),
    /// the prior odds against a keep at that yank (never a bonus).
    pub(crate) fn place_cost(&self, yank_stdevs: f64, keep_rate: f64) -> f64 {
        place_cost(&self.config, yank_stdevs, keep_rate)
    }

    /// The solve's record on closures that pulled about as hard as `yank_stdevs`, so a gentle closure isn't charged for
    /// rejected hard pullers: a Gaussian kernel of one yank sd (the yank's own noise unit), and Laplace's rule of
    /// succession (uniform prior) on the share kept.
    pub(crate) fn keep_rate(&self, yank_stdevs: f64) -> f64 {
        let (kept, judged) =
            self.judged_yanks
                .iter()
                .fold((0.0, 0.0), |(kept, judged), &(z, was_kept)| {
                    let weight = (-0.5 * (z - yank_stdevs).powi(2)).exp();
                    (kept + weight * was_kept as u8 as f64, judged + weight)
                });
        (kept + 1.0) / (judged + 2.0)
    }

    /// The yank (stdevs) an alignment `icp` of the source onto keyframe `place` makes, as `score_candidate` takes the
    /// target's: its measured offset from the graph's, against the graph's covariance there (`graph_covariance`) plus
    /// the closure's translation covariance (`measured_noise`); None for a fit without a covariance (no measurement).
    pub(crate) fn place_yank_stdevs(
        &self,
        place: usize,
        icp: &crate::closure_check::connection_fit::IcpResult,
        graph_covariance: &mat3::Mat3,
    ) -> Option<f64> {
        let noise = self.measured_noise(icp)?;
        let rotation = self.key_poses.rotation(place);
        let block: mat3::Mat3 =
            std::array::from_fn(|i| std::array::from_fn(|j| noise.covariance[3 + i][3 + j]));
        let closure = mat3::mat_mul(
            &mat3::mat_mul(&rotation, &block),
            &mat3::transpose(&rotation),
        );
        let measured = self.measured_onto(place, &icp.rotation, &icp.translation).1;
        let current = self.measured_onto(place, &mat3::identity(), &[0.0; 3]).1;
        let v = mat3::mat_vec(&rotation, &mat3::sub(&measured, &current));
        Some(yank_stdevs(&v, &mat3::add_mat(graph_covariance, &closure)))
    }

    /// The look-alike places besides the target's, counted to the counter's cap, each seeded as the candidate was
    /// (`GscPgo::begin`): at its position, turned by its scan-context yaw. None off scan context.
    pub(crate) fn look_alike_seeds(
        &self,
        diag: &mut ClosureCandidateDiag,
        look_alikes: &mut similarity_discovery::LookAlikes,
        error_estimate_sums: &mut Option<Vec<crate::loop_overlap::Sums>>,
    ) -> Vec<crate::extension::LookAlikeSeed> {
        if !diag.from_scan_context {
            return Vec::new();
        }
        let started = std::time::Instant::now();
        diag.look_alike_places =
            self.count_places(f64::INFINITY, diag, look_alikes, error_estimate_sums);
        let seeds = self.seeds_of(diag, look_alikes, error_estimate_sums);
        // the count's own LET charge, once its work is known (the fast match's hold grows by it before the job lands)
        let (scored, checks) = look_alikes.work();
        (diag.look_alike_scored, diag.look_alike_place_checks) = (scored, checks);
        let config = &self.config.deterministic_config;
        diag.look_alike_count_estimate_scans = config.look_alike_count_scans_per_candidate
            * scored as f64
            + config.look_alike_count_scans_per_place_check * checks as f64;
        diag.look_alike_count_s = started.elapsed().as_secs_f64();
        if let Some(progress) = &self.progress {
            progress.round_started(diag.look_alike_count_estimate_scans);
        }
        seeds
    }

    /// The counted places other than the target's, each seeded as the candidate was.
    fn seeds_of(
        &self,
        diag: &ClosureCandidateDiag,
        look_alikes: &similarity_discovery::LookAlikes,
        error_estimate_sums: &Option<Vec<crate::loop_overlap::Sums>>,
    ) -> Vec<crate::extension::LookAlikeSeed> {
        let cur_idx = diag.source_id;
        let query = self.key_poses.descriptor(cur_idx);
        let source_position = self.key_poses.position(cur_idx);
        let sums = error_estimate_sums.as_ref().expect("counted");
        look_alikes
            .found()
            .iter()
            .copied()
            // the place the target is at is the hypothesis under test, not a look-alike of it
            .filter(|&place| !self.same_place(sums, place, self.target_idx))
            .map(|keyframe| {
                let shift = similarity_discovery::best_distance(
                    &query,
                    &self.key_poses.descriptor(keyframe),
                )
                .1;
                let rotation = mat3::rot_z(similarity_discovery::yaw_from_shift(
                    shift,
                    self.scan_context_config.n_sectors,
                ));
                let translation = mat3::sub(
                    &self.key_poses.position(keyframe),
                    &mat3::mat_vec(&rotation, &source_position),
                );
                crate::extension::LookAlikeSeed {
                    keyframe,
                    rotation,
                    translation,
                }
            })
            .collect()
    }

    /// Count the separate places the source's descriptor matches until more than `limit` are known (`LookAlikes::count_past`).
    fn count_places(
        &self,
        limit: f64,
        diag: &ClosureCandidateDiag,
        look_alikes: &mut similarity_discovery::LookAlikes,
        error_estimate_sums: &mut Option<Vec<crate::loop_overlap::Sums>>,
    ) -> usize {
        let sums = error_estimate_sums.get_or_insert_with(|| {
            crate::loop_overlap::odometry_error_estimate_sums(
                &self.key_poses,
                &self.config,
                diag.learned_odometry_error_estimate,
            )
        });
        look_alikes.count_past(
            limit,
            &self.key_poses.descriptor(diag.source_id),
            |k| self.key_poses.descriptor(k),
            self.scan_context_config.match_threshold,
            |a, b| self.same_place(sums, a, b),
        )
    }

    /// Two matching keyframes are one place if the odometry between them could have drifted that far apart.
    fn same_place(&self, sums: &[crate::loop_overlap::Sums], a: usize, b: usize) -> bool {
        let cutoff =
            crate::loop_overlap::chi2_inverse_3dof(self.config.closure_gnc_inlier_probability);
        crate::loop_overlap::could_be_same_place(
            &self.key_poses,
            sums,
            a,
            b,
            self.config.closure_search_radius,
            cutoff,
        )
    }
}

/// A yank in predicted stdevs: the Mahalanobis length of `innovation` (m) against `covariance` (m², the graph's plus
/// the closure's translation covariance); infinite when either is unusable.
pub(crate) fn yank_stdevs(innovation: &mat3::Vec3, covariance: &mat3::Mat3) -> f64 {
    match mat3::inverse(covariance) {
        Some(inverse) if innovation.iter().all(|x| x.is_finite()) => {
            let iv = mat3::mat_vec(&inverse, innovation);
            (innovation[0] * iv[0] + innovation[1] * iv[1] + innovation[2] * iv[2])
                .max(0.0)
                .sqrt()
        }
        _ => f64::INFINITY,
    }
}

/// A place's prior cost from the graph (nats, `ClosureSearch::place_cost`).
pub(crate) fn place_cost(config: &crate::config::Config, yank_stdevs: f64, keep_rate: f64) -> f64 {
    let record = if keep_rate.is_finite() {
        ((1.0 - keep_rate) / keep_rate).ln().max(0.0)
    } else {
        0.0
    };
    yank_evidence(
        yank_stdevs / config.closure_yank_gate_width,
        config.yank_slack,
    ) + record
}

/// Evidence cost of a `z`-stdev yank with drift scale s log-uniform in [1, drift_range]: ln N(0) - ln N(z), where
/// N(z) = ∫ s⁻³ e^(-z²/2s²) d(ln s) is the 3-D Gaussian's density at the yank averaged over the scale; z²/2 at range 1,
/// ~3 ln z when wide. In closed form (u = z²/2s²): N(0) = (1 - R⁻³)/3 and N(z) = √(π/2) z⁻³ (P(3/2, z²/2) - P(3/2, z²/2R²)).
pub(crate) fn yank_evidence(z: f64, drift_range: f64) -> f64 {
    let range = drift_range.max(1.0);
    if range <= 1.0 || !z.is_finite() {
        return z * z / 2.0;
    }
    if z == 0.0 {
        return 0.0;
    }
    let gamma = |x: f64| crate::solve::landmarks::ln_regularized_gamma(1.5, x);
    let (near, far) = (gamma(z * z / 2.0), gamma(z * z / (2.0 * range * range)));
    // ln(P(near) - P(far)), from whichever of P and Q is the smaller at the near end (no cancellation)
    let ln_difference = if near.0 <= near.1 {
        near.0 + (-(far.0 - near.0).exp()).ln_1p()
    } else {
        far.1 + (-(near.1 - far.1).exp()).ln_1p()
    };
    let ln_at_zero = (-(-3.0 * range.ln()).exp_m1() / 3.0).ln();
    let ln_at_z = 0.5 * (std::f64::consts::PI / 2.0).ln() - 3.0 * z.ln() + ln_difference;
    ln_at_zero - ln_at_z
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

    /// The closed form equals the defining integral over ln s (fine Simpson rule) from small to huge yanks.
    #[test]
    fn the_closed_form_is_the_integral() {
        let integral = |z: f64, range: f64| {
            let steps = 200_000;
            let top = range.ln();
            let f = |i: usize| {
                let ln_s = top * i as f64 / steps as f64;
                (-3.0 * ln_s - z * z / (2.0 * (2.0 * ln_s).exp())).exp()
            };
            let simpson = (0..=steps)
                .map(|i| {
                    f(i) * if i == 0 || i == steps {
                        1.0
                    } else if i % 2 == 1 {
                        4.0
                    } else {
                        2.0
                    }
                })
                .sum::<f64>();
            simpson * top / steps as f64 / 3.0
        };
        for (z, range) in [
            (1e-3, 100.0),
            (0.5, 100.0),
            (3.0, 100.0),
            (30.0, 100.0),
            (79.0, 100.0),
            (2.0, 1.5),
            (300.0, 100.0),
        ] {
            let expected = (integral(0.0, range) / integral(z, range)).ln();
            let got = yank_evidence(z, range);
            assert!(
                (got - expected).abs() < 1e-8 * expected.max(1.0),
                "{z} {range}: {got} vs {expected}"
            );
        }
    }
}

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

//! Stage 4, the yank gate: a match's evidence bar grows with its yank and its look-alike places; evidence / bar is its ratio.

use crate::candidates::place_matches::PlaceMatch;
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

    /// A place's prior cost from the graph (nats): `yank_evidence` of its yank plus the prior odds against a keep (never a bonus).
    pub(crate) fn place_cost(&self, yank_stdevs: f64, keep_rate: f64) -> f64 {
        place_cost(&self.config, yank_stdevs, keep_rate)
    }

    /// Share kept of closures that pulled about as hard (one-sd Gaussian kernel, Laplace's rule), so gentle ones aren't charged for hard.
    pub(crate) fn keep_rate(&self, yank_stdevs: f64) -> f64 {
        let (kept, judged) = self.judged_yanks.iter().fold(
            (0.0, 0.0),
            |(kept, judged), &(judged_yank_stdevs, was_kept)| {
                let weight = (-0.5 * (judged_yank_stdevs - yank_stdevs).powi(2)).exp();
                (kept + weight * was_kept as u8 as f64, judged + weight)
            },
        );
        (kept + 1.0) / (judged + 2.0)
    }

    /// The yank (stdevs) of `icp` onto keyframe `place` against graph plus closure covariance; None for a fit without a covariance.
    pub(crate) fn place_yank_stdevs(
        &self,
        place: usize,
        icp: &crate::closure_check::connection_fit::IcpResult,
        graph_covariance: &mat3::Mat3,
    ) -> Option<f64> {
        let noise = self.measured_noise(icp)?;
        let rotation = self.key_poses.rotation(place);
        let block: mat3::Mat3 = std::array::from_fn(|row| {
            std::array::from_fn(|col| noise.covariance[3 + row][3 + col])
        });
        let closure = mat3::mat_mul(
            &mat3::mat_mul(&rotation, &block),
            &mat3::transpose(&rotation),
        );
        let measured = self.measured_onto(place, &icp.rotation, &icp.translation).1;
        let current = self.measured_onto(place, &mat3::identity(), &[0.0; 3]).1;
        let innovation = mat3::mat_vec(&rotation, &mat3::sub(&measured, &current));
        Some(yank_stdevs(
            &innovation,
            &mat3::add_mat(graph_covariance, &closure),
        ))
    }

    /// The look-alike places besides the target's, up to the cap, each seeded as the candidate was; None off a source's proposal.
    pub(crate) fn look_alike_seeds(
        &self,
        diag: &mut ClosureCandidateDiag,
        error_estimate_sums: &mut Option<Vec<crate::loop_overlap::Sums>>,
    ) -> Vec<crate::extension::LookAlikeSeed> {
        if !diag.from_scan_context {
            return Vec::new();
        }
        let started = std::time::Instant::now();
        // stage 4b, look-alike places: top_k / (1 - pressure) candidates are needed to meet top_k that are not this place
        let cap = look_alike_cap(
            self.config.scan_context_top_k.max(0) as usize,
            diag.pressure,
        );
        let sums = error_estimate_sums.get_or_insert_with(|| {
            crate::loop_overlap::odometry_error_estimate_sums(
                &self.key_poses,
                &self.config,
                Some(diag.learned_odometry_error_estimate),
            )
        });
        let (places, checks) = self.count_places(cap, diag.source_id, sums);
        diag.look_alike_places = places.len().max(1);
        let seeds = self.seeds_of(diag.source_id, &places, sums);
        // the count's own LET charge, once its work is known (the fast match's hold grows by it before the job lands)
        diag.look_alike_walk_short = self.look_alikes.short_of(cap);
        diag.look_alike_place_checks = checks;
        let config = &self.config.deterministic_config;
        diag.look_alike_count_estimate_scans =
            config.look_alike_count_scans_per_place_check * checks as f64;
        diag.look_alike_count_s = started.elapsed().as_secs_f64();
        if let Some(progress) = &self.progress {
            progress.round_started(diag.look_alike_count_estimate_scans);
        }
        seeds
    }

    /// The counted places other than the target's, each seeded at its match's yaw.
    fn seeds_of(
        &self,
        source: usize,
        places: &[PlaceMatch],
        sums: &[crate::loop_overlap::Sums],
    ) -> Vec<crate::extension::LookAlikeSeed> {
        let source_position = self.key_poses.position(source);
        places
            .iter()
            // the place the target is at is the hypothesis under test, not a look-alike of it
            .filter(|place| !self.same_place(sums, place.keyframe, self.target_idx))
            .map(|place| {
                let rotation = crate::closure_check::place_match_turn(
                    &self.key_poses,
                    source,
                    place.keyframe,
                    place.yaw,
                );
                let translation = mat3::sub(
                    &self.key_poses.position(place.keyframe),
                    &mat3::mat_vec(&rotation, &source_position),
                );
                crate::extension::LookAlikeSeed {
                    keyframe: place.keyframe,
                    rotation,
                    translation,
                }
            })
            .collect()
    }

    /// The separate places among the matches ranked under `cap` (the first match found at each), and the same-place checks run.
    fn count_places(
        &self,
        cap: usize,
        source: usize,
        sums: &[crate::loop_overlap::Sums],
    ) -> (Vec<PlaceMatch>, usize) {
        let mut places: Vec<PlaceMatch> = Vec::new();
        let mut checks = 0;
        // a keyframe simplified away (as this search sees it) matches nothing, and nothing matches it
        if self.key_poses.is_removed(source) {
            return (places, checks);
        }
        let walked = self.look_alikes.under(cap);
        for found in walked
            .iter()
            .filter(|found| !self.key_poses.is_removed(found.keyframe))
        {
            if places.iter().all(|place| {
                checks += 1;
                !self.same_place(sums, place.keyframe, found.keyframe)
            }) {
                places.push(*found);
            }
        }
        (places, checks)
    }

    /// Two matching keyframes are one place if the odometry between them could have drifted that far apart.
    fn same_place(
        &self,
        sums: &[crate::loop_overlap::Sums],
        first_keyframe: usize,
        second_keyframe: usize,
    ) -> bool {
        let cutoff =
            crate::loop_overlap::chi2_inverse_3dof(self.config.closure_gnc_inlier_probability);
        crate::loop_overlap::could_be_same_place(
            &self.key_poses,
            sums,
            first_keyframe,
            second_keyframe,
            self.config.closure_search_radius,
            cutoff,
        )
    }
}

/// Look-alike ranks a count reads at `pressure`: top_k / (1 - pressure) meet top_k that are not the query's own place.
pub(crate) fn look_alike_cap(top_k: usize, pressure: f64) -> usize {
    (top_k as f64 / (1.0 - pressure))
        .ceil()
        .min(usize::MAX as f64) as usize
}

/// A yank in predicted stdevs: the Mahalanobis length of `innovation` against `covariance`; infinite when either is unusable.
pub(crate) fn yank_stdevs(innovation: &mat3::Vec3, covariance: &mat3::Mat3) -> f64 {
    match mat3::inverse(covariance) {
        Some(inverse) if innovation.iter().all(|component| component.is_finite()) => {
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

/// Evidence cost ln N(0) - ln N(yank_stdevs) of a `yank_stdevs`-stdev yank, N the 3-D Gaussian averaged over a log-uniform drift scale in [1, drift_range].
pub(crate) fn yank_evidence(yank_stdevs: f64, drift_range: f64) -> f64 {
    let range = drift_range.max(1.0);
    if range <= 1.0 || !yank_stdevs.is_finite() {
        return yank_stdevs * yank_stdevs / 2.0;
    }
    if yank_stdevs == 0.0 {
        return 0.0;
    }
    let gamma = |argument: f64| crate::solve::landmarks::ln_regularized_gamma(1.5, argument);
    let (near, far) = (
        gamma(yank_stdevs * yank_stdevs / 2.0),
        gamma(yank_stdevs * yank_stdevs / (2.0 * range * range)),
    );
    // ln(P(near) - P(far)), from whichever of P and Q is the smaller at the near end (no cancellation)
    let ln_difference = if near.0 <= near.1 {
        near.0 + (-(far.0 - near.0).exp()).ln_1p()
    } else {
        far.1 + (-(near.1 - far.1).exp()).ln_1p()
    };
    let ln_at_zero = (-(-3.0 * range.ln()).exp_m1() / 3.0).ln();
    let ln_at_z = 0.5 * (std::f64::consts::PI / 2.0).ln() - 3.0 * yank_stdevs.ln() + ln_difference;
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
        for yank_stdevs in [0.5, 1.0, 3.0, 10.0, 100.0] {
            assert!(yank_evidence(yank_stdevs, 100.0) <= yank_stdevs * yank_stdevs / 2.0 + 1e-9);
        }
    }

    /// The closed form equals the defining integral over ln s (fine Simpson rule) from small to huge yanks.
    #[test]
    fn the_closed_form_is_the_integral() {
        let integral = |yank_stdevs: f64, range: f64| {
            let steps = 200_000;
            let top = range.ln();
            let integrand = |step: usize| {
                let ln_s = top * step as f64 / steps as f64;
                (-3.0 * ln_s - yank_stdevs * yank_stdevs / (2.0 * (2.0 * ln_s).exp())).exp()
            };
            let simpson = (0..=steps)
                .map(|step| {
                    integrand(step)
                        * if step == 0 || step == steps {
                            1.0
                        } else if step % 2 == 1 {
                            4.0
                        } else {
                            2.0
                        }
                })
                .sum::<f64>();
            simpson * top / steps as f64 / 3.0
        };
        for (yank_stdevs, range) in [
            (1e-3, 100.0),
            (0.5, 100.0),
            (3.0, 100.0),
            (30.0, 100.0),
            (79.0, 100.0),
            (2.0, 1.5),
            (300.0, 100.0),
        ] {
            let expected = (integral(0.0, range) / integral(yank_stdevs, range)).ln();
            let got = yank_evidence(yank_stdevs, range);
            assert!(
                (got - expected).abs() < 1e-8 * expected.max(1.0),
                "{yank_stdevs} {range}: {got} vs {expected}"
            );
        }
    }
}

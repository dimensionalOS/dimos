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

//! The solve: GNC (truncated least squares) picking inlier closures by agreement with the odometry and each other, then
//! a Huber pass on the kept ones; each pass is Levenberg-Marquardt (`levenberg_marquardt`).

use crate::mat3::{self, Mat3, Vec3};
use crate::solve::covariance::relative_position_covariances;
use crate::solve::edges::{in_plane, Edge, OUT_OF_PLANE};
use crate::solve::landmarks::{self, LandmarkSighting, Sighting};
use crate::solve::levenberg_marquardt::{cost_resolution, levenberg_marquardt, Pattern};
use crate::solve::odometry_evidence::{consistent_closures, odometry_error_estimate_evidence};
use crate::solve::residuals::{cost, cost_parts, whitened_squared, State};
use crate::solve::solve_log::solve_log_path;

/// `gnc_bent_state_handling`: LM from GNC's last state cannot undo a large bend its looser rounds put in (stiff edges on
/// long levers leave its steps no descent), so a solve that rejects the closures that bent it would publish the bend.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "lowercase")
)]
pub enum GncBentState {
    /// Each GNC round warm-starts from the last; after GNC iterated, the final solve runs from both GNC's end state and
    /// the solve's start, and the lower final cost wins.
    Rc4,
    /// Each GNC round starts from the solve's start (as GTSAM's GncOptimizer), so no bend is inherited; after GNC
    /// iterated, the final solve runs once from the start.
    Gtsam,
}

/// GNC's μ grows by this factor per round: Yang et al. 2020's and GTSAM's GncParams lambdaStep (1.4). 2 skipped past
/// the cheaper verdict set on huge_l1 (kept a wrong closure over four right ones, TLS objective 453 vs 404).
const MU_GROWTH: f64 = 1.4;
/// GTSAM's GncParams defaults (TLS, linear schedule): the least starting μ (initializeLambda), the relative cost change
/// that stops GNC, and its round cap.
const GTSAM_LEAST_START_MU: f64 = 1e-6;
const GTSAM_RELATIVE_COST_TOL: f64 = 1e-5;
const GTSAM_MAX_ITERATIONS: usize = 100;

#[derive(Clone)]
pub struct SolveConfig {
    /// Probability that an inlier closure's residual is within GNC's threshold (sets the chi-square cutoff).
    pub gnc_inlier_probability: f64,
    /// How GNC's rounds and the final solve treat the state GNC's looser rounds bent (`gnc_bent_state_handling`).
    pub gnc_bent_state: GncBentState,
    /// GNC with the Geman-McClure loss instead of truncated least squares (Yang et al. 2020): a closure past the cutoff keeps
    /// a weight (c̄² / (r² + c̄²))² that falls with its residual instead of dropping to 0 (`closure_gnc_geman_mcclure`).
    pub gnc_geman_mcclure: bool,
    /// The noise evidence reads only the kept closures' PCM core (`odometry_error_estimate_evidence_core`).
    pub evidence_core: bool,
    /// Compute that evidence (a polishing solve plus Hutchinson traces); it only feeds the logged learned estimate.
    pub learned_evidence: bool,
    /// Per closure, the verdict (1 kept, 0 out, NaN unjudged) GNC starts from; empty = all in (`solve_seed_gnc_verdicts`).
    pub seed_closure_weights: Vec<f64>,
    /// Threads each sparse factorization and solve may use (`solve_factorization_threads`; 1 = sequential).
    pub factorization_threads: usize,
    /// Levenberg-Marquardt's stop: a taken step (and a Huber reweighting round) lowering the cost by no more than this x
    /// (cost + 1) ends it (`Config::solve_lm_relative_error_tolerance`).
    pub lm_relative_error_tolerance: f64,
    /// Levenberg-Marquardt's iteration limit (`Config::solve_lm_max_iterations`); reaching it reports not converged.
    pub lm_max_iterations: usize,
    /// Per keyframe, the accepted graph as an alternate start used where it fits (`solve_seed_from_accepted`); empty = none.
    pub seed_start: Vec<(Mat3, Vec3)>,
    /// `planar_pose_graph`: every keyframe's roll, pitch and z are held, and edges and priors weigh only x, y and yaw (so a
    /// closure's GNC cutoff is on its 3 in-plane components).
    pub planar: bool,
    /// With landmark sightings, the solve starts from solves with the odometry's xy variances times this, then divided by
    /// `landmark_warm_start_xy_variance_ladder` stage by stage down to the stated ones; either <= 1 = off.
    pub landmark_warm_start_xy_variance_scale: f64,
    pub landmark_warm_start_xy_variance_ladder: f64,
}

pub struct Solution {
    pub rotations: Vec<Mat3>,
    pub positions: Vec<Vec3>,
    /// Per closure: 1 kept, 0 rejected (TLS's verdict at GNC's final state: within the cutoff).
    pub closure_weights: Vec<f64>,
    /// Per position prior: 1 kept, 0 rejected; per observable world frame: (frame id, yaw about z, translation).
    pub prior_weights: Vec<f64>,
    pub world_alignment: Vec<(u32, f64, Vec3)>,
    /// Per landmark, its solved position and rotation (identity if never sighted with one); per sighting, 1 kept, 0 out.
    pub landmarks: Vec<Vec3>,
    pub landmark_rotations: Vec<Mat3>,
    pub sighting_weights: Vec<f64>,
    /// Half the sum of squared whitened residuals of everything kept.
    pub error: f64,
    /// The newest keyframe's position covariance seen from each keyframe (m², world axes); empty if unfactorable.
    pub relative_position_covariance: Vec<Mat3>,
    /// Whether the published state's Levenberg-Marquardt reached a minimum (a stall is not one).
    pub converged: bool,
    /// GNC's rounds, each a weighted Levenberg-Marquardt solve (0 when no closure exceeded its cutoff).
    pub gnc_rounds: usize,
    /// Per source (xy, z, yaw, tilt, closure rotation, translation): (whitened sum of squares, redundancy).
    pub odometry_error_estimate_evidence: Option<[(f64, f64); 6]>,
    /// How GNC reached this solution, only when `GSC_SOLVE_LOG` is set (`solve_log_path`).
    pub trace: Option<SolveTrace>,
    /// Whether it started from `SolveConfig::seed_start`.
    pub seeded: bool,
}

/// GNC's path to a solution, for the solve log.
#[derive(Clone)]
pub struct SolveTrace {
    pub gnc_iterations: usize,
    /// The mu of GNC's last iteration (NaN when nothing exceeded its cutoff, so GNC never ran).
    pub gnc_mu: f64,
    /// "under_cutoff" (GNC never ran), "converged" (weights settled at 0/1) or "at_resolution" (μ past 2/ε with a
    /// residual exactly at its cutoff).
    pub gnc_stop: &'static str,
    /// Per closure, GNC's final weight (the verdict is TLS's limit at the final state, `Solution::closure_weights`).
    pub gnc_weights: Vec<f64>,
    /// Whitened cost [odometry, closures, priors+sightings] at the start (all closures in) and solution (kept, Huber).
    pub initial_cost: [f64; 3],
    pub final_cost: [f64; 3],
    /// Per closure, its whitened squared residual at the solution, and GNC's cutoff c̄² (the TLS objective's cap).
    pub closure_residuals: Vec<f64>,
    pub cutoff: f64,
}

/// Solve every `free` keyframe's pose from `rotations`/`positions`; the rest are held (at least one, to pin the map).
pub fn solve(
    rotations: &[Mat3],
    positions: &[Vec3],
    free: &[bool],
    odometry: &[Edge],
    closures: &[Edge],
    config: &SolveConfig,
) -> Solution {
    solve_core(
        rotations,
        positions,
        free,
        odometry,
        closures,
        &[],
        &[],
        config,
    )
}

/// A position prior in the solve frame: `keyframe`'s sensor at `lever` (body frame) should be at `position`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Unary {
    pub(crate) keyframe: usize,
    pub(crate) lever: Vec3,
    pub(crate) position: Vec3,
    pub(crate) information: Mat3,
}

pub(crate) fn unary_residual(u: &Unary, state: &State) -> Vec3 {
    let sensor = mat3::add(
        &state.position[u.keyframe],
        &mat3::mat_vec(&state.rotation[u.keyframe], &u.lever),
    );
    mat3::sub(&sensor, &u.position)
}

pub(crate) fn unary_whitened(u: &Unary, state: &State) -> f64 {
    let r = unary_residual(u, state);
    let ir = mat3::mat_vec(&u.information, &r);
    r[0] * ir[0] + r[1] * ir[1] + r[2] * ir[2]
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn solve_core(
    rotations: &[Mat3],
    positions: &[Vec3],
    free: &[bool],
    odometry: &[Edge],
    closures: &[Edge],
    unary: &[Unary],
    sightings: &[LandmarkSighting],
    config: &SolveConfig,
) -> Solution {
    // a re-sighting across a drifted loop needs big heading changes, which a solve from the odometry cannot reach through
    // its stiff xy edges (each turned segment would stretch them); with xy loosened and every sighting in (a tag's id makes
    // a wrong match rare) they pull the loop shut almost linearly in position, then xy stiffens stage by stage (each from
    // the last, so LM converges in each) and the real solve, GNC verdicts on the sightings included, starts from that shape
    let (mut scale, ladder) = (
        config.landmark_warm_start_xy_variance_scale,
        config.landmark_warm_start_xy_variance_ladder,
    );
    if sightings.is_empty() || scale <= 1.0 || ladder <= 1.0 {
        return solve_from(
            rotations, positions, free, odometry, closures, unary, sightings, config, true,
        );
    }
    let warm_config = SolveConfig {
        learned_evidence: false,
        ..config.clone()
    };
    let (mut rotations, mut positions) = (rotations.to_vec(), positions.to_vec());
    while scale > 1.0 {
        let loosened: Vec<Edge> = odometry
            .iter()
            .map(|e| {
                let mut variances = e.variances;
                for axis in [3, 4] {
                    variances[axis] *= scale;
                }
                Edge { variances, ..*e }
            })
            .collect();
        let warm = solve_from(
            &rotations,
            &positions,
            free,
            &loosened,
            closures,
            unary,
            sightings,
            &warm_config,
            false,
        );
        (rotations, positions) = (warm.rotations, warm.positions);
        scale /= ladder;
    }
    solve_from(
        &rotations, &positions, free, odometry, closures, unary, sightings, config, true,
    )
}

/// `solve_core` from the given start; `judge_sightings` false keeps every sighting in (no GNC on them).
#[allow(clippy::too_many_arguments)]
fn solve_from(
    rotations: &[Mat3],
    positions: &[Vec3],
    free: &[bool],
    odometry: &[Edge],
    closures: &[Edge],
    unary: &[Unary],
    sightings: &[LandmarkSighting],
    config: &SolveConfig,
    judge_sightings: bool,
) -> Solution {
    let planar_edges;
    let (odometry, closures) = if config.planar {
        planar_edges = (in_plane(odometry), in_plane(closures));
        (&planar_edges.0[..], &planar_edges.1[..])
    } else {
        (odometry, closures)
    };
    // a closure the newest adopted solve rejected starts out (`seed_closure_weights`)
    let seeded_out: Vec<bool> = (0..closures.len())
        .map(|i| config.seed_closure_weights.get(i) == Some(&0.0))
        .collect();
    // a closure residual's chi-square cutoff on the components the solve weighs: all 6 (the fit's covariance informs its
    // rotation too), or the in-plane ones when planar
    let closure_dof = if config.planar { 6 - OUT_OF_PLANE.len() } else { 6 };
    let threshold = landmarks::chi2_inverse(config.gnc_inlier_probability, closure_dof);
    // start from the seed (the newest adopted map) when there is one: GNC judges each closure from there
    let seeded = config.seed_start.len() == rotations.len() && unary.is_empty() && sightings.is_empty();
    let seed: (Vec<Mat3>, Vec<Vec3>) = if seeded {
        config.seed_start.iter().copied().unzip()
    } else {
        (Vec::new(), Vec::new())
    };
    let (rotations, positions) = if seeded {
        (&seed.0[..], &seed.1[..])
    } else {
        (rotations, positions)
    };
    // each landmark starts where its first sighting puts it from the starting estimate
    let landmark_count = sightings.iter().map(|s| s.landmark + 1).max().unwrap_or(0);
    let mut landmark: Vec<Option<(Mat3, Vec3)>> = vec![None; landmark_count];
    for s in sightings {
        landmark[s.landmark].get_or_insert_with(|| {
            (
                mat3::mat_mul(&rotations[s.keyframe], &s.rotation),
                mat3::add(
                    &positions[s.keyframe],
                    &mat3::mat_vec(&rotations[s.keyframe], &s.position),
                ),
            )
        });
    }
    let sightings: Vec<Sighting> = sightings.iter().map(Sighting::new).collect();
    // a landmark is a pose once any sighting knows its rotation, else a point
    let mut landmark_dims = vec![3; landmark_count];
    for s in sightings.iter().filter(|s| s.knows_rotation()) {
        landmark_dims[s.landmark] = 6;
    }
    let (landmark_rotation, landmark): (Vec<Mat3>, Vec<Vec3>) = landmark
        .into_iter()
        .zip(&landmark_dims)
        .map(|(l, &dims)| match l {
            Some((r, p)) if dims == 6 => (r, p),
            Some((_, p)) => (mat3::identity(), p),
            None => (mat3::identity(), [0.0; 3]),
        })
        .unzip();
    let mut state = State {
        rotation: rotations.to_vec(),
        position: positions.to_vec(),
        landmark,
        landmark_rotation,
    };
    // the solve's start (the seed where it fits, else the odometry), which `GncBentState` may solve from again
    let start_state = state.clone();
    let sightings = &sightings[..];
    let pattern = Pattern::new(
        free,
        odometry.iter().chain(closures),
        unary,
        sightings,
        &landmark_dims,
        config.planar,
        config.factorization_threads,
    );
    // GNC with truncated least squares (Yang et al. 2020): start convex, tighten until each closure is in or out
    let residual =
        |state: &State| -> Vec<f64> { closures.iter().map(|e| whitened_squared(e, state)).collect() };
    // GNC's starting mu from the start's residuals (as GTSAM's GncOptimizer): worse start, gentler tightening
    let worst = residual(&state)
        .into_iter()
        .zip(&seeded_out)
        .filter(|&(_, &out)| !out)
        .fold(0.0, |worst: f64, (r, _)| worst.max(r));
    let mut weights: Vec<f64> = seeded_out.iter().map(|&out| if out { 0.0 } else { 1.0 }).collect();
    // position priors: GNC-weighted the same way, against the 3-DoF cutoff
    let unary_threshold = crate::loop_overlap::chi2_inverse_3dof(config.gnc_inlier_probability);
    let unary_residuals =
        |state: &State| -> Vec<f64> { unary.iter().map(|u| unary_whitened(u, state)).collect() };
    let unary_worst = unary_residuals(&state).into_iter().fold(0.0, f64::max);
    let mut unary_weights = vec![1.0; unary.len()];
    // landmark sightings: the same, each against the cutoff for its known dims; residuals as fractions of that cutoff
    let sighting_thresholds: Vec<f64> = sightings
        .iter()
        .map(|s| landmarks::chi2_inverse(config.gnc_inlier_probability, s.known.max(1)))
        .collect();
    let sighting_residuals = |state: &State| -> Vec<f64> {
        sightings
            .iter()
            .zip(&sighting_thresholds)
            .map(|(s, t)| s.whitened(state) / t)
            .collect()
    };
    let sighting_worst = if judge_sightings {
        sighting_residuals(&state).into_iter().fold(0.0, f64::max)
    } else {
        0.0
    };
    let mut sighting_weights = vec![1.0; sightings.len()];
    let tracing = solve_log_path().is_some();
    let initial_cost = if tracing {
        cost_parts(
            &state,
            odometry,
            closures,
            &vec![1.0; closures.len()],
            unary,
            &unary_weights,
            sightings,
            &sighting_weights,
        )
    } else {
        [f64::NAN; 3]
    };
    let (mut gnc_iterations, mut gnc_mu, mut gnc_stop) = (0, f64::NAN, "under_cutoff");
    levenberg_marquardt(
        &mut state,
        &pattern,
        odometry,
        closures,
        &weights,
        unary,
        &unary_weights,
        sightings,
        &sighting_weights,
        config.lm_relative_error_tolerance,
        config.lm_max_iterations,
    );
    let mut r2 = residual(&state);
    let mut u2 = unary_residuals(&state);
    let mut s2 = sighting_residuals(&state);
    let gnc_ran = worst > threshold || unary_worst > unary_threshold || sighting_worst > 1.0;
    if gnc_ran {
        // the gentlest start any factor kind that exceeds its own cutoff needs (a kind under its cutoff sets none); the
        // weights need μ > 0, and the least positive normal f64 is the least such μ
        let start = |worst: f64, threshold: f64| {
            (worst > threshold).then(|| threshold / (2.0 * worst - threshold))
        };
        let gm = config.gnc_geman_mcclure;
        // Geman-McClure (GTSAM's GncLossType::GM) starts convex at μ = 2 r²max / c̄² and shrinks to 1
        let mut mu = if gm {
            [(worst, threshold), (unary_worst, unary_threshold), (sighting_worst, 1.0)]
                .into_iter()
                .map(|(worst, threshold)| 2.0 * worst / threshold)
                .fold(1.0, f64::max)
        } else {
            [
                start(worst, threshold),
                start(unary_worst, unary_threshold),
                start(sighting_worst, 1.0),
            ]
            .into_iter()
            .flatten()
            .fold(f64::INFINITY, f64::min)
            .max(GTSAM_LEAST_START_MU)
        };
        // the μ from which residual r's TLS weight is 0 or 1: r <= μ/(μ+1) c̄² or r >= (μ+1)/μ c̄² (never, at r = c̄²)
        let settles_at = |r: f64, threshold: f64| {
            if r < threshold {
                r / (threshold - r)
            } else if r > threshold {
                threshold / (r - threshold)
            } else {
                f64::INFINITY
            }
        };
        let tls = |r: f64, threshold: f64, mu: f64| {
            if gm {
                return (mu * threshold / (r + mu * threshold)).powi(2);
            }
            if mu >= settles_at(r, threshold) {
                if r < threshold { 1.0 } else { 0.0 }
            } else {
                ((threshold * mu * (mu + 1.0) / r).sqrt() - mu).clamp(0.0, 1.0)
            }
        };
        // until every weight settles, or μ passes 2/ε: the band (μ/(μ+1), (μ+1)/μ)·c̄² is then narrower than f64 resolves
        // around c̄², so only a residual exactly at its cutoff can still be between (the verdict below decides it)
        // GTSAM's GncOptimizer stops: every weight 0 or 1, the weighted cost changing by under GTSAM_RELATIVE_COST_TOL
        // of the last round's, or GTSAM_MAX_ITERATIONS rounds. Not its weightsTol (1e-4): at the start μ a closure far past
        // its cutoff weighs under 1e-4, so with large drift every round-one weight reads as settled and GNC stops having
        // judged nothing (huge_l1: all closures out from the first round on)
        let weighted_cost = |state: &State, weights: &[f64], unary_weights: &[f64], sighting_weights: &[f64]| -> f64 {
            cost_parts(state, odometry, closures, weights, unary, unary_weights, sightings, sighting_weights).iter().sum()
        };
        let mut previous_cost = weighted_cost(&state, &weights, &unary_weights, &sighting_weights);
        gnc_stop = "max_iterations";
        while gnc_iterations < GTSAM_MAX_ITERATIONS {
            gnc_iterations += 1;
            gnc_mu = mu;
            for (w, &r) in weights.iter_mut().zip(&r2) {
                *w = tls(r, threshold, mu);
            }
            for (w, &r) in unary_weights.iter_mut().zip(&u2) {
                *w = tls(r, unary_threshold, mu);
            }
            if judge_sightings {
                for (w, &r) in sighting_weights.iter_mut().zip(&s2) {
                    *w = tls(r, 1.0, mu);
                }
            }
            if config.gnc_bent_state == GncBentState::Gtsam {
                state = start_state.clone();
            }
            levenberg_marquardt(
                &mut state,
                &pattern,
                odometry,
                closures,
                &weights,
                unary,
                &unary_weights,
                sightings,
                &sighting_weights,
                config.lm_relative_error_tolerance,
                config.lm_max_iterations,
            );
            r2 = residual(&state);
            u2 = unary_residuals(&state);
            s2 = sighting_residuals(&state);
            let settled = weights
                .iter()
                .chain(&unary_weights)
                .chain(&sighting_weights)
                .all(|&w| w == 0.0 || w == 1.0);
            let round_cost = weighted_cost(&state, &weights, &unary_weights, &sighting_weights);
            // Geman-McClure ends with its round at μ = 1 (GTSAM's checkMuConvergence)
            if gm && mu <= 1.0 {
                gnc_stop = "converged";
                break;
            }
            let settled = settled && !gm;
            // (GTSAM floors the previous cost at 1e-7)
            if settled || (round_cost - previous_cost).abs() / previous_cost.max(1e-7) < GTSAM_RELATIVE_COST_TOL {
                gnc_stop = if settled { "converged" } else { "cost_converged" };
                break;
            }
            previous_cost = round_cost;
            mu = if gm { (mu / MU_GROWTH).max(1.0) } else { mu * MU_GROWTH };
        }
    } else if seeded_out.iter().any(|&out| out) {
        // no GNC: a closure that started out comes back in once the solve puts it under the cutoff
        let mut readmitted = false;
        for ((w, &r), &out) in weights.iter_mut().zip(&r2).zip(&seeded_out) {
            if out && r <= threshold {
                *w = 1.0;
                readmitted = true;
            }
        }
        if readmitted {
            levenberg_marquardt(
                &mut state,
                &pattern,
                odometry,
                closures,
                &weights,
                unary,
                &unary_weights,
                sightings,
                &sighting_weights,
                config.lm_relative_error_tolerance,
                config.lm_max_iterations,
            );
        }
    }
    // after GNC, TLS's own verdict (its μ -> ∞ limit) at GNC's final state: in iff within the cutoff; without GNC, the
    // weights (1, or 0 for a seeded-out closure not readmitted)
    let verdict = |residuals: &[f64], threshold: f64| -> Vec<f64> {
        residuals
            .iter()
            .map(|&r| {
                if config.gnc_geman_mcclure {
                    (threshold / (r + threshold)).powi(2)
                } else if r <= threshold {
                    1.0
                } else {
                    0.0
                }
            })
            .collect()
    };
    let (kept, unary_kept, sighting_kept) = if gnc_ran {
        (
            verdict(&r2, threshold),
            verdict(&u2, unary_threshold),
            if judge_sightings { verdict(&s2, 1.0) } else { sighting_weights.clone() },
        )
    } else {
        (weights.clone(), unary_weights.clone(), sighting_weights.clone())
    };
    let gnc_weights = if tracing { weights } else { Vec::new() };

    // the kept closures Huber-weighted past GNC's own cutoff on their whitened norm (the inlier probability's
    // chi-square quantile on the closure's dof), so a closure within the cutoff keeps its full weight
    let huber_k = threshold.sqrt();
    let polish = |mut state: State| {
        let mut huber = kept.clone();
        let mut objective = f64::INFINITY;
        let terms = 6 * (odometry.len() + closures.len() + sightings.len()) + 3 * unary.len();
        let converged = loop {
            let converged = levenberg_marquardt(
                &mut state,
                &pattern,
                odometry,
                closures,
                &huber,
                unary,
                &unary_kept,
                sightings,
                &sighting_kept,
                config.lm_relative_error_tolerance,
                config.lm_max_iterations,
            );
            // IRLS: w = min(1, k / |r|) makes w r² touch Huber's ρ(r) at r, so each round lowers Σρ
            let (mut moved, mut huber_cost) = (false, 0.0);
            for (h, (e, &k)) in huber.iter_mut().zip(closures.iter().zip(&kept)) {
                let r = whitened_squared(e, &state).sqrt();
                // Geman-McClure's own IRLS (ρ = c̄² r² / (c̄² + r²), w = (c̄² / (c̄² + r²))²) on every closure GNC judged
                let (weight, rho) = if config.gnc_geman_mcclure && gnc_iterations > 0 {
                    let c = huber_k * huber_k;
                    ((c / (c + r * r)).powi(2), c * r * r / (c + r * r))
                } else if r > huber_k {
                    (k * huber_k / r, k * (2.0 * huber_k * r - huber_k * huber_k))
                } else {
                    (k, k * r * r)
                };
                moved |= weight != *h;
                huber_cost += rho;
                *h = weight;
            }
            let total = huber_cost
                + cost(&state, odometry, &[], &[], unary, &unary_kept, sightings, &sighting_kept);
            // the weights are a fixed point, or a round lowers Σρ by no more than the LM stop's share (or what the cost
            // resolves)
            let drop = objective - total;
            if !moved
                || drop <= config.lm_relative_error_tolerance * (total + 1.0)
                || drop <= cost_resolution(total, terms)
            {
                break converged;
            }
            objective = total;
        };
        let error = 0.5
            * cost(
                &state,
                odometry,
                closures,
                &huber,
                unary,
                &unary_kept,
                sightings,
                &sighting_kept,
            );
        (state, huber, error, converged)
    };
    // only GNC's rounds bend the graph: without them the final solve continues from where the start's LM left it
    let (state, huber, error, converged) = match config.gnc_bent_state {
        _ if gnc_iterations == 0 => polish(state),
        GncBentState::Rc4 => {
            let (from_gnc, from_start) = (polish(state), polish(start_state));
            if from_start.2 < from_gnc.2 { from_start } else { from_gnc }
        }
        GncBentState::Gtsam => polish(start_state),
    };
    let relative_position_covariance = relative_position_covariances(
        &state,
        &pattern,
        odometry,
        closures,
        &huber,
        unary,
        &unary_kept,
        sightings,
        &sighting_kept,
        positions.len() - 1,
    )
    .unwrap_or_default();
    // a planar solve measures no evidence: its z and tilt sources are held, not estimated
    let learned_evidence = config.learned_evidence && !config.planar;
    // only the kept closures' PCM core speaks for the noise: a contradicted kept closure would read as odometry error
    let evidence_weights: Vec<f64> = if !learned_evidence {
        Vec::new()
    } else if config.evidence_core {
        let kept_closures: Vec<(usize, Edge)> = closures
            .iter()
            .zip(&huber)
            .enumerate()
            .filter(|(_, (_, &w))| w > 0.0)
            .map(|(i, (e, _))| (i, *e))
            .collect();
        let edges: Vec<Edge> = kept_closures.iter().map(|&(_, e)| e).collect();
        let consistent = consistent_closures(&edges, odometry, config);
        let mut weights = vec![0.0; closures.len()];
        for ((i, _), held) in kept_closures.iter().zip(consistent) {
            if held {
                weights[*i] = huber[*i];
            }
        }
        weights
    } else {
        huber.clone()
    };
    // evidence is read only at the minimum of a solve of what it weighs: residuals a solve left are no one's noise
    let odometry_error_estimate_evidence = if learned_evidence {
        let mut evidence_state = state.clone();
        let converged = levenberg_marquardt(
            &mut evidence_state,
            &pattern,
            odometry,
            closures,
            &evidence_weights,
            unary,
            &unary_kept,
            sightings,
            &sighting_kept,
            config.lm_relative_error_tolerance,
            config.lm_max_iterations,
        );
        converged
            .then(|| {
                odometry_error_estimate_evidence(
                    &evidence_state,
                    &pattern,
                    odometry,
                    closures,
                    &evidence_weights,
                    unary,
                    &unary_kept,
                    sightings,
                    &sighting_kept,
                )
            })
            .flatten()
    } else {
        None
    };
    let trace = tracing.then(|| SolveTrace {
        closure_residuals: residual(&state),
        cutoff: threshold,
        gnc_iterations,
        gnc_mu,
        gnc_stop,
        gnc_weights,
        initial_cost,
        final_cost: cost_parts(
            &state,
            odometry,
            closures,
            &huber,
            unary,
            &unary_kept,
            sightings,
            &sighting_kept,
        ),
    });
    Solution {
        trace,
        seeded,
        odometry_error_estimate_evidence,
        rotations: state.rotation,
        positions: state.position,
        closure_weights: kept,
        prior_weights: unary_kept,
        world_alignment: Vec::new(),
        landmarks: state.landmark,
        landmark_rotations: state.landmark_rotation,
        sighting_weights: sighting_kept,
        error,
        relative_position_covariance,
        converged,
        gnc_rounds: gnc_iterations,
    }
}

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

//! The solve: GNC (truncated least squares) picks inlier closures, then a Huber pass on the kept ones, each pass LM.

use crate::mat3::{self, Mat3, Vec3};
use crate::solve::covariance::relative_position_covariances;
use crate::solve::edges::{in_plane, Edge, OUT_OF_PLANE};
use crate::solve::landmarks::{self, LandmarkSighting, Sighting};
use crate::solve::levenberg_marquardt::{cost_resolution, levenberg_marquardt, Pattern};
use crate::solve::odometry_evidence::{consistent_closures, odometry_error_estimate_evidence};
use crate::solve::residuals::{cost, cost_parts, whitened_squared, State};

/// `gnc_bent_state_handling`: LM from GNC's last state can't undo a bend from its loose rounds, so it would publish it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "lowercase")
)]
pub enum GncBentState {
    /// GNC rounds warm-start from the last; the final solve runs from GNC's end and from the start, lower cost wins.
    Rc4,
    /// GNC rounds start from the solve's start (as GTSAM's GncOptimizer), so no bend is inherited.
    Gtsam,
}

/// Published GNC parameter (Yang et al. 2020, GTSAM lambdaStep): μ growth per round; 2 kept a wrong closure on huge_l1.
const MU_GROWTH: f64 = 1.4;
/// GTSAM GncParams defaults: least starting μ, relative cost change that stops GNC, and its round cap.
const GTSAM_LEAST_START_MU: f64 = 1e-6;
const GTSAM_RELATIVE_COST_TOL: f64 = 1e-5;
const GTSAM_MAX_ITERATIONS: usize = 100;
/// GTSAM GncOptimizer's floor on the previous cost in its relative-change stop.
const GTSAM_LEAST_PREVIOUS_COST: f64 = 1e-7;

#[derive(Clone)]
pub struct SolveConfig {
    /// Probability that an inlier closure's residual is within GNC's threshold (sets the chi-square cutoff).
    pub gnc_inlier_probability: f64,
    /// How GNC's rounds and the final solve treat the state GNC's looser rounds bent (`gnc_bent_state_handling`).
    pub gnc_bent_state: GncBentState,
    /// The noise evidence reads only the kept closures' PCM core (`odometry_error_estimate_evidence_core`).
    pub evidence_core: bool,
    /// Compute that evidence (a polishing solve plus Hutchinson traces); it only feeds the logged learned estimate.
    pub learned_evidence: bool,
    /// Per closure, the verdict (1 kept, 0 out, NaN unjudged) GNC starts from; empty = all in (`solve_seed_gnc_verdicts`).
    pub seed_closure_weights: Vec<f64>,
    /// Threads each sparse factorization and solve may use (`solve_factorization_threads`; 1 = sequential).
    pub factorization_threads: usize,
    /// LM stops when a step lowers the cost by no more than this x (cost + 1) (`Config::solve_lm_relative_error_tolerance`).
    pub lm_relative_error_tolerance: f64,
    /// Levenberg-Marquardt's iteration limit (`Config::solve_lm_max_iterations`); reaching it reports not converged.
    pub lm_max_iterations: usize,
    /// Per keyframe, the accepted graph as an alternate start used where it fits (`solve_seed_from_accepted`); empty = none.
    pub seed_start: Vec<(Mat3, Vec3)>,
    /// `planar_pose_graph`: roll, pitch and z held; edges and priors weigh only x, y and yaw (GNC cutoff on 3 components).
    pub planar: bool,
    /// With landmark sightings, warm-start with xy variances times this, shrunk by the ladder to the stated ones; <= 1 = off.
    pub landmark_warm_start_xy_variance_scale: f64,
    pub landmark_warm_start_xy_variance_ladder: f64,
    /// Hutchinson probes for the noise evidence's traces (`Config::odometry_error_estimate_trace_probes`).
    pub trace_probes: usize,
    /// A world-position frame's yaw needs spread sd above this x noise sd (`Config::world_position_yaw_min_spread_over_noise`).
    pub yaw_min_spread_over_noise: f64,
    /// Keep GNC's trace (costs, stop) for the solve log (`Config::solve_log_path` set).
    pub trace: bool,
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
    /// How GNC reached this solution, only when `Config::solve_log_path` is set.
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
    /// "under_cutoff" (GNC never ran), "converged" (weights 0/1) or "at_resolution" (μ past 2/ε, a residual at its cutoff).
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
    // a re-sighting across a drifted loop can't turn through stiff xy edges, so solve loose in xy first, then stiffen by stages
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
    // closure chi-square cutoff on the weighed components: all 6, or the in-plane 3 when planar
    let closure_dof = if config.planar {
        6 - OUT_OF_PLANE.len()
    } else {
        6
    };
    let threshold = landmarks::chi2_inverse(config.gnc_inlier_probability, closure_dof);
    // start from the seed (the newest adopted map) when there is one: GNC judges each closure from there
    let seeded =
        config.seed_start.len() == rotations.len() && unary.is_empty() && sightings.is_empty();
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
    let residual = |state: &State| -> Vec<f64> {
        closures
            .iter()
            .map(|e| whitened_squared(e, state))
            .collect()
    };
    // GNC's starting mu from the start's residuals (as GTSAM's GncOptimizer): worse start, gentler tightening
    let worst = residual(&state)
        .into_iter()
        .zip(&seeded_out)
        .filter(|&(_, &out)| !out)
        .fold(0.0, |worst: f64, (r, _)| worst.max(r));
    let mut weights: Vec<f64> = seeded_out
        .iter()
        .map(|&out| if out { 0.0 } else { 1.0 })
        .collect();
    // position priors: GNC-weighted the same way, against the 3-DoF cutoff
    let unary_threshold = crate::loop_overlap::chi2_inverse_3dof(config.gnc_inlier_probability);
    let unary_residuals =
        |state: &State| -> Vec<f64> { unary.iter().map(|u| unary_whitened(u, state)).collect() };
    let unary_worst = unary_residuals(&state).into_iter().fold(0.0, f64::max);
    let mut unary_weights = vec![1.0; unary.len()];
    // landmark sightings: the same, each against the cutoff for its known dims and its own inlier probability (infinite
    // for a known inlier, so it is always in); residuals as fractions of that cutoff
    let sighting_thresholds: Vec<f64> = sightings
        .iter()
        .map(|s| {
            let p = landmarks::inlier_probability_or(
                s.inlier_probability,
                config.gnc_inlier_probability,
            );
            landmarks::inlier_cutoff(p, s.known.max(1))
        })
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
    let tracing = config.trace;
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
        // the gentlest start any over-cutoff factor kind needs; μ must be > 0, so the least positive normal f64 at minimum
        let start = |worst: f64, threshold: f64| {
            (worst > threshold).then(|| threshold / (2.0 * worst - threshold))
        };
        let mut mu = [
            start(worst, threshold),
            start(unary_worst, unary_threshold),
            start(sighting_worst, 1.0),
        ]
        .into_iter()
        .flatten()
        .fold(f64::INFINITY, f64::min)
        .max(GTSAM_LEAST_START_MU);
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
            if mu >= settles_at(r, threshold) {
                if r < threshold {
                    1.0
                } else {
                    0.0
                }
            } else {
                ((threshold * mu * (mu + 1.0) / r).sqrt() - mu).clamp(0.0, 1.0)
            }
        };
        // GTSAM's GncOptimizer stops (all weights 0/1, cost change under tol, round cap), not its weightsTol: huge_l1 stopped round one
        let weighted_cost = |state: &State,
                             weights: &[f64],
                             unary_weights: &[f64],
                             sighting_weights: &[f64]|
         -> f64 {
            cost_parts(
                state,
                odometry,
                closures,
                weights,
                unary,
                unary_weights,
                sightings,
                sighting_weights,
            )
            .iter()
            .sum()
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
            // (GTSAM floors the previous cost at 1e-7)
            if settled
                || (round_cost - previous_cost).abs() / previous_cost.max(GTSAM_LEAST_PREVIOUS_COST)
                    < GTSAM_RELATIVE_COST_TOL
            {
                gnc_stop = if settled {
                    "converged"
                } else {
                    "cost_converged"
                };
                break;
            }
            previous_cost = round_cost;
            mu *= MU_GROWTH;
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
    // after GNC, TLS's own verdict (μ -> ∞): in iff within the cutoff; without GNC, the seeded weights
    let verdict = |residuals: &[f64], threshold: f64| -> Vec<f64> {
        residuals
            .iter()
            .map(|&r| if r <= threshold { 1.0 } else { 0.0 })
            .collect()
    };
    let (kept, unary_kept, sighting_kept) = if gnc_ran {
        (
            verdict(&r2, threshold),
            verdict(&u2, unary_threshold),
            if judge_sightings {
                verdict(&s2, 1.0)
            } else {
                sighting_weights.clone()
            },
        )
    } else {
        (
            weights.clone(),
            unary_weights.clone(),
            sighting_weights.clone(),
        )
    };
    let gnc_weights = if tracing { weights } else { Vec::new() };

    // kept closures Huber-weighted past GNC's cutoff, so a closure within it keeps full weight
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
                let (weight, rho) = if r > huber_k {
                    (k * huber_k / r, k * (2.0 * huber_k * r - huber_k * huber_k))
                } else {
                    (k, k * r * r)
                };
                moved |= weight != *h;
                huber_cost += rho;
                *h = weight;
            }
            let total = huber_cost
                + cost(
                    &state,
                    odometry,
                    &[],
                    &[],
                    unary,
                    &unary_kept,
                    sightings,
                    &sighting_kept,
                );
            // stop at a fixed point, or when a round lowers Σρ by no more than the LM stop's share (or what the cost resolves)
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
            if from_start.2 < from_gnc.2 {
                from_start
            } else {
                from_gnc
            }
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
                    config.trace_probes,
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

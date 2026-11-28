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

//! Pose graph over keyframe poses: Levenberg-Marquardt on a sparse Cholesky, GNC (truncated least squares) picking inlier
//! closures by agreement with the odometry and each other, then a Huber pass on the kept ones.

use faer::dyn_stack::{MemBuffer, MemStack};
use faer::sparse::linalg::cholesky::{
    factorize_symbolic_cholesky, CholeskySymbolicParams, LltRef, SymbolicCholesky, SymbolicCholeskyRaw, SymmetricOrdering,
};
use faer::sparse::linalg::SupernodalThreshold;
use faer::sparse::{Argsort, Pair, SparseColMat, SymbolicSparseColMat};
use faer::{Conj, Mat, Par, Side};

use crate::store::KeyFrames;
use crate::gsc_pgo::{CommittedClosure, Config};
use crate::landmarks::{self, Sighting};
use crate::mat3::{self, Mat3, Vec3};

pub use crate::landmarks::LandmarkSighting;
pub use crate::noise::{blocks6, mat6_mul, transpose6, Mat6, Noise};
pub use crate::world_positions::{solve_with_priors, PositionPrior};

/// Relative pose `from` -> `to` in `from`'s frame (R_to = R_from rotation, p_to = p_from + R_from translation).
#[derive(Clone, Copy, Debug)]
pub struct Edge {
    pub from: usize,
    pub to: usize,
    pub rotation: Mat3,
    pub translation: Vec3,
    /// Per residual component (rotation, then translation), its variance: the covariance's diagonal when `noise` is set.
    pub variances: [f64; 6],
    /// Correlated noise (a closure's fit covariance); None = independent components at `variances`.
    pub noise: Option<Noise>,
}

impl Edge {
    /// An edge with correlated `noise` (its variances the covariance's diagonal).
    pub fn correlated(from: usize, to: usize, rotation: Mat3, translation: Vec3, noise: Noise) -> Edge {
        Edge {
            from,
            to,
            rotation,
            translation,
            variances: std::array::from_fn(|k| noise.covariance[k][k]),
            noise: Some(noise),
        }
    }
    /// Its covariance in `Edge` order (the variances on the diagonal when uncorrelated).
    pub fn covariance(&self) -> Mat6 {
        match &self.noise {
            Some(noise) => noise.covariance,
            None => std::array::from_fn(|i| std::array::from_fn(|j| if i == j { self.variances[i] } else { 0.0 })),
        }
    }
    /// The 3x3 covariance block of components `row..row + 3` with `col..col + 3` (0 = rotation, 3 = translation).
    pub fn covariance_block(&self, row: usize, col: usize) -> Mat3 {
        let covariance = self.covariance();
        std::array::from_fn(|i| std::array::from_fn(|j| covariance[row + i][col + j]))
    }
    /// The residual and Jacobians whitened when correlated, with each component's divisor (its variances when
    /// uncorrelated, 1 once whitened): the whitened square is Σ r_k² / divisor_k.
    fn whitened(&self, (r, jf, jt): Linearized) -> (Linearized, [f64; 6]) {
        match &self.noise {
            Some(noise) => (
                (noise.whiten(&r), noise.whiten_jacobian(&jf), noise.whiten_jacobian(&jt)),
                [1.0; 6],
            ),
            None => ((r, jf, jt), self.variances),
        }
    }
    /// Its whitened squared residual r.
    fn whitened_square(&self, r: &[f64; 6]) -> f64 {
        match &self.noise {
            Some(noise) => noise.whiten(r).iter().map(|v| v * v).sum(),
            None => (0..6).map(|k| r[k] * r[k] / self.variances[k]).sum(),
        }
    }
}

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

#[derive(Clone)]
pub struct SolveConfig {
    /// Probability that an inlier closure's residual is within GNC's threshold (sets the chi-square cutoff).
    pub gnc_inlier_probability: f64,
    /// GNC's μ grows by this factor per round (`closure_gnc_mu_growth`).
    pub gnc_mu_growth: f64,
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

/// An edge's roll, pitch and z components (`Edge` order), which a planar solve holds.
const OUT_OF_PLANE: [usize; 3] = [0, 1, 5];

/// `SolveConfig::planar`: the edges with their roll, pitch and z components weightless (zero by construction, held anyway).
fn in_plane(edges: &[Edge]) -> Vec<Edge> {
    edges
        .iter()
        .map(|e| {
            let mut e = *e;
            for k in OUT_OF_PLANE {
                e.variances[k] = f64::INFINITY;
            }
            e.noise = e.noise.map(|noise| noise.in_plane());
            e
        })
        .collect()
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
}

/// `GSC_SOLVE_LOG=<path>`: one JSON line per adopted solve (`GscPgo::apply_solve`); read once, unset costs nothing.
pub fn solve_log_path() -> Option<&'static std::path::Path> {
    static PATH: std::sync::OnceLock<Option<std::path::PathBuf>> = std::sync::OnceLock::new();
    PATH.get_or_init(|| std::env::var_os("GSC_SOLVE_LOG").map(std::path::PathBuf::from))
        .as_deref()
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

fn unary_residual(u: &Unary, state: &State) -> Vec3 {
    let sensor = mat3::add(
        &state.position[u.keyframe],
        &mat3::mat_vec(&state.rotation[u.keyframe], &u.lever),
    );
    mat3::sub(&sensor, &u.position)
}

fn unary_whitened(u: &Unary, state: &State) -> f64 {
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
    // use the seed only where it already fits what GNC would weigh; otherwise start from the odometry
    let seeded = config.seed_start.len() == rotations.len() && unary.is_empty() && sightings.is_empty() && {
        let (rotation, position) = config.seed_start.iter().copied().unzip();
        let probe = State {
            rotation,
            position,
            landmark: Vec::new(),
            landmark_rotation: Vec::new(),
        };
        closures
            .iter()
            .zip(&seeded_out)
            .all(|(e, &out)| out || whitened_squared(e, &probe) <= threshold)
    };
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
        let mut mu = [
            start(worst, threshold),
            start(unary_worst, unary_threshold),
            start(sighting_worst, 1.0),
        ]
        .into_iter()
        .flatten()
        .fold(f64::INFINITY, f64::min)
        .max(f64::MIN_POSITIVE);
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
                if r < threshold { 1.0 } else { 0.0 }
            } else {
                ((threshold * mu * (mu + 1.0) / r).sqrt() - mu).clamp(0.0, 1.0)
            }
        };
        // until every weight settles, or μ passes 2/ε: the band (μ/(μ+1), (μ+1)/μ)·c̄² is then narrower than f64 resolves
        // around c̄², so only a residual exactly at its cutoff can still be between (the verdict below decides it)
        gnc_stop = "at_resolution";
        while mu < 2.0 / f64::EPSILON {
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
            );
            r2 = residual(&state);
            u2 = unary_residuals(&state);
            s2 = sighting_residuals(&state);
            // GTSAM's GncOptimizer stop: every weight this round solved with is 0 or 1 (the TLS weights are exactly
            // binary outside their band, so no tolerance)
            let settled = weights
                .iter()
                .chain(&unary_weights)
                .chain(&sighting_weights)
                .all(|&w| w == 0.0 || w == 1.0);
            if settled {
                gnc_stop = "converged";
                break;
            }
            mu *= config.gnc_mu_growth;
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
            );
        }
    }
    // after GNC, TLS's own verdict (its μ -> ∞ limit) at GNC's final state: in iff within the cutoff; without GNC, the
    // weights (1, or 0 for a seeded-out closure not readmitted)
    let verdict = |residuals: &[f64], threshold: f64| -> Vec<f64> {
        residuals.iter().map(|&r| if r <= threshold { 1.0 } else { 0.0 }).collect()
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
                + cost(&state, odometry, &[], &[], unary, &unary_kept, sightings, &sighting_kept);
            // the weights are a fixed point, or a round no longer lowers Σρ by more than the cost resolves
            if !moved || objective - total <= cost_resolution(total, terms) {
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
    }
}

/// The noise source (xy, z, yaw, roll/pitch) of each odometry residual component [rotation x, y, z, translation x, y, z].
const RESIDUAL_SOURCE: [usize; 6] = [3, 3, 2, 0, 0, 1];

/// Förstner variance components per source: (whitened residual sum of squares, Hutchinson-estimated redundancy).
#[allow(clippy::too_many_arguments)]
fn odometry_error_estimate_evidence(
    state: &State,
    pattern: &Pattern,
    odometry: &[Edge],
    closures: &[Edge],
    closure_weights: &[f64],
    unary: &[Unary],
    unary_weights: &[f64],
    sightings: &[Sighting],
    sighting_weights: &[f64],
) -> Option<[(f64, f64); 6]> {
    let size = pattern.size;
    let factor = |cw: &[f64], uw: &[f64], sw: &[f64]| {
        let (mut values, _, diagonal) = normal_equations(
            state, pattern, odometry, closures, cw, unary, uw, sightings, sw,
        );
        values.extend(damping_diagonal(&diagonal).map(|d| LEAST_DAMPING * d));
        let hessian =
            SparseColMat::new_from_argsort(pattern.symbolic.clone(), &pattern.order, &values)
                .ok()?;
        Factor::new(pattern, &hessian)
    };
    let full = factor(closure_weights, unary_weights, sighting_weights)?;
    // the odometry alone: everything else at weight 0 (keeping the pattern's fill order)
    let odometry_only = factor(
        &vec![0.0; closures.len()],
        &vec![0.0; unary.len()],
        &vec![0.0; sightings.len()],
    )?;
    let linear: Vec<Linearized> =
        odometry.iter().map(|e| linearize(e, state)).collect();
    let mut evidence = [(0.0, 0.0); 6];
    for (e, (r, _, _)) in odometry.iter().zip(&linear) {
        for k in 0..6 {
            evidence[RESIDUAL_SOURCE[k]].0 += r[k] * r[k] / e.variances[k];
        }
    }
    // a deterministic +-1 sequence (the trace is an expectation over any such sequence)
    let sign = |probe: usize, i: usize| {
        let x = ((probe * 7919 + i * 104729) as f64 * 12.9898).sin() * 43758.5453;
        if x.rem_euclid(1.0) < 0.5 {
            -1.0
        } else {
            1.0
        }
    };
    // r_c = tr(K_c D K_c^T), D = N_odo^-1 - N^-1 (eigenvalues in [0, 1]): ±1 probes estimate it to ~sqrt(2 r_c / probes)
    const PROBES: usize = 32;
    for (source, source_evidence) in evidence.iter_mut().enumerate().take(4) {
        let rows: Vec<(usize, usize)> = (0..odometry.len())
            .flat_map(|e| (0..6).map(move |k| (e, k)))
            .filter(|&(_, k)| RESIDUAL_SOURCE[k] == source)
            .collect();
        for probe in 0..PROBES {
            // u = K_c^T w
            let mut u = Mat::<f64>::zeros(size, 1);
            for (index, &(e, k)) in rows.iter().enumerate() {
                let edge = &odometry[e];
                let weight = sign(probe * 4 + source, index) / edge.variances[k].sqrt();
                let (_, jf, jt) = &linear[e];
                for (slot, j) in [(pattern.slot[edge.from], jf), (pattern.slot[edge.to], jt)] {
                    if let Some(slot) = slot {
                        for i in 0..6 {
                            u[(6 * slot + i, 0)] += j[k][i] * weight;
                        }
                    }
                }
            }
            let mut through_odometry = u.clone();
            odometry_only.solve_in_place(through_odometry.as_mut());
            let mut through_full = u;
            full.solve_in_place(through_full.as_mut());
            // w^T K_c y with y = D u
            let mut estimate = 0.0;
            for (index, &(e, k)) in rows.iter().enumerate() {
                let edge = &odometry[e];
                let weight = sign(probe * 4 + source, index) / edge.variances[k].sqrt();
                let (_, jf, jt) = &linear[e];
                let mut jy = 0.0;
                for (slot, j) in [(pattern.slot[edge.from], jf), (pattern.slot[edge.to], jt)] {
                    if let Some(slot) = slot {
                        for (i, &jki) in j[k].iter().enumerate() {
                            let at = 6 * slot + i;
                            jy += jki * (through_odometry[(at, 0)] - through_full[(at, 0)]);
                        }
                    }
                }
                estimate += weight * jy;
            }
            source_evidence.1 += estimate / PROBES as f64;
        }
    }
    // closure rotation/translation as two more sources (redundancy tr(I - K N^-1 K^T), same probes)
    let closure_linear: Vec<ClosureLinearized> = closures
        .iter()
        .enumerate()
        .filter(|&(i, _)| closure_weights[i] > 0.0)
        .map(|(i, e)| {
            // correlated: the whitened rotation rows read the rotation given the translation (`Noise::whitening`)
            let ((r, jf, jt), divisor) = e.whitened(linearize(e, state));
            (i, r, jf, jt, divisor)
        })
        .collect();
    for &(i, r, _, _, divisor) in &closure_linear {
        for k in 0..6 {
            evidence[4 + k / 3].0 += closure_weights[i] * r[k] * r[k] / divisor[k];
        }
    }
    for group in 0..2 {
        let rows: Vec<(usize, usize)> = (0..closure_linear.len())
            .flat_map(|c| (3 * group..3 * group + 3).map(move |k| (c, k)))
            .collect();
        let row_weight = |c: usize, k: usize| {
            let (i, .., divisor) = closure_linear[c];
            (closure_weights[i] / divisor[k]).sqrt()
        };
        for probe in 0..PROBES {
            let mut u = Mat::<f64>::zeros(size, 1);
            let mut norm = 0.0;
            for (index, &(c, k)) in rows.iter().enumerate() {
                let (i, _, jf, jt, _) = &closure_linear[c];
                let edge = &closures[*i];
                let s = sign(probe * 4 + 4 + group, index);
                norm += s * s;
                let weight = s * row_weight(c, k);
                for (slot, j) in [(pattern.slot[edge.from], jf), (pattern.slot[edge.to], jt)] {
                    if let Some(slot) = slot {
                        for m in 0..6 {
                            u[(6 * slot + m, 0)] += j[k][m] * weight;
                        }
                    }
                }
            }
            let mut y = u;
            full.solve_in_place(y.as_mut());
            let mut projected = 0.0;
            for (index, &(c, k)) in rows.iter().enumerate() {
                let (i, _, jf, jt, _) = &closure_linear[c];
                let edge = &closures[*i];
                let weight = sign(probe * 4 + 4 + group, index) * row_weight(c, k);
                let mut jy = 0.0;
                for (slot, j) in [(pattern.slot[edge.from], jf), (pattern.slot[edge.to], jt)] {
                    if let Some(slot) = slot {
                        for m in 0..6 {
                            jy += j[k][m] * y[(6 * slot + m, 0)];
                        }
                    }
                }
                projected += weight * jy;
            }
            evidence[4 + group].1 += (norm - projected) / PROBES as f64;
        }
    }
    Some(evidence)
}

/// Largest pairwise-agreeing closure set (PCM: odometry cycles within the 3-DoF cutoff), grown greedily; none if only one.
pub fn consistent_closures(
    closures: &[Edge],
    odometry: &[Edge],
    config: &SolveConfig,
) -> Vec<bool> {
    let n = closures.len();
    let cutoff = crate::loop_overlap::chi2_inverse_3dof(config.gnc_inlier_probability);
    type Pose = (Mat3, Vec3);
    let compose = |a: &Pose, b: &Pose| -> Pose {
        (
            mat3::mat_mul(&a.0, &b.0),
            mat3::add(&a.1, &mat3::mat_vec(&a.0, &b.1)),
        )
    };
    let invert = |a: &Pose| -> Pose {
        let back = mat3::transpose(&a.0);
        (back, mat3::scale(&mat3::mat_vec(&back, &a.1), -1.0))
    };
    let world = |rotation: &Mat3, variances: &[f64]| -> Mat3 {
        let scaled: Mat3 =
            std::array::from_fn(|i| std::array::from_fn(|j| rotation[i][j] * variances[j]));
        mat3::mat_mul(&scaled, &mat3::transpose(rotation))
    };
    let around = |lever: &Vec3, covariance: &Mat3| -> Mat3 {
        let skew = mat3::skew(lever);
        mat3::mat_mul(&mat3::mat_mul(&skew, covariance), &mat3::transpose(&skew))
    };
    // odometry prefix sums: a stretch's covariance at q = Q S_A Q^T - Q S_AP - (Q S_AP)^T + S_PAP + S_T (Q = [q]x)
    let keyframes = odometry.iter().map(|e| e.to + 1).max().unwrap_or(0);
    let mut chain: Vec<Pose> = vec![(mat3::identity(), [0.0; 3]); keyframes];
    let mut steps = vec![[[[0.0; 3]; 3]; 4]; keyframes];
    let mut by_from: Vec<Option<&Edge>> = vec![None; keyframes];
    for e in odometry.iter().filter(|e| e.to == e.from + 1) {
        by_from[e.from] = Some(e);
    }
    for k in 1..keyframes {
        let Some(e) = by_from[k - 1] else {
            chain[k] = chain[k - 1];
            steps[k] = steps[k - 1];
            continue;
        };
        chain[k] = compose(&chain[k - 1], &(e.rotation, e.translation));
        let rotation = &chain[k - 1].0;
        let a = world(rotation, &e.variances[..3]);
        let p = mat3::skew(&chain[k].1);
        let ap = mat3::mat_mul(&a, &mat3::transpose(&p));
        let step = [
            world(rotation, &e.variances[3..]),
            a,
            ap,
            mat3::mat_mul(&p, &ap),
        ];
        steps[k] = std::array::from_fn(|m| mat3::add_mat(&steps[k - 1][m], &step[m]));
    }
    let stretch = |a: usize, b: usize, q: &Vec3| -> Mat3 {
        let (low, high) = (a.min(b), a.max(b));
        let part = |m: usize| mat3::sub_mat(&steps[high][m], &steps[low][m]);
        let skew_q = mat3::skew(q);
        let q_ap = mat3::mat_mul(&skew_q, &part(2));
        let q_a_q = mat3::mat_mul(&mat3::mat_mul(&skew_q, &part(1)), &mat3::transpose(&skew_q));
        let lever = mat3::sub_mat(&mat3::sub_mat(&q_a_q, &q_ap), &mat3::transpose(&q_ap));
        mat3::add_mat(&mat3::add_mat(&lever, &part(3)), &part(0))
    };
    let agree = |a: &Edge, b: &Edge| -> bool {
        if [a.from, a.to, b.from, b.to].iter().any(|&k| k >= keyframes) {
            return false;
        }
        let through_a = compose(&chain[a.from], &(a.rotation, a.translation));
        let b_to = compose(&chain[b.from], &(b.rotation, b.translation));
        // the chain after B.to, laid where B puts B.to
        let laid = compose(&b_to, &invert(&chain[b.to]));
        let through_b = compose(&laid, &chain[a.to]);
        let q = through_b.1;
        let after_b = stretch(
            b.to,
            a.to,
            &mat3::mat_vec(&invert(&laid).0, &mat3::sub(&q, &laid.1)),
        );
        let rotate = |rotation: &Mat3, block: &Mat3| {
            mat3::mat_mul(&mat3::mat_mul(rotation, block), &mat3::transpose(rotation))
        };
        // B moves q by R_from δt + (R_to δφ) x (q - B.to): its translation, swung rotation and their cross-covariance
        let swing = mat3::mat_mul(&mat3::skew(&mat3::sub(&q, &b_to.1)), &b_to.0).map(|row| row.map(|v| -v));
        let cross = mat3::mat_mul(
            &mat3::mat_mul(&chain[b.from].0, &b.covariance_block(3, 0)),
            &mat3::transpose(&swing),
        );
        let covariance = [
            rotate(&chain[a.from].0, &a.covariance_block(3, 3)),
            rotate(&chain[b.from].0, &b.covariance_block(3, 3)),
            around(&mat3::sub(&q, &b_to.1), &rotate(&b_to.0, &b.covariance_block(0, 0))),
            cross,
            mat3::transpose(&cross),
            stretch(a.from, b.from, &q),
            mat3::mat_mul(&mat3::mat_mul(&laid.0, &after_b), &mat3::transpose(&laid.0)),
        ]
        .iter()
        .fold([[0.0; 3]; 3], |sum, m| mat3::add_mat(&sum, m));
        let d = mat3::sub(&through_a.1, &q);
        // inverted at unit trace: the variances are far below mat3::inverse's absolute determinant floor
        let trace = covariance[0][0] + covariance[1][1] + covariance[2][2];
        let unit: Mat3 = std::array::from_fn(|i| std::array::from_fn(|j| covariance[i][j] / trace));
        trace > 0.0
            && mat3::inverse(&unit).is_some_and(|information| {
                let id = mat3::mat_vec(&information, &d);
                (d[0] * id[0] + d[1] * id[1] + d[2] * id[2]) / trace < cutoff
            })
    };
    let pairs: Vec<Vec<bool>> = (0..n)
        .map(|i| {
            (0..n)
                .map(|j| i == j || agree(&closures[i], &closures[j]))
                .collect()
        })
        .collect();
    let degree: Vec<usize> = pairs
        .iter()
        .map(|row| row.iter().filter(|&&x| x).count())
        .collect();
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&x, &y| degree[y].cmp(&degree[x]));
    let mut members: Vec<usize> = Vec::new();
    for &i in &order {
        if members.iter().all(|&m| pairs[i][m] && pairs[m][i]) {
            members.push(i);
        }
    }
    let mut held = vec![false; n];
    if members.len() > 1 {
        for m in members {
            held[m] = true;
        }
    }
    held
}

/// Keyframe `tip`'s position covariance seen from each keyframe (m², world axes), via Takahashi on the Cholesky factor.
#[allow(clippy::too_many_arguments)]
fn relative_position_covariances(
    state: &State,
    pattern: &Pattern,
    odometry: &[Edge],
    closures: &[Edge],
    closure_weights: &[f64],
    unary: &[Unary],
    unary_weights: &[f64],
    sightings: &[Sighting],
    sighting_weights: &[f64],
    tip: usize,
) -> Option<Vec<Mat3>> {
    let size = pattern.size;
    let (mut values, _, diagonal) = normal_equations(
        state,
        pattern,
        odometry,
        closures,
        closure_weights,
        unary,
        unary_weights,
        sightings,
        sighting_weights,
    );
    // the pattern's damping diagonal, at Levenberg-Marquardt's smallest damping
    values.extend(damping_diagonal(&diagonal).map(|d| LEAST_DAMPING * d));
    let hessian =
        SparseColMat::new_from_argsort(pattern.symbolic.clone(), &pattern.order, &values).ok()?;
    let symbolic = factorize_symbolic_cholesky(
        hessian.symbolic(),
        Side::Lower,
        SymmetricOrdering::Amd,
        CholeskySymbolicParams {
            // the recursion walks the factor column by column
            supernodal_flop_ratio_threshold: SupernodalThreshold::FORCE_SIMPLICIAL,
            ..Default::default()
        },
    )
    .ok()?;
    let mut factor = vec![0.0; symbolic.len_val()];
    let par = Par::Seq;
    let tip_slot = pattern.slot[tip]?;
    // Σ's position columns of the tip: one solve with the tip's three position unit vectors
    let mut tip_columns =
        Mat::<f64>::from_fn(size, 3, |i, c| (i == 6 * tip_slot + 3 + c) as u8 as f64);
    {
        let llt = symbolic
            .factorize_numeric_llt(
                &mut factor,
                hessian.as_ref(),
                Side::Lower,
                Default::default(),
                par,
                MemStack::new(&mut MemBuffer::new(
                    symbolic.factorize_numeric_llt_scratch::<f64>(par, Default::default()),
                )),
                Default::default(),
            )
            .ok()?;
        llt.solve_in_place_with_conj(
            Conj::No,
            tip_columns.as_mut(),
            par,
            MemStack::new(&mut MemBuffer::new(
                llt.solve_in_place_scratch::<f64>(3, par),
            )),
        );
    }
    // planar: a held dof is known exactly (its pivot is only the damping)
    let held = |i: usize| pattern.held.get(i).copied().unwrap_or(false);
    for i in (0..size).filter(|&i| held(i)) {
        for c in 0..3 {
            tip_columns[(i, c)] = 0.0;
        }
    }
    let SymbolicCholeskyRaw::Simplicial(simplicial) = symbolic.raw() else {
        return None;
    };
    let (col_ptr, row_idx) = (simplicial.col_ptr(), simplicial.row_idx());
    let (_, inverse_order) = symbolic.perm()?.arrays();
    // Σ in the factor's order, at the factor's pattern: column j from the columns after it
    let mut sigma = vec![0.0; factor.len()];
    let at = |sigma: &[f64], row: usize, col: usize| -> f64 {
        let (row, col) = (row.max(col), row.min(col));
        let span = col_ptr[col]..col_ptr[col + 1];
        row_idx[span.clone()]
            .binary_search(&row)
            .map_or(0.0, |k| sigma[span.start + k])
    };
    for j in (0..size).rev() {
        let (first, end) = (col_ptr[j], col_ptr[j + 1]);
        let pivot = factor[first];
        for p in first + 1..end {
            let i = row_idx[p];
            let sum: f64 = (first + 1..end)
                .map(|q| factor[q] * at(&sigma, i, row_idx[q]))
                .sum();
            sigma[p] = -sum / pivot;
        }
        let sum: f64 = (first + 1..end).map(|q| factor[q] * sigma[q]).sum();
        sigma[first] = (1.0 / pivot - sum) / pivot;
    }
    let entry = |slot: usize, u: usize, v: usize| {
        if held(6 * slot + u) || held(6 * slot + v) {
            return 0.0;
        }
        at(
            &sigma,
            inverse_order[6 * slot + u],
            inverse_order[6 * slot + v],
        )
    };
    let tip_block: Mat3 =
        std::array::from_fn(|u| std::array::from_fn(|v| tip_columns[(6 * tip_slot + 3 + u, v)]));
    let mul = |a: &Mat3, b: &Mat3| mat3::mat_mul(a, b);
    let t = mat3::transpose;
    Some(
        pattern
            .slot
            .iter()
            .enumerate()
            .map(|(k, slot)| {
                let Some(s) = *slot else { return tip_block };
                // the tip's offset in k's frame, in world axes: δ = δp_tip - δp_k + skew(p_tip - p_k) R_k δθ_k
                let lever = mul(
                    &mat3::skew(&mat3::sub(&state.position[tip], &state.position[k])),
                    &state.rotation[k],
                );
                let block = |r: usize, c: usize| -> Mat3 {
                    std::array::from_fn(|u| std::array::from_fn(|v| entry(s, r + u, c + v)))
                };
                let with_tip = |r: usize| -> Mat3 {
                    std::array::from_fn(|u| {
                        std::array::from_fn(|v| tip_columns[(6 * s + r + u, v)])
                    })
                };
                let (turn_turn, turn_shift, shift_shift) = (block(0, 0), block(0, 3), block(3, 3));
                let (turn_tip, shift_tip) = (with_tip(0), with_tip(3));
                let swing_tip = mul(&lever, &turn_tip);
                let swing_shift = mul(&lever, &turn_shift);
                let swing = mul(&mul(&lever, &turn_turn), &t(&lever));
                std::array::from_fn(|u| {
                    std::array::from_fn(|v| {
                        tip_block[u][v] + shift_shift[u][v] - shift_tip[u][v] - shift_tip[v][u]
                            + swing[u][v]
                            + swing_tip[u][v]
                            + swing_tip[v][u]
                            - swing_shift[u][v]
                            - swing_shift[v][u]
                    })
                })
            })
            .collect(),
    )
}

#[derive(Clone)]
pub(crate) struct State {
    pub(crate) rotation: Vec<Mat3>,
    pub(crate) position: Vec<Vec3>,
    pub(crate) landmark: Vec<Vec3>,
    pub(crate) landmark_rotation: Vec<Mat3>,
}

impl State {
    /// Keyframe `k` moved by `delta`: rotation about its own axes by delta[0..3], position by delta[3..6].
    fn retract(&self, k: usize, delta: &[f64]) -> (Mat3, Vec3) {
        let rotation = mat3::mat_mul(&self.rotation[k], &exp([delta[0], delta[1], delta[2]]));
        (
            rotation,
            mat3::add(&self.position[k], &[delta[3], delta[4], delta[5]]),
        )
    }
}

/// [rotation error (axis-angle), translation error] of an edge between two poses.
pub(crate) fn edge_residual(e: &Edge, from: (&Mat3, &Vec3), to: (&Mat3, &Vec3)) -> [f64; 6] {
    let predicted = mat3::mat_mul(from.0, &e.rotation);
    let rotation = log(&mat3::mat_mul(&mat3::transpose(&predicted), to.0));
    let local = mat3::mat_vec(&mat3::transpose(from.0), &mat3::sub(to.1, from.1));
    let translation = mat3::sub(&local, &e.translation);
    [
        rotation[0],
        rotation[1],
        rotation[2],
        translation[0],
        translation[1],
        translation[2],
    ]
}

fn whitened_squared(e: &Edge, state: &State) -> f64 {
    let r = edge_residual(
        e,
        (&state.rotation[e.from], &state.position[e.from]),
        (&state.rotation[e.to], &state.position[e.to]),
    );
    e.whitened_square(&r)
}

/// An edge's residual and Jacobians at its two ends (rotation about each keyframe's own axes, then world position).
type Linearized = ([f64; 6], [[f64; 6]; 6], [[f64; 6]; 6]);
/// A kept closure's index with its residual and Jacobians (whitened when correlated) and their divisors (`Edge::whitened`).
type ClosureLinearized = (usize, [f64; 6], [[f64; 6]; 6], [[f64; 6]; 6], [f64; 6]);

fn linearize(e: &Edge, state: &State) -> Linearized {
    linearize_between(
        e,
        (&state.rotation[e.from], &state.position[e.from]),
        (&state.rotation[e.to], &state.position[e.to]),
    )
}

/// `linearize` between two given poses.
pub(crate) fn linearize_between(
    e: &Edge,
    (ri, pi): (&Mat3, &Vec3),
    (rj, pj): (&Mat3, &Vec3),
) -> ([f64; 6], [[f64; 6]; 6], [[f64; 6]; 6]) {
    let residual = edge_residual(e, (ri, pi), (rj, pj));
    let ri_t = mat3::transpose(ri);
    let local = mat3::mat_vec(&ri_t, &mat3::sub(pj, pi));
    // phi = Log(E), E = (Ri Rm)^T Rj; d phi ≈ (I + [phi]x / 2)(d theta_j - E^T Rm^T d theta_i)
    let phi = [residual[0], residual[1], residual[2]];
    let mut jr_inv = mat3::skew(&phi);
    for row in jr_inv.iter_mut() {
        for v in row.iter_mut() {
            *v *= 0.5;
        }
    }
    for (d, row) in jr_inv.iter_mut().enumerate() {
        row[d] += 1.0;
    }
    let error = mat3::mat_mul(&mat3::transpose(&mat3::mat_mul(ri, &e.rotation)), rj);
    let back = mat3::mat_mul(
        &jr_inv,
        &mat3::mat_mul(&mat3::transpose(&error), &mat3::transpose(&e.rotation)),
    );
    let skew_local = mat3::skew(&local);
    let (mut jf, mut jt) = ([[0.0; 6]; 6], [[0.0; 6]; 6]);
    for r in 0..3 {
        for c in 0..3 {
            jf[r][c] = -back[r][c];
            jt[r][c] = jr_inv[r][c];
            // translation error Ri^T (pj - pi) - t: d/d theta_i = [Ri^T (pj - pi)]x, d/d pi = -Ri^T, d/d pj = Ri^T
            jf[3 + r][c] = skew_local[r][c];
            jf[3 + r][3 + c] = -ri_t[r][c];
            jt[3 + r][3 + c] = ri_t[r][c];
        }
    }
    (residual, jf, jt)
}

/// `cost`, split as [odometry, closures, priors and sightings].
#[allow(clippy::too_many_arguments)]
fn cost_parts(
    state: &State,
    odometry: &[Edge],
    closures: &[Edge],
    closure_weights: &[f64],
    unary: &[Unary],
    unary_weights: &[f64],
    sightings: &[Sighting],
    sighting_weights: &[f64],
) -> [f64; 3] {
    [
        cost(state, odometry, &[], &[], &[], &[], &[], &[]),
        cost(state, &[], closures, closure_weights, &[], &[], &[], &[]),
        cost(
            state,
            &[],
            &[],
            &[],
            unary,
            unary_weights,
            sightings,
            sighting_weights,
        ),
    ]
}

#[allow(clippy::too_many_arguments)]
fn cost(
    state: &State,
    odometry: &[Edge],
    closures: &[Edge],
    closure_weights: &[f64],
    unary: &[Unary],
    unary_weights: &[f64],
    sightings: &[Sighting],
    sighting_weights: &[f64],
) -> f64 {
    sightings
        .iter()
        .zip(sighting_weights)
        .map(|(s, w)| w * s.whitened(state))
        .sum::<f64>()
        + unary
            .iter()
            .zip(unary_weights)
            .map(|(u, w)| w * unary_whitened(u, state))
            .sum::<f64>()
        + odometry
            .iter()
            .map(|e| whitened_squared(e, state))
            .sum::<f64>()
        + closures
            .iter()
            .zip(closure_weights)
            .map(|(e, w)| w * whitened_squared(e, state))
            .sum::<f64>()
}

/// Normal-equation sparsity: a 6x6 block per free keyframe (`slot`), entry places fixed once so iterations only fill values.
struct Pattern {
    slot: Vec<Option<usize>>,
    /// Per landmark, where its block starts (after every keyframe's) and its size: 6 for a pose, 3 for a point.
    landmark_at: Vec<usize>,
    landmark_dims: Vec<usize>,
    size: usize,
    /// Planar: per matrix index, whether it is a keyframe's held roll, pitch or z; per fill entry, whether it touches one.
    held: Vec<bool>,
    held_entries: Vec<bool>,
    symbolic: SymbolicSparseColMat<usize>,
    order: Argsort<usize>,
    cholesky: SymbolicCholesky<usize>,
    /// The parallelism every factorization and solve of this pattern runs with (`SolveConfig::factorization_threads`).
    par: Par,
}

/// A numeric LL^T factorization of a pattern's matrix, solved with the pattern's parallelism.
struct Factor<'a> {
    pattern: &'a Pattern,
    values: Vec<f64>,
}

impl Factor<'_> {
    /// Factor `hessian` (the pattern's sparsity), or None when it is not positive definite.
    fn new<'a>(pattern: &'a Pattern, hessian: &SparseColMat<usize, f64>) -> Option<Factor<'a>> {
        let symbolic = &pattern.cholesky;
        let mut values = vec![0.0; symbolic.len_val()];
        symbolic
            .factorize_numeric_llt(
                &mut values,
                hessian.as_ref(),
                Side::Lower,
                Default::default(),
                pattern.par,
                MemStack::new(&mut MemBuffer::new(
                    symbolic.factorize_numeric_llt_scratch::<f64>(pattern.par, Default::default()),
                )),
                Default::default(),
            )
            .ok()?;
        Some(Factor { pattern, values })
    }
    fn solve_in_place(&self, rhs: faer::MatMut<'_, f64>) {
        let symbolic = &self.pattern.cholesky;
        let columns = rhs.ncols();
        LltRef::<'_, usize, f64>::new(symbolic, &self.values).solve_in_place_with_conj(
            Conj::No,
            rhs,
            self.pattern.par,
            MemStack::new(&mut MemBuffer::new(symbolic.solve_in_place_scratch::<f64>(columns, self.pattern.par))),
        );
    }
}

impl Pattern {
    fn new<'a>(
        free: &[bool],
        edges: impl Iterator<Item = &'a Edge>,
        unary: &[Unary],
        sightings: &[Sighting],
        landmark_dims: &[usize],
        planar: bool,
        factorization_threads: usize,
    ) -> Pattern {
        let mut count = 0;
        let slot: Vec<Option<usize>> = free
            .iter()
            .map(|&f| f.then(|| (count, count += 1).0))
            .collect();
        let mut size = 6 * count.max(1);
        let landmark_at: Vec<usize> = landmark_dims.iter().map(|&d| (size, size += d).0).collect();
        let mut indices: Vec<Pair<usize, usize>> = Vec::new();
        for e in edges {
            for (_, _, a, b) in blocks(&slot, e) {
                indices.extend(block_entries(a, b).map(|(_, _, r, c)| Pair::new(r, c)));
            }
        }
        // position priors after the edges (their keyframe's own block), in `normal_equations` fill order
        for u in unary {
            if let Some(a) = slot[u.keyframe] {
                indices.extend(block_entries(a, a).map(|(_, _, r, c)| Pair::new(r, c)));
            }
        }
        // landmark sightings after those, in `normal_equations` fill order
        for s in sightings {
            indices.extend(
                s.entries(&slot, landmark_at[s.landmark], landmark_dims[s.landmark])
                    .map(|(_, _, r, c)| Pair::new(r, c)),
            );
        }
        let held: Vec<bool> = if planar {
            (0..size)
                .map(|i| i < 6 * count && OUT_OF_PLANE.contains(&(i % 6)))
                .collect()
        } else {
            Vec::new()
        };
        let held_entries = if planar {
            indices.iter().map(|p| held[p.row] || held[p.col]).collect()
        } else {
            Vec::new()
        };
        // the damping diagonal last, so the matrix is never structurally singular
        indices.extend((0..size).map(|i| Pair::new(i, i)));
        let (symbolic, order) = SymbolicSparseColMat::try_new_from_indices(size, size, &indices)
            .expect("pose graph pattern");
        // faer's default symbolic LL^T (what `SymbolicLlt::try_new` builds), kept so each factorization picks its parallelism
        let cholesky = factorize_symbolic_cholesky(symbolic.as_ref(), Side::Lower, Default::default(), Default::default())
            .expect("pose graph ordering");
        let par = match std::num::NonZeroUsize::new(factorization_threads) {
            Some(threads) if threads.get() > 1 => Par::Rayon(threads),
            _ => Par::Seq,
        };
        Pattern {
            slot,
            landmark_at,
            landmark_dims: landmark_dims.to_vec(),
            size,
            held,
            held_entries,
            symbolic,
            order,
            cholesky,
            par,
        }
    }
}

/// The blocks an edge adds to, in fill order: keyframes (a, b) and their slots, slot a >= slot b.
fn blocks<'a>(
    slot: &'a [Option<usize>],
    e: &Edge,
) -> impl Iterator<Item = (usize, usize, usize, usize)> + 'a {
    let (low, high) = if slot[e.from] <= slot[e.to] {
        (e.from, e.to)
    } else {
        (e.to, e.from)
    };
    [(e.from, e.from), (e.to, e.to), (high, low)]
        .into_iter()
        .filter_map(move |(a, b)| Some((a, b, slot[a]?, slot[b]?)))
}

/// Lower-triangle (row, col) indices of the 6x6 block at slots (a, b).
fn block_entries(a: usize, b: usize) -> impl Iterator<Item = (usize, usize, usize, usize)> {
    (0..6)
        .flat_map(move |i| (0..6).map(move |j| (i, j, 6 * a + i, 6 * b + j)))
        .filter(|&(_, _, r, c)| r >= c)
}

/// The least Levenberg-Marquardt damping with any effect: λ·D under ε·D vanishes beside H's diagonal in f64.
const LEAST_DAMPING: f64 = f64::EPSILON;

/// A cost change no larger than this is not resolved: the round-off bound of summing `terms` non-negative terms
/// (n·ε·cost), or n·ε of one whitened unit (one residual at 1 sd) for a cost under it (Gill, Murray & Wright's
/// (1 + |F|) form of the cost test, at the accuracy the cost is computed to).
fn cost_resolution(cost: f64, terms: usize) -> f64 {
    terms as f64 * f64::EPSILON * (1.0 + cost)
}

/// The damping diagonal of `diagonal` (JᵀWJ's): itself, a direction with no curvature at f64's resolution beside the
/// stiffest (ε·max), so H + λD stays positive definite.
fn damping_diagonal(diagonal: &[f64]) -> impl Iterator<Item = f64> + '_ {
    let floor = f64::EPSILON * diagonal.iter().copied().fold(0.0, f64::max);
    diagonal.iter().map(move |d| d.max(floor))
}

/// Levenberg-Marquardt (Madsen, Nielsen & Tingleff 2004, Alg. 3.16, damping D = diag(JᵀWJ)) from `state`, until the
/// undamped model sees no decrease the cost resolves (`cost_resolution`): true. False if it stalled: no damping found a
/// step that lowers the cost while the undamped model still predicts one.
#[allow(clippy::too_many_arguments)]
fn levenberg_marquardt(
    state: &mut State,
    pattern: &Pattern,
    odometry: &[Edge],
    closures: &[Edge],
    closure_weights: &[f64],
    unary: &[Unary],
    unary_weights: &[f64],
    sightings: &[Sighting],
    sighting_weights: &[f64],
) -> bool {
    let size = pattern.size;
    let terms = 6 * (odometry.len() + closures.len() + sightings.len()) + 3 * unary.len();
    // start undamped (Gauss-Newton); Nielsen's growth on a refused step
    let (mut damping, mut growth) = (LEAST_DAMPING, 2.0);
    let mut current = cost(
        state,
        odometry,
        closures,
        closure_weights,
        unary,
        unary_weights,
        sightings,
        sighting_weights,
    );
    loop {
        let (mut values, gradient, diagonal) = normal_equations(
            state,
            pattern,
            odometry,
            closures,
            closure_weights,
            unary,
            unary_weights,
            sightings,
            sighting_weights,
        );
        let filled = values.len();
        values.resize(filled + size, 0.0);
        let damped: Vec<f64> = damping_diagonal(&diagonal).collect();
        // the step at `damping` and the decrease the model predicts for it, gᵀh + λ hᵀDh (cost Σr², (H + λD) h = g)
        let mut step_at = |damping: f64| -> Option<(Mat<f64>, f64)> {
            for (i, d) in damped.iter().enumerate() {
                values[filled + i] = damping * d;
            }
            let hessian =
                SparseColMat::new_from_argsort(pattern.symbolic.clone(), &pattern.order, &values)
                    .expect("pose graph hessian");
            let llt = Factor::new(pattern, &hessian)?;
            let mut step = Mat::<f64>::from_fn(size, 1, |i, _| gradient[i]);
            llt.solve_in_place(step.as_mut());
            let predicted = (0..size)
                .map(|i| step[(i, 0)] * (gradient[i] + damping * damped[i] * step[(i, 0)]))
                .sum::<f64>();
            Some((step, predicted))
        };
        loop {
            if !damping.is_finite() {
                return false;
            }
            let tolerance = cost_resolution(current, terms);
            let Some((step, predicted)) = step_at(damping) else {
                damping *= growth;
                growth *= 2.0;
                continue;
            };
            if predicted <= tolerance {
                // nothing left this damping sees: a minimum if the undamped model agrees, else a stall
                return damping == LEAST_DAMPING
                    || step_at(LEAST_DAMPING).is_some_and(|(_, undamped)| undamped <= tolerance);
            }
            let mut trial = state.clone();
            for j in 0..trial.landmark.len() {
                let (at, dims) = (pattern.landmark_at[j], pattern.landmark_dims[j]);
                let entry = |i: usize| step[(at + i, 0)];
                if dims == 6 {
                    trial.landmark_rotation[j] = mat3::mat_mul(
                        &trial.landmark_rotation[j],
                        &exp([entry(0), entry(1), entry(2)]),
                    );
                }
                let p = dims - 3;
                trial.landmark[j] =
                    mat3::add(&trial.landmark[j], &[entry(p), entry(p + 1), entry(p + 2)]);
            }
            for (k, slot) in pattern.slot.iter().enumerate() {
                if let Some(slot) = slot {
                    let delta: Vec<f64> = (0..6).map(|i| step[(6 * slot + i, 0)]).collect();
                    (trial.rotation[k], trial.position[k]) = state.retract(k, &delta);
                }
            }
            let trial_cost = cost(
                &trial,
                odometry,
                closures,
                closure_weights,
                unary,
                unary_weights,
                sightings,
                sighting_weights,
            );
            let decrease = current - trial_cost;
            // a step is taken only if it lowers the cost (gain ratio ρ > 0)
            if trial_cost.is_finite() && decrease > 0.0 {
                // Nielsen's update (MNT 2004 eq. 3.16): the damping follows the gain ratio ρ = actual / predicted
                // decrease smoothly, held at ρ = ½, cut at most to a third as the model gets exact
                let rho = decrease / predicted;
                damping = (damping * (1.0f64 / 3.0).max(1.0 - (2.0 * rho - 1.0).powi(3))).max(LEAST_DAMPING);
                growth = 2.0;
                *state = trial;
                current = trial_cost;
                break;
            }
            damping *= growth;
            growth *= 2.0;
        }
    }
}

/// Gauss-Newton normal equations at `state`: J^T W J in `Pattern` fill order (no damping), -J^T W r, and its diagonal.
#[allow(clippy::too_many_arguments)]
fn normal_equations(
    state: &State,
    pattern: &Pattern,
    odometry: &[Edge],
    closures: &[Edge],
    closure_weights: &[f64],
    unary: &[Unary],
    unary_weights: &[f64],
    sightings: &[Sighting],
    sighting_weights: &[f64],
) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let mut values: Vec<f64> = Vec::new();
    let mut gradient = vec![0.0; pattern.size];
    let mut diagonal = vec![0.0; pattern.size];
    let weighted = odometry
        .iter()
        .map(|e| (e, 1.0))
        .chain(closures.iter().zip(closure_weights.iter().copied()));
    for (e, w) in weighted {
        let ((r, jf, jt), divisor) = e.whitened(linearize(e, state));
        let jacobian = |k: usize| if k == e.from { &jf } else { &jt };
        for (a, b, slot_a, slot_b) in blocks(&pattern.slot, e) {
            // the (a, b) block of J^T W J is ja^T W jb
            let (ja, jb) = (jacobian(a), jacobian(b));
            for (i, j, row, col) in block_entries(slot_a, slot_b) {
                let v: f64 = (0..6)
                    .map(|k| ja[k][i] * w / divisor[k] * jb[k][j])
                    .sum();
                if row == col {
                    diagonal[row] += v;
                }
                values.push(v);
            }
        }
        for (k, jk) in [(e.from, &jf), (e.to, &jt)] {
            if let Some(slot) = pattern.slot[k] {
                for i in 0..6 {
                    gradient[6 * slot + i] -= (0..6)
                        .map(|m| jk[m][i] * w / divisor[m] * r[m])
                        .sum::<f64>();
                }
            }
        }
    }
    // position priors: residual p_k + R_k lever - z; Jacobian -R_k [lever]x on rotation, identity on position
    for (u, w) in unary.iter().zip(unary_weights) {
        let Some(slot) = pattern.slot[u.keyframe] else {
            continue;
        };
        let r = unary_residual(u, state);
        let lever_skew = mat3::mat_mul(&state.rotation[u.keyframe], &mat3::skew(&u.lever));
        // jacobian[row][col], 3 x 6
        let mut jacobian = [[0.0; 6]; 3];
        for row in 0..3 {
            for col in 0..3 {
                jacobian[row][col] = -lever_skew[row][col];
            }
            jacobian[row][3 + row] = 1.0;
        }
        let info_j: Vec<[f64; 6]> = (0..3)
            .map(|row| {
                let mut out = [0.0; 6];
                for (col, o) in out.iter_mut().enumerate() {
                    *o = (0..3)
                        .map(|m| u.information[row][m] * jacobian[m][col])
                        .sum();
                }
                out
            })
            .collect();
        for (i, j, row, col) in block_entries(slot, slot) {
            let v = w * (0..3).map(|m| jacobian[m][i] * info_j[m][j]).sum::<f64>();
            if row == col {
                diagonal[row] += v;
            }
            values.push(v);
        }
        let ir = mat3::mat_vec(&u.information, &r);
        for i in 0..6 {
            gradient[6 * slot + i] -= w * (0..3).map(|m| jacobian[m][i] * ir[m]).sum::<f64>();
        }
    }
    // landmark sightings: J^T I J over the keyframe's pose and the landmark (`Sighting::entries`)
    for (s, w) in sightings.iter().zip(sighting_weights) {
        let (at, dims) = (
            pattern.landmark_at[s.landmark],
            pattern.landmark_dims[s.landmark],
        );
        let (r, jacobian) = s.linearize(state, dims);
        let info_j: Vec<[f64; 12]> = (0..6)
            .map(|row| {
                std::array::from_fn(|col| {
                    (0..6)
                        .map(|m| s.information[row][m] * jacobian[m][col])
                        .sum()
                })
            })
            .collect();
        for (i, j, row, col) in s.entries(&pattern.slot, at, dims) {
            let v = w * (0..6).map(|m| jacobian[m][i] * info_j[m][j]).sum::<f64>();
            if row == col {
                diagonal[row] += v;
            }
            values.push(v);
        }
        let ir = landmarks::mat_vec6(&s.information, &r);
        let pull = |i: usize| w * (0..6).map(|m| jacobian[m][i] * ir[m]).sum::<f64>();
        if let Some(slot) = pattern.slot[s.keyframe] {
            for i in 0..6 {
                gradient[6 * slot + i] -= pull(i);
            }
        }
        for i in 0..dims {
            gradient[at + i] -= pull(6 + i);
        }
    }
    // planar: a held dof's rows and columns are cleared, so the step leaves it where it is
    if !pattern.held.is_empty() {
        for (v, _) in values.iter_mut().zip(&pattern.held_entries).filter(|(_, &h)| h) {
            *v = 0.0;
        }
        for (i, _) in pattern.held.iter().enumerate().filter(|(_, &h)| h) {
            gradient[i] = 0.0;
            diagonal[i] = 0.0;
        }
    }
    (values, gradient, diagonal)
}

/// Rotation by axis-angle `w` (Rodrigues).
pub(crate) fn exp(w: Vec3) -> Mat3 {
    let angle = mat3::norm(&w);
    let k = mat3::skew(&w);
    // the series (1, ½) once their next terms (angle²/6, angle²/24) are under f64's resolution
    let (a, b) = if angle * angle < f64::EPSILON {
        (1.0, 0.5)
    } else {
        (angle.sin() / angle, (1.0 - angle.cos()) / (angle * angle))
    };
    let k2 = mat3::mat_mul(&k, &k);
    let mut r = mat3::identity();
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] += a * k[i][j] + b * k2[i][j];
        }
    }
    r
}

/// Axis-angle of rotation `r`.
pub(crate) fn log(r: &Mat3) -> Vec3 {
    let angle = mat3::rotation_angle(r);
    let v = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
    // the series ½ once its next term (angle²/12) is under f64's resolution
    let scale = if angle * angle < f64::EPSILON {
        0.5
    } else {
        angle / (2.0 * angle.sin())
    };
    v.map(|x| x * scale)
}

/// The reported odometry variance of one keyframe step (xy, z, yaw, roll/pitch) from the keyframes' fixed data.
pub(crate) fn step_variances(
    config: &Config,
    from: &crate::store::KeyFixed,
    to: &crate::store::KeyFixed,
) -> [f64; 4] {
    let distance = mat3::norm(&mat3::sub(&to.translation_local, &from.translation_local));
    let turn = mat3::angular_distance(&from.rotation_local, &to.rotation_local);
    motion_variances(config, distance, turn)
}

/// The reported odometry variance (xy, z, yaw, roll/pitch) of `distance` m travelled while turning `turn` rad.
pub fn motion_variances(config: &Config, distance: f64, turn: f64) -> [f64; 4] {
    let c = config;
    let variances = [
        (
            c.odometry_error_estimate_xy_per_sqrt_m,
            c.odometry_error_estimate_xy_per_sqrt_rad,
        ),
        (
            c.odometry_error_estimate_z_per_sqrt_m,
            c.odometry_error_estimate_z_per_sqrt_rad,
        ),
        (
            c.odometry_error_estimate_yaw_per_sqrt_m,
            c.odometry_error_estimate_yaw_per_sqrt_rad,
        ),
        (
            c.odometry_error_estimate_tilt_per_sqrt_m,
            c.odometry_error_estimate_tilt_per_sqrt_rad,
        ),
    ]
    .map(|(per_m, per_rad)| per_m * per_m * distance + per_rad * per_rad * turn);
    // planar_pose_graph: the odometry has no z or tilt to drift
    if c.planar_pose_graph {
        [variances[0], 0.0, variances[2], 0.0]
    } else {
        variances
    }
}

/// The mean of `step_variances` over the odometry so far (before two keyframes, a step of the keyframe thresholds).
pub(crate) fn mean_step_variances(key_poses: &KeyFrames, config: &Config) -> [f64; 4] {
    if key_poses.len() < 2 {
        return motion_variances(
            config,
            config.keyframe_min_distance_meters,
            config.keyframe_min_rotation_degrees.to_radians(),
        );
    }
    let mut sum = [0.0; 4];
    for k in 1..key_poses.len() {
        let step = step_variances(config, key_poses.fixed(k - 1), key_poses.fixed(k));
        for c in 0..4 {
            sum[c] += step[c];
        }
    }
    sum.map(|s| s / (key_poses.len() - 1) as f64)
}

/// The odometry as pose-graph edges: each step's `step_variances` times `noise` (xy, z, yaw, roll/pitch ratios).
pub(crate) fn odometry_edges(
    key_poses: &KeyFrames,
    config: &Config,
    noise: [f64; 4],
) -> Vec<Edge> {
    (1..key_poses.len())
        .map(|k| (k - 1, [key_poses.fixed(k - 1), key_poses.fixed(k)]))
        .map(|(i, pair)| {
            let back = mat3::transpose(&pair[0].rotation_local);
            let step = step_variances(config, pair[0], pair[1]);
            let [xy, z, yaw, tilt]: [f64; 4] = std::array::from_fn(|c| step[c] * noise[c]);
            Edge {
                from: i,
                to: i + 1,
                rotation: mat3::mat_mul(&back, &pair[1].rotation_local),
                translation: mat3::mat_vec(
                    &back,
                    &mat3::sub(&pair[1].translation_local, &pair[0].translation_local),
                ),
                variances: [tilt, tilt, yaw, xy, xy, z],
                noise: None,
            }
        })
        .collect()
}

/// Committed closures as pose-graph edges, each at its fit's covariance (`CommittedClosure::noise`).
pub(crate) fn closure_edges(closures: impl Iterator<Item = CommittedClosure>) -> Vec<Edge> {
    closures
        .map(|l| Edge::correlated(l.target_id, l.source_id, l.rotation_offset, l.translation_offset, l.noise))
        .collect()
}

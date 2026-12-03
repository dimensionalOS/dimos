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

//! Levenberg-Marquardt on a sparse Cholesky (faer): the normal equations' block pattern, its factor, and the damped steps.

use faer::dyn_stack::{MemBuffer, MemStack};
use faer::sparse::linalg::cholesky::{factorize_symbolic_cholesky, LltRef, SymbolicCholesky};
use faer::sparse::{Argsort, Pair, SparseColMat, SymbolicSparseColMat};
use faer::{Conj, Mat, Par, Side};

use crate::mat3;
use crate::solve::edges::{Edge, OUT_OF_PLANE};
use crate::solve::gnc::{unary_residual, Unary};
use crate::solve::landmarks::{self, Sighting};
use crate::solve::residuals::{cost, exp, linearize, State};

/// Normal-equation sparsity: a 6x6 block per free keyframe (`slot`), entry places fixed once so iterations only fill values.
pub(crate) struct Pattern {
    pub(crate) slot: Vec<Option<usize>>,
    /// Per landmark, where its block starts (after every keyframe's) and its size: 6 for a pose, 3 for a point.
    landmark_at: Vec<usize>,
    landmark_dims: Vec<usize>,
    pub(crate) size: usize,
    /// Planar: per matrix index, whether it is a keyframe's held roll, pitch or z; per fill entry, whether it touches one.
    pub(crate) held: Vec<bool>,
    held_entries: Vec<bool>,
    /// Per fill entry, whether it touches the first keyframe's pose (the gauge `covariance` holds).
    pub(crate) gauge_entries: Vec<bool>,
    pub(crate) symbolic: SymbolicSparseColMat<usize>,
    pub(crate) order: Argsort<usize>,
    cholesky: SymbolicCholesky<usize>,
    /// The parallelism every factorization and solve of this pattern runs with (`SolveConfig::factorization_threads`).
    par: Par,
}

/// A numeric LL^T factorization of a pattern's matrix, solved with the pattern's parallelism.
pub(crate) struct Factor<'a> {
    pattern: &'a Pattern,
    values: Vec<f64>,
}

impl Factor<'_> {
    /// Factor `hessian` (the pattern's sparsity), or None when it is not positive definite.
    pub(crate) fn new<'a>(
        pattern: &'a Pattern,
        hessian: &SparseColMat<usize, f64>,
    ) -> Option<Factor<'a>> {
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
    pub(crate) fn solve_in_place(&self, rhs: faer::MatMut<'_, f64>) {
        let symbolic = &self.pattern.cholesky;
        let columns = rhs.ncols();
        LltRef::<'_, usize, f64>::new(symbolic, &self.values).solve_in_place_with_conj(
            Conj::No,
            rhs,
            self.pattern.par,
            MemStack::new(&mut MemBuffer::new(
                symbolic.solve_in_place_scratch::<f64>(columns, self.pattern.par),
            )),
        );
    }
}

impl Pattern {
    pub(crate) fn new<'a>(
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
        let gauge_entries = indices.iter().map(|p| p.row < 6 || p.col < 6).collect();
        // the damping diagonal last, so the matrix is never structurally singular
        indices.extend((0..size).map(|i| Pair::new(i, i)));
        let (symbolic, order) = SymbolicSparseColMat::try_new_from_indices(size, size, &indices)
            .expect("pose graph pattern");
        // faer's default symbolic LL^T (what `SymbolicLlt::try_new` builds), kept so each factorization picks its parallelism
        let cholesky = factorize_symbolic_cholesky(
            symbolic.as_ref(),
            Side::Lower,
            Default::default(),
            Default::default(),
        )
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
            gauge_entries,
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
pub(crate) const LEAST_DAMPING: f64 = f64::EPSILON;

/// A cost change no larger than this is not resolved: the round-off bound of summing `terms` non-negative terms
/// (n·ε·cost), or n·ε of one whitened unit (one residual at 1 sd) for a cost under it (Gill, Murray & Wright's
/// (1 + |F|) form of the cost test, at the accuracy the cost is computed to).
pub(crate) fn cost_resolution(cost: f64, terms: usize) -> f64 {
    terms as f64 * f64::EPSILON * (1.0 + cost)
}

/// The damping diagonal of `diagonal` (JᵀWJ's): itself, a direction with no curvature at f64's resolution beside the
/// stiffest (ε·max), so H + λD stays positive definite.
pub(crate) fn damping_diagonal(diagonal: &[f64]) -> impl Iterator<Item = f64> + '_ {
    let floor = f64::EPSILON * diagonal.iter().copied().fold(0.0, f64::max);
    diagonal.iter().map(move |d| d.max(floor))
}

/// Levenberg-Marquardt (Madsen, Nielsen & Tingleff 2004, Alg. 3.16, damping D = diag(JᵀWJ)) from `state`, until a taken
/// step lowers the cost by no more than `tolerance` x (cost + 1) (`Config::solve_lm_relative_error_tolerance`), or the
/// undamped model sees no decrease the cost resolves (`cost_resolution`): true. False if it stalled (no damping found a
/// step that lowers the cost while the undamped model still predicts one) or ran `max_iterations` iterations
/// (`Config::solve_lm_max_iterations`).
#[allow(clippy::too_many_arguments)]
pub(crate) fn levenberg_marquardt(
    state: &mut State,
    pattern: &Pattern,
    odometry: &[Edge],
    closures: &[Edge],
    closure_weights: &[f64],
    unary: &[Unary],
    unary_weights: &[f64],
    sightings: &[Sighting],
    sighting_weights: &[f64],
    tolerance: f64,
    max_iterations: usize,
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
    for _ in 0..max_iterations {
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
            let resolution = cost_resolution(current, terms);
            let Some((step, predicted)) = step_at(damping) else {
                damping *= growth;
                growth *= 2.0;
                continue;
            };
            if predicted <= resolution {
                // nothing left this damping sees: a minimum if the undamped model agrees, else a stall
                return damping == LEAST_DAMPING
                    || step_at(LEAST_DAMPING).is_some_and(|(_, undamped)| undamped <= resolution);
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
                damping = (damping * (1.0f64 / 3.0).max(1.0 - (2.0 * rho - 1.0).powi(3)))
                    .max(LEAST_DAMPING);
                growth = 2.0;
                *state = trial;
                // the stop: this step's drop is under `tolerance` x (cost + 1) of the cost it started from
                let small = decrease <= tolerance * (current + 1.0);
                current = trial_cost;
                if small {
                    return true;
                }
                break;
            }
            damping *= growth;
            growth *= 2.0;
        }
    }
    // the iteration limit: not converged
    false
}

/// Gauss-Newton normal equations at `state`: J^T W J in `Pattern` fill order (no damping), -J^T W r, and its diagonal.
#[allow(clippy::too_many_arguments)]
pub(crate) fn normal_equations(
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
                let v: f64 = (0..6).map(|k| ja[k][i] * w / divisor[k] * jb[k][j]).sum();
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
        for (v, _) in values
            .iter_mut()
            .zip(&pattern.held_entries)
            .filter(|(_, &h)| h)
        {
            *v = 0.0;
        }
        for (i, _) in pattern.held.iter().enumerate().filter(|(_, &h)| h) {
            gradient[i] = 0.0;
            diagonal[i] = 0.0;
        }
    }
    (values, gradient, diagonal)
}

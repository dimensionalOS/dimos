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
            .map(|&is_free| is_free.then(|| (count, count += 1).0))
            .collect();
        let mut size = 6 * count.max(1);
        let landmark_at: Vec<usize> = landmark_dims
            .iter()
            .map(|&landmark_dim| (size, size += landmark_dim).0)
            .collect();
        let mut indices: Vec<Pair<usize, usize>> = Vec::new();
        for edge in edges {
            for (_, _, slot_a, slot_b) in blocks(&slot, edge) {
                indices.extend(
                    block_entries(slot_a, slot_b).map(|(_, _, row, col)| Pair::new(row, col)),
                );
            }
        }
        // position priors after the edges (their keyframe's own block), in `normal_equations` fill order
        for prior in unary {
            if let Some(slot) = slot[prior.keyframe] {
                indices
                    .extend(block_entries(slot, slot).map(|(_, _, row, col)| Pair::new(row, col)));
            }
        }
        // landmark sightings after those, in `normal_equations` fill order
        for sighting in sightings {
            indices.extend(
                sighting
                    .entries(
                        &slot,
                        landmark_at[sighting.landmark],
                        landmark_dims[sighting.landmark],
                    )
                    .map(|(_, _, row, col)| Pair::new(row, col)),
            );
        }
        let held: Vec<bool> = if planar {
            (0..size)
                .map(|index| index < 6 * count && OUT_OF_PLANE.contains(&(index % 6)))
                .collect()
        } else {
            Vec::new()
        };
        let held_entries = if planar {
            indices
                .iter()
                .map(|entry| held[entry.row] || held[entry.col])
                .collect()
        } else {
            Vec::new()
        };
        let gauge_entries = indices
            .iter()
            .map(|entry| entry.row < 6 || entry.col < 6)
            .collect();
        // the damping diagonal last, so the matrix is never structurally singular
        indices.extend((0..size).map(|index| Pair::new(index, index)));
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
    edge: &Edge,
) -> impl Iterator<Item = (usize, usize, usize, usize)> + 'a {
    let (low, high) = if slot[edge.from] <= slot[edge.to] {
        (edge.from, edge.to)
    } else {
        (edge.to, edge.from)
    };
    [(edge.from, edge.from), (edge.to, edge.to), (high, low)]
        .into_iter()
        .filter_map(move |(keyframe_a, keyframe_b)| {
            Some((keyframe_a, keyframe_b, slot[keyframe_a]?, slot[keyframe_b]?))
        })
}

/// Lower-triangle (row, col) indices of the 6x6 block at slots (a, b).
fn block_entries(
    slot_a: usize,
    slot_b: usize,
) -> impl Iterator<Item = (usize, usize, usize, usize)> {
    (0..6)
        .flat_map(move |block_row| {
            (0..6).map(move |block_col| {
                (
                    block_row,
                    block_col,
                    6 * slot_a + block_row,
                    6 * slot_b + block_col,
                )
            })
        })
        .filter(|&(_, _, matrix_row, matrix_col)| matrix_row >= matrix_col)
}

/// The least Levenberg-Marquardt damping with any effect: λ·D under ε·D vanishes beside H's diagonal in f64.
pub(crate) const LEAST_DAMPING: f64 = f64::EPSILON;
/// Nielsen's published damping update (MNT 2004 eq. 3.16): the most a step cuts the damping, and its regrowth factor.
const NIELSEN_LEAST_CUT: f64 = 1.0 / 3.0;
const NIELSEN_GROWTH: f64 = 2.0;

/// The smallest resolvable cost change: round-off of summing `terms` terms, n·ε·(cost or 1) (Gill, Murray & Wright).
pub(crate) fn cost_resolution(cost: f64, terms: usize) -> f64 {
    terms as f64 * f64::EPSILON * (1.0 + cost)
}

/// The damping diagonal: JᵀWJ's diagonal floored at ε·max so H + λD stays positive definite.
pub(crate) fn damping_diagonal(diagonal: &[f64]) -> impl Iterator<Item = f64> + '_ {
    let floor = f64::EPSILON * diagonal.iter().copied().fold(0.0, f64::max);
    diagonal.iter().map(move |value| value.max(floor))
}

/// Levenberg-Marquardt (Madsen, Nielsen & Tingleff 2004, Alg. 3.16); true on convergence, false if stalled or out of iterations.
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
    let (mut damping, mut growth) = (LEAST_DAMPING, NIELSEN_GROWTH);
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
            for (index, value) in damped.iter().enumerate() {
                values[filled + index] = damping * value;
            }
            let hessian =
                SparseColMat::new_from_argsort(pattern.symbolic.clone(), &pattern.order, &values)
                    .expect("pose graph hessian");
            let llt = Factor::new(pattern, &hessian)?;
            let mut step = Mat::<f64>::from_fn(size, 1, |row, _| gradient[row]);
            llt.solve_in_place(step.as_mut());
            let predicted = (0..size)
                .map(|index| {
                    step[(index, 0)]
                        * (gradient[index] + damping * damped[index] * step[(index, 0)])
                })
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
                growth *= NIELSEN_GROWTH;
                continue;
            };
            if predicted <= resolution {
                // nothing left this damping sees: a minimum if the undamped model agrees, else a stall
                return damping == LEAST_DAMPING
                    || step_at(LEAST_DAMPING).is_some_and(|(_, undamped)| undamped <= resolution);
            }
            let mut trial = state.clone();
            for landmark in 0..trial.landmark.len() {
                let (at, dims) = (
                    pattern.landmark_at[landmark],
                    pattern.landmark_dims[landmark],
                );
                let entry = |offset: usize| step[(at + offset, 0)];
                if dims == 6 {
                    trial.landmark_rotation[landmark] = mat3::mat_mul(
                        &trial.landmark_rotation[landmark],
                        &exp([entry(0), entry(1), entry(2)]),
                    );
                }
                let position_offset = dims - 3;
                trial.landmark[landmark] = mat3::add(
                    &trial.landmark[landmark],
                    &[
                        entry(position_offset),
                        entry(position_offset + 1),
                        entry(position_offset + 2),
                    ],
                );
            }
            for (keyframe, slot) in pattern.slot.iter().enumerate() {
                if let Some(slot) = slot {
                    let delta: Vec<f64> = (0..6).map(|index| step[(6 * slot + index, 0)]).collect();
                    (trial.rotation[keyframe], trial.position[keyframe]) =
                        state.retract(keyframe, &delta);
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
                // Nielsen's damping update (MNT 2004 eq. 3.16) from the gain ratio ρ
                let rho = decrease / predicted;
                damping = (damping * NIELSEN_LEAST_CUT.max(1.0 - (2.0 * rho - 1.0).powi(3)))
                    .max(LEAST_DAMPING);
                growth = NIELSEN_GROWTH;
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
            growth *= NIELSEN_GROWTH;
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
        .map(|edge| (edge, 1.0))
        .chain(closures.iter().zip(closure_weights.iter().copied()));
    for (edge, weight) in weighted {
        let ((residual, jf, jt), divisor) = edge.whitened(linearize(edge, state));
        let jacobian = |keyframe: usize| if keyframe == edge.from { &jf } else { &jt };
        for (keyframe_a, keyframe_b, slot_a, slot_b) in blocks(&pattern.slot, edge) {
            // the (keyframe_a, keyframe_b) block of J^T W J is ja^T W jb
            let (ja, jb) = (jacobian(keyframe_a), jacobian(keyframe_b));
            for (block_row, block_col, row, col) in block_entries(slot_a, slot_b) {
                let block_value: f64 = (0..6)
                    .map(|residual_dim| {
                        ja[residual_dim][block_row] * weight / divisor[residual_dim]
                            * jb[residual_dim][block_col]
                    })
                    .sum();
                if row == col {
                    diagonal[row] += block_value;
                }
                values.push(block_value);
            }
        }
        for (keyframe, jk) in [(edge.from, &jf), (edge.to, &jt)] {
            if let Some(slot) = pattern.slot[keyframe] {
                for dof in 0..6 {
                    gradient[6 * slot + dof] -= (0..6)
                        .map(|residual_dim| {
                            jk[residual_dim][dof] * weight / divisor[residual_dim]
                                * residual[residual_dim]
                        })
                        .sum::<f64>();
                }
            }
        }
    }
    // position priors: residual p_k + R_k lever - z; Jacobian -R_k [lever]x on rotation, identity on position
    for (prior, weight) in unary.iter().zip(unary_weights) {
        let Some(slot) = pattern.slot[prior.keyframe] else {
            continue;
        };
        let position_residual = unary_residual(prior, state);
        let lever_skew = mat3::mat_mul(&state.rotation[prior.keyframe], &mat3::skew(&prior.lever));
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
                for (col, value) in out.iter_mut().enumerate() {
                    *value = (0..3)
                        .map(|residual_dim| {
                            prior.information[row][residual_dim] * jacobian[residual_dim][col]
                        })
                        .sum();
                }
                out
            })
            .collect();
        for (block_row, block_col, row, col) in block_entries(slot, slot) {
            let block_value = weight
                * (0..3)
                    .map(|residual_dim| {
                        jacobian[residual_dim][block_row] * info_j[residual_dim][block_col]
                    })
                    .sum::<f64>();
            if row == col {
                diagonal[row] += block_value;
            }
            values.push(block_value);
        }
        let weighted_residual = mat3::mat_vec(&prior.information, &position_residual);
        for dof in 0..6 {
            gradient[6 * slot + dof] -= weight
                * (0..3)
                    .map(|residual_dim| {
                        jacobian[residual_dim][dof] * weighted_residual[residual_dim]
                    })
                    .sum::<f64>();
        }
    }
    // landmark sightings: J^T I J over the keyframe's pose and the landmark (`Sighting::entries`)
    for (sighting, weight) in sightings.iter().zip(sighting_weights) {
        let (at, dims) = (
            pattern.landmark_at[sighting.landmark],
            pattern.landmark_dims[sighting.landmark],
        );
        let (residual, jacobian) = sighting.linearize(state, dims);
        let info_j: Vec<[f64; 12]> = (0..6)
            .map(|row| {
                std::array::from_fn(|col| {
                    (0..6)
                        .map(|residual_dim| {
                            sighting.information[row][residual_dim] * jacobian[residual_dim][col]
                        })
                        .sum()
                })
            })
            .collect();
        for (component_a, component_b, row, col) in sighting.entries(&pattern.slot, at, dims) {
            let block_value = weight
                * (0..6)
                    .map(|residual_dim| {
                        jacobian[residual_dim][component_a] * info_j[residual_dim][component_b]
                    })
                    .sum::<f64>();
            if row == col {
                diagonal[row] += block_value;
            }
            values.push(block_value);
        }
        let ir = landmarks::mat_vec6(&sighting.information, &residual);
        let pull = |component: usize| {
            weight
                * (0..6)
                    .map(|residual_dim| jacobian[residual_dim][component] * ir[residual_dim])
                    .sum::<f64>()
        };
        if let Some(slot) = pattern.slot[sighting.keyframe] {
            for dof in 0..6 {
                gradient[6 * slot + dof] -= pull(dof);
            }
        }
        for offset in 0..dims {
            gradient[at + offset] -= pull(6 + offset);
        }
    }
    // planar: a held dof's rows and columns are cleared, so the step leaves it where it is
    if !pattern.held.is_empty() {
        for (value, _) in values
            .iter_mut()
            .zip(&pattern.held_entries)
            .filter(|(_, &held)| held)
        {
            *value = 0.0;
        }
        for (index, _) in pattern.held.iter().enumerate().filter(|(_, &held)| held) {
            gradient[index] = 0.0;
            diagonal[index] = 0.0;
        }
    }
    (values, gradient, diagonal)
}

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

//! Each keyframe's relative position covariance to the newest one, from the solved graph's Cholesky factor.

use faer::dyn_stack::{MemBuffer, MemStack};
use faer::sparse::linalg::cholesky::{
    factorize_symbolic_cholesky, CholeskySymbolicParams, SymbolicCholeskyRaw, SymmetricOrdering,
};
use faer::sparse::linalg::SupernodalThreshold;
use faer::sparse::SparseColMat;
use faer::{Conj, Mat, Par, Side};

use crate::mat3::{self, Mat3};
use crate::solve::edges::Edge;
use crate::solve::gnc::Unary;
use crate::solve::landmarks::Sighting;
use crate::solve::levenberg_marquardt::{normal_equations, Pattern};
use crate::solve::residuals::State;

/// Keyframe `tip`'s position covariance seen from each keyframe (m², world axes), via Takahashi on the Cholesky factor.
#[allow(clippy::too_many_arguments)]
pub(crate) fn relative_position_covariances(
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
    // the gauge: relative factors leave the whole map free to move, so the first keyframe is held where it is (a known
    // pose: its rows and columns cleared, unit pivot), unless a fixed keyframe or position priors place the map; held
    // dofs get a unit pivot too
    let gauge = unary.is_empty() && pattern.slot.iter().all(Option::is_some);
    let fixed = |i: usize| pattern.held.get(i).copied().unwrap_or(false) || (gauge && i < 6);
    if gauge {
        for (v, _) in values
            .iter_mut()
            .zip(&pattern.gauge_entries)
            .filter(|(_, &g)| g)
        {
            *v = 0.0;
        }
    }
    values.extend((0..diagonal.len()).map(|i| if fixed(i) { 1.0 } else { 0.0 }));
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
    // a held dof and the gauge are known exactly
    let held = fixed;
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

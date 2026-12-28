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

//! What a solve's residuals say about the odometry error estimate (Förstner variance components), from the PCM core.

use faer::sparse::SparseColMat;
use faer::Mat;

use crate::mat3::{self, Mat3, Vec3};
use crate::solve::edges::Edge;
use crate::solve::gnc::{SolveConfig, Unary};
use crate::solve::landmarks::Sighting;
use crate::solve::levenberg_marquardt::{
    damping_diagonal, normal_equations, Factor, Pattern, LEAST_DAMPING,
};
use crate::solve::residuals::{linearize, ClosureLinearized, Linearized, State};

/// The noise source (xy, z, yaw, roll/pitch) of each odometry residual component [rotation x, y, z, translation x, y, z].
const RESIDUAL_SOURCE: [usize; 6] = [3, 3, 2, 0, 0, 1];
/// How many odometry sources `RESIDUAL_SOURCE` maps onto (the closure groups follow them).
const ODOMETRY_SOURCES: usize = crate::odometry_error_estimate::COMPONENTS;
/// Seeds of the deterministic ±1 hash (primes, and the classic sin-fract hash's scale and multiplier).
const SIGN_HASH: (usize, usize, f64, f64) = (7919, 104729, 12.9898, 43758.5453);

/// Förstner variance components per source: (whitened residual sum of squares, Hutchinson-estimated redundancy).
#[allow(clippy::too_many_arguments)]
pub(crate) fn odometry_error_estimate_evidence(
    state: &State,
    pattern: &Pattern,
    odometry: &[Edge],
    closures: &[Edge],
    closure_weights: &[f64],
    unary: &[Unary],
    unary_weights: &[f64],
    sightings: &[Sighting],
    sighting_weights: &[f64],
    probes: usize,
) -> Option<[(f64, f64); 6]> {
    let size = pattern.size;
    let factor = |closure_weights: &[f64], unary_weights: &[f64], sighting_weights: &[f64]| {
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
        values.extend(
            damping_diagonal(&diagonal).map(|diagonal_entry| LEAST_DAMPING * diagonal_entry),
        );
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
    let linear: Vec<Linearized> = odometry.iter().map(|edge| linearize(edge, state)).collect();
    let mut evidence = [(0.0, 0.0); 6];
    for (edge, (residual, _, _)) in odometry.iter().zip(&linear) {
        for component in 0..6 {
            evidence[RESIDUAL_SOURCE[component]].0 +=
                residual[component] * residual[component] / edge.variances[component];
        }
    }
    // a deterministic +-1 sequence (the trace is an expectation over any such sequence)
    let sign = |probe: usize, index: usize| {
        let hash_value =
            ((probe * SIGN_HASH.0 + index * SIGN_HASH.1) as f64 * SIGN_HASH.2).sin() * SIGN_HASH.3;
        if hash_value.rem_euclid(1.0) < 0.5 {
            -1.0
        } else {
            1.0
        }
    };
    // r_c = tr(K_c D K_c^T), D = N_odo^-1 - N^-1 (eigenvalues in [0, 1]): ±1 probes estimate it to ~sqrt(2 r_c / probes)
    for (source, source_evidence) in evidence.iter_mut().enumerate().take(ODOMETRY_SOURCES) {
        let rows: Vec<(usize, usize)> = (0..odometry.len())
            .flat_map(|edge_index| (0..6).map(move |component| (edge_index, component)))
            .filter(|&(_, component)| RESIDUAL_SOURCE[component] == source)
            .collect();
        for probe in 0..probes {
            // u = K_c^T w
            let mut right_hand_side = Mat::<f64>::zeros(size, 1);
            for (index, &(edge_index, component)) in rows.iter().enumerate() {
                let edge = &odometry[edge_index];
                let weight = sign(probe * ODOMETRY_SOURCES + source, index)
                    / edge.variances[component].sqrt();
                let (_, jf, jt) = &linear[edge_index];
                for (slot, jacobian) in [(pattern.slot[edge.from], jf), (pattern.slot[edge.to], jt)]
                {
                    if let Some(slot) = slot {
                        for state_axis in 0..6 {
                            right_hand_side[(6 * slot + state_axis, 0)] +=
                                jacobian[component][state_axis] * weight;
                        }
                    }
                }
            }
            let mut through_odometry = right_hand_side.clone();
            odometry_only.solve_in_place(through_odometry.as_mut());
            let mut through_full = right_hand_side;
            full.solve_in_place(through_full.as_mut());
            // w^T K_c y with y = D u
            let mut estimate = 0.0;
            for (index, &(edge_index, component)) in rows.iter().enumerate() {
                let edge = &odometry[edge_index];
                let weight = sign(probe * ODOMETRY_SOURCES + source, index)
                    / edge.variances[component].sqrt();
                let (_, jf, jt) = &linear[edge_index];
                let mut jy = 0.0;
                for (slot, jacobian) in [(pattern.slot[edge.from], jf), (pattern.slot[edge.to], jt)]
                {
                    if let Some(slot) = slot {
                        for (state_axis, &jki) in jacobian[component].iter().enumerate() {
                            let at = 6 * slot + state_axis;
                            jy += jki * (through_odometry[(at, 0)] - through_full[(at, 0)]);
                        }
                    }
                }
                estimate += weight * jy;
            }
            source_evidence.1 += estimate / probes as f64;
        }
    }
    // closure rotation/translation as two more sources (redundancy tr(I - K N^-1 K^T), same probes)
    let closure_linear: Vec<ClosureLinearized> = closures
        .iter()
        .enumerate()
        .filter(|&(closure_index, _)| closure_weights[closure_index] > 0.0)
        .map(|(closure_index, edge)| {
            // correlated: the whitened rotation rows read the rotation given the translation (`Noise::whitening`)
            let ((residual, jf, jt), divisor) = edge.whitened(linearize(edge, state));
            (closure_index, residual, jf, jt, divisor)
        })
        .collect();
    for &(closure_index, residual, _, _, divisor) in &closure_linear {
        for component in 0..6 {
            evidence[4 + component / 3].0 +=
                closure_weights[closure_index] * residual[component] * residual[component]
                    / divisor[component];
        }
    }
    for group in 0..2 {
        let rows: Vec<(usize, usize)> = (0..closure_linear.len())
            .flat_map(|entry_index| {
                (3 * group..3 * group + 3).map(move |component| (entry_index, component))
            })
            .collect();
        let row_weight = |entry_index: usize, component: usize| {
            let (closure_index, .., divisor) = closure_linear[entry_index];
            (closure_weights[closure_index] / divisor[component]).sqrt()
        };
        for probe in 0..probes {
            let mut right_hand_side = Mat::<f64>::zeros(size, 1);
            let mut norm = 0.0;
            for (index, &(entry_index, component)) in rows.iter().enumerate() {
                let (closure_index, _, jf, jt, _) = &closure_linear[entry_index];
                let edge = &closures[*closure_index];
                let sign_value = sign(probe * ODOMETRY_SOURCES + ODOMETRY_SOURCES + group, index);
                norm += sign_value * sign_value;
                let weight = sign_value * row_weight(entry_index, component);
                for (slot, jacobian) in [(pattern.slot[edge.from], jf), (pattern.slot[edge.to], jt)]
                {
                    if let Some(slot) = slot {
                        for state_axis in 0..6 {
                            right_hand_side[(6 * slot + state_axis, 0)] +=
                                jacobian[component][state_axis] * weight;
                        }
                    }
                }
            }
            let mut solution = right_hand_side;
            full.solve_in_place(solution.as_mut());
            let mut projected = 0.0;
            for (index, &(entry_index, component)) in rows.iter().enumerate() {
                let (closure_index, _, jf, jt, _) = &closure_linear[entry_index];
                let edge = &closures[*closure_index];
                let weight = sign(probe * ODOMETRY_SOURCES + ODOMETRY_SOURCES + group, index)
                    * row_weight(entry_index, component);
                let mut jy = 0.0;
                for (slot, jacobian) in [(pattern.slot[edge.from], jf), (pattern.slot[edge.to], jt)]
                {
                    if let Some(slot) = slot {
                        for state_axis in 0..6 {
                            jy += jacobian[component][state_axis]
                                * solution[(6 * slot + state_axis, 0)];
                        }
                    }
                }
                projected += weight * jy;
            }
            evidence[ODOMETRY_SOURCES + group].1 += (norm - projected) / probes as f64;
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
    let closure_count = closures.len();
    let cutoff = crate::loop_overlap::chi2_inverse_3dof(config.gnc_inlier_probability);
    type Pose = (Mat3, Vec3);
    let compose = |base: &Pose, relative: &Pose| -> Pose {
        (
            mat3::mat_mul(&base.0, &relative.0),
            mat3::add(&base.1, &mat3::mat_vec(&base.0, &relative.1)),
        )
    };
    let invert = |pose: &Pose| -> Pose {
        let back = mat3::transpose(&pose.0);
        (back, mat3::scale(&mat3::mat_vec(&back, &pose.1), -1.0))
    };
    let world = |rotation: &Mat3, variances: &[f64]| -> Mat3 {
        let scaled: Mat3 = std::array::from_fn(|row| {
            std::array::from_fn(|column| rotation[row][column] * variances[column])
        });
        mat3::mat_mul(&scaled, &mat3::transpose(rotation))
    };
    let around = |lever: &Vec3, covariance: &Mat3| -> Mat3 {
        let skew = mat3::skew(lever);
        mat3::mat_mul(&mat3::mat_mul(&skew, covariance), &mat3::transpose(&skew))
    };
    // odometry prefix sums: a stretch's covariance at q = Q S_A Q^T - Q S_AP - (Q S_AP)^T + S_PAP + S_T (Q = [q]x)
    let keyframes = odometry.iter().map(|edge| edge.to + 1).max().unwrap_or(0);
    let mut chain: Vec<Pose> = vec![(mat3::identity(), [0.0; 3]); keyframes];
    let mut steps = vec![[[[0.0; 3]; 3]; 4]; keyframes];
    let mut by_from: Vec<Option<&Edge>> = vec![None; keyframes];
    for edge in odometry.iter().filter(|edge| edge.to == edge.from + 1) {
        by_from[edge.from] = Some(edge);
    }
    for keyframe in 1..keyframes {
        let Some(edge) = by_from[keyframe - 1] else {
            chain[keyframe] = chain[keyframe - 1];
            steps[keyframe] = steps[keyframe - 1];
            continue;
        };
        chain[keyframe] = compose(&chain[keyframe - 1], &(edge.rotation, edge.translation));
        let rotation = &chain[keyframe - 1].0;
        let rotation_covariance = world(rotation, &edge.variances[..3]);
        let position_skew = mat3::skew(&chain[keyframe].1);
        let rotation_lever = mat3::mat_mul(&rotation_covariance, &mat3::transpose(&position_skew));
        let step = [
            world(rotation, &edge.variances[3..]),
            rotation_covariance,
            rotation_lever,
            mat3::mat_mul(&position_skew, &rotation_lever),
        ];
        steps[keyframe] =
            std::array::from_fn(|term| mat3::add_mat(&steps[keyframe - 1][term], &step[term]));
    }
    let stretch = |first_keyframe: usize, second_keyframe: usize, point: &Vec3| -> Mat3 {
        let (low, high) = (
            first_keyframe.min(second_keyframe),
            first_keyframe.max(second_keyframe),
        );
        let part = |term: usize| mat3::sub_mat(&steps[high][term], &steps[low][term]);
        let skew_q = mat3::skew(point);
        let q_ap = mat3::mat_mul(&skew_q, &part(2));
        let q_a_q = mat3::mat_mul(&mat3::mat_mul(&skew_q, &part(1)), &mat3::transpose(&skew_q));
        let lever = mat3::sub_mat(&mat3::sub_mat(&q_a_q, &q_ap), &mat3::transpose(&q_ap));
        mat3::add_mat(&mat3::add_mat(&lever, &part(3)), &part(0))
    };
    let agree = |first_closure: &Edge, second_closure: &Edge| -> bool {
        if [
            first_closure.from,
            first_closure.to,
            second_closure.from,
            second_closure.to,
        ]
        .iter()
        .any(|&endpoint| endpoint >= keyframes)
        {
            return false;
        }
        let through_a = compose(
            &chain[first_closure.from],
            &(first_closure.rotation, first_closure.translation),
        );
        let b_to = compose(
            &chain[second_closure.from],
            &(second_closure.rotation, second_closure.translation),
        );
        // the chain after B.to, laid where B puts B.to
        let laid = compose(&b_to, &invert(&chain[second_closure.to]));
        let through_b = compose(&laid, &chain[first_closure.to]);
        let a_end_through_b = through_b.1;
        let after_b = stretch(
            second_closure.to,
            first_closure.to,
            &mat3::mat_vec(&invert(&laid).0, &mat3::sub(&a_end_through_b, &laid.1)),
        );
        let rotate = |rotation: &Mat3, block: &Mat3| {
            mat3::mat_mul(&mat3::mat_mul(rotation, block), &mat3::transpose(rotation))
        };
        // B moves q by R_from δt + (R_to δφ) x (q - B.to): its translation, swung rotation and their cross-covariance
        let swing = mat3::mat_mul(&mat3::skew(&mat3::sub(&a_end_through_b, &b_to.1)), &b_to.0)
            .map(|row| row.map(|value| -value));
        let cross = mat3::mat_mul(
            &mat3::mat_mul(
                &chain[second_closure.from].0,
                &second_closure.covariance_block(3, 0),
            ),
            &mat3::transpose(&swing),
        );
        let covariance = [
            rotate(
                &chain[first_closure.from].0,
                &first_closure.covariance_block(3, 3),
            ),
            rotate(
                &chain[second_closure.from].0,
                &second_closure.covariance_block(3, 3),
            ),
            around(
                &mat3::sub(&a_end_through_b, &b_to.1),
                &rotate(&b_to.0, &second_closure.covariance_block(0, 0)),
            ),
            cross,
            mat3::transpose(&cross),
            stretch(first_closure.from, second_closure.from, &a_end_through_b),
            mat3::mat_mul(&mat3::mat_mul(&laid.0, &after_b), &mat3::transpose(&laid.0)),
        ]
        .iter()
        .fold([[0.0; 3]; 3], |sum, addend| mat3::add_mat(&sum, addend));
        let disagreement = mat3::sub(&through_a.1, &a_end_through_b);
        // inverted at unit trace: the variances are far below mat3::inverse's absolute determinant floor
        let trace = covariance[0][0] + covariance[1][1] + covariance[2][2];
        let unit: Mat3 = std::array::from_fn(|row| {
            std::array::from_fn(|column| covariance[row][column] / trace)
        });
        trace > 0.0
            && mat3::inverse(&unit).is_some_and(|information| {
                let weighted_disagreement = mat3::mat_vec(&information, &disagreement);
                (disagreement[0] * weighted_disagreement[0]
                    + disagreement[1] * weighted_disagreement[1]
                    + disagreement[2] * weighted_disagreement[2])
                    / trace
                    < cutoff
            })
    };
    let pairs: Vec<Vec<bool>> = (0..closure_count)
        .map(|row| {
            (0..closure_count)
                .map(|column| row == column || agree(&closures[row], &closures[column]))
                .collect()
        })
        .collect();
    let degree: Vec<usize> = pairs
        .iter()
        .map(|row| row.iter().filter(|&&agrees| agrees).count())
        .collect();
    let mut order: Vec<usize> = (0..closure_count).collect();
    order.sort_by(|&first_index, &second_index| degree[second_index].cmp(&degree[first_index]));
    let mut members: Vec<usize> = Vec::new();
    for &candidate in &order {
        if members
            .iter()
            .all(|&member| pairs[candidate][member] && pairs[member][candidate])
        {
            members.push(candidate);
        }
    }
    let mut held = vec![false; closure_count];
    if members.len() > 1 {
        for member in members {
            held[member] = true;
        }
    }
    held
}

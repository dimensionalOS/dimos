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
    let linear: Vec<Linearized> = odometry.iter().map(|e| linearize(e, state)).collect();
    let mut evidence = [(0.0, 0.0); 6];
    for (e, (r, _, _)) in odometry.iter().zip(&linear) {
        for k in 0..6 {
            evidence[RESIDUAL_SOURCE[k]].0 += r[k] * r[k] / e.variances[k];
        }
    }
    // a deterministic +-1 sequence (the trace is an expectation over any such sequence)
    let sign = |probe: usize, i: usize| {
        let x = ((probe * SIGN_HASH.0 + i * SIGN_HASH.1) as f64 * SIGN_HASH.2).sin() * SIGN_HASH.3;
        if x.rem_euclid(1.0) < 0.5 {
            -1.0
        } else {
            1.0
        }
    };
    // r_c = tr(K_c D K_c^T), D = N_odo^-1 - N^-1 (eigenvalues in [0, 1]): ±1 probes estimate it to ~sqrt(2 r_c / probes)
    for (source, source_evidence) in evidence.iter_mut().enumerate().take(ODOMETRY_SOURCES) {
        let rows: Vec<(usize, usize)> = (0..odometry.len())
            .flat_map(|e| (0..6).map(move |k| (e, k)))
            .filter(|&(_, k)| RESIDUAL_SOURCE[k] == source)
            .collect();
        for probe in 0..probes {
            // u = K_c^T w
            let mut u = Mat::<f64>::zeros(size, 1);
            for (index, &(e, k)) in rows.iter().enumerate() {
                let edge = &odometry[e];
                let weight =
                    sign(probe * ODOMETRY_SOURCES + source, index) / edge.variances[k].sqrt();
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
                let weight =
                    sign(probe * ODOMETRY_SOURCES + source, index) / edge.variances[k].sqrt();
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
            source_evidence.1 += estimate / probes as f64;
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
        for probe in 0..probes {
            let mut u = Mat::<f64>::zeros(size, 1);
            let mut norm = 0.0;
            for (index, &(c, k)) in rows.iter().enumerate() {
                let (i, _, jf, jt, _) = &closure_linear[c];
                let edge = &closures[*i];
                let s = sign(probe * ODOMETRY_SOURCES + ODOMETRY_SOURCES + group, index);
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
                let weight = sign(probe * ODOMETRY_SOURCES + ODOMETRY_SOURCES + group, index)
                    * row_weight(c, k);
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
        let rotation_covariance = world(rotation, &e.variances[..3]);
        let position_skew = mat3::skew(&chain[k].1);
        let rotation_lever = mat3::mat_mul(&rotation_covariance, &mat3::transpose(&position_skew));
        let step = [
            world(rotation, &e.variances[3..]),
            rotation_covariance,
            rotation_lever,
            mat3::mat_mul(&position_skew, &rotation_lever),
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
        let a_end_through_b = through_b.1;
        let after_b = stretch(
            b.to,
            a.to,
            &mat3::mat_vec(&invert(&laid).0, &mat3::sub(&a_end_through_b, &laid.1)),
        );
        let rotate = |rotation: &Mat3, block: &Mat3| {
            mat3::mat_mul(&mat3::mat_mul(rotation, block), &mat3::transpose(rotation))
        };
        // B moves q by R_from δt + (R_to δφ) x (q - B.to): its translation, swung rotation and their cross-covariance
        let swing = mat3::mat_mul(&mat3::skew(&mat3::sub(&a_end_through_b, &b_to.1)), &b_to.0)
            .map(|row| row.map(|v| -v));
        let cross = mat3::mat_mul(
            &mat3::mat_mul(&chain[b.from].0, &b.covariance_block(3, 0)),
            &mat3::transpose(&swing),
        );
        let covariance = [
            rotate(&chain[a.from].0, &a.covariance_block(3, 3)),
            rotate(&chain[b.from].0, &b.covariance_block(3, 3)),
            around(
                &mat3::sub(&a_end_through_b, &b_to.1),
                &rotate(&b_to.0, &b.covariance_block(0, 0)),
            ),
            cross,
            mat3::transpose(&cross),
            stretch(a.from, b.from, &a_end_through_b),
            mat3::mat_mul(&mat3::mat_mul(&laid.0, &after_b), &mat3::transpose(&laid.0)),
        ]
        .iter()
        .fold([[0.0; 3]; 3], |sum, m| mat3::add_mat(&sum, m));
        let disagreement = mat3::sub(&through_a.1, &a_end_through_b);
        // inverted at unit trace: the variances are far below mat3::inverse's absolute determinant floor
        let trace = covariance[0][0] + covariance[1][1] + covariance[2][2];
        let unit: Mat3 = std::array::from_fn(|i| std::array::from_fn(|j| covariance[i][j] / trace));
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

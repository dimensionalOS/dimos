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

//! Landmark factors: keyframe -> landmark with 6x6 information; a landmark never sighted with rotation is a 3-entry point.

use crate::mat3::{self, Mat3, Vec3};
use crate::solve::edges::Edge;
use crate::solve::residuals::{edge_residual, linearize_between, State};

/// Landmark `landmark` (dense index) seen from `keyframe`: body-frame pose and information (`Edge` order; 0 = unknown).
#[derive(Clone, Copy, Debug)]
pub struct LandmarkSighting {
    pub keyframe: usize,
    pub landmark: usize,
    pub rotation: Mat3,
    pub position: Vec3,
    pub information: [[f64; 6]; 6],
    /// Prior chance it is real, not an outlier (NaN or <= 0 = the solve's `gnc_inlier_probability`; 1 = known inlier).
    pub inlier_probability: f64,
}

impl LandmarkSighting {
    /// A sighting of a point: `position` with its 3x3 `covariance` (m²), the rotation unknown.
    pub fn point(keyframe: usize, landmark: usize, position: Vec3, covariance: Mat3) -> Self {
        let mut full = [[0.0; 6]; 6];
        for row in 0..3 {
            for col in 0..3 {
                full[3 + row][3 + col] = covariance[row][col];
            }
        }
        LandmarkSighting {
            keyframe,
            landmark,
            rotation: mat3::identity(),
            position,
            information: known_inverse(&full),
            inlier_probability: f64::NAN,
        }
    }
}

/// A sighting as the solve uses it: a keyframe -> landmark edge, its information and how many dims it knows.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sighting {
    pub(crate) keyframe: usize,
    pub(crate) landmark: usize,
    pub(crate) measured: Edge,
    pub(crate) information: [[f64; 6]; 6],
    pub(crate) known: usize,
    pub(crate) inlier_probability: f64,
}

impl Sighting {
    pub(crate) fn new(sighting: &LandmarkSighting) -> Self {
        Sighting {
            keyframe: sighting.keyframe,
            landmark: sighting.landmark,
            measured: Edge {
                from: sighting.keyframe,
                to: sighting.keyframe,
                rotation: sighting.rotation,
                translation: sighting.position,
                variances: [1.0; 6],
                noise: None,
            },
            information: sighting.information,
            known: (0..6)
                .filter(|&dim| sighting.information[dim][dim] > 0.0)
                .count(),
            inlier_probability: sighting.inlier_probability,
        }
    }

    /// Whether it says anything about the landmark's rotation.
    pub(crate) fn knows_rotation(&self) -> bool {
        self.information[..3]
            .iter()
            .flatten()
            .any(|&value| value != 0.0)
    }

    fn residual(&self, state: &State) -> [f64; 6] {
        let keyframe = self.keyframe;
        edge_residual(
            &self.measured,
            (&state.rotation[keyframe], &state.position[keyframe]),
            (
                &state.landmark_rotation[self.landmark],
                &state.landmark[self.landmark],
            ),
        )
    }

    /// r^T I r.
    pub(crate) fn whitened(&self, state: &State) -> f64 {
        let residual = self.residual(state);
        let ir = mat_vec6(&self.information, &residual);
        (0..6).map(|dim| residual[dim] * ir[dim]).sum()
    }

    /// The residual and its 6 x (6 + dims) Jacobian over [keyframe rotation, position, the landmark's last `dims` entries].
    pub(crate) fn linearize(&self, state: &State, dims: usize) -> ([f64; 6], Vec<[f64; 12]>) {
        let keyframe = self.keyframe;
        let (residual, jf, jt) = linearize_between(
            &self.measured,
            (&state.rotation[keyframe], &state.position[keyframe]),
            (
                &state.landmark_rotation[self.landmark],
                &state.landmark[self.landmark],
            ),
        );
        let jacobian = (0..6)
            .map(|row| {
                let mut out = [0.0; 12];
                out[..6].copy_from_slice(&jf[row]);
                for column in 0..dims {
                    out[6 + column] = jt[row][column + 6 - dims];
                }
                out
            })
            .collect();
        (residual, jacobian)
    }

    /// Fill entries (J column, J column, matrix row, matrix column): keyframe block (if free), landmark block (at `at`), cross.
    pub(crate) fn entries(
        &self,
        slot: &[Option<usize>],
        at: usize,
        dims: usize,
    ) -> impl Iterator<Item = (usize, usize, usize, usize)> {
        let pose = slot[self.keyframe];
        let own = pose.into_iter().flat_map(|pose_slot| {
            (0..6).flat_map(move |row| {
                (0..=row).map(move |col| (row, col, 6 * pose_slot + row, 6 * pose_slot + col))
            })
        });
        let landmark = (0..dims)
            .flat_map(move |row| (0..=row).map(move |col| (6 + row, 6 + col, at + row, at + col)));
        let cross = pose.into_iter().flat_map(move |pose_slot| {
            (0..dims).flat_map(move |row| {
                (0..6).map(move |col| (6 + row, col, at + row, 6 * pose_slot + col))
            })
        });
        own.chain(landmark).chain(cross)
    }
}

/// `planar_pose_graph`: a body-frame sighting turned into the level frame `tilt` gives (translation rows turn too).
pub fn leveled(
    tilt: &Mat3,
    rotation: &Mat3,
    position: &Vec3,
    information: &[[f64; 6]; 6],
) -> (Mat3, Vec3, [[f64; 6]; 6]) {
    // information' = B information B^T, B = diag(I, tilt)
    let leveling_entry = |row: usize, col: usize| match (row < 3, col < 3) {
        (true, true) => (row == col) as u8 as f64,
        (false, false) => tilt[row - 3][col - 3],
        _ => 0.0,
    };
    let turned = std::array::from_fn(|row| {
        std::array::from_fn(|col| {
            (0..6)
                .flat_map(|orig_row| (0..6).map(move |orig_col| (orig_row, orig_col)))
                .map(|(orig_row, orig_col)| {
                    leveling_entry(row, orig_row)
                        * information[orig_row][orig_col]
                        * leveling_entry(col, orig_col)
                })
                .sum()
        })
    });
    (
        mat3::mat_mul(tilt, rotation),
        mat3::mat_vec(tilt, position),
        turned,
    )
}

/// A measurement's inlier probability: its own when set (in (0, 1]), else `default`.
pub fn inlier_probability_or(probability: f64, default: f64) -> f64 {
    if probability.is_finite() && probability > 0.0 {
        probability.min(1.0)
    } else {
        default
    }
}

/// The TLS cutoff for a `dof`-DoF residual of a measurement real with probability `probability`: infinite (a known inlier) at 1.
pub(crate) fn inlier_cutoff(probability: f64, dof: usize) -> f64 {
    if probability >= 1.0 {
        f64::INFINITY
    } else {
        chi2_inverse(probability, dof)
    }
}

/// Inverse of `matrix` over its positive finite diagonal dims, zero elsewhere (ROS -1, inf, 0 = unknown); all zero if singular.
pub fn known_inverse(matrix: &[[f64; 6]; 6]) -> [[f64; 6]; 6] {
    let known: Vec<usize> = (0..6)
        .filter(|&dim| matrix[dim][dim].is_finite() && matrix[dim][dim] > 0.0)
        .collect();
    let block: Vec<Vec<f64>> = known
        .iter()
        .map(|&row| known.iter().map(|&col| matrix[row][col]).collect())
        .collect();
    let mut out = [[0.0; 6]; 6];
    if let Some(inverse) = invert(block) {
        for (block_row, &row) in known.iter().enumerate() {
            for (block_col, &col) in known.iter().enumerate() {
                out[row][col] = inverse[block_row][block_col];
            }
        }
    }
    out
}

pub(crate) fn mat_vec6(matrix: &[[f64; 6]; 6], vector: &[f64; 6]) -> [f64; 6] {
    std::array::from_fn(|row| (0..6).map(|col| matrix[row][col] * vector[col]).sum())
}

/// The inverse of a small symmetric positive definite matrix (Gauss-Jordan with partial pivoting); None if singular.
fn invert(mut matrix: Vec<Vec<f64>>) -> Option<Vec<Vec<f64>>> {
    let size = matrix.len();
    let scale = (0..size)
        .map(|index| matrix[index][index].abs())
        .fold(0.0, f64::max);
    let mut inverse: Vec<Vec<f64>> = (0..size)
        .map(|row| (0..size).map(|col| (row == col) as u8 as f64).collect())
        .collect();
    for col in 0..size {
        let pivot = (col..size).max_by(|&row_a, &row_b| {
            matrix[row_a][col]
                .abs()
                .total_cmp(&matrix[row_b][col].abs())
        })?;
        // singular: the pivot is within the round-off of an n x n elimination (n ε of the largest diagonal)
        if matrix[pivot][col].abs() <= size as f64 * f64::EPSILON * scale {
            return None;
        }
        matrix.swap(col, pivot);
        inverse.swap(col, pivot);
        let pivot_value = matrix[col][col];
        for column in 0..size {
            matrix[col][column] /= pivot_value;
            inverse[col][column] /= pivot_value;
        }
        for row in 0..size {
            if row != col {
                let elimination_factor = matrix[row][col];
                for column in 0..size {
                    matrix[row][column] -= elimination_factor * matrix[col][column];
                    inverse[row][column] -= elimination_factor * inverse[col][column];
                }
            }
        }
    }
    Some(inverse)
}

/// The chi-square value a `dof`-DoF residual stays under with probability `probability`.
pub(crate) fn chi2_inverse(probability: f64, dof: usize) -> f64 {
    // the CDF, the regularized lower incomplete gamma P(dof / 2, x / 2), with ln Γ(dof / 2) found once for the search
    let gamma_shape = dof as f64 / 2.0;
    let ln_gamma = ln_gamma_half_integer(gamma_shape);
    crate::loop_overlap::chi2_inverse(probability, |chi_square| {
        ln_regularized_gamma_with(gamma_shape, chi_square / 2.0, ln_gamma)
            .0
            .exp()
    })
}

/// ln Γ(a) for a positive multiple of ½, exactly by Γ(g + 1) = g Γ(g) from Γ(1) or Γ(½).
fn ln_gamma_half_integer(shape: f64) -> f64 {
    let (mut factor, mut ln) = if shape.fract() == 0.0 {
        (1.0, 0.0)
    } else {
        (0.5, 0.5 * std::f64::consts::PI.ln())
    };
    while factor < shape {
        ln += factor.ln();
        factor += 1.0;
    }
    ln
}

/// (ln P, ln Q) regularized incomplete gamma for half-integer a (Numerical Recipes 6.2), in logs so far tails stay finite.
pub(crate) fn ln_regularized_gamma(shape: f64, chi_square: f64) -> (f64, f64) {
    if shape.is_nan() {
        return (f64::NAN, f64::NAN);
    }
    ln_regularized_gamma_with(shape, chi_square, ln_gamma_half_integer(shape))
}

/// `ln_regularized_gamma` given `ln_gamma` = ln Γ(a).
fn ln_regularized_gamma_with(shape: f64, chi_square: f64, ln_gamma: f64) -> (f64, f64) {
    if chi_square.is_nan() || shape.is_nan() {
        return (f64::NAN, f64::NAN);
    }
    if chi_square <= 0.0 {
        return (f64::NEG_INFINITY, 0.0);
    }
    if chi_square == f64::INFINITY {
        return (0.0, f64::NEG_INFINITY);
    }
    let complement = |ln: f64| (-ln.exp_m1()).ln();
    if chi_square < shape + 1.0 {
        // P = x^a e^-x / Γ(a + 1) · Σ x^n / ((a + 1) ... (a + n))
        let (mut term, mut sum, mut term_index) = (1.0f64, 1.0f64, 0.0);
        loop {
            term_index += 1.0;
            term *= chi_square / (shape + term_index);
            if sum + term == sum {
                break;
            }
            sum += term;
        }
        let ln_p = shape * chi_square.ln() - chi_square - (ln_gamma + shape.ln()) + sum.ln();
        let ln_p = ln_p.min(0.0);
        return (ln_p, complement(ln_p));
    }
    // Q by modified Lentz continued fraction; a zero denominator is replaced by the least positive normal f64 (Lentz's tiny)
    let tiny = f64::MIN_POSITIVE;
    let mut coefficient = chi_square + 1.0 - shape;
    let mut numerator_term = 1.0 / tiny;
    let mut denominator_term = 1.0 / coefficient;
    let mut continued_fraction = denominator_term;
    let mut iteration = 0.0;
    loop {
        iteration += 1.0;
        let an = -iteration * (iteration - shape);
        coefficient += 2.0;
        denominator_term = an * denominator_term + coefficient;
        if denominator_term.abs() < tiny {
            denominator_term = tiny;
        }
        numerator_term = coefficient + an / numerator_term;
        if numerator_term.abs() < tiny {
            numerator_term = tiny;
        }
        denominator_term = 1.0 / denominator_term;
        let factor = denominator_term * numerator_term;
        continued_fraction *= factor;
        if (factor - 1.0).abs() <= f64::EPSILON {
            break;
        }
    }
    let ln_q = (shape * chi_square.ln() - chi_square - ln_gamma + continued_fraction.ln()).min(0.0);
    (complement(ln_q), ln_q)
}

#[cfg(test)]
mod incomplete_gamma_tests {
    use super::{chi2_inverse, ln_regularized_gamma};

    /// Known chi-square quantiles, P + Q = 1 on both branches, and a far tail that stays finite in logs.
    #[test]
    fn the_incomplete_gamma_matches_known_values() {
        // chi-square 0.95 quantiles for 1, 2, 3 and 6 dof (tables: 3.841459, 5.991465, 7.814728, 12.591587)
        for (dof, quantile) in [
            (1, 3.841458820694124),
            (2, 5.991464547107979),
            (3, 7.814727903251178),
            (6, 12.591587243743977),
        ] {
            let computed = chi2_inverse(0.95, dof);
            assert!(
                (computed - quantile).abs() < 1e-9 * quantile,
                "{dof}: {computed} vs {quantile}"
            );
        }
        for (shape, chi_square) in [
            (0.5, 0.1),
            (1.5, 0.3),
            (1.5, 2.4),
            (1.5, 2.6),
            (3.0, 10.0),
            (1.5, 40.0),
        ] {
            let (ln_p, ln_q) = ln_regularized_gamma(shape, chi_square);
            assert!(
                (ln_p.exp() + ln_q.exp() - 1.0).abs() < 1e-14,
                "{shape} {chi_square}"
            );
        }
        // Q(1, x) = e^-x exactly: ln Q = -x, far past where e^-x underflows
        assert!((ln_regularized_gamma(1.0, 1000.0).1 + 1000.0).abs() < 1e-9);
        // P(1, x) = 1 - e^-x
        assert!((ln_regularized_gamma(1.0, 0.25).0.exp() - (1.0 - (-0.25f64).exp())).abs() < 1e-15);
    }
}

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

//! A correlated edge noise (a closure's fit covariance) and the 6x6 algebra it needs.

use crate::mat3::{self, Mat3};

/// A 6x6 matrix in `Edge` order (rotation, then translation).
pub type Mat6 = [[f64; 6]; 6];

/// An edge's correlated noise: its covariance and a whitening of its residual.
#[derive(Clone, Copy, Debug)]
pub struct Noise {
    pub covariance: Mat6,
    /// Upper triangular U with UᵀU = the information, so |U r|² is the whitened square.
    pub whitening: Mat6,
}

/// An edge's residual components a planar solve keeps (yaw, x, y; `OUT_OF_PLANE` are the rest).
pub(crate) const IN_PLANE: [usize; 3] = [2, 3, 4];

/// Symmetric `matrix`'s eigen-decomposition with eigenvalues floored at N·ε·largest; None without a positive one.
fn resolved_eigen<const N: usize>(matrix: &[[f64; N]; N]) -> Option<([f64; N], [[f64; N]; N])> {
    // Jacobi's stop is absolute, so it runs at unit scale
    let scale = matrix
        .iter()
        .flatten()
        .fold(0.0, |max_abs: f64, entry| max_abs.max(entry.abs()));
    if !(scale > 0.0 && scale.is_finite()) {
        return None;
    }
    let unit = std::array::from_fn(|row| {
        std::array::from_fn(|col| 0.5 * (matrix[row][col] + matrix[col][row]) / scale)
    });
    let (values, vectors) = mat3::jacobi_eigen(unit);
    let largest = values.iter().copied().fold(0.0, f64::max);
    if largest <= 0.0 {
        return None;
    }
    let floor = N as f64 * f64::EPSILON * largest;
    Some((
        values.map(|eigenvalue| eigenvalue.max(floor) * scale),
        vectors,
    ))
}

/// R of W = QR (Householder), each row signed so the diagonal is >= 0: upper triangular with RᵀR = WᵀW.
fn upper_triangular_factor<const N: usize>(mut matrix: [[f64; N]; N]) -> [[f64; N]; N] {
    for column in 0..N {
        let column_norm = (column..N)
            .map(|row| matrix[row][column] * matrix[row][column])
            .sum::<f64>()
            .sqrt();
        let mut reflector: [f64; N] = std::array::from_fn(|row| {
            if row >= column {
                matrix[row][column]
            } else {
                0.0
            }
        });
        reflector[column] += if matrix[column][column] > 0.0 {
            column_norm
        } else {
            -column_norm
        };
        let length = (column..N)
            .map(|row| reflector[row] * reflector[row])
            .sum::<f64>();
        if length == 0.0 {
            continue;
        }
        // each column's reflection uses only that column, so all are measured before any changes
        let along: [f64; N] = std::array::from_fn(|col| {
            2.0 * (column..N)
                .map(|row| reflector[row] * matrix[row][col])
                .sum::<f64>()
                / length
        });
        for (matrix_row, &reflector_entry) in matrix.iter_mut().zip(&reflector).skip(column) {
            for (entry, &along_entry) in matrix_row.iter_mut().zip(&along).skip(column) {
                *entry -= along_entry * reflector_entry;
            }
        }
    }
    for (row, matrix_row) in matrix.iter_mut().enumerate() {
        matrix_row[..row].fill(0.0);
        if matrix_row[row] < 0.0 {
            for entry in matrix_row[row..].iter_mut() {
                *entry = -*entry;
            }
        }
    }
    matrix
}

/// (covariance, upper triangular whitening) of the information V diag(`information`) Vᵀ.
fn from_eigen<const N: usize>(
    information: [f64; N],
    vectors: &[[f64; N]; N],
) -> ([[f64; N]; N], [[f64; N]; N]) {
    let covariance = std::array::from_fn(|row| {
        std::array::from_fn(|col| {
            (0..N)
                .map(|component| {
                    vectors[row][component] * vectors[col][component] / information[component]
                })
                .sum()
        })
    });
    // W = diag(sqrt λ) Vᵀ has WᵀW = the information; its R factor is the triangular one
    let root = std::array::from_fn(|component| {
        std::array::from_fn(|row| information[component].sqrt() * vectors[row][component])
    });
    (covariance, upper_triangular_factor(root))
}

impl Noise {
    /// From an information matrix, eigenvalues floored (`resolved_eigen`) so unconstrained directions get a large, finite variance.
    pub fn from_information(information: &Mat6) -> Option<Noise> {
        let (values, vectors) = resolved_eigen(information)?;
        let (covariance, whitening) = from_eigen(values, &vectors);
        Some(Noise {
            covariance,
            whitening,
        })
    }
    /// From a covariance, each variance at least f64's resolution beside the largest (`resolved_eigen`).
    pub fn from_covariance(covariance: &Mat6) -> Option<Noise> {
        let (values, vectors) = resolved_eigen(covariance)?;
        let (covariance, whitening) = from_eigen(values.map(|variance| 1.0 / variance), &vectors);
        Some(Noise {
            covariance,
            whitening,
        })
    }
    /// `variance` (> 0) on every component, uncorrelated.
    pub fn isotropic(variance: f64) -> Option<Noise> {
        Noise::from_covariance(&std::array::from_fn(|row| {
            std::array::from_fn(|col| if row == col { variance } else { 0.0 })
        }))
    }
    /// The noise of J r: covariance J Σ Jᵀ.
    pub fn transformed(&self, jacobian: &Mat6) -> Option<Noise> {
        Noise::from_covariance(&mat6_mul(
            &mat6_mul(jacobian, &self.covariance),
            &transpose6(jacobian),
        ))
    }
    /// `SolveConfig::planar`: only the in-plane components' marginal (its covariance block) is weighed.
    pub(crate) fn in_plane(&self) -> Noise {
        let block: Mat3 = std::array::from_fn(|block_row| {
            std::array::from_fn(|block_col| {
                self.covariance[IN_PLANE[block_row]][IN_PLANE[block_col]]
            })
        });
        let mut whitening = [[0.0; 6]; 6];
        if let Some((values, vectors)) = resolved_eigen(&block) {
            let (_, root) = from_eigen(values.map(|variance| 1.0 / variance), &vectors);
            for (block_row, &row) in IN_PLANE.iter().enumerate() {
                for (block_col, &col) in IN_PLANE.iter().enumerate() {
                    whitening[row][col] = root[block_row][block_col];
                }
            }
        }
        Noise {
            covariance: self.covariance,
            whitening,
        }
    }
    pub(crate) fn whiten(&self, residual: &[f64; 6]) -> [f64; 6] {
        std::array::from_fn(|row| {
            (row..6)
                .map(|column| self.whitening[row][column] * residual[column])
                .sum()
        })
    }
    pub(crate) fn whiten_jacobian(&self, jacobian: &Mat6) -> Mat6 {
        std::array::from_fn(|row| {
            std::array::from_fn(|col| {
                (row..6)
                    .map(|component| self.whitening[row][component] * jacobian[component][col])
                    .sum()
            })
        })
    }
}

pub fn mat6_mul(left: &Mat6, right: &Mat6) -> Mat6 {
    std::array::from_fn(|row| {
        std::array::from_fn(|col| {
            (0..6)
                .map(|component| left[row][component] * right[component][col])
                .sum()
        })
    })
}

pub fn transpose6(matrix: &Mat6) -> Mat6 {
    std::array::from_fn(|row| std::array::from_fn(|col| matrix[col][row]))
}

/// The 6x6 with 3x3 blocks [[top_left, top_right], [bottom_left, bottom_right]].
pub fn blocks6(top_left: &Mat3, top_right: &Mat3, bottom_left: &Mat3, bottom_right: &Mat3) -> Mat6 {
    std::array::from_fn(|row| {
        std::array::from_fn(|col| match (row < 3, col < 3) {
            (true, true) => top_left[row][col],
            (true, false) => top_right[row][col - 3],
            (false, true) => bottom_left[row - 3][col],
            (false, false) => bottom_right[row - 3][col - 3],
        })
    })
}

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
    /// Upper triangular U with UᵀU = the information: |U r|² is the whitened square, and U's translation rows read only
    /// the translation, so its rotation rows whiten the rotation given the translation.
    pub whitening: Mat6,
}

/// An edge's residual components a planar solve keeps (yaw, x, y; `OUT_OF_PLANE` are the rest).
pub(crate) const IN_PLANE: [usize; 3] = [2, 3, 4];

/// Symmetric `a`'s (eigenvalues, eigenvectors as columns), each eigenvalue raised to f64's resolution beside the largest,
/// N·ε·largest (the floor `connection_fit::plane_fit` takes for an unconstrained direction); None without a positive one.
fn resolved_eigen<const N: usize>(a: &[[f64; N]; N]) -> Option<([f64; N], [[f64; N]; N])> {
    // Jacobi's stop is absolute, so it runs at unit scale
    let scale = a.iter().flatten().fold(0.0, |m: f64, v| m.max(v.abs()));
    if !(scale > 0.0 && scale.is_finite()) {
        return None;
    }
    let unit = std::array::from_fn(|i| std::array::from_fn(|j| 0.5 * (a[i][j] + a[j][i]) / scale));
    let (values, vectors) = mat3::jacobi_eigen(unit);
    let largest = values.iter().copied().fold(0.0, f64::max);
    if largest <= 0.0 {
        return None;
    }
    let floor = N as f64 * f64::EPSILON * largest;
    Some((values.map(|v| v.max(floor) * scale), vectors))
}

/// R of W = QR (Householder), each row signed so the diagonal is >= 0: upper triangular with RᵀR = WᵀW.
fn upper_triangular_factor<const N: usize>(mut a: [[f64; N]; N]) -> [[f64; N]; N] {
    for k in 0..N {
        let norm = (k..N).map(|i| a[i][k] * a[i][k]).sum::<f64>().sqrt();
        let mut v: [f64; N] = std::array::from_fn(|i| if i >= k { a[i][k] } else { 0.0 });
        v[k] += if a[k][k] > 0.0 { norm } else { -norm };
        let length = (k..N).map(|i| v[i] * v[i]).sum::<f64>();
        if length == 0.0 {
            continue;
        }
        for j in k..N {
            let along = 2.0 * (k..N).map(|i| v[i] * a[i][j]).sum::<f64>() / length;
            for i in k..N {
                a[i][j] -= along * v[i];
            }
        }
    }
    for i in 0..N {
        for j in 0..i {
            a[i][j] = 0.0;
        }
        if a[i][i] < 0.0 {
            for v in a[i][i..].iter_mut() {
                *v = -*v;
            }
        }
    }
    a
}

/// (covariance, upper triangular whitening) of the information V diag(`information`) Vᵀ.
fn from_eigen<const N: usize>(
    information: [f64; N],
    vectors: &[[f64; N]; N],
) -> ([[f64; N]; N], [[f64; N]; N]) {
    let covariance = std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            (0..N)
                .map(|k| vectors[i][k] * vectors[j][k] / information[k])
                .sum()
        })
    });
    // W = diag(sqrt λ) Vᵀ has WᵀW = the information; its R factor is the triangular one
    let root =
        std::array::from_fn(|k| std::array::from_fn(|j| information[k].sqrt() * vectors[j][k]));
    (covariance, upper_triangular_factor(root))
}

impl Noise {
    /// From an information matrix, each direction's at least f64's resolution beside the best (`resolved_eigen`), so a
    /// direction the fit does not constrain gets the largest variance the matrix can state, not an infinite one.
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
        let (covariance, whitening) = from_eigen(values.map(|v| 1.0 / v), &vectors);
        Some(Noise {
            covariance,
            whitening,
        })
    }
    /// `variance` (> 0) on every component, uncorrelated.
    pub fn isotropic(variance: f64) -> Option<Noise> {
        Noise::from_covariance(&std::array::from_fn(|i| {
            std::array::from_fn(|j| if i == j { variance } else { 0.0 })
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
        let block: Mat3 = std::array::from_fn(|i| {
            std::array::from_fn(|j| self.covariance[IN_PLANE[i]][IN_PLANE[j]])
        });
        let mut whitening = [[0.0; 6]; 6];
        if let Some((values, vectors)) = resolved_eigen(&block) {
            let (_, root) = from_eigen(values.map(|v| 1.0 / v), &vectors);
            for (i, &row) in IN_PLANE.iter().enumerate() {
                for (j, &col) in IN_PLANE.iter().enumerate() {
                    whitening[row][col] = root[i][j];
                }
            }
        }
        Noise {
            covariance: self.covariance,
            whitening,
        }
    }
    pub(crate) fn whiten(&self, r: &[f64; 6]) -> [f64; 6] {
        std::array::from_fn(|i| (i..6).map(|k| self.whitening[i][k] * r[k]).sum())
    }
    pub(crate) fn whiten_jacobian(&self, j: &Mat6) -> Mat6 {
        std::array::from_fn(|i| {
            std::array::from_fn(|c| (i..6).map(|k| self.whitening[i][k] * j[k][c]).sum())
        })
    }
}

pub fn mat6_mul(a: &Mat6, b: &Mat6) -> Mat6 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..6).map(|k| a[i][k] * b[k][j]).sum()))
}

pub fn transpose6(a: &Mat6) -> Mat6 {
    std::array::from_fn(|i| std::array::from_fn(|j| a[j][i]))
}

/// The 6x6 with 3x3 blocks [[a, b], [c, d]].
pub fn blocks6(a: &Mat3, b: &Mat3, c: &Mat3, d: &Mat3) -> Mat6 {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| match (i < 3, j < 3) {
            (true, true) => a[i][j],
            (true, false) => b[i][j - 3],
            (false, true) => c[i - 3][j],
            (false, false) => d[i - 3][j - 3],
        })
    })
}

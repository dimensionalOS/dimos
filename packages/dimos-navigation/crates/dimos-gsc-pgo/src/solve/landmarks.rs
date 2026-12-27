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
        for i in 0..3 {
            for j in 0..3 {
                full[3 + i][3 + j] = covariance[i][j];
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
    pub(crate) fn new(s: &LandmarkSighting) -> Self {
        Sighting {
            keyframe: s.keyframe,
            landmark: s.landmark,
            measured: Edge {
                from: s.keyframe,
                to: s.keyframe,
                rotation: s.rotation,
                translation: s.position,
                variances: [1.0; 6],
                noise: None,
            },
            information: s.information,
            known: (0..6).filter(|&i| s.information[i][i] > 0.0).count(),
            inlier_probability: s.inlier_probability,
        }
    }

    /// Whether it says anything about the landmark's rotation.
    pub(crate) fn knows_rotation(&self) -> bool {
        self.information[..3].iter().flatten().any(|&v| v != 0.0)
    }

    fn residual(&self, state: &State) -> [f64; 6] {
        let k = self.keyframe;
        edge_residual(
            &self.measured,
            (&state.rotation[k], &state.position[k]),
            (
                &state.landmark_rotation[self.landmark],
                &state.landmark[self.landmark],
            ),
        )
    }

    /// r^T I r.
    pub(crate) fn whitened(&self, state: &State) -> f64 {
        let r = self.residual(state);
        let ir = mat_vec6(&self.information, &r);
        (0..6).map(|i| r[i] * ir[i]).sum()
    }

    /// The residual and its 6 x (6 + dims) Jacobian over [keyframe rotation, position, the landmark's last `dims` entries].
    pub(crate) fn linearize(&self, state: &State, dims: usize) -> ([f64; 6], Vec<[f64; 12]>) {
        let k = self.keyframe;
        let (residual, jf, jt) = linearize_between(
            &self.measured,
            (&state.rotation[k], &state.position[k]),
            (
                &state.landmark_rotation[self.landmark],
                &state.landmark[self.landmark],
            ),
        );
        let jacobian = (0..6)
            .map(|row| {
                let mut out = [0.0; 12];
                out[..6].copy_from_slice(&jf[row]);
                for c in 0..dims {
                    out[6 + c] = jt[row][c + 6 - dims];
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
        let own = pose.into_iter().flat_map(|a| {
            (0..6).flat_map(move |i| (0..=i).map(move |j| (i, j, 6 * a + i, 6 * a + j)))
        });
        let landmark =
            (0..dims).flat_map(move |i| (0..=i).map(move |j| (6 + i, 6 + j, at + i, at + j)));
        let cross = pose.into_iter().flat_map(move |a| {
            (0..dims).flat_map(move |i| (0..6).map(move |j| (6 + i, j, at + i, 6 * a + j)))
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
    let leveling_entry = |i: usize, k: usize| match (i < 3, k < 3) {
        (true, true) => (i == k) as u8 as f64,
        (false, false) => tilt[i - 3][k - 3],
        _ => 0.0,
    };
    let turned = std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            (0..6)
                .flat_map(|k| (0..6).map(move |l| (k, l)))
                .map(|(k, l)| leveling_entry(i, k) * information[k][l] * leveling_entry(j, l))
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

/// The TLS cutoff for a `dof`-DoF residual of a measurement real with probability `p`: infinite (a known inlier) at 1.
pub(crate) fn inlier_cutoff(p: f64, dof: usize) -> f64 {
    if p >= 1.0 {
        f64::INFINITY
    } else {
        chi2_inverse(p, dof)
    }
}

/// Inverse of `m` over its positive finite diagonal dims, zero elsewhere (ROS -1, inf, 0 = unknown); all zero if singular.
pub fn known_inverse(m: &[[f64; 6]; 6]) -> [[f64; 6]; 6] {
    let known: Vec<usize> = (0..6)
        .filter(|&i| m[i][i].is_finite() && m[i][i] > 0.0)
        .collect();
    let block: Vec<Vec<f64>> = known
        .iter()
        .map(|&i| known.iter().map(|&j| m[i][j]).collect())
        .collect();
    let mut out = [[0.0; 6]; 6];
    if let Some(inverse) = invert(block) {
        for (a, &i) in known.iter().enumerate() {
            for (b, &j) in known.iter().enumerate() {
                out[i][j] = inverse[a][b];
            }
        }
    }
    out
}

pub(crate) fn mat_vec6(m: &[[f64; 6]; 6], v: &[f64; 6]) -> [f64; 6] {
    std::array::from_fn(|i| (0..6).map(|j| m[i][j] * v[j]).sum())
}

/// The inverse of a small symmetric positive definite matrix (Gauss-Jordan with partial pivoting); None if singular.
fn invert(mut a: Vec<Vec<f64>>) -> Option<Vec<Vec<f64>>> {
    let n = a.len();
    let scale = (0..n).map(|i| a[i][i].abs()).fold(0.0, f64::max);
    let mut inverse: Vec<Vec<f64>> = (0..n)
        .map(|i| (0..n).map(|j| (i == j) as u8 as f64).collect())
        .collect();
    for col in 0..n {
        let pivot = (col..n).max_by(|&x, &y| a[x][col].abs().total_cmp(&a[y][col].abs()))?;
        // singular: the pivot is within the round-off of an n x n elimination (n ε of the largest diagonal)
        if a[pivot][col].abs() <= n as f64 * f64::EPSILON * scale {
            return None;
        }
        a.swap(col, pivot);
        inverse.swap(col, pivot);
        let pivot_value = a[col][col];
        for j in 0..n {
            a[col][j] /= pivot_value;
            inverse[col][j] /= pivot_value;
        }
        for row in 0..n {
            if row != col {
                let elimination_factor = a[row][col];
                for j in 0..n {
                    a[row][j] -= elimination_factor * a[col][j];
                    inverse[row][j] -= elimination_factor * inverse[col][j];
                }
            }
        }
    }
    Some(inverse)
}

/// The chi-square value a `dof`-DoF residual stays under with probability `p`.
pub(crate) fn chi2_inverse(p: f64, dof: usize) -> f64 {
    // the CDF, the regularized lower incomplete gamma P(dof / 2, x / 2), with ln Γ(dof / 2) found once for the search
    let gamma_shape = dof as f64 / 2.0;
    let ln_gamma = ln_gamma_half_integer(gamma_shape);
    crate::loop_overlap::chi2_inverse(p, |x| {
        ln_regularized_gamma_with(gamma_shape, x / 2.0, ln_gamma)
            .0
            .exp()
    })
}

/// ln Γ(a) for a positive multiple of ½, exactly by Γ(g + 1) = g Γ(g) from Γ(1) or Γ(½).
fn ln_gamma_half_integer(a: f64) -> f64 {
    let (mut g, mut ln) = if a.fract() == 0.0 {
        (1.0, 0.0)
    } else {
        (0.5, 0.5 * std::f64::consts::PI.ln())
    };
    while g < a {
        ln += g.ln();
        g += 1.0;
    }
    ln
}

/// (ln P, ln Q) regularized incomplete gamma for half-integer a (Numerical Recipes 6.2), in logs so far tails stay finite.
pub(crate) fn ln_regularized_gamma(a: f64, x: f64) -> (f64, f64) {
    if a.is_nan() {
        return (f64::NAN, f64::NAN);
    }
    ln_regularized_gamma_with(a, x, ln_gamma_half_integer(a))
}

/// `ln_regularized_gamma` given `ln_gamma` = ln Γ(a).
fn ln_regularized_gamma_with(a: f64, x: f64, ln_gamma: f64) -> (f64, f64) {
    if x.is_nan() || a.is_nan() {
        return (f64::NAN, f64::NAN);
    }
    if x <= 0.0 {
        return (f64::NEG_INFINITY, 0.0);
    }
    if x == f64::INFINITY {
        return (0.0, f64::NEG_INFINITY);
    }
    let complement = |ln: f64| (-ln.exp_m1()).ln();
    if x < a + 1.0 {
        // P = x^a e^-x / Γ(a + 1) · Σ x^n / ((a + 1) ... (a + n))
        let (mut term, mut sum, mut n) = (1.0f64, 1.0f64, 0.0);
        loop {
            n += 1.0;
            term *= x / (a + n);
            if sum + term == sum {
                break;
            }
            sum += term;
        }
        let ln_p = a * x.ln() - x - (ln_gamma + a.ln()) + sum.ln();
        let ln_p = ln_p.min(0.0);
        return (ln_p, complement(ln_p));
    }
    // Q by modified Lentz continued fraction; a zero denominator is replaced by the least positive normal f64 (Lentz's tiny)
    let tiny = f64::MIN_POSITIVE;
    let mut b = x + 1.0 - a;
    let mut c = 1.0 / tiny;
    let mut d = 1.0 / b;
    let mut h = d;
    let mut i = 0.0;
    loop {
        i += 1.0;
        let an = -i * (i - a);
        b += 2.0;
        d = an * d + b;
        if d.abs() < tiny {
            d = tiny;
        }
        c = b + an / c;
        if c.abs() < tiny {
            c = tiny;
        }
        d = 1.0 / d;
        let factor = d * c;
        h *= factor;
        if (factor - 1.0).abs() <= f64::EPSILON {
            break;
        }
    }
    let ln_q = (a * x.ln() - x - ln_gamma + h.ln()).min(0.0);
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
            let x = chi2_inverse(0.95, dof);
            assert!(
                (x - quantile).abs() < 1e-9 * quantile,
                "{dof}: {x} vs {quantile}"
            );
        }
        for (a, x) in [
            (0.5, 0.1),
            (1.5, 0.3),
            (1.5, 2.4),
            (1.5, 2.6),
            (3.0, 10.0),
            (1.5, 40.0),
        ] {
            let (ln_p, ln_q) = ln_regularized_gamma(a, x);
            assert!((ln_p.exp() + ln_q.exp() - 1.0).abs() < 1e-14, "{a} {x}");
        }
        // Q(1, x) = e^-x exactly: ln Q = -x, far past where e^-x underflows
        assert!((ln_regularized_gamma(1.0, 1000.0).1 + 1000.0).abs() < 1e-9);
        // P(1, x) = 1 - e^-x
        assert!((ln_regularized_gamma(1.0, 0.25).0.exp() - (1.0 - (-0.25f64).exp())).abs() < 1e-15);
    }
}

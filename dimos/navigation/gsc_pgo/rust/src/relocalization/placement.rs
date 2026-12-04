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

//! A premap placement (map <- premap) from one cross-map fit, whether two fits agree on one, and the placement a solve implies.

use crate::mat3::{self, Mat3, Vec3};
use crate::relocalization::premap::Premap;
use crate::relocalization::{compose, invert, yaw_of, CrossMapFit};
use crate::solve::PositionPrior;

/// The placement P (map <- premap) a fit implies: source = P * target * measured, so P = source * measured⁻¹ * target⁻¹.
pub fn implied_placement(
    source: (&Mat3, &Vec3),
    measured: (&Mat3, &Vec3),
    target: (&Mat3, &Vec3),
) -> (Mat3, Vec3) {
    let measured_back = invert(measured);
    let target_back = invert(target);
    let through = compose(source, (&measured_back.0, &measured_back.1));
    compose((&through.0, &through.1), (&target_back.0, &target_back.1))
}

/// A fit on the floor plane, as the agreement test reads it.
#[derive(Clone, Copy, Debug)]
pub struct PlanarFit {
    pub source: usize,
    /// The live source's map position, and where the fit puts it in the premap frame (target * measured).
    pub source_xy: [f64; 2],
    pub premap_xy: [f64; 2],
    /// The implied placement's yaw and the premap target's yaw.
    pub placement_yaw: f64,
    pub target_yaw: f64,
    /// The fit's covariance of (yaw, x, y) of its measurement, in the target's frame.
    pub covariance: Mat3,
}

impl PlanarFit {
    pub fn new(fit: &CrossMapFit, source: (&Mat3, &Vec3), target: (&Mat3, &Vec3)) -> PlanarFit {
        let placement = implied_placement(source, (&fit.rotation, &fit.translation), target);
        let in_premap = compose(target, (&fit.rotation, &fit.translation));
        let c = &fit.fit_noise.covariance;
        let pick = [2, 3, 4];
        PlanarFit {
            source: fit.source,
            source_xy: [source.1[0], source.1[1]],
            premap_xy: [in_premap.1[0], in_premap.1[1]],
            placement_yaw: yaw_of(&placement.0),
            target_yaw: yaw_of(target.0),
            covariance: std::array::from_fn(|i| std::array::from_fn(|j| c[pick[i]][pick[j]])),
        }
    }
}

/// 2-D rotation by `yaw` of `v`.
fn turn(yaw: f64, v: [f64; 2]) -> [f64; 2] {
    let (s, c) = yaw.sin_cos();
    [c * v[0] - s * v[1], s * v[0] + c * v[1]]
}

/// The 2x2 rotation by `yaw` as a matrix.
fn turn_matrix(yaw: f64) -> [[f64; 2]; 2] {
    let (s, c) = yaw.sin_cos();
    [[c, -s], [s, c]]
}

/// Whether fits `f` and `g` place the premap alike: `f`'s placement puts `g`'s premap point where `g`'s live source is,
/// and their yaws match, within chi-square at `probability` on both fits' covariances plus the live `drift` between
/// their sources (yaw variance, position covariance).
pub fn agree(f: &PlanarFit, g: &PlanarFit, drift: &(f64, Mat3), probability: f64) -> bool {
    mahalanobis_squared(f, g, drift) <= crate::solve::landmarks::chi2_inverse(probability, 3)
}

/// The squared Mahalanobis length of `agree`'s (yaw, x, y) disagreement.
pub fn mahalanobis_squared(f: &PlanarFit, g: &PlanarFit, drift: &(f64, Mat3)) -> f64 {
    let yaw = (f.placement_yaw - g.placement_yaw + std::f64::consts::PI)
        .rem_euclid(std::f64::consts::TAU)
        - std::f64::consts::PI;
    let lever = [
        g.premap_xy[0] - f.premap_xy[0],
        g.premap_xy[1] - f.premap_xy[1],
    ];
    let moved = turn(f.placement_yaw, lever);
    let predicted = [f.source_xy[0] + moved[0], f.source_xy[1] + moved[1]];
    let difference = [
        yaw,
        predicted[0] - g.source_xy[0],
        predicted[1] - g.source_xy[1],
    ];
    // Jacobian over (f's yaw, x, y, g's yaw, x, y): a measured yaw turns the placement the other way
    let swing = [-moved[1], moved[0]];
    let through_f = mat2_mul(&turn_matrix(f.placement_yaw), &turn_matrix(f.target_yaw));
    let through_g = mat2_mul(&turn_matrix(f.placement_yaw), &turn_matrix(g.target_yaw));
    let jacobian: [[f64; 6]; 3] = [
        [-1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        [
            -swing[0],
            -through_f[0][0],
            -through_f[0][1],
            0.0,
            through_g[0][0],
            through_g[0][1],
        ],
        [
            -swing[1],
            -through_f[1][0],
            -through_f[1][1],
            0.0,
            through_g[1][0],
            through_g[1][1],
        ],
    ];
    let both = |i: usize, j: usize| -> f64 {
        match (i < 3, j < 3) {
            (true, true) => f.covariance[i][j],
            (false, false) => g.covariance[i - 3][j - 3],
            _ => 0.0,
        }
    };
    let mut covariance: Mat3 = std::array::from_fn(|a| {
        std::array::from_fn(|b| {
            (0..6)
                .map(|i| {
                    (0..6)
                        .map(|j| jacobian[a][i] * both(i, j) * jacobian[b][j])
                        .sum::<f64>()
                })
                .sum()
        })
    });
    covariance[0][0] += drift.0;
    for i in 0..2 {
        for j in 0..2 {
            covariance[1 + i][1 + j] += drift.1[i][j];
        }
    }
    match mat3::inverse(&covariance) {
        Some(inverse) => {
            let weighed = mat3::mat_vec(&inverse, &difference);
            (0..3).map(|i| difference[i] * weighed[i]).sum()
        }
        None => f64::INFINITY,
    }
}

fn mat2_mul(a: &[[f64; 2]; 2], b: &[[f64; 2]; 2]) -> [[f64; 2]; 2] {
    std::array::from_fn(|i| std::array::from_fn(|j| a[i][0] * b[0][j] + a[i][1] * b[1][j]))
}

/// The yaw + translation putting the premap's own keyframe positions on `solved` ones (a world-position frame's fit, `align_priors`).
pub fn align(premap: &Premap, solved: &[Vec3], min_spread_over_noise: f64) -> Option<(f64, Vec3)> {
    // each keyframe weighed alike, at the saved map's own step noise (only the spread test reads its size)
    let variance = premap.mean_step_xy_variance();
    let variance = if variance > 0.0 {
        variance
    } else {
        f64::MIN_POSITIVE
    };
    let covariance = [
        [variance, 0.0, 0.0],
        [0.0, variance, 0.0],
        [0.0, 0.0, variance],
    ];
    let priors: Vec<PositionPrior> = solved
        .iter()
        .enumerate()
        .map(|(keyframe, &world)| PositionPrior {
            keyframe,
            frame: 0,
            lever: [0.0; 3],
            world,
            covariance,
        })
        .collect();
    let points: Vec<Vec3> = premap.keyframes.iter().map(|k| k.position).collect();
    crate::solve::world_positions::align_priors(&points, &priors, min_spread_over_noise)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::solve::Noise;

    /// A fit of live `source` onto premap `target` measured exactly for placement `truth`, with isotropic noise.
    fn fit(
        truth: (Mat3, Vec3),
        source: (Mat3, Vec3),
        target: (Mat3, Vec3),
        index: usize,
    ) -> (CrossMapFit, PlanarFit) {
        let target_back = invert((&target.0, &target.1));
        let truth_back = invert((&truth.0, &truth.1));
        // measured = target⁻¹ * truth⁻¹ * source
        let through = compose(
            (&target_back.0, &target_back.1),
            (&truth_back.0, &truth_back.1),
        );
        let measured = compose((&through.0, &through.1), (&source.0, &source.1));
        let noise = Noise::isotropic(0.01 * 0.01).unwrap();
        let fit = CrossMapFit {
            source: index,
            target: 0,
            rotation: measured.0,
            translation: measured.1,
            noise,
            fit_noise: noise,
            likelihood_ratio: 5.0,
            confidence: 1.0 - (-5.0f64).exp(),
        };
        let planar = PlanarFit::new(&fit, (&source.0, &source.1), (&target.0, &target.1));
        (fit, planar)
    }

    /// Two exact fits of one placement agree; a fit implying a placement 2 m off does not.
    #[test]
    fn fits_of_one_placement_agree_and_a_shifted_one_does_not() {
        let truth = (mat3::rot_z(0.7), [5.0, -3.0, 0.2]);
        let a = fit(
            truth,
            (mat3::rot_z(0.1), [0.0, 0.0, 0.0]),
            (mat3::rot_z(-0.6), [-4.0, 2.0, 0.0]),
            0,
        );
        let b = fit(
            truth,
            (mat3::rot_z(2.0), [20.0, 4.0, 0.0]),
            (mat3::rot_z(1.2), [10.0, 11.0, 0.0]),
            50,
        );
        let implied = implied_placement(
            (&mat3::rot_z(0.1), &[0.0; 3]),
            (&a.0.rotation, &a.0.translation),
            (&mat3::rot_z(-0.6), &[-4.0, 2.0, 0.0]),
        );
        assert!(mat3::norm(&mat3::sub(&implied.1, &truth.1)) < 1e-9);
        let drift = (1e-6, [[1e-4, 0.0, 0.0], [0.0, 1e-4, 0.0], [0.0, 0.0, 1e-4]]);
        assert!(agree(&a.1, &b.1, &drift, 0.95));
        let shifted = (truth.0, [7.0, -3.0, 0.2]);
        let c = fit(
            shifted,
            (mat3::rot_z(2.0), [20.0, 4.0, 0.0]),
            (mat3::rot_z(1.2), [10.0, 11.0, 0.0]),
            50,
        );
        assert!(!agree(&a.1, &c.1, &drift, 0.95));
    }
}

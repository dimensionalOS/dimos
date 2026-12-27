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
        let fit_covariance = &fit.fit_noise.covariance;
        let pick = [2, 3, 4];
        PlanarFit {
            source: fit.source,
            source_xy: [source.1[0], source.1[1]],
            premap_xy: [in_premap.1[0], in_premap.1[1]],
            placement_yaw: yaw_of(&placement.0),
            target_yaw: yaw_of(target.0),
            covariance: std::array::from_fn(|i| {
                std::array::from_fn(|j| fit_covariance[pick[i]][pick[j]])
            }),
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

/// Whether `f`'s placement puts `g`'s premap point on `g`'s live source with matching yaw, chi-square on both fits plus the live `drift`.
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

/// A live tag sighting whose id the premap placed: the tag's live map position and the premap's, each with its xy covariance.
#[derive(Clone, Copy, Debug)]
pub struct TagMatch {
    pub source: usize,
    pub id: u64,
    pub live: Vec3,
    pub live_covariance: [[f64; 2]; 2],
    pub premap: Vec3,
    pub premap_covariance: [[f64; 2]; 2],
    /// The chance the sighting is wrong (1 - its inlier probability).
    pub wrong: f64,
}

/// A placement under test: premap point `anchor` sits at live point `at`, turned by `yaw`; covariance of (yaw, at x, at y).
#[derive(Clone, Copy, Debug)]
pub struct Hypothesis {
    pub yaw: f64,
    pub anchor: [f64; 2],
    pub at: [f64; 2],
    pub covariance: Mat3,
    /// The live keyframe the live point is on (the odometry between it and another item's adds to their disagreement).
    pub source: usize,
}

pub type Mat2 = [[f64; 2]; 2];

fn add2(a: &Mat2, b: &Mat2) -> Mat2 {
    std::array::from_fn(|i| std::array::from_fn(|j| a[i][j] + b[i][j]))
}

/// R Σ Rᵀ for the 2x2 rotation by `yaw`.
fn turned(yaw: f64, covariance: &Mat2) -> Mat2 {
    let rotation = turn_matrix(yaw);
    let rotated = mat2_mul(&rotation, covariance);
    std::array::from_fn(|i| {
        std::array::from_fn(|j| rotated[i][0] * rotation[j][0] + rotated[i][1] * rotation[j][1])
    })
}

/// The xy block of a 3x3 covariance.
pub fn xy_block(covariance: &Mat3) -> Mat2 {
    [
        [covariance[0][0], covariance[0][1]],
        [covariance[1][0], covariance[1][1]],
    ]
}

impl Hypothesis {
    /// The placement a fit implies, at its own point (its live source; the fit's noise on the premap side).
    pub fn of_fit(fit: &PlanarFit) -> Hypothesis {
        // as `mahalanobis_squared`'s f-part at its own point: yaw row [-1, 0, 0], point [0, -R_P R_T]
        let through = mat2_mul(
            &turn_matrix(fit.placement_yaw),
            &turn_matrix(fit.target_yaw),
        );
        let jacobian: [[f64; 3]; 3] = [
            [-1.0, 0.0, 0.0],
            [0.0, -through[0][0], -through[0][1]],
            [0.0, -through[1][0], -through[1][1]],
        ];
        Hypothesis {
            yaw: fit.placement_yaw,
            anchor: fit.premap_xy,
            at: fit.source_xy,
            covariance: sandwich(&jacobian, &fit.covariance),
            source: fit.source,
        }
    }
    /// The placement two tags of different ids imply (yaw from the line between them), at the first; None if they coincide.
    pub fn of_tags(a: &TagMatch, b: &TagMatch, drift: &(f64, Mat3)) -> Option<Hypothesis> {
        let live = [b.live[0] - a.live[0], b.live[1] - a.live[1]];
        let premap = [b.premap[0] - a.premap[0], b.premap[1] - a.premap[1]];
        let (live_length, premap_length) = (
            live[0] * live[0] + live[1] * live[1],
            premap[0] * premap[0] + premap[1] * premap[1],
        );
        if !(live_length > 0.0 && premap_length > 0.0) {
            return None;
        }
        let yaw = live[1].atan2(live[0]) - premap[1].atan2(premap[0]);
        // the angle of v moves by (v x dv) / |v|²: gradients of the yaw in each point
        let live_gradient = [-live[1] / live_length, live[0] / live_length];
        let premap_gradient = [-premap[1] / premap_length, premap[0] / premap_length];
        let quadratic = |g: &[f64; 2], c: &Mat2| {
            g[0] * (c[0][0] * g[0] + c[0][1] * g[1]) + g[1] * (c[1][0] * g[0] + c[1][1] * g[1])
        };
        let live_spread = add2(
            &add2(&a.live_covariance, &b.live_covariance),
            &xy_block(&drift.1),
        );
        let premap_spread = add2(&a.premap_covariance, &b.premap_covariance);
        let yaw_variance =
            quadratic(&live_gradient, &live_spread) + quadratic(&premap_gradient, &premap_spread);
        // the point: a's live position minus R times a's premap position's error; its covariance and cross with the yaw
        let premap_turned = turned(yaw, &a.premap_covariance);
        let point = add2(&a.live_covariance, &premap_turned);
        let yaw_rotation = turn_matrix(yaw);
        // d yaw / d a.live = -live_gradient, d yaw / d a.premap = +premap_gradient; d point / d a.live = I, / d a.premap = -R
        let cross: [f64; 2] = std::array::from_fn(|i| {
            -(live_gradient[0] * a.live_covariance[0][i]
                + live_gradient[1] * a.live_covariance[1][i])
                - (0..2)
                    .map(|k| {
                        (premap_gradient[0] * a.premap_covariance[0][k]
                            + premap_gradient[1] * a.premap_covariance[1][k])
                            * yaw_rotation[i][k]
                    })
                    .sum::<f64>()
        });
        Some(Hypothesis {
            yaw,
            anchor: [a.premap[0], a.premap[1]],
            at: [a.live[0], a.live[1]],
            covariance: [
                [yaw_variance, cross[0], cross[1]],
                [cross[0], point[0][0], point[0][1]],
                [cross[1], point[1][0], point[1][1]],
            ],
            source: a.source,
        })
    }
    /// Where it puts premap point `p`, and the Jacobian of that over (yaw, at).
    fn place(&self, p: [f64; 2]) -> ([f64; 2], [[f64; 3]; 2]) {
        let moved = turn(self.yaw, [p[0] - self.anchor[0], p[1] - self.anchor[1]]);
        (
            [self.at[0] + moved[0], self.at[1] + moved[1]],
            [[-moved[1], 1.0, 0.0], [moved[0], 0.0, 1.0]],
        )
    }
    /// The covariance (xy, m²) of where it puts premap point `p`.
    pub fn position_covariance_at(&self, p: [f64; 2]) -> Mat2 {
        let (_, jacobian) = self.place(p);
        std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                (0..3)
                    .map(|a| {
                        (0..3)
                            .map(|b| jacobian[i][a] * self.covariance[a][b] * jacobian[j][b])
                            .sum::<f64>()
                    })
                    .sum()
            })
        })
    }
    /// The squared Mahalanobis length of a tag's disagreement (its premap position placed vs its live one), 2 dof.
    pub fn tag_squared(&self, tag: &TagMatch, drift: &(f64, Mat3)) -> f64 {
        let (placed, jacobian) = self.place([tag.premap[0], tag.premap[1]]);
        let difference = [placed[0] - tag.live[0], placed[1] - tag.live[1]];
        let mut covariance: Mat2 = std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                (0..3)
                    .map(|a| {
                        (0..3)
                            .map(|b| jacobian[i][a] * self.covariance[a][b] * jacobian[j][b])
                            .sum::<f64>()
                    })
                    .sum()
            })
        });
        covariance = add2(
            &add2(&covariance, &turned(self.yaw, &tag.premap_covariance)),
            &add2(&tag.live_covariance, &xy_block(&drift.1)),
        );
        let determinant = covariance[0][0] * covariance[1][1] - covariance[0][1] * covariance[1][0];
        if determinant.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
            return f64::INFINITY;
        }
        (covariance[1][1] * difference[0] * difference[0]
            - (covariance[0][1] + covariance[1][0]) * difference[0] * difference[1]
            + covariance[0][0] * difference[1] * difference[1])
            / determinant
    }
    /// The squared Mahalanobis length of a fit's disagreement (yaw, its premap point placed vs its live source), 3 dof.
    pub fn fit_squared(&self, fit: &PlanarFit, drift: &(f64, Mat3)) -> f64 {
        let (placed, jacobian) = self.place(fit.premap_xy);
        let yaw = (self.yaw - fit.placement_yaw + std::f64::consts::PI)
            .rem_euclid(std::f64::consts::TAU)
            - std::f64::consts::PI;
        let difference = [
            yaw,
            placed[0] - fit.source_xy[0],
            placed[1] - fit.source_xy[1],
        ];
        let own = Hypothesis::of_fit(fit).covariance;
        let hypothesis: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], jacobian[0], jacobian[1]];
        let mut covariance = sandwich(&hypothesis, &self.covariance);
        for i in 0..3 {
            for j in 0..3 {
                covariance[i][j] += own[i][j];
            }
        }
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
    /// map <- premap as rotation about z and translation, the height from `z_offset` (live minus premap height).
    pub fn placement(&self, z_offset: f64) -> (Mat3, Vec3) {
        let moved = turn(self.yaw, self.anchor);
        (
            mat3::rot_z(self.yaw),
            [self.at[0] - moved[0], self.at[1] - moved[1], z_offset],
        )
    }
}

/// The sd (m) along a 2x2 covariance's weakest direction.
pub fn weakest_sd(covariance: &Mat2) -> f64 {
    let half_trace = (covariance[0][0] + covariance[1][1]) / 2.0;
    let gap = (((covariance[0][0] - covariance[1][1]) / 2.0).powi(2)
        + covariance[0][1] * covariance[1][0])
        .max(0.0)
        .sqrt();
    (half_trace + gap).max(0.0).sqrt()
}

/// The placement (live = R(yaw) premap + t) fitting every agreeing fit and tag at once: weighted Gauss-Newton from `seed`.
pub fn joint_placement(
    seed: &Hypothesis,
    fits: &[PlanarFit],
    tags: &[TagMatch],
) -> (f64, [f64; 2]) {
    let moved = turn(seed.yaw, seed.anchor);
    let (mut yaw, mut t) = (seed.yaw, [seed.at[0] - moved[0], seed.at[1] - moved[1]]);
    let weights: Vec<Option<Mat3>> = fits
        .iter()
        .map(|f| mat3::inverse(&Hypothesis::of_fit(f).covariance))
        .collect();
    let mut last_step = f64::INFINITY;
    loop {
        // normal equations over (yaw, tx, ty)
        let mut normal = [[0.0; 3]; 3];
        let mut gradient = [0.0; 3];
        let mut add = |jacobian: &[[f64; 3]], residual: &[f64], weight: &[Vec<f64>]| {
            let n = residual.len();
            for a in 0..3 {
                for i in 0..n {
                    for k in 0..n {
                        let w = jacobian[i][a] * weight[i][k];
                        gradient[a] += w * residual[k];
                        for b in 0..3 {
                            normal[a][b] += w * jacobian[k][b];
                        }
                    }
                }
            }
        };
        for (fit, weight) in fits.iter().zip(&weights) {
            let Some(weight) = weight else { continue };
            let placed = turn(yaw, fit.premap_xy);
            let residual = [
                (yaw - fit.placement_yaw + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
                    - std::f64::consts::PI,
                placed[0] + t[0] - fit.source_xy[0],
                placed[1] + t[1] - fit.source_xy[1],
            ];
            let jacobian = [
                [1.0, 0.0, 0.0],
                [-placed[1], 1.0, 0.0],
                [placed[0], 0.0, 1.0],
            ];
            add(
                &jacobian,
                &residual,
                &weight.iter().map(|row| row.to_vec()).collect::<Vec<_>>(),
            );
        }
        for tag in tags {
            let placed = turn(yaw, [tag.premap[0], tag.premap[1]]);
            let covariance = add2(&tag.live_covariance, &turned(yaw, &tag.premap_covariance));
            let determinant =
                covariance[0][0] * covariance[1][1] - covariance[0][1] * covariance[1][0];
            if determinant.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
                continue;
            }
            let weight = vec![
                vec![
                    covariance[1][1] / determinant,
                    -covariance[0][1] / determinant,
                ],
                vec![
                    -covariance[1][0] / determinant,
                    covariance[0][0] / determinant,
                ],
            ];
            let residual = [
                placed[0] + t[0] - tag.live[0],
                placed[1] + t[1] - tag.live[1],
            ];
            let jacobian = [[-placed[1], 1.0, 0.0], [placed[0], 0.0, 1.0]];
            add(&jacobian, &residual, &weight);
        }
        let Some(inverse) = mat3::inverse(&normal) else {
            return (yaw, t);
        };
        let step = mat3::mat_vec(&inverse, &gradient);
        // converged once a step no longer shrinks (Gauss-Newton on this nearly linear problem shrinks it to rounding)
        let size = step.iter().map(|s| s * s).sum::<f64>();
        if size.partial_cmp(&last_step) != Some(std::cmp::Ordering::Less) {
            return (yaw, t);
        }
        last_step = size;
        (yaw, t) = (yaw - step[0], [t[0] - step[1], t[1] - step[2]]);
    }
}

/// J Σ Jᵀ for 3x3 matrices.
fn sandwich(jacobian: &[[f64; 3]; 3], covariance: &Mat3) -> Mat3 {
    std::array::from_fn(|a| {
        std::array::from_fn(|b| {
            (0..3)
                .map(|i| {
                    (0..3)
                        .map(|j| jacobian[a][i] * covariance[i][j] * jacobian[b][j])
                        .sum::<f64>()
                })
                .sum()
        })
    })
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

    /// Two tags of different ids give the true placement; a third agrees, one 2 m off does not.
    #[test]
    fn two_tags_give_the_placement_and_judge_a_third() {
        let (rotation, translation) = (mat3::rot_z(0.7), [5.0, -3.0, 0.2]);
        let tag = |id: u64, premap: Vec3, offset: f64| {
            let live = mat3::add(&mat3::mat_vec(&rotation, &premap), &translation);
            TagMatch {
                source: id as usize,
                id,
                live: [live[0] + offset, live[1], live[2]],
                live_covariance: [[0.05f64.powi(2), 0.0], [0.0, 0.05f64.powi(2)]],
                premap,
                premap_covariance: [[0.05f64.powi(2), 0.0], [0.0, 0.05f64.powi(2)]],
                wrong: 1e-4,
            }
        };
        let drift = (1e-6, [[1e-4, 0.0, 0.0], [0.0, 1e-4, 0.0], [0.0, 0.0, 1e-4]]);
        let (a, b) = (tag(1, [0.0, 0.0, 1.0], 0.0), tag(2, [20.0, 5.0, 1.0], 0.0));
        let hypothesis = Hypothesis::of_tags(&a, &b, &drift).unwrap();
        let (placed_rotation, placed_translation) = hypothesis.placement(0.2);
        assert!(mat3::norm(&mat3::sub(&placed_translation, &translation)) < 1e-9);
        assert!(mat3::angular_distance(&placed_rotation, &rotation) < 1e-9);
        let cutoff = crate::solve::landmarks::chi2_inverse(0.95, 2);
        assert!(hypothesis.tag_squared(&tag(3, [8.0, -12.0, 1.0], 0.0), &drift) <= cutoff);
        assert!(hypothesis.tag_squared(&tag(3, [8.0, -12.0, 1.0], 2.0), &drift) > cutoff);
    }
}

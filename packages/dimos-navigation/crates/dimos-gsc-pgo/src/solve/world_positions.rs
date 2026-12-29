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

//! Absolute position priors (GPS, motion capture, ...): each world frame its own map -> frame alignment, in the solve.

use crate::mat3::{self, Mat3, Vec3};
use crate::solve::{solve_core, Edge, LandmarkSighting, Solution, SolveConfig, Unary};

/// A sensor's position (m) in world frame `frame` (one id per coordinate system), mounted at `lever` on `keyframe`; cov m².
#[derive(Clone, Copy, Debug)]
pub struct PositionPrior {
    pub keyframe: usize,
    pub frame: u32,
    pub lever: Vec3,
    pub world: Vec3,
    pub covariance: Mat3,
}

/// `solve` plus GNC-weighted position priors; other frames align to the most-observed one's solve (two-stage).
#[allow(clippy::too_many_arguments)]
pub fn solve_with_priors(
    rotations: &[Mat3],
    positions: &[Vec3],
    free: &[bool],
    odometry: &[Edge],
    closures: &[Edge],
    priors: &[PositionPrior],
    sightings: &[LandmarkSighting],
    config: &SolveConfig,
) -> Solution {
    let mut solution = solve_core(
        rotations,
        positions,
        free,
        odometry,
        closures,
        &[],
        sightings,
        config,
    );
    let mut frames: Vec<u32> = priors.iter().map(|prior| prior.frame).collect();
    frames.sort_unstable();
    frames.dedup();
    let of = |frame: u32| -> Vec<usize> {
        (0..priors.len())
            .filter(|&index| priors[index].frame == frame)
            .collect()
    };
    // the sensors' positions in a solution, so a mount offset from the body origin is fitted where it was measured
    let fit = |solution: &Solution, ids: &[usize]| {
        let chosen: Vec<PositionPrior> = ids.iter().map(|&index| priors[index]).collect();
        let sensors: Vec<Vec3> = chosen
            .iter()
            .map(|prior| {
                mat3::add(
                    &solution.positions[prior.keyframe],
                    &mat3::mat_vec(&solution.rotations[prior.keyframe], &prior.lever),
                )
            })
            .collect();
        align_priors(&sensors, &chosen, config.yaw_min_spread_over_noise)
    };
    // map -> frame, for every frame its priors make observable
    let first: Vec<(u32, (f64, Vec3))> = frames
        .iter()
        .filter_map(|&frame| Some((frame, fit(&solution, &of(frame))?)))
        .collect();
    let Some(&(primary, (yaw, translation))) =
        first.iter().max_by_key(|(frame, _)| of(*frame).len())
    else {
        solution.prior_weights = vec![0.0; priors.len()];
        return solution;
    };
    let turn = mat3::rot_z(yaw);
    let world_rotations: Vec<Mat3> = solution
        .rotations
        .iter()
        .map(|rotation| mat3::mat_mul(&turn, rotation))
        .collect();
    let world_positions: Vec<Vec3> = solution
        .positions
        .iter()
        .map(|position| mat3::add(&mat3::mat_vec(&turn, position), &translation))
        .collect();
    // primary -> frame for the others: compose the first fits
    let mut relative: Vec<(u32, (f64, Vec3))> = first
        .iter()
        .filter(|(frame, _)| *frame != primary)
        .map(|&(frame, (frame_yaw, frame_translation))| {
            let relative_yaw = frame_yaw - yaw;
            (
                frame,
                (
                    relative_yaw,
                    mat3::sub(
                        &frame_translation,
                        &mat3::mat_vec(&mat3::rot_z(relative_yaw), &translation),
                    ),
                ),
            )
        })
        .collect();
    let all_free = vec![true; free.len()];
    // the priors of the frames in `frames` as unary factors in the primary frame (others through their alignment)
    let unary_of = |frames: &dyn Fn(u32) -> bool,
                    relative: &[(u32, (f64, Vec3))]|
     -> (Vec<usize>, Vec<Unary>) {
        let mut used = Vec::new();
        let mut unary = Vec::new();
        for (index, prior) in priors.iter().enumerate() {
            if !frames(prior.frame) {
                continue;
            }
            let (position, covariance) = if prior.frame == primary {
                (prior.world, prior.covariance)
            } else if let Some((_, (relative_yaw, relative_translation))) =
                relative.iter().find(|(frame, _)| *frame == prior.frame)
            {
                let back = mat3::rot_z(-relative_yaw);
                (
                    mat3::mat_vec(&back, &mat3::sub(&prior.world, relative_translation)),
                    mat3::mat_mul(
                        &back,
                        &mat3::mat_mul(&prior.covariance, &mat3::transpose(&back)),
                    ),
                )
            } else {
                continue;
            };
            used.push(index);
            unary.push(Unary {
                keyframe: prior.keyframe,
                lever: prior.lever,
                position,
                information: if config.planar {
                    horizontal_information(&covariance)
                } else {
                    mat3::inverse(&covariance).unwrap_or([[0.0; 3]; 3])
                },
            });
        }
        (used, unary)
    };
    let mut weights = vec![0.0; priors.len()];
    // stage 1: primary alone, then refit the other alignments to it so their tighter priors can't hold a wrong first guess
    let (used, unary) = unary_of(&|frame| frame == primary, &relative);
    let primary_only = solve_core(
        &world_rotations,
        &world_positions,
        &all_free,
        odometry,
        closures,
        &unary,
        sightings,
        config,
    );
    for (&index, &weight) in used.iter().zip(&primary_only.prior_weights) {
        weights[index] = weight;
    }
    for (frame, alignment) in relative.iter_mut() {
        let ids = of(*frame);
        if let Some(refit) = fit(&primary_only, &ids) {
            *alignment = refit;
        }
    }
    // stage 2: every frame together
    let (used, unary) = unary_of(&|_| true, &relative);
    let world = solve_core(
        &primary_only.rotations,
        &primary_only.positions,
        &all_free,
        odometry,
        closures,
        &unary,
        sightings,
        config,
    );
    for (&index, &weight) in used.iter().zip(&world.prior_weights) {
        weights[index] = weight;
    }
    // map -> primary: keyframe 0's map pose onto its solved pose, kept a pure yaw (the frames are gravity-aligned)
    let turned = mat3::mat_mul(&world.rotations[0], &mat3::transpose(&rotations[0]));
    let align_rotation = mat3::rot_z(turned[1][0].atan2(turned[0][0]));
    let align_translation = mat3::sub(
        &world.positions[0],
        &mat3::mat_vec(&align_rotation, &positions[0]),
    );
    let back = mat3::transpose(&align_rotation);
    let mut solution = world;
    solution.rotations = solution
        .rotations
        .iter()
        .map(|rotation| mat3::mat_mul(&back, rotation))
        .collect();
    solution.positions = solution
        .positions
        .iter()
        .map(|position| mat3::mat_vec(&back, &mat3::sub(position, &align_translation)))
        .collect();
    solution.landmarks = solution
        .landmarks
        .iter()
        .map(|position| mat3::mat_vec(&back, &mat3::sub(position, &align_translation)))
        .collect();
    solution.landmark_rotations = solution
        .landmark_rotations
        .iter()
        .map(|rotation| mat3::mat_mul(&back, rotation))
        .collect();
    // the uncertainty turns with the poses: primary-frame axes to map axes
    solution.relative_position_covariance = solution
        .relative_position_covariance
        .iter()
        .map(|covariance| mat3::mat_mul(&mat3::mat_mul(&back, covariance), &align_rotation))
        .collect();
    let primary_yaw = align_rotation[1][0].atan2(align_rotation[0][0]);
    solution.world_alignment = std::iter::once((primary, primary_yaw, align_translation))
        .chain(
            relative
                .iter()
                .map(|&(frame, (relative_yaw, relative_translation))| {
                    // map -> frame = (primary -> frame) after (map -> primary)
                    (
                        frame,
                        primary_yaw + relative_yaw,
                        mat3::add(
                            &mat3::mat_vec(&mat3::rot_z(relative_yaw), &align_translation),
                            &relative_translation,
                        ),
                    )
                }),
        )
        .collect();
    solution.prior_weights = weights;
    solution
}

/// A planar solve's prior information: the inverse of the x-y block, nothing on z (the map is level, its height free).
fn horizontal_information(covariance: &Mat3) -> Mat3 {
    let [[x_variance, xy_covariance, _], [yx_covariance, y_variance, _], _] = *covariance;
    let determinant = x_variance * y_variance - xy_covariance * yx_covariance;
    // the negated comparison rejects NaN too
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    if !(determinant > 0.0) {
        return [[0.0; 3]; 3];
    }
    [
        [y_variance / determinant, -xy_covariance / determinant, 0.0],
        [-yx_covariance / determinant, x_variance / determinant, 0.0],
        [0.0, 0.0, 0.0],
    ]
}

/// Weighted yaw + translation putting `points` on the priors' world positions; None while spread sd <= `min_spread_over_noise` x noise sd.
pub(crate) fn align_priors(
    points: &[Vec3],
    priors: &[PositionPrior],
    min_spread_over_noise: f64,
) -> Option<(f64, Vec3)> {
    let used: Vec<(Vec3, &PositionPrior, f64)> = priors
        .iter()
        .zip(points)
        .map(|(prior, &point)| {
            (
                point,
                prior,
                2.0 / (prior.covariance[0][0] + prior.covariance[1][1]).max(f64::EPSILON),
            )
        })
        .collect();
    if used.len() < 2 {
        return None;
    }
    let total: f64 = used.iter().map(|(_, _, weight)| weight).sum();
    let mean = |selector: &dyn Fn(&Vec3, &PositionPrior) -> Vec3| {
        used.iter()
            .fold([0.0; 3], |running_mean, (point, prior, weight)| {
                let sample = selector(point, prior);
                [
                    running_mean[0] + weight * sample[0] / total,
                    running_mean[1] + weight * sample[1] / total,
                    running_mean[2] + weight * sample[2] / total,
                ]
            })
    };
    let map_mean = mean(&|point, _| *point);
    let world_mean = mean(&|_, prior| prior.world);
    let (mut sxx, mut sxy, mut spread, mut noise) = (0.0, 0.0, 0.0, 0.0);
    for (point, prior, weight) in &used {
        let map_offset = mat3::sub(point, &map_mean);
        let world_offset = mat3::sub(&prior.world, &world_mean);
        sxx += weight * (map_offset[0] * world_offset[0] + map_offset[1] * world_offset[1]);
        sxy += weight * (map_offset[0] * world_offset[1] - map_offset[1] * world_offset[0]);
        spread += weight * (world_offset[0] * world_offset[0] + world_offset[1] * world_offset[1])
            / total;
        noise += weight * (prior.covariance[0][0] + prior.covariance[1][1]) / total;
    }
    // squared ratio, as spread and noise are variances
    if spread <= min_spread_over_noise * min_spread_over_noise * noise {
        return None;
    }
    let yaw = sxy.atan2(sxx);
    let rotated = mat3::mat_vec(&mat3::rot_z(yaw), &map_mean);
    Some((yaw, mat3::sub(&world_mean, &rotated)))
}

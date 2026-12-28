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

//! The solve's state and its residuals: edge residuals, their linearization, the whitened cost, and SO(3) exp/log.

use crate::mat3::{self, Mat3, Vec3};
use crate::solve::edges::Edge;
use crate::solve::gnc::{unary_whitened, Unary};
use crate::solve::landmarks::Sighting;

#[derive(Clone)]
pub(crate) struct State {
    pub(crate) rotation: Vec<Mat3>,
    pub(crate) position: Vec<Vec3>,
    pub(crate) landmark: Vec<Vec3>,
    pub(crate) landmark_rotation: Vec<Mat3>,
}

impl State {
    /// Keyframe `keyframe` moved by `delta`: rotation about its own axes by delta[0..3], position by delta[3..6].
    pub(crate) fn retract(&self, keyframe: usize, delta: &[f64]) -> (Mat3, Vec3) {
        let rotation = mat3::mat_mul(
            &self.rotation[keyframe],
            &exp([delta[0], delta[1], delta[2]]),
        );
        (
            rotation,
            mat3::add(&self.position[keyframe], &[delta[3], delta[4], delta[5]]),
        )
    }
}

/// [rotation error (axis-angle), translation error] of an edge between two poses.
pub fn edge_residual(edge: &Edge, from: (&Mat3, &Vec3), to: (&Mat3, &Vec3)) -> [f64; 6] {
    let predicted = mat3::mat_mul(from.0, &edge.rotation);
    let rotation = log(&mat3::mat_mul(&mat3::transpose(&predicted), to.0));
    let local = mat3::mat_vec(&mat3::transpose(from.0), &mat3::sub(to.1, from.1));
    let translation = mat3::sub(&local, &edge.translation);
    [
        rotation[0],
        rotation[1],
        rotation[2],
        translation[0],
        translation[1],
        translation[2],
    ]
}

pub(crate) fn whitened_squared(edge: &Edge, state: &State) -> f64 {
    let residual = edge_residual(
        edge,
        (&state.rotation[edge.from], &state.position[edge.from]),
        (&state.rotation[edge.to], &state.position[edge.to]),
    );
    edge.whitened_square(&residual)
}

/// An edge's residual and Jacobians at its two ends (rotation about each keyframe's own axes, then world position).
pub(crate) type Linearized = ([f64; 6], [[f64; 6]; 6], [[f64; 6]; 6]);
/// A kept closure's index with its residual and Jacobians (whitened when correlated) and their divisors (`Edge::whitened`).
pub(crate) type ClosureLinearized = (usize, [f64; 6], [[f64; 6]; 6], [[f64; 6]; 6], [f64; 6]);

pub(crate) fn linearize(edge: &Edge, state: &State) -> Linearized {
    linearize_between(
        edge,
        (&state.rotation[edge.from], &state.position[edge.from]),
        (&state.rotation[edge.to], &state.position[edge.to]),
    )
}

/// `linearize` between two given poses.
pub(crate) fn linearize_between(
    edge: &Edge,
    (ri, pi): (&Mat3, &Vec3),
    (rj, pj): (&Mat3, &Vec3),
) -> ([f64; 6], [[f64; 6]; 6], [[f64; 6]; 6]) {
    let residual = edge_residual(edge, (ri, pi), (rj, pj));
    let ri_t = mat3::transpose(ri);
    let local = mat3::mat_vec(&ri_t, &mat3::sub(pj, pi));
    // phi = Log(E), E = (Ri Rm)^T Rj; d phi ≈ (I + [phi]x / 2)(d theta_j - E^T Rm^T d theta_i)
    let phi = [residual[0], residual[1], residual[2]];
    let mut jr_inv = mat3::skew(&phi);
    for row in jr_inv.iter_mut() {
        for entry in row.iter_mut() {
            *entry *= 0.5;
        }
    }
    for (diagonal, row) in jr_inv.iter_mut().enumerate() {
        row[diagonal] += 1.0;
    }
    let error = mat3::mat_mul(&mat3::transpose(&mat3::mat_mul(ri, &edge.rotation)), rj);
    let back = mat3::mat_mul(
        &jr_inv,
        &mat3::mat_mul(&mat3::transpose(&error), &mat3::transpose(&edge.rotation)),
    );
    let skew_local = mat3::skew(&local);
    let (mut jf, mut jt) = ([[0.0; 6]; 6], [[0.0; 6]; 6]);
    for row in 0..3 {
        for column in 0..3 {
            jf[row][column] = -back[row][column];
            jt[row][column] = jr_inv[row][column];
            // translation error Ri^T (pj - pi) - t: d/d theta_i = [Ri^T (pj - pi)]x, d/d pi = -Ri^T, d/d pj = Ri^T
            jf[3 + row][column] = skew_local[row][column];
            jf[3 + row][3 + column] = -ri_t[row][column];
            jt[3 + row][3 + column] = ri_t[row][column];
        }
    }
    (residual, jf, jt)
}

/// `cost`, split as [odometry, closures, priors and sightings].
#[allow(clippy::too_many_arguments)]
pub(crate) fn cost_parts(
    state: &State,
    odometry: &[Edge],
    closures: &[Edge],
    closure_weights: &[f64],
    unary: &[Unary],
    unary_weights: &[f64],
    sightings: &[Sighting],
    sighting_weights: &[f64],
) -> [f64; 3] {
    [
        cost(state, odometry, &[], &[], &[], &[], &[], &[]),
        cost(state, &[], closures, closure_weights, &[], &[], &[], &[]),
        cost(
            state,
            &[],
            &[],
            &[],
            unary,
            unary_weights,
            sightings,
            sighting_weights,
        ),
    ]
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn cost(
    state: &State,
    odometry: &[Edge],
    closures: &[Edge],
    closure_weights: &[f64],
    unary: &[Unary],
    unary_weights: &[f64],
    sightings: &[Sighting],
    sighting_weights: &[f64],
) -> f64 {
    sightings
        .iter()
        .zip(sighting_weights)
        .map(|(sighting, weight)| weight * sighting.whitened(state))
        .sum::<f64>()
        + unary
            .iter()
            .zip(unary_weights)
            .map(|(factor, weight)| weight * unary_whitened(factor, state))
            .sum::<f64>()
        + odometry
            .iter()
            .map(|edge| whitened_squared(edge, state))
            .sum::<f64>()
        + closures
            .iter()
            .zip(closure_weights)
            .map(|(edge, weight)| weight * whitened_squared(edge, state))
            .sum::<f64>()
}

/// Rotation by the axis-angle vector `axis_angle` (Rodrigues).
pub(crate) fn exp(axis_angle: Vec3) -> Mat3 {
    let angle = mat3::norm(&axis_angle);
    let skew = mat3::skew(&axis_angle);
    // the series (1, ½) once their next terms (angle²/6, angle²/24) are under f64's resolution
    let (sin_coefficient, cos_coefficient) = if angle * angle < f64::EPSILON {
        (1.0, 0.5)
    } else {
        (angle.sin() / angle, (1.0 - angle.cos()) / (angle * angle))
    };
    let skew_squared = mat3::mat_mul(&skew, &skew);
    let mut rotation = mat3::identity();
    for row in 0..3 {
        for column in 0..3 {
            rotation[row][column] +=
                sin_coefficient * skew[row][column] + cos_coefficient * skew_squared[row][column];
        }
    }
    rotation
}

/// Axis-angle of rotation `rotation`.
pub(crate) fn log(rotation: &Mat3) -> Vec3 {
    let angle = mat3::rotation_angle(rotation);
    let unnormalized_axis = [
        rotation[2][1] - rotation[1][2],
        rotation[0][2] - rotation[2][0],
        rotation[1][0] - rotation[0][1],
    ];
    // the series ½ once its next term (angle²/12) is under f64's resolution
    let scale = if angle * angle < f64::EPSILON {
        0.5
    } else {
        angle / (2.0 * angle.sin())
    };
    unnormalized_axis.map(|component| component * scale)
}

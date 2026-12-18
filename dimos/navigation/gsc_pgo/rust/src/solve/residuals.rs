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
    /// Keyframe `k` moved by `delta`: rotation about its own axes by delta[0..3], position by delta[3..6].
    pub(crate) fn retract(&self, k: usize, delta: &[f64]) -> (Mat3, Vec3) {
        let rotation = mat3::mat_mul(&self.rotation[k], &exp([delta[0], delta[1], delta[2]]));
        (
            rotation,
            mat3::add(&self.position[k], &[delta[3], delta[4], delta[5]]),
        )
    }
}

/// [rotation error (axis-angle), translation error] of an edge between two poses.
pub fn edge_residual(e: &Edge, from: (&Mat3, &Vec3), to: (&Mat3, &Vec3)) -> [f64; 6] {
    let predicted = mat3::mat_mul(from.0, &e.rotation);
    let rotation = log(&mat3::mat_mul(&mat3::transpose(&predicted), to.0));
    let local = mat3::mat_vec(&mat3::transpose(from.0), &mat3::sub(to.1, from.1));
    let translation = mat3::sub(&local, &e.translation);
    [
        rotation[0],
        rotation[1],
        rotation[2],
        translation[0],
        translation[1],
        translation[2],
    ]
}

pub(crate) fn whitened_squared(e: &Edge, state: &State) -> f64 {
    let r = edge_residual(
        e,
        (&state.rotation[e.from], &state.position[e.from]),
        (&state.rotation[e.to], &state.position[e.to]),
    );
    e.whitened_square(&r)
}

/// An edge's residual and Jacobians at its two ends (rotation about each keyframe's own axes, then world position).
pub(crate) type Linearized = ([f64; 6], [[f64; 6]; 6], [[f64; 6]; 6]);
/// A kept closure's index with its residual and Jacobians (whitened when correlated) and their divisors (`Edge::whitened`).
pub(crate) type ClosureLinearized = (usize, [f64; 6], [[f64; 6]; 6], [[f64; 6]; 6], [f64; 6]);

pub(crate) fn linearize(e: &Edge, state: &State) -> Linearized {
    linearize_between(
        e,
        (&state.rotation[e.from], &state.position[e.from]),
        (&state.rotation[e.to], &state.position[e.to]),
    )
}

/// `linearize` between two given poses.
pub(crate) fn linearize_between(
    e: &Edge,
    (ri, pi): (&Mat3, &Vec3),
    (rj, pj): (&Mat3, &Vec3),
) -> ([f64; 6], [[f64; 6]; 6], [[f64; 6]; 6]) {
    let residual = edge_residual(e, (ri, pi), (rj, pj));
    let ri_t = mat3::transpose(ri);
    let local = mat3::mat_vec(&ri_t, &mat3::sub(pj, pi));
    // phi = Log(E), E = (Ri Rm)^T Rj; d phi ≈ (I + [phi]x / 2)(d theta_j - E^T Rm^T d theta_i)
    let phi = [residual[0], residual[1], residual[2]];
    let mut jr_inv = mat3::skew(&phi);
    for row in jr_inv.iter_mut() {
        for v in row.iter_mut() {
            *v *= 0.5;
        }
    }
    for (d, row) in jr_inv.iter_mut().enumerate() {
        row[d] += 1.0;
    }
    let error = mat3::mat_mul(&mat3::transpose(&mat3::mat_mul(ri, &e.rotation)), rj);
    let back = mat3::mat_mul(
        &jr_inv,
        &mat3::mat_mul(&mat3::transpose(&error), &mat3::transpose(&e.rotation)),
    );
    let skew_local = mat3::skew(&local);
    let (mut jf, mut jt) = ([[0.0; 6]; 6], [[0.0; 6]; 6]);
    for r in 0..3 {
        for c in 0..3 {
            jf[r][c] = -back[r][c];
            jt[r][c] = jr_inv[r][c];
            // translation error Ri^T (pj - pi) - t: d/d theta_i = [Ri^T (pj - pi)]x, d/d pi = -Ri^T, d/d pj = Ri^T
            jf[3 + r][c] = skew_local[r][c];
            jf[3 + r][3 + c] = -ri_t[r][c];
            jt[3 + r][3 + c] = ri_t[r][c];
        }
    }
    (residual, jf, jt)
}

/// The solve's factors and their current GNC weights (odometry is always weight 1).
#[derive(Clone, Copy, Default)]
pub(crate) struct Factors<'a> {
    pub(crate) odometry: &'a [Edge],
    pub(crate) closures: &'a [Edge],
    pub(crate) closure_weights: &'a [f64],
    pub(crate) unary: &'a [Unary],
    pub(crate) unary_weights: &'a [f64],
    pub(crate) sightings: &'a [Sighting],
    pub(crate) sighting_weights: &'a [f64],
}

/// `cost`, split as [odometry, closures, priors and sightings].
pub(crate) fn cost_parts(state: &State, factors: &Factors) -> [f64; 3] {
    [
        cost(
            state,
            &Factors {
                odometry: factors.odometry,
                ..Factors::default()
            },
        ),
        cost(
            state,
            &Factors {
                closures: factors.closures,
                closure_weights: factors.closure_weights,
                ..Factors::default()
            },
        ),
        cost(
            state,
            &Factors {
                odometry: &[],
                closures: &[],
                closure_weights: &[],
                ..*factors
            },
        ),
    ]
}

pub(crate) fn cost(state: &State, factors: &Factors) -> f64 {
    let Factors {
        odometry,
        closures,
        closure_weights,
        unary,
        unary_weights,
        sightings,
        sighting_weights,
    } = *factors;
    sightings
        .iter()
        .zip(sighting_weights)
        .map(|(s, w)| w * s.whitened(state))
        .sum::<f64>()
        + unary
            .iter()
            .zip(unary_weights)
            .map(|(u, w)| w * unary_whitened(u, state))
            .sum::<f64>()
        + odometry
            .iter()
            .map(|e| whitened_squared(e, state))
            .sum::<f64>()
        + closures
            .iter()
            .zip(closure_weights)
            .map(|(e, w)| w * whitened_squared(e, state))
            .sum::<f64>()
}

/// Rotation by axis-angle `w` (Rodrigues).
pub(crate) fn exp(w: Vec3) -> Mat3 {
    let angle = mat3::norm(&w);
    let k = mat3::skew(&w);
    // the series (1, ½) once their next terms (angle²/6, angle²/24) are under f64's resolution
    let (a, b) = if angle * angle < f64::EPSILON {
        (1.0, 0.5)
    } else {
        (angle.sin() / angle, (1.0 - angle.cos()) / (angle * angle))
    };
    let k2 = mat3::mat_mul(&k, &k);
    let mut r = mat3::identity();
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] += a * k[i][j] + b * k2[i][j];
        }
    }
    r
}

/// Axis-angle of rotation `r`.
pub(crate) fn log(r: &Mat3) -> Vec3 {
    let angle = mat3::rotation_angle(r);
    let v = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
    // the series ½ once its next term (angle²/12) is under f64's resolution
    let scale = if angle * angle < f64::EPSILON {
        0.5
    } else {
        angle / (2.0 * angle.sin())
    };
    v.map(|x| x * scale)
}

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

//! A closure search's alignments as stored values, relative to the target so a stored fit survives graph moves.

use crate::closure_check::connection_fit::IcpResult;
use crate::mat3::{self, Mat3, Vec3};
use crate::solve::{blocks6, mat6_mul, transpose6, Mat6};

/// A store every closure search's alignments go through (`GscPgo::set_icp_cache`), keyed by (source, target, what).
pub trait AlignmentCache: Send + Sync {
    /// The stored value for `key`, else `compute()`.
    fn get_or(&self, key: String, compute: &mut dyn FnMut() -> Vec<f64>) -> Vec<f64>;
    /// Whether it records: an extension then runs every round, even after its verdict, so a replay finds them all.
    fn records(&self) -> bool;
}

/// Encoded world-frame correction <-> source pose relative to target (`forward`); cached fits then survive graph moves.
pub fn relative_icp(
    encoded: &mut [f64],
    source: (&Mat3, &Vec3),
    target: (&Mat3, &Vec3),
    forward: bool,
) {
    let rotation: Mat3 = std::array::from_fn(|i| std::array::from_fn(|j| encoded[1 + 3 * i + j]));
    let translation: Vec3 = [encoded[10], encoded[11], encoded[12]];
    let ((rs, ps), (rt, pt)) = (source, target);
    let back = mat3::transpose(rt);
    let (rotation, translation) = if forward {
        // R_rel = Rt^T R Rs, t_rel = Rt^T (R ps + t - pt)
        (
            mat3::mat_mul(&back, &mat3::mat_mul(&rotation, rs)),
            mat3::mat_vec(
                &back,
                &mat3::sub(&mat3::add(&mat3::mat_vec(&rotation, ps), &translation), pt),
            ),
        )
    } else {
        // R = Rt R_rel Rs^T, t = pt + Rt t_rel - R ps
        let r = mat3::mat_mul(&mat3::mat_mul(rt, &rotation), &mat3::transpose(rs));
        let t = mat3::sub(
            &mat3::add(pt, &mat3::mat_vec(rt, &translation)),
            &mat3::mat_vec(&r, ps),
        );
        (r, t)
    };
    for i in 0..3 {
        for j in 0..3 {
            encoded[1 + 3 * i + j] = rotation[i][j];
        }
        encoded[10 + i] = translation[i];
    }
    // the information is about a world-frame correction, so it is stored in the target's frame (I_target = M⁻ᵀ I_world M⁻¹)
    if let Some(values) = encoded.get_mut(INFORMATION_AT..INFORMATION_AT + 36) {
        let information: Mat6 = std::array::from_fn(|i| std::array::from_fn(|j| values[6 * i + j]));
        let to_world = world_from_target((rt, pt));
        let moved = if forward {
            mat6_mul(&mat6_mul(&transpose6(&to_world), &information), &to_world)
        } else {
            let to_target = target_from_world((rt, pt));
            mat6_mul(&mat6_mul(&transpose6(&to_target), &information), &to_target)
        };
        for (value, moved) in values.iter_mut().zip(moved.iter().flatten()) {
            *value = *moved;
        }
    }
}

/// A world correction's information as the closure edge residual's (`Edge` order): I_edge = K⁻ᵀ I K⁻¹ for the residual map K.
pub(crate) fn closure_information(
    information: &Mat6,
    target: (&Mat3, &Vec3),
    measurement: (&Mat3, &Vec3),
) -> Mat6 {
    let (rotation, translation) = measurement;
    let lever = mat3::mat_mul(&mat3::skew(translation), rotation);
    let target_from_residual = blocks6(rotation, &[[0.0; 3]; 3], &lever, &mat3::identity());
    let world_from_residual = mat6_mul(&world_from_target(target), &target_from_residual);
    mat6_mul(
        &mat6_mul(&transpose6(&world_from_residual), information),
        &world_from_residual,
    )
}

/// M⁻¹ = [[R, 0], [[p]x R, R]]: a correction (ω, τ) in `frame`'s coordinates as one in the world's.
pub(crate) fn world_from_target((rotation, position): (&Mat3, &Vec3)) -> Mat6 {
    let lever = mat3::mat_mul(&mat3::skew(position), rotation);
    blocks6(rotation, &[[0.0; 3]; 3], &lever, rotation)
}

/// M = [[Rᵀ, 0], [-Rᵀ [p]x, Rᵀ]]: a world correction (ω, τ) in `frame`'s coordinates.
pub(crate) fn target_from_world((rotation, position): (&Mat3, &Vec3)) -> Mat6 {
    let back = mat3::transpose(rotation);
    let lever = mat3::mat_mul(&back, &mat3::skew(position)).map(|row| row.map(|v| -v));
    blocks6(&back, &[[0.0; 3]; 3], &lever, &back)
}

/// An ICP result as cached: converged, rotation (row-major), translation, fitness, overlap.
pub fn encode_icp(icp: &IcpResult) -> Vec<f64> {
    let mut v = vec![icp.converged as u8 as f64];
    v.extend(icp.rotation.iter().flatten());
    v.extend(icp.translation);
    v.push(icp.fitness);
    v.push(icp.overlap);
    v
}

/// `encode_icp`'s length: converged, the 3x3 rotation, the translation, fitness and overlap.
const ICP_LEN: usize = 1 + std::mem::size_of::<Mat3>() / std::mem::size_of::<f64>() + 3 + 2;

/// Where `encode_icp_logged` puts the iterations, after `encode_icp`'s values.
const ITERATIONS_AT: usize = ICP_LEN;

/// Where `encode_icp_logged` puts the stop reason.
const STOP_AT: usize = ITERATIONS_AT + 1;

/// Where `encode_icp_logged` puts the target points.
const TARGET_POINTS_AT: usize = STOP_AT + 1;

/// Where `encode_icp_logged` puts the fit's information (36 values, row-major; NaN when there is none).
const INFORMATION_AT: usize = TARGET_POINTS_AT + 1;

/// Where `encode_icp_logged` puts the independent overlapping points (`IcpResult::independent`), after the information.
const INDEPENDENT_AT: usize = INFORMATION_AT + 36;

/// The length of `encode_icp_logged`'s encoding.
pub const ICP_LOGGED_LEN: usize = INDEPENDENT_AT + 1;

/// `encode_icp` followed by iterations, stop reason, target points, information and independent points (`decode_icp` reads either).
pub fn encode_icp_logged(icp: &IcpResult) -> Vec<f64> {
    let mut v = encode_icp(icp);
    v.push(icp.iterations as f64);
    v.push(icp.stop.code() as f64);
    v.push(icp.target_points as f64);
    match &icp.information {
        Some(information) => v.extend(information.iter().flatten()),
        None => v.extend([f64::NAN; 36]),
    }
    v.push(icp.independent as f64);
    v
}

pub fn decode_icp(v: &[f64]) -> IcpResult {
    IcpResult {
        converged: v[0] != 0.0,
        rotation: std::array::from_fn(|i| std::array::from_fn(|j| v[1 + 3 * i + j])),
        translation: [v[10], v[11], v[12]],
        fitness: v[13],
        overlap: v[14],
        target_points: v.get(TARGET_POINTS_AT).map_or(0, |&n| n as usize),
        independent: v.get(INDEPENDENT_AT).map_or(0, |&n| n as usize),
        // entries cached before the information was logged have none
        information: v
            .get(INFORMATION_AT..INFORMATION_AT + 36)
            .filter(|values| values.iter().all(|x| x.is_finite()))
            .map(|values| std::array::from_fn(|i| std::array::from_fn(|j| values[6 * i + j]))),
        // entries cached before these were logged read as 0 iterations, stop by `converged`
        iterations: v.get(ITERATIONS_AT).map_or(0, |&n| n as u32),
        stop: v.get(STOP_AT).map_or(
            if v[0] != 0.0 {
                crate::closure_check::connection_fit::IcpStop::Converged
            } else {
                crate::closure_check::connection_fit::IcpStop::Diverged
            },
            |&c| crate::closure_check::connection_fit::IcpStop::from_code(c as u8),
        ),
    }
}

#[cfg(test)]
mod relative_icp_tests {
    use super::relative_icp;
    use crate::mat3::{self, Mat3, Vec3};
    use crate::solve::Mat6;

    fn rot(axis: Vec3, angle: f64) -> Mat3 {
        let n = mat3::norm(&axis);
        let k = mat3::skew(&mat3::scale(&axis, 1.0 / n));
        let k2 = mat3::mat_mul(&k, &k);
        std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                (i == j) as u8 as f64 + angle.sin() * k[i][j] + (1.0 - angle.cos()) * k2[i][j]
            })
        })
    }

    /// A cached alignment read back after a rigid motion of both keyframes keeps the same relative pose.
    #[test]
    fn a_cached_alignment_keeps_its_relative_pose_under_a_moved_graph() {
        let (rs, ps) = (rot([0.2, 0.1, 1.0], 0.7), [12.0, -3.0, 1.5]);
        let (rt, pt) = (rot([0.0, 0.3, 1.0], -1.2), [2.0, 4.0, 0.2]);
        let (rc, tc) = (rot([1.0, -0.4, 0.2], 0.05), [0.8, -0.3, 0.1]);
        let mut encoded = vec![1.0];
        encoded.extend(rc.iter().flatten());
        encoded.extend(tc);
        encoded.extend([0.02, 0.9]);
        let mut stored = encoded.clone();
        relative_icp(&mut stored, (&rs, &ps), (&rt, &pt), true);
        // back at the same graph: the correction itself
        let mut same = stored.clone();
        relative_icp(&mut same, (&rs, &ps), (&rt, &pt), false);
        for (a, b) in same.iter().zip(&encoded) {
            assert!((a - b).abs() < 1e-12, "{same:?} vs {encoded:?}");
        }
        // under a graph moved by (rg, pg) the relative pose is unchanged
        let (rg, pg) = (rot([0.1, 1.0, 0.3], 0.9), [40.0, -25.0, 7.0]);
        let moved = |r: &Mat3, p: &Vec3| {
            (
                mat3::mat_mul(&rg, r),
                mat3::add(&mat3::mat_vec(&rg, p), &pg),
            )
        };
        let ((rs2, ps2), (rt2, pt2)) = (moved(&rs, &ps), moved(&rt, &pt));
        let mut replayed = stored.clone();
        relative_icp(&mut replayed, (&rs2, &ps2), (&rt2, &pt2), false);
        let relative = |r: &Mat3, t: &Vec3, rs: &Mat3, ps: &Vec3, rt: &Mat3, pt: &Vec3| {
            let back = mat3::transpose(rt);
            (
                mat3::mat_mul(&back, &mat3::mat_mul(r, rs)),
                mat3::mat_vec(&back, &mat3::sub(&mat3::add(&mat3::mat_vec(r, ps), t), pt)),
            )
        };
        let r2: Mat3 = std::array::from_fn(|i| std::array::from_fn(|j| replayed[1 + 3 * i + j]));
        let t2 = [replayed[10], replayed[11], replayed[12]];
        let (want_r, want_t) = relative(&rc, &tc, &rs, &ps, &rt, &pt);
        let (got_r, got_t) = relative(&r2, &t2, &rs2, &ps2, &rt2, &pt2);
        assert!(
            mat3::norm(&mat3::sub(&want_t, &got_t)) < 1e-9,
            "{want_t:?} vs {got_t:?}"
        );
        assert!(mat3::angular_distance(&want_r, &got_r) < 1e-9);
        assert_eq!(replayed[13..], encoded[13..]);
    }

    /// A positive definite 6x6 with every entry populated.
    fn information() -> Mat6 {
        let a: Mat6 =
            std::array::from_fn(|i| std::array::from_fn(|j| ((3 * i + 5 * j) % 7) as f64 - 2.5));
        std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                (0..6).map(|k| a[k][i] * a[k][j]).sum::<f64>() + if i == j { 1.0 } else { 0.0 }
            })
        })
    }

    fn quadratic(information: &Mat6, x: &[f64; 6]) -> f64 {
        (0..6)
            .map(|i| (0..6).map(|j| x[i] * information[i][j] * x[j]).sum::<f64>())
            .sum()
    }

    /// A small world correction δ moving the closure edge's residual to r keeps δᵀ I δ = rᵀ I_edge r to first order.
    #[test]
    fn closure_information_weighs_the_edge_residual_as_the_correction() {
        let (rs, ps) = (rot([1.0, 0.2, 0.1], -0.4), [8.0, 1.0, -0.3]);
        let (rt, pt) = (rot([0.3, -0.5, 1.0], 0.7), [3.0, -2.0, 0.5]);
        let (rc, tc) = (rot([0.1, 0.9, -0.2], 0.25), [0.4, -0.7, 0.2]);
        let measure = |r: &Mat3, t: &Vec3| {
            let back = mat3::transpose(&rt);
            (
                mat3::mat_mul(&back, &mat3::mat_mul(r, &rs)),
                mat3::mat_vec(
                    &back,
                    &mat3::sub(&mat3::add(&mat3::mat_vec(r, &ps), t), &pt),
                ),
            )
        };
        let (rm, tm) = measure(&rc, &tc);
        let delta = [1e-6, -2e-6, 1.5e-6, 3e-6, -1e-6, 2e-6];
        let turn = [delta[0], delta[1], delta[2]];
        let step = rot(turn, mat3::norm(&turn));
        let (rm2, tm2) = measure(
            &mat3::mat_mul(&step, &rc),
            &mat3::add(&mat3::mat_vec(&step, &tc), &[delta[3], delta[4], delta[5]]),
        );
        let edge = crate::solve::Edge {
            from: 0,
            to: 1,
            rotation: rm,
            translation: tm,
            variances: [1.0; 6],
            noise: None,
        };
        let source = (
            mat3::mat_mul(&rt, &rm2),
            mat3::add(&pt, &mat3::mat_vec(&rt, &tm2)),
        );
        let residual =
            crate::solve::residuals::edge_residual(&edge, (&rt, &pt), (&source.0, &source.1));
        let world = information();
        let want = quadratic(&world, &delta);
        let got = quadratic(
            &super::closure_information(&world, (&rt, &pt), (&rm, &tm)),
            &residual,
        );
        assert!((got - want).abs() < 1e-4 * want, "{got:e} vs {want:e}");
    }

    /// A cached fit's information read back after the graph moved gives the closure edge the same information.
    #[test]
    fn cached_information_survives_a_graph_move() {
        let (rs, ps) = (rot([0.2, 0.1, 1.0], 0.7), [12.0, -3.0, 1.5]);
        let (rt, pt) = (rot([0.0, 0.3, 1.0], -1.2), [2.0, 4.0, 0.2]);
        let (rc, tc) = (rot([1.0, -0.4, 0.2], 0.05), [0.8, -0.3, 0.1]);
        let world = information();
        let mut encoded = vec![1.0];
        encoded.extend(rc.iter().flatten());
        encoded.extend(tc);
        encoded.extend([0.02, 0.9, 7.0, 0.0, 100.0]);
        encoded.extend(world.iter().flatten());
        let mut stored = encoded.clone();
        relative_icp(&mut stored, (&rs, &ps), (&rt, &pt), true);
        let (rg, pg) = (rot([0.1, 1.0, 0.3], 0.9), [40.0, -25.0, 7.0]);
        let moved = |r: &Mat3, p: &Vec3| {
            (
                mat3::mat_mul(&rg, r),
                mat3::add(&mat3::mat_vec(&rg, p), &pg),
            )
        };
        let ((rs2, ps2), (rt2, pt2)) = (moved(&rs, &ps), moved(&rt, &pt));
        let mut replayed = stored.clone();
        relative_icp(&mut replayed, (&rs2, &ps2), (&rt2, &pt2), false);
        let decoded = |v: &[f64]| -> Mat6 {
            std::array::from_fn(|i| std::array::from_fn(|j| v[18 + 6 * i + j]))
        };
        let measurement = |v: &[f64], rs: &Mat3, ps: &Vec3, rt: &Mat3, pt: &Vec3| {
            let r: Mat3 = std::array::from_fn(|i| std::array::from_fn(|j| v[1 + 3 * i + j]));
            let back = mat3::transpose(rt);
            (
                mat3::mat_mul(&back, &mat3::mat_mul(&r, rs)),
                mat3::mat_vec(
                    &back,
                    &mat3::sub(
                        &mat3::add(&mat3::mat_vec(&r, ps), &[v[10], v[11], v[12]]),
                        pt,
                    ),
                ),
            )
        };
        let before = measurement(&encoded, &rs, &ps, &rt, &pt);
        let after = measurement(&replayed, &rs2, &ps2, &rt2, &pt2);
        let want =
            super::closure_information(&decoded(&encoded), (&rt, &pt), (&before.0, &before.1));
        let got =
            super::closure_information(&decoded(&replayed), (&rt2, &pt2), (&after.0, &after.1));
        for (w, g) in want.iter().flatten().zip(got.iter().flatten()) {
            assert!(
                (w - g).abs() < 1e-9 * w.abs().max(1.0),
                "{want:?} vs {got:?}"
            );
        }
    }
}

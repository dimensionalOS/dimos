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

//! The fit's information about its correction (Censi 2007), counted over independent residuals.

use rayon::prelude::*;

use crate::closure_check::connection_fit::{normal_at, Correspondence, IcpParams};
use crate::mat3;
use crate::pointcloud::NearestIndex;
use crate::solve::noise::Mat6;
use crate::solve::Noise;

/// The fit's information about its correction (Censi 2007): JᵀJ / σ² over the inlier pairs of the placed `moved` points,
/// J the residuals' Jacobian in the step the fit takes (p -> p + ω x p + τ, `plane_fit` / `rigid_fit`, the target cloud's
/// frame), counted as n_eff independent residuals of the n: scaled by n_eff / n, σ² = Σ r² / (n (1 - 6 / n_eff)) with the
/// fit's 6 dof taken out of n_eff; None under 7 independent residuals.
pub(crate) fn fit_information(
    moved: &[[f32; 3]],
    target: &[[f32; 3]],
    tree: &impl NearestIndex,
    params: &IcpParams,
    normals: &[std::sync::OnceLock<Option<[f64; 3]>>],
) -> Option<[[f64; 6]; 6]> {
    let pairs: Vec<Correspondence> = moved
        .par_iter()
        .filter_map(|p| {
            tree.nearest(p)
                .filter(|&(_, d)| d as f64 <= params.inlier_squared_distance)
                .map(|(i, d)| (*p, target[i], d, i))
        })
        .collect();
    if params.point_to_plane {
        pairs.par_iter().for_each(|&(_, _, _, i)| {
            normal_at(i, target, tree, normals);
        });
    }
    let mut information = [[0.0; 6]; 6];
    let (mut squares, mut residuals, mut magnitude, mut used) = (0.0, 0usize, 0.0, 0usize);
    // points closer than the inlier distance can pair with each other's targets, so they share their errors: each
    // occupied cell of that side is one independent measurement
    let cell = params.inlier_squared_distance.sqrt();
    let mut cells = std::collections::HashSet::new();
    for (p, q, _, i) in &pairs {
        let (p, q) = (p.map(|v| v as f64), q.map(|v| v as f64));
        // (Jacobian row, residual) per residual of this pair
        let rows: Vec<([f64; 6], f64)> = if params.point_to_plane {
            let Some(n) = normal_at(*i, target, tree, normals) else {
                continue;
            };
            let row = [
                p[1] * n[2] - p[2] * n[1],
                p[2] * n[0] - p[0] * n[2],
                p[0] * n[1] - p[1] * n[0],
                n[0],
                n[1],
                n[2],
            ];
            vec![(row, (0..3).map(|k| (p[k] - q[k]) * n[k]).sum())]
        } else {
            // d(ω x p + τ)/d(ω, τ) = [-[p]x, I]
            let skew = mat3::skew(&p);
            (0..3)
                .map(|a| {
                    let mut row = [0.0; 6];
                    for c in 0..3 {
                        row[c] = -skew[a][c];
                    }
                    row[3 + a] = 1.0;
                    (row, p[a] - q[a])
                })
                .collect()
        };
        for (row, residual) in rows {
            for a in 0..6 {
                for b in 0..6 {
                    information[a][b] += row[a] * row[b];
                }
            }
            squares += residual * residual;
            residuals += 1;
        }
        magnitude += p.iter().map(|v| v * v).sum::<f64>();
        used += 1;
        cells.insert(if cell > 0.0 { p.map(|v| (v / cell).floor() as i64) } else { [used as i64, 0, 0] });
    }
    if used == 0 {
        return None;
    }
    let n = residuals as f64;
    let independent = (cells.len() * residuals / used) as f64;
    if independent <= 6.0 {
        return None;
    }
    // σ² is no finer than the f32 points it is measured from: their rounding, uniform over an ulp (ulp² / 12)
    let ulp = f32::EPSILON as f64 * (magnitude / used as f64).sqrt();
    let variance = (squares / (n * (1.0 - 6.0 / independent))).max(ulp * ulp / 12.0);
    Some(information.map(|row| row.map(|v| v / variance * independent / n)))
}

/// Correlation-length ladder of `fit_structure`: cells and correlogram bins at the inlier cell times 2^0 .. 2^(LADDER-1).
pub const FIT_STRUCTURE_LADDER: usize = 5;

/// Diagnostics (GSC_FIT_STRUCTURE set; no decision reads it): how a fit's inlier residuals are spread, for an estimate of
/// the length over which point errors are correlated. Per ladder step i (cell = inlier distance x 2^i): the inliers'
/// occupied cells, and the correlogram of their residuals (mean r_a r_b / mean r^2 over pairs whose separation falls in
/// [cell_(i-1), cell_i), cell_(-1) = 0) on an even subsample of the inliers.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "native", derive(serde::Serialize))]
pub struct FitStructure {
    pub cell_m: f64,
    pub inliers: usize,
    pub cells: [usize; FIT_STRUCTURE_LADDER],
    pub correlation: [f64; FIT_STRUCTURE_LADDER],
    pub correlation_pairs: [usize; FIT_STRUCTURE_LADDER],
    pub residual_variance: f64,
}

/// Inliers the correlogram subsamples (evenly by index; all pairs among them).
const CORRELOGRAM_SAMPLE: usize = 512;

/// Whether the fit-structure diagnostics are on (`GSC_FIT_STRUCTURE`).
pub(crate) fn fit_structure_on() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("GSC_FIT_STRUCTURE").is_some())
}

/// `FitStructure` of the placed `moved` points against `target` (the residual: along the target normal when
/// point-to-plane, else the gap's length); None without inliers.
pub(crate) fn fit_structure(
    moved: &[[f32; 3]],
    target: &[[f32; 3]],
    tree: &impl NearestIndex,
    params: &IcpParams,
) -> Option<FitStructure> {
    let normals: Vec<std::sync::OnceLock<Option<[f64; 3]>>> = (0..target.len()).map(|_| std::sync::OnceLock::new()).collect();
    let mut points: Vec<([f64; 3], f64)> = Vec::new();
    for p in moved {
        let Some((i, d)) = tree.nearest(p) else { continue };
        if d as f64 > params.inlier_squared_distance {
            continue;
        }
        let (p, q) = (p.map(|v| v as f64), target[i].map(|v| v as f64));
        let residual = if params.point_to_plane {
            match normal_at(i, target, tree, &normals) {
                Some(n) => (0..3).map(|k| (p[k] - q[k]) * n[k]).sum(),
                None => continue,
            }
        } else {
            mat3::norm(&mat3::sub(&p, &q))
        };
        points.push((p, residual));
    }
    if points.is_empty() {
        return None;
    }
    let cell = params.inlier_squared_distance.sqrt();
    let mut out = FitStructure { cell_m: cell, inliers: points.len(), ..Default::default() };
    for step in 0..FIT_STRUCTURE_LADDER {
        let size = cell * (1u64 << step) as f64;
        let occupied: std::collections::HashSet<[i64; 3]> =
            points.iter().map(|(p, _)| p.map(|v| (v / size).floor() as i64)).collect();
        out.cells[step] = occupied.len();
    }
    let mean_square = points.iter().map(|(_, r)| r * r).sum::<f64>() / points.len() as f64;
    out.residual_variance = mean_square;
    let stride = (points.len() / CORRELOGRAM_SAMPLE).max(1);
    let sample: Vec<&([f64; 3], f64)> = points.iter().step_by(stride).collect();
    let mut sums = [0.0; FIT_STRUCTURE_LADDER];
    for a in 0..sample.len() {
        for b in a + 1..sample.len() {
            let separation = mat3::norm(&mat3::sub(&sample[a].0, &sample[b].0));
            let Some(step) = (0..FIT_STRUCTURE_LADDER).find(|&s| separation < cell * (1u64 << s) as f64) else {
                continue;
            };
            sums[step] += sample[a].1 * sample[b].1;
            out.correlation_pairs[step] += 1;
        }
    }
    for step in 0..FIT_STRUCTURE_LADDER {
        out.correlation[step] = if out.correlation_pairs[step] > 0 && mean_square > 0.0 {
            sums[step] / out.correlation_pairs[step] as f64 / mean_square
        } else {
            f64::NAN
        };
    }
    Some(out)
}

/// The fit's information with the spread of its landings from other starts added to its covariance (Brossard, Bonnabel
/// & Barrau, RA-L 2020): `landed` reruns the fit from the unscented sigma points of the start's uncertainty (yaw about
/// `pivot`, then x and y), each landing's offset from `fit` is a correction (ω, τ) in the fit's step (`fit_information`),
/// and their mean square adds to the covariance; None without the fit's information.
pub(crate) fn with_init_spread(
    information: Option<Mat6>,
    fit: (&mat3::Mat3, &mat3::Vec3),
    pivot: &mat3::Vec3,
    position_variance: [f64; 2],
    yaw_variance: f64,
    landed: impl Fn(&mat3::Mat3, &mat3::Vec3) -> crate::closure_check::connection_fit::IcpResult,
) -> Option<Mat6> {
    let covariance = Noise::from_information(&information?)?.covariance;
    let (rotation, translation) = fit;
    let variances = [yaw_variance, position_variance[0], position_variance[1]];
    let mut spread = [[0.0; 6]; 6];
    for (axis, variance) in variances.iter().enumerate() {
        for sign in [-1.0, 1.0] {
            let step = sign * (variances.len() as f64 * variance).sqrt();
            let turn = mat3::rot_z(if axis == 0 { step } else { 0.0 });
            let shift = [if axis == 1 { step } else { 0.0 }, if axis == 2 { step } else { 0.0 }, 0.0];
            let start_translation = mat3::add(&mat3::add(&mat3::mat_vec(&turn, &mat3::sub(translation, pivot)), pivot), &shift);
            let result = landed(&mat3::mat_mul(&turn, rotation), &start_translation);
            let relative = mat3::mat_mul(&result.rotation, &mat3::transpose(rotation));
            let angle = mat3::rotation_angle(&relative);
            let per_sine = if angle < 1e-9 { 0.5 } else { 0.5 * angle / angle.sin() };
            let omega = [
                (relative[2][1] - relative[1][2]) * per_sine,
                (relative[0][2] - relative[2][0]) * per_sine,
                (relative[1][0] - relative[0][1]) * per_sine,
            ];
            let tau = mat3::sub(&result.translation, &mat3::mat_vec(&relative, translation));
            let correction = [omega[0], omega[1], omega[2], tau[0], tau[1], tau[2]];
            let weight = 1.0 / (2 * variances.len()) as f64;
            for i in 0..6 {
                for j in 0..6 {
                    spread[i][j] += weight * correction[i] * correction[j];
                }
            }
        }
    }
    let total = Noise::from_covariance(&std::array::from_fn(|i| std::array::from_fn(|j| covariance[i][j] + spread[i][j])))?;
    Some(crate::solve::noise::mat6_mul(&crate::solve::noise::transpose6(&total.whitening), &total.whitening))
}

/// The closure covariance's floor (`Edge` order: rotation, then translation) from the clouds' voxel grids: a cloud's offset
/// from its grid is common to all its points, so no point count averages it out. Each grid's offset is uniform over its
/// cell (variance r² / 12 per axis) and the two clouds' grids are independent, so their variances add; the same shared
/// offset at the cloud's extent (`reach`, the lever arm) turns the cloud by offset / reach.
pub(crate) fn quantization_floor(target_resolution: f64, source_resolution: f64, reach: f64) -> [f64; 6] {
    let translation = (target_resolution.powi(2) + source_resolution.powi(2)) / 12.0;
    let rotation = if reach > 0.0 { translation / reach.powi(2) } else { 0.0 };
    [rotation, rotation, rotation, translation, translation, translation]
}

/// A closure's noise (`Edge` order) from its fit's information: the fit's covariance plus the grids' floor
/// (`quantization_floor`); independent error sources, so their covariances add.
pub(crate) fn closure_noise(information: &Mat6, floor: &[f64; 6]) -> Option<Noise> {
    let fit = Noise::from_information(information)?.covariance;
    Noise::from_covariance(&std::array::from_fn(|i| {
        std::array::from_fn(|j| fit[i][j] + if i == j { floor[i] } else { 0.0 })
    }))
}

/// The closure's real uncertainty: its noise with the rotation block's covariance x `components[0]` and the
/// translation block's x `components[1]` (the cross block x their geometric mean: S C S, S = diag of their square roots),
/// how much more error a closure has than its fit's covariance claims (`RobotCalibration::icp_distrust`). Every
/// consumer of a fit's covariance (yank gate, degeneracy, extension agreement, look-alike yanks, the solve) reads this.
pub(crate) fn calibrated(noise: Noise, components: [f64; 2]) -> Option<Noise> {
    let s: [f64; 6] = std::array::from_fn(|k| if k < 3 { components[0].sqrt() } else { components[1].sqrt() });
    Noise::from_covariance(&std::array::from_fn(|i| std::array::from_fn(|j| noise.covariance[i][j] * s[i] * s[j])))
}

/// A closure's sd (m) along its least-constrained translation direction: the square root of its translation block's
/// largest eigenvalue.
pub(crate) fn weakest_translation_sd(noise: &Noise) -> f64 {
    let translation: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| noise.covariance[3 + i][3 + j]));
    mat3::jacobi_eigen(translation).0.iter().fold(0.0f64, |m, v| m.max(*v)).sqrt()
}

#[cfg(test)]
mod fit_information_tests {
    use super::*;
    use crate::pointcloud::KdTree;
    use crate::solve::Noise;

    /// Points on z = height over a 4 m square, every 0.1 m.
    fn plane(height: f32) -> Vec<[f32; 3]> {
        (0..40)
            .flat_map(|i| (0..40).map(move |j| [i as f32 * 0.1, j as f32 * 0.1, height]))
            .collect()
    }

    /// One plane fixes only z, roll and pitch: the fit's covariance in the other directions is large and finite.
    #[test]
    fn a_plane_leaves_its_slide_and_spin_loose_but_finite() {
        let target = plane(0.0);
        let tree = KdTree::build(&target);
        // the source sits 1 cm above, offset in-plane by half a spacing, so every residual is the same gap
        let source: Vec<[f32; 3]> = plane(0.01).iter().map(|p| [p[0] + 0.05, p[1] + 0.05, p[2]]).collect();
        let params = IcpParams {
            max_iterations: 1,
            max_correspondence_distance: 1.0,
            inlier_squared_distance: 0.04,
            point_to_plane: true,
            settled_motion: 0.0,
        };
        let normals: Vec<std::sync::OnceLock<Option<[f64; 3]>>> =
            (0..target.len()).map(|_| std::sync::OnceLock::new()).collect();
        let information = fit_information(&source, &target, &tree, &params, &normals).expect("enough residuals");
        let noise = Noise::from_information(&information).expect("a positive direction");
        let variance = |k: usize| noise.covariance[k][k];
        assert!((0..6).all(|k| variance(k).is_finite() && variance(k) > 0.0), "{:?}", noise.covariance);
        // z is held by every point; x, y and yaw by none
        assert!(variance(3) > 1e6 * variance(5) && variance(4) > 1e6 * variance(5) && variance(2) > 1e6 * variance(5));
        // so the degeneracy gate's sd (the slide along the plane) is far past any search radius, the floor or not
        let floored = closure_noise(&information, &quantization_floor(0.15, 0.1, 4.0)).expect("positive");
        assert!(weakest_translation_sd(&floored) > 1e3, "{}", weakest_translation_sd(&floored));
    }

    /// A room corner pins every translation: its weakest sd is the grid floor's scale (cm), far under a search radius.
    #[test]
    fn a_corner_pins_every_translation_direction() {
        let target = corner(0.1);
        let tree = KdTree::build(&target);
        let params = IcpParams {
            max_iterations: 1,
            max_correspondence_distance: 1.0,
            inlier_squared_distance: 0.04,
            point_to_plane: true,
            settled_motion: 0.0,
        };
        let normals: Vec<std::sync::OnceLock<Option<[f64; 3]>>> =
            (0..target.len()).map(|_| std::sync::OnceLock::new()).collect();
        let information = fit_information(&target, &target, &tree, &params, &normals).expect("enough residuals");
        let noise = closure_noise(&information, &quantization_floor(0.15, 0.1, 4.0)).expect("positive");
        let floor_sd = quantization_floor(0.15, 0.1, 0.0)[3].sqrt();
        let sd = weakest_translation_sd(&noise);
        assert!(sd >= floor_sd * (1.0 - 1e-9) && sd < 2.0 * floor_sd, "weakest sd {sd} vs floor {floor_sd}");
    }

    /// A room corner (floor and two walls) sampled every `step` along one axis and 0.1 m along the other, each point
    /// pushed off its surface by up to 1 cm (a fixed pseudo-random sequence).
    fn corner(step: f32) -> Vec<[f32; 3]> {
        let mut state = 12345u64;
        let mut jitter = move || {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((state >> 33) as f32 / (1u64 << 31) as f32 - 0.5) * 0.02
        };
        let (along, across) = ((4.0 / step) as usize, 40);
        let mut points = Vec::new();
        for i in 0..along {
            for j in 0..across {
                let (u, v) = (0.025 + i as f32 * step, 0.025 + j as f32 * 0.1);
                points.push([u, v, jitter()]);
                points.push([jitter(), u, v * 0.5]);
                points.push([u, jitter(), v * 0.5]);
            }
        }
        points
    }

    /// Twice the points on the same surfaces are not twice the evidence: the covariance stays put (σ²(JᵀJ)⁻¹ halves).
    #[test]
    fn denser_points_on_the_same_surfaces_leave_the_covariance_unchanged() {
        let target: Vec<[f32; 3]> = (0..80)
            .flat_map(|i| {
                (0..80).flat_map(move |j| {
                    let (u, v) = (i as f32 * 0.05, j as f32 * 0.05);
                    [[u, v, 0.0], [0.0, u, v * 0.5], [u, 0.0, v * 0.5]]
                })
            })
            .collect();
        let tree = KdTree::build(&target);
        let params = IcpParams {
            max_iterations: 1,
            max_correspondence_distance: 1.0,
            inlier_squared_distance: 0.3872983346207417f64.powi(2),
            point_to_plane: true,
            settled_motion: 0.0,
        };
        let covariance = |source: &[[f32; 3]]| {
            let normals: Vec<std::sync::OnceLock<Option<[f64; 3]>>> =
                (0..target.len()).map(|_| std::sync::OnceLock::new()).collect();
            let information = fit_information(source, &target, &tree, &params, &normals).expect("enough residuals");
            Noise::from_information(&information).expect("a positive direction").covariance
        };
        let (sparse, dense) = (covariance(&corner(0.1)), covariance(&corner(0.05)));
        for k in 0..6 {
            let ratio = dense[k][k] / sparse[k][k];
            assert!((ratio - 1.0).abs() < 0.1, "axis {k}: dense / sparse variance {ratio}");
        }
    }

    /// The whitening's square is the information: |U r|² = rᵀ I r, and the covariance is its inverse.
    #[test]
    fn noise_whitens_with_its_information() {
        let a: [[f64; 6]; 6] = std::array::from_fn(|i| std::array::from_fn(|j| ((2 * i + 3 * j) % 5) as f64 - 1.5));
        let information: [[f64; 6]; 6] = std::array::from_fn(|i| {
            std::array::from_fn(|j| (0..6).map(|k| a[k][i] * a[k][j]).sum::<f64>() + if i == j { 0.5 } else { 0.0 })
        });
        let noise = Noise::from_information(&information).unwrap();
        for i in 0..6 {
            for j in 0..6 {
                let square: f64 = (0..6).map(|k| noise.whitening[k][i] * noise.whitening[k][j]).sum();
                assert!((square - information[i][j]).abs() < 1e-9 * information[i][i].abs().max(1.0));
                let identity: f64 = (0..6).map(|k| noise.covariance[i][k] * information[k][j]).sum();
                assert!((identity - if i == j { 1.0 } else { 0.0 }).abs() < 1e-9);
                if j < i {
                    assert_eq!(noise.whitening[i][j], 0.0, "upper triangular");
                }
            }
        }
    }

    /// The closure's covariance is never below the grids' floor (covariance - floor is positive semidefinite), and a
    /// perfect fit, the source on the target, gives the floor itself.
    #[test]
    fn the_closure_covariance_never_drops_below_the_grid_floor() {
        let target = corner(0.1);
        let tree = KdTree::build(&target);
        let params = IcpParams {
            max_iterations: 1,
            max_correspondence_distance: 1.0,
            inlier_squared_distance: 0.3872983346207417f64.powi(2),
            point_to_plane: true,
            settled_motion: 0.0,
        };
        let floor = quantization_floor(0.15, 0.1, 12.0);
        let noise = |source: &[[f32; 3]]| {
            let normals: Vec<std::sync::OnceLock<Option<[f64; 3]>>> =
                (0..target.len()).map(|_| std::sync::OnceLock::new()).collect();
            let information = fit_information(source, &target, &tree, &params, &normals).expect("enough residuals");
            closure_noise(&information, &floor).expect("a positive direction").covariance
        };
        let perfect = noise(&target);
        for i in 0..6 {
            for j in 0..6 {
                let want = if i == j { floor[i] } else { 0.0 };
                assert!((perfect[i][j] - want).abs() <= 1e-9 * floor[i.max(j)], "({i}, {j}): {} vs {want}", perfect[i][j]);
            }
        }
        let shifted: Vec<[f32; 3]> = corner(0.05).iter().map(|p| [p[0] + 0.01, p[1] - 0.004, p[2] + 0.003]).collect();
        let covariance = noise(&shifted);
        let excess: Mat6 = std::array::from_fn(|i| {
            std::array::from_fn(|j| covariance[i][j] - if i == j { floor[i] } else { 0.0 })
        });
        let lowest = mat3::jacobi_eigen(excess).0.iter().copied().fold(f64::INFINITY, f64::min);
        assert!(lowest >= -1e-12 * floor[3], "covariance - floor has eigenvalue {lowest}");
    }
}

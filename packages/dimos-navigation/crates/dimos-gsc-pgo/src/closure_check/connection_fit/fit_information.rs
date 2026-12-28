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

/// The fit's information JᵀJ / σ² (Censi 2007) scaled to its n_eff independent residuals; None under 7 of them.
pub(crate) fn fit_information(
    moved: &[[f32; 3]],
    target: &[[f32; 3]],
    tree: &impl NearestIndex,
    params: &IcpParams,
    normals: &[std::sync::OnceLock<Option<[f64; 3]>>],
) -> Option<[[f64; 6]; 6]> {
    let pairs: Vec<Correspondence> = moved
        .par_iter()
        .filter_map(|point| {
            tree.nearest(point)
                .filter(|&(_, squared_distance)| {
                    squared_distance as f64 <= params.inlier_squared_distance
                })
                .map(|(nearest_index, squared_distance)| {
                    (
                        *point,
                        target[nearest_index],
                        squared_distance,
                        nearest_index,
                    )
                })
        })
        .collect();
    if params.point_to_plane {
        pairs.par_iter().for_each(|&(_, _, _, target_index)| {
            normal_at(target_index, target, tree, normals);
        });
    }
    let mut information = [[0.0; 6]; 6];
    let (mut squares, mut residuals, mut magnitude, mut used) = (0.0, 0usize, 0.0, 0usize);
    // points in one inlier-distance cell share their errors, so each occupied cell is one independent measurement
    let cell = params.inlier_squared_distance.sqrt();
    let mut cells = std::collections::HashSet::new();
    for (from_point, to_point, _, target_index) in &pairs {
        let (from_point, to_point) = (
            from_point.map(|component| component as f64),
            to_point.map(|component| component as f64),
        );
        // (Jacobian row, residual) per residual of this pair
        let rows: Vec<([f64; 6], f64)> = if params.point_to_plane {
            let Some(normal) = normal_at(*target_index, target, tree, normals) else {
                continue;
            };
            let row = [
                from_point[1] * normal[2] - from_point[2] * normal[1],
                from_point[2] * normal[0] - from_point[0] * normal[2],
                from_point[0] * normal[1] - from_point[1] * normal[0],
                normal[0],
                normal[1],
                normal[2],
            ];
            vec![(
                row,
                (0..3)
                    .map(|axis| (from_point[axis] - to_point[axis]) * normal[axis])
                    .sum(),
            )]
        } else {
            // d(ω x p + τ)/d(ω, τ) = [-[p]x, I]
            let skew = mat3::skew(&from_point);
            (0..3)
                .map(|axis| {
                    let mut row = [0.0; 6];
                    for column in 0..3 {
                        row[column] = -skew[axis][column];
                    }
                    row[3 + axis] = 1.0;
                    (row, from_point[axis] - to_point[axis])
                })
                .collect()
        };
        for (row, residual) in rows {
            for row_index in 0..6 {
                for column_index in 0..6 {
                    information[row_index][column_index] += row[row_index] * row[column_index];
                }
            }
            squares += residual * residual;
            residuals += 1;
        }
        magnitude += from_point
            .iter()
            .map(|component| component * component)
            .sum::<f64>();
        used += 1;
        cells.insert(if cell > 0.0 {
            from_point.map(|component| (component / cell).floor() as i64)
        } else {
            [used as i64, 0, 0]
        });
    }
    if used == 0 {
        return None;
    }
    let residual_count = residuals as f64;
    let independent = (cells.len() * residuals / used) as f64;
    if independent <= 6.0 {
        return None;
    }
    // σ² is no finer than the f32 points it is measured from: their rounding, uniform over an ulp (ulp² / 12)
    let ulp = f32::EPSILON as f64 * (magnitude / used as f64).sqrt();
    let variance = (squares / (residual_count * (1.0 - 6.0 / independent))).max(ulp * ulp / 12.0);
    Some(information.map(|row| row.map(|entry| entry / variance * independent / residual_count)))
}

/// Correlation-length ladder of `fit_structure`: cells and correlogram bins at the inlier cell times 2^0 .. 2^(LADDER-1).
pub const FIT_STRUCTURE_LADDER: usize = 5;

/// Diagnostics only (`Config::fit_structure_diagnostics`): occupied cells and residual correlogram per ladder step, for point-error correlation length.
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

/// `FitStructure` of the placed `moved` points against `target`, its correlogram over `correlogram_sample` inliers; None without inliers.
pub(crate) fn fit_structure(
    moved: &[[f32; 3]],
    target: &[[f32; 3]],
    tree: &impl NearestIndex,
    params: &IcpParams,
    correlogram_sample: usize,
) -> Option<FitStructure> {
    let normals: Vec<std::sync::OnceLock<Option<[f64; 3]>>> = (0..target.len())
        .map(|_| std::sync::OnceLock::new())
        .collect();
    let mut points: Vec<([f64; 3], f64)> = Vec::new();
    for point in moved {
        let Some((nearest_index, squared_distance)) = tree.nearest(point) else {
            continue;
        };
        if squared_distance as f64 > params.inlier_squared_distance {
            continue;
        }
        let (point, target_point) = (
            point.map(|component| component as f64),
            target[nearest_index].map(|component| component as f64),
        );
        let residual = if params.point_to_plane {
            match normal_at(nearest_index, target, tree, &normals) {
                Some(normal) => (0..3)
                    .map(|axis| (point[axis] - target_point[axis]) * normal[axis])
                    .sum(),
                None => continue,
            }
        } else {
            mat3::norm(&mat3::sub(&point, &target_point))
        };
        points.push((point, residual));
    }
    if points.is_empty() {
        return None;
    }
    let cell = params.inlier_squared_distance.sqrt();
    let mut out = FitStructure {
        cell_m: cell,
        inliers: points.len(),
        ..Default::default()
    };
    for step in 0..FIT_STRUCTURE_LADDER {
        let size = cell * (1u64 << step) as f64;
        let occupied: std::collections::HashSet<[i64; 3]> = points
            .iter()
            .map(|(point, _)| point.map(|component| (component / size).floor() as i64))
            .collect();
        out.cells[step] = occupied.len();
    }
    let mean_square = points
        .iter()
        .map(|(_, residual)| residual * residual)
        .sum::<f64>()
        / points.len() as f64;
    out.residual_variance = mean_square;
    let stride = (points.len() / correlogram_sample).max(1);
    let sample: Vec<&([f64; 3], f64)> = points.iter().step_by(stride).collect();
    let mut sums = [0.0; FIT_STRUCTURE_LADDER];
    for first_sample in 0..sample.len() {
        for second_sample in first_sample + 1..sample.len() {
            let separation = mat3::norm(&mat3::sub(
                &sample[first_sample].0,
                &sample[second_sample].0,
            ));
            let Some(step) = (0..FIT_STRUCTURE_LADDER)
                .find(|&candidate_step| separation < cell * (1u64 << candidate_step) as f64)
            else {
                continue;
            };
            sums[step] += sample[first_sample].1 * sample[second_sample].1;
            out.correlation_pairs[step] += 1;
        }
    }
    for ((correlation, &pairs), sum) in out
        .correlation
        .iter_mut()
        .zip(&out.correlation_pairs)
        .zip(sums)
    {
        *correlation = if pairs > 0 && mean_square > 0.0 {
            sum / pairs as f64 / mean_square
        } else {
            f64::NAN
        };
    }
    Some(out)
}

/// The closure covariance's floor (`Edge` order) from both voxel grids' offsets (r² / 12 each), which no point count averages out.
pub(crate) fn quantization_floor(
    target_resolution: f64,
    source_resolution: f64,
    reach: f64,
) -> [f64; 6] {
    let translation = (target_resolution.powi(2) + source_resolution.powi(2)) / 12.0;
    let rotation = if reach > 0.0 {
        translation / reach.powi(2)
    } else {
        0.0
    };
    [
        rotation,
        rotation,
        rotation,
        translation,
        translation,
        translation,
    ]
}

/// A closure's noise (`Edge` order): the fit's covariance plus the independent grid floor (`quantization_floor`).
pub(crate) fn closure_noise(information: &Mat6, floor: &[f64; 6]) -> Option<Noise> {
    let fit = Noise::from_information(information)?.covariance;
    Noise::from_covariance(&std::array::from_fn(|row| {
        std::array::from_fn(|column| {
            fit[row][column] + if row == column { floor[row] } else { 0.0 }
        })
    }))
}

/// A closure's sd (m) along its least-constrained translation direction.
pub(crate) fn weakest_translation_sd(noise: &Noise) -> f64 {
    let translation: [[f64; 3]; 3] = std::array::from_fn(|row| {
        std::array::from_fn(|column| noise.covariance[3 + row][3 + column])
    });
    mat3::jacobi_eigen(translation)
        .0
        .iter()
        .fold(0.0f64, |max_eigenvalue, eigenvalue| {
            max_eigenvalue.max(*eigenvalue)
        })
        .sqrt()
}

#[cfg(test)]
mod fit_information_tests {
    use super::*;
    use crate::pointcloud::KdTree;
    use crate::solve::Noise;

    /// Points on z = height over a 4 m square, every 0.1 m.
    fn plane(height: f32) -> Vec<[f32; 3]> {
        (0..40)
            .flat_map(|row| {
                (0..40).map(move |column| [row as f32 * 0.1, column as f32 * 0.1, height])
            })
            .collect()
    }

    /// One plane fixes only z, roll and pitch: the fit's covariance in the other directions is large and finite.
    #[test]
    fn a_plane_leaves_its_slide_and_spin_loose_but_finite() {
        let target = plane(0.0);
        let tree = KdTree::build(
            &target,
            crate::gsc_pgo::Config::default().kd_tree_leaf_points,
        );
        // the source sits 1 cm above, offset in-plane by half a spacing, so every residual is the same gap
        let source: Vec<[f32; 3]> = plane(0.01)
            .iter()
            .map(|point| [point[0] + 0.05, point[1] + 0.05, point[2]])
            .collect();
        let params = IcpParams {
            max_iterations: 1,
            max_correspondence_distance: 1.0,
            inlier_squared_distance: 0.04,
            point_to_plane: true,
            settled_motion: 0.0,
        };
        let normals: Vec<std::sync::OnceLock<Option<[f64; 3]>>> = (0..target.len())
            .map(|_| std::sync::OnceLock::new())
            .collect();
        let information =
            fit_information(&source, &target, &tree, &params, &normals).expect("enough residuals");
        let noise = Noise::from_information(&information).expect("a positive direction");
        let variance = |state_index: usize| noise.covariance[state_index][state_index];
        assert!(
            (0..6).all(|state_index| variance(state_index).is_finite() && variance(state_index) > 0.0),
            "{:?}",
            noise.covariance
        );
        // z is held by every point; x, y and yaw by none
        assert!(
            variance(3) > 1e6 * variance(5)
                && variance(4) > 1e6 * variance(5)
                && variance(2) > 1e6 * variance(5)
        );
        // so the degeneracy gate's sd (the slide along the plane) is far past any search radius, the floor or not
        let floored =
            closure_noise(&information, &quantization_floor(0.15, 0.1, 4.0)).expect("positive");
        assert!(
            weakest_translation_sd(&floored) > 1e3,
            "{}",
            weakest_translation_sd(&floored)
        );
    }

    /// A room corner pins every translation: its weakest sd is the grid floor's scale (cm), far under a search radius.
    #[test]
    fn a_corner_pins_every_translation_direction() {
        let target = corner(0.1);
        let tree = KdTree::build(
            &target,
            crate::gsc_pgo::Config::default().kd_tree_leaf_points,
        );
        let params = IcpParams {
            max_iterations: 1,
            max_correspondence_distance: 1.0,
            inlier_squared_distance: 0.04,
            point_to_plane: true,
            settled_motion: 0.0,
        };
        let normals: Vec<std::sync::OnceLock<Option<[f64; 3]>>> = (0..target.len())
            .map(|_| std::sync::OnceLock::new())
            .collect();
        let information =
            fit_information(&target, &target, &tree, &params, &normals).expect("enough residuals");
        let noise =
            closure_noise(&information, &quantization_floor(0.15, 0.1, 4.0)).expect("positive");
        let floor_sd = quantization_floor(0.15, 0.1, 0.0)[3].sqrt();
        let sd = weakest_translation_sd(&noise);
        assert!(
            sd >= floor_sd * (1.0 - 1e-9) && sd < 2.0 * floor_sd,
            "weakest sd {sd} vs floor {floor_sd}"
        );
    }

    /// A room corner (floor and two walls) sampled every `step` by 0.1 m, each point jittered off its surface by up to 1 cm.
    fn corner(step: f32) -> Vec<[f32; 3]> {
        let mut state = 12345u64;
        let mut jitter = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((state >> 33) as f32 / (1u64 << 31) as f32 - 0.5) * 0.02
        };
        let (along, across) = ((4.0 / step) as usize, 40);
        let mut points = Vec::new();
        for along_step in 0..along {
            for across_step in 0..across {
                let (along_position, across_position) = (
                    0.025 + along_step as f32 * step,
                    0.025 + across_step as f32 * 0.1,
                );
                points.push([along_position, across_position, jitter()]);
                points.push([jitter(), along_position, across_position * 0.5]);
                points.push([along_position, jitter(), across_position * 0.5]);
            }
        }
        points
    }

    /// Twice the points on the same surfaces are not twice the evidence: the covariance stays put (σ²(JᵀJ)⁻¹ halves).
    #[test]
    fn denser_points_on_the_same_surfaces_leave_the_covariance_unchanged() {
        let target: Vec<[f32; 3]> = (0..80)
            .flat_map(|row| {
                (0..80).flat_map(move |column| {
                    let (row_position, column_position) = (row as f32 * 0.05, column as f32 * 0.05);
                    [
                        [row_position, column_position, 0.0],
                        [0.0, row_position, column_position * 0.5],
                        [row_position, 0.0, column_position * 0.5],
                    ]
                })
            })
            .collect();
        let tree = KdTree::build(
            &target,
            crate::gsc_pgo::Config::default().kd_tree_leaf_points,
        );
        let params = IcpParams {
            max_iterations: 1,
            max_correspondence_distance: 1.0,
            inlier_squared_distance: 0.3872983346207417f64.powi(2),
            point_to_plane: true,
            settled_motion: 0.0,
        };
        let covariance = |source: &[[f32; 3]]| {
            let normals: Vec<std::sync::OnceLock<Option<[f64; 3]>>> = (0..target.len())
                .map(|_| std::sync::OnceLock::new())
                .collect();
            let information = fit_information(source, &target, &tree, &params, &normals)
                .expect("enough residuals");
            Noise::from_information(&information)
                .expect("a positive direction")
                .covariance
        };
        let (sparse, dense) = (covariance(&corner(0.1)), covariance(&corner(0.05)));
        for axis in 0..6 {
            let ratio = dense[axis][axis] / sparse[axis][axis];
            assert!(
                (ratio - 1.0).abs() < 0.1,
                "axis {axis}: dense / sparse variance {ratio}"
            );
        }
    }

    /// The whitening's square is the information: |U r|² = rᵀ I r, and the covariance is its inverse.
    #[test]
    fn noise_whitens_with_its_information() {
        let basis_matrix: [[f64; 6]; 6] = std::array::from_fn(|row| {
            std::array::from_fn(|column| ((2 * row + 3 * column) % 5) as f64 - 1.5)
        });
        let information: [[f64; 6]; 6] = std::array::from_fn(|row| {
            std::array::from_fn(|column| {
                (0..6)
                    .map(|contracted_row| {
                        basis_matrix[contracted_row][row] * basis_matrix[contracted_row][column]
                    })
                    .sum::<f64>()
                    + if row == column { 0.5 } else { 0.0 }
            })
        });
        let noise = Noise::from_information(&information).unwrap();
        for row in 0..6 {
            for column in 0..6 {
                let square: f64 = (0..6)
                    .map(|contracted_row| {
                        noise.whitening[contracted_row][row]
                            * noise.whitening[contracted_row][column]
                    })
                    .sum();
                assert!(
                    (square - information[row][column]).abs()
                        < 1e-9 * information[row][row].abs().max(1.0)
                );
                let identity: f64 = (0..6)
                    .map(|contracted_row| {
                        noise.covariance[row][contracted_row] * information[contracted_row][column]
                    })
                    .sum();
                assert!((identity - if row == column { 1.0 } else { 0.0 }).abs() < 1e-9);
                if column < row {
                    assert_eq!(noise.whitening[row][column], 0.0, "upper triangular");
                }
            }
        }
    }

    /// The closure's covariance is never below the grids' floor, and a perfect fit gives the floor itself.
    #[test]
    fn the_closure_covariance_never_drops_below_the_grid_floor() {
        let target = corner(0.1);
        let tree = KdTree::build(
            &target,
            crate::gsc_pgo::Config::default().kd_tree_leaf_points,
        );
        let params = IcpParams {
            max_iterations: 1,
            max_correspondence_distance: 1.0,
            inlier_squared_distance: 0.3872983346207417f64.powi(2),
            point_to_plane: true,
            settled_motion: 0.0,
        };
        let floor = quantization_floor(0.15, 0.1, 12.0);
        let noise = |source: &[[f32; 3]]| {
            let normals: Vec<std::sync::OnceLock<Option<[f64; 3]>>> = (0..target.len())
                .map(|_| std::sync::OnceLock::new())
                .collect();
            let information = fit_information(source, &target, &tree, &params, &normals)
                .expect("enough residuals");
            closure_noise(&information, &floor)
                .expect("a positive direction")
                .covariance
        };
        let perfect = noise(&target);
        for row in 0..6 {
            for column in 0..6 {
                let want = if row == column { floor[row] } else { 0.0 };
                assert!(
                    (perfect[row][column] - want).abs() <= 1e-9 * floor[row.max(column)],
                    "({row}, {column}): {} vs {want}",
                    perfect[row][column]
                );
            }
        }
        let shifted: Vec<[f32; 3]> = corner(0.05)
            .iter()
            .map(|point| [point[0] + 0.01, point[1] - 0.004, point[2] + 0.003])
            .collect();
        let covariance = noise(&shifted);
        let excess: Mat6 = std::array::from_fn(|row| {
            std::array::from_fn(|column| {
                covariance[row][column] - if row == column { floor[row] } else { 0.0 }
            })
        });
        let lowest = mat3::jacobi_eigen(excess)
            .0
            .iter()
            .copied()
            .fold(f64::INFINITY, f64::min);
        assert!(
            lowest >= -1e-12 * floor[3],
            "covariance - floor has eigenvalue {lowest}"
        );
    }
}

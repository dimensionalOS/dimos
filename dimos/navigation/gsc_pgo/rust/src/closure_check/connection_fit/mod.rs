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

//! Stage 3, connection fit quality: how well a connection's two places line up without the graph (ICP of the
//! source scan onto the target submap, its fitness and likelihood ratio).

use fit_information::fit_information;
pub(crate) use fit_information::{
    closure_noise, fit_structure, fit_structure_on, quantization_floor, weakest_translation_sd,
};
pub use fit_information::{FitStructure, FIT_STRUCTURE_LADDER};
pub(crate) use likelihood::least_spread_direction;

mod fit_information;
mod likelihood;

pub use likelihood::{likelihood_ratio, noise_and_spacing, RangeBins, RangeImage};

use rayon::prelude::*;

use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::{transform_cloud, NearestIndex};

/// (moved source point, nearest target point, squared distance, target index).
type Correspondence = ([f32; 3], [f32; 3], f32, usize);

pub struct IcpParams {
    pub max_iterations: usize,
    /// Meters; farther pairs are not correspondences.
    pub max_correspondence_distance: f64,
    /// m²; a source point within this of the target overlaps it.
    pub inlier_squared_distance: f64,
    /// Minimise distance along the target normal instead of point-to-point, letting points slide along surfaces.
    pub point_to_plane: bool,
    /// Meters: the finest the measurement resolves, the clouds' grid floor sd (`quantization_floor`); a step moving the
    /// points less than this has settled (what it still moves is below what the closure can tell).
    pub settled_motion: f64,
}

/// Why an ICP stopped iterating.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IcpStop {
    Converged,
    /// The fit could no longer get under the fitness gate (`icp_with_early_stop`).
    EarlyStop,
    /// It ran `max_iterations` still moving more than `IcpParams::settled_motion` (not converged).
    MaxIterations,
    /// Fewer than three correspondences, or no step could be solved for.
    Diverged,
    /// It ran `max_iterations` and its last step moved the points less than `IcpParams::settled_motion` (converged).
    Settled,
}

impl IcpStop {
    pub fn name(self) -> &'static str {
        match self {
            IcpStop::Converged => "converged",
            IcpStop::EarlyStop => "early_stop",
            IcpStop::MaxIterations => "max_iterations",
            IcpStop::Diverged => "diverged",
            IcpStop::Settled => "settled",
        }
    }
    pub fn code(self) -> u8 {
        self as u8
    }
    pub fn from_code(code: u8) -> Self {
        [
            IcpStop::Converged,
            IcpStop::EarlyStop,
            IcpStop::MaxIterations,
            IcpStop::Diverged,
            IcpStop::Settled,
        ]
        .get(code as usize)
        .copied()
        .unwrap_or(IcpStop::Diverged)
    }
}

#[derive(Debug, Clone)]
pub struct IcpResult {
    pub converged: bool,
    pub iterations: u32,
    pub stop: IcpStop,
    /// Target points ICP paired against (thinned in `icp_thinned`; 0 from an old cache entry).
    pub target_points: usize,
    /// Moves the source onto the target.
    pub rotation: Mat3,
    pub translation: Vec3,
    /// Overlapping points' mean squared NN distance / `overlap` (m², lower is better; f64::MAX when nothing overlaps).
    pub fitness: f64,
    /// Fraction of source points overlapping the target (0..1).
    pub overlap: f64,
    /// Overlapping points counted as independent measurements (`independent_inliers`; 0 from an old cache entry).
    pub independent: usize,
    /// What the fit knows of its correction (`fit_information`), in the target cloud's frame; None under 7 independent
    /// residuals.
    pub information: Option<[[f64; 6]; 6]>,
}

/// The fitness gate: the overlapping points' mean squared distance a correct fit stays under with probability
/// `probability`. Each axis of a correct fit's gap has variance at most `variance` (σ², `ClosureSearch::point_variance`),
/// so one point's 3-D squared gap is σ² χ²₃ and the sum over n independent points σ² χ²₃ₙ: the mean stays under
/// σ² χ²₃ₙ⁻¹(p) / n (tending to its expectation 3σ² as n grows). Overlapping points are the gap-truncated ones (under the
/// inlier gate), whose mean is lower, so the untruncated bound never fails a correct fit more often than 1 - p. How much
/// overlaps is not judged here: the likelihood ratio scores the points that miss.
#[derive(Clone, Copy, Debug)]
pub struct FitnessGate {
    pub variance: f64,
    pub probability: f64,
}

impl FitnessGate {
    /// The largest mean squared distance (m²) of `independent` overlapping points that passes; -inf for none.
    pub fn bound(&self, independent: usize) -> f64 {
        if independent == 0 {
            return f64::NEG_INFINITY;
        }
        self.variance * crate::solve::landmarks::chi2_inverse(self.probability, 3 * independent)
            / independent as f64
    }
    /// Whether a fit passes: its overlapping points' mean squared distance is within `bound`.
    pub fn passes(&self, icp: &IcpResult) -> bool {
        icp.inlier_mean_square() <= self.bound(icp.independent)
    }
}

/// Overlapping points closer than the inlier distance can pair with each other's targets, so they share their errors:
/// each occupied cell of that size is one independent measurement (as `fit_information` counts them).
fn independent_inliers<'a>(
    points: impl Iterator<Item = &'a [f32; 3]>,
    inlier_squared_distance: f64,
) -> usize {
    let cell = inlier_squared_distance.sqrt();
    if !(cell > 0.0) {
        return points.count();
    }
    points
        .map(|p| p.map(|v| (v as f64 / cell).floor() as i64))
        .collect::<std::collections::HashSet<_>>()
        .len()
}

/// Align `source` onto `target` (indexed by `tree`) from the guess; not converged if < 3 correspondences remain.
pub fn icp(
    source: &[[f32; 3]],
    target: &[[f32; 3]],
    tree: &impl NearestIndex,
    rotation: &Mat3,
    translation: &Vec3,
    params: &IcpParams,
) -> IcpResult {
    icp_with_early_stop(source, target, tree, rotation, translation, params, None)
}

/// `icp` that gives up once its overlapping points' mean squared distance cannot get under `fitness_gate`'s bound even
/// if every remaining iteration improved it as much as the largest improvement since it settled (a step under `IcpParams::settled_motion`; in refinement improvements
/// shrink, so this never stops a fit that would get there).
///
/// Coarse to fine: pairs are taken out to `max_correspondence_distance`, and each time the fit settles there (a step
/// under `settled_motion`, or a fixed point) the distance halves, down to the inlier gate (sqrt `inlier_squared_distance`,
/// the distance the refinement pairs at); far pairs pull the fit while it is far off, and once it has settled they only
/// bias it. Halving is the dyadic step of a multiresolution schedule (a convention, not derived from the data).
///
/// At the final distance, converged: at a fixed point to the data's precision, a step that moves the points less than the
/// f32 rounding of their coordinates (ε32 x their RMS distance from the origin) or changes the pairs' mean squared
/// distance by less than the f32 rounding of the squared distances (relative ε32). At `max_iterations` (a compute budget,
/// over all distances) a fit whose last step had settled at the final distance is converged (`IcpStop::Settled`), else
/// not (`IcpStop::MaxIterations`). The early stop is judged at the final distance only.
pub fn icp_with_early_stop(
    source: &[[f32; 3]],
    target: &[[f32; 3]],
    tree: &impl NearestIndex,
    rotation: &Mat3,
    translation: &Vec3,
    params: &IcpParams,
    fitness_gate: Option<&FitnessGate>,
) -> IcpResult {
    let (mut rotation, mut translation) = (*rotation, *translation);
    let mut previous_fitness: Option<f64> = None;
    // the largest fitness improvement since the fit settled; None while it moves more than it resolves
    let mut settled_best: Option<f64> = None;
    let mut converged = false;
    let (mut iterations, mut stop) = (0u32, IcpStop::Diverged);
    let final_distance = params
        .inlier_squared_distance
        .sqrt()
        .min(params.max_correspondence_distance);
    let mut distance = params.max_correspondence_distance;
    let mut limit = (distance * distance) as f32;
    let mut previous_mse = f64::MAX;
    // target surface normals, found the first time a pair uses the point
    let normals: Vec<std::sync::OnceLock<Option<[f64; 3]>>> = if params.point_to_plane {
        (0..target.len())
            .map(|_| std::sync::OnceLock::new())
            .collect()
    } else {
        Vec::new()
    };
    let centroid = source
        .iter()
        .fold([0.0f64; 3], |c, p| {
            [c[0] + p[0] as f64, c[1] + p[1] as f64, c[2] + p[2] as f64]
        })
        .map(|v| v / source.len().max(1) as f64);
    let spread = (source
        .iter()
        .map(|p| {
            (0..3)
                .map(|k| (p[k] as f64 - centroid[k]).powi(2))
                .sum::<f64>()
        })
        .sum::<f64>()
        / source.len().max(1) as f64)
        .sqrt();
    // the f32 resolution of the placed points: ε32 x their RMS distance from the origin
    let placed_centroid = mat3::add(&mat3::mat_vec(&rotation, &centroid), &translation);
    let rounding =
        f32::EPSILON as f64 * (mat3::norm(&placed_centroid).powi(2) + spread * spread).sqrt();
    if !source.is_empty() && !target.is_empty() {
        for iteration in 1..=params.max_iterations {
            iterations = iteration as u32;
            let moved = transform_cloud(source, &rotation, &translation);
            let pairs: Vec<Correspondence> = moved
                .par_iter()
                .filter_map(|p| {
                    tree.nearest(p)
                        .filter(|&(_, d)| d <= limit)
                        .map(|(i, d)| (*p, target[i], d, i))
                })
                .collect();
            if pairs.len() < 3 {
                break;
            }
            let (step_rotation, step_translation) = if params.point_to_plane {
                match plane_fit(&pairs, target, tree, &normals) {
                    Some(step) => step,
                    None => break,
                }
            } else {
                rigid_fit(&pairs)
            };
            let placed = mat3::add(&mat3::mat_vec(&rotation, &centroid), &translation);
            rotation = mat3::mat_mul(&step_rotation, &rotation);
            translation = mat3::add(
                &mat3::mat_vec(&step_rotation, &translation),
                &step_translation,
            );
            let turn = mat3::rotation_angle(&step_rotation);
            // how far this step moved the source points: its centroid's move plus the turn at their RMS radius
            let step_motion = mat3::norm(&mat3::sub(
                &mat3::add(&mat3::mat_vec(&step_rotation, &placed), &step_translation),
                &placed,
            )) + turn * spread;
            let mse = pairs.iter().map(|p| p.2 as f64).sum::<f64>() / pairs.len() as f64;
            let settled = step_motion < params.settled_motion;
            let fixed_point = step_motion <= rounding
                || (previous_mse - mse).abs() <= f32::EPSILON as f64 * previous_mse;
            if distance > final_distance {
                if iteration == params.max_iterations {
                    stop = IcpStop::MaxIterations;
                    break;
                }
                // settled at this distance: halve it (a new distance pairs anew, so its improvements start over)
                if settled || fixed_point {
                    distance = (distance / 2.0).max(final_distance);
                    limit = (distance * distance) as f32;
                    previous_mse = f64::MAX;
                    (previous_fitness, settled_best) = (None, None);
                } else {
                    previous_mse = mse;
                }
                continue;
            }
            if let Some(gate) = fitness_gate {
                let inliers: Vec<&Correspondence> = pairs
                    .iter()
                    .filter(|p| p.2 as f64 <= params.inlier_squared_distance)
                    .collect();
                let latest = if inliers.is_empty() {
                    f64::MAX
                } else {
                    inliers.iter().map(|p| p.2 as f64).sum::<f64>() / inliers.len() as f64
                };
                let improvement =
                    previous_fitness.map_or(0.0, |previous| (previous - latest).max(0.0));
                // NaN: settled this step, no improvement since yet (f64::max takes the other side of a NaN)
                settled_best = match (settled, settled_best) {
                    (false, _) => None,
                    (true, None) => Some(f64::NAN),
                    (true, Some(best)) => Some(best.max(improvement)),
                };
                previous_fitness = Some(latest);
                let remaining = (params.max_iterations - iteration) as f64;
                let stuck = |best: f64| {
                    let reachable = latest - best * remaining;
                    // the bound is only found for a fit that could stop
                    reachable
                        > gate.bound(independent_inliers(
                            inliers.iter().map(|p| &p.0),
                            params.inlier_squared_distance,
                        ))
                };
                if settled_best
                    .is_some_and(|best| !best.is_nan() && latest < f64::MAX && stuck(best))
                {
                    stop = IcpStop::EarlyStop;
                    break;
                }
            }
            if fixed_point {
                converged = true;
                stop = IcpStop::Converged;
                break;
            }
            if iteration == params.max_iterations {
                converged = settled;
                stop = if settled {
                    IcpStop::Settled
                } else {
                    IcpStop::MaxIterations
                };
                break;
            }
            previous_mse = mse;
        }
    }
    let moved = transform_cloud(source, &rotation, &translation);
    let (fitness, overlap, independent) = fit_quality(&moved, tree, params.inlier_squared_distance);
    let information = fit_information(&moved, target, tree, params, &normals);
    IcpResult {
        converged,
        iterations,
        stop,
        target_points: target.len(),
        rotation,
        translation,
        fitness,
        overlap,
        independent,
        information,
    }
}

/// The points a surface normal or thickness is fit to: a point's 3 x 3 patch on a voxelized surface (itself and its 8
/// grid neighbours), as its nearest points so a patch stays whole where returns are sparser than the grid (far range).
pub const SURFACE_PATCH: usize = 9;

/// Target point `i`'s surface normal, found once per ICP: the least-spread direction of its `SURFACE_PATCH` nearest
/// target points, None under the 3 points a plane needs.
fn normal_at(
    i: usize,
    target: &[[f32; 3]],
    tree: &impl NearestIndex,
    normals: &[std::sync::OnceLock<Option<[f64; 3]>>],
) -> Option<[f64; 3]> {
    *normals[i].get_or_init(|| {
        let neighbours = tree.knn(&target[i], SURFACE_PATCH);
        (neighbours.len() >= 3).then(|| least_spread_direction(target, &neighbours))
    })
}

/// `icp_with_early_stop` against `target` voxelized at `resolution` (0 = full), fitness re-measured on the full `tree`.
#[allow(clippy::too_many_arguments)]
pub fn icp_thinned(
    source: &[[f32; 3]],
    target: &[[f32; 3]],
    tree: &impl NearestIndex,
    rotation: &Mat3,
    translation: &Vec3,
    params: &IcpParams,
    fitness_gate: Option<&FitnessGate>,
    resolution: f64,
) -> IcpResult {
    if resolution <= 0.0 {
        return icp_with_early_stop(
            source,
            target,
            tree,
            rotation,
            translation,
            params,
            fitness_gate,
        );
    }
    let thin = crate::pointcloud::voxel_downsample(target, resolution);
    let thin_tree = crate::pointcloud::KdTree::build(&thin);
    let mut result = icp_with_early_stop(
        source,
        &thin,
        &thin_tree,
        rotation,
        translation,
        params,
        fitness_gate,
    );
    (result.fitness, result.overlap, result.independent) = fit_quality(
        &transform_cloud(source, &result.rotation, &result.translation),
        tree,
        params.inlier_squared_distance,
    );
    result
}

impl IcpResult {
    /// Overlapping points' mean squared distance (m²).
    pub fn inlier_mean_square(&self) -> f64 {
        self.fitness * self.overlap
    }
}

/// (fitness, overlap, independent overlapping points) of `points` against the tree's cloud (see `IcpResult`);
/// non-overlapping points are not scored.
pub fn fit_quality(
    points: &[[f32; 3]],
    tree: &impl NearestIndex,
    inlier_squared_distance: f64,
) -> (f64, f64, usize) {
    let inliers: Vec<(&[f32; 3], f64)> = points
        .par_iter()
        .filter_map(|p| tree.nearest(p).map(|(_, d)| (p, d as f64)))
        .filter(|&(_, d)| d <= inlier_squared_distance)
        .collect();
    if inliers.is_empty() {
        return (f64::MAX, 0.0, 0);
    }
    let overlap = inliers.len() as f64 / points.len() as f64;
    (
        inliers.iter().map(|p| p.1).sum::<f64>() / inliers.len() as f64 / overlap,
        overlap,
        independent_inliers(inliers.iter().map(|p| p.0), inlier_squared_distance),
    )
}

/// Linearised point-to-plane step; unconstrained directions stay unmoved; None under 6 pairs on a surface (one row each,
/// 6 unknowns).
fn plane_fit(
    pairs: &[Correspondence],
    target: &[[f32; 3]],
    tree: &impl NearestIndex,
    normals: &[std::sync::OnceLock<Option<[f64; 3]>>],
) -> Option<(Mat3, Vec3)> {
    let normal_of = |i: usize| normal_at(i, target, tree, normals);
    // compute normals in parallel first; the sum below stays in order
    pairs.par_iter().for_each(|&(_, _, _, i)| {
        normal_of(i);
    });
    let mut information = [[0.0; 6]; 6];
    let mut gradient = [0.0; 6];
    let mut used = 0;
    for (p, q, _, i) in pairs {
        let Some(n) = normal_of(*i) else {
            continue;
        };
        let (p, q) = (p.map(|v| v as f64), q.map(|v| v as f64));
        let row = [
            p[1] * n[2] - p[2] * n[1],
            p[2] * n[0] - p[0] * n[2],
            p[0] * n[1] - p[1] * n[0],
            n[0],
            n[1],
            n[2],
        ];
        let gap = (0..3).map(|k| (p[k] - q[k]) * n[k]).sum::<f64>();
        for a in 0..6 {
            gradient[a] -= row[a] * gap;
            for b in 0..6 {
                information[a][b] += row[a] * row[b];
            }
        }
        used += 1;
    }
    if used < 6 {
        return None;
    }
    let (values, vectors) = mat3::jacobi_eigen(information);
    let floor = values[5].abs() * 6.0 * f64::EPSILON;
    let mut step = [0.0; 6];
    for k in 0..6 {
        if values[k] > floor {
            let along = (0..6).map(|a| vectors[a][k] * gradient[a]).sum::<f64>() / values[k];
            for a in 0..6 {
                step[a] += vectors[a][k] * along;
            }
        }
    }
    let turn = [step[0], step[1], step[2]];
    let angle = mat3::norm(&turn);
    let rotation = if angle > 0.0 {
        let s = (angle / 2.0).sin() / angle;
        mat3::mat_from_quat(&[(angle / 2.0).cos(), turn[0] * s, turn[1] * s, turn[2] * s])
    } else {
        mat3::identity()
    };
    Some((rotation, [step[3], step[4], step[5]]))
}

/// Best rigid map of each pair's first point onto its second (Horn's quaternion method).
fn rigid_fit(pairs: &[Correspondence]) -> (Mat3, Vec3) {
    let n = pairs.len() as f64;
    let mean = |pick: fn(&Correspondence) -> [f32; 3]| {
        let mut m = [0.0; 3];
        for p in pairs {
            for (k, v) in pick(p).iter().enumerate() {
                m[k] += *v as f64 / n;
            }
        }
        m
    };
    let (from_mean, to_mean) = (mean(|p| p.0), mean(|p| p.1));
    let mut s = [[0.0; 3]; 3];
    for (a, b, _, _) in pairs {
        for i in 0..3 {
            for j in 0..3 {
                s[i][j] += (a[i] as f64 - from_mean[i]) * (b[j] as f64 - to_mean[j]);
            }
        }
    }
    let n4 = [
        [
            s[0][0] + s[1][1] + s[2][2],
            s[1][2] - s[2][1],
            s[2][0] - s[0][2],
            s[0][1] - s[1][0],
        ],
        [
            s[1][2] - s[2][1],
            s[0][0] - s[1][1] - s[2][2],
            s[0][1] + s[1][0],
            s[2][0] + s[0][2],
        ],
        [
            s[2][0] - s[0][2],
            s[0][1] + s[1][0],
            s[1][1] - s[0][0] - s[2][2],
            s[1][2] + s[2][1],
        ],
        [
            s[0][1] - s[1][0],
            s[2][0] + s[0][2],
            s[1][2] + s[2][1],
            s[2][2] - s[0][0] - s[1][1],
        ],
    ];
    let (_, vectors) = mat3::jacobi_eigen(n4);
    let rotation =
        mat3::mat_from_quat(&[vectors[0][3], vectors[1][3], vectors[2][3], vectors[3][3]]);
    (
        rotation,
        mat3::sub(&to_mean, &mat3::mat_vec(&rotation, &from_mean)),
    )
}

/// `.icp` dump layout version, the file's last 4 bytes; a file without it is version 1.
pub const ICP_DUMP_VERSION: u32 = 2;

/// Write an ICP's input and result (little-endian, layout in the body below) to `<dir>/<source>_<target><suffix>.icp`.
#[allow(clippy::too_many_arguments)]
pub fn dump_icp(
    dir: &str,
    source_id: usize,
    target_id: usize,
    source: &[[f32; 3]],
    target: &[[f32; 3]],
    init: (&Mat3, &Vec3),
    icp: &IcpResult,
    suffix: &str,
) {
    let mut bytes = Vec::with_capacity(8 + 12 * (source.len() + target.len()) + 105);
    bytes.extend_from_slice(&(source.len() as u32).to_le_bytes());
    bytes.extend_from_slice(&(target.len() as u32).to_le_bytes());
    for v in source.iter().chain(target).flatten() {
        bytes.extend_from_slice(&v.to_le_bytes());
    }
    for v in icp
        .rotation
        .iter()
        .flatten()
        .chain(&icp.translation)
        .chain([&icp.fitness])
    {
        bytes.extend_from_slice(&v.to_le_bytes());
    }
    bytes.push(icp.converged as u8);
    for v in init.0.iter().flatten().chain(init.1) {
        bytes.extend_from_slice(&v.to_le_bytes());
    }
    bytes.extend_from_slice(&icp.iterations.to_le_bytes());
    bytes.push(icp.stop.code());
    bytes.extend_from_slice(&ICP_DUMP_VERSION.to_le_bytes());
    let path = std::path::Path::new(dir).join(format!("{source_id}_{target_id}{suffix}.icp"));
    if let Err(e) = std::fs::create_dir_all(dir).and_then(|_| std::fs::write(&path, bytes)) {
        eprintln!(
            "closure_icp_dump_dir: could not write {}: {e}",
            path.display()
        );
    }
}

#[cfg(test)]
mod fitness_gate_tests {
    use super::{fit_quality, independent_inliers, FitnessGate};
    use crate::pointcloud::KdTree;

    /// One point's bound is the inlier gate's χ²₃ quantile; more points tighten it toward the mean 3σ² and never under.
    #[test]
    fn the_bound_tends_to_the_expected_mean_square() {
        let gate = FitnessGate {
            variance: 0.004,
            probability: 0.95,
        };
        let single = 0.004 * crate::solve::landmarks::chi2_inverse(0.95, 3);
        assert!((gate.bound(1) - single).abs() < 1e-12);
        let mut previous = gate.bound(1);
        for n in [2, 10, 100, 1000, 5000] {
            let bound = gate.bound(n);
            assert!(bound < previous && bound > 3.0 * 0.004, "{n}: {bound}");
            previous = bound;
        }
        // large n: the mean of 3n unit-variance squares is within ~1.645 sd (sqrt(2 / 3n)) of 1
        let n = 5000;
        let expected = 3.0 * 0.004 * (1.0 + 1.6449 * (2.0 / (3.0 * n as f64)).sqrt());
        assert!(
            (gate.bound(n) - expected).abs() < 2e-3 * expected,
            "{} vs {expected}",
            gate.bound(n)
        );
        assert_eq!(gate.bound(0), f64::NEG_INFINITY);
    }

    /// Correct fits (Gaussian gaps of the stated variance) pass at least `probability` of the time, whatever their overlap.
    #[test]
    fn correct_fits_pass_at_the_stated_probability() {
        let (sigma, n) = (0.02f64, 40);
        let gate = FitnessGate {
            variance: sigma * sigma,
            probability: 0.95,
        };
        let mut state = 99u64;
        let mut uniform = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((state >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        let trials = 4000;
        let mut passed = 0;
        for _ in 0..trials {
            // n independent 3-D gaps, Box-Muller per axis
            let mean_square = (0..3 * n)
                .map(|_| {
                    let g = (-2.0 * uniform().ln()).sqrt()
                        * (2.0 * std::f64::consts::PI * uniform()).cos()
                        * sigma;
                    g * g
                })
                .sum::<f64>()
                / n as f64;
            passed += (mean_square <= gate.bound(n)) as usize;
        }
        let rate = passed as f64 / trials as f64;
        assert!((rate - 0.95).abs() < 0.015, "pass rate {rate}");
    }

    /// Overlapping points within one inlier-distance cell count once; points in separate cells count each.
    #[test]
    fn points_sharing_a_cell_are_one_measurement() {
        let points = [
            [0.01f32, 0.01, 0.01],
            [0.05, 0.02, 0.03],
            [0.5, 0.0, 0.0],
            [0.0, 0.5, 0.0],
        ];
        assert_eq!(independent_inliers(points.iter(), 0.1f64.powi(2)), 3);
        // fit_quality counts only the overlapping ones: half the source is far from the target
        let target: Vec<[f32; 3]> = points.to_vec();
        let tree = KdTree::build(&target);
        let source: Vec<[f32; 3]> = points
            .iter()
            .copied()
            .chain([[5.0, 5.0, 5.0], [9.0, 9.0, 9.0]])
            .collect();
        let (_, overlap, independent) = fit_quality(&source, &tree, 0.1f64.powi(2));
        assert!((overlap - 4.0 / 6.0).abs() < 1e-12);
        assert_eq!(independent, 3);
    }
}

#[cfg(test)]
mod coarse_to_fine_tests {
    use super::{icp, IcpParams};
    use crate::mat3;

    /// A room corner (floor and two walls, `size` m) sampled every `step`, each point pushed off its surface by up to 1 cm.
    fn corner(step: f32, size: f32, seed: u64) -> Vec<[f32; 3]> {
        let mut state = seed;
        let mut jitter = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((state >> 33) as f32 / (1u64 << 31) as f32 - 0.5) * 0.02
        };
        let n = (size / step) as usize;
        let mut points = Vec::new();
        for i in 0..n {
            for j in 0..n {
                let (u, v) = (0.01 + i as f32 * step, 0.01 + j as f32 * step);
                points.push([u, v, jitter()]);
                points.push([jitter(), u, v * 0.5]);
                points.push([u, jitter(), v * 0.5]);
            }
        }
        points
    }

    /// Clutter only the target sees (a box standing in the room): wrong pairs for a fit that reaches it.
    fn clutter(at: [f32; 2], side: f32, step: f32) -> Vec<[f32; 3]> {
        let n = (side / step) as usize;
        let mut points = Vec::new();
        for i in 0..=n {
            for k in 0..=n {
                let (a, h) = (i as f32 * step, k as f32 * step);
                points.push([at[0] + a, at[1], h]);
                points.push([at[0] + a, at[1] + side, h]);
                points.push([at[0], at[1] + a, h]);
                points.push([at[0] + side, at[1] + a, h]);
            }
        }
        points
    }

    /// A scan with clutter its target lacks (two boxes standing in the room), seeded 0.6 m and 4 deg off: paired out to the
    /// seed's reach to the end, the clutter's wrong pairs hold the fit 0.29 m and 2.8 deg off; halving the pairing
    /// distance each time it settles, down to the inlier gate, lets it reach the room's true pose (left: the boxes' foot
    /// within the gate of the floor), for point-to-plane and point-to-point alike.
    #[test]
    fn coarse_to_fine_pairing_is_not_held_off_by_unmatched_clutter() {
        let target = corner(0.05, 6.0, 99);
        let tree = crate::pointcloud::KdTree::build(&target);
        let mut source = corner(0.08, 6.0, 7);
        source.extend(clutter([0.9, 0.7], 0.8, 0.04));
        source.extend(clutter([2.6, 0.5], 0.6, 0.04));
        let (seed_rotation, seed_translation) = (mat3::rot_z(4f64.to_radians()), [0.5, -0.35, 0.0]);
        for point_to_plane in [true, false] {
            // the inlier gate at the seed's reach: one stage, the single fit as it was
            let fit = |inlier: f64| {
                let params = IcpParams {
                    max_iterations: 60,
                    max_correspondence_distance: 2.0,
                    inlier_squared_distance: inlier,
                    point_to_plane,
                    settled_motion: 0.01,
                };
                let fit = icp(
                    &source,
                    &target,
                    &tree,
                    &seed_rotation,
                    &seed_translation,
                    &params,
                );
                assert!(fit.converged, "{point_to_plane} {inlier}: {:?}", fit.stop);
                (
                    mat3::norm(&fit.translation),
                    mat3::rotation_angle(&fit.rotation).to_degrees(),
                )
            };
            let (one_stage, staged) = (fit(4.0), fit(0.04));
            assert!(
                one_stage.0 > 0.2 && one_stage.1 > 2.0,
                "{point_to_plane}: one stage {one_stage:?}"
            );
            assert!(
                staged.0 < 0.05 && staged.1 < 0.5,
                "{point_to_plane}: coarse to fine {staged:?}"
            );
        }
    }
}

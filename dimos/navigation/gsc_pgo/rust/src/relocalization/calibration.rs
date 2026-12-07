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

//! A premap fit's chance of being right, ranked against the premap's own fits (made once, by the Map Editor's premap
//! step, and stored beside the premap as `map/<name>/calibration`).
//!
//! A fit's cost is its sampled scan points' mean TLS cost min(d²/σ², χ²₃(p)) at the fit (`correlative`), σ the premap's
//! between-cloud gap scale. The samples are the premap's own keyframes run through the live candidate pipeline (scan
//! context's matches, the live ICP and gate), labelled right or wrong by the premap's saved poses (`compute`). A fit of
//! cost c is right with chance R / (R + W), R = P_right(cost ≥ c), W = P_wrong(cost ≤ c), each Laplace-smoothed
//! ((count + 1) / (n + 2)).

use rayon::prelude::*;

use crate::closure_check::clouds::KeyframeClouds;
use crate::config::Config;
use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::{transform_cloud, voxel_downsample, KdTree, PointCloud};
use crate::relocalization::premap::Premap;
use crate::relocalization::{compose, correlative, invert, yaw_of};

/// The premap's stored fit costs and the settings they were measured under.
#[derive(Clone, Debug, PartialEq)]
pub struct Calibration {
    /// σ (m): 1.4826 · the median over keyframes of each one's median gap to its neighbours' submap.
    pub sigma: f64,
    /// Mean TLS cost of each right and each wrong sample.
    pub right: Vec<f64>,
    pub wrong: Vec<f64>,
    /// The GSC settings the costs depend on; a run must use the same.
    pub submap_resolution: f64,
    pub samples: usize,
    pub half_range: usize,
    pub inlier_probability: f64,
}

impl Calibration {
    /// ln(R / W) of a fit with mean cost `cost`: its log odds of being right.
    pub fn log_odds(&self, cost: f64) -> f64 {
        let at_least = self.right.iter().filter(|&&c| c >= cost).count();
        let at_most = self.wrong.iter().filter(|&&c| c <= cost).count();
        let right = (at_least as f64 + 1.0) / (self.right.len() as f64 + 2.0);
        let wrong = (at_most as f64 + 1.0) / (self.wrong.len() as f64 + 2.0);
        (right / wrong).ln()
    }
    /// The mean TLS cost of samples at `gaps` (m) under this calibration's σ.
    pub fn cost(&self, gaps: &[f32]) -> f64 {
        correlative::mean_cost(
            gaps,
            self.sigma,
            crate::solve::landmarks::chi2_inverse(self.inlier_probability, 3),
        )
    }
    /// The highest confidence any fit can reach (a cost below every wrong sample and every right one).
    pub fn max_confidence(&self) -> f64 {
        let right = (self.right.len() as f64 + 1.0) / (self.right.len() as f64 + 2.0);
        let wrong = 1.0 / (self.wrong.len() as f64 + 2.0);
        right / (right + wrong)
    }
    /// A one-line account: σ, the sample counts and the highest confidence they allow, against the accept bar `bar`.
    pub fn describe(&self, bar: f64) -> String {
        let best = self.max_confidence();
        let loud = if best < bar {
            format!(
                "; PREMAP HAS TOO FEW REVISITS/PLACES TO RELOCALIZE CONFIDENTLY (best {best:.4} < accept bar {bar}): record a loop (pass the same places again) and rebuild it"
            )
        } else {
            String::new()
        };
        format!(
            "calibration sigma {:.3} m, {} right and {} wrong fits, best confidence {best:.4}{loud}",
            self.sigma,
            self.right.len(),
            self.wrong.len()
        )
    }
    /// Why `config` can't use these costs, if it can't.
    pub fn mismatch(&self, config: &Config) -> Option<String> {
        let ours = (
            config.submap_resolution,
            config.closure_likelihood_width_samples,
            config.target_half_range(1),
            config.closure_gnc_inlier_probability,
        );
        let stored = (
            self.submap_resolution,
            self.samples,
            self.half_range,
            self.inlier_probability,
        );
        (ours != stored).then(|| {
            format!(
                "its calibration was measured at (submap_resolution, closure_likelihood_width_samples, target half range, closure_gnc_inlier_probability) = {stored:?} and this run uses {ours:?}"
            )
        })
    }
    /// As JSON (the `calibration` stream's one string).
    pub fn to_json(&self) -> String {
        let list = |values: &[f64]| {
            values
                .iter()
                .map(|v| format!("{v:?}"))
                .collect::<Vec<_>>()
                .join(",")
        };
        format!(
            "{{\"sigma\":{:?},\"submap_resolution\":{:?},\"samples\":{},\"half_range\":{},\"inlier_probability\":{:?},\"right\":[{}],\"wrong\":[{}]}}",
            self.sigma,
            self.submap_resolution,
            self.samples,
            self.half_range,
            self.inlier_probability,
            list(&self.right),
            list(&self.wrong)
        )
    }
}

/// Premap keyframe `centre`'s submap in its own frame: the keyframes within the target half range (less `skip`),
/// each on the submap grid, then the whole on it.
pub(crate) fn premap_submap(
    premap: &Premap,
    clouds: &KeyframeClouds,
    config: &Config,
    centre: usize,
    skip: Option<usize>,
) -> PointCloud {
    let resolution = config.submap_resolution;
    let half_range = config.target_half_range(1);
    let here = &premap.keyframes[centre];
    let to_here = invert((&here.rotation, &here.position));
    let mut submap = PointCloud::new();
    for k in
        centre.saturating_sub(half_range)..=(centre + half_range).min(premap.keyframes.len() - 1)
    {
        if Some(k) == skip {
            continue;
        }
        let keyframe = &premap.keyframes[k];
        let Some(cloud) = &keyframe.cloud else {
            continue;
        };
        let (rotation, translation) = compose(
            (&to_here.0, &to_here.1),
            (&keyframe.rotation, &keyframe.position),
        );
        submap.extend(transform_cloud(
            clouds.get(k, cloud).voxelized(resolution),
            &rotation,
            &translation,
        ));
    }
    voxel_downsample(&submap, resolution)
}

/// One premap fit as GSC makes it live: `source` (body frame, on the submap grid) ICP'd onto `target`'s submap from
/// `seed`, its gate's verdict, and its mean TLS cost under `sigma`.
pub struct PremapFit {
    pub rotation: Mat3,
    pub translation: Vec3,
    pub converged: bool,
    pub passes: bool,
    pub cost: f64,
}

/// `source` ICP'd onto premap keyframe `target`'s submap from `seed` (with the live fit's early stop when `early_stop`).
#[allow(clippy::too_many_arguments)]
pub fn premap_fit(
    premap: &Premap,
    clouds: &KeyframeClouds,
    config: &Config,
    source: &PointCloud,
    target: usize,
    seed: (&Mat3, &Vec3),
    reach: f64,
    sigma: f64,
    early_stop: bool,
) -> Option<PremapFit> {
    let submap = premap_submap(premap, clouds, config, target, None);
    if source.len() < 3 || submap.len() < 3 {
        return None;
    }
    let tree = KdTree::build(&submap, config.kd_tree_leaf_points);
    let fit = super::premap_icp(source, &submap, &tree, seed, config, reach, early_stop);
    let moved = correlative::moved(
        &correlative::samples(source, config.closure_likelihood_width_samples),
        &fit.icp.rotation,
        &fit.icp.translation,
    );
    let cap = crate::solve::landmarks::chi2_inverse(config.closure_gnc_inlier_probability, 3);
    Some(PremapFit {
        rotation: fit.icp.rotation,
        translation: fit.icp.translation,
        converged: fit.icp.converged,
        passes: fit.icp.converged && fit.gate.passes(&fit.icp),
        cost: correlative::mean_cost(&correlative::gaps(&moved, &tree), sigma, cap),
    })
}

/// Median gap (m) of `cloud`'s sampled points to `submap`; None if either is too small.
pub(crate) fn median_gap(config: &Config, cloud: &PointCloud, submap: &PointCloud) -> Option<f64> {
    if submap.len() < 3 {
        return None;
    }
    let tree = KdTree::build(submap, config.kd_tree_leaf_points);
    let points = correlative::samples(cloud, config.closure_likelihood_width_samples);
    let mut gaps = correlative::gaps(&points, &tree);
    gaps.retain(|g| g.is_finite());
    gaps.sort_by(f32::total_cmp);
    gaps.get(gaps.len() / 2).map(|&g| g as f64)
}

/// The premap's σ (1.4826 · the median over keyframes of each one's median gap to its neighbours' submap at their saved
/// poses) and its keyframes' mean scan reach (`closure_search_radius` before any); None without clouds.
pub fn scales(premap: &Premap, clouds: &KeyframeClouds, config: &Config) -> Option<(f64, f64)> {
    let resolution = config.submap_resolution;
    let measured: Vec<(Option<f32>, f64)> = (0..premap.keyframes.len())
        .into_par_iter()
        .filter_map(|k| {
            let cloud = clouds
                .get(k, premap.keyframes[k].cloud.as_ref()?)
                .voxelized(resolution)
                .clone();
            let neighbours = premap_submap(premap, clouds, config, k, Some(k));
            Some((
                median_gap(config, &cloud, &neighbours).map(|g| g as f32),
                crate::pointcloud::reach(&cloud, config.scan_reach_share),
            ))
        })
        .collect();
    let medians: Vec<f32> = measured.iter().filter_map(|m| m.0).collect();
    let reaches: Vec<f64> = measured.iter().map(|m| m.1).filter(|&r| r > 0.0).collect();
    let mean_reach = if reaches.is_empty() {
        config.closure_search_radius
    } else {
        reaches.iter().sum::<f64>() / reaches.len() as f64
    };
    Some((correlative::mad_scale(&medians)?, mean_reach))
}

/// A scan context ranking for `compute`: premap keyframe `k`'s place-recognition matches among the premap's other
/// keyframes outside its own submap span, under the match threshold (keyframe, yaw seed), as the live module proposes.
pub type Ranking<'a> = dyn Fn(usize) -> Vec<(usize, f64)> + Sync + 'a;

/// One calibration sample: its cost and whether it lands right.
struct Sample {
    cost: f64,
    right: bool,
}

/// The premap's calibration (the Map Editor's premap step runs this; a run only reads it). None without clouds.
///
/// Every sample is made as GSC makes a live premap fit: a keyframe's scan context matches (`rank`) fitted from scan
/// context's yaw with the live ICP and its early stop, kept when it passes the fitness gate. Each is labelled by the
/// premap's own saved poses: right when it moves the scan's points (at the mean scan reach) less than the search radius
/// from where they truly are. Keyframes run coarse to fine until both sides hold ⌈1 / (1 - p)²⌉ samples (p the
/// relocalization accept probability); short of right ones, the keyframes' revisits (one keyframe of each other pass
/// within the search radius, fitted from their saved relative pose) add to them.
pub fn compute(premap: &Premap, config: &Config, rank: &Ranking) -> Option<Calibration> {
    let resolution = config.submap_resolution;
    let clouds = KeyframeClouds::default();
    let count = premap.keyframes.len();
    let (sigma, mean_reach) = scales(premap, &clouds, config)?;
    let wanted = (1.0 - config.relocalization_accept_probability())
        .powi(-2)
        .ceil() as usize;
    let span = 2 * config.target_half_range(1) + 1;
    // k fitted onto j from `seed` (k's pose in j's frame), labelled by the saved poses
    let sample = |k: usize, j: usize, seed: (&Mat3, &Vec3)| -> Option<Sample> {
        let source = clouds
            .get(k, premap.keyframes[k].cloud.as_ref()?)
            .voxelized(resolution)
            .clone();
        let fit = premap_fit(
            premap,
            &clouds,
            config,
            &source,
            j,
            seed,
            mean_reach,
            sigma,
            config.closure_icp_early_stop,
        )?;
        if !fit.passes {
            return None;
        }
        let (here, there) = (&premap.keyframes[k], &premap.keyframes[j]);
        let back = invert((&there.rotation, &there.position));
        let truth = compose((&back.0, &back.1), (&here.rotation, &here.position));
        let shift = mat3::norm(&mat3::sub(&fit.translation, &truth.1));
        let turn = (yaw_of(&fit.rotation) - yaw_of(&truth.0) + std::f64::consts::PI)
            .rem_euclid(2.0 * std::f64::consts::PI)
            - std::f64::consts::PI;
        Some(Sample {
            cost: fit.cost,
            right: shift + mean_reach * turn.abs() <= config.closure_search_radius,
        })
    };
    // coarse to fine (van der Corput order), so any prefix spreads over the whole premap
    let bits = usize::BITS - count.max(1).leading_zeros();
    let order: Vec<usize> = (0..1usize << bits)
        .map(|i| i.reverse_bits() >> (usize::BITS - bits))
        .filter(|&k| k < count)
        .collect();
    let (mut right, mut wrong) = (Vec::new(), Vec::new());
    let mut used = 0;
    while used < order.len() && (right.len() < wanted || wrong.len() < wanted) {
        // the keyframes the rarer side still needs at its yield so far, at most doubling (a round of threads first)
        let need = |have: usize| -> usize {
            let rate = have as f64 / used.max(1) as f64;
            if have >= wanted {
                0
            } else if rate > 0.0 {
                (((wanted - have) as f64 / rate).ceil() as usize).min(used)
            } else {
                used
            }
        };
        let batch = if used == 0 {
            rayon::current_num_threads()
        } else {
            need(right.len()).max(need(wrong.len()))
        }
        .clamp(1, order.len() - used);
        let chunk = &order[used..used + batch];
        used += batch;
        let pairs: Vec<(usize, usize, f64)> = chunk
            .par_iter()
            .flat_map_iter(|&k| rank(k).into_iter().map(move |(j, yaw)| (k, j, yaw)))
            .collect();
        let found: Vec<Sample> = pairs
            .par_iter()
            .filter_map(|&(k, j, yaw)| sample(k, j, (&mat3::rot_z(yaw), &[0.0; 3])))
            .collect();
        for s in found {
            if s.right {
                right.push(s.cost);
            } else {
                wrong.push(s.cost);
            }
        }
    }
    // short of right samples: the revisits of the keyframes used, one keyframe of each other pass
    if right.len() < wanted {
        let revisits: Vec<(usize, usize)> = order[..used]
            .iter()
            .flat_map(|&k| {
                let here = premap.keyframes[k].position;
                let mut passes: Vec<Vec<usize>> = Vec::new();
                for j in (0..count).filter(|&j| {
                    j.abs_diff(k) > span
                        && mat3::norm(&mat3::sub(&premap.keyframes[j].position, &here))
                            <= config.closure_search_radius
                }) {
                    match passes.last_mut() {
                        Some(pass) if j - pass[pass.len() - 1] <= span => pass.push(j),
                        _ => passes.push(vec![j]),
                    }
                }
                passes
                    .into_iter()
                    .map(move |pass| (k, pass[k % pass.len()]))
                    .collect::<Vec<_>>()
            })
            .collect();
        let found: Vec<Sample> = revisits
            .par_iter()
            .filter_map(|&(k, j)| {
                let (here, there) = (&premap.keyframes[k], &premap.keyframes[j]);
                let back = invert((&there.rotation, &there.position));
                let seed = compose((&back.0, &back.1), (&here.rotation, &here.position));
                sample(k, j, (&seed.0, &seed.1))
            })
            .collect();
        eprintln!(
            "gsc_pgo calibration: {} right samples from scan context, short of {wanted}: {} revisits add {} more",
            right.len(),
            revisits.len(),
            found.iter().filter(|s| s.right).count()
        );
        right.extend(found.iter().filter(|s| s.right).map(|s| s.cost));
    }
    Some(Calibration {
        sigma,
        right,
        wrong,
        submap_resolution: resolution,
        samples: config.closure_likelihood_width_samples,
        half_range: config.target_half_range(1),
        inlier_probability: config.closure_gnc_inlier_probability,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cost_between_the_samples_ranks_by_both() {
        let calibration = Calibration {
            sigma: 0.05,
            right: vec![0.5, 1.0, 1.5, 2.0],
            wrong: vec![3.0, 4.0, 5.0, 6.0],
            submap_resolution: 0.1,
            samples: 500,
            half_range: 5,
            inlier_probability: 0.95,
        };
        // below every wrong sample, above half the right ones: R = 3/6, W = 1/6
        assert!((calibration.log_odds(1.2) - 3f64.ln()).abs() < 1e-12);
        // above every wrong sample: R = 1/6, W = 5/6
        assert!(calibration.log_odds(7.0) < 0.0);
        assert!(
            (calibration.max_confidence() - (5.0 / 6.0) / (5.0 / 6.0 + 1.0 / 6.0)).abs() < 1e-12
        );
        assert!(calibration.to_json().starts_with("{\"sigma\":0.05,"));
    }
}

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
//! between-cloud gap scale. Right samples: each premap keyframe ICP'd from its saved pose onto its revisits' submaps
//! (one keyframe of each other pass within the search radius): the premap's own loop closures.
//! Wrong samples: each premap keyframe ICP'd, ungated, onto places (one keyframe per submap span) farther than both
//! clouds' RMS range, about 1 / (1 - p)² in all (p the relocalization accept probability). A fit of cost c is right
//! with chance R / (R + W), R = P_right(cost ≥ c), W = P_wrong(cost ≤ c), each Laplace-smoothed ((count + 1) / (n + 2)).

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
            "calibration sigma {:.3} m, {} right (revisit) and {} wrong fits, best confidence {best:.4}{loud}",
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

/// The premap's calibration (the Map Editor's premap step runs this; a run only reads it). None without clouds.
pub fn compute(premap: &Premap, config: &Config) -> Option<Calibration> {
    let resolution = config.submap_resolution;
    let clouds = KeyframeClouds::default();
    let count = premap.keyframes.len();
    let source = |k: usize| -> Option<PointCloud> {
        let cloud = premap.keyframes[k].cloud.as_ref()?;
        Some(clouds.get(k, cloud).voxelized(resolution).clone())
    };
    let neighbours: Vec<Option<PointCloud>> = (0..count)
        .into_par_iter()
        .map(|k| {
            premap.keyframes[k].cloud.as_ref()?;
            Some(premap_submap(premap, &clouds, config, k, Some(k)))
        })
        .collect();
    // σ: each keyframe's median gap to its neighbours at their saved poses
    let medians: Vec<f32> = (0..count)
        .into_par_iter()
        .filter_map(|k| median_gap(config, &source(k)?, neighbours[k].as_ref()?).map(|g| g as f32))
        .collect();
    let sigma = correlative::mad_scale(&medians)?;
    let reaches: Vec<f64> = (0..count)
        .map(|k| {
            source(k).map_or(0.0, |c| {
                crate::pointcloud::reach(&c, config.scan_reach_share)
            })
        })
        .collect();
    let with_reach: Vec<f64> = reaches.iter().copied().filter(|&r| r > 0.0).collect();
    let mean_reach = if with_reach.is_empty() {
        config.closure_search_radius
    } else {
        with_reach.iter().sum::<f64>() / with_reach.len() as f64
    };
    // each cloud's RMS horizontal range: two places farther apart than both see little of each other
    let rms: Vec<f64> = (0..count)
        .map(|k| {
            source(k).map_or(0.0, |c| {
                let squares: f64 = c
                    .iter()
                    .map(|p| (p[0] as f64).powi(2) + (p[1] as f64).powi(2))
                    .sum();
                (squares / c.len().max(1) as f64).sqrt()
            })
        })
        .collect();
    let calibration = Calibration {
        sigma,
        right: Vec::new(),
        wrong: Vec::new(),
        submap_resolution: resolution,
        samples: config.closure_likelihood_width_samples,
        half_range: config.target_half_range(1),
        inlier_probability: config.closure_gnc_inlier_probability,
    };
    let fitted_cost =
        |source: &PointCloud, target: &PointCloud, seed: (&Mat3, &Vec3)| -> Option<f64> {
            if source.len() < 3 || target.len() < 3 {
                return None;
            }
            let tree = KdTree::build(target, config.kd_tree_leaf_points);
            let fit = super::premap_icp(source, target, &tree, seed, config, mean_reach, false);
            let moved = correlative::moved(
                &correlative::samples(source, config.closure_likelihood_width_samples),
                &fit.icp.rotation,
                &fit.icp.translation,
            );
            Some(calibration.cost(&correlative::gaps(&moved, &tree)))
        };
    // right: each keyframe onto each revisit (another pass within the search radius, more than a submap span away),
    // from their saved relative pose: the premap's own loop closures, as a live revisit fits. One keyframe per pass,
    // a different one of the pass for each keyframe, so the offsets span the search radius.
    let span = 2 * config.target_half_range(1) + 1;
    let revisits: Vec<(usize, usize)> = (0..count)
        .flat_map(|k| {
            let here = premap.keyframes[k].position;
            let near: Vec<usize> = (0..count)
                .filter(|&j| j.abs_diff(k) > span && premap.keyframes[j].cloud.is_some())
                .filter(|&j| {
                    mat3::norm(&mat3::sub(&premap.keyframes[j].position, &here))
                        <= config.closure_search_radius
                })
                .collect();
            // passes: runs of nearby keyframes, a new one after a gap of more than a span
            let mut passes: Vec<Vec<usize>> = Vec::new();
            for j in near {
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
    let right: Vec<f64> = revisits
        .par_iter()
        .filter_map(|&(k, j)| {
            let (here, there) = (&premap.keyframes[k], &premap.keyframes[j]);
            let back = invert((&there.rotation, &there.position));
            let (rotation, translation) =
                compose((&back.0, &back.1), (&here.rotation, &here.position));
            fitted_cost(
                &source(k)?,
                &premap_submap(premap, &clouds, config, j, None),
                (&rotation, &translation),
            )
        })
        .collect();
    // wrong: each keyframe onto places (one keyframe per submap span) beyond both clouds' RMS range, on that place with
    // its own heading; enough in all that a fit below every wrong one is wrong with chance (1 - p)² at most, p the
    // relocalization accept probability (two fits at that bound pass together), spread evenly over the keyframes
    let places: Vec<usize> = (0..count)
        .step_by(span)
        .filter(|&p| premap.keyframes[p].cloud.is_some())
        .collect();
    let place_clouds: Vec<PointCloud> = places
        .par_iter()
        .map(|&p| premap_submap(premap, &clouds, config, p, None))
        .collect();
    let wanted = (1.0 - config.relocalization_accept_probability())
        .powi(-2)
        .ceil();
    let far: Vec<Vec<usize>> = (0..count)
        .map(|k| {
            (0..places.len())
                .filter(|&i| {
                    let (a, b) = (&premap.keyframes[k], &premap.keyframes[places[i]]);
                    rms[k] > 0.0
                        && mat3::norm(&mat3::sub(&a.position, &b.position))
                            > rms[k] + rms[places[i]]
                })
                .collect()
        })
        .collect();
    let with_far = far.iter().filter(|f| !f.is_empty()).count();
    let per_keyframe = (wanted / with_far.max(1) as f64).ceil() as usize;
    // evenly strided over each keyframe's far places, starting at a different one for each keyframe
    let pairs: Vec<(usize, usize)> = far
        .iter()
        .enumerate()
        .flat_map(|(k, far)| {
            let taken = per_keyframe.min(far.len());
            (0..taken).map(move |j| (k, far[(k + j * far.len() / taken) % far.len()]))
        })
        .collect();
    let wrong: Vec<f64> = pairs
        .par_iter()
        .filter_map(|&(k, i)| {
            let yaw = yaw_of(&premap.keyframes[k].rotation)
                - yaw_of(&premap.keyframes[places[i]].rotation);
            fitted_cost(
                &source(k)?,
                &place_clouds[i],
                (&mat3::rot_z(yaw), &[0.0; 3]),
            )
        })
        .collect();
    Some(Calibration {
        right,
        wrong,
        ..calibration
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

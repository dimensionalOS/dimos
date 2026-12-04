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

//! Relocalization against a prior map (premap). The live graph stays pinned at this run's start; the premap is its own
//! frame, its keyframes solve variables held by its saved edges once placed.
//!
//! 1. Cross-map candidates (a `ClosureCandidate` whose `match_map` names the premap) are fitted by ICP (`fit`).
//! 2. Unplaced: each fit implies a placement of the premap (map <- premap). The premap is placed once enough fits from
//!    places farther apart than a scan reaches agree on one (chi-square on their own covariances plus the odometry
//!    between them at `relocalization_accept_probability`; enough = the chance all of them are wrong, the product of
//!    their own wrong chances, is at most 1 - that probability). Those fits anchor it, kept like odometry.
//! 3. Placed: a later fit's yank against the joint graph sets its evidence bar (`yank_gate::place_cost`); a passing one is
//!    a closure GNC judges with the rest.
//! 4. The solve appends the premap's keyframes after the live ones (`dispatch_solve`); the premap's placement is the
//!    yaw + translation fit of its solved keyframes onto its own poses (`world_positions::align_priors`).

#[cfg(feature = "native")]
pub mod load;
pub mod placement;
pub mod premap;

use std::sync::Arc;

use crate::closure_check::clouds::KeyframeClouds;
use crate::closure_check::connection_fit::{self, IcpParams};
use crate::config::{Config, PremapTfMode};
use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::{transform_cloud, voxel_downsample, KdTree, PointCloud};
use crate::relocalization::placement::{implied_placement, mahalanobis_squared, PlanarFit};
use crate::relocalization::premap::Premap;
use crate::solve::{Edge, Noise};
use crate::state::GscPgo;

/// A cross-map candidate waiting to be fitted: live query keyframe, premap keyframe, scan context's yaw seed and score.
#[derive(Clone, Copy, Debug)]
pub struct CrossMapCandidate {
    pub query: usize,
    pub target: usize,
    pub yaw: f64,
    pub score: f64,
}

/// A cross-map ICP fit: live `source` measured in premap keyframe `target`'s frame, with its gates' results.
#[derive(Clone, Debug)]
pub struct CrossMapFit {
    pub source: usize,
    pub target: usize,
    pub rotation: Mat3,
    pub translation: Vec3,
    /// The edge noise GSC gives a closure (`ClosureSearch::measured_noise`) and the fit's own covariance (agreement, yank).
    pub noise: Noise,
    pub fit_noise: Noise,
    pub likelihood_ratio: f64,
    /// 1 - e^-likelihood_ratio, the live gate's confidence: the chance it is right.
    pub confidence: f64,
}

/// What happened to one cross-map candidate (for logs and the replay).
#[derive(Clone, Debug)]
pub struct RelocalizationEvent {
    /// Data time of the scan it was decided at.
    pub time: f64,
    pub source: usize,
    pub target: usize,
    /// icp_reject, degeneracy_reject, hypothesis (fitted, unplaced), anchor (placed the premap), accepted, yank_reject.
    pub outcome: &'static str,
    pub confidence: f64,
    pub yank_stdevs: f64,
    /// The placement this fit implies (map <- premap: x, y, z, yaw), NaN when it was not fitted.
    pub placement: [f64; 4],
}

/// The premap's placement: map <- premap (rotation about z, translation), and when it was first accepted.
#[derive(Clone, Copy, Debug)]
pub struct Placement {
    pub rotation: Mat3,
    pub translation: Vec3,
    /// The first accepted placement (the relocalization-module tf keeps world -> premap at it).
    pub first_rotation: Mat3,
    pub first_translation: Vec3,
    pub accepted_time: f64,
}

/// The premap part of a joint solve: its keyframes' map poses and the cross-map closures' verdicts.
#[derive(Clone, Debug, Default)]
pub struct PremapSolution {
    pub rotations: Vec<Mat3>,
    pub positions: Vec<Vec3>,
    pub closure_weights: Vec<f64>,
}

/// Relocalization's state inside `GscPgo`.
pub struct Relocalization {
    pub(crate) premap: Arc<Premap>,
    pub(crate) clouds: Arc<KeyframeClouds>,
    /// Premap scan context, in process (`closure_candidates = internal`).
    pub(crate) scan_context: Option<dimos_scan_context::index::PremapIndex>,
    pub(crate) inbox: Vec<CrossMapCandidate>,
    pub(crate) fits: Vec<CrossMapFit>,
    pub(crate) placement: Option<Placement>,
    /// Fits that placed the premap (kept like odometry), and later ones committed as closures with GNC's verdicts (NaN unjudged).
    pub(crate) anchors: Vec<usize>,
    pub(crate) closures: Vec<usize>,
    pub(crate) closure_weights: Vec<f64>,
    /// Anchors and closures handed to the newest solve.
    pub(crate) dispatched: (usize, usize),
    /// The newest adopted solve's premap keyframe poses in the map frame.
    pub(crate) solved: Option<Arc<PremapSolution>>,
    pub(crate) events: Vec<RelocalizationEvent>,
    /// Bumped whenever the premap's map poses change (placement or adopted solve), for loggers.
    pub(crate) version: u64,
}

impl Relocalization {
    pub(crate) fn new(premap: Premap) -> Relocalization {
        Relocalization {
            premap: Arc::new(premap),
            clouds: Arc::new(KeyframeClouds::default()),
            scan_context: None,
            inbox: Vec::new(),
            fits: Vec::new(),
            placement: None,
            anchors: Vec::new(),
            closures: Vec::new(),
            closure_weights: Vec::new(),
            dispatched: (0, 0),
            solved: None,
            events: Vec::new(),
            version: 0,
        }
    }
    /// Premap keyframe `k`'s pose in the map frame now: the newest solve's, else the placement's; None while unplaced.
    pub fn map_pose(&self, k: usize) -> Option<(Mat3, Vec3)> {
        if let Some(solved) = &self.solved {
            return Some((solved.rotations[k], solved.positions[k]));
        }
        let placement = self.placement?;
        let keyframe = &self.premap.keyframes[k];
        Some(compose(
            (&placement.rotation, &placement.translation),
            (&keyframe.rotation, &keyframe.position),
        ))
    }
}

/// a * b for poses (rotation, translation).
pub(crate) fn compose(a: (&Mat3, &Vec3), b: (&Mat3, &Vec3)) -> (Mat3, Vec3) {
    (
        mat3::mat_mul(a.0, b.0),
        mat3::add(&mat3::mat_vec(a.0, b.1), a.1),
    )
}

/// The inverse of a pose.
pub(crate) fn invert(pose: (&Mat3, &Vec3)) -> (Mat3, Vec3) {
    let back = mat3::transpose(pose.0);
    let moved = mat3::mat_vec(&back, pose.1);
    (back, [-moved[0], -moved[1], -moved[2]])
}

/// The yaw (rad) of a rotation's heading.
pub(crate) fn yaw_of(rotation: &Mat3) -> f64 {
    rotation[1][0].atan2(rotation[0][0])
}

impl GscPgo {
    /// Relocalize against `premap` (before the first scan); its scan context settings become this run's so descriptors compare.
    pub fn load_premap(&mut self, premap: Premap) {
        if let Some(settings) = premap.scan_context {
            self.config.adopt_premap_scan_context(&settings);
        }
        let mut relocalization = Relocalization::new(premap);
        // in process, the premap's keyframes get their own index at this run's (now the premap's) settings
        if let Some(index) = self.scan_context_index.as_mut() {
            *index = dimos_scan_context::index::ScanContextIndex::new(self.config.scan_context());
            let mut premap_index = dimos_scan_context::index::PremapIndex::new(
                &relocalization.premap.name,
                self.config.scan_context(),
            );
            for keyframe in &relocalization.premap.keyframes {
                premap_index.add_keyframe(keyframe.time, keyframe.cloud.as_deref().map(|c| &c[..]));
            }
            relocalization.scan_context = Some(premap_index);
        }
        self.relocalization = Some(relocalization);
    }
    /// The premap, if one is loaded.
    pub fn premap(&self) -> Option<&Premap> {
        self.relocalization.as_ref().map(|r| &*r.premap)
    }
    /// The premap's placement (map <- premap), once accepted.
    pub fn premap_placement(&self) -> Option<Placement> {
        self.relocalization.as_ref()?.placement
    }
    /// Every premap keyframe's pose in the map frame now; None while unplaced.
    pub fn premap_map_poses(&self) -> Option<Vec<(Mat3, Vec3)>> {
        let relocalization = self.relocalization.as_ref()?;
        relocalization.placement?;
        Some(
            (0..relocalization.premap.keyframes.len())
                .filter_map(|k| relocalization.map_pose(k))
                .collect(),
        )
    }
    /// What happened to each cross-map candidate so far, in order.
    pub fn relocalization_events(&self) -> &[RelocalizationEvent] {
        self.relocalization
            .as_ref()
            .map_or(&[], |r| r.events.as_slice())
    }
    /// Bumped whenever the premap's map poses change.
    pub fn premap_version(&self) -> u64 {
        self.relocalization.as_ref().map_or(0, |r| r.version)
    }
    /// The cross-map closures committed after placement and GNC's verdict on each (NaN unjudged), and the anchor count.
    pub fn premap_closure_report(&self) -> (usize, Vec<f64>) {
        self.relocalization.as_ref().map_or((0, Vec::new()), |r| {
            (r.anchors.len(), r.closure_weights.clone())
        })
    }

    /// The premap's tf edges (parent, child, rotation, translation) per `premap_tf_mode`; unplaced: none, or identity world -> map.
    pub fn premap_transforms(
        &self,
        map_frame: &str,
        world_frame: &str,
    ) -> Vec<(String, String, Mat3, Vec3)> {
        let Some(relocalization) = &self.relocalization else {
            return Vec::new();
        };
        let premap_frame = self.config.premap_frame_name(&relocalization.premap.name);
        match (self.config.premap_tf_mode, relocalization.placement) {
            (PremapTfMode::PremapOnly, None) => Vec::new(),
            (PremapTfMode::PremapOnly, Some(placement)) => vec![(
                map_frame.to_string(),
                premap_frame,
                placement.rotation,
                placement.translation,
            )],
            (PremapTfMode::RelocalizationModule, None) => vec![(
                world_frame.to_string(),
                map_frame.to_string(),
                mat3::identity(),
                [0.0; 3],
            )],
            // world -> premap stays at the first placement; later corrections move world -> map = first * current⁻¹
            (PremapTfMode::RelocalizationModule, Some(placement)) => {
                let current = invert((&placement.rotation, &placement.translation));
                let (rotation, translation) = compose(
                    (&placement.first_rotation, &placement.first_translation),
                    (&current.0, &current.1),
                );
                vec![
                    (
                        world_frame.to_string(),
                        premap_frame,
                        placement.first_rotation,
                        placement.first_translation,
                    ),
                    (
                        world_frame.to_string(),
                        map_frame.to_string(),
                        rotation,
                        translation,
                    ),
                ]
            }
        }
    }

    /// Stage 2's cross-map half: take a source's cross-map candidates for `query` (time-named premap keyframes).
    pub(crate) fn take_cross_map(&mut self, query: usize, match_time: f64, yaw: f64, score: f64) {
        let Some(relocalization) = self.relocalization.as_mut() else {
            return;
        };
        if let Some(target) = relocalization.premap.keyframe_at(match_time) {
            relocalization.inbox.push(CrossMapCandidate {
                query,
                target,
                // no yaw seeds as none
                yaw: if yaw.is_nan() { 0.0 } else { yaw },
                score,
            });
        }
    }
    /// In process: the newest keyframe's best premap match joins the inbox.
    pub(crate) fn query_premap_in_process(&mut self, query: usize) {
        let found = self.relocalization.as_ref().and_then(|r| {
            let premap_index = r.scan_context.as_ref()?;
            self.scan_context_index
                .as_ref()?
                .query_premap(query, premap_index)
                .map(|found| (premap_index.time(found.keyframe), found))
        });
        if let Some((time, found)) = found {
            let score = dimos_scan_context::closure_candidate::score_of_distance(found.distance);
            self.take_cross_map(query, time, found.yaw, score);
        }
    }

    /// Fit every waiting cross-map candidate and judge it: toward placing the premap while unplaced, else the yank gate.
    pub(crate) fn step_relocalization(&mut self) {
        let Some(inbox) = self
            .relocalization
            .as_mut()
            .map(|r| std::mem::take(&mut r.inbox))
        else {
            return;
        };
        for candidate in inbox {
            let fitted = self.fit_cross_map(&candidate);
            let time = self.scan_time;
            let relocalization = self.relocalization.as_mut().expect("checked above");
            let fit = match fitted {
                Err(outcome) => {
                    relocalization.events.push(RelocalizationEvent {
                        time,
                        source: candidate.query,
                        target: candidate.target,
                        outcome,
                        confidence: f64::NAN,
                        yank_stdevs: f64::NAN,
                        placement: [f64::NAN; 4],
                    });
                    continue;
                }
                Ok(fit) => fit,
            };
            if relocalization.placement.is_none() {
                self.hypothesize(fit, time);
            } else {
                self.judge_placed(fit, time);
            }
        }
    }

    /// The placement a fit implies from the live source's current map pose.
    fn implied(&self, fit: &CrossMapFit) -> (Mat3, Vec3) {
        let premap = &self.relocalization.as_ref().expect("premap").premap;
        let target = &premap.keyframes[fit.target];
        implied_placement(
            (
                &self.key_poses.rotation(fit.source),
                &self.key_poses.position(fit.source),
            ),
            (&fit.rotation, &fit.translation),
            (&target.rotation, &target.position),
        )
    }

    /// Unplaced: keep the fit as a hypothesis, then place the premap if enough separated fits agree.
    fn hypothesize(&mut self, fit: CrossMapFit, time: f64) {
        let implied = self.implied(&fit);
        let relocalization = self.relocalization.as_mut().expect("premap");
        relocalization.fits.push(fit);
        let index = relocalization.fits.len() - 1;
        relocalization.events.push(RelocalizationEvent {
            time,
            source: relocalization.fits[index].source,
            target: relocalization.fits[index].target,
            outcome: "hypothesis",
            confidence: relocalization.fits[index].confidence,
            yank_stdevs: f64::NAN,
            placement: placement_row(&implied),
        });
        let Some((anchors, best)) = self.agreeing_set() else {
            return;
        };
        let (rotation, translation) =
            self.implied(&self.relocalization.as_ref().expect("premap").fits[best]);
        // the map is gravity-aligned: the placement keeps the yaw (its tilt is the fit's noise)
        let rotation = mat3::rot_z(yaw_of(&rotation));
        let relocalization = self.relocalization.as_mut().expect("premap");
        relocalization.placement = Some(Placement {
            rotation,
            translation,
            first_rotation: rotation,
            first_translation: translation,
            accepted_time: time,
        });
        relocalization.version += 1;
        for &a in &anchors {
            let fit = &relocalization.fits[a];
            relocalization.events.push(RelocalizationEvent {
                time,
                source: fit.source,
                target: fit.target,
                outcome: "anchor",
                confidence: fit.confidence,
                yank_stdevs: f64::NAN,
                placement: [f64::NAN; 4],
            });
        }
        eprintln!(
            "gsc_pgo: premap {:?} placed at x {:.2} y {:.2} z {:.2} yaw {:.1} deg by {} agreeing cross-map fits",
            relocalization.premap.name,
            translation[0],
            translation[1],
            translation[2],
            yaw_of(&rotation).to_degrees(),
            anchors.len()
        );
        relocalization.anchors = anchors;
    }

    /// The fits that place the premap, and the most confident of them; None until enough separated fits agree.
    fn agreeing_set(&self) -> Option<(Vec<usize>, usize)> {
        let relocalization = self.relocalization.as_ref()?;
        let probability = self.config.relocalization_accept_probability();
        let fits: Vec<PlanarFit> = relocalization
            .fits
            .iter()
            .map(|fit| {
                let target = &relocalization.premap.keyframes[fit.target];
                PlanarFit::new(
                    fit,
                    (
                        &self.key_poses.rotation(fit.source),
                        &self.key_poses.position(fit.source),
                    ),
                    (&target.rotation, &target.position),
                )
            })
            .collect();
        let reach = self.mean_reach();
        let separated = |a: usize, b: usize| {
            let (sa, sb) = (fits[a].source_xy, fits[b].source_xy);
            ((sa[0] - sb[0]).powi(2) + (sa[1] - sb[1]).powi(2)).sqrt() > reach
        };
        // each pair judged once, every live source's drift model built once (both cost a pass over the keyframes)
        let cutoff = crate::solve::landmarks::chi2_inverse(probability, 3);
        let snapshot = self.overlap_snapshot();
        let inputs = snapshot.inputs();
        let estimate = self.odometry_error_estimate();
        let step = crate::solve::edges::mean_step_variances(&self.key_poses, &self.config);
        let models = std::cell::RefCell::new(std::collections::HashMap::new());
        let judged = std::cell::RefCell::new(std::collections::HashMap::new());
        let consistent = |a: usize, b: usize| -> bool {
            // `f`'s placement judged at `g`'s point: not symmetric
            let key = (a, b);
            if let Some(&verdict) = judged.borrow().get(&key) {
                return verdict;
            }
            let (newer, older) = (
                fits[a].source.max(fits[b].source),
                fits[a].source.min(fits[b].source),
            );
            let position = models
                .borrow_mut()
                .entry(newer)
                .or_insert_with(|| inputs.overlap_model(newer))
                .as_ref()
                .map(|model| model.relative(older));
            let drift = live_drift_of(newer - older, &step, &estimate, position);
            let verdict = mahalanobis_squared(&fits[a], &fits[b], &drift) <= cutoff;
            judged.borrow_mut().insert(key, verdict);
            verdict
        };
        let mut order: Vec<usize> = (0..fits.len()).collect();
        order.sort_by(|&a, &b| {
            relocalization.fits[b]
                .confidence
                .total_cmp(&relocalization.fits[a].confidence)
        });
        let mut best: Option<(f64, Vec<usize>, Vec<usize>)> = None;
        for &seed in &order {
            let mut chosen = vec![seed];
            let mut agreeing = vec![seed];
            for &other in order.iter().filter(|&&o| o != seed) {
                if !chosen.iter().all(|&c| consistent(c, other)) {
                    continue;
                }
                agreeing.push(other);
                if chosen.iter().all(|&c| separated(c, other)) {
                    chosen.push(other);
                }
            }
            // every chosen fit wrong at once is the only way an agreeing set of separated fits places it wrongly
            let wrong: f64 = chosen
                .iter()
                .map(|&c| 1.0 - relocalization.fits[c].confidence)
                .product();
            if chosen.len() >= 2
                && wrong <= 1.0 - probability
                && best.as_ref().is_none_or(|(w, _, _)| wrong < *w)
            {
                best = Some((wrong, chosen, agreeing));
            }
        }
        let (_, chosen, agreeing) = best?;
        Some((agreeing, chosen[0]))
    }

    /// Placed: the fit's yank against the joint graph sets its evidence bar; a passing fit is committed for GNC.
    fn judge_placed(&mut self, fit: CrossMapFit, time: f64) {
        let implied = self.implied(&fit);
        let relocalization = self.relocalization.as_ref().expect("premap");
        let (target_rotation, target_position) =
            relocalization.map_pose(fit.target).expect("placed");
        // innovation: the measured source position against where the joint graph has it, in map axes
        let to_target = invert((&target_rotation, &target_position));
        let predicted = compose(
            (&to_target.0, &to_target.1),
            (
                &self.key_poses.rotation(fit.source),
                &self.key_poses.position(fit.source),
            ),
        );
        let innovation =
            mat3::mat_vec(&target_rotation, &mat3::sub(&fit.translation, &predicted.1));
        // its uncertainty: both fits' translation noise and the live odometry from the nearest kept cross-map fit's source
        let kept: Vec<usize> = relocalization
            .anchors
            .iter()
            .copied()
            .chain(
                relocalization
                    .closures
                    .iter()
                    .zip(&relocalization.closure_weights)
                    .filter(|(_, &w)| w.is_nan() || w > 0.5)
                    .map(|(&c, _)| c),
            )
            .collect();
        let nearest = kept
            .iter()
            .copied()
            .min_by_key(|&k| relocalization.fits[k].source.abs_diff(fit.source))
            .expect("a placed premap has anchors");
        let in_map = |noise: &Noise, rotation: &Mat3| -> Mat3 {
            let block: Mat3 =
                std::array::from_fn(|i| std::array::from_fn(|j| noise.covariance[3 + i][3 + j]));
            mat3::mat_mul(&mat3::mat_mul(rotation, &block), &mat3::transpose(rotation))
        };
        let anchor = &relocalization.fits[nearest];
        let anchor_rotation = relocalization.map_pose(anchor.target).expect("placed").0;
        let covariance = mat3::add_mat(
            &mat3::add_mat(
                &in_map(&fit.noise, &target_rotation),
                &in_map(&anchor.noise, &anchor_rotation),
            ),
            &self.live_drift(fit.source, anchor.source).1,
        );
        let yank_stdevs = crate::yank_gate::yank_stdevs(&innovation, &covariance);
        // the keep rate of the cross-map closures GNC judged (Laplace's rule)
        let judged: Vec<bool> = relocalization
            .closure_weights
            .iter()
            .filter(|w| !w.is_nan())
            .map(|&w| w > 0.5)
            .collect();
        let keep_rate =
            (judged.iter().filter(|&&k| k).count() as f64 + 1.0) / (judged.len() as f64 + 2.0);
        let required = crate::yank_gate::place_cost(&self.config, yank_stdevs, keep_rate);
        let passed = fit.likelihood_ratio.max(0.0) >= required;
        let relocalization = self.relocalization.as_mut().expect("premap");
        relocalization.events.push(RelocalizationEvent {
            time,
            source: fit.source,
            target: fit.target,
            outcome: if passed { "accepted" } else { "yank_reject" },
            confidence: fit.confidence,
            yank_stdevs,
            placement: placement_row(&implied),
        });
        if passed {
            relocalization.fits.push(fit);
            relocalization.closures.push(relocalization.fits.len() - 1);
            relocalization.closure_weights.push(f64::NAN);
        }
    }

    /// The live odometry's uncertainty between keyframes `a` and `b`: (yaw variance, position covariance m²).
    pub(crate) fn live_drift(&self, a: usize, b: usize) -> (f64, Mat3) {
        let (newer, older) = (a.max(b), a.min(b));
        let estimate = self.odometry_error_estimate();
        let step = crate::solve::edges::mean_step_variances(&self.key_poses, &self.config);
        let snapshot = self.overlap_snapshot();
        let position = snapshot
            .inputs()
            .overlap_model(newer)
            .map(|model| model.relative(older));
        live_drift_of(newer - older, &step, &estimate, position)
    }

    /// ICP of live keyframe `query` onto premap keyframe `target`'s submap (in its frame), through the live search's gates.
    fn fit_cross_map(&self, candidate: &CrossMapCandidate) -> Result<CrossMapFit, &'static str> {
        let relocalization = self.relocalization.as_ref().expect("premap");
        let premap = &relocalization.premap;
        let config = &self.config;
        let resolution = config.submap_resolution;
        let body = self
            .key_poses
            .body_cloud(candidate.query)
            .ok_or("no_cloud")?;
        let source = self
            .keyframe_clouds
            .get(candidate.query, &body)
            .voxelized(resolution)
            .clone();
        // the target submap: the premap keyframes around the target, in the target's frame
        let half_range = config.target_half_range(1);
        let target_pose = &premap.keyframes[candidate.target];
        let to_target = invert((&target_pose.rotation, &target_pose.position));
        let mut target_cloud = PointCloud::new();
        for k in candidate.target.saturating_sub(half_range)
            ..=(candidate.target + half_range).min(premap.keyframes.len() - 1)
        {
            let keyframe = &premap.keyframes[k];
            let Some(cloud) = &keyframe.cloud else {
                continue;
            };
            let (rotation, translation) = compose(
                (&to_target.0, &to_target.1),
                (&keyframe.rotation, &keyframe.position),
            );
            target_cloud.extend(transform_cloud(
                relocalization.clouds.get(k, cloud).voxelized(resolution),
                &rotation,
                &translation,
            ));
        }
        let target_cloud = voxel_downsample(&target_cloud, resolution);
        if source.len() < 3 || target_cloud.len() < 3 {
            return Err("icp_reject");
        }
        let target_tree = KdTree::build(&target_cloud, config.kd_tree_leaf_points);
        let source_tree = KdTree::build(&source, config.kd_tree_leaf_points);
        let samples = config.closure_likelihood_width_samples;
        let thickness = [
            connection_fit::noise_and_spacing(&source, &source_tree, samples).0,
            connection_fit::noise_and_spacing(&target_cloud, &target_tree, samples).0,
        ];
        // as the live search's single fit (`ClosureSearch::point_variance`, `fitness_gate`, `seed_correspondence_distance`)
        let target_grid = config.closure_icp_target_resolution_m.max(resolution);
        let floor = connection_fit::quantization_floor(target_grid, resolution, 0.0)[3];
        let point_variance = floor + thickness[0].powi(2) + thickness[1].powi(2);
        let inliers =
            crate::solve::landmarks::chi2_inverse(config.closure_gnc_inlier_probability, 3)
                * point_variance;
        let gate = connection_fit::FitnessGate {
            variance: point_variance,
            probability: config.closure_gnc_inlier_probability,
        };
        let reach = self.mean_reach();
        let half_sector = (std::f64::consts::PI / config.scan_context_num_sectors.max(1) as f64)
            .min(std::f64::consts::FRAC_PI_2);
        let icp = connection_fit::icp_thinned(
            &source,
            &target_cloud,
            &target_tree,
            &mat3::rot_z(candidate.yaw),
            &[0.0; 3],
            &IcpParams {
                max_iterations: config.closure_icp_max_iterations as usize,
                max_correspondence_distance: config.closure_search_radius
                    + 2.0 * reach * half_sector.sin(),
                inlier_squared_distance: inliers,
                point_to_plane: config.closure_icp_point_to_plane,
                settled_motion: floor.sqrt(),
            },
            config.closure_icp_early_stop.then_some(&gate),
            config.closure_icp_target_resolution_m,
            config.kd_tree_leaf_points,
        );
        if !icp.converged || !gate.passes(&icp) {
            return Err("icp_reject");
        }
        let (rotation, translation) = if config.planar_pose_graph {
            crate::keyframes::planar(&icp.rotation, &icp.translation)
        } else {
            (icp.rotation, icp.translation)
        };
        let noise = Noise::isotropic(icp.inlier_mean_square()).ok_or("icp_reject")?;
        let information = crate::closure_check::alignment_memo::closure_information(
            &icp.information.ok_or("icp_reject")?,
            (&mat3::identity(), &[0.0; 3]),
            (&rotation, &translation),
        );
        let fit_noise = connection_fit::closure_noise(
            &information,
            &connection_fit::quantization_floor(target_grid, resolution, reach),
        )
        .ok_or("icp_reject")?;
        if !(connection_fit::weakest_translation_sd(&fit_noise) <= config.closure_search_radius) {
            return Err("degeneracy_reject");
        }
        let moved = transform_cloud(&source, &icp.rotation, &icp.translation);
        let (likelihood_ratio, _, _) = connection_fit::likelihood_ratio(
            &moved,
            &target_cloud,
            &target_tree,
            reach,
            inliers,
            samples,
            None,
            config.kd_tree_leaf_points,
        );
        Ok(CrossMapFit {
            source: candidate.query,
            target: candidate.target,
            rotation,
            translation,
            noise,
            fit_noise,
            likelihood_ratio,
            confidence: 1.0 - (-likelihood_ratio.max(0.0)).exp(),
        })
    }

    /// What a placed premap adds to a solve, as its cost estimate counts it (`solve_estimate_scans`); zero while unplaced.
    pub(crate) fn premap_solve_size(&self) -> PremapSolveSize {
        let Some(r) = self
            .relocalization
            .as_ref()
            .filter(|r| r.placement.is_some())
        else {
            return PremapSolveSize::default();
        };
        PremapSolveSize {
            nodes: r.premap.keyframes.len(),
            // saved loops, anchors and later cross-map closures are loops; saved odometry edges count with the nodes
            closures: r.premap.loop_edges.len() + r.anchors.len() + r.closures.len(),
            rejected: r.closure_weights.iter().filter(|&&w| w <= 0.5).count(),
        }
    }
    /// Whether an anchor or cross-map closure arrived after the newest solve started.
    pub(crate) fn relocalization_unsolved(&self) -> bool {
        self.relocalization.as_ref().is_some_and(|r| {
            r.placement.is_some() && (r.anchors.len(), r.closures.len()) != r.dispatched
        })
    }

    /// A solve's premap part (starts, saved + anchor edges, GNC closures, sightings); `node`: keyframe -> (node, offset), `start`: node pose.
    pub(crate) fn premap_solve_inputs(
        &self,
        live_nodes: usize,
        node: &dyn Fn(usize) -> (usize, (Mat3, Vec3)),
        start: &dyn Fn(usize) -> (Mat3, Vec3),
        landmark_ids: &mut Vec<u64>,
    ) -> Option<PremapSolveInputs> {
        let relocalization = self.relocalization.as_ref()?;
        relocalization.placement?;
        let premap = relocalization.premap.clone();
        let base = live_nodes;
        // a cross-map fit as an edge premap target -> live node (the source carried into its node's frame)
        let edge = |fit: &CrossMapFit| -> Edge {
            let (to, offset) = node(fit.source);
            let back = invert((&offset.0, &offset.1));
            let (rotation, translation) =
                compose((&fit.rotation, &fit.translation), (&back.0, &back.1));
            Edge::correlated(base + fit.target, to, rotation, translation, fit.noise)
        };
        // the premap starts where the most confident anchor puts it from its live node's start pose
        let reference = relocalization.anchors.iter().copied().max_by(|&a, &b| {
            relocalization.fits[a]
                .confidence
                .total_cmp(&relocalization.fits[b].confidence)
        })?;
        let fit = &relocalization.fits[reference];
        let anchor_edge = edge(fit);
        let source_start = start(anchor_edge.to);
        let target = &premap.keyframes[fit.target];
        let (placement_rotation, placement_translation) = implied_placement(
            (&source_start.0, &source_start.1),
            (&anchor_edge.rotation, &anchor_edge.translation),
            (&target.rotation, &target.position),
        );
        let starts: Vec<(Mat3, Vec3)> = premap
            .keyframes
            .iter()
            .map(|k| {
                compose(
                    (&placement_rotation, &placement_translation),
                    (&k.rotation, &k.position),
                )
            })
            .collect();
        let seeds: Vec<(Mat3, Vec3)> = (0..premap.keyframes.len())
            .map(|k| relocalization.map_pose(k).expect("placed"))
            .collect();
        let shift = |e: &Edge| Edge {
            from: base + e.from,
            to: base + e.to,
            ..*e
        };
        let odometry: Vec<Edge> = premap
            .odometry_edges
            .iter()
            .chain(&premap.loop_edges)
            .map(shift)
            .chain(
                relocalization
                    .anchors
                    .iter()
                    .map(|&a| edge(&relocalization.fits[a])),
            )
            .collect();
        let closures: Vec<Edge> = relocalization
            .closures
            .iter()
            .map(|&c| edge(&relocalization.fits[c]))
            .collect();
        // a premap landmark a live sighting shares bridges the maps; one no live sighting has would only add a free point
        let sightings = premap
            .landmarks
            .iter()
            .filter_map(|landmark| {
                let index = landmark_ids.iter().position(|&id| id == landmark.id)?;
                let (k, position, covariance) = premap.landmark_in_keyframe(landmark)?;
                Some(crate::solve::LandmarkSighting::point(
                    base + k,
                    index,
                    position,
                    covariance,
                ))
            })
            .collect();
        Some(PremapSolveInputs {
            dispatched: (relocalization.anchors.len(), relocalization.closures.len()),
            starts,
            seeds,
            odometry,
            closures,
            sightings,
        })
    }

    /// Adopt a joint solve's premap part: map poses, closure verdicts, and the placement they imply.
    pub(crate) fn adopt_premap_solution(&mut self, solution: PremapSolution) {
        let Some(relocalization) = self.relocalization.as_mut() else {
            return;
        };
        let Some(placement) = relocalization.placement.as_mut() else {
            return;
        };
        for (weight, &verdict) in relocalization
            .closure_weights
            .iter_mut()
            .zip(&solution.closure_weights)
        {
            *weight = verdict;
        }
        // the yaw + translation that puts the premap's own poses on its solved ones, as a world-position frame's
        if let Some((yaw, translation)) = placement::align(
            &relocalization.premap,
            &solution.positions,
            self.config.world_position_yaw_min_spread_over_noise,
        ) {
            placement.rotation = mat3::rot_z(yaw);
            placement.translation = translation;
        }
        relocalization.solved = Some(Arc::new(solution));
        relocalization.version += 1;
    }
}

/// Split a joint solve's premap part off (its nodes past `live_nodes`, its closures past `live_closures`), on its thread.
pub(crate) fn split_premap(
    mut solution: crate::solve::Solution,
    live_nodes: usize,
    live_closures: usize,
) -> crate::solve::Solution {
    if solution.positions.len() <= live_nodes {
        return solution;
    }
    solution.premap = Some(PremapSolution {
        rotations: solution.rotations.split_off(live_nodes),
        positions: solution.positions.split_off(live_nodes),
        closure_weights: solution.closure_weights.split_off(live_closures),
    });
    solution.relative_position_covariance.truncate(live_nodes);
    if let Some(trace) = solution.trace.as_mut() {
        trace.closure_residuals.truncate(live_closures);
        trace.gnc_weights.truncate(live_closures);
    }
    solution
}

/// A placed premap's share of a solve's cost: its nodes, its loops, and the cross-map closures GNC rejected.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct PremapSolveSize {
    pub(crate) nodes: usize,
    pub(crate) closures: usize,
    pub(crate) rejected: usize,
}

/// What a solve adds for the premap (`premap_solve_inputs`).
pub(crate) struct PremapSolveInputs {
    /// Anchors and closures in it (`Relocalization::dispatched` once dispatched).
    pub(crate) dispatched: (usize, usize),
    pub(crate) starts: Vec<(Mat3, Vec3)>,
    pub(crate) seeds: Vec<(Mat3, Vec3)>,
    pub(crate) odometry: Vec<Edge>,
    pub(crate) closures: Vec<Edge>,
    pub(crate) sightings: Vec<crate::solve::LandmarkSighting>,
}

/// The live odometry's (yaw variance, position covariance) over `steps` keyframes: the overlap model's, else the mean step's.
fn live_drift_of(
    steps: usize,
    step: &[f64; 4],
    estimate: &[f64; 4],
    position: Option<Mat3>,
) -> (f64, Mat3) {
    let steps = steps as f64;
    let position = position.unwrap_or_else(|| {
        let xy = steps * step[0] * estimate[0];
        [[xy, 0.0, 0.0], [0.0, xy, 0.0], [0.0, 0.0, xy]]
    });
    (steps * step[2] * estimate[2], position)
}

/// x, y, z, yaw of a placement.
fn placement_row(placement: &(Mat3, Vec3)) -> [f64; 4] {
    [
        placement.1[0],
        placement.1[1],
        placement.1[2],
        yaw_of(&placement.0),
    ]
}

impl Config {
    /// The premap's tf frame: `premap_frame`, else `map/<name>` (as the relocalization module names a named map).
    pub fn premap_frame_name(&self, name: &str) -> String {
        if self.premap_frame.is_empty() {
            format!("map/{name}")
        } else {
            self.premap_frame.clone()
        }
    }
    /// `relocalization_accept_probability`, 0 = `closure_gnc_inlier_probability`.
    pub fn relocalization_accept_probability(&self) -> f64 {
        if self.relocalization_accept_probability > 0.0 {
            self.relocalization_accept_probability
        } else {
            self.closure_gnc_inlier_probability
        }
    }
    /// Take a premap's scan context settings, so this run's descriptors compare with its.
    pub fn adopt_premap_scan_context(&mut self, settings: &premap::PremapScanContext) {
        self.scan_context_num_rings = settings.num_rings;
        self.scan_context_num_sectors = settings.num_sectors;
        self.scan_context_max_range_m = settings.max_range_m;
        self.scan_context_lidar_height_m = settings.lidar_height_m;
        self.scan_context_top_k = settings.top_k;
        self.scan_context_match_threshold = settings.match_threshold;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A GscPgo with an empty premap "v1" in `mode`.
    fn with_premap(mode: PremapTfMode) -> GscPgo {
        let mut pgo = GscPgo::new(Config {
            premap_tf_mode: mode,
            ..Config::default()
        });
        pgo.load_premap(Premap {
            name: "v1".into(),
            ..Premap::default()
        });
        pgo
    }

    /// Place it at `first`, then let a solve correct it to `current`.
    fn place(pgo: &mut GscPgo, first: (Mat3, Vec3), current: (Mat3, Vec3)) {
        pgo.relocalization.as_mut().unwrap().placement = Some(Placement {
            rotation: current.0,
            translation: current.1,
            first_rotation: first.0,
            first_translation: first.1,
            accepted_time: 0.0,
        });
    }

    /// premap_only: nothing while unplaced, then map -> map/v1 at the current placement (it follows corrections).
    #[test]
    fn premap_only_publishes_the_current_placement() {
        let mut pgo = with_premap(PremapTfMode::PremapOnly);
        assert!(pgo.premap_transforms("map", "world").is_empty());
        let (first, current) = (
            (mat3::rot_z(0.5), [1.0, 2.0, 0.0]),
            (mat3::rot_z(0.52), [1.3, 2.1, 0.0]),
        );
        place(&mut pgo, first, current);
        let tf = pgo.premap_transforms("map", "world");
        assert_eq!(tf.len(), 1);
        assert_eq!((tf[0].0.as_str(), tf[0].1.as_str()), ("map", "map/v1"));
        assert_eq!((tf[0].2, tf[0].3), current);
    }

    /// relocalization_module: world -> map identity unplaced; then world -> map/v1 stays at the first placement, corrections move world -> map.
    #[test]
    fn relocalization_module_keeps_the_premap_and_moves_the_map() {
        let mut pgo = with_premap(PremapTfMode::RelocalizationModule);
        let unplaced = pgo.premap_transforms("map", "world");
        assert_eq!(unplaced.len(), 1);
        assert_eq!(
            (unplaced[0].0.as_str(), unplaced[0].1.as_str()),
            ("world", "map")
        );
        assert_eq!((unplaced[0].2, unplaced[0].3), (mat3::identity(), [0.0; 3]));
        let (first, current) = (
            (mat3::rot_z(0.5), [1.0, 2.0, 0.0]),
            (mat3::rot_z(0.52), [1.3, 2.1, 0.0]),
        );
        place(&mut pgo, first, first);
        let at_first = pgo.premap_transforms("map", "world");
        assert_eq!(
            (at_first[0].0.as_str(), at_first[0].1.as_str()),
            ("world", "map/v1")
        );
        assert_eq!((at_first[0].2, at_first[0].3), first);
        assert!(
            mat3::norm(&at_first[1].3) < 1e-12
                && mat3::angular_distance(&at_first[1].2, &mat3::identity()) < 1e-12
        );
        place(&mut pgo, first, current);
        let corrected = pgo.premap_transforms("map", "world");
        assert_eq!((corrected[0].2, corrected[0].3), first);
        assert_eq!(
            (corrected[1].0.as_str(), corrected[1].1.as_str()),
            ("world", "map")
        );
        let map_back = invert((&corrected[1].2, &corrected[1].3));
        let premap_in_map = compose(
            (&map_back.0, &map_back.1),
            (&corrected[0].2, &corrected[0].3),
        );
        assert!(mat3::norm(&mat3::sub(&premap_in_map.1, &current.1)) < 1e-12);
        assert!(mat3::angular_distance(&premap_in_map.0, &current.0) < 1e-12);
    }
}

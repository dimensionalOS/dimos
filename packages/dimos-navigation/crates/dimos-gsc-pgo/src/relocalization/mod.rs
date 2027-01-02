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

//! Relocalization against a premap: cross-map fits (`fit`) place it once enough far-apart ones agree (`placement`), later fits are closures gated by `yank_gate::place_cost`, and the solve carries its keyframes after the live ones.

#[cfg(feature = "native")]
pub mod load;
pub mod placement;
pub mod premap;
#[cfg(feature = "native")]
pub mod premap_file;

use std::sync::Arc;

use crate::closure_check::clouds::KeyframeClouds;
use crate::closure_check::connection_fit::{self, IcpParams};
use crate::config::{Config, PremapTfMode};
use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::{transform_cloud, voxel_downsample, KdTree, PointCloud};
use crate::relocalization::placement::{
    implied_placement, mahalanobis_squared, xy_block, Hypothesis, PlanarFit, TagMatch,
};
use crate::relocalization::premap::Premap;
use crate::solve::{Edge, Noise};
use crate::state::GscPgo;

/// A cross-map candidate waiting to be fitted: live query keyframe, premap keyframe, scan context's yaw seed and score.
#[derive(Clone, Debug)]
pub struct CrossMapCandidate {
    pub query: usize,
    pub target: usize,
    pub yaw: f64,
    pub score: f64,
    /// The source's walked matches in the premap by rank (premap keyframe, yaw seed): its look-alike places.
    pub look_alikes: Vec<(usize, f64)>,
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
    /// The fit as the placement test reads it, its height offset (live minus premap z) and that offset's variance.
    pub fit: Option<(PlanarFit, f64, f64)>,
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
    pub(crate) inbox: Vec<CrossMapCandidate>,
    pub(crate) fits: Vec<CrossMapFit>,
    pub(crate) placement: Option<Placement>,
    /// Fits that placed the premap (kept like odometry), and later ones committed as closures with GNC's verdicts (NaN unjudged).
    pub(crate) anchors: Vec<usize>,
    pub(crate) closures: Vec<usize>,
    pub(crate) closure_weights: Vec<f64>,
    /// Tag sightings that helped place the premap: their live keyframe and the tag's position covariance in the map (m²).
    pub(crate) tag_anchors: Vec<(usize, Mat3)>,
    /// Live tag sightings already offered to the placement search.
    pub(crate) sightings_considered: usize,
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
            inbox: Vec::new(),
            fits: Vec::new(),
            placement: None,
            anchors: Vec::new(),
            closures: Vec::new(),
            closure_weights: Vec::new(),
            tag_anchors: Vec::new(),
            sightings_considered: 0,
            dispatched: (0, 0),
            solved: None,
            events: Vec::new(),
            version: 0,
        }
    }
    /// Premap keyframe `keyframe_index`'s pose in the map frame now: the newest solve's, else the placement's; None while unplaced.
    pub fn map_pose(&self, keyframe_index: usize) -> Option<(Mat3, Vec3)> {
        if let Some(solved) = &self.solved {
            return Some((
                solved.rotations[keyframe_index],
                solved.positions[keyframe_index],
            ));
        }
        let placement = self.placement?;
        let keyframe = &self.premap.keyframes[keyframe_index];
        Some(compose(
            (&placement.rotation, &placement.translation),
            (&keyframe.rotation, &keyframe.position),
        ))
    }
}

/// pose_a * pose_b for poses (rotation, translation).
pub(crate) fn compose(pose_a: (&Mat3, &Vec3), pose_b: (&Mat3, &Vec3)) -> (Mat3, Vec3) {
    (
        mat3::mat_mul(pose_a.0, pose_b.0),
        mat3::add(&mat3::mat_vec(pose_a.0, pose_b.1), pose_a.1),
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
    /// Relocalize against `premap` (before the first scan); its scan context grid becomes this run's, as the module's must.
    pub fn load_premap(&mut self, premap: Premap) {
        if let Some(settings) = premap.scan_context {
            self.config.adopt_premap_scan_context(&settings);
        }
        self.relocalization = Some(Relocalization::new(premap));
    }
    /// Each premap keyframe's data time and place-recognition cloud (body frame, aggregated), for the scan_context module.
    pub fn premap_place_recognition_clouds(&self) -> Vec<(f64, Option<Arc<PointCloud>>)> {
        let Some(relocalization) = &self.relocalization else {
            return Vec::new();
        };
        let premap = &relocalization.premap;
        let clouds = premap.place_recognition_clouds(
            self.config.target_half_range(1),
            self.config.submap_resolution,
        );
        premap
            .keyframes
            .iter()
            .map(|keyframe| keyframe.time)
            .zip(clouds)
            .collect()
    }
    /// The premap, if one is loaded.
    pub fn premap(&self) -> Option<&Premap> {
        self.relocalization
            .as_ref()
            .map(|relocalization| &*relocalization.premap)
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
                .filter_map(|keyframe| relocalization.map_pose(keyframe))
                .collect(),
        )
    }
    /// What happened to each cross-map candidate so far, in order.
    pub fn relocalization_events(&self) -> &[RelocalizationEvent] {
        self.relocalization
            .as_ref()
            .map_or(&[], |relocalization| relocalization.events.as_slice())
    }
    /// Bumped whenever the premap's map poses change.
    pub fn premap_version(&self) -> u64 {
        self.relocalization
            .as_ref()
            .map_or(0, |relocalization| relocalization.version)
    }
    /// The cross-map closures committed after placement and GNC's verdict on each (NaN unjudged), and the anchor count.
    pub fn premap_closure_report(&self) -> (usize, Vec<f64>) {
        self.relocalization
            .as_ref()
            .map_or((0, Vec::new()), |relocalization| {
                (
                    relocalization.anchors.len(),
                    relocalization.closure_weights.clone(),
                )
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

    /// Stage 2's cross-map half: take a source's cross-map candidates (and walked look-alikes) for `query`.
    pub(crate) fn take_cross_map(
        &mut self,
        query: usize,
        match_time: f64,
        yaw: f64,
        score: f64,
        look_alikes: &[(f64, f64)],
    ) {
        let cap = crate::yank_gate::look_alike_cap(
            self.config.scan_context_top_k.max(0) as usize,
            self.look_alike_pressure(),
        );
        let Some(relocalization) = self.relocalization.as_mut() else {
            return;
        };
        // no yaw seeds as none
        let seed = |yaw: f64| if yaw.is_nan() { 0.0 } else { yaw };
        if let Some(target) = relocalization.premap.keyframe_at(match_time) {
            let look_alikes = look_alikes
                .iter()
                .take(cap)
                .filter_map(|&(time, yaw)| {
                    Some((relocalization.premap.keyframe_at(time)?, seed(yaw)))
                })
                .collect();
            relocalization.inbox.push(CrossMapCandidate {
                query,
                target,
                yaw: seed(yaw),
                score,
                look_alikes,
            });
        }
    }
    /// Fit every waiting cross-map candidate and judge it: toward placing the premap while unplaced, else the yank gate.
    pub(crate) fn step_relocalization(&mut self) {
        let Some(inbox) = self
            .relocalization
            .as_mut()
            .map(|relocalization| std::mem::take(&mut relocalization.inbox))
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
                        fit: None,
                    });
                    continue;
                }
                Ok(fit) => fit,
            };
            let placed = relocalization.placement.is_some();
            // its look-alike places in the premap lower its odds, as the live gate's do
            let look_alikes = self.look_alike_terms(&candidate);
            if !placed {
                // unplaced, no place has a prior cost: the confidence is the odds against the look-alikes and none
                let odds = crate::extension::log_posterior_odds(
                    fit.likelihood_ratio.max(0.0),
                    &look_alikes,
                );
                let fit = CrossMapFit {
                    confidence: 1.0 - (-odds.max(0.0)).exp(),
                    ..fit
                };
                self.hypothesize(fit, time);
            } else {
                self.judge_placed(fit, &look_alikes, time);
            }
        }
        // a new tag sighting of a premap landmark is placement evidence too, once odometry has reached its time
        let scan_time = self.scan_time;
        let sightings = self
            .landmark_sightings
            .iter()
            .filter(|sighting| sighting.0 <= scan_time)
            .count();
        let relocalization = self.relocalization.as_mut().expect("checked above");
        if relocalization.placement.is_none() && sightings != relocalization.sightings_considered {
            relocalization.sightings_considered = sightings;
            if !relocalization.premap.landmarks.is_empty() {
                self.try_place(self.scan_time);
            }
        }
    }

    /// Live tag sightings of landmarks the premap placed, each with the premap's position of that tag (mean of its sightings).
    pub(crate) fn tag_matches(&self) -> Vec<TagMatch> {
        let Some(relocalization) = self.relocalization.as_ref() else {
            return Vec::new();
        };
        let premap = &relocalization.premap;
        let mut by_id: std::collections::BTreeMap<u64, (Vec3, Mat3, usize)> = Default::default();
        for landmark in &premap.landmarks {
            let entry = by_id
                .entry(landmark.id)
                .or_insert(([0.0; 3], [[0.0; 3]; 3], 0));
            entry.0 = mat3::add(&entry.0, &landmark.position);
            entry.1 = mat3::add_mat(&entry.1, &landmark.covariance);
            entry.2 += 1;
        }
        let default = self.config.landmark_inlier_probability;
        self.landmark_sightings
            .iter()
            .filter_map(
                |&(time, id, rotation, position, information, inlier_probability)| {
                    let (sum, covariance_sum, count) = by_id.get(&id)?;
                    let (keyframe, _, body, information) =
                        self.sighting_from_keyframe(time, &rotation, &position, &information)?;
                    let position_information: Mat3 = std::array::from_fn(|row| {
                        std::array::from_fn(|column| information[3 + row][3 + column])
                    });
                    let body_covariance = mat3::inverse(&position_information)?;
                    let (rotation, translation) = self.key_poses.global(keyframe);
                    let live = mat3::add(&mat3::mat_vec(&rotation, &body), &translation);
                    let live_covariance = mat3::mat_mul(
                        &mat3::mat_mul(&rotation, &body_covariance),
                        &mat3::transpose(&rotation),
                    );
                    let sighting_count = *count as f64;
                    // the premap's sightings of it averaged; each keeps its own spread (no averaging down)
                    let premap_covariance = covariance_sum.map(|row| {
                        row.map(|covariance_component| covariance_component / sighting_count)
                    });
                    let resolved_inlier_probability =
                        crate::solve::landmarks::inlier_probability_or(inlier_probability, default);
                    Some(TagMatch {
                        source: keyframe,
                        id,
                        live,
                        live_covariance: xy_block(&live_covariance),
                        premap: sum.map(|position_component| position_component / sighting_count),
                        premap_covariance: xy_block(&premap_covariance),
                        wrong: 1.0 - resolved_inlier_probability,
                    })
                },
            )
            .collect()
    }

    /// A fit as the placement test reads it, with its height offset (live minus premap z) and that offset's variance.
    fn fit_record(&self, fit: &CrossMapFit) -> (PlanarFit, f64, f64) {
        let premap = &self.relocalization.as_ref().expect("premap").premap;
        let target = &premap.keyframes[fit.target];
        let source = (
            self.key_poses.rotation(fit.source),
            self.key_poses.position(fit.source),
        );
        let planar = PlanarFit::new(
            fit,
            (&source.0, &source.1),
            (&target.rotation, &target.position),
        );
        let in_premap = compose(
            (&target.rotation, &target.position),
            (&fit.rotation, &fit.translation),
        );
        (
            planar,
            source.1[2] - in_premap.1[2],
            fit.fit_noise.covariance[5][5],
        )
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
        let record = self.fit_record(&fit);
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
            fit: Some(record),
        });
        self.try_place(time);
    }

    /// Place the premap if enough separated cross-map fits and tag sightings agree on one placement.
    fn try_place(&mut self, time: f64) {
        let Some(found) = self.agreeing_set() else {
            return;
        };
        // the map is gravity-aligned: the placement keeps the yaw (its tilt is the fit's noise)
        let (rotation, translation) = found.placement;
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
        for &anchor_index in &found.anchors {
            let fit = &relocalization.fits[anchor_index];
            relocalization.events.push(RelocalizationEvent {
                time,
                source: fit.source,
                target: fit.target,
                outcome: "anchor",
                confidence: fit.confidence,
                yank_stdevs: f64::NAN,
                placement: [f64::NAN; 4],
                fit: None,
            });
        }
        eprintln!(
            "gsc_pgo: premap {:?} placed at x {:.2} y {:.2} z {:.2} yaw {:.1} deg by {} agreeing cross-map fits and {} tag sightings ({} tags)",
            relocalization.premap.name,
            translation[0],
            translation[1],
            translation[2],
            yaw_of(&rotation).to_degrees(),
            found.anchors.len(),
            found.tags.len(),
            found.tags.iter().map(|tag| tag.id).collect::<std::collections::BTreeSet<_>>().len(),
        );
        relocalization.anchors = found.anchors;
        relocalization.tag_anchors = found
            .tags
            .iter()
            .map(|tag| {
                let [[live_xx, live_xy], [live_yx, live_yy]] = tag.live_covariance;
                let [[premap_xx, premap_xy], [premap_yx, premap_yy]] = tag.premap_covariance;
                (
                    tag.source,
                    [
                        [live_xx + premap_xx, live_xy + premap_xy, 0.0],
                        [live_yx + premap_yx, live_yy + premap_yy, 0.0],
                        [0.0, 0.0, 0.0],
                    ],
                )
            })
            .collect();
    }

    /// The fits and tag sightings that place the premap, and the placement; None until enough separated ones agree.
    fn agreeing_set(&self) -> Option<Agreement> {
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
        let tags = self.tag_matches();
        // items: the fits, then the tag sightings
        let (count_fits, count) = (fits.len(), fits.len() + tags.len());
        let source = |item_index: usize| {
            if item_index < count_fits {
                fits[item_index].source
            } else {
                tags[item_index - count_fits].source
            }
        };
        let xy = |item_index: usize| -> [f64; 2] {
            if item_index < count_fits {
                fits[item_index].source_xy
            } else {
                [
                    tags[item_index - count_fits].live[0],
                    tags[item_index - count_fits].live[1],
                ]
            }
        };
        let separation = if self.config.relocalization_separation_m > 0.0 {
            self.config.relocalization_separation_m
        } else {
            self.mean_reach()
        };
        let separated = |item_a: usize, item_b: usize| {
            let (first_xy, second_xy) = (xy(item_a), xy(item_b));
            ((first_xy[0] - second_xy[0]).powi(2) + (first_xy[1] - second_xy[1]).powi(2)).sqrt()
                > separation
        };
        // each pair judged once, every live source's drift model built once (both cost a pass over the keyframes)
        let (cutoff, tag_cutoff) = (
            crate::solve::landmarks::chi2_inverse(probability, 3),
            crate::solve::landmarks::chi2_inverse(probability, 2),
        );
        let snapshot = self.overlap_snapshot();
        let inputs = snapshot.inputs();
        let step = crate::solve::edges::mean_step_variances(&self.key_poses, &self.config);
        let models = std::cell::RefCell::new(std::collections::HashMap::new());
        let drift = |keyframe_a: usize, keyframe_b: usize| -> (f64, Mat3) {
            let (newer, older) = (keyframe_a.max(keyframe_b), keyframe_a.min(keyframe_b));
            let position = models
                .borrow_mut()
                .entry(newer)
                .or_insert_with(|| inputs.overlap_model(newer))
                .as_ref()
                .map(|model| model.relative(older));
            live_drift_of(newer - older, &step, position)
        };
        let judged = std::cell::RefCell::new(std::collections::HashMap::new());
        let consistent = |fit_a: usize, fit_b: usize| -> bool {
            // the first's placement judged at the second's point: not symmetric
            let key = (fit_a, fit_b);
            if let Some(&verdict) = judged.borrow().get(&key) {
                return verdict;
            }
            let verdict = mahalanobis_squared(
                &fits[fit_a],
                &fits[fit_b],
                &drift(fits[fit_a].source, fits[fit_b].source),
            ) <= cutoff;
            judged.borrow_mut().insert(key, verdict);
            verdict
        };
        // fits by confidence, then tag sightings by their chance of being right
        let mut order: Vec<usize> = (0..count_fits).collect();
        order.sort_by(|&fit_a, &fit_b| {
            relocalization.fits[fit_b]
                .confidence
                .total_cmp(&relocalization.fits[fit_a].confidence)
        });
        let mut tag_order: Vec<usize> = (count_fits..count).collect();
        tag_order.sort_by(|&tag_index_a, &tag_index_b| {
            tags[tag_index_a - count_fits]
                .wrong
                .total_cmp(&tags[tag_index_b - count_fits].wrong)
        });
        order.extend(tag_order);
        // seeds: each fit's placement, and each pair of separated sightings of different tags
        let mut seeds: Vec<(Vec<usize>, Hypothesis)> = (0..count_fits)
            .map(|fit_index| (vec![fit_index], Hypothesis::of_fit(&fits[fit_index])))
            .collect();
        seeds.sort_by(|seed_a, seed_b| {
            relocalization.fits[seed_b.0[0]]
                .confidence
                .total_cmp(&relocalization.fits[seed_a.0[0]].confidence)
        });
        for tag_a in 0..tags.len() {
            for tag_b in tag_a + 1..tags.len() {
                let (item_a, item_b) = (count_fits + tag_a, count_fits + tag_b);
                if tags[tag_a].id == tags[tag_b].id || !separated(item_a, item_b) {
                    continue;
                }
                if let Some(hypothesis) = Hypothesis::of_tags(
                    &tags[tag_a],
                    &tags[tag_b],
                    &drift(tags[tag_a].source, tags[tag_b].source),
                ) {
                    seeds.push((vec![item_a, item_b], hypothesis));
                }
            }
        }
        let wrong_of = |chosen: &[usize]| -> f64 {
            // a tag counts once however often it was seen: all its sightings are wrong together if it is the wrong tag
            let mut tag_wrong: std::collections::BTreeMap<u64, f64> = Default::default();
            let mut product = 1.0;
            for &chosen_item in chosen {
                if chosen_item < count_fits {
                    product *= 1.0 - relocalization.fits[chosen_item].confidence;
                } else {
                    let tag = &tags[chosen_item - count_fits];
                    let entry = tag_wrong.entry(tag.id).or_insert(0.0);
                    *entry = entry.max(tag.wrong);
                }
            }
            product * tag_wrong.values().product::<f64>()
        };
        let mut best: Option<(f64, Vec<usize>, Vec<usize>, Hypothesis)> = None;
        for (seed, hypothesis) in &seeds {
            let from_fit = seed.len() == 1;
            let mut chosen = seed.clone();
            let mut agreeing = seed.clone();
            for &other in order.iter().filter(|item| !seed.contains(item)) {
                let agrees = if other < count_fits {
                    // a fit agrees with every chosen fit (and with a tag seed's placement)
                    chosen
                        .iter()
                        .filter(|&&chosen_fit| chosen_fit < count_fits)
                        .all(|&chosen_fit| consistent(chosen_fit, other))
                        && (from_fit
                            || hypothesis.fit_squared(
                                &fits[other],
                                &drift(hypothesis.source, source(other)),
                            ) <= cutoff)
                } else {
                    hypothesis.tag_squared(
                        &tags[other - count_fits],
                        &drift(hypothesis.source, source(other)),
                    ) <= tag_cutoff
                };
                if !agrees {
                    continue;
                }
                agreeing.push(other);
                if chosen
                    .iter()
                    .all(|&chosen_item| separated(chosen_item, other))
                {
                    chosen.push(other);
                }
            }
            // every chosen fit or tag wrong at once is the only way an agreeing set of separated ones places it wrongly
            let wrong = wrong_of(&chosen);
            // the placement must be sure enough to close loops with: every chosen item's sd within the search radius
            let premap_point = |item_index: usize| -> [f64; 2] {
                if item_index < count_fits {
                    fits[item_index].premap_xy
                } else {
                    let tag = &tags[item_index - count_fits];
                    [tag.premap[0], tag.premap[1]]
                }
            };
            let sure = || {
                chosen.iter().all(|&chosen_item| {
                    let covariance = hypothesis.position_covariance_at(premap_point(chosen_item));
                    let drift = xy_block(&drift(hypothesis.source, source(chosen_item)).1);
                    placement::weakest_sd(&[
                        [
                            covariance[0][0] + drift[0][0],
                            covariance[0][1] + drift[0][1],
                        ],
                        [
                            covariance[1][0] + drift[1][0],
                            covariance[1][1] + drift[1][1],
                        ],
                    ]) <= self.config.closure_search_radius
                })
            };
            if chosen.len() >= 2
                && wrong <= 1.0 - probability
                && sure()
                && best
                    .as_ref()
                    .is_none_or(|(best_wrong, ..)| wrong < *best_wrong)
            {
                best = Some((wrong, chosen, agreeing, *hypothesis));
            }
        }
        let (_, _, agreeing, seed) = best?;
        // least-squares yaw + xy of every agreeing fit and tag; height = the z offsets weighed by their variance
        let agreeing_fits: Vec<PlanarFit> = agreeing
            .iter()
            .filter(|&&item_index| item_index < count_fits)
            .map(|&item_index| fits[item_index])
            .collect();
        let agreeing_tags: Vec<TagMatch> = agreeing
            .iter()
            .filter(|&&item_index| item_index >= count_fits)
            .map(|&item_index| tags[item_index - count_fits])
            .collect();
        let (yaw, xy) = placement::joint_placement(&seed, &agreeing_fits, &agreeing_tags);
        let (mut weighted, mut total) = (0.0, 0.0);
        for &fit_index in agreeing
            .iter()
            .filter(|&&item_index| item_index < count_fits)
        {
            let (_, offset, variance) = self.fit_record(&relocalization.fits[fit_index]);
            if variance > 0.0 {
                weighted += offset / variance;
                total += 1.0 / variance;
            }
        }
        let height = if total > 0.0 {
            weighted / total
        } else {
            agreeing_tags
                .iter()
                .map(|tag| tag.live[2] - tag.premap[2])
                .sum::<f64>()
                / agreeing_tags.len().max(1) as f64
        };
        let placement = (mat3::rot_z(yaw), [xy[0], xy[1], height]);
        Some(Agreement {
            anchors: agreeing
                .iter()
                .copied()
                .filter(|&item_index| item_index < count_fits)
                .collect(),
            tags: agreeing
                .iter()
                .filter(|&&item_index| item_index >= count_fits)
                .map(|&item_index| tags[item_index - count_fits])
                .collect(),
            placement,
        })
    }

    /// A fit's yank (stdevs) against where the joint graph has its two ends, which sets its evidence bar once placed.
    fn placed_yank(&self, fit: &CrossMapFit) -> f64 {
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
                    .filter(|(_, &weight)| {
                        weight.is_nan() || weight > crate::solve::gnc::KEPT_WEIGHT
                    })
                    .map(|(&closure_index, _)| closure_index),
            )
            .collect();
        let in_map = |noise: &Noise, rotation: &Mat3| -> Mat3 {
            let block: Mat3 = std::array::from_fn(|row| {
                std::array::from_fn(|column| noise.covariance[3 + row][3 + column])
            });
            mat3::mat_mul(&mat3::mat_mul(rotation, &block), &mat3::transpose(rotation))
        };
        // what placed it nearest along the live run: a kept cross-map fit, else a tag sighting that helped place it
        let anchors: Vec<(usize, Mat3)> = kept
            .iter()
            .map(|&fit_index| {
                let anchor = &relocalization.fits[fit_index];
                let rotation = relocalization.map_pose(anchor.target).expect("placed").0;
                (anchor.source, in_map(&anchor.noise, &rotation))
            })
            .chain(relocalization.tag_anchors.iter().copied())
            .collect();
        let &(anchor_source, anchor_covariance) = anchors
            .iter()
            .min_by_key(|(source, _)| source.abs_diff(fit.source))
            .expect("a placed premap has anchors");
        let covariance = mat3::add_mat(
            &mat3::add_mat(&in_map(&fit.noise, &target_rotation), &anchor_covariance),
            &self.live_drift(fit.source, anchor_source).1,
        );
        crate::yank_gate::yank_stdevs(&innovation, &covariance)
    }

    fn judge_placed(&mut self, fit: CrossMapFit, look_alikes: &[f64], time: f64) {
        let implied = self.implied(&fit);
        let yank_stdevs = self.placed_yank(&fit);
        let required =
            crate::yank_gate::place_cost(&self.config, yank_stdevs, self.cross_map_keep_rate());
        // as the live gate with look-alikes: the target's log posterior odds against them and none (= evidence - bar alone)
        let odds = crate::extension::log_posterior_odds(
            fit.likelihood_ratio.max(0.0) - required,
            look_alikes,
        );
        let passed = odds >= 0.0;
        // logged and kept: the confidence after its look-alikes and its yank (the posterior odds), not the bare fit's
        let fit = CrossMapFit {
            confidence: 1.0 - (-odds.max(0.0)).exp(),
            ..fit
        };
        let record = self.fit_record(&fit);
        let relocalization = self.relocalization.as_mut().expect("premap");
        relocalization.events.push(RelocalizationEvent {
            time,
            source: fit.source,
            target: fit.target,
            outcome: if passed { "accepted" } else { "yank_reject" },
            confidence: fit.confidence,
            yank_stdevs,
            placement: placement_row(&implied),
            fit: Some(record),
        });
        if passed {
            relocalization.fits.push(fit);
            relocalization.closures.push(relocalization.fits.len() - 1);
            relocalization.closure_weights.push(f64::NAN);
        }
    }

    /// The candidate's other look-alike places in the premap, each its fit's evidence less its prior cost (nats).
    fn look_alike_terms(&self, candidate: &CrossMapCandidate) -> Vec<f64> {
        let relocalization = self.relocalization.as_ref().expect("premap");
        let premap = &relocalization.premap;
        let radius = self.config.closure_search_radius;
        let same_place = |keyframe_a: usize, keyframe_b: usize| {
            let (first_position, second_position) = (
                premap.keyframes[keyframe_a].position,
                premap.keyframes[keyframe_b].position,
            );
            mat3::norm(&mat3::sub(&first_position, &second_position)) <= radius
        };
        let mut places: Vec<(usize, f64)> = Vec::new();
        for &(keyframe, yaw) in &candidate.look_alikes {
            if same_place(keyframe, candidate.target)
                || places
                    .iter()
                    .any(|&(recorded_keyframe, _)| same_place(recorded_keyframe, keyframe))
            {
                continue;
            }
            places.push((keyframe, yaw));
        }
        let placed = relocalization.placement.is_some();
        places
            .iter()
            .map(|&(keyframe, yaw)| {
                // a fit that misses the fit gate or has no covariance adds nothing (the live extension's NaN -> 0)
                let Ok(fit) = self.fit_premap_place(candidate.query, keyframe, yaw, false) else {
                    return 0.0;
                };
                let evidence = fit.likelihood_ratio.max(0.0);
                if !placed {
                    return evidence;
                }
                let yank = self.placed_yank(&fit);
                evidence
                    - crate::yank_gate::place_cost(&self.config, yank, self.cross_map_keep_rate())
            })
            .collect()
    }

    /// The keep rate of the cross-map closures GNC judged (Laplace's rule), as the live gate's `keep_rate`.
    fn cross_map_keep_rate(&self) -> f64 {
        let relocalization = self.relocalization.as_ref().expect("premap");
        let judged: Vec<bool> = relocalization
            .closure_weights
            .iter()
            .filter(|weight| !weight.is_nan())
            .map(|&weight| weight > crate::solve::gnc::KEPT_WEIGHT)
            .collect();
        (judged.iter().filter(|&&kept| kept).count() as f64 + 1.0) / (judged.len() as f64 + 2.0)
    }

    /// The live odometry's uncertainty between keyframes `keyframe_a` and `keyframe_b`: (yaw variance, position covariance m²).
    pub(crate) fn live_drift(&self, keyframe_a: usize, keyframe_b: usize) -> (f64, Mat3) {
        let (newer, older) = (keyframe_a.max(keyframe_b), keyframe_a.min(keyframe_b));
        let step = crate::solve::edges::mean_step_variances(&self.key_poses, &self.config);
        let snapshot = self.overlap_snapshot();
        let position = snapshot
            .inputs()
            .overlap_model(newer)
            .map(|model| model.relative(older));
        live_drift_of(newer - older, &step, position)
    }

    /// ICP of live keyframe `query` onto premap keyframe `target`'s submap (in its frame), through the live search's gates.
    fn fit_cross_map(&self, candidate: &CrossMapCandidate) -> Result<CrossMapFit, &'static str> {
        self.fit_premap_place(candidate.query, candidate.target, candidate.yaw, true)
    }

    /// ICP of live keyframe `query` onto premap keyframe `target`'s submap from `yaw` (`degeneracy`: apply that gate).
    fn fit_premap_place(
        &self,
        query: usize,
        target: usize,
        yaw: f64,
        degeneracy: bool,
    ) -> Result<CrossMapFit, &'static str> {
        let candidate = CrossMapCandidate {
            query,
            target,
            yaw,
            score: f64::NAN,
            look_alikes: Vec::new(),
        };
        let candidate = &candidate;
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
        for keyframe_index in candidate.target.saturating_sub(half_range)
            ..=(candidate.target + half_range).min(premap.keyframes.len() - 1)
        {
            let keyframe = &premap.keyframes[keyframe_index];
            let Some(cloud) = &keyframe.cloud else {
                continue;
            };
            let (rotation, translation) = compose(
                (&to_target.0, &to_target.1),
                (&keyframe.rotation, &keyframe.position),
            );
            target_cloud.extend(transform_cloud(
                relocalization
                    .clouds
                    .get(keyframe_index, cloud)
                    .voxelized(resolution),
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
            // yaw_from_shift is the live body's heading to the premap's, so the live cloud turns by its negation
            &mat3::rot_z(-candidate.yaw),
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
        if degeneracy
            && connection_fit::weakest_translation_sd(&fit_noise)
                .partial_cmp(&config.closure_search_radius)
                .is_none_or(std::cmp::Ordering::is_gt)
        {
            return Err("degeneracy_reject");
        }
        let moved = transform_cloud(&source, &icp.rotation, &icp.translation);
        let scale = connection_fit::LikelihoodScale {
            reach,
            inlier_squared_distance: inliers,
            samples,
            leaf_points: config.kd_tree_leaf_points,
        };
        let (likelihood_ratio, _, _) =
            connection_fit::likelihood_ratio(&moved, &target_cloud, &target_tree, &scale, None);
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
        let Some(relocalization) = self
            .relocalization
            .as_ref()
            .filter(|relocalization| relocalization.placement.is_some())
        else {
            return PremapSolveSize::default();
        };
        PremapSolveSize {
            nodes: relocalization.premap.keyframes.len(),
            // saved loops, anchors and later cross-map closures are loops; saved odometry edges count with the nodes
            closures: relocalization.premap.loop_edges.len()
                + relocalization.anchors.len()
                + relocalization.closures.len(),
            rejected: relocalization
                .closure_weights
                .iter()
                .filter(|&&weight| weight <= crate::solve::gnc::KEPT_WEIGHT)
                .count(),
        }
    }
    /// Whether an anchor or cross-map closure arrived after the newest solve started.
    pub(crate) fn relocalization_unsolved(&self) -> bool {
        self.relocalization.as_ref().is_some_and(|relocalization| {
            relocalization.placement.is_some()
                && (relocalization.anchors.len(), relocalization.closures.len())
                    != relocalization.dispatched
        })
    }

    /// A solve's premap part (starts, saved + anchor edges, GNC closures, sightings); `node`: keyframe -> (node, offset), `start`: node pose.
    pub(crate) fn premap_solve_inputs(
        &self,
        live_nodes: usize,
        node: &dyn Fn(usize) -> (usize, (Mat3, Vec3)),
        start: &dyn Fn(usize) -> (Mat3, Vec3),
        landmark_ids: &[u64],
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
        // the premap starts where the most confident anchor puts it from its live node's start pose (tags alone: the placement)
        let reference = relocalization
            .anchors
            .iter()
            .copied()
            .max_by(|&fit_a, &fit_b| {
                relocalization.fits[fit_a]
                    .confidence
                    .total_cmp(&relocalization.fits[fit_b].confidence)
            });
        let (placement_rotation, placement_translation) = match reference {
            Some(reference) => {
                let fit = &relocalization.fits[reference];
                let anchor_edge = edge(fit);
                let source_start = start(anchor_edge.to);
                let target = &premap.keyframes[fit.target];
                implied_placement(
                    (&source_start.0, &source_start.1),
                    (&anchor_edge.rotation, &anchor_edge.translation),
                    (&target.rotation, &target.position),
                )
            }
            None => {
                let placement = relocalization.placement?;
                (placement.rotation, placement.translation)
            }
        };
        let starts: Vec<(Mat3, Vec3)> = premap
            .keyframes
            .iter()
            .map(|keyframe| {
                compose(
                    (&placement_rotation, &placement_translation),
                    (&keyframe.rotation, &keyframe.position),
                )
            })
            .collect();
        let seeds: Vec<(Mat3, Vec3)> = (0..premap.keyframes.len())
            .map(|keyframe| relocalization.map_pose(keyframe).expect("placed"))
            .collect();
        let shift = |premap_edge: &Edge| Edge {
            from: base + premap_edge.from,
            to: base + premap_edge.to,
            ..*premap_edge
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
                    .map(|&anchor_index| edge(&relocalization.fits[anchor_index])),
            )
            .collect();
        let closures: Vec<Edge> = relocalization
            .closures
            .iter()
            .map(|&closure_index| edge(&relocalization.fits[closure_index]))
            .collect();
        // a premap landmark a live sighting shares bridges the maps; one no live sighting has would only add a free point
        let sightings = premap
            .landmarks
            .iter()
            .filter_map(|landmark| {
                let index = landmark_ids.iter().position(|&id| id == landmark.id)?;
                let (keyframe, position, covariance) = premap.landmark_in_keyframe(landmark)?;
                Some(crate::solve::LandmarkSighting::point(
                    base + keyframe,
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

/// The fits and tag sightings that agree on a premap placement, and that placement (map <- premap).
pub(crate) struct Agreement {
    pub(crate) anchors: Vec<usize>,
    pub(crate) tags: Vec<TagMatch>,
    pub(crate) placement: (Mat3, Vec3),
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
fn live_drift_of(steps: usize, step: &[f64; 4], position: Option<Mat3>) -> (f64, Mat3) {
    let steps = steps as f64;
    let position = position.unwrap_or_else(|| {
        let xy = steps * step[0];
        [[xy, 0.0, 0.0], [0.0, xy, 0.0], [0.0, 0.0, xy]]
    });
    (steps * step[2], position)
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
    /// Take the grid a premap's descriptors were made with (rings, sectors, top k), as the scan_context module must.
    pub fn adopt_premap_scan_context(&mut self, settings: &premap::PremapScanContext) {
        self.scan_context_num_rings = settings.num_rings;
        self.scan_context_num_sectors = settings.num_sectors;
        self.scan_context_top_k = settings.top_k;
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
